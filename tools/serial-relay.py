"""TCP-ретранслятор послідовного порту (запускається на ЦЬОМУ ПК, він сервер).

  Win7 (serial-client.py, COM-порт програматора) --інтернет--> роутер:EXT --> :5000  [цей ПК]
  avrdude -P net:127.0.0.1:5001                  ----------------------> :5001  [цей ПК]

Клієнт Win7 проходить автентифікацію HMAC-SHA256 за спільним ключем
(файл tools/relay.key, створюється при першому запуску; скопіюйте його на Win7).
Порт на роутері відкривається через UPnP (--upnp EXT_PORT) і закривається при виході.

    python tools/serial-relay.py --upnp <ПОРТ>
"""

import argparse
import asyncio
import hashlib
import hmac
import os
import re
import secrets
import socket
import sys
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
MAGIC = b"WVR1"

agent = None  # (reader, writer) поточного автентифікованого клієнта Win7
local_writer = None  # writer поточного avrdude


def log(msg):
    print(msg, flush=True)


def load_key(path):
    if not os.path.exists(path):
        with open(path, "w") as f:
            f.write(secrets.token_hex(32) + "\n")
        log(f"Створено новий ключ {path}: скопіюйте його на Win7 поруч із serial-client.py")
    with open(path) as f:
        return bytes.fromhex(f.read().strip())


# ---------------------------------------------------------------- UPnP IGD ---

class Upnp:
    SERVICES = ("urn:schemas-upnp-org:service:WANIPConnection:1",
                "urn:schemas-upnp-org:service:WANIPConnection:2",
                "urn:schemas-upnp-org:service:WANPPPConnection:1")

    def __init__(self):
        self.control = self.service = self.local_ip = None

    def discover(self):
        msg = ("M-SEARCH * HTTP/1.1\r\nHOST: 239.255.255.250:1900\r\n"
               "MAN: \"ssdp:discover\"\r\nMX: 2\r\n"
               "ST: urn:schemas-upnp-org:device:InternetGatewayDevice:1\r\n\r\n").encode()
        # Інтерфейс з маршрутом за замовчуванням (а не VirtualBox/WSL-адаптер).
        t = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        t.connect(("8.8.8.8", 53))  # пакет не надсилається, лише вибір маршруту
        lan_ip = t.getsockname()[0]
        t.close()
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind((lan_ip, 0))
        s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(lan_ip))
        s.settimeout(3)
        for attempt in range(3):
            s.sendto(msg, ("239.255.255.250", 1900))
            try:
                data, (gw, _) = s.recvfrom(4096)
                break
            except socket.timeout:
                if attempt == 2:
                    raise RuntimeError(f"UPnP-роутер не відповів (інтерфейс {lan_ip})")
        s.close()
        loc = re.search(rb"(?i)location:\s*(\S+)", data).group(1).decode()
        desc = urllib.request.urlopen(loc, timeout=5).read().decode(errors="replace")
        base = re.match(r"(https?://[^/]+)", loc).group(1)
        for svc in self.SERVICES:
            m = re.search(re.escape(svc) + r"</serviceType>.*?<controlURL>(.*?)</controlURL>",
                          desc, re.S)
            if m:
                self.service = svc
                self.control = base + m.group(1)
                break
        else:
            raise RuntimeError("роутер не має сервісу WANIPConnection")
        # локальна адреса, з якої ми бачимо роутер
        t = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        t.connect((gw, 1900))
        self.local_ip = t.getsockname()[0]
        t.close()

    def call(self, action, **args):
        params = "".join(f"<{k}>{v}</{k}>" for k, v in args.items())
        body = ('<?xml version="1.0"?><s:Envelope xmlns:s="http://schemas.xmlsoap.org/soap/envelope/"'
                ' s:encodingStyle="http://schemas.xmlsoap.org/soap/encoding/"><s:Body>'
                f'<u:{action} xmlns:u="{self.service}">{params}</u:{action}></s:Body></s:Envelope>')
        req = urllib.request.Request(self.control, body.encode(), {
            "Content-Type": 'text/xml; charset="utf-8"',
            "SOAPAction": f'"{self.service}#{action}"'})
        return urllib.request.urlopen(req, timeout=5).read().decode(errors="replace")

    def external_ip(self):
        x = self.call("GetExternalIPAddress")
        return re.search(r"<NewExternalIPAddress>(.*?)<", x).group(1)

    def add(self, ext_port, int_port, lease):
        self.call("AddPortMapping", NewRemoteHost="", NewExternalPort=ext_port,
                  NewProtocol="TCP", NewInternalPort=int_port, NewInternalClient=self.local_ip,
                  NewEnabled=1, NewPortMappingDescription="water-vending serial relay",
                  NewLeaseDuration=lease)

    def delete(self, ext_port):
        self.call("DeletePortMapping", NewRemoteHost="", NewExternalPort=ext_port,
                  NewProtocol="TCP")


async def upnp_keepalive(upnp, ext_port, int_port, lease):
    while True:
        await asyncio.sleep(lease // 2)
        try:
            await asyncio.to_thread(upnp.add, ext_port, int_port, lease)
        except Exception as e:
            log(f"[upnp] не вдалося продовжити: {e}")


# ------------------------------------------------------------------- relay ---

async def authenticate(reader, writer, key):
    nonce = secrets.token_bytes(16)
    writer.write(MAGIC + nonce)
    await writer.drain()
    resp = await asyncio.wait_for(reader.readexactly(32), timeout=10)
    return hmac.compare_digest(resp, hmac.new(key, nonce, hashlib.sha256).digest())


async def on_agent(reader, writer, key):
    global agent
    peer = writer.get_extra_info("peername")
    try:
        ok = await authenticate(reader, writer, key)
    except (asyncio.TimeoutError, asyncio.IncompleteReadError, ConnectionError, OSError):
        ok = False
    if not ok:
        log(f"[agent] {peer}: автентифікацію не пройдено")
        writer.close()
        return
    writer.get_extra_info("socket").setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    old = agent
    agent = (reader, writer)
    if old is not None:
        old[1].close()
    log(f"[agent] підключено {peer}")
    try:
        while True:
            data = await reader.read(4096)
            if not data:
                break
            w = local_writer
            if w is not None:  # без активного avrdude дані відкидаються
                w.write(data)
                await w.drain()
    except (ConnectionError, OSError):
        pass
    finally:
        if agent is not None and agent[1] is writer:
            agent = None
        writer.close()
        log(f"[agent] відключено {peer}")


async def on_local(reader, writer):
    global local_writer
    peer = writer.get_extra_info("peername")
    if agent is None:
        log(f"[local] {peer}: клієнт Win7 не підключений, відхиляю")
        writer.close()
        return
    if local_writer is not None:
        log(f"[local] {peer}: порт зайнятий іншим сеансом, відхиляю")
        writer.close()
        return
    local_writer = writer
    log(f"[local] сеанс почато {peer}")
    try:
        while True:
            data = await reader.read(4096)
            if not data:
                break
            a = agent
            if a is None:
                log("[local] клієнт Win7 відпав посеред сеансу")
                break
            a[1].write(data)
            await a[1].drain()
    except (ConnectionError, OSError):
        pass
    finally:
        local_writer = None
        writer.close()
        log(f"[local] сеанс завершено {peer}")


async def main():
    p = argparse.ArgumentParser()
    p.add_argument("--bind", default="0.0.0.0", help="адреса для клієнта Win7")
    p.add_argument("--agent-port", type=int, default=5000)
    p.add_argument("--local-port", type=int, default=5001)
    p.add_argument("--key", default=os.path.join(HERE, "relay.key"))
    p.add_argument("--upnp", type=int, metavar="EXT_PORT",
                   help="відкрити на роутері зовнішній порт EXT_PORT -> agent-port")
    p.add_argument("--lease", type=int, default=3600, help="час оренди UPnP, с")
    args = p.parse_args()
    key = load_key(args.key)

    s1 = await asyncio.start_server(lambda r, w: on_agent(r, w, key), args.bind, args.agent_port)
    s2 = await asyncio.start_server(on_local, "127.0.0.1", args.local_port)

    upnp = None
    try:
        async with s1, s2:
            tasks = [s1.serve_forever(), s2.serve_forever()]
            if args.upnp:
                upnp = Upnp()
                await asyncio.to_thread(upnp.discover)
                await asyncio.to_thread(upnp.add, args.upnp, args.agent_port, args.lease)
                ext = await asyncio.to_thread(upnp.external_ip)
                log(f"[upnp] {ext}:{args.upnp} -> {upnp.local_ip}:{args.agent_port}")
                tasks.append(upnp_keepalive(upnp, args.upnp, args.agent_port, args.lease))
            log(f"Чекаю клієнта Win7 на {args.bind}:{args.agent_port}; "
                f"avrdude: -P net:127.0.0.1:{args.local_port}. Ctrl+C - вихід.")
            await asyncio.gather(*tasks)
    finally:
        if upnp:
            try:
                upnp.delete(args.upnp)
                log("[upnp] порт на роутері закрито")
            except Exception as e:
                log(f"[upnp] не вдалося закрити порт: {e}")


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
