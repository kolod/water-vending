"""Клієнт для ПК з Windows 7, до якого підключено програматор (Arduino as ISP).

Відкриває COM-порт і сам підключається до сервера (serial-relay.py),
пересилає байти в обидва боки, а при обриві перепідключається.

Потрібно: Python 3.8 (остання версія для Win7) і pyserial:
    py -3.8 -m pip install pyserial
Поруч зі скриптом покладіть relay.key (той самий, що на сервері).

    py -3.8 serial-client.py --server <ЗОВНІШНІЙ_IP> --port <ПОРТ> --com COM3
"""

import argparse
import hashlib
import hmac
import os
import socket
import sys
import threading
import time

import serial

MAGIC = b"WVR1"


def recv_exact(sock, n):
    buf = b""
    while len(buf) < n:
        d = sock.recv(n - len(buf))
        if not d:
            raise OSError("сервер закрив з'єднання")
        buf += d
    return buf


def authenticate(sock, key):
    hello = recv_exact(sock, 4 + 16)
    if hello[:4] != MAGIC:
        raise OSError("це не serial-relay")
    sock.sendall(hmac.new(key, hello[4:], hashlib.sha256).digest())


def log(msg):
    print(time.strftime("%H:%M:%S"), msg)
    sys.stdout.flush()


def bridge(ser, sock):
    stop = threading.Event()

    def serial_to_net():
        try:
            while not stop.is_set():
                data = ser.read(ser.in_waiting or 1)
                if data:
                    sock.sendall(data)
        except (OSError, serial.SerialException) as e:
            log("serial->net: %s" % e)
        stop.set()

    t = threading.Thread(target=serial_to_net, daemon=True)
    t.start()
    try:
        while not stop.is_set():
            data = sock.recv(4096)
            if not data:
                break
            ser.write(data)
    except (OSError, serial.SerialException) as e:
        log("net->serial: %s" % e)
    stop.set()
    t.join(1)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--server", required=True, help="IP/ім'я ПК з serial-relay.py")
    p.add_argument("--port", type=int, default=5000)
    p.add_argument("--com", required=True, help="COM-порт програматора, напр. COM3")
    p.add_argument("--baud", type=int, default=19200)
    p.add_argument("--key", default=os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                 "relay.key"))
    args = p.parse_args()
    with open(args.key) as f:
        key = bytes.fromhex(f.read().strip())

    # Порт відкриваємо один раз і тримаємо: Arduino перезавантажується лише при старті.
    ser = serial.serial_for_url(args.com, args.baud, timeout=0.05)
    log("Відкрито %s @ %d" % (args.com, args.baud))
    while True:
        try:
            sock = socket.create_connection((args.server, args.port), timeout=10)
            authenticate(sock, key)
            sock.settimeout(None)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            log("Підключено до %s:%d" % (args.server, args.port))
            ser.reset_input_buffer()
            bridge(ser, sock)
            sock.close()
            log("З'єднання закрито")
        except OSError as e:
            log("Не вдалося підключитися: %s" % e)
        time.sleep(3)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
