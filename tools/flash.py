#!/usr/bin/env python3
"""Runner для `cargo run`: вписує в ELF довжину образу flash і CRC, потім прошиває.

    python tools/flash.py <firmware.elf> [аргументи ravedude...]
    python tools/flash.py --patch-only <firmware.elf>

Прошивка має в .text запис (src/romcrc.rs): мітка b"ROMCRC\\x5A\\xA5", len u16, crc u16.
Скрипт збирає образ flash із сегментів LOAD (код + початкові значення .data),
рахує CRC-16/CCITT-FALSE по байтах 0..len, крім самих полів len і crc,
і записує їх у ELF на місці. Повторний запуск дає той самий результат.
Далі ELF прошивається через ravedude (налаштування - Ravedude.toml).
"""

import struct
import subprocess
import sys

MAGIC = b"ROMCRC\x5a\xa5"
FLASH_SIZE = 0x8000  # ATmega328P
PT_LOAD = 1


def crc16(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def load_segments(elf):
    if elf[:4] != b"\x7fELF" or elf[4] != 1 or elf[5] != 1:
        sys.exit("flash.py: очікується ELF32 little-endian")
    phoff, = struct.unpack_from("<I", elf, 0x1C)
    phentsize, phnum = struct.unpack_from("<HH", elf, 0x2A)
    segs = []
    for i in range(phnum):
        p_type, off, _vaddr, paddr, filesz = struct.unpack_from("<IIIII", elf, phoff + i * phentsize)
        # flash = фізичні адреси нижче 0x800000 (вище - RAM/EEPROM у AVR ELF)
        if p_type == PT_LOAD and filesz and paddr < 0x800000:
            segs.append((off, paddr, filesz))
    return segs


def patch(path):
    elf = bytearray(open(path, "rb").read())
    segs = load_segments(elf)

    pos = elf.find(MAGIC)
    if pos < 0 or elf.find(MAGIC, pos + 1) >= 0:
        sys.exit("flash.py: мітка ROMCRC не знайдена або не одна")
    rec = None
    for off, paddr, filesz in segs:
        if off <= pos < off + filesz:
            rec = paddr + (pos - off)
    if rec is None:
        sys.exit("flash.py: мітка ROMCRC не в образі flash")
    fields = rec + len(MAGIC)

    size = max(paddr + filesz for _, paddr, filesz in segs)
    if size > FLASH_SIZE:
        sys.exit(f"flash.py: образ {size} байт більший за flash")
    image = bytearray(b"\xff" * size)  # проміжки = стерта flash
    for off, paddr, filesz in segs:
        image[paddr:paddr + filesz] = elf[off:off + filesz]

    crc = crc16(image[:fields] + image[fields + 4:])
    struct.pack_into("<HH", elf, pos + len(MAGIC), size, crc)
    open(path, "wb").write(elf)
    print(f"flash.py: образ {size} байт ({size * 100 // FLASH_SIZE}% flash), CRC 0x{crc:04X}")


def main():
    args = sys.argv[1:]
    patch_only = bool(args) and args[0] == "--patch-only"
    if patch_only:
        args = args[1:]
    if not args:
        sys.exit(__doc__)
    patch(args[0])
    if not patch_only:
        sys.exit(subprocess.call(["ravedude", *args]))


if __name__ == "__main__":
    main()
