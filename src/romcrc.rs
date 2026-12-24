//! Контрольна сума прошивки (CRC-16/CCITT-FALSE: поліном 0x1021, початкове 0xFFFF).
//!
//! У flash лежить запис [`REC`]: мітка, довжина образу і CRC. Після збирання їх
//! вписує в ELF `tools/flash.py` (його запускає `cargo run` перед прошиванням);
//! CRC рахується по всьому образу flash `0..len`, крім самих полів len і crc.
//! При ввімкненні прошивка рахує CRC заново і порівнює.

use core::arch::asm;

#[repr(C)]
pub struct Rec {
    magic: [u8; 8],
    len: u16,
    crc: u16,
}

/// Мітка, за якою `tools/flash.py` знаходить запис в ELF.
#[used]
#[unsafe(link_section = ".progmem.data")]
static REC: Rec = Rec { magic: *b"ROMCRC\x5A\xA5", len: 0, crc: 0 };

#[derive(Clone, Copy, PartialEq)]
pub enum Status {
    Ok,
    Bad,
    /// Запис не заповнено (прошито без `tools/flash.py`).
    NotSet,
}

/// Байт flash за адресою (LPM).
fn lpm(addr: u16) -> u8 {
    let b: u8;
    // SAFETY: лише читання пам'яті програм
    unsafe { asm!("lpm {0}, Z", out(reg) b, in("Z") addr, options(pure, readonly, nostack, preserves_flags)) };
    b
}

fn lpm16(addr: u16) -> u16 {
    u16::from_le_bytes([lpm(addr), lpm(addr + 1)])
}

fn crc16(mut crc: u16, b: u8) -> u16 {
    crc ^= (b as u16) << 8;
    for _ in 0..8 {
        crc = if crc & 0x8000 != 0 { (crc << 1) ^ 0x1021 } else { crc << 1 };
    }
    crc
}

/// Перевіряє прошивку (~0.1 с на 10 КБ). `feed` викликається кожен 1 КБ (watchdog).
pub fn check(mut feed: impl FnMut()) -> Status {
    let rec = &REC as *const Rec as usize as u16;
    let fields = rec + 8; // len, crc - поза CRC
    let len = lpm16(fields);
    let want = lpm16(fields + 2);
    if len == 0 {
        return Status::NotSet;
    }
    if len > 0x8000 {
        return Status::Bad;
    }
    let mut crc = 0xFFFF;
    for a in 0..len {
        if a & 0x3FF == 0 {
            feed();
        }
        if a >= fields && a < fields + 4 {
            continue;
        }
        crc = crc16(crc, lpm(a));
    }
    if crc == want { Status::Ok } else { Status::Bad }
}
