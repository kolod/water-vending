//! Датчик температури/вологості SHT3x (SHT30/31/35) по I2C.
//! Вимір у два кроки, щоб не блокувати цикл: `start()`, а через >= 16 мс `read()`.

use embedded_hal::i2c::I2c;

pub const ADDRS: [u8; 2] = [0x44, 0x45]; // ADDR -> GND / VDD

/// Програмний скид (після повторного підключення). Датчик готовий через ~1.5 мс.
pub fn soft_reset<I: I2c>(i2c: &mut I, addr: u8) -> bool {
    i2c.write(addr, &[0x30, 0xA2]).is_ok()
}

/// Одиночний вимір, висока повторюваність, без clock stretching.
pub fn start<I: I2c>(i2c: &mut I, addr: u8) -> bool {
    i2c.write(addr, &[0x24, 0x00]).is_ok()
}

/// Результат виміру: температура, десяті °C; відносна вологість, десяті %.
#[derive(Clone, Copy)]
pub struct Reading {
    pub t10: i16,
    pub rh10: u16,
}

/// Читає результат виміру, або None при помилці зв'язку/CRC.
pub fn read<I: I2c>(i2c: &mut I, addr: u8) -> Option<Reading> {
    let mut b = [0u8; 6];
    i2c.read(addr, &mut b).ok()?;
    if crc8(&b[0..2]) != b[2] || crc8(&b[3..5]) != b[5] {
        return None;
    }
    let t = u16::from_be_bytes([b[0], b[1]]) as i32;
    let h = u16::from_be_bytes([b[3], b[4]]) as u32;
    Some(Reading {
        // T = -45 + 175 * raw / 65535,  RH = 100 * raw / 65535  (у десятих)
        t10: (-450 + (1750 * t + 32767) / 65535) as i16,
        rh10: ((1000 * h + 32767) / 65535) as u16,
    })
}

/// CRC-8 (поліном 0x31, початкове 0xFF), як у SHT3x.
pub fn crc8(data: &[u8]) -> u8 {
    let mut crc = 0xFFu8;
    for &d in data {
        crc ^= d;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 { (crc << 1) ^ 0x31 } else { crc << 1 };
        }
    }
    crc
}
