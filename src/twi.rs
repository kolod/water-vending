//! Драйвер I2C-майстра (TWI) з тайм-аутами.
//!
//! Драйвер з avr-hal чекає на апаратний TWI без обмеження часу, тож завислий
//! пристрій на шині зупинив би головний цикл. Тут кожне очікування обмежене,
//! а при тайм-ауті TWI перезапускається і повертається помилка.

use atmega_hal::pac;
use embedded_hal::i2c::{self, ErrorKind, NoAcknowledgeSource, Operation};

const TWINT: u8 = 1 << 7;
const TWEA: u8 = 1 << 6;
const TWSTA: u8 = 1 << 5;
const TWSTO: u8 = 1 << 4;
const TWEN: u8 = 1 << 2;

/// Ітерацій очікування (~кілька мс при 8 МГц; байт на 100 кГц триває ~0.1 мс).
const WAIT_LIMIT: u16 = 5_000;

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Error {
    Timeout,
    AddressNack,
    DataNack,
    ArbitrationLost,
    Bus,
}

impl i2c::Error for Error {
    fn kind(&self) -> ErrorKind {
        match self {
            Error::AddressNack => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address),
            Error::DataNack => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Data),
            Error::ArbitrationLost => ErrorKind::ArbitrationLoss,
            Error::Bus => ErrorKind::Bus,
            Error::Timeout => ErrorKind::Other,
        }
    }
}

pub struct Twi {
    p: pac::TWI,
}

impl Twi {
    /// 100 кГц при 8 МГц: TWBR = (8e6 / 100e3 - 16) / 2 = 32, дільник 1.
    /// Pull-up на PC4/PC5 мають бути ввімкнені до виклику.
    pub fn new(p: pac::TWI) -> Self {
        // SAFETY: значення регістрів з даташиту
        unsafe {
            p.twsr().write(|w| w.bits(0));
            p.twbr().write(|w| w.bits(32));
            p.twcr().write(|w| w.bits(TWEN));
        }
        Twi { p }
    }

    fn cmd(&mut self, bits: u8) {
        // SAFETY: TWCR - лише керувальні біти
        unsafe { self.p.twcr().write(|w| w.bits(bits)) };
    }

    fn reset(&mut self) {
        self.cmd(0);
        self.cmd(TWEN);
    }

    fn wait(&mut self) -> Result<u8, Error> {
        for _ in 0..WAIT_LIMIT {
            if self.p.twcr().read().bits() & TWINT != 0 {
                return Ok(self.p.twsr().read().bits() & 0xF8);
            }
        }
        self.reset();
        Err(Error::Timeout)
    }

    fn start(&mut self, addr: u8, read: bool) -> Result<(), Error> {
        self.cmd(TWINT | TWSTA | TWEN);
        match self.wait()? {
            0x08 | 0x10 => {}
            0x38 => return Err(Error::ArbitrationLost),
            _ => return Err(Error::Bus),
        }
        // SAFETY: TWDR - байт даних
        unsafe { self.p.twdr().write(|w| w.bits((addr << 1) | read as u8)) };
        self.cmd(TWINT | TWEN);
        match self.wait()? {
            0x18 | 0x40 => Ok(()),
            0x20 | 0x48 => Err(Error::AddressNack),
            0x38 => Err(Error::ArbitrationLost),
            _ => Err(Error::Bus),
        }
    }

    fn write_byte(&mut self, b: u8) -> Result<(), Error> {
        // SAFETY: TWDR - байт даних
        unsafe { self.p.twdr().write(|w| w.bits(b)) };
        self.cmd(TWINT | TWEN);
        match self.wait()? {
            0x28 => Ok(()),
            0x30 => Err(Error::DataNack),
            0x38 => Err(Error::ArbitrationLost),
            _ => Err(Error::Bus),
        }
    }

    fn read_byte(&mut self, ack: bool) -> Result<u8, Error> {
        self.cmd(TWINT | TWEN | if ack { TWEA } else { 0 });
        match self.wait()? {
            0x50 | 0x58 => Ok(self.p.twdr().read().bits()),
            0x38 => Err(Error::ArbitrationLost),
            _ => Err(Error::Bus),
        }
    }

    fn stop(&mut self) {
        self.cmd(TWINT | TWEN | TWSTO);
        for _ in 0..WAIT_LIMIT {
            if self.p.twcr().read().bits() & TWSTO == 0 {
                return;
            }
        }
        self.reset();
    }

    fn run(&mut self, addr: u8, ops: &mut [Operation<'_>]) -> Result<(), Error> {
        let mut prev_read: Option<bool> = None;
        let n = ops.len();
        for i in 0..n {
            let next_is_read = i + 1 < n && matches!(ops[i + 1], Operation::Read(_));
            match &mut ops[i] {
                Operation::Write(buf) => {
                    if prev_read != Some(false) {
                        self.start(addr, false)?;
                    }
                    for &b in buf.iter() {
                        self.write_byte(b)?;
                    }
                    prev_read = Some(false);
                }
                Operation::Read(buf) => {
                    if prev_read != Some(true) {
                        self.start(addr, true)?;
                    }
                    let len = buf.len();
                    for (j, b) in buf.iter_mut().enumerate() {
                        // NACK на останньому байті, якщо далі немає читання
                        let ack = j + 1 < len || next_is_read;
                        *b = self.read_byte(ack)?;
                    }
                    prev_read = Some(true);
                }
            }
        }
        Ok(())
    }
}

impl i2c::ErrorType for Twi {
    type Error = Error;
}

impl i2c::I2c for Twi {
    fn transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), Error> {
        let r = self.run(address, operations);
        self.stop();
        r
    }
}
