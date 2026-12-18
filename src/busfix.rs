//! Відновлення шини I2C, якщо веденний пристрій «завис» і тримає SDA в нулі
//! (обрив/завада посеред передачі). Без цього апаратний TWI чекав би вічно.
//!
//! TWI тимчасово вимикається, на SCL подається до 9 тактів, далі умова STOP,
//! після чого TWI вмикається знову з попередніми налаштуваннями швидкості.

use atmega_hal::pac;
use embedded_hal::delay::DelayNs;

const SDA: u8 = 1 << 4; // PC4
const SCL: u8 = 1 << 5; // PC5
const TWEN: u8 = 1 << 2;

fn regs() -> pac::Peripherals {
    // SAFETY: використовується лише коли TWI не виконує передачу
    // (усі операції I2C в програмі блокувальні й уже завершені).
    unsafe { pac::Peripherals::steal() }
}

/// SDA в нулі, коли шина мала б бути вільною.
pub fn sda_stuck() -> bool {
    regs().PORTC.pinc().read().bits() & SDA == 0
}

/// Відкритий стік: `low` = вихід 0, інакше вхід з pull-up.
fn drive(portc: &pac::PORTC, mask: u8, low: bool) {
    // SAFETY: змінюються лише біти виводів I2C
    unsafe {
        if low {
            portc.portc().modify(|r, w| w.bits(r.bits() & !mask));
            portc.ddrc().modify(|r, w| w.bits(r.bits() | mask));
        } else {
            portc.ddrc().modify(|r, w| w.bits(r.bits() & !mask));
            portc.portc().modify(|r, w| w.bits(r.bits() | mask));
        }
    }
}

/// Повертає true, якщо після відновлення SDA відпущено.
pub fn recover<D: DelayNs>(delay: &mut D) -> bool {
    let dp = regs();
    // SAFETY: TWCR = 0 вимикає TWI, виводи стають звичайними GPIO
    unsafe { dp.TWI.twcr().write(|w| w.bits(0)) };

    for _ in 0..9 {
        if dp.PORTC.pinc().read().bits() & SDA != 0 {
            break;
        }
        drive(&dp.PORTC, SCL, true);
        delay.delay_us(5);
        drive(&dp.PORTC, SCL, false);
        delay.delay_us(5);
    }
    // STOP: SDA 0 -> SCL 1 -> SDA 1
    drive(&dp.PORTC, SDA, true);
    delay.delay_us(5);
    drive(&dp.PORTC, SCL, false);
    delay.delay_us(5);
    drive(&dp.PORTC, SDA, false);
    delay.delay_us(5);

    // SAFETY: повертаємо TWI (TWBR/TWSR не змінювалися)
    unsafe { dp.TWI.twcr().write(|w| w.bits(TWEN)) };
    dp.PORTC.pinc().read().bits() & SDA != 0
}
