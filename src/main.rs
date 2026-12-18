//! Автомат з продажу води: ATmega328P, внутрішній RC 8 МГц.
//!
//! Входи (активний рівень 1):
//!   PD0 пуск, PD1 стоп, PD2 імпульси датчика протоку (INT0, 450 імп/л),
//!   PD4 нижній рівень у баці (1 = вода є), PD5 верхній рівень (1 = вода є),
//!   PD6 кінцевик дверей (1 = зачинені, лише індикація).
//! Виходи (1 = увімкнено):
//!   PB6 насос набору в бак, PB1 насос видачі, PB5 клапан видачі, PB7 обігрів труб.
//! I2C (PC4/PC5): дисплей HD44780 20x4 через PCF8574, датчик SHT3x.
//!
//! Пріоритети:
//!   1. Набір і видача - у перериванні таймера кожну 1 мс (`control.rs`),
//!      незалежно від усього іншого.
//!   2. Головний цикл: температура/обігрів, дисплей, EEPROM. Усі операції I2C
//!      мають тайм-аути (`twi.rs`), тож цикл не зависає і watchdog не скидає МК.

#![no_std]
#![no_main]
#![feature(abi_avr_interrupt)]

mod busfix;
mod charset;
mod control;
mod lcd;
mod sht3x;
mod twi;

use core::cell::{Cell, RefCell};

use atmega_hal::{pac, wdt};
use avr_device::interrupt::{self, Mutex};
use embedded_hal::i2c::I2c as _;
use embedded_hal_bus::i2c::RefCellDevice;
use panic_halt as _;

use control::{Control, Disp, PORTION_PULSES, PULSES_PER_L, StopReason};
use lcd::{Frame, Lcd};
use twi::Twi;

// ============================== Налаштування ==============================

/// Обігрів: увімкнути нижче / вимкнути вище (десяті °C).
const HEAT_ON_T10: i16 = 30;
const HEAT_OFF_T10: i16 = 50;
/// Період виміру температури (і повторного пошуку датчика після обриву) та
/// скільки помилок поспіль = датчик несправний.
const SHT_PERIOD_MS: u32 = 2_000;
const SHT_MAX_ERRORS: u8 = 3;

/// Утримання СТОП у режимі очікування -> сервісний екран.
const SERVICE_HOLD_MS: u32 = 3_000;

const LCD_ADDRS: [u8; 16] = [
    0x27, 0x3F, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x38, 0x39, 0x3A, 0x3B, 0x3C, 0x3D,
    0x3E,
];
const LCD_REFRESH_MS: u32 = 250;
/// Як часто переініціалізувати дисплей (і шукати його, якщо відпав).
const LCD_REINIT_MS: u32 = 5_000;

/// EEPROM: [0]=0xA5, [1..3]=запуски u16; [3]=0x5A, [4..8]=усього імпульсів u32.
const EE_MAGIC: u8 = 0xA5;
const EE_MAGIC2: u8 = 0x5A;

type CoreClock = atmega_hal::clock::MHz8;
type Delay = atmega_hal::delay::Delay<CoreClock>;

// ===================== Переривання: керування і протік =====================

static MILLIS: Mutex<Cell<u32>> = Mutex::new(Cell::new(0));
static PULSES: Mutex<Cell<u32>> = Mutex::new(Cell::new(0));
static CTRL: Mutex<RefCell<Control>> = Mutex::new(RefCell::new(Control::new()));

#[avr_device::interrupt(atmega328p)]
fn TIMER0_COMPA() {
    // SAFETY: PIND лише читається; біти OUT_MASK у PORTB пише тільки це переривання.
    let dp = unsafe { pac::Peripherals::steal() };
    interrupt::free(|cs| {
        let ms = MILLIS.borrow(cs);
        let now = ms.get().wrapping_add(1);
        ms.set(now);
        let pind = dp.PORTD.pind().read().bits();
        let p = PULSES.borrow(cs).get();
        let out = CTRL.borrow(cs).borrow_mut().tick(now, pind, p);
        // SAFETY: змінюються лише біти виходів керування
        dp.PORTB
            .portb()
            .modify(|r, w| unsafe { w.bits((r.bits() & !control::OUT_MASK) | out) });
    });
}

#[avr_device::interrupt(atmega328p)]
fn INT0() {
    interrupt::free(|cs| {
        let c = PULSES.borrow(cs);
        c.set(c.get().wrapping_add(1));
    });
}

fn millis() -> u32 {
    interrupt::free(|cs| MILLIS.borrow(cs).get())
}

// ================================ Допоміжне ================================

/// Сотні літра з імпульсів.
fn centiliters(p: u32) -> u32 {
    p * 100 / PULSES_PER_L
}

fn put_fixed2(f: &mut Frame, v: u32) {
    ufmt::uwrite!(f, "{}.", v / 100).ok();
    if v % 100 < 10 {
        f.put(b'0');
    }
    ufmt::uwrite!(f, "{}", v % 100).ok();
}

fn put_temp(f: &mut Frame, t10: i16) {
    f.put(if t10 < 0 { b'-' } else { b'+' });
    let a = t10.unsigned_abs();
    ufmt::uwrite!(f, "{}.{}", a / 10, a % 10).ok();
}

// ================================== main ==================================

#[atmega_hal::entry]
fn main() -> ! {
    let dp = atmega_hal::Peripherals::take().unwrap();
    let pins = atmega_hal::pins!(dp);

    // --- Виходи (DDR = 1, усе вимкнено); далі ними керує лише переривання ---
    pins.pb1.into_output();
    pins.pb5.into_output();
    pins.pb6.into_output();
    pins.pb7.into_output();

    // --- Входи; читаються в перериванні через PIND ---
    pins.pd0.into_floating_input();
    pins.pd1.into_floating_input();
    pins.pd2.into_pull_up_input(); // INT0; pull-up для відкритого колектора датчика
    pins.pd4.into_floating_input();
    pins.pd5.into_floating_input();
    pins.pd6.into_floating_input();

    // --- I2C: pull-up на PC4 (SDA) / PC5 (SCL) ---
    pins.pc4.into_pull_up_input();
    pins.pc5.into_pull_up_input();

    // --- Watchdog 2 с ---
    let mut watchdog = wdt::Wdt::new(dp.WDT, &dp.CPU.mcusr());
    watchdog.start(wdt::Timeout::Ms2000).unwrap();

    // --- EEPROM: лічильник запусків і загальний об'єм ---
    let mut ee = atmega_hal::Eeprom::new(dp.EEPROM);
    let mut boots: u16 = if ee.read_byte(0) == EE_MAGIC {
        u16::from_le_bytes([ee.read_byte(1), ee.read_byte(2)])
    } else {
        0
    };
    boots = boots.wrapping_add(1);
    ee.write_byte(0, EE_MAGIC);
    let b = boots.to_le_bytes();
    ee.write_byte(1, b[0]);
    ee.write_byte(2, b[1]);
    let mut saved_total: u32 = if ee.read_byte(3) == EE_MAGIC2 {
        let mut t = [0u8; 4];
        ee.read(4, &mut t).ok();
        u32::from_le_bytes(t)
    } else {
        0
    };
    interrupt::free(|cs| CTRL.borrow(cs).borrow_mut().total_pulses = saved_total);

    // --- Таймер0: 1 мс (8 МГц / 64 / 125) ---
    dp.TC0.tccr0a().write(|w| w.wgm0().ctc());
    dp.TC0.ocr0a().write(|w| w.set(124));
    dp.TC0.tccr0b().write(|w| w.cs0().prescale_64());
    dp.TC0.timsk0().write(|w| w.ocie0a().set_bit());

    // --- INT0 (PD2): передній фронт ---
    dp.EXINT.eicra().write(|w| w.isc0().val_0x03());
    dp.EXINT.eimsk().write(|w| w.int0().set_bit());

    // SAFETY: усі спільні дані захищені interrupt::Mutex
    unsafe { interrupt::enable() };

    // ============ Далі - некритичне: усе, що нижче, не впливає на керування ============

    let i2c = RefCell::new(Twi::new(dp.TWI));
    let ping = |a: u8| i2c.borrow_mut().write(a, &[]).is_ok();
    let find = |addrs: &[u8]| addrs.iter().copied().find(|&a| ping(a));

    let mut delay = Delay::new();
    let mut lcd = find(&LCD_ADDRS).map(|a| Lcd::new(RefCellDevice::new(&i2c), Delay::new(), a));
    let mut sht_dev = RefCellDevice::new(&i2c);
    let mut sht_addr: Option<u8> = None;

    let now = millis();
    let mut service = false;
    let mut prev_stop = false;
    let mut stop_since: u32 = now;

    let mut temp: Option<i16> = None;
    let mut sht_errors: u8 = SHT_MAX_ERRORS; // до першого виміру вважаємо невідомою
    let mut sht_pending = false;
    let mut sht_t: u32 = now;
    let mut heat_on = true;

    let mut frame = Frame::new();
    let mut lcd_t: u32 = now;
    let mut lcd_reinit_t: u32 = now;

    loop {
        watchdog.feed();
        let now = millis();
        // Знімок стану керування (копія, коротка критична секція).
        let c: Control = interrupt::free(|cs| *CTRL.borrow(cs).borrow());

        // ---------------- Сервісний екран (утримання СТОП) ----------------
        if c.stop && !prev_stop {
            stop_since = now;
        }
        prev_stop = c.stop;
        if c.disp == Disp::Idle && c.stop && now.wrapping_sub(stop_since) >= SERVICE_HOLD_MS {
            service = !service;
            stop_since = now; // наступне перемикання ще через 3 с утримання
        }
        if c.disp != Disp::Idle {
            service = false;
        }

        // ---------------- Температура і обігрів ----------------
        // Після будь-якої помилки адреса скидається і датчик шукається заново
        // (0x44/0x45) з програмним скидом, тож обрив кабелю чи перезапуск
        // живлення датчика відновлюються самі.
        if sht_pending {
            if now.wrapping_sub(sht_t) >= 20 {
                sht_pending = false;
                match sht_addr.and_then(|a| sht3x::read(&mut sht_dev, a)) {
                    Some(t) => {
                        temp = Some(t);
                        sht_errors = 0;
                    }
                    None => {
                        sht_errors = sht_errors.saturating_add(1);
                        sht_addr = None;
                    }
                }
            }
        } else if now.wrapping_sub(sht_t) >= SHT_PERIOD_MS {
            sht_t = now;
            if busfix::sda_stuck() {
                busfix::recover(&mut delay);
            }
            match sht_addr {
                None => {
                    sht_addr = find(&sht3x::ADDRS);
                    match sht_addr {
                        // знайшли: скид, вимір з наступного періоду
                        Some(a) => {
                            sht3x::soft_reset(&mut sht_dev, a);
                        }
                        None => sht_errors = sht_errors.saturating_add(1),
                    }
                }
                Some(a) => {
                    if sht3x::start(&mut sht_dev, a) {
                        sht_pending = true;
                    } else {
                        sht_errors = sht_errors.saturating_add(1);
                        sht_addr = None;
                    }
                }
            }
        }
        if sht_errors >= SHT_MAX_ERRORS {
            temp = None;
            heat_on = true; // датчик несправний: гріємо про всяк випадок
        } else if let Some(t) = temp {
            if t < HEAT_ON_T10 {
                heat_on = true;
            } else if t > HEAT_OFF_T10 {
                heat_on = false;
            }
        }

        // Передати керуванню прапорці (виходи виставить переривання).
        interrupt::free(|cs| {
            let mut k = CTRL.borrow(cs).borrow_mut();
            k.service = service;
            k.heat_on = heat_on;
        });

        // ---------------- EEPROM: загальний об'єм після видачі ----------------
        if c.total_pulses != saved_total {
            saved_total = c.total_pulses;
            ee.write_byte(3, EE_MAGIC2);
            ee.write(4, &saved_total.to_le_bytes()).ok();
        }

        // ---------------- Дисплей ----------------
        // Періодично: відновити шину, перевірити дисплей і переініціалізувати його
        // (без очищення, тож не блимає); якщо відпав, шукати заново.
        if now.wrapping_sub(lcd_reinit_t) >= LCD_REINIT_MS {
            lcd_reinit_t = now;
            if busfix::sda_stuck() {
                busfix::recover(&mut delay);
            }
            let alive = lcd.as_ref().is_some_and(|l| ping(l.addr()));
            if alive {
                if let Some(l) = lcd.as_mut() {
                    l.init(false);
                }
            } else {
                lcd = find(&LCD_ADDRS).map(|a| Lcd::new(RefCellDevice::new(&i2c), Delay::new(), a));
            }
            lcd_t = now.wrapping_sub(LCD_REFRESH_MS); // одразу перемалювати
        }
        if now.wrapping_sub(lcd_t) >= LCD_REFRESH_MS {
            lcd_t = now;
            let f = &mut frame;
            f.clear();
            if service {
                // Пуск, Стоп, Нижній, Верхній, Двері + сирий лічильник імпульсів
                f.at(0, 0).text("Вх П С Н В Д  імп.");
                f.at(2, 1);
                for v in [c.start, c.stop, c.low, c.high, c.door_closed] {
                    f.put(b' ');
                    f.put(if v { b'1' } else { b'0' });
                }
                f.at(14, 1);
                ufmt::uwrite!(f, "{}", interrupt::free(|cs| PULSES.borrow(cs).get())).ok();
                f.at(0, 2).text("Всього: ");
                put_fixed2(f, centiliters(c.total_pulses));
                f.text(" л");
                f.at(0, 3).text("Запусків: ");
                ufmt::uwrite!(f, "{}", boots).ok();
            } else {
                match c.disp {
                    Disp::Idle => {
                        f.at(0, 0).text(if c.low { "Натисніть ПУСК" } else { "НЕМАЄ ВОДИ" });
                        f.at(0, 1).text("Порція: ");
                        put_fixed2(f, centiliters(PORTION_PULSES));
                        f.text(" л");
                        f.at(0, 2).text("Бак:");
                        f.text(if !c.low { "порож" } else if c.fill_on { "набір" } else { "повн." });
                        f.text(" Двері:");
                        f.text(if c.door_closed { "зачн" } else { "ВІДЧ" });
                    }
                    Disp::Run { t0 } => {
                        f.at(0, 0).text("Видача...  СТОП-стоп");
                        f.at(0, 1).text("Налито: ");
                        put_fixed2(f, centiliters(c.poured()));
                        f.text(" л");
                        f.at(0, 2);
                        ufmt::uwrite!(f, "{} с  ", now.wrapping_sub(t0) / 1000).ok();
                        ufmt::uwrite!(f, "{}.{} л/хв", c.lpm10 / 10, c.lpm10 % 10).ok();
                    }
                    Disp::Closing { why, dur, .. } | Disp::Done { why, dur, .. } => {
                        let poured = match c.disp {
                            Disp::Done { poured, .. } => poured,
                            _ => c.poured(),
                        };
                        f.at(0, 0).text(match why {
                            StopReason::Full => "Готово! Дякуємо",
                            StopReason::StopButton => "Зупинено кнопкою",
                            StopReason::NoWater => "Немає води в баці",
                            StopReason::NoFlow => "Немає протоку води",
                            StopReason::Timeout => "Ліміт часу",
                        });
                        f.at(0, 1).text("Видано: ");
                        put_fixed2(f, centiliters(poured));
                        f.text(" л");
                        f.at(0, 2);
                        ufmt::uwrite!(f, "Час: {}.{} с", dur / 1000, (dur % 1000) / 100).ok();
                    }
                }
                f.at(0, 3).text("T:");
                match temp {
                    Some(t) => {
                        put_temp(f, t);
                        f.text("C");
                    }
                    None => {
                        f.text("помилка");
                    }
                }
                f.at(10, 3).text(if heat_on { "обігр:увім" } else { "обігр:вимк" });
            }
            if let Some(l) = lcd.as_mut() {
                l.draw(f);
            }
        }
    }
}
