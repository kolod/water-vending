//! Автомат з продажу води: ATmega328P, внутрішній RC 8 МГц.
//!
//! Входи (активний рівень 1):
//!   PD0 пуск, PD1 стоп, PD2 імпульси датчика протоку (INT0, 450 імп/л),
//!   PD4 нижній рівень у баці (1 = вода є), PD5 верхній рівень (1 = вода є),
//!   PD6 кінцевик дверей (1 = зачинені, лише індикація).
//! Виходи (1 = увімкнено):
//!   PB6 насос набору в бак, PB1 насос видачі, PB5 клапан видачі, PB7 обігрів труб.
//! I2C (PC4/PC5): дисплей HD44780 20x4 через PCF8574, датчик SHT3x.

#![no_std]
#![no_main]
#![feature(abi_avr_interrupt)]

mod charset;
mod lcd;
mod sht3x;

use core::cell::{Cell, RefCell};

use atmega_hal::i2c::Direction;
use atmega_hal::wdt;
use avr_device::interrupt::{self, Mutex};
use embedded_hal_bus::i2c::RefCellDevice;
use panic_halt as _;

use lcd::{Frame, Lcd};

// ============================== Налаштування ==============================

/// Імпульсів датчика протоку на літр.
const PULSES_PER_L: u32 = 450;
/// Порція: 5 л.
const PORTION_PULSES: u32 = 5 * PULSES_PER_L;
/// Обмеження порції за часом (резерв, якщо датчик протоку бреше).
/// ВИЗНАЧИТИ ЕКСПЕРИМЕНТАЛЬНО: час налиття 5 л (видно на екрані після видачі) + ~20 %.
const DISPENSE_MAX_MS: u32 = 180_000;
/// Аварійна зупинка, якщо стільки часу немає жодного імпульсу протоку (0 = вимкнено).
const NO_FLOW_MS: u32 = 5_000;
/// Клапан відкривається через стільки після ввімкнення насоса видачі...
const VALVE_ON_DELAY_MS: u32 = 400;
/// ...і закривається через стільки після його вимкнення.
const VALVE_OFF_DELAY_MS: u32 = 400;
/// Скільки показувати результат видачі.
const DONE_SHOW_MS: u32 = 5_000;

/// Обігрів: увімкнути нижче / вимкнути вище (десяті °C).
const HEAT_ON_T10: i16 = 30;
const HEAT_OFF_T10: i16 = 50;
/// Період виміру температури і скільки помилок поспіль = датчик несправний.
const SHT_PERIOD_MS: u32 = 2_000;
const SHT_MAX_ERRORS: u8 = 3;

/// Антидребезг кнопок, датчиків рівня (хвилі у баці), дверей.
const BTN_DEBOUNCE_MS: u16 = 30;
const LEVEL_DEBOUNCE_MS: u16 = 500;
const DOOR_DEBOUNCE_MS: u16 = 100;
/// Мінімальний інтервал між перемиканнями насоса набору.
const FILL_MIN_SWITCH_MS: u32 = 3_000;
/// Утримання СТОП у режимі очікування -> сервісний екран.
const SERVICE_HOLD_MS: u32 = 3_000;

const LCD_ADDRS: [u8; 16] = [
    0x27, 0x3F, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x38, 0x39, 0x3A, 0x3B, 0x3C, 0x3D,
    0x3E,
];
const LCD_REFRESH_MS: u32 = 250;
const LCD_REINIT_MS: u32 = 60_000;

/// EEPROM: [0]=0xA5, [1..3]=запуски u16; [3]=0x5A, [4..8]=усього імпульсів u32.
const EE_MAGIC: u8 = 0xA5;
const EE_MAGIC2: u8 = 0x5A;

type CoreClock = atmega_hal::clock::MHz8;
type Delay = atmega_hal::delay::Delay<CoreClock>;

// ========================= Переривання: час і протік =========================

static MILLIS: Mutex<Cell<u32>> = Mutex::new(Cell::new(0));
static PULSES: Mutex<Cell<u32>> = Mutex::new(Cell::new(0));

#[avr_device::interrupt(atmega328p)]
fn TIMER0_COMPA() {
    interrupt::free(|cs| {
        let c = MILLIS.borrow(cs);
        c.set(c.get().wrapping_add(1));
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

fn pulses() -> u32 {
    interrupt::free(|cs| PULSES.borrow(cs).get())
}

// ================================ Допоміжне ================================

/// Антидребезг: стан змінюється, якщо новий рівень тримається `ms` мілісекунд.
struct Debounce {
    state: bool,
    cand: bool,
    since: u32,
    ms: u16,
}

impl Debounce {
    fn new(raw: bool, ms: u16) -> Self {
        Debounce { state: raw, cand: raw, since: 0, ms }
    }

    fn update(&mut self, raw: bool, now: u32) -> bool {
        if raw != self.cand {
            self.cand = raw;
            self.since = now;
        } else if self.cand != self.state && now.wrapping_sub(self.since) >= self.ms as u32 {
            self.state = self.cand;
        }
        self.state
    }
}

#[derive(Clone, Copy, PartialEq)]
enum StopReason {
    Full,
    StopButton,
    NoWater,
    NoFlow,
    Timeout,
}

#[derive(Clone, Copy, PartialEq)]
enum Disp {
    Idle,
    /// Насос видачі працює.
    Run { t0: u32 },
    /// Насос вимкнено, чекаємо закриття клапана.
    Closing { t_off: u32, why: StopReason, poured: u32, dur: u32 },
    /// Показ результату.
    Done { t: u32, why: StopReason, poured: u32, dur: u32 },
}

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

    // --- Виходи: усе вимкнено ---
    let mut out_fill = pins.pb6.into_output(); // насос набору
    let mut out_pump = pins.pb1.into_output(); // насос видачі
    let mut out_valve = pins.pb5.into_output(); // клапан
    let mut out_heat = pins.pb7.into_output(); // обігрів

    // --- Входи ---
    let in_start = pins.pd0.into_floating_input();
    let in_stop = pins.pd1.into_floating_input();
    let _in_flow = pins.pd2.into_pull_up_input(); // INT0; pull-up для відкритого колектора датчика
    let in_low = pins.pd4.into_floating_input();
    let in_high = pins.pd5.into_floating_input();
    let in_door = pins.pd6.into_floating_input();

    // --- Watchdog 2 с ---
    let mut watchdog = wdt::Wdt::new(dp.WDT, &dp.CPU.mcusr());
    watchdog.start(wdt::Timeout::Ms2000).unwrap();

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

    // --- EEPROM ---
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
    let mut total_pulses: u32 = if ee.read_byte(3) == EE_MAGIC2 {
        let mut t = [0u8; 4];
        ee.read(4, &mut t).ok();
        u32::from_le_bytes(t)
    } else {
        0
    };

    // --- I2C (PC4 = SDA, PC5 = SCL), спільна шина ---
    let i2c = RefCell::new(atmega_hal::I2c::<CoreClock>::new(
        dp.TWI,
        pins.pc4.into_pull_up_input(),
        pins.pc5.into_pull_up_input(),
        100_000,
    ));
    let find = |addrs: &[u8]| {
        addrs
            .iter()
            .copied()
            .find(|&a| i2c.borrow_mut().ping_device(a, Direction::Write).unwrap_or(false))
    };

    let mut lcd = find(&LCD_ADDRS).map(|a| Lcd::new(RefCellDevice::new(&i2c), Delay::new(), a));
    let mut sht_addr = find(&sht3x::ADDRS);
    let mut sht_dev = RefCellDevice::new(&i2c);

    // --- Стан ---
    let now = millis();
    let mut btn_start = Debounce::new(in_start.is_high(), BTN_DEBOUNCE_MS);
    let mut btn_stop = Debounce::new(in_stop.is_high(), BTN_DEBOUNCE_MS);
    let mut lvl_low = Debounce::new(in_low.is_high(), LEVEL_DEBOUNCE_MS);
    let mut lvl_high = Debounce::new(in_high.is_high(), LEVEL_DEBOUNCE_MS);
    let mut door = Debounce::new(in_door.is_high(), DOOR_DEBOUNCE_MS);
    let mut prev_start = btn_start.state;
    let mut prev_stop = btn_stop.state;
    let mut stop_since: u32 = now;
    let mut service = false;

    let mut disp = Disp::Idle;
    let mut last_pulse_cnt: u32 = 0;
    let mut last_pulse_t: u32 = now;
    let mut rate_t: u32 = now;
    let mut rate_p: u32 = 0;
    let mut lpm10: u32 = 0; // десяті л/хв

    let mut fill_on = false;
    let mut fill_switch_t: u32 = now.wrapping_sub(FILL_MIN_SWITCH_MS);

    let mut temp: Option<i16> = None;
    let mut sht_errors: u8 = SHT_MAX_ERRORS; // до першого виміру вважаємо невідомою
    let mut sht_pending = false;
    let mut sht_t: u32 = now;
    let mut heat_on = false;

    let mut frame = Frame::new();
    let mut lcd_t: u32 = now;
    let mut lcd_reinit_t: u32 = now;

    loop {
        watchdog.feed();
        let now = millis();

        // ---------------- Входи ----------------
        let start = btn_start.update(in_start.is_high(), now);
        let stop = btn_stop.update(in_stop.is_high(), now);
        let low = lvl_low.update(in_low.is_high(), now);
        let high = lvl_high.update(in_high.is_high(), now);
        let door_closed = door.update(in_door.is_high(), now);
        let start_pressed = start && !prev_start;
        let stop_pressed = stop && !prev_stop;
        if stop && !prev_stop {
            stop_since = now;
        }
        prev_start = start;
        prev_stop = stop;

        // ---------------- Набір у бак (PB6) ----------------
        let want_fill = !high;
        if want_fill != fill_on && now.wrapping_sub(fill_switch_t) >= FILL_MIN_SWITCH_MS {
            fill_on = want_fill;
            fill_switch_t = now;
        }

        // ---------------- Видача (PB1 + клапан PB5) ----------------
        let p = pulses();
        if p != last_pulse_cnt {
            last_pulse_cnt = p;
            last_pulse_t = now;
        }
        if now.wrapping_sub(rate_t) >= 1000 {
            lpm10 = p.wrapping_sub(rate_p) * 600 / PULSES_PER_L;
            rate_p = p;
            rate_t = now;
        }

        disp = match disp {
            Disp::Idle | Disp::Done { .. } => {
                let timeout = matches!(disp, Disp::Done { t, .. } if now.wrapping_sub(t) >= DONE_SHOW_MS);
                if start_pressed && low && !service {
                    interrupt::free(|cs| PULSES.borrow(cs).set(0));
                    last_pulse_cnt = 0;
                    last_pulse_t = now;
                    rate_p = 0;
                    lpm10 = 0;
                    Disp::Run { t0: now }
                } else if timeout {
                    Disp::Idle
                } else {
                    disp
                }
            }
            Disp::Run { t0 } => {
                let dur = now.wrapping_sub(t0);
                let why = if !low {
                    Some(StopReason::NoWater)
                } else if stop_pressed {
                    Some(StopReason::StopButton)
                } else if p >= PORTION_PULSES {
                    Some(StopReason::Full)
                } else if dur >= DISPENSE_MAX_MS {
                    Some(StopReason::Timeout)
                } else if NO_FLOW_MS != 0 && now.wrapping_sub(last_pulse_t) >= NO_FLOW_MS {
                    Some(StopReason::NoFlow)
                } else {
                    None
                };
                match why {
                    Some(why) => Disp::Closing { t_off: now, why, poured: p, dur },
                    None => disp,
                }
            }
            Disp::Closing { t_off, why, dur, .. } => {
                if now.wrapping_sub(t_off) >= VALVE_OFF_DELAY_MS {
                    // Враховуємо і те, що дотекло, поки клапан був відкритий.
                    let poured = pulses();
                    total_pulses = total_pulses.wrapping_add(poured);
                    ee.write_byte(3, EE_MAGIC2);
                    ee.write(4, &total_pulses.to_le_bytes()).ok();
                    Disp::Done { t: now, why, poured, dur }
                } else {
                    disp
                }
            }
        };

        let pump_on = matches!(disp, Disp::Run { .. });
        let valve_on = match disp {
            Disp::Run { t0 } => now.wrapping_sub(t0) >= VALVE_ON_DELAY_MS,
            Disp::Closing { .. } => true,
            _ => false,
        };

        // ---------------- Температура і обігрів (PB7) ----------------
        if sht_pending {
            if now.wrapping_sub(sht_t) >= 20 {
                sht_pending = false;
                match sht_addr.and_then(|a| sht3x::read(&mut sht_dev, a)) {
                    Some(t) => {
                        temp = Some(t);
                        sht_errors = 0;
                    }
                    None => sht_errors = sht_errors.saturating_add(1),
                }
            }
        } else if now.wrapping_sub(sht_t) >= SHT_PERIOD_MS {
            sht_t = now;
            if sht_addr.is_none() {
                sht_addr = find(&sht3x::ADDRS);
            }
            match sht_addr {
                Some(a) if sht3x::start(&mut sht_dev, a) => sht_pending = true,
                _ => sht_errors = sht_errors.saturating_add(1),
            }
        }
        let sht_ok = sht_errors < SHT_MAX_ERRORS;
        if !sht_ok {
            temp = None;
            heat_on = true; // датчик несправний: гріємо про всяк випадок
        } else if let Some(t) = temp {
            if t < HEAT_ON_T10 {
                heat_on = true;
            } else if t > HEAT_OFF_T10 {
                heat_on = false;
            }
        }

        // ---------------- Застосування виходів ----------------
        if fill_on { out_fill.set_high() } else { out_fill.set_low() }
        if pump_on { out_pump.set_high() } else { out_pump.set_low() }
        if valve_on { out_valve.set_high() } else { out_valve.set_low() }
        if heat_on { out_heat.set_high() } else { out_heat.set_low() }

        // ---------------- Сервісний екран (утримання СТОП) ----------------
        if matches!(disp, Disp::Idle) && stop && now.wrapping_sub(stop_since) >= SERVICE_HOLD_MS {
            service = !service;
            stop_since = now; // наступне перемикання ще через 3 с утримання
        }
        if !matches!(disp, Disp::Idle) {
            service = false;
        }

        // ---------------- Дисплей ----------------
        if now.wrapping_sub(lcd_reinit_t) >= LCD_REINIT_MS {
            lcd_reinit_t = now;
            match lcd.as_mut() {
                Some(l) => l.init(),
                None => {
                    lcd = find(&LCD_ADDRS)
                        .map(|a| Lcd::new(RefCellDevice::new(&i2c), Delay::new(), a))
                }
            }
            lcd_t = now.wrapping_sub(LCD_REFRESH_MS);
        }
        if now.wrapping_sub(lcd_t) >= LCD_REFRESH_MS {
            lcd_t = now;
            let f = &mut frame;
            f.clear();
            if service {
                // Пуск, Стоп, Нижній, Верхній, Двері + сирий лічильник імпульсів
                f.at(0, 0).text("Вх П С Н В Д  імп.");
                f.at(2, 1);
                for v in [start, stop, low, high, door_closed] {
                    f.put(b' ');
                    f.put(if v { b'1' } else { b'0' });
                }
                f.at(14, 1);
                ufmt::uwrite!(f, "{}", p).ok();
                f.at(0, 2).text("Всього: ");
                put_fixed2(f, centiliters(total_pulses));
                f.text(" л");
                f.at(0, 3).text("Запусків: ");
                ufmt::uwrite!(f, "{}", boots).ok();
            } else {
                match disp {
                    Disp::Idle => {
                        f.at(0, 0).text(if low { "Натисніть ПУСК" } else { "НЕМАЄ ВОДИ" });
                        f.at(0, 1).text("Порція: ");
                        put_fixed2(f, centiliters(PORTION_PULSES));
                        f.text(" л");
                    }
                    Disp::Run { t0 } => {
                        f.at(0, 0).text("Видача...  СТОП-стоп");
                        f.at(0, 1).text("Налито: ");
                        put_fixed2(f, centiliters(p));
                        f.text(" л");
                        f.at(0, 2);
                        ufmt::uwrite!(f, "{} с  ", now.wrapping_sub(t0) / 1000).ok();
                        ufmt::uwrite!(f, "{}.{} л/хв", lpm10 / 10, lpm10 % 10).ok();
                    }
                    Disp::Closing { why, poured, dur, .. } | Disp::Done { why, poured, dur, .. } => {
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
                if matches!(disp, Disp::Idle) {
                    f.at(0, 2).text("Бак:");
                    f.text(if !low { "порож" } else if fill_on { "набір" } else { "повн." });
                    f.text(" Двері:");
                    f.text(if door_closed { "зачн" } else { "ВІДЧ" });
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
                l.flush(f);
            }
        }
    }
}
