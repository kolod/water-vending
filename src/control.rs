//! Критична логіка: набір води в бак і видача.
//!
//! [`Control::tick`] викликається з переривання таймера кожну 1 мс, тож дисплей,
//! датчик температури, EEPROM чи проблеми на шині I2C у головному циклі
//! ніяк не затримують керування насосами і клапаном.
//! Виходи PORTB пише лише переривання (обігрів - за прапорцем із головного циклу).

/// Імпульсів датчика протоку на літр.
pub const PULSES_PER_L: u32 = 450;
/// Порція: 5 л.
pub const PORTION_PULSES: u32 = 5 * PULSES_PER_L;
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
/// Мінімальний інтервал між перемиканнями насоса набору
/// (і затримка першого ввімкнення після старту, поки всталяться датчики).
const FILL_MIN_SWITCH_MS: u32 = 3_000;

/// Антидребезг кнопок, датчиків рівня (хвилі у баці), дверей.
const BTN_DEBOUNCE_MS: u16 = 30;
const LEVEL_DEBOUNCE_MS: u16 = 500;
const DOOR_DEBOUNCE_MS: u16 = 100;

// Біти PIND
const IN_START: u8 = 1 << 0;
const IN_STOP: u8 = 1 << 1;
const IN_LOW: u8 = 1 << 4;
const IN_HIGH: u8 = 1 << 5;
const IN_DOOR: u8 = 1 << 6;

// Біти PORTB
pub const OUT_PUMP: u8 = 1 << 1;
pub const OUT_VALVE: u8 = 1 << 5;
pub const OUT_FILL: u8 = 1 << 6;
pub const OUT_HEAT: u8 = 1 << 7;
pub const OUT_MASK: u8 = OUT_PUMP | OUT_VALVE | OUT_FILL | OUT_HEAT;

/// Антидребезг: стан змінюється, якщо новий рівень тримається `ms` мілісекунд.
#[derive(Clone, Copy)]
struct Debounce {
    state: bool,
    cand: bool,
    since: u32,
    ms: u16,
}

impl Debounce {
    const fn new(ms: u16) -> Self {
        Debounce { state: false, cand: false, since: 0, ms }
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
pub enum StopReason {
    Full,
    StopButton,
    NoWater,
    NoFlow,
    Timeout,
}

#[derive(Clone, Copy, PartialEq)]
pub enum Disp {
    Idle,
    /// Насос видачі працює.
    Run { t0: u32 },
    /// Насос вимкнено, чекаємо закриття клапана.
    Closing { t_off: u32, why: StopReason, dur: u32 },
    /// Показ результату.
    Done { t: u32, why: StopReason, poured: u32, dur: u32 },
}

#[derive(Clone, Copy)]
pub struct Control {
    db_start: Debounce,
    db_stop: Debounce,
    db_low: Debounce,
    db_high: Debounce,
    db_door: Debounce,
    pub start: bool,
    pub stop: bool,
    pub low: bool,
    pub high: bool,
    pub door_closed: bool,

    pub disp: Disp,
    p0: u32,
    last_p: u32,
    last_pulse_t: u32,
    rate_t: u32,
    rate_p: u32,
    /// Швидкість протоку, десяті л/хв.
    pub lpm10: u32,

    pub fill_on: bool,
    fill_switch_t: u32,
    pub pump_on: bool,
    pub valve_on: bool,

    /// Усього видано (імпульсів), зберігається в EEPROM головним циклом.
    pub total_pulses: u32,

    // Задаються головним циклом:
    /// Сервісний екран: ПУСК ігнорується.
    pub service: bool,
    pub heat_on: bool,
}

impl Control {
    pub const fn new() -> Self {
        Control {
            db_start: Debounce::new(BTN_DEBOUNCE_MS),
            db_stop: Debounce::new(BTN_DEBOUNCE_MS),
            db_low: Debounce::new(LEVEL_DEBOUNCE_MS),
            db_high: Debounce::new(LEVEL_DEBOUNCE_MS),
            db_door: Debounce::new(DOOR_DEBOUNCE_MS),
            start: false,
            stop: false,
            low: false,
            high: false,
            door_closed: false,
            disp: Disp::Idle,
            p0: 0,
            last_p: 0,
            last_pulse_t: 0,
            rate_t: 0,
            rate_p: 0,
            lpm10: 0,
            fill_on: false,
            fill_switch_t: 0,
            pump_on: false,
            valve_on: false,
            total_pulses: 0,
            service: false,
            heat_on: true, // до першого виміру температури
        }
    }

    /// Налито в поточній/останній видачі, імпульсів.
    pub fn poured(&self) -> u32 {
        self.last_p.wrapping_sub(self.p0)
    }

    /// Один крок керування. `pind` - стан PIND, `p` - лічильник імпульсів протоку.
    /// Повертає біти виходів PORTB (у межах [`OUT_MASK`]).
    pub fn tick(&mut self, now: u32, pind: u8, p: u32) -> u8 {
        // ---- Входи ----
        let start = self.db_start.update(pind & IN_START != 0, now);
        let stop = self.db_stop.update(pind & IN_STOP != 0, now);
        let start_pressed = start && !self.start;
        let stop_pressed = stop && !self.stop;
        self.start = start;
        self.stop = stop;
        self.low = self.db_low.update(pind & IN_LOW != 0, now);
        self.high = self.db_high.update(pind & IN_HIGH != 0, now);
        self.door_closed = self.db_door.update(pind & IN_DOOR != 0, now);

        // ---- Набір у бак: поки верхній рівень = 0 ----
        let want_fill = !self.high;
        if want_fill != self.fill_on && now.wrapping_sub(self.fill_switch_t) >= FILL_MIN_SWITCH_MS {
            self.fill_on = want_fill;
            self.fill_switch_t = now;
        }

        // ---- Протік ----
        if p != self.last_p {
            self.last_p = p;
            self.last_pulse_t = now;
        }
        if now.wrapping_sub(self.rate_t) >= 1000 {
            self.lpm10 = p.wrapping_sub(self.rate_p) * 600 / PULSES_PER_L;
            self.rate_p = p;
            self.rate_t = now;
        }
        let poured = p.wrapping_sub(self.p0);

        // ---- Видача ----
        self.disp = match self.disp {
            Disp::Idle | Disp::Done { .. } => {
                let shown = matches!(self.disp, Disp::Done { t, .. } if now.wrapping_sub(t) >= DONE_SHOW_MS);
                if start_pressed && self.low && !self.service {
                    self.p0 = p;
                    self.last_pulse_t = now;
                    Disp::Run { t0: now }
                } else if shown {
                    Disp::Idle
                } else {
                    self.disp
                }
            }
            Disp::Run { t0 } => {
                let dur = now.wrapping_sub(t0);
                let why = if !self.low {
                    Some(StopReason::NoWater)
                } else if stop_pressed {
                    Some(StopReason::StopButton)
                } else if poured >= PORTION_PULSES {
                    Some(StopReason::Full)
                } else if dur >= DISPENSE_MAX_MS {
                    Some(StopReason::Timeout)
                } else if NO_FLOW_MS != 0 && now.wrapping_sub(self.last_pulse_t) >= NO_FLOW_MS {
                    Some(StopReason::NoFlow)
                } else {
                    None
                };
                match why {
                    Some(why) => Disp::Closing { t_off: now, why, dur },
                    None => self.disp,
                }
            }
            Disp::Closing { t_off, why, dur } => {
                if now.wrapping_sub(t_off) >= VALVE_OFF_DELAY_MS {
                    // Враховуємо і те, що дотекло, поки клапан був відкритий.
                    self.total_pulses = self.total_pulses.wrapping_add(poured);
                    Disp::Done { t: now, why, poured, dur }
                } else {
                    self.disp
                }
            }
        };

        self.pump_on = matches!(self.disp, Disp::Run { .. });
        self.valve_on = match self.disp {
            Disp::Run { t0 } => now.wrapping_sub(t0) >= VALVE_ON_DELAY_MS,
            Disp::Closing { .. } => true,
            _ => false,
        };

        let mut out = 0;
        if self.fill_on {
            out |= OUT_FILL;
        }
        if self.pump_on {
            out |= OUT_PUMP;
        }
        if self.valve_on {
            out |= OUT_VALVE;
        }
        if self.heat_on {
            out |= OUT_HEAT;
        }
        out
    }
}
