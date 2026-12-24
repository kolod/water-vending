//! Критична логіка: набір води в бак і видача.
//!
//! [`Control::tick`] викликається з переривання таймера кожну 1 мс, тож дисплей,
//! датчик температури, EEPROM чи проблеми на шині I2C у головному циклі
//! ніяк не затримують керування насосами і клапаном.
//! Виходи PORTB пише лише переривання (обігрів - за прапорцем із головного циклу).
//!
//! Клапан стоїть після насоса і потребує тиску, тому:
//!   старт - вмикається насос, через VALVE_ON_DELAY_MS відкривається клапан;
//!   стоп  - клапан закривається одразу (під тиском, вода зупиняється миттєво),
//!           насос вимикається через PUMP_OFF_DELAY_MS.
//!
//! Видача (доза):
//!   ПУСК            - почати дозу / продовжити після паузи;
//!   СТОП (1-ше)     - пауза: клапан закривається, насос зупиняється, доза триває
//!                     (можна поміняти ємність і натиснути ПУСК);
//!   СТОП (2-ге)     - завершити дозу (на паузі).
//! Запобіжники: ліміт об'єму і часу від останнього ПУСК -> пауза;
//! пауза без дій довше PAUSE_TIMEOUT_MS -> завершення;
//! немає води в баці / немає протоку -> аварійне завершення.

use crate::storage::Totals;

/// Імпульсів датчика протоку на літр.
pub const PULSES_PER_L: u32 = 450;
/// Ліміт безперервної видачі (від останнього ПУСК): 5 л, далі пауза. Це лише
/// запобіжник на випадок, коли ПУСК натиснули, а СТОП ні: ємності бувають
/// від 0.5 до 6 л, і за переливом стежить сам покупець.
pub const LIMIT_LITERS: u32 = 5;
const LIMIT_PULSES: u32 = LIMIT_LITERS * PULSES_PER_L;
/// Ліміт безперервної видачі за часом (резерв, якщо датчик протоку бреше), далі пауза.
/// ВИЗНАЧИТИ ЕКСПЕРИМЕНТАЛЬНО: час налиття 5 л (видно на екрані) + ~20 %.
const DISPENSE_MAX_MS: u32 = 180_000;
/// Аварійне завершення, якщо стільки часу немає жодного імпульсу протоку (0 = вимкнено).
const NO_FLOW_MS: u32 = 5_000;
/// Клапан відкривається через стільки після ввімкнення насоса видачі (набір тиску)...
const VALVE_ON_DELAY_MS: u32 = 400;
/// ...а насос вимикається через стільки після закриття клапана.
const PUMP_OFF_DELAY_MS: u32 = 400;
/// Пауза без ПУСК/СТОП довше за це завершує дозу.
pub const PAUSE_TIMEOUT_MS: u32 = 60_000;
/// Скільки показувати результат дози.
const DONE_SHOW_MS: u32 = 5_000;
/// Мінімальний інтервал між перемиканнями насоса набору
/// (і затримка першого ввімкнення після старту, поки всталяться датчики).
const FILL_MIN_SWITCH_MS: u32 = 3_000;

/// Антидребезг кнопок, датчиків рівня (хвилі у баці), дверей.
const BTN_DEBOUNCE_MS: u16 = 30;
const LEVEL_DEBOUNCE_MS: u16 = 500;
const DOOR_DEBOUNCE_MS: u16 = 100;

// Біти PIND. Активний рівень входів - 0 (замикання на GND, внутрішній pull-up).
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

/// Чому видача стала на паузу.
#[derive(Clone, Copy, PartialEq)]
pub enum PauseReason {
    Button,
    Limit,
    Timeout,
}

/// Чому доза завершилася.
#[derive(Clone, Copy, PartialEq)]
pub enum StopReason {
    /// Друге натискання СТОП.
    StopButton,
    /// Пауза без дій.
    PauseTimeout,
    NoWater,
    NoFlow,
}

#[derive(Clone, Copy, PartialEq)]
pub enum Disp {
    Idle,
    /// Видача: насос працює, клапан відкритий (через VALVE_ON_DELAY_MS).
    /// `hold` - насос ще не встиг зупинитися після паузи, тиск є,
    /// тож клапан відкривається одразу.
    Run { t0: u32, hold: bool },
    /// Пауза: клапан закрито в `t_off`, насос доробляє PUMP_OFF_DELAY_MS.
    Paused { t_off: u32, why: PauseReason },
    /// Доза завершується: клапан закрито, чекаємо вимкнення насоса.
    Closing { t_off: u32, why: StopReason },
    /// Показ результату дози.
    Done { t: u32, why: StopReason, poured: u32, pump_ms: u32 },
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
    /// Лічильник імпульсів на початку дози і на останньому ПУСК.
    dose_p0: u32,
    run_p0: u32,
    /// Час роботи насоса в поточній дозі (завершені інтервали) і початок поточного.
    dose_ms: u32,
    pump_since: Option<u32>,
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

    /// Підсумки (вода, час роботи насоса видачі); зберігає в EEPROM головний цикл.
    pub totals: Totals,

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
            dose_p0: 0,
            run_p0: 0,
            dose_ms: 0,
            pump_since: None,
            last_p: 0,
            last_pulse_t: 0,
            rate_t: 0,
            rate_p: 0,
            lpm10: 0,
            fill_on: false,
            fill_switch_t: 0,
            pump_on: false,
            valve_on: false,
            totals: Totals::zero(),
            service: false,
            heat_on: true, // до першого виміру температури
        }
    }

    /// Налито в поточній дозі (з урахуванням пауз), імпульсів.
    pub fn dose_poured(&self) -> u32 {
        self.last_p.wrapping_sub(self.dose_p0)
    }

    /// Час роботи насоса в поточній дозі, мс.
    pub fn dose_pump_ms(&self, now: u32) -> u32 {
        match self.pump_since {
            Some(t) => self.dose_ms + now.wrapping_sub(t),
            None => self.dose_ms,
        }
    }

    /// Доза відкрита (йде видача, пауза або закриття клапана).
    pub fn dose_active(&self) -> bool {
        matches!(self.disp, Disp::Run { .. } | Disp::Paused { .. } | Disp::Closing { .. })
    }

    /// Закрити поточний інтервал роботи насоса (облік часу).
    fn pump_account(&mut self, now: u32) {
        if let Some(t) = self.pump_since.take() {
            let dur = now.wrapping_sub(t);
            self.dose_ms = self.dose_ms.wrapping_add(dur);
            self.totals.add_ms(dur);
        }
    }

    /// Доза завершена: облік води і часу роботи насоса.
    fn finish(&mut self, now: u32, p: u32, why: StopReason) -> Disp {
        self.pump_account(now);
        let poured = p.wrapping_sub(self.dose_p0);
        self.totals.add_pulses(poured);
        Disp::Done { t: now, why, poured, pump_ms: self.dose_ms }
    }

    /// Один крок керування. `pind` - стан PIND, `p` - лічильник імпульсів протоку.
    /// Повертає біти виходів PORTB (у межах [`OUT_MASK`]).
    pub fn tick(&mut self, now: u32, pind: u8, p: u32) -> u8 {
        // ---- Входи (активний 0: інвертуємо, далі 1 = активний) ----
        let act = !pind;
        let start = self.db_start.update(act & IN_START != 0, now);
        let stop = self.db_stop.update(act & IN_STOP != 0, now);
        let start_pressed = start && !self.start;
        let stop_pressed = stop && !self.stop;
        self.start = start;
        self.stop = stop;
        self.low = self.db_low.update(act & IN_LOW != 0, now);
        self.high = self.db_high.update(act & IN_HIGH != 0, now);
        self.door_closed = self.db_door.update(act & IN_DOOR != 0, now);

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

        // ---- Видача ----
        self.disp = match self.disp {
            Disp::Idle | Disp::Done { .. } => {
                let shown = matches!(self.disp, Disp::Done { t, .. } if now.wrapping_sub(t) >= DONE_SHOW_MS);
                if start_pressed && self.low && !self.service {
                    // Нова доза.
                    self.dose_p0 = p;
                    self.run_p0 = p;
                    self.dose_ms = 0;
                    self.pump_since = None;
                    self.last_pulse_t = now;
                    Disp::Run { t0: now, hold: false }
                } else if shown || (stop_pressed && self.disp != Disp::Idle) {
                    Disp::Idle
                } else {
                    self.disp
                }
            }
            Disp::Run { t0, .. } => {
                let run_ms = now.wrapping_sub(t0);
                let emergency = if !self.low {
                    Some(StopReason::NoWater)
                } else if NO_FLOW_MS != 0 && now.wrapping_sub(self.last_pulse_t) >= NO_FLOW_MS {
                    Some(StopReason::NoFlow)
                } else {
                    None
                };
                let pause = if stop_pressed {
                    Some(PauseReason::Button)
                } else if p.wrapping_sub(self.run_p0) >= LIMIT_PULSES {
                    Some(PauseReason::Limit)
                } else if run_ms >= DISPENSE_MAX_MS {
                    Some(PauseReason::Timeout)
                } else {
                    None
                };
                if let Some(why) = emergency {
                    Disp::Closing { t_off: now, why }
                } else if let Some(why) = pause {
                    Disp::Paused { t_off: now, why }
                } else {
                    self.disp
                }
            }
            Disp::Paused { t_off, .. } => {
                let since = now.wrapping_sub(t_off);
                let pump_running = since < PUMP_OFF_DELAY_MS;
                if start_pressed && self.low {
                    // Продовжити ту саму дозу.
                    self.run_p0 = p;
                    self.last_pulse_t = now;
                    Disp::Run { t0: now, hold: pump_running }
                } else if stop_pressed || since >= PAUSE_TIMEOUT_MS {
                    let why = if stop_pressed { StopReason::StopButton } else { StopReason::PauseTimeout };
                    if pump_running {
                        Disp::Closing { t_off, why }
                    } else {
                        self.finish(now, p, why)
                    }
                } else {
                    self.disp
                }
            }
            Disp::Closing { t_off, why } => {
                if now.wrapping_sub(t_off) >= PUMP_OFF_DELAY_MS {
                    self.finish(now, p, why)
                } else {
                    self.disp
                }
            }
        };

        self.pump_on = match self.disp {
            Disp::Run { .. } => true,
            Disp::Paused { t_off, .. } | Disp::Closing { t_off, .. } => {
                now.wrapping_sub(t_off) < PUMP_OFF_DELAY_MS
            }
            _ => false,
        };
        self.valve_on = match self.disp {
            Disp::Run { t0, hold } => hold || now.wrapping_sub(t0) >= VALVE_ON_DELAY_MS,
            _ => false,
        };
        // Облік часу роботи насоса за фактичним станом виходу.
        match (self.pump_on, self.pump_since) {
            (true, None) => self.pump_since = Some(now),
            (false, Some(_)) => self.pump_account(now),
            _ => {}
        }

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
