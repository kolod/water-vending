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
//! Видача (доза), екрани і діаграма станів - `docs/screens.md`:
//!   ПУСК            - почати дозу / продовжити після паузи;
//!   СТОП (1-ше)     - пауза: клапан закривається, насос зупиняється, доза триває
//!                     (можна поміняти ємність і натиснути ПУСК);
//!   СТОП (2-ге)     - завершити дозу (на паузі).
//! Запобіжники: ліміт об'єму і часу від останнього ПУСК -> пауза;
//! пауза без дій довше PAUSE_TIMEOUT_MS -> завершення;
//! немає протоку -> аварія, доза не завершена (ПУСК - спробувати ще раз);
//! немає води в баці -> аварія, доза завершена.
//!
//! Несправність датчиків рівня: верхній каже «вода є», а нижній «води немає»
//! (фізично неможливо) довше LEVEL_FAULT_MS. Тоді набір вимкнено (не ризикуємо
//! переливом), видача заблокована (нижній - захист від сухого ходу). Знімається
//! сама, щойно датчики знову узгоджені.
//!
//! Уся вода, що пройшла через датчик протоку, одразу додається в підсумки,
//! час роботи насоса - щойно насос вимикається.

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
pub const DISPENSE_MAX_MS: u32 = 180_000;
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
/// Скільки показувати аварію (якщо причина не зникла раніше).
const ALARM_SHOW_MS: u32 = 10_000;
/// Довге натискання СТОП (вхід/вихід сервісу); коротше - коротке натискання.
pub const LONG_PRESS_MS: u32 = 3_000;
/// Скільки має триматися неузгодженість датчиків рівня, щоб вважати їх несправними
/// (хвилі в баці не спрацьовують).
const LEVEL_FAULT_MS: u32 = 10_000;
/// Мінімальний інтервал між перемиканнями насоса набору
/// (і затримка першого ввімкнення після старту, поки всталяться датчики).
const FILL_MIN_SWITCH_MS: u32 = 3_000;

/// Антидребезг кнопок, датчиків рівня (хвилі у баці), дверей.
const BTN_DEBOUNCE_MS: u16 = 30;
const LEVEL_DEBOUNCE_MS: u16 = 500;
const DOOR_DEBOUNCE_MS: u16 = 100;

// Біти PIND. Активний рівень входів - 0 (замикання на GND, підтяжки на платі).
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
/// Виходи з активним рівнем 0: насос набору (0 = увімкнено). Решта: 1 = увімкнено.
pub const OUT_INVERTED: u8 = OUT_FILL;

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
pub enum Disp {
    /// Екран 1: очікування.
    Idle,
    /// Екран 2: видача. Насос працює, клапан відкривається через VALVE_ON_DELAY_MS.
    /// `hold` - насос ще не встиг зупинитися після паузи, тиск є,
    /// тож клапан відкривається одразу.
    Run { t0: u32, hold: bool },
    /// Екран 3: пауза (СТОП, ліміт об'єму або часу) з моменту `t`, доза триває.
    Paused { t: u32 },
    /// Екран 5: немає протоку з моменту `t`, доза триває (ПУСК - ще раз).
    NoFlow { t: u32 },
    /// Екран 4: доза завершена успішно в `t`.
    Done { t: u32 },
    /// Екран 5: вода в баці закінчилася в `t`, доза завершена.
    NoWater { t: u32 },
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
    /// Несправність датчиків рівня (верхній «вода є», нижній «немає»).
    pub level_fault: bool,
    level_odd_t: u32,
    /// Коли СТОП востаннє натиснули (для довгого натискання).
    pub stop_t: u32,
    /// Лічильник коротких натискань СТОП (відпущено раніше LONG_PRESS_MS), по колу.
    pub stop_clicks: u8,

    pub disp: Disp,
    /// Лічильник імпульсів на початку дози і на останньому ПУСК.
    dose_p0: u32,
    run_p0: u32,
    /// Час роботи насоса в поточній дозі (завершені інтервали) і початок поточного.
    dose_ms: u32,
    pump_since: Option<u32>,
    /// Коли закрито клапан (вихід з видачі): насос доробляє PUMP_OFF_DELAY_MS.
    valve_off_t: u32,
    last_p: u32,
    last_pulse_t: u32,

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
            level_fault: false,
            level_odd_t: 0,
            stop_t: 0,
            stop_clicks: 0,
            disp: Disp::Idle,
            dose_p0: 0,
            run_p0: 0,
            dose_ms: 0,
            pump_since: None,
            valve_off_t: 0,
            last_p: 0,
            last_pulse_t: 0,
            fill_on: false,
            fill_switch_t: 0,
            pump_on: false,
            valve_on: false,
            totals: Totals::zero(),
            service: false,
            heat_on: true, // до першого виміру температури
        }
    }

    /// Налито в поточній (або щойно завершеній) дозі разом з паузами, імпульсів.
    pub fn dose_poured(&self) -> u32 {
        self.last_p.wrapping_sub(self.dose_p0)
    }

    /// Час роботи насоса в поточній (або щойно завершеній) дозі, мс.
    pub fn dose_pump_ms(&self, now: u32) -> u32 {
        match self.pump_since {
            Some(t) => self.dose_ms + now.wrapping_sub(t),
            None => self.dose_ms,
        }
    }

    /// Доза відкрита (видача, пауза або аварія «немає протоку»).
    pub fn dose_active(&self) -> bool {
        matches!(self.disp, Disp::Run { .. } | Disp::Paused { .. } | Disp::NoFlow { .. })
    }

    /// Закрити поточний інтервал роботи насоса (облік часу).
    fn pump_account(&mut self, now: u32) {
        if let Some(t) = self.pump_since.take() {
            let dur = now.wrapping_sub(t);
            self.dose_ms = self.dose_ms.wrapping_add(dur);
            self.totals.add_ms(dur);
        }
    }

    /// Нова доза.
    fn new_dose(&mut self, now: u32, p: u32) -> Disp {
        // Насос міг ще доробляти після попередньої дози: її час закриваємо.
        self.pump_account(now);
        self.dose_ms = 0;
        self.dose_p0 = p;
        self.run(now, p)
    }

    /// Видача (нова доза або продовження).
    fn run(&mut self, now: u32, p: u32) -> Disp {
        self.run_p0 = p;
        self.last_pulse_t = now;
        Disp::Run { t0: now, hold: self.pump_on }
    }

    /// Один крок керування. `pind` - стан PIND, `p` - лічильник імпульсів протоку.
    /// Повертає рівні виходів PORTB (у межах [`OUT_MASK`], з урахуванням [`OUT_INVERTED`]).
    pub fn tick(&mut self, now: u32, pind: u8, p: u32) -> u8 {
        // ---- Входи (активний 0: інвертуємо, далі 1 = активний) ----
        let act = !pind;
        let start = self.db_start.update(act & IN_START != 0, now);
        let stop = self.db_stop.update(act & IN_STOP != 0, now);
        let start_pressed = start && !self.start && !self.service;
        let stop_pressed = stop && !self.stop;
        if stop_pressed {
            self.stop_t = now;
        } else if !stop && self.stop && now.wrapping_sub(self.stop_t) < LONG_PRESS_MS {
            self.stop_clicks = self.stop_clicks.wrapping_add(1);
        }
        self.start = start;
        self.stop = stop;
        self.low = self.db_low.update(act & IN_LOW != 0, now);
        self.high = self.db_high.update(act & IN_HIGH != 0, now);
        self.door_closed = self.db_door.update(act & IN_DOOR != 0, now);
        let can_start = start_pressed && self.low;

        // ---- Узгодженість датчиків рівня ----
        if self.high && !self.low {
            if now.wrapping_sub(self.level_odd_t) >= LEVEL_FAULT_MS {
                self.level_fault = true;
            }
        } else {
            self.level_odd_t = now;
            self.level_fault = false;
        }

        // ---- Набір у бак: поки верхній рівень = 0 (і датчики справні) ----
        let want_fill = !self.high && !self.level_fault;
        if want_fill != self.fill_on && now.wrapping_sub(self.fill_switch_t) >= FILL_MIN_SWITCH_MS {
            self.fill_on = want_fill;
            self.fill_switch_t = now;
        }

        // ---- Протік: уся вода через датчик - у підсумки ----
        if p != self.last_p {
            self.totals.add_pulses(p.wrapping_sub(self.last_p));
            self.last_p = p;
            self.last_pulse_t = now;
        }

        // ---- Видача ----
        let was_run = matches!(self.disp, Disp::Run { .. });
        self.disp = match self.disp {
            Disp::Idle => {
                if can_start {
                    self.new_dose(now, p)
                } else {
                    self.disp
                }
            }
            Disp::Run { t0, .. } => {
                if !self.low {
                    Disp::NoWater { t: now }
                } else if NO_FLOW_MS != 0 && now.wrapping_sub(self.last_pulse_t) >= NO_FLOW_MS {
                    Disp::NoFlow { t: now }
                } else if stop_pressed
                    || p.wrapping_sub(self.run_p0) >= LIMIT_PULSES
                    || now.wrapping_sub(t0) >= DISPENSE_MAX_MS
                {
                    Disp::Paused { t: now }
                } else {
                    self.disp
                }
            }
            Disp::Paused { t } => {
                if can_start {
                    self.run(now, p)
                } else if stop_pressed || now.wrapping_sub(t) >= PAUSE_TIMEOUT_MS {
                    Disp::Done { t: now }
                } else {
                    self.disp
                }
            }
            Disp::NoFlow { t } => {
                if can_start {
                    self.run(now, p)
                } else if !self.low {
                    Disp::NoWater { t: now }
                } else if stop_pressed || now.wrapping_sub(t) >= ALARM_SHOW_MS {
                    Disp::Idle
                } else {
                    self.disp
                }
            }
            Disp::Done { t } => {
                if can_start {
                    self.new_dose(now, p)
                } else if stop_pressed || now.wrapping_sub(t) >= DONE_SHOW_MS {
                    Disp::Idle
                } else {
                    self.disp
                }
            }
            Disp::NoWater { t } => {
                if stop_pressed || self.low || now.wrapping_sub(t) >= ALARM_SHOW_MS {
                    Disp::Idle
                } else {
                    self.disp
                }
            }
        };
        let is_run = matches!(self.disp, Disp::Run { .. });
        if was_run && !is_run {
            self.valve_off_t = now;
        }

        // Клапан лише у видачі; насос - у видачі й ще PUMP_OFF_DELAY_MS після неї.
        self.pump_on = is_run || (self.pump_on && now.wrapping_sub(self.valve_off_t) < PUMP_OFF_DELAY_MS);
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
        out ^ OUT_INVERTED
    }
}
