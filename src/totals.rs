//! Підсумки ресурсу (без залежностей від заліза, тестується на ПК).

use crate::control::PULSES_PER_L;

/// Підсумки: видана вода і час роботи насоса видачі.
#[derive(Clone, Copy, PartialEq, Default)]
pub struct Totals {
    pub liters: u32,
    pub rem_pulses: u16,
    pub pump_s: u32,
    pub pump_ms: u16,
}

impl Totals {
    pub const fn zero() -> Self {
        Totals { liters: 0, rem_pulses: 0, pump_s: 0, pump_ms: 0 }
    }

    pub fn add_pulses(&mut self, p: u32) {
        let t = self.rem_pulses as u32 + p;
        self.liters = self.liters.wrapping_add(t / PULSES_PER_L);
        self.rem_pulses = (t % PULSES_PER_L) as u16;
    }

    pub fn add_ms(&mut self, ms: u32) {
        let t = self.pump_ms as u32 + ms;
        self.pump_s = self.pump_s.wrapping_add(t / 1000);
        self.pump_ms = (t % 1000) as u16;
    }

    /// Сотні літра понад цілі літри (0..99).
    pub fn centi(&self) -> u32 {
        self.rem_pulses as u32 * 100 / PULSES_PER_L
    }
}
