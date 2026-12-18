//! Лічильники ресурсу в EEPROM з вирівнюванням зносу.
//!
//! EEPROM витримує ~100 000 записів на комірку. Підсумки зберігаються після кожної
//! видачі, тому вони пишуться по колу в 63 слоти по 16 байт (~6.3 млн збережень).
//! Кожен слот має номер запису і CRC: при завантаженні береться найновіший цілий,
//! тож зникнення живлення посеред запису не псує дані (лишається попередній).
//!
//! Зношені комірки: після запису слот читається назад; якщо дані не збіглися,
//! слот позначається зношеним, пропускається надалі, а запис повторюється в
//! наступному. Мітки зношених слотів живуть у RAM: після перезапуску битий слот
//! знову виявиться при першому ж записі (це коштує один зайвий запис).
//! Слот, що «забув» дані пізніше, відсіюється за CRC при завантаженні.
//!
//! Карта EEPROM (1024 байти):
//!   0..16    заголовок: [0]=0xA5, [1..3]=лічильник запусків u16
//!   16..1024 63 слоти:  [0..4]   номер запису u32 (за життя EEPROM не переповнюється,
//!                                тож найновіший = найбільший, без порівнянь «по колу»)
//!                       [4..8]   видано, цілих літрів u32 (до 4.29 млрд л)
//!                       [8..12]  робота насоса видачі, секунд u32 (> 136 років)
//!                       [12..15] 24 біти: залишок імпульсів (9 біт, < 450) |
//!                                залишок мс (10 біт, < 1000) << 9; старші 5 біт = 0
//!                                (стерта EEPROM дає 1 -> слот недійсний)
//!                       [15]     CRC-8 байтів 0..15

use crate::control::PULSES_PER_L;
use crate::sht3x::crc8;
pub use crate::totals::Totals;

type Eeprom = atmega_hal::Eeprom;

const SLOT_BASE: u16 = 16;
const SLOT_SIZE: u16 = 16;
const SLOTS: u16 = (1024 - SLOT_BASE) / SLOT_SIZE; // 63

pub struct Store {
    idx: u16,
    pub seq: u32,
    /// Біт i = слот i зношений.
    bad: u64,
}

fn encode(seq: u32, t: &Totals) -> [u8; 16] {
    let mut b = [0u8; 16];
    b[0..4].copy_from_slice(&seq.to_le_bytes());
    b[4..8].copy_from_slice(&t.liters.to_le_bytes());
    b[8..12].copy_from_slice(&t.pump_s.to_le_bytes());
    let packed = (t.rem_pulses as u32 & 0x1FF) | ((t.pump_ms as u32 & 0x3FF) << 9);
    b[12..15].copy_from_slice(&packed.to_le_bytes()[0..3]);
    b[15] = crc8(&b[0..15]);
    b
}

fn decode(b: &[u8; 16]) -> Option<(u32, Totals)> {
    if crc8(&b[0..15]) != b[15] {
        return None;
    }
    let packed = u32::from_le_bytes([b[12], b[13], b[14], 0]);
    if packed >> 19 != 0 {
        return None;
    }
    let t = Totals {
        liters: u32::from_le_bytes([b[4], b[5], b[6], b[7]]),
        rem_pulses: (packed & 0x1FF) as u16,
        pump_s: u32::from_le_bytes([b[8], b[9], b[10], b[11]]),
        pump_ms: ((packed >> 9) & 0x3FF) as u16,
    };
    if t.rem_pulses as u32 >= PULSES_PER_L || t.pump_ms >= 1000 {
        return None;
    }
    Some((u32::from_le_bytes([b[0], b[1], b[2], b[3]]), t))
}

impl Store {
    /// Знаходить найновіший цілий слот.
    pub fn load(ee: &mut Eeprom) -> (Store, Totals) {
        let mut best: Option<(u16, u32, Totals)> = None; // (idx, seq, totals)
        for i in 0..SLOTS {
            let mut b = [0u8; 16];
            if ee.read(SLOT_BASE + i * SLOT_SIZE, &mut b).is_err() {
                continue;
            }
            if let Some((seq, t)) = decode(&b) {
                if best.is_none_or(|(_, bs, _)| seq > bs) {
                    best = Some((i, seq, t));
                }
            }
        }
        match best {
            Some((idx, seq, t)) => (Store { idx, seq, bad: 0 }, t),
            None => (Store { idx: SLOTS - 1, seq: 0, bad: 0 }, Totals::zero()),
        }
    }

    /// Пише підсумки в наступний справний слот по колу з перевіркою читанням.
    /// Повертає false, якщо записати не вдалося в жоден слот.
    pub fn save(&mut self, ee: &mut Eeprom, t: &Totals) -> bool {
        let rec = encode(self.seq.wrapping_add(1), t);
        for _ in 0..SLOTS {
            self.idx = (self.idx + 1) % SLOTS;
            let bit = 1u64 << self.idx;
            if self.bad & bit != 0 {
                continue;
            }
            let addr = SLOT_BASE + self.idx * SLOT_SIZE;
            let mut back = [0u8; 16];
            let ok = ee.write(addr, &rec).is_ok() && ee.read(addr, &mut back).is_ok() && back == rec;
            if ok {
                self.seq = self.seq.wrapping_add(1);
                return true;
            }
            self.bad |= bit;
        }
        false
    }

    /// Скільки слотів виявлено зношеними (з моменту запуску).
    pub fn bad_slots(&self) -> u32 {
        self.bad.count_ones()
    }
}
