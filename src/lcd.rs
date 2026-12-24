//! HD44780 20x4 (4-бітний режим) через I2C-розширювач PCF8574.
//!
//! Розводка типового модуля-перехідника:
//! P0 = RS, P1 = RW (завжди 0), P2 = E, P3 = підсвітка, P4..P7 = D4..D7.
//!
//! Екран малюється у [`Frame`], а [`Lcd::draw`] щоразу виводить його повністю.

use core::convert::Infallible;
use embedded_hal::{delay::DelayNs, i2c::I2c};

use crate::charset;

const RS: u8 = 0x01;
const EN: u8 = 0x04;
const BL: u8 = 0x08;

pub const COLS: usize = 20;
pub const ROWS: usize = 4;
const ROW_OFFSETS: [u8; ROWS] = [0x00, 0x40, 0x14, 0x54];

/// Буфер екрана: байти знакогенератора дисплея.
pub struct Frame {
    buf: [[u8; COLS]; ROWS],
    row: usize,
    col: usize,
}

impl Frame {
    pub const fn new() -> Self {
        Frame { buf: [[b' '; COLS]; ROWS], row: 0, col: 0 }
    }

    pub fn clear(&mut self) {
        self.buf = [[b' '; COLS]; ROWS];
        self.row = 0;
        self.col = 0;
    }

    /// Переставляє позицію запису.
    pub fn at(&mut self, col: usize, row: usize) -> &mut Self {
        self.col = col;
        self.row = row;
        self
    }

    pub fn put(&mut self, b: u8) {
        if self.row < ROWS && self.col < COLS {
            self.buf[self.row][self.col] = b;
            self.col += 1;
        }
    }

    /// Текст UTF-8 з перекодуванням кирилиці.
    pub fn text(&mut self, s: &str) -> &mut Self {
        for c in s.chars() {
            self.put(charset::encode(c));
        }
        self
    }
}

impl ufmt::uWrite for Frame {
    type Error = Infallible;

    fn write_str(&mut self, s: &str) -> Result<(), Infallible> {
        self.text(s);
        Ok(())
    }
}

pub struct Lcd<I, D> {
    i2c: I,
    delay: D,
    addr: u8,
    /// Була помилка I2C під час обміну з дисплеєм (ознака завади):
    /// при наступній переініціалізації потрібна повна синхронізація.
    errors: bool,
}

impl<I: I2c, D: DelayNs> Lcd<I, D> {
    pub fn new(i2c: I, delay: D, addr: u8) -> Self {
        let mut lcd = Lcd { i2c, delay, addr, errors: false };
        lcd.init(true);
        lcd
    }

    pub fn addr(&self) -> u8 {
        self.addr
    }

    pub fn had_errors(&self) -> bool {
        self.errors
    }

    /// Повна ініціалізація (після підключення / ввімкнення дисплея).
    pub fn init(&mut self, full: bool) {
        if full {
            self.delay.delay_ms(50);
        }
        self.resync();
        self.setup(full);
    }

    /// Перехід у 4-бітний режим з будь-якого стану контролера (лікує втрату
    /// синхронізації півбайтів після завад). Помітно на екрані: проміжні команди
    /// 0x33/0x32 на мить вмикають 8-бітний режим, а біт кількості рядків береться
    /// з непід'єднаних D3..D0, тож рядки можуть блимнути. Тому - лише за потреби.
    pub fn resync(&mut self) {
        self.nibble(0x3);
        self.delay.delay_ms(5);
        self.nibble(0x3);
        self.delay.delay_ms(1);
        self.nibble(0x3);
        self.delay.delay_ms(1);
        self.nibble(0x2);
        self.delay.delay_ms(1);
        self.errors = false;
    }

    /// Повторне налаштування режимів у 4-бітному режимі. Команди ставлять ті самі
    /// значення, тож на екрані нічого не змінюється (не блимає).
    pub fn refresh(&mut self) {
        self.setup(false);
    }

    fn setup(&mut self, clear: bool) {
        self.command(0x28); // 4 біти, 2 логічні рядки (=4 фізичні для 20x4), шрифт 5x8
        if clear {
            self.command(0x08); // дисплей вимкнено
            self.command(0x01); // очистити
        }
        self.command(0x06); // курсор вправо, без зсуву
        self.command(0x0C); // дисплей увімкнено, курсор схований
        for (i, g) in charset::GLYPHS.iter().enumerate() {
            self.create_char(i as u8, g);
        }
    }

    fn nibble(&mut self, n: u8) {
        let b = (n << 4) | BL;
        if self.i2c.write(self.addr, &[b | EN, b]).is_err() {
            self.errors = true;
        }
    }

    fn send(&mut self, v: u8, rs: u8) {
        let hi = (v & 0xF0) | BL | rs;
        let lo = (v << 4) | BL | rs;
        // Один I2C-пакет: строб E для старшого і молодшого півбайта.
        if self.i2c.write(self.addr, &[hi | EN, hi, lo | EN, lo]).is_err() {
            self.errors = true;
        }
    }

    fn command(&mut self, c: u8) {
        self.send(c, 0);
        if c <= 0x03 {
            self.delay.delay_ms(2); // clear / home виконуються ~1.5 мс
        }
    }

    fn create_char(&mut self, idx: u8, glyph: &[u8; 8]) {
        self.command(0x40 | ((idx & 7) << 3));
        for &row in glyph {
            self.send(row, RS);
        }
        self.command(0x80);
    }

    /// Виводить увесь екран.
    pub fn draw(&mut self, f: &Frame) {
        for r in 0..ROWS {
            self.command(0x80 | ROW_OFFSETS[r]);
            for c in 0..COLS {
                self.send(f.buf[r][c], RS);
            }
        }
    }
}
