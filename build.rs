//! Дата збирання для сервісного екрана: змінна BUILD_DATE = "ДД.ММ.РРРР" (UTC).
//! Відтворюване збирання: якщо задано SOURCE_DATE_EPOCH, береться вона.
//!
//! Директив rerun-if-changed немає навмисно: тоді Cargo перезапускає скрипт
//! при будь-якій зміні файлів пакета, і дата оновлюється разом з прошивкою.

use std::time::{SystemTime, UNIX_EPOCH};

fn main() {
    let secs = std::env::var("SOURCE_DATE_EPOCH")
        .ok()
        .and_then(|s| s.parse::<i64>().ok())
        .unwrap_or_else(|| {
            SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs() as i64).unwrap_or(0)
        });
    let (y, m, d) = civil(secs.div_euclid(86_400));
    println!("cargo:rustc-env=BUILD_DATE={d:02}.{m:02}.{y}");
}

/// Дні від 1970-01-01 -> (рік, місяць, день) (алгоритм Howard Hinnant).
fn civil(z: i64) -> (i64, u32, u32) {
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    let y = yoe + era * 400 + if m <= 2 { 1 } else { 0 };
    (y, m, d)
}
