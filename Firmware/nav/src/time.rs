//! GPS week + time of week -> UTC calendar time.

/// GPS-UTC leap seconds (since 2017; also decoded from subframe 4 page 18 when seen).
pub const DEFAULT_LEAP: i32 = 18;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Utc {
    pub year: i32,
    pub month: u32,
    pub day: u32,
    pub hour: u32,
    pub min: u32,
    pub sec: f64,
}

/// Full week number from the broadcast 10-bit one, for dates 2019-04-07 .. 2038-11-20.
pub fn full_week(wn10: u16) -> u32 { wn10 as u32 % 1024 + 2048 }

/// Days since 1970-01-01 -> (y, m, d) (Howard Hinnant's civil_from_days).
fn civil(z: i64) -> (i32, u32, u32) {
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    ((if m <= 2 { y + 1 } else { y }) as i32, m, d)
}

/// UTC for GPS (full week, seconds of week).
pub fn gps_to_utc(week: u32, tow: f64, leap: i32) -> Utc {
    const GPS_EPOCH_DAYS: i64 = 3657;                 // 1980-01-06 in days since 1970
    let total = week as f64 * 604_800.0 + tow - leap as f64;
    let days = libm::floor(total / 86_400.0);
    let mut sod = total - days * 86_400.0;
    let (year, month, day) = civil(GPS_EPOCH_DAYS + days as i64);
    let hour = (sod / 3600.0) as u32;
    sod -= hour as f64 * 3600.0;
    let min = (sod / 60.0) as u32;
    sod -= min as f64 * 60.0;
    Utc { year, month, day, hour, min, sec: sod }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn known_dates() {
        // GPS epoch
        let u = gps_to_utc(0, 0.0, 0);
        assert_eq!((u.year, u.month, u.day, u.hour), (1980, 1, 6, 0));
        // 2026-12-06 15:32:36 GPS = week 2448, Sunday: tow 55956 -> 15:32:18 UTC
        let u = gps_to_utc(2448, 55_956.0, 18);
        assert_eq!((u.year, u.month, u.day, u.hour, u.min), (2026, 12, 6, 15, 32));
        assert!((u.sec - 18.0).abs() < 1e-9);
        assert_eq!(full_week(400), 2448);
    }
}
