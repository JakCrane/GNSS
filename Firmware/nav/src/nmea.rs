//! NMEA 0183 sentences: GGA, RMC, GSA, GSV, plus a proprietary $PGNSS status line.
//! Talkers: GP for GPS-only, GN for GGA/RMC once Galileo is in the fix, GA for the
//! Galileo GSA/GSV. Each is written with its *checksum and CR LF.

use core::fmt::Write;
use heapless::String;

use crate::solve::Fix;
use crate::time::Utc;

pub type Line = String<128>;

/// Appends "*hh\r\n": XOR of everything between '$' and '*'.
fn finish(s: &mut Line) {
    let cs = s.as_bytes()[1..].iter().fold(0u8, |a, &b| a ^ b);
    let _ = write!(s, "*{:02X}\r\n", cs);
}

fn time(s: &mut Line, t: Option<&Utc>) {
    if let Some(u) = t {
        // hhmmss.ss, rounding the seconds without ever printing 60
        let cs = libm::floor(u.sec * 100.0 + 0.5).min(5999.0) as u32;
        let _ = write!(s, "{:02}{:02}{:02}.{:02}", u.hour, u.min, cs / 100, cs % 100);
    }
}

fn latlon(s: &mut Line, lat: f64, lon: f64) {
    let a = libm::fabs(lat);
    let (d, m) = (a as u32, (a - (a as u32) as f64) * 60.0);
    let _ = write!(s, "{:02}{:08.5},{},", d, m, if lat >= 0.0 { 'N' } else { 'S' });
    let a = libm::fabs(lon);
    let (d, m) = (a as u32, (a - (a as u32) as f64) * 60.0);
    let _ = write!(s, "{:03}{:08.5},{}", d, m, if lon >= 0.0 { 'E' } else { 'W' });
}

/// $GPGGA. Altitude is ellipsoidal with geoid separation 0 (no geoid model on board).
pub fn gga(utc: Option<&Utc>, fix: Option<&Fix>, n_tracked: usize, gn: bool) -> Line {
    let mut s = Line::new();
    let _ = s.push_str(if gn { "$GNGGA," } else { "$GPGGA," });
    time(&mut s, utc);
    let _ = s.push(',');
    match fix {
        Some(f) => {
            latlon(&mut s, f.lat, f.lon);
            let _ = write!(s, ",1,{:02},{:.1},{:.1},M,0.0,M,,", f.n_used, f.hdop, f.h);
        }
        None => { let _ = write!(s, ",,,,0,{:02},,,M,,M,,", n_tracked); }
    }
    finish(&mut s);
    s
}

/// $GPRMC. Speed in knots, course in degrees true (blank when nearly stationary).
pub fn rmc(utc: Option<&Utc>, fix: Option<&Fix>, speed_course: Option<(f64, f64)>, gn: bool) -> Line {
    let mut s = Line::new();
    let _ = s.push_str(if gn { "$GNRMC," } else { "$GPRMC," });
    time(&mut s, utc);
    let _ = write!(s, ",{},", if fix.is_some() { 'A' } else { 'V' });
    match fix {
        Some(f) => latlon(&mut s, f.lat, f.lon),
        None => { let _ = s.push_str(",,,"); }
    }
    let _ = s.push(',');
    if let (Some(_), Some((v, c))) = (fix, speed_course) {
        let _ = write!(s, "{:.2},", v * 1.943_844_5);
        if v > 0.5 { let _ = write!(s, "{:.1}", c); }
    } else {
        let _ = s.push(',');
    }
    let _ = s.push(',');
    if let Some(u) = utc {
        let _ = write!(s, "{:02}{:02}{:02}", u.day, u.month, u.year % 100);
    }
    let _ = write!(s, ",,,{}", if fix.is_some() { 'A' } else { 'N' });
    finish(&mut s);
    s
}

/// $GPGSA / $GAGSA: one system's PRNs used in the fix, and the DOPs.
/// Talker of a system: 0 GPS, 1 Galileo, 2 BeiDou.
fn talker(sys: u8) -> &'static str { ["GP", "GA", "GB"][sys as usize] }
fn sys_of(sat: &crate::solve::SatInfo) -> u8 { if sat.bds { 2 } else { sat.gal as u8 } }

pub fn gsa(fix: Option<&Fix>, sys: u8) -> Line {
    let mut s = Line::new();
    let _ = write!(s, "${}GSA,A,{},", talker(sys), if fix.is_some() { 3 } else { 1 });
    let mut listed = 0;
    if let Some(f) = fix {
        for sat in f.sats[..f.n_used].iter().filter(|x| sys_of(x) == sys).take(12) {
            let _ = write!(s, "{:02},", sat.prn);
            listed += 1;
        }
    }
    for _ in listed..12 {
        let _ = s.push(',');
    }
    if let Some(f) = fix {
        let _ = write!(s, "{:.1},{:.1},{:.1}", f.pdop, f.hdop, f.vdop);
    } else {
        let _ = s.push_str(",,");
    }
    finish(&mut s);
    s
}

/// One satellite for GSV: PRN, elevation / azimuth (deg, if known), C/N0 (dB-Hz).
#[derive(Clone, Copy, Debug, Default)]
pub struct InView {
    pub prn: u8,
    pub el_az: Option<(f64, f64)>,
    pub cn0: Option<f32>,
}

/// $GPGSV / $GAGSV sentences (4 satellites each) for one system's tracked satellites.
pub fn gsv(sats: &[InView], sys: u8, mut out: impl FnMut(&Line)) {
    let total = sats.len().max(1).div_ceil(4);
    for m in 0..total {
        let mut s = Line::new();
        let _ = write!(s, "${}GSV,{},{},{:02}", talker(sys), total, m + 1, sats.len());
        for v in sats.iter().skip(4 * m).take(4) {
            let _ = write!(s, ",{:02},", v.prn);
            if let Some((el, az)) = v.el_az {
                let _ = write!(s, "{:02},{:03}", libm::round(el) as i32, libm::round(az) as i32 % 360);
            } else {
                let _ = s.push(',');
            }
            let _ = s.push(',');
            if let Some(c) = v.cn0 {
                if c.is_finite() { let _ = write!(s, "{:02}", (libm::roundf(c) as i32).clamp(0, 99)); }
            }
        }
        finish(&mut s);
        out(&s);
    }
}

/// Any "$<body>*hh" line, e.g. a proprietary $PGNSS,... report.
pub fn sentence(body: core::fmt::Arguments) -> Line {
    let mut s = Line::new();
    let _ = s.push('$');
    let _ = s.write_fmt(body);
    finish(&mut s);
    s
}

/// $PGNSS,STAT,<state>,<GPS tracked>,<GPS with ephemeris>,<GPS used>,<Galileo tracked>,
/// <Galileo with ephemeris>,<Galileo used>: receiver status.
pub fn status(state: &str, tracked: usize, with_eph: usize, used: usize,
              gal_tracked: usize, gal_eph: usize, gal_used: usize) -> Line {
    let mut s = Line::new();
    let _ = write!(s, "$PGNSS,STAT,{},{},{},{},{},{},{}", state, tracked, with_eph, used,
                   gal_tracked, gal_eph, gal_used);
    finish(&mut s);
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn checksum_and_format() {
        // classic example: checksum of "GPGGA,..." known value check via recompute
        let mut f = Fix::default();
        f.lat = 51.498182; f.lon = -0.177348; f.h = 81.0; f.hdop = 5.0; f.n_used = 4;
        let u = Utc { year: 2026, month: 12, day: 6, hour: 15, min: 32, sec: 18.47 };
        let g = gga(Some(&u), Some(&f), 4, false);
        assert!(g.starts_with("$GPGGA,153218.47,5129.89092,N,00010.64088,W,1,04,5.0,81.0,M,0.0,M,,*"), "{g}");
        let body = &g[1..g.find('*').unwrap()];
        let cs = body.bytes().fold(0u8, |a, b| a ^ b);
        assert_eq!(&g[g.find('*').unwrap() + 1..g.find('*').unwrap() + 3], format!("{:02X}", cs));
        let r = rmc(Some(&u), Some(&f), Some((0.05, 10.0)), false);
        assert!(r.starts_with("$GPRMC,153218.47,A,5129.89092,N,00010.64088,W,0.10,,061226,,,A*"), "{r}");
    }
}
