//! Position / velocity fix (Sims/position.py's solve, plus Klobuchar and velocity).
//!
//! Pseudorange for a channel: rho = c * (t_rx_nominal - t_tx), with t_tx the transmit
//! time read off the satellite clock from the measurement latch. Unknowns x, y, z and the
//! receiver clock bias (m). Corrections: satellite clock (af0/af1/af2, relativity, TGD),
//! Earth rotation during the ~70 ms flight (Sagnac), troposphere (2.47 m zenith /
//! (sin el + 0.0121)), ionosphere (Klobuchar broadcast model) once near the ground.

use libm::{asin, atan2, cos, fabs, sin, sqrt};

use crate::consts::{C, LAMBDA_L1};
use crate::eph::{Ephemeris, Iono, OMEGA_E};

pub const WGS84_A: f64 = 6378137.0;
pub const WGS84_F: f64 = 1.0 / 298.257223563;
pub const WGS84_E2: f64 = WGS84_F * (2.0 - WGS84_F);
pub const MAX_SATS: usize = crate::consts::NCH;

pub type V3 = [f64; 3];
fn sub(a: V3, b: V3) -> V3 { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }
fn dot(a: V3, b: V3) -> f64 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }
fn norm(a: V3) -> f64 { sqrt(dot(a, a)) }

pub fn geodetic_to_ecef(lat_deg: f64, lon_deg: f64, h: f64) -> V3 {
    let (lat, lon) = (lat_deg.to_radians(), lon_deg.to_radians());
    let n = WGS84_A / sqrt(1.0 - WGS84_E2 * sin(lat) * sin(lat));
    [(n + h) * cos(lat) * cos(lon), (n + h) * cos(lat) * sin(lon), (n * (1.0 - WGS84_E2) + h) * sin(lat)]
}

/// (lat deg, lon deg, ellipsoidal height m). Same iteration as position.py.
pub fn ecef_to_geodetic(r: V3) -> (f64, f64, f64) {
    let (x, y, z) = (r[0], r[1], r[2]);
    let lon = atan2(y, x);
    let p = sqrt(x * x + y * y);
    let mut lat = atan2(z, p * (1.0 - WGS84_E2));
    let mut h = 0.0;
    for _ in 0..10 {
        let n = WGS84_A / sqrt(1.0 - WGS84_E2 * sin(lat) * sin(lat));
        h = p / cos(lat) - n;
        lat = atan2(z, p * (1.0 - WGS84_E2 * n / (n + h)));
    }
    (lat.to_degrees(), lon.to_degrees(), h)
}

/// Rows: east, north, up unit vectors at (lat, lon).
pub fn enu_matrix(lat_deg: f64, lon_deg: f64) -> [V3; 3] {
    let (l, o) = (lat_deg.to_radians(), lon_deg.to_radians());
    let (sl, cl, so, co) = (sin(l), cos(l), sin(o), cos(o));
    [[-so, co, 0.0], [-sl * co, -sl * so, cl], [cl * co, cl * so, sl]]
}

/// (elevation, azimuth) in radians of `sat` seen from `rx`.
pub fn el_az(rx: V3, sat: V3) -> (f64, f64) {
    let (lat, lon, _) = ecef_to_geodetic(rx);
    let m = enu_matrix(lat, lon);
    let d = sub(sat, rx);
    let (e, n, u) = (dot(m[0], d), dot(m[1], d), dot(m[2], d));
    let az = atan2(e, n);
    (asin(u / norm(d)), if az < 0.0 { az + 2.0 * core::f64::consts::PI } else { az })
}

pub fn tropo_delay(el: f64) -> f64 { 2.47 / (sin(el) + 0.0121) }

/// Klobuchar ionospheric delay (m) on L1. IS-GPS-200 20.3.3.5.2.5. t = GPS seconds of
/// day (or of week; only mod 86400 matters).
pub fn iono_delay(io: &Iono, lat_deg: f64, lon_deg: f64, el: f64, az: f64, t: f64) -> f64 {
    let e = el / core::f64::consts::PI;                       // semicircles
    let (phi_u, lam_u) = (lat_deg / 180.0, lon_deg / 180.0);
    let psi = 0.0137 / (e + 0.11) - 0.022;
    let phi_i = (phi_u + psi * cos(az)).clamp(-0.416, 0.416);
    let lam_i = lam_u + psi * sin(az) / cos(phi_i * core::f64::consts::PI);
    let phi_m = phi_i + 0.064 * cos((lam_i - 1.617) * core::f64::consts::PI);
    let mut t_loc = 4.32e4 * lam_i + t;
    t_loc -= libm::floor(t_loc / 86400.0) * 86400.0;
    let f = 1.0 + 16.0 * (0.53 - e) * (0.53 - e) * (0.53 - e);
    let poly = |c: &[f64; 4]| c[0] + phi_m * (c[1] + phi_m * (c[2] + phi_m * c[3]));
    let amp = poly(&io.alpha).max(0.0);
    let per = poly(&io.beta).max(72000.0);
    let x = 2.0 * core::f64::consts::PI * (t_loc - 50400.0) / per;
    let d = if fabs(x) < 1.57 {
        f * (5.0e-9 + amp * (1.0 - x * x / 2.0 + x * x * x * x / 24.0))
    } else {
        f * 5.0e-9
    };
    d * C
}

/// Satellite position at transmit, in the ECEF frame of the receive instant.
fn rotate_earth(r: V3, tau: f64) -> V3 {
    let a = OMEGA_E * tau;
    let (ca, sa) = (cos(a), sin(a));
    [ca * r[0] + sa * r[1], -sa * r[0] + ca * r[1], r[2]]
}

#[derive(Clone, Copy, Debug)]
pub struct Obs<'a> {
    pub prn: u8,
    pub eph: &'a Ephemeris,
    pub t_raw: f64,          // transmit time on the satellite clock (latch)
    pub doppler: f64,        // carrier Doppler, Hz, signal sense (NaN = unknown)
}

#[derive(Clone, Copy, Debug, Default)]
pub struct SatInfo {
    pub prn: u8,
    pub el: f64,             // rad
    pub az: f64,             // rad
    pub resid: f64,          // m
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Fix {
    pub pos: V3,
    pub lat: f64,
    pub lon: f64,
    pub h: f64,              // ellipsoidal, m
    pub bias_m: f64,
    pub t_rx: f64,           // GPS time of week of the measurement, s
    pub pdop: f64,
    pub hdop: f64,
    pub vdop: f64,
    pub n_used: usize,
    pub sats: [SatInfo; MAX_SATS],
    pub vel: Option<V3>,     // ECEF m/s
    pub vel_enu: Option<V3>,
    pub rms: f64,            // residual rms (NaN with exactly 4)
}

/// Solve 4x4 (or n x 4 least squares via normal equations). Returns (dx, Q = (H'H)^-1).
fn lsq(h: &[[f64; 4]], v: &[f64]) -> Option<([f64; 4], [[f64; 4]; 4])> {
    let mut a = [[0f64; 4]; 4];
    let mut b = [0f64; 4];
    for (row, &vi) in h.iter().zip(v) {
        for i in 0..4 {
            b[i] += row[i] * vi;
            for j in 0..4 { a[i][j] += row[i] * row[j]; }
        }
    }
    let q = invert4(a)?;
    let mut x = [0f64; 4];
    for i in 0..4 { for j in 0..4 { x[i] += q[i][j] * b[j]; } }
    Some((x, q))
}

fn invert4(m: [[f64; 4]; 4]) -> Option<[[f64; 4]; 4]> {
    let mut a = [[0f64; 8]; 4];
    for i in 0..4 { for j in 0..4 { a[i][j] = m[i][j]; } a[i][4 + i] = 1.0; }
    for c in 0..4 {
        let p = (c..4).max_by(|&x, &y| fabs(a[x][c]).partial_cmp(&fabs(a[y][c])).unwrap())?;
        if fabs(a[p][c]) < 1e-12 { return None; }
        a.swap(c, p);
        let d = a[c][c];
        for j in 0..8 { a[c][j] /= d; }
        for r in 0..4 {
            if r != c {
                let f = a[r][c];
                for j in 0..8 { a[r][j] -= f * a[c][j]; }
            }
        }
    }
    let mut out = [[0f64; 4]; 4];
    for i in 0..4 { for j in 0..4 { out[i][j] = a[i][4 + j]; } }
    Some(out)
}

pub struct SolveOpts<'a> {
    pub tropo: bool,
    pub iono: Option<&'a Iono>,
    pub x0: Option<V3>,
}

/// Least-squares fix from one latch tick. Needs >= 4 observations.
pub fn solve(obs: &[Obs], opts: &SolveOpts) -> Option<Fix> {
    let n = obs.len().min(MAX_SATS);
    if n < 4 { return None; }
    let mut t_gps = [0f64; MAX_SATS];
    let mut r_sat = [[0f64; 3]; MAX_SATS];
    for i in 0..n {
        let (t, r) = obs[i].eph.state(obs[i].t_raw);
        t_gps[i] = t;
        r_sat[i] = r;
    }
    // nominal receive time ~72 ms after the latest transmit; the bias soaks up the rest
    let t_rx_nom = t_gps[..n].iter().cloned().fold(f64::MIN, f64::max) + 0.072;
    let mut x: V3 = opts.x0.unwrap_or([0.0; 3]);
    let mut b = 0.0;
    let mut h = [[0f64; 4]; MAX_SATS];
    let mut v = [0f64; MAX_SATS];
    let mut rs_used = [[0f64; 3]; MAX_SATS];
    let mut q = [[0f64; 4]; 4];
    let mut converged = false;
    for it in 0..20 {
        let near_ground = norm(x) > 6.0e6;
        let geo = if near_ground { Some(ecef_to_geodetic(x)) } else { None };
        for i in 0..n {
            let mut rs = r_sat[i];
            for _ in 0..2 { rs = rotate_earth(r_sat[i], norm(sub(rs, x)) / C); }
            let d = sub(rs, x);
            let rng = norm(d);
            let mut corr = 0.0;
            if let Some((lat, lon, _)) = geo {
                let (el, az) = el_az(x, rs);
                if opts.tropo { corr += tropo_delay(el); }
                if let Some(io) = opts.iono { corr += iono_delay(io, lat, lon, el, az, t_rx_nom); }
            }
            v[i] = C * (t_rx_nom - t_gps[i]) - (rng + b + corr);
            h[i] = [-d[0] / rng, -d[1] / rng, -d[2] / rng, 1.0];
            rs_used[i] = rs;
        }
        let (dx, qq) = lsq(&h[..n], &v[..n])?;
        q = qq;
        x = [x[0] + dx[0], x[1] + dx[1], x[2] + dx[2]];
        b += dx[3];
        let step = sqrt(dx.iter().map(|d| d * d).sum::<f64>());
        if step < 1e-4 && near_ground && it > 0 { converged = true; break; }
    }
    if !converged { return None; }
    // residuals at the solution
    let (lat, lon, hgt) = ecef_to_geodetic(x);
    let m = enu_matrix(lat, lon);
    let mut qenu = [[0f64; 3]; 3];
    for a in 0..3 { for c in 0..3 {
        let mut s = 0.0;
        for i in 0..3 { for j in 0..3 { s += m[a][i] * q[i][j] * m[c][j]; } }
        qenu[a][c] = s;
    } }
    let mut fix = Fix {
        pos: x, lat, lon, h: hgt, bias_m: b, t_rx: t_rx_nom - b / C,
        pdop: sqrt(q[0][0] + q[1][1] + q[2][2]),
        hdop: sqrt(qenu[0][0] + qenu[1][1]), vdop: sqrt(qenu[2][2]),
        n_used: n, sats: [SatInfo::default(); MAX_SATS], vel: None, vel_enu: None, rms: f64::NAN,
    };
    let mut ss = 0.0;
    for i in 0..n {
        let (el, az) = el_az(x, rs_used[i]);
        fix.sats[i] = SatInfo { prn: obs[i].prn, el, az, resid: v[i] };
        ss += v[i] * v[i];
    }
    if n > 4 { fix.rms = sqrt(ss / (n - 4) as f64); }
    fix.vel = velocity(obs, &t_gps[..n], &rs_used[..n], x);
    fix.vel_enu = fix.vel.map(|vv| [dot(m[0], vv), dot(m[1], vv), dot(m[2], vv)]);
    Some(fix)
}

/// Receiver velocity + clock drift from carrier Dopplers: range rate = -lambda * f_d,
/// and range rate = u . (v_sat - v_rx) + drift (u = unit vector receiver -> satellite).
fn velocity(obs: &[Obs], t_gps: &[f64], rs: &[V3], x: V3) -> Option<V3> {
    let n = t_gps.len();
    let mut h = [[0f64; 4]; MAX_SATS];
    let mut v = [0f64; MAX_SATS];
    let mut m = 0;
    for i in 0..n {
        if obs[i].doppler.is_nan() { continue; }
        let d = sub(rs[i], x);
        let uu = [d[0] / norm(d), d[1] / norm(d), d[2] / norm(d)];
        let vs = obs[i].eph.velocity(t_gps[i]);
        let rr = -LAMBDA_L1 * obs[i].doppler;
        v[m] = rr - dot(uu, vs);
        h[m] = [-uu[0], -uu[1], -uu[2], 1.0];
        m += 1;
    }
    if m < 4 { return None; }
    let (sol, _) = lsq(&h[..m], &v[..m])?;
    Some([sol[0], sol[1], sol[2]])
}

/// Speed over ground (m/s) and course (deg true) from an ENU velocity.
pub fn speed_course(enu: V3) -> (f64, f64) {
    let s = sqrt(enu[0] * enu[0] + enu[1] * enu[1]);
    let mut c = atan2(enu[0], enu[1]).to_degrees();
    if c < 0.0 { c += 360.0; }
    (s, c)
}

