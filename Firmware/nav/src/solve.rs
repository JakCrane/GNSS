//! Position / velocity fix (Sims/position.py's solve, plus Klobuchar and velocity).
//!
//! Pseudorange for a channel: rho = c * (t_rx_nominal - t_tx), with t_tx the transmit
//! time read off the satellite clock from the measurement latch. Unknowns x, y, z, the
//! receiver clock bias (m) against GPS time, and - when Galileo satellites are in the
//! fix - the offset of Galileo's ranges against GPS's (Galileo system time vs GPS time,
//! tens of ns, plus any receiver-side difference). Without Galileo that last unknown is
//! held at 0, so GPS-only fixes are exactly what they were. Corrections: satellite clock (af0/af1/af2, relativity, TGD),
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
    pub gal: bool,           // Galileo (else GPS)
    pub bds: bool,           // BeiDou (B1C)
}

#[derive(Clone, Copy, Debug, Default)]
pub struct SatInfo {
    pub prn: u8,
    pub el: f64,             // rad
    pub az: f64,             // rad
    pub resid: f64,          // m
    pub gal: bool,
    pub bds: bool,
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
    pub rms: f64,            // residual rms (NaN when exactly determined)
    pub n_gal: usize,        // Galileo satellites in the fix
    pub gal_offset_m: f64,   // Galileo-minus-GPS range offset (m), 0 without Galileo
    pub n_bds: usize,        // BeiDou satellites in the fix
    pub bds_offset_m: f64,   // BeiDou-minus-GPS range offset (m), 0 without BeiDou
    pub drift_mps: f64,      // receiver clock drift, m/s (NaN if no velocity solution)
}

/// Least squares via the normal equations for K unknowns. Returns (dx, Q = (H'H)^-1).
fn lsq<const K: usize>(h: &[[f64; K]], v: &[f64]) -> Option<([f64; K], [[f64; K]; K])> {
    let mut a = [[0f64; K]; K];
    let mut b = [0f64; K];
    for (row, &vi) in h.iter().zip(v) {
        for i in 0..K {
            b[i] += row[i] * vi;
            for j in 0..K { a[i][j] += row[i] * row[j]; }
        }
    }
    let q = invert(a)?;
    let mut x = [0f64; K];
    for i in 0..K { for j in 0..K { x[i] += q[i][j] * b[j]; } }
    Some((x, q))
}

/// Gauss-Jordan inverse with partial pivoting.
fn invert<const K: usize>(m: [[f64; K]; K]) -> Option<[[f64; K]; K]> {
    let mut a = m;
    let mut inv = [[0f64; K]; K];
    for i in 0..K { inv[i][i] = 1.0; }
    for c in 0..K {
        let p = (c..K).max_by(|&x, &y| fabs(a[x][c]).partial_cmp(&fabs(a[y][c])).unwrap())?;
        if fabs(a[p][c]) < 1e-12 { return None; }
        a.swap(c, p);
        inv.swap(c, p);
        let d = a[c][c];
        for j in 0..K { a[c][j] /= d; inv[c][j] /= d; }
        for r in 0..K {
            if r != c {
                let f = a[r][c];
                if f != 0.0 {
                    for j in 0..K { a[r][j] -= f * a[c][j]; inv[r][j] -= f * inv[c][j]; }
                }
            }
        }
    }
    Some(inv)
}

pub struct SolveOpts<'a> {
    pub tropo: bool,
    pub iono: Option<&'a Iono>,
    pub x0: Option<V3>,
    /// A previous estimate of the Galileo-GPS offset (m), held loosely (as one more
    /// equation, weighted like a range): it barely changes, and with it a lone Galileo
    /// satellite adds geometry instead of just fixing its own offset.
    pub gal_prior: Option<f64>,
    pub bds_prior: Option<f64>,
}

/// Least-squares fix from one latch tick. Needs >= 4 observations (>= 5 with Galileo).
pub fn solve(obs: &[Obs], opts: &SolveOpts) -> Option<Fix> {
    let n = obs.len().min(MAX_SATS);
    let n_gal = obs[..n].iter().filter(|o| o.gal).count();
    let prior = if n_gal > 0 { opts.gal_prior } else { None };
    let n_bds = obs[..n].iter().filter(|o| o.bds).count();
    let bprior = if n_bds > 0 { opts.bds_prior } else { None };
    let n_unknown = 4 + (n_gal > 0 && prior.is_none()) as usize + (n_bds > 0 && bprior.is_none()) as usize;
    if n < n_unknown { return None; }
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
    let mut dg = 0.0;                                   // Galileo-minus-GPS offset, m
    let mut db = 0.0;                                   // BeiDou-minus-GPS offset, m
    let mut h = [[0f64; 6]; MAX_SATS + 2];
    let mut v = [0f64; MAX_SATS + 2];
    let mut rs_used = [[0f64; 3]; MAX_SATS];
    let mut q = [[0f64; 6]; 6];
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
            let g = if obs[i].gal { 1.0 } else { 0.0 };
            let bd = if obs[i].bds { 1.0 } else { 0.0 };
            v[i] = C * (t_rx_nom - t_gps[i]) - (rng + b + g * dg + bd * db + corr);
            h[i] = [-d[0] / rng, -d[1] / rng, -d[2] / rng, 1.0, g, bd];
            rs_used[i] = rs;
        }
        // no Galileo: pin the offset to 0 with one extra equation (keeps one code path);
        // with a prior: hold it there loosely
        let mut rows = n;
        if n_gal == 0 {
            h[rows] = [0.0, 0.0, 0.0, 0.0, 1.0, 0.0]; v[rows] = -dg; rows += 1;
        } else if let Some(p) = prior {
            h[rows] = [0.0, 0.0, 0.0, 0.0, 1.0, 0.0]; v[rows] = p - dg; rows += 1;
        }
        if n_bds == 0 {
            h[rows] = [0.0, 0.0, 0.0, 0.0, 0.0, 1.0]; v[rows] = -db; rows += 1;
        } else if let Some(p) = bprior {
            h[rows] = [0.0, 0.0, 0.0, 0.0, 0.0, 1.0]; v[rows] = p - db; rows += 1;
        }
        let (dx, qq) = lsq::<6>(&h[..rows], &v[..rows])?;
        q = qq;
        x = [x[0] + dx[0], x[1] + dx[1], x[2] + dx[2]];
        b += dx[3];
        dg += dx[4];
        db += dx[5];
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
        n_gal, gal_offset_m: dg, n_bds, bds_offset_m: db, drift_mps: f64::NAN,
    };
    let mut ss = 0.0;
    for i in 0..n {
        let (el, az) = el_az(x, rs_used[i]);
        fix.sats[i] = SatInfo { prn: obs[i].prn, el, az, resid: v[i], gal: obs[i].gal, bds: obs[i].bds };
        ss += v[i] * v[i];
    }
    if n > n_unknown { fix.rms = sqrt(ss / (n - n_unknown) as f64); }
    if let Some((v, d)) = velocity(obs, &t_gps[..n], &rs_used[..n], x) {
        fix.vel = Some(v);
        fix.drift_mps = d;
    }
    fix.vel_enu = fix.vel.map(|vv| [dot(m[0], vv), dot(m[1], vv), dot(m[2], vv)]);
    Some(fix)
}

/// Receiver velocity + clock drift from carrier Dopplers: range rate = -lambda * f_d,
/// and range rate = u . (v_sat - v_rx) + drift (u = unit vector receiver -> satellite).
fn velocity(obs: &[Obs], t_gps: &[f64], rs: &[V3], x: V3) -> Option<(V3, f64)> {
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
    let (sol, _) = lsq::<4>(&h[..m], &v[..m])?;
    Some(([sol[0], sol[1], sol[2]], sol[3]))
}

/// Speed over ground (m/s) and course (deg true) from an ENU velocity.
pub fn speed_course(enu: V3) -> (f64, f64) {
    let s = sqrt(enu[0] * enu[0] + enu[1] * enu[1]);
    let mut c = atan2(enu[0], enu[1]).to_degrees();
    if c < 0.0 { c += 360.0; }
    (s, c)
}

