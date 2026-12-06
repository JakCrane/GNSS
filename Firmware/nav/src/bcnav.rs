//! BeiDou B-CNAV1 (the B1C data component's navigation message, BDS-SIS-ICD-B1C-1.0).
//!
//! One frame = 18 s = 1800 symbols (one per 10 ms code period):
//!   subframe 1:   72 symbols = BCH(21,6) of the PRN + BCH(51,8) of SOH (seconds of hour / 18)
//!   subframes 2+3: 1728 symbols, block-interleaved (36 x 48): subframe 2 is NB-LDPC(200,100)
//!                 over GF(64) (600 bits incl. CRC-24Q), subframe 3 NB-LDPC(88,44) (264 bits)
//! Subframe 2: week, hour of week, IODC/IODE, ephemeris, clock, group delays.
//!
//! Sync: no preamble; subframe 1 is a known pattern (the PRN's 21 symbols, then one of 200
//! SOH patterns), found by sliding over the incoming symbols - as PocketSDR does.
//! Decoding: hard decisions first (enough at good signal), else an extended min-sum (EMS)
//! decoder with a layered schedule, after T. Takasu's PocketSDR sdr_nb_ldpc.c (BSD 2-clause,
//! (c) 2021-2026 T. Takasu), with the check-to-variable messages kept truncated (8 entries)
//! so it fits the MCU's memory (~70 KB). The H-matrix tables are the ICD's, as in PocketSDR.
//! The data polarity (Costas loop) is unknown: subframe 1 is matched either way and the
//! LDPC + CRC decide.

use crate::eph::Ephemeris;
use crate::galileo::crc24q;

pub const FRAME: usize = 1800;
const SF1: usize = 72;
const BUF: usize = FRAME + SF1;          // a frame and the next frame's subframe 1

// ------------------------------------------------------------------ subframe 1 patterns
/// PocketSDR's LFSR(): output bit = register LSB; feedback = parity(R & tap) into bit n-1.
fn lfsr(len: usize, init: u32, tap: u32, n: u32, out: &mut [u8]) {
    let mut r = init;
    for o in out.iter_mut().take(len) {
        *o = (r & 1) as u8;
        r = (((r & tap).count_ones() & 1) << (n - 1)) | (r >> 1);
    }
}
fn rev(v: u32, n: u32) -> u32 { (0..n).fold(0, |a, i| (a << 1) | ((v >> i) & 1)) }

pub fn sf1a(prn: u8) -> [u8; 21] {
    let mut o = [0u8; 21];
    lfsr(21, rev(prn as u32, 6), 0b010111, 6, &mut o);
    o
}
pub fn sf1b(soh: u32) -> [u8; 51] {
    let mut o = [0u8; 51];
    lfsr(51, rev(soh, 8), 0b1001_1111, 8, &mut o);
    o
}

// ------------------------------------------------------------------ GF(64), NB-LDPC
const Q: usize = 64;
const NM: usize = 8;                     // EMS message length
const DC: usize = 4;                     // row weight
const MAX_ITER: usize = 15;
const EMS_OFFSET: f32 = 2.0;
const LLR_AVE: f32 = 4.0;

const GF_VEC: [u8; 64] = [
    1, 2, 4, 8, 16, 32, 3, 6, 12, 24, 48, 35, 5, 10, 20, 40, 19, 38, 15, 30, 60, 59, 53, 41, 17, 34, 7, 14, 28, 56,
    51, 37, 9, 18, 36, 11, 22, 44, 27, 54, 47, 29, 58, 55, 45, 25, 50, 39, 13, 26, 52, 43, 21, 42, 23, 46, 31, 62,
    63, 61, 57, 49, 33, 0];
const GF_POW: [u8; 64] = [
    0, 0, 1, 6, 2, 12, 7, 26, 3, 32, 13, 35, 8, 48, 27, 18, 4, 24, 33, 16, 14, 52, 36, 54, 9, 45, 49, 38, 28, 41,
    19, 56, 5, 62, 25, 11, 34, 31, 17, 47, 15, 23, 53, 51, 37, 44, 55, 40, 10, 61, 46, 30, 50, 22, 39, 43, 29, 60,
    42, 21, 20, 59, 57, 58];

const fn gf_mul_table() -> [[u8; 64]; 64] {
    let mut t = [[0u8; 64]; 64];
    let mut i = 1;
    while i < 64 {
        let mut j = 1;
        while j < 64 {
            t[i][j] = GF_VEC[(GF_POW[i] as usize + GF_POW[j] as usize) % 63];
            j += 1;
        }
        i += 1;
    }
    t
}
static GF_MUL: [[u8; 64]; 64] = gf_mul_table();
fn gf_inv(a: u8) -> u8 { GF_VEC[(63 - GF_POW[a as usize] as usize) % 63] }

pub struct Code { pub idx: &'static [[u8; 4]], pub ele: &'static [[u8; 4]], pub n: usize }

pub static SF2_CODE: Code = Code { idx: &H2_IDX, ele: &H2_ELE, n: 200 };
pub static SF3_CODE: Code = Code { idx: &H3_IDX, ele: &H3_ELE, n: 88 };

#[derive(Clone, Copy)]
struct Msg { sym: [u8; NM], llr: [f32; NM] }
impl Msg { const Z: Msg = Msg { sym: [0; NM], llr: [0.0; NM] }; }

/// Decoder workspace (sized for subframe 2): posteriors (n x 64) and, per edge, the last
/// check-to-variable message in variable domain (truncated) + its fill value.
pub struct LdpcWork {
    p: [[f32; Q]; 200],
    e: [Msg; 400],
    fill: [f32; 400],
}
impl LdpcWork {
    pub const fn new() -> Self { Self { p: [[0.0; Q]; 200], e: [Msg::Z; 400], fill: [0.0; 400] } }
}

fn parity_ok(c: &Code, code: &[u8]) -> bool {
    c.idx.iter().zip(c.ele.iter()).all(|(ix, el)| {
        (0..DC).fold(0u8, |s, j| s ^ GF_MUL[el[j] as usize][code[ix[j] as usize] as usize]) == 0
    })
}

fn trunc(met: &[f32; Q]) -> Msg {
    let mut m = Msg { sym: [0; NM], llr: [f32::MAX; NM] };
    for (x, &l) in met.iter().enumerate() {
        if l >= m.llr[NM - 1] { continue; }
        let mut k = NM - 1;
        while k > 0 && m.llr[k - 1] > l { m.llr[k] = m.llr[k - 1]; m.sym[k] = m.sym[k - 1]; k -= 1; }
        m.llr[k] = l;
        m.sym[k] = x as u8;
    }
    let l0 = m.llr[0];
    for l in m.llr.iter_mut() { *l -= l0; }
    m
}

fn comb(u: &Msg, w: &Msg) -> Msg {
    let mut best = [f32::MAX; Q];
    for i in 0..NM {
        for j in 0..NM {
            let s = (u.sym[i] ^ w.sym[j]) as usize;
            let l = u.llr[i] + w.llr[j];
            if l < best[s] { best[s] = l; }
        }
    }
    trunc(&best)
}

/// Decode one NB-LDPC codeword. `soft`: 6 x n symbols, 0..255, >= 128 = bit 1 (128 = unknown).
/// Writes the n/2 information symbols as 3n bits to `bits`. Returns the number of symbol
/// bits corrected, or None.
pub fn decode(c: &Code, soft: &[u8], bits: &mut [u8], w: &mut LdpcWork) -> Option<usize> {
    let n = c.n;
    let mut code = [0u8; 200];
    for i in 0..n {
        code[i] = (0..6).fold(0u8, |a, j| (a << 1) | (soft[6 * i + j] >= 128) as u8);
    }
    let hard = code;
    if !parity_ok(c, &code[..n]) {
        // posteriors: cost of each GF(64) value against the soft bits, normalised
        let ave = soft[..6 * n].iter().map(|&s| (s as f32 - 127.5).abs()).sum::<f32>() / (6 * n) as f32;
        let scale = LLR_AVE / ave.max(0.5);
        for i in 0..n {
            let mut a = [0f32; 6];
            for j in 0..6 { a[j] = (soft[6 * i + j] as f32 - 127.5).abs() * scale; }
            for x in 0..Q {
                let d = x as u8 ^ hard[i];
                w.p[i][x] = (0..6).filter(|j| d & (1 << (5 - j)) != 0).map(|j| a[j]).sum();
            }
        }
        let ne = c.idx.len() * DC;
        for e in 0..ne { w.e[e] = Msg::Z; w.fill[e] = 0.0; }
        let mut ok = false;
        for _ in 0..MAX_ITER {
            for (i, (ix, el)) in c.idx.iter().zip(c.ele.iter()).enumerate() {
                // extrinsic variable-to-check messages (edge domain: y = h x)
                let mut v2c = [Msg::Z; DC];
                for j in 0..DC {
                    let e = i * DC + j;
                    let v = ix[j] as usize;
                    let mut ex = [w.fill[e]; Q];
                    for k in 0..NM { ex[w.e[e].sym[k] as usize] = w.e[e].llr[k]; }
                    let mul = &GF_MUL[el[j] as usize];
                    let mut met = [0f32; Q];
                    for x in 0..Q { met[mul[x] as usize] = w.p[v][x] - ex[x]; }
                    v2c[j] = trunc(&met);
                }
                let b2 = comb(&v2c[2], &v2c[3]);
                let f1 = comb(&v2c[0], &v2c[1]);
                let c2v = [comb(&v2c[1], &b2), comb(&v2c[0], &b2), comb(&f1, &v2c[3]), comb(&f1, &v2c[2])];
                for j in 0..DC {
                    let e = i * DC + j;
                    let v = ix[j] as usize;
                    let inv = &GF_MUL[gf_inv(el[j]) as usize];
                    let fill = c2v[j].llr[NM - 1] + EMS_OFFSET;
                    let mut ext = [fill; Q];
                    let mut m = Msg::Z;
                    for k in 0..NM {
                        let s = inv[c2v[j].sym[k] as usize];
                        ext[s as usize] = c2v[j].llr[k];
                        m.sym[k] = s;
                        m.llr[k] = c2v[j].llr[k];
                    }
                    let mut old = [w.fill[e]; Q];
                    for k in 0..NM { old[w.e[e].sym[k] as usize] = w.e[e].llr[k]; }
                    let mut best = 0;
                    for x in 0..Q {
                        w.p[v][x] += ext[x] - old[x];
                        if w.p[v][x] < w.p[v][best] { best = x; }
                    }
                    w.e[e] = m;
                    w.fill[e] = fill;
                    code[v] = best as u8;
                }
            }
            if parity_ok(c, &code[..n]) { ok = true; break; }
        }
        if !ok { return None; }
    }
    let mut nerr = 0;
    for i in 0..n { nerr += (code[i] ^ hard[i]).count_ones() as usize; }
    for i in 0..n / 2 {
        for j in 0..6 { bits[6 * i + j] = (code[i] >> (5 - j)) & 1; }
    }
    Some(nerr)
}

// ------------------------------------------------------------------ frame handling
/// What a decoded frame gives.
#[derive(Clone, Copy, Debug)]
pub struct Frame {
    pub soh: u32,
    pub k: u64,                 // dump index of the frame's first symbol
    pub sf2: [u8; 600],         // subframe 2 bits (CRC checked)
    pub nerr: usize,
    pub inv: bool,              // data arrived inverted (carrier half a cycle out)
}

/// Per-channel B-CNAV1 decoder: feed one data symbol per 10 ms dump.
pub struct BcNav {
    prn: u8,
    buf: [i8; BUF],             // ring of the last BUF symbols, scaled (0 = missed)
    mag: f32,                   // running mean |symbol| (input units)
    head: usize,
    n: usize,
    last_k: Option<u64>,
    inv: Option<bool>,          // polarity that decoded last time
    pub frames_ok: u32,
    pub frames_bad: u32,
}

impl BcNav {
    pub fn new(prn: u8) -> Self {
        Self { prn, buf: [0; BUF], mag: 0.0, head: 0, n: 0, last_k: None, inv: None, frames_ok: 0, frames_bad: 0 }
    }

    fn push_raw(&mut self, v: i8) {
        self.buf[self.head] = v;
        self.head = (self.head + 1) % BUF;
        self.n = (self.n + 1).min(BUF);
    }

    /// One symbol (`soft` = data prompt, quadrature arm) for dump index `k`. Returns a frame
    /// when one decodes. `w`: LDPC workspace (only touched when a frame is attempted).
    pub fn push(&mut self, k: u64, soft: i32, w: &mut LdpcWork) -> Option<Frame> {
        if let Some(lk) = self.last_k {
            if k <= lk { *self = Self { frames_ok: self.frames_ok, frames_bad: self.frames_bad, ..Self::new(self.prn) }; }
            else { for _ in 0..(k - lk - 1).min(BUF as u64) { self.push_raw(0); } }
        }
        self.last_k = Some(k);
        let a = (soft as f32).abs();
        self.mag = if self.mag == 0.0 { a } else { self.mag + (a - self.mag) / 200.0 };
        let q = (soft as f32 / self.mag.max(1e-6) * 40.0).clamp(-127.0, 127.0) as i8;
        self.push_raw(if q == 0 { if soft < 0 { -1 } else { 1 } } else { q });
        if self.n < BUF { return None; }
        let at = |i: usize| self.buf[(self.head + i) % BUF] as i32;
        // subframe 1 at the start of the held symbols, and at the start of the next frame
        let a = sf1a(self.prn);
        let errs = |inv: bool, off: usize, pat: &[u8]| pat.iter().enumerate()
            .filter(|&(i, &b)| { let v = at(off + i); v == 0 || ((v < 0) ^ inv) as u8 != b }).count();
        let inv = [false, true].into_iter().find(|&inv| errs(inv, 0, &a) <= 2 && errs(inv, FRAME, &a) <= 2)?;
        let soh = (0..200u32).find(|&s| errs(inv, 21, &sf1b(s)) <= 5 && errs(inv, FRAME + 21, &sf1b((s + 1) % 200)) <= 5)?;
        // soft symbols in bit sense: >= 128 = 1 (1 = negative amplitude, after `inv`)
        let scale = {
            let s: i64 = (0..FRAME).map(|i| at(i).unsigned_abs() as i64).sum();
            (s as f32 / FRAME as f32).max(1.0)
        };
        let soft_bit = |i: usize, flip: bool| -> u8 {
            let v = at(i) as f32 / scale * if inv ^ flip { -1.0 } else { 1.0 };
            (128.0 - 48.0 * v).clamp(0.0, 255.0) as u8
        };
        // de-interleave subframes 2 and 3 (36 rows x 48 columns, written by columns)
        let k_start = k + 1 - BUF as u64;
        let flips = match self.inv { Some(f) => [f, !f], None => [false, true] };
        for flip in flips {
            let mut r = [0u8; 1728];
            for i in 0..36 { for j in 0..48 { r[i * 48 + j] = soft_bit(SF1 + j * 36 + i, flip); } }
            let mut s2 = [0u8; 1200];
            let mut s3 = [0u8; 528];
            for i in 0..11 {
                s2[i * 96..i * 96 + 48].copy_from_slice(&r[(i * 3) * 48..(i * 3) * 48 + 48]);
                s2[i * 96 + 48..i * 96 + 96].copy_from_slice(&r[(i * 3 + 1) * 48..(i * 3 + 1) * 48 + 48]);
                s3[i * 48..i * 48 + 48].copy_from_slice(&r[(i * 3 + 2) * 48..(i * 3 + 2) * 48 + 48]);
            }
            for i in 22..25 { s2[i * 48..i * 48 + 48].copy_from_slice(&r[(i + 11) * 48..(i + 11) * 48 + 48]); }
            let mut b2 = [0u8; 600];
            let mut b3 = [0u8; 264];
            let Some(e2) = decode(&SF2_CODE, &s2, &mut b2, w) else { continue };
            if crc24q(&b2, 600) != 0 { continue; }
            let e3 = decode(&SF3_CODE, &s3, &mut b3, w).filter(|_| crc24q(&b3, 264) == 0).unwrap_or(0);
            self.inv = Some(flip);
            self.frames_ok += 1;
            return Some(Frame { soh, k: k_start, sf2: b2, nerr: e2 + e3, inv: inv ^ flip });
        }
        self.frames_bad += 1;
        self.inv = None;
        None
    }
}

// ------------------------------------------------------------------ subframe 2 -> ephemeris
fn getu(b: &[u8], pos: usize, len: usize) -> u64 { (0..len).fold(0u64, |a, i| (a << 1) | b[pos + i] as u64) }
fn gets(b: &[u8], pos: usize, len: usize) -> i64 {
    let u = getu(b, pos, len) as i64;
    if u & (1 << (len - 1)) != 0 { u - (1 << len) } else { u }
}

/// BDS-3 orbit reference semi-major axes (ICD 7.2.4): MEO and IGSO/GEO.
const A_REF_MEO: f64 = 27_906_100.0;
const A_REF_IGSO: f64 = 42_162_200.0;

/// Subframe 2 -> ephemeris (times in BDT seconds of week; `wn` = GPS week mod 1024).
/// Layout (ICD 6.2.3): WN 13, HOW 8, IODC 10, IODE 8, ephemeris I 203, ephemeris II 222,
/// clock 69, TGD_B2ap 12, ISC_B1Cd 12, TGD_B1Cp 12, reserved 7, CRC 24.
pub fn ephemeris(b: &[u8; 600]) -> Option<(Ephemeris, u32, u32)> {
    let pi = core::f64::consts::PI;
    let p2 = |e: i32| libm::exp2(e as f64);
    struct Rd<'a> { b: &'a [u8], p: usize }
    impl Rd<'_> {
        fn u(&mut self, n: usize) -> u64 { let v = getu(self.b, self.p, n); self.p += n; v }
        fn s(&mut self, n: usize) -> f64 { let v = gets(self.b, self.p, n); self.p += n; v as f64 }
    }
    let mut r = Rd { b: &b[..], p: 0 };
    let wn = r.u(13) as u32;
    let how = r.u(8) as u32;
    let iodc = r.u(10) as u16;
    let iode = r.u(8) as u8;
    // ephemeris I
    let toe = r.u(11) as f64 * 300.0;
    let sat_type = r.u(2);
    let d_a = r.s(26) * p2(-9);
    let a_dot = r.s(25) * p2(-21);
    let dn0 = r.s(17) * p2(-44) * pi;
    let dn0_dot = r.s(23) * p2(-57) * pi;
    let m0 = r.s(33) * p2(-32) * pi;
    let e = r.u(33) as f64 * p2(-34);
    let omega = r.s(33) * p2(-32) * pi;
    // ephemeris II
    let omega0 = r.s(33) * p2(-32) * pi;
    let i0 = r.s(33) * p2(-32) * pi;
    let omegadot = r.s(19) * p2(-44) * pi;
    let idot = r.s(15) * p2(-44) * pi;
    let cis = r.s(16) * p2(-30);
    let cic = r.s(16) * p2(-30);
    let crs = r.s(24) * p2(-8);
    let crc = r.s(24) * p2(-8);
    let cus = r.s(21) * p2(-30);
    let cuc = r.s(21) * p2(-30);
    // clock
    let toc = r.u(11) as f64 * 300.0;
    let af0 = r.s(25) * p2(-34);
    let af1 = r.s(22) * p2(-50);
    let af2 = r.s(11) * p2(-66);
    let _tgd_b2ap = r.s(12);
    let _isc_b1cd = r.s(12);
    let tgd_b1cp = r.s(12) * p2(-34);
    let a_ref = if sat_type == 0b11 { A_REF_MEO } else { A_REF_IGSO };
    let eph = Ephemeris {
        gal: false, bds: true, wn: ((wn + 1356) % 1024) as u16, ura: 0, health: 0, iodc, iode,
        tgd: tgd_b1cp, toc, af0, af1, af2, crs, dn: dn0, m0, cuc, e, cus,
        sqrt_a: libm::sqrt(a_ref + d_a), toe, cic, omega0, cis, i0, crc, omega, omegadot, idot,
        tow_sf1: 0.0, a_dot, dn_dot: dn0_dot,
    };
    Some((eph, wn, how))
}

// ------------------------------------------------------------------ H matrices (ICD 6.2.2.2/3)
static H2_IDX: [[u8; 4]; 100] = [
    [11, 62, 102, 150], [9, 60, 100, 148], [0, 51, 142, 197], [22, 80, 116, 154], [4, 90, 131, 177], [47, 95, 138, 191],
    [51, 79, 146, 195], [44, 75, 142, 190], [13, 57, 135, 198], [24, 65, 120, 173], [6, 88, 129, 179], [7, 89, 130, 176],
    [6, 58, 106, 158], [8, 60, 108, 160], [44, 92, 139, 188], [4, 56, 104, 156], [10, 61, 101, 149], [39, 87, 123, 168],
    [15, 67, 105, 167], [50, 78, 145, 194], [17, 98, 151, 187], [46, 94, 137, 190], [14, 66, 104, 166], [7, 59, 107, 159],
    [21, 83, 119, 153], [31, 87, 114, 167], [2, 49, 140, 199], [12, 64, 106, 164], [40, 53, 132, 159], [19, 96, 149, 185],
    [16, 68, 112, 168], [14, 58, 132, 199], [34, 69, 125, 162], [23, 75, 119, 175], [42, 96, 144, 192], [8, 63, 103, 151],
    [23, 81, 117, 155], [24, 93, 111, 182], [20, 72, 116, 172], [17, 69, 113, 169], [34, 82, 130, 182], [1, 53, 101, 153],
    [46, 73, 140, 188], [13, 65, 107, 165], [2, 54, 102, 154], [18, 70, 114, 170], [26, 67, 122, 175], [29, 77, 125, 177],
    [36, 84, 120, 169], [25, 94, 108, 183], [39, 89, 137, 185], [21, 73, 117, 173], [28, 76, 124, 176], [36, 90, 138, 186],
    [33, 68, 124, 161], [12, 56, 134, 197], [29, 85, 112, 165], [45, 93, 136, 189], [27, 64, 123, 172], [28, 84, 115, 164],
    [25, 66, 121, 174], [37, 85, 121, 170], [3, 50, 141, 196], [48, 76, 147, 192], [35, 70, 126, 163], [32, 80, 128, 180],
    [0, 52, 100, 152], [43, 52, 135, 158], [35, 83, 131, 183], [10, 62, 110, 162], [19, 71, 115, 171], [15, 59, 133, 196],
    [33, 81, 129, 181], [41, 54, 133, 156], [20, 82, 118, 152], [38, 86, 122, 171], [30, 78, 126, 178], [9, 61, 109, 161],
    [26, 95, 109, 180], [45, 72, 143, 191], [1, 48, 143, 198], [40, 98, 146, 194], [18, 99, 148, 184], [5, 57, 105, 157],
    [41, 99, 147, 195], [31, 79, 127, 179], [3, 55, 103, 155], [22, 74, 118, 174], [37, 91, 139, 187], [5, 91, 128, 178],
    [30, 86, 113, 166], [43, 97, 145, 193], [16, 97, 150, 186], [11, 63, 111, 163], [32, 71, 127, 160], [42, 55, 134, 157],
    [38, 88, 136, 184], [47, 74, 141, 189], [49, 77, 144, 193], [27, 92, 110, 181]];
static H2_ELE: [[u8; 4]; 100] = [
    [35, 13, 51, 60], [1, 44, 53, 24], [1, 45, 15, 6], [45, 15, 6, 1], [1, 44, 53, 24], [1, 45, 15, 6], [35, 46, 56, 15],
    [6, 1, 45, 15], [15, 6, 1, 45], [44, 53, 24, 1], [24, 1, 44, 30], [1, 45, 15, 6], [30, 24, 1, 44], [24, 1, 44, 30],
    [45, 15, 6, 1], [17, 38, 49, 11], [24, 1, 44, 30], [24, 1, 44, 53], [24, 1, 44, 53], [30, 24, 1, 44], [33, 42, 14, 24],
    [33, 42, 14, 24], [45, 15, 6, 1], [1, 45, 15, 6], [30, 24, 1, 44], [24, 1, 44, 53], [1, 44, 30, 24], [57, 25, 9, 41],
    [1, 45, 15, 6], [1, 45, 15, 6], [42, 36, 12, 57], [6, 1, 45, 15], [24, 1, 44, 53], [24, 1, 44, 30], [1, 45, 15, 6],
    [1, 45, 15, 6], [44, 53, 24, 1], [30, 24, 1, 44], [1, 44, 30, 24], [53, 24, 1, 44], [1, 44, 53, 24], [27, 28, 30, 31],
    [53, 24, 1, 44], [24, 1, 44, 30], [45, 15, 6, 1], [30, 24, 1, 44], [1, 45, 15, 6], [26, 22, 14, 2], [35, 13, 18, 60],
    [45, 15, 6, 1], [30, 1, 44, 7], [6, 1, 45, 15], [6, 1, 45, 15], [53, 24, 1, 44], [24, 1, 44, 53], [30, 24, 1, 44],
    [1, 44, 30, 24], [44, 53, 24, 1], [53, 24, 1, 44], [44, 30, 24, 1], [30, 24, 1, 44], [1, 44, 30, 24], [1, 44, 30, 24],
    [41, 16, 29, 51], [1, 44, 30, 24], [38, 23, 22, 7], [44, 53, 24, 1], [1, 45, 15, 6], [30, 24, 1, 44], [53, 24, 1, 44],
    [6, 1, 45, 15], [24, 1, 44, 53], [35, 46, 56, 15], [5, 33, 42, 14], [54, 7, 38, 23], [1, 45, 15, 6], [44, 30, 24, 1],
    [6, 1, 45, 15], [53, 24, 1, 44], [44, 53, 24, 1], [1, 44, 53, 24], [1, 44, 30, 24], [44, 30, 24, 1], [1, 44, 53, 24],
    [45, 15, 6, 1], [6, 1, 45, 15], [1, 44, 53, 24], [42, 47, 37, 32], [51, 60, 35, 13], [29, 28, 30, 31], [6, 1, 45, 15],
    [24, 1, 44, 53], [44, 53, 24, 1], [44, 30, 24, 1], [38, 49, 11, 17], [44, 30, 24, 1], [24, 1, 44, 30], [24, 1, 44, 30],
    [1, 44, 53, 24], [53, 24, 1, 44]];
static H3_IDX: [[u8; 4]; 44] = [
    [14, 35, 56, 70], [11, 29, 55, 73], [13, 39, 53, 69], [15, 34, 57, 71], [1, 27, 45, 54], [23, 41, 63, 87],
    [2, 20, 46, 68], [6, 24, 50, 61], [2, 26, 61, 79], [9, 33, 59, 77], [4, 30, 48, 74], [22, 42, 59, 76],
    [12, 38, 52, 68], [23, 43, 58, 77], [19, 21, 63, 64], [11, 25, 65, 82], [17, 39, 44, 75], [9, 35, 49, 72],
    [19, 29, 66, 84], [13, 36, 56, 82], [17, 43, 67, 81], [22, 40, 62, 86], [3, 21, 47, 69], [10, 24, 64, 83],
    [0, 37, 70, 86], [5, 31, 49, 75], [4, 40, 53, 84], [5, 41, 52, 85], [18, 28, 67, 85], [0, 26, 44, 55],
    [10, 28, 54, 72], [7, 30, 50, 81], [1, 36, 71, 87], [16, 38, 45, 74], [8, 34, 48, 73], [8, 32, 58, 76],
    [12, 37, 57, 83], [6, 31, 51, 80], [15, 33, 47, 79], [16, 42, 66, 80], [7, 25, 51, 60], [3, 27, 60, 78],
    [14, 32, 46, 78], [18, 20, 62, 65]];
static H3_ELE: [[u8; 4]; 44] = [
    [30, 24, 1, 44], [24, 1, 44, 30], [40, 32, 61, 18], [53, 24, 1, 44], [51, 60, 35, 13], [18, 15, 32, 61],
    [15, 6, 1, 45], [30, 24, 1, 44], [6, 1, 45, 15], [45, 15, 6, 1], [1, 45, 15, 6], [1, 44, 53, 24],
    [24, 1, 44, 53], [44, 30, 24, 1], [34, 33, 45, 36], [55, 9, 34, 3], [1, 44, 53, 24], [61, 47, 20, 8],
    [53, 24, 1, 44], [15, 6, 1, 45], [13, 18, 60, 35], [45, 15, 6, 1], [24, 1, 44, 53], [37, 32, 52, 47],
    [44, 53, 24, 1], [39, 36, 34, 33], [44, 35, 31, 50], [12, 25, 36, 14], [15, 35, 46, 56], [53, 24, 1, 44],
    [1, 44, 53, 24], [24, 1, 44, 30], [44, 30, 24, 1], [15, 6, 1, 45], [30, 24, 1, 44], [2, 50, 22, 14],
    [33, 42, 14, 5], [34, 3, 55, 9], [44, 35, 61, 50], [15, 6, 1, 45], [45, 15, 6, 1], [1, 44, 30, 24],
    [6, 1, 45, 15], [1, 44, 53, 24]];

#[cfg(test)]
mod tests {
    use super::*;

    /// A valid codeword: random information symbols, parity solved from H (Gaussian
    /// elimination over GF(64) on the parity columns).
    fn codeword(c: &Code, seed: u64) -> std::vec::Vec<u8> {
        let (m, n) = (c.idx.len(), c.n);
        let mut s = seed;
        let mut rnd = || { s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407); (s >> 33) as u8 & 63 };
        let mut code = std::vec![0u8; n];
        for v in code.iter_mut().take(n - m) { *v = rnd(); }
        // rows: sum over parity columns h * p = sum over info columns h * u (char 2)
        let mut a = std::vec![std::vec![0u8; m + 1]; m];
        for (r, (ix, el)) in c.idx.iter().zip(c.ele.iter()).enumerate() {
            for j in 0..4 {
                let col = ix[j] as usize;
                if col >= n - m { a[r][col - (n - m)] ^= el[j]; } else { a[r][m] ^= GF_MUL[el[j] as usize][code[col] as usize]; }
            }
        }
        for col in 0..m {
            let piv = (col..m).find(|&r| a[r][col] != 0).expect("singular");
            a.swap(col, piv);
            let inv = gf_inv(a[col][col]);
            for x in a[col].iter_mut() { *x = GF_MUL[inv as usize][*x as usize]; }
            for r in 0..m {
                if r != col && a[r][col] != 0 {
                    let f = a[r][col];
                    for k in 0..=m { let t = GF_MUL[f as usize][a[col][k] as usize]; a[r][k] ^= t; }
                }
            }
        }
        for r in 0..m { code[n - m + r] = a[r][m]; }
        assert!(parity_ok(c, &code));
        code
    }

    #[test]
    fn ldpc_corrects_noisy_codewords() {
        let mut w = Box::new(LdpcWork::new());
        for (c, name) in [(&SF2_CODE, "SF2"), (&SF3_CODE, "SF3")] {
            let mut ok = 0;
            let trials = 40;
            let mut s = 99u64;
            for t in 0..trials {
                let cw = codeword(c, t + 1);
                // BPSK + Gaussian noise at Es/N0 ~ 2 dB (sigma 0.56): ~4% symbol errors
                let mut soft = std::vec![0u8; 6 * c.n];
                for i in 0..c.n {
                    for j in 0..6 {
                        let b = (cw[i] >> (5 - j)) & 1;
                        s = s.wrapping_mul(6364136223846793005).wrapping_add(1);
                        let u1 = ((s >> 11) as f64 + 1.0) / (1u64 << 53) as f64;
                        s = s.wrapping_mul(6364136223846793005).wrapping_add(1);
                        let u2 = (s >> 11) as f64 / (1u64 << 53) as f64;
                        let g = (-2.0 * u1.ln()).sqrt() * (2.0 * core::f64::consts::PI * u2).cos();
                        let a = (if b == 1 { -1.0 } else { 1.0 }) + 0.56 * g;
                        soft[6 * i + j] = (128.0 - 48.0 * a).clamp(0.0, 255.0) as u8;
                    }
                }
                let mut bits = std::vec![0u8; 3 * c.n];
                if let Some(_) = decode(c, &soft, &mut bits, &mut w) {
                    let good = (0..c.n / 2).all(|i| (0..6).all(|j| bits[6 * i + j] == (cw[i] >> (5 - j)) & 1));
                    if good { ok += 1; }
                }
            }
            std::println!("{name}: {ok}/{trials} decoded at ~4% raw symbol errors");
            assert!(ok >= trials * 9 / 10);
        }
    }

    #[test]
    fn sf1_patterns_distinct() {
        assert_ne!(sf1a(23), sf1a(24));
        let a = sf1b(10);
        assert!((0..200).filter(|&s| s != 10).all(|s| sf1b(s).iter().zip(a.iter()).filter(|(x, y)| x != y).count() > 10));
    }
}
