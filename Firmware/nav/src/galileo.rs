//! Galileo E1 OS: spreading codes and the I/NAV navigation message (E1-B).
//!
//! I/NAV on E1-B, per Galileo OS SIS ICD (parameters cross-checked against gnss-sdr's
//! Galileo_INAV.h / galileo_inav_message.cc / galileo_telemetry_decoder_gs.cc):
//!   - 250 symbols/s, one per 4 ms code period (= one dump of a Galileo channel)
//!   - page part: 1 s = 250 symbols = 10-symbol sync "0101100000" + 240 coded symbols
//!   - coded symbols: block interleaver, 8 rows x 30 columns; convolutional code K = 7,
//!     rate 1/2, G1 = 171o, G2 = 133o with G2's output inverted; 120 decoded bits per
//!     part, the last 6 a zero tail (so the encoder starts and ends each part in state 0)
//!   - two parts make a page: even (first bit 0) then odd (first bit 1). Data word
//!     (128 bits) = even bits 2..113 + odd bits 2..17; CRC-24Q over even[0..114] +
//!     odd[0..82] (196 bits), checksum in odd bits 82..105
//!   - word types 1..4: ephemeris + clock (same IODnav), 5: ionosphere, BGD, health, GST
//!
//! The Viterbi encoder's bit order (current input as the register's MSB or LSB) is the
//! one convention not pinned down by the sources above, so both are tried; the one that
//! passes the CRC on real pages is kept.

use crate::eph::Ephemeris;

pub const CODE_CHIPS: usize = 4092;
pub const MAX_PRN: u8 = 50;

/// E1 codes as the FPGA's code memory wants them: per PRN 1024 bytes, 512 pairs
/// (E1-C byte k, E1-B byte k), byte k = chips 8k..8k+7, first chip in the MSB, 1 = -1.
static CODES: &[u8; 51200] = include_bytes!("../data/gal_e1_codes.bin");

/// The 1024-byte code memory image for one PRN (1..=50).
pub fn code_image(prn: u8) -> &'static [u8] {
    let i = (prn as usize - 1) * 1024;
    &CODES[i..i + 1024]
}

/// One chip (0/1, 1 = -1) of E1-B (`data`) or E1-C.
pub fn chip(prn: u8, data: bool, k: usize) -> u8 {
    let byte = code_image(prn)[2 * (k >> 3) + data as usize];
    (byte >> (7 - (k & 7))) & 1
}

/// E1-C secondary code (CS25), one chip per 4 ms primary period.
pub const CS25: u32 = 0b0011100000001010110110010;

// ------------------------------------------------------------------ false-lock check
/// CS25 chip `i` (0..25) as +1 / -1 (first chip = MSB of CS25, logic 0 -> +1).
fn cs25(i: usize) -> i32 {
    if (CS25 >> (24 - (i % 25))) & 1 == 0 { 1 } else { -1 }
}

/// What the pilot's signs say about the carrier loop.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Lock { Good, False, Unsure }

/// Galileo false-lock check. With 4 ms dumps a Costas loop can settle 125 Hz off: the
/// phase then turns 180 deg every dump, which a Costas loop takes for sign flips and keeps
/// "locked" on, but every symbol is scrambled. The pilot tells them apart: locked
/// properly, the sign of its prompt follows the 25-chip secondary code (CS25), up to one
/// overall sign and an unknown start; locked 125 Hz off, it follows CS25 with every other
/// dump flipped. Fed one dump at a time; decides every WINDOW consecutive dumps.
pub struct LockCheck {
    signs: u64,          // bit i = 1 if dump i of the window had I_P < 0
    n: usize,
    last_k: Option<u64>,
}

impl LockCheck {
    pub const WINDOW: usize = 50;              // 200 ms, two CS25 periods

    pub fn new() -> Self { Self { signs: 0, n: 0, last_k: None } }

    /// One dump (grid index k, pilot I_P). A gap starts the window over.
    pub fn push(&mut self, k: u64, ip: i32) -> Option<Lock> {
        if self.last_k.is_some_and(|l| l + 1 != k) { self.n = 0; self.signs = 0; }
        self.last_k = Some(k);
        if ip < 0 { self.signs |= 1 << self.n; } else { self.signs &= !(1 << self.n); }
        self.n += 1;
        if self.n < Self::WINDOW { return None; }
        self.n = 0;
        let p = |i: usize| if self.signs >> i & 1 == 1 { -1 } else { 1 };
        let (mut good, mut bad) = (0i32, 0i32);
        for start in 0..25 {
            let (mut c0, mut c1) = (0i32, 0i32);
            for i in 0..Self::WINDOW {
                let x = p(i) * cs25(start + i);
                c0 += x;
                c1 += if i % 2 == 0 { x } else { -x };
            }
            good = good.max(c0.abs());
            bad = bad.max(c1.abs());
        }
        // a clean match agrees on >= 80% of dumps (|c| >= 30 of 50); the other pattern
        // then sits well below it
        let w = Self::WINDOW as i32;
        Some(if bad >= w * 6 / 10 && bad > good + w / 5 { Lock::False }
             else if good >= w * 6 / 10 && good > bad + w / 5 { Lock::Good }
             else { Lock::Unsure })
    }
}

impl Default for LockCheck {
    fn default() -> Self { Self::new() }
}

// ------------------------------------------------------------------ CRC-24Q
/// CRC-24Q (poly 0x1864CFB, init 0, MSB first) over `n` bits taken MSB-first from `bits`.
pub fn crc24q(bits: &[u8], n: usize) -> u32 {
    let mut crc: u32 = 0;
    for i in 0..n {
        let b = (bits[i] & 1) as u32;
        let top = ((crc >> 23) & 1) ^ b;
        crc = (crc << 1) & 0xFF_FFFF;
        if top != 0 { crc ^= 0x864CFB; }
    }
    crc
}

// ------------------------------------------------------------------ convolutional code
const POLYS: [(u8, u8); 2] = [(0o171, 0o133), (0o117, 0o155)];   // MSB = current input / reversed

#[inline]
fn parity(x: u8) -> u8 { (x.count_ones() & 1) as u8 }

/// Encoder (for tests): 120 bits -> 240 symbols (0/1), G2 inverted.
pub fn encode(bits: &[u8], conv: usize) -> [u8; 240] {
    let (g1, g2) = POLYS[conv];
    let mut s = 0u8;
    let mut out = [0u8; 240];
    for (i, &u) in bits.iter().take(120).enumerate() {
        let r = (u << 6) | s;
        out[2 * i] = parity(r & g1);
        out[2 * i + 1] = parity(r & g2) ^ 1;
        s = r >> 1;
    }
    out
}

/// Soft Viterbi, 120 bits from 240 symbol metrics (positive = 1), start and end in state 0.
fn viterbi(sym: &[f32; 240], conv: usize, out: &mut [u8; 120]) {
    let (g1, g2) = POLYS[conv];
    const NEG: f32 = -1.0e30;
    let mut pm = [NEG; 64];
    pm[0] = 0.0;
    let mut dec = [0u64; 120];             // survivor: which predecessor (bit = dropped oldest)
    for t in 0..120 {
        let (a, b) = (sym[2 * t], -sym[2 * t + 1]);     // undo G2's inversion
        let mut npm = [NEG; 64];
        let mut d = 0u64;
        for ns in 0..64u8 {
            // ns = (u << 5) | (s >> 1); predecessors s = ((ns << 1) & 63) | x, x = 0/1
            let u = ns >> 5;
            let mut best = NEG;
            let mut bx = 0;
            for x in 0..2u8 {
                let s = ((ns << 1) & 63) | x;
                if pm[s as usize] <= NEG { continue; }
                let r = (u << 6) | s;
                let c1 = if parity(r & g1) == 1 { a } else { -a };
                let c2 = if parity(r & g2) == 1 { b } else { -b };
                let m = pm[s as usize] + c1 + c2;
                if m > best { best = m; bx = x; }
            }
            npm[ns as usize] = best;
            d |= (bx as u64) << ns;
        }
        pm = npm;
        dec[t] = d;
    }
    let mut ns = 0u8;                       // the zero tail ends in state 0
    for t in (0..120).rev() {
        out[t] = ns >> 5;
        let x = ((dec[t] >> ns) & 1) as u8;
        ns = ((ns << 1) & 63) | x;
    }
}

// ------------------------------------------------------------------ page decoding
pub const SYNC: [u8; 10] = [0, 1, 0, 1, 1, 0, 0, 0, 0, 0];
const PART: usize = 250;

/// Deinterleave 240 symbols (8 rows x 30 columns: written row by row, read column by column).
fn deinterleave(inp: &[f32], out: &mut [f32; 240]) {
    for r in 0..8 {
        for c in 0..30 {
            out[c * 8 + r] = inp[r * 30 + c];
        }
    }
}

/// Interleave (for tests): the inverse of `deinterleave`.
pub fn interleave(inp: &[u8; 240]) -> [u8; 240] {
    let mut out = [0u8; 240];
    for r in 0..8 {
        for c in 0..30 {
            out[r * 30 + c] = inp[c * 8 + r];
        }
    }
    out
}

/// Decoded ephemeris words, collected per satellite until a full set (same IODnav).
#[derive(Clone, Default)]
pub struct WordSet {
    w: [Option<[u8; 16]>; 4],      // word types 1..4, 128 bits each
    bgd: f64,                      // BGD(E1, E5b), s (word 5)
    healthy: bool,
    have5: bool,
}

/// Unsigned / signed field from a 128-bit word (1-based bit `first`, `len` bits).
fn field(w: &[u8; 16], first: usize, len: usize) -> u64 {
    let mut v = 0u64;
    for i in first - 1..first - 1 + len {
        v = (v << 1) | ((w[i >> 3] >> (7 - (i & 7))) & 1) as u64;
    }
    v
}
fn sfield(w: &[u8; 16], first: usize, len: usize) -> f64 {
    let v = field(w, first, len);
    (if v >> (len - 1) & 1 == 1 { v as i64 - (1i64 << len) } else { v as i64 }) as f64
}
fn p2(e: i32) -> f64 { libm::exp2(e as f64) }
const PI: f64 = 3.1415926535898;

impl WordSet {
    /// Add one CRC-checked data word; returns a new ephemeris when 1..4 match.
    pub fn add(&mut self, prn: u8, w: &[u8; 16]) -> Option<Ephemeris> {
        let typ = field(w, 1, 6) as usize;
        match typ {
            1..=4 => self.w[typ - 1] = Some(*w),
            5 => {
                self.bgd = sfield(w, 58, 10) * p2(-32);
                let hs = field(w, 70, 2);           // E1-B signal health
                let dvs = field(w, 73, 1);          // E1-B data validity
                self.healthy = hs == 0 && dvs == 0;
                self.have5 = true;
                return None;
            }
            _ => return None,
        }
        let (w1, w2, w3, w4) = (self.w[0]?, self.w[1]?, self.w[2]?, self.w[3]?);
        let iod = field(&w1, 7, 10);
        if field(&w2, 7, 10) != iod || field(&w3, 7, 10) != iod || field(&w4, 7, 10) != iod {
            return None;
        }
        if field(&w4, 17, 6) as u8 != prn { return None; }    // SVID check
        let e = Ephemeris {
            gal: true,
            wn: 0,
            ura: field(&w3, 121, 8) as u8,                     // SISA index
            health: if !self.have5 || self.healthy { 0 } else { 1 },
            iodc: iod as u16,
            iode: (iod & 0xFF) as u8,
            tgd: self.bgd,
            toe: field(&w1, 17, 14) as f64 * 60.0,
            m0: sfield(&w1, 31, 32) * p2(-31) * PI,
            e: field(&w1, 63, 32) as f64 * p2(-33),
            sqrt_a: field(&w1, 95, 32) as f64 * p2(-19),
            omega0: sfield(&w2, 17, 32) * p2(-31) * PI,
            i0: sfield(&w2, 49, 32) * p2(-31) * PI,
            omega: sfield(&w2, 81, 32) * p2(-31) * PI,
            idot: sfield(&w2, 113, 14) * p2(-43) * PI,
            omegadot: sfield(&w3, 17, 24) * p2(-43) * PI,
            dn: sfield(&w3, 41, 16) * p2(-43) * PI,
            cuc: sfield(&w3, 57, 16) * p2(-29),
            cus: sfield(&w3, 73, 16) * p2(-29),
            crc: sfield(&w3, 89, 16) * p2(-5),
            crs: sfield(&w3, 105, 16) * p2(-5),
            cic: sfield(&w4, 23, 16) * p2(-29),
            cis: sfield(&w4, 39, 16) * p2(-29),
            toc: field(&w4, 55, 14) as f64 * 60.0,
            af0: sfield(&w4, 69, 31) * p2(-34),
            af1: sfield(&w4, 100, 21) * p2(-46),
            af2: sfield(&w4, 121, 6) * p2(-59),
            tow_sf1: 0.0, bds: false, a_dot: 0.0, dn_dot: 0.0,
        };
        e.plausible().then_some(e)
    }
}

/// Per-channel I/NAV decoder: feed one soft symbol per 4 ms dump.
pub struct Inav {
    buf: [i32; PART],          // ring of the last 250 symbols (0 = missed)
    head: usize,
    n: usize,
    last_k: Option<u64>,
    evens: [Option<([u8; 114], u64, usize)>; 6],   // recent even-part candidates: bits, first k, code order
    next_even: usize,
    conv: Option<usize>,       // Viterbi bit order that has passed the CRC
    pub pages_ok: u32,
    pub pages_bad: u32,
}

/// What a symbol produced.
#[derive(Clone, Copy, Debug)]
pub struct Word {
    pub data: [u8; 16],
    pub k: u64,                // dump index of the even part's first (sync) symbol
    pub pol: i8,               // +1: symbols arrived as sent; -1: inverted (carrier 180 deg out)
}

impl Default for Inav {
    fn default() -> Self { Self::new() }
}

impl Inav {
    pub fn new() -> Self {
        Self { buf: [0; PART], head: 0, n: 0, last_k: None, evens: [None; 6], next_even: 0, conv: None, pages_ok: 0, pages_bad: 0 }
    }

    pub fn conv(&self) -> Option<usize> { self.conv }

    fn push_raw(&mut self, v: i32) {
        self.buf[self.head] = v;
        self.head = (self.head + 1) % PART;
        self.n = (self.n + 1).min(PART);
    }

    /// One symbol: `k` = the channel's dump index (one per 4 ms; gaps become erasures),
    /// `soft` = data prompt in the carrier loop's frame. Returns a CRC-checked word.
    pub fn push(&mut self, k: u64, soft: i32) -> Option<Word> {
        if let Some(lk) = self.last_k {
            if k <= lk { *self = Self { conv: self.conv, pages_ok: self.pages_ok, pages_bad: self.pages_bad, ..Self::new() }; }
            else { for _ in 0..(k - lk - 1).min(PART as u64) { self.push_raw(0); } }
        }
        self.last_k = Some(k);
        self.push_raw(soft);
        if self.n < PART { return None; }
        let at = |i: usize| self.buf[(self.head + i) % PART];
        // sync pattern at the start of the held 250 symbols, either polarity
        let mut pol = 0i32;
        for (i, &s) in SYNC.iter().enumerate() {
            let v = at(i);
            if v == 0 { return None; }
            let b = (v > 0) as u8;
            let p = if b == s { 1 } else { -1 };
            if i == 0 { pol = p; } else if p != pol { return None; }
        }
        // normalise: positive = 1 as sent
        let mut scale = 0f32;
        for i in 10..PART { scale += libm::fabsf(at(i) as f32); }
        let scale = (scale / 240.0).max(1.0);
        let mut raw = [0f32; 240];
        for i in 0..240 { raw[i] = pol as f32 * at(10 + i) as f32 / scale; }
        let mut sym = [0f32; 240];
        deinterleave(&raw, &mut sym);
        let k_start = k + 1 - PART as u64;

        let convs: &[usize] = match self.conv { Some(c) => if c == 0 { &[0] } else { &[1] }, None => &[0, 1] };
        let mut tried_odd = false;
        for &cv in convs {
            let mut bits = [0u8; 120];
            viterbi(&sym, cv, &mut bits);
            if bits[114..].iter().any(|&b| b != 0) { continue; }       // tail must be zero
            if bits[0] == 0 {
                let mut e = [0u8; 114];
                e.copy_from_slice(&bits[..114]);
                // a chance sync match inside data can decode as an "even part" too, so keep a
                // few and pair the odd part with the one exactly one page part earlier
                self.evens[self.next_even] = Some((e, k_start, cv));
                self.next_even = (self.next_even + 1) % self.evens.len();
                continue;                    // (while the order is unknown: store it decoded both ways)
            }
            // odd part: needs the even part from exactly one second before
            let Some((ev, ek, _)) = self.evens.iter().flatten()
                .find(|(_, ek, c)| *ek + PART as u64 == k_start && *c == cv).copied()
                else { continue };
            tried_odd = true;
            let mut page = [0u8; 196 + 24];
            page[..114].copy_from_slice(&ev);
            page[114..].copy_from_slice(&bits[..106]);
            let crc = page[196..220].iter().fold(0u32, |a, &b| (a << 1) | b as u32);
            if crc24q(&page, 196) != crc {
                continue;
            }
            self.conv = Some(cv);
            self.pages_ok += 1;
            if page[1] != 0 || page[115] != 0 { return None; }          // alert page
            let mut data = [0u8; 16];
            for i in 0..128 {
                let b = if i < 112 { page[2 + i] } else { page[116 + i - 112] };
                data[i >> 3] |= b << (7 - (i & 7));
            }
            return Some(Word { data, k: ek, pol: pol as i8 });
        }
        if tried_odd { self.pages_bad += 1; }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lcg(seed: &mut u32) -> u32 { *seed = seed.wrapping_mul(1103515245).wrapping_add(12345); *seed >> 16 }

    /// Pilot signs from a good lock, a 125 Hz false lock, and noise, with sign errors.
    #[test]
    fn lock_check_tells_good_from_false_lock() {
        let mut seed = 7u32;
        for (kind, err_pct) in [(0, 0), (0, 10), (0, 20), (1, 0), (1, 10), (1, 20), (2, 50)] {
            let mut lc = LockCheck::new();
            let start = 13;
            let mut verdicts = vec![];
            for k in 0..500u64 {
                let mut s = cs25(start + k as usize);
                if kind == 1 && k % 2 == 1 { s = -s; }
                if kind == 2 { s = if lcg(&mut seed) & 1 == 0 { 1 } else { -1 }; }
                if (lcg(&mut seed) % 100) < err_pct { s = -s; }
                let ip = -1000 * s;                     // Costas: either overall sign
                if let Some(v) = lc.push(k + 100, ip) { verdicts.push(v); }
            }
            let want = [Lock::Good, Lock::False, Lock::Unsure][kind];
            let right = verdicts.iter().filter(|&&v| v == want).count();
            println!("kind {kind} errors {err_pct}%: {right}/{} windows say {:?}", verdicts.len(), want);
            let opposite = [Lock::False, Lock::Good, Lock::False][kind];
            assert!(verdicts.iter().all(|&v| v != opposite), "never the wrong verdict");
            if err_pct <= 10 { assert!(right >= verdicts.len() - 1); }
        }
    }

    #[test]
    fn crc24q_check_value() {
        // "123456789" -> 0xCDE703 (CRC-24Q / RTCM check value)
        let mut bits = [0u8; 72];
        for (i, c) in b"123456789".iter().enumerate() {
            for j in 0..8 { bits[8 * i + j] = (c >> (7 - j)) & 1; }
        }
        assert_eq!(crc24q(&bits, 72), 0xCDE703);
    }

    #[test]
    fn codes_match_ica_tables() {
        // E1-B PRN 1 starts F5D710 (hex) in the ICD table; E1-C PRN 1 starts B3F5 (from the npz)
        let mut v = 0u32;
        for k in 0..24 { v = (v << 1) | chip(1, true, k) as u32; }
        assert_eq!(v, 0xF5D710);
        assert_eq!(code_image(1)[0], 0xB3);
    }

    /// Encode a page (even + odd) with real CRC, interleave, add noise and a polarity flip,
    /// then decode symbol by symbol through Inav.
    fn synth_pages(conv: usize, words: &[[u8; 16]], flip: bool, noise: u32) -> Vec<i32> {
        let mut out = vec![];
        let mut seed = 12345u32;
        let mut rnd = || { seed = seed.wrapping_mul(1103515245).wrapping_add(12345); ((seed >> 16) & 0x7FFF) as i32 - 16384 };
        for w in words {
            let mut page = [0u8; 234];
            page[0] = 0; page[1] = 0;
            for i in 0..112 { page[2 + i] = (w[i >> 3] >> (7 - (i & 7))) & 1; }
            page[114] = 1; page[115] = 0;
            for i in 0..16 { let j = 112 + i; page[116 + i] = (w[j >> 3] >> (7 - (j & 7))) & 1; }
            let crc = crc24q(&page, 196);
            for i in 0..24 { page[196 + i] = ((crc >> (23 - i)) & 1) as u8; }
            for part in 0..2 {
                let mut bits = [0u8; 120];
                let src = if part == 0 { &page[0..114] } else { &page[114..228] };
                bits[..114].copy_from_slice(src);
                let sym = interleave(&encode(&bits, conv));
                for &s in SYNC.iter().chain(sym.iter()) {
                    let v = if s == 1 { 1000 } else { -1000 } * if flip { -1 } else { 1 };
                    out.push(v + (rnd() as i64 * noise as i64 / 16384) as i32);
                }
            }
        }
        out
    }

    fn word(typ: u8, fill: u8) -> [u8; 16] {
        let mut w = [fill; 16];
        w[0] = (typ << 2) | (w[0] & 3);
        w
    }

    #[test]
    fn decodes_synthetic_pages_both_conventions_and_polarities() {
        for conv in 0..2 {
            for flip in [false, true] {
                let words = [word(1, 0x5A), word(2, 0xC3), word(5, 0x11)];
                let syms = synth_pages(conv, &words, flip, 700);
                let mut d = Inav::new();
                let mut got = vec![];
                for (k, &s) in syms.iter().enumerate() {
                    if let Some(w) = d.push(k as u64 + 10, s) { got.push(w.data); }
                }
                if got.len() != 3 { println!("conv {conv} flip {flip}: got types {:?}, ok {} bad {}", got.iter().map(|w| w[0] >> 2).collect::<Vec<_>>(), d.pages_ok, d.pages_bad); }
                assert_eq!(got.len(), 3, "conv {conv} flip {flip}");
                assert_eq!(got[0], words[0]);
                assert_eq!(got[2], words[2]);
                assert_eq!(d.conv(), Some(conv));
            }
        }
    }
}
