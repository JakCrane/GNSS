//! BeiDou B1C signal: codes (BDS-SIS-ICD-B1C-1.0, Dec 2017).
//!
//! Both primary codes (data, pilot) are 10230-chip Weil codes, truncated from length 10243;
//! the pilot's secondary code is an 1800-chip Weil code truncated from length 3607:
//!     W(k) = L(k) xor L((k + w) mod N),  code(n) = W((n + p - 1) mod N)
//! with L the Legendre sequence (L(k) = 1 for quadratic residues k != 0), w the phase
//! difference and p the truncation point of each PRN. Bits: 1 = -1, as everywhere here.
//!
//! The tables are the ICD's, as transcribed in T. Takasu's PocketSDR (sdr_code.py,
//! BSD 2-clause, (c) 2021-2026 T. Takasu); checked against real satellites in the board's
//! captures (tests/bdsacq.rs).
//!
//! Satellites: B1C is broadcast by the BeiDou-3 MEO and IGSO satellites (PRN 19..46 and
//! some above 46), not by the BeiDou-2 ones (PRN 1..18).

pub const CODE_CHIPS: usize = 10230;
pub const SEC_CHIPS: usize = 1800;
pub const MIN_PRN: u8 = 19;
pub const MAX_PRN: u8 = 63;
/// Code memory words (pilot byte, data byte), 8 chips each.
pub const IMAGE_WORDS: usize = CODE_CHIPS.div_ceil(8);

const N1: usize = 10243;
const N2: usize = 3607;

/// Legendre sequence of prime length N as bits (bit k = 1: k is a non-zero square mod N).
const fn legendre<const B: usize>(n: usize) -> [u8; B] {
    let mut t = [0u8; B];
    let mut i = 1;
    while i < n {
        let k = (i * i) % n;
        t[k >> 3] |= 1 << (k & 7);
        i += 1;
    }
    t
}

static L1: [u8; N1.div_ceil(8)] = legendre::<{ N1.div_ceil(8) }>(N1);
static L2: [u8; N2.div_ceil(8)] = legendre::<{ N2.div_ceil(8) }>(N2);

#[inline(always)]
fn bit(t: &[u8], k: usize) -> u8 { (t[k >> 3] >> (k & 7)) & 1 }

const DATA_W: [u16; 63] = [
    2678, 4802, 958, 859, 3843, 2232, 124, 4352, 1816, 1126, 1860, 4800, 2267, 424, 4192, 4333, 2656, 4148,
    243, 1330, 1593, 1470, 882, 3202, 5095, 2546, 1733, 4795, 4577, 1627, 3638, 2553, 3646, 1087, 1843, 216,
    2245, 726, 1966, 670, 4130, 53, 4830, 182, 2181, 2006, 1080, 2288, 2027, 271, 915, 497, 139, 3693, 2054,
    4342, 3342, 2592, 1007, 310, 4203, 455, 4318];
const DATA_P: [u16; 63] = [
    699, 694, 7318, 2127, 715, 6682, 7850, 5495, 1162, 7682, 6792, 9973, 6596, 2092, 19, 10151, 6297, 5766,
    2359, 7136, 1706, 2128, 6827, 693, 9729, 1620, 6805, 534, 712, 1929, 5355, 6139, 6339, 1470, 6867, 7851,
    1162, 7659, 1156, 2672, 6043, 2862, 180, 2663, 6940, 1645, 1582, 951, 6878, 7701, 1823, 2391, 2606, 822,
    6403, 239, 442, 6769, 2560, 2502, 5072, 7268, 341];
const PILOT_W: [u16; 63] = [
    796, 156, 4198, 3941, 1374, 1338, 1833, 2521, 3175, 168, 2715, 4408, 3160, 2796, 459, 3594, 4813, 586,
    1428, 2371, 2285, 3377, 4965, 3779, 4547, 1646, 1430, 607, 2118, 4709, 1149, 3283, 2473, 1006, 3670, 1817,
    771, 2173, 740, 1433, 2458, 3459, 2155, 1205, 413, 874, 2463, 1106, 1590, 3873, 4026, 4272, 3556, 128,
    1200, 130, 4494, 1871, 3073, 4386, 4098, 1923, 1176];
const PILOT_P: [u16; 63] = [
    7575, 2369, 5688, 539, 2270, 7306, 6457, 6254, 5644, 7119, 1402, 5557, 5764, 1073, 7001, 5910, 10060,
    2710, 1546, 6887, 1883, 5613, 5062, 1038, 10170, 6484, 1718, 2535, 1158, 526, 7331, 5844, 6423, 6968,
    1280, 1838, 1989, 6468, 2091, 1581, 1453, 6252, 7122, 7711, 7216, 2113, 1095, 1628, 1713, 6102, 6123,
    6070, 1115, 8047, 6795, 2575, 53, 1729, 6388, 682, 5565, 7160, 2277];
const SEC_W: [u16; 63] = [
    269, 1448, 1028, 1324, 822, 5, 155, 458, 310, 959, 1238, 1180, 1288, 334, 885, 1362, 181, 1648, 838, 313,
    750, 225, 1477, 309, 108, 1457, 149, 322, 271, 576, 1103, 450, 399, 241, 1045, 164, 513, 687, 422, 303,
    324, 495, 725, 780, 367, 882, 631, 37, 647, 1043, 24, 120, 134, 136, 158, 214, 335, 340, 661, 889, 929,
    1002, 1149];
const SEC_P: [u16; 63] = [
    1889, 1268, 1593, 1186, 1239, 1930, 176, 1696, 26, 1344, 1271, 1182, 1381, 1604, 1333, 1185, 31, 704,
    1190, 1646, 1385, 113, 860, 1656, 1921, 1173, 1928, 57, 150, 1214, 1148, 1458, 1519, 1635, 1257, 1687,
    1382, 1514, 1, 1583, 1806, 1664, 1338, 1111, 1706, 1543, 1813, 228, 2871, 2884, 1823, 75, 11, 63, 1937,
    22, 1768, 1526, 1402, 1445, 1680, 1290, 1245];

/// Chip `k` (0..10230) of PRN `prn`'s data (`data`) or pilot primary code: 0 = +1, 1 = -1.
pub fn chip(prn: u8, data: bool, k: usize) -> u8 {
    let i = prn as usize - 1;
    let (w, p) = if data { (DATA_W[i], DATA_P[i]) } else { (PILOT_W[i], PILOT_P[i]) };
    let j = (k + p as usize - 1) % N1;
    bit(&L1, j) ^ bit(&L1, (j + w as usize) % N1)
}

/// Chip `k` (0..1800) of PRN `prn`'s pilot secondary code: 0 = +1, 1 = -1.
pub fn sec_chip(prn: u8, k: usize) -> u8 {
    let i = prn as usize - 1;
    let j = (k + SEC_P[i] as usize - 1) % N2;
    bit(&L2, j) ^ bit(&L2, (j + SEC_W[i] as usize) % N2)
}

/// The channel code memory image: byte pairs (pilot, data), 8 chips each, first chip in
/// the MSB (the FPGA's layout, as for Galileo), zero-padded to whole words.
pub fn code_image(prn: u8, out: &mut [u8; 2 * IMAGE_WORDS]) {
    out.iter_mut().for_each(|b| *b = 0);
    for k in 0..CODE_CHIPS {
        let (w, j) = (k >> 3, 7 - (k & 7));
        out[2 * w] |= chip(prn, false, k) << j;
        out[2 * w + 1] |= chip(prn, true, k) << j;
    }
}

/// Bytes of the code memory image from word `word` on (pairs: pilot, data), as many as
/// fit in `out` (an even length) - built on the fly, for loading in chunks.
pub fn image_bytes(prn: u8, word: usize, out: &mut [u8]) {
    for (i, pair) in out.chunks_exact_mut(2).enumerate() {
        let (mut p, mut d) = (0u8, 0u8);
        for j in 0..8 {
            let k = 8 * (word + i) + j;
            let (cp, cd) = if k < CODE_CHIPS { (chip(prn, false, k), chip(prn, true, k)) } else { (0, 0) };
            p = (p << 1) | cp;
            d = (d << 1) | cd;
        }
        pair[0] = p;
        pair[1] = d;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn legendre_and_balance() {
        // half of 1..N are squares
        let n: u32 = (0..N1).map(|k| bit(&L1, k) as u32).sum();
        assert_eq!(n as usize, (N1 - 1) / 2);
        // Weil codes are near-balanced
        for prn in [19u8, 23, 46] {
            let ones: usize = (0..CODE_CHIPS).map(|k| chip(prn, false, k) as usize).sum();
            assert!((ones as i32 - 5115).abs() < 60, "PRN {prn}: {ones} ones");
        }
        let ones: usize = (0..SEC_CHIPS).map(|k| sec_chip(23, k) as usize).sum();
        assert!((ones as i32 - 900).abs() < 60);
    }
}
