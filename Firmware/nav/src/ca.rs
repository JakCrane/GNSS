//! C/A code generator (IS-GPS-200 3.3.2.3).

use crate::consts::CODE_LEN;

/// G2 phase-selector taps for PRN 1..32 (Table 3-Ia).
const G2_TAPS: [(u8, u8); 32] = [
    (2, 6), (3, 7), (4, 8), (5, 9), (1, 9), (2, 10), (1, 8), (2, 9),
    (3, 10), (2, 3), (3, 4), (5, 6), (6, 7), (7, 8), (8, 9), (9, 10),
    (1, 4), (2, 5), (3, 6), (4, 7), (5, 8), (6, 9), (1, 3), (4, 6),
    (5, 7), (6, 8), (7, 9), (8, 10), (1, 6), (2, 7), (3, 8), (4, 9),
];

/// One code period as +1/-1 (chip 0 first; logic 0 -> +1, 1 -> -1). `prn` is 1..=32.
pub fn ca_code(prn: u8) -> [i8; CODE_LEN] {
    let (a, b) = G2_TAPS[(prn - 1) as usize];
    let (mut g1, mut g2) = (0x3FFu16, 0x3FFu16);   // bit 0 = stage 1 .. bit 9 = stage 10
    let tap = |r: u16, s: u8| (r >> (s - 1)) & 1;
    let mut out = [0i8; CODE_LEN];
    for c in out.iter_mut() {
        let bit = tap(g1, 10) ^ tap(g2, a) ^ tap(g2, b);
        *c = if bit == 0 { 1 } else { -1 };
        let f1 = tap(g1, 3) ^ tap(g1, 10);
        let f2 = tap(g2, 2) ^ tap(g2, 3) ^ tap(g2, 6) ^ tap(g2, 8) ^ tap(g2, 9) ^ tap(g2, 10);
        g1 = ((g1 << 1) | f1) & 0x3FF;
        g2 = ((g2 << 1) | f2) & 0x3FF;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    /// First 10 chips in octal, IS-GPS-200 Table 3-Ia ("1440" for PRN 1, ...).
    #[test]
    fn first_chips_match_spec() {
        let octal = [0o1440u16, 0o1620, 0o1710, 0o1744, 0o1133, 0o1455, 0o1131, 0o1454];
        for (i, &o) in octal.iter().enumerate() {
            let c = ca_code(i as u8 + 1);
            let mut v = 0u16;
            for k in 0..10 { v = (v << 1) | (c[k] < 0) as u16; }
            assert_eq!(v, o, "PRN {}", i + 1);
        }
    }
}
