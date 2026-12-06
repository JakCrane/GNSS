//! Subframe sync (pll.py's find_subframes, incrementally): every new bit, look 300 bits
//! back for the 10001011 preamble (either polarity: a Costas PLL may sit 180 deg out)
//! and check all ten words' parity (IS-GPS-200 20.3.5.2).
//!
//! A subframe that passes parity is only trusted once a second one agrees with it on
//! timing: same 6 s grid and TOW advancing by one per subframe. That throws out the rare
//! false match (seen in the field as a "subframe 7" and a repeated subframe 1, which
//! put the timeline days out).

pub const PREAMBLE: u32 = 0b1000_1011;
const SF_BITS: usize = 300;
const MS_PER_BIT: u64 = crate::consts::MS_PER_BIT;
const MS_PER_SF: u64 = crate::consts::MS_PER_SUBFRAME;
const TOW_PER_WEEK: u32 = 100_800;          // 6 s counts per week

/// Parity: (uses D30* (true) or D29* (false), data bits d1..d24 as a mask, d1 = bit 23).
const PARITY: [(bool, u32); 6] = {
    const fn m(bits: &[u8]) -> u32 {
        let mut v = 0;
        let mut i = 0;
        while i < bits.len() { v |= 1 << (24 - bits[i] as u32); i += 1; }
        v
    }
    [
        (false, m(&[1, 2, 3, 5, 6, 10, 11, 12, 13, 14, 17, 18, 20, 23])),
        (true,  m(&[2, 3, 4, 6, 7, 11, 12, 13, 14, 15, 18, 19, 21, 24])),
        (false, m(&[1, 3, 4, 5, 7, 8, 12, 13, 14, 15, 16, 19, 20, 22])),
        (true,  m(&[2, 4, 5, 6, 8, 9, 13, 14, 15, 16, 17, 20, 21, 23])),
        (true,  m(&[1, 3, 5, 6, 7, 9, 10, 14, 15, 16, 17, 18, 21, 22, 24])),
        (false, m(&[3, 5, 6, 8, 9, 10, 11, 13, 15, 19, 22, 23, 24])),
    ]
};

#[derive(Clone, Copy, Debug)]
pub struct Subframe {
    pub k: u64,             // grid index of the first ms of the preamble's first bit
    pub id: u8,             // 1..=5
    pub tow: u32,           // HOW TOW count: x6 s = GPS time of the NEXT subframe's start
    pub inverted: bool,
    pub words: [u32; 10],   // 24 data bits per word (D30* inversion undone), d1 = bit 23
}

impl Subframe {
    /// GPS time of week (s) at which this subframe started.
    pub fn t_start(&self) -> f64 { self.tow as f64 * 6.0 - 6.0 }
}

/// Check one 30-bit word (as sent, bit 29 = D1). Returns the corrected 24 data bits.
fn check_word(w: u32, d29s: bool, d30s: bool) -> Option<u32> {
    let raw = w >> 6;
    let d = if d30s { raw ^ 0xFF_FFFF } else { raw };
    for (j, &(use30, mask)) in PARITY.iter().enumerate() {
        let star = if use30 { d30s } else { d29s };
        let p = star as u32 ^ ((d & mask).count_ones() & 1);
        if p != (w >> (5 - j)) & 1 {
            return None;
        }
    }
    Some(d)
}

pub struct FrameSync {
    bits: [u8; SF_BITS],        // ring: 0, 1, or 2 = erased (missed bit)
    head: usize,                // next write position
    n: usize,                   // bits held (<= 300)
    last_k: Option<u64>,        // k of the newest bit
    anchor: Option<(u64, u32)>, // last trusted subframe (k, tow)
    pending: Option<Subframe>,  // passed parity, waiting for a second to agree
}

fn consistent(k0: u64, tow0: u32, k1: u64, tow1: u32) -> bool {
    if k1 <= k0 || (k1 - k0) % MS_PER_SF != 0 { return false; }
    let n = ((k1 - k0) / MS_PER_SF) as u32;
    (tow0 + n) % TOW_PER_WEEK == tow1
}

impl FrameSync {
    pub fn new() -> Self {
        Self { bits: [2; SF_BITS], head: 0, n: 0, last_k: None, anchor: None, pending: None }
    }

    /// The newest trusted subframe start (k, TOW count): the channel's time anchor.
    pub fn anchor(&self) -> Option<(u64, u32)> { self.anchor }

    fn push_raw(&mut self, b: u8) {
        self.bits[self.head] = b;
        self.head = (self.head + 1) % SF_BITS;
        self.n = (self.n + 1).min(SF_BITS);
    }

    /// One bit. Returns up to two trusted subframes (a pending one confirmed + this one).
    pub fn push(&mut self, k: u64, soft: i32) -> [Option<Subframe>; 2] {
        let mut out = [None, None];
        if let Some(lk) = self.last_k {
            if k <= lk || (k - lk) % MS_PER_BIT != 0 {
                *self = Self { anchor: self.anchor, pending: None, ..Self::new() };   // regrid
            } else {
                let missing = (k - lk) / MS_PER_BIT - 1;
                for _ in 0..missing.min(SF_BITS as u64) { self.push_raw(2); }
            }
        }
        self.last_k = Some(k);
        self.push_raw((soft > 0) as u8);
        if self.n < SF_BITS { return out; }

        // the oldest held bit is a subframe start candidate
        let at = |i: usize| self.bits[(self.head + i) % SF_BITS];
        let mut pre = 0u32;
        for i in 0..8 {
            let b = at(i);
            if b > 1 { return out; }
            pre = (pre << 1) | b as u32;
        }
        let inv = match pre {
            PREAMBLE => false,
            x if x == !PREAMBLE & 0xFF => true,
            _ => return out,
        };
        let mut words = [0u32; 10];
        let (mut d29s, mut d30s) = (false, false);     // word 10 always ends in 00
        for (w, word) in words.iter_mut().enumerate() {
            let mut v = 0u32;
            for i in 0..30 {
                let b = at(30 * w + i);
                if b > 1 { return out; }
                v = (v << 1) | ((b ^ inv as u8) as u32);
            }
            match check_word(v, d29s, d30s) {
                Some(d) => *word = d,
                None => return out,
            }
            d29s = v & 2 != 0;
            d30s = v & 1 != 0;
        }
        let tow = words[1] >> 7;
        let id = ((words[1] >> 2) & 7) as u8;
        if !(1..=5).contains(&id) || tow >= TOW_PER_WEEK {
            return out;
        }
        let k0 = k - (SF_BITS as u64 - 1) * MS_PER_BIT;
        let sf = Subframe { k: k0, id, tow, inverted: inv, words };

        if let Some((ak, at_)) = self.anchor {
            if consistent(ak, at_, k0, tow) {
                self.anchor = Some((k0, tow));
                self.pending = None;
                out[0] = Some(sf);
                return out;
            }
        }
        if let Some(p) = self.pending {
            if consistent(p.k, p.tow, k0, tow) {
                self.anchor = Some((k0, tow));
                self.pending = None;
                out[0] = Some(p);
                out[1] = Some(sf);
                return out;
            }
        }
        self.pending = Some(sf);
        out
    }
}

impl Default for FrameSync {
    fn default() -> Self { Self::new() }
}
