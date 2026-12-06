//! What the receiver keeps across power cycles (hot start), as bytes for flash.
//!
//! Saved: every GPS and Galileo ephemeris, the Klobuchar ionosphere model, GPS-UTC leap
//! seconds, the learned Galileo-GPS offset, and the last position with the GPS time it was
//! saved at. The board has no battery-backed clock, so after power-up the time is unknown
//! until the first satellite's subframes give it (~12 s after lock); from then on the stored
//! ephemerides are used straight away (stale ones are rejected by their age, as always),
//! instead of waiting the 18-36 s each satellite takes to broadcast its own.

use crate::eph::{Ephemeris, Iono};
use crate::receiver::GAL_MAX_PRN;
use crate::solve::V3;

pub const MAGIC: u32 = 0x474E_5353;      // "GNSS"
pub const VERSION: u32 = 2;
/// Largest serialised size (header excluded): 33 + 37 ephemerides and the rest.
pub const MAX_BYTES: usize = 16 * 1024 - 32;

#[derive(Clone)]
pub struct Saved {
    pub week: u32,                       // GPS week and time of week of the save (0 = unknown)
    pub tow: f64,
    pub pos: Option<V3>,
    pub gal_offset: Option<f64>,
    pub iono: Option<Iono>,
    pub leap: i32,
    pub gps: [Option<Ephemeris>; 33],
    pub gal: [Option<Ephemeris>; GAL_MAX_PRN + 1],
    /// BeiDou (PRN, ephemeris): only as many as fit after GPS and Galileo
    pub bds: heapless::Vec<(u8, Ephemeris), 12>,
}

impl Default for Saved {
    fn default() -> Self {
        Self { week: 0, tow: 0.0, pos: None, gal_offset: None, iono: None, leap: 18,
               gps: [None; 33], gal: [None; GAL_MAX_PRN + 1], bds: heapless::Vec::new() }
    }
}

struct W<'a> { b: &'a mut [u8], n: usize }
impl W<'_> {
    fn put(&mut self, x: &[u8]) -> Option<()> {
        let end = self.n + x.len();
        self.b.get_mut(self.n..end)?.copy_from_slice(x);
        self.n = end;
        Some(())
    }
    fn f64(&mut self, v: f64) -> Option<()> { self.put(&v.to_le_bytes()) }
    fn u32(&mut self, v: u32) -> Option<()> { self.put(&v.to_le_bytes()) }
}
struct R<'a> { b: &'a [u8], n: usize }
impl R<'_> {
    fn get<const K: usize>(&mut self) -> Option<[u8; K]> {
        let v = self.b.get(self.n..self.n + K)?.try_into().ok()?;
        self.n += K;
        Some(v)
    }
    fn f64(&mut self) -> Option<f64> { Some(f64::from_le_bytes(self.get::<8>()?)) }
    fn u32(&mut self) -> Option<u32> { Some(u32::from_le_bytes(self.get::<4>()?)) }
}

fn put_eph(w: &mut W, e: &Ephemeris) -> Option<()> {
    w.put(&[e.gal as u8 | (e.bds as u8) << 1, e.ura, e.health, e.iode])?;
    w.u32(e.wn as u32 | (e.iodc as u32) << 16)?;
    for v in [e.tgd, e.toc, e.af0, e.af1, e.af2, e.crs, e.dn, e.m0, e.cuc, e.e, e.cus, e.sqrt_a,
              e.toe, e.cic, e.omega0, e.cis, e.i0, e.crc, e.omega, e.omegadot, e.idot, e.tow_sf1, e.a_dot, e.dn_dot] {
        w.f64(v)?;
    }
    Some(())
}

fn get_eph(r: &mut R) -> Option<Ephemeris> {
    let [gal, ura, health, iode] = r.get::<4>()?;
    let x = r.u32()?;
    let mut f = [0f64; 24];
    for v in f.iter_mut() { *v = r.f64()?; }
    Some(Ephemeris {
        gal: gal & 1 != 0, bds: gal & 2 != 0, a_dot: f[22], dn_dot: f[23], wn: x as u16, ura, health, iodc: (x >> 16) as u16, iode,
        tgd: f[0], toc: f[1], af0: f[2], af1: f[3], af2: f[4], crs: f[5], dn: f[6], m0: f[7],
        cuc: f[8], e: f[9], cus: f[10], sqrt_a: f[11], toe: f[12], cic: f[13], omega0: f[14],
        cis: f[15], i0: f[16], crc: f[17], omega: f[18], omegadot: f[19], idot: f[20], tow_sf1: f[21],
    })
}

impl Saved {
    /// Serialise into `out`; returns the length used.
    pub fn encode(&self, out: &mut [u8]) -> Option<usize> {
        let mut w = W { b: out, n: 0 };
        w.u32(self.week)?;
        w.f64(self.tow)?;
        w.put(&[self.pos.is_some() as u8, self.gal_offset.is_some() as u8, self.iono.is_some() as u8, 0])?;
        for v in self.pos.unwrap_or([0.0; 3]) { w.f64(v)?; }
        w.f64(self.gal_offset.unwrap_or(0.0))?;
        let io = self.iono.unwrap_or_default();
        for v in io.alpha.iter().chain(io.beta.iter()) { w.f64(*v)?; }
        w.u32(self.leap as u32)?;
        for list in [&self.gps[..], &self.gal[..]] {
            for (prn, e) in list.iter().enumerate() {
                if let Some(e) = e {
                    w.put(&[prn as u8])?;
                    put_eph(&mut w, e)?;
                }
            }
            w.put(&[0xFF])?;                 // end of this system's list
        }
        // BeiDou: as many as fit (each ~205 bytes), leaving room for the end mark
        for (prn, e) in self.bds.iter() {
            if w.n + 1 + 4 + 4 + 24 * 8 + 1 > w.b.len() { break; }
            w.put(&[*prn])?;
            put_eph(&mut w, e)?;
        }
        w.put(&[0xFF])?;
        Some(w.n)
    }

    pub fn decode(b: &[u8]) -> Option<Self> {
        let mut r = R { b, n: 0 };
        let mut s = Saved { week: r.u32()?, tow: r.f64()?, ..Saved::default() };
        let [has_pos, has_off, has_io, _] = r.get::<4>()?;
        let p = [r.f64()?, r.f64()?, r.f64()?];
        let off = r.f64()?;
        let mut io = Iono::default();
        for v in io.alpha.iter_mut().chain(io.beta.iter_mut()) { *v = r.f64()?; }
        s.leap = r.u32()? as i32;
        if has_pos != 0 { s.pos = Some(p); }
        if has_off != 0 { s.gal_offset = Some(off); }
        if has_io != 0 { s.iono = Some(io); }
        for sys in 0..3 {
            loop {
                let [prn] = r.get::<1>()?;
                if prn == 0xFF { break; }
                let e = get_eph(&mut r)?;
                if sys == 2 { let _ = s.bds.push((prn, e)); continue; }
                let slot = if sys == 0 { s.gps.get_mut(prn as usize)? } else { s.gal.get_mut(prn as usize)? };
                *slot = Some(e);
            }
        }
        Some(s)
    }
}

/// CRC-32 (IEEE), for the flash record.
pub fn crc32(b: &[u8]) -> u32 {
    let mut c = 0xFFFF_FFFFu32;
    for &x in b {
        c ^= x as u32;
        for _ in 0..8 { c = if c & 1 != 0 { (c >> 1) ^ 0xEDB8_8320 } else { c >> 1 }; }
    }
    !c
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn round_trip() {
        let mut s = Saved { week: 2448, tow: 55956.5, pos: Some([3.9e6, -0.012e6, 4.97e6]), gal_offset: Some(15.2),
                            iono: Some(Iono { alpha: [1e-8, 2e-8, 3e-8, 4e-8], beta: [1e5, 2e5, 3e5, 4e5] }),
                            leap: 18, ..Saved::default() };
        s.gps[5] = Some(Ephemeris { sqrt_a: 5153.7, e: 0.01, toe: 57600.0, iodc: 697, wn: 400, ..Default::default() });
        s.gal[33] = Some(Ephemeris { gal: true, sqrt_a: 5440.6, i0: 0.98, toe: 55800.0, ..Default::default() });
        let mut buf = [0u8; MAX_BYTES];
        let n = s.encode(&mut buf).unwrap();
        let d = Saved::decode(&buf[..n]).unwrap();
        assert_eq!(d.week, 2448);
        assert_eq!(d.pos, s.pos);
        assert_eq!(d.gal_offset, Some(15.2));
        assert_eq!(d.gps[5].unwrap().iodc, 697);
        assert_eq!(d.gps[5].unwrap().sqrt_a, 5153.7);
        assert!(d.gal[33].unwrap().gal);
        assert!(d.gps[6].is_none());
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        // the largest possible record fits
        let mut full = Saved::default();
        for p in 1..33 { full.gps[p] = s.gps[5]; }
        for p in 1..=GAL_MAX_PRN { full.gal[p] = s.gal[33]; }
        assert!(full.encode(&mut buf).is_some());
    }
}
