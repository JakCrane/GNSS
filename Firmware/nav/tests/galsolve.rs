//! Galileo in the fix: coarse-time integer resolution and the 5-unknown solve, with
//! synthetic Galileo satellites added to a real GPS fix (replay of run 15:26).
use nav::consts::{C, CHIP_RATE};
use nav::eph::Ephemeris;
use nav::receiver::{MeasCh, Receiver, PROMPT_LAG_CHIPS_GAL};
use nav::solve::{el_az, solve, Obs, SolveOpts, V3, tropo_delay};
use std::{fs, path::PathBuf};

fn root() -> PathBuf {
    std::env::var("REPLAY_DIR").map(PathBuf::from)
        .unwrap_or_else(|_| PathBuf::from("/tmp/claude-1000/s/999003191315/scratchpad/replay"))
}

fn rot(r: V3, tau: f64) -> V3 {
    let a = nav::eph::OMEGA_E * tau;
    [a.cos() * r[0] + a.sin() * r[1], -a.sin() * r[0] + a.cos() * r[1], r[2]]
}

/// Transmit time (sat clock) a Galileo satellite would show at the receiver, so that the
/// solver's model holds exactly with Galileo-GPS offset `dg` (m).
fn synth_t_raw(e: &Ephemeris, x: V3, t_rx: f64, dg: f64) -> f64 {
    let mut t = t_rx - 0.08;
    for _ in 0..6 {
        let (r, _) = e.position(t);
        let mut rs = r;
        for _ in 0..2 { let d = [rs[0]-x[0], rs[1]-x[1], rs[2]-x[2]]; rs = rot(r, (d[0]*d[0]+d[1]*d[1]+d[2]*d[2]).sqrt() / C); }
        let d = [rs[0]-x[0], rs[1]-x[1], rs[2]-x[2]];
        let rng = (d[0]*d[0]+d[1]*d[1]+d[2]*d[2]).sqrt();
        let (el, _) = el_az(x, rs);
        t = t_rx - (rng + dg + tropo_delay(el)) / C;
    }
    let mut t_raw = t;
    for _ in 0..3 { let (_, ek) = e.position(t); t_raw = t + e.clock(t, ek) - e.tgd; }
    t_raw
}

#[test]
fn galileo_coarse_time_and_combined_fix() {
    // a real GPS fix: replay one tick of r152641 through the GPS pipeline is long, so use
    // the ephemerides + Python's median position and a GPS-only solve on synthetic GPS too
    let dir = root().join("r152641");
    let Ok(ej) = fs::read_to_string(dir.join("ephemeris.json")) else { return };
    let field = |prn: u8, n: &str| -> f64 {
        let blk = &ej[ej.find(&format!("\"{prn}\"")).unwrap()..];
        let s = &blk[blk.find(&format!("\"{n}\":")).unwrap() + n.len() + 3..];
        s[..s.find([',', '\n', '}']).unwrap()].trim().parse().unwrap()
    };
    let gps_eph = |prn: u8| Ephemeris {
        gal: false, wn: 0, ura: 0, health: 0, iodc: 0, iode: 0,
        tgd: field(prn, "tgd"), toc: field(prn, "toc"), af0: field(prn, "af0"), af1: field(prn, "af1"),
        af2: field(prn, "af2"), crs: field(prn, "crs"), dn: field(prn, "dn"), m0: field(prn, "m0"),
        cuc: field(prn, "cuc"), e: field(prn, "e"), cus: field(prn, "cus"), sqrt_a: field(prn, "sqrt_a"),
        toe: field(prn, "toe"), cic: field(prn, "cic"), omega0: field(prn, "omega0"), cis: field(prn, "cis"),
        i0: field(prn, "i0"), crc: field(prn, "crc"), omega: field(prn, "omega"), omegadot: field(prn, "omegadot"),
        idot: field(prn, "idot"), tow_sf1: 0.0, bds: false, a_dot: 0.0, dn_dot: 0.0,
    };
    let x = nav::solve::geodetic_to_ecef(51.498182, -0.177348, 81.0);
    let t_rx = 55_956.123_456;                    // a GPS time in the run
    let gps: Vec<(u8, Ephemeris)> = [26u8, 28, 29, 31].iter().map(|&p| (p, gps_eph(p))).collect();
    // Galileo-like satellites: GPS orbits re-shaped to Galileo's radius, turned to stay in view
    let mut gal = vec![];
    for (k, base) in [26u8, 29, 31].iter().enumerate() {
        let mut e = gps_eph(*base);
        e.gal = true;
        e.sqrt_a = 29_600_000f64.sqrt();
        e.tgd = -3e-9;
        for shift in 0..40 {
            let mut f = e;
            f.omega0 += 0.15 * shift as f64 * if k % 2 == 0 { 1.0 } else { -1.0 };
            f.m0 += 0.3 * k as f64;
            let (r, _) = f.position(t_rx - 0.08);
            if el_az(x, r).0.to_degrees() > 20.0 { gal.push((21 + k as u8, f)); break; }
        }
    }
    assert!(gal.len() >= 2, "couldn't place synthetic Galileo satellites");

    let dg = 20.0;                                 // planted Galileo-GPS offset, m
    // 1. coarse time: latch reading -> transmit time, from a 50 m / 1 us wrong position/time
    for (prn, e) in &gal {
        let t_raw = synth_t_raw(e, x, t_rx, dg);
        let tau_chips = (t_raw % 4e-3) * CHIP_RATE + PROMPT_LAG_CHIPS_GAL;
        let chip = tau_chips.floor() as u16 % 4092;
        let phase = ((tau_chips - tau_chips.floor()) * 65536.0) as u16;
        let mc = MeasCh { gen: 1, k: 0, chip, phase, doppler: f64::NAN, cn0: 40.0, carr: f64::NAN, carr_ticks: 0 };
        let xe = [x[0] + 30.0, x[1] - 30.0, x[2] + 25.0];
        let got = Receiver::t_raw_gal(e, &mc, xe, t_rx + 1e-6);
        println!("E{prn}: true t_raw {t_raw:.9}  recovered {got:.9}  (diff {:.1} ns)", (got - t_raw) * 1e9);
        assert!((got - t_raw).abs() < 1e-9);
    }
    // 1b. page timing (no position): the page began on an even second, `dumps` 4 ms code
    // periods before the latch; one GPS satellite's time picks the even second
    let t_gps_ref = synth_t_raw(&gps[0].1, x, t_rx, 0.0);
    for (prn, e) in &gal {
        let t_raw = synth_t_raw(e, x, t_rx, dg);
        for back in [0.0, 2.0, 6.0] {                        // page decoded 0 / 2 / 6 s earlier
            let page_start = 2.0 * (t_raw / 2.0).floor() - back;
            let since = t_raw - page_start;
            let dumps = (since / 4e-3).floor();
            let tau_chips = (since - dumps * 4e-3) * CHIP_RATE + PROMPT_LAG_CHIPS_GAL;
            let page_k = 1_000u64;
            let mc = MeasCh { gen: 1, k: page_k + dumps as u64, chip: tau_chips.floor() as u16,
                              phase: ((tau_chips - tau_chips.floor()) * 65536.0) as u16,
                              doppler: f64::NAN, cn0: 40.0, carr: f64::NAN, carr_ticks: 0 };
            let got = Receiver::t_raw_gal_paged(page_k, &mc, t_gps_ref, 0.0);
            println!("E{prn}: page {back} s back: true {t_raw:.9} paged {got:.9} (diff {:.1} ns)", (got - t_raw) * 1e9);
            assert!((got - t_raw).abs() < 1e-9);
        }
    }
    // 2. combined solve: 4 GPS + Galileo, no noise: position, clock and offset come back
    let mut obs = vec![];
    for (prn, e) in &gps { obs.push((*prn, *e, synth_t_raw(e, x, t_rx, 0.0), false)); }
    for (prn, e) in &gal { obs.push((*prn, *e, synth_t_raw(e, x, t_rx, dg), true)); }
    let list: Vec<Obs> = obs.iter().map(|(p, e, t, g)| Obs { prn: *p, eph: e, t_raw: *t, doppler: f64::NAN, gal: *g, bds: false }).collect();
    let f = solve(&list, &SolveOpts { tropo: true, iono: None, x0: None, gal_prior: None, bds_prior: None }).unwrap();
    let err = ((f.pos[0]-x[0]).powi(2) + (f.pos[1]-x[1]).powi(2) + (f.pos[2]-x[2]).powi(2)).sqrt();
    println!("combined fix: {} sats ({} Galileo), position error {:.4} m, offset {:.3} m (planted {dg}), t_rx error {:.2} ns, PDOP {:.2}",
             f.n_used, f.n_gal, err, f.gal_offset_m, (f.t_rx - t_rx) * 1e9, f.pdop);
    assert_eq!(f.n_gal, gal.len());
    assert!(err < 0.01 && (f.gal_offset_m - dg).abs() < 0.01 && (f.t_rx - t_rx).abs() < 1e-10);
    let g = solve(&list[..4], &SolveOpts { tropo: true, iono: None, x0: None, gal_prior: None, bds_prior: None }).unwrap();
    println!("GPS only: PDOP {:.2} -> with Galileo {:.2}", g.pdop, f.pdop);
    // 3 GPS + 3 Galileo, nothing known (cold, page-timed): a fix with the offset solved
    if gal.len() >= 3 {
        let mixed: Vec<Obs> = vec![list[0], list[1], list[2], list[4], list[5], list[6]];
        let m = solve(&mixed, &SolveOpts { tropo: true, iono: None, x0: None, gal_prior: None, bds_prior: None }).unwrap();
        let err = ((m.pos[0]-x[0]).powi(2) + (m.pos[1]-x[1]).powi(2) + (m.pos[2]-x[2]).powi(2)).sqrt();
        println!("3 GPS + 3 Galileo, no prior: position error {:.4} m, offset {:.2} m, PDOP {:.1}", err, m.gal_offset_m, m.pdop);
        assert!(err < 0.05 && (m.gal_offset_m - dg).abs() < 0.05);
    }
    // 3 GPS + 1 Galileo with the offset known: still a fix (impossible without the prior)
    let few: Vec<Obs> = vec![list[0], list[1], list[2], list[4]];
    assert!(solve(&few, &SolveOpts { tropo: true, iono: None, x0: None, gal_prior: None, bds_prior: None }).is_none());
    let h = solve(&few, &SolveOpts { tropo: true, iono: None, x0: None, gal_prior: Some(dg), bds_prior: None }).unwrap();
    let err = ((h.pos[0]-x[0]).powi(2) + (h.pos[1]-x[1]).powi(2) + (h.pos[2]-x[2]).powi(2)).sqrt();
    println!("3 GPS + 1 Galileo with the offset prior: position error {:.4} m, PDOP {:.1}", err, h.pdop);
    assert!(err < 0.05);
}
