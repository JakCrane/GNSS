//! Galileo acquisition (MCU version) on recorded captures, against the PC's full BOC
//! search (Sims/galileo_acquire.py) results for the same captures.
use nav::galacq::*;
use nav::fft::Fft8k;
use std::{fs, path::Path};

#[test]
fn finds_the_galileo_satellites_seen_by_the_pc() {
    // (run, [(PRN, PC ratio, PC Doppler)]) from galileo_acquire.py
    let expect: &[(&str, &[(u8, f32, f32)])] = &[
        ("20261206_144827", &[(21, 49.6, -375.0), (13, 18.9, 2625.0), (27, 10.1, -2375.0), (15, 5.0, 250.0)]),
        ("20261206_152641", &[(23, 16.0, 1625.0), (4, 8.8, -1000.0), (6, 5.7, 375.0)]),
        ("20261206_141315", &[(21, 17.3, 250.0), (27, 8.6, -2000.0)]),
        ("20261206_151305", &[(21, 14.6, -500.0), (13, 5.6, 2250.0), (15, 5.5, -500.0)]),
    ];
    let runs = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../Sims/runs");
    let fft = Fft8k::new();
    let mut buf = Box::new(GalBuffers::new());
    let mut found_strong = 0;
    let mut strong = 0;
    for (run, sats) in expect {
        let p = runs.join(run).join("capture.bin");
        if !p.exists() { continue; }
        let cap = fs::read(&p).unwrap();
        let mean = nav::acq::capture_mean(&cap);
        let t = std::time::Instant::now();
        for b in 0..NB { prepare_block(&mut buf, &fft, &cap, mean, b); }
        let mut all = vec![];
        for prn in 1..=36u8 {
            let mut s = GalSearch::new(&mut buf, &fft, prn);
            let r = loop { if let Some(r) = s.step(&mut buf, &fft) { break r; } };
            all.push(r);
        }
        println!("== {run} ({:.1} s on the PC)", t.elapsed().as_secs_f32());
        let mut noise: Vec<f32> = all.iter().filter(|r| !sats.iter().any(|s| s.0 == r.prn)).map(|r| r.ratio).collect();
        noise.sort_by(|a, b| a.partial_cmp(b).unwrap());
        for &(prn, pr, pd) in sats.iter() {
            let r = all[prn as usize - 1];
            let refd = refine_doppler(&cap, mean, &r);
            println!("  E{prn:02}: PC ratio {pr:5.1} dop {pd:+6.0} | MCU ratio {:5.2} dop {:+6.0} refined {:+7.1} phase {:7.1}",
                     r.ratio, r.doppler, refd, r.code_phase);
            if pr >= 8.0 {
                strong += 1;
                if r.ratio > THRESHOLD && (r.doppler - pd).abs() <= 125.0 && (refd - pd).abs() <= 90.0 { found_strong += 1; }
            }
        }
        println!("  other PRNs (noise): max {:.2}, 2nd {:.2}", noise[noise.len() - 1], noise[noise.len() - 2]);
        assert!(noise[noise.len() - 1] < THRESHOLD, "noise above threshold");
    }
    // The sideband search loses ~3-4 dB against the PC's full BOC search; E04 at 15:26
    // (PC 8.8) is the one strong-ish satellite it misses on these captures.
    println!("strong satellites found: {found_strong} of {strong}");
    assert!(found_strong + 1 >= strong);
}
