//! BeiDou B1C acquisition (MCU version) on recorded captures, against the PC's full
//! search (Sims/beidou_acquire.py) for the same captures.
use nav::bdsacq::*;
use std::{fs, path::Path};

#[test]
fn finds_the_b1c_satellites_seen_by_the_pc() {
    // (capture, [(PRN, PC ratio, PC Doppler, PC code phase)]) from beidou_acquire.py
    let expect: &[(&str, &[(u8, f32, f32, f32)])] = &[
        ("runs/20261206_165241", &[(23, 18.76, -2375.0, 6212.9), (28, 10.31, 2125.0, 3678.6),
                                   (37, 7.69, 750.0, 3370.4), (38, 4.94, -1250.0, 2860.7)]),
        ("Sims/runs/20261206_192219", &[(27, 9.02, 1000.0, 4661.8), (28, 13.28, -1625.0, 6133.3), (37, 3.23, -3375.0, 5240.6)]),
        ("Sims/runs/20261206_151305", &[(23, 16.22, 125.0, 3800.0), (25, 16.29, -2375.0, 8484.2),
                                        (34, 18.04, -1750.0, 8326.1), (38, 12.11, 1750.0, 6101.6)]),
    ];
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mut fft = Box::new(Fft16k::empty());
    fft.init();
    let mut buf = Box::new(BdsBuffers::new());
    let mut wk = Box::new(BdsWork::new());
    let mut hits = 0;
    let mut noise_max = 0f32;
    for (run, sats) in expect {
        let p = root.join(run).join("capture.bin");
        if !p.exists() { continue; }
        let cap = fs::read(&p).unwrap();
        let mean = nav::acq::capture_mean(&cap);
        let t = std::time::Instant::now();
        for b in 0..NB { prepare_block(&mut buf, &mut wk, &fft, &cap, mean, b); }
        let mut all = vec![];
        for prn in (1..=5u8).chain(19..=46) {
            let mut s = BdsSearch::new(&mut buf, &mut wk, &fft, prn);
            let r = loop { if let Some(r) = s.step(&buf, &mut wk, &fft) { break r; } };
            all.push(r);
        }
        println!("== {run} ({:.1} s on the PC)", t.elapsed().as_secs_f32());
        for r in &all {
            if !sats.iter().any(|s| s.0 == r.prn) { noise_max = noise_max.max(r.ratio); }
        }
        for &(prn, pr, pd, pc) in sats.iter() {
            let r = *all.iter().find(|r| r.prn == prn).unwrap();
            let refd = refine_doppler(&cap, mean, &r);
            let dc = (r.code_phase - pc + 5115.0).rem_euclid(10230.0) - 5115.0;
            println!("  C{prn:02}: PC ratio {pr:5.2} dop {pd:+6.0} | MCU ratio {:5.2} dop {:+6.0} refined {:+7.1} phase {:7.1} (PC - MCU {:+.1} chips)",
                     r.ratio, r.doppler, refd, r.code_phase, dc);
            if r.ratio > THRESHOLD && (r.doppler - pd).abs() <= 150.0 && dc.abs() < 1.5 {
                hits += 1;
                // the recheck: a narrow band around a hint whose Doppler is 250 Hz stale
                // finds the same peak
                let center = ((refd + 250.0) / DOP_STEP).round() as i32;
                let mut n = BdsSearch::around(&mut buf, &mut wk, &fft, prn, center, 3);
                let q = loop { if let Some(q) = n.step(&buf, &mut wk, &fft) { break q; } };
                println!("        recheck (+-3 bins around {:+.0} Hz): ratio {:5.2} dop {:+6.0} phase {:7.1}",
                         center as f32 * DOP_STEP, q.ratio, q.doppler, q.code_phase);
                assert!(q.ratio > THRESHOLD && q.doppler == r.doppler && (q.code_phase - r.code_phase).abs() < 0.01);
            }
        }
    }
    println!("noise (other PRNs) max ratio {noise_max:.2}; satellites found {hits}");
    assert!(noise_max < THRESHOLD, "noise crosses the threshold");
    assert!(hits >= 9, "the satellites the PC finds at ratio > 4 must be found");
}
