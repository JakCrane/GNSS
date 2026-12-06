//! Acquisition on every recorded capture in Sims/runs vs acquire.py's acquisition.txt.
use nav::acq::*;
use nav::fft::Fft;
use std::{fs, path::Path};

fn python_results(path: &Path) -> Vec<(u8, f32, f32, Option<f32>, bool)> {
    let txt = fs::read_to_string(path).unwrap();
    txt.lines().skip(1).filter_map(|l| {
        let f: Vec<&str> = l.split_whitespace().collect();
        if f.len() < 4 { return None; }
        let prn = f[0].parse().ok()?;
        let acq = l.contains("ACQUIRED");
        let refined = if acq { f[3].parse().ok() } else { None };
        Some((prn, f[1].parse().ok()?, f[2].parse().ok()?, refined, acq))
    }).collect()
}

#[test]
fn matches_python_on_recorded_captures() {
    let runs = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../Sims/runs");
    let fft = Fft::new();
    let mut buf = Box::new(AcqBuffers::new());
    let mut checked = 0;
    let mut dirs: Vec<_> = fs::read_dir(&runs).unwrap().flatten().map(|e| e.path()).collect();
    dirs.sort();
    for run in dirs {
        let (cap_p, acq_p) = (run.join("capture.bin"), run.join("acquisition.txt"));
        if !cap_p.exists() || !acq_p.exists() { continue; }
        let cap = fs::read(&cap_p).unwrap();
        if cap.len() != CAPTURE_BYTES { continue; }
        let py = python_results(&acq_p);
        let t = std::time::Instant::now();
        let mean = capture_mean(&cap);
        prepare(&mut buf, &fft, &cap, mean);
        let mut ours = vec![];
        for prn in 1..=32u8 {
            let mut s = PrnSearch::new(&mut buf, &fft, prn);
            let r = loop { if let Some(r) = s.step(&mut buf, &fft) { break r; } };
            ours.push(r);
        }
        let dt = t.elapsed();
        println!("== {} ({:.2} s)", run.file_name().unwrap().to_string_lossy(), dt.as_secs_f32());
        for (prn, pr, pd, pref, pacq) in &py {
            let r = ours[(*prn - 1) as usize];
            let acq = r.ratio > THRESHOLD;
            if *pacq || acq {
                let refd = if acq { refine_doppler(&cap, mean, r.prn, r.doppler, r.code_phase) } else { f32::NAN };
                println!("  PRN {:2}: python ratio {:5.2} dop {:+6.0} ref {:>7}  | rust ratio {:5.2} dop {:+6.0} ref {:+7.0} phase {:7.1}",
                         prn, pr, pd, pref.map(|v| format!("{v:+.0}")).unwrap_or("-".into()),
                         r.ratio, r.doppler, refd, r.code_phase);
                if *pacq && *pr > 4.0 {
                    assert!(acq, "PRN {prn} acquired by python (ratio {pr}) but not by us");
                    assert!((r.doppler - pd).abs() <= 500.0, "PRN {prn} doppler {} vs {}", r.doppler, pd);
                    if let Some(p) = pref { assert!((refd - p).abs() < 60.0, "PRN {prn} refined {refd} vs {p}"); }
                }
            }
        }
        checked += 1;
    }
    assert!(checked > 0);
}
