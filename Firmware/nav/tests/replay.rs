//! Replays recorded runs (made by tools/export_replay.py) through the same code the
//! firmware runs: Front per channel -> Receiver -> fixes / NMEA, and compares with the
//! Python pipeline's results (ephemeris.json, position.csv).
//!
//! Replay data: $REPLAY_DIR/<name>/ (default: the scratch folder this was written with).
use nav::consts::NCH;
use nav::front::Front;
use nav::receiver::{MeasCh, MeasEpoch, Receiver};
use std::collections::BTreeMap;
use std::{fs, path::PathBuf};

fn replay_root() -> PathBuf {
    std::env::var("REPLAY_DIR").map(PathBuf::from)
        .unwrap_or_else(|_| PathBuf::from("/tmp/claude-1000/s/999003191315/scratchpad/replay"))
}

#[derive(Clone, Copy)]
struct Rec { d: u8, i: i32, q: i32, f: f32 }

fn load_recs(p: &PathBuf) -> Vec<Rec> {
    let b = fs::read(p).unwrap();
    b.chunks_exact(16).map(|c| {
        let w = |o: usize| [c[o], c[o + 1], c[o + 2], c[o + 3]];
        Rec { d: i32::from_le_bytes(w(0)) as u8, i: i32::from_le_bytes(w(4)), q: i32::from_le_bytes(w(8)),
              f: f32::from_le_bytes(w(12)) }
    }).collect()
}

struct Row { t_s: String, ch: usize, chip: u16, phase: u16, dumps: u8, recs: usize }

fn csv(p: &PathBuf) -> Vec<BTreeMap<String, String>> {
    let txt = fs::read_to_string(p).unwrap();
    let mut lines = txt.lines();
    let head: Vec<String> = lines.next().unwrap().split(',').map(String::from).collect();
    lines.map(|l| head.iter().cloned().zip(l.split(',').map(String::from)).collect()).collect()
}

pub struct Out {
    pub pred_err: Vec<(u8, f64, f64)>,      // (PRN, code error chips, Doppler error Hz)
    pub fixes: Vec<nav::solve::Fix>,
    pub rx: Receiver,
    pub false_locks: [u32; NCH],
    pub nmea: Vec<String>,
    pub raw: Vec<(u8, f64, f64, f64, u32)>,  // RTK raw: (PRN, second, pseudorange m, carrier cycles, lock)
}

fn replay(name: &str, mode: &str, setup: impl Fn(&mut Receiver)) -> Option<Out> {
    let dir = replay_root().join(name);
    if !dir.join(format!("meas_{mode}.csv")).exists() { return None; }
    let chans = csv(&dir.join("channels.csv"));
    let mut rx = Receiver::new();
    setup(&mut rx);
    let mut fronts: Vec<Front> = (0..NCH).map(|_| Front::new()).collect();
    let mut recs: Vec<Vec<Rec>> = vec![vec![]; NCH];
    let mut pos = [0usize; NCH];
    let mut doppler = [f64::NAN; NCH];
    // stand-in for the FPGA's carrier latch: the tracked frequency integrated (these runs
    // were recorded before it existed)
    let mut carr = [0f64; NCH];
    let mut carr_n = [0u32; NCH];
    for c in &chans {
        let ch: usize = c["ch"].parse().unwrap();
        let p = dir.join(format!("{mode}_ch{ch}.bin"));
        if p.exists() {
            recs[ch] = load_recs(&p);
            rx.start_channel(ch, c["prn"].parse().unwrap(), 1, false, false);
        }
    }
    let rows: Vec<Row> = csv(&dir.join(format!("meas_{mode}.csv"))).iter().map(|r| Row {
        t_s: r["t_s"].clone(), ch: r["ch"].parse().unwrap(), chip: r["chip"].parse().unwrap(),
        phase: r["phase"].parse().unwrap(), dumps: r["dumps"].parse().unwrap(),
        recs: r["records_so_far"].parse().unwrap(),
    }).collect();
    let mut out = Out { pred_err: vec![], fixes: vec![], rx: Receiver::new(), false_locks: [0; NCH], nmea: vec![], raw: vec![] };
    let mut pending: Vec<nav::receiver::Pred> = vec![];
    let prns: Vec<(usize, u8)> = chans.iter().map(|c| (c["ch"].parse().unwrap(), c["prn"].parse().unwrap())).collect();
    let mut feed = |ch: usize, upto: usize, rx: &mut Receiver, fl: &mut [u32; NCH], fronts: &mut Vec<Front>,
                    pos: &mut [usize; NCH], dop: &mut [f64; NCH], cr: &mut [f64; NCH]| {
        while pos[ch] < upto.min(recs[ch].len()) {
            let r = recs[ch][pos[ch]];
            let o = fronts[ch].push(r.d, r.i, r.q);
            if let Some(b) = o.bit { rx.on_bit(ch, 1, b.k, b.soft); }
            if o.false_lock { fl[ch] += 1; }
            // 100 ms running mean, as the firmware reports it
            dop[ch] = if dop[ch].is_nan() { r.f as f64 } else { dop[ch] + (r.f as f64 - dop[ch]) / 100.0 };
            cr[ch] += r.f as f64 * 1e-3;
            pos[ch] += 1;
        }
    };
    let mut i = 0;
    let mut ticks = 0;
    let mut ticks_seen: u32 = 0;
    while i < rows.len() {
        let mut j = i;
        while j < rows.len() && rows[j].t_s == rows[i].t_s { j += 1; }
        let mut ep = MeasEpoch { ch: [None; NCH], tick_id: ticks_seen };
        for r in &rows[i..j] {
            feed(r.ch, r.recs, &mut rx, &mut out.false_locks, &mut fronts, &mut pos, &mut doppler, &mut carr);
            if let Some(k) = fronts[r.ch].tick_k(r.dumps) {
                carr_n[r.ch] += 1;
                ep.ch[r.ch] = Some(MeasCh { gen: 1, k, chip: r.chip, phase: r.phase,
                                            doppler: doppler[r.ch], cn0: fronts[r.ch].cn0,
                                            carr: carr[r.ch], carr_ticks: carr_n[r.ch] });
            }
        }
        // aiding check: predictions made 1 s ago for this tick vs what was measured
        for p in pending.iter().filter(|p| p.tick_id == ticks_seen) {
            if let Some(&(ch, _)) = prns.iter().find(|x| x.1 == p.prn) {
                if let Some(mc) = ep.ch[ch] {
                    let meas = mc.chip as f64 + mc.phase as f64 / 65536.0 - nav::receiver::PROMPT_LAG_CHIPS;
                    let mut e = meas - p.pos_chips;
                    e -= (e / 1023.0).round() * 1023.0;
                    out.pred_err.push((p.prn, e, mc.doppler - p.doppler));
                }
            }
        }
        pending.retain(|p| p.tick_id > ticks_seen);
        let mut raw = heapless::Vec::new();
        if let Some((week, sec)) = rx.raw_epoch(&ep, &mut raw) {
            for o in &raw { out.raw.push((o.prn, sec, o.pr_m, o.carr_cyc, o.lock_ticks)); }
            // REPLAY_RAW_LOG=file: the same lines the board sends, for Sims/rinex.py
            if let Ok(p) = std::env::var("REPLAY_RAW_LOG") {
                use std::io::Write;
                let mut f = fs::OpenOptions::new().create(true).append(true).open(p).unwrap();
                writeln!(f, "$PGNSS,RAW,{week},{sec:.0},{}", raw.len()).unwrap();
                for o in &raw {
                    writeln!(f, "$PGNSS,RAWS,G{:02},{:.3},{:.4},{:.3},{:.1},{}", o.prn, o.pr_m, o.carr_cyc, o.doppler, o.cn0, o.lock_ticks).unwrap();
                }
            }
        }
        ticks_seen += 1;
        if let Some(f) = rx.on_meas(&ep) {
            if ticks_seen % 50 == 0 {
                rx.predictions(ticks_seen + 9, 0.0, |p| if !p.gal { pending.push(p) });
            }
            out.fixes.push(f);
            ticks += 1;
            if ticks % 10 == 0 && out.nmea.len() < 60 {
                rx.nmea("TRK", true, |l| out.nmea.push(l.to_string()));
            }
        }
        i = j;
    }
    for ch in 0..NCH { let n = recs[ch].len(); feed(ch, n, &mut rx, &mut out.false_locks, &mut fronts, &mut pos, &mut doppler, &mut carr); }
    out.rx = rx;
    Some(out)
}

fn median(mut v: Vec<f64>) -> f64 {
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    v[v.len() / 2]
}

#[test]
fn r152641_dll_matches_python() {
    let Some(o) = replay("r152641", "dll", |rx| { rx.use_iono = false; }) else { return };
    let dir = replay_root().join("r152641");
    // ephemerides vs ephemeris.json
    let ej = fs::read_to_string(dir.join("ephemeris.json")).unwrap();
    for prn in [26u8, 28, 29, 31] {
        let e = o.rx.ephemeris(prn).unwrap_or_else(|| panic!("no ephemeris for PRN {prn}"));
        let blk = &ej[ej.find(&format!("\"{prn}\"")).unwrap()..];
        let field = |n: &str| -> f64 {
            let s = &blk[blk.find(&format!("\"{n}\":")).unwrap() + n.len() + 3..];
            s[..s.find([',', '\n', '}']).unwrap()].trim().parse().unwrap()
        };
        for (n, v) in [("sqrt_a", e.sqrt_a), ("e", e.e), ("i0", e.i0), ("omega0", e.omega0), ("m0", e.m0),
                       ("af0", e.af0), ("toe", e.toe), ("crs", e.crs), ("idot", e.idot)] {
            let p = field(n);
            assert!((p - v).abs() <= 1e-12 * p.abs().max(1.0), "PRN {prn} {n}: python {p} rust {v}");
        }
    }
    // fixes vs position.csv
    let py = csv(&dir.join("position.csv"));
    let mut by_t: Vec<(f64, f64, f64, f64)> = py.iter().map(|r| (r["gps_tow_s"].parse().unwrap(),
        r["lat"].parse().unwrap(), r["lon"].parse().unwrap(), r["h_m"].parse().unwrap())).collect();
    by_t.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    let (mut dn, mut de, mut dh, mut matched) = (vec![], vec![], vec![], 0);
    for f in &o.fixes {
        let idx = by_t.partition_point(|p| p.0 < f.t_rx);
        for p in by_t.iter().skip(idx.saturating_sub(1)).take(2) {
            if (p.0 - f.t_rx).abs() < 1e-3 {
                dn.push((f.lat - p.1) * 111_320.0);
                de.push((f.lon - p.2) * 111_320.0 * f.lat.to_radians().cos());
                dh.push(f.h - p.3);
                matched += 1;
            }
        }
    }
    println!("{} rust fixes, {} python, {} matched by time", o.fixes.len(), py.len(), matched);
    let mx = |v: &Vec<f64>| v.iter().fold(0f64, |a, b| a.max(b.abs()));
    println!("max difference: north {:.4} m, east {:.4} m, up {:.4} m", mx(&dn), mx(&de), mx(&dh));
    assert!(matched > 1500, "too few matching fixes");
    assert!(mx(&dn) < 0.01 && mx(&de) < 0.01 && mx(&dh) < 0.06);   // position.csv: 7 decimals, h to 0.1 m
}

#[test]
fn r152641_dll_full_pipeline_and_nmea() {
    for sign in [1.0, -1.0] {
        let Some(o) = replay("r152641", "dll", |rx| { rx.doppler_sign = sign; }) else { return };
        let lat = median(o.fixes.iter().map(|f| f.lat).collect());
        let lon = median(o.fixes.iter().map(|f| f.lon).collect());
        let h = median(o.fixes.iter().map(|f| f.h).collect());
        let spd = median(o.fixes.iter().filter_map(|f| f.vel_enu).map(|v| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()).collect());
        println!("doppler sign {sign:+}: {} fixes (with iono), median {lat:.6} {lon:.6} h {h:.1}, median |v| {spd:.2} m/s, leap {}, iono {}",
                 o.fixes.len(), o.rx.leap_seconds(), o.rx.iono().is_some());
        if sign > 0.0 {
            // aiding: code position / Doppler predicted 1 s ahead vs measured
            let mut ce: Vec<f64> = o.pred_err.iter().map(|e| e.1.abs()).collect();
            let mut de: Vec<f64> = o.pred_err.iter().map(|e| e.2.abs()).collect();
            ce.sort_by(|a, b| a.partial_cmp(b).unwrap());
            de.sort_by(|a, b| a.partial_cmp(b).unwrap());
            println!("aiding, 1 s ahead, {} predictions: code error median {:.3} / 95% {:.3} / max {:.3} chips; Doppler error median {:.1} / 95% {:.1} Hz",
                     ce.len(), ce[ce.len() / 2], ce[ce.len() * 95 / 100], ce[ce.len() - 1], de[de.len() / 2], de[de.len() * 95 / 100]);
            assert!(ce.len() > 50 && ce[ce.len() * 95 / 100] < 1.0, "code predictions must land inside a +-1 chip window");
            // RTK raw data: one epoch per whole second, and code - carrier steady (the
            // carrier's sign matches the range's; the wrong sign drifts at twice the
            // range rate, hundreds of m/s)
            let secs: std::collections::BTreeSet<i64> = o.raw.iter().map(|r| r.1 as i64).collect();
            let (s0, s1) = (*secs.first().unwrap(), *secs.last().unwrap());
            println!("raw: {} observations, {} epochs over {} s", o.raw.len(), secs.len(), s1 - s0 + 1);
            assert!(secs.len() as i64 >= (s1 - s0 + 1) * 9 / 10, "an epoch every second");
            let lam = 299_792_458.0 / 1575.42e6;
            for prn in o.raw.iter().map(|r| r.0).collect::<std::collections::BTreeSet<_>>() {
                let v: Vec<_> = o.raw.iter().filter(|r| r.0 == prn).collect();
                let cmc = |r: &(u8, f64, f64, f64, u32)| r.2 - lam * r.3;
                let (a, b) = (v[0], v[v.len() - 1]);
                let slope = (cmc(b) - cmc(a)) / (b.1 - a.1);
                let rr = (b.2 - a.2) / (b.1 - a.1);
                println!("  PRN {prn}: {} epochs, range rate {rr:7.1} m/s, code-minus-carrier drift {slope:6.2} m/s", v.len());
                assert!(slope.abs() < 0.1 * rr.abs().max(50.0), "carrier phase sign");
            }
        }
        if sign > 0.0 {
            for l in o.nmea.iter().take(8) { print!("{l}"); }
        }
    }
}

#[test]
fn r152641_pll_false_lock_detected() {
    let Some(o) = replay("r152641", "pll", |_| {}) else { return };
    println!("false-lock windows per channel: {:?}", &o.false_locks[..4]);
    // a real false lock keeps the signal power (in I): C/N0 stays healthy, unlike noise
    let dir = replay_root().join("r152641");
    for ch in 0..4 {
        let mut f = Front::new();
        let mut cn = vec![];
        for (n, r) in load_recs(&dir.join(format!("pll_ch{ch}.bin"))).iter().enumerate() {
            f.push(r.d, r.i, r.q);
            if n % 1000 == 999 { cn.push(f.cn0); }
        }
        let mut sorted = cn.clone();
        sorted.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let min = sorted[0];
        let p10 = sorted[sorted.len() / 10];
        println!("ch{ch}: C/N0 min {min:.1}, 10th pct {p10:.1}, median {:.1} dB-Hz over {} s; first 5: {:?}",
                 sorted[sorted.len() / 2], cn.len(), &cn[..5]);
        assert!(p10 > 30.0);
    }
    assert!(o.false_locks[0] > 100 && o.false_locks[1] > 100 && o.false_locks[2] > 100);
    assert_eq!(o.false_locks[3], 0);
    let e = o.rx.ephemeris(26);
    assert!(e.is_some(), "ch3 (PRN 26, good board PLL) should decode");
}

#[test]
fn subframe4_pages_seen() {
    use nav::frame::FrameSync;
    for name in ["r152641", "r151305"] {
        for mode in ["dll", "pll"] {
            let dir = replay_root().join(name);
            for ch in 0..NCH {
                let p = dir.join(format!("{mode}_ch{ch}.bin"));
                if !p.exists() { continue; }
                let (mut f, mut fs) = (Front::new(), FrameSync::new());
                let mut ids = vec![];
                for r in load_recs(&p) {
                    if let Some(b) = f.push(r.d, r.i, r.q).bit {
                        for sf in fs.push(b.k, b.soft).into_iter().flatten() {
                            if sf.id == 4 {
                                let svid = (sf.words[2] >> 16) & 0x3F;
                                ids.push(svid);
                                if let Some((io, ls)) = nav::eph::decode_iono_utc(&sf) {
                                    println!("{name} {mode} ch{ch}: page 18: alpha {:?} beta {:?} leap {ls}", io.alpha, io.beta);
                                }
                            }
                        }
                    }
                }
                println!("{name} {mode} ch{ch}: subframe 4 SV IDs {ids:?}");
            }
        }
    }
}
