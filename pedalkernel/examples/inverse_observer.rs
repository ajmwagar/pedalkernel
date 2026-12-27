//! SPIKE (2026-12-26): synthetic inverse solver / unknown-input observer.
//!
//! Question: given a known PedalKernel device model and only its output
//! y(t), can we recover its input x(t) in realtime?
//!
//! Method: per-sample damped secant/Newton. The inverse holds a model
//! instance at state(t-1); trial inputs are evaluated on `clone()`s of
//! that state (this spike added `Clone` derives to CompiledPedal and 18
//! field types in pedalkernel-rt — the enabling API finding), solving
//! model_step(state, x) = y_measured. A Tikhonov damping term
//! (lambda) regularizes where the Jacobian dy/dx -> 0 (hard clipping):
//! dx = -f*J/(J^2+lambda^2), i.e. a prior pulling x toward the
//! extrapolated prediction x_pred = 2*x(t-1)-x(t-2).
//!
//! No cheating: inverse sees only y (+noise), the model, knob settings,
//! and a silence-settled initial state (0.25 s warmup, same for forward).
//!
//! Run: cargo run --release -p pedalkernel --example inverse_observer
//! Output: markdown tables on stdout.

use pedalkernel::compiler::compile_pedal;
use pedalkernel::dsl::parse_pedal_file;
use pedalkernel::PedalProcessor;
use std::time::Instant;

const SR: f64 = 48_000.0;
const WARMUP: usize = 12_000; // 0.25 s silence, bias settle
const N: usize = 24_000; // 0.5 s signal

fn compile(source: &str, knobs: &[(&str, f64)]) -> pedalkernel::compiler::CompiledPedal {
    let pedal = parse_pedal_file(source).expect("parse");
    let mut proc = compile_pedal(&pedal, SR).expect("compile");
    for (k, v) in knobs {
        proc.set_control(k, *v);
    }
    proc
}

// ---------- ground-truth signals (peak ~0.2, guitar DI-ish volts) ----------
fn pluck() -> Vec<f64> {
    // 110 Hz harmonic stack, 1/k^1.3 spectrum, exp decay, slight pick attack
    (0..N)
        .map(|i| {
            let t = i as f64 / SR;
            let env = (1.0 - (-t / 0.002).exp()) * (-t / 0.35).exp();
            let mut s = 0.0;
            for k in 1..=24 {
                let f = 110.0 * k as f64;
                s += (k as f64).powf(-1.3) * (2.0 * std::f64::consts::PI * f * t).sin();
            }
            0.09 * env * s
        })
        .collect()
}
fn sweep() -> Vec<f64> {
    let (f0, f1) = (50.0f64, 6000.0f64);
    let mut phase = 0.0;
    (0..N)
        .map(|i| {
            let frac = i as f64 / N as f64;
            let f = f0 * (f1 / f0).powf(frac);
            phase += 2.0 * std::f64::consts::PI * f / SR;
            0.15 * phase.sin()
        })
        .collect()
}
fn noise_burst() -> Vec<f64> {
    let mut seed = 0x1234_5678_9abc_def0u64;
    let mut lp = 0.0;
    (0..N)
        .map(|i| {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            let white = (seed as f64 / u64::MAX as f64) * 2.0 - 1.0;
            lp += 0.25 * (white - lp); // crude pink-ish
            let t = i as f64 / SR;
            let env = if t < 0.05 {
                t / 0.05
            } else {
                (-(t - 0.05) / 0.12).exp()
            };
            0.55 * env * lp
        })
        .collect()
}

fn add_noise(y: &mut [f64], dbfs_rms: f64, seed0: u64) {
    let rms = 10f64.powf(dbfs_rms / 20.0);
    let mut seed = seed0;
    for v in y.iter_mut() {
        // Irwin-Hall approx gaussian, unit-ish variance scaled
        let mut g = 0.0;
        for _ in 0..4 {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            g += (seed as f64 / u64::MAX as f64) * 2.0 - 1.0;
        }
        *v += rms * g * 0.866; // var of sum4 uniform(-1,1)=4/3, scale to ~1
    }
}

struct InvStats {
    x_hat: Vec<f64>,
    iters: f64,        // mean trial forwards per sample (excl. commit step)
    fail_pct: f64,     // % samples |residual| > 1e-4 after solve
    low_jac_pct: f64,  // % samples |J| < 0.05 (identifiability weak)
    mean_conf: f64,    // mean J^2/(J^2+lambda^2)
    wall_s: f64,
}


const LOOKAHEAD: usize = 8; // samples; impulse peak lag 5 (RAT) / 7 (SOOT)

/// Sequential delayed scalar inverse: solve x(t) from y(t+D), D=LOOKAHEAD,
/// predicting x(t+1..t+D) by damped linear extrapolation from the candidate.
/// One unknown at a time — no ill-conditioned block deconvolution.
fn inverse_seq(source: &str, knobs: &[(&str, f64)], y: &[f64], lambda: f64) -> InvStats {
    let mut proc = compile(source, knobs);
    for _ in 0..WARMUP { proc.process(0.0); }
    let t0 = Instant::now();
    let mut x_hat = Vec::with_capacity(y.len());
    let (mut xp, mut xpp) = (0.0f64, 0.0f64);
    let (mut tot, mut fails, mut low, mut conf) = (0u64, 0u64, 0u64, 0.0f64);
    for t in 0..y.len() {
        let ym = if t + LOOKAHEAD < y.len() { y[t + LOOKAHEAD] } else { y[y.len() - 1] };
        let eval = |proc: &pedalkernel::compiler::CompiledPedal, cand: f64| -> f64 {
            let mut trial = proc.clone();
            let slope = (cand - xp).clamp(-0.02, 0.02);
            let mut out = 0.0;
            for k in 0..=LOOKAHEAD {
                let xv = if k == 0 { cand } else { (cand + slope * k as f64 * 0.9f64.powi(k as i32)).clamp(-1.0, 1.0) };
                out = trial.process(xv);
            }
            out - ym
        };
        let x_pred = (0.9995 * xp + 0.7 * (xp - xpp).clamp(-0.02, 0.02)).clamp(-1.0, 1.0);
        let mut x = x_pred;
        let mut f = eval(&proc, x);
        let d = 0.01;
        let mut jac = (eval(&proc, x + d) - f) / d;
        let mut iters = 2u64;
        for _ in 0..6 {
            if f.abs() < 1e-7 { break; }
            let dx = ((-(jac * f + lambda * lambda * (x - x_pred))) / (jac * jac + lambda * lambda)).clamp(-0.03, 0.03);
            let xn = (x + dx).clamp(xp - 0.04, xp + 0.04).clamp(-1.0, 1.0);
            let fn_ = eval(&proc, xn);
            iters += 1;
            if (xn - x).abs() > 1e-12 { jac = (fn_ - f) / (xn - x); }
            x = xn; f = fn_;
            if dx.abs() < 1e-10 { break; }
        }
        if f.abs() > 1e-4 { fails += 1; }
        if jac.abs() < 0.05 { low += 1; }
        conf += jac * jac / (jac * jac + lambda * lambda + 1e-18);
        tot += iters;
        proc.process(x);
        x_hat.push(x);
        xpp = xp; xp = x;
    }
    let n = y.len() as f64;
    InvStats { x_hat, iters: tot as f64 / n, fail_pct: 100.0 * fails as f64 / n,
        low_jac_pct: 100.0 * low as f64 / n, mean_conf: conf / n, wall_s: t0.elapsed().as_secs_f64() }
}

fn forward(source: &str, knobs: &[(&str, f64)], x: &[f64]) -> (Vec<f64>, f64) {
    let mut proc = compile(source, knobs);
    for _ in 0..WARMUP {
        proc.process(0.0);
    }
    let t0 = Instant::now();
    let y: Vec<f64> = x.iter().map(|&s| proc.process(s)).collect();
    (y, t0.elapsed().as_secs_f64())
}

fn null_db(x: &[f64], xh: &[f64]) -> f64 {
    // skip first 5 ms (observer lock-on)
    let skip = 240;
    let (mut sig, mut err) = (0.0, 0.0);
    for i in skip..x.len() {
        sig += x[i] * x[i];
        err += (x[i] - xh[i]).powi(2);
    }
    10.0 * (sig / err.max(1e-18)).log10()
}

// naive DFT band error (dB, error/signal per band), 8192-pt window mid-signal
fn band_errors(x: &[f64], xh: &[f64]) -> [f64; 4] {
    let start = 8192;
    let m = 8192usize;
    let bands = [(50.0, 250.0), (250.0, 1000.0), (1000.0, 4000.0), (4000.0, 12000.0)];
    let mut out = [0.0; 4];
    for (bi, (lo, hi)) in bands.iter().enumerate() {
        let (mut sig, mut err) = (0.0, 0.0);
        let k_lo = (*lo * m as f64 / SR) as usize;
        let k_hi = (*hi * m as f64 / SR) as usize;
        for k in k_lo..k_hi.max(k_lo + 1) {
            let (mut sr, mut si, mut er, mut ei) = (0.0, 0.0, 0.0, 0.0);
            for n in 0..m {
                let ang = -2.0 * std::f64::consts::PI * (k * n) as f64 / m as f64;
                let (c, s) = (ang.cos(), ang.sin());
                sr += x[start + n] * c;
                si += x[start + n] * s;
                let e = x[start + n] - xh[start + n];
                er += e * c;
                ei += e * s;
            }
            sig += sr * sr + si * si;
            err += er * er + ei * ei;
        }
        out[bi] = 10.0 * (err.max(1e-18) / sig.max(1e-18)).log10();
    }
    out
}

fn run_case(
    label: &str,
    fwd_src: &str,
    inv_src: &str,
    knobs: &[(&str, f64)],
    sig_name: &str,
    x: &[f64],
    noise_db: Option<f64>,
    lambda: f64,
) {
    let (mut y, fwd_wall) = forward(fwd_src, knobs, x);
    let y_peak = y.iter().fold(0.0f64, |a, &b| a.max(b.abs()));
    if let Some(db) = noise_db {
        add_noise(&mut y, db, 0xdead_beef_cafe_f00d);
    }
    let st = inverse_seq(inv_src, knobs, &y, lambda);
    let audio_s = N as f64 / SR;
    println!(
        "| {label} | {sig_name} | {} | {lambda} | {y_peak:.3} | {:.1} | {:.2} | {:.1}% | {:.1}% | {:.3} | {:.2}x | {:.1}x |",
        noise_db.map(|d| format!("{d:.0}")).unwrap_or_else(|| "none".into()),
        null_db(x, &st.x_hat),
        st.iters,
        st.fail_pct,
        st.low_jac_pct,
        st.mean_conf,
        audio_s / st.wall_s,
        audio_s / fwd_wall,
    );
    {
        let n = x.len() as f64;
        let xr = (x.iter().map(|v| v*v).sum::<f64>()/n).sqrt();
        let xhr = (st.x_hat.iter().map(|v| v*v).sum::<f64>()/n).sqrt();
        let corr = x.iter().zip(&st.x_hat).map(|(a,b)| a*b).sum::<f64>() / (n*xr*xhr.max(1e-12));
        let mean = st.x_hat.iter().sum::<f64>()/n;
        println!("  x_rms={xr:.4} xhat_rms={xhr:.4} corr={corr:.3} xhat_mean={mean:.4}");
    }
    if sig_name == "pluck" && noise_db == Some(-60.0) {
        let b = band_errors(x, &st.x_hat);
        println!(
            "  band err dB (50-250/250-1k/1k-4k/4k-12k): {:.1} / {:.1} / {:.1} / {:.1}",
            b[0], b[1], b[2], b[3]
        );
    }
}

fn main() {
    let soot = include_str!("soot_inverse_spike.pedal");
    let rat_path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/examples/pedals/distortion/proco_rat.pedal"
    );
    let rat = std::fs::read_to_string(rat_path).expect("rat pedal");
    let signals: Vec<(&str, Vec<f64>)> = vec![
        ("pluck", pluck()),
        ("sweep", sweep()),
        ("burst", noise_burst()),
    ];
    for (name, x) in &signals {
        let peak = x.iter().fold(0.0f64, |a, &b| a.max(b.abs()));
        eprintln!("signal {name}: peak {peak:.3}");
    }

    // Impulse/step probe: effective delay + instantaneous Jacobian scale
    for (label, src, knobs) in [
        ("SOOT", soot, vec![("Distortion",0.5),("Filter",0.5),("Volume",0.5)]),
        ("RAT", rat.as_str(), vec![("Distortion",0.5),("Filter",0.7),("Volume",0.6)]),
    ] {
        let mut proc = compile(src, &knobs);
        for _ in 0..WARMUP { proc.process(0.0); }
        let mut ys = Vec::new();
        for i in 0..128 { ys.push(proc.process(if i==0 {0.2} else {0.0})); }
        let (pk_i, pk) = ys.iter().enumerate().fold((0,0.0f64),|(bi,bv),(i,&v)| if v.abs()>bv {(i,v.abs())} else {(bi,bv)});
        eprintln!("{label} impulse0.2: y[0..8]={:?} peak {pk:.5} at lag {pk_i}", &ys[..8]);
        let mut proc = compile(src, &knobs);
        for _ in 0..WARMUP { proc.process(0.0); }
        let ys: Vec<f64> = (0..128).map(|_| proc.process(0.1)).collect();
        eprintln!("{label} step0.1: y[0..8]={:?} y[127]={:.5}", &ys[..8], ys[127]);
    }

    // Clone independence probe
    for (label, src, knobs) in [
        ("SOOT", soot, vec![("Distortion",0.5),("Filter",0.5),("Volume",0.5)]),
        ("RAT", rat.as_str(), vec![("Distortion",0.5),("Filter",0.7),("Volume",0.6)]),
    ] {
        let mut proc = compile(src, &knobs);
        for _ in 0..WARMUP { proc.process(0.0); }
        let run = |proc: &pedalkernel::compiler::CompiledPedal, amp: f64| -> Vec<f64> {
            let mut c = proc.clone();
            (0..16).map(|i| c.process(if i==0 {amp} else {0.0})).collect()
        };
        for amp in [0.01,0.05,0.1,0.2,0.5,1.0] { let ys=run(&proc,amp); eprintln!("{label} imp amp={amp} peak={:.6}", ys.iter().fold(0.0f64,|a,&v|a.max(v.abs()))); }
        eprintln!("{label} clone imp0.05 a={:?}", &run(&proc,0.05)[..10]);
        eprintln!("{label} clone imp0.05 b={:?}", &run(&proc,0.05)[..10]);
        eprintln!("{label} clone silence ={:?}", &run(&proc,0.0)[..10]);
        eprintln!("{label} orig after clones y0={:.3e}", proc.process(0.0));
        for amp in [0.01,0.05,0.1,0.2] {
            let mut c = proc.clone();
            let ys: Vec<f64> = (0..4800).map(|i| c.process(amp*(2.0*std::f64::consts::PI*220.0*i as f64/SR).sin())).collect();
            let pk = ys[2400..].iter().fold(0.0f64,|a,&v|a.max(v.abs()));
            eprintln!("{label} sine220 amp={amp} y_peak={pk:.6} gain={:.3}", pk/amp);
        }
    }
    println!("| case | signal | noise dBFSrms | lambda | y_peak | null dB | iters/sample | fail% | lowJac% | conf | inv xRT | fwd xRT |");
    println!("|---|---|---|---|---|---|---|---|---|---|---|---|");
    for gain in [0.2, 0.5, 1.0] {
        let knobs = [("Distortion", gain), ("Filter", 0.5), ("Volume", 0.5)];
        for (name, x) in &signals {
            run_case(&format!("SOOT dist={gain}"), soot, soot, &knobs, name, x, None, 0.1);
        }
        run_case(&format!("SOOT dist={gain}"), soot, soot, &knobs, "pluck", &signals[0].1, Some(-60.0), 0.1);
        run_case(&format!("SOOT dist={gain}"), soot, soot, &knobs, "pluck", &signals[0].1, Some(-40.0), 0.1);
    }
    for gain in [0.2, 0.5, 1.0] {
        let knobs = [("Distortion", gain), ("Filter", 0.7), ("Volume", 0.6)];
        for (name, x) in &signals {
            run_case(&format!("RAT dist={gain}"), &rat, &rat, &knobs, name, x, None, 0.3);
        }
        run_case(&format!("RAT dist={gain}"), &rat, &rat, &knobs, "pluck", &signals[0].1, Some(-60.0), 0.3);
        run_case(&format!("RAT dist={gain}"), &rat, &rat, &knobs, "pluck", &signals[0].1, Some(-40.0), 0.3);
    }
    // Model mismatch: forward device != inverse model.
    // (a) Filter cap C8 3.3n -> 4.7n (+42%, tolerance/wrong-part scale)
    // (b) HF comp cap C5 100p -> 47p (HF shape error family, cf. SOOT +5dB/HF)
    // (c) knob misread: forward Distortion 0.55, inverse believes 0.5
    let soot_c8 = soot.replace("C8: cap(3.3n)", "C8: cap(4.7n)");
    let soot_c5 = soot.replace("C5: cap(100p)", "C5: cap(47p)");
    assert!(soot_c8 != soot && soot_c5 != soot);
    let knobs = [("Distortion", 0.5), ("Filter", 0.5), ("Volume", 0.5)];
    for lambda in [0.0, 0.01, 0.05, 0.2] {
        run_case("SOOT mismatch C8+42%", &soot_c8, soot, &knobs, "pluck", &signals[0].1, Some(-60.0), lambda);
        run_case("SOOT mismatch C5 100p->47p", &soot_c5, soot, &knobs, "pluck", &signals[0].1, Some(-60.0), lambda);
    }
    // knob misread needs different fwd/inv knobs: emulate via run_case variant inline
    {
        let (mut y, _) = forward(soot, &[("Distortion", 0.55), ("Filter", 0.5), ("Volume", 0.5)], &signals[0].1);
        add_noise(&mut y, -60.0, 0xdead_beef_cafe_f00d);
        for lambda in [0.01, 0.05] {
            let st = inverse_seq(soot, &knobs, &y, lambda);
            println!(
                "| SOOT knob misread 0.55 vs 0.5 | pluck | -60 | {lambda} | - | {:.1} | {:.2} | {:.1}% | {:.1}% | {:.3} | {:.2}x | - |",
                null_db(&signals[0].1, &st.x_hat),
                st.iters,
                st.fail_pct,
                st.low_jac_pct,
                st.mean_conf,
                (N as f64 / SR) / st.wall_s,
            );
        }
    }

    // RAT model mismatch (SOOT baseline already fails, so mismatch there
    // is uninformative; RAT is the hardware-viability test)
    let rat_c4 = rat.replace("C4: cap(3.3n)", "C4: cap(4.7n)");
    assert!(rat_c4 != rat);
    let rknobs = [("Distortion", 0.5), ("Filter", 0.7), ("Volume", 0.6)];
    for lambda in [0.03, 0.1, 0.3, 1.0] {
        run_case("RAT mismatch C4+42%", &rat_c4, &rat, &rknobs, "pluck", &signals[0].1, Some(-60.0), lambda);
    }
    {
        let (mut y, _) = forward(&rat, &[("Distortion", 0.55), ("Filter", 0.7), ("Volume", 0.6)], &signals[0].1);
        add_noise(&mut y, -60.0, 0xdead_beef_cafe_f00d);
        for lambda in [0.1, 0.3] {
            let st = inverse_seq(&rat, &rknobs, &y, lambda);
            println!("| RAT knob misread 0.55 vs 0.5 | pluck | -60 | {lambda} | - | {:.1} | {:.2} | {:.1}% | {:.1}% | {:.3} | {:.3}x | - |",
                null_db(&signals[0].1, &st.x_hat), st.iters, st.fail_pct, st.low_jac_pct, st.mean_conf, (N as f64 / SR) / st.wall_s);
        }
    }
    // Clone cost micro-bench: state snapshot price per trial
    {
        let mut proc = compile(soot, &knobs);
        for _ in 0..WARMUP {
            proc.process(0.0);
        }
        let t0 = Instant::now();
        let mut acc = 0.0;
        for i in 0..20_000 {
            let mut c = proc.clone();
            acc += c.process(0.001 * (i as f64).sin());
        }
        let dt = t0.elapsed().as_secs_f64();
        eprintln!(
            "clone+1sample: {:.2} us each (acc {acc:.4}); proc size {} B",
            dt / 20_000.0 * 1e6,
            std::mem::size_of_val(&proc)
        );
    }
}
