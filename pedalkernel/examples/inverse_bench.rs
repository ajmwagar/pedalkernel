//! Inverse-observer v2 benchmark + synthetic regression table.
//!
//! Uses the real `pedalkernel_rt::inverse::InverseObserver` module
//! (flat snapshot/restore trial handling, warm Jacobian) instead of the
//! spike's per-trial clone. Reports null depth vs spike numbers,
//! trials/sample, snapshot capture/restore cost, forward cost, and
//! inverse µs/sample + ×realtime at 48 kHz.
//!
//! Run: cargo run --release -p pedalkernel --no-default-features \
//!   --features std,build-cache,gummel-poon --example inverse_bench

use pedalkernel::compiler::{compile_pedal, CompiledPedal};
use pedalkernel::dsl::parse_pedal_file;
use pedalkernel::PedalProcessor;
use pedalkernel_rt::inverse::{InverseConfig, InverseObserver};
use std::time::Instant;

const SR: f64 = 48_000.0;
const WARMUP: usize = 12_000;
const N: usize = 24_000;

fn compile(source: &str, knobs: &[(&str, f64)]) -> CompiledPedal {
    let pedal = parse_pedal_file(source).expect("parse");
    let mut proc = compile_pedal(&pedal, SR).expect("compile");
    for (k, v) in knobs {
        proc.set_control(k, *v);
    }
    proc
}

fn pluck() -> Vec<f64> {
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

fn add_noise(y: &mut [f64], dbfs_rms: f64, seed0: u64) {
    let rms = 10f64.powf(dbfs_rms / 20.0);
    let mut seed = seed0;
    for v in y.iter_mut() {
        let mut g = 0.0;
        for _ in 0..4 {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            g += (seed as f64 / u64::MAX as f64) * 2.0 - 1.0;
        }
        *v += rms * g * 0.866;
    }
}

fn forward(source: &str, knobs: &[(&str, f64)], x: &[f64]) -> Vec<f64> {
    let mut proc = compile(source, knobs);
    for _ in 0..WARMUP {
        proc.process(0.0);
    }
    x.iter().map(|&s| proc.process(s)).collect()
}

fn null_db(x: &[f64], xh: &[f64]) -> f64 {
    let skip = 240;
    let (mut sig, mut err) = (0.0, 0.0);
    for i in skip..xh.len().min(x.len()) {
        sig += x[i] * x[i];
        err += (x[i] - xh[i]).powi(2);
    }
    10.0 * (sig / err.max(1e-18)).log10()
}

fn run_case(
    label: &str,
    fwd_src: &str,
    inv_src: &str,
    fwd_knobs: &[(&str, f64)],
    inv_knobs: &[(&str, f64)],
    x: &[f64],
    noise_db: Option<f64>,
    lambda: f64,
    max_trials: usize,
) {
    run_case_la(
        label, fwd_src, inv_src, fwd_knobs, inv_knobs, x, noise_db, lambda, max_trials, 6,
    )
}

#[allow(clippy::too_many_arguments)]
fn run_case_la(
    label: &str,
    fwd_src: &str,
    inv_src: &str,
    fwd_knobs: &[(&str, f64)],
    inv_knobs: &[(&str, f64)],
    x: &[f64],
    noise_db: Option<f64>,
    lambda: f64,
    max_trials: usize,
    lookahead: usize,
) {
    let mut y = forward(fwd_src, fwd_knobs, x);
    if let Some(db) = noise_db {
        add_noise(&mut y, db, 0xdead_beef_cafe_f00d);
    }
    let cfg = InverseConfig {
        lambda,
        max_trials,
        lookahead,
        ..InverseConfig::default()
    };
    let mut obs = InverseObserver::new(compile(inv_src, inv_knobs), cfg);
    obs.warm_up_silence(WARMUP);
    // Feed y plus lookahead tail so every x(t) gets an estimate.
    let mut y_ext = y.clone();
    y_ext.extend(std::iter::repeat(0.0).take(cfg.lookahead));
    let t0 = Instant::now();
    let mut x_hat = Vec::with_capacity(N);
    let mut conf_sum = 0.0;
    for &yv in &y_ext {
        if let Some(est) = obs.push_output(yv) {
            x_hat.push(est.input);
            conf_sum += est.confidence;
        }
    }
    let wall = t0.elapsed().as_secs_f64();
    let stats = obs.stats();
    let us_per_sample = wall / N as f64 * 1e6;
    println!(
        "| {label} | {} | {lambda} | {max_trials} | {:.1} | {:.2} | {:.1}% | {:.3} | {:.2} | {:.2}x | {:?} |",
        noise_db
            .map(|d| format!("{d:.0}"))
            .unwrap_or_else(|| "none".into()),
        null_db(x, &x_hat),
        stats.mean_trials(),
        100.0 * stats.low_jac_fraction(),
        conf_sum / x_hat.len().max(1) as f64,
        us_per_sample,
        (N as f64 / SR) / wall,
        obs.snapshot_mode(),
    );
}

fn main() {
    let soot = include_str!("soot_inverse_spike.pedal");
    let rat_path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/examples/pedals/distortion/proco_rat.pedal"
    );
    let rat = std::fs::read_to_string(rat_path).expect("rat pedal");
    let x = pluck();
    eprintln!(
        "pluck peak {:.3}",
        x.iter().fold(0.0f64, |a, &b| a.max(b.abs()))
    );

    // Snapshot + forward micro-benchmarks.
    for (label, src, knobs) in [
        (
            "RAT",
            rat.as_str(),
            vec![("Distortion", 0.5), ("Filter", 0.7), ("Volume", 0.6)],
        ),
        (
            "SOOT",
            soot,
            vec![("Distortion", 0.5), ("Filter", 0.5), ("Volume", 0.5)],
        ),
    ] {
        let mut proc = compile(src, &knobs);
        for _ in 0..WARMUP {
            proc.process(0.0);
        }
        for i in 0..4800 {
            proc.process(0.1 * (i as f64 * 0.01).sin());
        }
        let mut snap = proc.state_snapshot();
        let iters = 20_000;
        let t0 = Instant::now();
        for _ in 0..iters {
            proc.capture_state_into(&mut snap);
        }
        let capture_us = t0.elapsed().as_secs_f64() / iters as f64 * 1e6;
        let mut trial = proc.clone();
        let t0 = Instant::now();
        for _ in 0..iters {
            trial.restore_state(&snap).expect("restore");
        }
        let restore_us = t0.elapsed().as_secs_f64() / iters as f64 * 1e6;
        let t0 = Instant::now();
        let mut acc = 0.0;
        for i in 0..48_000 {
            acc += proc.process(0.1 * (i as f64 * 0.01).sin());
        }
        let fwd_us = t0.elapsed().as_secs_f64() / 48_000.0 * 1e6;
        let t0 = Instant::now();
        let mut acc2 = 0.0;
        for _ in 0..iters {
            let c = proc.clone();
            acc2 += c.sample_rate;
        }
        let clone_us = t0.elapsed().as_secs_f64() / iters as f64 * 1e6;
        eprintln!(
            "{label}: mode={:?} scalars={} flat={}B capture={capture_us:.2}us restore={restore_us:.2}us fwd={fwd_us:.2}us/sample clone={clone_us:.2}us (acc {acc:.3}/{acc2:.0})",
            snap.mode(),
            snap.scalar_count(),
            snap.flat_bytes(),
        );
    }

    println!("| case | noise dBFSrms | lambda | max_trials | null dB | trials/sample | lowJac% | conf | inv us/sample | inv xRT | snapshot |");
    println!("|---|---|---|---|---|---|---|---|---|---|---|");
    for gain in [0.2, 0.5, 1.0] {
        let knobs = [("Distortion", gain), ("Filter", 0.7), ("Volume", 0.6)];
        run_case(
            &format!("RAT dist={gain}"),
            &rat,
            &rat,
            &knobs,
            &knobs,
            &x,
            None,
            0.3,
            2,
        );
        run_case(
            &format!("RAT dist={gain}"),
            &rat,
            &rat,
            &knobs,
            &knobs,
            &x,
            Some(-60.0),
            0.3,
            2,
        );
    }
    for gain in [0.2, 0.5, 1.0] {
        let knobs = [("Distortion", gain), ("Filter", 0.7), ("Volume", 0.6)];
        run_case_la(
            &format!("RAT dist={gain} la6/trials2"),
            &rat,
            &rat,
            &knobs,
            &knobs,
            &x,
            None,
            0.3,
            2,
            6,
        );
        run_case_la(
            &format!("RAT dist={gain} la6/trials2"),
            &rat,
            &rat,
            &knobs,
            &knobs,
            &x,
            Some(-60.0),
            0.3,
            2,
            6,
        );
    }
    // Trials ablation at dist 0.5.
    let knobs = [("Distortion", 0.5), ("Filter", 0.7), ("Volume", 0.6)];
    for max_trials in [2usize, 4, 8] {
        run_case(
            "RAT dist=0.5 ablation",
            &rat,
            &rat,
            &knobs,
            &knobs,
            &x,
            Some(-60.0),
            0.3,
            max_trials,
        );
    }
    for la in [5usize, 6, 7] {
        run_case_la(
            &format!("RAT dist=0.5 lookahead={la}"),
            &rat,
            &rat,
            &knobs,
            &knobs,
            &x,
            Some(-60.0),
            0.3,
            2,
            la,
        );
    }
    // Mismatch: C4 +42%, knob misread.
    let rat_c4 = rat.replace("C4: cap(3.3n)", "C4: cap(4.7n)");
    assert!(rat_c4 != rat);
    run_case(
        "RAT mismatch C4+42%",
        &rat_c4,
        &rat,
        &knobs,
        &knobs,
        &x,
        Some(-60.0),
        0.3,
        2,
    );
    run_case(
        "RAT knob misread 0.55 vs 0.5",
        &rat,
        &rat,
        &[("Distortion", 0.55), ("Filter", 0.7), ("Volume", 0.6)],
        &knobs,
        &x,
        Some(-60.0),
        0.3,
        2,
    );
    // SOOT honest-failure: confidence must flag unidentifiability.
    for gain in [0.2, 0.5, 1.0] {
        let sknobs = [("Distortion", gain), ("Filter", 0.5), ("Volume", 0.5)];
        run_case(
            &format!("SOOT dist={gain}"),
            soot,
            soot,
            &sknobs,
            &sknobs,
            &x,
            Some(-60.0),
            0.1,
            2,
        );
    }
}
