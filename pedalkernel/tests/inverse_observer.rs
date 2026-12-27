//! Inverse-observer v2 regression tests.
//!
//! Thresholds are the 2026-12-26 spike's synthetic numbers (RAT null
//! 25.8/23.7/17.5 dB at dist 0.2/0.5/1.0, 22.3 dB at -60 dBFS noise,
//! mismatch 22.8, knob misread 18.1) — the v2 module (flat snapshot,
//! warm Jacobian, lookahead 6, 2 trials) measured well above them
//! (33.5/31.3/21.0 clean, 25.7 at -60 dBFS dist 0.5), so these assert
//! spike-level performance with margin for platform variation, not the
//! exact v2 values. SOOT asserts honest low-confidence flagging.

use pedalkernel::compiler::{compile_pedal, CompiledPedal};
use pedalkernel::dsl::parse_pedal_file;
use pedalkernel::PedalProcessor;
use pedalkernel_rt::inverse::{InverseConfig, InverseObserver};
use pedalkernel_rt::snapshot::SnapshotMode;

const SR: f64 = 48_000.0;
const WARMUP: usize = 12_000;
const N: usize = 24_000;

fn rat_source() -> String {
    std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/examples/pedals/distortion/proco_rat.pedal"
    ))
    .expect("rat pedal")
}

fn soot_source() -> &'static str {
    include_str!("../examples/soot_inverse_spike.pedal")
}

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

fn add_noise(y: &mut [f64], dbfs_rms: f64) {
    let rms = 10f64.powf(dbfs_rms / 20.0);
    let mut seed = 0xdead_beef_cafe_f00du64;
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

struct Outcome {
    null_db: f64,
    mean_confidence: f64,
    low_jac_fraction: f64,
    mean_trials: f64,
    mode: SnapshotMode,
}

fn recover(
    fwd_src: &str,
    inv_src: &str,
    fwd_knobs: &[(&str, f64)],
    inv_knobs: &[(&str, f64)],
    noise_db: Option<f64>,
    lambda: f64,
) -> Outcome {
    let x = pluck();
    let mut y = forward(fwd_src, fwd_knobs, &x);
    if let Some(db) = noise_db {
        add_noise(&mut y, db);
    }
    let cfg = InverseConfig {
        lambda,
        ..InverseConfig::default()
    };
    let mut obs = InverseObserver::new(compile(inv_src, inv_knobs), cfg);
    obs.warm_up_silence(WARMUP);
    let mode = obs.snapshot_mode();
    let mut y_ext = y;
    y_ext.extend(std::iter::repeat(0.0).take(cfg.lookahead));
    let mut x_hat = Vec::with_capacity(N);
    for &yv in &y_ext {
        if let Some(est) = obs.push_output(yv) {
            x_hat.push(est.input);
        }
    }
    assert_eq!(x_hat.len(), N);
    let skip = 240;
    let (mut sig, mut err) = (0.0, 0.0);
    for i in skip..N {
        sig += x[i] * x[i];
        err += (x[i] - x_hat[i]).powi(2);
    }
    let stats = obs.stats();
    Outcome {
        null_db: 10.0 * (sig / err.max(1e-18)).log10(),
        mean_confidence: stats.mean_confidence(),
        low_jac_fraction: stats.low_jac_fraction(),
        mean_trials: stats.mean_trials(),
        mode,
    }
}

#[test]
fn snapshot_restore_bit_identical_rat_and_soot() {
    for (label, src, knobs) in [
        (
            "RAT",
            rat_source(),
            vec![("Distortion", 0.5), ("Filter", 0.7), ("Volume", 0.6)],
        ),
        (
            "SOOT",
            soot_source().to_string(),
            vec![("Distortion", 0.5), ("Filter", 0.5), ("Volume", 0.5)],
        ),
    ] {
        let mut proc = compile(&src, &knobs);
        for _ in 0..WARMUP {
            proc.process(0.0);
        }
        // Drive into a nontrivial state, snapshot, record continuation.
        let drive: Vec<f64> = (0..4800)
            .map(|i| 0.15 * (2.0 * std::f64::consts::PI * 220.0 * i as f64 / SR).sin())
            .collect();
        for &s in &drive {
            proc.process(s);
        }
        let snap = proc.state_snapshot();
        assert_eq!(snap.mode(), SnapshotMode::Flat, "{label} must flat-capture");
        assert!(snap.scalar_count() > 0);
        let continuation: Vec<f64> = drive.iter().map(|&s| proc.process(s)).collect();

        // Perturb with different material, restore, replay: bit-identical.
        for i in 0..4800 {
            proc.process(0.3 * (i as f64 * 0.05).sin());
        }
        proc.restore_state(&snap).expect("restore");
        let replay: Vec<f64> = drive.iter().map(|&s| proc.process(s)).collect();
        assert_eq!(continuation, replay, "{label} restore not bit-identical");

        // Reused-buffer capture path gives the same result.
        let mut snap2 = proc.state_snapshot();
        proc.capture_state_into(&mut snap2);
        let cont2: Vec<f64> = drive.iter().map(|&s| proc.process(s)).collect();
        proc.restore_state(&snap2).expect("restore2");
        let replay2: Vec<f64> = drive.iter().map(|&s| proc.process(s)).collect();
        assert_eq!(cont2, replay2, "{label} reused capture not bit-identical");
    }
}

#[test]
fn rat_inverse_null_at_least_spike() {
    let rat = rat_source();
    for (gain, spike_null) in [(0.2, 25.8), (0.5, 23.7), (1.0, 17.5)] {
        let knobs = [("Distortion", gain), ("Filter", 0.7), ("Volume", 0.6)];
        let out = recover(&rat, &rat, &knobs, &knobs, None, 0.3);
        assert_eq!(out.mode, SnapshotMode::Flat);
        assert!(
            out.null_db >= spike_null,
            "RAT dist={gain} null {:.1} dB < spike {spike_null} dB",
            out.null_db
        );
        assert!(
            out.mean_trials <= 2.01,
            "trials/sample {:.2} exceeds realtime budget",
            out.mean_trials
        );
    }
}

#[test]
fn rat_inverse_noise_and_mismatch() {
    let rat = rat_source();
    let knobs = [("Distortion", 0.5), ("Filter", 0.7), ("Volume", 0.6)];
    let noisy = recover(&rat, &rat, &knobs, &knobs, Some(-60.0), 0.3);
    assert!(
        noisy.null_db >= 22.3,
        "RAT -60dBFS null {:.1} < spike 22.3",
        noisy.null_db
    );

    let rat_c4 = rat.replace("C4: cap(3.3n)", "C4: cap(4.7n)");
    assert!(rat_c4 != rat);
    let mismatch = recover(&rat_c4, &rat, &knobs, &knobs, Some(-60.0), 0.3);
    assert!(
        mismatch.null_db >= 20.0,
        "RAT C4+42% mismatch null {:.1} < 20",
        mismatch.null_db
    );

    let knob = recover(
        &rat,
        &rat,
        &[("Distortion", 0.55), ("Filter", 0.7), ("Volume", 0.6)],
        &knobs,
        Some(-60.0),
        0.3,
    );
    assert!(
        knob.null_db >= 16.0,
        "RAT knob-misread null {:.1} < 16",
        knob.null_db
    );
}

#[test]
fn soot_inverse_flags_unidentifiable() {
    let knobs = [("Distortion", 0.5), ("Filter", 0.5), ("Volume", 0.5)];
    let out = recover(
        soot_source(),
        soot_source(),
        &knobs,
        &knobs,
        Some(-60.0),
        0.1,
    );
    // Honest failure mode: recovery is bad AND the observer says so.
    assert!(
        out.mean_confidence < 0.35,
        "SOOT mean confidence {:.3} should flag unidentifiability",
        out.mean_confidence
    );
    assert!(
        out.low_jac_fraction > 0.6,
        "SOOT low-Jacobian fraction {:.2} should dominate",
        out.low_jac_fraction
    );
}

#[test]
fn observer_latency_queue() {
    let rat = rat_source();
    let knobs = [("Distortion", 0.5), ("Filter", 0.7), ("Volume", 0.6)];
    let cfg = InverseConfig::default();
    let mut obs = InverseObserver::new(compile(&rat, &knobs), cfg);
    obs.warm_up_silence(WARMUP);
    assert_eq!(obs.latency_samples(), cfg.lookahead);
    for i in 0..cfg.lookahead {
        assert!(
            obs.push_output(0.0).is_none(),
            "estimate before lookahead fill at {i}"
        );
    }
    assert!(obs.push_output(0.0).is_some());
}
