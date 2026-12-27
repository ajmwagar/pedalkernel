//! Snapshot/restore regression tests for the public trial-step API.
//!
//! The inverse observer that motivated this API lives in pedalkernel-pro
//! (crates/pedalkernel-inverse); the flat dynamic-state snapshot/restore
//! surface itself is public infrastructure in pedalkernel-rt.

use pedalkernel::compiler::{compile_pedal, CompiledPedal};
use pedalkernel::dsl::parse_pedal_file;
use pedalkernel::PedalProcessor;
use pedalkernel_rt::snapshot::SnapshotMode;

const SR: f64 = 48_000.0;
const WARMUP: usize = 12_000;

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
