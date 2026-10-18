//! Silicon 2-BJT shunt-feedback amp — compile / stability / co-solve probe.
//!
//! `circuits/active/si_fb_amp.pedal` is a CLEAN, STABLE replacement for the
//! bistable `xref_feedback_amp` reference: two DC-coupled 2N3904 common-emitter
//! stages with GLOBAL DEGENERATIVE feedback (Q2 emitter -> Rf -> Q1 base). It is
//! ngspice-verified to bias to a single mid-rail root (nout ~4.35 V, both BJTs
//! active, holds flat). Its AC fidelity is tracked by `ac_accuracy`.
//!
//! The flow graph places both BJTs in one SCC. Feedback classification must
//! search Q2's emitter as an output-side node: the return resistor is
//! Q2.emitter -> Rf -> Q1.base, while Q2.collector is its primary output.
//!
//! Run: `cargo test -p pedalkernel-validate --test si_fb_amp_cosolve -- --nocapture`

use pedalkernel::compiler::{compile_pedal_with_options, CompileOptions};
use pedalkernel::dsl::parse_pedal_file;
use pedalkernel::oversampling::OversamplingFactor;
use pedalkernel::PedalProcessor;
use pedalkernel_rt::processor::Stage;
use std::f64::consts::PI;
use std::path::PathBuf;

/// Match the validation runner: golden is pre-oversampled, so compile at the
/// effective (oversampled) rate with X1 internal oversampling.
const EFFECTIVE_SR: f64 = 96_000.0 * 4.0;

fn pedal_path() -> PathBuf {
    let manifest = env!("CARGO_MANIFEST_DIR");
    PathBuf::from(format!("{manifest}/circuits/active/si_fb_amp.pedal"))
}

fn stage_label(s: &Stage) -> &'static str {
    match s {
        Stage::MultiNl(_) => "MultiNl",
        Stage::Blockwise(_) => "Blockwise",
        Stage::Wdf(_) => "Wdf",
        Stage::Iir(_) => "Iir",
        Stage::StateSpace(_) => "StateSpace",
        _ => "other",
    }
}

fn runner_opts() -> CompileOptions {
    CompileOptions {
        oversampling: OversamplingFactor::X1,
        ..CompileOptions::default()
    }
}

/// Goertzel single-bin magnitude.
fn goertzel(signal: &[f64], sr: f64, freq: f64) -> f64 {
    let n = signal.len();
    let k = (n as f64 * freq / sr).round();
    let w = 2.0 * PI * k / n as f64;
    let coeff = 2.0 * w.cos();
    let (mut s1, mut s2) = (0.0f64, 0.0f64);
    for &x in signal {
        let s0 = x + coeff * s1 - s2;
        s2 = s1;
        s1 = s0;
    }
    let real = s1 - s2 * w.cos();
    let imag = s2 * w.sin();
    2.0 * (real * real + imag * imag).sqrt() / n as f64
}

/// PRIMARY: the reference must COMPILE, hold a STABLE bias, and pass a clean
/// small signal (finite, bounded, non-silent gain). This is the property that
/// makes it a trustworthy validation vehicle.
#[test]
fn si_fb_amp_compiles_stable_and_passes_signal() {
    let src = std::fs::read_to_string(pedal_path()).expect("read si_fb_amp.pedal");
    let def = parse_pedal_file(&src).expect("parse si_fb_amp.pedal");
    let mut proc =
        compile_pedal_with_options(&def, EFFECTIVE_SR, runner_opts()).expect("compile si_fb_amp");

    eprintln!(
        "\n  si_fb_amp: {} stage(s) — [{}]",
        proc.stages.len(),
        proc.stages
            .iter()
            .map(stage_label)
            .collect::<Vec<_>>()
            .join(", ")
    );

    let freq = 1_000.0;
    let amp = 0.01;

    // Warm up the coupling caps to steady-state bias.
    let warmup = (0.2 * EFFECTIVE_SR) as usize;
    for i in 0..warmup {
        let x = amp * (2.0 * PI * freq * i as f64 / EFFECTIVE_SR).sin();
        let y = proc.process(x);
        assert!(y.is_finite(), "WDF output went non-finite during warmup");
    }

    // Record a window of whole cycles.
    let n = (EFFECTIVE_SR / freq * 20.0) as usize;
    let mut input = Vec::with_capacity(n);
    let mut output = Vec::with_capacity(n);
    let mut peak = 0.0f64;
    for i in 0..n {
        let x = amp * (2.0 * PI * freq * (warmup + i) as f64 / EFFECTIVE_SR).sin();
        let y = proc.process(x);
        assert!(y.is_finite(), "WDF output non-finite in record window");
        peak = peak.max(y.abs());
        input.push(x);
        output.push(y);
    }

    let gain_db = 20.0 * (goertzel(&output, EFFECTIVE_SR, freq) / goertzel(&input, EFFECTIVE_SR, freq)).log10();
    eprintln!("  WDF small-signal gain @1kHz = {gain_db:.2} dB,  output peak = {peak:.4} V");

    assert!(peak < 9.0, "output exceeds rail — bias unstable (peak {peak})");
    assert!(
        gain_db.is_finite() && gain_db > -60.0,
        "stage is silent — DC bias collapsed (gain {gain_db} dB)"
    );
}

/// The two DC-coupled BJTs and emitter-return feedback must share a solve in
/// both the default and forced-monolithic compilation paths.
#[test]
fn si_fb_amp_co_solves_both_bjts() {
    let src = std::fs::read_to_string(pedal_path()).expect("read si_fb_amp.pedal");
    let def = parse_pedal_file(&src).expect("parse si_fb_amp.pedal");

    for mono in [false, true] {
        let opts = if mono {
            runner_opts().force_monolithic()
        } else {
            runner_opts()
        };
        let compiled = compile_pedal_with_options(&def, EFFECTIVE_SR, opts).expect("compile");
        let mut co_solve = false;
        for s in &compiled.stages {
            match s {
                Stage::Blockwise(b) if b.block_count() >= 2 => co_solve = true,
                Stage::MultiNl(m) if m.n_nl >= 4 => co_solve = true,
                _ => {}
            }
        }
        eprintln!(
            "  [{}] stages [{}] -> co_solve_group={co_solve}",
            if mono { "monolithic" } else { "default" },
            compiled
                .stages
                .iter()
                .map(stage_label)
                .collect::<Vec<_>>()
                .join(", ")
        );
        assert!(
            co_solve,
            "expected a 2-BJT co-solve group (Blockwise blocks>=2 or MultiNl n_nl>=4)"
        );
    }
}

/// Manual diagnostic: capture the first driven, non-converged grouped solve and
/// replay its *frozen* equations. This separates a Newton-path failure from a
/// bad passive/source state feeding an otherwise solvable nonlinear network.
#[cfg(feature = "diag")]
#[test]
#[ignore = "driven-solve investigation; inspect printed replay and continuation results"]
fn si_fb_amp_replay_first_driven_failure() {
    use pedalkernel_rt::elements::nonlinear::solver::{
        arm_grouped_failure_capture, multi_port_nr_solve_grouped_into,
        take_grouped_failure_capture, NlDeviceGroupIv, NrWorkspace,
    };

    let src = std::fs::read_to_string(pedal_path()).expect("read si_fb_amp.pedal");
    let def = parse_pedal_file(&src).expect("parse si_fb_amp.pedal");
    let sr = 48_000.0;
    let amp = 0.01;
    let mut proc = compile_pedal_with_options(&def, sr, runner_opts()).expect("compile");
    for i in 0..sr as usize {
        let x = amp * (2.0 * PI * 1_000.0 * i as f64 / sr).sin();
        proc.process(x);
    }

    arm_grouped_failure_capture(1.0);
    let mut peak = 0.0f64;
    for i in sr as usize..(1.2 * sr) as usize {
        let x = amp * (2.0 * PI * 1_000.0 * i as f64 / sr).sin();
        peak = peak.max(proc.process(x).abs());
    }
    let Some(capture) = take_grouped_failure_capture() else {
        eprintln!("no grouped failure above 1 V; output_peak={peak:.3}");
        assert!(peak < 9.0, "driven output exceeded physical reference range");
        return;
    };
    eprintln!("captured n={} iter={}/{} residual={:.6} tolerance={:.2e} output_peak={peak:.3}",
        capture.n_ports, capture.iterations, capture.iteration_limit,
        capture.final_residual, capture.tolerance);
    eprintln!("  known_a={:?} Rp={:?} v_before={:?} v_after={:?}",
        capture.known_incident, capture.port_resistances,
        capture.initial_voltages, capture.final_voltages);

    let stage = proc.stages.iter().find_map(|s| match s {
        Stage::MultiNl(m) if m.n_nl == capture.n_ports => Some(m),
        _ => None,
    }).expect("captured stage");
    let dg = stage.device_groups.as_ref().expect("grouped BJT stage");
    let groups: Vec<&dyn NlDeviceGroupIv> = dg.groups.iter().map(|g| g.as_group_iv()).collect();
    assert_eq!(dg.offsets, capture.group_offsets);
    let max_group_ports = groups.iter().map(|g| g.n_ports()).max().unwrap();

    let solve = |seed: &[f64], cached: bool, limit: usize| {
        let mut v = seed.to_vec();
        let mut ws = if cached {
            capture.workspace_before.clone()
        } else {
            NrWorkspace::new_grouped(capture.n_ports, max_group_ports)
        };
        multi_port_nr_solve_grouped_into(
            capture.n_ports, &capture.scattering, &capture.known_incident,
            &capture.port_resistances, &groups, &capture.group_offsets,
            &mut v, limit, capture.tolerance, &mut ws,
        );
        let mut residual = 0.0f64;
        for i in 0..capture.n_ports {
            let mut fi = capture.known_incident[i] - v[i]
                - capture.port_resistances[i] * ws.currents[i];
            for j in 0..capture.n_ports {
                fi += capture.scattering[i * capture.n_ports + j]
                    * (v[j] - capture.port_resistances[j] * ws.currents[j]);
            }
            residual = residual.max(fi.abs());
        }
        (v, ws, residual)
    };

    let (replayed_v, replayed_ws, replayed_residual) =
        solve(&capture.initial_voltages, true, capture.iteration_limit);
    eprintln!("  exact replay: residual={replayed_residual:.6} v={replayed_v:?}");
    assert!(replayed_v.iter().zip(&capture.final_voltages)
        .all(|(a, b)| (a - b).abs() < 1e-9), "frozen solve must replay exactly");
    assert!(replayed_ws.b_nl.iter().zip(&capture.final_reflected)
        .all(|(a, b)| (a - b).abs() < 1e-8), "reflected waves must replay exactly");

    let (fresh_v, fresh_ws, fresh_residual) =
        solve(&capture.initial_voltages, false, capture.iteration_limit);
    eprintln!("  same seed, fresh Jacobian: residual={fresh_residual:.6} iter={} v={fresh_v:?}", fresh_ws.iters_used);
    assert!(fresh_residual < capture.final_residual * 0.01,
        "fresh solve should separate the cached path from the circuit root");

    let spice_dc = [0.6605964, 3.5189854, 0.6267202, 1.494654];
    for (name, seed) in [("fresh previous", capture.initial_voltages.as_slice()),
        ("ngspice DC", spice_dc.as_slice())] {
        for limit in [24, 96, 256] {
            let (v, ws, residual) = solve(seed, false, limit);
            eprintln!("  {name} / {limit}: residual={residual:.6} iter={} v={v:?}", ws.iters_used);
        }
    }
}
