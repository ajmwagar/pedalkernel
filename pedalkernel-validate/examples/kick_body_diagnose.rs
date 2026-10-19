//! Inspect the 808 kick resonator-body mismatch without conflating amplitude,
//! frequency and decay. Run from the pedalkernel-validate directory with:
//! cargo run -p pedalkernel-validate --example kick_body_diagnose
//! An optional argument selects an alternate PK .npy trace or a .pedal source
//! to render live with the golden's exact one-sample trigger and 384 kHz rate.

use pedalkernel::compiler::compile_pedal;
use pedalkernel::dsl::parse_pedal_file;
use pedalkernel::PedalProcessor;
use pedalkernel_validate::{metrics, npy};

const SAMPLE_RATE: f64 = 384_000.0;
const WINDOW_SAMPLES: usize = 38_400; // 100 ms

fn rms(samples: &[f64]) -> f64 {
    (samples.iter().map(|x| x * x).sum::<f64>() / samples.len() as f64).sqrt()
}

fn crossings(samples: &[f64], threshold: f64) -> Vec<f64> {
    let mut result = Vec::new();
    for (index, pair) in samples.windows(2).enumerate() {
        if pair[0] <= 0.0 && pair[1] > 0.0 && pair[1] - pair[0] > threshold {
            result.push(index as f64 + (-pair[0]) / (pair[1] - pair[0]));
        }
    }
    result
}

fn frequency(samples: &[f64]) -> Option<f64> {
    let positive_peak = samples.iter().map(|x| x.abs()).fold(0.0, f64::max);
    let crossing = crossings(samples, positive_peak * 1e-7);
    if crossing.len() < 2 {
        return None;
    }
    let span = crossing.last()? - crossing.first()?;
    Some((crossing.len() - 1) as f64 * SAMPLE_RATE / span)
}

fn decay_tau_ms(window_rms: &[f64]) -> Option<f64> {
    if window_rms.len() < 2 || window_rms.iter().any(|value| *value <= 0.0) {
        return None;
    }
    let mean_x = (window_rms.len() - 1) as f64 * 0.5;
    let mean_y = window_rms.iter().map(|value| value.ln()).sum::<f64>() / window_rms.len() as f64;
    let (numerator, denominator) =
        window_rms
            .iter()
            .enumerate()
            .fold((0.0, 0.0), |(num, den), (index, value)| {
                let dx = index as f64 - mean_x;
                (num + dx * (value.ln() - mean_y), den + dx * dx)
            });
    let slope_per_100ms = numerator / denominator;
    (slope_per_100ms < 0.0).then_some(-100.0 / slope_per_100ms)
}

fn render_source(path: &std::path::Path) -> Result<Vec<f64>, Box<dyn std::error::Error>> {
    let source = std::fs::read_to_string(path)?;
    let pedal = parse_pedal_file(&source)?;
    let resistance = |id: &str| {
        pedal
            .components
            .iter()
            .find(|component| component.id == id)
            .and_then(|component| component.kind.resistance())
    };
    let capacitance = |id: &str| {
        pedal
            .components
            .iter()
            .find(|component| component.id == id)
            .and_then(|component| component.kind.capacitance())
    };
    if let (Some(r1), Some(r2), Some(c1), Some(c2), Some(rf)) = (
        resistance("R1"),
        resistance("R2"),
        capacitance("C1"),
        capacitance("C2"),
        resistance("R_fb"),
    ) {
        let r_crit = r1 + r2 + r1 * c1 / c2;
        if rf <= r_crit * 1.01 {
            eprintln!("DIAGNOSTIC: R_fb={rf:.0}Ω <= 1.01×R_crit={:.0}Ω; the special bridged-T IIR substitutes Q=100 and omits the Decay shunt from its poles", r_crit * 1.01);
        }
    }
    let mut processor = compile_pedal(&pedal, SAMPLE_RATE)?;
    let mut output = Vec::with_capacity(5 * WINDOW_SAMPLES);
    for index in 0..5 * WINDOW_SAMPLES {
        output.push(processor.process(if index == 0 { 1.0 } else { 0.0 }));
    }
    Ok(output)
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let base = std::path::Path::new("golden/drums/808_kick_decay");
    let pk_path = std::env::args()
        .nth(1)
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|| base.join("wdf/trigger_500ms.npy"));
    let pk = if pk_path.extension().is_some_and(|ext| ext == "pedal") {
        let live = render_source(&pk_path)?;
        let cached = npy::read_f64(base.join("wdf/trigger_500ms.npy"))?;
        if live.len() != cached.len() {
            return Err("live and committed PK trace lengths differ".into());
        }
        let max_abs = live
            .iter()
            .zip(&cached)
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, f64::max);
        println!("live_vs_committed_pk_max_abs={max_abs:.9e}");
        live
    } else {
        npy::read_f64(&pk_path)?
    };
    let spice = npy::read_f64(base.join("trigger_500ms.npy"))?;
    assert_eq!(pk.len(), 5 * WINDOW_SAMPLES);
    assert_eq!(pk.len(), spice.len());
    println!("window_ms\tpk_rms\tspice_rms\trms_ratio\tpk_hz\tspice_hz\tnrmse_db");
    let mut pk_windows = Vec::new();
    let mut spice_windows = Vec::new();
    for start in (0..pk.len()).step_by(WINDOW_SAMPLES) {
        let end = start + WINDOW_SAMPLES;
        let a = &pk[start..end];
        let b = &spice[start..end];
        let a_rms = rms(a);
        let b_rms = rms(b);
        pk_windows.push(a_rms);
        spice_windows.push(b_rms);
        println!(
            "{}-{}\t{a_rms:.7}\t{b_rms:.7}\t{:.4}\t{:.3}\t{:.3}\t{:.4}",
            start / 384,
            end / 384,
            a_rms / b_rms,
            frequency(a).unwrap_or(f64::NAN),
            frequency(b).unwrap_or(f64::NAN),
            metrics::normalized_rms_error_db(a, b)
        );
    }
    let pk_tau = decay_tau_ms(&pk_windows).unwrap_or(f64::NAN);
    let spice_tau = decay_tau_ms(&spice_windows).unwrap_or(f64::NAN);
    let pk_hz = frequency(&pk).unwrap_or(f64::NAN);
    let spice_hz = frequency(&spice).unwrap_or(f64::NAN);
    println!(
        "nrmse_0_500ms_db={:.4}\tnrmse_100_500ms_db={:.4}",
        metrics::normalized_rms_error_db(&pk, &spice),
        metrics::normalized_rms_error_db(&pk[WINDOW_SAMPLES..], &spice[WINDOW_SAMPLES..])
    );
    println!(
        "summary\tpk_tau_ms={pk_tau:.2}\tspice_tau_ms={spice_tau:.2}\tpk_q={:.1}\tspice_q={:.1}",
        std::f64::consts::PI * pk_hz * pk_tau / 1000.0,
        std::f64::consts::PI * spice_hz * spice_tau / 1000.0
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recovers_sine_frequency_and_exponential_decay() {
        let signal: Vec<f64> = (0..192_000)
            .map(|sample| {
                let t = sample as f64 / SAMPLE_RATE;
                (-t / 0.2).exp() * (2.0 * std::f64::consts::PI * 56.0 * t).sin()
            })
            .collect();
        assert!((frequency(&signal).unwrap() - 56.0).abs() < 0.1);
        let windows: Vec<f64> = signal.chunks_exact(WINDOW_SAMPLES).map(rms).collect();
        assert!((decay_tau_ms(&windows).unwrap() - 200.0).abs() < 10.0);
        let quieter: Vec<f64> = signal.iter().map(|value| value * 0.1).collect();
        let quieter_windows: Vec<f64> = quieter.chunks_exact(WINDOW_SAMPLES).map(rms).collect();
        assert!((decay_tau_ms(&quieter_windows).unwrap() - 200.0).abs() < 10.0);
    }
}
