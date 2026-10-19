//! Compare the public Kick 808 feedback-buffer sweep with a topology-matched
//! linear ngspice deck. Run from the workspace root:
//! `cargo run -p pedalkernel-validate --example kick_feedback_compare -- data/catalog_validation.json`
//!
//! The .pedal includes a pulse shaper and output tone network absent from the
//! SPICE deck, so this compares resonance and normalized decay, not raw voltage.

use pedalkernel::compiler::compile_pedal;
use pedalkernel::dsl::parse_pedal_file;
use pedalkernel::PedalProcessor;
use std::error::Error;
use std::path::Path;
use std::process::Command;

const RATE: f64 = 48_000.0;
const DECK: &str = include_str!("../spice-circuits/drums/808_kick_feedback_buffer.spice");
const SOURCE_REL: &str = "pedalkernel/examples/eurorack/drums/kick_808.pedal";
const DECK_REL: &str = "pedalkernel-validate/spice-circuits/drums/808_kick_feedback_buffer.spice";

fn read_trace(path: &Path) -> Result<Vec<(f64, f64)>, Box<dyn Error>> {
    let data = std::fs::read_to_string(path)?;
    let mut trace = Vec::new();
    for line in data.lines().skip(1) {
        let mut fields = line.split_whitespace();
        let time: f64 = fields.next().ok_or("missing SPICE time")?.parse()?;
        let sample: f64 = fields.next().ok_or("missing SPICE voltage")?.parse()?;
        if !time.is_finite() || !sample.is_finite() {
            return Err("non-finite SPICE trace".into());
        }
        trace.push((time, sample));
    }
    if trace.len() < 1_000 {
        return Err("SPICE trace too short".into());
    }
    Ok(trace)
}

fn rms_window(trace: &[(f64, f64)], start: f64, end: f64) -> f64 {
    let mut sum = 0.0;
    let mut count = 0;
    for &(time, value) in trace {
        if time >= start && time < end {
            sum += value * value;
            count += 1;
        }
    }
    (sum / count as f64).sqrt()
}

fn normalized_tail(trace: &[(f64, f64)]) -> f64 {
    rms_window(trace, 0.11, 0.17) / rms_window(trace, 0.03, 0.07)
}

fn normalized_long_tail(trace: &[(f64, f64)]) -> f64 {
    rms_window(trace, 0.30, 0.45) / rms_window(trace, 0.03, 0.07)
}

fn frequency(trace: &[(f64, f64)]) -> f64 {
    // Exact-time least-squares sinusoid scan; tolerates ngspice's adaptive
    // initial time steps and a decaying envelope better than crossing counts.
    let mut best = (0.0, 0.0);
    for step in 60..=160 {
        let hz = step as f64 * 0.5;
        let (mut sin, mut cos) = (0.0, 0.0);
        for &(time, value) in trace {
            if !(0.025..0.35).contains(&time) {
                continue;
            }
            let phase = std::f64::consts::TAU * hz * time;
            sin += value * phase.sin();
            cos += value * phase.cos();
        }
        let magnitude = sin * sin + cos * cos;
        if magnitude > best.1 {
            best = (hz, magnitude);
        }
    }
    best.0
}

fn render_pk(source: &str, position: f64, tune: f64) -> Result<Vec<(f64, f64)>, Box<dyn Error>> {
    let pedal = parse_pedal_file(source)?;
    let mut processor = compile_pedal(&pedal, RATE)?;
    processor.set_control("Tone", 0.5);
    // The Eurorack Tune adaptation equals the source R165=47k at noon.
    processor.set_control("Tune", tune);
    processor.set_control("Decay", position);
    let mut trace = Vec::with_capacity((RATE * 0.5) as usize);
    for index in 0..(RATE * 0.5) as usize {
        let time = index as f64 / RATE;
        let trigger = if (0.010..0.011).contains(&time) {
            1.0
        } else {
            0.0
        };
        trace.push((time, processor.process(trigger)));
    }
    Ok(trace)
}

fn main() -> Result<(), Box<dyn Error>> {
    let output_path = std::env::args().nth(1);
    let source = std::fs::read_to_string(
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("..")
            .join(SOURCE_REL),
    )?;
    let temp = tempfile::tempdir()?;
    let mut rows = Vec::new();
    let mut tune_rows = Vec::new();
    println!(
        "VR6\tTune\tPK_hz\tSPICE_hz\tPK_tail_ratio\tSPICE_tail_ratio\tPK_long_tail\tSPICE_long_tail"
    );
    for (position, tune) in [(0.0, 0.5), (0.5, 0.5), (1.0, 0.5), (0.5, 0.15), (0.5, 0.85)] {
        let deck_path = temp
            .path()
            .join(format!("kick-{position:.2}-{tune:.2}.spice"));
        let data_path = temp
            .path()
            .join(format!("kick-{position:.2}-{tune:.2}.dat"));
        let deck = DECK
            .replace("{{POS}}", &format!("{position:.1}"))
            .replace("{{TUNE}}", &format!("{tune:.2}"))
            .replace("{{OUTPUT}}", &data_path.display().to_string());
        std::fs::write(&deck_path, deck)?;
        let output = Command::new("ngspice").arg("-b").arg(&deck_path).output()?;
        if !output.status.success() {
            return Err(format!(
                "ngspice failed: {}",
                String::from_utf8_lossy(&output.stderr)
            )
            .into());
        }
        let spice = read_trace(&data_path)?;
        let pk = render_pk(&source, position, tune)?;
        let pk_hz = frequency(&pk);
        let spice_hz = frequency(&spice);
        let pk_tail = normalized_tail(&pk);
        let spice_tail = normalized_tail(&spice);
        let pk_long_tail = normalized_long_tail(&pk);
        let spice_long_tail = normalized_long_tail(&spice);
        println!("{position:.1}\t{tune:.2}\t{pk_hz:.1}\t{spice_hz:.1}\t{pk_tail:.5}\t{spice_tail:.5}\t{pk_long_tail:.5}\t{spice_long_tail:.5}");
        if (pk_hz - spice_hz).abs() > 5.0 || !(0.5..=2.0).contains(&(pk_tail / spice_tail)) {
            return Err(format!(
                "feedback-buffer parity outside scope at VR6={position:.1}, Tune={tune:.2}"
            )
            .into());
        }
        // At minimum decay both signals are nearly silent by 300 ms, so a
        // relative long-tail check is only meaningful for ringing settings.
        if position >= 0.5 && !(0.5..=2.0).contains(&(pk_long_tail / spice_long_tail)) {
            return Err(format!(
                "500 ms decay parity outside scope at VR6={position:.1}, Tune={tune:.2}"
            )
            .into());
        }
        let row = serde_json::json!({
            "position": position,
            "tune": tune,
            "pk_hz": pk_hz,
            "spice_hz": spice_hz,
            "pk_tail_ratio": pk_tail,
            "spice_tail_ratio": spice_tail,
            "pk_long_tail_ratio": pk_long_tail,
            "spice_long_tail_ratio": spice_long_tail,
        });
        if tune == 0.5 {
            rows.push(row);
        } else {
            tune_rows.push(row);
        }
    }
    if let Some(path) = output_path {
        let report = serde_json::json!({
            "kick_808": {
                "source": SOURCE_REL,
                "deck": DECK_REL,
                "scope": "Linearized U1/U2 feedback-buffer body and Eurorack Tune adaptation: pitch and normalized 110–170 ms and 300–450 ms tails versus 30–70 ms, not complete-device waveform or hardware parity.",
                "rows": rows,
                "tune_rows": tune_rows,
            }
        });
        std::fs::write(
            path,
            format!("{}\n", serde_json::to_string_pretty(&report)?),
        )?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tail_ratio_is_level_invariant() {
        let trace: Vec<_> = (0..24_000)
            .map(|i| {
                let time = i as f64 / RATE;
                let y = (-time / 0.12).exp() * (std::f64::consts::TAU * 48.0 * time).sin();
                (time, y)
            })
            .collect();
        let scaled: Vec<_> = trace.iter().map(|&(t, y)| (t, y * 7.0)).collect();
        assert!((normalized_tail(&trace) - normalized_tail(&scaled)).abs() < 1e-12);
        assert!((normalized_long_tail(&trace) - normalized_long_tail(&scaled)).abs() < 1e-12);
        assert!((frequency(&trace) - 48.0).abs() <= 1.0);
    }
}
