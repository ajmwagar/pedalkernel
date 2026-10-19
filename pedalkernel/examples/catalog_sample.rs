//! Deterministic, self-owned listening stimulus and PK render for the docs.
//! From the repo root:
//! cargo run -p pedalkernel --example catalog_sample -- \
//!   pedalkernel/examples/pedals/overdrive/tube_screamer.pedal \
//!   static/audio/catalog/tube_screamer
//! cargo run -p pedalkernel --example catalog_sample -- \
//!   pedalkernel/examples/eurorack/drums/kick_808.pedal \
//!   static/audio/catalog/kick_808 kick-trigger

use hound::{SampleFormat, WavSpec, WavWriter};
use pedalkernel::compiler::compile_pedal;
use pedalkernel::dsl::parse_pedal_file;
use pedalkernel::PedalProcessor;
use std::path::Path;

const RATE: u32 = 48_000;
const SECONDS: usize = 3;

fn pluck_stimulus() -> Vec<f64> {
    let mut output = vec![0.0; RATE as usize * SECONDS];
    // A short, plucked-string-like sequence. All amplitudes and phases are
    // deterministic; this is a synthetic demo, not a guitar recording.
    for (start_s, fundamental) in [
        (0.10, 82.407),
        (0.62, 98.000),
        (1.14, 110.000),
        (1.66, 164.814),
        (2.18, 110.000),
    ] {
        let start = (start_s * RATE as f64) as usize;
        for (index, sample) in output[start..].iter_mut().enumerate() {
            let t = index as f64 / RATE as f64;
            if t > 0.72 {
                break;
            }
            let attack = (t / 0.004).min(1.0);
            let tone = (1..=8)
                .map(|harmonic| {
                    let n = harmonic as f64;
                    let amp = (-t * (3.0 + n * 0.8)).exp() / n.powf(1.25);
                    amp * (std::f64::consts::TAU * fundamental * n * t).sin()
                })
                .sum::<f64>();
            *sample += 0.13 * attack * tone;
        }
    }
    output
}

fn kick_trigger_stimulus() -> Vec<f64> {
    let mut output = vec![0.0; RATE as usize * 2];
    // The .pedal input is a normalized trigger, not an audio recording.
    // Four 1 ms pulses provide room to hear each resonator decay.
    for (start_s, level) in [(0.10, 1.0), (0.55, 0.7), (1.00, 1.0), (1.45, 0.7)] {
        let start = (start_s * RATE as f64) as usize;
        output[start..start + RATE as usize / 1_000].fill(level);
    }
    output
}

fn write_pcm16(path: &Path, signal: &[f64], gain: f64) -> Result<(), Box<dyn std::error::Error>> {
    let mut writer = WavWriter::create(
        path,
        WavSpec {
            channels: 1,
            sample_rate: RATE,
            bits_per_sample: 16,
            sample_format: SampleFormat::Int,
        },
    )?;
    for sample in signal {
        writer.write_sample((sample * gain * 32767.0).round().clamp(-32768.0, 32767.0) as i16)?;
    }
    writer.finalize()?;
    Ok(())
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1);
    let source_path = args.next().ok_or("expected .pedal path")?;
    let output_stem = args.next().ok_or("expected output stem")?;
    let stimulus_kind = args.next().unwrap_or_else(|| "pluck".to_owned());
    if args.next().is_some() {
        return Err("expected .pedal path, output stem, and optional stimulus kind".into());
    }
    let source = std::fs::read_to_string(&source_path)?;
    let pedal = parse_pedal_file(&source)?;
    let mut processor = compile_pedal(&pedal, RATE as f64)?;
    for control in &pedal.controls {
        processor.set_control(&control.label, control.default);
    }
    let dry = match stimulus_kind.as_str() {
        "pluck" => pluck_stimulus(),
        "kick-trigger" => kick_trigger_stimulus(),
        _ => return Err(format!("unknown stimulus kind: {stimulus_kind}").into()),
    };
    let wet: Vec<f64> = dry.iter().map(|input| processor.process(*input)).collect();
    if wet.iter().any(|sample| !sample.is_finite()) {
        return Err("pedal produced a nonfinite sample".into());
    }
    let wet_mean = wet.iter().sum::<f64>() / wet.len() as f64;
    let wet_ac: Vec<f64> = wet.iter().map(|sample| sample - wet_mean).collect();
    let dry_peak = dry.iter().map(|s| s.abs()).fold(0.0, f64::max);
    let wet_peak = wet_ac.iter().map(|s| s.abs()).fold(0.0, f64::max);
    if dry_peak < 1e-5 || wet_peak < 1e-5 {
        return Err(format!("silent render: dry={dry_peak}, wet={wet_peak}").into());
    }
    // The two listening files are peak matched for audible A/B comparison.
    // These gains are presentation only; raw circuit gain is printed below.
    let dry_gain = 0.8 / dry_peak;
    let wet_gain = 0.8 / wet_peak;
    let dry_path = format!("{output_stem}_dry.wav");
    let wet_path = format!("{output_stem}_wet.wav");
    write_pcm16(Path::new(&dry_path), &dry, dry_gain)?;
    write_pcm16(Path::new(&wet_path), &wet_ac, wet_gain)?;
    println!("{}: dry_peak={dry_peak:.6}, wet_peak={wet_peak:.6}, dry_gain={dry_gain:.3}, wet_gain={wet_gain:.3}", pedal.name);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pluck_is_repeatable_and_audible() {
        let first = pluck_stimulus();
        assert_eq!(first, pluck_stimulus());
        assert_eq!(first.len(), RATE as usize * SECONDS);
        assert!(first.iter().all(|sample| sample.is_finite()));
        assert!(first.iter().map(|sample| sample.abs()).fold(0.0, f64::max) > 0.1);
    }

    #[test]
    fn kick_triggers_are_repeatable_and_one_millisecond_wide() {
        let first = kick_trigger_stimulus();
        assert_eq!(first, kick_trigger_stimulus());
        assert_eq!(first.len(), RATE as usize * 2);
        assert_eq!(
            first.iter().filter(|&&sample| sample != 0.0).count(),
            4 * RATE as usize / 1_000
        );
        assert_eq!(first[(0.10 * RATE as f64) as usize], 1.0);
        assert_eq!(first[(0.55 * RATE as f64) as usize], 0.7);
    }
}
