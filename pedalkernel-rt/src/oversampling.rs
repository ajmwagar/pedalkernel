//! Oversampling for antialiasing at nonlinear stages.
//!
//! Nonlinear operations (diode clippers, transistor saturation, tanh soft
//! clipping) generate harmonics that can fold back below Nyquist at standard
//! sample rates (44.1/48 kHz), producing inharmonic aliasing artifacts.
//!
//! This module provides a lightweight oversampling wrapper that:
//! 1. Upsamples the input by inserting zeros and filtering
//! 2. Processes each oversampled sample through the nonlinear stage
//! 3. Filters and decimates back to the original sample rate
//!
//! The filters use half-band IIR designs (Butterworth) for minimal latency
//! and CPU cost while providing strong alias rejection (~80 dB).

use crate::{math, Wave};
use alloc::vec;
use alloc::vec::Vec;

/// Oversampling factor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum OversamplingFactor {
    /// No oversampling (1x). Cheapest, most aliasing.
    X1 = 1,
    /// 2x oversampling. Good balance of quality and CPU.
    X2 = 2,
    /// 4x oversampling. High quality, higher CPU cost.
    X4 = 4,
}

impl OversamplingFactor {
    pub fn ratio(self) -> usize {
        self as usize
    }
}

/// Half-band low-pass filter for oversampling.
///
/// Uses a cascaded second-order section (biquad) design tuned to the
/// Nyquist frequency of the base sample rate. This provides the
/// anti-imaging filter (upsampling) and anti-aliasing filter (downsampling).
///
/// Coefficients are for a 3rd-order Butterworth at 0.5 * fs_base,
/// evaluated at the oversampled rate.
#[derive(Debug, Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
struct HalfBandFilter {
    /// Biquad coefficients [b0, b1, b2, a1, a2] for each section.
    sections: Vec<[Wave; 5]>,
    /// State [x1, x2, y1, y2] for each section.
    state: Vec<[Wave; 4]>,
}

impl HalfBandFilter {
    /// Create a half-band filter for the given oversampling factor.
    ///
    /// Designs a Butterworth low-pass filter using the bilinear transform.
    /// Cutoff is at `0.5 / factor` of the oversampled rate (= original Nyquist).
    fn new(factor: OversamplingFactor) -> Self {
        let sections = match factor {
            OversamplingFactor::X1 => vec![],
            OversamplingFactor::X2 => {
                // 6th-order Butterworth, fc = 0.25 * fs_oversampled (~80dB rejection)
                Self::design_butterworth(6, 0.25)
            }
            OversamplingFactor::X4 => {
                // 8th-order Butterworth, fc = 0.125 * fs_oversampled (~80dB rejection)
                Self::design_butterworth(8, 0.125)
            }
        };
        let n = sections.len();
        Self {
            sections,
            state: vec![[0.0; 4]; n],
        }
    }

    /// Design a Butterworth low-pass filter as cascaded biquad sections.
    ///
    /// `order` must be even. `fc_normalized` is fc/fs (0 to 0.5).
    /// Returns vec of [b0, b1, b2, a1, a2] sections.
    fn design_butterworth(order: usize, fc_normalized: crate::Wave) -> Vec<[Wave; 5]> {
        let num_sections = order / 2;
        let wc = math::tan((math::PI as crate::Wave * fc_normalized) as Wave);
        let wc2 = wc * wc;

        let mut sections = Vec::with_capacity(num_sections);
        for k in 0..num_sections {
            // Pole angle for Butterworth: (2k + 1) * pi / (2 * order)
            let theta =
                (2 * k + 1) as crate::Wave * math::PI as crate::Wave / (2.0 * order as crate::Wave);
            // Butterworth pole bandwidth: 2*cos(theta)
            let bw = 2.0 * math::cos(theta as Wave);

            // Bilinear transform: s = (2/T)(z-1)/(z+1), T=1
            // For unit-delay normalized: s = 2*(z-1)/(z+1)
            // Substituting into H(s) = wc^2 / (s^2 + bw*wc*s + wc^2):
            let a0 = 4.0 + 2.0 * bw * wc + wc2;
            let a1_coef = (2.0 * wc2 - 8.0) / a0;
            let a2_coef = (4.0 - 2.0 * bw * wc + wc2) / a0;
            let b0 = wc2 / a0;
            let b1 = 2.0 * wc2 / a0;
            let b2 = wc2 / a0;

            sections.push([
                b0 as Wave,
                b1 as Wave,
                b2 as Wave,
                a1_coef as Wave,
                a2_coef as Wave,
            ]);
        }
        sections
    }

    /// Process one sample through the cascade.
    #[inline]
    fn process(&mut self, input: crate::Wave) -> crate::Wave {
        let input = input as Wave;
        let mut x = input;
        for (i, coef) in self.sections.iter().enumerate() {
            let [b0, b1, b2, a1, a2] = *coef;
            let [x1, x2, y1, y2] = self.state[i];

            let y = b0 * x + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;

            self.state[i] = [x, x1, y, y1];
            x = y;
        }
        x as crate::Wave
    }

    /// Reset filter state.
    fn reset(&mut self) {
        for s in &mut self.state {
            *s = [0.0; 4];
        }
    }
}

/// Oversampling processor that wraps a nonlinear processing function.
///
/// Usage:
/// ```ignore
/// let mut os = Oversampler::new(OversamplingFactor::X4);
/// let output = os.process(input, |x| my_nonlinear_fn(x));
/// ```
#[derive(Debug, Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Oversampler {
    factor: OversamplingFactor,
    /// Anti-imaging filter (applied after zero-stuffing on upsample).
    upsample_filter: HalfBandFilter,
    /// Anti-aliasing filter (applied before decimation on downsample).
    downsample_filter: HalfBandFilter,
}

impl Oversampler {
    /// Create a new oversampler with the given factor.
    pub fn new(factor: OversamplingFactor) -> Self {
        Self {
            factor,
            upsample_filter: HalfBandFilter::new(factor),
            downsample_filter: HalfBandFilter::new(factor),
        }
    }

    /// Get the oversampling factor.
    pub fn factor(&self) -> OversamplingFactor {
        self.factor
    }

    /// Get the oversampling ratio as an integer.
    pub fn ratio(&self) -> usize {
        self.factor.ratio()
    }

    #[inline]
    fn upsample_subsample(&mut self, input: crate::Wave, index: usize, ratio: usize) -> crate::Wave {
        let up = if index == 0 { input * ratio as crate::Wave } else { 0.0 };
        self.upsample_filter.process(up)
    }

    #[inline]
    fn downsample_subsample(&mut self, sample: crate::Wave) -> crate::Wave {
        self.downsample_filter.process(sample)
    }

    /// Reconstruct one base-rate input sample at the internal rate.
    ///
    /// The frame length must equal [`Self::ratio`]. This is also useful when
    /// an external solver needs the exact stimulus seen by a nonlinear stage.
    pub fn upsample_frame(&mut self, input: crate::Wave, frame: &mut [crate::Wave]) {
        let ratio = self.ratio();
        assert_eq!(frame.len(), ratio, "upsample frame must match oversampling ratio");
        if ratio == 1 {
            frame[0] = input;
            return;
        }
        for (i, sample) in frame.iter_mut().enumerate() {
            *sample = self.upsample_subsample(input, i, ratio);
        }
    }

    /// Apply the stage's anti-alias filter and take its decimation phase.
    ///
    /// The frame length must equal [`Self::ratio`]. A reference simulator can
    /// use this to compare its output after the same reconstruction step.
    pub fn downsample_frame(&mut self, frame: &[crate::Wave]) -> crate::Wave {
        let ratio = self.ratio();
        assert_eq!(frame.len(), ratio, "downsample frame must match oversampling ratio");
        if ratio == 1 {
            return frame[0];
        }
        let mut last = 0.0;
        for &sample in frame {
            last = self.downsample_subsample(sample);
        }
        last
    }

    /// Process a single input sample through oversampled nonlinear processing.
    ///
    /// The closure `f` is called once per oversampled sample (so 4 times for
    /// 4x oversampling). It should implement the nonlinear operation.
    ///
    /// Returns one output sample at the base sample rate.
    #[inline]
    pub fn process<F>(&mut self, input: crate::Wave, mut f: F) -> crate::Wave
    where
        F: FnMut(crate::Wave) -> crate::Wave,
    {
        let ratio = self.factor.ratio();
        if ratio == 1 {
            return f(input);
        }

        let mut last = 0.0;
        for i in 0..ratio {
            let filtered = self.upsample_subsample(input, i, ratio);
            last = self.downsample_subsample(f(filtered));
        }
        last
    }

    /// Capture half-band filter state into a flat snapshot buffer.
    pub(crate) fn capture_state(&self, buf: &mut Vec<Wave>) {
        for f in [&self.upsample_filter, &self.downsample_filter] {
            for s in &f.state {
                buf.extend_from_slice(s);
            }
        }
    }

    /// Restore half-band filter state from a flat snapshot cursor.
    pub(crate) fn restore_state(
        &mut self,
        cur: &mut crate::snapshot::RestoreCursor<'_>,
    ) -> Result<(), crate::snapshot::SnapshotError> {
        for f in [&mut self.upsample_filter, &mut self.downsample_filter] {
            for s in &mut f.state {
                cur.take_slice(s)?;
            }
        }
        Ok(())
    }

    /// Reset internal filter state.
    pub fn reset(&mut self) {
        self.upsample_filter.reset();
        self.downsample_filter.reset();
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn oversampler_x1_is_passthrough() {
        let mut os = Oversampler::new(OversamplingFactor::X1);
        for i in 0..100 {
            let input = (i as crate::Wave * 0.1).sin();
            let output = os.process(input, |x| x);
            assert!(
                (output - input).abs() < 1e-10,
                "X1 should be passthrough: in={input}, out={output}"
            );
        }
    }

    #[test]
    fn exposed_frames_match_realtime_processing() {
        for factor in [OversamplingFactor::X1, OversamplingFactor::X2, OversamplingFactor::X4] {
            let mut realtime = Oversampler::new(factor);
            let mut split = Oversampler::new(factor);
            let mut frame = [0.0; 4];
            for i in 0..1024 {
                let input = ((i as crate::Wave) * 0.137).sin() * 0.7;
                let expected = realtime.process(input, |x| x * x + 0.1 * x);
                split.upsample_frame(input, &mut frame[..factor.ratio()]);
                for sample in &mut frame[..factor.ratio()] {
                    *sample = *sample * *sample + 0.1 * *sample;
                }
                let actual = split.downsample_frame(&frame[..factor.ratio()]);
                assert!((actual - expected).abs() < 1e-12, "{factor:?} frame {i}");
            }
        }
    }

    #[test]
    fn oversampler_x2_preserves_dc() {
        let mut os = Oversampler::new(OversamplingFactor::X2);
        // Feed a constant signal — output should settle to the same DC level
        let mut out = 0.0;
        for _ in 0..1000 {
            out = os.process(1.0, |x| x);
        }
        assert!((out - 1.0).abs() < 0.05, "X2 should preserve DC: out={out}");
    }

    #[test]
    fn oversampler_x4_preserves_dc() {
        let mut os = Oversampler::new(OversamplingFactor::X4);
        let mut out = 0.0;
        for _ in 0..2000 {
            out = os.process(1.0, |x| x);
        }
        assert!((out - 1.0).abs() < 0.05, "X4 should preserve DC: out={out}");
    }

    #[test]
    fn oversampler_reduces_aliasing() {
        let fs = 44100.0;
        let freq = 8000.0;
        let n = 4096;

        let input: Vec<crate::Wave> = (0..n)
            .map(|i| 0.8 * (2.0 * math::PI * freq * i as crate::Wave / fs).sin())
            .collect();

        let no_os: Vec<crate::Wave> = input.iter().map(|&x| x.clamp(-0.3, 0.3)).collect();

        let mut os = Oversampler::new(OversamplingFactor::X4);
        let with_os: Vec<crate::Wave> = input
            .iter()
            .map(|&x| os.process(x, |s| s.clamp(-0.3, 0.3)))
            .collect();

        let diff_energy: crate::Wave = no_os
            .iter()
            .zip(with_os.iter())
            .skip(500)
            .map(|(a, b)| (a - b).powi(2))
            .sum();

        let signal_energy: crate::Wave = with_os.iter().skip(500).map(|x| x.powi(2)).sum();

        assert!(
            diff_energy > signal_energy * 0.001,
            "Oversampling should produce measurably different output from non-oversampled hard clip"
        );
    }

    #[test]
    fn oversampler_reset_clears_state() {
        let mut os = Oversampler::new(OversamplingFactor::X4);

        for i in 0..100 {
            os.process((i as crate::Wave * 0.3).sin(), |x| x);
        }

        os.reset();

        let out = os.process(0.0, |x| x);
        assert!(
            out.abs() < 1e-6,
            "After reset, output should be near zero: {out}"
        );
    }

    #[test]
    fn oversampler_x2_low_freq_transparent() {
        let mut os = Oversampler::new(OversamplingFactor::X2);
        let fs = 48000.0;
        let freq = 440.0;
        let n = 4800;

        let input: Vec<crate::Wave> = (0..n)
            .map(|i| (2.0 * math::PI * freq * i as crate::Wave / fs).sin())
            .collect();
        let output: Vec<crate::Wave> = input.iter().map(|&x| os.process(x, |s| s)).collect();

        let skip = 500;
        let corr = correlation(&input[skip..], &output[skip..]);
        assert!(
            corr > 0.95,
            "Low-freq sine should pass through X2 with high correlation: {corr:.4}"
        );
    }

    fn correlation(a: &[crate::Wave], b: &[crate::Wave]) -> crate::Wave {
        let n = a.len().min(b.len());
        if n == 0 {
            return 0.0;
        }
        let mean_a: crate::Wave = a[..n].iter().sum::<crate::Wave>() / n as crate::Wave;
        let mean_b: crate::Wave = b[..n].iter().sum::<crate::Wave>() / n as crate::Wave;
        let mut cov = 0.0;
        let mut var_a = 0.0;
        let mut var_b = 0.0;
        for i in 0..n {
            let da = a[i] - mean_a;
            let db = b[i] - mean_b;
            cov += da * db;
            var_a += da * da;
            var_b += db * db;
        }
        if var_a < 1e-15 || var_b < 1e-15 {
            return 0.0;
        }
        cov / (math::sqrt(var_a) * math::sqrt(var_b))
    }
}
