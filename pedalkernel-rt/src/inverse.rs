//! Inverse observer: recover a known device's input from its output.
//!
//! Given a compiled device model and a live stream of measured output
//! samples `y(t)`, estimate the input `x(t)` that produced them
//! (unknown-input observer). Synthetic ground truth (2026-12-26 spike,
//! `reports/inverse-observer-spike-20261226.md`): RAT-class recovery
//! nulls at 17–26 dB on pluck-like material depending on gain; SOOT
//! as-authored is unidentifiable at guitar level (diode-shunt Jacobian
//! ≈ 0.002) and this module flags that via per-sample confidence
//! instead of inventing a signal.
//!
//! # Method
//!
//! Causal per-sample inversion is impossible for these circuits:
//! instantaneous `dy/dx ≈ 2.6e-4` (RAT) because input coupling caps make
//! `y(t)` depend on `x(t-5..t-7)`. The observer therefore solves a
//! delayed scalar problem: recover `x(t)` from `y(t+D)` (`D` =
//! [`InverseConfig::lookahead`], default 6 samples = 0.125 ms at 48 kHz,
//! plus host block latency), predicting `x(t+1..t+D)` by damped linear
//! extrapolation from the candidate. Each trial evaluation restores the
//! committed model state from a flat [`PedalStateSnapshot`] into a
//! scratch model and runs `D+1` forward steps; a damped secant/Newton
//! iteration with a warm-started Jacobian and Tikhonov prior pull toward
//! the extrapolated prediction drives the residual to zero. The accepted
//! `x(t)` is then committed to the observer's model instance, carrying
//! its internal state forward.
//!
//! Where the Jacobian `dy/dx → 0` (hard clipping, diode shunt at bias),
//! the input is genuinely unidentifiable from the output. The prior
//! term then dominates, the estimate stays at the prediction, and
//! [`InverseEstimate::confidence`] / `identifiable` say so. Callers
//! should gate downstream use (re-amping, calibration) on confidence.
//!
//! # Host use (Synesthesia)
//!
//! ```ignore
//! let mut obs = InverseObserver::new(compiled_pedal, InverseConfig::default());
//! obs.warm_up_silence(12_000); // settle bias to the hardware's idle state
//! for &y in measured_output_block {
//!     if let Some(est) = obs.push_output(y) {
//!         // est.input is x(t - lookahead); est.confidence in [0, 1]
//!     }
//! }
//! ```
//!
//! The model instance inside the observer must match the hardware:
//! same knob settings, supply voltage, and level calibration
//! (volts per full-scale). Model mismatch degrades the null gracefully
//! for RAT-class devices (spike: component +42% → 22.8 dB vs 22.3 dB
//! matched; knob misread 0.05 → 18.1 dB).

use alloc::collections::VecDeque;

use crate::processor::CompiledPedal;
use crate::snapshot::{PedalStateSnapshot, SnapshotMode};
use crate::{PedalProcessor, Wave};

/// Observer tuning. Defaults are the spike's RAT settings.
#[derive(Debug, Clone, Copy)]
pub struct InverseConfig {
    /// Delay `D` in samples: `x(t)` is solved from `y(t+D)`.
    /// Must cover the model's input-to-output group delay at the
    /// frequencies of interest (RAT impulse peak lag 5, SOOT 7).
    /// Shorter is faster and extrapolates less far: RAT null peaked
    /// at 5–6 in v2 measurements. Tune per device.
    pub lookahead: usize,
    /// Tikhonov prior weight λ. Larger = stronger pull toward the
    /// extrapolated prediction where the Jacobian is weak; contains
    /// model-mismatch amplification. Spike: RAT 0.3, SOOT 0.1.
    pub lambda: Wave,
    /// Maximum trial evaluations per sample (each is `lookahead + 1`
    /// forward steps on the scratch model). Warm Jacobian makes 2
    /// sufficient for RAT-class realtime (measured 1.3–1.7×RT on
    /// throttled sandbox CPU, null within ~0.3 dB of 3 trials at
    /// lookahead 8 and better at lookahead 6); raise for quality.
    pub max_trials: usize,
    /// Finite-difference step for cold Jacobian probes.
    pub jac_probe_step: Wave,
    /// Re-probe the Jacobian from scratch every N samples (0 = never;
    /// secant updates keep it warm). Re-probing costs one extra trial.
    pub jac_refresh_interval: usize,
    /// Residual `|model_y - measured_y|` below which iteration stops.
    pub residual_tol: Wave,
    /// Per-iteration step clamp on `x` (volts).
    pub step_clamp: Wave,
    /// Candidate window around previous input `x(t-1)` (volts).
    pub window_clamp: Wave,
    /// Slope clamp for extrapolation/prediction (volts/sample).
    pub slope_clamp: Wave,
    /// Absolute input clamp (volts).
    pub input_clamp: Wave,
    /// `|Jacobian|` below this is flagged unidentifiable.
    pub identifiable_jac_min: Wave,
}

impl Default for InverseConfig {
    fn default() -> Self {
        Self {
            lookahead: 6,
            lambda: 0.3,
            max_trials: 2,
            jac_probe_step: 0.01,
            jac_refresh_interval: 0,
            residual_tol: 1e-6,
            step_clamp: 0.03,
            window_clamp: 0.04,
            slope_clamp: 0.02,
            input_clamp: 1.0,
            identifiable_jac_min: 0.05,
        }
    }
}

/// One recovered input sample.
#[derive(Debug, Clone, Copy)]
pub struct InverseEstimate {
    /// Recovered input `x(t)` (volts, model units).
    pub input: Wave,
    /// Identifiability confidence `J²/(J²+λ²)` in `[0, 1]`.
    pub confidence: Wave,
    /// Local Jacobian `dy(t+D)/dx(t)` at the solution.
    pub jacobian: Wave,
    /// Final residual `model_y(t+D) - measured_y(t+D)`.
    pub residual: Wave,
    /// Trial evaluations spent on this sample.
    pub trials: usize,
    /// `|jacobian| >= identifiable_jac_min`. When false, `input` is
    /// essentially the prior prediction, not a measurement.
    pub identifiable: bool,
}

/// Cumulative observer statistics.
#[derive(Debug, Clone, Copy, Default)]
pub struct InverseStats {
    pub samples: u64,
    pub total_trials: u64,
    pub low_jac_samples: u64,
    pub confidence_sum: f64,
}

impl InverseStats {
    pub fn mean_trials(&self) -> f64 {
        if self.samples == 0 {
            0.0
        } else {
            self.total_trials as f64 / self.samples as f64
        }
    }
    pub fn low_jac_fraction(&self) -> f64 {
        if self.samples == 0 {
            0.0
        } else {
            self.low_jac_samples as f64 / self.samples as f64
        }
    }
    pub fn mean_confidence(&self) -> f64 {
        if self.samples == 0 {
            0.0
        } else {
            self.confidence_sum / self.samples as f64
        }
    }
}

/// Streaming unknown-input observer over a compiled device model.
pub struct InverseObserver {
    model: CompiledPedal,
    trial: CompiledPedal,
    snap: PedalStateSnapshot,
    cfg: InverseConfig,
    y_queue: VecDeque<Wave>,
    xp: Wave,
    xpp: Wave,
    jac: Option<Wave>,
    since_jac_probe: usize,
    stats: InverseStats,
}

impl InverseObserver {
    /// Create an observer owning `model` (knobs/supply already set).
    /// A scratch clone is made once for trial evaluations; per-sample
    /// state handling uses flat snapshots when the pedal supports them
    /// (see [`InverseObserver::snapshot_mode`]).
    pub fn new(model: CompiledPedal, cfg: InverseConfig) -> Self {
        let trial = model.clone();
        let snap = model.state_snapshot();
        Self {
            model,
            trial,
            snap,
            cfg,
            y_queue: VecDeque::with_capacity(cfg.lookahead + 1),
            xp: 0.0,
            xpp: 0.0,
            jac: None,
            since_jac_probe: 0,
            stats: InverseStats::default(),
        }
    }

    pub fn config(&self) -> &InverseConfig {
        &self.cfg
    }

    /// Latency in samples before the first estimate: `lookahead`.
    /// Add host block size for total monitoring latency.
    pub fn latency_samples(&self) -> usize {
        self.cfg.lookahead
    }

    /// Whether trial state handling is flat (fast) or clone fallback.
    pub fn snapshot_mode(&self) -> SnapshotMode {
        self.snap.mode()
    }

    pub fn stats(&self) -> InverseStats {
        self.stats
    }

    /// Settle the model to its silence/bias operating point, matching
    /// hardware idling before the take. Also resets the estimator.
    pub fn warm_up_silence(&mut self, samples: usize) {
        for _ in 0..samples {
            self.model.process(0.0);
        }
        self.y_queue.clear();
        self.xp = 0.0;
        self.xpp = 0.0;
        self.jac = None;
        self.since_jac_probe = 0;
        self.stats = InverseStats::default();
    }

    /// Access the committed model (e.g. to change knobs between takes;
    /// changing knobs mid-stream invalidates the Jacobian warm start).
    pub fn model_mut(&mut self) -> &mut CompiledPedal {
        self.jac = None;
        &mut self.model
    }

    /// Evaluate residual for candidate `cand` at the committed state:
    /// restore scratch, run candidate + extrapolated future, compare
    /// against measured `ym = y(t+D)`.
    fn eval(&mut self, cand: Wave, ym: Wave) -> Wave {
        // Restore cannot fail for a snapshot of this topology; if it
        // somehow does, fall back to a fresh clone of committed state.
        if self.trial.restore_state(&self.snap).is_err() {
            self.trial = self.model.clone();
        }
        let slope = (cand - self.xp).clamp(-self.cfg.slope_clamp, self.cfg.slope_clamp);
        let mut out = 0.0;
        let mut decay = 1.0 as Wave;
        for k in 0..=self.cfg.lookahead {
            let xv = if k == 0 {
                cand
            } else {
                decay *= 0.9;
                (cand + slope * k as Wave * decay)
                    .clamp(-self.cfg.input_clamp, self.cfg.input_clamp)
            };
            out = self.trial.process(xv);
        }
        out - ym
    }

    /// Push one measured output sample. Returns the recovered input
    /// sample from `lookahead` samples ago, or `None` while the
    /// lookahead queue fills.
    pub fn push_output(&mut self, y: Wave) -> Option<InverseEstimate> {
        self.y_queue.push_back(y);
        if self.y_queue.len() <= self.cfg.lookahead {
            return None;
        }
        let ym = *self.y_queue.back().expect("queue non-empty");
        self.y_queue.pop_front();
        Some(self.solve(ym))
    }

    /// Push a block of measured output; estimates are appended to `out`
    /// (cleared first). `out.len()` is `block.len()` minus lookahead
    /// fill on the first call.
    pub fn push_block(&mut self, block: &[Wave], out: &mut alloc::vec::Vec<InverseEstimate>) {
        out.clear();
        out.reserve(block.len());
        for &y in block {
            if let Some(est) = self.push_output(y) {
                out.push(est);
            }
        }
    }

    fn solve(&mut self, ym: Wave) -> InverseEstimate {
        self.model.capture_state_into(&mut self.snap);
        let cfg = self.cfg;
        let x_pred = (0.9995 * self.xp
            + 0.7 * (self.xp - self.xpp).clamp(-cfg.slope_clamp, cfg.slope_clamp))
        .clamp(-cfg.input_clamp, cfg.input_clamp);

        let mut x = x_pred;
        let mut f = self.eval(x, ym);
        let mut trials = 1usize;

        let need_probe = self.jac.is_none()
            || (cfg.jac_refresh_interval > 0 && self.since_jac_probe >= cfg.jac_refresh_interval);
        if need_probe && trials < cfg.max_trials {
            let d = cfg.jac_probe_step;
            let f2 = self.eval(x + d, ym);
            trials += 1;
            self.jac = Some((f2 - f) / d);
            self.since_jac_probe = 0;
        }
        let mut jac = self.jac.unwrap_or(0.0);
        let lam2 = cfg.lambda * cfg.lambda;

        while trials < cfg.max_trials && f.abs() > cfg.residual_tol {
            let dx = ((-(jac * f + lam2 * (x - x_pred))) / (jac * jac + lam2))
                .clamp(-cfg.step_clamp, cfg.step_clamp);
            let xn = (x + dx)
                .clamp(self.xp - cfg.window_clamp, self.xp + cfg.window_clamp)
                .clamp(-cfg.input_clamp, cfg.input_clamp);
            if (xn - x).abs() < 1e-12 {
                break;
            }
            let fn_ = self.eval(xn, ym);
            trials += 1;
            let secant = (fn_ - f) / (xn - x);
            if secant.is_finite() {
                jac = secant;
            }
            x = xn;
            f = fn_;
            if dx.abs() < 1e-10 {
                break;
            }
        }
        self.jac = Some(jac);
        self.since_jac_probe += 1;

        let confidence = jac * jac / (jac * jac + lam2 + 1e-18);
        let identifiable = jac.abs() >= cfg.identifiable_jac_min;

        // Commit accepted input to the model state. When unidentifiable
        // the prior-dominated x is already ≈ x_pred, so committing it
        // does not invent drift the way an unregularized solve would.
        self.model.process(x);
        self.xpp = self.xp;
        self.xp = x;

        self.stats.samples += 1;
        self.stats.total_trials += trials as u64;
        if !identifiable {
            self.stats.low_jac_samples += 1;
        }
        #[allow(clippy::unnecessary_cast)] // Wave is f32 on embedded
        {
            self.stats.confidence_sum += confidence as f64;
        }

        InverseEstimate {
            input: x,
            confidence,
            jacobian: jac,
            residual: f,
            trials,
            identifiable,
        }
    }
}
