# PedalKernel inverse-observer spike — report (2026-12-26/27)

Branch `spike/inverse-observer` from main `f03b2b14`. Code:
`pedalkernel/examples/inverse_observer.rs` (+ `soot_inverse_spike.pedal`,
copied from the Dec 24 qual-authored SOOT). Prior art: `PRIOR-ART.md`
(soil:index timed out, recorded unavailable; estate grep found no existing
inverse/observer code). Full table: `results.md` in the workspace copy.

## Verdict

**RAT-class: yes, recoverable. SOOT as-authored at guitar level: no.
Realtime today: no — clone cost, not math, is the blocker.**

| case (pluck, λ tuned) | null dB |
|---|---|
| RAT dist 0.2 / 0.5 / 1.0, no noise | 25.8 / 23.7 / 17.5 |
| RAT dist 0.5, −60 dBFSrms noise | 22.3 (corr 0.997) |
| RAT dist 0.5, −40 dBFSrms noise | 9.3 |
| RAT dist 1.0, −60 | 16.2 |
| RAT mismatch C4 +42%, −60 | 22.8 (λ=0.3) — mismatch barely hurts |
| RAT knob misread 0.55 vs 0.5, −60 | 18.1 |
| SOOT dist 0.2/0.5/1.0, any noise | −10 to −25 (fail, corr ≤0.27) |

## Why SOOT fails and RAT works — Jacobian, not algorithm

- Instantaneous dy/dx ≈ 1e-8 (SOOT) / 2.6e-4 (RAT): input coupling caps
  mean y(t) depends on x(t−5..t−7). **Per-sample causal inversion is
  impossible**; the working design is a delayed scalar solve: recover
  x(t) from y(t+8), predicting x(t+1..t+8) by damped extrapolation.
  Latency 8 samples = 0.17 ms (+ host block: 32→0.67 ms, 128→2.67 ms).
- SOOT local Jacobian on-trajectory ≈ 0.002 (diode shunt at bias, the
  known 3.81 mA DC conduction): sine220 gain 0.025 @ 0.01 in, 0.115 @
  0.05, 0.042 @ 0.2 — threshold-y, near-dead at guitar level, y_peak
  0.018 at noon volume. Observer invents a large DC offset (x̂_mean up
  to ±0.96) that the input cap makes invisible: many inputs explain the
  same output. 94–97% of samples have |J|<0.05 at dist 0.2–0.5.
  Regularization (λ up to 0.2) reduces but does not fix it. This is an
  identifiability verdict on SOOT-as-authored, consistent with the
  NGSpice qual (+5 dB/HF, diode shunt) — fix the model/device operating
  point first, or drive it hotter / volume full (vol=1 still failed in
  probe runs, null ≈ −23 to −27).
- RAT Jacobian is large (sine220 gain 12 @ 0.01 in, 0.9 @ 0.2): clipping
  costs null depth as gain rises (25.8→17.5 dB) but recovery stays
  corr ≥0.99 on pluck. Sweep/burst (HF-rich, steep slopes) recover
  poorly (null 1–7 dB) — future-input prediction and slope clamps are
  the limit there, not clipping.
- Band error (RAT dist 0.5, −60): −30 / −21 / −8 / +5 dB
  (50–250 / 250–1k / 1k–4k / 4k–12k). LF/mid recovery is deep; HF is
  where error lives, as predicted.

## Approaches tried

1. Per-sample Newton on y(t): impossible (above).
2. Block Gauss-Newton (B=32, Toeplitz Jacobian from impulse probe,
   Tikhonov + smoothness, backtracking): diverged on both devices —
   deconvolution ill-conditioning + phase-varying Jacobian within a
   block. Removed; documented here.
3. **Sequential delayed scalar secant (kept)**: ~7 trial forwards/sample,
   prior pull toward extrapolated prediction, slope/step clamps.

## Realtime budget

- Enabling finding: `CompiledPedal` had no `Clone`; `Stage::clone`
  panicked on non-blockwise stages. Spike adds Clone derives to
  CompiledPedal + ~25 field types (44 lines, 4 files in pedalkernel-rt)
  and completes Stage::clone. Clone independence verified (identical
  reruns, original unperturbed). `pedalkernel-rt` lib tests: 166/166.
  Caveat: `diag` feature not compile-checked (DiagRing likely not
  Clone); metrics Arc is shared by clones.
- Measured (sandbox, shared/throttled CPU — treat as order-of-magnitude;
  forward xRT varied 1–30× run to run): inverse 0.02–0.18× realtime,
  clone+1 sample ≈ 13 µs. Arithmetic: ~7 trials × (clone ~12 µs +
  9 forwards) ≈ 120 µs/sample vs 20.8 µs period ⇒ ~0.17× RT. **Clone
  copies topology+heap, not just state — that is the blocker.**
- Path to realtime: state-only snapshot/restore API in pedalkernel-rt
  (capacitor/inductor/NR state, est. 100s of bytes, sub-µs memcpy),
  warm-started Jacobian (cut trials 7→3–4), reuse lookahead sims.
  Then ≈4 × (0.1 + 9×0.6 µs) ≈ 22 µs/sample — borderline 1× on this
  CPU class, comfortable on Studio. Not proven; that's the next lane.

## Model mismatch / hardware viability

RAT C4 +42% mismatch: null 22.8 dB vs 22.3 matched — regularization
contains it; larger λ monotonically helped mismatch cases. Knob
misread 0.05: 18.1 dB. So for a RAT-class device with a model at
current qual quality, expected hardware null ≈ **15–22 dB on pluck-like
material at −60 dBFS noise**, degrading with gain and HF content.
SOOT hardware loopback is **not** viable until the SOOT model/operating
point issue is resolved — inverse would mostly recover observer drift.
NGSpice forward cross-check: not run — no ngspice binary in sandbox;
synthetic ground truth is PedalKernel-forward, so matched-model nulls
are an upper bound. Mismatch rows are the honest hardware proxy.

## Next step (exact)

1. pedalkernel-rt state snapshot/restore API + observer as a real
   module (not example), trials ≤4, re-benchmark on Studio/bob.
2. Hardware loopback via 18i20 insert: RAT (or RAT-class) first,
   DI split recorded as ground truth, knob positions photographed/
   measured, level calibration tone, −60 dBFS noise floor verified,
   recover and null against DI. Prerequisites: snapshot API (1),
   calibrated I/O levels, known knob settings.
3. SOOT: resolve diode-shunt operating point with qual lane first;
   re-run this spike (one command) as the gate.

## Reproduce

```
cargo run --release -p pedalkernel --no-default-features \
  --features std,build-cache,gummel-poon --example inverse_observer
```
48 kHz, 0.5 s signals (pluck peak 0.101, sweep 0.150, burst 0.372),
0.25 s silence warmup both sides, noise = RMS dBFS. Builds were local
sandbox cargo (labelled); bob/boat not used — no bob recipe in repo,
spike iteration needed local builds. ~9 min wall for full matrix on
throttled sandbox CPU, mostly compile-per-case + clone trials.
