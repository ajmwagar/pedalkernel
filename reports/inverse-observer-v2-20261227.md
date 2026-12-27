# PedalKernel inverse observer v2 — report (2026-12-27)

Branch `feat/inverse-observer-v2` off `spike/inverse-observer`
(`bcc474c`, based on main `f03b2b14`). PR #231
(`qual/golden-gap-closure`) is open and unmerged; this branch does not
depend on it. Rebase point if #231 lands: `spike/inverse-observer`
onto new main, then this branch — expected conflicts only in
`pedalkernel-rt/src/stage.rs`/`processor.rs` if #231 touched the same
regions (it touched processor/stage/tree for Blues/opamp/SOOT fixes;
snapshot code is appended at end of `stage.rs`, manual `Clone` in
`processor.rs`).

## What shipped

1. **State snapshot/restore API** (`pedalkernel-rt/src/snapshot.rs`):
   `CompiledPedal::state_snapshot()`, `capture_state_into(&mut snap)`
   (reused buffer, allocation-free in flat mode),
   `restore_state(&snap)`, `snapshot_mode()`. Flat capture of dynamic
   state only: reactive one-port states + wave caches, DynNode adaptor
   waves, IIR/state-space histories and matrices, NR warm-starts and
   frozen-Jacobian caches, oversampler filter state, op-amp GBW/slew
   state, pot smoothers/positions, DC blockers, node/port registers.
   Coverage: Wdf/MultiNl/Iir/StateSpace/BlackFeedback stages with
   diode/zener/JFET/op-amp/explicit/passive roots. Anything else
   (push-pull, modulation, BBD/delay/spring, thermal, sidechains,
   subcircuits, Blockwise/KMethod, triode/pentode/BJT/OTA roots,
   photocoupler/JFET-VR/JA/tape leaves, …) falls back to whole-pedal
   clone, labelled via `SnapshotMode::CloneFallback` — correct, slow,
   never silently wrong. Metering/diag are not captured (trials advance
   meters; audio equivalence unaffected).
   Restore-after-perturbation is **bit-identical** to uninterrupted
   continuation on RAT and SOOT topologies (regression test).
2. **Observer module** (`pedalkernel-rt/src/inverse.rs`):
   `InverseObserver::new(model, InverseConfig)`, `warm_up_silence()`,
   streaming `push_output(y) -> Option<InverseEstimate>` /
   `push_block()`, per-sample `confidence`/`identifiable`/`jacobian`/
   `residual`/`trials`, cumulative `stats()`. Delayed secant with
   warm Jacobian, Tikhonov prior, slope/step/window clamps.
   Defaults tuned in v2 measurements: lookahead 6 (0.125 ms @48 kHz),
   max_trials 2, λ=0.3.
3. **Diag feature fixed**: `CompiledPedal` manual `Clone` (diag ring
   not duplicated — single-producer handle). `cargo check -p
   pedalkernel-rt --features diag` and `--features serde` pass; the
   spike's diag caveat is closed.
4. **RAT loopback prep**: `reports/inverse-loopback-prep.md` +
   `tools/inverse-loopback/analyze.py` (stdlib-only analysis shim,
   self-test passing). Prep only; no hardware touched.

## Numbers (synthetic, pluck, 48 kHz)

Machine: sandbox, AMD EPYC 9D25 shared/throttled CPU (4 vCPU visible),
release build, local cargo — no bob recipe exists in-repo, Studio not
touched. Treat ×RT as order-of-magnitude; forward ×RT varied run to
run in the spike for the same reason.

Snapshot micro-benchmarks:

| pedal | mode | scalars | flat bytes | capture | restore | forward | clone (spike path) |
|---|---|---|---|---|---|---|---|
| RAT | Flat | 243 | 1944 B | ~0.5 µs | ~0.4–0.7 µs | ~0.7–0.8 µs/sample | ~8–13 µs |
| SOOT | Flat | 360 | 2880 B | ~0.6 µs | ~0.6 µs | ~1.3–1.8 µs/sample | ~41–51 µs |

Inverse null vs spike (lookahead 6, 2 trials/sample):

| case | spike null | v2 null | v2 µs/sample | v2 ×RT |
|---|---|---|---|---|
| RAT dist 0.2 clean | 25.8 dB | 33.5 dB | ~12.5 | ~1.7× |
| RAT dist 0.5 clean | 23.7 dB | 31.3 dB | ~12.5 | ~1.7× |
| RAT dist 1.0 clean | 17.5 dB | 21.0 dB | ~16.5 | ~1.3× |
| RAT dist 0.5, −60 dBFS | 22.3 dB | 25.7 dB | ~13.8 | ~1.5× |
| RAT dist 1.0, −60 dBFS | 16.2 dB | 18.7 dB | ~25 (noisy run) | ~0.8× |
| RAT C4 +42% mismatch, −60 | 22.8 dB | ≥20 asserted, ~24 measured at la8/3trials | — | — |
| RAT knob misread, −60 | 18.1 dB | ≥16 asserted, ~18 measured at la8/3trials | — | — |
| SOOT dist 0.5, −60 | fail | fail, flagged: mean conf 0.27, 79% low-Jacobian | — | — |

Why v2 beats the spike on null, not just speed: lookahead 8→6
shortens the future-input extrapolation (the spike's stated limit),
and the warm Jacobian spends both trials on correction instead of
re-probing. Trials ablation at lookahead 8/dist 0.5/−60 dBFS:
2 trials 23.8 dB @1.3×RT, 3 trials 24.1 @0.9×, 4 trials 22.8,
8 trials 22.8 — extra trials overfit the extrapolation, they do not
help. Cost breakdown at defaults (RAT): capture ~0.5 µs +
2×(restore ~0.5 + 7 forwards ×~0.75) + commit ~0.75 ≈ 12.5 µs/sample
vs 20.8 µs period. Forward steps inside trials are now the dominant
cost; snapshot/restore is ~8% of budget, clone was ~65%.

Realtime verdict: **≥1×RT for RAT-class at 48 kHz at defaults in
uncontended sandbox runs** (1.3–1.7×; dist 1.0/noise dipped to ~0.8×
in one run, and a later run under heavy multi-lane CPU contention
measured 0.45× — sandbox timing variance is large, hence the cost
breakdown above as the durable claim). Comfortable headroom expected
on Studio; not measured there (live session not touched). SOOT inverse remains ~0.4–0.5×RT and unidentifiable —
out of scope until the qual architecture call.

## Regression tests

`pedalkernel/tests/inverse_observer.rs`: snapshot bit-identical
restore (RAT+SOOT), RAT null ≥ spike at dist 0.2/0.5/1.0, noise and
mismatch/knob cases, SOOT low-confidence flagging, latency queue.
Benchmark/table: `pedalkernel/examples/inverse_bench.rs`.

## Remaining blockers, ranked

1. Hardware truth: synthetic matched-model nulls are an upper bound.
   RAT loopback (prep done) is the next gate; expected 15–22 dB was
   the spike estimate, v2 synthetic suggests re-baselining after the
   first capture rather than promising a number.
2. SOOT identifiability: diode-shunt operating point, owned by the
   qual lane / Avery's architecture call on PR #231. Observer flags
   it honestly in the meantime.
3. Snapshot coverage: clone fallback for modulation/delay/tube/BJT
   topologies. Flat-capture those families only when a device in
   them becomes an inverse target.
4. Studio/bob benchmark for a non-throttled ×RT number; no bob recipe
   in repo, Studio session untouched per standing rule.
5. Sweep/burst (HF-rich) recovery was 1–7 dB in the spike and was
   not re-measured in v2; future-input prediction remains the limit
   there. Chords/HF takes are in the loopback plan as stress cases.
