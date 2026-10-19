# Three-way learned-audio check

The validation owner keeps the SPICE and PedalKernel traces under
`golden/<suite>/<test>/`. A learned surrogate should be evaluated on the
**same stimulus, controls, sample rate, initial state, and time origin** as
both references. Export its mono output as a one-dimensional float64 `.npy`
file; the `triangulate` command compares all three pairs with the shared
validation metrics. It rejects unequal frame counts, nonfinite samples, and
silent PK/SPICE references. The command scores the untrimmed traces; the
older `compare-goldens` command may apply a suite-specific warmup trim and
an audio-band spectral cap, so its numbers are not always identical.

```sh
cd pedalkernel-validate
../target/debug/pedalkernel-validate triangulate \
  --suite pedals --test ts808_clipper --signal clipping \
  --pk /path/to/current-pk-clipping.npy \
  --student /path/to/ts808-student-clipping.npy --fundamental-hz 1000
../target/debug/pedalkernel-validate triangulate \
  --suite drums --test 808_kick --signal trigger \
  --pk /path/to/current-pk-trigger.npy \
  --student /path/to/kick-student-trigger.npy
../target/debug/pedalkernel-validate triangulate \
  --suite drums --test 808_kick_decay --signal trigger_500ms \
  --student /path/to/kick-body-student-500ms.npy \
  --window-start-ms 100 --window-end-ms 500
```

The three questions are distinct. `pk_vs_spice` bounds teacher fidelity for
the tested circuit and stimulus. `student_vs_pk` measures distillation.
`student_vs_spice` measures whether distillation improved or worsened the
external-reference gap. A zero student/PK error alone cannot certify a pedal
or drum voice. The gated spectral metric is a diagnostic: **zero may mean no
bins qualified**, especially for a weak or short transient. Use NRMSE and
peak error as the primary numbers, then inspect frequency and decay behavior.

On 2026-10-19, live PK runs were compared with the committed ngspice reference
at 384 kHz. For TS-808, the shipped K-table and direct NR paths produced
byte-identical waveforms. The “student” file in this smoke test was deliberately
the exact live PK trace to prove that the command preserves teacher error;
these are **not learned-model results**.

| Target | PK vs SPICE NRMSE | Student vs PK | Student vs SPICE |
| --- | ---: | ---: | ---: |
| TS-808 clipper, 0.5 V / 1 kHz sine | −18.6171 dB | −∞ dB | −18.6171 dB |
| 808 kick body, 0–100 ms | +2.8278 dB | −∞ dB | +2.8278 dB |
| 808 kick body, 0–500 ms | +3.6120 dB | −∞ dB | +3.6120 dB |
| 808 kick body, 100–500 ms | +4.9589 dB | −∞ dB | +4.9589 dB |

The WDF goldens had been stale: before refreshing them, the same comparison
gave +7.5808 dB and +17.8566 dB. They have now been regenerated from current
PK, and the TS-808 validation thresholds have been tightened to the measured
behavior. The kick SPICE deck is a behavioral resonator-body model;
DrummerBoy also applies pitch sweep, click, and other DSP outside the `.pedal`
circuit. The new 500 ms body trace exposes a larger tail error than the old
100 ms check. A full-voice BD comparison still needs a scope-matched SPICE
reference or a hardware recording. Neither target yet has a measured
student/PK/SPICE result.

For reproducibility, retain the exact three trace files, test label, rate,
control settings, circuit/deck revision, and hashes with each experiment.
Generate training and held-out stimuli separately; run this command only on
held-out traces after a model is frozen. The manual runbook is: render PK,
render SPICE with the same input, render the frozen student, check lengths and
alignment, run `triangulate`, and inspect the three errors plus the waveforms.
