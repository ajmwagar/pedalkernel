# 808 kick body: measured PK/SPICE gap

This check covers the `.pedal` resonator body only. The DrummerBoy voice adds
pitch sweep and click outside that circuit. The ngspice deck is a **behavioral
state-space reference** set to 56 Hz and Q = 30; it is not a transistor-level
TR-808 schematic or a hardware recording. Agreement with it would establish
parity for this comparison scope, not hardware authenticity.

The committed 500 ms PK and SPICE traces use the same 2 ms trigger, 384 kHz
rate, and untrimmed time origin. Run the analysis from `pedalkernel-validate`:

```sh
cargo run -p pedalkernel-validate --example kick_body_diagnose
```

The example reports positive zero-crossing frequency in each 100 ms window
and fits a line to the logarithm of the five window RMS values to estimate
the amplitude decay time constant. Its synthetic-signal test checks that
amplitude scaling does not change the fitted decay.

| 2026-10-19 measurement | PK | Behavioral SPICE |
| --- | ---: | ---: |
| Body frequency | 53.914 Hz | 55.992 Hz |
| Fitted amplitude decay time | 585.05 ms | 169.70 ms |
| Q inferred as π × frequency × time | 99.1 | 29.9 |

PK/SPICE NRMSE is +3.6120 dB over 0–500 ms and +4.9589 dB over the
100–500 ms tail. The PK/SPICE RMS ratio rises from 0.574 in the first 100 ms
to 3.060 in the last 100 ms. The 2.078 Hz frequency difference also causes
phase drift, so a single waveform error cannot isolate the damping fault.

Temporary `.pedal` copies, with the committed source and goldens untouched,
tested the likely component levers:

| Variant | PK frequency | PK decay time | Tail NRMSE | Interpretation |
| --- | ---: | ---: | ---: | --- |
| Both timing resistors 360k → 345k | 56.258 Hz | 571.18 ms | +2.4233 dB | Pitch moves toward reference; decay remains long. |
| Same timing change, feedback 470k → 220k | 56.258 Hz | 571.18 ms | Lower waveform error | Output becomes quieter; damping is unchanged. |
| Decay control at 0.25, 0.5, or 0.75 | 53.914 Hz | Approximately unchanged | No durable improvement | The control changes level more than this fitted decay. |

The feedback experiment must not be mistaken for a fidelity fix: its fitted
decay stays 3.4 times longer than the reference. The next investigation is
the resonator's closed-loop damping and Decay-control transfer, with a
topology-matched ngspice model or hardware trace before altering the
production component values. Keep frequency, decay, and amplitude checks
separate; then re-run the 100 ms and 500 ms goldens and the other drum voices.
