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

## 2026-10-19 source-bound diagnosis

`kick_body_diagnose` can now render the current private `.pedal` source live
at 384 kHz with the golden's exact one-sample trigger. That replay matches
the committed PK trace in every reported window. Its approximately 585 ms
tail is therefore current engine behavior, not a stale cached trace.

The private circuit's detected bridged-T path does not solve its complete
network. `pedalkernel-rt/src/stage.rs` replaces the network with a cookbook
bandpass IIR. With the current component values, its calculated critical
resistance is 1.08 MΩ and feedback resistance is 470 kΩ. Because feedback
is below the threshold, `IirState::recompute` selects a **fixed Q=100**.
The Decay shunt is excluded from the IIR poles. This explains both the
approximately Q=99 measured PK tail and why Decay-position experiments
changed level without changing the fitted time constant.

A local ngspice transient of the private source's zero-centered linear
op-amp/R/C topology produced no sustained oscillation after the impulse.
At an ideal op-amp's virtual inverting node, C1 is shunted to AC ground and
the node equation gives `Vout = -(R_fb/R1) × Vmid`; the remaining midpoint
network has only C2 as an active low-frequency state. A 54 Hz two-pole ring
cannot be inferred from those wired components alone.
This is an inference about that simplified circuit, not a claim about a
TR-808 or the separately published Eurorack model. The latter now has a
different, source-derived feedback buffer and its own topology-matched SPICE
comparison. The old Q=30 state-space golden is a chosen behavioral target,
not a topology-matched oracle for the private source.

For a source-bound 500 ms benchmark, the public Eurorack model's separate
U1/U2 SPICE deck now checks a normalized 300–450 ms tail against 30–70 ms.
At VR6=0.5 the PK/SPICE ratios are 0.119/0.112; at VR6=1.0 they are
0.614/0.546. Those comparisons pass a factor-of-two envelope gate, but
they do not validate the private voice or its waveform/attack path.

As a result, lowering the NRMSE by changing R/C values alone would calibrate
one artificial IIR against another. Leave the production `.pedal`, both
goldens, and other drum voices unchanged until the private voice can use a
source-derived topology or an explicitly labeled behavioral resonator with
a measured damping control. The diagnostic accepts a source path for local
replay without copying private circuit text into the public repository:

```sh
cd pedalkernel-validate
cargo run -p pedalkernel-validate --example kick_body_diagnose -- \
  ../../pedalkernel-pro/crates/drummerboy/drummerboy-core/pedals/808_kick.pedal
```

## 2026-10-19 selectable circuit voice and Tune check

DrummerBoy now embeds the public U1/U2 source as a separate selectable voice,
`VOICE_KICK_808_CIRCUIT` (catalog index 20). The legacy kick remains index 0
and the default. The circuit voice uses a 1 ms trigger and starts at Decay 0.5;
its normalized 300–450 ms / 30–70 ms tail is 0.116 at Decay 0.5 and 0.597 at
Decay 1.0. This is close to direct public-source replays of 0.119 and 0.614.

For Eurorack tuning, the public source now splits the documented 47 kΩ R165
shunt into 10 kΩ fixed plus a 74 kΩ rheostat. At Tune 0.5 the shunt retains
the original 47 kΩ value. The adjustable range is an adaptation, not a claim
about the TR-808 hardware. At Decay 0.5, the direct PedalKernel and
topology-matched ngspice body both measure 65.5 Hz at Tune 0.15 and 40.5 Hz
at Tune 0.85; normalized 300–450 ms tails are 0.138/0.113 and 0.113/0.114
(PK/SPICE), respectively. The existing Decay sweep remains unchanged at
Tune 0.5. DrummerBoy reverses the raw rheostat position so its Tune knob moves
pitch upward clockwise; its measured body moves from 40.6 to 65.4 Hz over
the tested 0.15–0.85 knob span.

DrummerBoy Character now drives the circuit's Tone network. The measured
0–30 ms waveform difference across its range is about 7% relative to the
open setting; perceptual strength and hardware parity are not established.
The source still omits Q43's trigger-clocked pitch jump, so DrummerBoy's
pitch-sweep amount does not create that behavior for the new circuit voice.
Product default migration remains open in `pedalkernel-pd15` pending wider
regression and listening qualification.
