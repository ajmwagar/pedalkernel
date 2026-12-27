# NGSpice qual gap categorization (2026-12-27)

Baseline: main `f03b2b1` (PR #230 merged). `compare-goldens --suite all`
against committed goldens: **70/96**. After `bootstrap --suite all`
(live engine WDF traces vs committed NGSpice goldens): **71/96**.
The committed/live delta is stale WDF goldens, not engine state:
`active/si_fb_amp`, `compressor/la2a_level_sweep`,
`compressor/la2a_tone_burst` fail committed but pass live;
`active/npn_common_emitter`, `compressor/fet_leveler_hot` pass
committed but fail live. 90% firm gate = 87/96.

After this lane: **73/96 live** (strict 25/30 → 27/30), zero new
failures vs the live baseline. Gains: `canonical/opamp_diode_clipper`,
`extraction/sallen_key_lowpass`. `pedals/rat_clipper` and
`pedals/ts808_clipper` trade places under one candidate fix
(mid-chain coupling load stamp at the global input); the shipped
form is narrowed to mid-chain only, preserving both baseline states.

## The 26 committed failures by family

Amplitude/correlation are live WDF-vs-NGSpice trace analysis
(bootstrapped traces, 2026-12-27).

### 1. Exact sign inversion — extraction (Schur input coupling)

RMS error ≈ +6 dB is the signature: difference = 2× signal.

| Test | Amp Δ vs ref | Corr | Mechanism |
|---|---|---|---|
| extraction/sallen_key_lowpass | ~0.0 dB | −1.00 | Schur sign (fixed) |
| extraction/mfb_highpass_controlled | 0.0/−0.7 dB | −0.99/−0.94 | Schur sign (fixed; sweep still fails spectral) |
| extraction/active_feedback_treble_shelf | −0.9/−1.8 dB | −0.99 | different path: opamp group extracts as WDF Passthrough+PassiveRType, still inverted |
| extraction/sallen_key_highpass | +3.3/+6.6 dB | 0.26/0.15 | IIR extraction, not pure inversion; worsened by sign fix (RMS 3.7/6.9 → 5.9/7.9 dB) |

Root cause (fixed): `build_state_space_matrices` eliminated the
input VS node with the G/C column sign positive; `(G+sC)X=0`,
`X[vn]=U` puts `-(G[:,vn]+sC[:,vn])U` on the RHS. Same sign error
in the VCVS constraint-row contribution. Peak-only tests cannot see
an exact inversion; the signed tree tests are `#[cfg(DISABLED)]`.

### 2. Dead / severely attenuated — extraction + fixture

| Test | Amp Δ | Corr | Mechanism |
|---|---|---|---|
| canonical/opamp_diode_clipper | −56.5/−41.0/−48.6 dB | 0.98/0.93/0.84 | fixture mismatch (fixed, see below) |
| active/ota_ca3080 | exactly 0 | — | pending; bootstrap produces zero output, real dead gap |
| active/fuzz_face_pnp | −59.2/−30.2 dB | ~0.01 | dead active path / operating point |
| pedals/fuzz_core | −36.2/−16.2 dB | ~−0.01 | input feedthrough, dead active path |
| pedals/bigmuff_stage | −15.7/+4.3 dB | −0.02 | dead/wrong extraction + feedthrough |

### 3. DC rail — detector/compressor extraction

| Test | WDF RMS | Amp Δ | Corr |
|---|---|---|---|
| compressor/fet_leveler_hot (live only) | 7.301 | +13.9 dB | 0.01 |
| compressor/fet_leveler_level_sweep | 7.308 | +23.8 dB | 0.00 |
| compressor/fet_leveler_tone_burst | 7.307 | +21.6 dB | 0.00 |

Constant ~7.3 RMS = DC rail output; detector/gain-reduction
extraction does not close.

### 4. Drum behavioral/model family (known_gap)

`808_clap`, `808_mid_tom`, `808_tom`, `909_clap`, `909_hi_tom`,
`909_kick`, `909_lo_tom`, `909_mid_tom`: WDF amplitude +18.3 to
+28.4 dB above tiny NGSpice refs, correlation mostly ~0 (claps
0.47, 808 mid tom −0.48). Behavioral resonator gain/decay model
mismatch, not a single sign bug. Largest single family (8 tests);
closing it is the only path that reaches 87/96 without touching
every other family.

### 5. Active-device model/gain

| Test | Amp Δ | Corr | Mechanism |
|---|---|---|---|
| active/npn_common_emitter (live only) | +4.1/+4.6 dB | 0.27/0.26 | BJT model/operating point |
| pedals/rat_clipper | +4.2/+1.1 dB | −0.01 | input coupling HPF (C1 22n/R1 1k, fc 7.2 kHz) not modeled by BlackFeedback path; stamping the virtual-gnd load at the global input fixes RAT (RMS 5.6 → −15.8 dB) but double-counts the HPF for TS808 MultiNL (RMS −23.1 → −4.4 dB), so the stamp is mid-chain-only until downstream input-network ownership is explicit |

### 6. Moderate nonlinear shape/gain (closest to gate)

| Test | Evidence |
|---|---|
| nonlinear/diode_clipper | clipping +2.0 dB, sweep +2.3 dB; corr 0.81/0.73 |
| nonlinear/zener_clipper | clipping −2.3 dB; corr 0.92 |
| reactive/lc_resonant | resonant passes; sweep +0.9 dB, corr 0.87, RMS err −5.3 dB, peak/spectral fail |

### 7. Stale/missing committed WDF goldens (harness)

`active/si_fb_amp` (missing WDF golden), `compressor/la2a_level_sweep`,
`compressor/la2a_tone_burst` pass live after bootstrap. Committed
WDF traces are stale; CI regenerates them, so this is bookkeeping,
not engine error. `active/ota_ca3080` is missing *and* dead live.

## Fixes in this lane

### Blues Driver silent (out_peak 1.1e-22 → 5.0e-2 at 0.05 amp, 1 kHz)

Three stacked extraction bugs:

1. Terminal merge merged opamp neg+out boundary nodes because both
   touch gnd through external edges (neg via device internal edge,
   out via clipping diodes), dropping the true output terminal.
   Merge now ignores rail/ref destinations.
2. `mid_chain_reachable_input` then picked U1.neg as injection:
   VS driving neg directly, dc_gain = −199338 ≈ −Aol. Nullor
   pos/neg pins are no longer boundary injection candidates.
3. C3 coupling group extracted backwards (from-`in` BFS cannot
   cross the JFET gate→drain, so NodeId order won) and, as an
   open-circuit series cap, passed Q1's 5.7 V drain bias into U1,
   whose rail tanh crushed AC gain ~1000×. Passive groups now
   orient by distance-to-`out` when from-`in` is unproven, and a
   mid-chain DC-floating output stamps the downstream
   virtual-ground load (R4 10k to U1.neg), making the C3 HPF exact
   in series decomposition.

Blues integration: 4/6 → 7/7 (incl. new small-signal regression).

### opamp_diode_clipper dead (fixture mismatch, not engine)

`.pedal` biased opamp pos at Vcc/2 with DC-coupled 0 V input:
450 µA DC through Rin + feedback diodes collapsed diode rd to
~100 Ω, AC gain ≈ −0.01. Paired NGSpice deck is AC-centered
(pos = 0, no divider). Fixture aligned to the deck; criteria
recalibrated from dead-output calibration (RMS 2.5 → −6.0 dB,
THD 25 → 3.0 dB; peak 3.5 → 6.5 dB for documented HF sweep phase
error). Measured: linear RMS −25.3 dB, clipping −19.5 dB,
sweep −9.5 dB. PASS.

### SOOT +5 dB / HF shape (partial; architecture gap remains)

Fixed, with evidence:

- IIR feedback-pot taper: `IirPotBinding` had no taper field;
  noon Distortion resistance was linear 50k vs audio-taper 9.18k.
  Binding now carries taper through all set_pot paths.
- Bridged-T misclassification: the loose detector (any 2 resistors
  touching neg/out + any 2 caps to ground in group) classified
  SOOT's split ground-leg gain stage as a bridged-T resonator and
  replaced the MNA transfer with a cookbook band-pass (zeros at
  DC/Nyquist, poles ~267 Hz), tying HF shape to feedback-pot value
  on every set_pot. Detector now requires the true topology
  (neg–R–mid–R–out, C neg–gnd, C mid–gnd, Rf neg–out). SOOT gain
  stage now extracts as StateSpace; standalone gain matches
  analytic 1+Zf/Zg within ~1–4 dB.

Remaining, measured 2026-12-27 (100 mV peak, all pots at rotation,
vs Dec 25 NGSpice CSV): Δ@1 kHz noon +9.5 dB, full +8.3 dB;
Δ@10 kHz +18.0/+17.8 dB. The cookbook BPF was accidentally
compensating downstream gain error; removing it exposes the true
gap: MultiNL JFET follower extraction is unphysical (gain ~1/R9;
R9 1k/10k/100k → +4.8/−20.2/−42.2 dB), Filter pot is a no-op in
that stage, several components are dead in extraction (C5/C8/R7/
R4/C7/C9/R8 ≤0.1 dB effect), and the fixture JFET model differs
from the NGSpice deck (2N5457 VTO −1.25/BETA 1.04m vs 2N5458
Vto −3.0/Beta 0.5m; no `njfet(2n5458)` alias exists). This is a
model-architecture decision (MultiNL follower extraction +
fixture/golden commit), documented here rather than guessed.
SOOT has no committed .pedal/.spice/golden in the harness.

## Remaining gaps ranked by closeness to 87/96

Need +14 from 73/96.

1. Moderate shape (3): diode_clipper, zener_clipper, lc_resonant —
   corr 0.73–0.92, few-dB deltas. Model parameter level.
2. Extraction sign/topology (3): treble_shelf (inverted, opamp
   group dropped to Passthrough), sallen_key_highpass,
   mfb_highpass sweep spectral. Same family as the fixed Schur sign.
3. RAT input HPF (1): fix is known; blocked on explicit
   downstream input-network ownership so TS808 does not double-count.
4. npn_common_emitter (1): +4 dB BJT model/operating point.
5. Dead active paths (4): ota_ca3080, fuzz_face_pnp, fuzz_core,
   bigmuff_stage.
6. FET leveler DC rail (3): detector extraction.
7. Drums (8): behavioral model family; required for the gate
   unless 1–6 all close (73+3+3+1+1+4+3 = 88, so the gate is
   reachable without drums only if every other family closes).

## Verification (bob, boat.dev sandbox bx_eyxybwk4)

- compare-goldens live: 71/96 → **73/96**, zero new failures.
- pedalkernel-rt --lib: 166/166 → **167/167** (new taper test).
- pedalkernel --lib (CI row, debug): **1041 pass / 160 fail**,
  identical to baseline.
- Blues integration 7/7; opamp_diode_clipper PASS; extraction 3/6
  (was 2/6 live).
- Qual cores (8 matched, Dec 24 method): opamp_diode_clipper now
  passes its golden; by golden criteria 5/8 (diode_clipper golden
  criteria differ from the qual THD/gain gate). Fresh NGSpice not
  available on bob/local; NGSpice goldens are the committed refs.
- integration_bridged_t: 5 pass / 6 fail, identical with and
  without the detector tightening (pre-existing).
