# Inverse-observer v2 — hardware loopback prep (RAT, Focusrite 18i20)

Prep only. **No hardware has been touched and Muse ran no physical steps.**
Every physical action below is Avery's, named as his. This doc is the plan
for his ~15-minute capture session once the parallel lane's snapshot API +
observer module land. Synthetic basis:
`reports/inverse-observer-spike-20261226.md` (branch
`feat/inverse-observer-v2` off `spike/inverse-observer` `bcc474c`).

What we're proving: given only the recorded wet output `y` of a real RAT,
the delayed-secant observer (recover `x(t)` from `y(t+8)`, 8 samples =
0.17 ms at 48 kHz) reconstructs the guitar input `x` well enough to null
against a simultaneously recorded DI ground truth at **15–22 dB on
pluck-like material** (synthetic matched-model: 25.8 / 23.7 / 17.5 dB at
Distortion 0.2 / 0.5 / 1.0; 22.3 dB at dist 0.5 with −60 dBFSrms noise;
mismatch/knob-misread proxies 18–23 dB). Chords and HF-rich material are
stress cases, not the headline: synthetic sweep/burst nulled only 1–7 dB.

Model reference: `pedalkernel/examples/pedals/distortion/proco_rat.pedal`
(1988 Whiteface reference, LM308, 1 MΩ input, inverting gain stage).
Spike settings: **Filter 0.7, Volume 0.6 fixed; Distortion swept
0.2 / 0.5 / 1.0.** Model signal units are volts at the pedal jacks
(spike pluck: peak 0.101 V, RMS 0.0412 V). Everything in §3 exists to make
recorded samples convertible to those volts.

---

## 1. Wiring / channel plan (DI split = ground truth)

This is a parallel capture, not a DAW insert loop: the DI split records
what actually arrived at the pedal input, the second channel records what
came out, same converter clock, so sample alignment is exact by
construction (expect DI↔wet lag of a handful of samples; the analysis
tool flags anything larger as a routing/export error).

```
guitar ──TS──► DI / splitter input
                  ├─ DI balanced XLR out ──XLR──► 18i20 input 1   (DRY, ground truth)
                  └─ thru (unbalanced TS) ──► RAT in
                                                RAT out ──TS──► 18i20 input 2 (WET)
```

Channel settings (Avery sets these in Focusrite Control / on the panel):

| | Ch 1 — DI (dry) | Ch 2 — RAT out (wet) |
|---|---|---|
| Connector | XLR (balanced DI out) | TS into front combo jack |
| Input type | Mic (it's a mic-level DI output) | **Line — INST/instrument OFF** |
| Phantom 48V | OFF unless the DI is active and needs it (see safety) | **OFF, always** |
| Pad | Off unless clipping | Off unless clipping |
| Gain | Set once in §3, then do not touch | Set once in §3, then do not touch |

If inputs 1–2 are occupied, any two inputs work, but the wet channel must
be a line input (front combo with INST off, or a rear line input) and the
DI channel a mic input. Record both as one stereo track or two mono
tracks starting at the same sample — never two separate passes.

### Impedance / loading caveats (these change the thing being measured)

- **The guitar sees the parallel load** of the DI input and the RAT input
  (1 MΩ per the model). A passive DI's input impedance can be much lower
  than 1 MΩ (transformer DI, often ~50–140 kΩ depending on source), which
  loads the pickup, dulls HF, and lowers level vs. guitar→RAT alone. That
  does **not** invalidate the experiment — the DI records the actual
  voltage at the splitter node, which is exactly what the RAT received —
  but it means the recovered `x` is "voltage at the RAT input with this
  splitter attached," not "guitar into RAT alone." Note the DI model in
  the session notes so nobody over-claims later.
- **Preferred splitter, in order:** (1) active buffered splitter / active
  DI with a true buffered thru (pickup sees ~1 MΩ, thru is driven);
  (2) passive DI with high input impedance; (3) a plain Y-cable / ABY in
  Y mode — works, guitar sees RAT 1 MΩ ∥ 18i20 instrument input (~1 MΩ),
  but then the "DI" channel is an instrument input, not a balanced DI,
  and ground-loop hum risk rises. If a Y-cable is what's available, say
  so in the notes; the math still works, the noise floor may not.
- **Cable capacitance:** keep guitar→splitter and thru→RAT cables short
  (≤ ~3 m total before the RAT). Pickup + cable capacitance is part of
  the source; long cable moves the resonant peak and the DI truthfully
  records the result, but there's no reason to add HF loss the observer
  then has to explain.
- **Ground lift:** start with the DI ground lift **engaged** if there's
  hum, disengaged if there isn't; whichever is quieter wins, and record
  which. Hum at 60/120 Hz lands in the 50–250 Hz band and directly eats
  the deepest part of the expected null (spike band error −30 dB there).
- **Polarity:** the RAT gain stage inverts, so wet vs. DI correlation
  will be **negative** — expected, not a fault. A passive DI transformer
  may also invert the DI channel. What matters is DI vs. *recovered*:
  if that correlation is negative, something flipped sign (DI wiring or
  observer) and the null is meaningless until fixed. The analysis tool
  aligns on |correlation| precisely so inversion surfaces instead of
  hiding as a half-period lag shift.
- **Levels:** RAT output at Volume 0.6 is a healthy line-ish level
  (spike `y_peak` ≈ 0.17–0.24 V at the jack for a 0.1 V-peak pluck).
  Do not run it into an instrument input — INST off, line in. If the wet
  channel clips at minimum line gain, lower the RAT Volume and record
  the new measured position (§4) rather than padding with an unknown
  attenuator.

## 2. Safety

- **Phantom power:** never into the pedal output. Ch 2 phantom OFF before
  the TS cable goes in. On the 18i20 phantom is switched in groups on
  some generations — Avery confirms in Focusrite Control that enabling
  phantom for an active DI on ch 1 (if needed at all; a battery-powered
  active DI avoids the question) does not also energise ch 2. If it
  does, power the DI from battery or move channels until it doesn't.
- **Levels / monitoring:** monitor quietly or not at all; the wet channel
  at dist 1.0 into monitors at tracking volume is a hearing hazard and
  feedback into the guitar strings would contaminate the DI. Headphones
  low, or mute the monitor path and watch meters — nothing here needs
  to be heard to be captured.
- **Power:** one known 9 V source for the RAT (§4), no daisy-chain with
  other pedals during capture (shared-supply noise is a noise-floor
  variable we don't need).
- No hot-plugging the guitar into a live, monitored wet channel at
  volume; mute first, plug, then unmute.

## 3. Calibration: volts-per-full-scale, per channel

The observer consumes volts. Each channel needs one constant:

```
K = volts at the reference point corresponding to sample value 1.0
model_volts[i] = recorded_sample[i] * K
```

- `K_wet`: reference point = RAT output jack.
- `K_di`: reference point = **splitter node (RAT input)**, end-to-end
  through the DI — *not* volts at the XLR. A passive DI attenuates
  ~20 dB; calibrating at the XLR would bake that ratio in as an error
  and the "ground truth" would be ~10× too small. End-to-end injection
  at the DI input captures the ratio, the preamp gain, everything.

### Procedure (Avery, ~4 minutes, once gains are set)

Gains first: with the RAT at Filter 0.7 / Volume 0.6 / Distortion 0.5,
Avery plays his hardest pluck and sets ch 1 and ch 2 gains so peaks land
around **−12 to −6 dBFS** on both, no clipping, then **does not touch
either gain knob again for the whole session** (tape them if needed).
Hotter is better for the noise floor (§3.1) as long as the hardest
dist-1.0 chord take can't clip — check that take's level before
committing: if in doubt, −6 dBFS on the loudest thing he'll play.

Then, with gains frozen and the full chain connected exactly as for the
takes (RAT powered, thru connected — the RAT's input load is part of the
node):

1. Avery feeds a **1 kHz sine** into the DI input (guitar jack) from any
   source whose output he can measure: DAW tone out of an 18i20 line
   output, function generator, or phone tone app through a cable. Level:
   roughly guitar-like, **~100 mVrms at the node**.
2. Avery measures the actual AC voltage **at the DI input jack, while
   connected** (DMM on AC volts across tip/sleeve, or scope). Measuring
   at the node, under load, is what makes the generator's output
   impedance irrelevant. Record: `V_node_rms = ____ V`.
3. Record ~5 s of that tone on both channels (this is take
   `00_cal_tone`, §5). The RAT will distort a 100 mV 1 kHz tone at
   dist 0.5 — that's fine, the wet channel's calibration uses the
   *fundamental*… no: simpler and cleaner, Avery repeats the tone with
   the RAT **bypassed or replaced by a patch cable** (thru → ch 2
   directly) so ch 2 sees the same known sine undistorted, then
   reconnects the RAT. Two 5 s recordings, no spectral math.
   - `K_di  = V_node_rms / RMS_DI_samples` (RMS over the steady middle
     of the tone, in FS units).
   - `K_wet = V_node_rms / RMS_WET_samples` (same tone, patch-cable
     pass; the node voltage is the voltage ch 2's jack saw).
4. Sanity: a guitar pluck peak through `K_di` should come out in the
   0.05–0.5 V range, and wet peaks through `K_wet` around 0.1–0.5 V at
   Volume 0.6. If either is off by ~10×, a DI ratio or a pad got missed
   — stop and find it before recording takes.
5. Write `K_di`, `K_wet`, `V_node_rms`, both gain-knob positions
   (photograph the 18i20 front panel), sample rate, and DI model +
   ground-lift state into `session-notes.txt` beside the WAVs (§5).
   The analysis tool takes `--k-di` / `--k-wet` and reports volt-domain
   levels and noise from them.

Frequency caveat: single-tone calibration assumes both paths are flat.
A passive DI transformer can roll off LF (and saturate on loud low
notes) and HF; the 18i20 line/mic paths are flat for our purposes. If
the DI is passive, the 50–250 Hz band error is where DI non-flatness
will show up — interpret that band with the DI model in mind. An active
DI/splitter mostly removes this caveat.

### 3.1 Noise-floor verification (the −60 dBFS question, in volts)

The spike's noise figures are in **model units**: −60 dBFSrms noise added
to `y` means **1.0 mVrms at the pedal output** (10^(−60/20) = 0.001),
and at −40 dB (10 mVrms) the dist-0.5 null collapsed 23.7 → 9.3 dB.
So the criterion is not "−60 dBFS on the meter" — it depends on `K_wet`:

```
wet noise (mVrms at jack) = RMS_noise_samples * K_wet * 1000   ≤ ~1 mVrms target
```

e.g. if `K_wet = 5 V/FS`, the recorded floor must be ≤ −74 dBFSrms.
Recording hot (peaks −6 dBFS) is how this gets met: it shrinks `K_wet`.

Verification (Avery): guitar connected, volume knob on the guitar
**down** (or strings muted and guitar volume up — record which; volume
down measures the electronics, volume up includes pickup hum, and the
honest number for the experiment is the one present during takes, so
prefer muted-strings/volume-up), RAT on at dist 0.5, record 10 s of
"silence" (`01_noise_floor`). The analysis tool reports the floor in
dBFSrms and, given `--k-wet`, in mVrms against the 1 mV target. If it's
> ~2 mVrms, fix hum/grounding/gain before takes — every doubling of
noise costs null depth the spike already priced in.

## 4. Knob measurement protocol

Model controls are positions in [0, 1] (`Distortion`, `Filter`,
`Volume` in `proco_rat.pedal`); taper lives in the model's `pot()`, so
what we must report is **physical rotation fraction**, not resistance.

For each setting Avery uses:

1. Turn the knob fully CCW to its stop (that's 0.0), then rotate to the
   target. Approaching from the same direction every time removes
   backlash slop.
2. Target fractions: **Distortion 0.20 / 0.50 / 1.00** (1.00 = fully CW
   stop, exact by construction), **Filter 0.70, Volume 0.60** fixed for
   all takes. On a typical ~300° pot travel, 0.1 of travel ≈ 30° —
   clock-face estimates ("about 1 o'clock") are ±0.05 at best, and the
   spike priced a 0.05 Distortion misread at 22.3 → 18.1 dB. So:
3. **Photograph** the pedal top-down, camera square-on, all three
   pointers visible, for every distinct setting (3 photos: dist
   0.2/0.5/1.0). A strip of tape with a pen line across knob and
   enclosure makes the angle readable after the fact.
4. **Measure the angle** from the photo (protractor app / image tool):
   fraction = angle_from_CCW_stop / total_travel. Measure total travel
   once (photo at both stops). Record measured fractions to two decimals
   in `session-notes.txt` — the observer runs at the *measured*
   fractions, not the targets.
5. **Do not touch Filter/Volume between takes.** Only Distortion moves,
   and it returns via the CCW-stop approach each time.
6. **Supply voltage:** Avery measures DC volts at the RAT power jack
   **under load** (pedal on, LED lit) with a DMM and records it plus
   source type (battery / isolated PSU / daisy-chain). The model assumes
   its nominal rail; a sagging 8.2 V battery changes clipping headroom
   and slew behaviour and is exactly the kind of mismatch that should be
   a known number, not a surprise. Fresh battery or regulated 9 V
   preferred; either is fine if measured and written down.
7. Note the pedal's identity in the notes: exact model/variant (original
   RAT2, Whiteface reissue, clone — chip LM308 vs OP07 matters, it's the
   slew-rate heart of the model), any mods. "RAT-class" is enough to run
   the session, but the variant is what explains the result afterwards.

## 5. Capture checklist (Avery runs this, ~15 min)

Session settings, set once: **48 kHz** (model/spike rate — no resampling
anywhere in the chain), 24-bit WAV, no DAW processing/normalisation/
dither on export, both channels recorded simultaneously, gains frozen
after §3. Every take starts with ~1 s of silence before playing (observer
warmup + noise reference, mirroring the spike's 0.25 s warmup) and lets
the last note decay fully before stopping.

File naming: `rat-inverse-YYYYMMDD_<take>_di.wav` and `..._wet.wav`
(or one stereo file per take with DI=L, wet=R — say which in the notes).
Keep the raw takes; the observer output later becomes `..._rec.wav`.

| # | Take | Avery does | Why |
|---|---|---|---|
| 00 | `00_cal_tone` | §3 tone, both passes (RAT in / patch cable) | `K_di`, `K_wet` |
| 01 | `01_noise_floor` | 10 s silence, muted strings, dist 0.5 | §3.1 floor in mVrms |
| 02 | `02_pluck_dist02` | Distortion 0.2; single notes/plucks, let ring, ~20–30 s, a few registers | headline null, low gain |
| 03 | `03_pluck_dist05` | Distortion 0.5; same material as 02 as closely as possible | headline null, spike centre case |
| 04 | `04_pluck_dist10` | Distortion 1.0 (full CW); same material | headline null, max clipping |
| 05 | `05_chords_dist05` | Distortion 0.5; strummed chords, palm mutes, double-stops | stress: dense/HF material |
| 06 | `06_hf_dist05` | Distortion 0.5; high-register single notes, harmonics, pick attack emphasis | stress: HF band error |
| 07 | `07_pluck_dist05_repeat` | Repeat of 03 without touching anything | repeatability / drift check |

Order matters only in that 00–01 come first (if calibration or noise
fails, fix before spending takes) and knob photos (§4) happen at each
Distortion change. Between takes Avery checks: no clipping indicators,
both channels present, file actually written. If a take clips, redo it
at the same settings after lowering **only** if §3 is redone too —
changing gain invalidates `K` for that channel.

`session-notes.txt` (Avery fills in, template):

```
date / guitar / pickup position:
DI/splitter model, ground lift on/off, cable lengths:
18i20 inputs used, INST/phantom/pad states, gain photos taken y/n:
sample rate 48000, bit depth:
V_node_rms (cal tone):        K_di:          K_wet:
knobs measured (fraction): Distortion 0.2->___ 0.5->___ 1.0->1.00
                           Filter ___  Volume ___
knob photos: filenames
RAT variant/chip/mods:        supply: ___ V under load, source ___
noise floor take conditions (guitar vol up/down):
anything odd (hum, clipping, retakes):
```

## 6. Analysis (after capture; no hardware)

Tool: `tools/inverse-loopback/analyze.py` (stdlib-only Python,
analysis-only shim — WAV read, alignment, null/corr/band-error math; no
domain logic, no new dependencies. `hound` exists in the `pedalkernel`
crate, but a Rust binary would need a new target + Cargo edits owned by
the parallel lane; this needs neither.)

```
python3 tools/inverse-loopback/analyze.py --self-test
python3 tools/inverse-loopback/analyze.py \
    rat-inverse-YYYYMMDD_03_pluck_dist05_di.wav \
    rat-inverse-YYYYMMDD_03_pluck_dist05_wet.wav \
    rat-inverse-YYYYMMDD_03_pluck_dist05_rec.wav \
    --silence 0:1 --k-di <K_di> --k-wet <K_wet> --dist 0.5
```

It aligns by FFT cross-correlation (max |corr|, lag reported), and
reports RMS/peak (FS and volts), noise floor (dBFSrms and mVrms vs. the
1 mV spike reference), correlation, band error
50–250 / 250–1k / 1k–4k / 4k–12k dB, and the null against the synthetic
prediction table. **Headline null is raw** (alignment only, no gain
fit); a gain-fitted null is printed as a labelled diagnostic with its
fitted gain, since fitting can only deepen a null and quoting it alone
would inflate the result. DI↔wet is reported as a lag/level sanity check
only — the wet signal is not supposed to null against the DI; that
difference *is* the pedal. The recovery verdict is DI↔recovered.

Reading the result: pluck takes inside 15–22 dB = prediction confirmed.
Well above 22 dB = suspicious (check for DI leaking into the recovered
path or a gain-fit being quoted). Well below 15 dB on plucks = check, in
order: noise floor in mV (§3.1), knob fractions actually fed to the
observer (§4), `K` constants (§3), polarity (negative DI↔recovered
corr), supply voltage, RAT variant vs. Whiteface model. Chord/HF takes
nulling at 1–10 dB is the expected stress behaviour, not a failure.

## 7. Assumptions needing Avery's confirmation

1. **Splitter/DI availability:** does Avery have an active DI or
   buffered splitter, a passive DI (which model?), or only a Y-cable?
   This decides loading (§1) and whether phantom is in play (§2).
2. **RAT ownership/variant:** a real ProCo RAT (which variant/chip), a
   clone, or RAT-class only? The model is a Whiteface/LM308 reference;
   an OP07 RAT2 or a clone still runs the session but changes how a
   miss is interpreted.
3. **18i20 channel availability:** inputs 1–2 free, and phantom grouping
   on his generation (can ch 1 phantom be on without ch 2?).
4. **Tone source + DMM:** something to inject a measurable 1 kHz sine at
   the DI input, and a DMM for node voltage + supply voltage. Without
   the DMM, `K` falls back to trusting the source's stated level —
   workable, but level error then sits directly in the null.
5. **DAW/export path:** whatever he records in can export unprocessed
   48 kHz/24-bit WAV per channel (or stereo) with no normalisation.
