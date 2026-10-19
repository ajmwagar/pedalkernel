//! Acceptance tests for the Eurorack drum-voice examples
//! (`examples/eurorack/drums/`) — TR-808-style kick and snare.
//!
//! Stimulus convention: the trigger IS the audio input. Hardware triggers
//! are 3.5 V (soft) to 13.5 V (accent) pulses of ~1 ms; the engine works in
//! normalized units (the proven 808 voice generator in `kick_808_wav.rs`
//! drives `in` with a unit-amplitude impulse), so we use a 1 ms pulse of
//! amplitude 1.0.

mod audio_analysis;

use audio_analysis::*;

/// 1 ms unipolar trigger pulse followed by silence, `total_secs` long.
/// A short run-in of silence precedes the pulse so the circuit settles.
fn trigger_pulse(total_secs: f64, sample_rate: f64) -> (Vec<f64>, usize) {
    let run_in = (0.010 * sample_rate) as usize; // 10 ms settle
    let width = (0.001 * sample_rate) as usize; // 1 ms pulse
    let total = (total_secs * sample_rate) as usize;
    let mut buf = vec![0.0; total];
    for s in buf.iter_mut().skip(run_in).take(width) {
        *s = 1.0;
    }
    (buf, run_in)
}

/// Goertzel scan: returns (freq_hz, magnitude) of the largest bin in
/// [lo_hz, hi_hz] stepped at `step_hz`.
fn goertzel_peak(
    buf: &[f64],
    sample_rate: f64,
    lo_hz: f64,
    hi_hz: f64,
    step_hz: f64,
) -> (f64, f64) {
    let mut best = (lo_hz, 0.0);
    let mut f = lo_hz;
    while f <= hi_hz + 1e-9 {
        let m = goertzel_mag(buf, sample_rate, f);
        if m > best.1 {
            best = (f, m);
        }
        f += step_hz;
    }
    best
}

/// Time (seconds, from `start`) until the 10 ms RMS envelope last sits
/// above `peak - 40 dB`. Returns 0.0 if the envelope never rises.
fn decay_40db_seconds(output: &[f64], start: usize, sample_rate: f64) -> f64 {
    let env = rms_envelope(&output[start..], 0.010, sample_rate);
    let peak = env.iter().cloned().fold(0.0_f64, f64::max);
    if peak < 1e-12 {
        return 0.0;
    }
    let threshold = peak * db_to_lin(-40.0);
    let last_above = env.iter().rposition(|&e| e > threshold).unwrap_or(0);
    last_above as f64 / sample_rate
}

// ===========================================================================
// Kick 808 — resonant frequency and decay behavior
// ===========================================================================

#[test]
fn kick_808_resonance_and_decay() {
    let src = example_pedal_source("kick_808.pedal");
    let (input, trig_at) = trigger_pulse(1.0, SAMPLE_RATE);

    // --- Healthy output on a trigger pulse ---
    let output = compile_and_process(&src, &input, SAMPLE_RATE, &[("Tone", 0.5)]);
    assert_healthy(&output, "Kick 808 trigger response", 50.0);

    // --- Dominant resonant frequency: Goertzel scan 30-80 Hz ---
    // Documented tuning conflict: 45.7 Hz (ideal formula), 49.4 Hz
    // (Werner pole analysis), 56 Hz (service notes nominal). The 40-60 Hz
    // acceptance band covers all three; the exact peak is audit data.
    // Analysis starts 10 ms after the trigger so the broadband energy of
    // the pulse itself does not mask the ring.
    let skip = trig_at + (0.010 * SAMPLE_RATE) as usize;
    let window = &output[skip..];
    let (peak_hz, peak_mag) = goertzel_peak(window, SAMPLE_RATE, 30.0, 80.0, 0.5);
    eprintln!("kick 808: dominant resonance {peak_hz:.1} Hz (mag {peak_mag:.4e})");
    for f in [40.0, 45.7, 49.4, 56.0, 60.0] {
        let m = goertzel_mag(window, SAMPLE_RATE, f);
        eprintln!("kick 808: Goertzel at {f:5.1} Hz -> {m:.4e}");
    }
    assert!(
        (40.0..=60.0).contains(&peak_hz),
        "kick resonance {peak_hz:.1} Hz outside 40-60 Hz acceptance band \
         (documented values: 45.7 / 49.4 / 56 Hz)"
    );

    // --- Default minimum-decay setting: -40 dB ring time ---
    // The U2 feedback buffer is now present; default Decay=0 retains a
    // short ring. The sweep below separately checks live control behavior.
    let t40 = decay_40db_seconds(&output, trig_at, SAMPLE_RATE);
    eprintln!(
        "kick 808: minimum-decay -40 dB ring time {:.1} ms",
        t40 * 1e3
    );
    assert!(
        (0.010..=0.500).contains(&t40),
        "kick -40 dB ring time {:.1} ms outside sanity band 10-500 ms",
        t40 * 1e3
    );

    // --- Tone pot: rolls off the attack click. Measured over the window
    // INCLUDING the trigger transient (that's where the HF content lives;
    // the post-ring window has none and shows no pot effect). ---
    let mut hf_mags = Vec::new();
    for &pos in &[0.0, 1.0] {
        let out = compile_and_process(&src, &input, SAMPLE_RATE, &[("Tone", pos)]);
        let w = &out[trig_at..];
        let m1k = goertzel_mag(w, SAMPLE_RATE, 1000.0);
        let m3k = goertzel_mag(w, SAMPLE_RATE, 3000.0);
        eprintln!("kick 808: Tone={pos:.1} -> |H(1k)|={m1k:.3e}, |H(3k)|={m3k:.3e}");
        hf_mags.push(m3k);
    }
    let tone_delta_db = lin_to_db(hf_mags[0]) - lin_to_db(hf_mags[1]);
    eprintln!("kick 808: Tone 0 vs 1 changes 3 kHz click content by {tone_delta_db:.1} dB");
    assert!(
        tone_delta_db > 3.0,
        "Tone pot should roll off >3 dB of 3 kHz click content (got {tone_delta_db:.1} dB)"
    );
}

#[test]
fn kick_808_decay_buffer_sweep_changes_ring_at_stable_pitch() {
    let src = example_pedal_source("kick_808.pedal");
    let (input, trig_at) = trigger_pulse(0.95, SAMPLE_RATE);
    let mut ring_times = Vec::new();
    let mut frequencies = Vec::new();

    for position in [0.0, 0.5, 1.0] {
        let output = compile_and_process(
            &src,
            &input,
            SAMPLE_RATE,
            &[("Tone", 0.5), ("Decay", position)],
        );
        assert_healthy(&output, "Kick 808 decay buffer sweep", 50.0);
        let skip = trig_at + (0.010 * SAMPLE_RATE) as usize;
        let (frequency, _) = goertzel_peak(&output[skip..], SAMPLE_RATE, 30.0, 80.0, 0.5);
        let ring_time = decay_40db_seconds(&output, trig_at, SAMPLE_RATE);
        eprintln!(
            "VR6 Decay={position:.1}: resonance={frequency:.1} Hz, -40 dB ring={:.1} ms",
            ring_time * 1e3
        );
        ring_times.push(ring_time);
        frequencies.push(frequency);
    }

    assert!(
        ring_times[1] > ring_times[0] * 2.0,
        "mid setting must extend the ring: {ring_times:?}"
    );
    assert!(
        ring_times[2] > ring_times[1] * 1.2,
        "full setting must extend the ring: {ring_times:?}"
    );
    assert!(
        frequencies.iter().all(|f| (40.0..=60.0).contains(f)),
        "resonance left documented range: {frequencies:?}"
    );
    let pitch_spread = frequencies
        .iter()
        .copied()
        .fold(f64::NEG_INFINITY, f64::max)
        - frequencies.iter().copied().fold(f64::INFINITY, f64::min);
    assert!(
        pitch_spread <= 5.0,
        "VR6 shifted pitch too much: {frequencies:?}"
    );
}

// ===========================================================================
// Snare 808 — dual resonator modes and tone blend
// ===========================================================================

#[test]
fn snare_808_tonal_voice() {
    let src = example_pedal_source("snare_808.pedal");
    let (input, trig_at) = trigger_pulse(1.0, SAMPLE_RATE);

    // --- Healthy output on a trigger pulse ---
    let output = compile_and_process(&src, &input, SAMPLE_RATE, &[("Tone", 0.5)]);
    assert_healthy(&output, "Snare 808 trigger response", 50.0);

    // --- Mode magnitudes (audit data) ---
    // Analysis starts 10 ms after the trigger so the broadband energy of
    // the pulse itself does not mask the modes.
    let skip = trig_at + (0.010 * SAMPLE_RATE) as usize;
    let window = &output[skip..];
    let m173 = goertzel_mag(window, SAMPLE_RATE, 173.3);
    let m336 = goertzel_mag(window, SAMPLE_RATE, 336.0);
    let m100 = goertzel_mag(window, SAMPLE_RATE, 100.0);
    let m250 = goertzel_mag(window, SAMPLE_RATE, 250.0);
    let m450 = goertzel_mag(window, SAMPLE_RATE, 450.0);
    eprintln!(
        "snare 808: |H| at 100/173.3/250/336/450 Hz = \
         {m100:.4e} / {m173:.4e} / {m250:.4e} / {m336:.4e} / {m450:.4e}"
    );
    eprintln!(
        "snare 808: 173 Hz vs 250 Hz = {:+.1} dB, 336 Hz vs 250 Hz = {:+.1} dB",
        lin_to_db(m173) - lin_to_db(m250),
        lin_to_db(m336) - lin_to_db(m250)
    );

    // The 173.3 Hz (low head) mode must dominate its neighbors.
    let six_db = db_to_lin(6.0);
    assert!(
        m173 > m250 * six_db,
        "173 Hz mode ({m173:.3e}) not >6 dB above 250 Hz neighbor ({m250:.3e})"
    );
    assert!(
        m173 > m100 * six_db,
        "173 Hz mode ({m173:.3e}) not >6 dB above 100 Hz neighbor ({m100:.3e})"
    );

    // ENGINE GAP (audit print, asserted in the #[ignore] test below): the
    // 336 Hz resonator rings correctly in isolation (peak 336 Hz, mag
    // 1.7e-3) but the engine does not sum parallel active branches, so it
    // reaches `out` only ~26 dB below the 173 Hz mode — see
    // snare_808.pedal SIMPLIFICATIONS 4b for the four mixer topologies
    // measured. Likewise the Tone blend pot is inert:
    for &pos in &[0.0, 1.0] {
        let out = compile_and_process(&src, &input, SAMPLE_RATE, &[("Tone", pos)]);
        assert_healthy(&out, "Snare 808 tone sweep", 50.0);
        let w = &out[skip..];
        let lo = goertzel_mag(w, SAMPLE_RATE, 173.3);
        let hi = goertzel_mag(w, SAMPLE_RATE, 336.0);
        eprintln!(
            "snare 808: Tone={pos:.1} -> 173/336 balance {:+.1} dB (audit: pot inert, \
             engine cannot mix parallel branches)",
            lin_to_db(lo) - lin_to_db(hi)
        );
    }
}

/// Dual-mode + blend acceptance — both bridged-T resonators reach the output
/// and the VR8 blend pot has real crossfade authority.
///
/// Fixed by F13b (parallel-branch convergence summation): the two op-amp
/// resonator branches now publish their per-sample outputs onto the
/// `node_signals` bus, and the blend-pot mixer stage sums them by precomputed
/// superposition gains `V_out = g_low·V_173 + g_high·V_336` (the gains are
/// re-solved at control rate when VR8 moves). Before the fix the engine picked a
/// single branch to own `out` and the pot was inert (173/336 balance bit-
/// identical at every position); now Tone=0.0 → +27 dB (low mode), Tone=1.0 →
/// −25 dB (high mode) — a >50 dB crossfade swing.
#[test]
fn snare_808_dual_modes_and_tone_blend() {
    let src = example_pedal_source("snare_808.pedal");
    let (input, trig_at) = trigger_pulse(1.0, SAMPLE_RATE);
    let skip = trig_at + (0.010 * SAMPLE_RATE) as usize;

    let output = compile_and_process(&src, &input, SAMPLE_RATE, &[("Tone", 0.5)]);
    let window = &output[skip..];
    let m173 = goertzel_mag(window, SAMPLE_RATE, 173.3);
    let m336 = goertzel_mag(window, SAMPLE_RATE, 336.0);
    let m250 = goertzel_mag(window, SAMPLE_RATE, 250.0);
    let six_db = db_to_lin(6.0);
    assert!(
        m173 > m250 * six_db,
        "173 Hz mode ({m173:.3e}) not >6 dB above 250 Hz neighbor ({m250:.3e})"
    );
    assert!(
        m336 > m250 * six_db,
        "336 Hz mode ({m336:.3e}) not >6 dB above 250 Hz neighbor ({m250:.3e})"
    );

    let mut ratios_db = Vec::new();
    for &pos in &[0.0, 1.0] {
        let out = compile_and_process(&src, &input, SAMPLE_RATE, &[("Tone", pos)]);
        let w = &out[skip..];
        let lo = goertzel_mag(w, SAMPLE_RATE, 173.3);
        let hi = goertzel_mag(w, SAMPLE_RATE, 336.0);
        ratios_db.push(lin_to_db(lo) - lin_to_db(hi));
    }
    let delta = (ratios_db[0] - ratios_db[1]).abs();
    assert!(
        delta > 3.0,
        "Tone pot 0 vs 1 should change the 173/336 Hz balance by >3 dB, got {delta:.1} dB"
    );
}
