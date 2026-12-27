#!/usr/bin/env python3
"""Inverse-observer loopback analysis tool (ANALYSIS-ONLY shim).

Language-policy note: this is a Python interoperability/analysis exception,
not domain logic. It reads WAV files and computes alignment / null /
correlation / band-error statistics for comparing a recorded DI ground
truth against a wet capture and (optionally) an observer-recovered signal.
No pedal model, observer, or product logic lives here; that stays in
Rust (pedalkernel / pedalkernel-rt). Stdlib only (struct/math/cmath-free
radix-2 FFT) so it runs anywhere with python3 and adds no dependencies.
(hound exists in the pedalkernel crate, but a standalone Rust binary
would need a new crate/target + Cargo edits owned by the parallel lane;
this script needs neither.)

GAIN-FIT POLICY (read before quoting a null):
  * The HEADLINE null is raw: candidate vs reference after integer-sample
    alignment ONLY. No gain fit, no DC removal, no filtering. This is the
    number comparable to the synthetic spike table.
  * A secondary, clearly-labelled gain-fitted null is also reported, with
    the fitted gain, purely as a diagnostic (e.g. "recovery is right but
    level calibration is off by X dB"). Fitting one scalar gain can only
    deepen a null, so quoting the fitted number as the result would
    inflate it. Never quote it without the raw number beside it.

Usage:
  analyze.py DI.wav WET.wav [RECOVERED.wav] [options]
  analyze.py --self-test

Options:
  --channel N          channel index to read from multichannel WAVs (0-based, default 0)
  --max-lag-ms MS      alignment search window, +/- ms (default 100)
  --silence START:END  silent region in seconds (applied to DI and WET) for
                       noise-floor estimate, e.g. --silence 0.0:1.5
  --noise-wav FILE     separate silence/noise-floor WAV (overrides --silence for WET)
  --k-di V_PER_FS      volts at the splitter node per 1.0 FS on the DI channel
                       (end-to-end calibration; see reports/inverse-loopback-prep.md)
  --k-wet V_PER_FS     volts at the pedal output per 1.0 FS on the WET channel
  --dist D             Distortion setting of the take (0.2/0.5/1.0) to pick the
                       synthetic prediction row to compare against

Exit code: 0 on success (self-test: 0 only if every assertion passes).
"""

import argparse
import math
import os
import struct
import sys
import tempfile

BANDS = [(50, 250), (250, 1000), (1000, 4000), (4000, 12000)]

# Synthetic spike (reports/inverse-observer-spike-20261226.md), pluck,
# Filter 0.7 / Volume 0.6, delayed secant x(t) from y(t+8).
# null dB, noiseless / with -60 dBFSrms noise added to y (model units).
SYNTHETIC = {
    0.2: {"clean": 25.8, "m60": 25.3},
    0.5: {"clean": 23.7, "m60": 22.3},
    1.0: {"clean": 17.5, "m60": 16.2},
}
EXPECTED_HW = (15.0, 22.0)  # dB, pluck-like material, hardware estimate


# ---------------------------------------------------------------- WAV I/O
def read_wav(path, channel=0):
    """Minimal RIFF/WAV reader: PCM 16/24/32-bit int, float32/64.
    Returns (sample_rate, [float samples in FS units, nominally -1..1])."""
    with open(path, "rb") as f:
        data = f.read()
    if len(data) < 44 or data[0:4] != b"RIFF" or data[8:12] != b"WAVE":
        raise ValueError(f"{path}: not a RIFF/WAVE file")
    fmt = None
    pcm = None
    pos = 12
    while pos + 8 <= len(data):
        chunk_id = data[pos:pos + 4]
        chunk_size = struct.unpack_from("<I", data, pos + 4)[0]
        body = data[pos + 8:pos + 8 + chunk_size]
        if chunk_id == b"fmt ":
            fmt = struct.unpack_from("<HHIIHH", body, 0)
        elif chunk_id == b"data":
            pcm = body
        pos += 8 + chunk_size + (chunk_size & 1)
    if fmt is None or pcm is None:
        raise ValueError(f"{path}: missing fmt or data chunk")
    audio_format, channels, sample_rate, _br, _ba, bits = fmt
    if channel >= channels:
        raise ValueError(f"{path}: channel {channel} requested, file has {channels}")
    bytes_per = bits // 8
    frame = bytes_per * channels
    n = len(pcm) // frame
    out = []
    for i in range(n):
        off = i * frame + channel * bytes_per
        raw = pcm[off:off + bytes_per]
        if audio_format == 3:  # IEEE float
            out.append(struct.unpack("<f" if bits == 32 else "<d", raw)[0])
        elif audio_format == 1:  # PCM int
            if bits == 16:
                out.append(struct.unpack("<h", raw)[0] / 32768.0)
            elif bits == 24:
                v = int.from_bytes(raw, "little", signed=True)
                out.append(v / 8388608.0)
            elif bits == 32:
                out.append(struct.unpack("<i", raw)[0] / 2147483648.0)
            elif bits == 8:
                out.append((raw[0] - 128) / 128.0)
            else:
                raise ValueError(f"{path}: unsupported PCM bit depth {bits}")
        else:
            raise ValueError(f"{path}: unsupported WAV format tag {audio_format} "
                             "(export PCM or float WAV from the DAW)")
    return sample_rate, out


def write_wav16(path, sample_rate, samples):
    frames = b"".join(
        struct.pack("<h", max(-32768, min(32767, int(round(s * 32767.0)))))
        for s in samples)
    header = (b"RIFF" + struct.pack("<I", 36 + len(frames)) + b"WAVE"
              + b"fmt " + struct.pack("<IHHIIHH", 16, 1, 1, sample_rate,
                                      sample_rate * 2, 2, 16)
              + b"data" + struct.pack("<I", len(frames)))
    with open(path, "wb") as f:
        f.write(header + frames)


# ---------------------------------------------------------------- math
def rms(x):
    return math.sqrt(sum(v * v for v in x) / len(x)) if x else 0.0


def peak(x):
    return max((abs(v) for v in x), default=0.0)


def db(v):
    return 20.0 * math.log10(v) if v > 0 else float("-inf")


def fft(a, invert=False):
    """Iterative radix-2 FFT on a list of complex; len must be power of 2."""
    n = len(a)
    j = 0
    for i in range(1, n):
        bit = n >> 1
        while j & bit:
            j ^= bit
            bit >>= 1
        j ^= bit
        if i < j:
            a[i], a[j] = a[j], a[i]
    length = 2
    while length <= n:
        ang = 2.0 * math.pi / length * (1 if invert else -1)
        wlen = complex(math.cos(ang), math.sin(ang))
        for i in range(0, n, length):
            w = 1.0 + 0.0j
            half = length // 2
            for k in range(half):
                u = a[i + k]
                v = a[i + k + half] * w
                a[i + k] = u + v
                a[i + k + half] = u - v
                w *= wlen
        length <<= 1
    if invert:
        for i in range(n):
            a[i] /= n
    return a


def next_pow2(n):
    p = 1
    while p < n:
        p <<= 1
    return p


def align_lag(ref, cand, max_lag):
    """Lag L (samples) such that cand[i+L] best matches ref[i], by FFT
    cross-correlation over a window anchored at the reference onset.
    Positive L = candidate is delayed relative to reference."""
    pk = peak(ref)
    onset = next((i for i, v in enumerate(ref) if abs(v) > 0.01 * pk), 0)
    start = max(0, onset - 4800)  # keep 100 ms of pre-roll in the window
    win = 1 << 17                # ~2.7 s at 48 kHz; plenty for a pluck
    r = ref[start:start + win]
    c = cand[start:start + win + 2 * max_lag]
    if len(r) < 1024 or len(c) < 1024:
        raise ValueError("signals too short to align")
    n = next_pow2(len(r) + len(c))
    fa = fft([complex(v, 0.0) for v in r] + [0j] * (n - len(r)))
    fb = fft([complex(v, 0.0) for v in c] + [0j] * (n - len(c)))
    # cross-correlation: IFFT(conj(FFT(r)) * FFT(c))[L] = sum_i r[i]*c[i+L]
    prod = [fa[i].conjugate() * fb[i] for i in range(n)]
    corr = fft(prod, invert=True)
    # Max |correlation|, not max correlation: the RAT gain stage inverts,
    # and a polarity-flipped DI/recovered pair must align at the true lag
    # and then surface as negative correlation - not silently shift by
    # half a period to a positive-correlation lag.
    best_lag, best_val = 0, None
    for lag in range(-max_lag, max_lag + 1):
        v = abs(corr[lag % n].real)
        if best_val is None or v > best_val:
            best_lag, best_val = lag, v
    return best_lag


def overlap(ref, cand, lag):
    """(ref_slice, cand_slice) aligned so cand[i+lag] pairs with ref[i]."""
    lo = max(0, -lag)
    hi = min(len(ref), len(cand) - lag)
    if hi - lo < 1024:
        raise ValueError("aligned overlap too short")
    return ref[lo:hi], cand[lo + lag:hi + lag]


def band_errors(ref, err, sample_rate):
    """Per-band 10*log10(err_energy / ref_energy) in dB (spike convention:
    negative = error below signal in that band). Hann-windowed FFT,
    truncated to at most 2^19 samples centred on the loudest region."""
    n = min(len(ref), 1 << 19)
    # centre the window on the reference peak so decay tails don't dilute
    pk_i = max(range(len(ref)), key=lambda i: abs(ref[i]))
    start = max(0, min(pk_i - n // 4, len(ref) - n))
    r = ref[start:start + n]
    e = err[start:start + n]
    size = next_pow2(n)
    win = [0.5 - 0.5 * math.cos(2.0 * math.pi * i / (n - 1)) for i in range(n)]
    fr = fft([complex(r[i] * win[i], 0.0) for i in range(n)] + [0j] * (size - n))
    fe = fft([complex(e[i] * win[i], 0.0) for i in range(n)] + [0j] * (size - n))
    out = []
    for lo_hz, hi_hz in BANDS:
        k_lo = int(lo_hz * size / sample_rate)
        k_hi = min(int(hi_hz * size / sample_rate), size // 2)
        ref_e = sum(fr[k].real ** 2 + fr[k].imag ** 2 for k in range(k_lo, k_hi))
        err_e = sum(fe[k].real ** 2 + fe[k].imag ** 2 for k in range(k_lo, k_hi))
        out.append(10.0 * math.log10(err_e / ref_e) if ref_e > 0 and err_e > 0
                   else float("-inf"))
    return out


def compare(ref, cand, sample_rate, max_lag):
    """Align cand to ref; return dict of null/corr/band stats."""
    lag = align_lag(ref, cand, max_lag)
    r, c = overlap(ref, cand, lag)
    err = [a - b for a, b in zip(r, c)]
    ref_rms, err_rms = rms(r), rms(err)
    # least-squares scalar gain (diagnostic only, see policy in docstring)
    denom = sum(v * v for v in c)
    gain = sum(a * b for a, b in zip(r, c)) / denom if denom > 0 else 0.0
    err_fit = [a - gain * b for a, b in zip(r, c)]
    mean_r = sum(r) / len(r)
    mean_c = sum(c) / len(c)
    cov = sum((a - mean_r) * (b - mean_c) for a, b in zip(r, c))
    var_r = sum((a - mean_r) ** 2 for a in r)
    var_c = sum((b - mean_c) ** 2 for b in c)
    corr = cov / math.sqrt(var_r * var_c) if var_r > 0 and var_c > 0 else 0.0
    return {
        "lag": lag,
        "overlap_s": len(r) / sample_rate,
        "ref_rms": ref_rms, "cand_rms": rms(c),
        "ref_peak": peak(r), "cand_peak": peak(c),
        "null_db": db(ref_rms) - db(err_rms),          # HEADLINE: raw
        "gain_fit": gain,
        "null_db_gainfit": db(ref_rms) - db(rms(err_fit)),  # diagnostic
        "corr": corr,
        "band_err_db": band_errors(r, err, sample_rate),
    }


def fmt_stats(label, x, k=None):
    line = (f"{label}: rms {rms(x):.6f} FS ({db(rms(x)):.1f} dBFSrms), "
            f"peak {peak(x):.4f} FS ({db(peak(x)):.1f} dBFS), "
            f"mean {sum(x)/len(x):+.2e}")
    if k:
        line += f" | at K={k:g} V/FS: rms {rms(x)*k:.4f} V, peak {peak(x)*k:.3f} V"
    return line


def print_compare(title, s, sample_rate):
    print(f"\n== {title} ==")
    print(f"alignment lag: {s['lag']:+d} samples "
          f"({s['lag']/sample_rate*1000.0:+.3f} ms; positive = candidate delayed)")
    print(f"overlap compared: {s['overlap_s']:.2f} s")
    print(f"NULL (raw, alignment only): {s['null_db']:.1f} dB   <-- headline")
    print(f"null (gain-fitted, diagnostic only): {s['null_db_gainfit']:.1f} dB "
          f"at fitted gain {s['gain_fit']:.4f} ({db(abs(s['gain_fit'])):+.2f} dB)")
    print(f"correlation: {s['corr']:.4f}")
    if s['corr'] < 0:
        print("NOTE: negative correlation = polarity inversion. Expected for "
              "DI vs WET (the RAT gain stage inverts); for DI vs RECOVERED it "
              "means a polarity flip somewhere (DI transformer / balanced "
              "wiring / observer sign) - fix before trusting the null.")
    bands = " / ".join(f"{v:.1f}" for v in s['band_err_db'])
    print(f"band error dB (50-250 / 250-1k / 1k-4k / 4k-12k): {bands}")
    print("  (spike RAT dist=0.5, -60 dBFS noise: -29.9 / -21.1 / -8.0 / +4.7)")


def prediction_block(dist):
    print("\n== synthetic prediction (spike, pluck, Filter 0.7 / Volume 0.6) ==")
    for d in sorted(SYNTHETIC):
        mark = " <-- this take" if dist is not None and abs(d - dist) < 1e-9 else ""
        row = SYNTHETIC[d]
        print(f"dist {d:.1f}: null {row['clean']:.1f} dB clean, "
              f"{row['m60']:.1f} dB at -60 dBFSrms noise (model units){mark}")
    print(f"expected hardware (pluck-like): {EXPECTED_HW[0]:.0f}-{EXPECTED_HW[1]:.0f} dB; "
          "chords/HF-rich material will null far shallower (spike sweep/burst: 1-7 dB)")


# ---------------------------------------------------------------- self-test
def synth_pluck(sr, seconds=1.0):
    """110 Hz harmonic stack, 1/k^1.3, exp decay - same family as the spike."""
    out = []
    for i in range(int(sr * seconds)):
        t = i / sr
        env = (1.0 - math.exp(-t / 0.002)) * math.exp(-t / 0.35)
        s = sum(k ** -1.3 * math.sin(2.0 * math.pi * 110.0 * k * t)
                for k in range(1, 25))
        out.append(0.09 * env * s)
    return out


def self_test():
    sr = 48000
    failures = []

    def check(name, cond, detail):
        print(f"  {'PASS' if cond else 'FAIL'}  {name}: {detail}")
        if not cond:
            failures.append(name)

    print("self-test: synthetic WAVs, known ground truth")
    ref = synth_pluck(sr)
    # pad 0.25 s silence at head, like a real take / the spike warmup
    ref = [0.0] * (sr // 4) + ref
    delay = 137
    with tempfile.TemporaryDirectory() as td:
        di_path = os.path.join(td, "di.wav")
        write_wav16(di_path, sr, ref)
        _, di = read_wav(di_path)

        # 1) delayed identical copy -> lag recovered, raw null deep
        cand = [0.0] * delay + ref
        p = os.path.join(td, "cand_identical.wav")
        write_wav16(p, sr, cand)
        _, c = read_wav(p)
        s = compare(di, c, sr, max_lag=4800)
        check("identical delayed copy: lag", s["lag"] == delay,
              f"lag {s['lag']:+d} (expected +{delay})")
        check("identical delayed copy: raw null deep", s["null_db"] > 60.0,
              f"null {s['null_db']:.1f} dB (16-bit quantisation floor, expect >60)")
        check("identical delayed copy: corr", s["corr"] > 0.9999,
              f"corr {s['corr']:.5f}")

        # 2) delayed + scaled 0.5x copy -> raw null ~= 6.02 dB, fitted deep.
        #    This proves the headline null is NOT gain-inflated.
        cand = [0.0] * delay + [0.5 * v for v in ref]
        p = os.path.join(td, "cand_half.wav")
        write_wav16(p, sr, cand)
        _, c = read_wav(p)
        s = compare(di, c, sr, max_lag=4800)
        check("0.5x delayed copy: lag", s["lag"] == delay, f"lag {s['lag']:+d}")
        check("0.5x delayed copy: raw null ~6.02 dB (not inflated)",
              abs(s["null_db"] - 6.02) < 0.1, f"null {s['null_db']:.2f} dB")
        check("0.5x delayed copy: fitted gain ~2.0, fitted null deep",
              abs(s["gain_fit"] - 2.0) < 0.01 and s["null_db_gainfit"] > 60.0,
              f"gain {s['gain_fit']:.4f}, fitted null {s['null_db_gainfit']:.1f} dB")
        check("0.5x delayed copy: band error ~-6.02 dB in LF band",
              abs(s["band_err_db"][0] - (-6.02)) < 1.0,
              f"band errors {[round(v,1) for v in s['band_err_db']]} dB")

        # 3) noise floor: -60 dBFSrms white noise in a silent region
        seed = 0x12345678
        noise = []
        for _ in range(sr):
            seed ^= (seed << 13) & 0xFFFFFFFF
            seed ^= seed >> 17
            seed ^= (seed << 5) & 0xFFFFFFFF
            noise.append(((seed / 0xFFFFFFFF) * 2.0 - 1.0) * math.sqrt(3.0) * 1e-3)
        p = os.path.join(td, "noise.wav")
        write_wav16(p, sr, noise)
        _, nz = read_wav(p)
        check("noise floor estimate ~-60 dBFSrms",
              abs(db(rms(nz)) - (-60.0)) < 1.0,
              f"measured {db(rms(nz)):.1f} dBFSrms")

        # 4) polarity inversion is flagged via negative correlation
        cand = [0.0] * 50 + [-v for v in ref]
        p = os.path.join(td, "cand_inv.wav")
        write_wav16(p, sr, cand)
        _, c = read_wav(p)
        s = compare(di, c, sr, max_lag=4800)
        check("inverted copy: corr negative", s["corr"] < -0.99,
              f"corr {s['corr']:.4f}, raw null {s['null_db']:.1f} dB")

    if failures:
        print(f"SELF-TEST FAILED: {failures}")
        return 1
    print("SELF-TEST PASSED (all checks)")
    return 0


# ---------------------------------------------------------------- main
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("di", nargs="?", help="DI ground-truth WAV")
    ap.add_argument("wet", nargs="?", help="wet (pedal output) WAV")
    ap.add_argument("recovered", nargs="?", help="observer-recovered WAV (optional)")
    ap.add_argument("--channel", type=int, default=0)
    ap.add_argument("--max-lag-ms", type=float, default=100.0)
    ap.add_argument("--silence", help="START:END seconds, silent region in DI/WET")
    ap.add_argument("--noise-wav", help="separate silence WAV for WET noise floor")
    ap.add_argument("--k-di", type=float, help="volts at splitter node per 1.0 FS (DI ch)")
    ap.add_argument("--k-wet", type=float, help="volts at pedal output per 1.0 FS (WET ch)")
    ap.add_argument("--dist", type=float, help="Distortion setting: 0.2 / 0.5 / 1.0")
    ap.add_argument("--self-test", action="store_true")
    args = ap.parse_args(argv)

    if args.self_test:
        return self_test()
    if not args.di or not args.wet:
        ap.error("DI.wav and WET.wav are required (or use --self-test)")

    sr_di, di = read_wav(args.di, args.channel)
    sr_wet, wet = read_wav(args.wet, args.channel)
    if sr_di != sr_wet:
        raise SystemExit(f"sample-rate mismatch: DI {sr_di} Hz vs WET {sr_wet} Hz")
    sr = sr_di
    if sr != 48000:
        print(f"WARNING: sample rate {sr} Hz, spike/model run at 48000 Hz - "
              "resample before feeding the observer.")
    max_lag = int(args.max_lag_ms * sr / 1000.0)

    print(fmt_stats("DI ", di, args.k_di))
    print(fmt_stats("WET", wet, args.k_wet))
    for label, x in (("DI", di), ("WET", wet)):
        if peak(x) >= 0.999:
            print(f"WARNING: {label} peaks at {peak(x):.4f} FS - possible clipping; "
                  "a clipped take cannot validate the observer.")

    # noise floor
    if args.noise_wav:
        _, nz = read_wav(args.noise_wav, args.channel)
        print(f"\nnoise floor (WET, {args.noise_wav}): {db(rms(nz)):.1f} dBFSrms"
              + (f" = {rms(nz)*args.k_wet*1000:.2f} mVrms at pedal output; "
                 f"spike -60 dB case = 1.00 mVrms in model units"
                 if args.k_wet else ""))
    elif args.silence:
        a, b = (float(v) for v in args.silence.split(":"))
        for label, x, k in (("DI", di, args.k_di), ("WET", wet, args.k_wet)):
            seg = x[int(a * sr):int(b * sr)]
            if seg:
                extra = (f" = {rms(seg)*k*1000:.2f} mVrms" if k else "")
                print(f"\nnoise floor ({label}, {a}-{b} s): "
                      f"{db(rms(seg)):.1f} dBFSrms{extra}")
        if args.k_wet:
            print("spike reference: -60 dBFSrms noise in model units = 1.00 mVrms "
                  "at the pedal output; -40 dB case (null collapsed to ~9 dB) "
                  "= 10 mVrms. Judge the WET floor in mV, not raw dBFS.")

    # DI vs WET: lag/level sanity only - a distorted wet signal is not
    # expected to null against the DI; that difference is the pedal.
    s = compare(di, wet, sr, max_lag)
    print_compare("DI vs WET (sanity: lag + levels; NOT a recovery null)", s, sr)
    print("note: DI<->WET lag should be a handful of samples (same converter, "
          "analog pedal). A large lag means mis-routed/mis-exported files.")

    if args.recovered:
        sr_rec, rec = read_wav(args.recovered, args.channel)
        if sr_rec != sr:
            raise SystemExit(f"sample-rate mismatch: recovered {sr_rec} Hz vs {sr} Hz")
        print("\n" + fmt_stats("REC", rec))
        s = compare(di, rec, sr, max_lag)
        print_compare("DI vs RECOVERED (the inverse-observer result)", s, sr)
        lo, hi = EXPECTED_HW
        verdict = ("inside" if lo <= s["null_db"] <= hi else
                   "above" if s["null_db"] > hi else "below")
        print(f"verdict vs expected hardware {lo:.0f}-{hi:.0f} dB (pluck-like): "
              f"raw null {s['null_db']:.1f} dB is {verdict} that range.")
    else:
        print("\n(no RECOVERED.wav given: run the observer on WET, then re-run "
              "with it as the third argument for the recovery null.)")

    prediction_block(args.dist)
    return 0


if __name__ == "__main__":
    sys.exit(main())
