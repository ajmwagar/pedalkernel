# inverse-loopback analysis tool

Analysis-only stdlib Python shim (no domain logic, no dependencies):
aligns DI/wet/recovered WAVs by cross-correlation and reports raw null
(headline), gain-fitted null (labelled diagnostic), correlation, band
error, RMS/peak, and noise floor vs. the synthetic spike prediction.
Full protocol: `reports/inverse-loopback-prep.md`.

    python3 tools/inverse-loopback/analyze.py --self-test
    python3 tools/inverse-loopback/analyze.py DI.wav WET.wav [RECOVERED.wav] \
        [--silence START:END] [--k-di V_PER_FS] [--k-wet V_PER_FS] [--dist 0.5]
