# Prior-art gate — PedalKernel inverse observer spike (2026-12-26)

Lightweight gate per Avery standing rule, spike scope.

## soil:index / semantic
- `index_search {q:"PedalKernel inverse solver observer deconvolution recover input", desktop:"fpl", mode:"hybrid", limit:5, max_tokens:600}` via fpl-mcp client.py: **transport failure TimeoutError**, correlation_id `2089f8f0-138c-4ac6-86db-73cfb6c1f916`, retryable:false. Recorded **unavailable**, not greenfield. Mycelium query not run after fpl timeout (same gateway).
- Memory search (curated): no inverse-solver/observer work; nearest is Dec 23 digital-twin direction and Dec 24 NGSpice qual.

## Estate check (local checkout, main f03b2b14 lineage)
- `grep -rni "inverse|observer|deconvol|unknown.input"` over `pedalkernel/src`, `pedalkernel-rt/src`, `docs`: only unrelated hits (dual-gang pot inverse tracking, reverse-log taper, K-table inverse scales, MNA inverse in tree.rs, BBD clock inverse). **No existing inverse/observer/deconvolution implementation.**
- Existing reusable pieces (canonical picks, dedupe):
  - Forward model: `compiler::compile_pedal` → `CompiledPedal: PedalProcessor::process(sample)` — reuse as-is, no new forward path.
  - SOOT `.pedal` authored Dec 24 at `~/workspace/engineering-suite-20261223/soot-product/freq-response/soot.pedal` (not in repo) — copy into spike, labelled provenance.
  - RAT: in-repo `pedalkernel/examples/pedals/distortion/proco_rat.pedal`.
  - State snapshot: `CompiledPedal` has serde derive behind `serde` feature (pedalkernel-rt), no `Clone`. Trial-step state handling is the spike's main engineering question.

## Decision
Build spike as an example binary in `pedalkernel/examples/` on branch `spike/inverse-observer`, reusing compile/process. No new crate, no production API change unless snapshot/clone proves necessary — if so, report as finding, don't silently expand scope.
