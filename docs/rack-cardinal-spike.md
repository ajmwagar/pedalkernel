# Rack / Cardinal WDF integration spike

Beads: `pedalkernel-5e0s`. This is a local ABI and build-boundary experiment, not a Rack or Cardinal plugin release.

## What exists upstream

[Rack Pro](https://vcvrack.com/manual/RackPro) can run as a VST3 plugin in a DAW. [Cardinal](https://github.com/DISTRHO/Cardinal) already provides a GPLv3-or-later Rack-derived VST3 plugin, so this project should not make another Rack-to-VST3 wrapper. [Cardinal's FAQ](https://github.com/DISTRHO/Cardinal/blob/main/docs/FAQ.md) states that it cannot load user modules at runtime: modules must be included in its build. A Rack Free module can be developed and tested separately, then added to a Cardinal build through its module build rules. [Cardinal's differences](https://github.com/DISTRHO/Cardinal/blob/main/docs/DIFFERENCES.md) also mean that a Rack Pro patch is only portable when the needed modules and behavior exist in Cardinal.

Rack's [Module API](https://vcvrack.com/docs-v2/structrack_1_1engine_1_1Module) calls `process()` once per sample and reports sample-rate changes separately. PedalKernel's `PedalProcessor::process` is also sample-wise; `compile_pedal` constructs a processor for a sample rate. This aligns the audio call boundary but leaves host state, sample-rate transitions, CV mapping, and licensing to the adapter.

For a pinned local header check, the official [Rack 2.6.6 macOS ARM64 SDK](https://vcvrack.com/downloads/Rack-SDK-2.6.6-mac-arm64.zip) was extracted outside Git at `/Users/ajmwagar/Documents/reversal-artifacts/rack-cardinal-spike-20261016/`. Its ZIP passed `unzip -t` and has SHA-256 `29414e52417992cbafa47e30f947c3c0c7a34e5c424bb83c5a0af8c24840481f`. `include/engine/Module.hpp` confirms `process(const ProcessArgs&)` and `onSampleRateChange(const SampleRateChangeEvent&)`. Cardinal's [`plugins/Makefile`](https://github.com/DISTRHO/Cardinal/blob/main/plugins/Makefile) enumerates module source files in its static build.

The official [Rack Free 2.6.6 macOS package](https://vcvrack.com/downloads/RackFree-2.6.6-mac-x64+arm64.pkg) was also extracted outside Git without installing it. SHA-256: `5ecbe5c0c1e66c8628c98d7902e6c7542204e0199168907a74e812d08423096c`. `pkgutil --check-signature` reported a notarized Developer ID Installer for Andrew Belt, team `V8SW9J626X`.

## Local proof

`pedalkernel-rack-abi` builds a Rust `staticlib` with a narrow C ABI. `pk_rack_create` parses and compiles a `.pedal` source at a chosen sample rate; `pk_rack_process` sends one input voltage through that processor; `pk_rack_set_control` sets a normalized named control; `pk_rack_destroy` frees the handle. A Rust test compares 1,024 samples bit-for-bit with a directly compiled `CompiledPedal` using the shared passive-stage fixture. A separate C smoke test compiles, links the archive, and processes a 440 Hz sine; its measured output RMS is `0.62306` after settling. The C header is in `pedalkernel-rack-abi/include/`.

The ABI contract requires parsing, compilation, destruction, and control-string lookup off the audio thread. It has a single mono voltage input/output, one processor per handle, and no hidden synchronization. The host must own the handle exclusively while processing and replace it safely when the sample rate changes. A null handle or invalid input returns `NaN`, making a broken integration visible during development. The ABI does **not** prove that all `CompiledPedal::process` paths are allocation-free or bounded in CPU time; that must be measured for the selected circuits before a realtime release.

## Integration boundary

The production Rack adapter must compile a selected circuit off-thread, publish the resulting handle at a safe engine boundary, and store circuit identity plus state in the patch. Rack's [voltage standards](https://vcvrack.com/manual/VoltageStandards) need an explicit, tested level mapping against PedalKernel's physical-voltage inputs. A sample-rate change must prepare a new processor; calling the WDF compiler from Rack's per-sample callback is not acceptable. CV modulation that changes every sample needs a separate bounded, indexed control path; the current string-based setter is only a control-thread prototype.

The narrowly approved C++ adapter is in `pedalkernel-rack-plugin/`. It loads the shared `.pedal` fixture, compiles the WDF processor on Rack's sample-rate event, passes one Rack input voltage to `pk_rack_process`, and writes one output voltage. Whether that event executes outside Rack's realtime deadline has **not** been verified, so this code is an integration spike, not a realtime-safe release. An error light indicates a missing source, failed compilation, or non-finite output; failed audio is set to zero to avoid propagating NaNs through a patch. The 2.6.6 SDK compiled it to an ARM64 `plugin.dylib`; `make dist` produced a `2.67 MiB` `.vcvplugin` with the manifest, panel SVG, and exact shared circuit source. The package's binary passes `codesign --verify --deep --strict` with the SDK's ad-hoc signature. In an isolated Rack Free user directory, Rack's log reported `Loaded plugin PedalKernelWDF 2.0.0` and rendered `Rack-user2/screenshots/PedalKernelWDF/PassiveStage.png` under the artifact directory above. A second isolated headless run loaded a one-module `.vcv` patch and produced PedalKernel's five-edge compile trace, confirming Rack invoked the module's sample-rate compilation path. These checks validate plugin loading, UI rendering, and circuit compilation inside Rack; Rack audio output has not been measured. This is still a mono fixed-circuit prototype: circuit selection, controls, save/restore, polyphony, and sample-rate transition latency are not qualified. Its present level mapping is 1 Rack volt to 1 modeled volt.

For Cardinal, the Rack module must be included in Cardinal's static build with its source, assets, and manifest. This has not been attempted in this spike. No Cardinal build was installed locally, and no VST3 binary was produced.

## Distribution boundary

The prototype crate inherits PedalKernel's `AGPL-3.0-or-later` license and its repository LICENSE text; it is **not** being represented as GPLv3-compatible for Cardinal distribution. Cardinal [requires its final binary to remain GPLv3-or-later compatible](https://github.com/DISTRHO/Cardinal#module-restrictions). PedalKernel's current LICENSE adds a hardware commercial-license condition, and its README advertises Rack bindings commercially. A deliberate rights/licensing decision for the exact code linked into Cardinal is required before distributing a combined binary. The local ABI can be evaluated without making that decision by keeping it unbundled and unpublished.

## Reproduction

From the workspace root, run `cargo check -p pedalkernel-rack-abi`, then `cargo test -p pedalkernel-rack-abi`. Build and test the linkable archive with:

```sh
cargo build -p pedalkernel-rack-abi --lib
clang -std=c11 -Wall -Wextra -Werror -I pedalkernel-rack-abi/include \
  pedalkernel-rack-abi/tests/abi_smoke.c \
  target/debug/libpedalkernel_rack_abi.a -o /tmp/pedalkernel-rack-abi-smoke
/tmp/pedalkernel-rack-abi-smoke pedalkernel-rack-abi/fixtures/passive_stage.pedal
make -C pedalkernel-rack-plugin RACK_DIR=/path/to/Rack-SDK dist
```

The C program prints `abi=1 rms=0.62306` on this Mac. Apple `nm` listed the five `pk_rack_*` exports but warned when reading Rust 1.99 LLVM bitcode members; the C link and call succeeds. The Rust test's bit-exact comparison establishes ABI versus direct-kernel parity for one passive circuit, not general WDF accuracy, realtime safety, Rack patch compatibility, or Cardinal VST3 behavior.
