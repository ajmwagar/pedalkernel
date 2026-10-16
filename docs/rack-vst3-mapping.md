# Lua-mapped VST3 modules in Rack Free

The target is one open Rack module that hosts a user-selected VST3. A Lua profile
names the VST3 class and assigns its audio channels and automation parameters to
fixed Rack jacks. This differs from the WDF `PassiveStage` module: it hosts an
external plugin rather than compiling a PedalKernel circuit. No Cardinal build is
part of this design.

VCV Rack constructs a module with a configured port count. The generic module
will expose up to 8 audio input jacks, 8 audio output jacks, and 16 CV input
jacks; the Lua profile selects and labels a subset. Changing a profile can change
assignments, but does not create a new Rack model or physical port count while a
patch runs. A saved patch must include the profile source or a content-addressed
copy, VST3 class ID, and plugin state. Missing plugins or incompatible buses must
give a visible error rather than silently substitute another plugin.

Example profile (IDs and path are illustrative; obtain the actual class and
parameter IDs from host inspection):

```lua
return {
  version = 1,
  name = "Stereo effect",
  plugin = {
    bundle = "/Library/Audio/Plug-Ins/VST3/Example.vst3",
    class_id = "ABCDEF019182FAEB566D624153675854",
  },
  audio_inputs = {
    { jack = 1, channel = 1, label = "Left" },
    { jack = 2, channel = 2, label = "Right" },
  },
  audio_outputs = {
    { jack = 1, channel = 1, label = "Left" },
    { jack = 2, channel = 2, label = "Right" },
  },
  cv_inputs = {
    { jack = 1, parameter_id = 42, label = "Mix", volts_min = 0, volts_max = 10 },
  },
}
```

`pedalkernel-rack-map::load` runs Lua once on a control thread with no standard
libraries, a 64 KiB source limit, 1 MiB VM memory limit, and an instruction
budget. It produces an owned Rust value; Lua is absent from Rack's per-sample
callback. `validate_against_plugin` checks the selected class's discovered bus
channels and writable VST3 automation parameters before activation. CV voltages
are clamped and normalized to 0–1, and non-finite voltages resolve to zero.

The next implementation boundary is a Rust VST3 block processor using the
existing `vst3-host` dependency. Rack invokes `process()` once per sample, while
VST3 requires blocks. The adapter must collect input frames, deliver parameter
changes at block boundaries, and return delayed output frames without allocation
or a lock in the audio callback. The block size and measured latency belong in
the Rack UI. Plugin loading, unloading, state serialization, and editor windows
belong on a control thread. A plugin crash may still take down Rack until process
isolation exists; this prototype must be tested with known plugins before use in
valuable sessions.

Validation now: `cargo test -p pedalkernel-rack-map`. The parser and binding
checks pass, but no VST3 audio is hosted by the Rack module yet.
