---
title: "Circuit Library"
description: "Browse public .pedal models, SPICE validation fixtures, and the gaps toward hardware and neural parity."
type: "circuits"
---

The **model library** lists the public `.pedal` examples in this repository. A file in the library means that a circuit has been described in the PedalKernel DSL. It does **not** mean the complete device has passed a SPICE comparison, sounds like the original hardware, or has a qualified neural replacement.

The **validation fixtures** below are separate, often smaller circuits. Their results come from the [accuracy dashboard](/accuracy/) and its committed [report data](https://github.com/ajmwagar/pedalkernel/blob/main/data/accuracy.json). A passing clipper stage, for example, is evidence for that stage and its tested signals, not for the entire pedal. The report timestamp is shown on this page so old results are not mistaken for live tests.

The Tube Screamer card includes a reproducible synthetic-pluck dry/PK listening comparison. The files are separately peak-matched for listening and are not a hardware recording or a circuit-gain measurement. Regenerate them with `cargo run -p pedalkernel --example catalog_sample -- pedalkernel/examples/pedals/overdrive/tube_screamer.pedal static/audio/catalog/tube_screamer`. See [circuit provenance](/book/circuit-provenance/) for schematic sources, topology simplifications, and known model failures.

The [808 kick](/circuits/model/eurorack/drums/kick_808/) has short and long four-hit renders from the same `.pedal` source. Regenerate them with `cargo run -p pedalkernel --example catalog_sample -- pedalkernel/examples/eurorack/drums/kick_808.pedal static/audio/catalog/kick_808 kick-trigger Decay=0.0` and the same command with `static/audio/catalog/kick_808_long kick-trigger Decay=0.5`. The long render's duplicate dry file need not be published. Recheck pitch and normalized decay against the topology-matched ngspice deck with `cargo run -p pedalkernel-validate --example kick_feedback_compare -- data/catalog_validation.json`. This is a simplified Eurorack model, not a TR-808 hardware recording.

Every entry opens a detail page with its `.pedal` source, exact-path SPICE deck and scored signals when available, audio, and neural status. Hardware history and photographs are added only when a specific device match, a source, and image reuse rights have been checked. The first curated entries are the Ibanez Tube Screamer, MXR Dyna Comp, and Roland TR-808 bass drum; their captions credit the photographers and image licenses. A pictured product may be a later revision or the whole instrument, so the page states the relationship to the modeled circuit.
