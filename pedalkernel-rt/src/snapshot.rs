//! Dynamic-state snapshot/restore for [`CompiledPedal`].
//!
//! Trial-step solvers (inverse observer, lookahead search, A/B audition)
//! need to run the model forward from a committed state many times without
//! disturbing it. Cloning the whole `CompiledPedal` per trial copies
//! topology, strings, tables and heap allocations (~13 µs for a RAT-class
//! pedal, ~50 µs for SOOT-class, measured 2026-12-27) and was the realtime
//! blocker for the inverse observer spike.
//!
//! [`PedalStateSnapshot`] captures only *dynamic* state — reactive
//! one-port states and wave caches, IIR/state-space histories, NR
//! warm-starts and frozen-Jacobian caches, oversampler filter state,
//! op-amp GBW/slew state, pot smoother positions, DC blockers, node/port
//! registers — into a preallocated flat `Vec<Wave>`. Capture and restore
//! are allocation-free once the buffer is sized (first capture grows it).
//!
//! # Coverage and fallback
//!
//! Flat capture covers Wdf / MultiNl / Iir / StateSpace / BlackFeedback
//! stages with the root/device kinds enumerated in `stage.rs`. Pedals
//! using features whose dynamic state is not yet flat-captured (push-pull,
//! LFO/envelope modulation, BBD/delay/spring/VCO/VCA, thermal, power
//! supply, sidechains, subcircuits, triggers, Blockwise/KMethod/
//! SerialDelayedFeedback stages, triode/pentode/OTA/BJT/MOSFET roots,
//! photocoupler/JFET-VR/JA/tape leaves, …) fall back to
//! [`SnapshotMode::CloneFallback`]: correct, but capture/restore clone the
//! whole pedal. The mode is queryable so callers can refuse slow paths.
//!
//! # Not captured (by design)
//!
//! - Topology, component values, scattering matrices that only change on
//!   control recompute *are* captured where a trial could mutate them
//!   (R-type adaptors, MultiNl scattering); static tables (K-method,
//!   interpolation) are not — trials cannot mutate them.
//! - Metering (`metrics_accumulator`, `metrics_buffer`, diag ring):
//!   trials advance meters. Detach metering for observer use if that
//!   matters; audio state equivalence is unaffected.
//! - Control *targets*: pot positions live in stage leaves / smoothers /
//!   wiper dividers and are captured there. Changing a control between
//!   capture and restore is a caller error (same topology + controls
//!   required, as with any state snapshot).
//!
//! Restore requires a pedal with the same compiled topology. A shape
//! mismatch is reported as [`SnapshotError::ShapeMismatch`]; on mismatch
//! the pedal may be partially written and should be discarded or reset.

use alloc::{boxed::Box, vec::Vec};

use crate::processor::{CompiledPedal, Stage};
use crate::{PedalProcessor, Wave};

/// How a snapshot stores state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SnapshotMode {
    /// Flat dynamic-state buffer; allocation-free capture/restore.
    Flat,
    /// Whole-pedal clone; correct but slow. See module docs.
    CloneFallback,
}

/// Snapshot capture/restore failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SnapshotError {
    /// A feature whose dynamic state is not flat-captured (named).
    Unsupported(&'static str),
    /// Snapshot and pedal topology do not match.
    ShapeMismatch,
}

impl core::fmt::Display for SnapshotError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            SnapshotError::Unsupported(what) => {
                write!(f, "dynamic state not flat-captured: {what}")
            }
            SnapshotError::ShapeMismatch => {
                write!(f, "snapshot/pedal topology shape mismatch")
            }
        }
    }
}

/// Opaque dynamic-state snapshot of a [`CompiledPedal`].
///
/// Reuse one snapshot across captures ([`CompiledPedal::capture_state_into`])
/// to keep the hot path allocation-free.
pub struct PedalStateSnapshot {
    mode: SnapshotMode,
    scalars: Vec<Wave>,
    clone: Option<Box<CompiledPedal>>,
    stage_kinds: Vec<&'static str>,
}

impl PedalStateSnapshot {
    /// Storage mode chosen for the pedal this snapshot was taken from.
    pub fn mode(&self) -> SnapshotMode {
        self.mode
    }

    /// Number of dynamic scalars in the flat buffer (0 in clone mode).
    pub fn scalar_count(&self) -> usize {
        self.scalars.len()
    }

    /// Approximate bytes held by the flat buffer (clone mode: 0, the
    /// clone's heap footprint is not accounted).
    pub fn flat_bytes(&self) -> usize {
        self.scalars.len() * core::mem::size_of::<Wave>()
    }
}

// ── Capture/restore cursor helpers (crate-internal) ─────────────────────

pub(crate) fn push(buf: &mut Vec<Wave>, v: Wave) {
    buf.push(v);
}

pub(crate) fn push_slice(buf: &mut Vec<Wave>, vs: &[Wave]) {
    buf.extend_from_slice(vs);
}

pub(crate) fn push_bool(buf: &mut Vec<Wave>, v: bool) {
    buf.push(if v { 1.0 } else { 0.0 });
}

pub(crate) fn push_usize(buf: &mut Vec<Wave>, v: usize) {
    buf.push(v as Wave);
}

/// Sequential reader over a flat snapshot buffer.
pub(crate) struct RestoreCursor<'a> {
    data: &'a [Wave],
    idx: usize,
}

impl<'a> RestoreCursor<'a> {
    pub(crate) fn new(data: &'a [Wave]) -> Self {
        Self { data, idx: 0 }
    }

    pub(crate) fn take(&mut self) -> Result<Wave, SnapshotError> {
        let v = self
            .data
            .get(self.idx)
            .copied()
            .ok_or(SnapshotError::ShapeMismatch)?;
        self.idx += 1;
        Ok(v)
    }

    pub(crate) fn take_slice(&mut self, dst: &mut [Wave]) -> Result<(), SnapshotError> {
        if self.idx + dst.len() > self.data.len() {
            return Err(SnapshotError::ShapeMismatch);
        }
        dst.copy_from_slice(&self.data[self.idx..self.idx + dst.len()]);
        self.idx += dst.len();
        Ok(())
    }

    pub(crate) fn take_bool(&mut self) -> Result<bool, SnapshotError> {
        Ok(self.take()? != 0.0)
    }

    pub(crate) fn take_usize(&mut self) -> Result<usize, SnapshotError> {
        Ok(self.take()? as usize)
    }

    pub(crate) fn finish(&self) -> Result<(), SnapshotError> {
        if self.idx == self.data.len() {
            Ok(())
        } else {
            Err(SnapshotError::ShapeMismatch)
        }
    }
}

/// Capture a `RuntimeState` (physical one-port states + wave cache).
pub(crate) fn capture_runtime_state(
    state: &crate::boundary_math::RuntimeState,
    buf: &mut Vec<Wave>,
) {
    for s in &state.states {
        match s {
            crate::boundary_math::OnePortState::CapacitorVoltage(v)
            | crate::boundary_math::OnePortState::InductorScaledCurrent(v) => push(buf, *v),
        }
    }
    for c in &state.wave_cache {
        push(buf, c.wave_state);
        push(buf, c.previous_reflected);
    }
}

pub(crate) fn restore_runtime_state(
    state: &mut crate::boundary_math::RuntimeState,
    cur: &mut RestoreCursor<'_>,
) -> Result<(), SnapshotError> {
    for s in &mut state.states {
        let v = cur.take()?;
        *s = match s {
            crate::boundary_math::OnePortState::CapacitorVoltage(_) => {
                crate::boundary_math::OnePortState::CapacitorVoltage(v)
            }
            crate::boundary_math::OnePortState::InductorScaledCurrent(_) => {
                crate::boundary_math::OnePortState::InductorScaledCurrent(v)
            }
        };
    }
    for c in &mut state.wave_cache {
        c.wave_state = cur.take()?;
        c.previous_reflected = cur.take()?;
    }
    Ok(())
}

// ── Pedal-level capture/restore ─────────────────────────────────────────

fn pedal_unsupported(pedal: &CompiledPedal) -> Option<&'static str> {
    if !pedal.push_pull_stages.is_empty() {
        return Some("push-pull stages");
    }
    if !pedal.lfos.is_empty() {
        return Some("LFO modulation");
    }
    if !pedal.envelopes.is_empty() {
        return Some("envelope modulation");
    }
    if !pedal.bbds.is_empty() {
        return Some("BBD delay lines");
    }
    if !pedal.delay_lines.is_empty() {
        return Some("delay lines");
    }
    if !pedal.springs.is_empty() {
        return Some("spring reverb");
    }
    if !pedal.vcos.is_empty() {
        return Some("VCO bindings");
    }
    if !pedal.vcas.is_empty() {
        return Some("VCA bindings");
    }
    if pedal.thermal.is_some() {
        return Some("thermal model");
    }
    if pedal.power_supply.is_some() {
        return Some("power supply sag");
    }
    if !pedal.sidechains.is_empty() {
        return Some("sidechain processors");
    }
    if !pedal.subcircuit_processors.is_empty() {
        return Some("subcircuit processors");
    }
    if !pedal.triggers.is_empty() {
        return Some("trigger sources");
    }
    if pedal.detector_led_coupling.is_some() {
        return Some("detector LED coupling");
    }
    None
}

fn capture_pedal(pedal: &CompiledPedal, buf: &mut Vec<Wave>) -> Result<(), SnapshotError> {
    if let Some(what) = pedal_unsupported(pedal) {
        return Err(SnapshotError::Unsupported(what));
    }
    buf.clear();
    // Pedal-level scalars that process() reads/writes.
    push(buf, pedal.pre_gain);
    push(buf, pedal.output_gain);
    push(buf, pedal.supply_voltage);
    push(buf, pedal.base_grid_bias);
    push(buf, pedal.bbd_wet_mix);
    push_usize(buf, pedal.multi_nl_recompute_counter as usize);
    push_bool(buf, pedal.initialized);
    pedal.rail_sat_oversampler.capture_state(buf);
    match &pedal.input_loading {
        Some(l) => {
            push_bool(buf, true);
            push(buf, l.snapshot_lpf_state());
        }
        None => push_bool(buf, false),
    }
    match &pedal.output_loading {
        Some(l) => {
            push_bool(buf, true);
            push(buf, l.snapshot_lpf_state());
        }
        None => push_bool(buf, false),
    }
    match &pedal.output_dc_block {
        Some((a1, b0, y_prev, x_prev)) => {
            push_bool(buf, true);
            push(buf, *a1);
            push(buf, *b0);
            push(buf, *y_prev);
            push(buf, *x_prev);
        }
        None => push_bool(buf, false),
    }
    for s in &pedal.pot_smoothers {
        push(buf, s.target);
        push(buf, s.current);
    }
    for w in &pedal.wiper_dividers {
        push(buf, w.position);
    }
    for (_, v) in &pedal.node_signals {
        push(buf, *v);
    }
    push_slice(buf, &pedal.port_values);
    for p in &pedal.internal_ports {
        push(buf, p.prev_value);
    }
    push_slice(buf, &pedal.subcircuit_outputs);
    for stage in &pedal.opamp_stages {
        stage.opamp.capture_state(buf);
    }
    for stage in &pedal.stages {
        stage.capture_state(buf)?;
    }
    Ok(())
}

fn restore_pedal(pedal: &mut CompiledPedal, data: &[Wave]) -> Result<(), SnapshotError> {
    let mut cur = RestoreCursor::new(data);
    pedal.pre_gain = cur.take()?;
    pedal.output_gain = cur.take()?;
    pedal.supply_voltage = cur.take()?;
    pedal.base_grid_bias = cur.take()?;
    pedal.bbd_wet_mix = cur.take()?;
    pedal.multi_nl_recompute_counter = cur.take_usize()? as u32;
    pedal.initialized = cur.take_bool()?;
    pedal.rail_sat_oversampler.restore_state(&mut cur)?;
    if cur.take_bool()? {
        let v = cur.take()?;
        match &mut pedal.input_loading {
            Some(l) => l.restore_lpf_state(v),
            None => return Err(SnapshotError::ShapeMismatch),
        }
    }
    if cur.take_bool()? {
        let v = cur.take()?;
        match &mut pedal.output_loading {
            Some(l) => l.restore_lpf_state(v),
            None => return Err(SnapshotError::ShapeMismatch),
        }
    }
    if cur.take_bool()? {
        let a1 = cur.take()?;
        let b0 = cur.take()?;
        let y_prev = cur.take()?;
        let x_prev = cur.take()?;
        pedal.output_dc_block = Some((a1, b0, y_prev, x_prev));
    } else {
        pedal.output_dc_block = None;
    }
    for s in &mut pedal.pot_smoothers {
        s.target = cur.take()?;
        s.current = cur.take()?;
    }
    for w in &mut pedal.wiper_dividers {
        w.position = cur.take()?;
    }
    for (_, v) in &mut pedal.node_signals {
        *v = cur.take()?;
    }
    cur.take_slice(&mut pedal.port_values)?;
    for p in &mut pedal.internal_ports {
        p.prev_value = cur.take()?;
    }
    cur.take_slice(&mut pedal.subcircuit_outputs)?;
    for stage in &mut pedal.opamp_stages {
        stage.opamp.restore_state(&mut cur)?;
    }
    for stage in &mut pedal.stages {
        stage.restore_state(&mut cur)?;
    }
    cur.finish()
}

impl CompiledPedal {
    /// Snapshot mode this pedal would use (flat vs clone fallback).
    pub fn snapshot_mode(&self) -> SnapshotMode {
        let mut scratch = Vec::new();
        match capture_pedal(self, &mut scratch) {
            Ok(()) => SnapshotMode::Flat,
            Err(_) => SnapshotMode::CloneFallback,
        }
    }

    /// Capture current dynamic state into a new snapshot.
    pub fn state_snapshot(&self) -> PedalStateSnapshot {
        let mut snap = PedalStateSnapshot {
            mode: SnapshotMode::Flat,
            scalars: Vec::new(),
            clone: None,
            stage_kinds: self.stages.iter().map(Stage::graph_kind).collect(),
        };
        self.capture_state_into(&mut snap);
        snap
    }

    /// Capture current dynamic state into a reused snapshot buffer.
    ///
    /// Allocation-free in flat mode once the buffer has reached its
    /// steady size. If the pedal's structure changed so flat capture no
    /// longer applies, the snapshot converts to clone fallback.
    pub fn capture_state_into(&self, snap: &mut PedalStateSnapshot) {
        snap.stage_kinds.clear();
        snap.stage_kinds
            .extend(self.stages.iter().map(Stage::graph_kind));
        match capture_pedal(self, &mut snap.scalars) {
            Ok(()) => {
                snap.mode = SnapshotMode::Flat;
                snap.clone = None;
            }
            Err(_) => {
                snap.mode = SnapshotMode::CloneFallback;
                snap.scalars.clear();
                snap.clone = Some(Box::new(self.clone()));
            }
        }
    }

    /// Restore dynamic state from a snapshot taken from a pedal with the
    /// same compiled topology and control settings.
    ///
    /// After restore, forward processing is bit-identical to continuing
    /// from the captured state (flat mode; verified by regression tests
    /// on RAT/SOOT-class topologies).
    pub fn restore_state(&mut self, snap: &PedalStateSnapshot) -> Result<(), SnapshotError> {
        if self.stages.len() != snap.stage_kinds.len()
            || self
                .stages
                .iter()
                .map(Stage::graph_kind)
                .ne(snap.stage_kinds.iter().copied())
        {
            return Err(SnapshotError::ShapeMismatch);
        }
        match snap.mode {
            SnapshotMode::Flat => restore_pedal(self, &snap.scalars),
            SnapshotMode::CloneFallback => match &snap.clone {
                Some(clone) => {
                    *self = (**clone).clone();
                    Ok(())
                }
                None => Err(SnapshotError::ShapeMismatch),
            },
        }
    }
}

// Keep PedalProcessor in scope for trait-object users of this module's
// docs; the impl above is inherent.
#[allow(dead_code)]
fn _assert_processor(_: &dyn PedalProcessor) {}
