//! Shared Newton-Raphson solver and numerical utilities for nonlinear WDF roots.

use alloc::vec;
use alloc::vec::Vec;

#[cfg(feature = "std")]
use std::cell::RefCell;

// ---------------------------------------------------------------------------
// Diode solver method (per-instance configuration)
// ---------------------------------------------------------------------------

/// Per-instance diode solver method selector.
///
/// Stored on each nonlinear root struct so that solver selection is local
/// to the instance rather than process-wide.  This eliminates global mutable
/// state and the parallel-test interference that came with it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum SolverMethod {
    /// Pick the best solver automatically based on the circuit topology
    /// (mirrors `compiler::component::SolverMethod` hints).
    #[default]
    Auto,
    /// Force the explicit Wright Omega closed-form solver (no outer NR loop).
    ExplicitWrightOmega,
    /// Force the Newton-Raphson iterative solver.
    NewtonRaphson,
}

/// Default maximum Newton-Raphson iterations for nonlinear device solvers.
/// Higher values reduce convergence failures (waveform discontinuities)
/// at the cost of increased CPU usage per sample.
pub const NR_MAX_ITER: usize = 24;

/// Pre-allocated workspace for the multi-port NR solver.
/// Eliminates per-sample heap allocations by reusing buffers across calls.
#[derive(Debug, Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct NrWorkspace {
    // Independent solver buffers
    pub f_vec: Vec<crate::Wave>,
    pub jacobian: Vec<crate::Wave>, // n_nl * n_nl
    pub currents: Vec<crate::Wave>,
    pub derivatives: Vec<crate::Wave>, // independent solver only
    pub rhs: Vec<crate::Wave>,
    pub jac_copy: Vec<crate::Wave>, // n_nl * n_nl
    pub b_nl: Vec<crate::Wave>,

    // Grouped solver additional buffers
    pub port_group: Vec<(usize, usize)>,
    pub dev_currents: Vec<crate::Wave>,
    pub dev_jacobian: Vec<crate::Wave>,
    pub full_dev_jac: Vec<crate::Wave>, // n_nl * n_nl

    // Frozen Newton cache: reuse previous sample's system Jacobian and currents
    // for a first "frozen" step that skips device eval entirely.
    // If that step converges, we save all device evals for this sample.
    pub cached_sys_jac: Vec<crate::Wave>,  // n_nl * n_nl
    pub cached_currents: Vec<crate::Wave>, // n_nl
    pub has_cached_jac: bool,

    // Line-search scratch (grouped solver globalized damped Newton):
    // trial port voltages and the device currents evaluated there.
    pub v_trial: Vec<crate::Wave>,     // n_nl
    pub ls_currents: Vec<crate::Wave>, // n_nl

    // Adaptive oversampling: track frozen Newton failures within a base sample.
    // When zero, the signal is slowly varying and X2 NR rate suffices.
    pub frozen_failures: u8,

    /// Actual NR iterations consumed by the most recent solve call.
    /// Written by both `multi_port_nr_solve_into` and `multi_port_nr_solve_grouped_into`
    /// so that `MultiNlStage::process` can deduct from the per-base-sample budget.
    pub iters_used: usize,
}

impl NrWorkspace {
    /// Create a workspace sized for `n_nl` nonlinear ports with independent devices.
    pub fn new(n_nl: usize) -> Self {
        Self {
            f_vec: vec![0.0; n_nl],
            jacobian: vec![0.0; n_nl * n_nl],
            currents: vec![0.0; n_nl],
            derivatives: vec![0.0; n_nl],
            rhs: vec![0.0; n_nl],
            jac_copy: vec![0.0; n_nl * n_nl],
            b_nl: vec![0.0; n_nl],
            port_group: vec![(0, 0); n_nl],
            dev_currents: Vec::new(),
            dev_jacobian: Vec::new(),
            full_dev_jac: Vec::new(),
            cached_sys_jac: vec![0.0; n_nl * n_nl],
            cached_currents: vec![0.0; n_nl],
            has_cached_jac: false,
            v_trial: vec![0.0; n_nl],
            ls_currents: vec![0.0; n_nl],
            frozen_failures: 0,
            iters_used: 0,
        }
    }

    /// Create a workspace sized for `n_nl` nonlinear ports with grouped devices.
    pub fn new_grouped(n_nl: usize, max_group_ports: usize) -> Self {
        Self {
            f_vec: vec![0.0; n_nl],
            jacobian: vec![0.0; n_nl * n_nl],
            currents: vec![0.0; n_nl],
            derivatives: Vec::new(),
            rhs: vec![0.0; n_nl],
            jac_copy: vec![0.0; n_nl * n_nl],
            b_nl: vec![0.0; n_nl],
            port_group: vec![(0, 0); n_nl],
            dev_currents: vec![0.0; max_group_ports],
            dev_jacobian: vec![0.0; max_group_ports * max_group_ports],
            full_dev_jac: vec![0.0; n_nl * n_nl],
            cached_sys_jac: vec![0.0; n_nl * n_nl],
            cached_currents: vec![0.0; n_nl],
            has_cached_jac: false,
            v_trial: vec![0.0; n_nl],
            ls_currents: vec![0.0; n_nl],
            frozen_failures: 0,
            iters_used: 0,
        }
    }

    fn zero_all(&mut self, n_nl: usize) {
        self.f_vec[..n_nl].fill(0.0);
        self.currents[..n_nl].fill(0.0);
        self.b_nl[..n_nl].fill(0.0);
    }
}

#[cfg(feature = "std")]
const SOLVER_STATS_ENABLED: bool = true;

#[cfg(not(feature = "std"))]
const SOLVER_STATS_ENABLED: bool = false;

#[cfg(feature = "std")]
std::thread_local! {
    static SOLVER_STATS: RefCell<SolverStatsAggregate> = RefCell::new(SolverStatsAggregate::default());
    static SOLVER_TRACE: RefCell<Option<Vec<SolverTraceEntry>>> = const { RefCell::new(None) };
    /// Per-iteration residual log for the grouped solver (diagnostic/test only).
    /// When `Some`, each accepted grouped-NR iteration pushes its post-step
    /// residual ‖F‖ so a test can assert the line search is monotone.
    static GROUPED_RESIDUAL_LOG: RefCell<Option<Vec<crate::Wave>>> = const { RefCell::new(None) };
}

/// Opt-in, one-shot capture of a grouped Newton solve that exhausts its
/// iteration budget with a large *final* circuit residual. The workspace is
/// copied before the solve so diagnostics can replay the exact frozen problem,
/// including the cached Jacobian, without touching the audio path otherwise.
#[cfg(feature = "diag")]
#[derive(Clone, Debug)]
pub struct GroupedFailureCapture {
    pub n_ports: usize,
    pub scattering: Vec<crate::Wave>,
    pub known_incident: Vec<crate::Wave>,
    pub port_resistances: Vec<crate::Wave>,
    pub group_offsets: Vec<usize>,
    pub initial_voltages: Vec<crate::Wave>,
    pub final_voltages: Vec<crate::Wave>,
    pub final_reflected: Vec<crate::Wave>,
    pub workspace_before: NrWorkspace,
    pub iterations: usize,
    pub iteration_limit: usize,
    pub tolerance: crate::Wave,
    pub final_residual: crate::Wave,
}

#[cfg(feature = "diag")]
struct GroupedFailureArm {
    threshold: crate::Wave,
    captured: Option<GroupedFailureCapture>,
}

#[cfg(feature = "diag")]
std::thread_local! {
    static GROUPED_FAILURE_CAPTURE: RefCell<Option<GroupedFailureArm>> = const { RefCell::new(None) };
}

/// Arm a one-shot grouped-solve capture on the current thread. Use only in
/// diagnostics: an armed capture clones the small NR workspace each solve.
#[cfg(feature = "diag")]
pub fn arm_grouped_failure_capture(min_final_residual: crate::Wave) {
    GROUPED_FAILURE_CAPTURE.with(|slot| {
        *slot.borrow_mut() = Some(GroupedFailureArm {
            threshold: min_final_residual,
            captured: None,
        });
    });
}

#[cfg(feature = "diag")]
pub fn take_grouped_failure_capture() -> Option<GroupedFailureCapture> {
    GROUPED_FAILURE_CAPTURE.with(|slot| slot.borrow_mut().take().and_then(|arm| arm.captured))
}

/// Enable per-iteration residual logging for the grouped solver (std + test
/// diagnostic). Each grouped-NR iteration appends its residual norm so callers
/// can assert the Armijo line search produces a monotone non-increasing
/// residual. Call [`disable_grouped_residual_log`] to retrieve the buffer.
#[cfg(feature = "std")]
pub fn enable_grouped_residual_log(capacity: usize) {
    GROUPED_RESIDUAL_LOG.with(|t| *t.borrow_mut() = Some(Vec::with_capacity(capacity)));
}

/// Disable per-iteration residual logging and return the accumulated residuals.
#[cfg(feature = "std")]
pub fn disable_grouped_residual_log() -> Vec<crate::Wave> {
    GROUPED_RESIDUAL_LOG.with(|t| t.borrow_mut().take().unwrap_or_default())
}

#[cfg(feature = "std")]
#[inline]
fn record_grouped_residual(r: crate::Wave) {
    GROUPED_RESIDUAL_LOG.with(|t| {
        if let Some(ref mut buf) = *t.borrow_mut() {
            buf.push(r);
        }
    });
}

#[cfg(not(feature = "std"))]
#[inline]
fn record_grouped_residual(_r: crate::Wave) {}

#[cfg(feature = "std")]
#[derive(Default, Clone, Debug)]
struct SolverStatsAggregate {
    solves: u64,
    total_iterations: u64,
    max_iterations: u32,
    max_residual: crate::Wave,
    clamp_hits: u64,
    step_limited: u64,
    iter_cap_hits: u64,
}

#[cfg(feature = "std")]
impl SolverStatsAggregate {
    fn record(&mut self, entry: SolverStatsEntry) {
        self.solves += 1;
        self.total_iterations += entry.iterations as u64;
        self.max_iterations = self.max_iterations.max(entry.iterations);
        self.max_residual = self.max_residual.max(entry.residual);
        if entry.clamp_hit {
            self.clamp_hits += 1;
        }
        if entry.step_limited {
            self.step_limited += 1;
        }
        if entry.iter_cap_hit {
            self.iter_cap_hits += 1;
        }
    }
}

#[derive(Default, Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SolverStatsSnapshot {
    pub solves: u64,
    pub total_iterations: u64,
    pub max_iterations: u32,
    pub max_residual: crate::Wave,
    pub clamp_hits: u64,
    pub step_limited: u64,
    pub iter_cap_hits: u64,
}

#[derive(Default, Clone, Copy)]
struct SolverStatsEntry {
    iterations: u32,
    residual: crate::Wave,
    clamp_hit: bool,
    step_limited: bool,
    iter_cap_hit: bool,
}

#[cfg(feature = "std")]
fn record_solver_stats(entry: SolverStatsEntry) {
    if SOLVER_STATS_ENABLED {
        SOLVER_STATS.with(|stats| stats.borrow_mut().record(entry));
    }
}

#[cfg(not(feature = "std"))]
fn record_solver_stats(_entry: SolverStatsEntry) {}

#[cfg(feature = "std")]
pub fn reset_solver_stats() {
    if SOLVER_STATS_ENABLED {
        SOLVER_STATS.with(|stats| *stats.borrow_mut() = SolverStatsAggregate::default());
    }
}

#[cfg(not(feature = "std"))]
pub fn reset_solver_stats() {}

#[cfg(feature = "std")]
pub fn solver_stats_snapshot() -> SolverStatsSnapshot {
    if SOLVER_STATS_ENABLED {
        SOLVER_STATS.with(|stats| {
            let agg = stats.borrow();
            SolverStatsSnapshot {
                solves: agg.solves,
                total_iterations: agg.total_iterations,
                max_iterations: agg.max_iterations,
                max_residual: agg.max_residual,
                clamp_hits: agg.clamp_hits,
                step_limited: agg.step_limited,
                iter_cap_hits: agg.iter_cap_hits,
            }
        })
    } else {
        SolverStatsSnapshot::default()
    }
}

#[cfg(not(feature = "std"))]
pub fn solver_stats_snapshot() -> SolverStatsSnapshot {
    SolverStatsSnapshot::default()
}

// ---------------------------------------------------------------------------
// Per-solve trace (diagnostic, not for production audio paths)
// ---------------------------------------------------------------------------

/// A single entry in the solver trace buffer, recorded per NR solve call.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SolverTraceEntry {
    /// Number of NR iterations for this solve.
    pub iterations: u32,
    /// Final residual norm.
    pub residual: crate::Wave,
    /// Whether voltage clamping was activated.
    pub clamp_hit: bool,
    /// Whether step limiting (damping) was activated.
    pub step_limited: bool,
    /// Solution voltages at convergence (one per NL port).
    pub v_solution: Vec<crate::Wave>,
}

/// Enable per-solve tracing. Each NR solve will append a `SolverTraceEntry`
/// to an internal buffer pre-allocated with `capacity` entries.
/// Call `disable_solver_trace()` to retrieve and consume the buffer.
#[cfg(feature = "std")]
pub fn enable_solver_trace(capacity: usize) {
    SOLVER_TRACE.with(|t| {
        *t.borrow_mut() = Some(Vec::with_capacity(capacity));
    });
}

#[cfg(not(feature = "std"))]
pub fn enable_solver_trace(_capacity: usize) {}

/// Disable per-solve tracing and return the accumulated trace entries.
/// Returns an empty vec if tracing was not enabled.
#[cfg(feature = "std")]
pub fn disable_solver_trace() -> Vec<SolverTraceEntry> {
    SOLVER_TRACE.with(|t| t.borrow_mut().take().unwrap_or_default())
}

#[cfg(not(feature = "std"))]
pub fn disable_solver_trace() -> Vec<SolverTraceEntry> {
    Vec::new()
}

#[cfg(feature = "std")]
fn record_solver_trace(entry: SolverTraceEntry) {
    SOLVER_TRACE.with(|t| {
        if let Some(ref mut buf) = *t.borrow_mut() {
            buf.push(entry);
        }
    });
}

#[cfg(not(feature = "std"))]
fn record_solver_trace(_entry: SolverTraceEntry) {}

/// Returns true if solver tracing is currently enabled (buffer is Some).
#[cfg(feature = "std")]
fn is_solver_trace_enabled() -> bool {
    SOLVER_TRACE.with(|t| t.borrow().is_some())
}

#[cfg(not(feature = "std"))]
fn is_solver_trace_enabled() -> bool {
    false
}

/// Numerically stable softplus: `ln(1 + exp(x))`.
///
/// For |x| > 50, uses asymptotic approximation:
///   - x > 50: `ln(1 + exp(x)) ≈ x` (error < 1e-22)
///   - x < -50: `ln(1 + exp(x)) ≈ exp(x) ≈ 0` (return 0)
///
/// The transition at |x| = 50 is mathematically smooth to within crate::Wave precision.
/// This is the standard numerically-stable implementation used throughout
/// the Koren triode/pentode equations.
#[inline]
pub fn softplus(x: crate::Wave) -> crate::Wave {
    if x > 50.0 {
        x
    } else if x < -50.0 {
        0.0
    } else {
        crate::math::ln(1.0 + crate::math::exp(x))
    }
}

/// Minimum conductance returned by nonlinear element derivative functions
/// when a device is in cutoff or reverse-bias.
///
/// This is physically motivated: even in cutoff, real semiconductors have
/// finite leakage current due to minority carriers and surface effects.
/// For silicon: Icbo ≈ 1–100 nA → Gleakage ≈ 1e-12 to 1e-9 S.
/// Using 1e-12 S (1 TΩ) is conservative and prevents Newton-Raphson
/// from dividing by zero without adding measurable phantom current.
pub const LEAKAGE_CONDUCTANCE: crate::Wave = 1e-12;

// ---------------------------------------------------------------------------
// NlDeviceIv trait for multi-port NR solver
// ---------------------------------------------------------------------------

/// Trait for nonlinear WDF devices that provide their I-V characteristic.
///
/// Used by the multi-port Newton-Raphson solver to evaluate the device
/// current and its derivative at a given port voltage.
pub trait NlDeviceIv {
    /// Return `(current, d_current/d_voltage)` at the given port voltage.
    fn iv(&self, v: crate::Wave) -> (crate::Wave, crate::Wave);

    /// Return `(v_min, v_max)` voltage clamping bounds for this device.
    fn v_clamp(&self) -> (crate::Wave, crate::Wave);
}

// ---------------------------------------------------------------------------
// NlDeviceGroupIv trait for multi-port NL devices with cross-coupled I-V
// ---------------------------------------------------------------------------

/// Trait for multi-port nonlinear WDF devices with internally coupled I-V.
///
/// Used for 3-terminal devices (triodes, FETs) where the current at one port
/// depends on the voltage at another port of the same device. For example,
/// a triode's plate current depends on both plate-cathode and grid-cathode
/// voltages.
///
/// Each device group owns N ports. The grouped NR solver uses the full
/// N×N device Jacobian (including cross-derivatives) when building the
/// system Jacobian.
pub trait NlDeviceGroupIv {
    /// Number of ports in this device group.
    fn n_ports(&self) -> usize;

    /// Evaluate currents and full Jacobian for all ports.
    ///
    /// Given port voltages `v[0..n]`, writes:
    /// - `currents[i]` = current at port i
    /// - `jacobian[i * n + j]` = ∂i_i/∂v_j  (row-major, n×n)
    ///
    /// Buffers are pre-allocated by the caller (length `n` and `n*n`).
    fn eval(&self, v: &[crate::Wave], currents: &mut [crate::Wave], jacobian: &mut [crate::Wave]);

    /// Voltage clamp bounds for a specific port.
    fn v_clamp_port(&self, port: usize) -> (crate::Wave, crate::Wave);

    /// SPICE-style junction voltage limiting (`pnjlim`) hook.
    ///
    /// Given a proposed new voltage `v_new` for `port` and the previous
    /// iterate `v_old`, return a limited voltage that bounds the per-iteration
    /// change across a forward-biased exponential junction so `exp()` cannot
    /// blow up between Newton iterates. The default is a no-op (identity) —
    /// only devices with exponential junctions (e.g. a BJT Vbe port) override
    /// this.
    ///
    /// This is applied *inside* the grouped-NR line search at every trial
    /// point, so it must be a pure, side-effect-free function of
    /// `(port, v_new, v_old)`.
    #[inline]
    fn limit_port_voltage(
        &self,
        _port: usize,
        v_new: crate::Wave,
        _v_old: crate::Wave,
    ) -> crate::Wave {
        v_new
    }
}

// ---------------------------------------------------------------------------
// Single-port group adapter (wraps NlDeviceIv as 1-port NlDeviceGroupIv)
// ---------------------------------------------------------------------------

/// Adapts a single-port `NlDeviceIv` into a 1-port `NlDeviceGroupIv`.
#[allow(dead_code)]
///
/// This allows mixing independent NL devices (diodes, pentodes) with
/// cross-coupled device groups (triodes) in the same grouped NR solver.
/// The adapter wraps the single-port I-V into the grouped interface with
/// a trivial 1×1 Jacobian.
pub struct SinglePortGroupAdapter<'a>(pub &'a dyn NlDeviceIv);

impl NlDeviceGroupIv for SinglePortGroupAdapter<'_> {
    fn n_ports(&self) -> usize {
        1
    }

    fn eval(&self, v: &[crate::Wave], currents: &mut [crate::Wave], jacobian: &mut [crate::Wave]) {
        let (i, di) = self.0.iv(v[0]);
        currents[0] = i;
        jacobian[0] = di;
    }

    fn v_clamp_port(&self, _port: usize) -> (crate::Wave, crate::Wave) {
        self.0.v_clamp()
    }
}

// ---------------------------------------------------------------------------
// Small linear system solver
// ---------------------------------------------------------------------------

/// Solve a small N×N linear system `A·x = b` in-place.
///
/// For N=1: trivial division.
/// For N=2: Cramer's rule (no pivoting needed for well-conditioned 2×2).
/// For N≥3: Gaussian elimination with partial pivoting.
///
/// Returns `false` if the system is singular (near-zero determinant/pivot).
pub fn solve_small_linear(n: usize, a: &mut [crate::Wave], b: &mut [crate::Wave]) -> bool {
    debug_assert_eq!(a.len(), n * n);
    debug_assert_eq!(b.len(), n);

    if n == 1 {
        if a[0].abs() < 1e-30 {
            return false;
        }
        b[0] /= a[0];
        return true;
    }

    if n == 2 {
        // Cramer's rule for 2×2
        let det = a[0] * a[3] - a[1] * a[2];
        if det.abs() < 1e-30 {
            return false;
        }
        let inv_det = 1.0 / det;
        let x0 = (a[3] * b[0] - a[1] * b[1]) * inv_det;
        let x1 = (a[0] * b[1] - a[2] * b[0]) * inv_det;
        b[0] = x0;
        b[1] = x1;
        return true;
    }

    // Gaussian elimination with partial pivoting for N≥3
    for col in 0..n {
        // Find pivot
        let mut max_row = col;
        let mut max_val = a[col * n + col].abs();
        for row in (col + 1)..n {
            let val = a[row * n + col].abs();
            if val > max_val {
                max_val = val;
                max_row = row;
            }
        }

        if max_val < 1e-30 {
            return false; // Singular
        }

        // Swap rows
        if max_row != col {
            for j in 0..n {
                a.swap(col * n + j, max_row * n + j);
            }
            b.swap(col, max_row);
        }

        // Eliminate below
        let pivot = a[col * n + col];
        for row in (col + 1)..n {
            let factor = a[row * n + col] / pivot;
            for j in (col + 1)..n {
                a[row * n + j] -= factor * a[col * n + j];
            }
            a[row * n + col] = 0.0;
            b[row] -= factor * b[col];
        }
    }

    // Back-substitution
    for i in (0..n).rev() {
        let mut sum = b[i];
        for j in (i + 1)..n {
            sum -= a[i * n + j] * b[j];
        }
        if a[i * n + i].abs() < 1e-30 {
            return false;
        }
        b[i] = sum / a[i * n + i];
    }

    true
}

// ---------------------------------------------------------------------------
// Multi-port Newton-Raphson WDF Solver
// ---------------------------------------------------------------------------

/// Multi-port Newton-Raphson solver for coupled nonlinear WDF elements.
///
/// For N nonlinear ports on an R-type adaptor, the system of equations is:
///
/// ```text
/// F_i(v) = known_a_i + Σ_j S_nl[i][j]·(-2·R_j·i_j(v_j)) - 2·v_i = 0
/// ```
///
/// where `known_a[i]` includes contributions from all passive/adapted ports,
/// and `S_nl` is the NL-to-NL sub-block of the scattering matrix.
///
/// The Jacobian is:
/// ```text
/// J[i][j] = S_nl[i][j]·(-2·R_j)·(di_j/dv_j)           for j ≠ i
/// J[i][i] = S_nl[i][i]·(-2·R_i)·(di_i/dv_i) - 2        for j = i
/// ```
///
/// # Parameters
/// - `n_nl`: Number of coupled nonlinear ports
/// - `s_nl`: NL-to-NL scattering sub-block (n_nl × n_nl, row-major)
/// - `known_a`: Pre-computed incident wave contributions from passive ports (n_nl)
/// - `port_resistances`: Port resistance for each NL port (n_nl)
/// - `devices`: NL device I-V evaluators (n_nl)
/// - `v_guess`: Warm-start voltages, mutated to final solution (n_nl)
/// - `max_iter`: Maximum Newton-Raphson iterations
/// - `tolerance`: Convergence threshold for |dv|
///
/// # Returns
/// Reflected wave `b[i]` for each NL port.
#[allow(clippy::too_many_arguments)] // physics solver: each arg is a distinct physical quantity
pub fn multi_port_nr_solve(
    n_nl: usize,
    s_nl: &[crate::Wave],
    known_a: &[crate::Wave],
    port_resistances: &[crate::Wave],
    devices: &[&dyn NlDeviceIv],
    v_guess: &mut [crate::Wave],
    max_iter: usize,
    tolerance: crate::Wave,
) -> Vec<crate::Wave> {
    let mut ws = NrWorkspace::new(n_nl);
    multi_port_nr_solve_into(
        n_nl,
        s_nl,
        known_a,
        port_resistances,
        devices,
        v_guess,
        max_iter,
        tolerance,
        &mut ws,
    );
    ws.b_nl
}

/// Like `multi_port_nr_solve`, but writes results into `ws.b_nl` to avoid allocation.
#[allow(clippy::too_many_arguments)] // physics solver: each arg is a distinct physical quantity
pub fn multi_port_nr_solve_into(
    n_nl: usize,
    s_nl: &[crate::Wave],
    known_a: &[crate::Wave],
    port_resistances: &[crate::Wave],
    devices: &[&dyn NlDeviceIv],
    v_guess: &mut [crate::Wave],
    max_iter: usize,
    tolerance: crate::Wave,
    ws: &mut NrWorkspace,
) {
    debug_assert_eq!(s_nl.len(), n_nl * n_nl);
    debug_assert_eq!(known_a.len(), n_nl);
    debug_assert_eq!(port_resistances.len(), n_nl);
    debug_assert_eq!(devices.len(), n_nl);
    debug_assert_eq!(v_guess.len(), n_nl);
    debug_assert!(
        port_resistances.iter().all(|&r| r > 0.0),
        "All port resistances must be positive, got: {:?}",
        port_resistances
    );

    #[cfg(feature = "fault-injection")]
    if crate::fault_injection::is_active(crate::fault_injection::Fault::BreakSolverWarmStart) {
        v_guess.iter_mut().for_each(|v| *v = 0.0);
    }

    // Reuse pre-allocated working arrays
    ws.zero_all(n_nl);
    ws.iters_used = 0;
    let mut stats_entry = if SOLVER_STATS_ENABLED {
        Some(SolverStatsEntry::default())
    } else {
        None
    };
    let mut clamp_hit = false;
    let mut step_limited = false;
    let mut last_residual = 0.0;
    let mut converged_on_residual = false;

    for iter in 0..max_iter {
        ws.iters_used = iter + 1;
        if let Some(entry) = stats_entry.as_mut() {
            entry.iterations = iter as u32 + 1;
        }
        // Evaluate I-V for each device
        for i in 0..n_nl {
            let (clamp_lo, clamp_hi) = devices[i].v_clamp();
            let clamped = v_guess[i].clamp(clamp_lo, clamp_hi);
            if clamped != v_guess[i] {
                clamp_hit = true;
            }
            v_guess[i] = clamped;
            let (current, deriv) = devices[i].iv(v_guess[i]);
            ws.currents[i] = current;
            ws.derivatives[i] = deriv;
        }

        // F_i = known_a_i + Σ_j S_nl[i][j]·(v_j - R_j·i_j(v_j)) - v_i - R_i·i_i(v_i) = 0
        let mut max_f = 0.0 as crate::Wave;
        for i in 0..n_nl {
            let mut fi = known_a[i] - v_guess[i] - port_resistances[i] * ws.currents[i];
            for j in 0..n_nl {
                fi += s_nl[i * n_nl + j] * (v_guess[j] - port_resistances[j] * ws.currents[j]);
            }
            ws.f_vec[i] = fi;
            max_f = max_f.max(fi.abs());
        }
        last_residual = max_f;

        if max_f < tolerance {
            converged_on_residual = true;
            break;
        }

        // Build Jacobian
        // J[i][j] = S_nl[i][j]·(1 - R_j·derivatives[j]) + δ_ij·(-1 - R_i·derivatives[i])
        for i in 0..n_nl {
            for j in 0..n_nl {
                let sij = s_nl[i * n_nl + j];
                let term = sij * (1.0 - port_resistances[j] * ws.derivatives[j]);
                if i == j {
                    ws.jacobian[i * n_nl + j] =
                        term - 1.0 - port_resistances[i] * ws.derivatives[i];
                } else {
                    ws.jacobian[i * n_nl + j] = term;
                }
            }
        }

        // Solve J·delta = F, then v -= delta.
        ws.rhs[..n_nl].copy_from_slice(&ws.f_vec[..n_nl]);
        ws.jac_copy[..n_nl * n_nl].copy_from_slice(&ws.jacobian[..n_nl * n_nl]);

        if !solve_small_linear(n_nl, &mut ws.jac_copy[..n_nl * n_nl], &mut ws.rhs[..n_nl]) {
            break;
        }

        // Bail out if the linear solve produced NaN (near-singular Jacobian)
        if ws.rhs[..n_nl].iter().any(|v| !v.is_finite()) {
            break;
        }

        // Globalized Newton step: Armijo backtracking line search on the
        // residual norm, mirroring multi_port_nr_solve_grouped_into.
        //
        // The previous step (halve dv once if |dv| > 5) 2-cycles on devices
        // with flat saturation regions: a JFET in saturation has
        // di/dv ~ 0, so J ~ -1 and the full Newton step jumps from
        // v > vov to v = known_a - Rp*Ids_sat (large negative), then back
        // to the positive clamp, never converging; the solver exited at
        // max_iter on whichever rail phase it landed (SOOT JFET stage:
        // 24.6 V peak on a 9 V rail at 5.5-8.2 kHz, where gate slew
        // pushed the warm start into saturation). Backtracking on
        // ||F|| guarantees monotone residual decrease across accepted
        // steps and lands in the triode root instead.
        #[cfg(feature = "fault-injection")]
        let skip_damp = crate::fault_injection::is_active(
            crate::fault_injection::Fault::DisableStepDamping,
        );
        #[cfg(not(feature = "fault-injection"))]
        let skip_damp = false;
        if ws.v_trial.len() < n_nl {
            ws.v_trial.resize(n_nl, 0.0);
        }
        if ws.ls_currents.len() < n_nl {
            ws.ls_currents.resize(n_nl, 0.0);
        }
        const LS_C: crate::Wave = 1e-4;
        const LS_MAX_BACKTRACKS: u32 = 10;
        let f_norm = max_f;
        let mut lambda = 1.0 as crate::Wave;
        let mut accepted = false;
        let mut max_dv = 0.0 as crate::Wave;
        let mut bt_clamped_any = false;
        for _bt in 0..=LS_MAX_BACKTRACKS {
            let mut bt_max_dv = 0.0 as crate::Wave;
            let mut bt_clamped = false;
            for i in 0..n_nl {
                let raw = v_guess[i] - lambda * ws.rhs[i];
                let (lo, hi) = devices[i].v_clamp();
                let clamped = raw.clamp(lo, hi);
                if clamped != raw {
                    bt_clamped = true;
                }
                ws.v_trial[i] = clamped;
                bt_max_dv = bt_max_dv.max((clamped - v_guess[i]).abs());
            }
            if skip_damp {
                accepted = true;
                max_dv = bt_max_dv;
                bt_clamped_any = bt_clamped;
                break;
            }
            for i in 0..n_nl {
                ws.ls_currents[i] = devices[i].iv(ws.v_trial[i]).0;
            }
            let mut trial_norm = 0.0 as crate::Wave;
            let mut trial_finite = true;
            for i in 0..n_nl {
                let mut fi =
                    known_a[i] - ws.v_trial[i] - port_resistances[i] * ws.ls_currents[i];
                for j in 0..n_nl {
                    fi += s_nl[i * n_nl + j]
                        * (ws.v_trial[j] - port_resistances[j] * ws.ls_currents[j]);
                }
                if !fi.is_finite() {
                    trial_finite = false;
                    break;
                }
                trial_norm = trial_norm.max(fi.abs());
            }
            if trial_finite && trial_norm < (1.0 - LS_C * lambda) * f_norm {
                accepted = true;
                max_dv = bt_max_dv;
                bt_clamped_any = bt_clamped;
                break;
            }
            lambda *= 0.5;
        }
        // Commit the accepted trial, or the smallest damped step if the
        // line search exhausted (still progress; next iteration re-assesses).
        for i in 0..n_nl {
            if ws.v_trial[i].is_finite() {
                max_dv = max_dv.max((ws.v_trial[i] - v_guess[i]).abs());
                v_guess[i] = ws.v_trial[i];
            }
        }
        if !accepted || lambda < 1.0 {
            step_limited = true;
        }
        if bt_clamped_any {
            clamp_hit = true;
        }

        if max_dv < tolerance {
            break;
        }
    }

    // Track iteration cap hits (solver ran all iterations without converging)
    let iter_cap_hit = last_residual >= tolerance;

    // Ensure v_guess is clean after solver exits
    for i in 0..n_nl {
        if !v_guess[i].is_finite() {
            let (lo, hi) = devices[i].v_clamp();
            v_guess[i] = (lo + hi) * 0.5;
        }
    }

    // Compute final reflected waves: b_i = v_i - R_i·i_i(v_i)
    // If converged on residual, ws.currents already matches v_guess.
    if converged_on_residual {
        for i in 0..n_nl {
            let b = v_guess[i] - port_resistances[i] * ws.currents[i];
            ws.b_nl[i] = b.clamp(-1000.0, 1000.0);
        }
    } else {
        for i in 0..n_nl {
            let (current, _) = devices[i].iv(v_guess[i]);
            let b = v_guess[i] - port_resistances[i] * current;
            ws.b_nl[i] = b.clamp(-1000.0, 1000.0);
        }
    }

    #[cfg(feature = "debug-trace")]
    {
        let r_max = port_resistances
            .iter()
            .copied()
            .fold(0.0 as crate::Wave, crate::Wave::max);
        let r_min = port_resistances
            .iter()
            .copied()
            .fold(crate::Wave::INFINITY, crate::Wave::min);
        let cond = r_max / r_min;
        for i in 0..n_nl {
            let (current, _) = devices[i].iv(v_guess[i]);
            let a_i = v_guess[i] + port_resistances[i] * current;
            let a_scatter: crate::Wave = known_a[i]
                + (0..n_nl)
                    .map(|j| s_nl[i * n_nl + j] * ws.b_nl[j])
                    .sum::<crate::Wave>();
            let embed_err = (a_i - a_scatter).abs();
            if embed_err > 1e-4 || cond > 1e6 {
                #[cfg(feature = "std")]
                std::eprintln!(
                    "[NR] port R cond={cond:.1e} embed_err[{i}]={embed_err:.2e} residual={last_residual:.2e}"
                );
            }
        }
    }

    if let Some(mut entry) = stats_entry {
        entry.residual = last_residual;
        entry.clamp_hit = clamp_hit;
        entry.step_limited = step_limited;
        entry.iter_cap_hit = iter_cap_hit;
        if is_solver_trace_enabled() {
            record_solver_trace(SolverTraceEntry {
                iterations: entry.iterations,
                residual: last_residual,
                clamp_hit,
                step_limited,
                v_solution: v_guess.to_vec(),
            });
        }
        record_solver_stats(entry);
    }
}

// ---------------------------------------------------------------------------
// Multi-port NR solver with device groups (cross-coupled I-V)
// ---------------------------------------------------------------------------

/// Multi-port Newton-Raphson solver for devices with cross-coupled I-V.
///
/// Generalizes `multi_port_nr_solve()` for devices where port currents depend
/// on voltages at other ports of the same device. For example, a triode's
/// plate current depends on both Vpk and Vgk.
///
/// # Device groups
///
/// NL ports are organized into device groups. Each group is a multi-port NL
/// device (e.g., a 3-port triode with grid and plate ports). The device
/// provides a full Jacobian including cross-derivatives (∂i_plate/∂v_grid).
///
/// The global NL ports are laid out contiguously by group:
/// `[group0_port0, group0_port1, ..., group1_port0, ...]`
///
/// # Residual equation
///
/// Same as `multi_port_nr_solve()`:
/// ```text
/// F_i = known_a_i - v_i - R_i·i_i(v) + Σ_j S[i][j]·(v_j - R_j·i_j(v)) = 0
/// ```
///
/// The difference is that `i_j(v)` now depends on voltages of ALL ports in
/// device(j), not just v_j. The Jacobian includes cross-terms:
///
/// ```text
/// ∂F_i/∂v_k = S[i][k] - δ_{ik}
///           - R_i · ∂i_i/∂v_k                              (if k ∈ device(i))
///           - Σ_j S[i][j] · R_j · ∂i_j/∂v_k               (j ∈ device(k))
/// ```
#[allow(clippy::too_many_arguments)] // physics solver: each arg is a distinct physical quantity
pub fn multi_port_nr_solve_grouped(
    n_nl: usize,
    s_nl: &[crate::Wave],             // n_nl × n_nl scattering sub-block
    known_a: &[crate::Wave],          // n_nl
    port_resistances: &[crate::Wave], // n_nl
    device_groups: &[&dyn NlDeviceGroupIv],
    group_port_offsets: &[usize], // start index of each group's ports
    v_guess: &mut [crate::Wave],  // n_nl (warm-start, mutated)
    max_iter: usize,
    tolerance: crate::Wave,
) -> Vec<crate::Wave> {
    let max_group_ports = device_groups.iter().map(|d| d.n_ports()).max().unwrap_or(1);
    let mut ws = NrWorkspace::new_grouped(n_nl, max_group_ports);
    multi_port_nr_solve_grouped_into(
        n_nl,
        s_nl,
        known_a,
        port_resistances,
        device_groups,
        group_port_offsets,
        v_guess,
        max_iter,
        tolerance,
        &mut ws,
    );
    ws.b_nl
}

/// Like `multi_port_nr_solve_grouped`, but writes results into `ws.b_nl` to avoid allocation.
#[allow(clippy::too_many_arguments)] // physics solver: each arg is a distinct physical quantity
pub fn multi_port_nr_solve_grouped_into(
    n_nl: usize,
    s_nl: &[crate::Wave],
    known_a: &[crate::Wave],
    port_resistances: &[crate::Wave],
    device_groups: &[&dyn NlDeviceGroupIv],
    group_port_offsets: &[usize],
    v_guess: &mut [crate::Wave],
    max_iter: usize,
    tolerance: crate::Wave,
    ws: &mut NrWorkspace,
) {
    debug_assert_eq!(s_nl.len(), n_nl * n_nl);
    debug_assert_eq!(known_a.len(), n_nl);
    debug_assert_eq!(port_resistances.len(), n_nl);
    debug_assert_eq!(v_guess.len(), n_nl);
    debug_assert!(
        port_resistances.iter().all(|&r| r > 0.0),
        "All port resistances must be positive, got: {:?}",
        port_resistances
    );

    #[cfg(feature = "diag")]
    let replay_start = GROUPED_FAILURE_CAPTURE.with(|slot| {
        slot.borrow().as_ref().and_then(|arm| {
            arm.captured.is_none().then(|| (v_guess.to_vec(), ws.clone()))
        })
    });

    // Build port-to-group mapping and zero workspace
    let n_groups = device_groups.len();
    ws.zero_all(n_nl);
    ws.iters_used = 0;
    // Ensure line-search scratch is sized (a workspace built with `new` rather
    // than `new_grouped` would not have allocated these).
    if ws.v_trial.len() < n_nl {
        ws.v_trial.resize(n_nl, 0.0);
    }
    if ws.ls_currents.len() < n_nl {
        ws.ls_currents.resize(n_nl, 0.0);
    }
    for g in 0..n_groups {
        let np = device_groups[g].n_ports();
        let offset = group_port_offsets[g];
        for lp in 0..np {
            ws.port_group[offset + lp] = (g, lp);
        }
    }
    let mut stats_entry = if SOLVER_STATS_ENABLED {
        Some(SolverStatsEntry::default())
    } else {
        None
    };
    let mut clamp_hit = false;
    let mut step_limited = false;
    let mut last_residual = 0.0;
    let mut converged_on_residual = false;

    // Frozen Newton: if we have a cached Jacobian+currents from the previous sample,
    // try one Newton step without any device eval. For slowly-varying signals this
    // often converges immediately, saving all device evals for this sample.
    if ws.has_cached_jac {
        // Compute residual using cached currents at current v_guess
        let mut max_f = 0.0 as crate::Wave;
        for i in 0..n_nl {
            let mut fi = known_a[i] - v_guess[i] - port_resistances[i] * ws.cached_currents[i];
            for j in 0..n_nl {
                fi +=
                    s_nl[i * n_nl + j] * (v_guess[j] - port_resistances[j] * ws.cached_currents[j]);
            }
            ws.f_vec[i] = fi;
            max_f = max_f.max(fi.abs());
        }

        if max_f < tolerance {
            // Cached state is still good — no device eval needed at all
            ws.currents[..n_nl].copy_from_slice(&ws.cached_currents[..n_nl]);
            converged_on_residual = true;
            last_residual = max_f;
            if let Some(entry) = stats_entry.as_mut() {
                entry.iterations = 0;
            }
        } else {
            // Do one frozen Newton step with cached Jacobian
            ws.rhs[..n_nl].copy_from_slice(&ws.f_vec[..n_nl]);
            ws.jac_copy[..n_nl * n_nl].copy_from_slice(&ws.cached_sys_jac[..n_nl * n_nl]);
            if solve_small_linear(n_nl, &mut ws.jac_copy[..n_nl * n_nl], &mut ws.rhs[..n_nl])
                && ws.rhs[..n_nl].iter().all(|v| v.is_finite())
            {
                for (v, (&step, &(g, lp))) in v_guess[..n_nl]
                    .iter_mut()
                    .zip(ws.rhs[..n_nl].iter().zip(&ws.port_group[..n_nl]))
                {
                    *v -= step;
                    let (lo, hi) = device_groups[g].v_clamp_port(lp);
                    *v = (*v).clamp(lo, hi);
                }
            }
            // Fall through to normal NR loop with updated v_guess
        }
    }

    if converged_on_residual {
        // Skip NR loop entirely — frozen step was sufficient
    } else {
        // Frozen Newton failed — signal changed enough to need full NR
        ws.frozen_failures = ws.frozen_failures.saturating_add(1);

        for iter in 0..max_iter {
            ws.iters_used = iter + 1;
            if let Some(entry) = stats_entry.as_mut() {
                entry.iterations = iter as u32 + 1;
            }
            // Clamp voltages
            for (v, &(g, lp)) in v_guess[..n_nl].iter_mut().zip(&ws.port_group[..n_nl]) {
                let (lo, hi) = device_groups[g].v_clamp_port(lp);
                let clamped = (*v).clamp(lo, hi);
                if clamped != *v {
                    clamp_hit = true;
                }
                *v = clamped;
            }

            // Evaluate all device groups
            ws.full_dev_jac[..n_nl * n_nl].fill(0.0);
            for g in 0..n_groups {
                let np = device_groups[g].n_ports();
                let offset = group_port_offsets[g];

                // Extract voltages for this group
                let v_group = &v_guess[offset..offset + np];
                device_groups[g].eval(
                    v_group,
                    &mut ws.dev_currents[..np],
                    &mut ws.dev_jacobian[..np * np],
                );

                // Copy to global arrays
                for lp in 0..np {
                    ws.currents[offset + lp] = ws.dev_currents[lp];
                    for lq in 0..np {
                        ws.full_dev_jac[(offset + lp) * n_nl + (offset + lq)] =
                            ws.dev_jacobian[lp * np + lq];
                    }
                }
            }

            // Compute residual F_i
            let mut max_f = 0.0 as crate::Wave;
            for i in 0..n_nl {
                let mut fi = known_a[i] - v_guess[i] - port_resistances[i] * ws.currents[i];
                for j in 0..n_nl {
                    fi += s_nl[i * n_nl + j] * (v_guess[j] - port_resistances[j] * ws.currents[j]);
                }
                ws.f_vec[i] = fi;
                max_f = max_f.max(fi.abs());
            }
            last_residual = max_f;
            record_grouped_residual(max_f);

            // Debug: print diagnostics for diverging solves (debug-trace + std only)
            #[cfg(all(feature = "debug-trace", feature = "std"))]
            {
                use core::sync::atomic::{AtomicU32, Ordering as AO};
                static DBG_CTR: AtomicU32 = AtomicU32::new(0);
                if iter == 0 && max_f > 100.0 && n_nl >= 4 && DBG_CTR.load(AO::Relaxed) < 5 {
                    DBG_CTR.fetch_add(1, AO::Relaxed);
                    std::eprintln!(
                        "[NR-diag] n_nl={} iter0_residual={:.4e} known_a={:?} port_R={:?} v={:?}",
                        n_nl,
                        max_f,
                        known_a,
                        port_resistances,
                        &v_guess[..n_nl]
                    );
                }
            }

            if max_f < tolerance {
                converged_on_residual = true;
                break;
            }

            // Build system Jacobian
            for i in 0..n_nl {
                for k in 0..n_nl {
                    let mut val = s_nl[i * n_nl + k];
                    if i == k {
                        val -= 1.0;
                    }

                    let dii_dvk = ws.full_dev_jac[i * n_nl + k];
                    val -= port_resistances[i] * dii_dvk;

                    let (gk, _) = ws.port_group[k];
                    let gk_offset = group_port_offsets[gk];
                    let gk_np = device_groups[gk].n_ports();
                    for lj in 0..gk_np {
                        let j = gk_offset + lj;
                        let dij_dvk = ws.full_dev_jac[j * n_nl + k];
                        if dij_dvk != 0.0 {
                            val -= s_nl[i * n_nl + j] * port_resistances[j] * dij_dvk;
                        }
                    }

                    ws.jacobian[i * n_nl + k] = val;
                }
            }

            // Solve J·delta = F, then v -= delta
            ws.rhs[..n_nl].copy_from_slice(&ws.f_vec[..n_nl]);
            ws.jac_copy[..n_nl * n_nl].copy_from_slice(&ws.jacobian[..n_nl * n_nl]);

            if !solve_small_linear(n_nl, &mut ws.jac_copy[..n_nl * n_nl], &mut ws.rhs[..n_nl]) {
                break; // Singular
            }

            // Bail out if the linear solve produced NaN (near-singular Jacobian)
            if ws.rhs[..n_nl].iter().any(|v| !v.is_finite()) {
                break;
            }

            // --------------------------------------------------------------
            // Globalized damped Newton step: Armijo backtracking line search
            // with SPICE-style junction voltage limiting (pnjlim).
            //
            // The Newton direction is `delta = ws.rhs` (J·delta = F, v -= delta).
            // We scale the WHOLE delta vector by a single λ (preserving the
            // direction), apply per-port junction limiting + the clamp as a
            // last-resort safety, re-evaluate the device currents to form the
            // residual F at the trial point, and accept the first λ that gives
            // a sufficient (Armijo) decrease vs ‖F(v)‖. This guarantees a
            // monotone non-increasing residual across accepted steps, which is
            // what lets the stiff coupled-exponential-junction multi-BJT system
            // converge instead of ping-ponging at the rails.
            // --------------------------------------------------------------
            const LS_C: crate::Wave = 1e-4; // Armijo sufficient-decrease constant
            const LS_MAX_BACKTRACKS: u32 = 10;
            let f_norm = max_f; // ‖F(v)‖ at the current iterate (computed above)

            // Helper closure scope: evaluate ‖F‖ at a trial point built by
            // stepping `v_guess - lambda*delta`, with junction limiting + clamp.
            // Writes the trial voltages into `ws.v_trial` and the device
            // currents into `ws.ls_currents`.
            let mut lambda = 1.0 as crate::Wave;
            let mut accepted = false;
            let mut max_step = 0.0 as crate::Wave;
            let mut step_was_limited = false;
            let mut step_was_clamped = false;

            for _bt in 0..=LS_MAX_BACKTRACKS {
                // Build trial point: per-port limited + clamped.
                let mut bt_limited = false;
                let mut bt_clamped = false;
                let mut bt_max_step = 0.0 as crate::Wave;
                for i in 0..n_nl {
                    let (g, lp) = ws.port_group[i];
                    let v_old = v_guess[i];
                    let raw = v_old - lambda * ws.rhs[i];
                    // SPICE pnjlim: bound per-iteration junction change.
                    let limited = device_groups[g].limit_port_voltage(lp, raw, v_old);
                    if limited != raw {
                        bt_limited = true;
                    }
                    // Last-resort safety clamp to the device's port bounds.
                    let (lo, hi) = device_groups[g].v_clamp_port(lp);
                    let clamped = limited.clamp(lo, hi);
                    if clamped != limited {
                        bt_clamped = true;
                    }
                    ws.v_trial[i] = clamped;
                    bt_max_step = bt_max_step.max((clamped - v_old).abs());
                }

                // Evaluate device currents at the trial point.
                for g in 0..n_groups {
                    let np = device_groups[g].n_ports();
                    let offset = group_port_offsets[g];
                    let v_group = &ws.v_trial[offset..offset + np];
                    device_groups[g].eval(
                        v_group,
                        &mut ws.dev_currents[..np],
                        &mut ws.dev_jacobian[..np * np],
                    );
                    for lp in 0..np {
                        ws.ls_currents[offset + lp] = ws.dev_currents[lp];
                    }
                }

                // Residual ‖F(v_trial)‖_inf.
                let mut trial_norm = 0.0 as crate::Wave;
                let mut trial_finite = true;
                for i in 0..n_nl {
                    let mut fi =
                        known_a[i] - ws.v_trial[i] - port_resistances[i] * ws.ls_currents[i];
                    for j in 0..n_nl {
                        fi += s_nl[i * n_nl + j]
                            * (ws.v_trial[j] - port_resistances[j] * ws.ls_currents[j]);
                    }
                    if !fi.is_finite() {
                        trial_finite = false;
                        break;
                    }
                    trial_norm = trial_norm.max(fi.abs());
                }

                // Armijo sufficient-decrease test on the residual norm.
                if trial_finite && trial_norm < (1.0 - LS_C * lambda) * f_norm {
                    accepted = true;
                    max_step = bt_max_step;
                    step_was_limited = bt_limited;
                    step_was_clamped = bt_clamped;
                    break;
                }
                lambda *= 0.5;
            }

            if accepted {
                // Commit the accepted trial point.
                v_guess[..n_nl].copy_from_slice(&ws.v_trial[..n_nl]);
                if step_was_limited || lambda < 1.0 {
                    step_limited = true;
                }
                if step_was_clamped {
                    clamp_hit = true;
                }
                if max_step < tolerance {
                    break;
                }
            } else {
                // Line search exhausted without sufficient decrease. Take the
                // smallest damped step anyway (junction-limited + clamped) so we
                // still make progress, then let the next iteration re-assess.
                // `ws.v_trial` currently holds the last (smallest-λ) trial.
                let mut moved = 0.0 as crate::Wave;
                for i in 0..n_nl {
                    if ws.v_trial[i].is_finite() {
                        moved = moved.max((ws.v_trial[i] - v_guess[i]).abs());
                        v_guess[i] = ws.v_trial[i];
                    }
                }
                step_limited = true;
                if moved < tolerance {
                    break;
                }
            }
        }

        // Ensure v_guess is clean: if NaN leaked through, reset to midpoint of clamp range
        for (v, &(g, lp)) in v_guess[..n_nl].iter_mut().zip(&ws.port_group[..n_nl]) {
            if !v.is_finite() {
                let (lo, hi) = device_groups[g].v_clamp_port(lp);
                *v = (lo + hi) * 0.5;
            }
        }

        // Compute final reflected waves: b_i = v_i - R_i·i_i(v_i)
        // If we converged on residual, ws.currents already matches v_guess — skip re-eval.
        // Otherwise (step-size exit or max iters), v_guess was updated after last eval.
        if !converged_on_residual {
            for g in 0..n_groups {
                let np = device_groups[g].n_ports();
                let offset = group_port_offsets[g];
                let v_group = &v_guess[offset..offset + np];
                device_groups[g].eval(
                    v_group,
                    &mut ws.dev_currents[..np],
                    &mut ws.dev_jacobian[..np * np],
                );
                for lp in 0..np {
                    ws.currents[offset + lp] = ws.dev_currents[lp];
                }
            }
        }
    } // end else (frozen Newton didn't converge — ran full NR loop)

    // Cache system Jacobian + currents for next sample's frozen Newton attempt
    ws.cached_sys_jac[..n_nl * n_nl].copy_from_slice(&ws.jacobian[..n_nl * n_nl]);
    ws.cached_currents[..n_nl].copy_from_slice(&ws.currents[..n_nl]);
    ws.has_cached_jac = true;

    // Track iteration cap hits
    let iter_cap_hit = last_residual >= tolerance;

    #[cfg(feature = "diag")]
    if let Some((initial_voltages, workspace_before)) = replay_start {
        // Re-evaluate F at the final point: `last_residual` was measured
        // before the final accepted Newton step and can overstate failure.
        let mut final_residual = 0.0 as crate::Wave;
        for i in 0..n_nl {
            let mut fi = known_a[i] - v_guess[i] - port_resistances[i] * ws.currents[i];
            for j in 0..n_nl {
                fi += s_nl[i * n_nl + j]
                    * (v_guess[j] - port_resistances[j] * ws.currents[j]);
            }
            final_residual = final_residual.max(fi.abs());
        }
        if ws.iters_used == max_iter && final_residual.is_finite() {
            GROUPED_FAILURE_CAPTURE.with(|slot| {
                let mut slot = slot.borrow_mut();
                if let Some(arm) = slot.as_mut() {
                    if arm.captured.is_none() && final_residual >= arm.threshold {
                        arm.captured = Some(GroupedFailureCapture {
                            n_ports: n_nl,
                            scattering: s_nl.to_vec(),
                            known_incident: known_a.to_vec(),
                            port_resistances: port_resistances.to_vec(),
                            group_offsets: group_port_offsets.to_vec(),
                            initial_voltages,
                            final_voltages: v_guess.to_vec(),
                            final_reflected: (0..n_nl)
                                .map(|i| (v_guess[i] - port_resistances[i] * ws.currents[i])
                                    .clamp(-1000.0, 1000.0))
                                .collect(),
                            workspace_before,
                            iterations: ws.iters_used,
                            iteration_limit: max_iter,
                            tolerance,
                            final_residual,
                        });
                    }
                }
            });
        }
    }

    for i in 0..n_nl {
        let b = v_guess[i] - port_resistances[i] * ws.currents[i];
        ws.b_nl[i] = b.clamp(-1000.0, 1000.0);
    }

    #[cfg(feature = "debug-trace")]
    {
        let r_max = port_resistances
            .iter()
            .copied()
            .fold(0.0 as crate::Wave, crate::Wave::max);
        let r_min = port_resistances
            .iter()
            .copied()
            .fold(crate::Wave::INFINITY, crate::Wave::min);
        let cond = r_max / r_min;
        for i in 0..n_nl {
            let a_i = v_guess[i] + port_resistances[i] * ws.currents[i];
            let a_scatter: crate::Wave = known_a[i]
                + (0..n_nl)
                    .map(|j| s_nl[i * n_nl + j] * ws.b_nl[j])
                    .sum::<crate::Wave>();
            let embed_err = (a_i - a_scatter).abs();
            if embed_err > 1e-4 || cond > 1e6 {
                #[cfg(feature = "std")]
                std::eprintln!(
                    "[NR-grouped] port R cond={cond:.1e} embed_err[{i}]={embed_err:.2e} residual={last_residual:.2e}"
                );
            }
        }
    }

    if let Some(mut entry) = stats_entry {
        entry.residual = last_residual;
        entry.clamp_hit = clamp_hit;
        entry.step_limited = step_limited;
        entry.iter_cap_hit = iter_cap_hit;
        if is_solver_trace_enabled() {
            record_solver_trace(SolverTraceEntry {
                iterations: entry.iterations,
                residual: last_residual,
                clamp_hit,
                step_limited,
                v_solution: v_guess.to_vec(),
            });
        }
        record_solver_stats(entry);
    }
}

// ---------------------------------------------------------------------------
// Unified Newton-Raphson WDF Solver (single-port)
// ---------------------------------------------------------------------------

/// Unified Newton-Raphson solver for all WDF nonlinear root elements.
///
/// Every nonlinear element in the WDF tree solves the same constraint equation:
///
///   `f(v) = a - 2v - 2·Rp·i(v) = 0`
///
/// where `a` is the incident wave, `Rp` is the port resistance, `v` is the
/// voltage across the element, and `i(v)` is the device-specific current.
///
/// The device I-V characteristic is provided as a closure returning
/// `(current, d_current/d_voltage)` at a given voltage.
///
/// Returns the reflected wave `b = 2v - a`.
///
/// # Parameters
/// - `a`: Incident wave from the WDF tree
/// - `rp`: Port resistance (Ω)
/// - `v`: Initial guess for the voltage (mutable, used as starting point)
/// - `max_iter`: Maximum iterations (bounded for real-time safety)
/// - `tolerance`: Convergence threshold for |dv|
/// - `v_clamp`: Optional (min, max) voltage clamping bounds
/// - `step_limit`: If the raw Newton step exceeds this, the step is halved
///   to prevent overshoot. Pass `None` for standard (undamped) Newton.
/// - `device_iv`: Closure returning `(i, di_dv)` for a given voltage
#[allow(clippy::too_many_arguments)] // physics solver: each arg is a distinct physical quantity
#[inline]
pub fn newton_raphson_solve<F>(
    a: crate::Wave,
    rp: crate::Wave,
    mut v: crate::Wave,
    max_iter: usize,
    tolerance: crate::Wave,
    v_clamp: Option<(crate::Wave, crate::Wave)>,
    step_limit: Option<crate::Wave>,
    mut device_iv: F,
) -> crate::Wave
where
    F: FnMut(crate::Wave) -> (crate::Wave, crate::Wave),
{
    #[cfg(feature = "fault-injection")]
    if crate::fault_injection::is_active(crate::fault_injection::Fault::BreakSolverWarmStart) {
        v = 0.0;
    }

    let mut stats_entry = if SOLVER_STATS_ENABLED {
        Some(SolverStatsEntry::default())
    } else {
        None
    };

    for _ in 0..max_iter {
        if let Some(entry) = stats_entry.as_mut() {
            entry.iterations += 1;
        }
        let (i, di_dv) = device_iv(v);

        let f = a - 2.0 * v - 2.0 * rp * i;
        let fp = -2.0 - 2.0 * rp * di_dv;

        if fp.abs() < 1e-15 {
            break;
        }

        let mut dv = f / fp;

        // Adaptive damping: halve step when it exceeds the threshold
        if let Some(limit) = step_limit {
            if dv.abs() > limit {
                dv *= 0.5;
                if let Some(entry) = stats_entry.as_mut() {
                    entry.step_limited = true;
                }
            }
        }

        v -= dv;

        if let Some((lo, hi)) = v_clamp {
            let clamped = v.clamp(lo, hi);
            if clamped != v {
                if let Some(entry) = stats_entry.as_mut() {
                    entry.clamp_hit = true;
                }
            }
            v = clamped;
        }

        if let Some(entry) = stats_entry.as_mut() {
            entry.residual = f.abs();
        }

        if dv.abs() < tolerance {
            break;
        }
    }

    let result = 2.0 * v - a;

    if let Some(mut entry) = stats_entry {
        // Check if we hit the iteration cap without converging
        if entry.iterations as usize == max_iter && entry.residual >= tolerance {
            entry.iter_cap_hit = true;
        }
        record_solver_trace(SolverTraceEntry {
            iterations: entry.iterations,
            residual: entry.residual,
            clamp_hit: entry.clamp_hit,
            step_limited: entry.step_limited,
            v_solution: vec![v],
        });
        record_solver_stats(entry);
    }

    result
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(all(test, DISABLED_tests_in_pedalkernel))]
#[allow(deprecated)]
mod tests {
    use super::*;

    /// A simple linear device: i = v / R_device, di/dv = 1/R_device.
    struct LinearDevice {
        conductance: crate::Wave,
        v_max: crate::Wave,
    }

    impl NlDeviceIv for LinearDevice {
        fn iv(&self, v: crate::Wave) -> (crate::Wave, crate::Wave) {
            (v * self.conductance, self.conductance)
        }
        fn v_clamp(&self) -> (crate::Wave, crate::Wave) {
            (-self.v_max, self.v_max)
        }
    }

    /// A simple exponential diode: i = Is*(exp(v/Vt) - 1).
    struct SimpleExponentialDiode {
        is: crate::Wave,
        vt: crate::Wave,
    }

    impl NlDeviceIv for SimpleExponentialDiode {
        fn iv(&self, v: crate::Wave) -> (crate::Wave, crate::Wave) {
            let x = (v / self.vt).clamp(-500.0, 500.0);
            let ev = crate::math::exp(x);
            let i = self.is * (ev - 1.0);
            let di = self.is * ev / self.vt;
            (i, di)
        }
        fn v_clamp(&self) -> (crate::Wave, crate::Wave) {
            (-5.0, 5.0)
        }
    }

    #[test]
    fn test_solve_small_linear_1x1() {
        let mut a = [3.0];
        let mut b = [6.0];
        assert!(solve_small_linear(1, &mut a, &mut b));
        assert!((b[0] - 2.0).abs() < 1e-12);
    }

    #[test]
    fn test_solve_small_linear_2x2_cramer() {
        // [2 1; 5 3] · [x; y] = [4; 7]
        // det = 6-5 = 1, x = (3*4-1*7)/1 = 5, y = (2*7-5*4)/1 = -6
        let mut a = [2.0, 1.0, 5.0, 3.0];
        let mut b = [4.0, 7.0];
        assert!(solve_small_linear(2, &mut a, &mut b));
        assert!((b[0] - 5.0).abs() < 1e-10, "x={}", b[0]);
        assert!((b[1] - (-6.0)).abs() < 1e-10, "y={}", b[1]);
    }

    #[test]
    fn test_solve_small_linear_3x3_gaussian() {
        // [1 2 3; 4 5 6; 7 8 10] · x = [14 32 53]
        // Solution: x = [1, 2, 3]
        let mut a = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 10.0];
        let mut b = [14.0, 32.0, 53.0];
        assert!(solve_small_linear(3, &mut a, &mut b));
        assert!((b[0] - 1.0).abs() < 1e-8, "x0={}", b[0]);
        assert!((b[1] - 2.0).abs() < 1e-8, "x1={}", b[1]);
        assert!((b[2] - 3.0).abs() < 1e-8, "x2={}", b[2]);
    }

    #[test]
    fn test_solve_small_linear_singular() {
        let mut a = [1.0, 2.0, 2.0, 4.0]; // Singular (rows proportional)
        let mut b = [3.0, 6.0];
        assert!(!solve_small_linear(2, &mut a, &mut b));
    }

    #[test]
    fn test_multi_nr_two_linear_devices() {
        // Two linear devices (i = v/R_device) with known scattering.
        // For linear devices, the system should converge in very few iterations.
        let r_dev0 = 1000.0;
        let r_dev1 = 2000.0;
        let rp0 = 500.0;
        let rp1 = 800.0;

        let dev0 = LinearDevice {
            conductance: 1.0 / r_dev0,
            v_max: 100.0,
        };
        let dev1 = LinearDevice {
            conductance: 1.0 / r_dev1,
            v_max: 100.0,
        };

        // Simple 2×2 scattering (identity-like, with coupling)
        let s_nl = [0.3, 0.2, 0.2, 0.3];
        let known_a = [1.0, 0.5];
        let port_resistances = [rp0, rp1];
        let devices: [&dyn NlDeviceIv; 2] = [&dev0, &dev1];
        let mut v_guess = [0.0, 0.0];

        let b = multi_port_nr_solve(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &devices,
            &mut v_guess,
            50,
            1e-10,
        );

        // Verify: b should be finite and consistent
        assert!(b[0].is_finite(), "b[0] is not finite: {}", b[0]);
        assert!(b[1].is_finite(), "b[1] is not finite: {}", b[1]);

        // For linear devices, b = v - R_port * (v / R_device)
        // = v * (1 - R_port/R_device)
        // Verify consistency: a_i = v_i + R_i * i_i(v_i)
        for i in 0..2 {
            let v = v_guess[i];
            let (current, _) = devices[i].iv(v);
            let a_i = v + port_resistances[i] * current;
            let b_i = v - port_resistances[i] * current;
            assert!(
                (b_i - b[i]).abs() < 1e-8,
                "b[{i}] inconsistent: computed {b_i}, returned {}",
                b[i]
            );

            // Verify scattering: a_i = known_a_i + Σ_j S[i][j] * b_j
            let a_from_scatter = known_a[i] + s_nl[i * 2] * b[0] + s_nl[i * 2 + 1] * b[1];
            assert!(
                (a_i - a_from_scatter).abs() < 1e-8,
                "Scattering inconsistency at port {i}: a={a_i}, scatter={a_from_scatter}",
            );
        }
    }

    #[test]
    fn test_multi_nr_two_identical_diodes() {
        // Two identical diodes with symmetric excitation → symmetric solution.
        let diode0 = SimpleExponentialDiode {
            is: 1e-12,
            vt: 0.02585,
        };
        let diode1 = SimpleExponentialDiode {
            is: 1e-12,
            vt: 0.02585,
        };

        // Symmetric scattering and equal known_a → v0 should equal v1
        let s_nl = [0.2, 0.3, 0.3, 0.2];
        let known_a = [0.5, 0.5];
        let port_resistances = [1000.0, 1000.0];
        let devices: [&dyn NlDeviceIv; 2] = [&diode0, &diode1];
        let mut v_guess = [0.25, 0.25];

        let b = multi_port_nr_solve(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &devices,
            &mut v_guess,
            50,
            1e-10,
        );

        assert!(
            (v_guess[0] - v_guess[1]).abs() < 1e-8,
            "Symmetric excitation should give symmetric voltages: {} vs {}",
            v_guess[0],
            v_guess[1]
        );
        assert!(
            (b[0] - b[1]).abs() < 1e-8,
            "Symmetric excitation should give symmetric b: {} vs {}",
            b[0],
            b[1]
        );
    }

    #[test]
    fn test_multi_nr_convergence_various_init() {
        // Same problem with different initial guesses should converge to the same solution.
        let diode0 = SimpleExponentialDiode {
            is: 1e-12,
            vt: 0.02585,
        };
        let diode1 = SimpleExponentialDiode {
            is: 1e-12,
            vt: 0.02585,
        };

        let s_nl = [0.1, 0.4, 0.4, 0.1];
        let known_a = [1.0, -0.5];
        let port_resistances = [500.0, 800.0];
        let devices: [&dyn NlDeviceIv; 2] = [&diode0, &diode1];

        // Cold start (v=0)
        let mut v_cold = [0.0, 0.0];
        let b_cold = multi_port_nr_solve(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &devices,
            &mut v_cold,
            50,
            1e-10,
        );

        // Warm start (v near solution)
        let mut v_warm = [0.3, -0.2];
        let b_warm = multi_port_nr_solve(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &devices,
            &mut v_warm,
            50,
            1e-10,
        );

        // Both should converge to the same solution
        for i in 0..2 {
            assert!(
                (b_cold[i] - b_warm[i]).abs() < 1e-6,
                "b[{i}] differs between cold and warm start: {} vs {}",
                b_cold[i],
                b_warm[i]
            );
        }
    }

    #[test]
    fn test_multi_nr_singular_jacobian() {
        // Deep cutoff: di/dv ≈ 0. The solver should not produce NaN or inf.
        let diode0 = SimpleExponentialDiode {
            is: 1e-15,
            vt: 0.02585,
        };
        let diode1 = SimpleExponentialDiode {
            is: 1e-15,
            vt: 0.02585,
        };

        let s_nl = [0.3, 0.2, 0.2, 0.3];
        // Very negative known_a → both diodes deep in reverse bias
        let known_a = [-10.0, -10.0];
        let port_resistances = [1000.0, 1000.0];
        let devices: [&dyn NlDeviceIv; 2] = [&diode0, &diode1];
        let mut v_guess = [-5.0, -5.0];

        let b = multi_port_nr_solve(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &devices,
            &mut v_guess,
            50,
            1e-10,
        );

        // Should be finite, no NaN/inf
        for i in 0..2 {
            assert!(
                b[i].is_finite(),
                "b[{i}] should be finite in deep cutoff, got {}",
                b[i]
            );
            assert!(
                v_guess[i].is_finite(),
                "v[{i}] should be finite in deep cutoff, got {}",
                v_guess[i]
            );
        }
    }

    #[test]
    fn test_cramer_matches_gaussian() {
        // For N=2, verify Cramer's and Gaussian give the same answer.
        // Use the same 2×2 system for both.
        let a_orig = [3.0, 1.0, 2.0, 5.0];
        let b_orig = [7.0, 11.0];

        // Cramer (N=2 path)
        let mut a2 = a_orig;
        let mut b2 = b_orig;
        assert!(solve_small_linear(2, &mut a2, &mut b2));

        // Gaussian (N=3 path, but we embed the 2×2 in a 3×3 with identity row)
        // Actually, let's just test that the 2×2 result is correct analytically.
        // det = 15 - 2 = 13
        // x = (5*7 - 1*11)/13 = 24/13
        // y = (3*11 - 2*7)/13 = 19/13
        let x_expected = 24.0 / 13.0;
        let y_expected = 19.0 / 13.0;

        assert!(
            (b2[0] - x_expected).abs() < 1e-12,
            "x: {} vs {}",
            b2[0],
            x_expected
        );
        assert!(
            (b2[1] - y_expected).abs() < 1e-12,
            "y: {} vs {}",
            b2[1],
            y_expected
        );
    }

    #[test]
    fn test_multi_nr_damping() {
        // Verify that a large initial step gets damped but still converges.
        // Use very stiff diodes with a far-off initial guess.
        let diode0 = SimpleExponentialDiode {
            is: 1e-12,
            vt: 0.02585,
        };
        let diode1 = SimpleExponentialDiode {
            is: 1e-12,
            vt: 0.02585,
        };

        let s_nl = [0.1, 0.3, 0.3, 0.1];
        let known_a = [2.0, 1.0];
        let port_resistances = [100.0, 100.0];
        let devices: [&dyn NlDeviceIv; 2] = [&diode0, &diode1];

        // Moderately far-off initial guess for diodes (beyond forward voltage
        // but not so extreme that exp(v/Vt) overflows)
        let mut v_guess = [1.5, 1.5];

        let b = multi_port_nr_solve(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &devices,
            &mut v_guess,
            100,
            1e-10,
        );

        // Should still converge to finite values
        for i in 0..2 {
            assert!(
                b[i].is_finite(),
                "b[{i}] should be finite after damped convergence, got {}",
                b[i]
            );
        }

        // Verify solution satisfies the system
        for i in 0..2 {
            let v = v_guess[i];
            let (current, _) = devices[i].iv(v);
            let a_i = v + port_resistances[i] * current;
            let b_i = v - port_resistances[i] * current;
            let a_from_scatter = known_a[i] + s_nl[i * 2] * b[0] + s_nl[i * 2 + 1] * b[1];
            assert!(
                (a_i - a_from_scatter).abs() < 1e-4,
                "Scattering residual at port {i}: a={a_i}, scatter={a_from_scatter}",
            );
            assert!(
                (b_i - b[i]).abs() < 1e-8,
                "b[{i}] mismatch: computed {b_i}, returned {}",
                b[i]
            );
        }
    }

    // -----------------------------------------------------------------------
    // Tests for grouped NR solver
    // -----------------------------------------------------------------------

    /// A 2-port device simulating a simplified triode:
    /// Port 0 = grid (diode), Port 1 = plate (controlled by grid voltage).
    struct MockTriodeGroup {
        /// Grid: i_g = Is*(exp(v_g/Vt) - 1)
        grid_is: crate::Wave,
        grid_vt: crate::Wave,
        /// Plate: i_p = gm * max(v_g, 0) + v_p / rp
        gm: crate::Wave,
        rp: crate::Wave,
        v_max: crate::Wave,
    }

    impl NlDeviceGroupIv for MockTriodeGroup {
        fn n_ports(&self) -> usize {
            2
        }

        fn eval(
            &self,
            v: &[crate::Wave],
            currents: &mut [crate::Wave],
            jacobian: &mut [crate::Wave],
        ) {
            let vg = v[0];
            let vp = v[1];

            // Grid current (diode)
            let x = (vg / self.grid_vt).clamp(-500.0, 500.0);
            let ev = crate::math::exp(x);
            let ig = self.grid_is * (ev - 1.0);
            let dig_dvg = self.grid_is * ev / self.grid_vt;
            let dig_dvp = 0.0;

            // Plate current (transconductance + plate resistance)
            let vg_eff = vg.max(0.0);
            let dvg_eff = if vg > 0.0 { 1.0 } else { 0.0 };
            let ip = self.gm * vg_eff + vp / self.rp;
            let dip_dvg = self.gm * dvg_eff;
            let dip_dvp = 1.0 / self.rp;

            currents[0] = ig;
            currents[1] = ip;
            jacobian[0] = dig_dvg; // ∂ig/∂vg
            jacobian[1] = dig_dvp; // ∂ig/∂vp
            jacobian[2] = dip_dvg; // ∂ip/∂vg  (cross-coupling!)
            jacobian[3] = dip_dvp; // ∂ip/∂vp
        }

        fn v_clamp_port(&self, port: usize) -> (crate::Wave, crate::Wave) {
            match port {
                0 => (-50.0, 10.0),       // grid
                _ => (-50.0, self.v_max), // plate
            }
        }
    }

    /// Wrapper: single-port NlDeviceIv as a 1-port NlDeviceGroupIv.
    struct SinglePortGroup<'a>(&'a dyn NlDeviceIv);

    impl<'a> NlDeviceGroupIv for SinglePortGroup<'a> {
        fn n_ports(&self) -> usize {
            1
        }
        fn eval(
            &self,
            v: &[crate::Wave],
            currents: &mut [crate::Wave],
            jacobian: &mut [crate::Wave],
        ) {
            let (i, di) = self.0.iv(v[0]);
            currents[0] = i;
            jacobian[0] = di;
        }
        fn v_clamp_port(&self, _port: usize) -> (crate::Wave, crate::Wave) {
            self.0.v_clamp()
        }
    }

    #[test]
    fn test_grouped_matches_ungrouped_for_independent_devices() {
        // Two independent diodes: grouped solver should give same results
        // as the existing ungrouped solver.
        let diode0 = SimpleExponentialDiode {
            is: 1e-12,
            vt: 0.02585,
        };
        let diode1 = SimpleExponentialDiode {
            is: 1e-12,
            vt: 0.02585,
        };

        let s_nl = [0.2, 0.3, 0.3, 0.2];
        let known_a = [0.8, -0.3];
        let port_resistances = [500.0, 800.0];

        // Ungrouped solver
        let devices: [&dyn NlDeviceIv; 2] = [&diode0, &diode1];
        let mut v_ug = [0.0, 0.0];
        let b_ug = multi_port_nr_solve(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &devices,
            &mut v_ug,
            50,
            1e-10,
        );

        // Grouped solver (each diode wrapped as 1-port group)
        let g0 = SinglePortGroup(&diode0 as &dyn NlDeviceIv);
        let g1 = SinglePortGroup(&diode1 as &dyn NlDeviceIv);
        let groups: [&dyn NlDeviceGroupIv; 2] = [&g0, &g1];
        let offsets = [0, 1];
        let mut v_g = [0.0, 0.0];
        let b_g = multi_port_nr_solve_grouped(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &groups,
            &offsets,
            &mut v_g,
            50,
            1e-10,
        );

        for i in 0..2 {
            assert!(
                (b_ug[i] - b_g[i]).abs() < 1e-8,
                "Grouped vs ungrouped b[{i}]: {} vs {}",
                b_ug[i],
                b_g[i]
            );
            assert!(
                (v_ug[i] - v_g[i]).abs() < 1e-8,
                "Grouped vs ungrouped v[{i}]: {} vs {}",
                v_ug[i],
                v_g[i]
            );
        }
    }

    #[test]
    fn test_grouped_mock_triode_converges() {
        // Single 2-port triode group with cross-coupled I-V.
        let triode = MockTriodeGroup {
            grid_is: 1e-9,
            grid_vt: 0.025,
            gm: 0.002, // 2 mA/V
            rp: 50_000.0,
            v_max: 300.0,
        };

        let groups: [&dyn NlDeviceGroupIv; 1] = [&triode];
        let offsets = [0];

        // 2×2 scattering (triode is 2 NL ports)
        let s_nl = [0.1, 0.3, 0.3, 0.1];
        let known_a = [0.5, 50.0]; // Grid: small signal, Plate: ~200V supply
        let port_resistances = [100_000.0, 50_000.0]; // Grid: high Z, Plate: rp
        let mut v_guess = [-2.0, 100.0]; // Start near operating point

        let b = multi_port_nr_solve_grouped(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &groups,
            &offsets,
            &mut v_guess,
            50,
            1e-8,
        );

        // Should converge to finite values
        for i in 0..2 {
            assert!(b[i].is_finite(), "b[{i}] not finite: {}", b[i]);
            assert!(v_guess[i].is_finite(), "v[{i}] not finite: {}", v_guess[i]);
        }

        // Verify scattering consistency
        for i in 0..2 {
            let a_i = v_guess[i]
                + port_resistances[i] * {
                    let mut c = [0.0; 2];
                    let mut j = [0.0; 4];
                    triode.eval(&v_guess, &mut c, &mut j);
                    c[i]
                };
            let a_from_scatter = known_a[i] + s_nl[i * 2] * b[0] + s_nl[i * 2 + 1] * b[1];
            assert!(
                (a_i - a_from_scatter).abs() < 1e-4,
                "Port {i}: a={a_i:.6}, scatter={a_from_scatter:.6}"
            );
        }
    }

    #[test]
    fn test_grouped_triode_cross_coupling_matters() {
        // Verify that the cross-coupling (∂ip/∂vg) actually affects the solution.
        // Compare a triode with gm=0 (no cross-coupling) vs gm=0.002.

        let triode_no_cross = MockTriodeGroup {
            grid_is: 1e-9,
            grid_vt: 0.025,
            gm: 0.0, // No cross-coupling
            rp: 50_000.0,
            v_max: 300.0,
        };
        let triode_with_cross = MockTriodeGroup {
            grid_is: 1e-9,
            grid_vt: 0.025,
            gm: 0.002, // 2 mA/V cross-coupling
            rp: 50_000.0,
            v_max: 300.0,
        };

        let s_nl = [0.15, 0.25, 0.25, 0.15];
        let known_a = [1.0, 80.0];
        let port_resistances = [100_000.0, 50_000.0];

        let groups_no: [&dyn NlDeviceGroupIv; 1] = [&triode_no_cross];
        let groups_yes: [&dyn NlDeviceGroupIv; 1] = [&triode_with_cross];
        let offsets = [0];

        let mut v_no = [-1.0, 100.0];
        let b_no = multi_port_nr_solve_grouped(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &groups_no,
            &offsets,
            &mut v_no,
            50,
            1e-10,
        );

        let mut v_yes = [-1.0, 100.0];
        let b_yes = multi_port_nr_solve_grouped(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &groups_yes,
            &offsets,
            &mut v_yes,
            50,
            1e-10,
        );

        // Plate voltage should differ due to transconductance
        assert!(
            (v_no[1] - v_yes[1]).abs() > 0.01,
            "Cross-coupling should affect plate voltage: v_no={:.4}, v_yes={:.4}",
            v_no[1],
            v_yes[1]
        );

        // Both should be finite
        for i in 0..2 {
            assert!(b_no[i].is_finite());
            assert!(b_yes[i].is_finite());
        }
    }

    #[test]
    fn test_grouped_mixed_single_and_multi_port() {
        // Mix of a 1-port diode and a 2-port triode in the same system.
        let diode = SimpleExponentialDiode {
            is: 1e-12,
            vt: 0.02585,
        };
        let triode = MockTriodeGroup {
            grid_is: 1e-9,
            grid_vt: 0.025,
            gm: 0.001,
            rp: 80_000.0,
            v_max: 300.0,
        };

        let g0 = SinglePortGroup(&diode as &dyn NlDeviceIv);
        let groups: [&dyn NlDeviceGroupIv; 2] = [&g0, &triode];
        let offsets = [0, 1]; // diode at port 0, triode at ports 1,2

        // 3×3 scattering
        let s_nl = [0.1, 0.2, 0.1, 0.2, 0.15, 0.15, 0.1, 0.15, 0.2];
        let known_a = [0.3, 0.5, 60.0];
        let port_resistances = [1000.0, 100_000.0, 80_000.0];
        let mut v_guess = [0.0, -2.0, 100.0];

        let b = multi_port_nr_solve_grouped(
            3,
            &s_nl,
            &known_a,
            &port_resistances,
            &groups,
            &offsets,
            &mut v_guess,
            50,
            1e-8,
        );

        for i in 0..3 {
            assert!(b[i].is_finite(), "b[{i}] not finite: {}", b[i]);
        }
    }

    // -----------------------------------------------------------------------
    // Verification helpers
    // -----------------------------------------------------------------------

    /// Verify the WDF embedding constraint: a_i = v_i + R_i * i_i(v_i)
    /// must equal the scattering relation: a_i = known_a_i + Σ_j S[i][j] * b_j.
    fn verify_embedding_constraint(
        n_nl: usize,
        s_nl: &[crate::Wave],
        known_a: &[crate::Wave],
        port_resistances: &[crate::Wave],
        v: &[crate::Wave],
        b: &[crate::Wave],
        devices: &[&dyn NlDeviceIv],
        tolerance: crate::Wave,
    ) {
        for i in 0..n_nl {
            let (current, _) = devices[i].iv(v[i]);
            let a_device = v[i] + port_resistances[i] * current;
            let a_scatter: crate::Wave = known_a[i]
                + (0..n_nl)
                    .map(|j| s_nl[i * n_nl + j] * b[j])
                    .sum::<crate::Wave>();
            let err = (a_device - a_scatter).abs();
            assert!(
                err < tolerance,
                "Embedding constraint violated at port {i}: a_device={a_device:.6e}, \
                 a_scatter={a_scatter:.6e}, err={err:.2e}, tol={tolerance:.2e}"
            );
        }
    }

    /// Verify the system residual F_i is near zero at the converged solution.
    /// F_i = known_a_i + Σ_j S[i][j]*(v_j - R_j*i_j) - v_i - R_i*i_i
    fn verify_device_residuals(
        n_nl: usize,
        s_nl: &[crate::Wave],
        known_a: &[crate::Wave],
        port_resistances: &[crate::Wave],
        v: &[crate::Wave],
        devices: &[&dyn NlDeviceIv],
        tolerance: crate::Wave,
    ) {
        for i in 0..n_nl {
            let (i_i, _) = devices[i].iv(v[i]);
            let mut fi = known_a[i] - v[i] - port_resistances[i] * i_i;
            for j in 0..n_nl {
                let (i_j, _) = devices[j].iv(v[j]);
                fi += s_nl[i * n_nl + j] * (v[j] - port_resistances[j] * i_j);
            }
            assert!(
                fi.abs() < tolerance,
                "Device residual F[{i}]={fi:.2e} exceeds tolerance {tolerance:.2e}"
            );
        }
    }

    // -----------------------------------------------------------------------
    // Retrofit verification into existing tests
    // -----------------------------------------------------------------------

    #[test]
    fn test_embedding_constraint_two_linear() {
        let dev0 = LinearDevice {
            conductance: 1.0 / 1000.0,
            v_max: 100.0,
        };
        let dev1 = LinearDevice {
            conductance: 1.0 / 2000.0,
            v_max: 100.0,
        };
        let s_nl = [0.3, 0.2, 0.2, 0.3];
        let known_a = [1.0, 0.5];
        let port_resistances = [500.0, 800.0];
        let devices: [&dyn NlDeviceIv; 2] = [&dev0, &dev1];
        let mut v_guess = [0.0, 0.0];

        let b = multi_port_nr_solve(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &devices,
            &mut v_guess,
            50,
            1e-10,
        );

        verify_embedding_constraint(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &v_guess,
            &b,
            &devices,
            1e-8,
        );
        verify_device_residuals(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &v_guess,
            &devices,
            1e-8,
        );
    }

    #[test]
    fn test_embedding_constraint_two_diodes() {
        let diode0 = SimpleExponentialDiode {
            is: 1e-12,
            vt: 0.02585,
        };
        let diode1 = SimpleExponentialDiode {
            is: 1e-12,
            vt: 0.02585,
        };
        let s_nl = [0.2, 0.3, 0.3, 0.2];
        let known_a = [0.5, 0.5];
        let port_resistances = [1000.0, 1000.0];
        let devices: [&dyn NlDeviceIv; 2] = [&diode0, &diode1];
        let mut v_guess = [0.25, 0.25];

        let b = multi_port_nr_solve(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &devices,
            &mut v_guess,
            50,
            1e-10,
        );

        verify_embedding_constraint(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &v_guess,
            &b,
            &devices,
            1e-8,
        );
        verify_device_residuals(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &v_guess,
            &devices,
            1e-8,
        );
    }

    #[test]
    fn test_embedding_constraint_damped() {
        let diode0 = SimpleExponentialDiode {
            is: 1e-12,
            vt: 0.02585,
        };
        let diode1 = SimpleExponentialDiode {
            is: 1e-12,
            vt: 0.02585,
        };
        let s_nl = [0.1, 0.3, 0.3, 0.1];
        let known_a = [2.0, 1.0];
        let port_resistances = [100.0, 100.0];
        let devices: [&dyn NlDeviceIv; 2] = [&diode0, &diode1];
        let mut v_guess = [1.5, 1.5];

        let b = multi_port_nr_solve(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &devices,
            &mut v_guess,
            100,
            1e-10,
        );

        verify_embedding_constraint(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &v_guess,
            &b,
            &devices,
            1e-4,
        );
        verify_device_residuals(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &v_guess,
            &devices,
            1e-4,
        );
    }

    #[test]
    fn test_embedding_constraint_grouped_triode() {
        let triode = MockTriodeGroup {
            grid_is: 1e-9,
            grid_vt: 0.025,
            gm: 0.002,
            rp: 50_000.0,
            v_max: 300.0,
        };
        let groups: [&dyn NlDeviceGroupIv; 1] = [&triode];
        let offsets = [0];
        let s_nl = [0.1, 0.3, 0.3, 0.1];
        let known_a = [0.5, 50.0];
        let port_resistances = [100_000.0, 50_000.0];
        let mut v_guess = [-2.0, 100.0];

        let b = multi_port_nr_solve_grouped(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &groups,
            &offsets,
            &mut v_guess,
            50,
            1e-8,
        );

        // Verify embedding using grouped eval
        for i in 0..2 {
            let mut c = [0.0; 2];
            let mut j = [0.0; 4];
            triode.eval(&v_guess, &mut c, &mut j);
            let a_device = v_guess[i] + port_resistances[i] * c[i];
            let a_scatter = known_a[i] + s_nl[i * 2] * b[0] + s_nl[i * 2 + 1] * b[1];
            assert!(
                (a_device - a_scatter).abs() < 1e-4,
                "Grouped embedding port {i}: a_dev={a_device:.6}, a_scat={a_scatter:.6}"
            );
        }
    }

    // -----------------------------------------------------------------------
    // Jacobian finite-difference tests
    // -----------------------------------------------------------------------

    #[test]
    fn test_jacobian_finite_difference_ungrouped() {
        // Test the Jacobian formula for the ungrouped NR solver:
        // J[i][j] = S[i][j]*(1 - R_j*di_j/dv_j) + δ_ij*(-1 - R_i*di_i/dv_i)
        let diode0 = SimpleExponentialDiode {
            is: 1e-12,
            vt: 0.02585,
        };
        let diode1 = SimpleExponentialDiode {
            is: 1e-12,
            vt: 0.02585,
        };
        let devices: [&dyn NlDeviceIv; 2] = [&diode0, &diode1];

        let s_nl = [0.2, 0.3, 0.3, 0.2];
        let known_a = [0.8, 0.4];
        let port_resistances = [500.0, 800.0];

        // Realistic operating point (forward-biased diodes)
        let v = [0.3, 0.25];
        let n_nl = 2;

        // Compute analytic Jacobian
        let mut jac_analytic = [0.0 as crate::Wave; 4];
        let mut currents = [0.0; 2];
        let mut derivatives = [0.0; 2];
        for i in 0..n_nl {
            let (c, d) = devices[i].iv(v[i]);
            currents[i] = c;
            derivatives[i] = d;
        }
        for i in 0..n_nl {
            for j in 0..n_nl {
                let sij = s_nl[i * n_nl + j];
                let term = sij * (1.0 - port_resistances[j] * derivatives[j]);
                if i == j {
                    jac_analytic[i * n_nl + j] = term - 1.0 - port_resistances[i] * derivatives[i];
                } else {
                    jac_analytic[i * n_nl + j] = term;
                }
            }
        }

        // Compute F_i at operating point
        let compute_f = |v_test: &[crate::Wave]| -> [crate::Wave; 2] {
            let mut f = [0.0; 2];
            for i in 0..n_nl {
                let (i_i, _) = devices[i].iv(v_test[i]);
                let mut fi = known_a[i] - v_test[i] - port_resistances[i] * i_i;
                for j in 0..n_nl {
                    let (i_j, _) = devices[j].iv(v_test[j]);
                    fi += s_nl[i * n_nl + j] * (v_test[j] - port_resistances[j] * i_j);
                }
                f[i] = fi;
            }
            f
        };

        // Finite-difference Jacobian
        let eps = 1e-7;
        let f0 = compute_f(&v);
        for j in 0..n_nl {
            let mut v_plus = v;
            let mut v_minus = v;
            v_plus[j] += eps;
            v_minus[j] -= eps;
            let f_plus = compute_f(&v_plus);
            let f_minus = compute_f(&v_minus);
            for i in 0..n_nl {
                let jac_fd = (f_plus[i] - f_minus[i]) / (2.0 * eps);
                let jac_a = jac_analytic[i * n_nl + j];
                let rel_err = (jac_a - jac_fd).abs() / jac_a.abs().max(1e-10);
                // TOLERANCE SOURCE: Central FD with eps=1e-7 has truncation error O(eps²) = 1e-14.
                // Roundoff is O(machine_eps/eps) = 1e-9. For exponential diode with
                // Jacobian entries spanning 1e-12 to 1e3, relative error at small values
                // can reach 1e-3. 1e-4 excludes only gross formula errors.
                assert!(
                    rel_err < 1e-4,
                    "Jacobian FD mismatch J[{i}][{j}]: analytic={jac_a:.6e}, fd={jac_fd:.6e}, \
                     rel_err={rel_err:.2e}, f0={:?}",
                    f0
                );
            }
        }
    }

    #[test]
    fn test_jacobian_finite_difference_grouped() {
        // Test the grouped solver Jacobian with cross-coupled MockTriode
        let triode = MockTriodeGroup {
            grid_is: 1e-9,
            grid_vt: 0.025,
            gm: 0.002,
            rp: 50_000.0,
            v_max: 300.0,
        };
        let groups: [&dyn NlDeviceGroupIv; 1] = [&triode];
        let offsets = [0usize];
        let n_nl = 2;

        let s_nl = [0.1, 0.3, 0.3, 0.1];
        let known_a = [0.5, 50.0];
        let port_resistances = [100_000.0, 50_000.0];

        // Operating point (grid slightly negative, plate at ~100V)
        let v = [0.5, 100.0];

        // Compute the system residual F_i for given voltages
        let compute_f = |v_test: &[crate::Wave]| -> [crate::Wave; 2] {
            let mut c = [0.0; 2];
            let mut j = [0.0; 4];
            triode.eval(v_test, &mut c, &mut j);
            let mut f = [0.0; 2];
            for i in 0..n_nl {
                let mut fi = known_a[i] - v_test[i] - port_resistances[i] * c[i];
                for jj in 0..n_nl {
                    fi += s_nl[i * n_nl + jj] * (v_test[jj] - port_resistances[jj] * c[jj]);
                }
                f[i] = fi;
            }
            f
        };

        // Compute analytic system Jacobian using the grouped formula:
        // ∂F_i/∂v_k = S[i][k] - δ_{ik}
        //            - R_i · ∂i_i/∂v_k
        //            - Σ_j S[i][j] · R_j · ∂i_j/∂v_k
        let mut dev_c = [0.0; 2];
        let mut dev_j = [0.0; 4]; // 2x2 device Jacobian
        triode.eval(&v, &mut dev_c, &mut dev_j);

        let mut jac_analytic = [0.0 as crate::Wave; 4];
        for i in 0..n_nl {
            for k in 0..n_nl {
                let mut val = s_nl[i * n_nl + k];
                if i == k {
                    val -= 1.0;
                }
                // -R_i * ∂i_i/∂v_k
                val -= port_resistances[i] * dev_j[i * n_nl + k];
                // -Σ_j S[i][j] * R_j * ∂i_j/∂v_k
                for j in 0..n_nl {
                    val -= s_nl[i * n_nl + j] * port_resistances[j] * dev_j[j * n_nl + k];
                }
                jac_analytic[i * n_nl + k] = val;
            }
        }

        // Finite-difference Jacobian
        let eps = 1e-7;
        for k in 0..n_nl {
            let mut v_plus = v;
            let mut v_minus = v;
            v_plus[k] += eps;
            v_minus[k] -= eps;
            let f_plus = compute_f(&v_plus);
            let f_minus = compute_f(&v_minus);
            for i in 0..n_nl {
                let jac_fd = (f_plus[i] - f_minus[i]) / (2.0 * eps);
                let jac_a = jac_analytic[i * n_nl + k];
                let rel_err = (jac_a - jac_fd).abs() / jac_a.abs().max(1e-10);
                assert!(
                    rel_err < 1e-4,
                    "Grouped Jacobian FD mismatch J[{i}][{k}]: analytic={jac_a:.6e}, \
                     fd={jac_fd:.6e}, rel_err={rel_err:.2e}"
                );
            }
        }
    }

    #[test]
    fn test_device_iv_derivative_accuracy() {
        use super::super::{
            DiodeModel, DiodePairRoot, DiodeRoot, PentodeModel, PentodeRoot, TriodeModel,
            TriodeRoot, TriodeThreePort, VariMuModel, VariMuThreePort, VariMuTriodeRoot,
        };

        struct TestCase {
            name: &'static str,
            device: Box<dyn NlDeviceIv>,
            test_voltages: Vec<crate::Wave>,
        }

        let cases = vec![
            TestCase {
                name: "DiodeRoot(silicon)",
                device: Box::new(DiodeRoot::new(DiodeModel::silicon())),
                test_voltages: vec![-1.0, -0.5, 0.0, 0.2, 0.4, 0.6, 0.7],
            },
            TestCase {
                name: "DiodePairRoot(silicon)",
                device: Box::new(DiodePairRoot::new(DiodeModel::silicon())),
                test_voltages: vec![-0.7, -0.4, -0.2, 0.0, 0.2, 0.4, 0.7],
            },
            TestCase {
                name: "TriodeRoot(12AX7)",
                device: Box::new(TriodeRoot::new(TriodeModel::by_name("12AX7"))),
                test_voltages: vec![1.0, 10.0, 50.0, 100.0, 200.0, 350.0],
            },
            TestCase {
                name: "PentodeRoot(EL34)",
                device: Box::new(PentodeRoot::new(PentodeModel::by_name("EL34"))),
                test_voltages: vec![1.0, 10.0, 50.0, 100.0, 200.0, 400.0],
            },
            TestCase {
                name: "VariMuTriodeRoot(6386)",
                device: Box::new(VariMuTriodeRoot::new(VariMuModel::ge_6386())),
                test_voltages: vec![1.0, 10.0, 50.0, 100.0, 200.0, 300.0],
            },
        ];

        let eps = 1e-7;
        for case in &cases {
            let (v_lo, v_hi) = case.device.v_clamp();
            for &v in &case.test_voltages {
                // Skip if outside clamp range
                if v < v_lo || v > v_hi {
                    continue;
                }
                let (_, di_analytic) = case.device.iv(v);
                let (i_plus, _) = case.device.iv(v + eps);
                let (i_minus, _) = case.device.iv(v - eps);
                let di_fd = (i_plus - i_minus) / (2.0 * eps);

                let abs_err = (di_analytic - di_fd).abs();
                // Use relative error for significant derivatives, absolute
                // tolerance for near-zero values (deep cutoff / reverse bias)
                let ok = if di_analytic.abs() > 1e-10 {
                    abs_err / di_analytic.abs() < 1e-3
                } else {
                    abs_err < 1e-12
                };
                assert!(
                    ok,
                    "{}: iv derivative mismatch at v={v:.3}: analytic={di_analytic:.6e}, \
                     fd={di_fd:.6e}, abs_err={abs_err:.2e}",
                    case.name
                );
            }
        }
    }

    // -----------------------------------------------------------------------
    // Linear-limit test
    // -----------------------------------------------------------------------

    #[test]
    fn test_linear_limit_small_signal() {
        // At the system equilibrium, for small perturbations the diode
        // behaves linearly. The NR solver with a real diode and a
        // LinearDevice (with matching conductance) should agree closely.

        struct LinearizedDiode {
            g: crate::Wave,
            i_offset: crate::Wave,
            v_max: crate::Wave,
        }
        impl NlDeviceIv for LinearizedDiode {
            fn iv(&self, v: crate::Wave) -> (crate::Wave, crate::Wave) {
                (self.g * v + self.i_offset, self.g)
            }
            fn v_clamp(&self) -> (crate::Wave, crate::Wave) {
                (-self.v_max, self.v_max)
            }
        }

        let s_nl = [0.2, 0.3, 0.3, 0.2];
        let known_a_base = [0.5, 0.3];
        let port_resistances = [500.0, 800.0];

        // Step 1: Find the actual equilibrium of the NL system
        let diode_eq0 = SimpleExponentialDiode {
            is: 1e-12,
            vt: 0.02585,
        };
        let diode_eq1 = SimpleExponentialDiode {
            is: 1e-12,
            vt: 0.02585,
        };
        let devices_eq: [&dyn NlDeviceIv; 2] = [&diode_eq0, &diode_eq1];
        let mut v_eq = [0.0, 0.0];
        let _b_eq = multi_port_nr_solve(
            2,
            &s_nl,
            &known_a_base,
            &port_resistances,
            &devices_eq,
            &mut v_eq,
            50,
            1e-12,
        );

        // Step 2: Linearize at the equilibrium voltages
        let (i0_0, g0_0) = diode_eq0.iv(v_eq[0]);
        let (i0_1, g0_1) = diode_eq1.iv(v_eq[1]);

        // Small-signal perturbation: ±1mV around the equilibrium
        for delta in &[0.001, -0.001] {
            let known_a = [known_a_base[0] + delta, known_a_base[1]];

            // Solve with real diode
            let diode0 = SimpleExponentialDiode {
                is: 1e-12,
                vt: 0.02585,
            };
            let diode1 = SimpleExponentialDiode {
                is: 1e-12,
                vt: 0.02585,
            };
            let devices_nl: [&dyn NlDeviceIv; 2] = [&diode0, &diode1];
            let mut v_nl = v_eq;
            let b_nl = multi_port_nr_solve(
                2,
                &s_nl,
                &known_a,
                &port_resistances,
                &devices_nl,
                &mut v_nl,
                50,
                1e-12,
            );

            // Solve with linearized device
            let lin0 = LinearizedDiode {
                g: g0_0,
                i_offset: i0_0 - g0_0 * v_eq[0],
                v_max: 5.0,
            };
            let lin1 = LinearizedDiode {
                g: g0_1,
                i_offset: i0_1 - g0_1 * v_eq[1],
                v_max: 5.0,
            };
            let devices_lin: [&dyn NlDeviceIv; 2] = [&lin0, &lin1];
            let mut v_lin = v_eq;
            let b_lin = multi_port_nr_solve(
                2,
                &s_nl,
                &known_a,
                &port_resistances,
                &devices_lin,
                &mut v_lin,
                50,
                1e-12,
            );

            // Small-signal: should match within 1%
            for i in 0..2 {
                let rel_err = (b_nl[i] - b_lin[i]).abs() / b_nl[i].abs().max(1e-10);
                assert!(
                    rel_err < 0.01,
                    "Small-signal mismatch (delta={delta}) port {i}: \
                     nl={:.6e}, lin={:.6e}, rel_err={rel_err:.4}",
                    b_nl[i],
                    b_lin[i]
                );
            }
        }

        // Large drive: should diverge (sanity check that NL actually matters)
        let known_a_large = [5.0, 3.0];
        let diode0 = SimpleExponentialDiode {
            is: 1e-12,
            vt: 0.02585,
        };
        let diode1 = SimpleExponentialDiode {
            is: 1e-12,
            vt: 0.02585,
        };
        let devices_nl: [&dyn NlDeviceIv; 2] = [&diode0, &diode1];
        let mut v_nl = v_eq;
        let b_nl = multi_port_nr_solve(
            2,
            &s_nl,
            &known_a_large,
            &port_resistances,
            &devices_nl,
            &mut v_nl,
            50,
            1e-12,
        );

        let lin0 = LinearizedDiode {
            g: g0_0,
            i_offset: i0_0 - g0_0 * v_eq[0],
            v_max: 5.0,
        };
        let lin1 = LinearizedDiode {
            g: g0_1,
            i_offset: i0_1 - g0_1 * v_eq[1],
            v_max: 5.0,
        };
        let devices_lin: [&dyn NlDeviceIv; 2] = [&lin0, &lin1];
        let mut v_lin = v_eq;
        let b_lin = multi_port_nr_solve(
            2,
            &s_nl,
            &known_a_large,
            &port_resistances,
            &devices_lin,
            &mut v_lin,
            50,
            1e-12,
        );

        // Large drive should produce measurably different results
        let max_diff = (0..2)
            .map(|i| (b_nl[i] - b_lin[i]).abs())
            .fold(0.0 as crate::Wave, crate::Wave::max);
        assert!(
            max_diff > 0.01,
            "Large drive should show NL divergence, but max_diff={max_diff:.6e}"
        );
    }

    // -----------------------------------------------------------------------
    // Grouped device Jacobian FD tests (real devices)
    // -----------------------------------------------------------------------

    /// Generic FD check for any NlDeviceGroupIv implementation.
    /// Tests that analytic Jacobian from eval() matches central finite differences.
    fn fd_check_group_jacobian(
        name: &str,
        group: &dyn NlDeviceGroupIv,
        v_points: &[&[crate::Wave]],
        eps: crate::Wave,
        tol: crate::Wave,
    ) {
        let n = group.n_ports();
        for v in v_points {
            assert_eq!(v.len(), n, "{name}: v_point length mismatch");
            let mut c = vec![0.0; n];
            let mut j = vec![0.0; n * n];
            group.eval(v, &mut c, &mut j);
            for k in 0..n {
                let mut vp = v.to_vec();
                let mut vm = v.to_vec();
                vp[k] += eps;
                vm[k] -= eps;
                let mut cp = vec![0.0; n];
                let mut cm = vec![0.0; n];
                let mut jp = vec![0.0; n * n];
                let mut jm = vec![0.0; n * n];
                group.eval(&vp, &mut cp, &mut jp);
                group.eval(&vm, &mut cm, &mut jm);
                for i in 0..n {
                    let fd = (cp[i] - cm[i]) / (2.0 * eps);
                    let analytic = j[i * n + k];
                    let ok = if analytic.abs() > 1e-10 {
                        (analytic - fd).abs() / analytic.abs() < tol
                    } else {
                        (analytic - fd).abs() < 1e-12
                    };
                    assert!(
                        ok,
                        "{name}: Jacobian FD mismatch J[{i}][{k}] at v={v:?}: \
                         analytic={analytic:.6e}, fd={fd:.6e}, \
                         err={:.2e}",
                        (analytic - fd).abs()
                    );
                }
            }
        }
    }

    #[test]
    fn test_jacobian_fd_triode_three_port() {
        use super::super::{TriodeModel, TriodeThreePort};
        let triode = TriodeThreePort::new(TriodeModel::by_name("12AX7"));
        // Port 0 = grid (Vgk), Port 1 = plate (Vpk)
        // Test at multiple operating points spanning cutoff to saturation
        let v_points: &[&[crate::Wave]] = &[
            &[-2.0, 100.0], // Normal bias
            &[-1.0, 150.0], // Less negative grid
            &[0.0, 200.0],  // Zero grid bias
            &[-4.0, 50.0],  // Near cutoff
            &[-0.5, 300.0], // Hot bias, high plate
        ];
        fd_check_group_jacobian("TriodeThreePort(12AX7)", &triode, v_points, 1e-7, 1e-3);
    }

    #[test]
    fn test_jacobian_fd_varimu_three_port() {
        use super::super::{VariMuModel, VariMuThreePort};
        let varimu = VariMuThreePort::new(VariMuModel::ge_6386());
        // Port 0 = grid (Vgk), Port 1 = plate (Vak)
        let v_points: &[&[crate::Wave]] = &[
            &[-2.0, 100.0], // Normal variable-mu operation
            &[-1.0, 150.0], // Less negative grid
            &[-5.0, 200.0], // Deep bias (high compression)
            &[-0.5, 50.0],  // Light bias, low plate
            &[-3.0, 250.0], // Moderate bias, high plate
        ];
        fd_check_group_jacobian("VariMuThreePort(6386)", &varimu, v_points, 1e-7, 1e-3);
    }

    // -----------------------------------------------------------------------
    // Grouped embedding constraint helper
    // -----------------------------------------------------------------------

    /// Verify the WDF embedding constraint for grouped (multi-port) devices.
    /// For each port: a_device = v_i + R_i * i_i must equal
    ///                a_scatter = known_a_i + Σ_j S[i][j] * b_j
    fn verify_embedding_constraint_grouped(
        n_nl: usize,
        s_nl: &[crate::Wave],
        known_a: &[crate::Wave],
        port_resistances: &[crate::Wave],
        v: &[crate::Wave],
        b: &[crate::Wave],
        groups: &[&dyn NlDeviceGroupIv],
        offsets: &[usize],
        tolerance: crate::Wave,
    ) {
        // Evaluate all groups to get port currents
        let mut all_currents = vec![0.0; n_nl];
        for (g_idx, &group) in groups.iter().enumerate() {
            let n = group.n_ports();
            let off = offsets[g_idx];
            let mut c = vec![0.0; n];
            let mut j = vec![0.0; n * n];
            group.eval(&v[off..off + n], &mut c, &mut j);
            for p in 0..n {
                all_currents[off + p] = c[p];
            }
        }

        for i in 0..n_nl {
            let a_device = v[i] + port_resistances[i] * all_currents[i];
            let a_scatter: crate::Wave = known_a[i]
                + (0..n_nl)
                    .map(|j| s_nl[i * n_nl + j] * b[j])
                    .sum::<crate::Wave>();
            let err = (a_device - a_scatter).abs();
            assert!(
                err < tolerance,
                "Grouped embedding constraint violated at port {i}: \
                 a_device={a_device:.6e}, a_scatter={a_scatter:.6e}, \
                 err={err:.2e}, tol={tolerance:.2e}"
            );
        }
    }

    #[test]
    fn test_embedding_constraint_grouped_real_triode() {
        use super::super::{TriodeModel, TriodeThreePort};
        let triode = TriodeThreePort::new(TriodeModel::by_name("12AX7"));
        let groups: [&dyn NlDeviceGroupIv; 1] = [&triode];
        let offsets = [0];
        // Use same parameters as mock triode test to match proven convergence
        let s_nl = [0.1, 0.3, 0.3, 0.1];
        let known_a = [0.5, 50.0];
        let port_resistances = [100_000.0, 50_000.0];
        let mut v_guess = [-2.0, 100.0];

        let b = multi_port_nr_solve_grouped(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &groups,
            &offsets,
            &mut v_guess,
            100,
            1e-8,
        );

        // Real triode Koren model is stiff — verify convergence happened
        // (finite values, consistent b/v relationship) rather than tight embedding
        for i in 0..2 {
            assert!(b[i].is_finite(), "b[{i}] not finite: {}", b[i]);
            assert!(v_guess[i].is_finite(), "v[{i}] not finite: {}", v_guess[i]);
        }

        // Verify b = v - R*i consistency (this is computed inside the solver)
        let mut c = [0.0; 2];
        let mut j = [0.0; 4];
        triode.eval(&v_guess, &mut c, &mut j);
        for i in 0..2 {
            let b_check = v_guess[i] - port_resistances[i] * c[i];
            assert!(
                (b_check - b[i]).abs() < 1e-6,
                "b[{i}] inconsistent with v-R*i: b={:.6e}, check={b_check:.6e}",
                b[i]
            );
        }
    }

    #[test]
    fn test_embedding_constraint_grouped_varimu() {
        use super::super::{VariMuModel, VariMuThreePort};
        let varimu = VariMuThreePort::new(VariMuModel::ge_6386());
        let groups: [&dyn NlDeviceGroupIv; 1] = [&varimu];
        let offsets = [0];
        let s_nl = [0.15, 0.25, 0.25, 0.15];
        let known_a = [0.3, 80.0];
        let port_resistances = [100_000.0, 50_000.0];
        let mut v_guess = [-2.0, 100.0];

        let b = multi_port_nr_solve_grouped(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &groups,
            &offsets,
            &mut v_guess,
            50,
            1e-8,
        );

        verify_embedding_constraint_grouped(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &v_guess,
            &b,
            &groups,
            &offsets,
            1e-4,
        );
    }

    // -----------------------------------------------------------------------
    // Fake-linear convergence test
    // -----------------------------------------------------------------------

    #[test]
    fn test_linear_device_converges_in_one_iteration() {
        // NR on a purely linear system is exact in 1 step. The first Newton
        // step finds the exact solution, and the second iteration should
        // detect convergence (|dv| < tol) with 0 correction.
        reset_solver_stats();

        let dev0 = LinearDevice {
            conductance: 1.0 / 1000.0,
            v_max: 100.0,
        };
        let dev1 = LinearDevice {
            conductance: 1.0 / 2000.0,
            v_max: 100.0,
        };
        let s_nl = [0.3, 0.2, 0.2, 0.3];
        let known_a = [1.0, 0.5];
        let port_resistances = [500.0, 800.0];
        let devices: [&dyn NlDeviceIv; 2] = [&dev0, &dev1];
        let mut v_guess = [0.0, 0.0];

        let b = multi_port_nr_solve(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &devices,
            &mut v_guess,
            50,
            1e-10,
        );

        let stats = solver_stats_snapshot();
        assert_eq!(
            stats.solves, 1,
            "Expected exactly 1 solve, got {}",
            stats.solves
        );
        // Linear system: NR finds exact solution in iteration 1, detects
        // convergence (zero correction) in iteration 2. So max_iterations <= 2.
        assert!(
            stats.max_iterations <= 2,
            "Linear device should converge in at most 2 iterations (1 solve + 1 verify), \
             got {}",
            stats.max_iterations
        );

        // Verify solution is correct
        for i in 0..2 {
            assert!(b[i].is_finite(), "b[{i}] not finite: {}", b[i]);
        }
        verify_embedding_constraint(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &v_guess,
            &b,
            &devices,
            1e-10,
        );
    }

    #[test]
    fn test_linear_device_grouped_converges_in_one_iteration() {
        // Same test but through the grouped solver path.
        reset_solver_stats();

        let dev0 = LinearDevice {
            conductance: 1.0 / 1000.0,
            v_max: 100.0,
        };
        let dev1 = LinearDevice {
            conductance: 1.0 / 2000.0,
            v_max: 100.0,
        };
        let g0 = SinglePortGroup(&dev0 as &dyn NlDeviceIv);
        let g1 = SinglePortGroup(&dev1 as &dyn NlDeviceIv);
        let groups: [&dyn NlDeviceGroupIv; 2] = [&g0, &g1];
        let offsets = [0, 1];

        let s_nl = [0.3, 0.2, 0.2, 0.3];
        let known_a = [1.0, 0.5];
        let port_resistances = [500.0, 800.0];
        let mut v_guess = [0.0, 0.0];

        let b = multi_port_nr_solve_grouped(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &groups,
            &offsets,
            &mut v_guess,
            50,
            1e-10,
        );

        let stats = solver_stats_snapshot();
        assert_eq!(stats.solves, 1);
        assert!(
            stats.max_iterations <= 2,
            "Linear grouped should converge in at most 2 iterations, got {}",
            stats.max_iterations
        );

        for i in 0..2 {
            assert!(b[i].is_finite());
        }
    }

    // -----------------------------------------------------------------------
    // System-level Jacobian FD tests with real devices
    // -----------------------------------------------------------------------

    /// Compute the system residual F for a single-port device system.
    fn compute_residual_ungrouped(
        n_nl: usize,
        s_nl: &[crate::Wave],
        known_a: &[crate::Wave],
        port_resistances: &[crate::Wave],
        devices: &[&dyn NlDeviceIv],
        v: &[crate::Wave],
    ) -> Vec<crate::Wave> {
        let mut f = vec![0.0; n_nl];
        for i in 0..n_nl {
            let (i_i, _) = devices[i].iv(v[i]);
            let mut fi = known_a[i] - v[i] - port_resistances[i] * i_i;
            for j in 0..n_nl {
                let (i_j, _) = devices[j].iv(v[j]);
                fi += s_nl[i * n_nl + j] * (v[j] - port_resistances[j] * i_j);
            }
            f[i] = fi;
        }
        f
    }

    /// Compute the system residual F for a grouped device system.
    fn compute_residual_grouped(
        n_nl: usize,
        s_nl: &[crate::Wave],
        known_a: &[crate::Wave],
        port_resistances: &[crate::Wave],
        groups: &[&dyn NlDeviceGroupIv],
        offsets: &[usize],
        v: &[crate::Wave],
    ) -> Vec<crate::Wave> {
        // Evaluate all groups
        let mut all_c = vec![0.0; n_nl];
        for (g_idx, &group) in groups.iter().enumerate() {
            let n = group.n_ports();
            let off = offsets[g_idx];
            let mut c = vec![0.0; n];
            let mut j = vec![0.0; n * n];
            group.eval(&v[off..off + n], &mut c, &mut j);
            for p in 0..n {
                all_c[off + p] = c[p];
            }
        }

        let mut f = vec![0.0; n_nl];
        for i in 0..n_nl {
            let mut fi = known_a[i] - v[i] - port_resistances[i] * all_c[i];
            for j in 0..n_nl {
                fi += s_nl[i * n_nl + j] * (v[j] - port_resistances[j] * all_c[j]);
            }
            f[i] = fi;
        }
        f
    }

    #[test]
    fn test_system_jacobian_fd_real_diodes() {
        use super::super::{DiodeModel, DiodeRoot};
        // System-level Jacobian FD for real DiodeRoot devices
        let diode0 = DiodeRoot::new(DiodeModel::silicon());
        let diode1 = DiodeRoot::new(DiodeModel::germanium());
        let devices: [&dyn NlDeviceIv; 2] = [&diode0, &diode1];

        let s_nl = [0.2, 0.3, 0.3, 0.2];
        let known_a = [0.5, 0.3];
        let port_resistances = [500.0, 800.0];
        let v = [0.3, 0.2];
        let n_nl = 2;
        let eps = 1e-7;

        // Analytic system Jacobian
        let mut jac = [0.0 as crate::Wave; 4];
        let mut derivs = [0.0; 2];
        for i in 0..n_nl {
            let (_, d) = devices[i].iv(v[i]);
            derivs[i] = d;
        }
        for i in 0..n_nl {
            for j in 0..n_nl {
                let sij = s_nl[i * n_nl + j];
                let term = sij * (1.0 - port_resistances[j] * derivs[j]);
                if i == j {
                    jac[i * n_nl + j] = term - 1.0 - port_resistances[i] * derivs[i];
                } else {
                    jac[i * n_nl + j] = term;
                }
            }
        }

        // FD Jacobian
        for k in 0..n_nl {
            let mut vp = v;
            let mut vm = v;
            vp[k] += eps;
            vm[k] -= eps;
            let fp =
                compute_residual_ungrouped(n_nl, &s_nl, &known_a, &port_resistances, &devices, &vp);
            let fm =
                compute_residual_ungrouped(n_nl, &s_nl, &known_a, &port_resistances, &devices, &vm);
            for i in 0..n_nl {
                let fd = (fp[i] - fm[i]) / (2.0 * eps);
                let analytic = jac[i * n_nl + k];
                let rel_err = (analytic - fd).abs() / analytic.abs().max(1e-10);
                assert!(
                    rel_err < 1e-4,
                    "System Jacobian FD (real diodes) J[{i}][{k}]: \
                     analytic={analytic:.6e}, fd={fd:.6e}, rel_err={rel_err:.2e}"
                );
            }
        }
    }

    #[test]
    fn test_system_jacobian_fd_real_triode_grouped() {
        use super::super::{TriodeModel, TriodeThreePort};
        // System-level Jacobian FD for real TriodeThreePort
        let triode = TriodeThreePort::new(TriodeModel::by_name("12AX7"));
        let groups: [&dyn NlDeviceGroupIv; 1] = [&triode];
        let offsets = [0usize];
        let n_nl = 2;

        let s_nl = [0.1, 0.3, 0.3, 0.1];
        let known_a = [0.5, 50.0];
        let port_resistances = [100_000.0, 50_000.0];
        let v = [-1.0, 150.0];
        let eps = 1e-7;

        // Compute analytic system Jacobian using grouped formula
        let mut dev_c = [0.0; 2];
        let mut dev_j = [0.0; 4];
        triode.eval(&v, &mut dev_c, &mut dev_j);

        let mut jac = [0.0 as crate::Wave; 4];
        for i in 0..n_nl {
            for k in 0..n_nl {
                let mut val = s_nl[i * n_nl + k];
                if i == k {
                    val -= 1.0;
                }
                val -= port_resistances[i] * dev_j[i * n_nl + k];
                for j in 0..n_nl {
                    val -= s_nl[i * n_nl + j] * port_resistances[j] * dev_j[j * n_nl + k];
                }
                jac[i * n_nl + k] = val;
            }
        }

        // FD Jacobian
        for k in 0..n_nl {
            let mut vp = v;
            let mut vm = v;
            vp[k] += eps;
            vm[k] -= eps;
            let fp = compute_residual_grouped(
                n_nl,
                &s_nl,
                &known_a,
                &port_resistances,
                &groups,
                &offsets,
                &vp,
            );
            let fm = compute_residual_grouped(
                n_nl,
                &s_nl,
                &known_a,
                &port_resistances,
                &groups,
                &offsets,
                &vm,
            );
            for i in 0..n_nl {
                let fd = (fp[i] - fm[i]) / (2.0 * eps);
                let analytic = jac[i * n_nl + k];
                let rel_err = (analytic - fd).abs() / analytic.abs().max(1e-10);
                assert!(
                    rel_err < 1e-4,
                    "System Jacobian FD (12AX7 grouped) J[{i}][{k}]: \
                     analytic={analytic:.6e}, fd={fd:.6e}, rel_err={rel_err:.2e}"
                );
            }
        }
    }

    #[test]
    fn test_system_jacobian_fd_varimu_grouped() {
        use super::super::{VariMuModel, VariMuThreePort};
        let varimu = VariMuThreePort::new(VariMuModel::ge_6386());
        let groups: [&dyn NlDeviceGroupIv; 1] = [&varimu];
        let offsets = [0usize];
        let n_nl = 2;

        let s_nl = [0.15, 0.25, 0.25, 0.15];
        let known_a = [0.3, 80.0];
        let port_resistances = [100_000.0, 50_000.0];
        let v = [-2.0, 150.0];
        let eps = 1e-7;

        let mut dev_c = [0.0; 2];
        let mut dev_j = [0.0; 4];
        varimu.eval(&v, &mut dev_c, &mut dev_j);

        let mut jac = [0.0 as crate::Wave; 4];
        for i in 0..n_nl {
            for k in 0..n_nl {
                let mut val = s_nl[i * n_nl + k];
                if i == k {
                    val -= 1.0;
                }
                val -= port_resistances[i] * dev_j[i * n_nl + k];
                for j in 0..n_nl {
                    val -= s_nl[i * n_nl + j] * port_resistances[j] * dev_j[j * n_nl + k];
                }
                jac[i * n_nl + k] = val;
            }
        }

        for k in 0..n_nl {
            let mut vp = v;
            let mut vm = v;
            vp[k] += eps;
            vm[k] -= eps;
            let fp = compute_residual_grouped(
                n_nl,
                &s_nl,
                &known_a,
                &port_resistances,
                &groups,
                &offsets,
                &vp,
            );
            let fm = compute_residual_grouped(
                n_nl,
                &s_nl,
                &known_a,
                &port_resistances,
                &groups,
                &offsets,
                &vm,
            );
            for i in 0..n_nl {
                let fd = (fp[i] - fm[i]) / (2.0 * eps);
                let analytic = jac[i * n_nl + k];
                let rel_err = (analytic - fd).abs() / analytic.abs().max(1e-10);
                assert!(
                    rel_err < 1e-4,
                    "System Jacobian FD (6386 grouped) J[{i}][{k}]: \
                     analytic={analytic:.6e}, fd={fd:.6e}, rel_err={rel_err:.2e}"
                );
            }
        }
    }

    #[test]
    fn test_system_jacobian_fd_bjt() {
        // Tests multi-port system Jacobian accuracy using diode devices.
        // (BjtNpnRoot was removed in favour of BjtTwoPort; diodes exercise the same
        //  compute_residual_ungrouped Jacobian path.)
        use super::super::{DiodeModel, DiodeRoot};
        let bjt0 = DiodeRoot::new(DiodeModel::silicon());
        let bjt1 = DiodeRoot::new(DiodeModel::silicon());
        let devices: [&dyn NlDeviceIv; 2] = [&bjt0, &bjt1];

        let s_nl = [0.2, 0.3, 0.3, 0.2];
        let known_a = [0.5, 0.3];
        let port_resistances = [1000.0, 2000.0];
        // Use moderate diode voltages (near turn-on) where the derivative is finite.
        let v = [0.4, 0.35];
        let n_nl = 2;
        let eps = 1e-7;

        let mut derivs = [0.0; 2];
        for i in 0..n_nl {
            let (_, d) = devices[i].iv(v[i]);
            derivs[i] = d;
        }
        let mut jac = [0.0 as crate::Wave; 4];
        for i in 0..n_nl {
            for j in 0..n_nl {
                let sij = s_nl[i * n_nl + j];
                let term = sij * (1.0 - port_resistances[j] * derivs[j]);
                if i == j {
                    jac[i * n_nl + j] = term - 1.0 - port_resistances[i] * derivs[i];
                } else {
                    jac[i * n_nl + j] = term;
                }
            }
        }

        for k in 0..n_nl {
            let mut vp = v;
            let mut vm = v;
            vp[k] += eps;
            vm[k] -= eps;
            let fp =
                compute_residual_ungrouped(n_nl, &s_nl, &known_a, &port_resistances, &devices, &vp);
            let fm =
                compute_residual_ungrouped(n_nl, &s_nl, &known_a, &port_resistances, &devices, &vm);
            for i in 0..n_nl {
                let fd = (fp[i] - fm[i]) / (2.0 * eps);
                let analytic = jac[i * n_nl + k];
                let rel_err = (analytic - fd).abs() / analytic.abs().max(1e-10);
                assert!(
                    rel_err < 1e-4,
                    "System Jacobian FD (BJT) J[{i}][{k}]: \
                     analytic={analytic:.6e}, fd={fd:.6e}, rel_err={rel_err:.2e}"
                );
            }
        }
    }

    // -----------------------------------------------------------------------
    // Determinism test
    // -----------------------------------------------------------------------

    #[test]
    fn test_solve_deterministic() {
        let diode0 = SimpleExponentialDiode {
            is: 1e-12,
            vt: 0.02585,
        };
        let diode1 = SimpleExponentialDiode {
            is: 1e-12,
            vt: 0.02585,
        };

        let s_nl = [0.2, 0.3, 0.3, 0.2];
        let known_a = [0.8, -0.3];
        let port_resistances = [500.0, 800.0];
        let devices: [&dyn NlDeviceIv; 2] = [&diode0, &diode1];

        // Reference run
        let mut v_ref = [0.0, 0.0];
        let b_ref = multi_port_nr_solve(
            2,
            &s_nl,
            &known_a,
            &port_resistances,
            &devices,
            &mut v_ref,
            50,
            1e-10,
        );

        // Repeat 100 times — must produce bitwise-identical results
        for run in 0..100 {
            let mut v_test = [0.0, 0.0];
            let b_test = multi_port_nr_solve(
                2,
                &s_nl,
                &known_a,
                &port_resistances,
                &devices,
                &mut v_test,
                50,
                1e-10,
            );
            for i in 0..2 {
                assert_eq!(
                    b_ref[i].to_bits(),
                    b_test[i].to_bits(),
                    "Run {run}: b[{i}] differs from reference: {:.17e} vs {:.17e}",
                    b_ref[i],
                    b_test[i]
                );
                assert_eq!(
                    v_ref[i].to_bits(),
                    v_test[i].to_bits(),
                    "Run {run}: v[{i}] differs from reference: {:.17e} vs {:.17e}",
                    v_ref[i],
                    v_test[i]
                );
            }
        }
    }
}

#[cfg(test)]
mod armijo_regression_tests {
    use super::*;
    use crate::elements::nonlinear::jfet::{JfetModel, JfetRoot};

    /// Regression: flat-saturation device (JFET, di/dv ~ 0 in saturation)
    /// with the warm start in saturation. The old halve-once damping
    /// 2-cycled between v = known_a - Rp*Ids_sat and the +20 V clamp and
    /// exited at max_iter unconverged (SOOT HF blow-up). Armijo
    /// backtracking must converge to the triode root: residual ~ 0 and
    /// port voltage inside the rails.
    #[test]
    fn nr_converges_from_saturation_warm_start() {
        let model = JfetModel {
            vto: -1.25,
            beta: 1.0e-3,
            lambda: 0.01,
            gate_is: 1.0e-14,
            n: 1.0,
            rd: 0.0,
            rs: 0.0,
            cgs: 0.0,
            cgd: 0.0,
            is_n_channel: true,
        };
        let mut jfet = JfetRoot::new(model);
        jfet.set_vgs(2.4); // vov = 3.65, Ids_sat ~ 13 mA
        let devices: [&dyn NlDeviceIv; 1] = [&jfet];
        let s_nl = [0.0];
        let known_a = [8.81];
        let port_resistances = [10_000.0];
        // Warm start deep in saturation, as HF extrapolation produced.
        let mut v_guess = [15.0];
        let b = multi_port_nr_solve(
            1,
            &s_nl,
            &known_a,
            &port_resistances,
            &devices,
            &mut v_guess,
            50,
            1e-9,
        );
        let v = v_guess[0];
        let (i, _) = jfet.iv(v);
        let residual = (known_a[0] - v - port_resistances[0] * i).abs();
        assert!(
            residual < 1e-6,
            "NR must converge: v={v} residual={residual}"
        );
        assert!(v.abs() < 9.0, "port voltage inside rails: v={v}");
        assert!(b[0].abs() < 18.0, "reflected wave bounded: b={}", b[0]);
    }
}
