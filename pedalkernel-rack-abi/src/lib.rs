//! Experimental Rust-owned WDF boundary for Rack/Cardinal module development.
//!
//! This crate does not contain a Rack plugin or a VST3 wrapper. It compiles a
//! `.pedal` source on the caller's control thread and transfers one opaque
//! processor to the host's audio thread. Handle replacement must be serialized
//! by the host; no Rust-side synchronization is hidden in this ABI.

use pedalkernel::{compiler::compile_pedal, dsl::parse_pedal_file, PedalProcessor};
use std::panic::{catch_unwind, AssertUnwindSafe};

pub struct PkRackHandle {
    processor: pedalkernel::compiler::CompiledPedal,
}

#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PkRackStatus {
    Ok = 0,
    InvalidArgument = 1,
    InvalidUtf8 = 2,
    ParseFailed = 3,
    CompileFailed = 4,
    InternalError = 5,
}

#[repr(C)]
pub struct PkRackCreateResult {
    pub handle: *mut PkRackHandle,
    pub status: PkRackStatus,
}

impl PkRackCreateResult {
    fn error(status: PkRackStatus) -> Self {
        Self {
            handle: std::ptr::null_mut(),
            status,
        }
    }
}

#[no_mangle]
pub extern "C" fn pk_rack_abi_version() -> u32 {
    1
}

/// # Safety
/// `source` must point to `source_len` readable bytes when `source_len > 0`.
/// The caller owns the returned handle and must eventually destroy it.
#[no_mangle]
pub unsafe extern "C" fn pk_rack_create(
    source: *const u8,
    source_len: usize,
    sample_rate_hz: f64,
) -> PkRackCreateResult {
    if source.is_null() || source_len == 0 || !sample_rate_hz.is_finite() || sample_rate_hz <= 0.0 {
        return PkRackCreateResult::error(PkRackStatus::InvalidArgument);
    }
    let source = std::slice::from_raw_parts(source, source_len);
    let Ok(source) = std::str::from_utf8(source) else {
        return PkRackCreateResult::error(PkRackStatus::InvalidUtf8);
    };
    let result = catch_unwind(AssertUnwindSafe(|| {
        let pedal = parse_pedal_file(source).map_err(|_| PkRackStatus::ParseFailed)?;
        compile_pedal(&pedal, sample_rate_hz).map_err(|_| PkRackStatus::CompileFailed)
    }));
    match result {
        Ok(Ok(processor)) => PkRackCreateResult {
            handle: Box::into_raw(Box::new(PkRackHandle { processor })),
            status: PkRackStatus::Ok,
        },
        Ok(Err(status)) => PkRackCreateResult::error(status),
        Err(_) => PkRackCreateResult::error(PkRackStatus::InternalError),
    }
}

/// # Safety
/// `handle` must be a live handle returned by `pk_rack_create`, exclusively
/// accessed by this thread. The caller must not process during destruction.
#[no_mangle]
pub unsafe extern "C" fn pk_rack_process(handle: *mut PkRackHandle, input_volts: f32) -> f32 {
    if handle.is_null() || !input_volts.is_finite() {
        return f32::NAN;
    }
    (*handle).processor.process(input_volts as f64) as f32
}

/// # Safety
/// `handle` must be live and exclusively accessed. `label` must point to
/// `label_len` readable bytes when `label_len > 0`. Call off the audio thread.
#[no_mangle]
pub unsafe extern "C" fn pk_rack_set_control(
    handle: *mut PkRackHandle,
    label: *const u8,
    label_len: usize,
    normalized_value: f32,
) -> PkRackStatus {
    if handle.is_null()
        || label.is_null()
        || label_len == 0
        || !normalized_value.is_finite()
        || !(0.0..=1.0).contains(&normalized_value)
    {
        return PkRackStatus::InvalidArgument;
    }
    let bytes = std::slice::from_raw_parts(label, label_len);
    let Ok(label) = std::str::from_utf8(bytes) else {
        return PkRackStatus::InvalidUtf8;
    };
    match catch_unwind(AssertUnwindSafe(|| {
        (*handle)
            .processor
            .set_control(label, normalized_value as f64);
    })) {
        Ok(()) => PkRackStatus::Ok,
        Err(_) => PkRackStatus::InternalError,
    }
}

/// # Safety
/// `handle` must be null or a live handle returned by `pk_rack_create`, not
/// concurrently accessed. Destroy it exactly once, off the audio thread.
#[no_mangle]
pub unsafe extern "C" fn pk_rack_destroy(handle: *mut PkRackHandle) {
    if !handle.is_null() {
        drop(Box::from_raw(handle));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SOURCE: &str = include_str!("../fixtures/passive_stage.pedal");

    #[test]
    fn ffi_audio_matches_direct_processor() {
        let pedal = parse_pedal_file(SOURCE).unwrap();
        let mut direct = compile_pedal(&pedal, 48_000.0).unwrap();
        let result = unsafe { pk_rack_create(SOURCE.as_ptr(), SOURCE.len(), 48_000.0) };
        assert_eq!(result.status, PkRackStatus::Ok);
        assert!(!result.handle.is_null());
        for i in 0..1024 {
            let input = ((i as f32) * std::f32::consts::TAU * 440.0 / 48_000.0).sin();
            let expected = direct.process(input as f64) as f32;
            let actual = unsafe { pk_rack_process(result.handle, input) };
            assert_eq!(actual.to_bits(), expected.to_bits());
        }
        unsafe { pk_rack_destroy(result.handle) };
    }

    #[test]
    fn invalid_inputs_fail_explicitly() {
        assert_eq!(pk_rack_abi_version(), 1);
        let result = unsafe { pk_rack_create(std::ptr::null(), 1, 48_000.0) };
        assert_eq!(result.status, PkRackStatus::InvalidArgument);
        assert!(unsafe { pk_rack_process(std::ptr::null_mut(), 0.0) }.is_nan());
        let bad_utf8 = [0xff];
        let result = unsafe { pk_rack_create(bad_utf8.as_ptr(), 1, 48_000.0) };
        assert_eq!(result.status, PkRackStatus::InvalidUtf8);
        let result = unsafe { pk_rack_create(SOURCE.as_ptr(), SOURCE.len(), f64::NAN) };
        assert_eq!(result.status, PkRackStatus::InvalidArgument);
        let result = unsafe { pk_rack_create(b"bad".as_ptr(), 3, 48_000.0) };
        assert_eq!(result.status, PkRackStatus::ParseFailed);
    }
}
