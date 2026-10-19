//! Strict three-way comparison for a learned audio surrogate.
//!
//! The caller is responsible for supplying traces rendered from the same
//! stimulus, controls, sample rate and time origin. We reject shapes that the
//! older pairwise metrics would silently truncate.

use crate::metrics::{self, ComparisonResult};

pub struct ThreeWayComparison {
    pub pk_vs_spice: ComparisonResult,
    pub student_vs_pk: ComparisonResult,
    pub student_vs_spice: ComparisonResult,
}

pub fn compare(
    pk: &[f64],
    spice: &[f64],
    student: &[f64],
    sample_rate: f64,
    fundamental_hz: Option<f64>,
) -> Result<ThreeWayComparison, &'static str> {
    if !sample_rate.is_finite() || sample_rate <= 0.0 {
        return Err("sample rate must be finite and positive");
    }
    if pk.len() < 2 || spice.len() != pk.len() || student.len() != pk.len() {
        return Err("PK, SPICE and student traces must have the same nonempty shape");
    }
    if pk
        .iter()
        .chain(spice)
        .chain(student)
        .any(|value| !value.is_finite())
    {
        return Err("traces must contain only finite samples");
    }
    if pk.iter().all(|value| *value == 0.0) || spice.iter().all(|value| *value == 0.0) {
        return Err("PK and SPICE reference traces must have nonzero energy");
    }
    Ok(ThreeWayComparison {
        pk_vs_spice: metrics::compare(pk, spice, sample_rate, fundamental_hz),
        student_vs_pk: metrics::compare(student, pk, sample_rate, fundamental_hz),
        student_vs_spice: metrics::compare(student, spice, sample_rate, fundamental_hz),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exact_student_has_zero_error_against_pk_but_exposes_teacher_gap() {
        let pk = [0.0, 0.5, 1.0, 0.5, 0.0, -0.5, -1.0, -0.5];
        let spice = [0.0, 0.25, 0.5, 0.25, 0.0, -0.25, -0.5, -0.25];
        let result = compare(&pk, &spice, &pk, 48_000.0, None).unwrap();
        assert!(result.student_vs_pk.normalized_rms_error_db.is_infinite());
        assert!(result.pk_vs_spice.normalized_rms_error_db.abs() < 0.001);
        assert!(result.student_vs_spice.normalized_rms_error_db.abs() < 0.001);
    }

    #[test]
    fn rejects_truncation_and_bad_references() {
        let trace = [0.0, 1.0, 0.0, -1.0];
        assert!(compare(&trace, &trace[..3], &trace, 48_000.0, None).is_err());
        assert!(compare(&trace, &trace, &[0.0, f64::NAN, 0.0, 0.0], 48_000.0, None).is_err());
        assert!(compare(&trace, &[0.0; 4], &trace, 48_000.0, None).is_err());
        assert!(compare(&trace, &trace, &trace, 0.0, None).is_err());
    }
}
