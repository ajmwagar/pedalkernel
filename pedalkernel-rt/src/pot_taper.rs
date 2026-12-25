/// Potentiometer taper type.
///
/// Following the Asian/European convention:
/// - A (Audio/Logarithmic): Slow start, fast finish. Used for volume controls.
/// - B (Linear): Proportional change. Used for tone/blend controls.
/// - C (Reverse Log): Fast start, slow finish. Rare, for specific compensation.
///
/// Note: Some American manufacturers flip A and B. Always check datasheets.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum PotTaper {
    /// Audio/Logarithmic taper - slow at start, fast at end (volume controls)
    A,
    /// Linear taper - proportional change (default for most controls)
    #[default]
    B,
    /// Reverse logarithmic - fast at start, slow at end (rare)
    C,
}

impl PotTaper {
    /// Apply the taper curve to a linear position (0.0 to 1.0).
    /// Returns the effective resistance ratio (0.0 to 1.0).
    #[inline]
    pub fn apply(self, pos: crate::Wave) -> crate::Wave {
        let pos = pos.clamp(0.0, 1.0);
        match self {
            // Linear: direct mapping
            PotTaper::B => pos,
            // Audio/Log: slow start, fast end.
            // f(x) = (10^(2x) - 1) / 99 — the standard two-decade audio
            // taper: 9.1% of total resistance at half rotation, so a volume
            // divider at noon is -20 dB. (The previous (10^x - 1) / 9 law
            // gave 24% at noon, ~8.5 dB hotter than a real A-taper pot and
            // than the ngspice oracle decks used for qualification.)
            PotTaper::A => {
                (crate::math::powf(10.0 as crate::Wave, 2.0 * pos as crate::Wave)
                    as crate::Wave
                    - 1.0)
                    / 99.0
            }
            // Reverse log: fast start, slow end (inverse of A)
            PotTaper::C => {
                1.0 - (crate::math::powf(10.0 as crate::Wave, 2.0 * (1.0 - pos) as crate::Wave)
                    as crate::Wave
                    - 1.0)
                    / 99.0
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::PotTaper;

    fn expected_audio(x: f64) -> f64 {
        (10f64.powf(2.0 * x) - 1.0) / 99.0
    }

    #[test]
    fn audio_taper_matches_two_decade_law() {
        for x in [0.0, 0.25, 0.5, 0.75, 1.0] {
            let got = PotTaper::A.apply(x) as f64;
            let want = expected_audio(x);
            assert!(
                (got - want).abs() < 1e-6,
                "A taper at {x}: got {got}, want {want}"
            );
        }
        // Headline values: 9.1% at noon (-20 dB divider), 1% at quarter.
        assert!((PotTaper::A.apply(0.5) as f64 - 0.0909).abs() < 1e-3);
        assert!((PotTaper::A.apply(0.25) as f64 - 0.0217).abs() < 1e-3);
    }

    #[test]
    fn linear_taper_unchanged() {
        for x in [0.0, 0.25, 0.5, 0.75, 1.0] {
            assert!((PotTaper::B.apply(x) - x).abs() < 1e-9);
        }
    }

    #[test]
    fn reverse_log_is_mirror_of_audio() {
        for x in [0.0, 0.25, 0.5, 0.75, 1.0] {
            let c = PotTaper::C.apply(x) as f64;
            let want = 1.0 - expected_audio(1.0 - x);
            assert!((c - want).abs() < 1e-6, "C taper at {x}: got {c}, want {want}");
        }
    }
}
