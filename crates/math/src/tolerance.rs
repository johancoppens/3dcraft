//! Modelling tolerance as data (docs/design/plan.md): every predicate
//! takes one, nothing uses a global epsilon.

/// The cap on any vertex's or edge's own tolerance (tolerant entities,
/// `craft3d_topo::Tolerances`) when a document sets none, as a multiple of
/// its linear tolerance: 10 µm at the default 1e-6 mm (the developer's
/// decision of 2026-12-01, which raised it from 1000 times, 1 µm, set on
/// 2026-10-18: 12 % of the Onshape models of the ABC dataset's first
/// chunk were refused at 1 µm, about three quarters of them with gaps
/// within 10 µm; a document saved before keeps the 1000 times it had, which
/// `craft3d_format`'s migration to format 79 writes into it). The one
/// source for `craft3d_topo` and `craft3d_doc`.
pub const DEFAULT_LOOSEST: f64 = 10_000.0;

/// How close counts as the same place or the same direction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tolerance {
    /// Distance below which two points coincide, in model units.
    pub linear: f64,
    /// Angle below which two directions are parallel, in radians.
    pub angular: f64,
}

impl Default for Tolerance {
    /// 1e-6 model units and 1e-9 rad (docs/decisions.md).
    fn default() -> Self {
        Self {
            linear: 1e-6,
            angular: 1e-9,
        }
    }
}

impl Tolerance {
    /// `None` unless both values are positive and finite.
    pub fn new(linear: f64, angular: f64) -> Option<Self> {
        let ok = |v: f64| v.is_finite() && v > 0.0;
        (ok(linear) && ok(angular)).then_some(Self { linear, angular })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_positive_finite_tolerances_exist() {
        assert_eq!(
            Tolerance::new(1e-3, 1e-6),
            Some(Tolerance {
                linear: 1e-3,
                angular: 1e-6
            })
        );
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(Tolerance::new(bad, 1e-9).is_none());
            assert!(Tolerance::new(1e-6, bad).is_none());
        }
        assert_eq!(Tolerance::default().linear, 1e-6);
    }

    /// The default cap on an entity's own tolerance is the developer's
    /// decision of 2026-12-01 (10 µm at the default tolerance in mm). A
    /// default value: a regression test, not a proof.
    #[test]
    fn the_default_cap_is_ten_thousand_tolerances() {
        assert_eq!(DEFAULT_LOOSEST, 10_000.0);
    }
}
