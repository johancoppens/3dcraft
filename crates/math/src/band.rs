//! The band on a linear tolerance: the distances at which two things are
//! one, are two, or cannot be told (docs/design/booleans.md › Method, *The
//! band*; the decisions of 2026-10-18 and 2026-10-22 in docs/decisions.md).
//!
//! Every distance rule that decides "the same place or another" reads its
//! distance here, so that a rule can be given the tolerance of the entities
//! it compares in one place (tolerant modelling's per-entity rules) and so
//! that a multiple of the tolerance written out in the code is a number of
//! its own, with its own reason, and not the band again.

use crate::Tolerance;

/// The band on one linear tolerance `t`: two things are one within
/// [`Band::same`] (½ t), two from [`Band::apart`] (2 t), and neither in
/// between, where an operation refuses rather than choose. The other
/// distances follow from those two by the triangle inequality.
///
/// Each distance is one multiplication of `t` by a power of two, so it is
/// exact (short of the smallest and the largest numbers there are), and
/// the same bits however it was written before (`0.5 * t`, `t / 2.0`,
/// `2.0 * (2.0 * t)`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Band {
    tolerance: f64,
}

impl Band {
    /// [`Band::placed`] in tolerances, for a rule that reckons in them.
    pub const PLACED: f64 = 0.25;
    /// [`Band::same`] in tolerances.
    pub const SAME: f64 = 0.5;
    /// [`Band::apart`] in tolerances.
    pub const APART: f64 = 2.0;
    /// [`Band::joined`] in tolerances.
    pub const JOINED: f64 = 4.0;

    /// The band on the linear tolerance `tolerance`. Any number is taken as
    /// it is: whoever asks checks that the tolerance is positive and finite,
    /// as before (a distance of a band on NaN is NaN, and nothing is within
    /// it).
    pub fn of(tolerance: f64) -> Band {
        Band { tolerance }
    }

    /// The tolerance itself, `t`: how far a point may be from a curve or a
    /// surface and be on it.
    pub fn tolerance(self) -> f64 {
        self.tolerance
    }

    /// A quarter of the tolerance: how closely one place is placed (a hit
    /// on a surface, a corner where three surfaces meet), half of
    /// [`Band::same`], so that two placings of one place are the same.
    pub fn placed(self) -> f64 {
        Self::PLACED * self.tolerance
    }

    /// Half the tolerance: within it two places are one place, two faces
    /// over each other one face, and a lens between two faces a touch.
    pub fn same(self) -> f64 {
        Self::SAME * self.tolerance
    }

    /// Twice the tolerance: from it on two places are two. Between
    /// [`Band::same`] and this they are neither, and refused; it is also
    /// how near counts as at (a place at a face, a box that can hold
    /// something of another).
    pub fn apart(self) -> f64 {
        Self::APART * self.tolerance
    }

    /// Four times the tolerance, twice [`Band::apart`]: as far apart as two
    /// things can be that are each at one place. The reach within which an
    /// entity two faces share joins them at a place, and the margin a
    /// point keeps from a face's boundary to be plainly inside it.
    pub fn joined(self) -> f64 {
        Self::JOINED * self.tolerance
    }
}

impl Tolerance {
    /// The band on this tolerance's linear part.
    pub fn band(&self) -> Band {
        Band::of(self.linear)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Tolerances from the smallest positive number to the largest, and
    /// the ones a document has.
    fn tolerances() -> Vec<f64> {
        let mut all = vec![
            f64::MIN_POSITIVE,
            f64::from_bits(1),
            f64::MAX,
            1e-6,
            1e-9,
            1e-3,
            1.0,
            3.7e-7,
            0.1,
            1e6,
        ];
        // Two thousand mantissas (a fixed sequence), each at the scales
        // documents are tested at: a multiplication by a power of two is
        // exact for every one of them.
        let mut state = 0x9E37_79B9_7F4A_7C15_u64;
        for _ in 0..2000 {
            state = state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            // In [1, 2): the exponent of 1.0 and 52 bits of the sequence.
            let mantissa = f64::from_bits(0x3FF0_0000_0000_0000 | (state >> 12));
            for scale in [1e-9, 1e-6, 1e-3, 1.0, 1e6] {
                all.push(mantissa * scale);
            }
        }
        all
    }

    /// The band's distances are the expressions the kernel wrote out
    /// before it, bit for bit, in each of the ways it wrote them.
    #[test]
    fn the_band_is_the_expressions_it_replaces_bit_for_bit() {
        for t in tolerances() {
            let band = Band::of(t);
            assert_eq!(band.tolerance().to_bits(), t.to_bits());
            // A rule that reckons in tolerances and multiplies at the end.
            assert_eq!(band.placed().to_bits(), (Band::PLACED * t).to_bits());
            assert_eq!(band.same().to_bits(), (Band::SAME * t).to_bits());
            assert_eq!(band.apart().to_bits(), (Band::APART * t).to_bits());
            assert_eq!(band.joined().to_bits(), (Band::JOINED * t).to_bits());
            assert_eq!(band.placed().to_bits(), (0.25 * t).to_bits());
            assert_eq!(band.placed().to_bits(), (t * 0.25).to_bits());
            assert_eq!(band.same().to_bits(), (0.5 * t).to_bits());
            assert_eq!(band.same().to_bits(), (t * 0.5).to_bits());
            assert_eq!(band.same().to_bits(), (t / 2.0).to_bits());
            assert_eq!(band.apart().to_bits(), (2.0 * t).to_bits());
            assert_eq!(band.apart().to_bits(), (t * 2.0).to_bits());
            assert_eq!(band.joined().to_bits(), (4.0 * t).to_bits());
            // Twice "near", as the near look and the walls wrote it.
            let near = 2.0 * t;
            assert_eq!(band.joined().to_bits(), (2.0 * near).to_bits());
            // Half of "near" is the tolerance (`walls_apart`), except where
            // twice the tolerance is past the largest number.
            if near.is_finite() {
                assert_eq!(band.tolerance().to_bits(), (near * 0.5).to_bits());
            }
        }
    }

    #[test]
    fn a_tolerance_gives_the_band_on_its_linear_part() {
        let tolerance = Tolerance {
            linear: 1e-3,
            angular: 1e-6,
        };
        assert_eq!(tolerance.band(), Band::of(1e-3));
        assert_eq!(tolerance.band().same(), 0.5e-3);
        assert_eq!(tolerance.band().apart(), 2e-3);
        assert_eq!(tolerance.band().joined(), 4e-3);
    }

    /// One within half, two from twice, in the order the rules rely on.
    #[test]
    fn the_distances_are_in_order() {
        for t in [1e-9, 1e-6, 1e-3, 1.0, 1e6] {
            let band = Band::of(t);
            assert!(band.placed() < band.same());
            assert!(band.same() < band.tolerance());
            assert!(band.tolerance() < band.apart());
            assert!(band.apart() < band.joined());
            assert_eq!(2.0 * band.placed(), band.same());
            assert_eq!(2.0 * band.apart(), band.joined());
        }
    }
}
