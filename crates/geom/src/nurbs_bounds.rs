//! How fast a spline moves and bends over a range of its parameter: one
//! bound for every caller (2026-11-29, the consolidation of 2026-11-28,
//! item 5 (a)).
//!
//! Until then the boolean (`craft3d_kernel`'s `boolean/hits.rs`) and the
//! regions of a face (`craft3d_topo`'s `region.rs`) each had their own. The
//! boolean's took the range (past the domain, where [`NurbsCurve::eval`]
//! carries the end spans on, the curve moves faster than its control
//! polygon says: 2026-11-26) and was repaired for a polygon wider than
//! about 1.3e154 (2026-11-28); the regions' was for polynomial splines
//! only, with neither repair, and refused a spline that may jump at a knot
//! inside its domain, which the boolean's did not. These are the boolean's,
//! moved word for word, with the regions' refusal of a jump: they give the
//! boolean's bits for every spline but one with a knot inside its domain
//! repeated more often than its degree, and for a rational spline (which
//! the regions' had no bound for) the bound the boolean has proven since
//! rational faces came in.

use super::NurbsCurve;
use craft3d_math::{Bbox3, Vec3};

impl NurbsCurve {
    /// An upper bound on the speed of the curve over `range`: the length
    /// travelled per unit of parameter, so that no two of its points over
    /// the range are further apart than it times the difference of their
    /// parameters. Over the domain its control polygon's: the derivative
    /// of a B-spline is a B-spline of degree `p − 1` over the scaled
    /// differences of its control points (*The NURBS Book* §3.3); for a
    /// rational curve `C′ = Σ N′ᵢ wᵢ (Pᵢ − C) / W`, and each difference of
    /// the weighted points seen from a point of the curve,
    /// `w₍ᵢ₊₁₎ (P₍ᵢ₊₁₎ − Pᵢ) + (w₍ᵢ₊₁₎ − wᵢ)(Pᵢ − C)`, is at most the
    /// heaviest weight times the leg plus the weights' difference times the
    /// size of the control polygon's box (the curve lies in it where every
    /// weight is positive), over a denominator no less than the lightest
    /// weight. Where the range runs past the domain the larger of that and
    /// the bound of the end pieces carried on
    /// ([`NurbsCurve::continued_derivative_bounds`]; infinite where they
    /// have none, so that nothing is proven clear by it). A range within
    /// the domain gets the same bound, bit for bit, whatever it is.
    ///
    /// Infinite where a number it is made of is not finite (a control
    /// polygon wider than about 1.3e154 has a box whose diagonal overflows:
    /// `0 × ∞` was not a number in every span, `f64::max` dropped it, and a
    /// straight spline from 0 to 2e154 was said to have no speed, until
    /// 2026-11-28), where a weight is not a positive number, and where the
    /// curve may jump: a knot strictly inside the domain repeated more
    /// often than the degree, between two control points that differ (the
    /// derivative's control point over that empty span is not defined; the
    /// curve takes the one point up to the knot and the other from it).
    /// Never a smaller bound.
    pub fn speed_bound(&self, range: (f64, f64)) -> f64 {
        let within = self.speed_bound_within();
        if !self.runs_past_domain(range) {
            return within;
        }
        self.continued_derivative_bounds(range)
            .map_or(f64::INFINITY, |(first, _)| within.max(first))
    }

    /// [`NurbsCurve::speed_bound`] over the domain.
    fn speed_bound_within(&self) -> f64 {
        let degree = self.degree();
        let (knots, points, weights) = (self.knots(), self.control_points(), self.weights());
        let size = Bbox3::from_points(points.iter().copied()).diagonal();
        if !size.is_finite() || !weights.iter().all(|w| w.is_finite() && *w > 0.0) {
            return f64::INFINITY;
        }
        let (d0, d1) = self.domain();
        let (mut lightest, mut heaviest) = (f64::INFINITY, 0.0_f64);
        for &w in weights {
            lightest = lightest.min(w);
            heaviest = heaviest.max(w);
        }
        let mut bound = 0.0_f64;
        for (i, (pair, weight)) in points.windows(2).zip(weights.windows(2)).enumerate() {
            let (Some(&lo), Some(&hi)) = (knots.get(i + 1), knots.get(i + degree + 1)) else {
                continue;
            };
            let (&[a, b], &[wa, wb]) = (pair, weight) else {
                continue;
            };
            if hi > lo {
                let reach = heaviest * a.distance(b) + (wb - wa).abs() * size;
                let span = degree as f64 * reach / (hi - lo);
                if !span.is_finite() {
                    return f64::INFINITY;
                }
                bound = bound.max(span);
            } else if lo > d0 && lo < d1 && a != b {
                // A jump inside the domain.
                return f64::INFINITY;
            }
        }
        let speed = bound / lightest;
        if speed.is_finite() {
            speed
        } else {
            f64::INFINITY
        }
    }

    /// How much the curve bends over `range`, at most: the length of its
    /// second derivative, per unit of parameter squared, wherever it has
    /// one. `None` where no finite bound comes out. Over the domain: for a
    /// polynomial spline (its weights all within 1e-12 of 1) the longest
    /// control point of its second derivative, a spline over the second
    /// differences of its control points, each scaled by the knot spans it
    /// straddles (*The NURBS Book* §3.3), whose hull holds it; for a
    /// rational spline, whose second derivative is no spline, the bound
    /// from the nets of its Bézier pieces ([`NurbsCurve::derivative_bounds`],
    /// proven also for a rational curve). Where the range runs past the
    /// domain, the larger of that and the bound of the end pieces carried
    /// on ([`NurbsCurve::continued_derivative_bounds`], none where they
    /// have none), as [`NurbsCurve::speed_bound`]. A range within the
    /// domain gets the same bound, bit for bit, whatever it is.
    ///
    /// It bounds the second derivative inside each knot span, where there
    /// is one: at a knot inside the domain repeated as often as the degree
    /// the tangent may turn at once (the derivative's control point there
    /// stands for that turn, and is left out), so a caller that holds a
    /// stretch to its chord by it (within `bound · h² / 8` for a stretch
    /// `h` long) holds only a stretch inside one such knot's sides.
    pub fn turn_bound(&self, range: (f64, f64)) -> Option<f64> {
        let within = self.turn_bound_within();
        if !self.runs_past_domain(range) {
            return within;
        }
        let (_, second) = self.continued_derivative_bounds(range)?;
        within.map(|bound| bound.max(second))
    }

    /// [`NurbsCurve::turn_bound`] over the domain.
    fn turn_bound_within(&self) -> Option<f64> {
        if self.weights().iter().any(|&w| (w - 1.0).abs() > 1e-12) {
            return self.derivative_bounds().map(|(_, second)| second);
        }
        let (degree, knots, points) = (self.degree(), self.knots(), self.control_points());
        if degree < 2 {
            return Some(0.0);
        }
        let first: Vec<Vec3> = points
            .windows(2)
            .enumerate()
            .map(|(i, pair)| {
                let (Some(&lo), Some(&hi), &[a, b]) =
                    (knots.get(i + 1), knots.get(i + degree + 1), pair)
                else {
                    return Vec3::ZERO;
                };
                if hi > lo {
                    (b - a) * (degree as f64 / (hi - lo))
                } else {
                    Vec3::ZERO
                }
            })
            .collect();
        let mut bound = 0.0_f64;
        for (i, pair) in first.windows(2).enumerate() {
            let (Some(&lo), Some(&hi), &[a, b]) =
                (knots.get(i + 2), knots.get(i + degree + 1), pair)
            else {
                continue;
            };
            if hi > lo {
                bound = bound.max((b - a).length() * ((degree - 1) as f64) / (hi - lo));
            }
        }
        bound.is_finite().then_some(bound)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use craft3d_math::Frame;

    /// The boolean's `spline_speed_bound` as it was in `boolean/hits.rs`
    /// on fc9daf91, word for word: the bits [`NurbsCurve::speed_bound`]
    /// keeps.
    fn speed_on_fc9daf91(c: &NurbsCurve) -> f64 {
        let degree = c.degree();
        let (knots, points, weights) = (c.knots(), c.control_points(), c.weights());
        let size = Bbox3::from_points(points.iter().copied()).diagonal();
        if !size.is_finite() || !weights.iter().all(|w| w.is_finite() && *w > 0.0) {
            return f64::INFINITY;
        }
        let (mut lightest, mut heaviest) = (f64::INFINITY, 0.0_f64);
        for &w in weights {
            lightest = lightest.min(w);
            heaviest = heaviest.max(w);
        }
        let mut bound = 0.0_f64;
        for (i, (pair, weight)) in points.windows(2).zip(weights.windows(2)).enumerate() {
            let (Some(&lo), Some(&hi)) = (knots.get(i + 1), knots.get(i + degree + 1)) else {
                continue;
            };
            let (&[a, b], &[wa, wb]) = (pair, weight) else {
                continue;
            };
            if hi > lo {
                let reach = heaviest * a.distance(b) + (wb - wa).abs() * size;
                let span = degree as f64 * reach / (hi - lo);
                if !span.is_finite() {
                    return f64::INFINITY;
                }
                bound = bound.max(span);
            }
        }
        let speed = bound / lightest;
        if speed.is_finite() {
            speed
        } else {
            f64::INFINITY
        }
    }

    /// The boolean's `spline_turn_bound` as it was on fc9daf91, word for
    /// word.
    fn turn_on_fc9daf91(c: &NurbsCurve) -> Option<f64> {
        if c.weights().iter().any(|&w| (w - 1.0).abs() > 1e-12) {
            return c.derivative_bounds().map(|(_, second)| second);
        }
        let (degree, knots, points) = (c.degree(), c.knots(), c.control_points());
        if degree < 2 {
            return Some(0.0);
        }
        let first: Vec<Vec3> = points
            .windows(2)
            .enumerate()
            .map(|(i, pair)| {
                let (Some(&lo), Some(&hi), &[a, b]) =
                    (knots.get(i + 1), knots.get(i + degree + 1), pair)
                else {
                    return Vec3::ZERO;
                };
                if hi > lo {
                    (b - a) * (degree as f64 / (hi - lo))
                } else {
                    Vec3::ZERO
                }
            })
            .collect();
        let mut bound = 0.0_f64;
        for (i, pair) in first.windows(2).enumerate() {
            let (Some(&lo), Some(&hi), &[a, b]) =
                (knots.get(i + 2), knots.get(i + degree + 1), pair)
            else {
                continue;
            };
            if hi > lo {
                bound = bound.max((b - a).length() * ((degree - 1) as f64) / (hi - lo));
            }
        }
        bound.is_finite().then_some(bound)
    }

    /// A seeded number in `[0, 1)` (splitmix64).
    fn next(state: &mut u64) -> f64 {
        *state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = *state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^= z >> 31;
        (z >> 11) as f64 / (1u64 << 53) as f64
    }

    /// A random spline: degree 1 to 5, clamped or not, knots repeated up to
    /// the degree inside (never more: no jump), weights all 1, all alike but
    /// not 1, or spread, at sizes from 1e-3 to 1e6.
    fn wandering(state: &mut u64) -> NurbsCurve {
        loop {
            if let Some(curve) = wandering_once(state) {
                return curve;
            }
        }
    }

    /// One try at [`wandering`]: `None` where the knots leave no domain.
    fn wandering_once(state: &mut u64) -> Option<NurbsCurve> {
        let degree = 1 + (next(state) * 5.0) as usize;
        let count = degree + 1 + (next(state) * 9.0) as usize;
        let size = [1e-3, 1.0, 1e3, 1e6][(next(state) * 4.0) as usize % 4];
        let clamped = next(state) < 0.7;
        let mut knots = Vec::new();
        let mut value = 0.0;
        while knots.len() < count + degree + 1 {
            let repeat = if clamped && knots.is_empty() {
                degree + 1
            } else {
                1 + (next(state) * degree as f64) as usize
            };
            for _ in 0..repeat {
                knots.push(value);
            }
            value += 0.1 + next(state);
        }
        knots.truncate(count + degree + 1);
        if clamped {
            let end = *knots.get(count)?;
            for k in knots.iter_mut().skip(count) {
                *k = end;
            }
        }
        let points = (0..count)
            .map(|_| Vec3::new(next(state), next(state), next(state)) * size)
            .collect();
        let weights = match (next(state) * 3.0) as usize {
            0 => vec![1.0; count],
            1 => vec![0.25 + 3.0 * next(state); count],
            _ => (0..count).map(|_| 0.1 + 4.0 * next(state)).collect(),
        };
        NurbsCurve::new(degree, knots, points, weights).ok()
    }

    /// The move changed no bit: on 4 000 random splines (none with a knot
    /// repeated past its degree), over the domain, a range inside it and
    /// ranges past either end, the speed and turn bounds are the boolean's
    /// of fc9daf91 bit for bit within the domain, and past it the larger of
    /// those and the continued pieces' bound.
    #[test]
    fn the_bounds_are_the_booleans_bit_for_bit() {
        let mut state = 7_u64;
        let mut past = 0;
        for _ in 0..4000 {
            let curve = wandering(&mut state);
            let (d0, d1) = curve.domain();
            let w = d1 - d0;
            let (speed, turn) = (speed_on_fc9daf91(&curve), turn_on_fc9daf91(&curve));
            for range in [(d0, d1), (d0 + 0.3 * w, d0 + 0.6 * w)] {
                assert_eq!(curve.speed_bound(range).to_bits(), speed.to_bits());
                assert_eq!(
                    curve.turn_bound(range).map(f64::to_bits),
                    turn.map(f64::to_bits)
                );
            }
            for range in [(d0 - 0.2 * w, d1), (d0, d1 + 0.3 * w)] {
                let continued = curve.continued_derivative_bounds(range);
                let expected_speed = continued.map_or(f64::INFINITY, |(first, _)| speed.max(first));
                assert_eq!(curve.speed_bound(range).to_bits(), expected_speed.to_bits());
                let expected_turn = continued.and_then(|(_, second)| turn.map(|t| t.max(second)));
                assert_eq!(
                    curve.turn_bound(range).map(f64::to_bits),
                    expected_turn.map(f64::to_bits)
                );
                past += usize::from(continued.is_some());
            }
        }
        assert!(past > 4000, "{past}");
    }

    /// A cubic with a knot inside its domain repeated four times between
    /// two control points that differ jumps there: it has no speed bound
    /// (the boolean's skipped the empty span and gave the polygon's other
    /// legs' bound, which two points either side of the knot do not keep
    /// to). The same knots at the domain's ends, or between two control
    /// points that are one (no jump), leave the bound as it was.
    #[test]
    fn a_spline_that_jumps_inside_its_domain_has_no_speed_bound() {
        let points = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 2.0, 0.5),
            Vec3::new(3.0, -1.0, 2.0),
            Vec3::new(4.0, 4.0, -1.0),
            Vec3::new(6.0, 0.0, 0.0),
            Vec3::new(7.0, 1.0, 3.0),
            Vec3::new(8.0, 0.0, 0.0),
            Vec3::new(9.0, 2.0, 1.0),
        ];
        let knots = vec![0.0, 0.0, 0.0, 0.0, 0.5, 0.5, 0.5, 0.5, 1.0, 1.0, 1.0, 1.0];
        let jumps = NurbsCurve::polynomial(3, knots.clone(), points.clone()).unwrap();
        assert!(jumps.eval(0.5 - 1e-12).distance(jumps.eval(0.5)) > 1.0);
        assert!(jumps.speed_bound(jumps.domain()).is_infinite());
        assert!(jumps.speed_bound((0.1, 0.2)).is_infinite());
        assert!(speed_on_fc9daf91(&jumps).is_finite());
        // The two points either side of the knot one: no jump.
        let mut joined = points.clone();
        joined[4] = joined[3];
        let joined = NurbsCurve::polynomial(3, knots, joined).unwrap();
        assert!(joined.eval(0.5 - 1e-12).distance(joined.eval(0.5)) < 1e-9);
        assert_eq!(
            joined.speed_bound(joined.domain()).to_bits(),
            speed_on_fc9daf91(&joined).to_bits()
        );
        // Five equal knots at the start of a cubic's domain: an empty span
        // there, no jump inside.
        let ends = NurbsCurve::polynomial(
            3,
            vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.4, 1.0, 1.0, 1.0, 1.0, 1.0],
            points[..7].to_vec(),
        )
        .unwrap();
        assert_eq!(
            ends.speed_bound(ends.domain()).to_bits(),
            speed_on_fc9daf91(&ends).to_bits()
        );
    }

    /// The bounds hold at samples: the speed sampled finely, and the second
    /// derivative as the change of the first over a short way, inside each
    /// knot span, on 600 random splines, rational ones among them.
    #[test]
    fn the_bounds_hold_at_samples() {
        let mut state = 11_u64;
        let mut unbounded = 0;
        for _ in 0..600 {
            let curve = wandering(&mut state);
            let (d0, d1) = curve.domain();
            let speed = curve.speed_bound((d0, d1));
            let Some(turn) = curve.turn_bound((d0, d1)) else {
                unbounded += 1;
                continue;
            };
            let knots = curve.knots();
            for pair in knots.windows(2) {
                let (lo, hi) = (pair[0].max(d0), pair[1].min(d1));
                if hi <= lo {
                    continue;
                }
                let h = 1e-6 * (hi - lo);
                for j in 1..32 {
                    let t = lo + (hi - lo) * f64::from(j) / 32.0;
                    let (_, first) = curve.derivatives(t);
                    assert!(
                        first.length() <= speed * (1.0 + 1e-9),
                        "{} > {speed}",
                        first.length()
                    );
                    let change = curve.derivatives(t + h).1 - curve.derivatives(t - h).1;
                    let second = change.length() / (2.0 * h);
                    assert!(
                        second <= turn * (1.0 + 1e-4) + 1e-9 * speed / (hi - lo),
                        "{second} > {turn}"
                    );
                }
            }
        }
        assert!(unbounded < 6, "{unbounded} of 600 with no turn bound");
        // A circle as a rational spline: its speed is at most the bound.
        let circle = NurbsCurve::circle(&Frame::WORLD, 2.5).unwrap();
        let speed = circle.speed_bound(circle.domain());
        for k in 0..=1000 {
            let fast = circle.derivatives(f64::from(k) / 1000.0).1.length();
            assert!(fast <= speed, "{fast} > {speed}");
        }
    }
}
