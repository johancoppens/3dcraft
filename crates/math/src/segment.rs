//! Straight segments in space: the distance from a point to a segment,
//! where two segments are nearest, and a bound from below of how near two
//! segments come.
//!
//! One function per question (the consolidation of 2026-11-28: step (a)
//! brought the copies of the kernel and of `craft3d-geom` here as they
//! were, step (b) chose among them, 2026-11-29):
//!
//! - [`point_segment`]: the distance from a point to a segment.
//! - [`nearest_points`]: where two segments are nearest, and how far apart
//!   they are there (the face operations' passes, the engine's distance of
//!   two meshes, where the proof that two curves are apart looks).
//! - [`nearest_params`]: the same for the boolean's near look, which leaves
//!   two nearly parallel lines to their ends (it says how it differs).
//! - [`segment_gap`]: a bound from below of how near two segments come,
//!   for a proof that they are apart (the near look, the section's
//!   crossings of edges, the proof that two curves are apart).
//!
//! The section had a variant of its own, `segments_apart`: the least of
//! the four ends' distances and the distance between the points of the
//! lines' solution, each share clamped on its own. That is a pair of
//! points, so it is above the least distance wherever the solution is
//! ill-conditioned: two chords within about 1e-7 rad of parallel that
//! cross, at about half the chord times `ε / θ` (measured: above the least
//! distance by more than 64 units in the last place in 468 of 1 000 such
//! pairs at model scales), and its ends overflowed past about 1.3e154. It
//! is gone; the section takes [`segment_gap`].
//!
//! Every function here takes long and short segments as it takes the
//! others: where a square or a product of the differences would leave the
//! normal range (segments or distances past about 1.8e75 or below about
//! 5.5e-76 for a product of four, 1.3e154 and 1.5e-154 for a square), it is
//! taken of the differences divided by a power of two, which moves no
//! share and no sign, and lengths are [`Vec3::length_scaled`]. Inside that
//! range [`point_segment`], [`nearest_points`] and [`nearest_params`] give
//! the bits they gave before.

use crate::{Vec3, power_at_most};

/// A product of four differences of points stays in the normal range
/// where the largest of them lies between [`LOW`] and this (2^250, about
/// 1.8e75): `9 · 2^1000` is below the largest number.
const HIGH: f64 = f64::from_bits((1023 + 250) << 52);

/// 2^-250, about 5.5e-76: a product of four differences of this size is
/// about 2^-1000, above the least normal number.
const LOW: f64 = f64::from_bits((1023 - 250) << 52);

/// `v` divided by the power of two at or below its largest part, and that
/// power (1 for a zero vector or one that is not finite).
fn scaled(v: Vec3) -> (Vec3, f64) {
    let p = power_at_most(v.x.abs().max(v.y.abs()).max(v.z.abs()));
    (Vec3::new(v.x / p, v.y / p, v.z / p), p)
}

/// The two segments' directions `d1`, `d2` and the difference of their
/// starts `r`, divided by one power of two where their largest part lies
/// outside `[LOW, HIGH]`, so that every product of four of them is a
/// normal number; as they are inside it, and where a part is not finite.
/// Every share solved from them is the same either way.
fn in_range(d1: Vec3, d2: Vec3, r: Vec3) -> (Vec3, Vec3, Vec3) {
    let m = [d1, d2, r].iter().fold(0.0_f64, |m, v| {
        m.max(v.x.abs()).max(v.y.abs()).max(v.z.abs())
    });
    if !(m > 0.0 && m.is_finite()) || (LOW..=HIGH).contains(&m) {
        return (d1, d2, r);
    }
    let p = power_at_most(m);
    let s = |v: Vec3| Vec3::new(v.x / p, v.y / p, v.z / p);
    (s(d1), s(d2), s(r))
}

/// The distance from `p` to the segment from `s0` to `s1` (a point where
/// they are one). Where a product that gives its nearest point's parameter
/// overflows (a segment or a point further than about 1.3e154 along it),
/// or the segment's square falls below the normal range (a segment shorter
/// than about 1.5e-154, not a point), the parameter is taken with both
/// scaled to at most 1 in each coordinate, which moves no parameter
/// (2026-11-28, the review of the near look's `edge_off_face`: unscaled it
/// was 0, 1 or not a number, wherever the nearest point lay; the short
/// segment 2026-11-29), and the distance is [`Vec3::length_scaled`], so a
/// point further than 1.3e154 is measured too. Not a number where a
/// difference of the points is past the largest number (or not a number),
/// which no caller reads as far: [`segment_gap`] reads it as 0, the near
/// look's reach of a spline's hull as none, its distance to a ball as
/// inside.
pub fn point_segment(p: Vec3, s0: Vec3, s1: Vec3) -> f64 {
    let (w, d) = (p - s0, s1 - s0);
    if !(w.is_finite() && d.is_finite()) {
        return f64::NAN;
    }
    let (wd, dd) = (w.dot(d), d.dot(d));
    let t = if wd.is_finite() && dd.is_finite() && (dd >= f64::MIN_POSITIVE || d == Vec3::ZERO) {
        if dd > 0.0 {
            (wd / dd).clamp(0.0, 1.0)
        } else {
            0.0
        }
    } else {
        let m = [w.y, w.z, d.x, d.y, d.z]
            .into_iter()
            .fold(w.x.abs(), |most, v| most.max(v.abs()));
        let scaled = |v: Vec3| Vec3::new(v.x / m, v.y / m, v.z / m);
        let (w, d) = (scaled(w), scaled(d));
        let dd = d.dot(d);
        if dd > 0.0 {
            (w.dot(d) / dd).clamp(0.0, 1.0)
        } else {
            0.0
        }
    };
    (p - (s0 + d * t)).length_scaled()
}

/// A bound from below of the distance between the segments `a0 a1` and
/// `b0 b1` (either may be a point), for a proof that they are apart.
///
/// The least distance is at an end of one segment (where it is that end's
/// distance to the other, [`point_segment`]) or between the insides of
/// both, where it is the distance between the lines through them. So the
/// bound is the least of the four ends' distances and, where the
/// insides can be nearest, the lines' distance less what rounding could
/// add to it (16 ε |r| |d1| |d2| over the cross product's length). The
/// insides can be nearest only where the nearest points of the lines lie
/// on both segments; where they are proven beyond an end of one (the sign
/// of `n · (d2 × (a_i − b0))` gives which side of `b0 b1`'s plane through
/// the lines' common normal `a_i` lies on, so where the first share
/// falls, and `n · (d1 × (a0 − b_j))` the second's; each taken scaled, 16
/// ε of `|d1| |d2|² |a_i − b0|` or `|d1|² |d2| |a0 − b_j|` up for
/// rounding, about 6.3 ε of it worked through) the ends alone are the
/// least distance, and the lines' term is left out (2026-11-29: it is 0
/// for any two segments in one plane that are not parallel, the usual
/// case of a section's chords and on a planar face, where it passed no
/// pair over; the review of the proof that two curves are apart measured
/// +26 % to +40 % pairs from it).
///
/// Where the lines' term is taken it is raised to the ends' least
/// distance less how much nearer the insides can come: half the shorter
/// segment's length times `|u − w|` (`u`, `w` the unit directions, turned
/// within a right angle, eight units up for their rounding). Where the
/// nearest points are inside both segments, the nearest of the four ends
/// along its segment from them, `m` from them (at most half the shorter),
/// and the point `m` along the other from its nearest point the same way
/// lie on the segments, at most `m |u − w|` further apart than the nearest
/// points; so this is below the least distance too, and for two segments
/// that are nearly parallel it is near it, where the lines' term is 0 (its
/// allowance is more than it). (The proof that two curves are apart,
/// `certify::chords_gap`, took both bounds since 2026-11-29; they are one
/// here.)
///
/// So never above the least distance but for the rounding of an end's
/// distance: a few ε times the largest point's length (counted in units
/// in the last place of that length, up to twice as many). Measured
/// against an exact oracle on 2026-11-29: below 3.5 of them, at most 1.64
/// in 324 000 pairs of nine kinds at 1e-3 to 1e6, 1e-200 to 1e-60 and
/// 1e60 to 1e300, by the origin and off it, and 3.03 in the review's
/// 949 997 of its own, which never exceeded 3.46 ε times the largest
/// coordinate; the worst is a point chord on, or within rounding of, the
/// other's line, from [`point_segment`]'s rounding of its projection.
/// Callers that need it strictly below take 64 ε of their largest size
/// off, as the near look (of the largest coordinate) and
/// `certify::chords_gap` (of the largest point's length) do. Zero, nothing
/// proven, for points that are not finite, where an end's distance is
/// not a number (which `f64::min`
/// would drop: a difference of the points past the largest number) and
/// where the bound is not finite. Long and short segments are measured
/// scaled (the lines' term where its square, its allowance or its
/// numerator leaves the normal range: two chords whose cross product's
/// square underflows were taken as parallel, two 3e-82 long crossing at
/// the origin given 3e-82).
pub fn segment_gap(a0: Vec3, a1: Vec3, b0: Vec3, b1: Vec3) -> f64 {
    if !(a0.is_finite() && a1.is_finite() && b0.is_finite() && b1.is_finite()) {
        return 0.0;
    }
    let to = point_segment;
    let ends = [
        to(a0, b0, b1),
        to(a1, b0, b1),
        to(b0, a0, a1),
        to(b1, a0, a1),
    ];
    if ends.iter().any(|d| d.is_nan()) {
        return 0.0;
    }
    let [e0, e1, e2, e3] = ends;
    let nearest_end = e0.min(e1).min(e2).min(e3);
    let (d1, d2) = (a1 - a0, b1 - b0);
    let mut gap = nearest_end;
    if let Some(lines) = lines_gap(a0, b0, d1, d2).map(|l| l.max(0.0))
        && lines < gap
        && !lines_nearest_outside(a0, a1, b0, b1)
    {
        gap = lines.max(nearest_end - turned(d1, d2));
    }
    if gap.is_finite() { gap } else { 0.0 }
}

/// The distance between the lines through `a0` along `d1` and through
/// `b0` along `d2`, less what rounding could add to it (16 ε |r| |d1| |d2|
/// over the cross product's length, `r` = `a0 − b0`); `None` where they
/// are parallel (their cross product is 0). Where the square of the cross
/// product, the allowance or the numerator leaves the normal range, it is
/// taken of the three divided by powers of two each, which is exact, and
/// scaled back.
fn lines_gap(a0: Vec3, b0: Vec3, d1: Vec3, d2: Vec3) -> Option<f64> {
    let r = a0 - b0;
    let n = d1.cross(d2);
    let square = n.length_squared();
    if (f64::MIN_POSITIVE..f64::INFINITY).contains(&square) {
        let error = 16.0 * f64::EPSILON * r.length() * d1.length() * d2.length();
        let rn = r.dot(n);
        if error.is_finite() && rn.is_finite() && (error >= f64::MIN_POSITIVE || r == Vec3::ZERO) {
            return Some((rn.abs() - error) / square.sqrt());
        }
    }
    let ((d1, _), (d2, _), (r, scale)) = (scaled(d1), scaled(d2), scaled(r));
    let n = d1.cross(d2);
    if n == Vec3::ZERO || !n.is_finite() {
        return None;
    }
    let error = 16.0 * f64::EPSILON * r.length() * d1.length() * d2.length();
    Some((r.dot(n).abs() - error) / n.length() * scale)
}

/// Whether the nearest points of the lines through the segments `a0 a1`
/// and `b0 b1` are proven to lie beyond an end of one of them, so that the
/// segments are nearest at an end ([`segment_gap`]). With `u`, `v` the
/// directions and `n = u × v`, the first share is below 0 where
/// `n · (v × (a0 − b0)) < 0` and above 1 where `n · (v × (a1 − b0)) > 0`,
/// the second below 0 where `n · (u × (a0 − b0)) < 0` and above 1 where
/// `n · (u × (a0 − b1)) > 0`; each is taken of vectors divided by powers
/// of two (which keeps its sign) and must clear 16 ε of the product of the
/// four lengths, its rounding (the inputs' differences, two cross products
/// and a dot product: about 6.3 ε of it). False for parallel lines, whose
/// term is left out anyway.
fn lines_nearest_outside(a0: Vec3, a1: Vec3, b0: Vec3, b1: Vec3) -> bool {
    let ((u, _), (v, _)) = (scaled(a1 - a0), scaled(b1 - b0));
    let n = u.cross(v);
    if n == Vec3::ZERO || !n.is_finite() {
        return false;
    }
    let (lu, lv) = (u.length(), v.length());
    // `n · (along × r)` and what rounding could make of it.
    let side = |r: Vec3, along: Vec3, length: f64| {
        let (r, _) = scaled(r);
        (
            n.dot(along.cross(r)),
            16.0 * f64::EPSILON * lu * lv * length * r.length(),
        )
    };
    let below = |(side, error): (f64, f64)| side < -error;
    let above = |(side, error): (f64, f64)| side > error;
    below(side(a0 - b0, v, lv))
        || above(side(a1 - b0, v, lv))
        || below(side(a0 - b0, u, lu))
        || above(side(a0 - b1, u, lu))
}

/// How much nearer the insides of two segments along `d1` and `d2` can
/// come than their ends ([`segment_gap`]): half the shorter's length times
/// `|u − w|`, the unit directions turned within a right angle, eight units
/// up; 0 for a point, infinite where a direction cannot be found.
fn turned(d1: Vec3, d2: Vec3) -> f64 {
    let unit = |v: Vec3| {
        v.normalized().or_else(|| {
            if v.is_finite() {
                scaled(v).0.normalized()
            } else {
                None
            }
        })
    };
    let shorter = d1.length_scaled().min(d2.length_scaled());
    // A point (0), or a length that is not a number (none: the points are
    // finite where this is asked).
    let turn = if shorter == 0.0 {
        0.0
    } else if shorter.is_nan() {
        f64::INFINITY
    } else if let (Some(u), Some(w)) = (unit(d1), unit(d2)) {
        let w = if u.dot(w) < 0.0 { -w } else { w };
        (u - w).length() + 8.0 * f64::EPSILON
    } else {
        f64::INFINITY
    };
    0.5 * shorter * turn
}

/// The parameters of the points of the segments `p0 p1` and `q0 q1`
/// nearest each other, each a share of its segment (0 at its first point,
/// 1 at its second), by the clamped solution of the lines' normal
/// equations, the second's clamp carried back to the first (Ericson, *Real-Time
/// Collision Detection*, 5.1.9). How it differs from [`nearest_points`]:
/// `None` where either segment is a point (its squared length not above
/// 0) or a share is not a number, and two segments within
/// `a e − b² ≤ 1e-14 a e` of parallel take the first's share as 0 before
/// the second's is found (the near look's edges of two lines: it measures
/// no approach that close to an end, so two nearly parallel lines are
/// left to their ends' approaches). Long and short segments are solved
/// scaled (`in_range`); not a number where a difference of the points
/// is past the largest number, so `None`, which the near look reads as no
/// approach of the insides: their ends are measured on their own.
pub fn nearest_params(p0: Vec3, p1: Vec3, q0: Vec3, q1: Vec3) -> Option<(f64, f64)> {
    let (d1, d2, r) = in_range(p1 - p0, q1 - q0, p0 - q0);
    let a = d1.dot(d1);
    let e = d2.dot(d2);
    let f = d2.dot(r);
    if !(a > 0.0 && e > 0.0) {
        return None;
    }
    let c = d1.dot(r);
    let b = d1.dot(d2);
    let denom = a * e - b * b;
    let mut s = if denom > 1e-14 * a * e {
        ((b * f - c * e) / denom).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let mut t = (b * s + f) / e;
    if t < 0.0 {
        t = 0.0;
        s = (-c / a).clamp(0.0, 1.0);
    } else if t > 1.0 {
        t = 1.0;
        s = ((b - c) / a).clamp(0.0, 1.0);
    }
    (s.is_finite() && t.is_finite()).then_some((s, t))
}

/// Where the segments `p0 p1` and `q0 q1` are nearest: the share along
/// each (0 at its first point, 1 at its second), and how far apart they
/// are there. Ericson's clamped solution (*Real-Time Collision
/// Detection*, 5.1.9) with each case of a point taken apart: two points
/// are their distance, and a point and a segment the point's projection
/// onto it, clamped. Two segments are parallel where `a e − b²` is not
/// above 0 (the face operations' passes; the engine's distance of two
/// meshes; where the proof that two curves are apart looks at the curves,
/// `certify::curves_apart`). The exact distance of the two points it
/// finds, which for segments that are not nearly parallel is their least
/// distance to rounding: a proof that they are apart takes
/// [`segment_gap`]. Long and short segments are solved scaled
/// (`in_range`) and measured with [`Vec3::length_scaled`]. Not a number,
/// shares and distance, where a point or a difference of two is not
/// finite: the passes drop such a pair before its share is used, the
/// proof's witness then finds no meeting (the proof's answer comes from
/// [`segment_gap`], 0 there), and the engine's distance of two meshes,
/// whose points are a mesh's, takes the least with `f64::min`.
pub fn nearest_points(p0: Vec3, p1: Vec3, q0: Vec3, q1: Vec3) -> (f64, f64, f64) {
    let (d1, d2, r) = (p1 - p0, q1 - q0, p0 - q0);
    let (s, t) = nearest_shares(in_range(d1, d2, r));
    let gap = ((p0 + d1 * s) - (q0 + d2 * t)).length_scaled();
    (s, t, gap)
}

/// [`nearest_points`]' shares, of the directions and the difference of
/// the starts.
fn nearest_shares((d1, d2, r): (Vec3, Vec3, Vec3)) -> (f64, f64) {
    let (a, e, f) = (d1.dot(d1), d2.dot(d2), d2.dot(r));
    if a <= 0.0 && e <= 0.0 {
        return (0.0, 0.0);
    }
    if a <= 0.0 {
        return (0.0, (f / e).clamp(0.0, 1.0));
    }
    let c = d1.dot(r);
    if e <= 0.0 {
        return ((-c / a).clamp(0.0, 1.0), 0.0);
    }
    let b = d1.dot(d2);
    let denominator = a * e - b * b;
    let mut along = if denominator > 0.0 {
        ((b * f - c * e) / denominator).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let mut across = (b * along + f) / e;
    if across < 0.0 {
        across = 0.0;
        along = (-c / a).clamp(0.0, 1.0);
    } else if across > 1.0 {
        across = 1.0;
        along = ((b - c) / a).clamp(0.0, 1.0);
    }
    (along, across)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    /// Every function gives the least distance of two crossing, two skew
    /// and two parallel segments, a point beside a segment and two points,
    /// in closed form (at 1e-3, 1 and 1e6).
    #[test]
    fn every_function_gives_the_least_distance_of_plain_segments() {
        for k in [1e-3, 1.0, 1e6] {
            // Skew: x-axis segment and one along y at height 2.
            let (a0, a1) = (v(-1.0, 0.0, 0.0) * k, v(1.0, 0.0, 0.0) * k);
            let (b0, b1) = (v(0.5, -1.0, 2.0) * k, v(0.5, 1.0, 2.0) * k);
            let close = |d: f64, want: f64| (d - want).abs() <= 1e-14 * want;
            let want = 2.0 * k;
            let (s, t, d) = nearest_points(a0, a1, b0, b1);
            assert!(close(d, want), "{k}: {d}");
            assert!(
                (s - 0.75).abs() < 1e-14 && (t - 0.5).abs() < 1e-14,
                "{s} {t}"
            );
            assert_eq!(nearest_params(a0, a1, b0, b1), Some((s, t)));
            let gap = segment_gap(a0, a1, b0, b1);
            assert!(gap <= want && gap >= want * (1.0 - 1e-12), "{k}: {gap}");
            // Parallel, side by side at 3 and overlapping along x.
            let (c0, c1) = (v(0.0, 3.0, 0.0) * k, v(4.0, 3.0, 0.0) * k);
            let want = 3.0 * k;
            assert!(close(nearest_points(a0, a1, c0, c1).2, want));
            assert!(close(segment_gap(a0, a1, c0, c1), want));
            // A point beside the segment, and two points.
            let p = v(0.25, 0.0, -5.0) * k;
            assert!(close(point_segment(p, a0, a1), 5.0 * k));
            let (s, t, d) = nearest_points(p, p, a0, a1);
            assert!(s == 0.0 && (t - 0.625).abs() < 1e-14 && close(d, 5.0 * k));
            assert_eq!(nearest_points(p, p, b0, b0).2, p.distance(b0));
            assert_eq!(nearest_params(p, p, a0, a1), None);
        }
    }

    /// A point beside the middle of a segment is measured from its
    /// projection onto the segment, whichever of the two is given first:
    /// by [`nearest_points`] (the shares and the distance) and by
    /// [`segment_gap`] (at most the distance and within rounding of it).
    /// (A variant that left the first segment's share at 0 where the
    /// second was a point measured it from the segment's start: the proof
    /// that two curves are apart took it, and proved a loop that crosses a
    /// line apart from it; gone since, the review of the consolidation of
    /// 2026-11-28, 5(a).)
    #[test]
    fn a_point_beside_a_segment_is_measured_from_its_projection_either_way_round() {
        let (a0, a1) = (v(0.0, 0.0, 0.0), v(10.0, 0.0, 0.0));
        let p = v(5.0, 1.0, 0.0);
        assert_eq!(nearest_points(a0, a1, p, p), (0.5, 0.0, 1.0));
        assert_eq!(nearest_points(p, p, a0, a1), (0.0, 0.5, 1.0));
        for gap in [segment_gap(a0, a1, p, p), segment_gap(p, p, a0, a1)] {
            assert!((1.0 - 1e-15..=1.0).contains(&gap), "{gap}");
        }
    }

    /// Two segments nearer parallel than `a e − b² ≤ 1e-14 a e` take the
    /// first's share as 0 in [`nearest_params`], and the second's from it;
    /// [`nearest_points`], whose threshold is 0, takes the lines' solution
    /// there: a segment 2 long and one beside it rising by 1e-7 over its
    /// length (`a e − b²` about 4e-14 against 1.6e-13), whose lines are
    /// nearest a quarter along the first.
    #[test]
    fn nearly_parallel_segments_start_from_the_first_end_in_nearest_params() {
        let h = 5e-8;
        let (a0, a1) = (v(0.0, 0.0, 0.0), v(2.0, 0.0, 0.0));
        let (b0, b1) = (v(-1.0, 1.0, -1.5 * h), v(1.0, 1.0, 0.5 * h));
        let (s, t) = nearest_params(a0, a1, b0, b1).unwrap();
        assert_eq!(s, 0.0);
        assert!((t - 0.5).abs() < 1e-9, "{t}");
        let (s, t, _) = nearest_points(a0, a1, b0, b1);
        assert!(s > 0.1 && s < 0.4 && t > 0.6 && t < 0.9, "{s} {t}");
    }

    /// The closed forms of the long and short cases, at a scale `k`: two
    /// segments `2k` long crossing square at their middles, lifted by `k /
    /// 4` (least distance `k / 4`, shares one half), one beside the other
    /// along it at `3k` (parallel), a point `5k` beside the middle of one,
    /// and two points `k` apart.
    fn scaled_cases(k: f64) -> [(Vec3, Vec3, Vec3, Vec3, f64); 4] {
        [
            (
                v(-1.0, 0.0, 0.0) * k,
                v(1.0, 0.0, 0.0) * k,
                v(0.0, -1.0, 0.25) * k,
                v(0.0, 1.0, 0.25) * k,
                0.25 * k,
            ),
            (
                v(-1.0, 0.0, 0.0) * k,
                v(1.0, 0.0, 0.0) * k,
                v(-0.5, 3.0, 0.0) * k,
                v(1.5, 3.0, 0.0) * k,
                3.0 * k,
            ),
            (
                v(0.0, 5.0, 0.0) * k,
                v(0.0, 5.0, 0.0) * k,
                v(-1.0, 0.0, 0.0) * k,
                v(1.0, 0.0, 0.0) * k,
                5.0 * k,
            ),
            (
                v(0.0, 0.0, 1.0) * k,
                v(0.0, 0.0, 1.0) * k,
                v(0.0, 0.0, 2.0) * k,
                v(0.0, 0.0, 2.0) * k,
                k,
            ),
        ]
    }

    /// [`point_segment`] for a segment and a point from 1e150 to 1e300
    /// across, where the square of the segment, of the distance or of
    /// both overflows, and from 1e-150 to 1e-300, where they fall below the
    /// normal range: the closed form to rounding. A point chord is the
    /// distance to its point. Not a number where a point is not finite.
    #[test]
    fn point_segment_measures_long_and_short_segments() {
        for k in [1e150, 1e200, 1e250, 1e300, 1e-150, 1e-200, 1e-250, 1e-300] {
            let (s0, s1) = (v(-1.0, 0.0, 0.0) * k, v(1.0, 0.0, 0.0) * k);
            let d = point_segment(v(0.25, 0.75, 0.0) * k, s0, s1);
            assert!((d - 0.75 * k).abs() <= 1e-14 * k, "{k:e}: {d:e}");
            let past = point_segment(v(4.0, 4.0, 0.0) * k, s0, s1);
            assert!((past - 5.0 * k).abs() <= 1e-14 * k, "{k:e}: {past:e}");
            let point = point_segment(v(0.0, 0.0, 0.5) * k, s1, s1);
            assert!(
                (point - 1.118_033_988_749_895 * k).abs() <= 1e-14 * k,
                "{k:e}: {point:e}"
            );
        }
        let one = v(1.0, 2.0, 3.0);
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let x = v(bad, 0.0, 0.0);
            assert!(point_segment(x, one, Vec3::ZERO).is_nan());
            assert!(point_segment(one, x, Vec3::ZERO).is_nan());
            assert!(point_segment(one, Vec3::ZERO, x).is_nan());
        }
        assert!(point_segment(v(1.7e308, 0.0, 0.0), v(-1.7e308, 0.0, 0.0), one).is_nan());
    }

    /// [`nearest_points`] and [`nearest_params`] at 1e150 to 1e300 and
    /// 1e-150 to 1e-300 across, where the products of their solution
    /// overflow or fall below the normal range: the shares and the
    /// distance of the closed forms (unscaled the shares were not a number
    /// past about 1e77). Parallel segments and points as in the plain
    /// case. Not a number, shares and distance, where a point is not
    /// finite, and `None` from [`nearest_params`].
    #[test]
    fn nearest_points_solve_long_and_short_segments() {
        for k in [1e150, 1e200, 1e250, 1e300, 1e-150, 1e-200, 1e-250, 1e-300] {
            let cases = scaled_cases(k);
            for (i, (a0, a1, b0, b1, want)) in cases.into_iter().enumerate() {
                let (s, t, d) = nearest_points(a0, a1, b0, b1);
                assert!((d - want).abs() <= 1e-14 * want, "{k:e} {i}: {d:e}");
                assert!((0.0..=1.0).contains(&s) && (0.0..=1.0).contains(&t));
                if i == 0 {
                    assert!((s - 0.5).abs() < 1e-14 && (t - 0.5).abs() < 1e-14);
                    assert_eq!(nearest_params(a0, a1, b0, b1), Some((s, t)));
                }
            }
            // Parallel: the near look's shares start from the first end, so
            // the second's start, a quarter along the first.
            let [_, (a0, a1, b0, b1, want), ..] = cases;
            let (s, t) = nearest_params(a0, a1, b0, b1).unwrap();
            assert!((s - 0.25).abs() < 1e-14 && t == 0.0, "{k:e}: {s} {t}");
            let d = ((a0 + (a1 - a0) * s) - b0).length_scaled();
            assert!((d - want).abs() <= 1e-14 * want, "{k:e}: {d:e}");
        }
        let one = v(1.0, 2.0, 3.0);
        for bad in [f64::NAN, f64::INFINITY] {
            let x = v(bad, 0.0, 0.0);
            let (_, t, d) = nearest_points(x, one, Vec3::ZERO, one * 2.0);
            assert!(t.is_nan() && d.is_nan(), "{t} {d}");
            assert_eq!(nearest_params(x, one, Vec3::ZERO, one * 2.0), None);
        }
    }

    /// [`segment_gap`] at 1e150 to 1e300 and 1e-150 to 1e-300: within
    /// rounding below the closed forms (unscaled, two segments past about
    /// 1e77 long had their lines' term skipped as overflowing, and two
    /// crossing ones shorter than about 1e-77 were taken as parallel and
    /// given their ends' distance). Two crossing in the plane are 0. Zero,
    /// which every caller reads as not apart, where a point is not finite.
    #[test]
    fn the_gap_of_long_and_short_segments_is_their_distance_from_below() {
        for k in [1e150, 1e200, 1e250, 1e300, 1e-150, 1e-200, 1e-250, 1e-300] {
            for (i, (a0, a1, b0, b1, want)) in scaled_cases(k).into_iter().enumerate() {
                for gap in [segment_gap(a0, a1, b0, b1), segment_gap(b0, b1, a0, a1)] {
                    assert!(
                        gap <= want * (1.0 + 4.0 * f64::EPSILON) && gap >= want * (1.0 - 1e-12),
                        "{k:e} {i}: {gap:e} against {want:e}"
                    );
                }
            }
            let cross = [
                v(-1.0, 0.0, 0.0) * k,
                v(1.0, 0.0, 0.0) * k,
                v(0.3, -1.0, 0.0) * k,
                v(0.3, 1.0, 0.0) * k,
            ];
            let [a0, a1, b0, b1] = cross;
            assert_eq!(segment_gap(a0, a1, b0, b1), 0.0, "{k:e}");
        }
        let one = v(1.0, 2.0, 3.0);
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let x = v(bad, 0.0, 0.0);
            assert_eq!(segment_gap(x, one, Vec3::ZERO, one * 2.0), 0.0);
            assert_eq!(segment_gap(one, one * 2.0, Vec3::ZERO, x), 0.0);
        }
        // A difference past the largest number: an end's distance is not a
        // number, so 0.
        let far = v(1.7e308, 0.0, 0.0);
        assert_eq!(segment_gap(far, far, -far, one), 0.0);
    }

    /// Two chords 2000 long crossing at their middles at 1e-12 to 1e-6
    /// rad, in a plane: [`segment_gap`] is 0 (the section's variant gave
    /// the least of its ends, about 1000 θ, or the distance between the
    /// points of an ill-conditioned solution, and so passed a crossing of
    /// two edges within a millionth of a radian of parallel over); and one
    /// moved a millionth across at the same angles: where they still cross
    /// (from about 1e-9 rad up) 0 again, and where they are side by side
    /// the distance less at most 1000 θ.
    #[test]
    fn nearly_parallel_chords_that_cross_are_not_apart() {
        for angle in [1e-12, 1e-10, 1e-8, 3e-8, 1e-7, 1e-6] {
            let (s, c) = (
                angle * (1.0 - angle * angle / 6.0),
                1.0 - angle * angle / 2.0,
            );
            let at = v(3.0, -2.0, 7.0);
            let along = |x: f64, y: f64| at + v(x * c - y * s, x * s + y * c, 0.0);
            let (a0, a1) = (at - v(1000.0, 0.0, 0.0), at + v(1000.0, 0.0, 0.0));
            let (b0, b1) = (along(-1000.0, 0.0), along(1000.0, 0.0));
            assert_eq!(segment_gap(a0, a1, b0, b1), 0.0, "{angle:e}");
            assert_eq!(segment_gap(b0, b1, a1, a0), 0.0, "{angle:e}");
            // Moved a millionth across, in the same plane: its line meets
            // the first's 1e-6 / s from the first's middle (and 1e-6 c / s
            // from its own), so the chords cross where that is within
            // their half length, 1000 (from about 1e-9 rad up: here 1e-8
            // to 1e-6), and their least distance is 0. Below, the lines
            // meet beyond the chords, which are then nearest at the moved
            // one's start, a millionth less 1000 θ away. Both chords either
            // way round, and the pair either way.
            let (c0, c1) = (along(-1000.0, 1e-6), along(1000.0, 1e-6));
            let least = point_segment(c0, a0, a1).min(point_segment(a0, c0, c1));
            let orders = [
                (a0, a1, c0, c1),
                (a1, a0, c1, c0),
                (c0, c1, a0, a1),
                (c1, c0, a1, a0),
            ];
            for (k, (p0, p1, q0, q1)) in orders.into_iter().enumerate() {
                let gap = segment_gap(p0, p1, q0, q1);
                if 1e-6 / s <= 1000.0 {
                    assert_eq!(gap, 0.0, "{angle:e}, order {k}: they cross");
                } else {
                    assert!(gap <= least + 1e-12, "{angle:e}, {k}: {gap:e} {least:e}");
                    let lost = 1000.0 * (angle + 8.0 * f64::EPSILON) + 1e-12;
                    assert!(gap >= least - lost, "{angle:e}, {k}: {gap:e} {least:e}");
                }
            }
        }
    }

    /// Two chords whose lines meet beyond an end of one, in a plane at any
    /// angle and off it: [`segment_gap`] is their least distance (an end's)
    /// to rounding, not the lines' distance, 0 in the plane (the near
    /// look's gap and the proof that two curves are apart gave 0 there
    /// before 2026-11-29); and two whose lines meet inside both, lifted
    /// off each other, the lift less its allowance.
    #[test]
    fn the_gap_is_the_ends_where_the_lines_meet_beyond_them() {
        for lift in [0.0, 0.5] {
            for angle in [0.3, 1.0, std::f64::consts::FRAC_PI_2, 2.5] {
                let (s, c) = (crate::Portable::psin(angle), crate::Portable::pcos(angle));
                let (a0, a1) = (v(0.0, 0.0, 0.0), v(4.0, 0.0, 0.0));
                // From 1 beyond `a1` along the first line, at `angle`.
                let b0 = v(5.0, 0.0, lift);
                let b1 = b0 + v(3.0 * c, 3.0 * s, 0.0);
                let least = point_segment(a1, b0, b1).min(point_segment(b0, a0, a1));
                let gap = segment_gap(a0, a1, b0, b1);
                assert!(
                    gap <= least && gap >= least * (1.0 - 1e-14),
                    "{lift} {angle}: {gap} against {least}"
                );
            }
        }
        let gap = segment_gap(
            v(-1.0, 0.0, 0.0),
            v(1.0, 0.0, 0.0),
            v(0.0, -1.0, 0.5),
            v(0.0, 1.0, 0.5),
        );
        assert!((0.5 - 1e-14..=0.5).contains(&gap), "{gap}");
    }
}
