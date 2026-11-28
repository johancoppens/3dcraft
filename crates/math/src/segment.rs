//! Straight segments in space: the distance from a point to a segment, the
//! nearest points of two segments, and a bound from below of how near two
//! segments come.
//!
//! The kernel and `craft3d-geom` each had copies of these (the boolean's
//! near look and its section, the face operations' passes, the proof that
//! two curves are apart). They were brought here as they were, bit for bit
//! (the consolidation of 2026-11-28, step (a)): copies that give the same
//! bits for every input are one function, and copies that differ (where a
//! segment is a point, where two are parallel, where a product overflows)
//! are functions of their own, each saying how it differs. Choosing one
//! per question is the next step.
//!
//! Only [`point_segment`], and [`segment_gap`] through it, take a segment
//! whose squared length overflows (longer than about 1.3e154) as they
//! should; the others give 0, 1 or not a number for its parameters there.

use crate::Vec3;

/// The distance from `p` to the segment from `s0` to `s1` (a point where
/// they are one). Where a product that gives its nearest point's parameter
/// overflows (a segment or a point further than about 1.3e154 along it),
/// the parameter is taken with both scaled to at most 1 in each
/// coordinate, which moves no parameter (2026-11-28: unscaled it was 0, 1
/// or not a number, wherever the nearest point lay; the review of the near
/// look's `edge_off_face`). Not a number where a difference of the points
/// is past the largest number, which no caller reads as far.
pub fn point_segment(p: Vec3, s0: Vec3, s1: Vec3) -> f64 {
    let (w, d) = (p - s0, s1 - s0);
    if !(w.is_finite() && d.is_finite()) {
        return f64::NAN;
    }
    let (wd, dd) = (w.dot(d), d.dot(d));
    let t = if wd.is_finite() && dd.is_finite() {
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
    p.distance(s0 + d * t)
}

/// A bound from below of the distance between the segments `a0 a1` and
/// `b0 b1` (either may be a point), to rounding: the least of each end's
/// distance to the other segment ([`point_segment`]) and, unless the two
/// are parallel, of the distance between the lines through them less what
/// rounding could add to it. The distance is one of these (at an end of
/// one segment, or between the insides of both, where it is the lines'),
/// and the lines' distance is never more than the segments'. Zero for
/// points that are not finite, and where an end's distance is not a
/// number (which `f64::min` would drop).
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
    let mut gap = e0.min(e1).min(e2).min(e3);
    let (d1, d2) = (a1 - a0, b1 - b0);
    let n = d1.cross(d2);
    let length = n.length();
    if length > 0.0 {
        let r = a0 - b0;
        let error = 16.0 * f64::EPSILON * r.length() * d1.length() * d2.length();
        let lines = (r.dot(n).abs() - error) / length;
        gap = gap.min(lines.max(0.0));
    }
    if gap.is_finite() { gap } else { 0.0 }
}

/// The parameters of the points of the segments `p0 p1` and `q0 q1`
/// nearest each other, each a share of its segment (0 at its first point,
/// 1 at its second), by the clamped solution of the lines' normal
/// equations, the second's clamp carried back to the first (Ericson, *Real-Time
/// Collision Detection*, 5.1.9). How it differs from [`nearest_points`]:
/// `None` where either segment is a point (its squared length not above
/// 0) or a share is not a number, and two segments within
/// `a e − b² ≤ 1e-14 a e` of parallel take the first's share as 0 before
/// the second's is found (the near look's edges of two lines).
pub fn nearest_params(p0: Vec3, p1: Vec3, q0: Vec3, q1: Vec3) -> Option<(f64, f64)> {
    let d1 = p1 - p0;
    let d2 = q1 - q0;
    let r = p0 - q0;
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
/// above 0 (the face operations' passes).
pub fn nearest_points(p0: Vec3, p1: Vec3, q0: Vec3, q1: Vec3) -> (f64, f64, f64) {
    let (d1, d2, r) = (p1 - p0, q1 - q0, p0 - q0);
    let (a, e, f) = (d1.dot(d1), d2.dot(d2), d2.dot(r));
    let (s, t);
    if a <= 0.0 && e <= 0.0 {
        (s, t) = (0.0, 0.0);
    } else if a <= 0.0 {
        s = 0.0;
        t = (f / e).clamp(0.0, 1.0);
    } else {
        let c = d1.dot(r);
        if e <= 0.0 {
            t = 0.0;
            s = (-c / a).clamp(0.0, 1.0);
        } else {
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
            (s, t) = (along, across);
        }
    }
    let gap = (p0 + d1 * s).distance(q0 + d2 * t);
    (s, t, gap)
}

/// The shares (0 to 1) of the points of the segments `a0 a1` and `b0 b1`
/// nearest each other, and how far apart those points are, as
/// [`nearest_points`] finds them but in one formula for every case, with
/// a guard on each division instead of a branch for a point. How it
/// differs: where `b0 b1` is a point and `a0 a1` is not, the share along
/// `a0 a1` is left at 0, so the distance is that from `a0` to the point,
/// which may be more than the least (`nearest_points` projects the point
/// onto the segment there); where `a0 a1` is a point, the two agree. (The
/// proof that two curves are apart, `certify::curves_apart`, whose chords
/// are points only where a piece of its curve does not move.)
pub fn nearest_points_unbranched(a0: Vec3, a1: Vec3, b0: Vec3, b1: Vec3) -> (f64, f64, f64) {
    let (d1, d2, r) = (a1 - a0, b1 - b0, a0 - b0);
    let (a, e, f) = (d1.dot(d1), d2.dot(d2), d2.dot(r));
    let (c, b) = (d1.dot(r), d1.dot(d2));
    let denominator = a * e - b * b;
    let mut s = if denominator > 0.0 {
        ((b * f - c * e) / denominator).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let mut t = if e > 0.0 { (b * s + f) / e } else { 0.0 };
    if t < 0.0 {
        t = 0.0;
        s = if a > 0.0 {
            (-c / a).clamp(0.0, 1.0)
        } else {
            0.0
        };
    } else if t > 1.0 {
        t = 1.0;
        s = if a > 0.0 {
            ((b - c) / a).clamp(0.0, 1.0)
        } else {
            0.0
        };
    }
    (s, t, (a0 + d1 * s).distance(b0 + d2 * t))
}

/// The distance between the segments from `a.0` to `a.1` and from `b.0`
/// to `b.1` (either may be a point). How it differs from
/// [`nearest_points`]: the closest points by the lines' normal equations
/// with each share clamped on its own (from both segments' side), not the
/// one clamp carried back to the other, and the least of that and the four
/// end-to-segment distances (which covers parallel and degenerate
/// segments); the ends' distances are the unscaled projection (not
/// [`point_segment`]'s). NaN where a point is not finite (the boolean
/// section's chords of two edges on one surface).
pub fn segments_apart(a: (Vec3, Vec3), b: (Vec3, Vec3)) -> f64 {
    let to_segment = |p: Vec3, (s0, s1): (Vec3, Vec3)| {
        let d = s1 - s0;
        let len2 = d.dot(d);
        let t = if len2 > 0.0 {
            ((p - s0).dot(d) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        p.distance(s0 + d * t)
    };
    let mut best = to_segment(a.0, b)
        .min(to_segment(a.1, b))
        .min(to_segment(b.0, a))
        .min(to_segment(b.1, a));
    let (u, v, w) = (a.1 - a.0, b.1 - b.0, a.0 - b.0);
    let (uu, uv, vv, uw, vw) = (u.dot(u), u.dot(v), v.dot(v), u.dot(w), v.dot(w));
    let det = uu * vv - uv * uv;
    if det > 0.0 {
        let s = ((uv * vw - vv * uw) / det).clamp(0.0, 1.0);
        let t = ((uu * vw - uv * uw) / det).clamp(0.0, 1.0);
        best = best.min((a.0 + u * s).distance(b.0 + v * t));
    }
    if [a.0, a.1, b.0, b.1].iter().any(|p| !p.is_finite()) {
        return f64::NAN;
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    /// Every variant gives the least distance of two crossing, two skew
    /// and two parallel segments, a point beside a segment and two points,
    /// in closed form (at 1e-3, 1 and 1e6).
    #[test]
    fn every_variant_gives_the_least_distance_of_plain_segments() {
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
            let (s2, t2, d2) = nearest_points_unbranched(a0, a1, b0, b1);
            assert_eq!((s2, t2, d2), (s, t, d));
            assert_eq!(nearest_params(a0, a1, b0, b1), Some((s, t)));
            assert!(close(segments_apart((a0, a1), (b0, b1)), want));
            let gap = segment_gap(a0, a1, b0, b1);
            assert!(gap <= want && gap >= want * (1.0 - 1e-12), "{k}: {gap}");
            // Parallel, side by side at 3 and overlapping along x.
            let (c0, c1) = (v(0.0, 3.0, 0.0) * k, v(4.0, 3.0, 0.0) * k);
            let want = 3.0 * k;
            assert!(close(nearest_points(a0, a1, c0, c1).2, want));
            assert!(close(segments_apart((a0, a1), (c0, c1)), want));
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

    /// Where the second segment is a point and the first is not, the
    /// unbranched variant leaves the first's share at 0 and gives the
    /// distance from its start, more than the least, which
    /// [`nearest_points`] and [`segments_apart`] give; where the first is
    /// the point, all agree. (A difference kept as it was found, for the
    /// next step to choose by.)
    #[test]
    fn the_unbranched_variant_measures_a_point_from_the_start() {
        let (a0, a1) = (v(0.0, 0.0, 0.0), v(10.0, 0.0, 0.0));
        let p = v(5.0, 1.0, 0.0);
        assert_eq!(nearest_points(a0, a1, p, p), (0.5, 0.0, 1.0));
        assert_eq!(segments_apart((a0, a1), (p, p)), 1.0);
        let (s, t, d) = nearest_points_unbranched(a0, a1, p, p);
        assert_eq!((s, t), (0.0, 0.0));
        assert_eq!(d, a0.distance(p));
        assert_eq!(nearest_points_unbranched(p, p, a0, a1), (0.0, 0.5, 1.0));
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

    /// The overflow of a long segment's product: [`point_segment`] scales
    /// and finds the point a unit from the middle of a segment 2e200 long;
    /// [`segment_gap`] keeps two such segments a unit apart within 1.
    /// Points past the largest number are not a number, and 0 to the gap.
    #[test]
    fn a_segment_whose_square_overflows_is_measured_scaled() {
        let (left, right) = (v(-1e200, 0.0, 0.0), v(1e200, 0.0, 0.0));
        let one = v(0.0, 1.0, 0.0);
        assert!((point_segment(one, left, right) - 1.0).abs() < 1e-12);
        assert!(segment_gap(left, right, one, one + Vec3::X) <= 1.0);
        let past = point_segment(
            v(1.5e308, 0.0, 0.0),
            v(-1.5e308, 0.0, 0.0),
            v(-1.5e308, 1.0, 0.0),
        );
        assert!(past.is_nan());
        let nan = v(f64::NAN, 0.0, 0.0);
        assert_eq!(segment_gap(nan, left, one, right), 0.0);
        assert!(segments_apart((nan, left), (one, right)).is_nan());
    }
}
