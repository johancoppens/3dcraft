//! Points, straight segments and boxes in the plane, as `[x, y]` and
//! `[min x, min y, max x, max y]`: the distance from a point to a segment,
//! between two segments and between two boxes.
//!
//! One function per question, as [`crate::segment`] in space (the
//! consolidation of 2026-11-28: step (a) brought the copies of the
//! kernel's plane splines and sheet metal here as they were, step (b)
//! chose among them and moved the plane profiles', origami's and the
//! region check's here, 2026-11-29):
//!
//! - [`nearest_on_segment`]: the distance from a point to a segment and
//!   the share of its nearest point; [`point_segment`], the distance alone.
//! - [`segment_segment`]: the least distance between two segments.
//! - [`box_gap`]: the distance between two boxes.
//!
//! Each takes long and short segments as the others (where a square or a
//! product would leave the normal range it is taken of differences divided
//! by a scale, which moves no share and no sign), and gives the bits it
//! gave before inside that range.

use crate::{Portable, power_at_most};

/// A point in the plane.
type P2 = [f64; 2];

fn sub(a: P2, b: P2) -> P2 {
    [a[0] - b[0], a[1] - b[1]]
}

fn dot(a: P2, b: P2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

fn distance(a: P2, b: P2) -> f64 {
    (a[0] - b[0]).phypot(a[1] - b[1])
}

/// The distance from `p` to the segment from `a` to `b`, and the share of
/// the segment's point nearest it (0 at `a`, 1 at `b`). Where a product
/// that gives the share overflows (a segment or a point further than
/// about 1.3e154 along it), or the segment's square falls below the normal
/// range (a segment shorter than about 1.5e-154, not a point), the share
/// is taken with both scaled to at most 1 in each coordinate, which moves
/// no share (2026-11-28, as [`crate::segment::point_segment`]'s: unscaled
/// it was 0, measured from the start, or not a number; the short segment
/// 2026-11-29). The distance is `hypot`'s, safe for any finite size. Not a
/// number where a point or a difference of two is not finite.
pub fn nearest_on_segment(p: P2, a: P2, b: P2) -> (f64, f64) {
    let (w, d) = (sub(p, a), sub(b, a));
    if !w.iter().chain(&d).all(|x| x.is_finite()) {
        return (f64::NAN, f64::NAN);
    }
    let (wd, l2) = (dot(w, d), dot(d, d));
    let t = if wd.is_finite() && l2.is_finite() && (l2 >= f64::MIN_POSITIVE || d == [0.0, 0.0]) {
        if l2 > 0.0 {
            (wd / l2).clamp(0.0, 1.0)
        } else {
            0.0
        }
    } else {
        let m = w[0].abs().max(w[1].abs()).max(d[0].abs()).max(d[1].abs());
        let (w, d) = ([w[0] / m, w[1] / m], [d[0] / m, d[1] / m]);
        let l2 = dot(d, d);
        if l2 > 0.0 {
            (dot(w, d) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        }
    };
    (
        distance(p, [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]),
        t,
    )
}

/// The distance from `p` to the segment from `a` to `b`:
/// [`nearest_on_segment`]'s.
pub fn point_segment(p: P2, a: P2, b: P2) -> f64 {
    nearest_on_segment(p, a, b).0
}

/// Which side of the line from `p` through `q` the point `r` lies on: the
/// cross product `(q − p) × (r − p)`, positive to the left. Where it
/// overflows, or both its products are too small for their rounding to
/// keep its sign (below `MIN_POSITIVE / ε`), it is taken of the two
/// differences divided by powers of two each, which keeps the sign.
fn side(p: P2, q: P2, r: P2) -> f64 {
    let (u, v) = (sub(q, p), sub(r, p));
    let (x, y) = (u[0] * v[1], u[1] * v[0]);
    let cross = x - y;
    if cross.is_finite() && x.abs().max(y.abs()) >= f64::MIN_POSITIVE / f64::EPSILON {
        return cross;
    }
    if !(u[0].is_finite() && u[1].is_finite() && v[0].is_finite() && v[1].is_finite()) {
        return f64::NAN;
    }
    let scaled = |w: P2| {
        let s = power_at_most(w[0].abs().max(w[1].abs()));
        [w[0] / s, w[1] / s]
    };
    let (u, v) = (scaled(u), scaled(v));
    u[0] * v[1] - u[1] * v[0]
}

/// The least distance between the straight segments `a`–`b` and `c`–`d`:
/// 0 when they cross (the ends of each strictly on either side of the
/// other's line, the sides compared by sign: a product of two, which can
/// overflow or fall to 0, is not taken since 2026-11-29), else the least
/// of the four end-to-segment distances ([`point_segment`]). Not a number
/// where a point is not finite or an end's distance is not one (where
/// `f64::min` would drop it: the plane splines' convention, a broken curve
/// reports nothing).
pub fn segment_segment(a: P2, b: P2, c: P2, d: P2) -> f64 {
    let either = |x: f64, y: f64| (x < 0.0 && y > 0.0) || (x > 0.0 && y < 0.0);
    if either(side(a, b, c), side(a, b, d)) && either(side(c, d, a), side(c, d, b)) {
        return 0.0;
    }
    let ends = [
        point_segment(a, c, d),
        point_segment(b, c, d),
        point_segment(c, a, b),
        point_segment(d, a, b),
    ];
    if ends.iter().any(|e| e.is_nan()) {
        return f64::NAN;
    }
    let [e0, e1, e2, e3] = ends;
    e0.min(e1).min(e2).min(e3)
}

/// The distance between two boxes `[min x, min y, max x, max y]`; zero
/// when they overlap, and zero, nothing proven, where a corner is not a
/// number (which `f64::max` would drop: the plane splines read such a box
/// as not apart).
pub fn box_gap(a: [f64; 4], b: [f64; 4]) -> f64 {
    if a.iter().chain(&b).any(|x| x.is_nan()) {
        return 0.0;
    }
    let dx = (b[0] - a[2]).max(a[0] - b[2]).max(0.0);
    let dy = (b[1] - a[3]).max(a[1] - b[3]).max(0.0);
    dx.phypot(dy)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A point beside a segment, past its end and on it; two segments that
    /// cross, that touch at an end and that lie apart; two boxes apart
    /// along a diagonal and overlapping: in closed form.
    #[test]
    fn distances_in_the_plane_are_their_closed_forms() {
        let close = |d: f64, want: f64| (d - want).abs() <= 1e-15 * want;
        let (a, b) = ([0.0, 0.0], [4.0, 0.0]);
        assert!(close(point_segment([1.0, 3.0], a, b), 3.0));
        assert!(close(point_segment([7.0, 4.0], a, b), 5.0));
        assert_eq!(point_segment([2.0, 0.0], a, b), 0.0);
        let (d, t) = nearest_on_segment([1.0, 3.0], a, b);
        assert!(close(d, 3.0) && t == 0.25, "{d} {t}");
        let (d, t) = nearest_on_segment([7.0, 4.0], a, b);
        assert!(close(d, 5.0) && t == 1.0, "{d} {t}");
        let (d, t) = nearest_on_segment([1.0, 3.0], a, a);
        assert!(close(d, 10.0_f64.sqrt()) && t == 0.0, "{d} {t}");
        assert_eq!(segment_segment(a, b, [1.0, -1.0], [1.0, 1.0]), 0.0);
        assert_eq!(segment_segment(a, b, [4.0, 0.0], [5.0, 1.0]), 0.0);
        assert!(close(segment_segment(a, b, [6.0, 0.0], [6.0, 2.0]), 2.0));
        assert!(close(
            box_gap([0.0, 0.0, 1.0, 1.0], [4.0, 5.0, 6.0, 6.0]),
            5.0
        ));
        assert_eq!(box_gap([0.0, 0.0, 2.0, 2.0], [1.0, 1.0, 3.0, 3.0]), 0.0);
    }

    /// The distance from a point to a segment longer than about 1.3e154,
    /// whose length's square overflows (2026-11-28): a unit from the middle
    /// of one 2e200 long (its parameter was not a number), and a unit from
    /// one 1.4e154 long near its start (its parameter was 0, the distance
    /// measured from the start, 1e150).
    #[test]
    fn the_distance_to_a_segment_longer_than_1e154_is_measured_square_to_it() {
        let d = point_segment([0.0, 1.0], [-1e200, 0.0], [1e200, 0.0]);
        assert!((d - 1.0).abs() < 1e-12, "{d:e}");
        let d = point_segment([1e150, 1.0], [0.0, 0.0], [1.4e154, 0.0]);
        assert!(d < 1e140, "{d:e}");
    }

    /// Every function from 1e150 to 1e300 across and from 1e-150 to
    /// 1e-300, in closed form to rounding: a point beside a segment, past
    /// its end and beside a point chord ([`nearest_on_segment`], with its
    /// share); two segments crossing (0), parallel side by side and an end
    /// beside a segment ([`segment_segment`]: the product of the sides
    /// overflowed past about 1e77 and fell to 0 below about 1e-77, and
    /// two crossing then were measured by their ends); two boxes apart.
    /// Not a number from the segments, and 0 from the boxes, where a point
    /// or a corner is not a number.
    #[test]
    fn plane_distances_of_long_and_short_segments_are_their_closed_forms() {
        for k in [1e150, 1e200, 1e250, 1e300, 1e-150, 1e-200, 1e-250, 1e-300] {
            let close = |d: f64, want: f64| (d - want).abs() <= 1e-14 * want;
            let at = |x: f64, y: f64| [x * k, y * k];
            let (a, b) = (at(-1.0, 0.0), at(1.0, 0.0));
            let (d, t) = nearest_on_segment(at(0.5, 0.75), a, b);
            assert!(
                close(d, 0.75 * k) && (t - 0.75).abs() < 1e-15,
                "{k:e}: {d:e} {t}"
            );
            assert!(close(point_segment(at(4.0, 4.0), a, b), 5.0 * k));
            assert!(close(point_segment(at(1.0, 3.0), b, b), 3.0 * k));
            assert_eq!(segment_segment(a, b, at(0.3, -1.0), at(0.3, 1.0)), 0.0);
            assert_eq!(segment_segment(at(0.3, -1.0), at(0.3, 1.0), b, a), 0.0);
            let parallel = segment_segment(a, b, at(-0.5, 3.0), at(1.5, 3.0));
            assert!(close(parallel, 3.0 * k), "{k:e}: {parallel:e}");
            let beside = segment_segment(a, b, at(2.0, -1.0), at(2.0, 1.0));
            assert!(close(beside, k), "{k:e}: {beside:e}");
            let boxes = box_gap(
                [a[0], a[1], b[0], b[0]],
                [4.0 * k, 5.0 * k, 6.0 * k, 6.0 * k],
            );
            assert!(close(boxes, 5.0 * k), "{k:e}: {boxes:e}");
        }
        let one = [1.0, 2.0];
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let x = [bad, 0.0];
            assert!(point_segment(x, one, [0.0, 0.0]).is_nan());
            assert!(point_segment(one, [0.0, 0.0], x).is_nan());
            assert!(segment_segment(x, one, [0.0, 0.0], [3.0, 1.0]).is_nan());
            assert!(segment_segment(one, [0.0, 0.0], [3.0, 1.0], x).is_nan());
        }
        assert_eq!(
            box_gap([f64::NAN, 0.0, 1.0, 1.0], [4.0, 5.0, 6.0, 6.0]),
            0.0
        );
        assert_eq!(
            box_gap([0.0, 0.0, 1.0, 1.0], [4.0, 5.0, f64::NAN, 6.0]),
            0.0
        );
    }
}
