//! Points, straight segments and boxes in the plane, as `[x, y]` and
//! `[min x, min y, max x, max y]`: the distance from a point to a segment,
//! between two segments and between two boxes.
//!
//! Brought here from the kernel's plane splines and sheet metal as they
//! were, bit for bit (the consolidation of 2026-11-28, step (a)), as
//! [`crate::segment`] was in space: copies that differ are functions of
//! their own, each saying how it differs. Only [`point_segment`], and
//! [`segment_segment`] through it, take a segment whose squared length
//! overflows (longer than about 1.3e154) as they should.

use crate::Portable;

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

/// The distance from `p` to the segment from `a` to `b`. Where a product
/// that gives its nearest point's parameter overflows (a segment or a
/// point further than about 1.3e154 along it), the parameter is taken with
/// both scaled to at most 1 in each coordinate, which moves no parameter
/// (2026-11-28, as [`crate::segment::point_segment`]'s: unscaled it was 0,
/// measured from the start, or not a number).
pub fn point_segment(p: P2, a: P2, b: P2) -> f64 {
    let (w, d) = (sub(p, a), sub(b, a));
    let (wd, l2) = (dot(w, d), dot(d, d));
    let t = if wd.is_finite() && l2.is_finite() {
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
    distance(p, [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t])
}

/// The distance from `p` to the segment from `a` to `b`, and the point of
/// the segment nearest it. How it differs from [`point_segment`]: the
/// parameter is the unscaled projection, so where its products overflow
/// (a segment longer than about 1.3e154) it is 0, 1 or not a number.
pub fn nearest_on_segment_unscaled(p: P2, a: P2, b: P2) -> (f64, P2) {
    let d = sub(b, a);
    let l2 = dot(d, d);
    let t = if l2 > 0.0 {
        (dot(sub(p, a), d) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let q = [a[0] + d[0] * t, a[1] + d[1] * t];
    (distance(p, q), q)
}

/// The least distance between the straight segments `a`–`b` and `c`–`d`:
/// 0 when they cross, else the least of the four end-to-segment distances
/// ([`point_segment`]).
pub fn segment_segment(a: P2, b: P2, c: P2, d: P2) -> f64 {
    let side = |p: P2, q: P2, r: P2| {
        let (u, v) = (sub(q, p), sub(r, p));
        u[0] * v[1] - u[1] * v[0]
    };
    let (d1, d2) = (side(a, b, c), side(a, b, d));
    let (d3, d4) = (side(c, d, a), side(c, d, b));
    if d1 * d2 < 0.0 && d3 * d4 < 0.0 {
        return 0.0;
    }
    point_segment(a, c, d)
        .min(point_segment(b, c, d))
        .min(point_segment(c, a, b))
        .min(point_segment(d, a, b))
}

/// The distance between two boxes `[min x, min y, max x, max y]`; zero
/// when they overlap.
pub fn box_gap(a: [f64; 4], b: [f64; 4]) -> f64 {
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
        let (d, q) = nearest_on_segment_unscaled([1.0, 3.0], a, b);
        assert!(close(d, 3.0) && q == [1.0, 0.0], "{d} {q:?}");
        let (d, q) = nearest_on_segment_unscaled([7.0, 4.0], a, b);
        assert!(close(d, 5.0) && q == b, "{d} {q:?}");
        let (d, q) = nearest_on_segment_unscaled([1.0, 3.0], a, a);
        assert!(close(d, 10.0_f64.sqrt()) && q == a, "{d} {q:?}");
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
    /// measured from the start, 1e150). The unscaled projection's
    /// parameter is not a number there.
    #[test]
    fn the_distance_to_a_segment_longer_than_1e154_is_measured_square_to_it() {
        let d = point_segment([0.0, 1.0], [-1e200, 0.0], [1e200, 0.0]);
        assert!((d - 1.0).abs() < 1e-12, "{d:e}");
        let d = point_segment([1e150, 1.0], [0.0, 0.0], [1.4e154, 0.0]);
        assert!(d < 1e140, "{d:e}");
        let (d, _) = nearest_on_segment_unscaled([0.0, 1.0], [-1e200, 0.0], [1e200, 0.0]);
        assert!(d.is_nan(), "unscaled: {d:e}");
    }
}
