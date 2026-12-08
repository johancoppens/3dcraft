//! How `along_boundary` pairs a stretch with a piece of the boundary
//! (`footprint`), and that the pairing proves what is along it and nothing
//! that is not (2026-12-04, docs/design/booleans.md › *A band within the
//! tolerance hid the crossings beside it*): the proof against the piece
//! near the middle refused 1 626 stretches of the corpus and the family
//! that lie within the tolerance of their piece, all along a circle whose
//! one edge closes on itself, the feet of their ends on either side of the
//! seam or both on it.
//!
//! The piece: a whole circle of radius 5 (one edge, one vertex); a stretch
//! along it across its seam, starting on it, running the other way, once
//! round; the circle fitted as a spline 1.5 tolerances out (a meeting
//! curve fitted along an exact edge); and what is not along it: a circle
//! three tolerances out, and a stretch along an arc of the circle beyond
//! the piece where the piece is only an arc. At 1e-3, 1 and 1e3, as given
//! and turned.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use super::*;
use craft3d_geom::{Circle, NurbsCurve};
use craft3d_math::{Frame, Transform};
use std::f64::consts::{PI, TAU};

/// A piece of the boundary on `curve` over `range`.
fn piece(curve: &Curve3, range: (f64, f64)) -> Seg {
    Seg {
        curve: curve.clone(),
        range,
        a: curve.eval(range.0),
        b: curve.eval(range.1),
        reversed: false,
    }
}

/// The frame of the circles: the world's, or turned about a skew axis
/// through a point off the origin.
fn frame(k: f64, turned: bool) -> Frame {
    let frame = Frame::WORLD.at(Vec3::new(0.3, -0.2, 0.1) * k).unwrap();
    if !turned {
        return frame;
    }
    let turn =
        Transform::rotation_about(Vec3::new(1.0, -2.0, 0.5) * k, Vec3::new(1.0, 2.0, 3.0), 0.7)
            .unwrap();
    turn.frame(&frame).unwrap()
}

/// The circle of radius `r` in `frame`, its normal reversed when `back`
/// (its parameter running the other way round).
fn circle(frame: &Frame, r: f64, back: bool) -> Curve3 {
    let frame = if back {
        Frame::new(frame.origin(), -frame.z(), frame.x()).unwrap()
    } else {
        *frame
    };
    Curve3::Circle(Circle::new(frame, r).unwrap())
}

/// The circle of radius `r` in `frame` as a rational quadratic spline of
/// four quarters, its parameter from 0 to 1.
fn fitted(frame: &Frame, r: f64) -> Curve3 {
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let at = |x: f64, y: f64| frame.origin() + frame.x() * (x * r) + frame.y() * (y * r);
    let points = vec![
        at(1.0, 0.0),
        at(1.0, 1.0),
        at(0.0, 1.0),
        at(-1.0, 1.0),
        at(-1.0, 0.0),
        at(-1.0, -1.0),
        at(0.0, -1.0),
        at(1.0, -1.0),
        at(1.0, 0.0),
    ];
    let weights = vec![1.0, w, 1.0, w, 1.0, w, 1.0, w, 1.0];
    let knots = vec![
        0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0,
    ];
    Curve3::Nurbs(NurbsCurve::new(2, knots, points, weights).unwrap())
}

/// Whether the stretch `(t0, t1)` of `stretch` is proven along `seg` as
/// `along_boundary` proves it.
fn proven(seg: &Seg, stretch: &Curve3, (t0, t1): (f64, f64), tol: f64) -> bool {
    proven_as(seg, stretch, (t0, t1), tol, true)
}

/// [`proven`], the stretch a part of one (`may_close` false) or not.
fn proven_as(seg: &Seg, stretch: &Curve3, (t0, t1): (f64, f64), tol: f64, may_close: bool) -> bool {
    let reach = Band::of(tol).apart();
    let Some((range, same_way)) = footprint(seg, stretch, (t0, t1), reach, may_close) else {
        return false;
    };
    curves_within(
        &CurveBound::new(&seg.curve),
        range,
        &CurveBound::new(stretch),
        (t0, t1),
        same_way,
        Within {
            target: reach,
            most: ALONG_PIECES,
        },
    )
    .is_ok()
}

#[test]
fn a_stretch_along_a_closed_circle_edge_is_paired_across_its_seam_and_once_round() {
    for k in [1e-3, 1.0, 1e3] {
        for turned in [false, true] {
            let tol = 1e-6 * k;
            let r = 5.0 * k;
            let f = frame(k, turned);
            let own = circle(&f, r, false);
            let whole = piece(&own, (0.0, TAU));
            let case = format!("k={k} turned={turned}");
            // The circle itself: across the seam, from it, to it, once
            // round from it and from elsewhere.
            for range in [
                (5.5, 7.0),
                (0.0, 1.2),
                (4.9, TAU),
                (0.0, TAU),
                (2.0, 2.0 + TAU),
            ] {
                assert!(proven(&whole, &own, range, tol), "{case} {range:?}");
            }
            // The circle running the other way round, across the seam and
            // once round.
            let back = circle(&f, r, true);
            for range in [(-1.0, 0.6), (0.0, TAU), (1.0, 1.0 + TAU)] {
                assert!(proven(&whole, &back, range, tol), "{case} back {range:?}");
            }
            // Fitted 1.5 tolerances out, its parameter not the angle:
            // across the seam (the spline's start is the circle's) and
            // once round.
            let out = fitted(&f, r + 1.5 * tol);
            for range in [(0.0, 1.0), (0.1, 0.9), (0.0, 0.3)] {
                assert!(proven(&whole, &out, range, tol), "{case} fitted {range:?}");
            }
            // Three tolerances out: within neither band, never proven.
            let far = circle(&f, r + 3.0 * tol, false);
            for range in [(5.5, 7.0), (0.0, TAU), (1.0, 2.0)] {
                assert!(!proven(&whole, &far, range, tol), "{case} far {range:?}");
            }
            // The piece only an arc of the circle: a stretch along the
            // rest of the circle, across its seam, is not along it.
            let arc = piece(&own, (1.0, 2.5));
            assert!(proven(&arc, &own, (1.2, 2.3), tol), "{case} arc");
            for range in [(5.5, 7.0), (2.6, 0.9 + TAU), (0.0, TAU)] {
                assert!(
                    !proven(&arc, &own, range, tol),
                    "{case} beyond the arc {range:?}"
                );
            }
            // Half a turn from the seam both ways: the middle's foot decides
            // which half.
            assert!(proven(&whole, &own, (PI, TAU + 0.5), tol), "{case} half");
        }
    }
}

/// A spline rim (a piece whose ends are one vertex, its curve not going
/// on round): a stretch once round it that starts 1.5 tolerances past the
/// vertex, as a hole's wall meets a plate's floor in a curve traced from
/// wherever its trace starts (`boolean_coincide.rs` ›
/// `holes_through_a_plate_under_another_on_one_skin`), is proven in the
/// two parts on either side of where it passes the vertex
/// (`along_pieces`), each foot beside the vertex read at the end of the
/// rim that gives the shortest range through the middle's foot; a stretch
/// three tolerances out never.
#[test]
fn a_stretch_once_round_a_spline_rim_is_proven_in_two_parts_cut_at_its_vertex() {
    for k in [1e-3, 1.0, 1e3] {
        for turned in [false, true] {
            let tol = 1e-6 * k;
            let r = 5.0 * k;
            let f = frame(k, turned);
            let rim = piece(&fitted(&f, r), (0.0, 1.0));
            let case = format!("k={k} turned={turned}");
            assert!(rim.a.distance(rim.b) <= 1e-9 * k, "{case}: the rim closes");
            for (along, out) in [(1.5, 0.0), (-1.5, 0.0), (1.5, 1.0)] {
                let own = circle(&f, r + out * tol, false);
                let from = along * tol / r;
                let to = from + TAU;
                // Where the stretch passes the rim's vertex (angle 0).
                let cut = if from > 0.0 { TAU } else { 0.0 };
                for part in [(from, cut), (cut, to)] {
                    assert!(
                        proven_as(&rim, &own, part, tol, false),
                        "{case} {along} {out} {part:?}"
                    );
                }
            }
            let far = circle(&f, r + 3.0 * tol, false);
            let from = 1.5 * tol / r;
            for part in [(from, TAU), (TAU, from + TAU)] {
                assert!(
                    !proven_as(&rim, &far, part, tol, false),
                    "{case} far {part:?}"
                );
            }
        }
    }
}
