//! Whether two faces lie on one another, asked of a face that lies within
//! a tenth of the tolerance of a plane face over a band and rises far from
//! it beside the band, inside both faces (2026-12-03, docs/design/
//! booleans.md › *A band within the tolerance hid the crossings beside
//! it*): `coincide` passed over every sample further than twice the
//! tolerance from the plane face's box (flat) as not near it, and said the
//! faces lie on one another (opposite), where they part by 0.0125 inside
//! both. The samples so far off are now asked whether they are over the
//! other face (`over_from_afar`): they are, and apart, so *partly*.
//!
//! The face: a ring turned about z from a quadratic spline that lies 1e-7
//! above z = 1 from r ≈ 9.09 to 9.93, with a ridge of 0.0125 and a hump
//! of 0.005 beside the band; the other face: the bottom of the block above
//! z = 1, and, as the control, the bottom of a ring-shaped tool over the
//! band only (radii 9.2 to 9.8), which the face lies on wherever one is
//! over the other. At 1e-3, 1 and 1e3, as given and turned.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use super::*;
use crate::boolean::section::prepare;
use crate::boolean::{Operand, Vertices};
use crate::primitives;
use crate::profile::{Curve2, SketchCurve, Spline2, detect_profiles};
use crate::revolve::revolve;
use craft3d_math::{Frame, Tolerance, Transform};
use craft3d_topo::Body;
use std::f64::consts::TAU;

fn tolerance(k: f64) -> Tolerance {
    Tolerance::new(1e-6 * k, 1e-9).unwrap()
}

fn line(id: u64, start: [f64; 2], end: [f64; 2]) -> SketchCurve {
    SketchCurve {
        id,
        curve: Curve2::Line { start, end },
    }
}

/// The profile `curves` (at scale 1) turned a whole turn about z.
fn turned(curves: &[SketchCurve], k: f64) -> Body {
    let tol = tolerance(k);
    let s = |p: [f64; 2]| [p[0] * k, p[1] * k];
    let curves: Vec<SketchCurve> = curves
        .iter()
        .map(|c| SketchCurve {
            id: c.id,
            curve: match &c.curve {
                &Curve2::Line { start, end } => Curve2::Line {
                    start: s(start),
                    end: s(end),
                },
                Curve2::Spline(sp) => Curve2::Spline(Spline2 {
                    degree: sp.degree,
                    knots: sp.knots.clone(),
                    control: sp.control.iter().map(|&p| s(p)).collect(),
                }),
                other => other.clone(),
            },
        })
        .collect();
    let profiles = detect_profiles(&curves, &tol).unwrap();
    let plane = Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::X).unwrap();
    revolve(&profiles, &plane, [0.0, 0.0], [0.0, 1.0], 0.0, TAU, &tol)
        .unwrap()
        .body
}

/// The ring whose top is the spline.
fn ring(k: f64) -> Body {
    let band = 1e-7;
    let control: Vec<[f64; 2]> = [
        [10.5, -0.01],
        [10.06, -0.01],
        [10.0, 0.01],
        [9.96, band],
        [9.90, band],
        [9.50, band],
        [9.12, band],
        [9.06, band],
        [9.02, 0.02],
        [8.98, -0.02],
        [8.5, -0.01],
    ]
    .iter()
    .map(|&[r, h]| [r, 1.0 + h])
    .collect();
    let n = control.len();
    let mut knots = vec![0.0, 0.0, 0.0];
    knots.extend((1..n - 2).map(|i| i as f64 / (n - 2) as f64));
    knots.extend([1.0, 1.0, 1.0]);
    turned(
        &[
            line(1, [8.5, 0.0], [10.5, 0.0]),
            line(2, [10.5, 0.0], [10.5, 0.99]),
            SketchCurve {
                id: 3,
                curve: Curve2::Spline(Spline2 {
                    degree: 2,
                    knots,
                    control,
                }),
            },
            line(4, [8.5, 0.99], [8.5, 0.0]),
        ],
        k,
    )
}

fn turn(k: f64) -> Transform {
    Transform::rotation_about(Vec3::new(1.0, -2.0, 0.5) * k, Vec3::new(1.0, 2.0, 3.0), 0.7).unwrap()
}

/// `coincide` of every freeform face of `a` with every face of `b` on a
/// plane through the point `on` (turned with the bodies).
fn answers(a: &Body, b: &Body, on: Vec3, tolerance: &Tolerance) -> Vec<Coincidence> {
    let tol = tolerance.linear;
    let (mut va, mut vb) = (
        Vertices::new(0.5 * tol, 2.0 * tol),
        Vertices::new(0.5 * tol, 2.0 * tol),
    );
    let sa = prepare(a, Operand::A, &mut va, tolerance, true).unwrap();
    let sb = prepare(b, Operand::B, &mut vb, tolerance, true).unwrap();
    let mut found = Vec::new();
    for fa in 0..a.faces.len() {
        if !is_freeform(&a.faces[fa].surface) {
            continue;
        }
        for fb in 0..b.faces.len() {
            let Surface::Plane(plane) = &b.faces[fb].surface else {
                continue;
            };
            let n = plane.frame().z();
            if ((on - plane.frame().origin()).dot(n)).abs() > tol {
                continue;
            }
            found.push(coincide(&sa, fa, &sb, fb, tol).unwrap());
        }
    }
    found
}

#[test]
fn a_face_that_rises_far_from_a_plane_face_inside_both_does_not_lie_on_it() {
    for k in [1e-3, 1.0, 1e3] {
        let tol = tolerance(k);
        for turned_ in [false, true] {
            let place = |b: Body| {
                if turned_ {
                    b.transformed(&turn(k)).unwrap()
                } else {
                    b
                }
            };
            let on = Vec3::new(0.0, 0.0, k);
            let on = if turned_ { turn(k).point(on) } else { on };
            let a = place(ring(k));
            let frame = Frame::WORLD.at(Vec3::new(-11.0, -11.0, 1.0) * k).unwrap();
            let over = place(primitives::block(&frame, 22.0 * k, 22.0 * k, k).unwrap());
            let found = answers(&a, &over, on, &tol);
            assert!(
                !found.is_empty() && found.iter().all(|c| *c == Coincidence::Partly),
                "at {k}, turned {turned_}: {found:?}"
            );
            // The control: a ring-shaped tool over the band only.
            let tool = place(turned(
                &[
                    line(1, [9.2, 1.0], [9.8, 1.0]),
                    line(2, [9.8, 1.0], [9.8, 2.0]),
                    line(3, [9.8, 2.0], [9.2, 2.0]),
                    line(4, [9.2, 2.0], [9.2, 1.0]),
                ],
                k,
            ));
            let found = answers(&a, &tool, on, &tol);
            assert!(
                !found.is_empty() && found.iter().all(|c| matches!(c, Coincidence::Faces(_))),
                "the control at {k}, turned {turned_}: {found:?}"
            );
        }
    }
}
