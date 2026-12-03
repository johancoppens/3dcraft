//! Blends in place whose first section does not settle from the flat
//! estimate, grown from the edge instead (`blend::rolling::grow`,
//! 2026-12-03: the random designs refused *"the rolling ball along this
//! edge could not be followed"*, 642 a night, most of them a fillet or a
//! chamfer whose size has no section at all in the plane across the edge
//! halfway along it).
//!
//! The rim of a ball cut by a plane (a circular edge between a sphere and
//! a plane, built in place): in the rim's meridian plane the fillet's ball
//! lies `r` below the plane and `R − r` from the sphere's centre, which
//! holds while the ball fits in the cap, up to half the cap's height; a
//! larger radius has no ball there at all, and is too large, with that
//! size (`Shown::Across`). A fillet that fits is built and takes away what
//! Pappus gives for the region between the rim, the two feet and the
//! ball's arc. Three scales, unturned and turned.

// Test code: a failure in a helper is a failed test.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod boolean_common;

use boolean_common::mass;
use craft3d_kernel::boolean::{BooleanOp, boolean};
use craft3d_kernel::chamfer::{ChamferEdge, ChamferSize, chamfer};
use craft3d_kernel::fillet::{FilletEdge, fillet};
use craft3d_kernel::{KernelError, Shown, primitives};
use craft3d_math::{Frame, Portable, Tolerance, Transform, Vec3};
use craft3d_topo::{Body, EdgeId, FaceId, check};
use std::f64::consts::PI;

const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

fn tolerance(k: f64) -> Tolerance {
    Tolerance::new(1e-6 * k, 1e-9).unwrap()
}

/// Unturned, and turned by 37° about (1, 2, 3).
fn turns() -> [Transform; 2] {
    [
        Transform::rotation(Vec3::Z, 0.0).unwrap(),
        Transform::rotation(Vec3::new(1.0, 2.0, 3.0), 37.0 * PI / 180.0).unwrap(),
    ]
}

/// The frame of `turn` at `origin` (in the unturned coordinates).
fn frame(turn: &Transform, origin: Vec3) -> Frame {
    Frame::new(
        turn.point(origin),
        turn.vector(Vec3::Z),
        turn.vector(Vec3::X),
    )
    .unwrap()
}

fn edge_near(body: &Body, p: Vec3) -> EdgeId {
    let (i, _) = body
        .edges
        .iter()
        .enumerate()
        .map(|(i, e)| {
            let d = (0..=64)
                .map(|j| {
                    let t = e.range.0 + (e.range.1 - e.range.0) * f64::from(j) / 64.0;
                    e.curve.eval(t).distance(p)
                })
                .fold(f64::INFINITY, f64::min);
            (i, d)
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap();
    EdgeId(i as u32)
}

fn faces_of(body: &Body, edge: EdgeId) -> Vec<FaceId> {
    (0..body.faces.len())
        .filter(|i| {
            body.faces[*i]
                .loops
                .iter()
                .flat_map(|l| &body.loop_(*l).unwrap().coedges)
                .any(|c| c.edge == edge)
        })
        .map(|i| FaceId(i as u32))
        .collect()
}

/// A ball of radius `big` about the origin less what lies above the plane
/// `z = height`, times `k`, carried by `turn`: the body and its rim.
fn cap(big: f64, height: f64, k: f64, turn: &Transform, tol: &Tolerance) -> (Body, EdgeId) {
    let ball = primitives::sphere(&frame(turn, Vec3::ZERO), big * k).unwrap();
    let below = primitives::block(
        &frame(turn, Vec3::new(-2.0 * big, -2.0 * big, -2.0 * big) * k),
        4.0 * big * k,
        4.0 * big * k,
        (2.0 * big + height) * k,
    )
    .unwrap();
    let cap = boolean(&ball, &below, BooleanOp::Intersect, tol)
        .unwrap()
        .body;
    let rim = (big * big - height * height).sqrt();
    let edge = edge_near(&cap, turn.point(Vec3::new(rim, 0.0, height) * k));
    (cap, edge)
}

/// The volume a convex fillet of radius `r` takes from the rim of the cap
/// of a ball of radius `big` below the plane `z = height` (all unscaled):
/// Pappus, `2π ∫ x dA` over the region in the meridian half-plane between
/// the rim `E`, the plane's foot `F1`, the ball's arc and the sphere's
/// foot `F2`, by Green's theorem (`∮ x²/2 dz` round it: nothing along the
/// plane, the ball's arc from `F1` down to `F2`, the sphere's back up to
/// `E`).
fn taken(big: f64, height: f64, r: f64) -> f64 {
    let rim = (big * big - height * height).sqrt();
    let (cx, cz) = (
        ((big - r).ppowi(2) - (height - r).ppowi(2)).sqrt(),
        height - r,
    );
    // The direction from the sphere's centre through the ball's: its foot.
    let down = cz.patan2(cx);
    let ball = |t: f64| {
        0.5 * r
            * (cx * cx * t.psin()
                + cx * r * (t + t.psin() * t.pcos())
                + r * r * (t.psin() - t.psin().ppowi(3) / 3.0))
    };
    let sphere = |s: f64| 0.5 * big.ppowi(3) * (s.psin() - s.psin().ppowi(3) / 3.0);
    let moment = (ball(down) - ball(0.5 * PI)) + (sphere(height.patan2(rim)) - sphere(down));
    2.0 * PI * moment
}

/// What a ball of radius `big` keeps below the plane `z = height`.
fn kept(big: f64, height: f64) -> f64 {
    let h = big + height;
    PI * h * h * (3.0 * big - h) / 3.0
}

/// The rim of a ball of radius 10 cut 4 below its centre: a cap 6 high.
/// Radii up to 3, half its height, have a ball in the rim's meridian
/// plane and are built, taking away what Pappus gives; from 3 on there is
/// none: too large, the largest below 3, said from the faces in a plane
/// across the edge (and the words say so). Before 2026-12-03 every radius
/// past 3 was refused as a ball that "could not be followed".
#[test]
fn a_fillet_in_a_cap_fits_up_to_half_its_height() {
    let (big, height) = (10.0, -4.0);
    let most = 0.5 * (big + height);
    for k in SCALES {
        let tol = tolerance(k);
        for turn in &turns() {
            let (body, edge) = cap(big, height, k, turn, &tol);
            let before = mass(&body).volume;
            assert!(
                (before - kept(big, height) * k.ppowi(3)).abs() <= 1e-6 * before,
                "{before} at {k}"
            );
            for r in [1.0, 2.0, 2.5] {
                let made = fillet(
                    &body,
                    &[FilletEdge {
                        edge,
                        radius: r * k,
                    }],
                    &tol,
                )
                .unwrap_or_else(|e| panic!("{r} at {k}: {e}"));
                assert_eq!(check(&made.body, &tol), [], "{r} at {k}");
                let after = mass(&made.body).volume;
                let expected = before - taken(big, height, r) * k.ppowi(3);
                // The face within a quarter of the tolerance of the true
                // one: its area times the tolerance, and the rest of the
                // measure's own error.
                let area = 2.0 * PI * (big * k) * (PI * r * k);
                let bound = area * tol.linear + 1e-9 * before;
                assert!(
                    (after - expected).abs() <= bound,
                    "{r} at {k}: {after} against {expected}, off by {:e}, allowed {bound:e}",
                    after - expected
                );
            }
            for r in [3.2, 4.0, 5.0] {
                match fillet(
                    &body,
                    &[FilletEdge {
                        edge,
                        radius: r * k,
                    }],
                    &tol,
                ) {
                    Err(KernelError::FilletTooLarge {
                        edge: e,
                        radius,
                        largest,
                        shown: Shown::Across,
                        ..
                    }) => {
                        assert_eq!(e, edge, "{r} at {k}");
                        assert!((radius - r * k).abs() <= 1e-12 * k, "{r} at {k}");
                        assert!(
                            (largest - most * k).abs() <= 1e-7 * most * k,
                            "{r} at {k}: largest {largest}"
                        );
                        let text = KernelError::FilletTooLarge {
                            edge: e,
                            face: FaceId(0),
                            radius,
                            largest,
                            shown: Shown::Across,
                        }
                        .to_string();
                        assert!(text.contains("in a plane across the edge"), "{text}");
                    }
                    other => panic!("{r} at {k}: expected too large, got {other:?}"),
                }
            }
        }
    }
}

/// A chamfer of the rim of a ball of radius 10 cut 4 above its centre (the
/// part below kept), 25 along the sphere and 1 along the cut: in the rim's
/// meridian plane the sphere's trace is a circle of radius 10 through the
/// rim's point, which comes no farther from it than the diameter, 20, at
/// the point opposite, 4 below the centre and so on the face; no cut line
/// 25 from the edge lies on the sphere there: too large, the largest below
/// 20, said from the faces (shown in a plane across the edge). (On the cap
/// of the fillet's test, cut 4 below the centre, the point opposite lies
/// above the cut, off the face: the face's own trace ends at the rim's far
/// side first, and the surface past it shows nothing.)
#[test]
fn a_chamfer_on_a_ball_reaches_no_farther_than_its_diameter() {
    let (big, height) = (10.0, 4.0);
    for k in SCALES {
        let tol = tolerance(k);
        for turn in &turns() {
            let (body, edge) = cap(big, height, k, turn, &tol);
            let sphere = *faces_of(&body, edge)
                .iter()
                .find(|f| body.face(**f).unwrap().surface.kind() == "sphere")
                .unwrap();
            let asked = ChamferEdge {
                edge,
                first: sphere,
                size: ChamferSize::Distances {
                    first: 25.0 * k,
                    second: 1.0 * k,
                },
            };
            match chamfer(&body, &[asked], &tol) {
                Err(KernelError::ChamferTooLarge {
                    edge: e,
                    face,
                    largest,
                    shown: Shown::Across,
                    ..
                }) => {
                    assert_eq!(e, edge, "at {k}");
                    assert_eq!(face, sphere, "at {k}");
                    assert!(
                        (largest - 2.0 * big * k).abs() <= 1e-7 * big * k,
                        "at {k}: largest {largest}"
                    );
                }
                other => panic!("at {k}: expected too large, got {other:?}"),
            }
        }
    }
}
