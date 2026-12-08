//! Two faces that each pinch to a point, met under a bound of their own
//! (2026-12-08): copies of a horn sector (a circle that touches the axis,
//! turned half a turn) turned about another axis, as random design
//! 20809961 patterns them. Joined two and two they are built, as before;
//! the two joined pairs joined marched one pair of their curved faces for
//! 43 s (437 million units of work) and then refused it as touching along
//! a curve. The pair is held to `POLE_PAIR_WORK` now and refused in its own
//! words when it reaches it (`docs/design/booleans.md` › *Two faces that
//! both have a pole*).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::{BooleanOp, boolean};
use craft3d_kernel::profile::{Curve2, SketchCurve, detect_profiles};
use craft3d_kernel::revolve::revolve;
use craft3d_math::{Frame, Tolerance, Transform, Vec3};
use craft3d_topo::{Body, check};
use std::f64::consts::PI;
use std::time::Instant;

fn tolerance(k: f64) -> Tolerance {
    Tolerance::new(1e-6 * k, 1e-9).unwrap()
}

/// The design's sector: in the plane of world y and z (the sketch's x and
/// y), the circle about (y, z) = (5k, 5k) of radius 5k, which touches the
/// sketch's y axis (world z), turned half a turn about it.
fn horn(k: f64) -> Body {
    let plane = Frame::new(
        Vec3::ZERO,
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
    )
    .unwrap();
    let curves = [SketchCurve {
        id: 2,
        curve: Curve2::Circle {
            center: [5.0 * k, 5.0 * k],
            radius: 5.0 * k,
        },
    }];
    let tol = tolerance(k);
    let profiles = detect_profiles(&curves, &tol).unwrap();
    revolve(&profiles, &plane, [0.0, 0.0], [0.0, 1.0], 0.0, PI, &tol)
        .unwrap()
        .body
}

/// Instance `i` of the design's pattern: turned a sixth of a turn `i`
/// times about the line along z through (-5k, 0, 5k), parallel to the
/// sector's own axis and 5k from it.
fn instance(body: &Body, i: u32, k: f64) -> Body {
    let turn = Transform::rotation_about(
        Vec3::new(-5.0 * k, 0.0, 5.0 * k),
        Vec3::new(0.0, 0.0, 1.0),
        f64::from(i) * PI / 3.0,
    )
    .unwrap();
    body.transformed(&turn).unwrap()
}

#[test]
fn copies_of_a_horn_turned_about_another_axis_are_joined_or_refused_at_their_bound() {
    for k in [1.0, 1e3] {
        let tol = tolerance(k);
        let sector = horn(k);
        let copies: Vec<Body> = (0..4).map(|i| instance(&sector, i, k)).collect();
        // Two and two: built, as before.
        let mut joined = Vec::new();
        for pair in [(0, 1), (2, 3)] {
            let started = Instant::now();
            let made = boolean(&copies[pair.0], &copies[pair.1], BooleanOp::Union, &tol)
                .unwrap_or_else(|e| panic!("scale {k}, {pair:?}: {e}"));
            println!(
                "scale {k}, instances {pair:?} joined in {:.3} s",
                started.elapsed().as_secs_f64()
            );
            assert_eq!(check(&made.body, &tol), vec![], "scale {k}, {pair:?}");
            joined.push(made.body);
        }
        // The two joined: refused at the bound of a pair of faces with a
        // pole, in its words, naming the pair.
        let started = Instant::now();
        let refused = boolean(&joined[0], &joined[1], BooleanOp::Union, &tol);
        let seconds = started.elapsed().as_secs_f64();
        println!(
            "scale {k}, (0, 1) and (2, 3) joined: {seconds:.3} s, {:?}",
            refused.as_ref().err()
        );
        match &refused {
            Err(KernelError::Unsupported { reason, faces, .. }) => {
                assert!(
                    reason.contains("each pinch to a point")
                        && reason.contains("are not known to lie on one surface"),
                    "scale {k}: {reason}"
                );
                assert_eq!(faces.len(), 2, "scale {k}");
            }
            Err(other) => panic!("scale {k}: not refused at the pole pair's bound: {other}"),
            Ok(_) => panic!("scale {k}: built"),
        }
    }
}
