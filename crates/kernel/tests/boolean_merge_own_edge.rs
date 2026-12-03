//! Two faces of one operand joined through a face of the other (random
//! designs 20835318, 20811242, 20846790, 20790545, 20817664 and 20845184 of
//! the nightly run 47002440004, refused as *"the result is not the boolean
//! of its operands … no face of the result is where it was"*;
//! docs/design/booleans.md › *Two faces of one operand joined through a
//! face of the other*).
//!
//! A rectangle turned half a turn about its edge on the axis is a half
//! cylinder whose start and end caps lie on one plane, either side of the
//! axis: two faces with an edge between them along the axis, ending at the
//! vertex the half cylinder's far end has there. A block flush with both
//! caps (its bottom on their plane, its side over the half cylinder's
//! other end) touches neither the far end nor its edges. The union merged
//! the block's bottom with each cap (faces of A and B on one surface,
//! sharing an edge), so both caps went into one face, the axis edge
//! between them went, and the vertex on the far end, left with two edges
//! along one line, went too: the far end the block never reaches was no
//! longer as it was, and the boolean's own check refused the result. A
//! group of faces now never takes in two faces of one operand that share
//! an edge of it (`merge.rs` › `across_own_edge`): the first cap and the
//! block's bottom are one face, the second cap stays a face of its own.
//!
//! Every body is held to `topo::check`, the boolean's own check in full
//! (volumes and 256 seeded points) and its volume in closed form, at
//! scales 1e-3, 1 and 1e3, as given and turned out of the axes. Refused at
//! every scale as given until 2026-12-03 (probe Check 47175322168, the
//! mend behind a switch); turned, the vertex was not taken out and the
//! union was built with both caps in one face.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod boolean_common;
mod common;

use boolean_common::{assert_empty, solve, tolerance};
use craft3d_kernel::boolean::BooleanOp::{self, Intersect, Subtract, Union};
use craft3d_kernel::boolean::{BooleanResult, Operand, VerifyOptions, verify};
use craft3d_kernel::primitives;
use craft3d_kernel::profile::detect_profiles;
use craft3d_kernel::revolve::revolve;
use craft3d_math::{Frame, Transform, Vec3};
use craft3d_topo::{Body, mass_properties};
use std::f64::consts::PI;

const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

/// The half cylinder's length and radius, at scale 1.
const LENGTH: f64 = 10.0;
const RADIUS: f64 = 7.5;
/// How far the block reaches past the half cylinder's end disc, at scale 1.
const MARGIN: f64 = 2.5;

fn at(k: f64, p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2]) * k
}

/// Out of the axes: a turn of 0.7 about (1, 2, 3) through a point off the
/// origin.
fn turn(k: f64) -> Transform {
    Transform::rotation_about(at(k, [1.0, -2.0, 0.5]), Vec3::new(1.0, 2.0, 3.0), 0.7).unwrap()
}

/// The rectangle x in [0, LENGTH], y in [0, RADIUS] turned half a turn
/// about the x axis: the half cylinder on z ≥ 0, its two caps on z = 0.
fn half_cylinder(k: f64) -> Body {
    let tol = tolerance(k);
    let curves = common::rectangle(1, 1, (0.0, LENGTH * k), (0.0, RADIUS * k));
    let profiles = detect_profiles(&curves, &tol).unwrap();
    revolve(
        &profiles,
        &Frame::WORLD,
        [0.0, 0.0],
        [1.0, 0.0],
        0.0,
        PI,
        &tol,
    )
    .unwrap()
    .body
}

/// The block on the half cylinder's end: its bottom on z = 0, its side
/// x = LENGTH over the end disc, reaching MARGIN past it.
fn block(k: f64) -> Body {
    let reach = RADIUS + MARGIN;
    let frame = Frame::WORLD.at(at(k, [LENGTH, -reach, 0.0])).unwrap();
    primitives::block(&frame, LENGTH * k, 2.0 * reach * k, reach * k).unwrap()
}

fn half_volume() -> f64 {
    0.5 * PI * RADIUS * RADIUS * LENGTH
}

fn block_volume() -> f64 {
    let reach = RADIUS + MARGIN;
    LENGTH * 2.0 * reach * reach
}

/// The boolean built, held to the boolean's check in full and to
/// `expected` (at scale 1) within 1e-12 of it: no face of the operands is
/// moved, so nothing but rounding is between them.
#[track_caller]
fn built(a: &Body, b: &Body, op: BooleanOp, k: f64, expected: f64, what: &str) -> BooleanResult {
    let tol = tolerance(k);
    let result = solve(a, b, op, k);
    let full = VerifyOptions {
        volumes: true,
        points: 256,
    };
    let found = verify(a, b, op, &result.body, &tol, &full).unwrap();
    assert!(
        found.violations.is_empty(),
        "{what}, {op:?} at scale {k}: {:?}",
        found.violations
    );
    let volume = mass_properties(&result.body).unwrap().volume;
    let exact = expected * k * k * k;
    assert!(
        (volume - exact).abs() <= 1e-12 * exact,
        "{what}, {op:?} at scale {k}: volume {volume}, not {exact}"
    );
    assert_eq!(result.body.shells.len(), 1, "{what}, {op:?} at scale {k}");
    result
}

/// No face of the result has pieces of two faces of one operand: each
/// cap is in a face of its own, or with the block's bottom.
#[track_caller]
fn caps_apart(result: &BooleanResult, what: &str) {
    for merged in &result.merged {
        for operand in [Operand::A, Operand::B] {
            let of: Vec<_> = merged.iter().filter(|s| s.operand == operand).collect();
            assert!(of.len() <= 1, "{what}: one face of {of:?}");
        }
    }
}

#[test]
fn a_block_flush_with_both_caps_of_a_half_cylinder() {
    for k in SCALES {
        let t = turn(k);
        let (half, block) = (half_cylinder(k), block(k));
        for (a, b, how) in [
            (half.clone(), block.clone(), "as given"),
            (
                half.transformed(&t).unwrap(),
                block.transformed(&t).unwrap(),
                "turned",
            ),
        ] {
            let both = half_volume() + block_volume();
            for (x, y, order) in [(&a, &b, "half ∪ block"), (&b, &a, "block ∪ half")] {
                let what = format!("{order}, {how}");
                let union = built(x, y, Union, k, both, &what);
                caps_apart(&union, &what);
                // The half cylinder's 5 faces less its end disc, the
                // block's 6 less its bottom (one face with the first cap):
                // 9 faces.
                assert_eq!(union.body.faces.len(), 9, "{what} at scale {k}");
            }
            // The block only touches the half cylinder (over its end disc
            // and along the caps' edge there): each difference is its
            // first body, the intersection empty.
            built(&a, &b, Subtract, k, half_volume(), how);
            built(&b, &a, Subtract, k, block_volume(), how);
            assert_empty(&a, &b, Intersect, k);
        }
    }
}
