//! Two edges of a face that leave a vertex tangent to each other, a vertex
//! on both a little way along (random designs 20798692, 20821972,
//! 20817281, 20795089 and others of the nightly run 47002440004, refused
//! as *"an imprinted face could not be divided into regions"*, the
//! fillets' own booleans most of them; docs/design/booleans.md › *Two
//! edges of a face within the tolerance of each other from a vertex they
//! leave tangent*).
//!
//! Where a face's straight edge and its arc leave a vertex tangent to
//! each other (the cap of a fillet's corner), they are within the
//! tolerance of each other for a while; a vertex in that stretch, on
//! both, makes their pieces between it and the vertex they share one arc
//! (two arcs between the same vertices along the same curve are one),
//! and the face's loop ran along that arc and straight back. Tracing the
//! regions met the arc's one ray twice and refused the face. The loop's
//! spike is taken out now (`classify.rs` › `without_spikes`): the face
//! has no width there.
//!
//! - **A corner on a roll.** A fillet's corner (the square of side 2 less
//!   the disc of radius 2 about its far corner, drawn along y), its cap
//!   on the plane a cylinder of radius 3 is tangent to, along the cap's
//!   straight edge. The arc touches the cylinder where it leaves that
//!   edge, at the fourth order (the arc in the cylinder's tangent plane,
//!   tangent to the line of tangency), and the touch was found where the
//!   arc is within the tolerance of the edge, short of where it leaves
//!   it. The two bodies only touch, along the edge: the union is zero
//!   thickness, the intersection empty, each difference its first body.
//! - **A corner cut across its cusp.** The same corner less a block whose
//!   face x = 2 − d cuts the arc and the straight edge `d` from where they
//!   meet, where they are d² / 4 apart, within the tolerance (d of 2e-4,
//!   5e-4 and 1e-3): the cut's two vertices are one. The corner less the
//!   block is the corner less its tip, `3 (4 − π − tip(d))`; the union
//!   and the block less the corner have parts that touch along the line
//!   where the tip is cut off (zero thickness); the intersection is the
//!   tip, a sliver thinner than the tolerance, as the two faces of the
//!   corner along it, each held to the checks and to its volume within
//!   the band.
//!
//! Every body is held to `topo::check` and the boolean's own check in
//! full (volumes and 256 seeded points), its volume in closed form within
//! twice the tolerance times the operands' area (the band the boolean
//! decides in: the cut's arc is one curve for two faces a fraction of the
//! tolerance apart), at scales 1e-3, 1 and 1e3, as given and turned out of
//! the axes. Every boolean here was refused, at every scale and both ways
//! of placing, until 2026-12-03 (probe Check 47175322168, the mend behind
//! a switch).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod boolean_common;
mod common;

use boolean_common::{assert_empty, solve, tolerance};
use common::{arc, line};
use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::BooleanOp::{self, Intersect, Subtract, Union};
use craft3d_kernel::boolean::{VerifyOptions, boolean, verify};
use craft3d_kernel::extrude::extrude;
use craft3d_kernel::primitives;
use craft3d_kernel::profile::detect_profiles;
use craft3d_math::Portable;
use craft3d_math::{Frame, Transform, Vec3};
use craft3d_topo::{Body, mass_properties};
use std::f64::consts::PI;

const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

/// The corner's radius and length, the roll's radius, at scale 1.
const ROUND: f64 = 2.0;
const LONG: f64 = 3.0;
const ROLL: f64 = 3.0;

fn at(k: f64, p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2]) * k
}

/// Out of the axes: a turn of 0.7 about (1, 2, 3) through a point off the
/// origin.
fn turn(k: f64) -> Transform {
    Transform::rotation_about(at(k, [1.0, -2.0, 0.5]), Vec3::new(1.0, 2.0, 3.0), 0.7).unwrap()
}

/// The corner a fillet of radius ROUND takes off an edge along y: in x
/// and z the square [0, ROUND]² less the disc of radius ROUND about
/// (ROUND, ROUND), from y = 0 to y = LONG. Its cap on y = 0 has the
/// straight edge z = 0 and the arc, which leaves it at (ROUND, 0, 0)
/// tangent to it.
fn corner(k: f64) -> Body {
    let tol = tolerance(k);
    let r = ROUND * k;
    let curves = vec![
        line(1, [0.0, 0.0], [r, 0.0]),
        arc(2, [r, r], [0.0, r], [r, 0.0]),
        line(3, [0.0, r], [0.0, 0.0]),
    ];
    let profiles = detect_profiles(&curves, &tol).unwrap();
    // Sketch x is world x, sketch y world z: the plane's normal is -y.
    let plane = Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::X).unwrap();
    extrude(&profiles, &plane, -LONG * k, 0.0, &tol)
        .unwrap()
        .body
}

fn corner_volume() -> f64 {
    (ROUND * ROUND - 0.25 * PI * ROUND * ROUND) * LONG
}

/// A cylinder of radius ROLL along x, from x = -1 to 3, tangent to the
/// plane y = 0 along the line y = z = 0, on the side y < 0.
fn roll(k: f64) -> Body {
    let frame = Frame::new(at(k, [-1.0, -ROLL, 0.0]), Vec3::X, Vec3::Y).unwrap();
    primitives::cylinder(&frame, ROLL * k, 4.0 * k).unwrap()
}

fn roll_volume() -> f64 {
    PI * ROLL * ROLL * 4.0
}

/// The block from x = ROUND − d on, over the corner's tip.
fn cut(k: f64, d: f64) -> Body {
    let frame = Frame::WORLD.at(at(k, [ROUND - d, -1.0, -1.0])).unwrap();
    primitives::block(&frame, (1.0 + d) * k, (LONG + 2.0) * k, (ROUND + 2.0) * k).unwrap()
}

/// The area of the corner's section beyond x = ROUND − d: under the arc,
/// `∫ (ROUND − √(ROUND² − u²)) du` over u in [0, d].
fn tip(d: f64) -> f64 {
    let r = ROUND;
    r * d - 0.5 * d * (r * r - d * d).sqrt() - 0.5 * r * r * (d / r).pasin()
}

fn area(body: &Body) -> f64 {
    mass_properties(body).unwrap().area
}

/// The boolean built, held to the boolean's check in full and to
/// `expected` (at scale 1) within twice the tolerance times the operands'
/// area.
#[track_caller]
fn built(a: &Body, b: &Body, op: BooleanOp, k: f64, expected: f64, what: &str) -> Body {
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
    let band = 2.0 * tol.linear * (area(a) + area(b));
    let exact = expected * k * k * k;
    assert!(
        (volume - exact).abs() <= band,
        "{what}, {op:?} at scale {k}: volume {volume}, not {exact} within {band}"
    );
    result.body
}

#[track_caller]
fn zero_thickness(a: &Body, b: &Body, op: BooleanOp, k: f64, what: &str) {
    match boolean(a, b, op, &tolerance(k)) {
        Err(KernelError::ZeroThickness { .. }) => {}
        other => panic!(
            "{what}, {op:?} at scale {k}: expected zero thickness, got {}",
            match other {
                Ok(_) => "a body".to_string(),
                Err(e) => e.to_string(),
            }
        ),
    }
}

/// The two operands as given, and both turned out of the axes.
fn placed(a: &Body, b: &Body, k: f64) -> [(Body, Body, &'static str); 2] {
    let t = turn(k);
    [
        (a.clone(), b.clone(), "as given"),
        (
            a.transformed(&t).unwrap(),
            b.transformed(&t).unwrap(),
            "turned",
        ),
    ]
}

#[test]
fn a_fillets_corner_whose_cap_lies_on_a_cylinders_tangent_plane() {
    for k in SCALES {
        for (corner, roll, how) in placed(&corner(k), &roll(k), k) {
            zero_thickness(&corner, &roll, Union, k, how);
            zero_thickness(&roll, &corner, Union, k, how);
            assert_empty(&corner, &roll, Intersect, k);
            assert_empty(&roll, &corner, Intersect, k);
            built(&corner, &roll, Subtract, k, corner_volume(), how);
            built(&roll, &corner, Subtract, k, roll_volume(), how);
        }
    }
}

#[test]
fn a_fillets_corner_cut_across_its_cusp_within_the_tolerance() {
    for k in SCALES {
        for d in [2e-4, 5e-4, 1e-3] {
            let what = |how: &str| format!("cut {d} from the cusp, {how}");
            for (corner, cut, how) in placed(&corner(k), &cut(k, d), k) {
                let less = built(
                    &corner,
                    &cut,
                    Subtract,
                    k,
                    corner_volume() - tip(d) * LONG,
                    &what(how),
                );
                // The corner's faces less the tip: the two caps, the two
                // flat sides and the round one.
                assert_eq!(less.faces.len(), 5, "{} at scale {k}", what(how));
                let sliver = built(&corner, &cut, Intersect, k, tip(d) * LONG, &what(how));
                // The tip as the corner's flat side and round side along
                // it, its caps thinner than the tolerance.
                assert_eq!(sliver.faces.len(), 2, "{} at scale {k}", what(how));
                zero_thickness(&corner, &cut, Union, k, &what(how));
                zero_thickness(&cut, &corner, Subtract, k, &what(how));
            }
        }
    }
}
