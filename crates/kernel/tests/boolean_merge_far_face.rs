//! A vertex of a face that the other body does not reach, taken out by the
//! merge (random designs 20835318, 20811242, 20846790, 20790545, 20817664
//! and 20845184 of the nightly run 47002440004, refused as *"the result is
//! not the boolean of its operands … no face of the result is where it
//! was"*; docs/design/booleans.md › *A vertex of a face out of the other's
//! reach, taken out by the merge*).
//!
//! A rectangle turned half a turn about its edge on the axis is a half
//! cylinder whose start and end caps lie on one plane, either side of the
//! axis, with an edge between them along the axis that ends at a vertex of
//! each end disc. A block with a face on that plane beside both caps: the
//! union joins both caps and the block's face into one face, the axis
//! edge between the caps goes, and the vertex where it ended on an end disc
//! the block never reaches was left with two edges along one line and
//! taken out. That end disc was then not as it was, and the boolean's own
//! check refused the union. Turned out of the axes the vertex stayed (the
//! boxes of the two bodies overlap there, and nothing is out of reach),
//! and main built the same union. The vertex of a face out of the other's
//! reach is kept now (`merge.rs` › `edges_of_faces_out_of_reach`).
//!
//! The families are the review's (`check/review-boolean-refused-bug`,
//! `merge_coplanar_families`): the half cylinder against eight blocks with
//! a face on its caps' plane, two half cylinders end to end and side by
//! side, an extruded profile whose side is two faces against a block
//! stacked on it and a block holding it, an L and a step; every operation,
//! the union both ways round, at scales 1e-3, 1 and 1e3, as given and
//! turned. Each body built is held to `topo::check`, the boolean's own
//! check in full (volumes and 256 seeded points) and its volume in closed
//! form within four times the tolerance times the operands' area; each
//! union's faces are counted as main counted them where main built it (a
//! regression pin: the oracle is the volume and the check). What a shell
//! open at the joined face and a fillet of an edge of it make of the
//! union is held to its closed form.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod boolean_common;
mod common;

use boolean_common::tolerance;
use common::{polygon, rectangle, scale_curves};
use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::BooleanOp::{self, Intersect, Subtract, Union};
use craft3d_kernel::boolean::{VerifyOptions, boolean, verify};
use craft3d_kernel::extrude::extrude;
use craft3d_kernel::fillet::{FilletEdge, fillet};
use craft3d_kernel::primitives;
use craft3d_kernel::profile::detect_profiles;
use craft3d_kernel::revolve::revolve;
use craft3d_kernel::shell::shell;
use craft3d_math::Portable;
use craft3d_math::{Frame, Tolerance, Transform, Vec3};
use craft3d_topo::{Body, EdgeId, FaceId, check, face_holds, mass_properties};
use std::f64::consts::PI;

const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

/// A block against the half cylinder: its name, its lowest and highest
/// corners before scaling, and the union's faces as main counts them, the
/// half cylinder first and the block first.
type Block = (&'static str, [f64; 3], [f64; 3], [usize; 2]);

/// A pair of bodies: its name, the two bodies, the union's faces both ways
/// round, the closed forms ([`half_and_block`]'s order, the union's
/// first), and what the two differences and the intersection give.
type Pair = (&'static str, Body, Body, [usize; 2], [f64; 4], [Want; 3]);

/// A union and what is made of it: its name, the two bodies, a point on
/// the face the shell opens and one on the edge filleted, and the closed
/// forms of the shell, the fillet and the union.
type Downstream = (&'static str, Body, Body, Vec3, Vec3, f64, f64, f64);

const LENGTH: f64 = 10.0;
const RADIUS: f64 = 7.5;

fn at(k: f64, p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2]) * k
}

/// Out of the axes: a turn of 0.7 about (1, 2, 3) through a point off the
/// origin.
fn turn(k: f64) -> Transform {
    Transform::rotation_about(at(k, [1.0, -2.0, 0.5]), Vec3::new(1.0, 2.0, 3.0), 0.7).unwrap()
}

fn area(body: &Body) -> f64 {
    mass_properties(body).unwrap().area
}

fn boxed(k: f64, lo: [f64; 3], hi: [f64; 3]) -> Body {
    let frame = Frame::WORLD.at(at(k, lo)).unwrap();
    primitives::block(
        &frame,
        (hi[0] - lo[0]) * k,
        (hi[1] - lo[1]) * k,
        (hi[2] - lo[2]) * k,
    )
    .unwrap()
}

/// The rectangle x in [0, LENGTH], y in [0, RADIUS] turned half a turn
/// about the x axis: the half cylinder on z ≥ 0, its two caps on z = 0.
fn half_cylinder(k: f64) -> Body {
    let tol = tolerance(k);
    let curves = rectangle(1, 1, (0.0, LENGTH * k), (0.0, RADIUS * k));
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

fn half_volume() -> f64 {
    0.5 * PI * RADIUS * RADIUS * LENGTH
}

/// ∫ √(R² − y²) dy from y0 to y1, clamped to the half disc.
fn half_disc_between(y0: f64, y1: f64) -> f64 {
    let r = RADIUS;
    let f = |y: f64| {
        let y = y.clamp(-r, r);
        0.5 * (y * (r * r - y * y).max(0.0).sqrt() + r * r * (y / r).pasin())
    };
    (f(y1) - f(y0)).max(0.0)
}

/// The half cylinder and a block from `lo` to `hi` (its bottom on z = 0,
/// its top above the half cylinder): A ∪ B, A − B, B − A, A ∩ B.
fn half_and_block(lo: [f64; 3], hi: [f64; 3]) -> [f64; 4] {
    let vb = (hi[0] - lo[0]) * (hi[1] - lo[1]) * (hi[2] - lo[2]);
    let overlap = (hi[0].min(LENGTH) - lo[0].max(0.0)).max(0.0);
    let common = overlap * half_disc_between(lo[1], hi[1]);
    let va = half_volume();
    [va + vb - common, va - common, vb - common, common]
}

/// A profile with a vertex in the middle of its bottom side, extruded: two
/// side faces on y = 0 with an edge between them at x = 1.
fn split_side(k: f64) -> Body {
    let tol = tolerance(k);
    let curves = scale_curves(
        &polygon(
            1,
            1,
            &[[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [2.0, 1.0], [0.0, 1.0]],
        ),
        k,
    );
    let profiles = detect_profiles(&curves, &tol).unwrap();
    extrude(&profiles, &Frame::WORLD, 0.0, k, &tol)
        .unwrap()
        .body
}

/// What a boolean is held to give.
#[derive(Clone, Copy, Debug)]
enum Want {
    /// Built, with this many faces, and this volume at scale 1.
    Faces(usize, f64),
    /// Built, with this volume at scale 1 (its faces not pinned).
    Volume(f64),
    Empty,
    ZeroThickness,
}

#[track_caller]
fn held(a: &Body, b: &Body, op: BooleanOp, tol: &Tolerance, k: f64, want: Want, what: &str) {
    let got = boolean(a, b, op, tol);
    let (faces, volume) = match (want, &got) {
        (Want::Empty, Err(KernelError::EmptyResult { .. }))
        | (Want::ZeroThickness, Err(KernelError::ZeroThickness { .. })) => return,
        (Want::Faces(faces, volume), Ok(_)) => (Some(faces), volume),
        (Want::Volume(volume), Ok(_)) => (None, volume),
        _ => panic!(
            "{what}, {op:?}: expected {want:?}, got {}",
            match &got {
                Ok(r) => format!("a body of {} faces", r.body.faces.len()),
                Err(e) => e.to_string(),
            }
        ),
    };
    let Ok(result) = got else { return };
    assert_eq!(check(&result.body, tol), [], "{what}, {op:?}");
    let full = VerifyOptions {
        volumes: true,
        points: 256,
    };
    let found = verify(a, b, op, &result.body, tol, &full).unwrap();
    assert!(
        found.violations.is_empty(),
        "{what}, {op:?}: {:?}",
        found.violations
    );
    let band = 4.0 * tol.linear * (area(a) + area(b));
    let exact = volume * k * k * k;
    let v = mass_properties(&result.body).unwrap().volume;
    assert!(
        (v - exact).abs() <= band,
        "{what}, {op:?}: volume {v}, not {exact} within {band}"
    );
    if let Some(faces) = faces {
        assert_eq!(result.body.faces.len(), faces, "{what}, {op:?}: faces");
    }
}

/// The union both ways round, the differences and the intersection.
#[allow(clippy::too_many_arguments)]
fn all_four(
    a: &Body,
    b: &Body,
    k: f64,
    what: &str,
    union: [usize; 2],
    exact: [f64; 4],
    [less, other, both]: [Want; 3],
) {
    let tol = tolerance(k);
    held(a, b, Union, &tol, k, Want::Faces(union[0], exact[0]), what);
    held(b, a, Union, &tol, k, Want::Faces(union[1], exact[0]), what);
    held(a, b, Subtract, &tol, k, less, what);
    held(b, a, Subtract, &tol, k, other, what);
    held(a, b, Intersect, &tol, k, both, what);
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
fn a_half_cylinder_against_blocks_on_its_caps_plane() {
    // The union's faces both ways round, as main counts them where main
    // built the union (as given it refused the first four, the end disc
    // out of the block's reach losing its vertex; main's counts here are
    // its turned ones).
    let blocks: [Block; 8] = [
        ("beside-end", [10.0, -10.0, 0.0], [20.0, 10.0, 10.0], [8, 8]),
        (
            "rod-out-of-plate",
            [5.0, -10.0, 0.0],
            [15.0, 10.0, 10.0],
            [8, 8],
        ),
        (
            "over-far-end",
            [-3.0, -10.0, 0.0],
            [3.0, 10.0, 10.0],
            [8, 8],
        ),
        (
            "straddle-middle",
            [3.0, -10.0, 0.0],
            [7.0, 10.0, 10.0],
            [11, 10],
        ),
        (
            "rod-inside-plate",
            [-2.0, -10.0, 0.0],
            [12.0, 10.0, 10.0],
            [6, 6],
        ),
        (
            "straddle-axis-part",
            [3.0, -3.0, 0.0],
            [7.0, 10.0, 10.0],
            [10, 9],
        ),
        ("one-cap-side", [3.0, 2.0, 0.0], [7.0, 10.0, 10.0], [10, 10]),
        (
            "narrow-in-caps",
            [3.0, -2.0, 0.0],
            [7.0, 2.0, 10.0],
            [10, 9],
        ),
    ];
    for k in SCALES {
        let half = half_cylinder(k);
        for (label, lo, hi, union) in blocks {
            let exact = half_and_block(lo, hi);
            // Where a difference or the intersection has nothing left, the
            // closed form says so.
            let want = |v: f64| {
                if v.abs() < 1e-9 {
                    Want::Empty
                } else {
                    Want::Volume(v)
                }
            };
            let block = boxed(k, lo, hi);
            for (a, b, how) in placed(&half, &block, k) {
                let what = format!("{label} at scale {k}, {how}");
                all_four(
                    &a,
                    &b,
                    k,
                    &what,
                    union,
                    exact,
                    [want(exact[1]), want(exact[2]), want(exact[3])],
                );
            }
        }
    }
}

#[test]
fn half_cylinders_extruded_sides_an_l_and_a_step() {
    for k in SCALES {
        let half = half_cylinder(k);
        let va = half_volume();
        let next = half
            .transformed(&Transform::translation(at(k, [LENGTH, 0.0, 0.0])))
            .unwrap();
        let side = half
            .transformed(&Transform::translation(at(k, [0.0, 2.0 * RADIUS, 0.0])))
            .unwrap();
        let split = split_side(k);
        let cases: [Pair; 5] = [
            (
                "half cylinders end to end",
                half.clone(),
                next,
                [5, 5],
                [2.0 * va, va, va, 0.0],
                [Want::Volume(va), Want::Volume(va), Want::Empty],
            ),
            (
                "an extruded split side under a block",
                split.clone(),
                boxed(k, [0.0, 0.0, 1.0], [2.0, 1.0, 2.0]),
                [6, 6],
                [4.0, 2.0, 2.0, 0.0],
                [Want::Volume(2.0), Want::Volume(2.0), Want::Empty],
            ),
            (
                "an extruded split side in a holder",
                split,
                boxed(k, [-1.0, 0.0, -1.0], [3.0, 2.0, 2.0]),
                [6, 6],
                [24.0, 0.0, 22.0, 2.0],
                [Want::Empty, Want::Volume(22.0), Want::Volume(2.0)],
            ),
            (
                "an L",
                boxed(k, [0.0, 0.0, 0.0], [2.0, 1.0, 1.0]),
                boxed(k, [0.0, 0.0, 0.0], [1.0, 2.0, 1.0]),
                [8, 8],
                [3.0, 1.0, 1.0, 1.0],
                [Want::Volume(1.0), Want::Volume(1.0), Want::Volume(1.0)],
            ),
            (
                "a step",
                boxed(k, [0.0, 0.0, 0.0], [2.0, 2.0, 1.0]),
                boxed(k, [0.0, 0.0, 1.0], [1.0, 2.0, 2.0]),
                [8, 8],
                [6.0, 4.0, 2.0, 0.0],
                [Want::Volume(4.0), Want::Volume(2.0), Want::Empty],
            ),
        ];
        for (label, a, b, union, exact, rest) in cases {
            for (a, b, how) in placed(&a, &b, k) {
                all_four(
                    &a,
                    &b,
                    k,
                    &format!("{label} at scale {k}, {how}"),
                    union,
                    exact,
                    rest,
                );
            }
        }
        // Side by side, the caps' rims touching along a line: the union's
        // parts touch there.
        for (a, b, how) in placed(&half, &side, k) {
            let what = format!("half cylinders side by side at scale {k}, {how}");
            let tol = tolerance(k);
            held(&a, &b, Union, &tol, k, Want::ZeroThickness, &what);
            held(&b, &a, Union, &tol, k, Want::ZeroThickness, &what);
            held(&a, &b, Subtract, &tol, k, Want::Volume(va), &what);
            held(&a, &b, Intersect, &tol, k, Want::Empty, &what);
        }
    }
}

/// The face of `body` holding `p`.
fn face_at(body: &Body, p: Vec3, tol: &Tolerance) -> FaceId {
    for (i, f) in body.faces.iter().enumerate() {
        let Ok((u, v)) = f.surface.project(p) else {
            continue;
        };
        if f.surface.eval(u, v).distance(p) > 10.0 * tol.linear {
            continue;
        }
        if face_holds(body, f, tol, &[p]) == Some(vec![true]) {
            return FaceId(u32::try_from(i).unwrap());
        }
    }
    panic!("no face at {p:?}")
}

/// The edge of `body` through `p`.
fn edge_at(body: &Body, p: Vec3, tol: &Tolerance) -> EdgeId {
    for (i, e) in body.edges.iter().enumerate() {
        let Ok(t) = e.curve.project(p) else { continue };
        if t < e.range.0 - 1e-9 || t > e.range.1 + 1e-9 {
            continue;
        }
        if e.curve.eval(t).distance(p) <= 10.0 * tol.linear {
            return EdgeId(u32::try_from(i).unwrap());
        }
    }
    panic!("no edge at {p:?}")
}

/// What a shell open at the face the union joined, and a fillet of an edge
/// of that face, make of it: each at its closed form, as main made them.
#[test]
fn a_shell_and_a_fillet_of_the_joined_face() {
    for k in SCALES {
        let tol = tolerance(k);
        let cases: [Downstream; 2] = [
            (
                // The half cylinder inside a plate, its caps on the
                // plate's bottom: the union is the plate.
                "rod inside a plate",
                half_cylinder(k),
                boxed(k, [-2.0, -10.0, 0.0], [12.0, 10.0, 10.0]),
                at(k, [11.0, 9.0, 0.0]),
                at(k, [5.0, -10.0, 0.0]),
                // Shell 0.5 open at the bottom: 14 × 20 × 10 less
                // 13 × 19 × 9.5.
                14.0 * 20.0 * 10.0 - 13.0 * 19.0 * 9.5,
                // A fillet of 1 along the bottom's edge of length 14.
                14.0 * 20.0 * 10.0 - (1.0 - 0.25 * PI) * 14.0,
                14.0 * 20.0 * 10.0,
            ),
            (
                "an extruded split side in a holder",
                split_side(k),
                boxed(k, [-1.0, 0.0, -1.0], [3.0, 2.0, 2.0]),
                at(k, [-0.5, 0.0, 1.5]),
                at(k, [1.0, 0.0, 2.0]),
                // Shell 0.5 open at y = 0: 4 × 2 × 3 less 3 × 1.5 × 2.
                24.0 - 3.0 * 1.5 * 2.0,
                // A fillet of 1 along the top edge of y = 0, length 4.
                24.0 - (1.0 - 0.25 * PI) * 4.0,
                24.0,
            ),
        ];
        for (label, a, b, on_face, on_edge, shelled, filleted, united) in cases {
            for (x, y) in [(&a, &b), (&b, &a)] {
                let what = format!("{label} at scale {k}");
                let union = boolean(x, y, Union, &tol).unwrap().body;
                assert_eq!(union.faces.len(), 6, "{what}");
                let volume = |body: &Body| mass_properties(body).unwrap().volume;
                let close = |v: f64, exact: f64, which: &str| {
                    let exact = exact * k * k * k;
                    assert!(
                        (v - exact).abs() <= 1e-9 * exact,
                        "{what}: {which} {v}, not {exact}"
                    );
                };
                close(volume(&union), united, "union");
                let face = face_at(&union, on_face, &tol);
                let shelled_body = shell(&union, 0.5 * k, &[face], &tol).unwrap().body;
                assert_eq!(check(&shelled_body, &tol), [], "{what}");
                close(volume(&shelled_body), shelled, "shell");
                let edge = edge_at(&union, on_edge, &tol);
                let rounded = fillet(&union, &[FilletEdge { edge, radius: k }], &tol)
                    .unwrap()
                    .body;
                assert_eq!(check(&rounded, &tol), [], "{what}");
                close(volume(&rounded), filleted, "fillet");
            }
        }
    }
}
