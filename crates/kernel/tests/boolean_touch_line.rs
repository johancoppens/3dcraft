//! A body that touches the other along a line, and a cut through the line
//! where a body touches itself (the fuzz's refusals *"a piece of a face
//! lies within tolerance of a face it is not coincident with"* and
//! *"imprint lost: a curve in which two faces cross does not divide
//! them"*, run 46334163526; docs/design/booleans.md › *A touch along a
//! line through the points a region is told by, and a curve two walls of
//! one body cross along*).
//!
//! Two causes, each refused at every scale until 2026-12-02 (Check
//! 46788259745, the repairs behind a switch, each boolean both ways in one
//! process):
//!
//! - **A region told by points on the line of touch.** Where a region is
//!   with respect to the other body is told by a point of it, stepped in
//!   from the middle of a piece of its boundary; a point within twice the
//!   tolerance of a face of the other body says nothing, and the next is
//!   asked, four in all. A round wall has two rims, and the first four
//!   points are two from the middle of each: where the other body touches
//!   the wall along the line through those middles (a cylinder lying on a
//!   flat face, the line under it; two cylinders of a design in round
//!   numbers), all four are on the line. More points, from other places
//!   along each piece, are off it ([`a_log`], and seed 20792368's ring
//!   and rod).
//! - **A curve two walls of one body cross along.** A hole whose wall
//!   touches a side of its body along a line leaves a wall that thins to
//!   nothing there (accepted since 2026-10-18). A plane through that line
//!   crosses the side and the hole's wall along it, from outside the body
//!   into the hole: the line divides nothing of the plane, and was held
//!   to divide it, as a curve along which one face of the other body
//!   passes through must ([`holed`], and seed 20826710's [`tube`]).
//!
//! Every body is held to `topo::check`, its number of shells and its
//! volume written without the kernel, to 1e-9 of it; where the result is
//! a boolean's, to the boolean's check in full (volumes and 256 seeded
//! points). Where two bodies only touch, the union is refused as zero
//! thickness (the developer's rule of 2026-10-15), the intersection is
//! empty and each difference is its first body. At scales 1e-3 to 1e6,
//! and turned out of the axes.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod boolean_common;

use boolean_common::{assert_close, assert_empty, boxed, solve, tolerance};
use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::BooleanOp::{self, Intersect, Subtract, Union};
use craft3d_kernel::boolean::{BooleanOptions, VerifyOptions, boolean, verify};
use craft3d_kernel::halfspace::{Kept, keep_below};
use craft3d_kernel::primitives;
use craft3d_math::Portable;
use craft3d_math::{Frame, Transform, Vec3};
use craft3d_topo::{Body, check, mass_properties};
use std::f64::consts::PI;

/// The scales the cases are built at; the tolerance is a millionth of
/// the scale.
const SCALES: [f64; 4] = [1e-3, 1.0, 1e3, 1e6];

fn at(k: f64, p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2]) * k
}

fn volume(body: &Body) -> f64 {
    mass_properties(body).unwrap().volume
}

/// A cylinder of `radius` and `length` from `base` along `axis`, its
/// angle 0 towards `hint`, times `k`.
fn along(k: f64, base: [f64; 3], axis: Vec3, hint: Vec3, radius: f64, length: f64) -> Body {
    let frame = Frame::new(at(k, base), axis, hint).unwrap();
    primitives::cylinder(&frame, radius * k, length * k).unwrap()
}

/// Out of the axes: a turn of 0.7 about (1, 2, 3) through a point off the
/// origin, so that no face is level and no number round.
fn turn(k: f64) -> Transform {
    Transform::rotation_about(at(k, [1.0, -2.0, 0.5]), Vec3::new(1.0, 2.0, 3.0), 0.7).unwrap()
}

/// The two operands as given, and both turned out of the axes.
fn placements(a: &Body, b: &Body, k: f64) -> [(Body, Body, &'static str); 2] {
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

/// The boolean, which must be built: held to the check, the boolean's
/// check in full, `shells` shells and `expected` (the volume at scale 1).
#[track_caller]
fn held(a: &Body, b: &Body, op: BooleanOp, k: f64, expected: f64, shells: usize, what: &str) {
    let tol = tolerance(k);
    let result = solve(a, b, op, k);
    let full = VerifyOptions {
        volumes: true,
        points: 256,
    };
    let found = verify(a, b, op, &result.body, &tol, &full).unwrap();
    assert!(
        found.violations.is_empty(),
        "{what}, {op:?} at scale {k}: {}",
        found
            .violations
            .iter()
            .map(ToString::to_string)
            .collect::<Vec<_>>()
            .join("; ")
    );
    assert_eq!(
        result.body.shells.len(),
        shells,
        "{what}, {op:?} at scale {k}: shells"
    );
    assert_close(
        volume(&result.body),
        expected * k * k * k,
        &format!("{what}, {op:?} at scale {k}: volume"),
    );
}

/// The union of two bodies that only touch is refused as zero thickness.
#[track_caller]
fn touching(a: &Body, b: &Body, k: f64, what: &str) {
    match boolean(a, b, Union, &tolerance(k)) {
        Err(KernelError::ZeroThickness { .. }) => {}
        other => panic!(
            "{what}, the union at scale {k}: expected zero thickness, got {}",
            match other {
                Ok(_) => "a body".to_string(),
                Err(e) => e.to_string(),
            }
        ),
    }
}

/// Two bodies that only touch, `a` of volume `va` and `b` of `vb` at
/// scale 1: every operation, both ways round, as given and turned.
#[track_caller]
fn only_touching(a: &Body, b: &Body, k: f64, (va, vb): (f64, f64), what: &str) {
    for (a, b, how) in placements(a, b, k) {
        let what = format!("{what}, {how}");
        touching(&a, &b, k, &what);
        touching(&b, &a, k, &what);
        assert_empty(&a, &b, Intersect, k);
        assert_empty(&b, &a, Intersect, k);
        held(&a, &b, Subtract, k, va, 1, &what);
        held(&b, &a, Subtract, k, vb, 1, &what);
    }
}

/// What a plane through `through` with normal `normal` (at scale 1) leaves
/// of `body`, as given and turned: one shell, valid, of volume `expected`
/// at scale 1.
#[track_caller]
fn cut(body: &Body, k: f64, through: [f64; 3], normal: Vec3, expected: f64, what: &str) {
    let tol = tolerance(k);
    let plane = Frame::from_z(at(k, through), normal).unwrap();
    let t = turn(k);
    let turned = (body.transformed(&t).unwrap(), t.frame(&plane).unwrap());
    for (how, (body, plane)) in [("as given", (body.clone(), plane)), ("turned", turned)] {
        let what = format!("{what}, {how}, at scale {k}");
        let kept = match keep_below(&body, &plane, &tol, &BooleanOptions::default()) {
            Ok(Kept::Cut(result)) => result.body,
            Ok(Kept::Whole) => panic!("{what}: the plane cut nothing"),
            Err(e) => panic!("{what}: {e}"),
        };
        assert_eq!(check(&kept, &tol), [], "{what}");
        assert_eq!(kept.shells.len(), 1, "{what}: shells");
        assert_close(volume(&kept), expected * k * k * k, &what);
    }
}

/// The part of a disc of radius `r` on the negative side of a line whose
/// signed distance from the disc's centre is `s` (negative: the centre is
/// on the negative side).
fn disc_below(r: f64, s: f64) -> f64 {
    r * r * (s / r).pacos() - s * (r * r - s * s).sqrt()
}

/// A log of radius 2 along x from x = −1 to 11, about y = 5, z = 7: it
/// lies on the top z = 5 of the block (0..10, 0..10, 0..5) along the line
/// y = 5, and its angle 0 points up, so that the middle of each of its
/// rims is on that line.
fn a_log(k: f64) -> Body {
    along(k, [-1.0, 5.0, 7.0], Vec3::X, Vec3::Z, 2.0, 12.0)
}

/// The block (0..10, 0..10, 0..5) with a hole of radius 1 through it
/// along y, its axis at x = 5, z = 4: the hole's wall touches the top
/// z = 5 along the line x = 5. Its volume is 500 − 10π.
fn holed(k: f64) -> Body {
    let blank = boxed(k, [0.0, 0.0, 0.0], [10.0, 10.0, 5.0]);
    let drill = along(k, [5.0, -1.0, 4.0], Vec3::Y, Vec3::Z, 1.0, 12.0);
    boolean(&blank, &drill, Subtract, &tolerance(k))
        .unwrap()
        .body
}

/// Seed 20826710's rod of radius 5 along x about y = 7.5, z = 5 (x from
/// −5 to 5) with a hole of radius 2.5 about y = 5, z = 5 through it: the
/// hole's wall touches the rod's from inside along the line y = 2.5,
/// z = 5. Its volume is 187.5π.
fn tube(k: f64) -> Body {
    let blank = along(k, [-5.0, 7.5, 5.0], Vec3::X, Vec3::Y, 5.0, 10.0);
    let drill = along(k, [-6.0, 5.0, 5.0], Vec3::X, Vec3::Y, 2.5, 12.0);
    boolean(&blank, &drill, Subtract, &tolerance(k))
        .unwrap()
        .body
}

#[test]
fn the_operands_are_what_their_numbers_say() {
    for k in SCALES {
        let cube = k * k * k;
        assert_close(volume(&a_log(k)), 48.0 * PI * cube, "the log");
        assert_close(volume(&holed(k)), (500.0 - 10.0 * PI) * cube, "holed");
        assert_close(volume(&tube(k)), 187.5 * PI * cube, "the tube");
    }
}

/// A log lying across a block touches it along a line and has nothing in
/// common with it. The four points its wall was first told by are on the
/// line.
#[test]
fn a_log_that_lies_on_a_block_only_touches_it() {
    for k in SCALES {
        let block = boxed(k, [0.0, 0.0, 0.0], [10.0, 10.0, 5.0]);
        only_touching(&block, &a_log(k), k, (500.0, 48.0 * PI), "block and log");
    }
}

/// Seed 20792368's rod of radius 2.5 along z (from z = −17.457370879546925,
/// 34.95737087954693 long) about x = −2.5, y = −5, against the flat
/// x = −5 of a ring about the line y = −7.5, z = 0 along x (radii 7.5 to
/// 17.5, from x = −7.5 to −5): the rod lies on the flat along the line
/// x = −5, y = −5, where that line is on the ring, and has nothing in
/// common with it.
#[test]
fn seed_20792368_a_rod_on_the_flat_of_a_ring_only_touches_it() {
    let length = 34.957_370_879_546_93;
    for k in SCALES {
        let rod = along(
            k,
            [-2.5, -5.0, -17.457_370_879_546_925],
            Vec3::Z,
            Vec3::X,
            2.5,
            length,
        );
        let disc = along(k, [-7.5, -7.5, 0.0], Vec3::X, Vec3::Y, 17.5, 2.5);
        let bore = along(k, [-8.5, -7.5, 0.0], Vec3::X, Vec3::Y, 7.5, 4.5);
        let ring = boolean(&disc, &bore, Subtract, &tolerance(k)).unwrap().body;
        let ring_volume = PI * (17.5 * 17.5 - 7.5 * 7.5) * 2.5;
        assert_close(volume(&ring), ring_volume * k * k * k, "the ring");
        only_touching(
            &rod,
            &ring,
            k,
            (6.25 * PI * length, ring_volume),
            "seed 20792368's rod and ring",
        );
    }
}

/// A plane through the line where the hole's wall touches the top: the
/// plane through the hole's axis, four that lean, and the first from the
/// other side. What it leaves is the block's part below it less the
/// hole's: the plane makes the angle `phi` with the upright through the
/// line, and the hole's centre is `sin phi` below it.
#[test]
fn a_plane_through_the_line_where_a_hole_touches_the_top() {
    for k in SCALES {
        let block = holed(k);
        for phi in [0.0_f64, 0.3, -0.3, 0.6, -0.6] {
            let (s, c) = (phi.psin(), phi.pcos());
            let expected = 10.0 * (25.0 + 12.5 * s / c - disc_below(1.0, -s));
            let what = format!("the holed block, a plane leaning {phi}");
            cut(
                &block,
                k,
                [5.0, 5.0, 5.0],
                Vec3::new(c, 0.0, s),
                expected,
                &what,
            );
        }
        cut(
            &block,
            k,
            [5.0, 5.0, 5.0],
            -Vec3::X,
            10.0 * (25.0 - PI / 2.0),
            "the holed block, from the other side",
        );
    }
}

/// Seed 20826710: a plane through the line where the hole's wall touches
/// the rod's from inside (the seed's is the first, through both axes).
/// Both discs have their centres `r sin phi` from the plane's line, so
/// what is left of each is its radius squared times one number.
#[test]
fn seed_20826710_a_plane_through_the_line_where_a_hole_touches_the_wall_from_inside() {
    for k in SCALES {
        let body = tube(k);
        for phi in [0.0_f64, 0.4, -0.4, PI] {
            let (s, c) = (phi.psin(), phi.pcos());
            let expected = 10.0 * (disc_below(5.0, 5.0 * s) - disc_below(2.5, 2.5 * s));
            let what = format!("the tube, a plane leaning {phi}");
            cut(
                &body,
                k,
                [0.0, 2.5, 5.0],
                Vec3::new(0.0, s, c),
                expected,
                &what,
            );
        }
    }
}

/// The area of the part of the rectangle 0..10 × 0..5 in (x, z) where
/// (x − 5) c + (z − 5) s ≥ 0: the rectangle clipped by the half-plane,
/// by the shoelace formula.
fn rectangle_beyond(c: f64, s: f64) -> f64 {
    let corners = [(0.0_f64, 0.0_f64), (10.0, 0.0), (10.0, 5.0), (0.0, 5.0)];
    let side = |p: (f64, f64)| (p.0 - 5.0) * c + (p.1 - 5.0) * s;
    let mut kept: Vec<(f64, f64)> = Vec::new();
    for (i, &p) in corners.iter().enumerate() {
        let q = corners[(i + 1) % corners.len()];
        let (dp, dq) = (side(p), side(q));
        if dp >= 0.0 {
            kept.push(p);
        }
        if (dp >= 0.0) != (dq >= 0.0) {
            let t = dp / (dp - dq);
            kept.push((p.0 + t * (q.0 - p.0), p.1 + t * (q.1 - p.1)));
        }
    }
    let twice: f64 = kept
        .iter()
        .zip(kept.iter().cycle().skip(1))
        .map(|(a, b)| a.0 * b.1 - b.0 * a.1)
        .sum();
    0.5 * twice.abs()
}

/// The review's box of 2026-12-01 (`check/review-imprint-fit`, family F):
/// its face through the line where the hole of [`holed`] touches the top,
/// turned by `phi` about that line (0: the plane x = 5, the box beyond
/// it), and what the holed block and the box have in common at scale 1.
/// Both of the block's parts are a prism along y: the rectangle beyond
/// the plane less the hole's disc beyond it, whose centre is `−sin phi`
/// beyond the plane.
fn the_box(k: f64, phi: f64) -> (Body, f64) {
    let spin = Transform::rotation_about(at(k, [5.0, 0.0, 5.0]), Vec3::Y, -phi).unwrap();
    let wedge = boxed(k, [5.0, -20.0, -20.0], [40.0, 30.0, 30.0])
        .transformed(&spin)
        .unwrap();
    let unit = Transform::rotation_about(Vec3::new(5.0, 0.0, 5.0), Vec3::Y, -phi).unwrap();
    let n = unit.point(Vec3::new(6.0, 0.0, 5.0)) - unit.point(Vec3::new(5.0, 0.0, 5.0));
    let common = 10.0 * (rectangle_beyond(n.x, n.z) - disc_below(1.0, n.z));
    (wedge, common)
}

/// A box whose face passes through the line where the hole touches the
/// top, as the half-space of a plane does (the review's family F, refused
/// as *"imprint lost"* in all its 72 booleans until 2026-12-02): the
/// block less the box and what they have in common are built, the union
/// is two parts that touch along the line (the sliver over the hole meets
/// the box's face there), refused as zero thickness. The box less the
/// block too: its material over the top and its material in the hole
/// meet along the line, the edge in which the block's top and the hole's
/// wall end lying inside the box's face (built turned at three of the six
/// leans until `edge_across`, probe Check 46797978180).
#[test]
fn a_box_through_the_line_where_a_hole_touches_the_top() {
    let one = 500.0 - 10.0 * PI;
    for k in SCALES {
        let tol = tolerance(k);
        let block = holed(k);
        for phi in [0.0_f64, 0.4, 1.0, -0.4, -1.0, 2.2] {
            let (wedge, common) = the_box(k, phi);
            for (a, b, how) in placements(&block, &wedge, k) {
                let what = format!("the holed block and the box leaning {phi}, {how}");
                held(&a, &b, Subtract, k, one - common, 1, &what);
                held(&a, &b, Intersect, k, common, 1, &what);
                touching(&a, &b, k, &what);
                match boolean(&b, &a, Subtract, &tol) {
                    Err(KernelError::ZeroThickness { .. }) => {}
                    other => panic!(
                        "{what}, the box less the block at scale {k}: expected zero thickness, got {}",
                        match other {
                            Ok(_) => "a body".to_string(),
                            Err(e) => e.to_string(),
                        }
                    ),
                }
            }
        }
    }
}
