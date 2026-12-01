//! A stretch along an edge that is split between its ends (the fuzz's
//! refusals *"an imprinted curve that does not fit the edges it should
//! coincide with"*, run 46334163526; docs/design/booleans.md › *A stretch
//! along an edge that is split between its ends*).
//!
//! The curve in which two faces meet is cut where an edge of either meets
//! the other's surface, and nowhere else. Where it runs along an edge of
//! one of the two, that edge is split at every vertex found on it, by any
//! pair of faces: the stretch then spanned two pieces of the edge, was
//! neither, and the boolean was refused. Five reductions, each refused
//! that way at every scale until 2026-12-01 (Check 46726232277, the repair
//! behind a switch, each boolean both ways in one process):
//!
//! - **A hole tangent to the top along a line** ([`holed`]): a block with
//!   a hole through it whose wall touches the block's top along a line (a
//!   wall that thins to nothing, accepted since 2026-10-18), and a brick
//!   whose top is in the plane of that top, an edge of it crossing the
//!   line. The edge meets the hole's wall at the crossing, a vertex; the
//!   line in which the brick's side meets the block's top runs along that
//!   edge and had no cut there. Seeds 20813226 (groups 5, 6 and 9) and
//!   20829781 are this; [`pocketed`] is the latter with its own numbers.
//! - **A pocket tangent to the top in a point** ([`bitten`], seed
//!   20805616's numbers): a ball bitten out of a block, touching its top
//!   in one point, and a bar whose edge, in the plane of that top, passes
//!   through the point.
//! - **A piece against the rest it was cut from** ([`ring_parts`], seed
//!   20828394's numbers): the four faces beside the cut meet in pairs
//!   along one closed curve, each pair's curve traced on its own and
//!   starting where its trace did, a vertex of that pair alone on the
//!   edges of the other three.
//! - **A rim tangent to the line where a round end begins** ([`rounded`]):
//!   the rim of a disc standing on a flat top, tangent to the line along
//!   which the top goes over into a round end. The rim is within the
//!   tolerance of that line for thousands of tolerances either side of
//!   the point of touch, the place where it meets the round is found
//!   somewhere in that band, and the piece of the rim between the two,
//!   cut off there, is the piece of the line between them: it kept the
//!   reading "inside the top" of the stretch it was cut from. The fuzz's
//!   eight of this kind all had a fillet for the round.
//!
//! Every body is held to `topo::check`, the boolean's check in full
//! (volumes and 256 seeded points), its number of shells, and its volume
//! written without the kernel, to 1e-9 of it: closed forms, and for the
//! bitten block one integral of a closed form by the midpoint rule
//! ([`double_cap`]). At scales 1e-3 to 1e6, and turned out of the axes.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod boolean_common;

use boolean_common::{assert_close, assert_empty, ball, boxed, rod, solve, tolerance};
use craft3d_kernel::boolean::BooleanOp::{self, Intersect, Subtract, Union};
use craft3d_kernel::boolean::{BooleanOptions, VerifyOptions, boolean, verify};
use craft3d_kernel::halfspace::{Kept, keep_below};
use craft3d_kernel::primitives;
use craft3d_math::Portable;
use craft3d_math::{Frame, Transform, Vec3};
use craft3d_topo::{Body, mass_properties};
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

/// A cylinder of `radius` and `length` from `base` along `axis`, times `k`.
fn along(k: f64, base: [f64; 3], axis: Vec3, radius: f64, length: f64) -> Body {
    let hint = if axis.x.abs() > 0.5 { Vec3::Y } else { Vec3::Z };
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

/// The block (0..10, 0..10, 0..5) with a hole of radius 1 through it
/// along y, its axis at x = 5, z = 4: the hole's wall touches the top
/// z = 5 along the line x = 5. Its volume is 500 − 10π.
fn holed(k: f64) -> Body {
    let blank = boxed(k, [0.0, 0.0, 0.0], [10.0, 10.0, 5.0]);
    let drill = along(k, [5.0, -1.0, 4.0], Vec3::Y, 1.0, 12.0);
    boolean(&blank, &drill, Subtract, &tolerance(k))
        .unwrap()
        .body
}

/// Seed 20829781's block (−10..−5, −12.5..−2.5, −7.5..−2.5) with a blind
/// hole of radius 2.5 from below, 2.5 deep, about (−7.5, −10): its wall
/// touches three of the block's sides along lines. Its volume is
/// 250 − 15.625π.
fn pocketed(k: f64) -> Body {
    let blank = boxed(k, [-10.0, -12.5, -7.5], [-5.0, -2.5, -2.5]);
    let drill = rod(k, [-7.5, -10.0, -7.5], 2.5, 2.5);
    boolean(&blank, &drill, Subtract, &tolerance(k))
        .unwrap()
        .body
}

/// Seed 20805616's block (0.625..10, 0..7.5, −7.5..5) less the ball of
/// radius 5 about (7.5, 2.5, 0), which touches the block's top z = 5 in
/// the point (7.5, 2.5, 5) (and its side y = 7.5 in another).
fn bitten(k: f64) -> Body {
    let blank = boxed(k, [0.625, 0.0, -7.5], [10.0, 7.5, 5.0]);
    boolean(
        &blank,
        &ball(k, [7.5, 2.5, 0.0], 5.0),
        Subtract,
        &tolerance(k),
    )
    .unwrap()
    .body
}

/// The bar (−10..20, −10..20, 0..5) with a round end: the cylinder of
/// radius 2.5 along x about y = 20, z = 2.5 joined to it, the flat top
/// z = 5 going over into the round along the line y = 20. Its volume is
/// 4500 + 93.75π.
fn rounded(k: f64) -> Body {
    let bar = boxed(k, [-10.0, -10.0, 0.0], [20.0, 20.0, 5.0]);
    let end = along(k, [-10.0, 20.0, 2.5], Vec3::X, 2.5, 30.0);
    boolean(&bar, &end, Union, &tolerance(k)).unwrap().body
}

/// Seed 20828394's torus (major 15, minor 2.5, about the axis −x through
/// (7.5, −7.5, 3.75)), the piece two planes through
/// (7.5, −7.490382800499976, 3.75) leave of it (below the one with normal
/// y, then below the one with normal (1, 1, 1)), and the rest: the torus
/// less the piece. `(torus, piece, rest)`.
fn ring_parts(k: f64) -> (Body, Body, Body) {
    let tol = tolerance(k);
    let frame = Frame::new(at(k, [7.5, -7.5, 3.75]), -Vec3::X, Vec3::Y).unwrap();
    let ring = primitives::torus(&frame, 15.0 * k, 2.5 * k).unwrap();
    let through = at(k, [7.5, -7.490_382_800_499_976, 3.75]);
    let mut piece = ring.clone();
    for normal in [Vec3::Y, Vec3::new(1.0, 1.0, 1.0)] {
        let plane = Frame::from_z(through, normal).unwrap();
        match keep_below(&piece, &plane, &tol, &BooleanOptions::default()).unwrap() {
            Kept::Cut(result) => piece = result.body,
            Kept::Whole => panic!("a plane of the piece cut nothing at scale {k}"),
        }
    }
    let rest = boolean(&ring, &piece, Subtract, &tol).unwrap().body;
    (ring, piece, rest)
}

/// The part of a ball of radius `r` beyond two planes at right angles,
/// each `c` from its centre: over the heights `w` from `c` to √(r² − c²),
/// the segment a chord `c` from its centre cuts off the disc of radius
/// `ρ = √(r² − w²)`, `ρ² acos(c / ρ) − c √(ρ² − c²)`, by the midpoint rule
/// at a million heights (the integrand goes to zero as a power 3/2 at the
/// upper end, which the rule takes to 1e-12 of the whole).
fn double_cap(r: f64, c: f64) -> f64 {
    let top = (r * r - c * c).sqrt();
    let n = 1_000_000_u32;
    let h = (top - c) / f64::from(n);
    let mut sum = 0.0;
    for i in 0..n {
        let w = c + (f64::from(i) + 0.5) * h;
        let rho2 = r * r - w * w;
        let rho = rho2.sqrt();
        if rho > c {
            sum += rho2 * (c / rho).pacos() - c * (rho2 - c * c).sqrt();
        }
    }
    sum * h
}

#[test]
fn the_operands_are_what_their_numbers_say() {
    for k in SCALES {
        let cube = k * k * k;
        assert_close(volume(&holed(k)), (500.0 - 10.0 * PI) * cube, "holed");
        assert_close(
            volume(&pocketed(k)),
            (250.0 - 15.625 * PI) * cube,
            "pocketed",
        );
        assert_close(volume(&rounded(k)), (4500.0 + 93.75 * PI) * cube, "rounded");
        let (ring, piece, rest) = ring_parts(k);
        let whole = 2.0 * PI * PI * 15.0 * 6.25 * cube;
        assert_close(volume(&ring), whole, "the torus");
        assert_close(volume(&piece) + volume(&rest), whole, "piece and rest");
    }
}

/// The brick's top edges y = 2 and y = 6 lie in the holed block's top and
/// cross the line x = 5 where the hole's wall touches it. The brick
/// (3..7, 2..6, 1..5) holds four units of the hole's length.
#[test]
fn an_edge_across_the_line_where_a_hole_touches_the_top() {
    for k in SCALES {
        let (block, brick) = (holed(k), boxed(k, [3.0, 2.0, 1.0], [7.0, 6.0, 5.0]));
        for (a, b, how) in placements(&block, &brick, k) {
            let what = format!("holed block and brick, {how}");
            held(&a, &b, Union, k, 500.0 - 6.0 * PI, 1, &what);
            held(&a, &b, Subtract, k, 436.0 - 6.0 * PI, 1, &what);
            held(&a, &b, Intersect, k, 64.0 - 4.0 * PI, 1, &what);
            let what = format!("brick and holed block, {how}");
            held(&b, &a, Union, k, 500.0 - 6.0 * PI, 1, &what);
            // What the brick keeps of the hole: a rod, its top line in the
            // brick's top.
            held(&b, &a, Subtract, k, 4.0 * PI, 1, &what);
            held(&b, &a, Intersect, k, 64.0 - 4.0 * PI, 1, &what);
        }
    }
}

/// Seed 20829781, group 10: the pocketed block against itself moved by
/// (0, −1.25, 2.5). The two blocks share the box (−10..−5, −12.5..−3.75,
/// −5..−2.5), 109.375, less what the moved one's hole takes of it: its
/// disc of radius 2.5 but for the segment beyond the side y = −12.5,
/// 1.25 from its centre, over the hole's depth of 2.5.
#[test]
fn seed_20829781_a_block_whose_hole_touches_three_sides_against_itself_moved() {
    for k in SCALES {
        let still = pocketed(k);
        let moved = still
            .transformed(&Transform::translation(at(k, [0.0, -1.25, 2.5])))
            .unwrap();
        let one = 250.0 - 15.625 * PI;
        let segment = 6.25 * 0.5_f64.pacos() - 1.25 * (6.25_f64 - 1.5625).sqrt();
        let common = 109.375 - 2.5 * (6.25 * PI - segment);
        for (a, b, how) in placements(&moved, &still, k) {
            let what = format!("seed 20829781, {how}");
            held(&a, &b, Union, k, 2.0 * one - common, 1, &what);
            held(&a, &b, Subtract, k, one - common, 1, &what);
            held(&a, &b, Intersect, k, common, 1, &what);
        }
    }
}

/// Seed 20805616, group 5: the bar (2.5..7.5, 0..15, 2.5..5) and the
/// bitten block. They share the box (2.5..7.5, 0..7.5, 2.5..5), 93.75,
/// less the ball's part of it: half (x ≤ 7.5) of what lies above z = 2.5
/// (a cap of height 2.5, `π h² (3r − h) / 3`) but for what lies beyond
/// y = 0 as well ([`double_cap`]). What the block leaves of the bar is two
/// pieces: the half of the bar beyond y = 7.5, and the ball's part.
#[test]
fn seed_20805616_an_edge_through_the_point_where_a_pocket_touches_the_top() {
    let cap = PI * 6.25 * 12.5 / 3.0;
    let common = 93.75 - 0.5 * (cap - double_cap(5.0, 2.5));
    for k in SCALES {
        let (bar, block) = (boxed(k, [2.5, 0.0, 2.5], [7.5, 15.0, 5.0]), bitten(k));
        // The block's own volume is the kernel's measure of an operand,
        // not of a result under test.
        let block_volume = volume(&block) / (k * k * k);
        for (a, b, how) in placements(&bar, &block, k) {
            let what = format!("seed 20805616, {how}");
            held(&a, &b, Union, k, 187.5 + block_volume - common, 1, &what);
            held(&a, &b, Subtract, k, 187.5 - common, 2, &what);
            held(&a, &b, Intersect, k, common, 1, &what);
        }
    }
}

/// Seed 20828394, group 3: the rest of the torus and the piece cut from
/// it. Joined they are the torus again, `2π² R r²`, one face and no edge;
/// neither takes anything from the other; they share nothing.
#[test]
fn seed_20828394_the_piece_cut_from_a_torus_against_the_rest() {
    for k in SCALES {
        let (_, piece, rest) = ring_parts(k);
        let whole = 2.0 * PI * PI * 15.0 * 6.25;
        let cube = k * k * k;
        for (a, b, how) in placements(&rest, &piece, k) {
            let what = format!("seed 20828394, {how}");
            held(&a, &b, Union, k, whole, 1, &what);
            let joined = solve(&a, &b, Union, k).body;
            assert_eq!(
                (joined.faces.len(), joined.edges.len()),
                (1, 0),
                "{what} at scale {k}: the torus whole again"
            );
            held(&a, &b, Subtract, k, volume(&rest) / cube, 1, &what);
            held(&b, &a, Subtract, k, volume(&piece) / cube, 1, &what);
            held(&b, &a, Union, k, whole, 1, &what);
            assert_empty(&a, &b, Intersect, k);
            assert_empty(&b, &a, Intersect, k);
        }
    }
}

/// A disc of radius 5 standing on the bar's flat top about (5, 15), its
/// rim tangent to the line y = 20 along which the top goes over into the
/// round end; and the same disc sunk into the top. The disc is 62.5π.
#[test]
fn a_rim_tangent_to_the_line_where_a_round_end_begins() {
    for k in SCALES {
        let bar = rounded(k);
        let one = 4500.0 + 93.75 * PI;
        let standing = rod(k, [5.0, 15.0, 5.0], 5.0, 2.5);
        for (a, b, how) in placements(&bar, &standing, k) {
            let what = format!("round-ended bar and a disc standing on it, {how}");
            held(&a, &b, Union, k, one + 62.5 * PI, 1, &what);
            held(&a, &b, Subtract, k, one, 1, &what);
            assert_empty(&a, &b, Intersect, k);
        }
        let sunk = rod(k, [5.0, 15.0, 2.5], 5.0, 2.5);
        for (a, b, how) in placements(&bar, &sunk, k) {
            let what = format!("round-ended bar and a disc sunk into it, {how}");
            held(&a, &b, Union, k, one, 1, &what);
            held(&a, &b, Subtract, k, one - 62.5 * PI, 1, &what);
            held(&a, &b, Intersect, k, 62.5 * PI, 1, &what);
        }
    }
}
