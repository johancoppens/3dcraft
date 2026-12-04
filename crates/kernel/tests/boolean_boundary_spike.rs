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
//!   meet, where they are d² / 4 apart, within half the tolerance (d of
//!   2e-4, 5e-4 and 1e-3): the cut's two vertices are one. The corner less
//!   the block is the corner less its tip, `3 (4 − π − tip(d))`; the union
//!   has parts that touch along the line where the tip is cut off (zero
//!   thickness); the tip is thinner than half the tolerance everywhere, a
//!   touch by the boolean's band as two blocks that overlap by a fifth of
//!   the tolerance are (`thin.rs`): the intersection is empty and the
//!   block less the corner is the block. Until the review of 2026-12-03
//!   this test held the intersection built as the corner's two faces
//!   along the tip, and the block less the corner zero thickness (the
//!   tip's two faces a cavity touching the block's face): corrections of
//!   this branch's own expectations, not of main's (main refused both).
//!
//! - **Lobes pinched at a cut.** A face whose two edges, a line and a
//!   spline, touch at the place a block's face cuts them and at the
//!   vertex they end at, with lobes between (the spline's height is
//!   `(x − 2)² (x − 3)² (4 − x) / 144` over the line y = 0, x from 0 to 4,
//!   a profile no sketch takes and an import could carry): the cut's two
//!   vertices are one, and the two pieces up to the far vertex are one arc
//!   by their middles (x = 3, where they touch again) though they are up
//!   to 650 tolerances apart between. They are not taken for a spike
//!   (`classify.rs` › `apart_nowhere`), and the boolean is refused as main
//!   refuses it, or built at its closed form; taken for one on the middle
//!   alone (the branch head of 2026-12-03, 1156750e), the intersection
//!   lost its lobes and was refused as an invalid body (probe Check
//!   47196853052).
//! - **Lobes at the places sampled.** The same with `n` lobes 0.075 high
//!   (a quadratic spline whose control points lie in pairs on the line,
//!   touching it at x = 2 + 2j / n, the reviewer's construction of
//!   2026-12-03): for n = 8 the spline's parameter puts a touch at the
//!   middle and at every eighth of each piece, where the head of
//!   2026-12-03 (63136905) compared them, took the lobes for a spike and
//!   built 12 bodies whose two edges lay 69 000 tolerances off their face,
//!   `topo::check` clean (the review's R1); n = 6 and 16 put the touches
//!   elsewhere. Since then two pieces are one curve only where a bound
//!   proves them within the tolerance all along, whatever is sampled.
//!   Every result built is held, besides the checks, to have each edge
//!   within the tolerance of each of its faces at 200 places.
//! - **Lobes a fraction of a tolerance high.** Eight lobes 0.9 and 0.4 of
//!   a tolerance high: the pieces are one curve only where they are
//!   proven within half the tolerance, the band `thin.rs` leaves a part
//!   out in (the review's R6: with the whole tolerance the 0.9 lobes were
//!   taken out and the intersection built as two faces with two thirds of
//!   their volume). At 0.9 the face is refused as main refuses it; at 0.4
//!   the spike is taken out, the lobes' part is left out (empty) and the
//!   rest built at its closed form, but at scale 1e-3 as given, where it
//!   is refused as main refuses it (not traced).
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
use craft3d_kernel::profile::{Loop2, Profile, Segment, Shape, Spline2, detect_profiles};
use craft3d_math::Portable;
use craft3d_math::{Frame, Tolerance, Transform, Vec3};
use craft3d_topo::{Body, check, edge_faces, mass_properties};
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
                assert_empty(&corner, &cut, Intersect, k);
                zero_thickness(&corner, &cut, Union, k, &what(how));
                // The block less the corner's tip, thinner than half the
                // tolerance: the block, its six faces.
                let block = (1.0 + d) * (LONG + 2.0) * (ROUND + 2.0);
                let left = built(&cut, &corner, Subtract, k, block, &what(how));
                assert_eq!(left.faces.len(), 6, "{} at scale {k}", what(how));
            }
        }
    }
}

/// y(s) = (2 − 4s)² (1 − 4s)² 4s / 144: the lobed spline's height over
/// its line, at x = 4 − 4s, as a polynomial in s (lowest power first).
fn lobed_power() -> Vec<f64> {
    let mut y = vec![1.0 / 144.0];
    for factor in [
        [2.0, -4.0],
        [2.0, -4.0],
        [1.0, -4.0],
        [1.0, -4.0],
        [0.0, 4.0],
    ] {
        let mut next = vec![0.0; y.len() + 1];
        for (i, a) in y.iter().enumerate() {
            next[i] += a * factor[0];
            next[i + 1] += a * factor[1];
        }
        y = next;
    }
    y
}

fn binomial(n: usize, k: usize) -> f64 {
    (0..k).fold(1.0, |acc, i| acc * (n - i) as f64 / (i + 1) as f64)
}

/// The area under the lobed spline between s0 and s1 (x = 4 − 4s).
fn lobed_area(s0: f64, s1: f64) -> f64 {
    let a = lobed_power();
    let integral = |s: f64| -> f64 {
        let mut power = s;
        let mut sum = 0.0;
        for (j, c) in a.iter().enumerate() {
            sum += c * power / (j + 1) as f64;
            power *= s;
        }
        sum
    };
    4.0 * (integral(s1) - integral(s0))
}

/// The prism of height 1 over the region between the line y = 0 and the
/// lobed spline, x from 0 to 4, closed by x = 0 (times `k`), made from its
/// profile directly.
fn lobed_prism(k: f64) -> Body {
    let tol = tolerance(k);
    let a = lobed_power();
    let n = 5;
    let control = (0..=n)
        .map(|i| {
            let y: f64 = (0..=i)
                .map(|j| binomial(i, j) / binomial(n, j) * a[j])
                .sum();
            [(4.0 - 4.0 * i as f64 / n as f64) * k, y * k]
        })
        .collect();
    let spline = Spline2 {
        degree: n,
        knots: vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
        control,
    };
    let p = |x: f64, y: f64| [x * k, y * k];
    let segment = |source, start, end, shape| Segment {
        source,
        piece: 0,
        reversed: false,
        start,
        end,
        shape,
    };
    let profile = Profile {
        outer: Loop2 {
            segments: vec![
                segment(1, p(0.0, 0.0), p(4.0, 0.0), Shape::Line),
                segment(2, p(4.0, 0.0), p(0.0, 1.0), Shape::Spline(spline)),
                segment(3, p(0.0, 1.0), p(0.0, 0.0), Shape::Line),
            ],
        },
        holes: Vec::new(),
    };
    extrude(&[profile], &Frame::WORLD, 0.0, k, &tol)
        .unwrap()
        .body
}

/// The box from `lo` to `hi`, times `k`.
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

/// The farthest any of 201 points of an edge lies from the surface of a
/// face of it (`topo::check` samples fewer: the review's R1 bodies, with
/// two edges 0.069 off their face, passed it).
fn farthest_edge_off_its_faces(body: &Body) -> f64 {
    let mut worst: f64 = 0.0;
    for (edge, faces) in edge_faces(body).iter().enumerate() {
        let curve = &body.edges[edge];
        for face in faces {
            let surface = &body.face(*face).unwrap().surface;
            for i in 0..=200 {
                let t = curve.range.0 + (curve.range.1 - curve.range.0) * f64::from(i) / 200.0;
                let p = curve.curve.eval(t);
                let d = match surface.project(p) {
                    Ok((u, v)) => surface.eval(u, v).distance(p),
                    Err(_) => f64::INFINITY,
                };
                worst = worst.max(d);
            }
        }
    }
    worst
}

/// Refused as main refuses it (the face cannot be divided into regions;
/// for the union, parts that touch), or built at its closed form (at
/// scale 1), held to the checks.
#[track_caller]
fn refused_or_right(
    a: &Body,
    b: &Body,
    op: BooleanOp,
    tol: &Tolerance,
    k: f64,
    exact: f64,
    what: &str,
) {
    match boolean(a, b, op, tol) {
        Err(KernelError::Unsupported { reason, .. })
            if reason.starts_with("an imprinted face could not be divided into regions") =>
        {
            println!("{what}, {op:?}: refused, as main");
        }
        Err(KernelError::ZeroThickness { .. }) if op == Union => {
            println!("{what}, {op:?}: zero thickness");
        }
        Ok(result) => {
            println!("{what}, {op:?}: built");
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
            let off = farthest_edge_off_its_faces(&result.body);
            assert!(
                off <= tol.linear,
                "{what}, {op:?}: an edge {off} off a face of it"
            );
            let v = mass_properties(&result.body).unwrap().volume;
            let band = 2.0 * tol.linear * (area(a) + area(b));
            assert!(
                (v - exact * k * k * k).abs() <= band,
                "{what}, {op:?}: volume {v}, not {} within {band}",
                exact * k * k * k
            );
        }
        Err(e) => panic!("{what}, {op:?}: {e}"),
    }
}

#[test]
fn lobes_pinched_at_a_cut_are_not_taken_for_a_spike() {
    for k in SCALES {
        let tol = tolerance(k);
        let prism = lobed_prism(k);
        let whole = lobed_area(0.0, 1.0);
        let (rest, lobes) = (lobed_area(0.5, 1.0), lobed_area(0.0, 0.5));
        // A block over the lobes, from x = 2 on, and one over the rest, up
        // to x = 2; each 3 × 3 × 3.
        let over_lobes = boxed(k, [2.0, -1.0, -1.0], [5.0, 2.0, 2.0]);
        let over_rest = boxed(k, [-1.0, -1.0, -1.0], [2.0, 2.0, 2.0]);
        for (block, inside) in [(over_lobes, lobes), (over_rest, rest)] {
            for (a, b, how) in placed(&prism, &block, k) {
                let what = format!("lobes at scale {k}, {how}");
                refused_or_right(&a, &b, Subtract, &tol, k, whole - inside, &what);
                refused_or_right(&a, &b, Intersect, &tol, k, inside, &what);
                refused_or_right(&a, &b, Union, &tol, k, 27.0 + whole - inside, &what);
            }
        }
    }
}

/// The control points of the spline with `n` lobes (x from 4 down to 0,
/// times `k`): it leaves the line y = 0 at x = 4, touches it at
/// x = 4 − 2j / n for j = 1 … n through a pair of control points on it
/// 0.02 either side, rises to 0.1 between, and ends at (0, 1).
fn lobed_control(n: usize, k: f64) -> Vec<[f64; 2]> {
    lobed_control_at(n, 0.1, k)
}

/// [`lobed_control`] with the control points between the touches at
/// `apex` (the lobes rise to three quarters of it).
fn lobed_control_at(n: usize, apex: f64, k: f64) -> Vec<[f64; 2]> {
    let delta = 0.02;
    let w = 2.0 / n as f64;
    let mut c = vec![[4.0, 0.0], [4.0 - delta, 0.0]];
    for j in 1..=n {
        let x = 4.0 - w * j as f64;
        c.push([x + 0.5 * w, apex]);
        c.push([x + delta, 0.0]);
        c.push([x - delta, 0.0]);
    }
    c.push([1.0, 0.5]);
    c.push([0.0, 1.0]);
    c.into_iter().map(|p| [p[0] * k, p[1] * k]).collect()
}

/// The knots of a clamped quadratic spline over `points` control points,
/// evenly spaced.
fn quadratic_knots(points: usize) -> Vec<f64> {
    let spans = points - 2;
    let mut knots = vec![0.0, 0.0, 0.0];
    knots.extend((1..spans).map(|i| i as f64 / spans as f64));
    knots.extend([1.0, 1.0, 1.0]);
    knots
}

/// The quadratic Bézier pieces of the clamped quadratic spline over
/// `c` with even knots: piece `i` runs from the middle of `c[i]` and
/// `c[i + 1]` (from `c[0]` for the first) through `c[i + 1]` to the
/// middle of `c[i + 1]` and `c[i + 2]` (to the last point for the last).
fn quadratic_pieces(c: &[[f64; 2]]) -> Vec<[[f64; 2]; 3]> {
    let mid = |p: [f64; 2], q: [f64; 2]| [0.5 * (p[0] + q[0]), 0.5 * (p[1] + q[1])];
    let spans = c.len() - 2;
    (0..spans)
        .map(|i| {
            let p0 = if i == 0 { c[0] } else { mid(c[i], c[i + 1]) };
            let p2 = if i == spans - 1 {
                c[i + 2]
            } else {
                mid(c[i + 1], c[i + 2])
            };
            [p0, c[i + 1], p2]
        })
        .collect()
}

/// −∫ y dx along quadratic Bézier pieces: the area between them and the
/// line y = 0, closed by x = 0 (the integrand is a cubic in the piece's
/// parameter, which two Gauss points integrate exactly).
fn area_under(pieces: &[[[f64; 2]; 3]]) -> f64 {
    let g = 0.5 / 3.0_f64.sqrt();
    pieces
        .iter()
        .map(|[p0, p1, p2]| {
            [0.5 - g, 0.5 + g]
                .iter()
                .map(|&t| {
                    let y =
                        (1.0 - t) * (1.0 - t) * p0[1] + 2.0 * t * (1.0 - t) * p1[1] + t * t * p2[1];
                    let dx = 2.0 * (1.0 - t) * (p1[0] - p0[0]) + 2.0 * t * (p2[0] - p1[0]);
                    -0.5 * y * dx
                })
                .sum::<f64>()
        })
        .sum()
}

/// The areas of the region under the spline with `n` lobes, at scale 1:
/// the lobes (x from 2 to 4, the pieces up to the knot at (2, 0)) and the
/// rest.
fn lobed_areas(n: usize) -> (f64, f64) {
    lobed_areas_at(n, 0.1)
}

/// [`lobed_areas`] with the lobes' control points at `apex`.
fn lobed_areas_at(n: usize, apex: f64) -> (f64, f64) {
    let pieces = quadratic_pieces(&lobed_control_at(n, apex, 1.0));
    // The pieces up to the middle of the pair about x = 2, control
    // points 3n and 3n + 1: the first 3n.
    let cut = 3 * n;
    (area_under(&pieces[..cut]), area_under(&pieces[cut..]))
}

/// The prism of height 1 over the region between the line y = 0 and the
/// spline with `n` lobes, closed by x = 0 (times `k`), made from its
/// profile directly.
fn lobed_n_prism(n: usize, k: f64) -> Body {
    lobed_prism_at(n, 0.1, k)
}

/// [`lobed_n_prism`] with the lobes' control points at `apex`.
fn lobed_prism_at(n: usize, apex: f64, k: f64) -> Body {
    let tol = tolerance(k);
    let control = lobed_control_at(n, apex, k);
    let spline = Spline2 {
        degree: 2,
        knots: quadratic_knots(control.len()),
        control,
    };
    let p = |x: f64, y: f64| [x * k, y * k];
    let segment = |source, start, end, shape| Segment {
        source,
        piece: 0,
        reversed: false,
        start,
        end,
        shape,
    };
    let profile = Profile {
        outer: Loop2 {
            segments: vec![
                segment(1, p(0.0, 0.0), p(4.0, 0.0), Shape::Line),
                segment(2, p(4.0, 0.0), p(0.0, 1.0), Shape::Spline(spline)),
                segment(3, p(0.0, 1.0), p(0.0, 0.0), Shape::Line),
            ],
        },
        holes: Vec::new(),
    };
    extrude(&[profile], &Frame::WORLD, 0.0, k, &tol)
        .unwrap()
        .body
}

#[test]
fn lobes_touching_at_the_places_sampled_are_not_taken_for_a_spike() {
    // The lobes' area for n = 8 (the reviewer's 0.0797), and a check of
    // the areas: lobes and rest are the whole.
    let (lobes8, _) = lobed_areas(8);
    assert!((lobes8 - 0.0797).abs() < 5e-4, "{lobes8}");
    for n in [6, 8, 16] {
        let (lobes, rest) = lobed_areas(n);
        let whole = area_under(&quadratic_pieces(&lobed_control(n, 1.0)));
        assert!((lobes + rest - whole).abs() < 1e-12);
        for k in SCALES {
            let tol = tolerance(k);
            let prism = lobed_n_prism(n, k);
            assert_eq!(check(&prism, &tol), [], "{n} lobes at scale {k}");
            let over_lobes = boxed(k, [2.0, -1.0, -1.0], [5.0, 2.0, 2.0]);
            let over_rest = boxed(k, [-1.0, -1.0, -1.0], [2.0, 2.0, 2.0]);
            for (block, inside) in [(over_lobes, lobes), (over_rest, rest)] {
                for (a, b, how) in placed(&prism, &block, k) {
                    let what = format!("{n} lobes at scale {k}, {how}");
                    let whole = lobes + rest;
                    refused_or_right(&a, &b, Subtract, &tol, k, whole - inside, &what);
                    refused_or_right(&a, &b, Intersect, &tol, k, inside, &what);
                    refused_or_right(&a, &b, Union, &tol, k, 27.0 + whole - inside, &what);
                }
            }
        }
    }
}

/// The eight lobes as high as a fraction of the tolerance (the review of
/// 2026-12-04, R6). The spike is taken out only where the two pieces are
/// proven within half the tolerance, the band `thin.rs` leaves a part out
/// in: 0.9 of a tolerance high, the face is refused as main refuses it
/// (with the whole tolerance it was taken out and the intersection built
/// as two faces with two thirds of the lobes' volume); 0.4 high, the
/// spike is taken out, the lobes' part between the line and the spline,
/// thinner than half the tolerance, is left out (the intersection with
/// the block over them and the prism less the block over the rest are
/// empty), the rest is built at its closed form, and the unions, whose
/// rest touches the block along a line, are zero thickness: at every
/// scale and placing but scale 1e-3 as given, where the face is refused
/// as main refuses it.
#[test]
fn lobes_within_the_tolerance_are_a_spike_only_within_half_of_it() {
    for k in SCALES {
        let tol = tolerance(k);
        for (high, divided) in [(0.9, false), (0.4, true)] {
            // The lobes rise to three quarters of the control points'
            // height: `high` tolerances (1e-6 at scale 1).
            let apex = high * 1e-6 / 0.75;
            let (lobes, rest) = lobed_areas_at(8, apex);
            let prism = lobed_prism_at(8, apex, k);
            assert_eq!(check(&prism, &tol), [], "{high} at scale {k}");
            let over_lobes = boxed(k, [2.0, -1.0, -1.0], [5.0, 2.0, 2.0]);
            let over_rest = boxed(k, [-1.0, -1.0, -1.0], [2.0, 2.0, 2.0]);
            for (block, inside, label) in [
                (over_lobes, lobes, "over the lobes"),
                (over_rest, rest, "over the rest"),
            ] {
                for (a, b, how) in placed(&prism, &block, k) {
                    let what = format!(
                        "lobes {high} tolerances high, the block {label}, at scale {k}, {how}"
                    );
                    if !divided {
                        for op in [Subtract, Intersect, Union] {
                            refused_as_main(&a, &b, op, &tol, &what);
                        }
                        continue;
                    }
                    let whole = lobes + rest;
                    // At scale 1e-3 as given every operation is refused as
                    // main refuses it (probe Check 47234210911; the
                    // review's 0.9 lobes were not built there either with
                    // the spike taken out within the whole tolerance): not
                    // traced, owed. Everywhere else the face is divided.
                    let may_refuse = k < 1e-2 && how == "as given";
                    for (op, exact) in [(Subtract, whole - inside), (Intersect, inside)] {
                        match boolean(&a, &b, op, &tol) {
                            // The lobes' part alone, thinner than half the
                            // tolerance, is left out.
                            Err(KernelError::EmptyResult { .. }) if exact < 1e-3 => {
                                println!("{what}, {op:?}: empty");
                            }
                            Err(KernelError::Unsupported { reason, .. })
                                if may_refuse && reason.starts_with(UNTRACED) =>
                            {
                                println!("{what}, {op:?}: refused, as main");
                            }
                            Ok(_) if exact >= 1e-3 => right(&a, &b, op, &tol, k, exact, &what),
                            other => panic!("{what}, {op:?}: {other:?}"),
                        }
                    }
                    // The rest touches the block only along the line
                    // x = 2, y = 0 (the spline touches the line there):
                    // parts that touch.
                    match boolean(&a, &b, Union, &tol) {
                        Err(KernelError::ZeroThickness { .. }) => {
                            println!("{what}, Union: zero thickness");
                        }
                        Err(KernelError::Unsupported { reason, .. })
                            if may_refuse && reason.starts_with(UNTRACED) =>
                        {
                            println!("{what}, Union: refused, as main");
                        }
                        other => panic!("{what}, Union: {other:?}"),
                    }
                }
            }
        }
    }
}

/// How main refuses a face whose loop runs along an arc and back.
const UNTRACED: &str = "an imprinted face could not be divided into regions";

/// Refused as main refuses it: the face cannot be divided into regions
/// (for the union, parts that touch).
#[track_caller]
fn refused_as_main(a: &Body, b: &Body, op: BooleanOp, tol: &Tolerance, what: &str) {
    match boolean(a, b, op, tol) {
        Err(KernelError::Unsupported { reason, .. })
            if reason.starts_with("an imprinted face could not be divided into regions") =>
        {
            println!("{what}, {op:?}: refused, as main");
        }
        Err(KernelError::ZeroThickness { .. }) if op == Union => {
            println!("{what}, {op:?}: zero thickness");
        }
        other => panic!("{what}, {op:?}: {other:?}"),
    }
}

/// Built, held to the checks, every edge on its faces, and to `exact` (at
/// scale 1).
#[track_caller]
fn right(a: &Body, b: &Body, op: BooleanOp, tol: &Tolerance, k: f64, exact: f64, what: &str) {
    let result = boolean(a, b, op, tol).unwrap_or_else(|e| panic!("{what}, {op:?}: {e}"));
    println!("{what}, {op:?}: built");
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
    let off = farthest_edge_off_its_faces(&result.body);
    assert!(
        off <= tol.linear,
        "{what}, {op:?}: an edge {off} off a face of it"
    );
    let v = mass_properties(&result.body).unwrap().volume;
    let band = 2.0 * tol.linear * (area(a) + area(b));
    assert!(
        (v - exact * k * k * k).abs() <= band,
        "{what}, {op:?}: volume {v}, not {} within {band}",
        exact * k * k * k
    );
}
