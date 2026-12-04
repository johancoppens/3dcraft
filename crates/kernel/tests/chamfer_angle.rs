//! Chamfers by a distance and an angle along freeform edges, built in
//! place (`kernel::blend::rolling`, `Solver::angled`): in each plane
//! across the edge, the first cut point the distance from the edge along
//! the first face, and the second where the line that leaves the first
//! face's trace there at the angle (inside the corner) meets the second
//! face. Every case at three scales, in the world and in a frame turned
//! off every axis and moved away from the origin, against what is worked
//! out here on its own:
//!
//! - the rim of an extruded spline arch (the cap square to the wall all
//!   along): the chamfer by two distances `d` and `d tan α` (the right
//!   triangle of the section), bit for bit in what it measures, and the
//!   volume it takes by the strip along the spline;
//! - the same arch standing on a plate, its foot chamfered (concave);
//! - a straight edge between a plane and a ruled wall whose rulings lie in
//!   the planes across the edge and lean more and more along it (the angle
//!   between the faces running from 63° to 117°): the second distance by
//!   the sine rule in each plane, and the volume taken by its integral, in
//!   closed form;
//! - the rim of a slanted cut of a rod and the foot of a rod on a slanted
//!   plate (closed elliptic edges, the angle between the faces changing
//!   round them, the cylinder's trace curved): both cut lines held against
//!   the points worked out in each plane from the plane and the cylinder;
//! - angles near zero and near what the faces leave of half a turn,
//!   refused in their own words.

// Test code: a failure in a helper is a failed test.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::{BooleanOp, boolean};
use craft3d_kernel::chamfer::{ChamferEdge, ChamferFace, ChamferResult, ChamferSize, chamfer};
use craft3d_kernel::extrude::extrude;
use craft3d_kernel::loft::{Options, Section, loft};
use craft3d_kernel::primitives;
use craft3d_kernel::profile::{Curve2, SketchCurve, Spline2, detect_profiles};
use craft3d_math::Portable;
use craft3d_math::{Frame, Tolerance, Vec3};
use craft3d_topo::{Body, EdgeId, FaceId, check, mass_properties};

/// The scales the family of random designs meets.
const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

fn tolerance(k: f64) -> Tolerance {
    Tolerance::new(1e-6 * k, 1e-9).unwrap()
}

/// The world's frame, and one turned off every axis and moved away from
/// the origin (by `k`).
fn frames(k: f64) -> [Frame; 2] {
    [
        Frame::WORLD,
        Frame::new(
            Vec3::new(3.0, -2.0, 1.5) * k,
            Vec3::new(1.0, 2.0, 2.0),
            Vec3::new(2.0, -1.0, 0.0),
        )
        .unwrap(),
    ]
}

fn degrees(a: f64) -> f64 {
    a * std::f64::consts::PI / 180.0
}

/// The edge of `body` with a point nearest `p`.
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

fn kind(body: &Body, face: FaceId) -> &'static str {
    body.face(face).unwrap().surface.kind()
}

/// The faces of `edge`: the one whose surface is of `kind` first.
fn split(body: &Body, edge: EdgeId, first: &str) -> [FaceId; 2] {
    let faces = faces_of(body, edge);
    assert_eq!(faces.len(), 2, "{faces:?}");
    if kind(body, faces[0]) == first {
        [faces[0], faces[1]]
    } else {
        assert_eq!(kind(body, faces[1]), first);
        [faces[1], faces[0]]
    }
}

fn measured(body: &Body) -> (f64, f64) {
    let m = mass_properties(body).unwrap();
    (m.volume, m.area)
}

fn cut(
    body: &Body,
    edge: EdgeId,
    first: FaceId,
    size: ChamferSize,
    tol: &Tolerance,
) -> Result<ChamferResult, KernelError> {
    chamfer(body, &[ChamferEdge { edge, first, size }], tol)
}

fn angled(distance: f64, angle: f64) -> ChamferSize {
    ChamferSize::DistanceAngle { distance, angle }
}

fn distances(first: f64, second: f64) -> ChamferSize {
    ChamferSize::Distances { first, second }
}

/// A chamfered body that is sound: checked clean, one chamfer face.
#[track_caller]
fn sound(made: &ChamferResult, tol: &Tolerance, what: &str) {
    assert_eq!(check(&made.body, tol), [], "{what}");
    let chamfers = made
        .faces
        .iter()
        .filter(|f| matches!(f, ChamferFace::Chamfer(_)))
        .count();
    assert_eq!(chamfers, 1, "{what}");
}

/// Two bodies that measure the same: volume and area within a relative
/// 1e-9 (the same sections, found by two routes that agree to rounding),
/// and the same counts of faces, edges and vertices.
#[track_caller]
fn same(a: &ChamferResult, b: &ChamferResult, what: &str) {
    let (va, aa) = measured(&a.body);
    let (vb, ab) = measured(&b.body);
    assert!((va - vb).abs() <= 1e-9 * va.abs(), "{what}: {va} and {vb}");
    assert!((aa - ab).abs() <= 1e-9 * aa.abs(), "{what}: {aa} and {ab}");
    assert_eq!(
        (
            a.body.faces.len(),
            a.body.edges.len(),
            a.body.vertices.len()
        ),
        (
            b.body.faces.len(),
            b.body.edges.len(),
            b.body.vertices.len()
        ),
        "{what}"
    );
}

/// The edges of the chamfer face of `made` with, per edge, the kind of
/// the other face along it.
fn borders(made: &ChamferResult) -> Vec<(EdgeId, &'static str)> {
    let body = &made.body;
    let face = made
        .faces
        .iter()
        .position(|f| matches!(f, ChamferFace::Chamfer(_)))
        .unwrap();
    let face = FaceId(face as u32);
    let mut found = Vec::new();
    for l in &body.face(face).unwrap().loops {
        for c in &body.loop_(*l).unwrap().coedges {
            let other = faces_of(body, c.edge)
                .into_iter()
                .find(|f| *f != face)
                .unwrap();
            found.push((c.edge, kind(body, other)));
        }
    }
    found
}

/// How far `p` is from the nearest of the edges of `made`'s chamfer face
/// that run along a face of `kind`.
fn off_border(made: &ChamferResult, kind: &str, p: Vec3) -> f64 {
    borders(made)
        .into_iter()
        .filter(|(_, k)| *k == kind)
        .map(|(e, _)| {
            let data = made.body.edge(e).unwrap();
            data.curve.nearest_in(data.range, p).unwrap().1
        })
        .fold(f64::INFINITY, f64::min)
}

/// Simpson's rule over `[from, to]` in `n` (even) steps.
fn simpson(f: &dyn Fn(f64) -> f64, from: f64, to: f64, n: u32) -> f64 {
    let h = (to - from) / f64::from(n);
    let inner: f64 = (1..n)
        .map(|i| f64::from(if i % 2 == 1 { 4 } else { 2 }) * f(from + f64::from(i) * h))
        .sum();
    (f(from) + inner + f(to)) * h / 3.0
}

// ------------------------------------------------------------ the arch

/// The arch of a cubic Bézier from (0, 0) over (1, 2) and (3, 2) to
/// (4, 0), closed by the line back along the x axis, times `k`, in the
/// plane of `frame`.
fn arch_profile(k: f64) -> Vec<SketchCurve> {
    let control = [[0.0, 0.0], [1.0, 2.0], [3.0, 2.0], [4.0, 0.0]]
        .map(|[x, y]| [x * k, y * k])
        .to_vec();
    vec![
        SketchCurve {
            id: 1,
            curve: Curve2::Spline(Spline2 {
                degree: 3,
                knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
                control,
            }),
        },
        SketchCurve {
            id: 2,
            curve: Curve2::Line {
                start: [4.0 * k, 0.0],
                end: [0.0, 0.0],
            },
        },
    ]
}

/// The arch extruded from 0 to `height` (times `k`) along `frame`'s z.
fn arch(frame: &Frame, k: f64, height: f64) -> Body {
    let tol = tolerance(k);
    let profiles = detect_profiles(&arch_profile(k), &tol).unwrap();
    extrude(&profiles, frame, 0.0, height * k, &tol)
        .unwrap()
        .body
}

/// The volume a chamfer of the arch's rim on its top takes, `a` along
/// the top and `b` down the wall (at scale 1): the point `s` in from the
/// spline along its normal (inside the arch) loses `b (1 − s / a)` of
/// height, over the strip along the spline (area element `|c'| (1 − κ s)`
/// in its parameter and `s`) where it is still above the base line; by
/// Simpson's rule along the spline and in closed form across it.
fn arch_rim_volume(a: f64, b: f64) -> f64 {
    let column = |t: f64| {
        let y = 6.0 * t * (1.0 - t);
        let dx = 3.0 + 6.0 * t - 6.0 * t * t;
        let dy = 6.0 - 12.0 * t;
        let (ddx, ddy) = (6.0 - 12.0 * t, -12.0);
        let speed = dx.phypot(dy);
        let ny = -dx / speed;
        let kappa = (dy * ddx - dx * ddy) / speed.ppowi(3);
        let m = if ny < 0.0 { (y / -ny).min(a) } else { a };
        let inner = b * (m - m * m / (2.0 * a) - kappa * (m * m / 2.0 - m.ppowi(3) / (3.0 * a)));
        speed * inner
    };
    simpson(&column, 0.0, 1.0, 20_000)
}

/// The rim of the arch's top along the spline, chamfered by a distance
/// and an angle from either face: the same body as the chamfer by the
/// two distances the right angle between top and wall gives (`d` and
/// `d tan α`), and the volume the strip worked out above takes. Angles
/// from near zero to near a quarter turn.
#[test]
fn the_rim_of_an_extruded_spline_is_the_chamfer_of_the_distances_the_angle_gives() {
    let d = 0.2;
    for k in SCALES {
        let tol = tolerance(k);
        for frame in frames(k) {
            let body = arch(&frame, k, 2.0);
            let (before, _) = measured(&body);
            let rim = edge_near(&body, frame.point(2.0 * k, 1.5 * k, 2.0 * k));
            let [top, wall] = split(&body, rim, "plane");
            for degrees_given in [0.5, 30.0, 45.0, 60.0, 75.0] {
                let alpha = degrees(degrees_given);
                let other = d * alpha.ptan();
                for (first, along_top, down_wall) in [(top, d, other), (wall, other, d)] {
                    let what = format!("{degrees_given}° from the {} at {k}", kind(&body, first));
                    let by_angle = cut(&body, rim, first, angled(d * k, alpha), &tol)
                        .unwrap_or_else(|e| panic!("{what}: {e}"));
                    sound(&by_angle, &tol, &what);
                    let by_two = cut(&body, rim, first, distances(d * k, other * k), &tol)
                        .unwrap_or_else(|e| panic!("{what}, by two distances: {e}"));
                    same(&by_angle, &by_two, &what);
                    let (after, _) = measured(&by_angle.body);
                    let taken = arch_rim_volume(along_top, down_wall) * k * k * k;
                    // The face within a quarter of the tolerance of the
                    // exact one: the volume within the tolerance times its
                    // area (the spline's length, under 6, by the section's
                    // width).
                    let bound = tol.linear * 6.0 * k * along_top.phypot(down_wall) * k;
                    assert!(
                        ((before - after) - taken).abs() <= bound,
                        "{what}: took {} instead of {taken}",
                        before - after
                    );
                }
            }
        }
    }
}

/// The arch standing on a plate, its foot along the spline chamfered: a
/// concave edge, the chamfer filling the corner between the plate's top
/// and the wall. The same body as by the two distances the right angle
/// gives, from either face.
#[test]
fn the_foot_of_an_extruded_spline_on_a_plate_is_the_chamfer_of_the_distances_the_angle_gives() {
    let d = 0.2;
    for k in SCALES {
        let tol = tolerance(k);
        for frame in frames(k) {
            let plate = primitives::block(
                &frame.at(frame.point(-2.0 * k, -2.0 * k, -k)).unwrap(),
                8.0 * k,
                6.0 * k,
                k,
            )
            .unwrap();
            let body = boolean(&plate, &arch(&frame, k, 2.0), BooleanOp::Union, &tol)
                .unwrap()
                .body;
            let foot = edge_near(&body, frame.point(2.0 * k, 1.5 * k, 0.0));
            let [floor, wall] = split(&body, foot, "plane");
            let (before, _) = measured(&body);
            for degrees_given in [30.0, 45.0, 60.0] {
                let alpha = degrees(degrees_given);
                let other = d * alpha.ptan();
                for first in [floor, wall] {
                    let what = format!(
                        "the foot, {degrees_given}° from the {} at {k}",
                        kind(&body, first)
                    );
                    let by_angle = cut(&body, foot, first, angled(d * k, alpha), &tol)
                        .unwrap_or_else(|e| panic!("{what}: {e}"));
                    sound(&by_angle, &tol, &what);
                    let by_two = cut(&body, foot, first, distances(d * k, other * k), &tol)
                        .unwrap_or_else(|e| panic!("{what}, by two distances: {e}"));
                    same(&by_angle, &by_two, &what);
                    // A concave edge: the chamfer adds.
                    assert!(measured(&by_angle.body).0 > before, "{what}");
                }
            }
        }
    }
}

/// Refused in their own words: an angle that leaves nothing of half a
/// turn by the right angle between top and wall, and one so small that
/// the cut down the wall lies within sixteen tolerances of the edge. An
/// angle that sends the cut down the wall past its foot is too large for
/// the wall.
#[test]
fn angles_the_faces_leave_no_chamfer_for_are_refused_in_their_own_words() {
    let d = 0.2;
    for k in SCALES {
        let tol = tolerance(k);
        for frame in frames(k) {
            let body = arch(&frame, k, 2.0);
            let rim = edge_near(&body, frame.point(2.0 * k, 1.5 * k, 2.0 * k));
            let [top, _] = split(&body, rim, "plane");
            for (degrees_given, words) in [
                (
                    90.0,
                    "the angle has to be more than zero and less than what is left of half a turn by the angle between the faces",
                ),
                (
                    120.0,
                    "the angle has to be more than zero and less than what is left of half a turn by the angle between the faces",
                ),
                (
                    1e-5,
                    "the chamfer's line at the angle from its cut on the first face meets the second face within sixteen times the tolerance of the edge",
                ),
            ] {
                let error = cut(&body, rim, top, angled(d * k, degrees(degrees_given)), &tol)
                    .map(|_| ())
                    .unwrap_err();
                assert!(
                    error.to_string().contains(words),
                    "{degrees_given}° at {k}: {error}"
                );
            }
            // 89°: the cut 11.5 down a wall 2 high, past its foot: said so
            // where the section at the middle is found (on the wall's
            // surface continued), not followed where it is not.
            let error = cut(&body, rim, top, angled(d * k, degrees(89.0)), &tol)
                .map(|_| ())
                .unwrap_err();
            println!("89° at {k}: {error}");
            let said = error.to_string();
            assert!(
                said.contains(
                    "the chamfer's line at the angle from its cut on the first face meets the second face's surface outside the face at the middle of the edge, beyond one of its other edges: the angle, or the distance, is too large for that face"
                ) || said.contains(
                    "the chamfer face along this edge could not be followed: the distance does not fit on a face somewhere along it"
                ),
                "89° at {k}: {error}"
            );
        }
    }
}

// ------------------------------------------------- the ruled wall that leans

/// The wall's lean: at `x` along the edge (0 to `LENGTH`) its ruling runs
/// from the edge at height 0 to `(x, LEAN_0 + (LEAN_1 − LEAN_0) x /
/// LENGTH, HEIGHT)`.
const LENGTH: f64 = 6.0;
const DEPTH: f64 = 4.0;
const HEIGHT: f64 = 2.0;
const LEAN_0: f64 = -1.0;
const LEAN_1: f64 = 1.0;

/// A block `LENGTH` long, `DEPTH` deep and `HEIGHT` high whose face along
/// the x axis at y = 0 is the ruled wall above: a ruled loft between the
/// base (the rectangle from (0, −DEPTH) to (LENGTH, 0)) and the top (the
/// same with its edge along the x axis moved to run from (0, LEAN_0) to
/// (LENGTH, LEAN_1)), times `k`. Every ruling of that wall lies in a plane
/// x = constant, square to the edge along the base, so in each plane
/// across that edge both faces' traces are straight.
fn leaning(frame: &Frame, k: f64) -> Body {
    let tol = tolerance(k);
    let line = |id: u64, a: [f64; 2], b: [f64; 2]| SketchCurve {
        id,
        curve: Curve2::Line {
            start: [a[0] * k, a[1] * k],
            end: [b[0] * k, b[1] * k],
        },
    };
    let section = |curves: Vec<SketchCurve>, plane: Frame, start: u64| {
        let profiles = detect_profiles(&curves, &tol).unwrap();
        Section {
            plane,
            outline: profiles[0].outer.clone(),
            start: Some(start),
        }
    };
    let base = section(
        vec![
            line(1, [0.0, 0.0], [LENGTH, 0.0]),
            line(2, [LENGTH, 0.0], [LENGTH, -DEPTH]),
            line(3, [LENGTH, -DEPTH], [0.0, -DEPTH]),
            line(4, [0.0, -DEPTH], [0.0, 0.0]),
        ],
        *frame,
        1,
    );
    let top = section(
        vec![
            line(11, [0.0, LEAN_0], [LENGTH, LEAN_1]),
            line(12, [LENGTH, LEAN_1], [LENGTH, -DEPTH]),
            line(13, [LENGTH, -DEPTH], [0.0, -DEPTH]),
            line(14, [0.0, -DEPTH], [0.0, LEAN_0]),
        ],
        frame.at(frame.point(0.0, 0.0, HEIGHT * k)).unwrap(),
        11,
    );
    loft(
        &[base, top],
        &Options {
            ruled: true,
            closed: false,
        },
        &tol,
    )
    .unwrap()
    .body
}

/// The wall's lean at `x`.
fn lean(x: f64) -> f64 {
    LEAN_0 + (LEAN_1 - LEAN_0) * x / LENGTH
}

/// The edge along the base of the leaning wall, chamfered by a distance
/// and an angle from either face. In the plane x = constant the angle
/// between the base and the wall is θ with cos θ = −f / √(f² + h²) (`f`
/// the lean there, `h` the height), from 63.4° at x = 0 to 116.6° at
/// x = 6, and the section is the triangle of the edge's point and the two
/// cut points: the second cut `d sin α / sin(α + θ)` from the edge (the
/// sine rule), its area `d² h sin α / (2 (h cos α − f sin α))` either
/// way round. Along the edge f is linear, so the volume taken is
/// `d² h L / (2 (f₁ − f₀)) ln((h cos α − f₀ sin α) / (h cos α − f₁ sin
/// α))`. Both cut lines are held to those points in 25 planes.
#[test]
fn a_wall_that_leans_along_its_edge_changes_the_second_distance_by_the_sine_rule() {
    let (d, h) = (0.3, HEIGHT);
    for k in SCALES {
        let tol = tolerance(k);
        for frame in frames(k) {
            let body = leaning(&frame, k);
            let (before, _) = measured(&body);
            let edge = edge_near(&body, frame.point(0.5 * LENGTH * k, 0.0, 0.0));
            let [base, wall] = split(&body, edge, "plane");
            let ruled = kind(&body, wall);
            for degrees_given in [25.0, 40.0, 55.0] {
                let alpha = degrees(degrees_given);
                let (sin, cos) = (alpha.psin(), alpha.pcos());
                let taken = d * d * h * LENGTH / (2.0 * (LEAN_1 - LEAN_0))
                    * ((h * cos - LEAN_0 * sin) / (h * cos - LEAN_1 * sin)).pln();
                // The widest section, where the wall leans out most: the
                // two cuts there together bound its width.
                let widest = d + d * sin * LEAN_1.phypot(h) / (h * cos - LEAN_1 * sin);
                for first in [base, wall] {
                    let from_base = first == base;
                    let what = format!(
                        "{degrees_given}° from the {} at {k}",
                        if from_base { "base" } else { "wall" }
                    );
                    let made = cut(&body, edge, first, angled(d * k, alpha), &tol)
                        .unwrap_or_else(|e| panic!("{what}: {e}"));
                    sound(&made, &tol, &what);
                    let (after, _) = measured(&made.body);
                    // The face within a quarter of the tolerance of the
                    // exact one: the volume within the tolerance times its
                    // area (under `LENGTH` by the widest section).
                    let bound = tol.linear * LENGTH * k * widest * k;
                    assert!(
                        ((before - after) - taken * k * k * k).abs() <= bound,
                        "{what}: took {} instead of {}",
                        before - after,
                        taken * k * k * k
                    );
                    for j in 0..=24 {
                        let x = LENGTH * f64::from(j) / 24.0;
                        let f = lean(x);
                        let ruling = f.phypot(h);
                        // The second cut, by the sine rule.
                        let second = d * sin * ruling / (h * cos - f * sin);
                        let on_base = |s: f64| frame.point(x * k, -s * k, 0.0);
                        let on_wall =
                            |s: f64| frame.point(x * k, f * s / ruling * k, h * s / ruling * k);
                        let (p, q) = if from_base {
                            (on_base(d), on_wall(second))
                        } else {
                            (on_wall(d), on_base(second))
                        };
                        let (kp, kq) = if from_base {
                            ("plane", ruled)
                        } else {
                            (ruled, "plane")
                        };
                        assert!(
                            off_border(&made, kp, p) <= tol.linear,
                            "{what}: the first cut at x = {x} is {} off",
                            off_border(&made, kp, p)
                        );
                        assert!(
                            off_border(&made, kq, q) <= tol.linear,
                            "{what}: the second cut at x = {x} is {} off",
                            off_border(&made, kq, q)
                        );
                    }
                }
            }
            // 70°: from the base, the faces leave 63.4° of half a turn at
            // x = 6 (116.6° between them there), less than 70°; at the
            // middle 90°. Refused where the faces leave too little.
            let error = cut(&body, edge, base, angled(d * k, degrees(70.0)), &tol)
                .map(|_| ())
                .unwrap_err();
            assert!(
                error.to_string().contains(
                    "the angle has to be more than zero and less than what is left of half a turn by the angle between the faces"
                ),
                "70° at {k}: {error}"
            );
        }
    }
}

// ------------------------------------------------------ the slanted rims

/// The plane of the slanted cut and of the slanted plate: through
/// (−3, ±3, 2.5) (the corner its block starts at), its normal out of the
/// rod's cut top.
fn slant() -> Vec3 {
    Vec3::new(0.3, 0.0, 1.0).normalized().unwrap()
}

/// The point of the plane above (−3, 3, 2.5) over `(x, y)`: its height.
fn slanted_height(x: f64) -> f64 {
    let n = slant();
    2.5 - n.x * (x + 3.0) / n.z
}

/// A rod of radius 1 from z = 0 to 3 about `frame`'s z, either cut by the
/// slanted plane (`on_plate` false: the plane's far side taken away) or
/// standing on a slanted plate below it (true: the plate united), times
/// `k`. Either way its rim on the plane is an ellipse, one closed edge,
/// convex on the cut rod and concave at the plate.
fn slanted_rod(frame: &Frame, k: f64, on_plate: bool) -> Body {
    let tol = tolerance(k);
    let rod = primitives::cylinder(frame, k, 3.0 * k).unwrap();
    let n = frame.vector(slant().x, slant().y, slant().z);
    if on_plate {
        // Below the plane: its z down the normal, its y along −y from y = 3.
        let plate = Frame::new(
            frame.point(-3.0 * k, 3.0 * k, 2.5 * k),
            -n,
            frame.vector(1.0, 0.0, 0.0),
        )
        .unwrap();
        let plate = primitives::block(&plate, 6.0 * k, 6.0 * k, 3.0 * k).unwrap();
        boolean(&rod, &plate, BooleanOp::Union, &tol).unwrap().body
    } else {
        let cutter = Frame::new(
            frame.point(-3.0 * k, -3.0 * k, 2.5 * k),
            n,
            frame.vector(1.0, 0.0, 0.0),
        )
        .unwrap();
        let cutter = primitives::block(&cutter, 6.0 * k, 6.0 * k, 6.0 * k).unwrap();
        boolean(&rod, &cutter, BooleanOp::Subtract, &tol)
            .unwrap()
            .body
    }
}

/// The two cut points of the chamfer by `d` and `alpha` in the plane
/// across the rim at its point over the angle `phi` round the axis (at
/// scale 1, in the rod's own frame), worked out from the plane and the
/// cylinder: `from_plane` measures from the plane's face, else from the
/// cylinder's; `convex` the cut rod, else the foot on the plate.
fn rim_section(phi: f64, d: f64, alpha: f64, from_plane: bool, convex: bool) -> [Vec3; 2] {
    let n = slant();
    let (s, c) = (phi.psin(), phi.pcos());
    let e = Vec3::new(c, s, slanted_height(c));
    // Along the rim: round the axis, and up or down the plane with it.
    let t = Vec3::new(-s, c, n.x * s / n.z).normalized().unwrap();
    // Out of the body through each face: the plane's along its normal (the
    // cut rod's top, the plate's top: the material below both), the
    // cylinder's away from the axis (the material is the rod's inside).
    let plane_out = n;
    let cylinder_out = |p: Vec3| Vec3::new(p.x, p.y, 0.0).normalized().unwrap();
    // The plane's trace from the rim: square to the rim in the plane, into
    // the plane's face (towards the axis on the cut rod, away from it at
    // the plate).
    let in_plane = {
        let u = n.cross(t).normalized().unwrap();
        let towards_axis = Vec3::new(-c, -s, 0.0);
        let inward = if u.dot(towards_axis) > 0.0 { u } else { -u };
        if convex { inward } else { -inward }
    };
    // The cylinder's trace from the rim, `d` from it in the plane across
    // it: on the cylinder, in the plane, by Newton on the angle round and
    // the height, from straight down the wall (up it at the plate).
    let on_cylinder = |distance: f64| -> Vec3 {
        let (mut a, mut z) = (
            phi,
            if convex {
                e.z - distance
            } else {
                e.z + distance
            },
        );
        for _ in 0..100 {
            let p = Vec3::new(a.pcos(), a.psin(), z);
            let pa = Vec3::new(-a.psin(), a.pcos(), 0.0);
            let pz = Vec3::new(0.0, 0.0, 1.0);
            let f = [(p - e).dot(t), (p - e).dot(p - e) - distance * distance];
            let j = [
                [pa.dot(t), pz.dot(t)],
                [2.0 * (p - e).dot(pa), 2.0 * (p - e).dot(pz)],
            ];
            let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
            let da = (f[0] * j[1][1] - f[1] * j[0][1]) / det;
            let dz = (f[1] * j[0][0] - f[0] * j[1][0]) / det;
            a -= da;
            z -= dz;
            if da.abs() + dz.abs() < 1e-15 {
                break;
            }
        }
        Vec3::new(a.pcos(), a.psin(), z)
    };
    // The line from the first cut point at the angle to the first face's
    // trace (back towards the rim), turned into the corner: into the body
    // at a convex edge, out of it at a concave one.
    let line = |from: Vec3, out: Vec3| -> Vec3 {
        let trace = t.cross(out).normalized().unwrap();
        let back = if trace.dot(e - from) > 0.0 {
            trace
        } else {
            -trace
        };
        let square = (out - t * out.dot(t)).normalized().unwrap();
        let into = if convex { -square } else { square };
        back * alpha.pcos() + into * alpha.psin()
    };
    if from_plane {
        let first = e + in_plane * d;
        let along = line(first, plane_out);
        // On the cylinder: |(first + λ along)_xy| = 1, the nearest λ > 0.
        let (px, py, dx, dy) = (first.x, first.y, along.x, along.y);
        let qa = dx * dx + dy * dy;
        let qb = 2.0 * (px * dx + py * dy);
        let qc = px * px + py * py - 1.0;
        let root = (qb * qb - 4.0 * qa * qc).sqrt();
        let lambda = [(-qb - root) / (2.0 * qa), (-qb + root) / (2.0 * qa)]
            .into_iter()
            .filter(|l| *l > 0.0)
            .fold(f64::INFINITY, f64::min);
        assert!(lambda.is_finite(), "no second cut at {phi}");
        [first, first + along * lambda]
    } else {
        let first = on_cylinder(d);
        let along = line(first, cylinder_out(first));
        // On the plane through (−3, 3, 2.5) with normal n.
        let o = Vec3::new(-3.0, 3.0, 2.5);
        let lambda = -n.dot(first - o) / n.dot(along);
        assert!(lambda > 0.0, "no second cut at {phi}");
        [first, first + along * lambda]
    }
}

/// The rim of a slanted cut of a rod (convex) and the foot of a rod on a
/// slanted plate (concave): closed elliptic edges along which the angle
/// between the plane and the cylinder runs from 73° to 107°, and across
/// which the cylinder's trace is curved. Chamfered by a distance and an
/// angle from either face, each cut line passes within the tolerance of
/// the points worked out above in 24 planes round the rim.
#[test]
fn the_rims_of_a_slanted_cut_and_a_slanted_plate_hold_both_cut_lines_round_them() {
    let d = 0.2;
    for k in SCALES {
        let tol = tolerance(k);
        for frame in frames(k) {
            for on_plate in [false, true] {
                let body = slanted_rod(&frame, k, on_plate);
                let rim = (0..body.edges.len())
                    .find(|i| body.edges[*i].curve.kind() == "ellipse")
                    .map(|i| EdgeId(i as u32))
                    .unwrap();
                let [plane, wall] = split(&body, rim, "plane");
                let (before, _) = measured(&body);
                for degrees_given in [30.0, 50.0] {
                    let alpha = degrees(degrees_given);
                    for from_plane in [true, false] {
                        let what = format!(
                            "{} {degrees_given}° from the {} at {k}",
                            if on_plate { "the plate's" } else { "the cut's" },
                            if from_plane { "plane" } else { "cylinder" }
                        );
                        let first = if from_plane { plane } else { wall };
                        let made = cut(&body, rim, first, angled(d * k, alpha), &tol)
                            .unwrap_or_else(|e| panic!("{what}: {e}"));
                        sound(&made, &tol, &what);
                        let (after, _) = measured(&made.body);
                        assert!(
                            if on_plate {
                                after > before
                            } else {
                                after < before
                            },
                            "{what}"
                        );
                        for j in 0..24 {
                            let phi = 2.0 * std::f64::consts::PI * f64::from(j) / 24.0;
                            let [p, q] = rim_section(phi, d, alpha, from_plane, !on_plate);
                            let world = |v: Vec3| frame.point(v.x * k, v.y * k, v.z * k);
                            let (kp, kq) = if from_plane {
                                ("plane", "cylinder")
                            } else {
                                ("cylinder", "plane")
                            };
                            let (op, oq) = (
                                off_border(&made, kp, world(p)),
                                off_border(&made, kq, world(q)),
                            );
                            assert!(
                                op <= tol.linear && oq <= tol.linear,
                                "{what}: at {phi} the cut lines are {op} and {oq} off"
                            );
                        }
                    }
                }
            }
        }
    }
}
