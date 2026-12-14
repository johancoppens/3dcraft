//! A fillet whose ball comes nearer to the axis of its rim than its
//! radius (2026-12-03): the face lies on a torus that reaches its own
//! axis (a spindle torus), and is built as the piece of it between the
//! ball's two feet, an exact rational surface of revolution
//! (docs/design/blends.md › *A fillet whose torus reaches its own axis*).
//! Until then every such radius was refused: the rim of a rod rounded by
//! half its radius or more, a round rounded again by more than half its
//! own.
//!
//! Held to closed forms that owe nothing to the code (Pappus's rule on
//! the section: the kite between the rim and the ball's feet less the
//! ball's sector), at three scales and turned, for a convex and a
//! concave rim, between a plane, a cylinder and a cone, round a whole
//! circle and along arcs in a chain with straight edges; and to what
//! follows a fillet: booleans whose pieces add up, the mesh, the shell,
//! a second fillet.

// Test code: a failure in a helper is a failed test.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_math::Portable;
mod boolean_common;

use boolean_common::{SCALES, assert_close, boxed, mass, rod, spike, tolerance};
use craft3d_geom::closure::closes;
use craft3d_geom::{Curve3, Surface};
use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::{BooleanOp, boolean};
use craft3d_kernel::chamfer::{ChamferEdge, ChamferSize, chamfer};
use craft3d_kernel::fillet::{FilletEdge, FilletFace, FilletResult, fillet, tangent_chain};
use craft3d_kernel::primitives;
use craft3d_math::{Frame, Tolerance, Transform, Vec3};
use craft3d_topo::{Body, EdgeId, FaceId, check};
use std::f64::consts::PI;

/// The edge whose middle is nearest `middle` (at scale 1).
fn edge_at(body: &Body, k: f64, middle: [f64; 3]) -> EdgeId {
    let target = Vec3::new(middle[0] * k, middle[1] * k, middle[2] * k);
    let (index, _) = body
        .edges
        .iter()
        .enumerate()
        .map(|(i, e)| {
            (
                i,
                e.curve.eval(0.5 * (e.range.0 + e.range.1)).distance(target),
            )
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap();
    EdgeId(index as u32)
}

/// The flat face whose plane passes nearest `point` (at scale 1).
fn plane_at(body: &Body, k: f64, point: [f64; 3]) -> FaceId {
    let target = Vec3::new(point[0] * k, point[1] * k, point[2] * k);
    let (index, _) = body
        .faces
        .iter()
        .enumerate()
        .filter(|(_, f)| matches!(f.surface, Surface::Plane(_)))
        .map(|(i, f)| {
            let (u, v) = f.surface.project(target).unwrap();
            (i, f.surface.eval(u, v).distance(target))
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap();
    FaceId(index as u32)
}

/// What a fillet of radius `r` round the rim at `rim` (`[from the axis,
/// along it]`), between faces that leave it along `b1` and `b2` in the
/// half-plane through the axis, takes from a convex corner or adds to a
/// concave one, `(volume, area)`: Pappus's rule on the section. The
/// section is the kite between the rim, the two feet (`d = r / tan(θ/2)`
/// along the faces) and the ball's centre, less the ball's sector of
/// angle `φ = π − θ`, whose centroid lies `4 r sin(φ/2) / (3 φ)` from the
/// centre towards the rim; the fillet face is what the sector's arc
/// sweeps, its centroid `r sin(φ/2) / (φ/2)` from the centre; the faces
/// lose the bands the two sides of the kite at the rim sweep.
fn ring_of(rim: [f64; 2], b1: [f64; 2], b2: [f64; 2], r: f64) -> (f64, f64) {
    let unit = |v: [f64; 2]| {
        let l = v[0].phypot(v[1]);
        [v[0] / l, v[1] / l]
    };
    let (b1, b2) = (unit(b1), unit(b2));
    let cosine = b1[0] * b2[0] + b1[1] * b2[1];
    let theta = cosine.pacos();
    let d = r / (theta / 2.0).ptan();
    let p1 = [rim[0] + d * b1[0], rim[1] + d * b1[1]];
    let p2 = [rim[0] + d * b2[0], rim[1] + d * b2[1]];
    let s = d / (1.0 + cosine);
    let c = [rim[0] + s * (b1[0] + b2[0]), rim[1] + s * (b1[1] + b2[1])];
    let e = unit([rim[0] - c[0], rim[1] - c[1]]);
    let kite = 2.0 * PI * (d * r / 2.0) * ((rim[0] + p1[0] + c[0]) + (rim[0] + c[0] + p2[0])) / 3.0;
    let phi = PI - theta;
    let sector =
        2.0 * PI * (r * r * phi / 2.0) * (c[0] + e[0] * 4.0 * r * (phi / 2.0).psin() / (3.0 * phi));
    let face = 2.0 * PI * (r * phi) * (c[0] + e[0] * r * (phi / 2.0).psin() / (phi / 2.0));
    let bands = 2.0 * PI * d * ((rim[0] + p1[0]) / 2.0 + (rim[0] + p2[0]) / 2.0);
    (kite - sector, face - bands)
}

/// Pappus against a rim worked out by hand: a rod of radius 1 rounded
/// with 0.75. The section is the square of side 0.75 at the rim less
/// the quarter disc about (0.25, h − 0.75).
#[test]
fn the_closed_form_is_the_one_worked_out_by_hand() {
    let r: f64 = 0.75;
    let (volume, area) = ring_of([1.0, 3.0], [-1.0, 0.0], [0.0, -1.0], r);
    let square = 2.0 * PI * (r * r) * (1.0 - r / 2.0);
    let quarter = 2.0 * PI * (PI * r * r / 4.0) * (1.0 - r + 4.0 * r / (3.0 * PI));
    assert_close(volume, square - quarter, "volume");
    let face = 2.0 * PI * (PI * r / 2.0) * (1.0 - r + 2.0 * r / PI);
    let top = PI * (1.0 - (1.0 - r) * (1.0 - r));
    let wall = 2.0 * PI * r;
    assert_close(area, face - top - wall, "area");
}

/// The largest sine of the angle between the outward normals of the
/// faces on either side of every edge between a fillet face and a face
/// that was the body's (nine points per edge), and how many such edges.
fn crease(made: &FilletResult) -> (f64, usize) {
    crease_where(made, &|_| true)
}

/// [`crease`] over the edges whose face that was the body's is one
/// `beside` takes.
fn crease_where(made: &FilletResult, beside: &dyn Fn(&Surface) -> bool) -> (f64, usize) {
    let body = &made.body;
    let normal = |face: usize, point: Vec3| {
        let face = &body.faces[face];
        let (u, v) = face.surface.project(point).unwrap();
        let n = face.surface.normal(u, v).unwrap();
        if face.reversed { -n } else { n }
    };
    let mut users: Vec<Vec<usize>> = vec![Vec::new(); body.edges.len()];
    for (index, face) in body.faces.iter().enumerate() {
        for l in &face.loops {
            for coedge in &body.loop_(*l).unwrap().coedges {
                users[coedge.edge.0 as usize].push(index);
            }
        }
    }
    let (mut worst, mut seams) = (0.0_f64, 0);
    for (edge, faces) in body.edges.iter().zip(&users) {
        let [a, b] = faces.as_slice() else { continue };
        let fillets = [a, b]
            .iter()
            .filter(|f| matches!(made.faces[***f], FilletFace::Fillet(_)))
            .count();
        if fillets != 1 {
            continue;
        }
        let kept = [a, b]
            .into_iter()
            .find(|f| !matches!(made.faces[**f], FilletFace::Fillet(_)));
        if !kept.is_some_and(|f| beside(&body.faces[*f].surface)) {
            continue;
        }
        seams += 1;
        for i in 0..9 {
            let s = (f64::from(i) + 0.5) / 9.0;
            let p = edge
                .curve
                .eval(edge.range.0 + s * (edge.range.1 - edge.range.0));
            let (n, m) = (normal(*a, p), normal(*b, p));
            assert!(
                n.dot(m) > 0.0,
                "the faces fold back on each other, or meet square: a {} and a {} whose normals' dot is {}",
                body.faces[*a].surface.kind(),
                body.faces[*b].surface.kind(),
                n.dot(m)
            );
            worst = worst.max(n.cross(m).length());
        }
    }
    (worst, seams)
}

/// The fillet faces of `made`, each with its surface.
fn fillet_faces(made: &FilletResult) -> Vec<&Surface> {
    made.faces
        .iter()
        .zip(&made.body.faces)
        .filter(|(source, _)| matches!(source, FilletFace::Fillet(_)))
        .map(|(_, face)| &face.surface)
        .collect()
}

/// `made` is a valid solid of this volume and area (given at scale 1),
/// and its fillet faces run into their neighbours without a crease.
#[track_caller]
fn held(made: &FilletResult, k: f64, volume: f64, area: f64, what: &str) {
    let seams = held_beside(made, k, volume, area, what, &|_| true);
    assert!(seams > 0, "{what}: no seam");
}

/// [`held`], the fillet faces held tangent only to the faces `beside`
/// takes (the faces their edges lie between; not a face a round ends
/// in square). How many such seams there are.
#[track_caller]
fn held_beside(
    made: &FilletResult,
    k: f64,
    volume: f64,
    area: f64,
    what: &str,
    beside: &dyn Fn(&Surface) -> bool,
) -> usize {
    let tol = tolerance(k);
    assert_eq!(check(&made.body, &tol), [], "{what}");
    let m = mass(&made.body);
    assert_close(m.volume, volume * k * k * k, &format!("{what}: volume"));
    assert_close(m.area, area * k * k, &format!("{what}: area"));
    let (worst, seams) = crease_where(made, beside);
    assert!(worst <= 1e-9, "{what}: a crease of {worst}");
    seams
}

/// Every point of a grid over `surface` lies on the torus of the ball of
/// radius `r` whose centre runs `from_axis` from the axis through
/// `centre` along `axis`, to `slack`: the distance of the point from the
/// centre circle in its own half-plane is `r`.
#[track_caller]
fn on_the_torus(
    surface: &Surface,
    centre: Vec3,
    axis: Vec3,
    from_axis: f64,
    r: f64,
    slack: f64,
    what: &str,
) {
    let ((u0, u1), (v0, v1)) = surface.domain();
    for i in 0..=16 {
        for j in 0..=8 {
            let u = u0 + (u1 - u0) * f64::from(i) / 16.0;
            let v = v0 + (v1 - v0) * f64::from(j) / 8.0;
            let p = surface.eval(u, v) - centre;
            let height = p.dot(axis);
            let rho = (p - axis * height).length();
            let off = (rho - from_axis).phypot(height) - r;
            assert!(off.abs() <= slack, "{what}: {off:e} off the ball's torus");
        }
    }
}

const ROD: (f64, f64) = (1.0, 3.0);

/// The rod of radius 1 and height 3 with the rim of its top rounded.
fn domed(k: f64, r: f64, turn: Option<&Transform>) -> Result<FilletResult, KernelError> {
    let part = rod(k, [0.0; 3], ROD.0, ROD.1);
    let edge = edge_at(&part, k, [-1.0, 0.0, 3.0]);
    let part = match turn {
        Some(turn) => part.transformed(turn).unwrap(),
        None => part,
    };
    fillet(
        &part,
        &[FilletEdge {
            edge,
            radius: r * k,
        }],
        &tolerance(k),
    )
}

/// The volume and the area of that rod.
fn domed_mass(r: f64) -> (f64, f64) {
    let (taken, area) = ring_of([ROD.0, ROD.1], [-1.0, 0.0], [0.0, -1.0], r);
    (
        PI * ROD.0 * ROD.0 * ROD.1 - taken,
        2.0 * PI * ROD.0 * ROD.1 + 2.0 * PI * ROD.0 * ROD.0 + area,
    )
}

fn turn() -> Transform {
    Transform::rotation(Vec3::new(0.3, 1.0, -0.8), 2.2).unwrap()
}

/// The rim of a rod rounded by half its radius (the ball's centre as far
/// from the axis as its radius: a horn torus), by more (a spindle torus)
/// up to nearly the whole radius (a domed pin): convex, between a plane
/// and a cylinder, round a whole circle. One face, closed round the
/// axis, on the ball's torus to rounding, between two circles.
#[test]
fn the_rim_of_a_rod_rounded_past_half_its_radius() {
    for k in SCALES {
        for r in [0.5, 0.6, 0.75, 0.9, 0.99] {
            let what = format!("a rod's rim rounded {r} at scale {k}");
            let made = domed(k, r, None).unwrap_or_else(|e| panic!("{what}: {e}"));
            let (volume, area) = domed_mass(r);
            held(&made, k, volume, area, &what);
            assert_eq!(made.body.faces.len(), 4, "{what}");
            let [surface] = fillet_faces(&made)[..] else {
                panic!("{what}: not one fillet face");
            };
            assert!(matches!(surface, Surface::Nurbs(_)), "{what}");
            assert_eq!(closes(surface), [true, false], "{what}");
            on_the_torus(
                surface,
                Vec3::new(0.0, 0.0, (ROD.1 - r) * k),
                Vec3::Z,
                (ROD.0 - r) * k,
                r * k,
                1e-12 * k,
                &what,
            );
            // Its borders are circles, as a ring torus's are.
            assert!(
                made.body
                    .edges
                    .iter()
                    .all(|e| matches!(e.curve, Curve3::Circle(_))),
                "{what}"
            );
        }
        // Turned off every axis.
        for r in [0.6, 0.9] {
            let what = format!("a turned rod's rim rounded {r} at scale {k}");
            let made = domed(k, r, Some(&turn())).unwrap_or_else(|e| panic!("{what}: {e}"));
            let (volume, area) = domed_mass(r);
            held(&made, k, volume, area, &what);
        }
    }
}

/// Just below half the radius the face is a ring torus, as it was, and
/// the two meet: the volume runs on through half the radius without a
/// jump (the closed form is one formula on both sides).
#[test]
fn below_half_the_radius_the_face_is_a_torus_as_before() {
    for k in SCALES {
        let made = domed(k, 0.4, None).unwrap();
        let (volume, area) = domed_mass(0.4);
        held(&made, k, volume, area, "0.4");
        let [surface] = fillet_faces(&made)[..] else {
            panic!("not one fillet face");
        };
        assert!(matches!(surface, Surface::Torus(_)));
    }
}

/// A blind hole's bottom rim: an inside corner whose ball lies in the
/// hole, its centre the hole's radius less its own from the axis. Past
/// half the hole's radius the face is a piece of a spindle torus.
#[test]
fn the_bottom_of_a_blind_hole_rounded_past_half_its_radius() {
    let (rh, depth) = (0.5, 1.0);
    for k in SCALES {
        let tol = tolerance(k);
        let plate = boxed(k, [0.0; 3], [4.0, 3.0, 2.0]);
        let drill = rod(k, [2.0, 1.5, 2.0 - depth], rh, 2.0);
        let blind = boolean(&plate, &drill, BooleanOp::Subtract, &tol)
            .unwrap()
            .body;
        for (r, twin) in [
            (0.24, false),
            (0.25, true),
            (0.3, true),
            (0.4, true),
            (0.49, true),
        ] {
            let what = format!("a hole's bottom rounded {r} at scale {k}");
            let edge = edge_at(&blind, k, [2.0 - rh, 1.5, 2.0 - depth]);
            let made = fillet(
                &blind,
                &[FilletEdge {
                    edge,
                    radius: r * k,
                }],
                &tol,
            )
            .unwrap_or_else(|e| panic!("{what}: {e}"));
            // Added: the bottom leaves the rim towards the axis, the wall
            // up the hole.
            let (added, area) = ring_of([rh, 2.0 - depth], [-1.0, 0.0], [0.0, 1.0], r);
            held(
                &made,
                k,
                24.0 - PI * rh * rh * depth + added,
                52.0 + 2.0 * PI * rh * depth + area,
                &what,
            );
            let [surface] = fillet_faces(&made)[..] else {
                panic!("{what}: not one fillet face");
            };
            assert_eq!(matches!(surface, Surface::Nurbs(_)), twin, "{what}");
            if twin {
                on_the_torus(
                    surface,
                    Vec3::new(2.0 * k, 1.5 * k, (2.0 - depth + r) * k),
                    Vec3::Z,
                    (rh - r) * k,
                    r * k,
                    1e-12 * k,
                    &what,
                );
            }
        }
    }
}

/// Between a plane and a cone, where the faces are not square: the base
/// of a cone of radius 1 and height 2 (63.4°; the ball's centre is as far
/// from the axis as its radius at 0.382, on the axis at 0.618) and the
/// top of the frustum cut from it at half its height (116.6°: at 0.309
/// and 0.809).
#[test]
fn a_cones_rims_rounded_until_the_balls_torus_reaches_its_axis() {
    let s5 = 5.0_f64.sqrt();
    for k in SCALES {
        let tol = tolerance(k);
        let cone = spike(k, [0.0; 3], 1.0, 2.0);
        for (r, twin) in [(0.3, false), (0.4, true), (0.5, true), (0.6, true)] {
            let what = format!("a cone's base rounded {r} at scale {k}");
            let edge = edge_at(&cone, k, [-1.0, 0.0, 0.0]);
            let made = fillet(
                &cone,
                &[FilletEdge {
                    edge,
                    radius: r * k,
                }],
                &tol,
            )
            .unwrap_or_else(|e| panic!("{what}: {e}"));
            let (taken, area) = ring_of([1.0, 0.0], [-1.0, 0.0], [-1.0, 2.0], r);
            held(&made, k, PI * 2.0 / 3.0 - taken, PI + PI * s5 + area, &what);
            let [surface] = fillet_faces(&made)[..] else {
                panic!("{what}: not one fillet face");
            };
            assert_eq!(matches!(surface, Surface::Nurbs(_)), twin, "{what}");
        }
        let above = boxed(k, [-2.0, -2.0, 1.0], [2.0, 2.0, 3.0]);
        let frustum = boolean(&cone, &above, BooleanOp::Subtract, &tol)
            .unwrap()
            .body;
        for (r, twin) in [(0.25, false), (0.35, true), (0.5, true), (0.7, true)] {
            let what = format!("a frustum's top rounded {r} at scale {k}");
            let edge = edge_at(&frustum, k, [-0.5, 0.0, 1.0]);
            let made = fillet(
                &frustum,
                &[FilletEdge {
                    edge,
                    radius: r * k,
                }],
                &tol,
            )
            .unwrap_or_else(|e| panic!("{what}: {e}"));
            let (taken, area) = ring_of([0.5, 1.0], [-1.0, 0.0], [1.0, -2.0], r);
            held(
                &made,
                k,
                PI * 2.0 / 3.0 - PI * 0.25 / 3.0 - taken,
                PI + PI * 0.25 + (PI * s5 - PI * 0.5 * s5 / 2.0) + area,
                &what,
            );
            let [surface] = fillet_faces(&made)[..] else {
                panic!("{what}: not one fillet face");
            };
            assert_eq!(matches!(surface, Surface::Nurbs(_)), twin, "{what}");
        }
    }
}

const SIZE: [f64; 3] = [10.0, 8.0, 6.0];
const UPRIGHT: [[f64; 3]; 4] = [
    [0.0, 0.0, 3.0],
    [10.0, 0.0, 3.0],
    [0.0, 8.0, 3.0],
    [10.0, 8.0, 3.0],
];

/// The block with its four upright edges rounded with radius `r`.
fn rounded_upright(k: f64, r: f64) -> Body {
    let block = boxed(k, [0.0; 3], SIZE);
    let edges: Vec<FilletEdge> = UPRIGHT
        .iter()
        .map(|m| FilletEdge {
            edge: edge_at(&block, k, *m),
            radius: r * k,
        })
        .collect();
    fillet(&block, &edges, &tolerance(k)).unwrap().body
}

/// The chain of edges round the top of `body` through the edge whose
/// middle is `on`, each to be rounded with `radius`.
fn top_rim(body: &Body, k: f64, on: [f64; 3], top: [f64; 3], radius: f64) -> Vec<FilletEdge> {
    let front = edge_at(body, k, on);
    let face = plane_at(body, k, top);
    tangent_chain(body, front, face)
        .unwrap()
        .unwrap()
        .into_iter()
        .map(|(edge, _)| FilletEdge {
            edge,
            radius: radius * k,
        })
        .collect()
}

/// "Round all edges of a box in two steps" with a smaller radius on top
/// (docs/design/blends.md › *A fillet along an earlier round of its own
/// radius*: refused from half the rounds' radius up to it until
/// 2026-12-03): the upright edges with 2, then the rim of the top as a
/// chain of four lines and four arcs. Along each arc the ball's centre
/// is `2 − r` from the round's axis. What the second step takes is, by
/// Pappus, the straight rounds (the spandrel `(1 − π/4) r²` along what
/// the rounds leave of the four edges) and at the four corners together
/// one whole rim of a rod of radius 2.
#[test]
fn a_box_rounded_in_two_steps_with_a_smaller_radius_on_top() {
    let round = 2.0;
    let straight = 2.0 * (SIZE[0] + SIZE[1] - 4.0 * round);
    for k in SCALES {
        let tol = tolerance(k);
        let first = rounded_upright(k, round);
        let before = mass(&first);
        for (r, twins) in [(0.5, 0), (1.0, 4), (1.2, 4), (1.5, 4)] {
            let what = format!("the top rim rounded {r} along rounds of 2 at scale {k}");
            let rim = top_rim(&first, k, [5.0, 0.0, 6.0], [5.0, 4.0, 6.0], r);
            assert_eq!(rim.len(), 8, "four lines and four arcs");
            let made = fillet(&first, &rim, &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
            let (taken, area) = ring_of([round, SIZE[2]], [-1.0, 0.0], [0.0, -1.0], r);
            held(
                &made,
                k,
                before.volume / (k * k * k) - (1.0 - PI / 4.0) * r * r * straight - taken,
                before.area / (k * k) + (PI * r / 2.0 - 2.0 * r) * straight + area,
                &what,
            );
            let surfaces = fillet_faces(&made);
            assert_eq!(surfaces.len(), 8, "{what}");
            let on_twins = surfaces
                .iter()
                .filter(|s| matches!(s, Surface::Nurbs(_)))
                .count();
            assert_eq!(on_twins, twins, "{what}");
            // Each arc's face on its ball's torus about the round's axis.
            for surface in surfaces.iter().filter(|s| matches!(s, Surface::Nurbs(_))) {
                let ((u0, u1), (v0, v1)) = surface.domain();
                let p = surface.eval(0.5 * (u0 + u1), 0.5 * (v0 + v1));
                let x = if p.x < 5.0 * k {
                    round
                } else {
                    SIZE[0] - round
                };
                let y = if p.y < 4.0 * k {
                    round
                } else {
                    SIZE[1] - round
                };
                on_the_torus(
                    surface,
                    Vec3::new(x * k, y * k, (SIZE[2] - r) * k),
                    Vec3::Z,
                    (round - r) * k,
                    r * k,
                    1e-11 * k,
                    &what,
                );
            }
        }
        // Turned off every axis.
        let turned = first.transformed(&turn()).unwrap();
        let r = 1.5;
        let rim = top_rim(&first, k, [5.0, 0.0, 6.0], [5.0, 4.0, 6.0], r);
        let made = fillet(&turned, &rim, &tol).unwrap_or_else(|e| panic!("turned, {k}: {e}"));
        let (taken, area) = ring_of([round, SIZE[2]], [-1.0, 0.0], [0.0, -1.0], r);
        held(
            &made,
            k,
            before.volume / (k * k * k) - (1.0 - PI / 4.0) * r * r * straight - taken,
            before.area / (k * k) + (PI * r / 2.0 - 2.0 * r) * straight + area,
            &format!("turned, at scale {k}"),
        );
    }
}

/// Both rims of a rod in one feature (random designs 20790110: radius
/// 5, height 20, rounded 2.5, the ball's centre exactly as far from the
/// axis as its radius; and 20829017: radius 7.5, height 17.5, rounded 5),
/// in the designs' own frames.
#[test]
fn both_rims_of_a_rod_as_the_random_designs_asked() {
    for (seed, radius, height, r, axis, position) in [
        (
            20790110,
            5.0,
            20.0,
            2.5,
            [0.0, -1.0, 0.0],
            [-2.5, -5.0, -3.75],
        ),
        (
            20829017,
            7.5,
            17.5,
            5.0,
            [0.0, 0.0, 1.0],
            [-13.75, 0.0, 5.0],
        ),
    ] {
        let k = 1.0;
        let tol = tolerance(k);
        let axis = Vec3::new(axis[0], axis[1], axis[2]);
        let origin = Vec3::new(position[0], position[1], position[2]);
        let across = if axis.z.abs() > 0.5 { Vec3::X } else { Vec3::Z };
        let frame = Frame::new(origin, axis, across).unwrap();
        let part = primitives::cylinder(&frame, radius, height).unwrap();
        let rims: Vec<FilletEdge> = part
            .edges
            .iter()
            .enumerate()
            .map(|(i, _)| FilletEdge {
                edge: EdgeId(i as u32),
                radius: r,
            })
            .collect();
        assert_eq!(rims.len(), 2);
        let made = fillet(&part, &rims, &tol).unwrap_or_else(|e| panic!("{seed}: {e}"));
        let (taken, area) = ring_of([radius, height], [-1.0, 0.0], [0.0, -1.0], r);
        held(
            &made,
            k,
            PI * radius * radius * height - 2.0 * taken,
            2.0 * PI * radius * height + 2.0 * PI * radius * radius + 2.0 * area,
            &format!("random design {seed}"),
        );
        assert_eq!(fillet_faces(&made).len(), 2, "{seed}");
        assert_eq!(made.body.faces.len(), 5, "{seed}");
    }
}

/// One rim of a rod at the scale 1000 with its tolerance (random design
/// 20803873: radius 2500, height 17500, rounded 1250, along y), and the
/// base of a cone at the scale 0.001 (20812629: radius 0.01, height
/// 0.015, rounded 0.005, along x: the ball's centre 0.00066 from the
/// axis) and at the scale 1 (20815259: radius 7.5, height 10, rounded
/// 2.5: the faces at 53.13°, the ball touches the base 5 from the rim,
/// so its centre is 2.5 from the axis, exactly as far as its radius).
#[test]
fn a_rods_rim_and_two_cones_bases_as_the_random_designs_asked() {
    // 20803873.
    let tol = Tolerance::new(1e-3, 1e-9).unwrap();
    let frame = Frame::new(Vec3::new(-5000.0, 5000.0, 0.0), Vec3::Y, Vec3::Z).unwrap();
    let (radius, height, r) = (2500.0, 17500.0, 1250.0);
    let part = primitives::cylinder(&frame, radius, height).unwrap();
    let rim = edge_at(&part, 1.0, [-5000.0, 5000.0 + height, radius]);
    let made = fillet(
        &part,
        &[FilletEdge {
            edge: rim,
            radius: r,
        }],
        &tol,
    )
    .unwrap_or_else(|e| panic!("20803873: {e}"));
    assert_eq!(check(&made.body, &tol), []);
    let (taken, area) = ring_of([radius, height], [-1.0, 0.0], [0.0, -1.0], r);
    let m = mass(&made.body);
    assert_close(
        m.volume,
        PI * radius * radius * height - taken,
        "20803873: volume",
    );
    assert_close(
        m.area,
        2.0 * PI * radius * height + 2.0 * PI * radius * radius + area,
        "20803873: area",
    );
    // The cones.
    for (seed, linear, radius, height, r, axis, position) in [
        (
            20812629,
            1e-9,
            0.01,
            0.015,
            0.005,
            Vec3::X,
            [0.005, 0.0, -0.0075],
        ),
        (20815259, 1e-6, 7.5, 10.0, 2.5, Vec3::Z, [0.0, -10.0, -2.5]),
    ] {
        let tol = Tolerance::new(linear, 1e-9).unwrap();
        let origin = Vec3::new(position[0], position[1], position[2]);
        let frame = Frame::new(origin, axis, Vec3::Y).unwrap();
        let part = primitives::cone(&frame, radius, height).unwrap();
        assert_eq!(part.edges.len(), 1, "{seed}");
        let made = fillet(
            &part,
            &[FilletEdge {
                edge: EdgeId(0),
                radius: r,
            }],
            &tol,
        )
        .unwrap_or_else(|e| panic!("{seed}: {e}"));
        assert_eq!(check(&made.body, &tol), [], "{seed}");
        let (taken, area) = ring_of([radius, 0.0], [-1.0, 0.0], [-radius, height], r);
        let m = mass(&made.body);
        let slant = radius.phypot(height);
        assert_close(
            m.volume,
            PI * radius * radius * height / 3.0 - taken,
            &format!("{seed}: volume"),
        );
        assert_close(
            m.area,
            PI * radius * radius + PI * radius * slant + area,
            &format!("{seed}: area"),
        );
        let [surface] = fillet_faces(&made)[..] else {
            panic!("{seed}: not one fillet face");
        };
        assert!(matches!(surface, Surface::Nurbs(_)), "{seed}");
        let (worst, seams) = crease(&made);
        assert_eq!(seams, 2, "{seed}");
        assert!(worst <= 1e-9, "{seed}: a crease of {worst}");
    }
}

/// Along an arc with ends: a quarter of a rod (the rod between two
/// planes through its axis), its rim rounded. The round ends in the flat
/// sides: a quarter of the whole rim, and the flat sides lose the two
/// corners between the round's section and the rod's (`r² (1 − π/4)`
/// each). Below half the rod's radius the tool runs on past the rim's
/// ends (every edge there is convex) and the sides cut the torus off, so
/// its measure is the quadrature of a trimmed face; from half the radius
/// on the tool ends in the sides' planes, which lie across the rim
/// (`square_end`), and the face is a whole patch.
#[test]
fn a_quarter_of_a_rods_rim_between_two_flat_sides() {
    for k in SCALES {
        let tol = tolerance(k);
        let part = rod(k, [0.0; 3], ROD.0, ROD.1);
        let keep = boxed(k, [0.0, 0.0, -1.0], [2.0, 2.0, 4.0]);
        let quarter = boolean(&part, &keep, BooleanOp::Intersect, &tol)
            .unwrap()
            .body;
        let c = std::f64::consts::FRAC_1_SQRT_2;
        for (r, twin) in [
            (0.4, false),
            (0.5, true),
            (0.6, true),
            (0.75, true),
            (0.9, true),
        ] {
            let what = format!("a quarter rod's rim rounded {r} at scale {k}");
            let edge = edge_at(&quarter, k, [c, c, ROD.1]);
            let made = fillet(
                &quarter,
                &[FilletEdge {
                    edge,
                    radius: r * k,
                }],
                &tol,
            )
            .unwrap_or_else(|e| panic!("{what}: {e}"));
            assert_eq!(check(&made.body, &tol), [], "{what}");
            let (volume, area) = domed_mass(r);
            let sides = 2.0 * ROD.0 * ROD.1 - 2.0 * r * r * (1.0 - PI / 4.0);
            let m = mass(&made.body);
            assert!(
                (m.volume - volume / 4.0 * k * k * k).abs() <= tol.linear * m.area,
                "{what}: volume {} against {}",
                m.volume,
                volume / 4.0 * k * k * k
            );
            // The area to the quadrature of a face trimmed across its
            // parameters: eight digits.
            let want = (area / 4.0 + sides) * k * k;
            assert!(
                (m.area - want).abs() <= 1e-8 * want,
                "{what}: area {} against {want}",
                m.area
            );
            let [surface] = fillet_faces(&made)[..] else {
                panic!("{what}: not one fillet face");
            };
            assert_eq!(matches!(surface, Surface::Nurbs(_)), twin, "{what}");
            // Tangent to the wall and to the flat end; the flat sides cut
            // it square.
            let (worst, seams) = crease_where(&made, &|surface| match surface {
                Surface::Cylinder(_) => true,
                Surface::Plane(plane) => plane.frame().z().cross(Vec3::Z).length() < 1e-9,
                _ => false,
            });
            assert_eq!(seams, 2, "{what}");
            assert!(worst <= 1e-9, "{what}: a crease of {worst}");
        }
    }
}

/// A chain of straight edges and arcs: the rim of the top of a stadium
/// (a block between two half rods of radius 1), rounded past half the
/// rods' radius. The straight rounds are cylinders, the rounds along the
/// arcs pieces of the ball's torus about each rod's axis, and they go on
/// in each other; together the arcs are one whole rim of a rod.
#[test]
fn the_rim_of_a_stadium_as_a_chain_of_lines_and_arcs() {
    for k in SCALES {
        let tol = tolerance(k);
        let slab = boxed(k, [0.0; 3], [2.0, 2.0, 1.0]);
        let left = rod(k, [0.0, 1.0, 0.0], 1.0, 1.0);
        let right = rod(k, [2.0, 1.0, 0.0], 1.0, 1.0);
        let one = boolean(&slab, &left, BooleanOp::Union, &tol).unwrap().body;
        let stadium = boolean(&one, &right, BooleanOp::Union, &tol).unwrap().body;
        let before = mass(&stadium);
        assert_close(before.volume, (4.0 + PI) * k * k * k, "the stadium");
        for r in [0.5, 0.6, 0.9] {
            let what = format!("a stadium's rim rounded {r} at scale {k}");
            let rim = top_rim(&stadium, k, [1.0, 0.0, 1.0], [1.0, 1.0, 1.0], r);
            let made = fillet(&stadium, &rim, &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
            let (taken, area) = ring_of([1.0, 1.0], [-1.0, 0.0], [0.0, -1.0], r);
            held(
                &made,
                k,
                4.0 + PI - (1.0 - PI / 4.0) * r * r * 4.0 - taken,
                before.area / (k * k) + (PI * r / 2.0 - 2.0 * r) * 4.0 + area,
                &what,
            );
            let surfaces = fillet_faces(&made);
            assert_eq!(surfaces.len(), rim.len(), "{what}");
            assert!(
                surfaces
                    .iter()
                    .all(|s| matches!(s, Surface::Nurbs(_) | Surface::Cylinder(_))),
                "{what}"
            );
        }
    }
}

/// An open chain: a tongue (a block with one end a half rod), the rim of
/// its top along the two sides and round the end, which ends square in
/// the flat end at both ends. Half a rim of a rod and two straight rounds
/// of length 2; the flat end loses the two corners between the round's
/// section and the block's. The rounds are tangent to the top, to the
/// two long sides and to the rod's wall (six seams); in the flat end,
/// across x, they end square, which is no seam of tangency.
#[test]
fn the_rim_of_a_tongue_as_an_open_chain() {
    for k in SCALES {
        let tol = tolerance(k);
        let slab = boxed(k, [0.0; 3], [2.0, 2.0, 1.0]);
        let end = rod(k, [0.0, 1.0, 0.0], 1.0, 1.0);
        let tongue = boolean(&slab, &end, BooleanOp::Union, &tol).unwrap().body;
        let before = mass(&tongue);
        for r in [0.4, 0.6, 0.9] {
            let what = format!("a tongue's rim rounded {r} at scale {k}");
            let rim = top_rim(&tongue, k, [1.0, 0.0, 1.0], [1.0, 1.0, 1.0], r);
            assert_eq!(rim.len(), 3, "{what}: two lines and an arc");
            let made = fillet(&tongue, &rim, &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
            let (taken, area) = ring_of([1.0, 1.0], [-1.0, 0.0], [0.0, -1.0], r);
            let seams = held_beside(
                &made,
                k,
                before.volume / (k * k * k) - (1.0 - PI / 4.0) * r * r * 4.0 - taken / 2.0,
                before.area / (k * k) + (PI * r / 2.0 - 2.0 * r) * 4.0 + area / 2.0
                    - 2.0 * r * r * (1.0 - PI / 4.0),
                &what,
                &|surface| match surface {
                    Surface::Plane(plane) => plane.frame().z().cross(Vec3::X).length() > 0.5,
                    _ => true,
                },
            );
            // Six seams, or more where a border is in two edges.
            assert!(seams >= 6, "{what}: {seams} seams");
        }
    }
}

/// A box rounded 2 and then, on top, with nearly as much: 1.8, 1.9, 1.95
/// and 1.99, where the ball's centre runs 0.2 down to 0.01 from each
/// round's axis, at three scales, as it lies and turned. Each is built
/// right (the closed form, the checker clean, measured) or refused, by
/// the boolean (at the edge of tolerance, where the arcs' borders end on
/// the smooth edges between the rounds and the flat sides) or because
/// the body could not be measured: never handed on wrong. Owed in
/// docs/design/blends.md; how many build is held to a floor of two
/// thirds, 16 of the 24 (18 were built on 2026-12-03: all but 1.99
/// turned at the scales 1e-3 and 1e6, and 4 of 8 at the scale 1).
#[test]
fn a_box_rounded_in_two_steps_nearly_as_much_on_top_is_built_or_refused() {
    let round = 2.0;
    let straight = 2.0 * (SIZE[0] + SIZE[1] - 4.0 * round);
    let (mut built, mut asked) = (0, 0);
    for k in SCALES {
        let tol = tolerance(k);
        let first = rounded_upright(k, round);
        let before = mass(&first);
        let turned = first.transformed(&turn()).unwrap();
        for r in [1.8, 1.9, 1.95, 1.99] {
            let rim = top_rim(&first, k, [5.0, 0.0, 6.0], [5.0, 4.0, 6.0], r);
            for (body, frame) in [(&first, "as it lies"), (&turned, "turned")] {
                let what = format!("the top rim rounded {r} at scale {k}, {frame}");
                asked += 1;
                match fillet(body, &rim, &tol) {
                    Ok(made) => {
                        built += 1;
                        let (taken, area) = ring_of([round, SIZE[2]], [-1.0, 0.0], [0.0, -1.0], r);
                        held(
                            &made,
                            k,
                            before.volume / (k * k * k)
                                - (1.0 - PI / 4.0) * r * r * straight
                                - taken,
                            before.area / (k * k) + (PI * r / 2.0 - 2.0 * r) * straight + area,
                            &what,
                        );
                    }
                    Err(KernelError::FilletBoolean { .. }) => {}
                    Err(KernelError::Fillet { reason, .. }) => {
                        assert!(reason.contains("cannot be measured"), "{what}: {reason}");
                    }
                    Err(other) => panic!("{what}: {other}"),
                }
            }
        }
    }
    println!("{built} of {asked} built");
    assert!(built >= 16, "{built} of {asked} built");
}

/// What comes after a domed pin (a rod's rim rounded 0.75) builds on it.
/// Booleans: a rod across the round and a rod about the axis through it,
/// united, subtracted and intersected, whose volumes hold the identities
/// `|A ∪ B| = |A| + |B| − |A ∩ B|` and `|A − B| = |A| − |A ∩ B|`; a block
/// through the dome whose two sides add up.
#[test]
fn booleans_after_a_domed_pin_add_up() {
    for k in SCALES {
        let tol = tolerance(k);
        let domed = domed(k, 0.75, None).unwrap().body;
        let (volume, _) = domed_mass(0.75);
        let volume = volume * k * k * k;
        for (what, tool) in [
            ("a rod across the round", rod(k, [0.6, 0.0, 2.0], 0.2, 2.0)),
            (
                "a rod about the axis through the round",
                rod(k, [0.0, 0.0, 2.0], 0.6, 2.0),
            ),
            (
                "a block through the dome",
                boxed(k, [0.3, -2.0, 2.0], [2.0, 2.0, 4.0]),
            ),
        ] {
            let what = format!("{what} at scale {k}");
            let other = mass(&tool).volume;
            let [united, cut, common] =
                [BooleanOp::Union, BooleanOp::Subtract, BooleanOp::Intersect].map(|op| {
                    let made = boolean(&domed, &tool, op, &tol)
                        .unwrap_or_else(|e| panic!("{what}, {op:?}: {e}"));
                    assert_eq!(check(&made.body, &tol), [], "{what}, {op:?}");
                    mass(&made.body).volume
                });
            let slack = 1e-8 * volume;
            assert!(
                (united - (volume + other - common)).abs() <= slack,
                "{what}: the union {united} against {}",
                volume + other - common
            );
            assert!(
                (cut - (volume - common)).abs() <= slack,
                "{what}: the difference {cut} against {}",
                volume - common
            );
        }
    }
}

/// The mesh of a domed pin is one closed manifold whose volume is the
/// pin's to the chord's bound (the area times the chordal tolerance),
/// at three chords.
#[test]
fn the_mesh_of_a_domed_pin_is_closed() {
    use craft3d_tess::{TessParams, tessellate_body};
    for k in SCALES {
        for r in [0.5, 0.75, 0.99] {
            let domed = domed(k, r, None).unwrap().body;
            let (volume, area) = domed_mass(r);
            for chord in [1e-1, 1e-2, 1e-3] {
                let what = format!("the pin rounded {r} at scale {k}, chord {chord}");
                let params = TessParams {
                    chordal_tolerance: chord * k,
                    ..TessParams::default()
                };
                let mesh =
                    tessellate_body(&domed, &params).unwrap_or_else(|e| panic!("{what}: {e}"));
                let welded = mesh.weld().unwrap();
                assert!(welded.is_closed(), "{what}: the mesh is open");
                let off = (welded.volume() - volume * k * k * k).abs();
                assert!(
                    off <= area * k * k * chord * k,
                    "{what}: the mesh's volume is {off:e} off"
                );
            }
        }
    }
}

/// Shelled open at its bottom, the hollow of a domed pin is the pin less
/// the wall all round, its round the ball's radius less the wall about
/// the same centres (the offset of a fillet is the fillet between the
/// offset faces): within the tolerance times the area of the closed
/// form. And the three faces moved out and in together.
#[test]
fn a_domed_pin_is_shelled_and_its_faces_moved() {
    use craft3d_kernel::offset_face::{FaceOffset, offset_faces};
    use craft3d_kernel::shell::shell;
    let pin = |radius: f64, height: f64, r: f64| {
        let (taken, _) = ring_of([radius, height], [-1.0, 0.0], [0.0, -1.0], r);
        PI * radius * radius * height - taken
    };
    for k in SCALES {
        let tol = tolerance(k);
        let r = 0.75;
        let domed = domed(k, r, None).unwrap().body;
        let bottom = plane_at(&domed, k, [0.0, 0.0, 0.0]);
        for t in [0.1, 0.3] {
            let what = format!("the pin shelled {t} at scale {k}");
            let made =
                shell(&domed, t * k, &[bottom], &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
            assert_eq!(check(&made.body, &tol), [], "{what}");
            let m = mass(&made.body);
            let want = (pin(ROD.0, ROD.1, r) - pin(ROD.0 - t, ROD.1 - t, r - t)) * k * k * k;
            assert!(
                (m.volume - want).abs() <= tol.linear * m.area,
                "{what}: {} against {want}",
                m.volume
            );
        }
        // The top, the round and the wall moved together by d: the pin
        // of radius 1 + d and height 3 + d rounded 0.75 + d.
        let faces: Vec<FaceId> = (0..domed.faces.len())
            .map(|i| FaceId(i as u32))
            .filter(|f| *f != bottom)
            .collect();
        for d in [0.1, -0.1] {
            let what = format!("the pin's faces moved {d} at scale {k}");
            let offsets: Vec<FaceOffset> = faces
                .iter()
                .map(|face| FaceOffset {
                    face: *face,
                    distance: d * k,
                })
                .collect();
            let made =
                offset_faces(&domed, &offsets, &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
            assert_eq!(check(&made.body, &tol), [], "{what}");
            let m = mass(&made.body);
            let want = pin(ROD.0 + d, ROD.1 + d, r + d) * k * k * k;
            assert!(
                (m.volume - want).abs() <= tol.linear * m.area,
                "{what}: {} against {want}",
                m.volume
            );
        }
        // The flat alone, or the round alone: the round is tangent to
        // what stays, so it would have to be made anew; refused in words
        // that say so.
        let top = plane_at(&domed, k, [0.0, 0.0, ROD.1]);
        let alone = offset_faces(
            &domed,
            &[FaceOffset {
                face: top,
                distance: 0.1 * k,
            }],
            &tol,
        );
        let said = alone.err().map(|e| e.to_string()).unwrap_or_default();
        assert!(
            said.contains(
                "a freeform face next to a face that moves cannot be continued past its edge"
            ),
            "the flat alone at scale {k}: {said}"
        );
    }
}

/// The same request twice gives the same body, bit for bit.
#[test]
fn the_same_round_twice_is_the_same_body() {
    for r in [0.5, 0.75] {
        let (a, b) = (domed(1.0, r, None).unwrap(), domed(1.0, r, None).unwrap());
        assert!(a.body == b.body, "{r}");
    }
}

/// The largest radius whose border on the flat across a rim of radius
/// `rim` keeps clear of the axis, at scale 1 (the tolerance 1e-6): the
/// border is a circle `rim − r` from the axis, and the ball stands
/// `(rim − r)² / 2r` off the flat on the axis; where that is within
/// sixteen times the tolerance no such fillet is built. The smaller root
/// of `(rim − r)² = 32 r tol`.
fn clear_of_axis(rim: f64) -> f64 {
    let q = 32.0 * 1e-6;
    (2.0 * rim + q - (q * (4.0 * rim + q)).sqrt()) / 2.0
}

/// What is refused, in words that are true. A round so near the rod's
/// own radius that the flat it leaves lies within sixteen times the
/// tolerance of the ball: not built, with the radius up to which the
/// border is clear
/// (which builds) and the rod's own radius. The rod's own radius builds
/// (since 2026-12-14: the flat end goes, a half ball); more is too large,
/// with the rod's own radius as what fits.
#[test]
fn a_round_too_near_the_axis_or_past_it_is_refused_with_what_fits() {
    for k in SCALES {
        let limit = clear_of_axis(ROD.0);
        for r in [0.9995, 0.99999] {
            match domed(k, r, None) {
                Err(
                    error @ KernelError::FilletNearAxis {
                        radius, below, own, ..
                    },
                ) => {
                    assert_close(radius, r * k, "radius");
                    assert_close(below, limit * k, "below");
                    assert_close(own, ROD.0 * k, "own");
                    let text = error.to_string();
                    assert!(text.contains("so close round the rim's axis"), "{text}");
                }
                other => panic!("{r} at scale {k}: expected the refusal, got {other:?}"),
            }
        }
        // Just clear of it: built, to the closed form.
        let r = limit - 1e-6;
        let what = format!("the largest round, {r}, at scale {k}");
        let made = domed(k, r, None).unwrap_or_else(|e| panic!("{what}: {e}"));
        let (volume, area) = domed_mass(r);
        held(&made, k, volume, area, &what);
        // The rod's own radius: the ball's centre on the axis, the flat
        // end used up into the one point where the ball touches it, and
        // the rod ends in a half ball, `π (3 − 1) + 2π/3` (Pappus,
        // `domed_mass`, gives the same). An expectation changed on
        // 2026-12-14: until then too large with `limit` as what fits, a
        // refusal of a body that exists (the end used up exactly,
        // `docs/design/blends.md` › *Faces the tools use up exactly*).
        let what = format!("the rod's own radius at scale {k}");
        let made = domed(k, ROD.0, None).unwrap_or_else(|e| panic!("{what}: {e}"));
        let (volume, area) = domed_mass(ROD.0);
        assert_close(volume, 8.0 * PI / 3.0, "the half ball by hand");
        held(&made, k, volume, area, &what);
        assert_eq!(made.body.faces.len(), 3, "{what}");
        // Past it, two tolerances and more: too large, with the rod's own
        // radius, which builds, as what fits (until 2026-12-14 `limit`).
        for r in [ROD.0 + 2e-6, 1.2, 2.5] {
            match domed(k, r, None) {
                Err(KernelError::FilletTooLarge {
                    radius, largest, ..
                }) => {
                    assert_close(radius, r * k, "radius");
                    assert_close(largest, ROD.0 * k, "largest");
                }
                other => panic!("{r} at scale {k}: expected too large, got {other:?}"),
            }
        }
    }
}

/// A blend along a rim whose section reaches past the rim's axis (a
/// fillet's ball twice the rod's radius, a chamfer's cut twice as far as
/// the axis) is refused in its own words. Until 2026-12-03 the tool's
/// `revolve` said it, as a profile that crosses the axis of revolution
/// (eight of the random designs, 20805194 and 20794433 among them, once
/// a fillet before it was built instead of refused). On a rod so small
/// that no smaller size is tried (its radius a hundred tolerances: a
/// quarter of the size asked is below what the search for what fits
/// builds), so that the refusal of the size asked is what is said. The
/// fillet's words name the rod's own radius as what fits, which puts the
/// ball's centre on the axis, and that radius builds: the rod ends in a
/// half ball (`π R² H − π R³/3`, the area `π R² + 2π R (H − R) + 2π R²`).
/// An expectation changed on 2026-12-14: until then the words were "the
/// radius is too large for this rim: a ball of it that touches one of the
/// two faces would lie past the rim's axis and not touch the other", with
/// no radius that fits, because the rod's own radius was refused too (the
/// end used up exactly, `docs/design/blends.md` › *Faces the tools use up
/// exactly*); the fact is that the radius named builds, held here to the
/// half ball's closed form at each scale.
#[test]
fn a_blend_past_the_rims_axis_is_refused_in_its_own_words() {
    let (radius, height) = (1e-4, 1e-3);
    let half_ball = (
        PI * radius * radius * height - PI * radius * radius * radius / 3.0,
        PI * radius * radius + 2.0 * PI * radius * (height - radius) + 2.0 * PI * radius * radius,
    );
    for k in [1.0, 1e3, 1e6] {
        let tol = tolerance(k);
        let part = rod(k, [0.0; 3], radius, height);
        let edge = edge_at(&part, k, [-1e-4, 0.0, 1e-3]);
        let top = plane_at(&part, k, [0.0, 0.0, 1e-3]);
        let size = 2e-4 * k;
        let round = fillet(&part, &[FilletEdge { edge, radius: size }], &tol)
            .expect_err("a ball twice the rod's radius");
        let KernelError::FilletTooLarge {
            radius: asked,
            largest,
            shown: craft3d_kernel::Shown::Itself,
            ..
        } = round
        else {
            panic!("at scale {k}: {round:?}");
        };
        assert_close(asked, size, "the radius asked");
        assert_close(largest, radius * k, "the rod's own radius");
        let what = format!("the radius said to fit, {largest}, at scale {k}");
        let made = fillet(
            &part,
            &[FilletEdge {
                edge,
                radius: largest,
            }],
            &tol,
        )
        .unwrap_or_else(|e| panic!("{what}: {e}"));
        held(&made, k, half_ball.0, half_ball.1, &what);
        let cut = chamfer(
            &part,
            &[ChamferEdge {
                edge,
                first: top,
                size: ChamferSize::Distances {
                    first: size,
                    second: size,
                },
            }],
            &tol,
        )
        .expect_err("a cut twice as far as the axis");
        for (said, words) in [
            (
                round.to_string(),
                format!(
                    "with a radius of {size} the ball's centre would pass the edge's axis; the largest radius that fits is {}, which puts it on that axis",
                    craft3d_kernel::short_number(largest)
                ),
            ),
            (
                cut.to_string(),
                "the distance is too large for this rim: the chamfer's cut would pass the rim's axis"
                    .to_string(),
            ),
        ] {
            assert!(said.contains(&words), "at scale {k}: {said}");
            assert!(!said.contains("revolution"), "at scale {k}: {said}");
            assert!(!said.contains("profile"), "at scale {k}: {said}");
        }
    }
}

/// A chain with more than one radius in it (the kernel's `fillet` takes a
/// radius an edge; `feature.fillet` gives a feature one): the box rounded
/// 2 upright, the rim of its top with its arcs rounded 1.5 (faces on tori
/// that reach their axes) and its lines 1.4, the other way round, the
/// lines a little off the arcs (half a tolerance, and a thousandth), and
/// three radii. Fillets of two radii do not continue each other in one
/// section: their tools are not joined (`join::joints`), and where tools
/// cannot be made one they go one by one. On 2026-12-04 the review found
/// the first two refused as *"internal error (a bug in 3DCraft …): the
/// fillet lost track of an entity"* at three scales: joined whatever
/// their radii, and nothing to fall back on where the join itself failed.
/// Each is built (a valid solid whose volume lies between what the
/// smallest and the largest of its radii would take all round, by
/// Pappus) or refused in a blend's own words.
#[test]
fn a_chain_of_more_than_one_radius_is_built_or_refused_in_a_blends_words() {
    let round = 2.0;
    let straight = 2.0 * (SIZE[0] + SIZE[1] - 4.0 * round);
    for k in SCALES {
        let tol = tolerance(k);
        let first = rounded_upright(k, round);
        let before = mass(&first);
        let chain = top_rim(&first, k, [5.0, 0.0, 6.0], [5.0, 4.0, 6.0], 1.0);
        assert_eq!(chain.len(), 8, "four lines and four arcs");
        // What one radius all round leaves, by Pappus (as the test of one
        // radius has it).
        let left = |r: f64| {
            let (taken, _) = ring_of([round, SIZE[2]], [-1.0, 0.0], [0.0, -1.0], r);
            (before.volume / (k * k * k) - (1.0 - PI / 4.0) * r * r * straight - taken) * k * k * k
        };
        let near = 0.5 * tol.linear / k;
        for (name, arcs, lines) in [
            ("arcs 1.5, lines 1.4", 1.5, [1.4, 1.4]),
            ("arcs 1.4, lines 1.5", 1.4, [1.5, 1.5]),
            (
                "arcs 1.5, lines half a tolerance more",
                1.5,
                [1.5 + near, 1.5 + near],
            ),
            ("arcs 1.5, lines a thousandth less", 1.5, [1.499, 1.499]),
            ("arcs 1.5, lines 1.4 and 1.3", 1.5, [1.4, 1.3]),
        ] {
            let what = format!("{name}, at scale {k}");
            let mut straight_ones = 0;
            let request: Vec<FilletEdge> = chain
                .iter()
                .map(|e| {
                    let on_arc = matches!(first.edges[e.edge.0 as usize].curve, Curve3::Circle(_));
                    let radius = if on_arc {
                        arcs
                    } else {
                        straight_ones += 1;
                        lines[straight_ones % 2]
                    };
                    FilletEdge {
                        edge: e.edge,
                        radius: radius * k,
                    }
                })
                .collect();
            match fillet(&first, &request, &tol) {
                Ok(made) => {
                    assert_eq!(check(&made.body, &tol), [], "{what}");
                    let m = mass(&made.body);
                    let smallest = arcs.min(lines[0]).min(lines[1]);
                    let largest = arcs.max(lines[0]).max(lines[1]);
                    let slack = tol.linear * m.area;
                    assert!(
                        m.volume <= left(smallest) + slack && m.volume >= left(largest) - slack,
                        "{what}: {} is not between {} and {}",
                        m.volume,
                        left(largest),
                        left(smallest)
                    );
                    println!("{what}: built, {}", m.volume);
                }
                Err(error) => {
                    let said = error.to_string();
                    for words in ["internal error", "a bug in 3DCraft", "lost track"] {
                        assert!(!said.contains(words), "{what}: {said}");
                    }
                    assert!(
                        said.contains("fillet"),
                        "{what}: not a fillet's refusal: {said}"
                    );
                    println!("{what}: refused: {said}");
                }
            }
        }
    }
}

/// Radii that differ in their last digits are one radius for a chain
/// (`join::one_radius`: within a hundredth of the document's tolerance):
/// the box rounded 2 upright, the rim of its top with its arcs rounded
/// 1.5 and its lines 1.5 (1 + 1e-13) and 1.5 (1 + 1e-11), two
/// computations of one size, which the kernel's `fillet` can be given
/// (it takes a radius an edge). Built to the closed form of one radius
/// at 1e-3 and at 1e6, as before a chain asked for one radius: on
/// 2026-12-04, for a day, radii had to be the same number to 1e-12 of
/// it, and the second was refused (*"tangent or nearly coincident over
/// too large an area"*, the review's second round). At the scale 1 the
/// boolean refused both before that day too, joined as they were
/// (*"two points closer together than the tolerance can tell apart"*,
/// the review's Check 47253788082 on the head before, and the same
/// words now: owed, docs/design/blends.md): there each is built right
/// or refused in a fillet's own words, and which is printed.
#[test]
fn radii_that_differ_in_their_last_digits_are_one_radius_for_a_chain() {
    let round = 2.0;
    let straight = 2.0 * (SIZE[0] + SIZE[1] - 4.0 * round);
    let r = 1.5;
    let (taken, area) = ring_of([round, SIZE[2]], [-1.0, 0.0], [0.0, -1.0], r);
    for k in SCALES {
        let tol = tolerance(k);
        let first = rounded_upright(k, round);
        let before = mass(&first);
        let chain = top_rim(&first, k, [5.0, 0.0, 6.0], [5.0, 4.0, 6.0], r);
        assert_eq!(chain.len(), 8, "four lines and four arcs");
        for apart in [1e-13, 1e-11] {
            let what = format!("arcs 1.5, lines 1.5 (1 + {apart}), at scale {k}");
            let request: Vec<FilletEdge> = chain
                .iter()
                .map(|e| {
                    let on_arc = matches!(first.edges[e.edge.0 as usize].curve, Curve3::Circle(_));
                    FilletEdge {
                        edge: e.edge,
                        radius: if on_arc { r } else { r * (1.0 + apart) } * k,
                    }
                })
                .collect();
            assert!(
                request.iter().any(|e| e.radius != r * k),
                "{what}: the radii are two numbers"
            );
            match fillet(&first, &request, &tol) {
                Ok(made) => {
                    held(
                        &made,
                        k,
                        before.volume / (k * k * k) - (1.0 - PI / 4.0) * r * r * straight - taken,
                        before.area / (k * k) + (PI * r / 2.0 - 2.0 * r) * straight + area,
                        &what,
                    );
                    assert_eq!(fillet_faces(&made).len(), 8, "{what}");
                    println!("{what}: built");
                }
                Err(error) => {
                    let said = error.to_string();
                    assert!(k == 1.0, "{what}: built before, refused: {said}");
                    for words in ["internal error", "a bug in 3DCraft", "lost track"] {
                        assert!(!said.contains(words), "{what}: {said}");
                    }
                    assert!(
                        said.contains("fillet"),
                        "{what}: not a fillet's refusal: {said}"
                    );
                    println!("{what}: refused: {said}");
                }
            }
        }
    }
}

/// The work a fillet asks for (`craft3d_geom::allowance::asked`, the
/// ledger) is the same to the unit whatever ran before it in the
/// process: each request three times in a row, as it comes, again with
/// the caches warm, and after the caches of intersections, projections
/// and meshes are let go. The search for what fits is bounded on that
/// number (`fit::SEARCH_WORK`), so a search stops at the same build in
/// every run. Its bound read the count (`allowance::spent`) for a day,
/// which is not the same: the review of 2026-12-04 measured the rod's
/// rim at 1.2 (refused after a search) at 601 693 units counted the
/// first time and 364 102 after, with 1 786 489 asked each time (the
/// same numbers here, Check 47270161519). A horn and a spindle that are
/// built, a refusal with its search, and a box's edge.
#[test]
fn the_work_a_fillet_asks_for_is_the_same_cold_and_warm() {
    let k = 1.0;
    let tol = tolerance(k);
    let horn = rod(k, [0.0; 3], 2.5, 2.5);
    let pin = rod(k, [0.0; 3], 1.0, 3.0);
    let block = boxed(k, [0.0; 3], [4.0, 3.0, 2.0]);
    let on_horn = edge_at(&horn, k, [-2.5, 0.0, 2.5]);
    let on_pin = edge_at(&pin, k, [-1.0, 0.0, 3.0]);
    let on_block = edge_at(&block, k, [2.0, 0.0, 2.0]);
    let cases = [
        ("a rod of 2.5, its rim rounded 1.25", &horn, on_horn, 1.25),
        ("a rod of 1, its rim rounded 0.75", &pin, on_pin, 0.75),
        ("a rod of 1, its rim rounded 1.2", &pin, on_pin, 1.2),
        ("a box's edge rounded 0.5", &block, on_block, 0.5),
    ];
    for (name, part, edge, radius) in cases {
        let mut first: Option<(u64, String)> = None;
        for pass in ["as it comes", "warm", "forgotten"] {
            if pass == "forgotten" {
                craft3d_geom::intersect::forget_kept();
                craft3d_geom::forget_projections();
                craft3d_tess::forget_kept_meshes();
            }
            let before = craft3d_geom::allowance::asked();
            let made = fillet(part, &[FilletEdge { edge, radius }], &tol);
            let asked = craft3d_geom::allowance::asked() - before;
            let said = match &made {
                Ok(m) => format!("{m:?}"),
                Err(e) => e.to_string(),
            };
            // The rim at 1.2 is the refusal with a search.
            assert_eq!(
                said.contains("too large"),
                radius == 1.2,
                "{name}, {pass}: {}",
                said.chars().take(200).collect::<String>()
            );
            assert!(asked > 0, "{name}, {pass}: nothing asked");
            match &first {
                None => first = Some((asked, said)),
                Some((work, text)) => {
                    assert_eq!(asked, *work, "{name}, {pass}: the work asked for");
                    assert!(said == *text, "{name}, {pass}: not what was made before");
                }
            }
        }
    }
}
