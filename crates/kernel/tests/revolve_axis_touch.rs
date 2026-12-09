//! A circle that touches the axis, and an arc that reaches it between its
//! ends, turned through part of a turn (2026-12-07): made of the curve's
//! two halves either side of the touch (`kernel::revolve`,
//! `Builder::split_at_axis`). Held to Pappus (the profile's area times the
//! way its centroid goes round, its boundary's length times the way the
//! boundary's centroid goes round, and the two caps), at three scales, on
//! a turned sketch plane and about a slanted axis, from either side of it;
//! the names of the halves; the mesh closed and manifold; the deep check's
//! look for places where the body passes through or touches itself; a
//! curve within the tolerance of touching on either side; and the full
//! turn still refused in the same words.

// Test code: a failure in a helper is a failed test.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_math::Portable;
mod common;
mod revolve_support;

use common::{P, arc, circle, frames, line, rectangle};
use craft3d_geom::Surface;
use craft3d_kernel::KernelError;
use craft3d_kernel::extrude::{OpResult, Origin, Role};
use craft3d_kernel::profile::SketchCurve;
use craft3d_math::{Frame, Tolerance, Vec3};
use craft3d_tess::{SelfCheckParams, TessParams, body_self_intersections, tessellate_body};
use craft3d_topo::{check, mass_properties};
use revolve_support::{Axis, assert_pappus, build, close, lathe, lathe_polygon, pappus, tolerance};
use std::collections::BTreeMap;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// What a full turn of a circle that touches the axis is refused with
/// (`Builder::part`), as before this change.
const CIRCLE_WORDS: &str = "the circle touches the axis, where the surface it sweeps would pinch into a point; keep it clear of the axis";

/// Partial turns: 30°, a quarter, a half, 359°, three quarters from a
/// negative angle, and nearly a whole turn across angle 0.
const PARTIAL: [(f64, f64); 6] = [
    (0.0, PI / 6.0),
    (0.0, FRAC_PI_2),
    (0.0, PI),
    (0.0, TAU * 359.0 / 360.0),
    (-0.7, -0.7 + 1.5 * PI),
    (-3.0, 3.1),
];

/// A slanted axis that does not pass through the sketch's origin, and the
/// sketch's own y axis.
fn axes(k: f64) -> [Axis; 2] {
    [
        Axis {
            point: [-2.0 * k, 0.5 * k],
            direction: [-1.0, 0.4],
        },
        Axis {
            point: [0.0, 0.0],
            direction: [0.0, 1.0],
        },
    ]
}

/// An arc counter-clockwise about `centre` from `a` to `b` as seen in the
/// axis's own terms (rho across, h along), as `revolve_shapes.rs` draws it.
fn lathe_arc(
    id: u64,
    axis: Axis,
    side: f64,
    centre: (f64, f64),
    a: (f64, f64),
    b: (f64, f64),
) -> SketchCurve {
    let p = |q: (f64, f64)| lathe(axis, side, q.0, q.1);
    if side < 0.0 {
        arc(id, p(centre), p(a), p(b))
    } else {
        arc(id, p(centre), p(b), p(a))
    }
}

/// The half disc of radius 2 about (2 + `off`, 1) in the axis's terms,
/// on the axis's side of its diameter: the arc (id 5) from (2, 3) through
/// the point nearest the axis to (2, −1), and the diameter (id 6). Its
/// area and centroid. `off` 0: the arc touches the axis between its ends.
fn half_disc(axis: Axis, side: f64, k: f64, off: f64) -> (Vec<SketchCurve>, (f64, P)) {
    let c = 2.0 * k + off;
    let curves = vec![
        lathe_arc(5, axis, side, (c, k), (c, 3.0 * k), (c, -k)),
        line(6, lathe(axis, side, c, -k), lathe(axis, side, c, 3.0 * k)),
    ];
    let area = 2.0 * PI * k * k;
    let rho = c - 8.0 * k / (3.0 * PI);
    (curves, (area, lathe(axis, side, rho, k)))
}

/// The unit vectors of the turn in space: along the axis, towards the
/// profile where the turn starts at angle 0, and the way that point moves.
fn turn_frame(plane: &Frame, axis: Axis, side: f64) -> (Vec3, Vec3, Vec3, Vec3) {
    let length = axis.direction[0].phypot(axis.direction[1]);
    let d = [axis.direction[0] / length, axis.direction[1] / length];
    let along = plane.vector(d[0], d[1], 0.0);
    let towards = plane.vector(-d[1] * side, d[0] * side, 0.0);
    let origin = plane.point(axis.point[0], axis.point[1], 0.0);
    (origin, along, towards, along.cross(towards))
}

/// Every control point of every freeform face lies in the wedge the turn
/// from `from` to `to` sweeps (at most half a turn, so the wedge is convex
/// and holds the faces): no face reaches across the axis, not even by
/// less than the tolerance. A point on the axis is in every wedge.
fn faces_in_the_wedge(
    result: &OpResult,
    plane: &Frame,
    axis: Axis,
    side: f64,
    (from, to): (f64, f64),
    k: f64,
    what: &str,
) {
    assert!(
        to - from <= PI + 1e-12,
        "{what}: a wedge of at most half a turn"
    );
    let (origin, along, towards, onward) = turn_frame(plane, axis, side);
    // The way a point at angle `a` moves: square to the half-plane there,
    // into the wedge at its start and out of it at its end.
    let moving = |a: f64| onward * a.pcos() - towards * a.psin();
    let (into, out_of) = (moving(from), moving(to));
    for face in &result.body.faces {
        let Surface::Nurbs(surface) = &face.surface else {
            continue;
        };
        for &p in surface.control_points() {
            let v = p - origin;
            let radial = v - along * v.dot(along);
            // How far the point lies outside either half-plane that bounds
            // the wedge, in lengths: a point on the axis lies on both.
            // Rounding of coordinates a few k from the origin is far
            // below 1e-12 k; a face across the axis by a tenth of the
            // tolerance (1e-7 k) is far above.
            let outside = (-radial.dot(into)).max(radial.dot(out_of));
            assert!(
                outside <= 1e-12 * k,
                "{what}: a control point at {} from the axis lies {outside} outside the wedge {from}..{to}",
                radial.length()
            );
        }
    }
}

/// The body meshed: closed, every vertex one fan of triangles (manifold),
/// its volume that of the body within the chord's reach.
fn meshes_closed_and_manifold(result: &OpResult, k: f64, what: &str) {
    let chord = 0.01 * k;
    let params = TessParams {
        chordal_tolerance: chord,
        ..TessParams::default()
    };
    let mesh = tessellate_body(&result.body, &params).unwrap_or_else(|e| panic!("{what}: {e}"));
    let welded = mesh.weld().unwrap();
    assert!(welded.is_closed(), "{what}: the mesh is not closed");
    // Around each vertex the triangles' far edges form one cycle.
    let mut around: BTreeMap<u32, BTreeMap<u32, u32>> = BTreeMap::new();
    for &[a, b, c] in &welded.triangles {
        for (v, x, y) in [(a, b, c), (b, c, a), (c, a, b)] {
            around.entry(v).or_default().insert(x, y);
        }
    }
    for (v, next) in &around {
        let Some((&first, _)) = next.iter().next() else {
            continue;
        };
        let (mut at, mut steps) = (first, 0);
        loop {
            at = next[&at];
            steps += 1;
            if at == first {
                break;
            }
            assert!(steps <= next.len(), "{what}: vertex {v} is not one fan");
        }
        assert_eq!(steps, next.len(), "{what}: vertex {v} is not one fan");
    }
    let mass = mass_properties(&result.body).unwrap_or_else(|e| panic!("{what}: {e}"));
    assert!(
        (welded.volume() - mass.volume).abs() <= mass.area * chord,
        "{what}: mesh volume {} vs {}",
        welded.volume(),
        mass.volume
    );
}

/// The deep check's look: nothing passes through or touches itself.
fn clean_to_the_deep_check(result: &OpResult, tol: &Tolerance, what: &str) {
    let found = body_self_intersections(&result.body, &SelfCheckParams::new(tol.linear))
        .unwrap_or_else(|e| panic!("{what}: {e}"));
    assert!(found.is_clean(), "{what}: {found}");
}

fn origin(role: Role, sources: &[u64], piece: u32) -> Origin {
    Origin::of_piece(role, sources, piece)
}

fn count(result: &OpResult) -> (usize, usize, usize) {
    let b = &result.body;
    (b.faces.len(), b.edges.len(), b.vertices.len())
}

/// The circle of radius 1.5 about the point 1.5 from the axis touches it;
/// every partial turn of it is built, at Pappus, as two freeform faces
/// (its halves) and the two caps, with one vertex on the axis; the full
/// turn is refused as before.
#[test]
fn a_circle_that_touches_the_axis_turns_through_part_of_a_turn() {
    let mut count_built = 0;
    for k in [1e-3, 1.0, 1e3] {
        let tol = tolerance(k);
        for plane in frames(k) {
            for axis in axes(k) {
                for side in [1.0, -1.0] {
                    let r = 1.5 * k;
                    let centre = lathe(axis, side, r, 0.7 * k);
                    let curves = [circle(7, centre, r)];
                    let region = [(PI * r * r, centre)];
                    for (from, to) in PARTIAL {
                        let what = format!("scale {k}, side {side}, {axis:?}, {from}..{to}");
                        let made = build(&curves, &plane, axis, (from, to), &tol)
                            .unwrap_or_else(|e| panic!("{what}: {e}"));
                        assert_pappus(&made, &curves, &region, axis, to - from, k, &what);
                        assert_eq!(made.body.shells.len(), 1, "{what}");
                        // Two halves, two caps; the halves' edges on each
                        // cap, the arc the far point sweeps; the touch,
                        // and the far point at each end.
                        assert_eq!(count(&made), (4, 5, 3), "{what}");
                        let touch = lathe(axis, side, 0.0, 0.7 * k);
                        let touch = plane.point(touch[0], touch[1], 0.0);
                        let on_axis = made
                            .body
                            .vertices
                            .iter()
                            .filter(|v| v.point.distance(touch) <= 1e-9 * k)
                            .count();
                        assert_eq!(on_axis, 1, "{what}");
                        count_built += 1;
                    }
                    let error = build(&curves, &plane, axis, (0.0, TAU), &tol).unwrap_err();
                    assert!(
                        matches!(error, KernelError::UnsupportedCurve { id: 7, reason } if reason == CIRCLE_WORDS),
                        "{error}"
                    );
                }
            }
        }
    }
    println!("{count_built} partial turns of a circle that touches the axis");
}

/// The halves are the circle's pieces 0 and 1: piece 0 counter-clockwise
/// from the touch to the far point, piece 1 back; the caps and the corners
/// are named as for a circle clear of the axis. Pieces, faces and edges
/// keep their names when the angle changes.
#[test]
fn the_halves_are_the_circles_pieces_0_and_1() {
    let tol = tolerance(1.0);
    let plane = frames(1.0)[1];
    let axis = axes(1.0)[0];
    for side in [1.0, -1.0] {
        let centre = lathe(axis, side, 2.0, 0.0);
        let curves = [circle(7, centre, 2.0)];
        let mut names = Vec::new();
        for (from, to) in [(0.0, 0.5), (0.0, 2.0), (-1.0, 3.0)] {
            let made = build(&curves, &plane, axis, (from, to), &tol).unwrap();
            let o = &made.origins;
            for piece in [0, 1] {
                assert!(o.faces.contains(&origin(Role::Side, &[7], piece)), "{o:?}");
                assert!(o.edges.contains(&origin(Role::StartEdge, &[7], piece)));
                assert!(o.edges.contains(&origin(Role::EndEdge, &[7], piece)));
            }
            assert!(o.faces.contains(&origin(Role::StartCap, &[7], 0)));
            assert!(o.faces.contains(&origin(Role::EndCap, &[7], 0)));
            // The touch (one vertex for both caps) is where piece 0
            // starts; the far point sweeps the one arc about the axis.
            assert!(o.vertices.contains(&origin(Role::StartVertex, &[7, 7], 0)));
            assert!(o.edges.contains(&origin(Role::LateralEdge, &[7, 7], 1)));
            assert_eq!(
                o.edges
                    .iter()
                    .filter(|e| e.role == Role::LateralEdge)
                    .count(),
                1
            );
            // Piece 0 runs counter-clockwise in the sketch from the touch:
            // its start edge passes through the point a quarter of the
            // circle on from the touch.
            let towards = [axis.point[0] - centre[0], axis.point[1] - centre[1]];
            let (length, d) = (axis.direction[0].phypot(axis.direction[1]), axis.direction);
            let d = [d[0] / length, d[1] / length];
            // The unit vector from the centre straight towards the axis.
            let along = towards[0] * d[0] + towards[1] * d[1];
            let t = [towards[0] - along * d[0], towards[1] - along * d[1]];
            let tl = t[0].phypot(t[1]);
            let t = [t[0] / tl, t[1] / tl];
            let quarter = [centre[0] - 2.0 * t[1], centre[1] + 2.0 * t[0]];
            let i = o
                .edges
                .iter()
                .position(|e| *e == origin(Role::StartEdge, &[7], 0))
                .unwrap();
            let edge = &made.body.edges[i];
            let (a, b) = edge.range;
            let samples: Vec<Vec3> = (0..=64)
                .map(|j| edge.curve.eval(a + (b - a) * f64::from(j) / 64.0))
                .collect();
            // At angle `from` the sketch is turned: the point there.
            let (origin3, axis3, towards3, onward3) = turn_frame(&plane, axis, side);
            let q = plane.point(quarter[0], quarter[1], 0.0) - origin3;
            let h = q.dot(axis3);
            let rho = (q - axis3 * h).length();
            let expected = origin3
                + axis3 * h
                + towards3 * (rho * from.pcos())
                + onward3 * (rho * from.psin());
            let nearest = samples
                .iter()
                .map(|s| s.distance(expected))
                .fold(f64::INFINITY, f64::min);
            assert!(nearest <= 0.1, "side {side}, {from}..{to}: {nearest}");
            let mut sorted = made.origins.faces.clone();
            sorted.sort();
            names.push(sorted);
        }
        assert!(names.windows(2).all(|w| w[0] == w[1]), "{names:?}");
    }
}

/// An arc that reaches the axis between its ends (the half disc touching
/// it in the middle of its arc) through part of a turn: the arc's halves,
/// at Pappus; through a full turn refused as before.
#[test]
fn an_arc_that_reaches_the_axis_between_its_ends_turns_through_part_of_a_turn() {
    let mut built = 0;
    for k in [1e-3, 1.0, 1e3] {
        let tol = tolerance(k);
        for plane in frames(k) {
            for axis in axes(k) {
                for side in [1.0, -1.0] {
                    let (curves, region) = half_disc(axis, side, k, 0.0);
                    for (from, to) in PARTIAL {
                        let what = format!("scale {k}, side {side}, {axis:?}, {from}..{to}");
                        let made = build(&curves, &plane, axis, (from, to), &tol)
                            .unwrap_or_else(|e| panic!("{what}: {e}"));
                        assert_pappus(&made, &curves, &[region], axis, to - from, k, &what);
                        let o = &made.origins;
                        assert!(o.faces.contains(&origin(Role::Side, &[5], 0)), "{what}");
                        assert!(o.faces.contains(&origin(Role::Side, &[5], 1)), "{what}");
                        built += 1;
                    }
                    let error = build(&curves, &plane, axis, (0.0, TAU), &tol).unwrap_err();
                    assert!(
                        matches!(error, KernelError::UnsupportedCurve { id: 5, .. }),
                        "{error}"
                    );
                    assert!(error.to_string().contains("between its ends"), "{error}");
                }
            }
        }
    }
    println!("{built} partial turns of an arc that reaches the axis between its ends");
}

/// Meshed: closed and manifold (the touch is one vertex of one fan); the
/// deep check's look finds nothing; the freeform faces stay on their side
/// of the axis.
#[test]
fn the_halves_mesh_closed_and_meet_nothing() {
    for k in [1e-3, 1.0, 1e3] {
        let tol = tolerance(k);
        let plane = frames(k)[1];
        let axis = axes(k)[0];
        for side in [1.0, -1.0] {
            let centre = lathe(axis, side, 1.5 * k, 0.0);
            let disc = [circle(7, centre, 1.5 * k)];
            let (half, _) = half_disc(axis, side, k, 0.0);
            for curves in [&disc[..], &half[..]] {
                for sweep in [(0.0, PI / 6.0), (0.0, FRAC_PI_2), (0.0, PI)] {
                    let what =
                        format!("scale {k}, side {side}, {} curves, {sweep:?}", curves.len());
                    let made = build(curves, &plane, axis, sweep, &tol).unwrap();
                    meshes_closed_and_manifold(&made, k, &what);
                    clean_to_the_deep_check(&made, &tol, &what);
                    faces_in_the_wedge(&made, &plane, axis, side, sweep, k, &what);
                }
                for sweep in [(-0.7, -0.7 + 1.5 * PI), (0.0, TAU * 359.0 / 360.0)] {
                    let what =
                        format!("scale {k}, side {side}, {} curves, {sweep:?}", curves.len());
                    let made = build(curves, &plane, axis, sweep, &tol).unwrap();
                    meshes_closed_and_manifold(&made, k, &what);
                    clean_to_the_deep_check(&made, &tol, &what);
                }
            }
        }
    }
}

/// The touching circle beside other profiles: a rectangle on the axis and
/// one clear of it, each a body part of its own, Pappus over all three.
#[test]
fn a_touching_circle_beside_other_profiles() {
    for k in [1e-3, 1.0, 1e3] {
        let tol = tolerance(k);
        let plane = frames(k)[1];
        let axis = Axis {
            point: [0.0, 0.0],
            direction: [0.0, 1.0],
        };
        // Right of the y axis (side −1 in `lathe`'s terms): the circle
        // touches it at (0, 0); the rectangles lie above it.
        let mut curves = vec![circle(7, [1.5 * k, 0.0], 1.5 * k)];
        curves.extend(rectangle(10, 1, (0.0, k), (2.0 * k, 3.0 * k)));
        curves.extend(rectangle(20, 1, (2.0 * k, 4.0 * k), (2.0 * k, 3.0 * k)));
        let regions = [
            (PI * 2.25 * k * k, [1.5 * k, 0.0]),
            (k * k, [0.5 * k, 2.5 * k]),
            (2.0 * k * k, [3.0 * k, 2.5 * k]),
        ];
        for sweep in [(0.0, FRAC_PI_2), (0.0, PI)] {
            let what = format!("scale {k}, {sweep:?}");
            let made = build(&curves, &plane, axis, sweep, &tol).unwrap();
            assert_pappus(&made, &curves, &regions, axis, sweep.1 - sweep.0, k, &what);
            assert_eq!(made.body.shells.len(), 3, "{what}");
        }
        let error = build(&curves, &plane, axis, (0.0, TAU), &tol).unwrap_err();
        assert!(
            matches!(error, KernelError::UnsupportedCurve { id: 7, .. }),
            "{error}"
        );
    }
}

/// A circle or an arc that comes within 0.1, 0.5 and 0.9 tolerances of the
/// axis, on either side of it, touches it: built from its halves, the
/// circle made to touch exactly (its radius the centre's distance from the
/// axis: Pappus of that circle to rounding, and of the drawn one within
/// the tolerance times the area), the arc's halves held to their side of
/// the axis; nothing reaches across the axis, nothing meets itself; meshed
/// closed and manifold. At 1.1 and 2 tolerances clear of the axis it is a
/// curve clear of it, not cut, as before this change: a ring torus (Pappus
/// to rounding), an arc's torus face (built and valid; its measure
/// is owed, `an_arc_a_hair_clear_of_the_axis_is_measured`); across it by
/// as much, the profile crosses the axis.
#[test]
fn a_curve_within_the_tolerance_of_the_axis_touches_it() {
    let sweep = (0.0, FRAC_PI_2);
    let mut failures: Vec<String> = Vec::new();
    for k in [1e-3, 1.0, 1e3] {
        let tol = tolerance(k);
        let plane = frames(k)[1];
        let axis = axes(k)[0];
        for side in [1.0, -1.0] {
            for f in [0.1, 0.5, 0.9, 1.1, 2.0] {
                for outside in [true, false] {
                    let off = if outside { f } else { -f } * tol.linear;
                    let what = format!("scale {k}, side {side}, {off:e} off the axis");
                    // The circle.
                    let r = 1.5 * k;
                    let centre = lathe(axis, side, r + off, 0.0);
                    let curves = [circle(7, centre, r)];
                    let circle_case = || {
                        let result = build(&curves, &plane, axis, sweep, &tol);
                        if f > 1.0 && !outside {
                            assert_eq!(
                                result.unwrap_err(),
                                KernelError::CrossesAxis { curves: vec![7] },
                                "{what}"
                            );
                            return;
                        }
                        let made = result.unwrap_or_else(|e| panic!("{what}: {e}"));
                        assert_eq!(check(&made.body, &tol), vec![], "{what}");
                        let mass =
                            mass_properties(&made.body).unwrap_or_else(|e| panic!("{what}: {e}"));
                        let built_r = if f > 1.0 { r } else { r + off };
                        let exact = [circle(7, centre, built_r)];
                        let (volume, area) =
                            pappus(&exact, &[(PI * built_r * built_r, centre)], axis, FRAC_PI_2);
                        close(mass.volume, volume, 1e-10, &format!("{what}: volume"));
                        close(mass.area, area, 1e-10, &format!("{what}: area"));
                        let (drawn, _) = pappus(&curves, &[(PI * r * r, centre)], axis, FRAC_PI_2);
                        assert!((mass.volume - drawn).abs() <= tol.linear * area, "{what}");
                        clean_to_the_deep_check(&made, &tol, &what);
                        meshes_closed_and_manifold(&made, k, &what);
                        if f <= 1.0 {
                            assert_eq!(count(&made), (4, 5, 3), "{what}");
                            faces_in_the_wedge(&made, &plane, axis, side, sweep, k, &what);
                        }
                    };
                    failures.extend(failed("circle", circle_case));
                    // The arc.
                    let (curves, region) = half_disc(axis, side, k, off);
                    let arc_case = || {
                        let result = build(&curves, &plane, axis, sweep, &tol);
                        if f > 1.0 && !outside {
                            assert_eq!(
                                result.unwrap_err(),
                                KernelError::CrossesAxis { curves: vec![5] },
                                "{what}"
                            );
                            return;
                        }
                        let made = result.unwrap_or_else(|e| panic!("{what}: {e}"));
                        assert_eq!(check(&made.body, &tol), vec![], "{what}");
                        let halves = made
                            .origins
                            .faces
                            .iter()
                            .filter(|o| o.role == Role::Side && o.sources == [5])
                            .count();
                        assert_eq!(halves, if f > 1.0 { 1 } else { 2 }, "{what}");
                        if f > 1.0 {
                            // Clear of the axis: not cut, built as before
                            // this change; its face cannot be measured on
                            // this plane and axis (owed, as before:
                            // `an_arc_a_hair_clear_of_the_axis_is_measured`).
                            return;
                        }
                        let mass =
                            mass_properties(&made.body).unwrap_or_else(|e| panic!("{what}: {e}"));
                        let (volume, area) = pappus(&curves, &[region], axis, FRAC_PI_2);
                        assert!(
                            (mass.volume - volume).abs() <= tol.linear * area,
                            "{what}: {} vs {volume}",
                            mass.volume
                        );
                        clean_to_the_deep_check(&made, &tol, &what);
                        meshes_closed_and_manifold(&made, k, &what);
                        faces_in_the_wedge(&made, &plane, axis, side, sweep, k, &what);
                    };
                    failures.extend(failed("arc", arc_case));
                }
            }
        }
    }
    assert!(failures.is_empty(), "{failures:#?}");
}

/// Owed, found by the test above (2026-12-07), as it is on `main` and in
/// 0.3.1: the half disc whose arc passes a hair clear of the axis (more
/// than the tolerance, so it is not cut), turned on a turned plane about a
/// slanted axis, is built and valid, but `topo::mass_properties` does not
/// settle on its face ("a boundary integral that does not settle … too
/// close to where the surface's parametrisation collapses"). Measured
/// (Check 47893346254, release): 55 of the 144 cases below, from 1.1 to
/// 20 tolerances clear, at every scale, on the turned plane or about the
/// slanted axis; none on the world plane about its y axis, none at 100 and
/// 1000 tolerances. Pappus to 1e-10 when it is. Run by hand (`--ignored
/// --nocapture`): it lists every case that fails.
#[test]
#[ignore = "owed: the measure of a torus face that passes a hair clear of the axis"]
fn an_arc_a_hair_clear_of_the_axis_is_measured() {
    let sweep = (0.0, FRAC_PI_2);
    let mut failures: Vec<String> = Vec::new();
    for k in [1e-3, 1.0, 1e3] {
        let tol = tolerance(k);
        for plane in frames(k) {
            for axis in axes(k) {
                for side in [1.0, -1.0] {
                    for f in [1.1, 2.0, 5.0, 20.0, 100.0, 1000.0] {
                        let what = format!(
                            "scale {k}, side {side}, {axis:?}, plane at {:?}, {f} tolerances clear",
                            plane.origin()
                        );
                        let (curves, region) = half_disc(axis, side, k, f * tol.linear);
                        let case = || {
                            let made = build(&curves, &plane, axis, sweep, &tol)
                                .unwrap_or_else(|e| panic!("{what}: {e}"));
                            assert_eq!(check(&made.body, &tol), vec![], "{what}");
                            let mass = mass_properties(&made.body)
                                .unwrap_or_else(|e| panic!("{what}: {e}"));
                            let (volume, _) = pappus(&curves, &[region], axis, FRAC_PI_2);
                            close(mass.volume, volume, 1e-10, &what);
                        };
                        failures.extend(failed("arc", case));
                    }
                }
            }
        }
    }
    println!("{} failed: {failures:#?}", failures.len());
    assert!(failures.is_empty());
}

/// What the tolerance would put together on the axis (the review of
/// 2026-12-08): an outline 0.6 tolerances across the axis with a hole
/// circle 0.6 tolerances clear of it, two circles one inside the other so
/// placed, and the same with the hole, or both, drawn as two arcs that
/// meet there (`main`'s path). The curves are 1.2 tolerances apart, a
/// valid profile; turned, the outline's edge and the hole's touch are put
/// on the axis at one place, and the region between them is pinched to
/// nothing there (zero thickness). Refused, naming a curve of each loop and
/// where on the axis they meet, at
/// three scales, about a slanted axis on a turned plane, from either side,
/// through a quarter and a half turn. A hole whose circle is 2 tolerances
/// clear of the outline's edge on the axis is a ring torus, built as
/// before (Pappus).
#[test]
fn two_loops_of_a_region_within_the_tolerance_on_the_axis_are_refused() {
    for k in [1e-3, 1.0, 1e3] {
        let tol = tolerance(k);
        let t = tol.linear;
        let plane = frames(k)[1];
        let axis = axes(k)[0];
        for side in [1.0, -1.0] {
            let at = |rho: f64, h: f64| lathe(axis, side, rho, h);
            let outline = |rho: f64| {
                lathe_polygon(
                    axis,
                    side,
                    &[
                        (rho, -3.0 * k),
                        (4.0 * k, -3.0 * k),
                        (4.0 * k, 3.0 * k),
                        (rho, 3.0 * k),
                    ],
                )
            };
            // A circle about (c, 0) of radius r, as one circle or as two
            // arcs (ids `id` and `id + 1`) that meet at its point nearest
            // the axis.
            let round = |id: u64, c: f64, r: f64, arcs: bool| -> Vec<SketchCurve> {
                if arcs {
                    vec![
                        lathe_arc(id, axis, side, (c, 0.0), (c - r, 0.0), (c + r, 0.0)),
                        lathe_arc(id + 1, axis, side, (c, 0.0), (c + r, 0.0), (c - r, 0.0)),
                    ]
                } else {
                    vec![circle(id, at(c, 0.0), r)]
                }
            };
            let mut cases: Vec<(String, Vec<SketchCurve>)> = Vec::new();
            for arcs in [false, true] {
                let mut boxed = outline(-0.6 * t);
                boxed.extend(round(9, 1.5 * k + 0.6 * t, 1.5 * k, arcs));
                cases.push((format!("a box across, a hole clear (arcs {arcs})"), boxed));
                let mut nested = round(7, 3.0 * k - 0.6 * t, 3.0 * k, false);
                nested.extend(round(9, k + 0.6 * t, k, arcs));
                cases.push((format!("nested circles (inner as arcs {arcs})"), nested));
            }
            let mut both = round(7, 3.0 * k - 0.6 * t, 3.0 * k, true);
            both.extend(round(9, k + 0.6 * t, k, true));
            cases.push(("nested circles, both as arcs".to_string(), both));
            for (name, curves) in &cases {
                for sweep in [(0.0, FRAC_PI_2), (0.0, PI)] {
                    let what = format!("scale {k}, side {side}, {name}, {sweep:?}");
                    let error = build(curves, &plane, axis, sweep, &tol).map_or_else(
                        |e| e,
                        |made| panic!("{what}: built, {} faces", made.body.faces.len()),
                    );
                    // The outline's curve on the axis and the hole's (the one to move), where
                    // they meet on it (0 along the axis from its point, no
                    // gap between them), and what to do.
                    assert!(
                        matches!(
                            &error,
                            KernelError::PinchedOnAxis { curves: [1..=8, 9 | 10], hole: Some(9 | 10), at, apart, tolerance }
                                if at.abs() <= 2.0 * t && *apart <= t && *tolerance == t
                        ),
                        "{what}: {error}"
                    );
                    let said = error.to_string();
                    assert!(
                        said.contains("each within the tolerance")
                            && said.contains("move the hole (curve ")
                            && said.contains("clear of the axis by more than"),
                        "{what}: {said}"
                    );
                }
            }
            // The hole 2 tolerances clear of the outline's edge on the
            // axis: a ring torus, as before.
            let mut clear = outline(0.0);
            let (c, r) = (1.5 * k + 2.0 * t, 1.5 * k);
            clear.extend(round(9, c, r, false));
            let regions = [
                (4.0 * k * 6.0 * k, at(2.0 * k, 0.0)),
                (-PI * r * r, at(c, 0.0)),
            ];
            for sweep in [(0.0, FRAC_PI_2), (0.0, PI)] {
                let what =
                    format!("scale {k}, side {side}, the hole 2 tolerances clear, {sweep:?}");
                let made = build(&clear, &plane, axis, sweep, &tol)
                    .unwrap_or_else(|e| panic!("{what}: {e}"));
                assert_pappus(&made, &clear, &regions, axis, sweep.1 - sweep.0, k, &what);
            }
        }
    }
}

/// Runs `case`; what it panicked with, if it did, named by `kind`.
fn failed(kind: &str, case: impl FnOnce()) -> Option<String> {
    let caught = std::panic::catch_unwind(std::panic::AssertUnwindSafe(case)).err()?;
    let said = caught
        .downcast_ref::<String>()
        .cloned()
        .or_else(|| caught.downcast_ref::<&str>().map(|s| (*s).to_string()))
        .unwrap_or_default();
    Some(format!("{kind}: {said}"))
}
