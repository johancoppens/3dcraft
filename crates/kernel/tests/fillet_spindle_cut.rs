//! A plane cut after a fillet whose ball's torus reaches its own axis
//! (docs/design/blends.md › *A fillet whose torus reaches its own axis*;
//! random design 20791229, 2026-12-03): the rim of a rod rounded past
//! half its radius, cut by planes through every special point of the
//! round's face: its two border circles (where the ball's feet run), the
//! one vertex of each border, the meridian through those two vertices
//! (where the surface closes on itself), and that meridian's middle.
//!
//! Each cut is held to the volume of what it should leave, which owes
//! nothing to the kernel: a plane across the axis leaves a rod and a
//! slice of the dome (closed form), a plane through the axis half the
//! pin (Pappus), and any other plane the integral over the height of the
//! part of each level's disc on the kept side (a circular segment in
//! closed form, summed by Gauss's rule between the heights where the
//! plane enters and leaves the disc; `the_slice_integral_is_the_closed_
//! form_where_there_is_one` holds it to the closed forms it shares). And
//! the two sides of every plane add up to the pin.
//!
//! What the design met was a defect of the kernel's without any fillet
//! (docs/design/booleans.md › *A section curve without a direction at
//! its end*): the last test here is that case reduced, a solid of
//! `revolve`'s own.

// Test code: a failure in a helper is a failed test.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod boolean_common;
mod common;

use boolean_common::{SCALES, mass, rod, tolerance};
use common::{arc, line};
use craft3d_geom::Surface;
use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::BooleanOptions;
use craft3d_kernel::fillet::{FilletEdge, FilletFace, FilletResult, fillet};
use craft3d_kernel::halfspace::{Kept, keep_below};
use craft3d_kernel::profile::detect_profiles;
use craft3d_kernel::revolve::revolve;
use craft3d_math::{Frame, Portable, Tolerance, Transform, Vec3};
use craft3d_topo::{Body, EdgeId, check};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// The rod: radius 1, height 3, about z from the origin (at scale 1).
const HEIGHT: f64 = 3.0;

/// The edge whose middle is nearest `middle` (at scale 1).
fn edge_at(body: &Body, k: f64, middle: [f64; 3]) -> EdgeId {
    let middle = Vec3::new(middle[0], middle[1], middle[2]) * k;
    let mut best = (f64::INFINITY, EdgeId(0));
    for (i, edge) in body.edges.iter().enumerate() {
        let p = edge.curve.eval(0.5 * (edge.range.0 + edge.range.1));
        let d = p.distance(middle);
        if d < best.0 {
            best = (d, EdgeId(u32::try_from(i).unwrap()));
        }
    }
    best.1
}

/// The rod with the rim of its top rounded `r`, turned by `turn`.
fn domed(k: f64, r: f64, turn: Option<&Transform>) -> FilletResult {
    let part = rod(k, [0.0; 3], 1.0, HEIGHT);
    let edge = edge_at(&part, k, [-1.0, 0.0, HEIGHT]);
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
    .unwrap_or_else(|e| panic!("the rim rounded {r} at scale {k}: {e}"))
}

fn turn() -> Transform {
    Transform::rotation(Vec3::new(0.3, 1.0, -0.8), 2.2).unwrap()
}

/// The part of the disc of radius `rho` about the origin where `h <= t`.
fn segment(rho: f64, t: f64) -> f64 {
    if t <= -rho {
        0.0
    } else if t >= rho {
        PI * rho * rho
    } else {
        rho * rho * (PI - (t / rho).pacos()) + t * (rho * rho - t * t).max(0.0).sqrt()
    }
}

/// Gauss's rule with five points over `[a, b]`.
fn gauss(f: &dyn Fn(f64) -> f64, a: f64, b: f64) -> f64 {
    const X: [f64; 3] = [0.0, 0.538_469_310_105_683_1, 0.906_179_845_938_664];
    const W: [f64; 3] = [
        0.568_888_888_888_888_9,
        0.478_628_670_499_366_5,
        0.236_926_885_056_189_1,
    ];
    let (mid, half) = (0.5 * (a + b), 0.5 * (b - a));
    let mut sum = W[0] * f(mid);
    for (x, w) in X.iter().zip(W).skip(1) {
        sum += w * (f(mid - half * x) + f(mid + half * x));
    }
    sum * half
}

/// The integral of `f` over `[a, b]`, in pieces between the places where
/// one of `kinks` changes sign (found on a grid, then by halving), each
/// piece in 400 cells of Gauss's rule.
fn integral(f: &dyn Fn(f64) -> f64, kinks: &[&dyn Fn(f64) -> f64], a: f64, b: f64) -> f64 {
    const GRID: u32 = 4096;
    const CELLS: u32 = 400;
    let mut breaks = vec![a, b];
    for kink in kinks {
        for i in 0..GRID {
            let lo = a + (b - a) * f64::from(i) / f64::from(GRID);
            let hi = a + (b - a) * f64::from(i + 1) / f64::from(GRID);
            let (mut lo, mut hi, at_lo) = (lo, hi, kink(lo));
            if (at_lo > 0.0) == (kink(hi) > 0.0) {
                continue;
            }
            for _ in 0..80 {
                let mid = 0.5 * (lo + hi);
                if (kink(mid) > 0.0) == (at_lo > 0.0) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            breaks.push(0.5 * (lo + hi));
        }
    }
    breaks.sort_by(f64::total_cmp);
    let mut sum = 0.0;
    for pair in breaks.windows(2) {
        for i in 0..CELLS {
            let lo = pair[0] + (pair[1] - pair[0]) * f64::from(i) / f64::from(CELLS);
            let hi = pair[0] + (pair[1] - pair[0]) * f64::from(i + 1) / f64::from(CELLS);
            sum += gauss(f, lo, hi);
        }
    }
    sum
}

/// The volume of the pin (at scale 1, as it stands about z) on the side
/// of the plane through `point` that `normal` points away from: level by
/// level the part of the disc on that side.
fn below(r: f64, point: Vec3, normal: Vec3) -> f64 {
    let n = normal.normalized().unwrap();
    let across = (n.x * n.x + n.y * n.y).sqrt();
    let wall = HEIGHT - r;
    // The dome's radius at the angle `phi` up its arc, and its height.
    let dome = |phi: f64| {
        let (sin, cos) = phi.psin_cos();
        (1.0 - r + r * cos, wall + r * sin)
    };
    if across < 1e-12 {
        // A plane across the axis: whole levels.
        let up_to = |z: f64| {
            let z = z.clamp(0.0, HEIGHT);
            if z <= wall {
                PI * z
            } else {
                let top = ((z - wall) / r).clamp(-1.0, 1.0).pasin();
                PI * wall
                    + integral(
                        &|phi| {
                            let (rho, _) = dome(phi);
                            PI * rho * rho * r * phi.pcos()
                        },
                        &[],
                        0.0,
                        top,
                    )
            }
        };
        let whole = up_to(HEIGHT);
        return if n.z > 0.0 {
            up_to(point.z)
        } else {
            whole - up_to(point.z)
        };
    }
    // Along the plane's fall line: kept where `h <= t(z)`.
    let (ex, ey) = (n.x / across, n.y / across);
    let at = ex * point.x + ey * point.y;
    let t = |z: f64| at - n.z * (z - point.z) / across;
    let straight = integral(
        &|z| segment(1.0, t(z)),
        &[&|z| t(z) - 1.0, &|z| t(z) + 1.0],
        0.0,
        wall,
    );
    let round = integral(
        &|phi| {
            let (rho, z) = dome(phi);
            segment(rho, t(z)) * r * phi.pcos()
        },
        &[
            &|phi| {
                let (rho, z) = dome(phi);
                t(z) - rho
            },
            &|phi| {
                let (rho, z) = dome(phi);
                t(z) + rho
            },
        ],
        0.0,
        FRAC_PI_2,
    );
    straight + round
}

/// The pin's volume by Pappus's rule: the rod less what the round takes
/// (the square of side `r` at the rim less the quarter disc, turned about
/// the axis at the distance of its centroid).
fn whole(r: f64) -> f64 {
    let square = r * r;
    let quarter = PI * r * r / 4.0;
    // Centroids from the axis: the square's at `1 - r / 2`, the quarter
    // disc's (about the ball's centre at `1 - r`) at `1 - r + 4 r / 3 π`.
    let moment = square * (1.0 - r / 2.0) - quarter * (1.0 - r + 4.0 * r / (3.0 * PI));
    PI * HEIGHT - 2.0 * PI * moment
}

/// The slice integral is the closed form where there is one: the whole
/// pin (Pappus), half of it by any plane through the axis, a rod below
/// the dome, and a slab of a rod by a slanted plane through the axis in
/// the straight part (its mean height).
#[test]
fn the_slice_integral_is_the_closed_form_where_there_is_one() {
    for r in [0.5, 0.75, 0.9] {
        let close = |a: f64, b: f64, what: &str| {
            assert!(
                (a - b).abs() <= 1e-11 * b.abs(),
                "{what} at {r}: {a} is not {b}"
            );
        };
        let far = Vec3::new(5.0, 0.0, 0.0);
        close(
            below(r, far, Vec3::new(1.0, 0.2, 0.3)),
            whole(r),
            "all of it",
        );
        close(
            below(r, Vec3::new(0.0, 0.0, 9.0), Vec3::Z),
            whole(r),
            "all of it, across",
        );
        for angle in [0.0_f64, 0.3, 2.0] {
            let (sin, cos) = angle.psin_cos();
            close(
                below(r, Vec3::new(0.0, 0.0, 1.0), Vec3::new(cos, sin, 0.0)),
                whole(r) / 2.0,
                "half",
            );
        }
        close(
            below(r, Vec3::new(0.3, 0.1, HEIGHT - r), Vec3::Z),
            PI * (HEIGHT - r),
            "the rod below the dome",
        );
        close(
            below(r, Vec3::new(0.0, 0.0, 1.0), Vec3::new(0.5, -0.2, 1.0)),
            PI,
            "a slab of the rod under a slanted plane through the axis",
        );
    }
}

/// The plane through `point` whose z axis is `normal`: what lies on the
/// side `normal` points away from is kept.
fn plane(point: Vec3, normal: Vec3) -> Frame {
    Frame::from_z(point, normal).unwrap()
}

/// What a plane leaves of a body.
enum Left {
    All,
    Part(Body),
    Nothing,
}

/// What `keep_below` leaves of `body`, checked.
#[track_caller]
fn kept(body: &Body, k: f64, at: &Frame, what: &str) -> Left {
    let tol = tolerance(k);
    match keep_below(body, at, &tol, &BooleanOptions::default()) {
        Ok(Kept::Whole) => Left::All,
        Ok(Kept::Cut(made)) => {
            assert_eq!(check(&made.body, &tol), [], "{what}");
            Left::Part(made.body)
        }
        Err(KernelError::EmptyResult { .. }) => Left::Nothing,
        Err(error) => panic!("{what}: {error}"),
    }
}

/// The two sides of the plane through `point` (given at scale 1, before
/// the turn) with `normal`: each is what the slice integral says, to the
/// tolerance times the area of what is left (a body whose faces are
/// within the tolerance of where they should be is that near in
/// volume), and the two add up to the pin. Where a plane leaves nothing
/// (the round's tangent plane, with all of the pin on one side), that is
/// held to the same: nothing, or a sliver within that bound.
#[track_caller]
fn both_sides(
    pin: &Body,
    k: f64,
    r: f64,
    turn: Option<&Transform>,
    point: Vec3,
    normal: Vec3,
    what: &str,
) {
    let placed = |p: Vec3, n: Vec3| match turn {
        Some(turn) => (turn.point(p * k), turn.vector(n)),
        None => (p * k, n),
    };
    let cube = k * k * k;
    let mut sum = 0.0;
    for (side, n) in [("below", normal), ("above", -normal)] {
        let what = format!("{what}, kept {side}");
        let (p, direction) = placed(point, n);
        let expected = below(r, point, n) * cube;
        let made = kept(pin, k, &plane(p, direction), &what);
        let all = mass(pin);
        let (volume, area) = match &made {
            Left::Part(body) => {
                let m = mass(body);
                (m.volume, m.area)
            }
            Left::All => (all.volume, all.area),
            Left::Nothing => (0.0, all.area),
        };
        let slack = tolerance(k).linear * area + 1e-9 * volume;
        assert!(
            (volume - expected).abs() <= slack,
            "{what}: {volume} is not {expected} (off by {:e}, allowed {slack:e})",
            volume - expected
        );
        sum += volume;
    }
    let all = whole(r) * cube;
    assert!(
        (sum - all).abs() <= 1e-8 * all,
        "{what}: the two sides add up to {sum}, the pin is {all}"
    );
}

/// The one fillet face of `made`, and the vertices of its two borders
/// (at scale 1, before the turn): on the flat top and on the wall.
fn special(made: &FilletResult, k: f64, r: f64, turn: Option<&Transform>) -> (Vec3, Vec3) {
    let back = turn.map(|t| t.inverse().unwrap());
    let own = |p: Vec3| match &back {
        Some(back) => back.point(p) * (1.0 / k),
        None => p * (1.0 / k),
    };
    let faces: Vec<usize> = (0..made.faces.len())
        .filter(|&i| matches!(made.faces[i], FilletFace::Fillet(_)))
        .collect();
    assert_eq!(faces.len(), 1, "one fillet face");
    assert!(matches!(
        made.body.faces[faces[0]].surface,
        Surface::Nurbs(_)
    ));
    let (mut top, mut wall) = (None, None);
    for vertex in &made.body.vertices {
        let p = own(vertex.point);
        let from_axis = p.x.phypot(p.y);
        if (p.z - HEIGHT).abs() < 1e-6 && (from_axis - (1.0 - r)).abs() < 1e-6 {
            top = Some(p);
        }
        if (p.z - (HEIGHT - r)).abs() < 1e-6 && (from_axis - 1.0).abs() < 1e-6 {
            wall = Some(p);
        }
    }
    (
        top.expect("a vertex on the border on the top"),
        wall.expect("a vertex on the border on the wall"),
    )
}

/// The normals a plane through a point at the angle `angle` about the
/// axis is given: leaning along the rim both ways, towards the axis and
/// away from it, steep and shallow, and square to the rim.
fn leaning(angle: f64) -> Vec<Vec3> {
    let (sin, cos) = angle.psin_cos();
    let out = Vec3::new(cos, sin, 0.0);
    let along = Vec3::new(-sin, cos, 0.0);
    let mut all = Vec::new();
    for (a, b, c) in [
        (1.0, 3.0, 1.0),
        (1.0, -3.0, 1.0),
        (-1.0, 3.0, 1.0),
        (-1.0, -3.0, 1.0),
        (3.0, 1.0, -1.0),
        (-3.0, -1.0, 1.0),
        (0.0, 1.0, 0.3),
        (1.0, 0.0, 1.0),
        (0.0, 3.0, 1.0),
    ] {
        all.push(out * a + along * b + Vec3::Z * c);
    }
    all
}

/// The pin cut through the vertex of each border of its round (random
/// design 20791229 cut a cone so: the kernel lost track of the face's
/// pieces and said so as a bug of its own), by planes leaning every way,
/// at three scales and turned.
#[test]
fn a_plane_through_the_vertex_of_a_border_cuts_the_round() {
    for k in SCALES {
        for r in [0.5, 0.75, 0.9] {
            for turned in [false, true] {
                let turn = turned.then(turn);
                let made = domed(k, r, turn.as_ref());
                let (top, wall) = special(&made, k, r, turn.as_ref());
                for (name, vertex) in [("the top", top), ("the wall", wall)] {
                    let angle = vertex.y.patan2(vertex.x);
                    for normal in leaning(angle) {
                        both_sides(
                            &made.body,
                            k,
                            r,
                            turn.as_ref(),
                            vertex,
                            normal,
                            &format!(
                                "the pin rounded {r} at scale {k} (turned {turned}), through the vertex of the border on {name} {vertex:?}, normal {normal:?}"
                            ),
                        );
                    }
                }
            }
        }
    }
}

/// The pin cut through the other special places of its round: the
/// meridian through the two vertices (in its middle, by planes leaning
/// every way, and all along it, by the plane through the axis), the two
/// border circles away from their vertices, and the planes across the
/// axis through the border on the wall and through the round's middle.
#[test]
fn planes_through_the_seam_and_the_borders_cut_the_round() {
    for k in SCALES {
        for r in [0.5, 0.75] {
            for turned in [false, true] {
                let turn = turned.then(turn);
                let made = domed(k, r, turn.as_ref());
                let (top, wall) = special(&made, k, r, turn.as_ref());
                let seam = wall.y.patan2(wall.x);
                let towards = |p: Vec3| Vec3::new(p.x, p.y, 0.0).normalized().unwrap();
                assert!(
                    (towards(top) - towards(wall)).length() < 1e-9,
                    "the two vertices lie on one meridian: {top:?}, {wall:?}"
                );
                let what = |place: &str, n: Vec3| {
                    format!(
                        "the pin rounded {r} at scale {k} (turned {turned}), {place}, normal {n:?}"
                    )
                };
                let on_round = |angle: f64, up: f64| {
                    // The point of the round at `up` of a quarter turn
                    // from the wall to the top, `angle` about the axis.
                    let (sin, cos) = (up * FRAC_PI_2).psin_cos();
                    let (rho, z) = (1.0 - r + r * cos, HEIGHT - r + r * sin);
                    let (s, c) = angle.psin_cos();
                    Vec3::new(rho * c, rho * s, z)
                };
                // The middle of the seam, and a quarter and three
                // quarters up it. (Half way up, the normal away from the
                // axis and up in equal parts is the round's own there:
                // its tangent plane, with all of the pin on one side.)
                for up in [0.25, 0.5, 0.75] {
                    for normal in leaning(seam) {
                        both_sides(
                            &made.body,
                            k,
                            r,
                            turn.as_ref(),
                            on_round(seam, up),
                            normal,
                            &what(&format!("through the seam {up} up"), normal),
                        );
                    }
                }
                // Along the whole seam: the plane through the axis and
                // the two vertices; and planes through the axis that
                // cross the round elsewhere.
                for angle in [seam, seam + 0.3, seam + FRAC_PI_2] {
                    let (s, c) = angle.psin_cos();
                    let normal = Vec3::new(-s, c, 0.0);
                    both_sides(
                        &made.body,
                        k,
                        r,
                        turn.as_ref(),
                        Vec3::new(0.0, 0.0, 1.0),
                        normal,
                        &what(&format!("through the axis at {angle}"), normal),
                    );
                }
                // The borders away from their vertices.
                for angle in [seam + 1.0, seam + PI] {
                    for point in [on_round(angle, 0.0), on_round(angle, 1.0)] {
                        for normal in leaning(angle).into_iter().take(4) {
                            both_sides(
                                &made.body,
                                k,
                                r,
                                turn.as_ref(),
                                point,
                                normal,
                                &what(&format!("through the border at {point:?}"), normal),
                            );
                        }
                    }
                }
                // Across the axis: along the whole border on the wall,
                // and through the round's middle.
                for z in [HEIGHT - r, HEIGHT - r / 2.0] {
                    both_sides(
                        &made.body,
                        k,
                        r,
                        turn.as_ref(),
                        Vec3::new(0.0, 0.0, z),
                        Vec3::Z,
                        &what(&format!("across the axis at {z}"), Vec3::Z),
                    );
                }
            }
        }
    }
}

/// The defect itself, without a fillet (on main 9a803381 as it was:
/// Check 47205841556): random design 20791229's solid as `revolve` makes
/// it, a cone about y whose base rim is rounded in its section (the round
/// a spline face in two halves), cut by a plane through the design's
/// point, which lies two units in the last place beside the vertex where
/// the halves' borders meet. The kernel said *"internal error (a bug in
/// 3DCraft …): an imprinted face's arcs and the rays about their points
/// lost track of each other"* for the plane with normal (1, −1, −3);
/// through the vertex itself, to the bit, it cut. Now the cut beside the
/// vertex is the cut through it, to the tolerance times the area, for
/// planes leaning four ways, and the two sides of each add up.
#[test]
fn a_plane_two_units_in_the_last_place_beside_a_corner_of_a_revolved_spline_face_cuts_it() {
    let tol = Tolerance::new(1e-3, 1e-9).unwrap();
    let (rim, height, radius) = (10000.0_f64, 17500.0_f64, 5000.0_f64);
    let origin = Vec3::new(-5000.0, 10000.0, 10000.0);
    // The section: the base to the round's foot, the round, the cone's
    // side, the axis; x away from the axis (towards −x of the world, where
    // the design's point lies), y along it.
    let slope = (height / rim).patan();
    let reach = radius / (slope / 2.0).ptan();
    let (sin, cos) = slope.psin_cos();
    let foot = [rim - reach * cos, reach * sin];
    let curves = [
        line(0, [0.0, 0.0], [rim - reach, 0.0]),
        arc(1, [rim - reach, radius], [rim - reach, 0.0], foot),
        line(2, foot, [0.0, height]),
        line(3, [0.0, height], [0.0, 0.0]),
    ];
    let profiles = detect_profiles(&curves, &tol).unwrap();
    let away = -Vec3::X;
    let sketch = Frame::new(origin, away.cross(Vec3::Y), away).unwrap();
    let body = revolve(&profiles, &sketch, [0.0, 0.0], [0.0, 1.0], 0.0, TAU, &tol)
        .unwrap()
        .body;
    assert_eq!(check(&body, &tol), []);
    let all = mass(&body);
    let beside = Vec3::new(-10725.317318980475, 17480.69469178417, 9999.999999999998);
    let vertex = body
        .vertices
        .iter()
        .map(|v| v.point)
        .min_by(|a, b| a.distance(beside).total_cmp(&b.distance(beside)))
        .unwrap();
    assert!(
        vertex != beside && vertex.distance(beside) < 1e-11,
        "the design's point lies beside a vertex, not on it: {vertex:?}"
    );
    let below = |point: Vec3, normal: Vec3, what: &str| match keep_below(
        &body,
        &plane(point, normal),
        &tol,
        &BooleanOptions::default(),
    ) {
        Ok(Kept::Cut(made)) => {
            assert_eq!(check(&made.body, &tol), [], "{what}");
            mass(&made.body).volume
        }
        Ok(Kept::Whole) => panic!("{what}: nothing cut"),
        Err(error) => panic!("{what}: {error}"),
    };
    for n in [
        [1.0, -1.0, -3.0],
        [-1.0, -1.0, -3.0],
        [0.0, -1.0, -3.0],
        [-1.0, -1.0, 3.0],
    ] {
        let normal = Vec3::new(n[0], n[1], n[2]);
        let slack = tol.linear * all.area;
        let through = below(vertex, normal, &format!("through the vertex, {n:?}"));
        let near = below(beside, normal, &format!("beside the vertex, {n:?}"));
        assert!(
            (near - through).abs() <= slack,
            "{n:?}: {near} beside the vertex, {through} through it"
        );
        let other = below(
            beside,
            -normal,
            &format!("beside the vertex, the other side, {n:?}"),
        );
        assert!(
            (near + other - all.volume).abs() <= 1e-8 * all.volume,
            "{n:?}: the two sides add up to {}, the solid is {}",
            near + other,
            all.volume
        );
    }
}
