//! The fifth review's oracle of the band's mend (2026-12-08, taken into the
//! tests): the loops drawn once (`chart_drawn.rs`, `Outline::side_drawn`) held to
//! the long way (`Chart::winding`, `Outline::side`) at dense points of real
//! faces: the corners and the centres of the drawing's grid cells (and the
//! corners nudged by a billionth of a cell), points a hair outside each
//! disc (1 + 1e-9, 1 + 1e-6, 1.01 and 1.5 times its reach, in eight
//! directions), and a grid of the face's own parameters. Every point the
//! drawing answers is asked the long way; a point where the two differ is
//! printed (`R5O DIFF`). Faces: spline walls turned about an axis (on a
//! cylinder, a ball, a torus; thin; with uneven parameters), a spline
//! extruded (with a hole through it), a loft, cylinders (whole circles,
//! a hole across the seam), cones (to the apex, with a hole), planes with
//! holes and a notch, a thin plate; at 1e-3, 1 and 1e3, given and turned.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::type_complexity,
    // (`!(x > 0.0)` is meant: unlike `x <= 0.0` it is also true for NaN.)
    clippy::neg_cmp_op_on_partial_ord
)]

use super::*;
use crate::boolean::section::prepare;
use crate::boolean::{BooleanOp, Operand, Vertices, boolean};
use crate::extrude::extrude;
use crate::loft::{Options, Section, loft};
use crate::primitives;
use crate::profile::{Curve2, SketchCurve, Spline2, detect_profiles};
use crate::revolve::revolve;
use craft3d_math::{Tolerance, Transform};
use craft3d_topo::Body;

fn tolerance(k: f64) -> Tolerance {
    Tolerance::new(1e-6 * k, 1e-9).unwrap()
}

fn turn(k: f64) -> Transform {
    Transform::rotation_about(Vec3::new(1.0, -2.0, 0.5) * k, Vec3::new(1.0, 2.0, 3.0), 0.7).unwrap()
}

// ----- sketches -------------------------------------------------------------

fn uniform(spans: usize) -> Vec<f64> {
    let mut k = vec![0.0; 3];
    for i in 1..spans {
        k.push(i as f64 / spans as f64);
    }
    k.extend([1.0; 3]);
    k
}

fn greville(knots: &[f64], i: usize) -> f64 {
    0.5 * (knots[i + 1] + knots[i + 2])
}

fn line(id: u64, start: [f64; 2], end: [f64; 2]) -> SketchCurve {
    SketchCurve {
        id,
        curve: Curve2::Line { start, end },
    }
}

fn spline(id: u64, knots: Vec<f64>, control: Vec<[f64; 2]>) -> SketchCurve {
    SketchCurve {
        id,
        curve: Curve2::Spline(Spline2 {
            degree: 2,
            knots,
            control,
        }),
    }
}

/// A wall: control point `i` at Greville abscissa `g` at `(r(g), z(g))`.
fn wall(spans: usize, r: &dyn Fn(f64) -> f64, z: &dyn Fn(f64) -> f64) -> (Vec<f64>, Vec<[f64; 2]>) {
    let knots = uniform(spans);
    let ctrl = (0..spans + 2)
        .map(|i| {
            let g = greville(&knots, i);
            [r(g), z(g)]
        })
        .collect();
    (knots, ctrl)
}

/// The arc about (cx, cz) of radius `rad` from `a` to `b` in `n` spans,
/// each the parabola tangent to the circle at its ends.
fn arc(cx: f64, cz: f64, rad: f64, a: f64, b: f64, n: usize) -> (Vec<f64>, Vec<[f64; 2]>) {
    let step = (b - a) / n as f64;
    let reach = rad / (0.5 * step).pcos();
    let at = |angle: f64, r: f64| {
        let (s, c) = angle.psin_cos();
        [cx + r * c, cz + r * s]
    };
    let mut ctrl = vec![at(a, rad)];
    for i in 1..=n {
        ctrl.push(at(a + (i as f64 - 0.5) * step, reach));
    }
    ctrl.push(at(b, rad));
    (uniform(n), ctrl)
}

fn scaled(curves: &[SketchCurve], k: f64) -> Vec<SketchCurve> {
    let s = |p: [f64; 2]| [p[0] * k, p[1] * k];
    curves
        .iter()
        .map(|c| SketchCurve {
            id: c.id,
            curve: match &c.curve {
                &Curve2::Line { start, end } => Curve2::Line {
                    start: s(start),
                    end: s(end),
                },
                Curve2::Spline(sp) => Curve2::Spline(Spline2 {
                    degree: sp.degree,
                    knots: sp.knots.clone(),
                    control: sp.control.iter().map(|&p| s(p)).collect(),
                }),
                other => other.clone(),
            },
        })
        .collect()
}

fn turned(curves: &[SketchCurve], k: f64) -> Body {
    let tol = tolerance(k);
    let profiles = detect_profiles(&scaled(curves, k), &tol).unwrap();
    let plane = Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::X).unwrap();
    revolve(&profiles, &plane, [0.0, 0.0], [0.0, 1.0], 0.0, TAU, &tol)
        .unwrap()
        .body
}

/// The tube whose inner wall is the spline (from its first control point
/// up to its last) and whose outer wall is r = `outer`.
fn around(knots: Vec<f64>, ctrl: Vec<[f64; 2]>, outer: f64) -> Vec<SketchCurve> {
    let (start, end) = (ctrl[0], *ctrl.last().unwrap());
    vec![
        spline(1, knots, ctrl),
        line(2, end, [outer, end[1]]),
        line(3, [outer, end[1]], [outer, start[1]]),
        line(4, [outer, start[1]], start),
    ]
}

fn block(k: f64, lo: [f64; 3], hi: [f64; 3]) -> Body {
    let frame = Frame::WORLD.at(Vec3::new(lo[0], lo[1], lo[2]) * k).unwrap();
    primitives::block(
        &frame,
        (hi[0] - lo[0]) * k,
        (hi[1] - lo[1]) * k,
        (hi[2] - lo[2]) * k,
    )
    .unwrap()
}

/// A cylinder of radius `r` from `from` along `axis` (unit), `length` long.
fn rod(k: f64, from: Vec3, axis: Vec3, r: f64, length: f64) -> Body {
    let x = if axis.dot(Vec3::X).abs() < 0.9 {
        Vec3::X
    } else {
        Vec3::Y
    };
    let frame = Frame::new(from * k, axis, x).unwrap();
    primitives::cylinder(&frame, r * k, length * k).unwrap()
}

fn less(a: &Body, b: &Body, k: f64) -> Option<Body> {
    match boolean(a, b, BooleanOp::Subtract, &tolerance(k)) {
        Ok(r) => Some(r.body),
        Err(e) => {
            println!("R5O body refused: {e}");
            None
        }
    }
}

// ----- the oracle -----------------------------------------------------------

#[derive(Default, Debug, Clone, Copy)]
struct Tally {
    faces: usize,
    drawn: usize,
    points: usize,
    answered: usize,
    agree: usize,
    differ: usize,
    long_err: usize,
    sides: usize,
    side_differ: usize,
}

impl Tally {
    fn add(&mut self, o: Tally) {
        self.faces += o.faces;
        self.drawn += o.drawn;
        self.points += o.points;
        self.answered += o.answered;
        self.agree += o.agree;
        self.differ += o.differ;
        self.long_err += o.long_err;
        self.sides += o.sides;
        self.side_differ += o.side_differ;
    }
}

fn kind(s: &Surface) -> &'static str {
    match s {
        Surface::Plane(_) => "plane",
        Surface::Cylinder(_) => "cylinder",
        Surface::Cone(_) => "cone",
        Surface::Sphere(_) => "sphere",
        Surface::Torus(_) => "torus",
        Surface::Bezier(_) => "bezier",
        Surface::Nurbs(_) => "nurbs",
    }
}

/// The point of the face's surface whose image in the drawing is `(x, y)`
/// (with its parameters where the drawing is in the surface's own), or
/// `None` where there is none to make.
fn point_at(
    outline: &Outline,
    own: Option<&Chart>,
    (x, y): (f64, f64),
) -> Option<(Vec3, Option<(f64, f64)>)> {
    if !(x.is_finite() && y.is_finite()) {
        return None;
    }
    if let Some(Chart::Patch { tree, .. }) = own {
        // (The chart of a surface without poles is its parameters.)
        let ((u0, u1), (v0, v1)) = tree.surface().domain();
        if !(x >= u0 && x <= u1 && y >= v0 && y <= v1) {
            return None;
        }
        let p = tree.surface().eval(x, y);
        return p.is_finite().then_some((p, Some((x, y))));
    }
    match (&outline.chart, &outline.surface) {
        (Chart::Plane(frame), _) => Some((frame.point(x, y, 0.0), None)),
        (Chart::Cylinder { frame, radius }, _) => {
            let m = x.phypot(y);
            if !(m > 0.0) {
                return None;
            }
            let z = radius * m.pln();
            let (sin, cos) = y.patan2(x).psin_cos();
            let p = frame.point(radius * cos, radius * sin, z);
            p.is_finite().then_some((p, None))
        }
        (Chart::Cone(frame), Surface::Cone(c)) => {
            let rho = x.phypot(y);
            let slope = c.half_angle().ptan();
            if !(slope.abs() > 0.0) {
                return None;
            }
            let z = (rho - c.radius()) / slope;
            let p = frame.point(x, y, z);
            p.is_finite().then_some((p, None))
        }
        _ => None,
    }
}

/// Every point the drawing of `outline` answers, asked the long way.
fn check_face(label: &str, outline: &Outline, tol: f64) -> Tally {
    let mut t = Tally {
        faces: 1,
        ..Tally::default()
    };
    let Some(mut drawn) = outline.draw() else {
        println!(
            "R5O {label} ({}): not drawn, loops {}",
            kind(&outline.surface),
            outline.loops.len()
        );
        return t;
    };
    t.drawn = 1;
    let (discs, margin, origin, side, own) = {
        let (d, m, o, s, c) = drawn.review_parts();
        (d.to_vec(), m, o, s, c.cloned())
    };
    let mut points: Vec<(Vec3, Option<(f64, f64)>)> = Vec::new();
    // The grid's corners and centres, every other one, and corners nudged.
    let cells = 128_usize;
    for i in (0..=cells).step_by(2) {
        for j in (0..=cells).step_by(2) {
            let c = (origin.0 + i as f64 * side, origin.1 + j as f64 * side);
            points.extend(point_at(outline, own.as_ref(), c));
            let m = (c.0 + 0.5 * side, c.1 + 0.5 * side);
            points.extend(point_at(outline, own.as_ref(), m));
            if i % 8 == 0 && j % 8 == 0 {
                for (dx, dy) in [(1.0, 1.0), (-1.0, 1.0), (1.0, -1.0), (-1.0, -1.0)] {
                    let e = 1e-9 * side;
                    points.extend(point_at(
                        outline,
                        own.as_ref(),
                        (c.0 + dx * e, c.1 + dy * e),
                    ));
                }
            }
        }
    }
    // A hair outside the discs.
    let stride = (discs.len() / 400).max(1);
    for &(x, y, r) in discs.iter().step_by(stride) {
        for f in [1.0 + 1e-9, 1.0 + 1e-6, 1.01, 1.5] {
            let reach = (r + margin) * f;
            for d in 0..8 {
                let (sin, cos) = (0.3 + f64::from(d) * TAU / 8.0).psin_cos();
                points.extend(point_at(
                    outline,
                    own.as_ref(),
                    (x + reach * cos, y + reach * sin),
                ));
            }
        }
    }
    // The face's own parameters (a freeform face's samples come so).
    if is_freeform(&outline.surface) {
        let ((u0, u1), (v0, v1)) = outline.surface.domain();
        for i in 0..=96 {
            for j in 0..=96 {
                let (u, v) = (
                    u0 + (u1 - u0) * f64::from(i) / 96.0,
                    v0 + (v1 - v0) * f64::from(j) / 96.0,
                );
                let p = outline.surface.eval(u, v);
                if p.is_finite() {
                    points.push((p, Some((u, v))));
                }
            }
        }
    }
    let mut shown = 0;
    for (n, &(p, params)) in points.iter().enumerate() {
        t.points += 1;
        let Some(at) = drawn.image(&outline.chart, p, params) else {
            continue;
        };
        let Some(w) = drawn.winding(at) else {
            continue;
        };
        t.answered += 1;
        let long = outline
            .chart
            .winding(outline.loops.iter().map(Vec::as_slice), About::Point(p));
        match long {
            Ok(l) if l == w => t.agree += 1,
            Ok(l) => {
                t.differ += 1;
                if shown < 6 {
                    shown += 1;
                    println!(
                        "R5O DIFF {label} ({}): p {p:?} params {params:?} image {at:?} drawn {w} long {l}",
                        kind(&outline.surface)
                    );
                }
            }
            Err(e) => {
                t.long_err += 1;
                if shown < 6 {
                    shown += 1;
                    println!(
                        "R5O LONGERR {label} ({}): p {p:?} image {at:?} drawn {w} long refused: {e}",
                        kind(&outline.surface)
                    );
                }
            }
        }
        // The whole path, every seventh point.
        if n % 7 == 0 {
            t.sides += 1;
            let a = outline.side_drawn(p, params, tol, Some(&mut drawn));
            let b = outline.side(p, tol);
            if a != b {
                t.side_differ += 1;
                if shown < 6 {
                    shown += 1;
                    println!(
                        "R5O SIDEDIFF {label} ({}): p {p:?} drawn {a:?} long {b:?}",
                        kind(&outline.surface)
                    );
                }
            }
        }
    }
    println!(
        "R5O {label} ({}): discs {} own-chart {} points {} answered {} agree {} DIFFER {} long-refused {} sides {} side-differ {}",
        kind(&outline.surface),
        discs.len(),
        own.is_some(),
        t.points,
        t.answered,
        t.agree,
        t.differ,
        t.long_err,
        t.sides,
        t.side_differ
    );
    t
}

/// Every face of `body`, at `k`, as given and turned.
fn check_body(label: &str, body: &Body, k: f64, both: bool) -> Tally {
    let tol = tolerance(k);
    let mut total = Tally::default();
    let placings: Vec<(&str, Body)> = if both {
        vec![
            ("given", body.clone()),
            ("turned", body.transformed(&turn(k)).unwrap()),
        ]
    } else {
        vec![("given", body.clone())]
    };
    for (how, b) in &placings {
        let mut v = Vertices::new(0.5 * tol.linear, 2.0 * tol.linear);
        let solid = match prepare(b, Operand::A, &mut v, &tol, true) {
            Ok(s) => s,
            Err(e) => {
                println!("R5O {label} k={k} {how}: not prepared: {e:?}");
                continue;
            }
        };
        for f in 0..b.faces.len() {
            let Ok(outline) = solid.outline(f) else {
                println!("R5O {label} k={k} {how} face {f}: no outline");
                continue;
            };
            total.add(check_face(
                &format!("{label} k={k} {how} face {f}"),
                outline,
                tol.linear,
            ));
        }
    }
    total
}

/// Prints the tally and holds it: every point the drawing answered is
/// answered the long way too, the same, and so is the whole path.
fn report(name: &str, t: Tally) {
    println!(
        "R5O TOTAL {name}: faces {} drawn {} points {} answered {} agree {} DIFFER {} long-refused {} sides {} side-differ {}",
        t.faces,
        t.drawn,
        t.points,
        t.answered,
        t.agree,
        t.differ,
        t.long_err,
        t.sides,
        t.side_differ
    );
    assert!(
        t.differ == 0 && t.long_err == 0 && t.side_differ == 0,
        "{name}: the drawing and the long way differ"
    );
    assert!(t.answered > 0, "{name}: the drawing answered nothing");
}

const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

/// Spline walls turned about z: on a cylinder (72 spans), on a ball, on a
/// torus, thin (0.1 high), and with uneven parameters (the height
/// 0.05 g + 0.95 g³ of the Greville abscissa).
#[test]
fn drawn_turned_walls() {
    let deg = PI / 180.0;
    let mut total = Tally::default();
    for k in SCALES {
        let (kn, c) = wall(72, &|_| 5.0, &|g| 2.0 * g);
        total.add(check_body(
            "tube72",
            &turned(&around(kn, c, 8.0), k),
            k,
            true,
        ));
        let (kn, c) = arc(0.0, 0.0, 5.0, -40.0 * deg, 40.0 * deg, 117);
        total.add(check_body("belt", &turned(&around(kn, c, 8.0), k), k, true));
        let (kn, c) = arc(10.0, 0.0, 3.0, -50.0 * deg, 50.0 * deg, 126);
        total.add(check_body(
            "ring",
            &turned(&around(kn, c, 16.0), k),
            k,
            true,
        ));
        let (kn, c) = wall(72, &|_| 5.0, &|g| 0.1 * g);
        total.add(check_body("thin", &turned(&around(kn, c, 8.0), k), k, true));
        let (kn, c) = wall(72, &|_| 5.0, &|g| 2.0 * (0.05 * g + 0.95 * g * g * g));
        total.add(check_body(
            "uneven",
            &turned(&around(kn, c, 8.0), k),
            k,
            true,
        ));
    }
    report("turned walls", total);
}

/// A D (a spline on the circle r = 5 from −60° to 60°, closed by its
/// chord) extruded, alone and less a rod across it (a hole through the
/// spline face and through the flat one); a smooth loft of three circles.
#[test]
fn drawn_extrusion_and_loft() {
    let deg = PI / 180.0;
    let mut total = Tally::default();
    for k in SCALES {
        let tol = tolerance(k);
        let (kn, c) = arc(0.0, 0.0, 5.0, -60.0 * deg, 60.0 * deg, 168);
        let (start, end) = (c[0], *c.last().unwrap());
        let curves = scaled(&[spline(1, kn, c), line(2, end, start)], k);
        let profiles = detect_profiles(&curves, &tol).unwrap();
        let d = extrude(&profiles, &Frame::WORLD, 0.0, 2.0 * k, &tol)
            .unwrap()
            .body;
        total.add(check_body("d", &d, k, true));
        let hole = rod(k, Vec3::new(0.0, 0.0, 1.0), Vec3::X, 0.5, 8.0);
        if let Some(holed) = less(&d, &hole, k) {
            total.add(check_body("d-holed", &holed, k, true));
        }
        let section = |z: f64| {
            let curves = vec![SketchCurve {
                id: 1,
                curve: Curve2::Circle {
                    center: [0.0, 0.0],
                    radius: 5.0 * k,
                },
            }];
            let profiles = detect_profiles(&curves, &tol).unwrap();
            Section {
                plane: Frame::WORLD.at(Vec3::new(0.0, 0.0, z * k)).unwrap(),
                outline: profiles[0].outer.clone(),
                start: None,
            }
        };
        let skin = loft(
            &[section(0.0), section(1.0), section(2.0)],
            &Options {
                ruled: false,
                closed: false,
            },
            &tol,
        )
        .unwrap()
        .body;
        total.add(check_body("loft", &skin, k, true));
    }
    report("extrusion and loft", total);
}

/// Cylinders (whole circles; a hole across the seam), cones (to the apex;
/// with a hole), a block with two holes and a notch, a thin plate.
#[test]
fn drawn_analytic() {
    let mut total = Tally::default();
    for k in SCALES {
        let cyl = rod(k, Vec3::new(0.0, 0.0, -2.0), Vec3::Z, 5.0, 4.0);
        total.add(check_body("cylinder", &cyl, k, true));
        let across = rod(k, Vec3::new(-6.0, 0.0, 0.3), Vec3::X, 1.0, 12.0);
        if let Some(holed) = less(&cyl, &across, k) {
            total.add(check_body("cylinder-holed", &holed, k, true));
        }
        let cone = turned(
            &[
                line(1, [0.0, 0.0], [5.0, 3.0]),
                line(2, [5.0, 3.0], [0.0, 3.0]),
                line(3, [0.0, 3.0], [0.0, 0.0]),
            ],
            k,
        );
        total.add(check_body("cone-apex", &cone, k, true));
        let frustum = turned(
            &[
                line(1, [0.0, -1.0], [4.0, -1.0]),
                line(2, [4.0, -1.0], [0.5, 3.0]),
                line(3, [0.5, 3.0], [0.0, 3.0]),
                line(4, [0.0, 3.0], [0.0, -1.0]),
            ],
            k,
        );
        let near_apex = rod(k, Vec3::new(-3.0, 0.0, 2.2), Vec3::X, 0.3, 6.0);
        if let Some(holed) = less(&frustum, &near_apex, k) {
            total.add(check_body("cone-holed", &holed, k, true));
        }
        let plate = block(k, [-5.0, -5.0, 0.0], [5.0, 5.0, 2.0]);
        let mut holed = Some(plate);
        for (x, y) in [(-2.0, -2.0), (2.0, 2.0), (5.0, -2.0)] {
            let r = rod(k, Vec3::new(x, y, -1.0), Vec3::Z, 1.0, 4.0);
            holed = holed.and_then(|b| less(&b, &r, k));
        }
        if let Some(holed) = holed {
            total.add(check_body("block-holes", &holed, k, true));
        }
        let thin = block(k, [-5.0, -0.001, 0.0], [5.0, 0.001, 1.0]);
        total.add(check_body("thin-plate", &thin, k, true));
    }
    report("analytic", total);
}

/// A wall of 980 spans (many stretches: drawn, or past 2^15 and not).
#[test]
fn drawn_dense_wall() {
    let (kn, c) = wall(980, &|_| 5.0, &|g| 2.0 * g);
    let t = check_body("dense980", &turned(&around(kn, c, 8.0), 1.0), 1.0, false);
    report("dense wall", t);
}

/// Walls whose height is a g + (1 - a) g^3 of the Greville abscissa
/// (parameter speeds from a to 3 - 2a: ratios 4, 13 and 58): where drawn,
/// the same windings; a = 0.5 and 0.2 drawn (10 240 and 24 576 discs);
/// a = 0.05 not drawn (past 2^15 stretches), its spline faces asked the
/// long way (the fifth review, R5-1: docs/design/booleans.md › *What the
/// confirmation costs* › *Owed*).
#[test]
fn drawn_uneven() {
    let mut total = Tally::default();
    for a in [0.5, 0.2, 0.05] {
        let (kn, c) = wall(72, &|_| 5.0, &|g| 2.0 * (a * g + (1.0 - a) * g * g * g));
        let t = check_body(
            &format!("uneven a={a}"),
            &turned(&around(kn, c, 8.0), 1.0),
            1.0,
            false,
        );
        if a > 0.1 {
            assert_eq!(t.drawn, t.faces, "every face of the wall a = {a} drawn");
        }
        total.add(t);
    }
    report("uneven walls", total);
}
