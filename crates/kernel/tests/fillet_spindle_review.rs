//! The review's cases of fillets whose ball comes nearer the rim's axis
//! than its radius (the reviewer of `check/spindle-fillet`, 2026-12-04;
//! docs/design/blends.md › *A fillet whose torus reaches its own axis*),
//! taken from its probe as a test: shapes the builder's tests do not have
//! (a counterbore's floor, steep and shallow cones and a drill point, a
//! rod with a cone on top, a rounded pocket's floor, boxes of other
//! proportions rounded in two steps, a top chain of both kinds of arc,
//! closed chains of arcs, arcs with ends, the horn and the band near the
//! axis from both sides, a pin far from the origin, holes through a dome
//! and a round on a cut across it), at three scales and turned.
//!
//! Every case is built or refused. What is built is held to closed forms
//! of the reviewer's own (Green's theorem on the section, written here,
//! not `fillet_spindle.rs`'s `ring_of`) to 1e-9, to the checker, to the
//! face on the ball's torus at dense samples, to tangency along its
//! borders, to a closed mesh whose volume is the body's within the
//! chord's bound and, at the scale 1, to the search for self-crossings.
//! What is refused is refused in a blend's words, never in a bug's
//! (several refusals here are owed, blends.md › *Owed*: they are printed,
//! and a case that comes to build is held as every built case is).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::too_many_arguments,
    // `!(x <= y)` is deliberate: unlike `x > y` it is also true for NaN.
    clippy::neg_cmp_op_on_partial_ord,
    dead_code
)]

mod boolean_common;
mod common;

use boolean_common::{SCALES, boxed, rod, spike, tolerance};
use common::{arc, frames, scale_curves};
use craft3d_geom::{Curve3, Surface};
use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::{BooleanOp, BooleanOptions, boolean};
use craft3d_kernel::extrude::extrude;
use craft3d_kernel::fillet::{FilletEdge, FilletFace, FilletResult, fillet, tangent_chain};
use craft3d_kernel::halfspace::{Kept, keep_below};
use craft3d_kernel::primitives;
use craft3d_kernel::profile::detect_profiles;
use craft3d_math::{Frame, Portable, Tolerance, Transform, Vec3};
use craft3d_tess::{SelfCheckParams, TessParams, body_self_intersections, tessellate_body};
use craft3d_topo::{Body, EdgeId, FaceId, check, mass_properties};
use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::time::Instant;

fn unit2(v: [f64; 2]) -> [f64; 2] {
    let l = v[0].phypot(v[1]);
    [v[0] / l, v[1] / l]
}

/// A fillet's section in the half-plane through the axis (`[from the
/// axis, along it]`), revolved through `turn`: the region between the rim,
/// the two feet and the ball's arc that faces the rim.
#[derive(Clone, Copy, Debug)]
struct Sec {
    /// `turn ∫∫ x dA` over the region.
    volume: f64,
    /// What the arc sweeps.
    face: f64,
    /// What the two straight sides sweep.
    bands: f64,
    centre: [f64; 2],
    feet: [[f64; 2]; 2],
    a1: f64,
    sweep: f64,
    arc: f64,
}

fn sec(rim: [f64; 2], b1: [f64; 2], b2: [f64; 2], r: f64, turn: f64) -> Sec {
    let (b1, b2) = (unit2(b1), unit2(b2));
    let cos = (b1[0] * b2[0] + b1[1] * b2[1]).clamp(-1.0, 1.0);
    let half = 0.5 * cos.pacos();
    let w = unit2([b1[0] + b2[0], b1[1] + b2[1]]);
    let dist = r / half.psin();
    let centre = [rim[0] + w[0] * dist, rim[1] + w[1] * dist];
    let along = dist * half.pcos();
    let f1 = [rim[0] + b1[0] * along, rim[1] + b1[1] * along];
    let f2 = [rim[0] + b2[0] * along, rim[1] + b2[1] * along];
    // ∮ x²/2 dy: exact on a segment.
    let seg = |p: [f64; 2], q: [f64; 2]| {
        (q[1] - p[1]) / 2.0 * (p[0] * p[0] + p[0] * q[0] + q[0] * q[0]) / 3.0
    };
    let a1 = (f1[1] - centre[1]).patan2(f1[0] - centre[0]);
    let a2 = (f2[1] - centre[1]).patan2(f2[0] - centre[0]);
    let mut s = a2 - a1;
    while s > PI {
        s -= 2.0 * PI;
    }
    while s < -PI {
        s += 2.0 * PI;
    }
    let cx = centre[0];
    // ∫ (cx + r cos t)² / 2 · r cos t dt.
    let big = |t: f64| {
        let (st, ct) = t.psin_cos();
        r / 2.0
            * (cx * cx * st
                + 2.0 * cx * r * (t / 2.0 + st * ct / 2.0)
                + r * r * (st - st * st * st / 3.0))
    };
    let arc = big(a1 + s) - big(a1);
    let green = seg(rim, f1) + arc + seg(f2, rim);
    let face = (r * (cx * s + r * ((a1 + s).psin() - a1.psin()))).abs();
    let band = |p: [f64; 2], q: [f64; 2]| (q[0] - p[0]).phypot(q[1] - p[1]) * (p[0] + q[0]) / 2.0;
    Sec {
        volume: turn * green.abs(),
        face: turn * face,
        bands: turn * (band(rim, f1) + band(f2, rim)),
        centre,
        feet: [f1, f2],
        a1,
        sweep: s,
        arc,
    }
}

/// The arc's part of Green's integral by Simpson's rule (a check of the
/// closed form above).
fn arc_simpson(cx: f64, r: f64, a: f64, s: f64) -> f64 {
    let n = 20000;
    let h = s / f64::from(n);
    let f = |t: f64| {
        let x = cx + r * t.pcos();
        x * x / 2.0 * r * t.pcos()
    };
    let mut sum = f(a) + f(a + s);
    for i in 1..n {
        let w = if i % 2 == 1 { 4.0 } else { 2.0 };
        sum += w * f(a + h * f64::from(i));
    }
    sum * h / 3.0
}

/// The ball's torus: centres on the circle of radius `c` about the axis
/// through `origin` along `axis`, `h` along it from `origin`; radius `r`.
#[derive(Clone, Copy, Debug)]
struct Spec {
    origin: Vec3,
    axis: Vec3,
    c: f64,
    h: f64,
    r: f64,
}

fn spec(origin: Vec3, s: &Sec, r: f64, k: f64) -> Spec {
    Spec {
        origin,
        axis: Vec3::Z,
        c: s.centre[0] * k,
        h: s.centre[1] * k,
        r: r * k,
    }
}

fn turned_specs(specs: &[Spec], turn: &Transform) -> Vec<Spec> {
    specs
        .iter()
        .map(|s| Spec {
            origin: turn.point(s.origin),
            axis: turn.vector(s.axis),
            ..*s
        })
        .collect()
}

fn turn() -> Transform {
    Transform::rotation(Vec3::new(0.3, 1.0, -0.8), 2.2).unwrap()
}

/// The largest distance from the ball's torus of a grid over `surface`,
/// against the spec it lies nearest.
fn torus_off(surface: &Surface, specs: &[Spec]) -> f64 {
    let ((u0, u1), (v0, v1)) = surface.domain();
    let mut best = f64::INFINITY;
    for s in specs {
        let mut worst = 0.0_f64;
        for i in 0..=64 {
            for j in 0..=32 {
                let u = u0 + (u1 - u0) * f64::from(i) / 64.0;
                let v = v0 + (v1 - v0) * f64::from(j) / 32.0;
                let p = surface.eval(u, v) - s.origin;
                let z = p.dot(s.axis);
                let rho = (p - s.axis * z).length();
                let off = ((rho - s.c).phypot(z - s.h) - s.r).abs();
                worst = worst.max(off);
            }
        }
        best = best.min(worst);
    }
    best
}

fn normal_at(body: &Body, face: usize, p: Vec3) -> Option<Vec3> {
    let f = body.faces.get(face)?;
    let (u, v) = f.surface.project(p).ok()?;
    let n = f.surface.normal(u, v)?;
    Some(if f.reversed { -n } else { n })
}

/// Over the edges between a fillet face and a face that is not one:
/// `(smooth seams, the largest sine of the angle between the normals on
/// them, seams square, seams folded back)`.
fn seams(made: &FilletResult) -> (usize, f64, usize, usize) {
    let body = &made.body;
    let mut users: Vec<Vec<usize>> = vec![Vec::new(); body.edges.len()];
    for (index, face) in body.faces.iter().enumerate() {
        for l in &face.loops {
            if let Some(lp) = body.loop_(*l) {
                for coedge in &lp.coedges {
                    if let Some(u) = users.get_mut(coedge.edge.0 as usize) {
                        u.push(index);
                    }
                }
            }
        }
    }
    let is_fillet = |f: usize| matches!(made.faces.get(f), Some(FilletFace::Fillet(_)));
    let (mut smooth, mut sine, mut square, mut folds) = (0, 0.0_f64, 0, 0);
    for (edge, faces) in body.edges.iter().zip(&users) {
        let [a, b] = faces.as_slice() else { continue };
        if is_fillet(*a) == is_fillet(*b) {
            continue;
        }
        let mut lowest = 1.0_f64;
        let mut worst = 0.0_f64;
        for i in 0..9 {
            let s = (f64::from(i) + 0.5) / 9.0;
            let p = edge
                .curve
                .eval(edge.range.0 + s * (edge.range.1 - edge.range.0));
            let (Some(n), Some(m)) = (normal_at(body, *a, p), normal_at(body, *b, p)) else {
                continue;
            };
            lowest = lowest.min(n.dot(m));
            worst = worst.max(n.cross(m).length());
        }
        if lowest < -0.5 {
            folds += 1;
        } else if lowest < 0.5 {
            square += 1;
        } else {
            smooth += 1;
            sine = sine.max(worst);
        }
    }
    (smooth, sine, square, folds)
}

fn mesh_text(
    body: &Body,
    k: f64,
    tol: &Tolerance,
    deep: bool,
    far: f64,
    flags: &mut Vec<String>,
) -> String {
    let params = TessParams {
        chordal_tolerance: 1e-2 * k,
        ..TessParams::default()
    };
    let mesh = match tessellate_body(body, &params) {
        Ok(m) => m,
        Err(e) => {
            flags.push("mesh".into());
            return format!("mesh error {e}");
        }
    };
    let (closed, mesh_volume) = match mesh.weld() {
        Ok(w) => (w.is_closed(), w.volume()),
        Err(n) => {
            flags.push("weld".into());
            return format!("weld failed {n}");
        }
    };
    let (volume, area) = match mass_properties(body) {
        Ok(m) => (m.volume, m.area),
        Err(_) => (f64::NAN, f64::NAN),
    };
    let bound = area * 1e-2 * k;
    if !closed {
        flags.push("open mesh".into());
    }
    // A mesh's volume is summed from the origin: far from it the sum's
    // own rounding (the cube of the distance, in units in the last place)
    // is more than the bound, and says nothing of the mesh.
    let summed = 1e-15 * far * far * far;
    if summed <= bound && !((mesh_volume - volume).abs() <= bound) {
        flags.push("mesh volume".into());
    }
    let crossing = if deep {
        match body_self_intersections(body, &SelfCheckParams::new(tol.linear)) {
            Ok(c) if c.is_clean() => "clean".to_string(),
            Ok(c) => {
                flags.push("self-crossing".into());
                format!("NOT clean ({} certain)", c.certain_crossings)
            }
            Err(e) => format!("selfcheck error {e}"),
        }
    } else {
        "-".to_string()
    };
    format!(
        "mesh closed {closed} off/bound {:.2e} self {crossing}",
        (mesh_volume - volume).abs() / bound
    )
}

/// One line for a fillet asked: refused in its words, or built and held
/// to `want` (the change of volume and area at scale 1) and the rest.
fn report(
    what: &str,
    made: &Result<FilletResult, KernelError>,
    before: &Body,
    want: Option<(f64, f64)>,
    k: f64,
    tol: &Tolerance,
    specs: &[Spec],
    ms: u128,
    deep: bool,
) {
    let made = match made {
        Ok(m) => m,
        Err(e) => {
            let said = e.to_string();
            assert!(
                !said.contains("a bug in 3DCraft") && !said.contains("lost track"),
                "{what}: refused in the words of a bug: {said}"
            );
            println!("{what} | refused | {said} | {ms} ms");
            return;
        }
    };
    let mut flags: Vec<String> = Vec::new();
    let defects = check(&made.body, tol);
    if !defects.is_empty() {
        flags.push(format!("check {:?}", defects.first()));
    }
    let measured = match (mass_properties(before), mass_properties(&made.body)) {
        (Ok(b), Ok(a)) => match want {
            Some((dv, da)) => {
                let ev = b.volume + dv * k * k * k;
                let ea = b.area + da * k * k;
                let rv = (a.volume - ev).abs() / a.volume.abs();
                let ra = (a.area - ea).abs() / a.area.abs();
                if !(rv <= 1e-9) || !(ra <= 1e-9) {
                    flags.push("closed form".into());
                }
                format!(
                    "vol rel {rv:.2e} area rel {ra:.2e} (dv {:.6e} want {:.6e})",
                    (a.volume - b.volume) / (k * k * k),
                    dv
                )
            }
            None => format!(
                "vol {:.9e} area {:.9e} dv {:.6e}",
                a.volume,
                a.area,
                (a.volume - b.volume) / (k * k * k)
            ),
        },
        (b, a) => {
            flags.push("measure".into());
            format!("measure failed {} {}", b.is_err(), a.is_err())
        }
    };
    let mut kinds: BTreeMap<&str, usize> = BTreeMap::new();
    let mut off = 0.0_f64;
    for (face, source) in made.body.faces.iter().zip(&made.faces) {
        if matches!(source, FilletFace::Fillet(_)) {
            *kinds.entry(face.surface.kind()).or_default() += 1;
            if matches!(face.surface, Surface::Nurbs(_) | Surface::Torus(_)) && !specs.is_empty() {
                off = off.max(torus_off(&face.surface, specs));
            }
        }
    }
    // Far from the origin a point is known to a few units in the last
    // place of its coordinates, whatever the scale.
    let far = made.body.vertices.first().map_or(0.0, |v| v.point.length());
    if !(off <= (1e-10 * k).max(16.0 * f64::EPSILON * far)) {
        flags.push("off the torus".into());
    }
    let (smooth, sine, square, folds) = seams(made);
    // A face on a ball's torus is tangent to its neighbours to rounding.
    // One with no torus to hold it to (a rolling ball's round, whose face
    // is fitted) is tangent to what the fit leaves: 3.6e-6 as the review
    // measured it.
    let tangent = if specs.is_empty() { 1e-5 } else { 1e-8 };
    if !(sine <= tangent) || folds > 0 {
        flags.push("crease".into());
    }
    let mesh = mesh_text(&made.body, k, tol, deep, far, &mut flags);
    let flag = if flags.is_empty() {
        String::new()
    } else {
        format!(" FLAG {flags:?}")
    };
    assert!(
        flags.is_empty(),
        "{what}: built, and not what it should be: {flags:?} | {measured} | torus off/k {:.2e} | sine {sine:.2e} folds {folds} | {mesh}",
        off / k
    );
    println!(
        "{what} | built | {measured} | faces {} kinds {kinds:?} torus off/k {:.2e} | seams smooth {smooth} sine {sine:.2e} square {square} folds {folds} | {mesh} | {ms} ms{flag}",
        made.body.faces.len(),
        off / k
    );
}

fn run_case(
    what: &str,
    part: &Body,
    edges: &[EdgeId],
    r: f64,
    k: f64,
    tol: &Tolerance,
    want: Option<(f64, f64)>,
    specs: &[Spec],
    deep: bool,
) -> Option<FilletResult> {
    assert!(!edges.is_empty(), "{what}: no edge");
    let request: Vec<FilletEdge> = edges
        .iter()
        .map(|e| FilletEdge {
            edge: *e,
            radius: r * k,
        })
        .collect();
    let t = Instant::now();
    let made = fillet(part, &request, tol);
    let ms = t.elapsed().as_millis();
    report(what, &made, part, want, k, tol, specs, ms, deep);
    made.ok()
}

/// The same, on `part` turned by [`turn`].
fn run_turned(
    what: &str,
    part: &Body,
    edges: &[EdgeId],
    r: f64,
    k: f64,
    tol: &Tolerance,
    want: Option<(f64, f64)>,
    specs: &[Spec],
) {
    let t = turn();
    match part.transformed(&t) {
        Ok(turned) => {
            let specs = turned_specs(specs, &t);
            run_case(
                &format!("{what} TURNED"),
                &turned,
                edges,
                r,
                k,
                tol,
                want,
                &specs,
                false,
            );
        }
        Err(e) => panic!("{what} TURNED | setup {e:?}"),
    }
}

/// The circular edges of radius `radius` about `centre` (scale 1).
fn circle_edges(body: &Body, k: f64, centre: [f64; 3], radius: f64) -> Vec<EdgeId> {
    circle_edges_at(
        body,
        Vec3::new(centre[0], centre[1], centre[2]) * k,
        radius * k,
        1e-6 * k,
    )
}

fn circle_edges_at(body: &Body, c: Vec3, radius: f64, slack: f64) -> Vec<EdgeId> {
    let mut found = Vec::new();
    for (i, e) in body.edges.iter().enumerate() {
        if let Curve3::Circle(circle) = &e.curve {
            let off = circle.frame().origin().distance(c) + (circle.radius() - radius).abs();
            if off <= slack {
                found.push(EdgeId(i as u32));
            }
        }
    }
    found
}

fn edge_near(body: &Body, k: f64, middle: [f64; 3]) -> EdgeId {
    let target = Vec3::new(middle[0], middle[1], middle[2]) * k;
    let mut best = (f64::INFINITY, 0usize);
    for (i, e) in body.edges.iter().enumerate() {
        let d = e.curve.eval(0.5 * (e.range.0 + e.range.1)).distance(target);
        if d < best.0 {
            best = (d, i);
        }
    }
    EdgeId(best.1 as u32)
}

/// The flat face whose plane passes through `point` (scale 1).
fn plane_face_near(body: &Body, k: f64, point: [f64; 3]) -> Option<FaceId> {
    let target = Vec3::new(point[0], point[1], point[2]) * k;
    for (i, f) in body.faces.iter().enumerate() {
        if let Surface::Plane(plane) = &f.surface {
            let d = (target - plane.frame().origin())
                .dot(plane.frame().z())
                .abs();
            if d <= 1e-9 * k {
                return Some(FaceId(i as u32));
            }
        }
    }
    None
}

fn chain_of(body: &Body, k: f64, on: [f64; 3], face_at: [f64; 3]) -> Option<Vec<EdgeId>> {
    let front = edge_near(body, k, on);
    let face = plane_face_near(body, k, face_at)?;
    match tangent_chain(body, front, face) {
        Ok(Some(c)) => Some(c.into_iter().map(|(e, _)| e).collect()),
        other => panic!("chain not found: {:?}", other.map(|o| o.map(|c| c.len()))),
    }
}

/// My closed form against one worked by hand, and its arc against
/// Simpson's rule.
#[test]
fn pappus_of_my_own_against_a_hand_worked_rim_and_simpson() {
    let (rr, r) = (1.0, 0.75);
    let s = sec([rr, 3.0], [-1.0, 0.0], [0.0, -1.0], r, 2.0 * PI);
    let square = 2.0 * PI * (r * r) * (rr - r / 2.0);
    let quarter = 2.0 * PI * (PI * r * r / 4.0) * (rr - r + 4.0 * r / (3.0 * PI));
    let face = 2.0 * PI * (PI * r / 2.0) * (rr - r + 2.0 * r / PI);
    let bands = PI * (rr * rr - (rr - r) * (rr - r)) + 2.0 * PI * rr * r;
    println!(
        "self-check square rim: volume {:.15e} hand {:.15e} | face {:.15e} hand {:.15e} | bands {:.15e} hand {:.15e}",
        s.volume,
        square - quarter,
        s.face,
        face,
        s.bands,
        bands
    );
    for (rim, b1, b2, r) in [
        ([1.0, 0.0], [-1.0, 0.0], [-1.0, 6.0], 0.7),
        ([0.5, 1.0], [0.0, 1.0], [-0.5, -0.3], 0.4),
        ([1.0, 0.0], [-1.0, 0.0], [-1.0, 0.4], 0.18),
    ] {
        let s = sec(rim, b1, b2, r, 2.0 * PI);
        let simpson = arc_simpson(s.centre[0], r, s.a1, s.sweep);
        println!(
            "self-check arc: closed {:.15e} simpson {:.15e} rel {:.2e}; centre {:?} feet {:?}",
            s.arc,
            simpson,
            ((s.arc - simpson) / simpson).abs(),
            s.centre,
            s.feet
        );
    }
}

fn counterbore(k: f64, tol: &Tolerance) -> Option<Body> {
    let plate = boxed(k, [-2.0, -2.0, 0.0], [2.0, 2.0, 2.0]);
    let hole = rod(k, [0.0, 0.0, -1.0], 0.3, 4.0);
    let bore = rod(k, [0.0, 0.0, 1.2], 1.0, 2.0);
    let a = boolean(&plate, &hole, BooleanOp::Subtract, tol).ok()?.body;
    Some(boolean(&a, &bore, BooleanOp::Subtract, tol).ok()?.body)
}

/// A counterbore's floor: a concave rim of radius 1 whose face across is
/// an annulus down to the through hole of 0.3. Past half the radius the
/// ball's torus reaches its axis; past 0.7 the border runs into the hole.
#[test]
fn a_counterbores_floor_rim_concave_on_an_annulus() {
    for k in SCALES {
        let tol = tolerance(k);
        let Some(part) = counterbore(k, &tol) else {
            panic!("counterbore k {k} | setup failed");
        };
        let edges = circle_edges(&part, k, [0.0, 0.0, 1.2], 1.0);
        for r in [0.45, 0.55, 0.65, 0.69, 0.72] {
            let s = sec([1.0, 1.2], [-1.0, 0.0], [0.0, 1.0], r, 2.0 * PI);
            let specs = [spec(Vec3::ZERO, &s, r, k)];
            let want = Some((s.volume, s.face - s.bands));
            let what = format!("counterbore floor r {r} k {k} edges {}", edges.len());
            run_case(&what, &part, &edges, r, k, &tol, want, &specs, k == 1.0);
            if k == 1.0 {
                run_turned(&what, &part, &edges, r, k, &tol, want, &specs);
            }
        }
    }
}

/// Rims of cones: a steep cone's base (80.5°), its frustum's top, a
/// shallow cone's base (21.8°), and the concave rim of a drill point (a
/// blind hole with a cone at its bottom, 121°).
#[test]
fn cone_rims_steep_and_shallow_and_a_drill_point() {
    for k in SCALES {
        let tol = tolerance(k);
        let deep = k == 1.0;
        let steep = spike(k, [0.0; 3], 1.0, 6.0);
        let edges = circle_edges(&steep, k, [0.0; 3], 1.0);
        for r in [0.4, 0.5, 0.7, 0.84] {
            let s = sec([1.0, 0.0], [-1.0, 0.0], [-1.0, 6.0], r, 2.0 * PI);
            let specs = [spec(Vec3::ZERO, &s, r, k)];
            let want = Some((-s.volume, s.face - s.bands));
            let what = format!(
                "steep cone base r {r} k {k} (centre {:.4} from the axis)",
                s.centre[0]
            );
            run_case(&what, &steep, &edges, r, k, &tol, want, &specs, deep);
            if k == 1.0 {
                run_turned(&what, &steep, &edges, r, k, &tol, want, &specs);
            }
        }
        let above = boxed(k, [-2.0, -2.0, 3.0], [2.0, 2.0, 7.0]);
        match boolean(&steep, &above, BooleanOp::Subtract, &tol) {
            Ok(f) => {
                let frustum = f.body;
                let edges = circle_edges(&frustum, k, [0.0, 0.0, 3.0], 0.5);
                for r in [0.3, 0.45, 0.55] {
                    let s = sec([0.5, 3.0], [-1.0, 0.0], [0.5, -3.0], r, 2.0 * PI);
                    let specs = [spec(Vec3::ZERO, &s, r, k)];
                    let want = Some((-s.volume, s.face - s.bands));
                    let what = format!(
                        "steep frustum top r {r} k {k} (centre {:.4} from the axis)",
                        s.centre[0]
                    );
                    run_case(&what, &frustum, &edges, r, k, &tol, want, &specs, deep);
                }
            }
            Err(e) => panic!("steep frustum k {k} | setup {e}"),
        }
        let shallow = spike(k, [0.0; 3], 1.0, 0.4);
        let edges = circle_edges(&shallow, k, [0.0; 3], 1.0);
        for r in [0.15, 0.17, 0.18, 0.19] {
            let s = sec([1.0, 0.0], [-1.0, 0.0], [-1.0, 0.4], r, 2.0 * PI);
            let specs = [spec(Vec3::ZERO, &s, r, k)];
            let want = Some((-s.volume, s.face - s.bands));
            let what = format!(
                "shallow cone base r {r} k {k} (centre {:.4}, foot {:.4} from the axis)",
                s.centre[0], s.feet[0][0]
            );
            run_case(&what, &shallow, &edges, r, k, &tol, want, &specs, deep);
            if k == 1.0 {
                run_turned(&what, &shallow, &edges, r, k, &tol, want, &specs);
            }
        }
        let plate = boxed(k, [-2.0, -2.0, 0.0], [2.0, 2.0, 2.0]);
        let shaft = rod(k, [0.0, 0.0, 1.0], 0.5, 2.0);
        let point = spike(k, [0.0, 0.0, 1.0], 0.5, -0.3);
        let drilled = boolean(&shaft, &point, BooleanOp::Union, &tol)
            .and_then(|drill| boolean(&plate, &drill.body, BooleanOp::Subtract, &tol));
        match drilled {
            Ok(d) => {
                let part = d.body;
                let edges = circle_edges(&part, k, [0.0, 0.0, 1.0], 0.5);
                for r in [0.2, 0.3, 0.4, 0.45] {
                    let s = sec([0.5, 1.0], [0.0, 1.0], [-0.5, -0.3], r, 2.0 * PI);
                    let specs = [spec(Vec3::ZERO, &s, r, k)];
                    let want = Some((s.volume, s.face - s.bands));
                    let what = format!(
                        "drill point rim r {r} k {k} edges {} (centre {:.4} from the axis)",
                        edges.len(),
                        s.centre[0]
                    );
                    run_case(&what, &part, &edges, r, k, &tol, want, &specs, deep);
                    if k == 1.0 {
                        run_turned(&what, &part, &edges, r, k, &tol, want, &specs);
                    }
                }
            }
            Err(e) => panic!("drill point k {k} | setup {e}"),
        }
    }
}

/// A rounded pocket's floor rim: a concave chain of four lines and four
/// arcs (the pocket's corners rounded 2), rounded past half the corners'
/// radius. Along the lines `(1 − π/4) r²` is added, at the corners
/// together one whole concave rim of radius 2.
#[test]
fn a_rounded_pockets_floor_rim_a_concave_chain() {
    for k in SCALES {
        let tol = tolerance(k);
        let pocket = boxed(k, [2.0, 2.0, 1.0], [12.0, 10.0, 5.0]);
        let corners: Vec<FilletEdge> = [
            [2.0, 2.0, 3.0],
            [12.0, 2.0, 3.0],
            [2.0, 10.0, 3.0],
            [12.0, 10.0, 3.0],
        ]
        .iter()
        .map(|m| FilletEdge {
            edge: edge_near(&pocket, k, *m),
            radius: 2.0 * k,
        })
        .collect();
        let rounded = match fillet(&pocket, &corners, &tol) {
            Ok(r) => r.body,
            Err(e) => {
                panic!("pocket k {k} | setup {e}");
            }
        };
        let plate = boxed(k, [0.0, 0.0, 0.0], [14.0, 12.0, 3.0]);
        let part = match boolean(&plate, &rounded, BooleanOp::Subtract, &tol) {
            Ok(c) => c.body,
            Err(e) => {
                panic!("pocket k {k} | setup {e}");
            }
        };
        let Some(chain) = chain_of(&part, k, [7.0, 2.0, 1.0], [7.0, 6.0, 1.0]) else {
            continue;
        };
        for r in [0.8, 1.2, 1.5, 1.8] {
            let s = sec([2.0, 1.0], [-1.0, 0.0], [0.0, 1.0], r, 2.0 * PI);
            let straight = 20.0;
            let dv = (1.0 - PI / 4.0) * r * r * straight + s.volume;
            let da = (PI * r / 2.0 - 2.0 * r) * straight + s.face - s.bands;
            let specs: Vec<Spec> = [[4.0, 4.0], [10.0, 4.0], [4.0, 8.0], [10.0, 8.0]]
                .iter()
                .map(|c| spec(Vec3::new(c[0], c[1], 0.0) * k, &s, r, k))
                .collect();
            let what = format!("pocket floor chain r {r} k {k} edges {}", chain.len());
            run_case(
                &what,
                &part,
                &chain,
                r,
                k,
                &tol,
                Some((dv, da)),
                &specs,
                k == 1.0,
            );
            if k == 1.0 {
                run_turned(&what, &part, &chain, r, k, &tol, Some((dv, da)), &specs);
            }
        }
    }
}

/// "Round a box in two steps", a box of other proportions (12 × 7 × 5,
/// upright rounds 3, so 1 straight on the short sides), and radii on top
/// far from and near the first rounds' (2.8: the ball's centre within a
/// tenth of its radius of each round's axis).
#[test]
fn a_box_rounded_in_two_steps_of_other_proportions() {
    for k in SCALES {
        let tol = tolerance(k);
        let block = boxed(k, [0.0; 3], [12.0, 7.0, 5.0]);
        let uprights: Vec<FilletEdge> = [
            [0.0, 0.0, 2.5],
            [12.0, 0.0, 2.5],
            [0.0, 7.0, 2.5],
            [12.0, 7.0, 2.5],
        ]
        .iter()
        .map(|m| FilletEdge {
            edge: edge_near(&block, k, *m),
            radius: 3.0 * k,
        })
        .collect();
        let first = match fillet(&block, &uprights, &tol) {
            Ok(r) => r.body,
            Err(e) => {
                panic!("box 12x7x5 k {k} | setup {e}");
            }
        };
        let Some(chain) = chain_of(&first, k, [6.0, 0.0, 5.0], [6.0, 3.5, 5.0]) else {
            continue;
        };
        for r in [1.6, 2.2, 2.7, 2.8] {
            let s = sec([3.0, 5.0], [-1.0, 0.0], [0.0, -1.0], r, 2.0 * PI);
            let straight = 14.0;
            let dv = -((1.0 - PI / 4.0) * r * r * straight + s.volume);
            let da = (PI * r / 2.0 - 2.0 * r) * straight + s.face - s.bands;
            let specs: Vec<Spec> = [[3.0, 3.0], [9.0, 3.0], [3.0, 4.0], [9.0, 4.0]]
                .iter()
                .map(|c| spec(Vec3::new(c[0], c[1], 0.0) * k, &s, r, k))
                .collect();
            let what = format!("box 12x7x5 top chain r {r} k {k} edges {}", chain.len());
            run_case(
                &what,
                &first,
                &chain,
                r,
                k,
                &tol,
                Some((dv, da)),
                &specs,
                k == 1.0,
            );
            run_turned(&what, &first, &chain, r, k, &tol, Some((dv, da)), &specs);
        }
    }
}

/// A rod's rim within a tolerance or two of half its radius, where the
/// branch hands the section from `revolve`'s ring torus to the spline.
#[test]
fn a_rods_rim_within_a_tolerance_or_two_of_the_horn() {
    for k in SCALES {
        let tol = tolerance(k);
        let part = rod(k, [0.0; 3], 1.0, 3.0);
        let edges = circle_edges(&part, k, [0.0, 0.0, 3.0], 1.0);
        for r in [
            0.5 - 2.0e-6,
            0.5 - 0.85e-6,
            0.5 - 0.75e-6,
            0.5 - 0.6e-6,
            0.5 - 0.1e-6,
            0.5,
            0.5 + 0.6e-6,
        ] {
            let s = sec([1.0, 3.0], [-1.0, 0.0], [0.0, -1.0], r, 2.0 * PI);
            let specs = [spec(Vec3::ZERO, &s, r, k)];
            let what = format!(
                "horn rod r {r:.9} k {k} (centre − r = {:.2} tol)",
                (1.0 - 2.0 * r) / 1e-6
            );
            run_case(
                &what,
                &part,
                &edges,
                r,
                k,
                &tol,
                Some((-s.volume, s.face - s.bands)),
                &specs,
                false,
            );
        }
    }
}

/// Just inside and just outside the band near the axis (the border's
/// sagitta sixteen tolerances), and between it and the rod's radius.
#[test]
fn a_rods_rim_at_the_edge_of_the_band_near_the_axis() {
    let q: f64 = 32.0 * 1e-6;
    let rb = (2.0 + q - (q * (4.0 + q)).sqrt()) / 2.0;
    for k in SCALES {
        let tol = tolerance(k);
        let part = rod(k, [0.0; 3], 1.0, 3.0);
        let edges = circle_edges(&part, k, [0.0, 0.0, 3.0], 1.0);
        for r in [
            rb * (1.0 - 1e-3),
            rb * (1.0 - 1e-5),
            rb * (1.0 - 1e-8),
            rb * (1.0 + 1e-8),
            rb * (1.0 + 1e-5),
            0.9999,
        ] {
            let s = sec([1.0, 3.0], [-1.0, 0.0], [0.0, -1.0], r, 2.0 * PI);
            let specs = [spec(Vec3::ZERO, &s, r, k)];
            let sag = (1.0 - r) * (1.0 - r) / (2.0 * r) / 1e-6;
            let what = format!("band rod r {r:.9} k {k} (sagitta {sag:.3} tol, band at {rb:.9})");
            run_case(
                &what,
                &part,
                &edges,
                r,
                k,
                &tol,
                Some((-s.volume, s.face - s.bands)),
                &specs,
                false,
            );
        }
    }
}

/// A domed pin far from the origin at the default tolerance (1e-6, its
/// coordinates up to 2e6): built right or refused, and cut in half.
#[test]
fn a_domed_pin_far_from_the_origin() {
    let tol = Tolerance::new(1e-6, 1e-9).unwrap();
    for far in [[1e4, -2e4, 5e3], [1e5, -2e5, 5e4], [1e6, -2e6, 5e5]] {
        let base = Vec3::new(far[0], far[1], far[2]);
        let Some(frame) = Frame::WORLD.at(base) else {
            continue;
        };
        let Ok(part) = primitives::cylinder(&frame, 1.0, 3.0) else {
            continue;
        };
        let edges = circle_edges_at(&part, base + Vec3::new(0.0, 0.0, 3.0), 1.0, 1e-6);
        for r in [0.4, 0.75] {
            let s = sec([1.0, 3.0], [-1.0, 0.0], [0.0, -1.0], r, 2.0 * PI);
            let specs = [spec(base, &s, r, 1.0)];
            let what = format!("far pin at {far:?} r {r}");
            let made = run_case(
                &what,
                &part,
                &edges,
                r,
                1.0,
                &tol,
                Some((-s.volume, s.face - s.bands)),
                &specs,
                false,
            );
            if let Some(made) = made {
                let whole = mass_properties(&made.body)
                    .map(|m| m.volume)
                    .unwrap_or(f64::NAN);
                let Some(plane) = Frame::from_z(base, Vec3::new(1.0, 0.3, 0.0)) else {
                    continue;
                };
                match keep_below(&made.body, &plane, &tol, &BooleanOptions::default()) {
                    Ok(Kept::Cut(cut)) => {
                        let half = mass_properties(&cut.body)
                            .map(|m| m.volume)
                            .unwrap_or(f64::NAN);
                        // (The review measured 5e-12.)
                        assert_eq!(check(&cut.body, &tol), [], "{what}, cut through the axis");
                        assert!(
                            ((half - whole / 2.0) / whole).abs() <= 1e-9,
                            "{what}: the half by a plane through the axis is {half} of {whole}"
                        );
                    }
                    Ok(Kept::Whole) => panic!("{what}: a plane through the axis cut nothing"),
                    Err(e) => println!("{what} cut through the axis | refused | {e}"),
                }
            }
        }
    }
}

/// `∫∫ f(ρ) dA` over the disc of radius `rd` about `(cx, 0)`, ρ the
/// distance from the origin: Simpson across, the trapezoid round.
fn disc_integral(cx: f64, rd: f64, ns: u32, nt: u32, f: &dyn Fn(f64) -> f64) -> f64 {
    let hs = rd / f64::from(ns);
    let mut total = 0.0;
    for i in 0..=ns {
        let s = hs * f64::from(i);
        let w = if i == 0 || i == ns {
            1.0
        } else if i % 2 == 1 {
            4.0
        } else {
            2.0
        };
        let mut ring = 0.0;
        for j in 0..nt {
            let t = 2.0 * PI * f64::from(j) / f64::from(nt);
            let (st, ct) = t.psin_cos();
            ring += f((cx + s * ct).phypot(s * st));
        }
        total += w * s * ring * (2.0 * PI / f64::from(nt));
    }
    total * hs / 3.0
}

/// Holes drilled down through a domed pin (radius 1, height 3, rounded
/// 0.75): on its axis through the flat, through the round's flank, and
/// across the flat's edge; each against the volume under the dome inside
/// the drill (quadrature of the pin's height, written here). Then a sharp
/// edge cut across the round and rounded.
#[test]
fn holes_through_a_dome_and_a_round_on_a_cut_across_it() {
    let r = 0.75;
    let height = |rho: f64| {
        if rho <= 1.0 - r {
            3.0
        } else {
            let d = rho - (1.0 - r);
            3.0 - r + (r * r - d * d).max(0.0).sqrt()
        }
    };
    for k in SCALES {
        let tol = tolerance(k);
        let part = rod(k, [0.0; 3], 1.0, 3.0);
        let edges = circle_edges(&part, k, [0.0, 0.0, 3.0], 1.0);
        let Some(edge) = edges.first() else {
            continue;
        };
        let dome = match fillet(
            &part,
            &[FilletEdge {
                edge: *edge,
                radius: r * k,
            }],
            &tol,
        ) {
            Ok(m) => m.body,
            Err(e) => {
                panic!("dome k {k} | setup {e}");
            }
        };
        let v0 = mass_properties(&dome).map(|m| m.volume).unwrap_or(f64::NAN);
        for (what, cx, rd) in [
            ("on the axis", 0.0, 0.1),
            ("through the round", 0.6, 0.2),
            ("across the flat's edge", 0.2, 0.15),
        ] {
            let drill = rod(k, [cx, 0.0, 1.0], rd, 5.0);
            let removed = disc_integral(cx, rd, 1000, 2000, &|rho| height(rho) - 1.0);
            let finer = disc_integral(cx, rd, 2000, 4000, &|rho| height(rho) - 1.0);
            let t = Instant::now();
            match boolean(&dome, &drill, BooleanOp::Subtract, &tol) {
                Ok(cut) => {
                    let v = mass_properties(&cut.body)
                        .map(|m| m.volume)
                        .unwrap_or(f64::NAN);
                    let want = v0 - removed * k * k * k;
                    let mut flags = Vec::new();
                    let defects = check(&cut.body, &tol).len();
                    let mesh = mesh_text(&cut.body, k, &tol, k == 1.0, 0.0, &mut flags);
                    // The hole's rim through the round is a marched
                    // curve: the body is right to the tolerance times its
                    // area, 2e-6 of the volume here (the review measured
                    // 1.3e-9 through the round, 2.4e-11 across the flat's
                    // edge and 2e-16 on the axis; the quadrature's own
                    // error is its two steps' difference).
                    assert_eq!(defects, 0, "drill {what} at scale {k}");
                    assert!(
                        flags.is_empty(),
                        "drill {what} at scale {k}: {flags:?} | {mesh}"
                    );
                    assert!(
                        ((v - want) / v0).abs() <= 1e-7 + ((removed - finer) / v0).abs(),
                        "drill {what} at scale {k}: {v} is not {want}"
                    );
                    println!(
                        "drill {what} k {k} | vol rel {:.2e} (quadrature's own {:.2e}) | {mesh} | {} ms",
                        ((v - want) / v0).abs(),
                        ((removed - finer) / v0).abs(),
                        t.elapsed().as_millis()
                    );
                }
                Err(e) => println!("drill {what} k {k} | refused | {e}"),
            }
        }
        // Cut across the round by the plane x = 0.5, keeping x < 0.5, and
        // the sharp edge where the plane meets the round rounded.
        let Some(plane) = Frame::from_z(Vec3::new(0.5, 0.0, 0.0) * k, Vec3::X) else {
            continue;
        };
        let cut = match keep_below(&dome, &plane, &tol, &BooleanOptions::default()) {
            Ok(Kept::Cut(c)) => c.body,
            other => {
                panic!("dome cut x=0.5 k {k} | {:?}", other.err());
            }
        };
        let z = 3.0 - r + (r * r - 0.25 * 0.25).sqrt();
        let sharp = edge_near(&cut, k, [0.5, 0.0, z]);
        for rf in [0.02, 0.05] {
            run_case(
                &format!("round on the cut across the dome rf {rf} k {k}"),
                &cut,
                &[sharp],
                rf,
                k,
                &tol,
                None,
                &[],
                k == 1.0,
            );
        }
    }
}

/// Arcs with ends: a rod less a quarter (an arc of 270° ending square in
/// two flat sides), and a D-shaped rod (an arc ending on a flat side that
/// is not square to it).
#[test]
fn arcs_with_ends_square_and_not() {
    for k in SCALES {
        let tol = tolerance(k);
        let part = rod(k, [0.0; 3], 1.0, 3.0);
        let quarter = boxed(k, [0.0, 0.0, -1.0], [2.0, 2.0, 4.0]);
        match boolean(&part, &quarter, BooleanOp::Subtract, &tol) {
            Ok(three) => {
                let three = three.body;
                let edges = circle_edges(&three, k, [0.0, 0.0, 3.0], 1.0);
                for r in [0.4, 0.6, 0.8] {
                    let s = sec([1.0, 3.0], [-1.0, 0.0], [0.0, -1.0], r, 1.5 * PI);
                    let specs = [spec(Vec3::ZERO, &s, r, k)];
                    let dv = -s.volume;
                    let da = s.face - s.bands - 2.0 * r * r * (1.0 - PI / 4.0);
                    let what = format!("three-quarter rod r {r} k {k} edges {}", edges.len());
                    run_case(
                        &what,
                        &three,
                        &edges,
                        r,
                        k,
                        &tol,
                        Some((dv, da)),
                        &specs,
                        k == 1.0,
                    );
                    if k == 1.0 {
                        run_turned(&what, &three, &edges, r, k, &tol, Some((dv, da)), &specs);
                    }
                }
            }
            Err(e) => panic!("three-quarter rod k {k} | setup {e}"),
        }
        let Some(plane) = Frame::from_z(Vec3::new(0.3, 0.0, 0.0) * k, Vec3::X) else {
            continue;
        };
        match keep_below(&part, &plane, &tol, &BooleanOptions::default()) {
            Ok(Kept::Cut(d)) => {
                let d = d.body;
                let arcs = circle_edges(&d, k, [0.0, 0.0, 3.0], 1.0);
                let line = edge_near(&d, k, [0.3, 0.0, 3.0]);
                for r in [0.4, 0.6] {
                    run_case(
                        &format!("D rod arc alone r {r} k {k} edges {}", arcs.len()),
                        &d,
                        &arcs,
                        r,
                        k,
                        &tol,
                        None,
                        &[],
                        false,
                    );
                    let mut both = arcs.clone();
                    both.push(line);
                    run_case(
                        &format!("D rod arc and line r {r} k {k}"),
                        &d,
                        &both,
                        r,
                        k,
                        &tol,
                        None,
                        &[],
                        false,
                    );
                }
            }
            other => panic!("D rod k {k} | setup {:?}", other.err()),
        }
    }
}

/// Round 2. A rim of two and of three arcs (closed chains of arcs whose
/// balls' tori reach their axis: joined at every joint), in the world
/// frame and a turned one.
#[test]
fn round2_a_rim_of_arcs_rounded_past_half_its_radius() {
    let p = |deg: f64| {
        let (s, c) = deg.to_radians().psin_cos();
        [c, s]
    };
    for k in SCALES {
        let tol = tolerance(k);
        let sets = [
            (
                "two arcs",
                vec![
                    arc(1, [0.0, 0.0], [1.0, 0.0], [-1.0, 0.0]),
                    arc(2, [0.0, 0.0], [-1.0, 0.0], [1.0, 0.0]),
                ],
            ),
            (
                "three arcs",
                vec![
                    arc(1, [0.0, 0.0], p(0.0), p(120.0)),
                    arc(2, [0.0, 0.0], p(120.0), p(240.0)),
                    arc(3, [0.0, 0.0], p(240.0), p(0.0)),
                ],
            ),
        ];
        for (name, curves) in &sets {
            for (fi, frame) in frames(k).iter().enumerate() {
                let Ok(profiles) = detect_profiles(&scale_curves(curves, k), &tol) else {
                    panic!("{name} k {k} | no profile");
                };
                let part = match extrude(&profiles, frame, 0.0, 3.0 * k, &tol) {
                    Ok(m) => m.body,
                    Err(e) => {
                        panic!("{name} k {k} | extrude {e}");
                    }
                };
                let edges = circle_edges_at(&part, frame.point(0.0, 0.0, 3.0 * k), k, 1e-6 * k);
                for r in [0.4, 0.6, 0.75, 0.9] {
                    let s = sec([1.0, 3.0], [-1.0, 0.0], [0.0, -1.0], r, 2.0 * PI);
                    let specs = [Spec {
                        origin: frame.origin(),
                        axis: frame.z(),
                        c: s.centre[0] * k,
                        h: s.centre[1] * k,
                        r: r * k,
                    }];
                    let what = format!(
                        "round2 {name} rim r {r} k {k} frame {fi} edges {}",
                        edges.len()
                    );
                    run_case(
                        &what,
                        &part,
                        &edges,
                        r,
                        k,
                        &tol,
                        Some((-s.volume, s.face - s.bands)),
                        &specs,
                        false,
                    );
                }
            }
        }
    }
}

/// Round 2. A rod with a cone on top (a convex rim between a cylinder and
/// a cone, 135°), and a countersunk hole's rim between its cone and its
/// bore (concave, 135°).
#[test]
fn round2_rims_between_a_cylinder_and_a_cone() {
    for k in SCALES {
        let tol = tolerance(k);
        let deep = k == 1.0;
        let body = rod(k, [0.0; 3], 1.0, 3.0);
        let tip = spike(k, [0.0, 0.0, 3.0], 1.0, 1.0);
        match boolean(&body, &tip, BooleanOp::Union, &tol) {
            Ok(u) => {
                let part = u.body;
                let edges = circle_edges(&part, k, [0.0, 0.0, 3.0], 1.0);
                for r in [0.4, 0.6, 0.8, 0.95] {
                    let s = sec([1.0, 3.0], [-1.0, 1.0], [0.0, -1.0], r, 2.0 * PI);
                    let specs = [spec(Vec3::ZERO, &s, r, k)];
                    let what = format!(
                        "round2 pointed rod rim r {r} k {k} edges {} (centre {:.4})",
                        edges.len(),
                        s.centre[0]
                    );
                    let want = Some((-s.volume, s.face - s.bands));
                    run_case(&what, &part, &edges, r, k, &tol, want, &specs, deep);
                    if k == 1.0 {
                        run_turned(&what, &part, &edges, r, k, &tol, want, &specs);
                    }
                }
            }
            Err(e) => panic!("round2 pointed rod k {k} | setup {e}"),
        }
        let plate = boxed(k, [-2.0, -2.0, 0.0], [2.0, 2.0, 2.0]);
        let bore = rod(k, [0.0, 0.0, -1.0], 0.3, 4.0);
        let sink = spike(k, [0.0, 0.0, 2.5], 1.3, -1.3);
        let sunk = boolean(&plate, &bore, BooleanOp::Subtract, &tol)
            .and_then(|a| boolean(&a.body, &sink, BooleanOp::Subtract, &tol));
        match sunk {
            Ok(c) => {
                let part = c.body;
                let edges = circle_edges(&part, k, [0.0, 0.0, 1.5], 0.3);
                for r in [0.1, 0.2, 0.25] {
                    let s = sec([0.3, 1.5], [0.0, -1.0], [1.0, 1.0], r, 2.0 * PI);
                    let specs = [spec(Vec3::ZERO, &s, r, k)];
                    let what = format!(
                        "round2 countersink rim r {r} k {k} edges {} (centre {:.4})",
                        edges.len(),
                        s.centre[0]
                    );
                    // Convex, the ball's centre away from the axis: the
                    // round takes material.
                    let want = Some((-s.volume, s.face - s.bands));
                    run_case(&what, &part, &edges, r, k, &tol, want, &specs, deep);
                    if k == 1.0 {
                        run_turned(&what, &part, &edges, r, k, &tol, want, &specs);
                    }
                }
            }
            Err(e) => panic!("round2 countersink k {k} | setup {e}"),
        }
    }
}

/// Round 2. A box whose upright edges are rounded 2 at one end and 3 at
/// the other, its top rim then rounded 1.2 (the arcs along the rounds of
/// 2 are pieces of tori that reach their axes, those along the rounds of
/// 3 ring tori: one chain of both) and 1.6 (all four reach).
#[test]
fn round2_a_box_whose_top_chain_mixes_both_kinds_of_arc() {
    for k in SCALES {
        let tol = tolerance(k);
        let block = boxed(k, [0.0; 3], [12.0, 9.0, 5.0]);
        let uprights: Vec<FilletEdge> = [
            ([0.0, 0.0, 2.5], 2.0),
            ([0.0, 9.0, 2.5], 2.0),
            ([12.0, 0.0, 2.5], 3.0),
            ([12.0, 9.0, 2.5], 3.0),
        ]
        .iter()
        .map(|(m, r)| FilletEdge {
            edge: edge_near(&block, k, *m),
            radius: r * k,
        })
        .collect();
        let first = match fillet(&block, &uprights, &tol) {
            Ok(r) => r.body,
            Err(e) => {
                panic!("round2 mixed box k {k} | setup {e}");
            }
        };
        let Some(chain) = chain_of(&first, k, [6.0, 0.0, 5.0], [6.0, 4.5, 5.0]) else {
            continue;
        };
        for r in [1.2, 1.6] {
            let small = sec([2.0, 5.0], [-1.0, 0.0], [0.0, -1.0], r, PI);
            let large = sec([3.0, 5.0], [-1.0, 0.0], [0.0, -1.0], r, PI);
            let straight = 7.0 + 7.0 + 5.0 + 3.0;
            let dv = -((1.0 - PI / 4.0) * r * r * straight + small.volume + large.volume);
            let da = (PI * r / 2.0 - 2.0 * r) * straight + small.face - small.bands + large.face
                - large.bands;
            let mut specs: Vec<Spec> = [[2.0, 2.0], [2.0, 7.0]]
                .iter()
                .map(|c| spec(Vec3::new(c[0], c[1], 0.0) * k, &small, r, k))
                .collect();
            specs.extend(
                [[9.0, 3.0], [9.0, 6.0]]
                    .iter()
                    .map(|c| spec(Vec3::new(c[0], c[1], 0.0) * k, &large, r, k)),
            );
            let what = format!(
                "round2 mixed box top chain r {r} k {k} edges {}",
                chain.len()
            );
            run_case(
                &what,
                &first,
                &chain,
                r,
                k,
                &tol,
                Some((dv, da)),
                &specs,
                k == 1.0,
            );
            run_turned(&what, &first, &chain, r, k, &tol, Some((dv, da)), &specs);
        }
    }
}

/// Round 3. A domed pin (rounded 0.75) cut by the plane x = 0.5, and the
/// sharp edges of the cut face that go on smoothly into each other (the
/// curve on the round and the lines on the wall) rounded as a chain: a
/// rolling ball along a border of the new spline face.
#[test]
fn round3_a_round_on_a_cut_across_the_dome_as_a_chain() {
    let r = 0.75;
    for k in SCALES {
        let tol = tolerance(k);
        let part = rod(k, [0.0; 3], 1.0, 3.0);
        let edges = circle_edges(&part, k, [0.0, 0.0, 3.0], 1.0);
        let Some(edge) = edges.first() else {
            continue;
        };
        let dome = match fillet(
            &part,
            &[FilletEdge {
                edge: *edge,
                radius: r * k,
            }],
            &tol,
        ) {
            Ok(m) => m.body,
            Err(e) => {
                panic!("round3 dome k {k} | setup {e}");
            }
        };
        let Some(plane) = Frame::from_z(Vec3::new(0.5, 0.0, 0.0) * k, Vec3::X) else {
            continue;
        };
        let cut = match keep_below(&dome, &plane, &tol, &BooleanOptions::default()) {
            Ok(Kept::Cut(c)) => c.body,
            other => {
                panic!("round3 cut k {k} | {:?}", other.err());
            }
        };
        let z = 3.0 - r + (r * r - 0.25 * 0.25).sqrt();
        let sharp = edge_near(&cut, k, [0.5, 0.0, z]);
        let Some(face) = plane_face_near(&cut, k, [0.5, 0.0, 1.0]) else {
            panic!("round3 k {k} | no cut face");
        };
        let chain: Vec<EdgeId> = match tangent_chain(&cut, sharp, face) {
            Ok(Some(c)) => c.into_iter().map(|(e, _)| e).collect(),
            other => {
                panic!(
                    "round3 chain k {k} | {:?}",
                    other.map(|o| o.map(|c| c.len()))
                );
            }
        };
        for rf in [0.02, 0.05] {
            run_case(
                &format!(
                    "round3 round on the cut across the dome, as a chain, rf {rf} k {k} edges {}",
                    chain.len()
                ),
                &cut,
                &chain,
                rf,
                k,
                &tol,
                None,
                &[],
                k == 1.0,
            );
        }
    }
}
