//! Faces with edges on, along, across and near the seams of surfaces that
//! close on themselves, spline and analytic (tori, cylinders, sphere
//! lunes), measured (`face_areas`) and as the measure read seams before
//! the seam's side (`measured_as_before`), against their closed forms, at
//! scales 1e-3, 1 and 1e3, in the world's frame and a turned one, both
//! senses (docs/design/topology.md › *A face along a seam*). Written by
//! the review of `check/measure-region` (2026-12-08, its probe
//! `check/review-measure-region` 0792a164), kept with its findings made
//! assertions: no face measured wrong; none refused that was measured
//! right before; and before, spline-torus faces measured wrong with no
//! error (the case meant). 780 faces, about 2 s.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::too_many_lines,
    clippy::type_complexity,
    clippy::too_many_arguments
)]

use craft3d_geom::{Circle, Curve3, Cylinder, Line, NurbsSurface, Sphere, Surface, Torus};
use craft3d_math::{Frame, Portable, Vec3};
use craft3d_topo::{
    Body, BodyKind, Coedge, EdgeId, LoopId, MassError, VertexId, face_areas, measured_as_before,
};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

fn unit_circle() -> (Vec<(f64, f64)>, Vec<f64>, Vec<f64>) {
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let points = vec![
        (1.0, 0.0),
        (1.0, 1.0),
        (0.0, 1.0),
        (-1.0, 1.0),
        (-1.0, 0.0),
        (-1.0, -1.0),
        (0.0, -1.0),
        (1.0, -1.0),
        (1.0, 0.0),
    ];
    let weights = vec![1.0, s, 1.0, s, 1.0, s, 1.0, s, 1.0];
    let knots = vec![
        0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0,
    ];
    (points, weights, knots)
}

fn spline_torus(frame: &Frame, big: f64, small: f64) -> Surface {
    let (circle, weights, knots) = unit_circle();
    let mut ctrl = Vec::new();
    let mut w = Vec::new();
    for (&(cu, su), &wu) in circle.iter().zip(&weights) {
        for (&(cv, sv), &wv) in circle.iter().zip(&weights) {
            let radius = big + small * cv;
            ctrl.push(frame.point(radius * cu, radius * su, small * sv));
            w.push(wu * wv);
        }
    }
    Surface::Nurbs(NurbsSurface::new(2, 2, knots.clone(), knots, 9, 9, ctrl, w).unwrap())
}

fn analytic_torus(frame: &Frame, big: f64, small: f64) -> Surface {
    Surface::Torus(Torus::new(*frame, big, small).unwrap())
}

/// The circle about the axis at the tube's angle `phi`, its radius grown
/// by `out` (an edge off the surface).
fn around(frame: &Frame, (big, small): (f64, f64), phi: f64, out: f64) -> Curve3 {
    let (s, c) = phi.psin_cos();
    let centre = frame.point(0.0, 0.0, small * s);
    let f = Frame::new(centre, frame.z(), frame.x()).unwrap();
    Curve3::Circle(Circle::new(f, big + small * c + out).unwrap())
}

/// The circle around the tube at the angle `theta` about the axis.
fn across(frame: &Frame, big: f64, small: f64, theta: f64) -> Curve3 {
    let (s, c) = theta.psin_cos();
    let radial = frame.vector(c, s, 0.0);
    let centre = frame.point(big * c, big * s, 0.0);
    let f = Frame::new(centre, radial.cross(frame.z()), radial).unwrap();
    Curve3::Circle(Circle::new(f, small).unwrap())
}

/// A loop of the region `[ta, tb] × [pa, pb]` of a torus (about the axis,
/// around the tube) in `body`, counter-clockwise in its parameters, or
/// clockwise; the top edge grown out by `out`.
fn torus_loop(
    body: &mut Body,
    frame: &Frame,
    (big, small): (f64, f64),
    (ta, tb): (f64, f64),
    (pa, pb): (f64, f64),
    clockwise: bool,
    out: f64,
) -> LoopId {
    let lower = around(frame, (big, small), pa, 0.0);
    let upper = around(frame, (big, small), pb, out);
    let left = across(frame, big, small, ta);
    let right = across(frame, big, small, tb);
    let a = body.add_vertex(lower.eval(ta));
    let b = body.add_vertex(lower.eval(tb));
    let c = body.add_vertex(upper.eval(ta));
    let d = body.add_vertex(upper.eval(tb));
    let edge = |body: &mut Body, curve: Curve3, range: (f64, f64), ends: (VertexId, VertexId)| {
        body.add_edge(curve, range, ends.0, ends.1)
    };
    let bottom: EdgeId = edge(body, lower, (ta, tb), (a, b));
    let top = edge(body, upper, (ta, tb), (c, d));
    let l = edge(body, left, (pa, pb), (a, c));
    let r = edge(body, right, (pa, pb), (b, d));
    let use_of = |edge, reversed| Coedge { edge, reversed };
    let coedges = if clockwise {
        vec![
            use_of(bottom, true),
            use_of(l, false),
            use_of(top, false),
            use_of(r, true),
        ]
    } else {
        vec![
            use_of(bottom, false),
            use_of(r, false),
            use_of(top, true),
            use_of(l, true),
        ]
    };
    body.add_loop(coedges)
}

/// A face of a torus over `[ta, tb] × [pa, pb]`, with holes over the
/// regions `holes` (their loops the other way), its sense `reversed`.
/// Its area by the closed form.
fn torus_face(
    surface: Surface,
    frame: &Frame,
    (big, small): (f64, f64),
    thetas: (f64, f64),
    phis: (f64, f64),
    holes: &[((f64, f64), (f64, f64))],
    reversed: bool,
    out: f64,
) -> (Body, f64) {
    let area_of = |(ta, tb): (f64, f64), (pa, pb): (f64, f64)| {
        (tb - ta) * small * (big * (pb - pa) + small * (pb.psin() - pa.psin()))
    };
    let mut body = Body::new(BodyKind::Sheet);
    let mut loops = vec![torus_loop(
        &mut body,
        frame,
        (big, small),
        thetas,
        phis,
        reversed,
        out,
    )];
    let mut area = area_of(thetas, phis);
    for &(ht, hp) in holes {
        loops.push(torus_loop(
            &mut body,
            frame,
            (big, small),
            ht,
            hp,
            !reversed,
            0.0,
        ));
        area -= area_of(ht, hp);
    }
    let face = body.add_face(surface, reversed, loops);
    body.add_shell(vec![face]);
    (body, area)
}

/// A cylinder of radius `r` about `frame`'s z, as a spline closed in u
/// (the circle in u, a line in v), closed in v (the line in u, the circle
/// in v), or analytic.
#[derive(Clone, Copy, Debug)]
enum Kind {
    SplineU,
    SplineV,
    Analytic,
}

fn cylinder(frame: &Frame, r: f64, h: f64, kind: Kind) -> Surface {
    let (circle, weights, knots) = unit_circle();
    match kind {
        Kind::Analytic => Surface::Cylinder(Cylinder::new(*frame, r).unwrap()),
        Kind::SplineU => {
            let mut ctrl = Vec::new();
            let mut w = Vec::new();
            for (&(c, s), &wc) in circle.iter().zip(&weights) {
                for z in [0.0, h] {
                    ctrl.push(frame.point(r * c, r * s, z));
                    w.push(wc);
                }
            }
            Surface::Nurbs(
                NurbsSurface::new(2, 1, knots, vec![0.0, 0.0, 1.0, 1.0], 9, 2, ctrl, w).unwrap(),
            )
        }
        Kind::SplineV => {
            let mut ctrl = Vec::new();
            let mut w = Vec::new();
            for z in [0.0, h] {
                for (&(c, s), &wc) in circle.iter().zip(&weights) {
                    ctrl.push(frame.point(r * c, r * s, z));
                    w.push(wc);
                }
            }
            Surface::Nurbs(
                NurbsSurface::new(1, 2, vec![0.0, 0.0, 1.0, 1.0], knots, 2, 9, ctrl, w).unwrap(),
            )
        }
    }
}

/// A face of a cylinder over the angles `(ta, tb)` and heights `(za, zb)`,
/// its loop counter-clockwise in the surface's own parameters (angle and
/// height, in the order the kind has them), or clockwise.
fn cylinder_face(
    frame: &Frame,
    (r, h): (f64, f64),
    kind: Kind,
    (ta, tb): (f64, f64),
    (za, zb): (f64, f64),
    reversed: bool,
) -> (Body, f64) {
    let ring = |z: f64| {
        let f = Frame::new(frame.point(0.0, 0.0, z), frame.z(), frame.x()).unwrap();
        Curve3::Circle(Circle::new(f, r).unwrap())
    };
    let at = |t: f64, z: f64| {
        let (s, c) = t.psin_cos();
        frame.point(r * c, r * s, z)
    };
    let mut body = Body::new(BodyKind::Sheet);
    let p = [at(ta, za), at(tb, za), at(tb, zb), at(ta, zb)];
    let v: Vec<VertexId> = p.iter().map(|q| body.add_vertex(*q)).collect();
    let low = body.add_edge(ring(za), (ta, tb), v[0], v[1]);
    let high = body.add_edge(ring(zb), (ta, tb), v[3], v[2]);
    let line = |body: &mut Body, i: usize, j: usize| {
        body.add_edge(
            Curve3::Line(Line::through(p[i], p[j]).unwrap()),
            (0.0, p[i].distance(p[j])),
            v[i],
            v[j],
        )
    };
    let right = line(&mut body, 1, 2);
    let left = line(&mut body, 0, 3);
    let use_of = |edge, reversed| Coedge { edge, reversed };
    // Counter-clockwise in (angle, height).
    let mut ccw = vec![
        use_of(low, false),
        use_of(right, false),
        use_of(high, true),
        use_of(left, true),
    ];
    // In (height, angle) the same loop runs the other way.
    let flip = matches!(kind, Kind::SplineV);
    if reversed != flip {
        ccw.reverse();
        for c in &mut ccw {
            c.reversed = !c.reversed;
        }
    }
    let lp = body.add_loop(ccw);
    let face = body.add_face(cylinder(frame, r, h, kind), reversed, vec![lp]);
    body.add_shell(vec![face]);
    (body, r * (tb - ta) * (zb - za))
}

/// A sphere of radius `r`, as a spline (closed in u, its poles at the ends
/// of v) or analytic.
fn sphere(frame: &Frame, r: f64, spline: bool) -> Surface {
    if !spline {
        return Surface::Sphere(Sphere::new(*frame, r).unwrap());
    }
    let (circle, weights, knots) = unit_circle();
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let profile = [(0.0, -r), (r, -r), (r, 0.0), (r, r), (0.0, r)];
    let pw = [1.0, s, 1.0, s, 1.0];
    let mut ctrl = Vec::new();
    let mut w = Vec::new();
    for (&(c, sn), &wc) in circle.iter().zip(&weights) {
        for (&(x, z), &wp) in profile.iter().zip(&pw) {
            ctrl.push(frame.point(x * c, x * sn, z));
            w.push(wc * wp);
        }
    }
    Surface::Nurbs(
        NurbsSurface::new(
            2,
            2,
            knots,
            vec![0.0, 0.0, 0.0, 0.5, 0.5, 1.0, 1.0, 1.0],
            9,
            5,
            ctrl,
            w,
        )
        .unwrap(),
    )
}

/// The lune of a sphere between the meridians at `ta` and `tb`, pole to
/// pole, its loop counter-clockwise in (angle, latitude) or clockwise.
fn lune(frame: &Frame, r: f64, spline: bool, (ta, tb): (f64, f64), reversed: bool) -> (Body, f64) {
    let meridian = |t: f64| {
        let (s, c) = t.psin_cos();
        let radial = frame.vector(c, s, 0.0);
        let f = Frame::new(frame.origin(), radial.cross(frame.z()), radial).unwrap();
        Curve3::Circle(Circle::new(f, r).unwrap())
    };
    let mut body = Body::new(BodyKind::Sheet);
    let south = body.add_vertex(frame.point(0.0, 0.0, -r));
    let north = body.add_vertex(frame.point(0.0, 0.0, r));
    let right = body.add_edge(meridian(tb), (-FRAC_PI_2, FRAC_PI_2), south, north);
    let left = body.add_edge(meridian(ta), (-FRAC_PI_2, FRAC_PI_2), south, north);
    let coedges = if reversed {
        vec![
            Coedge {
                edge: left,
                reversed: false,
            },
            Coedge {
                edge: right,
                reversed: true,
            },
        ]
    } else {
        vec![
            Coedge {
                edge: right,
                reversed: false,
            },
            Coedge {
                edge: left,
                reversed: true,
            },
        ]
    };
    let lp = body.add_loop(coedges);
    let face = body.add_face(sphere(frame, r, spline), reversed, vec![lp]);
    body.add_shell(vec![face]);
    (body, 2.0 * r * r * (tb - ta))
}

fn frames(k: f64) -> [Frame; 2] {
    [
        Frame::WORLD,
        Frame::new(
            Vec3::new(3.0 * k, -2.0 * k, 1.5 * k),
            Vec3::new(0.3, -0.5, 0.8),
            Vec3::new(0.9, 0.4, 0.1),
        )
        .unwrap(),
    ]
}

/// What one family's faces came to: never wrong now, never refused where
/// they were right before; `wrong_before` says whether faces were measured
/// wrong before (the case the mend is for).
fn held(name: &str, tally: &Tally, wrong_before: bool) {
    println!("{name} {tally:?}");
    assert_eq!(tally.head_wrong, 0, "{name}: measured wrong");
    assert_eq!(
        tally.head_refused_main_right, 0,
        "{name}: refused where it was measured right before"
    );
    assert!(tally.cases > 0, "{name}: no case");
    if wrong_before {
        assert!(
            tally.main_wrong > 0,
            "{name}: never wrong before: not the case meant"
        );
    }
}

#[derive(Default, Debug)]
struct Tally {
    cases: usize,
    head_right: usize,
    head_wrong: usize,
    head_refused: usize,
    main_right: usize,
    main_wrong: usize,
    main_refused: usize,
    head_wrong_main_right: usize,
    head_refused_main_right: usize,
    differ: usize,
}

fn verdict(m: &Result<f64, MassError>, truth: f64, within: f64) -> char {
    match m {
        Ok(a) if (a - truth).abs() <= within * truth.abs() => 'R',
        Ok(_) => 'W',
        Err(_) => 'N',
    }
}

fn judge(what: &str, body: &Body, truth: f64, within: f64, tally: &mut Tally) {
    let now = face_areas(body).remove(0);
    let then = measured_as_before(|| face_areas(body)).remove(0);
    let (h, m) = (verdict(&now, truth, within), verdict(&then, truth, within));
    tally.cases += 1;
    match h {
        'R' => tally.head_right += 1,
        'W' => tally.head_wrong += 1,
        _ => tally.head_refused += 1,
    }
    match m {
        'R' => tally.main_right += 1,
        'W' => tally.main_wrong += 1,
        _ => tally.main_refused += 1,
    }
    if h == 'W' && m == 'R' {
        tally.head_wrong_main_right += 1;
    }
    if h == 'N' && m == 'R' {
        tally.head_refused_main_right += 1;
    }
    let bits = |r: &Result<f64, MassError>| r.as_ref().ok().map(|a| a.to_bits());
    let same = bits(&now) == bits(&then)
        && now.as_ref().err().map(ToString::to_string)
            == then.as_ref().err().map(ToString::to_string);
    if !same {
        tally.differ += 1;
    }
    let said = |r: &Result<f64, MassError>| match r {
        Ok(a) => format!("{a:.9e} ({:+.2e})", (a - truth) / truth),
        Err(e) => format!("not measured ({e})"),
    };
    println!(
        "CASE {what}: truth {truth:.9e}; head {h} {}; main {m} {}; same {same}",
        said(&now),
        said(&then)
    );
}

const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

/// (1) Torus faces with edges on one seam, both seams and their corner;
/// wide faces to the seam; bands all around each way (a slit along a
/// seam); the whole torus; near the seam, inside and across it by 1e-13
/// to 1e-4 rad; across the seam; a loose edge on the seam; holes beside
/// the seam. Spline and analytic tori.
#[test]
fn torus_faces_on_and_near_their_seams() {
    let (big, small) = (100.0, 15.0);
    let mut tally = [Tally::default(), Tally::default()];
    let mut cases: Vec<(
        String,
        (f64, f64),
        (f64, f64),
        Vec<((f64, f64), (f64, f64))>,
        f64,
        f64,
    )> = vec![
        (
            "corner of both seams, high".into(),
            (TAU - 0.3, TAU),
            (PI, TAU),
            vec![],
            0.0,
            1e-9,
        ),
        (
            "corner of both seams, low".into(),
            (0.0, 0.3),
            (0.0, PI),
            vec![],
            0.0,
            1e-9,
        ),
        (
            "u seam low, v seam high".into(),
            (0.0, 0.3),
            (PI, TAU),
            vec![],
            0.0,
            1e-9,
        ),
        (
            "wide to the seam, 0.05 to 1 of the tube".into(),
            (0.4, 0.7),
            (0.1 * PI, TAU),
            vec![],
            0.0,
            1e-9,
        ),
        (
            "wide from the seam, 0 to 0.95 of the tube".into(),
            (0.4, 0.7),
            (0.0, 1.9 * PI),
            vec![],
            0.0,
            1e-9,
        ),
        (
            "band all around the tube (slit on the v seam)".into(),
            (0.4, 0.465),
            (0.0, TAU),
            vec![],
            0.0,
            1e-9,
        ),
        (
            "band all around the axis (slit on the u seam)".into(),
            (0.0, TAU),
            (1.0, 1.3),
            vec![],
            0.0,
            1e-9,
        ),
        (
            "band all around the axis on the v seam".into(),
            (0.0, TAU),
            (PI, TAU),
            vec![],
            0.0,
            1e-9,
        ),
        (
            "the whole torus".into(),
            (0.0, TAU),
            (0.0, TAU),
            vec![],
            0.0,
            1e-9,
        ),
        (
            "across the v seam".into(),
            (0.4, 0.7),
            (1.8 * PI, 2.2 * PI),
            vec![],
            0.0,
            1e-9,
        ),
        (
            "a hole beside the seam".into(),
            (0.4, 0.8),
            (PI, TAU),
            vec![((0.5, 0.7), (1.8 * PI, 1.99 * PI))],
            0.0,
            1e-9,
        ),
    ];
    for delta in [1e-13, 1e-10, 1e-7, 1e-4] {
        cases.push((
            format!("short of the seam by {delta} rad"),
            (0.4, 0.465),
            (PI, TAU - delta),
            vec![],
            0.0,
            1e-9,
        ));
        cases.push((
            format!("past the seam by {delta} rad"),
            (0.4, 0.465),
            (PI, TAU + delta),
            vec![],
            0.0,
            1e-9,
        ));
    }
    for out in [1e-6, 1e-3] {
        cases.push((
            format!("the seam edge {out} of the tube off it"),
            (0.4, 0.465),
            (PI, TAU),
            vec![],
            out,
            1e-5,
        ));
    }
    for (what, thetas, phis, holes, out, within) in &cases {
        for spline in [true, false] {
            for k in SCALES {
                for (f, frame) in frames(k).iter().enumerate() {
                    for reversed in [false, true] {
                        let surface = if spline {
                            spline_torus(frame, big * k, small * k)
                        } else {
                            analytic_torus(frame, big * k, small * k)
                        };
                        let (body, area) = torus_face(
                            surface,
                            frame,
                            (big * k, small * k),
                            *thetas,
                            *phis,
                            holes,
                            reversed,
                            out * small * k,
                        );
                        judge(
                            &format!(
                                "{} torus, {what}, scale {k}, frame {f}, reversed {reversed}",
                                if spline { "spline" } else { "analytic" }
                            ),
                            &body,
                            area,
                            *within,
                            &mut tally[usize::from(!spline)],
                        );
                    }
                }
            }
        }
    }
    held("TORUS SPLINE", &tally[0], true);
    held("TORUS ANALYTIC", &tally[1], false);
}

/// (2) Cylinders closed in u only, in v only (splines) and analytic: a
/// face with an edge on the seam, one across it, one short of it.
#[test]
fn cylinder_faces_on_their_seam() {
    let (r, h) = (10.0, 30.0);
    let mut tally = [Tally::default(), Tally::default(), Tally::default()];
    let cases = [
        ("edge on the seam, high", (PI, TAU), (5.0, 20.0)),
        ("edge on the seam, low", (0.0, PI), (5.0, 20.0)),
        ("across the seam", (1.8 * PI, 2.2 * PI), (5.0, 20.0)),
        ("short of the seam by 1e-10", (PI, TAU - 1e-10), (5.0, 20.0)),
        ("whole height, on the seam", (1.5 * PI, TAU), (0.0, 30.0)),
    ];
    for (what, thetas, zs) in cases {
        for (slot, kind) in [Kind::SplineU, Kind::SplineV, Kind::Analytic]
            .into_iter()
            .enumerate()
        {
            for k in SCALES {
                for (f, frame) in frames(k).iter().enumerate() {
                    for reversed in [false, true] {
                        let (body, area) = cylinder_face(
                            frame,
                            (r * k, h * k),
                            kind,
                            thetas,
                            (zs.0 * k, zs.1 * k),
                            reversed,
                        );
                        judge(
                            &format!(
                                "cylinder {kind:?}, {what}, scale {k}, frame {f}, reversed {reversed}"
                            ),
                            &body,
                            area,
                            1e-9,
                            &mut tally[slot],
                        );
                    }
                }
            }
        }
    }
    held("CYLINDER SPLINE-U", &tally[0], false);
    held("CYLINDER SPLINE-V", &tally[1], false);
    held("CYLINDER ANALYTIC", &tally[2], false);
}

/// (3) A pole on the seam: lunes of a sphere from pole to pole, one
/// meridian on the seam (spline and analytic), and one away from it.
#[test]
fn lunes_with_a_meridian_on_the_seam() {
    let r = 20.0;
    let mut tally = [Tally::default(), Tally::default()];
    for (what, thetas) in [
        ("on the seam, high", (TAU - 0.5, TAU)),
        ("on the seam, low", (0.0, 0.5)),
        ("off the seam", (1.0, 1.5)),
        ("half the sphere to the seam", (PI, TAU)),
    ] {
        for spline in [true, false] {
            for k in SCALES {
                for (f, frame) in frames(k).iter().enumerate() {
                    for reversed in [false, true] {
                        let (body, area) = lune(frame, r * k, spline, thetas, reversed);
                        judge(
                            &format!(
                                "{} sphere lune {what}, scale {k}, frame {f}, reversed {reversed}",
                                if spline { "spline" } else { "analytic" }
                            ),
                            &body,
                            area,
                            1e-9,
                            &mut tally[usize::from(!spline)],
                        );
                    }
                }
            }
        }
    }
    held("LUNE SPLINE", &tally[0], false);
    held("LUNE ANALYTIC", &tally[1], false);
}
