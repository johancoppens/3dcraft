//! The measure's boundary placed by the shared foot (2026-12-07;
//! docs/design/topology.md › *The measure's foot*): where the point the
//! surface's projection finds for a node of a face's boundary does not
//! place it (it lies farther than a hundred-thousandth of the face's extent
//! from it, or not square to the surface), the shared foot
//! (`Surface::nearest_foot`) is asked, and taken where it places it; where
//! neither does and the projection's point is not held at a border, the
//! face is not measured. Against sums taken straight from the surface over
//! the face's parameter rectangle (Gauss–Legendre, 12 × 12 a knot span:
//! an oracle that places no boundary), at scales 1e-3, 1 and 1e3, in the
//! world's frame and a turned one.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::too_many_lines
)]

use craft3d_geom::{Curve3, Line, NurbsCurve, NurbsSurface, Plane, Surface};
use craft3d_math::{Frame, Portable, Vec3};
use craft3d_topo::{
    Body, BodyKind, Coedge, EdgeId, LoopId, give_ups_recorded, mass_properties,
    measure_feet_counts, measured_as_before, measured_compensated, shared_feet_taken,
};

const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];
const PER_TURN: usize = 16;
/// Where the face starts and ends along the strip, as parts of its domain:
/// no place of its boundary on a line of the projection's grid.
const FROM: f64 = 0.11;
const TO: f64 = 0.83;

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

/// A strip wound `turns` turns about `frame`'s z, rising `pitch` a turn,
/// its inner border at `inner` (growing by `growth` a turn) and `width`
/// wide: ruled across (degree 1), cubic along, 16 control points a turn.
#[derive(Clone, Copy)]
struct Strip {
    turns: usize,
    pitch: f64,
    inner: f64,
    width: f64,
    growth: f64,
}

impl Strip {
    fn wound(pitch: f64) -> Strip {
        Strip {
            turns: 60,
            pitch,
            inner: 5.0,
            width: 0.2,
            growth: 0.0,
        }
    }

    fn n(self) -> usize {
        self.turns * PER_TURN
    }

    fn span(self) -> f64 {
        (self.n() - 3) as f64
    }

    fn range(self) -> (f64, f64) {
        (FROM * self.span(), TO * self.span())
    }

    fn row(self, frame: &Frame, k: f64, a: f64) -> Vec<Vec3> {
        (0..self.n())
            .map(|i| {
                let turns = i as f64 / PER_TURN as f64;
                let r = self.inner + self.growth * turns + a * self.width;
                let (s, c) = (std::f64::consts::TAU * turns).psin_cos();
                frame.point(r * c * k, r * s * k, self.pitch * turns * k)
            })
            .collect()
    }

    fn knots(self) -> Vec<f64> {
        let n = self.n();
        let mut knots = vec![0.0; 4];
        knots.extend((1..n - 3).map(|i| i as f64));
        knots.extend([(n - 3) as f64; 4]);
        knots
    }

    fn surface(self, frame: &Frame, k: f64) -> NurbsSurface {
        let n = self.n();
        let mut ctrl = self.row(frame, k, 0.0);
        ctrl.extend(self.row(frame, k, 1.0));
        NurbsSurface::new(
            1,
            3,
            vec![0.0, 0.0, 1.0, 1.0],
            self.knots(),
            2,
            n,
            ctrl,
            vec![1.0; 2 * n],
        )
        .unwrap()
    }

    /// Its line of constant `u = a` (its own: the strip is ruled).
    fn iso_u(self, frame: &Frame, k: f64, a: f64) -> NurbsCurve {
        NurbsCurve::polynomial(3, self.knots(), self.row(frame, k, a)).unwrap()
    }

    /// The area of its face over `[0, 1] × [va, vb]`, summed straight from
    /// the surface: Gauss–Legendre, 12 × 12 a knot span.
    fn area(self, frame: &Frame, k: f64, (va, vb): (f64, f64)) -> f64 {
        let surface = self.surface(frame, k);
        let nodes = craft3d_math::quadrature::gauss_legendre(12);
        let mut area = 0.0;
        let mut v0 = va;
        while v0 < vb {
            let v1 = (v0.floor() + 1.0).min(vb);
            for &(xv, wv) in &nodes {
                let v = 0.5 * (v0 + v1) + 0.5 * (v1 - v0) * xv;
                for &(xu, wu) in &nodes {
                    let (_, su, sv) = surface.derivatives(0.5 + 0.5 * xu, v);
                    area += wv * wu * 0.25 * (v1 - v0) * su.cross(sv).length();
                }
            }
            v0 = v1;
        }
        area
    }
}

type Side = (Curve3, (f64, f64), bool);

fn line(from: Vec3, to: Vec3) -> Side {
    (
        Curve3::Line(Line::through(from, to).unwrap()),
        (0.0, from.distance(to)),
        false,
    )
}

/// The sides of the strip's region `[0, 1] × [c0, c1]`, counter-clockwise
/// in `(u, v)` from `(0, c0)`.
fn quad(strip: Strip, frame: &Frame, k: f64, (c0, c1): (f64, f64)) -> Vec<Side> {
    let left = strip.iso_u(frame, k, 0.0);
    let right = strip.iso_u(frame, k, 1.0);
    let (l0, l1, r0, r1) = (left.eval(c0), left.eval(c1), right.eval(c0), right.eval(c1));
    vec![
        line(l0, r0),
        (Curve3::Nurbs(right), (c0, c1), false),
        line(r1, l1),
        (Curve3::Nurbs(left), (c0, c1), true),
    ]
}

fn add_loop(body: &mut Body, sides: &[Side]) -> (LoopId, Vec<EdgeId>) {
    let n = sides.len();
    let starts: Vec<_> = sides
        .iter()
        .map(|(c, (a, b), rev)| body.add_vertex(c.eval(if *rev { *b } else { *a })))
        .collect();
    let mut coedges = Vec::new();
    let mut edges = Vec::new();
    for (i, (c, range, rev)) in sides.iter().enumerate() {
        let (from, to) = (starts[i], starts[(i + 1) % n]);
        let (sv, ev) = if *rev { (to, from) } else { (from, to) };
        let e = body.add_edge(c.clone(), *range, sv, ev);
        coedges.push(Coedge {
            edge: e,
            reversed: *rev,
        });
        edges.push(e);
    }
    (body.add_loop(coedges), edges)
}

/// A sheet of the strip's face over `range`, and its edges.
fn sheet(strip: Strip, frame: &Frame, k: f64, range: (f64, f64)) -> (Body, Vec<EdgeId>) {
    let mut body = Body::new(BodyKind::Sheet);
    let (lp, edges) = add_loop(&mut body, &quad(strip, frame, k, range));
    let face = body.add_face(Surface::Nurbs(strip.surface(frame, k)), false, vec![lp]);
    body.add_shell(vec![face]);
    (body, edges)
}

/// Adds to `body` a flat tail `len` long that shares face 0's edge `shared`
/// (a straight line across the strip, run forward by face 0's loop): in the
/// plane through that line square to the axis, on the side away from the
/// face, in the same shell (the review's R9b, 2026-12-07: the body's size,
/// and with it how near the warm start takes a point to be on the surface,
/// is the tail's). Its area.
fn add_tail(body: &mut Body, shared: EdgeId, frame: &Frame, sv: Vec3, len: f64) -> f64 {
    let e = body.edge(shared).unwrap().clone();
    let (va, vb) = (e.start, e.end);
    let a = body.vertex(va).unwrap().point;
    let b = body.vertex(vb).unwrap().point;
    let z = frame.z();
    let ab = (b - a).normalized().unwrap();
    let back = sv * -1.0;
    let t = (back - z * back.dot(z) - ab * back.dot(ab))
        .normalized()
        .unwrap();
    let (a2, b2) = (a + t * len, b + t * len);
    let va2 = body.add_vertex(a2);
    let vb2 = body.add_vertex(b2);
    let lined = |body: &mut Body, p: Vec3, q: Vec3, vp, vq| {
        body.add_edge(
            Curve3::Line(Line::through(p, q).unwrap()),
            (0.0, p.distance(q)),
            vp,
            vq,
        )
    };
    let e1 = lined(body, a, a2, va, va2);
    let e2 = lined(body, a2, b2, va2, vb2);
    let e3 = lined(body, b2, b, vb2, vb);
    let lp = body.add_loop(vec![
        Coedge {
            edge: shared,
            reversed: true,
        },
        Coedge {
            edge: e1,
            reversed: false,
        },
        Coedge {
            edge: e2,
            reversed: false,
        },
        Coedge {
            edge: e3,
            reversed: false,
        },
    ]);
    let plane_frame = Frame::new(a, z, b - a).unwrap();
    let pts: Vec<(f64, f64)> = [b, a, a2, b2]
        .iter()
        .map(|p| {
            let (x, y, _) = plane_frame.local(*p);
            (x, y)
        })
        .collect();
    let twice: f64 = pts
        .iter()
        .zip(pts.iter().cycle().skip(1))
        .map(|((x0, y0), (x1, y1))| x0 * y1 - x1 * y0)
        .sum();
    let face = body.add_face(
        Surface::Plane(Plane::new(plane_frame)),
        twice < 0.0,
        vec![lp],
    );
    body.shells[0].faces.push(face);
    a.distance(b) * len
}

/// How far the projection alone reads the face's boundary off its surface,
/// at 401 places an edge, and whether one of those places it read on a
/// border of the surface's domain.
fn misread(body: &Body, edges: &[EdgeId]) -> (f64, bool) {
    let surface = &body.faces[0].surface;
    let ((u0, u1), (v0, v1)) = surface.domain();
    let (mut worst, mut border) = (0.0_f64, false);
    for e in edges.iter().map(|id| body.edge(*id).unwrap()) {
        let (t0, t1) = e.range;
        for j in 0..=400 {
            let p = e.curve.eval(t0 + (t1 - t0) * f64::from(j) / 400.0);
            let (u, v) = surface.project(p).unwrap();
            let d = surface.eval(u, v).distance(p);
            if d > worst {
                worst = d;
            }
            if d > 1e-6 && (u == u0 || u == u1 || v == v0 || v == v1) {
                border = true;
            }
        }
    }
    (worst, border)
}

/// The strip wound 60 turns, its face alone and with the review's long
/// flat tail, at pitches 0.7 to 0.001: measured to the area summed
/// straight from its surface (within 1e-9 of the body's area), or not
/// measured; never another number. Before the shared foot the measure
/// gave 4.6 % short on the strip alone at pitch 0.7 and 4.64 % and 4.06 %
/// with the tail (the review's R7 and R2-1), with no error.
#[test]
fn a_face_wound_many_turns_measures_right_or_says_it_cannot() {
    let mut taken = 0_u64;
    let mut right = 0;
    let mut refused = 0;
    let mut wrong_before = 0;
    for pitch in [0.7, 0.1, 0.02, 0.001] {
        let strip = Strip::wound(pitch);
        let range = strip.range();
        for tailed in [false, true] {
            for k in SCALES {
                for (f, frame) in frames(k).iter().enumerate() {
                    let what = format!("pitch {pitch}, tail {tailed}, scale {k}, frame {f}");
                    let (mut body, edges) = sheet(strip, frame, k, range);
                    let (misread, _) = misread(&body, &edges);
                    let mut truth = strip.area(frame, k, range);
                    if tailed {
                        let (_, _, sv) = strip.surface(frame, k).derivatives(0.5, range.0);
                        truth += add_tail(&mut body, edges[0], frame, sv, 2e4 * k);
                    }
                    let before = shared_feet_taken();
                    let measured = mass_properties(&body);
                    taken += shared_feet_taken() - before;
                    let as_before = measured_as_before(|| mass_properties(&body));
                    if as_before
                        .as_ref()
                        .is_ok_and(|m| (m.area - truth).abs() > 1e-9 * truth)
                    {
                        wrong_before += 1;
                    }
                    let said = |m: &Result<craft3d_topo::MassProperties, _>| match m {
                        Ok(m) => format!("{:.3e} of it off", (m.area - truth).abs() / truth),
                        Err(e) => format!("not measured ({e})"),
                    };
                    println!(
                        "{what}: the projection reads the boundary up to {misread:.3e} off; now {}; before {}",
                        said(&measured),
                        said(&as_before)
                    );
                    match measured {
                        Ok(m) => {
                            assert!(
                                (m.area - truth).abs() <= 1e-9 * truth,
                                "{what}: measured {:e}, summed {truth:e}",
                                m.area
                            );
                            right += 1;
                        }
                        Err(_) => refused += 1,
                    }
                }
            }
        }
    }
    println!(
        "wound strips: {right} measured right, {refused} not measured, {taken} points placed by the shared foot; before, {wrong_before} measured wrong"
    );
    assert!(
        wrong_before > 0,
        "the measure before was never wrong: not the case meant"
    );
    assert!(
        taken > 0,
        "the shared foot placed no point: not the case meant"
    );
    assert!(right > 0, "nothing was measured");
}

/// A face of a strip wound 60 turns whose turns grow outward faster than
/// the strip is wide (a cone's spiral of flat rings, `growth` 0.3 a turn
/// against a width of 0.2): a node of its boundary that the projection
/// settles on another turn finds it at that turn's border, held there (the
/// kind found in an imported model, 2026-12-07: ABC 00008494, a NURBS face
/// whose boundary points the projection put 13 mm off on the border of the
/// domain, where the surface passes through them; its volume 15.6 % short).
/// Measured to the area summed straight from the surface, or not measured;
/// never another number. Before the shared foot the measure gave 2.7 %
/// short with no error (Check 47889802456: 6.780e-4 against 6.966e-4 at
/// scale 1e-3, both frames); now right where it is measured, and "does
/// not settle" where it is not (scale 1e3, the world's frame, in that
/// Check). The case is the one meant: the projection reads a place on a
/// border, the shared foot places points, and the measure before was
/// wrong.
#[test]
fn a_face_whose_points_project_onto_its_domains_border_measures_right_or_not_at_all() {
    let mut on_border = 0;
    let mut taken = 0_u64;
    let mut wrong_before = 0;
    let mut right = 0;
    for k in SCALES {
        for (f, frame) in frames(k).iter().enumerate() {
            let what = format!("scale {k}, frame {f}");
            let strip = Strip {
                growth: 0.3,
                ..Strip::wound(0.7)
            };
            let range = strip.range();
            let (body, edges) = sheet(strip, frame, k, range);
            let (misread, border) = misread(&body, &edges);
            if border {
                on_border += 1;
            }
            let truth = strip.area(frame, k, range);
            let before = shared_feet_taken();
            let measured = mass_properties(&body);
            taken += shared_feet_taken() - before;
            let as_before = measured_as_before(|| mass_properties(&body));
            match &as_before {
                Ok(m) if (m.area - truth).abs() > 1e-9 * truth => wrong_before += 1,
                _ => {}
            }
            println!(
                "{what}: the projection reads the boundary up to {misread:.3e} off (on a border: {border}); now {:?}; before {:?}; summed {truth:e}",
                measured.as_ref().map(|m| m.area),
                as_before.as_ref().map(|m| m.area)
            );
            if let Ok(m) = measured {
                assert!(
                    (m.area - truth).abs() <= 1e-9 * truth,
                    "{what}: measured {:e}, summed {truth:e}",
                    m.area
                );
                right += 1;
            }
        }
    }
    println!(
        "spiral of rings: on a border in {on_border} of 6, {taken} points placed by the shared foot, {right} of 6 measured right, {wrong_before} of 6 wrong before"
    );
    assert!(on_border > 0, "the projection read no place on a border");
    assert!(taken > 0, "the shared foot placed no point");
    assert!(wrong_before > 0, "the measure before was never wrong");
    assert!(right > 0, "nothing was measured");
}

/// A face whose every boundary point the projection places (a strip of one
/// turn, a plane square) measures to the same bits as before the shared
/// foot: the rule asks nothing where the projection's point places its
/// node.
#[test]
fn a_face_the_projection_places_measures_to_the_same_bits() {
    for k in SCALES {
        for (f, frame) in frames(k).iter().enumerate() {
            let what = format!("scale {k}, frame {f}");
            let strip = Strip {
                turns: 1,
                ..Strip::wound(0.7)
            };
            let (body, _) = sheet(strip, frame, k, (0.3, 9.4));
            let now = mass_properties(&body).unwrap();
            let then = measured_as_before(|| mass_properties(&body)).unwrap();
            assert_eq!(now.area.to_bits(), then.area.to_bits(), "{what}");
            assert_eq!(now.volume.to_bits(), then.volume.to_bits(), "{what}");
        }
    }
}

/// Not a check: what happens to the faces that are not measured, printed
/// (run alone, `--ignored --nocapture --test-threads 1`, so that the counts
/// are this test's): per case, the boundary points the rule asked the
/// shared foot about, those it placed, those that kept a point that does
/// not place them, and whether the face's work ran out; the spiral of
/// rings at every scale and frame, and the strip at pitch 0.1.
#[test]
#[ignore = "a diagnosis, printed: run alone"]
fn what_the_faces_not_measured_meet() {
    for (name, strip) in [
        (
            "rings",
            Strip {
                growth: 0.3,
                ..Strip::wound(0.7)
            },
        ),
        ("strip, pitch 0.1", Strip::wound(0.1)),
    ] {
        let range = strip.range();
        for k in SCALES {
            for (f, frame) in frames(k).iter().enumerate() {
                let (body, _) = sheet(strip, frame, k, range);
                let truth = strip.area(frame, k, range);
                let before = measure_feet_counts();
                let (measured, gave_up) = give_ups_recorded(|| mass_properties(&body));
                let after = measure_feet_counts();
                let d: Vec<u64> = after.iter().zip(before).map(|(a, b)| a - b).collect();
                let said =
                    |m: &Result<craft3d_topo::MassProperties, craft3d_topo::MassError>| match m {
                        Ok(m) => {
                            format!("measured, {:.3e} of it off", (m.area - truth).abs() / truth)
                        }
                        Err(e) => format!("not measured: {e}"),
                    };
                println!(
                    "DIAG {name}, scale {k}, frame {f}: asked {}, placed {}, kept unplaced {}, faces out of work {}; {}",
                    d[0],
                    d[1],
                    d[2],
                    d[3],
                    said(&measured)
                );
                if let Some(why) = gave_up {
                    println!("DIAG {name}, scale {k}, frame {f}: gave up: {why}");
                }
                // The same face with every sum compensated (Neumaier),
                // held to the same CONVERGED.
                let (summed, gave_up) =
                    give_ups_recorded(|| measured_compensated(|| mass_properties(&body)));
                println!(
                    "DIAG {name}, scale {k}, frame {f}: compensated: {}",
                    said(&summed)
                );
                if let Some(why) = gave_up {
                    println!("DIAG {name}, scale {k}, frame {f}: compensated, gave up: {why}");
                }
            }
        }
    }
}
