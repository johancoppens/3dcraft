//! The twelfth review's probe of the missed-loop mend (2026-12-09), taken
//! in as ignored probes (cargo test --release -- --ignored --nocapture; the cap they ask about was removed on 2026-12-09,
//! where no bound is proven the disc is `main`'s again): where the cap of `disc_limit` (the distance to the edge of
//! the point's span, where no bound is proven) is much smaller than
//! main's rings, and what the exemption at a pole (8b395e67, `pinched`)
//! gives back. Meetings only, each with its work in allowance units, the
//! same file on main and on the candidate:
//! - cost, no dip: a spline bowl (16 and 100 spans) clear of and touching
//!   a torus's top, a cone's top ruling and (control) a plane; a saddle
//!   crossing them; a rational bowl and saddle over a plane and a
//!   cylinder; a rational ring (a torus as a spline, no pole) under a
//!   tangent plane; a dome whose pole row is a point (a pole) or a circle
//!   of 1e-9 to 1e-5 of its radius (not a pole to `pole::poles`), under a
//!   plane clear of it, touching it and through it;
//! - the exemption: a dome (a pole) and a dome with a tiny hole (no pole)
//!   with a bump near the pole through the plane over it, and a bump
//!   halfway down under a plane tangent there, 20 and 2.5 tolerances
//!   through; judged against the sign of the true distance on a grid.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::needless_range_loop,
    clippy::too_many_arguments
)]

use craft3d_geom::intersect::{SurfaceMeeting, meet_surfaces};
use craft3d_geom::{Cone, Cylinder, NurbsCurve, NurbsSurface, Plane, Surface, Torus};
use craft3d_math::{Bbox3, Frame, Portable, Tolerance, Vec3};

const T: f64 = 1e-6;

fn tolerance() -> Tolerance {
    Tolerance::new(T, 1e-9).unwrap()
}

/// The polar form of `(x − q)²` at the knots `a`.
fn square_blossom(a: &[f64], q: f64) -> f64 {
    let p = a.len();
    let mut e2 = 0.0;
    for u in 0..p {
        for w in u + 1..p {
            e2 += (a[u] - q) * (a[w] - q);
        }
    }
    e2 / ((p * (p - 1) / 2) as f64)
}

/// `z = ax x² + ay y² + c` over [-1, 1]², degree 2, `n` spans each way,
/// rational (weights 1 to 1.3) or not.
fn roof(n: usize, ax: f64, ay: f64, c: f64, rational: bool) -> Surface {
    let p = 2;
    let mut t = vec![0.0; p + 1];
    t.extend((1..n).map(|i| i as f64 / n as f64));
    t.extend(vec![1.0; p + 1]);
    let m = t.len() - p - 1;
    let xs: Vec<f64> = t.iter().map(|s| 2.0 * s - 1.0).collect();
    let knots_of = |i: usize| &xs[i + 1..i + 1 + p];
    let greville = |i: usize| knots_of(i).iter().sum::<f64>() / p as f64;
    let mut ctrl = Vec::new();
    let mut weights = Vec::new();
    for i in 0..m {
        for j in 0..m {
            let z =
                ax * square_blossom(knots_of(i), 0.0) + ay * square_blossom(knots_of(j), 0.0) + c;
            ctrl.push(Vec3::new(greville(i), greville(j), z));
            weights.push(if rational {
                1.0 + 0.3 * (((i * 7 + j * 3) % 5) as f64) / 4.0
            } else {
                1.0
            });
        }
    }
    Surface::Nurbs(NurbsSurface::new(p, p, t.clone(), t, m, m, ctrl, weights).unwrap())
}

/// The full circle as a rational quadratic: nine control points on the
/// square about the unit circle, the corners weighted √2/2.
fn circle_net() -> (Vec<f64>, Vec<(f64, f64, f64)>) {
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let net = vec![
        (1.0, 0.0, 1.0),
        (1.0, 1.0, s),
        (0.0, 1.0, 1.0),
        (-1.0, 1.0, s),
        (-1.0, 0.0, 1.0),
        (-1.0, -1.0, s),
        (0.0, -1.0, 1.0),
        (1.0, -1.0, s),
        (1.0, 0.0, 1.0),
    ];
    let knots = vec![
        0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0,
    ];
    (knots, net)
}

/// A surface of revolution about z of the meridian `(r, z)` (a NURBS
/// curve in the xz-plane, x the radius).
fn revolved(meridian: &NurbsCurve) -> NurbsSurface {
    let (ku, net) = circle_net();
    let mpts = meridian.control_points();
    let mw = meridian.weights();
    let nv = mpts.len();
    let mut ctrl = Vec::new();
    let mut weights = Vec::new();
    for &(cx, cy, cw) in &net {
        for j in 0..nv {
            let (r, z) = (mpts[j].x, mpts[j].z);
            ctrl.push(Vec3::new(r * cx, r * cy, z));
            weights.push(cw * mw[j]);
        }
    }
    NurbsSurface::new(
        2,
        meridian.degree(),
        ku,
        meridian.knots().to_vec(),
        net.len(),
        nv,
        ctrl,
        weights,
    )
    .unwrap()
}

/// The meridian of a dome of radius 1 about z from its top (at radius
/// `eps` from the axis: 0 is a pole) down to the colatitude `alpha`, a
/// rational quadratic arc with `spans` spans.
fn dome_meridian(alpha: f64, eps: f64, spans: usize) -> NurbsCurve {
    let half = 0.5 * alpha;
    let arc = NurbsCurve::new(
        2,
        vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        vec![
            Vec3::new(eps, 0.0, 1.0),
            Vec3::new(half.tan(), 0.0, 1.0),
            Vec3::new(alpha.psin(), 0.0, alpha.pcos()),
        ],
        vec![1.0, half.pcos(), 1.0],
    )
    .unwrap();
    let inner: Vec<f64> = (1..spans).map(|i| i as f64 / spans as f64).collect();
    if inner.is_empty() {
        arc
    } else {
        craft3d_geom::refine::with_knots(&arc, &inner).unwrap()
    }
}

/// The meridian of a ring (a torus as a spline): the circle of radius
/// `small` about (big, 0, 0) in the xz-plane, with `extra` knots more.
fn ring_meridian(big: f64, small: f64, extra: usize) -> NurbsCurve {
    let (k, net) = circle_net();
    let pts: Vec<Vec3> = net
        .iter()
        .map(|&(a, b, _)| Vec3::new(big + small * a, 0.0, small * b))
        .collect();
    let w: Vec<f64> = net.iter().map(|&(_, _, w)| w).collect();
    let ring = NurbsCurve::new(2, k, pts, w).unwrap();
    let inner: Vec<f64> = (1..=extra)
        .map(|i| (i as f64 - 0.5) / extra as f64)
        .filter(|u| (u * 4.0).fract().abs() > 1e-9)
        .collect();
    if inner.is_empty() {
        ring
    } else {
        craft3d_geom::refine::with_knots(&ring, &inner).unwrap()
    }
}

/// The other surface, as a surface and its signed distance.
#[derive(Clone, Copy, Debug)]
enum Other {
    /// Through `o` with the normal `n`.
    Plane(Vec3, Vec3),
    /// A cylinder along x of radius `r`, its top line at z = `d`.
    Cylinder { r: f64, d: f64 },
    /// A torus about z through (-big, 0, ·), its top circle at z = `d`
    /// through the origin.
    Torus { big: f64, small: f64, d: f64 },
    /// A cone whose top ruling is the x-axis line at z = `d` (apex at
    /// x = -r0 / tan h ... behind the origin), half-angle `h`, radius `r0`
    /// at the origin's section.
    Cone { r0: f64, h: f64, d: f64 },
}

impl Other {
    fn surface(&self) -> Surface {
        match *self {
            Other::Plane(o, n) => {
                let x = if n.z.abs() < 0.9 { Vec3::Z } else { Vec3::X };
                let x = (x - n * x.dot(n)).normalized().unwrap();
                Surface::Plane(Plane::new(Frame::new(o, n, x).unwrap()))
            }
            Other::Cylinder { r, d } => Surface::Cylinder(
                Cylinder::new(
                    Frame::new(Vec3::new(0.0, 0.0, d - r), Vec3::X, Vec3::Z).unwrap(),
                    r,
                )
                .unwrap(),
            ),
            Other::Torus { big, small, d } => Surface::Torus(
                Torus::new(
                    Frame::WORLD.at(Vec3::new(-big, 0.0, d - small)).unwrap(),
                    big,
                    small,
                )
                .unwrap(),
            ),
            Other::Cone { r0, h, d } => {
                let (a, m) = self.cone_axes(h);
                let c = Vec3::new(0.0, 0.0, d) - m * r0;
                let x = m;
                Surface::Cone(Cone::new(Frame::new(c, a, x).unwrap(), r0, h).unwrap())
            }
        }
    }

    /// The cone's axis (tilted down by `h`, so its top ruling is
    /// horizontal) and the unit vector across it to that ruling.
    fn cone_axes(&self, h: f64) -> (Vec3, Vec3) {
        (
            Vec3::new(h.pcos(), 0.0, -h.psin()),
            Vec3::new(h.psin(), 0.0, h.pcos()),
        )
    }

    fn signed(&self, p: Vec3) -> f64 {
        match *self {
            Other::Plane(o, n) => (p - o).dot(n),
            Other::Cylinder { r, d } => {
                let (y, z) = (p.y, p.z - (d - r));
                (y * y + z * z).sqrt() - r
            }
            Other::Torus { big, small, d } => {
                let (x, y, z) = (p.x + big, p.y, p.z - (d - small));
                let rho = (x * x + y * y).sqrt();
                ((rho - big) * (rho - big) + z * z).sqrt() - small
            }
            Other::Cone { r0, h, d } => {
                let (a, m) = self.cone_axes(h);
                let c = Vec3::new(0.0, 0.0, d) - m * r0;
                let apex = c - a * (r0 / h.tan());
                let w = p - apex;
                let along = w.dot(a);
                let radial = (w - a * along).length();
                radial * h.pcos() - along * h.psin()
            }
        }
    }
}

const GRID: usize = 400;

/// Meets `s` with `other` in `within`, counts the work, and judges the
/// answer against the sign of the true distance on a grid of `s`'s
/// parameters: every resolved sign change within `cover` of a curve of
/// the answer (MISS otherwise).
fn ask(label: &str, s: &Surface, other: Other, within: &Bbox3, cover: f64) {
    let tol = tolerance();
    let face = other.surface();
    let started = std::time::Instant::now();
    let (got, units) = craft3d_geom::allowance::measured(|| meet_surfaces(s, &face, within, &tol));
    let took = started.elapsed().as_secs_f64();
    let ((u0, u1), (v0, v1)) = s.domain();
    let at = |i: usize, j: usize| {
        let p = s.eval(
            u0 + (u1 - u0) * i as f64 / GRID as f64,
            v0 + (v1 - v0) * j as f64 / GRID as f64,
        );
        (p, other.signed(p))
    };
    let mut zeros = Vec::new();
    for i in 0..GRID {
        for j in 0..GRID {
            let (p0, f0) = at(i, j);
            for (p1, f1) in [at(i + 1, j), at(i, j + 1)] {
                if !(f0 * f1 < 0.0) {
                    continue;
                }
                let h = p0.distance(p1);
                if !(h > 0.0) || (f1 - f0).abs() / h * cover < T {
                    continue;
                }
                if !within.contains(p0, 0.0) {
                    continue;
                }
                let t = f0 / (f0 - f1);
                zeros.push(p0 + (p1 - p0) * t);
            }
        }
    }
    let outcome = match got {
        Err(e) => format!(
            "refused: {}",
            e.to_string().chars().take(110).collect::<String>()
        ),
        Ok(SurfaceMeeting::Meets(m)) => {
            let mut places = Vec::new();
            for c in &m.curves {
                let (t0, t1) = c.range;
                for i in 0..=1024 {
                    places.push(c.curve.eval(t0 + (t1 - t0) * f64::from(i) / 1024.0));
                }
            }
            places.extend(m.points.iter().copied());
            let missed = zeros
                .iter()
                .filter(|z| !places.iter().any(|p| p.distance(**z) <= cover))
                .count();
            format!(
                "curves {} points {} | zeros {} MISS {missed}",
                m.curves.len(),
                m.points.len(),
                zeros.len()
            )
        }
        Ok(SurfaceMeeting::None) => format!("none | zeros {} MISS {}", zeros.len(), zeros.len()),
        Ok(_) => format!("coincident | zeros {}", zeros.len()),
    };
    println!("R12 {label}: {outcome} [{took:.2}s] <{units} units>");
}

fn roof_box(top: f64) -> Bbox3 {
    Bbox3::from_points(vec![
        Vec3::new(-1.1, -1.1, -0.2),
        Vec3::new(1.1, 1.1, top + 0.05),
    ])
}

fn dome_box() -> Bbox3 {
    Bbox3::from_points(vec![Vec3::new(-1.2, -1.2, -0.2), Vec3::new(1.2, 1.2, 1.2)])
}

/// Cost, no dip: the cap where no bound is proven (a torus or a cone as
/// the other face, a rational face), against main's rings.
#[test]
#[ignore = "probe: cargo test --release -- --ignored --nocapture"]
fn r12_cost() {
    let torus = Other::Torus {
        big: 10.0,
        small: 2.0,
        d: 0.0,
    };
    let cone = Other::Cone {
        r0: 2.0,
        h: 0.3,
        d: 0.0,
    };
    let plane = Other::Plane(Vec3::ZERO, Vec3::Z);
    let cylinder = Other::Cylinder { r: 5.0, d: 0.0 };
    for n in [16, 100] {
        for (oname, other) in [("plane", plane), ("torus", torus), ("cone", cone)] {
            for c in [5.0, 0.0] {
                let s = roof(n, 1e-3, 1e-3, c * T, false);
                ask(
                    &format!("cost bowl n={n} {oname} c={c}t"),
                    &s,
                    other,
                    &roof_box(2e-3),
                    0.01,
                );
            }
            let s = roof(n, 1e-3, -1e-3, 0.0, false);
            ask(
                &format!("cost saddle n={n} {oname} crossing"),
                &s,
                other,
                &roof_box(2e-3),
                0.01,
            );
        }
        for (oname, other) in [("plane", plane), ("cylinder", cylinder)] {
            for c in [5.0, 0.0] {
                let s = roof(n, 1e-3, 1e-3, c * T, true);
                ask(
                    &format!("cost rational-bowl n={n} {oname} c={c}t"),
                    &s,
                    other,
                    &roof_box(2e-3),
                    0.01,
                );
            }
            let s = roof(n, 1e-3, -1e-3, 0.0, true);
            ask(
                &format!("cost rational-saddle n={n} {oname} crossing"),
                &s,
                other,
                &roof_box(2e-3),
                0.01,
            );
        }
    }
    // The rational ring (no pole) under a plane tangent to its outer
    // side at 30° up, clear by 5 t and touching.
    for extra in [0, 16, 64] {
        let ring = Surface::Nurbs(revolved(&ring_meridian(1.0, 0.3, extra)));
        let up = 30f64.to_radians();
        let n = Vec3::new(up.pcos(), 0.0, up.psin());
        let touch = Vec3::new(1.0, 0.0, 0.0) + n * 0.3;
        for c in [5.0, 0.0] {
            ask(
                &format!("cost ring extra={extra} tangent c={c}t"),
                &ring,
                Other::Plane(touch + n * (c * T), n),
                &dome_box(),
                0.01,
            );
        }
    }
    // A dome whose top is a pole (eps 0) or a circle that small.
    for eps in [0.0, 1e-9, 1e-7, 1e-5] {
        let dome = Surface::Nurbs(revolved(&dome_meridian(1.0, eps, 8)));
        for c in [5.0, 0.0, -2.0] {
            ask(
                &format!("cost dome eps={eps:e} over c={c}t"),
                &dome,
                Other::Plane(Vec3::new(0.0, 0.0, 1.0 + c * T), Vec3::Z),
                &dome_box(),
                0.01,
            );
        }
    }
}

/// The dome with control point (i, j) of its net moved by `delta` along
/// `dir`.
fn dome_moved(eps: f64, i: usize, j: usize, dir: Vec3, delta: f64) -> Surface {
    let base = revolved(&dome_meridian(1.0, eps, 8));
    let nv = base.counts().1;
    let mut ctrl = base.control_points().to_vec();
    ctrl[i * nv + j] = ctrl[i * nv + j] + dir * delta;
    Surface::Nurbs(
        NurbsSurface::new(
            2,
            2,
            base.knots_u().to_vec(),
            base.knots_v().to_vec(),
            base.counts().0,
            nv,
            ctrl,
            base.weights().to_vec(),
        )
        .unwrap(),
    )
}

/// Greville places of a degree-2 knot vector.
fn greville(knots: &[f64]) -> Vec<f64> {
    (0..knots.len() - 3)
        .map(|i| 0.5 * (knots[i + 1] + knots[i + 2]))
        .collect()
}

/// The exemption: a bump of the dome through the plane `depth` t, near
/// the pole (the plane over the top, 5 t clear) or halfway down (the
/// plane tangent at the colatitude of row 5, 5 t clear), on a dome with a
/// pole and on one with a hole of 1e-4 at its top.
#[test]
#[ignore = "probe: cargo test --release -- --ignored --nocapture"]
fn r12_exemption() {
    for eps in [0.0, 1e-4] {
        let base = revolved(&dome_meridian(1.0, eps, 8));
        let gu = greville(base.knots_u());
        let gv = greville(base.knots_v());
        for (place, j) in [("near-pole", 1_usize), ("halfway", 5)] {
            let i = 0;
            let (u, v) = (gu[i], gv[j]);
            let p = base.eval(u, v);
            let n = p.normalized().unwrap();
            // The plane: over the top, or tangent at the bump's place.
            let (o, normal) = if place == "near-pole" {
                (Vec3::new(0.0, 0.0, 1.0 + 5.0 * T), Vec3::Z)
            } else {
                (n * (1.0 + 5.0 * T), n)
            };
            let other = Other::Plane(o, normal);
            for depth in [20.0, 2.5] {
                // The move along the plane's normal that takes the dome's
                // point at the control's Greville place `depth` t through.
                let f0 = other.signed(p);
                let moved = dome_moved(eps, i, j, normal, 1.0);
                let peak = other.signed(moved.eval(u, v)) - f0;
                let delta = (depth * T - f0) / peak;
                let s = dome_moved(eps, i, j, normal, delta);
                ask(
                    &format!("exempt eps={eps:e} {place} {depth}t"),
                    &s,
                    other,
                    &dome_box(),
                    0.005,
                );
            }
        }
    }
}

/// A surface of revolution like [`revolved`], its circle refined with
/// `per_quarter` more knots in each quarter (so a moved control point
/// makes a narrow bump).
fn revolved_fine(meridian: &NurbsCurve, per_quarter: usize) -> NurbsSurface {
    let (ku, net) = circle_net();
    let circle = NurbsCurve::new(
        2,
        ku,
        net.iter().map(|&(a, b, _)| Vec3::new(a, b, 0.0)).collect(),
        net.iter().map(|&(_, _, w)| w).collect(),
    )
    .unwrap();
    let mut inner = Vec::new();
    for q in 0..4 {
        for k in 1..=per_quarter {
            inner.push(0.25 * (q as f64 + k as f64 / (per_quarter + 1) as f64));
        }
    }
    let circle = craft3d_geom::refine::with_knots(&circle, &inner).unwrap();
    let mpts = meridian.control_points();
    let mw = meridian.weights();
    let nv = mpts.len();
    let mut ctrl = Vec::new();
    let mut weights = Vec::new();
    for (c, &cw) in circle.control_points().iter().zip(circle.weights()) {
        for j in 0..nv {
            let (r, z) = (mpts[j].x, mpts[j].z);
            ctrl.push(Vec3::new(r * c.x, r * c.y, z));
            weights.push(cw * mw[j]);
        }
    }
    NurbsSurface::new(
        2,
        meridian.degree(),
        circle.knots().to_vec(),
        meridian.knots().to_vec(),
        circle.control_points().len(),
        nv,
        ctrl,
        weights,
    )
    .unwrap()
}

/// The exemption with narrow bumps: the dome refined to 64 spans down and
/// 32 around, a bump 20 and 2.5 t through near the pole (the plane over
/// the top 5 t clear) and halfway down (the plane tangent there), on the
/// dome with a pole and on one with a hole of 1e-4 at its top.
#[test]
#[ignore = "probe: cargo test --release -- --ignored --nocapture"]
fn r12_narrow() {
    for eps in [0.0, 1e-4] {
        let base = revolved_fine(&dome_meridian(1.0, eps, 64), 7);
        let gu = greville(base.knots_u());
        let gv = greville(base.knots_v());
        let nv = base.counts().1;
        for (place, j) in [("near-pole", 2_usize), ("halfway", 36)] {
            let i = 1;
            let (u, v) = (gu[i], gv[j]);
            let p = base.eval(u, v);
            let n = p.normalized().unwrap();
            let (o, normal) = if place == "near-pole" {
                (Vec3::new(0.0, 0.0, 1.0 + 5.0 * T), Vec3::Z)
            } else {
                (n * (1.0 + 5.0 * T), n)
            };
            let other = Other::Plane(o, normal);
            let moved_by = |delta: f64| {
                let mut ctrl = base.control_points().to_vec();
                ctrl[i * nv + j] = ctrl[i * nv + j] + normal * delta;
                Surface::Nurbs(
                    NurbsSurface::new(
                        2,
                        2,
                        base.knots_u().to_vec(),
                        base.knots_v().to_vec(),
                        base.counts().0,
                        nv,
                        ctrl,
                        base.weights().to_vec(),
                    )
                    .unwrap(),
                )
            };
            for depth in [20.0, 2.5] {
                let f0 = other.signed(p);
                let peak = other.signed(moved_by(1.0).eval(u, v)) - f0;
                let delta = (depth * T - f0) / peak;
                ask(
                    &format!("narrow eps={eps:e} {place} {depth}t"),
                    &moved_by(delta),
                    other,
                    &dome_box(),
                    0.002,
                );
            }
        }
    }
}

/// The exemption measured where a miss can happen: a flat dome (a sphere
/// of radius 1000, a cap one unit across, 64 spans down and 32 around)
/// under a plane 5 t clear of it at a stationary point of their gap (the
/// pole, or halfway to the rim), with a narrow bump 20 or 2.5 t through
/// the plane 0.08 beside that point (five spans down): on the dome with
/// a pole (the cap not taken: main's disc) and on the same dome with a
/// hole of 1e-4 at its top (no pole: the cap).
#[test]
#[ignore = "probe: cargo test --release -- --ignored --nocapture"]
fn r12_beside() {
    let big = 1000.0;
    let alpha = 1.0 / big;
    for eps in [0.0, 1e-4] {
        let meridian = dome_meridian(alpha, eps / big, 64);
        // Scaled to the radius `big`, the top at z = big.
        let pts: Vec<Vec3> = meridian.control_points().iter().map(|p| *p * big).collect();
        let meridian = NurbsCurve::new(
            meridian.degree(),
            meridian.knots().to_vec(),
            pts,
            meridian.weights().to_vec(),
        )
        .unwrap();
        let base = revolved_fine(&meridian, 7);
        let gu = greville(base.knots_u());
        let gv = greville(base.knots_v());
        let nv = base.counts().1;
        let within = Bbox3::from_points(vec![
            Vec3::new(-1.2, -1.2, big - 0.2),
            Vec3::new(1.2, 1.2, big + 0.05),
        ]);
        for (place, at_row, bump_row) in [("pole", 0_usize, 5_usize), ("halfway", 33, 38)] {
            let i = 1;
            let p = base.eval(gu[i], gv[at_row]);
            let n = p.normalized().unwrap();
            let (o, normal) = if place == "pole" {
                (Vec3::new(0.0, 0.0, big + 5.0 * T), Vec3::Z)
            } else {
                (p + n * (5.0 * T), n)
            };
            let other = Other::Plane(o, normal);
            let (u, v) = (gu[i], gv[bump_row]);
            let q = base.eval(u, v);
            let moved_by = |delta: f64| {
                let mut ctrl = base.control_points().to_vec();
                ctrl[i * nv + bump_row] = ctrl[i * nv + bump_row] + normal * delta;
                Surface::Nurbs(
                    NurbsSurface::new(
                        2,
                        2,
                        base.knots_u().to_vec(),
                        base.knots_v().to_vec(),
                        base.counts().0,
                        nv,
                        ctrl,
                        base.weights().to_vec(),
                    )
                    .unwrap(),
                )
            };
            for depth in [20.0, 2.5] {
                let f0 = other.signed(q);
                let peak = other.signed(moved_by(1.0).eval(u, v)) - f0;
                let delta = (depth * T - f0) / peak;
                ask(
                    &format!(
                        "beside eps={eps:e} {place} bump {:.3} away {depth}t",
                        p.distance(q)
                    ),
                    &moved_by(delta),
                    other,
                    &within,
                    0.002,
                );
            }
            ask(
                &format!("beside eps={eps:e} {place} no bump"),
                &Surface::Nurbs(base.clone()),
                other,
                &within,
                0.002,
            );
        }
    }
}
