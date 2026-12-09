//! The ninth review's probe of check/coincident-band (2026-12-08, taken
//! into the tests with its cases as they were, `MISSED` counted): the
//! disc's bound and cap against an oracle of its own: the sign of the true gap between the two surfaces on a 600 × 600
//! grid of the roof's parameters, every resolved sign change a place some
//! curve of the answer must pass within 0.01 of (MISS otherwise), with the
//! discs the march makes printed (R9DISC, on stderr like every line here,
//! so they come in order). Roofs: B-splines of degree 2 to 7, 1 to 200
//! spans, even and uneven knots, a double knot, rational weights, over a
//! bowl, a saddle or a trough, with dips through the other surface
//! (several, shallow, at the old disc's rim, on the crease) or an island:
//! a second bowl of the same curvature dipping through, fenced by spans
//! where the roof stays clear. The other surface a plane (the bound), a
//! cylinder, a ball (the bound from d7d0abe6), a torus, or a flat spline
//! walked as the chart (degree 1) or measured against (degree 8), and the
//! plane under the same roof made rational (the cap, where no bound is
//! had; removed on 2026-12-09: the disc there is `main`'s again).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::needless_range_loop,
    clippy::type_complexity,
    clippy::neg_cmp_op_on_partial_ord,
    clippy::too_many_arguments
)]

use craft3d_geom::intersect::{MeetingCurve, SurfaceMeeting, meet_surfaces};
use craft3d_geom::{Cylinder, NurbsSurface, Plane, Sphere, Surface, Torus};
use craft3d_math::{Bbox3, Frame, Portable, Tolerance, Transform, Vec3};
use std::collections::HashMap;

thread_local! {
    /// The meetings of this thread that missed a resolved place of the
    /// truth (refusals not counted).
    static MISSED: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// The misses counted since the last call, and the count set to nothing.
fn missed_since() -> usize {
    MISSED.with(|m| m.replace(0))
}

fn tolerance(k: f64) -> Tolerance {
    Tolerance::new(1e-6 * k, 1e-9).unwrap()
}

/// The polar form of `(x − q)²` at the knots `a` (degree `a.len()`):
/// the second elementary symmetric function of `a − q` over `C(p, 2)`.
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

/// A roof `z = ax x² + ay y² + c` over [-1, 1]² as a clamped B-spline of
/// degree `p` and `n` spans each way (exact: each control value the
/// blossom), with dips, islands, a double knot, rational weights.
#[derive(Clone, Debug)]
struct Spec {
    p: usize,
    n: usize,
    uneven: bool,
    ax: f64,
    ay: f64,
    c: f64,
    /// (x0, y0, depth in tolerances through the other surface).
    dips: Vec<(f64, f64, f64)>,
    /// Islands: the control points whose Greville places lie within an
    /// island's radius of its middle take its blossom ([`Island`]).
    islands: Vec<Island>,
    /// A double knot (in x) at this place.
    crease: Option<f64>,
    rational: bool,
}

/// A second bowl about `q` with the gap's own curvature (the roof's plus
/// the other surface's falling away, `k` each way, as a paraboloid), its
/// bottom `depth` tolerances through the other surface, whose height at
/// `q` is `other.z(q)`: the roof there is the blossom of
/// `(ax + kx)(x − qx)² − kx x² + (ay + ky)(y − qy)² − ky y² + lift`.
#[derive(Clone, Copy, Debug)]
struct Island {
    q: (f64, f64),
    radius: f64,
    k: (f64, f64),
    lift: f64,
}

impl Island {
    fn new(q: (f64, f64), radius: f64, depth: f64, other: &Other) -> Island {
        let k = other.falls();
        let lift = other.z(q.0, q.1) + k.0 * q.0 * q.0 + k.1 * q.1 * q.1 - depth * 1e-6;
        Island { q, radius, k, lift }
    }
}

impl Spec {
    fn new(p: usize, n: usize, ax: f64, ay: f64, c: f64) -> Spec {
        Spec {
            p,
            n,
            uneven: false,
            ax,
            ay,
            c,
            dips: Vec::new(),
            islands: Vec::new(),
            crease: None,
            rational: false,
        }
    }

    fn knots(&self) -> Vec<f64> {
        let p = self.p;
        let mut inner: Vec<f64> = (1..self.n)
            .map(|i| {
                let t = i as f64 / self.n as f64;
                if self.uneven {
                    t + 0.12 * (2.0 * std::f64::consts::PI * t).psin()
                        / (2.0 * std::f64::consts::PI)
                } else {
                    t
                }
            })
            .collect();
        if let Some(xc) = self.crease {
            let tc = 0.5 * (xc + 1.0);
            inner.push(tc);
            inner.push(tc);
            inner.sort_by(f64::total_cmp);
        }
        let mut k = vec![0.0; p + 1];
        k.extend(inner);
        k.extend(vec![1.0; p + 1]);
        k
    }

    /// The highest the roof stands over [-1, 1]² (for the box).
    fn top(&self) -> f64 {
        self.ax.max(0.0) + self.ay.max(0.0) + self.c.max(0.0)
    }

    /// The surface at scale `k`, with the dips' moves `deltas` (one per
    /// dip) at their control points.
    fn build(&self, k: f64, deltas: &[f64]) -> Surface {
        let p = self.p;
        let t = self.knots();
        let m = t.len() - p - 1;
        let xs: Vec<f64> = t.iter().map(|s| 2.0 * s - 1.0).collect();
        let knots_of = |i: usize| &xs[i + 1..i + 1 + p];
        let greville = |i: usize| knots_of(i).iter().sum::<f64>() / p as f64;
        let nearest = |c: f64| {
            (0..m)
                .min_by(|&a, &b| (greville(a) - c).abs().total_cmp(&(greville(b) - c).abs()))
                .unwrap()
        };
        let moved: Vec<(usize, usize, f64)> = self
            .dips
            .iter()
            .zip(deltas)
            .map(|(&(x0, y0, _), &d)| (nearest(x0), nearest(y0), d))
            .collect();
        let mut ctrl = Vec::with_capacity(m * m);
        let mut weights = Vec::with_capacity(m * m);
        for i in 0..m {
            for j in 0..m {
                let (gx, gy) = (greville(i), greville(j));
                let island = self
                    .islands
                    .iter()
                    .find(|is| (gx - is.q.0).phypot(gy - is.q.1) <= is.radius);
                let mut z = match island {
                    Some(is) => {
                        let (kx, ky) = is.k;
                        (self.ax + kx) * square_blossom(knots_of(i), is.q.0)
                            - kx * square_blossom(knots_of(i), 0.0)
                            + (self.ay + ky) * square_blossom(knots_of(j), is.q.1)
                            - ky * square_blossom(knots_of(j), 0.0)
                            + is.lift
                    }
                    None => {
                        self.ax * square_blossom(knots_of(i), 0.0)
                            + self.ay * square_blossom(knots_of(j), 0.0)
                            + self.c
                    }
                };
                for &(di, dj, d) in &moved {
                    if (di, dj) == (i, j) {
                        z += d;
                    }
                }
                ctrl.push(Vec3::new(gx, gy, z) * k);
                weights.push(if self.rational {
                    1.0 + 0.3 * (((i * 7 + j * 3) % 5) as f64) / 4.0
                } else {
                    1.0
                });
            }
        }
        Surface::Nurbs(NurbsSurface::new(p, p, t.clone(), t, m, m, ctrl, weights).unwrap())
    }

    /// The parameters of the control point nearest (x0, y0) (its Greville
    /// place).
    fn greville_uv(&self, x0: f64, y0: f64) -> (f64, f64) {
        let p = self.p;
        let t = self.knots();
        let m = t.len() - p - 1;
        let g: Vec<f64> = (0..m)
            .map(|i| t[i + 1..i + 1 + p].iter().sum::<f64>() / p as f64)
            .collect();
        let near = |c: f64| {
            let tc = 0.5 * (c + 1.0);
            g.iter()
                .copied()
                .min_by(|a, b| (a - tc).abs().total_cmp(&(b - tc).abs()))
                .unwrap()
        };
        (near(x0), near(y0))
    }

    /// The moves that take each dip `depth` tolerances through `other`.
    fn deltas(&self, other: &Other) -> Vec<f64> {
        let zero = vec![0.0; self.dips.len()];
        let base = self.build(1.0, &zero);
        let mut out = Vec::new();
        for (n, &(x0, y0, depth)) in self.dips.iter().enumerate() {
            let (u, v) = self.greville_uv(x0, y0);
            let p0 = base.eval(u, v);
            let gap = p0.z - other.z(p0.x, p0.y);
            let mut unit = zero.clone();
            unit[n] = 1.0;
            let peak = self.build(1.0, &unit).eval(u, v).z - p0.z;
            let sign = if gap >= 0.0 { 1.0 } else { -1.0 };
            out.push(-(gap + sign * depth * 1e-6) / peak);
        }
        out
    }
}

/// The other surface, its highest place (or line) at `z = d t` over the
/// origin: a plane, a cylinder along x, a ball, a torus whose ridge circle
/// passes over the origin, a flat spline of the given degree (1: walked as
/// the chart against any roof of higher degree; 8: measured against).
#[derive(Clone, Copy, Debug)]
enum Other {
    Plane { d: f64 },
    Cylinder { r: f64, d: f64 },
    Ball { r: f64, d: f64 },
    Torus { big: f64, small: f64, d: f64 },
    FlatSpline { d: f64, degree: usize },
}

impl Other {
    fn surface(&self, k: f64) -> Surface {
        match *self {
            Other::Plane { d } => Surface::Plane(Plane::new(
                Frame::WORLD.at(Vec3::new(0.0, 0.0, d * 1e-6) * k).unwrap(),
            )),
            Other::Cylinder { r, d } => {
                let frame =
                    Frame::new(Vec3::new(0.0, 0.0, d * 1e-6 - r) * k, Vec3::X, Vec3::Z).unwrap();
                Surface::Cylinder(Cylinder::new(frame, r * k).unwrap())
            }
            Other::Ball { r, d } => {
                let frame = Frame::WORLD
                    .at(Vec3::new(0.0, 0.0, d * 1e-6 - r) * k)
                    .unwrap();
                Surface::Sphere(Sphere::new(frame, r * k).unwrap())
            }
            Other::Torus { big, small, d } => {
                let frame = Frame::WORLD
                    .at(Vec3::new(-big, 0.0, d * 1e-6 - small) * k)
                    .unwrap();
                Surface::Torus(Torus::new(frame, big * k, small * k).unwrap())
            }
            Other::FlatSpline { d, degree } => {
                let m = degree + 1;
                let mut ctrl = Vec::new();
                for i in 0..m {
                    for j in 0..m {
                        let x = -1.2 + 2.4 * i as f64 / degree as f64;
                        let y = -1.2 + 2.4 * j as f64 / degree as f64;
                        ctrl.push(Vec3::new(x, y, d * 1e-6) * k);
                    }
                }
                let mut knots = vec![0.0; m];
                knots.extend(vec![1.0; m]);
                Surface::Nurbs(
                    NurbsSurface::new(
                        degree,
                        degree,
                        knots.clone(),
                        knots,
                        m,
                        m,
                        ctrl,
                        vec![1.0; m * m],
                    )
                    .unwrap(),
                )
            }
        }
    }

    /// How fast it falls away from its top each way, as a paraboloid
    /// `z = top − kx x² − ky y²` (the torus not needed).
    fn falls(&self) -> (f64, f64) {
        match *self {
            Other::Plane { .. } | Other::FlatSpline { .. } => (0.0, 0.0),
            Other::Cylinder { r, .. } => (0.0, 0.5 / r),
            Other::Ball { r, .. } => (0.5 / r, 0.5 / r),
            Other::Torus { small, .. } => (0.5 / small, 0.0),
        }
    }

    /// Its height over (x, y) near the roof, at scale 1.
    fn z(&self, x: f64, y: f64) -> f64 {
        match *self {
            Other::Plane { d } | Other::FlatSpline { d, .. } => d * 1e-6,
            Other::Cylinder { r, d } => d * 1e-6 - r + (r * r - y * y).max(0.0).sqrt(),
            Other::Ball { r, d } => d * 1e-6 - r + (r * r - x * x - y * y).max(0.0).sqrt(),
            Other::Torus { big, small, d } => {
                let rho = (x + big).phypot(y);
                d * 1e-6 - small + (small * small - (rho - big) * (rho - big)).max(0.0).sqrt()
            }
        }
    }
}

fn turn(k: f64) -> Transform {
    Transform::rotation_about(Vec3::new(1.0, -2.0, 0.5) * k, Vec3::new(1.0, 2.0, 3.0), 0.7).unwrap()
}

fn boxed(k: f64, top: f64, t: Option<&Transform>) -> Bbox3 {
    let mut corners = Vec::new();
    for x in [-1.1, 1.1] {
        for y in [-1.1, 1.1] {
            for z in [-0.05, top + 0.05] {
                let p = Vec3::new(x, y, z) * k;
                corners.push(t.map_or(p, |t| t.point(p)));
            }
        }
    }
    Bbox3::from_points(corners)
}

fn residual(a: &Surface, b: &Surface, curves: &[MeetingCurve]) -> f64 {
    let mut worst = 0.0_f64;
    for c in curves {
        let (t0, t1) = c.range;
        for i in 0..=16 {
            let p = c.curve.eval(t0 + (t1 - t0) * f64::from(i) / 16.0);
            for s in [a, b] {
                let d = match s.project(p) {
                    Ok((u, v)) => s.eval(u, v).distance(p),
                    Err(_) => f64::INFINITY,
                };
                worst = worst.max(d);
            }
        }
    }
    worst
}

const GRID: usize = 600;
const COVER: f64 = 0.01;

/// Meets the roof `spec` with `other` at scale 1, given or turned, and
/// judges the answer against the truth: every resolved sign change of the
/// true gap on the grid a place some curve passes within [`COVER`] of.
fn ask(what: &str, spec: &Spec, other: Other, turned: bool) {
    let k = 1.0;
    let tol = tolerance(k);
    let deltas = spec.deltas(&other);
    let t = turned.then(|| turn(k));
    let place = |s: Surface| match &t {
        Some(t) => s.transformed(t).unwrap(),
        None => s,
    };
    let roof = place(spec.build(k, &deltas));
    let face = place(other.surface(k));
    let back = t.as_ref().map(|t| t.inverse().unwrap());
    let within = boxed(k, spec.top(), t.as_ref());
    let label = format!("{what} {}", if turned { "turned" } else { "given" });
    eprintln!("R9CASE {label}");
    let started = std::time::Instant::now();
    let (got, units) =
        craft3d_geom::allowance::measured(|| meet_surfaces(&roof, &face, &within, &tol));
    let took = started.elapsed().as_secs_f64();
    eprintln!("R9WORK {label}: {units} units");
    // The truth on the grid of the roof's parameters, at scale 1.
    let truth = spec.build(1.0, &deltas);
    let mut fs = vec![0.0; (GRID + 1) * (GRID + 1)];
    let mut xy = vec![(0.0, 0.0); (GRID + 1) * (GRID + 1)];
    for i in 0..=GRID {
        for j in 0..=GRID {
            let p = truth.eval(i as f64 / GRID as f64, j as f64 / GRID as f64);
            fs[i * (GRID + 1) + j] = p.z - other.z(p.x, p.y);
            xy[i * (GRID + 1) + j] = (p.x, p.y);
        }
    }
    let mut zeros: Vec<(f64, f64)> = Vec::new();
    let mut uncertain = 0_usize;
    for i in 2..GRID - 1 {
        for j in 2..GRID - 1 {
            let at = |a: usize, b: usize| (fs[a * (GRID + 1) + b], xy[a * (GRID + 1) + b]);
            for (a, b) in [((i, j), (i + 1, j)), ((i, j), (i, j + 1))] {
                let ((f0, p0), (f1, p1)) = (at(a.0, a.1), at(b.0, b.1));
                if !(f0 * f1 < 0.0) {
                    continue;
                }
                let h = (p1.0 - p0.0).phypot(p1.1 - p0.1);
                if !(h > 0.0) || (f1 - f0).abs() / h * COVER < 1e-6 {
                    uncertain += 1;
                    continue;
                }
                let s = f0 / (f0 - f1);
                zeros.push((p0.0 + (p1.0 - p0.0) * s, p0.1 + (p1.1 - p0.1) * s));
            }
        }
    }
    let m = match got {
        Err(e) => {
            eprintln!(
                "R9 {label}: refused: {e} | zeros {} uncertain {uncertain} [{took:.2}s]",
                zeros.len()
            );
            return;
        }
        Ok(SurfaceMeeting::Meets(m)) => m,
        Ok(other_answer) => {
            let kind = match other_answer {
                SurfaceMeeting::None => "none",
                _ => "coincident",
            };
            let first: Vec<String> = zeros
                .iter()
                .take(2)
                .map(|(x, y)| format!("({x:.4},{y:.4})"))
                .collect();
            eprintln!(
                "R9 {label}: {kind} | zeros {} uncertain {uncertain} MISS {} {} [{took:.2}s]",
                zeros.len(),
                zeros.len(),
                first.join(" ")
            );
            if !zeros.is_empty() {
                MISSED.with(|m| m.set(m.get() + 1));
            }
            return;
        }
    };
    let cell = |x: f64, y: f64| ((x / COVER).floor() as i64, (y / COVER).floor() as i64);
    let mut grid: HashMap<(i64, i64), Vec<Vec3>> = HashMap::new();
    for c in &m.curves {
        let (t0, t1) = c.range;
        for i in 0..=2048 {
            let p = c.curve.eval(t0 + (t1 - t0) * f64::from(i) / 2048.0);
            let p = back.as_ref().map_or(p, |b| b.point(p)) * (1.0 / k);
            grid.entry(cell(p.x, p.y)).or_default().push(p);
        }
    }
    let mut missed = Vec::new();
    for &(x, y) in &zeros {
        let (cx, cy) = cell(x, y);
        let hit = (-1..=1).any(|dx| {
            (-1..=1).any(|dy| {
                grid.get(&(cx + dx, cy + dy))
                    .is_some_and(|l| l.iter().any(|p| (p.x - x).phypot(p.y - y) <= COVER))
            })
        });
        if !hit {
            missed.push((x, y));
        }
    }
    if !missed.is_empty() {
        MISSED.with(|m| m.set(m.get() + 1));
    }
    let res = residual(&roof, &face, &m.curves) / tol.linear;
    let first: Vec<String> = missed
        .iter()
        .take(2)
        .map(|(x, y)| format!("({x:.4},{y:.4})"))
        .collect();
    eprintln!(
        "R9 {label}: curves {} points {} | zeros {} uncertain {uncertain} MISS {} {} | res {res:.3}t [{took:.2}s]",
        m.curves.len(),
        m.points.len(),
        zeros.len(),
        missed.len(),
        first.join(" ")
    );
}

const AT: [(f64, f64); 3] = [(0.0875, 0.0125), (0.15, 0.0125), (0.3, 0.0125)];

fn bowl(p: usize, n: usize) -> Spec {
    Spec::new(p, n, 1e-3, 1e-3, 5e-6)
}

fn saddle(p: usize, n: usize) -> Spec {
    Spec::new(p, n, 1e-3, -1e-3, 0.0)
}

fn both(what: &str, spec: &Spec, other: Other) {
    for turned in [false, true] {
        ask(what, spec, other, turned);
    }
}

/// The bound (a polynomial spline against a plane): degrees 2 to 7, 1 to
/// 200 spans, the bowl 5 t over the plane and the saddle on it, a dip 20 t
/// through at 0.0875, 0.15 and 0.3 from the point; shallow dips (3 and 6
/// t); uneven knots; three dips at once; a dip on a double knot; a dip at
/// the old disc's rim.
#[test]
#[ignore = "full breadth, a probe: cargo test --release -- --ignored; its numbers are recorded in docs/design/booleans.md › A closed curve inside a disc"]
fn r9_bound() {
    missed_since();
    let plane = Other::Plane { d: 0.0 };
    for (p, n) in [
        (2, 16),
        (2, 80),
        (2, 200),
        (3, 40),
        (3, 160),
        (5, 40),
        (7, 24),
        (7, 1),
    ] {
        for (name, base) in [("bowl", bowl(p, n)), ("saddle", saddle(p, n))] {
            for &(x0, y0) in &AT {
                let mut s = base.clone();
                s.dips = vec![(x0, y0, 20.0)];
                both(
                    &format!("bound {name} p={p} n={n} dip=({x0},{y0}) 20t"),
                    &s,
                    plane,
                );
            }
        }
    }
    for depth in [3.0, 6.0] {
        for (name, base) in [("bowl", bowl(2, 80)), ("saddle", saddle(2, 80))] {
            for &(x0, y0) in &AT {
                let mut s = base.clone();
                s.dips = vec![(x0, y0, depth)];
                both(
                    &format!("bound {name} p=2 n=80 dip=({x0},{y0}) {depth}t"),
                    &s,
                    plane,
                );
            }
        }
    }
    for (p, n) in [(2, 80), (3, 40)] {
        for (name, base) in [("bowl", bowl(p, n)), ("saddle", saddle(p, n))] {
            for &(x0, y0) in &AT {
                let mut s = base.clone();
                s.uneven = true;
                s.dips = vec![(x0, y0, 20.0)];
                both(
                    &format!("bound uneven {name} p={p} n={n} dip=({x0},{y0})"),
                    &s,
                    plane,
                );
            }
            let mut s = base.clone();
            s.dips = vec![
                (0.0875, 0.0125, 20.0),
                (-0.15, 0.05, 20.0),
                (0.02, -0.2, 20.0),
            ];
            both(&format!("bound three-dips {name} p={p} n={n}"), &s, plane);
            let mut s = base.clone();
            s.dips = vec![(0.44, 0.0125, 20.0)];
            both(
                &format!("bound rim {name} p={p} n={n} dip=(0.44,0.0125)"),
                &s,
                plane,
            );
        }
    }
    eprintln!(
        "R9-TOTAL r9_bound: {} missed (counted, not held)",
        missed_since()
    );
}

/// A dip on a double knot (a crease, C0 for degree 2), off the uniform
/// knots (a knot there already would make it triple).
#[test]
fn r9_crease() {
    missed_since();
    let plane = Other::Plane { d: 0.0 };
    for (name, base) in [("bowl", bowl(2, 80)), ("saddle", saddle(2, 80))] {
        let mut s = base.clone();
        s.crease = Some(0.1125);
        s.dips = vec![(0.1125, 0.0125, 20.0)];
        both(
            &format!("bound crease {name} p=2 n=80 at 0.1125"),
            &s,
            plane,
        );
    }
    let missed = missed_since();
    eprintln!("R9-TOTAL r9_crease: {missed} missed");
    assert_eq!(
        missed, 0,
        "a dip on a crease (a C0 knot line): a closed curve missed"
    );
}

/// An island: a second bowl of the roof's own curvature 20 (or 3) t
/// through the plane, fenced by spans where the roof stays clear of it,
/// between the rings of the disc about the bowl's bottom (5 t clear, or
/// touching). Each span of the island is the island's quadratic exactly
/// and each of the fence keeps the sign: the bound on whole spans fails
/// on the fence, the bound on pieces with the sign rule (365a6c2b) passes
/// every piece.
#[test]
fn r9_island() {
    missed_since();
    let plane = Other::Plane { d: 0.0 };
    for (a, n, radius) in [(0.05, 200, 0.06), (0.5, 400, 0.03), (0.005, 100, 0.12)] {
        for c in [5e-6, 0.0] {
            for (qx, qy) in [(0.35, 0.1), (0.3, -0.2), (0.17, 0.05)] {
                for depth in [20.0, 3.0] {
                    let mut s = Spec::new(2, n, a, a, c);
                    s.islands = vec![Island::new((qx, qy), radius, depth, &plane)];
                    both(
                        &format!("island a={a} n={n} c={c:e} q=({qx},{qy}) R={radius} {depth}t"),
                        &s,
                        plane,
                    );
                }
            }
        }
    }
    // The island against the other bounded fields (d7d0abe6).
    for (name, other) in [
        ("cylinder", Other::Cylinder { r: 5.0, d: 0.0 }),
        ("ball", Other::Ball { r: 5.0, d: 0.0 }),
    ] {
        for (qx, qy) in [(0.35, 0.1), (0.3, -0.2)] {
            let mut s = Spec::new(2, 200, 0.05, 0.05, 5e-6);
            s.islands = vec![Island::new((qx, qy), 0.06, 20.0, &other)];
            both(
                &format!("island {name} a=0.05 n=200 q=({qx},{qy})"),
                &s,
                other,
            );
        }
    }
    let missed = missed_since();
    eprintln!("R9-TOTAL island: {missed} missed");
    assert_eq!(missed, 0, "the island: a closed curve missed");
}

/// The cap's families (no bound on 0f6af38e; the cap removed on
/// 2026-12-09, the misses counted): the bowl 5 t over the other surface
/// with a dip 20 t through it, on roofs of 80, 16 and 1 span (degree 2, 2,
/// 7), against a cylinder, a ball, a torus, a flat spline walked (degree 1)
/// or measured against (degree 8), and a plane under the same roof made
/// rational; the saddle on a cylinder and under a walked flat spline.
#[test]
#[ignore = "full breadth, a probe: cargo test --release -- --ignored; its numbers are recorded in docs/design/booleans.md › A closed curve inside a disc"]
fn r9_cap() {
    missed_since();
    let others = [
        ("cylinder", Other::Cylinder { r: 5.0, d: 0.0 }),
        ("ball", Other::Ball { r: 5.0, d: 0.0 }),
        (
            "torus",
            Other::Torus {
                big: 10.0,
                small: 2.0,
                d: 0.0,
            },
        ),
        ("flat-walked", Other::FlatSpline { d: 0.0, degree: 1 }),
        ("flat-measured", Other::FlatSpline { d: 0.0, degree: 8 }),
    ];
    for (p, n) in [(2, 80), (2, 16), (7, 1)] {
        for &(x0, y0) in &AT {
            for &(name, other) in &others {
                let mut s = bowl(p, n);
                s.dips = vec![(x0, y0, 20.0)];
                both(
                    &format!("cap bowl {name} p={p} n={n} dip=({x0},{y0})"),
                    &s,
                    other,
                );
            }
            let mut s = bowl(p, n);
            s.rational = true;
            s.dips = vec![(x0, y0, 20.0)];
            both(
                &format!("cap bowl rational-plane p={p} n={n} dip=({x0},{y0})"),
                &s,
                Other::Plane { d: 0.0 },
            );
            for &(name, other) in &[
                ("cylinder", Other::Cylinder { r: 5.0, d: 0.0 }),
                ("flat-walked", Other::FlatSpline { d: 0.0, degree: 1 }),
            ] {
                let mut s = saddle(p, n);
                s.dips = vec![(x0, y0, 20.0)];
                both(
                    &format!("cap saddle {name} p={p} n={n} dip=({x0},{y0})"),
                    &s,
                    other,
                );
            }
        }
    }
    eprintln!(
        "R9-TOTAL r9_cap: {} missed (counted, not held)",
        missed_since()
    );
}

/// The discs of a touch along a line (`one_sided`): the trough `1e-3 x²`
/// on the plane (touching along x = 0), a dip 20 t through it 0.05 to 0.35
/// from the line.
#[test]
#[ignore = "full breadth, a probe: cargo test --release -- --ignored; its numbers are recorded in docs/design/booleans.md › A closed curve inside a disc"]
fn r9_one_sided() {
    missed_since();
    for (p, n) in [(2, 80), (3, 40)] {
        for x0 in [0.05, 0.1, 0.2, 0.35] {
            let mut s = Spec::new(p, n, 1e-3, 0.0, 0.0);
            s.dips = vec![(x0, 0.0125, 20.0)];
            both(
                &format!("one-sided line p={p} n={n} dip=({x0},0.0125)"),
                &s,
                Other::Plane { d: 0.0 },
            );
        }
    }
    let missed = missed_since();
    eprintln!("R9-TOTAL r9_one_sided: {missed} missed");
    assert_eq!(
        missed, 0,
        "beside a touch along a line: a closed curve missed"
    );
}

/// PROBE (ignored): the review's cap families with the bowl touching the
/// other face (its lowest point on it) instead of 5 tolerances clear: over
/// a torus, and a rational bowl on a plane, the dip 20 tolerances through
/// beside it (`R9 touchcap` lines).
#[test]
#[ignore = "probe: cargo test --release -- --ignored --nocapture"]
fn probe_touch_cap() {
    for (p, n) in [(2, 80), (2, 16), (7, 1)] {
        for &(x0, y0) in &AT {
            let mut s = Spec::new(p, n, 1e-3, 1e-3, 0.0);
            s.dips = vec![(x0, y0, 20.0)];
            both(
                &format!("touchcap bowl torus p={p} n={n} dip=({x0},{y0})"),
                &s,
                Other::Torus {
                    big: 10.0,
                    small: 2.0,
                    d: 0.0,
                },
            );
            let mut s = Spec::new(p, n, 1e-3, 1e-3, 0.0);
            s.rational = true;
            s.dips = vec![(x0, y0, 20.0)];
            both(
                &format!("touchcap bowl rational-plane p={p} n={n} dip=({x0},{y0})"),
                &s,
                Other::Plane { d: 0.0 },
            );
        }
    }
}
