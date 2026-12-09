//! The ninth review's probe of check/coincident-band (2026-12-08, taken
//! into the tests with its cases as they were, no wrong body held):
//! booleans through the meetings `review_r9_probe.rs` asks of the march,
//! each judged by witnesses whose side of both operands is known in
//! closed form (the pocket a dip or an island makes through the other
//! face, rings about it, in the film and the gap), classified against the
//! result by the kernel's rays, with `topo::check` and `verify`. A block
//! under a spline roof (`block_under`) against
//! - a block whose top face is a flat spline of degree 1 (or 2 under a
//!   cubic roof), which the march walked as its chart (since then it is
//!   not walked against a face that bends, `meet.rs`, and the bound is
//!   its plane's);
//! - the plate over it (a plane: the bound), for comparison;
//! - a rod (a cylinder) or the plate under a roof of one span of degree 7
//!   with a dip inside the span;
//! - the plate over a roof with an island: a second bowl of the roof's
//!   own curvature through the plate, fenced by spans that keep clear.

// Test code: a failure in a helper is a failed test.
#![allow(
    clippy::unwrap_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::needless_range_loop,
    clippy::too_many_arguments
)]

use craft3d_geom::{NurbsSurface, Surface};
use craft3d_kernel::boolean::BooleanOp::{Intersect, Subtract, Union};
use craft3d_kernel::boolean::{Place, VerifyOptions, boolean, classify_points, verify};
use craft3d_kernel::primitives;
use craft3d_math::{Frame, Portable, Tolerance, Transform, Vec3};
use craft3d_testkit::trimmed::block_under;
use craft3d_topo::{Body, check};

/// The roof's height over the block's floor.
const ROOF: f64 = 3.0;
/// The rod's radius.
const RADIUS: f64 = 5.0;

fn tolerance() -> Tolerance {
    Tolerance::new(1e-6, 1e-9).unwrap()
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

/// The other operand. Its face the roof meets lies at `ROOF` over the
/// origin (its top line for the rod).
#[derive(Clone, Copy, PartialEq, Debug)]
enum Other {
    /// A plate over [-2, 2]² from `ROOF` to `ROOF + 0.5`: the roof
    /// inside it, a dip through its bottom.
    Plate,
    /// A block over [-2, 2]² from `ROOF − 4` to `ROOF` whose top is a
    /// flat spline of this degree: the roof over it.
    FlatBelow(usize),
    /// A cylinder of radius 5 along x from −2 to 2, its top line at
    /// `ROOF`: the roof over it.
    Rod,
}

impl Other {
    /// Its face's height over (x, y), less `ROOF`.
    fn face(self, _x: f64, y: f64) -> f64 {
        match self {
            Other::Plate | Other::FlatBelow(_) => 0.0,
            Other::Rod => -(RADIUS - (RADIUS * RADIUS - y * y).max(0.0).sqrt()),
        }
    }

    /// How fast its face falls away from its top, as a paraboloid.
    fn falls(self) -> (f64, f64) {
        match self {
            Other::Plate | Other::FlatBelow(_) => (0.0, 0.0),
            Other::Rod => (0.0, 0.5 / RADIUS),
        }
    }

    fn inside(self, p: Vec3) -> bool {
        match self {
            Other::Plate => p.x.abs() < 2.0 && p.y.abs() < 2.0 && p.z > ROOF && p.z < ROOF + 0.5,
            Other::FlatBelow(_) => {
                p.x.abs() < 2.0 && p.y.abs() < 2.0 && p.z > ROOF - 4.0 && p.z < ROOF
            }
            Other::Rod => {
                let up = p.z - (ROOF - RADIUS);
                p.x.abs() < 2.0 && p.y * p.y + up * up < RADIUS * RADIUS
            }
        }
    }

    fn body(self) -> Body {
        match self {
            Other::Plate => {
                let frame = Frame::WORLD.at(Vec3::new(-2.0, -2.0, ROOF)).unwrap();
                primitives::block(&frame, 4.0, 4.0, 0.5).unwrap()
            }
            Other::FlatBelow(degree) => {
                let m = degree + 1;
                let mut ctrl = Vec::new();
                for i in 0..m {
                    for j in 0..m {
                        let x = -2.0 + 4.0 * i as f64 / degree as f64;
                        let y = -2.0 + 4.0 * j as f64 / degree as f64;
                        ctrl.push(Vec3::new(x, y, 4.0));
                    }
                }
                let mut knots = vec![0.0; m];
                knots.extend(vec![1.0; m]);
                let flat = NurbsSurface::new(
                    degree,
                    degree,
                    knots.clone(),
                    knots,
                    m,
                    m,
                    ctrl,
                    vec![1.0; m * m],
                )
                .unwrap();
                block_under(flat)
                    .unwrap()
                    .transformed(&Transform::translation(Vec3::new(0.0, 0.0, ROOF - 4.0)))
                    .unwrap()
            }
            Other::Rod => {
                let frame =
                    Frame::new(Vec3::new(-2.0, 0.0, ROOF - RADIUS), Vec3::X, Vec3::Z).unwrap();
                primitives::cylinder(&frame, RADIUS, 4.0).unwrap()
            }
        }
    }
}

/// The roof `ROOF + ax x² + ay y² + c` over [-1, 1]², a clamped spline of
/// degree `p` and `n` spans each way, with dips `depth` tolerances through
/// the other face (a control point moved) or an island (the control points
/// within `radius` of `q` on a bowl of the gap's own curvature about `q`,
/// `depth` through).
#[derive(Clone, Debug)]
struct Roof {
    p: usize,
    n: usize,
    ax: f64,
    ay: f64,
    c: f64,
    dips: Vec<(f64, f64, f64)>,
    island: Option<((f64, f64), f64, f64)>,
}

impl Roof {
    fn knots(&self) -> Vec<f64> {
        let mut k = vec![0.0; self.p + 1];
        k.extend((1..self.n).map(|i| i as f64 / self.n as f64));
        k.extend(vec![1.0; self.p + 1]);
        k
    }

    fn surface(&self, other: Other, deltas: &[f64]) -> NurbsSurface {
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
        let (kx, ky) = other.falls();
        let mut ctrl = Vec::with_capacity(m * m);
        for i in 0..m {
            for j in 0..m {
                let (gx, gy) = (greville(i), greville(j));
                let mut z = match self.island {
                    Some(((qx, qy), radius, depth)) if (gx - qx).phypot(gy - qy) <= radius => {
                        let lift = other.face(qx, qy) + kx * qx * qx + ky * qy * qy - depth * 1e-6;
                        (self.ax + kx) * square_blossom(knots_of(i), qx)
                            - kx * square_blossom(knots_of(i), 0.0)
                            + (self.ay + ky) * square_blossom(knots_of(j), qy)
                            - ky * square_blossom(knots_of(j), 0.0)
                            + lift
                    }
                    _ => {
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
                ctrl.push(Vec3::new(gx, gy, ROOF + z));
            }
        }
        NurbsSurface::new(p, p, t.clone(), t, m, m, ctrl, vec![1.0; m * m]).unwrap()
    }

    /// The moves that take each dip `depth` tolerances through `other`'s
    /// face, at the dip's control point's Greville place.
    fn deltas(&self, other: Other) -> Vec<f64> {
        let zero = vec![0.0; self.dips.len()];
        let base = Surface::Nurbs(self.surface(other, &zero));
        let t = self.knots();
        let p = self.p;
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
        let mut out = Vec::new();
        for (k, &(x0, y0, depth)) in self.dips.iter().enumerate() {
            let (u, v) = (near(x0), near(y0));
            let p0 = base.eval(u, v);
            let gap = p0.z - ROOF - other.face(p0.x, p0.y);
            let mut unit = zero.clone();
            unit[k] = 1.0;
            let peak = Surface::Nurbs(self.surface(other, &unit)).eval(u, v).z - p0.z;
            out.push(-(gap + depth * 1e-6) / peak);
        }
        out
    }
}

/// Places whose side of both operands is known, each at least three
/// tolerances from the roof and from the other face: about `at` (the
/// pocket) and on rings about it.
fn witnesses(h: &dyn Fn(f64, f64) -> f64, other: Other, at: (f64, f64)) -> Vec<Vec3> {
    let mut out = Vec::new();
    let mut put = |x: f64, y: f64| {
        let (a, b) = (h(x, y), other.face(x, y));
        let (lo, hi) = (a.min(b), a.max(b));
        for z in [0.5 * (lo + hi), lo - 5e-6, hi + 5e-6] {
            if (z - a).abs() >= 3e-6 && (z - b).abs() >= 3e-6 {
                out.push(Vec3::new(x, y, ROOF + z));
            }
        }
    };
    put(at.0, at.1);
    for ring in [0.005, 0.01, 0.02, 0.03, 0.045] {
        for s in 0..8 {
            let angle = std::f64::consts::FRAC_PI_4 * f64::from(s);
            let (sin, cos) = (
                craft3d_math::Portable::psin(angle),
                craft3d_math::Portable::pcos(angle),
            );
            put(at.0 + ring * cos, at.1 + ring * sin);
        }
    }
    out
}

#[derive(Default)]
struct Tally {
    right: usize,
    refused: usize,
    wrong: usize,
    unsure: usize,
}

fn ask(tally: &mut Tally, what: &str, roof: &Roof, other: Other, at: (f64, f64), turned: bool) {
    let tol = tolerance();
    let deltas = roof.deltas(other);
    let surface = roof.surface(other, &deltas);
    let shape = Surface::Nurbs(surface.clone());
    let h = |x: f64, y: f64| shape.eval(0.5 * (x + 1.0), 0.5 * (y + 1.0)).z - ROOF;
    let place = if turned {
        Transform::rotation_about(Vec3::new(1.0, -2.0, 0.5), Vec3::new(1.0, 2.0, 3.0), 0.7).unwrap()
    } else {
        Transform::translation(Vec3::ZERO)
    };
    let block = block_under(surface).unwrap().transformed(&place).unwrap();
    let slab = other.body().transformed(&place).unwrap();
    let points = witnesses(&h, other, at);
    let placed: Vec<Vec3> = points.iter().map(|p| place.point(*p)).collect();
    let in_a =
        |p: &Vec3| p.x.abs() < 1.0 && p.y.abs() < 1.0 && p.z > 0.0 && p.z < ROOF + h(p.x, p.y);
    let in_b = |p: &Vec3| other.inside(*p);
    for (name, (x, y), op) in [
        ("A∩B", (&block, &slab), Intersect),
        ("A−B", (&block, &slab), Subtract),
        ("B−A", (&slab, &block), Subtract),
        ("A∪B", (&block, &slab), Union),
    ] {
        let label = format!(
            "{what} {:?} {} {name}",
            other,
            if turned { "turned" } else { "given" }
        );
        let started = std::time::Instant::now();
        let (result, units) = craft3d_geom::allowance::measured(|| boolean(x, y, op, &tol));
        eprintln!("R9BWORK {label}: {units} units");
        let result = match result {
            Err(e) => {
                let words = e.to_string();
                let words = words.split(" (face").next().unwrap_or(&words).to_string();
                eprintln!(
                    "R9B {label}: refused: {words} [{:.2}s]",
                    started.elapsed().as_secs_f64()
                );
                tally.refused += 1;
                continue;
            }
            Ok(r) => r,
        };
        let took = started.elapsed().as_secs_f64();
        let mut faults = Vec::new();
        let defects = check(&result.body, &tol);
        if !defects.is_empty() {
            faults.push(format!("{} defects", defects.len()));
        }
        match verify(x, y, op, &result.body, &tol, &VerifyOptions::default()) {
            Ok(found) if found.violations.is_empty() => {}
            Ok(found) => faults.push(format!("{} violations", found.violations.len())),
            Err(e) => faults.push(format!("the check cannot run: {e}")),
        }
        let mut misplaced = 0;
        let mut first = String::new();
        match classify_points(&result.body, &placed, &tol) {
            Err(e) => faults.push(format!("the witnesses cannot be classified: {e}")),
            Ok(found) => {
                for (p, got) in points.iter().zip(found) {
                    let inside = match name {
                        "A∩B" => in_a(p) && in_b(p),
                        "A∪B" => in_a(p) || in_b(p),
                        "A−B" => in_a(p) && !in_b(p),
                        _ => in_b(p) && !in_a(p),
                    };
                    match got {
                        Place::Inside if inside => {}
                        Place::Outside if !inside => {}
                        Place::OnBoundary | Place::Unknown => tally.unsure += 1,
                        got => {
                            misplaced += 1;
                            if first.is_empty() {
                                first = format!(
                                    "({:.4}, {:.4}, roof {:+.3e}, face {:+.3e}, z {:+.3e}) is {got:?}, {}",
                                    p.x,
                                    p.y,
                                    h(p.x, p.y),
                                    other.face(p.x, p.y),
                                    p.z - ROOF,
                                    if inside { "inside" } else { "outside" }
                                );
                            }
                        }
                    }
                }
            }
        }
        if misplaced > 0 {
            faults.push(format!(
                "{misplaced} of {} witnesses: {first}",
                points.len()
            ));
        }
        if faults.is_empty() {
            eprintln!("R9B {label}: right [{took:.2}s]");
            tally.right += 1;
        } else {
            eprintln!("R9B {label}: WRONG: {} [{took:.2}s]", faults.join("; "));
            tally.wrong += 1;
        }
    }
}

fn report(what: &str, tally: &Tally) {
    eprintln!(
        "R9B-TOTAL {what}: right {} refused {} WRONG {} (witnesses unsure {})",
        tally.right, tally.refused, tally.wrong, tally.unsure
    );
    assert_eq!(tally.wrong, 0, "{what}: a wrong body");
}

const AT: [(f64, f64); 3] = [(0.0875, 0.0125), (0.15, 0.0125), (0.3, 0.0125)];

fn bowl(p: usize, n: usize) -> Roof {
    Roof {
        p,
        n,
        ax: 1e-3,
        ay: 1e-3,
        c: 5e-6,
        dips: Vec::new(),
        island: None,
    }
}

/// A flat spline of one span under the roof (degree 1 under a quadratic
/// roof, degree 2 under a cubic one; the bound of its plane), the plate
/// over the same roof beside it.
#[test]
fn r9b_flat_walked() {
    let mut tally = Tally::default();
    for (p, n, other) in [
        (2, 80, Other::FlatBelow(1)),
        (3, 40, Other::FlatBelow(2)),
        (2, 80, Other::Plate),
    ] {
        for at in AT {
            for turned in [false, true] {
                let mut roof = bowl(p, n);
                roof.dips = vec![(at.0, at.1, 20.0)];
                // (The dip's bottom lies at its control point's Greville
                // place, near `at`.)
                ask(
                    &mut tally,
                    &format!("flat p={p} n={n} dip={at:?}"),
                    &roof,
                    other,
                    at,
                    turned,
                );
            }
        }
    }
    report("flat", &tally);
}

/// A roof of one span of degree 7 with a dip inside the span, against
/// the rod and the plate (the bounds of the cylinder and the plane).
#[test]
fn r9b_one_span() {
    let mut tally = Tally::default();
    // The Greville places of degree 7 on [-1, 1]: -1 + 2 i / 7.
    let g = |i: f64| -1.0 + 2.0 * i / 7.0;
    for other in [Other::Rod, Other::Plate] {
        for at in [(g(4.0), g(4.0)), (g(5.0), g(4.0)), (g(5.0), g(3.0))] {
            for turned in [false, true] {
                let mut roof = bowl(7, 1);
                roof.dips = vec![(at.0, at.1, 20.0)];
                ask(
                    &mut tally,
                    &format!("one-span p=7 dip=({:.3},{:.3})", at.0, at.1),
                    &roof,
                    other,
                    at,
                    turned,
                );
            }
        }
    }
    report("one-span", &tally);
}

/// The island: a bowl `0.05 (x² + y²)` 5 t over the plate's bottom (or
/// touching it), quadratic of 200 spans, with a second bowl of the same
/// curvature 20 t through it 0.36 from the first, fenced by spans that
/// keep clear; against the plate, and against the rod (its top line
/// through the island's middle).
#[test]
fn r9b_island() {
    let mut tally = Tally::default();
    for (other, qs) in [
        (Other::Plate, [(0.35, 0.1), (0.3, -0.2)]),
        (Other::Rod, [(0.35, 0.0), (-0.3, 0.0)]),
    ] {
        for c in [5e-6, 0.0] {
            for q in qs {
                for turned in [false, true] {
                    let roof = Roof {
                        p: 2,
                        n: 200,
                        ax: 0.05,
                        ay: 0.05,
                        c,
                        dips: Vec::new(),
                        island: Some((q, 0.06, 20.0)),
                    };
                    ask(
                        &mut tally,
                        &format!("island a=0.05 n=200 c={c:e} q={q:?}"),
                        &roof,
                        other,
                        q,
                        turned,
                    );
                }
            }
        }
    }
    report("island", &tally);
}

/// A touch along a line (the march's `one_sided` discs): the trough
/// `1e-3 x²` on the plate's bottom along x = 0, a dip 20 t through it
/// 0.05 to 0.2 from the line; and the same trough over the flat spline.
#[test]
#[ignore = "full breadth, a probe: cargo test --release -- --ignored; its numbers are recorded in docs/design/booleans.md › A closed curve inside a disc"]
fn r9b_one_sided() {
    let mut tally = Tally::default();
    for other in [Other::Plate, Other::FlatBelow(1)] {
        for at in [(0.05, 0.0125), (0.1, 0.0125), (0.2, 0.0125)] {
            for turned in [false, true] {
                let roof = Roof {
                    p: 2,
                    n: 80,
                    ax: 1e-3,
                    ay: 0.0,
                    c: 0.0,
                    dips: vec![(at.0, at.1, 20.0)],
                    island: None,
                };
                ask(
                    &mut tally,
                    &format!("trough p=2 n=80 dip={at:?}"),
                    &roof,
                    other,
                    at,
                    turned,
                );
            }
        }
    }
    report("one-sided", &tally);
}
