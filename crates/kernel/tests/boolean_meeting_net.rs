//! A dip inside one arm's sector of a real crossing: every boolean is
//! right or refused, never the body without the dip; and the crossing
//! without the dip is built as it was.
//!
//! A block under a polynomial spline roof `ROOF + h` (exact by blossoming,
//! one control point moved to make a dip) against a plate whose top lies
//! at `ROOF`. The roof is the saddle `A x² − B y² + c0`, whose branches
//! cross at the origin at 45 degrees, 0.6 tolerances above or below the
//! plate there: a crossing point the surfaces are a little apart at, read
//! as one, with its zone. The dip, 20 tolerances through the plate, lies
//! 1.1 arms out between two of the crossing's arms, 0.6 of the way from
//! the middle of their sector to one of them (the seventeenth review of
//! the missed-loop repair). Its seeds were taken as lying along that arm
//! (`march.rs` › `along_traced`: a sector about an arm a branch comes into
//! the point along) and its closed curve was not traced: the booleans
//! were built without the dip, their checks clean. The net on the answer
//! (`craft3d_geom`, `intersect/march/proven/net.rs`) refuses such an
//! answer: the dip's lowest place is not cut off from the roof above the
//! plate beside it.
//!
//! A body is wrong when its checks are not clean or a witness in the
//! dip's pocket is on the wrong side.

// Test code: a failure in a helper is a failed test.
#![allow(
    clippy::unwrap_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::too_many_arguments
)]

use craft3d_geom::NurbsSurface;
use craft3d_kernel::boolean::BooleanOp::{self, Intersect, Subtract, Union};
use craft3d_kernel::boolean::{Place, VerifyOptions, boolean, classify_points, verify};
use craft3d_kernel::primitives;
use craft3d_math::{Frame, Portable, Tolerance, Transform, Vec3};
use craft3d_testkit::trimmed::block_under;
use craft3d_topo::check;
use std::collections::BTreeMap;

const ROOF: f64 = 3.0;

fn binom(n: usize, k: usize) -> f64 {
    let mut b = 1.0_f64;
    for t in 0..k {
        b = b * (n - t) as f64 / (t + 1) as f64;
    }
    b
}

/// The elementary symmetric polynomial of degree `k` of `xs`.
fn esym(xs: &[f64], k: usize) -> f64 {
    let mut e = vec![0.0; k + 1];
    e[0] = 1.0;
    for &x in xs {
        for j in (1..=k).rev() {
            e[j] += e[j - 1] * x;
        }
    }
    e[k]
}

/// The blossom of `(x − c)^k` at `args`.
fn blossom(args: &[f64], c: f64, k: usize) -> f64 {
    if k > args.len() {
        return 0.0;
    }
    let shifted: Vec<f64> = args.iter().map(|a| a - c).collect();
    esym(&shifted, k) / binom(args.len(), k)
}

/// The B-spline basis function `i` of degree `p` on the knots `t`, at `x`.
fn basis(t: &[f64], p: usize, i: usize, x: f64) -> f64 {
    let mut n: Vec<f64> = (0..=p)
        .map(|j| f64::from(u8::from(t[i + j] <= x && x < t[i + j + 1])))
        .collect();
    for d in 1..=p {
        for j in 0..=(p - d) {
            let a = i + j;
            let left = if t[a + d] > t[a] {
                (x - t[a]) / (t[a + d] - t[a]) * n[j]
            } else {
                0.0
            };
            let right = if t[a + d + 1] > t[a + 1] {
                (t[a + d + 1] - x) / (t[a + d + 1] - t[a + 1]) * n[j + 1]
            } else {
                0.0
            };
            n[j] = left + right;
        }
    }
    n[0]
}

/// Knots of degree `p` on [-1, 1]: spans of `coarse`, and in place of the
/// coarse ones about `x0` the knots `x0 + (k + off) w` for `k` in `-n..=n`.
fn knots(p: usize, coarse: f64, (x0, w, off, n): (f64, f64, f64, i32)) -> Vec<f64> {
    let (lo, hi) = (-1.0, 1.0);
    let m = ((hi - lo) / coarse).round() as usize;
    let mut inner: Vec<f64> = (1..m)
        .map(|i| lo + i as f64 * coarse)
        .filter(|x| (x - x0).abs() > (f64::from(n) + 1.5) * w)
        .collect();
    inner.extend(
        (-n..=n)
            .map(|k| x0 + (f64::from(k) + off) * w)
            .filter(|x| *x > lo && *x < hi),
    );
    inner.sort_by(f64::total_cmp);
    inner.dedup_by(|a, b| (*a - *b).abs() < 1e-12);
    let mut t = vec![lo; p + 1];
    t.extend(inner);
    t.extend(vec![hi; p + 1]);
    t
}

fn greville(t: &[f64], p: usize, i: usize) -> f64 {
    t[i + 1..=i + p].iter().sum::<f64>() / p as f64
}

/// The control point whose Greville place is nearest `x`.
fn nearest_index(t: &[f64], p: usize, x: f64) -> usize {
    (0..t.len() - p - 1)
        .min_by(|&a, &b| {
            (greville(t, p, a) - x)
                .abs()
                .total_cmp(&(greville(t, p, b) - x).abs())
        })
        .unwrap()
}

/// `h = Σ v x^k y^m + c0 + dips`, of degree `p` each way: the gap between
/// the roof and the plate's top.
#[derive(Clone)]
struct Roof {
    p: usize,
    tx: Vec<f64>,
    ty: Vec<f64>,
    terms: Vec<(usize, usize, f64)>,
    c0: f64,
    /// Control points moved, each by its amount.
    dips: Vec<(usize, usize, f64)>,
}

impl Roof {
    fn h(&self, x: f64, y: f64) -> f64 {
        let mut z = self.c0;
        for &(k, m, v) in &self.terms {
            z += v * x.ppowi(i32::try_from(k).unwrap()) * y.ppowi(i32::try_from(m).unwrap());
        }
        for &(i, j, d) in &self.dips {
            z += d * basis(&self.tx, self.p, i, x) * basis(&self.ty, self.p, j, y);
        }
        z
    }

    /// The roof as a spline surface at `ROOF + h`, times `k`.
    fn nurbs(&self, k: f64) -> NurbsSurface {
        let p = self.p;
        let (mx, my) = (self.tx.len() - p - 1, self.ty.len() - p - 1);
        let mut ctrl = Vec::with_capacity(mx * my);
        for i in 0..mx {
            let ax = &self.tx[i + 1..=i + p];
            for j in 0..my {
                let ay = &self.ty[j + 1..=j + p];
                let mut z = self.c0;
                for &(kk, mm, v) in &self.terms {
                    z += v * blossom(ax, 0.0, kk) * blossom(ay, 0.0, mm);
                }
                for &(di, dj, d) in &self.dips {
                    if (i, j) == (di, dj) {
                        z += d;
                    }
                }
                ctrl.push(
                    Vec3::new(greville(&self.tx, p, i), greville(&self.ty, p, j), ROOF + z) * k,
                );
            }
        }
        let scaled = |t: &[f64]| t.iter().map(|x| x * k).collect::<Vec<f64>>();
        NurbsSurface::new(
            p,
            p,
            scaled(&self.tx),
            scaled(&self.ty),
            mx,
            my,
            ctrl,
            vec![1.0; mx * my],
        )
        .unwrap()
    }

    /// The least of `h` over `[x0, x1] × [y0, y1]`, on a grid of `m` each
    /// way, and where.
    fn least(&self, (x0, x1): (f64, f64), (y0, y1): (f64, f64), m: u32) -> (f64, (f64, f64)) {
        let mut best = (f64::INFINITY, (x0, y0));
        for a in 0..=m {
            for b in 0..=m {
                let x = x0 + (x1 - x0) * f64::from(a) / f64::from(m);
                let y = y0 + (y1 - y0) * f64::from(b) / f64::from(m);
                let g = self.h(x, y);
                if g < best.0 {
                    best = (g, (x, y));
                }
            }
        }
        best
    }
}
#[derive(Clone, Copy, Debug)]
enum How {
    Given,
    Turned,
    Mirrored,
}

fn placed(how: How, k: f64) -> Transform {
    match how {
        How::Given => Transform::translation(Vec3::ZERO),
        How::Turned => {
            Transform::rotation_about(Vec3::new(1.0, -2.0, 0.5) * k, Vec3::new(1.0, 2.0, 3.0), 0.7)
                .unwrap()
        }
        How::Mirrored => {
            Transform::mirror(Vec3::new(0.3, -0.2, 0.1) * k, Vec3::new(1.0, 0.3, 0.2)).unwrap()
        }
    }
}

#[derive(Default)]
struct Tally {
    right: usize,
    refused: BTreeMap<String, usize>,
    wrong: Vec<String>,
}

impl Tally {
    /// The four booleans of the roof's block (A) and the plate (B), `thick`
    /// deep, whose top is at `ROOF`, with a witness in the pocket at each of `spots`
    /// (where the plate comes through the roof): outside A∩B and A−B,
    /// inside B−A and A∪B.
    fn ask(
        &mut self,
        what: &str,
        roof: &Roof,
        (k, how, rel): (f64, How, f64),
        spots: &[(f64, f64)],
        thick: f64,
    ) {
        let tol = Tolerance::new(rel * k, 1e-9).unwrap();
        let place = placed(how, k);
        let block = block_under(roof.nurbs(k))
            .unwrap()
            .transformed(&place)
            .unwrap();
        let plate = primitives::block(
            &Frame::WORLD
                .at(Vec3::new(-2.0, -2.0, ROOF - thick) * k)
                .unwrap(),
            4.0 * k,
            4.0 * k,
            thick * k,
        )
        .unwrap()
        .transformed(&place)
        .unwrap();
        let witnesses: Vec<Vec3> = spots
            .iter()
            .map(|&(x, y)| (x, y, roof.h(x, y)))
            .filter(|&(_, _, h)| h <= -2.4 * rel)
            .map(|(x, y, h)| place.point(Vec3::new(x, y, ROOF + 0.5 * h) * k))
            .collect();
        let ops: [(&str, bool, BooleanOp, bool); 4] = [
            ("A∩B", false, Intersect, false),
            ("A−B", false, Subtract, false),
            ("B−A", true, Subtract, true),
            ("A∪B", false, Union, true),
        ];
        for (name, swap, op, inside) in ops {
            let (x, y) = if swap {
                (&plate, &block)
            } else {
                (&block, &plate)
            };
            let what = format!("{what} k={k:e} {how:?} {name}");
            match boolean(x, y, op, &tol) {
                Err(e) => {
                    // (The words without the faces they name.)
                    let words = e.to_string();
                    let words = words.split(" (face").next().unwrap_or(&words);
                    let words = words.split(" at (").next().unwrap_or(words).to_string();
                    *self.refused.entry(words).or_default() += 1;
                }
                Ok(r) => {
                    let body = &r.body;
                    let defects = check(body, &tol).len();
                    let violations = verify(x, y, op, body, &tol, &VerifyOptions::default())
                        .map(|f| f.violations.len());
                    let misplaced = classify_points(body, &witnesses, &tol).map(|found| {
                        found
                            .iter()
                            .filter(|got| match got {
                                Place::Inside => !inside,
                                Place::Outside => inside,
                                _ => false,
                            })
                            .count()
                    });
                    let counts = (body.vertices.len(), body.edges.len(), body.faces.len());
                    if defects == 0 && matches!(violations, Ok(0)) && matches!(misplaced, Ok(0)) {
                        self.right += 1;
                    } else {
                        self.wrong.push(format!(
                            "{what}: {counts:?} (vertices, edges, faces), {defects} defects, {:?} violations, {:?} witnesses on the wrong side",
                            violations.ok(),
                            misplaced.ok()
                        ));
                    }
                }
            }
        }
    }

    fn report(&self, what: &str) {
        let refused: usize = self.refused.values().sum();
        println!(
            "{what}: {} right, {refused} refused {:?}, {} wrong",
            self.right,
            self.refused,
            self.wrong.len()
        );
        assert!(
            self.wrong.is_empty(),
            "wrong bodies:\n  {}",
            self.wrong.join("\n  ")
        );
    }
}

/// The saddle `A x² − B y² + c0` whose branches cross at the origin at
/// `alpha` degrees about x (`A = sin²(α/2)`, `B = cos²(α/2)`), with a dip
/// `depth` tolerances through the plate at `at`, the knots about it `w`
/// apart; where the dip is deepest.
fn saddle(
    alpha: f64,
    c0: f64,
    dip: Option<((f64, f64), f64, f64)>,
    rel: f64,
) -> (Roof, Vec<(f64, f64)>) {
    let half = 0.5 * alpha.to_radians();
    let (sa, ca) = half.psin_cos();
    let terms = vec![(2, 0, sa * sa), (0, 2, -ca * ca)];
    let Some(((x, y), w, depth)) = dip else {
        // (No knot moved: uniform spans.)
        let plain = (0.0125, 0.01, 0.0, -1);
        let roof = Roof {
            p: 2,
            tx: knots(2, 0.025, plain),
            ty: knots(2, 0.025, plain),
            terms,
            c0,
            dips: Vec::new(),
        };
        return (roof, Vec::new());
    };
    let (tx, ty) = (
        knots(2, 0.025, (x, w, 0.5, 3)),
        knots(2, 0.025, (y, w, 0.5, 3)),
    );
    let (i, j) = (nearest_index(&tx, 2, x), nearest_index(&ty, 2, y));
    let mut roof = Roof {
        p: 2,
        tx,
        ty,
        terms,
        c0,
        dips: vec![(i, j, 0.0)],
    };
    let support = ((roof.tx[i], roof.tx[i + 3]), (roof.ty[j], roof.ty[j + 3]));
    // The control point moved until the roof's least over its support is
    // `depth` tolerances under the plate's top.
    let (mut lo, mut hi) = (-1.0 - 1e5 * rel, 0.0_f64);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        roof.dips[0].2 = mid;
        if roof.least(support.0, support.1, 240).0 < -depth * rel {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    roof.dips[0].2 = 0.5 * (lo + hi);
    let deepest = roof.least(support.0, support.1, 240).1;
    (roof, vec![deepest])
}

/// The settings of the sector: the tolerance, the saddle's height at the
/// crossing in tolerances, and how the two bodies are placed.
fn settings() -> Vec<(f64, f64, How)> {
    let mut all = Vec::new();
    for rel in [1e-6, 1e-3] {
        for c in [0.6, -0.6] {
            for how in [How::Given, How::Turned, How::Mirrored] {
                all.push((rel, c, how));
            }
        }
    }
    all
}

const ALPHA: f64 = 45.0;

/// How far out the crossing point's arms are seeded (`march.rs`): a
/// hundredth of the longest step, 64 tolerances, or four times the
/// distance at which the branches turn away from the point.
fn arm(c0: f64, rel: f64) -> f64 {
    let half = 0.5 * ALPHA.to_radians();
    let (sa, ca) = half.psin_cos();
    let turn = (c0.abs() / (sa * sa).min(ca * ca)).sqrt();
    (64.0 * rel).max(9.76e-4).max(4.0 * turn)
}

/// A dip 20 tolerances deep inside the sector of an arm of a crossing the
/// surfaces are 0.6 tolerances apart at, 1.1 arms out: no body without
/// the dip.
#[test]
fn a_dip_inside_an_arms_sector_of_a_crossing_is_built_or_refused() {
    let mut tally = Tally::default();
    let half = 0.5 * ALPHA.to_radians();
    let thick = half.pcos() * half.pcos() + 0.5;
    for (rel, c, how) in settings() {
        let c0 = c * rel;
        let d = 1.1 * arm(c0, rel);
        let psi = 0.6 * half;
        let w = 0.3 * d * (half - psi).psin();
        let at = (d * psi.pcos(), d * psi.psin());
        let (roof, spots) = saddle(ALPHA, c0, Some((at, w, 20.0)), rel);
        tally.ask(
            &format!("sector rel={rel:e} c={c}t"),
            &roof,
            (1.0, how, rel),
            &spots,
            thick,
        );
    }
    tally.report("a dip inside an arm's sector of a crossing");
}

/// The same crossings without the dip: what was built is built, by the
/// same counts (the net passes an honest crossing).
#[test]
fn a_crossing_the_surfaces_are_a_little_apart_at_is_built_as_before() {
    let mut tally = Tally::default();
    let half = 0.5 * ALPHA.to_radians();
    let thick = half.pcos() * half.pcos() + 0.5;
    for (rel, c, how) in settings() {
        let (roof, _) = saddle(ALPHA, c * rel, None, rel);
        tally.ask(
            &format!("crossing rel={rel:e} c={c}t"),
            &roof,
            (1.0, how, rel),
            &[],
            thick,
        );
    }
    tally.report("a crossing the surfaces are a little apart at");
    // (As before the net, measured: the intersections at a tolerance of
    // 1e-6 are built; the rest is refused for a part of zero thickness.)
    assert!(
        tally.right >= BUILT_BEFORE,
        "{} right, {BUILT_BEFORE} before the net",
        tally.right
    );
}

/// How many booleans of the crossings without a dip were built before
/// the net.
const BUILT_BEFORE: usize = 24;
