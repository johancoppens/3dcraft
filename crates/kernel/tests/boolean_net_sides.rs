//! A dent beside a touch, with other dents on its lines: every boolean is
//! right or refused, never the body without the dent; and the same dents
//! without the one beside the touch are built as they were.
//!
//! A block under a polynomial spline roof `ROOF + h` (exact by blossoming,
//! control points moved to make dents) against a plate whose top lies at
//! `ROOF`. The roof is a shallow bowl `a (x² + y²) + c0` resting on the
//! plate at the origin, within twice the tolerance of it out to some
//! twenty tolerances. A dent 20 tolerances through the plate lies 8 or 12
//! tolerances from the touch: the march does not trace its closed curve
//! (it lies within the cover of the touch). Four other dents of the same
//! depth lie 18 tolerances out on the four parameter lines through the
//! first, and those the march does trace (the eighteenth review of the
//! missed-loop repair).
//!
//! The net on the answer (`craft3d_geom`, `intersect/march/proven/net.rs`)
//! once asked only that some curve of the answer pass the stretch between
//! the band's two edges on each line from a deep place. From the dent
//! beside the touch every line runs through the bowl, within the band,
//! into another dent, and the first place where the roof is well above
//! the plate lies beyond that dent: the stretch judged was that dent's
//! far rim, which its own curve passes. The answer stood, and the
//! intersection and the plate less the block were built with four dents
//! cut and the fifth not, their checks clean. The net now walks each line
//! from the deep place and counts: every curve crossed changes the side,
//! and a place deep on the side the count does not give refuses the
//! meeting. Between the dent without a curve and the next the count is
//! one, and both are below the plate.
//!
//! A body is wrong when its checks are not clean or a witness in a dent's
//! pocket is on the wrong side.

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

/// Knots of degree `p` on [lo, hi]: spans of `coarse`, and in place of the
/// coarse ones about each `(x0, w, off, n)` the knots `x0 + (k + off) w`
/// for `k` in `-n..=n`.
fn knots(p: usize, (lo, hi): (f64, f64), coarse: f64, dense: &[(f64, f64, f64, i32)]) -> Vec<f64> {
    let m = ((hi - lo) / coarse).round() as usize;
    let mut inner: Vec<f64> = (1..m)
        .map(|i| lo + i as f64 * coarse)
        .filter(|x| {
            dense
                .iter()
                .all(|&(x0, w, _, n)| (x - x0).abs() > (f64::from(n) + 1.5) * w)
        })
        .collect();
    for &(x0, w, off, n) in dense {
        inner.extend(
            (-n..=n)
                .map(|k| x0 + (f64::from(k) + off) * w)
                .filter(|x| *x > lo && *x < hi),
        );
    }
    inner.sort_by(f64::total_cmp);
    inner.dedup_by(|a, b| (*a - *b).abs() < 1e-12 * (hi - lo));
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

/// The bowl `a (x² + y²) + c0` over `[-100 t, 100 t]²` with `a = 1 / (inv t)`
/// (within twice the tolerance of the plate out to `sqrt(2 inv)`
/// tolerances), `c` tolerances above the plate at the touch, with dents 20
/// tolerances through the plate, the knots about each 1.5 tolerances
/// apart: one `dt` tolerances from the touch along x (`beside`), and four
/// on the parameter lines through it (`around`), 18 tolerances out.
/// Where each dent is deepest.
fn bowl(
    rel: f64,
    inv: f64,
    c: f64,
    dt: f64,
    (beside, around): (bool, bool),
) -> (Roof, Vec<(f64, f64)>) {
    let l = 100.0 * rel;
    let a = 1.0 / (inv * rel);
    let mut dents: Vec<(f64, f64)> = Vec::new();
    if beside {
        dents.push((dt * rel, 0.0));
    }
    if around {
        dents.extend([
            ((dt + 12.0).max(18.0) * rel, 0.0),
            (-18.0 * rel, 0.0),
            (dt * rel, 18.0 * rel),
            (dt * rel, -18.0 * rel),
        ]);
    }
    let w = 1.5 * rel;
    let dense = |pick: &dyn Fn(&(f64, f64)) -> f64| {
        let mut xs: Vec<f64> = dents.iter().map(pick).collect();
        xs.sort_by(f64::total_cmp);
        xs.dedup();
        xs.iter()
            .map(|&x| (x, w, 0.5, 3))
            .collect::<Vec<(f64, f64, f64, i32)>>()
    };
    let (tx, ty) = (
        knots(2, (-l, l), l / 8.0, &dense(&|d| d.0)),
        knots(2, (-l, l), l / 8.0, &dense(&|d| d.1)),
    );
    let dips: Vec<(usize, usize, f64)> = dents
        .iter()
        .map(|&(x, y)| (nearest_index(&tx, 2, x), nearest_index(&ty, 2, y), 0.0))
        .collect();
    let mut roof = Roof {
        p: 2,
        tx,
        ty,
        terms: vec![(2, 0, a), (0, 2, a)],
        c0: c * rel,
        dips,
    };
    let supports: Vec<((f64, f64), (f64, f64))> = roof
        .dips
        .iter()
        .map(|&(i, j, _)| ((roof.tx[i], roof.tx[i + 3]), (roof.ty[j], roof.ty[j + 3])))
        .collect();
    // Every dent's control point moved by one amount until the roof's
    // least over their supports is 20 tolerances under the plate's top.
    let least = |roof: &Roof| {
        supports
            .iter()
            .map(|s| roof.least(s.0, s.1, 120).0)
            .fold(f64::INFINITY, f64::min)
    };
    let (mut lo, mut hi) = (-1.0 - 1e5 * rel, 0.0_f64);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        for dip in &mut roof.dips {
            dip.2 = mid;
        }
        if least(&roof) < -20.0 * rel {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    for dip in &mut roof.dips {
        dip.2 = 0.5 * (lo + hi);
    }
    let spots = supports
        .iter()
        .map(|s| roof.least(s.0, s.1, 240).1)
        .collect();
    (roof, spots)
}

/// The settings: the tolerance, the bowl's height at the touch in
/// tolerances, how far from the touch the dent beside it lies, and how
/// the two bodies are placed.
fn settings() -> Vec<(f64, f64, f64, How)> {
    let mut all = Vec::new();
    for rel in [1e-3, 1e-4] {
        for c in [0.0, 0.3] {
            for dt in [8.0, 12.0] {
                for how in [How::Given, How::Turned, How::Mirrored] {
                    all.push((rel, c, dt, how));
                }
            }
        }
    }
    all
}

/// A dent 20 tolerances deep 8 or 12 tolerances from a touch, with four
/// dents of the same depth on its parameter lines: no body with the four
/// cut and the fifth not.
#[test]
fn a_dent_beside_a_touch_with_dents_on_its_lines_is_built_or_refused() {
    let mut tally = Tally::default();
    for (rel, c, dt, how) in settings() {
        let (roof, spots) = bowl(rel, 300.0, c, dt, (true, true));
        tally.ask(
            &format!("five dents rel={rel:e} c={c}t dt={dt}t"),
            &roof,
            (1.0, how, rel),
            &spots,
            0.5,
        );
    }
    tally.report("a dent beside a touch with dents on its lines");
    // What the net refuses is refused in its own words, also where the
    // faces lie on one another over part (the bowl on the plate).
    assert!(
        tally
            .refused
            .keys()
            .any(|words| words.contains(craft3d_geom::intersect::UNSEPARATED)),
        "no refusal is the net's: {:?}",
        tally.refused
    );
}

/// The four dents without the one beside the touch: what was built
/// before the net counted is built (the net passes an honest answer whose
/// lines run from dent to dent).
#[test]
fn dents_about_a_touch_without_the_one_beside_it_are_built_as_before() {
    let mut tally = Tally::default();
    for (rel, c, dt, how) in settings() {
        let (roof, spots) = bowl(rel, 300.0, c, dt, (false, true));
        tally.ask(
            &format!("four dents rel={rel:e} c={c}t dt={dt}t"),
            &roof,
            (1.0, how, rel),
            &spots,
            0.5,
        );
    }
    tally.report("four dents about a touch");
    assert!(
        tally.right >= BUILT_BEFORE,
        "{} right, {BUILT_BEFORE} before the net counted",
        tally.right
    );
}

/// How many booleans of the four dents alone were built before the net
/// counted.
const BUILT_BEFORE: usize = 96;
