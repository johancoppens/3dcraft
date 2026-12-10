//! A saddle of the gap within the tolerance, read as a crossing point,
//! beside closed curves its arms do not trace: every boolean is right or
//! refused, never the body without the dips.
//!
//! A block under a polynomial spline roof `ROOF + h` (exact by blossoming,
//! control points moved to make dips) against a plate whose top lies at
//! `ROOF` inside the block. Two settings of the sixteenth review of the
//! missed-loop repair (`docs/design/booleans.md` › *A closed curve inside a
//! disc*):
//!
//! - *two wells*: a bowl with two wells a few tolerances through the
//!   plate, 4e-4 apart, the gap's saddle between them 0 or half a
//!   tolerance above the plate. The saddle is read as a crossing point
//!   whose arms, seeded a hundredth of the longest step out, lie beyond
//!   both wells and find nothing; the zone of half the arm held every seed
//!   of both wells' curves, and the booleans were built without the wells;
//! - *the ring*: a roof touching the plate along a circle at a relative
//!   tolerance of 1e-3, a dip 20 tolerances deep 0.08 outside the circle.
//!   The saddle between the circle and the dip is read as a crossing point
//!   whose arms come to rest on the touch circle; the zone held the dip's
//!   whole curve.
//!
//! A body is wrong when its checks are not clean, a witness in a pocket is
//! on the wrong side, or its counts are those of the body without the dips.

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

/// The bowl `0.1 (1 + 0.6 y) x² + 0.01 y²` with two wells `2 w` apart
/// along x about its centre, `depth` tolerances through the plate, the
/// gap's saddle between them at `fs` tolerances (`rel` the tolerance).
fn two_wells(w: f64, depth: f64, fs: f64, rel: f64) -> Roof {
    let dense = (0.0, w, 0.5, 6);
    let (tx, ty) = (knots(2, 0.025, dense), knots(2, 0.025, dense));
    let (i0, j0) = (nearest_index(&tx, 2, 0.0), nearest_index(&ty, 2, 0.0));
    let mut roof = Roof {
        p: 2,
        tx,
        ty,
        terms: vec![(2, 0, 0.1), (2, 1, 0.1 * 0.6), (0, 2, 1e-2)],
        c0: 0.0,
        dips: vec![(i0 - 1, j0, 0.0), (i0 + 1, j0, 0.0)],
    };
    let reach = 3.5 * w;
    let saddle = |r: &Roof| {
        (0..=400)
            .map(|q| r.h(-w + 2.0 * w * f64::from(q) / 400.0, 0.0))
            .fold(f64::NEG_INFINITY, f64::max)
    };
    // The wells' depth below the saddle, by bisection on the amount the
    // two control points are moved.
    let want = -(depth + fs) * rel;
    let (mut lo, mut hi) = (-1e4 * rel, 0.0_f64);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        roof.dips[0].2 = mid;
        roof.dips[1].2 = mid;
        if roof.least((-reach, reach), (-reach, reach), 160).0 - saddle(&roof) < want {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let d = 0.5 * (lo + hi);
    roof.dips[0].2 = d;
    roof.dips[1].2 = d;
    roof.c0 = fs * rel - saddle(&roof);
    roof
}

/// The ring `a (x² + y² − r²)²` (zero along the circle of radius 0.4, 0.2
/// at its centre) with a dip `depth` tolerances through the plate at
/// `(at, 0)`; where the dip is deepest.
fn ring_with_dip(at: f64, depth: f64, rel: f64) -> (Roof, (f64, f64)) {
    let r0: f64 = 0.4;
    let a = 0.2 / (8.0 * r0 * r0);
    let (tx, ty) = (
        knots(4, 0.05, (at, 0.0125, 0.0, 4)),
        knots(4, 0.05, (0.0, 0.0125, 0.0, 4)),
    );
    let (i, j) = (nearest_index(&tx, 4, at), nearest_index(&ty, 4, 0.0));
    let mut roof = Roof {
        p: 4,
        tx,
        ty,
        terms: vec![
            (4, 0, a),
            (0, 4, a),
            (2, 2, 2.0 * a),
            (2, 0, -2.0 * a * r0 * r0),
            (0, 2, -2.0 * a * r0 * r0),
            (0, 0, a * r0.ppowi(4)),
        ],
        c0: 0.0,
        dips: vec![(i, j, 0.0)],
    };
    let support = ((roof.tx[i], roof.tx[i + 5]), (roof.ty[j], roof.ty[j + 5]));
    // The least over the dip's support: a grid of 120 each way, then a
    // finer look about its least place.
    let least = |r: &Roof| -> f64 {
        let ((x0, x1), (y0, y1)) = support;
        let (mut here, at) = r.least(support.0, support.1, 120);
        let (hx, hy) = ((x1 - x0) / 120.0, (y1 - y0) / 120.0);
        for a in -20..=20 {
            for b in -20..=20 {
                here = here.min(r.h(
                    at.0 + hx * f64::from(a) / 20.0,
                    at.1 + hy * f64::from(b) / 20.0,
                ));
            }
        }
        here
    };
    let (mut lo, mut hi) = (-1.0 - 1e5 * rel, 0.0_f64);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        roof.dips[0].2 = mid;
        if least(&roof) < -depth * rel {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    roof.dips[0].2 = 0.5 * (lo + hi);
    let deepest = roof.least(support.0, support.1, 200).1;
    (roof, deepest)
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

/// The counts (vertices, edges, faces) of each boolean of the block and
/// the plate where the roof has no dip: the plate's part under the block,
/// the block's two parts beside the plate, the plate with the block's
/// column taken out, and the two as one.
fn without_dips(name: &str) -> (usize, usize, usize) {
    match name {
        "A∩B" => (8, 12, 6),
        "A−B" => (16, 24, 12),
        "B−A" => (16, 24, 10),
        _ => (24, 36, 16),
    }
}

#[derive(Default)]
struct Tally {
    right: usize,
    refused: BTreeMap<String, usize>,
    wrong: Vec<String>,
}

impl Tally {
    /// The four booleans of the roof's block (A) and the plate (B) whose
    /// top is at `ROOF`, with a witness in the pocket at each of `spots`
    /// (where the plate comes through the roof): outside A∩B and A−B,
    /// inside B−A and A∪B.
    fn ask(
        &mut self,
        what: &str,
        roof: &Roof,
        (k, how, rel): (f64, How, f64),
        spots: &[(f64, f64)],
    ) {
        let tol = Tolerance::new(rel * k, 1e-9).unwrap();
        let place = placed(how, k);
        let block = block_under(roof.nurbs(k))
            .unwrap()
            .transformed(&place)
            .unwrap();
        let plate = primitives::block(
            &Frame::WORLD
                .at(Vec3::new(-2.0, -2.0, ROOF - 0.5) * k)
                .unwrap(),
            4.0 * k,
            4.0 * k,
            0.5 * k,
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
                    let dipless = counts == without_dips(name);
                    if defects == 0
                        && matches!(violations, Ok(0))
                        && matches!(misplaced, Ok(0))
                        && !dipless
                    {
                        self.right += 1;
                    } else {
                        self.wrong.push(format!(
                            "{what}: {counts:?} (vertices, edges, faces{}), {defects} defects, {:?} violations, {:?} witnesses on the wrong side",
                            if dipless { ": the body without the dips" } else { "" },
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

/// Two wells 4e-4 apart, 2.5 to 6 tolerances through the plate, the saddle
/// between them on the plate's top and half a tolerance above it, as
/// given, turned and mirrored: no body without the wells.
#[test]
fn two_wells_beside_a_saddle_within_the_tolerance_are_built_or_refused() {
    let mut tally = Tally::default();
    let w = 2e-4;
    for depth in [2.5, 3.0, 4.0, 6.0] {
        for fs in [0.0, 0.5] {
            let roof = two_wells(w, depth, fs, 1e-6);
            // Where each well is deepest.
            let reach = 3.5 * w;
            let wells = [
                roof.least((-reach, 0.0), (-reach, reach), 160).1,
                roof.least((0.0, reach), (-reach, reach), 160).1,
            ];
            for how in [How::Given, How::Turned, How::Mirrored] {
                tally.ask(
                    &format!("two wells depth={depth} saddle={fs}"),
                    &roof,
                    (1.0, how, 1e-6),
                    &wells,
                );
            }
        }
    }
    tally.report("two wells beside a saddle within the tolerance");
}

/// A dip 20 tolerances deep 0.08 outside the circle a roof touches a plate
/// along, at a relative tolerance of 1e-3, as given, turned and mirrored
/// and a million times as large: no body without the dip.
#[test]
fn a_dip_beside_a_touch_circle_at_a_coarse_tolerance_is_built_or_refused() {
    let mut tally = Tally::default();
    let (roof, deepest) = ring_with_dip(0.4 + 0.08, 20.0, 1e-3);
    for (how, k) in [
        (How::Given, 1.0),
        (How::Turned, 1.0),
        (How::Mirrored, 1.0),
        (How::Given, 1e6),
    ] {
        tally.ask("ring dip=20 out", &roof, (k, how, 1e-3), &[deepest]);
    }
    tally.report("a dip beside a touch circle at a tolerance of 1e-3");
}
