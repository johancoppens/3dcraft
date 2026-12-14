//! The advice at the end of the net's refusal of an answer whose curves do
//! not divide the faces as they lie (`craft3d_geom`, `intersect.rs` ›
//! `UNSEPARATED`: "move one body a fraction of the tolerance toward or
//! away from the other where their faces nearly meet (sliding it along a
//! flat face changes nothing)") held to its word on the one design it was
//! measured on, which the net refuses: a row of three wells in a spline
//! roof that rests on a plate's top, at a relative tolerance of 1e-4,
//! turned (the nineteenth review's `row3`, measured by its second look on
//! 2026-12-14). Moved toward or away from the roof by three tenths of the
//! tolerance, the plate's booleans are built right. Slid along its top by
//! ten tolerances along x and along y, they are refused in the same words,
//! as they must be: the plate's top slid along itself is the same plane,
//! so this leg shows that the refusal does not hang on the rounding of the
//! plate's frame, not that a slide never helps. Only `UNSEPARATED`'s
//! advice is held here; the net's other two refusals were never met in a
//! design.

#![allow(
    clippy::unwrap_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::print_stdout
)]

use craft3d_geom::NurbsSurface;
use craft3d_geom::intersect::UNSEPARATED;
use craft3d_kernel::boolean::BooleanOp::{self, Intersect, Subtract};
use craft3d_kernel::boolean::boolean;
use craft3d_kernel::primitives;
use craft3d_math::{Frame, Portable, Tolerance, Transform, Vec3};
use craft3d_topo::{Body, check, mass_properties};

/// The plate's top.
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
/// coarse ones about each `(x0, w, off, n)` the knots `x0 + (k + off) w`.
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
    dips: Vec<(usize, usize, f64)>,
}

impl Roof {
    fn h(&self, x: f64, y: f64) -> f64 {
        let mut z = self.c0;
        for &(k, m, v) in &self.terms {
            z += v * x.ppowi(k as i32) * y.ppowi(m as i32);
        }
        for &(i, j, d) in &self.dips {
            z += d * basis(&self.tx, self.p, i, x) * basis(&self.ty, self.p, j, y);
        }
        z
    }

    /// The roof as a spline surface `z0` above the floor, exact by
    /// blossoming.
    fn nurbs(&self, z0: f64) -> NurbsSurface {
        let p = self.p;
        let (mx, my) = (self.tx.len() - p - 1, self.ty.len() - p - 1);
        let mut ctrl = Vec::with_capacity(mx * my);
        for i in 0..mx {
            let ax = &self.tx[i + 1..=i + p];
            for j in 0..my {
                let ay = &self.ty[j + 1..=j + p];
                let mut z = self.c0;
                for &(k, m, v) in &self.terms {
                    z += v * blossom(ax, 0.0, k) * blossom(ay, 0.0, m);
                }
                for &(di, dj, d) in &self.dips {
                    if (i, j) == (di, dj) {
                        z += d;
                    }
                }
                ctrl.push(Vec3::new(
                    greville(&self.tx, p, i),
                    greville(&self.ty, p, j),
                    z0 + z,
                ));
            }
        }
        NurbsSurface::new(
            p,
            p,
            self.tx.clone(),
            self.ty.clone(),
            mx,
            my,
            ctrl,
            vec![1.0; mx * my],
        )
        .unwrap()
    }

    /// `∫∫ max(0, −h)` over its rectangle: Gauss–Legendre over the knot
    /// spans each way, each cut into pieces, the roots in x found by
    /// bisection.
    fn pocket(&self) -> f64 {
        const GL: [(f64, f64); 4] = [
            (0.339_981_043_584_856_3, 0.652_145_154_862_546_1),
            (0.861_136_311_594_052_6, 0.347_854_845_137_453_9),
            (-0.339_981_043_584_856_3, 0.652_145_154_862_546_1),
            (-0.861_136_311_594_052_6, 0.347_854_845_137_453_9),
        ];
        let breaks = |t: &[f64]| {
            let mut b: Vec<f64> = t.to_vec();
            b.dedup();
            b
        };
        let (bx, by) = (breaks(&self.tx), breaks(&self.ty));
        let cut = 8;
        let row = |y: f64| -> f64 {
            let mut total = 0.0;
            for s in bx.windows(2) {
                let (a, b) = (s[0], s[1]);
                let xs: Vec<f64> = (0..=cut)
                    .map(|q| a + (b - a) * f64::from(q) / f64::from(cut))
                    .collect();
                let mut cuts = vec![a];
                for w in xs.windows(2) {
                    let (l, r) = (w[0], w[1]);
                    let (hl, hr) = (self.h(l, y), self.h(r, y));
                    if (hl < 0.0) != (hr < 0.0) {
                        let (mut lo, mut hi) = (l, r);
                        for _ in 0..80 {
                            let mid = 0.5 * (lo + hi);
                            if (self.h(mid, y) < 0.0) == (hl < 0.0) {
                                lo = mid;
                            } else {
                                hi = mid;
                            }
                        }
                        cuts.push(0.5 * (lo + hi));
                    }
                    cuts.push(r);
                }
                for w in cuts.windows(2) {
                    let (l, r) = (w[0], w[1]);
                    if r <= l {
                        continue;
                    }
                    let (c, half) = (0.5 * (l + r), 0.5 * (r - l));
                    let mut part = 0.0;
                    for (t, wt) in GL {
                        part += wt * (-self.h(c + half * t, y)).max(0.0);
                    }
                    total += part * half;
                }
            }
            total
        };
        let mut sum = 0.0;
        for s in by.windows(2) {
            let (a, b) = (s[0], s[1]);
            for q in 0..cut {
                let l = a + (b - a) * f64::from(q) / f64::from(cut);
                let r = a + (b - a) * f64::from(q + 1) / f64::from(cut);
                let (c, half) = (0.5 * (l + r), 0.5 * (r - l));
                for (t, wt) in GL {
                    sum += wt * half * row(c + half * t);
                }
            }
        }
        sum
    }
}

/// Three wells `2 w` apart along x about the bowl's centre, the highest
/// pass between neighbours on the plate's top and the wells `depth`
/// tolerances below it (the review's `wells("row3", w, depth, 0, rel)`).
fn a_row_of_wells(w: f64, depth: f64, rel: f64) -> Roof {
    let dense = [(0.0, w, 0.5, 7)];
    let (tx, ty) = (
        knots(2, (-1.0, 1.0), 0.025, &dense),
        knots(2, (-1.0, 1.0), 0.025, &dense),
    );
    let i0 = nearest_index(&tx, 2, 0.0);
    let j0 = nearest_index(&ty, 2, 0.0);
    let cells = [(i0 - 2, j0), (i0, j0), (i0 + 2, j0)];
    let at = [(-2.0 * w, 0.0), (0.0, 0.0), (2.0 * w, 0.0)];
    let pairs = [(0, 1), (1, 2)];
    let mut roof = Roof {
        p: 2,
        tx,
        ty,
        terms: vec![(2, 0, 0.1), (2, 1, 0.1 * 0.6), (0, 2, 1e-2)],
        c0: 0.0,
        dips: cells.iter().map(|&(i, j)| (i, j, 0.0)).collect(),
    };
    let reach = 4.5 * w;
    let pass = |r: &Roof| {
        pairs
            .iter()
            .map(|&(a, b)| {
                let (p, q) = (at[a], at[b]);
                (0..=400)
                    .map(|s| {
                        let t = f64::from(s) / 400.0;
                        r.h(p.0 + (q.0 - p.0) * t, p.1 + (q.1 - p.1) * t)
                    })
                    .fold(f64::NEG_INFINITY, f64::max)
            })
            .fold(f64::NEG_INFINITY, f64::max)
    };
    let well = |r: &Roof| {
        let m = 180;
        let mut best = f64::INFINITY;
        for p in 0..=m {
            for q in 0..=m {
                let x = -reach + 2.0 * reach * f64::from(p) / f64::from(m);
                let y = -reach + 2.0 * reach * f64::from(q) / f64::from(m);
                best = best.min(r.h(x, y));
            }
        }
        best
    };
    let want = -depth * rel;
    let (mut lo, mut hi) = (-1e4 * rel, 0.0_f64);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        for d in &mut roof.dips {
            d.2 = mid;
        }
        if well(&roof) - pass(&roof) < want {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let d = 0.5 * (lo + hi);
    for dd in &mut roof.dips {
        dd.2 = d;
    }
    roof.c0 = -pass(&roof);
    roof
}

/// The plate's booleans with the roof's block, the plate moved by
/// `(dx, dy, dz)` tolerances in the roof's own frame (`dz` across the
/// plate's top, toward the roof; `dx`, `dy` along it), both turned:
/// for A ∩ B and B − A, the words of a refusal (without the faces they
/// name), or the volume built
/// against its own (from the pocket the plate's top cuts out of the roof)
/// with the body's checks.
fn moved(roof: &Roof, rel: f64, (dx, dy, dz): (f64, f64, f64)) -> Vec<Result<(f64, f64), String>> {
    let t = Tolerance::new(rel, 1e-9).unwrap();
    let turned =
        Transform::rotation_about(Vec3::new(1.0, -2.0, 0.5), Vec3::new(1.0, 2.0, 3.0), 0.7)
            .unwrap();
    let block = craft3d_testkit::trimmed::block_under(roof.nurbs(ROOF))
        .unwrap()
        .transformed(&turned)
        .unwrap();
    let shift = Vec3::new(dx, dy, dz) * rel;
    let plate = primitives::block(
        &Frame::WORLD
            .at(Vec3::new(-2.0, -2.0, ROOF - 0.5) + shift)
            .unwrap(),
        4.0,
        4.0,
        0.5,
    )
    .unwrap()
    .transformed(&turned)
    .unwrap();
    let mut lowered = roof.clone();
    lowered.c0 -= dz * rel;
    let common = 2.0 - lowered.pocket();
    let cases: [(&Body, &Body, BooleanOp, f64); 2] = [
        (&block, &plate, Intersect, common),
        (&plate, &block, Subtract, 8.0 - common),
    ];
    cases
        .into_iter()
        .map(|(x, y, op, expected)| match boolean(x, y, op, &t) {
            Err(e) => {
                let words = e.to_string();
                println!("move ({dx}, {dy}, {dz}) t, {op:?}: refused: {words}");
                // The words, without the faces they name.
                Err(words.split(" (face").next().unwrap_or(&words).to_string())
            }
            Ok(made) => {
                let defects = check(&made.body, &t);
                assert!(defects.is_empty(), "{op:?}: {} defects", defects.len());
                let volume = mass_properties(&made.body).unwrap().volume;
                println!(
                    "move ({dx}, {dy}, {dz}) t, {op:?}: built, volume {volume:.15e} against {expected:.15e}"
                );
                Ok((volume, expected))
            }
        })
        .collect()
}

/// The row of wells, refused by the net; moved toward or away from the
/// roof by three tenths of the tolerance, built right; slid along the
/// plate's top by ten tolerances, along x and along y, refused in the
/// same words (the plane's symmetry: the top slid along itself is the
/// same plane).
#[test]
fn a_design_the_net_refuses_is_built_when_moved_across_and_not_along() {
    let rel = 1e-4;
    let roof = a_row_of_wells(4e-3, 3.0, rel);
    let refused = moved(&roof, rel, (0.0, 0.0, 0.0));
    for line in &refused {
        let Err(words) = line else {
            panic!("the row of wells unmoved is built: {line:?}");
        };
        assert!(words.contains(UNSEPARATED), "{words}");
    }
    // Absolute, not a share of the body's volume: a well left out moves
    // A ∩ B and B − A alike by its own pocket, whatever the body. By this
    // file's quadrature (`Roof::pocket`, each piece given to the well on its
    // side of the passes, x = ±4e-3), moved away by 0.3 t the wells lie
    // apart (the gap 0.3 t at the passes) and hold 3.18e-9 each outer one
    // and 3.36e-9 the middle one; moved toward, they join, 5.16e-9 and
    // 5.51e-9 on either side of the passes. The bodies built lie 6.8e-13 to
    // 9.7e-13 from the quadrature (2026-12-14). So 1e-10 is some thirty
    // times under the smallest well and a hundred times over those errors;
    // the design has one scale and one tolerance, so the bound is a number.
    // `1e-9` of the body's volume (6e-9 for B − A) let a body with a well
    // left out pass.
    const WITHIN: f64 = 1e-10;
    for across in [0.3, -0.3] {
        for line in moved(&roof, rel, (0.0, 0.0, across)) {
            let Ok((volume, expected)) = line else {
                panic!("moved across by {across} t: {line:?}");
            };
            assert!(
                (volume - expected).abs() <= WITHIN,
                "moved across by {across} t: {volume} against {expected}"
            );
        }
    }
    for along in [(10.0, 0.0, 0.0), (0.0, 10.0, 0.0)] {
        assert_eq!(moved(&roof, rel, along), refused, "slid by {along:?} t");
    }
}
