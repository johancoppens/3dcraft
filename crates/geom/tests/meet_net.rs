//! The net on the answer of a march (`intersect/march/proven/net.rs`):
//! a place where one surface is surely through the other must be cut off
//! from the other side by a curve of the answer, or the meeting is
//! refused; an honest crossing and an honest touch pass.
//!
//! A polynomial spline roof `ROOF + h` (exact by blossoming, a control
//! point moved to make a dip) against the plane at `ROOF`, in the box a
//! boolean of the roof's block and a plate under it asks them in. The
//! sector: the saddle `A x² − B y² + c0`, a crossing the surfaces are 0.6
//! tolerances apart at, with a dip 20 tolerances through the plane inside
//! the sector of one of its arms (the seventeenth review of the
//! missed-loop repair: the dip's closed curve was not traced, and the
//! booleans were built without it, `crates/kernel/tests/
//! boolean_meeting_net.rs`).

// Test code: a failure in a helper is a failed test.
#![allow(clippy::unwrap_used, clippy::panic, clippy::indexing_slicing)]

use craft3d_geom::intersect::{SurfaceMeeting, meet_surfaces, net_counts};
use craft3d_geom::{NurbsSurface, Plane, Surface};
use craft3d_math::{Bbox3, Frame, Portable, Tolerance, Transform, Vec3};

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

#[derive(Clone, Copy, Debug)]
enum How {
    Given,
    Turned,
    Mirrored,
}

fn placed(how: How) -> Transform {
    match how {
        How::Given => Transform::translation(Vec3::ZERO),
        How::Turned => {
            Transform::rotation_about(Vec3::new(1.0, -2.0, 0.5), Vec3::new(1.0, 2.0, 3.0), 0.7)
                .unwrap()
        }
        How::Mirrored => {
            Transform::mirror(Vec3::new(0.3, -0.2, 0.1), Vec3::new(1.0, 0.3, 0.2)).unwrap()
        }
    }
}

#[derive(Debug, PartialEq)]
enum Verdict {
    /// Every place of the dip's curve is on a curve of the answer (or
    /// there is no dip), with the answer's curves and points.
    Found(usize, usize),
    Missed(usize, usize),
    Refused(String),
}

/// Where the roof's gap changes sign about `spot`, along sixteen
/// directions: places of the dip's closed curve.
fn rim(roof: &Roof, spot: (f64, f64), reach: f64) -> Vec<Vec3> {
    let mut places = Vec::new();
    for k in 0..16 {
        let (s, c) = (std::f64::consts::TAU * f64::from(k) / 16.0).psin_cos();
        let at = |r: f64| (spot.0 + r * c, spot.1 + r * s);
        // The first change of sign going out, then bisected.
        let mut inner = 0.0;
        let mut outer = None;
        for step in 1..=400 {
            let r = reach * f64::from(step) / 400.0;
            let (x, y) = at(r);
            if roof.h(x, y) > 0.0 {
                outer = Some(r);
                break;
            }
            inner = r;
        }
        let Some(mut outer) = outer else { continue };
        for _ in 0..60 {
            let mid = 0.5 * (inner + outer);
            let (x, y) = at(mid);
            if roof.h(x, y) > 0.0 {
                outer = mid;
            } else {
                inner = mid;
            }
        }
        let (x, y) = at(0.5 * (inner + outer));
        places.push(Vec3::new(x, y, ROOF));
    }
    places
}

/// The roof against the plane at `ROOF`, both placed, in the box of the
/// roof's rectangle at the plane's height with the room a boolean gives
/// it (16 tolerances and 1.3 % of the plate's diagonal), judged against
/// the places `wanted` (each within `near` of a curve of the answer).
fn meet(what: &str, roof: &Roof, rel: f64, how: How, wanted: &[Vec3], near: f64) -> Verdict {
    let place = placed(how);
    let chart = Surface::Nurbs(roof.nurbs(1.0)).transformed(&place).unwrap();
    let plane = Surface::Plane(Plane::new(
        Frame::WORLD.at(Vec3::new(0.0, 0.0, ROOF)).unwrap(),
    ))
    .transformed(&place)
    .unwrap();
    let room = 16.0 * rel + 0.013 * 32.0_f64.sqrt();
    let mut corners = Vec::new();
    for x in [-1.0 - room, 1.0 + room] {
        for y in [-1.0 - room, 1.0 + room] {
            for z in [ROOF - room, ROOF + room] {
                corners.push(place.point(Vec3::new(x, y, z)));
            }
        }
    }
    let within = Bbox3::from_points(corners);
    let tol = Tolerance::new(rel, 1e-9).unwrap();
    let back = place.inverse().unwrap();
    let before = net_counts();
    let verdict = match meet_surfaces(&chart, &plane, &within, &tol) {
        Err(e) => Verdict::Refused(e.to_string()),
        Ok(SurfaceMeeting::Meets(m)) => {
            let mut places = Vec::new();
            for c in &m.curves {
                let (t0, t1) = c.range;
                for i in 0..=4096 {
                    let p = c.curve.eval(t0 + (t1 - t0) * f64::from(i) / 4096.0);
                    places.push(back.point(p));
                }
            }
            let missed = wanted
                .iter()
                .filter(|w| !places.iter().any(|p| p.distance(**w) <= near))
                .count();
            if missed == 0 {
                Verdict::Found(m.curves.len(), m.points.len())
            } else {
                Verdict::Missed(missed, wanted.len())
            }
        }
        Ok(_) if wanted.is_empty() => Verdict::Found(0, 0),
        Ok(_) => Verdict::Missed(wanted.len(), wanted.len()),
    };
    let after = net_counts();
    let net: Vec<u64> = after.iter().zip(before).map(|(a, b)| a - b).collect();
    println!("NET {what} rel={rel:e} {how:?}: {verdict:?} net={net:?}");
    verdict
}

const HOWS: [How; 3] = [How::Given, How::Turned, How::Mirrored];

/// A dip 20 tolerances deep inside the sector of an arm of a crossing the
/// surfaces are 0.6 tolerances apart at, 1.1 arms out: its curve is in
/// the answer, or the meeting is refused.
#[test]
fn a_dip_inside_an_arms_sector_of_a_crossing_is_traced_or_refused() {
    let half = 0.5 * ALPHA.to_radians();
    let mut missed = Vec::new();
    for rel in [1e-6, 1e-3] {
        for c in [0.6, -0.6] {
            let c0 = c * rel;
            let d = 1.1 * arm(c0, rel);
            let psi = 0.6 * half;
            let w = 0.3 * d * (half - psi).psin();
            let at = (d * psi.pcos(), d * psi.psin());
            let (roof, spots) = saddle(ALPHA, c0, Some((at, w, 20.0)), rel);
            let wanted = rim(&roof, spots[0], 4.0 * w);
            assert!(
                wanted.len() >= 12,
                "the dip's curve was not found: {wanted:?}"
            );
            let size = wanted
                .iter()
                .map(|p| p.distance(Vec3::new(spots[0].0, spots[0].1, ROOF)))
                .fold(0.0, f64::max);
            for how in HOWS {
                let what = format!("sector c={c}t");
                let near = (0.2 * size).max(16.0 * rel);
                let verdict = meet(&what, &roof, rel, how, &wanted, near);
                if matches!(verdict, Verdict::Missed(..)) {
                    missed.push(format!("{what} rel={rel:e} {how:?}: {verdict:?}"));
                }
            }
        }
    }
    assert!(missed.is_empty(), "missed:\n  {}", missed.join("\n  "));
}

/// The crossings without the dip are answered, the net run on them: an
/// honest crossing passes.
#[test]
fn an_honest_crossing_passes_the_net() {
    for rel in [1e-6, 1e-3] {
        // The surfaces a little apart at the crossing, and through each
        // other well beyond the tolerance there.
        for c in [0.6, -0.6, 0.0, 40.0, -40.0] {
            let (roof, _) = saddle(ALPHA, c * rel, None, rel);
            for how in HOWS {
                let before = net_counts();
                let verdict = meet(&format!("crossing c={c}t"), &roof, rel, how, &[], 0.0);
                let after = net_counts();
                assert!(
                    matches!(verdict, Verdict::Found(curves, _) if curves >= 2),
                    "crossing c={c}t rel={rel:e} {how:?}: {verdict:?}"
                );
                assert!(after[0] > before[0], "the net did not run");
                assert!(after[3] > before[3], "the net judged nothing");
                assert_eq!((after[6], after[7]), (before[6], before[7]));
            }
        }
    }
}

/// A bowl through the plane (one closed curve), and a bowl resting on it
/// or within the tolerance of it (a touch): answered, the net run on
/// them.
#[test]
fn an_honest_closed_curve_and_an_honest_touch_pass_the_net() {
    let plain = (0.0125, 0.01, 0.0, -1);
    for rel in [1e-6, 1e-3] {
        for (c, touch) in [(-40.0, false), (0.0, true), (-0.3, true), (0.3, true)] {
            let roof = Roof {
                p: 2,
                tx: knots(2, 0.025, plain),
                ty: knots(2, 0.025, plain),
                terms: vec![(2, 0, 0.5), (0, 2, 0.3), (2, 1, 0.1)],
                c0: c * rel,
                dips: Vec::new(),
            };
            for how in HOWS {
                let before = net_counts();
                let what = format!("bowl c={c}t");
                let verdict = meet(&what, &roof, rel, how, &[], 0.0);
                let after = net_counts();
                let fits = match verdict {
                    Verdict::Found(curves, points) if touch => curves == 0 && points <= 1,
                    Verdict::Found(curves, _) => curves == 1,
                    _ => false,
                };
                assert!(fits, "{what} rel={rel:e} {how:?}: {verdict:?}");
                assert!(after[0] > before[0], "the net did not run");
                assert_eq!((after[6], after[7]), (before[6], before[7]));
            }
        }
    }
}
