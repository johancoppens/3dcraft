//! The net on the answer of a march (`intersect/march/proven/net.rs`)
//! walks each line from a deep place and counts the curves it crosses:
//! every curve crossed changes the side, and a place deep on the side the
//! count does not give refuses the meeting.
//!
//! A polynomial spline roof `ROOF + h` (exact by blossoming, control
//! points moved to make dents) against the plane at `ROOF`. The roof is a
//! shallow bowl `a (x² + y²) + c0`, within twice the tolerance of the
//! plane out to some twenty tolerances.
//!
//! - A dent 20 tolerances through the plane 8 or 12 tolerances from the
//!   bowl's touch, which the march does not trace, with four dents of the
//!   same depth on its parameter lines, which it does (the eighteenth
//!   review of the missed-loop repair): each line from the first dent
//!   runs through the bowl, within the band, into another dent, and the
//!   stretch between the band's edges that the net once judged is that
//!   dent's far rim, which its own curve passes
//!   (`crates/kernel/tests/boolean_net_sides.rs`).
//! - Two dents with the bowl between them within the band, the bowl's
//!   lowest place 1.5 tolerances above the plane (each dent its own
//!   closed curve) or 1.5 tolerances below it (one closed curve about
//!   both, the dents joined through a bridge within the band): both
//!   answers pass.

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
/// The bowl `a (x² + y²) + c0` over `[-100 t, 100 t]²` with `a = 1 / (inv t)`
/// (within twice the tolerance of the plane out to `sqrt(2 inv)`
/// tolerances), `c` tolerances above the plane at its lowest place, with
/// a dent 20 tolerances through the plane at each of `dents` (in
/// tolerances), the knots about each 1.5 tolerances apart. Where each
/// dent is deepest.
fn bowl(rel: f64, inv: f64, c: f64, dents: &[(f64, f64)]) -> (Roof, Vec<(f64, f64)>) {
    let l = 100.0 * rel;
    let a = 1.0 / (inv * rel);
    let dents: Vec<(f64, f64)> = dents.iter().map(|d| (d.0 * rel, d.1 * rel)).collect();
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
    // least over their supports is 20 tolerances under the plane.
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

/// The dent beside the touch, `dt` tolerances from it, and the four on
/// its parameter lines.
fn five(dt: f64) -> Vec<(f64, f64)> {
    vec![
        (dt, 0.0),
        ((dt + 12.0).max(18.0), 0.0),
        (-18.0, 0.0),
        (dt, 18.0),
        (dt, -18.0),
    ]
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
/// it (16 tolerances and 1.3 % of a plate's diagonal), judged against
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
    let half = roof.tx.last().copied().unwrap();
    for x in [-half - room, half + room] {
        for y in [-half - room, half + room] {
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

/// What the nets of this thread did while `work` ran.
fn netted<R>(work: impl FnOnce() -> R) -> (R, Vec<u64>) {
    let before = net_counts();
    let result = work();
    let after = net_counts();
    (
        result,
        after.iter().zip(before).map(|(a, b)| a - b).collect(),
    )
}

/// A dent 20 tolerances deep 8 or 12 tolerances from a touch, with four
/// dents of the same depth on its parameter lines: its curve is in the
/// answer, or the meeting is refused.
#[test]
fn a_dent_beside_a_touch_with_dents_on_its_lines_is_traced_or_refused() {
    let mut missed = Vec::new();
    for rel in [1e-3, 1e-4] {
        for c in [0.0, 0.3] {
            for dt in [8.0, 12.0] {
                let (roof, spots) = bowl(rel, 300.0, c, &five(dt));
                let wanted = rim(&roof, spots[0], 6.0 * rel);
                assert!(
                    wanted.len() >= 12,
                    "the dent's curve was not found: {wanted:?}"
                );
                for how in HOWS {
                    let what = format!("five dents c={c}t dt={dt}t");
                    let verdict = meet(&what, &roof, rel, how, &wanted, 0.75 * rel);
                    if matches!(verdict, Verdict::Missed(..)) {
                        missed.push(format!("{what} rel={rel:e} {how:?}: {verdict:?}"));
                    }
                }
            }
        }
    }
    assert!(missed.is_empty(), "missed:\n  {}", missed.join("\n  "));
}

/// The four dents without the one beside the touch: the answer has their
/// four closed curves and the net passes it, its lines running from dent
/// to dent through the bowl.
#[test]
fn dents_about_a_touch_without_the_one_beside_it_pass_the_net() {
    let mut found = 0;
    for rel in [1e-3, 1e-4] {
        for c in [0.0, 0.3] {
            for dt in [8.0, 12.0] {
                let dents = five(dt);
                let (roof, spots) = bowl(rel, 300.0, c, &dents[1..]);
                let mut wanted = Vec::new();
                for spot in &spots {
                    wanted.extend(rim(&roof, *spot, 6.0 * rel));
                }
                assert!(wanted.len() >= 48, "the dents' curves were not found");
                for how in HOWS {
                    let what = format!("four dents c={c}t dt={dt}t");
                    let (verdict, net) =
                        netted(|| meet(&what, &roof, rel, how, &wanted, 0.75 * rel));
                    assert!(
                        !matches!(verdict, Verdict::Missed(..)),
                        "{what} rel={rel:e} {how:?}: {verdict:?}"
                    );
                    if matches!(verdict, Verdict::Found(4, _)) {
                        found += 1;
                        assert!(net[0] > 0, "the net did not run");
                        assert_eq!((net[6], net[7]), (0, 0), "{what}: the net refused");
                    }
                }
            }
        }
    }
    println!("four dents about a touch: {found} of 24 answered with four curves");
    assert!(
        found >= ANSWERED_BEFORE,
        "{found} answered, {ANSWERED_BEFORE} before the net counted"
    );
}

/// How many meetings of the four dents alone were answered with their four
/// curves before the net counted.
const ANSWERED_BEFORE: usize = 24;

/// Two dents 12 tolerances apart with the bowl between them within the
/// band: 1.5 tolerances above the plane there (each dent its own closed
/// curve: two pockets) or 1.5 tolerances below it (one closed curve
/// about both: one pocket through a bridge within the band). Both
/// answers pass the net.
#[test]
fn two_dents_joined_or_parted_within_the_band_pass_the_net() {
    let mut passed = [0, 0];
    for rel in [1e-3, 1e-4] {
        for (k, (c, curves)) in [(1.5, 2), (-1.5, 1)].into_iter().enumerate() {
            let (roof, spots) = bowl(rel, 300.0, c, &[(-6.0, 0.0), (6.0, 0.0)]);
            let mut wanted = Vec::new();
            for spot in &spots {
                wanted.extend(rim(&roof, *spot, 40.0 * rel));
            }
            assert!(wanted.len() >= 24, "the curves were not found: {wanted:?}");
            for how in HOWS {
                let what = format!("two dents c={c}t");
                let (verdict, net) = netted(|| meet(&what, &roof, rel, how, &wanted, 0.75 * rel));
                assert!(
                    !matches!(verdict, Verdict::Missed(..)),
                    "{what} rel={rel:e} {how:?}: {verdict:?}"
                );
                if matches!(verdict, Verdict::Found(n, _) if n == curves) {
                    passed[k] += 1;
                    assert!(net[0] > 0, "the net did not run");
                    assert!(net[3] > 0, "the net judged nothing");
                    assert_eq!((net[6], net[7]), (0, 0), "{what}: the net refused");
                }
            }
        }
    }
    println!("two dents: {passed:?} of [6, 6] answered (parted, joined)");
    assert!(
        passed[0] >= PARTED_BEFORE && passed[1] >= JOINED_BEFORE,
        "{passed:?} answered, [{PARTED_BEFORE}, {JOINED_BEFORE}] before the net counted"
    );
}

/// How many meetings of the two dents were answered before the net
/// counted: parted (two curves) and joined (one).
const PARTED_BEFORE: usize = 6;
const JOINED_BEFORE: usize = 6;
