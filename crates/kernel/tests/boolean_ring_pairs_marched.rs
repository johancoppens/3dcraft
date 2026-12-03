//! Booleans of two equal rings, the second the first moved square to their
//! parallel axes, at the distances the closed form leaves to the march
//! (docs/design/geometry.md › *A curve through a corner of the box between
//! two of its points*, *A run that ends on a crossing point beyond the
//! next*): further apart than `R − r`, just inside and just past `2R`, and
//! a ring cut by a plane (so that its face's box cuts the crossing) with a
//! whole one.
//!
//! Every union and common part is built, of the volume integrated here
//! (slices across the axes: annuli whose common area is met exactly across
//! x, between every place it is not smooth, by Gauss–Legendre with the
//! ends' square roots made smooth; Gauss over the tube), with no defect
//! (`topo::check`) and, at scale 1, none of the boolean's full check
//! (`verify`). A difference of rings whose surfaces touch (at the four
//! points where their top and bottom circles cross, `c < R`) is refused
//! as zero thickness; past `c = R` it is built. Just inside `2R` the rings
//! were refused as an imprint lost (a curve through a crossing point that
//! is not its end); they are built now. At 1e-3 and 1e3 turned, and at 1 in
//! the world's axes.

// Test code: a failure in a helper is a failed test.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_kernel::boolean::{BooleanOp, VerifyOptions, boolean, verify};
use craft3d_kernel::primitives;
use craft3d_math::Portable;
use craft3d_math::{Frame, Tolerance, Vec3};
use craft3d_topo::{Body, check, mass_properties};
use std::f64::consts::{FRAC_PI_2, PI};

/// Gauss–Legendre nodes and weights on [-1, 1].
fn gauss(n: usize) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for i in 1..=n {
        let mut x = (PI * (i as f64 - 0.25) / (n as f64 + 0.5)).pcos();
        let mut dp = 1.0;
        for _ in 0..200 {
            let (mut p0, mut p1) = (1.0, x);
            for k in 2..=n {
                let p2 = ((2 * k - 1) as f64 * x * p1 - (k - 1) as f64 * p0) / k as f64;
                p0 = p1;
                p1 = p2;
            }
            dp = n as f64 * (x * p1 - p0) / (x * x - 1.0);
            let dx = p1 / dp;
            x -= dx;
            if dx.abs() < 1e-16 {
                break;
            }
        }
        out.push((x, 2.0 / ((1.0 - x * x) * dp * dp)));
    }
    out
}

/// What of the first ring is kept: all of it, or the side `y ≤ y0` or
/// `x ≤ x0` of a plane (in the pair's frame: x from the first centre to
/// the second, z along the axes).
#[derive(Clone, Copy, Debug)]
enum Cut {
    None,
    YBelow(f64),
    XBelow(f64),
}

impl Cut {
    fn scaled(self, k: f64) -> Cut {
        match self {
            Cut::None => Cut::None,
            Cut::YBelow(y) => Cut::YBelow(y * k),
            Cut::XBelow(x) => Cut::XBelow(x * k),
        }
    }
}

/// The y-intervals of an annulus centred at `(cx, 0)` on the line at `x`.
fn annulus_ys(cx: f64, a: f64, b: f64, x: f64, out: &mut Vec<(f64, f64)>) {
    out.clear();
    let dx = x - cx;
    if dx.abs() >= b {
        return;
    }
    let yb = ((b - dx) * (b + dx)).max(0.0).sqrt();
    if dx.abs() < a {
        let ya = ((a - dx) * (a + dx)).max(0.0).sqrt();
        out.push((-yb, -ya));
        out.push((ya, yb));
    } else {
        out.push((-yb, yb));
    }
}

/// The length of the line at `x` in every annulus and on the cut's side.
fn across(annuli: &[(f64, f64, f64)], cut: Cut, x: f64) -> f64 {
    let mut set: Vec<(f64, f64)> = vec![(f64::NEG_INFINITY, f64::INFINITY)];
    if let Cut::YBelow(y0) = cut {
        set[0].1 = y0;
    }
    let (mut ys, mut next) = (Vec::new(), Vec::new());
    for &(cx, a, b) in annuli {
        annulus_ys(cx, a, b, x, &mut ys);
        next.clear();
        for &(a0, a1) in &set {
            for &(b0, b1) in &ys {
                let (lo, hi) = (a0.max(b0), a1.min(b1));
                if hi > lo {
                    next.push((lo, hi));
                }
            }
        }
        std::mem::swap(&mut set, &mut next);
        if set.is_empty() {
            return 0.0;
        }
    }
    set.iter().map(|(a, b)| b - a).sum()
}

/// The area of a slice: every annulus `(centre x, inner, outer)` and the
/// cut, by x between every place where the length across is not smooth.
fn slice_area(annuli: &[(f64, f64, f64)], cut: Cut, g: &[(f64, f64)]) -> f64 {
    let (mut lo, mut hi) = (f64::NEG_INFINITY, f64::INFINITY);
    for &(cx, _, b) in annuli {
        lo = lo.max(cx - b);
        hi = hi.min(cx + b);
    }
    if let Cut::XBelow(x0) = cut {
        hi = hi.min(x0);
    }
    if !(hi > lo) {
        return 0.0;
    }
    let mut breaks = vec![lo, hi];
    for &(cx, a, b) in annuli {
        for p in [a, b] {
            if p > 0.0 {
                breaks.extend([cx - p, cx + p]);
            }
        }
    }
    for (i, &(c1, a1, b1)) in annuli.iter().enumerate() {
        for &(c2, a2, b2) in annuli.iter().skip(i + 1) {
            let d = c2 - c1;
            for p in [a1, b1] {
                for q in [a2, b2] {
                    if p > 0.0 && q > 0.0 && d.abs() > (p - q).abs() && d.abs() < p + q {
                        breaks.push(c1 + (d * d + p * p - q * q) / (2.0 * d));
                    }
                }
            }
        }
    }
    if let Cut::YBelow(y0) = cut {
        for &(cx, a, b) in annuli {
            for p in [a, b] {
                if p > y0.abs() {
                    let s = ((p - y0) * (p + y0)).sqrt();
                    breaks.extend([cx - s, cx + s]);
                }
            }
        }
    }
    breaks.retain(|x| *x >= lo && *x <= hi);
    breaks.sort_by(f64::total_cmp);
    breaks.dedup();
    let mut total = 0.0;
    for w in breaks.windows(2) {
        let (x0, x1) = (w[0], w[1]);
        for &(xi, wi) in g {
            let t = 0.5 * (1.0 + xi);
            let (s, c) = (PI * t).psin_cos();
            let x = x0 + (x1 - x0) * 0.5 * (1.0 - c);
            total += 0.5 * wi * across(annuli, cut, x) * (x1 - x0) * 0.5 * PI * s;
        }
    }
    total
}

/// The volume of every ring (major `R`, minor `r`, centred at `(cx, 0, 0)`
/// of the pair's frame) on the cut's side: slices `z = r sin θ`.
fn volume(major: f64, minor: f64, centres: &[f64], cut: Cut) -> f64 {
    let (g16, g5) = (gauss(16), gauss(5));
    let panels = 2000;
    let h = PI / panels as f64;
    let mut total = 0.0;
    let mut annuli = Vec::new();
    for i in 0..panels {
        let mid = -FRAC_PI_2 + h * (i as f64 + 0.5);
        for &(gx, gw) in &g5 {
            let (st, ct) = (mid + 0.5 * h * gx).psin_cos();
            let z = minor * st;
            let s = ((minor - z) * (minor + z)).max(0.0).sqrt();
            annuli.clear();
            annuli.extend(
                centres
                    .iter()
                    .map(|&cx| (cx, (major - s).max(0.0), major + s)),
            );
            total += 0.5 * h * gw * slice_area(&annuli, cut, &g16) * minor * ct;
        }
    }
    total
}

fn turned(k: f64) -> Frame {
    Frame::new(
        Vec3::new(3.0, -2.0, 1.5) * k,
        Vec3::new(0.3, -0.4, 0.8),
        Vec3::new(1.0, 0.2, 0.0),
    )
    .unwrap()
}

/// The pair's frame: `base`'s origin and axis, x turned by `turn` about it.
fn pair_frame(base: &Frame, turn: f64) -> Frame {
    Frame::new(
        base.origin(),
        base.z(),
        base.vector(turn.pcos(), turn.psin(), 0.0),
    )
    .unwrap()
}

/// The two rings; the second's axis reversed where `flip`.
fn rings(p: &Frame, major: f64, minor: f64, c: f64, flip: bool) -> (Body, Body) {
    let axis = if flip { p.z() * -1.0 } else { p.z() };
    let second = Frame::new(p.point(2.0 * c, 0.0, 0.0), axis, p.x()).unwrap();
    (
        primitives::torus(p, major, minor).unwrap(),
        primitives::torus(&second, major, minor).unwrap(),
    )
}

/// A block holding all of both rings on the kept side of the cut.
fn cutter(p: &Frame, major: f64, minor: f64, c: f64, cut: Cut) -> Body {
    let (reach, m) = (major + minor, 0.5 * minor);
    let (x_lo, y_lo, z_lo) = (-reach - m, -reach - m, -minor - m);
    let (x_hi, y_hi) = match cut {
        Cut::None => (2.0 * c + reach + m, reach + m),
        Cut::YBelow(y0) => (2.0 * c + reach + m, y0),
        Cut::XBelow(x0) => (x0, reach + m),
    };
    let frame = Frame::new(p.point(x_lo, y_lo, z_lo), p.z(), p.x()).unwrap();
    primitives::block(&frame, x_hi - x_lo, y_hi - y_lo, 2.0 * (minor + m)).unwrap()
}

/// One boolean: built, of `expected` volume, with no defect (and at scale
/// 1 in the world's axes none of the full check); or, where `touching`
/// (a difference of rings whose surfaces touch), refused as zero
/// thickness.
#[allow(clippy::too_many_arguments)]
fn one(
    a: &Body,
    b: &Body,
    op: BooleanOp,
    expected: f64,
    touching: bool,
    tol: &Tolerance,
    full: bool,
    what: &str,
) {
    match boolean(a, b, op, tol) {
        Ok(r) => {
            assert!(!touching, "{what} {op:?}: built, a zero thickness expected");
            assert!(check(&r.body, tol).is_empty(), "{what} {op:?}: defects");
            let m = mass_properties(&r.body).unwrap();
            let band = 8.0 * tol.linear * m.area + 2e-6 * expected.abs();
            assert!(
                (m.volume - expected).abs() <= band,
                "{what} {op:?}: volume {} against {expected} (off {:.3e})",
                m.volume,
                (m.volume - expected) / expected
            );
            if full {
                let v = verify(a, b, op, &r.body, tol, &VerifyOptions::default()).unwrap();
                assert!(v.violations.is_empty(), "{what} {op:?}: {:?}", v.violations);
            }
        }
        Err(e) => {
            let words = e.to_string();
            assert!(
                touching && words.contains("would have zero thickness"),
                "{what} {op:?}: refused: {words}"
            );
        }
    }
}

/// The settings each pair is asked at: scale, turned.
const SETTINGS: [(f64, bool); 3] = [(1e-3, true), (1.0, false), (1e3, true)];

#[test]
fn ring_pairs_the_march_meets_have_the_volumes_of_their_slices() {
    // (R, r, c): further apart than R − r, just inside and past 2R.
    let positions = [
        (15.0, 5.0, 9.9),
        (15.0, 5.0, 14.995),
        (15.0, 5.0, 15.05),
        (15.0, 5.0, 17.0),
        (20.0, 1.0, 19.5),
        (20.0, 1.0, 19.999),
        (20.0, 1.0, 20.2),
        (1.3, 1.0, 1.29),
        (1.3, 1.0, 1.299),
        (1.3, 1.0, 1.5),
        (10.0, 5.0, 5.5),
        (10.0, 5.0, 9.98),
    ];
    for (i, &(major, minor, c)) in positions.iter().enumerate() {
        let v = 2.0 * PI * PI * major * minor * minor;
        let common = volume(major, minor, &[0.0, 2.0 * c], Cut::None);
        let touching = c < major;
        for (k, tilt) in SETTINGS {
            let base = if tilt { turned(k) } else { Frame::WORLD };
            let p = pair_frame(&base, 0.61 * i as f64 - 1.7);
            let tol = Tolerance::new(1e-6 * k, 1e-9).unwrap();
            let (a, b) = rings(&p, major * k, minor * k, c * k, i % 3 == 1);
            let k3 = k * k * k;
            let what = format!("R {major} r {minor} c {c} at {k} turned {tilt}");
            let full = k == 1.0;
            one(
                &a,
                &b,
                BooleanOp::Union,
                (2.0 * v - common) * k3,
                false,
                &tol,
                full,
                &what,
            );
            one(
                &a,
                &b,
                BooleanOp::Intersect,
                common * k3,
                false,
                &tol,
                full,
                &what,
            );
            one(
                &a,
                &b,
                BooleanOp::Subtract,
                (v - common) * k3,
                touching,
                &tol,
                full,
                &what,
            );
        }
    }
}

#[test]
fn a_cut_ring_and_a_whole_one_have_the_volumes_of_their_slices() {
    // (R, r, c, cut): the cut ring's face's box cuts the crossing.
    let cases = [
        (10.0, 5.0, 5.5, Cut::YBelow(1.8)),
        (1.3, 1.0, 1.29, Cut::XBelow(1.69)),
        (15.0, 5.0, 14.995, Cut::YBelow(2.4)),
    ];
    for (i, &(major, minor, c, cut)) in cases.iter().enumerate() {
        let v = 2.0 * PI * PI * major * minor * minor;
        let kept = volume(major, minor, &[0.0], cut);
        let common = volume(major, minor, &[0.0, 2.0 * c], cut);
        for (k, tilt) in SETTINGS {
            let base = if tilt { turned(k) } else { Frame::WORLD };
            let p = pair_frame(&base, 0.53 * i as f64 + 0.2);
            let tol = Tolerance::new(1e-6 * k, 1e-9).unwrap();
            let (a, b) = rings(&p, major * k, minor * k, c * k, false);
            let block = cutter(&p, major * k, minor * k, c * k, cut.scaled(k));
            let a = boolean(&a, &block, BooleanOp::Intersect, &tol)
                .unwrap()
                .body;
            let k3 = k * k * k;
            let what = format!("R {major} r {minor} c {c} {cut:?} at {k} turned {tilt}");
            let full = k == 1.0;
            let got = mass_properties(&a).unwrap().volume;
            assert!(
                (got - kept * k3).abs() <= 2e-6 * kept * k3,
                "{what}: the cut ring {got} against {}",
                kept * k3
            );
            one(
                &a,
                &b,
                BooleanOp::Union,
                (kept + v - common) * k3,
                false,
                &tol,
                full,
                &what,
            );
            one(
                &a,
                &b,
                BooleanOp::Intersect,
                common * k3,
                false,
                &tol,
                full,
                &what,
            );
            one(
                &a,
                &b,
                BooleanOp::Subtract,
                (kept - common) * k3,
                true,
                &tol,
                full,
                &what,
            );
            one(
                &b,
                &a,
                BooleanOp::Subtract,
                (v - common) * k3,
                true,
                &tol,
                full,
                &what,
            );
        }
    }
}
