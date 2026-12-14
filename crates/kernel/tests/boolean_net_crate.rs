//! An egg-crate of 40 by 40 quadratic spans over a plate, a dimple through
//! the plate's top in each cell: built as it was before the net counted
//! (the nineteenth review of the net).
//!
//! A block under a polynomial spline roof `ROOF + h` against a plate whose
//! top lies at `ROOF`, with `h = a (S(x) + S(y)) − a / 2 + c` for `S` the
//! quadratic spline over `[−1, 1]` whose control values alternate 0 and 1
//! (1 at its ends): a bump at every other Greville place, a dimple between
//! them, every dimple through the plate (`c` below the dimples' touch), a
//! closed curve about each: some four hundred curves on one pair of faces
//! and four thousand deep places for the net on the answer
//! (`craft3d_geom`, `intersect/march/proven/net.rs`).
//!
//! With the net's pieces held to a flat four million, the intersection was
//! refused in all three placings the review asked (at 1e-6 given and
//! turned, at 1e-3 given) where it had been built within the tolerance
//! (at 1e-6) or refused in other words (at 1e-3): the net needed about
//! sixteen million, three quarters of them looking through every span of
//! the answer's curves for each stretch. The answer's spans are now looked
//! up in a tree, and the pieces are held to an allowance that follows from
//! the chart's spans and the deep places found (`Net::allowed`): the
//! intersection is built as it was, and at 1e-3 refused as it was, not by
//! the net.

// Test code: a failure in a helper is a failed test.
#![allow(clippy::unwrap_used, clippy::panic, clippy::indexing_slicing)]

use craft3d_geom::NurbsSurface;
use craft3d_kernel::boolean::BooleanOp::Intersect;
use craft3d_kernel::boolean::{Place, VerifyOptions, boolean, classify_points, verify};
use craft3d_kernel::primitives;
use craft3d_math::{Frame, Tolerance, Transform, Vec3};
use craft3d_testkit::trimmed::block_under;
use craft3d_topo::{check, mass_properties};

const ROOF: f64 = 3.0;

/// The plate's depth under its top.
const THICK: f64 = 0.5;

/// The basis function `i` of degree `p` over the knots `t` at `x`.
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

fn greville(t: &[f64], p: usize, i: usize) -> f64 {
    t[i + 1..=i + p].iter().sum::<f64>() / p as f64
}

/// The egg-crate: the quadratic spline `S` (knots `t`, control values
/// `s`), its amplitude and the offset `c`.
struct Crate {
    t: Vec<f64>,
    s: Vec<f64>,
    amp: f64,
    c: f64,
}

impl Crate {
    fn new(n: usize, amp: f64, c: f64) -> Crate {
        // (The knots as the review made them: `−1 + i · (2 / n)`.)
        let width = 2.0 / n as f64;
        let mut t = vec![-1.0; 3];
        t.extend((1..n).map(|i| -1.0 + i as f64 * width));
        t.extend([1.0; 3]);
        let m = t.len() - 3;
        let s = (0..m)
            .map(|i| {
                if i == 0 || i + 1 == m || i % 2 == 1 {
                    1.0
                } else {
                    0.0
                }
            })
            .collect();
        Crate { t, s, amp, c }
    }

    /// `S(x)`, by its three basis functions there.
    fn one(&self, x: f64) -> f64 {
        let m = self.s.len();
        let span = self
            .t
            .partition_point(|k| *k <= x)
            .saturating_sub(1)
            .clamp(2, m - 1);
        (span.saturating_sub(2)..=span.min(m - 1))
            .map(|i| self.s[i] * basis(&self.t, 2, i, x))
            .sum()
    }

    /// The roof's height over the plate's top at `(x, y)`.
    fn h(&self, x: f64, y: f64) -> f64 {
        self.amp * (self.one(x) + self.one(y)) - 0.5 * self.amp + self.c
    }

    fn nurbs(&self, z0: f64) -> NurbsSurface {
        let m = self.s.len();
        let mut ctrl = Vec::with_capacity(m * m);
        for i in 0..m {
            for j in 0..m {
                let z = self.amp * (self.s[i] + self.s[j]) - 0.5 * self.amp + self.c;
                ctrl.push(Vec3::new(
                    greville(&self.t, 2, i),
                    greville(&self.t, 2, j),
                    z0 + z,
                ));
            }
        }
        NurbsSurface::new(
            2,
            2,
            self.t.clone(),
            self.t.clone(),
            m,
            m,
            ctrl,
            vec![1.0; m * m],
        )
        .unwrap()
    }

    /// `∫∫ max(0, −h)` over `[−1, 1]²`, the pocket the dimples cut out of
    /// the plate: rows by four-point Gauss–Legendre between the knots
    /// (each cut in four), the roots along a row by bisection.
    fn pocket(&self) -> f64 {
        const GL4: [(f64, f64); 4] = [
            (0.339_981_043_584_856_3, 0.652_145_154_862_546_1),
            (0.861_136_311_594_052_6, 0.347_854_845_137_453_9),
            (-0.339_981_043_584_856_3, 0.652_145_154_862_546_1),
            (-0.861_136_311_594_052_6, 0.347_854_845_137_453_9),
        ];
        let mut breaks = self.t.clone();
        breaks.dedup();
        let cut = 4;
        let parts = |a: f64, b: f64| -> Vec<(f64, f64)> {
            (0..cut)
                .map(|q| {
                    let l = a + (b - a) * f64::from(q) / f64::from(cut);
                    let r = a + (b - a) * f64::from(q + 1) / f64::from(cut);
                    (l, r)
                })
                .collect()
        };
        let gauss = |(l, r): (f64, f64), f: &dyn Fn(f64) -> f64| -> f64 {
            let (c, half) = (0.5 * (l + r), 0.5 * (r - l));
            GL4.iter().map(|(t, w)| w * f(c + half * t)).sum::<f64>() * half
        };
        let row = |y: f64| -> f64 {
            let mut total = 0.0;
            for s in breaks.windows(2) {
                for (l, r) in parts(s[0], s[1]) {
                    let (hl, hr) = (self.h(l, y), self.h(r, y));
                    let mut cuts = vec![l];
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
                    for w in cuts.windows(2) {
                        if w[1] > w[0] {
                            total += gauss((w[0], w[1]), &|x| (-self.h(x, y)).max(0.0));
                        }
                    }
                }
            }
            total
        };
        let mut sum = 0.0;
        for s in breaks.windows(2) {
            for part in parts(s[0], s[1]) {
                sum += gauss(part, &row);
            }
        }
        sum
    }
}

#[derive(Clone, Copy, Debug)]
enum How {
    Given,
    Turned,
}

fn placed(how: How) -> Transform {
    match how {
        How::Given => Transform::translation(Vec3::ZERO),
        How::Turned => {
            Transform::rotation_about(Vec3::new(1.0, -2.0, 0.5), Vec3::new(1.0, 2.0, 3.0), 0.7)
                .unwrap()
        }
    }
}

/// The intersection of the crate's block and the plate in the three
/// placings of the review: built right where it was built before the net
/// counted (at 1e-6, given and turned: within the tolerance of the volume,
/// its checks clean, a dimple's pocket outside and the plate under a bump
/// inside), and at 1e-3 refused as it was then, not by the net.
#[test]
fn an_egg_crate_of_forty_by_forty_spans_is_built_as_before_the_net_counted() {
    let cr = Crate::new(40, 0.02, -0.004);
    let common = 4.0 * THICK - cr.pocket();
    // A dimple's bottom (at a Greville place of an inner 0), in the pocket,
    // and the plate under a bump: the roof 0.004 under the plate's top at
    // the one (`S` a quarter there each way) and 0.021 over it at the other.
    let (g0, g1) = (greville(&cr.t, 2, 2), greville(&cr.t, 2, 1));
    let witnesses = [
        (Vec3::new(g0, g0, ROOF + 0.5 * cr.h(g0, g0)), false),
        (Vec3::new(g1, g1, ROOF - 0.25), true),
    ];
    assert!((cr.h(g0, g0) + 0.004).abs() < 1e-12 && cr.h(g1, g1) > 0.02);
    for (how, rel, built) in [
        (How::Given, 1e-6, true),
        (How::Turned, 1e-6, true),
        (How::Given, 1e-3, false),
    ] {
        let tol = Tolerance::new(rel, 1e-9).unwrap();
        let place = placed(how);
        let block = block_under(cr.nurbs(ROOF))
            .unwrap()
            .transformed(&place)
            .unwrap();
        let plate = primitives::block(
            &Frame::WORLD
                .at(Vec3::new(-2.0, -2.0, ROOF - THICK))
                .unwrap(),
            4.0,
            4.0,
            THICK,
        )
        .unwrap()
        .transformed(&place)
        .unwrap();
        let what = format!("{how:?} at {rel:e}");
        match boolean(&block, &plate, Intersect, &tol) {
            Ok(result) => {
                assert!(built, "{what}: built where it was refused before");
                let body = &result.body;
                assert!(check(body, &tol).is_empty(), "{what}: checks");
                let found = verify(
                    &block,
                    &plate,
                    Intersect,
                    body,
                    &tol,
                    &VerifyOptions::default(),
                )
                .unwrap();
                assert!(
                    found.violations.is_empty(),
                    "{what}: {:?}",
                    found.violations
                );
                let volume = mass_properties(body).unwrap().volume;
                // Within the tolerance over the roof's four square units.
                assert!(
                    (volume - common).abs() <= 4.0 * rel,
                    "{what}: volume {volume} against {common}"
                );
                let points: Vec<Vec3> = witnesses.iter().map(|(p, _)| place.point(*p)).collect();
                let places = classify_points(body, &points, &tol).unwrap();
                for ((p, inside), got) in witnesses.iter().zip(places) {
                    let right = match got {
                        Place::Inside => *inside,
                        Place::Outside => !*inside,
                        _ => false,
                    };
                    assert!(right, "{what}: the witness at {p:?} is {got:?}");
                }
            }
            Err(e) => {
                let words = e.to_string();
                assert!(!built, "{what}: refused where it was built before: {words}");
                assert!(
                    !words.contains(craft3d_geom::intersect::UNSEPARATED)
                        && !words.contains("could not be checked against how the faces lie"),
                    "{what}: refused by the net: {words}"
                );
            }
        }
    }
}
