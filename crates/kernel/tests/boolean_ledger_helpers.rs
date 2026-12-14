//! The ledger of a boolean (`craft3d_geom::allowance::asked`), and every
//! answer taken from it, are the same whatever number of helper threads
//! its section found free in the process's pool (`craft3d_math::pool`):
//! all of them, one, none, and on a thread that works alone. Until
//! 2026-12-14 the outlines the section made for its helpers were charged
//! when they were made, a few pairs before the section reached them: a
//! boolean refused before its end was charged those of the pairs its
//! helpers could have run ahead, as many as the pool had threads free (the
//! nineteenth review's dome: 12 877 097 units with the pool free,
//! 12 547 497 with it held, in one process), and under a bound on the
//! ledger between the two it was refused in other words
//! (docs/design/booleans.md › *The ledger and the section's helpers*).
//!
//! The tests of this file hold the process's pool, so they run one at a
//! time ([`POOL`]).

#![allow(
    clippy::unwrap_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::print_stdout
)]

use craft3d_geom::allowance::{asked_within, measured_asked};
use craft3d_geom::{NurbsSurface, Surface};
use craft3d_kernel::boolean::{BooleanOp, boolean};
use craft3d_kernel::primitives;
use craft3d_math::Portable;
use craft3d_math::{Frame, Tolerance, Transform, Vec3};
use craft3d_topo::Body;
use std::sync::{Mutex, PoisonError};

/// Held by each test of this file while it holds threads of the pool.
static POOL: Mutex<()> = Mutex::new(());

/// How many of the pool's threads a boolean finds free.
#[derive(Clone, Copy, Debug)]
enum Pool {
    /// All the pool has.
    Free,
    /// One: the rest held here.
    One,
    /// None: all held here.
    Held,
    /// On a thread that takes none (`craft3d_math::pool::work_alone`).
    Alone,
}

/// The pools a boolean is run in besides [`Pool::Held`].
const OTHERS: [Pool; 3] = [Pool::Free, Pool::One, Pool::Alone];

/// `work`, with the pool as `pool` says.
fn in_pool<R: Send>(pool: Pool, work: impl FnOnce() -> R + Send) -> R {
    match pool {
        Pool::Free => work(),
        Pool::One => {
            let _held = craft3d_math::pool::lease(craft3d_math::pool::SHARED_THREADS - 1);
            work()
        }
        Pool::Held => {
            let _held = craft3d_math::pool::lease(usize::MAX);
            work()
        }
        Pool::Alone => std::thread::scope(|s| {
            s.spawn(|| {
                craft3d_math::pool::work_alone();
                work()
            })
            .join()
            .unwrap()
        }),
    }
}

/// A digest of `text` (FNV-1a).
fn digest(text: &str) -> u64 {
    text.bytes().fold(0xcbf2_9ce4_8422_2325, |h, b| {
        (h ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3)
    })
}

/// The boolean of `x` and `y` under a bound of `bound` units on the
/// ledger, with the pool as `pool` says: what it gave (the words of a
/// refusal, the faces it names with them, or the digest of the body) and
/// what it added to the ledger.
fn ledger(
    (x, y, op, tol): (&Body, &Body, BooleanOp, &Tolerance),
    bound: u64,
    pool: Pool,
) -> (String, u64) {
    in_pool(pool, || {
        let (made, asked) = measured_asked(|| asked_within(bound, || boolean(x, y, op, tol)));
        let made = match made {
            Ok(m) => format!("built, {:016x}", digest(&format!("{:?}", m.body))),
            Err(e) => format!("refused: {e}"),
        };
        (made, asked)
    })
}

/// Every pool of [`OTHERS`] against the pool held: the same answer and
/// the same ledger, under each of `bounds`. How many of the bounds the
/// boolean was refused under.
fn the_same_in_every_pool(
    name: &str,
    case: (&Body, &Body, BooleanOp, &Tolerance),
    bounds: &[u64],
) -> usize {
    let mut refused = 0;
    for &bound in bounds {
        let held = ledger(case, bound, Pool::Held);
        println!(
            "{name}, bound {bound}, pool held: {}; ledger {}",
            held.0, held.1
        );
        refused += usize::from(held.0.starts_with("refused"));
        for pool in OTHERS {
            let seen = ledger(case, bound, pool);
            println!(
                "{name}, bound {bound}, pool {pool:?}: {}; ledger {}",
                seen.0, seen.1
            );
            assert_eq!(seen, held, "{name}, bound {bound}, pool {pool:?}");
        }
    }
    refused
}

/// `u` bounds spread over `whole`, and none.
fn bounds_across(whole: u64, u: u64) -> Vec<u64> {
    let mut bounds = vec![u64::MAX];
    bounds.extend((1..u).map(|i| whole / u * i));
    bounds
}

// ----- the nineteenth review's dome ---------------------------------------

/// A roof `h(x, y) = c0 + Σ v (x − cx)^k (y − cy)^m + dips`, of degree `p`
/// on the knots `tx`, `ty` (the dips: control heights added at `(i, j)`).
struct Roof {
    p: usize,
    tx: Vec<f64>,
    ty: Vec<f64>,
    terms: Vec<(i32, i32, f64)>,
    c0: f64,
    dips: Vec<(usize, usize, f64)>,
}

fn binom(n: usize, k: usize) -> f64 {
    (0..k).fold(1.0, |b, t| b * (n - t) as f64 / (t + 1) as f64)
}

/// The `k`-th elementary symmetric function of `xs`.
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

/// The blossom of `x^k` at `args` (its control value on those knots).
fn blossom(args: &[f64], k: usize) -> f64 {
    if k > args.len() {
        return 0.0;
    }
    esym(args, k) / binom(args.len(), k)
}

/// The B-spline basis function `i` of degree `p` on `t` at `x`.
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

/// Clamped knots of degree `p` on `[lo, hi]`, spans of `coarse`, and in
/// place of the coarse ones about each `(x0, w, off, n)` the knots
/// `x0 + (k + off) w`, `k` from `-n` to `n`.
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

fn nearest_index(t: &[f64], p: usize, x: f64) -> usize {
    (0..t.len() - p - 1)
        .min_by(|&a, &b| {
            (greville(t, p, a) - x)
                .abs()
                .total_cmp(&(greville(t, p, b) - x).abs())
        })
        .unwrap()
}

impl Roof {
    fn h(&self, x: f64, y: f64) -> f64 {
        let mut z = self.c0;
        for &(k, m, v) in &self.terms {
            z += v * x.ppowi(k) * y.ppowi(m);
        }
        for &(i, j, d) in &self.dips {
            z += d * basis(&self.tx, self.p, i, x) * basis(&self.ty, self.p, j, y);
        }
        z
    }

    /// The roof as a spline surface `z0` above the floor.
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
                    z += v * blossom(ax, k as usize) * blossom(ay, m as usize);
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
}

/// The review's dome (`r19_dome_operands` of its probe, zdome-0.02, c 0,
/// the dip at 0.06 with knots 0.0025 apart, turned): a bowl whose dip
/// reaches 20 tolerances below a dome that lies on it within the
/// tolerance over a wide area; B − A is refused as surfaces tangent or
/// nearly coincident over too large an area, A ∩ B too.
fn the_reviews_dome() -> (Body, Body, Tolerance) {
    let (dome, rel, d, w) = (0.02, 1e-3, 0.06, 0.0025);
    const ROOF: f64 = 3.0;
    let tx = knots(2, (-1.0, 1.0), 0.025, &[(d, w, 0.5, 3)]);
    let ty = knots(2, (-1.0, 1.0), 0.025, &[(0.0, w, 0.5, 3)]);
    let dips = vec![(nearest_index(&tx, 2, d), nearest_index(&ty, 2, 0.0), 0.0)];
    let mut a_roof = Roof {
        p: 2,
        tx,
        ty,
        terms: vec![(2, 0, 0.1), (2, 1, 0.1 * 0.6), (0, 2, 1e-2)],
        c0: 0.0,
        dips,
    };
    // The dip made 20 tolerances deep below the dome.
    let gap = |r: &Roof, x: f64, y: f64| r.h(x, y) + dome * (x * x + y * y);
    let (i, j, _) = a_roof.dips[0];
    let support = (
        (a_roof.tx[i], a_roof.tx[i + 3]),
        (a_roof.ty[j], a_roof.ty[j + 3]),
    );
    let deepest_gap = |r: &Roof| {
        let m = 160;
        let mut best = f64::INFINITY;
        for a in 0..=m {
            for b in 0..=m {
                let x = support.0.0 + (support.0.1 - support.0.0) * f64::from(a) / f64::from(m);
                let y = support.1.0 + (support.1.1 - support.1.0) * f64::from(b) / f64::from(m);
                best = best.min(gap(r, x, y));
            }
        }
        best
    };
    let (mut lo, mut hi) = (-1.0_f64, 0.0_f64);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        a_roof.dips[0].2 = mid;
        if deepest_gap(&a_roof) < -20.0 * rel {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    a_roof.dips[0].2 = 0.5 * (lo + hi);
    let b_roof = Roof {
        p: 2,
        tx: knots(2, (-1.0, 1.0), 0.05, &[]),
        ty: knots(2, (-1.0, 1.0), 0.05, &[]),
        terms: vec![(2, 0, -dome), (0, 2, -dome)],
        c0: 0.1,
        dips: Vec::new(),
    };
    let turned =
        Transform::rotation_about(Vec3::new(1.0, -2.0, 0.5), Vec3::new(1.0, 2.0, 3.0), 0.7)
            .unwrap();
    let shift = Transform::translation(Vec3::new(0.0, 0.0, -0.1));
    let a = craft3d_testkit::trimmed::block_under(a_roof.nurbs(ROOF))
        .unwrap()
        .transformed(&turned)
        .unwrap();
    let b = craft3d_testkit::trimmed::block_under(b_roof.nurbs(ROOF))
        .unwrap()
        .transformed(&shift)
        .unwrap()
        .transformed(&turned)
        .unwrap();
    (a, b, Tolerance::new(rel, 1e-9).unwrap())
}

/// The review's dome, B − A and A ∩ B, in every pool: the same ledger and
/// the same words, without a bound and under the review's bound of
/// 12.7 million units, between the 12 547 497 the section asked of B − A
/// without helpers and the 12 877 097 it was charged with them (where it
/// was refused as needing more work than one operation is allowed with
/// helpers, as tangent surfaces without).
#[test]
fn the_reviews_dome_asks_the_same_with_helpers_and_without() {
    let _pool = POOL.lock().unwrap_or_else(PoisonError::into_inner);
    let (a, b, t) = the_reviews_dome();
    let between = 12_700_000;
    for (name, case) in [
        ("the dome, B − A", (&b, &a, BooleanOp::Subtract, &t)),
        ("the dome, A ∩ B", (&a, &b, BooleanOp::Intersect, &t)),
    ] {
        let _ = the_same_in_every_pool(name, case, &[u64::MAX, between]);
    }
    // Refused for the surfaces, below the bound, whoever met its pairs.
    let (words, asked) = ledger((&b, &a, BooleanOp::Subtract, &t), between, Pool::Free);
    assert!(words.contains("tangent or nearly coincident"), "{words}");
    assert!(asked < between, "{asked}");
}

// ----- booleans of other kinds ---------------------------------------------

/// A domed block (Bézier roof, or NURBS with `nurbs`) and a smaller one of
/// the other kind inside it whose roof runs close below, at scale `k`.
fn nested_domes(k: f64, nurbs: bool) -> (Body, Body) {
    let frame = |origin: Vec3| Frame::new(origin * k, Vec3::Z, Vec3::X).unwrap();
    let outer =
        craft3d_testkit::trimmed::domed_block(&frame(Vec3::ZERO), 4.0 * k, 3.0 * k, 2.0 * k, nurbs)
            .unwrap()
            .body;
    let inner = craft3d_testkit::trimmed::domed_block(
        &frame(Vec3::new(0.2, 0.2, 0.1)),
        3.6 * k,
        2.6 * k,
        1.75 * k,
        !nurbs,
    )
    .unwrap()
    .body;
    (outer, inner)
}

/// A block whose sides are rational sheets, their weights six orders
/// apart (as `boolean_ledger.rs` makes it).
fn block_with_weighted_sides(size: Vec3, seed: u64) -> Body {
    let mut body = primitives::block(&Frame::WORLD, size.x, size.y, size.z).unwrap();
    let mut state = seed;
    let mut next = || {
        state = state
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (state >> 11) as f64 / (1u64 << 53) as f64
    };
    let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0, 1.0, 1.0, 1.0];
    for index in 0..body.faces.len() {
        let Surface::Plane(plane) = &body.faces[index].surface else {
            continue;
        };
        let f = *plane.frame();
        if !(f.z().x > 0.99 || f.z().y > 0.99 || f.z().z > 0.99) {
            continue;
        }
        let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for vertex in &body.vertices {
            let (x, y, z) = f.local(vertex.point);
            if z.abs() <= 1e-9 * size.length() {
                lo = [lo[0].min(x), lo[1].min(y)];
                hi = [hi[0].max(x), hi[1].max(y)];
            }
        }
        let mut ctrl = Vec::new();
        let mut weights = Vec::new();
        for i in 0..6 {
            for j in 0..6 {
                ctrl.push(f.point(
                    lo[0] + (hi[0] - lo[0]) * f64::from(i) / 5.0,
                    lo[1] + (hi[1] - lo[1]) * f64::from(j) / 5.0,
                    0.0,
                ));
                weights.push((6.0 * (next() - 0.5) * std::f64::consts::LN_10).pexp());
            }
        }
        body.faces[index].surface = Surface::Nurbs(
            NurbsSurface::new(3, 3, knots.clone(), knots.clone(), 6, 6, ctrl, weights).unwrap(),
        );
    }
    body
}

/// Booleans of other kinds than the dome, each with its section's
/// helpers: nested domed blocks (Bézier and NURBS roofs met numerically,
/// built) at two scales, a cylinder through a domed block (an analytic
/// face against a freeform one, built), and a block whose sides are
/// rational sheets intersected with a block (fine pieces and weights six
/// orders apart). In every pool the same ledger and the same answer,
/// without a bound and under bounds spread across the ledger, where each
/// is refused in the same words naming the same faces.
#[test]
fn booleans_of_other_kinds_ask_the_same_in_every_pool() {
    let _pool = POOL.lock().unwrap_or_else(PoisonError::into_inner);
    let mut refused = 0;
    let mut each = |name: &str, case: (&Body, &Body, BooleanOp, &Tolerance), parts: u64| {
        let (made, whole) = ledger(case, u64::MAX, Pool::Held);
        assert!(made.starts_with("built"), "{name}: {made}");
        refused += the_same_in_every_pool(name, case, &bounds_across(whole, parts));
    };
    for k in [1e-3, 1e3] {
        let t = Tolerance::new(1e-6 * k, 1e-9).unwrap();
        let (outer, inner) = nested_domes(k, true);
        each(
            &format!("nested domes at {k}, A − B"),
            (&outer, &inner, BooleanOp::Subtract, &t),
            4,
        );
    }
    let t = Tolerance::new(1e-6, 1e-9).unwrap();
    let (outer, _) = nested_domes(1.0, false);
    let axis = Frame::new(Vec3::new(2.1, 1.4, -1.0), Vec3::Z, Vec3::X).unwrap();
    let pin = primitives::cylinder(&axis, 0.6, 5.0).unwrap();
    each(
        "a cylinder through a domed block, A − B",
        (&outer, &pin, BooleanOp::Subtract, &t),
        4,
    );
    let weighted = block_with_weighted_sides(Vec3::new(30.0, 30.0, 20.0), 1);
    let over = primitives::block(
        &Frame::WORLD.at(Vec3::new(12.0, 10.5, 9.0)).unwrap(),
        27.0,
        25.5,
        16.0,
    )
    .unwrap();
    each(
        "weighted sides, A ∩ B",
        (&weighted, &over, BooleanOp::Intersect, &t),
        3,
    );
    assert!(refused > 0, "no bound was reached");
}

/// One boolean that builds, with every number of the pool's threads held
/// from none to all, and on a thread that works alone: one body, to the
/// bit, and one ledger.
#[test]
fn one_boolean_under_every_pool_size_gives_one_body_and_one_ledger() {
    let _pool = POOL.lock().unwrap_or_else(PoisonError::into_inner);
    let t = Tolerance::new(1e-6, 1e-9).unwrap();
    let (outer, inner) = nested_domes(1.0, true);
    let case = (&outer, &inner, BooleanOp::Union, &t);
    let alone = ledger(case, u64::MAX, Pool::Alone);
    println!(
        "nested domes, A ∪ B, alone: {}; ledger {}",
        alone.0, alone.1
    );
    assert!(alone.0.starts_with("built"), "{}", alone.0);
    for held in 0..=craft3d_math::pool::SHARED_THREADS {
        let seen = {
            let _held = craft3d_math::pool::lease(held);
            ledger(case, u64::MAX, Pool::Free)
        };
        println!(
            "nested domes, A ∪ B, {held} held: {}; ledger {}",
            seen.0, seen.1
        );
        assert_eq!(seen, alone, "{held} of the pool's threads held");
    }
}
