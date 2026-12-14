//! The ledger of a boolean in which the net runs (`craft3d_geom`,
//! `intersect/march/proven/net.rs`: the check of a march's answer against
//! how the faces lie, its work charged to the operation since 2026-12-14)
//! is the same whatever number of helper threads its section found free in
//! the process's pool: all of them, one, none, and on a thread that works
//! alone; and so are its words, without a bound and under one placed
//! inside a net's work. The net runs only where a pair is met: on the
//! section's thread, or on a helper's, whose answer the section takes
//! with what it cost, the net's work in it, only where making it would fit
//! under the bound (docs/design/booleans.md › *The ledger and the
//! section's helpers*).
//!
//! The test of this file holds the process's pool ([`POOL`]).

#![allow(
    clippy::unwrap_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::print_stdout
)]

use craft3d_geom::NurbsSurface;
use craft3d_geom::allowance::{asked_within, measured_asked};
use craft3d_geom::intersect::{forget_kept, net_counts};
use craft3d_kernel::boolean::{BooleanOp, boolean};
use craft3d_kernel::primitives;
use craft3d_math::{Frame, Tolerance, Vec3};
use craft3d_topo::Body;
use std::sync::{Mutex, PoisonError};

/// Held while a test holds threads of the pool.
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

/// [`ledger`] with the pool held, the intersections kept between calls
/// let go first (so that every pair is met here, with its net), and what
/// the nets of this thread came to meanwhile: nets run, pieces asked,
/// nets refused for their pieces, a piece not told or the bound.
fn held_with_nets(
    case: (&Body, &Body, BooleanOp, &Tolerance),
    bound: u64,
) -> (String, u64, [u64; 3]) {
    forget_kept();
    let before = net_counts();
    let (made, asked) = ledger(case, bound, Pool::Held);
    let after = net_counts();
    let moved = |slot: usize| after[slot] - before[slot];
    (made, asked, [moved(0), moved(1), moved(7)])
}

/// The plate's top, and the height of the bowl's roof over it at its
/// lowest.
const ROOF: f64 = 3.0;

/// A block under the bowl `ROOF + 0.1 (x² + y²) − 0.05` over `[-1, 1]²`, a
/// polynomial spline of degree 2 on 40 spans a side (exact: its control
/// heights are the blossoms of the polynomial), and a plate inside its
/// walls whose top lies at `ROOF`: the bowl dips through the top in a
/// circle of radius `sqrt(0.5)`, which two of the plate's sides cut. The
/// net runs on the roof against the plate's top (a deep place at the
/// bottom of the bowl, walks out to where the roof is above the plate)
/// and against each side it crosses (nothing deep on one side to walk
/// from: the halving of the spans alone).
fn a_bowl_through_a_plate() -> (Body, Body, Tolerance) {
    let n: i32 = 40;
    let mut t = vec![-1.0; 3];
    t.extend((1..n).map(|i| -1.0 + 2.0 * f64::from(i) / f64::from(n)));
    t.extend([1.0; 3]);
    let m = t.len() - 3;
    let (a, c0) = (0.1, -0.05);
    let mut ctrl = Vec::with_capacity(m * m);
    for i in 0..m {
        for j in 0..m {
            let (x, y) = (0.5 * (t[i + 1] + t[i + 2]), 0.5 * (t[j + 1] + t[j + 2]));
            // The blossom of x² of degree 2 at (t1, t2) is t1 t2.
            let z = ROOF + a * t[i + 1] * t[i + 2] + a * t[j + 1] * t[j + 2] + c0;
            ctrl.push(Vec3::new(x, y, z));
        }
    }
    let roof = NurbsSurface::new(2, 2, t.clone(), t, m, m, ctrl, vec![1.0; m * m]).unwrap();
    let bowl = craft3d_testkit::trimmed::block_under(roof).unwrap();
    let plate = primitives::block(
        &Frame::WORLD.at(Vec3::new(-0.5, -0.6, ROOF - 1.0)).unwrap(),
        1.4,
        1.4,
        1.0,
    )
    .unwrap();
    (bowl, plate, Tolerance::new(1e-6, 1e-9).unwrap())
}

/// The bowl through the plate, A ∩ B, built with its nets passing; in
/// every pool the same ledger and the same words, without a bound and
/// under a bound inside a net's work (found by halving the ledger: under
/// it a net is stopped by the bound, refused as needing more work than
/// one operation is allowed).
#[test]
fn a_boolean_whose_nets_run_asks_the_same_in_every_pool() {
    let _pool = POOL.lock().unwrap_or_else(PoisonError::into_inner);
    let (bowl, plate, t) = a_bowl_through_a_plate();
    let case = (&bowl, &plate, BooleanOp::Intersect, &t);
    let (made, whole, [nets, pieces, stopped]) = held_with_nets(case, u64::MAX);
    println!("the bowl, A ∩ B, pool held: {made}; ledger {whole}; nets {nets}, pieces {pieces}");
    assert!(made.starts_with("built"), "{made}");
    assert!(nets >= 2 && stopped == 0, "nets {nets}, stopped {stopped}");
    // Enough work for a bound to stop a net within it: the net asks for
    // the bound after each 1 024 units it charges.
    assert!(pieces > 4 * 1024, "{pieces}");
    // A bound inside the first net's work: below it no net ran; above its
    // end the first net ended.
    let (mut lo, mut hi) = (0, whole);
    let mut inside = None;
    for _ in 0..64 {
        let mid = lo + (hi - lo) / 2;
        if mid <= lo {
            break;
        }
        let (made, asked, [nets, _, stopped]) = held_with_nets(case, mid);
        println!("bound {mid}: {made}; ledger {asked}; nets {nets}, stopped {stopped}");
        if stopped > 0 {
            inside = Some((mid, made));
            break;
        }
        if nets == 0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let Some((inside, words)) = inside else {
        panic!("no bound between 0 and {whole} stops a net");
    };
    assert!(
        words.contains("more work than one operation is allowed"),
        "{words}"
    );
    for bound in [u64::MAX, inside] {
        let held = ledger(case, bound, Pool::Held);
        println!(
            "the bowl, A ∩ B, bound {bound}, pool held: {}; ledger {}",
            held.0, held.1
        );
        for pool in OTHERS {
            let seen = ledger(case, bound, pool);
            println!(
                "the bowl, A ∩ B, bound {bound}, pool {pool:?}: {}; ledger {}",
                seen.0, seen.1
            );
            assert_eq!(seen, held, "bound {bound}, pool {pool:?}");
        }
    }
}
