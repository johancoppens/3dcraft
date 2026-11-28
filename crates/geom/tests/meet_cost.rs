//! What a numeric intersection asked again may cost
//! (docs/design/booleans.md › *The work of a pair asked again, held to one
//! allowance*).
//!
//! A march that says its curves are not the crossing about a crossing
//! point is asked again with the point marched through, and what that
//! gives is checked as a crossing before it is taken. The re-review of
//! 2026-11-28 found a pair for which that cost a hundred times the first
//! march's evaluations and a thousand times its time, to come to the
//! first march's answer: a saddle beside a border that lies on a plane
//! (the patch `z = A y ((y − c)² − x² + δ)` over `|x| ≤ 3c`,
//! `0 ≤ y ≤ 3c`, against `z = 0`, `c` thirty tolerances and `δ` sixteen
//! squared, the review of `check/two-sheets-1e6`), with `A = 1e9` at
//! scale 1, upright and not tilted. The march named its crossing point
//! for two crossings of `f = 0` with a side of the box that lie past the
//! patch's border, where the patch is not (`Marcher::past_border`); it is
//! not asked again now, and its counted work is held here, at three
//! scales.

// Test code: a failure in a helper is a failed test.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_geom::intersect::{SurfaceMeeting, forget_kept, march_work, meet_surfaces};
use craft3d_geom::{BezierPatch, Plane, Surface};
use craft3d_math::{Bbox3, Frame, Tolerance, Vec3};

/// The patch `z = a y ((y − c)² − x² + δ)` over `|x| ≤ 3c`, `0 ≤ y ≤ 3c`
/// (`c` thirty tolerances `t`, `δ = (4 t)²`), the plane `z = 0`, and the
/// patch's box grown by four tolerances.
fn saddle(t: f64, a: f64) -> (Surface, Surface, Bbox3) {
    let c = 30.0 * t;
    let (w, h) = (3.0 * c, 3.0 * c);
    let delta = (4.0 * t) * (4.0 * t);
    // z(s, t') with x = w (2s − 1), y = h t': the part in t' alone, in
    // powers, then in Bernstein's of degree 3.
    let p1 = a * (c * c + delta) * h;
    let p2 = -2.0 * a * c * h * h;
    let p3 = a * h * h * h;
    let t1 = [0.0, p1 / 3.0, 2.0 * p1 / 3.0 + p2 / 3.0, p1 + p2 + p3];
    // − a w² h t' (2s − 1)²: (2s − 1)² is [1, −1, 1], t' is [0, ⅓, ⅔, 1].
    let s2 = [1.0, -1.0, 1.0];
    let tt = [0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0];
    let xs = [-w, 0.0, w];
    let ys = [0.0, h / 3.0, 2.0 * h / 3.0, h];
    let mut ctrl = Vec::new();
    for (x, across) in xs.into_iter().zip(s2) {
        for ((y, alone), share) in ys.into_iter().zip(t1).zip(tt) {
            ctrl.push(Vec3::new(x, y, alone - a * w * w * h * across * share));
        }
    }
    let patch = Surface::Bezier(BezierPatch::new(2, 3, ctrl).unwrap());
    let plane = Surface::Plane(Plane::new(Frame::WORLD));
    let mut pts = Vec::new();
    for i in 0..=40 {
        for j in 0..=40 {
            pts.push(patch.eval(f64::from(i) / 40.0, f64::from(j) / 40.0));
        }
    }
    let (lo, hi) = Bbox3::from_points(pts).corners().unwrap();
    let grow = Vec3::new(4.0 * t, 4.0 * t, 4.0 * t);
    (patch, plane, Bbox3::from_corners(lo - grow, hi + grow))
}

/// The most the saddle's pair may count, at any scale: twice what it
/// counts (5 651: the march, and the trace of the two sides of the box
/// within the zone of its crossing point). Asked again, it counted
/// 554 950 (and 4 906 406 with its branches taken up again).
const SADDLE_WORK: u64 = 12_000;

/// The saddle's pair, asked as a boolean asks it with nothing kept, counts
/// no more work than [`SADDLE_WORK`] at 1e-3, 1 and 1e6 (the patch and the
/// tolerance scaled, `A` by the inverse square, so that the figure is the
/// same in tolerances), and the same at each: the count is of the
/// question alone.
#[test]
fn a_saddle_asked_again_counts_no_more_than_its_bound_at_three_scales() {
    let mut counted = Vec::new();
    for k in [1e-3, 1.0, 1e6] {
        let tol = Tolerance::new(1e-6 * k, 1e-9).unwrap();
        let (patch, plane, within) = saddle(tol.linear, 1e9 / (k * k));
        forget_kept();
        let before = march_work();
        let met = meet_surfaces(&patch, &plane, &within, &tol);
        let work = march_work() - before;
        let said = match &met {
            Ok(SurfaceMeeting::Meets(m)) => format!("{} curves", m.curves.len()),
            other => format!("{other:?}"),
        };
        println!("the saddle at {k}: {work} counted, {said}");
        counted.push((k, work, said));
    }
    for (k, work, said) in &counted {
        assert!(*work > 0, "at {k}: not marched ({said})");
        assert!(
            *work <= SADDLE_WORK,
            "at {k}: {work} counted, at most {SADDLE_WORK} ({said})"
        );
    }
}
