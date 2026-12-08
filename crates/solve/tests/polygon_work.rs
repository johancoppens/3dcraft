//! The work a held regular polygon of many sides costs the solver, built as
//! `sketch.polygon` builds it, counted in the multiply-adds of the
//! factorisation (`SolveOptions::work_limit`), not in seconds (the review of
//! 2026-12-08, R1-4: 1000 sides drew in about half a minute and failed at
//! ten times its radius on the work limit).
//!
//! Two ways of keeping it regular are measured. *Shared*, as first built:
//! every corner on the circle through them and every side as long as the
//! first, so that every row shares the circle's three unknowns or the first
//! side's four with all the others and the factorisation fills in to the
//! cube of the sides. *Chained*, as built since: each side as long as the
//! next and turned from it by a whole turn over the number of sides, round
//! the polygon but for the last two, and three corners on the circle:
//! neighbours only, the square of the sides. The work of one solve is
//! found by halving the limit until it no longer solves.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_math::{Portable, Tolerance};
use craft3d_solve::{
    Constraint as C, ConstraintStatus, EntityId, Sketch, Solution, SolveOptions, solve,
};

#[derive(Clone, Copy, PartialEq)]
enum Ties {
    Shared,
    Chained,
    /// Every corner held at its place by x and y (expressions of the
    /// variables in a document), the circle by its radius: what
    /// `sketch.polygon` makes of a polygon held about a written centre.
    Placed,
}

/// A polygon of `n` sides about (3, -2), radius `r`, its first corner on
/// +x, held: the centre by x and y, the radius of the circle through the
/// corners. Entities and constraints in the order `sketch.polygon` makes
/// them: centre, circle, corners, sides, the spoke to the first corner;
/// the regular ties (or the corners' places), the spoke level, the holds.
/// The sketch and the index of its radius constraint.
fn polygon(n: usize, r: f64, ties: Ties) -> (Sketch, usize) {
    let mut s = Sketch::new();
    let (cx, cy) = (3.0, -2.0);
    let center = s.add_point(cx, cy);
    let circle = s.add_circle(center, r);
    let places: Vec<(f64, f64)> = (0..n)
        .map(|k| {
            let a = 2.0 * std::f64::consts::PI * k as f64 / n as f64;
            let (sin, cos) = a.psin_cos();
            (cx + r * cos, cy + r * sin)
        })
        .collect();
    let corners: Vec<EntityId> = places.iter().map(|&(x, y)| s.add_point(x, y)).collect();
    let sides: Vec<EntityId> = (0..n)
        .map(|k| s.add_line(corners[k], corners[(k + 1) % n]))
        .collect();
    let spoke = s.add_line(center, corners[0]);
    let step = 2.0 * std::f64::consts::PI / n as f64;
    match ties {
        Ties::Shared => {
            for &point in &corners {
                s.add_constraint(C::PointOnCircle { point, circle });
            }
            for &side in &sides[1..] {
                s.add_constraint(C::Equal {
                    a: sides[0],
                    b: side,
                });
            }
        }
        Ties::Chained => {
            for k in 0..n - 2 {
                s.add_constraint(C::Equal {
                    a: sides[k],
                    b: sides[k + 1],
                });
                s.add_constraint(C::Angle {
                    a: sides[k],
                    b: sides[k + 1],
                    value: step,
                });
            }
            for &point in &corners[..3] {
                s.add_constraint(C::PointOnCircle { point, circle });
            }
        }
        Ties::Placed => {}
    }
    if ties != Ties::Placed {
        s.add_constraint(C::Horizontal { line: spoke });
    }
    s.add_constraint(C::CoordinateX {
        point: center,
        value: cx,
    });
    s.add_constraint(C::CoordinateY {
        point: center,
        value: cy,
    });
    let radius = s.add_constraint(C::Radius { circle, value: r });
    if ties == Ties::Placed {
        for (&point, &(x, y)) in corners.iter().zip(&places) {
            s.add_constraint(C::CoordinateX { point, value: x });
            s.add_constraint(C::CoordinateY { point, value: y });
        }
    }
    (s, radius)
}

fn options(limit: u64) -> SolveOptions {
    let mut options = SolveOptions::new(Tolerance::default());
    options.work_limit = limit;
    options
}

/// The least work limit (to within a 64th) at which `sketch` solves with
/// every constraint holding, or `None` when the default limit is not
/// enough; and the solution.
fn work(sketch: &Sketch) -> (Option<u64>, Option<Solution>) {
    let solves = |limit: u64| {
        solve(sketch, &options(limit)).ok().filter(|s| {
            s.constraints
                .iter()
                .all(|c| c.status != ConstraintStatus::Conflicting)
        })
    };
    let most = SolveOptions::new(Tolerance::default()).work_limit;
    let Some(solution) = solves(most) else {
        return (None, None);
    };
    let mut high = 1_000_u64;
    while high < most && solves(high).is_none() {
        high = high.saturating_mul(2).min(most);
    }
    let mut low = high / 2;
    for _ in 0..6 {
        let mid = low + (high - low) / 2;
        if solves(mid).is_some() {
            high = mid;
        } else {
            low = mid;
        }
    }
    (Some(high), Some(solution))
}

/// The sketch with the solution's coordinates and the values of a polygon
/// ten times as large: a variable changed after the polygon was drawn.
fn ten_times(solution: &Solution, n: usize, r: f64, ties: Ties) -> Sketch {
    let (larger, _) = polygon(n, 10.0 * r, ties);
    Sketch {
        entities: solution.entities.clone(),
        constraints: larger.constraints,
        splines: larger.splines,
        image_starts: Vec::new(),
    }
}

fn name(ties: Ties) -> &'static str {
    match ties {
        Ties::Shared => "shared",
        Ties::Chained => "chained",
        Ties::Placed => "placed",
    }
}

/// The work of drawing a held polygon of `n` sides and of its radius
/// changed ten times, or `None` for one that does not solve within the
/// default limit.
fn draw_and_follow(n: usize, ties: Ties) -> (Option<u64>, Option<u64>) {
    let r = 10.0;
    let (sketch, _) = polygon(n, r, ties);
    let (draw, solution) = work(&sketch);
    let follow = solution.and_then(|solution| work(&ten_times(&solution, n, r, ties)).0);
    println!(
        "{} ties, {n} sides: draw {draw:?}, radius x10 {follow:?} (work)",
        name(ties)
    );
    (draw, follow)
}

/// What drawing a held polygon and changing its radius ten times costs,
/// by the number of sides, for the record (`--ignored --nocapture`, many
/// minutes in an optimised build for the large tied ones). Measured
/// (2026-12-08, Check 48112090213), in multiply-adds, draw / radius x10:
/// shared ties 100 sides 4.9e6 / 9.9e6, 250 sides 7.5e7 / 1.5e8; chained
/// ties 100 sides 3.0e6 / 6.0e6, 250 sides 4.4e7 / 1.3e8, 500 sides 3.4e8
/// / 1.0e9, 1000 sides 2.7e9 / more than the limit of 5e9. Both grow with
/// the cube of the sides (eight times per doubling), and 1000 sides tied
/// either way draw but do not follow their radius.
#[test]
#[ignore = "a measurement of many minutes; its numbers are in the comment"]
fn the_work_of_a_held_polygon_by_its_sides() {
    // Shared ties past 100 sides, and chained ones at 1000, were measured
    // once (above) and take an hour more; these take a few minutes.
    for (n, ties) in [
        (100, Ties::Shared),
        (250, Ties::Chained),
        (500, Ties::Chained),
        (500, Ties::Placed),
        (1000, Ties::Placed),
    ] {
        draw_and_follow(n, ties);
    }
}

/// A held polygon placed outright, as `sketch.polygon` places one about a
/// written centre, costs the solve the square of its sides (each row is
/// taken against every row before it, though none shares an unknown with
/// another), far below the work limit: measured (2026-12-09, Check
/// 48181878019) 100 sides 41 500 / 83 000, 1000 sides 4.0e6 / 8.1e6,
/// draw / radius ten times, where tied 1000 sides needed more than 5e9 to
/// follow. Held here: 1000 sides follow at under a hundredth of the limit,
/// and at most 150 times what 100 sides cost (the square of ten times the
/// sides, with room for iterations). The polygon tied as a free one is
/// (50 and 100 sides, printed beside it) costs the cube of its sides.
#[test]
fn a_held_polygon_placed_outright_costs_far_below_the_limit() {
    let limit = SolveOptions::new(Tolerance::default()).work_limit;
    let (small_draw, small_follow) = draw_and_follow(100, Ties::Placed);
    let (large_draw, large_follow) = draw_and_follow(1000, Ties::Placed);
    let (Some(small_draw), Some(small_follow), Some(large_draw), Some(large_follow)) =
        (small_draw, small_follow, large_draw, large_follow)
    else {
        panic!("a placed polygon does not solve");
    };
    assert!(large_follow < limit / 100, "1000 sides cost {large_follow}");
    assert!(
        large_draw <= 150 * small_draw.max(1) && large_follow <= 150 * small_follow.max(1),
        "1000 sides cost {large_draw} / {large_follow}, 100 sides {small_draw} / {small_follow}"
    );
    for n in [50, 100] {
        let (draw, follow) = draw_and_follow(n, Ties::Chained);
        assert!(draw.is_some() && follow.is_some(), "{n} sides tied");
    }
}
