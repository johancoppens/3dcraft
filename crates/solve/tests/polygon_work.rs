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
}

/// A polygon of `n` sides about (3, -2), radius `r`, its first corner on
/// +x, held: the centre by x and y, the radius of the circle through the
/// corners. Entities and constraints in the order `sketch.polygon` makes
/// them: centre, circle, corners, sides, the spoke to the first corner;
/// the regular ties, the spoke level, the holds.
fn polygon(n: usize, r: f64, ties: Ties) -> (Sketch, usize) {
    let mut s = Sketch::new();
    let (cx, cy) = (3.0, -2.0);
    let center = s.add_point(cx, cy);
    let circle = s.add_circle(center, r);
    let corners: Vec<EntityId> = (0..n)
        .map(|k| {
            let a = 2.0 * std::f64::consts::PI * k as f64 / n as f64;
            let (sin, cos) = a.psin_cos();
            s.add_point(cx + r * cos, cy + r * sin)
        })
        .collect();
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
    }
    s.add_constraint(C::Horizontal { line: spoke });
    s.add_constraint(C::CoordinateX {
        point: center,
        value: cx,
    });
    s.add_constraint(C::CoordinateY {
        point: center,
        value: cy,
    });
    let radius = s.add_constraint(C::Radius { circle, value: r });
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

/// The sketch with the solution's coordinates and the radius held at ten
/// times its value: a variable changed after the polygon was drawn.
fn ten_times(sketch: &Sketch, solution: &Solution, radius: usize, r: f64) -> Sketch {
    let mut next = Sketch {
        entities: solution.entities.clone(),
        constraints: sketch.constraints.clone(),
        splines: sketch.splines.clone(),
        image_starts: Vec::new(),
    };
    next.constraints[radius] = match next.constraints[radius] {
        C::Radius { circle, .. } => C::Radius {
            circle,
            value: 10.0 * r,
        },
        other => other,
    };
    next
}

/// What drawing a held polygon and changing its radius ten times costs,
/// by the number of sides: printed for the record, and the chained ties
/// held to solve both at every count up to 1000 within the default limit,
/// at a cost that grows no faster than the square of the sides (between
/// 250 and 1000, at most 16 times, with room for the iterations).
#[test]
fn a_held_polygon_of_many_sides_draws_and_follows_its_radius() {
    let r = 10.0;
    let mut chained = Vec::new();
    for n in [100, 250, 500, 1000] {
        for ties in [Ties::Shared, Ties::Chained] {
            // The shared ties at 500 and more take minutes to measure.
            if ties == Ties::Shared && n > 250 {
                continue;
            }
            let (sketch, radius) = polygon(n, r, ties);
            let (draw, solution) = work(&sketch);
            let follow = solution
                .as_ref()
                .map(|solution| work(&ten_times(&sketch, solution, radius, r)).0);
            let name = match ties {
                Ties::Shared => "shared",
                Ties::Chained => "chained",
            };
            println!("{name} ties, {n} sides: draw {draw:?}, radius x10 {follow:?} (work)");
            if ties == Ties::Chained {
                let draw = draw.unwrap_or_else(|| panic!("{n} sides do not draw"));
                let follow = follow
                    .flatten()
                    .unwrap_or_else(|| panic!("{n} sides do not follow their radius"));
                chained.push((n, draw.max(follow)));
            }
        }
    }
    let at = |n: usize| chained.iter().find(|(m, _)| *m == n).map(|(_, w)| *w);
    let (Some(small), Some(large)) = (at(250), at(1000)) else {
        panic!("not measured: {chained:?}");
    };
    assert!(
        large <= 32 * small,
        "1000 sides cost {large}, 250 sides {small}: more than the square of the sides"
    );
}
