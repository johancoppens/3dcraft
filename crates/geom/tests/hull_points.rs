//! `NurbsCurve::hull_points`: points whose hull holds a curve over part
//! of its domain (2026-10-28, the boolean's near boxes of faces).

// Test code: a failure in a helper is a failed test.
#![allow(clippy::unwrap_used, clippy::panic, clippy::indexing_slicing)]

#[path = "hull_points/review.rs"]
mod review;

use craft3d_geom::{NurbsCurve, hull_points_each, hull_points_in, piece_points_over};
use craft3d_math::{Bbox3, Frame, Vec3};

/// A cubic of uneven spans whose last control point is far out.
fn spline(k: f64) -> NurbsCurve {
    NurbsCurve::polynomial(
        3,
        vec![0.0, 0.0, 0.0, 0.0, 0.1, 0.15, 0.6, 1.0, 1.0, 1.0, 1.0],
        vec![
            Vec3::new(0.0, 0.0, 0.0) * k,
            Vec3::new(1.0, 2.0, -1.0) * k,
            Vec3::new(2.0, -1.0, 0.5) * k,
            Vec3::new(3.0, 0.5, 2.0) * k,
            Vec3::new(4.0, 1.0, -0.5) * k,
            Vec3::new(5.0, 0.0, 0.0) * k,
            Vec3::new(1e6, -1e6, 1e6) * k,
        ],
    )
    .unwrap()
}

/// Every sampled point of the curve over `range` within the box of its
/// hull points (to rounding), and the box no larger than `cap` times the
/// sampled one's diagonal.
fn holds(curve: &NurbsCurve, range: (f64, f64), k: f64, cap: f64) {
    let points = curve.hull_points(range).unwrap();
    let held = Bbox3::from_points(points.iter().copied());
    let mut sampled = Bbox3::EMPTY;
    for i in 0..=512 {
        let t = range.0 + (range.1 - range.0) * f64::from(i) / 512.0;
        let p = curve.eval(t);
        assert!(
            held.contains(p, 1e-12 * k),
            "{k} {range:?}: {p:?} outside {held:?}"
        );
        sampled.add(p);
    }
    assert!(
        held.diagonal() <= cap * sampled.diagonal().max(1e-9 * k),
        "{k} {range:?}: {held:?} against {sampled:?}"
    );
}

#[test]
fn the_hull_of_part_of_a_spline_holds_that_part_and_leaves_far_control_points_out() {
    for k in [1e-3, 1.0, 1e6] {
        let c = spline(k);
        // The whole domain: the control points themselves.
        assert_eq!(c.hull_points((0.0, 1.0)).unwrap(), c.control_points());
        for range in [
            (0.0, 0.5),
            (0.05, 0.12),
            (0.12, 0.13),
            (0.3, 0.1),
            (0.2, 0.55),
        ] {
            holds(&c, range, k, 8.0);
        }
        // Past the domain, where `eval` carries the first span on, the
        // curve leaves the hull of the control points (here behind its
        // first one, away from the second), and the hull is theirs and the
        // first piece's carried on (2026-11-26; until then the control
        // points alone for the whole domain and more, which did not hold
        // it, and none for a range past one end).
        let control = Bbox3::from_points(c.control_points().iter().copied());
        assert!(
            (0..=100).any(|i| !control.contains(c.eval(-0.5 * f64::from(i) / 100.0), 1e-3 * k)),
            "{k}: the curve carried on stays within its control points"
        );
        let past = c.hull_points((1.0, -0.5)).unwrap();
        assert_eq!(&past[..c.control_points().len()], c.control_points());
        holds(&c, (1.0, -0.5), k, 8.0);
        holds(&c, (-0.1, 0.5), k, 8.0);
        // Not finite: none.
        assert!(c.hull_points((0.5, f64::NAN)).is_none());
        // One parameter: the point (within rounding).
        let one = c.hull_points((0.3, 0.3)).unwrap();
        assert!(one.iter().all(|p| p.distance(c.eval(0.3)) <= 1e-12 * k));
    }
}

#[test]
fn the_hull_of_part_of_a_rational_circle_holds_that_part() {
    for k in [1e-3, 1.0, 1e6] {
        let frame = Frame::WORLD.at(Vec3::new(1.0, -2.0, 3.0) * k).unwrap();
        let c = NurbsCurve::circle(&frame, 2.0 * k).unwrap();
        let (d0, d1) = c.domain();
        for (a, b) in [(0.0, 0.1), (0.13, 0.42), (0.5, 0.97), (0.01, 0.02)] {
            let range = (d0 + (d1 - d0) * a, d0 + (d1 - d0) * b);
            holds(&c, range, k, 4.0);
        }
    }
}

/// A number in `[0, 1)` from `seed`, which it moves on (a fixed sequence).
fn next(seed: &mut u64) -> f64 {
    *seed = seed
        .wrapping_mul(6_364_136_223_846_793_005)
        .wrapping_add(1_442_695_040_888_963_407);
    (*seed >> 11) as f64 / (1u64 << 53) as f64
}

/// A spline of `degree` made from `seed`: clamped at each end or not, its
/// inner knots of every multiplicity up to the degree plus one (where the
/// curve may jump), evenly or unevenly spaced, rational or not.
fn random_spline(degree: usize, seed: &mut u64, k: f64) -> NurbsCurve {
    let mut knots = Vec::new();
    let mut at = 0.0;
    let first = if next(seed) < 0.6 {
        degree + 1
    } else {
        1 + (next(seed) * degree as f64) as usize
    };
    knots.extend(std::iter::repeat_n(at, first));
    let inner = 1 + (next(seed) * 9.0) as usize;
    for _ in 0..inner {
        at += if next(seed) < 0.5 {
            1.0
        } else {
            0.01 + next(seed)
        };
        let most = if next(seed) < 0.1 { degree + 1 } else { degree };
        let times = 1 + (next(seed) * most as f64) as usize;
        knots.extend(std::iter::repeat_n(at, times.min(most)));
    }
    at += 0.5 + next(seed);
    let last = if next(seed) < 0.6 {
        degree + 1
    } else {
        1 + (next(seed) * degree as f64) as usize
    };
    knots.extend(std::iter::repeat_n(at, last));
    // Enough knots for a domain that is not empty.
    while knots.len() < 2 * degree + 2 {
        at += 1.0;
        knots.push(at);
    }
    let count = knots.len() - degree - 1;
    let ctrl: Vec<Vec3> = (0..count)
        .map(|_| Vec3::new(next(seed) - 0.5, next(seed) - 0.5, next(seed) - 0.5) * k)
        .collect();
    let rational = next(seed) < 0.5;
    let weights: Vec<f64> = (0..count)
        .map(|_| {
            if rational {
                0.3 + 2.7 * next(seed)
            } else {
                1.0
            }
        })
        .collect();
    NurbsCurve::new(degree, knots, ctrl, weights).unwrap()
}

/// The Bézier piece of one span made from that span alone
/// (`NurbsCurve::bezier_piece`) is the piece the decomposition of the whole
/// curve gives for it (`bezier_pieces`), to rounding: on 1500 splines of
/// degrees 1 to 5, rational and not, clamped and not, with inner knots of
/// every multiplicity, at three scales; and `span_at` finds each span from
/// a parameter inside it, the first before the domain and the last past
/// it.
#[test]
fn the_piece_of_one_span_is_the_piece_the_whole_curves_decomposition_gives() {
    let mut seed = 0x5eed_u64;
    let mut made = 0;
    for case in 0..1500 {
        let degree = 1 + case % 5;
        let k = [1e-3, 1.0, 1e6][case % 3];
        let curve = match std::panic::catch_unwind(move || {
            let mut s = seed;
            (random_spline(degree, &mut s, k), s)
        }) {
            Ok((curve, moved)) => {
                seed = moved;
                curve
            }
            // Knots that leave no domain: another.
            Err(_) => {
                seed = seed.wrapping_add(0x9e37_79b9_7f4a_7c15);
                continue;
            }
        };
        let whole = curve.bezier_pieces();
        let knots = curve.knots();
        let (d0, d1) = curve.domain();
        let spans: Vec<usize> = (degree..curve.control_points().len())
            .filter(|i| knots[i + 1] > knots[*i] && knots[*i] >= d0 && knots[i + 1] <= d1)
            .collect();
        assert_eq!(spans.len(), whole.len(), "case {case}");
        assert!(!spans.is_empty(), "case {case}");
        for (span, ((lo, hi), points)) in spans.iter().zip(&whole) {
            let ((a, b), one) = curve.bezier_piece(*span).unwrap();
            assert_eq!((a, b), (*lo, *hi), "case {case} span {span}");
            assert_eq!(one.len(), points.len());
            for ((p, w), (q, x)) in one.iter().zip(points) {
                assert!(
                    p.distance(*q) <= 1e-9 * k && (w - x).abs() <= 1e-9 * x,
                    "case {case} span {span}: {p:?} {w} against {q:?} {x}"
                );
            }
            assert_eq!(curve.span_at(0.5 * (lo + hi)), *span, "case {case}");
            assert_eq!(curve.span_at(*lo), *span, "case {case}");
            made += 1;
        }
        assert_eq!(curve.span_at(d0 - 1.0), spans[0], "case {case}");
        assert_eq!(curve.span_at(d1), *spans.last().unwrap(), "case {case}");
        assert_eq!(
            curve.span_at(d1 + 1.0),
            *spans.last().unwrap(),
            "case {case}"
        );
        // A span of no width, and one that is not the curve's, have none.
        for i in 0..knots.len() {
            if !spans.contains(&i) {
                assert!(curve.bezier_piece(i).is_none(), "case {case} span {i}");
            }
        }
    }
    assert!(made > 5000, "{made}");
}

/// A piece cut to a range inside its span gives the points `hull_points_in`
/// gives, bit for bit; cut to a range that runs past the span, points whose
/// box holds the curve continued there, which is the curve past the ends of
/// its domain (as `eval` continues it).
#[test]
fn a_piece_cut_past_its_span_holds_the_curve_continued() {
    let mut seed = 0xc0ffee_u64;
    for case in 0..200 {
        let degree = 1 + case % 5;
        let k = [1e-3, 1.0, 1e6][case % 3];
        // Clamped, so that the first and the last span are the domain's.
        let mut knots = vec![0.0; degree + 1];
        let inner = 1 + case % 4;
        for i in 0..inner {
            knots.push((i + 1) as f64);
        }
        knots.extend(std::iter::repeat_n((inner + 1) as f64, degree + 1));
        let count = knots.len() - degree - 1;
        let ctrl: Vec<Vec3> = (0..count)
            .map(|_| Vec3::new(next(&mut seed), next(&mut seed), next(&mut seed)) * k)
            .collect();
        let weights: Vec<f64> = (0..count)
            .map(|_| {
                if case % 2 == 0 {
                    1.0
                } else {
                    0.8 + 0.4 * next(&mut seed)
                }
            })
            .collect();
        let curve = NurbsCurve::new(degree, knots, ctrl, weights).unwrap();
        let (d0, d1) = curve.domain();
        let first = curve.bezier_piece(curve.span_at(d0)).unwrap();
        let last = curve.bezier_piece(curve.span_at(d1)).unwrap();
        let inside = (d0 + 0.2, d0 + 0.7);
        assert_eq!(
            piece_points_over(&first, inside),
            hull_points_in(std::slice::from_ref(&first), inside),
            "case {case}"
        );
        for (piece, range) in [
            (&first, (d0 - 0.25, d0 + 0.5)),
            (&first, (d0 - 1e-9, d0 + 1.0)),
            (&last, (d1 - 0.5, d1 + 0.25)),
            (&last, (d1 - 1.0, d1 + 1e-9)),
        ] {
            let Some(points) = piece_points_over(piece, range) else {
                // A rational piece continued to where a weight is not
                // positive has no hull: never for a polynomial one.
                assert!(case % 2 == 1, "case {case} {range:?}");
                continue;
            };
            let held = Bbox3::from_points(points.iter().copied());
            for i in 0..=64 {
                let t = range.0 + (range.1 - range.0) * f64::from(i) / 64.0;
                let p = curve.eval(t);
                assert!(
                    held.contains(p, 1e-9 * k),
                    "case {case} {range:?}: {p:?} outside {held:?}"
                );
            }
        }
        // Empty or backward ranges, and one that starts past the span.
        assert!(piece_points_over(&first, (d0 + 0.5, d0 + 0.2)).is_none());
        assert!(piece_points_over(&first, (d0 + 1.0, d0 + 2.0)).is_none());
        assert!(piece_points_over(&first, (f64::NAN, d0 + 0.5)).is_none());
    }
}

/// A spline carried on past its domain (2026-11-26): on 1500 splines of
/// degrees 1 to 5, rational and not, clamped and not, at three scales, at
/// the origin and far from it, over ranges that run past the start, past
/// the end, past both and wholly before or past the domain, by a billionth
/// to two widths of the end span, every point `eval` gives lies in the box
/// of the control points and `continued_hull` (no margin: the hull is
/// padded for rounding), and the speed `derivatives` gives within
/// `continued_derivative_bounds` where the range leaves the domain (with
/// the control polygon's bound over the domain). The hull is missing only
/// where nothing is known: past the end of a domain that ends on a knot
/// span of no width, and a rational piece whose weights do not come out
/// positive. Within the domain both are empty and zero.
#[test]
fn a_spline_carried_on_past_its_domain_lies_in_the_hull_of_its_pieces_and_moves_within_their_bound()
{
    let mut seed = 0xca77_1ed0_u64;
    let (mut held, mut unknown, mut bounded) = (0_usize, 0_usize, 0_usize);
    for case in 0..1500 {
        let degree = 1 + case % 5;
        let k = [1e-3, 1.0, 1e6][case % 3];
        let made = match std::panic::catch_unwind(move || {
            let mut s = seed;
            (random_spline(degree, &mut s, k), s)
        }) {
            Ok((curve, moved)) => {
                seed = moved;
                curve
            }
            // Knots that leave no domain: another.
            Err(_) => {
                seed = seed.wrapping_add(0x9e37_79b9_7f4a_7c15);
                continue;
            }
        };
        // Every other one far from the origin.
        let shift = if case % 2 == 0 {
            Vec3::ZERO
        } else {
            Vec3::new(3.0, -7.0, 11.0) * (1e3 * k)
        };
        let curve = NurbsCurve::new(
            degree,
            made.knots().to_vec(),
            made.control_points().iter().map(|&p| p + shift).collect(),
            made.weights().to_vec(),
        )
        .unwrap();
        let (d0, d1) = curve.domain();
        let knots = curve.knots();
        let first = curve.span_at(d0);
        let start_width = knots[first + 1] - knots[first];
        let count = curve.control_points().len();
        let end_width = knots[count] - knots[count - 1];
        let rational = curve.weights().iter().any(|&w| w != 1.0);
        // Within the domain: nothing to add.
        assert!(!curve.runs_past_domain((d0, d1)), "case {case}");
        assert_eq!(curve.continued_hull((d0, d1)), Some(Vec::new()));
        assert_eq!(
            curve.continued_derivative_bounds((d0, d1)),
            Some((0.0, 0.0))
        );
        let polygon = Bbox3::from_points(curve.control_points().iter().copied());
        let s = [1e-9, 0.3, 1.0, 2.0][case % 4];
        let (before, after) = (d0 - s * start_width, d1 + s * end_width.max(start_width));
        let middle = 0.5 * (d0 + d1);
        for range in [
            (before, middle),
            (middle, after),
            (before, after),
            (before, d0 - 0.5 * s * start_width),
            (d1 + 0.5 * s * end_width.max(start_width), after),
        ] {
            assert!(curve.runs_past_domain(range), "case {case} {range:?}");
            let past_end = range.1 > d1;
            let Some(hull) = curve.continued_hull(range) else {
                assert!(
                    rational || (past_end && end_width <= 0.0),
                    "case {case} {range:?}: no hull of a polynomial spline"
                );
                unknown += 1;
                continue;
            };
            held += 1;
            let mut boxed = polygon;
            for &p in &hull {
                boxed.add(p);
            }
            let speed = curve.continued_derivative_bounds(range);
            bounded += usize::from(speed.is_some());
            for i in 0..=256 {
                let t = range.0 + (range.1 - range.0) * f64::from(i) / 256.0;
                let p = curve.eval(t);
                assert!(
                    boxed.contains(p, 0.0),
                    "case {case} degree {degree} {range:?} at {t}: {p:?} outside {boxed:?}"
                );
                if let Some((fastest, _)) = speed
                    && !(d0..=d1).contains(&t)
                {
                    let moving = curve.derivatives(t).1.length();
                    assert!(
                        moving <= fastest * (1.0 + 1e-9),
                        "case {case} degree {degree} {range:?} at {t}: {moving} > {fastest}"
                    );
                }
            }
        }
    }
    println!("carried on: {held} held, {unknown} unknown, {bounded} with a speed bound");
    assert!(held > 4000, "{held} held");
    assert!(bounded > 3000, "{bounded} bounded");
}

/// The control points `eval` blends over a range inside the domain, uncut
/// (`NurbsCurve::points_over`, 2026-12-01: the first test of two curves in
/// `certify`, before any Bézier piece is made): on 1500 splines of degrees
/// 1 to 5, rational and not, clamped and not, with inner knots of every
/// multiplicity up to the degree plus one (where the curve jumps), at
/// three scales, over ranges inside the domain, the whole domain, and
/// ranges that end on a knot from either side, every point `eval` gives
/// (at 129 places and at each knot inside) lies in their box, and where a
/// range starts on a knot at which the curve jumps, the point it comes
/// from too (the last of the span that ends there, which the hull of the
/// range's Bézier pieces takes in). Past the domain, or for a range that
/// is not a number, none.
#[test]
fn the_control_points_eval_blends_over_a_range_hold_it() {
    let mut seed = 0x0b1e_2026_1201_u64;
    let mut ranges = 0_usize;
    for case in 0..1500 {
        let degree = 1 + case % 5;
        let k = [1e-3, 1.0, 1e6][case % 3];
        let curve = match std::panic::catch_unwind(move || {
            let mut s = seed;
            (random_spline(degree, &mut s, k), s)
        }) {
            Ok((curve, moved)) => {
                seed = moved;
                curve
            }
            // Knots that leave no domain: another.
            Err(_) => {
                seed = seed.wrapping_add(0x9e37_79b9_7f4a_7c15);
                continue;
            }
        };
        let (d0, d1) = curve.domain();
        let inner: Vec<f64> = curve
            .knots()
            .iter()
            .copied()
            .filter(|u| *u > d0 && *u < d1)
            .collect();
        let mut tried = vec![
            (d0, d1),
            (d0 + 0.3 * (d1 - d0), d0 + 0.6 * (d1 - d0)),
            (d0 + 0.01 * (d1 - d0), d0 + 0.02 * (d1 - d0)),
        ];
        for &u in &inner {
            tried.push((d0, u));
            tried.push((u, d1));
            tried.push((0.5 * (d0 + u), u));
        }
        for (lo, hi) in tried {
            let points = curve.points_over((lo, hi)).unwrap();
            let held = Bbox3::from_points(points.iter().copied());
            let knots_inside = inner.iter().copied().filter(|u| *u >= lo && *u <= hi);
            let places = (0..=128)
                .map(|i| lo + (hi - lo) * f64::from(i) / 128.0)
                .chain(knots_inside);
            for t in places {
                let p = curve.eval(t);
                assert!(
                    held.contains(p, 1e-12 * k),
                    "case {case} degree {degree} {lo}..{hi} at {t}: {p:?} outside {held:?}"
                );
            }
            // Where the range starts on a knot inside, the point the curve
            // comes from (just before it: within rounding of it).
            if inner.contains(&lo) {
                let from = curve.eval(lo.next_down());
                assert!(
                    held.contains(from, 1e-9 * k),
                    "case {case} degree {degree} {lo}..{hi}: from {from:?} outside {held:?}"
                );
            }
            ranges += 1;
        }
        assert!(curve.points_over((d0 - 0.1, d1)).is_none(), "case {case}");
        assert!(curve.points_over((d0, d1 + 0.1)).is_none(), "case {case}");
        assert!(curve.points_over((d0, f64::NAN)).is_none(), "case {case}");
        assert!(
            curve.points_over((f64::NEG_INFINITY, d1)).is_none(),
            "case {case}"
        );
    }
    println!("{ranges} ranges");
    assert!(ranges > 3000, "{ranges} ranges");
    // A spline of degree 1 that jumps at 1, from (1, 0, 0) to (1, 1, 0):
    // `eval(1)` is the point after the jump, of the span after the knot,
    // whose points a range that ends there takes in (the near look's own
    // hull of the spans a stretch crossed, until 2026-11-29, left them
    // out). Short of the knot, the first span's alone. From the knot on,
    // the point the curve comes from too, which the hull of the range's
    // Bézier pieces holds (they take in the piece that ends there).
    let jumps = NurbsCurve::polynomial(
        1,
        vec![0.0, 0.0, 1.0, 1.0, 2.0, 2.0],
        vec![
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(2.0, 1.0, 0.0),
        ],
    )
    .unwrap();
    assert_eq!(jumps.eval(1.0), Vec3::new(1.0, 1.0, 0.0));
    assert_eq!(
        jumps.points_over((0.0, 1.0)).unwrap(),
        jumps.control_points()
    );
    assert_eq!(
        jumps.points_over((0.0, 0.5)).unwrap(),
        &jumps.control_points()[..2]
    );
    assert_eq!(
        jumps.points_over((1.0, 2.0)).unwrap(),
        &jumps.control_points()[1..]
    );
    assert_eq!(
        jumps.points_over((1.5, 2.0)).unwrap(),
        &jumps.control_points()[2..]
    );
}

/// `hull_points_each` gives `hull_points_in`'s points one by one, bit for
/// bit and in the same order, and none where it gives none (2026-12-01: the
/// near look's bound reads the farthest of them with no list made): on
/// 1500 splines of degrees 1 to 5, rational and not, clamped and not, with
/// inner knots of every multiplicity up to the degree plus one, at three
/// scales, over ranges inside one piece, across knots, from and to each
/// knot, the whole domain, past either end, one parameter, backwards and
/// not a number.
#[test]
fn the_hull_points_given_one_by_one_are_the_hull_points() {
    let mut seed = 0x0e4c_2026_1201_u64;
    let (mut ranges, mut none) = (0_usize, 0_usize);
    for case in 0..1500 {
        // Every seventh of degree 9 to 12: pieces longer than the short
        // arrays on the stack.
        let degree = if case % 7 == 0 {
            9 + case % 4
        } else {
            1 + case % 5
        };
        let k = [1e-3, 1.0, 1e6][case % 3];
        let curve = match std::panic::catch_unwind(move || {
            let mut s = seed;
            (random_spline(degree, &mut s, k), s)
        }) {
            Ok((curve, moved)) => {
                seed = moved;
                curve
            }
            // Knots that leave no domain: another.
            Err(_) => {
                seed = seed.wrapping_add(0x9e37_79b9_7f4a_7c15);
                continue;
            }
        };
        let pieces = curve.bezier_pieces();
        let (d0, d1) = curve.domain();
        let w = d1 - d0;
        let mut tried = vec![
            (d0, d1),
            (d0 + 0.3 * w, d0 + 0.6 * w),
            (d0 + 0.01 * w, d0 + 0.02 * w),
            (d0 - 0.5 * w, d0 + 0.5 * w),
            (d0 + 0.5 * w, d1 + 0.5 * w),
            (d0 + 0.6 * w, d0 + 0.2 * w),
            (d0 + 0.4 * w, d0 + 0.4 * w),
            (d1 + 1.0, d1 + 2.0),
            (d0, f64::NAN),
            (f64::NEG_INFINITY, d1),
        ];
        for &u in curve.knots() {
            tried.push((d0, u));
            tried.push((u, d1));
        }
        for range in tried {
            let collected = hull_points_in(&pieces, range);
            let mut given = Vec::new();
            let count = hull_points_each(&pieces, range, |p| given.push(p));
            let bits = |p: &Vec3| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
            match collected {
                Some(points) => {
                    assert_eq!(count, Some(points.len()), "case {case} {range:?}");
                    let (a, b): (Vec<_>, Vec<_>) = (
                        points.iter().map(bits).collect(),
                        given.iter().map(bits).collect(),
                    );
                    assert_eq!(a, b, "case {case} {range:?}");
                }
                None => {
                    assert_eq!(count, None, "case {case} {range:?}");
                    none += 1;
                }
            }
            ranges += 1;
        }
    }
    println!("{ranges} ranges, {none} with no points");
    assert!(ranges > 15000 && none > 1000, "{ranges} {none}");
}
