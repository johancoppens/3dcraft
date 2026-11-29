//! The unit tests of [`super`]: the nearest point of a curve's piece.
//! Those of the search by pieces moved here with it from the boolean's
//! `outline.rs` (consolidation of 2026-11-28, item 6), by name; those on
//! the hyperbola a boolean cuts from a cone stay there (they need the
//! boolean to make their curve).

use super::*;
use crate::{Circle, Line};
use craft3d_math::Frame;
use std::f64::consts::{PI, TAU};

const SCALES: [f64; 3] = [1e-3, 1.0, 1e6];

fn tilted() -> Frame {
    Frame::new(
        Vec3::new(3.0, -1.0, 2.0),
        Vec3::new(0.2, -0.5, 1.0),
        Vec3::new(1.0, 0.3, 0.0),
    )
    .unwrap()
}

/// The least distance from `p` to 20 001 samples of the piece.
fn brute(curve: &Curve3, range: (f64, f64), p: Vec3) -> f64 {
    (0..=20_000)
        .map(|k| range.0 + (range.1 - range.0) * f64::from(k) / 20_000.0)
        .map(|t| curve.eval(t).distance(p))
        .fold(f64::INFINITY, f64::min)
}

/// What the search by pieces resolves over `range` where the distance
/// is next to nothing: [`SPLINE_FLOOR`] of the size of the control
/// points of that part of the curve.
fn floor_of(spline: &NurbsCurve, range: (f64, f64)) -> f64 {
    let hull = spline
        .hull_points(range)
        .unwrap_or_else(|| spline.control_points().to_vec());
    let (low, high) = Bbox3::from_points(hull).corners().unwrap();
    SPLINE_FLOOR * low.distance(high)
}

/// [`nearest_by_pieces`] as the tests ask it, without what it did.
fn by_pieces(
    curve: &NurbsCurve,
    range: (f64, f64),
    p: Vec3,
    distance: &dyn Fn(f64) -> f64,
    best: (f64, f64),
) -> Option<(f64, f64)> {
    nearest_by_pieces(curve, range, p, distance, best, &mut Searched::default())
}

/// A step of a seeded generator, in 0 to 1.
fn drawn(seed: &mut u64) -> f64 {
    *seed = seed
        .wrapping_mul(6364136223846793005)
        .wrapping_add(1442695040888963407);
    (*seed >> 11) as f64 / (1u64 << 53) as f64
}

/// A point of the cube of side 1 about the origin.
fn drawn_point(seed: &mut u64) -> Vec3 {
    Vec3::new(drawn(seed) - 0.5, drawn(seed) - 0.5, drawn(seed) - 0.5)
}

/// A clamped rational spline over 0 to 1 drawn from `seed`: degree 2
/// to 5, up to eight spans (a knot repeated now and then), its
/// weights over `decades`, its control points in a box of 10, three
/// of them within a thousandth of one place when `bunched`, so that
/// the parameter crawls there.
fn drawn_spline(seed: &mut u64, decades: f64, bunched: bool) -> NurbsCurve {
    for _ in 0..200 {
        let degree = 2 + (drawn(seed) * 4.0) as usize;
        let count = degree + 1 + (drawn(seed) * 8.0) as usize;
        let mut inner: Vec<f64> = (0..count - degree - 1)
            .map(|_| 0.02 + 0.96 * drawn(seed))
            .collect();
        inner.sort_by(f64::total_cmp);
        for k in 1..inner.len() {
            if drawn(seed) < 0.15 {
                inner[k] = inner[k - 1];
            }
        }
        let mut knots = vec![0.0; degree + 1];
        knots.extend(inner);
        knots.extend(std::iter::repeat_n(1.0, degree + 1));
        let mut ctrl: Vec<Vec3> = (0..count).map(|_| drawn_point(seed) * 10.0).collect();
        if bunched && count >= 5 {
            let at = 1 + (drawn(seed) * (count - 4) as f64) as usize;
            for k in 1..3 {
                ctrl[at + k] = ctrl[at] + drawn_point(seed) * 2e-3;
            }
        }
        let weights: Vec<f64> = (0..count)
            .map(|_| 10f64.ppowf(decades * (drawn(seed) - 0.5)))
            .collect();
        if let Ok(curve) = NurbsCurve::new(degree, knots, ctrl, weights) {
            return curve;
        }
    }
    panic!("no drawn spline was accepted");
}

/// The search by pieces rests on one thing: a piece is no nearer to a
/// point than the box of its control points, each divided by its
/// weight. Held on splines other than the hyperbola the repair was
/// made on (the review of 2026-11-21): rational ones whose weights
/// range over up to eight decades, some with control points bunched
/// so that the parameter crawls, cut unevenly as the first and last
/// piece of a range are. And the nearest point they give is as near
/// as any of 20 001 samples to within what the search resolves, by
/// the pieces alone and by `nearest_in` (on those with weights over
/// eight decades too, since the floor of the search by pieces is the
/// curve's own: 2026-11-21).
#[test]
fn a_piece_of_any_rational_spline_is_no_nearer_than_its_box() {
    let mut seed = 2026_u64;
    for round in 0..60_usize {
        let decades = [0.0, 2.0, 4.0, 8.0][round % 4];
        let spline = drawn_spline(&mut seed, decades, round % 3 == 0);
        let curve = Curve3::Nurbs(spline.clone());
        let what = format!("round {round}, weights over {decades} decades");
        for ((lo, hi), net) in spline.bezier_pieces() {
            let net: Vec<Weighted> = net.into_iter().map(|(q, w)| (q * w, w)).collect();
            let mut stack = vec![(lo, hi, net, 0_usize)];
            while let Some((lo, hi, net, depth)) = stack.pop() {
                let p = drawn_point(&mut seed) * 14.0;
                let piece = SplinePiece::new(lo, hi, net.clone(), p).unwrap();
                let samples: Vec<Vec3> = (0..=40)
                    .map(|k| curve.eval(lo + (hi - lo) * f64::from(k) / 40.0))
                    .collect();
                for q in &samples {
                    assert!(
                        piece.bound <= q.distance(p) + 1e-9,
                        "{what}, ({lo}, {hi}): the box is {} away, a point of the piece {}",
                        piece.bound,
                        q.distance(p)
                    );
                    assert!(q.distance(samples[20]) <= piece.size + 1e-9, "{what}");
                }
                if depth < 3 {
                    let (left, right) = split_net(&net, 0.37);
                    let tm = lo + (hi - lo) * 0.37;
                    stack.push((lo, tm, left, depth + 1));
                    stack.push((tm, hi, right, depth + 1));
                }
            }
        }
        for query in 0..8_usize {
            let t0 = if query % 3 == 0 {
                0.0
            } else {
                drawn(&mut seed) * 0.8
            };
            let t1 = if query % 3 == 0 {
                1.0
            } else {
                t0 + 0.01 + drawn(&mut seed) * (0.99 - t0)
            };
            let range = (t0, t1);
            let on = query % 2 == 0;
            let p = if on {
                curve.eval(t0 + drawn(&mut seed) * (t1 - t0))
            } else {
                drawn_point(&mut seed) * 14.0
            };
            let least = brute(&curve, range, p);
            let distance = |t: f64| curve.eval(t).distance(p);
            let ends = (distance(t0), distance(t1));
            let first = if ends.0 <= ends.1 {
                (ends.0, t0)
            } else {
                (ends.1, t1)
            };
            let (d, t) = by_pieces(&spline, range, p, &distance, first).unwrap();
            assert!(t >= t0 && t <= t1, "{what}: {t} outside {range:?}");
            assert!(
                d <= least * 1.0011 + 2.0 * floor_of(&spline, range) + 1e-12,
                "{what}, query {query}: the pieces give {d}, a sample {least}"
            );
            let (t, d) = curve.nearest_in(range, p).unwrap();
            assert!(t >= t0 && t <= t1, "{what}: {t} outside {range:?}");
            assert!(
                d <= least * 1.001 + 1e-9,
                "{what}, query {query}: {d}, a sample {least}"
            );
            if on {
                assert!(
                    d <= 1e-9,
                    "{what}, query {query}: a point of the curve, {d} away"
                );
            }
        }
    }
}

/// Past [`SPLINE_PIECES`] the nearest point is not found, and is not
/// guessed. Turns of a circle as one spline, asked from the centre,
/// are the dearest search there is, all of the curve at one distance:
/// 16 380 pieces a turn (measured by the review of 2026-11-21, Check
/// 44948558534). Four turns are answered; twenty are not, and the
/// answer is `None`, not the nearest sample so far. On the curve and
/// beside it the twenty turns are answered like any other. Until this
/// test nothing held the cap or what is said past it (with the cap
/// taken away, or with a sample answered past it, every test passed).
#[test]
fn a_search_that_runs_out_of_pieces_says_so() {
    let frame = tilted();
    let coil = |turns: usize| {
        let s = std::f64::consts::FRAC_1_SQRT_2;
        let square = [
            (1.0, 0.0),
            (1.0, 1.0),
            (0.0, 1.0),
            (-1.0, 1.0),
            (-1.0, 0.0),
            (-1.0, -1.0),
            (0.0, -1.0),
            (1.0, -1.0),
        ];
        let (mut ctrl, mut weights) = (Vec::new(), Vec::new());
        let mut knots = vec![0.0, 0.0, 0.0];
        for turn in 0..turns {
            for (k, &(x, y)) in square.iter().enumerate() {
                ctrl.push(frame.point(2.0 * x, 2.0 * y, 0.0));
                weights.push(if k % 2 == 0 { 1.0 } else { s });
                if k % 2 == 1 {
                    let at = turn as f64 + (k as f64 + 1.0) / 8.0;
                    knots.extend([at, at]);
                }
            }
        }
        ctrl.push(frame.point(2.0, 0.0, 0.0));
        weights.push(1.0);
        knots.push(turns as f64);
        Curve3::Nurbs(NurbsCurve::new(2, knots, ctrl, weights).unwrap())
    };
    let (t, d) = coil(4).nearest_in((0.0, 4.0), frame.origin()).unwrap();
    assert!((0.0..=4.0).contains(&t), "{t}");
    assert!((d - 2.0).abs() <= 1e-9, "{d}");
    let long = coil(20);
    assert_eq!(long.nearest_in((0.0, 20.0), frame.origin()), None);
    let (_, d) = long.nearest_in((0.0, 20.0), long.eval(18.3)).unwrap();
    assert!(d <= 1e-9, "{d}");
    let (t, d) = long
        .nearest_in((0.0, 20.0), frame.point(2.2, 0.3, 0.1))
        .unwrap();
    assert!((0.0..=20.0).contains(&t), "{t}");
    assert!((d - 0.2419889987792672).abs() <= 1e-9, "{d}");
}

/// Found by the review of 2026-11-21: the search by pieces stopped
/// halving a piece whose box was no wider than a floor that
/// `nearest_on_spline` handed it as 1e-9 of the curve's length *by its
/// speed bound*. Where that bound is far above the curve's true speed
/// (a rational spline whose weights lie far apart: the bound grows
/// with their ratio), that floor was far wider than any tolerance, the
/// search answered with the middle of a box that wide, and Newton's
/// method did not always finish from there: a point of a curve was
/// answered as 2.3 away from it. Measured on the build server (Check
/// 44949983905), points of drawn splines not found on their curve to
/// 1e-9: 83 of 600 with weights over eight decades, 23 of 600 over
/// six, none of 1800 over four, two and none (and before the search
/// by pieces 287, 277, 236, 158 and 13 of 600: what the repair of
/// 2026-11-21 mended). `section::edge_cuts` refuses such a place in a
/// bug's words; the other askers of `nearest` take the answer. The
/// floor is now the curve's own ([`SPLINE_FLOOR`] of the box of the
/// range's control points): every point of such a curve is found on
/// it. And a floor there is: without one the same points are found
/// too, by searches of up to 11 203 pieces where none here looks at
/// more than 58 (measured there).
#[test]
fn the_nearest_point_of_a_spline_with_weights_far_apart_is_the_nearest() {
    let mut seed = 77_u64;
    let mut wrong = Vec::new();
    let mut most = 0_usize;
    for round in 0..100_usize {
        let curve = Curve3::Nurbs(drawn_spline(&mut seed, 8.0, round % 3 == 0));
        for _ in 0..6 {
            let at = drawn(&mut seed);
            let (found, searched) =
                curve.nearest_in_searched((0.0, 1.0), curve.eval(at), Search::Both);
            most = most.max(searched.looked);
            match found {
                Some((_, d)) if d <= 1e-9 => {}
                found => wrong.push(format!("round {round}: the point at {at}: {found:?}")),
            }
        }
    }
    assert!(
        wrong.is_empty(),
        "{} of 600:\n{}",
        wrong.len(),
        wrong.join("\n")
    );
    assert!(most > 0 && most <= 120, "a search looked at {most} pieces");
}

/// The search by pieces asks every piece for positive weights
/// (`SplinePiece::new`), and a curve's own are. The one way to a
/// weight that is not is a range that goes on past the curve's domain:
/// the arc below, with a middle weight of 3, has the weight
/// `1 + 4 s (1 - s)` at the share `s` of its span, which is nothing at
/// `s = -0.207` and negative beyond. Continued to -0.1 the search
/// answers, as near as any sample; continued to -0.5 no box of control
/// points holds the piece, and it says so and does not guess. (With
/// the check taken away it answered there too.)
#[test]
fn a_range_continued_to_where_a_weight_is_not_positive_is_not_searched_by_pieces() {
    let frame = tilted();
    let spline = NurbsCurve::new(
        2,
        vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        vec![
            frame.point(1.0, 0.0, 0.0),
            frame.point(1.0, 1.0, 0.0),
            frame.point(0.0, 1.0, 0.0),
        ],
        vec![1.0, 3.0, 1.0],
    )
    .unwrap();
    let curve = Curve3::Nurbs(spline.clone());
    for p in [frame.point(0.3, 0.2, 0.4), frame.point(2.0, -0.5, 0.0)] {
        let distance = |t: f64| curve.eval(t).distance(p);
        let first = (distance(1.0), 1.0);
        let within = (-0.1, 1.0);
        let (d, t) = by_pieces(&spline, within, p, &distance, first).unwrap();
        assert!(t >= within.0 && t <= within.1, "{t}");
        assert!(d <= brute(&curve, within, p) * 1.0011 + 1e-8, "{d}");
        assert_eq!(by_pieces(&spline, (-0.5, 1.0), p, &distance, first), None);
    }
    // The check itself: a piece with a weight that is not positive.
    let net = |weight: f64| vec![(Vec3::X, 1.0), (Vec3::Y * weight, weight), (Vec3::Z, 1.0)];
    assert!(SplinePiece::new(0.0, 1.0, net(0.5), Vec3::ZERO).is_some());
    for weight in [0.0, -0.5, f64::NAN, f64::INFINITY] {
        assert!(SplinePiece::new(0.0, 1.0, net(weight), Vec3::ZERO).is_none());
    }
}

/// A rational quarter circle carried on ten spans past its domain stays
/// on its circle, its weight positive all the way, but the end piece
/// carried on whole has a negative weight (the Bernstein coefficients of
/// a positive function over a long stretch): until 2026-11-26 the search
/// by pieces gave up there, and a place where such an edge crosses a
/// plane was not found again on it (the turned segment of
/// `boolean_spline_past_domain.rs`). The end piece is now cut and
/// halved until its weights are positive (`continued_pieces`), and every
/// point of the curve there is found on it, before the start too.
#[test]
fn a_point_of_a_rational_spline_carried_far_past_its_domain_is_found_by_pieces() {
    for k in SCALES {
        let frame = tilted();
        let spline = NurbsCurve::new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![
                frame.point(k, 0.0, 0.0),
                frame.point(k, k, 0.0),
                frame.point(0.0, k, 0.0),
            ],
            vec![1.0, 0.5_f64.sqrt(), 1.0],
        )
        .unwrap();
        let curve = Curve3::Nurbs(spline.clone());
        for (range, at) in [((0.0, 10.0), 7.3), ((0.0, 10.0), 3.41), ((-3.0, 1.0), -2.2)] {
            let p = curve.eval(at);
            let distance = |t: f64| curve.eval(t).distance(p);
            let first = (distance(range.0), range.0);
            // A sample within what the search resolves (its floor is a
            // billionth of the curve's size); Newton's method finishes
            // from it.
            let (d, t) = by_pieces(&spline, range, p, &distance, first).unwrap();
            assert!(d <= 1e-7 * k, "{k} {range:?} {at}: {d} at {t}");
            assert!(t >= range.0 && t <= range.1, "{t}");
            let (t, d) = curve.nearest_in(range, p).unwrap();
            assert!(d <= 1e-9 * k, "{k} {range:?} {at}: {d} at {t}");
        }
    }
}

/// The nearest point of `curve` over `range` to `p` held to 20 001
/// samples of the range: within it, its distance its point's, no
/// farther than the nearest sample (to rounding at the scale `k`) and
/// nearer than it by no more than the samples' spacing allows (`slack`).
fn held_to_samples(curve: &Curve3, range: (f64, f64), p: Vec3, k: f64, slack: f64, what: &str) {
    let (t, d) = curve.nearest_in(range, p).unwrap();
    assert!(
        t >= range.0 && t <= range.1,
        "{what}: {t} outside {range:?}"
    );
    let rounding = 1e-11 * k.max(d);
    assert!(
        (curve.eval(t).distance(p) - d).abs() <= rounding,
        "{what}: {d} is not its point's distance"
    );
    let least = brute(curve, range, p);
    assert!(
        d <= least + rounding,
        "{what}: {d} against a sample {least}"
    );
    assert!(d >= least - slack, "{what}: {d} nearer than {least} allows");
}

/// On a line the nearest point of a piece is the foot clamped into the
/// range: the foot where it falls inside, else the nearer end (the
/// distance grows with the parameter's distance from the foot), at every
/// scale; the same parameter as `project` gives where the foot is inside.
#[test]
fn the_nearest_point_of_a_line_piece_is_its_foot_or_its_nearer_end() {
    for k in SCALES {
        let frame = tilted();
        let line = Curve3::Line(Line::new(frame.point(0.0, 0.0, 0.0) * k, frame.x()).unwrap());
        let range = (-k, 2.0 * k);
        for (along, off, expected) in [
            (0.5, 0.3, 0.5),
            (-3.0, 0.1, -1.0),
            (5.0, 2.0, 2.0),
            (2.0, 0.0, 2.0),
        ] {
            let p = line.eval(along * k) + frame.y() * (off * k);
            let (t, d) = line.nearest_in(range, p).unwrap();
            let what = format!("{k}: at {along}, {off} off");
            assert!((t - expected * k).abs() <= 1e-12 * k, "{what}: {t}");
            assert!(
                (d - line.eval(expected * k).distance(p)).abs() <= 1e-12 * k,
                "{what}: {d}"
            );
            held_to_samples(&line, range, p, k, 2e-4 * k, &what);
            if along > -1.0 && along < 2.0 {
                assert_eq!(t, line.project(p).unwrap(), "{what}");
            }
        }
    }
}

/// On a circle the whole curve's foot is moved by whole turns towards the
/// range before it is clamped, so an arc across the seam (its range past
/// 2π, or below 0) is answered within its own range: the foot where it
/// falls on the arc, otherwise the end nearer in angle (and so in
/// distance), held to samples and to the closed form, at every scale.
/// `project` answers within [0, 2π) alone, outside such a range.
#[test]
fn an_arc_across_the_seam_is_answered_within_its_own_range() {
    for k in SCALES {
        let circle = Curve3::Circle(Circle::new(tilted(), k).unwrap());
        let frame = tilted();
        for range in [
            (5.5, 7.0),
            (-1.0, 0.7),
            (TAU - 0.1, TAU + 0.2),
            (2.0, 2.0 + PI),
        ] {
            for angle in [0.1, 0.4, 3.0, 4.0, 5.8, 6.2] {
                let p = frame.point(1.3 * k * angle.pcos(), 1.3 * k * angle.psin(), 0.2 * k);
                let what = format!("{k}: {range:?}, at {angle}");
                let (t, d) = circle.nearest_in(range, p).unwrap();
                held_to_samples(&circle, range, p, k, 1e-3 * k, &what);
                // The closed form: the foot's angle in the range's turn,
                // or the end nearer in angle.
                let foot = circle.lift(range, angle);
                let expected = if foot >= range.0 && foot <= range.1 {
                    foot
                } else {
                    let gap = |end: f64| {
                        let a = (end - angle).rem_euclid(TAU);
                        a.min(TAU - a)
                    };
                    if gap(range.0) <= gap(range.1) {
                        range.0
                    } else {
                        range.1
                    }
                };
                assert!((t - expected).abs() <= 1e-9, "{what}: {t}, {expected}");
                assert!((d - circle.eval(expected).distance(p)).abs() <= 1e-9 * k);
            }
        }
        // The point at angle 0.1 lies on the arc (5.5, 7.0) at 2π + 0.1,
        // which `project` gives as 0.1, outside the range.
        let p = frame.point(1.3 * k * 0.1_f64.pcos(), 1.3 * k * 0.1_f64.psin(), 0.0);
        let whole = circle.project(p).unwrap();
        assert!((whole - 0.1).abs() <= 1e-9, "{k}: {whole}");
        let (t, _) = circle.nearest_in((5.5, 7.0), p).unwrap();
        assert!((t - (TAU + 0.1)).abs() <= 1e-9, "{k}: {t}");
    }
}

/// A long ellipse (40 to 1) doubles back on itself around its tips, where
/// several points of the curve lie near a place: arcs about a tip and
/// about the flank between them, places beside the tips inside and
/// outside, at every scale, are answered with the nearest point of the
/// arc, held to samples. Where the whole curve comes nearer outside the
/// arc (the other flank, past the thin waist), `project` gives that foot
/// and `nearest_in` the arc's own point, the farther of the two from the
/// place but the nearest the edge has.
#[test]
fn the_nearest_point_of_a_long_ellipse_arc_about_its_tips_is_the_nearest() {
    for k in SCALES {
        let frame = tilted();
        let curve = Curve3::Ellipse(Ellipse::new(frame, 20.0 * k, 0.5 * k).unwrap());
        for range in [(-0.3, 0.3), (0.05, 0.4), (PI - 0.2, PI + 0.25), (0.2, 2.9)] {
            for (x, y, z) in [
                (19.9, 0.0, 0.0),
                (20.3, 0.1, 0.05),
                (19.0, -0.2, 0.1),
                (15.0, 0.6, 0.0),
                (-19.95, 0.01, 0.0),
                (0.0, 0.0, 0.3),
            ] {
                let p = frame.point(x * k, y * k, z * k);
                let what = format!("{k}: {range:?}, ({x}, {y}, {z})");
                held_to_samples(&curve, range, p, k, 2e-3 * k, &what);
            }
        }
        // The upper flank's arc and a place just below the lower flank at
        // the waist: the whole curve's foot is on the lower flank, the
        // arc's nearest point on the upper, a whole minor axis away.
        let p = frame.point(0.0, -0.6 * k, 0.0);
        let whole = curve.project(p).unwrap();
        assert!(whole > PI, "{k}: the whole curve's foot {whole}");
        let range = (0.5 * PI - 0.5, 0.5 * PI + 0.5);
        let (t, d) = curve.nearest_in(range, p).unwrap();
        assert!((t - 0.5 * PI).abs() <= 1e-9, "{k}: {t}");
        assert!((d - 1.1 * k).abs() <= 1e-9 * k, "{k}: {d}");
        held_to_samples(&curve, range, p, k, 2e-3 * k, &format!("{k}: the waist"));
    }
}

/// A degree-1 hairpin (out along x to 10 k, up 4 thousandths, back): its
/// first branch, the range (0, 1), as an edge, and a place 3 thousandths
/// above the middle of that branch. The whole curve comes nearest on the
/// second branch, 1 thousandth off, outside the range, where `project`
/// finds it; the edge's own point is the place's foot on the first
/// branch, 3 thousandths away, at every scale.
#[test]
fn a_hairpin_whose_whole_curve_comes_nearer_outside_the_range_is_answered_on_its_own_branch() {
    for k in SCALES {
        let h = 4e-3 * k;
        let ctrl = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(10.0 * k, 0.0, 0.0),
            Vec3::new(10.0 * k, h, 0.0),
            Vec3::new(0.0, h, 0.0),
        ];
        let curve = Curve3::Nurbs(
            NurbsCurve::polynomial(1, vec![0.0, 0.0, 1.0, 2.0, 3.0, 3.0], ctrl).unwrap(),
        );
        let p = Vec3::new(5.0 * k, 3e-3 * k, 0.0);
        let whole = curve.project(p).unwrap();
        assert!(whole > 1.5, "{k}: the whole curve's foot {whole}");
        assert!((curve.eval(whole).distance(p) - 1e-3 * k).abs() <= 1e-9 * k);
        let (t, d) = curve.nearest_in((0.0, 1.0), p).unwrap();
        assert!((t - 0.5).abs() <= 1e-9, "{k}: {t}");
        assert!((d - 3e-3 * k).abs() <= 1e-9 * k, "{k}: {d}");
        held_to_samples(&curve, (0.0, 1.0), p, k, 1e-9 * k, &format!("{k}"));
    }
}

/// A straight spline from 0 to 10 k whose range runs on past its domain
/// to 15 k, and a place 3 thousandths off it at 12 k: `project` looks
/// within the domain alone (its foot the domain's end, 2 k away); the
/// piece over the range is the curve carried on, and its nearest point is
/// the place's foot there. A range that lies wholly past the domain is
/// answered within it too, at every scale.
#[test]
fn a_range_past_a_splines_domain_is_answered_as_the_curve_carried_on() {
    for k in SCALES {
        let ctrl = vec![Vec3::new(0.0, 0.0, 0.0), Vec3::new(10.0 * k, 0.0, 0.0)];
        let curve =
            Curve3::Nurbs(NurbsCurve::polynomial(1, vec![0.0, 0.0, 1.0, 1.0], ctrl).unwrap());
        let p = Vec3::new(12.0 * k, 3e-3 * k, 0.0);
        let whole = curve.project(p).unwrap();
        assert!(whole <= 1.0, "{k}: the domain's {whole}");
        assert!(curve.eval(whole).distance(p) > 1.9 * k, "{k}");
        for range in [(0.0, 1.5), (1.1, 1.4)] {
            let (t, d) = curve.nearest_in(range, p).unwrap();
            assert!((t - 1.2).abs() <= 1e-9, "{k} {range:?}: {t}");
            assert!((d - 3e-3 * k).abs() <= 1e-9 * k, "{k} {range:?}: {d}");
        }
        let (t, _) = curve.nearest_in((1.3, 1.5), p).unwrap();
        assert_eq!(t, 1.3, "{k}");
    }
}

/// The ellipse's search runs out where a stretch that could hold a
/// nearer point is left after [`ELLIPSE_STRETCHES`]: an ellipse all but a
/// circle asked from its centre, every point at one distance, is halved
/// to a thousandth of that distance wherever it runs, 2^14 − 1 stretches
/// over one turn, more over a range of 1.4 turns. There the nearest point
/// is not found (`None`), not the nearest sample (until 2026-11-29 the
/// search answered so). One turn is answered, and so are the 1.4 turns
/// from a place on the curve or beside it, at every scale.
#[test]
fn an_ellipse_search_that_runs_out_of_stretches_says_so() {
    for k in SCALES {
        let frame = tilted();
        let curve = Curve3::Ellipse(Ellipse::new(frame, 2.0 * k, 1.999_999 * k).unwrap());
        let centre = frame.origin();
        let long = (0.3, 0.3 + 1.4 * TAU);
        let (found, searched) = curve.nearest_in_searched(long, centre, Search::Both);
        assert_eq!(found, None, "{k}");
        assert!(searched.ran_out, "{k}");
        let (found, searched) = curve.nearest_in_searched((0.3, 0.3 + TAU), centre, Search::Both);
        assert!(!searched.ran_out, "{k}");
        let (_, d) = found.unwrap();
        assert!((d - 1.999_999 * k).abs() <= 1e-9 * k, "{k}: {d}");
        let on = curve.eval(5.0);
        let (_, d) = curve.nearest_in(long, on).unwrap();
        assert!(d <= 1e-9 * k, "{k}: {d}");
        let beside = frame.point(2.5 * k, 0.4 * k, 0.1 * k);
        held_to_samples(&curve, long, beside, k, 2e-3 * k, &format!("{k}: beside"));
    }
}

/// `lift` moves a parameter by whole turns to within half a turn of the
/// range's middle on a circle or an ellipse, and leaves it on a line or a
/// spline.
#[test]
fn a_parameter_is_lifted_by_whole_turns_towards_the_range() {
    let circle = Curve3::Circle(Circle::new(tilted(), 1.0).unwrap());
    assert_eq!(circle.lift((5.5, 7.0), 0.1), 0.1 + TAU);
    assert_eq!(circle.lift((-1.0, 0.7), 6.0), 6.0 - TAU);
    assert_eq!(circle.lift((0.0, 1.0), 0.4), 0.4);
    let line = Curve3::Line(Line::new(Vec3::ZERO, Vec3::X).unwrap());
    assert_eq!(line.lift((100.0, 200.0), 0.4), 0.4);
    assert_eq!(circle.lift((0.0, f64::INFINITY), 0.4), 0.4);
}

/// Nothing is answered for a place or a range that is not finite, on
/// any kind.
#[test]
fn a_place_or_range_that_is_not_finite_has_no_nearest_point() {
    let frame = tilted();
    let curves = [
        Curve3::Line(Line::new(Vec3::ZERO, Vec3::X).unwrap()),
        Curve3::Circle(Circle::new(frame, 1.0).unwrap()),
        Curve3::Ellipse(Ellipse::new(frame, 2.0, 1.0).unwrap()),
        Curve3::Nurbs(NurbsCurve::circle(&frame, 2.0).unwrap()),
    ];
    for curve in &curves {
        for p in [
            Vec3::new(f64::NAN, 0.0, 0.0),
            Vec3::new(f64::INFINITY, 0.0, 0.0),
        ] {
            assert_eq!(curve.nearest_in((0.0, 1.0), p), None, "{}", curve.kind());
        }
    }
    for curve in &curves {
        let p = frame.point(0.5, 0.5, 0.0);
        for range in [
            (0.0, f64::NAN),
            (f64::NAN, 1.0),
            (f64::NEG_INFINITY, 1.0),
            (0.0, f64::INFINITY),
        ] {
            assert_eq!(
                curve.nearest_in(range, p),
                None,
                "{} {range:?}",
                curve.kind()
            );
        }
    }
}
