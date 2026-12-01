//! The pieces of two curves held to their chords ([`pieces_apart`], and
//! [`curves_apart`] through them), since 2026-11-29 one proof for the
//! boolean's near look, its section and this module's callers (the
//! consolidation of 2026-11-28, item 5 (b)): the bounds of each kind (a
//! line's chord, an arc's sagitta, a spline's hull across its knots, the
//! error of interpolation) never pass over two pieces that come within
//! the threshold; a corner of a spline is held where the bend bound did
//! not hold it; the nodes' chords prove two long curves apart at once.

use super::*;
use crate::{Circle, Ellipse, Line};
use craft3d_math::Frame;
use craft3d_math::segment::{point_segment, segment_gap};
use std::f64::consts::{PI, TAU};

/// Numbers by splitmix64.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^= z >> 31;
        (z >> 11) as f64 / (1_u64 << 53) as f64
    }

    fn below(&mut self, n: usize) -> usize {
        ((self.next() * n as f64) as usize).min(n.saturating_sub(1))
    }

    fn point(&mut self, centre: Vec3, half: f64) -> Vec3 {
        let mut c = || half * (2.0 * self.next() - 1.0);
        centre + Vec3::new(c(), c(), c())
    }

    fn frame(&mut self, origin: Vec3) -> Frame {
        let z = self.point(Vec3::ZERO, 1.0);
        let x = self.point(Vec3::ZERO, 1.0);
        Frame::new(origin, z, x).unwrap_or_else(|| Frame::WORLD.at(origin).unwrap())
    }
}

/// A knot vector for `count` control points of `degree`, clamped, its
/// inner knots each repeated once to `most` times (as often as the degree:
/// a corner).
fn knots(rng: &mut Rng, count: usize, degree: usize, most: usize) -> Vec<f64> {
    let mut inner = Vec::new();
    let mut value = 0.0;
    while inner.len() < count - degree - 1 {
        value += 0.2 + rng.next();
        let times = (1 + rng.below(most)).min(count - degree - 1 - inner.len());
        inner.extend(std::iter::repeat_n(value, times));
    }
    let end = value + 0.2 + rng.next();
    let mut knots = vec![0.0; degree + 1];
    knots.extend(inner);
    knots.extend(std::iter::repeat_n(end, degree + 1));
    knots
}

/// A curve of `kind` about `size` near `centre`, and a range of it: 0 a
/// line; 1 an arc of a circle, 2 of an ellipse, of up to a whole turn; 3 a
/// cubic spline with corners among its knots; 4 a spline of degree 1 (a
/// polyline); 5 a rational cubic, its weights 0.2 to 5; 6 a quadratic
/// with knots repeated up to three times (it jumps there); 7 a quadratic
/// over a range past the end of its domain ([`past_the_end`]). A spline's
/// range is a part of its domain, across its knots or inside one span,
/// but for 7.
fn random_curve(rng: &mut Rng, kind: usize, size: f64, centre: Vec3) -> (Curve3, (f64, f64)) {
    let origin = rng.point(centre, size);
    let frame = rng.frame(origin);
    let start = PI * (2.0 * rng.next() - 1.0);
    let sweep = 0.05 + (TAU - 0.05) * rng.next();
    let spline = |rng: &mut Rng, degree: usize, rational: bool, most: usize| {
        let count = degree + 1 + rng.below(6);
        let knots = knots(rng, count, degree, most);
        let points = (0..count).map(|_| rng.point(origin, size)).collect();
        let weights = (0..count)
            .map(|_| {
                if rational {
                    0.2 + 4.8 * rng.next()
                } else {
                    1.0
                }
            })
            .collect();
        let curve = NurbsCurve::new(degree, knots, points, weights).unwrap();
        let (d0, d1) = curve.domain();
        let a = d0 + (d1 - d0) * 0.6 * rng.next();
        let b = a + (d1 - a) * (0.05 + 0.95 * rng.next());
        (Curve3::Nurbs(curve), (a, b))
    };
    match kind {
        0 => {
            let along = rng.point(Vec3::ZERO, 1.0);
            let along = if along.length() > 0.1 { along } else { Vec3::X };
            let length = size * (0.2 + 2.0 * rng.next());
            (
                Curve3::Line(Line::new(origin, along).unwrap()),
                (0.0, length),
            )
        }
        1 => {
            let radius = size * (0.2 + 2.0 * rng.next());
            (
                Curve3::Circle(Circle::new(frame, radius).unwrap()),
                (start, start + sweep),
            )
        }
        2 => {
            let a = size * (0.3 + 2.0 * rng.next());
            let b = a * (0.1 + 0.9 * rng.next());
            (
                Curve3::Ellipse(Ellipse::new(frame, a, b).unwrap()),
                (start, start + sweep),
            )
        }
        3 => spline(rng, 3, false, 3),
        4 => spline(rng, 1, false, 1),
        5 => spline(rng, 3, true, 2),
        6 => spline(rng, 2, false, 3),
        _ => past_the_end(rng, origin, size),
    }
}

/// A quadratic spline whose range runs from inside its last knot span to
/// past the end of its domain, which half the time ends on a span of no
/// width (the end knot repeated, the knots after it not: `eval` carries
/// that empty span's function on there, which is no Bézier piece's).
fn past_the_end(rng: &mut Rng, origin: Vec3, size: f64) -> (Curve3, (f64, f64)) {
    let degree = 2;
    let count = 4 + rng.below(4);
    let empty = rng.next() < 0.5;
    let mut knots = vec![0.0; degree + 1];
    let mut value = 0.0;
    for _ in degree + 1..count {
        value += 0.3 + rng.next();
        knots.push(value);
    }
    let end = if empty {
        value
    } else {
        value + 0.3 + rng.next()
    };
    knots.push(end);
    knots.push(end + 0.5 + rng.next());
    knots.push(end + 1.5 + rng.next());
    let points = (0..count).map(|_| rng.point(origin, size)).collect();
    let curve = NurbsCurve::polynomial(degree, knots.clone(), points).unwrap();
    let (_, d1) = curve.domain();
    let last = knots
        .iter()
        .copied()
        .filter(|k| *k < d1)
        .fold(f64::NEG_INFINITY, f64::max);
    let a = 0.5 * (last + d1);
    let b = d1 + (d1 - last) * (0.2 + 0.8 * rng.next());
    (Curve3::Nurbs(curve), (a, b))
}

/// The least distance between two curves over their ranges, sampled at
/// 129 places each: a bound from above of the least there is.
fn sampled_least(a: &Curve3, ra: (f64, f64), b: &Curve3, rb: (f64, f64)) -> f64 {
    let at =
        |c: &Curve3, (lo, hi): (f64, f64), i: u32| c.eval(lo + (hi - lo) * f64::from(i) / 128.0);
    let bs: Vec<Vec3> = (0..=128).map(|j| at(b, rb, j)).collect();
    (0..=128)
        .map(|i| {
            let p = at(a, ra, i);
            bs.iter()
                .map(|q| p.distance(*q))
                .fold(f64::INFINITY, f64::min)
        })
        .fold(f64::INFINITY, f64::min)
}

/// Neither the test of a pair of pieces nor the whole proof ever says two
/// pieces are apart where they come within the threshold: 6 144 random
/// pairs of every two kinds (lines, arcs of circles and ellipses of up to
/// a whole turn, cubic splines with corners, polylines, rational cubics,
/// quadratics that jump, quadratics past the end of a domain that may end
/// on an empty span; spline ranges across knots and inside one span; the
/// last two kinds since the review of 2026-11-29, MUST 1), overlapping and 1, 4
/// and 40 sizes apart, at 1e-3, 1 and 1e6, by the origin and a thousand
/// sizes from it, each asked both ways round at a threshold a thousandth
/// above the least distance sampled (and half again above it). And the
/// test is of use: at half the least distance it proves some of every two
/// kinds apart.
#[test]
fn pieces_within_the_threshold_are_never_proven_apart() {
    let mut rng = Rng(0x5eed_2026_1129);
    let mut proven = [0_usize; 64];
    let mut tried = 0;
    for k in [1e-3, 1.0, 1e6] {
        for centre in [Vec3::ZERO, Vec3::new(1e3, -2e3, 5e2) * k] {
            for one in 0..8 {
                for two in 0..8 {
                    for apart in [0.0, 1.0, 4.0, 40.0] {
                        for _ in 0..domain_cases() {
                            let (a, ra) = random_curve(&mut rng, one, k, centre);
                            let there = centre + Vec3::new(apart * k, 0.0, 0.0);
                            let (b, rb) = random_curve(&mut rng, two, k, there);
                            let least = sampled_least(&a, ra, &b, rb);
                            assert!(least.is_finite(), "{one} {two}");
                            let (ba, bb) = (CurveBound::new(&a), CurveBound::new(&b));
                            tried += 1;
                            for fraction in [0.5, 1.001, 1.5] {
                                let threshold = fraction * least;
                                if threshold <= 0.0 {
                                    continue;
                                }
                                let pieces = pieces_apart(&ba, ra, &bb, rb, threshold)
                                    || pieces_apart(&bb, rb, &ba, ra, threshold);
                                if fraction > 1.0 {
                                    let whole = curves_apart(&ba, ra, &bb, rb, threshold, 1 << 9)
                                        == Apart::Yes;
                                    assert!(
                                        !pieces && !whole,
                                        "kinds {one} and {two} at {k}: apart at {threshold:e}, sampled {least:e}: {a:?} {ra:?} {b:?} {rb:?}"
                                    );
                                } else if pieces {
                                    proven[8 * one + two] += 1;
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    assert_eq!(tried, 3 * 2 * 64 * 4 * domain_cases());
    for (pair, count) in proven.iter().enumerate() {
        assert!(
            *count > 0,
            "kinds {} and {}: none proven",
            pair / 8,
            pair % 8
        );
    }
}

/// Pairs of each two kinds, per scale, place and distance apart.
fn domain_cases() -> usize {
    4
}

/// A spline of degree 1 bends by nothing between its knots, and its turn
/// bound is 0: the chord of a stretch across its corner, less that, was
/// the section's lower bound until 2026-11-29, and passed over a segment
/// through the corner. The hull of its pieces holds it, and the pair is
/// not passed over; nor is a cubic's corner (a knot repeated three times),
/// whose bend bound also leaves the corner out. Clear of the corner, the
/// pair is passed over.
#[test]
fn a_piece_across_a_corner_of_a_spline_is_held_by_its_hull() {
    for k in [1e-3, 1.0, 1e6] {
        let polyline = NurbsCurve::polynomial(
            1,
            vec![0.0, 0.0, 0.5, 1.0, 1.0],
            vec![
                Vec3::ZERO,
                Vec3::new(1.0, 1.0, 0.0) * k,
                Vec3::new(2.0, 0.0, 0.0) * k,
            ],
        )
        .unwrap();
        let cornered = NurbsCurve::polynomial(
            3,
            vec![0.0, 0.0, 0.0, 0.0, 0.5, 0.5, 0.5, 1.0, 1.0, 1.0, 1.0],
            vec![
                Vec3::ZERO,
                Vec3::new(0.3, 0.3, 0.0) * k,
                Vec3::new(0.7, 0.7, 0.0) * k,
                Vec3::new(1.0, 1.0, 0.0) * k,
                Vec3::new(1.3, 0.7, 0.0) * k,
                Vec3::new(1.7, 0.3, 0.0) * k,
                Vec3::new(2.0, 0.0, 0.0) * k,
            ],
        )
        .unwrap();
        let through = Curve3::Line(Line::new(Vec3::new(1.0, 0.9, 0.0) * k, Vec3::Y).unwrap());
        let across = (0.0, 0.2 * k);
        let threshold = 0.01 * k;
        for spline in [&polyline, &cornered] {
            assert!(spline.eval(0.5).distance(Vec3::new(1.0, 1.0, 0.0) * k) < 1e-12 * k);
            // The bound of until 2026-11-29: the chords less turn · h² / 2,
            // `turn` the bound of either side of the corner (which the turn
            // bound was across it too, until then; none since).
            assert_eq!(spline.turn_bound(spline.domain()), None);
            let turn = spline.turn_bound((0.0, 0.5)).unwrap();
            let gap = segment_gap(
                spline.eval(0.0),
                spline.eval(1.0),
                through.eval(across.0),
                through.eval(across.1),
            );
            assert!(gap - 0.5 * turn * 0.25 > threshold, "{k}: {gap} {turn}");
            let curve = Curve3::Nurbs(spline.clone());
            let (bs, bl) = (CurveBound::new(&curve), CurveBound::new(&through));
            assert!(!pieces_apart(&bs, (0.0, 1.0), &bl, across, threshold));
            assert!(!pieces_apart(&bl, across, &bs, (0.0, 1.0), threshold));
            assert!(matches!(
                curves_apart(&bs, (0.0, 1.0), &bl, across, threshold, 1 << 12),
                Apart::No { .. }
            ));
            // Below the corner, clear of it by 0.4: apart.
            let below = Curve3::Line(Line::new(Vec3::new(1.0, 0.2, 0.0) * k, Vec3::Y).unwrap());
            let short = (0.0, 0.2 * k);
            let bb = CurveBound::new(&below);
            assert_eq!(
                curves_apart(&bs, (0.0, 1.0), &bb, short, threshold, 1 << 12),
                Apart::Yes
            );
        }
    }
}

/// An arc of half a turn lies within its sagitta, the radius, of its
/// chord, a diameter: a segment 0.15 beyond the arc's top is proven
/// 0.1 from it by the chords alone (the error of interpolation, `R π² / 8`,
/// does not reach that), and never 0.2. The same of an ellipse's half,
/// by its larger semi-axis.
#[test]
fn an_arc_of_half_a_turn_is_held_by_its_sagitta() {
    for k in [1e-3, 1.0, 1e6] {
        let circle = Curve3::Circle(Circle::new(Frame::WORLD, k).unwrap());
        let ellipse = Curve3::Ellipse(Ellipse::new(Frame::WORLD, k, 0.5 * k).unwrap());
        for (arc, top) in [(&circle, k), (&ellipse, 0.5 * k)] {
            // The segment beyond the larger axis's sagitta: k + 0.15 k
            // from the chord, its nearest point to the arc above the top.
            let beyond =
                Curve3::Line(Line::new(Vec3::new(-0.5 * k, 1.15 * k, 0.0), Vec3::X).unwrap());
            let range = (0.0, k);
            let (ba, bl) = (CurveBound::new(arc), CurveBound::new(&beyond));
            let gap = 1.15 * k - top;
            assert!(pieces_apart(&ba, (0.0, PI), &bl, range, 0.1 * k));
            assert!(!pieces_apart(&ba, (0.0, PI), &bl, range, gap * 1.001));
            assert_ne!(
                curves_apart(&ba, (0.0, PI), &bl, range, gap * 1.001, 1 << 12),
                Apart::Yes
            );
        }
    }
}

/// Two straight splines 100 long side by side, a unit apart, slanting
/// through space, each of eight knot spans (a polyline along a line):
/// their boxes overlap all along, and before 2026-11-29 their pieces were
/// compared pair by pair down the tree (the near look's own proof took
/// their chords at once, by their hulls). The nodes hold their pieces
/// over their whole ranges now: proven apart at the first pair, the
/// roots, and since 2026-12-01 by their control points before that, with
/// no Bézier piece made. Two lines likewise, each one piece now.
#[test]
fn two_long_curves_side_by_side_are_proven_apart_at_their_roots() {
    for k in [1e-3, 1.0, 1e6] {
        let along = Vec3::new(1.0, 1.0, 1.0) * (100.0 * k / 3.0_f64.sqrt());
        let aside = Vec3::new(1.0, -1.0, 0.0) * (k / 2.0_f64.sqrt());
        let straight = |from: Vec3| {
            let knots: Vec<f64> = [0.0]
                .into_iter()
                .chain((0..=8).map(f64::from))
                .chain([8.0])
                .collect();
            let points = (0..=8)
                .map(|i| from + along * (f64::from(i) / 8.0))
                .collect();
            Curve3::Nurbs(NurbsCurve::polynomial(1, knots, points).unwrap())
        };
        let (one, two) = (straight(Vec3::ZERO), straight(aside));
        let (b1, b2) = (CurveBound::new(&one), CurveBound::new(&two));
        let range = (0.0, 8.0);
        assert_eq!(
            curves_apart(&b1, range, &b2, range, 0.5 * k, 1),
            Apart::Yes,
            "{k}"
        );
        // By their control points, before any Bézier piece is made
        // (2026-12-01).
        assert!(b1.pieces.get().is_none() && b2.pieces.get().is_none());
        assert_ne!(
            curves_apart(&b1, range, &b2, range, 1.001 * k, 1 << 12),
            Apart::Yes,
            "{k}"
        );
        let lines = |from: Vec3| Curve3::Line(Line::new(from, along).unwrap());
        let (one, two) = (lines(Vec3::ZERO), lines(aside));
        let (b1, b2) = (CurveBound::new(&one), CurveBound::new(&two));
        assert_eq!(
            curves_apart(&b1, (0.0, 100.0 * k), &b2, (0.0, 100.0 * k), 0.5 * k, 1),
            Apart::Yes
        );
    }
}

/// A spline's first piece over a range (2026-12-01, the first test of two
/// curves, [`CurveBound::tree`]): held by its own control points, uncut
/// ([`CurveBound::hull_span`]), on the chord of its root
/// ([`CurveBound::span`] over the same range from the same points) and
/// never more closely than the root holds it, so that two firsts pass
/// over no pair two roots do not. On cubics with corners, polylines,
/// rational cubics and quadratics that jump ([`random_curve`]'s kinds 3 to
/// 6), at three scales, by the origin and a thousand sizes from it, over
/// their random ranges, their whole domains and ranges that end on each
/// knot inside, from either side: the first and the root each have a
/// bound, their chords are one, and the first's reach is at least the
/// root's; every point sampled lies within the first's reach of the
/// chord. Over a range past the domain (kind 7), no first.
#[test]
fn a_splines_first_piece_holds_it_no_more_closely_than_its_root() {
    let mut rng = Rng(0x5eed_2026_1201);
    let mut firsts = 0_usize;
    for k in [1e-3, 1.0, 1e6] {
        for centre in [Vec3::ZERO, Vec3::new(1e3, -2e3, 5e2) * k] {
            for kind in 3..8 {
                for _ in 0..32 {
                    let (curve, range) = random_curve(&mut rng, kind, k, centre);
                    let Curve3::Nurbs(spline) = &curve else {
                        panic!("kind {kind} is a spline");
                    };
                    let bound = CurveBound::new(&curve);
                    let first_of = |(lo, hi): (f64, f64)| {
                        bound.hull_span(lo, hi, [bound.eval(lo), bound.eval(hi)])
                    };
                    if kind == 7 {
                        assert!(first_of(range).is_none(), "past the domain: {range:?}");
                        continue;
                    }
                    let (d0, d1) = spline.domain();
                    let mut ranges = vec![range, (d0, d1)];
                    for &u in spline.knots().iter().filter(|u| **u > d0 && **u < d1) {
                        ranges.push((d0, u));
                        ranges.push((u, d1));
                    }
                    for (lo, hi) in ranges {
                        let ends = [bound.eval(lo), bound.eval(hi)];
                        let root = bound.span_from(lo, hi, ends);
                        let first = bound.hull_span(lo, hi, ends);
                        let (Some(first), Some(root)) = (first, root) else {
                            panic!("kind {kind} at {k} over {lo}..{hi}: {:?}", root.is_some());
                        };
                        assert_eq!(first.ends, root.ends);
                        assert_eq!(first.range, root.range);
                        assert!(
                            first.reach >= root.reach,
                            "kind {kind} at {k} over {lo}..{hi}: the first {:e} below the root {:e}: {spline:?}",
                            first.reach,
                            root.reach
                        );
                        for i in 0..=64 {
                            let t = lo + (hi - lo) * f64::from(i) / 64.0;
                            let d = point_segment(curve.eval(t), ends[0], ends[1]);
                            assert!(
                                d <= first.reach,
                                "kind {kind} at {k} over {lo}..{hi}, at {t}: {d:e} beyond {:e}",
                                first.reach
                            );
                        }
                        firsts += 1;
                    }
                }
            }
        }
    }
    assert!(firsts > 1000, "{firsts}");
}

/// The first piece is never held more closely than the root, nor made
/// where the root is not, on knot vectors and nets the test above does not
/// reach (the review of 2026-12-01, its probe's test trimmed to 4 200 of its
/// 6 000 cases, Check 46730727147): degrees 1 to 12, 20 and 32; ends
/// clamped or not; inner knots repeated once to the degree plus two times
/// (jumps, and control points of no influence); weights 0.05 to 20; and
/// nets whose inner points lie on one line beside the chord, so that the
/// cut pieces' points reach the farthest of the uncut ones and only
/// rounding parts them; at three scales, by the origin and far from it.
/// Ranges: the domain, a random one, and from, to and between each inner
/// knot. Every sample lies within the first's reach, and the first's reach
/// is above the root's by at least 4 of the root's pad units (the review
/// measured 6.9 at least: [`FIRST_PAD`] is 8).
#[test]
fn the_first_piece_is_never_below_the_root_on_wide_knot_vectors() {
    let mut rng = Rng(0x2026_1201_7e71_e3a5);
    let (mut tried, mut flat_tried, mut skipped) = (0_usize, 0_usize, 0_usize);
    let (mut least, mut least_flat) = (f64::INFINITY, f64::INFINITY);
    for case in 0..4200_usize {
        let degree = match case % 14 {
            12 => 20,
            13 => 32,
            d => d + 1,
        };
        let k = [1e-3, 1.0, 1e6][case % 3];
        let centre = if (case / 3) % 2 == 0 {
            Vec3::ZERO
        } else {
            Vec3::new(1e3, -2e3, 5e2) * k
        };
        let flat = (case / 6) % 2 == 1;
        let rational = (case / 12) % 2 == 1;
        let mut knots = Vec::new();
        let mut at = 0.0_f64;
        let first_times = if rng.next() < 0.5 {
            degree + 1
        } else {
            1 + rng.below(degree + 1)
        };
        knots.extend(std::iter::repeat_n(at, first_times));
        let inner = 1 + rng.below(8);
        for _ in 0..inner {
            at += if rng.next() < 0.3 {
                1.0
            } else {
                0.01 + rng.next()
            };
            let times = 1 + rng.below(degree + 2);
            knots.extend(std::iter::repeat_n(at, times));
        }
        at += 0.5 + rng.next();
        let last_times = if rng.next() < 0.5 {
            degree + 1
        } else {
            1 + rng.below(degree + 1)
        };
        knots.extend(std::iter::repeat_n(at, last_times));
        while knots.len() < 2 * degree + 2 {
            at += 1.0;
            knots.push(at);
        }
        let count = knots.len() - degree - 1;
        let points: Vec<Vec3> = if flat {
            let a = rng.point(centre, k);
            let dir = rng.point(Vec3::ZERO, 1.0).normalized().unwrap_or(Vec3::X);
            let b = a + dir * (2.0 * k);
            let r = rng.point(Vec3::ZERO, 1.0);
            let h = (r - dir * r.dot(dir)).normalized().unwrap_or(Vec3::Y) * (0.3 * k);
            (0..count)
                .map(|i| {
                    if i == 0 {
                        a
                    } else if i + 1 == count {
                        b
                    } else {
                        a + (b - a) * (0.05 + 0.9 * rng.next()) + h
                    }
                })
                .collect()
        } else {
            (0..count).map(|_| rng.point(centre, k)).collect()
        };
        let weights: Vec<f64> = (0..count)
            .map(|_| {
                if rational {
                    0.05 + 19.95 * rng.next()
                } else {
                    1.0
                }
            })
            .collect();
        let Ok(spline) = NurbsCurve::new(degree, knots, points, weights) else {
            skipped += 1;
            continue;
        };
        let (d0, d1) = spline.domain();
        let mut inner_knots: Vec<f64> = spline
            .knots()
            .iter()
            .copied()
            .filter(|u| *u > d0 && *u < d1)
            .collect();
        inner_knots.dedup();
        let mut ranges = vec![(d0, d1)];
        let s = d0 + (d1 - d0) * 0.6 * rng.next();
        ranges.push((s, s + (d1 - s) * (0.05 + 0.95 * rng.next())));
        for (i, &u) in inner_knots.iter().enumerate() {
            let after = inner_knots.get(i + 1).copied().unwrap_or(d1);
            let before = i
                .checked_sub(1)
                .and_then(|j| inner_knots.get(j))
                .copied()
                .unwrap_or(d0);
            ranges.push((d0, u));
            ranges.push((u, d1));
            ranges.push((u, after));
            ranges.push((u, 0.5 * (u + after)));
            ranges.push((0.5 * (before + u), u));
        }
        let curve = Curve3::Nurbs(spline);
        let bound = CurveBound::new(&curve);
        let unit = (4 * degree + 8) as f64 * f64::EPSILON * bound.size;
        for (lo, hi) in ranges {
            if !(hi > lo) {
                continue;
            }
            let ends = [bound.eval(lo), bound.eval(hi)];
            let root = bound.span_from(lo, hi, ends);
            let Some(first) = bound.hull_span(lo, hi, ends) else {
                continue;
            };
            let Some(root) = root else {
                panic!("case {case} degree {degree} {lo}..{hi}: a first and no root");
            };
            assert_eq!(first.ends, root.ends);
            let slack = (first.reach - root.reach) / unit;
            assert!(
                slack >= 4.0,
                "case {case} degree {degree} k {k} flat {flat} rational {rational} {lo}..{hi}: first {:e} root {:e}, {slack} pad units above",
                first.reach,
                root.reach
            );
            least = least.min(slack);
            tried += 1;
            if flat {
                flat_tried += 1;
                least_flat = least_flat.min(slack);
            }
            for i in 0..=32 {
                let t = lo + (hi - lo) * f64::from(i) / 32.0;
                let d = point_segment(curve.eval(t), ends[0], ends[1]);
                assert!(
                    d <= first.reach,
                    "case {case} degree {degree} {lo}..{hi} at {t}: {d:e} beyond {:e}",
                    first.reach
                );
            }
        }
    }
    println!(
        "{tried} ranges ({flat_tried} flat), {skipped} curves skipped; least slack {least:.3} pad units (flat nets {least_flat:.3})"
    );
    assert!(tried > 7000 && flat_tried > 3000, "{tried} {flat_tried}");
}

/// [`piece_at`] finds the piece the scan it stands for found
/// (`position(|((_, hi), _)| middle <= *hi)`, until 2026-12-01): over the
/// pieces of random splines of every kind of [`random_curve`], at middles
/// inside them, on their ends, before and past them, and at a middle that
/// is not a number or is infinite.
#[test]
fn the_piece_found_by_bisection_is_the_piece_the_scan_found() {
    let mut rng = Rng(0x5eed_2026_1202);
    let mut asked = 0_usize;
    for kind in 3..8 {
        for _ in 0..64 {
            let (curve, _) = random_curve(&mut rng, kind, 1.0, Vec3::ZERO);
            let Curve3::Nurbs(spline) = &curve else {
                panic!("kind {kind} is a spline");
            };
            let pieces = spline.bezier_pieces();
            let mut middles = vec![f64::NAN, f64::INFINITY, f64::NEG_INFINITY];
            for ((lo, hi), _) in &pieces {
                middles.extend([*lo, *hi, 0.5 * (lo + hi), lo - 1.0, hi + 1.0]);
                middles.push(lo + (hi - lo) * rng.next());
            }
            for middle in middles {
                let scanned = pieces.iter().position(|((_, hi), _)| middle <= *hi);
                assert_eq!(
                    piece_at(&pieces, middle),
                    scanned,
                    "kind {kind} at {middle}"
                );
                asked += 1;
            }
        }
    }
    assert!(piece_at(&[], 0.5).is_none());
    assert!(asked > 2000, "{asked}");
}

/// Bad ranges and thresholds are never apart, and never panic.
#[test]
fn pieces_apart_takes_bad_input_without_panicking() {
    let line = Curve3::Line(Line::new(Vec3::ZERO, Vec3::X).unwrap());
    let other = Curve3::Line(Line::new(Vec3::new(0.0, 5.0, 0.0), Vec3::X).unwrap());
    let (a, b) = (CurveBound::new(&line), CurveBound::new(&other));
    assert!(pieces_apart(&a, (0.0, 1.0), &b, (0.0, 1.0), 1.0));
    for r in [
        (1.0, 0.0),
        (0.0, f64::NAN),
        (f64::NEG_INFINITY, 0.0),
        (0.0, 0.0),
    ] {
        assert!(!pieces_apart(&a, r, &b, (0.0, 1.0), 1.0));
        assert!(!pieces_apart(&a, (0.0, 1.0), &b, r, 1.0));
    }
    assert!(!pieces_apart(&a, (0.0, 1.0), &b, (0.0, 1.0), f64::NAN));
    assert!(!pieces_apart(&a, (0.0, 1.0), &b, (0.0, 1.0), f64::INFINITY));
    // A spline's range past its domain and across its knots: no hull,
    // no jets; not proven.
    let spline = NurbsCurve::polynomial(
        2,
        vec![0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0],
        vec![
            Vec3::ZERO,
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(3.0, 1.0, 0.0),
        ],
    )
    .unwrap();
    let curve = Curve3::Nurbs(spline);
    let s = CurveBound::new(&curve);
    assert!(!pieces_apart(&s, (-0.5, 1.0), &b, (0.0, 1.0), 0.1));
    assert!(pieces_apart(&s, (0.0, 1.0), &b, (0.0, 1.0), 0.1));
}

/// The review's counterexample (2026-11-29, MUST 1): a spline of degree 1
/// on the knots 0, 0, 1, 1, 2, 2 jumps at 1 from (1, 0, 0) to (1, 1, 0);
/// a line through (0.9, −0.1, 0) along y crosses its first leg at
/// (0.9, 0, 0). Its piece `[0, 1]` was held by the jets of its own
/// polynomial to the chord from (0, 0, 0) to `eval(1)`, the next piece's
/// first point, which passes 0.566 from the line: proven apart. It is seen
/// close now, both ways round and at three scales, and the pair's test
/// never passes it over.
#[test]
fn a_spline_that_jumps_is_never_proven_apart_from_a_line_it_crosses() {
    for k in [1e-3, 1.0, 1e6] {
        let jumps = NurbsCurve::polynomial(
            1,
            vec![0.0, 0.0, 1.0, 1.0, 2.0, 2.0],
            vec![
                Vec3::ZERO,
                Vec3::new(1.0, 0.0, 0.0) * k,
                Vec3::new(1.0, 1.0, 0.0) * k,
                Vec3::new(2.0, 1.0, 0.0) * k,
            ],
        )
        .unwrap();
        assert!(jumps.eval(1.0 - 1e-12).distance(jumps.eval(1.0)) > 0.9 * k);
        let spline = Curve3::Nurbs(jumps);
        let line = Curve3::Line(Line::new(Vec3::new(0.9, -0.1, 0.0) * k, Vec3::Y).unwrap());
        let (bs, bl) = (CurveBound::new(&spline), CurveBound::new(&line));
        let across = (0.0, 0.2 * k);
        let threshold = 0.01 * k;
        for (a, ra, b, rb) in [
            (&bs, (0.0, 2.0), &bl, across),
            (&bl, across, &bs, (0.0, 2.0)),
        ] {
            assert!(matches!(
                curves_apart(a, ra, b, rb, threshold, 1 << 12),
                Apart::No { .. }
            ));
        }
        for range in [(0.0, 1.0), (0.0, 2.0), (0.5, 1.0)] {
            assert!(
                !pieces_apart(&bs, range, &bl, across, threshold),
                "{k} {range:?}"
            );
            assert!(
                !pieces_apart(&bl, across, &bs, range, threshold),
                "{k} {range:?}"
            );
        }
    }
}

/// Past the end of a domain that ends on a span of no width (the review,
/// MUST 1): a quadratic on the knots 0, 1, 2, 3, 3, 4, 5 is evaluated at
/// 3.5 as the empty span's function carried on, which is no Bézier
/// piece's. A segment beside the curve as evaluated there is never proven
/// apart from it.
#[test]
fn past_an_empty_end_span_the_last_piece_holds_nothing() {
    let curve = NurbsCurve::polynomial(
        2,
        vec![0.0, 1.0, 2.0, 3.0, 3.0, 4.0, 5.0],
        vec![
            Vec3::ZERO,
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(2.0, -1.0, 0.0),
            Vec3::new(3.0, 1.0, 0.0),
        ],
    )
    .unwrap();
    assert_eq!(curve.domain(), (2.0, 3.0));
    let at = curve.eval(3.5);
    let spline = Curve3::Nurbs(curve);
    let beside = Curve3::Line(Line::new(at + Vec3::new(0.0, 0.0, 0.05), Vec3::Z).unwrap());
    let (bs, bp) = (CurveBound::new(&spline), CurveBound::new(&beside));
    for range in [(2.5, 3.5), (3.0, 3.5), (2.0, 4.0)] {
        assert!(
            !pieces_apart(&bs, range, &bp, (0.0, 0.01), 0.1),
            "{range:?}"
        );
        assert_ne!(
            curves_apart(&bs, range, &bp, (0.0, 0.01), 0.1, 1 << 12),
            Apart::Yes,
            "{range:?}"
        );
    }
}
