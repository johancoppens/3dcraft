//! `certify::curves_apart` says two curves are apart (`Apart::Yes`) only
//! where no point of one is within the threshold of the other: never for
//! curves that come that close.
//!
//! The review of the consolidation of 2026-11-28 (5(a)) found it saying so
//! for a line and a closed cubic loop of one span that crosses it, and for
//! a line and a curve that is one point beside it, with the loop or the
//! point second, at every scale: the chords of two pieces were measured by
//! a variant of their nearest points that leaves the first chord's share
//! at 0 where the second chord is a point, so a piece whose ends coincide
//! was measured from the start of the other's chord, not from its nearest
//! point, and passed over.
//!
//! Here those cases at 1e-3, 1 and 1e3, both ways round (and the same
//! curves moved clear of each other, proven apart), and seeded random
//! pairs of pieces (lines, arcs of circles and ellipses, open cubic
//! splines, closed loops of one span, splines with a closed span inside,
//! curves that are one point) at 1e-3 to 1e6, near the origin and far from
//! it, each built to come within a part of the threshold of the other at a
//! place of each, or a few thresholds or more. The oracle is the test's
//! own: the distance at the place a pair was built to meet, and the least
//! distance found by sampling both curves densely and refining the nearest
//! places by Gauss-Newton steps. Both are distances between points of the
//! curves, so both are at least the least distance (to rounding): wherever
//! one is below the threshold, `Yes` is wrong, either way round. Run with
//! `--nocapture` for the table of answers by kind.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_geom::certify::{Apart, CurveBound, curves_apart};
use craft3d_geom::{Circle, Curve3, Ellipse, Line, NurbsCurve};
use craft3d_math::{Frame, Vec3};
use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

/// The knots of one cubic Bézier span.
const BEZIER: [f64; 8] = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];

/// Pairs of pieces `curves_apart` may look at (the review's budget).
const MOST: usize = 1 << 16;

/// `curves_apart` both ways round: `a` first, then `b` first.
fn both_ways(
    (a, range_a): (&Curve3, (f64, f64)),
    (b, range_b): (&Curve3, (f64, f64)),
    threshold: f64,
) -> [Apart; 2] {
    let (bound_a, bound_b) = (CurveBound::new(a), CurveBound::new(b));
    [
        curves_apart(&bound_a, range_a, &bound_b, range_b, threshold, MOST),
        curves_apart(&bound_b, range_b, &bound_a, range_a, threshold, MOST),
    ]
}

/// Whether the answer is "seen close", at a distance within `threshold`.
fn seen_close(answer: Apart, threshold: f64) -> bool {
    matches!(answer, Apart::No { distance, .. } if distance <= threshold)
}

/// The line of the review's cases: from (−40, 0, 0) along x, at scale `k`.
fn axis(k: f64) -> Curve3 {
    Curve3::Line(Line::new(v(-40.0, 0.0, 0.0) * k, Vec3::X).unwrap())
}

/// The review's loop, lifted by `lift`: a cubic Bézier of one span from
/// `(5, 0.3)` back to it, its other control points at `(4.5, −0.6)` and
/// `(5.5, −0.6)`, all in the plane z = 0, at scale `k`. Its height is
/// `y(τ) = 0.3 − 2.7 τ (1 − τ)` (with `(1 − τ)³ + τ³ = 1 − 3 τ (1 − τ)`)
/// plus the lift: unlifted it dips to −0.375 and crosses the line where
/// `τ (1 − τ) = 1 / 9`.
fn ring(k: f64, lift: f64) -> Curve3 {
    let p = v(5.0, 0.3 + lift, 0.0) * k;
    let ctrl = vec![
        p,
        v(4.5, -0.6 + lift, 0.0) * k,
        v(5.5, -0.6 + lift, 0.0) * k,
        p,
    ];
    Curve3::Nurbs(NurbsCurve::polynomial(3, BEZIER.to_vec(), ctrl).unwrap())
}

/// A curve that is one point: four equal control points.
fn point(p: Vec3) -> Curve3 {
    Curve3::Nurbs(NurbsCurve::polynomial(3, BEZIER.to_vec(), vec![p; 4]).unwrap())
}

/// The review's loop across the line, at three scales: the loop meets the
/// line at `τ = (1 − √5 / 3) / 2` by the closed form of its height, so the
/// least distance is 0, and both ways round the curves are seen within the
/// threshold. (With the loop second it was proven apart.)
#[test]
fn a_closed_loop_of_one_span_across_a_line_is_seen_close_both_ways_round() {
    for k in [1e-3, 1.0, 1e3] {
        let (line, loop_) = (axis(k), ring(k, 0.0));
        let threshold = 0.01 * k;
        let crossing = 0.5 * (1.0 - 5.0_f64.sqrt() / 3.0);
        let on = loop_.eval(crossing);
        assert!(
            on.y.abs() + on.z.abs() <= 1e-12 * k && on.x > -40.0 * k && on.x < 40.0 * k,
            "{k:e}: the loop is at {on:?} where it should cross the line"
        );
        let answers = both_ways((&line, (0.0, 80.0 * k)), (&loop_, (0.0, 1.0)), threshold);
        for (order, answer) in ["the loop second", "the loop first"].iter().zip(answers) {
            assert!(
                seen_close(answer, threshold),
                "{k:e}, {order}: {answer:?} for a loop that crosses the line"
            );
        }
    }
}

/// The review's curve that is one point, half the threshold from the line
/// beside the middle of a piece of it, at three scales: seen within the
/// threshold both ways round. (With the point second it was proven apart.)
#[test]
fn a_curve_that_is_one_point_beside_a_line_is_seen_close_both_ways_round() {
    for k in [1e-3, 1.0, 1e3] {
        let (line, one) = (axis(k), point(v(5.0, 0.005, 0.0) * k));
        let threshold = 0.01 * k;
        let answers = both_ways((&line, (0.0, 80.0 * k)), (&one, (0.0, 1.0)), threshold);
        for (order, answer) in ["the point second", "the point first"].iter().zip(answers) {
            assert!(
                seen_close(answer, threshold),
                "{k:e}, {order}: {answer:?} for a point 0.005 from the line"
            );
        }
    }
}

/// The same curves clear of the line are proven apart both ways round:
/// the loop lifted by 1 (its lowest point 0.625 above the line, by the
/// closed form of its height) and the point five thresholds from it, at
/// three scales. What is apart stays proven apart.
#[test]
fn the_loop_and_the_point_clear_of_the_line_are_proven_apart_both_ways_round() {
    for k in [1e-3, 1.0, 1e3] {
        let line = axis(k);
        let threshold = 0.01 * k;
        for (what, curve) in [
            ("the lifted loop", ring(k, 1.0)),
            ("the point", point(v(5.0, 0.05, 0.0) * k)),
        ] {
            let answers = both_ways((&line, (0.0, 80.0 * k)), (&curve, (0.0, 1.0)), threshold);
            assert_eq!(answers, [Apart::Yes; 2], "{k:e}, {what}");
        }
    }
}

/// A seeded generator (splitmix64): the same pairs on every run.
struct Rng(u64);

impl Rng {
    fn bits(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform in `[lo, hi)`.
    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * ((self.bits() >> 11) as f64 / (1_u64 << 53) as f64)
    }

    /// One of `0..n`.
    fn pick(&mut self, n: usize) -> usize {
        (self.bits() % n as u64) as usize
    }

    /// A point of the cube of half side `half` round the origin.
    fn point(&mut self, half: f64) -> Vec3 {
        v(
            self.range(-half, half),
            self.range(-half, half),
            self.range(-half, half),
        )
    }

    /// A unit vector.
    fn direction(&mut self) -> Vec3 {
        loop {
            let p = self.point(1.0);
            if p.length() > 0.1
                && let Some(d) = p.normalized()
            {
                return d;
            }
        }
    }

    /// A frame at `origin`, turned at random.
    fn frame(&mut self, origin: Vec3) -> Frame {
        loop {
            let (z, x) = (self.direction(), self.direction());
            if let Some(f) = Frame::new(origin, z, x) {
                return f;
            }
        }
    }
}

/// The kinds of piece drawn.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Kind {
    Line,
    Arc,
    EllipseArc,
    Spline,
    /// A cubic of one span that comes back to its start.
    Loop,
    /// A cubic of two spans, the second a closed loop.
    LoopInside,
    /// Four equal control points.
    Point,
}

const KINDS: [Kind; 7] = [
    Kind::Line,
    Kind::Arc,
    Kind::EllipseArc,
    Kind::Spline,
    Kind::Loop,
    Kind::LoopInside,
    Kind::Point,
];

/// A curve over a range of its parameter.
struct Piece {
    kind: Kind,
    curve: Curve3,
    range: (f64, f64),
}

fn nurbs(knots: Vec<f64>, ctrl: Vec<Vec3>) -> Curve3 {
    Curve3::Nurbs(NurbsCurve::polynomial(3, knots, ctrl).unwrap())
}

/// The clamped uniform knots of a cubic with `count` control points.
fn clamped(count: usize) -> Vec<f64> {
    let spans = count - 3;
    let mut knots = vec![0.0; 4];
    knots.extend((1..spans).map(|i| i as f64 / spans as f64));
    knots.extend([1.0; 4]);
    knots
}

/// A piece of the kind, about `size` across, round `center`.
fn piece(kind: Kind, rng: &mut Rng, size: f64, center: Vec3) -> Piece {
    let at = |rng: &mut Rng| center + rng.point(size);
    let (curve, range) = match kind {
        Kind::Line => {
            let start = rng.range(-1.0, 0.0) * size;
            let length = rng.range(0.3, 3.0) * size;
            let origin = at(rng);
            let line = Line::new(origin, rng.direction()).unwrap();
            (Curve3::Line(line), (start, start + length))
        }
        Kind::Arc => {
            let origin = at(rng);
            let frame = rng.frame(origin);
            let radius = rng.range(0.2, 2.0) * size;
            let from = rng.range(0.0, PI);
            let sweep = rng.range(0.2, TAU - 0.1);
            let circle = Circle::new(frame, radius).unwrap();
            (Curve3::Circle(circle), (from, from + sweep))
        }
        Kind::EllipseArc => {
            let origin = at(rng);
            let frame = rng.frame(origin);
            let (a, b) = (rng.range(0.2, 2.0) * size, rng.range(0.1, 1.0) * size);
            let from = rng.range(0.0, PI);
            let sweep = rng.range(0.2, TAU - 0.1);
            let ellipse = Ellipse::new(frame, a, b).unwrap();
            (Curve3::Ellipse(ellipse), (from, from + sweep))
        }
        Kind::Spline => {
            let count = 4 + rng.pick(4);
            let ctrl: Vec<Vec3> = (0..count).map(|_| at(rng)).collect();
            (nurbs(clamped(count), ctrl), (0.0, 1.0))
        }
        Kind::Loop => {
            // From a twentieth of the size to the whole of it.
            let p = at(rng);
            let reach = rng.range(0.05, 1.0) * size;
            let (p1, p2) = (p + rng.point(reach), p + rng.point(reach));
            (nurbs(BEZIER.to_vec(), vec![p, p1, p2, p]), (0.0, 1.0))
        }
        Kind::LoopInside => {
            let (p0, p1, p2, p3) = (at(rng), at(rng), at(rng), at(rng));
            let reach = rng.range(0.05, 1.0) * size;
            let (p4, p5) = (p3 + rng.point(reach), p3 + rng.point(reach));
            let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 2.0, 2.0, 2.0, 2.0];
            (nurbs(knots, vec![p0, p1, p2, p3, p4, p5, p3]), (0.0, 2.0))
        }
        Kind::Point => (point(at(rng)), (0.0, 1.0)),
    };
    Piece { kind, curve, range }
}

/// The piece moved by `by` (a circle's and an ellipse's axes kept bit for
/// bit).
fn moved(piece: &Piece, by: Vec3) -> Piece {
    let curve = match &piece.curve {
        Curve3::Line(l) => Curve3::Line(Line::new(l.origin() + by, l.direction()).unwrap()),
        Curve3::Circle(c) => {
            let frame = c.frame().at(c.frame().origin() + by).unwrap();
            Curve3::Circle(Circle::new(frame, c.radius()).unwrap())
        }
        Curve3::Ellipse(e) => {
            let frame = e.frame().at(e.frame().origin() + by).unwrap();
            let (a, b) = e.semi_axes();
            Curve3::Ellipse(Ellipse::new(frame, a, b).unwrap())
        }
        Curve3::Nurbs(n) => {
            let ctrl = n.control_points().iter().map(|p| *p + by).collect();
            let curve = NurbsCurve::new(n.degree(), n.knots().to_vec(), ctrl, n.weights().to_vec());
            Curve3::Nurbs(curve.unwrap())
        }
    };
    Piece {
        kind: piece.kind,
        curve,
        range: piece.range,
    }
}

/// Places sampled along each curve by the oracle, less one.
const SAMPLES: usize = 200;
/// The nearest local minima of the sampled distances refined.
const STARTS: usize = 8;
/// Gauss-Newton steps from each.
const STEPS: usize = 40;

/// Gauss-Newton steps on `|a(s) − b(t)|²` from `(s, t)`, kept within the
/// ranges: the least distance seen at the places stepped to. Where the
/// curves meet the residual is 0 there, and the steps converge fast.
fn refine(a: &Piece, b: &Piece, (mut s, mut t): (f64, f64)) -> f64 {
    let mut best = f64::INFINITY;
    for _ in 0..STEPS {
        let (pa, da) = a.curve.derivatives(s);
        let (pb, db) = b.curve.derivatives(t);
        let r = pa - pb;
        best = best.min(r.length());
        // The normal equations of `r + da ds − db dt = 0`.
        let (g11, g12, g22) = (da.dot(da), -da.dot(db), db.dot(db));
        let (h1, h2) = (-da.dot(r), db.dot(r));
        let det = g11 * g22 - g12 * g12;
        let (ds, dt) = if det > 1e-12 * g11 * g22 {
            ((h1 * g22 - g12 * h2) / det, (g11 * h2 - g12 * h1) / det)
        } else {
            // Parallel tangents, or a curve that does not move: each on
            // its own.
            let one = |h: f64, g: f64| if g > 0.0 { h / g } else { 0.0 };
            (one(h1, g11), one(h2, g22))
        };
        let finite = ds.is_finite() && dt.is_finite();
        if !finite {
            break;
        }
        s = (s + ds).clamp(a.range.0, a.range.1);
        t = (t + dt).clamp(b.range.0, b.range.1);
    }
    best.min(a.curve.eval(s).distance(b.curve.eval(t)))
}

/// The least distance between the pieces as the oracle finds it: both
/// sampled at `SAMPLES + 1` places, every pair of places measured, and the
/// `STARTS` nearest local minima of that grid (none within three places
/// of another taken) refined by [`refine`].
fn least(a: &Piece, b: &Piece) -> f64 {
    let n = SAMPLES + 1;
    let at = |(lo, hi): (f64, f64), i: usize| lo + (hi - lo) * i as f64 / SAMPLES as f64;
    let pa: Vec<Vec3> = (0..n).map(|i| a.curve.eval(at(a.range, i))).collect();
    let pb: Vec<Vec3> = (0..n).map(|j| b.curve.eval(at(b.range, j))).collect();
    let grid: Vec<f64> = pa
        .iter()
        .flat_map(|p| pb.iter().map(move |q| p.distance(*q)))
        .collect();
    let d = |i: usize, j: usize| grid[i * n + j];
    let mut minima: Vec<(f64, usize, usize)> = Vec::new();
    for i in 0..n {
        for j in 0..n {
            let here = d(i, j);
            let (i0, i1) = (i.saturating_sub(1), (i + 1).min(n - 1));
            let (j0, j1) = (j.saturating_sub(1), (j + 1).min(n - 1));
            let lowest = (i0..=i1).all(|k| (j0..=j1).all(|l| d(k, l) >= here));
            if lowest {
                minima.push((here, i, j));
            }
        }
    }
    minima.sort_by(|x, y| x.0.total_cmp(&y.0));
    let mut best = minima.first().map_or(f64::INFINITY, |m| m.0);
    let mut starts: Vec<(usize, usize)> = Vec::new();
    for &(_, i, j) in &minima {
        if starts.len() == STARTS {
            break;
        }
        if starts
            .iter()
            .any(|&(k, l)| k.abs_diff(i) <= 3 && l.abs_diff(j) <= 3)
        {
            continue;
        }
        starts.push((i, j));
        best = best.min(refine(a, b, (at(a.range, i), at(b.range, j))));
    }
    best
}

/// What was asked and answered for an ordered pair of kinds.
#[derive(Default)]
struct Tally {
    asked: usize,
    met: usize,
    yes: usize,
    no: usize,
    unknown: usize,
    wrong: usize,
}

/// Pairs drawn at each scale.
const PAIRS: usize = 400;

/// Seeded random pairs of pieces of every kind, at 1e-3, 1, 1e3 and 1e6,
/// round the origin or 10 or 1000 sizes from it, the threshold a hundredth
/// or a ten-thousandth of the size: the second piece moved so that a place
/// of it lies a part of the threshold (0 to 0.95) or a few thresholds or
/// more (1.5 to 40) from a place of the first, in a random direction.
/// Wherever the oracle ([`least`], and the distance at the places built
/// to meet) finds the pieces nearer than the threshold, less what
/// rounding could take from the oracle's distance (1e-12 of the distance
/// from the origin), `curves_apart` must not say `Yes`, either way round;
/// a `No` is within the threshold.
#[test]
fn random_pairs_that_meet_are_never_proven_apart() {
    let mut rng = Rng(0x0C0F_FEE5_EED0_2911);
    let parts = [0.0, 0.3, 0.7, 0.95, 1.5, 4.0, 40.0];
    let mut table: BTreeMap<(Kind, Kind), Tally> = BTreeMap::new();
    let mut wrong: Vec<String> = Vec::new();
    for scale in [1e-3, 1.0, 1e3, 1e6] {
        for case in 0..PAIRS {
            let far = [0.0, 10.0, 1e3][rng.pick(3)] * scale;
            let center = rng.direction() * far;
            let (ka, kb) = (KINDS[rng.pick(KINDS.len())], KINDS[rng.pick(KINDS.len())]);
            let a = piece(ka, &mut rng, scale, center);
            let unmoved = piece(kb, &mut rng, scale, center);
            let threshold = [1e-2, 1e-4][rng.pick(2)] * scale;
            let (sa, sb) = (
                rng.range(a.range.0, a.range.1),
                rng.range(unmoved.range.0, unmoved.range.1),
            );
            let part = parts[rng.pick(parts.len())];
            let target = a.curve.eval(sa) + rng.direction() * (part * threshold);
            let b = moved(&unmoved, target - unmoved.curve.eval(sb));
            let built = a.curve.eval(sa).distance(b.curve.eval(sb));
            let found = least(&a, &b).min(built);
            let met = found < threshold - 1e-12 * (far + 10.0 * scale);
            let answers = both_ways((&a.curve, a.range), (&b.curve, b.range), threshold);
            for (key, answer) in [(ka, kb), (kb, ka)].into_iter().zip(answers) {
                let tally = table.entry(key).or_default();
                tally.asked += 1;
                tally.met += usize::from(met);
                match answer {
                    Apart::Yes => tally.yes += 1,
                    Apart::No { distance, .. } => {
                        tally.no += 1;
                        assert!(
                            distance <= threshold,
                            "{scale:e} #{case}: seen at {distance:e}, over {threshold:e}"
                        );
                    }
                    Apart::Unknown => tally.unknown += 1,
                }
                if met && answer == Apart::Yes {
                    tally.wrong += 1;
                    wrong.push(format!(
                        "{scale:e} #{case}: {:?} first, {:?} second, {far:e} from the origin: \
                         proven apart at {threshold:e}, the oracle {found:e} (built {built:e})",
                        key.0, key.1
                    ));
                }
            }
        }
    }
    println!("first second: asked, met; yes, no, unknown; wrong");
    for ((first, second), t) in &table {
        println!(
            "{first:?} {second:?}: {}, {}; {}, {}, {}; {}",
            t.asked, t.met, t.yes, t.no, t.unknown, t.wrong
        );
    }
    assert!(
        wrong.is_empty(),
        "{} answers proven apart for pieces the oracle finds within the threshold:\n{}",
        wrong.len(),
        wrong.join("\n")
    );
}
