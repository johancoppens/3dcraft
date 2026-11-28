//! A proof that the checks of [`sound`](super::sound) hold, made without
//! reading every place of the curves.
//!
//! The checks read an answer at places a tolerance apart, up to 131 073
//! of them, and look about each: a tenth of a second to half a second for
//! a long answer, where the march it checks takes a millisecond
//! (docs/design/booleans.md › *The checks of a long answer, proved from its
//! control points*). Nearly always they find nothing: the curves keep
//! clear of each other, every seed is on one, and the answer before lies
//! along them. That can be shown from far fewer places, since a spline
//! lies in the hull of its control points:
//!
//! - *nothing given twice*: two parts of the curves whose boxes are
//!   further apart than the checks look hold no place and stretch for
//!   them, and so do two that each keep within a sag of a segment, the
//!   segments further apart than the sags and the look together (two
//!   curves that run side by side, askew to the axes, part at once so);
//!   and along a run of spans whose control polygon keeps within
//!   60° of one direction a curve gains on that direction at least half
//!   of what it runs, so no place of it has a stretch of it within reach
//!   that the checks count (they count one further along the curve than
//!   256 tolerances). Only where two parts' boxes stay near down to a few
//!   places are those places read, and held as the checks hold them;
//! - *every seed on a curve*: a point of a curve within the seed's room
//!   less the curve's sag between its places there has a stretch within
//!   the room, and is looked for first (down the boxes of the spans, by
//!   Newton's steps along the span's piece: a seed is a point the march
//!   began from); failing that the stretches about the seed are looked
//!   for down the boxes of the curve's parts, and the few places they
//!   come down to read: exactly the checks' answer;
//! - *the answer before on a curve*: a part of a curve of the answer
//!   before lies within its sag of its chord, and a run of the answer's
//!   stretches from beside one end of that chord to beside the other
//!   passes within its own height over the chord's line of every point of
//!   the chord: where the two together are less than the least the checks
//!   allow any place (eight tolerances, where the surfaces cross
//!   squarely), every place of the part is on a curve. Parts for which
//!   that does not show are halved, down to a few places read and asked
//!   as the checks ask them. And a span of the answer before that the
//!   answer has too (a march asked again steps as the first did wherever
//!   nothing changed for it, and its fit has the same control points
//!   there) needs none of that: its pieces are one curve.
//!
//! Every place read here is a place the checks read, bit for bit (the
//! same parameter, the same evaluation), and every stretch held to a
//! place is held as they hold it. Where anything is found, or cannot be
//! shown, nothing is concluded: the checks are asked ([`holds`] is
//! `false`), and say what they said before there was a proof. So an
//! answer is taken with the proof exactly where it was taken without.
//!
//! Every bound that decides allows [`SLACK`] tolerances for rounding,
//! which grows with the coordinates, not with the tolerance: the proof
//! is tried only where the rounding its numbers can have at their
//! magnitude is within that ([`rounding`]: up to 1.4e10 tolerances from
//! the origin for cubic curves), and left to the checks beyond (the
//! review of 2026-11-28 found a proof the checks refute at 1e13).

// `!(x > 0.0)` is deliberate: unlike `x <= 0.0` it is also true for NaN.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use super::super::meet::MeetingCurve;
use super::sound::{self, Work, to_segment};
use crate::{Curve3, CurvePiece, NurbsCurve, piece_points_over};
use craft3d_math::Vec3;
use std::cell::{OnceCell, RefCell};
use std::collections::BTreeMap;
use std::rc::Rc;

/// The most places of a part that is read place by place.
const LEAF: usize = 8;
/// The most knot spans a part reaches over whose pieces are cut to it;
/// over more, the control points of all of them stand for it.
const CUT_SPANS: usize = 8;
/// The most spans a run that keeps one way is followed over.
const RUN: usize = 24;
/// How near, in tolerances, a curve passes a place of the answer before
/// for the place to be on it whatever the angle of the surfaces there:
/// the checks allow `4 + 4 / sin θ`, eight at the least.
const SURE: f64 = 7.9;
/// What rounding is allowed for, in tolerances, wherever a bound decides:
/// it bounds the rounding where [`rounding`] says it does.
const SLACK: f64 = 1e-3;

/// How far, at the most, rounding moves what a bound of the proof
/// decides, against what the checks compute, in units of `ε M` (`ε` is
/// `f64::EPSILON`, `M` the largest magnitude of a coordinate of the
/// curves' control points and the seeds, [`largest`]), for polynomial
/// splines of degree `p` at the most: `75 p + 90`. [`holds`] tries the
/// proof only where that is within [`SLACK`] tolerances (for cubics,
/// within 1.4e10 tolerances of the origin).
///
/// Counted from the operations, to first order. A rounding of a result
/// `r` is at most `ε/2 |r|`; a point off by `e` in each coordinate is
/// off by `√3 e` (the counts below are of that, rounded up); two points
/// of coordinates within `M` are within `2 √3 M` of each other.
///
/// - *A blend* `x (1 − α) + y α` (de Boor's, Boehm's, de Casteljau's)
///   rounds four times (`1 − α` within `ε/4` for `α` in `[0, 1]`, two
///   products, the sum): `1.25 ε M` a coordinate. Its factor, a quotient
///   of two differences of knots or parameters, is rounded three times,
///   `1.5 ε α`, which moves the blend by `1.5 ε |y − x| ≤ 3 ε M`: `4.25
///   ε M` a blend. What `x` and `y` are off by carries through (a convex
///   combination). The weights of a polynomial spline stay exactly one
///   through every blend (`fl(fl(1 − α) + α)` is one), so neither they nor
///   the divisions by them add anything.
/// - *A place*, de Boor's `p` blends: `7.4 p`. *A control point of a
///   span's Bézier piece* (`bezier_piece`: the span's two end knots
///   inserted until each is `p`-fold, `2 (p − 1)` blends at the most):
///   `14.8 (p − 1)` ([`PIECE`]). *A point of a hull*, such a piece cut
///   at both ends of the range (`piece_points_over`: two de Casteljau
///   splits of `p` blends): `29.5 p − 14.7`. *A point of a piece at a
///   share* ([`Line::near_on`]: `p` blends at an exact share, `1.25` each,
///   and the share kept to the range read through two quotients, `3 p`):
///   `22.1 p − 14.7`.
/// - *The distance of a point to a segment* (`sound::to_segment`, as the
///   checks compute it too): the segment's direction (`1.8`), its share's
///   roundings moving the foot along the segment (`2 ε` of the point's
///   distance from the start and of the segment's length: `13.9`), the
///   foot's product and sum (`2.6`), the distance's own (`6.1`): `26`.
///   [`between`]: for segments nearly parallel its ends' distances, the
///   sine (`2.8 ε`) times the longer one's length and the difference,
///   `38`; for others the vector between the nearest points found
///   (`17.3`) along the normal, with the product and the quotient (`13`),
///   `31`. [`to_line`]: the line's direction (`4.5 ε` of the point's
///   distance from it, twice), the rest of the projection and the length,
///   `49`.
/// - *What a bound decides* adds up all that lies between its numbers and
///   the checks': two parts apart ([`Proof::given`]: the places of each
///   to their hull, the hulls' segments to each other, the two sags, the
///   checks' distance) `2 (7.4 p + 29.5 p − 14.7) + 38 + 3 × 26 = 73.8 p
///   + 86.6`; the answer before beside the answer ([`Proof::kept`]: its
///   places to their hull and its sag, the answer's places to theirs and
///   its height, the checks' distance) `73.8 p + 71.6`; a part off a
///   point ([`Line::stretch`]) `36.9 p + 63.3`; a span the answer has too
///   ([`same_spans`]: both pieces, both places, the checks' distance)
///   `44.4 p − 3.6`; a seed on a curve ([`Line::passes_near`]) `29.5 p
///   + 11.3`. (The sags these use count the rounding of the pieces
///   themselves, [`Line::sag_made`].)
///
/// The most, two parts apart, is under `75 p + 90` by more than the
/// rounding of numbers the size of the tolerance (distances compared
/// with radii of up to 64 tolerances, to a few `ε` of themselves).
fn rounding(degree: usize) -> f64 {
    75.0 * degree as f64 + 90.0
}

/// What a control point of a span's Bézier piece may be off by, in units
/// of `ε M` for each degree past the first ([`rounding`]).
const PIECE: f64 = 14.8;
/// The fewest places for which a proof is tried (below, the checks are
/// as soon made), and how many of them there are to be for each seed
/// (the checks, their places once on the grids, look for a seed sooner
/// than it is looked for here: with many seeds to a place they are left
/// to it).
const WORTH: usize = 512;
const PLACES_A_SEED: usize = 8;
/// How many places either way of a stretch found within reach of a point
/// the nearest stretch to the point is looked for ([`Proof::beside`]).
const WINDOW: usize = 16;

/// The most spans of the answer a chord beside one of its spans is
/// looked for in ([`Line::sag_about`]).
const BESIDE_SPANS: usize = 16;

/// A box: its least and its greatest corner.
type Box3 = (Vec3, Vec3);
/// A part of a curve: the curve, and the first and the last of its places.
type Part = (usize, usize, usize);

/// What holds a part of a curve: a box about it, and a segment with how
/// far from it the part strays at the most.
#[derive(Clone, Copy)]
struct Bound {
    around: Box3,
    along: (Vec3, Vec3),
    sag: f64,
}

/// The spans of width of a curve, in order, each with the box of its
/// control points (which holds the curve on the span), and the boxes of
/// them together by halves: `boxes[m + i]` is the box of the `i`-th of
/// the `m` spans, `boxes[i]` holds `boxes[2 i]` and `boxes[2 i + 1]`, and
/// `boxes[1]` all.
struct Spans {
    spans: Vec<usize>,
    boxes: Vec<Box3>,
}
/// Where a stretch of the answer lies beside a place: the answer's curve,
/// the stretch's first place, and how near it lies; `None`: nowhere.
type Beside = Option<(usize, usize, f64)>;

/// How far apart two boxes are.
fn gap(a: &Box3, b: &Box3) -> f64 {
    (a.0 - b.1).max(b.0 - a.1).max(Vec3::ZERO).length()
}

/// How far a point is from a box.
fn off(p: Vec3, b: &Box3) -> f64 {
    (b.0 - p).max(p - b.1).max(Vec3::ZERO).length()
}

/// The distance from `p` to the line through `a` and `b` (to `a`, where
/// they are one point).
fn to_line(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    match (b - a).normalized() {
        Some(u) => {
            let d = p - a;
            (d - u * d.dot(u)).length()
        }
        None => p.distance(a),
    }
}

/// The greater of two numbers, and not a number where either is not
/// (`f64::max` drops it): a bound made of one that is not a number holds
/// nothing, and no comparison with it shows anything.
fn most(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else {
        a.max(b)
    }
}

/// The largest magnitude of a coordinate of the control points of the
/// curves asked of (the answer's and the answer before's) and of the
/// seeds: what the rounding of the proof's numbers grows with
/// ([`rounding`]). Not a number where one is not.
fn largest(q: &Asked) -> f64 {
    let none: &[Vec3] = &[];
    q.curves
        .iter()
        .chain(q.before)
        .flat_map(|c| match &c.curve {
            Curve3::Nurbs(curve) => curve.control_points(),
            _ => none,
        })
        .chain(q.seeds.iter().map(|(p, _)| p))
        .fold(0.0, |m, p| {
            most(most(m, p.x.abs()), most(p.y.abs(), p.z.abs()))
        })
}

/// No more than the distance between two segments, and that distance
/// to within what rounds ([`rounding`]). Two segments are nearest at an
/// end of one of them, or where a line crosses both squarely, which is
/// then where their lines are nearest. Where they are far from parallel
/// that is told apart; where they are nearly parallel (the sine of their
/// angle under a ten-thousandth, where the place their lines are nearest
/// is rounding) an end is nearest to within the longer one's length times
/// the chord of that angle (the nearest points moved together towards
/// one end part by no more than that), which is taken off.
fn between(a: (Vec3, Vec3), b: (Vec3, Vec3)) -> f64 {
    let ends = to_segment(a.0, b.0, b.1)
        .min(to_segment(a.1, b.0, b.1))
        .min(to_segment(b.0, a.0, a.1))
        .min(to_segment(b.1, a.0, a.1));
    let (d1, d2, r) = (a.1 - a.0, b.1 - b.0, a.0 - b.0);
    let (l1, l2) = (d1.length(), d2.length());
    let n = d1.cross(d2);
    let sine = n.length() / (l1 * l2);
    if !sine.is_finite() {
        // (A segment that is a point.)
        return ends;
    }
    if sine <= 1e-4 {
        // (The chord, `2 sin(θ/2)`, is `sin θ / cos(θ/2)`, and
        // `cos(θ/2)` is `√((1 + |cos θ|) / 2)`: over the sine by up to
        // 1.3e-9 of it here, which is not rounding.)
        let cosine = (d1.dot(d2) / (l1 * l2)).abs().min(1.0);
        return ends - l1.max(l2) * sine / ((1.0 + cosine) / 2.0).sqrt();
    }
    let (aa, ee, bb) = (d1.dot(d1), d2.dot(d2), d1.dot(d2));
    let (c, f) = (d1.dot(r), d2.dot(r));
    let denom = aa * ee - bb * bb;
    let (s, t) = ((bb * f - c * ee) / denom, (aa * f - bb * c) / denom);
    if (0.0..=1.0).contains(&s) && (0.0..=1.0).contains(&t) {
        // (Along the normal from the nearest points found, which lie
        // as near each other as the segments do, and not from the
        // segments' starts: the normal's direction is right to rounding
        // over the sine, which a long way from start to start would carry
        // into the distance.)
        ends.min((r + d1 * s - d2 * t).dot(n).abs() / n.length())
    } else {
        ends
    }
}

/// The point of a Bézier piece of weights one at share `s` of its span,
/// and its derivative by `s`.
fn piece_at(points: &[(Vec3, f64)], s: f64) -> Option<(Vec3, Vec3)> {
    if let [p0, p1, p2, p3] = points {
        let (a, b, c) = (p0.0.lerp(p1.0, s), p1.0.lerp(p2.0, s), p2.0.lerp(p3.0, s));
        let (d, e) = (a.lerp(b, s), b.lerp(c, s));
        return Some((d.lerp(e, s), (e - d) * 3.0));
    }
    let mut q: Vec<Vec3> = points.iter().map(|x| x.0).collect();
    let degree = q.len().checked_sub(1)?;
    let mut tangent = Vec3::ZERO;
    while q.len() > 1 {
        if let [x, y] = q.as_slice() {
            tangent = (*y - *x) * degree as f64;
        }
        q = q
            .windows(2)
            .filter_map(|w| match w {
                [x, y] => Some(x.lerp(*y, s)),
                _ => None,
            })
            .collect();
    }
    Some((*q.first()?, tangent))
}

/// The legs of the control polygon that the derivative of a spline of
/// `degree` is made of on its knot span `k` (a combination of them with
/// weights that are not negative): those between the span's control
/// points.
fn legs(ctrl: &[Vec3], degree: usize, k: usize) -> impl Iterator<Item = Vec3> + '_ {
    ctrl.get(k.saturating_sub(degree)..=k)
        .unwrap_or(&[])
        .windows(2)
        .filter_map(|w| match w {
            [a, b] => Some(*b - *a),
            _ => None,
        })
}

/// One curve of an answer, as the checks read it, with what bounds it.
struct Line<'a> {
    of: &'a MeetingCurve,
    curve: &'a NurbsCurve,
    /// The number the curve's range is divided by, and the last of its
    /// places (`sound::chords`).
    n: f64,
    count: usize,
    /// For each knot span, the span after the last of the run from it on
    /// along which the control polygon keeps within 60° of one direction
    /// (the span itself where it has no such run).
    run: Vec<usize>,
    /// What holds the parts asked for so far.
    boxes: RefCell<BTreeMap<(usize, usize), Option<Bound>>>,
    /// The Bézier pieces of the spans asked for so far, and how far the
    /// curve strays from the chords between its places about them
    /// ([`Line::sag_about`]).
    pieces: RefCell<BTreeMap<usize, Option<Rc<CurvePiece>>>>,
    sags: RefCell<BTreeMap<usize, Option<f64>>>,
    /// The boxes of the spans, once asked for.
    spans: OnceCell<Spans>,
    /// How far a control point of a Bézier piece of the curve may be from
    /// where exact arithmetic puts it ([`PIECE`]).
    rounding: f64,
}

impl<'a> Line<'a> {
    /// `None` for a curve no bound is made for here: not a polynomial
    /// spline, or read beyond its domain. `magnitude` is what no
    /// coordinate of its control points is larger than ([`largest`]).
    fn new(of: &'a MeetingCurve, length: f64, spacing: f64, magnitude: f64) -> Option<Self> {
        let Curve3::Nurbs(curve) = &of.curve else {
            return None;
        };
        let degree = curve.degree();
        let ctrl = curve.control_points();
        let (t0, t1) = of.range;
        let (d0, d1) = curve.domain();
        if degree < 1
            || !curve.weights().iter().all(|w| *w == 1.0)
            || !ctrl.iter().all(|p| p.is_finite())
            || !(t0 >= d0 && t1 <= d1 && t1 > t0)
        {
            return None;
        }
        let (n, count) = sound::chords(length, spacing);
        let mut run = vec![0_usize; ctrl.len()];
        for k in degree..ctrl.len() {
            let mut end = k;
            if let Some(way) = legs(ctrl, degree, k).find_map(Vec3::normalized) {
                while end < ctrl.len()
                    && end - k < RUN
                    && legs(ctrl, degree, end).all(|l| l.dot(way) >= 0.5 * l.length())
                {
                    end += 1;
                }
            }
            if let Some(slot) = run.get_mut(k) {
                *slot = end;
            }
        }
        Some(Self {
            of,
            curve,
            n,
            count: count as usize,
            run,
            boxes: RefCell::new(BTreeMap::new()),
            pieces: RefCell::new(BTreeMap::new()),
            sags: RefCell::new(BTreeMap::new()),
            spans: OnceCell::new(),
            rounding: PIECE * degree.saturating_sub(1) as f64 * f64::EPSILON * magnitude,
        })
    }

    /// The boxes of the spans of width.
    fn spans(&self) -> &Spans {
        self.spans.get_or_init(|| {
            let (degree, ctrl) = (self.curve.degree(), self.curve.control_points());
            let (mut spans, mut leaves) = (Vec::new(), Vec::new());
            for k in degree..ctrl.len() {
                if self.wide(k)
                    && let Some(points) = ctrl.get(k - degree..=k)
                    && let Some(first) = points.first()
                {
                    spans.push(k);
                    leaves.push(
                        points
                            .iter()
                            .fold((*first, *first), |(a, b), p| (a.min(*p), b.max(*p))),
                    );
                }
            }
            let m = spans.len();
            let mut boxes = vec![(Vec3::ZERO, Vec3::ZERO); m];
            boxes.extend(leaves);
            for i in (1..m).rev() {
                if let (Some(l), Some(r)) =
                    (boxes.get(2 * i).copied(), boxes.get(2 * i + 1).copied())
                    && let Some(slot) = boxes.get_mut(i)
                {
                    *slot = (l.0.min(r.0), l.1.max(r.1));
                }
            }
            Spans { spans, boxes }
        })
    }

    /// Whether the curve passes within `radius` of `p` less its sag
    /// between its places there (and `slack`), at a point it is read at:
    /// a stretch between two of its places then lies within `radius` of
    /// `p`, as the checks hold it. Looked for down the boxes of the spans
    /// and along each span they leave; `false` says nothing. A span looked
    /// along counts one. `None` where the work runs out.
    fn passes_near(&self, p: Vec3, radius: f64, slack: f64, work: &mut Work) -> Option<bool> {
        let tree = self.spans();
        let m = tree.spans.len();
        let mut stack = vec![1_usize];
        while let Some(i) = stack.pop() {
            let Some(b) = tree.boxes.get(i) else {
                continue;
            };
            if m == 0 || off(p, b) > radius {
                continue;
            }
            if i < m {
                stack.push(2 * i);
                stack.push(2 * i + 1);
                continue;
            }
            work.charge(1)?;
            if let Some(k) = tree.spans.get(i - m)
                && self.near_on(*k, p, radius, slack)
            {
                return Some(true);
            }
        }
        Some(false)
    }

    /// [`Line::passes_near`] on span `k`: the foot of `p` on the span's
    /// piece is looked for by Newton's steps from its foot on the piece's
    /// chord, kept to the part of the span the curve is read on, and the
    /// point come to is held to `p`.
    fn near_on(&self, k: usize, p: Vec3, radius: f64, slack: f64) -> bool {
        let (Some(piece), Some(sag)) = (self.piece(k), self.sag_about(k)) else {
            return false;
        };
        let ((a, b), points) = &*piece;
        let (t0, t1) = self.of.range;
        let (lo, hi) = ((a.max(t0) - a) / (b - a), (b.min(t1) - a) / (b - a));
        let (Some(first), Some(last)) = (points.first(), points.last()) else {
            return false;
        };
        if !(hi > lo) {
            return false;
        }
        let chord = last.0 - first.0;
        let along = (p - first.0).dot(chord) / chord.dot(chord);
        let from = if along.is_finite() { along } else { 0.5 };
        let mut s = from.clamp(lo, hi);
        for _ in 0..4 {
            let Some((c, d)) = piece_at(points, s) else {
                return false;
            };
            let step = (p - c).dot(d) / d.dot(d);
            if !step.is_finite() {
                break;
            }
            s = (s + step).clamp(lo, hi);
        }
        piece_at(points, s).is_some_and(|(c, _)| c.distance(p) + sag <= radius - slack)
    }

    /// Whether knot span `k` has a width.
    fn wide(&self, k: usize) -> bool {
        let knots = self.curve.knots();
        matches!((knots.get(k), knots.get(k + 1)), (Some(a), Some(b)) if b > a)
    }

    /// The Bézier piece of knot span `k` (`None` for a span of no width),
    /// kept for the next time it is asked.
    fn piece(&self, k: usize) -> Option<Rc<CurvePiece>> {
        if let Some(known) = self.pieces.borrow().get(&k) {
            return known.clone();
        }
        let made = self.curve.bezier_piece(k).map(Rc::new);
        self.pieces.borrow_mut().insert(k, made.clone());
        made
    }

    /// How far the curve strays from the chord between two of its places
    /// in a row, at the most, where the chord has a place on span `k` or
    /// ends within a chord's width of it. Any point of the curve between
    /// two places is no further from one of them than half a chord's width
    /// in the parameter times the greatest speed of the spans there (a
    /// piece's is at most its degree times the legs of its control
    /// polygon over its width); and where the curve turns no corner there
    /// (every knot between those spans repeated less often than the
    /// degree, so its first derivative is continuous), no further from
    /// the chord than an eighth of the square of that width times the
    /// greatest second derivative (a piece's is at most `d (d - 1)` times
    /// its control points' second differences over the square of its
    /// width). The lesser of the two; `None` where that is not had (too
    /// many spans there, or a number that is not finite). The legs and
    /// the second differences are of the pieces as made, so each is
    /// counted with what rounding may have taken off it (twice and four
    /// times [`Line::rounding`]): a piece of a span much shorter than a
    /// chord's width would otherwise carry that rounding into the sag
    /// many times over. Kept for the next time it is asked.
    fn sag_about(&self, k: usize) -> Option<f64> {
        if let Some(known) = self.sags.borrow().get(&k) {
            return *known;
        }
        let made = self.sag_made(k);
        self.sags.borrow_mut().insert(k, made);
        made
    }

    /// [`Line::sag_about`], made.
    fn sag_made(&self, k: usize) -> Option<f64> {
        let (t0, t1) = self.of.range;
        let width = (t1 - t0) / self.n;
        let (a, b) = self.piece(k)?.0;
        // (Half a width more than the chord's: the places' parameters
        // are rounded.)
        let (first, last) = (
            self.curve.span_at((a - 1.5 * width).max(t0)),
            self.curve.span_at((b + 1.5 * width).min(t1)),
        );
        if last.saturating_sub(first) > BESIDE_SPANS {
            return None;
        }
        let degree = self.curve.degree();
        let d = degree as f64;
        let (mut speed, mut bend) = (0.0_f64, 0.0_f64);
        let mut smooth = true;
        let mut joint: Option<usize> = None;
        for j in first..=last {
            let Some(piece) = self.piece(j) else {
                continue;
            };
            if joint.is_some_and(|before| j.saturating_sub(before) >= degree) {
                smooth = false;
            }
            joint = Some(j);
            let ((lo, hi), points) = &*piece;
            let span = hi - lo;
            let leg = points
                .windows(2)
                .filter_map(|w| match w {
                    [x, y] => Some((y.0 - x.0).length()),
                    _ => None,
                })
                .fold(0.0, most);
            let second = points
                .windows(3)
                .filter_map(|w| match w {
                    [x, y, z] => Some((x.0 - y.0 * 2.0 + z.0).length()),
                    _ => None,
                })
                .fold(0.0, most);
            speed = most(speed, d * (leg + 2.0 * self.rounding) / span);
            bend = most(
                bend,
                d * (d - 1.0) * (second + 4.0 * self.rounding) / (span * span),
            );
        }
        let (by_speed, by_bend) = (0.5 * width * speed, 0.125 * width * width * bend);
        let sag = if smooth && by_bend < by_speed {
            by_bend
        } else {
            by_speed
        };
        sag.is_finite().then_some(sag)
    }

    /// The parameter of place `k`, as the checks have it.
    fn t(&self, k: usize) -> f64 {
        let (t0, t1) = self.of.range;
        t0 + (t1 - t0) * k as f64 / self.n
    }

    /// Place `k`, as the checks read it.
    fn at(&self, k: usize) -> Vec3 {
        self.of.curve.eval(self.t(k))
    }

    /// The places `lo..=hi`.
    fn places(&self, lo: usize, hi: usize) -> Vec<Vec3> {
        (lo..=hi).map(|k| self.at(k)).collect()
    }

    /// How many places apart two places are along the curve (the shorter
    /// way round, where it is closed): the curve between them is no
    /// longer than that many of its longest chord.
    fn apart(&self, a: usize, b: usize) -> usize {
        let d = a.abs_diff(b);
        if self.of.closed {
            d.min(self.count.saturating_sub(d))
        } else {
            d
        }
    }

    /// Whether the curve from place `lo` to place `hi` keeps one way: its
    /// spans there are of one run. (The checks tell how far along a
    /// stretch is by their chords, each off by up to twice a place's
    /// rounding: where the proof is tried ([`rounding`]), all of them
    /// together by under 20 of the 128 tolerances a run keeps clear by.)
    fn one_way(&self, lo: usize, hi: usize) -> bool {
        let (first, last) = (
            self.curve.span_at(self.t(lo)),
            self.curve.span_at(self.t(hi)),
        );
        self.run.get(first).is_some_and(|end| last < *end)
    }

    /// Points whose hull holds the curve from place `lo` to place `hi`
    /// (so those places, and the chords between them): the control points
    /// of its spans there, each span's piece cut to the part where they
    /// are few. `None` where none are had.
    fn hull(&self, lo: usize, hi: usize) -> Option<Vec<Vec3>> {
        let (ta, tb) = (self.t(lo), self.t(hi));
        if !(tb > ta) {
            return None;
        }
        let (first, last) = (self.curve.span_at(ta), self.curve.span_at(tb));
        if last.saturating_sub(first) > CUT_SPANS {
            let from = first.checked_sub(self.curve.degree())?;
            return self
                .curve
                .control_points()
                .get(from..=last)
                .map(<[Vec3]>::to_vec);
        }
        let mut points = Vec::new();
        for k in first..=last {
            let Some(piece) = self.piece(k) else {
                continue;
            };
            let (a, b) = piece.0;
            let (from, to) = (ta.max(a), tb.min(b));
            if to > from {
                points.extend(piece_points_over(&piece, (from, to))?);
            }
        }
        (!points.is_empty()).then_some(points)
    }

    /// What holds [`Line::hull`]: its box, and the segment from its first
    /// point to its last with how far from it its points lie at the most
    /// (a hull lies as near a segment as its points do). Kept for the next
    /// time it is asked.
    fn bound(&self, lo: usize, hi: usize) -> Option<Bound> {
        if let Some(known) = self.boxes.borrow().get(&(lo, hi)) {
            return *known;
        }
        let made = self.hull(lo, hi).and_then(|points| {
            let (first, last) = (*points.first()?, *points.last()?);
            Some(Bound {
                around: points
                    .iter()
                    .fold((first, first), |(a, b), p| (a.min(*p), b.max(*p))),
                along: (first, last),
                sag: points
                    .iter()
                    .map(|p| to_segment(*p, first, last))
                    .fold(0.0, most),
            })
        });
        self.boxes.borrow_mut().insert((lo, hi), made);
        made
    }

    /// The first place of a stretch between two of the places `lo..=hi`
    /// that lies within `radius` of `p`, with how near it lies: found by
    /// the boxes of the part's halves, and held to `p` as the checks hold
    /// a stretch. `Some(None)` where there is none (exactly: a part is
    /// left out only where its box is further off); `None` where the work
    /// runs out.
    fn stretch(
        &self,
        p: Vec3,
        radius: f64,
        (lo, hi): (usize, usize),
        slack: f64,
        work: &mut Work,
    ) -> Option<Option<(usize, f64)>> {
        work.charge(1)?;
        if let Some(b) = self.bound(lo, hi)
            && (off(p, &b.around) > radius + slack
                || to_segment(p, b.along.0, b.along.1) - b.sag > radius + slack)
        {
            return Some(None);
        }
        let wide = hi.saturating_sub(lo);
        if wide <= LEAF {
            let places = self.places(lo, hi);
            work.charge(places.len())?;
            for (j, w) in places.windows(2).enumerate() {
                if let [x, y] = w {
                    let d = to_segment(p, *x, *y);
                    if d <= radius {
                        return Some(Some((lo + j, d)));
                    }
                }
            }
            return Some(None);
        }
        let mid = lo + wide / 2;
        if let Some(found) = self.stretch(p, radius, (lo, mid), slack, work)? {
            return Some(Some(found));
        }
        self.stretch(p, radius, (mid, hi), slack, work)
    }
}

/// What the checks are asked of an answer ([`holds`]).
pub(super) struct Asked<'a> {
    /// The tolerance, and the furthest a seed or a place of the answer
    /// before is looked for (`sound::ROOM` tolerances).
    pub(super) tol: f64,
    pub(super) reach: f64,
    /// The answer's curves.
    pub(super) curves: &'a [MeetingCurve],
    /// The places about which nothing is given twice (within each radius
    /// of its point).
    pub(super) keep_out: &'a [(Vec3, f64)],
    /// The seeds a curve is to pass, each with how near.
    pub(super) seeds: &'a [(Vec3, f64)],
    /// The curves of the answer before, and the zones of both marches
    /// (no place of the answer before within one is asked).
    pub(super) before: &'a [MeetingCurve],
    pub(super) both: &'a [(Vec3, f64)],
    /// Whether a place of the answer before is asked at all.
    pub(super) asked: &'a dyn Fn(Vec3) -> bool,
    /// How near a curve is to pass a place of the answer before (`None`
    /// where that is not told and the place not asked), and what telling
    /// it counts.
    pub(super) room: &'a dyn Fn(Vec3) -> Option<f64>,
    pub(super) feet: usize,
}

/// The answer's curves with their bounds, and what is asked of them.
struct Proof<'a> {
    q: &'a Asked<'a>,
    lines: Vec<Line<'a>>,
    slack: f64,
    /// The work counted at which the proof is given up for the checks:
    /// the places' number past where it began (the checks count some
    /// eight a place; a proof that comes to anything counts a hundredth
    /// of that, and two or three a seed).
    limit: usize,
    /// For each curve of the answer before, by knot span, how many spans
    /// before it are not spans of the answer too ([`same_spans`]):
    /// a part whose spans all are needs nothing shown.
    other: Vec<Vec<usize>>,
    /// Where the places of the answer before asked for so far lie on the
    /// answer: by the curve before and the place, the answer's curve, the
    /// first place of a stretch of it within [`SURE`] tolerances, and how
    /// near that lies.
    found: RefCell<BTreeMap<(usize, usize), Beside>>,
}

impl Proof<'_> {
    /// Whether a place of one of two parts, asked as the checks ask it
    /// (not a curve's first place, not kept out), may have a stretch of
    /// the other within the checks' reach that they would count. `None`
    /// where the work runs out.
    fn given(&self, a: Part, b: Part, work: &mut Work) -> Option<bool> {
        work.charge(1)?;
        let (Some(la), Some(lb)) = (self.lines.get(a.0), self.lines.get(b.0)) else {
            return Some(true);
        };
        if work.done() > self.limit {
            return Some(true);
        }
        if a.0 == b.0 && la.one_way(a.1.min(b.1), a.2.max(b.2)) {
            return Some(false);
        }
        let near = sound::NEAR * self.q.tol + self.slack;
        if let (Some(x), Some(y)) = (la.bound(a.1, a.2), lb.bound(b.1, b.2))
            && (gap(&x.around, &y.around) > near
                || between(x.along, y.along) - x.sag - y.sag > near)
        {
            return Some(false);
        }
        let (wa, wb) = (a.2.saturating_sub(a.1), b.2.saturating_sub(b.1));
        if wa <= LEAF && wb <= LEAF {
            return self.given_at(a, b, work);
        }
        if a == b {
            let mid = a.1 + wa / 2;
            let (l, r) = ((a.0, a.1, mid), (a.0, mid, a.2));
            return Some(
                self.given(l, l, work)? || self.given(r, r, work)? || self.given(l, r, work)?,
            );
        }
        if wa >= wb {
            let mid = a.1 + wa / 2;
            Some(self.given((a.0, a.1, mid), b, work)? || self.given((a.0, mid, a.2), b, work)?)
        } else {
            let mid = b.1 + wb / 2;
            Some(self.given(a, (b.0, b.1, mid), work)? || self.given(a, (b.0, mid, b.2), work)?)
        }
    }

    /// [`Proof::given`] of two parts of a few places, read and held place
    /// by place.
    fn given_at(&self, a: Part, b: Part, work: &mut Work) -> Option<bool> {
        let (Some(la), Some(lb)) = (self.lines.get(a.0), self.lines.get(b.0)) else {
            return Some(true);
        };
        let (pa, pb) = (la.places(a.1, a.2), lb.places(b.1, b.2));
        work.charge(pa.len() + pb.len())?;
        Some(
            self.near_stretch(la, a, &pa, b, &pb)
                || (a != b && self.near_stretch(lb, b, &pb, a, &pa)),
        )
    }

    /// Whether a place of part `a` (its places `pa`, of the curve `line`)
    /// that the checks ask has a stretch of part `b` within their reach.
    /// A stretch of the same curve no more than four places along it is
    /// none they count (they count one further along than four cells of
    /// 64 tolerances and a chord); any other is taken for one.
    fn near_stretch(&self, line: &Line, a: Part, pa: &[Vec3], b: Part, pb: &[Vec3]) -> bool {
        let near = sound::NEAR * self.q.tol;
        for (i, p) in pa.iter().enumerate() {
            let s = a.1 + i;
            if s == 0 || self.q.keep_out.iter().any(|(c, r)| p.distance(*c) <= *r) {
                continue;
            }
            for (j, w) in pb.windows(2).enumerate() {
                if a.0 == b.0 && line.apart(s, b.1 + j) <= 4 {
                    continue;
                }
                if let [x, y] = w
                    && to_segment(*p, *x, *y) <= near
                {
                    return true;
                }
            }
        }
        false
    }

    /// Where a stretch of the answer's curves lies within `radius` of
    /// `p`: the curve, the stretch's first place and how near it lies
    /// (`Some(None)`: nowhere, exactly). `None` where the work runs out.
    fn passes(&self, p: Vec3, radius: f64, work: &mut Work) -> Option<Beside> {
        for (which, line) in self.lines.iter().enumerate() {
            if let Some((place, d)) = line.stretch(p, radius, (0, line.count), self.slack, work)? {
                return Some(Some((which, place, d)));
            }
        }
        Some(None)
    }

    /// Whether a curve of the answer passes `p` near enough for a stretch
    /// of it to lie within `radius` of `p` ([`Line::passes_near`]);
    /// `false` says nothing. `None` where the work runs out.
    fn near(&self, p: Vec3, radius: f64, work: &mut Work) -> Option<bool> {
        work.charge(1)?;
        for line in &self.lines {
            if line.passes_near(p, radius, self.slack, work)? {
                return Some(true);
            }
        }
        Some(false)
    }

    /// Whether every place `lo..=hi` of a curve of the answer before (the
    /// `which`-th) that the checks ask is on a curve of the answer, as
    /// they ask it. `Some(false)` where one is not, or it does not show.
    /// `None` where the work runs out.
    fn kept(
        &self,
        before: &Line,
        which: usize,
        (lo, hi): (usize, usize),
        work: &mut Work,
    ) -> Option<bool> {
        work.charge(1)?;
        if work.done() > self.limit {
            return Some(false);
        }
        // Spans the answer has too.
        let (first, last) = (
            before.curve.span_at(before.t(lo)),
            before.curve.span_at(before.t(hi)),
        );
        if let Some(other) = self.other.get(which)
            && let (Some(from), Some(to)) = (other.get(first), other.get(last + 1))
            && from == to
        {
            return Some(true);
        }
        let sure = SURE * self.q.tol;
        if let Some(hull) = before.hull(lo, hi) {
            // Wholly within a zone: none of its places is asked.
            if self
                .q
                .both
                .iter()
                .any(|(c, r)| hull.iter().all(|x| x.distance(*c) <= *r - self.slack))
            {
                return Some(true);
            }
            // The part within its sag of its chord, and the answer's
            // stretches from beside one end of the chord to beside the
            // other within their height over the chord's line.
            let (pi, pj) = (before.at(lo), before.at(hi));
            work.charge(2)?;
            if let (Some((la, ka, da)), Some((lb, kb, db))) = (
                self.beside(which, lo, pi, work)?,
                self.beside(which, hi, pj, work)?,
            ) && la == lb
                && let Some(line) = self.lines.get(la)
                && let Some(over) = line.hull(ka.min(kb), ka.max(kb) + 1)
            {
                work.charge((hull.len() + over.len()) / 8)?;
                let sag = hull.iter().map(|x| to_segment(*x, pi, pj)).fold(0.0, most);
                let height = over.iter().map(|x| to_line(*x, pi, pj)).fold(0.0, most);
                if sag + most(height, 2.0 * most(da, db)) <= sure - self.slack {
                    return Some(true);
                }
            }
        }
        let wide = hi.saturating_sub(lo);
        if wide <= LEAF {
            for s in lo..=hi {
                work.charge(1)?;
                let p = before.at(s);
                // (Within the least the checks allow any place: on a
                // curve whatever its own room is.)
                if !(self.q.asked)(p) || self.passes(p, sure, work)?.is_some() {
                    continue;
                }
                work.charge(self.q.feet)?;
                let Some(room) = (self.q.room)(p) else {
                    continue;
                };
                if room <= self.q.reach && self.passes(p, room, work)?.is_none() {
                    return Some(false);
                }
            }
            return Some(true);
        }
        let mid = lo + wide / 2;
        Some(
            self.kept(before, which, (lo, mid), work)?
                && self.kept(before, which, (mid, hi), work)?,
        )
    }

    /// [`Proof::passes`] within [`SURE`] tolerances of place `place` of
    /// the `which`-th curve of the answer before, kept for the part that
    /// asks it next.
    fn beside(&self, which: usize, place: usize, p: Vec3, work: &mut Work) -> Option<Beside> {
        if let Some(known) = self.found.borrow().get(&(which, place)) {
            return Some(*known);
        }
        // (The stretch found is the first within reach, which may be
        // some way along the curve from the nearest: a chord's two ends
        // are held to where the answer passes them, so the nearest of the
        // stretches about the one found is taken.)
        let mut found = self.passes(p, SURE * self.q.tol, work)?;
        if let Some((line, first, near)) = found
            && let Some(read) = self.lines.get(line)
        {
            let lo = first.saturating_sub(WINDOW);
            let hi = first.saturating_add(WINDOW + 1).min(read.count);
            let places = read.places(lo, hi);
            work.charge(places.len())?;
            let mut best = (first, near);
            for (j, w) in places.windows(2).enumerate() {
                if let [x, y] = w {
                    let d = to_segment(p, *x, *y);
                    if d < best.1 {
                        best = (lo + j, d);
                    }
                }
            }
            found = Some((line, best.0, best.1));
        }
        self.found.borrow_mut().insert((which, place), found);
        Some(found)
    }
}

/// For each curve of the answer before, by knot span, how many of the
/// spans before it are not shown to be spans of the answer too: a span of
/// width is one where a span of the answer has its control points bit for
/// bit, the two spans' Bézier pieces are within `sure` of each other
/// together with how far the answer strays from the chords between its
/// places there, and the answer is read over all of its span. Every place
/// of the answer before on such a span is then within `sure` of a stretch
/// of the answer: its piece and the answer's are one curve to the
/// distance of their control points, at the same share of the span.
fn same_spans(lines: &[Line], old: &[Line], sure: f64, work: &mut Work) -> Option<Vec<Vec<usize>>> {
    let bits = |points: &[Vec3]| -> Vec<[u64; 3]> {
        points
            .iter()
            .map(|p| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()])
            .collect()
    };
    let mut spans: BTreeMap<Vec<[u64; 3]>, (usize, usize)> = BTreeMap::new();
    for (which, line) in lines.iter().enumerate() {
        let (degree, ctrl) = (line.curve.degree(), line.curve.control_points());
        work.charge(ctrl.len())?;
        for k in degree..ctrl.len() {
            if line.wide(k)
                && let Some(points) = ctrl.get(k - degree..=k)
            {
                spans.insert(bits(points), (which, k));
            }
        }
    }
    let mut other = Vec::with_capacity(old.len());
    for before in old {
        let (degree, ctrl) = (before.curve.degree(), before.curve.control_points());
        work.charge(ctrl.len())?;
        let mut count = vec![0_usize; ctrl.len() + 2];
        let mut unlike = 0_usize;
        for k in 0..=ctrl.len() {
            if let Some(slot) = count.get_mut(k) {
                *slot = unlike;
            }
            if k < degree || k >= ctrl.len() || !before.wide(k) {
                continue;
            }
            let same = ctrl
                .get(k - degree..=k)
                .and_then(|points| spans.get(&bits(points)))
                .and_then(|&(which, span)| {
                    let line = lines.get(which)?;
                    let (mine, theirs) = (before.piece(k)?, line.piece(span)?);
                    let (a, b) = theirs.0;
                    let (t0, t1) = line.of.range;
                    if !(a >= t0 && b <= t1) || mine.1.len() != theirs.1.len() {
                        return None;
                    }
                    let apart = mine
                        .1
                        .iter()
                        .zip(&theirs.1)
                        .map(|(x, y)| x.0.distance(y.0))
                        .fold(0.0, most);
                    (apart + line.sag_about(span)? <= sure).then_some(())
                });
            if same.is_none() {
                unlike += 1;
            }
        }
        if let Some(slot) = count.get_mut(ctrl.len() + 1) {
            *slot = unlike;
        }
        other.push(count);
    }
    Some(other)
}

/// Whether the checks of an answer hold for sure: nothing given twice,
/// every seed on a curve, every place of the answer before that is asked
/// on a curve. `Some(false)` where that is not shown (a stretch may be
/// given twice, a seed or a place is missed, a curve is none this is made
/// for, the answer is short enough for the checks to be as soon made, or
/// its coordinates so large against the tolerance that rounding may be
/// more than the bounds allow for, [`rounding`]): the checks are to be
/// asked. `None` where the work runs out.
pub(super) fn holds(q: &Asked, work: &mut Work) -> Option<bool> {
    let magnitude = largest(q);
    let Some((lengths, spacing)) = sound::sizes(q.curves, q.tol, work) else {
        return Some(false);
    };
    let mut lines = Vec::with_capacity(q.curves.len());
    for (c, length) in q.curves.iter().zip(&lengths) {
        match Line::new(c, *length, spacing, magnitude) {
            Some(line) => lines.push(line),
            None => return Some(false),
        }
    }
    let mut old = Vec::with_capacity(q.before.len());
    if !q.before.is_empty() {
        let Some((lengths, spacing)) = sound::sizes(q.before, q.tol, work) else {
            return Some(false);
        };
        for (c, length) in q.before.iter().zip(&lengths) {
            match Line::new(c, *length, spacing, magnitude) {
                Some(line) => old.push(line),
                None => return Some(false),
            }
        }
    }
    let places: usize = lines.iter().chain(&old).map(|l| l.count + 1).sum();
    if places < WORTH || q.seeds.len().saturating_mul(PLACES_A_SEED) > places {
        return Some(false);
    }
    let degree = lines
        .iter()
        .chain(&old)
        .map(|l| l.curve.degree())
        .max()
        .unwrap_or(0);
    if !(rounding(degree) * f64::EPSILON * magnitude <= SLACK * q.tol) {
        return Some(false);
    }
    let mut proof = Proof {
        q,
        slack: SLACK * q.tol,
        limit: work.done().saturating_add(places),
        lines,
        other: Vec::new(),
        found: RefCell::new(BTreeMap::new()),
    };
    for (i, a) in proof.lines.iter().enumerate() {
        for (j, b) in proof.lines.iter().enumerate().skip(i) {
            if proof.given((i, 0, a.count), (j, 0, b.count), work)? {
                return Some(false);
            }
        }
    }
    for (p, room) in q.seeds {
        if work.done() > proof.limit {
            return Some(false);
        }
        if !proof.near(*p, *room, work)? && proof.passes(*p, *room, work)?.is_none() {
            return Some(false);
        }
    }
    if !old.is_empty() {
        proof.other = same_spans(&proof.lines, &old, (SURE - SLACK) * q.tol, work)?;
    }
    for (which, before) in old.iter().enumerate() {
        if !proof.kept(before, which, (0, before.count), work)? {
            return Some(false);
        }
    }
    Some(true)
}

#[cfg(test)]
mod tests {
    #![allow(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::indexing_slicing
    )]

    use super::*;

    const TOL: f64 = 1e-6;

    /// The curve through `points`, each span a straight cubic, as a fit
    /// of a march has its knots (each joint's twice).
    fn through(points: &[Vec3], closed: bool) -> MeetingCurve {
        let mut knots = vec![0.0; 4];
        let mut ctrl = vec![points[0]];
        let mut total = 0.0;
        for (k, w) in points.windows(2).enumerate() {
            if k > 0 {
                knots.extend([total; 2]);
            }
            ctrl.push(w[0].lerp(w[1], 1.0 / 3.0));
            ctrl.push(w[0].lerp(w[1], 2.0 / 3.0));
            total += w[0].distance(w[1]);
        }
        ctrl.push(*points.last().unwrap());
        knots.extend([total; 4]);
        MeetingCurve {
            curve: Curve3::Nurbs(NurbsCurve::polynomial(3, knots, ctrl).unwrap()),
            range: (0.0, total),
            closed,
            tangent: false,
            exact: false,
            deviation: 0.0,
        }
    }

    /// Points along an arc of radius `r` about `c` in the plane z = `c.z`,
    /// from angle `from` to `to`, `n` chords.
    fn arc(c: Vec3, r: f64, from: f64, to: f64, n: usize) -> Vec<Vec3> {
        use craft3d_math::Portable;
        (0..=n)
            .map(|k| {
                let a = from + (to - from) * k as f64 / n as f64;
                c + Vec3::new(r * a.pcos(), r * a.psin(), 0.0)
            })
            .collect()
    }

    /// What the checks themselves say of the curves: how long a stretch
    /// is given twice, how many seeds are missed, and how many places of
    /// the answer before are lost with every place asked and allowed
    /// `room`; and the work they counted.
    fn checks(
        curves: &[MeetingCurve],
        keep_out: &[(Vec3, f64)],
        seeds: &[(Vec3, f64)],
        before: &[MeetingCurve],
        room: f64,
    ) -> ((f64, usize, usize), usize) {
        let mut work = Work::new(usize::MAX);
        let reach = sound::ROOM * TOL;
        let places = sound::Places::new(curves, TOL, reach, &mut work).unwrap();
        let twice = places.twice(TOL, keep_out, &mut work).unwrap();
        let mut missed = 0;
        for (p, r) in seeds {
            if !places.passes(*p, *r, &mut work).unwrap() {
                missed += 1;
            }
        }
        let mut lost = 0;
        if !before.is_empty() {
            for p in sound::places_of(before, TOL, reach, &mut work).unwrap() {
                if !places.passes(p, room, &mut work).unwrap() {
                    lost += 1;
                }
            }
        }
        ((twice, missed, lost), work.done())
    }

    /// The proof of the same, and the work it counted.
    fn proved(
        curves: &[MeetingCurve],
        keep_out: &[(Vec3, f64)],
        seeds: &[(Vec3, f64)],
        before: &[MeetingCurve],
        room: f64,
    ) -> (bool, usize) {
        let mut work = Work::new(usize::MAX);
        let held = holds(
            &Asked {
                tol: TOL,
                reach: sound::ROOM * TOL,
                curves,
                keep_out,
                seeds,
                before,
                both: &[],
                asked: &|_| true,
                room: &|_| Some(room),
                feet: 2,
            },
            &mut work,
        )
        .unwrap();
        (held, work.done())
    }

    /// The points of two arcs of 27 000 and 26 000 tolerances that keep
    /// 60 tolerances and more clear of each other, 192 chords each.
    fn arcs() -> [Vec<Vec3>; 2] {
        [
            arc(Vec3::ZERO, 1e-2, 0.2, 2.9, 192),
            arc(Vec3::new(0.0, 5e-3, 0.0), 1e-2, 3.4, 6.0, 192),
        ]
    }

    /// The curves through them, lifted by `lift` tolerances.
    fn lifted(lift: f64) -> Vec<MeetingCurve> {
        arcs()
            .iter()
            .map(|points| {
                let up: Vec<Vec3> = points
                    .iter()
                    .map(|p| *p + Vec3::new(0.0, 0.0, lift * TOL))
                    .collect();
                through(&up, false)
            })
            .collect()
    }

    /// Where the checks find nothing, the proof holds, for a fraction of
    /// their work; and it never holds where they find something: a
    /// stretch given twice, a seed off the curves, a place of the answer
    /// before that no curve passes.
    #[test]
    fn the_proof_holds_only_where_the_checks_do() {
        let curves = lifted(0.0);
        let on = |c: &MeetingCurve, share: f64| c.curve.eval(c.range.1 * share);
        let seeds = [
            (on(&curves[0], 0.31), 6.0 * TOL),
            (on(&curves[1], 0.77), 6.0 * TOL),
        ];
        // The answer before: the same curves half a tolerance beside.
        let before = lifted(0.5);
        let room = 8.0 * TOL;
        let (found, counted) = checks(&curves, &[], &seeds, &before, room);
        assert_eq!(found, (0.0, 0, 0));
        let (held, proving) = proved(&curves, &[], &seeds, &before, room);
        assert!(held, "{proving} counted");
        assert!(2 * proving < counted, "{proving} of {counted}");
        // Seeds all along the curves are each found from a point of
        // their curve: a few counts a seed.
        let many: Vec<(Vec3, f64)> = (1..200_u32)
            .map(|k| {
                let c = &curves[(k % 2) as usize];
                (on(c, f64::from(k) / 200.0), 6.0 * TOL)
            })
            .collect();
        let (all, with_many) = proved(&curves, &[], &many, &[], room);
        let (none, without) = proved(&curves, &[], &[], &[], room);
        assert!(all && none);
        assert!(with_many - without < 199 * 8, "{with_many} and {without}");
        // And the answer before the answer itself, span for span: nothing
        // of it is looked for at all.
        let (same, at_once) = proved(&curves, &[], &seeds, &curves, room);
        assert!(same && at_once < proving, "{at_once} of {proving}");

        // A third curve along the first, a tolerance beside it over some
        // 320 tolerances: given twice.
        let mut twice = curves.clone();
        let along: Vec<Vec3> = (0..=6)
            .map(|k| on(&curves[0], 0.4 + 0.002 * f64::from(k)) + Vec3::new(0.0, 0.0, TOL))
            .collect();
        twice.push(through(&along, false));
        assert!(checks(&twice, &[], &[], &[], room).0.0 > 100.0 * TOL);
        assert!(!proved(&twice, &[], &[], &[], room).0);
        // Kept out about it, nothing is given twice, and it shows.
        let about = [(on(&twice[2], 0.5), 400.0 * TOL)];
        assert_eq!(checks(&twice, &about, &[], &[], room).0.0, 0.0);
        assert!(proved(&twice, &about, &[], &[], room).0);

        // A seed 20 tolerances off the curves, asked within 6.
        let off = [(
            on(&curves[0], 0.5) + Vec3::new(0.0, 0.0, 20.0 * TOL),
            6.0 * TOL,
        )];
        assert_eq!(checks(&curves, &[], &off, &[], room).0.1, 1);
        assert!(!proved(&curves, &[], &off, &[], room).0);

        // An answer before with an arc the answer has not.
        let mut more = before.clone();
        more.push(through(
            &arc(Vec3::new(3e-2, 0.0, 0.0), 2e-3, 0.0, 1.0, 9),
            false,
        ));
        assert!(checks(&curves, &[], &[], &more, room).0.2 > 100);
        assert!(!proved(&curves, &[], &[], &more, room).0);
        // And one 20 tolerances beside the answer: lost where a place is
        // allowed 8. Where it is allowed 30 the checks keep it; the
        // proof, sure of a place only within eight, would have to ask
        // every place, and leaves it to them.
        let beside = lifted(20.0);
        assert!(checks(&curves, &[], &[], &beside, room).0.2 > 100);
        assert!(!proved(&curves, &[], &[], &beside, room).0);
        assert_eq!(checks(&curves, &[], &[], &beside, 30.0 * TOL).0.2, 0);
        assert!(!proved(&curves, &[], &[], &beside, 30.0 * TOL).0);
    }

    /// `between` is never more than the distance between two segments,
    /// and near it: where a line crosses both squarely, where they run
    /// side by side or in a line, where an end is nearest, where one is a
    /// point, and where they cross at a shallow angle (there under the
    /// distance by no more than their length times the angle's sine).
    #[test]
    fn the_distance_between_two_segments_is_not_overstated() {
        let v = Vec3::new;
        let cases = [
            (
                (v(-1.0, 0.0, 0.0), v(1.0, 0.0, 0.0)),
                (v(0.0, -1.0, 0.1), v(0.0, 1.0, 0.1)),
                0.1,
            ),
            (
                (v(0.0, 0.0, 0.0), v(1.0, 0.0, 0.0)),
                (v(0.2, 0.3, 0.0), v(1.4, 0.3, 0.0)),
                0.3,
            ),
            (
                (v(0.0, 0.0, 0.0), v(1.0, 0.0, 0.0)),
                (v(1.5, 0.0, 0.0), v(3.0, 0.0, 0.0)),
                0.5,
            ),
            (
                (v(0.0, 0.0, 0.0), v(1.0, 0.0, 0.0)),
                (v(2.0, 1.0, 0.0), v(2.0, 3.0, 0.0)),
                2.0_f64.sqrt(),
            ),
            (
                (v(0.0, 0.0, 0.0), v(0.0, 0.0, 0.0)),
                (v(1.0, -1.0, 0.0), v(1.0, 1.0, 0.0)),
                1.0,
            ),
            (
                (v(0.0, 0.0, 0.0), v(1.0, 0.0, 0.0)),
                (v(3.0, 1.0, 0.0), v(3.0, 2.0, 0.0)),
                5.0_f64.sqrt(),
            ),
        ];
        for (a, b, d) in cases {
            for got in [between(a, b), between(b, a)] {
                assert!(
                    (d - 1e-9..=d + 1e-12).contains(&got),
                    "{a:?} {b:?}: {got} for {d}"
                );
            }
        }
        let a = (v(0.0, 0.0, 0.0), v(1.0, 0.0, 0.0));
        let b = (v(0.0, -1e-6, 1e-3), v(1.0, 1e-6, 1e-3));
        let got = between(a, b);
        assert!((1e-3 - 3e-6..=1e-3).contains(&got), "{got}");
        // Two segments 2e9 long, askew to the axes, at a sine of 2e-4
        // (past the nearly parallel), their lines 2 apart where both are
        // halfway (to 3e-9, the rounding of the points made here), one
        // the other way round so that their starts are 2e9 apart: read
        // along the normal from the starts, whose direction is right only
        // to rounding over the sine, the distance came out 1.1e-5 over
        // (2.3e-5 with them 3e9 off the origin), more than [`rounding`]
        // allows; from the nearest points found, 4.5e-8 and 7.2e-8 (an
        // emulation of the arithmetic in exact and in rounded numbers,
        // 2026-11-28).
        let z = v(0.3, -0.4, 1.0);
        let z = z * (1.0 / z.length());
        let x = v(1.0, 0.2, 0.0);
        let x = x - z * x.dot(z);
        let x = x * (1.0 / x.length());
        let y = z.cross(x);
        let (l, sine): (f64, f64) = (1e9, 2e-4);
        let u = x * (1.0 - sine * sine).sqrt() + y * sine;
        for centre in [Vec3::ZERO, v(3e9, -1e9, 2e9)] {
            let a = (centre + x * -l, centre + x * l);
            let b = (centre + u * l + z * 2.0, centre + u * -l + z * 2.0);
            for got in [between(a, b), between(b, a)] {
                assert!(
                    (2.0 - 1e-6..=2.0 + 1e-6).contains(&got),
                    "{centre:?}: {got}"
                );
            }
        }
    }

    /// The greatest of numbers one of which is not a number is not one
    /// either, wherever it is among them: a bound made of it holds
    /// nothing.
    #[test]
    fn a_number_that_is_not_one_is_kept_by_the_greatest() {
        assert_eq!(most(1.0, 2.0), 2.0);
        assert!(most(f64::NAN, 2.0).is_nan() && most(2.0, f64::NAN).is_nan());
        for numbers in [
            [f64::NAN, 3.0, 2.0],
            [1.0, f64::NAN, 2.0],
            [1.0, 3.0, f64::NAN],
        ] {
            assert!(
                numbers.iter().copied().fold(0.0, most).is_nan(),
                "{numbers:?}"
            );
        }
        // And a sag or a height of it shows nothing.
        let sag = [0.5, f64::NAN].iter().copied().fold(0.0, most);
        assert!(!(sag + most(0.1, 0.2) <= 7.9));
    }

    /// Two straight curves 2 to 2.004 tolerances apart side by side in
    /// random directions, at 1e6 to 1e13 tolerances from the origin, the
    /// checks made beside every proof that holds (the review of
    /// 2026-11-28: with a slack of a thousandth of a tolerance whatever
    /// the coordinates, a proof the checks find a place within two
    /// tolerances of the other curve for held at 3e12, and 9 of 362 at
    /// 1e13 were refuted). Wherever the proof holds the checks find no
    /// place within two tolerances of the other curve; within the
    /// magnitude where [`SLACK`] bounds the rounding (1.4e10 tolerances
    /// for these cubics) it holds for most pairs (those more than 2.001
    /// tolerances apart, about three in four), and beyond it is not
    /// tried.
    #[test]
    fn far_from_the_origin_the_proof_holds_only_where_the_checks_do() {
        let mut seed = 0x1234_5678_9abc_def1_u64;
        let mut next = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / 9_007_199_254_740_992.0
        };
        let mut unit = move || loop {
            let w = Vec3::new(next() * 2.0 - 1.0, next() * 2.0 - 1.0, next() * 2.0 - 1.0);
            let l = w.length();
            if (0.1..=1.0).contains(&l) {
                return (w * (1.0 / l), next());
            }
        };
        let pairs = 500;
        for ratio in [1e6, 1e10, 1e12, 3e12, 1e13] {
            let at = Vec3::new(0.6, -0.8, 0.3) * (ratio * TOL);
            let (mut held, mut found, mut refuted) = (0, 0, 0);
            for _ in 0..pairs {
                let (u, _) = unit();
                let (w, share) = unit();
                let w = w.cross(u).normalized().unwrap_or(Vec3::Z);
                let d = (2.0 + 0.004 * share) * TOL;
                let a: Vec<Vec3> = (0..=8_u32)
                    .map(|k| at + u * (2000.0 * TOL * f64::from(k) / 8.0))
                    .collect();
                let b: Vec<Vec3> = a.iter().map(|p| *p + w * d).collect();
                let curves = [through(&a, false), through(&b, false)];
                if !proved(&curves, &[], &[], &[], 8.0 * TOL).0 {
                    continue;
                }
                held += 1;
                let ((twice, missed, lost), _) = checks(&curves, &[], &[], &[], 8.0 * TOL);
                found += usize::from(twice > 0.0);
                refuted += usize::from(!(twice <= 8.0 * TOL && missed == 0 && lost == 0));
            }
            eprintln!(
                "far from the origin, {ratio:e} tolerances: {pairs} pairs, {held} proved, {found} of them with a place the checks find within two tolerances of the other curve, {refuted} refuted"
            );
            assert_eq!((found, refuted), (0, 0), "{ratio:e}");
            if ratio <= 1e10 {
                assert!(2 * held > pairs, "{ratio:e}: {held}");
            } else {
                assert_eq!(held, 0, "{ratio:e}");
            }
        }
    }

    /// A closed curve is not given twice where it comes round to its
    /// start, and one that goes round twice is: the proof holds for the
    /// first and not for the second.
    #[test]
    fn a_loop_is_proved_once_round_and_not_twice() {
        let turn = std::f64::consts::TAU;
        let once = [through(&arc(Vec3::ZERO, 3e-3, 0.0, turn, 40), true)];
        assert_eq!(checks(&once, &[], &[], &[], 8.0 * TOL).0.0, 0.0);
        assert!(proved(&once, &[], &[], &[], 8.0 * TOL).0);
        let again = [through(&arc(Vec3::ZERO, 3e-3, 0.0, 2.0 * turn, 80), true)];
        assert!(checks(&again, &[], &[], &[], 8.0 * TOL).0.0 > 1000.0 * TOL);
        assert!(!proved(&again, &[], &[], &[], 8.0 * TOL).0);
    }

    /// A curve that is no polynomial spline, and an answer of few places,
    /// are left to the checks; and out of work, nothing is said.
    #[test]
    fn what_no_bound_is_made_for_is_left_to_the_checks() {
        let line = MeetingCurve {
            curve: Curve3::Line(crate::Line::through(Vec3::ZERO, Vec3::X).unwrap()),
            range: (0.0, 1e-2),
            closed: false,
            tangent: false,
            exact: true,
            deviation: 0.0,
        };
        assert!(!proved(&[line], &[], &[], &[], 8.0 * TOL).0);
        let short = [through(&arc(Vec3::ZERO, 1e-4, 0.0, 1.0, 8), false)];
        assert!(!proved(&short, &[], &[], &[], 8.0 * TOL).0);
        let curves = lifted(0.0);
        let asked = Asked {
            tol: TOL,
            reach: sound::ROOM * TOL,
            curves: &curves,
            keep_out: &[],
            seeds: &[],
            before: &[],
            both: &[],
            asked: &|_| true,
            room: &|_| None,
            feet: 2,
        };
        // (Its two curves' lengths count 128: with less, the checks are
        // left to say they cannot be read; with two more, the proof stops
        // on its third part.)
        assert_eq!(holds(&asked, &mut Work::new(100)), Some(false));
        assert_eq!(holds(&asked, &mut Work::new(130)), None);
        assert_eq!(holds(&asked, &mut Work::new(usize::MAX)), Some(true));
    }
}
