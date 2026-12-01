//! The trace of a spline face beyond a smooth edge that a translation
//! along the edge carries into itself (a spline extruded along the edge).
//!
//! **The trace.** In the plane across the edge the face is its profile
//! carried along the extrusion into that plane: an affine image of the
//! profile, a rational curve with the same knots and weights
//! ([`Profile::of`]), the same in every plane across the edge. It is
//! held here in its rational Bézier pieces, each of which lies in the
//! convex hull of its control points (every weight positive), and a
//! piece halved by de Casteljau's algorithm is the same curve over a
//! shorter stretch, with a hull that closes in on it.
//!
//! **What is decided, and how.**
//! - *Where the construction puts the foot* ([`Profile::at_distance`]):
//!   the point of the trace at the straight distance from the edge, which
//!   the construction finds by following the face from a nearby point, so
//!   it is taken only where it is the one point of the trace at that
//!   distance between the smooth edge and where the face ends. The roots
//!   of `X² + Y² − d² W²` (the distance's square less the distance's, times
//!   the weight's square, a polynomial in Bernstein form whose sign is the
//!   distance's) are counted by the signs of its coefficients (Descartes'
//!   rule for the Bernstein basis: a piece whose coefficients change sign
//!   once holds one root, none holds none), the pieces halved until each
//!   holds none or one; the root found by bisection on the polynomial.
//! - *Whether a stretch reaches past the chamfer's line* ([`reach`]): more
//!   than the tolerance past the line through the feet at a point between
//!   the lines square to it through the feet. A piece whose hull keeps
//!   within the tolerance of the line or wholly beside the strip is clear;
//!   a point of the curve past it by more, between the feet, shows it;
//!   otherwise the piece is halved.
//! - *Whether the face beyond the foot runs into the region between the
//!   feet* ([`runs_in`]): followed from the foot while it lies within the
//!   tolerance of that region, more than the tolerance deep into it. The
//!   pieces are walked in order from the foot: one whose hull or first
//!   point lies out of the region (by more than the tolerance) ends the
//!   walk; a point within the strip deeper than the tolerance, reached
//!   while it is within, shows it; a piece wholly within and nowhere deeper
//!   is passed; others are halved.
//!
//! A piece halved [`DEPTH`] times is a point to rounding, and is decided
//! by its points. A question that needs more than [`PIECES`] pieces is left
//! undecided, and the caller refuses: it never builds on a guess.

// `!(x > 0.0)` is deliberate: unlike `x <= 0.0` it is also true for NaN.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use super::{Across, P, dot, length, sub};
use craft3d_geom::{Curve3, CurvePiece, NurbsCurve, Surface};
use craft3d_math::Vec3;

/// Most halvings of one piece: past them a piece is a point to rounding.
const DEPTH: u32 = 60;

/// Most pieces one question about a trace looks at.
const PIECES: usize = 1 << 14;

/// The highest degree of a profile worked out here.
const MOST_DEGREE: usize = 16;

/// What a question about a trace came to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Held {
    /// Shown by a point of the curve.
    Shown,
    /// Shown not to hold, by the hulls of the curve's pieces.
    Clear,
    /// Neither, within the pieces allowed.
    Undecided,
}

/// Where the construction's foot lies on a trace.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Foot {
    /// At this parameter: the one point of the trace at the distance up to
    /// where its face ends.
    At(f64),
    /// No point of it at the distance before its face ends.
    Past,
    /// More than one, or not decided.
    Unsure,
}

/// A homogeneous point of the plane across the edge: `[w x, w y, w]`.
type H = [f64; 3];

fn mix(a: H, b: H, s: f64) -> H {
    let ([ax, ay, aw], [bx, by, bw]) = (a, b);
    let r = 1.0 - s;
    [r * ax + s * bx, r * ay + s * by, r * aw + s * bw]
}

fn euclid(h: H) -> Option<P> {
    let [x, y, w] = h;
    let p = [x / w, y / w];
    let [px, py] = p;
    (w > 0.0 && px.is_finite() && py.is_finite()).then_some(p)
}

/// The next level of de Casteljau's algorithm at `s`.
fn level(row: &[H], s: f64) -> Vec<H> {
    row.windows(2)
        .filter_map(|pair| match pair {
            [a, b] => Some(mix(*a, *b, s)),
            _ => None,
        })
        .collect()
}

/// A rational Bézier piece of a trace over `[from, to]` of its parameter:
/// its control points, homogeneous, every weight positive and finite.
#[derive(Clone, Debug)]
pub(super) struct Span {
    from: f64,
    to: f64,
    points: Vec<H>,
}

impl Span {
    fn new(from: f64, to: f64, points: Vec<H>) -> Option<Span> {
        let fine = from.is_finite()
            && to.is_finite()
            && from < to
            && points.len() >= 2
            && points
                .iter()
                .all(|&[x, y, w]| x.is_finite() && y.is_finite() && w.is_finite() && w > 0.0);
        fine.then_some(Span { from, to, points })
    }

    /// The point at the local `s` (from 0 at `from` to 1 at `to`), and the
    /// two points of the level before it (whose difference is the way the
    /// piece runs on there).
    fn levels(&self, s: f64) -> Option<(H, H, H)> {
        let mut row = self.points.clone();
        let mut before = None;
        while row.len() > 1 {
            if row.len() == 2 {
                before = Some((*row.first()?, *row.last()?));
            }
            row = level(&row, s);
        }
        let (a, b) = before?;
        Some((*row.first()?, a, b))
    }

    fn point(&self, s: f64) -> Option<P> {
        euclid(self.levels(s)?.0)
    }

    /// The unit direction in which the piece runs on at the local `s`.
    fn direction(&self, s: f64) -> Option<P> {
        let (_, a, b) = self.levels(s)?;
        let d = sub(euclid(b)?, euclid(a)?);
        let size = length(d);
        let [x, y] = d;
        (size > 0.0 && size.is_finite()).then(|| [x / size, y / size])
    }

    /// The piece cut at the local `s`, strictly inside it, into the
    /// stretches before and after.
    fn split(&self, s: f64) -> Option<(Span, Span)> {
        let mut row = self.points.clone();
        let mut left = Vec::with_capacity(row.len());
        let mut right = Vec::with_capacity(row.len());
        while let (Some(first), Some(last)) = (row.first().copied(), row.last().copied()) {
            left.push(first);
            right.push(last);
            row = level(&row, s);
        }
        right.reverse();
        let at = self.from + s * (self.to - self.from);
        Some((
            Span::new(self.from, at, left)?,
            Span::new(at, self.to, right)?,
        ))
    }

    /// The control points as points: a hull that holds the piece.
    fn hull(&self) -> impl Iterator<Item = Option<P>> + '_ {
        self.points.iter().map(|h| euclid(*h))
    }

    /// The piece over the part of `[a, b]` within its own stretch.
    fn within(&self, a: f64, b: f64) -> Option<Span> {
        let width = self.to - self.from;
        let (a, b) = (a.max(self.from), b.min(self.to));
        if !(a < b && width > 0.0) {
            return None;
        }
        let mut piece = self.clone();
        let sb = (b - self.from) / width;
        if sb > 0.0
            && sb < 1.0
            && let Some((left, _)) = piece.split(sb)
        {
            piece = left;
        }
        let sa = (a - piece.from) / (piece.to - piece.from);
        if sa > 0.0
            && sa < 1.0
            && let Some((_, right)) = piece.split(sa)
        {
            piece = right;
        }
        Some(piece)
    }

    /// Its stretch moved to `[from, to]` and run the other way.
    fn turned(self, from: f64, to: f64) -> Option<Span> {
        let mut points = self.points;
        points.reverse();
        Span::new(from, to, points)
    }
}

/// The trace of a face beyond a smooth edge, from that edge on: its pieces
/// in order of the parameter `t` (0 at the smooth edge, growing away from
/// it), and the curve in space, in the plane across the edge, with the
/// parameter `start` of the smooth edge on it and the way `t` runs along
/// the curve's own parameter (`sign`).
#[derive(Clone, Debug)]
pub(super) struct Profile {
    spans: Vec<Span>,
    curve: Curve3,
    start: f64,
    sign: f64,
}

impl Profile {
    /// The trace of a face on `surface` in the plane `across`, from the
    /// smooth edge's point `at` on it, the way the trace of the face before
    /// leaves there (the unit `leaving`): `None` where `surface` is not a
    /// spline extruded along the edge (the extrusion along the edge to
    /// 1e-9 as a sine, as a plane or a cylinder along it is taken), `at` is
    /// not on its trace (within two tolerances), the trace does not go on
    /// along `leaving` or away from it, or its degree is more than
    /// [`MOST_DEGREE`].
    pub(super) fn of(
        surface: &Surface,
        across: &Across,
        at: P,
        leaving: P,
        tol: f64,
    ) -> Option<Profile> {
        let (profile, shift) = super::super::rolling::extrusion(surface, tol)?;
        let size = shift.length();
        let rise = shift.dot(across.along);
        if !(size > 0.0 && shift.cross(across.along).length() <= 1e-9 * size && rise.abs() > 0.0) {
            return None;
        }
        // Each control point carried along the extrusion into the plane:
        // an affine map of the profile's plane onto it, which a rational
        // curve follows with its knots and weights as they are.
        let moved = profile
            .control_points()
            .iter()
            .map(|p| *p + shift * ((across.middle - *p).dot(across.along) / rise))
            .collect();
        let curve = NurbsCurve::new(
            profile.degree(),
            profile.knots().to_vec(),
            moved,
            profile.weights().to_vec(),
        )
        .ok()?;
        if !(1..=MOST_DEGREE).contains(&curve.degree()) {
            return None;
        }
        let point = across.middle + across.lift(at);
        let start = Curve3::Nurbs(curve.clone()).project(point).ok()?;
        if !(curve.eval(start).distance(point) <= 2.0 * tol) {
            return None;
        }
        let (_, derivative) = curve.derivatives(start);
        Profile::from_pieces(
            &curve.bezier_pieces(),
            across,
            leaving,
            derivative,
            start,
            Curve3::Nurbs(curve),
        )
    }

    /// The profile from the curve's Bézier pieces (`pieces`, in space),
    /// its derivative at `start` (the smooth edge's point on it) and the
    /// curve itself.
    fn from_pieces(
        pieces: &[CurvePiece],
        across: &Across,
        leaving: P,
        derivative: Vec3,
        start: f64,
        curve: Curve3,
    ) -> Option<Profile> {
        let tangent = across.offset(derivative);
        let ahead = dot(tangent, leaving) / length(tangent);
        if !(ahead.abs() >= 0.5) {
            return None;
        }
        let sign = ahead.signum();
        let mut spans = Vec::new();
        for ((lo, hi), points) in pieces {
            let flat: Vec<H> = points
                .iter()
                .map(|(p, w)| {
                    let [x, y] = across.flat(*p);
                    [w * x, w * y, *w]
                })
                .collect();
            let span = Span::new(*lo, *hi, flat)?;
            // Its part on the way the trace goes from the smooth edge, by t.
            if sign > 0.0 {
                if let Some(part) = span.within(start, *hi) {
                    let (from, to) = (part.from - start, part.to - start);
                    spans.push(Span::new(from, to, part.points)?);
                }
            } else if let Some(part) = span.within(*lo, start) {
                let (from, to) = (start - part.to, start - part.from);
                spans.push(part.turned(from, to)?);
            }
        }
        if sign < 0.0 {
            spans.reverse();
        }
        (!spans.is_empty()).then_some(Profile {
            spans,
            curve,
            start,
            sign,
        })
    }

    /// Where the trace ends: its curve's end, the way it goes.
    pub(super) fn end(&self) -> f64 {
        self.spans.last().map_or(0.0, |s| s.to)
    }

    /// Whether the trace's curve closes on itself: its points at the two
    /// ends of its domain within `tol` of each other (or not known to be
    /// apart). The surface then closes round the edge's direction, and a
    /// face on it can go on past the seam, onto the part of the curve
    /// before the smooth edge: the stretch from the smooth edge to
    /// [`Profile::end`] does not hold all such a face can reach.
    pub(super) fn closed(&self, tol: f64) -> bool {
        let (first, last) = self.curve.domain();
        !(self.curve.eval(first).distance(self.curve.eval(last)) > tol)
    }

    /// The piece that holds `t`, and where in it `t` lies.
    fn span_at(&self, t: f64) -> Option<(&Span, f64)> {
        let span = self
            .spans
            .iter()
            .find(|s| t <= s.to)
            .or(self.spans.last())?;
        let s = ((t - span.from) / (span.to - span.from)).clamp(0.0, 1.0);
        s.is_finite().then_some((span, s))
    }

    pub(super) fn point(&self, t: f64) -> Option<P> {
        let (span, s) = self.span_at(t)?;
        span.point(s)
    }

    /// The unit direction in which the trace runs on at `t`.
    pub(super) fn direction(&self, t: f64) -> Option<P> {
        let (span, s) = self.span_at(t)?;
        span.direction(s)
    }

    /// The trace from `a` to `b`, in pieces.
    pub(super) fn part(&self, a: f64, b: f64) -> Vec<Span> {
        self.spans.iter().filter_map(|s| s.within(a, b)).collect()
    }

    /// The parameter of `q`, a point within `near` of the trace (its
    /// curve's point nearest it).
    pub(super) fn parameter(&self, across: &Across, q: P, near: f64) -> Option<f64> {
        let point = across.middle + across.lift(q);
        let u = self.curve.project(point).ok()?;
        let t = self.sign * (u - self.start);
        (t.is_finite() && self.curve.eval(u).distance(point) <= near).then_some(t)
    }

    /// Where the construction puts the foot `d` (straight) from the edge's
    /// point, the origin of the plane: the one point of the trace at that
    /// distance between the smooth edge (nearer the edge than `d`) and
    /// `upto`, where its face ends (see the module documentation).
    pub(super) fn at_distance(&self, d: f64, upto: f64) -> Foot {
        let mut found: Option<f64> = None;
        let mut pieces = 0_usize;
        for span in self.part(0.0, upto) {
            let Some(c) = distance_coefficients(&span.points, d) else {
                return Foot::Unsure;
            };
            let mut stack = vec![(c, span.from, span.to, 0_u32)];
            while let Some((c, a, b, depth)) = stack.pop() {
                pieces += 1;
                if pieces > PIECES {
                    return Foot::Unsure;
                }
                let (Some(&first), Some(&last)) = (c.first(), c.last()) else {
                    return Foot::Unsure;
                };
                // A root at an end of a piece (where two pieces meet, or
                // where the face ends) is not told apart from two.
                if !(c.iter().all(|x| x.is_finite()) && first != 0.0 && last != 0.0) {
                    return Foot::Unsure;
                }
                match sign_changes(&c) {
                    0 => {}
                    1 => {
                        if found.is_some() {
                            return Foot::Unsure;
                        }
                        let Some(t) = root(&c, a, b) else {
                            return Foot::Unsure;
                        };
                        found = Some(t);
                    }
                    _ => {
                        if depth >= DEPTH {
                            return Foot::Unsure;
                        }
                        let (left, right) = halves(&c);
                        let middle = 0.5 * (a + b);
                        stack.push((right, middle, b, depth + 1));
                        stack.push((left, a, middle, depth + 1));
                    }
                }
            }
        }
        found.map_or(Foot::Past, Foot::At)
    }
}

/// `C(n, k)`, exact as a float for the degrees here.
fn binomial(n: usize, k: usize) -> f64 {
    let k = k.min(n.saturating_sub(k));
    (0..k).fold(1.0, |c, i| c * (n - i) as f64 / (i + 1) as f64)
}

/// The Bernstein coefficients, over a piece whose control points are the
/// homogeneous `points` (degree `p`), of `X² + Y² − d² W²` (degree `2p`),
/// whose sign is that of the distance from the origin less `d`.
fn distance_coefficients(points: &[H], d: f64) -> Option<Vec<f64>> {
    let p = points.len().checked_sub(1)?;
    if p > MOST_DEGREE {
        return None;
    }
    let twice = 2 * p;
    let mut c = vec![0.0; twice + 1];
    let dd = d * d;
    for (i, &[xi, yi, wi]) in points.iter().enumerate() {
        for (j, &[xj, yj, wj]) in points.iter().enumerate() {
            let slot = c.get_mut(i + j)?;
            *slot += binomial(p, i) * binomial(p, j) * (xi * xj + yi * yj - dd * wi * wj);
        }
    }
    for (m, slot) in c.iter_mut().enumerate() {
        *slot /= binomial(twice, m);
    }
    Some(c)
}

/// How often the signs of `c` change, zeros passed over.
fn sign_changes(c: &[f64]) -> usize {
    let mut last: Option<bool> = None;
    let mut changes = 0;
    for x in c {
        if *x != 0.0 {
            let positive = *x > 0.0;
            if last.is_some_and(|l| l != positive) {
                changes += 1;
            }
            last = Some(positive);
        }
    }
    changes
}

/// The Bernstein polynomial of coefficients `c` at `s`.
fn bernstein_at(c: &[f64], s: f64) -> Option<f64> {
    let mut row = c.to_vec();
    while row.len() > 1 {
        row = row
            .windows(2)
            .filter_map(|pair| match pair {
                [a, b] => Some((1.0 - s) * a + s * b),
                _ => None,
            })
            .collect();
    }
    row.first().copied()
}

/// The coefficients of the two halves of a Bernstein polynomial.
fn halves(c: &[f64]) -> (Vec<f64>, Vec<f64>) {
    let mut row = c.to_vec();
    let mut left = Vec::with_capacity(c.len());
    let mut right = Vec::with_capacity(c.len());
    while let (Some(&first), Some(&last)) = (row.first(), row.last()) {
        left.push(first);
        right.push(last);
        row = row
            .windows(2)
            .filter_map(|pair| match pair {
                [a, b] => Some(0.5 * (a + b)),
                _ => None,
            })
            .collect();
    }
    right.reverse();
    (left, right)
}

/// The root over `[a, b]` of the Bernstein polynomial `c`, whose ends have
/// opposite signs, by bisection.
fn root(c: &[f64], a: f64, b: f64) -> Option<f64> {
    let (first, last) = (*c.first()?, *c.last()?);
    if (first < 0.0) == (last < 0.0) {
        return None;
    }
    let (mut lo, mut hi) = (0.0_f64, 1.0_f64);
    for _ in 0..128 {
        let middle = 0.5 * (lo + hi);
        if !(middle > lo && middle < hi) {
            break;
        }
        if (bernstein_at(c, middle)? < 0.0) == (first < 0.0) {
            lo = middle;
        } else {
            hi = middle;
        }
    }
    let t = a + 0.5 * (lo + hi) * (b - a);
    t.is_finite().then_some(t)
}

/// The least and the most of `g` and of `h` over the hull of a piece.
struct Bounds {
    g: (f64, f64),
    h: (f64, f64),
}

impl Bounds {
    fn of(span: &Span, g: &dyn Fn(P) -> f64, h: &dyn Fn(P) -> f64) -> Option<Bounds> {
        let mut bounds = Bounds {
            g: (f64::INFINITY, f64::NEG_INFINITY),
            h: (f64::INFINITY, f64::NEG_INFINITY),
        };
        for x in span.hull() {
            let x = x?;
            let (gx, hx) = (g(x), h(x));
            if !(gx.is_finite() && hx.is_finite()) {
                return None;
            }
            bounds.g = (bounds.g.0.min(gx), bounds.g.1.max(gx));
            bounds.h = (bounds.h.0.min(hx), bounds.h.1.max(hx));
        }
        Some(bounds)
    }
}

/// Whether the stretch of a trace `spans` reaches more than `tol` past the
/// line through `f0` along the unit `w` (towards its unit normal `n`, away
/// from the edge) at a point between the lines square to it through `f0`
/// and `f0 + len w`: the rule [`super::reach`] decides for a line or an
/// arc.
pub(super) fn reach(spans: &[Span], f0: P, n: P, w: P, len: f64, tol: f64) -> Held {
    let g = |x: P| dot(sub(x, f0), w);
    let h = |x: P| dot(sub(x, f0), n);
    let mut stack: Vec<(Span, u32)> = spans.iter().rev().map(|s| (s.clone(), 0)).collect();
    let mut pieces = 0_usize;
    while let Some((span, depth)) = stack.pop() {
        pieces += 1;
        if pieces > PIECES {
            return Held::Undecided;
        }
        let Some(bounds) = Bounds::of(&span, &g, &h) else {
            return Held::Undecided;
        };
        // Within the tolerance of the line, or wholly beside the strip.
        if bounds.h.1 <= tol || bounds.g.1 < 0.0 || bounds.g.0 > len {
            continue;
        }
        for s in [0.0, 0.5, 1.0] {
            let Some(x) = span.point(s) else {
                return Held::Undecided;
            };
            let at = g(x);
            if at >= 0.0 && at <= len && h(x) > tol {
                return Held::Shown;
            }
        }
        // Halved as far as the numbers go: the hull is its points.
        if depth >= DEPTH {
            continue;
        }
        let Some((left, right)) = span.split(0.5) else {
            continue;
        };
        stack.push((right, depth + 1));
        stack.push((left, depth + 1));
    }
    Held::Clear
}

/// Whether the trace `spans`, from the foot on in order, followed while it
/// lies within the tolerance of the region between the feet (on the
/// edge's side of the line through `f0` along the unit `w`, its unit normal
/// `n` pointing away from the edge, between the lines square to it through
/// `f0` and `f0 + len w`), goes more than `tol` deep into that region, at a
/// point between those lines: the rule [`super::runs_in`] decides for a
/// line or an arc.
pub(super) fn runs_in(spans: &[Span], f0: P, n: P, w: P, len: f64, tol: f64) -> Held {
    let g = |x: P| dot(sub(x, f0), w);
    let h = |x: P| dot(sub(x, f0), n);
    let out = |x: P| {
        let at = g(x);
        h(x) > tol || at < -tol || at > len + tol
    };
    let deep = |x: P| {
        let at = g(x);
        at >= 0.0 && at <= len && -h(x) > tol
    };
    let mut stack: Vec<(Span, u32)> = spans.iter().rev().map(|s| (s.clone(), 0)).collect();
    let mut pieces = 0_usize;
    while let Some((span, depth)) = stack.pop() {
        pieces += 1;
        if pieces > PIECES {
            return Held::Undecided;
        }
        let Some(bounds) = Bounds::of(&span, &g, &h) else {
            return Held::Undecided;
        };
        let Some(first) = span.point(0.0) else {
            return Held::Undecided;
        };
        // Followed no further from where it has left the region: the whole
        // piece out of it, or its start (every piece before it was within).
        let gone = bounds.h.0 > tol || bounds.g.1 < -tol || bounds.g.0 > len + tol;
        if gone || out(first) {
            return Held::Clear;
        }
        if deep(first) {
            return Held::Shown;
        }
        let within = bounds.h.1 <= tol && bounds.g.0 >= -tol && bounds.g.1 <= len + tol;
        if within {
            // Nowhere deeper than the tolerance, or wholly beside the strip
            // (within the tolerance of it), where nothing counts: passed.
            if -bounds.h.0 <= tol || bounds.g.1 < 0.0 || bounds.g.0 > len {
                continue;
            }
            // Wholly within: each of its points is reached.
            for s in [0.5, 1.0] {
                let Some(x) = span.point(s) else {
                    return Held::Undecided;
                };
                if deep(x) {
                    return Held::Shown;
                }
            }
        }
        // Halved as far as the numbers go: a point, decided by its start.
        if depth >= DEPTH {
            continue;
        }
        let Some((left, right)) = span.split(0.5) else {
            continue;
        };
        stack.push((right, depth + 1));
        stack.push((left, depth + 1));
    }
    Held::Clear
}

#[cfg(test)]
mod tests {
    use super::*;
    use craft3d_math::{Frame, Portable};
    use std::f64::consts::FRAC_1_SQRT_2;

    /// The plane across an edge along z through the origin: x and y.
    fn plain() -> Across {
        Across {
            middle: Vec3::ZERO,
            along: Vec3::new(0.0, 0.0, 1.0),
            e1: Vec3::new(1.0, 0.0, 0.0),
            e2: Vec3::new(0.0, 1.0, 0.0),
        }
    }

    /// The trace of `curve` (in the plane z = 0) from its start on.
    fn profile(curve: NurbsCurve) -> Profile {
        let start = curve.domain().0;
        let (_, du) = curve.derivatives(start);
        let across = plain();
        let [x, y] = across.offset(du);
        let size = x.phypot(y);
        Profile::from_pieces(
            &curve.bezier_pieces(),
            &across,
            [x / size, y / size],
            du,
            start,
            Curve3::Nurbs(curve),
        )
        .unwrap()
    }

    /// The circle of radius `r` about `(0, r)`, through the origin,
    /// counter-clockwise from it: the exact rational quadratic.
    fn circle(r: f64) -> NurbsCurve {
        let frame = Frame::new(
            Vec3::new(0.0, r, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(0.0, -1.0, 0.0),
        )
        .unwrap();
        NurbsCurve::circle(&frame, r).unwrap()
    }

    /// The cubic Bézier curve through the points `control` (z = 0).
    fn cubic(control: [P; 4]) -> NurbsCurve {
        NurbsCurve::polynomial(
            3,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            control
                .iter()
                .map(|[x, y]| Vec3::new(*x, *y, 0.0))
                .collect(),
        )
        .unwrap()
    }

    #[test]
    fn a_profile_that_closes_on_itself_bounds_no_face() {
        use super::super::{Way, farthest};
        use craft3d_topo::{Body, BodyKind, FaceId};
        // A face on a surface that closes round the edge's direction can go
        // on past the seam, so the profile's end is no bound of what it
        // reaches: none is given for a whole circle (a spline cylinder's
        // profile), nor for a cubic whose ends lie half a tolerance apart;
        // an open cubic, and one whose ends lie two tolerances apart, give
        // their end. At three scales.
        let body = Body::new(BodyKind::Solid);
        let (face, across) = (FaceId(0), plain());
        for r in [1e-3, 1.0, 1e6] {
            let tol = 1e-6 * r;
            let round = profile(circle(r));
            assert!(round.closed(tol), "{r}");
            let way = Way::Curve(Box::new(round));
            assert_eq!(farthest(&body, face, &across, &way, tol), None, "{r}");
            for (gap, closed) in [(0.5 * tol, true), (2.0 * tol, false), (3.0 * r, false)] {
                let bent = profile(cubic([[0.0, 0.0], [r, 0.0], [r, r], [0.0, gap]]));
                assert_eq!(bent.closed(tol), closed, "{r} {gap}");
                let end = bent.end();
                assert!(end > 0.0, "{r} {gap}");
                let way = Way::Curve(Box::new(bent));
                let expected = (!closed).then_some(end);
                assert_eq!(
                    farthest(&body, face, &across, &way, tol),
                    expected,
                    "{r} {gap}"
                );
            }
        }
    }

    #[test]
    fn the_foot_on_a_circle_is_at_its_chord() {
        // |c(θ)| = 2 r sin(θ / 2) round a circle through the origin: once
        // in its first half, twice round the whole of it.
        for r in [1e-3, 1.0, 1e6] {
            let trace = profile(circle(r));
            let half = 0.5 * trace.end();
            for d in [0.1 * r, r, 1.9 * r] {
                let Foot::At(t) = trace.at_distance(d, half) else {
                    panic!("{r} {d}: {:?}", trace.at_distance(d, half));
                };
                let p = trace.point(t).unwrap();
                let theta = 2.0 * (d / (2.0 * r)).pasin();
                let expected = [r * theta.psin(), r * (1.0 - theta.pcos())];
                assert!(length(sub(p, expected)) <= 1e-12 * r, "{p:?} {expected:?}");
                assert_eq!(trace.at_distance(d, trace.end()), Foot::Unsure, "{r} {d}");
            }
            // Farther than the circle reaches in its first quarter.
            assert_eq!(trace.at_distance(1.9 * r, 0.5 * half), Foot::Past);
        }
    }

    #[test]
    fn a_trace_past_a_line_by_more_than_the_tolerance_is_shown() {
        // The quarter circle of radius 1 about the origin from (1, 0) to
        // (0, 1): past the line x + y = 1 between them by 1 - 1/√2, at its
        // middle.
        let quarter = NurbsCurve::new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(1.0, 1.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
            ],
            vec![1.0, FRAC_1_SQRT_2, 1.0],
        )
        .unwrap();
        let spans = profile(quarter).part(0.0, 1.0);
        let (f0, len) = ([1.0, 0.0], 2.0_f64.sqrt());
        let w = [-FRAC_1_SQRT_2, FRAC_1_SQRT_2];
        let n = [FRAC_1_SQRT_2, FRAC_1_SQRT_2];
        let past = 1.0 - FRAC_1_SQRT_2;
        assert_eq!(reach(&spans, f0, n, w, len, past - 1e-12), Held::Shown);
        assert_eq!(reach(&spans, f0, n, w, len, past + 1e-12), Held::Clear);
        // Seen from the other side it is nowhere past the line.
        let back = [-FRAC_1_SQRT_2, -FRAC_1_SQRT_2];
        assert_eq!(reach(&spans, f0, back, w, len, 1e-12), Held::Clear);
        // Past it, but wholly beside the strip between the feet.
        let beside = [1.0 + 3.0 * w[0], 3.0 * w[1]];
        assert_eq!(reach(&spans, beside, n, w, 1.0, 1e-12), Held::Clear);
    }

    #[test]
    fn a_trace_that_dips_into_the_region_beyond_its_foot_runs_in() {
        // From the foot (0, 0) on the region below y = 0 between x = 0 and
        // 2: the cubic with x = 1.5 t and y = -3 a t (1 - t), whose least is
        // -3a/4 at its middle.
        let (f0, w, n) = ([0.0, 0.0], [1.0, 0.0], [0.0, 1.0]);
        for depth in [0.5, 1e-3] {
            let a = 4.0 * depth / 3.0;
            let spans =
                profile(cubic([[0.0, 0.0], [0.5, -a], [1.0, -a], [1.5, 0.0]])).part(0.0, 1.0);
            assert_eq!(runs_in(&spans, f0, n, w, 2.0, depth - 1e-9), Held::Shown);
            assert_eq!(runs_in(&spans, f0, n, w, 2.0, depth + 1e-9), Held::Clear);
            // The strip on the other side of the foot: out of it at once.
            assert_eq!(runs_in(&spans, f0, n, [-1.0, 0.0], 2.0, 1e-9), Held::Clear);
        }
        // Up past the line first, then deep: followed no further than
        // where it left.
        let spans =
            profile(cubic([[0.0, 0.0], [0.5, 1.0], [1.0, -3.0], [1.5, -1.0]])).part(0.0, 1.0);
        assert!(
            spans
                .iter()
                .any(|s| s.hull().any(|p| p.is_some_and(|[_, y]| y < -1.0)))
        );
        assert_eq!(runs_in(&spans, f0, n, w, 2.0, 1e-9), Held::Clear);
    }
}
