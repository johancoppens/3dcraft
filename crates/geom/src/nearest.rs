//! Which point of a curve's piece is nearest to a place: the one answer to
//! "which point of this edge is nearest", for every caller that asks it of
//! a curve with a range (docs/design/geometry.md › Method › *The nearest
//! point of an edge*).
//!
//! [`Curve3::project`] answers for the whole curve: in closed form on a
//! line or a circle, by samples and Newton's method on an ellipse or a
//! spline, which may settle on another local minimum, and whose foot may
//! lie outside an edge's range where a point inside it is nearer.
//! [`Curve3::nearest_in`] answers for the piece over a range, and proves
//! its answer the nearest to within what it resolves (or says that it was
//! not found): on a line or a circle the whole curve's foot clamped into
//! the range, on an ellipse and a spline branch and bound over the range.
//! Moved here from the boolean's `outline.rs` (consolidation of
//! 2026-11-28, item 6), where it was built and repaired (2026-11-21:
//! docs/design/booleans.md › *A plane cut the boolean's own check refused
//! as an invalid body*).

use crate::{Curve3, CurvePiece, Ellipse, NurbsCurve};
use craft3d_math::{Bbox3, Portable, Vec3};
use std::f64::consts::FRAC_PI_2;

/// How many stretches the search of an ellipse halves before it says
/// that the nearest point was not found. Measured on 2026-11-21 (the
/// review), no ask of a piece of one turn or less looked at more than
/// 16 383: an ellipse all but a circle asked from its centre, every point
/// at one distance, is halved down to a thousandth of that distance over
/// the whole turn (2^14 − 1 stretches). A range of more than about 1.3
/// turns asked so runs out.
const ELLIPSE_STRETCHES: usize = 20_000;

/// How many stretches [`nearest_on_spline`] halves by the curve's one
/// speed bound before it searches by the curve's Bézier pieces instead.
const SPLINE_STRETCHES: usize = 20_000;

/// How many pieces [`nearest_by_pieces`] looks at before it says that the
/// nearest point was not found. What the search costs is set by the curve
/// near the point (the pieces whose boxes come nearer than the nearest
/// sample, down to a thousandth of that distance), not by how its
/// parameter runs: an arc all at one distance from the point, the dearest
/// there is, takes 16 380 a turn (a spline circle asked from its centre,
/// counted on 2026-11-21): four turns in one curve are answered, twenty
/// are not.
const SPLINE_PIECES: usize = 200_000;

/// The part of the size of a curve below which [`nearest_by_pieces`]
/// halves a piece no further: the size is the diagonal of the box of the
/// control points of the range searched, so the floor is the curve's own,
/// a length. Newton's method finishes from a sample that near. (Public for
/// the tests that hold the search to what it resolves.)
#[doc(hidden)]
pub const SPLINE_FLOOR: f64 = 1e-9;

/// How [`Curve3::nearest_in_searched`] searches a spline: for tests that
/// hold the parts of the search, or that need the answer as it was before
/// 2026-11-21. Lines, circles and ellipses are searched alike in each.
#[doc(hidden)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Search {
    /// As [`Curve3::nearest_in`]: by stretches on the curve's speed bound,
    /// and where they run out again by the curve's Bézier pieces.
    Both,
    /// By stretches alone: where they run out, the nearest sample so far,
    /// finished by Newton's method, as every search did before 2026-11-21
    /// (so a test can make a place of an edge go missing).
    Stretches,
    /// By the curve's Bézier pieces alone, from the nearer end of the
    /// range: their nearest sample, not finished by Newton's method.
    Pieces,
}

/// What a search did ([`Curve3::nearest_in_searched`]).
#[doc(hidden)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Searched {
    /// The stretches ran out with one left that could hold a nearer
    /// point: a spline's search went on by its pieces, an ellipse's said
    /// that the nearest point was not found.
    pub ran_out: bool,
    /// How many pieces the search by pieces looked at.
    pub looked: usize,
}

impl Curve3 {
    /// The parameter within `range` of the point of the curve's piece over
    /// `range` nearest to `p`, and its distance from `p`: which point of
    /// an edge is nearest. `None` when it was not found: a place or a range
    /// that is not finite, a distance that is not, a spline whose speed
    /// bound is not finite or whose pieces cannot be had or run out, an
    /// ellipse whose search runs out of stretches. Never a guess: a
    /// caller reads `None` as "no point of the edge is known to be that
    /// near".
    ///
    /// On a line or a circle the distance grows with the parameter's
    /// distance from the nearest point of the whole curve
    /// ([`Curve3::project`], moved by whole turns towards the range,
    /// [`Curve3::lift`]), so that point clamped into the range is the
    /// nearest of the piece. On an ellipse, branch and bound: a stretch of
    /// length `l` between two points at distances `d0` and `d1` comes no
    /// closer than `min(d0, d1) − l / 2`, the speed monotone between
    /// quarter turns; stretches that cannot beat the best point are
    /// dropped, the others halved, then Newton's method. On a spline the
    /// same on the curve's speed bound over the range, and where its
    /// stretches run out, by the curve's Bézier pieces, whose boxes of
    /// control points bound them from below; past the domain by the end
    /// pieces carried on.
    pub fn nearest_in(&self, range: (f64, f64), p: Vec3) -> Option<(f64, f64)> {
        self.nearest_in_searched(range, p, Search::Both).0
    }

    /// `t` moved by whole periods to where it is closest to `range` (to
    /// within half a period of its middle); `t` itself on a curve that is
    /// not periodic.
    pub fn lift(&self, range: (f64, f64), t: f64) -> f64 {
        let Some(period) = self.period() else {
            return t;
        };
        let turns = ((0.5 * (range.0 + range.1) - t) / period).round();
        if turns.is_finite() {
            t + turns * period
        } else {
            t
        }
    }

    /// [`Curve3::nearest_in`] searched as `search` says, with what the
    /// search did: for tests.
    #[doc(hidden)]
    pub fn nearest_in_searched(
        &self,
        range: (f64, f64),
        p: Vec3,
        search: Search,
    ) -> (Option<(f64, f64)>, Searched) {
        let mut searched = Searched::default();
        if !(range.0.is_finite() && range.1.is_finite()) {
            return (None, searched);
        }
        let found = match self {
            Curve3::Ellipse(ellipse) => nearest_on_ellipse(ellipse, range, p, &mut searched),
            Curve3::Nurbs(spline) => {
                nearest_on_spline(self, spline, range, p, search, &mut searched)
            }
            Curve3::Line(_) | Curve3::Circle(_) => {
                // On a line or a circle the distance grows with the
                // parameter's distance from the nearest point of the whole
                // curve, so clamping that into the range gives the nearest
                // point of the piece.
                self.project(p).ok().and_then(|t| {
                    let t = self.lift(range, t).max(range.0).min(range.1);
                    let d = self.eval(t).distance(p);
                    d.is_finite().then_some((t, d))
                })
            }
        };
        (found, searched)
    }
}

/// [`Curve3::nearest_in`] for a piece of an ellipse, where the nearest
/// point of the whole curve says little about the nearest point of a
/// piece, and where a long ellipse has several near points close together
/// around its tips.
///
/// Branch and bound: a stretch of the curve of length `l` between two
/// points at distances `d0` and `d1` comes no closer than
/// `min(d0, d1) − l / 2`. Stretches that cannot beat the best point found
/// are dropped, the others halved; Newton's method polishes the result.
/// Past [`ELLIPSE_STRETCHES`] with a stretch left that could hold a nearer
/// point, `None`: until 2026-11-29 the search answered with its best
/// sample there (docs/design/geometry.md › *One nearest point of an edge*);
/// where it does not run out it answers as it always did, bit for bit.
fn nearest_on_ellipse(
    ellipse: &Ellipse,
    range: (f64, f64),
    p: Vec3,
    searched: &mut Searched,
) -> Option<(f64, f64)> {
    let (a, b) = ellipse.semi_axes();
    let (x, y, z) = ellipse.frame().local(p);
    if !(x.is_finite() && y.is_finite() && z.is_finite()) {
        return None;
    }
    // The distance from `p` and the speed at `t`, from one sine and
    // cosine: each point of the search is a stretch's end twice over.
    let at = |t: f64| {
        let (s, c) = t.psin_cos();
        ((a * c - x).phypot(b * s - y), (a * s).phypot(b * c))
    };
    let distance = |t: f64| at(t).0;
    // The speed is monotone between multiples of a quarter turn.
    let fastest = |t0: f64, v0: f64, t1: f64, v1: f64| {
        if (t0 / FRAC_PI_2).floor() != (t1 / FRAC_PI_2).floor() {
            a.max(b)
        } else {
            v0.max(v1)
        }
    };
    let (t0, t1) = range;
    let ((d0, v0), (d1, v1)) = (at(t0), at(t1));
    let mut best = if d0 <= d1 { (d0, t0) } else { (d1, t1) };
    let mut stack = vec![(t0, d0, v0, t1, d1, v1)];
    let mut steps = 0_usize;
    while let Some((ta, da, va, tb, db, vb)) = stack.pop() {
        steps += 1;
        let length = fastest(ta, va, tb, vb) * (tb - ta);
        // Not worth looking at: cannot be closer, or as short as rounding.
        if da.min(db) - 0.5 * length >= best.0 || length <= (1e-3 * best.0).max(1e-7 * a.max(b)) {
            continue;
        }
        // A stretch that could hold a nearer point, and no steps left to
        // look at it: what was found is not known to be the nearest.
        if steps > ELLIPSE_STRETCHES {
            searched.ran_out = true;
            return None;
        }
        let tm = 0.5 * (ta + tb);
        if !(tm > ta && tm < tb) {
            continue;
        }
        let (dm, vm) = at(tm);
        if dm < best.0 {
            best = (dm, tm);
        }
        stack.push((ta, da, va, tm, dm, vm));
        stack.push((tm, dm, vm, tb, db, vb));
    }
    let mut t = best.1;
    for _ in 0..40 {
        let (s, c) = t.psin_cos();
        let (dx, dy) = (a * c - x, b * s - y);
        // Half the derivative of the squared distance, and its slope.
        let g = -dx * a * s + dy * b * c;
        let slope = a * a * s * s + b * b * c * c - dx * a * c - dy * b * s;
        if !(slope.is_finite() && slope > 0.0) {
            break;
        }
        let next = (t - g / slope).max(t0).min(t1);
        let moved = (next - t).abs();
        t = next;
        if moved <= 1e-15 {
            break;
        }
    }
    let d = distance(t);
    let (d, t) = if d <= best.0 { (d, t) } else { best };
    let distance = d.phypot(z);
    distance.is_finite().then_some((t, distance))
}

/// An upper bound on the speed of the spline over `range`: the length
/// travelled per unit of parameter. Its control polygon's, which bounds it
/// over its domain; where the range runs past the domain
/// ([`NurbsCurve::eval`] carries the end spans on there) the larger of
/// that and the bound of the end pieces carried on
/// ([`NurbsCurve::continued_derivative_bounds`]; infinite where they have
/// none). The boolean's `hits::speed_bound` for a spline, bit for bit (the
/// consolidation of 2026-11-28 makes the two one in item 5:
/// `NurbsCurve::speed_bound`).
fn speed_bound(spline: &NurbsCurve, range: (f64, f64)) -> f64 {
    let within = spline_speed_bound(spline);
    if !spline.runs_past_domain(range) {
        return within;
    }
    spline
        .continued_derivative_bounds(range)
        .map_or(f64::INFINITY, |(first, _)| within.max(first))
}

/// [`speed_bound`] of a spline over its domain. Infinite where a number it
/// is made of is not finite (a control polygon wider than about 1.3e154
/// has a box whose diagonal overflows), and where a weight is not a
/// positive number: never a smaller bound.
fn spline_speed_bound(c: &NurbsCurve) -> f64 {
    // The derivative of a B-spline is a B-spline over the scaled
    // differences of its control points; for a rational curve the
    // differences of the weighted points, seen from a point of the
    // curve, are bounded through the size of the control polygon.
    let degree = c.degree();
    let (knots, points, weights) = (c.knots(), c.control_points(), c.weights());
    let size = Bbox3::from_points(points.iter().copied()).diagonal();
    if !size.is_finite() || !weights.iter().all(|w| w.is_finite() && *w > 0.0) {
        return f64::INFINITY;
    }
    let (mut lightest, mut heaviest) = (f64::INFINITY, 0.0_f64);
    for &w in weights {
        lightest = lightest.min(w);
        heaviest = heaviest.max(w);
    }
    let mut bound = 0.0_f64;
    for (i, (pair, weight)) in points.windows(2).zip(weights.windows(2)).enumerate() {
        let (Some(&lo), Some(&hi)) = (knots.get(i + 1), knots.get(i + degree + 1)) else {
            continue;
        };
        let (&[a, b], &[wa, wb]) = (pair, weight) else {
            continue;
        };
        if hi > lo {
            let reach = heaviest * a.distance(b) + (wb - wa).abs() * size;
            let span = degree as f64 * reach / (hi - lo);
            if !span.is_finite() {
                return f64::INFINITY;
            }
            bound = bound.max(span);
        }
    }
    let speed = bound / lightest;
    if speed.is_finite() {
        speed
    } else {
        f64::INFINITY
    }
}

/// A control point of a rational Bézier piece in homogeneous form: the
/// point times its weight, and the weight.
type Weighted = (Vec3, f64);

/// A part of a spline between two of its parameters, as the Bézier piece
/// it is: every point of it lies in the box of its control points (its
/// weights are positive), so no point of it is nearer to a point than
/// that box is (`bound`).
struct SplinePiece {
    bound: f64,
    lo: f64,
    hi: f64,
    /// The diagonal of the box of its control points.
    size: f64,
    net: Vec<Weighted>,
}

impl SplinePiece {
    /// `None` when a weight is not positive and finite: no box of control
    /// points is known to hold the piece. A curve's own weights are
    /// positive (`NurbsCurve::new` refuses others) and cutting a piece in
    /// two keeps them so; the one way to a weight that is not is a range
    /// that goes on past the curve's domain, where the first or the last
    /// piece is continued and a rational piece's weight can fall to
    /// nothing and below, as its curve then runs off to infinity.
    fn new(lo: f64, hi: f64, net: Vec<Weighted>, p: Vec3) -> Option<SplinePiece> {
        let mut bbox = Bbox3::EMPTY;
        for &(point, weight) in &net {
            if !(weight.is_finite() && weight > 0.0) {
                return None;
            }
            bbox.add(point * (1.0 / weight));
        }
        let (low, high) = bbox.corners()?;
        let bound = (low - p).max(p - high).max(Vec3::ZERO).length();
        Some(SplinePiece {
            bound,
            lo,
            hi,
            size: low.distance(high),
            net,
        })
    }
}

/// Ordered so that a heap gives the piece with the least bound first, and
/// of equals the one that comes first along the curve.
impl Ord for SplinePiece {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        other
            .bound
            .total_cmp(&self.bound)
            .then(other.lo.total_cmp(&self.lo))
    }
}

impl PartialOrd for SplinePiece {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl PartialEq for SplinePiece {
    fn eq(&self, other: &Self) -> bool {
        self.cmp(other) == std::cmp::Ordering::Equal
    }
}

impl Eq for SplinePiece {}

/// The two parts of a rational Bézier piece on either side of the share
/// `s` of its parameter (de Casteljau's algorithm in homogeneous form:
/// the same rational function over each part). With `s` outside 0 to 1 a
/// part reaches past the piece, as the curve's evaluation does.
fn split_net(net: &[Weighted], s: f64) -> (Vec<Weighted>, Vec<Weighted>) {
    let mut row = net.to_vec();
    let mut left = Vec::with_capacity(row.len());
    let mut right = Vec::with_capacity(row.len());
    while let (Some(&first), Some(&last)) = (row.first(), row.last()) {
        left.push(first);
        right.push(last);
        row = row
            .windows(2)
            .filter_map(|pair| match pair {
                &[(a, wa), (b, wb)] => Some((a.lerp(b, s), wa + (wb - wa) * s)),
                _ => None,
            })
            .collect();
    }
    right.reverse();
    (left, right)
}

/// The sample of the spline over `(t0, t1)` nearest to `p`, as its
/// distance and parameter, starting from the sample `best`: a search that
/// does not rest on how fast the parameter runs.
///
/// The curve is taken as its Bézier pieces, one per knot span, the first
/// and the last cut (or continued) to the range. The piece whose box of
/// control points is nearest to `p` is looked at first: sampled at its
/// middle, and halved unless its box is no wider than the search resolves
/// (a thousandth of the best distance, or [`SPLINE_FLOOR`] of the size of
/// the range's control points); a piece whose box is no nearer than the
/// best sample holds nothing nearer and is left. When the nearest box
/// left is no nearer than the best sample, the best sample is the nearest
/// to within that resolution.
///
/// The floor is a length of the curve itself. Until the review of
/// 2026-11-21 it was the caller's, 1e-9 of the curve's length *by its
/// speed bound*: where that bound is far above the curve's true speed (a
/// rational spline whose weights lie decades apart) the floor was wider
/// than any tolerance, the search stopped at the middle of a box that
/// wide, and Newton's method did not always finish from there: a point
/// of a curve was answered as 2.3 away from it.
///
/// `None` when the pieces cannot be had (a weight that is not positive, a
/// range the curve's pieces do not reach) or more than [`SPLINE_PIECES`]
/// were looked at: the nearest point was not found, and is not guessed.
fn nearest_by_pieces(
    curve: &NurbsCurve,
    (t0, t1): (f64, f64),
    p: Vec3,
    distance: &dyn Fn(f64) -> f64,
    mut best: (f64, f64),
    searched: &mut Searched,
) -> Option<(f64, f64)> {
    // A range past the domain: the pieces of the part within it, and the
    // end pieces carried on past it cut and halved until their weights are
    // positive (`NurbsCurve::continued_pieces`, 2026-11-26; a rational piece
    // carried on whole can have a weight that is not, though its curve is
    // finite there, and was not searched). A range within the domain as it
    // always was.
    let past = curve.runs_past_domain((t0, t1));
    let (d0, d1) = curve.domain();
    let (c0, c1) = if past {
        (t0.max(d0), t1.min(d1))
    } else {
        (t0, t1)
    };
    // (Each piece with its points in homogeneous form from here on.)
    let mut spans: Vec<CurvePiece> = if !past || c0 <= c1 {
        curve
            .bezier_pieces()
            .into_iter()
            .filter(|&((lo, hi), _)| hi > c0 && lo < c1)
            .map(|(span, net)| (span, net.into_iter().map(|(q, w)| (q * w, w)).collect()))
            .collect()
    } else {
        Vec::new()
    };
    // The first piece from where the range starts, the last to where it
    // ends: a share of the piece's own parameter, within it or past it.
    if let Some(((lo, hi), net)) = spans.first_mut()
        && *lo != c0
    {
        *net = split_net(net, (c0 - *lo) / (*hi - *lo)).1;
        *lo = c0;
    }
    if let Some(((lo, hi), net)) = spans.last_mut()
        && *hi != c1
    {
        *net = split_net(net, (c1 - *lo) / (*hi - *lo)).0;
        *hi = c1;
    }
    if past {
        for (span, net) in curve.continued_pieces((t0, t1))? {
            spans.push((span, net.into_iter().map(|(q, w)| (q * w, w)).collect()));
        }
    }
    if spans.is_empty() {
        return None;
    }
    let mut heap = std::collections::BinaryHeap::with_capacity(spans.len());
    let mut extent = Bbox3::EMPTY;
    for ((lo, hi), net) in spans {
        let piece = SplinePiece::new(lo, hi, net, p)?;
        // (Its weights are positive: the piece was made.)
        for &(point, weight) in &piece.net {
            extent.add(point * (1.0 / weight));
        }
        heap.push(piece);
    }
    let (low, high) = extent.corners()?;
    let shortest = SPLINE_FLOOR * low.distance(high);
    while let Some(piece) = heap.pop() {
        if piece.bound >= best.0 {
            break;
        }
        searched.looked += 1;
        if searched.looked > SPLINE_PIECES {
            return None;
        }
        let tm = 0.5 * (piece.lo + piece.hi);
        if !(tm > piece.lo && tm < piece.hi) {
            continue;
        }
        let dm = distance(tm);
        if dm < best.0 {
            best = (dm, tm);
        }
        if piece.size <= (1e-3 * best.0).max(shortest) {
            continue;
        }
        let (left, right) = split_net(&piece.net, 0.5);
        for (lo, hi, net) in [(piece.lo, tm, left), (tm, piece.hi, right)] {
            let half = SplinePiece::new(lo, hi, net, p)?;
            if half.bound < best.0 {
                heap.push(half);
            }
        }
    }
    Some(best)
}

/// [`Curve3::nearest_in`] for a piece of a spline (`curve` is `spline`):
/// branch and bound as for an ellipse, with the curve's speed bound, then
/// Newton's method.
///
/// The speed bound is one number for the whole curve. Where the parameter
/// runs far slower than that over a stretch (a hyperbola a plane cuts from
/// a cone close to its apex has a quarter of its parameters within a
/// hundredth of its length of its tip), a stretch there is proven no
/// nearer only in pieces hundreds of times shorter than it needs, and the
/// stretches run out before the rest of the curve is looked at. Until
/// 2026-11-21 the search then answered with the nearest sample it had, a
/// point of such a stretch, for a point that lies on the curve elsewhere:
/// the place where an edge crosses a plane was not found again on its own
/// edge, the cut there was left out, and the boolean built a body its own
/// check refused (fuzz seed 118385). A search that runs out of stretches
/// is now done again by the curve's Bézier pieces
/// ([`nearest_by_pieces`]), whose bounds are the pieces' own; one that
/// does not run out answers as it always did, bit for bit.
fn nearest_on_spline(
    curve: &Curve3,
    spline: &NurbsCurve,
    range: (f64, f64),
    p: Vec3,
    search: Search,
    searched: &mut Searched,
) -> Option<(f64, f64)> {
    let distance = |t: f64| curve.eval(t).distance(p);
    let (t0, t1) = range;
    if search == Search::Pieces {
        let (d0, d1) = (distance(t0), distance(t1));
        let first = if d0 <= d1 { (d0, t0) } else { (d1, t1) };
        return nearest_by_pieces(spline, range, p, &distance, first, searched)
            .map(|(d, t)| (t, d));
    }
    let speed = speed_bound(spline, range);
    if !(speed.is_finite() && t0.is_finite() && t1.is_finite() && p.is_finite()) {
        return None;
    }
    let (d0, d1) = (distance(t0), distance(t1));
    let mut best = if d0 <= d1 { (d0, t0) } else { (d1, t1) };
    let shortest = 1e-9 * speed * (t1 - t0);
    let mut stack = vec![(t0, d0, t1, d1)];
    let mut steps = 0_usize;
    while let Some((ta, da, tb, db)) = stack.pop() {
        steps += 1;
        let length = speed * (tb - ta);
        if da.min(db) - 0.5 * length >= best.0 || length <= (1e-3 * best.0).max(shortest) {
            continue;
        }
        // A stretch that could hold a nearer point, and no steps left to
        // look at it: what was found is not known to be the nearest.
        if steps > SPLINE_STRETCHES {
            searched.ran_out = true;
            break;
        }
        let tm = 0.5 * (ta + tb);
        if !(tm > ta && tm < tb) {
            continue;
        }
        let dm = distance(tm);
        if dm < best.0 {
            best = (dm, tm);
        }
        stack.push((ta, da, tm, dm));
        stack.push((tm, dm, tb, db));
    }
    if searched.ran_out && search == Search::Both {
        best = nearest_by_pieces(spline, range, p, &distance, best, searched)?;
    }
    // Newton on (C - p) · C', its slope by a central difference of C'.
    let h = (t1 - t0) * 1e-6;
    let mut t = best.1;
    for _ in 0..40 {
        let (c, d1) = curve.derivatives(t);
        let g = (c - p).dot(d1);
        let d2 = (curve.derivatives(t + h).1 - curve.derivatives(t - h).1) * (0.5 / h);
        let slope = d1.length_squared() + (c - p).dot(d2);
        if !(slope.is_finite() && slope > 0.0) {
            break;
        }
        let next = (t - g / slope).max(t0).min(t1);
        let moved = (next - t).abs();
        t = next;
        if moved <= 1e-15 * (t1 - t0) {
            break;
        }
    }
    let d = distance(t);
    let (d, t) = if d <= best.0 { (d, t) } else { best };
    d.is_finite().then_some((t, d))
}

#[cfg(test)]
#[path = "nearest_domain_review.rs"]
mod domain_review;

#[cfg(test)]
#[path = "nearest_tests.rs"]
mod tests;
