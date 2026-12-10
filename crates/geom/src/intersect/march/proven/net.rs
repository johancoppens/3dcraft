//! A net on the answer of a march ([`Marcher::net`]): what the march
//! returned is judged against the gap `f` itself, whatever in the march
//! dropped a seed. It builds nothing and changes no curve: it passes the
//! answer or refuses the meeting.
//!
//! **What it stands on.** Where the surfaces go through each other by the
//! band of a dip or more ([`Marcher::dip_band`]: twice the tolerance, the
//! kernel's own line between a touch and a crossing), one is surely
//! beyond the other: `f ≤ −band` or `f ≥ +band`, *deep*. A place deep on
//! one side and a place deep on the other must be cut off from each other
//! by the curves the march returns: a boolean gives each region between
//! the curves to one side, and a region that holds both is built wrong by
//! more than the tolerance. Every region of one sign that is closed in
//! holds an extremum of `f` (a closed curve of `f = 0` bounds a disc on
//! which `f` has an interior minimum or maximum), so the deep places need
//! be asked only at the extrema.
//!
//! **The form** (for a pair [`super`] has a polynomial of: a polynomial
//! spline chart that does not close on itself and has no pole, against a
//! plane, a flat spline, a cylinder or a ball not far larger than the
//! part).
//!
//! 1. *The deep places.* Each span's polynomial is halved until a piece is
//!    closed: its hull stays inside the band (nothing deep: a touch,
//!    isolated or along a curve, is closed here whatever its critical
//!    points do); or the hull of a first derivative keeps one sign and the
//!    piece does not lie on the border the slope runs out at (no extremum
//!    of that kind in it: a border of the chart, or a line of knots across
//!    which the slope may jump); or the piece keeps one sign throughout
//!    and is deep at its middle, which then stands for every extremum in
//!    it (the piece lies in one region of that sign).
//! 2. *The rays.* From each such place, along both parameter lines through
//!    it and both ways, the first place deep on the other side is found
//!    (the first root of a polynomial in one variable, by its hull), and
//!    going back from it the last place deep on the first side: between
//!    the two `f` runs from one band's edge to the other's with nothing
//!    deep between, and a curve of the answer must cross that stretch.
//!    The stretch is judged only where all of it lies inside the box by
//!    more than its samples leave open (the march returns nothing outside
//!    the box) and, against a flat spline, over the spline itself.
//! 3. *The verdict.* A stretch no curve crosses: the meeting is refused
//!    ([`unseparated`]). So is a net that runs out of its allowance of
//!    pieces ([`out_of_pieces`]) or meets a piece it cannot close
//!    ([`untold`]): never a pass.
//!
//! **What is counted as a crossing.** The answer's curves as they stand
//! after the box cut them, in the chart's parameters: between two marched
//! points the cubic their tangents give. A crossing is counted where
//! that cubic crosses the ray's line strictly between the two
//! places: both are exactly on a band's edge, twice the tolerance from
//! `f = 0`, and a fitted curve lies within the tolerance of both
//! surfaces. One crossing or more is asked, not an odd number: a curve
//! the march traces along a touch beside the crossing (where `f` keeps
//! its sign) crosses the stretch too. Stretches crossed an even number of
//! times are counted apart ([`counts`]).
//!
//! **What it does not see.** A region with no extremum inside the chart
//! and the box (one that runs out through the box's side); a ray whose
//! stretch leaves the box; pairs without a polynomial (a rational chart,
//! one that closes on itself or has a pole, a cone, a torus, a bending
//! spline or a far ball as the other surface, two analytic surfaces):
//! there the answer stands as the march gave it.

use super::{Form, Poly, Spans, border_distance, poly_of, rounding, spans_of};
use crate::intersect::field::{Field, flat_spline};
use crate::intersect::march::{Marcher, Pt, out_of_work};
use crate::{GeomError, Surface};
use craft3d_math::Vec3;
use std::cell::Cell;

/// How often a piece is halved before it is taken as one the net cannot
/// close ([`untold`]): either way as it needs, so up to this many times
/// along one parameter.
const NET_DEPTH: u32 = 48;

/// The most pieces (of the chart, and of its lines) the net of one march
/// may ask: past it the meeting is refused ([`out_of_pieces`]). A piece is
/// about a third of a microsecond.
const NET_PIECES: u64 = 4_000_000;

/// How often a line's polynomial is halved in search of its first root.
const ROOT_DEPTH: u32 = 64;

/// How far inside the box, in tolerances, a stretch must lie to be
/// judged, beyond what its samples leave open.
const INSIDE: f64 = 8.0;

/// The samples of a stretch held to the box.
const SAMPLES: u32 = 8;

/// The parts a span between two marched points is looked at in for a
/// crossing of a ray's line.
const PARTS: u32 = 8;

/// The buckets along each parameter the chords are kept in.
const BUCKETS: usize = 256;

/// The refusal of an answer that leaves a deep place of one side not cut
/// off from a deep place of the other.
fn unseparated() -> GeomError {
    GeomError::NoConvergence(
        "the intersection of two faces leaves out a curve: a region where one face passes through the other by more than twice the tolerance was found with no intersection curve about it",
    )
}

/// The refusal of a net that needs more pieces than it may ask.
fn out_of_pieces() -> GeomError {
    GeomError::NoConvergence(
        "the intersection of two faces could not be checked for a curve left out: the check needs more pieces than the cap allows",
    )
}

/// The refusal of a net that meets a piece it cannot close.
fn untold() -> GeomError {
    GeomError::NoConvergence(
        "the intersection of two faces could not be checked for a curve left out: where one face passes through the other could not be told on a piece of them",
    )
}

thread_local! {
    /// What the nets of this thread came to ([`counts`]).
    static COUNTS: Cell<[u64; 8]> = const { Cell::new([0; 8]) };
}

/// What the nets of this thread's marches came to so far: nets run, the
/// pieces they asked, the deep places they took rays from, the stretches
/// judged, the stretches not judged (outside the box, or off the flat
/// spline), the stretches crossed an even number of times that is not
/// zero, the answers refused as leaving out a curve, and the nets refused
/// for their pieces or a piece not told.
pub(in crate::intersect) fn counts() -> [u64; 8] {
    COUNTS.try_with(Cell::get).unwrap_or([0; 8])
}

fn count(slot: usize, by: u64) {
    let _ = COUNTS.try_with(|c| {
        let mut all = c.get();
        if let Some(x) = all.get_mut(slot) {
            *x = x.saturating_add(by);
        }
        c.set(all);
    });
}

/// The polynomial of the gap on every span, in a grid, with what is deep
/// in it.
struct Net {
    polys: Vec<Poly>,
    /// Where the spans begin along each parameter, ascending.
    us: Vec<f64>,
    vs: Vec<f64>,
    /// The span of each cell of that grid (`iu * vs.len() + iv`).
    cell: Vec<usize>,
    u: (f64, f64),
    v: (f64, f64),
    /// The lines of knots across which the slope may jump.
    creases_u: Vec<f64>,
    creases_v: Vec<f64>,
    /// The polynomial's value at the band's two edges: deep below `lo`,
    /// deep above `hi`.
    lo: f64,
    hi: f64,
    /// The pieces asked so far.
    work: u64,
}

/// A deep place rays are taken from: its parameters and its side.
struct Place {
    u: f64,
    v: f64,
    side: f64,
}

/// de Casteljau at `t`: the value of the polynomial of coefficients `c`.
fn value(c: &[f64], t: f64) -> f64 {
    let mut w = c.to_vec();
    let n = w.len();
    for round in 1..n {
        for k in 0..n - round {
            let (Some(&a), Some(&b)) = (w.get(k), w.get(k + 1)) else {
                return f64::NAN;
            };
            if let Some(slot) = w.get_mut(k) {
                *slot = (1.0 - t) * a + t * b;
            }
        }
    }
    w.first().copied().unwrap_or(f64::NAN)
}

/// de Casteljau at `t`: the coefficients of the part before it and of the
/// part after it.
fn split(c: &[f64], t: f64) -> (Vec<f64>, Vec<f64>) {
    let mut w = c.to_vec();
    let n = w.len();
    let mut left = Vec::with_capacity(n);
    let mut right = vec![0.0; n];
    for round in 0..n {
        left.push(w.first().copied().unwrap_or(f64::NAN));
        if let (Some(slot), Some(&last)) = (right.get_mut(n - 1 - round), w.get(n - 1 - round)) {
            *slot = last;
        }
        for k in 0..n - 1 - round {
            let (Some(&a), Some(&b)) = (w.get(k), w.get(k + 1)) else {
                break;
            };
            if let Some(slot) = w.get_mut(k) {
                *slot = (1.0 - t) * a + t * b;
            }
        }
    }
    (left, right)
}

/// The polynomial of `poly` along one parameter where the other is at the
/// share `t` of the piece: along `u` (`along_u`) its coefficients in `u`.
fn line_of(poly: &Poly, along_u: bool, t: f64) -> Vec<f64> {
    let (n, m) = if along_u {
        (poly.du, poly.dv)
    } else {
        (poly.dv, poly.du)
    };
    (0..=n)
        .map(|k| {
            let across: Vec<f64> = (0..=m)
                .map(|l| {
                    let c = if along_u {
                        poly.at(k, l)
                    } else {
                        poly.at(l, k)
                    };
                    c.unwrap_or(f64::NAN)
                })
                .collect();
            value(&across, t)
        })
        .collect()
}

/// The least and the greatest of the first differences of the
/// coefficients of `poly` along `u` and along `v`: the signs its first
/// derivatives keep over the piece.
fn slopes(poly: &Poly) -> ((f64, f64), (f64, f64)) {
    let none = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut du, mut dv) = (none, none);
    for i in 0..=poly.du {
        for j in 0..=poly.dv {
            let here = poly.at(i, j).unwrap_or(f64::NAN);
            if i < poly.du {
                let d = poly.at(i + 1, j).unwrap_or(f64::NAN) - here;
                du = (du.0.min(d), du.1.max(d));
            }
            if j < poly.dv {
                let d = poly.at(i, j + 1).unwrap_or(f64::NAN) - here;
                dv = (dv.0.min(d), dv.1.max(d));
            }
        }
    }
    let flat = |d: (f64, f64)| if d.0 > d.1 { (0.0, 0.0) } else { d };
    (flat(du), flat(dv))
}

/// The share of `[lo, hi]` at which `x` lies, within it.
fn share(x: f64, (lo, hi): (f64, f64)) -> f64 {
    if hi > lo {
        ((x - lo) / (hi - lo)).clamp(0.0, 1.0)
    } else {
        0.0
    }
}

/// Where the interval of `starts` (ascending, the last ending at `end`)
/// that holds `x` begins: its index.
fn interval(starts: &[f64], x: f64) -> usize {
    starts
        .partition_point(|s| *s <= x)
        .saturating_sub(1)
        .min(starts.len().saturating_sub(1))
}

impl Net {
    /// A piece asked: refused past the net's allowance, or the bound in
    /// force on this thread's work.
    fn asked(&mut self) -> Result<(), GeomError> {
        self.work = self.work.saturating_add(1);
        if self.work > NET_PIECES {
            return Err(out_of_pieces());
        }
        if self.work.is_multiple_of(1024) && crate::allowance::exhausted() {
            return Err(out_of_work());
        }
        Ok(())
    }

    fn span(&self, iu: usize, iv: usize) -> Option<&Poly> {
        let k = *self
            .cell
            .get(iu.checked_mul(self.vs.len())?.checked_add(iv)?)?;
        self.polys.get(k)
    }

    /// The deep places rays are taken from (the module's step 1).
    fn places(&mut self) -> Result<Vec<Place>, GeomError> {
        let mut found = Vec::new();
        for k in 0..self.polys.len() {
            let Some(root) = self.polys.get(k).cloned() else {
                continue;
            };
            let whole = (root.u.1 - root.u.0, root.v.1 - root.v.0);
            let mut todo = vec![(root, 0_u32)];
            while let Some((piece, depth)) = todo.pop() {
                self.asked()?;
                let margin = rounding(&piece);
                let (mut least, mut most) = (f64::INFINITY, f64::NEG_INFINITY);
                for c in &piece.c {
                    least = least.min(*c);
                    most = most.max(*c);
                }
                if !(least.is_finite() && most.is_finite()) {
                    return Err(untold());
                }
                let may_min = least - margin <= self.lo;
                let may_max = most + margin >= self.hi;
                if !may_min && !may_max {
                    continue;
                }
                let (du, dv) = slopes(&piece);
                let slack = 2.0 * margin;
                let on = |x: f64, edge: f64, creases: &[f64]| x == edge || creases.contains(&x);
                let left = on(piece.u.0, self.u.0, &self.creases_u);
                let right = on(piece.u.1, self.u.1, &self.creases_u);
                let bottom = on(piece.v.0, self.v.0, &self.creases_v);
                let top = on(piece.v.1, self.v.1, &self.creases_v);
                // (Rising along `u` all over the piece: `f` falls towards
                // its left side, so a minimum can only be on that side,
                // and is in the piece beside where that is no border.)
                let (up_u, down_u) = (du.0 > slack, du.1 < -slack);
                let (up_v, down_v) = (dv.0 > slack, dv.1 < -slack);
                let no_min = !may_min
                    || (up_u && !left)
                    || (down_u && !right)
                    || (up_v && !bottom)
                    || (down_v && !top);
                let no_max = !may_max
                    || (up_u && !right)
                    || (down_u && !left)
                    || (up_v && !top)
                    || (down_v && !bottom);
                if no_min && no_max {
                    continue;
                }
                // One sign throughout and deep at the middle: the middle
                // stands for every extremum in the piece.
                let middle = value(&line_of(&piece, true, 0.5), 0.5);
                let place = |side: f64| Place {
                    u: 0.5 * (piece.u.0 + piece.u.1),
                    v: 0.5 * (piece.v.0 + piece.v.1),
                    side,
                };
                let below = most < -margin;
                let above = least > margin;
                let mut min_done = no_min;
                let mut max_done = no_max;
                if !no_min && below && middle <= self.lo {
                    found.push(place(-1.0));
                    min_done = true;
                }
                if !no_max && above && middle >= self.hi {
                    found.push(place(1.0));
                    max_done = true;
                }
                if min_done && max_done {
                    continue;
                }
                if depth >= NET_DEPTH {
                    // (One sign and not deep at its middle, as small as
                    // this: deep by the hull's own slack alone.)
                    if below || above {
                        continue;
                    }
                    return Err(untold());
                }
                // Halved where it varies most; every fourth time across
                // its longer side, by the share of its span it still is.
                let vary_u = du.0.abs().max(du.1.abs());
                let vary_v = dv.0.abs().max(dv.1.abs());
                let longer_u = (piece.u.1 - piece.u.0) * whole.1.abs()
                    >= (piece.v.1 - piece.v.0) * whole.0.abs();
                let along_u = if depth.is_multiple_of(4) {
                    longer_u
                } else {
                    vary_u >= vary_v
                };
                let Some((a, b)) = piece.halves(along_u) else {
                    return Err(untold());
                };
                todo.push((b, depth + 1));
                todo.push((a, depth + 1));
            }
        }
        Ok(found)
    }

    /// Going from `from` along the line of `u` (`along_u`: the other
    /// parameter at `cross`) forwards or backwards (`dir`), the first
    /// place where `sigma` times the polynomial less `level` is no longer
    /// positive; `None` where the border of the chart comes first.
    fn first(
        &mut self,
        along_u: bool,
        cross: f64,
        from: f64,
        dir: f64,
        (sigma, level): (f64, f64),
    ) -> Result<Option<f64>, GeomError> {
        let (spans_along, ic) = if along_u {
            (self.us.len(), interval(&self.vs, cross))
        } else {
            (self.vs.len(), interval(&self.us, cross))
        };
        let mut k = if along_u {
            interval(&self.us, from)
        } else {
            interval(&self.vs, from)
        };
        loop {
            let (line, (t0, t1)) = {
                let poly = if along_u {
                    self.span(k, ic)
                } else {
                    self.span(ic, k)
                };
                let Some(poly) = poly else {
                    return Ok(None);
                };
                let (range, across) = if along_u {
                    (poly.u, poly.v)
                } else {
                    (poly.v, poly.u)
                };
                (line_of(poly, along_u, share(cross, across)), range)
            };
            self.asked()?;
            // The part of the span ahead, in the order of travel.
            let (c, a, b) = if dir > 0.0 {
                if from > t0 {
                    (split(&line, share(from, (t0, t1))).1, from.min(t1), t1)
                } else {
                    (line, t0, t1)
                }
            } else {
                let (mut c, a) = if from < t1 {
                    (split(&line, share(from, (t0, t1))).0, from.max(t0))
                } else {
                    (line, t1)
                };
                c.reverse();
                (c, a, t0)
            };
            let h: Vec<f64> = c.iter().map(|x| sigma * (x - level)).collect();
            let margin = 16.0 * f64::EPSILON * c.iter().fold(level.abs(), |m, x| m.max(x.abs()));
            if !h.iter().all(|x| x.is_finite()) {
                return Err(untold());
            }
            let mut todo = vec![(h, 0.0_f64, 1.0_f64, 0_u32)];
            while let Some((h, s0, s1, depth)) = todo.pop() {
                self.asked()?;
                if h.iter().all(|x| *x > margin) {
                    continue;
                }
                if depth >= ROOT_DEPTH || h.first().is_some_and(|x| *x <= margin) {
                    return Ok(Some(a + s0 * (b - a)));
                }
                let (near, far) = split(&h, 0.5);
                let mid = 0.5 * (s0 + s1);
                todo.push((far, mid, s1, depth + 1));
                todo.push((near, s0, mid, depth + 1));
            }
            // The next span along the line.
            if dir > 0.0 {
                k += 1;
                if k >= spans_along {
                    return Ok(None);
                }
            } else {
                if k == 0 {
                    return Ok(None);
                }
                k -= 1;
            }
            // (From here on every span whole.)
            if !(a.is_finite() && b.is_finite()) {
                return Err(untold());
            }
        }
    }
}

/// A span of a curve of the answer in the chart's parameters: the cubic
/// through two marched points with their tangents (`m` the tangents over
/// the span's length; a chord where they are the chord itself).
struct Span {
    p0: (f64, f64),
    p1: (f64, f64),
    m0: (f64, f64),
    m1: (f64, f64),
}

impl Span {
    fn at(&self, s: f64) -> (f64, f64) {
        let (s2, s3) = (s * s, s * s * s);
        let (h00, h10) = (2.0 * s3 - 3.0 * s2 + 1.0, s3 - 2.0 * s2 + s);
        let (h01, h11) = (-2.0 * s3 + 3.0 * s2, s3 - s2);
        (
            h00 * self.p0.0 + h10 * self.m0.0 + h01 * self.p1.0 + h11 * self.m1.0,
            h00 * self.p0.1 + h10 * self.m0.1 + h01 * self.p1.1 + h11 * self.m1.1,
        )
    }

    /// The rectangle its control points lie in, as (least, greatest).
    fn reach(&self) -> ((f64, f64), (f64, f64)) {
        let third = 1.0 / 3.0;
        let hull = [
            self.p0,
            (self.p0.0 + third * self.m0.0, self.p0.1 + third * self.m0.1),
            (self.p1.0 - third * self.m1.0, self.p1.1 - third * self.m1.1),
            self.p1,
        ];
        let mut lo = (f64::INFINITY, f64::INFINITY);
        let mut hi = (f64::NEG_INFINITY, f64::NEG_INFINITY);
        for q in hull {
            lo = (lo.0.min(q.0), lo.1.min(q.1));
            hi = (hi.0.max(q.0), hi.1.max(q.1));
        }
        (lo, hi)
    }
}

/// The curves of the answer in the chart's parameters, span by span, in
/// buckets along each parameter.
struct Chords {
    all: Vec<Span>,
    by_u: Vec<Vec<usize>>,
    by_v: Vec<Vec<usize>>,
    u: (f64, f64),
    v: (f64, f64),
}

impl Chords {
    fn bucket(x: f64, (lo, hi): (f64, f64)) -> usize {
        let share = share(x, (lo, hi)) * BUCKETS as f64;
        if share.is_nan() {
            return 0;
        }
        // (A share within [0, BUCKETS]: the cast is in range.)
        (share as usize).min(BUCKETS - 1)
    }

    fn of(curves: &[(Vec<Pt>, bool)], u: (f64, f64), v: (f64, f64)) -> Chords {
        let mut all: Vec<Span> = Vec::new();
        let chord = |p0: (f64, f64), p1: (f64, f64)| {
            let m = (p1.0 - p0.0, p1.1 - p0.1);
            Span {
                p0,
                p1,
                m0: m,
                m1: m,
            }
        };
        for (pts, closed) in curves {
            for (a, b) in pts.iter().zip(pts.iter().skip(1)) {
                // The cubic through the two points with their tangents,
                // over the chord's length.
                let len = a.p.distance(b.p);
                let (p0, p1) = ((a.u, a.v), (b.u, b.v));
                let span = Span {
                    p0,
                    p1,
                    m0: (len * a.du, len * a.dv),
                    m1: (len * b.du, len * b.dv),
                };
                // (Tangents that do not go with the chord: the chord.)
                let reach = (p1.0 - p0.0).abs().max((p1.1 - p0.1).abs());
                let mid = span.at(0.5);
                let fair = [span.m0.0, span.m0.1, span.m1.0, span.m1.1]
                    .iter()
                    .all(|x| x.is_finite())
                    && (mid.0 - 0.5 * (p0.0 + p1.0)).abs() <= reach
                    && (mid.1 - 0.5 * (p0.1 + p1.1)).abs() <= reach;
                all.push(if fair { span } else { chord(p0, p1) });
            }
            if let (true, Some(first), Some(last)) = (*closed, pts.first(), pts.last()) {
                all.push(chord((last.u, last.v), (first.u, first.v)));
            }
        }
        let mut by_u = vec![Vec::new(); BUCKETS];
        let mut by_v = vec![Vec::new(); BUCKETS];
        for (k, span) in all.iter().enumerate() {
            let (lo, hi) = span.reach();
            for (list, lo, hi, range) in [(&mut by_u, lo.0, hi.0, u), (&mut by_v, lo.1, hi.1, v)] {
                for slot in Self::bucket(lo, range)..=Self::bucket(hi, range) {
                    if let Some(bucket) = list.get_mut(slot) {
                        bucket.push(k);
                    }
                }
            }
        }
        Chords {
            all,
            by_u,
            by_v,
            u,
            v,
        }
    }

    /// How often the curves cross the line of `u` (`along_u`: the other
    /// parameter at `cross`) strictly between `a` and `b`: each span's
    /// cubic in [`PARTS`] parts, a part that goes from one side of the
    /// line to the other bisected onto it.
    fn crossings(&self, along_u: bool, cross: f64, (a, b): (f64, f64)) -> usize {
        let (lo, hi) = (a.min(b), a.max(b));
        let bucket = if along_u {
            self.by_v.get(Self::bucket(cross, self.v))
        } else {
            self.by_u.get(Self::bucket(cross, self.u))
        };
        let Some(bucket) = bucket else {
            return 0;
        };
        // (Across the line, along it.)
        let split = |q: (f64, f64)| if along_u { (q.1, q.0) } else { q };
        let mut n = 0;
        for k in bucket {
            let Some(span) = self.all.get(*k) else {
                continue;
            };
            let mut before = (0.0, split(span.p0).0);
            for part in 1..=PARTS {
                let s = f64::from(part) / f64::from(PARTS);
                let here = (s, split(span.at(s)).0);
                let (mut s0, mut s1) = (before.0, here.0);
                let below = before.1 < cross;
                before = here;
                if below == (here.1 < cross) {
                    continue;
                }
                for _ in 0..48 {
                    let mid = 0.5 * (s0 + s1);
                    if (split(span.at(mid)).0 < cross) == below {
                        s0 = mid;
                    } else {
                        s1 = mid;
                    }
                }
                let at = split(span.at(0.5 * (s0 + s1))).1;
                if at > lo && at < hi {
                    n += 1;
                }
            }
        }
        n
    }
}

impl Marcher {
    /// The polynomial of the gap on every span with the band's edges in
    /// it, where the pair has one (the module's list); `None` where the
    /// net cannot run.
    fn net_of(&self) -> Option<Net> {
        let c = &self.chart;
        if c.periodic_u || c.periodic_v || !c.cusps.is_empty() {
            return None;
        }
        let Spans::Of(spans) = spans_of(&c.surface) else {
            return None;
        };
        if spans.is_empty() || !spans.iter().all(|sp| sp.patch.is_polynomial()) {
            return None;
        }
        let band = -self.dip_band();
        if !(band > 0.0) {
            return None;
        }
        let (form, lo, hi) = match &self.field {
            Field::Plane { origin, normal } => (
                Form::Linear {
                    normal: *normal,
                    offset: normal.dot(*origin),
                },
                -band,
                band,
            ),
            Field::Free(projector) => {
                let (origin, normal) = flat_spline(projector.surface())?;
                (
                    Form::Linear {
                        normal,
                        offset: normal.dot(origin),
                    },
                    -band,
                    band,
                )
            }
            Field::Cylinder { frame, radius } => {
                let r = *radius;
                if !(r > band) {
                    return None;
                }
                (
                    Form::Squares {
                        center: frame.origin(),
                        axes: vec![frame.x(), frame.y()],
                        r2: r * r,
                        factor: 1.0,
                    },
                    -band * (2.0 * r - band),
                    band * (2.0 * r + band),
                )
            }
            Field::Sphere {
                center,
                radius,
                lossless,
                ..
            } if !*lossless => {
                let r = *radius;
                if !(r > band) {
                    return None;
                }
                (
                    Form::Squares {
                        center: *center,
                        axes: vec![Vec3::X, Vec3::Y, Vec3::Z],
                        r2: r * r,
                        factor: 1.0,
                    },
                    -band * (2.0 * r - band),
                    band * (2.0 * r + band),
                )
            }
            _ => return None,
        };
        let polys: Vec<Poly> = spans
            .iter()
            .map(|sp| poly_of(sp, &form))
            .collect::<Option<_>>()?;
        let mut us: Vec<f64> = polys.iter().map(|p| p.u.0).collect();
        let mut vs: Vec<f64> = polys.iter().map(|p| p.v.0).collect();
        us.sort_by(f64::total_cmp);
        us.dedup();
        vs.sort_by(f64::total_cmp);
        vs.dedup();
        let mut cell = vec![usize::MAX; us.len().checked_mul(vs.len())?];
        let (mut u, mut v) = (
            (f64::INFINITY, f64::NEG_INFINITY),
            (f64::INFINITY, f64::NEG_INFINITY),
        );
        for (k, p) in polys.iter().enumerate() {
            let iu = us.binary_search_by(|x| x.total_cmp(&p.u.0)).ok()?;
            let iv = vs.binary_search_by(|x| x.total_cmp(&p.v.0)).ok()?;
            let slot = cell.get_mut(iu * vs.len() + iv)?;
            if *slot != usize::MAX {
                return None;
            }
            *slot = k;
            u = (u.0.min(p.u.0), u.1.max(p.u.1));
            v = (v.0.min(p.v.0), v.1.max(p.v.1));
        }
        // (Every cell of the grid a span, and the grid the chart's own
        // rectangle: a chart stopped short of a pole is not the spans'.)
        if cell.contains(&usize::MAX) || u != c.u || v != c.v {
            return None;
        }
        let creases = |knots: &[f64], degree: usize| {
            let mut found = Vec::new();
            let mut k = 0;
            while let Some(&x) = knots.get(k) {
                let same = knots
                    .get(k..)
                    .map_or(1, |rest| rest.iter().take_while(|y| **y == x).count())
                    .max(1);
                if same >= degree.max(1) {
                    found.push(x);
                }
                k += same;
            }
            found
        };
        let (creases_u, creases_v) = match &c.surface {
            Surface::Nurbs(n) => {
                let (p, q) = n.degrees();
                (creases(n.knots_u(), p), creases(n.knots_v(), q))
            }
            _ => (Vec::new(), Vec::new()),
        };
        Some(Net {
            polys,
            us,
            vs,
            cell,
            u,
            v,
            creases_u,
            creases_v,
            lo,
            hi,
            work: 0,
        })
    }

    /// Whether the stretch from `a` to `b` of the line of `u` (`along_u`:
    /// the other parameter at `cross`) lies inside the box by more than
    /// its samples leave open, and over the flat spline where the other
    /// surface is one.
    fn stretch_inside(&self, along_u: bool, cross: f64, ends: (f64, f64)) -> bool {
        // (Counted with the net's pieces, not with the march's work.)
        crate::allowance::unasked(|| {
            crate::allowance::uncounted(|| self.stretch_inside_uncounted(along_u, cross, ends))
        })
    }

    fn stretch_inside_uncounted(&self, along_u: bool, cross: f64, (a, b): (f64, f64)) -> bool {
        let pts: Vec<Vec3> = (0..=SAMPLES)
            .map(|k| {
                let t = a + (b - a) * f64::from(k) / f64::from(SAMPLES);
                let (u, v) = if along_u { (t, cross) } else { (cross, t) };
                self.chart.surface.eval(u, v)
            })
            .collect();
        // (What lies between the samples: their second differences.)
        let mut open = 0.0_f64;
        for ((p, q), r) in pts.iter().zip(pts.iter().skip(1)).zip(pts.iter().skip(2)) {
            open = open.max((*p - *q * 2.0 + *r).length());
        }
        let margin = INSIDE * self.tol.linear + open;
        if !margin.is_finite() || !pts.iter().all(|p| self.within.contains(*p, -margin)) {
            return false;
        }
        if let Field::Free(projector) = &self.field {
            let surface = projector.surface();
            return pts.iter().all(|p| {
                let (fu, fv, _) = projector.foot(*p);
                border_distance(surface, (fu, fv), surface.domain()) > margin
            });
        }
        true
    }

    /// The net on the answer `curves` (each curve's points after the box
    /// cut it, and whether it is closed): `None` where it passes or
    /// cannot run, the refusal where a deep place of one side is not cut
    /// off from a deep place of the other, or the net could not finish
    /// (the module).
    pub(in crate::intersect::march) fn net(&self, curves: &[(Vec<Pt>, bool)]) -> Option<GeomError> {
        let mut net = self.net_of()?;
        count(0, 1);
        // Nothing to cut off where nothing is deep on one of the sides.
        let (mut any_low, mut any_high) = (false, false);
        for poly in &net.polys {
            let margin = rounding(poly);
            any_low = any_low || poly.c.iter().any(|c| c - margin <= net.lo);
            any_high = any_high || poly.c.iter().any(|c| c + margin >= net.hi);
        }
        count(1, net.polys.len() as u64);
        if !(any_low && any_high) {
            return None;
        }
        let verdict = self.net_verdict(&mut net, curves);
        count(1, net.work);
        match verdict {
            Ok(true) => None,
            Ok(false) => {
                count(6, 1);
                Some(unseparated())
            }
            Err(refused) => {
                count(7, 1);
                Some(refused)
            }
        }
    }

    /// Whether every stretch judged is crossed (the module's steps 2 and
    /// 3).
    fn net_verdict(&self, net: &mut Net, curves: &[(Vec<Pt>, bool)]) -> Result<bool, GeomError> {
        let places = net.places()?;
        count(2, places.len() as u64);
        let mut chords: Option<Chords> = None;
        for place in &places {
            // Deep on the other side: at or beyond that edge of the band.
            let (there, here) = if place.side > 0.0 {
                ((1.0, net.lo), (-1.0, net.hi))
            } else {
                ((-1.0, net.hi), (1.0, net.lo))
            };
            for along_u in [true, false] {
                let (from, cross) = if along_u {
                    (place.u, place.v)
                } else {
                    (place.v, place.u)
                };
                for dir in [1.0, -1.0] {
                    let Some(far) = net.first(along_u, cross, from, dir, there)? else {
                        continue;
                    };
                    // Back from there, the last place deep on this side.
                    let near = net
                        .first(along_u, cross, far, -dir, here)?
                        .filter(|near| (*near - from) * dir >= 0.0)
                        .unwrap_or(from);
                    net.work = net.work.saturating_add(u64::from(SAMPLES) + 1);
                    if !self.stretch_inside(along_u, cross, (near, far)) {
                        count(4, 1);
                        continue;
                    }
                    count(3, 1);
                    let chords = chords.get_or_insert_with(|| Chords::of(curves, net.u, net.v));
                    let crossed = chords.crossings(along_u, cross, (near, far));
                    if crossed == 0 {
                        return Ok(false);
                    }
                    if crossed.is_multiple_of(2) {
                        count(5, 1);
                    }
                }
            }
        }
        Ok(true)
    }
}
