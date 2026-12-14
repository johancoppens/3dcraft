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
//! part, where the band can be told from the rounding of the polynomial,
//! [`Net::told`]).
//!
//! 1. *The deep places.* Each span's polynomial is halved until a piece is
//!    closed: its hull stays inside the band (nothing deep: a touch,
//!    isolated or along a curve, is closed here whatever its critical
//!    points do); or the hull of a first derivative keeps one sign and the
//!    piece does not lie on the border the slope runs out at (no extremum
//!    of that kind in it: a border of the chart, or a line of knots across
//!    which the slope may jump); or the piece keeps one sign throughout
//!    and is deep at its middle, which then stands for every extremum in
//!    it (the piece lies in one region of that sign). A piece over which
//!    the polynomial is convex is held to its least value there (its
//!    middle's value less the square of the slope there over twice the
//!    weakest curvature its second differences allow), not to its hull:
//!    about a touch the hull dips below the band on pieces far smaller
//!    than the one over which the surface is known to keep above it (an
//!    egg-crate panel resting on a plate, 3 600 spans: 2.3 million pieces
//!    by the hull alone). Where no place is deep on one of the two sides,
//!    nothing is asked.
//! 2. *The walks.* From each such place, along both parameter lines
//!    through it and both ways, the first place deep on the other side is
//!    found (the first root of a polynomial in one variable, by its
//!    hull). The way from the place to there is a *walk*: places deep on
//!    the first side, one after the other, with a *stretch* between each
//!    two where nothing is deep, and a last stretch to the walk's end,
//!    deep on the other side. A line with no place deep on the other side
//!    before the chart's border asks nothing.
//! 3. *The count.* Every curve of the answer a walk crosses changes the
//!    side. So the curves must cross a stretch between two places deep on
//!    one side an even number of times, and the last stretch, between a
//!    place deep on one side and a place deep on the other, an odd number
//!    of times: else a place the walk meets lies on a side the count
//!    does not give it, and the meeting is refused ([`unseparated`]). A
//!    stretch is judged where all of it lies inside the box by more than
//!    its samples leave open (the march returns nothing outside the box)
//!    and, against a flat spline, over the spline itself; the deep places
//!    between the stretches need not (a dent's floor lies outside a box
//!    drawn about the plate it goes through, and no curve can be there).
//!    A net that runs out of its allowance of pieces ([`out_of_pieces`])
//!    or meets a piece it cannot close ([`untold`]) refuses too: never a
//!    pass.
//!
//! **Why a count.** The form before this one asked only that some curve
//! pass the last stretch of the walk. Where the walk from a dent without
//! a curve runs, within the band, into a dent with one, that stretch is
//! the second dent's far rim, which its own curve passes: the answer
//! stood with one dent cut and the other not (the eighteenth review of
//! the repair: 126 wrong bodies of 864). Counted, the stretch between
//! the two dents, both below, is crossed once, by the second dent's near
//! rim.
//!
//! **What the count admits.** Between two places deep on one side the
//! walk may cross no curve (one region, joined through a bridge within
//! the band) or two (two regions): both leave each place on its side.
//! Whatever lies within the band is never asked: a curve the march left
//! out there bounds a region with no deep place in it, which a stretch
//! enters and leaves, so it takes two crossings from the count or none.
//! A touch has no curve and changes nothing.
//!
//! **Where a stretch begins and ends.** At the band's edges: from the
//! last place deep on the walk's side to the next place deep on either.
//! Only a stretch that comes clear of the deep side counts as one (its
//! gap falls to three quarters of the band or less); a shallower notch
//! in a deep place is part of that place. A curve of the answer cannot
//! be in such a notch, nor at a deep place (the next paragraph), so
//! crossings are sought on the stretches alone.
//!
//! **What is counted.** The answer's curves as they stand after the box
//! cut them, each span the cubic the march fitted in space between two
//! marched points ([`Marcher::span`]), carried to the chart by the foot
//! of its points ([`Marcher::net_foot`]): the curve a boolean cuts the
//! face along. A span crosses the walk's line where the foot passes from
//! one side of it to the other (a place exactly on the line counts as
//! beyond it, for every span alike, so curves that end on the line at one
//! point, as the arms of a crossing do, are counted as on a line a hair
//! beside it); the crossing is narrowed until the foot is on the line to
//! the rounding of the chart's parameters, and counts where it lies
//! strictly between the stretch's ends. A span that comes to the line and
//! turns back within a quarter of its length is looked at for the two
//! crossings it may hide. The fit holds a curve within the tolerance of
//! both surfaces (one and a half times what it measures at three places
//! of each span), so the chart at the foot is within twice that of the
//! other surface: inside the band, clear of every deep place and of the
//! ends of every stretch by what the fit keeps in hand. The first form
//! of the net counted on a cubic rebuilt in the chart's parameters,
//! which is not the fitted one: at two honest crossings of the boolean
//! corpus (a stretch four tolerances long at a steep crossing; a shallow
//! one at a tolerance of 1e-9) it passed the line beside the stretch, and
//! the net refused what was right.
//!
//! **What it does not see.** A region with no extremum inside the chart
//! and the box (one that runs out through the box's side); a stretch
//! that leaves the box; the stretches of a walk past its first
//! [`STRETCHES`] (1 024): the walk stops there, and what lies beyond is
//! not judged, so a walk that long passes whatever its later stretches
//! hold; two deep places of opposite sides that no walk
//! joins; a deep region other than the one its piece's middle lies in,
//! where both lie in one piece of one sign; a curve that runs through a
//! deep place (the fit holds it to both surfaces); pairs without a
//! polynomial (a rational chart, one that closes on itself or has a pole,
//! a cone, a torus, a bending spline or a far ball as the other surface,
//! two analytic surfaces) or whose band is lost in the polynomial's
//! rounding (a cylinder or a ball a few tolerances in radius): there the
//! answer stands as the march gave it.

use super::{Form, Poly, Spans, border_distance, poly_of, rounding, spans_of};
use crate::intersect::UNSEPARATED;
use crate::intersect::field::{Field, flat_spline};
use crate::intersect::march::{Marcher, Pt, out_of_work};
use crate::{GeomError, Surface};
use craft3d_math::Vec3;
use std::cell::Cell;

/// How often a piece is halved before it is taken as one the net cannot
/// close ([`untold`]): either way as it needs, so up to this many times
/// along one parameter.
const NET_DEPTH: u32 = 48;

/// How many pieces of a span may stay open at one level of the halving
/// about one critical point of its polynomial ([`Net::allowed`]).
const PER_LEVEL: u64 = 16;

/// How many pieces of a span its halving may ask per piece across along
/// a touch within the band ([`Net::allowed`]).
const PER_TOUCH: u64 = 16;

/// The walks taken from each deep place: both ways along both parameter
/// lines through it.
const WALKS: u64 = 4;

/// How often the work of a net is charged to the thread's allowance, in
/// units: at each charge, a bound in force is asked whether it is reached.
const CHARGE_EVERY: u64 = 1024;

/// How often a line's polynomial is halved in search of its first root.
const ROOT_DEPTH: u32 = 64;

/// How far inside the box, in tolerances, a stretch must lie to be
/// judged, beyond what its samples leave open.
const INSIDE: f64 = 8.0;

/// The parts a stretch is held to the box in.
const SAMPLES: u32 = 8;

/// The most stretches of one walk that are judged: the walk's later
/// stretches are left unjudged, and the walk passes whatever they hold
/// (the module's *What it does not see*). A walk has at most as many
/// stretches as its line's polynomial reaches the band's edge, at most
/// its degree times the spans it crosses, and one ([`Net::allowed`]):
/// 1 024 is reached only from 512 quadratic spans along one line.
const STRETCHES: u32 = 1024;

/// The share of the band's edge the gap must fall to between two deep
/// places for the way between them to be a stretch.
const CLEAR: f64 = 0.75;

/// The most steps the foot of a point on the chart is sought in.
const FOOT_STEPS: u32 = 12;

/// The most steps a crossing of a line by a span is narrowed in.
const CROSS_STEPS: u32 = 64;

/// The steps the place of a span nearest a line is sought in, where it
/// may come to the line and turn back.
const GRAZE_STEPS: u32 = 24;

/// How many roundings of a span's coefficients the band's edges must
/// stand above for the net to run ([`Net::told`]).
const TOLD: f64 = 4.0;

/// The refusal of an answer that leaves a deep place of one side not cut
/// off from a deep place of the other, in the words callers read
/// ([`crate::intersect::UNSEPARATED`]): a curve left out, or a curve given
/// twice (two crossings where one should be), comes to the same count.
fn unseparated() -> GeomError {
    GeomError::NoConvergence(UNSEPARATED)
}

/// Whether `error` is one of the net's refusals: of an answer
/// ([`unseparated`]), or of a net that could not finish ([`out_of_pieces`],
/// [`untold`]).
pub(in crate::intersect) fn refused(error: &GeomError) -> bool {
    matches!(error, GeomError::NoConvergence(words)
        if [UNSEPARATED, OUT_OF_PIECES, UNTOLD].contains(words))
}

/// The words of [`out_of_pieces`].
const OUT_OF_PIECES: &str = "the curves where two faces cross could not be checked against how the faces lie: the check needs more pieces of the faces than their spans and the places it found allow; not built yet: move one body a little";

/// The refusal of a net that needs more pieces than its allowance
/// ([`Net::allowed`]).
fn out_of_pieces() -> GeomError {
    GeomError::NoConvergence(OUT_OF_PIECES)
}

/// The words of [`untold`].
const UNTOLD: &str = "the curves where two faces cross could not be checked against how the faces lie: on a piece of them, which side of the other face one lies on could not be told; not built yet: move one body a little";

/// The refusal of a net that meets a piece it cannot close.
fn untold() -> GeomError {
    GeomError::NoConvergence(UNTOLD)
}

thread_local! {
    /// What the nets of this thread came to ([`counts`]).
    static COUNTS: Cell<[u64; 8]> = const { Cell::new([0; 8]) };
}

/// What the nets of this thread's marches came to so far: nets run, the
/// pieces they asked (with the evaluations of the chart), the deep places
/// they took walks from, the stretches judged, the stretches not judged
/// (outside the box, or off the flat spline), the evaluations of the chart the
/// counts took (the feet of the curves' points), the answers refused as
/// leaving a deep place on the wrong side, and the nets refused for
/// their pieces or a piece not told.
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
    /// The pieces asked so far: of the spans, of their lines, and the
    /// stretches' samples, held to `allowance`.
    pieces: u64,
    /// What the pieces are held to ([`Net::allowed`]): the spans'
    /// share, and once the deep places are found, theirs besides.
    allowance: u64,
    /// All the net's work so far, in units: its pieces, the evaluations of
    /// the chart the counts of crossings took for the feet of the answer's
    /// curves, and the nodes and spans of the answer's tree looked at.
    work: u64,
    /// The work charged to this thread's allowance so far
    /// ([`crate::allowance::charge`]).
    charged: u64,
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

/// A bound from below on the smaller eigenvalue of the Hessian of `side`
/// times `poly` over its piece, in the piece's own parameters (each from
/// 0 to 1): from the hulls of its second differences, `a ≥ a_lo`,
/// `c ≥ c_lo`, `|b| ≤ b_hi` (as [`super::convex`] reads them), each within
/// the rounding of a difference of the coefficients.
fn weakest(poly: &Poly, side: f64) -> f64 {
    let (p, q) = (poly.du, poly.dv);
    let (pf, qf) = (p as f64, q as f64);
    let ulp = rounding(poly);
    let at = |i: usize, j: usize| poly.at(i, j).unwrap_or(f64::NAN);
    let mut a_lo = f64::INFINITY;
    if p >= 2 {
        for i in 0..=p - 2 {
            for j in 0..=q {
                let d = at(i + 2, j) - 2.0 * at(i + 1, j) + at(i, j);
                a_lo = a_lo.min(pf * (pf - 1.0) * (side * d - 4.0 * ulp));
            }
        }
    } else {
        a_lo = 0.0;
    }
    let mut c_lo = f64::INFINITY;
    if q >= 2 {
        for i in 0..=p {
            for j in 0..=q - 2 {
                let d = at(i, j + 2) - 2.0 * at(i, j + 1) + at(i, j);
                c_lo = c_lo.min(qf * (qf - 1.0) * (side * d - 4.0 * ulp));
            }
        }
    } else {
        c_lo = 0.0;
    }
    let mut b_hi = 0.0_f64;
    if p >= 1 && q >= 1 {
        for i in 0..p {
            for j in 0..q {
                let d = at(i + 1, j + 1) - at(i + 1, j) - at(i, j + 1) + at(i, j);
                b_hi = b_hi.max(pf * qf * (d.abs() + 4.0 * ulp));
            }
        }
    }
    let mean = 0.5 * (a_lo + c_lo);
    let spread = (0.25 * (a_lo - c_lo) * (a_lo - c_lo) + b_hi * b_hi).sqrt();
    mean - spread
}

/// The first derivatives of `poly` at the middle of its piece, in the
/// piece's own parameters (each from 0 to 1).
fn slope_at_middle(poly: &Poly) -> (f64, f64) {
    let (p, q) = (poly.du, poly.dv);
    let at = |i: usize, j: usize| poly.at(i, j).unwrap_or(f64::NAN);
    let along = |along_u: bool| {
        let (n, m) = if along_u { (p, q) } else { (q, p) };
        if n == 0 {
            return 0.0;
        }
        // The differences along the one parameter, each taken across the
        // other at the middle, then along it at the middle.
        let d: Vec<f64> = (0..n)
            .map(|k| {
                let across: Vec<f64> = (0..=m)
                    .map(|l| {
                        if along_u {
                            at(k + 1, l) - at(k, l)
                        } else {
                            at(l, k + 1) - at(l, k)
                        }
                    })
                    .collect();
                value(&across, 0.5)
            })
            .collect();
        n as f64 * value(&d, 0.5)
    };
    (along(true), along(false))
}

/// A bound from below on `side` times `poly` over its piece where that is
/// convex with a weakest curvature above zero: a convex function is, all
/// over the plane, no less than its value at a place less the square of
/// its slope there over twice its weakest curvature (exactly so for a
/// quadratic). `None` where the piece is not so convex.
fn least_where_convex(poly: &Poly, side: f64, middle: f64) -> Option<f64> {
    let weak = weakest(poly, side);
    if !(weak > 0.0) {
        return None;
    }
    let (gu, gv) = slope_at_middle(poly);
    let least = side * middle - (gu * gu + gv * gv) / (2.0 * weak);
    least.is_finite().then_some(least)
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

/// What the halving of one span may ask ([`Net::allowed`] › *The
/// spans*), for a band whose nearer edge is `band` from zero.
fn span_allowance(poly: &Poly, band: f64) -> u64 {
    let (p, q) = (poly.du as u64, poly.dv as u64);
    let critical = p
        .saturating_mul(q)
        .saturating_add(p.saturating_sub(1).saturating_mul(q.saturating_sub(1)));
    let isolated = PER_LEVEL
        .saturating_mul(u64::from(NET_DEPTH))
        .saturating_mul(critical.saturating_add(1));
    // The largest second derivative in the span's own parameters, from
    // the second differences of its coefficients.
    let at = |i: usize, j: usize| poly.at(i, j).unwrap_or(f64::NAN);
    let (pf, qf) = (poly.du as f64, poly.dv as f64);
    let mut kappa = 0.0_f64;
    for i in 0..=poly.du {
        for j in 0..=poly.dv {
            if i + 2 <= poly.du {
                let d = at(i + 2, j) - 2.0 * at(i + 1, j) + at(i, j);
                kappa = kappa.max(pf * (pf - 1.0) * d.abs());
            }
            if j + 2 <= poly.dv {
                let d = at(i, j + 2) - 2.0 * at(i, j + 1) + at(i, j);
                kappa = kappa.max(qf * (qf - 1.0) * d.abs());
            }
            if i < poly.du && j < poly.dv {
                let d = at(i + 1, j + 1) - at(i + 1, j) - at(i, j + 1) + at(i, j);
                kappa = kappa.max(pf * qf * d.abs());
            }
        }
    }
    let across = (kappa / band).sqrt().ceil();
    // (Not a number, or past any count: the halving refuses first.)
    let across = if across.is_finite() && across >= 0.0 {
        across.min(1e12) as u64
    } else {
        0
    };
    let touch = PER_TOUCH.saturating_mul(p.max(q)).saturating_mul(across);
    isolated.saturating_add(touch)
}

impl Net {
    /// A piece asked: refused past the net's allowance, or the bound in
    /// force on this thread's work.
    fn asked(&mut self) -> Result<(), GeomError> {
        self.pieces_asked(1)
    }

    /// `by` pieces asked at once (a stretch's samples).
    fn pieces_asked(&mut self, by: u64) -> Result<(), GeomError> {
        self.pieces = self.pieces.saturating_add(by);
        if self.pieces > self.allowance {
            return Err(out_of_pieces());
        }
        self.spent(by)
    }

    /// Work that is no piece (evaluations of the chart for the feet of the
    /// answer's curves, nodes and spans of the answer looked at): counted
    /// and charged with the pieces, but not held to the net's allowance
    /// (its bound is that of the work in force: [`Net::settle`]).
    fn spent(&mut self, by: u64) -> Result<(), GeomError> {
        self.work = self.work.saturating_add(by);
        if self.work.saturating_sub(self.charged) >= CHARGE_EVERY {
            self.settle();
            if crate::allowance::exhausted() {
                return Err(out_of_work());
            }
        }
        Ok(())
    }

    /// Charges the work not yet charged to this thread's allowance
    /// ([`crate::allowance::charge`]): the net's work is the operation's,
    /// on its count and its ledger, so that a bound on an operation's work
    /// bounds its nets too, however many it runs (the nineteenth review,
    /// W5: an operation with many pairs the net covers could ask that many
    /// nets beyond the bound). Charged on the thread that does it, a unit
    /// a piece, as an evaluation is; within a meeting the shelf keeps, it
    /// is kept with what the meeting cost and charged again when it is
    /// found there (`meet.rs`, `remembered`).
    fn settle(&mut self) {
        crate::allowance::charge(self.work.saturating_sub(self.charged));
        self.charged = self.work;
    }

    /// The pieces a net may ask ([`out_of_pieces`] past them): what the
    /// halving of the spans may need, and once the deep places are found
    /// (`places`), what walks from them may need besides. A piece is
    /// about a third of a microsecond.
    ///
    /// *The spans.* A piece of a span is halved only while none of its
    /// closing tests holds, and away from the critical points of the
    /// span's polynomial a slope keeps its sign over a small enough piece:
    /// pieces stay open about those points. A polynomial of degrees
    /// `(p, q)` has at most `p q + (p − 1)(q − 1)` isolated critical points
    /// (the count of common roots of its two first derivatives, of degrees
    /// `(p − 1, q)` and `(p, q − 1)`). About each, at a level of the
    /// halving, the pieces that hold it or border it on a halving line (up
    /// to four) and those beside them whose slopes do not yet keep a sign
    /// stay open: [`PER_LEVEL`] at most, for at most [`NET_DEPTH`] levels;
    /// the span itself is one more. Where the critical points are not
    /// isolated, a touch within the band along a curve, the pieces along
    /// the curve close where their hull is within the band: at a width
    /// of about `sqrt(band / κ)` of the span, for `κ` the largest second
    /// derivative of the span's polynomial in its own parameters (from its
    /// second differences), so that about `sqrt(κ / band)` lie along a
    /// curve as long as the span is wide, as many again with the levels
    /// above: [`PER_TOUCH`] a piece across, for as many such curves as the
    /// larger degree. A span that needs more has critical points that
    /// are not isolated at the edge of the band (a ridge or a valley that
    /// keeps to it), where the count of pieces doubles every level or two
    /// down to [`NET_DEPTH`]: the runaway this allowance stops, at the
    /// sum over the spans.
    ///
    /// *The places.* From each, [`WALKS`] walks. A walk asks its line's
    /// polynomial for a first root once to its end and three times a
    /// stretch, crossing at most `3 n + 3 s` spans of the line in all
    /// (for `n` the spans along the longer parameter and `s` the walk's
    /// stretches: the stretches follow one another along the walk, and
    /// each search starts in the span the last ended in); a search asks
    /// at most `2 · ROOT_DEPTH · (d + 1) + 1` pieces of a span (two a level
    /// down to the first root, and as many about each of the at most `d`
    /// places of a line's polynomial of degree `d` where it nears the
    /// level it is asked for without reaching it), and one more for the
    /// span's line. A walk has at most `d n + 1` stretches (each begins
    /// where the line's polynomial reaches the band's edge again, which it
    /// does at most `d` times a span), and never more than [`STRETCHES`];
    /// each asks `SAMPLES + 1` samples. The work of the counts of
    /// crossings (the feet of the answer's curves, the answer's tree) is
    /// no piece of the chart: it is charged with the pieces ([`Net::settle`])
    /// and bounded with the operation's work.
    ///
    /// *Measured* (the nineteenth review's egg-crate: 40 by 40 quadratic
    /// spans over a plate, a dimple through it in each cell, at a relative
    /// tolerance of 1e-6): 4 037 deep places and an allowance of 2.29
    /// billion pieces, 14.7 million of them the spans'; the net asked 3.67
    /// million (12 626 in the halving), 3.87 million units with the feet
    /// and the lookups. The walks' share is what they could ask at most,
    /// far above what they do: it stops nothing honest, and what bounds
    /// the walks in practice is the operation's work they are charged to.
    fn allowed(&self, places: u64) -> u64 {
        let spans = self.polys.iter().fold(0_u64, |sum, poly| {
            sum.saturating_add(span_allowance(poly, self.hi.min(-self.lo)))
        });
        let n = self.us.len().max(self.vs.len()) as u64;
        let d = self
            .polys
            .iter()
            .fold(0_usize, |d, poly| d.max(poly.du).max(poly.dv)) as u64;
        let root = 2_u64
            .saturating_mul(u64::from(ROOT_DEPTH))
            .saturating_mul(d.saturating_add(1))
            .saturating_add(1);
        let stretches = d
            .saturating_mul(n)
            .saturating_add(1)
            .min(u64::from(STRETCHES));
        let walk = n
            .saturating_add(stretches)
            .saturating_mul(3)
            .saturating_mul(root.saturating_add(1))
            .saturating_add(stretches.saturating_mul(u64::from(SAMPLES) + 1));
        spans.saturating_add(places.saturating_mul(WALKS.saturating_mul(walk)))
    }

    /// Whether the band can be told from the rounding of the polynomial:
    /// on every span the band passes through (its coefficients are not
    /// all beyond one edge of it), the nearer edge of the band stands
    /// [`TOLD`] roundings of the span's coefficients from zero. Against a
    /// cylinder or a ball the polynomial is the square of a distance less
    /// the square of the radius, and the band about a radius of a few
    /// tolerances is a product of two small numbers: at a tolerance of
    /// 1e-9 and a radius of three tolerances its edges are 8e-18 and
    /// 1.6e-17, under the rounding of a span's coefficients, and no
    /// piece is ever closed (the eighteenth review of the repair: a pin
    /// through a skin, built right, refused as [`untold`]). There the
    /// net does not run, as on a pair without a polynomial.
    fn told(&self) -> bool {
        let edge = self.hi.min(-self.lo);
        self.polys.iter().all(|poly| {
            let margin = rounding(poly);
            let (mut least, mut most) = (f64::INFINITY, f64::NEG_INFINITY);
            for c in &poly.c {
                least = least.min(*c);
                most = most.max(*c);
            }
            let through = least <= self.hi + margin && most >= self.lo - margin;
            !through || edge >= TOLD * margin
        })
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
                let mut may_min = least - margin <= self.lo;
                let mut may_max = most + margin >= self.hi;
                if !may_min && !may_max {
                    continue;
                }
                // A piece over which the polynomial is convex (or, for a
                // maximum, concave) is held to its least value there, not
                // to its hull: about a touch the hull dips below the band
                // long after the surface itself is known to keep above it.
                let middle = value(&line_of(&piece, true, 0.5), 0.5);
                let slack = 4.0 * margin;
                if may_min
                    && least_where_convex(&piece, 1.0, middle).is_some_and(|l| l - slack > self.lo)
                {
                    may_min = false;
                }
                if may_max
                    && least_where_convex(&piece, -1.0, middle)
                        .is_some_and(|l| -l + slack < self.hi)
                {
                    may_max = false;
                }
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
    /// positive; `None` where the border of the chart comes first, or
    /// the end of the span that holds `until`.
    fn first(
        &mut self,
        along_u: bool,
        cross: f64,
        from: f64,
        dir: f64,
        (sigma, level): (f64, f64),
        until: Option<f64>,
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
            if until.is_some_and(|until| (b - until) * dir >= 0.0) {
                return Ok(None);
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

/// A span of a curve of the answer: two marched points, the cubic the
/// march fitted between them in space ([`Marcher::span`]), a ball that
/// holds it, and, once they are asked, the feet on the chart of five
/// places along it (its ends, which are marched points of the chart, and
/// its quarters).
struct Chord {
    a: Pt,
    b: Pt,
    cubic: [Vec3; 4],
    middle: Vec3,
    radius: f64,
    feet: Option<[(f64, f64); 5]>,
}

/// A place of a span: its share of the span, how far its foot lies beyond
/// the line, and the foot.
type Along = (f64, f64, (f64, f64));

/// The side of a line a place lies on, by how far beyond it its foot is:
/// a place exactly on the line is beyond it.
fn beyond(g: f64) -> bool {
    g >= 0.0
}

/// How far `p` lies from the stretch from `a` to `b`.
fn off_stretch(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let along = b - a;
    let len2 = along.length_squared();
    if !(len2 > 0.0) {
        return p.distance(a);
    }
    let t = ((p - a).dot(along) / len2).clamp(0.0, 1.0);
    p.distance(a + along * t)
}

impl Chord {
    /// The parameters of the chart the span is at near its share `s`, to
    /// the first order: the cubic with the span's ends and tangents in
    /// the parameters. Where a foot is sought from, never a foot.
    fn guess(&self, s: f64) -> (f64, f64) {
        let [c0, c1, _, _] = self.cubic;
        let l = c0.distance(c1);
        let (a, b) = (&self.a, &self.b);
        let r = 1.0 - s;
        let (w0, w1, w2, w3) = (r * r * r, 3.0 * r * r * s, 3.0 * r * s * s, s * s * s);
        (
            w0 * a.u + w1 * (a.u + a.du * l) + w2 * (b.u - b.du * l) + w3 * b.u,
            w0 * a.v + w1 * (a.v + a.dv * l) + w2 * (b.v - b.dv * l) + w3 * b.v,
        )
    }
}

/// The spans of the answer's curves, a tree of their balls' boxes, and
/// the evaluations of the chart their feet took.
struct Chords {
    all: Vec<Chord>,
    /// The tree of the spans' boxes ([`Chords::near`]), its root first.
    nodes: Vec<Node>,
    /// The spans the tree's leaves hold, a leaf's in a run.
    order: Vec<usize>,
    /// The spans not in the tree: those whose ball is not a number.
    loose: Vec<usize>,
    /// The largest radius of a span's ball in the tree.
    widest: f64,
    evals: u64,
    /// The nodes and spans looked at in the tree ([`Chords::near`]).
    looked: u64,
}

/// A node of the tree of the spans' boxes: the box that holds the boxes
/// of its spans, and its two halves, or at a leaf the run of
/// [`Chords::order`] it holds.
struct Node {
    lo: Vec3,
    hi: Vec3,
    halves: Option<(usize, usize)>,
    held: (usize, usize),
}

/// The most spans a leaf of the tree of the spans' boxes holds.
const LEAF: usize = 8;

impl Chords {
    fn of(curves: &[(Vec<Pt>, bool)]) -> Chords {
        let mut ends: Vec<(Pt, Pt)> = Vec::new();
        for (pts, closed) in curves {
            ends.extend(pts.iter().copied().zip(pts.iter().copied().skip(1)));
            if let (true, Some(first), Some(last)) = (*closed, pts.first(), pts.last()) {
                ends.push((*last, *first));
            }
        }
        let all = ends
            .into_iter()
            .map(|(a, b)| {
                let cubic = Marcher::span(&a, &b);
                let [c0, c1, _, c3] = cubic;
                Chord {
                    a,
                    b,
                    cubic,
                    middle: (c0 + c3) * 0.5,
                    // (The cubic lies in the hull of its four points, the
                    // inner two a handle from the ends.)
                    radius: 0.5 * c0.distance(c3) + c0.distance(c1),
                    feet: None,
                }
            })
            .collect::<Vec<Chord>>();
        let (nodes, order, loose) = Chords::tree(&all);
        let widest = order
            .iter()
            .filter_map(|k| all.get(*k))
            .fold(0.0_f64, |w, c| w.max(c.radius));
        Chords {
            all,
            nodes,
            order,
            loose,
            widest,
            evals: 0,
            looked: 0,
        }
    }

    /// The tree of the spans' boxes (each the cube about its middle by
    /// its radius): the spans halved, from the root down, along the
    /// longest side of the box of their middles, at its median, until a
    /// run holds no more than [`LEAF`]. Every node halves its run, so the
    /// tree is at most as deep as the count of the spans has binary
    /// digits, and is built with no recursion. The spans whose ball is not
    /// a number are kept beside it, to be asked always (as the scan of
    /// every span asked them).
    fn tree(all: &[Chord]) -> (Vec<Node>, Vec<usize>, Vec<usize>) {
        let finite = |c: &Chord| c.middle.is_finite() && c.radius.is_finite();
        let (mut order, loose): (Vec<usize>, Vec<usize>) =
            (0..all.len()).partition(|k| all.get(*k).is_some_and(finite));
        let mut nodes = Vec::new();
        if order.is_empty() {
            return (nodes, order, loose);
        }
        let ball = |k: usize| all.get(k).map(|c| (c.middle, c.radius));
        nodes.push(Node {
            lo: Vec3::ZERO,
            hi: Vec3::ZERO,
            halves: None,
            held: (0, order.len()),
        });
        let mut todo = vec![0_usize];
        while let Some(n) = todo.pop() {
            let Some(&Node { held: (a, b), .. }) = nodes.get(n) else {
                continue;
            };
            let Some(run) = order.get_mut(a..b) else {
                continue;
            };
            let far = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
            let (mut lo, mut hi) = (far, -far);
            let (mut least, mut most) = (far, -far);
            for (middle, radius) in run.iter().filter_map(|k| ball(*k)) {
                let r = Vec3::new(radius, radius, radius);
                lo = lo.min(middle - r);
                hi = hi.max(middle + r);
                least = least.min(middle);
                most = most.max(middle);
            }
            let halves = if run.len() > LEAF {
                let side = most - least;
                let key = |k: usize| {
                    ball(k).map_or(0.0, |(m, _)| {
                        if side.x >= side.y && side.x >= side.z {
                            m.x
                        } else if side.y >= side.z {
                            m.y
                        } else {
                            m.z
                        }
                    })
                };
                run.sort_by(|p, q| key(*p).total_cmp(&key(*q)).then(p.cmp(q)));
                let middle = a + run.len() / 2;
                let first = nodes.len();
                for held in [(a, middle), (middle, b)] {
                    nodes.push(Node {
                        lo: Vec3::ZERO,
                        hi: Vec3::ZERO,
                        halves: None,
                        held,
                    });
                }
                todo.push(first + 1);
                todo.push(first);
                Some((first, first + 1))
            } else {
                None
            };
            if let Some(node) = nodes.get_mut(n) {
                node.lo = lo;
                node.hi = hi;
                node.halves = halves;
            }
        }
        (nodes, order, loose)
    }

    /// The spans whose box comes within `pad` of the box from `least` to
    /// `most` (by the tree), with the spans kept beside it, in the order
    /// of the spans: every span whose ball the scan of each span would
    /// find within reach of the box, for `pad` at least what it adds to a
    /// span's radius, and others. The nodes and spans looked at are added
    /// to [`Chords::looked`]. All the spans where the box is not a number.
    fn near(&mut self, least: Vec3, most: Vec3, pad: f64) -> Vec<usize> {
        if !(least.is_finite() && most.is_finite() && pad.is_finite()) {
            self.looked = self.looked.saturating_add(self.all.len() as u64);
            return (0..self.all.len()).collect();
        }
        let (lo, hi) = (
            least - Vec3::new(pad, pad, pad),
            most + Vec3::new(pad, pad, pad),
        );
        let mut found = self.loose.clone();
        let mut todo = if self.nodes.is_empty() {
            Vec::new()
        } else {
            vec![0_usize]
        };
        while let Some(n) = todo.pop() {
            self.looked = self.looked.saturating_add(1);
            let Some(node) = self.nodes.get(n) else {
                continue;
            };
            let apart = node.lo.x > hi.x
                || node.lo.y > hi.y
                || node.lo.z > hi.z
                || node.hi.x < lo.x
                || node.hi.y < lo.y
                || node.hi.z < lo.z;
            if apart {
                continue;
            }
            match node.halves {
                Some((first, second)) => {
                    todo.push(second);
                    todo.push(first);
                }
                None => {
                    if let Some(run) = self.order.get(node.held.0..node.held.1) {
                        found.extend_from_slice(run);
                    }
                }
            }
        }
        found.sort_unstable();
        self.looked = self.looked.saturating_add(found.len() as u64);
        found
    }

    /// The foot of the span `k` at its share `s`, sought from `guess`.
    fn foot(&mut self, m: &Marcher, k: usize, s: f64, guess: (f64, f64)) -> Option<(f64, f64)> {
        let chord = self.all.get(k)?;
        let x = Marcher::bezier(&chord.cubic, s);
        let foot = m.net_foot(x, guess, &mut self.evals);
        (foot.0.is_finite() && foot.1.is_finite()).then_some(foot)
    }

    /// The feet of the span `k` at its ends and its quarters.
    fn feet(&mut self, m: &Marcher, k: usize) -> Option<[(f64, f64); 5]> {
        let chord = self.all.get(k)?;
        if let Some(feet) = chord.feet {
            return Some(feet);
        }
        let (first, last) = ((chord.a.u, chord.a.v), (chord.b.u, chord.b.v));
        let guesses = [chord.guess(0.25), chord.guess(0.5), chord.guess(0.75)];
        let mut feet = [first, first, first, first, last];
        for (n, guess) in guesses.into_iter().enumerate() {
            let s = 0.25 * (n as f64 + 1.0);
            let foot = self.foot(m, k, s, guess)?;
            if let Some(slot) = feet.get_mut(n + 1) {
                *slot = foot;
            }
        }
        if let Some(chord) = self.all.get_mut(k) {
            chord.feet = Some(feet);
        }
        Some(feet)
    }

    /// The place of the span `k` between `lo` and `hi`, on different
    /// sides of the line, where its foot is on the line: narrowed by the
    /// secant, every third time by halves, until the foot is on the line
    /// to within `tiny`. The foot there.
    fn narrowed(
        &mut self,
        m: &Marcher,
        k: usize,
        (line, tiny): ((bool, f64), f64),
        (mut lo, mut hi): (Along, Along),
    ) -> Option<(f64, f64)> {
        let (along_u, cross) = line;
        let mut best = if lo.1.abs() <= hi.1.abs() { lo } else { hi };
        for round in 0..CROSS_STEPS {
            if best.1.abs() <= tiny {
                break;
            }
            let width = hi.0 - lo.0;
            if !(width > 4096.0 * f64::EPSILON) {
                break;
            }
            let mut s = if round % 3 == 2 {
                0.5 * (lo.0 + hi.0)
            } else {
                lo.0 - lo.1 * width / (hi.1 - lo.1)
            };
            if !(s > lo.0 && s < hi.0) {
                s = 0.5 * (lo.0 + hi.0);
            }
            if !(s > lo.0 && s < hi.0) {
                break;
            }
            let share = (s - lo.0) / width;
            let guess = (
                lo.2.0 + (hi.2.0 - lo.2.0) * share,
                lo.2.1 + (hi.2.1 - lo.2.1) * share,
            );
            let foot = self.foot(m, k, s, guess)?;
            let beside = if along_u { foot.1 } else { foot.0 };
            let g = beside - cross;
            let here = (s, g, foot);
            if g.abs() <= best.1.abs() {
                best = here;
            }
            if beyond(g) == beyond(lo.1) {
                lo = here;
            } else {
                hi = here;
            }
        }
        Some(best.2)
    }

    /// Where the span `k` crosses the line of `u` (`along_u`: the other
    /// parameter at `cross`), as places along the line, added to `found`.
    /// `None` where a foot could not be had.
    fn crossed(
        &mut self,
        m: &Marcher,
        k: usize,
        line: (bool, f64),
        tiny: f64,
        found: &mut Vec<f64>,
    ) -> Option<()> {
        let (along_u, cross) = line;
        let feet = self.feet(m, k)?;
        let across = |foot: (f64, f64)| {
            let beside = if along_u { foot.1 } else { foot.0 };
            beside - cross
        };
        let place = |foot: (f64, f64)| if along_u { foot.0 } else { foot.1 };
        let at: Vec<Along> = feet
            .iter()
            .enumerate()
            .map(|(n, foot)| (0.25 * n as f64, across(*foot), *foot))
            .collect();
        if !at.iter().all(|x| x.1.is_finite()) {
            return None;
        }
        // How far the foot may stray from the straight way between two
        // of its five places: by their second differences, four times
        // what a parabola through them does.
        let mut bulge = 0.0_f64;
        for ((p, q), r) in at.iter().zip(at.iter().skip(1)).zip(at.iter().skip(2)) {
            bulge = bulge.max(0.5 * (p.1 - 2.0 * q.1 + r.1).abs());
        }
        for (lo, hi) in at.iter().copied().zip(at.iter().copied().skip(1)) {
            if beyond(lo.1) != beyond(hi.1) {
                found.push(place(self.narrowed(m, k, (line, tiny), (lo, hi))?));
                continue;
            }
            if lo.1.abs().min(hi.1.abs()) > bulge {
                continue;
            }
            // Both ends on one side and within the stray of the line: the
            // place between them nearest the line, or furthest beyond it.
            let toward = if beyond(lo.1) { 1.0 } else { -1.0 };
            let (mut a, mut b) = (lo.0, hi.0);
            let mut least = if toward * lo.1 <= toward * hi.1 {
                lo
            } else {
                hi
            };
            for _ in 0..GRAZE_STEPS {
                let third = (b - a) / 3.0;
                let (s1, s2) = (a + third, b - third);
                if !(s1 > a && s2 < b && s1 < s2) {
                    break;
                }
                let mut asked = [lo, lo];
                for (slot, s) in asked.iter_mut().zip([s1, s2]) {
                    let share = (s - lo.0) / (hi.0 - lo.0);
                    let guess = (
                        lo.2.0 + (hi.2.0 - lo.2.0) * share,
                        lo.2.1 + (hi.2.1 - lo.2.1) * share,
                    );
                    let foot = self.foot(m, k, s, guess)?;
                    *slot = (s, across(foot), foot);
                }
                let [first, second] = asked;
                for here in [first, second] {
                    if toward * here.1 < toward * least.1 {
                        least = here;
                    }
                }
                if toward * first.1 <= toward * second.1 {
                    b = s2;
                } else {
                    a = s1;
                }
                if beyond(least.1) != beyond(lo.1) {
                    break;
                }
            }
            if beyond(least.1) != beyond(lo.1) {
                found.push(place(self.narrowed(m, k, (line, tiny), (lo, least))?));
                found.push(place(self.narrowed(m, k, (line, tiny), (least, hi))?));
            }
        }
        Some(())
    }

    /// Where the answer's curves cross the stretch from `start` to `far`
    /// of the line of `u` (`along_u`: the other parameter at `cross`),
    /// strictly between its ends, in the order of travel. `pts` are the
    /// stretch's samples in space and `slack` how far from their polygon
    /// a curve that crosses it may lie: only the spans whose ball
    /// reaches that near are asked for their feet. `None` where a foot
    /// could not be had.
    fn crossings(
        &mut self,
        m: &Marcher,
        line: (bool, f64),
        (start, far): (f64, f64),
        pts: &[Vec3],
        slack: f64,
    ) -> Option<Vec<f64>> {
        let (along_u, _) = line;
        let (mut least, mut most) = (
            Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY),
            Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY),
        );
        for p in pts {
            least = least.min(*p);
            most = most.max(*p);
        }
        let range = if along_u { m.chart.v } else { m.chart.u };
        let tiny = 256.0 * f64::EPSILON * (range.1 - range.0).abs();
        let mut found = Vec::new();
        // Only the spans the tree finds near the box are looked at, and
        // in the order of the spans, as the scan of every span looked at
        // them: the tree's boxes are the spans' balls' cubes, so a span
        // whose ball reaches within `slack` of the box (below) has a box
        // within `slack` of it, and the pad is `slack` and a millionth
        // more of the sizes, far beyond what rounding the two ways of
        // reading "within reach" apart can part them by (a few roundings
        // of the largest of the box's places, the slack and the widest
        // span).
        let scale = [least.x, least.y, least.z, most.x, most.y, most.z]
            .iter()
            .fold(slack.max(self.widest), |m, x| m.max(x.abs()));
        let pad = slack + 1e-6 * scale;
        for k in self.near(least, most, pad) {
            let Some(chord) = self.all.get(k) else {
                continue;
            };
            let reach = chord.radius + slack;
            let c = chord.middle;
            let outside = c.x < least.x - reach
                || c.x > most.x + reach
                || c.y < least.y - reach
                || c.y > most.y + reach
                || c.z < least.z - reach
                || c.z > most.z + reach;
            // (A span that is not a number anywhere is asked, and refuses.)
            if outside
                || !pts
                    .iter()
                    .zip(pts.iter().skip(1))
                    .any(|(p, q)| !(off_stretch(c, *p, *q) > reach))
            {
                continue;
            }
            self.crossed(m, k, line, tiny, &mut found)?;
        }
        let dir = if far >= start { 1.0 } else { -1.0 };
        found.retain(|e| (*e - start) * dir > 0.0 && (far - *e) * dir > 0.0);
        found.sort_by(|a, b| (a * dir).total_cmp(&(b * dir)));
        Some(found)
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
            pieces: 0,
            allowance: 0,
            work: 0,
            charged: 0,
        })
    }

    /// The stretch from `a` to `b` of the line of `u` (`along_u`: the
    /// other parameter at `cross`) where it is judged: it lies inside
    /// the box by more than its samples leave open, and over the flat
    /// spline where the other surface is one. Its samples in space, and
    /// how far from their polygon a curve that crosses the stretch may
    /// lie (the fit holds a curve within the tolerance of the chart:
    /// twice that, and what the samples leave open between them).
    fn stretch(&self, along_u: bool, cross: f64, ends: (f64, f64)) -> Option<(Vec<Vec3>, f64)> {
        // (Counted with the net's pieces, and charged with them
        // (`Net::settle`), not as evaluations of the march.)
        crate::allowance::unasked(|| {
            crate::allowance::uncounted(|| self.stretch_uncounted(along_u, cross, ends))
        })
    }

    fn stretch_uncounted(
        &self,
        along_u: bool,
        cross: f64,
        (a, b): (f64, f64),
    ) -> Option<(Vec<Vec3>, f64)> {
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
            return None;
        }
        if let Field::Free(projector) = &self.field {
            let surface = projector.surface();
            let over = pts.iter().all(|p| {
                let (fu, fv, _) = projector.foot(*p);
                border_distance(surface, (fu, fv), surface.domain()) > margin
            });
            if !over {
                return None;
            }
        }
        Some((pts, 2.0 * self.tol.linear + open))
    }

    /// The parameters of the foot of `x` on the chart, sought from
    /// `guess`: the place of the chart whose tangent plane `x` lies
    /// straight above, by steps in the first fundamental form, kept to
    /// the chart's rectangle; each step an evaluation of the chart, added
    /// to `evals`. For a point within the tolerance of the chart and a
    /// guess beside its foot the steps close in at once; what they have
    /// after [`FOOT_STEPS`] is given as it is.
    fn net_foot(&self, x: Vec3, guess: (f64, f64), evals: &mut u64) -> (f64, f64) {
        crate::allowance::unasked(|| {
            crate::allowance::uncounted(|| self.net_foot_uncounted(x, guess, evals))
        })
    }

    fn net_foot_uncounted(&self, x: Vec3, guess: (f64, f64), evals: &mut u64) -> (f64, f64) {
        let c = &self.chart;
        if !(guess.0.is_finite() && guess.1.is_finite() && x.is_finite()) {
            return (f64::NAN, f64::NAN);
        }
        let within = |u: f64, v: f64| (u.max(c.u.0).min(c.u.1), v.max(c.v.0).min(c.v.1));
        let (mut u, mut v) = within(guess.0, guess.1);
        // How far the last step went, in space: the steps close in until
        // they are the rounding of the place, and then no further.
        let mut last = f64::INFINITY;
        for _ in 0..FOOT_STEPS {
            let (p, su, sv) = c.at(u, v);
            *evals = evals.saturating_add(1);
            let d = x - p;
            let (g11, g12, g22) = (su.dot(su), su.dot(sv), sv.dot(sv));
            let det = g11 * g22 - g12 * g12;
            if !(det > 0.0) {
                break;
            }
            let (ru, rv) = (d.dot(su), d.dot(sv));
            let (nu, nv) = within(
                u + (g22 * ru - g12 * rv) / det,
                v + (g11 * rv - g12 * ru) / det,
            );
            if !(nu.is_finite() && nv.is_finite()) {
                break;
            }
            let step = (su * (nu - u) + sv * (nv - v)).length();
            (u, v) = (nu, nv);
            let rounding = 16.0 * f64::EPSILON * (x.length() + p.length());
            if !(step > rounding && step < 0.5 * last) {
                break;
            }
            last = step;
        }
        (u, v)
    }

    /// The net on the answer `curves` (each curve's points after the box
    /// cut it, and whether it is closed): `None` where it passes or
    /// cannot run, the refusal where a deep place is not on the side the
    /// count of the curves gives it, or the net could not finish (the
    /// module).
    pub(in crate::intersect::march) fn net(&self, curves: &[(Vec<Pt>, bool)]) -> Option<GeomError> {
        let mut net = self.net_of()?;
        if !net.told() {
            return None;
        }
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
        net.settle();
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

    /// Whether every stretch judged is crossed as often as the sides of
    /// the deep places at its ends ask (the module's steps 2 and 3).
    fn net_verdict(&self, net: &mut Net, curves: &[(Vec<Pt>, bool)]) -> Result<bool, GeomError> {
        // The spans' share first; the places' once they are found.
        net.allowance = net.allowed(0);
        let places = net.places()?;
        count(2, places.len() as u64);
        net.allowance = net.allowed(places.len() as u64);
        // Nothing to cut off where no place is deep on one of the two
        // sides: a place deep on a side that has none would have been
        // found (the least of the polynomial over the chart is at an
        // extremum, which no piece closes but as a place).
        if !(places.iter().any(|p| p.side > 0.0) && places.iter().any(|p| p.side < 0.0)) {
            return Ok(true);
        }
        let mut chords = Chords::of(curves);
        for place in &places {
            // Deep on the other side: at or beyond that edge of the band.
            let (there, here) = if place.side > 0.0 {
                ((1.0, net.lo), (-1.0, net.hi))
            } else {
                ((-1.0, net.hi), (1.0, net.lo))
            };
            // Clear of this side's deep places: within the band by a
            // quarter of it, or beyond.
            let clear_of = (-here.0, CLEAR * here.1);
            for along_u in [true, false] {
                let (from, cross) = if along_u {
                    (place.u, place.v)
                } else {
                    (place.v, place.u)
                };
                for dir in [1.0, -1.0] {
                    let Some(far) = net.first(along_u, cross, from, dir, there, None)? else {
                        continue;
                    };
                    let before = |x: f64, y: f64| (y - x) * dir > 0.0;
                    // The walk's stretches, one after the other: from a
                    // place deep on this side (`at`) the next place clear
                    // of it, and about that the last place deep on this
                    // side before it and the first place deep after it,
                    // on this side or, at the walk's end, on the other.
                    let mut at = from;
                    for _ in 0..STRETCHES {
                        let clear = net.first(along_u, cross, at, dir, clear_of, Some(far))?;
                        let Some(clear) = clear.filter(|c| before(*c, far)) else {
                            break;
                        };
                        let again = net
                            .first(along_u, cross, clear, dir, here, Some(far))?
                            .filter(|e| before(*e, far));
                        let begin = net
                            .first(along_u, cross, clear, -dir, here, Some(at))?
                            .filter(|b| !before(*b, at))
                            .unwrap_or(at);
                        let end = again.unwrap_or(far);
                        net.pieces_asked(u64::from(SAMPLES) + 1)?;
                        if let Some((pts, slack)) = self.stretch(along_u, cross, (begin, end)) {
                            count(3, 1);
                            let (had, looked_before) = (chords.evals, chords.looked);
                            let crossings =
                                chords.crossings(self, (along_u, cross), (begin, end), &pts, slack);
                            let evals = chords.evals.saturating_sub(had);
                            count(5, evals);
                            // (The nodes and spans the tree looked at, a
                            // sixteenth of a piece each: a box held to a
                            // box.)
                            let looked = chords.looked.saturating_sub(looked_before);
                            net.spent(evals.saturating_add(looked / 16))?;
                            let Some(crossings) = crossings else {
                                return Err(untold());
                            };
                            // Even between two places deep on this side,
                            // odd before the end, deep on the other.
                            if crossings.len().is_multiple_of(2) == again.is_none() {
                                return Ok(false);
                            }
                        } else {
                            count(4, 1);
                        }
                        let Some(next) = again else {
                            break;
                        };
                        at = next;
                    }
                }
            }
        }
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    /// A regression test of wording, not a proof (`docs/testing.md` ›
    /// *Changing an expectation*, condition 3): it holds the words the
    /// net's refusals end with, as written. `UNSEPARATED` ends in the
    /// advice measured on one family, a row of wells against a plate
    /// (`crates/kernel/tests/boolean_net_advice.rs` holds the behaviour);
    /// the two refusals of a net that could not finish, never met in a
    /// design, end as they did before that measurement, naming no size and
    /// no direction.
    #[test]
    fn each_net_refusal_ends_in_its_advice() {
        let unseparated = crate::intersect::UNSEPARATED;
        assert!(
            unseparated.ends_with(
                "; not built yet: move one body a fraction of the tolerance toward or away from the other where their faces nearly meet (sliding it along a flat face changes nothing)"
            ),
            "{unseparated}"
        );
        for words in [super::OUT_OF_PIECES, super::UNTOLD] {
            assert!(
                words.ends_with("; not built yet: move one body a little"),
                "{words}"
            );
        }
    }
}
