//! How wide a disc about a stationary point of `f` may be
//! ([`Marcher::disc`]): no wider than a bound proves the second-order model
//! holds over it, where one is had; elsewhere its rings alone decide, as
//! before (owed).
//!
//! A disc settles every cell it covers: no seed is taken inside it, so
//! whatever its claim misses is not traced. Its claim (the zero set of `f`
//! in it is the point, the two branches through it, or nothing) stands on
//! `f` having no other critical point in it. Twenty-four samples of the
//! gradient on two rings do not show that: a dip of a spline face through
//! the plane between the rings, 0.1 from the point where the faces come
//! nearest, was inside a disc of radius 0.45 and its closed curve was never
//! traced (the ninth round of check/coincident-band, 2026-12-08: a bowl
//! 5 to 1e6 tolerances clear of a plane, or of a cylinder, with such a dip
//! through it, every boolean wrong with its checks clean;
//! `crates/kernel/tests/boolean_dip_plate.rs`).
//!
//! **The bound** (a polynomial spline face walked against a plane, a
//! cylinder or a ball). Against a plane `f = n · (S − o)` is, on each
//! Bézier span of the face, a polynomial in the span's parameters whose
//! Bernstein coefficients are `n · P` of its control points. Against a
//! cylinder or a ball `f = ρ − r` is none, but `g = ρ² − r²` is (`ρ²` the
//! sum of the squares of the coordinates of `S − c` across the axis, or all
//! three for a ball: products of polynomials, their coefficients by the
//! product rule of Bernstein polynomials), and where `ρ > 0`, `∇g = 2 ρ ∇f`:
//! the same critical points, the same zero set and sign, and at a critical
//! point `D²g = 2 ρ D²f`. The second derivatives of the polynomial are
//! bounded over a span by their coefficients (differences of its own; a
//! Bézier patch lies in the hull of its coefficients). Where on every span
//! the disc's rectangle of parameters meets they lie within [`DISC_MODEL`]
//! times the weaker eigenvalue `λ` of its Hessian `H` at the point (the norm
//! of the difference by its entries, with an allowance for the rounding of
//! the coefficients), its gradient differs from `H x` by less than
//! `λ |x| ≤ |H x|`: no other critical point lies in the disc, and where the
//! point is a minimum over the other surface (or a maximum under it) the
//! sign holds over the disc. The disc is cut back to the nearest span that
//! fails, measured as the disc measures (the chart's speeds at the point).
//! (A point on the axis or at the centre makes `g` critical: its span
//! fails, which is the safe side.)
//!
//! **Where no bound is had** (a rational spline face, one closed on
//! itself; a cone, a torus or another spline that bends as the other
//! surface; a ball far larger than the part, whose distance is taken
//! without loss and whose `ρ²` would not be: no meaning is lost by its
//! form, but its coefficients would be rounded at the size of its centre;
//! two analytic surfaces) the disc is the one its rings take, as before:
//! a dip between the rings is still unseen there (owed:
//! `docs/design/booleans.md` › *A closed curve inside a disc*). A cap at
//! the edge of the span the point lies in was tried there and removed
//! (2026-12-09): it is no proof, and it refused what `main` builds three
//! times over, each time beside a place an exemption had just been made
//! for (revolve's horn sectors at a pole; weighted bowls touching a plate
//! or a rod, the twelfth review's R12-1; a weighted bowl of 100 spans 1.5
//! tolerances over a plate, at five times `main`'s work). A flat face
//! stored as a spline is not walked against one that bends (`meet.rs` ›
//! `numeric`), and against it the bound is the plane's, as far as the foot
//! of the point lies inside it.
//!
//! **Pieces.** A span is asked whole first; one that fails is halved (de
//! Casteljau, across its longer side by the speeds) and its halves asked,
//! down to [`DEPTH`] halvings, since a hull bounds a piece the more
//! tightly the smaller it is (a single bicubic dome is one span, and only
//! its pieces near the point keep the Hessian's model). The model is proven
//! over the rectangle out to the nearest piece that fails, and to the
//! nearest line of knots across which the gradient may jump (a knot of the
//! degree's multiplicity or more).
//!
//! **The sign, beyond that rectangle.** About an extremum (a minimum over
//! the other surface or touching it, a maximum under it; the side the
//! Hessian's, and the place's own where that lies beyond the tolerance),
//! the disc may reach past the rectangle over pieces whose coefficients
//! all keep that side's sign beyond their rounding: `f` has no zero there,
//! which is all the disc claims of them. (About a touch they keep above
//! the band of a dip instead, below: what goes through the other surface
//! by less than the band is taken with the touch.) Beyond the rectangle the sign is
//! asked of every piece, whether or not its second derivatives keep the
//! model: a piece that keeps it, fenced off from the point by pieces that
//! do not, is not joined to it by the model (the ninth review's island, a
//! second bowl of the roof's own curvature through the plane beyond a
//! fence that keeps clear of it). The disc is cut back to the nearest piece
//! past the rectangle that does not keep the sign, or to the rectangle
//! where the point is no extremum.
//!
//! **Convex about an extremum.** The rectangle about an extremum is the
//! larger of the model's and the one over which `side · f` is convex (on
//! every piece the Bernstein coefficients of its second derivatives make
//! its Hessian positive semidefinite, [`convex`]): there `f` keeps above
//! its tangent plane at the point, which, the slope there next to nothing,
//! keeps it on its side (a minimum over the other surface, a maximum under
//! it) or above the band of a dip (a touch, below). The model
//! asks the second derivatives to stay within a quarter of the weaker
//! eigenvalue, which a dome whose curvature changes across its one span
//! leaves at a small rectangle about a flat top; the corpus's tangent
//! pairs (a flat face, a cylinder or a dome on a domed roof's top) needed
//! more than that rectangle to stay within the march's cells.
//!
//! **The band of a dip beside a touch** ([`Marcher::dip_band`]). A disc
//! about a touch, at a point or along a curve, may hide no dip of twice
//! the tolerance or more through the other surface: that is a crossing by
//! the kernel's own rule, and the bound cuts the disc short of it. What
//! goes through by less is taken with the touch, as the rings took it:
//! under half the tolerance it is a touch by the same rule, and from half
//! to twice it the kernel tells neither one place nor two. A touch is
//! itself within the tolerance, so the piece that holds its point keeps
//! the band wherever the touch lies in its own.
//!
//! **A touch along a curve** (`march.rs` › `one_sided`, where the Hessian
//! is flat) is bound in the fall-back form ([`Marcher::touch_limit`]): the
//! disc its rings take first stands where it lies within the reach over
//! which `side · f` keeps above the band (the disc taken without a bound,
//! to the bit); beyond it the disc is the widest of the same halving under
//! the limit, on the bound's word alone (its rings are not asked again:
//! they would see the touch's own shallow crossing, which says nothing of
//! a dip); where no disc of at least the march's least lies under the
//! limit, none is made (the rings' disc, which stood there for an hour of
//! 2026-12-10, is the one the bound has just refuted: what every disc
//! stands on is said at `one_sided`). A first bound of
//! the side `f` keeps (2026-12-08 to the morning of 2026-12-10) asked for
//! a quarter, then half, of the tolerance from zero, made no disc where a
//! piece failed, and refused three times what `main` answers: a plane
//! rising off a lofted skin's ruling (the wing's spar on its skin), dips
//! under the tolerance beside a touch line (the eleventh review's R11-1),
//! and the RC wing Jig's top spar, whose plane holds the skin's crest line
//! while the crest stands 0.5 to 0.66 tolerances over it
//! (`docs/design/booleans.md` › *A closed curve inside a disc*).
//!
//! **A touch held** ([`Held`], [`Marcher::touch_held`]). Where the bound
//! shows that what crosses beside a touch is closed in about it and no
//! deeper than the touch itself and a quarter of the tolerance, no seed is
//! taken there: the meeting is the touch's point, whatever order the
//! cells came in. **A tacnode** (`tacnode.rs`) makes
//! the smallest disc that parts its arms, as before: its model (the arms,
//! across which `f` changes sign) no polynomial bound here reaches, and a
//! cap of its span changed what two random designs answered where a
//! fillet lies tangent along a face (owed).

use super::{DISC_MODEL, Marcher, Stationary};
use crate::intersect::field::{Field, flat_spline};
use crate::{BezierSpan, RationalBezierPatch, Surface};
use craft3d_math::{Portable, Vec3};
use std::sync::Arc;

mod net;
pub(super) use net::counts as net_counts;
pub(super) use net::refused as net_refused;

/// How often a span that fails the Hessian's model (or convexity) is
/// halved before its piece is taken as failing: ten times each way. The
/// second derivatives' coefficients over a piece of width `w` stray from
/// their value at the point by about the third derivative times `w`, and
/// the budget is a quarter of the weaker eigenvalue: on the corpus's domed
/// blocks (one bicubic span several units across, touched by a face at a
/// saddle of the gap) six halvings left pieces half a unit wide, the piece
/// holding the point itself failed, and every such disc was refused
/// (`MAX_CELLS` followed). The nearer half is asked first, so that the
/// nearest failure cuts off the rest.
const DEPTH: u32 = 20;

/// How often a span that fails the sign is halved before its piece is
/// taken as failing, as deep as [`DEPTH`]: the hull of a piece at a
/// distance `r` from the point keeps the sign of
/// `f ≈ λ r² / 2` only once the piece is narrower than about `2 r` (its
/// coefficients stray from `f` by its second derivative times the width
/// squared over eight). The nearer half is asked first, so that the
/// nearest failure cuts off the rest.
const SIGN_DEPTH: u32 = DEPTH;

/// What the bound is taken of: `n · S − offset` against a plane, or the
/// sum of the squares of `S − c` along the `axes` less `r²` against a
/// cylinder or a ball, with the factor its Hessian at a critical point
/// bears to that of `f`.
enum Form {
    Linear {
        normal: Vec3,
        offset: f64,
    },
    Squares {
        center: Vec3,
        axes: Vec<Vec3>,
        r2: f64,
        factor: f64,
    },
}

/// A touch held by a bound: a rectangle of the chart's parameters about
/// the point, in which the two surfaces go through each other no deeper
/// than at the point itself and a quarter of the tolerance more (`side · f
/// ≥ min(side · f(p), 0) − cut`: [`touch_band`]), and on whose whole
/// border they are apart, on the touch's side (`side · f > 0`: [`framed`]).
/// Whatever of `f = 0` lies in it is closed in it and no deeper than
/// that: the touch's own small crossing, which the march reports as the
/// point, and any other closed crossing in the rectangle that is no
/// deeper than the band (the band follows the point's own depth: about a
/// touch a tolerance through, what goes through by a tolerance and a
/// quarter is held with it; the fifteenth review's R15-4). No seed is
/// taken there (`march.rs` › `seeds`).
///
/// **Why** (2026-12-10, the fourteenth review's R14-1). A crest 0.3
/// tolerances through a flat spline face has a disc that covers the small
/// closed curve where the two cross, but cells about the crest were taken
/// as leaves before the disc was made (larger cells look for the
/// stationary point only once enough that are not simple have piled up),
/// and a leaf is not looked at again: its edges seeded the curve, the
/// meeting was the touch and the curve, and the boolean refused the
/// sliver inside it as lying within the tolerance of a face it is not on,
/// where the same crest with its disc made first is a touch. Which of the
/// two a pair got hung on the order its cells were taken in. A leaf a
/// disc covers cannot simply be dropped where the disc stands on its
/// samples (it may have caught what the samples miss); where a bound
/// holds the touch, what the leaf would seed is the touch.
///
/// **Why the frame** (the same day, `crates/geom/tests/meet_shallow.rs` ›
/// `the_bottom_of_a_spar_meets_the_lofted_skin_it_all_but_lies_in`). The
/// band alone held too much: a spar's bottom that all but lies in a lofted
/// skin crosses it in a hairpin less than a quarter of the tolerance deep
/// over the whole face, beside touches along the skin's lowest line. Every
/// seed of the hairpin lay within the band of those touches, none was
/// taken, and the meeting came back without the curves that 0.3 traces
/// and the spar's booleans are built on. A crossing that runs on to the
/// border of the face is a curve, however shallow; only one closed in
/// beside the touch is the touch's own.
#[derive(Clone, Copy, Debug)]
pub(super) struct Held {
    u: (f64, f64),
    v: (f64, f64),
}

impl Held {
    /// Whether the place `(u, v)` of the chart lies where the touch is
    /// held: inside the frame.
    pub(super) fn holds(&self, u: f64, v: f64) -> bool {
        u > self.u.0 && u < self.u.1 && v > self.v.0 && v < self.v.1
    }
}

/// How often the rectangle of a held touch is halved in search of a frame
/// ([`framed`]): from the reach of the band, or the whole patch, down to a
/// four-thousandth of it.
const FRAMES: u32 = 12;

/// The widest rectangle about the point `s`, of those tried, that lies
/// within `reach` of it (by the chart's speeds there) and on whose whole
/// border `side` times the polynomial of `pieces` (one to a span of the
/// patch) is positive: the rectangle cut to the patch, so that its border
/// is the patch's own where it reaches that. Every piece that meets the
/// border (halved up to [`SIGN_DEPTH`] times) keeps the sign
/// ([`keeps_above`] zero). Tried: the reach itself, or the whole patch
/// where it lies within the reach, then half of it, [`FRAMES`] times.
fn framed(s: &Stationary, side: f64, reach: f64, pieces: &[Poly]) -> Option<Held> {
    let none = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut u, mut v) = (none, none);
    for piece in pieces {
        u = (u.0.min(piece.u.0), u.1.max(piece.u.1));
        v = (v.0.min(piece.v.0), v.1.max(piece.v.1));
    }
    let whole = far(s, u, v);
    if !(whole.is_finite() && whole > 0.0 && reach > 0.0 && s.lu > 0.0 && s.lv > 0.0) {
        return None;
    }
    let mut rho = reach.min(whole);
    'frame: for _ in 0..=FRAMES {
        let held = Held {
            u: ((s.u - rho / s.lu).max(u.0), (s.u + rho / s.lu).min(u.1)),
            v: ((s.v - rho / s.lv).max(v.0), (s.v + rho / s.lv).min(v.1)),
        };
        // (On the border: meeting the rectangle and not wholly inside it.)
        let meets = |a: (f64, f64), b: (f64, f64)| a.1 >= b.0 && a.0 <= b.1;
        let within = |a: (f64, f64), b: (f64, f64)| a.0 > b.0 && a.1 < b.1;
        let on_border = |p: &Poly| {
            let inside = within(p.u, held.u) && within(p.v, held.v);
            meets(p.u, held.u) && meets(p.v, held.v) && !inside
        };
        let mut todo: Vec<(Poly, u32)> = pieces.iter().map(|p| (p.clone(), 0)).collect();
        while let Some((piece, depth)) = todo.pop() {
            if !on_border(&piece) || keeps_above(&piece, side, 0.0) {
                continue;
            }
            let along_u = (piece.u.1 - piece.u.0) * s.lu >= (piece.v.1 - piece.v.0) * s.lv;
            let halves = if depth < SIGN_DEPTH {
                piece.halves(along_u)
            } else {
                None
            };
            let Some((a, b)) = halves else {
                rho *= 0.5;
                continue 'frame;
            };
            todo.push((a, depth + 1));
            todo.push((b, depth + 1));
        }
        return Some(held);
    }
    None
}

/// A polynomial on a piece of a span: its degrees and its Bernstein
/// coefficients, row-major (`(degree_v + 1)` to a row), and the piece's
/// rectangle of parameters.
#[derive(Clone)]
struct Poly {
    du: usize,
    dv: usize,
    c: Vec<f64>,
    u: (f64, f64),
    v: (f64, f64),
}

impl Poly {
    fn at(&self, i: usize, j: usize) -> Option<f64> {
        let index = i.checked_mul(self.dv.checked_add(1)?)?.checked_add(j)?;
        self.c.get(index).copied()
    }

    /// The two halves at the middle of `u` (`along_u`) or of `v`.
    fn halves(&self, along_u: bool) -> Option<(Poly, Poly)> {
        let (n, rows, step, stride) = if along_u {
            (self.du, self.dv + 1, self.dv + 1, 1)
        } else {
            (self.dv, self.du + 1, 1, self.dv + 1)
        };
        let (mut lo, mut hi) = (self.c.clone(), self.c.clone());
        for r in 0..rows {
            let base = r * stride;
            let mut w: Vec<f64> = (0..=n)
                .map(|k| self.c.get(base + k * step).copied())
                .collect::<Option<_>>()?;
            // de Casteljau at a half: the left half's coefficients are the
            // first of each round, the right half's the last.
            let mut left = Vec::with_capacity(n + 1);
            let mut right = vec![0.0; n + 1];
            for round in 0..=n {
                left.push(*w.first()?);
                *right.get_mut(n - round)? = *w.get(n - round)?;
                for k in 0..n - round {
                    let next = 0.5 * (w.get(k)? + w.get(k + 1)?);
                    *w.get_mut(k)? = next;
                }
            }
            for k in 0..=n {
                *lo.get_mut(base + k * step)? = *left.get(k)?;
                *hi.get_mut(base + k * step)? = *right.get(k)?;
            }
        }
        let (a, b) = if along_u {
            let mid = 0.5 * (self.u.0 + self.u.1);
            ((self.u.0, mid), (mid, self.u.1))
        } else {
            let mid = 0.5 * (self.v.0 + self.v.1);
            ((self.v.0, mid), (mid, self.v.1))
        };
        let half = |c: Vec<f64>, span: (f64, f64)| Poly {
            du: self.du,
            dv: self.dv,
            c,
            u: if along_u { span } else { self.u },
            v: if along_u { self.v } else { span },
        };
        Some((half(lo, a), half(hi, b)))
    }
}

impl Marcher {
    /// The widest a disc about the stationary point `s` may be, in units
    /// of length: by the bound where the chart is a polynomial spline and
    /// the field a plane (or a flat spline), a cylinder or a ball;
    /// unlimited where no bound is had (the rings alone decide, as before:
    /// owed, see the module).
    pub(super) fn disc_limit(&self, s: &Stationary, touching: bool) -> f64 {
        let c = &self.chart;
        let spans = match spans_of(&c.surface) {
            Spans::Of(spans) => spans,
            Spans::Analytic | Spans::Unknown => return f64::INFINITY,
        };
        let (form, form_cap) = match self.form(s) {
            Some((form, cap)) => (Some(form), cap),
            None => (None, f64::INFINITY),
        };
        let proven = form.filter(|_| {
            !c.periodic_u && !c.periodic_v && spans.iter().all(|sp| sp.patch.is_polynomial())
        });
        let Some(form) = proven else {
            // No bound: the rings alone (see the module: the cap that stood
            // here refused what `main` builds, three times over).
            return f64::INFINITY;
        };
        // The Hessian of `f` in the chart's parameters, of the polynomial
        // (times its factor), and its weaker eigenvalue.
        let (ha, hb, hc) = s.h;
        let factor = match &form {
            Form::Linear { .. } => 1.0,
            Form::Squares { factor, .. } => *factor,
        };
        let h = (
            factor * ha * s.lu * s.lu,
            factor * hb * s.lu * s.lv,
            factor * hc * s.lv * s.lv,
        );
        let mean = 0.5 * (h.0 + h.2);
        let spread = (0.25 * (h.0 - h.2) * (h.0 - h.2) + h.1 * h.1).sqrt();
        let budget = DISC_MODEL * (mean.abs() - spread).abs();
        if budget.is_nan() || budget <= 0.0 {
            return 0.0;
        }
        let reach = |poly: &Poly| {
            let gap = |x: f64, (lo, hi): (f64, f64)| (lo - x).max(x - hi).max(0.0);
            (gap(s.u, poly.u) * s.lu).max(gap(s.v, poly.v) * s.lv)
        };
        let far = |poly: &Poly| {
            let most = |x: f64, (lo, hi): (f64, f64)| (x - lo).abs().max((hi - x).abs());
            (most(s.u, poly.u) * s.lu).max(most(s.v, poly.v) * s.lv)
        };
        // The spans nearest the point first (`nearest_first`).
        let spans = nearest_first(&spans, s);
        let pieces: Vec<Option<Poly>> = spans.iter().map(|sp| poly_of(sp, &form)).collect();
        // The rectangle over which the Hessian's model is proven: out to
        // the nearest piece (halved up to `DEPTH` times) whose second
        // derivatives stray, and to the nearest line of knots across which
        // the gradient may jump (multiplicity of the degree or more).
        let mut hessian = self.c0_reach(s);
        for (sp, poly) in spans.iter().zip(&pieces) {
            let Some(poly) = poly else {
                let whole = Poly {
                    du: 0,
                    dv: 0,
                    c: Vec::new(),
                    u: sp.u,
                    v: sp.v,
                };
                hessian = hessian.min(reach(&whole));
                continue;
            };
            let mut todo = vec![(poly.clone(), 0_u32)];
            while let Some((piece, depth)) = todo.pop() {
                let near = reach(&piece);
                if near >= hessian {
                    continue;
                }
                if second_deviation(&piece, h).is_some_and(|d| d <= budget) {
                    continue;
                }
                if depth >= DEPTH {
                    hessian = near;
                    continue;
                }
                match piece.halves((piece.u.1 - piece.u.0) * s.lu >= (piece.v.1 - piece.v.0) * s.lv)
                {
                    Some((a, b)) => {
                        let (a, b) = if reach(&a) <= reach(&b) {
                            (b, a)
                        } else {
                            (a, b)
                        };
                        todo.push((a, depth + 1));
                        todo.push((b, depth + 1));
                    }
                    None => hessian = near,
                }
            }
        }
        // Inside that rectangle `∇f` is `H x` within less than `λ |x|`: the
        // one critical point lies within `r0 = |∇f(p)| / ((1 − DISC_MODEL)
        // λ)` of the point the search for it stopped at, which is next to
        // nothing where Newton converged; a disc not well wider than that
        // is not made.
        let (ma, sa) = (
            0.5 * (ha + hc),
            (0.25 * (ha - hc) * (ha - hc) + hb * hb).sqrt(),
        );
        let r0 = s.g.0.phypot(s.g.1) / ((1.0 - DISC_MODEL) * (ma.abs() - sa).abs());
        // About an extremum (its side the Hessian's, and the place's own
        // where that is beyond the tolerance), beyond that rectangle a
        // piece must keep the sign: `f` then has no zero there, which is
        // all the disc claims of it. (A piece that passes the Hessian's
        // test beyond a piece that fails it is not joined to the point by
        // the model: the ninth review's island.)
        let det = h.0 * h.2 - h.1 * h.1;
        let side = (det > 0.0)
            .then_some(if h.0 > 0.0 { 1.0 } else { -1.0 })
            .filter(|side: &f64| !(s.e.f.abs() > self.tol.linear && s.e.f * side < 0.0));
        let mut limit = hessian;
        if let Some(side) = side {
            // What `side · f` must keep above: zero about an extremum
            // clear of the other surface; at a touch the band of a dip
            // (`dip_band`: what goes through the other surface by less
            // than twice the tolerance beside a touch is taken with the
            // touch, as the rings took it; the touch's own crossing, which
            // reaches past the rectangle along a weak direction, would
            // otherwise cut the disc short of itself).
            let band = touching.then(|| self.dip_band());
            // The model's rectangle, or the larger one over which `f`
            // keeps above its tangent plane at the point (`convex_reach`).
            let hessian = hessian.max(self.convex_reach(s, &spans, &pieces, &form, side, band));
            let floor = floor_of(&form, band.unwrap_or(0.0), side);
            limit = f64::INFINITY;
            for poly in pieces.iter().flatten() {
                let mut todo = vec![(poly.clone(), 0_u32)];
                while let Some((piece, depth)) = todo.pop() {
                    let near = reach(&piece);
                    if near >= limit || far(&piece) < hessian {
                        continue;
                    }
                    if floor.is_some_and(|floor| keeps_above(&piece, side, floor)) {
                        continue;
                    }
                    if depth >= SIGN_DEPTH {
                        limit = near.max(hessian);
                        continue;
                    }
                    match piece
                        .halves((piece.u.1 - piece.u.0) * s.lu >= (piece.v.1 - piece.v.0) * s.lv)
                    {
                        Some((a, b)) => {
                            let (later, first) = if reach(&a) <= reach(&b) {
                                (b, a)
                            } else {
                                (a, b)
                            };
                            todo.push((later, depth + 1));
                            todo.push((first, depth + 1));
                        }
                        None => limit = near.max(hessian),
                    }
                }
            }
            // (A span whose polynomial could not be had fails.)
            for (sp, poly) in spans.iter().zip(&pieces) {
                if poly.is_none() {
                    let whole = Poly {
                        du: 0,
                        dv: 0,
                        c: Vec::new(),
                        u: sp.u,
                        v: sp.v,
                    };
                    limit = limit.min(reach(&whole).max(hessian));
                }
            }
        }
        let limit = limit.min(form_cap);
        if r0.is_nan() || 4.0 * r0 > limit {
            return 0.0;
        }
        limit
    }

    /// The band of a dip beside a touch, as what `side · f` keeps above:
    /// twice the tolerance on the far side of the other surface. Through
    /// each other by twice the tolerance or more two faces cross, and
    /// nearer than that the kernel does not tell two places apart
    /// (`docs/decisions.md`, the edge of tolerance): a dip that deep
    /// beside a touch is a crossing, which a disc may not hide, and a
    /// shallower one is taken with the touch, as the rings took it. (A
    /// touch is itself within the tolerance, so the piece that holds the
    /// point keeps the band wherever the touch lies in its own: the bound
    /// of 2026-12-08, which asked for half the tolerance from zero,
    /// failed on the RC wing's crest, 0.5 to 0.66 tolerances beyond its
    /// own touch.)
    fn dip_band(&self) -> f64 {
        -2.0 * self.tol.linear
    }

    /// How wide a disc about a touch along a curve (`march.rs` ›
    /// `one_sided`) may be for no dip of twice the tolerance or more
    /// through the other surface to lie in it ([`Marcher::dip_band`]);
    /// `None` where no bound is had.
    pub(super) fn touch_limit(&self, s: &Stationary, side: f64) -> Option<f64> {
        let (limit, _) = self.kept_above(s, side, self.dip_band())?;
        Some(limit)
    }

    /// Where a touch (about an extremum, along a curve, or too flat for
    /// its Hessian to classify: `march.rs` › `disc`, `one_sided`) is held
    /// by a bound ([`Held`]): `f` on the side `side` of zero around the
    /// point `s`. Within the reach over which `side · f` keeps above the
    /// band of the touch itself ([`touch_band`], measured from the point's
    /// own value), the widest rectangle about the point on whose whole
    /// border, the border of the patch where it reaches that, `side · f`
    /// is positive ([`framed`]). `None` where no bound is had (as
    /// [`Marcher::disc_limit`]) or no such rectangle is found: what
    /// crosses there runs on to the border, and is a curve to trace.
    pub(super) fn touch_held(&self, s: &Stationary, side: f64) -> Option<Held> {
        let band = touch_band(s.e.f * side, self.cut);
        let (reach, pieces) = self.kept_above(s, side, band)?;
        framed(s, side, reach, &pieces?)
    }

    /// How far from the point `s` `side · f` is proven to keep above
    /// `band` (not positive): out to the nearest piece (halved up to
    /// [`SIGN_DEPTH`] times) on which `side` times the polynomial may fall
    /// below it ([`floor_of`]), beyond the rectangle over which it is
    /// convex and so keeps above its tangent plane at the point
    /// ([`Marcher::convex_reach`]). With it the polynomial on every span,
    /// where each has one. `None` where no bound is had: the chart no
    /// polynomial spline or closed on itself, the field none of a plane, a
    /// flat spline, a cylinder or a ball.
    fn kept_above(&self, s: &Stationary, side: f64, band: f64) -> Option<(f64, Option<Vec<Poly>>)> {
        let c = &self.chart;
        let Spans::Of(spans) = spans_of(&c.surface) else {
            return None;
        };
        let (form, form_cap) = self.form(s)?;
        if c.periodic_u || c.periodic_v || !spans.iter().all(|sp| sp.patch.is_polynomial()) {
            return None;
        }
        let Some(floor) = floor_of(&form, band, side) else {
            return Some((0.0, None));
        };
        let spans = nearest_first(&spans, s);
        let pieces: Vec<Option<Poly>> = spans.iter().map(|sp| poly_of(sp, &form)).collect();
        let inner = self.convex_reach(s, &spans, &pieces, &form, side, Some(band));
        let mut limit = f64::INFINITY;
        for (sp, poly) in spans.iter().zip(&pieces) {
            if reach(s, sp.u, sp.v) >= limit {
                break;
            }
            let Some(poly) = poly else {
                limit = limit.min(reach(s, sp.u, sp.v).max(inner));
                continue;
            };
            let mut todo = vec![(poly.clone(), 0_u32)];
            while let Some((piece, depth)) = todo.pop() {
                let near = reach(s, piece.u, piece.v);
                if near >= limit
                    || far(s, piece.u, piece.v) < inner
                    || keeps_above(&piece, side, floor)
                {
                    continue;
                }
                if depth >= SIGN_DEPTH {
                    limit = near.max(inner);
                    continue;
                }
                match piece.halves((piece.u.1 - piece.u.0) * s.lu >= (piece.v.1 - piece.v.0) * s.lv)
                {
                    Some((a, b)) => {
                        let (later, first) = if reach(s, a.u, a.v) <= reach(s, b.u, b.v) {
                            (b, a)
                        } else {
                            (a, b)
                        };
                        todo.push((later, depth + 1));
                        todo.push((first, depth + 1));
                    }
                    None => limit = near.max(inner),
                }
            }
        }
        Some((limit.min(form_cap), pieces.into_iter().collect()))
    }

    /// What the bound is taken of, with how far the disc may reach where
    /// the form holds only so far: against a plane, a cylinder or a ball
    /// (not one far larger than the part, whose distance is taken without
    /// loss), and against a flat spline (every control point on one plane:
    /// a plane where its foot lies inside it), as far as the foot of the
    /// point lies from the flat spline's border.
    fn form(&self, s: &Stationary) -> Option<(Form, f64)> {
        match &self.field {
            Field::Plane { origin, normal } => Some((
                Form::Linear {
                    normal: *normal,
                    offset: normal.dot(*origin),
                },
                f64::INFINITY,
            )),
            Field::Cylinder { frame, radius } => {
                let (x, y, _) = frame.local(s.e.p);
                Some((
                    Form::Squares {
                        center: frame.origin(),
                        axes: vec![frame.x(), frame.y()],
                        r2: radius * radius,
                        factor: 2.0 * x.phypot(y),
                    },
                    f64::INFINITY,
                ))
            }
            Field::Sphere {
                center,
                radius,
                lossless,
                ..
            } if !*lossless => Some((
                Form::Squares {
                    center: *center,
                    axes: vec![Vec3::X, Vec3::Y, Vec3::Z],
                    r2: radius * radius,
                    factor: 2.0 * (s.e.p - *center).length(),
                },
                f64::INFINITY,
            )),
            Field::Free(projector) => {
                let (origin, normal) = flat_spline(projector.surface())?;
                let (fu, fv, _) = projector.foot(s.e.p);
                let surface = projector.surface();
                // The field's side is the spline's normal at the foot.
                let normal = if surface.normal(fu, fv)?.dot(normal) < 0.0 {
                    -normal
                } else {
                    normal
                };
                let inside = border_distance(surface, (fu, fv), surface.domain());
                Some((
                    Form::Linear {
                        normal,
                        offset: normal.dot(origin),
                    },
                    inside.max(0.0),
                ))
            }
            _ => None,
        }
    }

    /// About an extremum or a touch (`f` on the side `side` of zero around
    /// the point), how far the rectangle reaches over which `side · f`
    /// keeps above its tangent plane at the point closely enough for the
    /// disc's claim: out to the nearest piece (halved up to [`DEPTH`]
    /// times) on which `side` times the polynomial may not be convex
    /// ([`convex`]), to the nearest line of knots across which its slope
    /// may jump, and to where the tangent plane's tilt (`|∇f|`, next to
    /// nothing where the search for the point converged) could take it
    /// past what is claimed: nothing on the other side (`band` none: a
    /// minimum over the other surface, a maximum under it), or `side · f`
    /// no lower than `band` (a touch: [`touch_band`], [`Marcher::dip_band`]).
    /// Against a cylinder or a ball the polynomial is `g = ρ² − r²`, whose
    /// tilt is `2 ρ` times `f`'s, and the band is taken in `g` exactly
    /// ([`floor_of`]; `f ≥ g / r` where `g < 0`, which stood here until
    /// 2026-12-10, loses the factor two of `ρ + r` and left no room once
    /// the surfaces went through each other by more than the slack: the
    /// fourteenth review's R14-1, a rod 0.3 tolerances into a crest). The
    /// samples of a disc (`march.rs` › `disc`) still decide within this.
    fn convex_reach(
        &self,
        s: &Stationary,
        spans: &[&BezierSpan],
        pieces: &[Option<Poly>],
        form: &Form,
        side: f64,
        band: Option<f64>,
    ) -> f64 {
        let tilt = s.g.0.phypot(s.g.1) * std::f64::consts::SQRT_2;
        let fp = s.e.f * side;
        let room = match form {
            Form::Linear { .. } => (fp - band.unwrap_or(0.0)) / tilt,
            Form::Squares { r2, factor, .. } => {
                let (r, rho) = (r2.max(0.0).sqrt(), 0.5 * factor);
                if !(r > 0.0 && rho > 0.0) {
                    return 0.0;
                }
                let Some(floor) = floor_of(form, band.unwrap_or(0.0), side) else {
                    return 0.0;
                };
                (fp * (rho + r) - floor) / (2.0 * rho * tilt)
            }
        };
        if room.is_nan() || room <= 0.0 {
            return 0.0;
        }
        let mut reach_c = self.c0_reach(s).min(room);
        for (sp, poly) in spans.iter().zip(pieces) {
            if reach(s, sp.u, sp.v) >= reach_c {
                break;
            }
            let Some(poly) = poly else {
                reach_c = reach(s, sp.u, sp.v);
                continue;
            };
            let mut todo = vec![(poly.clone(), 0_u32)];
            while let Some((piece, depth)) = todo.pop() {
                let near = reach(s, piece.u, piece.v);
                if near >= reach_c || convex(&piece, side) {
                    continue;
                }
                if depth >= DEPTH {
                    reach_c = near;
                    continue;
                }
                match piece.halves((piece.u.1 - piece.u.0) * s.lu >= (piece.v.1 - piece.v.0) * s.lv)
                {
                    Some((a, b)) => {
                        let (later, first) = if reach(s, a.u, a.v) <= reach(s, b.u, b.v) {
                            (b, a)
                        } else {
                            (a, b)
                        };
                        todo.push((later, depth + 1));
                        todo.push((first, depth + 1));
                    }
                    None => reach_c = near,
                }
            }
        }
        reach_c
    }

    /// How far the nearest line of knots of the chart lies at which its
    /// derivatives may jump (a knot of multiplicity of the degree or
    /// more): the gradient of `f` is not continuous across it.
    fn c0_reach(&self, s: &Stationary) -> f64 {
        let Surface::Nurbs(n) = &self.chart.surface else {
            return f64::INFINITY;
        };
        let (p, q) = n.degrees();
        let jumps = |knots: &[f64], degree: usize, at: f64, speed: f64| {
            let (Some(&lo), Some(&hi)) = (knots.first(), knots.last()) else {
                return f64::INFINITY;
            };
            let mut nearest = f64::INFINITY;
            let mut k = 0;
            while k < knots.len() {
                let Some(&x) = knots.get(k) else { break };
                let count = knots
                    .get(k..)
                    .map_or(0, |rest| rest.iter().take_while(|y| **y == x).count());
                if x > lo && x < hi && count >= degree.max(1) {
                    nearest = nearest.min((x - at).abs() * speed);
                }
                k += count.max(1);
            }
            nearest
        };
        jumps(n.knots_u(), p, s.u, s.lu).min(jumps(n.knots_v(), q, s.v, s.lv))
    }
}

/// The Bézier spans of a surface, if it is a spline.
enum Spans {
    Analytic,
    /// A spline whose spans could not be had.
    Unknown,
    Of(Arc<Vec<BezierSpan>>),
}

fn spans_of(surface: &Surface) -> Spans {
    match surface {
        Surface::Nurbs(n) => match n.bezier_spans_shared() {
            Ok(spans) => Spans::Of(spans),
            Err(_) => Spans::Unknown,
        },
        Surface::Bezier(b) => Spans::Of(Arc::new(vec![BezierSpan {
            u: (0.0, 1.0),
            v: (0.0, 1.0),
            patch: RationalBezierPatch::from_bezier(b),
        }])),
        _ => Spans::Analytic,
    }
}

/// How far the rectangle `(u, v)` of parameters lies from the point `s`,
/// by the speeds at the point (the larger of the two gaps; zero inside).
fn reach(s: &Stationary, u: (f64, f64), v: (f64, f64)) -> f64 {
    let gap = |x: f64, (lo, hi): (f64, f64)| (lo - x).max(x - hi).max(0.0);
    (gap(s.u, u) * s.lu).max(gap(s.v, v) * s.lv)
}

/// How far the farthest corner of the rectangle `(u, v)` lies from the
/// point `s`, by the speeds at the point (the larger of the two).
fn far(s: &Stationary, u: (f64, f64), v: (f64, f64)) -> f64 {
    let most = |x: f64, (lo, hi): (f64, f64)| (x - lo).abs().max((hi - x).abs());
    (most(s.u, u) * s.lu).max(most(s.v, v) * s.lv)
}

/// The spans nearest the point first (ties in their order): a limit that
/// is a minimum is the same in any order, and a span beyond one found
/// need not be asked.
fn nearest_first<'a>(spans: &'a [BezierSpan], s: &Stationary) -> Vec<&'a BezierSpan> {
    let mut nearest: Vec<(f64, usize)> = spans
        .iter()
        .enumerate()
        .map(|(k, sp)| (reach(s, sp.u, sp.v), k))
        .collect();
    nearest.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    nearest.iter().filter_map(|(_, k)| spans.get(*k)).collect()
}

/// How far `at` lies from the border of the rectangle of parameters
/// `(u, v)` on `surface`, by its derivatives there: across a line of
/// constant `v` the step in `v` times `|S_u × S_v| / |S_u|`, and the same
/// across one of constant `u` (exact on a parallelogram, skewed or not);
/// zero where the derivatives are not had.
fn border_distance(surface: &Surface, at: (f64, f64), (u, v): ((f64, f64), (f64, f64))) -> f64 {
    let (_, su, sv) = surface.derivatives(at.0, at.1);
    let area = su.cross(sv).length();
    let (lu, lv) = (su.length(), sv.length());
    if !(area > 0.0 && lu > 0.0 && lv > 0.0) {
        return 0.0;
    }
    let across_u = (at.0 - u.0).min(u.1 - at.0) * area / lv;
    let across_v = (at.1 - v.0).min(v.1 - at.1) * area / lu;
    let d = across_u.min(across_v);
    if d.is_nan() { 0.0 } else { d.max(0.0) }
}

/// The polynomial the bound is taken of on a span ([`Form`]).
fn poly_of(sp: &BezierSpan, form: &Form) -> Option<Poly> {
    let patch = &sp.patch;
    let (p, q) = patch.degrees();
    let count = (p.checked_add(1)?).checked_mul(q.checked_add(1)?)?;
    let points: Vec<Vec3> = (0..count)
        .map(|k| patch.control_point(k))
        .collect::<Option<_>>()?;
    match form {
        Form::Linear { normal, offset } => Some(Poly {
            du: p,
            dv: q,
            c: points.iter().map(|pt| normal.dot(*pt) - offset).collect(),
            u: sp.u,
            v: sp.v,
        }),
        Form::Squares {
            center, axes, r2, ..
        } => {
            let (pp, qq) = (p.checked_mul(2)?, q.checked_mul(2)?);
            // (The squares less r²: every coefficient, the basis summing
            // to one.)
            let mut c = vec![-r2; (pp + 1).checked_mul(qq + 1)?];
            let binomial = |n: usize, k: usize| -> f64 {
                let mut b = 1.0_f64;
                for t in 0..k {
                    b = b * (n - t) as f64 / (t + 1) as f64;
                }
                b
            };
            for axis in axes {
                let a: Vec<f64> = points.iter().map(|pt| axis.dot(*pt - *center)).collect();
                // The product of two Bernstein polynomials of degree (p, q):
                // B^p_i B^p_k = C(p,i) C(p,k) / C(2p, i+k) B^2p_(i+k).
                for i in 0..=p {
                    for k in 0..=p {
                        let wu = binomial(p, i) * binomial(p, k) / binomial(pp, i + k);
                        for j in 0..=q {
                            for l in 0..=q {
                                let wv = binomial(q, j) * binomial(q, l) / binomial(qq, j + l);
                                let (Some(x), Some(y), Some(slot)) = (
                                    a.get(i * (q + 1) + j),
                                    a.get(k * (q + 1) + l),
                                    c.get_mut((i + k) * (qq + 1) + j + l),
                                ) else {
                                    return None;
                                };
                                *slot += wu * wv * x * y;
                            }
                        }
                    }
                }
            }
            Some(Poly {
                du: pp,
                dv: qq,
                c,
                u: sp.u,
                v: sp.v,
            })
        }
    }
}

/// The rounding a coefficient of `poly` carries: a few units of the
/// largest of them.
fn rounding(poly: &Poly) -> f64 {
    16.0 * f64::EPSILON * poly.c.iter().fold(0.0_f64, |m, x| m.max(x.abs()))
}

/// Whether every coefficient of the piece, times `side`, lies above
/// `floor` beyond its rounding: `side` times the polynomial keeps above
/// `floor` over the piece (its sign, where `floor` is zero).
fn keeps_above(poly: &Poly, side: f64, floor: f64) -> bool {
    let margin = rounding(poly);
    !poly.c.is_empty() && poly.c.iter().all(|x| x * side - floor > margin)
}

/// The band of a touch itself, as what `side · f` keeps above where the
/// touch is held ([`Held`]): the point's own value where the surfaces go
/// through each other there, less the slack, a quarter of the tolerance
/// (measured from the point, not from zero). `fp` is `side · f(p)`.
fn touch_band(fp: f64, slack: f64) -> f64 {
    fp.min(0.0) - slack
}

/// What `side` times the polynomial of `form` keeps above wherever
/// `side · f` keeps above `band` (not positive). Against a plane the
/// polynomial is `f`, and the floor is the band. Against a cylinder or a
/// ball it is `g = ρ² − r² = f (2 r + f)`, which grows with `f` past
/// `−r`: `side · f ≥ l` exactly where `side · g ≥ l (2 r + side · l)`
/// (`ρ ≥ r + l` outside, `ρ ≤ r − l` inside), and `None` where the band
/// reaches the axis or the centre (a radius within the tolerance: no
/// floor is had).
fn floor_of(form: &Form, band: f64, side: f64) -> Option<f64> {
    match form {
        Form::Linear { .. } => band.is_finite().then_some(band),
        Form::Squares { r2, .. } => {
            let r = r2.max(0.0).sqrt();
            let floor = band * (2.0 * r + side * band);
            (r + band > 0.0 && floor.is_finite()).then_some(floor)
        }
    }
}

/// Whether `side` times `poly` is convex over its piece: the Bernstein
/// coefficients of its second derivatives bound the entries of its
/// Hessian, `a ≥ a_lo`, `c ≥ c_lo`, `|b| ≤ b_hi`, and with `a_lo` and
/// `c_lo` not negative and `a_lo c_lo ≥ b_hi²` every such matrix is
/// positive semidefinite (each within the rounding of a difference of the
/// coefficients). `false` where the piece has no width or a coefficient is
/// not finite.
fn convex(poly: &Poly, side: f64) -> bool {
    let (p, q) = (poly.du, poly.dv);
    let (du, dv) = (poly.u.1 - poly.u.0, poly.v.1 - poly.v.0);
    if du.is_nan() || dv.is_nan() || du <= 0.0 || dv <= 0.0 {
        return false;
    }
    let (pf, qf) = (p as f64, q as f64);
    let ulp = rounding(poly);
    let at = |i: usize, j: usize| poly.at(i, j).unwrap_or(f64::NAN);
    let mut a_lo = f64::INFINITY;
    if p >= 2 {
        for i in 0..=p - 2 {
            for j in 0..=q {
                let d = at(i + 2, j) - 2.0 * at(i + 1, j) + at(i, j);
                a_lo = a_lo.min(side * pf * (pf - 1.0) * d / (du * du));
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
                c_lo = c_lo.min(side * qf * (qf - 1.0) * d / (dv * dv));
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
                b_hi = b_hi.max((pf * qf * d / (du * dv)).abs());
            }
        }
    }
    let a = a_lo + 4.0 * pf * pf * ulp / (du * du);
    let c = c_lo + 4.0 * qf * qf * ulp / (dv * dv);
    let b = (b_hi - 4.0 * pf * qf * ulp / (du * dv)).max(0.0);
    a.is_finite() && c.is_finite() && b.is_finite() && a >= 0.0 && c >= 0.0 && a * c >= b * b
}

/// A bound on how far the second derivatives of `poly` over its piece
/// stray from `h` (in the surface's parameters): the norm, by its entries,
/// of the largest difference of each one's Bernstein coefficients from the
/// entry of `h`, with an allowance for their rounding. `None` where the
/// piece has no width or a coefficient is not finite.
fn second_deviation(poly: &Poly, h: (f64, f64, f64)) -> Option<f64> {
    let (p, q) = (poly.du, poly.dv);
    let (du, dv) = (poly.u.1 - poly.u.0, poly.v.1 - poly.v.0);
    if du.is_nan() || dv.is_nan() || du <= 0.0 || dv <= 0.0 {
        return None;
    }
    let (pf, qf) = (p as f64, q as f64);
    let ulp = rounding(poly);
    let mut uu = 0.0_f64;
    if p >= 2 {
        for i in 0..=p - 2 {
            for j in 0..=q {
                let d = poly.at(i + 2, j)? - 2.0 * poly.at(i + 1, j)? + poly.at(i, j)?;
                uu = uu.max((pf * (pf - 1.0) * d / (du * du) - h.0).abs());
            }
        }
    } else {
        uu = h.0.abs();
    }
    let mut uv = 0.0_f64;
    if p >= 1 && q >= 1 {
        for i in 0..p {
            for j in 0..q {
                let d = poly.at(i + 1, j + 1)? - poly.at(i + 1, j)? - poly.at(i, j + 1)?
                    + poly.at(i, j)?;
                uv = uv.max((pf * qf * d / (du * dv) - h.1).abs());
            }
        }
    } else {
        uv = h.1.abs();
    }
    let mut vv = 0.0_f64;
    if q >= 2 {
        for i in 0..=p {
            for j in 0..=q - 2 {
                let d = poly.at(i, j + 2)? - 2.0 * poly.at(i, j + 1)? + poly.at(i, j)?;
                vv = vv.max((qf * (qf - 1.0) * d / (dv * dv) - h.2).abs());
            }
        }
    } else {
        vv = h.2.abs();
    }
    // (A difference of coefficients is rounded at a few of their units,
    // scaled as the derivative is.)
    uu += 4.0 * pf * pf * ulp / (du * du);
    uv += 4.0 * pf * qf * ulp / (du * dv);
    vv += 4.0 * qf * qf * ulp / (dv * dv);
    let norm = (uu * uu + 2.0 * uv * uv + vv * vv).sqrt();
    norm.is_finite().then_some(norm)
}
