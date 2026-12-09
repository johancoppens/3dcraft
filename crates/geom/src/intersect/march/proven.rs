//! How wide a disc about a stationary point of `f` may be
//! ([`Marcher::disc`]): no wider than a bound proves the second-order model
//! holds over it, where one is had, and otherwise no wider than the piece
//! of the walked surface the point lies in.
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
//! **The cap** (a rational spline face; a cone, a torus or another spline
//! as the other surface; a ball far larger than the part, whose distance
//! is taken without loss and whose `ρ²` would not be: no meaning is lost
//! by its form, but its coefficients would be rounded at the size of its
//! centre): the disc no nearer the edge of the span the point lies in than
//! the point is, by the speeds there, nor nearer the edge of the span of a
//! spline field its foot lies in. This is no proof. It holds the disc to
//! the pieces the faces are made of, which a feature of a spline is no
//! smaller than in its own parameters; what lies between the rings within
//! one span is still unseen (owed: `docs/design/booleans.md` › *A closed
//! curve inside a disc*). A flat face stored as a spline is not walked
//! against one that bends (`meet.rs` › `numeric`), and against it the bound
//! is the plane's, as far as the foot of the point lies inside it.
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
//! which is all the disc claims of them. Beyond the rectangle the sign is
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
//! it) or within the slack of the point's own value (a touch). The model
//! asks the second derivatives to stay within a quarter of the weaker
//! eigenvalue, which a dome whose curvature changes across its one span
//! leaves at a small rectangle about a flat top; the corpus's tangent
//! pairs (a flat face, a cylinder or a dome on a domed roof's top) needed
//! more than that rectangle to stay within the march's cells.
//!
//! **A touch along a curve** (`one_sided`, where the Hessian is flat):
//! that disc claims only that `f` keeps to one side within the slack (a
//! quarter of the tolerance) inside it. It is held, beyond the rectangle
//! where `side · f` is convex, to the nearest piece on which a coefficient
//! passes the slack to the other side ([`Marcher::one_sided_limit`];
//! against a cylinder or a ball `g` within the slack times the radius,
//! since `f = g / (ρ + r)`; the ninth review's trough, R9-5); where no
//! bound is had, its rings alone decide, as before (owed: the cap of a
//! span is no use along a curve whose points lie on knot lines as readily
//! as between them). **A tacnode** (`tacnode.rs`) makes the smallest disc
//! that parts its arms, as before: its model (the arms, across which `f`
//! changes sign) no polynomial bound here reaches, and the cap of its span
//! changed what two random designs answered where a fillet lies tangent
//! along a face (owed).
//!
//! **The band, not the slack.** The bound of a touch along a curve holds
//! `f` within half the tolerance of the side it keeps, not within the
//! rings' quarter: two faces that pass through each other by less than
//! half the tolerance are a touch to the kernel (from half to twice it,
//! the edge of tolerance), and a plane that rises off a lofted skin's
//! ruling at a sine of 3e-6 (the wing's spar on its skin) lies within that
//! along the whole ruling while it leaves the quarter a third of the way
//! along it, where the disc, cut there, was refused as a touch along a
//! curve.

use super::{DISC_MODEL, Marcher, Stationary};
use crate::intersect::field::{Field, flat_spline};
use crate::{BezierSpan, RationalBezierPatch, Surface};
use craft3d_math::{Portable, Vec3};
use std::sync::Arc;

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

/// How often a span that fails the sign (or the side within the slack) is
/// halved before its piece is taken as failing, as deep as [`DEPTH`]: the
/// hull of a piece at a distance `r` from the point keeps the sign of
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
    /// the field a plane (or a flat spline), a cylinder or a ball; by the
    /// span the point lies in, of the chart and of a spline field, where no
    /// bound is had; unlimited between analytic surfaces (no feature of
    /// them is smaller than they are). Zero where no span can be had.
    pub(super) fn disc_limit(&self, s: &Stationary, touching: bool) -> f64 {
        let c = &self.chart;
        let field_cap = self.field_cap(s);
        let spans = match spans_of(&c.surface) {
            Spans::Of(spans) => spans,
            Spans::Unknown => return 0.0,
            Spans::Analytic if touching || self.pinched() => return f64::INFINITY,
            Spans::Analytic => return field_cap,
        };
        let (form, form_cap) = match self.form(s) {
            Some((form, cap)) => (Some(form), cap),
            None => (None, f64::INFINITY),
        };
        let proven = form.filter(|_| {
            !c.periodic_u && !c.periodic_v && spans.iter().all(|sp| sp.patch.is_polynomial())
        });
        let Some(form) = proven else {
            // The cap: the distance to the edge of the span the point lies
            // in, of the chart and of a spline field; none at a touch (the
            // point within the tolerance of the other face: there `main`'s
            // disc settles the cells about it, and the cap's left them to
            // run out: weighted bowls touching a plate or a rod, the twelfth
            // review's R12-1), nor where either pinches to a pole
            // (`pinched`).
            if touching || self.pinched() {
                return form_cap;
            }
            return own_cap(&spans, s).min(field_cap).min(form_cap);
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
            // The model's rectangle, or the larger one over which `f`
            // keeps above its tangent plane at the point (`convex_reach`).
            let hessian = hessian.max(self.convex_reach(s, &spans, &pieces, &form, side, touching));
            limit = f64::INFINITY;
            for poly in pieces.iter().flatten() {
                let mut todo = vec![(poly.clone(), 0_u32)];
                while let Some((piece, depth)) = todo.pop() {
                    let near = reach(&piece);
                    if near >= limit || far(&piece) < hessian {
                        continue;
                    }
                    if keeps_sign(&piece, side) {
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

    /// The widest a disc of a touch that keeps to one side (`one_sided`)
    /// may be, in units of length: out to the nearest piece of a span
    /// (halved up to [`SIGN_DEPTH`] times) on which `f` may pass `slack` to the
    /// other side than `side`, where the chart is a polynomial spline and
    /// the field a plane, a flat spline, a cylinder or a ball (its
    /// coefficients bound it: `f = n · S − n · o` is the polynomial;
    /// against a cylinder or a ball `g = ρ² − r²` beyond `slack r` keeps
    /// `f = g / (ρ + r)` beyond `slack`). The disc claims no more than that
    /// `f` keeps to that side within `slack` in it, which is what the bound
    /// proves. Elsewhere unlimited: the rings decide, as before (owed). The
    /// cap of the span the point lies in is no use along a touch, whose
    /// points are found anywhere along its curve, on a line of knots as
    /// readily as between: a ring or a wall of revolution (rational, its
    /// quarter arcs joined at double knots) touching along a circle was
    /// refused with it (`meet_plateau.rs` ›
    /// `a_band_within_the_tolerance_hides_no_crossing_beside_it`).
    pub(super) fn one_sided_limit(&self, s: &Stationary, side: f64, slack: f64) -> f64 {
        let c = &self.chart;
        let spans = match spans_of(&c.surface) {
            Spans::Of(spans) => spans,
            Spans::Analytic | Spans::Unknown => return f64::INFINITY,
        };
        let Some((form, form_cap)) = self.form(s) else {
            return f64::INFINITY;
        };
        if c.periodic_u || c.periodic_v || !spans.iter().all(|sp| sp.patch.is_polynomial()) {
            return f64::INFINITY;
        }
        // (Within half the tolerance: a touch to the kernel; see the module.)
        let slack = slack.max(0.5 * self.tol.linear);
        let threshold = match &form {
            Form::Linear { .. } => slack,
            Form::Squares { r2, .. } => slack * r2.max(0.0).sqrt(),
        };
        let spans = nearest_first(&spans, s);
        let pieces: Vec<Option<Poly>> = spans.iter().map(|sp| poly_of(sp, &form)).collect();
        // Over the rectangle where `side · f` is convex it keeps above its
        // tangent plane at the point, within the slack (`convex_reach`);
        // beyond it every piece keeps the side within the slack.
        let model = self.convex_reach(s, &spans, &pieces, &form, side, true);
        let mut limit = f64::INFINITY;
        for (sp, poly) in spans.iter().zip(&pieces) {
            if reach(s, sp.u, sp.v) >= limit {
                break;
            }
            let Some(poly) = poly else {
                limit = limit.min(reach(s, sp.u, sp.v).max(model));
                continue;
            };
            let mut todo = vec![(poly.clone(), 0_u32)];
            while let Some((piece, depth)) = todo.pop() {
                let near = reach(s, piece.u, piece.v);
                if near >= limit
                    || far(s, piece.u, piece.v) < model
                    || keeps_side(&piece, side, threshold)
                {
                    continue;
                }
                if depth >= SIGN_DEPTH {
                    limit = near.max(model);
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
                    None => limit = near.max(model),
                }
            }
        }
        limit.min(form_cap).min(self.field_cap(s))
    }

    /// About an extremum or a touch (`f` on the side `side` of zero around
    /// the point), how far the rectangle reaches over which `side · f`
    /// keeps above its tangent plane at the point closely enough for the
    /// disc's claim: out to the nearest piece (halved up to [`DEPTH`]
    /// times) on which `side` times the polynomial may not be convex
    /// ([`convex`]), to the nearest line of knots across which its slope
    /// may jump, and to where the tangent plane's tilt (`|∇f|`, next to
    /// nothing where the search for the point converged) could take it
    /// past what is claimed: nothing on the other side (`touching` false:
    /// a minimum over the other surface, a maximum under it), or no more
    /// than the slack beyond the point's own value (a touch: a crossing by
    /// less than the slack is a touch to a boolean anyway). Against a
    /// cylinder or a ball the polynomial is `g = ρ² − r²`, whose tilt is
    /// `2 ρ` times `f`'s, and where `g < 0`, `f = g / (ρ + r) ≥ g / r`. The
    /// samples of a disc (`march.rs` › `disc`) still decide within this.
    fn convex_reach(
        &self,
        s: &Stationary,
        spans: &[&BezierSpan],
        pieces: &[Option<Poly>],
        form: &Form,
        side: f64,
        touching: bool,
    ) -> f64 {
        let tilt = s.g.0.phypot(s.g.1) * std::f64::consts::SQRT_2;
        let fp = s.e.f * side;
        let room = match form {
            Form::Linear { .. } => {
                let room = if touching { fp.max(0.0) + self.cut } else { fp };
                room / tilt
            }
            Form::Squares { r2, factor, .. } => {
                let (r, rho) = (r2.max(0.0).sqrt(), 0.5 * factor);
                if !(r > 0.0 && rho > 0.0) {
                    return 0.0;
                }
                let gp = fp * (rho + r);
                let room = if touching {
                    gp - (fp.min(0.0) - self.cut) * r
                } else {
                    gp
                };
                room / (2.0 * rho * tilt)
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

    /// Whether the chart or a spline field pinches to a pole (a border
    /// that is one point: a face revolved from a curve that reaches the
    /// axis). The cap is not taken there: near a pole the span the point
    /// lies in narrows to nothing, and its cap held the discs of revolve's
    /// horn sectors (two arcs touching the axis, half a turn, joined with
    /// themselves tilted) so small that unions `main` builds at 3° to 6°
    /// were refused as tangent over too large an area after some 400
    /// million units, and the one at 10° cost a third more; the disc there
    /// is `main`'s, its rings alone (owed, as the cap itself is).
    fn pinched(&self) -> bool {
        !crate::pole::poles(&self.chart.surface).is_empty()
            || matches!(&self.field, Field::Free(p) if !crate::pole::poles(p.surface()).is_empty())
    }

    /// The cap a spline field sets (the distance from the foot of the point
    /// to the edge of its span there, by its speeds), where it is no flat
    /// spline; unlimited for any other field.
    fn field_cap(&self, s: &Stationary) -> f64 {
        let Field::Free(projector) = &self.field else {
            return f64::INFINITY;
        };
        let surface = projector.surface();
        if flat_spline(surface).is_some() {
            return f64::INFINITY;
        }
        let spans = match spans_of(surface) {
            Spans::Of(spans) => spans,
            Spans::Unknown => return 0.0,
            Spans::Analytic => return f64::INFINITY,
        };
        let (fu, fv, _) = projector.foot(s.e.p);
        spans
            .iter()
            .find(|sp| sp.u.0 <= fu && fu <= sp.u.1 && sp.v.0 <= fv && fv <= sp.v.1)
            .map_or(0.0, |sp| border_distance(surface, (fu, fv), (sp.u, sp.v)))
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

/// The distance from the point `s` to the edge of the span it lies in, by
/// the speeds there; zero where it lies in none.
fn own_cap(spans: &[BezierSpan], s: &Stationary) -> f64 {
    spans
        .iter()
        .find(|sp| sp.u.0 <= s.u && s.u <= sp.u.1 && sp.v.0 <= s.v && s.v <= sp.v.1)
        .map_or(0.0, |sp| {
            ((s.u - sp.u.0).min(sp.u.1 - s.u) * s.lu).min((s.v - sp.v.0).min(sp.v.1 - s.v) * s.lv)
        })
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

/// Whether every coefficient of the piece has the sign `side` beyond its
/// rounding: the polynomial keeps that sign over the piece.
fn keeps_sign(poly: &Poly, side: f64) -> bool {
    let margin = rounding(poly);
    !poly.c.is_empty() && poly.c.iter().all(|x| x * side > margin)
}

/// Whether no coefficient of the piece lies past `threshold` on the other
/// side than `side`, beyond its rounding: the polynomial keeps to that
/// side within `threshold` over the piece.
fn keeps_side(poly: &Poly, side: f64, threshold: f64) -> bool {
    let margin = rounding(poly);
    !poly.c.is_empty() && poly.c.iter().all(|x| x * side + threshold > margin)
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
