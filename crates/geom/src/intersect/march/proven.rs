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
//! 5 to 100 tolerances clear of a plane with such a dip through it, every
//! boolean wrong with its checks clean; `crates/kernel/tests/
//! boolean_dip_plate.rs`).
//!
//! **The bound** (a polynomial spline face walked against a plane): there
//! `f = n · (S − o)` is, on each Bézier span of the face, a polynomial in
//! the span's parameters whose Bernstein coefficients are `n · P` of its
//! control points, and so are its second derivatives, by differences of
//! them. Over a span their coefficients bound them (a Bézier patch lies in
//! the hull of its coefficients). Where the second derivatives `D²f` of
//! every span the disc's rectangle of parameters meets lie within
//! [`DISC_MODEL`] times the weaker eigenvalue `λ` of the Hessian `H` at the
//! point (the norm of `D²f − H` by its entries), `∇f(x) = ∫ D²f(t x) x dt`
//! differs from `H x` by less than `λ |x| ≤ |H x|`: `f` has no other
//! critical point in the disc, and where it is a minimum over the other
//! surface (or a maximum under it), `f` keeps its sign over the disc. The
//! disc is cut back to the nearest span that fails, measured as the disc
//! measures (the chart's speeds at the point).
//!
//! **The cap** (a rational spline face, or another surface than a plane:
//! `f` is then no polynomial in the face's parameters): the disc no wider
//! than the span the point lies in, by the speeds there. This is no proof.
//! It holds the disc to the pieces the face is made of, which a feature of
//! a spline is no smaller than in its own parameters; what a span can hold
//! between the rings is still unseen. A bound there (on the third
//! derivatives of the distance to a cylinder, a sphere, another spline) is
//! owed: `docs/design/booleans.md` › *A closed curve inside a disc*.

use super::{DISC_MODEL, Marcher, Stationary};
use crate::intersect::field::Field;
use crate::{BezierSpan, RationalBezierPatch, Surface};
use craft3d_math::Vec3;
use std::sync::Arc;

impl Marcher {
    /// The widest a disc about the stationary point `s` may be, in units
    /// of length: by the bound where the chart is a polynomial spline and
    /// the field a plane, by the span the point lies in for any other
    /// spline, and unlimited on an analytic surface (no feature of it is
    /// smaller than it). Zero where no span can be had.
    pub(super) fn disc_limit(&self, s: &Stationary) -> f64 {
        let c = &self.chart;
        let spans: Arc<Vec<BezierSpan>> = match &c.surface {
            Surface::Nurbs(n) => match n.bezier_spans_shared() {
                Ok(spans) => spans,
                Err(_) => return 0.0,
            },
            Surface::Bezier(b) => Arc::new(vec![BezierSpan {
                u: (0.0, 1.0),
                v: (0.0, 1.0),
                patch: RationalBezierPatch::from_bezier(b),
            }]),
            _ => return f64::INFINITY,
        };
        let normal = match &self.field {
            Field::Plane { normal, .. } => Some(*normal),
            _ => None,
        };
        let proven = normal.filter(|_| {
            !c.periodic_u && !c.periodic_v && spans.iter().all(|sp| sp.patch.is_polynomial())
        });
        let Some(normal) = proven else {
            // The cap: the span the point lies in.
            return spans
                .iter()
                .find(|sp| sp.u.0 <= s.u && s.u <= sp.u.1 && sp.v.0 <= s.v && s.v <= sp.v.1)
                .map_or(0.0, |sp| {
                    ((sp.u.1 - sp.u.0) * s.lu).min((sp.v.1 - sp.v.0) * s.lv)
                });
        };
        // The Hessian in the chart's parameters, and its weaker eigenvalue.
        let (ha, hb, hc) = s.h;
        let h = (ha * s.lu * s.lu, hb * s.lu * s.lv, hc * s.lv * s.lv);
        let mean = 0.5 * (h.0 + h.2);
        let spread = (0.25 * (h.0 - h.2) * (h.0 - h.2) + h.1 * h.1).sqrt();
        let budget = DISC_MODEL * (mean.abs() - spread).abs();
        if budget.is_nan() || budget <= 0.0 {
            return 0.0;
        }
        let gap = |x: f64, (lo, hi): (f64, f64)| (lo - x).max(x - hi).max(0.0);
        let mut limit = f64::INFINITY;
        for sp in spans.iter() {
            let reach = (gap(s.u, sp.u) * s.lu).max(gap(s.v, sp.v) * s.lv);
            if reach >= limit {
                continue;
            }
            let holds = second_deviation(sp, normal, h).is_some_and(|d| d <= budget);
            if !holds {
                limit = reach;
            }
        }
        limit
    }
}

/// A bound on how far the second derivatives of `n · S` over the span
/// stray from `h` (in the surface's parameters): the norm, by its entries,
/// of the largest difference of each one's Bernstein coefficients from the
/// entry of `h`. `None` where the span has no width or a coefficient is
/// not finite.
fn second_deviation(sp: &BezierSpan, n: Vec3, h: (f64, f64, f64)) -> Option<f64> {
    let (p, q) = sp.patch.degrees();
    let (du, dv) = (sp.u.1 - sp.u.0, sp.v.1 - sp.v.0);
    if du.is_nan() || dv.is_nan() || du <= 0.0 || dv <= 0.0 {
        return None;
    }
    let value = |i: usize, j: usize| -> Option<f64> {
        let index = i.checked_mul(q.checked_add(1)?)?.checked_add(j)?;
        sp.patch.control_point(index).map(|pt| n.dot(pt))
    };
    let (pf, qf) = (p as f64, q as f64);
    let mut uu = 0.0_f64;
    if p >= 2 {
        for i in 0..=p - 2 {
            for j in 0..=q {
                let d = value(i + 2, j)? - 2.0 * value(i + 1, j)? + value(i, j)?;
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
                let d = value(i + 1, j + 1)? - value(i + 1, j)? - value(i, j + 1)? + value(i, j)?;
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
                let d = value(i, j + 2)? - 2.0 * value(i, j + 1)? + value(i, j)?;
                vv = vv.max((qf * (qf - 1.0) * d / (dv * dv) - h.2).abs());
            }
        }
    } else {
        vv = h.2.abs();
    }
    let norm = (uu * uu + 2.0 * uv * uv + vv * vv).sqrt();
    norm.is_finite().then_some(norm)
}
