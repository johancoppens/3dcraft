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
//! is taken without loss and whose `ρ²` would not be): the disc no wider
//! than the span the point lies in, by the speeds there. This is no proof.
//! It holds the disc to the pieces the face is made of, which a feature of
//! a spline is no smaller than in its own parameters; what lies between the
//! rings within one span is still unseen (owed: `docs/design/booleans.md` ›
//! *A closed curve inside a disc*).

use super::{DISC_MODEL, Marcher, Stationary};
use crate::intersect::field::Field;
use crate::{BezierSpan, RationalBezierPatch, Surface};
use craft3d_math::{Portable, Vec3};
use std::sync::Arc;

/// What the bound is taken of: `n · (S − o)` against a plane, or the sum of
/// the squares of `S − c` along the `axes` against a cylinder or a ball,
/// with the factor its Hessian at a critical point bears to that of `f`.
enum Form {
    Linear(Vec3),
    Squares {
        center: Vec3,
        axes: Vec<Vec3>,
        factor: f64,
    },
}

/// A polynomial on a span: its degrees and its Bernstein coefficients,
/// row-major (`(degree_v + 1)` to a row).
struct Poly {
    du: usize,
    dv: usize,
    c: Vec<f64>,
}

impl Poly {
    fn at(&self, i: usize, j: usize) -> Option<f64> {
        let index = i.checked_mul(self.dv.checked_add(1)?)?.checked_add(j)?;
        self.c.get(index).copied()
    }
}

impl Marcher {
    /// The widest a disc about the stationary point `s` may be, in units
    /// of length: by the bound where the chart is a polynomial spline and
    /// the field a plane, a cylinder or a ball, by the span the point lies
    /// in for any other spline, and unlimited on an analytic surface (no
    /// feature of it is smaller than it). Zero where no span can be had.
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
        let form = match &self.field {
            Field::Plane { normal, .. } => Some(Form::Linear(*normal)),
            Field::Cylinder { frame, .. } => {
                let (x, y, _) = frame.local(s.e.p);
                Some(Form::Squares {
                    center: frame.origin(),
                    axes: vec![frame.x(), frame.y()],
                    factor: 2.0 * x.phypot(y),
                })
            }
            Field::Sphere {
                center, lossless, ..
            } if !*lossless => Some(Form::Squares {
                center: *center,
                axes: vec![Vec3::X, Vec3::Y, Vec3::Z],
                factor: 2.0 * (s.e.p - *center).length(),
            }),
            _ => None,
        };
        let proven = form.filter(|_| {
            !c.periodic_u && !c.periodic_v && spans.iter().all(|sp| sp.patch.is_polynomial())
        });
        let Some(form) = proven else {
            // The cap: the span the point lies in.
            return spans
                .iter()
                .find(|sp| sp.u.0 <= s.u && s.u <= sp.u.1 && sp.v.0 <= s.v && s.v <= sp.v.1)
                .map_or(0.0, |sp| {
                    ((sp.u.1 - sp.u.0) * s.lu).min((sp.v.1 - sp.v.0) * s.lv)
                });
        };
        // The Hessian of `f` in the chart's parameters, of the polynomial
        // (times its factor), and its weaker eigenvalue.
        let (ha, hb, hc) = s.h;
        let factor = match &form {
            Form::Linear(_) => 1.0,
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
        let gap = |x: f64, (lo, hi): (f64, f64)| (lo - x).max(x - hi).max(0.0);
        let mut limit = f64::INFINITY;
        for sp in spans.iter() {
            let reach = (gap(s.u, sp.u) * s.lu).max(gap(s.v, sp.v) * s.lv);
            if reach >= limit {
                continue;
            }
            let holds = poly_of(&sp.patch, &form)
                .and_then(|poly| second_deviation(&poly, sp, h))
                .is_some_and(|d| d <= budget);
            if !holds {
                limit = reach;
            }
        }
        limit
    }
}

/// The polynomial the bound is taken of on a span ([`Form`]).
fn poly_of(patch: &RationalBezierPatch, form: &Form) -> Option<Poly> {
    let (p, q) = patch.degrees();
    let count = (p.checked_add(1)?).checked_mul(q.checked_add(1)?)?;
    let points: Vec<Vec3> = (0..count)
        .map(|k| patch.control_point(k))
        .collect::<Option<_>>()?;
    match form {
        Form::Linear(n) => Some(Poly {
            du: p,
            dv: q,
            c: points.iter().map(|pt| n.dot(*pt)).collect(),
        }),
        Form::Squares { center, axes, .. } => {
            let (pp, qq) = (p.checked_mul(2)?, q.checked_mul(2)?);
            let mut c = vec![0.0; (pp + 1).checked_mul(qq + 1)?];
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
                // a_ij a_kl B^p_i B^p_k B^q_j B^q_l, with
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
            Some(Poly { du: pp, dv: qq, c })
        }
    }
}

/// A bound on how far the second derivatives of `poly` over the span
/// stray from `h` (in the surface's parameters): the norm, by its entries,
/// of the largest difference of each one's Bernstein coefficients from the
/// entry of `h`, with an allowance for their rounding (a difference of
/// coefficients is rounded at a few units of the largest of them). `None`
/// where the span has no width or a coefficient is not finite.
fn second_deviation(poly: &Poly, sp: &BezierSpan, h: (f64, f64, f64)) -> Option<f64> {
    let (p, q) = (poly.du, poly.dv);
    let (du, dv) = (sp.u.1 - sp.u.0, sp.v.1 - sp.v.0);
    if du.is_nan() || dv.is_nan() || du <= 0.0 || dv <= 0.0 {
        return None;
    }
    let (pf, qf) = (p as f64, q as f64);
    let largest = poly.c.iter().fold(0.0_f64, |m, x| m.max(x.abs()));
    let ulp = 16.0 * f64::EPSILON * largest;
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
    // (The rounding of a coefficient's difference, scaled as the
    // derivative is.)
    uu += pf * pf * ulp / (du * du);
    uv += pf * qf * ulp / (du * dv);
    vv += qf * qf * ulp / (dv * dv);
    let norm = (uu * uu + 2.0 * uv * uv + vv * vv).sqrt();
    norm.is_finite().then_some(norm)
}
