//! A spline face's control net read as copies of one profile, and a
//! spline extrusion told by its definition.
//!
//! **The reader** ([`Net`]). A face on a B-spline surface
//! (`Surface::Nurbs`, or a Bézier patch, `Surface::Bezier`, read as the
//! net it is: one span each way, every weight one, [`spline`]) read as
//! rows, each a copy of one profile: the control point and the weight `i`
//! along the profile in row `j`, with the profile along u (the rows along
//! v) or along v. The rows of an extrusion are its profile moved along one
//! vector ([`extrusion`]), those of a surface of revolution its meridian
//! turned about the axis ([`super::turned`]). Either is told by its net's
//! points and by its weights in product form, `w_ij = α_i β_j` (the
//! profile's weights times the row's), each weight held to
//! `w_i0 · w_kj / w_k0` (`k` a point of the profile the caller chooses)
//! within a relative [`WEIGHTS`].
//!
//! **An extrusion.** A net along one direction of whose rows (any degree,
//! any number of them, any knots) every column lies on one line along one
//! common vector `d`, at the same parameters for every column:
//! `P_ij = P_i0 + s_j d`, with weights `α_i β_j`. Then, with `N_i` and
//! `M_j` the B-spline bases along the profile and along the rows,
//!
//! `S(u, v) = Σ N_i M_j α_i β_j (P_i0 + s_j d) / Σ N_i M_j α_i β_j = C(u) + f(v) d`,
//!
//! `C` the profile (the first row's points with the weights `α_i β_0`) and
//! `f(v) = Σ M_j β_j s_j / Σ M_j β_j` a rational function of one variable:
//! every point of the surface lies on the line along `d` through the
//! profile's point of the same `u`. A sketch's wall extruded (two rows of
//! degree one, the second the first moved, the same weights) is
//! `s = (0, 1)` with `β` equal; three rows of degree two, or of degree one
//! with an inner knot, the same wall drawn over again, are `s = (0, ½, 1)`.
//! The `s_j` do not turn back along the rows (from 0 at the first row to 1
//! at the farthest): a net whose parameters turn back folds the surface
//! onto itself along `d` (its normal vanishes where `f` turns, a row's edge
//! lies inside its own points), which no valid face has, so it is not read
//! as one; sorted `s_j` give a monotone `f` (a B-spline function's
//! coefficients bound its turns: variation diminishing).
//!
//! One parameter per row is asked of every column: enough for the form
//! (and what lets `carried` hold the foot's place on the face for the whole
//! trace, below), but not needed for the surface to be an extrusion. A net
//! whose columns run along their lines at other parameters, each from the
//! first row to the last without turning back, is the same point set
//! `C(u) + [0, 1] d`, and is not read as one (owed).

use craft3d_geom::{NurbsCurve, NurbsSurface, Surface};
use craft3d_math::Vec3;
use std::borrow::Cow;

/// The weights are held to the product form within this relative part.
const WEIGHTS: f64 = 1e-12;

/// An extrusion's control points are held to their lines within this part
/// of the tolerance.
const SHARE: f64 = 1e-3;

/// `surface` as a B-spline net: a NURBS face's own, a Bézier face's as the
/// one span it is (every weight one); `None` for any other kind.
pub(super) fn spline(surface: &Surface) -> Option<Cow<'_, NurbsSurface>> {
    match surface {
        Surface::Nurbs(nurbs) => Some(Cow::Borrowed(nurbs)),
        Surface::Bezier(patch) => NurbsSurface::from_bezier(patch).ok().map(Cow::Owned),
        Surface::Plane(_)
        | Surface::Cylinder(_)
        | Surface::Cone(_)
        | Surface::Sphere(_)
        | Surface::Torus(_) => None,
    }
}

/// A B-spline net read as rows, each a copy of one profile (see the module
/// documentation).
#[derive(Clone, Copy)]
pub(super) struct Net<'a> {
    nurbs: &'a NurbsSurface,
    /// Whether the profile runs along u (the rows along v).
    profile_u: bool,
}

impl<'a> Net<'a> {
    /// `nurbs` with its profile along u (`profile_u`, the rows along v) or
    /// along v.
    pub(super) fn new(nurbs: &'a NurbsSurface, profile_u: bool) -> Net<'a> {
        Net { nurbs, profile_u }
    }

    /// How many control points the profile has, and how many rows there
    /// are.
    pub(super) fn counts(&self) -> (usize, usize) {
        let (nu, nv) = self.nurbs.counts();
        if self.profile_u { (nu, nv) } else { (nv, nu) }
    }

    /// The profile's degree and knots.
    pub(super) fn profile(&self) -> (usize, &'a [f64]) {
        let (du, dv) = self.nurbs.degrees();
        if self.profile_u {
            (du, self.nurbs.knots_u())
        } else {
            (dv, self.nurbs.knots_v())
        }
    }

    /// The degree and knots across the rows.
    pub(super) fn rows(&self) -> (usize, &'a [f64]) {
        let (du, dv) = self.nurbs.degrees();
        if self.profile_u {
            (dv, self.nurbs.knots_v())
        } else {
            (du, self.nurbs.knots_u())
        }
    }

    /// The control point and the weight `i` along the profile in row `j`:
    /// `None` past the net, or where the point is not finite or the weight
    /// not positive and finite.
    pub(super) fn at(&self, i: usize, j: usize) -> Option<(Vec3, f64)> {
        let (count, rows) = self.counts();
        if i >= count || j >= rows {
            return None;
        }
        let (_, nv) = self.nurbs.counts();
        let k = if self.profile_u {
            i.checked_mul(nv)?.checked_add(j)?
        } else {
            j.checked_mul(nv)?.checked_add(i)?
        };
        let p = *self.nurbs.control_points().get(k)?;
        let w = *self.nurbs.weights().get(k)?;
        (p.is_finite() && w.is_finite() && w > 0.0).then_some((p, w))
    }

    /// Whether the weights are in product form, `w_ij = α_i β_j`: each
    /// weight within a relative [`WEIGHTS`] of the first row's at its point
    /// of the profile times its row's factor, the weight of the profile's
    /// point `k` in that row over the first row's.
    pub(super) fn product_form(&self, k: usize) -> bool {
        let (count, rows) = self.counts();
        let Some((_, reference)) = self.at(k, 0) else {
            return false;
        };
        for j in 0..rows {
            let Some((_, w)) = self.at(k, j) else {
                return false;
            };
            let factor = w / reference;
            if !factor.is_finite() {
                return false;
            }
            for i in 0..count {
                let (Some((_, w0)), Some((_, w))) = (self.at(i, 0), self.at(i, j)) else {
                    return false;
                };
                let product = factor * w0;
                // Not finite, or off the form: no product form (`!(.. <=
                // ..)` is also true for NaN).
                if !(product.is_finite() && (w - product).abs() <= WEIGHTS * product) {
                    return false;
                }
            }
        }
        true
    }
}

/// A spline surface that is an extrusion (see the module documentation),
/// within the tolerance `tol`: its profile `C` (the first row's curve) and
/// a vector `d` along which the surface is made of lines (from the first
/// column's first control point to its farthest); `None` otherwise. Every
/// control point is held to its column's line within a thousandth of the
/// tolerance, every weight to the product form within a relative
/// [`WEIGHTS`]. A surface that is an extrusion both ways is a plane piece
/// (the profile of one reading is then a line along the other's vector);
/// the way with fewer rows is taken, along v where they are as many, which
/// is the way taken before 2026-11-29 for two rows.
///
/// **What it gives, and why no more.** Both callers, the look in place
/// beside the edge (`super::trace_of`, for a chamfer and for a fillet's
/// ball) and a chamfer's cut line carried onto the face beyond
/// (`blend::carried::curve::Profile::of`), take the surface's trace in a
/// plane `n · x = c` not along `d` as the profile carried along `d` into
/// it: the point `C(u) + d (c − n · C(u)) / (n · d)` of each `u`, an affine
/// image of `C` with its knots and weights. For that they need the
/// profile and the line of `d` alone.
/// - The length and the sense of `d` mean nothing to them (it is the
///   first column's from its first point to its farthest, that row's `s`
///   one).
/// - The extent along `d` (the range of `f`) is not given: a point of the
///   carried profile past the first or the last row lies on the surface
///   continued, not on the face, and the callers ask the face. `shown`
///   asks it of every point that would show the blend wrong (`place`).
///   `carried` asks it of the foot alone (and finds where the face ends
///   along its trace from its straight edges along the edge), and that is
///   enough: the rows share one set of parameters, so the face reaches
///   equally far along `d` from every point of its profile, and where the
///   foot in the plane across the edge lies on the face, so does the
///   carried profile in that plane, up to the face's own edges along the
///   edge; as with two rows.
/// - `f` is monotone, from the sorted `s_j`, though neither caller needs
///   it (every point of the surface is `C(u) + f(v) d` whatever `f` does,
///   so the trace is the same set of points): a net whose `s_j` turn back
///   folds onto itself, which no valid face has, and is not read as an
///   extrusion.
///
/// Two rows of degree one with equal weights give the first row's curve
/// and the first column's vector, bit for bit as before 2026-11-29
/// (`s = (0, 1)`, the row factor exactly one).
pub(in crate::blend) fn extrusion(surface: &Surface, tol: f64) -> Option<(NurbsCurve, Vec3)> {
    let nurbs = spline(surface)?;
    let (nu, nv) = nurbs.counts();
    // The rows along v (the profile along u) first, unless there are
    // fewer along u.
    let ways = if nu < nv {
        [false, true]
    } else {
        [true, false]
    };
    ways.into_iter()
        .find_map(|profile_u| extruded(Net::new(&nurbs, profile_u), tol))
}

/// `net` as an extrusion along its rows, if it is one (see [`extrusion`]).
fn extruded(net: Net<'_>, tol: f64) -> Option<(NurbsCurve, Vec3)> {
    let (count, rows) = net.counts();
    if rows < 2 {
        return None;
    }
    // The vector: the first column's, from its first point to its
    // farthest.
    let (base, _) = net.at(0, 0)?;
    let mut far: Option<(f64, usize)> = None;
    for j in 1..rows {
        let reach = net.at(0, j)?.0.distance(base);
        if far.is_none_or(|(most, _)| reach > most) {
            far = Some((reach, j));
        }
    }
    let (_, star) = far?;
    let d = net.at(0, star)?.0 - base;
    if !(d.length() > tol) {
        return None;
    }
    // Each row's parameter along it, from the first column: `s_j`.
    let square = d.length_squared();
    let mut along = Vec::with_capacity(rows);
    for j in 0..rows {
        let s = if j == 0 {
            0.0
        } else if j == star {
            1.0
        } else {
            (net.at(0, j)?.0 - base).dot(d) / square
        };
        along.push(s);
    }
    // Not turning back along the rows (within the slack along `d`): a net
    // that does folds onto itself (see the module documentation).
    let give = SHARE * tol / d.length();
    if along.windows(2).any(|pair| match pair {
        [before, after] => !(*after >= *before - give),
        _ => false,
    }) {
        return None;
    }
    // Every column on its line along `d`, at those parameters.
    let slack = SHARE * tol;
    let mut profile = Vec::with_capacity(count);
    let mut weights = Vec::with_capacity(count);
    for i in 0..count {
        let (p, w) = net.at(i, 0)?;
        for (j, s) in along.iter().enumerate().skip(1) {
            let (q, _) = net.at(i, j)?;
            if !(((q - p) - d * *s).length() <= slack) {
                return None;
            }
        }
        profile.push(p);
        weights.push(w);
    }
    if !net.product_form(0) {
        return None;
    }
    let (degree, knots) = net.profile();
    Some((
        NurbsCurve::new(degree, knots.to_vec(), profile, weights).ok()?,
        d,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use craft3d_geom::{BezierPatch, Curve3};
    use craft3d_math::Frame;

    /// The extrusion's reading before 2026-11-29: degree one with exactly
    /// two rows, each point of the second the first's moved by the first
    /// column's vector, with the same weight (along v first).
    fn before(surface: &Surface, tol: f64) -> Option<(NurbsCurve, Vec3)> {
        let owned;
        let nurbs = match surface {
            Surface::Nurbs(n) => n,
            Surface::Bezier(patch) => {
                owned = NurbsSurface::from_bezier(patch).ok()?;
                &owned
            }
            _ => return None,
        };
        let (du, dv) = nurbs.degrees();
        let (nu, nv) = nurbs.counts();
        let (ctrl, weights) = (nurbs.control_points(), nurbs.weights());
        let linear_v = if dv == 1 && nv == 2 {
            true
        } else if du == 1 && nu == 2 {
            false
        } else {
            return None;
        };
        let (count, degree, knots) = if linear_v {
            (nu, du, nurbs.knots_u().to_vec())
        } else {
            (nv, dv, nurbs.knots_v().to_vec())
        };
        let index = |i: usize, row: usize| {
            if linear_v {
                i.checked_mul(nv)?.checked_add(row)
            } else {
                row.checked_mul(nv)?.checked_add(i)
            }
        };
        let mut profile = Vec::with_capacity(count);
        let mut profile_weights = Vec::with_capacity(count);
        let mut shift: Option<Vec3> = None;
        for i in 0..count {
            let (first, second) = (index(i, 0)?, index(i, 1)?);
            let (p, q) = (ctrl.get(first)?, ctrl.get(second)?);
            let (w0, w1) = (weights.get(first)?, weights.get(second)?);
            if !((w0 - w1).abs() <= 1e-12 * w0.abs()) {
                return None;
            }
            let d = *q - *p;
            match shift {
                None => shift = Some(d),
                Some(s) => {
                    if (d - s).length() > 1e-3 * tol {
                        return None;
                    }
                }
            }
            profile.push(*p);
            profile_weights.push(*w0);
        }
        let d = shift?;
        if !(d.length() > tol) {
            return None;
        }
        Some((
            NurbsCurve::new(degree, knots, profile, profile_weights).ok()?,
            d,
        ))
    }

    /// A profile's control points, weights and knots.
    type Profile = (Vec<Vec3>, Vec<f64>, Vec<f64>);

    /// A profile in the plane of `frame` (x, y), `k` the scale: a clamped
    /// cubic of six points with weights `own`.
    fn profile(frame: &Frame, k: f64, own: &[f64; 6]) -> Profile {
        let at = [
            (0.0, 0.0),
            (3.0, 1.5),
            (5.0, -0.5),
            (8.5, 2.0),
            (10.0, 6.0),
            (13.0, 5.5),
        ];
        let points = at
            .iter()
            .map(|(x, y)| frame.point(x * k, y * k, 0.0))
            .collect();
        let knots = vec![0.0, 0.0, 0.0, 0.0, 0.3, 0.6, 1.0, 1.0, 1.0, 1.0];
        (points, own.to_vec(), knots)
    }

    /// The net of the profile (points `p`, weights `w`, knots `knots`)
    /// moved by `s_j d` into each row, the row's weight factor `β_j`, the
    /// rows of `degree` on `row_knots`; the profile along u, or along v
    /// (`swap`).
    #[allow(clippy::too_many_arguments)]
    fn rowed(
        (p, w, knots): &Profile,
        d: Vec3,
        s: &[f64],
        beta: &[f64],
        degree: usize,
        row_knots: &[f64],
        swap: bool,
    ) -> NurbsSurface {
        let (n, m) = (p.len(), s.len());
        let mut control = Vec::new();
        let mut weights = Vec::new();
        if swap {
            for (sj, bj) in s.iter().zip(beta) {
                for (pi, wi) in p.iter().zip(w) {
                    control.push(*pi + d * *sj);
                    weights.push(wi * bj);
                }
            }
            NurbsSurface::new(
                degree,
                3,
                row_knots.to_vec(),
                knots.clone(),
                m,
                n,
                control,
                weights,
            )
            .unwrap()
        } else {
            for (pi, wi) in p.iter().zip(w) {
                for (sj, bj) in s.iter().zip(beta) {
                    control.push(*pi + d * *sj);
                    weights.push(wi * bj);
                }
            }
            NurbsSurface::new(
                3,
                degree,
                knots.clone(),
                row_knots.to_vec(),
                n,
                m,
                control,
                weights,
            )
            .unwrap()
        }
    }

    fn frames(k: f64) -> Vec<Frame> {
        vec![
            Frame::WORLD,
            Frame::new(
                Vec3::new(400.0 * k, -300.0 * k, 250.0 * k),
                Vec3::new(-2.0, 1.0, 2.0),
                Vec3::new(0.0, 1.0, -0.5),
            )
            .unwrap(),
        ]
    }

    const OWN: [f64; 6] = [1.0, 0.8, 1.3, 1.0, 0.7, 1.1];

    /// The rows' parameters along the vector, their weight factors, their
    /// degree and knots.
    type Case = (&'static [f64], &'static [f64], usize, &'static [f64]);

    #[test]
    fn two_rows_of_degree_one_are_read_bit_for_bit_as_before() {
        // A sketch's wall extruded, polynomial and rational, the profile
        // along u or along v, at four scales in two frames, along the
        // frame's z and slantwise: the profile and the vector the same to
        // the last bit as the reading before 2026-11-29.
        for k in [1e-3, 1.0, 1e3, 1e6] {
            let tol = 1e-6 * k;
            for frame in frames(k) {
                for own in [[1.0; 6], OWN] {
                    let net = profile(&frame, k, &own);
                    for d in [
                        frame.z() * (40.0 * k),
                        frame.vector(0.3, -0.2, 1.0) * (7.0 * k),
                    ] {
                        for swap in [false, true] {
                            let surface = Surface::Nurbs(rowed(
                                &net,
                                d,
                                &[0.0, 1.0],
                                &[1.0, 1.0],
                                1,
                                &[0.0, 0.0, 1.0, 1.0],
                                swap,
                            ));
                            let now = extrusion(&surface, tol).unwrap();
                            let was = before(&surface, tol).unwrap();
                            assert_eq!(now.0, was.0, "{k} {swap}");
                            assert_eq!(now.1.x.to_bits(), was.1.x.to_bits());
                            assert_eq!(now.1.y.to_bits(), was.1.y.to_bits());
                            assert_eq!(now.1.z.to_bits(), was.1.z.to_bits());
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn an_extrusion_with_more_rows_is_its_profile_carried_along_its_vector() {
        // Three rows of degree two, three of degree one with an inner knot,
        // five of degree three at uneven parameters, with row weights that
        // are not all one, and two rows weighted unevenly: the
        // profile is the first row's curve and every point of the surface
        // lies on the line along the vector through the profile's point of
        // the same parameter, to rounding; also the profile along v.
        let cases: [Case; 4] = [
            (
                &[0.0, 0.5, 1.0],
                &[1.0, 1.0, 1.0],
                2,
                &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            ),
            (
                &[0.0, 0.5, 1.0],
                &[1.0, 1.0, 1.0],
                1,
                &[0.0, 0.0, 0.5, 1.0, 1.0],
            ),
            (
                &[0.0, 0.2, 0.25, 0.9, 1.0],
                &[1.0, 0.7, 1.2, 0.9, 1.0],
                3,
                &[0.0, 0.0, 0.0, 0.0, 0.4, 1.0, 1.0, 1.0, 1.0],
            ),
            (&[0.0, 1.0], &[1.0, 1.7], 1, &[0.0, 0.0, 1.0, 1.0]),
        ];
        for k in [1e-3, 1.0, 1e6] {
            let tol = 1e-6 * k;
            for frame in frames(k) {
                let net = profile(&frame, k, &OWN);
                let d = frame.vector(0.3, -0.2, 1.0) * (7.0 * k);
                for (s, beta, degree, row_knots) in cases {
                    for swap in [false, true] {
                        let nurbs = rowed(&net, d, s, beta, degree, row_knots, swap);
                        let surface = Surface::Nurbs(nurbs.clone());
                        let (curve, along) = extrusion(&surface, tol).unwrap();
                        assert!(along.cross(d).length() <= 1e-12 * d.length_squared());
                        let unit = along.normalized().unwrap();
                        let ((u0, u1), (v0, v1)) = nurbs.domain();
                        for a in [0.0, 0.13, 0.5, 0.77, 1.0] {
                            for b in [0.0, 0.31, 0.62, 1.0] {
                                let (u, v) = if swap {
                                    (u0 + b * (u1 - u0), v0 + a * (v1 - v0))
                                } else {
                                    (u0 + a * (u1 - u0), v0 + b * (v1 - v0))
                                };
                                let t = if swap { v } else { u };
                                let off = nurbs.eval(u, v) - curve.eval(t);
                                let square = off - unit * off.dot(unit);
                                assert!(square.length() <= 1e-10 * k, "{s:?} {swap}: {square:?}");
                            }
                        }
                        // The profile is the first row's curve: it starts
                        // at the net's first corner.
                        let start = Curve3::Nurbs(curve.clone()).domain().0;
                        assert!(curve.eval(start).distance(nurbs.eval(u0, v0)) <= 1e-10 * k);
                    }
                }
            }
        }
    }

    /// The three-row net of degree two in a tilted frame, and the indices
    /// of its points by (profile point, row).
    fn three_rows(k: f64) -> (NurbsSurface, impl Fn(usize, usize) -> usize) {
        let frame = frames(k).swap_remove(1);
        let net = profile(&frame, k, &OWN);
        let d = frame.z() * (40.0 * k);
        let nurbs = rowed(
            &net,
            d,
            &[0.0, 0.5, 1.0],
            &[1.0, 1.0, 1.0],
            2,
            &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            false,
        );
        (nurbs, |i: usize, j: usize| i * 3 + j)
    }

    fn with(nurbs: &NurbsSurface, control: Vec<Vec3>, weights: Vec<f64>) -> Surface {
        let (du, dv) = nurbs.degrees();
        let (nu, nv) = nurbs.counts();
        Surface::Nurbs(
            NurbsSurface::new(
                du,
                dv,
                nurbs.knots_u().to_vec(),
                nurbs.knots_v().to_vec(),
                nu,
                nv,
                control,
                weights,
            )
            .unwrap(),
        )
    }

    #[test]
    fn a_column_off_its_line_is_no_extrusion() {
        for k in [1e-3, 1.0, 1e6] {
            let tol = 1e-6 * k;
            let (nurbs, at) = three_rows(k);
            assert!(extrusion(&Surface::Nurbs(nurbs.clone()), tol).is_some());
            // The middle row's fourth point moved across its column's line by
            // a hundred times what the form allows; a tenth of it is held.
            let across = (nurbs.control_points()[at(3, 2)] - nurbs.control_points()[at(3, 0)])
                .cross(Vec3::new(0.3, 0.5, -0.1))
                .normalized()
                .unwrap();
            for (by, held) in [(0.1, true), (100.0, false)] {
                let mut control = nurbs.control_points().to_vec();
                control[at(3, 1)] += across * (by * SHARE * tol);
                let surface = with(&nurbs, control, nurbs.weights().to_vec());
                assert_eq!(extrusion(&surface, tol).is_some(), held, "{k} {by}");
            }
        }
    }

    #[test]
    fn rows_whose_parameters_turn_back_are_no_extrusion() {
        // Five rows of degree three, the third past the last and the fourth
        // back: every column on its line at the same parameters and the
        // weights in product form, but the surface folds onto itself along
        // the vector; refused. Sorted, the same rows are read.
        let row_knots = [0.0, 0.0, 0.0, 0.0, 0.4, 1.0, 1.0, 1.0, 1.0];
        let beta = [1.0, 0.7, 1.2, 0.9, 1.0];
        for k in [1e-3, 1.0, 1e6] {
            let tol = 1e-6 * k;
            for frame in frames(k) {
                let net = profile(&frame, k, &OWN);
                let d = frame.vector(0.3, -0.2, 1.0) * (7.0 * k);
                for swap in [false, true] {
                    let turning = [0.0, 0.2, 1.3, 0.9, 1.0];
                    let folded = rowed(&net, d, &turning, &beta, 3, &row_knots, swap);
                    assert!(
                        extrusion(&Surface::Nurbs(folded), tol).is_none(),
                        "{k} {swap}"
                    );
                    let sorted = [0.0, 0.2, 0.9, 1.0, 1.3];
                    let read = rowed(&net, d, &sorted, &beta, 3, &row_knots, swap);
                    assert!(
                        extrusion(&Surface::Nurbs(read), tol).is_some(),
                        "{k} {swap}"
                    );
                    // Two rows the same (a row repeated) do not turn back.
                    let repeated = [0.0, 0.5, 0.5, 0.75, 1.0];
                    let read = rowed(&net, d, &repeated, &beta, 3, &row_knots, swap);
                    assert!(
                        extrusion(&Surface::Nurbs(read), tol).is_some(),
                        "{k} {swap}"
                    );
                }
            }
        }
    }

    #[test]
    fn non_finite_numbers_are_no_product_form() {
        // The first column's weights 1e-300, 1e9 and 1e9, every other one:
        // its rows' factors overflow to infinity, and every product with
        // them too, which is no product form (taken for one before, as
        // infinity is no more than infinity).
        let (nurbs, at) = three_rows(1.0);
        let mut weights = nurbs.weights().to_vec();
        weights.iter_mut().for_each(|w| *w = 1.0);
        weights[at(0, 0)] = 1e-300;
        weights[at(0, 1)] = 1e9;
        weights[at(0, 2)] = 1e9;
        let surface = with(&nurbs, nurbs.control_points().to_vec(), weights);
        assert!(extrusion(&surface, 1e-6).is_none());
    }

    #[test]
    fn a_column_on_its_line_at_another_parameter_is_not_read_as_an_extrusion() {
        for k in [1e-3, 1.0, 1e6] {
            let tol = 1e-6 * k;
            let (nurbs, at) = three_rows(k);
            // The middle row's fourth point moved along its column's line
            // (still on it) by a hundred times what the form allows: its
            // parameter is not the other columns'. The surface is still an
            // extrusion (its column runs from the first row to the last
            // without turning back), but its net is not in the form read
            // (one parameter per row), and it is not read as one (owed).
            let along = (nurbs.control_points()[at(3, 2)] - nurbs.control_points()[at(3, 0)])
                .normalized()
                .unwrap();
            for (by, held) in [(0.1, true), (100.0, false)] {
                let mut control = nurbs.control_points().to_vec();
                control[at(3, 1)] += along * (by * SHARE * tol);
                let surface = with(&nurbs, control, nurbs.weights().to_vec());
                assert_eq!(extrusion(&surface, tol).is_some(), held, "{k} {by}");
            }
        }
    }

    #[test]
    fn weights_not_in_product_form_are_no_extrusion() {
        let tol = 1e-6;
        let (nurbs, at) = three_rows(1.0);
        // One weight of the middle row off the product form by a relative
        // 1e-9 (a thousand times what is allowed); every weight of a row
        // times one factor stays in it.
        let mut weights = nurbs.weights().to_vec();
        weights[at(4, 1)] *= 1.0 + 1e-9;
        let surface = with(&nurbs, nurbs.control_points().to_vec(), weights);
        assert!(extrusion(&surface, tol).is_none());
        let mut weights = nurbs.weights().to_vec();
        for i in 0..6 {
            weights[at(i, 1)] *= 1.3;
        }
        let surface = with(&nurbs, nurbs.control_points().to_vec(), weights);
        assert!(extrusion(&surface, tol).is_some());
    }

    #[test]
    fn a_bezier_face_is_read_as_its_net() {
        // A cubic Bézier patch whose four rows are its first moved along one
        // vector: an extrusion (before 2026-11-29 only a patch of degree one
        // across was), its profile the first row's curve; the same patch
        // with a row bent is none. A Bézier patch is polynomial, so never a
        // surface of revolution.
        let d = Vec3::new(0.2, -0.1, 1.0);
        let first = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 2.0, 0.0),
            Vec3::new(3.0, -1.0, 0.0),
            Vec3::new(4.0, 1.0, 0.0),
        ];
        let rows = [0.0, 0.25, 0.75, 1.0];
        let mut ctrl = Vec::new();
        for p in first {
            for s in rows {
                ctrl.push(p + d * (5.0 * s));
            }
        }
        let patch = BezierPatch::new(3, 3, ctrl.clone()).unwrap();
        let (curve, along) = extrusion(&Surface::Bezier(patch.clone()), 1e-6).unwrap();
        assert!(along.cross(d).length() <= 1e-12);
        assert!(curve.eval(0.0).distance(first[0]) <= 1e-12);
        assert!(curve.eval(1.0).distance(first[3]) <= 1e-12);
        assert!(before(&Surface::Bezier(patch.clone()), 1e-6).is_none());
        assert!(super::super::turned::Turned::of(&Surface::Bezier(patch), 1e-6).is_none());
        ctrl[5] += Vec3::new(1e-3, 0.0, 0.0);
        let bent = BezierPatch::new(3, 3, ctrl).unwrap();
        assert!(extrusion(&Surface::Bezier(bent), 1e-6).is_none());
    }

    #[test]
    fn a_net_too_short_along_its_rows_or_not_spline_is_no_extrusion() {
        let (nurbs, _) = three_rows(1.0);
        // The vector (40 long, to the rounding of points 500 from the
        // origin) no longer than the tolerance.
        assert!(extrusion(&Surface::Nurbs(nurbs.clone()), 41.0).is_none());
        assert!(extrusion(&Surface::Nurbs(nurbs), f64::NAN).is_none());
        let plane = Surface::Plane(craft3d_geom::Plane::new(Frame::WORLD));
        assert!(extrusion(&plane, 1e-6).is_none());
    }
}
