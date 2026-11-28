//! A spline surface of revolution, and its trace in a plane through its
//! axis: its meridian, turned into that plane.
//!
//! **What is one.** A B-spline surface whose net is, in one direction
//! (around the axis), its first row turned and stretched away from the
//! axis alike, with weights in product form: the control point `i` along
//! the turn of the profile's point `j` is `o + h_j a + ρ_j m_i` and its
//! weight `α_i β_j` (`a` the axis's direction, `o` a point of it, every
//! `m_i` square to `a`), and the curve of the `m_i` with the weights `α_i`
//! is the unit circle about the axis. Then the surface is
//! `o + H(v) a + R(v) m(u)`, with `H` and `R` the rational curves of the
//! `h_j` and the `ρ_j` with the weights `β_j`: in the half-plane through
//! the axis towards the point `m(u)` of the circle it is the curve of the
//! control points `o + h_j a + ρ_j m(u)` and the weights `β_j`, exactly. So
//! are `revolve`'s spline and arc walls drawn, a sweep's faces along an arc
//! and the surfaces of revolution the trims make (*The NURBS Book* §8.5).
//!
//! **How it is told.** The axis is the one of the circle through three
//! points of the row that turns farthest, a third of its parameter apart;
//! every control point is held to the form within a thousandth of the
//! tolerance and every weight to a relative 1e-12, and the row's curve to
//! the circle of its radius at `ROUND + 1` points of each of its spans, its
//! ends among them. On a span the curve's squared distance from the axis
//! less the radius's, both times its weight's square, is a polynomial of
//! twice the row's degree, which nine values fix for a degree of four or
//! less (`revolve` and a sweep along an arc draw degree two); a row of a
//! higher degree held at those points may stray from the circle between
//! them. A net that is not held so is not one, and its trace is held by its
//! points, as before (`super::held_by_points`, and the ball's); so is one
//! whose three points lie too nearly on a line to give an axis (the sine at
//! the third no more than [`IN_LINE`]: the angle there is about a sixth of
//! the turn, so a turn of about 6e-6 rad or less), and one whose axis is
//! not worked out finely enough for the net to be held to the form. The
//! review of 2026-11-28 found the axis, and the bead refused, at turns down
//! to 0.005 rad near the origin, 0.03 rad with the part 1e3 from it and
//! 0.05 rad 1e5 from it.
//!
//! A rational Bézier face (`Surface::Bezier`) is not looked at here, though
//! `super::extrusion` converts one to a net to look at (owed): its trace is
//! held by its points.
//!
//! The rotational twin of an extrusion's trace (`super::extrusion`, the
//! profile carried along the extrusion into the plane): there every plane
//! along the extrusion's direction meets the surface in its lines, here
//! every plane through the axis meets it in its meridians. A plane across
//! a circle about the axis (the edge where a revolved wall meets the face
//! beside it) is such a plane.

use craft3d_geom::{NurbsCurve, NurbsSurface, Surface};
use craft3d_math::Vec3;

/// Each span of the turning row is cut in this many parts, and its curve
/// held to the circle of its radius at their ends: `ROUND + 1` points, which
/// fix the circle's polynomial up to a row of degree four (see the module
/// documentation).
const ROUND: u32 = 8;

/// The control points are held to the form within this part of the
/// tolerance.
const SHARE: f64 = 1e-3;

/// The weights are held to the product form within this relative part.
const WEIGHTS: f64 = 1e-12;

/// Three points of the turn whose sine at the third is no more than this
/// give no axis: a turn of about six times this, in radians.
const IN_LINE: f64 = 1e-6;

/// A spline surface of revolution: its axis and its meridian in the
/// half-plane of its first row (see the module documentation).
#[derive(Clone, Debug)]
pub(super) struct Turned {
    /// A point of the axis.
    origin: Vec3,
    /// The axis's direction, unit.
    axis: Vec3,
    /// Along the profile, each control point's height along the axis from
    /// `origin` and its distance from the axis.
    heights: Vec<f64>,
    reaches: Vec<f64>,
    /// The profile's weights, degree and knots.
    weights: Vec<f64>,
    degree: usize,
    knots: Vec<f64>,
}

impl Turned {
    /// `surface` as a surface of revolution, if it is one within the
    /// tolerance `tol` (see the module documentation); either direction
    /// may be the turn.
    pub(super) fn of(surface: &Surface, tol: f64) -> Option<Turned> {
        // A rational Bézier face is not converted (owed; the module
        // documentation): its trace is held by its points.
        let Surface::Nurbs(nurbs) = surface else {
            return None;
        };
        if !(tol.is_finite() && tol > 0.0) {
            return None;
        }
        // A polynomial net turns along no circle.
        let weights = nurbs.weights();
        let first = *weights.first()?;
        if weights.iter().all(|&w| w == first) {
            return None;
        }
        along(nurbs, true, tol).or_else(|| along(nurbs, false, tol))
    }

    /// The meridian in the plane through `e` square to `normal` (a unit
    /// vector), on the side of the axis `e` lies on, from the surface's
    /// first row turned into that half-plane: `None` where the plane does
    /// not hold the axis (within the tolerance `tol` at its point, within
    /// 1e-9 in its direction, as a torus's plane through its axis is
    /// taken), or `e` lies on it.
    pub(super) fn meridian(&self, e: Vec3, normal: Vec3, tol: f64) -> Option<NurbsCurve> {
        let holds =
            self.axis.dot(normal).abs() <= 1e-9 && (self.origin - e).dot(normal).abs() <= tol;
        if !holds {
            return None;
        }
        let q = e - self.origin;
        let out = (q - self.axis * q.dot(self.axis)).normalized()?;
        let points: Vec<Vec3> = self
            .heights
            .iter()
            .zip(&self.reaches)
            .map(|(&h, &r)| self.origin + self.axis * h + out * r)
            .collect();
        if !points.iter().all(|p| p.is_finite()) {
            return None;
        }
        NurbsCurve::new(
            self.degree,
            self.knots.clone(),
            points,
            self.weights.clone(),
        )
        .ok()
    }
}

/// `nurbs` as a surface of revolution with the turn along u
/// (`around_u`) or along v.
fn along(nurbs: &NurbsSurface, around_u: bool, tol: f64) -> Option<Turned> {
    let (du, dv) = nurbs.degrees();
    let (nu, nv) = nurbs.counts();
    let (control, weights) = (nurbs.control_points(), nurbs.weights());
    let (rings, count, ring_degree, ring_knots, degree, knots) = if around_u {
        (nu, nv, du, nurbs.knots_u(), dv, nurbs.knots_v())
    } else {
        (nv, nu, dv, nurbs.knots_v(), du, nurbs.knots_u())
    };
    // A circle is a rational curve of degree two or more.
    if rings < 3 || ring_degree < 2 || count < 2 {
        return None;
    }
    // The control point and weight `i` along the turn of the profile's
    // point `j`.
    let at = |i: usize, j: usize| -> Option<(Vec3, f64)> {
        let k = if around_u {
            i.checked_mul(nv)?.checked_add(j)?
        } else {
            j.checked_mul(nv)?.checked_add(i)?
        };
        let (p, w) = (*control.get(k)?, *weights.get(k)?);
        (p.is_finite() && w.is_finite() && w > 0.0).then_some((p, w))
    };
    // The row that turns farthest.
    let mut far: Option<(f64, usize)> = None;
    for j in 0..count {
        let (first, _) = at(0, j)?;
        let mut spread = 0.0_f64;
        for i in 1..rings {
            spread = spread.max(at(i, j)?.0.distance(first));
        }
        if far.is_none_or(|(s, _)| spread > s) {
            far = Some((spread, j));
        }
    }
    let (spread, star) = far?;
    if !(spread > tol) {
        return None;
    }
    let mut row = Vec::with_capacity(rings);
    let mut row_weights = Vec::with_capacity(rings);
    for i in 0..rings {
        let (p, w) = at(i, star)?;
        row.push(p);
        row_weights.push(w);
    }
    // A polynomial row is no circle.
    let first_weight = *row_weights.first()?;
    if row_weights.iter().all(|&w| w == first_weight) {
        return None;
    }
    let ring = NurbsCurve::new(ring_degree, ring_knots.to_vec(), row, row_weights).ok()?;
    let (t0, t1) = ring.domain();
    let third = (t1 - t0) / 3.0;
    let (origin, axis) = circle_through(
        ring.eval(t0),
        ring.eval(t0 + third),
        ring.eval(t0 + 2.0 * third),
    )?;
    let slack = SHARE * tol;
    // Height along the axis and the part square to it.
    let split = |p: Vec3| {
        let q = p - origin;
        let h = q.dot(axis);
        (h, q - axis * h)
    };
    // The first row: one half-plane through the axis.
    let (_, far_out) = split(at(0, star)?.0);
    let reach = far_out.length();
    if !(reach > tol) {
        return None;
    }
    let first = far_out * (1.0 / reach);
    let mut heights = Vec::with_capacity(count);
    let mut reaches = Vec::with_capacity(count);
    let mut profile_weights = Vec::with_capacity(count);
    for j in 0..count {
        let (p, w) = at(0, j)?;
        let (h, out) = split(p);
        let r = out.dot(first);
        if !((out - first * r).length() <= slack && r >= -slack) {
            return None;
        }
        heights.push(h);
        reaches.push(r.max(0.0));
        profile_weights.push(w);
    }
    let (_, star_weight) = at(0, star)?;
    // Every row: the first turned and stretched alike, its weights the
    // first's times one factor.
    for i in 0..rings {
        let (p, w) = at(i, star)?;
        let turn = split(p).1 * (1.0 / reach);
        let factor = w / star_weight;
        for j in 0..count {
            let (p, w) = at(i, j)?;
            let (h, out) = split(p);
            let (h0, r0, w0) = (*heights.get(j)?, *reaches.get(j)?, *profile_weights.get(j)?);
            let product = factor * w0;
            let held = (h - h0).abs() <= slack
                && (out - turn * r0).length() <= slack
                && (w - product).abs() <= WEIGHTS * product;
            if !held {
                return None;
            }
        }
    }
    // The turning row's curve on the circle of its radius.
    let mut spans: Vec<(f64, f64)> = Vec::new();
    for pair in ring.knots().windows(2) {
        if let [a, b] = pair
            && b > a
            && *a >= t0
            && *b <= t1
        {
            spans.push((*a, *b));
        }
    }
    if spans.is_empty() {
        return None;
    }
    for (a, b) in spans {
        for l in 0..=ROUND {
            let t = a + (b - a) * f64::from(l) / f64::from(ROUND);
            let (_, out) = split(ring.eval(t));
            if !((out.length() - reach).abs() <= slack) {
                return None;
            }
        }
    }
    Some(Turned {
        origin,
        axis,
        heights,
        reaches,
        weights: profile_weights,
        degree,
        knots: knots.to_vec(),
    })
}

/// The centre and the unit normal of the circle through `p`, `q` and `s`;
/// `None` where they lie too nearly on a line.
fn circle_through(p: Vec3, q: Vec3, s: Vec3) -> Option<(Vec3, Vec3)> {
    let (a, b) = (p - s, q - s);
    let n = a.cross(b);
    let square = n.length_squared();
    if !(n.length() > IN_LINE * a.length() * b.length() && square > 0.0) {
        return None;
    }
    let centre = s + (b * a.length_squared() - a * b.length_squared()).cross(n) * (0.5 / square);
    let normal = n.normalized()?;
    centre.is_finite().then_some((centre, normal))
}

#[cfg(test)]
mod tests {
    use super::*;
    use craft3d_geom::Curve3;
    use craft3d_math::{Frame, Portable};

    /// The unit circle's rational quadratic arcs over `turn` (at most a
    /// full turn), a quarter turn or less each: points `(x, y)` with their
    /// weights, and the knots (*The NURBS Book* §7.5).
    fn ring(turn: f64) -> (Vec<(f64, f64, f64)>, Vec<f64>) {
        let quarter = 0.5 * std::f64::consts::PI;
        let pieces: u32 = if turn <= quarter {
            1
        } else if turn <= 2.0 * quarter {
            2
        } else if turn <= 3.0 * quarter {
            3
        } else {
            4
        };
        let step = turn / f64::from(pieces);
        let half = 0.5 * step;
        let w = half.pcos();
        let mut points = vec![(1.0, 0.0, 1.0)];
        let mut knots = vec![0.0, 0.0, 0.0];
        for k in 1..=pieces {
            let (a, b) = (f64::from(k - 1) * step, f64::from(k) * step);
            let m = a + half;
            points.push((m.pcos() / w, m.psin() / w, w));
            points.push((b.pcos(), b.psin(), 1.0));
            if k < pieces {
                let t = f64::from(k) / f64::from(pieces);
                knots.push(t);
                knots.push(t);
            }
        }
        knots.extend([1.0, 1.0, 1.0]);
        (points, knots)
    }

    /// The profile `(ρ, h)` (a clamped cubic, weights `own`) turned
    /// through `turn` about the z axis of `frame`, as `revolve` draws it,
    /// its x and y stretched by `stretch`.
    fn revolved(
        frame: &Frame,
        profile: &[(f64, f64)],
        own: &[f64],
        turn: f64,
        stretch: (f64, f64),
    ) -> NurbsSurface {
        let (ring, ring_knots) = ring(turn);
        let mut control = Vec::new();
        let mut weights = Vec::new();
        for &(x, y, w) in &ring {
            for (&(rho, h), &o) in profile.iter().zip(own) {
                control.push(frame.point(rho * x * stretch.0, rho * y * stretch.1, h));
                weights.push(w * o);
            }
        }
        let n = profile.len();
        let inner = n - 4;
        let mut knots = vec![0.0; 4];
        knots.extend((1..=inner).map(|i| i as f64 / (inner + 1) as f64));
        knots.extend([1.0; 4]);
        NurbsSurface::new(2, 3, ring_knots, knots, ring.len(), n, control, weights).unwrap()
    }

    /// A wall's profile beside the axis: its distance from it and height.
    const PROFILE: [(f64, f64); 6] = [
        (31.5, 20.0),
        (31.3, 19.6),
        (31.9, 18.9),
        (32.1, 18.1),
        (30.4, 17.3),
        (29.3, 14.5),
    ];

    fn frames() -> Vec<Frame> {
        vec![
            Frame::WORLD,
            Frame::new(
                Vec3::new(400.0, -300.0, 250.0),
                Vec3::new(-2.0, 1.0, 2.0),
                Vec3::new(0.0, 1.0, -0.5),
            )
            .unwrap(),
        ]
    }

    #[test]
    fn a_revolved_spline_is_its_meridian_turned_into_every_plane_through_its_axis() {
        let own = [1.0, 0.9, 1.1, 1.0, 0.8, 1.0];
        for frame in frames() {
            for turn in [1.5, 3.5, std::f64::consts::TAU] {
                let nurbs = revolved(&frame, &PROFILE, &own, turn, (1.0, 1.0));
                let surface = Surface::Nurbs(nurbs.clone());
                let turned = Turned::of(&surface, 1e-6).unwrap();
                assert!(turned.axis.cross(frame.z()).length() < 1e-10, "{turn}");
                // In the plane through the axis at a point of the surface,
                // the meridian passes through the surface's points of that
                // plane, to rounding.
                let ((u0, u1), (v0, v1)) = nurbs.domain();
                for (u, v) in [(0.31, 0.05), (0.5, 0.42), (0.87, 0.93)] {
                    let (u, v) = (u0 + u * (u1 - u0), v0 + v * (v1 - v0));
                    let e = nurbs.eval(u, v);
                    let (x, y, _) = frame.local(e);
                    let normal = frame.vector(-y, x, 0.0).normalized().unwrap();
                    let meridian = turned.meridian(e, normal, 1e-6).unwrap();
                    let curve = Curve3::Nurbs(meridian.clone());
                    for w in [0.0, 0.2, 0.55, 1.0] {
                        let on = nurbs.eval(u, v0 + w * (v1 - v0));
                        let t = curve.project(on).unwrap();
                        let off = meridian.eval(t).distance(on);
                        assert!(off < 1e-9, "{turn} {u} {w}: {off}");
                    }
                }
                // A plane that does not hold the axis has no meridian.
                let e = nurbs.eval(0.5 * (u0 + u1), 0.5 * (v0 + v1));
                assert!(turned.meridian(e, frame.z(), 1e-6).is_none(), "{turn}");
            }
        }
    }

    #[test]
    fn a_net_off_the_form_is_not_a_surface_of_revolution() {
        let own = [1.0; 6];
        let good = revolved(&Frame::WORLD, &PROFILE, &own, 1.5, (1.0, 1.0));
        assert!(Turned::of(&Surface::Nurbs(good.clone()), 1e-6).is_some());
        let (nu, nv) = good.counts();
        let (du, dv) = good.degrees();
        let with = |control: Vec<Vec3>, weights: Vec<f64>| {
            let surface = NurbsSurface::new(
                du,
                dv,
                good.knots_u().to_vec(),
                good.knots_v().to_vec(),
                nu,
                nv,
                control,
                weights,
            )
            .unwrap();
            Turned::of(&Surface::Nurbs(surface), 1e-6)
        };
        // A control point of the second row moved off the turn, along the
        // axis or across it, by a hundred times what the form allows.
        for (at, by) in [
            (nv + 2, Vec3::new(0.0, 0.0, 1e-7)),
            (2 * nv - 1, Vec3::new(1e-7, 0.0, 0.0)),
        ] {
            let mut control = good.control_points().to_vec();
            control[at] += by;
            assert!(with(control, good.weights().to_vec()).is_none(), "{at}");
        }
        // A weight off the product form.
        let mut weights = good.weights().to_vec();
        weights[nv + 3] *= 1.0 + 1e-9;
        assert!(with(good.control_points().to_vec(), weights).is_none());
        // Turned on an ellipse, not a circle.
        let squashed = revolved(&Frame::WORLD, &PROFILE, &own, 1.5, (1.0, 1.001));
        assert!(Turned::of(&Surface::Nurbs(squashed), 1e-6).is_none());
        // No tolerance to hold it to.
        assert!(Turned::of(&Surface::Nurbs(good.clone()), f64::NAN).is_none());
        assert!(Turned::of(&Surface::Nurbs(good), 0.0).is_none());
    }
}
