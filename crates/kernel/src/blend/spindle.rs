//! A fillet whose ball comes nearer to the axis of its circular edge than
//! its radius: the face lies on a torus that reaches its own axis (a
//! spindle torus; a horn torus where the two are equal).
//!
//! `craft3d-geom`'s torus is a ring torus, and stays one: the whole
//! spindle surface passes through itself on its axis. The fillet face is
//! only the piece of it that the arc between the ball's two feet sweeps,
//! and that piece keeps clear of the axis (the feet lie on the faces
//! beside the rim, and the arc between them comes nearest the axis at a
//! foot: the point of the ball's circle nearest the axis lies in the arc
//! only where the rim itself would lie past the axis). So the face is
//! made as `kernel::revolve` makes an arc whose circle reaches the axis
//! and `craft3d-stepread` reads a spindle torus: the arc as an exact
//! rational quadratic B-spline, turned about the axis into an exact
//! rational B-spline surface of revolution (*The NURBS Book* §7.3, §8.1).
//! Its borders are circles about the axis, as a ring torus's are.
//!
//! Along an arc of a circle the tool is `revolve`'s, which makes that
//! surface for the part of a turn it sweeps. Round a whole circle
//! `revolve` would make the face in two halves; a blend face is one face,
//! so there the tool is made here: the section with the chord in place of
//! the arc, revolved (a cone, a plane or a cylinder between the two
//! circles the feet sweep), and the chord's face given the surface the
//! arc sweeps, which closes on itself round the axis
//! (`craft3d_geom::closure`) between the same two circles.

// `!(x > 0.0)` is deliberate: unlike `x <= 0.0` it is also true for NaN.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use super::carried::LazyProbe;
use super::{BlendError, Path, Plan, Reason, Tool, fit, line, lost, slope_of};
use crate::boolean::probe::{OnFace, Probe};
use crate::profile::detect_profiles;
use crate::revolve::{arcs_about, revolve};
use craft3d_geom::{NurbsSurface, Surface};
use craft3d_math::Portable;
use craft3d_math::{Frame, Tolerance, Vec3};
use craft3d_topo::{Body, FaceId};
use std::f64::consts::{PI, TAU};

/// The share of its radius within which a ball's centre is near the axis
/// for the tools of a chain ([`super::build`]): nearer, the cylinder of
/// the fillet that continues the arc's, carried on, crosses the arc's
/// face beside its border on the flat at so shallow an angle (along
/// `cos v = (c / ρ) tan²(u / 2)`) that the boolean of the two as
/// separate tools spends its whole allowance and fails. Measured
/// 2026-12-03 on a box rounded 2 and then on top: 0.9 s at a share of
/// 0.18, 3.7 s at 0.11, refused after 34 s at 0.053.
const SHALLOW: f64 = 0.1;

/// How many tolerances what a border leaves inside it has to stand clear
/// of the ball ([`near_axis`]). Within one tolerance the flat left is a
/// face in name only. The margin above that is for the boolean that cuts
/// the tool in, which has to tell that flat from the round face tangent
/// to it all round: measured on a rod's rim (2026-12-03, at three
/// scales), the fillet is built right from one tolerance on, in 5 s
/// there, 1 s at four tolerances, 0.4 s at eight, 0.2 s at sixteen and
/// 0.1 s at sixty-four (0.04 s far from the axis); and the search for
/// what fits builds just outside this band whenever a radius is too
/// large for a rim.
const NEAR_AXIS: f64 = 16.0;

/// Whether the border of a fillet of `radius` on a face across its rim, a
/// circle `from_axis` from the rim's axis, lies so close round the axis
/// that all it leaves of the face inside it is within [`NEAR_AXIS`] times
/// the tolerance `linear` of the ball itself: a ball of radius `r`
/// tangent to a face along a circle of radius `f` stands `f² / 2r` off
/// the face's flat on the axis (the sagitta; a cone's tip stands off
/// further). Not built ([`super::BlendError::NearAxis`]).
pub(super) fn near_axis(from_axis: f64, radius: f64, linear: f64) -> bool {
    // Not `<=` the other way: a NaN is near.
    !(from_axis * from_axis > NEAR_AXIS * 2.0 * radius * linear)
}

/// The radius at which a border comes that near the axis ([`near_axis`]),
/// where its foot lies `rim − nearer · radius` from the axis: the smaller
/// root of `(rim − nearer ρ)² = 2 k tol ρ`. `None` where the foot does
/// not come nearer the axis as the radius grows.
pub(super) fn band_radius(rim: f64, nearer: f64, linear: f64) -> Option<f64> {
    if !(nearer > 0.0 && rim > 0.0 && linear > 0.0) {
        return None;
    }
    let q = NEAR_AXIS * 2.0 * linear;
    let b = 2.0 * nearer * rim + q;
    let root = (b - (q * (4.0 * nearer * rim + q)).sqrt()) / (2.0 * nearer * nearer);
    (root.is_finite() && root > 0.0).then_some(root)
}

/// The section of a fillet along a circle, in the half-plane through the
/// axis: `[away from the axis, along it]`.
#[derive(Clone, Copy, Debug)]
pub(super) struct Meridian {
    /// The point of the rim.
    pub rim: [f64; 2],
    /// The ball's centre.
    pub centre: [f64; 2],
    /// The ball's radius.
    pub radius: f64,
    /// Where the ball touches the first and the second face.
    pub feet: [[f64; 2]; 2],
}

impl Meridian {
    /// Whether the ball's torus reaches its own axis while its centre
    /// lies off the axis, as `revolve` tells a ring torus from the
    /// surfaces it has no closed form for (`linear` clear of the axis),
    /// with half a tolerance to spare: a section this takes is never
    /// given to `revolve` as an arc, and one it leaves is a ring torus
    /// there whatever rounding does.
    pub(super) fn reaches_axis(&self, linear: f64) -> bool {
        self.centre[0] > linear && self.centre[0] - self.radius <= 1.5 * linear
    }

    /// Whether both feet keep clear of the axis by more than `linear`:
    /// the arc between them then does (module documentation).
    pub(super) fn clear_of_axis(&self, linear: f64) -> bool {
        self.feet.iter().all(|foot| foot[0] > linear)
    }

    /// Whether the ball's centre lies within [`SHALLOW`] of its radius
    /// from the axis.
    pub(super) fn shallow(&self) -> bool {
        !(self.centre[0] >= SHALLOW * self.radius)
    }
}

/// The surface the arc of `section` between its feet sweeps in a whole
/// turn about the z axis of `about` (whose x axis is where the turn
/// starts and ends): u round the axis in four rational quadratic quarter
/// turns, the last row of control points the first again, v along the
/// arc the short way round from one foot to the other.
pub(super) fn ring_surface(about: &Frame, section: &Meridian) -> Option<NurbsSurface> {
    let Meridian {
        centre,
        radius,
        feet,
        ..
    } = *section;
    let angle = |p: [f64; 2]| (p[1] - centre[1]).patan2(p[0] - centre[0]);
    let (a0, a1) = (angle(feet[0]), angle(feet[1]));
    let turn = (a1 - a0).rem_euclid(TAU);
    // Counter-clockwise from `first`, the short way round.
    let (begin, sweep, first, last) = if turn <= PI {
        (a0, turn, feet[0], feet[1])
    } else {
        (a1, TAU - turn, feet[1], feet[0])
    };
    // Not `<=`: a NaN sweeps nothing.
    if !(sweep > 0.0 && sweep < PI && radius > 0.0) {
        return None;
    }
    let arc = arcs_about(begin, sweep);
    let mut net: Vec<(f64, f64)> = arc
        .points
        .iter()
        .map(|&(x, y, _)| (centre[0] + radius * x, centre[1] + radius * y))
        .collect();
    *net.first_mut()? = (first[0], first[1]);
    *net.last_mut()? = (last[0], last[1]);
    let around = arcs_about(0.0, TAU);
    let mut ring = around.points;
    let start = *ring.first()?;
    *ring.last_mut()? = start;
    let mut control = Vec::with_capacity(ring.len() * net.len());
    let mut weights = Vec::with_capacity(ring.len() * net.len());
    for &(x, y, weight) in &ring {
        for (&(rho, z), own) in net.iter().zip(arc.points.iter().map(|p| p.2)) {
            control.push(about.point(rho * x, rho * y, z));
            weights.push(weight * own);
        }
    }
    if !control.iter().all(|p| p.is_finite()) {
        return None;
    }
    NurbsSurface::new(
        2,
        2,
        around.knots,
        arc.knots,
        ring.len(),
        net.len(),
        control,
        weights,
    )
    .ok()
}

/// The tool of a fillet round a whole circle whose ball's torus reaches
/// its own axis (module documentation): `sketch` is the plane the section
/// is drawn in (x away from the axis, y along it, as `revolve` takes it),
/// `about` the frame about the axis whose x axis lies in that plane.
pub(super) fn ring_tool(
    sketch: &Frame,
    about: &Frame,
    section: &Meridian,
    tolerance: &Tolerance,
) -> Result<Tool, BlendError> {
    let Meridian {
        rim,
        centre,
        feet: [p1, p2],
        ..
    } = *section;
    let chord = [line(0, rim, p1), line(1, p1, p2), line(2, p2, rim)];
    let profiles = detect_profiles(&chord, tolerance)?;
    let mut made = slope_of(revolve(
        &profiles,
        sketch,
        [0.0, 0.0],
        [0.0, 1.0],
        0.0,
        TAU,
        tolerance,
    )?)?;
    let surface = ring_surface(about, section).ok_or_else(lost)?;
    // Out of the tool is towards the ball's centre: the tool is what the
    // ball leaves of the corner.
    let ((u0, _), (v0, v1)) = surface.domain();
    let (point, du, dv) = surface.derivatives(u0, 0.5 * (v0 + v1));
    let towards = about.point(centre[0], 0.0, centre[1]) - point;
    let turned = du.cross(dv).dot(towards);
    if !(turned.is_finite() && turned != 0.0) {
        return Err(lost());
    }
    let face = made
        .body
        .faces
        .get_mut(made.slope.0 as usize)
        .ok_or_else(lost)?;
    face.surface = Surface::Nurbs(surface);
    face.reversed = turned < 0.0;
    Ok(made)
}

/// Places round a whole circle at which a border is looked at before
/// anything is built ([`no_room`]).
const AROUND: u32 = 32;

/// A whole circle's plan whose section is `section`: where its border on
/// the face on `side` passes, at [`AROUND`] places evenly round the axis.
fn border(plan: &Plan, section: &Meridian, side: usize) -> Vec<Vec3> {
    let (
        Path::Circle {
            centre,
            axis,
            radial,
            arc: None,
            ..
        },
        Some([rho, z]),
    ) = (&plan.path, section.feet.get(side))
    else {
        return Vec::new();
    };
    let onward = axis.cross(*radial);
    (0..AROUND)
        .map(|k| {
            let (sin, cos) = (TAU * f64::from(k) / f64::from(AROUND)).psin_cos();
            *centre + (*radial * cos + onward * sin) * *rho + *axis * *z
        })
        .collect()
}

/// What shows, before a tool is made, that a fillet round a whole circle
/// whose ball's torus reaches its own axis has no room: the plan, the
/// face and the refusal. Two things, each looked at in [`AROUND`] places
/// round the axis:
///
/// - a border that leaves its face (`Reason::FreeRunsOver`): the rim is
///   closed, so its face lies along it all round, and a border off the
///   face somewhere has crossed another edge of it, where the fillet
///   would have to run on over what lies beyond: a fillet face that
///   borders more than the two faces of its edge, which the check at the
///   end refuses;
/// - a border inside what another blend round a whole circle takes of a
///   face the two share (`Reason::Reaches`: two fillets that meet in the
///   middle of a face), nearer that blend's rim across the face than its
///   own border by more than the tolerance.
///
/// Both are necessary for a fillet and neither is sufficient: what
/// passes here is built and held to what a blend is as every blend is
/// (a border may leave its face between two of the places). It is here
/// for the cost of a refusal: the search for what fits builds a size
/// many times, and the boolean that would find the same costs a
/// thousand times this where its tool's face is a spline.
pub(super) fn no_room<'a, 'p>(
    body: &'a Body,
    plans: &'p [Plan],
    probe: &LazyProbe<'a>,
    tolerance: &Tolerance,
) -> Option<(&'p Plan, FaceId, Reason)> {
    let tol = tolerance.linear;
    let whole = |plan: &Plan| matches!(plan.path, Path::Circle { arc: None, .. });
    let sections: Vec<Option<Meridian>> = plans
        .iter()
        .map(|plan| {
            if whole(plan) {
                plan.meridian().ok().flatten()
            } else {
                None
            }
        })
        .collect();
    let reaches = |index: usize| {
        sections
            .get(index)
            .copied()
            .flatten()
            .is_some_and(|section| section.reaches_axis(tol))
    };
    if !(0..plans.len()).any(reaches) {
        return None;
    }
    let probe: &Probe<'a> = probe
        .get_or_init(|| Probe::new(body, tolerance).ok())
        .as_ref()?;
    for (index, plan) in plans.iter().enumerate() {
        let Some(section) = sections.get(index).copied().flatten() else {
            continue;
        };
        for (side, face) in plan.faces.into_iter().enumerate() {
            let places = border(plan, &section, side);
            if reaches(index)
                && places
                    .iter()
                    .any(|p| matches!(probe.on_face(face.0 as usize, *p), Ok(OnFace::Out)))
            {
                return Some((plan, face, Reason::FreeRunsOver));
            }
            for (other, there) in plans.iter().enumerate() {
                if other == index || !whole(there) || !(reaches(index) || reaches(other)) {
                    continue;
                }
                let Some(taken) = there.distance_on(face) else {
                    continue;
                };
                let Some(across) = there.faces.iter().position(|f| *f == face) else {
                    continue;
                };
                if places
                    .iter()
                    .any(|p| fit::across(body, there, across, *p) < taken - tol)
                {
                    return Some((plan, face, Reason::Reaches));
                }
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use craft3d_geom::closure::closes;

    /// A rod of radius 1 rounded `r`: the section of its rim at height 3.
    fn rim(r: f64) -> Meridian {
        Meridian {
            rim: [1.0, 3.0],
            centre: [1.0 - r, 3.0 - r],
            radius: r,
            feet: [[1.0 - r, 3.0], [1.0, 3.0 - r]],
        }
    }

    #[test]
    fn the_surface_is_the_balls_torus_and_closes_round_the_axis() {
        let about = Frame::new(Vec3::new(4.0, -2.0, 1.0), Vec3::new(1.0, 2.0, 2.0), Vec3::Y)
            .expect("a frame");
        for r in [0.5, 0.6, 0.75, 0.99] {
            let section = rim(r);
            assert!(section.reaches_axis(1e-6), "{r}");
            assert!(section.clear_of_axis(1e-6), "{r}");
            let surface = ring_surface(&about, &section).expect("a surface");
            let ((u0, u1), (v0, v1)) = surface.domain();
            for i in 0..=24 {
                for j in 0..=6 {
                    let u = u0 + (u1 - u0) * f64::from(i) / 24.0;
                    let v = v0 + (v1 - v0) * f64::from(j) / 6.0;
                    let (x, y, z) = about.local(surface.eval(u, v));
                    let rho = x.phypot(y);
                    // On the ball about the centre circle's point in its
                    // own half-plane, between the feet, to rounding:
                    // measured 2026-12-03 at 241 by 61 places of each of
                    // these four surfaces, at most 3.7e-15 off the torus
                    // and 2.0e-15 past a foot in this frame (coordinates
                    // up to 6; 1.8e-15 and 8.9e-16 in the world frame).
                    let off = (rho - section.centre[0]).phypot(z - section.centre[1]) - r;
                    assert!(off.abs() <= 1e-14, "{r}: {off:e} off the torus");
                    assert!(rho >= 1.0 - r - 1e-14 && z >= 3.0 - r - 1e-14, "{r}");
                }
            }
            assert_eq!(closes(&Surface::Nurbs(surface)), [true, false], "{r}");
        }
        // A ring torus is not taken, nor a ball about a point of the axis.
        assert!(!rim(0.4).reaches_axis(1e-6));
        assert!(!rim(1.0).reaches_axis(1e-6));
    }

    #[test]
    fn the_band_near_the_axis_starts_where_its_radius_says() {
        for (rim, nearer, tol) in [(1.0, 1.0, 1e-6), (0.5, 1.0, 1e-9), (2500.0, 1.618, 1e-3)] {
            let at = band_radius(rim, nearer, tol).expect("a radius");
            let foot = rim - nearer * at;
            // The sagitta of the ball over the border there: sixteen
            // tolerances.
            let sagitta = foot * foot / (2.0 * at);
            assert!(
                (sagitta - NEAR_AXIS * tol).abs() <= 1e-9 * NEAR_AXIS * tol,
                "{sagitta:e}"
            );
            assert!(near_axis(foot * (1.0 - 1e-9), at, tol));
            assert!(!near_axis(foot * (1.0 + 1e-9), at, tol));
        }
    }

    #[test]
    fn numbers_that_are_none_give_no_surface_and_no_radius() {
        let about = Frame::WORLD;
        for bad in [f64::NAN, f64::INFINITY, 0.0, -1.0] {
            let mut section = rim(0.6);
            section.radius = bad;
            assert!(ring_surface(&about, &section).is_none(), "{bad}");
        }
        for bad in [f64::NAN, 0.0, -1.0] {
            assert!(band_radius(bad, 1.0, 1e-6).is_none(), "{bad}");
            assert!(band_radius(1.0, bad, 1e-6).is_none(), "{bad}");
            assert!(band_radius(1.0, 1.0, bad).is_none(), "{bad}");
        }
        let mut section = rim(0.6);
        section.feet[0] = [f64::NAN, 3.0];
        assert!(ring_surface(&about, &section).is_none());
        // Feet at one place: no arc.
        let mut section = rim(0.6);
        section.feet[1] = section.feet[0];
        assert!(ring_surface(&about, &section).is_none());
        // A NaN is near the axis.
        assert!(near_axis(f64::NAN, 1.0, 1e-6));
    }
}
