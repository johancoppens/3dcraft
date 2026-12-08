//! Spline surfaces that are, exactly, a profile swept: a surface of
//! revolution (a profile curve turned about an axis) is the one kind
//! recognised so far (2026-12-07); an extrusion (a profile slid along a
//! direction) would be a second variant of [`Swept`].
//!
//! **What it is for.** Two spline faces that lie on one surface cannot be
//! told so by intersecting their surfaces: the distance between them is
//! zero over an area, which a march cannot trace (a pattern of a horn
//! sector about its own axis ran from 13 s to 21 minutes before it was
//! refused, `docs/design/booleans.md` › *Faces on one surface of
//! revolution*). Recognised as sweeps of one profile, they are one surface
//! by construction, and an operation may treat them as it treats two faces
//! on one plane or one torus.
//!
//! **The contract** a caller may lean on: [`swept`] answers `Some` only for
//! a net that *is* the sweep it returns, to rounding: every control point
//! lies within [`Revolution::bound`] of where the sweep puts it, and every
//! weight is the sweep's to a relative [`EXACT`]. The bound is [`EXACT`]
//! times the largest coordinate of the net, about four thousand units in
//! the last place of the numbers the net is made of: a net that the
//! kernel's revolution made (`craft3d_kernel::revolve`: each control point
//! of the profile turned through rational quadratic arcs of at most a
//! quarter turn each, the arcs' middle points at the corners of the
//! tangents, weighted by the cosine of half the arc) and then moved
//! rigidly any number of times is within a few units of it. A net that is
//! merely close to a sweep (a fit within the modelling tolerance, which is
//! millions of units in the last place) is not recognised, and `None` says
//! only that: not "not a sweep", but "not proven one". [`same_surface`]
//! answers `Some` only for two sweeps about one axis (each centre on the
//! other's axis, the directions parting from one line by less than the
//! bound over the profiles' reach), turned the same way round it or the
//! other (a mirror image in a plane through the axis), whose profiles are
//! one curve: one profile with one set of knots and weights in
//! proportion, or two arcs of one circle ([`Revolution::circle`]: the two
//! halves of a circle that touches the axis, each the revolution's own
//! arc), within the larger of the two bounds. Then the two surfaces lie on
//! one surface of revolution to rounding (each is a part of that curve
//! turned about the axis), and the answer says whether their normals agree
//! there: a surface's normal is its profile's right-hand normal in its own
//! half-plane (distance across, height along its own direction), so for
//! one profile they agree where the two are turned the same way, and for
//! two arcs of one circle where each runs counter-clockwise round it in
//! its own half-plane, or each clockwise (outward from the circle's
//! centre, or inward, whichever way the two are turned). A caller holds the
//! bound to its own tolerance before it leans on the answer (it is far
//! below any tolerance of a part near the origin, and grows with the
//! distance from it).
//!
//! **What is recognised**: the form the kernel's revolution makes, and
//! nothing looser: degree 2 across (`u`), one to four equal arcs (3, 5, 7
//! or 9 rows of control points) on the knots `0, 0, 0, 1/n, 1/n, …, 1, 1,
//! 1`, the arcs' middle rows weighted by one cosine times the end rows'
//! weights, which are each column's own; any degree and knots along the
//! profile (`v`). The axis is found from the column furthest from it (the
//! centre of its first arc's circle and that circle's normal), so a
//! surface whose every column is on the axis, or whose arcs are so short
//! that their circle does not fix the axis to rounding (less than about a
//! degree per arc), is not recognised. Hostile numbers (not finite, a
//! weight of zero or below, no rows) give `None`. The work is one pass
//! over the net.

// `!(x <= y)` is deliberate: unlike `x > y` it is also true for NaN, which
// is then not recognised.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use crate::NurbsSurface;
use craft3d_math::{Portable, Vec3};

/// How close, relative to the largest coordinate of a net, its control
/// points must be to the sweep (and weights to the sweep's, relatively)
/// for it to be recognised: about four thousand units in the last place.
pub const EXACT: f64 = 1e-12;

/// A spline surface proven to be a sweep of a profile ([`swept`]).
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum Swept {
    /// A profile turned about an axis.
    Revolution(Revolution),
}

/// A surface of revolution: the profile, given in the half-plane through
/// the axis and [`Revolution::reference`], turned counter-clockwise about
/// [`Revolution::direction`] through [`Revolution::sweep`].
#[derive(Clone, Debug, PartialEq)]
pub struct Revolution {
    /// A point of the axis (the centre of the circle the column furthest
    /// from the axis turns along): heights are measured from it.
    pub point: Vec3,
    /// The axis's unit direction; the surface's first parameter (`u`)
    /// turns counter-clockwise about it.
    pub direction: Vec3,
    /// The unit direction, square to the axis, where the turn starts
    /// (`u` at the start of its domain).
    pub reference: Vec3,
    /// The angle turned through, in radians: more than zero, at most a
    /// whole turn.
    pub sweep: f64,
    /// The profile's control points in order along `v`: each one's
    /// distance from the axis, its height along it from
    /// [`Revolution::point`], and its own weight.
    pub profile: Vec<(f64, f64, f64)>,
    /// The profile's degree and knots (the surface's along `v`).
    pub degree: usize,
    pub knots: Vec<f64>,
    /// The distance within which every control point lies of where the
    /// turn puts it: [`EXACT`] times the net's largest coordinate.
    pub bound: f64,
    /// The circle the profile is an arc of, when it is one exactly in the
    /// form the revolution makes of an arc (degree 2, one to four equal
    /// pieces on the knots of the turn, weights in the same pattern), in
    /// the half-plane: its centre's distance from the axis (negative on
    /// the far side of it) and height, its radius, and whether the profile
    /// runs counter-clockwise round it (distance across, height up).
    pub circle: Option<ProfileCircle>,
}

/// A circle in the half-plane of a [`Revolution`], with the way its
/// profile runs round it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProfileCircle {
    pub rho: f64,
    pub height: f64,
    pub radius: f64,
    pub counter_clockwise: bool,
}

impl Swept {
    /// The distance within which the net is this sweep.
    pub fn bound(&self) -> f64 {
        match self {
            Swept::Revolution(r) => r.bound,
        }
    }
}

/// What `surface` is proven to be a sweep of, if anything (see the module
/// documentation for what is recognised and how exactly).
pub fn swept(surface: &NurbsSurface) -> Option<Swept> {
    revolution(surface).map(Swept::Revolution)
}

/// Whether two sweeps are provably on one surface (the module
/// documentation), and if so whether their normals agree there: `None`
/// where it is not proven.
pub fn same_surface(a: &Swept, b: &Swept) -> Option<bool> {
    match (a, b) {
        (Swept::Revolution(a), Swept::Revolution(b)) => same_revolution(a, b),
    }
}

/// Whether `knots` are those of `arcs` equal arcs: `0, 0, 0`, each `k/n`
/// twice, `1, 1, 1`.
fn arc_knots(knots: &[f64], arcs: usize) -> bool {
    let mut expected = vec![0.0; 3];
    for k in 1..arcs {
        let knot = k as f64 / arcs as f64;
        expected.extend([knot, knot]);
    }
    expected.extend([1.0; 3]);
    knots.len() == expected.len()
        && knots
            .iter()
            .zip(&expected)
            .all(|(k, e)| (k - e).abs() <= EXACT)
}

/// The circle `profile` is an arc of, in the form the revolution makes of
/// an arc, to within `bound`; `largest` the size the bound is of.
fn circle_of(
    profile: &[(f64, f64, f64)],
    degree: usize,
    knots: &[f64],
    bound: f64,
    largest: f64,
) -> Option<ProfileCircle> {
    let n = profile.len();
    if degree != 2 || !(3..=9).contains(&n) || n.is_multiple_of(2) || !arc_knots(knots, (n - 1) / 2)
    {
        return None;
    }
    let &(_, _, own) = profile.first()?;
    let cosine = profile.get(1)?.2 / own;
    if !(cosine.is_finite() && cosine > 0.7 && cosine < 1.0) {
        return None;
    }
    for (j, &(_, _, w)) in profile.iter().enumerate() {
        let expected = if j.is_multiple_of(2) {
            own
        } else {
            own * cosine
        };
        if !((w - expected).abs() <= EXACT * own) {
            return None;
        }
    }
    let at = |j: usize| profile.get(j).map(|&(r, h, _)| [r, h]);
    let (p0, p1, p2) = (at(0)?, at(1)?, at(2)?);
    let chord = (p2[0] - p0[0]).phypot(p2[1] - p0[1]);
    if !(chord > 1e-6 * largest) {
        return None;
    }
    let mid = [0.5 * (p0[0] + p2[0]), 0.5 * (p0[1] + p2[1])];
    let out = [p1[0] - mid[0], p1[1] - mid[1]];
    let length = out[0].phypot(out[1]);
    if !(length > 0.0) {
        return None;
    }
    let half = cosine.pacos();
    let radius = 0.5 * chord / half.psin();
    let centre = [
        mid[0] - out[0] / length * radius * cosine,
        mid[1] - out[1] / length * radius * cosine,
    ];
    let turn =
        (p0[0] - centre[0]) * (p2[1] - centre[1]) - (p0[1] - centre[1]) * (p2[0] - centre[0]);
    let counter_clockwise = turn > 0.0;
    let sense = if counter_clockwise { 1.0 } else { -1.0 };
    let start = (p0[1] - centre[1]).patan2(p0[0] - centre[0]);
    for j in 0..n {
        let (sin, cos) = (start + sense * half * j as f64).psin_cos();
        let reach = if j.is_multiple_of(2) {
            radius
        } else {
            radius / cosine
        };
        let p = at(j)?;
        let off = (p[0] - centre[0] - reach * cos).phypot(p[1] - centre[1] - reach * sin);
        if !(off <= bound) {
            return None;
        }
    }
    Some(ProfileCircle {
        rho: centre[0],
        height: centre[1],
        radius,
        counter_clockwise,
    })
}

fn revolution(s: &NurbsSurface) -> Option<Revolution> {
    let (degree_u, degree_v) = s.degrees();
    let (rows, columns) = s.counts();
    if degree_u != 2 || columns == 0 || !(3..=9).contains(&rows) || rows.is_multiple_of(2) {
        return None;
    }
    let arcs = (rows - 1) / 2;
    // The knots across: 0, 0, 0, then each k/n twice, then 1, 1, 1.
    if !arc_knots(s.knots_u(), arcs) {
        return None;
    }
    let ctrl = s.control_points();
    let weights = s.weights();
    let point = |i: usize, j: usize| ctrl.get(i.checked_mul(columns)?.checked_add(j)?).copied();
    let weight = |i: usize, j: usize| {
        weights
            .get(i.checked_mul(columns)?.checked_add(j)?)
            .copied()
    };
    let largest = ctrl
        .iter()
        .map(|p| p.x.abs().max(p.y.abs()).max(p.z.abs()))
        .fold(0.0_f64, f64::max);
    if !(largest.is_finite() && largest > 0.0) || !ctrl.iter().all(|p| p.is_finite()) {
        return None;
    }
    let bound = EXACT * largest;
    // The cosine of half an arc, from the weights: the middle rows' are
    // the end rows' times it, column by column.
    let cosine = weight(1, 0)? / weight(0, 0)?;
    if !(cosine.is_finite() && cosine > 0.7 && cosine < 1.0) {
        return None;
    }
    for j in 0..columns {
        let own = weight(0, j)?;
        if !(own.is_finite() && own > 0.0) {
            return None;
        }
        for i in 0..rows {
            let expected = if i.is_multiple_of(2) {
                own
            } else {
                own * cosine
            };
            if !((weight(i, j)? - expected).abs() <= EXACT * own) {
                return None;
            }
        }
    }
    let half = cosine.pacos();
    let sine = half.psin();
    // The column whose first arc has the longest chord: its circle fixes
    // the axis best.
    let mut widest: Option<(usize, f64)> = None;
    for j in 0..columns {
        let chord = point(0, j)?.distance(point(2, j)?);
        if widest.is_none_or(|(_, w)| chord > w) {
            widest = Some((j, chord));
        }
    }
    let (j, chord) = widest?;
    if !(chord > 1e-6 * largest) {
        return None;
    }
    let (p0, p1, p2) = (point(0, j)?, point(1, j)?, point(2, j)?);
    let mid = (p0 + p2) * 0.5;
    let towards = (p1 - mid).normalized()?;
    let radius = 0.5 * chord / sine;
    let centre = mid - towards * (radius * cosine);
    let direction = (p0 - centre).cross(p2 - centre).normalized()?;
    let reference = (p0 - centre).normalized()?;
    let onward = direction.cross(reference);
    // The profile, from the first row.
    let mut profile = Vec::with_capacity(columns);
    for j in 0..columns {
        let q = point(0, j)? - centre;
        let height = q.dot(direction);
        let radial = q - direction * height;
        let rho = radial.dot(reference);
        if !((radial - reference * rho).length() <= bound && rho >= -bound) {
            return None;
        }
        profile.push((rho.max(0.0), height, weight(0, j)?));
    }
    // Every control point where the turn puts it.
    for i in 0..rows {
        let (sin, cos) = (half * i as f64).psin_cos();
        let out = if i.is_multiple_of(2) {
            1.0
        } else {
            1.0 / cosine
        };
        let along = reference * cos + onward * sin;
        for (j, &(rho, height, _)) in profile.iter().enumerate() {
            let at = centre + direction * height + along * (rho * out);
            if !(point(i, j)?.distance(at) <= bound) {
                return None;
            }
        }
    }
    Some(Revolution {
        point: centre,
        direction,
        reference,
        sweep: 2.0 * half * arcs as f64,
        degree: degree_v,
        circle: circle_of(&profile, degree_v, s.knots_v(), bound, largest),
        knots: s.knots_v().to_vec(),
        profile,
        bound,
    })
}

fn same_revolution(a: &Revolution, b: &Revolution) -> Option<bool> {
    let bound = a.bound.max(b.bound);
    if !bound.is_finite() {
        return None;
    }
    // One axis: each centre on the other's axis, the directions parting
    // from one line by less than the bound over the profiles' reach; turned
    // the same way round it, or the other (a mirror image in a plane
    // through the axis).
    let along = a.direction.dot(b.direction);
    if !(along.abs() > 0.5) {
        return None;
    }
    let same_way = along > 0.0;
    let off = |p: Vec3, r: &Revolution| {
        let q = p - r.point;
        (q - r.direction * q.dot(r.direction)).length()
    };
    if !(off(b.point, a) <= bound && off(a.point, b) <= bound) {
        return None;
    }
    let reach = a
        .profile
        .iter()
        .chain(&b.profile)
        .map(|&(rho, height, _)| rho.abs() + height.abs())
        .fold(0.0_f64, f64::max)
        + a.point.distance(b.point);
    if !(a.direction.cross(b.direction).length() * reach <= bound) {
        return None;
    }
    // A point given in b's half-plane where its turn starts, measured about
    // a's axis: its height, its distance across in that half-plane, and how
    // far it lies out of it.
    let about_a = |rho: f64, height: f64| {
        let q = b.point + b.direction * height + b.reference * rho - a.point;
        let up = q.dot(a.direction);
        let radial = q - a.direction * up;
        let across = radial.dot(b.reference);
        (across, up, (radial - b.reference * across).length())
    };
    // Two arcs of one circle: one surface, the normals agreeing where the
    // arcs run the same way round it, each in its own half-plane (the
    // normal of each points out of the circle where it runs
    // counter-clockwise there, whichever way it is turned).
    if let (Some(ca), Some(cb)) = (&a.circle, &b.circle) {
        let (rho, height, out) = about_a(cb.rho, cb.height);
        return ((rho - ca.rho).abs() <= bound
            && (height - ca.height).abs() <= bound
            && out <= bound
            && (cb.radius - ca.radius).abs() <= bound)
            .then_some(ca.counter_clockwise == cb.counter_clockwise);
    }
    // One profile: b's control points are a's, with one set of knots, the
    // weights in one proportion; the normals agree where the two are turned
    // the same way (turned the other way, the height along b's own
    // direction runs against a's, and its right-hand normal with it).
    if a.degree != b.degree || a.knots.len() != b.knots.len() || a.profile.len() != b.profile.len()
    {
        return None;
    }
    let span = a
        .knots
        .iter()
        .chain(&b.knots)
        .fold(0.0_f64, |m, k| m.max(k.abs()))
        .max(1.0);
    if a.knots
        .iter()
        .zip(&b.knots)
        .any(|(x, y)| !((x - y).abs() <= EXACT * span))
    {
        return None;
    }
    let (&(_, _, wa0), &(_, _, wb0)) = (a.profile.first()?, b.profile.first()?);
    let ratio = wb0 / wa0;
    if !(ratio.is_finite() && ratio > 0.0) {
        return None;
    }
    a.profile
        .iter()
        .zip(&b.profile)
        .all(|(&(rho_a, height_a, wa), &(rho_b, height_b, wb))| {
            let (rho, height, out) = about_a(rho_b, height_b);
            (height - height_a).abs() <= bound
                && (rho - rho_a).abs() <= bound
                && out <= bound
                && (wb - ratio * wa).abs() <= EXACT * wb.abs()
        })
        .then_some(same_way)
}

/// Whether two spline surfaces are proven one surface from their nets
/// alone, and to within what distance (2026-12-08; the user: a boolean,
/// which holds two spline faces taken as one surface from its grid of
/// samples to each other sample by sample unless this proves them one):
///
/// - **one net**: the same degrees and knots, the weights in one
///   proportion, every control point of one within the bound of the
///   other's (a face against a part of itself);
/// - **one surface of revolution**: [`same_surface`] of the two
///   [`Revolution`]s;
/// - **one extrusion**: each net of degree 1 with two control points one
///   way, the step from the first to the second the same at every control
///   point (a profile slid along a direction, as the kernel's extrusion
///   makes it), the two steps along one direction, the profiles (the
///   first rows) of one degree, knots and weights in proportion, and one
///   profile the other's slid along that direction by one amount at every
///   control point (copies of an extruded face moved along it).
///
/// `Some(bound)`: every point of either surface lies on the other's
/// surface (extended as its construction extends it: the whole turn, the
/// whole line of the slide) to within `bound`, [`EXACT`] times the nets'
/// largest coordinate. `None`: not proven, which is not a disproof.
pub fn one_surface_exactly(a: &NurbsSurface, b: &NurbsSurface) -> Option<f64> {
    let largest = a
        .control_points()
        .iter()
        .chain(b.control_points())
        .map(|p| p.x.abs().max(p.y.abs()).max(p.z.abs()))
        .fold(0.0_f64, f64::max);
    let bound = EXACT * largest;
    if !(bound.is_finite() && bound > 0.0) {
        return None;
    }
    if one_net(a, b, bound) {
        return Some(bound);
    }
    if let (Some(Swept::Revolution(ra)), Some(Swept::Revolution(rb))) = (swept(a), swept(b))
        && same_surface(
            &Swept::Revolution(ra.clone()),
            &Swept::Revolution(rb.clone()),
        )
        .is_some()
    {
        return Some(bound.max(ra.bound).max(rb.bound));
    }
    one_extrusion(a, b, bound).then_some(bound)
}

/// Whether two lists of knots are one, to [`EXACT`] of their span.
fn same_knots(a: &[f64], b: &[f64]) -> bool {
    if a.len() != b.len() {
        return false;
    }
    // To the knot vectors' span, not the knots' size (the review of
    // spline-on-spline, R1-2: knots near 1e6 with spans of 1e-4 were
    // matched to a hundredth of a span, nets 3.3e-3 apart proven one).
    let spread = |k: &[f64]| match (k.first(), k.last()) {
        (Some(first), Some(last)) => (last - first).abs(),
        _ => 0.0,
    };
    let span = spread(a).max(spread(b));
    span.is_finite() && a.iter().zip(b).all(|(x, y)| (x - y).abs() <= EXACT * span)
}

/// Whether `b`'s weights are `a`'s in one proportion, to [`EXACT`].
fn weights_in_proportion(a: &[f64], b: &[f64]) -> bool {
    let (Some(&wa), Some(&wb)) = (a.first(), b.first()) else {
        return false;
    };
    let ratio = wb / wa;
    a.len() == b.len()
        && ratio.is_finite()
        && ratio > 0.0
        && a.iter()
            .zip(b)
            .all(|(&x, &y)| (y - ratio * x).abs() <= EXACT * y.abs())
}

/// One net, to `bound` ([`one_surface_exactly`]).
fn one_net(a: &NurbsSurface, b: &NurbsSurface, bound: f64) -> bool {
    a.degrees() == b.degrees()
        && a.counts() == b.counts()
        && same_knots(a.knots_u(), b.knots_u())
        && same_knots(a.knots_v(), b.knots_v())
        && weights_in_proportion(a.weights(), b.weights())
        && a.control_points().len() == b.control_points().len()
        && a.control_points()
            .iter()
            .zip(b.control_points())
            .all(|(p, q)| p.distance(*q) <= bound)
}

/// A net that is a profile slid along a direction: degree 1 with two
/// control points along `u` (`true`) or `v` (`false`), the step from the
/// first to the second the same at every control point and the weights the
/// same; the step, the profile's control points and weights, degree and
/// knots.
struct Slide {
    step: Vec3,
    profile: Vec<Vec3>,
    weights: Vec<f64>,
    degree: usize,
    knots: Vec<f64>,
}

fn slide(s: &NurbsSurface, bound: f64) -> Option<Slide> {
    let (du, dv) = s.degrees();
    let (nu, nv) = s.counts();
    let points = s.control_points();
    let weights = s.weights();
    // The two rows, as (index of the first, index of the second) for each
    // control point of the profile, with the profile's degree and knots.
    let (pairs, degree, knots): (Vec<(usize, usize)>, usize, &[f64]) = if du == 1 && nu == 2 {
        ((0..nv).map(|j| (j, nv + j)).collect(), dv, s.knots_v())
    } else if dv == 1 && nv == 2 {
        (
            (0..nu).map(|i| (2 * i, 2 * i + 1)).collect(),
            du,
            s.knots_u(),
        )
    } else {
        return None;
    };
    let &(f0, s0) = pairs.first()?;
    let step = *points.get(s0)? - *points.get(f0)?;
    if !(step.length() > 1e6 * bound) {
        return None;
    }
    let mut profile = Vec::with_capacity(pairs.len());
    let mut profile_weights = Vec::with_capacity(pairs.len());
    for &(first, second) in &pairs {
        let (p, q) = (*points.get(first)?, *points.get(second)?);
        let (w, x) = (*weights.get(first)?, *weights.get(second)?);
        if (q - p - step).length() > bound || (x - w).abs() > EXACT * w.abs() {
            return None;
        }
        profile.push(p);
        profile_weights.push(w);
    }
    Some(Slide {
        step,
        profile,
        weights: profile_weights,
        degree,
        knots: knots.to_vec(),
    })
}

/// One extrusion, to `bound` ([`one_surface_exactly`]).
fn one_extrusion(a: &NurbsSurface, b: &NurbsSurface, bound: f64) -> bool {
    let (Some(sa), Some(sb)) = (slide(a, bound), slide(b, bound)) else {
        return false;
    };
    let Some(along) = sa.step.normalized() else {
        return false;
    };
    let reach = sa
        .profile
        .iter()
        .chain(&sb.profile)
        .map(|p| p.length())
        .fold(0.0_f64, f64::max)
        + sa.step.length()
        + sb.step.length();
    let Some(other) = sb.step.normalized() else {
        return false;
    };
    if !(along.cross(other).length() * reach <= bound) {
        return false;
    }
    if sa.degree != sb.degree
        || !same_knots(&sa.knots, &sb.knots)
        || !weights_in_proportion(&sa.weights, &sb.weights)
        || sa.profile.len() != sb.profile.len()
    {
        return false;
    }
    let (Some(&a0), Some(&b0)) = (sa.profile.first(), sb.profile.first()) else {
        return false;
    };
    let shift = b0 - a0;
    // Slid along the direction only.
    if !((shift - along * shift.dot(along)).length() <= bound) {
        return false;
    }
    sa.profile
        .iter()
        .zip(&sb.profile)
        .all(|(&p, &q)| (q - p - shift).length() <= bound)
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::indexing_slicing)]

    use super::*;
    use craft3d_math::{Frame, Transform};
    use std::f64::consts::{FRAC_PI_2, PI, TAU};

    /// The net the kernel's revolution makes (`craft3d_kernel::revolve` ›
    /// `spline_surface`, `arcs_about`): the profile `(rho, height,
    /// weight)` with `knots` turned in `frame` (its z the axis) from
    /// `from` through `turn`.
    fn turned(
        frame: &Frame,
        profile: &[(f64, f64, f64)],
        degree: usize,
        knots: Vec<f64>,
        from: f64,
        turn: f64,
    ) -> NurbsSurface {
        let arcs = if turn > 1.5 * PI + 1e-9 {
            4_u8
        } else if turn > PI + 1e-9 {
            3
        } else if turn > FRAC_PI_2 + 1e-9 {
            2
        } else {
            1
        };
        let half = turn / (2.0 * f64::from(arcs));
        let cosine = half.pcos();
        let mut ring = Vec::new();
        for k in 0..=2 * arcs {
            let (sin, cos) = (from + half * f64::from(k)).psin_cos();
            ring.push(if k.is_multiple_of(2) {
                (cos, sin, 1.0)
            } else {
                (cos / cosine, sin / cosine, cosine)
            });
        }
        let mut knots_u = vec![0.0; 3];
        for k in 1..arcs {
            let knot = f64::from(k) / f64::from(arcs);
            knots_u.extend([knot, knot]);
        }
        knots_u.extend([1.0; 3]);
        let (mut ctrl, mut weights) = (Vec::new(), Vec::new());
        for &(x, y, w) in &ring {
            for &(rho, height, own) in profile {
                ctrl.push(frame.point(rho * x, rho * y, height));
                weights.push(w * own);
            }
        }
        NurbsSurface::new(
            2,
            degree,
            knots_u,
            knots,
            ring.len(),
            profile.len(),
            ctrl,
            weights,
        )
        .unwrap()
    }

    /// A half circle of radius 5 about (5, 0) touching the axis at its
    /// start, as the rational quadratic the revolution makes of an arc.
    fn horn_half() -> (Vec<(f64, f64, f64)>, usize, Vec<f64>) {
        let w = (PI / 4.0).pcos();
        (
            vec![
                (0.0, 0.0, 1.0),
                (0.0, -5.0, w),
                (5.0, -5.0, 1.0),
                (10.0, -5.0, w),
                (10.0, 0.0, 1.0),
            ],
            2,
            vec![0.0, 0.0, 0.0, 0.5, 0.5, 1.0, 1.0, 1.0],
        )
    }

    fn frames() -> Vec<Frame> {
        vec![
            Frame::WORLD,
            Frame::new(
                Vec3::new(30.0, -20.0, 50.0),
                Vec3::new(1.0, 2.0, 3.0),
                Vec3::new(1.0, 0.0, 0.2),
            )
            .unwrap(),
        ]
    }

    /// Every sweep the revolution makes is recognised, with its axis, its
    /// start, its angle and its profile, at three scales and in a turned
    /// frame; and turned or moved copies are one surface, mirrored ones and
    /// other profiles are not.
    #[test]
    fn a_turned_profile_is_recognised_and_its_copies_are_one_surface() {
        for k in [1e-3, 1.0, 1e3] {
            for frame in frames() {
                let frame = Frame::new(frame.origin() * k, frame.z(), frame.x()).unwrap();
                let (profile, degree, knots) = horn_half();
                let profile: Vec<_> = profile.iter().map(|&(r, h, w)| (r * k, h * k, w)).collect();
                for (from, turn) in [
                    (0.0, 0.3),
                    (0.0, FRAC_PI_2),
                    (-0.7, PI),
                    (2.0, 4.5),
                    (0.0, TAU),
                ] {
                    let s = turned(&frame, &profile, degree, knots.clone(), from, turn);
                    let Some(Swept::Revolution(r)) = swept(&s) else {
                        panic!("scale {k}, {from}..{turn}: not recognised");
                    };
                    assert!(r.direction.dot(frame.z()) > 1.0 - 1e-12, "{r:?}");
                    assert!(
                        (r.sweep - turn).abs() <= 1e-12 * TAU,
                        "{} vs {turn}",
                        r.sweep
                    );
                    let start = frame.vector(from.pcos(), from.psin(), 0.0);
                    assert!(r.reference.dot(start) > 1.0 - 1e-12);
                    for ((rho, h, w), (rho0, h0, w0)) in r.profile.iter().zip(&profile) {
                        let height0 = h0 - (r.point - frame.origin()).dot(frame.z());
                        assert!(
                            (rho - rho0).abs() <= 1e-11 * k && (h - height0).abs() <= 1e-11 * k
                        );
                        assert!((w - w0).abs() <= 1e-15);
                    }
                    let a = Swept::Revolution(r);
                    // Turned about its own axis, or the whole moved: one
                    // surface; so is the same profile turned from elsewhere.
                    let about =
                        Transform::rotation_about(frame.origin(), frame.z(), 1.234).unwrap();
                    let moved = Transform::rotation_about(
                        Vec3::new(3.0, 4.0, 5.0) * k,
                        Vec3::new(0.3, -1.0, 0.2),
                        0.77,
                    )
                    .unwrap()
                    .then(&Transform::translation(Vec3::new(-7.0, 2.0, 9.0) * k));
                    let copy = swept(&s.transformed(&about).unwrap()).unwrap();
                    assert_eq!(
                        same_surface(&a, &copy),
                        Some(true),
                        "scale {k}, {from}..{turn}"
                    );
                    let other_turn =
                        turned(&frame, &profile, degree, knots.clone(), from + 1.0, 0.9);
                    assert_eq!(same_surface(&a, &swept(&other_turn).unwrap()), Some(true));
                    let both_moved = (
                        swept(&s.transformed(&moved).unwrap()).unwrap(),
                        swept(&other_turn.transformed(&moved).unwrap()).unwrap(),
                    );
                    assert_eq!(same_surface(&both_moved.0, &both_moved.1), Some(true));
                    // Mirrored in a plane through the axis (turned the
                    // other way): one surface, the normals opposite.
                    let mirror = Transform::mirror(frame.origin(), frame.y()).unwrap();
                    let mirrored = swept(&s.transformed(&mirror).unwrap()).unwrap();
                    assert_eq!(same_surface(&a, &mirrored), Some(false));
                    assert_eq!(same_surface(&mirrored, &a), Some(false));
                    // Not one surface: a profile moved by a hundred
                    // bounds, the axis moved or tilted.
                    let nudged: Vec<_> = profile
                        .iter()
                        .map(|&(r, h, w)| (r, h + 1e-10 * k * 100.0, w))
                        .collect();
                    let nudged =
                        swept(&turned(&frame, &nudged, degree, knots.clone(), from, turn)).unwrap();
                    assert_eq!(same_surface(&a, &nudged), None, "scale {k}");
                    let shifted = Transform::translation(frame.x() * (1e-8 * k));
                    assert_eq!(
                        same_surface(&a, &swept(&s.transformed(&shifted).unwrap()).unwrap()),
                        None
                    );
                    let tilted =
                        Transform::rotation_about(frame.origin(), frame.x(), 1e-7).unwrap();
                    assert_eq!(
                        same_surface(&a, &swept(&s.transformed(&tilted).unwrap()).unwrap()),
                        None
                    );
                    // The other half of the circle, run the same way round
                    // it: one surface, the normals agreeing; run the other
                    // way, the normals opposite.
                    let w = (PI / 4.0).pcos();
                    let upper: Vec<_> = [
                        (10.0, 0.0, 1.0),
                        (10.0, 5.0, w),
                        (5.0, 5.0, 1.0),
                        (0.0, 5.0, w),
                        (0.0, 0.0, 1.0),
                    ]
                    .iter()
                    .map(|&(r, h, w)| (r * k, h * k, w))
                    .collect();
                    let upper = swept(&turned(
                        &frame,
                        &upper,
                        degree,
                        knots.clone(),
                        from + 0.5,
                        1.0,
                    ))
                    .unwrap();
                    assert_eq!(same_surface(&a, &upper), Some(true), "scale {k}");
                    let backwards: Vec<_> = profile.iter().rev().copied().collect();
                    let backwards = swept(&turned(
                        &frame,
                        &backwards,
                        degree,
                        knots.clone(),
                        from,
                        turn,
                    ))
                    .unwrap();
                    assert_eq!(same_surface(&a, &backwards), Some(false), "scale {k}");
                    // A cubic profile (one profile, no circle): turned
                    // about its axis, one surface, the normals agreeing;
                    // mirrored, the normals opposite.
                    let cubic: Vec<_> = [
                        (1.0, 0.0, 1.0),
                        (3.0, 1.0, 1.0),
                        (2.0, 3.0, 1.0),
                        (4.0, 5.0, 1.0),
                    ]
                    .iter()
                    .map(|&(r, h, w)| (r * k, h * k, w))
                    .collect();
                    let clamped = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
                    let spun = turned(&frame, &cubic, 3, clamped, from, turn);
                    let c = swept(&spun).unwrap();
                    assert!(matches!(&c, Swept::Revolution(r) if r.circle.is_none()));
                    let spun_copy = swept(&spun.transformed(&about).unwrap()).unwrap();
                    assert_eq!(same_surface(&c, &spun_copy), Some(true), "scale {k}");
                    let spun_mirror = swept(&spun.transformed(&mirror).unwrap()).unwrap();
                    assert_eq!(same_surface(&c, &spun_mirror), Some(false), "scale {k}");
                    assert_eq!(same_surface(&a, &c), None, "scale {k}");
                }
            }
        }
    }

    /// What is not the revolution's net is not recognised: another degree
    /// across, other knots, weights out of proportion, a point off its
    /// circle, every column on the axis, and hostile numbers.
    #[test]
    fn what_is_not_exactly_a_revolution_is_not_recognised() {
        let (profile, degree, knots) = horn_half();
        let s = turned(
            &Frame::WORLD,
            &profile,
            degree,
            knots.clone(),
            0.0,
            FRAC_PI_2,
        );
        assert!(swept(&s).is_some());
        let (rows, columns) = s.counts();
        let rebuilt = |ctrl: Vec<Vec3>, weights: Vec<f64>, knots_u: Vec<f64>| {
            NurbsSurface::new(
                2,
                degree,
                knots_u,
                knots.clone(),
                rows,
                columns,
                ctrl,
                weights,
            )
            .ok()
        };
        let (ctrl, weights, knots_u) = (
            s.control_points().to_vec(),
            s.weights().to_vec(),
            s.knots_u().to_vec(),
        );
        // A point a hundred bounds off.
        let mut off = ctrl.clone();
        off[columns + 2].z += 1e-10 * 10.0;
        assert!(
            rebuilt(off, weights.clone(), knots_u.clone())
                .and_then(|s| swept(&s))
                .is_none()
        );
        // A middle weight out of proportion.
        let mut heavy = weights.clone();
        heavy[columns + 1] *= 1.0 + 1e-9;
        assert!(
            rebuilt(ctrl.clone(), heavy, knots_u.clone())
                .and_then(|s| swept(&s))
                .is_none()
        );
        // Other knots across.
        let mut other = knots_u.clone();
        other[0] = -0.1;
        other[1] = -0.1;
        other[2] = -0.1;
        assert!(
            rebuilt(ctrl.clone(), weights.clone(), other)
                .and_then(|s| swept(&s))
                .is_none()
        );
        // Every column on the axis.
        let on_axis: Vec<_> = profile.iter().map(|&(_, h, w)| (0.0, h, w)).collect();
        let flat = turned(
            &Frame::WORLD,
            &on_axis,
            degree,
            knots.clone(),
            0.0,
            FRAC_PI_2,
        );
        assert!(swept(&flat).is_none());
        // A plain patch of degree 3 across.
        let cubic = NurbsSurface::new(
            3,
            1,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            4,
            2,
            (0..8)
                .map(|i| Vec3::new(f64::from(i), f64::from(i % 3), 0.0))
                .collect(),
            vec![1.0; 8],
        )
        .unwrap();
        assert!(swept(&cubic).is_none());
    }

    /// [`one_surface_exactly`]: one net, a copy turned about its axis (a
    /// revolution), a copy of an extrusion slid along it, proven; the same
    /// net nudged by a hundred bounds, an extrusion slid across, a
    /// revolution on another axis, not.
    #[test]
    /// The review of spline-on-spline (2026-12-08, R1-2): a zigzag profile
    /// of 40 control points slid along z, its knots 1e6 + 1e-4 i, against
    /// the same net with knot 19 moved 9e-7 (the surfaces part by 3.3e-3,
    /// by brute force) was proven one surface: the knots were compared to
    /// a trillionth of their size, a hundredth of a span here; now to a
    /// trillionth of their span. The same net is one.
    #[test]
    fn knots_far_from_zero_are_compared_to_their_span() {
        let net = |offset: f64, by: f64| {
            let (n, h) = (40_usize, 1e-4);
            let spans = n - 2;
            let mut knots = vec![offset; 3];
            for i in 1..spans {
                let k = offset + h * i as f64;
                knots.push(if i == 19 { k + by } else { k });
            }
            knots.extend([offset + h * spans as f64; 3]);
            let mut points = Vec::new();
            for i in 0..n {
                let y = if i % 2 == 0 { 1.0 } else { -1.0 };
                points.push(Vec3::new(0.1 * i as f64, y, 0.0));
                points.push(Vec3::new(0.1 * i as f64, y, 1.0));
            }
            NurbsSurface::new(
                2,
                1,
                knots,
                vec![0.0, 0.0, 1.0, 1.0],
                n,
                2,
                points,
                vec![1.0; 2 * n],
            )
            .unwrap()
        };
        for offset in [0.0, 1e4, 1e6] {
            let a = net(offset, 0.0);
            assert!(
                one_surface_exactly(&a, &net(offset, 0.0)).is_some(),
                "{offset}"
            );
            assert!(
                one_surface_exactly(&a, &net(offset, 9e-7)).is_none(),
                "{offset}"
            );
            assert!(
                one_surface_exactly(&a, &net(offset, 3e-7)).is_none(),
                "{offset}"
            );
        }
    }

    fn nets_proven_one_surface_and_not() {
        let (profile, degree, knots) = horn_half();
        let s = turned(
            &Frame::WORLD,
            &profile,
            degree,
            knots.clone(),
            0.0,
            FRAC_PI_2,
        );
        assert!(one_surface_exactly(&s, &s.clone()).is_some());
        let about = Transform::rotation_about(Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0), 0.4).unwrap();
        assert!(one_surface_exactly(&s, &s.transformed(&about).unwrap()).is_some());
        let tilted = Transform::rotation_about(Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0), 0.4).unwrap();
        assert!(one_surface_exactly(&s, &s.transformed(&tilted).unwrap()).is_none());
        let mut nudged = s.control_points().to_vec();
        nudged[3].z += 1e-10;
        let nudged = NurbsSurface::new(
            2,
            degree,
            s.knots_u().to_vec(),
            knots.clone(),
            s.counts().0,
            s.counts().1,
            nudged,
            s.weights().to_vec(),
        )
        .unwrap();
        assert!(one_surface_exactly(&s, &nudged).is_none());
        // An extrusion: a cubic profile in the plane z = 0 slid up by 3.
        for k in [1e-3, 1.0, 1e3] {
            let profile = [
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 2.0, 0.0),
                Vec3::new(3.0, -1.0, 0.0),
                Vec3::new(4.0, 1.0, 0.0),
                Vec3::new(6.0, 0.5, 0.0),
            ];
            let up = Vec3::new(0.0, 0.0, 3.0 * k);
            let wall = |by: Vec3| {
                let mut points = Vec::new();
                for p in profile {
                    points.push(p * k + by);
                    points.push(p * k + by + up);
                }
                NurbsSurface::new(
                    3,
                    1,
                    vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0],
                    vec![0.0, 0.0, 1.0, 1.0],
                    5,
                    2,
                    points,
                    vec![1.0; 10],
                )
                .unwrap()
            };
            let a = wall(Vec3::ZERO);
            assert!(one_surface_exactly(&a, &wall(Vec3::new(0.0, 0.0, 1.7 * k))).is_some());
            assert!(one_surface_exactly(&a, &wall(Vec3::new(0.0, 0.0, -2.5 * k))).is_some());
            assert!(one_surface_exactly(&a, &wall(Vec3::new(1e-6 * k, 0.0, 1.7 * k))).is_none());
            assert!(one_surface_exactly(&a, &wall(Vec3::new(0.0, 0.3 * k, 0.0))).is_none());
        }
    }
}
