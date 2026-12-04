//! A chamfer built in place is refused where it is shown to pass through
//! a face beside its edge.
//!
//! **The rule.** A chamfer cuts a convex corner off and fills a concave
//! one: in each plane across the edge it changes the region bounded by
//! the two faces' traces from the edge to their feet and the segment
//! between the feet. That region is a chamfer's where neither face runs
//! into it: it is not where a trace crosses the segment between the feet
//! (a pipe chamfered far along it, the overhanging nose of an ogee, a cone
//! near its narrow end: the face between the edge and its foot lies on
//! the far side of the chamfer face, in what the chamfer should leave), or
//! where the face beyond its foot runs back into the region between the
//! feet (it comes to its foot from past the segment's line and goes on to
//! the edge's side: the face that stays lies on the chamfer's side of the
//! chamfer face), and what the construction builds then takes material
//! from the face it should only fill against (or adds to one it should
//! only cut). A trace that goes past the line only beyond the segment's
//! ends (a bead on the face, past the foot along the line's extension)
//! meets neither, and the chamfer is right, also where the face beyond the
//! foot only grazes the region, within the tolerance (the chamfer line
//! near its tangent to the face, down the bead's far slope). Nor is it a
//! chamfer's where the face beyond its foot, gone on past the line, comes
//! back across the segment between the feet into the region (a face that
//! curls back towards the edge; since 2026-12-04, `Reason::ThroughBeyond`:
//! the hook of `crates/kernel/tests/blend_curl.rs`, built through by main
//! and 0.3.1 and stopped only by regeneration's own look for a body that
//! passes through itself): a face cannot cross its own trace nor the other
//! face's, so a point of it beyond its foot inside the region came in
//! across the chamfer's face ([`passes_through`]).
//!
//! **Where it is looked for.** In [`SECTIONS`] + 1 planes across the edge,
//! evenly in its parameter from one end to the other (both ends
//! included), each found as the construction finds its own (from the one
//! in the middle, each from the one before; where that does not follow,
//! afresh in that plane, and where that fails too the plane is passed
//! over): a stretch of the edge over which the line runs through a face,
//! if it is at least `1 / SECTIONS` of the edge's parameter long, holds
//! one of them. In each of those planes the trace of each face's surface
//! from the edge to the foot is held against the segment, the tolerance
//! allowed: a point of it more than the tolerance past the segment's line,
//! between the feet, or, where it comes to the foot from past the line, a
//! point of the face beyond the foot more than the tolerance into the
//! region between the feet, shows the chamfer wrong, but only at a point
//! inside the face (within its loops, not on its
//! boundary), and only where both feet lie on their faces: the surface
//! goes on past the face (near an end of the edge, where the face beside
//! it meets the edge's plane obliquely, a plane across the edge leaves the
//! face before the foot; where the construction carries a cut line across
//! a smooth edge onto the next face, the foot here is on the first face's
//! surface continued, not where the construction puts it), and there it
//! stands down.
//! - where the face's kind gives the trace as a rational curve: a plane
//!   (a line), a cylinder or a spline extruded along a direction (its
//!   circle or profile carried along that direction into the plane: an
//!   affine image; a spline is one where its net is, with any number of
//!   rows along the direction: [`net`]), a cone (its circle carried from
//!   the apex into the plane: a projective one), a sphere (a circle), a
//!   torus in a plane
//!   through its axis (a circle of its tube), a spline surface of
//!   revolution in a plane through its axis (its meridian turned into the
//!   plane: [`turned`]; a plane across a circle about the axis is one):
//!   the curve between the edge and the foot is cut into pieces each held
//!   in the convex hull of its control points, halved until every hull
//!   keeps clear of what lies past the segment between the feet (clear)
//!   or a point of the curve inside the face is shown there (refused),
//!   within [`PIECES`] pieces;
//!   undecided there, not refused. A piece not clear none of whose three
//!   points looked at lies inside the face is taken to lie past it and is
//!   not halved further, which is not shown. Where the trace comes to the
//!   foot from past the line (a point of it just before the foot), the
//!   curve beyond the foot is followed at points closer and closer to it
//!   and then in steps of 1/256 of the trace, as far again, while it lies
//!   on the edge's side between the segment's ends. And the whole curve
//!   beyond the foot (to the end of its domain, or round to the edge's
//!   point where it closes) is held in the hulls of its pieces against the
//!   edge's side of the line, halved until each keeps within the tolerance
//!   of the far side; a point found more than the tolerance on the edge's
//!   side is followed back along the curve in 256 steps to where it came
//!   across the line, and that crossing found by halving: between the
//!   feet (by more than the tolerance from each), at a point inside the
//!   face (the point found or one of 32 more along its stretch), the
//!   chamfer is refused ([`passes_through`]). Past 16 stretches come in
//!   across the line in a plane, 256 on the edge's side in all, or 4096
//!   pieces, the look settles nothing and the chamfer is not built
//!   (`Reason::Unheld`). The trace's ends, the edge's point and the foot,
//!   are every point of the curve within the tolerance of each, the pair
//!   nearest each other in the parameter taken ([`ends_on`]); where either
//!   is not found the face is held by points (below), which look beyond
//!   the foot only where the trace comes to it from past the line: not
//!   looked at otherwise (owed). The steps back and forward, a 256th of
//!   the stretch, can skip an excursion narrower than a step.
//! - other faces (a torus in other planes, a spline surface of revolution
//!   in other planes, other spline faces, lofted or swept along a spline,
//!   a cone whose circle carried into the plane is no curve the kernel
//!   has: the plane cuts the cone in a hyperbola or a parabola): the trace
//!   at [`SAMPLES`] points, each the distance along it the construction
//!   measures (straight, in the plane), and beyond the foot as far again
//!   in the same steps; between them nothing is looked at, and a face
//!   beyond its foot is held only where the trace comes to the foot from
//!   past the line (owed: the curve of such a face beyond its foot, which
//!   the cut points by distance cannot follow where it comes back).
//!
//! **What it is not.** It is a search, not a proof, and a chamfer not
//! shown wrong is built, as before. What it can miss: a crossing shorter
//! than `1 / SECTIONS` of the edge's parameter, between two of the planes;
//! a crossing between the points of a trace held by its points; a trace
//! the halving leaves undecided; a plane passed over because no section
//! was found in it; a crossing inside a piece whose points looked at all
//! lie past the face; a plane where a foot leaves its face (a cut line
//! carried across a smooth edge). Fillets are held in the same planes by
//! [`ball`]. Where every section is the same (a straight edge along faces
//! a translation along it carries into themselves, a circle between faces
//! turned about its axis), one plane stands for all and nothing lies
//! between.

mod ball;
mod net;
mod turned;

pub(in crate::blend) use net::extrusion;

use super::{
    Item, Section, Shape, Side, Solver, Spine, first_section, refuse, scale_of, settled_section,
};
use crate::blend::{BlendError, Reason, Size};
use crate::boolean::probe::{OnFace, Probe};
use crate::chamfer::ChamferSize;
use craft3d_geom::{CurvePiece, NurbsCurve, Surface, hull_points_in};
use craft3d_math::Portable;
use craft3d_math::{Frame, Tolerance, Vec3};
use craft3d_topo::Body;
use std::cell::OnceCell;

/// How many steps of the edge's parameter apart the planes it is held in
/// are: a stretch of the edge a sixty-fourth of its parameter long is
/// met by one of them.
const SECTIONS: u32 = 64;

/// Most pieces a trace is cut into in one plane.
const PIECES: usize = 4096;

/// Most halvings of one piece.
const DEPTH: u32 = 48;

/// Points along a trace that is held by its points.
const SAMPLES: u32 = 32;

/// Most halvings of a step from one plane to the next where the section
/// does not follow at once (the construction's own bound).
const FOLLOW: u32 = 8;

/// What a trace in one plane was found to do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Held {
    /// On the edge's side all along.
    Clear,
    /// A point of it on the other side.
    Wrong,
    /// Neither shown within the pieces allowed.
    Undecided,
}

/// `Ok` unless the chamfer of `item` (built in place) is shown, in one of
/// the planes across its edge looked at, to have a face's trace on the
/// other side of its line from the edge; then refused as passing through
/// that face (see the module documentation). A fillet is held by
/// [`ball::shown_wrong`].
pub(super) fn shown_wrong(
    body: &Body,
    item: &Item,
    tolerance: &Tolerance,
) -> Result<(), BlendError> {
    match item.request.size {
        Size::Radius(radius) => return ball::shown_wrong(body, item, radius, None, tolerance),
        Size::Law(law) => {
            return ball::shown_wrong(body, item, law.largest(), Some(law), tolerance);
        }
        Size::Chamfer(_) => {}
    }
    let edge = item.request.edge;
    let shape = match item.request.size {
        Size::Chamfer(ChamferSize::Distances { first, second }) => Shape::Cut {
            distances: [first, second],
        },
        // Its sections as the construction finds them: the second cut point
        // where the line at the angle meets the second face. An angle the
        // construction refuses leaves nothing to look at here.
        Size::Chamfer(ChamferSize::DistanceAngle { distance, angle }) => {
            match Shape::angled(edge, distance, angle, item.into, item.convex) {
                Ok(shape) => shape,
                Err(_) => return Ok(()),
            }
        }
        Size::Radius(_) | Size::Law(_) => return Ok(()),
    };
    let tol = tolerance.linear;
    let Some(data) = body.edge(edge) else {
        return Ok(());
    };
    let [face_a, face_b] = item.faces;
    let (Ok(side_a), Ok(side_b)) = (Side::of(body, face_a), Side::of(body, face_b)) else {
        return Ok(());
    };
    let sides = [side_a, side_b];
    let solver = Solver {
        spine: Spine {
            curve: &data.curve,
            range: data.range,
            closed: data.start == data.end,
            joints: [None, None],
            turn: 0.0,
        },
        sides,
        shape,
        scale: scale_of(data, shape.size(), tol),
        moved: None,
        settle: 0.0,
        law: None,
    };
    // A section the construction cannot find leaves nothing to look at
    // here; it says so itself. Settled from the flat estimate as until
    // 2026-12-03, so that the look is the same wherever that settles; grown
    // from the edge only where it does not (where the construction was
    // refused until then).
    let Ok(seed) = settled_section(&solver, 0.5, item.into, edge)
        .or_else(|_| first_section(&solver, 0.5, item.into, edge, (item.faces, body), tolerance))
    else {
        return Ok(());
    };
    // Where a point of a face's surface lies against the face: asked of
    // the body only where a point on the wrong side is found.
    let probe: OnceCell<Option<Probe<'_>>> = OnceCell::new();
    let place = |k: usize, p: Vec3| {
        let face = item.faces.get(k)?;
        probe
            .get_or_init(|| Probe::new(body, tolerance).ok())
            .as_ref()?
            .on_face(face.0 as usize, p)
            .ok()
    };
    let half = SECTIONS / 2;
    let step = 1.0 / f64::from(SECTIONS);
    // From the middle out to each end, each plane from the one before.
    for way in [1.0, -1.0] {
        let mut at = (0.5, seed);
        for j in 0..=half {
            let s = 0.5 + way * f64::from(j) * step;
            let found = if j == 0 {
                Some(seed)
            } else {
                follow(&solver, at.0, &at.1, s, FOLLOW)
                    .or_else(|| settled_section(&solver, s, item.into, edge).ok())
            };
            // Passed over: no section found in this plane.
            let Some(section) = found else {
                continue;
            };
            at = (s, section);
            if let Some((face, reason)) = wrong_in(&solver, s, &section, tol, &place) {
                let face = item.faces.get(face).copied();
                return Err(refuse(edge, face, reason));
            }
        }
    }
    Ok(())
}

/// The section at `to`, from `near` (the one at `from`), as the
/// construction follows its own: directly, or through sections between,
/// halving the step up to `depth` times.
fn follow(solver: &Solver<'_>, from: f64, near: &Section, to: f64, depth: u32) -> Option<Section> {
    let across = solver.spine.at(to)?;
    if let Some(found) = solver.chord(across, near) {
        return Some(found);
    }
    if depth == 0 {
        return None;
    }
    let middle = 0.5 * (from + to);
    let half = follow(solver, from, near, middle, depth - 1)?;
    follow(solver, middle, &half, to, depth - 1)
}

/// The segment between a section's feet in its plane, and the side of it
/// the edge's point lies on.
struct Segment {
    /// The first foot.
    from: Vec3,
    /// Along the segment, from the first foot to the second.
    along: Vec3,
    /// Square to it in the plane, towards the edge's point.
    towards: Vec3,
    length: f64,
    /// How far past the line a point may lie: the tolerance.
    floor: f64,
}

impl Segment {
    /// How far `p` lies on the edge's side of the line: negative past it.
    fn clearance(&self, p: Vec3) -> f64 {
        self.towards.dot(p - self.from)
    }

    /// Where `p` lies along the line, from the first foot.
    fn at(&self, p: Vec3) -> f64 {
        self.along.dot(p - self.from)
    }

    /// Past the line by more than the tolerance, between the feet: on the
    /// far side of the segment itself.
    fn behind(&self, p: Vec3) -> bool {
        let at = self.at(p);
        self.clearance(p) < self.floor && at > 0.0 && at < self.length
    }

    /// Whether every point of a convex hull keeps clear of what lies
    /// behind the segment: all of it on the edge's side within the
    /// tolerance, or all of it beyond one end.
    fn clear_of(&self, hull: &[Vec3]) -> bool {
        hull.iter().all(|p| self.clearance(*p) >= self.floor)
            || hull.iter().all(|p| self.at(*p) <= 0.0)
            || hull.iter().all(|p| self.at(*p) >= self.length)
    }
}

/// The side whose face's trace is shown to cross the segment between the
/// feet of `section` (at `s`), or to come to its foot from past the
/// segment's line, at a point inside that face (`place`, of the side and
/// a point), if one is (`Reason::Through`); or whose face beyond its foot
/// comes back across the segment into the region the chamfer changes
/// (`Reason::ThroughBeyond`, since 2026-12-04: [`passes_through`]); none
/// where a foot lies off its face.
fn wrong_in(
    solver: &Solver<'_>,
    s: f64,
    section: &Section,
    tol: f64,
    place: &dyn Fn(usize, Vec3) -> Option<OnFace>,
) -> Option<(usize, Reason)> {
    let across = solver.spine.at(s)?;
    let (e, normal) = (across.point, across.normal);
    let [g1, g2] = section.feet;
    // How far each cut point lies from the edge's point in the plane: the
    // distances a trace held by points is walked by.
    let distances = match solver.shape {
        Shape::Cut { distances } => distances,
        Shape::Angle { distance, .. } => [distance, g2.distance(e)],
        Shape::Ball { .. } => return None,
    };
    let along = (g2 - g1).normalized()?;
    let off = e - g1;
    // The line through the edge's point: nothing to hold against.
    let towards = (off - along * off.dot(along)).normalized()?;
    let segment = Segment {
        from: g1,
        along,
        towards,
        length: g1.distance(g2),
        floor: -tol,
    };
    // The region the chamfer changes lies on the edge's side of its line;
    // the chamfer's face is the segment between the feet.
    let clear = |hull: &[Vec3]| hull.iter().all(|p| segment.clearance(*p) <= tol);
    let deep = |p: Vec3| segment.clearance(p) > tol;
    let depth = |p: Vec3| segment.clearance(p);
    let on_face = |p: Vec3| {
        let at = segment.at(p);
        at > tol && at < segment.length - tol
    };
    let blocks = Blocks {
        clear: &clear,
        deep: &deep,
        depth: &depth,
        on_face: &on_face,
    };
    for (k, (side, &foot)) in solver.sides.iter().zip(&section.feet).enumerate() {
        let inside = |p: Vec3| place(k, p) == Some(OnFace::In);
        let mut reason = Reason::Through;
        let held = match trace_of(side.surface, e, normal, foot, tol) {
            Some(Trace::Straight) => Held::Clear,
            Some(Trace::Curve(curve, from, to)) => {
                match held_by_hull(&curve, (from, to), &segment, &inside) {
                    Held::Wrong => Held::Wrong,
                    held => match Beyond::of(&curve, (from, to))
                        .map(|b| passes_through(&b, &blocks, &inside))
                    {
                        Some(Look::Through) => {
                            reason = Reason::ThroughBeyond;
                            Held::Wrong
                        }
                        Some(Look::Unsettled) => {
                            reason = Reason::Unheld;
                            Held::Wrong
                        }
                        Some(Look::Clear) | None => held,
                    },
                }
            }
            // Not placed on the curve: held by points, which look beyond the
            // foot only where the trace comes to it from past the line (not
            // looked at otherwise: owed).
            Some(Trace::Unplaced) | None => {
                held_by_points(solver, across, section, distances, k, &segment, &inside)
            }
        };
        if held == Held::Wrong {
            // A foot off its face: the construction does not cut there
            // (it carries the cut line onto the next face, or the plane
            // has left the face): nothing is shown.
            let off_face = section
                .feet
                .iter()
                .enumerate()
                .any(|(j, foot)| place(j, *foot) == Some(OnFace::Out));
            return (!off_face).then_some((k, reason));
        }
    }
    None
}

/// A face's trace in one plane, from the edge's point to its foot.
enum Trace {
    /// A straight piece.
    Straight,
    /// A piece of a rational curve, between two of its parameters.
    Curve(NurbsCurve, f64, f64),
    /// The face's kind gives its trace as a rational curve, but the edge's
    /// point or the foot is not on it within the tolerance: the face is held
    /// by points there, as other faces are.
    Unplaced,
}

/// The trace of the face on `surface` in the plane through `e` square to
/// `normal`, from `e` to `foot`, as a rational curve where the face's kind
/// gives one (see the module documentation). `None` where it does not.
fn trace_of(surface: &Surface, e: Vec3, normal: Vec3, foot: Vec3, tol: f64) -> Option<Trace> {
    match surface {
        Surface::Plane(_) => Some(Trace::Straight),
        Surface::Cylinder(c) => {
            let circle = NurbsCurve::circle(c.frame(), c.radius()).ok()?;
            carried(&circle, c.frame().z(), e, normal, foot, tol)
        }
        Surface::Bezier(_) | Surface::Nurbs(_) => {
            if let Some((profile, d)) = extrusion(surface, tol) {
                return carried(&profile, d, e, normal, foot, tol);
            }
            // A surface of revolution in a plane through its axis: its
            // meridian turned into the plane.
            let meridian = turned::Turned::of(surface, tol)?.meridian(e, normal, tol)?;
            ends_on(meridian, e, foot, tol)
        }
        Surface::Cone(c) => {
            let frame = c.frame();
            let apex = frame.point(0.0, 0.0, c.apex_v());
            let k = normal.dot(e - apex);
            // A plane through the apex meets the cone in its lines.
            if k.abs() <= tol {
                return Some(Trace::Straight);
            }
            // The cone's circle at the edge's point's level, carried
            // from the apex into the plane.
            let (_, v) = c_level(surface, e)?;
            let r = c.radius() + v * c.half_angle().ptan();
            if !(r.abs() > tol) {
                return None;
            }
            let level = Frame::new(frame.point(0.0, 0.0, v), frame.z(), frame.x())?;
            let circle = NurbsCurve::circle(&level, r.abs()).ok()?;
            let mut points = Vec::with_capacity(circle.control_points().len());
            let mut weights = Vec::with_capacity(points.capacity());
            for (p, w) in circle.control_points().iter().zip(circle.weights()) {
                let height = normal.dot(*p - apex);
                if !(height.abs() > 0.0) {
                    return None;
                }
                points.push(apex + (*p - apex) * (k / height));
                weights.push(w * height / k);
            }
            let curve =
                NurbsCurve::new(circle.degree(), circle.knots().to_vec(), points, weights).ok()?;
            ends_on(curve, e, foot, tol)
        }
        Surface::Sphere(s) => {
            let c = s.frame().origin();
            let centre = c - normal * (c - e).dot(normal);
            let radius = (e - centre).length();
            circle_in_plane(centre, radius, normal, e, foot, tol)
        }
        Surface::Torus(t) => {
            // In a plane through its axis: a circle of its tube.
            let (major, minor) = t.radii();
            let (o, axis) = (t.frame().origin(), t.frame().z());
            let through = axis.dot(normal).abs() <= 1e-9 && (o - e).dot(normal).abs() <= tol;
            if !through {
                return None;
            }
            let d = e - o;
            let radial = (d - axis * d.dot(axis)).normalized()?;
            circle_in_plane(o + radial * major, minor, normal, e, foot, tol)
        }
    }
}

/// The parameters of `p` on the cone `surface`.
fn c_level(surface: &Surface, p: Vec3) -> Option<(f64, f64)> {
    surface.project(p).ok()
}

/// The circle about `centre` of `radius` in the plane square to `normal`,
/// as a rational curve, between `e` and `foot`.
fn circle_in_plane(
    centre: Vec3,
    radius: f64,
    normal: Vec3,
    e: Vec3,
    foot: Vec3,
    tol: f64,
) -> Option<Trace> {
    if !(radius > tol) {
        return None;
    }
    let x = (e - centre).normalized()?;
    let frame = Frame::new(centre, normal, x)?;
    let curve = NurbsCurve::circle(&frame, radius).ok()?;
    ends_on(curve, e, foot, tol)
}

/// `profile` (a curve on a surface made of its lines along `d`) carried
/// along `d` into the plane through `e` square to `normal`: the surface's
/// trace in that plane (an affine image: the same weights). A plane along
/// `d` meets the surface in its lines.
fn carried(
    profile: &NurbsCurve,
    d: Vec3,
    e: Vec3,
    normal: Vec3,
    foot: Vec3,
    tol: f64,
) -> Option<Trace> {
    let across = normal.dot(d);
    if across.abs() <= 1e-9 * d.length() {
        return Some(Trace::Straight);
    }
    let moved: Vec<Vec3> = profile
        .control_points()
        .iter()
        .map(|p| *p + d * (normal.dot(e - *p) / across))
        .collect();
    let curve = NurbsCurve::new(
        profile.degree(),
        profile.knots().to_vec(),
        moved,
        profile.weights().to_vec(),
    )
    .ok()?;
    ends_on(curve, e, foot, tol)
}

/// `curve` between the parameters of `e` and `foot` on it, both within
/// the tolerance of it (as they are on the face). Where the curve passes
/// within the tolerance of either more than once (a face that curls back
/// near its own cut point, or near the edge), the pair nearest each other
/// in the parameter, the shorter way round a closed curve: the trace from
/// the edge's point to the first point out from it, as the construction
/// cuts (until 2026-12-04 each was the curve's nearest point found from
/// samples, which could fall on the returning branch: the trace was then
/// not taken, and the face held by points only). Neither found: the trace
/// is not placed ([`Trace::Unplaced`]).
fn ends_on(curve: NurbsCurve, e: Vec3, foot: Vec3, tol: f64) -> Option<Trace> {
    let starts = near_params(&curve, e, tol);
    let feet = near_params(&curve, foot, tol);
    let (d0, d1) = curve.domain();
    let period = d1 - d0;
    let (closed, _) = closed_and_wraps(&curve, (d0, d1));
    let gap = |a: f64, b: f64| {
        let d = (b - a).abs();
        if closed { d.min(period - d) } else { d }
    };
    let mut best: Option<(f64, f64, f64)> = None;
    for &from in &starts {
        for &to in &feet {
            let g = gap(from, to);
            if best.is_none_or(|(least, _, _)| g < least) {
                best = Some((g, from, to));
            }
        }
    }
    Some(match best {
        Some((_, from, to)) => Trace::Curve(curve, from, to),
        None => Trace::Unplaced,
    })
}

/// Samples a span of a trace is looked at in, for its points near a given
/// one.
const NEAR_SPAN: usize = 32;

/// The parameters of `curve`'s points within `tol` of `p`: each place where
/// its distance from `p` is least among its neighbours, by [`NEAR_SPAN`]
/// samples a span (8192 at most) and a golden section between the samples
/// beside it.
fn near_params(curve: &NurbsCurve, p: Vec3, tol: f64) -> Vec<f64> {
    let (d0, d1) = curve.domain();
    let spans = curve.bezier_pieces().len().max(1);
    let n = spans.saturating_mul(NEAR_SPAN).clamp(NEAR_SPAN, 8192);
    let at = |i: usize| d0 + (d1 - d0) * (i as f64) / (n as f64);
    let far = |t: f64| curve.eval(t).distance(p);
    let distances: Vec<f64> = (0..=n).map(|i| far(at(i))).collect();
    let mut found: Vec<f64> = Vec::new();
    for (i, here) in distances.iter().enumerate() {
        let before = i
            .checked_sub(1)
            .and_then(|j| distances.get(j))
            .copied()
            .unwrap_or(f64::INFINITY);
        let after = distances.get(i + 1).copied().unwrap_or(f64::INFINITY);
        if !(*here <= before && *here <= after) {
            continue;
        }
        let (mut lo, mut hi) = (at(i.saturating_sub(1)), at((i + 1).min(n)));
        for _ in 0..80 {
            let m1 = lo + (hi - lo) * 0.381_966;
            let m2 = hi - (hi - lo) * 0.381_966;
            if far(m1) < far(m2) {
                hi = m2;
            } else {
                lo = m1;
            }
        }
        let t = 0.5 * (lo + hi);
        let t = if far(at(i)) < far(t) { at(i) } else { t };
        if far(t) <= tol && found.iter().all(|f| (f - t).abs() > 1e-12 * (d1 - d0)) {
            found.push(t);
        }
    }
    found
}

/// The trace held by the convex hull of the control points of its pieces
/// against `segment` (see the module documentation): wrong at a point
/// behind the segment that lies inside the face (`inside`), or where it
/// comes to its foot (the curve's `to`) from past the segment's line and
/// the curve beyond the foot runs into the region between the feet. On
/// a closed curve the piece from the edge's point to the foot is the
/// shorter way round in the parameter; pieces across the seam are held on
/// each side of it.
fn held_by_hull(
    curve: &NurbsCurve,
    (from, to): (f64, f64),
    segment: &Segment,
    inside: &dyn Fn(Vec3) -> bool,
) -> Held {
    let (d0, d1) = curve.domain();
    let (start, end) = (curve.eval(d0), curve.eval(d1));
    let closed = start.distance(end) <= 1e-12 * (1.0 + start.length());
    let (lo, hi) = (from.min(to), from.max(to));
    // On a closed curve, the way round whose middle lies nearer the
    // middle of the two ends (a circle carried from a cone's apex runs out
    // to infinity the other way).
    let (a, b) = (curve.eval(from), curve.eval(to));
    let mid = (a + b) * 0.5;
    let short = curve.eval(0.5 * (lo + hi)).distance(mid);
    let round = {
        let t = 0.5 * (hi + d1 + lo - d0);
        let t = if t > d1 { t - (d1 - d0) } else { t };
        curve.eval(t).distance(mid)
    };
    let wraps = closed && round < short;
    let ranges = if wraps {
        vec![(d0, lo), (hi, d1)]
    } else {
        vec![(lo, hi)]
    };
    // The parameter a part `u` of the way from the edge's point to the
    // foot.
    let period = d1 - d0;
    let at = |u: f64| {
        if wraps {
            let way = if from < to { -1.0 } else { 1.0 };
            let t = from + way * u * (period - (hi - lo));
            if t < d0 {
                t + period
            } else if t > d1 {
                t - period
            } else {
                t
            }
        } else {
            from + u * (to - from)
        }
    };
    // Past the foot, as far again; an open curve ends with its domain.
    let along = |u: f64| {
        let t = at(u);
        (wraps || (t >= d0 && t <= d1)).then(|| curve.eval(t))
    };
    if runs_in_beyond(&along, segment, inside) {
        return Held::Wrong;
    }
    let mut stack: Vec<(f64, f64, u32)> = ranges.into_iter().map(|(a, b)| (a, b, 0)).collect();
    let mut pieces = 0_usize;
    let mut undecided = false;
    while let Some((a, b, depth)) = stack.pop() {
        pieces += 1;
        if pieces > PIECES {
            return Held::Undecided;
        }
        let points = [a, 0.5 * (a + b), b].map(|t| curve.eval(t));
        // A point of the curve behind the segment, inside the face, shows
        // it.
        if points.iter().any(|p| segment.behind(*p) && inside(*p)) {
            return Held::Wrong;
        }
        if let Some(hull) = curve.hull_points((a, b))
            && segment.clear_of(&hull)
        {
            continue;
        }
        // Not clear, and none of its points inside the face: taken to
        // lie past the face.
        if !points.iter().any(|p| inside(*p)) {
            continue;
        }
        let middle = 0.5 * (a + b);
        if depth >= DEPTH || !(middle > a && middle < b) {
            undecided = true;
            continue;
        }
        stack.push((middle, b, depth + 1));
        stack.push((a, middle, depth + 1));
    }
    if undecided {
        Held::Undecided
    } else {
        Held::Clear
    }
}

/// Whether the face beyond the foot runs into the region between the
/// feet. `point` of a part of the way along the trace from the edge's
/// point (0) to the foot (1), and on past it (to 2; `None` where the face's
/// curve ends). Where the trace comes to its foot from past the segment's
/// line (its point just before the foot on the far side), the curve beyond
/// the foot is followed at parts closer and closer to the foot and then in
/// steps of 1/256, while it lies on the edge's side between the segment's
/// ends: deeper than the tolerance at a point inside the face, it runs in.
/// For a circle or a conic the stretch before the foot and the face beyond
/// it make one lens; for a trace that bends both ways they do not (the
/// stretch before can lie far past the line along its extension, a bead,
/// while the face beyond only grazes the region), and what decides is the
/// face beyond.
fn runs_in_beyond(
    point: &dyn Fn(f64) -> Option<Vec3>,
    segment: &Segment,
    inside: &dyn Fn(Vec3) -> bool,
) -> bool {
    const CLOSE: i32 = 24;
    const STEPS: u32 = 256;
    let Some(before) = point(1.0 - 0.5_f64.ppowi(CLOSE)) else {
        return false;
    };
    if !(segment.clearance(before) < 0.0) {
        return false;
    }
    let near = (8..=CLOSE).rev().map(|k| 1.0 + 0.5_f64.ppowi(k));
    let far = (2..=STEPS).map(|i| 1.0 + f64::from(i) / f64::from(STEPS));
    let mut deepest: Option<(f64, Vec3)> = None;
    for u in near.chain(far) {
        let Some(p) = point(u) else {
            break;
        };
        let (c, at) = (segment.clearance(p), segment.at(p));
        if !(c > 0.0 && at > 0.0 && at < segment.length) {
            break;
        }
        if deepest.is_none_or(|(d, _)| c > d) {
            deepest = Some((c, p));
        }
    }
    deepest.is_some_and(|(c, p)| c > -segment.floor && inside(p))
}

/// The trace of the face on side `k` held by [`SAMPLES`] of its points
/// against `segment`: each where the construction finds a foot (straight
/// in the plane) at a part of the distance, followed from the one before,
/// from the foot back towards the edge, and beyond the foot as far again.
/// Wrong at a point behind the segment inside the face (`inside`), or
/// where the point next to the foot lies past the segment's line and the
/// face beyond the foot runs into the region between the feet
/// ([`runs_in_beyond`]).
fn held_by_points(
    solver: &Solver<'_>,
    across: super::Across,
    section: &Section,
    distances: [f64; 2],
    k: usize,
    segment: &Segment,
    inside: &dyn Fn(Vec3) -> bool,
) -> Held {
    let mut near = *section;
    let mut before = None;
    for i in (1..SAMPLES).rev() {
        let part = f64::from(i) / f64::from(SAMPLES);
        let Some(found) = solver.cut(across, &near, distances.map(|d| d * part)) else {
            return Held::Undecided;
        };
        if let Some(p) = found.feet.get(k) {
            if before.is_none() {
                before = Some(*p);
            }
            if segment.behind(*p) && inside(*p) {
                return Held::Wrong;
            }
        }
        near = found;
    }
    // Beyond the foot, only where the trace comes to it from past the line.
    if !before.is_some_and(|p| segment.clearance(p) < 0.0) {
        return Held::Clear;
    }
    let mut near = *section;
    let mut deepest: Option<(f64, Vec3)> = None;
    for i in 1..=SAMPLES {
        let part = 1.0 + f64::from(i) / f64::from(SAMPLES);
        let Some(found) = solver.cut(across, &near, distances.map(|d| d * part)) else {
            break;
        };
        let Some(p) = found.feet.get(k).copied() else {
            break;
        };
        let (c, at) = (segment.clearance(p), segment.at(p));
        if !(c > 0.0 && at > 0.0 && at < segment.length) {
            break;
        }
        if deepest.is_none_or(|(d, _)| c > d) {
            deepest = Some((c, p));
        }
        near = found;
    }
    if deepest.is_some_and(|(c, p)| c > -segment.floor && inside(p)) {
        Held::Wrong
    } else {
        Held::Clear
    }
}

/// Points of a face's curve beyond its foot that lie more than the
/// tolerance on the region's side of the blend's face and are followed
/// back to where the curve came there, at most (in one plane, one face):
/// each stretch of the curve on that side is followed once.
const STRETCHES: usize = 16;

/// Stretches of a face's curve beyond the foot on the region's side of the
/// blend face's surface followed in one plane, at most, those that come in
/// beyond the feet (beside the blend's face, on its surface continued)
/// with them.
const STRETCHES_ALL: usize = 256;

/// Steps a point beyond the foot is followed back by, along the curve, to
/// where it came onto the region's side of the blend's face.
const BACK: u32 = 256;

/// Halvings of the step in which the curve beyond the foot crosses the
/// blend's face.
const CROSSING: u32 = 48;

/// A face's curve in one plane on past its foot: the parameter a part `u`
/// of the way from the foot (0) to where the curve ends, or, on a curve
/// that closes on itself, back round to the edge's point (1).
pub(super) struct Beyond<'a> {
    curve: &'a NurbsCurve,
    pieces: Vec<CurvePiece>,
    start: f64,
    /// The parameter's change from the foot to the far end (signed).
    length: f64,
    /// The curve's domain, where it closes on itself.
    period: Option<(f64, f64)>,
}

impl<'a> Beyond<'a> {
    /// The curve on past `to` (the foot), away from `from` (the edge's
    /// point): to the end of its domain, or round to `from` where it
    /// closes on itself (the trace from the edge's point to the foot the
    /// shorter way round, as [`held_by_hull`] takes it).
    pub(super) fn of(curve: &'a NurbsCurve, (from, to): (f64, f64)) -> Option<Beyond<'a>> {
        let (d0, d1) = curve.domain();
        let (closed, wraps) = closed_and_wraps(curve, (from, to));
        let length = match (closed, wraps) {
            (false, _) if to >= from => d1 - to,
            (false, _) => d0 - to,
            // On past the foot the way it was walked, round to the edge's
            // point.
            (true, false) if to >= from => (d1 - to) + (from - d0),
            (true, false) => -((to - d0) + (d1 - from)),
            // Walked across the seam: back between them.
            (true, true) => from - to,
        };
        (length.is_finite() && length.abs() > 0.0).then(|| Beyond {
            curve,
            pieces: curve.bezier_pieces(),
            start: to,
            length,
            period: closed.then_some((d0, d1)),
        })
    }

    fn t(&self, u: f64) -> f64 {
        let t = self.start + u * self.length;
        match self.period {
            Some((d0, d1)) if t > d1 => t - (d1 - d0),
            Some((d0, d1)) if t < d0 => t + (d1 - d0),
            _ => t,
        }
    }

    fn point(&self, u: f64) -> Vec3 {
        self.curve.eval(self.t(u))
    }

    /// The control points of the curve's pieces between the parts `u0`
    /// and `u1` (across the seam of a closed curve, both sides of it).
    fn hull(&self, u0: f64, u1: f64) -> Option<Vec<Vec3>> {
        let (a, b) = (self.start + u0 * self.length, self.start + u1 * self.length);
        let (lo, hi) = (a.min(b), a.max(b));
        match self.period {
            Some((d0, d1)) if lo < d0 => {
                let mut points = hull_points_in(&self.pieces, (lo + (d1 - d0), d1))?;
                points.extend(hull_points_in(&self.pieces, (d0, hi))?);
                Some(points)
            }
            Some((d0, d1)) if hi > d1 => {
                let mut points = hull_points_in(&self.pieces, (lo, d1))?;
                points.extend(hull_points_in(&self.pieces, (d0, hi - (d1 - d0)))?);
                Some(points)
            }
            _ => hull_points_in(&self.pieces, (lo, hi)),
        }
    }
}

/// Whether `curve` closes on itself, and whether the trace from `from` to
/// `to` on it, the shorter way round (whose middle lies nearer the middle
/// of its two ends), runs across its seam.
fn closed_and_wraps(curve: &NurbsCurve, (from, to): (f64, f64)) -> (bool, bool) {
    let (d0, d1) = curve.domain();
    let (start, end) = (curve.eval(d0), curve.eval(d1));
    let closed = start.distance(end) <= 1e-12 * (1.0 + start.length());
    let (lo, hi) = (from.min(to), from.max(to));
    let (a, b) = (curve.eval(from), curve.eval(to));
    let mid = (a + b) * 0.5;
    let short = curve.eval(0.5 * (lo + hi)).distance(mid);
    let round = {
        let t = 0.5 * (hi + d1 + lo - d0);
        let t = if t > d1 { t - (d1 - d0) } else { t };
        curve.eval(t).distance(mid)
    };
    (closed, closed && round < short)
}

/// What a blend's face is, in one plane, to [`passes_through`].
pub(super) struct Blocks<'a> {
    /// Whether the convex hull of these points keeps clear of the region
    /// the blend changes, deeper than the tolerance.
    pub(super) clear: &'a dyn Fn(&[Vec3]) -> bool,
    /// Whether a point lies in that region deeper than the tolerance.
    pub(super) deep: &'a dyn Fn(Vec3) -> bool,
    /// How far a point lies on the region's side of the blend face's
    /// surface (the line, the circle): positive on that side.
    pub(super) depth: &'a dyn Fn(Vec3) -> f64,
    /// Whether a point on that surface lies on the blend's face itself,
    /// between its feet (not at them).
    pub(super) on_face: &'a dyn Fn(Vec3) -> bool,
}

/// Whether the face's curve beyond its foot passes through the blend's
/// face into the region the blend changes: a point of it lies in that
/// region deeper than the tolerance, at a point inside the face
/// (`inside`), having come there across the blend's face between its
/// feet. A face cannot cross its own trace from the edge to the foot nor
/// the other face's, so where it is inside the region it came in across
/// the blend's face, or at the foot itself (the trace comes to the foot
/// from the far side and goes on into the region: [`runs_in_beyond`]'s, a
/// stretch from the foot, which this does not count). The curve's pieces
/// are held in the convex hulls of their control points, halved until each
/// keeps clear, within [`PIECES`] pieces and [`DEPTH`] halvings; a point
/// found deep is followed back along the curve in [`BACK`] steps to where
/// it came onto the region's side, and that crossing found by halving.
/// A search, not a proof: a crossing between two of the steps back, and a
/// stretch deep only between the points looked at, can be missed.
pub(super) fn passes_through(
    beyond: &Beyond<'_>,
    blocks: &Blocks<'_>,
    inside: &dyn Fn(Vec3) -> bool,
) -> Look {
    // The stretches already followed, as parts of the curve.
    let mut followed: Vec<(f64, f64)> = Vec::new();
    let mut stack: Vec<(f64, f64, u32)> = vec![(0.0, 1.0, 0)];
    let (mut pieces, mut across) = (0_usize, 0_usize);
    while let Some((a, b, level)) = stack.pop() {
        if followed.iter().any(|(lo, hi)| a >= *lo && b <= *hi) {
            continue;
        }
        if beyond.hull(a, b).is_some_and(|hull| (blocks.clear)(&hull)) {
            continue;
        }
        // A look that cannot be finished within its bounds settles nothing
        // (since 2026-12-04 the blend is not built; it was, as not shown):
        // the pieces looked into, the stretches come in across the blend's
        // face, and all stretches on the region's side of its surface (the
        // most of those beyond the feet, which cannot be the face
        // returning, a few hundred).
        pieces += 1;
        if pieces > PIECES || across > STRETCHES || followed.len() > STRETCHES_ALL {
            return Look::Unsettled;
        }
        let middle = 0.5 * (a + b);
        for u in [a, middle, b] {
            if followed.iter().any(|(lo, hi)| u >= *lo && u <= *hi) {
                continue;
            }
            let p = beyond.point(u);
            if !(blocks.deep)(p) {
                continue;
            }
            let (came, crossed) = came_across(beyond, u, blocks);
            let left = left_at(beyond, u, blocks);
            followed.push((came, left));
            if crossed {
                across += 1;
            }
            // The stretch inside the face anywhere deeper than the
            // tolerance, not only at the point found (an end of the face, or
            // the edge's point on a closed curve, is on its boundary).
            if crossed && in_stretch(beyond, (came, left), u, blocks, inside) {
                return Look::Through;
            }
        }
        if level >= DEPTH || !(middle > a && middle < b) {
            continue;
        }
        stack.push((middle, b, level + 1));
        stack.push((a, middle, level + 1));
    }
    Look::Clear
}

/// What [`passes_through`] found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Look {
    /// Nothing of the face beyond the foot comes back across the blend.
    Clear,
    /// It does, at a point inside the face.
    Through,
    /// The look could not be finished within its bounds.
    Unsettled,
}

/// Points of a stretch held against the face, besides the one found.
const STRETCH_POINTS: u32 = 32;

/// Whether a point of the stretch of the curve from `came` to `left`, deeper
/// than the tolerance in the region, lies inside the face: the point found
/// at `u`, then [`STRETCH_POINTS`] more evenly along the stretch.
fn in_stretch(
    beyond: &Beyond<'_>,
    (came, left): (f64, f64),
    u: f64,
    blocks: &Blocks<'_>,
    inside: &dyn Fn(Vec3) -> bool,
) -> bool {
    let found = beyond.point(u);
    if (blocks.deep)(found) && inside(found) {
        return true;
    }
    (1..STRETCH_POINTS).any(|i| {
        let p = beyond.point(came + (left - came) * f64::from(i) / f64::from(STRETCH_POINTS));
        (blocks.deep)(p) && inside(p)
    })
}

/// Where the curve beyond the foot came onto the region's side of the
/// blend face's surface before the part `u` (there on it): the part it
/// came at, and whether it came across the blend's face between its feet.
/// Back to the foot on that side all the way: from the foot (part 0), not
/// across.
fn came_across(beyond: &Beyond<'_>, u: f64, blocks: &Blocks<'_>) -> (f64, bool) {
    let step = u / f64::from(BACK);
    let mut after = u;
    for i in 1..BACK {
        let before = u - step * f64::from(i);
        if (blocks.depth)(beyond.point(before)) <= 0.0 {
            // The crossing between `before` (off) and `after` (on).
            let (mut off, mut on) = (before, after);
            for _ in 0..CROSSING {
                let middle = 0.5 * (off + on);
                if !(middle > off && middle < on) {
                    break;
                }
                if (blocks.depth)(beyond.point(middle)) <= 0.0 {
                    off = middle;
                } else {
                    on = middle;
                }
            }
            return (off, (blocks.on_face)(beyond.point(on)));
        }
        after = before;
    }
    (0.0, false)
}

/// The part after `u` (on the region's side of the blend face's surface)
/// at which the curve beyond the foot leaves that side, in [`BACK`] steps
/// (its end where it does not).
fn left_at(beyond: &Beyond<'_>, u: f64, blocks: &Blocks<'_>) -> f64 {
    let step = (1.0 - u) / f64::from(BACK);
    for i in 1..=BACK {
        let next = u + step * f64::from(i);
        if (blocks.depth)(beyond.point(next)) <= 0.0 {
            return next;
        }
    }
    1.0
}
