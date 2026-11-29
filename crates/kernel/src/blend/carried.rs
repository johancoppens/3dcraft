//! A chamfer in place whose cut line runs past a smooth edge of its face
//! onto the face beyond.
//!
//! **What it is.** A straight edge between planes and cylinders along it
//! is chamfered in place ([`super::in_place`]): in every plane across the
//! edge the cut line on each face is the point of it at the straight
//! distance from the edge that the distance asked for gives on that face
//! (its chord on a cylinder), and the chamfer face is the plane through
//! the two cut lines. Where a face ends at an edge along the edge before
//! that point, and goes on smoothly into the face beyond (a boss whose
//! wall leaves the top as an arc and goes on as its tangent plane; a top
//! that goes on into an earlier round), the construction carries the cut
//! line across onto the face beyond (`rolling::cross`): the face before
//! goes whole, and the foot is the point of the face beyond at that
//! straight distance. The plan's section holds each face as its whole
//! line or circle, which there is no longer the face, and stands down
//! (`section::enters` with `construct`'s `feet_on_faces`).
//!
//! **What is held here.** In the plane across the edge at its middle each
//! face's trace from the edge to its foot is worked out as the
//! construction takes it: its own face's line or circle up to the edge
//! along which that face ends, then the line or circle of the face beyond
//! up to the point at the straight distance. Both traces and the segment
//! between the feet are lines and arcs, so the rules of a chamfer through
//! a face beside its edge are decided exactly: a point of a trace between
//! the edge and its foot more than the tolerance past the segment's line,
//! between its ends, or, where the trace comes to its foot from past that
//! line, a point of the face beyond the foot more than the tolerance into
//! the region between the feet, shows the region the chamfer changes
//! crossing itself, and no chamfer of the size exists ([`through`]).
//!
//! **A spline beyond** (2026-11-26). A spline face extruded along the edge
//! is carried into itself by the translation too, and its trace is its
//! profile carried into the plane, a rational curve ([`curve`]): the foot
//! is the one point of it at the straight distance up to where that face
//! ends (counted exactly; where there are more, the construction could take
//! another, and nothing is held), and the same two rules are decided by
//! the convex hulls of its Bézier pieces, halved until a point of the curve
//! shows a rule broken or the hulls keep clear; undecided within the pieces
//! allowed, nothing is held.
//!
//! **What is not held is not built.** Where the face beyond goes on smoothly
//! and its trace is not worked out here (a cone; a spline face whose
//! control net is not an extrusion's along the edge, `rolling::extrusion`,
//! such as one whose sections change along it; a spline beyond whose foot
//! or rules are not decided), the chamfer is refused as
//! not held (`Reason::CarriedUnheld`, naming the face beyond): until
//! 2026-11-26 it was left to the construction's own checks, none of which
//! holds the chamfer's line where a foot leaves its face, and a spline
//! beyond was built wrong where the line runs through the arc before it.
//! A crease where the face ends, a foot past the face beyond, an edge
//! between a face and itself are still left to the construction, which
//! carries a cut line across none of them and refuses on its own; where
//! the far edge of the face beyond is not found, that face beyond the foot
//! is not followed, and the rest is held.
//!
//! **Edges along the edge** (`along_edges`). Where a face ends along its
//! trace is found from its edges along the edge that are straight: a line
//! along it, or since 2026-11-29 a spline that runs along it farther than
//! the tolerance and lies within the tolerance of a line along it, shown
//! by its control points (`straight_along`); until then a line alone. The
//! same edges give the face before's smooth edge, where its trace ends and
//! the cut line is carried across, and the far edge of every face beyond,
//! a plane's and a cylinder's as a spline's, past which the face beyond the
//! foot is not followed: so a fitted or an imported face whose edges are
//! straight splines is held as an extruded one is.

// `!(x > 0.0)` is deliberate: unlike `x <= 0.0` it is also true for NaN.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

mod curve;

use super::section::{self, Section, Trace};
use super::{Path, Plan, Reason, SMOOTH_SINE, Use, face_edges, faces_of, outward, rolling};
use crate::boolean::probe::{OnFace, Probe};
use craft3d_geom::{Curve3, Surface};
use craft3d_math::Portable;
use craft3d_math::{Tolerance, Vec3};
use craft3d_topo::{Body, EdgeId, FaceId};
use curve::Held;
use std::cell::OnceCell;
use std::f64::consts::{PI, TAU};

/// The probe of a body, made the first time it is asked for.
pub(super) type LazyProbe<'a> = OnceCell<Option<Probe<'a>>>;

/// A point of the plane across the edge, in [`Across`]'s coordinates.
type P = [f64; 2];

fn sub(a: P, b: P) -> P {
    let ([ax, ay], [bx, by]) = (a, b);
    [ax - bx, ay - by]
}

fn dot(a: P, b: P) -> f64 {
    let ([ax, ay], [bx, by]) = (a, b);
    ax * bx + ay * by
}

fn length(a: P) -> f64 {
    let [x, y] = a;
    x.phypot(y)
}

fn polar(angle: f64) -> P {
    [angle.pcos(), angle.psin()]
}

fn angle_of(a: P) -> f64 {
    let [x, y] = a;
    y.patan2(x)
}

/// The plane across the edge at its middle: offsets from the edge's point
/// there in two unit directions square to the edge.
struct Across {
    middle: Vec3,
    along: Vec3,
    e1: Vec3,
    e2: Vec3,
}

impl Across {
    /// The point `p` of space, moved along the edge into the plane.
    fn flat(&self, p: Vec3) -> P {
        let offset = p - self.middle;
        [offset.dot(self.e1), offset.dot(self.e2)]
    }

    /// An offset from the edge in the plane, flattened.
    fn offset(&self, v: Vec3) -> P {
        [v.dot(self.e1), v.dot(self.e2)]
    }

    fn lift(&self, p: P) -> Vec3 {
        let [x, y] = p;
        self.e1 * x + self.e2 * y
    }
}

/// A piece of a face's trace.
#[derive(Clone, Copy, Debug)]
enum Piece {
    /// From `a` to `b`.
    Segment { a: P, b: P },
    /// About `centre`, from the angle `start` through the signed `sweep`.
    Arc {
        centre: P,
        radius: f64,
        start: f64,
        sweep: f64,
    },
}

/// The trace of the face beyond a smooth edge, from the edge's point `at`
/// on: a line along the unit `dir`, or a circle turned through by the
/// angle the sign of `turn` says. Its parameter is the length along the
/// line, the angle round the circle.
#[derive(Clone, Copy, Debug)]
enum Beyond {
    Line {
        at: P,
        dir: P,
    },
    Circle {
        at: P,
        centre: P,
        radius: f64,
        turn: f64,
    },
}

impl Beyond {
    fn point(&self, t: f64) -> P {
        match *self {
            Beyond::Line { at, dir } => {
                let ([x, y], [dx, dy]) = (at, dir);
                [x + dx * t, y + dy * t]
            }
            Beyond::Circle {
                at,
                centre,
                radius,
                turn,
            } => {
                let [cx, cy] = centre;
                let [ux, uy] = polar(angle_of(sub(at, centre)) + turn * t);
                [cx + radius * ux, cy + radius * uy]
            }
        }
    }

    /// The unit direction of the trace at `t`, onwards.
    fn direction(&self, t: f64) -> P {
        match *self {
            Beyond::Line { dir, .. } => dir,
            Beyond::Circle {
                at, centre, turn, ..
            } => {
                let [ux, uy] = polar(angle_of(sub(at, centre)) + turn * t);
                [-uy * turn, ux * turn]
            }
        }
    }

    fn piece(&self, from: f64, to: f64) -> Piece {
        match *self {
            Beyond::Line { .. } => Piece::Segment {
                a: self.point(from),
                b: self.point(to),
            },
            Beyond::Circle {
                at,
                centre,
                radius,
                turn,
            } => Piece::Arc {
                centre,
                radius,
                start: angle_of(sub(at, centre)) + turn * from,
                sweep: turn * (to - from),
            },
        }
    }

    /// The parameter of `q`, a point within `near` of the trace ahead of
    /// its start (round a circle less than a whole turn).
    fn parameter(&self, q: P, near: f64) -> Option<f64> {
        let t = match *self {
            Beyond::Line { at, dir } => dot(sub(q, at), dir),
            Beyond::Circle {
                at, centre, turn, ..
            } => (turn * (angle_of(sub(q, centre)) - angle_of(sub(at, centre)))).rem_euclid(TAU),
        };
        (t.is_finite() && length(sub(self.point(t), q)) <= near).then_some(t)
    }

    /// The first parameter ahead of the start at which the trace is `d`
    /// (straight) from the edge's point (the origin), within half a turn
    /// round a circle.
    fn at_distance(&self, d: f64) -> Option<f64> {
        match *self {
            Beyond::Line { at, dir } => {
                // |at + t dir|² = d²; `at` lies nearer the edge than `d`.
                let half = dot(at, dir);
                let rest = dot(at, at) - d * d;
                let disc = half * half - rest;
                let t = -half + disc.sqrt();
                (rest < 0.0 && t.is_finite() && t > 0.0).then_some(t)
            }
            Beyond::Circle {
                at,
                centre,
                radius,
                turn,
            } => {
                // |c + r u(φ)|² = d²: c · u(φ) = (d² - |c|² - r²) / 2r.
                let reach = length(centre);
                let k = (d * d - dot(centre, centre) - radius * radius) / (2.0 * radius);
                let ratio = k / reach;
                if !(ratio.abs() <= 1.0 && reach > 0.0) {
                    return None;
                }
                let base = angle_of(centre);
                let spread = ratio.pacos();
                let from = angle_of(sub(at, centre));
                [base + spread, base - spread]
                    .into_iter()
                    .map(|phi| (turn * (phi - from)).rem_euclid(TAU))
                    .filter(|t| *t > 0.0 && *t <= PI)
                    .min_by(f64::total_cmp)
            }
        }
    }
}

/// The trace of a face along the edge that the plan works out, as a
/// curve in the plane across the edge through the edge's point.
fn plain(plan: &Plan, side: usize) -> Option<Trace> {
    match &plan.section {
        Some(section) => section.traces.get(side).copied(),
        None => plan.into.get(side).map(|into| Trace::Line { into: *into }),
    }
}

/// The piece of `trace` (through the edge's point, the origin) from the
/// origin to `to`, `s` along it.
fn opening(across: &Across, trace: &Trace, to: P, s: f64) -> Piece {
    match trace.circle() {
        None => Piece::Segment {
            a: [0.0, 0.0],
            b: to,
        },
        Some((centre, radius)) => {
            let centre = across.offset(centre);
            let start = angle_of(sub([0.0, 0.0], centre));
            let leaves = across.offset(trace.direction(0.0));
            let [ux, uy] = polar(start);
            let turn = if dot([-uy, ux], leaves) >= 0.0 {
                1.0
            } else {
                -1.0
            };
            Piece::Arc {
                centre,
                radius,
                start,
                sweep: turn * s / radius,
            }
        }
    }
}

/// The edges of `face` that are straight lines along the edge and pass
/// through the plane across it at its middle (a translation along the
/// edge carries the face into itself, so each of them is a place where the
/// face ends in every plane across the edge near the middle), with that
/// point: a line along the edge ([`straight_along`]: to 1e-9 as a sine), or
/// a spline edge that is such a line within the tolerance (a fitted or an
/// imported face's edge), as the construction takes either.
fn along_edges(body: &Body, face: FaceId, across: &Across, tol: f64) -> Vec<(EdgeId, P)> {
    let mut found = Vec::new();
    for edge in face_edges(body, face) {
        let Some(data) = body.edge(edge) else {
            continue;
        };
        let ends = [data.start, data.end].map(|v| body.vertex(v).map(|v| v.point));
        let [Some(a), Some(b)] = ends else {
            continue;
        };
        let Some(on) = straight_along(&data.curve, data.range, [a, b], across.along, tol) else {
            continue;
        };
        let (ta, tb) = (
            (a - across.middle).dot(across.along),
            (b - across.middle).dot(across.along),
        );
        if ta.min(tb) > tol || ta.max(tb) < -tol {
            continue;
        }
        found.push((edge, across.flat(on)));
    }
    found
}

/// A point of the line along the unit `along` that the curve `curve` lies
/// on over `range` (its edge from `start` to `end`), if it lies on one: a
/// line along `along` to 1e-9 as a sine (its origin), or a spline that runs
/// along `along` farther than `tol` from end to end and whose control
/// points over `range` all lie within `tol` of the line along `along`
/// through `start` (`start`). The curve over `range` lies in the convex
/// hull of those control points (every weight positive), and every point
/// of that hull lies within `tol` of the line where its corners do (the
/// points within a distance of a line are a convex set), so every point of
/// the edge does: shown from the control points, not sampled. A spline
/// edge no longer than about twice the tolerance lies within it of a line
/// in any direction, so its run along `along` is asked too, as a line's
/// direction is. A circle or an ellipse is no line.
fn straight_along(
    curve: &Curve3,
    range: (f64, f64),
    [start, end]: [Vec3; 2],
    along: Vec3,
    tol: f64,
) -> Option<Vec3> {
    match curve {
        Curve3::Line(line) => {
            (line.direction().cross(along).length() <= 1e-9).then(|| line.origin())
        }
        Curve3::Nurbs(spline) => {
            // Along `along` from end to end, farther than the tolerance
            // (`!(.. > ..)` is also true for NaN).
            if !((end - start).dot(along).abs() > tol) {
                return None;
            }
            let hull = spline.hull_points(range)?;
            let off_line = |p: &Vec3| {
                let offset = *p - start;
                (offset - along * offset.dot(along)).length()
            };
            hull.iter().all(|p| off_line(p) <= tol).then_some(start)
        }
        Curve3::Circle(_) | Curve3::Ellipse(_) => None,
    }
}

/// A stretch of a trace: a line or an arc, or a piece of a spline's.
#[derive(Clone, Debug)]
enum Stretch {
    Plain(Piece),
    Curve(Vec<curve::Span>),
}

impl Stretch {
    /// Whether it reaches more than `tol` past the segment's line between
    /// the feet ([`reach`]).
    fn past(&self, f0: P, n: P, w: P, len: f64, tol: f64) -> Held {
        match self {
            Stretch::Plain(piece) => {
                if reach(piece, f0, n, w, len) > tol {
                    Held::Shown
                } else {
                    Held::Clear
                }
            }
            Stretch::Curve(spans) => curve::reach(spans, f0, n, w, len, tol),
        }
    }

    /// Whether, from its start (a foot) on, it runs more than `tol` into
    /// the region between the feet ([`runs_in`]).
    fn runs_in(&self, f0: P, n: P, w: P, len: f64, tol: f64) -> Held {
        match self {
            Stretch::Plain(piece) => {
                if runs_in(piece, f0, n, w, len) > tol {
                    Held::Shown
                } else {
                    Held::Clear
                }
            }
            Stretch::Curve(spans) => curve::runs_in(spans, f0, n, w, len, tol),
        }
    }
}

/// A side whose cut line is carried onto the face beyond: its pieces from
/// the edge to the foot, each with its face, and what lies beyond the
/// foot.
struct Carried {
    pieces: [(Stretch, FaceId); 2],
    foot: P,
    /// The face beyond, the direction its trace goes on in at the foot,
    /// and its trace from the foot to where it ends (`None` where its far
    /// edge is not found).
    after: FaceId,
    arrives: P,
    onward: Option<Stretch>,
}

/// What [`carried`] finds of a side.
enum Carry {
    /// Its face does not end short of the plan's foot: nothing is carried.
    Not,
    /// Carried onto the face beyond, its trace worked out.
    Onto(Carried),
    /// Carried onto this face beyond, which goes on smoothly from the face
    /// before, where its trace is not worked out here or what it shows is
    /// not decided: not held.
    Unheld(FaceId),
}

/// The face beyond whose trace is not worked out here: not held where it
/// goes on smoothly from the face before at the smooth edge's point `at`
/// (its normal there square to the trace `leaving` the face before, to
/// the sine `bound`), or where that cannot be told; where it meets the
/// face before at a crease, left to the construction, which carries
/// nothing across a crease.
fn unheld(
    surface: &Surface,
    across: &Across,
    at: P,
    leaving: P,
    bound: f64,
    after: FaceId,
) -> Option<Carry> {
    let point = across.middle + across.lift(at);
    let normal = surface
        .project(point)
        .ok()
        .and_then(|(u, v)| surface.normal(u, v))
        .and_then(|normal| normal.normalized());
    match normal {
        Some(normal) if !(normal.dot(across.lift(leaving)).abs() <= bound) => None,
        _ => Some(Carry::Unheld(after)),
    }
}

/// The trace of side `side` carried onto the face beyond, when its face
/// ends along it (at an edge along the edge) short of the plan's foot,
/// with the foot at the straight distance `d` from the edge (see
/// [`Carry`]). `None` where what lies beyond is left to the construction
/// (see the module documentation).
fn carried<'a>(
    body: &'a Body,
    uses: &[Vec<Use>],
    probe: &LazyProbe<'a>,
    plan: &Plan,
    side: usize,
    across: &Across,
    tolerance: &Tolerance,
) -> Option<Carry> {
    let tol = tolerance.linear;
    let face = *plan.faces.get(side)?;
    let trace = plain(plan, side)?;
    let foot = *plan.feet().get(side)?;
    let reach = trace.coordinate(foot);
    let d = foot.length();
    let near = 2.0 * tol;
    // Where the face ends along its trace: the nearest such edge ahead of
    // the edge itself, short of the foot.
    let mut end: Option<(EdgeId, P, f64)> = None;
    for (edge, q) in along_edges(body, face, across, tol) {
        if edge == plan.edge {
            continue;
        }
        let s = trace.coordinate(across.lift(q));
        let on = length(sub(across.offset(trace.at(s)), q)) <= near;
        if on && s > 16.0 * tol && end.is_none_or(|(_, _, best)| s < best) {
            end = Some((edge, q, s));
        }
    }
    let Some((smooth, at, s)) = end else {
        return Some(Carry::Not);
    };
    if !(s < reach - tol) {
        return Some(Carry::Not);
    }
    let [a, b] = faces_of(uses, smooth)?;
    let after = if a == face { b } else { a };
    if after == face {
        return None;
    }
    // The trace before the smooth edge goes on into the face beyond.
    let leaving = across.offset(trace.direction(s));
    let surface = &body.face(after)?.surface;
    let beyond = match surface {
        Surface::Plane(plane) => {
            let normal = plane.frame().z();
            if normal.dot(across.along).abs() > 1e-9 {
                return None;
            }
            let dir = across.offset(normal.cross(across.along));
            let size = length(dir);
            if !(size > 0.5) {
                return None;
            }
            let sign = if dot(dir, leaving) >= 0.0 { 1.0 } else { -1.0 };
            let [x, y] = dir;
            Beyond::Line {
                at,
                dir: [sign * x / size, sign * y / size],
            }
        }
        Surface::Cylinder(cylinder) => {
            if cylinder.frame().z().cross(across.along).length() > 1e-9 {
                return None;
            }
            let centre = across.flat(cylinder.frame().origin());
            let radius = cylinder.radius();
            let out = sub(at, centre);
            if !((length(out) - radius).abs() <= near.max(1e-12 * radius)) {
                return None;
            }
            let [ox, oy] = out;
            let ahead = dot([-oy, ox], leaving) / radius;
            if !(ahead.abs() >= 0.5) {
                return None;
            }
            Beyond::Circle {
                at,
                centre,
                radius,
                turn: ahead.signum(),
            }
        }
        Surface::Bezier(_) | Surface::Nurbs(_) => {
            let bound = 10.0 * rolling::bend(tolerance, plan.largest());
            return match curve::Profile::of(surface, across, at, leaving, tol) {
                Some(profile) => onto_curve(
                    body,
                    probe,
                    across,
                    tolerance,
                    [face, after],
                    (smooth, at, s),
                    &trace,
                    profile,
                    (leaving, bound, d),
                ),
                None => unheld(surface, across, at, leaving, bound, after),
            };
        }
        Surface::Cone(_) => {
            let bound = 10.0 * rolling::bend(tolerance, plan.largest());
            return unheld(surface, across, at, leaving, bound, after);
        }
        // Neither holds a line along the edge: not where a face ends
        // along it.
        Surface::Sphere(_) | Surface::Torus(_) => return None,
    };
    // Smooth there, as the construction asks of an edge it carries a
    // border across (`rolling::cross`, ten times `bend`); across a crease
    // it carries nothing, and refuses on its own.
    let [lx, ly] = leaving;
    let [bx, by] = beyond.direction(0.0);
    let bound = 10.0 * rolling::bend(tolerance, plan.largest());
    if !((lx * by - ly * bx).abs() <= bound && lx * bx + ly * by > 0.0) {
        return None;
    }
    let at_foot = beyond.at_distance(d)?;
    let foot = beyond.point(at_foot);
    // The face before is the face there, and the foot lies on the face
    // beyond: as the construction takes them.
    let probe = probe
        .get_or_init(|| Probe::new(body, tolerance).ok())
        .as_ref()?;
    let inside = |face: FaceId, q: P| {
        !matches!(
            probe.on_face(face.0 as usize, across.middle + across.lift(q)),
            Ok(OnFace::Out) | Err(_)
        )
    };
    if !(inside(face, across.offset(trace.at(0.5 * s))) && inside(after, foot)) {
        return None;
    }
    // Where the face beyond ends past the foot.
    let mut ends: Option<f64> = None;
    for (edge, q) in along_edges(body, after, across, tol) {
        if edge == smooth {
            continue;
        }
        if let Some(t) = beyond.parameter(q, near)
            && t > at_foot
            && ends.is_none_or(|best| t < best)
        {
            ends = Some(t);
        }
    }
    Some(Carry::Onto(Carried {
        pieces: [
            (Stretch::Plain(opening(across, &trace, at, s)), face),
            (Stretch::Plain(beyond.piece(0.0, at_foot)), after),
        ],
        foot,
        after,
        arrives: beyond.direction(at_foot),
        onward: ends.map(|ends| Stretch::Plain(beyond.piece(at_foot, ends))),
    }))
}

/// [`carried`] where the face beyond (`faces`: the face before and it) is
/// a spline extruded along the edge, its trace `profile`, the smooth edge
/// `smooth` at the point `at`, `s` along the face before's `trace`; the
/// trace leaving the face before along the unit `leaving`, smooth to the
/// sine `bound`; the foot `d` (straight) from the edge.
#[allow(clippy::too_many_arguments)]
fn onto_curve<'a>(
    body: &'a Body,
    probe: &LazyProbe<'a>,
    across: &Across,
    tolerance: &Tolerance,
    [face, after]: [FaceId; 2],
    (smooth, at, s): (EdgeId, P, f64),
    trace: &Trace,
    profile: curve::Profile,
    (leaving, bound, d): (P, f64, f64),
) -> Option<Carry> {
    let tol = tolerance.linear;
    let near = 2.0 * tol;
    // Smooth there, as for a plane or a cylinder beyond; across a crease
    // the construction carries nothing, and refuses on its own.
    let [lx, ly] = leaving;
    let Some([bx, by]) = profile.direction(0.0) else {
        return Some(Carry::Unheld(after));
    };
    if !((lx * by - ly * bx).abs() <= bound && lx * bx + ly * by > 0.0) {
        return None;
    }
    // Where the face beyond ends along its trace: the nearest of its
    // edges along the edge ahead of the smooth one.
    let mut ends: Option<f64> = None;
    for (edge, q) in along_edges(body, after, across, tol) {
        if edge == smooth {
            continue;
        }
        if let Some(t) = profile.parameter(across, q, near)
            && t > 0.0
            && ends.is_none_or(|best| t < best)
        {
            ends = Some(t);
        }
    }
    let at_foot = match profile.at_distance(d, ends.unwrap_or_else(|| profile.end())) {
        curve::Foot::At(t) => t,
        // The face beyond ends short of the foot: the construction would
        // carry the cut line on across another edge, which it refuses.
        curve::Foot::Past => return None,
        curve::Foot::Unsure => return Some(Carry::Unheld(after)),
    };
    let (Some(foot), Some(arrives)) = (profile.point(at_foot), profile.direction(at_foot)) else {
        return Some(Carry::Unheld(after));
    };
    // The face before is the face there, and the foot lies on the face
    // beyond: as the construction takes them.
    let probe = probe
        .get_or_init(|| Probe::new(body, tolerance).ok())
        .as_ref()?;
    let inside = |face: FaceId, q: P| {
        !matches!(
            probe.on_face(face.0 as usize, across.middle + across.lift(q)),
            Ok(OnFace::Out) | Err(_)
        )
    };
    if !(inside(face, across.offset(trace.at(0.5 * s))) && inside(after, foot)) {
        return None;
    }
    Some(Carry::Onto(Carried {
        pieces: [
            (Stretch::Plain(opening(across, trace, at, s)), face),
            (Stretch::Curve(profile.part(0.0, at_foot)), after),
        ],
        foot,
        after,
        arrives,
        onward: ends.map(|ends| Stretch::Curve(profile.part(at_foot, ends))),
    }))
}

/// How deep into the region between the feet the piece runs from its
/// start (a foot, on the segment's line through `f0` along the unit `w`,
/// `len` long, whose unit normal `n` points away from the edge): followed
/// from there while it lies on the edge's side of the line and between the
/// lines square to the segment through its ends, the largest of
/// `-(x - f0) · n` on that stretch; zero where it leaves at once. Where it
/// leaves, it is out of the region (back past the line, or beyond a foot);
/// what comes after is not followed.
fn runs_in(piece: &Piece, f0: P, n: P, w: P, len: f64) -> f64 {
    // The piece by a parameter from 0 (its start) to `most`.
    let (most, at): (f64, Box<dyn Fn(f64) -> P>) = match *piece {
        Piece::Segment { a, b } => (
            1.0,
            Box::new(move |t: f64| {
                let ([ax, ay], [bx, by]) = (a, b);
                [ax + (bx - ax) * t, ay + (by - ay) * t]
            }),
        ),
        Piece::Arc {
            centre,
            radius,
            start,
            sweep,
        } => (
            sweep.abs(),
            Box::new(move |t: f64| {
                let ([cx, cy], [ux, uy]) = (centre, polar(start + sweep.signum() * t));
                [cx + radius * ux, cy + radius * uy]
            }),
        ),
    };
    let g = |t: f64| dot(sub(at(t), f0), w);
    let h = |t: f64| dot(sub(at(t), f0), n);
    // Where the piece meets one of the three lines, past its start.
    let mut meets: Vec<f64> = Vec::new();
    match *piece {
        Piece::Segment { a, b } => {
            for (direction, levels) in [(w, [0.0, len]), (n, [0.0, 0.0])] {
                let (value, toward) = (dot(sub(a, f0), direction), dot(sub(b, a), direction));
                for level in levels {
                    if toward != 0.0 {
                        meets.push((level - value) / toward);
                    }
                }
            }
        }
        Piece::Arc {
            centre,
            radius,
            start,
            sweep,
        } => {
            for (direction, levels) in [(w, [0.0, len]), (n, [0.0, 0.0])] {
                let base = dot(sub(centre, f0), direction);
                for level in levels {
                    let ratio = (level - base) / radius;
                    if ratio.abs() <= 1.0 {
                        let spread = ratio.pacos();
                        for phi in [angle_of(direction) + spread, angle_of(direction) - spread] {
                            meets.push((sweep.signum() * (phi - start)).rem_euclid(TAU));
                        }
                    }
                }
            }
        }
    }
    let first = 1e-9 * most;
    let leaves = meets
        .into_iter()
        .filter(|t| *t > first && *t < most)
        .fold(most, f64::min);
    let middle = 0.5 * leaves;
    let gm = g(middle);
    if !(gm >= 0.0 && gm <= len && h(middle) <= 0.0) {
        return 0.0;
    }
    let mut deepest = -h(leaves);
    if let Piece::Arc { start, sweep, .. } = *piece {
        let [nx, ny] = n;
        let t = (sweep.signum() * (angle_of([-nx, -ny]) - start)).rem_euclid(TAU);
        if t > 0.0 && t < leaves {
            deepest = deepest.max(-h(t));
        }
    }
    deepest.max(0.0)
}

/// How far the piece reaches past the line through `f0` along the unit
/// `w` (towards its unit normal `n`, away from the edge), at its points
/// between the lines square to the segment through `f0` and `f0 + len w`:
/// the largest of `(x - f0) · n` there, minus infinity where none of it
/// lies there.
fn reach(piece: &Piece, f0: P, n: P, w: P, len: f64) -> f64 {
    let strip = |x: P| {
        let g = dot(sub(x, f0), w);
        g >= -1e-12 * len && g <= len * (1.0 + 1e-12)
    };
    let height = |x: P| dot(sub(x, f0), n);
    match *piece {
        Piece::Segment { a, b } => {
            let (ga, gb) = (dot(sub(a, f0), w), dot(sub(b, f0), w));
            let at = |t: f64| {
                let ([ax, ay], [bx, by]) = (a, b);
                [ax + (bx - ax) * t, ay + (by - ay) * t]
            };
            let mut ts = vec![0.0, 1.0];
            if gb != ga {
                for g in [0.0, len] {
                    let t = (g - ga) / (gb - ga);
                    if t > 0.0 && t < 1.0 {
                        ts.push(t);
                    }
                }
            }
            ts.into_iter()
                .map(at)
                .filter(|x| strip(*x))
                .map(height)
                .fold(f64::NEG_INFINITY, f64::max)
        }
        Piece::Arc {
            centre,
            radius,
            start,
            sweep,
        } => {
            // The largest of a linear function on the arc where it lies
            // in the strip: at an end of the arc, where it crosses a side
            // of the strip, or where the function is largest round the
            // circle.
            let point = |phi: f64| {
                let ([cx, cy], [ux, uy]) = (centre, polar(phi));
                [cx + radius * ux, cy + radius * uy]
            };
            let mut angles = vec![start, start + sweep];
            angles.push(angle_of(n));
            let base = dot(sub(centre, f0), w);
            for g in [0.0, len] {
                let ratio = (g - base) / radius;
                if ratio.abs() <= 1.0 {
                    let spread = ratio.pacos();
                    angles.push(angle_of(w) + spread);
                    angles.push(angle_of(w) - spread);
                }
            }
            let within = |phi: f64| {
                let ahead = (sweep.signum() * (phi - start)).rem_euclid(TAU);
                ahead <= sweep.abs() || (TAU - ahead) <= 1e-12
            };
            angles
                .into_iter()
                .filter(|phi| within(*phi))
                .map(point)
                .filter(|x| strip(*x))
                .map(height)
                .fold(f64::NEG_INFINITY, f64::max)
        }
    }
}

/// The face the chamfer of `plan` (a chamfer built in place: in its plane
/// across the edge, the cut lines at the straight distances `distances`)
/// is shown to pass through (`Reason::Through`), or the face beyond onto
/// which its cut line is carried and not held (`Reason::CarriedUnheld`),
/// where its cut line on a side is carried across a smooth edge of that
/// side's face onto the face beyond (see the module documentation). `None`
/// where nothing is carried, where it is clear of the faces, or where what
/// is carried is left to the construction.
pub(super) fn through<'a>(
    body: &'a Body,
    uses: &[Vec<Use>],
    probe: &LazyProbe<'a>,
    plan: &Plan,
    tolerance: &Tolerance,
) -> Option<(FaceId, Reason)> {
    let tol = tolerance.linear;
    let Path::Line {
        start,
        along,
        length: edge_length,
    } = plan.path
    else {
        return None;
    };
    if plan.round.is_some() {
        return None;
    }
    let [into, _] = plan.into;
    let e1 = (into - along * into.dot(along)).normalized()?;
    let across = Across {
        middle: start + along * (0.5 * edge_length),
        along,
        e1,
        e2: along.cross(e1),
    };
    let mut sides = [None, None];
    for (side, slot) in sides.iter_mut().enumerate() {
        *slot = match carried(body, uses, probe, plan, side, &across, tolerance)? {
            Carry::Not => None,
            Carry::Onto(carried) => Some(carried),
            Carry::Unheld(face) => return Some((face, Reason::CarriedUnheld)),
        };
    }
    if sides.iter().all(Option::is_none) {
        return None;
    }
    let plan_feet = plan.feet();
    let feet: Vec<P> = sides
        .iter()
        .zip(plan_feet)
        .map(|(c, f)| c.as_ref().map_or_else(|| across.offset(f), |c| c.foot))
        .collect();
    let [f0, f1] = <[P; 2]>::try_from(feet).ok()?;
    let len = length(sub(f1, f0));
    if !(len > 16.0 * tol) {
        return None;
    }
    let [wx, wy] = sub(f1, f0);
    let w = [wx / len, wy / len];
    let mut n = [-w[1], w[0]];
    if dot(n, f0) < 0.0 {
        n = [w[1], -w[0]];
    }
    // The edge's point (the origin) lies on the other side of the line.
    if !(dot(n, f0) > tol) {
        return None;
    }
    let feet3 = [across.lift(f0), across.lift(f1)];
    for (side, carried) in sides.iter().enumerate() {
        match carried {
            Some(c) => {
                // The trace from the edge to the foot past the segment.
                for (stretch, face) in &c.pieces {
                    match stretch.past(f0, n, w, len, tol) {
                        Held::Shown => return Some((*face, Reason::Through)),
                        Held::Undecided => return Some((c.after, Reason::CarriedUnheld)),
                        Held::Clear => {}
                    }
                }
                // Coming to the foot from past the line (or along it): the
                // face beyond the foot in the region between the feet,
                // followed up to where that face ends (its nearest straight
                // edge along the edge ahead of the foot, a line or a spline
                // that is one: `along_edges`); not looked at where no such
                // edge is found (the other side is still held).
                if dot(c.arrives, n) < SMOOTH_SINE
                    && let Some(onward) = &c.onward
                {
                    match onward.runs_in(f0, n, w, len, tol) {
                        Held::Shown => return Some((c.after, Reason::Through)),
                        Held::Undecided => return Some((c.after, Reason::CarriedUnheld)),
                        Held::Clear => {}
                    }
                }
            }
            None => {
                // The face's own line or circle through the edge, held as
                // the plan holds it, against the segment to the carried foot.
                let face = *plan.faces.get(side)?;
                let trace = plain(plan, side)?;
                let other = plain(plan, 1 - side)?;
                let traces = if side == 0 {
                    [trace, other]
                } else {
                    [other, trace]
                };
                let normal = outward(body, face, start).ok()?;
                let held = Section {
                    traces,
                    feet: feet3,
                    distances: plan.distances,
                    centre: None,
                };
                if section::enters_side(&held, [normal, normal], plan.convex, tol, side) {
                    return Some((face, Reason::Through));
                }
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use craft3d_geom::{Circle, Line, NurbsCurve};
    use craft3d_math::Frame;

    /// The spline of one span on `points` (its degree one less), clamped.
    fn spline(points: Vec<Vec3>) -> Curve3 {
        let degree = points.len() - 1;
        let mut knots = vec![0.0; degree + 1];
        knots.extend(vec![1.0; degree + 1]);
        let weights = vec![1.0; points.len()];
        Curve3::Nurbs(NurbsCurve::new(degree, knots, points, weights).unwrap())
    }

    #[test]
    fn an_edge_is_straight_along_a_direction_where_its_control_points_show_it() {
        let along = Vec3::new(1.0, 2.0, -2.0) * (1.0 / 3.0);
        let across = Vec3::new(2.0, -1.0, 0.0).normalized().unwrap();
        for k in [1e-3, 1.0, 1e6] {
            let tol = 1e-6 * k;
            let start = Vec3::new(400.0, -300.0, 250.0) * k;
            let on = |s: f64| start + along * (s * k);
            let range = (0.0, 40.0 * k);
            // A line along it: its origin, as before; slanted by 1e-8: none.
            let line = Line::new(start, along).unwrap();
            let ends = [start, on(40.0)];
            let got = straight_along(&Curve3::Line(line), range, ends, along, tol);
            assert_eq!(got, Some(line.origin()));
            let slanted = Line::new(start, along + Vec3::new(1e-8, 0.0, 0.0)).unwrap();
            assert!(straight_along(&Curve3::Line(slanted), range, ends, along, tol).is_none());
            // A cubic spline on four points of the line, unevenly: the
            // edge's start. Its second point off the line by half the
            // tolerance: still within it; by twice: no line.
            let points = vec![on(0.0), on(7.0), on(31.0), on(40.0)];
            let straight = spline(points.clone());
            let got = straight_along(&straight, (0.0, 1.0), ends, along, tol);
            assert_eq!(got, Some(start));
            for (by, held) in [(0.5, true), (2.0, false)] {
                let mut bent = points.clone();
                bent[1] += across * (by * tol);
                let got = straight_along(&spline(bent), (0.0, 1.0), ends, along, tol);
                assert_eq!(got.is_some(), held, "{k} {by}");
            }
            // A spline edge 0.8 tolerances long across the edge: every
            // point within the tolerance of the line along it through its
            // start (taken for one until the review of 2026-11-29), but it
            // does not run along it, and is no edge along it, as a line
            // across it is not; a spline edge along it, 1.5 tolerances
            // long: one, its run past the tolerance.
            let short = start + across * (0.8 * tol);
            let points = vec![start, (start + short) * 0.5, short];
            let got = straight_along(&spline(points), (0.0, 1.0), [start, short], along, tol);
            assert!(got.is_none(), "{k}");
            let short = start + along * (1.5 * tol);
            let points = vec![start, (start + short) * 0.5, short];
            let got = straight_along(&spline(points), (0.0, 1.0), [start, short], along, tol);
            assert_eq!(got, Some(start), "{k}");
            let line = Line::new(start, across).unwrap();
            let got = straight_along(&Curve3::Line(line), range, [start, short], along, tol);
            assert!(got.is_none(), "{k}");
            // Straight, but along another direction: no line along it.
            let other = Vec3::new(2.0, 1.0, 2.0) * (1.0 / 3.0);
            let points = vec![
                start,
                start + other * (20.0 * k),
                start + other * (40.0 * k),
            ];
            let far = start + other * (40.0 * k);
            let sideways = spline(points);
            let got = straight_along(&sideways, (0.0, 1.0), [start, far], along, tol);
            assert!(got.is_none());
            // A polyline bent at the middle of its domain: straight over its
            // first half, which is all an edge over that range holds, not
            // over the whole.
            let polyline = Curve3::Nurbs(
                NurbsCurve::new(
                    1,
                    vec![0.0, 0.0, 0.5, 1.0, 1.0],
                    vec![on(0.0), on(20.0), on(20.0) + across * k],
                    vec![1.0; 3],
                )
                .unwrap(),
            );
            let half = straight_along(&polyline, (0.0, 0.5), [start, on(20.0)], along, tol);
            assert_eq!(half, Some(start));
            let bent = [start, on(20.0) + across * k];
            assert!(straight_along(&polyline, (0.0, 1.0), bent, along, tol).is_none());
            // A circle is no line.
            let frame = Frame::new(start, along, across).unwrap();
            let circle = Curve3::Circle(Circle::new(frame, 5.0 * k).unwrap());
            let got = straight_along(&circle, (0.0, 1.0), [start, start], along, tol);
            assert!(got.is_none());
        }
    }
}
