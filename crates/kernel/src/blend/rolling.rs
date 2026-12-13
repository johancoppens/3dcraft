//! Blends whose face has no closed form: a fillet along an edge between
//! faces that are not a plane and a cylinder along a straight edge or
//! surfaces of revolution about a circle's axis (a straight edge between
//! a plane and a cone, an edge of a lofted blade, the curve where a blade
//! meets a hub), and a chamfer along such an edge.
//!
//! **The face.** A fillet is the surface a ball of the radius sweeps as it
//! rolls along the edge touching both faces: the balls' centres (the
//! spine) are the points the radius away from both surfaces, on the
//! material's side at a convex edge and on the other at a concave one.
//! Each ball is found in a plane across the edge (through a point of the
//! edge, square to it; past the ends of the edge along its tangent
//! there), by moving its centre to where the two tangent planes at the
//! nearest points of the surfaces, moved by the radius, cross that plane,
//! until it stops moving. The face meets each ball in the short arc
//! between the two points where the ball touches the faces, a circle of
//! the radius in the plane of the centre and those two points. Which
//! plane across the edge picks a ball does not matter for the surface:
//! the balls that touch both faces are one family, and the planes only
//! choose which of them are sampled. A chamfer is, in each such plane,
//! the line between the two points of the faces the distances away from
//! the edge's point (a straight distance, measured in the plane); a
//! chamfer by a distance and an angle, the line that leaves the first
//! face's trace in the plane at the angle, from its point the distance
//! away, as far as the second face ([`Solver::angled`]), so that where
//! the angle between the faces changes along the edge, the second cut
//! line comes nearer or goes further with it.
//!
//! **The approximation.** Each arc is a rational quadratic, exact; the
//! arcs (or the chamfer lines) of a row of planes are joined into one
//! B-spline surface by interpolating their homogeneous control points
//! with a cubic, so the surface passes through every sampled section
//! exactly. Between two samples it is held against the exact section
//! there, point for point in the same parameter, and samples are added
//! until every such distance is below a quarter of the tolerance: that
//! bounds the distance to the true surface from above. The two borders of
//! the surface (where it touches the faces) are its own iso-curves, so the
//! face and the faces beside it share their edges exactly; each is proven
//! within a quarter of the tolerance of its face between the samples.
//!
//! **Where it ends.** An edge that ends in a vertex of exactly three
//! faces (the two of the edge and a third one across it): the blend face
//! is continued past the vertex until it is wholly out of the third face,
//! and cut where it crosses that face's surface, along a curve fitted to
//! points found exactly (and proven within a quarter of the tolerance of
//! both surfaces between them, `geom::certify`). The two other edges at the vertex are shortened to where the
//! borders of the blend reach them, the third face gets the cut curve in
//! place of the corner, and the edge becomes the blend face.
//!
//! **A closed edge** (one vertex no other edge passes through) has no
//! ends: the sections go round it (a fillet's in the planes square to the
//! closed path of the balls' centres, which turn smoothly where the edge
//! is a fitted curve whose planes would not), the surface is the closed
//! cubic through them, and the blend face is the ring between its two
//! borders.
//!
//! **A radius that varies along the edge** ([`super::law`]): the ball in
//! the plane at a point of the edge has the radius the law gives there,
//! by the edge's length. The face is the arcs between the feet of those
//! balls, which is not their envelope, so its normal across a section is
//! had from the derivative of the section along the edge ([`slope`]). Built
//! along an open edge on its own.
//!
//! **Chains and meets.** Edges that go on smoothly into each other are
//! blended as one chain, and two fillets that end in one vertex at an
//! angle meet there: see [`chain`].
//!
//! **What is refused** (with the reason): an edge that ends in a vertex of
//! more than three faces, or where blended edges meet in any other way
//! than a chain or a meet; a closed edge whose vertex other edges pass
//! through; a chamfer by an angle that, somewhere along its edge, asks for
//! more than its faces leave of half a turn ([`angle_fits`]), or that is
//! too narrow at the middle of its edge ([`narrow`]); a blend whose borders leave the
//! edges at its ends (too large), or run off a face beside the edge along
//! the way; a surface that cannot be followed (a ball that does not
//! settle, an arc of half a turn or more); an approximation that does not
//! come within the tolerance in the samples allowed. The body is changed in place (every other entity
//! keeps its number), passes `craft3d_topo::check` and the tangency test
//! of [`super`]; whether a large blend runs into a face further away is
//! not seen here: the caller looks for places where the body passes
//! through itself, as for a loft.

// `!(x > 0.0)` is deliberate: unlike `x <= 0.0` it is also true for NaN.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use super::{BlendError, Blended, Face, Reason, Request, Size, law, lost, refused};
use crate::KernelError;
use crate::chamfer::ChamferSize;
use crate::shared::curve_through;
use craft3d_geom::certify::{
    Apart, CurveBound, SurfaceBound, Within, curve_on_surface, curves_apart,
};
use craft3d_geom::refine::interpolate;
use craft3d_geom::{Curve3, NurbsCurve, NurbsSurface, Surface};
use craft3d_math::Portable;
use craft3d_math::{Tolerance, Vec3};
use craft3d_topo::{Body, BodyKind, Coedge, Edge, EdgeId, FaceId, Loop, LoopId, Vertex, VertexId};

mod chain;
mod cross;
mod exact;
mod grow;
pub(crate) mod rebuild;
mod shown;
pub(super) use shown::extrusion;
mod slope;
mod stretch;
mod used_up;

/// How many times a step between two sections may be halved to follow
/// the ball from one to the other.
const FOLLOW_DEPTH: u32 = 8;

/// Most samples along one blend face, and across one cut at its end.
const MAX_SAMPLES: usize = 4096;
/// Passes of the refinement: each halves the steps where the surface
/// does not hold.
const PASSES: usize = 16;
/// Passes of the refinement of a fillet whose radius varies along its
/// edge. Where its law joins its continuation past an end of the edge the
/// third derivative of the radius jumps, and the steps there are halved
/// many times over, each pass leaving the next step over its bound by a
/// little (a fade from 3 to 1 over 3 was still 1.04 times over after 16
/// passes, with 192 samples).
const LAW_PASSES: usize = 48;
/// Steps of the search for one ball, and of the search for a nearest point.
const BALL_STEPS: usize = 100;
const FOOT_STEPS: usize = 60;
/// How far a fillet face may turn away from the faces it touches, at
/// least: what the approximation is refined to between samples. It may
/// turn by the document's angular tolerance, or by the angle the linear
/// tolerance makes over the radius, whichever is more: a surface within
/// the linear tolerance of the true one can lean by that much.
const BEND: f64 = 1e-9;

/// The sine to which a blend's normals are refined at `size` (its radius
/// or largest distance): the angular tolerance, [`BEND`] at least, or the
/// angle the linear tolerance makes over the size, whichever is more. The
/// tangency of a fillet along its borders, across a joint and across a
/// crossed smooth edge is measured to ten times it.
pub(super) fn bend(tolerance: &Tolerance, size: f64) -> f64 {
    tolerance.angular.max(BEND).max(tolerance.linear / size)
}

fn refuse(edge: EdgeId, face: Option<FaceId>, reason: Reason) -> BlendError {
    BlendError::Refused {
        edge: Some(edge),
        face,
        reason,
    }
}

/// A face's surface and which way is out.
#[derive(Clone, Copy)]
struct Side<'a> {
    surface: &'a Surface,
    reversed: bool,
    /// Whether the surface, a spline, closes on itself along `u` and
    /// along `v` ([`craft3d_geom::closure::closes`]), for [`Side::wrapped`].
    closes: [bool; 2],
}

impl<'a> Side<'a> {
    /// `surface` as a side, out on its normal's side or (`reversed`) the
    /// other.
    fn on(surface: &'a Surface, reversed: bool) -> Side<'a> {
        Side {
            surface,
            reversed,
            closes: craft3d_geom::closure::closes(surface),
        }
    }

    /// The face `face` of `body` as a side: its surface, out of the body.
    fn of(body: &'a Body, face: FaceId) -> Result<Side<'a>, BlendError> {
        let f = body.face(face).ok_or_else(lost)?;
        Ok(Side::on(&f.surface, f.reversed))
    }

    fn normal(&self, (u, v): (f64, f64)) -> Option<Vec3> {
        let n = self.surface.normal(u, v)?;
        Some(if self.reversed { -n } else { n })
    }

    /// `uv` brought back onto the surface's own parameters where a walk
    /// on it has run round. On the analytic kinds that turn on themselves
    /// (a cylinder, a cone and a sphere about their axis, a torus both
    /// ways) a parameter more than a turn outside its range, by whole
    /// turns: its point is the same, but far out its sines and cosines
    /// lose the digits a walk settles to (a chamfer's foot on a torus
    /// that ran to 44 radians, whose walk then stopped short of settling).
    /// On a spline face that closes on itself (its rows at both ends of a
    /// direction one curve, [`craft3d_geom::closure::closes`]) a parameter
    /// past an end of that direction, by the domain's length: the walk
    /// goes on round the face, not along its end span continued as its
    /// polynomial, which leaves the face's surface past the seam (the
    /// ring of an earlier ring blend's border, its feet lost a few steps
    /// past the seam). Anything else as it is.
    fn wrapped(&self, (u, v): (f64, f64)) -> (f64, f64) {
        let ((u0, u1), (v0, v1)) = self.surface.domain();
        let round = |x: f64, (lo, hi): (f64, f64)| {
            let period = hi - lo;
            if x.is_finite() && period > 0.0 && period.is_finite() {
                lo + (x - lo).rem_euclid(period)
            } else {
                x
            }
        };
        match self.surface {
            Surface::Bezier(_) | Surface::Nurbs(_) => {
                let past_u = !(u >= u0 && u <= u1);
                let past_v = !(v >= v0 && v <= v1);
                if !(past_u || past_v) {
                    return (u, v);
                }
                let [closes_u, closes_v] = self.closes;
                (
                    if past_u && closes_u {
                        round(u, (u0, u1))
                    } else {
                        u
                    },
                    if past_v && closes_v {
                        round(v, (v0, v1))
                    } else {
                        v
                    },
                )
            }
            _ => {
                let far = |x: f64, period: Option<f64>, (lo, hi): (f64, f64)| match period {
                    Some(p) if x < lo - p || x > hi + p => round(x, (lo, lo + p)),
                    _ => x,
                };
                (
                    far(u, self.surface.period_u(), (u0, u1)),
                    far(v, self.surface.period_v(), (v0, v1)),
                )
            }
        }
    }

    /// The point of the surface nearest `p`, from parameters near it: in
    /// closed form for the analytic surfaces, by Gauss-Newton steps for a
    /// spline surface (whose end spans continue past its domain as the
    /// polynomials they are, so a blend can be continued past the edge of
    /// a lofted face).
    fn foot(&self, p: Vec3, start: (f64, f64)) -> Option<((f64, f64), Vec3)> {
        if !matches!(self.surface, Surface::Bezier(_) | Surface::Nurbs(_)) {
            let uv = self.surface.project(p).ok()?;
            return Some((uv, self.surface.eval(uv.0, uv.1)));
        }
        let (mut u, mut v) = start;
        for _ in 0..FOOT_STEPS {
            let (s, su, sv) = self.surface.derivatives(u, v);
            let r = p - s;
            let (a, b, c) = (su.dot(su), su.dot(sv), sv.dot(sv));
            let det = a * c - b * b;
            if !(det.abs() > 0.0) || !det.is_finite() {
                return None;
            }
            let (ru, rv) = (su.dot(r), sv.dot(r));
            let du = (c * ru - b * rv) / det;
            let dv = (a * rv - b * ru) / det;
            (u, v) = self.wrapped((u + du, v + dv));
            if !(u.is_finite() && v.is_finite()) {
                return None;
            }
            let moved = (su * du + sv * dv).length();
            if moved <= 1e-15 * (1.0 + s.length()) {
                break;
            }
        }
        let point = self.surface.eval(u, v);
        point.is_finite().then_some(((u, v), point))
    }

    /// Signed distance from the surface: positive on the outer side.
    fn signed(&self, p: Vec3, start: (f64, f64)) -> Option<(f64, (f64, f64))> {
        let (uv, foot) = self.foot(p, start)?;
        let n = self.normal(uv)?;
        Some(((p - foot).dot(n), uv))
    }
}

/// Where a plane across the edge is: the point and the unit normal.
#[derive(Clone, Copy, Debug)]
struct Across {
    point: Vec3,
    normal: Vec3,
}

/// The edge as a family of planes across it: `s` from 0 at its start to
/// 1 at its end, and along the curve continued past either end. `range`
/// runs from the curve's parameter at `s = 0` to the one at `s = 1`, so an
/// edge followed against its curve has it the other way round.
struct Spine<'a> {
    curve: &'a Curve3,
    range: (f64, f64),
    /// A closed edge: `s` goes round, a whole turn per unit.
    closed: bool,
    /// Planes the family turns into at `s = 0` and `s = 1` (the joints of
    /// a chain, where the next edge's blend face begins): over `turn` of
    /// `s` from that end the plane across the edge is blended into it, so
    /// the section at the end lies in exactly that plane.
    joints: [Option<Across>; 2],
    turn: f64,
}

impl Spine<'_> {
    /// The plane across the curve at `s`, as it is.
    fn plain(&self, s: f64) -> Option<Across> {
        let (t0, t1) = self.range;
        // Past the ends the curve goes on as it is (a spline's end spans
        // as the polynomials they are), so the planes turn smoothly.
        let s = if self.closed { s.rem_euclid(1.0) } else { s };
        let t = t0 + s * (t1 - t0);
        let (point, d) = self.curve.derivatives(t);
        let normal = (d * (t1 - t0)).normalized()?;
        point.is_finite().then_some(Across { point, normal })
    }

    /// The edge's curvature vector at `s` (its curvature times the unit
    /// normal towards the centre of curvature): the planes across the edge
    /// at `s` and next to it meet in the line through the edge's point a
    /// curvature's reciprocal along that normal. `None` with joints (the
    /// planes are turned there) or where the curve has none.
    fn meeting(&self, s: f64) -> Option<Vec3> {
        if self.joints.iter().any(Option::is_some) {
            return None;
        }
        let (t0, t1) = self.range;
        let s = if self.closed { s.rem_euclid(1.0) } else { s };
        craft3d_geom::curvature::curve_curvature(self.curve, t0 + s * (t1 - t0)).map(|(k, _)| k)
    }

    fn at(&self, s: f64) -> Option<Across> {
        let plain = self.plain(s)?;
        // Near an end with a joint, the plane is moved by what turns the
        // plane across the curve at that end into the joint's, weighted
        // from 1 at the end to 0 at `turn` from it (flat to the third
        // derivative at both): at the end it is the joint's plane, and
        // the planes keep moving along the curve as they do elsewhere.
        let (mut n, mut d) = (plain.normal, plain.normal.dot(plain.point));
        let [first, last] = self.joints;
        for (end, joint) in [(0.0, first), (1.0, last)] {
            let Some(joint) = joint else { continue };
            if !(self.turn > 0.0) {
                return None;
            }
            let x = (1.0 - (s - end).abs() / self.turn).clamp(0.0, 1.0);
            if !(x > 0.0) {
                continue;
            }
            let w = x.ppowi(4) * (35.0 + x * (-84.0 + x * (70.0 - 20.0 * x)));
            let there = self.plain(end)?;
            n += (joint.normal - there.normal) * w;
            d += (joint.normal.dot(joint.point) - there.normal.dot(there.point)) * w;
        }
        let length = n.length();
        if !(length > 1e-3) {
            return None;
        }
        let normal = n * (1.0 / length);
        let point = plain.point + n * ((d - n.dot(plain.point)) / (length * length));
        (point.is_finite() && normal.is_finite()).then_some(Across { point, normal })
    }
}

/// One section of the blend face: its two ends on the faces (with the
/// faces' parameters there) and, for a fillet, the ball's centre.
#[derive(Clone, Copy, Debug)]
struct Section {
    feet: [Vec3; 2],
    params: [(f64, f64); 2],
    centre: Option<Vec3>,
    /// A section drawn into a point (the tip of a fillet whose radius
    /// runs to nothing there): both feet and the centre are that point,
    /// and this is the weight of the arc's middle control point in the
    /// limit, the cosine of half the angle between the directions from
    /// the centre to the feet.
    pole: Option<f64>,
}

impl Section {
    /// The control points and weights of the section's curve: the
    /// rational quadratic arc of the ball, or the chamfer line.
    fn net(&self) -> Option<Vec<(Vec3, f64)>> {
        let [q1, q2] = self.feet;
        let Some(c) = self.centre else {
            return Some(vec![(q1, 1.0), (q2, 1.0)]);
        };
        if let Some(weight) = self.pole {
            return Some(vec![(q1, 1.0), (c, weight), (q2, 1.0)]);
        }
        let (a, b) = (q1 - c, q2 - c);
        let r = a.length();
        let cosine = (a.dot(b) / (r * b.length())).clamp(-1.0, 1.0);
        let half = 0.5 * cosine.pacos();
        // An arc of half a turn or more has no single quadratic.
        if !(half < 0.5 * std::f64::consts::PI * (1.0 - 1e-6)) {
            return None;
        }
        let w = half.pcos();
        let middle = (a + b).normalized()?;
        Some(vec![(q1, 1.0), (c + middle * (r / w), w), (q2, 1.0)])
    }

    /// The point at `v` (0 to 1) of the section's curve.
    fn eval(&self, v: f64) -> Option<Vec3> {
        let net = self.net()?;
        let point = match net.as_slice() {
            [(p0, _), (p1, _)] => *p0 * (1.0 - v) + *p1 * v,
            [(p0, w0), (p1, w1), (p2, w2)] => {
                let b = [(1.0 - v) * (1.0 - v), 2.0 * v * (1.0 - v), v * v];
                let w = b[0] * w0 + b[1] * w1 + b[2] * w2;
                (*p0 * (b[0] * w0) + *p1 * (b[1] * w1) + *p2 * (b[2] * w2)) * (1.0 / w)
            }
            _ => return None,
        };
        Some(point)
    }
}

/// What is blended and how.
#[derive(Clone, Copy, Debug)]
enum Shape {
    /// A fillet: its radius, and whether the edge is convex.
    Ball { radius: f64, convex: bool },
    /// A chamfer: the distances along the first and the second face.
    Cut { distances: [f64; 2] },
    /// A chamfer by a distance and an angle ([`Solver::angled`]): in each
    /// plane across the edge the first cut point is `distance` from the
    /// edge's point (as a chamfer by two distances has it), and the second
    /// is where the line that leaves the first face's trace there at
    /// `angle` (radians, inside the corner the chamfer cuts away at a
    /// convex edge or fills at a concave one) meets the second face. Where
    /// the angle between the faces changes along the edge, so does the
    /// second distance. `reach`: the second distance in the plane at the
    /// middle of the edge by the faces' tangent planes there (the sine
    /// rule, [`Shape::angled`]), which sizes what the shape's size sizes
    /// (the steps along the edge, how far past an end it is followed, the
    /// scale).
    Angle {
        distance: f64,
        angle: f64,
        convex: bool,
        reach: f64,
    },
}

impl Shape {
    fn size(&self) -> f64 {
        match *self {
            Shape::Ball { radius, .. } => radius,
            Shape::Cut { distances } => distances[0].max(distances[1]),
            Shape::Angle {
                distance, reach, ..
            } => distance.max(reach),
        }
    }

    /// A chamfer of `distance` along the first face and `angle` from it,
    /// along an edge whose directions into its faces at the middle are
    /// `into` (the first face's first): refused unless the angle is more
    /// than zero and less than what is left of half a turn by the angle
    /// between the faces there, so that the triangle of the edge's point
    /// and the two cut points in the faces' tangent planes exists (its
    /// second side, by the sine rule, is `reach`). Along the edge the
    /// angle is held to the faces where they meet ([`angle_fits`]).
    fn angled(
        edge: EdgeId,
        distance: f64,
        angle: f64,
        into: [Vec3; 2],
        convex: bool,
    ) -> Result<Shape, BlendError> {
        let [a, b] = into;
        let between = a.dot(b).clamp(-1.0, 1.0).pacos();
        if !(distance.is_finite() && distance > 0.0) {
            return Err(KernelError::InvalidSize {
                name: "distance",
                value: distance,
            }
            .into());
        }
        if !(angle.is_finite() && angle > 0.0 && angle + between < std::f64::consts::PI) {
            return Err(refuse(edge, None, Reason::Angle));
        }
        let reach = distance * angle.psin() / (angle + between).psin();
        if !(reach.is_finite() && reach > 0.0) {
            return Err(refuse(edge, None, Reason::Angle));
        }
        Ok(Shape::Angle {
            distance,
            angle,
            convex,
            reach,
        })
    }
}

/// Planes across an edge in which a chamfer's angle is held to the angle
/// between its faces ([`angle_fits`]): evenly in its parameter, both ends
/// included.
const ANGLE_PLANES: u32 = 64;

/// `Ok` unless the chamfer of `item`, by a distance and an angle, is shown
/// to ask for more than the faces leave of half a turn somewhere along its
/// edge: in each of 65 planes across it (evenly in its parameter, both ends
/// included) the angle between the faces where they meet (between the
/// directions into them square to the edge, in their tangent planes at the
/// edge's point) and the angle asked have to come to less than half a turn,
/// or the chamfer's line at that angle from the first face runs away from
/// the second face there (between two planes the faces' tangent planes; a
/// curved face may still turn back to meet it, or a straight one not,
/// which the construction finds). Refused as [`Reason::Angle`]: in true
/// words, since in that plane the angle is not less than what is left of
/// half a turn by the angle between the faces. A plane where a face has no
/// normal at the edge's point is passed over. A search, not a proof:
/// between two planes such a stretch is not seen, and the construction,
/// which finds no section there, refuses the chamfer as not followed.
fn angle_fits(body: &Body, item: &Item) -> Result<(), BlendError> {
    let Size::Chamfer(ChamferSize::DistanceAngle { angle, .. }) = item.request.size else {
        return Ok(());
    };
    let edge = item.request.edge;
    let data = body.edge(edge).ok_or_else(lost)?;
    let sides = [
        Side::of(body, item.faces[0])?,
        Side::of(body, item.faces[1])?,
    ];
    let (t0, t1) = data.range;
    // The direction into a face square to the edge at its parameter `t`,
    // unsigned.
    let into_at = |side: &Side<'_>, t: f64| -> Option<Vec3> {
        let (e, d) = data.curve.derivatives(t);
        let uv = side.surface.project(e).ok()?;
        side.normal(uv)?.cross(d).normalized()
    };
    // Which way into each face, as at the middle (where a face has no
    // normal there, nothing is held here: the construction says).
    let mut signs = [1.0_f64; 2];
    for (k, (side, sign)) in sides.iter().zip(signs.iter_mut()).enumerate() {
        let Some(middle) = into_at(side, 0.5 * (t0 + t1)) else {
            return Ok(());
        };
        if middle.dot(*item.into.get(k).ok_or_else(lost)?) < 0.0 {
            *sign = -1.0;
        }
    }
    for j in 0..=ANGLE_PLANES {
        let t = t0 + (t1 - t0) * f64::from(j) / f64::from(ANGLE_PLANES);
        let (Some(a), Some(b)) = (into_at(&sides[0], t), into_at(&sides[1], t)) else {
            continue;
        };
        let between = (a * signs[0]).dot(b * signs[1]).clamp(-1.0, 1.0).pacos();
        if !(angle + between < std::f64::consts::PI) {
            return Err(refuse(edge, None, Reason::Angle));
        }
    }
    Ok(())
}

struct Solver<'a> {
    spine: Spine<'a>,
    sides: [Side<'a>; 2],
    shape: Shape,
    scale: f64,
    /// Where a motion carries the edge and both faces into themselves:
    /// every section is the first one moved by it ([`exact`]).
    moved: Option<exact::Moved>,
    /// How little a ball's centre may still move per step and be settled,
    /// past what rounding leaves of `scale` (`0`: rounding alone). A ball
    /// on fitted surfaces of high degree whose feet are found only to
    /// about 1e-12 of the part's size never settles to rounding (its
    /// centre jitters by about 1e-8 of a part of 300 mm); one rebuilt
    /// between offsets ([`rebuild`]) is settled at a hundredth of the
    /// tolerance, a twenty-fifth of the share its surface is held to.
    settle: f64,
    /// A fillet whose radius varies along the edge ([`law`]): the ball in
    /// the plane at `s` has the radius the law gives there. `None`: the
    /// shape's own radius all along.
    law: Option<&'a law::Along<'a>>,
}

impl Solver<'_> {
    /// The section in the plane at `s`, started from `near` (a section
    /// nearby).
    fn section(&self, s: f64, near: &Section) -> Option<Section> {
        if let Some(moved) = &self.moved {
            return moved.at(s, self.sides);
        }
        crate::work::blend_section();
        let across = self.spine.at(s)?;
        match self.shape {
            Shape::Ball { radius, convex } => match self.law {
                Some(law) => {
                    let radius = law.radius(s)?;
                    self.ball(across, &resized(near, across, radius)?, radius, convex)
                }
                None => self.ball(across, near, radius, convex),
            },
            Shape::Cut { distances } => self.cut(across, near, distances),
            Shape::Angle {
                distance,
                angle,
                convex,
                ..
            } => self.angled(across, near, distance, angle, convex),
        }
    }

    /// The size of the blend in the plane at `s`: the radius a law gives
    /// there, or the shape's own.
    fn size_at(&self, s: f64) -> Option<f64> {
        match self.law {
            Some(law) => law.radius(s),
            None => Some(self.shape.size()),
        }
    }

    /// The section at `to`, followed from `near` (the section at `from`):
    /// directly, or where that does not settle (the ball moves a long way
    /// for the step, under a face that curves tightly) or settles on
    /// another section than the one `near` goes on into ([`Solver::goes_on`])
    /// through sections in between, halving the step up to `depth` times.
    fn follow(&self, from: f64, near: &Section, to: f64, depth: u32) -> Option<Section> {
        if let Some(found) = self.section(to, near)
            && self.goes_on(from, near, to, &found)
        {
            return Some(found);
        }
        if depth == 0 {
            return None;
        }
        let middle = 0.5 * (from + to);
        let half = self.follow(from, near, middle, depth - 1)?;
        self.follow(middle, &half, to, depth - 1)
    }

    /// Whether `found`, the section at `to` found from `near` (the section
    /// at `from`), is the one `near` goes on into: each of its feet, and a
    /// ball's centre, offset from the plane's point less than a right angle
    /// from where it was in `near`; and the turn from the first foot's
    /// offset to the second's the same way round in both (the triangle of
    /// the plane's point and the feet keeps its orientation about the
    /// plane's normal). The second holds where the first cannot: a foot
    /// and its mirror across the other face's trace (a torus's cut point
    /// above the cap's plane and below it) are less than a right angle
    /// apart once the cut lies less than 45 degrees above that plane (a
    /// chamfer longer than the tube's radius times the square root of two
    /// along it), and the triangle turns over all the same; a family of
    /// sections turns its triangle only through a pinch, where the two
    /// feet lie on one line from the edge (and a turn under a twentieth of
    /// a radian says nothing). A step's search settles on the nearest section
    /// its start lies in the pull of, and where a face's trace across the
    /// edge holds a second point the distance from the edge (the torus
    /// beside a revolved circle's rim, on both sides of the cap's plane: a
    /// chamfer's cut point 0.625 up the torus and its mirror 0.625 down,
    /// 1.24 apart, with a step of 2.4 along the rim) a long step can settle
    /// on that one: the sections then jump to a family that is no face of
    /// the blend. An offset shorter than a quarter of the blend's least
    /// size there (a ball's radius, a chamfer's smaller distance) says
    /// nothing and holds: a section drawn into a point, and a ball's
    /// centre in the planes square to the path of the centres it is
    /// followed along, which lies off that path's point only by how far
    /// the path's cubic is from the centres between those it went through.
    fn goes_on(&self, from: f64, near: &Section, to: f64, found: &Section) -> bool {
        let (Some(was), Some(is)) = (self.spine.at(from), self.spine.at(to)) else {
            return true;
        };
        let least = match self.shape {
            Shape::Ball { .. } => self.size_at(to).unwrap_or(0.0),
            Shape::Cut {
                distances: [first, second],
            } => first.min(second),
            // The second distance at the middle by the faces' tangent
            // planes, as the angle's shape is sized.
            Shape::Angle {
                distance, reach, ..
            } => distance.min(reach),
        };
        let short = 0.25 * least;
        let same = |a: Vec3, b: Vec3| {
            let (x, y) = (a - was.point, b - is.point);
            !(x.length() > short && y.length() > short) || x.dot(y) > 0.0
        };
        // The sine of the turn from the first foot's offset to the second's,
        // about the plane's normal (`None`: an offset too short to say).
        let turn = |x: &Section, at: &Across| {
            let [a, b] = x.feet.map(|f| f - at.point);
            let (la, lb) = (a.length(), b.length());
            (la > short && lb > short).then(|| a.cross(b).dot(at.normal) / (la * lb))
        };
        let kept = match (turn(near, &was), turn(found, &is)) {
            (Some(x), Some(y)) if x.abs() > 0.05 && y.abs() > 0.05 => x * y > 0.0,
            _ => true,
        };
        kept && near.feet.iter().zip(&found.feet).all(|(a, b)| same(*a, *b))
            && match (near.centre, found.centre) {
                (Some(a), Some(b)) => same(a, b),
                _ => true,
            }
    }

    fn ball(&self, across: Across, near: &Section, radius: f64, convex: bool) -> Option<Section> {
        let inward = if convex { -radius } else { radius };
        let mut centre = near.centre?;
        // Into the plane first.
        centre = centre - across.normal * (centre - across.point).dot(across.normal);
        let mut params = near.params;
        let mut feet = near.feet;
        let mut settled = false;
        for _ in 0..BALL_STEPS {
            let mut normals = [Vec3::ZERO; 2];
            for k in 0..2 {
                let (side, start) = (self.sides.get(k)?, *params.get(k)?);
                let (uv, foot) = side.foot(centre, start)?;
                *params.get_mut(k)? = uv;
                *feet.get_mut(k)? = foot;
                *normals.get_mut(k)? = side.normal(uv)?;
            }
            // n_k · x = n_k · foot_k + inward; normal · x = normal · point.
            let [n1, n2] = normals;
            let [f1, f2] = feet;
            let rows = [n1, n2, across.normal];
            let rhs = [
                n1.dot(f1) + inward,
                n2.dot(f2) + inward,
                across.normal.dot(across.point),
            ];
            let next = solve3(rows, rhs)?;
            // A Newton step on the two distances; never more than half
            // the radius at once, so a poor start (two faces that curve
            // tightly under the ball) does not throw it away.
            let step = next - centre;
            let length = step.length();
            let next = if length > 0.5 * radius {
                centre + step * (0.5 * radius / length)
            } else {
                next
            };
            let moved = next.distance(centre);
            centre = next;
            if moved <= (1e-14 * self.scale).max(self.settle) {
                settled = true;
                break;
            }
        }
        if !settled {
            return None;
        }
        // The feet of the settled centre, and the ball touches both.
        for k in 0..2 {
            let (side, start) = (self.sides.get(k)?, *params.get(k)?);
            let (uv, foot) = side.foot(centre, start)?;
            *params.get_mut(k)? = uv;
            *feet.get_mut(k)? = foot;
            let n = side.normal(uv)?;
            let offset = centre - foot;
            let off = (offset.length() - radius).abs();
            let square = offset.cross(n).length();
            if !(off <= 1e-9 * self.scale && square <= 1e-7 * radius) {
                return None;
            }
            if offset.dot(n) * inward <= 0.0 {
                return None;
            }
        }
        Some(Section {
            feet,
            params,
            centre: Some(centre),
            pole: None,
        })
    }

    fn cut(&self, across: Across, near: &Section, distances: [f64; 2]) -> Option<Section> {
        let mut feet = near.feet;
        let mut params = near.params;
        for k in 0..2 {
            let side = self.sides.get(k)?;
            let d = *distances.get(k)?;
            // Start where the nearby section's foot is, moved into this
            // plane, and walk on the surface: in the plane, `d` from its
            // point.
            let (uv, point) = cut_point(side, across, *params.get(k)?, d, self.scale)?;
            *feet.get_mut(k)? = point;
            *params.get_mut(k)? = uv;
        }
        Some(Section {
            feet,
            params,
            centre: None,
            pole: None,
        })
    }

    /// A chamfer's section in the plane `across` from `near`, as the shape
    /// asks (by two distances, or by a distance and an angle), without
    /// counting it as the construction's work: what the look at a
    /// chamfer's line against its faces follows its sections by
    /// ([`shown`]). `None` for a fillet.
    fn chord(&self, across: Across, near: &Section) -> Option<Section> {
        match self.shape {
            Shape::Cut { distances } => self.cut(across, near, distances),
            Shape::Angle {
                distance,
                angle,
                convex,
                ..
            } => self.angled(across, near, distance, angle, convex),
            Shape::Ball { .. } => None,
        }
    }

    /// The section of a chamfer by `distance` along the first face and
    /// `angle` from it in the plane `across`, from `near` (a section
    /// nearby): the first cut point as a chamfer by two distances finds
    /// it, `distance` from the edge's point in the plane; the line that
    /// leaves the first face's trace there at `angle`, turned into the
    /// corner ([`angle_line`]); and the point where that line meets the
    /// second face, ahead of the first cut point ([`on_line`]), each found
    /// from where `near` has it.
    fn angled(
        &self,
        across: Across,
        near: &Section,
        distance: f64,
        angle: f64,
        convex: bool,
    ) -> Option<Section> {
        let [first, second] = self.sides;
        let [start1, start2] = near.params;
        let (uv1, from, along) =
            angle_line(&first, across, start1, distance, angle, convex, self.scale)?;
        let (uv2, to) = on_line(&second, across, start2, from, along, self.scale)?;
        Some(Section {
            feet: [from, to],
            params: [uv1, uv2],
            centre: None,
            pole: None,
        })
    }
}

/// The point of `side`'s surface in the plane `across` at the straight
/// distance `d` from the plane's point, walked on the surface from `start`
/// (its parameters) by Newton's steps on the two equations (in the plane;
/// `d` from its point): its parameters and the point, or `None` where the
/// steps do not settle, at `scale`, or land off either equation.
fn cut_point(
    side: &Side<'_>,
    across: Across,
    start: (f64, f64),
    d: f64,
    scale: f64,
) -> Option<((f64, f64), Vec3)> {
    let mut uv = start;
    let mut done = false;
    for _ in 0..FOOT_STEPS {
        let (s, su, sv) = side.surface.derivatives(uv.0, uv.1);
        let off = s - across.point;
        let f = [off.dot(across.normal), off.dot(off) - d * d];
        let j = [
            [su.dot(across.normal), sv.dot(across.normal)],
            [2.0 * off.dot(su), 2.0 * off.dot(sv)],
        ];
        let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
        if !(det.abs() > 0.0) || !det.is_finite() {
            return None;
        }
        let du = (f[0] * j[1][1] - f[1] * j[0][1]) / det;
        let dv = (f[1] * j[0][0] - f[0] * j[1][0]) / det;
        uv = side.wrapped((uv.0 - du, uv.1 - dv));
        if !(uv.0.is_finite() && uv.1.is_finite()) {
            return None;
        }
        if (su * du + sv * dv).length() <= 1e-15 * scale {
            done = true;
            break;
        }
    }
    let point = side.surface.eval(uv.0, uv.1);
    let off = point - across.point;
    if !done
        || off.dot(across.normal).abs() > 1e-9 * scale
        || (off.length() - d).abs() > 1e-9 * scale
    {
        return None;
    }
    Some((uv, point))
}

/// The first cut point of a chamfer by `distance` and `angle` on the face
/// of `side` in the plane `across` (found from `start` as [`cut_point`]
/// finds it), and the unit direction of the chamfer's line from there:
/// the face's trace in the plane at that point (square to the plane's
/// normal and to the face's), pointed back the way the trace comes from
/// the edge's point (the way the distance from it falls), turned by
/// `angle` in the plane into the corner: towards the inside of the body
/// at a convex edge (the material the chamfer cuts away lies under the
/// face there), away from it at a concave one (the space it fills lies
/// above). Between two planes this is the line at `angle` to the first
/// face from its cut line, in the triangle of the edge's section, as
/// [`super::section`] draws it for the closed forms. `None` where the
/// point is not found, the face has no normal there, the face lies in the
/// plane there, or the trace there runs square to the line back to the
/// edge's point (the distance along it neither rising nor falling: no
/// way back to the edge is told).
fn angle_line(
    side: &Side<'_>,
    across: Across,
    start: (f64, f64),
    distance: f64,
    angle: f64,
    convex: bool,
    scale: f64,
) -> Option<((f64, f64), Vec3, Vec3)> {
    let (uv, from) = cut_point(side, across, start, distance, scale)?;
    let n = side.normal(uv)?;
    let a = across.normal;
    let trace = a.cross(n).normalized()?;
    let towards = across.point - from;
    let rising = trace.dot(towards);
    if !(rising.abs() > 1e-12 * towards.length()) {
        return None;
    }
    let back = if rising > 0.0 { trace } else { -trace };
    // In the plane, square to the trace: out of the body along the face's
    // normal, or into it.
    let out = (n - a * n.dot(a)).normalized()?;
    let into = if convex { -out } else { out };
    let along = back * angle.pcos() + into * angle.psin();
    along.is_finite().then_some((uv, from, along))
}

/// Where the line from `from` along the unit `along` (in the plane
/// `across`) meets the surface of `side`, ahead of `from`: Newton's steps
/// on its parameters from `start` (in the plane; on the line), as
/// [`cut_point`] walks. `None` where they do not settle, land off either
/// equation, or behind `from`.
fn on_line(
    side: &Side<'_>,
    across: Across,
    start: (f64, f64),
    from: Vec3,
    along: Vec3,
    scale: f64,
) -> Option<((f64, f64), Vec3)> {
    // Square to the line in the plane.
    let square = across.normal.cross(along).normalized()?;
    let mut uv = start;
    let mut done = false;
    for _ in 0..FOOT_STEPS {
        let (s, su, sv) = side.surface.derivatives(uv.0, uv.1);
        let f = [
            (s - across.point).dot(across.normal),
            (s - from).dot(square),
        ];
        let j = [
            [su.dot(across.normal), sv.dot(across.normal)],
            [su.dot(square), sv.dot(square)],
        ];
        let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
        if !(det.abs() > 0.0) || !det.is_finite() {
            return None;
        }
        let du = (f[0] * j[1][1] - f[1] * j[0][1]) / det;
        let dv = (f[1] * j[0][0] - f[0] * j[1][0]) / det;
        uv = side.wrapped((uv.0 - du, uv.1 - dv));
        if !(uv.0.is_finite() && uv.1.is_finite()) {
            return None;
        }
        if (su * du + sv * dv).length() <= 1e-15 * scale {
            done = true;
            break;
        }
    }
    let point = side.surface.eval(uv.0, uv.1);
    let off = point - from;
    let (in_plane, on) = (
        (point - across.point).dot(across.normal).abs(),
        off.dot(square).abs(),
    );
    // Settled; or on both equations to a thousandth of what is taken,
    // where the steps keep above their floor: where the line meets the
    // face at a shallow angle the rounding of each step is magnified by
    // one over the sine of that angle (below about 6° past the floor of a
    // part's size), and until 2026-12-04 such a meeting was not found at
    // all in some frames and scales and not in others.
    let settled = done || (in_plane <= 1e-12 * scale && on <= 1e-12 * scale);
    if !settled || !(in_plane <= 1e-9 * scale) || !(on <= 1e-9 * scale) || !(off.dot(along) > 0.0) {
        return None;
    }
    Some((uv, point))
}

/// `near`, a ball of another radius in a plane nearby, as the start of
/// the search for the ball of `radius` in the plane `across`: its centre
/// moved into that plane and then towards or away from the plane's point
/// on the edge in the ratio of the radii. The ball between two faces
/// grows from the edge in proportion to its radius (exactly so between
/// planes), so a start a whole radius off, which the search would have to
/// make up in steps of half a radius, becomes one a small part of the
/// radius off, however fast the radius changes along the edge.
fn resized(near: &Section, across: Across, radius: f64) -> Option<Section> {
    let centre = near.centre?;
    let was = centre.distance(*near.feet.first()?);
    let ratio = radius / was;
    if !(ratio.is_finite() && ratio > 0.0) {
        return None;
    }
    let in_plane = centre - across.normal * (centre - across.point).dot(across.normal);
    Some(Section {
        centre: Some(across.point + (in_plane - across.point) * ratio),
        ..*near
    })
}

/// The solution of the three linear equations `rows[i] · x = rhs[i]`.
fn solve3(rows: [Vec3; 3], rhs: [f64; 3]) -> Option<Vec3> {
    let [a, b, c] = rows;
    let det = a.dot(b.cross(c));
    if !(det.abs() > 1e-12) || !det.is_finite() {
        return None;
    }
    let x = (b.cross(c) * rhs[0] + c.cross(a) * rhs[1] + a.cross(b) * rhs[2]) * (1.0 / det);
    x.is_finite().then_some(x)
}

/// The blend face as a surface, from sections at increasing `s`: the
/// surface's `u` is `s`, its `v` runs from the first face to the second.
fn surface_through(params: &[f64], sections: &[Section]) -> Option<NurbsSurface> {
    let (nets, values) = homogeneous(sections)?;
    let across = nets.first()?.len();
    let degree = (params.len() - 1).min(3);
    let (knots_u, rows) = interpolate(params, degree, &values).ok()?;
    let count_u = params.len();
    let mut ctrl = Vec::with_capacity(count_u * across);
    let mut weights = Vec::with_capacity(count_u * across);
    for row in &rows {
        for j in 0..across {
            let at = |k: usize| row.get(4 * j + k).copied();
            let (x, y, z, weight) = (at(0)?, at(1)?, at(2)?, at(3)?);
            if !(weight > 0.0) {
                return None;
            }
            ctrl.push(Vec3::new(x, y, z) * (1.0 / weight));
            weights.push(weight);
        }
    }
    // A section drawn into a point is the first or the last row, and that
    // row is the point itself to the last bit (the weighted point over
    // its weight is not).
    for (index, section) in [(0, sections.first()?), (count_u - 1, sections.last()?)] {
        if let (Some(_), Some(point)) = (section.pole, section.centre) {
            for slot in ctrl.iter_mut().skip(index * across).take(across) {
                *slot = point;
            }
        }
    }
    let degree_v = across - 1;
    let mut knots_v = vec![0.0; across];
    knots_v.extend(std::iter::repeat_n(1.0, across));
    NurbsSurface::new(
        degree, degree_v, knots_u, knots_v, count_u, across, ctrl, weights,
    )
    .ok()
}

/// The nets of `sections` (all of one length) and, per section, its net's
/// weighted points and weights in one row.
type Homogeneous = (Vec<Vec<(Vec3, f64)>>, Vec<Vec<f64>>);

fn homogeneous(sections: &[Section]) -> Option<Homogeneous> {
    let nets: Vec<Vec<(Vec3, f64)>> = sections
        .iter()
        .map(Section::net)
        .collect::<Option<Vec<_>>>()?;
    let across = nets.first()?.len();
    if nets.iter().any(|n| n.len() != across) {
        return None;
    }
    let values = nets
        .iter()
        .map(|net| {
            net.iter()
                .flat_map(|(p, w)| [p.x * w, p.y * w, p.z * w, *w])
                .collect()
        })
        .collect();
    Some((nets, values))
}

/// The iso-curve of `surface` at `v = 0` (`last` false) or `v = 1`.
fn border(surface: &NurbsSurface, last: bool) -> Option<NurbsCurve> {
    let (count_u, count_v) = surface.counts();
    let j = if last { count_v.checked_sub(1)? } else { 0 };
    let mut ctrl = Vec::with_capacity(count_u);
    let mut weights = Vec::with_capacity(count_u);
    for i in 0..count_u {
        let index = i.checked_mul(count_v)?.checked_add(j)?;
        ctrl.push(*surface.control_points().get(index)?);
        weights.push(*surface.weights().get(index)?);
    }
    NurbsCurve::new(
        surface.degrees().0,
        surface.knots_u().to_vec(),
        ctrl,
        weights,
    )
    .ok()
}

/// The vertex at one end of the edge and what meets there.
#[derive(Clone, Copy, Debug)]
struct End {
    vertex: VertexId,
    /// The other edge of the first face and of the second face there.
    others: [EdgeId; 2],
    /// The third face.
    third: FaceId,
    /// The edge runs on into the material behind the third face (it ends
    /// in a wall), so the blend is cut where it goes into it.
    facing: bool,
    /// The sine of the angle at which the edge runs past its end into or
    /// out of the third face (at least the bound the blend's normals are
    /// known to): a blend has to go on past the end the longer the more
    /// nearly it runs along the face.
    slant: f64,
    /// Per side, a smooth edge of that side's face which the boundary
    /// with the third face may be followed across, past this end, into
    /// the face beyond it: where the blend's border crosses that edge
    /// (see [`cross`]).
    across: [Option<EdgeId>; 2],
}

/// The edges of `body` that end at `vertex`, but `except`, in order.
fn edges_at(body: &Body, vertex: VertexId, except: EdgeId) -> Vec<EdgeId> {
    body.edges
        .iter()
        .enumerate()
        .filter(|(i, e)| *i != except.0 as usize && (e.start == vertex || e.end == vertex))
        .map(|(i, _)| EdgeId(u32::try_from(i).unwrap_or(u32::MAX)))
        .collect()
}

/// The faces whose loops use `edge`, in order.
fn faces_of_edge(body: &Body, edge: EdgeId) -> Vec<FaceId> {
    let mut found = Vec::new();
    for (index, face) in body.faces.iter().enumerate() {
        let uses = face
            .loops
            .iter()
            .filter_map(|l| body.loop_(*l))
            .flat_map(|l| &l.coedges)
            .any(|c| c.edge == edge);
        if uses {
            found.push(FaceId(u32::try_from(index).unwrap_or(u32::MAX)));
        }
    }
    found
}

/// `bound` is the sine to which the blend's normals are known (what its
/// faces are refined to): an edge that runs past its end closer than that
/// to along the third face is taken as running out of it, and the end cut
/// decides.
fn end_at(
    body: &Body,
    edge: EdgeId,
    faces: [FaceId; 2],
    vertex: VertexId,
    bound: f64,
) -> Result<End, BlendError> {
    let others = edges_at(body, vertex, edge);
    let [x, y] = others.as_slice() else {
        return Err(refuse(edge, None, Reason::FreeEnd));
    };
    let (fx, fy) = (faces_of_edge(body, *x), faces_of_edge(body, *y));
    let [first, second] = faces;
    let pick = |fs: &[FaceId], own: FaceId| -> Option<FaceId> {
        match fs {
            [a, b] if *a == own => Some(*b),
            [a, b] if *b == own => Some(*a),
            _ => None,
        }
    };
    let (ox, oy) = if fx.contains(&first) && fy.contains(&second) {
        (*x, *y)
    } else if fy.contains(&first) && fx.contains(&second) {
        (*y, *x)
    } else {
        return Err(refuse(edge, None, Reason::FreeEnd));
    };
    // An edge that goes on straight into another edge here is the middle
    // of a chain, not an end the blend can be cut at.
    if goes_on(body, edge, vertex, [ox, oy]) {
        return Err(refuse(edge, None, Reason::FreeGoesOn));
    }
    let (fa, fb) = (faces_of_edge(body, ox), faces_of_edge(body, oy));
    let (Some(t1), Some(t2)) = (pick(&fa, first), pick(&fb, second)) else {
        return Err(refuse(edge, None, Reason::FreeEnd));
    };
    if t1 != t2 || t1 == first || t1 == second {
        return Err(refuse(edge, None, Reason::FreeEnd));
    }
    let start_or_end = |e: EdgeId| body.edge(e).is_some_and(|d| d.start != d.end);
    if !(start_or_end(ox) && start_or_end(oy)) {
        return Err(refuse(edge, None, Reason::FreeEnd));
    }
    let (facing, slant) = runs_into(body, edge, vertex, t1, bound)
        .ok_or_else(|| refuse(edge, Some(t1), Reason::FreeEnd))?;
    Ok(End {
        vertex,
        others: [ox, oy],
        third: t1,
        facing,
        slant,
        across: [None, None],
    })
}

/// Whether `edge`, arriving at `vertex`, leaves it again along one of
/// `others`: by the test `tangent_chain` picks the edges of a chain with
/// (their directions' cosine within 1e-9 of one), so the chain is what
/// the refusal asks for.
fn goes_on(body: &Body, edge: EdgeId, vertex: VertexId, others: [EdgeId; 2]) -> bool {
    let leaving = |e: EdgeId| -> Option<Vec3> {
        let d = body.edge(e)?;
        let (t, sign) = if d.start == vertex {
            (d.range.0, 1.0)
        } else {
            (d.range.1, -1.0)
        };
        let (_, der) = d.curve.derivatives(t);
        (der * sign).normalized()
    };
    let Some(back) = leaving(edge) else {
        return false;
    };
    others
        .into_iter()
        .any(|o| leaving(o).is_some_and(|l| super::straight_on(-back, l)))
}

/// Whether the edge, continued past its end at `vertex`, runs into the
/// material behind the face `third` (a wall the edge ends in, at
/// concave edges) rather than out of it (an end face, at convex ones),
/// told only where the edge's direction is off the face by more than
/// `bound`; with the sine of that angle (at least `bound`). `None` where
/// the direction or the face's normal there cannot be had.
fn runs_into(
    body: &Body,
    edge: EdgeId,
    vertex: VertexId,
    third: FaceId,
    bound: f64,
) -> Option<(bool, f64)> {
    let data = body.edge(edge)?;
    let (t, sign) = if data.start == vertex {
        (data.range.0, -1.0)
    } else {
        (data.range.1, 1.0)
    };
    let (point, d) = data.curve.derivatives(t);
    let out = (d * sign).normalized()?;
    let side = Side::of(body, third).ok()?;
    let uv = side.surface.project(point).ok()?;
    let n = side.normal(uv)?;
    // Into the material behind the face only when that is told beyond what
    // the normals are known to; otherwise out of it, as every end was
    // taken before, and the end cut decides whether it is clean.
    let along = n.dot(out);
    Some((along < -bound, along.abs().max(bound)))
}

impl End {
    /// How far past this end a blend may be followed before it is given up
    /// as not leaving the third face: the steps' allowance for an end face
    /// square to the edge, over the sine at which the edge meets it.
    fn steps(&self, steps: Steps) -> Steps {
        Steps {
            most_out: steps.most_out / self.slant,
            ..steps
        }
    }

    /// The third face as the side a blend has to get out of past this
    /// end: turned round where the blend runs into the material behind
    /// it.
    fn side<'a>(&self, body: &'a Body) -> Result<Side<'a>, BlendError> {
        let face = Side::of(body, self.third)?;
        Ok(Side {
            reversed: face.reversed != self.facing,
            ..face
        })
    }
}

/// Why [`refine`] made no surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Unfitted {
    /// The blend has no section where it has to have one: none is found
    /// at the middle of two samples, from either of them in steps, or the
    /// section found there from one is another than the one found from
    /// the other (the sections jump from one family of balls or cut lines
    /// to another, which no one face follows). What the open edge's march
    /// says when it finds no section ([`Reason::FreeSurface`]).
    NoSection,
    /// The surface did not come within its bounds in the passes and the
    /// samples allowed.
    NotWithin,
    /// A chamfer's cut point on the face of this side (0 or 1) lies where
    /// the planes across the edge meet, or past it ([`past_the_meeting`]):
    /// the face folds through itself there ([`Reason::FreeFolds`]).
    Folds(usize),
}

impl Unfitted {
    /// The reason a blend is refused for.
    fn reason(self) -> Reason {
        match self {
            Unfitted::NoSection => Reason::FreeSurface,
            Unfitted::NotWithin => Reason::FreeApproximation,
            Unfitted::Folds(_) => Reason::FreeFolds,
        }
    }

    /// The refusal of a blend of `edge` between `faces`: a fold names the
    /// face it lies on.
    fn refusal(self, edge: EdgeId, faces: [FaceId; 2]) -> BlendError {
        let face = match self {
            Unfitted::Folds(side) => faces.get(side).copied(),
            _ => None,
        };
        refuse(edge, face, self.reason())
    }
}

/// The side (0 or 1) of a chamfer's section at `s` whose cut point lies
/// where the planes across the edge meet, or past it, within the
/// tolerance: `(foot − P) · κN ≥ 1 − κ tol`, with `P` the edge's point and
/// `κN` the edge's curvature vector there ([`Spine::meeting`]). A cut point
/// there is on the line every neighbouring plane across the edge passes
/// through, so the cut lines of the planes around it meet in it, and past
/// it they cross: the face folds through itself (a cap's rim chamfered by
/// the cap's radius along the cap, every cut line ending at the cap's
/// centre). Only a chamfer's (a fillet's sections are held by `folds`).
fn past_the_meeting(solver: &Solver<'_>, s: f64, section: &Section, tol: f64) -> Option<usize> {
    past_the_meeting_of(solver, s, section, tol, &|_| true)
}

/// [`past_the_meeting`], of the sides `asked` says.
fn past_the_meeting_of(
    solver: &Solver<'_>,
    s: f64,
    section: &Section,
    tol: f64,
    asked: &dyn Fn(usize) -> bool,
) -> Option<usize> {
    if !matches!(solver.shape, Shape::Cut { .. } | Shape::Angle { .. }) {
        return None;
    }
    let point = solver.spine.at(s)?.point;
    let k = solver.spine.meeting(s)?;
    let kappa = k.length();
    if !(kappa > 0.0 && kappa.is_finite()) {
        return None;
    }
    (0..2).find(|side| {
        asked(*side)
            && section
                .feet
                .get(*side)
                .is_some_and(|f| (*f - point).dot(k) >= 1.0 - kappa * tol)
    })
}

/// Fills `params`/`sections` until the surface through them is within
/// `limit` of the exact sections everywhere between two samples: an open
/// surface (through the samples, `surface_through`) or a closed one
/// (`closed`: round them, [`ring_surface`], the last sample followed by
/// the first one turn on). Each pass holds the surface
/// at the middle of every pair of samples against the exact section there
/// (to `limit`, and a fillet's normal along its borders and across it to
/// `bend`) and adds the middles where it does not hold, and next to them
/// those that adding them would push over (see [`to_split`]). Once the
/// middles hold, each border is proven within `limit` of its face between
/// every two samples (`geom::certify`, at most [`STEP_PROOF_PIECES`]
/// pieces a step), and a step where it is not is halved. At most
/// [`PASSES`] passes and [`MAX_SAMPLES`] samples.
///
/// A section at a middle that is not found from the sample before it, or
/// is found but is not the one that sample goes on into
/// ([`Solver::goes_on`]), is followed to in steps from it, and then from
/// the sample after it ([`Solver::follow`]); none: [`Unfitted::NoSection`]. Where the passes
/// end with steps still over their bounds, the section at the middle of
/// each such step is found again from the step's other end: where the
/// two differ by more than the tolerance (four times `limit`), the
/// sections jump there, [`Unfitted::NoSection`]. Where they agree, the
/// steps over their bounds sit in a run of steps just within them, and
/// the halving creeps along it one step a pass (a ring of evenly spaced
/// samples a little within its bound, each step's error raised past it
/// by the halved step beside it: [`CREEP_PASSES`]); up to
/// [`CREEP_PASSES`] more passes halve, with each step over its bound, the
/// whole run of steps beside it over [`CREEP_SHARE`] of their bound
/// ([`creep_runs`]). A surface every step of which holds is returned as
/// before; the passes that follow change nothing that was built.
fn refine(
    solver: &Solver<'_>,
    params: &mut Vec<f64>,
    sections: &mut Vec<Section>,
    limit: f64,
    bend: f64,
    closed: bool,
) -> Result<NurbsSurface, Unfitted> {
    let not = Unfitted::NotWithin;
    let faces = [
        SurfaceBound::new(solver.sides[0].surface).ok_or(not)?,
        SurfaceBound::new(solver.sides[1].surface).ok_or(not)?,
    ];
    let passes = match solver.law {
        Some(_) => LAW_PASSES,
        None => PASSES,
    };
    for pass in 0..passes + CREEP_PASSES {
        let surface = if closed {
            ring_surface(params, sections)
        } else {
            surface_through(params, sections)
        }
        .ok_or(not)?;
        let first = *params.first().ok_or(not)?;
        let pairs = if closed {
            params.len()
        } else {
            params.len().saturating_sub(1)
        };
        // Per pair of samples: how far the surface is over its bounds at
        // the middle, the middle and its section, and whether to add it.
        let mut middles: Vec<(f64, f64, Section, bool)> = Vec::with_capacity(pairs);
        for index in 0..pairs {
            let a = *params.get(index).ok_or(not)?;
            let b = match params.get(index + 1) {
                Some(b) => *b,
                None if closed => first + 1.0,
                None => return Err(not),
            };
            let first = sections.get(index).ok_or(not)?;
            // From a section drawn into a point no ball is started: from
            // the one after it.
            let (near, at) = match first.pole {
                Some(_) => (sections.get(index + 1).ok_or(not)?, b),
                None => (first, a),
            };
            let s = 0.5 * (a + b);
            let exact = match solver
                .section(s, near)
                .filter(|found| solver.goes_on(at, near, s, found))
            {
                Some(found) => found,
                None => solver
                    .follow(at, near, s, FOLLOW_DEPTH)
                    .or_else(|| {
                        let next = after(sections, index, closed)?;
                        solver.follow(b, next, s, FOLLOW_DEPTH)
                    })
                    .ok_or(Unfitted::NoSection)?,
            };
            let mut worst = 0.0_f64;
            for k in 0..=8 {
                let v = f64::from(k) / 8.0;
                let d = surface.eval(s, v).distance(exact.eval(v).ok_or(not)?);
                worst = worst.max(d);
            }
            // Tangent to the faces along its borders, to `bend`.
            let mut kink = 0.0_f64;
            if matches!(solver.shape, Shape::Ball { .. }) {
                for (k, v) in [(0_usize, 0.0), (1, 1.0)] {
                    let (point, du, dv) = surface.derivatives(s, v);
                    let side = solver.sides.get(k).ok_or(not)?;
                    let start = *exact.params.get(k).ok_or(not)?;
                    let (uv, _) = side.foot(point, start).ok_or(not)?;
                    let n = side.normal(uv).ok_or(not)?;
                    let own = du.cross(dv).normalized().ok_or(not)?;
                    kink = kink.max(own.cross(n).length());
                }
                // Across the face, along the ball's radius: here, and at
                // the first and the last sample of an open face (where
                // the next face of a chain goes on from it, and has to be
                // tangent).
                kink = kink.max(solver.kink_across(&surface, s, &exact).ok_or(not)?);
                // (A face has no normal at a section drawn into a point.)
                if !closed && index == 0 && first.pole.is_none() {
                    kink = kink.max(solver.kink_across(&surface, a, first).ok_or(not)?);
                }
                if !closed && index + 1 == pairs {
                    let last = sections.get(index + 1).ok_or(not)?;
                    if last.pole.is_none() {
                        kink = kink.max(solver.kink_across(&surface, b, last).ok_or(not)?);
                    }
                }
            }
            // A radius that varies: the normals are asked as closely as
            // the linear tolerance makes over the radius here, not over
            // the largest (`limit` is a quarter of the tolerance). Towards
            // a tip that bound grows with the tolerance over the radius:
            // a face within the tolerance of the arcs may lean by that
            // much, and no closer is asked.
            let bend = match solver.law {
                Some(law) => bend.max(4.0 * limit / law.radius(s).ok_or(not)?),
                None => bend,
            };
            // How far over its bound the worse of the two is (NaN: over).
            let over = (worst / limit).max(kink / bend);
            middles.push((
                if over.is_nan() { f64::INFINITY } else { over },
                s,
                exact,
                false,
            ));
        }
        if middles.iter().all(|m| m.0 <= 1.0) {
            // Held at the middles: between the samples each border is
            // proven on its face (`geom::certify`), and a step where it is
            // not is halved.
            let mut unproven = false;
            for (k, face) in faces.iter().enumerate() {
                let curve = border(&surface, k == 1).ok_or(not)?;
                let curve = CurveBound::nurbs(&curve);
                for (index, m) in middles.iter_mut().enumerate() {
                    let a = *params.get(index).ok_or(not)?;
                    let b = params.get(index + 1).copied().unwrap_or(first + 1.0);
                    let start = *sections.get(index).ok_or(not)?.params.get(k).ok_or(not)?;
                    if face
                        .curve_within(&curve, (a, b), start, &[], limit, STEP_PROOF_PIECES)
                        .is_err()
                    {
                        m.0 = f64::INFINITY;
                        unproven = true;
                    }
                }
            }
            if !unproven {
                return Ok(surface);
            }
        }
        // The passes spent, or a creeping pass: where the sections jump,
        // no face is fitted by more of them.
        if pass + 1 >= passes {
            for (index, m) in middles.iter().enumerate() {
                if m.0 <= 1.0 {
                    continue;
                }
                let Some(next) = after(sections, index, closed) else {
                    continue;
                };
                // One search from the step's other end (a step this far
                // halved is short): a section it goes on into, other than
                // the one found from the step's first end, is the jump; a
                // search that finds none, or one on the other side of the
                // edge, says nothing.
                let b = params.get(index + 1).copied().unwrap_or(first + 1.0);
                let again = solver
                    .section(m.1, next)
                    .filter(|found| solver.goes_on(b, next, m.1, found));
                if let Some(again) = again
                    && !apart_within(&again, &m.2, 4.0 * limit).ok_or(not)?
                {
                    return Err(Unfitted::NoSection);
                }
            }
            if pass + 1 == passes + CREEP_PASSES {
                return Err(not);
            }
        }
        let over: Vec<f64> = middles.iter().map(|m| m.0).collect();
        let split = if pass >= passes {
            creep_runs(&over, closed)
        } else {
            to_split(&over, closed)
        };
        for (m, split) in middles.iter_mut().zip(split) {
            m.3 = split;
        }
        let added: Vec<(f64, Section)> = middles
            .into_iter()
            .filter(|m| m.3)
            .map(|(_, s, exact, _)| (if closed { s.rem_euclid(1.0) } else { s }, exact))
            .collect();
        if params.len() + added.len() > MAX_SAMPLES {
            return Err(not);
        }
        for (s, section) in added {
            let at = params.partition_point(|p| *p < s);
            params.insert(at, s);
            sections.insert(at, section);
        }
    }
    Err(not)
}

/// The sample after the one at `index` of `sections` (round, when
/// `closed`), unless it is drawn into a point, from which no ball is
/// started.
fn after(sections: &[Section], index: usize, closed: bool) -> Option<&Section> {
    let next = match sections.get(index + 1) {
        Some(next) => next,
        None if closed => sections.first()?,
        None => return None,
    };
    next.pole.is_none().then_some(next)
}

/// Whether the curves of two sections lie within `within` of each other
/// at nine places across, in their own parameters.
fn apart_within(a: &Section, b: &Section, within: f64) -> Option<bool> {
    let mut far = 0.0_f64;
    for k in 0..=8 {
        let v = f64::from(k) / 8.0;
        far = far.max(a.eval(v)?.distance(b.eval(v)?));
    }
    Some(far <= within)
}

/// Passes of [`refine`] after its own, where steps over their bounds sit
/// in a run of steps just within them (a creep).
const CREEP_PASSES: usize = 4;

/// The share of its bound above which a step beside one that is halved is
/// halved too in a creeping pass ([`creep_runs`]). Halving a step raises
/// the error at the middle of the unhalved step beside it, where the
/// spacing of the samples changes: by a quarter on the ring of a fillet
/// between a torus and a plane (0.875 to 1.085 of the bound, pass after
/// pass along the ring, `kernel/tests/blend_rings.rs`); a step within
/// half its bound is not taken over it by that.
const CREEP_SHARE: f64 = 0.5;

/// Which steps to halve in a creeping pass: every step over its bound,
/// and from each, on both sides, the whole run of steps beside it above
/// [`CREEP_SHARE`] of their bound (round, when `closed`), so that the
/// halving does not move along the run one step a pass.
fn creep_runs(over: &[f64], closed: bool) -> Vec<bool> {
    let n = over.len();
    let mut split: Vec<bool> = over.iter().map(|o| !(*o <= 1.0)).collect();
    let high = |j: usize| over.get(j).is_some_and(|o| !(*o <= CREEP_SHARE));
    for i in 0..n {
        if over.get(i).is_some_and(|o| *o <= 1.0) {
            continue;
        }
        for forward in [true, false] {
            let mut j = i;
            for _ in 1..n {
                j = match (forward, closed) {
                    (true, _) if j + 1 < n => j + 1,
                    (true, true) => 0,
                    (false, _) if j > 0 => j - 1,
                    (false, true) => n - 1,
                    _ => break,
                };
                if !high(j) {
                    break;
                }
                if let Some(slot) = split.get_mut(j) {
                    *slot = true;
                }
            }
        }
    }
    split
}

/// Which steps of an interpolating cubic to halve, from how far over its
/// bound the cubic is at the middle of each (`over`, 1 at the bound;
/// round, when `closed`): every step over it, and every step that the
/// halving of one over it can push over it. Halving a step makes the
/// cubic pass through the exact middle, which moves it there by what it
/// was off; through the spline's equations with continuous curvature a
/// change at one sample dies away by the factor 2 − √3 per sample (the
/// root of t[i-1] + 4 t[i] + t[i+1] = 0, the recurrence of evenly spaced
/// samples), so a step k samples away moves by about (2 − √3)^k times as
/// much and is halved now when that would take it over its bound. Halving
/// only what is over the bound makes the cubic creep: each pass pushes
/// the steps next to the halved ones over it, one more at a time, until
/// the passes run out (seen on the rings of welds between tubes).
fn to_split(over: &[f64], closed: bool) -> Vec<bool> {
    let decay = 2.0 - 3.0_f64.sqrt();
    let n = over.len();
    let mut split: Vec<bool> = over.iter().map(|o| !(*o <= 1.0)).collect();
    let largest_within = over
        .iter()
        .copied()
        .filter(|o| *o <= 1.0)
        .fold(0.0_f64, f64::max);
    for (i, &o) in over.iter().enumerate() {
        if o <= 1.0 {
            continue;
        }
        // Not a number (nothing to measure there): halved itself only.
        if !o.is_finite() {
            continue;
        }
        let mut push = o;
        for k in 1..n {
            push *= decay;
            if push + largest_within <= 1.0 {
                break;
            }
            let near = [
                i.checked_sub(k).or_else(|| closed.then(|| (i + n - k) % n)),
                (i + k < n)
                    .then_some(i + k)
                    .or_else(|| closed.then(|| (i + k) % n)),
            ];
            for j in near.into_iter().flatten() {
                if over.get(j).is_some_and(|x| x + push > 1.0)
                    && let Some(slot) = split.get_mut(j)
                {
                    *slot = true;
                }
            }
        }
    }
    split
}

/// How far the normal of a fillet's surface at `s` turns away from the
/// radius of the ball `section` there, the largest sine across the face.
fn radial_kink(surface: &NurbsSurface, s: f64, section: &Section) -> Option<f64> {
    let centre = section.centre?;
    let mut kink = 0.0_f64;
    for k in 1..4 {
        let v = f64::from(k) / 4.0;
        let (_, du, dv) = surface.derivatives(s, v);
        let own = du.cross(dv).normalized()?;
        let radius = (section.eval(v)? - centre).normalized()?;
        kink = kink.max(own.cross(radius).length());
    }
    Some(kink)
}

/// Where the blend surface crosses the third face's surface at one end:
/// per `v`, the `s` of the crossing, found between `inner` (inside the
/// third face's surface) and `outer`.
fn crossing(
    surface: &NurbsSurface,
    third: Side<'_>,
    v: f64,
    inner: f64,
    outer: f64,
    scale: f64,
    walk: Option<f64>,
) -> Option<f64> {
    // `inner` is a few radii before the end: the nearest place behind
    // the third face's surface from there inwards, halfway at most (from
    // further in, a curved third face may be nearer on its other side).
    let middle = 0.5;
    let mut from = inner;
    let found = loop {
        let start = third.surface.project(surface.eval(from, v)).ok()?;
        let g = |s: f64| third.signed(surface.eval(s, v), start).map(|x| x.0);
        if g(from)? < 0.0 {
            break (start, from);
        }
        if (from - middle).abs() <= 1e-12 {
            // No place behind the third face's surface from `inner` to the
            // middle: the cut lies further back than that, or nowhere.
            return walk.and_then(|step| walked_in(surface, third, v, outer, step, scale));
        }
        // Halfway to the middle each time.
        let next = from + (middle - from) * 0.5;
        from = if (middle - next).abs() < 1e-3 {
            middle
        } else {
            next
        };
    };
    let (start, inner) = found;
    sign_change(
        |s: f64| third.signed(surface.eval(s, v), start).map(|x| x.0),
        inner,
        outer,
        scale,
    )
}

thread_local! {
    /// Whether the cut at an end may be looked for behind the edge's
    /// middle ([`walked_in`]): only within [`walking`].
    static WALK: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

thread_local! {
    /// Whether a build since the last [`walk_wanted`] found no cut at an
    /// end where the walk could have been asked.
    static WANTED: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

thread_local! {
    /// Whether an arc is built with the exact face of a rotation about
    /// its axis ([`exact::Motion::Rotation`]), and only so: within
    /// [`turning`].
    static TURN: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// `build`, with every arc built as the exact face its section sweeps
/// about the arc's axis (a torus, a cone), or refused where it is not
/// that (its faces not a plane square to the axis, a cylinder or a cone
/// about it; a radius that varies; faces that change along it): never as
/// a fitted face, which costs every later step on the body. For the
/// closed-form edges the tools refuse at an end (`super::construct_routed`,
/// which builds no arc in place otherwise); an arc built in place beside
/// a freeform edge, outside this, keeps its fitted face. Not to be
/// nested.
pub(super) fn turning<T>(build: impl FnOnce() -> T) -> T {
    struct Off;
    impl Drop for Off {
        fn drop(&mut self) {
            TURN.with(|turn| turn.set(false));
        }
    }
    TURN.with(|turn| turn.set(true));
    let _off = Off;
    build()
}

/// Whether, since it was last asked, a blend built without the walk
/// found no cut at an end where the walk is the first crossing by
/// counting ([`blend_open`]): building again within [`walking`] may find
/// it. Asking forgets.
pub(super) fn walk_wanted() -> bool {
    WANTED.with(|wanted| wanted.replace(false))
}

/// `build`, with the cut at an end of an edge built in place looked for
/// behind the edge's middle too where the usual search finds none
/// ([`walked_in`]). The caller builds without it first
/// (`super::construct`), so that what is built without it stays as it
/// is, bit for bit. Not to be nested.
pub(super) fn walking<T>(build: impl FnOnce() -> T) -> T {
    struct Off;
    impl Drop for Off {
        fn drop(&mut self) {
            WALK.with(|walk| walk.set(false));
        }
    }
    WALK.with(|walk| walk.set(true));
    let _off = Off;
    build()
}

/// Whether an arc is built as the exact face of its rotation: within
/// [`turning`].
fn turns() -> bool {
    TURN.with(std::cell::Cell::get)
}

/// Within [`turning`], an arc that would be built with a fitted face (as
/// a piece of a chain, where blends meet, as a whole ring): refused.
fn turned_alone(body: &Body, edge: EdgeId) -> Result<(), BlendError> {
    let arc = body
        .edge(edge)
        .is_some_and(|e| matches!(e.curve, Curve3::Circle(_)));
    if arc && turns() {
        return Err(refuse(edge, None, Reason::FreeSurface));
    }
    Ok(())
}

/// The crossing of the line `v` of the blend surface with the third
/// face's surface that lies nearest the end, found going in from `outer`
/// (past the end, where the whole section lies beyond the third face) in
/// steps of `step` to the edge's other end at most: the first step that
/// lies behind the third face's surface brackets it. For the caller that
/// asks for it ([`blend_open`]: a blend surface whose lines along the
/// edge are straight, a third face that is a plane, a cylinder, a cone or
/// a sphere) this is the first crossing by counting, not by sampling: a
/// straight line meets such a surface twice at most, so going in from a
/// point beyond it the first change of sign met is the first crossing,
/// and where a step passes over two crossings there is none left to
/// find (`None`), never a second one farther in. What it finds is still
/// a point of a curve that [`cut_curve`] proves on both surfaces.
fn walked_in(
    surface: &NurbsSurface,
    third: Side<'_>,
    v: f64,
    outer: f64,
    step: f64,
    scale: f64,
) -> Option<f64> {
    if !(step.is_finite() && step > 0.0) {
        return None;
    }
    // Towards the edge's other end: `s = 0` from past its end, `s = 1`
    // from before its start.
    let (direction, other) = if outer > 0.5 { (-1.0, 0.0) } else { (1.0, 1.0) };
    let from = surface.eval(outer, v);
    let (beyond, mut near) = third.signed(from, third.surface.project(from).ok()?)?;
    if !(beyond > 0.0) {
        return None;
    }
    let mut last = outer;
    for _ in 0..MAX_SAMPLES {
        let s = last + direction * step;
        if (s - other) * direction > 0.0 {
            return None;
        }
        let (g, at) = third.signed(surface.eval(s, v), near)?;
        if g < 0.0 {
            return sign_change(
                |x: f64| third.signed(surface.eval(x, v), at).map(|r| r.0),
                s,
                last,
                scale,
            );
        }
        near = at;
        last = s;
    }
    None
}

/// Where `g` goes from below zero (at `inner`) to above (at `outer`), by
/// bisection: `None` unless it does. A point where `g` is zero to
/// rounding (of numbers about `scale`) is the place itself, not the middle
/// of what is left of the bracket.
fn sign_change(g: impl Fn(f64) -> Option<f64>, inner: f64, outer: f64, scale: f64) -> Option<f64> {
    let (mut lo, mut hi) = (inner, outer);
    let (mut glo, ghi) = (g(lo)?, g(hi)?);
    if !(glo < 0.0 && ghi > 0.0) {
        return None;
    }
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        let gm = g(mid)?;
        if gm < 0.0 {
            lo = mid;
            glo = gm;
        } else {
            hi = mid;
        }
        if glo.abs() <= 1e-15 * scale {
            return Some(lo);
        }
        if (hi - lo).abs() <= 1e-15 * (1.0 + mid.abs()) {
            break;
        }
    }
    Some(0.5 * (lo + hi))
}

/// The curve in which the blend surface crosses the third face at one
/// end, fitted within `limit` to points found exactly; and the `s` of its
/// two ends (on the first face's border, on the second's).
fn cut_curve(
    surface: &NurbsSurface,
    third: Side<'_>,
    inner: f64,
    outer: f64,
    limit: f64,
    scale: f64,
) -> Option<(NurbsCurve, [f64; 2])> {
    cut_curve_from(surface, third, inner, outer, limit, scale, None)
}

/// [`cut_curve`]; with `walk` (a step in `s`), a line on which no start
/// behind the third face is found between `inner` and the middle has its
/// crossing looked for from `outer` inwards ([`walked_in`]).
fn cut_curve_from(
    surface: &NurbsSurface,
    third: Side<'_>,
    inner: f64,
    outer: f64,
    limit: f64,
    scale: f64,
    walk: Option<f64>,
) -> Option<(NurbsCurve, [f64; 2])> {
    let mut vs: Vec<f64> = (0..=8).map(|k| f64::from(k) / 8.0).collect();
    for _ in 0..12 {
        let ss: Vec<f64> = vs
            .iter()
            .map(|v| crossing(surface, third, *v, inner, outer, scale, walk))
            .collect::<Option<Vec<_>>>()?;
        let points: Vec<Vec3> = vs
            .iter()
            .zip(&ss)
            .map(|(v, s)| surface.eval(*s, *v))
            .collect();
        let curve = curve_through(&vs, &points)?;
        let mut added = Vec::new();
        for pair in vs.windows(2) {
            let [a, b] = pair else { continue };
            let v = 0.5 * (a + b);
            let s = crossing(surface, third, v, inner, outer, scale, walk)?;
            if !(curve.eval(v).distance(surface.eval(s, v)) <= limit) {
                added.push(v);
            }
        }
        // Between the middles: proven on both surfaces, the blend's and
        // the third face's; where not, the step the proof stopped in is
        // halved too.
        if added.is_empty() {
            let (Some(&s0), Some(&v0), Some(&p0)) = (ss.first(), vs.first(), points.first()) else {
                return None;
            };
            let on_third = third.surface.project(p0).ok()?;
            for (on, start) in [
                (&Surface::Nurbs(surface.clone()), (s0, v0)),
                (third.surface, on_third),
            ] {
                if let Err(at) = proven_on(&curve, (0.0, 1.0), on, start, &vs, limit) {
                    let k = vs.partition_point(|v| *v <= at);
                    if let (Some(a), Some(b)) =
                        (k.checked_sub(1).and_then(|i| vs.get(i)), vs.get(k))
                    {
                        added.push(0.5 * (a + b));
                    } else {
                        return None;
                    }
                    break;
                }
            }
        }
        if added.is_empty() {
            let (Some(&first), Some(&last)) = (ss.first(), ss.last()) else {
                return None;
            };
            return Some((curve, [first, last]));
        }
        if vs.len() + added.len() > MAX_SAMPLES {
            return None;
        }
        vs.extend(added);
        vs.sort_by(f64::total_cmp);
    }
    None
}

/// Most pieces a proof that a fitted curve lies on a surface may take
/// (`geom::certify`): bounded work; a proof that needs more is not had,
/// and the curve is refined or refused.
pub(super) const PROOF_PIECES: usize = 1 << 16;

/// Most pieces a proof that a border is clear of its face's other edges,
/// or of itself, may take once [`PROOF_PIECES`] did not settle it: a
/// border fitted through thousands of sections, held against a circle a
/// sixth of its distance from the edge away (a ball cut by a plane, a
/// hole through it, the rim chamfered 2.25 along the plane: the review's
/// second round), wants more pairs than that before every pair is seen
/// apart. Bounded: a proof that needs more is not had, and the border is
/// refused as not shown clear.
const CLEAR_PROOF_PIECES: usize = 1 << 20;
/// Most pieces the proof that a blend face's border stays on its face may
/// take over one step between two samples: a step that needs more is
/// halved instead.
const STEP_PROOF_PIECES: usize = 1024;

/// Whether every point of `curve` over `range` is proven within `limit`
/// of `surface` (`start`: the surface's parameters near the curve's
/// point at `range.0`; `breaks`: where the curve was fitted through
/// points of the surface). Where it is not, the curve's parameter where
/// the proof stopped.
fn proven_on(
    curve: &NurbsCurve,
    range: (f64, f64),
    surface: &Surface,
    start: (f64, f64),
    breaks: &[f64],
    limit: f64,
) -> Result<(), f64> {
    let within = Within {
        target: limit,
        most: PROOF_PIECES,
    };
    curve_on_surface(
        &CurveBound::nurbs(curve),
        range,
        surface,
        Some(start),
        breaks,
        within,
    )
    .map(|_| ())
    .map_err(|stop| stop.at)
}

/// Blends the edge of `one` (a chain of one piece, its request one of
/// `items`: an edge none of the closed forms covers) in place: see the
/// module documentation.
fn blend_one(
    body: &mut Body,
    one: &chain::Chain,
    items: &[Item],
    tolerance: &Tolerance,
) -> Result<FaceId, BlendError> {
    let piece = one.pieces.first().ok_or_else(lost)?;
    let Item {
        request,
        faces: [first, second],
        into,
        convex,
    } = *items.get(piece.item).ok_or_else(lost)?;
    let edge = request.edge;
    let tol = tolerance.linear;
    let data = body.edge(edge).ok_or_else(lost)?.clone();
    let closed = data.start == data.end;
    if closed && !edges_at(body, data.start, edge).is_empty() {
        // A ring whose vertex other edges share (a seam through it).
        return Err(refuse(edge, None, Reason::FreeClosed));
    }
    if closed {
        turned_alone(body, edge)?;
    }
    // A radius that varies along the edge: the law by the edge's length,
    // and the shape by its largest radius (what the steps, the scale and
    // the bounds of the refinement are taken from).
    let along = match request.size {
        Size::Law(law) => Some(law::Along::new(law, edge, &data.curve, data.range, tol)?),
        _ => None,
    };
    if along.is_some() && closed {
        return Err(refuse(edge, None, Reason::LawAlone));
    }
    let shape = match request.size {
        Size::Radius(radius) => Shape::Ball { radius, convex },
        Size::Law(law) => Shape::Ball {
            radius: law.largest(),
            convex,
        },
        Size::Chamfer(ChamferSize::Distances { first, second }) => Shape::Cut {
            distances: [first, second],
        },
        Size::Chamfer(ChamferSize::DistanceAngle { distance, angle }) => {
            Shape::angled(edge, distance, angle, into, convex)?
        }
    };
    let sides = [Side::of(body, first)?, Side::of(body, second)?];
    let scale = scale_of(&data, shape.size(), tol);
    let solver = Solver {
        spine: Spine {
            curve: &data.curve,
            range: data.range,
            closed,
            joints: [None, None],
            turn: 0.0,
        },
        sides,
        shape,
        scale,
        moved: None,
        settle: 0.0,
        law: along.as_ref(),
    };
    let unsolvable = || refuse(edge, None, Reason::FreeSurface);
    // The middle of what the blend runs along: of the edge, or of its
    // part between the tips of a fillet that ends in points.
    let middle = match &along {
        Some(law) => {
            let (from, to) = law.span();
            0.5 * (from + to)
        }
        None => 0.5,
    };
    let seed = first_section(
        &solver,
        middle,
        into,
        edge,
        ([first, second], body),
        tolerance,
    )?;
    narrow(&solver, middle, &seed, edge, tol)?;
    if closed {
        beyond(&solver, body, &seed, edge, second, tolerance)?;
        let (surface, params, sections) = ring(&solver, seed, &data, tolerance)
            .map_err(|unfitted| unfitted.refusal(edge, [first, second]))?;
        let outward =
            outward_from(&solver, &surface, &params, &sections, convex).ok_or_else(unsolvable)?;
        // A ring is kept whole.
        let fold = folds(&surface, &params, &sections, (0.0, 1.0), (0.0, 1.0));
        if let Some(fold) = fold {
            return Err(fold.refusal(edge, [first, second]));
        }
        // Each border on its face, asked of the body as it is before.
        let firsts = border(&surface, false).ok_or_else(lost)?;
        let seconds = border(&surface, true).ok_or_else(lost)?;
        borders_on_faces(
            body,
            edge,
            [(&firsts, first), (&seconds, second)],
            tolerance,
        )?;
        let (blend_face, second_border) =
            splice_ring(body, edge, [first, second], surface, outward)?;
        // A border that runs off its face first (the more telling reason),
        // then a loop left behind.
        for (border, face) in [(edge, first), (second_border, second)] {
            stays_on(body, edge, border, face, tolerance)?;
        }
        no_loop_behind(body, blend_face, convex, &data.curve, edge, tolerance)?;
        tangent_along(
            body,
            edge,
            &[(edge, first), (second_border, second)],
            blend_face,
            shape,
            None,
            tolerance,
        )?;
        return Ok(blend_face);
    }
    let end_bound = bend(tolerance, shape.size());
    // An end where the fillet closes in a point is no end against a third
    // face: nothing is asked of its vertex.
    let tip = |end: usize| along.as_ref().and_then(|law| law.tip(end));
    let mut ends = [
        match tip(0) {
            Some(_) => None,
            None => Some(end_at(body, edge, [first, second], data.start, end_bound)?),
        },
        match tip(1) {
            Some(_) => None,
            None => Some(end_at(body, edge, [first, second], data.end, end_bound)?),
        },
    ];
    // Smooth edges of the faces beside the edge that the borders cross.
    let crossings = cross::find(
        body,
        &cross::Blend {
            edge,
            data: &data,
            faces: [first, second],
            sides,
            shape,
            law: along.as_ref(),
            ends: &ends,
            into,
            tol,
        },
        tolerance,
    )?;
    // Carried across a smooth edge the ball rolls on other faces: not yet
    // with a radius that varies.
    if along.is_some()
        && let Some(crossing) = crossings.first()
    {
        return Err(refuse(edge, Some(crossing.before), Reason::LawAlone));
    }
    // A chamfer by an angle whose second cut lies off its face at the
    // middle, where no smooth edge of that face is crossed.
    if !crossings.iter().any(|c| c.side == 1) {
        beyond(&solver, body, &seed, edge, second, tolerance)?;
    }
    for c in &crossings {
        for (j, end) in ends.iter_mut().enumerate() {
            if (c.at.is_none() || c.end == j)
                && let Some(end) = end
                && let Some(slot) = end.across.get_mut(c.side)
            {
                *slot = Some(c.smooth);
            }
        }
    }
    let walked = std::cell::Cell::new(false);
    let built = blend_open(
        body,
        one,
        into,
        convex,
        shape,
        along.as_ref(),
        scale,
        &data,
        ends,
        &crossings,
        (middle, seed),
        tolerance,
        &walked,
    );
    // A cut found behind the edge's middle (`walked_in`): what the blend
    // is refused with after it is said as it was while such a cut was not
    // found (no cut that ends it, so that the routing gives the edge to
    // the tools as before: `super::other_ends`), but a size too large for
    // the faces at the end, in its own words. The walk adds what it
    // builds, and changes no other answer.
    let built = match built {
        Err(BlendError::Refused { edge, face, reason }) if walked.get() => {
            // (With a face, as the cut not found named one: a refusal of
            // an end without a face is `end_at`'s, of a corner that is not
            // one of three faces.)
            let beside = one.pieces.first().map(|piece| {
                let [first, _] = piece.faces;
                first
            });
            Err(BlendError::Refused {
                edge,
                face: face.or(beside),
                reason: match reason {
                    Reason::FreeTooLarge | Reason::FreeTooLargeBack => Reason::FreeTooLargeBack,
                    _ => Reason::FreeEnd,
                },
            })
        }
        other => other,
    };
    // A fillet of one radius whose sections across the edge run back
    // along it (refused by `folds` as `Fold::Along` before anything was
    // spliced, so `body` is as it was): built along the balls' own path,
    // as a chain of one piece. What the path fails with is then the
    // fillet's answer, as it stands: its own refusal, true of the face
    // along the path (a fold along the path itself said so,
    // `Reason::PathRunsBack`), or an internal error, said as one. The
    // fold's refusal stays only where the path is not tried.
    let built = match built {
        Err(BlendError::Refused {
            reason: Reason::FreeRunsBack,
            ..
        }) if along.is_none() && crossings.is_empty() && matches!(shape, Shape::Ball { .. }) => {
            along_the_path(body, one, items, &data, convex, tolerance)
        }
        other => other,
    };
    if crossings.is_empty() {
        return built;
    }
    built.map_err(|error| match error {
        // A border that cannot be carried across (no ball rolls against
        // the faces beyond, or none within the tolerance): the carry's
        // limit, said as such, which `fit` does not read as no room (until
        // 2026-11-25 it was said to run off its face, and read so).
        BlendError::Refused {
            reason:
                Reason::FreeSurface
                | Reason::FreeApproximation
                | Reason::NotTangent
                | Reason::NoNormal
                | Reason::JointNoNormal
                | Reason::MeetsWithinAngle,
            ..
        } => refuse(edge, crossings.first().map(|c| c.before), Reason::FreeCarry),
        other => other,
    })
}

/// The fillet of the lone open edge of `one` (`data` as it was), whose
/// sections across the edge run back along it ([`Fold::Along`]), built in
/// place as a chain's fillets are ([`chain::build_alone`]): the balls
/// walked along their own path, the sections in the planes square to it,
/// which do not run back where the ball rolls on. The planes across the
/// edge are only how the construction in place picks its balls; where
/// the edge bends more tightly than the fillet reaches from it they come
/// out of order, while the balls themselves go on along the curve where
/// the faces moved in by the radius meet. Held as the construction in
/// place holds its face: tangent to both faces along its borders, which
/// stay on them, folded neither across nor along over what is kept, and
/// no loop left behind it.
fn along_the_path(
    body: &mut Body,
    one: &chain::Chain,
    items: &[Item],
    data: &Edge,
    convex: bool,
    tolerance: &Tolerance,
) -> Result<FaceId, BlendError> {
    let made = chain::build_alone(body, one, items, tolerance)?;
    let [(face, _)] = made.as_slice() else {
        return Err(lost());
    };
    let edge = one.pieces.first().ok_or_else(lost)?.edge;
    no_loop_behind(body, *face, convex, &data.curve, edge, tolerance)?;
    Ok(*face)
}

/// The blend face of an open edge, from `seed` (its section at the
/// middle, against the edge's own faces): sections from the middle out
/// past both ends, refined, cut at the ends against the third faces and
/// spliced in. Where a border crosses smooth edges of its face
/// ([`cross`]) the sections on each side of a switch are found against
/// the faces there, the pieces refined each on their own faces and joined
/// across the section at the switch (which both pass through), and after
/// the splice the borders are cut into pieces on the faces they lie on;
/// with no crossing there is one piece, on the edge's faces. Under a
/// motion that carries the edge and both faces of the one piece into
/// themselves the sections are the seed moved ([`exact`]).
#[allow(clippy::too_many_arguments)]
fn blend_open(
    body: &mut Body,
    one: &chain::Chain,
    into: [Vec3; 2],
    convex: bool,
    shape: Shape,
    law: Option<&law::Along<'_>>,
    scale: f64,
    data: &Edge,
    ends: [Option<End>; 2],
    crossings: &[cross::Crossing],
    (centre, seed): (f64, Section),
    tolerance: &Tolerance,
    walked: &std::cell::Cell<bool>,
) -> Result<FaceId, BlendError> {
    let tol = tolerance.linear;
    let piece = one.pieces.first().ok_or_else(lost)?;
    let (edge, faces) = (piece.edge, piece.faces);
    let unsolvable = || refuse(edge, None, Reason::FreeSurface);
    let [first, _] = faces;
    let runs_over = || refuse(edge, Some(first), Reason::FreeRunsOver);
    let breaks = cross::switches(crossings);
    if breaks.windows(2).any(|w| matches!(w, [a, b] if !(b > a))) {
        return Err(runs_over());
    }
    // The pieces of the blend between the switches, and the faces each
    // touches.
    let mut bounds = vec![f64::NEG_INFINITY];
    bounds.extend(breaks.iter().copied());
    bounds.push(f64::INFINITY);
    let mut pieces: Vec<[FaceId; 2]> = Vec::with_capacity(bounds.len());
    for w in bounds.windows(2) {
        let [lo, hi] = w else { return Err(lost()) };
        let middle = match (lo.is_finite(), hi.is_finite()) {
            (true, true) => 0.5 * (lo + hi),
            (false, true) => hi - 1.0,
            (true, false) => lo + 1.0,
            (false, false) => 0.5,
        };
        pieces.push([
            cross::face_at(faces, crossings, 0, middle),
            cross::face_at(faces, crossings, 1, middle),
        ]);
    }
    let spine = || Spine {
        curve: &data.curve,
        range: data.range,
        closed: false,
        joints: [None, None],
        turn: 0.0,
    };
    let mut solvers = Vec::with_capacity(pieces.len());
    for [a, b] in &pieces {
        solvers.push(Solver {
            spine: spine(),
            sides: [Side::of(body, *a)?, Side::of(body, *b)?],
            shape,
            scale,
            moved: None,
            settle: 0.0,
            law,
        });
    }
    let home = bounds
        .windows(2)
        .position(|w| matches!(w, [lo, hi] if *lo <= centre && centre < *hi))
        .ok_or_else(lost)?;
    // The seed holds where the middle of the blend touches the edge's own
    // faces; past a switch at the middle it is found against the faces
    // there.
    let seed = if pieces.get(home) == Some(&faces) {
        seed
    } else {
        // Against faces across a smooth edge from the edge's own: a section
        // that cannot grow to the size there is the carry's limit (said so
        // below, and searched for what fits where the tools are), not a
        // size shown too large between the edge's own faces.
        first_section(
            solvers.get(home).ok_or_else(lost)?,
            centre,
            into,
            edge,
            (faces, body),
            tolerance,
        )
        .map_err(|error| match error {
            BlendError::TooLarge {
                shown: crate::Shown::Across,
                ..
            } => unsolvable(),
            other => other,
        })?
    };
    // One piece: the sections may be the seed moved, where the radius is
    // the same all along.
    let turns = turns();
    if let [only] = solvers.as_mut_slice()
        && law.is_none()
    {
        let motion = exact::motion(&only.spine, only.sides, turns);
        only.moved = motion.and_then(|m| exact::Moved::new(m, &only.spine, seed, centre));
    }
    // Within `turning` an arc is the exact face of its rotation or it is
    // not built.
    if turns
        && matches!(data.curve, Curve3::Circle(_))
        && !matches!(solvers.as_slice(), [only] if only.moved.is_some())
    {
        return Err(unsolvable());
    }
    let length = edge_length(data);
    if !(length > 0.0) {
        return Err(unsolvable());
    }
    let size = shape.size();
    let steps = Steps::of(size, length);
    let thirds: Vec<Option<Side<'_>>> = ends
        .iter()
        .map(|end| end.as_ref().map(|end| end.side(body)).transpose())
        .collect::<Result<_, _>>()?;
    // Where the fillet closes in a point: the vertex of the edge there,
    // or, short of it, a point of the edge.
    let mut tips: [Option<Tip>; 2] = [None, None];
    for (index, slot) in tips.iter_mut().enumerate() {
        let Some(at) = law.and_then(|law| law.tip(index)) else {
            continue;
        };
        let vertex = if index == 0 { data.start } else { data.end };
        let (point, vertex) = if at == index as f64 {
            (body.vertex(vertex).ok_or_else(lost)?.point, Some(vertex))
        } else {
            let (t0, t1) = data.range;
            (data.curve.eval(t0 + at * (t1 - t0)), None)
        };
        *slot = Some(Tip { at, point, vertex });
    }
    // Sections from the middle outwards, each from its neighbour, across
    // the switches: the section at a switch, found against the faces
    // before it, is the ball that touches the faces after it too.
    let mut tagged: Vec<(f64, usize, Section)> = vec![(centre, home, seed)];
    let mut reach = [0.0_f64; 2];
    for (index, end) in [(0_usize, 0.0_f64), (1, 1.0)] {
        // To a tip: sections up to it, and the point itself.
        if let Some(tip) = tips.get(index).ok_or_else(lost)? {
            let solver = solvers.get(home).ok_or_else(lost)?;
            // Where no ball is found on the way, or none at the point, the
            // last place one was found and how far short of the point.
            let no_ball = |reached: Option<f64>| {
                let (t0, t1) = data.range;
                let before = reached.zip(law).and_then(|(reached, law)| {
                    let before = (law.length_to(tip.at)? - law.length_to(reached)?).abs();
                    before.is_finite().then_some((reached, before))
                });
                match before {
                    Some((reached, before)) => BlendError::Fade {
                        edge,
                        fault: law::FadeFault::NoBall {
                            at: data.curve.eval(t0 + reached * (t1 - t0)),
                            before,
                        },
                    },
                    None => unsolvable(),
                }
            };
            let more =
                march_short_of(solver, (centre, seed), tip.at, steps.inside).map_err(no_ball)?;
            let (reached, last) = more.last().copied().unwrap_or((centre, seed));
            tagged.extend(more.into_iter().map(|(s, x)| (s, home, x)));
            let pole = solver
                .pole(tip.point, &last)
                .ok_or_else(|| no_ball(Some(reached)))?;
            tagged.push((tip.at, home, pole));
            continue;
        }
        let (Some(end_data), Some(third)) = (
            ends.get(index).ok_or_else(lost)?,
            *thirds.get(index).ok_or_else(lost)?,
        ) else {
            return Err(lost());
        };
        // A radius that varies: to the end itself in even steps, and past
        // it in steps that start at a twentieth of the radius there and
        // double (how far at most by that radius: what the blend has to
        // get past the third face is as wide as its ball at that end).
        let steps = match law {
            Some(law) => {
                let relative = law.at_end(index) / length;
                steps.past(relative, (0.05 * relative).max(4.0 * tol / length))
            }
            None => steps,
        };
        let allowed = end_data.steps(steps);
        let mut piece = home;
        let mut at = (centre, seed);
        if law.is_some() {
            let solver = solvers.get(home).ok_or_else(lost)?;
            let more = march_to(solver, at, end, steps.inside).ok_or_else(unsolvable)?;
            at = *more.last().ok_or_else(lost)?;
            tagged.extend(more.into_iter().map(|(s, x)| (s, home, x)));
        }
        loop {
            let (next, bound) = if index == 1 {
                (piece + 1, bounds.get(piece + 1))
            } else {
                match piece.checked_sub(1) {
                    Some(p) => (p, bounds.get(piece)),
                    None => break,
                }
            };
            let Some(&bound) = bound.filter(|b| b.is_finite()) else {
                break;
            };
            // A switch further past the end than the blend may be followed.
            let past = (bound - end) * (2.0 * end - 1.0);
            if past > allowed.most_out {
                return Err(runs_over());
            }
            let solver = solvers.get(piece).ok_or_else(lost)?;
            let more = march_to(solver, at, bound, steps.inside).ok_or_else(unsolvable)?;
            let (b, last) = *more.last().ok_or_else(lost)?;
            tagged.extend(more.into_iter().map(|(s, x)| (s, piece, x)));
            let beyond = solvers.get(next).ok_or_else(lost)?;
            let moved = cross::moved_onto(&last, beyond.sides, tol).ok_or_else(runs_over)?;
            // The ball holds for the faces beyond the switch too.
            let again = beyond.section(b, &moved).ok_or_else(unsolvable)?;
            let same = match (again.centre, moved.centre) {
                (Some(p), Some(q)) => p.distance(q) <= 0.25 * tol,
                (None, None) => true,
                _ => false,
            };
            let feet = again
                .feet
                .iter()
                .zip(&moved.feet)
                .all(|(p, q)| p.distance(*q) <= 0.25 * tol);
            if !(same && feet) {
                return Err(refuse(edge, None, Reason::MeetsWithinAngle));
            }
            tagged.push((b, next, moved));
            piece = next;
            at = (b, moved);
        }
        let solver = solvers.get(piece).ok_or_else(lost)?;
        let (more, past) =
            march_out(solver, at, end, third, allowed, tol).map_err(|stop| match stop {
                Stop::Unsolvable | Stop::Stuck(_) => unsolvable(),
                Stop::PastEnd => refuse(edge, Some(end_data.third), Reason::FreePastEnd),
                // On the edge's own faces alone: across a smooth edge the
                // loss is the carry's limit, said so by the caller.
                Stop::Lost { from, near, at } if crossings.is_empty() => lost_at(
                    solver,
                    (from, near.as_ref()),
                    at,
                    edge,
                    (faces, end_data.third, body),
                    tolerance,
                ),
                Stop::Lost { .. } => unsolvable(),
                Stop::TooFar => refuse(edge, Some(end_data.third), Reason::FreeEndWide),
            })?;
        tagged.extend(more.into_iter().map(|(s, x)| (s, piece, x)));
        if let Some(slot) = reach.get_mut(index) {
            *slot = past;
        }
    }
    let limit = 0.25 * tol;
    let bend = bend(tolerance, size);
    let mut parts = Vec::with_capacity(solvers.len());
    let mut all: Vec<(f64, Section)> = Vec::new();
    for (index, solver) in solvers.iter().enumerate() {
        let mut mine: Vec<(f64, Section)> = tagged
            .iter()
            .filter(|(_, p, _)| *p == index)
            .map(|(s, _, x)| (*s, *x))
            .collect();
        mine.sort_by(|a, b| a.0.total_cmp(&b.0));
        mine.dedup_by(|a, b| a.0 == b.0);
        if mine.len() < 2 {
            return Err(runs_over());
        }
        // Cubic along the blend, for the pieces to join: at least four
        // samples.
        while mine.len() < 4 {
            let widest = mine
                .windows(2)
                .enumerate()
                .filter_map(|(i, w)| match w {
                    [a, b] => Some((i, b.0 - a.0)),
                    _ => None,
                })
                .max_by(|a, b| a.1.total_cmp(&b.1));
            let (at, _) = widest.ok_or_else(lost)?;
            let (a, near) = *mine.get(at).ok_or_else(lost)?;
            let (b, after) = *mine.get(at + 1).ok_or_else(lost)?;
            let middle = 0.5 * (a + b);
            // (No ball is started from a section drawn into a point.)
            let (a, near) = match near.pole {
                Some(_) => (b, after),
                None => (a, near),
            };
            let found = solver
                .follow(a, &near, middle, FOLLOW_DEPTH)
                .ok_or_else(unsolvable)?;
            mine.insert(at + 1, (middle, found));
        }
        let mut params: Vec<f64> = mine.iter().map(|x| x.0).collect();
        let mut sections: Vec<Section> = mine.iter().map(|x| x.1).collect();
        let surface = match solver.moved {
            // Straight along the edge: through the first and the last
            // section. Turned about an axis, the sections are exact and
            // the surface through them is fitted as any other is (the
            // exact one takes its place once the face is in the body).
            Some(moved) if moved.straight() => {
                let (Some(p0), Some(p1), Some(c0), Some(c1)) = (
                    params.first(),
                    params.last(),
                    sections.first(),
                    sections.last(),
                ) else {
                    return Err(unsolvable());
                };
                surface_through(&[*p0, *p1], &[*c0, *c1]).ok_or(Unfitted::NotWithin)
            }
            Some(_) | None => refine(solver, &mut params, &mut sections, limit, bend, false),
        };
        let surface = match surface {
            Ok(surface) => surface,
            Err(unfitted) => {
                // A radius that varies and a face that cannot be made: said
                // with the place, where it is the face turning back on itself
                // that stands in the way (the sections refined so far show
                // it).
                if law.is_some()
                    && index == home
                    && let Some(fault) = turned_back(solver, data, &params, &sections, centre)
                {
                    return Err(BlendError::Fade { edge, fault });
                }
                return Err(refuse(edge, None, unfitted.reason()));
            }
        };
        parts.push(surface);
        for (s, x) in params.into_iter().zip(sections) {
            if all.last().is_none_or(|l| l.0 < s) {
                all.push((s, x));
            }
        }
    }
    let surface = match parts.as_slice() {
        [only] => only.clone(),
        _ => cross::join(&parts).ok_or_else(|| refuse(edge, None, Reason::FreeApproximation))?,
    };
    let mut cuts = Vec::with_capacity(2);
    for (index, end) in ends.iter().enumerate() {
        let (Some(end), Some(third)) = (end, *thirds.get(index).ok_or_else(lost)?) else {
            // A tip: no cut.
            cuts.push(None);
            continue;
        };
        let past = *reach.get(index).ok_or_else(lost)?;
        // Where the lines of the surface along the edge are straight (one
        // piece, the section moved along the edge) and the third face a
        // plane, a cylinder, a cone or a sphere, a cut further back than
        // the edge's middle is found too: the first crossing, by counting
        // (`walked_in`).
        let straight = matches!(
            solvers.as_slice(),
            [only] if only.moved.is_some_and(|moved| moved.straight())
        );
        let counted = matches!(
            third.surface,
            Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_)
        );
        let walk = straight && counted && WALK.with(std::cell::Cell::get);
        let found = end_cut(
            &surface,
            third,
            index == 1,
            past,
            size / length,
            limit,
            scale,
            walk,
        );
        // No cut, where the walk could be asked and was not: the caller
        // may build again with it ([`walk_wanted`]).
        if found.is_none() && straight && counted && !walk {
            WANTED.with(|wanted| wanted.set(true));
        }
        let (cut, at) = found.ok_or_else(|| refuse(edge, Some(end.third), Reason::FreeEnd))?;
        cuts.push(Some(chain::OneEnd::Cut { end: *end, cut, at }));
    }
    // Whether a cut lies further back than the edge's middle: found going
    // in from the end (`walked_in`), where the usual search does not look.
    let back = cuts.iter().enumerate().any(|(index, cut)| match cut {
        Some(chain::OneEnd::Cut { at: [a, b], .. }) => {
            if index == 0 {
                a.max(*b) > 0.5
            } else {
                a.min(*b) < 0.5
            }
        }
        _ => false,
    });
    walked.set(back);
    let params: Vec<f64> = all.iter().map(|x| x.0).collect();
    let sections: Vec<Section> = all.iter().map(|x| x.1).collect();
    // A radius that varies: the face may not turn back on itself.
    let home_solver = solvers.get(home).ok_or_else(lost)?;
    if law.is_some()
        && let Some(fault) = turned_back(home_solver, data, &params, &sections, centre)
    {
        return Err(BlendError::Fade { edge, fault });
    }
    let outward_hint =
        outward_from(home_solver, &surface, &params, &sections, convex).ok_or_else(unsolvable)?;
    // What of the face is kept: from the cut at its start (or its tip) to
    // the cut at its end, each cut taken where it reaches furthest out.
    let mut kept = [0.0_f64, 1.0];
    for (index, (cut, tip)) in cuts.iter().zip(&tips).enumerate() {
        let at = match (cut, tip) {
            (Some(chain::OneEnd::Cut { at: [a, b], .. }), _) => {
                if index == 0 {
                    a.min(*b)
                } else {
                    a.max(*b)
                }
            }
            (None, Some(tip)) => tip.at,
            _ => return Err(lost()),
        };
        if let Some(slot) = kept.get_mut(index) {
            *slot = at;
        }
    }
    let [from, to] = kept;
    if let Some(fold) = folds(&surface, &params, &sections, (0.0, 1.0), (from, to)) {
        return Err(fold.refusal(edge, faces));
    }
    let motion = match solvers.as_slice() {
        [only] => only.moved.map(|m| m.motion),
        _ => None,
    };
    drop(solvers);
    drop(thirds);
    // A tip's vertex is the edge's own there, or a new one on the edge.
    let mut one_ends = Vec::with_capacity(2);
    for (cut, tip) in cuts.into_iter().zip(tips) {
        one_ends.push(match (cut, tip) {
            (Some(cut), _) => cut,
            (None, Some(tip)) => chain::OneEnd::Tip {
                vertex: match tip.vertex {
                    Some(vertex) => vertex,
                    None => add_vertex(body, tip.point)?,
                },
                at: tip.at,
            },
            (None, None) => return Err(lost()),
        });
    }
    let one_ends = <[chain::OneEnd; 2]>::try_from(one_ends).map_err(|_| lost())?;
    let (blend_face, second_border) =
        chain::splice_one(body, one, surface, outward_hint, one_ends, tolerance).map_err(
            |error| match error {
                BlendError::Refused {
                    edge,
                    face,
                    reason: Reason::FreeTooLarge,
                } if back => BlendError::Refused {
                    edge,
                    face,
                    reason: Reason::FreeTooLargeBack,
                },
                other => other,
            },
        )?;
    // Short of the edge's end, what is left of the edge beyond the tip
    // goes on as an edge of both faces, as it was.
    for (index, tip) in tips.iter().enumerate() {
        if let Some(Tip {
            at, vertex: None, ..
        }) = tip
        {
            keep_beyond(body, data, faces, [edge, second_border], index, *at)?;
        }
    }
    let borders = cross::carry(
        body,
        edge,
        blend_face,
        [edge, second_border],
        faces,
        crossings,
        tol,
    )?;
    for (border, face) in &borders {
        stays_on(body, edge, *border, *face, tolerance)?;
    }
    no_loop_behind(body, blend_face, convex, &data.curve, edge, tolerance)?;
    if let Some(motion) = motion {
        let surface = exact::swept(motion, &seed, shape).ok_or_else(unsolvable)?;
        let turned = matches!(motion, exact::Motion::Rotation { .. });
        exact::make_exact(body, blend_face, surface, turned, tolerance)?;
    }
    tangent_along(body, edge, &borders, blend_face, shape, law, tolerance)?;
    Ok(blend_face)
}

/// What the measure of [`turned_back`] is at most where a law fillet's
/// face has turned back on itself: nothing. No margin is taken: the
/// measure falls with the rate of the radius as well as with the turn (a
/// straight edge between faces at a right angle, the radius changing at
/// the bound: 0.32 at a border; a radius growing at the bound into the
/// slanted end of a cone's cut edge: 0.017 at the end section, 0.75
/// within, and sound), so only its sign says turned. On a hull's stem
/// every fade whose face was folded measured −0.03 to −1.0, the nearest
/// sound one 0.07.
const TURNED: f64 = 0.0;

/// Where the face of a fillet whose radius varies turns back on itself:
/// the place along the edge (its point there) and the ball's radius
/// there.
///
/// The face is the arcs between the feet of its balls. At a point of it
/// the face has two directions: across (the arc's tangent) and along the
/// edge (how the point moves from section to section, [`slope`]). Their
/// cross product is the face's normal, and it has to keep to one side of
/// the ball's radius through the point all over the face. Where the
/// radius changes fast and the edge turns, a section can move backwards
/// along the edge (its points lie as far towards the centre of the edge's
/// turn as the planes across the edge cross, or the feet run back along
/// faces that curve): the two directions close up, pass each other, and
/// the face lies turned round from there on. The fold check of every
/// blend holds each section's normals against its own middle and does not
/// see a section turned round as a whole; such a face came out facing the
/// wrong way along its border, which the post-check of tangency refused
/// in the wording of a bug (a hull's stem where it turns into the keel:
/// radius 5 fading over 5, radius 3 fading over 5 within half a
/// millimetre of the foot). Measured here on every section the face was
/// refined through, at nine places across, from the exact derivative of
/// the section: the part of the face's unit normal along the ball's
/// radius (the two directions' cross product over their lengths, signed
/// by the side it lies on in the middle of the fillet), against
/// [`TURNED`]. It passes through nothing only where the face stops
/// advancing along the edge: the radius's rate leans the normal from the
/// ball's radius but never square to it.
fn turned_back(
    solver: &Solver<'_>,
    data: &Edge,
    params: &[f64],
    sections: &[Section],
    middle: f64,
) -> Option<law::FadeFault> {
    // The part of the face's unit normal along the ball's radius at a
    // place across a section.
    let side_at = |slope: &slope::Slope, v: f64| -> Option<f64> {
        let (point, along, across) = slope.surface(v)?;
        let ray = (point - slope.centre.0).normalized()?;
        let scale = along.length() * across.length();
        (scale > 0.0).then(|| along.cross(across).dot(ray) / scale)
    };
    // The side where the face is surely sound: at the section nearest
    // the middle of the fillet.
    let (s0, first) = params
        .iter()
        .zip(sections)
        .filter(|(_, section)| section.pole.is_none())
        .min_by(|a, b| (a.0 - middle).abs().total_cmp(&(b.0 - middle).abs()))?;
    let sign = side_at(&solver.slope(*s0, first)?, 0.5)?.signum();
    let (t0, t1) = data.range;
    let mut worst: Option<(f64, f64, f64)> = None;
    for (s, section) in params.iter().zip(sections) {
        if section.pole.is_some() || !(0.0..=1.0).contains(s) {
            continue;
        }
        let Some(slope) = solver.slope(*s, section) else {
            continue;
        };
        for j in 0..=8 {
            let Some(side) = side_at(&slope, f64::from(j) / 8.0) else {
                continue;
            };
            let along_ray = side * sign;
            if !along_ray.is_finite() {
                continue;
            }
            if worst.is_none_or(|w| along_ray < w.0) {
                worst = Some((along_ray, *s, slope.radius.0));
            }
        }
    }
    let (along_ray, s, radius) = worst?;
    (along_ray <= TURNED).then(|| law::FadeFault::TurnsBack {
        at: data.curve.eval(t0 + s * (t1 - t0)),
        radius,
    })
}

/// Where a fillet whose radius runs to nothing closes in a point: where
/// along the edge (`s`), the point, and the vertex of the edge there (none
/// short of the edge's end).
#[derive(Clone, Copy, Debug)]
struct Tip {
    at: f64,
    point: Vec3,
    vertex: Option<VertexId>,
}

impl Solver<'_> {
    /// The section drawn into `point`, the tip of a fillet whose radius
    /// runs to nothing there: both feet and the centre are the point, and
    /// the arc's middle weight is the limit of the sections before it,
    /// the cosine of half the angle between the directions to the feet,
    /// which at the point are the faces' own normals there. `near` is a
    /// section nearby, for where on the faces the point is looked for.
    fn pole(&self, point: Vec3, near: &Section) -> Option<Section> {
        let mut params = near.params;
        let mut normals = [Vec3::ZERO; 2];
        for k in 0..2 {
            let (side, start) = (self.sides.get(k)?, *params.get(k)?);
            let (uv, _) = side.foot(point, start)?;
            *params.get_mut(k)? = uv;
            *normals.get_mut(k)? = side.normal(uv)?;
        }
        let [n1, n2] = normals;
        let weight = (0.5 * (1.0 + n1.dot(n2))).max(0.0).sqrt();
        // (Half a turn between the feet has no arc of one piece.)
        (weight.is_finite() && weight > 1e-6).then_some(Section {
            feet: [point, point],
            params,
            centre: Some(point),
            pole: Some(weight),
        })
    }
}

/// The edge of both `faces` beyond a tip short of its end: `borders` (the
/// first face's and the second's) end in the tip's vertex, where the
/// edge went on, and what is left of the edge `data` past `at` (to its
/// start for the tip at end 0, to its end for the one at end 1) is put
/// back as an edge of both faces, each running it as it ran the edge.
fn keep_beyond(
    body: &mut Body,
    data: &Edge,
    faces: [FaceId; 2],
    borders: [EdgeId; 2],
    end: usize,
    at: f64,
) -> Result<(), BlendError> {
    let (t0, t1) = data.range;
    let t = t0 + at * (t1 - t0);
    if !(t > t0 && t < t1) {
        return Err(lost());
    }
    // The tip's vertex: where the first border ends at that end.
    let first = body
        .edge(*borders.first().ok_or_else(lost)?)
        .ok_or_else(lost)?;
    let vertex = if end == 0 { first.start } else { first.end };
    let rest = add_edge(
        body,
        if end == 0 {
            Edge {
                curve: data.curve.clone(),
                range: (t0, t),
                start: data.start,
                end: vertex,
            }
        } else {
            Edge {
                curve: data.curve.clone(),
                range: (t, t1),
                start: vertex,
                end: data.end,
            }
        },
    )?;
    for (face, border) in faces.iter().zip(borders) {
        let loops = body.face(*face).ok_or_else(lost)?.loops.clone();
        let mut done = false;
        for l in loops {
            let ring = body.loops.get_mut(l.0 as usize).ok_or_else(lost)?;
            let Some(index) = ring.coedges.iter().position(|c| c.edge == border) else {
                continue;
            };
            let reversed = ring.coedges.get(index).ok_or_else(lost)?.reversed;
            // The loop runs the border, and the rest of the edge with it,
            // along their curves or against them; the rest lies before
            // the border along the curve at end 0, after it at end 1.
            let after = (end == 1) != reversed;
            ring.coedges.insert(
                if after { index + 1 } else { index },
                Coedge {
                    edge: rest,
                    reversed,
                },
            );
            done = true;
            break;
        }
        if !done {
            return Err(lost());
        }
    }
    Ok(())
}

/// Sections from `from` towards `to` in even steps of at most `step`,
/// each followed from the one before, short of `to` itself (where a
/// fillet closes in a point there is no ball).
fn march_short_of(
    solver: &Solver<'_>,
    from: (f64, Section),
    to: f64,
    step: f64,
) -> Result<Vec<(f64, Section)>, Option<f64>> {
    let (s0, mut last) = from;
    let count = ((to - s0).abs() / step).ceil();
    if !(count.is_finite() && count >= 0.0 && count < MAX_SAMPLES as f64) {
        return Err(None);
    }
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let count = (count as usize).max(1);
    let mut out = Vec::with_capacity(count);
    let mut previous = s0;
    for i in 1..count {
        let s = s0 + (to - s0) * (i as f64 / count as f64);
        // (Not followed: the last place a ball was found.)
        last = solver
            .follow(previous, &last, s, FOLLOW_DEPTH)
            .ok_or(Some(previous))?;
        out.push((s, last));
        previous = s;
    }
    Ok(out)
}

/// Sections from `from` to `to` in even steps of at most `step`, each
/// followed from the one before; the last one at `to`.
fn march_to(
    solver: &Solver<'_>,
    from: (f64, Section),
    to: f64,
    step: f64,
) -> Option<Vec<(f64, Section)>> {
    let (s0, mut last) = from;
    let count = ((to - s0).abs() / step).ceil();
    if !(count.is_finite() && count >= 0.0 && count < MAX_SAMPLES as f64) {
        return None;
    }
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let count = (count as usize).max(1);
    let mut out = Vec::with_capacity(count);
    let mut previous = s0;
    for i in 1..=count {
        let s = if i == count {
            to
        } else {
            s0 + (to - s0) * (i as f64 / count as f64)
        };
        last = solver.follow(previous, &last, s, FOLLOW_DEPTH)?;
        out.push((s, last));
        previous = s;
    }
    Some(out)
}

/// The size of the numbers about an edge: what "settled" is measured
/// against.
fn scale_of(data: &Edge, size: f64, tol: f64) -> f64 {
    let start = data.curve.eval(data.range.0);
    let finish = data.curve.eval(data.range.1);
    start.length().max(finish.length()).max(size).max(tol)
}

/// The length of an edge, roughly: the larger of its chord and the
/// distance from its start to its middle.
fn edge_length(data: &Edge) -> f64 {
    let start = data.curve.eval(data.range.0);
    let finish = data.curve.eval(data.range.1);
    start.distance(finish).max(
        data.curve
            .eval(0.5 * (data.range.0 + data.range.1))
            .distance(start),
    )
}

/// The steps in `s` between sections: one along the edge, and a smaller
/// one past its ends, so the samples are evenly spaced (an interpolating
/// spline overshoots where they are not); and how far past an end a
/// blend may go before it is refused.
#[derive(Clone, Copy, Debug)]
struct Steps {
    inside: f64,
    outside: f64,
    most_out: f64,
    /// Past an end each step is as long as all before it together, from
    /// `outside`, and no longer than this: a blend whose radius varies is
    /// followed past an end no further than it has to be.
    doubling: Option<f64>,
}

impl Steps {
    fn of(size: f64, length: f64) -> Steps {
        let inside = (size / length).clamp(1.0 / 200.0, 1.0 / 24.0);
        Steps {
            inside,
            outside: inside.min(0.5 * size / length),
            most_out: 8.0 * size / length,
            doubling: None,
        }
    }

    /// These steps past an end where the blend's size over the edge's
    /// length is `relative` (a radius that varies along the edge): from
    /// `first` on, doubling the way gone with each. Past an end the law
    /// is a continuation of this construction's choosing, and where the
    /// third face is square to the edge nothing of it is kept: so the
    /// face is followed no further than where a whole section has left
    /// the third face, which a first short step finds there and the
    /// doubling finds, in a few steps more, where the face is at a slant.
    /// No step is longer than half the size there (nor than a step along
    /// the edge): doubling on, the face of a radius that grows towards a
    /// slanted end was followed to where its ball no longer fitted (the
    /// cone's cut edge, 1.2 growing to 2.4 over 1.2).
    fn past(self, relative: f64, first: f64) -> Steps {
        Steps {
            outside: first,
            most_out: 8.0 * relative,
            doubling: Some(self.inside.min(0.5 * relative).max(first)),
            ..self
        }
    }
}

/// `Ok` unless `seed`, the first section (in the plane at `s`) of a
/// chamfer by a distance and an angle, has its cut point on the second
/// face within sixteen tolerances of the edge's point: a chamfer face that
/// narrow is refused ([`Reason::AngleNarrow`]), as the closed forms refuse
/// a chamfer narrower than what the booleans tell apart (`distances` of
/// [`super`]). Measured where the chamfer is started, at the middle of its
/// edge; where the angle between the faces changes along the edge, the cut
/// may come nearer the edge elsewhere, and is built as it is there.
fn narrow(
    solver: &Solver<'_>,
    s: f64,
    seed: &Section,
    edge: EdgeId,
    tol: f64,
) -> Result<(), BlendError> {
    if !matches!(solver.shape, Shape::Angle { .. }) {
        return Ok(());
    }
    let across = solver
        .spine
        .at(s)
        .ok_or_else(|| refuse(edge, None, Reason::FreeSurface))?;
    let [_, second] = seed.feet;
    if second.distance(across.point) <= 16.0 * tol {
        return Err(refuse(edge, None, Reason::AngleNarrow));
    }
    Ok(())
}

/// `Ok` unless `seed`, the first section of a chamfer by a distance and an
/// angle (at the middle of its edge), has its cut point on the second face
/// outside that face `face` (past a spline face's surface parameters, or
/// by the boolean probe's outline test): the line at the angle from the
/// cut on the first face meets the second face's surface (continued)
/// beyond one of the face's other edges there
/// ([`Reason::AngleBeyond`]), where the construction would find its
/// sections on that surface and fail later in words that are not about it
/// (an angle near what the faces leave of half a turn sends the cut far
/// along the second face). Asked only where no smooth edge of the second
/// face is crossed (where one is, the cut lies on the face beyond it:
/// [`cross`]); a point the probe cannot place is not refused here.
fn beyond(
    solver: &Solver<'_>,
    body: &Body,
    seed: &Section,
    edge: EdgeId,
    face: FaceId,
    tolerance: &Tolerance,
) -> Result<(), BlendError> {
    use crate::boolean::probe::{OnFace, Probe};
    if !matches!(solver.shape, Shape::Angle { .. }) {
        return Ok(());
    }
    let [_, second] = seed.feet;
    // On a spline face's surface continued past its parameters (the end
    // spans as the polynomials they are), which no face reaches: farther
    // than the tolerance from the surface's own point nearest in its
    // parameters. (The outline test takes such a point to the face's
    // edge.)
    let [_, surface] = solver.sides.map(|side| side.surface);
    if surface.is_freeform() {
        let [_, (u, v)] = seed.params;
        let ((u0, u1), (v0, v1)) = surface.domain();
        let inside = surface.eval(
            u.max(u0.min(u1)).min(u0.max(u1)),
            v.max(v0.min(v1)).min(v0.max(v1)),
        );
        if second.distance(inside) > tolerance.linear {
            return Err(refuse(edge, Some(face), Reason::AngleBeyond));
        }
    }
    let Ok(probe) = Probe::new(body, tolerance) else {
        return Ok(());
    };
    if matches!(probe.on_face(face.0 as usize, second), Ok(OnFace::Out)) {
        return Err(refuse(edge, Some(face), Reason::AngleBeyond));
    }
    Ok(())
}

/// The first section of a blend, in the plane at `s`: from the flat
/// estimate (the ball between the two tangent planes along `into`, the
/// directions into the faces), settled on the surfaces; where that does
/// not settle, grown from the edge ([`grow`], since 2026-12-03, and
/// answered by [`grown_answer`]); where that finds no section either and a
/// chamfer's flat estimate on a plane already lies where the planes across
/// the edge meet: a fold ([`past_the_meeting_of`], since 2026-12-04).
fn first_section(
    solver: &Solver<'_>,
    s: f64,
    into: [Vec3; 2],
    edge: EdgeId,
    (faces, body): ([FaceId; 2], &Body),
    tolerance: &Tolerance,
) -> Result<Section, BlendError> {
    let seed = flat_seed(solver, s, into, edge)?;
    if let Some(section) = solver.section(s, &seed) {
        return Ok(section);
    }
    let grown = grow::grown(solver, s, into, edge, tolerance.linear);
    let answer = grown_answer(solver, grown, edge, (faces, body), tolerance);
    // No section grown either: a chamfer's flat estimate is its cut point
    // itself on a plane, and one there where the planes across the edge
    // meet, or past it, is a fold (a small cap chamfered by more than its
    // width), not a section not found. What the grown section says (too
    // large, with the most it comes to) comes first.
    // (A chamfer by an angle's flat estimate is its cut point on the first
    // face only: on the second it is where the faces' tangent planes would
    // put it.)
    let on_plane = |k: usize| {
        (k == 0 || !matches!(solver.shape, Shape::Angle { .. }))
            && solver
                .sides
                .get(k)
                .is_some_and(|side| matches!(side.surface, Surface::Plane(_)))
    };
    match answer {
        Err(BlendError::Refused {
            reason: Reason::FreeSurface,
            ..
        }) if past_the_meeting_of(solver, s, &seed, 0.0, &on_plane).is_some() => {
            Err(refuse(edge, None, Reason::FreeFolds))
        }
        answer => answer,
    }
}

/// The section in the plane at `s` settled from the flat estimate alone,
/// as the construction found its first section until 2026-12-03: what
/// the look at a chamfer's line against its faces ([`shown`]) starts
/// from, so that it looks where it looked before.
fn settled_section(
    solver: &Solver<'_>,
    s: f64,
    into: [Vec3; 2],
    edge: EdgeId,
) -> Result<Section, BlendError> {
    let seed = flat_seed(solver, s, into, edge)?;
    solver
        .section(s, &seed)
        .ok_or_else(|| refuse(edge, None, Reason::FreeSurface))
}

/// What a section grown from the edge ([`grow`]) answers for the blend of
/// `edge` between `faces` of `body`:
///
/// - the section of the size (past a turn of the curve, only where its
///   feet lie on the faces themselves), held afterwards as every section
///   is (`shown`: a ball that takes in a face between the edge and its
///   foot is refused; one a face enters only beyond its foot, behind the
///   arc, is the fillet, as where the section settles from the flat
///   estimate);
/// - where the curve of sections grown from the edge, followed to its
///   end, comes to no more than a share of the size short of it, that
///   share, as what the faces show in that plane ([`crate::Shown::Across`]:
///   not a bound on what fits, nor a size shown to build), where its
///   section of that share touches the faces themselves (its feet on them
///   within the tolerance: a section on their surfaces past them, beyond
///   the face at an end of the edge or across a smooth edge where the face
///   beyond takes over, shows nothing);
/// - not followed otherwise (and for a fillet whose radius varies, whose
///   size there is not the one asked).
fn grown_answer(
    solver: &Solver<'_>,
    grown: grow::Grown,
    edge: EdgeId,
    (faces, body): ([FaceId; 2], &Body),
    tolerance: &Tolerance,
) -> Result<Section, BlendError> {
    match grown {
        // Past a turn, a section whose feet are not on the faces themselves
        // is not this edge's.
        grow::Grown::Reached { section, past }
            if past && !on_faces(body, faces, section.feet.map(Some), tolerance) =>
        {
            Err(refuse(edge, None, Reason::FreeSurface))
        }
        grow::Grown::Reached { section, .. } => Ok(section),
        grow::Grown::Short { share, side, feet }
            if solver.law.is_none() && share < 1.0 && on_faces(body, faces, feet, tolerance) =>
        {
            let size = match solver.shape {
                Shape::Ball { radius, .. } => radius,
                Shape::Cut { distances } => *distances.get(side).ok_or_else(lost)?,
                // Grown on the first face alone, by its distance: the one
                // length given, which the share scales with the whole
                // section.
                Shape::Angle { distance, .. } if side == 0 => distance,
                Shape::Angle { .. } => return Err(refuse(edge, None, Reason::FreeSurface)),
            };
            Err(BlendError::TooLarge {
                edge,
                face: *faces.get(side).ok_or_else(lost)?,
                size,
                largest: share * size,
                shown: crate::Shown::Across,
            })
        }
        // The line at the angle from the cut on the first face stops
        // meeting the second face before that cut comes to the distance.
        grow::Grown::Misses if solver.law.is_none() => Err(refuse(
            edge,
            Some(*faces.get(1).ok_or_else(lost)?),
            Reason::AngleMisses,
        )),
        grow::Grown::Short { .. } | grow::Grown::Misses | grow::Grown::Lost => {
            Err(refuse(edge, None, Reason::FreeSurface))
        }
    }
}

/// Whether each of `feet` given lies on the face of its side of `faces`,
/// within the tolerance (inside its loops or on them).
fn on_faces(
    body: &Body,
    faces: [FaceId; 2],
    feet: [Option<Vec3>; 2],
    tolerance: &Tolerance,
) -> bool {
    use crate::boolean::probe::{OnFace, Probe};
    let Ok(probe) = Probe::new(body, tolerance) else {
        return false;
    };
    faces.iter().zip(feet).all(|(face, foot)| match foot {
        None => true,
        Some(p) => matches!(
            probe.on_face(face.0 as usize, p),
            Ok(OnFace::In | OnFace::Boundary)
        ),
    })
}

/// Where a march lost its blend, with respect to the ends of the edge.
#[derive(Clone, Copy, Debug, PartialEq)]
enum LostWhere {
    /// Within the edge.
    Within,
    /// Past an end: the section it came from at that end or past it.
    PastEnd,
    /// On a step from inside the edge to past its end at `s` (a step that
    /// does not divide the way to the end): past the end only where the
    /// sections are followed to the end itself.
    Across(f64),
}

/// Where a march that lost its blend in the plane at `at`, followed from
/// the section at `from`, lost it ([`LostWhere`]).
fn lost_where(from: f64, at: f64) -> LostWhere {
    const AT_END: f64 = 1e-9;
    for (end, out) in [(0.0, -1.0), (1.0, 1.0)] {
        if (at - end) * out > AT_END {
            return if (from - end) * out >= -AT_END {
                LostWhere::PastEnd
            } else {
                LostWhere::Across(end)
            };
        }
    }
    LostWhere::Within
}

/// Why the march of the blend of `edge` between `faces` lost it in the
/// plane at `at`, followed from `near` (the section at `from`): past the
/// end of the edge ([`lost_where`]; on a step from inside the edge to past
/// its end, where the sections are followed to the end itself), short of
/// being cut by its face there (`third`), not followed on past the end by
/// the construction; within the edge, the section grown from the edge
/// where it was lost (at the end, where the step ran past it from inside
/// and the sections are not followed to it) answers ([`grown_answer`]);
/// otherwise not followed.
fn lost_at(
    solver: &Solver<'_>,
    (from, near): (f64, &Section),
    at: f64,
    edge: EdgeId,
    (faces, third, body): ([FaceId; 2], FaceId, &Body),
    tolerance: &Tolerance,
) -> BlendError {
    let unsolvable = || refuse(edge, None, Reason::FreeSurface);
    let at = match lost_where(from, at) {
        LostWhere::PastEnd => return refuse(edge, Some(third), Reason::FreePastEnd),
        LostWhere::Across(end) if solver.follow(from, near, end, FOLLOW_DEPTH).is_some() => {
            return refuse(edge, Some(third), Reason::FreePastEnd);
        }
        LostWhere::Across(end) => end,
        LostWhere::Within => at,
    };
    if solver.law.is_some() {
        return unsolvable();
    }
    let Some(into) = grow::into_at(solver, at, from, near) else {
        return unsolvable();
    };
    let grown = grow::grown(solver, at, into, edge, tolerance.linear);
    match grown_answer(solver, grown, edge, (faces, body), tolerance) {
        Err(error) => error,
        // A section there that the march did not come to: not followed.
        Ok(_) => unsolvable(),
    }
}

/// Why a walk along the balls' path of the blend of `edge` between
/// `faces` stopped short of the end after `ball` ([`Stop::Stuck`]): the
/// section grown from the edge in the plane across it where `ball` lies
/// (by the point of the edge nearest the middle of its feet) answers as
/// where a march loses it ([`lost_at`]); not followed otherwise.
fn stuck_at(
    solver: &Solver<'_>,
    ball: &Section,
    edge: EdgeId,
    (faces, body): ([FaceId; 2], &Body),
    tolerance: &Tolerance,
) -> BlendError {
    let unsolvable = || refuse(edge, None, Reason::FreeSurface);
    let [a, b] = ball.feet;
    let (t0, t1) = solver.spine.range;
    let Some((t, _)) = solver
        .spine
        .curve
        .nearest_in((t0.min(t1), t0.max(t1)), (a + b) * 0.5)
    else {
        return unsolvable();
    };
    let s = (t - t0) / (t1 - t0);
    if !s.is_finite() || solver.spine.closed || solver.law.is_some() {
        return unsolvable();
    }
    let Some(into) = grow::into_at(solver, s, s, ball) else {
        return unsolvable();
    };
    let grown = grow::grown(solver, s, into, edge, tolerance.linear);
    match grown_answer(solver, grown, edge, (faces, body), tolerance) {
        Err(error) => error,
        Ok(_) => unsolvable(),
    }
}

/// What [`first_section`] settles from: the flat estimate in the plane at
/// `s` (the feet the size along `into` from the edge's point, a fillet's
/// centre between the two tangent planes).
fn flat_seed(
    solver: &Solver<'_>,
    s: f64,
    into: [Vec3; 2],
    edge: EdgeId,
) -> Result<Section, BlendError> {
    flat_seed_at(solver, s, into, edge, 1.0)
}

/// [`flat_seed`] for `share` of the size.
fn flat_seed_at(
    solver: &Solver<'_>,
    s: f64,
    into: [Vec3; 2],
    edge: EdgeId,
    share: f64,
) -> Result<Section, BlendError> {
    let unsolvable = || refuse(edge, None, Reason::FreeSurface);
    let middle = solver.spine.at(s).ok_or_else(unsolvable)?;
    let sides = solver.sides;
    let mut seed_params = [(0.0, 0.0); 2];
    let mut seed_feet = [middle.point; 2];
    for k in 0..2 {
        let side = sides.get(k).ok_or_else(lost)?;
        let uv = side
            .surface
            .project(middle.point)
            .map_err(|_| unsolvable())?;
        if let Some(p) = seed_params.get_mut(k) {
            *p = uv;
        }
    }
    let size = share * solver.size_at(s).ok_or_else(unsolvable)?;
    // A chamfer by a distance and an angle: each foot started its own
    // distance along its face (the second the one the faces' tangent
    // planes give at the middle).
    let sizes = match solver.shape {
        Shape::Angle {
            distance, reach, ..
        } => [share * distance, share * reach],
        Shape::Ball { .. } | Shape::Cut { .. } => [size, size],
    };
    for k in 0..2 {
        if let (Some(f), Some(i), Some(p), Some(size)) = (
            seed_feet.get_mut(k),
            into.get(k),
            seed_params.get_mut(k),
            sizes.get(k),
        ) {
            let side = sides.get(k).ok_or_else(lost)?;
            let (uv, foot) = side
                .foot(middle.point + *i * *size, *p)
                .ok_or_else(unsolvable)?;
            *f = foot;
            *p = uv;
        }
    }
    let [b1, b2] = into;
    let spread = 1.0 + b1.dot(b2);
    let centre = match solver.shape {
        Shape::Ball { .. } if spread > 1e-9 => {
            let radius = size;
            let half_cos = (0.5 * spread).sqrt();
            let half_sin = (1.0 - 0.5 * spread).max(0.0).sqrt();
            if !(half_sin > 1e-9) {
                return Err(refused(edge, Reason::Smooth));
            }
            Some(
                middle.point
                    + (b1 + b2).normalized().ok_or_else(unsolvable)?
                        * (radius / half_sin)
                        * half_cos.signum(),
            )
        }
        // Too close to tangent here for a ball to be started: said as
        // that, not as an edge tangent all along (which `oriented` has
        // ruled out at this middle, or said).
        Shape::Ball { .. } => return Err(refused(edge, Reason::FreeNearlySmooth)),
        Shape::Cut { .. } | Shape::Angle { .. } => None,
    };
    Ok(Section {
        feet: seed_feet,
        params: seed_params,
        centre,
        pole: None,
    })
}

/// Why a march past the end of an edge stopped.
#[derive(Clone, Debug)]
enum Stop {
    /// A section could not be found.
    Unsolvable,
    /// The section in the plane at `at` could not be followed from
    /// `near`, the one at `from` ([`march_out`]).
    Lost {
        from: f64,
        near: Box<Section>,
        at: f64,
    },
    /// A ball past the end of the edge could not be followed on (`walk`
    /// of [`chain`]).
    PastEnd,
    /// The ball ahead of this one, the last a walk along the balls' path
    /// came to short of the end, could not be found (`walk` of
    /// [`chain`]).
    Stuck(Box<Section>),
    /// The blend went too far past the end without leaving the third
    /// face.
    TooFar,
}

/// Whether the whole of `section` lies more than twice the tolerance
/// beyond the face `third`: outside it (`sign` 1), or inside it (−1).
fn beyond_by(third: Side<'_>, section: &Section, tol: f64, sign: f64) -> bool {
    (0..=8).all(|k| {
        section.eval(f64::from(k) / 8.0).is_some_and(|p| {
            third
                .surface
                .project(p)
                .ok()
                .and_then(|uv| third.signed(p, uv))
                .is_some_and(|(d, _)| sign * d > 2.0 * tol)
        })
    })
}

/// Sections from `from` along the edge to its end at `end` (0 or 1) and
/// past it, until a whole section lies outside the third face there;
/// with how far past the end that was.
fn march_out(
    solver: &Solver<'_>,
    from: (f64, Section),
    end: f64,
    third: Side<'_>,
    steps: Steps,
    tol: f64,
) -> Result<(Vec<(f64, Section)>, f64), Stop> {
    let out_of = |section: &Section| beyond_by(third, section, tol, 1.0);
    let direction = if end < 0.5 { -1.0 } else { 1.0 };
    let (mut s, mut last) = from;
    let mut solved = Vec::new();
    loop {
        let past = (s - end) * direction;
        let step = if past >= -1e-12 {
            match steps.doubling {
                Some(longest) => steps.outside.max(past).min(longest),
                None => steps.outside,
            }
        } else {
            steps.inside
        };
        let next = s + direction * step;
        // Followed as along the edge: where the ball moves a long way for
        // the step (the faces curving tightly under it), through sections
        // between (until 2026-12-03 in one step, and the blend refused as
        // not followed where that did not settle).
        last = solver
            .follow(s, &last, next, FOLLOW_DEPTH)
            .ok_or_else(|| Stop::Lost {
                from: s,
                near: Box::new(last),
                at: next,
            })?;
        s = next;
        solved.push((s, last));
        let past = (s - end) * direction;
        if past >= -1e-12 && out_of(&last) {
            return Ok((solved, past));
        }
        // No further than the face's approximation can take samples: a
        // blend along an edge that runs nearly along the third face has a
        // long way to go (`End::steps`), and one that never leaves it
        // would go on for ever.
        if past > steps.most_out || solved.len() >= MAX_SAMPLES {
            return Err(Stop::TooFar);
        }
    }
}

/// The cut at one end of a blend face (`last`: the end at `s = 1`), which
/// reaches `past` beyond it: from a few sizes before the end (where the
/// face is still behind the third face's surface near the corner; from
/// further in, a curved third face may be nearer on its other side).
/// `relative` is the blend's size over the edge's length. With `walk`, a
/// cut that lies further back than the edge's middle is looked for from
/// past the end inwards, in steps of an eighth of the size
/// ([`walked_in`], since 2026-12-08: until then such a cut was not found,
/// and the blend refused as not ending cleanly).
#[allow(clippy::too_many_arguments)]
fn end_cut(
    surface: &NurbsSurface,
    third: Side<'_>,
    last: bool,
    past: f64,
    relative: f64,
    limit: f64,
    scale: f64,
    walk: bool,
) -> Option<(NurbsCurve, [f64; 2])> {
    let back = (4.0 * relative).min(0.5);
    let (inner, outer) = if last {
        (1.0 - back, 1.0 + past)
    } else {
        (back, -past)
    };
    let step = walk.then_some(relative / 8.0);
    cut_curve_from(surface, third, inner, outer, limit, scale, step)
}

/// Which way is out of the blend face, at the sample nearest the middle
/// of its domain: away from the ball's centre at a convex edge (towards
/// it at a concave one); for a chamfer towards the edge at a convex one,
/// what is cut away lying there.
fn outward_from(
    solver: &Solver<'_>,
    surface: &NurbsSurface,
    params: &[f64],
    sections: &[Section],
    convex: bool,
) -> Option<Vec3> {
    let ((u0, u1), _) = surface.domain();
    let middle = 0.5 * (u0 + u1);
    let (s, section) = params
        .iter()
        .zip(sections)
        .min_by(|a, b| (a.0 - middle).abs().total_cmp(&(b.0 - middle).abs()))?;
    // The sample's own parameter on the surface (a ring's are taken from
    // its first sample round).
    let u = if *s < u0 { *s + 1.0 } else { *s };
    let p = surface.eval(u, 0.5);
    Some(match (solver.shape, section.centre) {
        (Shape::Ball { .. }, Some(c)) => {
            if convex {
                p - c
            } else {
                c - p
            }
        }
        (Shape::Ball { .. }, None) => return None,
        (Shape::Cut { .. } | Shape::Angle { .. }, _) => {
            let e = solver.spine.at(*s)?.point;
            if convex { e - p } else { p - e }
        }
    })
}

/// Whether the blend surface folds through itself between `params`
/// within `range` (of the edge's own parameter; the sections past its
/// ends are cut away), and if so on which side: 0 where the fold is
/// nearer the border on the first face, 1 nearer the other.
///
/// A blend's sections are a family of segments (a chamfer's lines) or
/// arcs (a fillet's) across the edge, one per plane across it. Where the
/// planes are not parallel they meet (about the axis of a circular edge,
/// in that axis), and a section that reaches past that line crosses the
/// sections next to it: the surface folds there, its normal turning to
/// zero and coming back the other way. On a sphere's cap smaller than
/// the distance asked for, the cut line on the cap passes over the
/// pole, the lines across the edge all go through one point of the axis,
/// and the face is a double cone through itself (the fuzzer's seed
/// 14211, 2026-10-17, which `check` passed and the mass integrator could
/// not measure). So along every sample section, and halfway between two,
/// the normal of the surface is held to the one in the middle of that
/// section: a chamfer's line keeps its side (a straight section turns its
/// normal by the twist between neighbours only, far less than a quarter
/// turn), and a fillet's normal keeps its side of the radius from the
/// ball's centre. A normal that vanishes counts as a fold.
///
/// **Along the edge** (2026-11-25, the random designs 20791978 and
/// 20821184): where the edge bends more tightly than the blend reaches
/// from it, a whole section lies past the line in which the planes across
/// the edge meet, and the sections there run back along the edge as the
/// planes move on: the surface turns over between two samples, and every
/// normal of a section turned over points the other way at once, its
/// middle's too, so holding each section to its own middle does not see
/// it. So across the part of the face that is kept (`kept`, of the edge's
/// own parameter: the sections between the cuts at its two ends, which
/// may reach past the edge's ends), the middle of every section of a
/// fillet found has its normal on one side of the radius from the ball's
/// centre. One on the other side is [`Fold::Along`]. Not the sections
/// halfway between two: their ball's centre is the mean of their
/// neighbours', which near the tip of a fillet whose radius runs to
/// nothing need not lie on the side of the face its own does. Not a
/// chamfer's: its line's side of the edge's point turns where the edge
/// turns from convex to concave, which a chamfer builds through (a loft's
/// ridge that dips below its eaves, `fillet_pinched.rs`); a chamfer's
/// sections that run back are owed a side read against its faces'
/// normals. Before, such a fillet face reached the tangency the fillet is
/// held to at its borders, which found its normal turned over there and
/// said so as a bug; where the turn lay between that check's seven
/// points, the face was handed on folded.
fn folds(
    surface: &NurbsSurface,
    params: &[f64],
    sections: &[Section],
    range: (f64, f64),
    kept: (f64, f64),
) -> Option<Fold> {
    const ACROSS: u32 = 16;
    let ((u0, _), (v0, v1)) = surface.domain();
    // Each with whether it is a section found (not one halfway between
    // two, whose ball's centre is the mean of theirs).
    let mut samples: Vec<(f64, Option<Vec3>, bool)> = Vec::with_capacity(2 * params.len());
    for (k, (s, section)) in params.iter().zip(sections).enumerate() {
        // (A section drawn into a point has no normal to hold.)
        if section.pole.is_none() {
            samples.push((*s, section.centre, true));
        }
        if let (Some(next), Some(after)) = (params.get(k + 1), sections.get(k + 1)) {
            let centre = section.centre.zip(after.centre).map(|(a, b)| (a + b) * 0.5);
            samples.push((0.5 * (s + next), centre, false));
        }
    }
    // Which ways the middles of the kept sections face: one seen facing
    // along the reference, one against it.
    let mut faced = [false, false];
    for (s, centre, found) in samples {
        let held = s >= range.0 && s <= range.1;
        let in_kept = found && s >= kept.0 && s <= kept.1;
        if !(held || in_kept) {
            continue;
        }
        let u = if s < u0 { s + 1.0 } else { s };
        let normal = |v: f64| -> Option<(Vec3, Vec3)> {
            let (p, su, sv) = surface.derivatives(u, v);
            let n = su.cross(sv);
            let scale = su.length() * sv.length();
            (n.is_finite() && scale.is_finite() && n.length() > 1e-9 * scale).then_some((p, n))
        };
        let reference = |p: Vec3, n: Vec3, mid: Vec3| match centre {
            Some(c) => n.dot(p - c),
            None => n.dot(mid),
        };
        let Some((pm, nm)) = normal(0.5 * (v0 + v1)) else {
            if held {
                return Some(Fold::Across(0));
            }
            continue;
        };
        if in_kept && let Some(c) = centre {
            let way = nm.dot(pm - c);
            if way > 0.0 {
                faced[0] = true;
            } else if way < 0.0 {
                faced[1] = true;
            }
        }
        if !held {
            continue;
        }
        let middle = reference(pm, nm, nm);
        if !(middle.abs() > 0.0) {
            return Some(Fold::Across(0));
        }
        for j in 0..=ACROSS {
            let t = f64::from(j) / f64::from(ACROSS);
            let v = v0 + (v1 - v0) * t;
            let side = usize::from(t > 0.5);
            let Some((p, n)) = normal(v) else {
                return Some(Fold::Across(side));
            };
            if !(reference(p, n, nm) * middle > 0.0) {
                return Some(Fold::Across(side));
            }
        }
    }
    (faced == [true, true]).then_some(Fold::Along)
}

/// How a blend surface folds through itself ([`folds`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Fold {
    /// A section folds across itself: nearer the border on the first face
    /// (0) or on the other (1).
    Across(usize),
    /// Sections run back along the edge, where it bends more tightly than
    /// the blend reaches from it.
    Along,
}

impl Fold {
    /// The refusal of a blend of `edge` between `faces` that folds so.
    fn refusal(self, edge: EdgeId, faces: [FaceId; 2]) -> BlendError {
        match self {
            Fold::Across(side) => refuse(edge, faces.get(side).copied(), Reason::FreeFolds),
            Fold::Along => refuse(edge, None, Reason::FreeRunsBack),
        }
    }
}

/// Whether the borders of a ring blend (each a curve with the face it is
/// to lie on) lie on their faces, in `body` as it is before the blend. A
/// border has to lie inside its face all along: inside the face's outer
/// loop and outside its holes, and clear of itself. Held so: clear of the
/// face's other edges by ten tolerances ([`stays_on`], after the splice);
/// clear of itself ([`clear_of_itself`]: where the edge comes back near
/// itself, a torus cut by a plane just past its hole's edge, a section
/// with a waist, the borders from the waist's two sides cross,
/// [`Reason::FreeCrossesItself`]; random designs 20790874 and 20816286,
/// built until the review of 2026-12-04 and refused only where they could
/// not be meshed); and with one point inside the face, its middle
/// (`Probe::on_face`: the boolean's own outline of the face;
/// [`Reason::FreeOffFace`] where it is outside). A connected curve that
/// comes near none of the face's edges and has one point inside it lies
/// inside it all along. (Found on spheres with a small cap cut off, the
/// cap's rim chamfered by the sphere's diameter: the cut line on the cap
/// lay in the cap's plane far past the cap, the body passed `topo::check`
/// and could not be meshed, random designs 20838686, 20842299, 20842508.)
/// A face the probe cannot outline, or a middle it cannot place, is not
/// looked at: the blend is refused as not shown clear
/// ([`Reason::FreeNotShownClear`]), never taken to lie on its face unseen.
/// Apart from `shown::shown_wrong`, which holds a chamfer's line against
/// the faces beside the edge in planes across it; this holds the border,
/// the line's end, against its own face.
fn borders_on_faces(
    body: &Body,
    edge: EdgeId,
    borders: [(&NurbsCurve, FaceId); 2],
    tolerance: &Tolerance,
) -> Result<(), BlendError> {
    let tol = tolerance.linear;
    let probe = crate::boolean::probe::Probe::new(body, tolerance).ok();
    for (curve, face) in borders {
        match clear_of_itself(curve, tol) {
            Apart::Yes => {}
            Apart::No { .. } => return Err(refuse(edge, Some(face), Reason::FreeCrossesItself)),
            Apart::Unknown => return Err(refuse(edge, Some(face), Reason::FreeNotShownClear)),
        }
        let range = curve.domain();
        let middle = curve.eval(0.5 * (range.0 + range.1));
        let place = probe
            .as_ref()
            .and_then(|probe| probe.on_face(face.0 as usize, middle).ok());
        match place {
            Some(crate::boolean::probe::OnFace::In) => {}
            Some(_) => return Err(refuse(edge, Some(face), Reason::FreeOffFace)),
            None => return Err(refuse(edge, Some(face), Reason::FreeNotShownClear)),
        }
    }
    Ok(())
}

/// How many pieces [`clear_of_itself`] cuts a border into, at the most.
const SELF_PIECES: u32 = 32;

/// How many chords [`clear_of_itself`] measures a border's length along
/// by.
const SELF_CHORDS: u32 = 4096;

/// Whether the closed border `curve` (a ring blend's, once round over its
/// domain) is clear of itself: no two of its points near each other that
/// are not neighbours along it, proven (`geom::certify`). Neighbours are
/// told by their place along the border: it is measured by its length
/// (4096 chords, [`SELF_CHORDS`]) and cut into pieces of equal length,
/// each held against all of the border that comes after it
/// (`curves_apart`, with the larger budget [`CLEAR_PROOF_PIECES`]), less a
/// gap along the border at each piece's ends, where the border is its
/// own neighbour. The gap reaches fifteen tolerances each way from the
/// point where two pieces meet, and two points count as near within
/// twenty: neighbouring pieces lie about thirty apart there, past the
/// twenty, and a part of the border that crosses inside a gap comes
/// within fifteen of a piece beside it, inside the twenty. Thirty-two
/// pieces, or sixteen or eight where a piece would be shorter than eight
/// gaps; on a border shorter than 64 gaps of fifteen tolerances (960
/// tolerances), eight pieces, the gap a sixty-fourth of the border and
/// near four thirds of that: a short border is answered, not taken for
/// crossing itself (with gaps held to a quarter of a piece and near held
/// at twenty tolerances, every ring border under 1 280 tolerances was
/// refused so, which main built right: the review's third round).
/// [`Apart::No`] where two such points are seen (the border crosses or
/// touches itself), [`Apart::Unknown`] where the proof does not settle; a
/// loop inside one piece (an eighth of the border at the most) is not
/// looked at. Bounded and deterministic: at most [`SELF_PIECES`] proofs,
/// each within its budget. The test of the thing itself, not of a
/// distance that stands for it: a chamfer's cut line nearer another part
/// of the edge than half its own distance (the rule of the review's first
/// round) let through a band of sizes that cross (a waist of half-width
/// 1.308 chamfered 1.32 to 1.74 along its plane; the second round).
fn clear_of_itself(curve: &NurbsCurve, tol: f64) -> Apart {
    let (a, b) = curve.domain();
    if !(b > a && tol.is_finite() && tol > 0.0) {
        return Apart::Unknown;
    }
    // The border's length from its start at each of the chords' ends.
    let chords = f64::from(SELF_CHORDS);
    let ts: Vec<f64> = (0..=SELF_CHORDS)
        .map(|i| a + (b - a) * f64::from(i) / chords)
        .collect();
    let mut along = Vec::with_capacity(ts.len());
    let mut length = 0.0;
    let mut last = curve.eval(a);
    for t in &ts {
        let p = curve.eval(*t);
        length += p.distance(last);
        along.push(length);
        last = p;
    }
    if !(length > 0.0 && length.is_finite()) {
        return Apart::Unknown;
    }
    // The parameter at `s` along the border, between the chords' ends.
    let at = |s: f64| -> Option<f64> {
        let i = along.partition_point(|x| *x < s).max(1);
        let (s0, s1) = (*along.get(i - 1)?, *along.get(i)?);
        let (t0, t1) = (*ts.get(i - 1)?, *ts.get(i)?);
        let share = if s1 > s0 {
            ((s - s0) / (s1 - s0)).clamp(0.0, 1.0)
        } else {
            0.0
        };
        Some(t0 + (t1 - t0) * share)
    };
    let gap = (15.0 * tol).min(length / 64.0);
    let near = gap * 4.0 / 3.0;
    let mut pieces = SELF_PIECES;
    while pieces > 8 && length / f64::from(pieces) < 8.0 * gap {
        pieces /= 2;
    }
    let span = length / f64::from(pieces);
    let bound = CurveBound::nurbs(curve);
    let mut unknown = false;
    for k in 0..pieces.saturating_sub(1) {
        let start = span * f64::from(k);
        let (Some(p0), Some(p1), Some(r0), Some(r1)) = (
            at(start + gap),
            at(start + span - gap),
            at(start + span + gap),
            at(length - gap),
        ) else {
            return Apart::Unknown;
        };
        if !(p1 > p0 && r1 > r0) {
            continue;
        }
        match curves_apart(&bound, (p0, p1), &bound, (r0, r1), near, CLEAR_PROOF_PIECES) {
            Apart::Yes => {}
            Apart::Unknown => unknown = true,
            no @ Apart::No { .. } => return no,
        }
    }
    if unknown { Apart::Unknown } else { Apart::Yes }
}

/// The border `border` of a blend face lies on `face` and stays on it:
/// it comes within ten tolerances of no other edge of that face but the
/// ones at its own ends. Proven (`geom::certify::curves_apart`): both
/// curves are cut into pieces held within capsules round their chords (a
/// radius from the bound on their second derivatives), pieces whose
/// capsules are further apart are apart, and the others are halved until
/// they are, or until two points of the curves are seen within ten
/// tolerances (the border meets the edge). A pair of curves that cannot be
/// told apart in the pieces allowed is refused as meeting: never a border
/// taken to stay on its face unproven. (Chords alone, as sampled before,
/// miss crossings on a curved face: each chord cuts inside the surface by
/// its sagitta, two that cross on it pass each other in space by the
/// difference.)
fn stays_on(
    body: &Body,
    edge: EdgeId,
    border: EdgeId,
    face: FaceId,
    tolerance: &Tolerance,
) -> Result<(), BlendError> {
    match keeps_clear(body, border, face, &|_| false, tolerance)? {
        Clear::Yes => Ok(()),
        Clear::Meets => Err(refuse(edge, Some(face), Reason::FreeRunsOver)),
        Clear::NotShown => Err(refuse(edge, Some(face), Reason::FreeNotShownClear)),
    }
}

/// How an edge lies against the other edges of its face
/// ([`clear_of_others`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Clear {
    /// Proven ten tolerances clear of every one held against it.
    Yes,
    /// Seen within ten tolerances of one.
    Meets,
    /// Neither, in the work the proof is allowed ([`CLEAR_PROOF_PIECES`]).
    NotShown,
}

/// Whether `edge`, laid on `face` by a blend (a border, the cut at an end
/// of the blended edge, an edge that goes on to a corner past a vertex),
/// keeps clear of the face's other edges ([`clear_of_others`]): as the
/// face's loops are, or else once the stretches of the face used up
/// exactly are out of them ([`stretch`]; tried on a copy of the body,
/// only when an edge comes near). An edge that ends where such a stretch
/// ends then meets what is left of the stretch's edges in a vertex, and
/// one that lay along the stretch and is no edge of the face any more
/// has nothing of the face to keep clear of.
fn keeps_clear(
    body: &Body,
    edge: EdgeId,
    face: FaceId,
    made: &dyn Fn(EdgeId) -> bool,
    tolerance: &Tolerance,
) -> Result<Clear, BlendError> {
    let first = clear_of_others(body, edge, face, made, tolerance)?;
    if first == Clear::Yes {
        return Ok(Clear::Yes);
    }
    let mut settled = body.clone();
    if !stretch::cancel_in(&mut settled, face, tolerance) {
        return Ok(first);
    }
    let still = settled.face(face).is_some_and(|f| {
        f.loops
            .iter()
            .filter_map(|l| settled.loop_(*l))
            .any(|l| l.coedges.iter().any(|c| c.edge == edge))
    });
    if !still {
        return Ok(Clear::Yes);
    }
    clear_of_others(&settled, edge, face, made, tolerance)
}

/// Whether `edge` keeps ten tolerances clear of every other edge of
/// `face` that shares no vertex with it, proven
/// (`geom::certify::curves_apart`): an edge that comes nearer runs over
/// it, or would with a little more, and the face would not be bounded by
/// its loops. Two edges that share a vertex are not held against each
/// other, and neither are two that one edge the blend made (`made`) joins:
/// the cut at an end and the edge of its face that an edge going on to
/// the cut's corner starts from. Those two are as near as the blend is
/// small (a round of 20 tolerances that ends past a corner passes 8 from
/// that vertex), not because one runs over the other; what such a pair
/// does elsewhere is the check's, at the end, as it is for two edges that
/// share a vertex.
fn clear_of_others(
    body: &Body,
    edge: EdgeId,
    face: FaceId,
    made: &dyn Fn(EdgeId) -> bool,
    tolerance: &Tolerance,
) -> Result<Clear, BlendError> {
    let tol = tolerance.linear;
    let data = body.edge(edge).ok_or_else(lost)?;
    let ordered = |(a, b): (f64, f64)| (a.min(b), a.max(b));
    let mine = CurveBound::new(&data.curve);
    let ends = [data.start, data.end];
    let loops = &body.face(face).ok_or_else(lost)?.loops;
    let mut not_shown = false;
    let meets = |a: &Edge, b: &Edge| {
        a.start == b.start || a.start == b.end || a.end == b.start || a.end == b.end
    };
    for l in loops {
        for coedge in &body.loop_(*l).ok_or_else(lost)?.coedges {
            if coedge.edge == edge {
                continue;
            }
            let other = body.edge(coedge.edge).ok_or_else(lost)?;
            if ends.contains(&other.start) || ends.contains(&other.end) {
                continue;
            }
            let theirs = CurveBound::new(&other.curve);
            let prove = |most| {
                curves_apart(
                    &mine,
                    ordered(data.range),
                    &theirs,
                    ordered(other.range),
                    10.0 * tol,
                    most,
                )
            };
            // Not settled in the usual work: once more with the larger
            // budget before it is said either way.
            let apart = match prove(PROOF_PIECES) {
                Apart::Unknown => prove(CLEAR_PROOF_PIECES),
                apart => apart,
            };
            if apart == Apart::Yes {
                continue;
            }
            let joined = loops
                .iter()
                .filter_map(|l| body.loop_(*l))
                .flat_map(|l| &l.coedges)
                .filter(|c| c.edge != edge && c.edge != coedge.edge && made(c.edge))
                .filter_map(|c| body.edge(c.edge))
                .any(|between| meets(between, data) && meets(between, other));
            if !joined {
                match apart {
                    Apart::No { .. } => return Ok(Clear::Meets),
                    _ => not_shown = true,
                }
            }
        }
    }
    Ok(if not_shown {
        Clear::NotShown
    } else {
        Clear::Yes
    })
}

/// The borders `borders` of a blend face, each with the face it lies on:
/// each stays on its face ([`stays_on`]), and a fillet face is tangent to
/// it, measured again on the body at seven points (to ten times what the
/// approximation was refined to); a chamfer passes (whether its line
/// runs through a face beside the edge is `shown`'s).
fn tangent_along(
    body: &Body,
    edge: EdgeId,
    borders: &[(EdgeId, FaceId)],
    blend_face: FaceId,
    shape: Shape,
    law: Option<&law::Along<'_>>,
    tolerance: &Tolerance,
) -> Result<(), BlendError> {
    for (border, face) in borders {
        stays_on(body, edge, *border, *face, tolerance)?;
    }
    if let Shape::Ball { radius, .. } = shape {
        // Tangent to both faces along its borders, measured.
        let limit = 10.0 * bend(tolerance, radius);
        for &(border, face) in borders {
            let data = body.edge(border).ok_or_else(lost)?;
            body.face(blend_face).ok_or_else(lost)?;
            body.face(face).ok_or_else(lost)?;
            for k in 1..8 {
                let t = data.range.0 + (data.range.1 - data.range.0) * f64::from(k) / 8.0;
                let p = data.curve.eval(t);
                let normal = |f: FaceId| super::outward(body, f, p).ok();
                let (Some(a), Some(b)) = (normal(blend_face), normal(face)) else {
                    return Err(refuse(edge, Some(face), Reason::NoNormal));
                };
                // A radius that varies: as closely as the face was
                // refined here, by the radius of this place (a border of
                // such a fillet is its surface's own curve along the
                // edge, so its parameter is the place).
                let limit = match law.and_then(|law| law.radius(t)) {
                    Some(here) => 10.0 * bend(tolerance, here),
                    None => limit,
                };
                if !(a.cross(b).length() <= limit && a.dot(b) > 0.0) {
                    return Err(refuse(edge, Some(face), Reason::NotTangent));
                }
            }
        }
    }
    Ok(())
}

/// The blend face along a closed edge: sections evenly round it (a
/// fillet's then in the planes square to the closed path of their
/// centres), joined by the closed cubic through them (with continuous
/// curvature where they meet), refined as [`refine`] does an open one.
/// With the samples it went through.
type Ring = (NurbsSurface, Vec<f64>, Vec<Section>);

fn ring(
    solver: &Solver<'_>,
    seed: Section,
    data: &Edge,
    tolerance: &Tolerance,
) -> Result<Ring, Unfitted> {
    let not = Unfitted::NotWithin;
    let size = solver.shape.size();
    let mut length = 0.0;
    let mut last = data.curve.eval(data.range.0);
    for k in 1..=128 {
        let t = data.range.0 + (data.range.1 - data.range.0) * f64::from(k) / 128.0;
        let p = data.curve.eval(t);
        length += p.distance(last);
        last = p;
    }
    if !(length > 0.0 && size > 0.0) {
        return Err(not);
    }
    let count = (length / size).ceil().clamp(12.0, 200.0);
    let step = 1.0 / count;
    // Round from the seed at s = 1/2, each section from the one before,
    // followed in steps where it is not found at once (as along an open
    // edge, `march_to`): none, and the ring has no section there.
    let mut solved = Vec::new();
    let mut near = seed;
    let (mut s, mut from) = (0.5, 0.5);
    let tol = tolerance.linear;
    // A chamfer's section whose cut point lies where the planes across the
    // edge meet: the face folds there (the march, if it stops, stops for
    // that).
    let folded = |solved: &[(f64, Section)]| {
        solved
            .iter()
            .find_map(|(at, x)| past_the_meeting(solver, *at, x, tol))
            .map(Unfitted::Folds)
    };
    while s < 1.5 - 0.5 * step {
        let Some(found) = solver.follow(from, &near, s, FOLLOW_DEPTH) else {
            return Err(folded(&solved).unwrap_or(Unfitted::NoSection));
        };
        near = found;
        solved.push((s.rem_euclid(1.0), near));
        from = s;
        s += step;
    }
    if let Some(fold) = folded(&solved) {
        return Err(fold);
    }
    solved.sort_by(|a, b| a.0.total_cmp(&b.0));
    let limit = 0.25 * tolerance.linear;
    // A fillet's sections are then taken in the planes square to the
    // closed path of the balls' centres (a cubic with continuous
    // curvature through the centres found): the planes across the
    // edge turn only as smoothly as the edge's curve, and an edge that is
    // a fitted curve (where two cylinders meet: a cubic with continuous
    // tangents only) gives planes whose turning jumps at every knot,
    // which the refinement of the face cannot follow. Which planes pick
    // the balls does not change the surface. A chamfer's lines are
    // measured from the edge's point in its plane, so it keeps the
    // edge's planes.
    let path = match solver.shape {
        Shape::Ball { .. } => {
            let balls: Vec<Section> = solved.iter().map(|x| x.1).collect();
            let (curve, at) = closed_path(&balls).ok_or(not)?;
            Some((curve, at, balls))
        }
        Shape::Cut { .. } | Shape::Angle { .. } => None,
    };
    let along_path;
    let (solver, mut params, mut sections) = match &path {
        Some((curve, at, balls)) => {
            along_path = Solver {
                spine: Spine {
                    curve,
                    range: (0.0, 1.0),
                    closed: true,
                    joints: [None, None],
                    turn: 0.0,
                },
                sides: solver.sides,
                shape: solver.shape,
                scale: solver.scale,
                moved: None,
                settle: solver.settle,
                law: None,
            };
            let mut params = Vec::with_capacity(at.len());
            let mut sections = Vec::with_capacity(at.len());
            for (s, near) in at.iter().zip(balls) {
                sections.push(along_path.section(*s, near).ok_or(Unfitted::NoSection)?);
                params.push(*s);
            }
            (&along_path, params, sections)
        }
        None => (
            solver,
            solved.iter().map(|x| x.0).collect(),
            solved.iter().map(|x| x.1).collect(),
        ),
    };
    let bend = bend(tolerance, size);
    let surface = refine(solver, &mut params, &mut sections, limit, bend, true)?;
    Ok((surface, params, sections))
}

/// The closed path of the centres of `balls` (in order round the edge):
/// the cubic with continuous curvature through them, one Bézier piece
/// per pair, its parameter their distance along the chords from 0 round
/// to 1; with each ball's parameter.
fn closed_path(balls: &[Section]) -> Option<(Curve3, Vec<f64>)> {
    use craft3d_geom::refine::periodic_derivatives;
    let centres: Vec<Vec3> = balls.iter().map(|b| b.centre).collect::<Option<_>>()?;
    let n = centres.len();
    let chords: Vec<f64> = (0..n)
        .map(|i| Some(centres.get(i)?.distance(*centres.get((i + 1) % n)?)))
        .collect::<Option<_>>()?;
    let total: f64 = chords.iter().sum();
    if n < 3 || !(total > 0.0) || chords.iter().any(|c| !(*c > 0.0)) {
        return None;
    }
    let steps: Vec<f64> = chords.iter().map(|c| c / total).collect();
    let mut params = Vec::with_capacity(n);
    let mut sum = 0.0;
    for step in &steps {
        params.push(sum);
        sum += step;
    }
    let values: Vec<Vec<f64>> = centres.iter().map(|c| vec![c.x, c.y, c.z]).collect();
    let derivatives = periodic_derivatives(&steps, &values).ok()?;
    let tangent = |i: usize| -> Option<Vec3> {
        match derivatives.get(i % n)?.as_slice() {
            [x, y, z] => Some(Vec3::new(*x, *y, *z)),
            _ => None,
        }
    };
    let mut ctrl = Vec::with_capacity(3 * n + 1);
    for i in 0..n {
        let (p, q) = (*centres.get(i)?, *centres.get((i + 1) % n)?);
        let third = *steps.get(i)? / 3.0;
        ctrl.push(p);
        ctrl.push(p + tangent(i)? * third);
        ctrl.push(q - tangent(i + 1)? * third);
    }
    ctrl.push(*centres.first()?);
    let mut knots = vec![0.0; 4];
    for p in params.iter().skip(1) {
        knots.extend([*p; 3]);
    }
    knots.extend([1.0; 4]);
    let curve = NurbsCurve::polynomial(3, knots, ctrl).ok()?;
    Some((Curve3::Nurbs(curve), params))
}

/// The closed surface through the sections at `params` (increasing, in
/// [0, 1)): per row of control points the closed cubic with continuous
/// curvature through their homogeneous points, one Bézier piece per pair
/// of sections; its parameter runs from the first section round to it
/// again.
fn ring_surface(params: &[f64], sections: &[Section]) -> Option<NurbsSurface> {
    use craft3d_geom::refine::periodic_derivatives;
    let n = params.len();
    if n < 3 {
        return None;
    }
    let (nets, values) = homogeneous(sections)?;
    let across = nets.first()?.len();
    let first = *params.first()?;
    let steps: Vec<f64> = (0..n)
        .map(|i| {
            let a = params.get(i).copied().unwrap_or(0.0);
            let b = params.get(i + 1).copied().unwrap_or(first + 1.0);
            b - a
        })
        .collect();
    let tangents = periodic_derivatives(&steps, &values).ok()?;
    let count_u = 3 * n + 1;
    let mut ctrl = vec![Vec3::ZERO; count_u * across];
    let mut weights = vec![0.0; count_u * across];
    for j in 0..across {
        let h = |i: usize| -> Option<(Vec3, f64)> {
            let (p, w) = *nets.get(i % n)?.get(j)?;
            Some((p * w, w))
        };
        let t = |i: usize| -> Option<(Vec3, f64)> {
            match tangents.get(i % n)?.get(4 * j..4 * j + 4)? {
                [x, y, z, w] => Some((Vec3::new(*x, *y, *z), *w)),
                _ => None,
            }
        };
        let mut column = Vec::with_capacity(count_u);
        for i in 0..n {
            let third = *steps.get(i)? / 3.0;
            let (a, ta) = (h(i)?, t(i)?);
            let (b, tb) = (h(i + 1)?, t(i + 1)?);
            column.push(a);
            column.push((a.0 + ta.0 * third, a.1 + ta.1 * third));
            column.push((b.0 - tb.0 * third, b.1 - tb.1 * third));
        }
        column.push(h(0)?);
        for (i, (p, w)) in column.into_iter().enumerate() {
            if !(w > 0.0) {
                return None;
            }
            let index = i * across + j;
            *ctrl.get_mut(index)? = p * (1.0 / w);
            *weights.get_mut(index)? = w;
        }
    }
    let mut knots_u = vec![first; 4];
    for &p in params.iter().skip(1) {
        knots_u.extend([p, p, p]);
    }
    knots_u.extend([first + 1.0; 4]);
    let mut knots_v = vec![0.0; across];
    knots_v.extend(std::iter::repeat_n(1.0, across));
    NurbsSurface::new(
        3,
        across - 1,
        knots_u,
        knots_v,
        count_u,
        across,
        ctrl,
        weights,
    )
    .ok()
}

/// Adds a vertex at `point` to `body`; its id.
fn add_vertex(body: &mut Body, point: Vec3) -> Result<VertexId, BlendError> {
    let id = VertexId(u32::try_from(body.vertices.len()).map_err(|_| lost())?);
    body.vertices.push(Vertex { point });
    Ok(id)
}

/// Adds `edge` to `body`; its id.
fn add_edge(body: &mut Body, edge: Edge) -> Result<EdgeId, BlendError> {
    let id = EdgeId(u32::try_from(body.edges.len()).map_err(|_| lost())?);
    body.edges.push(edge);
    Ok(id)
}

/// The faces beside a blend once its face is in: `faces[1]` uses
/// `second_border` where it used `edge` (which stays the first border),
/// and both run it the other way round when `turn` (a chain that goes
/// against the edge's curve). How `faces[0]` runs along the first border
/// then (whether its coedge is reversed).
fn hang_borders(
    body: &mut Body,
    edge: EdgeId,
    faces: [FaceId; 2],
    second_border: EdgeId,
    turn: bool,
) -> Result<bool, BlendError> {
    let mut found = None;
    for (k, face) in faces.iter().enumerate() {
        let loops = body.face(*face).ok_or_else(lost)?.loops.clone();
        let mut done = false;
        for l in loops {
            let ring = body.loops.get_mut(l.0 as usize).ok_or_else(lost)?;
            for coedge in &mut ring.coedges {
                if coedge.edge != edge {
                    continue;
                }
                if k == 1 {
                    coedge.edge = second_border;
                }
                if turn {
                    coedge.reversed = !coedge.reversed;
                }
                if k == 0 {
                    found = Some(coedge.reversed);
                }
                done = true;
            }
        }
        if !done {
            return Err(lost());
        }
    }
    found.ok_or_else(lost)
}

/// Adds the blend face on `surface` with the loops `loops` to the shell
/// of `beside`, facing along `outward` at `(u, 0.5)`; its id.
fn add_face(
    body: &mut Body,
    surface: NurbsSurface,
    loops: Vec<Vec<Coedge>>,
    u: f64,
    outward: Vec3,
    beside: FaceId,
) -> Result<FaceId, BlendError> {
    let mut ids = Vec::with_capacity(loops.len());
    for coedges in loops {
        ids.push(LoopId(u32::try_from(body.loops.len()).map_err(|_| lost())?));
        body.loops.push(Loop { coedges });
    }
    let (_, du, dv) = surface.derivatives(u, 0.5);
    let reversed = du.cross(dv).dot(outward) < 0.0;
    let id = FaceId(u32::try_from(body.faces.len()).map_err(|_| lost())?);
    body.faces.push(craft3d_topo::Face {
        surface: Surface::Nurbs(surface),
        reversed,
        loops: ids,
    });
    body.shells
        .iter_mut()
        .find(|s| s.faces.contains(&beside))
        .ok_or_else(lost)?
        .faces
        .push(id);
    Ok(id)
}

/// Puts the blend face of a closed edge into the body: the edge becomes
/// the first border (its vertex moved onto it), the second border is new
/// with a vertex of its own, and the face between them has the two as
/// its loops.
fn splice_ring(
    body: &mut Body,
    edge: EdgeId,
    [first, second]: [FaceId; 2],
    surface: NurbsSurface,
    outward: Vec3,
) -> Result<(FaceId, EdgeId), BlendError> {
    let ((u0, u1), _) = surface.domain();
    let b1 = border(&surface, false).ok_or_else(lost)?;
    let b2 = border(&surface, true).ok_or_else(lost)?;
    let vertex = body.edge(edge).ok_or_else(lost)?.start;
    if let Some(v) = body.vertices.get_mut(vertex.0 as usize) {
        v.point = b1.eval(u0);
    }
    let added = add_vertex(body, b2.eval(u0))?;
    *body.edges.get_mut(edge.0 as usize).ok_or_else(lost)? = Edge {
        curve: Curve3::Nurbs(b1),
        range: (u0, u1),
        start: vertex,
        end: vertex,
    };
    let second_border = add_edge(
        body,
        Edge {
            curve: Curve3::Nurbs(b2),
            range: (u0, u1),
            start: added,
            end: added,
        },
    )?;
    let first_reversed = hang_borders(body, edge, [first, second], second_border, false)?;
    let loops = [(edge, !first_reversed), (second_border, first_reversed)]
        .map(|(edge, reversed)| vec![Coedge { edge, reversed }]);
    let id = add_face(body, surface, loops.into(), 0.5 * (u0 + u1), outward, first)?;
    Ok((id, second_border))
}

/// The loop of a blend face: along its first border against the way the
/// first face runs it (`first_reversed`: how the first face's coedge
/// runs), then from the first border's corner to the second's at the end
/// it has come to (`finish` or `start`: edges each with whether it runs
/// that way against its curve), back along the second border, and across
/// the other end.
fn blend_loop(
    first_border: EdgeId,
    second_border: EdgeId,
    first_reversed: bool,
    start: &[(EdgeId, bool)],
    finish: &[(EdgeId, bool)],
) -> Vec<Coedge> {
    let coedge = |edge: EdgeId, reversed: bool| Coedge { edge, reversed };
    let forwards = |list: &[(EdgeId, bool)]| -> Vec<Coedge> {
        list.iter().map(|(e, r)| coedge(*e, *r)).collect()
    };
    let backwards = |list: &[(EdgeId, bool)]| -> Vec<Coedge> {
        list.iter().rev().map(|(e, r)| coedge(*e, !*r)).collect()
    };
    let mut coedges = Vec::with_capacity(2 + start.len() + finish.len());
    if first_reversed {
        // The first face runs the border backwards: this face forwards.
        coedges.push(coedge(first_border, false));
        coedges.extend(forwards(finish));
        coedges.push(coedge(second_border, true));
        coedges.extend(backwards(start));
    } else {
        coedges.push(coedge(first_border, true));
        coedges.extend(forwards(start));
        coedges.push(coedge(second_border, false));
        coedges.extend(backwards(finish));
    }
    coedges
}

/// At one end of a blend: moves the vertex of the edge to `corners[0]`
/// (where the first border ends), adds a vertex at `corners[1]` (the
/// second border's end), and shortens the two other edges there to the
/// corners; returns the vertices of the two corners. A corner that is
/// the far end of the other edge on its side (a border that runs exactly
/// into the corner where that edge turns: a second chamfer of the size
/// of an earlier one beside it) is that end's vertex, and the other edge,
/// taken whole, leaves the body (its vertex there with it on the first
/// side); [`compact`] drops what no longer has a use.
fn cut_back(
    body: &mut Body,
    end: &End,
    faces: [FaceId; 2],
    corners: [Vec3; 2],
    tol: f64,
    too_large: &dyn Fn(FaceId) -> BlendError,
) -> Result<[VertexId; 2], BlendError> {
    let [first_corner, second_corner] = corners;
    let mut found = [end.vertex, end.vertex];
    for (k, (other, point)) in end.others.iter().zip(corners).enumerate() {
        let face = *faces.get(k).ok_or_else(lost)?;
        let data = body.edge(*other).ok_or_else(lost)?.clone();
        let far = if data.start == end.vertex {
            data.end
        } else {
            data.start
        };
        let far_point = body.vertex(far).ok_or_else(lost)?.point;
        if far != end.vertex && far_point.distance(point) <= tol {
            take_whole(body, *other);
            if let Some(slot) = found.get_mut(k) {
                *slot = far;
            }
            continue;
        }
        let Ok(on_other) = parameter_on(&data, point, tol) else {
            return Err(too_large(face));
        };
        // Not on the edge itself: past the vertices at which the boundary
        // between this face and the third goes on between the same two
        // faces (a split of one curve of contact, such as where a
        // cylinder's parameter closes), the edges passed taken whole.
        let along = match on_other {
            Some(_) => None,
            None => walk_on(
                body,
                *other,
                end.vertex,
                [face, end.third],
                end.across.get(k).copied().flatten(),
                point,
                tol,
            ),
        };
        if let Some((passed, at)) = along {
            for e in &passed {
                take_whole(body, *e);
            }
            match at {
                Along::At(vertex) => {
                    if let Some(slot) = found.get_mut(k) {
                        *slot = vertex;
                    }
                    continue;
                }
                Along::On {
                    edge: next,
                    near,
                    t,
                } => {
                    let target = corner_vertex(body, end, k, second_corner)?;
                    if let Some(slot) = found.get_mut(k) {
                        *slot = target;
                    }
                    shorten(body, next, near, target, t)?;
                    continue;
                }
            }
        }
        let target = corner_vertex(body, end, k, second_corner)?;
        if let Some(slot) = found.get_mut(k) {
            *slot = target;
        }
        if let Some(t) = on_other {
            shorten(body, *other, end.vertex, target, t)?;
            continue;
        }
        let (lo, hi) = data.range;
        // Past the vertex (a blend that adds material, at a concave edge,
        // ending where the faces beside it meet the third face at convex
        // edges, as a blade's root fillet at the blade's end): the edge
        // keeps all it had, and a new edge goes on from its end to the
        // corner along both its faces (a line between two planes; any other
        // curve through points where the faces cross, held to both between
        // them), the vertex between the two left where it was.
        let at_start = data.start == end.vertex;
        let (vertex, d) = data.curve.derivatives(if at_start { lo } else { hi });
        let out = (if at_start { -d } else { d })
            .normalized()
            .ok_or_else(lost)?;
        if !((point - vertex).dot(out) > tol) {
            return Err(too_large(face));
        }
        let (curve, range) =
            going_on(body, vertex, point, [face, end.third], tol).ok_or_else(|| too_large(face))?;
        let middle = add_vertex(body, vertex)?;
        let slot = body.edges.get_mut(other.0 as usize).ok_or_else(lost)?;
        if at_start {
            slot.start = middle;
        } else {
            slot.end = middle;
        }
        let on = add_edge(
            body,
            Edge {
                curve,
                range,
                start: middle,
                end: target,
            },
        )?;
        for f in [face, end.third] {
            insert_next_to(body, f, *other, on, middle)?;
            let lengthened = body.edge(on).ok_or_else(lost)?.clone();
            // The face's surface has to reach where the edge now goes.
            widen_to(body, f, &lengthened, tol).ok_or_else(|| too_large(face))?;
        }
    }
    if found[0] == end.vertex
        && let Some(v) = body.vertices.get_mut(end.vertex.0 as usize)
    {
        v.point = first_corner;
    }
    Ok(found)
}

/// Takes `edge` whole out of the body: out of every loop, and nothing
/// ends at it any more ([`compact`] drops it and the vertices only it
/// had).
fn take_whole(body: &mut Body, edge: EdgeId) {
    for ring in &mut body.loops {
        ring.coedges.retain(|c| c.edge != edge);
    }
    if let Some(slot) = body.edges.get_mut(edge.0 as usize) {
        slot.start = VertexId(u32::MAX);
        slot.end = VertexId(u32::MAX);
    }
}

/// The parameter of `point` on the edge `data` when it lies on it within
/// `tol`, strictly between its ends: the edge's nearest point, within its
/// range (`Curve3::nearest_in`; until 2026-11-29 the whole curve's foot,
/// turned into the range by whole periods); `Err` when it is not found.
fn parameter_on(data: &Edge, point: Vec3, tol: f64) -> Result<Option<f64>, ()> {
    let (t, d) = data.curve.nearest_in(data.range, point).ok_or(())?;
    let (lo, hi) = data.range;
    let span = hi - lo;
    let on = d <= tol && t > lo + 1e-9 * span && t < hi - 1e-9 * span;
    Ok(on.then_some(t))
}

/// The vertex of a corner at one end of a blend: the end's own vertex on
/// the first side (moved there once both sides are done), a new one at
/// `point` on the second.
fn corner_vertex(
    body: &mut Body,
    end: &End,
    side: usize,
    point: Vec3,
) -> Result<VertexId, BlendError> {
    if side == 0 {
        return Ok(end.vertex);
    }
    add_vertex(body, point)
}

/// Shortens `edge` at its end at `near` to the parameter `t`, where it
/// now ends at `target`.
fn shorten(
    body: &mut Body,
    edge: EdgeId,
    near: VertexId,
    target: VertexId,
    t: f64,
) -> Result<(), BlendError> {
    let slot = body.edges.get_mut(edge.0 as usize).ok_or_else(lost)?;
    if slot.start == near {
        slot.range.0 = t;
        slot.start = target;
    } else if slot.end == near {
        slot.range.1 = t;
        slot.end = target;
    } else {
        return Err(lost());
    }
    Ok(())
}

/// Where a corner of a blend lies on the boundary between a face and the
/// third face, past the edge it starts from.
#[derive(Clone, Copy, Debug)]
enum Along {
    /// At this vertex of the boundary.
    At(VertexId),
    /// On `edge`, at `t`; `near` is its end towards the blend.
    On {
        edge: EdgeId,
        near: VertexId,
        t: f64,
    },
}

/// The corner `point` on the boundary between `faces` (a face beside the
/// edge and the third face), followed from `other` (which leaves the
/// blended edge's vertex `from` along it) across every vertex at which
/// that boundary goes on between the same two faces and nothing else
/// meets: a vertex of those two edges only, a split of one curve of
/// contact (where the parameter of a cylinder or a revolved face closes,
/// or where an earlier operation cut the curve) that bounds nothing of
/// either face. And across the vertex where `across` (a smooth edge of the
/// face, which the blend's border crosses: [`cross`]) leaves the
/// boundary: from there on the boundary is the one between the face
/// beyond that edge and the third face. With the edges passed, which the
/// blend takes whole. `None` where the boundary turns into another face,
/// or ends, before the corner is reached.
fn walk_on(
    body: &Body,
    other: EdgeId,
    from: VertexId,
    [face, third]: [FaceId; 2],
    across: Option<EdgeId>,
    point: Vec3,
    tol: f64,
) -> Option<(Vec<EdgeId>, Along)> {
    let pair = |e: EdgeId| {
        let mut f = faces_of_edge(body, e);
        f.sort();
        f
    };
    let sorted = |a: FaceId, b: FaceId| if a <= b { vec![a, b] } else { vec![b, a] };
    let mut want = sorted(face, third);
    let mut crossed = false;
    let mut passed = Vec::new();
    let mut current = other;
    let mut near = from;
    // Every edge at most once.
    for _ in 0..body.edges.len() {
        let data = body.edge(current)?;
        let far = if data.start == near {
            data.end
        } else if data.end == near {
            data.start
        } else {
            return None;
        };
        if far == near || far == from {
            return None;
        }
        let rest = edges_at(body, far, current);
        let next = match rest.as_slice() {
            [next] => *next,
            // The smooth edge leaves here: the boundary goes on between
            // the face beyond it and the third face.
            [a, b] if !crossed && across.is_some_and(|g| g == *a || g == *b) => {
                let (g, next) = if across == Some(*a) {
                    (*a, *b)
                } else {
                    (*b, *a)
                };
                let beyond = match faces_of_edge(body, g).as_slice() {
                    [x, y] if *x == face && *y != face => *y,
                    [x, y] if *y == face && *x != face => *x,
                    _ => return None,
                };
                want = sorted(beyond, third);
                crossed = true;
                next
            }
            _ => return None,
        };
        if next == other || passed.contains(&next) || pair(next) != want {
            return None;
        }
        passed.push(current);
        let next_data = body.edge(next)?;
        if next_data.start == next_data.end {
            return None;
        }
        let next_far = if next_data.start == far {
            next_data.end
        } else {
            next_data.start
        };
        if body.vertex(next_far)?.point.distance(point) <= tol {
            passed.push(next);
            return Some((passed, Along::At(next_far)));
        }
        if let Ok(Some(t)) = parameter_on(next_data, point, tol) {
            return Some((
                passed,
                Along::On {
                    edge: next,
                    near: far,
                    t,
                },
            ));
        }
        current = next;
        near = far;
    }
    None
}

/// The curve from `from` to `to` along where the surfaces of `faces`
/// cross, with its range: a line where both are planes (exact), otherwise
/// a cubic through points of both (alternating projections onto each,
/// continued past its patch), refined until every point halfway between
/// two of them is within a quarter of the tolerance of both.
fn going_on(
    body: &Body,
    from: Vec3,
    to: Vec3,
    faces: [FaceId; 2],
    tol: f64,
) -> Option<(Curve3, (f64, f64))> {
    let [fa, fb] = faces;
    let surfaces = [&body.face(fa)?.surface, &body.face(fb)?.surface];
    // (Each surface's closure read once, not at every foot.)
    let sides = surfaces.map(|s| Side::on(s, false));
    let limit = 0.25 * tol;
    let near = |p: Vec3| {
        sides
            .iter()
            .all(|s| foot_past(s, p).is_some_and(|f| f.distance(p) <= limit))
    };
    if !(near(from) && near(to)) {
        return None;
    }
    if surfaces.iter().all(|s| matches!(s, Surface::Plane(_))) {
        let line = craft3d_geom::Line::through(from, to).ok()?;
        let curve = Curve3::Line(line);
        let range = (curve.project(from).ok()?, curve.project(to).ok()?);
        return Some((curve, range));
    }
    let mut n = 4_u32;
    for _ in 0..8 {
        let mut points = vec![from];
        for j in 1..n {
            let guess = from + (to - from) * (f64::from(j) / f64::from(n));
            points.push(onto_both(&sides, guess, limit)?);
        }
        points.push(to);
        let mut params = vec![0.0];
        for pair in points.windows(2) {
            let [a, b] = pair else { return None };
            let last = *params.last()?;
            params.push(last + a.distance(*b));
        }
        let total = *params.last()?;
        if !(total > 0.0) {
            return None;
        }
        for p in &mut params {
            *p /= total;
        }
        let curve = curve_through(&params, &points)?;
        // At the middles, and proven between them on both surfaces.
        let proven = || {
            surfaces.iter().all(|s| {
                s.project(from).is_ok_and(|start| {
                    proven_on(&curve, (0.0, 1.0), s, start, &params, limit).is_ok()
                })
            })
        };
        if params
            .windows(2)
            .all(|w| matches!(w, [a, b] if near(curve.eval(0.5 * (a + b)))))
            && proven()
        {
            return Some((Curve3::Nurbs(curve), (0.0, 1.0)));
        }
        n *= 2;
    }
    None
}

/// Puts `on` (an edge that goes on from `edge` at `at`) into the loops of
/// `face` next to `edge`: after it where the loop arrives at `at` along
/// it, before it where the loop leaves `at` along it.
fn insert_next_to(
    body: &mut Body,
    face: FaceId,
    edge: EdgeId,
    on: EdgeId,
    at: VertexId,
) -> Result<(), BlendError> {
    let (start, end) = {
        let data = body.edge(edge).ok_or_else(lost)?;
        (data.start, data.end)
    };
    let on_starts_at = body.edge(on).ok_or_else(lost)?.start == at;
    let loops = body.face(face).ok_or_else(lost)?.loops.clone();
    for l in loops {
        let ring = body.loops.get(l.0 as usize).ok_or_else(lost)?.clone();
        let Some(index) = ring.coedges.iter().position(|c| c.edge == edge) else {
            continue;
        };
        let here = *ring.coedges.get(index).ok_or_else(lost)?;
        let arrives = if here.reversed { start } else { end };
        let mut coedges = ring.coedges.clone();
        if arrives == at {
            // Leaving `at` along `on`.
            coedges.insert(
                index + 1,
                Coedge {
                    edge: on,
                    reversed: !on_starts_at,
                },
            );
        } else {
            // Arriving at `at` along `on`.
            coedges.insert(
                index,
                Coedge {
                    edge: on,
                    reversed: on_starts_at,
                },
            );
        }
        if let Some(slot) = body.loops.get_mut(l.0 as usize) {
            slot.coedges = coedges;
        }
        return Ok(());
    }
    Err(lost())
}

/// Grows the spline surface of `face` past its domain (continued as the
/// function it is, so nothing of the face moves) until it takes in the
/// edge `edge` lies along it: where a blend lengthens an edge beyond the
/// patch the face was made on. Analytic surfaces have no bounds to grow.
fn widen_to(body: &mut Body, face: FaceId, edge: &Edge, tol: f64) -> Option<()> {
    let data = body.face(face)?;
    let nurbs = match &data.surface {
        Surface::Nurbs(n) => n.clone(),
        Surface::Bezier(b) => NurbsSurface::from_bezier(b).ok()?,
        _ => return Some(()),
    };
    let ((u0, u1), (v0, v1)) = nurbs.domain();
    let (mut lo_u, mut hi_u, mut lo_v, mut hi_v) = (u0, u1, v0, v1);
    let side = Side::on(&data.surface, false);
    for j in 0..=32 {
        let t = edge.range.0 + (edge.range.1 - edge.range.0) * f64::from(j) / 32.0;
        let p = edge.curve.eval(t);
        let start = data.surface.project(p).ok()?;
        let ((u, v), foot) = side.foot(p, start)?;
        // Only as far as the edge reaches along the surface continued: a
        // foot that is not the edge's point says the surface does not go
        // on there as the edge does.
        if !(foot.distance(p) <= tol) {
            return None;
        }
        lo_u = lo_u.min(u);
        hi_u = hi_u.max(u);
        lo_v = lo_v.min(v);
        hi_v = hi_v.max(v);
    }
    if (lo_u, hi_u, lo_v, hi_v) == (u0, u1, v0, v1) {
        return Some(());
    }
    let wider = nurbs.extended((lo_u, hi_u), (lo_v, hi_v), tol).ok()?;
    body.faces.get_mut(face.0 as usize)?.surface = Surface::Nurbs(wider);
    Some(())
}

/// The nearest point to `p` on both `surfaces` (where they cross), by
/// alternating projections; `None` unless it lies within `limit` of both.
fn onto_both(sides: &[Side<'_>; 2], p: Vec3, limit: f64) -> Option<Vec3> {
    let mut q = p;
    for _ in 0..200 {
        let before = q;
        for s in sides {
            q = foot_past(s, q)?;
        }
        if q.distance(before) <= 1e-3 * limit {
            break;
        }
    }
    sides
        .iter()
        .all(|s| foot_past(s, q).is_some_and(|f| f.distance(q) <= limit))
        .then_some(q)
}

/// The nearest point to `p` of `side`'s surface, a spline surface
/// continued past its domain as the polynomials its end spans are (where a
/// face's edge is lengthened beyond it), round its seam where it closes on
/// itself ([`Side::wrapped`]).
fn foot_past(side: &Side<'_>, p: Vec3) -> Option<Vec3> {
    let start = side.surface.project(p).ok()?;
    side.foot(p, start).map(|(_, f)| f)
}

/// Puts the cut `cut` (from the first face's corner to the second face's,
/// the vertices `[own, added]`) into the third face at `end`, in place of
/// its corner.
fn insert_cut(
    body: &mut Body,
    end: &End,
    cut: EdgeId,
    [own, added]: [VertexId; 2],
) -> Result<(), BlendError> {
    let loops = body.face(end.third).ok_or_else(lost)?.loops.clone();
    let mut done = false;
    for l in loops {
        let ring = body.loops.get(l.0 as usize).ok_or_else(lost)?.clone();
        let mut coedges = Vec::with_capacity(ring.coedges.len() + 1);
        for coedge in &ring.coedges {
            coedges.push(*coedge);
            let data = body.edge(coedge.edge).ok_or_else(lost)?;
            let arrives = if coedge.reversed {
                data.start
            } else {
                data.end
            };
            // The coedge that arrives at a corner (the edge that was there,
            // or what `cut_back` made go on from it: a loop passes a
            // vertex once).
            if !done && arrives == own {
                // From the first face's corner to the second's.
                coedges.push(Coedge {
                    edge: cut,
                    reversed: false,
                });
                done = true;
            } else if !done && arrives == added {
                coedges.push(Coedge {
                    edge: cut,
                    reversed: true,
                });
                done = true;
            }
        }
        if let Some(slot) = body.loops.get_mut(l.0 as usize) {
            slot.coedges = coedges;
        }
    }
    if done { Ok(()) } else { Err(lost()) }
}

/// Every loop of every face still lies where it bounds its face
/// (`craft3d_topo::stranded`): a blend built in place cuts its faces back
/// (the two beside the edge, the third faces at its ends) and knows only
/// the loops it changes, so a hole or a boss wholly inside what it takes
/// is left outside its face, a body every other check passes. Refused as
/// reaching that face, which `fit` reads as no room.
fn no_stranded_loop(body: &Body, edge: EdgeId, tolerance: &Tolerance) -> Result<(), BlendError> {
    match craft3d_topo::stranded(body, tolerance).first() {
        Some((face, _)) => Err(refuse(edge, Some(*face), Reason::Reaches)),
        None => Ok(()),
    }
}

/// No loop of a face next to the blend face `blend` (the faces beside its
/// edge, the third faces at its ends) lies in what the blend took: the
/// section between its two borders and the original edge `original`. A
/// point is in it when its nearest point on the blend's surface lies
/// inside the sections (`v` strictly between the borders, `u` inside the
/// surface's domain), it is on the side of the surface that was removed
/// (outside at a convex edge) or filled (inside at a concave one), and it
/// is no further from that nearest point than the section's diameter: the
/// largest side of the triangle of the two borders' points there and the
/// edge's nearest point (the section lies within that triangle's hull with
/// the arc, whatever the angle between the faces; the chord alone does
/// not bound it at a sharp edge). Points of every loop that shares no
/// edge and no vertex with the blend face are looked at, spread over the
/// whole loop: vertices and middles of its edges. A point near the blend
/// that cannot be projected onto its surface cannot be shown clear, and
/// the blend is refused, never passed. This holds for faces of any
/// surface, as [`no_stranded_loop`] does only on planes so far. Refused as
/// reaching that face.
fn no_loop_behind(
    body: &Body,
    blend: FaceId,
    convex: bool,
    original: &Curve3,
    edge: EdgeId,
    tolerance: &Tolerance,
) -> Result<(), BlendError> {
    // `v` and `u` this close to the ends of their ranges are on a border:
    // relative to the parameter range, scale-free.
    const EDGE_V: f64 = 1e-6;
    // Points looked at per loop, spread over it.
    const MOST_POINTS: usize = 64;
    let tol = tolerance.linear;
    let face = body.face(blend).ok_or_else(lost)?;
    let Surface::Nurbs(surface) = &face.surface else {
        return Ok(());
    };
    let mut own_edges = std::collections::BTreeSet::new();
    let mut own_vertices = std::collections::BTreeSet::new();
    for l in &face.loops {
        for coedge in &body.loop_(*l).ok_or_else(lost)?.coedges {
            own_edges.insert(coedge.edge);
            if let Some(data) = body.edge(coedge.edge) {
                own_vertices.insert(data.start);
                own_vertices.insert(data.end);
            }
        }
    }
    // What the blend took lies within the hull of its surface's control
    // net and the original edge's points at its sections (each section is
    // within the triangle of its two border points and the edge's point,
    // with its arc): the box of those, grown by ten tolerances.
    let mut low = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut high = -low;
    let mut grow = |p: Vec3| {
        low = Vec3::new(low.x.min(p.x), low.y.min(p.y), low.z.min(p.z));
        high = Vec3::new(high.x.max(p.x), high.y.max(p.y), high.z.max(p.z));
    };
    for p in surface.control_points() {
        grow(*p);
    }
    let ((u0, u1), _) = surface.domain();
    for k in 0..=32 {
        let u = u0 + (u1 - u0) * f64::from(k) / 32.0;
        let middle = surface.eval(u, 0.5);
        if let Ok(t) = original.project(middle) {
            grow(original.eval(t));
        }
    }
    let slack = Vec3::new(10.0 * tol, 10.0 * tol, 10.0 * tol);
    let (low, high) = (low - slack, high + slack);
    let in_box = |p: Vec3| {
        p.x >= low.x
            && p.x <= high.x
            && p.y >= low.y
            && p.y <= high.y
            && p.z >= low.z
            && p.z <= high.z
    };
    let whole = Surface::Nurbs(surface.clone());
    for (index, other) in body.faces.iter().enumerate() {
        let id = FaceId(u32::try_from(index).map_err(|_| lost())?);
        if id == blend {
            continue;
        }
        let rings: Vec<&Loop> = other.loops.iter().filter_map(|l| body.loop_(*l)).collect();
        let beside = rings
            .iter()
            .any(|r| r.coedges.iter().any(|c| own_edges.contains(&c.edge)));
        if !beside {
            continue;
        }
        for ring in rings {
            let touches = ring.coedges.iter().any(|c| {
                own_edges.contains(&c.edge)
                    || body.edge(c.edge).is_some_and(|d| {
                        own_vertices.contains(&d.start) || own_vertices.contains(&d.end)
                    })
            });
            if touches {
                continue;
            }
            // Two points per coedge, every `stride`-th coedge: spread
            // over the whole loop.
            let stride = ring.coedges.len().div_ceil(MOST_POINTS / 2).max(1);
            let mut points = Vec::new();
            for coedge in ring.coedges.iter().step_by(stride) {
                let data = body.edge(coedge.edge).ok_or_else(lost)?;
                points.push(body.vertex(data.start).ok_or_else(lost)?.point);
                points.push(data.curve.eval(0.5 * (data.range.0 + data.range.1)));
            }
            for p in points.into_iter().filter(|p| in_box(*p)) {
                let Ok((u, v)) = whole.project(p) else {
                    return Err(refuse(edge, Some(id), Reason::Reaches));
                };
                let span = u1 - u0;
                if !(v > EDGE_V
                    && v < 1.0 - EDGE_V
                    && u > u0 + EDGE_V * span
                    && u < u1 - EDGE_V * span)
                {
                    continue;
                }
                let (q, du, dv) = surface.derivatives(u, v);
                let Some(n) = du.cross(dv).normalized() else {
                    return Err(refuse(edge, Some(id), Reason::Reaches));
                };
                let n = if face.reversed { -n } else { n };
                let (b0, b1) = (surface.eval(u, 0.0), surface.eval(u, 1.0));
                let Ok(t) = original.project(q) else {
                    return Err(refuse(edge, Some(id), Reason::Reaches));
                };
                let e = original.eval(t);
                let diameter = b0.distance(b1).max(b0.distance(e)).max(b1.distance(e));
                if p.distance(q) > diameter {
                    continue;
                }
                let side = (p - q).dot(n);
                if (convex && side > tol) || (!convex && side < -tol) {
                    return Err(refuse(edge, Some(id), Reason::Reaches));
                }
            }
        }
    }
    Ok(())
}

/// [`no_loop_behind`] for every blend face `made` of a chain or of meets,
/// each against its own edge as it was in `before`.
fn behind_all(
    before: &Body,
    out: &Body,
    made: &[(FaceId, usize)],
    items: &[Item],
    edge: EdgeId,
    tolerance: &Tolerance,
) -> Result<(), BlendError> {
    for (face, index) in made {
        let item = items.get(*index).ok_or_else(lost)?;
        let original = &before.edge(item.request.edge).ok_or_else(lost)?.curve;
        no_loop_behind(out, *face, item.convex, original, edge, tolerance)?;
    }
    Ok(())
}

/// Of the entities flagged `used`, per one left the index it had, and per
/// old index its new one (`u32::MAX` for one dropped).
fn renumbered(used: &[bool]) -> (Vec<usize>, Vec<u32>) {
    let was: Vec<usize> = (0..used.len())
        .filter(|i| used.get(*i).copied().unwrap_or(false))
        .collect();
    let mut now = vec![u32::MAX; used.len()];
    for (index, &old) in was.iter().enumerate() {
        if let Some(slot) = now.get_mut(old) {
            *slot = u32::try_from(index).unwrap_or(u32::MAX);
        }
    }
    (was, now)
}

/// The new index of `old` in `now` (see [`renumbered`]).
fn new_index(now: &[u32], old: u32) -> u32 {
    now.get(old as usize).copied().unwrap_or(u32::MAX)
}

/// Drops the edges no loop uses and the vertices no edge has (what a
/// blend took whole, see [`cut_back`]), keeping the order of the rest;
/// per edge and per vertex left, the index it had.
fn compact(body: &mut Body) -> (Vec<usize>, Vec<usize>) {
    let mut used_edge = vec![false; body.edges.len()];
    for ring in &body.loops {
        for coedge in &ring.coedges {
            if let Some(flag) = used_edge.get_mut(coedge.edge.0 as usize) {
                *flag = true;
            }
        }
    }
    let (edge_was, edge_now) = renumbered(&used_edge);
    let mut used_vertex = vec![false; body.vertices.len()];
    for &i in &edge_was {
        if let Some(edge) = body.edges.get(i) {
            for v in [edge.start, edge.end] {
                if let Some(flag) = used_vertex.get_mut(v.0 as usize) {
                    *flag = true;
                }
            }
        }
    }
    let (vertex_was, vertex_now) = renumbered(&used_vertex);
    if edge_was.len() == body.edges.len() && vertex_was.len() == body.vertices.len() {
        return (edge_was, vertex_was);
    }
    body.edges = edge_was
        .iter()
        .filter_map(|&i| body.edges.get(i).cloned())
        .map(|mut edge| {
            edge.start = VertexId(new_index(&vertex_now, edge.start.0));
            edge.end = VertexId(new_index(&vertex_now, edge.end.0));
            edge
        })
        .collect();
    body.vertices = vertex_was
        .iter()
        .filter_map(|&i| body.vertices.get(i).cloned())
        .collect();
    for ring in &mut body.loops {
        for coedge in &mut ring.coedges {
            coedge.edge = EdgeId(new_index(&edge_now, coedge.edge.0));
        }
    }
    (edge_was, vertex_was)
}

/// Drops the faces no shell has (a face a blend took whole, see
/// [`cross`]) and the loops no face has, keeping the order of the rest;
/// per face left, the index it had.
fn compact_faces(body: &mut Body) -> Vec<usize> {
    let mut kept = vec![false; body.faces.len()];
    for shell in &body.shells {
        for face in &shell.faces {
            if let Some(flag) = kept.get_mut(face.0 as usize) {
                *flag = true;
            }
        }
    }
    let (face_was, face_now) = renumbered(&kept);
    if face_was.len() == body.faces.len() {
        return face_was;
    }
    body.faces = face_was
        .iter()
        .filter_map(|&i| body.faces.get(i).cloned())
        .collect();
    for shell in &mut body.shells {
        for face in &mut shell.faces {
            *face = FaceId(new_index(&face_now, face.0));
        }
    }
    // The loops the faces left have, in their order.
    let mut used = vec![false; body.loops.len()];
    for face in &body.faces {
        for l in &face.loops {
            if let Some(flag) = used.get_mut(l.0 as usize) {
                *flag = true;
            }
        }
    }
    let (loop_was, loop_now) = renumbered(&used);
    body.loops = loop_was
        .iter()
        .filter_map(|&i| body.loops.get(i).cloned())
        .collect();
    for face in &mut body.faces {
        for l in &mut face.loops {
            *l = LoopId(new_index(&loop_now, l.0));
        }
    }
    face_was
}

/// One edge to blend, read from the body: its request, its two faces
/// (the first one first), the directions into them and whether it is
/// convex.
#[derive(Clone, Copy, Debug)]
struct Item {
    request: Request,
    faces: [FaceId; 2],
    into: [Vec3; 2],
    convex: bool,
}

/// True when `plan` of [`super`] refused `reason` for a kind of edge
/// this module may build.
pub(super) fn takes(reason: Reason) -> bool {
    matches!(
        reason,
        Reason::KindLine
            | Reason::KindCircle
            | Reason::KindEllipse
            | Reason::KindSpline
            | Reason::KindLaw
    )
}

/// Blends `requests` of `body`, none of whose edges the closed forms
/// cover, one after the other in place.
pub(super) fn blend(
    body: &Body,
    requests: &[Request],
    tolerance: &Tolerance,
) -> Result<Blended, BlendError> {
    if body.kind != BodyKind::Solid {
        return Err(BlendError::Refused {
            edge: requests.first().map(|r| r.edge),
            face: None,
            reason: Reason::NotSolid,
        });
    }
    let uses = super::edge_uses(body);
    let mut items = Vec::with_capacity(requests.len());
    for request in requests {
        let (faces, into, convex) = super::oriented(body, &uses, request)?;
        items.push(Item {
            request: *request,
            faces,
            into,
            convex,
        });
    }
    // A fillet whose section runs to nothing at a place inside its edge
    // (the faces tangent there, or the edge turning from convex to
    // concave) is not a face there: refused with the place, before
    // anything is built ([`super::along`]).
    for item in &items {
        // A radius that is not one is the construction's to refuse.
        let radius = match item.request.size {
            Size::Radius(radius) => Some(radius),
            Size::Law(law) => Some(law.largest()),
            Size::Chamfer(_) => None,
        };
        if let Some(radius) = radius
            && radius > 0.0
            && let Some(pinch) = super::along::pinched(
                body,
                &uses,
                item.request.edge,
                item.convex,
                tolerance.linear,
            )
        {
            return Err(BlendError::Pinched {
                edge: item.request.edge,
                pinch,
            });
        }
    }
    // A chamfer by a distance and an angle that asks, somewhere along its
    // edge, for more than its faces leave of half a turn there: refused
    // before anything is built ([`angle_fits`]).
    for item in &items {
        angle_fits(body, item)?;
    }
    // Every chamfer and fillet held to keeping clear of the faces beside
    // its edge in the planes across it looked at (`shown`). What it refuses
    // is said after what the construction itself refuses (a chamfer that
    // cannot end at an apex, a fold over a cap, a border that runs off its
    // face), which says more.
    let mut unclear = None;
    for item in &items {
        if let Err(error) = shown::shown_wrong(body, item, tolerance) {
            unclear.get_or_insert(error);
        }
    }
    match (
        blend_items(body, &uses, &items, requests, tolerance),
        unclear,
    ) {
        (Ok(made), None) => Ok(made),
        (
            Ok(_)
            | Err(BlendError::Refused {
                reason: Reason::Through | Reason::ThroughBeyond,
                ..
            }),
            Some(error),
        ) => Err(error),
        (Err(error), _) => Err(error),
    }
}

/// [`stretch::cancel_stretches`] between two chains of one blend: of what
/// the chains built so far (`built`) used up exactly in `out`, all but
/// the stretches a chain still to build stands on ([`stretch::Hold`]).
fn settle(
    out: &mut Body,
    body: &Body,
    chains: &[chain::Chain],
    meets: &[chain::Meet],
    built: &[bool],
    tolerance: &Tolerance,
) -> std::collections::BTreeSet<EdgeId> {
    let mut hold = stretch::Hold::default();
    for (chain, done) in chains.iter().zip(built) {
        if *done {
            continue;
        }
        for piece in &chain.pieces {
            hold.edges.insert(piece.edge);
            if let Some(data) = out.edge(piece.edge) {
                hold.vertices.extend([data.start, data.end]);
            }
        }
        for joint in &chain.joints {
            hold.vertices.insert(joint.vertex);
            if let Some(switch) = joint.switch {
                hold.edges.insert(switch.smooth);
            }
        }
        for meet in chain.meets.iter().flatten().filter_map(|m| meets.get(*m)) {
            hold.vertices.insert(meet.vertex);
            hold.edges.insert(meet.third);
        }
    }
    stretch::cancel_stretches(out, body, &hold, tolerance)
}

/// What the construction in place answers when the body it built fails
/// the check with `defects` (`face_was`: per face of that body, the index
/// it had before the faces were renumbered).
///
/// - The body given fails the check itself: the kernel's error, of the
///   body given (until 2026-12-01 said of the blend).
/// - Every defect is a face the body had whose loops no longer bound a
///   region or are no simple closed curves, and the first of them is a
///   face beside a requested edge or one with a vertex in which a
///   requested edge ends: the blend cut that face (the edges it lays on a
///   face the body had are its borders, the cuts at the ends of an edge,
///   the edges that go on to them and, where two fillets meet in a
///   vertex, the cut of the longer arm on the face beyond, `chain::meet`),
///   the face bounded a region before, and does not with the blend's
///   edges in its loops: they cross its other edges, lie outside them or
///   run along them. The blend takes more of that face than there is:
///   refused as its border running off a face beside the edge
///   ([`Reason::FreeRunsOver`]) or as reaching past an edge of a face at
///   an end of the edge ([`Reason::FreeTooLarge`]), with the face and
///   that edge; `fit` reads both as no room. Until 2026-12-01 handed on
///   as the kernel's error, *"a blend along a freeform edge produced an
///   invalid body"*.
/// - Anything else (another defect, a face no requested edge is beside
///   or ends on) is the construction's own fault, and stays the kernel's
///   error.
fn unsound(
    body: &Body,
    items: &[Item],
    face_was: &[usize],
    mut defects: Vec<craft3d_topo::Defect>,
    tolerance: &Tolerance,
) -> BlendError {
    let mut given = craft3d_topo::check_remembered(body, tolerance);
    if !given.is_empty() {
        given.truncate(crate::MAX_REPORTED);
        return BlendError::Kernel(KernelError::InvalidBody {
            operation: super::BODY_GIVEN,
            defects: given,
        });
    }
    // The face of the body given whose loops a defect is of.
    let cut = |defect: &craft3d_topo::Defect| -> Option<FaceId> {
        let face = match defect {
            craft3d_topo::Defect::LoopNotSimple { face, .. }
            | craft3d_topo::Defect::LoopsBoundNoRegion { face, .. } => *face,
            _ => return None,
        };
        let was = face_was.get(face.0 as usize).copied()?;
        (was < body.faces.len()).then_some(FaceId(u32::try_from(was).ok()?))
    };
    let faces: Option<Vec<FaceId>> = defects.iter().map(cut).collect();
    if let Some(face) = faces.as_ref().and_then(|faces| faces.first().copied()) {
        // Beside a requested edge: its border. Else at an end of one: the
        // edge that ends in a vertex of the face. Beside a ring, whose
        // borders the blend's own proofs hold clear of the face's other
        // edges, of themselves and inside the face (`borders_on_faces`,
        // `stays_on`), the check's rule is not shown to hold, not the
        // border to run over (a ball cut by a plane, a hole through it,
        // the rim chamfered 2.25 along the plane, at scale 1e-3: the rule
        // compared areas of 7.549e-5 and 7.654e-5 from polygons through
        // the two loops, where they enclose 8.384e-5 and 7.854e-5; the
        // review's second round).
        if let Some(item) = items.iter().find(|item| item.faces.contains(&face)) {
            let ring = body
                .edge(item.request.edge)
                .is_some_and(|data| data.start == data.end);
            let reason = if ring {
                Reason::FreeCheckNotShown
            } else {
                Reason::FreeRunsOver
            };
            return refuse(item.request.edge, Some(face), reason);
        }
        let ends_on = |item: &&Item| {
            body.edge(item.request.edge).is_some_and(|data| {
                body.face(face).is_some_and(|f| {
                    f.loops
                        .iter()
                        .filter_map(|l| body.loop_(*l))
                        .flat_map(|l| &l.coedges)
                        .filter_map(|c| body.edge(c.edge))
                        .any(|e| {
                            [e.start, e.end]
                                .iter()
                                .any(|v| *v == data.start || *v == data.end)
                        })
                })
            })
        };
        if let Some(item) = items.iter().find(ends_on) {
            return refuse(item.request.edge, Some(face), Reason::FreeTooLarge);
        }
    }
    defects.truncate(crate::MAX_REPORTED);
    BlendError::Kernel(KernelError::InvalidBody {
        operation: "a blend along a freeform edge",
        defects,
    })
}

/// `error`, the refusal of the edge of `piece` built on its own, said as
/// what it is where it is the refusal of an end that is not a corner of
/// three faces ([`Reason::FreeEnd`] without a face, [`end_at`]'s) though
/// both ends of the edge are such corners in `body`, the body given, and
/// an earlier chain of this blend has been built (`built`): the earlier
/// blend has taken the corner ([`Reason::FreeCornerTaken`]).
fn corner_taken(
    body: &Body,
    piece: &chain::Piece,
    built: &[bool],
    error: BlendError,
) -> BlendError {
    let BlendError::Refused {
        edge: Some(edge),
        face: None,
        reason: Reason::FreeEnd,
    } = error
    else {
        return error;
    };
    let given = || -> Option<()> {
        let data = body.edge(piece.edge)?;
        end_at(body, piece.edge, piece.faces, data.start, BEND).ok()?;
        end_at(body, piece.edge, piece.faces, data.end, BEND).ok()?;
        Some(())
    };
    if built.iter().any(|done| *done) && edge == piece.edge && given().is_some() {
        refuse(edge, None, Reason::FreeCornerTaken)
    } else {
        refuse(edge, None, Reason::FreeEnd)
    }
}

/// Per piece of `chain` (by the index of its request), the exact surface
/// of its blend face: the section at the piece's middle, against its own
/// two faces, swept by the motion that carries its edge and those faces
/// into themselves ([`exact::motion`]: along a straight piece, about the
/// axis of an arc). Refused where a piece has no such motion, or a radius
/// that varies: within [`turning`] a chain with an arc in it is built
/// with exact faces or not at all.
fn swept_pieces(
    body: &Body,
    chain: &chain::Chain,
    items: &[Item],
    tolerance: &Tolerance,
) -> Result<Vec<(usize, Surface)>, BlendError> {
    let tol = tolerance.linear;
    let mut found = Vec::with_capacity(chain.pieces.len());
    for piece in &chain.pieces {
        let edge = piece.edge;
        let unsolvable = || refuse(edge, None, Reason::FreeSurface);
        let Item {
            request,
            faces: [first, second],
            into,
            convex,
        } = *items.get(piece.item).ok_or_else(lost)?;
        let shape = match request.size {
            Size::Radius(radius) => Shape::Ball { radius, convex },
            Size::Law(_) => return Err(refuse(edge, None, Reason::LawAlone)),
            Size::Chamfer(ChamferSize::Distances { first, second }) => Shape::Cut {
                distances: [first, second],
            },
            Size::Chamfer(ChamferSize::DistanceAngle { distance, angle }) => {
                Shape::angled(edge, distance, angle, into, convex)?
            }
        };
        let data = body.edge(edge).ok_or_else(lost)?;
        let solver = Solver {
            spine: Spine {
                curve: &data.curve,
                range: data.range,
                closed: false,
                joints: [None, None],
                turn: 0.0,
            },
            sides: [Side::of(body, first)?, Side::of(body, second)?],
            shape,
            scale: scale_of(data, shape.size(), tol),
            moved: None,
            settle: 0.0,
            law: None,
        };
        let seed = first_section(&solver, 0.5, into, edge, ([first, second], body), tolerance)?;
        let motion = exact::motion(&solver.spine, solver.sides, true).ok_or_else(unsolvable)?;
        let surface = exact::swept(motion, &seed, shape).ok_or_else(unsolvable)?;
        found.push((piece.item, surface));
    }
    Ok(found)
}

/// Refused where a piece of `chain` is a fillet whose radius varies along
/// its edge: such a fillet is built along an edge on its own.
fn alone(chain: &chain::Chain, items: &[Item]) -> Result<(), BlendError> {
    for piece in &chain.pieces {
        let item = items.get(piece.item).ok_or_else(lost)?;
        if matches!(item.request.size, Size::Law(_)) {
            return Err(refuse(piece.edge, None, Reason::LawAlone));
        }
    }
    Ok(())
}

/// [`blend`] of the requests worked out as `items`, built.
fn blend_items(
    body: &Body,
    uses: &[Vec<craft3d_topo::EdgeUse>],
    items: &[Item],
    requests: &[Request],
    tolerance: &Tolerance,
) -> Result<Blended, BlendError> {
    // A fillet whose radius varies is built along an edge on its own: no
    // other requested edge ends in one of its vertices.
    for (index, item) in items.iter().enumerate() {
        if !matches!(item.request.size, Size::Law(_)) {
            continue;
        }
        let ends = |i: &Item| body.edge(i.request.edge).map(|e| [e.start, e.end]);
        let Some(mine) = ends(item) else { continue };
        let touched = items.iter().enumerate().any(|(other, i)| {
            other != index && ends(i).is_some_and(|theirs| theirs.iter().any(|v| mine.contains(v)))
        });
        if touched {
            return Err(refuse(item.request.edge, None, Reason::LawAlone));
        }
    }
    // Edges that go on into each other are blended as one chain; no
    // other two may share a vertex.
    let (chains, meets) = chain::group(body, uses, items, tolerance)?;
    let mut out = body.clone();
    let mut blends = Vec::with_capacity(requests.len());
    let mut with_meets = Vec::new();
    // The edges kept where a stretch or a whole face was used up: between
    // other faces now.
    let mut merged = std::collections::BTreeSet::new();
    let mut built = vec![false; chains.len()];
    for (index, found) in chains.iter().enumerate() {
        if found.meets.iter().any(Option::is_some) {
            with_meets.push(index);
            continue;
        }
        let first = found.pieces.first().map_or(EdgeId(u32::MAX), |p| p.edge);
        if !matches!(
            (found.pieces.as_slice(), found.joints.as_slice()),
            ([_], [])
        ) {
            alone(found, items)?;
        }
        if let ([piece], []) = (found.pieces.as_slice(), found.joints.as_slice()) {
            // Held to `no_loop_behind` inside, on its fitted surface.
            let face = blend_one(&mut out, found, items, tolerance)
                .map_err(|error| corner_taken(body, piece, &built, error))?;
            blends.push((face, piece.item));
        } else {
            // Within `turning`, a chain with an arc in it (the pieces of
            // one rim through the vertex of a seam; a rim that goes on in
            // a straight edge) is built where every piece is the section
            // moved, and each piece's face is then that exact face.
            let arcs = turns()
                && found.pieces.iter().any(|piece| {
                    body.edge(piece.edge)
                        .is_some_and(|e| matches!(e.curve, Curve3::Circle(_)))
                });
            let swept = if arcs {
                swept_pieces(body, found, items, tolerance)?
            } else {
                Vec::new()
            };
            let made = chain::build(&mut out, found, items, tolerance)?;
            behind_all(body, &out, &made, items, first, tolerance)?;
            for (face, item) in &made {
                let surface = swept
                    .iter()
                    .find(|(of, _)| of == item)
                    .map(|(_, surface)| surface.clone());
                if let Some(surface) = surface {
                    exact::make_exact(&mut out, *face, surface, true, tolerance)?;
                }
            }
            blends.extend(made);
        }
        // A stretch of a face this chain used up exactly goes out of the
        // face's loop before the next chain is built, so that it is built
        // on a body whose faces are bounded by their loops (its corner on
        // what is left of an edge, not on a second vertex in the place of
        // one the stretch ends in); but a stretch a chain still to build
        // stands on, which is left for the end.
        if let Some(flag) = built.get_mut(index) {
            *flag = true;
        }
        merged.extend(settle(&mut out, body, &chains, &meets, &built, tolerance));
        no_stranded_loop(&out, first, tolerance)?;
    }
    if !with_meets.is_empty() {
        for index in &with_meets {
            let chain = chains.get(*index).ok_or_else(lost)?;
            for piece in &chain.pieces {
                turned_alone(body, piece.edge)?;
            }
            alone(chain, items)?;
        }
        let made = chain::build_meets(&mut out, &chains, &with_meets, &meets, items, tolerance)?;
        let first = with_meets
            .first()
            .and_then(|c| chains.get(*c))
            .and_then(|c| c.pieces.first())
            .map_or(EdgeId(u32::MAX), |p| p.edge);
        behind_all(body, &out, &made, items, first, tolerance)?;
        blends.extend(made);
        no_stranded_loop(&out, first, tolerance)?;
    }
    let mut seen = std::collections::BTreeSet::new();
    for request in requests {
        if let Some(data) = body.edge(request.edge) {
            // (At an end where the fillet closes in a point, in the
            // edge's vertex or short of it, nothing is cut: the vertex
            // stays what it was.)
            let stays = |end: usize| match request.size {
                Size::Law(law) => law
                    .fades
                    .get(end)
                    .copied()
                    .flatten()
                    .is_some_and(|fade| fade.is_tip()),
                _ => false,
            };
            if !stays(0) {
                seen.insert(data.start);
            }
            if !stays(1) {
                seen.insert(data.end);
            }
        }
    }
    // A stretch of a face the blends used up exactly (a border come to
    // lie on another edge of its face from a vertex they share) goes out
    // of the face's loop, and the faces across it share one edge there; a
    // face used up whole goes, and the edges on its two sides become one.
    merged.extend(stretch::cancel_stretches(
        &mut out,
        body,
        &stretch::Hold::default(),
        tolerance,
    ));
    merged.extend(used_up::drop_used_up(&mut out, body, tolerance));
    let (edge_was, vertex_was) = compact(&mut out);
    let face_was = compact_faces(&mut out);
    let defects = craft3d_topo::check_remembered(&out, tolerance);
    if !defects.is_empty() {
        return Err(unsound(body, items, &face_was, defects, tolerance));
    }
    // Where everything came from.
    let mut faces: Vec<Face> = (0..body.faces.len())
        .map(|i| Face::Kept(vec![FaceId(u32::try_from(i).unwrap_or(u32::MAX))]))
        .collect();
    let made_faces = face_was.iter().copied().max().map_or(0, |m| m + 1);
    faces.resize(made_faces.max(faces.len()), Face::Kept(Vec::new()));
    for (face, index) in &blends {
        if let Some(slot) = faces.get_mut(face.0 as usize) {
            *slot = Face::Blend(vec![*index]);
        }
    }
    // A face a border carried across a smooth edge took whole, or the
    // blends used up, is gone.
    let faces: Vec<Face> = face_was
        .iter()
        .map(|&i| faces.get(i).cloned().unwrap_or(Face::Kept(Vec::new())))
        .collect();
    let replaced: std::collections::BTreeSet<EdgeId> = requests.iter().map(|r| r.edge).collect();
    let edges = edge_was
        .iter()
        .map(|&i| {
            let id = EdgeId(u32::try_from(i).unwrap_or(u32::MAX));
            (i < body.edges.len() && !replaced.contains(&id) && !merged.contains(&id)).then_some(id)
        })
        .collect();
    let vertices = vertex_was
        .iter()
        .map(|&i| {
            let id = VertexId(u32::try_from(i).unwrap_or(u32::MAX));
            (i < body.vertices.len() && !seen.contains(&id)).then_some(id)
        })
        .collect();
    Ok(Blended {
        body: out,
        faces,
        edges,
        vertices,
    })
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
    use super::*;
    use craft3d_geom::{Line, Plane};
    use craft3d_math::Frame;

    /// A march whose step along the edge does not divide the way from the
    /// middle to an end (a step of 0.037: from 0.5 the last section inside
    /// is at 0.981, the next plane at 1.018) and that loses its blend on
    /// that step may have lost it just inside the end: that is not said to
    /// be past the end until the sections are followed to the end itself
    /// (`LostWhere::Across`). Only a step from the end or past it is lost
    /// past it, at either end.
    #[test]
    fn a_step_across_the_end_is_not_lost_past_it_by_itself() {
        let step = 0.037;
        let from = (0..100)
            .map(|i| 0.5 + step * f64::from(i))
            .take_while(|s| *s < 1.0)
            .last()
            .unwrap();
        assert!(from < 1.0 - 1e-3 && from + step > 1.0 + 1e-3, "{from}");
        assert_eq!(lost_where(from, from + step), LostWhere::Across(1.0));
        assert_eq!(lost_where(1.0 - step, 1.0 - step - step), LostWhere::Within);
        assert_eq!(lost_where(1.0, 1.0 + step), LostWhere::PastEnd);
        assert_eq!(lost_where(1.0 + step, 1.0 + 2.0 * step), LostWhere::PastEnd);
        assert_eq!(lost_where(1.0 - 1e-12, 1.0 + step), LostWhere::PastEnd);
        let back = 1.0 - from;
        assert_eq!(lost_where(back, back - step), LostWhere::Across(0.0));
        assert_eq!(lost_where(0.0, -step), LostWhere::PastEnd);
        assert_eq!(lost_where(0.5, 0.5 + step), LostWhere::Within);
    }

    /// A blend past the end of its edge that never leaves the third face
    /// (here a plane it never reaches, as an edge running along the face
    /// would be): with no limit on how far it may go, the march stops at
    /// the most samples the face can take, instead of going on for ever.
    #[test]
    fn a_march_that_never_leaves_the_third_face_stops_at_the_sample_cap() {
        let top = Surface::Plane(Plane::new(Frame::WORLD));
        let side = Surface::Plane(Plane::new(
            Frame::new(Vec3::ZERO, Vec3::new(0.0, -1.0, 0.0), Vec3::X).unwrap(),
        ));
        let away = Surface::Plane(Plane::new(
            Frame::new(
                Vec3::new(0.0, -1.0, 0.0),
                Vec3::new(0.0, -1.0, 0.0),
                Vec3::X,
            )
            .unwrap(),
        ));
        let line = Curve3::Line(Line::new(Vec3::ZERO, Vec3::X).unwrap());
        let solver = Solver {
            spine: Spine {
                curve: &line,
                range: (0.0, 1.0),
                closed: false,
                joints: [None, None],
                turn: 0.0,
            },
            sides: [Side::on(&top, false), Side::on(&side, false)],
            shape: Shape::Ball {
                radius: 0.1,
                convex: true,
            },
            scale: 1.0,
            moved: None,
            settle: 0.0,
            law: None,
        };
        let seed = Section {
            feet: [Vec3::new(0.5, 0.1, 0.0), Vec3::new(0.5, 0.0, -0.1)],
            params: [
                top.project(Vec3::new(0.5, 0.1, 0.0)).unwrap(),
                side.project(Vec3::new(0.5, 0.0, -0.1)).unwrap(),
            ],
            centre: Some(Vec3::new(0.5, 0.1, -0.1)),
            pole: None,
        };
        let seed = solver.section(0.5, &seed).expect("the seed ball");
        let steps = Steps {
            inside: 0.01,
            outside: 0.01,
            most_out: f64::INFINITY,
            doubling: None,
        };
        let third = Side::on(&away, false);
        let stopped = march_out(&solver, (0.5, seed), 1.0, third, steps, 1e-6);
        assert!(matches!(stopped, Err(Stop::TooFar)));
    }

    /// A wall across a flat blend face, waving along it with nodes at
    /// every sixteenth of the face's width: where the cut is first fitted
    /// (eight steps) and at the middles between, the wall is where a
    /// straight cut would be; between them it is `amplitude` off it.
    fn waving_wall(amplitude: f64, k: f64) -> (NurbsSurface, Surface) {
        let flat = NurbsSurface::new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            2,
            2,
            vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(0.0, k, 0.0),
                Vec3::new(k, 0.0, 0.0),
                Vec3::new(k, k, 0.0),
            ],
            vec![1.0; 4],
        )
        .unwrap();
        // x = k / 2 + amplitude sin(16 π y / k), interpolated at every
        // 1/128 of y; straight up and down in z.
        let params: Vec<f64> = (0..=128).map(|i| f64::from(i) / 128.0).collect();
        let values: Vec<Vec<f64>> = params
            .iter()
            .map(|a| {
                let x = 0.5 * k + amplitude * k * (16.0 * std::f64::consts::PI * a).psin();
                vec![x, a * k]
            })
            .collect();
        let (knots, rows) = interpolate(&params, 3, &values).unwrap();
        let mut ctrl = Vec::new();
        for r in &rows {
            for z in [-0.5 * k, 0.5 * k] {
                ctrl.push(Vec3::new(r[0], r[1], z));
            }
        }
        let count = rows.len();
        let wall = NurbsSurface::new(
            3,
            1,
            knots,
            vec![0.0, 0.0, 1.0, 1.0],
            count,
            2,
            ctrl,
            vec![1.0; 2 * count],
        )
        .unwrap();
        (flat, Surface::Nurbs(wall))
    }

    /// The cut where a blend face crosses the third face is fitted to
    /// points found exactly and held to a quarter of the tolerance at the
    /// middles between them; a third face that waves between those
    /// middles (here a wall a hundred quarter-tolerances off the straight
    /// line through them) is now followed, the cut proven on it.
    #[test]
    fn a_cut_curve_that_would_leave_the_third_face_between_its_middles_is_refined() {
        for k in [1e-3, 1.0, 1e3] {
            let limit = 0.25e-6 * k;
            let (flat, wall) = waving_wall(1e-4, k);
            let third = Side::on(&wall, false);
            let (curve, _) = cut_curve(&flat, third, 0.1, 0.9, limit, k).expect("a cut");
            let start = wall.project(curve.eval(0.0)).unwrap();
            let mut hint = start;
            for i in 0..=2000 {
                let t = f64::from(i) / 2000.0;
                let p = curve.eval(t);
                hint = wall.project_from(p, hint).unwrap();
                let d = wall.eval(hint.0, hint.1).distance(p);
                assert!(d <= limit, "{k}: {d:e} off the wall at {t}");
            }
            // And proven so.
            let bound = SurfaceBound::new(&wall).unwrap();
            let curve = CurveBound::nurbs(&curve);
            assert!(
                bound
                    .curve_within(&curve, (0.0, 1.0), start, &[], limit, 1 << 16)
                    .is_ok()
            );
        }
    }

    /// A flat face with a border that bows down towards another edge of
    /// it, its nearest point `gap` from it between the samples a polyline
    /// of the border would take.
    fn bowed_border(gap: f64, k: f64) -> Body {
        let params: Vec<f64> = (0..=40).map(|i| f64::from(i) / 40.0).collect();
        let points: Vec<Vec3> = params
            .iter()
            .map(|t| Vec3::new(t * k, (gap + 4e-2 * (t - 0.507).ppowi(2)) * k, 0.0))
            .collect();
        let bow = curve_through(&params, &points).unwrap();
        let line = Line::new(Vec3::new(-0.2 * k, 0.0, 0.0), Vec3::X).unwrap();
        let mut body = Body::new(BodyKind::Sheet);
        for p in [
            *points.first().unwrap(),
            *points.last().unwrap(),
            Vec3::new(-0.2 * k, 0.0, 0.0),
            Vec3::new(1.2 * k, 0.0, 0.0),
        ] {
            body.vertices.push(Vertex { point: p });
        }
        body.edges.push(Edge {
            curve: Curve3::Nurbs(bow),
            range: (0.0, 1.0),
            start: VertexId(0),
            end: VertexId(1),
        });
        body.edges.push(Edge {
            curve: Curve3::Line(line),
            range: (0.0, 1.4 * k),
            start: VertexId(2),
            end: VertexId(3),
        });
        body.loops.push(Loop {
            coedges: vec![
                Coedge {
                    edge: EdgeId(0),
                    reversed: false,
                },
                Coedge {
                    edge: EdgeId(1),
                    reversed: true,
                },
            ],
        });
        body.faces.push(craft3d_topo::Face {
            surface: Surface::Plane(Plane::new(Frame::WORLD)),
            reversed: false,
            loops: vec![LoopId(0)],
        });
        body
    }

    /// A border is held apart from the face's other edges by proof: one
    /// that comes within ten tolerances of another edge between the
    /// samples is refused, one that keeps twenty away is not.
    #[test]
    fn a_border_that_comes_near_another_edge_between_samples_is_refused() {
        for k in [1e-3, 1.0, 1e3] {
            let tolerance = Tolerance::new(1e-6 * k, 1e-9).unwrap();
            for (gap, refused) in [(5e-6, true), (9e-6, true), (2e-5, false)] {
                let body = bowed_border(gap, k);
                let found = stays_on(&body, EdgeId(0), EdgeId(0), FaceId(0), &tolerance);
                assert_eq!(found.is_err(), refused, "{k} {gap}");
            }
        }
    }

    /// The new edge from a vertex to a corner is fitted through points
    /// where two faces meet and held to them at the middles; where the
    /// faces meet in a curve that waves between those middles (a flat face
    /// and a wall waving with nodes at every eighth) it is now refined
    /// until it is proven on both.
    #[test]
    fn a_new_edge_that_would_leave_its_faces_between_its_middles_is_refined() {
        for k in [1e-3, 1.0, 1e3] {
            let tol = 1e-6 * k;
            let params: Vec<f64> = (0..=128).map(|i| f64::from(i) / 128.0).collect();
            let values: Vec<Vec<f64>> = params
                .iter()
                .map(|a| {
                    let x = 0.5 * k + 1e-4 * k * (8.0 * std::f64::consts::PI * a).psin();
                    vec![x, a * k]
                })
                .collect();
            let (knots, rows) = interpolate(&params, 3, &values).unwrap();
            let mut ctrl = Vec::new();
            for r in &rows {
                for z in [-0.5 * k, 0.5 * k] {
                    ctrl.push(Vec3::new(r[0], r[1], z));
                }
            }
            let count = rows.len();
            let wall = NurbsSurface::new(
                3,
                1,
                knots,
                vec![0.0, 0.0, 1.0, 1.0],
                count,
                2,
                ctrl,
                vec![1.0; 2 * count],
            )
            .unwrap();
            let mut body = Body::new(BodyKind::Sheet);
            for surface in [
                Surface::Plane(Plane::new(Frame::WORLD)),
                Surface::Nurbs(wall),
            ] {
                body.faces.push(craft3d_topo::Face {
                    surface,
                    reversed: false,
                    loops: Vec::new(),
                });
            }
            let (from, to) = (Vec3::new(0.5 * k, 0.0, 0.0), Vec3::new(0.5 * k, k, 0.0));
            let (curve, range) =
                going_on(&body, from, to, [FaceId(0), FaceId(1)], tol).expect("an edge");
            let wall = &body.faces[1].surface;
            let mut hint = (0.0, 0.5);
            for i in 0..=2000 {
                let t = range.0 + (range.1 - range.0) * f64::from(i) / 2000.0;
                let p = curve.eval(t);
                hint = wall.project_from(p, hint).unwrap();
                let d = wall.eval(hint.0, hint.1).distance(p);
                assert!(d <= 0.25 * tol, "{k}: {d:e} off the wall at {t}");
                assert!(p.z.abs() <= 0.25 * tol);
            }
        }
    }

    /// A fillet face is held against the exact sections at the middles
    /// between its samples; along a wall with bumps between those middles
    /// (flat at every sixteenth, where the samples and middles are), its
    /// border would leave the wall between them (seen: 1.2 times the
    /// limit). It is now proven on the wall, refined until it is.
    #[test]
    fn a_fillet_border_that_would_leave_its_face_between_the_middles_is_refined() {
        let top = Surface::Plane(Plane::new(Frame::WORLD));
        // Cubic pieces a thirty-second wide, flat at both ends: from 0 up
        // to 1e-4 and back down, so the wall is at y = 0, square to y, at
        // every sixteenth.
        let pieces = 32;
        let mut knots = vec![0.0; 4];
        let mut ys = vec![0.0];
        for k in 0..pieces {
            let (from, to) = if k % 2 == 0 { (0.0, 1e-4) } else { (1e-4, 0.0) };
            ys.extend([from, to, to]);
            let end = f64::from(k + 1) / f64::from(pieces);
            knots.extend(if k + 1 == pieces {
                vec![end; 4]
            } else {
                vec![end; 3]
            });
        }
        let count = ys.len();
        let mut ctrl = Vec::new();
        for (i, y) in ys.iter().enumerate() {
            let x = i as f64 / (count - 1) as f64;
            for z in [-1.0, 0.5] {
                ctrl.push(Vec3::new(x, *y, z));
            }
        }
        let wall = Surface::Nurbs(
            NurbsSurface::new(
                3,
                1,
                knots,
                vec![0.0, 0.0, 1.0, 1.0],
                count,
                2,
                ctrl,
                vec![1.0; 2 * count],
            )
            .unwrap(),
        );
        let line = Curve3::Line(Line::new(Vec3::ZERO, Vec3::X).unwrap());
        let solver = Solver {
            spine: Spine {
                curve: &line,
                range: (0.0, 1.0),
                closed: false,
                joints: [None, None],
                turn: 0.0,
            },
            sides: [Side::on(&top, false), Side::on(&wall, false)],
            shape: Shape::Ball {
                radius: 0.1,
                convex: true,
            },
            scale: 1.0,
            moved: None,
            settle: 0.0,
            law: None,
        };
        let seed = Section {
            feet: [Vec3::new(0.5, 0.1, 0.0), Vec3::new(0.5, 0.0, -0.1)],
            params: [
                top.project(Vec3::new(0.5, 0.1, 0.0)).unwrap(),
                wall.project(Vec3::new(0.5, 0.0, -0.1)).unwrap(),
            ],
            centre: Some(Vec3::new(0.5, 0.1, -0.1)),
            pole: None,
        };
        let seed = solver.section(0.5, &seed).expect("the seed ball");
        let mut samples: Vec<f64> = (0..=8).map(|i| f64::from(i) / 8.0).collect();
        let mut sections: Vec<Section> = samples
            .iter()
            .map(|s| solver.follow(0.5, &seed, *s, FOLLOW_DEPTH).expect("a ball"))
            .collect();
        let limit = 0.25e-6;
        let surface = refine(&solver, &mut samples, &mut sections, limit, 1e-3, false)
            .expect("a fillet face");
        let on_wall = border(&surface, true).unwrap();
        // The wall as the blend sees it: continued past its domain.
        let side = solver.sides[1];
        let mut hint = wall.project(on_wall.eval(0.0)).unwrap();
        for i in 0..=4000 {
            let s = f64::from(i) / 4000.0;
            let p = on_wall.eval(s);
            let (uv, foot) = side.foot(p, hint).unwrap();
            hint = uv;
            let d = foot.distance(p);
            assert!(d <= limit, "{d:e} off the wall at {s}");
        }
    }

    /// A walk on a surface is kept on its own parameters (`Side::wrapped`):
    /// a torus's parameter more than a turn out by whole turns (the same
    /// point), one less far out as it is; a spline that closes on itself
    /// along u taken round its seam, one that does not continued past its
    /// end, and a parameter inside the domain as it is.
    #[test]
    fn a_walk_is_kept_on_its_surface_s_own_parameters() {
        use craft3d_geom::Torus;
        use std::f64::consts::TAU;
        let torus = Surface::Torus(Torus::new(Frame::WORLD, 7.5, 5.0).unwrap());
        let side = Side::on(&torus, false);
        let (u, v) = side.wrapped((-44.0, 6.5));
        assert!((0.0..TAU).contains(&u), "{u}");
        assert_eq!(v, 6.5);
        assert!(torus.eval(u, v).distance(torus.eval(-44.0, 6.5)) <= 1e-12);
        assert_eq!(side.wrapped((7.0, -1.0)), (7.0, -1.0));
        // A square tube, closed or open along u, one span across.
        let tube = |closed: bool| {
            let corners = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)];
            let mut ctrl = Vec::new();
            for i in 0..5 {
                let (x, y) = if i < 4 || closed {
                    corners[i % 4]
                } else {
                    (0.5, -0.5)
                };
                ctrl.push(Vec3::new(x, y, 0.0));
                ctrl.push(Vec3::new(x, y, 1.0));
            }
            let knots_u = vec![0.0, 0.0, 0.25, 0.5, 0.75, 1.0, 1.0];
            let knots_v = vec![0.0, 0.0, 1.0, 1.0];
            Surface::Nurbs(
                NurbsSurface::new(1, 1, knots_u, knots_v, 5, 2, ctrl, vec![1.0; 10]).unwrap(),
            )
        };
        let closed = tube(true);
        let side = Side::on(&closed, false);
        assert_eq!(side.closes, [true, false]);
        let (u, v) = side.wrapped((1.1, 1.5));
        assert!((u - 0.1).abs() <= 1e-15 && v == 1.5, "{u} {v}");
        assert_eq!(side.wrapped((0.3, 0.5)), (0.3, 0.5));
        let open = tube(false);
        let side = Side::on(&open, false);
        assert_eq!(side.closes, [false, false]);
        assert_eq!(side.wrapped((1.1, 0.5)), (1.1, 0.5));
    }

    /// A creeping pass halves, with each step over its bound, the whole run
    /// of steps beside it over half their bound, on both sides and round a
    /// closed face, and no further than a step within half its bound.
    #[test]
    fn a_creeping_pass_halves_the_run_beside_a_step_over() {
        let open = [0.3, 0.6, 0.9, 1.2, 0.8, 0.7, 0.4, 0.6];
        assert_eq!(
            creep_runs(&open, false),
            [false, true, true, true, true, true, false, false]
        );
        assert_eq!(
            creep_runs(&[0.6, 0.3, 1.2, 0.2, 0.9], true),
            [false, false, true, false, false]
        );
        assert_eq!(
            creep_runs(&[0.6, 0.7, 1.5, 0.2, 0.9], true),
            [true, true, true, false, true]
        );
        // Not a number is over its bound, and so is a run of nothing else.
        assert_eq!(creep_runs(&[f64::NAN, 0.9], true), [true, true]);
    }

    /// A closed border that crosses itself is seen to (a figure of eight,
    /// its crossing in the middle, away from where its ends meet), and one
    /// that does not is proven clear (an oval: its own neighbour all along,
    /// never taken for crossing, the gap at each piece's ends), at three
    /// scales and turned, and each as long as 30 to 5 000 tolerances.
    #[test]
    fn a_border_that_crosses_itself_is_seen_and_one_that_does_not_is_clear() {
        let knots = |n: usize| {
            let inner = n - 4;
            let mut k = vec![0.0; 4];
            k.extend((1..=inner).map(|i| i as f64 / (inner + 1) as f64));
            k.extend([1.0; 4]);
            k
        };
        let turn = Frame::new(
            Vec3::new(0.3, -0.2, 0.7),
            Vec3::new(1.0, 2.0, 2.0),
            Vec3::new(2.0, -1.0, 0.0),
        )
        .unwrap();
        // Crossing at about (-0.5, 0), at a quarter and three quarters of
        // the way round (a polyline of 2000 points of it crosses there).
        let eight = [
            (3.0, 0.0),
            (3.0, 3.0),
            (-3.0, -3.0),
            (-3.0, 3.0),
            (3.0, -3.0),
            (3.0, 0.0),
        ];
        let oval = [
            (3.0, 0.0),
            (3.0, 2.0),
            (-3.0, 2.0),
            (-3.0, -2.0),
            (3.0, -2.0),
            (3.0, 0.0),
        ];
        for k in [1e-3, 1.0, 1e3] {
            for frame in [Frame::WORLD, turn] {
                let tol = 1e-6 * k;
                let curve = |points: &[(f64, f64)]| {
                    let poles = points
                        .iter()
                        .map(|(x, y)| frame.point(x * k, y * k, 0.0))
                        .collect::<Vec<_>>();
                    NurbsCurve::polynomial(3, knots(poles.len()), poles).unwrap()
                };
                assert!(
                    matches!(clear_of_itself(&curve(&eight), tol), Apart::No { .. }),
                    "{k}"
                );
                assert_eq!(clear_of_itself(&curve(&oval), tol), Apart::Yes, "{k}");
                // Short borders: as long as 30, 100, 1 000 and 5 000
                // tolerances (the review's third round: every ring border
                // under 1 280 tolerances had been taken for crossing).
                for n in [30.0, 100.0, 1000.0, 5000.0] {
                    let length = |c: &NurbsCurve| {
                        let (a, b) = c.domain();
                        (1..=4096)
                            .map(|i| {
                                let t = |j: i32| a + (b - a) * f64::from(j) / 4096.0;
                                c.eval(t(i)).distance(c.eval(t(i - 1)))
                            })
                            .sum::<f64>()
                    };
                    let (e, o) = (curve(&eight), curve(&oval));
                    assert!(
                        matches!(clear_of_itself(&e, length(&e) / n), Apart::No { .. }),
                        "{k}, {n} tolerances"
                    );
                    assert_eq!(
                        clear_of_itself(&o, length(&o) / n),
                        Apart::Yes,
                        "{k}, {n} tolerances"
                    );
                }
            }
        }
    }
}
