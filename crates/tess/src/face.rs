//! One face to triangles, in the parameter space of its surface.
//!
//! 1. **Boundary.** The points of the face's loops (the edge points, see
//!    `edge.rs`) are projected onto the surface and followed around each
//!    loop, keeping the parameters continuous across the seam of a
//!    surface that closes on itself: a point's parameter is the one
//!    nearest its predecessor's, never the raw projection, which may come
//!    back as 0 or as a rounding error below a whole period. The analytic
//!    surfaces say how they close; for a spline surface it is read from
//!    its control net ([`Closure`]).
//! 2. **Region.** The loops become closed chains of segments in the
//!    parameter plane. A loop that winds once around the axis is cut open
//!    along a *seam*, a line from it to the loop on the other side (or to
//!    the end of the surface: a pole or an apex); both sides of the cut
//!    get the same 3D points. Where the other loops leave no room for a
//!    straight seam (holes on every longitude, in rows that overlap), the
//!    seam is made of straight pieces from loop to loop: it enters a hole
//!    at one vertex and goes on from another, and the hole's two
//!    stretches between them become part of the two sides of the cut
//!    ([`Routes`]). Where the parametrisation is singular (a
//!    pole, an apex, a collapsed edge of a patch) a whole stretch of the
//!    parameter boundary is one 3D point; its vertices all carry that
//!    point, and triangles between two of them are dropped at the end.
//!    This follows `craft3d_topo`'s mass properties, which treat winding
//!    loops, poles and apexes the same way.
//! 3. **Triangulation.** A constrained Delaunay triangulation of the
//!    chains (`cdt.rs`), in parameters scaled by the size of the surface's
//!    derivatives so that distances resemble those in space.
//!    Before that, the face says which chords of its edges it cannot do
//!    with (`Boundary::chords_to_refine`): those that cross another part
//!    of the boundary, and those the parameters distort. `body.rs` has
//!    them cut in two and comes back with the new points.
//! 4. **Refinement.** Curved faces are seeded with a grid of interior
//!    points sized from the surface's curvature (for a spline surface
//!    from proven bounds on its second derivatives over the face's part
//!    of it, part by part, [`spline_parts`], and for a part narrower than
//!    the grid's cells how far its first derivative travels across it,
//!    [`spline_grid`]; the grid is held to as many cells as a square grid
//!    of `max_segments` a side, [`grid_within`]), and then every triangle is
//!    measured: the surface point at the mean parameters of each free
//!    edge and of the triangle must be within the chordal tolerance of the
//!    edge's midpoint and the triangle's centroid, and the triangle must
//!    face the way the surface does. A triangle that fails gets a point on
//!    its worst edge or at its centroid, until none fails. Boundary edges
//!    are never split: their chords were sized against their own curves.
//!
//! The 3D position of a boundary vertex is always the edge point itself.

use crate::cdt::{Cdt, CdtError, FIRST_VERTEX, Interior, P2, orient};
use crate::edge::arc_segments;
use crate::edge::{ACROSS_MARGIN, Across};
use crate::{TessError, TessParams};
use craft3d_geom::closure::clamped;
use craft3d_geom::{Curve3, GeomError, Surface};
use craft3d_math::Portable;
use craft3d_math::Vec3;
use craft3d_topo::{Body, Face};
use std::f64::consts::FRAC_PI_2;

/// Surface parameters, in the order this face works in (see [`Param`]).
type Uv = [f64; 2];

/// A chord of an edge's polyline: the edge, and the number of the chord
/// counted from the edge's start.
pub(crate) type Chord = (u32, u32);

/// What a face adds to the mesh: its own vertices and triangles over them.
#[derive(Clone, Debug, Default)]
pub(crate) struct FaceMesh {
    pub positions: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub triangles: Vec<[u32; 3]>,
    /// Where the triangles end: every side of a triangle that lies on the
    /// boundary of the face's region (an edge's chord, a piece of a seam),
    /// from its first point to its second as the triangle, facing
    /// outward, runs. `body.rs` holds this against the edges of the face
    /// (`closes_along_edges`).
    pub border: Vec<(Vec3, Vec3)>,
    /// The sides of triangles that join two points of the boundary across
    /// the face, each once. Two faces may have the same one (see
    /// `body.rs`, `shared_rungs`).
    pub rungs: Vec<(Vec3, Vec3)>,
}

fn fail<T>(face: usize, reason: impl Into<String>) -> Result<T, TessError> {
    Err(TessError::Face {
        face,
        reason: reason.into(),
    })
}

fn unsupported<T>(face: usize, what: impl Into<String>) -> Result<T, TessError> {
    Err(TessError::Unsupported {
        face,
        what: what.into(),
    })
}

/// A surface with its two parameters possibly swapped, so that a loop
/// that winds around the tube of a torus can be handled as one that winds
/// around its axis. Parameter 0 is called `a`, parameter 1 `b`.
#[derive(Clone, Copy)]
struct Param<'a> {
    surface: &'a Surface,
    swapped: bool,
    closure: Closure,
}

/// How a surface closes on itself, in its own `(u, v)`.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Closure {
    /// The period of each parameter that has one.
    periods: [Option<f64>; 2],
    /// For a parameter with a period that the surface is defined on over
    /// one period only (a spline surface): that range. Parameters beyond
    /// it are brought back into it before the surface is evaluated; the
    /// analytic kinds are evaluated wherever they are asked.
    wrap: [Option<(f64, f64)>; 2],
}

/// The part of a spline surface's parameter range below which the extent
/// of a face's boundary is rounding of the projection (see
/// [`face_boundary`]).
const NO_REGION: f64 = 1e-9;

/// How slowly, against where it moves fastest along the loop, a spline
/// surface may move with a parameter at a boundary point for the
/// parameter found there by the search to be taken as it is (see
/// [`build_ring`]).
const NEAR_POLE: f64 = 1e-3;

/// How near, as a part of the size of the control net, two rows of control
/// points must be to count as the same row.
const SAME_ROW: f64 = 1e-9;

/// Whether a net of `count_u` rows of `count_v` control points (row-major)
/// ends, along u and along v, on the row it starts with: the same points,
/// to [`SAME_ROW`] of the net's size, and weights in one proportion, so
/// that the two rows are the same curve. A net all of whose rows are that
/// one row closes nothing: the surface is a curve there.
fn net_closes(count_u: usize, count_v: usize, ctrl: &[Vec3], weights: Option<&[f64]>) -> [bool; 2] {
    if count_u < 2 || count_v < 2 || count_u.checked_mul(count_v) != Some(ctrl.len()) {
        return [false, false];
    }
    let far = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let (mut low, mut high) = (far, -far);
    for p in ctrl {
        (low, high) = (low.min(*p), high.max(*p));
    }
    let near = SAME_ROW * low.distance(high);
    if !(near.is_finite() && near > 0.0) {
        return [false, false];
    }
    let at = |i: usize, j: usize| ctrl.get(i * count_v + j).copied();
    let weight = |i: usize, j: usize| match weights {
        Some(weights) => weights.get(i * count_v + j).copied(),
        None => Some(1.0),
    };
    // Along `rows` rows of `across` points each, with `get(row, k)`.
    let closes = |rows: usize, across: usize, get: &dyn Fn(usize, usize) -> Option<(Vec3, f64)>| {
        let Some(((_, first), (_, last))) = get(0, 0).zip(get(rows - 1, 0)) else {
            return false;
        };
        let mut moves = false;
        for k in 0..across {
            let (Some((p, w)), Some((q, x))) = (get(0, k), get(rows - 1, k)) else {
                return false;
            };
            // `w / first == x / last`, without dividing.
            if exceeds(p.distance(q), near)
                || exceeds((w * last - x * first).abs(), SAME_ROW * (w * last).abs())
            {
                return false;
            }
            for row in 1..rows - 1 {
                moves |= get(row, k).is_some_and(|(r, _)| r.distance(p) > near);
            }
        }
        moves
    };
    [
        closes(count_u, count_v, &|i, j| at(i, j).zip(weight(i, j))),
        closes(count_v, count_u, &|j, i| at(i, j).zip(weight(i, j))),
    ]
}

impl Closure {
    /// The analytic kinds say how they close (`Surface::period_u`). A
    /// spline surface does not: `craft3d-geom` knows no period for it. It
    /// closes in a direction when its control net ends there on the row
    /// it starts with ([`net_closes`]) and its knots are clamped; its
    /// period is then the width of its domain. (A surface that closes
    /// without that, on knots that are not clamped, is not recognised: a
    /// face across its seam is refused, see `mesh_face`.)
    fn of(surface: &Surface) -> Self {
        let ((u0, u1), (v0, v1)) = surface.domain();
        let closes = match surface {
            Surface::Bezier(patch) => net_closes(
                patch.degree_u() + 1,
                patch.degree_v() + 1,
                patch.control_points(),
                None,
            ),
            Surface::Nurbs(s) => {
                let (count_u, count_v) = s.counts();
                let (degree_u, degree_v) = s.degrees();
                let [u, v] = net_closes(count_u, count_v, s.control_points(), Some(s.weights()));
                [
                    u && clamped(s.knots_u(), degree_u),
                    v && clamped(s.knots_v(), degree_v),
                ]
            }
            _ => {
                return Self {
                    periods: [surface.period_u(), surface.period_v()],
                    wrap: [None, None],
                };
            }
        };
        let [closes_u, closes_v] = closes;
        let range = |closes: bool, low: f64, high: f64| {
            (closes && low.is_finite() && high.is_finite() && high > low).then_some((low, high))
        };
        let wrap = [range(closes_u, u0, u1), range(closes_v, v0, v1)];
        Self {
            periods: wrap.map(|range| range.map(|(low, high)| high - low)),
            wrap,
        }
    }
}

/// `x` brought into `range` by whole periods; as it is when it lies in the
/// range already, either end included.
fn wrapped(x: f64, range: Option<(f64, f64)>) -> f64 {
    match range {
        Some((low, high)) if !(x >= low && x <= high) => {
            let back = low + (x - low).rem_euclid(high - low);
            if back.is_finite() { back } else { x }
        }
        _ => x,
    }
}

impl Param<'_> {
    /// `p` in the surface's own order.
    fn raw(&self, p: Uv) -> (f64, f64) {
        let [a, b] = p;
        if self.swapped { (b, a) } else { (a, b) }
    }

    /// Where the surface is evaluated for `p`: [`Param::raw`], brought
    /// back into the domain of a spline surface that closes on itself.
    fn at(&self, p: Uv) -> (f64, f64) {
        let (u, v) = self.raw(p);
        let [wrap_u, wrap_v] = self.closure.wrap;
        (wrapped(u, wrap_u), wrapped(v, wrap_v))
    }

    fn order<T>(&self, u: T, v: T) -> [T; 2] {
        if self.swapped { [v, u] } else { [u, v] }
    }

    fn eval(&self, p: Uv) -> Vec3 {
        let (u, v) = self.at(p);
        self.surface.eval(u, v)
    }

    /// `(point, ∂/∂a, ∂/∂b)`.
    fn derivatives(&self, p: Uv) -> (Vec3, [Vec3; 2]) {
        let (u, v) = self.at(p);
        let (point, du, dv) = self.surface.derivatives(u, v);
        (point, self.order(du, dv))
    }

    /// The parameters of the surface point nearest `point`, which is a
    /// point of an edge of the face and so lies on the surface.
    fn project(&self, point: Vec3) -> Result<Uv, GeomError> {
        let (u, v) = self.surface.project(point)?;
        Ok(self.order(u, v))
    }

    fn periods(&self) -> [Option<f64>; 2] {
        let [u, v] = self.closure.periods;
        self.order(u, v)
    }

    fn domain(&self) -> [(f64, f64); 2] {
        let (u, v) = self.surface.domain();
        self.order(u, v)
    }

    /// The surface's own unit normal `∂u × ∂v`, whatever the order.
    fn normal(&self, p: Uv) -> Option<Vec3> {
        let (u, v) = self.at(p);
        self.surface.normal(u, v)
    }

    /// The normal a vertex of the mesh at `p` is shaded with: the
    /// surface's own, except at a pole of a spline surface (`poles`, found
    /// once per face), where `∂u × ∂v` has no length and its direction is
    /// rounding. There it is the limit normal along the meridian that
    /// leaves the pole at `p`'s parameter along the border: the axis
    /// where the surface closes up smoothly (a revolved profile that meets
    /// the axis at right angles), the normal of that ruling at a cone-like
    /// point.
    fn vertex_normal(&self, p: Uv, poles: &[craft3d_geom::pole::Pole]) -> Option<Vec3> {
        let (u, v) = self.at(p);
        if let Some(pole) = poles.iter().find(|pole| pole.holds(self.surface, u, v)) {
            let along = if pole.across_v() { u } else { v };
            return pole.normal_along(self.surface, along);
        }
        self.surface.normal(u, v)
    }

    /// `∂a × ∂b` points along the surface normal times this.
    fn handedness(&self) -> f64 {
        if self.swapped { -1.0 } else { 1.0 }
    }

    fn is_plane(&self) -> bool {
        matches!(self.surface, Surface::Plane(_))
    }

    fn is_freeform(&self) -> bool {
        matches!(self.surface, Surface::Bezier(_) | Surface::Nurbs(_))
    }
}

/// A boundary vertex of the region.
#[derive(Clone, Copy, Debug)]
struct Bv {
    uv: Uv,
    pos: Vec3,
    /// The parameter that means nothing here: this vertex is on a pole,
    /// an apex or a collapsed edge, where changing it does not move the
    /// point.
    free: Option<usize>,
    /// The chord of an edge that runs from this vertex to the next of its
    /// loop. (Of two vertices on a pole both name the chord that leaves
    /// the second; the stretch between them is told apart later.)
    chord: Option<Chord>,
}

/// One loop in parameter space. Vertex `i` is joined to `i + 1`, and the
/// last to the first moved by `winding` periods.
struct Ring {
    verts: Vec<Bv>,
    winding: [i32; 2],
}

/// `x > 0`; false for NaN.
fn positive(x: f64) -> bool {
    x > 0.0
}

/// Not `a ≤ b`: `a` is larger, or one of them is NaN. Limits are tested
/// with this, so that a NaN is over every limit.
fn exceeds(a: f64, b: f64) -> bool {
    !matches!(
        a.partial_cmp(&b),
        Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
    )
}

fn get2<T: Copy>(a: [T; 2], k: usize) -> T {
    let [x, y] = a;
    if k == 0 { x } else { y }
}

fn set2<T>(a: &mut [T; 2], k: usize, value: T) {
    let [x, y] = a;
    if k == 0 {
        *x = value;
    } else {
        *y = value;
    }
}

fn tuple(p: Uv) -> P2 {
    let [a, b] = p;
    (a, b)
}

/// `value` moved by whole periods to be as near `to` as it can.
fn nearest(value: f64, to: f64, period: Option<f64>) -> f64 {
    match period {
        Some(p) if p.is_finite() && p > 0.0 => {
            let turns = ((to - value) / p).round();
            if turns.is_finite() {
                value + turns * p
            } else {
                value
            }
        }
        _ => value,
    }
}

fn shifted(uv: Uv, turns: [i32; 2], periods: [Option<f64>; 2]) -> Uv {
    let [a, b] = uv;
    let [ta, tb] = turns;
    let [pa, pb] = periods;
    [
        a + f64::from(ta) * pa.unwrap_or(0.0),
        b + f64::from(tb) * pb.unwrap_or(0.0),
    ]
}

/// The points around one loop, in loop order, without repeating the point
/// where it closes; each with the chord that runs from it to the next.
pub(crate) fn loop_points(
    body: &Body,
    edges: &[Vec<Vec3>],
    face: &Face,
    index: usize,
) -> Result<Vec<Vec<(Vec3, Chord)>>, TessError> {
    let mut loops = Vec::with_capacity(face.loops.len());
    for (number, loop_id) in face.loops.iter().enumerate() {
        let loop_ = body.loop_(*loop_id).ok_or_else(|| {
            TessError::InvalidBody(format!("face {index} uses a loop that does not exist"))
        })?;
        let mut points = Vec::new();
        let mut ends = Vec::with_capacity(loop_.coedges.len());
        for coedge in &loop_.coedges {
            let (Some(edge), Some(pair)) =
                (edges.get(coedge.edge.0 as usize), body.coedge_ends(*coedge))
            else {
                return Err(TessError::InvalidBody(format!(
                    "face {index} uses edge {}, which does not exist",
                    coedge.edge.0
                )));
            };
            ends.push(pair);
            // Each coedge contributes all its points but the last, which is
            // the first of the next coedge.
            let count = edge.len().saturating_sub(1);
            let chord = |k: usize| (coedge.edge.0, u32::try_from(k).unwrap_or(u32::MAX));
            if coedge.reversed {
                // Backwards, point `count − j` is followed by the chord
                // that ends there.
                let backwards = edge.iter().rev().take(count).enumerate();
                points.extend(backwards.map(|(j, p)| (*p, chord(count - 1 - j))));
            } else {
                let forwards = edge.iter().take(count).enumerate();
                points.extend(forwards.map(|(j, p)| (*p, chord(j))));
            }
        }
        let closed = ends
            .iter()
            .zip(ends.iter().cycle().skip(1))
            .all(|(this, next)| this.1 == next.0);
        if !closed || points.is_empty() {
            return fail(
                index,
                format!("its loop {number} is not a closed chain of edges"),
            );
        }
        loops.push(points);
    }
    Ok(loops)
}

/// A pole of a spline surface at a corner of its parameters: a border
/// across `a` and a border across `b` that are both the one point. The
/// meridians leave it from both borders, along the L that the two make in
/// the parameters; a boundary that comes into the pole goes along the L
/// from the meridian of the point before to that of the point after
/// ([`CornerPole::foot`]), round the corner if they are on different
/// borders.
#[derive(Clone, Copy, Debug)]
struct CornerPole {
    /// The corner, in the face's order of parameters.
    corner: Uv,
    /// The range of each parameter, signed so that it runs from the corner
    /// into the domain.
    span: [f64; 2],
    /// The two poles.
    poles: [craft3d_geom::pole::Pole; 2],
    /// Points this near the pole are the pole: a billionth of the size of
    /// the surface.
    near: f64,
}

impl CornerPole {
    fn of(param: &Param) -> Option<CornerPole> {
        let found = craft3d_geom::pole::poles(param.surface);
        let [x, y] = found.as_slice() else {
            return None;
        };
        if x.across_v() == y.across_v() {
            return None;
        }
        let ((u0, u1), (v0, v1)) = param.surface.domain();
        let (mut cu, mut cv, mut su, mut sv) = (u0, v0, u1 - u0, v1 - v0);
        for pole in [x, y] {
            match pole.border {
                craft3d_geom::pole::Border::UEnd => (cu, su) = (u1, u0 - u1),
                craft3d_geom::pole::Border::VEnd => (cv, sv) = (v1, v0 - v1),
                _ => {}
            }
        }
        if ![cu, cv, su, sv].iter().all(|x| x.is_finite()) || su == 0.0 || sv == 0.0 {
            return None;
        }
        let size = [(u0, v0), (u0, v1), (u1, v0), (u1, v1)]
            .iter()
            .map(|&(u, v)| param.surface.eval(u, v).distance(x.point))
            .fold(0.0, f64::max);
        Some(CornerPole {
            corner: param.order(cu, cv),
            span: param.order(su, sv),
            poles: [*x, *y],
            near: 1e-9 * size,
        })
    }

    /// The shares of the range from the corner.
    fn shares(&self, uv: Uv) -> [f64; 2] {
        let [a, b] = uv;
        let [ca, cb] = self.corner;
        let [sa, sb] = self.span;
        [(a - ca) / sa, (b - cb) / sb]
    }

    /// Whether the point at `pos`, projected to `uv`, is the pole: `uv`
    /// on the L, or `pos` the pole's point (to rounding: the projection of
    /// the pole may come back a little off the L).
    fn holds(&self, uv: Uv, pos: Vec3) -> bool {
        let [x, y] = self.shares(uv);
        !exceeds(x.abs(), 1e-9)
            || !exceeds(y.abs(), 1e-9)
            || self
                .poles
                .iter()
                .any(|p| !exceeds(p.point.distance(pos), self.near))
    }

    /// Where the meridian through `uv` leaves the L, and the parameter
    /// that is free there. Next to a border of the pole the surface is `P
    /// + s t R(s, t)` with `s` and `t` the shares from the corner, and near
    /// `t = 0` the line of constant `s` leaves the pole in the direction
    /// `R(s, 0)`: it is the meridian of the place `(s, 0)` of the L. So
    /// the foot is `uv` with its smaller share dropped, as at a pole on one
    /// border the free parameter is kept (`build_ring`).
    fn foot(&self, uv: Uv) -> (Uv, usize) {
        let [x, y] = self.shares(uv);
        let [a, b] = uv;
        let [ca, cb] = self.corner;
        if x.abs() <= y.abs() {
            ([ca, b], 1)
        } else {
            ([a, cb], 0)
        }
    }
}

/// How far from a spline surface, as a part of the size of its loop, a
/// point of the loop may be found by the search over the whole surface
/// for the point found to be taken as its foot without a second look (see
/// [`follow_along_the_loop`]).
const FOUND_ON: f64 = 1e-9;

/// How far apart the points of a loop are at most from its first: the
/// size [`FOUND_ON`] is a part of.
fn loop_size(points: &[(Vec3, Chord)]) -> f64 {
    let mut size = 0.0_f64;
    if let Some(&(first, _)) = points.first() {
        for &(p, _) in points {
            size = size.max(p.distance(first));
        }
    }
    size
}

/// The rounding of the numbers of a spline surface: 16 units in the last
/// place of the size of its control net, across it and as far as it lies
/// from the origin (`craft3d_geom::pole::BorderFeet::rounding`; the search
/// for a foot takes a point within about this of the surface for one on
/// it). Nothing for the analytic kinds, whose loops are not walked.
fn net_rounding(surface: &Surface) -> f64 {
    let points: &[Vec3] = match surface {
        Surface::Bezier(patch) => patch.control_points(),
        Surface::Nurbs(spline) => spline.control_points(),
        _ => return 0.0,
    };
    let across = craft3d_math::Bbox3::from_points(points.iter().copied()).diagonal();
    let far = points.iter().map(|p| p.length()).fold(0.0, f64::max);
    let size = across.max(far);
    if size.is_finite() {
        16.0 * f64::EPSILON * size
    } else {
        0.0
    }
}

/// Whether a point of a loop of `size` was found on the surface, its
/// foot `off` from it: within [`FOUND_ON`] of the loop's size, or within
/// the rounding of the numbers where that is more (`rounding`, the
/// surface's [`net_rounding`], and 16 units in the last place of the
/// point's own coordinates): a loop small against its surface or far from
/// the origin is found to rounding, not to a billionth of its size. Or
/// within `loose`, how far the body lets the point's edge lie off its
/// faces (a loose edge's own tolerance, [`loose_by`]): on the surface as
/// far as the body says. (A distance that is not a number is not within.)
fn found_on(off: f64, point: Vec3, size: f64, rounding: f64, loose: f64) -> bool {
    off <= FOUND_ON * size || off <= rounding + 16.0 * f64::EPSILON * point.length() || off <= loose
}

/// Whether the search found every point of a loop on the surface
/// ([`found_on`]), the surface's point `at` its foot, `loose` per point
/// (none given: none).
fn all_found_on(
    points: &[(Vec3, Chord)],
    at: &[(Vec3, [Vec3; 2])],
    rounding: f64,
    loose: &[f64],
) -> bool {
    let size = loop_size(points);
    points
        .iter()
        .zip(at)
        .enumerate()
        .all(|(i, (&(point, _), &(foot, _)))| {
            let loose = loose.get(i).copied().unwrap_or(0.0);
            found_on(foot.distance(point), point, size, rounding, loose)
        })
}

/// How far each point of a loop may lie off the face's surface by the
/// body's own word: the tolerance of its edge, or of a vertex of that
/// edge where that is larger, on a loose body (`craft3d_topo::Tolerances`;
/// a body read from a STEP or FreeCAD file); nothing on an exact edge.
fn loose_by(body: &Body, points: &[(Vec3, Chord)]) -> Vec<f64> {
    if body.tolerances.is_empty() {
        return Vec::new();
    }
    points
        .iter()
        .map(|&(_, (edge, _))| {
            let id = craft3d_topo::EdgeId(edge);
            let own = body.edge_tolerance(id).unwrap_or(0.0);
            let ends = body.edge(id).map_or(0.0, |e| {
                let at = |v| body.vertex_tolerance(v).unwrap_or(0.0);
                at(e.start).max(at(e.end))
            });
            own.max(ends)
        })
        .collect()
}

/// The points of a loop on a spline surface that the search over the
/// whole surface (`Surface::project`) did not find on the surface, found
/// again by walking from the point before along the loop.
///
/// A point of a face's boundary lies on the face's surface, and the search
/// finds its foot from the samples of a grid nearer to it than their
/// neighbours. Where the surface folds more finely than that grid, a
/// point may lie nearer to samples of another sheet of the surface than
/// to any of its own, and the search then settles there: on a band
/// between two spirals of many turns, extruded, whose sides wind round
/// five times and more within the sixteen samples across them, a turn
/// away; on the blade of a ship's propeller, whose nose turns some 100°
/// within 1.5 mm near the tip, across the nose, a millimetre from a point
/// of the edge along it (2026-12-01). Neighbours along the loop are near
/// each other on the surface, so a walk downhill from where the point
/// before landed (`Surface::project_from`) ends on the point's own sheet.
/// Its foot is taken when it is less than half as far as the search's
/// and within `tolerance` of the point (the chordal tolerance: a foot
/// further off is another dip of the distance, not the point's place, and
/// the search's stays, so the face fails as before rather than give a
/// wrong mesh). The walk starts after the point found nearest, and each
/// point walks from the one before it as found at last.
///
/// So a foot is replaced only where the search's was not the point's
/// nearest place on the surface by a factor of two: a point the search
/// found on the surface ([`found_on`]: within [`FOUND_ON`] of the loop's
/// size, or the rounding of the numbers), or one of an edge that lies off
/// the surface (a loose edge) whose foot the search found, keeps it, bit
/// for bit. Gives how the points that the
/// search did not find on the surface were placed ([`Placing`]).
fn follow_along_the_loop(
    param: &Param,
    points: &[(Vec3, Chord)],
    raw: &mut [Uv],
    tolerance: f64,
    loose: &[f64],
) -> Placing {
    let mut placing = Placing::default();
    let n = raw.len().min(points.len());
    let size = loop_size(points);
    let off = |uv: Uv, point: Vec3| param.eval(uv).distance(point);
    let mut away: Vec<f64> = raw
        .iter()
        .zip(points)
        .map(|(&uv, &(point, _))| off(uv, point))
        .collect();
    let rounding = net_rounding(param.surface);
    let on = |i: usize, d: f64, point: Vec3| {
        found_on(
            d,
            point,
            size,
            rounding,
            loose.get(i).copied().unwrap_or(0.0),
        )
    };
    if away
        .iter()
        .zip(points)
        .enumerate()
        .all(|(i, (&d, &(point, _)))| on(i, d, point))
        || !(size > 0.0 && size.is_finite())
    {
        return placing;
    }
    let Some(nearest) = (0..n).min_by(|&i, &j| {
        let (di, dj) = (away.get(i), away.get(j));
        di.zip(dj)
            .map_or(std::cmp::Ordering::Equal, |(x, y)| x.total_cmp(y))
            .then(i.cmp(&j))
    }) else {
        return placing;
    };
    // (The point found nearest is not walked: it starts the walk.)
    if away
        .get(nearest)
        .zip(points.get(nearest))
        .is_some_and(|(&d, &(point, _))| !on(nearest, d, point))
    {
        placing.searched += 1;
    }
    for step in 1..n {
        let i = (nearest + step) % n;
        let from = (i + n - 1) % n;
        let (Some(&found), Some(&start), Some(&(point, _))) =
            (away.get(i), raw.get(from), points.get(i))
        else {
            continue;
        };
        if on(i, found, point) {
            continue;
        }
        let walked = param
            .surface
            .project_from(point, param.raw(start))
            .map(|(u, v)| param.order(u, v))
            .ok()
            .filter(|uv| uv.iter().all(|x| x.is_finite()))
            .map(|uv| (uv, off(uv, point)));
        match walked {
            Some((uv, walked)) if walked < 0.5 * found && walked <= tolerance => {
                if let (Some(slot), Some(d)) = (raw.get_mut(i), away.get_mut(i)) {
                    *slot = uv;
                    *d = walked;
                    placing.carried += 1;
                }
            }
            // The search's foot stays, and why.
            Some((_, walked)) if walked < 0.5 * found => {
                placing.searched += 1;
                placing.beyond += 1;
            }
            Some(_) => placing.searched += 1,
            None => {
                placing.searched += 1;
                placing.unsettled += 1;
            }
        }
    }
    placing
}

/// How the points of a loop that the search over the whole surface did
/// not find on its surface were placed ([`follow_along_the_loop`]): the
/// reason a point keeps the search's foot, recorded per loop and counted
/// for the whole process ([`loop_placing`]). Counted each time a loop is
/// placed: in every round of the body's tessellation, and twice for a
/// face whose loops are placed with its parameters swapped as well
/// (`placed`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Placing {
    /// Carried from the point before along the loop: the walk from there
    /// found a foot less than half as far as the search's, within the
    /// tolerance.
    pub carried: u64,
    /// Left at the search's foot: no foot nearer by half was found from
    /// the point before (the search's is the nearest the walk knows; the
    /// point lies that far off the surface, as a loose edge's do), or
    /// the ones below.
    pub searched: u64,
    /// Of those, the walk found a foot nearer by half but further than
    /// the tolerance from the point: another dip of the distance, not
    /// the point's place.
    pub beyond: u64,
    /// Of those, the walk did not settle.
    pub unsettled: u64,
}

/// [`Placing`] over every loop the process placed since it started (each
/// loop each time its face was placed): carried, searched, beyond,
/// unsettled.
static PLACING: [std::sync::atomic::AtomicU64; 4] =
    [const { std::sync::atomic::AtomicU64::new(0) }; 4];

impl Placing {
    /// Adds this loop's to the process's ([`loop_placing`]).
    fn count(&self) {
        let ours = [self.carried, self.searched, self.beyond, self.unsettled];
        for (total, ours) in PLACING.iter().zip(ours) {
            if ours > 0 {
                total.fetch_add(ours, std::sync::atomic::Ordering::Relaxed);
            }
        }
    }
}

/// What [`follow_along_the_loop`] did over every loop placed in this
/// process so far: points carried from the point before, and points left
/// at the search's foot, with why. For the tests' and the probes' looks
/// at it; a count of the whole process, whatever ran beside.
pub fn loop_placing() -> Placing {
    let [carried, searched, beyond, unsettled] = PLACING
        .each_ref()
        .map(|c| c.load(std::sync::atomic::Ordering::Relaxed));
    Placing {
        carried,
        searched,
        beyond,
        unsettled,
    }
}

/// Gives the points of a loop that the search did not find on their
/// spline surface their place on a border of it, where that is less than
/// half as far from them.
///
/// Only on a surface with a pole. Next to a pole whose meridians leave
/// it unevenly (a face that closes an end in a point that stands near a
/// corner of its rim, or over a thin section) the search in both
/// parameters settles beside the foot of a point that lies on the
/// surface, on another meridian a few hundred-thousandths of the
/// surface's size away (`craft3d_geom::pole::BorderFeet`), and the walk
/// from a neighbour does no better. The loop then zigzags across the
/// meridians: "its boundary is not closed in parameter space: it jumps
/// across the surface", or triangles on its chords that stand inside
/// out whatever the refinement ("the surface turns away from the chords
/// of edge …"). An edge that runs into a pole is very often a border of
/// the surface, and along a border the place is a search in one
/// parameter, in which the surface moves at its full speed.
///
/// A point found on the surface by the search (within 16 units in the
/// last place of its coordinates and of the surface's size) is not
/// looked at, so every loop whose points were found keeps them, bit for
/// bit; and the nearer of two points of the surface is the better foot
/// whatever else is true.
///
/// And a point found on the surface a few units in the last place beside
/// a border, that lies on the border, is put on it exactly. Next to a
/// pole the surface barely moves with the parameter along the pole's
/// border, and the search leaves a point of a rail at `1 − 8e-16` where
/// its neighbours are at `1`: three points of one border that are a
/// triangle to the triangulation, a sliver that lies in the plane the
/// border's curve bends in and so faces any way, which is cut and cut
/// again until no point fits ("the surface turns away from the chords of
/// edge …", on every tip that is long and pointed and many that stand
/// off-centre, 2026-11-14). On the border they are on one line, and no
/// triangle.
///
/// Gives, per point, whether it was put on a border here: such a point's
/// parameters are known, and are not looked for again next to a pole.
fn along_the_borders(param: &Param, points: &[(Vec3, Chord)], raw: &mut [Uv]) -> Vec<bool> {
    let mut placed = vec![false; raw.len()];
    if craft3d_geom::pole::poles(param.surface).is_empty() {
        return placed;
    }
    let Some(mut borders) = craft3d_geom::pole::BorderFeet::new(param.surface) else {
        return placed;
    };
    let rounding = borders.rounding();
    for ((uv, &(point, _)), placed) in raw.iter_mut().zip(points).zip(placed.iter_mut()) {
        let foot = param.eval(*uv);
        let off = foot.distance(point);
        let on = rounding + 16.0 * f64::EPSILON * point.length().max(foot.length());
        // Only more than rounding: a NaN is left where it was found.
        if off.partial_cmp(&on) != Some(std::cmp::Ordering::Greater) {
            if let Some(found) = borders.beside(point, param.raw(*uv), on) {
                *uv = param.order(found.u, found.v);
                *placed = true;
            }
            continue;
        }
        let found = match borders.from_last(point, on) {
            Some(found) => Some(found),
            None => borders.nearest(point),
        };
        if let Some(found) = found
            && found.off < 0.5 * off
        {
            *uv = param.order(found.u, found.v);
            *placed = found.off <= on;
        }
    }
    placed
}

/// Whether placing the points of face `index`'s loops along the borders
/// of its surface ([`along_the_borders`]) would put any of them
/// elsewhere than the search does: only then is a face that was refused
/// as the search placed it tried again that way. Never for a face on a
/// surface without a pole.
pub(crate) fn borders_would_move(
    body: &Body,
    edges: &[Vec<Vec3>],
    face: &Face,
    index: usize,
) -> bool {
    if craft3d_geom::pole::poles(&face.surface).is_empty() {
        return false;
    }
    let Ok(loops) = loop_points(body, edges, face, index) else {
        return false;
    };
    let param = Param {
        surface: &face.surface,
        swapped: false,
        closure: Closure::of(&face.surface),
    };
    loops.iter().any(|points| {
        let mut raw = Vec::with_capacity(points.len());
        for &(point, _) in points {
            let Ok(uv) = param.project(point) else {
                return false;
            };
            raw.push(uv);
        }
        let searched = raw.clone();
        along_the_borders(&param, points, &mut raw);
        raw.iter()
            .zip(&searched)
            .any(|(a, b)| a.iter().zip(b).any(|(x, y)| x.to_bits() != y.to_bits()))
    })
}

/// Whether `ring` jumps across its surface between two neighbouring
/// points of an edge: the surface at the middle of the two in parameters
/// is further from their chord than the chord is long and than twice the
/// tolerance. The test `mesh_face_in` refuses a face's region by, on the
/// segments of the loop alone (the region's segments are those, moved by
/// whole periods, and the seams), so a loop that jumps here would have
/// had its face refused there. Under a bound on the work, only such a
/// loop is walked along ([`follow_along_the_loop`], `placed`), as every
/// loop was before 2026-12-01.
fn ring_jumps(param: &Param, ring: &Ring, tolerance: f64) -> bool {
    if param.is_plane() {
        return false;
    }
    let periods = param.periods();
    ring.verts.iter().enumerate().any(|(i, p)| {
        let Some(q) = ring.next(i, periods) else {
            return false;
        };
        if p.chord.is_none() || p.free.is_some() || q.free.is_some() {
            return false;
        }
        let ([pa, pb], [qa, qb]) = (p.uv, q.uv);
        let image = param.eval([0.5 * (pa + qa), 0.5 * (pb + qb)]);
        let off = distance_to_chord(image, p.pos, q.pos);
        exceeds(off, 2.0 * tolerance) && exceeds(off, p.pos.distance(q.pos))
    })
}

/// Follows one loop through parameter space.
///
/// `sense` is +1 when the loops of this face run counter-clockwise in
/// `(a, b)` and −1 when clockwise. `walk`: the points the search did not
/// find on a spline surface are found again by walking along the loop
/// ([`follow_along_the_loop`]) within that tolerance (`None`: the
/// search's placing alone); `loose`, per point, how far the body lets it
/// lie off the surface ([`loose_by`]; empty for none).
#[allow(clippy::too_many_arguments)]
fn build_ring(
    param: &Param,
    points: &[(Vec3, Chord)],
    loose: &[f64],
    sense: f64,
    face: usize,
    number: usize,
    walk: Option<f64>,
    borders: bool,
    paced: bool,
) -> Result<Ring, TessError> {
    let periods = param.periods();
    let domain = param.domain();
    let mut raw: Vec<Uv> = Vec::with_capacity(points.len());
    let mut sizes: Vec<[f64; 2]> = Vec::with_capacity(points.len());
    let mut largest = [0.0_f64; 2];
    for &(point, _) in points {
        let uv = param.project(point).map_err(|e| TessError::Face {
            face,
            reason: format!(
                "a point of its loop {number} cannot be projected onto its surface: {e}"
            ),
        })?;
        let [a, b] = uv;
        if !(a.is_finite() && b.is_finite()) {
            return fail(
                face,
                format!("a point of its loop {number} has no finite surface parameters"),
            );
        }
        raw.push(uv);
    }
    let on_border = if borders && param.is_freeform() {
        along_the_borders(param, points, &mut raw)
    } else {
        Vec::new()
    };
    // The surface at each point as placed, and its derivatives there.
    let mut placed_at: Vec<(Vec3, [Vec3; 2])> =
        raw.iter().map(|&uv| param.derivatives(uv)).collect();
    // Only where the search did not find some point on the surface does
    // the walk along the loop look at it again: a loop whose every point
    // it found is placed with no more work than before, bit for bit.
    if let Some(tolerance) = walk.filter(|_| param.is_freeform())
        && !all_found_on(points, &placed_at, net_rounding(param.surface), loose)
    {
        let searched = raw.clone();
        follow_along_the_loop(param, points, &mut raw, tolerance, loose).count();
        for ((slot, &uv), &was) in placed_at.iter_mut().zip(&raw).zip(&searched) {
            if uv != was {
                *slot = param.derivatives(uv);
            }
        }
    }
    for &(_, [da, db]) in &placed_at {
        let [la, lb] = &mut largest;
        *la = la.max(da.length());
        *lb = lb.max(db.length());
        sizes.push([da.length(), db.length()]);
    }
    // On a spline surface with poles a parameter is free only at a pole:
    // on its border, or its point to rounding (a billionth of the
    // surface's size, as at a pole in a corner). Where the surface closes
    // to a higher order (a cusp, whose iso-curves shrink as the square of
    // the distance), the surface moves a billionth as fast as elsewhere a
    // long way short of the pole, and the parameter is still known there:
    // the point lies on its own meridian, not on that of the point before.
    let poles = if param.is_freeform() {
        craft3d_geom::pole::poles(param.surface)
    } else {
        Vec::new()
    };
    let size = {
        let ((u0, u1), (v0, v1)) = param.surface.domain();
        // The largest over all poles: a patch whose corners all lie on one
        // pole is no size from that one.
        poles.iter().fold(0.0, |size: f64, pole| {
            [(u0, v0), (u0, v1), (u1, v0), (u1, v1)]
                .iter()
                .map(|&(u, v)| param.surface.eval(u, v).distance(pole.point))
                .fold(size, f64::max)
        })
    };
    // (`paced`, for a face whose grid is graded to its shape,
    // `graded.rs`: its surface is drawn at an uneven pace, and where that
    // pace is slow the surface still moves with the parameter; a billion
    // times slower at one end of a span than at the other is weights a
    // few ten thousand apart, no pole. There a parameter is free at a
    // pole alone, whether the surface has one or not.)
    let on_pole: Vec<bool> = raw
        .iter()
        .zip(points)
        .map(|(&uv, &(pos, _))| {
            let (u, v) = param.raw(uv);
            (poles.is_empty() && !paced)
                || poles.iter().any(|pole| {
                    pole.holds(param.surface, u, v)
                        || !exceeds(pole.point.distance(pos), 1e-9 * size)
                })
        })
        .collect();
    // A parameter is free where the surface does not move with it: there
    // the projection returned an arbitrary value for it.
    let free_at = |i: usize| -> Option<usize> {
        if !on_pole.get(i).copied().unwrap_or(true) {
            return None;
        }
        let [sa, sb] = sizes.get(i).copied().unwrap_or([1.0, 1.0]);
        let [la, lb] = largest;
        match (la > 0.0 && sa <= 1e-9 * la, lb > 0.0 && sb <= 1e-9 * lb) {
            (true, false) => Some(0),
            (false, true) => Some(1),
            _ => None,
        }
    };
    let n = points.len();
    // Near a pole of a spline surface, short of it, a parameter is not
    // free but nearly so: the search that projects a point finds it to
    // rounding over how slowly the surface moves with it, which a few
    // millionths of the surface's size from the pole is no digits at all.
    // A boundary whose points zigzag in that parameter bounds triangles
    // that stand inside out, which no refinement cures. Such a point is
    // projected again by descent from its neighbour along the loop, away
    // from the pole, where the parameter is known: from there the descent
    // moves it only as far as the point asks. (Where the analytic kinds
    // have a pole their parameters are in closed form.)
    if param.is_freeform() && !(paced && poles.is_empty()) {
        let near_pole = |i: usize| -> bool {
            let [sa, sb] = sizes.get(i).copied().unwrap_or([1.0, 1.0]);
            let [la, lb] = largest;
            free_at(i).is_none() && (sa <= NEAR_POLE * la || sb <= NEAR_POLE * lb)
        };
        // (A point put on a border of the surface is known already.)
        let mut walked: Vec<bool> = (0..n)
            .map(|i| on_border.get(i).copied().unwrap_or(false))
            .collect();
        let forwards = (0..n).map(|i| (i, (i + n - 1) % n));
        let backwards = (0..n).rev().map(|i| (i, (i + 1) % n));
        for (i, from) in forwards.chain(backwards) {
            let known = free_at(from).is_none()
                && (!near_pole(from) || walked.get(from).copied().unwrap_or(false));
            if !near_pole(i) || walked.get(i).copied().unwrap_or(true) || !known {
                continue;
            }
            let (Some(&start), Some(&(point, _)), Some(&found)) =
                (raw.get(from), points.get(i), raw.get(i))
            else {
                continue;
            };
            let Ok((u, v)) = param.surface.project_from(point, param.raw(start)) else {
                continue;
            };
            let uv = param.order(u, v);
            // Taken when it is a foot of the point as good as the search's.
            let off = |uv: Uv| param.eval(uv).distance(point);
            if uv.iter().all(|x| x.is_finite())
                && off(uv) <= off(found).max(1e-12 * off(start))
                && let (Some(slot), Some(done)) = (raw.get_mut(i), walked.get_mut(i))
            {
                *slot = uv;
                *done = true;
            }
        }
    }
    let corner = if param.is_freeform() {
        CornerPole::of(param)
    } else {
        None
    };
    let at_corner = |i: usize| match (corner, raw.get(i), points.get(i)) {
        (Some(corner), Some(&uv), Some(&(pos, _))) => corner.holds(uv, pos),
        _ => false,
    };
    let Some(start) = (0..n).find(|&i| free_at(i).is_none() && !at_corner(i)) else {
        return fail(
            face,
            format!("every point of its loop {number} is a singular point of the surface"),
        );
    };
    let at = |i: usize| -> Option<(Uv, Vec3)> { Some((*raw.get(i)?, points.get(i)?.0)) };
    let chord_at = |i: usize| -> Option<Chord> { points.get(i).map(|p| p.1) };
    let Some((first, first_pos)) = at(start) else {
        return fail(face, "an empty loop");
    };
    let mut verts = vec![Bv {
        uv: first,
        pos: first_pos,
        free: None,
        chord: chord_at(start),
    }];
    let mut prev = first;
    for step in 1..n {
        let i = (start + step) % n;
        let Some((cur, pos)) = at(i) else { continue };
        if let Some(corner) = corner.filter(|c| c.holds(cur, pos) || free_at(i).is_some()) {
            // At a pole at a corner of the parameters: arrive on the L
            // along the meridian of the point before, and leave it along
            // that of the point after, round the corner if they are on
            // different borders of it. Points of the loop next to each
            // other at the pole make one stretch of the L.
            let (arrive, free) = corner.foot(prev);
            if !verts.last().is_some_and(|v| v.pos == pos && v.uv == arrive) {
                verts.push(Bv {
                    uv: arrive,
                    pos,
                    free: Some(free),
                    chord: chord_at(i),
                });
            }
            prev = arrive;
            let j = (i + 1) % n;
            let next = at(j).filter(|&(uv, p)| !corner.holds(uv, p) && free_at(j).is_none());
            if let Some((next, _)) = next {
                let (leave, free_out) = corner.foot(next);
                if free_out != free {
                    verts.push(Bv {
                        uv: corner.corner,
                        pos,
                        free: Some(free),
                        chord: chord_at(i),
                    });
                }
                if leave != arrive {
                    verts.push(Bv {
                        uv: leave,
                        pos,
                        free: Some(free_out),
                        chord: chord_at(i),
                    });
                }
                prev = leave;
            }
            continue;
        }
        match free_at(i) {
            None => {
                let uv = [
                    nearest(get2(cur, 0), get2(prev, 0), get2(periods, 0)),
                    nearest(get2(cur, 1), get2(prev, 1), get2(periods, 1)),
                ];
                verts.push(Bv {
                    uv,
                    pos,
                    free: None,
                    chord: chord_at(i),
                });
                prev = uv;
            }
            Some(k) => {
                // Arrive with the free parameter unchanged.
                let m = 1 - k;
                let mut uv = prev;
                set2(
                    &mut uv,
                    m,
                    nearest(get2(cur, m), get2(prev, m), get2(periods, m)),
                );
                verts.push(Bv {
                    uv,
                    pos,
                    free: Some(k),
                    chord: chord_at(i),
                });
                // Leave with the value of the next point. Around a closed
                // parameter there are two ways to get there; the face is
                // to the left of its boundary, which at the upper end of
                // the other parameter means running backwards.
                let j = (i + 1) % n;
                if let (None, Some((next, _))) = (free_at(j), at(j)) {
                    let target = get2(next, k);
                    let here = get2(uv, k);
                    // A loop that leaves the way it came (the seam of a
                    // whole closed surface, given as an edge that the loop
                    // walks to the pole and back) turns all the way
                    // around the pole: the face is everything about it.
                    let back = (i + n - 1) % n;
                    let returns = back != j
                        && points
                            .get(j)
                            .zip(points.get(back))
                            .is_some_and(|(next, last)| next.0 == last.0);
                    let leave = match get2(periods, k) {
                        None => target,
                        Some(p) => {
                            let (low, high) = get2(domain, m);
                            let other = get2(uv, m);
                            let at_high = high.is_finite()
                                && (!low.is_finite() || (other - high).abs() < (other - low).abs());
                            let direction = if (k == 0) == at_high { -sense } else { sense };
                            let delta = (direction * (target - here)).rem_euclid(p);
                            if returns {
                                here + direction * p
                            } else if delta < 1e-9 * p || delta > p * (1.0 - 1e-9) {
                                here
                            } else {
                                here + direction * delta
                            }
                        }
                    };
                    if leave != here && leave.is_finite() {
                        set2(&mut uv, k, leave);
                        verts.push(Bv {
                            uv,
                            pos,
                            free: Some(k),
                            chord: chord_at(i),
                        });
                    }
                }
                prev = uv;
            }
        }
    }
    let mut winding = [0_i32; 2];
    for k in 0..2 {
        if let Some(p) = get2(periods, k) {
            let closing = nearest(get2(first, k), get2(prev, k), Some(p));
            let turns = ((closing - get2(first, k)) / p).round();
            if exceeds(turns.abs(), 1e6) {
                return fail(face, format!("its loop {number} is not finite"));
            }
            // In range by the check above.
            set2(&mut winding, k, turns as i32);
        }
    }
    Ok(Ring { verts, winding })
}

impl Ring {
    /// The far end of the edge that starts at vertex `i`.
    fn next(&self, i: usize, periods: [Option<f64>; 2]) -> Option<Bv> {
        if i + 1 < self.verts.len() {
            self.verts.get(i + 1).copied()
        } else {
            let mut v = *self.verts.first()?;
            v.uv = shifted(v.uv, self.winding, periods);
            Some(v)
        }
    }

    /// Twice the signed area enclosed (meaningful when it does not wind).
    fn twice_area(&self, periods: [Option<f64>; 2]) -> f64 {
        let Some(origin) = self.verts.first().map(|v| v.uv) else {
            return 0.0;
        };
        let [oa, ob] = origin;
        let mut sum = 0.0;
        for (i, v) in self.verts.iter().enumerate() {
            if let Some(w) = self.next(i, periods) {
                let ([a0, b0], [a1, b1]) = (v.uv, w.uv);
                sum += (a0 - oa) * (b1 - ob) - (a1 - oa) * (b0 - ob);
            }
        }
        sum
    }

    /// The near end of the edge that ends at vertex `i`.
    fn prev(&self, i: usize, periods: [Option<f64>; 2]) -> Option<Bv> {
        if i > 0 {
            self.verts.get(i - 1).copied()
        } else {
            let mut v = *self.verts.last()?;
            let [ta, tb] = self.winding;
            v.uv = shifted(v.uv, [-ta, -tb], periods);
            Some(v)
        }
    }

    /// Whether a way that leaves vertex `i` along `towards` goes into the
    /// face: it lies in the corner the face has there, between the edge
    /// that leaves the vertex and the one that comes in, on the face's
    /// side of them (the left when `sense` is positive, as in
    /// [`band_region`]). A loop that passes twice through one place (a
    /// pocket of the face's outside that touches the rest of its
    /// boundary in a point) has two vertices there, and only one of
    /// them opens towards a given side. Along an edge, or where an edge
    /// has no length, it is not ruled out.
    fn opens_towards(&self, i: usize, towards: Uv, sense: f64, periods: [Option<f64>; 2]) -> bool {
        let (Some(here), Some(next), Some(prev)) = (
            self.verts.get(i),
            self.next(i, periods),
            self.prev(i, periods),
        ) else {
            return true;
        };
        let [ha, hb] = here.uv;
        let out = (get2(next.uv, 0) - ha, get2(next.uv, 1) - hb);
        let back = (get2(prev.uv, 0) - ha, get2(prev.uv, 1) - hb);
        let way = tuple(towards);
        // The angle from `x` to `y`, counter-clockwise, in [0, 2π).
        let turn = |x: P2, y: P2| -> Option<f64> {
            let cross = x.0 * y.1 - x.1 * y.0;
            let dot = x.0 * y.0 + x.1 * y.1;
            if !(cross.is_finite() && dot.is_finite()) || (cross == 0.0 && dot == 0.0) {
                return None;
            }
            let angle = cross.patan2(dot);
            Some(if angle < 0.0 {
                angle + std::f64::consts::TAU
            } else {
                angle
            })
        };
        // The corner runs counter-clockwise from `start` to `end`.
        let (start, end) = if positive(sense) {
            (out, back)
        } else {
            (back, out)
        };
        match (turn(start, way), turn(start, end)) {
            (Some(way), Some(corner)) => way == 0.0 || way <= corner,
            _ => true,
        }
    }

    fn mean(&self, k: usize) -> f64 {
        let sum: f64 = self.verts.iter().map(|v| get2(v.uv, k)).sum();
        sum / self.verts.len().max(1) as f64
    }
}

/// A cut through a surface that closes on itself: the straight line in
/// parameter space between two boundary vertices, and its twin one period
/// further, which is the same curve in space. A cut that cannot be
/// straight is several of these, from loop to loop ([`Cut`]).
#[derive(Clone, Copy)]
struct Seam {
    from: usize,
    to: usize,
    twin_from: usize,
    twin_to: usize,
    shift: Uv,
}

/// A loop that does not wind, on the way of a seam (see
/// [`Region::add_split`]): which of the face's loops, moved by how many
/// periods, and the vertices at which the seam arrives and goes on.
#[derive(Clone, Copy, Debug)]
struct Via {
    ring: usize,
    turns: [i32; 2],
    enter: usize,
    leave: usize,
}

/// The vertices of a loop a seam passes through, on the side where the
/// region starts and (`twin_*`) a period further.
struct SplitEnds {
    enter: usize,
    leave: usize,
    twin_enter: usize,
    twin_leave: usize,
}

/// Where a face that goes around its surface is cut open: from the lower
/// winding loop (or the lower end of the surface) to the upper one, in
/// one straight piece or, when the other loops leave no room for that,
/// in pieces from loop to loop.
struct Cut {
    /// Where the seam starts on the lower end of the surface, when no
    /// loop winds there.
    a: f64,
    /// The same for the upper end.
    upper_a: f64,
    lower_start: Option<usize>,
    upper_start: Option<(usize, i32)>,
    /// The loops on the way, from the lower side to the upper.
    via: Vec<Via>,
}

/// The boundary of a face in parameter space.
#[derive(Default)]
struct Region {
    verts: Vec<Bv>,
    segs: Vec<(usize, usize)>,
    /// Per segment, the chord of an edge it is, if any: seams and the
    /// stretches of a pole are not.
    chords: Vec<Option<Chord>>,
    seams: Vec<Seam>,
    /// What is wrong with the region as it stands, when that may be the
    /// doing of chords that are too coarse: a hole whose first point lies
    /// outside the polygon of the loop around it. The face is refused
    /// with this error unless finer chords make it go away.
    doubt: Option<TessError>,
}

impl Region {
    fn add(&mut self, v: Bv) -> usize {
        self.verts.push(v);
        self.verts.len() - 1
    }

    /// A segment from vertex `i` to vertex `j`.
    fn link(&mut self, i: usize, j: usize, chord: Option<Chord>) {
        self.segs.push((i, j));
        self.chords.push(chord);
    }

    /// A loop that does not wind, moved by whole periods.
    fn add_ring(&mut self, ring: &Ring, turns: [i32; 2], periods: [Option<f64>; 2]) {
        let base = self.verts.len();
        let n = ring.verts.len();
        for v in &ring.verts {
            self.verts.push(Bv {
                uv: shifted(v.uv, turns, periods),
                ..*v
            });
        }
        for (i, v) in ring.verts.iter().enumerate() {
            self.link(base + i, base + (i + 1) % n, v.chord);
        }
    }

    /// A loop that winds around parameter `a`, cut open at vertex `start`
    /// and moved by `turns` periods. Returns its ends: the vertex with the
    /// lower `a` first.
    fn add_chain(
        &mut self,
        ring: &Ring,
        start: usize,
        turns: [i32; 2],
        periods: [Option<f64>; 2],
    ) -> (usize, usize) {
        let base = self.verts.len();
        let n = ring.verts.len();
        let [wa, _] = ring.winding;
        let mut leaving: Option<Chord> = None;
        for i in 0..=n {
            let Some(v) = ring.verts.get((start + i) % n.max(1)) else {
                continue;
            };
            let [ta, tb] = turns;
            let wrapped = if start + i >= n { wa } else { 0 };
            self.verts.push(Bv {
                uv: shifted(v.uv, [ta + wrapped, tb], periods),
                ..*v
            });
            if i > 0 {
                self.link(base + i - 1, base + i, leaving);
            }
            leaving = v.chord;
        }
        if wa >= 0 {
            (base, base + n)
        } else {
            (base + n, base)
        }
    }

    /// A loop that does not wind and that a seam passes through: it comes
    /// in at vertex `enter` and goes on from vertex `leave`. The loop is
    /// then part of both sides of the cut. Of its two stretches between
    /// those vertices one is added at `turns` and bounds the region where
    /// it starts, the other a period of `a` further, where the region
    /// ends; `forward_far` says that the far one is the stretch that runs
    /// from `enter` to `leave` in loop order.
    ///
    /// Returns the vertices the seam's pieces end on.
    fn add_split(
        &mut self,
        ring: &Ring,
        via: &Via,
        forward_far: bool,
        periods: [Option<f64>; 2],
    ) -> SplitEnds {
        let n = ring.verts.len();
        let [ta, tb] = via.turns;
        let far = [ta.saturating_add(1), tb];
        if via.enter == via.leave || n == 0 {
            // The seam only touches the loop: all of it stays on the near
            // side, and the far side gets the one point.
            let base = self.verts.len();
            self.add_ring(ring, via.turns, periods);
            let near = base + via.enter.min(n.saturating_sub(1));
            let twin = match ring.verts.get(via.enter) {
                Some(v) => self.add(Bv {
                    uv: shifted(v.uv, far, periods),
                    chord: None,
                    ..*v
                }),
                None => near,
            };
            return SplitEnds {
                enter: near,
                leave: near,
                twin_enter: twin,
                twin_leave: twin,
            };
        }
        // The stretch from vertex `from` on to vertex `to`: its first and
        // its last vertex.
        let mut stretch = |from: usize, to: usize, turns: [i32; 2]| -> (usize, usize) {
            let base = self.verts.len();
            let steps = (to + n - from) % n;
            let mut leaving: Option<Chord> = None;
            for i in 0..=steps {
                let Some(v) = ring.verts.get((from + i) % n) else {
                    continue;
                };
                self.verts.push(Bv {
                    uv: shifted(v.uv, turns, periods),
                    ..*v
                });
                if i > 0 {
                    self.link(base + i - 1, base + i, leaving);
                }
                leaving = v.chord;
            }
            (base, base + steps)
        };
        let (forward_turns, backward_turns) = if forward_far {
            (far, via.turns)
        } else {
            (via.turns, far)
        };
        let (forward_enter, forward_leave) = stretch(via.enter, via.leave, forward_turns);
        let (backward_leave, backward_enter) = stretch(via.leave, via.enter, backward_turns);
        if forward_far {
            SplitEnds {
                enter: backward_enter,
                leave: backward_leave,
                twin_enter: forward_enter,
                twin_leave: forward_leave,
            }
        } else {
            SplitEnds {
                enter: forward_enter,
                leave: forward_leave,
                twin_enter: backward_enter,
                twin_leave: backward_leave,
            }
        }
    }

    fn uv(&self, i: usize) -> Option<Uv> {
        self.verts.get(i).map(|v| v.uv)
    }

    /// Whether `p` is enclosed by the segments and seams (even–odd).
    fn encloses(&self, p: Uv) -> bool {
        let [pa, pb] = p;
        let seam_ends = self
            .seams
            .iter()
            .flat_map(|s| [(s.from, s.to), (s.twin_from, s.twin_to)]);
        let mut inside = false;
        for (i, j) in self.segs.iter().copied().chain(seam_ends) {
            let (Some([a0, b0]), Some([a1, b1])) = (self.uv(i), self.uv(j)) else {
                continue;
            };
            if (b0 > pb) != (b1 > pb) {
                let a = a0 + (pb - b0) / (b1 - b0) * (a1 - a0);
                if a > pa {
                    inside = !inside;
                }
            }
        }
        inside
    }
}

/// True when the seam from `a` to `b` cannot be used next to the
/// boundary segment (c, d): they cross, or one passes through an end of
/// the other. Meeting end to end is fine: a seam starts and ends on
/// boundary vertices. (Also what two segments of the boundary may not do
/// to each other, see `Boundary::chords_to_refine`.)
fn seam_blocked(a: Uv, b: Uv, c: Uv, d: Uv) -> bool {
    let (ta, tb, tc, td) = (tuple(a), tuple(b), tuple(c), tuple(d));
    let (side_c, side_d) = (orient(ta, tb, tc), orient(ta, tb, td));
    let (side_a, side_b) = (orient(tc, td, ta), orient(tc, td, tb));
    if side_c * side_d < 0.0 && side_a * side_b < 0.0 {
        return true;
    }
    // `p` on the line through (q, r), strictly between them.
    let within = |p: P2, q: P2, r: P2| {
        let along = (p.0 - q.0) * (r.0 - q.0) + (p.1 - q.1) * (r.1 - q.1);
        let whole = (r.0 - q.0) * (r.0 - q.0) + (r.1 - q.1) * (r.1 - q.1);
        p != q && p != r && along > 0.0 && along < whole
    };
    (side_c == 0.0 && within(tc, ta, tb))
        || (side_d == 0.0 && within(td, ta, tb))
        || (side_a == 0.0 && within(ta, tc, td))
        || (side_b == 0.0 && within(tb, tc, td))
}

/// True when an end of the boundary segment (c, d) that is not an end of
/// the seam from `a` to `b` lies on the seam but for rounding, strictly
/// between its ends, or an end of the seam on the segment. A seam along
/// a straight edge of the loop it starts on (a line of the surface, as a
/// bore with a stepped bottom has at `a = ±π`) runs through the vertex
/// where that edge ends; computed a period further, the seam can lean a
/// last bit away from it, so that [`seam_blocked`]'s exact test sees
/// neither a crossing nor a touch, and the seam swallowed the edge: the
/// face's mesh had no side on its chord (the engine block's bored
/// mounts, 2026-10-15).
fn seam_grazes(a: Uv, b: Uv, c: Uv, d: Uv, period: f64) -> bool {
    const ROUNDING: f64 = 1e-12;
    // Rounding per parameter: of the angle around (and its period), and
    // of the other parameter, which may be a length of any size. Each is
    // measured in its own rounding, so that the test is the same for a
    // body at any scale.
    let reach = |k: usize, start: f64| {
        [a, b, c, d]
            .iter()
            .fold(start, |m, p| m.max(get2(*p, k).abs()))
    };
    let (slack_a, slack_b) = (ROUNDING * reach(0, period.abs()), ROUNDING * reach(1, 0.0));
    if !(slack_a > 0.0 && slack_b > 0.0) {
        return false;
    }
    let norm = |p: Uv| -> P2 {
        let [x, y] = p;
        (x / slack_a, y / slack_b)
    };
    let (a, b, c, d) = (norm(a), norm(b), norm(c), norm(d));
    // `p` within one rounding of the segment (q, r), strictly between its
    // ends and not at either of them.
    let on = |p: P2, q: P2, r: P2| -> bool {
        let (dx, dy) = (r.0 - q.0, r.1 - q.1);
        let whole = dx * dx + dy * dy;
        if !(whole > 0.0 && whole.is_finite()) {
            return false;
        }
        let (px, py) = (p.0 - q.0, p.1 - q.1);
        let along = px * dx + py * dy;
        let away = (px * dy - py * dx).abs() / whole.sqrt();
        let near_end = |e: P2| (p.0 - e.0).abs() <= 1.0 && (p.1 - e.1).abs() <= 1.0;
        away <= 1.0 && along > 0.0 && along < whole && !near_end(q) && !near_end(r)
    };
    on(c, a, b) || on(d, a, b) || on(a, c, d) || on(b, c, d)
}

/// `p`, or the end of a seam it is but for rounding.
///
/// The end of a seam on a loop is that loop's vertex moved by whole
/// periods, computed the way the seam needs it (the upper loop of a band
/// that runs clockwise: a period back, then so many on); the loop's own
/// segments that end there are moved by whole periods at once. The two
/// can differ in the last bit, and the segments then cross the seam they
/// only touch: every straight seam to such a vertex was refused. (That
/// is how the wall of a shank with a long thread came to have no seam
/// at fine tolerances, and to ask for finer chords round after round.)
fn snapped(p: Uv, ends: [Uv; 2], period: f64) -> Uv {
    const ROUNDING: f64 = 1e-13;
    let same = |x: Uv, y: Uv| {
        let ([xa, xb], [ya, yb]) = (x, y);
        (xa - ya).abs() <= ROUNDING * (xa.abs() + ya.abs() + period.abs())
            && (xb - yb).abs() <= ROUNDING * (xb.abs() + yb.abs())
    };
    ends.into_iter().find(|&end| same(p, end)).unwrap_or(p)
}

/// Moves a loop that does not wind by whole periods until `probe` says
/// its first proper vertex is where it belongs.
fn place(ring: &Ring, periods: [Option<f64>; 2], probe: impl Fn(Uv) -> bool) -> Option<[i32; 2]> {
    let vertex = ring
        .verts
        .iter()
        .find(|v| v.free.is_none())
        .or(ring.verts.first())?;
    place_by(vertex, periods, probe)
}

/// A hole that [`place`] finds no place for: where it must be if any of
/// its vertices is where it belongs (the others are then outside the
/// polygon around it, which chords too coarse can do), and where it was
/// found otherwise.
fn place_in_doubt(ring: &Ring, periods: [Option<f64>; 2], probe: impl Fn(Uv) -> bool) -> [i32; 2] {
    ring.verts
        .iter()
        .filter(|v| v.free.is_none())
        .find_map(|v| place_by(v, periods, &probe))
        .unwrap_or([0, 0])
}

fn place_by(
    vertex: &Bv,
    periods: [Option<f64>; 2],
    probe: impl Fn(Uv) -> bool,
) -> Option<[i32; 2]> {
    let range = |period: Option<f64>| if period.is_some() { -2..=2 } else { 0..=0 };
    // Nearest first, so that a loop already in place stays there.
    let mut candidates: Vec<[i32; 2]> = Vec::new();
    for ta in range(get2(periods, 0)) {
        for tb in range(get2(periods, 1)) {
            candidates.push([ta, tb]);
        }
    }
    candidates.sort_by_key(|[ta, tb]| (ta.abs() + tb.abs(), *ta, *tb));
    candidates
        .into_iter()
        .find(|turns| probe(shifted(vertex.uv, *turns, periods)))
}

/// The region of a face whose loops do not wind: an outer loop and holes.
fn patch_region(
    param: &Param,
    rings: &[Ring],
    sense: f64,
    face: usize,
    starved: &mut bool,
) -> Result<Region, TessError> {
    let periods = param.periods();
    let mut region = Region::default();
    let areas: Vec<f64> = rings.iter().map(|r| r.twice_area(periods)).collect();
    let total: f64 = areas.iter().sum();
    if !positive(total * sense) {
        *starved = true;
        return fail(
            face,
            "its loops do not bound a region: they enclose no area, or run the wrong way \
             round (the face would be everything outside them)",
        );
    }
    let outer = areas
        .iter()
        .enumerate()
        .max_by(|x, y| x.1.abs().total_cmp(&y.1.abs()).then(y.0.cmp(&x.0)))
        .map_or(0, |(i, _)| i);
    if let Some(ring) = rings.get(outer) {
        region.add_ring(ring, [0, 0], periods);
    }
    // Every other loop is a hole in the outer one. On a closed surface
    // the projection may have put it a whole period away.
    let mut outline = Region::default();
    outline.verts.clone_from(&region.verts);
    outline.segs.clone_from(&region.segs);
    outline.chords.clone_from(&region.chords);
    for (i, ring) in rings.iter().enumerate() {
        if i == outer {
            continue;
        }
        let turns = place(ring, periods, |p| outline.encloses(p)).unwrap_or_else(|| {
            region.doubt.get_or_insert(TessError::Face {
                face,
                reason: format!(
                    "its loops do not bound a region: loop {i} lies outside the loop that \
                     should contain it"
                ),
            });
            place_in_doubt(ring, periods, |p| outline.encloses(p))
        });
        region.add_ring(ring, turns, periods);
    }
    Ok(region)
}

/// The point a whole end of the parameter range collapses to, when it
/// does: a pole of a sphere, the apex of a cone.
fn pole(param: &Param, a: f64, b: f64, typical: f64, face: usize) -> Result<Bv, TessError> {
    if !b.is_finite() {
        return fail(
            face,
            "it is not bounded: a loop winds around the axis and the surface has no end on \
             that side",
        );
    }
    let (pos, [da, _]) = param.derivatives([a, b]);
    if !(pos.is_finite() && da.length() <= 1e-9 * typical) {
        return fail(
            face,
            "it is not bounded: a loop winds around the axis and the surface does not close \
             to a point on that side",
        );
    }
    Ok(Bv {
        uv: [a, b],
        pos,
        free: Some(0),
        chord: None,
    })
}

/// What a face is told when its triangulation (or the one the search for
/// its seam lays out) runs out of its work budget (`Cdt::spend`).
const SLOW_TRIANGULATION: &str = "its triangulation did not converge: placing its points took \
                                  more work than their number justifies (the boundary is too \
                                  fine or too tangled in parameter space); use a larger \
                                  tolerance";

/// How many places are tried for the seam of a face that goes around its
/// surface.
const SEAM_TRIES: usize = 16;

/// Whether the surface closes all the way around parameter `a` and to a
/// point at both ends of `b`, as a sphere does. It is then a closed
/// surface, on which loops that run clockwise bound a face as well:
/// everything outside them.
fn closes_to_points(param: &Param) -> bool {
    let [Some(_), None] = param.periods() else {
        return false;
    };
    let [(a_low, _), (b_low, b_high)] = param.domain();
    if !(a_low.is_finite() && b_low.is_finite() && b_high.is_finite()) {
        return false;
    }
    let speed = |b: f64| {
        let (_, [da, _]) = param.derivatives([a_low, b]);
        da.length()
    };
    let typical = speed(0.5 * (b_low + b_high));
    positive(typical)
        && typical.is_finite()
        && speed(b_low) <= 1e-9 * typical
        && speed(b_high) <= 1e-9 * typical
}

/// The region of a face that goes all the way around parameter `a`:
/// between two loops that wind around it, or between one and the end of
/// the surface, or (without loops that wind) the whole surface; less the
/// holes its other loops bound.
fn band_region(
    param: &Param,
    rings: &[Ring],
    sense: f64,
    face: usize,
    starved: &mut bool,
) -> Result<Region, TessError> {
    let periods = param.periods();
    let [Some(period), period_b] = periods else {
        return fail(face, "a face without loops on a surface that is not closed");
    };
    let [(a_low, _), (b_low, b_high)] = param.domain();
    // How fast the surface moves with `a` where it is not singular.
    let mut typical = 0.0_f64;

    // The face lies to the left of its loops: above (towards +b) one that
    // runs counter-clockwise around the axis, below one that runs
    // clockwise.
    let mut lower: Option<&Ring> = None;
    let mut upper: Option<&Ring> = None;
    let mut holes: Vec<(usize, &Ring)> = Vec::new();
    for (i, ring) in rings.iter().enumerate() {
        let [wa, _] = ring.winding;
        let slot = match f64::from(wa) * sense {
            t if t > 0.0 => &mut lower,
            t if t < 0.0 => &mut upper,
            _ => {
                holes.push((i, ring));
                continue;
            }
        };
        if slot.is_some() {
            return fail(
                face,
                "its loops do not bound a region: two of them wind around the axis the same \
                 way",
            );
        }
        *slot = Some(ring);
    }
    for ring in lower.iter().chain(upper.iter()) {
        for v in &ring.verts {
            let (_, [da, _]) = param.derivatives(v.uv);
            typical = typical.max(da.length());
        }
    }
    if lower.is_none() && upper.is_none() && b_low.is_finite() && b_high.is_finite() {
        let (_, [da, _]) = param.derivatives([a_low, 0.5 * (b_low + b_high)]);
        typical = da.length();
    }
    if !(typical > 0.0 && typical.is_finite()) {
        typical = 1.0;
    }

    // The upper loop, moved up by whole periods of `b` to lie above the
    // lower one (only a torus has such a period).
    let mut upper_turns_b = 0_i32;
    if let (Some(low), Some(up)) = (lower, upper) {
        let gap = up.mean(1) - low.mean(1);
        match period_b {
            Some(pb) => {
                let turns = (-gap / pb).floor() + 1.0;
                if exceeds(turns.abs(), 1e6) {
                    return fail(face, "its loops are not finite");
                }
                // In range by the check above.
                upper_turns_b = if gap > 0.0 { 0 } else { turns as i32 };
            }
            None => {
                if !positive(gap) {
                    return fail(
                        face,
                        "its loops do not bound a region: the face would lie outside both \
                         of the loops that wind around the axis",
                    );
                }
            }
        }
    }
    if let (None, None, Some(period_b)) = (lower, upper, period_b) {
        return torus_region(param, period, period_b, &holes, face);
    }

    // The seam: from a vertex of one winding loop to the vertex of the
    // other that is nearest in `a`, or straight to the end of the surface.
    // It must not cross any loop; a few starting vertices are tried.
    let left_a = |ring: &Ring, s: usize| -> Option<f64> {
        let [a, _] = ring.verts.get(s)?.uv;
        let [wa, _] = ring.winding;
        Some(if wa < 0 { a - period } else { a })
    };
    // The vertex of `ring` nearest in `a` among those `opens` lets the
    // seam end at (given the vertex and its turns).
    let nearest_vertex =
        |ring: &Ring, a: f64, opens: &dyn Fn(usize, i32) -> bool| -> Option<(usize, i32)> {
            let mut best: Option<(f64, usize, i32)> = None;
            for (j, v) in ring.verts.iter().enumerate() {
                if v.free.is_some() {
                    continue;
                }
                let natural = left_a(ring, j)?;
                let turns = ((a - natural) / period).round();
                let distance = (natural + turns * period - a).abs();
                if turns.abs() <= 1e6
                && best.is_none_or(|(d, _, _)| distance < d)
                // In range by the check before.
                && opens(j, turns as i32)
                {
                    // In range by the check above.
                    best = Some((distance, j, turns as i32));
                }
            }
            best.map(|(_, j, turns)| (j, turns))
        };
    let crosses_a_loop = |from: Uv, to: Uv| -> bool {
        for ring in rings {
            for (i, v) in ring.verts.iter().enumerate() {
                let Some(w) = ring.next(i, periods) else {
                    continue;
                };
                let around = ((get2(from, 0) - get2(v.uv, 0)) / period).round();
                if exceeds(around.abs(), 1e6) {
                    return true;
                }
                // In range by the check above.
                let around = around as i32;
                let b_turns = if period_b.is_some() { -2..=2 } else { 0..=0 };
                for tb in b_turns {
                    for ta in around - 1..=around + 1 {
                        let p = snapped(shifted(v.uv, [ta, tb], periods), [from, to], period);
                        let q = snapped(shifted(w.uv, [ta, tb], periods), [from, to], period);
                        if seam_blocked(from, to, p, q) || seam_grazes(from, to, p, q, period) {
                            return true;
                        }
                    }
                }
            }
        }
        false
    };
    // Where a winding loop is missing, the surface must end in a point.
    if lower.is_none() {
        pole(param, a_low, b_low, typical, face)?;
    }
    if upper.is_none() {
        pole(param, a_low, b_high, typical, face)?;
    }
    // A straight seam from vertex `s` of the loop it starts on (the lower
    // winding loop, or the upper one when there is no lower), when nothing
    // lies across it.
    let straight_from = |anchor: &Ring, s: usize| -> Option<Cut> {
        let v = anchor.verts.get(s).filter(|v| v.free.is_none())?;
        let a = left_a(anchor, s)?;
        let [_, b] = v.uv;
        let (candidate, [from, to]) = if lower.is_some() {
            match upper {
                Some(up) => {
                    // The seam goes up from the lower loop into the face,
                    // and comes down from the upper one into it.
                    let opens = |j: usize, turns: i32| -> bool {
                        let (Some(end_a), Some(end)) = (left_a(up, j), up.verts.get(j)) else {
                            return false;
                        };
                        let [_, end_b] = shifted(end.uv, [0, upper_turns_b], periods);
                        let end_a = end_a + f64::from(turns) * period;
                        let way = [end_a - a, end_b - b];
                        anchor.opens_towards(s, way, sense, periods)
                            && up.opens_towards(j, [-way[0], -way[1]], sense, periods)
                    };
                    let (j, turns) = nearest_vertex(up, a, &opens)?;
                    let (end_a, end) = (left_a(up, j)?, up.verts.get(j)?);
                    let [_, end_b] = shifted(end.uv, [0, upper_turns_b], periods);
                    let end = [end_a + f64::from(turns) * period, end_b];
                    (
                        Cut {
                            a,
                            upper_a: a,
                            lower_start: Some(s),
                            upper_start: Some((j, turns)),
                            via: Vec::new(),
                        },
                        [[a, b], end],
                    )
                }
                None => (
                    Cut {
                        a,
                        upper_a: a,
                        lower_start: Some(s),
                        upper_start: None,
                        via: Vec::new(),
                    },
                    [[a, b], [a, b_high]],
                ),
            }
        } else {
            (
                Cut {
                    a,
                    upper_a: a,
                    lower_start: None,
                    upper_start: Some((s, 0)),
                    via: Vec::new(),
                },
                [[a, b_low], [a, b]],
            )
        };
        // A seam to a pole leaves its loop into the face: up from a lower
        // loop, down from an upper one (between two loops, the choice of
        // the upper vertex has seen to both ends).
        let opens = match (lower.is_some(), upper.is_some()) {
            (true, true) => true,
            (true, false) => anchor.opens_towards(s, [0.0, 1.0], sense, periods),
            (false, _) => anchor.opens_towards(s, [0.0, -1.0], sense, periods),
        };
        (opens && from.iter().chain(&to).all(|x| x.is_finite()) && !crosses_a_loop(from, to))
            .then_some(candidate)
    };
    let anchor = lower.or(upper);
    let mut cut: Option<Cut> = None;
    match anchor {
        None => {
            // From one end of the surface to the other, along the first
            // of a few meridians that no hole lies on. Without holes that
            // is the surface's own seam.
            let tries = if holes.is_empty() { 1 } else { SEAM_TRIES };
            for c in 0..tries {
                let a = a_low + period * c as f64 / tries as f64;
                let (from, to) = ([a, b_low], [a, b_high]);
                if from.iter().chain(&to).all(|x| x.is_finite()) && !crosses_a_loop(from, to) {
                    cut = Some(Cut {
                        a,
                        upper_a: a,
                        lower_start: None,
                        upper_start: None,
                        via: Vec::new(),
                    });
                    break;
                }
            }
        }
        Some(anchor) => {
            let n = anchor.verts.len();
            let tries = n.min(SEAM_TRIES);
            cut = (0..tries)
                .map(|c| c * n / tries)
                .find_map(|s| straight_from(anchor, s));
        }
    }
    // No straight seam: one in pieces, from loop to loop.
    if cut.is_none() {
        let search = Routes {
            param,
            lower,
            upper,
            holes: &holes,
            upper_turns_b,
            crosses_a_loop: &crosses_a_loop,
        };
        cut = search.cut().map_err(|error| TessError::Face {
            face,
            reason: error.into(),
        })?;
    }
    // Nor one in pieces: a straight seam from the far side of the loop it
    // starts on. A loop can run round the axis many times on its way (the
    // land of a thread winds up and back down, one helical edge after the
    // other); the vertices spread along it then all lie below other turns
    // of it, and the search in pieces, which lays the loops out only a
    // turn either way, finds no way past them either. Nothing of the loop
    // lies across the way up from its highest vertex (down from the
    // lowest of an upper loop), and the surface has no hole there.
    if cut.is_none()
        && let Some(anchor) = anchor
    {
        let mut extreme: Vec<usize> = (0..anchor.verts.len())
            .filter(|&s| anchor.verts.get(s).is_some_and(|v| v.free.is_none()))
            .collect();
        let height = |s: &usize| anchor.verts.get(*s).map_or(0.0, |v| get2(v.uv, 1));
        extreme.sort_by(|x, y| {
            let order = height(x).total_cmp(&height(y)).then(x.cmp(y));
            if lower.is_some() {
                order.reverse()
            } else {
                order
            }
        });
        cut = extreme
            .into_iter()
            .take(SEAM_TRIES)
            .find_map(|s| straight_from(anchor, s));
    }
    // Nor that: a seam in pieces with the loops laid out further round.
    // A hole that winds round the axis turns on its way up (the foot of a
    // thread swept along a helix and joined to a turned neck: the neck's
    // face has the circles at its ends and that foot as a hole) is in the
    // way of every straight seam, and the seam in pieces goes up to it
    // where it starts and on from where it ends, turns further round.
    // Where that is refused for its size, finer chords would only make it
    // larger: the face is refused with the reason, and asks for none.
    if cut.is_none() {
        let search = Routes {
            param,
            lower,
            upper,
            holes: &holes,
            upper_turns_b,
            crosses_a_loop: &crosses_a_loop,
        };
        cut = match search.cut_wide() {
            Ok(found) => found,
            Err(reason) => return unsupported(face, reason),
        };
    }
    let Some(cut) = cut else {
        // Chords too coarse may be what closes the way (two loops nearer
        // to each other than the tolerance): the face asks for finer ones
        // before this error stands.
        *starved = true;
        return unsupported(
            face,
            "a face around the axis of its surface with no way for a seam between its loops",
        );
    };

    let mut region = Region::default();
    let (lower_left, lower_right) = match (lower, cut.lower_start) {
        (Some(ring), Some(start)) => region.add_chain(ring, start, [0, 0], periods),
        _ => {
            let left = pole(param, cut.a, b_low, typical, face)?;
            let right = Bv {
                uv: [cut.a + period, b_low],
                ..left
            };
            let ends = (region.add(left), region.add(right));
            region.link(ends.0, ends.1, None);
            ends
        }
    };
    let (upper_left, upper_right) = match (upper, cut.upper_start) {
        (Some(ring), Some((start, turns))) => {
            region.add_chain(ring, start, [turns, upper_turns_b], periods)
        }
        _ => {
            let left = pole(param, cut.upper_a, b_high, typical, face)?;
            let right = Bv {
                uv: [cut.upper_a + period, b_high],
                ..left
            };
            let ends = (region.add(left), region.add(right));
            region.link(ends.0, ends.1, None);
            ends
        }
    };
    // The seam's pieces, through the loops on its way. Going up, the face
    // is on the right of the seam where the region starts and on the left
    // where it ends, and the face is on the left of its loops, which is
    // the right in `(a, b)` when they run clockwise there.
    let (mut from, mut twin_from) = (lower_left, lower_right);
    for via in &cut.via {
        let Some(ring) = rings.get(via.ring) else {
            continue;
        };
        let ends = region.add_split(ring, via, positive(sense), periods);
        region.seams.push(Seam {
            from,
            to: ends.enter,
            twin_from,
            twin_to: ends.twin_enter,
            shift: [period, 0.0],
        });
        (from, twin_from) = (ends.leave, ends.twin_leave);
    }
    region.seams.push(Seam {
        from,
        to: upper_left,
        twin_from,
        twin_to: upper_right,
        shift: [period, 0.0],
    });
    holes.retain(|(i, _)| cut.via.iter().all(|via| via.ring != *i));
    let mut outline = Region::default();
    outline.verts.clone_from(&region.verts);
    outline.segs.clone_from(&region.segs);
    outline.chords.clone_from(&region.chords);
    outline.seams.clone_from(&region.seams);
    for (i, ring) in holes {
        let turns = place(ring, periods, |p| outline.encloses(p)).unwrap_or_else(|| {
            region.doubt.get_or_insert(TessError::Face {
                face,
                reason: format!(
                    "its loops do not bound a region: loop {i} lies outside the region its \
                     other loops bound"
                ),
            });
            place_in_doubt(ring, periods, |p| outline.encloses(p))
        });
        region.add_ring(ring, turns, periods);
    }
    Ok(region)
}

/// How many copies of the loops, side by side around the axis, the search
/// for a seam in pieces lays out on either side of the one in the middle.
const ROUTE_TURNS: i32 = 1;

/// How many turns either way the search for a seam in pieces lays the
/// loops out at most when they run round the axis further than
/// [`ROUTE_TURNS`] reaches ([`Routes::cut_wide`]). A hole that winds 64
/// times round is a thread of 64 turns (an M10 thread 96 mm long, a
/// lead screw); each turn either way is one more copy of every loop.
const MOST_ROUTE_TURNS: i32 = 64;

/// How many points (vertices of the loops times their copies) that wider
/// layout may have at most: a triangulation of 262,144 points takes a few
/// tens of MB and well under a second (the face's own triangulations are
/// held to the same order by their work budget), and the thread of 64
/// turns at the display tolerance has a few hundred points per turn of
/// each loop.
const MOST_ROUTE_POINTS: usize = 1 << 18;

/// How many segment tests (a piece against the segments of the loops, and
/// against the pieces before it) the search in that wider layout may make
/// at most: about a second. Every piece is tested against every loop, so
/// the work grows as the square of the points; a face beyond it is
/// refused with [`WIDE_ROUTE_TOO_SLOW`].
const MOST_ROUTE_WORK: usize = 1 << 26;

/// Why a face is refused when [`MOST_ROUTE_WORK`] is not enough.
const WIDE_ROUTE_TOO_SLOW: &str = "a face around the axis of its surface whose loops wind round \
     it several times: the search for a seam between them took more work than it is allowed \
     (a coarser tolerance has fewer points to search)";

/// Whether `p` lies above (towards `+b` of) a loop that winds around `a`
/// and is moved by `tb` periods of `b`.
fn above(ring: &Ring, tb: i32, p: Uv, periods: [Option<f64>; 2]) -> bool {
    let [Some(period), _] = periods else {
        return false;
    };
    let [pa, pb] = p;
    let mut odd = false;
    for (i, v) in ring.verts.iter().enumerate() {
        let Some(w) = ring.next(i, periods) else {
            continue;
        };
        let around = ((pa - get2(v.uv, 0)) / period).round();
        if exceeds(around.abs(), 1e6) {
            return false;
        }
        // In range by the check above.
        let around = around as i32;
        for ta in around - 1..=around + 1 {
            let [a0, b0] = shifted(v.uv, [ta, tb], periods);
            let [a1, b1] = shifted(w.uv, [ta, tb], periods);
            if (a0 > pa) != (a1 > pa) && b0 + (pa - a0) / (a1 - a0) * (b1 - b0) < pb {
                odd = !odd;
            }
        }
    }
    odd
}

/// One loop a seam in pieces may start from, pass through or end on.
struct Station<'a> {
    ring: &'a Ring,
    /// Its number among the face's loops, for one that does not wind.
    hole: Option<usize>,
    /// The periods of `b` it is moved by.
    tb: i32,
}

/// A piece a seam may be made of: from vertex `leave` of station `from`
/// to vertex `enter` of station `to`, which lies `dt` periods of `a`
/// further than `from` does. A piece without one of the vertices starts
/// or ends on the end of the surface, straight below or above its other
/// end.
#[derive(Clone, Copy)]
struct Bridge {
    from: usize,
    to: usize,
    leave: Option<usize>,
    enter: Option<usize>,
    dt: i32,
    length: f64,
}

/// How a station was reached from the lower side.
#[derive(Clone, Copy)]
struct Reached {
    /// The bridge it was reached by; none for the station the search
    /// starts from.
    by: Option<usize>,
    /// The periods of `a` the station is moved by.
    turns: i32,
    piece: Option<[Uv; 2]>,
}

/// The search for a seam in pieces: from the lower winding loop (or the
/// lower end of the surface) to the upper one, each piece a straight
/// line between vertices of two loops that crosses nothing.
///
/// The loops are laid out a few times side by side and triangulated,
/// their segments as constraints. No edge of that triangulation crosses
/// a loop, so every edge between two different loops is a piece a seam
/// can use, and because the region between the loops is connected the
/// edges join the lower side to the upper. The shortest chain of them (in
/// pieces, then in length) is the seam. Every piece is still tested
/// against all loops and against the pieces before it, since the layout
/// is finite and a chain is put together from edges found in different
/// copies.
struct Routes<'a> {
    param: &'a Param<'a>,
    lower: Option<&'a Ring>,
    upper: Option<&'a Ring>,
    holes: &'a [(usize, &'a Ring)],
    upper_turns_b: i32,
    crosses_a_loop: &'a dyn Fn(Uv, Uv) -> bool,
}

impl Routes<'_> {
    /// The periods of `b` that bring a loop that does not wind between
    /// the winding loops (only a torus has such a period).
    fn hole_turns(&self, ring: &Ring, periods: [Option<f64>; 2]) -> Option<i32> {
        if get2(periods, 1).is_none() {
            return Some(0);
        }
        let vertex = ring.verts.iter().find(|v| v.free.is_none())?;
        [0, -1, 1, -2, 2].into_iter().find(|&tb| {
            let p = shifted(vertex.uv, [0, tb], periods);
            self.lower.is_none_or(|ring| above(ring, 0, p, periods))
                && self
                    .upper
                    .is_none_or(|ring| !above(ring, self.upper_turns_b, p, periods))
        })
    }

    /// Every piece a seam may be made of, ordered by the station it
    /// leaves and then by length; an error when the triangulation does
    /// not converge.
    fn bridges(
        &self,
        stations: &[Station],
        low_end: usize,
        high_end: usize,
        turns: i32,
    ) -> Result<Option<Vec<Bridge>>, &'static str> {
        let mut slow = false;
        let bridges = self.laid_out_bridges(stations, low_end, high_end, turns, &mut slow);
        if slow {
            return Err(SLOW_TRIANGULATION);
        }
        Ok(bridges)
    }

    /// [`Self::bridges`]; `slow` is set when the triangulation does not
    /// converge.
    fn laid_out_bridges(
        &self,
        stations: &[Station],
        low_end: usize,
        high_end: usize,
        turns: i32,
        slow: &mut bool,
    ) -> Option<Vec<Bridge>> {
        let periods = self.param.periods();
        // Parameters scaled by how fast the surface moves with them, so
        // that short edges are short in space.
        let mut scale = [0.0_f64; 2];
        for v in stations.iter().flat_map(|s| &s.ring.verts) {
            let (_, [da, db]) = self.param.derivatives(v.uv);
            let [sa, sb] = scale;
            scale = [sa.max(da.length()), sb.max(db.length())];
        }
        let scale = scale.map(|s| if s.is_finite() && s > 0.0 { s } else { 1.0 });

        struct Point {
            plane: P2,
            station: usize,
            vertex: usize,
            ta: i32,
            usable: bool,
        }
        let origin = stations.first()?.ring.verts.first()?.uv;
        let mut points: Vec<Point> = Vec::new();
        let mut offsets: Vec<usize> = Vec::with_capacity(stations.len());
        let (mut low, mut high) = (
            (f64::INFINITY, f64::INFINITY),
            (f64::NEG_INFINITY, f64::NEG_INFINITY),
        );
        for (station, s) in stations.iter().enumerate() {
            offsets.push(points.len());
            for ta in -turns..=turns {
                for (vertex, v) in s.ring.verts.iter().enumerate() {
                    let plane = to_plane(shifted(v.uv, [ta, s.tb], periods), origin, scale);
                    if !(plane.0.is_finite() && plane.1.is_finite()) {
                        return None;
                    }
                    low = (low.0.min(plane.0), low.1.min(plane.1));
                    high = (high.0.max(plane.0), high.1.max(plane.1));
                    points.push(Point {
                        plane,
                        station,
                        vertex,
                        ta,
                        usable: v.free.is_none(),
                    });
                }
            }
        }
        let count = points.len();
        let mut cdt = Cdt::new(low, high, count.checked_add(8)?).ok()?;
        // In an order that jumps around, as for the face itself.
        let mut stride = ((count as f64) * 0.618) as usize;
        let coprime = |mut a: usize, mut b: usize| {
            while b != 0 {
                (a, b) = (b, a % b);
            }
            a == 1
        };
        while stride > 1 && !coprime(stride, count) {
            stride -= 1;
        }
        let stride = stride.max(1);
        let mut id_of: Vec<Option<u32>> = vec![None; count];
        // Per vertex of the triangulation, the first usable point there.
        let mut point_of: Vec<Option<usize>> = Vec::new();
        for n in 0..count {
            let i = n.checked_mul(stride)? % count;
            let Some(point) = points.get(i) else {
                continue;
            };
            // A point too close to another to tell them apart is left out.
            let id = match cdt.insert_boundary(point.plane) {
                Ok(id) => id,
                Err(CdtError::TooSlow) => {
                    *slow = true;
                    return None;
                }
                Err(_) => continue,
            };
            if let Some(slot) = id_of.get_mut(i) {
                *slot = Some(id);
            }
            let Some(k) = id.checked_sub(FIRST_VERTEX).map(|k| k as usize) else {
                continue;
            };
            if point_of.len() <= k {
                point_of.resize(k + 1, None);
            }
            if let Some(slot) = point_of.get_mut(k)
                && slot.is_none()
                && point.usable
            {
                *slot = Some(i);
            }
        }
        // The loops' segments. One that cannot be made an edge (it
        // crosses another: chords too coarse) is left out; the pieces are
        // tested against the loops themselves anyway.
        let copies = usize::try_from(turns.checked_mul(2)?.checked_add(1)?).ok()?;
        for (station, s) in stations.iter().enumerate() {
            let n = s.ring.verts.len();
            let [wa, _] = s.ring.winding;
            let base = offsets.get(station).copied()?;
            for copy in 0..copies {
                for i in 0..n {
                    let next = if i + 1 < n {
                        Some(copy * n + i + 1)
                    } else {
                        // The loop closes in the copy it winds into.
                        let closing = i64::try_from(copy).ok()? + i64::from(wa);
                        usize::try_from(closing)
                            .ok()
                            .filter(|c| *c < copies)
                            .map(|c| c * n)
                    };
                    let Some(next) = next else { continue };
                    let ids = (
                        id_of.get(base + copy * n + i).copied().flatten(),
                        id_of.get(base + next).copied().flatten(),
                    );
                    if let (Some(p), Some(q)) = ids
                        && p != q
                        && cdt.constrain(p, q) == Err(CdtError::TooSlow)
                    {
                        *slow = true;
                        return None;
                    }
                }
            }
        }

        let mut bridges: Vec<Bridge> = Vec::new();
        let point_at = |v: u32| -> Option<&Point> {
            let k = v.checked_sub(FIRST_VERTEX)? as usize;
            points.get(point_of.get(k).copied().flatten()?)
        };
        for t in 0..cdt.triangle_count() {
            let Some(view) = cdt.triangle(t) else {
                continue;
            };
            let [x, y, z] = view.v;
            for (v, w) in [(x, y), (y, z), (z, x)] {
                let (Some(p), Some(q)) = (point_at(v), point_at(w)) else {
                    continue;
                };
                if p.station == q.station {
                    continue;
                }
                let length = (p.plane.0 - q.plane.0).phypot(p.plane.1 - q.plane.1);
                for (p, q) in [(p, q), (q, p)] {
                    bridges.push(Bridge {
                        from: p.station,
                        to: q.station,
                        leave: Some(p.vertex),
                        enter: Some(q.vertex),
                        dt: q.ta.saturating_sub(p.ta),
                        length,
                    });
                }
            }
        }
        // Where no loop winds, the surface ends in a point that every
        // loop sees from its lowest (or highest) vertex unless another
        // loop is in the way.
        let [_, (b_low, b_high)] = self.param.domain();
        let [_, sb] = scale;
        for (station, s) in stations.iter().enumerate() {
            let proper = || {
                s.ring
                    .verts
                    .iter()
                    .enumerate()
                    .filter(|(_, v)| v.free.is_none())
            };
            let b_of = |v: &Bv| get2(v.uv, 1);
            if self.lower.is_none()
                && let Some((i, v)) =
                    proper().min_by(|x, y| b_of(x.1).total_cmp(&b_of(y.1)).then(x.0.cmp(&y.0)))
            {
                bridges.push(Bridge {
                    from: low_end,
                    to: station,
                    leave: None,
                    enter: Some(i),
                    dt: 0,
                    length: ((b_of(v) - b_low) * sb).abs(),
                });
            }
            if self.upper.is_none()
                && let Some((i, v)) =
                    proper().max_by(|x, y| b_of(x.1).total_cmp(&b_of(y.1)).then(y.0.cmp(&x.0)))
            {
                bridges.push(Bridge {
                    from: station,
                    to: high_end,
                    leave: Some(i),
                    enter: None,
                    dt: 0,
                    length: ((b_high - b_of(v)) * sb).abs(),
                });
            }
        }
        let key = |b: &Bridge| (b.from, b.to, b.leave, b.enter, b.dt);
        bridges.sort_by(|x, y| {
            x.from
                .cmp(&y.from)
                .then(x.length.total_cmp(&y.length))
                .then(key(x).cmp(&key(y)))
        });
        bridges.dedup_by(|x, y| key(x) == key(y));
        Some(bridges)
    }

    /// The seam in pieces, if there is a way for one; an error when the
    /// triangulation of the loops does not converge.
    fn cut(&self) -> Result<Option<Cut>, &'static str> {
        self.cut_laid_out(ROUTE_TURNS)
    }

    /// The seam in pieces with the loops laid out as many turns either
    /// way as the longest of them runs round the axis, and one more: for
    /// a hole that winds round the axis several times on its way up (the
    /// foot of a thread of four turns, swept along a helix and joined to a
    /// turned neck), the seam goes up to the hole where it starts and on
    /// from where it ends, turns further round than [`ROUTE_TURNS`]
    /// reaches. Tried only when every other seam failed, so that a face
    /// meshed before is meshed the same.
    ///
    /// `Ok(None)` when no loop runs round further than the first layout
    /// already reached (it was laid out that wide: nothing new to try), or
    /// when the wider layout has no way either. An error, with the
    /// reason, when laying the loops out that far would be too much: more
    /// than [`MOST_ROUTE_TURNS`] either way, more than
    /// [`MOST_ROUTE_POINTS`] points, or the search's work beyond
    /// [`MOST_ROUTE_WORK`]. Finer chords do not help there.
    fn cut_wide(&self) -> Result<Option<Cut>, String> {
        let [Some(period), _] = self.param.periods() else {
            return Ok(None);
        };
        let mut span = 0.0_f64;
        let mut points = 0_usize;
        let rings = self
            .lower
            .into_iter()
            .chain(self.upper)
            .chain(self.holes.iter().map(|&(_, ring)| ring));
        for ring in rings {
            let (low, high) =
                ring.verts
                    .iter()
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), v| {
                        let a = get2(v.uv, 0);
                        (low.min(a), high.max(a))
                    });
            span = span.max(high - low);
            points = points.saturating_add(ring.verts.len());
        }
        let around = span / period;
        if !around.is_finite() {
            return Err("its loops are not finite".into());
        }
        // A loop that spans no more than one period was laid out wide
        // enough already: one turn either way covers it from anywhere.
        if around <= f64::from(ROUTE_TURNS) {
            return Ok(None);
        }
        let turns = around.ceil() + 1.0;
        if turns > f64::from(MOST_ROUTE_TURNS) {
            return Err(format!(
                "a face around the axis of its surface with a loop that winds round the \
                 axis {} times on its way (more than {MOST_ROUTE_TURNS}, the most a seam \
                 between its loops is searched for)",
                around.floor()
            ));
        }
        // In range by the checks above.
        let turns = turns as i32;
        let copies = usize::try_from(2 * turns + 1).unwrap_or(usize::MAX);
        let laid_out = points.saturating_mul(copies);
        if laid_out > MOST_ROUTE_POINTS {
            return Err(format!(
                "a face around the axis of its surface whose loops wind round it {turns} \
                 times with {points} points: the search for a seam between them would lay \
                 out {laid_out}, more than {MOST_ROUTE_POINTS} (a coarser tolerance has \
                 fewer)"
            ));
        }
        self.cut_laid_out(turns).map_err(str::to_string)
    }

    /// The seam in pieces with the loops laid out `turns` periods either
    /// way of the one in the middle.
    fn cut_laid_out(&self, turns: i32) -> Result<Option<Cut>, &'static str> {
        let periods = self.param.periods();
        let mut stations: Vec<Station> = Vec::new();
        let (mut source, mut target) = (None, None);
        if let Some(ring) = self.lower {
            source = Some(stations.len());
            stations.push(Station {
                ring,
                hole: None,
                tb: 0,
            });
        }
        if let Some(ring) = self.upper {
            target = Some(stations.len());
            stations.push(Station {
                ring,
                hole: None,
                tb: self.upper_turns_b,
            });
        }
        for &(index, ring) in self.holes {
            if let Some(tb) = self.hole_turns(ring, periods) {
                stations.push(Station {
                    ring,
                    hole: Some(index),
                    tb,
                });
            }
        }
        // The two ends of the surface come after the loops.
        let low_end = stations.len();
        let high_end = low_end + 1;
        let (source, target) = (source.unwrap_or(low_end), target.unwrap_or(high_end));
        let Some(bridges) = self.bridges(&stations, low_end, high_end, turns)? else {
            return Ok(None);
        };
        self.route(&stations, &bridges, source, target, turns > ROUTE_TURNS)
    }

    /// The shortest chain of `bridges` from station `source` to station
    /// `target`, as a seam.
    ///
    /// `wide`: the loops were laid out further round than [`ROUTE_TURNS`]
    /// ([`Self::cut_wide`]). The pieces of a seam may then lie turns apart:
    /// each new piece is tested against the copies of the pieces before it
    /// that lie where it does (from the extents of both in `a`), a piece
    /// longer round than a period is not used (an edge of the layout's
    /// triangulation between loops that are a period apart and more is no
    /// way past them; `crosses_a_loop` looks at the copies of the loops a
    /// period either side of a piece's start), and the work is held to
    /// [`MOST_ROUTE_WORK`]: an error beyond it. Otherwise the search is
    /// as it always was, and never an error.
    fn route(
        &self,
        stations: &[Station],
        bridges: &[Bridge],
        source: usize,
        target: usize,
        wide: bool,
    ) -> Result<Option<Cut>, &'static str> {
        let periods = self.param.periods();
        let Some(period_a) = get2(periods, 0) else {
            return Ok(None);
        };
        let [_, (b_low, b_high)] = self.param.domain();
        let high_end = stations.len() + 1;
        // What one test of a piece against the loops costs: every segment
        // of every loop, three copies of each (five times that on a torus).
        let per_test = stations
            .iter()
            .map(|s| s.ring.verts.len())
            .fold(0_usize, usize::saturating_add)
            .saturating_mul(if get2(periods, 1).is_some() { 15 } else { 3 });
        let mut work = 0_usize;

        // A piece in parameters, when the station it leaves is moved by
        // `turns` periods.
        let piece = |bridge: &Bridge, turns: i32| -> Option<[Uv; 2]> {
            let at = |station: usize, vertex: Option<usize>, turns: i32| -> Option<Uv> {
                let s = stations.get(station)?;
                Some(shifted(
                    s.ring.verts.get(vertex?)?.uv,
                    [turns, s.tb],
                    periods,
                ))
            };
            let leave = at(bridge.from, bridge.leave, turns);
            let enter = at(bridge.to, bridge.enter, turns.checked_add(bridge.dt)?);
            let ends = match (leave, enter) {
                (Some(p), Some(q)) => [p, q],
                (None, Some([a, b])) => [[a, b_low], [a, b]],
                (Some([a, b]), None) => [[a, b], [a, b_high]],
                (None, None) => return None,
            };
            ends.iter().flatten().all(|x| x.is_finite()).then_some(ends)
        };

        // Breadth first from the lower side: the fewest pieces, and among
        // those the short ones first.
        let mut reached: Vec<Option<Reached>> = vec![None; high_end + 1];
        let lower_turns = match self.lower.map(|ring| ring.winding) {
            Some([wa, _]) if wa < 0 => -1,
            _ => 0,
        };
        if let Some(slot) = reached.get_mut(source) {
            *slot = Some(Reached {
                by: None,
                turns: lower_turns,
                piece: None,
            });
        }
        let crosses_the_seam = |ends: [Uv; 2], from: usize, reached: &[Option<Reached>]| -> bool {
            let [p, q] = ends;
            let mut node = from;
            for _ in 0..reached.len() {
                let Some(Some(step)) = reached.get(node) else {
                    return false;
                };
                let (Some([c, d]), Some(by)) = (step.piece, step.by) else {
                    return false;
                };
                // The copies of the earlier piece a period either side of
                // it; laid out wide, those that lie where the new one
                // does, by the extents of both in `a` (no more than a
                // period each there, so a handful).
                let ks = if wide {
                    let (pa, qa, ca, da) = (get2(p, 0), get2(q, 0), get2(c, 0), get2(d, 0));
                    let from = ((pa.min(qa) - ca.max(da)) / period_a).floor() - 1.0;
                    let to = ((pa.max(qa) - ca.min(da)) / period_a).ceil() + 1.0;
                    if !(from.is_finite() && to.is_finite())
                        || from.abs() > 1e6
                        || to.abs() > 1e6
                        || to - from > 8.0
                    {
                        // Not a piece of a seam: taken as crossing.
                        return true;
                    }
                    // In range by the checks above.
                    (from as i32)..=(to as i32)
                } else {
                    -1..=1
                };
                for k in ks {
                    let (c, d) = (shifted(c, [k, 0], periods), shifted(d, [k, 0], periods));
                    if seam_blocked(p, q, c, d) {
                        return true;
                    }
                }
                let Some(bridge) = bridges.get(by) else {
                    return false;
                };
                node = bridge.from;
            }
            false
        };
        let mut queue = std::collections::VecDeque::from([source]);
        while let Some(node) = queue.pop_front() {
            if node == target {
                break;
            }
            let Some(Some(here)) = reached.get(node).copied() else {
                continue;
            };
            let first = bridges.partition_point(|b| b.from < node);
            for (index, bridge) in bridges.iter().enumerate().skip(first) {
                if bridge.from != node {
                    break;
                }
                if !matches!(reached.get(bridge.to), Some(None)) {
                    continue;
                }
                let Some(ends) = piece(bridge, here.turns) else {
                    continue;
                };
                let [p, q] = ends;
                if wide {
                    if (get2(p, 0) - get2(q, 0)).abs() > period_a {
                        continue;
                    }
                    work = work.saturating_add(per_test).saturating_add(reached.len());
                    if work > MOST_ROUTE_WORK {
                        return Err(WIDE_ROUTE_TOO_SLOW);
                    }
                }
                // (No cap on the pieces found to cross: a station is
                // queued once (it must be unreached), so each bridge is
                // tried at most once, and the bridges are the sides of a
                // triangulation of the stations' vertices (`bridges`: a
                // `Cdt` of `count` points, `count` the vertices times the
                // turns tried), at most three per point: the work is
                // proportional to the stations' vertices. A cap of 256
                // refused a pipe with ten holes at a fine chord, which has
                // more.)
                if crosses_the_seam(ends, node, &reached) || (self.crosses_a_loop)(p, q) {
                    continue;
                }
                let Some(turns) = here.turns.checked_add(bridge.dt) else {
                    return Ok(None);
                };
                if let Some(slot) = reached.get_mut(bridge.to) {
                    *slot = Some(Reached {
                        by: Some(index),
                        turns,
                        piece: Some(ends),
                    });
                    queue.push_back(bridge.to);
                }
            }
        }
        Ok(self.chain(stations, bridges, &reached, source, target))
    }

    /// The seam that [`Self::route`]'s search reached `target` by, back
    /// along the bridges from there to `source`.
    fn chain(
        &self,
        stations: &[Station],
        bridges: &[Bridge],
        reached: &[Option<Reached>],
        source: usize,
        target: usize,
    ) -> Option<Cut> {
        // Back from the upper side along the bridges that reached it.
        let mut chain: Vec<(Bridge, Reached)> = Vec::new();
        let mut node = target;
        for _ in 0..reached.len() {
            let step = reached.get(node).copied().flatten()?;
            let Some(by) = step.by else { break };
            let bridge = bridges.get(by).copied()?;
            chain.push((bridge, step));
            node = bridge.from;
        }
        if node != source || chain.is_empty() {
            return None;
        }
        chain.reverse();
        let mut cut = Cut {
            a: 0.0,
            upper_a: 0.0,
            lower_start: None,
            upper_start: None,
            via: Vec::new(),
        };
        let mut entered: Option<usize> = None;
        for (bridge, step) in &chain {
            let [[from_a, _], [to_a, _]] = step.piece?;
            if bridge.from == source {
                match bridge.leave {
                    Some(start) => cut.lower_start = Some(start),
                    None => cut.a = from_a,
                }
            } else {
                let station = stations.get(bridge.from)?;
                cut.via.push(Via {
                    ring: station.hole?,
                    turns: [step.turns.checked_sub(bridge.dt)?, station.tb],
                    enter: entered?,
                    leave: bridge.leave?,
                });
            }
            if bridge.to == target {
                match (bridge.enter, self.upper.map(|ring| ring.winding)) {
                    (Some(start), Some([wa, _])) => {
                        // `Region::add_chain` puts the left end of a loop
                        // that runs backwards a period before its start.
                        let turns = step.turns.checked_add(i32::from(wa < 0))?;
                        cut.upper_start = Some((start, turns));
                    }
                    _ => cut.upper_a = to_a,
                }
            }
            entered = bridge.enter;
        }
        Some(cut)
    }
}

/// A whole torus: a rectangle of one period by one period, cut along both
/// seams. All four corners are one point.
fn torus_region(
    param: &Param,
    period_a: f64,
    period_b: f64,
    holes: &[(usize, &Ring)],
    face: usize,
) -> Result<Region, TessError> {
    let periods = [Some(period_a), Some(period_b)];
    let [(low_a, _), (low_b, _)] = param.domain();
    // The seams: the surface's own, or, with holes, a circle of each
    // parameter that no hole reaches (`clear_of`).
    let (a, b) = if holes.is_empty() {
        (low_a, low_b)
    } else {
        match (
            clear_of(holes, 0, low_a, period_a),
            clear_of(holes, 1, low_b, period_b),
        ) {
            (Some(a), Some(b)) => (a, b),
            _ => {
                return unsupported(
                    face,
                    "a whole torus but for holes that leave no circle around its axis or \
                     around its tube clear of them for a seam",
                );
            }
        }
    };
    let corner = |uv: Uv| Bv {
        uv,
        pos: param.eval([a, b]),
        free: None,
        chord: None,
    };
    let mut region = Region::default();
    let c00 = region.add(corner([a, b]));
    let c10 = region.add(corner([a + period_a, b]));
    let c01 = region.add(corner([a, b + period_b]));
    let c11 = region.add(corner([a + period_a, b + period_b]));
    region.seams.push(Seam {
        from: c00,
        to: c01,
        twin_from: c10,
        twin_to: c11,
        shift: [period_a, 0.0],
    });
    region.seams.push(Seam {
        from: c00,
        to: c10,
        twin_from: c01,
        twin_to: c11,
        shift: [0.0, period_b],
    });
    // Each hole inside the square the seams bound, moved there by whole
    // periods.
    let mut outline = Region::default();
    outline.verts.clone_from(&region.verts);
    outline.seams.clone_from(&region.seams);
    for &(i, ring) in holes {
        let turns = place(ring, periods, |p| outline.encloses(p)).unwrap_or_else(|| {
            region.doubt.get_or_insert(TessError::Face {
                face,
                reason: format!(
                    "its loops do not bound a region: loop {i} lies outside the torus its \
                     seams open up"
                ),
            });
            place_in_doubt(ring, periods, |p| outline.encloses(p))
        });
        region.add_ring(ring, turns, periods);
    }
    Ok(region)
}

/// A value of parameter `k` (of period `period`, counted from `low`)
/// whose circle on the surface no loop of `holes` reaches: the middle of
/// the widest gap between the stretches of that parameter the loops
/// span, when there is one. A loop that does not wind lies within the
/// stretch between its least and its greatest value of the parameter, and
/// so does every segment between its points.
///
/// A stretch may run past the end of the parameter's range and on round
/// the circle, over the stretches that start before it: random design
/// 307 (2026-12-08), a torus whose loop around a dent spans 351° of the
/// tube from 183° on, with a small hole at 32° to 55°. No gap starts
/// before that stretch ends a period on: counted from the end of the
/// small hole, the seam went through the dent's loop, and the face could
/// not be meshed.
fn clear_of(holes: &[(usize, &Ring)], k: usize, low: f64, period: f64) -> Option<f64> {
    if !(period.is_finite() && period > 0.0) {
        return None;
    }
    // Each loop's stretch, its start brought into [0, period).
    let mut spans: Vec<(f64, f64)> = Vec::with_capacity(holes.len());
    for (_, ring) in holes {
        let values = ring.verts.iter().map(|v| get2(v.uv, k));
        let (least, most) = values.fold((f64::INFINITY, f64::NEG_INFINITY), |(l, m), x| {
            (l.min(x), m.max(x))
        });
        let length = most - least;
        if !(length.is_finite() && length < period) {
            return None;
        }
        let start = (least - low).rem_euclid(period);
        spans.push((start, start + length));
    }
    spans.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.total_cmp(&y.1)));
    // Merged into runs, round the circle: the gap after each run up to
    // the next one's start (the last one's up to the first's, a period
    // on).
    let mut runs: Vec<(f64, f64)> = Vec::with_capacity(spans.len());
    for (start, end) in spans {
        match runs.last_mut() {
            Some(run) if start <= run.1 => run.1 = run.1.max(end),
            _ => runs.push((start, end)),
        }
    }
    let first = runs.first().copied()?;
    // How far the last run (the one that ends last) reaches round the
    // circle into the first runs, a period on.
    let wrapped = runs
        .last()
        .map_or(f64::NEG_INFINITY, |last| last.1 - period);
    let mut best: Option<(f64, f64)> = None;
    for (n, run) in runs.iter().enumerate() {
        let next = runs.get(n + 1).map_or(first.0 + period, |next| next.0);
        let from = run.1.max(wrapped);
        let gap = next - from;
        if positive(gap) && best.is_none_or(|(g, _)| gap > g) {
            best = Some((gap, from + 0.5 * gap));
        }
    }
    best.map(|(_, middle)| low + middle.rem_euclid(period))
}

/// Grid cells for a turn of `sweep` radians at `radius`, as for an arc
/// but never more than a quarter turn each: a closed surface must keep
/// some volume however coarse the tolerance.
fn arc_cells(
    radius: f64,
    sweep: f64,
    tolerance: f64,
    params: &TessParams,
    face: usize,
) -> Result<u32, TessError> {
    let least = (sweep.abs() / FRAC_PI_2 - 1e-9).ceil().max(1.0);
    if exceeds(least, f64::from(params.max_segments) * 8.0) {
        return Err(TessError::TooFine {
            patch: face,
            needed_segments: least,
            max_segments: params.max_segments,
        });
    }
    if !positive(radius) {
        // In range by the check above.
        return Ok(least as u32);
    }
    let with_tolerance = TessParams {
        chordal_tolerance: tolerance,
        ..*params
    };
    let cells = arc_segments(radius, sweep, &with_tolerance).map_err(|e| match e {
        TessError::TooFine {
            needed_segments,
            max_segments,
            ..
        } => TessError::TooFine {
            patch: face,
            needed_segments,
            max_segments,
        },
        other => other,
    })?;
    // In range by the check above.
    Ok(cells.max(least as u32))
}

/// The cells of a grid over a sphere or a torus, in `u` (around the axis)
/// and in `v`, from what each direction needs (`cells_u`, `cells_v`,
/// given the parameters to size by).
///
/// With the angle criterion, a cell of the grid is cut in two along a
/// diagonal, over which the surface's normal turns by both of its sides
/// at once: about `√(tu² + tv²)` for turns `tu` and `tv` along them (the
/// normal of either surface turns by at most `du` around the axis, by
/// `dv` along a meridian, and the two turns are square to each other).
/// Each side held to the angle, the diagonal was not, and the refinement
/// cut every diagonal of the grid. So `v` gets what `u` leaves of the
/// angle: `tv = √(angle² − tu²)`, with `u` held to `angle / √2` where it
/// needs more (otherwise, as before, its own count: the chordal
/// tolerance usually asks for more cells around a ring than the angle
/// does).
///
/// A side shorter than the floor (`ANGLE_FLOOR` tolerances) is not held
/// to the angle, and `cells_v` leaves the angle out where the side across
/// would be that short (a fillet thinner than the tolerance: two cells
/// across the tube). But the diagonal is as long as the side around the
/// axis (`radius_u` times the step in `u`) and, where that is not below
/// the floor, is held to the angle: it turned by the tube's whole
/// crossing and the refinement cut it until its length around was below
/// the floor, a dozen points per cell. There `v` gets the cells the angle
/// asks for, floor or no floor (`span_v / tv`, as many as the angle
/// gives a whole turn at most, and no more than the grid's limit): a
/// count of the angle alone, not of a length.
fn both_ways(
    cells_u: impl Fn(&TessParams) -> Result<u32, TessError>,
    cells_v: impl Fn(&TessParams) -> Result<u32, TessError>,
    (radius_u, span_u): (f64, f64),
    span_v: f64,
    params: &TessParams,
) -> Result<(u32, u32), TessError> {
    let Some(angle) = params.max_angle else {
        return Ok((cells_u(params)?, cells_v(params)?));
    };
    let mut nu = cells_u(params)?;
    let mut turn_u = span_u.abs() / f64::from(nu.max(1));
    let most = angle * std::f64::consts::FRAC_1_SQRT_2;
    if turn_u > most {
        nu = cells_u(&TessParams {
            max_angle: Some(most),
            ..*params
        })?;
        turn_u = span_u.abs() / f64::from(nu.max(1));
    }
    let left = (angle * angle - turn_u * turn_u).max(0.0).sqrt().max(most);
    let mut nv = cells_v(&TessParams {
        max_angle: Some(left),
        ..*params
    })?;
    let side_u = radius_u.abs() * turn_u;
    let by_angle = (span_v.abs() / left - 1e-9).ceil();
    let limit = f64::from(params.max_segments);
    if side_u >= crate::ANGLE_FLOOR * params.chordal_tolerance
        && by_angle > f64::from(nv)
        && by_angle <= limit
    {
        // In range by the check above.
        nv = by_angle as u32;
    }
    Ok((nu, nv))
}

/// How many grid cells the box `low..high` of the surface's own `(u, v)`
/// needs in each direction for a cell of the grid, cut in two triangles,
/// to be within the tolerance of the surface: by the arc for the analytic
/// kinds, by bounds on the second derivatives for a Bézier patch (its
/// control net's, over the whole patch) and for a spline surface (proven
/// ones over the box, part by part, [`spline_parts`], with the travel of
/// the first derivative across parts narrower than a cell,
/// [`spline_grid`]; until 2026-10-14 sampled second differences times
/// 1.5, which promised nothing), at most as many cells as a square grid
/// of `max_segments` a side ([`grid_within`]). The triangles
/// are not all cells of the grid: those along the boundary are not, and
/// grid points too near the boundary are left out. So every triangle is
/// measured afterwards all the same.
fn seed_cells(
    surface: &Surface,
    closure: &Closure,
    low: (f64, f64),
    high: (f64, f64),
    params: &TessParams,
    face: usize,
) -> Result<(u32, u32), TessError> {
    let tolerance = params.chordal_tolerance;
    let (span_u, span_v) = (high.0 - low.0, high.1 - low.1);
    // On a surface curved in both directions a grid cell sags in u and in
    // v at once, and inside a triangle the two add up. Giving each
    // direction half the tolerance keeps their sum within it.
    let half = tolerance / 2.0;
    let from_second_derivatives = |muu: f64, muv: f64, mvv: f64| -> Result<(u32, u32), TessError> {
        // Filip, Magedson & Markot, "Surface algorithms using bounds on
        // derivatives" (CAGD 3, 1986): linear interpolation over a right
        // triangle with legs `h` in parameter space deviates by at most
        // `(Muu + 2 Muv + Mvv) h² / 8`.
        let per_unit = ((muu + 2.0 * muv + mvv) / (8.0 * tolerance)).sqrt();
        let (nu, nv) = ((per_unit * span_u).ceil(), (per_unit * span_v).ceil());
        // At most as many cells as a square grid at the limit has
        // (`grid_within`), however they are shared out between the sides.
        let (nu, nv) =
            grid_within(nu, nv, f64::from(params.max_segments)).map_err(|needed_segments| {
                TessError::TooFine {
                    patch: face,
                    needed_segments,
                    max_segments: params.max_segments,
                }
            })?;
        // In range by the check above: `grid_within` keeps each within a `u32`.
        Ok(((nu as u32).max(1), (nv as u32).max(1)))
    };
    match surface {
        Surface::Plane(_) => Ok((1, 1)),
        Surface::Cylinder(c) => Ok((arc_cells(c.radius(), span_u, tolerance, params, face)?, 1)),
        Surface::Cone(c) => {
            let slope = c.half_angle().ptan();
            let radius = (c.radius() + low.1 * slope)
                .abs()
                .max((c.radius() + high.1 * slope).abs());
            Ok((arc_cells(radius, span_u, tolerance, params, face)?, 1))
        }
        Surface::Sphere(s) => {
            let widest = if low.1 <= 0.0 && high.1 >= 0.0 {
                1.0
            } else {
                low.1.pcos().max(high.1.pcos()).max(0.0)
            };
            both_ways(
                |p| arc_cells(s.radius() * widest, span_u, half, p, face),
                |p| arc_cells(s.radius(), span_v, half, p, face),
                (s.radius() * widest, span_u),
                span_v,
                params,
            )
        }
        Surface::Torus(t) => {
            let (major, minor) = t.radii();
            both_ways(
                |p| arc_cells(major + minor, span_u, half, p, face),
                |p| arc_cells(minor, span_v, half, p, face),
                (major + minor, span_u),
                span_v,
                params,
            )
        }
        Surface::Bezier(b) => {
            let (muu, muv, mvv) = b.second_derivative_bounds();
            from_second_derivatives(muu, muv, mvv)
        }
        Surface::Nurbs(spline) => {
            let parts = spline_parts(spline, closure, low, high).unwrap_or_default();
            let periods = closure.wrap.map(|w| w.map(|(from, to)| to - from));
            let (nu, nv) = spline_grid(
                &parts,
                (span_u, span_v),
                tolerance,
                (periods[0], periods[1]),
            )
            .and_then(|(nu, nv)| grid_within(nu, nv, f64::from(params.max_segments)))
            .map_err(|needed_segments| TessError::TooFine {
                patch: face,
                needed_segments,
                max_segments: params.max_segments,
            })?;
            // In range: `grid_within` keeps each count within a `u32`.
            Ok(((nu as u32).max(1), (nv as u32).max(1)))
        }
    }
}

/// The cells of the grid over a face on a spline surface, in u and in v:
/// whole numbers whose product is at most `limit²` (as many as a square
/// grid of `limit` by `limit`), or as an error the side of the square
/// grid of as many cells as would be needed.
///
/// `(a, b)` are `(Muu + Muv, Mvv + Muv)` from bounds on the second
/// derivatives over the face's box, which is `span` wide. Over a right
/// triangle with legs `hu` and `hv` along the parameters a surface is
/// within `(Muu hu² + 2 Muv hu hv + Mvv hv²) / 8` of the plane through
/// its corners (Filip, Magedson & Markot 1986, as for a Bézier patch
/// above), and `2 hu hv ≤ hu² + hv²`, so the cells do when
///
/// `a hu² + b hv² ≤ 8 × tolerance`.
///
/// Each parameter gets half of that: `a hu² = b hv² = 4 × tolerance`. A
/// surface far more curved one way than the other is then not as fine
/// both ways as its tighter direction asks (the wall an extruded spline
/// sweeps is straight along the sweep: one cell), and the cells are
/// never more than with one step for both, the geometric mean against
/// the arithmetic one.
///
/// The limit is on the cells, not on either side (since 2026-10-31): a
/// face long one way and narrow the other (a loft through sections of a
/// thousand waves, a few sections high) needs thousands of cells along
/// it and a few across, far fewer than a square grid at the limit. Until
/// then each side was held to `limit`, and such a face was refused
/// although its mesh was small.
#[cfg(test)]
fn spline_cells(
    (a, b): (f64, f64),
    (span_u, span_v): (f64, f64),
    tolerance: f64,
    limit: f64,
) -> Result<(f64, f64), f64> {
    let (nu, nv) = spline_counts((a, b), (span_u, span_v), tolerance);
    grid_within(nu, nv, limit)
}

/// The cells of [`spline_cells`] before the limit.
pub(crate) fn spline_counts(
    (a, b): (f64, f64),
    (span_u, span_v): (f64, f64),
    tolerance: f64,
) -> (f64, f64) {
    let cells = |bound: f64, span: f64, share: f64| (bound / share).sqrt() * span;
    let even = 4.0 * tolerance;
    (cells(a, span_u, even).ceil(), cells(b, span_v, even).ceil())
}

/// The cells of the grid over a spline face whose box is `span` wide,
/// from the bounds of its parts (`spline_parts`; none: no bound), before
/// the limit: those of the largest bounds, or fewer where the parts
/// narrower than the cells allow it ([`bounds_for_step`]). A grid is
/// taken only when the bounds for its own step ask for no more cells
/// than it has; a few rounds look for the coarsest, the first being the
/// grid of the largest bounds, which always holds. Infinite counts when
/// there is no bound, which ends as too fine.
fn spline_grid(
    parts: &[PartBound],
    span: (f64, f64),
    tolerance: f64,
    periods: (Option<f64>, Option<f64>),
) -> Result<(f64, f64), f64> {
    if parts.is_empty() {
        return Err(f64::INFINITY);
    }
    let counts = |step: (f64, f64)| {
        let (muu, muv, mvv) = bounds_for_step(parts, step, periods);
        spline_counts((muu + muv, mvv + muv), span, tolerance)
    };
    let step_of = |(nu, nv): (f64, f64)| (span.0 / nu.max(1.0), span.1 / nv.max(1.0));
    // The bounds of a step that no part is narrower than are the largest.
    let mut held = counts((0.0, 0.0));
    if !(held.0.is_finite() && held.1.is_finite()) {
        return Ok(held);
    }
    let mut trial = counts(step_of(held));
    for _ in 0..8 {
        let finer = |a: (f64, f64), b: (f64, f64)| a.0 <= b.0 && a.1 <= b.1;
        if !(trial.0.is_finite() && trial.1.is_finite()) || finer(held, trial) {
            break;
        }
        let needed = counts(step_of(trial));
        if finer(needed, trial) {
            held = trial;
            trial = needed;
        } else {
            // Between the two: no coarser than what it asks, no finer
            // than what holds.
            trial = (
                trial.0.max(needed.0).min(held.0),
                trial.1.max(needed.1).min(held.1),
            );
        }
    }
    Ok(held)
}

/// `(nu, nv)` when the grid of `nu` by `nv` cells (each at least one) has
/// at most `limit²` cells, else the side of a square grid of as many
/// (`√(nu nv)`), infinite for counts that are not numbers. A count
/// beyond `u32::MAX` (possible only for a limit above 65535) is refused
/// the same way, so the counts within it fit a `u32`.
fn grid_within(nu: f64, nv: f64, limit: f64) -> Result<(f64, f64), f64> {
    let most = limit * limit;
    let all = nu.max(1.0) * nv.max(1.0);
    // Each count a `u32` (for a limit above 65535 its square is not).
    let fits = f64::from(u32::MAX);
    // (Negated comparison: a count that is not a number is over the limit.)
    if !(nu >= 0.0 && nv >= 0.0 && all <= most && nu <= fits && nv <= fits) {
        let side = all.sqrt();
        return Err(if side.is_nan() { f64::INFINITY } else { side });
    }
    Ok((nu, nv))
}

/// The least part of a knot span a patch is cut down to before its
/// derivatives are bounded: the differences of control points that the
/// bounds are made of lose their digits on a patch much narrower.
const LEAST_PART: f64 = 1.0 / 16.0;

// The bounds of a patch, and how far its derivatives travel, are
// `craft3d_geom::span_bounds`'s (moved there on 2026-11-17, unchanged), so
// that a spline surface keeps those of its whole spans
// (`NurbsSurface::whole_span_bounds`).
pub(crate) use craft3d_geom::span_bounds::{
    second_bounds as patch_second_bounds, travel as patch_travel,
};

/// The stretches of `low..high` as they lie in the range `from..to` of a
/// parameter: the one stretch within the range, or, when the surface
/// closes in this parameter (`wrap`), the stretches of each turn brought
/// back into the range.
fn stretches(
    low: f64,
    high: f64,
    (from, to): (f64, f64),
    wrap: Option<(f64, f64)>,
) -> Vec<(f64, f64)> {
    let whole = vec![(from, to)];
    let period = to - from;
    if !(low.is_finite() && high.is_finite() && period.is_finite() && period > 0.0) {
        return whole;
    }
    if wrap.is_none() {
        let (a, b) = (low.max(from), high.min(to));
        return if b > a { vec![(a, b)] } else { whole };
    }
    let (first, last) = (
        ((low - from) / period).floor(),
        ((high - from) / period).floor(),
    );
    // More than a turn and a bit: all of it.
    if exceeds(last - first, 2.0) || exceeds(high - low, period) {
        return whole;
    }
    let mut parts = Vec::new();
    let mut turn = first;
    while turn <= last {
        let start = from + turn * period;
        let (a, b) = (
            low.max(start) - turn * period,
            high.min(start + period) - turn * period,
        );
        if b > a {
            parts.push((a.max(from), b.min(to)));
        }
        turn += 1.0;
    }
    if parts.is_empty() { whole } else { parts }
}

/// Upper bounds `(Muu, Muv, Mvv)` on the lengths of the second partial
/// derivatives of a spline surface over the box `low..high` of its
/// parameters: proven ones, not sampled. The surface is a rational Bézier
/// patch on each of its knot spans (`NurbsSurface::bezier_spans`); each
/// patch the box reaches is cut down to the part the box covers, and the
/// derivatives of that part are bounded from its control net
/// (`RationalBezierPatch::derivative_bounds`: the hull of the net bounds
/// the patch and its weights). The bound is the largest over the parts.
///
/// A part is never cut narrower than [`LEAST_PART`] of its span; a wider
/// part bounds a narrower one. Each part is bounded in
/// [`craft3d_geom::span_bounds::HALVINGS`] rounds of halves, which brings
/// the bound nearer to the surface. Infinite when no bound is found (a
/// span that cannot be split out), which ends as `TessError::TooFine`.
#[cfg(test)]
fn spline_second_bounds(
    surface: &craft3d_geom::NurbsSurface,
    closure: &Closure,
    low: (f64, f64),
    high: (f64, f64),
) -> (f64, f64, f64) {
    let Some(parts) = spline_parts(surface, closure, low, high) else {
        return (f64::INFINITY, f64::INFINITY, f64::INFINITY);
    };
    parts.iter().fold((0.0, 0.0, 0.0), |(uu, uv, vv), part| {
        (uu.max(part.uu), uv.max(part.uv), vv.max(part.vv))
    })
}

/// What [`spline_parts`] bounds over one part of a face's box: a knot
/// span of the surface, or the part of one the box covers.
#[derive(Clone, Copy, Debug)]
struct PartBound {
    /// Bounds on the lengths of the second partial derivatives.
    uu: f64,
    uv: f64,
    vv: f64,
    /// Where the part starts and how wide it is, in the surface's `u`
    /// and `v`.
    start: (f64, f64),
    width: (f64, f64),
    /// Bounds on how far `∂/∂u` travels as `u` crosses the part, along
    /// any segment through it (`∫ |∂²S/∂u²| du`, whatever `v` does on the
    /// way: a side, a diagonal or a line through a triangle), and the same
    /// for `∂/∂v` and `v`: `Σ_k max_j |ΔQ_kj|` over the differences of the
    /// Bézier net `Q` of that derivative ([`patch_travel`]). Infinite for
    /// a rational patch.
    travel: (f64, f64),
    /// Whether the knot span the part is of is slim in `u`, in `v`
    /// ([`SLIM`]): only there are the B-spline's nets and the travel
    /// asked.
    slim: (bool, bool),
}

/// A knot span narrower than this part of the surface's range in a
/// parameter is slim: the differences of its Bézier net's control points
/// are near rounding (their second differences are about `w²` times the
/// second derivative against rounding of the coordinates, so at a
/// millionth of the range rounding is already a few ten-thousandths of
/// what they bound), and its bounds are asked of what keeps its digits
/// (`net_second_bounds`, `PartBound::travel`). The spans of ordinary
/// splines, a hundredth or a thousandth of the range, are not, and keep
/// the grid they had.
const SLIM: f64 = 1e-6;

/// Bounds on the second derivatives of a spline surface over the parts
/// of the box `low..high`, as `spline_second_bounds` describes (a test
/// helper that takes their largest), with what else a part needs; `None` when no
/// bound is found.
fn spline_parts(
    surface: &craft3d_geom::NurbsSurface,
    closure: &Closure,
    low: (f64, f64),
    high: (f64, f64),
) -> Option<Vec<PartBound>> {
    let spans = surface.bezier_spans_shared().ok()?;
    let (domain_u, domain_v) = surface.domain();
    let [wrap_u, wrap_v] = closure.wrap;
    let across_u = stretches(low.0, high.0, domain_u, wrap_u);
    let across_v = stretches(low.1, high.1, domain_v, wrap_v);
    // The part `0..1` of a span that a stretch covers, at least
    // `LEAST_PART` wide; whole when it is all but whole.
    let part = |span: (f64, f64), stretch: (f64, f64)| -> Option<(f64, f64)> {
        let width = span.1 - span.0;
        let (a, b) = (stretch.0.max(span.0), stretch.1.min(span.1));
        if !(b > a && width > 0.0) {
            return None;
        }
        let (mut s0, mut s1) = ((a - span.0) / width, (b - span.0) / width);
        if s1 - s0 < LEAST_PART {
            s0 = (0.5 * (s0 + s1 - LEAST_PART)).clamp(0.0, 1.0 - LEAST_PART);
            s1 = s0 + LEAST_PART;
        }
        const ALL_BUT: f64 = 1e-9;
        Some((
            if s0 < ALL_BUT { 0.0 } else { s0 },
            if s1 > 1.0 - ALL_BUT { 1.0 } else { s1 },
        ))
    };
    // The bounds of many whole spans are made on threads of their own
    // first (`NurbsSurface::make_whole_span_bounds`), then found below.
    let whole = |range: (f64, f64), across: &[(f64, f64)]| {
        across
            .iter()
            .any(|&stretch| part(range, stretch) == Some((0.0, 1.0)))
    };
    let wholes: Vec<usize> = spans
        .iter()
        .enumerate()
        .filter(|(_, span)| whole(span.u, &across_u) && whole(span.v, &across_v))
        .map(|(index, _)| index)
        .collect();
    surface.make_whole_span_bounds(&wholes);
    let mut parts = Vec::new();
    for (index, span) in spans.iter().enumerate() {
        for &stretch_u in &across_u {
            let Some((s0, s1)) = part(span.u, stretch_u) else {
                continue;
            };
            for &stretch_v in &across_v {
                let Some((t0, t1)) = part(span.v, stretch_v) else {
                    continue;
                };
                let width = (
                    (span.u.1 - span.u.0) * (s1 - s0),
                    (span.v.1 - span.v.0) * (t1 - t0),
                );
                // A whole span's bounds are kept with the surface
                // (`NurbsSurface::whole_span_bounds`, the same numbers);
                // a part's are made here.
                let whole = (s0, s1, t0, t1) == (0.0, 1.0, 0.0, 1.0);
                let kept = whole.then(|| surface.whole_span_bounds(index)).flatten();
                let (travel, second) = match kept {
                    Some(kept) => (kept.travel, kept.second),
                    None => {
                        // The patch over `s0..s1` by `t0..t1`.
                        let mut patch = span.patch.clone();
                        if s0 > 0.0 {
                            patch = patch.split_u(s0).1;
                        }
                        if s1 < 1.0 {
                            patch = patch.split_u((s1 - s0) / (1.0 - s0)).0;
                        }
                        if t0 > 0.0 {
                            patch = patch.split_v(t0).1;
                        }
                        if t1 < 1.0 {
                            patch = patch.split_v((t1 - t0) / (1.0 - t0)).0;
                        }
                        (
                            patch_travel(&patch, width),
                            patch_second_bounds(patch, width),
                        )
                    }
                };
                let (mut uu, mut uv, mut vv) = second?;
                // A span slim beside the surface's range (`SLIM`): its
                // Bézier net's differences are rounding, so the bound of
                // the B-spline's own derivative nets over the whole span
                // is taken where it is lower (`net_second_bounds`). Other
                // spans keep their Bézier bounds, and their grids.
                let slim = (
                    span.u.1 - span.u.0 < SLIM * (domain_u.1 - domain_u.0),
                    span.v.1 - span.v.0 < SLIM * (domain_v.1 - domain_v.0),
                );
                if (slim.0 || slim.1)
                    && let Some((nu, nuv, nv)) = net_second_bounds(surface, span.u, span.v)
                {
                    (uu, uv, vv) = (uu.min(nu), uv.min(nuv), vv.min(nv));
                }
                parts.push(PartBound {
                    uu,
                    uv,
                    vv,
                    start: (
                        span.u.0 + (span.u.1 - span.u.0) * s0,
                        span.v.0 + (span.v.1 - span.v.0) * t0,
                    ),
                    width,
                    travel,
                    slim,
                });
            }
        }
    }
    (!parts.is_empty()).then_some(parts)
}

/// Bounds on the second derivatives that a grid of cells `step` wide
/// may go by, from the bounds of the parts (`spline_parts`); `periods`
/// are those of the parameters the surface closes in.
///
/// Along a segment of a cell (a side, its diagonal, or a line from a
/// corner through a triangle to the side across, which is how the bound of
/// Filip, Magedson and Markot reaches a triangle's inside), the distance of
/// the surface from the chord is at most a quarter of the segment's length
/// in the parameters times `∫ |e''|` along it (the interpolation error `e`
/// vanishes at both ends, and `|e(x)| ≤ ∫ G(x, t) |e''(t)| dt` with Green's
/// function `G ≤ h/4`). Of `e''`, the part `du² S_uu` integrates, over the
/// stretch of the segment in a part, to at most `|du|` times the part's
/// travel (`PartBound::travel`, which holds whatever `v` does on the way),
/// and over the parts as wide as the cell or wider to what `Muu` gives;
/// the parts `dv² S_vv` and `2 du dv S_uv` likewise with the travel in `v`
/// and with `Muv`. With `h` the cell's width in `u`, the `u` share of a
/// cell holds when
///
/// `h²/8 × (2 Muu(wide) + 2 Σ travel(narrow parts in the cell) / h)`
///
/// is within its share of the tolerance. Narrow parts are those narrower
/// than the cell and of a slim span ([`SLIM`]); every other part counts as
/// wide. A narrow part that meets a cell
/// starts less than `h` before it, so the sum is at most the largest sum
/// over the narrow parts that start within `2h` of each other (the parts
/// of every row of `v` together, wherever the cell lies), which is what
/// is used here when it gives a lower bound on `uu` than the largest of
/// all; the same for `vv`. A span far narrower than its neighbours has
/// control points within rounding of each other and a second derivative
/// bounded a thousand times above the surface's (the joints of the
/// pieces of a loft's sections, reparametrised to degree twelve, that
/// nearly meet: the wavy-vase Jig, 2026-10-31), while how far its
/// derivative travels is a difference of first differences, which keeps
/// its digits. Where no part is narrow the bounds are the largest, as
/// before 2026-10-31: the grids of surfaces without slim spans are the
/// ones they were.
fn bounds_for_step(
    parts: &[PartBound],
    step: (f64, f64),
    periods: (Option<f64>, Option<f64>),
) -> (f64, f64, f64) {
    let along = |second: fn(&PartBound) -> f64,
                 start: fn(&PartBound) -> f64,
                 width: fn(&PartBound) -> f64,
                 travel: fn(&PartBound) -> f64,
                 slim: fn(&PartBound) -> bool,
                 h: f64,
                 period: Option<f64>| {
        let (mut all, mut wide) = (0.0_f64, 0.0_f64);
        let mut narrow: Vec<(f64, f64)> = Vec::new();
        for part in parts {
            all = all.max(second(part));
            if width(part) < h && slim(part) {
                narrow.push((start(part), travel(part)));
            } else {
                wide = wide.max(second(part));
            }
        }
        if narrow.is_empty() || h.is_nan() || h <= 0.0 {
            return all;
        }
        // Across the seam of a closed parameter, the parts of the start
        // of the range follow those of its end.
        if let Some(period) = period.filter(|p| p.is_finite() && *p > 0.0) {
            let again: Vec<(f64, f64)> = narrow.iter().map(|&(a, t)| (a + period, t)).collect();
            narrow.extend(again);
        }
        narrow.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
        // The largest sum of travels over starts within 2h: two pointers.
        let (mut most, mut sum, mut first) = (0.0_f64, 0.0_f64, 0_usize);
        for (last, &(at, travel)) in narrow.iter().enumerate() {
            sum += travel;
            while let Some(&(early, gone)) = narrow.get(first) {
                if first < last && early < at - 2.0 * h {
                    sum -= gone;
                    first += 1;
                } else {
                    break;
                }
            }
            most = most.max(sum);
        }
        let by_travel = 2.0 * wide + 2.0 * most / h;
        // (A bound that is not a number is not lower.)
        if by_travel < all { by_travel } else { all }
    };
    let uu = along(
        |p| p.uu,
        |p| p.start.0,
        |p| p.width.0,
        |p| p.travel.0,
        |p| p.slim.0,
        step.0,
        periods.0,
    );
    let vv = along(
        |p| p.vv,
        |p| p.start.1,
        |p| p.width.1,
        |p| p.travel.1,
        |p| p.slim.1,
        step.1,
        periods.1,
    );
    let uv = parts.iter().fold(0.0_f64, |m, p| m.max(p.uv));
    (uu, uv, vv)
}

/// The knot span `k` (`degree <= k < count`) that is exactly `lo..hi`:
/// `knots[k] == lo` and `knots[k + 1] == hi`, or `None`. Found from its
/// start, the last knot equal to `lo` (a repeated knot gives spans of
/// no width before it), and checked at both ends, so a span one or two
/// units in the last place wide is never taken for its neighbour.
fn knot_span(knots: &[f64], degree: usize, count: usize, (lo, hi): (f64, f64)) -> Option<usize> {
    if !(lo.is_finite() && hi.is_finite() && lo < hi) || count <= degree {
        return None;
    }
    let inner = knots.get(degree..=count)?;
    let above = inner.partition_point(|&k| k <= lo);
    let k = degree + above.checked_sub(1)?;
    (k < count && knots.get(k) == Some(&lo) && knots.get(k + 1) == Some(&hi)).then_some(k)
}

/// Bounds `(Muu, Muv, Mvv)` on the second partial derivatives of a
/// polynomial spline surface over the knot span `u` by `v` (its ranges),
/// from
/// the B-spline's own derivative nets (*The NURBS Book* §3.3, eq. 3.17):
/// the second derivative in `u` is the spline of degree `p − 2` over the
/// net `R_ij = (p − 1)(Q_{i+1,j} − Q_ij) / (u_{i+p+1} − u_{i+2})` with
/// `Q_ij = p (P_{i+1,j} − P_ij) / (u_{i+p+1} − u_{i+1})`, whose basis
/// functions are not negative and sum to one, so its largest point over
/// the span is at most the longest of the `R_ij` that act there; the same
/// in `v`, and for the mixed one the net of differences in both. `None`
/// for a rational surface (weights that differ), or where the span is not
/// found.
///
/// The Bézier patch of a span (`bezier_spans`) bounds the same
/// derivatives more closely where the span is as wide as its neighbours,
/// but not where it is far narrower: its control points then lie within
/// rounding of each other, their differences are rounding, and divided
/// by the square of the span's width they made bounds a thousand times
/// the surface's (a loft through sections whose knots nearly meet, with
/// spans 1e-10 wide: the wavy-vase Jig, 2026-10-31). The nets here divide
/// by knot differences that reach over `p − 1` spans, so a narrow span
/// between wide ones is bounded as its neighbours are.
fn net_second_bounds(
    surface: &craft3d_geom::NurbsSurface,
    u: (f64, f64),
    v: (f64, f64),
) -> Option<(f64, f64, f64)> {
    let weights = surface.weights();
    let first = *weights.first()?;
    if weights.iter().any(|&w| w != first) {
        return None;
    }
    let (p, q) = surface.degrees();
    let (count_u, count_v) = surface.counts();
    let (knots_u, knots_v) = (surface.knots_u(), surface.knots_v());
    let k = knot_span(knots_u, p, count_u, u)?;
    let l = knot_span(knots_v, q, count_v, v)?;
    let ctrl = surface.control_points();
    let at = |i: usize, j: usize| ctrl.get(i.checked_mul(count_v)?.checked_add(j)?).copied();
    // `scale / (knots[b] − knots[a])`, zero for a basis function that is
    // nowhere (a knot difference of nothing, the convention 0/0 = 0).
    let ratio = |knots: &[f64], a: usize, b: usize, scale: f64| -> Option<f64> {
        let width = knots.get(b)? - knots.get(a)?;
        Some(if width > 0.0 { scale / width } else { 0.0 })
    };
    let pf = p as f64;
    let qf = q as f64;
    // First differences along u, Q_ij, and along v.
    let q_u = |i: usize, j: usize| -> Option<Vec3> {
        Some((at(i + 1, j)? - at(i, j)?) * ratio(knots_u, i + 1, i + p + 1, pf)?)
    };
    let q_v = |i: usize, j: usize| -> Option<Vec3> {
        Some((at(i, j + 1)? - at(i, j)?) * ratio(knots_v, j + 1, j + q + 1, qf)?)
    };
    let mut uu = 0.0_f64;
    if p >= 2 {
        for j in l.checked_sub(q)?..=l {
            for i in k.checked_sub(p)?..=k - 2 {
                let r = (q_u(i + 1, j)? - q_u(i, j)?) * ratio(knots_u, i + 2, i + p + 1, pf - 1.0)?;
                uu = uu.max(r.length());
            }
        }
    }
    let mut vv = 0.0_f64;
    if q >= 2 {
        for i in k.checked_sub(p)?..=k {
            for j in l.checked_sub(q)?..=l - 2 {
                let r = (q_v(i, j + 1)? - q_v(i, j)?) * ratio(knots_v, j + 2, j + q + 1, qf - 1.0)?;
                vv = vv.max(r.length());
            }
        }
    }
    let mut uv = 0.0_f64;
    for i in k.checked_sub(p)?..k {
        for j in l.checked_sub(q)?..l {
            let r = (q_v(i + 1, j)? - q_v(i, j)?) * ratio(knots_u, i + 1, i + p + 1, pf)?;
            uv = uv.max(r.length());
        }
    }
    (uu.is_finite() && uv.is_finite() && vv.is_finite()).then_some((uu, uv, vv))
}

/// How far `target` is from the surface, starting the search at `uv`.
/// Never more than the distance to the surface point at `uv` itself.
fn distance_to_surface(param: &Param, uv: Uv, target: Vec3) -> f64 {
    let at_uv = param.eval(uv).distance(target);
    let found = if param.is_freeform() {
        // A few Gauss–Newton steps on |S(u, v) − target|² from the guess.
        // Held within the domain, but for a parameter the surface closes
        // in: there the search goes on across the seam.
        let [(a0, a1), (b0, b1)] = param.domain();
        let [period_a, period_b] = param.periods();
        let (a0, a1) = if period_a.is_some() {
            (f64::NEG_INFINITY, f64::INFINITY)
        } else {
            (a0, a1)
        };
        let (b0, b1) = if period_b.is_some() {
            (f64::NEG_INFINITY, f64::INFINITY)
        } else {
            (b0, b1)
        };
        let [mut a, mut b] = uv;
        let mut best = at_uv;
        for _ in 0..8 {
            let (s, [da, db]) = param.derivatives([a, b]);
            let r = target - s;
            let (e, f, g) = (da.dot(da), da.dot(db), db.dot(db));
            let det = e * g - f * f;
            if !(det.is_finite() && det > 1e-14 * e * g) {
                break;
            }
            let (ra, rb) = (r.dot(da), r.dot(db));
            let next_a = (a + (g * ra - f * rb) / det).clamp(a0, a1);
            let next_b = (b + (e * rb - f * ra) / det).clamp(b0, b1);
            let distance = param.eval([next_a, next_b]).distance(target);
            if !positive(best - distance) {
                break;
            }
            (a, b, best) = (next_a, next_b, distance);
        }
        best
    } else {
        // Closed form for the analytic kinds.
        match param.surface.project(target) {
            Ok((u, v)) => param.surface.eval(u, v).distance(target),
            Err(_) => at_uv,
        }
    };
    if found < at_uv { found } else { at_uv }
}

/// The part of (the size of its coordinates times its longest side) below
/// which twice the area of a triangle is rounding: some thousands of the
/// unit in the last place of the products it is the difference of.
const ROUNDED_AWAY: f64 = 1e-12;

/// How many third corners, each half as far from the chord as the one
/// before, [`Work::carries`] tries on either side of a chord: from its
/// length down to a few billionths of it.
const CARRY_PROBES: usize = 30;

/// What to do with a triangle that is not good enough.
enum Action {
    Keep,
    SplitEdge(usize),
    SplitTriangle,
    /// Facing away from the surface (or neither way): the longest free
    /// side to cut, or the triangle where every side is a chord. Cut as
    /// `SplitEdge` and `SplitTriangle` are; counted apart, for the bound
    /// on such cuts ([`FACING_CUTS_PER_TRIANGLE`]).
    Face(Option<usize>),
    /// Within the tolerance, but the normals at the ends of this free
    /// side, not shorter than the floor, are further apart than the angle
    /// criterion allows: the side to cut. Where no point fits there, the
    /// triangle is kept as it is.
    Turn(usize),
}

/// How many cuts for triangles that face away from the surface
/// ([`Action::Face`]) a face's refinement in the warped plane of the
/// angle makes at most, per triangle it began with (the grid and the
/// boundary), and at least [`FACING_CUTS_AT_LEAST`]. Such cuts mend a
/// triangle that stands across a fold of the face's surface between its
/// corners (a nose, the edge of a sliver) in a few rounds. Where they do
/// not, as on the warped plane of a blade lofted through few sections
/// near its tip, they ran on to a million triangles and more on a face
/// whose even grid makes six thousand (2026-12-01, *Facing cuts that run
/// away*): past the bound the face is meshed in the plane of the scales,
/// as where anything else fails in the warped plane.
///
/// Only there, where another plane follows (`mesh_face_planes`): without
/// the angle, on a graded grid, and in the plane of the scales, a bound
/// would refuse a face that is meshed. A refinement there may take many
/// cuts: the face of a union of a cone with a cylinder whose base
/// circle lies off the wall, meshed without the angle for the boolean's
/// look at what it made, took 78,144 cuts for 2,732 triangles to begin
/// with, 28.6 each, and the first bound, applied in every plane, refused
/// the union that main builds (`crates/kernel/tests/boolean_tangent_order.rs`;
/// the gate of 2026-12-02).
///
/// The margin, measured over every body of the published examples, the
/// showcase, the examples' and the benchmark's models at six settings
/// (2026-12-02): the most cuts a refinement that ended made were 3.2 per
/// triangle it began with (the propeller at the display's tolerance,
/// 121,998 cuts, more than the least bound: the bound per triangle is what
/// keeps that mesh), against 87 in the runaway; no other body's
/// refinement made more than 1,665. Over every test of the kernel, the
/// engine and this crate that meshes, with no bound (the same day): no
/// refinement in any plane made 4,096 cuts but the runaway (the One blade
/// at 1.65 mm and 20°, 540,693 in 135 rounds, past the bound in the 21st)
/// and the union's face above, whose refinement does not end on its own.
/// A surface folded sharply enough may take more and end (sheets
/// with a sharp nose, synthetic: up to 160 per triangle, in 198 rounds);
/// bounded, such a face is meshed in the plane of the scales.
const FACING_CUTS_PER_TRIANGLE: usize = 16;

/// The least bound on a face's cuts for facing ([`FACING_CUTS_PER_TRIANGLE`]).
const FACING_CUTS_AT_LEAST: usize = 65_536;

/// The triangulation of one face while it is refined.
struct Work<'a> {
    param: Param<'a>,
    cdt: Cdt,
    /// Per triangulation vertex (after the bounding square's four).
    uv: Vec<Uv>,
    pos: Vec<Vec3>,
    free: Vec<Option<usize>>,
    /// Parameters are scaled about `centre` for the triangulation, or
    /// mapped by `warp`.
    centre: Uv,
    scale: Uv,
    warp: Option<[Warp; 2]>,
    tolerance: f64,
    /// `TessParams::max_angle`, and the shortest side held to it.
    angle: Option<f64>,
    angle_floor: f64,
    /// Per vertex, the surface's normal there, with the angle criterion.
    normals: Vec<Option<Vec3>>,
    /// A triangle square to the surface, to rounding, faces neither way
    /// (see [`Work::assess`]); only where the face's mesh made without
    /// it put a point on another ([`mesh_face`]).
    strict: bool,
    /// The face has a graded grid (`graded.rs`): its parameters run
    /// unevenly, and what lies between corners is measured by the grid's
    /// own pieces first ([`Work::off`]).
    graded: Option<&'a GradedFace>,
    /// On a graded face: the triangles measured and the searches of the
    /// whole surface made so far, and the most of each the face may take
    /// ([`GRADED_MEASURES`], [`GRADED_SEARCHES`]); past either its mesh
    /// is not made ([`Work::out_of_work`]).
    measured: std::cell::Cell<u64>,
    searched: std::cell::Cell<u64>,
    most_measured: u64,
    most_searched: u64,
}

/// A face with a graded grid: the grid, and the refusal of its even grid,
/// which is what the face is refused with where its graded mesh is not
/// made within its work.
pub(crate) struct GradedFace {
    grid: crate::graded::Grid,
    refused: TessError,
}

/// How many triangles a graded face may have measured, per cell of its
/// grid and point of its boundary ([`GRADED_MEASURES`]), and at least
/// ([`GRADED_MEASURES_AT_LEAST`]); see [`Work::out_of_work`]. A graded
/// grid is right as it is laid: its cells are within the tolerance by
/// their own bound or by their slab, and the refinement after it mends
/// the triangles along the boundary. Measured (2026-11-16) on the 2 096
/// graded faces that the bodies of `crates/kernel/tests/rational_mesh.rs`
/// and `rational_wild.rs` mesh right: at most 5.85 a cell and boundary
/// point, 1 729 on one face. A face past it is one whose triangles do not
/// come to face the surface's way between its chords, each cut making
/// more of them (a quarter more a round, measured).
const GRADED_MEASURES: u64 = 64;
/// See [`GRADED_MEASURES`].
const GRADED_MEASURES_AT_LEAST: u64 = 4096;

/// How many searches of the whole surface for the nearest point a graded
/// face may make, per point of its boundary ([`GRADED_SEARCHES`]), and at
/// least ([`GRADED_SEARCHES_AT_LEAST`]). A search is made only for a
/// point between corners that share no flat piece, whose place by the
/// grid's pace and the steps from it are both off the surface: a triangle
/// along a trimmed border, before it is cut. Measured on the same faces:
/// none on 2 079 of them, and at most 24 on a face, one for every ten
/// points of its boundary. A face past it is one whose edges do not lie
/// on its surface.
const GRADED_SEARCHES: u64 = 4;
/// See [`GRADED_SEARCHES`].
const GRADED_SEARCHES_AT_LEAST: u64 = 64;

impl Work<'_> {
    fn plane(&self, uv: Uv) -> P2 {
        match &self.warp {
            Some([wa, wb]) => {
                let [a, b] = uv;
                (wa.map(a), wb.map(b))
            }
            None => to_plane(uv, self.centre, self.scale),
        }
    }

    fn vertex(&self, v: u32) -> Option<(Uv, Vec3, Option<usize>)> {
        let i = v.checked_sub(FIRST_VERTEX)? as usize;
        Some((*self.uv.get(i)?, *self.pos.get(i)?, *self.free.get(i)?))
    }

    /// Records the data of a vertex the triangulation has just made.
    fn record(&mut self, v: u32, uv: Uv, pos: Vec3, free: Option<usize>) -> Result<(), CdtError> {
        if v.checked_sub(FIRST_VERTEX).map(|i| i as usize) != Some(self.uv.len()) {
            return Err(CdtError::Internal);
        }
        if self.angle.is_some() {
            self.normals.push(self.param.normal(uv));
        }
        self.uv.push(uv);
        self.pos.push(pos);
        self.free.push(free);
        Ok(())
    }

    /// The surface's normal at vertex `v`, kept from when it was made
    /// (with the angle criterion only).
    fn normal_of(&self, v: u32) -> Option<Vec3> {
        let i = v.checked_sub(FIRST_VERTEX)? as usize;
        *self.normals.get(i)?
    }

    /// The mean parameters of some vertices, leaving out for each
    /// parameter the vertices where it is free: a pole is at every
    /// longitude, so it takes the longitude of its neighbours.
    fn mean(corners: &[(Uv, Vec3, Option<usize>)]) -> Uv {
        let mut out = [0.0; 2];
        for k in 0..2 {
            let (mut fixed, mut fixed_count, mut all) = (0.0, 0.0, 0.0);
            for c in corners {
                let x = get2(c.0, k);
                all += x;
                if c.2 != Some(k) {
                    fixed += x;
                    fixed_count += 1.0;
                }
            }
            let value = if fixed_count > 0.0 {
                fixed / fixed_count
            } else {
                all / (corners.len().max(1) as f64)
            };
            set2(&mut out, k, value);
        }
        out
    }

    /// How far `target`, a point of a chord or a triangle, is from the
    /// surface. The surface point at the mean parameters `uv` is the
    /// first candidate. Only when that is too far is the nearest surface
    /// point looked for: the mean parameters are not where the surface is
    /// nearest when the parametrisation is far from uniform (a chord
    /// across a cone runs along a spiral in parameter space) or when the
    /// triangle lies along a boundary that is curved in parameter space.
    fn off_surface(&self, uv: Uv, target: Vec3) -> f64 {
        let off = self.param.eval(uv).distance(target);
        if off <= self.tolerance {
            off
        } else {
            distance_to_surface(&self.param, uv, target)
        }
    }

    /// How far `target`, the middle of the chord or of the triangle on
    /// `corners`, is from the surface: [`Work::off_surface`] at the
    /// corners' mean parameters, on every face but a graded one.
    ///
    /// On a graded face the parameters race, and their mean is nowhere
    /// near the foot of `target`; what is known there is the grid. So, in
    /// this order, each only where the one before does not settle it:
    ///
    /// 1. corners that share a piece that is flat within the tolerance:
    ///    nothing to measure, the piece and everything between points of
    ///    it lie in one slab thinner than the tolerance
    ///    (`Grid::flat_over`). A plane, however it is drawn, is measured
    ///    nowhere.
    /// 2. the surface at the middle of the corners in the pace the grid
    ///    draws them at (`Grid::mate`): for a cell of the grid, the place
    ///    its bound speaks of.
    /// 3. a few steps from there ([`distance_to_surface`]).
    /// 4. the surface's own search for the nearest point
    ///    (`Surface::project`), which goes on where its walks end short:
    ///    for what the grid knows nothing of, a triangle along a border
    ///    that crosses the pieces. Counted: past the face's allowance
    ///    ([`GRADED_SEARCHES`]) none is made, and the face is out of work
    ///    ([`Work::out_of_work`]).
    fn off(&self, corners: &[(Uv, Vec3, Option<usize>)], target: Vec3) -> f64 {
        let Some(graded) = self.graded else {
            return self.off_surface(Self::mean(corners), target);
        };
        let places: Vec<(f64, f64)> = corners.iter().map(|c| self.param.raw(c.0)).collect();
        if graded.grid.flat_over(&places) {
            return 0.0;
        }
        let (u, v) = graded.grid.mate(&places);
        let uv = self.param.order(u, v);
        let off = self.param.eval(uv).distance(target);
        if off <= self.tolerance {
            return off;
        }
        let near = distance_to_surface(&self.param, uv, target);
        if near <= self.tolerance {
            return near;
        }
        if self.searched.get() >= self.most_searched {
            // (One more than it may: out of work.)
            self.searched.set(self.most_searched.saturating_add(1));
            return near;
        }
        self.searched.set(self.searched.get().saturating_add(1));
        match self.param.project(target) {
            Ok(foot) => near.min(self.param.eval(foot).distance(target)),
            Err(_) => near,
        }
    }

    /// Whether a graded face has measured more triangles, or searched its
    /// surface more often, than it may: its mesh is then not made. It
    /// asks for the chords its failing triangles stand on, where there
    /// are such, and else is refused as its even grid was
    /// (`mesh_face_in`). Counts of the face alone, the same on every
    /// machine and thread: a face whose every measure fails and whose
    /// every search is dear (edges that do not lie on its surface;
    /// triangles that do not come to face the surface's way) ends here,
    /// in the time a face of its size takes.
    fn out_of_work(&self) -> bool {
        self.graded.is_some()
            && (self.measured.get() > self.most_measured
                || self.searched.get() > self.most_searched)
    }

    /// Measures triangle `t` (see the module documentation).
    fn assess(&self, t: usize) -> Action {
        let Some(view) = self.cdt.triangle(t).filter(|view| view.inside) else {
            return Action::Keep;
        };
        self.measured.set(self.measured.get().saturating_add(1));
        let [Some(a), Some(b), Some(c)] = view.v.map(|v| self.vertex(v)) else {
            return Action::Keep;
        };
        if a.1 == b.1 || b.1 == c.1 || c.1 == a.1 {
            return Action::Keep; // Collapsed at a pole: dropped later.
        }
        let corners = [a, b, c];
        let pair = |i: usize| -> [(Uv, Vec3, Option<usize>); 2] {
            let [x, y, z] = corners;
            match i % 3 {
                0 => [y, z],
                1 => [z, x],
                _ => [x, y],
            }
        };
        // Free edges: the surface at the edge's mean parameters against
        // the chord's midpoint.
        let mut worst: Option<(f64, usize)> = None;
        let [c0, c1, c2] = view.constrained;
        for (i, constrained) in [c0, c1, c2].into_iter().enumerate() {
            if constrained {
                continue;
            }
            let ends = pair(i);
            let [p, q] = ends;
            let off = self.off(&ends, p.1.lerp(q.1, 0.5));
            // NaN counts as failing: it ends in an error, not a bad mesh.
            if exceeds(off, self.tolerance) && worst.is_none_or(|(w, _)| exceeds(off, w)) {
                worst = Some((off, i));
            }
        }
        if let Some((_, i)) = worst {
            return Action::SplitEdge(i);
        }
        let middle = Self::mean(&corners);
        let centroid = (a.1 + b.1 + c.1) * (1.0 / 3.0);
        let off = self.off(&corners, centroid);
        if exceeds(off, self.tolerance) {
            return Action::SplitTriangle;
        }
        // Facing the way the surface does. The surface normal at the mean
        // parameters decides when it is clear; otherwise the normal at the
        // nearest surface point does.
        let facing = (b.1 - a.1).cross(c.1 - a.1);
        // A triangle whose area is within the rounding of its own corners
        // faces no way that can be told: `facing` is then the difference
        // of products that agree to their last digits. Such triangles
        // lie where a boundary runs into a pole (between points of an
        // edge a millionth of the face's size from the pole, which is one
        // point however many vertices it has in parameter space); cut in
        // two they only get smaller, and there is nothing to mend. (On a
        // spline surface: at the apex of a cone or a pole of a sphere the
        // parameters are exact and such a triangle is mended by a cut.)
        let reach = [a.1, b.1, c.1].iter().fold(0.0_f64, |m, p| {
            m.max(p.x.abs()).max(p.y.abs()).max(p.z.abs())
        });
        let longest =
            a.1.distance(b.1)
                .max(b.1.distance(c.1))
                .max(c.1.distance(a.1));
        // But such a triangle longer than the tolerance is no rounding
        // near a pole: its corners lie on one line in space while the
        // surface between them does not (two points of a ruling of a
        // cone that a straight spline sweeps, and its apex, or another
        // point of that ruling). It faces no way either, and is cut as
        // one that faces the wrong way is, on any surface; so is one
        // with no area at all.
        let rounded = facing.length() <= ROUNDED_AWAY * reach * longest;
        let flat =
            !positive(facing.length_squared()) || (rounded && exceeds(longest, self.tolerance));
        if !flat && rounded && self.param.is_freeform() {
            return Action::Keep;
        }
        let (_, [da, db]) = self.param.derivatives(middle);
        let reference = da.cross(db);
        let agreement = facing.dot(reference);
        let clear = !flat && agreement > 0.5 * facing.length() * reference.length();
        if !clear {
            // A triangle that stands square to the surface faces neither
            // way: where the facing's part along the surface's unit normal
            // is within the rounding of the facing itself, its sign is the
            // rounding's, and it is taken for none. Such triangles stand
            // on a chord of an edge along which the surface turns round
            // far more tightly than the tolerance (the nose of a blade,
            // where a seam runs: the chord lies inside it, and every point
            // of the face near the seam lies in the plane of the chord and
            // its curve). Kept whenever the rounding happened to come out
            // positive, the cuts towards the chord ended there, on both
            // sides of the seam alike, and points of the two sides came
            // to lie on one place in space: a mesh that is no manifold
            // (2026-11-15). Cut, they end where no point fits, and the
            // chord is asked for (`mesh_face_in`'s `along_chords`). Only
            // when the face is meshed again for that (`strict`): a face
            // whose mesh was made right is made as before, bit for bit.
            let square = if self.strict {
                ROUNDED_AWAY * reach * longest
            } else {
                0.0
            };
            let exact = if flat {
                Some(0.0)
            } else if self.param.is_freeform() {
                let length = reference.length();
                (length > 0.0).then(|| {
                    if (agreement / length).abs() <= square {
                        0.0
                    } else {
                        agreement
                    }
                })
            } else {
                self.param
                    .surface
                    .project(centroid)
                    .ok()
                    .and_then(|(u, v)| self.param.surface.normal(u, v))
                    .map(|n| facing.dot(n) * self.param.handedness())
                    .map(|x| if x.abs() <= square { 0.0 } else { x })
            };
            if exact.is_some_and(|x| !positive(x)) {
                // The longest free edge, in the scaled parameter plane.
                let mut longest: Option<(f64, usize)> = None;
                for (i, constrained) in [c0, c1, c2].into_iter().enumerate() {
                    if constrained {
                        continue;
                    }
                    let [p, q] = pair(i);
                    let (p, q) = (self.plane(p.0), self.plane(q.0));
                    let length = (p.0 - q.0).phypot(p.1 - q.1);
                    if longest.is_none_or(|(l, _)| length > l) {
                        longest = Some((length, i));
                    }
                }
                return Action::Face(longest.map(|(_, i)| i));
            }
        }
        if let Some(angle) = self.angle {
            // The free side over which the surface's normal turns most,
            // of those that turn it further than the angle and are not
            // below the floor. A side on the boundary is a chord of an
            // edge, which the edge holds to the angle by its tangent and
            // which no point of the face can change; a corner without a
            // normal (an apex) tells nothing.
            let normals = view.v.map(|v| self.normal_of(v));
            let mut worst: Option<(f64, usize)> = None;
            for (i, constrained) in [c0, c1, c2].into_iter().enumerate() {
                if constrained {
                    continue;
                }
                let (j, k) = match i {
                    0 => (1, 2),
                    1 => (2, 0),
                    _ => (0, 1),
                };
                let (Some(Some(x)), Some(Some(y))) = (normals.get(j), normals.get(k)) else {
                    continue;
                };
                let [p, q] = pair(i);
                let Some(turn) = crate::angle_between(*x, *y) else {
                    continue;
                };
                if crate::turns_beyond(turn, angle)
                    && p.1.distance(q.1) >= self.angle_floor
                    && worst.is_none_or(|(w, _)| turn > w)
                {
                    worst = Some((turn, i));
                }
            }
            if let Some((_, i)) = worst {
                return Action::Turn(i);
            }
        }
        Action::Keep
    }

    /// Whether the triangle on `corners` (given in any order) faces the
    /// way the surface does, as [`Work::assess`] measures it: clearly at
    /// the surface's normal over its mean parameters, or else at the
    /// nearest point of the surface to its centroid.
    fn faces_the_surface(&self, corners: [(Uv, Vec3); 3]) -> bool {
        let [mut a, mut b, c] = corners;
        // The triangulation's triangles run counter-clockwise in its plane.
        if orient(self.plane(a.0), self.plane(b.0), self.plane(c.0)) < 0.0 {
            std::mem::swap(&mut a, &mut b);
        }
        let facing = (b.1 - a.1).cross(c.1 - a.1);
        if !positive(facing.length_squared()) {
            return false;
        }
        let middle = Self::mean(&[a, b, c].map(|(uv, pos)| (uv, pos, None)));
        let (_, [da, db]) = self.param.derivatives(middle);
        let reference = da.cross(db);
        let agreement = facing.dot(reference);
        if agreement > 0.5 * facing.length() * reference.length() {
            return true;
        }
        let exact = if self.param.is_freeform() {
            (reference.length() > 0.0).then_some(agreement)
        } else {
            let centroid = (a.1 + b.1 + c.1) * (1.0 / 3.0);
            self.param
                .surface
                .project(centroid)
                .ok()
                .and_then(|(u, v)| self.param.surface.normal(u, v))
                .map(|n| facing.dot(n) * self.param.handedness())
        };
        exact.is_some_and(positive)
    }

    /// Whether a triangle of the face can stand on the chord from `p` to
    /// `q` and face the way the surface does. A chord within the tolerance
    /// of its curve can lie so far inside a surface that curves tightly
    /// across the edge (a chord of a rim of a fillet thinner than the
    /// chord's sag passes the far side of the fillet's axis) that every
    /// triangle on it faces sideways or backwards, whatever its third
    /// corner: the refinement then moves that corner towards the chord
    /// until there is no room left. Tried with a third corner straight
    /// across from the chord's middle, square to it on the surface, at
    /// distances from the chord's length down by halves, on either side,
    /// within the face's box in parameter space (`low`, `high`): a chord
    /// none of these triangles stands on cannot carry one. A chord on
    /// which nothing can be tried is not blamed.
    fn carries(&self, p: &Bv, q: &Bv, low: Uv, high: Uv) -> bool {
        let ([pa, pb], [qa, qb]) = (p.uv, q.uv);
        let middle = [0.5 * (pa + qa), 0.5 * (pb + qb)];
        let (_, [da, db]) = self.param.derivatives(middle);
        let along = q.pos - p.pos;
        let length = along.length();
        // Square to the chord on the surface: (da u + db v) · along = 0.
        let across = [db.dot(along), -da.dot(along)];
        let unit = (da * across[0] + db * across[1]).length();
        if !(positive(length) && positive(unit) && length.is_finite() && unit.is_finite()) {
            return true;
        }
        let inside =
            |uv: Uv| (0..2).all(|k| get2(uv, k) >= get2(low, k) && get2(uv, k) <= get2(high, k));
        let mut tried = false;
        for side in [1.0, -1.0] {
            let mut reach = length;
            for _ in 0..CARRY_PROBES {
                let k = side * reach / unit;
                let uv = [middle[0] + k * across[0], middle[1] + k * across[1]];
                reach *= 0.5;
                if !inside(uv) {
                    continue;
                }
                tried = true;
                let corners = [(p.uv, p.pos), (q.uv, q.pos), (uv, self.param.eval(uv))];
                if self.faces_the_surface(corners) {
                    return true;
                }
            }
        }
        !tried
    }

    /// Adds a point in the middle of edge `i` of triangle `t`.
    fn split_edge(&mut self, t: usize, i: usize) -> Result<(), CdtError> {
        let view = self.cdt.triangle(t).ok_or(CdtError::Internal)?;
        let [x, y, z] = view.v;
        let (p, q) = match i % 3 {
            0 => (y, z),
            1 => (z, x),
            _ => (x, y),
        };
        let (Some(p), Some(q)) = (self.vertex(p), self.vertex(q)) else {
            return Err(CdtError::Internal);
        };
        let ([pa, pb], [qa, qb]) = (p.0, q.0);
        let uv = [0.5 * (pa + qa), 0.5 * (pb + qb)];
        let v = self.cdt.split_edge(t as u32, i, self.plane(uv))?;
        self.record(v, uv, self.param.eval(uv), None)
    }

    /// Adds a point at the centroid of triangle `t`.
    fn split_triangle(&mut self, t: usize) -> Result<(), CdtError> {
        let view = self.cdt.triangle(t).ok_or(CdtError::Internal)?;
        let [Some(a), Some(b), Some(c)] = view.v.map(|v| self.vertex(v)) else {
            return Err(CdtError::Internal);
        };
        let ([a0, a1], [b0, b1], [c0, c1]) = (a.0, b.0, c.0);
        let uv = [(a0 + b0 + c0) / 3.0, (a1 + b1 + c1) / 3.0];
        let v = self.cdt.split_triangle(t as u32, self.plane(uv))?;
        self.record(v, uv, self.param.eval(uv), None)
    }
}

/// Cuts every stretch of the boundary that is one point in space (two
/// neighbouring pole vertices) into grid-sized steps, and gives every seam
/// its points: the same 3D points on both sides of the cut.
fn finish_boundary(
    param: &Param,
    region: &mut Region,
    step: Uv,
    tolerance: f64,
    limit: usize,
    face: usize,
) -> Result<(), TessError> {
    let too_many = || TessError::TooFine {
        patch: face,
        needed_segments: limit as f64,
        max_segments: 0,
    };
    let old: Vec<(usize, usize)> = std::mem::take(&mut region.segs);
    let old_chords: Vec<Option<Chord>> = std::mem::take(&mut region.chords);
    for (n, (i, j)) in old.into_iter().enumerate() {
        let chord = old_chords.get(n).copied().flatten();
        let (Some(&p), Some(&q)) = (region.verts.get(i), region.verts.get(j)) else {
            continue;
        };
        let (pieces, pole) = match (p.free, q.free) {
            (Some(k), Some(l)) if k == l && p.pos == q.pos => {
                let length = (get2(q.uv, k) - get2(p.uv, k)).abs();
                ((length / get2(step, k) - 1e-9).ceil(), true)
            }
            // Into or out of the corner of a pole at a corner of the
            // parameters (`CornerPole`): along whichever parameter moves.
            (Some(_), Some(_)) if p.pos == q.pos => {
                let length = |k: usize| (get2(q.uv, k) - get2(p.uv, k)).abs() / get2(step, k);
                ((length(0).max(length(1)) - 1e-9).ceil(), true)
            }
            _ => (1.0, false),
        };
        if exceeds(pieces, limit as f64) {
            return Err(too_many());
        }
        // In range by the check above.
        let pieces = (pieces as usize).max(1);
        let mut last = i;
        for n in 1..pieces {
            let s = n as f64 / pieces as f64;
            let ([pa, pb], [qa, qb]) = (p.uv, q.uv);
            let next = region.add(Bv {
                uv: [pa + (qa - pa) * s, pb + (qb - pb) * s],
                chord: None,
                ..p
            });
            region.link(last, next, None);
            last = next;
        }
        // A stretch of a pole is one point in space, not a chord.
        region.link(last, j, if pole { None } else { chord });
    }
    for seam in region.seams.clone() {
        let (Some(&from), Some(&to)) = (region.verts.get(seam.from), region.verts.get(seam.to))
        else {
            continue;
        };
        let ([fa, fb], [ta, tb]) = (from.uv, to.uv);
        let [sa, sb] = step;
        let pieces = ((ta - fa).abs() / sa).max((tb - fb).abs() / sb);
        let pieces = (pieces - 1e-9).ceil();
        if exceeds(pieces, limit as f64) {
            return Err(too_many());
        }
        // In range by the check above.
        let pieces = (pieces as usize).max(1);
        let at = |s: f64| -> (f64, Uv, Vec3) {
            let uv = [fa + (ta - fa) * s, fb + (tb - fb) * s];
            (s, uv, param.eval(uv))
        };
        let mut line: Vec<(f64, Uv, Vec3)> = vec![(0.0, from.uv, from.pos)];
        line.extend((1..pieces).map(|n| at(n as f64 / pieces as f64)));
        line.push((1.0, to.uv, to.pos));
        // Halve the pieces whose chord is not within the tolerance of the
        // seam curve. Half the tolerance, as for the grid: a seam mostly
        // runs across a doubly curved surface.
        if !param.is_plane() {
            for _ in 0..24 {
                let mut refined = Vec::with_capacity(line.len());
                let mut changed = false;
                for pair in line.windows(2) {
                    let [p, q] = pair else { continue };
                    refined.push(*p);
                    let middle = at(0.5 * (p.0 + q.0));
                    if middle.2.distance(p.2.lerp(q.2, 0.5)) > tolerance / 2.0 {
                        refined.push(middle);
                        changed = true;
                    }
                }
                if let Some(last) = line.last() {
                    refined.push(*last);
                }
                line = refined;
                if line.len() > limit {
                    return Err(too_many());
                }
                if !changed {
                    break;
                }
            }
        }
        // Halve the pieces that a vertex of the region lies beside on the
        // other side in space than in the plane (`passed_on_the_wrong_side`):
        // a seam that leaves a vertex almost along a chord of the loop
        // there, or runs past a vertex of a loop closer than its pieces'
        // sag. The refinement cannot cut a seam, so it is cut here, as an
        // edge's chord is cut when a face asks for it.
        for _ in 0..SEAM_HALVINGS {
            let crossed: Vec<usize> = line
                .windows(2)
                .enumerate()
                .filter(|(_, pair)| {
                    let [p, q] = pair else { return false };
                    passed_on_the_wrong_side(param, region, (p.1, p.2), (q.1, q.2), seam.shift)
                })
                .map(|(k, _)| k)
                .collect();
            if crossed.is_empty() {
                break;
            }
            for &k in crossed.iter().rev() {
                let (Some(p), Some(q)) = (line.get(k), line.get(k + 1)) else {
                    continue;
                };
                let middle = at(0.5 * (p.0 + q.0));
                line.insert(k + 1, middle);
            }
            if line.len() > limit {
                return Err(too_many());
            }
        }
        let (mut last, mut twin_last) = (seam.from, seam.twin_from);
        for &(_, uv, pos) in line.iter().skip(1).take(line.len().saturating_sub(2)) {
            let ([a, b], [da, db]) = (uv, seam.shift);
            let next = region.add(Bv {
                uv,
                pos,
                free: None,
                chord: None,
            });
            let twin_next = region.add(Bv {
                uv: [a + da, b + db],
                pos,
                free: None,
                chord: None,
            });
            region.link(last, next, None);
            region.link(twin_last, twin_next, None);
            (last, twin_last) = (next, twin_next);
        }
        region.link(last, seam.to, None);
        region.link(twin_last, seam.twin_to, None);
    }
    Ok(())
}

/// How many rounds of halving the seam's pieces get at most because a
/// vertex of the region lies beside one on the other side in space than
/// in the plane (`passed_on_the_wrong_side`): a piece 2⁻²⁴ of what it was
/// is as near its curve as a seam gets; a vertex still on the wrong side
/// then lies on the seam's curve, and the refinement says so.
const SEAM_HALVINGS: usize = 24;

/// Whether a vertex of the region lies, in space, on the other side of
/// the seam piece from `p` to `q` than in the parameter plane, among those
/// within the piece's diametral circle on the surface (measured in the
/// tangent plane at the piece's middle, through the derivatives there:
/// the vertices a triangulation joins to the piece's ends in a triangle
/// that stands on it, as in Ruppert's encroachment). The piece is taken in
/// its copy (as given, or moved by `shift`) nearer to the vertex. A
/// triangle between the piece and such a vertex faces, in space, against
/// the surface, and no point the refinement adds mends it, since the
/// piece is a side it may not cut. Cut in two, the piece's chords lie
/// four times nearer to the seam's curve and their circles are half as
/// wide, so a vertex that is not on the seam's curve itself is out of
/// them or on its own side after a few halvings. (At a pole, where the
/// derivatives have no cross product, nothing can be told: false.)
fn passed_on_the_wrong_side(
    param: &Param,
    region: &Region,
    (p_uv, p): (Uv, Vec3),
    (q_uv, q): (Uv, Vec3),
    shift: Uv,
) -> bool {
    let middle = [0.5 * (p_uv[0] + q_uv[0]), 0.5 * (p_uv[1] + q_uv[1])];
    let (_, [da, db]) = param.derivatives(middle);
    let reference = da.cross(db);
    let along = |x: f64, y: f64| da * x + db * y;
    let radius = 0.5 * along(q_uv[0] - p_uv[0], q_uv[1] - p_uv[1]).length();
    if !positive(reference.length_squared()) || !positive(radius) {
        return false;
    }
    let chord = q - p;
    let twin = [middle[0] + shift[0], middle[1] + shift[1]];
    region.verts.iter().any(|v| {
        if v.free.is_some() || v.pos == p || v.pos == q {
            return false;
        }
        // From the middle of the piece, in whichever copy is nearer.
        let from = |m: Uv| along(v.uv[0] - m[0], v.uv[1] - m[1]).length();
        let (near, far) = (from(middle), from(twin));
        let moved = if far < near { shift } else { [0.0, 0.0] };
        if near.min(far) >= radius {
            return false;
        }
        let (pa, pb) = (p_uv[0] + moved[0], p_uv[1] + moved[1]);
        let (qa, qb) = (q_uv[0] + moved[0], q_uv[1] + moved[1]);
        let plane = (qa - pa) * (v.uv[1] - pb) - (qb - pb) * (v.uv[0] - pa);
        let space = chord.cross(v.pos - p).dot(reference);
        (plane < 0.0 && space > 0.0) || (plane > 0.0 && space < 0.0)
    })
}

/// How many pieces each parameter of a spline face is cut into to see
/// where its normal turns ([`angle_warp`]), before pieces that turn
/// further than a cell may are cut again.
const WARP_PIECES: usize = 32;

/// How many lines across the face each piece is looked at along.
const WARP_ACROSS: usize = 9;

/// How many pieces are looked at per parameter at most.
const WARP_MOST: usize = 1024;

/// A monotone map of one parameter onto one axis of the plane a spline
/// face is triangulated in (with the angle criterion, [`angle_warp`]):
/// piecewise linear through `(at, level)`, `level` increasing with `at`,
/// one unit per cell of the face's grid, zero at the centre of the face.
#[derive(Clone, Debug)]
struct Warp {
    at: Vec<f64>,
    level: Vec<f64>,
}

impl Warp {
    /// The level of `x`; beyond the ends, along the first or last piece.
    fn map(&self, x: f64) -> f64 {
        let n = self.at.partition_point(|&a| a <= x);
        let k = n.clamp(1, self.at.len().saturating_sub(1).max(1));
        let (Some(&a0), Some(&a1), Some(&l0), Some(&l1)) = (
            self.at.get(k - 1),
            self.at.get(k),
            self.level.get(k - 1),
            self.level.get(k),
        ) else {
            return 0.0;
        };
        if a1 > a0 {
            l0 + (l1 - l0) * (x - a0) / (a1 - a0)
        } else {
            l0
        }
    }

    /// The parameter at `level`, within the ends.
    fn unmap(&self, level: f64) -> Option<f64> {
        let n = self.level.partition_point(|&l| l <= level);
        let k = n.clamp(1, self.level.len().saturating_sub(1).max(1));
        let (a0, a1, l0, l1) = (
            *self.at.get(k - 1)?,
            *self.at.get(k)?,
            *self.level.get(k - 1)?,
            *self.level.get(k)?,
        );
        Some(if l1 > l0 {
            a0 + (a1 - a0) * ((level - l0) / (l1 - l0)).clamp(0.0, 1.0)
        } else {
            a0
        })
    }
}

/// With the angle criterion, the plane a spline face is triangulated in
/// and the grid it is seeded with, where the surface turns its normal
/// unevenly; `None` where the chordal grid (`cells` over `low..high`)
/// meets the angle everywhere already, where the surface has no normal
/// at a sample, or where the grid would need more than `max_segments`
/// cells a parameter. That is not the limit of the chordal grid, which is
/// on its cells (`grid_within`, since 2026-10-31): a face whose chordal
/// grid is longer than `max_segments` one way gets no warp and keeps its
/// chordal grid, and the refinement holds every side to the angle as it
/// does on any face without a warp (kept so, as the warp's grids of
/// faces near the limit changed export meshes: the rotor's 20 000
/// triangles became 29 000).
///
/// A spline face can turn its normal very unevenly, and its parameters
/// can run very unevenly over it: a side of an aerofoil turns half a turn
/// around its nose in a few hundredths of its chord and hardly at all
/// along its span, and the parameter across it moves forty times slower
/// near the nose than at the root of the side (the turbofan's fan
/// blades). One scale per parameter (lengths in space, as everywhere
/// else, or the cells of the grid, as on a torus) fits one part of such
/// a face and not the rest; and the uniform grid of the chordal tolerance
/// knows nothing of the angle, so the refinement put the points the
/// angle asks for one by one, each joined by Delaunay's rule to points
/// where the plane said they were near and the surface did not (1.9
/// times the triangles of a grid that meets both criteria, on the
/// twisted blade of `crates/testkit/tests/spline_angle.rs`).
///
/// So each parameter is cut into [`WARP_PIECES`] pieces, the normal is
/// sampled at the ends and the middle of each along [`WARP_ACROSS`] lines
/// across the face's box, and a piece over which it turns further than
/// a cell may (`angle / √2`, so that a cell's diagonal keeps within the
/// angle) is cut in two and looked at again. Each piece gets as many
/// cells as its turn asks for, and at least the chordal grid's share;
/// where the sides across the face are below the floor (`ANGLE_FLOOR`
/// tolerances), none shorter than the floor along it either, so that the
/// angle never asks for more than a fine tolerance would (a count of
/// ratios, no length of its own; where the sides across are longer, their
/// diagonals are held to the angle, and the pieces get the cells the
/// angle asks for whatever the floor, as a thin torus does). The plane
/// along the parameter is then the count of cells so far: a cell of the
/// grid is a unit square of the plane everywhere, the grid is graded to
/// where the surface turns, and a point added stays among its
/// neighbours. A sample, not a bound: the refinement still holds every
/// side to the angle; the grid puts the points where it would have.
fn angle_warp(
    param: &Param,
    low: Uv,
    high: Uv,
    centre: Uv,
    cells: [u32; 2],
    params: &TessParams,
) -> Option<([Warp; 2], [Vec<f64>; 2])> {
    let angle = params.max_angle?;
    let per_cell = angle * std::f64::consts::FRAC_1_SQRT_2;
    let floor = crate::ANGLE_FLOOR * params.chordal_tolerance;
    let most = f64::from(params.max_segments);
    let mut found: Vec<(Warp, Vec<f64>)> = Vec::with_capacity(2);
    let mut finer = false;
    for k in 0..2 {
        let (from, to) = (get2(low, k), get2(high, k));
        let span = to - from;
        let other = 1 - k;
        let (across_from, across_to) = (get2(low, other), get2(high, other));
        let uniform = f64::from(get2(cells, k).max(1));
        if !(span.is_finite() && span > 0.0) {
            return None;
        }
        let at = |along: f64, across: f64| -> Uv {
            if k == 0 {
                [along, across]
            } else {
                [across, along]
            }
        };
        // The surface's point and normal along each line across, at `x`.
        let sample = |x: f64| -> Option<Vec<(Vec3, Vec3)>> {
            (0..WARP_ACROSS)
                .map(|line| {
                    let across = across_from
                        + (across_to - across_from) * (line as f64) / ((WARP_ACROSS - 1) as f64);
                    let uv = at(x, across);
                    Some((param.eval(uv), param.normal(uv)?))
                })
                .collect()
        };
        // How long a side of a cell across the face is, at most.
        let mut across_side = 0.0_f64;
        let mut ends = Vec::with_capacity(WARP_PIECES + 1);
        for n in 0..=WARP_PIECES {
            let x = from + span * (n as f64) / (WARP_PIECES as f64);
            let line = sample(x)?;
            let length: f64 = line
                .windows(2)
                .map(|w| match w {
                    [(p, _), (q, _)] => p.distance(*q),
                    _ => 0.0,
                })
                .sum();
            across_side = across_side.max(length / f64::from(get2(cells, other).max(1)));
            ends.push((x, line));
        }
        let angle_alone = across_side >= floor;
        // Pieces still to look at, the leftmost on top; then per piece,
        // from left to right, its start, width and cells per unit of the
        // parameter.
        let mut pieces = Vec::with_capacity(WARP_PIECES);
        for pair in ends.windows(2).rev() {
            if let [(a, sa), (b, sb)] = pair {
                pieces.push((*a, *b, sa.clone(), sb.clone()));
            }
        }
        let mut density: Vec<(f64, f64, f64)> = Vec::new();
        let mut looked_at = 0_usize;
        while let Some((a, b, sa, sb)) = pieces.pop() {
            looked_at += 1;
            let m = 0.5 * (a + b);
            let sm = sample(m)?;
            let (mut turn, mut length) = (0.0_f64, 0.0_f64);
            for ((pa, na), ((pm, nm), (pb, nb))) in sa.iter().zip(sm.iter().zip(&sb)) {
                let here = crate::angle_between(*na, *nm)? + crate::angle_between(*nm, *nb)?;
                turn = turn.max(here);
                length = length.max(pa.distance(*pm) + pm.distance(*pb));
            }
            let mut by_angle = turn / per_cell;
            if !angle_alone {
                by_angle = by_angle.min(length / floor);
            }
            if by_angle > 1.0 && a < m && m < b && looked_at + pieces.len() < WARP_MOST {
                pieces.push((m, b, sm.clone(), sb));
                pieces.push((a, m, sa, sm));
                continue;
            }
            let width = b - a;
            let wanted = by_angle / width;
            if !(wanted.is_finite() && width > 0.0) {
                return None;
            }
            finer |= wanted > uniform / span * (1.0 + 1e-9);
            density.push((a, width, wanted.max(uniform / span)));
        }
        let total: f64 = density.iter().map(|&(_, w, d)| w * d).sum();
        let count = (total - 1e-9).ceil().max(uniform);
        if !(count <= most && total > 0.0) {
            return None;
        }
        // One unit of the plane per cell: the measure times `count / total`.
        let unit = count / total;
        let mut warp = Warp {
            at: vec![from],
            level: vec![0.0],
        };
        let mut reached = 0.0;
        for &(a, width, d) in &density {
            reached += width * d * unit;
            warp.at.push(a + width);
            warp.level.push(reached);
        }
        if let Some(last) = warp.at.last_mut() {
            *last = to;
        }
        let lines: Vec<f64> = (0..=(count as usize))
            .filter_map(|i| warp.unmap(i as f64))
            .collect();
        let middle = warp.map(get2(centre, k));
        for level in &mut warp.level {
            *level -= middle;
        }
        found.push((warp, lines));
    }
    if !finer {
        return None;
    }
    let [(wa, la), (wb, lb)]: [(Warp, Vec<f64>); 2] = found.try_into().ok()?;
    Some(([wa, wb], [la, lb]))
}

/// The plane a face with a graded grid (`graded.rs`) is triangulated in,
/// with that grid: along each parameter the count of cells so far, linear
/// between the grid's lines and zero at the centre of the face, so that
/// every cell is a unit square of the plane, as with [`angle_warp`].
fn graded_warp(lines: [Vec<f64>; 2], centre: Uv) -> ([Warp; 2], [Vec<f64>; 2]) {
    let plane = |lines: &[f64], centre: f64| {
        let mut warp = Warp {
            at: lines.to_vec(),
            level: (0..lines.len()).map(|i| i as f64).collect(),
        };
        let middle = warp.map(centre);
        for level in &mut warp.level {
            *level -= middle;
        }
        warp
    };
    let [along_a, along_b] = &lines;
    let [centre_a, centre_b] = centre;
    ([plane(along_a, centre_a), plane(along_b, centre_b)], lines)
}

/// The grid nodes `(i, j)`, `0 < i < columns`, `0 < j < rows`, coarse
/// levels first: points arrive spread out, as a Delaunay triangulation
/// likes them, and each next to one that is already there.
fn grid_order(columns: u32, rows: u32) -> Vec<(u32, u32)> {
    let mut order = Vec::new();
    let mut stride = columns.max(rows).next_power_of_two();
    let top = stride;
    while stride >= 1 {
        let mut reverse = false;
        let mut j = stride;
        while j < rows {
            let mut row = Vec::new();
            let mut i = stride;
            while i < columns {
                let coarser =
                    stride < top && i.is_multiple_of(2 * stride) && j.is_multiple_of(2 * stride);
                if !coarser {
                    row.push((i, j));
                }
                i += stride;
            }
            if reverse {
                row.reverse();
            }
            reverse = !reverse;
            order.extend(row);
            j += stride;
        }
        stride /= 2;
    }
    order
}

/// The boundary of a face, ready to be triangulated: its region in
/// parameter space, and the grid and the scales that go with it.
pub(crate) struct Boundary<'a> {
    param: Param<'a>,
    region: Region,
    low: Uv,
    high: Uv,
    cells: [u32; 2],
    step: Uv,
    /// With the angle criterion on a spline face whose normal turns
    /// unevenly: the plane it is triangulated in, per parameter, and the
    /// lines of its grid ([`angle_warp`]). Tried first; the face is
    /// triangulated as without them where that fails.
    warp: Option<([Warp; 2], [Vec<f64>; 2])>,
    /// The warp is the grid of a spline face whose even grid is refused
    /// as too fine, graded to its shape (`graded.rs`): the face has no
    /// other grid, and is triangulated in that plane alone.
    graded: Option<GradedFace>,
    scale: Uv,
    /// How much further than lengths in space the plane is scaled, per
    /// parameter: 1 but where it is the plane of the grid (see
    /// `face_boundary`).
    stretch: Uv,
    centre: Uv,
    /// No face may grow beyond this many vertices.
    limit: usize,
}

/// A point of parameter space in the plane the triangulation works in.
fn to_plane(uv: Uv, centre: Uv, scale: Uv) -> P2 {
    let ([a, b], [ca, cb], [sa, sb]) = (uv, centre, scale);
    ((a - ca) * sa, (b - cb) * sb)
}

/// The part of its longest side within which a triangle that cannot be
/// refined lies flat against a chord of the boundary (`mesh_face`).
const FLAT_AGAINST: f64 = 1e-6;

/// How many of the triangles still failing after the last round of
/// refinement are looked at for the chords they stand on (`mesh_face`).
const STUCK_LOOKED_AT: usize = 64;

/// The distance from `p` to the segment from `a` to `b`, in the plane.
fn plane_distance_to_segment(p: P2, a: P2, b: P2) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let length2 = dx * dx + dy * dy;
    let t = if length2 > 0.0 {
        (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / length2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let t = if t.is_nan() { 0.0 } else { t };
    (p.0 - a.0 - t * dx).phypot(p.1 - a.1 - t * dy)
}

/// The distance from `p` to the segment from `a` to `b`.
fn distance_to_chord(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    p.distance(nearest_on_chord(p, a, b))
}

/// The point of the segment from `a` to `b` nearest to `p`.
fn nearest_on_chord(p: Vec3, a: Vec3, b: Vec3) -> Vec3 {
    let along = b - a;
    let whole = along.length_squared();
    let s = if positive(whole) {
        ((p - a).dot(along) / whole).clamp(0.0, 1.0)
    } else {
        0.0
    };
    a + along * s
}

/// How far the surface over the middle of the chord from `p` to `q` (in
/// parameter space) lies beside the chord, along the surface: its bulge,
/// when it is more than rounding (`chords_to_refine`).
fn chord_bulge(param: &Param, p: &Bv, q: &Bv) -> Option<f64> {
    let ([pa, pb], [qa, qb]) = (p.uv, q.uv);
    let middle = [0.5 * (pa + qa), 0.5 * (pb + qb)];
    let image = param.eval(middle);
    let (_, [da, db]) = param.derivatives(middle);
    let normal = da.cross(db).normalized()?;
    let beside = image - nearest_on_chord(image, p.pos, q.pos);
    let aside = (beside - normal * beside.dot(normal)).length();
    (aside.is_finite() && aside > SIDE_NOISE * p.pos.distance(q.pos)).then_some(aside)
}

/// What a face asks of the points of its edges ([`Boundary::chords_to_refine`]).
pub(crate) struct Refine {
    /// Chords to cut in two.
    pub(crate) halve: Vec<Chord>,
    /// Chords to cut across from a point of another segment (when
    /// aligning).
    pub(crate) across: Vec<Across>,
    /// Whether two segments of the boundary cross in parameter space,
    /// which no triangulation of the face survives.
    pub(crate) crossed: bool,
}

/// How many times its own bulge (how far the surface over the middle of a
/// chord lies beside the chord, along the surface) another part of the
/// boundary must keep away from the chord, along the surface, for the
/// chord to do.
const NEAR_BULGE: f64 = 4.0;
/// The part of a chord's length below which a bulge is rounding.
const SIDE_NOISE: f64 = 1e-9;

impl Boundary<'_> {
    /// The chords of edges that this face needs cut in two, because the
    /// edges were turned into points without regard to it (`edge.rs`):
    ///
    /// - chords that cross or touch another segment of the boundary. The
    ///   face's edges do not cross, so chords fine enough do not either;
    ///   but an edge that comes nearer to another than the chordal
    ///   tolerance may have a chord that cuts the corner (a hole close to
    ///   a rim, a notch that stops just short of an arc).
    /// - chords that are not what the triangulation takes them for. It
    ///   works in parameter space, where the chord is the straight segment
    ///   between its ends; the surface along that segment must stay near
    ///   the chord. Close to a pole it does not: the segment runs along a
    ///   parallel where the chord cuts across. The limit is twice the
    ///   chordal tolerance: one for the chord's own sag from its curve,
    ///   and one more that the segment's image may be from the curve.
    /// - chords on a curved surface that another part of the boundary
    ///   comes nearer to, along the surface, than [`NEAR_BULGE`] times
    ///   what the chord cuts off beside it: across a strip narrower than
    ///   that the chord passes the other side of the strip, the first
    ///   case again, where the parameters show nothing of it.
    ///
    /// In no particular order, and a chord may be named more than once.
    /// Empty for a boundary that is fine, and for what finer chords cannot
    /// cure: straight edges on a surface whose straight lines are
    /// straight in its parameters, seams, poles.
    pub(crate) fn chords_to_refine(
        &self,
        body: &Body,
        params: &TessParams,
        aligning: bool,
    ) -> Refine {
        let mut across: Vec<Across> = Vec::new();
        let mut crossed = false;
        let tolerance = params.chordal_tolerance;
        let region = &self.region;
        let analytic = !self.param.is_freeform();
        // A straight edge on a plane, a cylinder or a cone is its own
        // chord, in space and in parameters: cutting it changes nothing.
        let curable = |chord: Option<Chord>| -> Option<Chord> {
            let (edge, _) = chord?;
            let curve = &body.edges.get(edge as usize)?.curve;
            (!(analytic && matches!(curve, Curve3::Line(_)))).then_some(chord?)
        };
        struct Segment {
            low: P2,
            high: P2,
            ends: [P2; 2],
            chord: Option<Chord>,
            /// In space: the ends, and for a chord on a curved surface
            /// what it cuts off.
            pos: [Vec3; 2],
            bulge: Option<Bulge>,
        }
        /// The surface point over the middle of a chord's segment in
        /// parameter space, the unit normal there, and how far the point
        /// lies beside the chord, measured along the surface.
        #[derive(Clone, Copy)]
        struct Bulge {
            image: Vec3,
            normal: Vec3,
            aside: f64,
        }
        /// When aligning: `one`'s chord cut across from each end of
        /// `other` whose foot lies inside it, or else in two.
        fn cut_across(
            one: &Segment,
            other: &Segment,
            across: &mut Vec<Across>,
            wanted: &mut Vec<Chord>,
        ) {
            let Some(chord) = one.chord else {
                return;
            };
            let before = across.len();
            let [from, to] = one.pos;
            let along = to - from;
            let whole = along.length_squared();
            for end in other.pos {
                if end == from || end == to {
                    continue;
                }
                let s = (end - from).dot(along) / whole;
                if s > ACROSS_MARGIN && s < 1.0 - ACROSS_MARGIN {
                    across.push((chord, end, other.chord.map(|(edge, _)| edge)));
                }
            }
            if across.len() == before {
                wanted.push(chord);
            }
        }
        let mut segments: Vec<Segment> = Vec::with_capacity(region.segs.len());
        let mut wanted: Vec<Chord> = Vec::new();
        let mut any_curable = false;
        for (n, &(i, j)) in region.segs.iter().enumerate() {
            let (Some(p), Some(q)) = (region.verts.get(i), region.verts.get(j)) else {
                continue;
            };
            let chord = curable(region.chords.get(n).copied().flatten());
            any_curable |= chord.is_some();
            let mut bulge = None;
            if let Some(chord) = chord
                && !self.param.is_plane()
            {
                let ([pa, pb], [qa, qb]) = (p.uv, q.uv);
                let middle = [0.5 * (pa + qa), 0.5 * (pb + qb)];
                let image = self.param.eval(middle);
                // (Not on a face with a graded grid, `graded.rs`: where
                // the parameters race, the surface over the middle of a
                // chord's parameters lies anywhere along the surface, far
                // from the chord and in it all the same (a straight cut
                // across a plane drawn unevenly), and halving the chord
                // brings its halves no nearer. What the chord is held to
                // there is its own curve, by its edge; a triangle that
                // cannot stand on it asks for it, as on any face,
                // `mesh_face`'s `ask`.)
                let off = if self.graded.is_some() {
                    0.0
                } else {
                    distance_to_chord(image, p.pos, q.pos)
                };
                if exceeds(off, 2.0 * tolerance) {
                    wanted.push(chord);
                } else if let Some(angle) = params.angle_for(p.pos.distance(q.pos)) {
                    // The angle criterion along the face: the edge holds
                    // its own tangent to it, but the surface's normal may
                    // turn further along the chord than the tangent does
                    // (an ellipse cut obliquely from a cylinder).
                    let turn = self
                        .param
                        .normal(p.uv)
                        .zip(self.param.normal(q.uv))
                        .and_then(|(x, y)| crate::angle_between(x, y));
                    if turn.is_some_and(|turn| crate::turns_beyond(turn, angle)) {
                        wanted.push(chord);
                    }
                }
                // How far the surface there lies beside the chord, along
                // the surface: a chord of a rim is off a cylinder by its
                // sag, towards the axis, and beside nothing; one that
                // cuts the corner of a curve in the surface is beside it.
                let (_, [da, db]) = self.param.derivatives(middle);
                if self.graded.is_none()
                    && let Some(normal) = da.cross(db).normalized()
                {
                    let along = |v: Vec3| (v - normal * v.dot(normal)).length();
                    let aside = along(image - nearest_on_chord(image, p.pos, q.pos));
                    if aside.is_finite() && aside > SIDE_NOISE * p.pos.distance(q.pos) {
                        bulge = Some(Bulge {
                            image,
                            normal,
                            aside,
                        });
                    }
                }
            }
            let a = to_plane(p.uv, self.centre, self.scale);
            let b = to_plane(q.uv, self.centre, self.scale);
            // (The plane is scaled to lengths in space, or `stretch` times
            // that, so the reach of a bulge there is about its reach in
            // space, times `stretch`.)
            let reach = bulge.map_or(0.0, |bulge| NEAR_BULGE * bulge.aside);
            let [ra, rb] = self.stretch.map(|k| k * reach);
            segments.push(Segment {
                low: (a.0.min(b.0) - ra, a.1.min(b.1) - rb),
                high: (a.0.max(b.0) + ra, a.1.max(b.1) + rb),
                ends: [a, b],
                chord,
                pos: [p.pos, q.pos],
                bulge,
            });
        }
        if let (true, Some(([wa, wb], _))) = (any_curable, &self.warp) {
            // The same crossings in the plane of the warp, which the face
            // is triangulated in first.
            let mut warped: Vec<([P2; 2], Option<Chord>)> = region
                .segs
                .iter()
                .enumerate()
                .filter_map(|(n, &(i, j))| {
                    let (p, q) = (region.verts.get(i)?, region.verts.get(j)?);
                    let plane = |uv: Uv| (wa.map(uv[0]), wb.map(uv[1]));
                    let chord = curable(region.chords.get(n).copied().flatten());
                    Some(([plane(p.uv), plane(q.uv)], chord))
                })
                .collect();
            warped.sort_by(|x, y| x.0[0].0.min(x.0[1].0).total_cmp(&y.0[0].0.min(y.0[1].0)));
            for (n, ([a, b], first)) in warped.iter().enumerate() {
                let right = a.0.max(b.0);
                for ([c, d], second) in warped.iter().skip(n + 1) {
                    if c.0.min(d.0) > right {
                        break;
                    }
                    if first.is_none() && second.is_none() {
                        continue;
                    }
                    if seam_blocked([a.0, a.1], [b.0, b.1], [c.0, c.1], [d.0, d.1]) {
                        wanted.extend(*first);
                        wanted.extend(*second);
                    }
                }
            }
        }
        if any_curable {
            // Every pair of segments whose boxes overlap, found by going
            // through them from left to right.
            segments.sort_by(|x, y| x.low.0.total_cmp(&y.low.0));
            for (n, first) in segments.iter().enumerate() {
                for second in segments.iter().skip(n + 1) {
                    if second.low.0 > first.high.0 {
                        break;
                    }
                    if (first.chord.is_none() && second.chord.is_none())
                        || second.low.1 > first.high.1
                        || first.low.1 > second.high.1
                    {
                        continue;
                    }
                    // (Neighbours along a loop, and loops that touch in a
                    // vertex, meet end to end: that is no crossing.)
                    let ([a, b], [c, d]) = (first.ends, second.ends);
                    if seam_blocked([a.0, a.1], [b.0, b.1], [c.0, c.1], [d.0, d.1]) {
                        crossed = true;
                        match aligning {
                            false => {
                                wanted.extend(first.chord);
                                wanted.extend(second.chord);
                            }
                            true => {
                                cut_across(first, second, &mut across, &mut wanted);
                                cut_across(second, first, &mut across, &mut wanted);
                            }
                        }
                    }
                    // The same in space. A chord that cuts across a strip
                    // narrower than its own bulge passes the other side
                    // of the strip, and the triangles between the two
                    // face backwards, however the two lie in parameter
                    // space (straight and apart, on a strip along a
                    // border of a patch). Measured along the surface:
                    // what lies beside the chord there, not over it.
                    let apart = [a, b].iter().all(|end| !c.eq(end) && !d.eq(end));
                    if apart {
                        for (one, other) in [(first, second), (second, first)] {
                            let (Some(bulge), [from, to]) = (one.bulge, other.pos) else {
                                continue;
                            };
                            let gap = nearest_on_chord(bulge.image, from, to) - bulge.image;
                            let beside = (gap - bulge.normal * gap.dot(bulge.normal)).length();
                            if beside < NEAR_BULGE * bulge.aside {
                                if aligning {
                                    // Halved, as in the rounds before, and
                                    // cut across from the other's ends.
                                    wanted.extend(one.chord);
                                    cut_across(one, other, &mut across, &mut wanted);
                                } else {
                                    wanted.extend(one.chord);
                                }
                            }
                        }
                    }
                }
            }
        }
        Refine {
            halve: wanted,
            across,
            crossed,
        }
    }
}

/// Every chord of the edges of `face` that cutting in two can change: all
/// of them but those of straight edges on a surface whose straight lines
/// are straight in its parameters. What a face asks for whose loops, as
/// polygons, enclose nothing (see [`face_boundary`]).
pub(crate) fn curved_chords(body: &Body, edges: &[Vec<Vec3>], face: &Face) -> Vec<Chord> {
    let freeform = matches!(face.surface, Surface::Bezier(_) | Surface::Nurbs(_));
    let mut chords = Vec::new();
    let coedges = face
        .loops
        .iter()
        .filter_map(|id| body.loop_(*id))
        .flat_map(|loop_| &loop_.coedges);
    for coedge in coedges {
        let id = coedge.edge.0;
        let (Some(edge), Some(points)) = (body.edge(coedge.edge), edges.get(id as usize)) else {
            continue;
        };
        if !freeform && matches!(edge.curve, Curve3::Line(_)) {
            continue;
        }
        let count = u32::try_from(points.len().saturating_sub(1)).unwrap_or(u32::MAX);
        chords.extend((0..count).map(|chord| (id, chord)));
    }
    chords
}

/// The boundary of face `index` of `body`, whose edges are already points.
///
/// `starved` is set when the face is refused because its loops, as the
/// polygons the edge points make of them, enclose no area: a face
/// narrower than the chordal tolerance between a curved edge and its
/// chord (a sliver between a line and a flat arc from the same vertex to
/// the same vertex is, at one chord for the arc, a line there and back).
/// That says nothing about the face, only about the points: with the
/// chords of its curved edges cut in two ([`curved_chords`]) it may well
/// enclose some.
///
/// `borders`: the points of its loops are placed along the borders of
/// its surface where the search did not find them on it
/// ([`along_the_borders`]); asked for only of a face that was refused as
/// the search placed it ([`borders_would_move`]).
/// The loops of face `index` in the parameters of its surface, as a
/// region, with the box it lies in (`low`, `high`) and how wide that is.
/// `paced`: see [`build_ring`].
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn placed<'a>(
    body: &Body,
    edges: &[Vec<Vec3>],
    face: &'a Face,
    index: usize,
    params: &TessParams,
    starved: &mut bool,
    borders: bool,
    paced: bool,
    walk_all: bool,
) -> Result<(Param<'a>, Region, Uv, Uv, Uv), TessError> {
    let loops = loop_points(body, edges, face, index)?;
    let tolerance = params.chordal_tolerance;

    // The loops in parameter space, with the parameters swapped when they
    // wind around the second one.
    let mut found: Option<(Param, Vec<Ring>, f64)> = None;
    let closure = Closure::of(&face.surface);
    for swapped in [false, true] {
        let param = Param {
            surface: &face.surface,
            swapped,
            closure,
        };
        // Loops run counter-clockwise around the outward normal, which is
        // the surface's `∂u × ∂v` unless the face is reversed.
        let sense = if swapped != face.reversed { -1.0 } else { 1.0 };
        let mut rings = Vec::with_capacity(loops.len());
        for (number, points) in loops.iter().enumerate() {
            let loose = loose_by(body, points);
            // The points the search placed on another sheet of a spline
            // surface than their own (one that folds more finely than the
            // search's grid: a turn away on a band between spirals, across
            // the nose of a blade): found again along the loop. Every
            // point the search found on the surface (or within its edge's
            // own tolerance of it) is as it placed it. Under a bound on
            // the work (`walk_all` false: an operation's look at what it
            // made, as the self-check of an import or a feature), only a
            // loop that jumps across its surface as the search placed it
            // is walked, as before 2026-12-01: the work and the outcome of
            // every bounded check stay as they were.
            //
            // A loop that jumps is walked as before 2026-12-01 whatever
            // the body's tolerances (`loose` left out): a loose edge's
            // points within its tolerance of the search's foot a turn away
            // would leave the loop jumping and the face refused, where it
            // was meshed (a loose band between two spirals, its edges at
            // 500 times the linear tolerance; the review of 2026-12-02).
            let walk = Some(tolerance);
            let ring = if walk_all {
                let ring = build_ring(
                    &param, points, &loose, sense, index, number, walk, borders, paced,
                )?;
                if !loose.is_empty() && param.is_freeform() && ring_jumps(&param, &ring, tolerance)
                {
                    build_ring(
                        &param,
                        points,
                        &[],
                        sense,
                        index,
                        number,
                        walk,
                        borders,
                        paced,
                    )?
                } else {
                    ring
                }
            } else {
                let ring = build_ring(
                    &param,
                    points,
                    &[],
                    sense,
                    index,
                    number,
                    None,
                    borders,
                    paced,
                )?;
                if param.is_freeform() && ring_jumps(&param, &ring, tolerance) {
                    build_ring(
                        &param,
                        points,
                        &[],
                        sense,
                        index,
                        number,
                        walk,
                        borders,
                        paced,
                    )?
                } else {
                    ring
                }
            };
            rings.push(ring);
        }
        let around = |k: usize| rings.iter().any(|r| get2(r.winding, k) != 0);
        if rings.iter().any(|r| r.winding.iter().any(|w| w.abs() > 1)) {
            return unsupported(index, "a loop that winds around its surface more than once");
        }
        match (around(0), around(1)) {
            (true, true) => {
                return unsupported(
                    index,
                    "loops that wind around both the axis and the tube of a torus",
                );
            }
            (false, true) if !swapped => continue,
            _ => {
                found = Some((param, rings, sense));
                break;
            }
        }
    }
    let Some((param, rings, sense)) = found else {
        return unsupported(
            index,
            "loops that wind around its surface in a way not handled",
        );
    };
    let winding = rings.iter().filter(|r| r.winding != [0, 0]).count();
    // Loops that all run clockwise bound nothing in a plane. On a closed
    // surface they bound the rest of it: the face is the whole surface
    // with those loops as holes (the zone left of a ball with a hole
    // drilled through it across the sphere's axis).
    let periods = param.periods();
    let around_holes = winding == 0
        && !rings.is_empty()
        && rings
            .iter()
            .all(|r| positive(-r.twice_area(periods) * sense))
        && (closes_to_points(&param) || periods.iter().all(Option::is_some));
    let region = if rings.is_empty() || winding > 0 || around_holes {
        if winding > 2 {
            return fail(
                index,
                "its loops do not bound a region: more than two of them wind around the axis",
            );
        }
        band_region(&param, &rings, sense, index, starved)?
    } else {
        patch_region(&param, &rings, sense, index, starved)?
    };

    // The box the region lies in, and the grid over it.
    let mut low = [f64::INFINITY; 2];
    let mut high = [f64::NEG_INFINITY; 2];
    for v in &region.verts {
        for k in 0..2 {
            let x = get2(v.uv, k);
            if !x.is_finite() {
                return fail(index, "its boundary has no finite surface parameters");
            }
            let (lowest, highest) = (get2(low, k).min(x), get2(high, k).max(x));
            set2(&mut low, k, lowest);
            set2(&mut high, k, highest);
        }
    }
    let span = [get2(high, 0) - get2(low, 0), get2(high, 1) - get2(low, 1)];
    // On a spline surface the parameters of a point are found by a search,
    // to rounding: a boundary that runs there and back along one line (the
    // seam of a whole closed surface, given as an edge) encloses a sliver
    // of that rounding, not nothing. Narrower than this part of the
    // surface's own range, a region is no region.
    let least = |k: usize| -> f64 {
        let (from, to) = get2(param.domain(), k);
        if param.is_freeform() && from.is_finite() && to.is_finite() {
            NO_REGION * (to - from)
        } else {
            0.0
        }
    };
    if !(0..2).all(|k| get2(span, k).is_finite() && get2(span, k) > least(k)) {
        *starved = true;
        return fail(
            index,
            "its loops do not bound a region: they enclose no area on the surface",
        );
    }
    Ok((param, region, low, high, span))
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn face_boundary<'a>(
    body: &Body,
    edges: &[Vec<Vec3>],
    face: &'a Face,
    index: usize,
    params: &TessParams,
    starved: &mut bool,
    borders: bool,
    walk_all: bool,
) -> Result<Boundary<'a>, TessError> {
    let tolerance = params.chordal_tolerance;
    let (mut param, mut region, mut low, mut high, mut span) = placed(
        body, edges, face, index, params, starved, borders, false, walk_all,
    )?;
    let mut graded: Option<GradedFace> = None;
    let cells = if param.is_plane() {
        [1, 1]
    } else {
        let (raw_low, raw_high) = (param.raw(low), param.raw(high));
        match seed_cells(
            &face.surface,
            &param.closure,
            raw_low,
            raw_high,
            params,
            index,
        ) {
            Ok((nu, nv)) => param.order(nu, nv),
            // Too fine for one step a parameter: a grid graded to the
            // shape, where the surface has one (`graded.rs`). A face whose
            // even grid is made keeps it, and its mesh.
            Err(too_fine @ TessError::TooFine { .. }) => {
                let lines = match &face.surface {
                    // (Not on a surface with a pole or a border squeezed
                    // nearly into one: the fan of triangles at a pole is
                    // its own matter, and such a face is as it was.)
                    Surface::Nurbs(_) if craft3d_geom::pole::squeezed(&face.surface) => None,
                    Surface::Nurbs(spline) => crate::graded::lines(
                        spline,
                        param.closure.wrap.iter().any(Option::is_some),
                        raw_low,
                        raw_high,
                        tolerance,
                        f64::from(params.max_segments),
                    ),
                    _ => None,
                };
                let Some(mut grid) = lines else {
                    return Err(too_fine);
                };
                // Its loops once more, with a parameter free at a pole
                // alone (`build_ring`'s `paced`), and the grid over the
                // box they then lie in; as they were where that fails.
                let mut scratch = false;
                if let Ok(again) = placed(
                    body,
                    edges,
                    face,
                    index,
                    params,
                    &mut scratch,
                    borders,
                    true,
                    walk_all,
                ) && again.1.doubt.is_none()
                    && let Surface::Nurbs(spline) = &face.surface
                {
                    // (Over the same box, as the loops of a face without
                    // a pole are: the grid made for it.)
                    let (again_low, again_high) = (again.0.raw(again.2), again.0.raw(again.3));
                    let closes = again.0.closure.wrap.iter().any(Option::is_some);
                    let same = !closes && (again_low, again_high) == (raw_low, raw_high);
                    let paced = if same {
                        None
                    } else {
                        crate::graded::lines(
                            spline,
                            closes,
                            again_low,
                            again_high,
                            tolerance,
                            f64::from(params.max_segments),
                        )
                    };
                    if let Some(paced) = paced {
                        (param, region, low, high, span) = again;
                        grid = paced;
                    } else if same {
                        (param, region, low, high, span) = again;
                    }
                }
                // (A region in doubt is refused when it is meshed, with
                // what was doubted of it in a plane the even grid never
                // came to: refused as before.)
                if region.doubt.is_some() {
                    return Err(too_fine);
                }
                let count = |lines: &[f64]| {
                    u32::try_from(lines.len().saturating_sub(1))
                        .unwrap_or(u32::MAX)
                        .max(1)
                };
                let [along_u, along_v] = &grid.lines;
                let cells = param.order(count(along_u), count(along_v));
                GRADED_GRIDS.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                graded = Some(GradedFace {
                    grid,
                    refused: too_fine,
                });
                cells
            }
            Err(other) => return Err(other),
        }
    };
    let step = [
        get2(span, 0) / f64::from(get2(cells, 0)),
        get2(span, 1) / f64::from(get2(cells, 1)),
    ];
    // No face may grow beyond this many vertices.
    let side = (params.max_segments as usize).saturating_add(1);
    let limit = side.saturating_mul(side).saturating_mul(4);
    finish_boundary(&param, &mut region, step, tolerance, limit, index)?;
    if region.verts.len() > limit {
        return Err(TessError::TooFine {
            patch: index,
            needed_segments: (region.verts.len() as f64).sqrt(),
            max_segments: params.max_segments,
        });
    }

    // Scale the parameters by how fast the surface moves with them, so
    // that "Delaunay" means roughly what it would in space.
    let mut scale = [1.0_f64; 2];
    if !param.is_plane() {
        let mut largest = [0.0_f64; 2];
        for i in 0..5 {
            for j in 0..5 {
                let uv = [
                    get2(low, 0) + get2(span, 0) * f64::from(i) / 4.0,
                    get2(low, 1) + get2(span, 1) * f64::from(j) / 4.0,
                ];
                let (_, [da, db]) = param.derivatives(uv);
                let [la, lb] = &mut largest;
                *la = la.max(da.length());
                *lb = lb.max(db.length());
            }
        }
        for k in 0..2 {
            let l = get2(largest, k);
            if l.is_finite() && l > 0.0 {
                set2(&mut scale, k, l);
            }
        }
    }
    if matches!(face.surface, Surface::Cylinder(_) | Surface::Cone(_)) {
        // Straight along v: how far apart two points are in v does not
        // matter for how well a triangle fits, only how far apart they
        // are around the axis. Squeeze v until the whole face is half a
        // grid column high, so that the triangulation joins points that
        // are neighbours around the axis, along the rulings, also where
        // the two ends of a wall are not parallel.
        let [sa, sb] = scale;
        let [da, _] = step;
        let [_, height] = span;
        let (column, tall) = (0.5 * da * sa, height * sb);
        if column > 0.0 && tall > column {
            scale = [sa, sb * column / tall];
        }
    }
    // With the angle criterion, a torus or a sphere is triangulated in
    // the plane of its grid: each parameter scaled so that a cell of the
    // grid is square. The grid is sized per direction (the chordal
    // tolerance and the angle, each in its own direction), and on a thin
    // fillet the two differ by a hundred: around the axis the surface's
    // normal turns slowly over a long way, across the tube fast over a
    // short one. Scaled to lengths in space such a cell is a sliver, and
    // every point the refinement put in one (its diagonal turns the
    // normal by more than the angle) was joined by Delaunay's rule to
    // points rows away, whose sides turned too far again: the stripes
    // and flange roots of the turbofan had a hundred times the triangles
    // they needed (2026-10-15). In the grid's plane a point added stays
    // among its neighbours. Without the angle the plane is as it was, so
    // that export meshes do not change.
    let mut stretch = [1.0_f64; 2];
    if params.max_angle.is_some() && matches!(face.surface, Surface::Torus(_) | Surface::Sphere(_))
    {
        let ([sa, sb], [da, db]) = (scale, step);
        let square = sa * da / db;
        if square.is_finite() && square > 0.0 && sb > 0.0 {
            stretch = [1.0, square / sb];
            scale = [sa, square];
        }
    }
    let centre = [
        0.5 * (get2(low, 0) + get2(high, 0)),
        0.5 * (get2(low, 1) + get2(high, 1)),
    ];
    let warp = match &graded {
        Some(face) => {
            let [along_u, along_v] = face.grid.lines.clone();
            Some(graded_warp(param.order(along_u, along_v), centre))
        }
        None if param.is_freeform() => angle_warp(&param, low, high, centre, cells, params),
        None => None,
    };
    Ok(Boundary {
        param,
        region,
        low,
        high,
        cells,
        step,
        warp,
        graded,
        scale,
        stretch,
        centre,
        limit,
    })
}

/// Triangulates face `index`, given its boundary.
///
/// `splits` are sides the mesh must not have: segments between two points
/// of the boundary that the mesh of another face has as well
/// (`body.rs`, `shared_rungs`). On a curved face each gets a point of the
/// surface in its middle; a plane face is left as it is.
///
/// `ask` gets the chords of edges that the face cannot be meshed along as
/// they are, when that is why it fails (the error is then a
/// [`TessError::Face`]): a triangle that stands on a chord and cannot be
/// made to face the way the surface does however close to the chord its
/// third corner comes. That is a chord that lies beside the face more
/// than beside the surface, as one along a rim curved far more tightly
/// across the edge than the tolerance (the nose of a slender aerofoil
/// along a loft): within the tolerance of its curve, and still over the
/// next face. Cut in two, it lies four times nearer to the surface.
/// `retry`: the caller cuts such chords and calls again (not in its last
/// round), so a face with a warp ([`angle_warp`]) asks for them rather
/// than fall back to the plane of its scales.
///
/// A mesh in which a point the triangulation added inside the face lies
/// on another point of the face, or within the rounding of its
/// coordinates of one ([`folded_at`]), is no manifold: the face is meshed
/// once more with a triangle that stands square to the surface taken for
/// one that faces neither way (`strict`, [`Work::assess`]), and if that
/// mesh has such a point too, the face is an error that says where. A
/// face whose mesh has none is made as before, bit for bit.
pub(crate) fn mesh_face(
    boundary: &Boundary,
    face: &Face,
    index: usize,
    params: &TessParams,
    splits: &[(Vec3, Vec3)],
    ask: &mut Vec<Chord>,
    retry: bool,
) -> Result<FaceMesh, TessError> {
    let (mesh, fold) = mesh_face_planes(boundary, face, index, params, splits, ask, retry, false)?;
    if fold.is_none() {
        return Ok(mesh);
    }
    let (mesh, fold) = mesh_face_planes(boundary, face, index, params, splits, ask, retry, true)?;
    match fold {
        None => Ok(mesh),
        Some(at) => fail(
            index,
            format!(
                "two points of its mesh lie closer together at ({}, {}, {}) than its \
                 coordinates can tell apart there (one it added inside the face, on another or \
                 within some thousands of units in the last place of one): its triangles would \
                 meet there as no surface's do, or fold to a line in a file; the surface turns \
                 there more sharply than this tolerance or angle can follow (a coarser quality \
                 or tolerance, or the part nearer the origin, may mesh)",
                at.x, at.y, at.z
            ),
        ),
    }
}

/// [`mesh_face`] in the plane of the warp, if any, and else (or where that
/// fails) of the scales, `strict` or not; with the place where its mesh
/// folds, if it does.
#[allow(clippy::too_many_arguments)]
fn mesh_face_planes(
    boundary: &Boundary,
    face: &Face,
    index: usize,
    params: &TessParams,
    splits: &[(Vec3, Vec3)],
    ask: &mut Vec<Chord>,
    retry: bool,
    strict: bool,
) -> Result<(FaceMesh, Option<Vec3>), TessError> {
    if boundary.warp.is_none() {
        return mesh_face_in(boundary, face, index, params, splits, ask, false, strict);
    }
    if let Some(graded) = &boundary.graded {
        // The graded grid is the face's only one. Where the triangles of
        // a face that is flat cannot follow its chords in the plane of
        // that grid (a sheet whose weights no pace of either parameter
        // evens out), the chords are asked for as on any face, but what
        // is said of the face is not that its surface turns away from
        // them, which a flat one does not: it is refused as its even
        // grid was.
        return match mesh_face_in(boundary, face, index, params, splits, ask, true, strict) {
            Err(TessError::Face { .. }) if graded.grid.flat() => Err(graded.refused.clone()),
            done => done,
        };
    }
    // The plane of the warp first. Where it fails for chords of the edges
    // that its triangles cannot follow (along a nose that turns within a
    // few cells), those chords are asked for when the caller can cut them
    // and try again (`retry`), as in the plane of the scales. Otherwise,
    // where it fails (a boundary that the warp makes cross itself, or
    // anything else), the plane of the scales, as without the warp. A
    // budget exceeded is the face's, in either plane.
    let before = ask.len();
    match mesh_face_in(boundary, face, index, params, splits, ask, true, strict) {
        Err(error)
            if !matches!(error, TessError::OverBudget { .. }) && !(retry && ask.len() > before) =>
        {
            ask.truncate(before);
            mesh_face_in(boundary, face, index, params, splits, ask, false, strict)
        }
        done => done,
    }
}

/// [`mesh_face`] in the plane of the boundary's warp (`warped`), or of
/// its scales; with the place where the mesh folds ([`folded_at`]).
#[allow(clippy::too_many_arguments)]
fn mesh_face_in(
    boundary: &Boundary,
    face: &Face,
    index: usize,
    params: &TessParams,
    splits: &[(Vec3, Vec3)],
    ask: &mut Vec<Chord>,
    warped: bool,
    strict: bool,
) -> Result<(FaceMesh, Option<Vec3>), TessError> {
    let (param, region) = (boundary.param, &boundary.region);
    let warp = boundary.warp.as_ref().filter(|_| warped);
    if let Some(doubt) = &region.doubt {
        return Err(doubt.clone());
    }
    let (low, high, cells, step) = (boundary.low, boundary.high, boundary.cells, boundary.step);
    let (scale, centre, limit) = (boundary.scale, boundary.centre, boundary.limit);
    let tolerance = params.chordal_tolerance;

    // The boundary must be closed in parameter space as it is in space. A
    // chord is taken for the straight segment between its ends in
    // parameter space, so the surface along that segment must be near the
    // chord. Where it is further from it than the chord is long (and than
    // the tolerance allows), the two ends are neighbours in space and far
    // apart in parameters: the boundary jumps across the surface, as it
    // does over the seam of a surface that closes on itself without a
    // period known here. What is triangulated then is not the face.
    // (Chords the parameters merely distort were cut finer before this,
    // `Boundary::chords_to_refine`; they end up shorter than they stray.
    // Not on a face with a graded grid, whose parameters race: its
    // surface is one that does not close, `graded.rs`.)
    if !param.is_plane() && boundary.graded.is_none() {
        for (n, &(i, j)) in region.segs.iter().enumerate() {
            let Some((edge, _)) = region.chords.get(n).copied().flatten() else {
                continue;
            };
            let (Some(p), Some(q)) = (region.verts.get(i), region.verts.get(j)) else {
                continue;
            };
            let ([pa, pb], [qa, qb]) = (p.uv, q.uv);
            let image = param.eval([0.5 * (pa + qa), 0.5 * (pb + qb)]);
            let off = distance_to_chord(image, p.pos, q.pos);
            if exceeds(off, 2.0 * tolerance) && exceeds(off, p.pos.distance(q.pos)) {
                return fail(
                    index,
                    format!(
                        "its boundary is not closed in parameter space: between two \
                         neighbouring points of edge {edge} it jumps across the surface (the \
                         surface closes on itself in a way that is not recognised, or the edge \
                         does not lie on it)"
                    ),
                );
            }
        }
    }

    let explain = |error: CdtError| -> TessError {
        let reason = match error {
            CdtError::NonFinite => "its boundary has points that are not finite",
            CdtError::Degenerate => {
                "its boundary cannot be triangulated: points of it coincide or its loops \
                 enclose no area in parameter space"
            }
            CdtError::Crossing => {
                "its loops do not bound a region: the boundary crosses itself in parameter space"
            }
            CdtError::Open => {
                "its loops do not bound a region: the boundary is not closed in parameter space"
            }
            CdtError::TooMany => {
                return TessError::TooFine {
                    patch: index,
                    needed_segments: f64::from(params.max_segments) * 2.0 + 2.0,
                    max_segments: params.max_segments,
                };
            }
            CdtError::Internal => {
                return TessError::Internal(format!(
                    "face {index}: the triangulation lost track of its own triangles"
                ));
            }
            CdtError::TooSlow => SLOW_TRIANGULATION,
        };
        // On a graded face these are said of its boundary in the plane of
        // the graded grid, where cells of no width on a surface whose
        // weights the numbers do not hold bring two points to one place:
        // not of the face, which is refused as its even grid was.
        if let Some(graded) = &boundary.graded {
            return graded.refused.clone();
        }
        TessError::Face {
            face: index,
            reason: reason.into(),
        }
    };

    let corners = match warp {
        Some(([wa, wb], _)) => (
            (wa.map(low[0]), wb.map(low[1])),
            (wa.map(high[0]), wb.map(high[1])),
        ),
        None => (
            (
                (low[0] - centre[0]) * scale[0],
                (low[1] - centre[1]) * scale[1],
            ),
            (
                (high[0] - centre[0]) * scale[0],
                (high[1] - centre[1]) * scale[1],
            ),
        ),
    };
    let mut work = Work {
        param,
        cdt: Cdt::new(corners.0, corners.1, limit).map_err(explain)?,
        uv: Vec::new(),
        pos: Vec::new(),
        free: Vec::new(),
        centre,
        scale,
        warp: warp.map(|(planes, _)| planes.clone()),
        tolerance,
        angle: params.max_angle.filter(|_| !param.is_plane()),
        angle_floor: crate::ANGLE_FLOOR * tolerance,
        normals: Vec::new(),
        strict,
        graded: boundary.graded.as_ref(),
        measured: std::cell::Cell::new(0),
        searched: std::cell::Cell::new(0),
        most_measured: u64::MAX,
        most_searched: u64::MAX,
    };
    // With a triangle budget, the face stops as soon as it is certain to
    // have more triangles than that on its own. The count it gives is
    // then a floor of what it would have had: the region in parameter
    // space is a polygon with holes, and a triangulation of it with `i`
    // points inside has `2 i + b + 2 h - 2` triangles (`b` points on the
    // boundary, `h` holes), of which at most `b` lose their area at a
    // pole (each has a side of the boundary between two points that are
    // one point in space, and each such side has one triangle). So the
    // mesh has at least `2 i - 2` triangles, and every point added
    // (seeding or refinement) is inside. A function of the face and the
    // parameters, as the order of the points is.
    let over_budget = |interior: usize| -> Option<TessError> {
        let max_triangles = params.max_triangles?;
        let floor = interior.saturating_mul(2).saturating_sub(2);
        (floor > max_triangles).then_some(TessError::OverBudget {
            triangles: floor,
            faces: 1,
            max_triangles,
        })
    };

    // Boundary points, in an order that jumps around the boundary (a
    // fixed stride near the golden ratio of their number): inserting
    // neighbours one after the other makes long thin fans that the next
    // point has to undo.
    let count = region.verts.len();
    let mut stride = ((count as f64) * 0.618) as usize;
    let coprime = |mut a: usize, mut b: usize| {
        while b != 0 {
            (a, b) = (b, a % b);
        }
        a == 1
    };
    while stride > 1 && !coprime(stride, count) {
        stride -= 1;
    }
    let stride = stride.max(1);
    let mut vertex_of: Vec<u32> = vec![0; count];
    for n in 0..count {
        let i = (n * stride) % count;
        let Some(&v) = region.verts.get(i) else {
            continue;
        };
        let id = work
            .cdt
            .insert_boundary(work.plane(v.uv))
            .map_err(explain)?;
        match work.vertex(id) {
            None => work.record(id, v.uv, v.pos, v.free).map_err(explain)?,
            Some((_, pos, _)) => {
                if pos != v.pos {
                    // (In the plane of a graded grid: see `explain`.)
                    if let Some(graded) = &boundary.graded {
                        return Err(graded.refused.clone());
                    }
                    return fail(
                        index,
                        "its boundary passes twice through one place on the surface with \
                         different points",
                    );
                }
            }
        }
        if let Some(slot) = vertex_of.get_mut(i) {
            *slot = id;
        }
    }
    for &(i, j) in &region.segs {
        let (Some(&a), Some(&b)) = (vertex_of.get(i), vertex_of.get(j)) else {
            continue;
        };
        work.cdt.constrain(a, b).map_err(explain)?;
    }
    // When the refinement cannot go on at the triangles `stuck`: the
    // chords of edges they stand on, or lie flat against, go to `ask`,
    // and the error says so; without such chords, `None`. (Cut after cut
    // towards a chord that the surface turns away from, the third corner
    // ends within rounding of it, and the triangle may by then be one
    // row away from the chord: flat against it, not on it.)
    let along_chords = |work: &Work, stuck: &[usize], ask: &mut Vec<Chord>| -> Option<TessError> {
        let before = ask.len();
        for &t in stuck {
            let Some(view) = work.cdt.triangle(t) else {
                continue;
            };
            let [x, y, z] = view.v;
            for (constrained, (p, q)) in view.constrained.into_iter().zip([(y, z), (z, x), (x, y)])
            {
                if !constrained {
                    continue;
                }
                let found = region
                    .segs
                    .iter()
                    .zip(&region.chords)
                    .find_map(|(&(i, j), chord)| {
                        let (a, b) = (vertex_of.get(i).copied()?, vertex_of.get(j).copied()?);
                        ((a, b) == (p, q) || (a, b) == (q, p)).then_some(*chord)?
                    });
                if let Some(chord) = found {
                    ask.push(chord);
                }
            }
            let [Some(a), Some(b), Some(c)] = view.v.map(|v| work.vertex(v)) else {
                continue;
            };
            let corners = [a.0, b.0, c.0].map(|uv| work.plane(uv));
            let longest = corners
                .iter()
                .zip(corners.iter().cycle().skip(1))
                .map(|(p, q)| (p.0 - q.0).phypot(p.1 - q.1))
                .fold(0.0_f64, f64::max);
            let mut flat_against: Option<(f64, Chord)> = None;
            // Failing that, the nearest chord whose bulge the triangle
            // lies within (see below).
            let mut in_bulge: Option<(f64, Chord)> = None;
            for (&(i, j), chord) in region.segs.iter().zip(&region.chords) {
                let (Some(chord), Some(p), Some(q)) =
                    (chord, region.verts.get(i), region.verts.get(j))
                else {
                    continue;
                };
                let (from, to) = (work.plane(p.uv), work.plane(q.uv));
                let off = corners
                    .iter()
                    .map(|&corner| plane_distance_to_segment(corner, from, to))
                    .fold(0.0_f64, f64::max);
                if off <= FLAT_AGAINST * longest && flat_against.is_none_or(|(o, _)| off < o) {
                    flat_against = Some((off, *chord));
                }
                // A chord whose middle the surface passes beside, along
                // the surface (a chord of a circle in a tangent plane at
                // the rim of a fillet, which bulges out of the face by
                // its sag): a point of the face nearer to it than that
                // lies beyond it in space, and every triangle between the
                // two faces backwards. Cut after cut, the refinement
                // moves towards the chord without end. (The plane is
                // scaled to lengths in space.)
                if in_bulge.is_none_or(|(o, _)| off < o)
                    && chord_bulge(&work.param, p, q).is_some_and(|aside| off <= NEAR_BULGE * aside)
                {
                    in_bulge = Some((off, *chord));
                }
            }
            if let Some((_, chord)) = flat_against.or(in_bulge) {
                ask.push(chord);
            }
        }
        if ask.len() == before {
            // Failing those, every chord of the face that no triangle can
            // stand on facing the way the surface does (`Work::carries`):
            // where the refinement got stuck does not matter then, the
            // face cannot be meshed on that chord.
            for (&(i, j), chord) in region.segs.iter().zip(&region.chords) {
                let (Some(chord), Some(p), Some(q)) =
                    (chord, region.verts.get(i), region.verts.get(j))
                else {
                    continue;
                };
                if !work.carries(p, q, low, high) {
                    ask.push(*chord);
                }
            }
        }
        let (edge, _) = *ask.get(before)?;
        Some(TessError::Face {
            face: index,
            reason: format!(
                "the surface turns away from the chords of edge {edge} faster than triangles \
                 on them can follow at this tolerance; use a finer tolerance"
            ),
        })
    };
    // When the refinement cannot go on at the triangles `stuck` and no
    // chord is to blame: a tolerance finer than the numbers resolve
    // (the triangle is still as large as the tolerance) is `TooFine`
    // without a count (`needed_segments` infinite), as a coarser one
    // cures it; otherwise the triangles are far smaller
    // than the tolerance and still fail, which no tolerance cures, and
    // the error says so instead of asking for segments it never counted.
    let unresolved = |work: &Work, stuck: &[usize], settled: bool| -> TessError {
        let longest = stuck.first().and_then(|&t| {
            let view = work.cdt.triangle(t)?;
            let [Some(a), Some(b), Some(c)] = view.v.map(|v| work.vertex(v)) else {
                return None;
            };
            Some(
                a.1.distance(b.1)
                    .max(b.1.distance(c.1))
                    .max(c.1.distance(a.1)),
            )
        });
        match longest {
            Some(longest) if longest < work.tolerance => TessError::Face {
                face: index,
                reason: format!(
                    "{}: a triangle {longest:.1e} across, far within the tolerance of \
                     {:.1e}, is still off the surface or faces against it (the surface folds \
                     or turns there faster than its parameters resolve)",
                    if settled {
                        "its refinement did not settle"
                    } else {
                        "its refinement cannot go on"
                    },
                    work.tolerance
                ),
            },
            _ => TessError::TooFine {
                patch: index,
                needed_segments: f64::INFINITY,
                max_segments: params.max_segments,
            },
        }
    };
    if work.cdt.classify().map_err(explain)? == 0 {
        return fail(
            index,
            "its loops do not bound a region: they enclose no area on the surface",
        );
    }
    // What was added so far is the boundary.
    let boundary_vertices = work.uv.len();
    // What a graded face may measure and search: by its own size.
    let (across, along) = (
        u64::from(get2(cells, 0).max(1)),
        u64::from(get2(cells, 1).max(1)),
    );
    let points = across
        .saturating_mul(along)
        .saturating_add(boundary_vertices as u64);
    work.most_measured = GRADED_MEASURES
        .saturating_mul(points)
        .max(GRADED_MEASURES_AT_LEAST);
    work.most_searched = GRADED_SEARCHES
        .saturating_mul(boundary_vertices as u64)
        .max(GRADED_SEARCHES_AT_LEAST);
    // A graded face out of work is refused as its even grid was (but see
    // where it is asked: for chords of edges first).
    let refused = |work: &Work| -> Option<TessError> {
        let graded = work.graded.filter(|_| work.out_of_work())?;
        Some(graded.refused.clone())
    };

    if !work.param.is_plane() {
        // Seed with the grid, away from the boundary: a point just inside
        // a boundary chord makes a triangle that stands on its side.
        // On the grid of the warp, each cell a unit square of its plane.
        let lines = warp.map(|(_, lines)| lines);
        let [columns, rows] = match lines {
            Some(lines) => lines
                .each_ref()
                .map(|line| u32::try_from(line.len().saturating_sub(1)).unwrap_or(0)),
            None => cells,
        };
        let plane_step = match lines {
            Some(_) => 1.0,
            None => (step[0] * scale[0]).min(step[1] * scale[1]),
        };
        for (i, j) in grid_order(columns, rows) {
            let uv = match lines {
                Some([along_a, along_b]) => {
                    let (Some(&a), Some(&b)) = (along_a.get(i as usize), along_b.get(j as usize))
                    else {
                        continue;
                    };
                    [a, b]
                }
                None => [
                    low[0] + step[0] * f64::from(i),
                    low[1] + step[1] * f64::from(j),
                ],
            };
            let added = work
                .cdt
                .insert_interior(work.plane(uv), 0.3 * plane_step)
                .map_err(explain)?;
            if let Interior::Added(v) = added {
                let pos = work.param.eval(uv);
                work.record(v, uv, pos, None).map_err(explain)?;
                if let Some(over) = over_budget(work.uv.len() - boundary_vertices) {
                    return Err(over);
                }
            }
        }

        // The sides this mesh may not have, each cut in its middle (the
        // triangles change with every cut: look again after each).
        for _ in 0..splits.len() {
            let mut cut = None;
            'search: for t in 0..work.cdt.triangle_count() {
                let Some(view) = work.cdt.triangle(t).filter(|view| view.inside) else {
                    continue;
                };
                let [Some(a), Some(b), Some(c)] = view.v.map(|v| work.vertex(v)) else {
                    continue;
                };
                let [c0, c1, c2] = view.constrained;
                let sides = [(c0, b.1, c.1), (c1, c.1, a.1), (c2, a.1, b.1)];
                for (i, (constrained, from, to)) in sides.into_iter().enumerate() {
                    let named =
                        |&(p, q): &(Vec3, Vec3)| (p == from && q == to) || (p == to && q == from);
                    if !constrained && splits.iter().any(named) {
                        cut = Some((t, i));
                        break 'search;
                    }
                }
            }
            let Some((t, i)) = cut else { break };
            match work.split_edge(t, i) {
                Ok(()) => {}
                // No room for a point there: `body.rs` finds the side
                // still shared and says so.
                Err(CdtError::Degenerate) => break,
                Err(e) => return Err(explain(e)),
            }
        }

        // Measure every triangle, improve the ones that fail, and again
        // for the triangles that changed, until none fails; and, in the
        // warped plane of a face whose grid is even, stop where the cuts
        // for triangles that face away from the surface outgrow the face
        // (`FACING_CUTS_PER_TRIANGLE`): the plane of the scales is tried
        // next (`mesh_face_planes`). Nowhere else, where nothing follows:
        // there the refinement runs as before 2026-12-01.
        let mut measured: Vec<u32> = Vec::new();
        let mut done = false;
        let seeded = work.cdt.triangle_count();
        let most_facing = if warp.is_some() && boundary.graded.is_none() {
            Some(
                seeded
                    .saturating_mul(FACING_CUTS_PER_TRIANGLE)
                    .max(FACING_CUTS_AT_LEAST),
            )
        } else {
            None
        };
        let mut facing = 0_usize;
        for _ in 0..200 {
            let total = work.cdt.triangle_count();
            measured.resize(total, u32::MAX);
            let mut failing: Vec<(usize, u32, Action)> = Vec::new();
            for t in 0..total {
                let Some(view) = work.cdt.triangle(t) else {
                    continue;
                };
                if !view.inside || measured.get(t) == Some(&view.generation) {
                    continue;
                }
                match work.assess(t) {
                    Action::Keep => {
                        if let Some(slot) = measured.get_mut(t) {
                            *slot = view.generation;
                        }
                    }
                    action => failing.push((t, view.generation, action)),
                }
                // A graded face out of work. As a face whose refinement
                // ends on its own: where its failing triangles stand on
                // or against chords of edges (too coarse for triangles
                // to face the surface's way between them), those are
                // asked for, and the face is meshed again on finer ones;
                // else it is refused.
                if let Some(refused) = refused(&work) {
                    let stuck: Vec<usize> = failing
                        .iter()
                        .map(|&(t, ..)| t)
                        .take(STUCK_LOOKED_AT)
                        .collect();
                    return Err(along_chords(&work, &stuck, ask).unwrap_or(refused));
                }
            }
            if failing.is_empty() {
                done = true;
                break;
            }
            if let Some(over) = over_budget(work.uv.len() - boundary_vertices) {
                return Err(over);
            }
            if most_facing.is_some_and(|most| facing > most) {
                // (Not the face's last word: the plane of the scales is
                // tried next.)
                return fail(
                    index,
                    format!(
                        "its triangles keep facing away from the surface however finely they are \
                         cut in the warped plane ({facing} cuts for {seeded} triangles to begin \
                         with)"
                    ),
                );
            }
            for (t, generation, action) in failing {
                // Changed by an earlier split in this round: next round.
                if work.cdt.triangle(t).map(|view| view.generation) != Some(generation) {
                    continue;
                }
                if matches!(action, Action::Face(_)) {
                    facing = facing.saturating_add(1);
                }
                let split = match action {
                    Action::SplitEdge(i) | Action::Face(Some(i)) => match work.split_edge(t, i) {
                        Err(CdtError::Degenerate) => work.split_triangle(t),
                        other => other,
                    },
                    Action::Turn(i) => match work.split_edge(t, i) {
                        // No room for a point: the angle is a wish, the
                        // triangle stays as it is.
                        Err(CdtError::Degenerate) => {
                            if let Some(slot) = measured.get_mut(t) {
                                *slot = generation;
                            }
                            Ok(())
                        }
                        other => other,
                    },
                    _ => work.split_triangle(t),
                };
                match split {
                    Ok(()) => {}
                    // No room left for a point between its corners: the
                    // tolerance is beyond what the numbers can resolve,
                    // or the triangle was squeezed against a chord that
                    // the surface turns away from (`ask`).
                    Err(CdtError::Degenerate) => {
                        // This one first, then the others still failing.
                        let stuck: Vec<usize> = std::iter::once(t)
                            .chain(
                                (0..work.cdt.triangle_count())
                                    .filter(|&s| s != t && !matches!(work.assess(s), Action::Keep)),
                            )
                            .take(STUCK_LOOKED_AT)
                            .collect();
                        return Err(along_chords(&work, &stuck, ask)
                            .unwrap_or_else(|| unresolved(&work, &stuck, false)));
                    }
                    Err(e) => return Err(explain(e)),
                }
            }
        }
        if !done {
            // (A few are enough to name the chords; each is held against
            // every segment of the boundary.)
            let stuck: Vec<usize> = (0..work.cdt.triangle_count())
                .filter(|&t| !matches!(work.assess(t), Action::Keep))
                .take(STUCK_LOOKED_AT)
                .collect();
            return Err(
                along_chords(&work, &stuck, ask).unwrap_or_else(|| unresolved(&work, &stuck, true))
            );
        }
    }

    // The triangles, facing outward, over the vertices they use.
    let flip = work.param.swapped != face.reversed;
    let outward = if face.reversed { -1.0 } else { 1.0 };
    let mut mesh = FaceMesh::default();
    let mut index_of: Vec<u32> = vec![u32::MAX; work.uv.len()];
    // Empty for every surface but a spline surface with a pole.
    let poles = craft3d_geom::pole::poles(work.param.surface);
    for t in 0..work.cdt.triangle_count() {
        let Some(view) = work.cdt.triangle(t).filter(|view| view.inside) else {
            continue;
        };
        let [Some(a), Some(b), Some(c)] = view.v.map(|v| work.vertex(v)) else {
            return Err(explain(CdtError::Internal));
        };
        // The sides on the boundary of the region, also those of a
        // triangle that is dropped below: in space its two other sides
        // are one segment, and what lies beyond the one that is no
        // constraint ends on it.
        let [c0, c1, c2] = view.constrained;
        let [va, vb, vc] = view.v;
        let on_boundary = |v: u32| {
            v.checked_sub(FIRST_VERTEX)
                .is_some_and(|i| (i as usize) < boundary_vertices)
        };
        let sides = [
            (c0, (b, c), (vb, vc)),
            (c1, (c, a), (vc, va)),
            (c2, (a, b), (va, vb)),
        ];
        for (constrained, (from, to), (v, w)) in sides {
            if from.1 == to.1 {
                continue;
            }
            if constrained {
                mesh.border
                    .push(if flip { (to.1, from.1) } else { (from.1, to.1) });
            } else if v < w && on_boundary(v) && on_boundary(w) {
                // (Each such side is seen from both its triangles.)
                mesh.rungs.push((from.1, to.1));
            }
        }
        if a.1 == b.1 || b.1 == c.1 || c.1 == a.1 {
            // One point in space on two corners (a pole): no area, and
            // the neighbours on either side already meet there.
            continue;
        }
        let area = (b.1 - a.1).cross(c.1 - a.1).length_squared();
        if !(area > 0.0 && area.is_finite()) {
            return fail(
                index,
                "its surface folds three distinct points onto one line (a triangle without area)",
            );
        }
        let mut corners = [0_u32; 3];
        for (slot, v) in corners.iter_mut().zip(view.v) {
            let i = v
                .checked_sub(FIRST_VERTEX)
                .map_or(usize::MAX, |i| i as usize);
            let (Some(known), Some(vertex)) = (index_of.get_mut(i), work.vertex(v)) else {
                return Err(explain(CdtError::Internal));
            };
            if *known == u32::MAX {
                *known =
                    u32::try_from(mesh.positions.len()).map_err(|_| TessError::TooManyVertices)?;
                mesh.positions.push(vertex.1);
                let normal = work.param.vertex_normal(vertex.0, &poles);
                mesh.normals
                    .push(normal.map_or(Vec3::ZERO, |n| n * outward));
            }
            *slot = *known;
        }
        let [a, b, c] = corners;
        mesh.triangles
            .push(if flip { [a, c, b] } else { [a, b, c] });
    }
    if mesh.triangles.is_empty() {
        return fail(
            index,
            "its loops do not bound a region: they enclose no area on the surface",
        );
    }
    let fold = folded_at(&work.pos, boundary_vertices);
    Ok((mesh, fold))
}

/// Where a face's mesh folds onto itself, if it does: a point its
/// triangulation added inside the face's region (`positions` after the
/// first `boundary` ones) that lies on another point of the face's mesh,
/// or nearer to one than the rounding of their coordinates
/// (`ROUNDED_AWAY` times the largest of the two points' coordinates:
/// about four thousand units in the last place).
///
/// The sides inside a region are each shared by two triangles in the
/// parameter plane, by the making of the triangulation, and the sides on
/// its boundary are held to the edges' chords (`body.rs`,
/// `closes_along_edges`). That makes the mesh a closed manifold in space
/// as long as the map from the plane into space is one to one, which a
/// surface's parameters are not everywhere: the two sides of a seam are
/// one curve, and a pole is one point however long its border. Points
/// that the topology makes one there are points of the boundary (an
/// edge's, a seam's, a pole's), and share their place by construction. A
/// point added inside that lands on another (cut after cut towards a seam
/// from both sides of it, or onto a pole or a chord's end) is two
/// vertices to the triangulation and one to the body: the triangles round
/// both meet there, and four of them on one side where two points do; a
/// few units in the last place apart they are one place to every program
/// that reads the mesh.
///
/// Its work is charged (`craft3d_geom::allowance`) and counted
/// ([`fold_work`]): that of sorting the face's points, whatever their
/// layout ([`fold_search`]).
fn folded_at(positions: &[Vec3], boundary: usize) -> Option<Vec3> {
    let (found, steps) = fold_search(positions, boundary);
    FOLD_WORK.fetch_add(steps, std::sync::atomic::Ordering::Relaxed);
    craft3d_geom::allowance::charge(steps.div_ceil(craft3d_geom::allowance::ARITHMETIC_PER_UNIT));
    found
}

/// The comparisons [`folded_at`] has made since the process started (a
/// sort of `n` points counted as `n` times the bits of `n`): a function
/// of the faces meshed, for a benchmark to hold the check to.
pub fn fold_work() -> u64 {
    FOLD_WORK.load(std::sync::atomic::Ordering::Relaxed)
}

static FOLD_WORK: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// How many times, since the process started, a face's boundary was given
/// a grid graded to its shape (`graded.rs`) because its even grid was
/// refused as too fine: once for every round of a body's tessellation
/// that places such a face. Nought for every body whose faces all have
/// their even grids, which is how a test holds that a change to the
/// graded grid cannot have moved a mesh that was made without it.
pub fn graded_grids() -> u64 {
    GRADED_GRIDS.load(std::sync::atomic::Ordering::Relaxed)
}

static GRADED_GRIDS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// The bits each of a cell's two coordinates keeps in a key of
/// [`fold_search`] (above the [`Z_BITS`] and the point's index, in the 32
/// below): a cell is `2 ROUNDED_AWAY` times the face's largest
/// coordinate, so no coordinate lies more than `0.5e12 < 2³⁹` cells from
/// the origin.
const CELL_BITS: u32 = 40;

/// The low bits of a point's cell in `z` that a key of [`fold_search`]
/// keeps, between its cells in `x` and `y` and its index: two points of
/// one column whose bits there are not the same or one apart (round the
/// end) lie two cells or more apart in `z`, more than a pair can that is
/// one place, and are passed over without reading where they are.
const Z_BITS: u32 = 16;

/// [`folded_at`]'s search, and the comparisons it made.
///
/// Two points nearer than `ROUNDED_AWAY` times their largest coordinate
/// are nearer than half a cell (`2 ROUNDED_AWAY` times the face's largest
/// coordinate) in each coordinate, so their cells in `x` and in `y` are
/// the same or neighbours: a pair that straddles a cell's edge lies in
/// two neighbouring cells, and both are looked in (the quotient by the
/// cell is rounded by a few units in the last place of numbers below
/// `2³⁹`, far less than the half cell to spare). The points are sorted by
/// their cell in `x`, then in `y` (one key of 128 bits each, with the
/// low bits of the cell in `z` and the point's index), and a column of
/// more than two points (one cell in `x` and one in `y`) by `z` as well.
/// Each point is held against the points after it in its own column up
/// to a cell further in `z`, then, by binary search, against those of the
/// next column in `y` and of the three columns beside it in the next cell
/// in `x`, where those cells hold points at all: every pair that can be
/// near once, nothing more than a cell away. So the work is the sort's
/// and a few comparisons a point, however the points lie: a face turned a
/// quarter, whose points stand in rows that agree in `x` to a few units
/// in the last place, costs what any face does (the sweep in `x` alone
/// that came first compared every pair of such a row: a torus of two
/// million triangles turned so took three times as long to mesh,
/// 2026-11-15). Most points are alone in their column with no column
/// beside it, and are passed over unread; a column of two (a symmetric
/// body's points mirrored in `z`, x and y the same) with none beside it
/// is one comparison of the bits of its keys, and its points are read
/// only where those cannot tell them apart (a sort of every such pair by
/// `z` cost a symmetric torus of two million triangles a third more
/// than the check had cost before, 2026-11-15). What is found, and which
/// point of a pair is said, is the same as in the order of the sweep.
fn fold_search(positions: &[Vec3], boundary: usize) -> (Option<Vec3>, u64) {
    if positions.len() <= boundary {
        return (None, 0);
    }
    // (A point that is not finite is the triangles' to refuse; −0 and 0
    // fall in one cell and are no distance apart.)
    let finite = |p: &Vec3| p.x.is_finite() && p.y.is_finite() && p.z.is_finite();
    let mut reach = 0.0_f64;
    for p in positions {
        // (One comparison with the running largest a point, not three.)
        let own = p.x.abs().max(p.y.abs()).max(p.z.abs());
        if own > reach && finite(p) {
            reach = own;
        }
    }
    if !positive(reach) {
        // Every finite point on the origin: one place.
        let at_origin = || {
            positions
                .iter()
                .enumerate()
                .filter(|(_, p)| finite(p))
                .map(|(i, _)| i)
        };
        let fold = at_origin().nth(1).is_some() && at_origin().any(|i| i >= boundary);
        return (fold.then_some(Vec3::ZERO), positions.len() as u64);
    }
    let cell = 2.0 * ROUNDED_AWAY * reach;
    // (A product by the inverse is rounded once more than the quotient: a
    // few units in the last place of numbers below 2³⁹, still far less
    // than the half cell to spare.)
    let per_cell = 1.0 / cell;
    let half = 1_i64 << (CELL_BITS - 1);
    let quantize = |c: f64| -> u128 {
        // Within ±2³⁹ by the size of a cell; clamped all the same (to
        // whole numbers, so the floor of the clamped is the clamped floor).
        // The floor as the cast's truncation, one less where that went
        // up: exact below 2⁵³, and no call into the platform's library as
        // `f64::floor` is where the processor has no instruction for it.
        let q = (c * per_cell).clamp(-(half as f64) + 1.0, half as f64 - 1.0);
        let whole = q as i64;
        let floor = if (whole as f64) > q { whole - 1 } else { whole };
        u128::from((floor + half).unsigned_abs())
    };
    let mut keys: Vec<u128> = Vec::with_capacity(positions.len());
    for (i, p) in positions.iter().enumerate() {
        let Ok(i) = u32::try_from(i) else { break };
        if finite(p) {
            let z = quantize(p.z) & ((1 << Z_BITS) - 1);
            keys.push(
                (quantize(p.x) << (CELL_BITS + Z_BITS + 32))
                    | (quantize(p.y) << (Z_BITS + 32))
                    | (z << 32)
                    | u128::from(i),
            );
        }
    }
    // The bits of `m`: a sort's comparisons per point, a search's steps.
    let bits = |m: usize| u64::from(usize::BITS - m.leading_zeros());
    let n = keys.len();
    let mut keys = sorted_keys(keys);
    let mut steps = (n as u64).saturating_mul(bits(n));
    let column = |k: u128| k >> (Z_BITS + 32);
    let slab = |k: u128| k >> (CELL_BITS + Z_BITS + 32);
    // Whether two keys' cells in `z` may be neighbours: the same or one
    // apart in their low bits, round the end.
    let near_in_z = |a: u128, b: u128| {
        let low = |k: u128| (k >> 32) & ((1 << Z_BITS) - 1);
        let apart = low(a).wrapping_sub(low(b)) & ((1 << Z_BITS) - 1);
        apart <= 1 || apart == (1 << Z_BITS) - 1
    };
    let at = |k: u128| -> (usize, Vec3) {
        // The low 32 bits are the index (`u32` above).
        let i = (k & 0xffff_ffff) as usize;
        (i, positions.get(i).copied().unwrap_or(Vec3::ZERO))
    };
    // By `z`, then by key: the order of a column's points.
    let by_z = |a: u128, b: u128| at(a).1.z.total_cmp(&at(b).1.z).then(a.cmp(&b));
    // Where the run of keys from `from` with one `part` ends (or `to`).
    let run_end = |keys: &[u128], from: usize, to: usize, part: &dyn Fn(u128) -> u128| -> usize {
        let Some(&head) = keys.get(from) else {
            return from;
        };
        let length = keys.get(from..to).map_or(0, |rest| {
            rest.iter().take_while(|&&k| part(k) == part(head)).count()
        });
        from + length.max(1)
    };
    // A column of more than two points, by `z` (then by key: one order).
    // A column of two is put in that order only where the sweep walks it
    // (below); one looked in is searched whole.
    let mut first = 0;
    while first < n {
        let end = run_end(&keys, first, n, &column);
        if end - first > 2
            && let Some(run) = keys.get_mut(first..end)
        {
            run.sort_unstable_by(|&a, &b| by_z(a, b));
            steps = steps.saturating_add(((end - first) as u64).saturating_mul(bits(end - first)));
        }
        first = end;
    }
    let one_place = |(a, p): (usize, Vec3), (b, q): (usize, Vec3)| {
        // Within the rounding of the two points' own coordinates, not of
        // the face's: by the point of a cusp at the origin, on a face
        // millions across, distinct points of the mesh lie some millionths
        // apart, within the rounding of the face's largest coordinates
        // (`boolean_poles.rs` › `a_cusp_cut_along_its_axis_is_what_its
        // _profile_says`, at 1e6).
        let own = [p.x, p.y, p.z, q.x, q.y, q.z]
            .iter()
            .fold(0.0_f64, |m, x| m.max(x.abs()));
        (a >= boundary || b >= boundary) && p.distance(q) <= ROUNDED_AWAY * own
    };
    // The points of the column `from..to` within a cell of `p` (whose key
    // is `key`) in `z`, held against it.
    let in_column =
        |from: usize, to: usize, p: (usize, Vec3), key: u128, steps: &mut u64| -> bool {
            let Some(run) = keys.get(from..to) else {
                return false;
            };
            if run.len() <= 2 {
                // Not sorted by `z`: each, where its key does not tell it apart.
                return run.iter().any(|&k| {
                    *steps = steps.saturating_add(1);
                    near_in_z(key, k) && one_place(p, at(k))
                });
            }
            let low = p.1.z - cell;
            let start = run.partition_point(|&k| at(k).1.z < low);
            *steps = steps.saturating_add(bits(run.len()));
            for &k in run.iter().skip(start) {
                *steps = steps.saturating_add(1);
                let q = at(k);
                if q.1.z - p.1.z > cell {
                    break;
                }
                if one_place(p, q) {
                    return true;
                }
            }
            false
        };
    // Slab by slab (one cell in `x`), column by column within it.
    let mut slab_from = 0;
    while slab_from < n {
        let Some(&slab_key) = keys.get(slab_from) else {
            break;
        };
        let slab_to = run_end(&keys, slab_from, n, &slab);
        // The next slab, where it is the next cell in `x`.
        let next_slab = keys
            .get(slab_to)
            .filter(|&&k| slab(k) == slab(slab_key) + 1)
            .map(|_| (slab_to, run_end(&keys, slab_to, n, &slab)));
        let mut column_from = slab_from;
        while column_from < slab_to {
            let Some(&column_key) = keys.get(column_from) else {
                break;
            };
            let column_to = run_end(&keys, column_from, slab_to, &column);
            // The next column, where it is the next cell in `y`.
            let next_column = keys
                .get(column_to)
                .filter(|&&k| column_to < slab_to && column(k) == column(column_key) + 1)
                .map(|_| (column_to, run_end(&keys, column_to, slab_to, &column)));
            let Some(members) = keys.get(column_from..column_to) else {
                break;
            };
            if next_column.is_none() && next_slab.is_none() {
                // No column beside it to look in: a point alone in its
                // column has nothing to compare (most points of most
                // faces), a pair only each other, unread where their keys
                // tell them apart in `z`.
                if let &[a, b] = members {
                    steps = steps.saturating_add(1);
                    if near_in_z(a, b) {
                        let (low, high) = if by_z(a, b).is_le() { (a, b) } else { (b, a) };
                        let (p, q) = (at(low), at(high));
                        if one_place(p, q) {
                            return (Some(p.1), steps);
                        }
                    }
                }
                if members.len() <= 2 {
                    column_from = column_to;
                    continue;
                }
            }
            // A pair by `z`, as the longer columns are.
            let pair;
            let members = if let &[a, b] = members {
                steps = steps.saturating_add(2 * bits(2));
                pair = if by_z(a, b).is_le() { [a, b] } else { [b, a] };
                &pair[..]
            } else {
                members
            };
            for (j, &key) in members.iter().enumerate() {
                let p = at(key);
                // The rest of its own column.
                for &other in members.iter().skip(j + 1) {
                    steps = steps.saturating_add(1);
                    let q = at(other);
                    if q.1.z - p.1.z > cell {
                        break;
                    }
                    if one_place(p, q) {
                        return (Some(p.1), steps);
                    }
                }
                // The next column in `y`.
                if let Some((from, to)) = next_column
                    && in_column(from, to, p, key, &mut steps)
                {
                    return (Some(p.1), steps);
                }
                // The three columns beside it in the next slab in `x`.
                let Some((from, to)) = next_slab else {
                    continue;
                };
                let Some(run) = keys.get(from..to) else {
                    continue;
                };
                let y = column(key) & ((1 << CELL_BITS) - 1);
                for dy in [y.saturating_sub(1), y, y + 1] {
                    let wanted = ((slab(key) + 1) << CELL_BITS) | dy;
                    let start = from + run.partition_point(|&k| column(k) < wanted);
                    steps = steps.saturating_add(bits(run.len()));
                    if keys.get(start).is_some_and(|&k| column(k) == wanted) {
                        let end = run_end(&keys, start, to, &column);
                        if in_column(start, end, p, key, &mut steps) {
                            return (Some(p.1), steps);
                        }
                    }
                }
            }
            column_from = column_to;
        }
        slab_from = slab_to;
    }
    (None, steps)
}

/// `keys` in increasing order: dealt into about one bucket for every 256
/// of them by their distance from the least (the bits that set them apart
/// most), each bucket then sorted on its own. The keys are distinct (each
/// holds its point's index), so the order is the one a sort of them all
/// gives, in a fraction of its time: a bucket's sort stays in the cache,
/// and its comparisons per key are the bits of 256, not of a million.
fn sorted_keys(mut keys: Vec<u128>) -> Vec<u128> {
    let n = keys.len();
    if n < 1 << 12 {
        keys.sort_unstable();
        return keys;
    }
    let (least, most) = keys
        .iter()
        .fold((u128::MAX, 0), |(l, m), &k| (l.min(k), m.max(k)));
    let wide = u128::BITS - (most - least).leading_zeros();
    // About n / 256 buckets, as a power of two.
    let bucket_bits = (usize::BITS - n.leading_zeros())
        .saturating_sub(8)
        .clamp(1, 16);
    let shift = wide.saturating_sub(bucket_bits);
    let bucket = |k: u128| ((k - least) >> shift) as usize;
    let mut starts = vec![0_usize; (1 << bucket_bits) + 1];
    for &k in &keys {
        if let Some(count) = starts.get_mut(bucket(k) + 1) {
            *count += 1;
        }
    }
    for b in 1..starts.len() {
        let before = starts.get(b - 1).copied().unwrap_or(0);
        if let Some(start) = starts.get_mut(b) {
            *start += before;
        }
    }
    let mut dealt = vec![0_u128; n];
    let mut next = starts.clone();
    for &k in &keys {
        if let Some(at) = next.get_mut(bucket(k))
            && let Some(slot) = dealt.get_mut(*at)
        {
            *slot = k;
            *at += 1;
        }
    }
    for pair in starts.windows(2) {
        if let [from, to] = *pair
            && let Some(run) = dealt.get_mut(from..to)
        {
            run.sort_unstable();
        }
    }
    dealt
}

#[cfg(test)]
mod tests {
    use super::*;
    use craft3d_geom::NurbsSurface;
    use std::f64::consts::FRAC_PI_4;

    /// A loop of four points spanning `a` and `b` (no position needed).
    fn square(a: (f64, f64), b: (f64, f64)) -> Ring {
        let corner = |uv: Uv| Bv {
            uv,
            pos: Vec3::ZERO,
            free: None,
            chord: None,
        };
        Ring {
            verts: vec![
                corner([a.0, b.0]),
                corner([a.0, b.1]),
                corner([a.1, b.1]),
                corner([a.1, b.0]),
            ],
            winding: [0, 0],
        }
    }

    #[test]
    fn a_point_added_inside_on_another_or_within_rounding_of_one_is_a_fold() {
        let p = |x: f64| Vec3::new(x, 0.25, -3.0);
        // Points of the boundary may share a place: the two sides of a
        // seam, the stretch of a pole.
        assert_eq!(
            folded_at(&[p(0.0), p(1.0), p(0.0), p(1.0), p(2.0)], 4),
            None
        );
        // A point added inside may not, on a point of the boundary or on
        // another added inside, nor a few units in the last place from
        // one; −0 and 0 are one place.
        let beside = Vec3::new(1.0 + 4.0 * f64::EPSILON, 0.25, -3.0 - 8.0 * f64::EPSILON);
        for (points, boundary, at) in [
            (vec![p(0.0), p(1.0), p(2.0), p(1.0)], 3, p(1.0)),
            (vec![p(0.0), p(1.0), p(2.0), p(5.0), p(5.0)], 3, p(5.0)),
            (vec![p(0.0), p(1.0), Vec3::new(-0.0, 0.25, -3.0)], 2, p(0.0)),
            (vec![p(0.0), p(1.0), p(2.0), beside], 3, p(1.0)),
        ] {
            // (Either point of the pair is the place.)
            let found = folded_at(&points, boundary);
            assert!(
                found.is_some_and(|q| q.distance(at) <= 1e-11),
                "{points:?}: {found:?}"
            );
        }
        // Points a millionth apart are two places, and so are points of
        // one x far apart in y, however many, also when the last of them
        // is near a point of another x.
        let mut row: Vec<Vec3> = (0..200)
            .map(|k| Vec3::new(1.0, f64::from(k), 0.0))
            .collect();
        row.push(Vec3::new(1.0 + 1e-6, 0.0, 0.0));
        assert_eq!(folded_at(&row, 100), None);
        row.push(Vec3::new(1.0, 199.0 + 1e-15, 0.0));
        assert_eq!(folded_at(&row, 100), Some(Vec3::new(1.0, 199.0, 0.0)));
        // Nothing inside; a point that is not finite is not this check's.
        assert_eq!(folded_at(&[], 0), None);
        assert_eq!(folded_at(&[p(0.0), p(0.0)], 2), None);
        assert_eq!(folded_at(&[p(0.0), Vec3::new(f64::NAN, 0.0, 0.0)], 1), None);
    }

    /// The bits of `n`, as [`fold_search`] counts a sort's comparisons.
    fn bits(n: usize) -> u64 {
        u64::from(usize::BITS - n.leading_zeros())
    }

    #[test]
    fn rows_that_agree_in_x_to_rounding_cost_what_a_sort_does() {
        // A face turned a quarter: 30 rows of 10,000 points whose x agree
        // to a few units in the last place, along y; and columns of one x
        // and one y, along z. A sweep in x alone compares every pair of a
        // row (about 1.5e9 comparisons here, counted as this counts them).
        let mut rows = Vec::new();
        for r in 0..30_u32 {
            let x = 1.0 + f64::from(r) * 0.01;
            for k in 0..10_000_u32 {
                let x = f64::from_bits(x.to_bits() + u64::from(k % 4));
                rows.push(Vec3::new(x, f64::from(k) * 1e-3, 0.5));
            }
        }
        for r in 0..30_u32 {
            for k in 0..1_000_u32 {
                rows.push(Vec3::new(-2.0, f64::from(r) * 0.1, f64::from(k) * 1e-3));
            }
        }
        let n = rows.len();
        let (found, steps) = fold_search(&rows, 0);
        assert_eq!(found, None);
        // The sort's share and a few comparisons a point.
        let most = 3 * (n as u64) * bits(n);
        assert!(
            steps <= most,
            "{steps} comparisons for {n} points, at most {most}"
        );
        // The same with a point a unit in the last place beside one of
        // each kind: found, for no more.
        for at in [123_456, 300_500] {
            let mut beside = rows.clone();
            let p = beside[at];
            beside.push(Vec3::new(p.x, f64::from_bits(p.y.to_bits() + 1), p.z));
            let (found, steps) = fold_search(&beside, n);
            assert!(
                found.is_some_and(|q| q.distance(p) <= 1e-12),
                "{at}: {found:?}"
            );
            assert!(steps <= most, "{steps}");
        }
    }

    #[test]
    fn a_pair_across_the_edge_of_a_cell_is_found() {
        // With the largest coordinate 1, a cell is 2e-12 across, and 0.5
        // and 0.25 are edges of cells in x and y: two points a few
        // hundredths of a cell either side of both, and of one in z, are
        // within the rounding of their coordinates.
        let far = Vec3::new(1.0, 0.0, 0.0);
        for (dx, dy, dz) in [
            (1e-13, 1e-13, 1e-13),
            (-1e-13, 1e-13, -1e-13),
            (1e-13, -1e-13, 1e-13),
        ] {
            let p = Vec3::new(0.5 - 0.5 * dx, 0.25 - 0.5 * dy, 0.125 - 0.5 * dz);
            let q = Vec3::new(0.5 + 0.5 * dx, 0.25 + 0.5 * dy, 0.125 + 0.5 * dz);
            let (found, _) = fold_search(&[far, p, q], 1);
            assert!(found.is_some(), "{p:?} {q:?}");
            // Two hundred thousandths of the face apart: two places.
            let q = Vec3::new(0.5 + 1e-5, 0.25, 0.125);
            assert_eq!(fold_search(&[far, p, q], 1).0, None);
        }
    }

    #[test]
    fn a_pair_alone_in_its_column_is_found_across_the_wrap_of_its_bits_in_z() {
        // With the largest coordinate 1, a cell is 2e-12 across: these two
        // lie in the cells 65,535 and 65,536 in z (the low bits of their
        // keys 0xffff and 0, one apart round the end), 0.35 of a cell
        // apart, x and y the same: a column of two with none beside it.
        let p = Vec3::new(1.0, 0.0, 65_535.75 * 2e-12);
        let q = Vec3::new(1.0, 0.0, 65_536.1 * 2e-12);
        assert_eq!(fold_search(&[p, q], 0).0, Some(p));
        // Said as the lower in z, whichever comes first.
        assert_eq!(fold_search(&[q, p], 0).0, Some(p));
        // A boundary point and an added one, as well; two boundary points
        // are the topology's to share.
        assert_eq!(fold_search(&[q, p], 1).0, Some(p));
        assert_eq!(fold_search(&[q, p], 2).0, None);
        // A mirrored pair (z and -z) on one place, and one apart.
        let (up, down) = (Vec3::new(0.25, 0.5, 1e-13), Vec3::new(0.25, 0.5, -1e-13));
        assert_eq!(fold_search(&[p, up, down], 1).0, Some(down));
        let (up, down) = (Vec3::new(0.25, 0.5, 0.125), Vec3::new(0.25, 0.5, -0.125));
        assert_eq!(fold_search(&[p, up, down], 1).0, None);
        // Three cells apart in z: two places.
        let r = Vec3::new(1.0, 0.0, 65_538.6 * 2e-12);
        assert_eq!(fold_search(&[p, r], 0).0, None);
    }

    #[test]
    fn keys_dealt_into_buckets_come_out_as_a_sort_puts_them() {
        let mut state: u64 = 0x9e37_79b9_7f4a_7c15;
        let mut random = move || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            u128::from(state)
        };
        // Spread over all the bits; sharing all but the index; in two
        // clusters far apart (nearly every key in two buckets); sharing
        // the cell in x, apart in y (a face turned a quarter).
        let families: [&dyn Fn(u128) -> u128; 4] = [
            &|r| r << 64 | (r & 0xffff_0000_0000),
            &|_| 7 << 100,
            &|r| (if r % 2 == 0 { r & 0xff } else { u128::MAX >> 1 }) << 32,
            &|r| (3 << 100) | ((r & 0xff_ffff) << 48),
        ];
        for n in [0_usize, 1, 4095, 4096, 70_000] {
            for (f, family) in families.iter().enumerate() {
                let keys: Vec<u128> = (0..n)
                    .map(|i| (family(random()) & !0xffff_ffff) | i as u128)
                    .collect();
                let mut sorted = keys.clone();
                sorted.sort_unstable();
                assert!(sorted_keys(keys) == sorted, "family {f}, {n} keys");
            }
        }
    }

    #[test]
    fn a_circle_clear_of_the_holes_is_the_middle_of_the_widest_gap() {
        let period = 8.0;
        let (one, two) = (
            square((1.0, 2.0), (0.0, 1.0)),
            square((5.0, 7.0), (2.0, 3.0)),
        );
        let holes = [(0, &one), (1, &two)];
        // Gaps (2, 5) and (7, 9): the first is wider.
        assert_eq!(clear_of(&holes, 0, 0.0, period), Some(3.5));
        assert_eq!(clear_of(&holes, 1, 0.0, period), Some(5.5));
        // Counted from another start, and a hole across the period's end.
        let across = square((7.5, 8.5), (0.0, 1.0));
        let holes = [(0, &one), (1, &across)];
        let clear = clear_of(&holes, 0, -4.0, period).unwrap();
        assert!((-4.0..4.0).contains(&clear), "{clear}");
        assert_eq!((clear - 4.75_f64).rem_euclid(period), 0.0);
        // Holes that cover the whole period leave nothing, nor does a
        // hole as wide as the period.
        let rest = square((1.5, 9.1), (0.0, 1.0));
        assert_eq!(clear_of(&[(0, &one), (1, &rest)], 0, 0.0, period), None);
        assert_eq!(
            clear_of(&[(0, &square((0.0, 8.0), (0.0, 1.0)))], 0, 0.0, period),
            None
        );
        assert_eq!(clear_of(&[(0, &one)], 0, 0.0, f64::NAN), None);
    }

    #[test]
    fn a_stretch_past_the_end_of_the_range_covers_the_holes_it_reaches_round_to() {
        // Random design 307 (2026-12-08): a stretch from 3 on to 10.5, a
        // period of 8, reaches round to 2.5; a hole at 0.5 to 1 starts
        // before it and lies under it. The gap after that hole begins
        // where the long stretch ends (it was taken from 1, and its
        // middle, 2, lay under the stretch).
        let period = 8.0;
        let (long, small) = (
            square((3.0, 10.5), (0.0, 1.0)),
            square((0.5, 1.0), (2.0, 3.0)),
        );
        let gap = clear_of(&[(0, &long), (1, &small)], 0, 0.0, period);
        assert_eq!(gap, Some(2.75));
        // Whichever order the holes come in, from any start, in either
        // parameter.
        assert_eq!(clear_of(&[(0, &small), (1, &long)], 0, 0.0, period), gap);
        let shifted = clear_of(&[(0, &long), (1, &small)], 0, -4.0, period).unwrap();
        assert!((-4.0..4.0).contains(&shifted), "{shifted}");
        assert_eq!((shifted - 2.75_f64).rem_euclid(period), 0.0);
        let (long_b, small_b) = (
            square((0.0, 1.0), (3.0, 10.5)),
            square((2.0, 3.0), (0.5, 1.0)),
        );
        assert_eq!(
            clear_of(&[(0, &long_b), (1, &small_b)], 1, 0.0, period),
            Some(2.75)
        );
        // Two holes under the stretch's far end: the widest gap left is
        // the one beyond it (from 2.6 to 3), not the one between them.
        let reach = square((3.0, 10.6), (0.0, 1.0));
        let middle = square((2.0, 2.9), (4.0, 5.0));
        assert_eq!(
            clear_of(&[(0, &reach), (1, &small), (2, &middle)], 0, 0.0, period),
            Some(2.95)
        );
        // Under it all the way to the next hole: no gap at all.
        let up_to = square((2.0, 3.0), (4.0, 5.0));
        let far = square((3.0, 10.95), (0.0, 1.0));
        assert_eq!(
            clear_of(&[(0, &far), (1, &small), (2, &up_to)], 0, 0.0, period),
            None
        );
        // A stretch that does not reach that far leaves the gap as it was,
        // to the bit.
        let short = square((3.0, 8.75), (0.0, 1.0));
        assert_eq!(
            clear_of(&[(0, &short), (1, &small)], 0, 0.0, period),
            Some(2.0)
        );
    }

    /// Nine rational quadratic control points `(x, y, w)` of the unit
    /// circle, and their knots.
    fn ring() -> (Vec<(f64, f64, f64)>, Vec<f64>) {
        let weight = FRAC_PI_4.pcos();
        let points = (0..9)
            .map(|k| {
                let (sin, cos) = (FRAC_PI_4 * f64::from(k)).psin_cos();
                if k % 2 == 0 {
                    (cos, sin, 1.0)
                } else {
                    (cos / weight, sin / weight, weight)
                }
            })
            .collect();
        let knots = vec![
            0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0,
        ];
        (points, knots)
    }

    /// The profile `(ρ, z)` (a clamped spline of `degree` on uniform
    /// knots) turned about the z axis: u around the axis, v along it.
    fn revolved(profile: &[(f64, f64)], degree: usize) -> NurbsSurface {
        let (ring, ring_knots) = ring();
        let spans = profile.len() - degree;
        let mut knots = vec![0.0; degree + 1];
        knots.extend((1..spans).map(|i| i as f64 / spans as f64));
        knots.extend(vec![1.0; degree + 1]);
        let mut ctrl = Vec::new();
        let mut weights = Vec::new();
        for &(x, y, w) in &ring {
            for &(rho, z) in profile {
                ctrl.push(Vec3::new(rho * x, rho * y, z));
                weights.push(w);
            }
        }
        NurbsSurface::new(
            2,
            degree,
            ring_knots,
            knots,
            9,
            profile.len(),
            ctrl,
            weights,
        )
        .unwrap()
    }

    const VASE: [(f64, f64); 7] = [
        (3.0, 0.0),
        (5.5, 1.0),
        (6.0, 4.0),
        (1.0, 5.5),
        (1.5, 8.0),
        (3.5, 9.0),
        (2.0, 10.0),
    ];

    #[test]
    fn a_net_closes_where_its_first_row_is_its_last() {
        let vase = revolved(&VASE, 3);
        let closure = Closure::of(&Surface::Nurbs(vase.clone()));
        assert_eq!(closure.periods, [Some(1.0), None]);
        assert_eq!(closure.wrap, [Some((0.0, 1.0)), None]);
        // The analytic kinds say so themselves and are not wrapped.
        let cylinder = Surface::Cylinder(
            craft3d_geom::Cylinder::new(craft3d_math::Frame::WORLD, 2.0).unwrap(),
        );
        let closure = Closure::of(&cylinder);
        assert_eq!(closure.periods, [Some(std::f64::consts::TAU), None]);
        assert_eq!(closure.wrap, [None, None]);

        let (count_u, count_v) = vase.counts();
        let ctrl = vase.control_points().to_vec();
        let weights = vase.weights().to_vec();
        assert_eq!(
            net_closes(count_u, count_v, &ctrl, Some(&weights)),
            [true, false]
        );
        // A last row that is off by more than rounding does not close...
        let mut open = ctrl.clone();
        open[(count_u - 1) * count_v + 2] += Vec3::new(1e-6, 0.0, 0.0);
        assert_eq!(
            net_closes(count_u, count_v, &open, Some(&weights)),
            [false, false]
        );
        // ... one off by rounding does ...
        let mut near = ctrl.clone();
        near[(count_u - 1) * count_v + 2] += Vec3::new(1e-12, 0.0, 0.0);
        assert_eq!(
            net_closes(count_u, count_v, &near, Some(&weights)),
            [true, false]
        );
        // ... and weights in another proportion are another curve.
        let mut heavier = weights.clone();
        heavier[(count_u - 1) * count_v + 2] *= 1.5;
        assert_eq!(
            net_closes(count_u, count_v, &ctrl, Some(&heavier)),
            [false, false]
        );
        let scaled: Vec<f64> = weights
            .iter()
            .enumerate()
            .map(|(i, w)| {
                if i >= (count_u - 1) * count_v {
                    w * 3.0
                } else {
                    *w
                }
            })
            .collect();
        assert_eq!(
            net_closes(count_u, count_v, &ctrl, Some(&scaled)),
            [true, false]
        );
        // A net whose every row is one row is a curve, not a tube; and a
        // net that is not what its counts say closes nothing.
        let flat: Vec<Vec3> = (0..count_u * count_v).map(|n| ctrl[n % count_v]).collect();
        assert_eq!(net_closes(count_u, count_v, &flat, None), [false, false]);
        assert_eq!(
            net_closes(count_u, count_v + 1, &ctrl, None),
            [false, false]
        );
        assert_eq!(net_closes(0, 0, &[], None), [false, false]);
        let nan = vec![Vec3::new(f64::NAN, 0.0, 0.0); count_u * count_v];
        assert_eq!(net_closes(count_u, count_v, &nan, None), [false, false]);
        // Knots that are not clamped: the net does not show the closure.
        assert!(clamped(vase.knots_u(), 2));
        assert!(!clamped(&[0.0, 1.0, 2.0, 3.0, 4.0, 5.0], 2));
        assert!(!clamped(&[], 2));
    }

    #[test]
    fn parameters_beyond_a_closed_spline_surface_are_brought_back() {
        assert_eq!(wrapped(0.25, Some((0.0, 1.0))), 0.25);
        assert_eq!(wrapped(0.0, Some((0.0, 1.0))), 0.0);
        assert_eq!(wrapped(1.0, Some((0.0, 1.0))), 1.0);
        assert_eq!(wrapped(1.25, Some((0.0, 1.0))), 0.25);
        assert_eq!(wrapped(-0.25, Some((0.0, 1.0))), 0.75);
        assert_eq!(wrapped(7.5, Some((2.0, 4.0))), 3.5);
        assert_eq!(wrapped(7.5, None), 7.5);
        assert!(wrapped(f64::NAN, Some((0.0, 1.0))).is_nan());
        assert_eq!(wrapped(f64::INFINITY, Some((0.0, 1.0))), f64::INFINITY);
    }

    /// The cells keep the deviation `(a hu² + b hv²) / 8` within the
    /// tolerance, and their number within that of a square grid at the
    /// limit, however they are shared out between the sides.
    #[test]
    fn the_cells_of_a_spline_face_keep_the_bound_within_the_tolerance() {
        let within = |(a, b): (f64, f64), span: (f64, f64), tolerance: f64, limit: f64| {
            let (nu, nv) = spline_cells((a, b), span, tolerance, limit)?;
            assert!(nu.max(1.0) * nv.max(1.0) <= limit * limit);
            assert!(nu == nu.floor() && nv == nv.floor());
            let (hu, hv) = (span.0 / nu.max(1.0), span.1 / nv.max(1.0));
            let deviation = (a * hu * hu + b * hv * hv) / 8.0;
            assert!(
                deviation <= tolerance * (1.0 + 1e-12),
                "{deviation} for {tolerance}"
            );
            Ok::<_, f64>((nu, nv))
        };
        // Curved alike both ways: the cells of one step for both.
        assert_eq!(
            within((8.0, 8.0), (1.0, 1.0), 1e-2, 1024.0),
            Ok((15.0, 15.0))
        );
        // Straight along v: no cells that way (one, when it comes to it).
        assert_eq!(
            within((8.0, 0.0), (1.0, 3.0), 1e-2, 1024.0),
            Ok((15.0, 0.0))
        );
        // More curved along u, and a box that is not square.
        assert_eq!(
            within((100.0, 1.0), (0.5, 2.0), 1e-3, 1024.0),
            Ok((80.0, 32.0))
        );
        // Over the limit along u, with few cells along v: what the
        // tolerance asks for, whatever the limit, while the cells are no
        // more than a square grid at the limit has (until 2026-10-31 u was
        // held at the limit, and beyond √2 of it refused).
        let even = within((100.0, 1.0), (1.0, 1.0), 2e-5, 1e6).unwrap();
        assert_eq!(even, (1119.0, 112.0));
        assert_eq!(within((100.0, 1.0), (1.0, 1.0), 2e-5, 1024.0), Ok(even));
        assert_eq!(
            within((1.0, 100.0), (1.0, 1.0), 2e-5, 1024.0),
            Ok((112.0, 1119.0))
        );
        assert_eq!(
            within((100.0, 1.0), (1.0, 1.0), 1e-5, 1024.0),
            Ok((1582.0, 159.0))
        );
        // 50000 by 500 cells is far more than 1024 by 1024.
        assert_eq!(within((1e4, 1.0), (1.0, 1.0), 1e-6, 1024.0), Err(5000.0));
        // More cells than a square grid at the limit: too fine, and says
        // how fine as the side of a square grid of as many.
        assert_eq!(
            within((100.0, 99.0), (1.0, 1.0), 2e-5, 1024.0),
            Err((1119.0_f64 * 1113.0).sqrt())
        );
        assert_eq!(
            within((100.0, 100.0), (1.0, 1.0), 2e-5, 1024.0),
            Err(1119.0)
        );
        // Nothing that is not a number passes for a count.
        assert!(within((f64::INFINITY, 1.0), (1.0, 1.0), 1e-3, 1024.0).is_err());
        assert!(within((f64::NAN, 1.0), (1.0, 1.0), 1e-3, 1024.0).is_err());
        assert!(within((1.0, 1.0), (1.0, 1.0), 0.0, 1024.0).is_err());
    }

    #[test]
    fn a_box_is_cut_into_its_stretches_within_the_range() {
        assert_eq!(stretches(0.2, 0.6, (0.0, 1.0), None), vec![(0.2, 0.6)]);
        assert_eq!(stretches(-0.2, 1.6, (0.0, 1.0), None), vec![(0.0, 1.0)]);
        assert_eq!(
            stretches(0.2, 0.6, (0.0, 1.0), Some((0.0, 1.0))),
            vec![(0.2, 0.6)]
        );
        let across = stretches(0.75, 1.25, (0.0, 1.0), Some((0.0, 1.0)));
        assert_eq!(across, vec![(0.75, 1.0), (0.0, 0.25)]);
        let below = stretches(-0.5, 0.25, (0.0, 1.0), Some((0.0, 1.0)));
        assert_eq!(below, vec![(0.5, 1.0), (0.0, 0.25)]);
        // A whole turn from anywhere, and anything that is not a number.
        assert_eq!(stretches(0.3, 1.3, (0.0, 1.0), Some((0.0, 1.0))).len(), 2);
        assert_eq!(
            stretches(0.0, 5.0, (0.0, 1.0), Some((0.0, 1.0))),
            vec![(0.0, 1.0)]
        );
        assert_eq!(stretches(f64::NAN, 1.0, (0.0, 1.0), None), vec![(0.0, 1.0)]);
    }

    /// The largest second differences of `surface` on a lattice over the
    /// box, as `(Muu, Muv, Mvv)`: what the bounds must not be below.
    fn sampled(
        surface: &NurbsSurface,
        closure: &Closure,
        low: (f64, f64),
        high: (f64, f64),
    ) -> (f64, f64, f64) {
        const SAMPLES: u32 = 40;
        let (hu, hv) = (
            (high.0 - low.0) / f64::from(2 * SAMPLES),
            (high.1 - low.1) / f64::from(2 * SAMPLES),
        );
        let [wrap_u, wrap_v] = closure.wrap;
        let (mut muu, mut muv, mut mvv) = (0.0_f64, 0.0_f64, 0.0_f64);
        for i in 0..SAMPLES {
            for j in 0..SAMPLES {
                let u = low.0 + hu * f64::from(2 * i + 1);
                let v = low.1 + hv * f64::from(2 * j + 1);
                let s = |du: f64, dv: f64| {
                    surface.eval(wrapped(u + du * hu, wrap_u), wrapped(v + dv * hv, wrap_v))
                };
                let centre = s(0.0, 0.0);
                muu = muu.max((s(1.0, 0.0) + s(-1.0, 0.0) - centre * 2.0).length() / (hu * hu));
                mvv = mvv.max((s(0.0, 1.0) + s(0.0, -1.0) - centre * 2.0).length() / (hv * hv));
                let mixed = s(1.0, 1.0) - s(1.0, -1.0) - s(-1.0, 1.0) + s(-1.0, -1.0);
                muv = muv.max(mixed.length() / (4.0 * hu * hv));
            }
        }
        (muu, muv, mvv)
    }

    /// The bounds the seed grid is sized by are bounds: nowhere below the
    /// second differences of the surface, on whole surfaces, on parts of
    /// one knot span, across knots and across the seam; and not so far
    /// above them that the grid is wasted.
    #[test]
    fn the_bounds_on_a_spline_surface_are_above_its_second_differences() {
        let wavy = {
            // A polynomial B-spline sheet, 6 by 5 control points.
            let knots = |degree: usize, count: usize| {
                let spans = count - degree;
                let mut knots = vec![0.0; degree + 1];
                knots.extend((1..spans).map(|i| i as f64 / spans as f64));
                knots.extend(vec![1.0; degree + 1]);
                knots
            };
            let mut ctrl = Vec::new();
            for i in 0..6 {
                for j in 0..5 {
                    let z = f64::from((i * 7 + j * 3) % 5) - 2.0;
                    ctrl.push(Vec3::new(f64::from(i), f64::from(j), 0.4 * z));
                }
            }
            let weights = vec![1.0; 30];
            NurbsSurface::new(3, 2, knots(3, 6), knots(2, 5), 6, 5, ctrl, weights).unwrap()
        };
        let surfaces = [
            ("vase", revolved(&VASE, 3)),
            ("vase of degree 5", revolved(&VASE, 5)),
            (
                "barrel",
                revolved(&[(1.0, 0.0), (1.3, 0.5), (1.3, 1.5), (1.0, 2.0)], 3),
            ),
            ("wavy sheet", wavy),
        ];
        let boxes = [
            ((0.0, 0.0), (1.0, 1.0)),
            ((0.1, 0.2), (0.2, 0.9)),
            ((0.2, 0.1), (0.8, 0.3)),
            ((0.26, 0.51), (0.27, 0.52)),
            ((0.24, 0.24), (0.26, 0.26)),
            ((0.5, 0.0), (0.5 + 1e-7, 1.0)),
        ];
        let mut loosest = 0.0_f64;
        for (name, surface) in &surfaces {
            let closure = Closure::of(&Surface::Nurbs(surface.clone()));
            let mut all = boxes.to_vec();
            if closure.wrap[0].is_some() {
                // Across the seam, as a face that goes around is laid out.
                all.push(((0.7, 0.0), (1.7, 1.0)));
                all.push(((0.9, 0.3), (1.2, 0.6)));
                all.push(((-0.3, 0.3), (0.1, 0.6)));
            }
            for (low, high) in all {
                let (muu, muv, mvv) = spline_second_bounds(surface, &closure, low, high);
                let (suu, suv, svv) = sampled(surface, &closure, low, high);
                let what = format!("{name} over {low:?}..{high:?}");
                for (bound, seen, which) in [(muu, suu, "uu"), (muv, suv, "uv"), (mvv, svv, "vv")] {
                    assert!(bound.is_finite(), "{what}: no bound on {which}");
                    // (Second differences are means of the derivative,
                    // so they do not exceed its bound but for rounding;
                    // a box narrower than the lattice can resolve, the
                    // last one, has none worth the name.)
                    let resolved = high.0 - low.0 > 1e-6;
                    assert!(
                        !resolved || bound >= seen * (1.0 - 1e-6) - 1e-6,
                        "{what}: the bound {bound} on {which} is below {seen}"
                    );
                }
                // How loose: the cells of the grid go by the root of this.
                if high.0 - low.0 >= 0.3 && high.1 - low.1 >= 0.3 {
                    let ratio = (muu + 2.0 * muv + mvv) / (suu + 2.0 * suv + svv);
                    println!("{what}: bound / seen = {ratio:.2}");
                    loosest = loosest.max(ratio);
                }
            }
        }
        println!("loosest: {loosest:.2}");
    }

    /// The side of a band between spirals, as an extrusion makes it: a
    /// ruled spline surface along `r = 3 + 0.05 t / 2π` for `turns` turns
    /// (u, in 32 straight pieces a turn) and up by 3.3 (v).
    fn spiral_side(turns: f64) -> Surface {
        let pieces = (32.0 * turns) as usize;
        let mut knots = vec![0.0, 0.0];
        knots.extend((1..pieces).map(|i| i as f64 / pieces as f64));
        knots.extend([1.0, 1.0]);
        let mut ctrl = Vec::new();
        for i in 0..=pieces {
            let t = turns * std::f64::consts::TAU * i as f64 / pieces as f64;
            let r = 3.0 + 0.05 * t / std::f64::consts::TAU;
            for z in [0.0, 3.3] {
                ctrl.push(Vec3::new(r * t.pcos(), r * t.psin(), z));
            }
        }
        let weights = vec![1.0; ctrl.len()];
        Surface::Nurbs(
            NurbsSurface::new(
                1,
                1,
                knots,
                vec![0.0, 0.0, 1.0, 1.0],
                pieces + 1,
                2,
                ctrl,
                weights,
            )
            .unwrap(),
        )
    }

    /// The points of the loop round the whole of a spline surface's
    /// domain, `along` points on each long side.
    fn round_the_domain(surface: &Surface, along: usize) -> Vec<(Vec3, Chord)> {
        let mut uv: Vec<(f64, f64)> = Vec::new();
        uv.extend((0..along).map(|i| (i as f64 / along as f64, 0.0)));
        uv.extend((0..4).map(|j| (1.0, f64::from(j) / 4.0)));
        uv.extend((0..along).map(|i| (1.0 - i as f64 / along as f64, 1.0)));
        uv.extend((0..4).map(|j| (0.0, 1.0 - f64::from(j) / 4.0)));
        uv.iter()
            .enumerate()
            .map(|(k, &(u, v))| (surface.eval(u, v), (0, k as u32)))
            .collect()
    }

    fn param_of(surface: &Surface) -> Param<'_> {
        Param {
            surface,
            swapped: false,
            closure: Closure::of(surface),
        }
    }

    #[test]
    fn a_loop_on_a_side_that_winds_more_finely_than_the_search_is_followed_along_it() {
        let surface = spiral_side(40.0);
        let param = param_of(&surface);
        let points = round_the_domain(&surface, 4000);
        let tolerance = 1e-3;
        let off = |ring: &Ring| {
            ring.verts
                .iter()
                .map(|v| param.eval(v.uv).distance(v.pos))
                .fold(0.0_f64, f64::max)
        };
        // The search alone puts points of the rims a turn or more away
        // (measured 2026-11-15, after `Surface::project` goes on where its
        // walk ends short and repaired some of these feet: 6362 of the
        // ring's 8008 points more than 0.04 off, the band's turns 0.05
        // apart, the worst 1.34): the loop jumps across the surface (what
        // refused the field test's band).
        let searched = build_ring(&param, &points, &[], 1.0, 0, 0, None, false, false).unwrap();
        assert!(off(&searched) > 0.01, "{}", off(&searched));
        assert!(ring_jumps(&param, &searched, tolerance));
        // Followed along the loop, every point is on the surface.
        let followed = build_ring(
            &param,
            &points,
            &[],
            1.0,
            0,
            0,
            Some(tolerance),
            false,
            false,
        )
        .unwrap();
        assert!(off(&followed) <= 1e-9, "{}", off(&followed));
        assert!(!ring_jumps(&param, &followed, tolerance));
    }

    #[test]
    fn a_foot_further_than_the_tolerance_is_not_taken_from_the_walk() {
        // The loop 0.01 off the surface, out from the axis: the walk's feet are
        // that far off, beyond the tolerance, and the search's stay, so a
        // wrong dip never spreads along the loop (the face fails instead).
        let surface = spiral_side(40.0);
        let param = param_of(&surface);
        let points: Vec<(Vec3, Chord)> = round_the_domain(&surface, 4000)
            .into_iter()
            .map(|(p, chord)| {
                (
                    p + Vec3::new(p.x, p.y, 0.0).normalized().unwrap() * 0.01,
                    chord,
                )
            })
            .collect();
        let searched: Vec<Uv> = points
            .iter()
            .map(|&(p, _)| param.project(p).unwrap())
            .collect();
        let mut walked = searched.clone();
        follow_along_the_loop(&param, &points, &mut walked, 1e-3, &[]);
        assert_eq!(walked, searched);
        // Within a looser tolerance the walk's feet are taken.
        follow_along_the_loop(&param, &points, &mut walked, 0.02, &[]);
        assert_ne!(walked, searched);
        for (&uv, &(p, _)) in walked.iter().zip(&points) {
            let off = param.eval(uv).distance(p);
            assert!(off <= 0.02 || searched.contains(&uv), "{off}");
        }
    }

    #[test]
    fn the_walk_takes_no_foot_across_the_seam_of_a_closed_spline_surface() {
        // A spline cylinder, closed in u, and a loop across its seam with
        // some points put a quarter turn away (as a search that went wrong
        // would): those away from the seam are found again on the surface;
        // the one just past the seam, walked from the point before (the
        // walk does not cross the seam: it stops at the border, a chord
        // away), is not put there; no foot beyond the tolerance is taken.
        let surface = Surface::Nurbs(revolved(&[(1.0, 0.0), (1.0, 1.0)], 1));
        let param = param_of(&surface);
        let at = |deg: f64, z: f64| {
            let (s, c) = deg.to_radians().psin_cos();
            Vec3::new(c, s, z)
        };
        let mut points: Vec<(Vec3, Chord)> = Vec::new();
        for k in 0..=60_u32 {
            points.push((at(-60.0 + 2.0 * f64::from(k), 0.0), (0, k)));
        }
        for k in 0..=60_u32 {
            points.push((at(60.0 - 2.0 * f64::from(k), 1.0), (1, k)));
        }
        let mut raw: Vec<Uv> = points
            .iter()
            .map(|&(p, _)| param.project(p).unwrap())
            .collect();
        for k in [10, 30, 31, 45, 90] {
            let [u, v] = raw[k];
            raw[k] = [(u + 0.25).rem_euclid(1.0), v];
        }
        let before = raw.clone();
        let tolerance = 1e-3;
        follow_along_the_loop(&param, &points, &mut raw, tolerance, &[]);
        let off = |raw: &[Uv], k: usize| param.eval(raw[k]).distance(points[k].0);
        for k in 0..raw.len() {
            assert!(
                off(&raw, k) <= tolerance || raw[k] == before[k],
                "{k}: {}",
                off(&raw, k)
            );
        }
        for k in [10, 45, 90] {
            assert!(off(&raw, k) <= 1e-9, "{k}: {}", off(&raw, k));
        }
    }

    /// A ring of points at `b` round the cylinder of radius 1, running
    /// round the way `winding` says.
    fn rim(surface: &Surface, b: f64, winding: i32) -> Ring {
        let n = 64_u32;
        let verts = (0..n)
            .map(|k| {
                let t = std::f64::consts::TAU * f64::from(k) / f64::from(n);
                let a = if winding > 0 {
                    t
                } else {
                    std::f64::consts::TAU - t
                };
                Bv {
                    uv: [a, b],
                    pos: surface.eval(a, b),
                    free: None,
                    chord: Some((0, k)),
                }
            })
            .collect();
        Ring {
            verts,
            winding: [winding, 0],
        }
    }

    /// The foot of a thread of `turns` turns of pitch 1 on that cylinder:
    /// a strip 0.5 wide winding up from `b` = 0.3, `per_turn` points a turn
    /// on each side.
    fn foot(surface: &Surface, turns: f64, per_turn: usize) -> Ring {
        let n = (turns * per_turn as f64) as usize;
        let tau = std::f64::consts::TAU;
        let point = |a: f64, up: f64| {
            let b = 0.3 + up + a / tau;
            Bv {
                uv: [a, b],
                pos: surface.eval(a, b),
                free: None,
                chord: Some((1, 0)),
            }
        };
        let mut verts: Vec<Bv> = (0..=n)
            .map(|k| point(turns * tau * k as f64 / n as f64, 0.5))
            .collect();
        verts.extend(
            (0..=n)
                .rev()
                .map(|k| point(turns * tau * k as f64 / n as f64, 0.0)),
        );
        Ring {
            verts,
            winding: [0, 0],
        }
    }

    #[test]
    fn a_seam_past_a_hole_that_winds_turns_round_is_found_laid_out_wide() {
        let surface = Surface::Cylinder(
            craft3d_geom::Cylinder::new(craft3d_math::Frame::WORLD, 1.0).unwrap(),
        );
        let param = param_of(&surface);
        let lower = rim(&surface, 0.0, 1);
        let periods = param.periods();
        let period = std::f64::consts::TAU;
        type Found = (Option<bool>, Result<Option<bool>, String>);
        // The neck's wall: its lower rim, its upper one 0.6 above the end
        // of the thread's foot (as a jar has it), and the foot as a hole.
        let search = |turns: f64, per_turn: usize| -> Found {
            let hole = &foot(&surface, turns, per_turn);
            let upper = rim(&surface, 0.3 + turns + 0.5 + 0.6, -1);
            // As `band_region` tests a piece against the loops.
            let crosses = |from: Uv, to: Uv| -> bool {
                [&lower, &upper, hole].iter().any(|ring| {
                    ring.verts.iter().enumerate().any(|(i, v)| {
                        let Some(w) = ring.next(i, periods) else {
                            return false;
                        };
                        let around = ((from[0] - v.uv[0]) / period).round() as i32;
                        (around - 1..=around + 1).any(|ta| {
                            let p = snapped(shifted(v.uv, [ta, 0], periods), [from, to], period);
                            let q = snapped(shifted(w.uv, [ta, 0], periods), [from, to], period);
                            seam_blocked(from, to, p, q) || seam_grazes(from, to, p, q, period)
                        })
                    })
                })
            };
            let holes = [(2, hole)];
            let routes = Routes {
                param: &param,
                lower: Some(&lower),
                upper: Some(&upper),
                holes: &holes,
                upper_turns_b: 0,
                crosses_a_loop: &crosses,
            };
            (
                routes.cut().unwrap().map(|cut| !cut.via.is_empty()),
                routes
                    .cut_wide()
                    .map(|cut| cut.map(|cut| !cut.via.is_empty())),
            )
        };
        // Six turns: a seam through the hole when laid out wide (the face
        // meshes of the engine test show the narrow layout failing).
        let (_, wide) = search(6.0, 16);
        assert_eq!(wide, Ok(Some(true)));
        // Seventy turns: refused with the reason, not searched.
        let (_, wide) = search(70.0, 4);
        let reason = wide.unwrap_err();
        assert!(
            reason.contains("70 times") && reason.contains("more than 64"),
            "{reason}"
        );
        // Too many points to lay out: refused with the reason.
        let (_, wide) = search(9.0, 2000);
        let reason = wide.unwrap_err();
        assert!(reason.contains("more than 262144"), "{reason}");
    }

    /// The wave the narrow-span surfaces follow, in sketch coordinates,
    /// and its derivative, at `t` in `0..1`.
    fn wave(t: f64) -> ([f64; 2], [f64; 2]) {
        let w = 6.0 * std::f64::consts::PI;
        (
            [-6.0 + 12.0 * t, 2.0 + 0.5 * (w * t).psin()],
            [12.0, 0.5 * w * (w * t).pcos()],
        )
    }

    /// The width of the narrow span of [`narrow_cubic`] and
    /// [`narrow_twelve`], as in the wavy-vase Jig's lofts.
    const NARROW: f64 = 1e-10;

    /// A wall through the plane spline `degree`, `knots`, `points` scaled
    /// by `k`, from z = 0 to z = 5k: u along the spline, v straight up (as
    /// `kernel::extrude` makes it).
    fn wall(degree: usize, knots: Vec<f64>, points: &[[f64; 2]], k: f64) -> NurbsSurface {
        let mut ctrl = Vec::with_capacity(points.len() * 2);
        for p in points {
            ctrl.push(Vec3::new(p[0] * k, p[1] * k, 0.0));
            ctrl.push(Vec3::new(p[0] * k, p[1] * k, 5.0 * k));
        }
        let weights = vec![1.0; ctrl.len()];
        NurbsSurface::new(
            degree,
            1,
            knots,
            vec![0.0, 0.0, 1.0, 1.0],
            points.len(),
            2,
            ctrl,
            weights,
        )
        .unwrap()
    }

    /// The knots of a cubic spline through 24 even spans, with one more
    /// knot [`NARROW`] after the middle, and its control points on the
    /// wave at their Greville abscissae.
    fn narrow_cubic_net() -> (Vec<f64>, Vec<[f64; 2]>) {
        let mut knots = vec![0.0; 4];
        knots.extend((1..24).map(|i| f64::from(i) / 24.0));
        knots.push(0.5 + NARROW);
        knots.sort_by(f64::total_cmp);
        knots.extend([1.0; 4]);
        let count = knots.len() - 4;
        let points = (0..count)
            .map(|i| wave(knots[i + 1..=i + 3].iter().sum::<f64>() / 3.0).0)
            .collect();
        (knots, points)
    }

    fn narrow_cubic(k: f64) -> NurbsSurface {
        let (knots, points) = narrow_cubic_net();
        wall(3, knots, &points, k)
    }

    /// The control points and knots of a spline of degree twelve with
    /// every inner knot twelve times (Bézier pieces that meet), through
    /// twelve even pieces with the middle one cut [`NARROW`] after its
    /// start: each piece the cubic of Hermite through the wave's points
    /// and tangents at its ends, raised to degree twelve, as a loft's
    /// sections are raised where their joints are made tangent.
    fn narrow_twelve_net() -> (Vec<f64>, Vec<[f64; 2]>) {
        let mut breaks: Vec<f64> = (0..=12).map(|i| f64::from(i) / 12.0).collect();
        breaks.push(0.5 + NARROW);
        breaks.sort_by(f64::total_cmp);
        let mut points: Vec<[f64; 2]> = Vec::new();
        let mut knots = vec![0.0; 13];
        for (n, pair) in breaks.windows(2).enumerate() {
            let (a, b) = (pair[0], pair[1]);
            let ((pa, da), (pb, db)) = (wave(a), wave(b));
            let h = (b - a) / 3.0;
            let mut piece = vec![
                pa,
                [pa[0] + h * da[0], pa[1] + h * da[1]],
                [pb[0] - h * db[0], pb[1] - h * db[1]],
                pb,
            ];
            // Raised a degree at a time: Q_i = i/(n+1) P_{i-1} + (1 - i/(n+1)) P_i.
            while piece.len() < 13 {
                let up = piece.len() as f64;
                let mut raised = vec![piece[0]];
                for i in 1..piece.len() {
                    let r = i as f64 / up;
                    raised.push([
                        r * piece[i - 1][0] + (1.0 - r) * piece[i][0],
                        r * piece[i - 1][1] + (1.0 - r) * piece[i][1],
                    ]);
                }
                raised.push(*piece.last().unwrap());
                piece = raised;
            }
            let skip = usize::from(n > 0);
            points.extend(piece.into_iter().skip(skip));
            if n + 2 < breaks.len() {
                knots.extend([b; 12]);
            }
        }
        knots.extend([1.0; 13]);
        (knots, points)
    }

    fn narrow_twelve(k: f64) -> NurbsSurface {
        let (knots, points) = narrow_twelve_net();
        wall(12, knots, &points, k)
    }

    /// The cells along u of the seed grid of the whole surface as it was
    /// sized until 2026-10-31: the largest of the Bézier patches' bounds
    /// (`patch_second_bounds`), with neither the B-spline's nets nor the
    /// travel across narrow spans.
    fn cells_by_bezier_alone(surface: &NurbsSurface, chord: f64) -> f64 {
        let (mut uu, mut uv, mut vv) = (0.0_f64, 0.0_f64, 0.0_f64);
        for span in surface.bezier_spans().unwrap() {
            let width = (span.u.1 - span.u.0, span.v.1 - span.v.0);
            let (a, b, c) = patch_second_bounds(span.patch.clone(), width).unwrap();
            (uu, uv, vv) = (uu.max(a), uv.max(b), vv.max(c));
        }
        spline_counts((uu + uv, vv + uv), (1.0, 1.0), chord).0
    }

    /// A span 1e-10 wide among spans of a 24th, cubic (bounded by the
    /// B-spline's derivative nets) and of degree twelve with every knot
    /// repeated (bounded by how far its derivative travels): the grid of
    /// the Bézier bounds alone is beyond 1024 cells along (refused until
    /// 2026-10-31, as the wavy-vase Jig's lofts were), the seed grid now a
    /// few dozen, at three scales.
    #[test]
    fn a_span_far_narrower_than_its_neighbours_does_not_set_the_grid() {
        for k in [1e-3, 1.0, 1e6] {
            for (name, surface) in [("cubic", narrow_cubic(k)), ("twelve", narrow_twelve(k))] {
                let size =
                    craft3d_math::Bbox3::from_points(surface.control_points().iter().copied())
                        .diagonal();
                let chord = 1e-3 * size;
                let before = cells_by_bezier_alone(&surface, chord);
                assert!(before > 1024.0, "{name} at {k}: {before} cells before");
                let params = TessParams {
                    chordal_tolerance: chord,
                    ..TessParams::default()
                };
                let surface = Surface::Nurbs(surface);
                let closure = Closure::of(&surface);
                let (nu, nv) =
                    seed_cells(&surface, &closure, (0.0, 0.0), (1.0, 1.0), &params, 0).unwrap();
                assert!(nu <= 120 && nv <= 2, "{name} at {k}: {nu} by {nv}");
            }
        }
    }

    /// The bounds of the B-spline's derivative nets are bounds: nowhere
    /// below the surface's second differences, span by span, on uneven
    /// knots and next to near-coincident ones; and the narrow span itself
    /// is bounded like its neighbours, where its Bézier patch is not.
    #[test]
    fn the_bounds_of_the_derivative_nets_are_above_the_second_differences() {
        // A sheet curved both ways, on uneven knots both ways.
        let uneven = {
            let knots_u = vec![
                0.0, 0.0, 0.0, 0.0, 0.05, 0.1, 0.4, 0.41, 0.9, 1.0, 1.0, 1.0, 1.0,
            ];
            let knots_v = vec![0.0, 0.0, 0.0, 0.0, 0.3, 0.35, 1.0, 1.0, 1.0, 1.0];
            let (cu, cv) = (knots_u.len() - 4, knots_v.len() - 4);
            let mut ctrl = Vec::new();
            for i in 0..cu {
                for j in 0..cv {
                    let (x, y) = (i as f64, j as f64);
                    ctrl.push(Vec3::new(x, y, (1.3 * x).psin() + (0.7 * y * x).pcos()));
                }
            }
            let weights = vec![1.0; ctrl.len()];
            NurbsSurface::new(3, 3, knots_u, knots_v, cu, cv, ctrl, weights).unwrap()
        };
        for (name, surface) in [
            ("uneven", uneven),
            ("cubic", narrow_cubic(1.0)),
            ("twelve", narrow_twelve(1.0)),
        ] {
            let closure = Closure::of(&Surface::Nurbs(surface.clone()));
            let mut wide = 0.0_f64;
            let mut narrow = 0.0_f64;
            for span in surface.bezier_spans().unwrap() {
                let (uu, uv, vv) = net_second_bounds(&surface, span.u, span.v)
                    .unwrap_or_else(|| panic!("{name}: no bound on {:?} {:?}", span.u, span.v));
                if span.u.1 - span.u.0 < 1e-6 {
                    narrow = narrow.max(uu);
                    continue;
                }
                wide = wide.max(uu);
                let (suu, suv, svv) = sampled(
                    &surface,
                    &closure,
                    (span.u.0, span.v.0),
                    (span.u.1, span.v.1),
                );
                for (bound, seen, which) in [(uu, suu, "uu"), (uv, suv, "uv"), (vv, svv, "vv")] {
                    assert!(
                        bound >= seen * (1.0 - 1e-6) - 1e-9,
                        "{name} {which} over {:?} {:?}: {bound} below {seen}",
                        span.u,
                        span.v
                    );
                }
            }
            // The cubic's narrow span between wide ones is bounded as they
            // are; with every knot repeated the nets are the Bézier nets,
            // and the travel takes over (the test above).
            if name == "cubic" {
                assert!(
                    narrow > 0.0 && narrow <= 2.0 * wide,
                    "{narrow} against {wide}"
                );
            }
        }
    }

    /// The section of [`nosed_sheet`] in (x, z), cubic, clamped: from its
    /// edge at the origin it rises round a nose (2.03 from the edge at
    /// most, at u ≈ 0.03), swoops down behind it to a dip 1.17 from the
    /// edge (u ≈ 0.08), and runs on for a chord of 20. The knots put the
    /// nose and the dip within the first eighth of the parameter.
    const NOSE_SECTION: [(f64, f64); 9] = [
        (0.0, 0.0),
        (0.0, 1.2),
        (0.6, 2.6),
        (1.0, 0.2),
        (1.6, 0.6),
        (4.0, 1.6),
        (10.0, 2.0),
        (16.0, 1.2),
        (20.0, 0.0),
    ];
    const NOSE_KNOTS: [f64; 13] = [
        0.0, 0.0, 0.0, 0.0, 0.03, 0.06, 0.12, 0.3, 0.6, 1.0, 1.0, 1.0, 1.0,
    ];

    /// A sheet with a sharp nose along its edge u = 0, `k` times the size
    /// of the numbers here: the section [`NOSE_SECTION`] swept along y
    /// over a span of 320, each section 20 further back in y per unit of
    /// u (`y = 320 v − 20 u`, exactly: the control points stand at their
    /// Greville abscissae), linear in v. For a point of the edge u = 0
    /// some way below a row of the search's samples (v from a fortieth
    /// to a hundredth below a multiple of a sixteenth), the samples of the
    /// edge are no nearer than their neighbours behind the nose, the
    /// nearest sample lies an eighth or more of the domain along u, and
    /// the walk from it ends in the dip behind the nose, 1.17 (times `k`)
    /// from the point: the search places it across the nose, as it
    /// placed two points of the published ship propeller's blade edge
    /// (2026-12-01).
    fn nosed_sheet(k: f64) -> Surface {
        let count = NOSE_SECTION.len();
        let mut ctrl = Vec::new();
        for (i, &(x, z)) in NOSE_SECTION.iter().enumerate() {
            let greville = (NOSE_KNOTS[i + 1] + NOSE_KNOTS[i + 2] + NOSE_KNOTS[i + 3]) / 3.0;
            for v in [0.0, 1.0] {
                ctrl.push(Vec3::new(x, 320.0 * v - 20.0 * greville, z) * k);
            }
        }
        let weights = vec![1.0; ctrl.len()];
        Surface::Nurbs(
            NurbsSurface::new(
                3,
                1,
                NOSE_KNOTS.to_vec(),
                vec![0.0, 0.0, 1.0, 1.0],
                count,
                2,
                ctrl,
                weights,
            )
            .unwrap(),
        )
    }

    /// A sheet body of the whole of `surface`, its four borders its
    /// edges, and the points of each edge from its start to its end:
    /// `along` points on each section (v = 0 and 1, edges 0 and 2), the
    /// two ends of the trailing line (u = 1, edge 1), and `nose` chords
    /// along the nose's edge (u = 0, edge 3).
    fn sheet_of(surface: &Surface, along: usize, nose: usize) -> (Body, Vec<Vec<Vec3>>) {
        let at = |u: f64, v: f64| surface.eval(u, v);
        let mut body = Body::new(craft3d_topo::BodyKind::Sheet);
        let corners = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
            .map(|(u, v)| body.add_vertex(at(u, v)));
        let line = |a: Vec3, b: Vec3| {
            Curve3::Nurbs(
                craft3d_geom::NurbsCurve::polynomial(1, vec![0.0, 0.0, 1.0, 1.0], vec![a, b])
                    .unwrap(),
            )
        };
        let section = |v: f64| -> Vec<Vec3> {
            (0..=along)
                .map(|i| at(i as f64 / along as f64, v))
                .collect()
        };
        // (The edges' own curves are not looked at here: the points are.)
        let bottom = body.add_edge(
            line(at(0.0, 0.0), at(1.0, 0.0)),
            (0.0, 1.0),
            corners[0],
            corners[1],
        );
        let right = body.add_edge(
            line(at(1.0, 0.0), at(1.0, 1.0)),
            (0.0, 1.0),
            corners[1],
            corners[2],
        );
        let top = body.add_edge(
            line(at(0.0, 1.0), at(1.0, 1.0)),
            (0.0, 1.0),
            corners[3],
            corners[2],
        );
        let left = body.add_edge(
            line(at(0.0, 0.0), at(0.0, 1.0)),
            (0.0, 1.0),
            corners[0],
            corners[3],
        );
        let use_ = |edge, reversed| craft3d_topo::Coedge { edge, reversed };
        let loop_ = body.add_loop(vec![
            use_(bottom, false),
            use_(right, false),
            use_(top, true),
            use_(left, true),
        ]);
        let face = body.add_face(surface.clone(), false, vec![loop_]);
        body.add_shell(vec![face]);
        let edges = vec![
            section(0.0),
            vec![at(1.0, 0.0), at(1.0, 1.0)],
            section(1.0),
            (0..=nose)
                .map(|j| at(0.0, j as f64 / nose as f64))
                .collect(),
        ];
        (body, edges)
    }

    #[test]
    fn points_of_an_edge_along_a_sharp_nose_are_placed_on_it_and_the_face_meshes_with_the_angle() {
        for k in [1e-3, 1.0, 1e6] {
            let surface = nosed_sheet(k);
            let (body, edges) = sheet_of(&surface, 400, 50);
            let Some(face) = body.faces.first() else {
                panic!("a face");
            };
            let tolerance = 0.3 * k;
            let params = TessParams {
                chordal_tolerance: tolerance,
                max_angle: Some(10f64.to_radians()),
                ..TessParams::default()
            };
            let size = 330.0 * k;
            let param = param_of(&surface);
            let loops = loop_points(&body, &edges, face, 0).unwrap();
            let points = &loops[0];
            let off = |ring: &Ring| {
                ring.verts
                    .iter()
                    .map(|v| param.eval(v.uv).distance(v.pos))
                    .fold(0.0_f64, f64::max)
            };
            // The search alone puts points of the nose's edge across the
            // nose, in the dip behind it: 1.17 (times k) off, about four
            // tolerances. The loop does not jump across the surface by
            // `ring_jumps`' measure (its chords along the nose are 6.4
            // long), so before 2026-12-01 it was not walked along.
            let searched = build_ring(&param, points, &[], 1.0, 0, 0, None, false, false).unwrap();
            let misplaced = searched
                .verts
                .iter()
                .filter(|v| param.eval(v.uv).distance(v.pos) > 1.0 * k)
                .count();
            assert!(misplaced >= 5, "at {k}: {misplaced} points across the nose");
            assert!(off(&searched) < 1.3 * k, "at {k}: {}", off(&searched));
            assert!(!ring_jumps(&param, &searched, tolerance), "at {k}");
            // The face's boundary as the tessellator places it: every
            // point on its own sheet of the surface.
            let mut starved = false;
            let (_, region, ..) = placed(
                &body,
                &edges,
                face,
                0,
                &params,
                &mut starved,
                false,
                false,
                true,
            )
            .unwrap();
            let most = region
                .verts
                .iter()
                .map(|v| param.eval(v.uv).distance(v.pos))
                .fold(0.0_f64, f64::max);
            assert!(most <= 1e-9 * size, "at {k}: a point {most:e} off");
            // And the face meshes with the angle: every triangle within
            // the tolerance of the surface and facing the way it does, by
            // a search of the test's own (a corner of the mesh lies on the
            // surface, and its foot is the walk from the nearest of 201 by
            // 81 samples that ends on it; the middles are walked to from
            // the corners' feet).
            let boundary =
                face_boundary(&body, &edges, face, 0, &params, &mut starved, false, true)
                    .unwrap_or_else(|e| panic!("at {k}: {e}"));
            let mut ask = Vec::new();
            let mesh = mesh_face(&boundary, face, 0, &params, &[], &mut ask, false)
                .unwrap_or_else(|e| panic!("at {k}: {e}"));
            assert!(!mesh.triangles.is_empty());
            let samples: Vec<((f64, f64), Vec3)> = (0..=200)
                .flat_map(|i| (0..=80).map(move |j| (i as f64 / 200.0, j as f64 / 80.0)))
                .map(|(u, v)| ((u, v), surface.eval(u, v)))
                .collect();
            let walk = |p: Vec3, start: (f64, f64)| {
                surface
                    .project_from(p, start)
                    .ok()
                    .map(|(u, v)| ((u, v), surface.eval(u, v).distance(p)))
            };
            let nearer = |x: ((f64, f64), f64), y: ((f64, f64), f64)| if y.1 < x.1 { y } else { x };
            // A corner lies on the surface: its foot is the walk from the
            // nearest sample that ends on it.
            let corner = |p: Vec3| -> (f64, f64) {
                let mut near: Vec<(f64, (f64, f64))> =
                    samples.iter().map(|&(uv, s)| (s.distance(p), uv)).collect();
                near.select_nth_unstable_by(63, |a, b| a.0.total_cmp(&b.0));
                near.truncate(64);
                near.sort_by(|a, b| a.0.total_cmp(&b.0));
                let mut best = ((0.0, 0.0), f64::INFINITY);
                for &(_, start) in &near {
                    if let Some(found) = walk(p, start) {
                        best = nearer(best, found);
                    }
                    if best.1 <= 1e-9 * size {
                        break;
                    }
                }
                assert!(best.1 <= 1e-9 * size, "at {k}: a corner {:e} off", best.1);
                best.0
            };
            let feet: Vec<(f64, f64)> = mesh.positions.iter().map(|&p| corner(p)).collect();
            for (t, tri) in mesh.triangles.iter().enumerate() {
                let [a, b, c] = tri.map(|i| mesh.positions[i as usize]);
                let starts = tri.map(|i| feet[i as usize]);
                // Between the corners: the nearest of the walks from them.
                let between = |p: Vec3| {
                    starts
                        .iter()
                        .filter_map(|&start| walk(p, start))
                        .fold(((0.0, 0.0), f64::INFINITY), nearer)
                };
                for p in [a.lerp(b, 0.5), b.lerp(c, 0.5), c.lerp(a, 0.5)] {
                    let d = between(p).1;
                    assert!(
                        d <= tolerance * (1.0 + 1e-9),
                        "at {k}: triangle {t} {d:e} off"
                    );
                }
                let ((u, v), d) = between((a + b + c) * (1.0 / 3.0));
                assert!(
                    d <= tolerance * (1.0 + 1e-9),
                    "at {k}: triangle {t} {d:e} off"
                );
                let facing = (b - a).cross(c - a);
                let mean = [0, 1].map(|n| starts.iter().map(|s| [s.0, s.1][n]).sum::<f64>() / 3.0);
                let agrees =
                    |(u, v): (f64, f64)| surface.normal(u, v).is_some_and(|n| facing.dot(n) > 0.0);
                assert!(
                    agrees((u, v)) || agrees((mean[0], mean[1])),
                    "at {k}: triangle {t} faces away from the surface"
                );
            }
        }
    }

    #[test]
    fn a_small_loop_far_from_the_origin_found_to_rounding_is_not_walked() {
        // A gently curved patch a ten-thousandth of a unit across, 1e4
        // from the origin, and a loop round it whose points lie a few
        // units in the last place of their coordinates off the surface
        // (1e-11, either side): found by the search to rounding, which is
        // a hundred times a billionth of the loop's size. No point is
        // walked, and the ring is the search's, bit for bit.
        let k = 1e-4;
        let offset = Vec3::new(1e4, -1e4, 1e4);
        let mut ctrl = Vec::new();
        for i in 0..3 {
            for j in 0..3 {
                let (x, y) = (f64::from(i) * 0.5, f64::from(j) * 0.5);
                let z = 0.3 * (x - 0.5) * (y - 0.5) + 0.2 * x * x;
                ctrl.push(offset + Vec3::new(x, y, z) * k);
            }
        }
        let knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        let surface = Surface::Nurbs(
            NurbsSurface::new(2, 2, knots.clone(), knots, 3, 3, ctrl, vec![1.0; 9]).unwrap(),
        );
        let param = param_of(&surface);
        let points: Vec<(Vec3, Chord)> = round_the_domain(&surface, 40)
            .into_iter()
            .enumerate()
            .map(|(n, (p, chord))| {
                let (u, v) = surface.project(p).unwrap();
                let side = if n % 2 == 0 { 1.0 } else { -1.0 };
                (p + surface.normal(u, v).unwrap() * (side * 1e-11), chord)
            })
            .collect();
        let size = loop_size(&points);
        let feet: Vec<Uv> = points
            .iter()
            .map(|&(p, _)| param.project(p).unwrap())
            .collect();
        let at: Vec<(Vec3, [Vec3; 2])> = feet.iter().map(|&uv| param.derivatives(uv)).collect();
        let most = points
            .iter()
            .zip(&at)
            .map(|(&(p, _), &(foot, _))| foot.distance(p))
            .fold(0.0_f64, f64::max);
        assert!(most > 10.0 * FOUND_ON * size, "{most:e} against {size:e}");
        assert!(all_found_on(&points, &at, net_rounding(&surface), &[]));
        let tolerance = 1e-3 * k;
        let mut walked = feet.clone();
        let placing = follow_along_the_loop(&param, &points, &mut walked, tolerance, &[]);
        assert_eq!(placing, Placing::default());
        let bits = |uv: &[Uv]| -> Vec<[u64; 2]> {
            uv.iter()
                .map(|p| [p[0].to_bits(), p[1].to_bits()])
                .collect()
        };
        assert_eq!(bits(&walked), bits(&feet));
        let searched = build_ring(&param, &points, &[], 1.0, 0, 0, None, false, false).unwrap();
        let placed = build_ring(
            &param,
            &points,
            &[],
            1.0,
            0,
            0,
            Some(tolerance),
            false,
            false,
        )
        .unwrap();
        let uvs = |ring: &Ring| -> Vec<Uv> { ring.verts.iter().map(|v| v.uv).collect() };
        assert_eq!(bits(&uvs(&placed)), bits(&uvs(&searched)));
    }

    #[test]
    fn a_point_of_a_loose_edge_within_its_tolerance_of_the_search_s_foot_is_not_walked() {
        // The sheet with a sharp nose at 1: the search puts points of the
        // nose's edge (edge 3) in the dip behind the nose, 1.17 off, and the
        // loop does not jump. With edge 3's own tolerance at 2 those points
        // lie on the surface as far as the body says (`loose_by`): they are
        // not walked and keep the search's feet. At 0.5 they are walked to
        // the edge.
        let surface = nosed_sheet(1.0);
        let param = param_of(&surface);
        let params = TessParams {
            chordal_tolerance: 0.3,
            max_angle: Some(10f64.to_radians()),
            ..TessParams::default()
        };
        for (own, walked) in [(2.0, false), (0.5, true)] {
            let (mut body, edges) = sheet_of(&surface, 400, 50);
            body.set_edge_tolerance(craft3d_topo::EdgeId(3), own)
                .unwrap();
            let face = body.faces.first().unwrap();
            let loops = loop_points(&body, &edges, face, 0).unwrap();
            let loose = loose_by(&body, &loops[0]);
            assert_eq!(loose.len(), loops[0].len());
            for (&(_, (edge, _)), &allowed) in loops[0].iter().zip(&loose) {
                if edge == 3 {
                    assert_eq!(allowed, own);
                }
            }
            let mut starved = false;
            let (_, region, ..) = placed(
                &body,
                &edges,
                face,
                0,
                &params,
                &mut starved,
                false,
                false,
                true,
            )
            .unwrap();
            let most = region
                .verts
                .iter()
                .map(|v| param.eval(v.uv).distance(v.pos))
                .fold(0.0_f64, f64::max);
            if walked {
                assert!(most <= 1e-9 * 330.0, "edge 3 at {own}: {most:e}");
            } else {
                assert!(most > 1.0 && most < 1.3, "edge 3 at {own}: {most:e}");
            }
        }
    }
}
