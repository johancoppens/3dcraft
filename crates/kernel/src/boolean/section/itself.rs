//! Where two faces of one solid that do not border each other meet: the
//! section's means asked of one body.
//!
//! **Why** (docs/design/face-operations.md › *A face moved into a face it
//! does not border*, 2026-11-26). A face operation gives faces new
//! surfaces and closes the body round them again, every face, edge and
//! vertex keeping its number. Its checks ask where a vertex or an edge is
//! in the way of a face that moved; a face moved into the middle of a
//! smooth face far from it (a block's bottom into a dimple of its top)
//! has neither, and was built: a body that passes through itself.
//!
//! **What is asked.** Of every pair of faces of which one changed (it got
//! a new surface, or an edge of it was made again) and that share no
//! vertex: the curves and points in which their surfaces meet
//! (`craft3d_geom::intersect::meet_surfaces`, in the box the two faces
//! share, by the section's own tests of which pairs to meet, [`to_meet`]),
//! each curve cut where an edge of either face meets the other's surface
//! ([`edge_cuts`]), and of every stretch between two cuts three places:
//! whether they lie in both faces.
//!
//! **What proves a meeting.** One place: a point of a curve (or a point
//! of touch) that lies inside both faces and further than
//! [`INSIDE`] tolerances from the boundary of each. Two faces of a solid
//! have such a point in common only where the body meets itself, so what
//! is found is never a right body, whatever the cuts missed; the cuts are
//! what makes the look complete (between two of them a curve leaves
//! neither face), not what makes it sound. Whether the faces pass through
//! each other there or only touch is read as the section reads it
//! ([`passage`]: through by twice the tolerance or more is a crossing).
//!
//! **A touch is read as the boolean reads it** (2026-11-28). Where the
//! faces only touch as the section counts a touch (within half the
//! tolerance of each other, apart or through: a point of touch or a curve
//! geometry calls tangent with the two that near, or a curve along which
//! they stay on one side of each other or go through each other by half
//! the tolerance at most), the boolean's own rule decides, asked through
//! [`crate::boolean::Contacts`], not a copy of it: faces of two shells
//! touch (2026-10-15); two faces of one shell with the material between
//! them, thinning to nothing at the touch, are a wall the developer's rule
//! of 2026-10-18 keeps (`within_a_shell`, `walls_apart`), and the look
//! goes on past it. Further apart or through (the band of 2026-10-22) the
//! touch is refused as before. The boolean tells parts that rest on each
//! other along a curve from such a wall where it meets the curve's ends;
//! here the question is whether the material, the curves of touch taken
//! as cuts, falls into parts. A curve of touch with a free end cannot cut
//! it (`Two::free_end`): an end inside one of the two faces and on the
//! border of the other at which no other curve of touch of the body
//! passes or ends (no two other faces there, sharing no vertex, meet along
//! a curve through it that lies in both, `meet_along_through`): past it
//! the faces part, and the material on the curve's two sides joins round
//! the end. A curve without one (closed, from border to border, or carried
//! on at both ends by another curve of touch: a ring groove whose floor
//! touches the bottom along a circle; four grooves round an island, each
//! running into the next at a corner) is refused as a touch as before,
//! also where the material would join elsewhere (conservative). A point of
//! touch divides nothing.
//!
//! **What is not told.** A pair whose surfaces cannot be met (a march
//! that gives up), whose outline cannot be made or asked, or whose edges
//! cannot be cut says nothing, as before this look: it is counted
//! ([`Looked::untold`]) and the body judged by the checks there were.
//! A face is not asked against itself.
//!
//! **Faces that border each other** (2026-12-02, the review of
//! check/face-op-refind: a rod across a ring's hole, its wall moved out
//! until it runs into the ring's tube at the arm it did not touch, built
//! through itself). They meet rightly where they border each other, so
//! what proves a meeting is the same: a place inside both, clear of the
//! boundary of each (which the edges they share are on) by
//! [`NEIGHBOUR_INSIDE`] tolerances, more than [`INSIDE`] for the error of
//! a curve marched beside an edge the two meet along at a shallow angle.
//! Asked of a face that got a new surface (`moved`) against
//! each face it shares a vertex with, both on closed forms (a plane, a
//! cylinder, a cone, a sphere, a torus), and only for a crossing: a curve
//! the geometry calls tangent, a point of touch, a touch or a lens are
//! passed over (two faces tangent along the edge they share stay within
//! the tolerance of each other beside it, which is no meeting), and so are
//! two such faces on one surface. A pair whose surfaces meet only in
//! lines and circles that the edges they share cover is not asked further
//! ([`border_only`], before the body is made ready: a plate's top that
//! moves and the walls of its holes). Freeform faces that border each
//! other, two neighbours that both keep their surfaces, a touch or faces
//! on one surface away from where they border are not asked (owed).
//!
//! **Bounded.** Pairs in the order of the faces, on the calling thread;
//! at most [`MOST_ASKED`] pairs whose boxes meet, [`MOST_MET`] whose
//! surfaces are met and [`MOST_PLACES`] places along a curve; the work of
//! freeform surfaces counts against the operation's bound
//! (`craft3d_geom::allowance`), asked at every pair and curve. A look
//! that reaches a cap or the bound says so ([`Halt`]): it never passes a
//! body it did not finish looking at.

use super::super::Contacts;
use super::super::outline::{Outline, Side, nearest, onto};
use super::{
    Cut, FaceTree, Outlines, Pair, Passage, Solid, candidates, edge_cuts, face_id,
    meet_once_then_again, overlap, passage, to_meet,
};
use craft3d_geom::intersect::{SurfaceMeeting, meet_surfaces, meet_surfaces_once};
use craft3d_geom::support::{Piece, SurfaceNets, surface_piece};
use craft3d_geom::{Curve3, Surface};
use craft3d_math::{Band, Bbox3, Tolerance, Vec3};
use craft3d_topo::{Body, EdgeId, VertexId};
use std::collections::{BTreeMap, BTreeSet};

/// The most pairs of faces whose boxes meet that one look asks.
pub(crate) const MOST_ASKED: usize = 1 << 18;

/// The most pairs of faces whose surfaces one look meets: the pairs its
/// tests of boxes, hulls and covers do not prove apart. A closed form
/// takes about a tenth of a millisecond, so the cap is about a second of
/// analytic pairs; freeform pairs are held by the operation's work bound.
pub(crate) const MOST_MET: usize = 1 << 13;

/// The most places along one curve, or along the boundaries of two faces
/// on one surface, that one pair is asked at.
pub(crate) const MOST_PLACES: usize = 1 << 12;

/// How far inside a face, in tolerances, a place has to lie from the
/// face's boundary to count as inside it: the distance within which two
/// points are not told apart (the section's guard). Nearer the boundary
/// a place says nothing: there the checks of edges and vertices ask. The
/// band's [`Band::apart`].
const INSIDE: f64 = Band::APART;

/// How far inside both of two faces that border each other, in
/// tolerances, a place of a curve their surfaces meet in has to lie to
/// count as a crossing away from where they border each other. Where they
/// border each other at a shallow angle, a curve the march found within a
/// quarter of the tolerance of both surfaces may lie that quarter over the
/// sine of the angle from the edge they share: two tolerances at about 7
/// degrees, sixteen at about 0.9. Nearer the edges than this a place says
/// nothing of such faces; a crossing that matters lies far from them (the
/// rod's wall in the ring's other arm, a whole arm away). A number of its
/// own, chosen with that room, not derived.
const NEIGHBOUR_INSIDE: f64 = 16.0;

/// The places a curve is asked at where its cuts could not be found: so
/// many, evenly along it. What they find is a meeting; what they miss is
/// not told.
const BLIND: u32 = 16;

/// The most spans of a freeform surface that [`flat_apart`] holds against
/// a plane, and the most pieces of it that it looks at.
const FLAT_SPANS: u64 = 64;
const FLAT_PIECES: u64 = 128;

/// The most pairs of pieces of two freeform surfaces that
/// [`freeform_apart`] looks at.
const FREE_PAIRS: u64 = 1024;

/// How two faces of one solid meet, inside both, where they do not border
/// each other (`craft3d_kernel::boolean::meets_itself`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SelfMeet {
    /// They pass through each other, along a curve inside both, by twice
    /// the tolerance or more.
    Crossing,
    /// They border each other (share a vertex), and pass through each
    /// other away from where they do, along a curve inside both, by twice
    /// the tolerance or more (see the module's documentation).
    CrossingNeighbour,
    /// They touch inside both: in a point, along a curve, or through each
    /// other by less than twice the tolerance; and the boolean's rule does
    /// not read the touch as a wall of one shell that thins to nothing
    /// there (see the module's documentation).
    Touching,
    /// They lie on one surface, a place of the one's boundary inside the
    /// other.
    Lying,
}

/// A place where two faces of one solid meet, inside both.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Met {
    /// The face that changed, and the face it meets.
    pub faces: (usize, usize),
    pub at: Vec3,
    pub meets: SelfMeet,
}

/// What a look that ran to its end found.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Looked {
    /// The first meeting, in the order of the faces; `None` when no pair
    /// asked meets.
    pub met: Option<Met>,
    /// The pairs whose surfaces were met.
    pub pairs: usize,
    /// The pairs that could not be told.
    pub untold: usize,
}

/// Why a look did not run to its end.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Halt {
    /// The operation's work bound was reached.
    Spent,
    /// One of the look's caps was reached.
    Capped,
}

/// Why one pair gave no answer.
enum Stopped {
    /// It cannot be told: the pair says nothing.
    Untold,
    /// A cap was reached: the look ends.
    Capped,
}

fn most_asked() -> usize {
    #[cfg(test)]
    if let Some(most) = tests::AT_MOST_ASKED.with(std::cell::Cell::get) {
        return most;
    }
    MOST_ASKED
}

fn most_met() -> usize {
    #[cfg(test)]
    if let Some(most) = tests::AT_MOST_MET.with(std::cell::Cell::get) {
        return most;
    }
    MOST_MET
}

/// The first place where a face of `changed` meets a face of `solid` it
/// shares no vertex with, inside both, or crosses a face it shares a
/// vertex with of the pairs `bordering` ([`bordering`]: each as (lower,
/// higher)) away from where they border each other (see the module
/// documentation). `changed` are indices of the body's faces; one that is
/// not a face of it is passed over. A place for which `keep` says `false`
/// is passed over too, and the look goes on (a body taken from another
/// solid, meeting itself outside that solid: `tweak::Role`).
pub(crate) fn look(
    solid: &Solid,
    changed: &BTreeSet<usize>,
    bordering: &BTreeSet<(usize, usize)>,
    keep: &dyn Fn(Vec3) -> bool,
    tolerance: &Tolerance,
) -> Result<Looked, Halt> {
    let tol = tolerance.linear;
    let corners = corners(solid.body);
    let mut looked = Looked::default();
    let mut asked = 0_usize;
    let mut rule = Rule {
        body: solid.body,
        tol,
        corners: &corners,
        contacts: None,
        keep,
    };
    for &fa in changed {
        let Some(box_a) = solid.boxes.get(fa) else {
            continue;
        };
        for fb in candidates(solid, box_a, tol) {
            // Each pair once: two faces that both changed, from the lower.
            if fb == fa || (fb < fa && changed.contains(&fb)) {
                continue;
            }
            let Some(box_b) = solid.boxes.get(fb) else {
                continue;
            };
            let neighbours = share(&corners, fa, fb);
            if !box_a.meets(box_b, tolerance.band().apart())
                || (neighbours && !bordering.contains(&(fa.min(fb), fa.max(fb))))
            {
                continue;
            }
            asked = asked.saturating_add(1);
            if asked > most_asked() {
                return Err(Halt::Capped);
            }
            if craft3d_geom::allowance::pass() {
                return Err(Halt::Spent);
            }
            let found = pair(
                solid,
                (fa, box_a),
                (fb, neighbours),
                tolerance,
                &mut looked.pairs,
                &mut rule,
            );
            // A pair during which the bound was reached is not believed,
            // whatever it gave.
            if craft3d_geom::allowance::exhausted() {
                return Err(Halt::Spent);
            }
            match found {
                Ok(None) => {}
                Ok(Some(met)) => {
                    looked.met = Some(met);
                    return Ok(looked);
                }
                Err(Stopped::Untold) => looked.untold = looked.untold.saturating_add(1),
                Err(Stopped::Capped) => return Err(Halt::Capped),
            }
            if looked.pairs > most_met() {
                return Err(Halt::Capped);
            }
        }
    }
    Ok(looked)
}

/// Whether a face of `changed` has a face near it that it shares no
/// vertex with: one whose box comes within twice the tolerance `tol` of
/// its own, by boxes that certainly hold the faces (`Body::face_bbox`; a
/// face without one counts as near everything). Where none has, [`look`]
/// would ask no pair (faces further apart than that neither cross nor
/// touch), and the body need not be made ready for it: every face's hull
/// is what a look costs a body none of whose changed faces has anything
/// near, a plate with a thousand holes whose top moves.
pub(crate) fn any_near(body: &Body, changed: &BTreeSet<usize>, tol: f64) -> bool {
    let everywhere = Bbox3::from_corners(
        Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY),
        Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY),
    );
    let boxes: Vec<Bbox3> = (0..body.faces.len())
        .map(|face| body.face_bbox(face_id(face)).unwrap_or(everywhere))
        .collect();
    let corners = corners(body);
    let tree = FaceTree::new(&boxes);
    let near = Band::of(tol).apart();
    changed.iter().any(|&fa| {
        let Some(box_a) = boxes.get(fa) else {
            return false;
        };
        tree.candidates(|b| box_a.meets(b, near))
            .into_iter()
            .any(|fb| {
                fb != fa
                    && boxes.get(fb).is_some_and(|box_b| box_a.meets(box_b, near))
                    && !share(&corners, fa, fb)
            })
    })
}

/// Per face of the body, its vertices, ascending and each once.
fn corners(body: &Body) -> Vec<Vec<VertexId>> {
    (0..body.faces.len())
        .map(|face| craft3d_topo::face_vertices(body, face_id(face)))
        .collect()
}

/// Whether faces `a` and `b` have a vertex in common.
fn share(corners: &[Vec<VertexId>], a: usize, b: usize) -> bool {
    let (Some(a), Some(b)) = (corners.get(a), corners.get(b)) else {
        return false;
    };
    craft3d_topo::share(a, b)
}

/// How many tolerances of a line or circle in which two faces that border
/// each other meet may be left uncovered by the edges they share, and the
/// pair still be proven to meet only along them ([`border_only`]): what a
/// curve clipped to the box the two faces share has past the ends of their
/// edge (the box is grown by twice the tolerance, and a curve slanted
/// across a corner of it runs further), with room. A crossing that leaves
/// the shared edges for less than that is not told.
const BORDER_SLACK: f64 = 4.0 * INSIDE;

/// Whether `surface` is a closed form: a plane, a cylinder, a cone, a
/// sphere or a torus.
fn closed_form(surface: &Surface) -> bool {
    !matches!(surface, Surface::Bezier(_) | Surface::Nurbs(_))
}

/// The pairs of faces of `body` that border each other that [`look`]
/// asks, each as (lower, higher): every face of `moved` (it got a new
/// surface) with every face it shares a vertex with, both on closed forms,
/// but for those [`border_only`] proves to meet only along the edges they
/// share. A face without a box is asked against all its neighbours.
pub(crate) fn bordering(
    body: &Body,
    moved: &BTreeSet<usize>,
    tolerance: &Tolerance,
) -> BTreeSet<(usize, usize)> {
    let mut pairs = BTreeSet::new();
    if moved.is_empty() {
        return pairs;
    }
    let corners = corners(body);
    let mut at: BTreeMap<VertexId, Vec<usize>> = BTreeMap::new();
    for (face, vertices) in corners.iter().enumerate() {
        for &vertex in vertices {
            at.entry(vertex).or_default().push(face);
        }
    }
    // Each face's box and edges, made when first asked for: of a plate
    // with thousands of holes whose top moves, the top and its neighbours.
    let mut known: BTreeMap<usize, (Option<Bbox3>, Vec<EdgeId>)> = BTreeMap::new();
    let mut of = |face: usize| {
        known
            .entry(face)
            .or_insert_with(|| {
                (
                    body.face_bbox(face_id(face)).ok(),
                    craft3d_topo::face_edges(body, face_id(face)),
                )
            })
            .clone()
    };
    let closed = |face: usize| {
        body.faces
            .get(face)
            .is_some_and(|f| closed_form(&f.surface))
    };
    let mut seen: BTreeSet<(usize, usize)> = BTreeSet::new();
    for &fa in moved {
        if !closed(fa) {
            continue;
        }
        let (box_a, edges_a) = of(fa);
        let mut next: BTreeSet<usize> = BTreeSet::new();
        for vertex in corners.get(fa).into_iter().flatten() {
            next.extend(at.get(vertex).into_iter().flatten().copied());
        }
        for fb in next {
            let pair = (fa.min(fb), fa.max(fb));
            if fb == fa || !closed(fb) || !seen.insert(pair) {
                continue;
            }
            let (box_b, edges_b) = of(fb);
            let (Some(corners_a), Some(corners_b)) = (corners.get(fa), corners.get(fb)) else {
                pairs.insert(pair);
                continue;
            };
            let proven = match (&box_a, &box_b) {
                (Some(box_a), Some(box_b)) => border_only(
                    body,
                    (fa, box_a, corners_a, &edges_a),
                    (fb, box_b, corners_b, &edges_b),
                    tolerance,
                ),
                _ => false,
            };
            if !proven {
                pairs.insert(pair);
            }
        }
    }
    pairs
}

/// Whether `a` and `b` are surfaces of revolution about one axis (within
/// `tol` of it): cylinders, cones and tori whose axes are one line, and
/// spheres whose centres lie on it (two spheres always are). Their meeting
/// is circles about that axis, in closed form ([`border_only`]).
fn coaxial(a: &Surface, b: &Surface, tol: f64) -> bool {
    // A point on the axis and its direction; a sphere has its centre and
    // any direction.
    let axis = |s: &Surface| -> Option<(Vec3, Option<Vec3>)> {
        match s {
            Surface::Cylinder(c) => Some((c.frame().origin(), Some(c.frame().z()))),
            Surface::Cone(c) => Some((c.frame().origin(), Some(c.frame().z()))),
            Surface::Torus(t) => Some((t.frame().origin(), Some(t.frame().z()))),
            Surface::Sphere(s) => Some((s.frame().origin(), None)),
            Surface::Plane(_) | Surface::Bezier(_) | Surface::Nurbs(_) => None,
        }
    };
    // How far `p` lies from the line through `q` along the unit `d`.
    let off = |p: Vec3, q: Vec3, d: Vec3| {
        let r = p - q;
        (r - d * r.dot(d)).length()
    };
    match (axis(a), axis(b)) {
        (Some((pa, Some(da))), Some((pb, Some(db)))) => {
            da.cross(db).length() <= 1e-12 && off(pb, pa, da) <= tol
        }
        (Some((pa, Some(da))), Some((pb, None))) | (Some((pb, None)), Some((pa, Some(da)))) => {
            off(pb, pa, da) <= tol
        }
        (Some((_, None)), Some((_, None))) => true,
        _ => false,
    }
}

/// Whether faces `a` and `b` of `body`, which share a vertex, are proven to
/// meet only where they border each other, before the body is made ready
/// for a look: one of them flat or the two about one axis ([`coaxial`]: a
/// round's wall and the face it rounds onto, a boss's wall and its foot's
/// fillet), their surfaces meet (by the closed form)
/// in the box their boxes share in lines and circles alone, each covered by
/// the edges they share that lie along it, their lengths summed (the
/// edges of a valid body do not overlap), but for [`BORDER_SLACK`]
/// tolerances; and in no point away from a vertex they share. A curve the
/// geometry calls tangent is passed over, and so are surfaces that do not
/// meet there or are one surface, as [`pair`] passes them for such faces.
/// A plate's top that moves meets each hole's wall in the circle they
/// border each other along and each side in the line they do: such pairs
/// need nothing more. Each face with its box and its vertices and edges,
/// ascending. `false` where it is not proven.
fn border_only(
    body: &Body,
    (a, box_a, corners_a, edges_a): (usize, &Bbox3, &[VertexId], &[EdgeId]),
    (b, box_b, corners_b, edges_b): (usize, &Bbox3, &[VertexId], &[EdgeId]),
    tolerance: &Tolerance,
) -> bool {
    let tol = tolerance.linear;
    let band = tolerance.band();
    let (Some(fa), Some(fb)) = (body.faces.get(a), body.faces.get(b)) else {
        return false;
    };
    if !matches!(fa.surface, Surface::Plane(_))
        && !matches!(fb.surface, Surface::Plane(_))
        && !coaxial(&fa.surface, &fb.surface, tol)
    {
        return false;
    }
    // Boxes further apart than twice the tolerance hold faces that meet
    // nowhere.
    let Some(room) = overlap(box_a, box_b, band.apart()) else {
        return true;
    };
    let meeting = match meet_surfaces_once(&fa.surface, &fb.surface, &room, tolerance) {
        Ok(SurfaceMeeting::None | SurfaceMeeting::Coincident { .. }) => return true,
        Ok(SurfaceMeeting::Meets(meeting)) => meeting,
        Err(_) => return false,
    };
    let shared_vertices = craft3d_topo::common(corners_a, corners_b);
    let at_a_vertex = |p: Vec3| {
        shared_vertices.iter().any(|&id| {
            body.vertex(id)
                .is_some_and(|vertex| vertex.point.distance(p) <= band.apart())
        })
    };
    if !meeting.points.iter().all(|&p| at_a_vertex(p)) {
        return false;
    }
    let shared = craft3d_topo::common(edges_a, edges_b);
    // The length of a line or circle piece; `None` for any other curve.
    let length = |curve: &Curve3, (t0, t1): (f64, f64)| match curve {
        Curve3::Circle(circle) => Some(circle.radius() * (t1 - t0).abs()),
        Curve3::Line(_) => Some(curve.eval(t0).distance(curve.eval(t1))),
        Curve3::Ellipse(_) | Curve3::Nurbs(_) => None,
    };
    for curve in &meeting.curves {
        if curve.tangent {
            continue;
        }
        let (t0, t1) = curve.range;
        if !(t0.is_finite() && t1.is_finite() && t1 > t0) {
            return false;
        }
        let Some(whole) = length(&curve.curve, curve.range) else {
            return false;
        };
        let mut covered = 0.0;
        for &id in &shared {
            let Some(edge) = body.edge(id) else {
                return false;
            };
            let (e0, e1) = edge.range;
            let Some(along) = length(&edge.curve, edge.range) else {
                continue;
            };
            let on = [e0, 0.5 * (e0 + e1), e1].into_iter().all(|t| {
                nearest(&curve.curve, curve.range, edge.curve.eval(t))
                    .is_some_and(|(_, d)| d <= tol)
            });
            if on && along.is_finite() {
                covered += along;
            }
        }
        if !whole.is_finite() || covered < whole - BORDER_SLACK * tol {
            return false;
        }
    }
    true
}

/// Whether the plane `flat` and the freeform surface `freeform` are proven
/// further apart than `margin`: every piece of the freeform surface lies
/// to one side of the plane by more than that, by the least and the most
/// of its height over the plane on the piece's Bézier nets
/// (`craft3d_geom::support`: a rational Bézier piece with positive weights
/// lies in the hull of its net). A piece that does not say is halved, the
/// way (along u or along v) whose worse half lies further off the plane;
/// [`FLAT_PIECES`] pieces at most. `false` where it is not proven, and for
/// any other two surfaces.
///
/// Asked before the pair's outlines are, because the outline of a
/// freeform face needs the index of its surface, which is counted at some
/// ten thousand units of work a face: a bottom moved up under 240 spline
/// faces, 0.05 clear of the lowest, counted 2.9 million units with every
/// one of the 144 faces whose control points reach below it indexed, for
/// 1.4 million before the look (2026-11-26); so proven, a face costs a
/// few pieces. What it proves is what the section's own test of a hull
/// against a surface proves (`to_meet`), more sharply: two surfaces
/// further apart than twice the tolerance meet nowhere, and their faces
/// neither. (Pieces of one surface that are each proven clear lie on one
/// side of the plane: the surface is in one piece.)
fn flat_apart(flat: &Surface, freeform: &Surface, margin: f64) -> bool {
    let Surface::Plane(plane) = flat else {
        return false;
    };
    if !freeform.is_freeform() || crate::offset_face::spans(freeform) > FLAT_SPANS {
        return false;
    }
    // The nets are made again for every pair the face is in, and counted
    // nowhere (at most 64 spans): owed, made once per face of a look.
    let Ok(nets) = SurfaceNets::of(freeform) else {
        return false;
    };
    let normal = plane.frame().z();
    let level = plane.frame().origin().dot(normal);
    // How far the piece over `u` and `v` is proven to lie off the plane:
    // not positive where it may reach it.
    let off = |(u, v): Uv| {
        surface_piece(freeform, &nets, u, v).map(|piece| {
            let (low, high) = (piece.least(normal) - level, piece.most(normal) - level);
            low.max(-high)
        })
    };
    let mut left = vec![freeform.domain()];
    let mut asked = 0_u64;
    let mut proven = true;
    while let Some((u, v)) = left.pop() {
        asked = asked.saturating_add(1);
        if asked > FLAT_PIECES {
            proven = false;
            break;
        }
        match off((u, v)) {
            Some(clear) if clear > margin => continue,
            Some(_) => {}
            None => {
                proven = false;
                break;
            }
        }
        let (um, vm) = (0.5 * (u.0 + u.1), 0.5 * (v.0 + v.1));
        let ways = [
            [((u.0, um), v), ((um, u.1), v)],
            [(u, (v.0, vm)), (u, (vm, v.1))],
        ];
        // The worse half of each way; a half that says nothing is the
        // worst there is.
        let worse = |way: &[Uv; 2]| {
            way.iter()
                .map(|half| {
                    off(*half)
                        .filter(|o| !o.is_nan())
                        .unwrap_or(f64::NEG_INFINITY)
                })
                .fold(f64::INFINITY, f64::min)
        };
        let [along_u, along_v] = ways;
        left.extend(if worse(&along_v) > worse(&along_u) {
            along_v
        } else {
            along_u
        });
    }
    // A piece and its halves: five pieces cut and held against the plane.
    craft3d_geom::allowance::charge(asked.saturating_mul(5));
    proven
}

/// A box of a surface's parameters: its range in u and in v.
type Uv = ((f64, f64), (f64, f64));

/// A freeform surface with its Bézier nets, to cut pieces from
/// ([`freeform_apart`]).
struct Netted<'s> {
    surface: &'s Surface,
    nets: SurfaceNets,
}

impl<'s> Netted<'s> {
    /// `None` for a surface that is not freeform, has more than
    /// [`FLAT_SPANS`] spans, or has no nets.
    fn of(surface: &'s Surface) -> Option<Self> {
        if !surface.is_freeform() || crate::offset_face::spans(surface) > FLAT_SPANS {
            return None;
        }
        // Made again for every pair, and counted nowhere, as in
        // [`flat_apart`]: owed, made once per face of a look.
        let nets = SurfaceNets::of(surface).ok()?;
        Some(Netted { surface, nets })
    }

    fn piece(&self, (u, v): Uv) -> Option<Piece> {
        surface_piece(self.surface, &self.nets, u, v)
    }

    /// The unit normal at the middle of the box, where there is one.
    fn normal(&self, (u, v): Uv) -> Option<Vec3> {
        self.surface
            .normal(0.5 * (u.0 + u.1), 0.5 * (v.0 + v.1))
            .and_then(Vec3::normalized)
    }

    /// The box halved along the parameter the surface runs further along
    /// in space there (by the chords across the box's middle).
    fn halves(&self, (u, v): Uv) -> [Uv; 2] {
        let (um, vm) = (0.5 * (u.0 + u.1), 0.5 * (v.0 + v.1));
        let chord = |from: (f64, f64), to: (f64, f64)| {
            self.surface
                .eval(from.0, from.1)
                .distance(self.surface.eval(to.0, to.1))
        };
        if chord((um, v.0), (um, v.1)) > chord((u.0, vm), (u.1, vm)) {
            [(u, (v.0, vm)), (u, (vm, v.1))]
        } else {
            [((u.0, um), v), ((um, u.1), v)]
        }
    }
}

/// Whether the freeform surfaces `a` and `b` are proven further apart
/// than `margin`: every piece of the one lies beyond every piece of the
/// other along some direction by more than that. For a unit direction
/// `d` and points `p`, `q`, `|q − p| ≥ d · (q − p)`; so where the least of
/// `d · x` over one piece exceeds the most over the other by `g > 0`, the
/// pieces are at least `g` apart (the least and the most proven on the
/// pieces' Bézier nets, `craft3d_geom::support`). Asked along the three
/// axes and the two surfaces' normals at the middles of the pieces; a pair
/// no direction parts has its larger piece halved, [`FREE_PAIRS`] pairs at
/// most. `false` where it is not proven, and for any other two surfaces.
///
/// Asked, as [`flat_apart`] is, before the pair's outlines and covers
/// are: the top of a plate with twelve slots between wavy spline walls
/// 0.3 apart, offset by 1, took 1.7 s for 0.6 s before the look
/// (2026-11-26, the Strix, release), all of it in proving 23 pairs of
/// walls apart by the section's own means.
fn freeform_apart(a: &Surface, b: &Surface, margin: f64) -> bool {
    let (Some(a), Some(b)) = (Netted::of(a), Netted::of(b)) else {
        return false;
    };
    let parted_along = |pa: &Piece, pb: &Piece, d: Vec3| {
        pb.least(d) - pa.most(d) > margin || pa.least(d) - pb.most(d) > margin
    };
    let mut left = vec![(a.surface.domain(), b.surface.domain())];
    let mut asked = 0_u64;
    let mut proven = true;
    while let Some((at_a, at_b)) = left.pop() {
        asked = asked.saturating_add(1);
        let (Some(pa), Some(pb)) = (a.piece(at_a), b.piece(at_b)) else {
            proven = false;
            break;
        };
        if asked > FREE_PAIRS {
            proven = false;
            break;
        }
        // Along the axes: whether one parts them, and how large each is.
        let mut parted = false;
        let mut sizes = (0.0_f64, 0.0_f64);
        for d in [Vec3::X, Vec3::Y, Vec3::Z] {
            let (la, ma, lb, mb) = (pa.least(d), pa.most(d), pb.least(d), pb.most(d));
            parted |= lb - ma > margin || la - mb > margin;
            sizes = (sizes.0.max(ma - la), sizes.1.max(mb - lb));
        }
        if !parted {
            parted = [a.normal(at_a), b.normal(at_b)]
                .into_iter()
                .flatten()
                .any(|d| parted_along(&pa, &pb, d));
        }
        if parted {
            continue;
        }
        if sizes.1 > sizes.0 {
            left.extend(b.halves(at_b).map(|half| (at_a, half)));
        } else {
            left.extend(a.halves(at_a).map(|half| (half, at_b)));
        }
    }
    // Two pieces cut and held against each other along five directions.
    craft3d_geom::allowance::charge(asked.saturating_mul(2));
    proven
}

/// The boolean's reading of a touch ([`Contacts`]), made when the look
/// first finds one: a body with no touch costs nothing more. With the
/// faces' vertices, to pass over pairs that share one.
struct Rule<'b> {
    body: &'b Body,
    tol: f64,
    corners: &'b [Vec<VertexId>],
    contacts: Option<Contacts<'b>>,
    /// Whether a place found counts ([`look`]'s `keep`).
    keep: &'b dyn Fn(Vec3) -> bool,
}

impl<'b> Rule<'b> {
    fn contacts(&mut self) -> &mut Contacts<'b> {
        let (body, tol) = (self.body, self.tol);
        self.contacts
            .get_or_insert_with(|| Contacts::new(body, tol))
    }
}

/// Two faces of one solid, each with its outline and its box.
#[derive(Clone, Copy)]
struct Two<'s> {
    solid: &'s Solid<'s>,
    faces: (usize, usize),
    outlines: (&'s Outline, &'s Outline),
    boxes: (&'s Bbox3, &'s Bbox3),
    tol: f64,
}

impl Two<'_> {
    /// Whether the place whose points on the two faces' surfaces are `pa`
    /// and `pb` lies inside both faces, further than [`INSIDE`] tolerances
    /// from the boundary of each; `None` where a face cannot say.
    fn holds(&self, pa: Vec3, pb: Vec3) -> Option<bool> {
        self.holds_by(pa, pb, INSIDE)
    }

    /// [`Two::holds`], further than `inside` tolerances from the boundary
    /// of each face.
    fn holds_by(&self, pa: Vec3, pb: Vec3, inside: f64) -> Option<bool> {
        let near = inside * self.tol;
        let each = [
            (self.faces.0, self.outlines.0, self.boxes.0, pa),
            (self.faces.1, self.outlines.1, self.boxes.1, pb),
        ];
        // What is cheap first, of both faces: outside a face's box, or
        // further from it than its cover, is outside the face.
        for (face, _, bbox, p) in each {
            if !(p.is_finite() && bbox.contains(p, near) && self.solid.may_hold(face, p, self.tol))
            {
                return Some(false);
            }
        }
        for (_, outline, _, p) in each {
            if outline.within(p, near) {
                return Some(false);
            }
            match outline.side(p, self.tol) {
                Ok(Side::In) => {}
                Ok(Side::On | Side::Out) => return Some(false),
                Err(_) => return None,
            }
        }
        Some(true)
    }

    fn met(&self, at: Vec3, meets: SelfMeet) -> Met {
        Met {
            faces: self.faces,
            at,
            meets,
        }
    }

    /// Whether `p` lies inside the first face (`first`) or the second,
    /// further than [`INSIDE`] tolerances from its boundary, by the tests
    /// [`Two::holds`] asks of each; `None` where the face cannot say.
    fn inside(&self, first: bool, p: Vec3) -> Option<bool> {
        let near = INSIDE * self.tol;
        let (face, outline, bbox) = if first {
            (self.faces.0, self.outlines.0, self.boxes.0)
        } else {
            (self.faces.1, self.outlines.1, self.boxes.1)
        };
        if !(p.is_finite() && bbox.contains(p, near) && self.solid.may_hold(face, p, self.tol)) {
            return Some(false);
        }
        if outline.within(p, near) {
            return Some(false);
        }
        match outline.side(p, self.tol) {
            Ok(Side::In) => Some(true),
            Ok(Side::On | Side::Out) => Some(false),
            Err(_) => None,
        }
    }

    /// Whether the stretch of `curve` from `lo` to `hi`, inside both faces,
    /// has a free end (see the module's documentation): an end inside one
    /// face and not inside the other (on its border), where no other curve
    /// of touch of the body passes or ends: no two faces at the end that
    /// share no vertex, but for these two, meet along a curve through it
    /// that lies in both ([`meet_along_through`]). Past such an end the
    /// faces there part from each other, so the material on the curve's two
    /// sides joins round it, and the curve divides nothing. Where a face at
    /// the end cannot be asked, the end is not free. A stretch split by a
    /// cut between two places inside both faces is not free at that cut:
    /// the touch is then refused where it may not divide anything.
    fn free_end(
        &self,
        curve: &Curve3,
        (lo, hi): (f64, f64),
        rule: &mut Rule<'_>,
        tolerance: &Tolerance,
    ) -> bool {
        for t in [lo, hi] {
            let end = curve.eval(t);
            let (Some(in_a), Some(in_b)) = (self.inside(true, end), self.inside(false, end)) else {
                continue;
            };
            if in_a == in_b {
                continue;
            }
            let corners = rule.corners;
            let Some(at) = rule.contacts().faces_at(end) else {
                continue;
            };
            let mut carried = false;
            'pairs: for (i, &x) in at.iter().enumerate() {
                for &y in at.iter().skip(i + 1) {
                    let these = (x, y) == self.faces || (y, x) == self.faces;
                    if these || share(corners, x, y) {
                        continue;
                    }
                    if meet_along_through(self.solid, (x, y), end, tolerance) {
                        carried = true;
                        break 'pairs;
                    }
                }
            }
            if !carried {
                return true;
            }
        }
        false
    }

    /// Faces on one surface: a place of the boundary of either (the ends
    /// and three places between of every piece of it) inside the other.
    /// Two faces that overlap with no such place (one covers the other
    /// exactly) are not told.
    ///
    /// **What it does not see (owed, the review of 2026-11-28).** Only
    /// those places are asked, and where every one of them misses, the
    /// answer is nothing, not untold: two faces whose overlap lies between
    /// the places asked of both boundaries pass. Two crossing channels
    /// whose floors come to lie in one plane, on a turned frame, the cross
    /// of their overlap clear of every quarter point, are built with the
    /// two floors over each other (by the base as well). Owed: ask where
    /// the boundaries cross (as the section does for faces in one surface,
    /// `edge_crossings` and `lying_edges`), or count such a pair as untold
    /// (`docs/design/face-operations.md` › *A face moved into a face it
    /// does not border* › *Owed*).
    fn lying(&self, keep: &dyn Fn(Vec3) -> bool) -> Result<Option<Met>, Stopped> {
        let near = INSIDE * self.tol;
        let mut unsure = false;
        let mut asked = 0_usize;
        let both = [
            (self.outlines.0, self.outlines.1, self.boxes.1),
            (self.outlines.1, self.outlines.0, self.boxes.0),
        ];
        for (own, other, other_box) in both {
            for seg in own.loops.iter().flatten() {
                for p in [seg.a, seg.at(0.25), seg.at(0.5), seg.at(0.75)] {
                    if !(p.is_finite() && other_box.contains(p, near)) {
                        continue;
                    }
                    asked = asked.saturating_add(1);
                    if asked > MOST_PLACES {
                        return Err(Stopped::Capped);
                    }
                    if other.within(p, near) {
                        continue;
                    }
                    match other.side(p, self.tol) {
                        Ok(Side::In) if keep(p) => {
                            return Ok(Some(self.met(p, SelfMeet::Lying)));
                        }
                        Ok(Side::In) => {}
                        Ok(Side::On | Side::Out) => {}
                        Err(_) => unsure = true,
                    }
                }
            }
        }
        if unsure {
            Err(Stopped::Untold)
        } else {
            Ok(None)
        }
    }
}

/// How faces `fa` and `fb` of `solid` meet, inside both: `Ok(None)` when
/// they are proven apart or their surfaces meet in neither of them.
/// `met` counts the pairs whose surfaces were met.
/// Whether faces `x` and `y` of `solid` meet along a curve through `at`:
/// a stretch, between two of its cuts, of a curve in which their surfaces
/// meet, that starts or ends at `at` or runs past it, and whose middle lies
/// inside or on both faces (the look's own reading of a stretch: between
/// two cuts a curve leaves neither face). Points in which the surfaces only
/// touch carry no curve on. `true` where it cannot be told.
fn meet_along_through(
    solid: &Solid,
    (x, y): (usize, usize),
    at: Vec3,
    tolerance: &Tolerance,
) -> bool {
    let tol = tolerance.linear;
    let Some(box_x) = solid.boxes.get(x) else {
        return true;
    };
    let covers = (solid.covers.as_slice(), solid.covers.as_slice());
    let found = to_meet((solid, x, box_x), (solid, y), covers, Outlines::Make, tol);
    let Ok(found) = found else {
        return true;
    };
    let Some(Pair {
        box_b,
        within,
        room,
        oa,
        ob,
    }) = found
    else {
        return false;
    };
    let near = (solid.near.get(x), solid.near.get(y));
    let once = |room: &Bbox3| meet_surfaces_once(&oa.surface, &ob.surface, room, tolerance);
    let again = |room: &Bbox3| meet_surfaces(&oa.surface, &ob.surface, room, tolerance);
    let meeting =
        match meet_once_then_again((box_x, box_b), near, (&within, room), tol, once, again) {
            Ok(SurfaceMeeting::None) => return false,
            Ok(SurfaceMeeting::Meets(meeting)) => meeting,
            Ok(SurfaceMeeting::Coincident { .. }) | Err(_) => return true,
        };
    if meeting.curves.is_empty() {
        return false;
    }
    let mut cuts: Vec<Cut> = Vec::new();
    let shared = overlap(box_x, box_b, tolerance.band().apart()).unwrap_or(within);
    let named = [solid.name(x), solid.name(y)];
    let (cx, cy) = (solid.cover(x, tol), solid.cover(y, tol));
    let of_x = edge_cuts(
        solid, x, ob, &shared, cy, &named, tolerance, None, &mut cuts,
    );
    let of_y = edge_cuts(
        solid, y, oa, &shared, cx, &named, tolerance, None, &mut cuts,
    );
    if of_x.is_err() || of_y.is_err() {
        return true;
    }
    let on_both = |p: Vec3| {
        let held = |o: &Outline| match o.side(p, tol) {
            Ok(Side::In | Side::On) => Some(true),
            Ok(Side::Out) => Some(false),
            Err(_) => None,
        };
        match (held(oa), held(ob)) {
            (Some(a), Some(b)) => a && b,
            _ => true,
        }
    };
    for curve in &meeting.curves {
        let (first, last) = curve.range;
        if !(first.is_finite() && last.is_finite() && last > first) {
            return true;
        }
        let Some((t_at, d)) = nearest(&curve.curve, (first, last), at) else {
            return true;
        };
        if d > tol {
            continue;
        }
        // The places along the curve: its ends, its cuts and the end
        // asked about, those within the tolerance of one another as one.
        let mut places: Vec<f64> = vec![first, last, t_at];
        for cut in &cuts {
            if let Some((t, d)) = nearest(&curve.curve, (first, last), cut.point)
                && d <= tol
            {
                places.push(t);
            }
        }
        if places.len() > MOST_PLACES {
            return true;
        }
        places.sort_by(f64::total_cmp);
        let mut kept: Vec<f64> = Vec::new();
        for t in places {
            let p = curve.curve.eval(t);
            let close = |&s: &f64| curve.curve.eval(s).distance(p) <= tol;
            if !kept.last().is_some_and(close) {
                kept.push(t);
            }
        }
        // The stretches that start or end at the place asked about.
        let at_place = |t: f64| curve.curve.eval(t).distance(curve.curve.eval(t_at)) <= tol;
        for (&lo, &hi) in kept.iter().zip(kept.iter().skip(1)) {
            if (at_place(lo) || at_place(hi)) && on_both(curve.curve.eval(0.5 * (lo + hi))) {
                return true;
            }
        }
    }
    false
}

/// A touch is read by `rule`, the boolean's (see the module's
/// documentation). Faces that border each other (`neighbours`) are asked
/// for a crossing alone: a point of touch, a curve the geometry calls
/// tangent, a touch or a lens and faces on one surface say nothing of them.
fn pair(
    solid: &Solid,
    (fa, box_a): (usize, &Bbox3),
    (fb, neighbours): (usize, bool),
    tolerance: &Tolerance,
    met: &mut usize,
    rule: &mut Rule<'_>,
) -> Result<Option<Met>, Stopped> {
    let tol = tolerance.linear;
    let band = tolerance.band();
    // A flat face and a freeform one, or two freeform ones, proven apart
    // by their surfaces alone, before the outline of a freeform face is
    // asked for ([`flat_apart`], [`freeform_apart`]).
    let surface = |face: usize| solid.body.faces.get(face).map(|f| &f.surface);
    if let (Some(sa), Some(sb)) = (surface(fa), surface(fb))
        && (flat_apart(sa, sb, band.apart())
            || flat_apart(sb, sa, band.apart())
            || freeform_apart(sa, sb, band.apart()))
    {
        return Ok(None);
    }
    let covers = (solid.covers.as_slice(), solid.covers.as_slice());
    let Some(Pair {
        box_b,
        within,
        room,
        oa,
        ob,
    }) = to_meet((solid, fa, box_a), (solid, fb), covers, Outlines::Make, tol)
        .map_err(|_| Stopped::Untold)?
    else {
        return Ok(None);
    };
    *met = met.saturating_add(1);
    let two = Two {
        solid,
        faces: (fa, fb),
        outlines: (oa, ob),
        boxes: (box_a, box_b),
        tol,
    };
    let near = (solid.near.get(fa), solid.near.get(fb));
    // As the section meets a pair: by the march as it is first made in
    // every box, and only where that refuses in all of them by the march
    // that takes a branch up again.
    let once = |room: &Bbox3| meet_surfaces_once(&oa.surface, &ob.surface, room, tolerance);
    let again = |room: &Bbox3| meet_surfaces(&oa.surface, &ob.surface, room, tolerance);
    let meeting =
        match meet_once_then_again((box_a, box_b), near, (&within, room), tol, once, again) {
            Ok(SurfaceMeeting::None) => return Ok(None),
            Ok(SurfaceMeeting::Coincident { .. }) if neighbours => return Ok(None),
            Ok(SurfaceMeeting::Coincident { .. }) => return two.lying(rule.keep),
            Ok(SurfaceMeeting::Meets(meeting)) => meeting,
            Err(_) => return Err(Stopped::Untold),
        };
    let mut unsure = false;
    // A point where the surfaces only touch is one where they are within
    // the tolerance of each other: inside both faces, the body has no
    // thickness there; refused unless the boolean's rule reads it as a
    // wall of one shell that thins to nothing there (a point divides
    // nothing). Not asked of faces that border each other.
    let points: &[Vec3] = if neighbours { &[] } else { &meeting.points };
    for &p in points {
        let (Some(qa), Some(qb)) = (onto(oa.sheet(), p), onto(ob.sheet(), p)) else {
            unsure = true;
            continue;
        };
        match two.holds(qa, qb) {
            Some(true) => {
                // The section counts the two as touching within half the
                // tolerance, apart or through; between that and the
                // tolerance they are in the band of 2026-10-22.
                let touch = qa.distance(qb) <= band.same();
                if (!touch || rule.contacts().touch(p, fa, fb)) && (rule.keep)(p) {
                    return Ok(Some(two.met(p, SelfMeet::Touching)));
                }
            }
            Some(false) => {}
            None => unsure = true,
        }
    }
    if meeting.curves.is_empty() {
        return if unsure {
            Err(Stopped::Untold)
        } else {
            Ok(None)
        };
    }
    // Where the edges of either face meet the other's surface: between two
    // of those places a curve leaves neither face.
    let mut cuts: Vec<Cut> = Vec::new();
    let shared = overlap(box_a, box_b, band.apart()).unwrap_or(within);
    let named = [solid.name(fa), solid.name(fb)];
    let (ca, cb) = (solid.cover(fa, tol), solid.cover(fb, tol));
    let of_a = edge_cuts(
        solid, fa, ob, &shared, cb, &named, tolerance, None, &mut cuts,
    );
    let of_b = edge_cuts(
        solid, fb, oa, &shared, ca, &named, tolerance, None, &mut cuts,
    );
    // (Where they cannot all be found, the curves are asked at places
    // along them, and what those do not find is not told.)
    let all_cut = of_a.is_ok() && of_b.is_ok();
    if !all_cut {
        unsure = true;
    }
    let reach = box_a.diagonal().max(box_b.diagonal());
    for curve in &meeting.curves {
        if craft3d_geom::allowance::pass() {
            // (The look asks whether the bound was reached, and says so.)
            return Err(Stopped::Untold);
        }
        // Faces that border each other and touch along a curve (tangent
        // along the edge they share) do not cross there.
        if neighbours && curve.tangent {
            continue;
        }
        let (first, last) = curve.range;
        if !(first.is_finite() && last.is_finite() && last > first) {
            unsure = true;
            continue;
        }
        let mut places: Vec<f64> = vec![first, last];
        for cut in &cuts {
            if let Some((t, d)) = nearest(&curve.curve, (first, last), cut.point)
                && d <= tol
                && t > first
                && t < last
            {
                places.push(t);
            }
        }
        if !all_cut {
            places.extend(
                (1..BLIND).map(|k| first + (last - first) * f64::from(k) / f64::from(BLIND)),
            );
        }
        if places.len() > MOST_PLACES {
            return Err(Stopped::Capped);
        }
        places.sort_by(f64::total_cmp);
        places.dedup();
        for (&lo, &hi) in places.iter().zip(places.iter().skip(1)) {
            // Whether the stretch ends where its touch does, asked once.
            let mut free: Option<bool> = None;
            for k in [0.5, 0.25, 0.75] {
                let (p, tangent) = curve.curve.derivatives(lo + (hi - lo) * k);
                let inside = if neighbours { NEIGHBOUR_INSIDE } else { INSIDE };
                match two.holds_by(p, p, inside) {
                    Some(true) if neighbours => {
                        // Faces that border each other: a crossing alone.
                        if passage(oa.sheet(), ob.sheet(), p, tangent, reach, tol)
                            == Passage::Crossing
                            && (rule.keep)(p)
                        {
                            return Ok(Some(two.met(p, SelfMeet::CrossingNeighbour)));
                        }
                    }
                    Some(true) => {
                        // A curve geometry calls a touch is one; any other
                        // is read as the section reads it. A touch the
                        // section would build (one side of each other, or
                        // through each other by half the tolerance at
                        // most; a curve called tangent whose surfaces go
                        // through each other by more beside it is nearly
                        // touching to the section) is read by the
                        // boolean's rule where the stretch ends free.
                        let (meets, touch) = if curve.tangent {
                            let deep = matches!(
                                passage(oa.sheet(), ob.sheet(), p, tangent, reach, tol),
                                Passage::Lens(depth) if depth > band.same()
                            );
                            // Within half the tolerance of each other, as
                            // a point of touch.
                            let near = match (onto(oa.sheet(), p), onto(ob.sheet(), p)) {
                                (Some(qa), Some(qb)) => qa.distance(qb) <= band.same(),
                                _ => false,
                            };
                            (SelfMeet::Touching, near && !deep)
                        } else {
                            match passage(oa.sheet(), ob.sheet(), p, tangent, reach, tol) {
                                Passage::Crossing => (SelfMeet::Crossing, false),
                                Passage::Lens(depth) => (SelfMeet::Touching, depth <= band.same()),
                                Passage::Touch => (SelfMeet::Touching, true),
                            }
                        };
                        if touch {
                            let ends = match free {
                                Some(ends) => ends,
                                None => {
                                    let ends =
                                        two.free_end(&curve.curve, (lo, hi), rule, tolerance);
                                    free = Some(ends);
                                    ends
                                }
                            };
                            if ends && !rule.contacts().touch(p, fa, fb) {
                                // A wall of one shell that thins to
                                // nothing along the curve (2026-10-18).
                                continue;
                            }
                        }
                        if !(rule.keep)(p) {
                            continue;
                        }
                        return Ok(Some(two.met(p, meets)));
                    }
                    Some(false) => {}
                    None => unsure = true,
                }
            }
        }
    }
    if unsure {
        Err(Stopped::Untold)
    } else {
        Ok(None)
    }
}

#[cfg(test)]
pub(in crate::boolean) mod tests {
    use super::super::super::{BooleanOp, Operand, Vertices, boolean};
    use super::super::prepare;
    use super::*;
    use crate::primitives;
    use craft3d_geom::{Plane, Surface};
    use craft3d_math::Frame;

    thread_local! {
        /// In place of [`super::MOST_ASKED`] and [`super::MOST_MET`] on
        /// this thread, when set.
        pub(in crate::boolean) static AT_MOST_ASKED: std::cell::Cell<Option<usize>> =
            const { std::cell::Cell::new(None) };
        pub(in crate::boolean) static AT_MOST_MET: std::cell::Cell<Option<usize>> =
            const { std::cell::Cell::new(None) };
    }

    /// A block 40 x 30 x 20 less a ball of radius 6 about a point 3 over
    /// the middle of its top (a dimple whose lowest point is 17 over the
    /// bottom), with its bottom's plane put at the height `z`: the body a
    /// face operation would make by moving the bottom there, every edge
    /// and vertex of the bottom left where it was (the look reads the
    /// faces' surfaces and loops; that the loop lies in another plane only
    /// puts the outline's points beside it). The bottom's index.
    fn dimpled(z: f64) -> (Body, usize) {
        let centre = Frame::WORLD.at(Vec3::new(20.0, 15.0, 23.0)).unwrap();
        raised(&primitives::sphere(&centre, 6.0).unwrap(), z)
    }

    /// The same block less a pocket 10 x 10 from its top down to 12 over
    /// the bottom, its bottom's plane put at the height `z`.
    fn pocketed(z: f64) -> (Body, usize) {
        let corner = Frame::WORLD.at(Vec3::new(15.0, 10.0, 12.0)).unwrap();
        raised(&primitives::block(&corner, 10.0, 10.0, 10.0).unwrap(), z)
    }

    /// The block 40 x 30 x 20 less `tool`, its bottom's plane put at the
    /// height `z` (see [`dimpled`]). The bottom's index.
    fn raised(tool: &Body, z: f64) -> (Body, usize) {
        let tolerance = Tolerance::default();
        let block = primitives::block(&Frame::WORLD, 40.0, 30.0, 20.0).unwrap();
        let mut body = boolean(&block, tool, BooleanOp::Subtract, &tolerance)
            .unwrap()
            .body;
        let bottom = body
            .faces
            .iter()
            .position(|f| match &f.surface {
                Surface::Plane(p) => {
                    p.frame().origin().z.abs() < 1e-9 && p.frame().z().z.abs() > 0.5
                }
                _ => false,
            })
            .unwrap();
        // The block as high as the bottom was moved: its side faces'
        // lower edges and the bottom's vertices at the new height.
        for vertex in &mut body.vertices {
            if vertex.point.z.abs() < 1e-9 {
                vertex.point.z = z;
            }
        }
        for edge in &mut body.edges {
            if !matches!(edge.curve, craft3d_geom::Curve3::Line(_)) {
                continue;
            }
            let lift = |p: Vec3| {
                if p.z.abs() < 1e-9 {
                    Vec3::new(p.x, p.y, z)
                } else {
                    p
                }
            };
            let a = lift(edge.curve.eval(edge.range.0));
            let b = lift(edge.curve.eval(edge.range.1));
            let through = craft3d_geom::Line::through(a, b).unwrap();
            edge.range = (0.0, a.distance(b));
            edge.curve = craft3d_geom::Curve3::Line(through);
        }
        let at = match &body.faces[bottom].surface {
            Surface::Plane(p) => {
                let origin = p.frame().origin();
                p.frame().at(Vec3::new(origin.x, origin.y, z)).unwrap()
            }
            other => panic!("the bottom is flat, not a {}", other.kind()),
        };
        body.faces[bottom].surface = Surface::Plane(Plane::new(at));
        assert!(
            craft3d_topo::check(&body, &tolerance).is_empty(),
            "the body with its bottom at {z} is one the checker passes"
        );
        (body, bottom)
    }

    fn looked(body: &Body, changed: &[usize]) -> Result<Looked, Halt> {
        let tolerance = Tolerance::default();
        let mut vertices = Vertices::new(0.0, 0.0);
        let solid = prepare(body, Operand::A, &mut vertices, &tolerance, true).unwrap();
        look(
            &solid,
            &changed.iter().copied().collect(),
            &BTreeSet::new(),
            &|_| true,
            &tolerance,
        )
    }

    /// The bottom under the dimple, in it, and on it: clear by ten
    /// tolerances nothing is met; ten tolerances and a thousandth in, the
    /// two cross along a circle inside both. Within a tolerance of the
    /// lowest point the closed form gives a point of touch: within a
    /// quarter of the tolerance of it, under it or past it, the floor
    /// under the dimple is a wall of the one shell that thins to nothing
    /// in a point, which the boolean's rule keeps (2026-10-18; 2026-11-28
    /// for the look): nothing is met; three quarters of the tolerance and
    /// one past it, or three quarters under it, the two are further apart
    /// or deeper through each other than the half tolerance within which
    /// the section counts a touch (the band of 2026-10-22): touching, as
    /// at a tolerance and a half. The ball's face is the one met, and the
    /// place lies on the circle the closed form gives.
    #[test]
    fn a_plane_into_a_dimple_is_met_as_crossing_or_touching_and_under_it_as_nothing() {
        let tol = Tolerance::default().linear;
        for (depth, want) in [
            (-1.0, None),
            (-10.0 * tol, None),
            (-0.75 * tol, Some(SelfMeet::Touching)),
            (-0.25 * tol, None),
            (0.0, None),
            (0.25 * tol, None),
            (0.75 * tol, Some(SelfMeet::Touching)),
            (tol, Some(SelfMeet::Touching)),
            (1.5 * tol, Some(SelfMeet::Touching)),
            (10.0 * tol, Some(SelfMeet::Crossing)),
            (1e-3, Some(SelfMeet::Crossing)),
            (1.0, Some(SelfMeet::Crossing)),
        ] {
            let (body, bottom) = dimpled(17.0 + depth);
            let found = looked(&body, &[bottom]).unwrap();
            assert_eq!(found.untold, 0, "{depth:e} in");
            assert_eq!(found.met.map(|m| m.meets), want, "{depth:e} in");
            let Some(met) = found.met else {
                continue;
            };
            assert_eq!(met.faces.0, bottom);
            assert!(
                matches!(body.faces[met.faces.1].surface, Surface::Sphere(_)),
                "{depth:e} in: the face met is the ball's"
            );
            // On the plane, and on the circle it cuts the ball in (a
            // touch: on it or at the point within it).
            let radius = (36.0 - (6.0 - depth) * (6.0 - depth)).max(0.0).sqrt();
            let (dx, dy) = (met.at.x - 20.0, met.at.y - 15.0);
            let off = (dx * dx + dy * dy).sqrt();
            assert!((met.at.z - 17.0 - depth).abs() <= 2.0 * tol, "{depth:e} in");
            if met.meets == SelfMeet::Crossing {
                assert!(
                    (off - radius).abs() <= 2.0 * tol + 1e-3 * radius,
                    "{depth:e} in: {off} from the axis for {radius}"
                );
            } else {
                assert!(off <= radius + 2.0 * tol, "{depth:e} in: {off} off");
            }
        }
    }

    /// Faces on one surface. The bottom put at the height of a pocket's
    /// floor lies in the floor's plane, the floor inside it: lying, met
    /// with the floor's face. A unit under the floor nothing is met; a
    /// unit over it the bottom's plane cuts the pocket's walls, which it
    /// does not border: crossing.
    #[test]
    fn a_plane_put_in_the_plane_of_a_pocket_floor_lies_in_it() {
        let flat_at = |body: &Body, face: usize, z: f64| match &body.faces[face].surface {
            Surface::Plane(p) => {
                p.frame().z().z.abs() > 0.5 && (p.frame().origin().z - z).abs() < 1e-9
            }
            _ => false,
        };
        let (body, bottom) = pocketed(12.0);
        let found = looked(&body, &[bottom]).unwrap();
        let met = found.met.unwrap();
        assert_eq!(met.meets, SelfMeet::Lying);
        assert_eq!(met.faces.0, bottom);
        // The floor: the other flat face at 12.
        assert!(met.faces.1 != bottom && flat_at(&body, met.faces.1, 12.0));
        assert!((met.at.z - 12.0).abs() < 1e-9, "{:?}", met.at);

        let (body, bottom) = pocketed(11.0);
        let found = looked(&body, &[bottom]).unwrap();
        assert_eq!((found.met, found.untold), (None, 0));

        let (body, bottom) = pocketed(13.0);
        let met = looked(&body, &[bottom]).unwrap().met.unwrap();
        assert_eq!(met.meets, SelfMeet::Crossing);
        // A wall of the pocket: a flat face that stands.
        assert!(
            matches!(&body.faces[met.faces.1].surface, Surface::Plane(p) if p.frame().z().z.abs() < 0.5)
        );
    }

    /// Before a body is made ready: whether anything lies near a face
    /// that changed. The bottom a unit under the dimple has nothing near
    /// it but its neighbours; in the dimple, the ball's face; and a face
    /// the body does not have, nothing.
    #[test]
    fn a_changed_face_with_only_its_neighbours_near_asks_nothing() {
        let tol = Tolerance::default().linear;
        let (body, bottom) = dimpled(16.0);
        assert!(!any_near(&body, &[bottom].into_iter().collect(), tol));
        assert!(!any_near(&body, &BTreeSet::new(), tol));
        assert!(!any_near(&body, &[usize::MAX].into_iter().collect(), tol));
        let (body, bottom) = dimpled(17.5);
        assert!(any_near(&body, &[bottom].into_iter().collect(), tol));
        // Every face of it against every other: the ball's face and the
        // bottom are the pair.
        let all: BTreeSet<usize> = (0..body.faces.len()).collect();
        assert!(any_near(&body, &all, tol));
    }

    /// Asked from the ball's face, the same pair is met; asked of a face
    /// that borders the bottom alone, nothing: faces that share a vertex
    /// are not asked.
    #[test]
    fn the_pair_is_met_from_either_face_and_neighbours_are_not_asked() {
        let (body, bottom) = dimpled(17.5);
        let ball = body
            .faces
            .iter()
            .position(|f| matches!(f.surface, Surface::Sphere(_)))
            .unwrap();
        let from_ball = looked(&body, &[ball]).unwrap().met.unwrap();
        assert_eq!(from_ball.faces, (ball, bottom));
        assert_eq!(from_ball.meets, SelfMeet::Crossing);
        let both = looked(&body, &[bottom, ball]).unwrap();
        assert_eq!(both.pairs, 1, "the pair is asked once");
        // A side of the block: it borders the bottom and the top, and its
        // box meets the ball's face's box nowhere near.
        let side = body
            .faces
            .iter()
            .position(|f| match &f.surface {
                Surface::Plane(p) => p.frame().z().x.abs() > 0.5,
                _ => false,
            })
            .unwrap();
        let found = looked(&body, &[side]).unwrap();
        assert_eq!((found.met, found.pairs, found.untold), (None, 0, 0));
    }

    /// At its caps the look says so, and passes nothing: with no pair
    /// allowed it stops at the first whose boxes meet, crossing or not.
    #[test]
    fn a_look_at_its_cap_stops_and_says_so() {
        let (body, bottom) = dimpled(17.5);
        AT_MOST_ASKED.with(|m| m.set(Some(0)));
        let asked = looked(&body, &[bottom]);
        AT_MOST_ASKED.with(|m| m.set(None));
        assert_eq!(asked, Err(Halt::Capped));
        // Clear of the dimple, its pair is not met (the hulls prove the
        // two apart), so a cap on the pairs met is not reached.
        let (clear, bottom) = dimpled(16.0);
        AT_MOST_MET.with(|m| m.set(Some(0)));
        let met = looked(&clear, &[bottom]);
        let crossing = {
            let (body, bottom) = dimpled(17.5);
            looked(&body, &[bottom])
        };
        AT_MOST_MET.with(|m| m.set(None));
        assert_eq!(met.map(|l| (l.met, l.pairs)), Ok((None, 0)));
        // The crossing is found before the cap is asked about.
        assert!(crossing.is_ok_and(|l| l.met.is_some()));
    }

    /// Under the operation's work bound, spent: the look stops and says
    /// that, not that nothing meets.
    #[test]
    fn a_look_under_a_spent_bound_says_spent() {
        let (body, bottom) = dimpled(17.5);
        let found = craft3d_geom::allowance::within(0, || looked(&body, &[bottom]));
        assert_eq!(found, Err(Halt::Spent));
    }

    /// A cubic sheet over the square from the origin to (4, 4) that dips
    /// from the height 1 at its borders towards `low` in the middle (its
    /// inner control points lie at `low`: the surface stays above it).
    fn dip(low: f64) -> Surface {
        dip_lifted(low, 0.0)
    }

    /// [`dip`], all of it `lift` higher.
    fn dip_lifted(low: f64, lift: f64) -> Surface {
        let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        let mut ctrl = Vec::new();
        for i in 0..4_u32 {
            for j in 0..4_u32 {
                let inner = (1..3).contains(&i) && (1..3).contains(&j);
                let z = lift + if inner { low } else { 1.0 };
                ctrl.push(Vec3::new(
                    4.0 * f64::from(i) / 3.0,
                    4.0 * f64::from(j) / 3.0,
                    z,
                ));
            }
        }
        Surface::Nurbs(
            craft3d_geom::NurbsSurface::new(3, 3, knots.clone(), knots, 4, 4, ctrl, vec![1.0; 16])
                .unwrap(),
        )
    }

    /// A plane under a dipping sheet is proven apart from it where it is:
    /// the sheet's lowest point is at 1 - 9/16 of its dip (the middle of a
    /// bicubic patch weighs its four inner control points 9/16 together),
    /// well above its lowest control points. Under that by a fifth it is
    /// proven, though the net of the whole sheet reaches far below the
    /// plane; within the margin of it, through it, and for surfaces
    /// that are not a plane and a freeform one, nothing is proven.
    #[test]
    fn a_plane_is_proven_clear_of_a_sheet_it_lies_under_and_of_nothing_else() {
        let sheet = dip(-1.0);
        // 1 - (9/16) 2 = -0.125.
        let lowest = sheet.eval(0.5, 0.5).z;
        assert!((lowest + 0.125).abs() < 1e-12, "{lowest}");
        let plane =
            |z: f64| Surface::Plane(Plane::new(Frame::WORLD.at(Vec3::new(0.0, 0.0, z)).unwrap()));
        let margin = 2e-6;
        assert!(flat_apart(&plane(-2.0), &sheet, margin));
        assert!(flat_apart(&plane(2.0), &sheet, margin));
        // Between the lowest control points and the surface.
        assert!(flat_apart(&plane(lowest - 0.2), &sheet, margin));
        assert!(!flat_apart(&plane(lowest - 1e-6), &sheet, margin));
        assert!(!flat_apart(&plane(lowest + 0.01), &sheet, margin));
        assert!(!flat_apart(&plane(0.5), &sheet, margin));
        // Not a plane and a freeform surface, either way round.
        assert!(!flat_apart(&sheet, &plane(-2.0), margin));
        assert!(!flat_apart(&plane(-2.0), &plane(2.0), margin));
        assert!(!flat_apart(&sheet, &dip(5.0), margin));
        // Numbers that are none prove nothing.
        assert!(!flat_apart(&plane(-2.0), &sheet, f64::NAN));
    }

    /// Two dipping sheets, the one the other moved straight down: 1.5
    /// down, the nets of the two whole sheets overlap (the upper one's
    /// reaches down to -1, the lower sheet's borders stand at -0.5) and
    /// the sheets are proven apart once the upper is cut small enough for
    /// its nets to follow it; a millionth down, and where one sheet's
    /// borders lie in the other, nothing is proven, nor of surfaces that
    /// are not both freeform.
    #[test]
    fn two_sheets_are_proven_apart_where_their_pieces_part_and_not_where_they_meet() {
        let margin = 2e-6;
        let upper = dip(-1.0);
        assert!(freeform_apart(&upper, &dip_lifted(-1.0, -1.5), margin));
        assert!(freeform_apart(&dip_lifted(-1.0, -1.5), &upper, margin));
        assert!(freeform_apart(&upper, &dip_lifted(-1.0, -5.0), margin));
        assert!(!freeform_apart(&upper, &dip_lifted(-1.0, -1e-6), margin));
        assert!(!freeform_apart(&upper, &upper, margin));
        // A flat sheet at the height of the other's borders.
        assert!(!freeform_apart(&upper, &dip(1.0), margin));
        let plane = Surface::Plane(Plane::new(
            Frame::WORLD.at(Vec3::new(0.0, 0.0, -9.0)).unwrap(),
        ));
        assert!(!freeform_apart(&upper, &plane, margin));
        assert!(!freeform_apart(&upper, &dip_lifted(-1.0, -5.0), f64::NAN));
    }

    /// Hostile input: a face that is not one of the body's, and no face
    /// at all, are looked at without a word.
    #[test]
    fn faces_the_body_does_not_have_are_passed_over() {
        let (body, _) = dimpled(17.5);
        assert_eq!(looked(&body, &[]).unwrap().met, None);
        assert_eq!(looked(&body, &[usize::MAX, 4096]).unwrap().met, None);
        let tolerance = Tolerance::default();
        assert!(bordering(&body, &BTreeSet::from([usize::MAX, 4096]), &tolerance).is_empty());
    }

    /// A block with a hole through it: its top meets the hole's wall in
    /// the one circle they border each other along, and each side in the
    /// line they border each other along within the box the two share, so
    /// [`border_only`] proves every pair of them and none is asked; nor of
    /// the wall, whose neighbours are the top and the bottom. The dimpled
    /// block's top and its dimple (a ball's face) meet in a circle too.
    #[test]
    fn neighbours_that_meet_only_where_they_border_are_not_asked() {
        let tolerance = Tolerance::default();
        let block = primitives::block(&Frame::WORLD, 40.0, 30.0, 20.0).unwrap();
        let axis = Frame::WORLD.at(Vec3::new(20.0, 15.0, -5.0)).unwrap();
        let rod = primitives::cylinder(&axis, 4.0, 30.0).unwrap();
        let holed = boolean(&block, &rod, BooleanOp::Subtract, &tolerance)
            .unwrap()
            .body;
        let flat_at = |body: &Body, z: f64| {
            body.faces
                .iter()
                .position(|f| {
                    matches!(&f.surface, Surface::Plane(p)
                        if (p.frame().origin().z - z).abs() < 1e-9 && p.frame().z().z.abs() > 0.5)
                })
                .unwrap()
        };
        let top = flat_at(&holed, 20.0);
        assert!(bordering(&holed, &BTreeSet::from([top]), &tolerance).is_empty());
        let wall = holed
            .faces
            .iter()
            .position(|f| matches!(f.surface, Surface::Cylinder(_)))
            .unwrap();
        assert!(bordering(&holed, &BTreeSet::from([wall]), &tolerance).is_empty());
        let every: BTreeSet<usize> = (0..holed.faces.len()).collect();
        assert!(bordering(&holed, &every, &tolerance).is_empty());
        let (dimple, _) = dimpled(0.0);
        let top = flat_at(&dimple, 20.0);
        assert!(bordering(&dimple, &BTreeSet::from([top]), &tolerance).is_empty());
        // A rod with a cone on its top, about one axis: the two walls meet
        // in the one circle they border each other along (`coaxial`).
        let rod = primitives::cylinder(&Frame::WORLD, 5.0, 10.0).unwrap();
        let at = Frame::WORLD.at(Vec3::new(0.0, 0.0, 10.0)).unwrap();
        let tip = primitives::cone(&at, 5.0, 6.0).unwrap();
        let pencil = boolean(&rod, &tip, BooleanOp::Union, &tolerance)
            .unwrap()
            .body;
        let walls: BTreeSet<usize> = (0..pencil.faces.len())
            .filter(|&f| {
                matches!(
                    pencil.faces[f].surface,
                    Surface::Cylinder(_) | Surface::Cone(_)
                )
            })
            .collect();
        assert_eq!(walls.len(), 2, "the two walls");
        assert!(bordering(&pencil, &walls, &tolerance).is_empty());
    }
}
