//! Preparing the operands and finding where their faces meet: the curves
//! in which two surfaces meet, cut down to the stretches that are within
//! both faces.

use super::coincide::{
    Coincidence, NEARLY_ON, PARTLY, coincide, coincide_within, held_answer, held_to_faces,
};
use super::cover::{Cover, Face as CoverFace, clear_of_surface, may_come_within};
use super::facetree::FaceTree;
use super::freeform::is_freeform;
use super::hits::{curve_hits, signed_distance};
use super::outline::{
    Hull, Outline, Seg, Sheet, Side, hull_of, locate, nearest, onto, outward_normal, piece_box,
    surface_distance,
};
use super::{
    AMBIGUOUS, LOST, Meeting, NEAR, NEARLY_COINCIDENT, NEARLY_TOUCHING, Operand, Reason, Stop,
    Vertices, face_id, geometry,
};
use crate::{KernelError, MAX_REPORTED};
use craft3d_geom::certify::{
    CurveBound, NotProven, Within, curve_on_surface, curves_within, pieces_apart,
};
use craft3d_geom::intersect::CurveIntersection;
use craft3d_geom::intersect::{
    MeetingCurve, SurfaceMeeting, is_flat_spline, meet_surfaces, meet_surfaces_once,
    refused_by_the_net,
};
use craft3d_geom::swept::{same_surface, swept};
use craft3d_geom::{Curve3, GeomError, Surface};
use craft3d_math::segment::segment_gap;
use craft3d_math::{Band, Bbox3, Tolerance, Vec3};
use craft3d_topo::{Body, EdgeId, FaceId, VertexId};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::OnceLock;

mod itself;
pub use itself::SelfMeet;
pub(crate) use itself::{Halt, any_near, bordering, look};

/// The outline of a face, made the first time it is asked for. Making
/// the outline of a freeform face indexes its surface (a tree of up to
/// 2^15 pieces, tens of megabytes), and of a body with thousands of faces
/// most are nowhere near the other operand: their boxes and hulls, which
/// need no outline, say so. An outline is a function of the face alone,
/// so when it is made does not change it.
///
/// **Made ahead, charged in its place** (2026-12-14). The section makes
/// the outlines of the pairs a little ahead of it for its helpers
/// ([`Ahead::reached`]). What making one asks of the operation's count
/// and ledger, and of its budget of held trees, is written down then
/// (`craft3d_geom::allowance::journaled`) and asked where the section
/// first asks for the outline itself ([`Lazy::get`]), as making it there
/// would have asked: so what the operation is charged, in what order, and
/// whether it is refused there, are what they are without helpers, and an
/// outline made ahead of a place the section never reaches (it stopped
/// first) is not charged at all. Until then it was charged when made: a
/// boolean refused before its end was charged the outlines of as many
/// pairs past its stop as the pool had threads free for helpers, and at a
/// bound between the two was refused in other words with the pool held
/// (the nineteenth review's dome). Where what it wrote down would not fit
/// under the bound in force there, or would not hold within the budget of
/// held trees, the section makes the outline again in its place, as it
/// would have.
pub(super) struct Lazy {
    surface: Surface,
    reversed: bool,
    loops: Vec<Vec<Seg>>,
    margin: f64,
    /// The outline as the section has it, from where it first asked:
    /// made there, or `None` for the one made ahead, charged there.
    made: OnceLock<Option<Result<Outline, Reason>>>,
    /// The outline made ahead of the section, for its helpers, with what
    /// making it asked, for the section to put in its ledger where it
    /// first asks ([`Lazy::ahead`]).
    ahead: OnceLock<MadeAhead>,
}

/// An outline made ahead of the section ([`Lazy::ahead`]).
type MadeAhead = (
    Result<Outline, Reason>,
    std::sync::Mutex<Option<craft3d_geom::allowance::Journal>>,
);

impl Lazy {
    fn new_outline(&self) -> Result<Outline, Reason> {
        Outline::new(
            self.surface.clone(),
            self.reversed,
            self.loops.clone(),
            self.margin,
        )
    }

    /// The outline, as the section asks for it: made here the first time,
    /// or, where it was made ahead, that one, with what making it asked put
    /// in the operation's ledger and budget of held trees here.
    fn get(&self) -> Result<&Outline, Reason> {
        let taken = self.made.get_or_init(|| {
            let journal = self.ahead.get().and_then(|(_, journal)| {
                journal
                    .lock()
                    .unwrap_or_else(std::sync::PoisonError::into_inner)
                    .take()
            });
            match journal {
                Some(journal)
                    if journal.fits() && super::freeform::would_hold(journal.events()) =>
                {
                    journal.charge(|kind, id, size| {
                        // Holds: `would_hold` said so.
                        let _ = super::freeform::held_again(kind, id, size);
                    });
                    None
                }
                _ => Some(self.new_outline()),
            }
        });
        let made = taken
            .as_ref()
            .or_else(|| self.ahead.get().map(|(made, _)| made));
        made.ok_or(LOST)?.as_ref().map_err(|reason| *reason)
    }

    /// The outline made ahead of the section, for its helpers
    /// ([`Ahead::reached`]): what the section has, or made now with what
    /// making it asks written down, not charged (`Lazy::get` charges it).
    #[cfg_attr(target_arch = "wasm32", allow(dead_code))]
    fn ahead(&self) -> Result<&Outline, Reason> {
        if self.made.get().is_some() {
            return self.get();
        }
        self.ahead
            .get_or_init(|| {
                let (made, journal) = craft3d_geom::allowance::journaled(|| self.new_outline());
                (made, std::sync::Mutex::new(Some(journal)))
            })
            .0
            .as_ref()
            .map_err(|reason| *reason)
    }

    /// The outline if it has been made (by the section, or ahead of it),
    /// without making it: for the helpers.
    fn made(&self) -> Option<&Outline> {
        let made = self
            .made
            .get()
            .and_then(Option::as_ref)
            .or_else(|| self.ahead.get().map(|(made, _)| made));
        made?.as_ref().ok()
    }

    /// Whether the outline was made, by the section or ahead of it.
    #[cfg_attr(target_arch = "wasm32", allow(dead_code))]
    fn tried(&self) -> bool {
        self.made.get().is_some() || self.ahead.get().is_some()
    }

    /// The outline if the section has asked for it ([`Lazy::get`]),
    /// without making it: what the section has without helpers.
    fn taken(&self) -> Option<&Outline> {
        let made = self
            .made
            .get()?
            .as_ref()
            .or_else(|| self.ahead.get().map(|(made, _)| made));
        made?.as_ref().ok()
    }
}

/// Per face of a solid, the boxes that cover it, made as they are asked
/// for ([`Solid::cover`]).
type Covers = Vec<CoverCell>;

/// One face's cover, made the first time it is asked for.
type CoverCell = OnceLock<Option<Cover>>;

/// One operand, prepared.
pub(super) struct Solid<'a> {
    pub operand: Operand,
    pub body: &'a Body,
    /// Per face: its outline, made when needed ([`Solid::outline`]).
    outlines: Vec<Lazy>,
    pub boxes: Vec<Bbox3>,
    /// Per face: the box of [`Hull::near_bbox`], each edge held by the
    /// part of its curve it is: for a pair whose surfaces cannot be met
    /// in the box of `boxes` (`meet_in`).
    pub near: Vec<Bbox3>,
    pub hulls: Vec<Hull>,
    /// The merged vertex of each of the body's vertices.
    pub vertices: Vec<usize>,
    /// The tree of `boxes`, made the first time it is asked for.
    tree: OnceLock<FaceTree>,
    /// Per face: its edges, each once and ascending, and the tree of their
    /// boxes ([`piece_box`]), made the first time they are asked for.
    edge_trees: Vec<OnceLock<(Vec<EdgeId>, FaceTree)>>,
    /// Per face: the boxes that cover it ([`Cover`]), made as they are
    /// asked for; `None` for a face its box stands for.
    covers: Covers,
}

impl Solid<'_> {
    pub fn name(&self, face: usize) -> (Operand, FaceId) {
        (self.operand, face_id(face))
    }

    /// How many faces the solid has.
    pub fn faces(&self) -> usize {
        self.outlines.len()
    }

    /// The outline of a face, or why it has none (with the face named).
    pub fn outline(&self, face: usize) -> Result<&Outline, Stop> {
        self.outlines
            .get(face)
            .ok_or(Stop::of(LOST))?
            .get()
            .map_err(|reason| Stop::of(reason).at(&[self.name(face)]))
    }

    /// The outline of a face if it has been made (by the section, or
    /// ahead of it), without making it: for the helpers.
    fn outline_made(&self, face: usize) -> Option<&Outline> {
        self.outlines.get(face)?.made()
    }

    /// The outline of a face if the section has asked for it, without
    /// making it.
    fn outline_taken(&self, face: usize) -> Option<&Outline> {
        self.outlines.get(face)?.taken()
    }

    /// Whether the outline of a face was made, by the section or ahead of
    /// it.
    #[cfg_attr(target_arch = "wasm32", allow(dead_code))]
    fn outline_tried(&self, face: usize) -> bool {
        self.outlines.get(face).is_some_and(Lazy::tried)
    }

    /// The outline of a face made ahead of the section, for its helpers
    /// ([`Ahead::reached`]): charged where the section first asks for it
    /// ([`Lazy`]), not now.
    #[cfg_attr(target_arch = "wasm32", allow(dead_code))]
    fn outline_ahead(&self, face: usize) -> Result<&Outline, Stop> {
        self.outlines
            .get(face)
            .ok_or(Stop::of(LOST))?
            .ahead()
            .map_err(|reason| Stop::of(reason).at(&[self.name(face)]))
    }

    /// The edges around a face, ascending and each once.
    pub fn edges_of(&self, face: usize) -> Vec<EdgeId> {
        craft3d_topo::face_edges(self.body, face_id(face))
    }

    pub fn ends(&self, edge: EdgeId) -> Option<(usize, usize)> {
        let e = self.body.edge(edge)?;
        Some((
            *self.vertices.get(e.start.0 as usize)?,
            *self.vertices.get(e.end.0 as usize)?,
        ))
    }

    /// The faces whose boxes may pass `test`, ascending: all that pass it
    /// and some that do not, for the caller to test as it would test every
    /// face. `test` must pass for a box whenever it passes for a box inside
    /// it ([`FaceTree`]).
    pub fn candidates(&self, test: impl Fn(&Bbox3) -> bool) -> Vec<usize> {
        self.tree
            .get_or_init(|| FaceTree::new(&self.boxes))
            .candidates(test)
    }

    /// The edges around a face whose boxes pass `test` (and those whose
    /// boxes are not finite), each once and ascending. `test` must pass for
    /// a box whenever it passes for a box inside it.
    pub fn edges_near(&self, face: usize, test: impl Fn(&Bbox3) -> bool) -> Vec<EdgeId> {
        let Some(cell) = self.edge_trees.get(face) else {
            return Vec::new();
        };
        let (edges, tree) = cell.get_or_init(|| {
            let edges = self.edges_of(face);
            let boxes: Vec<Bbox3> = edges.iter().map(|&e| self.edge_box(e)).collect();
            let tree = FaceTree::new(&boxes);
            (edges, tree)
        });
        tree.candidates(test)
            .into_iter()
            .filter_map(|i| edges.get(i).copied())
            .collect()
    }

    /// The boxes that cover a face at the linear tolerance `tol`, or
    /// `None` when its box stands for it ([`Cover`]).
    pub fn cover(&self, face: usize, tol: f64) -> Option<(&Cover, CoverFace<'_>)> {
        #[cfg(test)]
        if tests::NO_COVERS.with(std::cell::Cell::get) {
            return None;
        }
        self.cover_in(&self.covers, face, self.outline(face).ok(), tol)
    }

    /// [`Solid::cover`] from `covers`: the solid's own, or a set of the
    /// solid's faces kept apart from them (the pairs met ahead,
    /// [`Ahead`]). A cover's answers depend on what it was asked before
    /// (`Cover::front`, its cap on nodes), so the section's own covers are
    /// asked only by the section. `outline` is the face's, as its asker
    /// has it (a helper asks for none: it takes only outlines made).
    fn cover_in<'c>(
        &'c self,
        covers: &'c [CoverCell],
        face: usize,
        outline: Option<&'c Outline>,
        tol: f64,
    ) -> Option<(&'c Cover, CoverFace<'c>)> {
        #[cfg(test)]
        if tests::NO_COVERS.with(std::cell::Cell::get) {
            return None;
        }
        let of = CoverFace {
            surface: &self.body.faces.get(face)?.surface,
            bbox: self.boxes.get(face)?,
            outline,
            tol,
        };
        let cover = covers.get(face)?.get_or_init(|| Cover::new(of)).as_ref()?;
        Some((cover, of))
    }

    /// Per face, what its cover was asked ([`Cover::history`]).
    #[cfg(test)]
    pub(super) fn cover_history(&self) -> Vec<Option<(usize, usize)>> {
        self.covers
            .iter()
            .map(|cell| cell.get().and_then(Option::as_ref).map(Cover::history))
            .collect()
    }

    /// A set of covers of the solid's faces, none made yet.
    fn fresh_covers(&self) -> Covers {
        (0..self.outlines.len()).map(|_| OnceLock::new()).collect()
    }

    /// False only when `p` is proven further than four times the tolerance
    /// `tol` from face `face` by its cover: then it is outside the face
    /// (`Side::Out`, and not within the tolerance of its boundary), and
    /// the face's outline need not be asked.
    pub fn may_hold(&self, face: usize, p: Vec3, tol: f64) -> bool {
        self.cover(face, tol)
            .is_none_or(|(cover, of)| cover.holds(of, p, Band::of(tol).joined()))
    }

    /// A box around an edge; empty for an edge the body does not have.
    pub fn edge_box(&self, id: EdgeId) -> Bbox3 {
        let Some(edge) = self.body.edge(id) else {
            return Bbox3::EMPTY;
        };
        match (self.body.vertex(edge.start), self.body.vertex(edge.end)) {
            (Some(a), Some(b)) => piece_box(&edge.curve, edge.range, a.point, b.point),
            _ => Bbox3::EMPTY,
        }
    }

    /// A box around the whole body.
    pub fn bbox(&self) -> Bbox3 {
        if let Ok(b) = self.body.bbox() {
            return b;
        }
        let mut all = Bbox3::EMPTY;
        for (lo, hi) in self.boxes.iter().filter_map(Bbox3::corners) {
            all.add(lo);
            all.add(hi);
        }
        all
    }
}

/// A stretch of an intersection curve within both faces.
pub(super) struct Stretch {
    pub curve: craft3d_geom::Curve3,
    pub range: (f64, f64),
    pub start: usize,
    pub end: usize,
    pub fa: usize,
    pub fb: usize,
    /// Strictly inside the face, rather than along its boundary.
    pub inside_a: bool,
    pub inside_b: bool,
    /// The surfaces cross along it, rather than touch without crossing.
    pub crossing: bool,
}

#[derive(Default)]
pub(super) struct Sections {
    pub stretches: Vec<Stretch>,
    /// Per face of A: the faces of B on the same surface, and whether the
    /// surfaces' normals agree. And the other way round.
    pub coincident_a: BTreeMap<usize, Vec<(usize, bool)>>,
    pub coincident_b: BTreeMap<usize, Vec<(usize, bool)>>,
    /// Points where two faces' surfaces only touch (a ball on a plane):
    /// they divide nothing, but are where the bodies meet.
    pub touches: Vec<Vec3>,
    /// Points where an edge of one face meets the surface of the other
    /// of a pair whose surfaces meet in a curve: where the bodies meet,
    /// also where no stretch of the curve is left between two of them (a
    /// circular edge of one body that touches the other's face in a point
    /// from outside it).
    pub edge_meets: Vec<Vec3>,
    /// Per edge: the vertices to split it at.
    pub splits_a: BTreeMap<EdgeId, BTreeSet<usize>>,
    pub splits_b: BTreeMap<EdgeId, BTreeSet<usize>>,
    /// The pairs of faces (of A, of B), in the order met, a curve of which
    /// runs through a place where an edge meets the other face's surface,
    /// and more than the tolerance from the end of the edge the place was
    /// taken to: the curve has no cut there (`clip`). Where an imprint is
    /// then left open at one of the two faces, the boolean is refused as
    /// two points closer together than the tolerance can tell apart,
    /// naming the pair, not as a lost imprint (`super::near_places`).
    pub near: Vec<(usize, usize)>,
    /// Every pair of faces (of A, of B) whose surfaces were met, in the
    /// order met: every pair the section did not prove further apart than
    /// twice the tolerance (`to_meet`). Where else the operands can come
    /// that near is read from it (`near`).
    pub met: Vec<(usize, usize)>,
    /// The pairs of faces (of A, of B) the section did not meet whose
    /// hulls prove them apart by twice the tolerance but not by that and
    /// the merging distance more ([`beside`]): an entity of the result may
    /// lie that far off the face it is a piece of, so `near` reads these
    /// too.
    pub beside: Vec<(usize, usize)>,
}

/// Which faces of each operand a boolean of two solids keeps, by where
/// they lie (the table of `classify::solids`): a face of A where it is
/// outside B (union, difference) or inside it (intersection), a face of B
/// where it is outside A (union) or inside it (difference, intersection).
/// The section reads it, through [`super::corner::keeps_both`], in two
/// places: a spline edge's touch inside the face it touches
/// ([`super::corner::kept_both`]), and a stretch along which two faces only
/// touch, inside both by its samples with an end clear outside one of
/// them ([`clip`]). Without it (a sheet among the operands, contact's
/// evidence) such a touch stands, and such a stretch is judged as before.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Kept {
    /// A's faces are kept where they are outside B.
    pub a_outside: bool,
    /// B's faces are kept where they are outside A.
    pub b_outside: bool,
}

impl Kept {
    pub fn of(op: super::BooleanOp) -> Kept {
        use super::BooleanOp::{Intersect, Subtract, Union};
        match op {
            Union => Kept {
                a_outside: true,
                b_outside: true,
            },
            Subtract => Kept {
                a_outside: true,
                b_outside: false,
            },
            Intersect => Kept {
                a_outside: false,
                b_outside: false,
            },
        }
    }

    /// Whether `operand`'s faces are kept where they are outside the other.
    pub fn outside(self, operand: Operand) -> bool {
        match operand {
            Operand::A => self.a_outside,
            Operand::B => self.b_outside,
        }
    }
}

/// The outline of face `index` of `body`, as [`prepare`] makes it.
pub(super) fn face_outline(body: &Body, index: usize, tol: f64) -> Result<Outline, Stop> {
    let face = body.faces.get(index).ok_or(Stop::of(LOST))?;
    let mut loops = Vec::with_capacity(face.loops.len());
    for loop_ in face.loops.iter().filter_map(|&l| body.loop_(l)) {
        let mut segs = Vec::with_capacity(loop_.coedges.len());
        for coedge in &loop_.coedges {
            let edge = body.edge(coedge.edge).ok_or(Stop::of(LOST))?;
            let (Some(a), Some(b)) = (body.vertex(edge.start), body.vertex(edge.end)) else {
                return Err(Stop::of(LOST));
            };
            segs.push(Seg {
                curve: edge.curve.clone(),
                range: edge.range,
                a: a.point,
                b: b.point,
                reversed: coedge.reversed,
            });
        }
        loops.push(segs);
    }
    Outline::new(
        face.surface.clone(),
        face.reversed,
        loops,
        Band::of(tol).joined(),
    )
    .map_err(Stop::of)
}

pub(super) fn prepare<'a>(
    body: &'a Body,
    operand: Operand,
    vertices: &mut Vertices,
    tolerance: &Tolerance,
    trusted: bool,
) -> Result<Solid<'a>, Stop> {
    let mut defects = if trusted {
        Vec::new()
    } else {
        super::checked(body, tolerance)
    };
    if !defects.is_empty() {
        defects.truncate(MAX_REPORTED);
        return Err(Stop::Error(KernelError::InvalidBody {
            operation: match operand {
                Operand::A => super::FIRST_OPERAND,
                Operand::B => "the second operand of a boolean",
            },
            defects,
        }));
    }
    let tol = tolerance.linear;
    let mut merged = Vec::with_capacity(body.vertices.len());
    for (index, vertex) in body.vertices.iter().enumerate() {
        let at = vertices.find_or_add(vertex.point)?;
        let meeting = vertices.meetings.get_mut(at).ok_or(Stop::of(LOST))?;
        if meeting.kept.is_none() {
            meeting.kept = Some((operand, VertexId(u32::try_from(index).unwrap_or(u32::MAX))));
        }
        meeting.operands |= match operand {
            Operand::A => 1,
            Operand::B => 2,
        };
        merged.push(at);
    }
    let mut outlines = Vec::with_capacity(body.faces.len());
    let mut boxes = Vec::with_capacity(body.faces.len());
    let mut near = Vec::with_capacity(body.faces.len());
    let mut hulls = Vec::with_capacity(body.faces.len());
    for (index, face) in body.faces.iter().enumerate() {
        let named = [(operand, face_id(index))];
        let mut loops = Vec::with_capacity(face.loops.len());
        for loop_ in face.loops.iter().filter_map(|&l| body.loop_(l)) {
            let mut segs = Vec::with_capacity(loop_.coedges.len());
            for coedge in &loop_.coedges {
                let edge = body.edge(coedge.edge).ok_or(Stop::of(LOST))?;
                let (Some(a), Some(b)) = (body.vertex(edge.start), body.vertex(edge.end)) else {
                    return Err(Stop::of(LOST));
                };
                segs.push(Seg {
                    curve: edge.curve.clone(),
                    range: edge.range,
                    a: a.point,
                    b: b.point,
                    reversed: coedge.reversed,
                });
            }
            loops.push(segs);
        }
        let lazy = Lazy {
            surface: face.surface.clone(),
            reversed: face.reversed,
            loops,
            margin: Band::of(tol).joined(),
            made: OnceLock::new(),
            ahead: OnceLock::new(),
        };
        // The hull asks the outline of a cone (whether the face reaches
        // the apex) and of a torus (whether the face holds a circle of the
        // tube between the turns its boundary takes); those outlines are
        // cheap, and a torus whose outline fails keeps the whole-torus ball.
        let hull = hull_of(&lazy.surface, &lazy.loops, |tip| {
            lazy.get()
                .map_err(|reason| Stop::of(reason).at(&named))
                .map(|outline| !matches!(outline.side(tip, tol), Ok(Side::Out)))
        })?;
        boxes.push(hull.bbox());
        near.push(hull.near_bbox());
        hulls.push(hull);
        outlines.push(lazy);
    }
    Ok(Solid {
        operand,
        body,
        outlines,
        boxes,
        near,
        hulls,
        vertices: merged,
        tree: OnceLock::new(),
        edge_trees: (0..body.faces.len()).map(|_| OnceLock::new()).collect(),
        covers: (0..body.faces.len()).map(|_| OnceLock::new()).collect(),
    })
}

/// What two surfaces do along a curve in which they meet.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Passage {
    /// They pass through each other: on either side of the curve one is
    /// twice the tolerance or more beyond the other, on opposite sides.
    Crossing,
    /// One dips through the other and comes back: next to the curve lies
    /// a lens between the two surfaces that is nowhere as thick as twice
    /// the tolerance. The number is its greatest thickness found.
    Lens(f64),
    /// They stay on one side of each other: a touch along the curve.
    Touch,
}

/// How far `surface` goes through `other` beside the point `p` of a curve
/// in which they meet, whose direction there is `tangent`.
///
/// The surface is walked away from the curve at right angles to it, both
/// ways, until it is twice the tolerance from the other surface. Where the
/// two cross plainly that happens on opposite sides of the other surface.
/// Where it happens on the same side both ways, the surface has gone
/// through the other and come back on the way: what lies between is a
/// lens thinner than twice the tolerance, and its thickness is measured.
///
/// The steps grow with the distance walked (a quarter of it, two
/// tolerances at least), so a lens is seen as long as it is not narrower
/// than a few tolerances; a walk that does not get twice the tolerance
/// away within its limits proves nothing, and the curve counts as a
/// crossing, as does everything with a freeform surface.
pub(super) fn passage(
    surface: Sheet,
    other: Sheet,
    p: Vec3,
    tangent: Vec3,
    reach: f64,
    tol: f64,
) -> Passage {
    const STEPS: usize = 160;
    let band = Band::of(tol);
    // A freeform surface is taken as crossing: its index answers the walk
    // below at a price, and a lens between it and another surface is a
    // case the corpus has yet to show.
    if is_freeform(surface.surface) || is_freeform(other.surface) {
        return Passage::Crossing;
    }
    let Some(across) =
        outward_normal(surface, false, p).and_then(|normal| normal.cross(tangent).normalized())
    else {
        return Passage::Crossing;
    };
    let distance = |s: f64| {
        onto(surface, p + across * s)
            .and_then(|q| signed_distance(other, q))
            .filter(|d| d.is_finite())
    };
    // Per direction: where the walk got away (how far and on which side),
    // and the samples on the way.
    let mut exits = [None, None];
    let mut walks: [Vec<(f64, f64)>; 2] = [Vec::new(), Vec::new()];
    for ((exit, walk), sign) in exits.iter_mut().zip(walks.iter_mut()).zip([1.0, -1.0]) {
        let mut s = 0.0;
        for _ in 0..STEPS {
            s += band.apart().max(0.25 * s);
            if s > reach {
                break;
            }
            let Some(d) = distance(sign * s) else {
                break;
            };
            if d.abs() >= band.apart() {
                *exit = Some((s, d > 0.0));
                break;
            }
            walk.push((s, d));
        }
    }
    let [Some((s0, side0)), Some((s1, side1))] = exits else {
        return Passage::Crossing;
    };
    if side0 != side1 {
        return Passage::Crossing;
    }
    // The lens is on the side where the surface was on the other side of
    // `other` first: from the curve to where it comes back.
    let mut thickest = 0.0_f64;
    let mut found = false;
    for ((walk, end), sign) in walks.iter().zip([s0, s1]).zip([1.0, -1.0]) {
        let beyond = |d: f64| d != 0.0 && (d > 0.0) != side0;
        let Some(last) = walk.iter().rev().find(|(_, d)| beyond(*d)).map(|w| w.0) else {
            continue;
        };
        found = true;
        // Up to the next sample, which is on the way out.
        let back = walk.iter().map(|w| w.0).find(|&s| s > last).unwrap_or(end);
        for k in 1..64 {
            let s = back * f64::from(k) / 64.0;
            if let Some(d) = distance(sign * s)
                && beyond(d)
            {
                thickest = thickest.max(d.abs());
            }
        }
    }
    if found {
        Passage::Lens(thickest)
    } else {
        Passage::Touch
    }
}

/// See [`edge_cuts`]: a hit of a spline edge that is not on the edge.
const HIT_LOST: Reason = craft3d_math::bug_text!(
    "the place where a spline edge meets the other body's surface was not found again on that edge"
);

/// A place where an intersection curve may enter or leave a face.
#[derive(Clone, Copy, Debug)]
struct Cut {
    t: f64,
    point: Vec3,
    a_edge: Option<EdgeId>,
    b_edge: Option<EdgeId>,
    /// Where the curve itself starts or ends, rather than where an edge
    /// meets a surface.
    end: bool,
    /// Where the edge meets the surface, when the cut was taken from there
    /// to an end of the edge (`edge_cuts`): `point` is that end.
    hit: Option<Vec3>,
}

/// Whether two places, each found where an edge meets a surface, are the
/// one place where an edge of A meets an edge of B. Such a place is found
/// twice: as A's edge crossing the surface of a face of B, and as B's
/// edge crossing the surface of a face of A. Each edge is only within the
/// tolerance of the curve it stands for, so where the edges run onto the
/// surfaces at a shallow angle the two places may be further apart than
/// points that are merged. When each lies within the tolerance of both
/// edges, they are that one meeting.
fn one_meeting(
    (a, b): (&Solid, &Solid),
    (p, p_edges): (Vec3, (Option<EdgeId>, Option<EdgeId>)),
    (q, q_edges): (Vec3, (Option<EdgeId>, Option<EdgeId>)),
    tol: f64,
) -> bool {
    let on = |solid: &Solid, edge: Option<EdgeId>, at: Vec3| {
        edge.and_then(|e| solid.body.edge(e))
            .is_some_and(|e| locate(&e.curve, e.range, at, tol).is_some())
    };
    // p found on an edge of A and q on an edge of B, or the other way
    // round, and each within the tolerance of the other's edge too.
    (on(a, p_edges.0, q) && on(b, q_edges.1, p)) || (on(a, q_edges.0, p) && on(b, p_edges.1, q))
}

/// How far, in tolerances, an edge's box may be from where the boxes of
/// two faces overlap and still be asked where it meets the other face's
/// surface ([`edge_cuts`]). A kept stretch has its ends within twice the
/// tolerance of both boxes, a cut is within the tolerance of its edge, and
/// cuts within the tolerance of one another are merged: four tolerances
/// would do; the rest is room.
const EDGE_REACH: f64 = 16.0;

/// The most pieces a proof that an edge lies on a surface may take
/// (`lying_edges`).
const LYING_PIECES: usize = 1 << 12;

/// Adds to `cuts` where the edges of `face` of `own` meet `surface`, of
/// the edges whose boxes come within [`EDGE_REACH`] tolerances of `near`,
/// the overlap of the two faces' boxes. `kept` is which faces the boolean
/// keeps, where it is a boolean of two solids: it decides whether a spline
/// edge's touch inside the other face is moved (below).
///
/// A cut further away bounds only stretches that [`clip`] leaves out
/// without looking at them: a stretch is kept only when its middle and its
/// ends are within both faces' boxes, and between two cuts that are, the
/// curve does not leave both faces without crossing an edge of one of them
/// where it is still within the other, which is a cut near the overlap
/// too. So the stretches kept, their ends, and the vertices made of them
/// are those of asking every edge; what is not asked is where an edge far
/// from the other face meets its surface. Of a face with a thousand edges
/// the few near the other face are asked, not all of them for every face
/// it meets.
#[allow(clippy::too_many_arguments)]
fn edge_cuts(
    own: &Solid,
    face: usize,
    against: &Outline,
    near: &Bbox3,
    other: Option<(&Cover, CoverFace)>,
    named: &[(Operand, FaceId)],
    tolerance: &Tolerance,
    kept: Option<Kept>,
    cuts: &mut Vec<Cut>,
) -> Result<(), Stop> {
    let surface = against.sheet();
    let tol = tolerance.linear;
    let band = tolerance.band();
    let reach = EDGE_REACH * tol;
    let mut asked = crate::work::Tally::edges();
    for id in own.edges_near(face, |b| b.meets(near, reach)) {
        asked.one();
        // An edge further from the other face than its cover meets the
        // other surface only where no stretch can be kept: a stretch
        // between the cuts that are left crosses no boundary of the other
        // face, and holds a point outside it, so all of it is outside.
        if other.is_some_and(|(cover, of)| !cover.reaches(of, &own.edge_box(id), None, APART * tol))
        {
            continue;
        }
        // Nor does an edge whose box is further than that from the other
        // surface (then it does not meet it at all).
        if clear_of_surface(surface.surface, &own.edge_box(id), APART * tol) {
            continue;
        }
        let edge = own.body.edge(id).ok_or(Stop::of(LOST))?;
        let (Some(a), Some(b)) = (own.body.vertex(edge.start), own.body.vertex(edge.end)) else {
            return Err(Stop::of(LOST));
        };
        let mut cut = |point: Vec3, on_edge: bool, hit: Option<Vec3>| {
            let edge = on_edge.then_some(id);
            cuts.push(match own.operand {
                Operand::A => Cut {
                    t: 0.0,
                    point,
                    a_edge: edge,
                    b_edge: None,
                    end: false,
                    hit,
                },
                Operand::B => Cut {
                    t: 0.0,
                    point,
                    a_edge: None,
                    b_edge: edge,
                    end: false,
                    hit,
                },
            });
        };
        // An edge that lies on the surface, by the checker's own measure.
        let (t0, t1) = edge.range;
        let lies_on = (0..=4).all(|k| {
            let t = t0 + (t1 - t0) * f64::from(k) / 4.0;
            surface_distance(surface, edge.curve.eval(t)) <= tol
        });
        if lies_on {
            cut(a.point, false, None);
            cut(b.point, false, None);
            continue;
        }
        // Where a tangent edge crosses a border of the other face that
        // lies on one of its faces, the other face tangent to that face
        // there (`corner::border_crossings`): places of the result that
        // the edge's hits on the other surface stand for badly, or miss.
        let crossings = super::corner::border_crossings(own, id, against, tol);
        let mut represented = vec![false; crossings.len()];
        let mut placed: Vec<Vec3> = Vec::new();
        // The edge's own curve with the other body's surface: a tolerant
        // edge is taken as it is, not as the exact curve it stands for.
        match curve_hits(&edge.curve, edge.range, surface, tolerance)
            .map_err(|e| geometry(e, named))?
        {
            CurveIntersection::OnSurface => {
                // The whole curve does, but this piece of it did not pass
                // the test above.
                return Err(Stop::of(AMBIGUOUS).at(named));
            }
            CurveIntersection::Hits(hits) => {
                // Where along the edge each hit is (`corner` keeps a hit
                // between its neighbours).
                let ats: Vec<f64> = hits
                    .iter()
                    .filter_map(|hit| locate(&edge.curve, edge.range, hit.point, tol))
                    .collect();
                for hit in hits {
                    let Some(at) = locate(&edge.curve, edge.range, hit.point, tol) else {
                        // A closed form gives the hits of the whole curve,
                        // and one beyond the edge's ends is not the
                        // edge's. A spline's hits are looked for on the
                        // edge alone: one that is not found on it again
                        // is a cut lost, and the curves it would have cut
                        // then divide nothing (fuzz seed 118385, where
                        // the search for the nearest point of the edge
                        // gave up: `craft3d_geom`, `nearest_on_spline`).
                        if matches!(edge.curve, Curve3::Nurbs(_)) {
                            return Err(Stop::of(HIT_LOST).at(named));
                        }
                        continue;
                    };
                    // An edge that leaves the surface tangentially at one
                    // of its ends (where a fillet's face meets a face it
                    // is tangent to) stays within the tolerance of it for
                    // a while, and an approximated edge may cross it
                    // again on the way: the edge meets the surface at its
                    // end, not there.
                    let hugs = |end: f64| {
                        (end - at).abs() > 0.0
                            && [0.25, 0.5, 0.75].into_iter().all(|k| {
                                surface_distance(surface, edge.curve.eval(end + (at - end) * k))
                                    <= tol
                            })
                    };
                    // (Only an approximated edge does: an exact one that
                    // lies on the surface up to the hit, as a ruling of a
                    // cone up to its apex, meets it there.)
                    let approximated = matches!(edge.curve, Curve3::Nurbs(_));
                    if approximated && surface_distance(surface, a.point) <= tol && hugs(t0) {
                        placed.push(a.point);
                        cut(a.point, true, Some(hit.point));
                        continue;
                    }
                    if approximated && surface_distance(surface, b.point) <= tol && hugs(t1) {
                        placed.push(b.point);
                        cut(b.point, true, Some(hit.point));
                        continue;
                    }
                    // A hit next to an end of the edge that lies on the
                    // surface is that end: where the edge meets the
                    // surface at a shallow angle (an ellipse or a circle
                    // that runs onto a face it is nearly tangent to) the
                    // hit is found only to a fraction of the tolerance,
                    // and the end, which the other edges there share, is
                    // exact. Two such hits of edges that meet there would
                    // otherwise be two places closer together than the
                    // tolerance can tell apart. (Here and above the hit
                    // is kept with the cut: a curve the hit is on and the
                    // end is not cannot end at the end, `clip`.)
                    let end = [a.point, b.point].into_iter().find(|end| {
                        hit.point.distance(*end) <= band.apart()
                            && surface_distance(surface, *end) <= tol
                    });
                    // Halfway to the hits on either side, so that no two
                    // hits become one place or swap.
                    let between = || {
                        let before = ats
                            .iter()
                            .copied()
                            .filter(|&t| t < at)
                            .reduce(f64::max)
                            .map_or(t0, |t| 0.5 * (t + at));
                        let after = ats
                            .iter()
                            .copied()
                            .filter(|&t| t > at)
                            .reduce(f64::min)
                            .map_or(t1, |t| 0.5 * (t + at));
                        (before, after)
                    };
                    // A spline's touch is taken to where the curve it
                    // stands for reaches the surface, where that is on the
                    // boundary of the other face (where the edge crosses
                    // it: a vertex of the result), or inside it where the
                    // edge crosses a curve along which one of its faces
                    // touches the other face and the result keeps both
                    // (`corner::kept_both`: that curve is an edge of the
                    // result, and the place ends it); and its hit at a
                    // shallow angle to where the surfaces meet (`corner`).
                    // A hit that stands for a place where the edge crosses
                    // a border of the other face (`border_crossings`) is
                    // that place: any hit within the guard of it, and a
                    // touch, or a hit where the other face's surface is
                    // tangent to the edge's faces (a touch whose distance's
                    // sign beside a surface's rim made it a crossing),
                    // within the reach of `corner`'s moves; the place
                    // strictly between the hit's neighbours. Within a
                    // quarter of the tolerance the hit stays where it is.
                    let standing = match end {
                        Some(_) => None,
                        None => {
                            let (lo, hi) = between();
                            crossings
                                .iter()
                                .enumerate()
                                .find(|&(_, &(s, x))| {
                                    let apart = x.distance(hit.point);
                                    s > lo
                                        && s < hi
                                        && (apart <= band.apart()
                                            || (apart <= super::corner::CAP * tol
                                                && (hit.tangent
                                                    || super::corner::touches_there(
                                                        own, id, surface, hit.point, tol,
                                                    ))))
                                })
                                .map(|(k, &(_, x))| (k, x))
                        }
                    };
                    if let Some((k, _)) = standing
                        && let Some(seen) = represented.get_mut(k)
                    {
                        *seen = true;
                    }
                    let point = match (end, standing) {
                        (Some(end), _) => end,
                        (None, Some((_, x))) if x.distance(hit.point) > band.placed() => x,
                        (None, Some(_)) => hit.point,
                        (None, None) if approximated && hit.tangent => {
                            super::corner::touch(own, id, surface, (hit.point, at), between(), tol)
                                .filter(|&p| match against.side(p, tol) {
                                    Ok(Side::On) => true,
                                    Ok(Side::In) => kept.is_some_and(|kept| {
                                        super::corner::kept_both(own, id, against, p, kept, tol)
                                    }),
                                    _ => false,
                                })
                                .unwrap_or(hit.point)
                        }
                        (None, None) if approximated => super::corner::refine(
                            own,
                            id,
                            surface,
                            (hit.point, at, hit.tangent),
                            between(),
                            tol,
                        )
                        .map_err(|r| Stop::of(r).at(named))?
                        .unwrap_or(hit.point),
                        (None, None) => hit.point,
                    };
                    // A touch is a cut like any other: the stretches on
                    // either side of it are judged on their own.
                    placed.push(point);
                    cut(point, true, end.map(|_| hit.point));
                }
            }
        }
        // A crossing no hit stood for is a cut of its own, unless a cut of
        // this edge is within the guard of it already.
        for (k, &(_, x)) in crossings.iter().enumerate() {
            let seen = represented.get(k).copied().unwrap_or(true);
            if seen || placed.iter().any(|p| p.distance(x) <= band.apart()) {
                continue;
            }
            cut(x, true, None);
        }
    }
    Ok(())
}

/// The cuts `along` a curve over `(first, last)`, in order and with its
/// ends (`end`) among them, with each end next to a place where an edge
/// meets a surface taken to be that place; points within `merge` of each
/// other are one, apart by `guard` two.
///
/// A curve that begins and ends in one such place (a loop through it)
/// has that place at each end, but a place is found on the curve once,
/// at whichever end is nearer: the other end is the place too, and is
/// kept as it (a figure eight of a torus and the plane it touches,
/// through the pole of a patch, lost the lobe back into the face).
///
/// The seam of a closed spline is where its trace happened to start, no
/// place of its own; it stays a cut (no stretch may run across it), but
/// next to a place that the curve reaches from the seam without leaving
/// it (on either side of the seam) it is that place, as an end is: else
/// the place and the seam, a tolerance or two apart, are two points
/// closer together than the tolerance can tell apart (the sea kayak's
/// stitch holes at the Jig's tolerance of 0.01 mm, repros 21 to 24: a
/// hole's wall meets the plate beside it in a closed curve along the
/// hole's rim, whose trace started one or two tolerances from the rim's
/// own vertex). A seam within `merge` of a place is one with it as any
/// two cuts are, as before.
fn ends_at_places(
    along: Vec<Cut>,
    curve: &Curve3,
    (first, last): (f64, f64),
    closed: bool,
    (merge, guard): (f64, f64),
) -> Vec<Cut> {
    let places: Vec<Cut> = along.iter().filter(|cut| !cut.end).copied().collect();
    let mut kept = Vec::with_capacity(along.len());
    for cut in along {
        if !cut.end {
            kept.push(cut);
            continue;
        }
        let near: Vec<&Cut> = places
            .iter()
            .filter(|p| p.point.distance(cut.point) < guard)
            .collect();
        if closed {
            // The nearest place the curve reaches from the seam without
            // leaving it, from its start or back from its end.
            let stays =
                |from: f64, to: f64| curve.eval(0.5 * (from + to)).distance(cut.point) < guard;
            if near.iter().any(|p| p.point.distance(cut.point) <= merge) {
                kept.push(cut);
                continue;
            }
            let reached = near
                .iter()
                .filter(|p| stays(first, p.t) || stays(p.t, last))
                .min_by(|p, q| {
                    p.point
                        .distance(cut.point)
                        .total_cmp(&q.point.distance(cut.point))
                        .then(p.t.total_cmp(&q.t))
                });
            kept.push(match reached {
                Some(&&place) => Cut {
                    t: cut.t,
                    end: false,
                    ..place
                },
                None => cut,
            });
            continue;
        }
        let Some(&&place) = near.first() else {
            kept.push(cut);
            continue;
        };
        // Found at this end: the curve stays at the place between the
        // two.
        let here = near
            .iter()
            .any(|p| curve.eval(0.5 * (p.t + cut.t)).distance(cut.point) < guard);
        if !here {
            kept.push(Cut {
                t: cut.t,
                end: false,
                ..place
            });
        }
    }
    kept
}

/// How far from two places closer together than the tolerance can tell
/// apart, in tolerances, everything is proven further than twice the
/// tolerance from the body they lie outside before they are two places and
/// not a refusal ([`clear_of_body`]): the distance at which the section
/// passes over two faces as not meeting ([`APART`]).
const NEAR_PLACES: f64 = APART;

/// Whether every face of `solid` is proven further than `r` from `p`. A
/// face whose box does not come within `r` of `p` (along any axis) is; so
/// is a face whose surface keeps clear of the cube of half side `r` about
/// `p` (`clear_of_surface`), a flat face by its plane and its boundary
/// ([`flat_face_clear_of`]), and a face whose cover holds no leaf within
/// `r` of `p` (`Cover::holds`). Any other face, and a face without a
/// finite box, is not proven.
fn clear_of_body(solid: &Solid, p: Vec3, r: f64, tol: f64) -> bool {
    if !(p.is_finite() && r.is_finite()) {
        return false;
    }
    let reach = Vec3::new(r, r, r);
    let around = Bbox3::from_points([p - reach, p + reach]);
    for (face, bbox) in solid.boxes.iter().enumerate() {
        if bbox.corners().is_none() {
            return false;
        }
        if !bbox.meets(&around, 0.0) {
            continue;
        }
        let Some(of) = solid.body.faces.get(face) else {
            return false;
        };
        let clear = match &of.surface {
            Surface::Plane(plane) => {
                let (origin, normal) = (plane.frame().origin(), plane.frame().z());
                solid
                    .outline(face)
                    .is_ok_and(|outline| flat_face_clear_of((origin, normal), outline, p, r, tol))
            }
            surface => {
                clear_of_surface(surface, &around, 0.0)
                    || solid
                        .cover(face, tol)
                        .is_some_and(|(cover, at)| !cover.holds(at, p, r))
            }
        };
        if !clear {
            return false;
        }
    }
    true
}

/// Whether the flat face through `origin` square to `normal`, bounded by
/// `outline`, is proven further than `r` from `p`: further from its plane,
/// or with `p`'s foot on the plane outside the face (where the face's
/// nearest point to `p` is on its boundary) and every piece of the
/// boundary proven further than `r` from `p` (`may_come_within`: a line or
/// a circle in closed form, any other curve by halving with its speed
/// bound, which holds for a spline only within its knots, so a piece of a
/// spline beyond them is not proven).
fn flat_face_clear_of(
    (origin, normal): (Vec3, Vec3),
    outline: &Outline,
    p: Vec3,
    r: f64,
    tol: f64,
) -> bool {
    let height = (p - origin).dot(normal);
    if height.abs() > r {
        return true;
    }
    let foot = p - normal * height;
    if !matches!(outline.side(foot, tol), Ok(Side::Out)) {
        return false;
    }
    outline.loops.iter().flatten().all(|seg| {
        let within_knots = match &seg.curve {
            Curve3::Nurbs(spline) => {
                let (lo, hi) = spline.domain();
                seg.range.0 >= lo && seg.range.1 <= hi
            }
            _ => true,
        };
        within_knots && !may_come_within(&seg.curve, seg.range, p, r)
    })
}

/// Places along a stretch at which [`along_boundary`] measures its
/// distance from the boundary: every 64th of it.
const ALONG_PLACES: u32 = 64;

/// The most pieces [`along_boundary`]'s proof may cut a stretch and its
/// piece of the boundary into.
const ALONG_PIECES: usize = 1 << 12;

/// What [`along_boundary`] found of a stretch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Along {
    /// Within twice the tolerance of one piece of the boundary all its
    /// length, and that piece within as much of it: proven.
    Held,
    /// Further than that from the boundary at a place measured.
    Leaves,
    /// Within it at every place measured (every 64th, each of its knots,
    /// where each proof stopped), and not proven between them: taken as
    /// along it, as before the proof (the bounds of some pieces are too
    /// loose for it: rational splines, a spline read past its domain).
    Measured,
}

/// Whether the stretch `range` of `curve`, within the tolerance of the
/// boundary of `outline` at its middle and its quarter points, keeps to
/// the boundary all its length, within twice the tolerance (the curve and
/// the boundary each within the tolerance of what they stand for).
///
/// Proven against a piece of the boundary near its middle (`craft3d_geom::certify::curves_within`: the
/// distance between the stretch and the piece bounded from above over
/// every part of them, both ways, by the bounds of their derivatives, the
/// parts halved until each bound is within twice the tolerance, at most
/// [`ALONG_PIECES`] of them), the piece's range the feet of the stretch's
/// ends on it ([`footprint`]); where it runs along several pieces in turn
/// (a rim of two arcs), each part against its own piece
/// ([`along_pieces`]). Where no piece is proven, the stretch is
/// measured at every 64th of its length, where the proof stopped and at
/// its own knots ([`Along::Leaves`] where it is off the boundary at one
/// of them), and is [`Along::Measured`] where it is not: taken as along
/// it, not proven. `stretch` is the bound of `curve`, made once for all
/// its stretches (its Bézier pieces are made the first time they are
/// read).
/// A stretch the proof holds is never off the boundary by more than twice
/// the tolerance; one it cannot hold is off it nowhere it was measured.
///
/// **Why** (2026-12-04, docs/design/booleans.md › *A band within the
/// tolerance hid the crossings beside it*). [`clip`] took a stretch as
/// along a face's boundary where its middle and its quarter points are
/// within the tolerance of it. A spline extruded, lying 0.3 tolerances
/// above a block's face over a band with a hump beside the band, less a
/// block over part of its length: the curve in which the block's side
/// meets the spline ran within the tolerance of the side's bottom edge
/// over the band and rose 0.005 above it over the hump, the last tenth of
/// the stretch, and with no cut where it left the band the stretch over
/// both was taken as that edge (`main` 9a803381, one placing of six: the
/// difference 2.1e-4 off its closed form, `topo::check` clean). Measured
/// at every 64th, a hump narrowed to 0.004 lay between two places in one
/// placing of eighteen and the difference was built 1.3e-3 off (the
/// review of 2026-12-04, finding 1). A proof against the piece near the
/// middle, at the tolerance and with the piece's range taken from the
/// feet as they come, refused 789 booleans of the corpus that agree with
/// the reference kernel. Measured (2026-12-04, the corpus and this
/// family): of the 13 428 stretches the 64 places hold, 1 626 were not
/// proven so at twice the tolerance, every one within the tolerance of
/// its piece at 513 places, along a circle whose one edge closes on
/// itself, the feet on either side of its seam or both on it (a stretch
/// that closes too): the range, not the bound; and 102 lie between one
/// and two tolerances from their pieces, fitted curves along exact edges
/// in booleans that agree, which a band of the tolerance would refuse.
/// Refused where unproven, stretches that lie on their pieces at every
/// place looked at were refused in four tests `main` builds right (a
/// closed rational can and ring against tools, the tool a rolling fillet
/// takes away, a fillet on a face that lies on the other body: rational
/// splines and a spline read past its domain, whose bounds the proof
/// cannot bring within twice the tolerance in its pieces, and a fillet's
/// border of arcs the pairing does not follow; probe Checks 47275541752
/// and 47275545916), so those are measured instead: the 64ths and the
/// knots, the knots of a fitted meeting curve being the points the march
/// found, closer where it bends, which found every narrow hump of the
/// review.
fn along_boundary(
    outline: &Outline,
    curve: &Curve3,
    stretch: &CurveBound,
    (t0, t1): (f64, f64),
    tol: f64,
) -> Along {
    let reach = Band::of(tol).apart();
    let within = Within {
        target: reach,
        most: ALONG_PIECES,
    };
    let middle = curve.eval(0.5 * t0 + 0.5 * t1);
    // Where a proof stopped, and the stretch's own knots (where the fit of
    // a meeting curve put the points the march found, closer where it
    // bends): the places measured again where no piece is proven.
    let mut stopped: Vec<f64> = Vec::new();
    for (l, k) in outline.pieces_near(middle, reach) {
        let Some(seg) = outline.loops.get(l).and_then(|lp| lp.get(k)) else {
            continue;
        };
        // The stretch on the piece's own curve, within the piece's range:
        // every point of it is a point of the boundary.
        if *curve == seg.curve && seg.range.0 <= t0 && t1 <= seg.range.1 {
            return Along::Held;
        }
        let Some((range, same_way)) = footprint(seg, curve, (t0, t1), reach, true) else {
            continue;
        };
        let piece = CurveBound::new(&seg.curve);
        match curves_within(&piece, range, stretch, (t0, t1), same_way, within) {
            Ok(_) => return Along::Held,
            Err(NotProven { at }) => stopped.push(at),
        }
    }
    // Along several pieces in turn (a hole's rim of two arcs, a stretch
    // that passes a vertex where the boundary runs on smoothly): each
    // part, cut where it passes the vertex two pieces share, proven
    // against its own piece.
    if let Some(parts) = along_pieces(outline, curve, (t0, t1), reach) {
        let mut all = true;
        for (seg, part) in parts {
            let proven =
                footprint(seg, curve, part, reach, false).is_some_and(|(range, same_way)| {
                    let piece = CurveBound::new(&seg.curve);
                    match curves_within(&piece, range, stretch, part, same_way, within) {
                        Ok(_) => true,
                        Err(NotProven { at }) => {
                            stopped.push(at);
                            false
                        }
                    }
                });
            all &= proven;
        }
        if all {
            return Along::Held;
        }
    }
    // Not proven: measured at every 64th, where each proof stopped, and at
    // the stretch's own knots. (A stretch a proof holds is within twice
    // the tolerance of the boundary all its length, which every place
    // would show: measured only where no proof holds, the answer is the
    // same, and a stretch that keeps to the boundary costs the proof
    // alone.)
    let knots: &[f64] = match curve {
        Curve3::Nurbs(spline) => spline.knots(),
        Curve3::Line(_) | Curve3::Circle(_) | Curve3::Ellipse(_) => &[],
    };
    let off = (1..ALONG_PLACES)
        .map(|k| t0 + (t1 - t0) * f64::from(k) / f64::from(ALONG_PLACES))
        .chain(stopped)
        .chain(knots.iter().copied().filter(|&t| t > t0 && t < t1))
        .any(|t| {
            let p = curve.eval(t);
            !p.is_finite() || !outline.within(p, reach)
        });
    if off { Along::Leaves } else { Along::Measured }
}

/// The pieces of the boundary that the stretch `(t0, t1)` of `curve` runs
/// along in turn, each with the part of the stretch along it: from the
/// piece nearest to each 64th of the stretch, a part ending where the
/// stretch passes nearest to the vertex the piece shares with the next
/// (within `reach` of each other); once round a spline rim, the two parts
/// on either side of where the stretch passes its vertex. `None` where it
/// runs along one piece otherwise, or a place has no piece within
/// `reach`, or two pieces in turn share no vertex, or a part is empty.
fn along_pieces<'o>(
    outline: &'o Outline,
    curve: &Curve3,
    (t0, t1): (f64, f64),
    reach: f64,
) -> Option<Vec<(&'o Seg, (f64, f64))>> {
    let at = |k: u32| t0 + (t1 - t0) * f64::from(k) / f64::from(ALONG_PLACES);
    // The runs of places nearest to one piece: the piece and the last
    // place of the run.
    let mut runs: Vec<((usize, usize), u32)> = Vec::new();
    for k in 1..ALONG_PLACES {
        let p = curve.eval(at(k));
        let mut best: Option<((usize, usize), f64)> = None;
        for (l, i) in outline.pieces_near(p, reach) {
            let Some(seg) = outline.loops.get(l).and_then(|lp| lp.get(i)) else {
                continue;
            };
            let Some((_, d)) = nearest(&seg.curve, seg.range, p) else {
                continue;
            };
            if d <= reach && best.is_none_or(|(_, least)| d < least) {
                best = Some(((l, i), d));
            }
        }
        let (piece, _) = best?;
        match runs.last_mut() {
            Some((last, end)) if *last == piece => *end = k,
            _ => runs.push((piece, k)),
        }
    }
    let seg_of = |(l, i): (usize, usize)| outline.loops.get(l).and_then(|lp| lp.get(i));
    if let [(only, _)] = runs.as_slice() {
        // Once round a piece whose ends are one vertex and whose curve does
        // not go on round (a spline rim): the stretch, starting beside
        // that vertex, cut where it passes it.
        let seg = seg_of(*only)?;
        let closes = curve.eval(t0).distance(curve.eval(t1)) <= reach;
        let rim = closes && seg.curve.period().is_none() && seg.a.distance(seg.b) <= reach;
        if !rim {
            return None;
        }
        let (cut, _) = curve.nearest_in((t0, t1), seg.a)?;
        let inside = t0 < cut && cut < t1;
        return inside.then(|| vec![(seg, (t0, cut)), (seg, (cut, t1))]);
    }
    if runs.len() < 2 {
        return None;
    }
    let mut parts = Vec::with_capacity(runs.len());
    let mut from = t0;
    for pair in runs.windows(2) {
        let [(piece, end), (next, _)] = pair else {
            return None;
        };
        let (seg, after) = (seg_of(*piece)?, seg_of(*next)?);
        // The vertex the two share that the stretch passes between the
        // last place of one run and the first of the next (two arcs of a
        // rim share both their ends), and where it passes nearest to it.
        let (cut, _) = [
            (seg.a, after.a),
            (seg.a, after.b),
            (seg.b, after.a),
            (seg.b, after.b),
        ]
        .into_iter()
        .filter(|(x, y)| x.distance(*y) <= reach)
        .filter_map(|(x, _)| curve.nearest_in((at(*end), at(end + 1)), x))
        .min_by(|(_, d), (_, e)| d.total_cmp(e))?;
        let inside = from < cut && cut < t1;
        if !inside {
            return None;
        }
        parts.push((seg, (from, cut)));
        from = cut;
    }
    let (last, _) = runs.last()?;
    parts.push((seg_of(*last)?, (from, t1)));
    Some(parts)
}

/// The range of the boundary piece `seg` that the stretch `(t0, t1)` of
/// `curve` runs along, and whether the stretch starts at the range's
/// start: from the feet on the piece of the stretch's ends and middle,
/// each within `reach` of it, the range from end to end through the
/// middle's; across the seam of a piece that closes on itself (a circle's
/// one edge), from the higher foot round; once round such a piece for a
/// stretch that closes on itself too (where `may_close`: not a part of a
/// stretch, which ends at a vertex), the way its tangent goes; a foot
/// beside the one vertex of a spline rim (a piece whose ends are one
/// vertex) read at either end of it, the shortest range through the
/// middle's foot. `None` where a foot is further than `reach` or the feet
/// run no way through the middle's. The range only steers the proof: any pairing of the two
/// that runs from end to end gives a true bound.
fn footprint(
    seg: &Seg,
    curve: &Curve3,
    (t0, t1): (f64, f64),
    reach: f64,
    may_close: bool,
) -> Option<((f64, f64), bool)> {
    let (start, end) = (curve.eval(t0), curve.eval(t1));
    let middle = curve.eval(0.5 * t0 + 0.5 * t1);
    let foot = |p: Vec3| {
        nearest(&seg.curve, seg.range, p)
            .filter(|&(_, d)| d <= reach)
            .map(|(s, _)| s)
    };
    let (s0, s1, sm) = (foot(start)?, foot(end)?, foot(middle)?);
    // The piece goes once round (a whole circle or ellipse): a range of
    // up to a turn from anywhere on it is on the boundary. (A piece of
    // less than a turn is never read beyond its own range.)
    let round = seg.curve.period().filter(|&period| {
        seg.range.1 - seg.range.0 >= period * (1.0 - 1e-12) && seg.a.distance(seg.b) <= reach
    });
    if may_close && start.distance(end) <= reach && middle.distance(start) > reach {
        let (_, along) = curve.derivatives(t0);
        let (_, own) = seg.curve.derivatives(s0);
        let same_way = along.dot(own) > 0.0;
        let range = match round {
            Some(period) if same_way => (s0, s0 + period),
            Some(period) => (s0 - period, s0),
            // A spline piece whose ends are one vertex: from it round.
            None if seg.curve.period().is_none() && seg.a.distance(seg.b) <= reach => seg.range,
            None => return None,
        };
        return Some((range, same_way));
    }
    let (lo, hi) = (s0.min(s1), s0.max(s1));
    if lo < sm && sm < hi {
        return Some(((lo, hi), s0 < s1));
    }
    if let Some(period) = round {
        let range = (hi, lo + period);
        let sm = seg.curve.lift(range, sm);
        if range.0 < sm && sm < range.1 {
            return Some((range, s0 > s1));
        }
    }
    // A foot beside the one vertex of a piece whose ends are one vertex
    // (a spline rim) may be read at either end: of the pairs that run
    // through the middle's foot, the shortest.
    if seg.a.distance(seg.b) > reach {
        return None;
    }
    let ends = |s: f64| -> Vec<f64> {
        if seg.curve.eval(s).distance(seg.a) <= reach {
            vec![s, seg.range.0, seg.range.1]
        } else {
            vec![s]
        }
    };
    let mut best: Option<((f64, f64), bool)> = None;
    for s0 in ends(s0) {
        for s1 in ends(s1) {
            let (lo, hi) = (s0.min(s1), s0.max(s1));
            let shorter = best.is_none_or(|((l, h), _)| hi - lo < h - l);
            if lo < sm && sm < hi && shorter {
                best = Some(((lo, hi), s0 < s1));
            }
        }
    }
    best
}

/// The stretches of `meeting`, a curve in which the surfaces of face `fa`
/// of A and `fb` of B meet, that are within both faces. `found` are the
/// places where an edge of either face meets the other's surface.
///
/// Where the surfaces touch along the curve without crossing, a stretch is
/// imprinted like any other. Along the boundary of either face it is an
/// edge that was there already (a smooth edge of one body lying on a face
/// of the other). Inside both it divides each face only if the result
/// needs it to: a piece that ends inside a face, or has the same piece of
/// the face on both sides, is dropped when the regions are made, and what
/// it divides needlessly is merged again at the end.
///
/// `kept` is which faces the boolean keeps, where it is a boolean of two
/// solids: a stretch along which the faces only touch, inside both by its
/// samples but with an end clear outside one of them, is left out where
/// the result does not keep both faces there (below, at the stretches).
#[allow(clippy::too_many_arguments)]
fn clip(
    meeting: &MeetingCurve,
    found: &[Cut],
    a: &Solid,
    fa: usize,
    b: &Solid,
    fb: usize,
    vertices: &mut Vertices,
    tolerance: &Tolerance,
    kept: Option<Kept>,
    sections: &mut Sections,
) -> Result<(), Stop> {
    let tol = tolerance.linear;
    let band = tolerance.band();
    let named = [a.name(fa), b.name(fb)];
    let (oa, ob) = (a.outline(fa)?, b.outline(fb)?);
    let (Some(box_a), Some(box_b)) = (a.boxes.get(fa), b.boxes.get(fb)) else {
        return Err(Stop::of(LOST));
    };
    let curve = &meeting.curve;
    // (The bound of the curve for `along_boundary`, its pieces made once
    // for all its stretches.)
    let curve_bound = CurveBound::new(curve);
    let (first, last) = meeting.range;
    if !(first.is_finite() && last.is_finite() && last > first) {
        return Err(Stop::of(LOST).at(&named));
    }
    // A closed curve is gone around; one that closes on itself without
    // being periodic (a spline) cannot be followed across its seam, and
    // is cut there.
    let closed = meeting.closed;
    let periodic = closed && curve.period().is_some();
    let period = curve.period().filter(|_| periodic).unwrap_or(last - first);
    let plain = |t: f64| Cut {
        t,
        point: curve.eval(t),
        a_edge: None,
        b_edge: None,
        end: true,
        hit: None,
    };
    // Where along the curve a point within the tolerance of it is.
    let on_curve = |p: Vec3| -> Option<f64> {
        if periodic {
            curve
                .project(p)
                .ok()
                .filter(|&t| curve.eval(t).distance(p) <= tol)
        } else {
            nearest(curve, (first, last), p).and_then(|(t, d)| (d <= tol).then_some(t))
        }
    };

    // The cuts on this curve (the surfaces may meet in another one too),
    // in order along it, each place once.
    let mut along: Vec<Cut> = Vec::new();
    for &(mut cut) in found {
        let Some(t) = on_curve(cut.point) else {
            // A place where an edge meets the surface, taken to an end of
            // the edge (`edge_cuts`), where this curve passes through the
            // place and more than the tolerance from the end: the curve
            // cannot end at the end, and the end and the place, further
            // apart than points that are one and within the guard, are
            // two points closer together than the tolerance can tell
            // apart (a plane that passes a vertex by about half a
            // tolerance, crossing the edge that leaves it at a shallow
            // angle next to a face at a shallow angle to it:
            // docs/design/booleans.md › *A plane that passes a vertex by
            // less than a tolerance*). The curve has no cut there, as
            // before, and the pair is noted: where that leaves the
            // imprint open, the boolean is refused in those words, not as
            // a lost imprint (`Sections::near`). Where the curve has no
            // piece there (the place is outside either face, or the
            // surfaces only touch along the curve, which divides nothing)
            // nothing is noted.
            let between = |hit: Vec3| {
                let apart = hit.distance(cut.point);
                apart > vertices.merge
                    && apart <= vertices.guard
                    && !meeting.tangent
                    && on_curve(hit).is_some()
                    && [oa, ob]
                        .iter()
                        .all(|o| matches!(o.side(hit, tol), Ok(Side::In | Side::On)))
            };
            #[cfg(test)]
            if tests::END_ONLY.with(std::cell::Cell::get) {
                continue;
            }
            if cut.hit.is_some_and(between) && !sections.near.contains(&(fa, fb)) {
                sections.near.push((fa, fb));
            }
            continue;
        };
        cut.t = t;
        along.push(cut);
    }
    if !periodic {
        // Where the curve itself starts and ends: an apex, the joint
        // between two pieces of one curve, the seam of a closed spline,
        // or simply the edge of the region looked at.
        along.push(plain(first));
        if !closed {
            along.push(plain(last));
        }
    }
    along.sort_by(|p, q| p.t.total_cmp(&q.t));
    let along = ends_at_places(
        along,
        curve,
        (first, last),
        closed,
        (vertices.merge, vertices.guard),
    );
    // Outside a face and further than the guard from its boundary: no
    // place of the face is within twice the tolerance of it.
    let guard = vertices.guard;
    let clear_outside = |outline: &Outline, p: Vec3| {
        !outline.within(p, guard) && matches!(outline.side(p, tol), Ok(Side::Out))
    };
    let mut cuts: Vec<Cut> = Vec::new();
    for cut in along {
        let same = |other: &Cut| -> Result<bool, Stop> {
            let d = other.point.distance(cut.point);
            if d > vertices.merge && d < vertices.guard {
                if one_meeting(
                    (a, b),
                    (cut.point, (cut.a_edge, cut.b_edge)),
                    (other.point, (other.a_edge, other.b_edge)),
                    tol,
                ) {
                    return Ok(true);
                }
                // Two places closer together than the tolerance can tell
                // apart, both clear outside one of the two faces, with
                // every face of that face's body proven further than
                // twice the tolerance and `NEAR_PLACES` tolerances from
                // both ([`clear_of_body`]): nothing within `NEAR_PLACES`
                // tolerances of the places, of either body, comes within
                // twice the tolerance of that body there, so neither
                // place, nor the corner between them, nor anything near
                // them is where the bodies meet. They stay two cuts, and
                // the stretches beside them are judged as any other: a
                // stretch between cuts crosses no edge of either face, so
                // one that ends at either is outside that face there.
                // (Where kept stretches did end at both, the two vertices
                // made of them would be refused as too near all the same,
                // `Vertices`.) A spar's flat bottom whose plane passes a
                // corner of a rib's notch by about a tolerance, 0.37 mm
                // (34 tolerances) beyond the end of the spar's own face,
                // was refused here: docs/design/booleans.md › *A spar's
                // flat bottom beside a corner of a notch*. Less than all
                // of the first body near the places does not say it: a
                // corner of the other whose edges lean away from the
                // face, an edge from beyond the corner, a round side of
                // the first body beside the face, can come within twice
                // the tolerance there while both places are clear.
                let reach = NEAR_PLACES * tol + guard;
                let beside = |face: &Outline, body: &Solid| {
                    clear_outside(face, cut.point)
                        && clear_outside(face, other.point)
                        && clear_of_body(body, cut.point, reach, tol)
                        && clear_of_body(body, other.point, reach, tol)
                };
                if beside(oa, a) || beside(ob, b) {
                    return Ok(false);
                }
                return Err(Stop::of(NEAR).at(&named));
            }
            Ok(d <= vertices.merge)
        };
        // Two cuts in one place are one cut when the curve stays there
        // between them. A curve that leaves and comes back (a loop
        // through the apex of a cone that lies on a sphere begins and
        // ends there) has two cuts in that place, with all of itself
        // between them.
        let is_last = match cuts.last() {
            Some(last) => {
                same(last)?
                    && curve.eval(0.5 * (last.t + cut.t)).distance(cut.point) < vertices.guard
            }
            None => false,
        };
        let is_first = match cuts.first() {
            Some(first) if closed && !is_last => same(first)?,
            _ => false,
        };
        let merged = if is_last {
            cuts.last_mut()
        } else if is_first {
            cuts.first_mut()
        } else {
            None
        };
        match merged {
            Some(into) => {
                into.a_edge = into.a_edge.or(cut.a_edge);
                into.b_edge = into.b_edge.or(cut.b_edge);
            }
            None => cuts.push(cut),
        }
    }

    // The stretches between the cuts, with the stretch of the curve each
    // end may be moved within (`room`), when it is a cut of several.
    let room = rooms(&cuts, (first, last), closed, periodic, period);
    let mut spans: Vec<Span> = Vec::new();
    if closed {
        match cuts.as_slice() {
            [] => {
                let seam = plain(first);
                spans.push((seam, seam, first, first + period, None));
            }
            [first_cut, ..] => {
                let after = cuts.iter().skip(1).chain(std::iter::once(first_cut));
                for (k, (from, to)) in cuts.iter().zip(after).enumerate() {
                    let (end, turn) = if to.t > from.t {
                        (to.t, 0.0)
                    } else {
                        (to.t + period, period)
                    };
                    let ends = room.get(k).zip(room.get((k + 1) % cuts.len()));
                    // A period on, and for a spline that closes without
                    // a period still within its parameters (the end at
                    // its seam then stays where it is).
                    let on = |(lo, hi): Room| {
                        let (lo, hi) = (lo + turn, hi + turn);
                        if periodic {
                            (lo, hi)
                        } else {
                            (lo.max(first).min(last), hi.max(first).min(last))
                        }
                    };
                    let ends = ends.filter(|_| cuts.len() > 1).map(|(&a, &b)| (a, on(b)));
                    spans.push((*from, *to, from.t, end, ends));
                }
            }
        }
    } else {
        for (k, (from, to)) in cuts.iter().zip(cuts.iter().skip(1)).enumerate() {
            let ends = room.get(k).copied().zip(room.get(k + 1).copied());
            spans.push((*from, *to, from.t, to.t, ends));
        }
    }

    for (from, to, t0, t1, ends) in spans {
        let rising = t1 > t0;
        if !rising {
            return Err(Stop::of(NEAR).at(&named));
        }
        // In, on or out per face, by the middle; a stretch along a
        // boundary must be on it at its quarter points as well.
        let at = |k: f64| curve.eval(t0 + (t1 - t0) * k);
        let middle = at(0.5);
        // Outside a face's box is outside the face. Between its ends a
        // stretch crosses the boundary of neither face (where it would,
        // an edge meets the other surface, and that is a cut), so it is
        // out of a face wherever any point of it is: its middle, or an
        // end beyond a face's box (where the box the surfaces were asked
        // in cut the curve, that end is clear of one of the two boxes).
        let clear = |p: Vec3| !(box_a.contains(p, band.apart()) && box_b.contains(p, band.apart()));
        if clear(middle) || clear(from.point) || clear(to.point) {
            continue;
        }
        // Out of either face at the middle is no part of the imprint,
        // whatever the stretch does along the boundary of the other: a
        // curve that leaves a face's edge tangentially (where a fillet's
        // face meets the other side of a sharp edge) stays within the
        // tolerance of that edge for a while beyond the other face too.
        // (Further from either face than its cover is outside it.)
        if !(a.may_hold(fa, middle, tol) && b.may_hold(fb, middle, tol)) {
            continue;
        }
        let mut heres = [Side::On; 2];
        for (outline, here) in [oa, ob].into_iter().zip(heres.iter_mut()) {
            *here = outline
                .side(middle, tol)
                .map_err(|r| Stop::of(r).at(&named))?;
            if *here == Side::Out {
                break;
            }
        }
        if heres.contains(&Side::Out) {
            continue;
        }
        // Where an edge of one body meets an edge of the other, the place
        // is found twice: as the first edge's crossing of the other face's
        // surface, and as the second's crossing of the first face's. Each
        // edge is only within the tolerance of the curve it stands for,
        // so where they run onto a surface at a shallow angle the two
        // places may be further apart than points that are merged. Each
        // is within the tolerance of both edges: it is one vertex.
        let edge_meets_edge = |cut: Cut| {
            move |q: Vec3, known: &Meeting| {
                one_meeting(
                    (a, b),
                    (cut.point, (cut.a_edge, cut.b_edge)),
                    (q, (known.a_edge, known.b_edge)),
                    tol,
                )
            }
        };
        let mut inside = [false, false];
        let mut keep = true;
        for (((solid, face, outline), inside), here) in [(a, fa, oa), (b, fb, ob)]
            .into_iter()
            .zip(inside.iter_mut())
            .zip(heres)
        {
            let side = |p: Vec3| outline.side(p, tol).map_err(|r| Stop::of(r).at(&named));
            if here == Side::Out {
                keep = false;
                break;
            }
            // A stretch that touches the face's boundary without crossing
            // it (it leaves the boundary tangentially, or ends on it) is
            // within the tolerance of the boundary for a while, on the
            // side it is on. Whether a stretch with no sample on the
            // other side is on `towards` (inside or outside) all its
            // length, at seven places: clear of the boundary on that
            // side, within half the tolerance of it (which is on it: the
            // distance at which points are one, and what a traced curve
            // is within of the curve it stands for), or on that side by
            // the sign of its offset from the nearest edge. Never a
            // refusal of its own: what cannot be told is not so.
            let all_along = |towards: Side| {
                (1..8).all(|k| {
                    let p = at(f64::from(k) / 8.0);
                    match outline.side(p, tol) {
                        Ok(found) if found == towards => true,
                        Ok(Side::On) => {
                            outline.within(p, band.same())
                                || outline.inside_by_sign(p, tol) == Some(towards == Side::In)
                        }
                        _ => false,
                    }
                })
            };
            let quarters = [side(at(0.25))?, side(at(0.75))?];
            let mixed = quarters.iter().any(|&q| q != here);
            if quarters.contains(&Side::Out) || (mixed && meeting.tangent) {
                // A curve along which the surfaces only touch divides
                // nothing: where it runs over a face's boundary without
                // a cut there (it is within the tolerance of the surface
                // well past where it leaves it), it is left out. A
                // crossing that leaves the face in that state is refused.
                if meeting.tangent {
                    keep = false;
                    break;
                }
                // Between its cuts a stretch crosses no edge of the face,
                // so one that is clear outside the face somewhere and
                // inside it nowhere is outside it: it leaves the boundary
                // without crossing it (a curve tangent to the boundary
                // where the stretch begins, with a vertex of the other
                // body a few tolerances further on), and is no part of
                // the imprint, like a stretch that is outside at its
                // middle. One that is inside the face somewhere crossed
                // the boundary without a cut, and is refused.
                if here == Side::On && !quarters.contains(&Side::In) && all_along(Side::Out) {
                    keep = false;
                    break;
                }
                return Err(Stop::of(AMBIGUOUS).at(&named));
            }
            // Between its cuts a stretch crosses no edge of the face, so
            // it is either along the boundary (within the tolerance of
            // it everywhere) or inside the face. A place within the
            // tolerance of the boundary says nothing by itself; one
            // clear of it says inside: a chord that cuts a corner of the
            // face a few tolerances from its vertex is inside, and
            // passes within the tolerance of both edges on the way. But a
            // cut can be lost in that band (an edge fitted within the
            // tolerance of its curve meets the surface at a shallow
            // angle more than a tolerance from the meeting curve; a hit
            // is taken to the edge's end), so a stretch that is inside
            // somewhere must be inside by the sign of its offset from
            // the nearest edge wherever it is in the band, at seven
            // places; one that leaves the face there is refused.
            if here == Side::In || quarters.contains(&Side::In) {
                if mixed {
                    for k in 1..8 {
                        let p = at(f64::from(k) / 8.0);
                        match side(p)? {
                            Side::In => {}
                            Side::On if outline.inside_by_sign(p, tol) == Some(true) => {}
                            _ => return Err(Stop::of(AMBIGUOUS).at(&named)),
                        }
                    }
                }
                *inside = true;
            } else {
                // Within the tolerance of the boundary at the middle and
                // at both quarter points: along the boundary, when it
                // ends on it. A stretch along the boundary is a piece of
                // an edge of the face between two vertices of that edge;
                // one that ends at a vertex clear of the boundary is not
                // (it left the boundary on the way, without crossing it),
                // and that end is a sample like the three: outside there
                // is outside, as above; inside there is inside, held to
                // the band as a stretch with a sample inside is.
                let end = |cut: &Cut| -> Option<Side> {
                    // The vertex the end will be, and where it is: a
                    // cut within the merging distance of a vertex is
                    // that vertex, which may be within the tolerance of
                    // the boundary where the cut is not.
                    let (vertex, point) = match vertices.find_with(cut.point, edge_meets_edge(*cut))
                    {
                        Ok(Some(vertex)) => (Some(vertex), *vertices.points.get(vertex)?),
                        Ok(None) => (None, cut.point),
                        Err(_) => return None,
                    };
                    let clear = match outline.side(point, tol) {
                        Ok(Side::On) | Err(_) => return None,
                        Ok(clear) => clear,
                    };
                    // A vertex of an edge of the face is on its boundary
                    // wherever it was merged to: a loose vertex, as far
                    // off its edge as its own tolerance, that is one with
                    // a vertex of the other body beyond it.
                    let of_the_face = vertex.is_some_and(|vertex| {
                        solid.edges_of(face).into_iter().any(|edge| {
                            solid
                                .ends(edge)
                                .is_some_and(|(start, end)| start == vertex || end == vertex)
                        })
                    });
                    (!of_the_face).then_some(clear)
                };
                let leaves = match (end(&from), end(&to)) {
                    (Some(side), None) | (None, Some(side)) => Some(side),
                    (Some(side), Some(other)) if side == other => Some(side),
                    _ => None,
                };
                match leaves {
                    Some(Side::Out) if all_along(Side::Out) => {
                        keep = false;
                        break;
                    }
                    Some(Side::In) if all_along(Side::In) => *inside = true,
                    // Along the boundary: proven all its length, or
                    // measured at its 64ths and its own knots, not taken
                    // at its three places (`along_boundary`); a stretch
                    // on the boundary there and off it elsewhere, with no
                    // cut between, is refused.
                    _ => match along_boundary(outline, curve, &curve_bound, (t0, t1), tol) {
                        Along::Held | Along::Measured => {}
                        Along::Leaves => return Err(Stop::of(AMBIGUOUS).at(&named)),
                    },
                }
            }
        }
        if !keep {
            continue;
        }
        // Faces that go through each other by less than half the
        // tolerance touch, and nothing is imprinted; by twice the
        // tolerance or more they cross, exactly as given; in between they
        // do neither. (The counterpart, for surfaces of different kinds,
        // of the rule for faces on one surface.)
        let mut crossing = !meeting.tangent;
        if crossing {
            let reach = box_a.diagonal().max(box_b.diagonal());
            let mut seen = [Passage::Touch; 3];
            for (k, seen) in [0.25, 0.5, 0.75].into_iter().zip(seen.iter_mut()) {
                let (p, tangent) = curve.derivatives(t0 + (t1 - t0) * k);
                *seen = passage(oa.sheet(), ob.sheet(), p, tangent, reach, tol);
            }
            if seen.contains(&Passage::Crossing) {
                // As given.
            } else if seen.iter().all(|&p| p == Passage::Touch) {
                // A touch along the curve that geometry did not call one:
                // imprinted like any other touch.
                crossing = false;
            } else {
                let thickest = seen.iter().fold(0.0_f64, |most, p| match p {
                    Passage::Lens(depth) => most.max(*depth),
                    _ => most,
                });
                if thickest <= band.same() {
                    continue;
                }
                return Err(Stop::of(NEARLY_TOUCHING).at(&named));
            }
        } else {
            // A curve geometry calls a touch may be two crossings closer
            // together than it tells apart (two cylinders on parallel
            // axes, one inside the other, whose walls cross a
            // hundred-thousandth of a radian apart): the same rule.
            let reach = box_a.diagonal().max(box_b.diagonal());
            let (p, tangent) = curve.derivatives(t0 + (t1 - t0) * 0.5);
            if let Passage::Lens(depth) = passage(oa.sheet(), ob.sheet(), p, tangent, reach, tol)
                && depth > band.same()
            {
                return Err(Stop::of(NEARLY_TOUCHING).at(&named));
            }
        }
        // A stretch along which the faces only touch, inside both by its
        // samples, with an end clear outside one of them: between its
        // cuts a stretch crosses no edge of either face, so this one has
        // crossed that face's border where the border's cut was lost. An
        // edge that crosses a curve of touch only touches the other
        // surface there, and a spline edge's touch stands where the
        // spline comes nearest, many tolerances along it and off the
        // curve (docs/design/booleans.md › *A tangent edge across a spline
        // border*); it is taken onto the curve only on the touched face's
        // border, or where the result keeps both faces (`edge_cuts`). So
        // the curve is cut where the other face's edges cross it (those
        // lie in the touched surface, and their touches fall on the
        // curve) and not where this face's do: random design 108069, a
        // circle kept from where one torus crosses it to where it does
        // again, 0.0115 past the border of the face it touches along at
        // either end. Such a stretch is no part of the imprint as it is:
        // the curves cut into the faces cross it without a vertex. Where
        // the result does not keep both faces there (a union, the one
        // touching the other from within it) the curve divides nothing,
        // and the stretch is left out, as one whose samples show it
        // running over a border is (above). Where the result keeps both
        // the curve is an edge of it, whose cuts are taken onto it
        // (`corner::kept_both`); a stretch that still ends outside a face
        // there, or whose sides cannot be read, stands as before.
        if !crossing
            && inside == [true, true]
            && [oa, ob]
                .into_iter()
                .any(|face| clear_outside(face, from.point) || clear_outside(face, to.point))
            && kept.is_some_and(|kept| {
                super::corner::keeps_both(a.operand, oa, ob, middle, kept, tol) == Some(false)
            })
        {
            continue;
        }
        let start = vertices
            .find_or_add_with(from.point, edge_meets_edge(from))
            .map_err(|s| s.at(&named))?;
        let end = vertices
            .find_or_add_with(to.point, edge_meets_edge(to))
            .map_err(|s| s.at(&named))?;
        // A stretch from a vertex back to itself is a loop when it goes
        // somewhere on the way: the whole of a closed curve, or a curve
        // that begins and ends in one place.
        let whole = closed && cuts.len() <= 1;
        let looped = middle.distance(from.point) >= vertices.guard;
        if start == end && !(whole || looped) {
            return Err(Stop::of(NEAR).at(&named));
        }
        for (vertex, cut) in [(start, &from), (end, &to)] {
            let meeting: &mut Meeting = vertices.meetings.get_mut(vertex).ok_or(Stop::of(LOST))?;
            meeting.a_edge = meeting.a_edge.or(cut.a_edge);
            meeting.b_edge = meeting.b_edge.or(cut.b_edge);
            meeting.a_face = meeting.a_face.or(Some(face_id(fa)));
            meeting.b_face = meeting.b_face.or(Some(face_id(fb)));
            // The edges of both faces this vertex is on, away from their
            // ends, are split there.
            let Some(&point) = vertices.points.get(vertex) else {
                return Err(Stop::of(LOST));
            };
            split_edges_at(a, fa, (vertex, point), tol, &mut sections.splits_a)?;
            split_edges_at(b, fb, (vertex, point), tol, &mut sections.splits_b)?;
        }
        // The edge runs between its vertices: where several cuts were
        // one, the vertex is one of their points (or a vertex of an
        // operand there), and the curve is taken to where it comes
        // nearest that point, not to the parameter of whichever cut came
        // first along it. A cut found where an edge runs onto a surface
        // it is nearly tangent to is placed only to a fraction of the
        // tolerance along the edge; a curve that ran on past its vertex
        // by that much would leave the face it bounds and come back.
        let range = match ends {
            Some((at_start, at_end)) => {
                let guard = vertices.guard;
                let point = |v: usize| vertices.points.get(v).copied().ok_or(Stop::of(LOST));
                let s = nearest_to_vertex(curve, (from, t0), at_start, point(start)?, guard);
                let e = nearest_to_vertex(curve, (to, t1), at_end, point(end)?, guard);
                if s < e { (s, e) } else { (t0, t1) }
            }
            None => (t0, t1),
        };
        sections.stretches.push(Stretch {
            curve: curve.clone(),
            range,
            start,
            end,
            fa,
            fb,
            inside_a: inside.first().copied().unwrap_or(false),
            inside_b: inside.get(1).copied().unwrap_or(false),
            crossing,
        });
    }
    Ok(())
}

/// Splits the edges of `face` of `solid` that the merged vertex at `point`
/// lies on, away from their ends: a stretch that ends there divides them.
/// (Only the edges near the vertex are looked at: a face may have a
/// thousand.)
fn split_edges_at(
    solid: &Solid,
    face: usize,
    (vertex, point): (usize, Vec3),
    tol: f64,
    splits: &mut BTreeMap<EdgeId, BTreeSet<usize>>,
) -> Result<(), Stop> {
    let outline = solid.outline(face)?;
    for (l, k) in outline.pieces_near(point, tol) {
        let id = solid
            .body
            .faces
            .get(face)
            .and_then(|f| f.loops.iter().filter_map(|&id| solid.body.loop_(id)).nth(l))
            .and_then(|loop_| loop_.coedges.get(k))
            .map(|coedge| coedge.edge)
            .ok_or(Stop::of(LOST))?;
        let (Some(edge), Some(ends)) = (solid.body.edge(id), solid.ends(id)) else {
            return Err(Stop::of(LOST));
        };
        if vertex != ends.0
            && vertex != ends.1
            && locate(&edge.curve, edge.range, point, tol).is_some()
        {
            splits.entry(id).or_default().insert(vertex);
        }
    }
    Ok(())
}

/// A box that holds a stretch: its ends, a piece of a circle or an
/// ellipse counted as the whole of it, a piece of a spline by the control
/// points of that piece.
fn stretch_box(stretch: &Stretch, from: Vec3, to: Vec3) -> Bbox3 {
    match &stretch.curve {
        Curve3::Nurbs(spline) => match spline.hull_points(stretch.range) {
            Some(points) => {
                let mut bx = Bbox3::from_points(points);
                bx.add(from);
                bx.add(to);
                bx
            }
            None => piece_box(&stretch.curve, stretch.range, from, to),
        },
        curve => piece_box(curve, stretch.range, from, to),
    }
}

/// Cuts each stretch where another stretch on one of its two faces, lying
/// along it, ends between its ends: two stretches that run over each other
/// between different vertices are one curve with two vertices on it.
///
/// Two stretches on one face run along each other only where two faces of
/// the other body meet that face along one curve, and with manifold
/// operands that touch themselves nowhere that curve lies along the edge
/// the two faces share, so both stretches end where that edge's ends, or
/// the face's edges, cut it: at the same vertices, and one arc is made of
/// both (`Arcs::find_or_add`). An operand whose wall thins to nothing
/// (decided 2026-10-18: a hole or a groove whose wall is tangent to the
/// plate's side along a line) is the exception: its two faces touch along
/// the line without an edge, and the rims of the groove's wall touch the
/// side at the line's ends, inside the side. A face of the other body
/// through that line (the plane of a cut that holds it) meets the groove's
/// wall in a stretch that ends at the rims, and meets the side in one that
/// runs on past them, cut only by the side's own edges: the first lay over
/// the middle of the second, two arcs between different vertices, and the
/// face's outline and the groove's loop ran over each other there (random
/// design 122490, refused by the boolean's own check as *"loop 10 of face
/// 10 is not a simple closed curve: it runs over loop 11 of the face"*).
/// Cut at the first one's ends, the second's piece between them is the
/// same arc as the first, the edge of zero angle along which the side and
/// the groove's wall meet in the result.
///
/// A stretch lies along another when a point of it at a quarter, half or
/// three quarters of its parameters is within the tolerance of the other's
/// curve, strictly between that one's parameters; its end counts when it
/// is within the tolerance of the other's curve, strictly between its
/// parameters, and further than the guard from both its ends (nearer, it
/// would have been merged with an end, or refused as two points too near).
/// A stretch that only touches another (a circle a plane cuts from a hole
/// tangent to the plate's side, beside the line it cuts from the side) is
/// not along it and cuts nothing (docs/design/booleans.md › *A plane cut
/// the boolean's own check refused as an invalid body*: such a touch is
/// told in the regions). The edges of the stretch's two faces that a cut
/// lies on are split there as at any end of a stretch. Where no stretch
/// lies along another between different vertices, nothing changes: the
/// stretches, their order and every bit of them are as they were.
fn junctions(
    a: &Solid,
    b: &Solid,
    vertices: &Vertices,
    tol: f64,
    sections: &mut Sections,
) -> Result<(), Stop> {
    if sections.stretches.len() < 2 {
        return Ok(());
    }
    let point = |vertex: usize| vertices.points.get(vertex).copied().ok_or(Stop::of(LOST));
    let guard = vertices.guard;
    // Per face of either operand: its stretches, in order; and each
    // stretch's box.
    let mut on_a: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    let mut on_b: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    let mut boxes = Vec::with_capacity(sections.stretches.len());
    for (index, stretch) in sections.stretches.iter().enumerate() {
        on_a.entry(stretch.fa).or_default().push(index);
        on_b.entry(stretch.fb).or_default().push(index);
        boxes.push(stretch_box(
            stretch,
            point(stretch.start)?,
            point(stretch.end)?,
        ));
    }
    // Strictly between the ends of `stretch`, by its parameter.
    let within = |stretch: &Stretch, p: Vec3| {
        locate(&stretch.curve, stretch.range, p, tol)
            .filter(|&t| t > stretch.range.0 && t < stretch.range.1)
    };
    // Per stretch (by index): the cuts on it, in order along it.
    let mut found: BTreeMap<usize, Vec<(f64, usize)>> = BTreeMap::new();
    for (index, stretch) in sections.stretches.iter().enumerate() {
        let (Some(here), from, to) = (boxes.get(index), point(stretch.start)?, point(stretch.end)?)
        else {
            return Err(Stop::of(LOST));
        };
        let mut stops: Vec<(f64, usize)> = Vec::new();
        let others = on_a
            .get(&stretch.fa)
            .into_iter()
            .flatten()
            .chain(on_b.get(&stretch.fb).into_iter().flatten());
        for &other in others {
            let (Some(along), Some(there)) = (sections.stretches.get(other), boxes.get(other))
            else {
                return Err(Stop::of(LOST));
            };
            if other == index || !here.meets(there, tol) {
                continue;
            }
            let lies_along = [0.25, 0.5, 0.75].into_iter().any(|k| {
                let t = along.range.0 + (along.range.1 - along.range.0) * k;
                within(stretch, along.curve.eval(t)).is_some()
            });
            if !lies_along {
                continue;
            }
            for vertex in [along.start, along.end] {
                if vertex == stretch.start || vertex == stretch.end {
                    continue;
                }
                let p = point(vertex)?;
                if p.distance(from) <= guard || p.distance(to) <= guard {
                    continue;
                }
                if let Some(t) = within(stretch, p) {
                    stops.push((t, vertex));
                }
            }
        }
        if stops.is_empty() {
            continue;
        }
        stops.sort_by(|p, q| p.0.total_cmp(&q.0).then(p.1.cmp(&q.1)));
        stops.dedup_by_key(|stop| stop.1);
        // Two cuts closer together than the guard, or in one place along
        // the curve, are two points the tolerance cannot tell apart.
        for pair in stops.windows(2) {
            if let [(t0, v0), (t1, v1)] = pair
                && (t1 <= t0 || point(*v0)?.distance(point(*v1)?) <= guard)
            {
                return Err(Stop::of(NEAR).at(&[a.name(stretch.fa), b.name(stretch.fb)]));
            }
        }
        found.insert(index, stops);
    }
    if found.is_empty() {
        return Ok(());
    }
    cut_at(a, b, vertices, tol, sections, &found)
}

/// Cuts the stretches of `found` (by index) at the vertices given for
/// each, in order along it (the parameter on its curve, the vertex), and
/// splits the edges of its two faces that such a vertex lies on, as at
/// any end of a stretch. The pieces keep the stretch's faces and what was
/// read of it (inside or along either face, crossing or touching); the
/// other stretches, and the order of all of them, stay as they were.
fn cut_at(
    a: &Solid,
    b: &Solid,
    vertices: &Vertices,
    tol: f64,
    sections: &mut Sections,
    found: &BTreeMap<usize, Vec<(f64, usize)>>,
) -> Result<(), Stop> {
    let point = |vertex: usize| vertices.points.get(vertex).copied().ok_or(Stop::of(LOST));
    let old = std::mem::take(&mut sections.stretches);
    let mut stretches = Vec::with_capacity(old.len() + found.len());
    for (index, stretch) in old.into_iter().enumerate() {
        let Some(stops) = found.get(&index) else {
            stretches.push(stretch);
            continue;
        };
        for &(_, vertex) in stops {
            let p = point(vertex)?;
            split_edges_at(a, stretch.fa, (vertex, p), tol, &mut sections.splits_a)?;
            split_edges_at(b, stretch.fb, (vertex, p), tol, &mut sections.splits_b)?;
        }
        let mut at = (stretch.range.0, stretch.start);
        for &(t, vertex) in stops
            .iter()
            .chain(std::iter::once(&(stretch.range.1, stretch.end)))
        {
            stretches.push(Stretch {
                curve: stretch.curve.clone(),
                range: (at.0, t),
                start: at.1,
                end: vertex,
                fa: stretch.fa,
                fb: stretch.fb,
                inside_a: stretch.inside_a,
                inside_b: stretch.inside_b,
                crossing: stretch.crossing,
            });
            at = (t, vertex);
        }
    }
    sections.stretches = stretches;
    Ok(())
}

/// How many times [`along_rims`] goes through the stretches at most: a
/// cut splits the edges of the stretch's other face too, and another
/// stretch may run along one of those.
const RIM_ROUNDS: usize = 8;

/// How far, in tolerances, the middle of a stretch may be from a piece of
/// an edge between its two vertices and still have that piece taken as
/// the one it runs along ([`rim_piece`]): the imprint takes an arc within
/// one tolerance of the middle (`Arcs::find_or_add`), of the edge or of
/// one the edge's piece was merged with, itself within a tolerance of
/// that piece's middle. Wider than both together, so that [`along_rims`]
/// leaves alone every stretch the imprint would fit to a piece.
const RIM_NEAR: f64 = 4.0;

/// The places an edge is divided at, in order along it: its start, the
/// vertices it is split at (`splits`), its end, each with its parameter,
/// as `super::split_edges` will divide it. A vertex not found on the edge
/// is left out (the imprint refuses it).
fn edge_stops(
    solid: &Solid,
    id: EdgeId,
    splits: &BTreeMap<EdgeId, BTreeSet<usize>>,
    vertices: &Vertices,
    tol: f64,
) -> Option<Vec<(f64, usize)>> {
    let edge = solid.body.edge(id)?;
    let (start, end) = solid.ends(id)?;
    let mut stops = Vec::new();
    for &vertex in splits.get(&id).into_iter().flatten() {
        let point = *vertices.points.get(vertex)?;
        if let Some(t) = locate(&edge.curve, edge.range, point, tol) {
            stops.push((t, vertex));
        }
    }
    stops.sort_by(|p, q| p.0.total_cmp(&q.0));
    stops.insert(0, (edge.range.0, start));
    stops.push((edge.range.1, end));
    Some(stops)
}

/// Whether a piece of an edge of `face`, between two places the edge is
/// divided at with none between them ([`edge_stops`]), runs from one of
/// the two vertices to the other past `middle` (within [`RIM_NEAR`]
/// tolerances of it): the piece of the face's boundary a stretch between
/// those vertices with that middle runs along.
fn rim_piece(
    solid: &Solid,
    face: usize,
    splits: &BTreeMap<EdgeId, BTreeSet<usize>>,
    vertices: &Vertices,
    (start, end): (usize, usize),
    middle: Vec3,
    tol: f64,
) -> Result<bool, Stop> {
    let outline = solid.outline(face)?;
    for (l, k) in outline.pieces_near(middle, RIM_NEAR * tol) {
        let id = solid
            .body
            .faces
            .get(face)
            .and_then(|f| f.loops.iter().filter_map(|&id| solid.body.loop_(id)).nth(l))
            .and_then(|loop_| loop_.coedges.get(k))
            .map(|coedge| coedge.edge)
            .ok_or(Stop::of(LOST))?;
        let Some(edge) = solid.body.edge(id) else {
            return Err(Stop::of(LOST));
        };
        let stops = edge_stops(solid, id, splits, vertices, tol).ok_or(Stop::of(LOST))?;
        for pair in stops.windows(2) {
            if let [(t0, v0), (t1, v1)] = pair
                && ((*v0 == start && *v1 == end) || (*v0 == end && *v1 == start))
                && locate(&edge.curve, (*t0, *t1), middle, RIM_NEAR * tol).is_some()
            {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// Cuts each stretch that runs along the boundary of one of its faces
/// where a vertex of that boundary lies on it between its ends: a stretch
/// along an edge is the pieces of that edge, vertex by vertex.
///
/// A stretch along a face's boundary (within the tolerance of it at its
/// middle and quarter points, `clip`) is a piece of an edge of the face,
/// and the imprint holds it to that: the arc between its two vertices
/// must be one of the arcs the face's edges were split into
/// (`super::run`), or the boolean is refused, *"an imprinted curve that
/// does not fit the edges it should coincide with"*. The curve of two
/// faces is cut where an edge of either meets the other's surface and
/// where it ends, nowhere else (`clip`). But the edge it runs along is
/// split at every vertex found on it, by any pair of faces: where a face
/// of the other body that is neither of the two meets it. That vertex is
/// then on the stretch, between its ends, without having cut it, and the
/// stretch spans two pieces of the edge and is neither. Three ways it
/// comes about, all met in random designs (fuzz run 46334163526; the
/// records are in the workshop's `plan/imprint-fit/RECORDS.md`,
/// docs/design/booleans.md › *A stretch along an edge that is split
/// between its ends*):
///
/// - The other body touches itself there (a wall that thins to nothing,
///   accepted since 2026-10-18): a pocket's round wall tangent to the
///   body's own flat face in a point or along a line, and the first
///   body's edge, lying in that flat face, passes through the touch. The
///   edge meets the round wall there (a vertex, of the pair with the
///   round wall); the curve of the edge's face and the flat face, along
///   the edge, has no cut there, since the round wall is neither.
/// - Two edges of the two bodies lie on each other, and so do all four
///   faces beside them along that one curve (a body against the piece
///   that was cut from it): each pair's own curve is traced on its own,
///   and a closed traced curve starts wherever its trace did, a vertex of
///   that pair alone, which splits the edges for the other three.
/// - An edge that is not found lying on the other surface by its five
///   samples, nor crossing it, next to one that is: the vertex between
///   the two is no cut of the curve that runs along both.
///
/// So: a stretch that is along a face's boundary, and for which that face
/// has no piece of an edge from one of its vertices to the other past
/// its middle ([`rim_piece`]: the state the imprint refuses), is cut at
/// every vertex of the face's edges near it (their ends and the vertices
/// they are split at) that lies within the tolerance of its curve,
/// strictly between its parameters and further than the guard from both
/// its ends (nearer, it would have been merged with an end, or refused
/// as two points too near). The edges of its two faces are split at each
/// cut as at any end of a stretch (`cut_at`), which may split an edge
/// another stretch runs along: the stretches are gone through again
/// until none is cut, [`RIM_ROUNDS`] times at most. Cuts in one place
/// along the curve, or within the guard of one another, leave the stretch
/// as it was. Whether the pieces then fit is the imprint's to say, as
/// before: nothing is accepted here, and a stretch the imprint would fit
/// to a piece of an edge as it is, is never cut. Where no stretch is in
/// that state nothing changes: the stretches, their order and every bit
/// of them are as they were.
pub(super) fn along_rims(
    a: &Solid,
    b: &Solid,
    vertices: &Vertices,
    tol: f64,
    sections: &mut Sections,
) -> Result<(), Stop> {
    let point = |vertex: usize| vertices.points.get(vertex).copied().ok_or(Stop::of(LOST));
    let guard = vertices.guard;
    for _ in 0..RIM_ROUNDS {
        // Per stretch (by index): the cuts on it, in order along it.
        let mut found: BTreeMap<usize, Vec<(f64, usize)>> = BTreeMap::new();
        for (index, stretch) in sections.stretches.iter().enumerate() {
            if stretch.inside_a && stretch.inside_b {
                continue;
            }
            let (from, to) = (point(stretch.start)?, point(stretch.end)?);
            let middle = stretch
                .curve
                .eval(0.5 * (stretch.range.0 + stretch.range.1));
            let ends = (stretch.start, stretch.end);
            let mut stops: Vec<(f64, usize)> = Vec::new();
            let mut here: Option<Bbox3> = None;
            for (solid, face, inside, splits) in [
                (a, stretch.fa, stretch.inside_a, &sections.splits_a),
                (b, stretch.fb, stretch.inside_b, &sections.splits_b),
            ] {
                if inside || rim_piece(solid, face, splits, vertices, ends, middle, tol)? {
                    continue;
                }
                let held = here.get_or_insert_with(|| stretch_box(stretch, from, to));
                for id in solid.edges_near(face, |edge| edge.meets(held, tol)) {
                    let (start, end) = solid.ends(id).ok_or(Stop::of(LOST))?;
                    let split = splits.get(&id).into_iter().flatten().copied();
                    for vertex in [start, end].into_iter().chain(split) {
                        if vertex == stretch.start || vertex == stretch.end {
                            continue;
                        }
                        let p = point(vertex)?;
                        if p.distance(from) <= guard || p.distance(to) <= guard {
                            continue;
                        }
                        let at = locate(&stretch.curve, stretch.range, p, tol)
                            .filter(|&t| t > stretch.range.0 && t < stretch.range.1);
                        if let Some(t) = at {
                            stops.push((t, vertex));
                        }
                    }
                }
            }
            if stops.is_empty() {
                continue;
            }
            stops.sort_by(|p, q| p.0.total_cmp(&q.0).then(p.1.cmp(&q.1)));
            stops.dedup_by_key(|stop| stop.1);
            let mut apart = true;
            for pair in stops.windows(2) {
                if let [(t0, v0), (t1, v1)] = pair
                    && (t1 <= t0 || point(*v0)?.distance(point(*v1)?) <= guard)
                {
                    apart = false;
                }
            }
            if apart {
                found.insert(index, stops);
            }
        }
        if found.is_empty() {
            return Ok(());
        }
        cut_at(a, b, vertices, tol, sections, &found)?;
    }
    Ok(())
}

/// Whether the piece of `stretch`'s curve it runs over is within the
/// tolerance of the piece of `curve` over `range`, an arc of a face's
/// boundary between the stretch's two vertices, at seven places (the
/// eighths of its parameters, where `clip` holds a stretch along a
/// boundary): the stretch is that arc. Held to the arc itself, not to
/// whatever piece of the face's boundary is nearest (the review of
/// 2026-12-01).
pub(super) fn along_arc(curve: &Curve3, range: (f64, f64), stretch: &Stretch, tol: f64) -> bool {
    let (t0, t1) = stretch.range;
    (1..8).all(|k| {
        let p = stretch.curve.eval(t0 + (t1 - t0) * f64::from(k) / 8.0);
        locate(curve, range, p, tol).is_some()
    })
}

/// The parameters along a curve that the end of a stretch at a cut may be
/// moved to: from halfway to the cut before to halfway to the cut after
/// (or to where the curve starts or ends), so that it never passes a
/// neighbouring cut and the two stretches that share a cut move their ends
/// alike.
type Room = (f64, f64);

/// A stretch between two cuts: the cuts, the parameters it runs between,
/// and the room of each end.
type Span = (Cut, Cut, f64, f64, Option<(Room, Room)>);

/// [`Room`] per cut, in the order of `cuts`. Round a closed curve the cut
/// before the first is the last, a period back; a closed curve that is not
/// periodic (a spline) is not left. A closed curve with one cut gets no
/// neighbours (the stretch is the whole loop, from the cut back to it,
/// and its ends are not moved: `clip` passes no room for it).
fn rooms(
    cuts: &[Cut],
    (first, last): (f64, f64),
    closed: bool,
    periodic: bool,
    period: f64,
) -> Vec<Room> {
    let n = cuts.len();
    let t = |k: usize| cuts.get(k).map(|c| c.t);
    (0..n)
        .filter_map(|k| {
            let here = t(k)?;
            let before = match k.checked_sub(1) {
                Some(j) => t(j),
                None if closed && n > 1 => t(n - 1).map(|b| b - period),
                None => None,
            };
            let after = match t(k + 1) {
                Some(a) => Some(a),
                None if closed && n > 1 => t(0).map(|a| a + period),
                None => None,
            };
            let lo = before.map_or(first, |b| 0.5 * (b + here));
            let hi = after.map_or(last, |a| 0.5 * (here + a));
            let (lo, hi) = if periodic {
                (lo, hi)
            } else {
                (lo.max(first), hi.min(last))
            };
            Some((lo.min(here), hi.max(here)))
        })
        .collect()
}

/// The parameter within `room` at which `curve` comes nearest `vertex`,
/// for the end of a stretch at `cut` (its parameter `at`, which may be the
/// cut's a period on): `at` itself when the vertex is the cut's own point,
/// or when no point of the curve there is nearer to it.
///
/// The room is a stretch of parameters, not of space: a traced curve that
/// returns near the vertex further along (a loop, a curve that crosses
/// itself) may come nearer to it there. The nearer point is taken only on
/// the same passage, where the curve stays within `guard` of the vertex
/// between it and the cut (as [`ends_at_places`] tells a place found at an
/// end of the curve).
fn nearest_to_vertex(
    curve: &Curve3,
    (cut, at): (Cut, f64),
    room: Room,
    vertex: Vec3,
    guard: f64,
) -> f64 {
    // Exactly the same point: the vertex was made from this cut (or
    // happens to be its point to the last bit), and the stretch is left as
    // it was before ends were moved, bit for bit.
    if vertex == cut.point {
        return at;
    }
    let here = curve.eval(at).distance(vertex);
    match nearest(curve, room, vertex) {
        Some((t, d))
            if d < here && t.is_finite() && curve.eval(0.5 * (at + t)).distance(vertex) < guard =>
        {
            t
        }
        _ => at,
    }
}

/// Whether two faces' surfaces are provably on one surface, and if so
/// whether their normals agree there: spline surfaces that are each
/// exactly a profile turned about one axis, turned the same way, the
/// profiles one curve (`craft3d_geom::swept`: to rounding, the bound a
/// trillionth of the nets' largest coordinate), the bound held to a
/// sixteenth of the tolerance (a part far from the origin, whose rounding
/// comes near the tolerance, goes the ordinary way). `None` where that is
/// not proven.
///
/// Asked only of two faces that both pinch to a point ([`both_poles`]),
/// where the march cannot be asked (its steps crowd into the cusp: 13 s to
/// 21 minutes). Two faces without a pole are met as before, by the march
/// and `coincide`'s samples: answered as one surface there, two pieces of
/// one spindle surface let a fillet's boolean go on to two coaxial
/// spindle rounds 0.128 apart, whose march asked 85 million units twice
/// in one build where the march's own refusal of the first pair cost 2
/// million (random design 20795747, candidate z's Gate, 2026-12-08;
/// docs/design/booleans.md › *Faces on one surface of revolution*).
pub(super) fn one_surface(a: &Surface, b: &Surface, tol: f64) -> Option<bool> {
    if !both_poles(a, b) {
        return None;
    }
    let (Surface::Nurbs(a), Surface::Nurbs(b)) = (a, b) else {
        return None;
    };
    let (a, b) = (swept(a)?, swept(b)?);
    let bound = a.bound().max(b.bound());
    if !bound.is_finite() || bound > tol / 16.0 {
        return None;
    }
    same_surface(&a, &b)
}

/// Whether both surfaces pinch to a point somewhere (a border of a spline
/// net that is one point, `craft3d_geom::pole::poles`): the tip of a face
/// revolved from a curve that reaches the axis, the top of a dome.
pub(super) fn both_poles(a: &Surface, b: &Surface) -> bool {
    !craft3d_geom::pole::poles(a).is_empty() && !craft3d_geom::pole::poles(b).is_empty()
}

/// Whether both faces pinch to a point and at least one of them pinches
/// in a cusp (`craft3d_geom::pole::cusp`: it leaves its pole along one
/// line: the halves of a circle that touches the axis, revolved since
/// 2026-12-07, and an arc that ends on the axis along it or a spline that
/// leaves the axis along it, revolved before). Such a pair is held to a
/// bound of its own ([`POLE_PAIR_WORK`]) and left to the section by the
/// helpers.
///
/// **The invariant.** Where neither face of a pair has a cusp, the pair is
/// met as `main` meets it, with no bound of its own and met ahead by the
/// helpers, to the bit and to the unit; but where the two are proven one
/// surface of revolution ([`one_surface`]) or a plane through the axis
/// meets such a face only at its pole ([`pole_touch`]), which `main`
/// marches for minutes and refuses. Held by
/// `boolean_pole_pairs.rs` › `domes_tilted_as_main_builds_them` (the units
/// `main` prints) and the probe beside it; measured by one probe file on
/// both, the same 52 lines for the domes (docs/design/booleans.md › *Fifty
/// million, on pairs with a cusp only*). Until 2026-12-08 every pair of
/// faces that both pinch was held to a bound, which refused domes and
/// itself tilted a degree or two that `main` builds (135 million units, the
/// review's round seven).
pub(super) fn cusp_pair(a: &Surface, b: &Surface) -> bool {
    both_poles(a, b) && (craft3d_geom::pole::has_cusp(a) || craft3d_geom::pole::has_cusp(b))
}

/// The work on the ledger (`craft3d_geom::allowance::asked`) that meeting
/// two faces which both pinch to a point, one of them in a cusp
/// ([`cusp_pair`]), may ask for: fifty million units, counted in the
/// pair's meet. What it stands on (release, the Strix, 2026-12-08;
/// docs/design/booleans.md › *Fifty million, on pairs with a cusp only*):
/// the design's horn sector joined with itself tilted about a line through
/// its base is built at 3° to 10°, its meet asking 36.9 million at 3° down
/// to 20.8 million at 10° (`boolean_pole_pairs.rs` › `horns_tilted_probe`),
/// as `main` (573ed8b9) builds the same sector drawn as two arcs, to the
/// bit. Tilted 0.5° to 2.9° it is refused at the bound in 7 to 10 s, where
/// `main` refuses it after 440 million units and more and 30 s or more; about
/// its pole every tilt from 1° is refused at the bound, where `main`
/// refuses it after billions of units and minutes. So the bound is a
/// third over the dearest horn pair that builds, and a pair with a cusp
/// that would need more is refused, where `main` goes on. The meet stops
/// within a few hundred units of the bound (the march's polls, and the
/// charts' before they are drawn). Pairs of faces with no cusp (domes,
/// spheres, lemons, cones' tips) have no bound of their own and are met as
/// on `main`.
pub const POLE_PAIR_WORK: u64 = 50_000_000;

/// Why two faces that both have a pole and reached [`POLE_PAIR_WORK`] are
/// not met.
pub(super) const POLES_DEAR: Reason = "the faces named each pinch to a point (as a face revolved from a curve that reaches the axis does at the axis), are not known to lie on one surface, and the curves in which they meet were not found, or they cross at too shallow an angle near their points; copies of such a part turned about its own axis of revolution lie on one surface and are joined, and a profile clear of the axis has no such point";

/// How a plane through the axis of a face proven a surface of revolution
/// (`craft3d_geom::swept`, the bound of the proof at most a sixteenth of
/// the tolerance) meets that face, where the face's turn keeps clear of
/// both half-planes of the plane by more than [`CLEAR_OF_THE_PLANE`]
/// (radians) and its profile reaches the axis only at its ends: only at
/// its poles, where the profile's ends turn on the axis. A point of the
/// face off the axis lies in the half-plane of its angle, which is not
/// one of the plane's; a point on the axis is a point of the profile at
/// distance nil, which only its ends are (every span of the profile has a
/// control point off the axis, every inner knot one that counts there;
/// the control points are on the face's side of the axis). The face lies
/// on one side of the plane, so these are points where the two touch.
/// `None` where that is not proven, or the face has no pole (where they do
/// not meet at all, the face may still come within the tolerance of the
/// plane).
pub(super) fn pole_touch(a: &Surface, b: &Surface, tol: f64) -> Option<SurfaceMeeting> {
    let (plane, face) = match (a, b) {
        (Surface::Plane(plane), face) | (face, Surface::Plane(plane)) => (plane, face),
        _ => return None,
    };
    let Surface::Nurbs(net) = face else {
        return None;
    };
    let Some(craft3d_geom::swept::Swept::Revolution(r)) = swept(net) else {
        return None;
    };
    let bound = r.bound;
    if !(bound.is_finite() && bound <= tol / 16.0) {
        return None;
    }
    // The axis in the plane.
    let (origin, normal) = (plane.frame().origin(), plane.frame().z());
    let reach = r
        .profile
        .iter()
        .map(|&(rho, height, _)| rho.abs() + height.abs())
        .fold(0.0_f64, f64::max);
    let off = (r.point - origin).dot(normal).abs() + normal.dot(r.direction).abs() * reach;
    if off.is_nan() || off > bound {
        return None;
    }
    // The plane's half-planes at angles `phi` and `phi + pi` from where the
    // face's turn starts, both clear of the turn `0..sweep`.
    let across = normal.cross(r.direction).normalized()?;
    let side = r.direction.cross(r.reference);
    let phi = craft3d_math::Portable::patan2(across.dot(side), across.dot(r.reference));
    let clear = |angle: f64| {
        let at = angle.rem_euclid(std::f64::consts::TAU);
        at > r.sweep + CLEAR_OF_THE_PLANE && at < std::f64::consts::TAU - CLEAR_OF_THE_PLANE
    };
    if !(clear(phi) && clear(phi + std::f64::consts::PI)) {
        return None;
    }
    // On the axis only at the profile's ends: on the face's side of the
    // axis, a control point off it in every span and at every inner knot.
    let (degree, knots, profile) = (r.degree, &r.knots, &r.profile);
    let n = profile.len();
    if degree == 0 || knots.len() != n.checked_add(degree)?.checked_add(1)? {
        return None;
    }
    if profile
        .iter()
        .any(|&(rho, _, _)| rho.is_nan() || rho < -bound)
    {
        return None;
    }
    let off_axis = |from: usize, to: usize| {
        (from..=to).any(|i| profile.get(i).is_some_and(|&(rho, _, _)| rho > bound))
    };
    let (start, end) = (*knots.get(degree)?, *knots.get(n)?);
    for i in degree..n {
        let (low, high) = (*knots.get(i)?, *knots.get(i + 1)?);
        if high > low && !off_axis(i - degree, i) {
            return None;
        }
        // An inner knot: the basis functions not nil there are those of
        // `i + 1 - degree ..= i + 1 - multiplicity`.
        if high > start && high < end && knots.get(i + 2) != Some(&high) {
            let multiplicity = knots.iter().filter(|&&k| k == high).count();
            if multiplicity > degree {
                return None;
            }
            if !off_axis(
                (i + 1).checked_sub(degree)?,
                (i + 1).checked_sub(multiplicity)?,
            ) {
                return None;
            }
        }
    }
    let points: Vec<Vec3> = craft3d_geom::pole::poles(face)
        .into_iter()
        .map(|pole| pole.point)
        .collect();
    if points.is_empty() {
        return None;
    }
    Some(SurfaceMeeting::Meets(craft3d_geom::intersect::Meeting {
        curves: Vec::new(),
        points,
    }))
}

/// How far, in radians, the turn of a face must keep from a plane through
/// its axis for [`pole_touch`]: then the face is within the tolerance of
/// the plane only within sixteen tolerances of the axis.
const CLEAR_OF_THE_PLANE: f64 = 1.0 / 16.0;

/// How far apart two faces on surfaces of one kind are where they are over
/// each other: the greatest distance from a place on the boundary of
/// either (or, without a boundary, on it) that is in or on the other face
/// to the other's surface. `None` when no such place was found.
fn gap(a: (&Outline, &Bbox3), b: (&Outline, &Bbox3), tol: f64) -> Result<Option<f64>, Stop> {
    let band = Band::of(tol);
    let mut widest: Option<f64> = None;
    for ((own, _), (other, other_box)) in [(a, b), (b, a)] {
        let mut places: Vec<Vec3> = Vec::new();
        for seg in own.loops.iter().flatten() {
            places.extend([seg.a, seg.at(0.25), seg.at(0.5), seg.at(0.75), seg.b]);
        }
        if own.loops.is_empty() {
            places = own
                .interior_points(tol, band.joined(), 4)
                .map_err(Stop::of)?;
        }
        for p in places {
            // Outside the other face's box it is not over that face.
            if !other_box.contains(p, band.apart()) {
                continue;
            }
            let Some(distance) = signed_distance(other.sheet(), p).map(f64::abs) else {
                continue;
            };
            // Further than this they are plainly apart here.
            if distance >= band.apart() {
                continue;
            }
            let foot = onto(other.sheet(), p).ok_or(Stop::of(LOST))?;
            if other.side(foot, tol).map_err(Stop::of)? != Side::Out {
                widest = Some(widest.map_or(distance, |w: f64| w.max(distance)));
            }
        }
    }
    Ok(widest)
}

/// True when everything in the hull is on one side of the surface, more
/// than `margin` away from it: a face in the hull cannot meet a face on
/// the surface.
fn clear_of(sheet: Sheet, hull: &Hull, margin: f64) -> bool {
    if let Surface::Plane(plane) = sheet.surface {
        // Flat: how far the hull reaches along the normal says it exactly.
        let normal = plane.frame().z();
        let (low, high) = hull.span(normal);
        let level = plane.frame().origin().dot(normal);
        return low > high || low - level > margin || level - high > margin;
    }
    let Some((lo, hi)) = hull.bbox().corners() else {
        return true;
    };
    // The distance changes by no more than the distance moved. (A freeform
    // surface answers with the bound below its distance, which is what a
    // proof of clearance needs.)
    let middle = lo.lerp(hi, 0.5);
    if let Some(tree) = sheet.tree {
        let needed = 0.5 * lo.distance(hi) + margin;
        return tree.lower_bound(middle, 0.5 * margin, 1.001 * needed) > needed;
    }
    signed_distance(sheet, middle)
        .is_some_and(|middle| middle.abs() > 0.5 * lo.distance(hi) + margin)
}

/// The room two faces' surfaces are met in around the part of space their
/// boxes `a` and `b` both cover ([`overlap`]): [`room_of`] the larger
/// box's diagonal.
fn room_of_boxes(tol: f64, a: &Bbox3, b: &Bbox3) -> f64 {
    room_of(tol, a.diagonal().max(b.diagonal()))
}

/// How much room, in tolerances, two faces' surfaces are met in around
/// the part of space their boxes share ([`room_of`]): beyond every
/// distance a rule of the section reads, so that a curve is not cut off
/// where a rule still looks. Chosen with that room, not derived (the same
/// number as [`APART`], not defined from it).
const ROOM: f64 = 16.0;

/// The part of that room that grows with the face, as a share of its
/// box's diagonal (1.3 %): not derived, room for a large face beyond what
/// the tolerance gives.
const ROOM_SHARE: f64 = 0.013;

/// The room of a face whose box's diagonal is `diagonal`: [`ROOM`]
/// tolerances and [`ROOM_SHARE`] of the diagonal, so that where a curve
/// the surfaces meet in is cut off is not where anything of either face
/// is.
fn room_of(tol: f64, diagonal: f64) -> f64 {
    ROOM * tol + ROOM_SHARE * diagonal
}

/// The part of space both boxes cover, grown by `margin`.
fn overlap(a: &Bbox3, b: &Bbox3, margin: f64) -> Option<Bbox3> {
    let ((alo, ahi), (blo, bhi)) = (a.corners()?, b.corners()?);
    let (lo, hi) = (alo.max(blo), ahi.min(bhi));
    let pad = Vec3::new(margin, margin, margin);
    let (lo, hi) = (lo - pad, hi + pad);
    (lo.x <= hi.x && lo.y <= hi.y && lo.z <= hi.z).then(|| Bbox3::from_points([lo, hi]))
}

/// Of two refusals of one pair, the first and one asked after it (in a
/// closer box, or by the march taken up again), the one that stands: the
/// first, unless the later one alone is the net's
/// (`craft3d_geom::intersect::refused_by_the_net`). There the march
/// answered and only the net refused what it gave, so the net is why the
/// pair is not met, and its words say so. (The nineteenth review of the
/// net: a row of wells under a plate, mirrored, whose first box stalled
/// and whose closer box the net refused, was refused in the words of
/// faces that lie on one another over part.)
fn standing(first: GeomError, later: GeomError) -> GeomError {
    if !refused_by_the_net(&first) && refused_by_the_net(&later) {
        later
    } else {
        first
    }
}

/// Meets two faces' surfaces (`meet`) in `within`, the box both faces
/// share grown by `room`, the room of the larger face. The room is taken
/// from the larger face, so next to a large face (a terrain) the box
/// reaches far beyond the smaller one, where the surfaces may meet in
/// curves that cannot be traced (a plane at the height of a lake the
/// fitted surface ripples about, 20 m from the face) and that no face
/// holds. When the meeting fails so (`NoConvergence`, `Unsupported`), it is
/// asked again in the box both faces share grown by the smaller face's
/// room, which still holds everything of both faces; what that cannot
/// trace either is refused with the first reason (or the net's, where
/// only the second was the net's: [`standing`]), and any other failure as
/// it is (*A plane beside a rippled surface*, docs/design/booleans.md).
fn in_room<T>(
    box_a: &Bbox3,
    box_b: &Bbox3,
    within: &Bbox3,
    room: f64,
    tol: f64,
    meet: impl Fn(&Bbox3) -> Result<T, GeomError>,
) -> Result<T, GeomError> {
    match meet(within) {
        Ok(met) => Ok(met),
        // Past a bound in force on the work, nothing more is asked.
        Err(first) if craft3d_geom::allowance::exhausted() => Err(first),
        Err(first @ (GeomError::NoConvergence(_) | GeomError::Unsupported(_))) => {
            let near = room_of(tol, box_a.diagonal().min(box_b.diagonal()));
            match overlap(box_a, box_b, near) {
                Some(closer) if near < room => {
                    meet(&closer).map_err(|later| standing(first, later))
                }
                _ => Err(first),
            }
        }
        Err(other) => Err(other),
    }
}

/// `in_room`, and where the surfaces cannot be met in the boxes' room,
/// the same in the room of the faces' nearer boxes (`Hull::near_bbox`)
/// when that is smaller: the boxes hold the whole circles and control
/// polygons of the curves the faces' edges are pieces of, and a stretch
/// of a circle far larger than the face (a nearly straight arc) makes
/// the box of a face millimetres across hundreds of metres wide, at
/// which size the tolerance is finer than rounding allows. Where the
/// nearer boxes do not come within twice the tolerance of each other the
/// faces do not meet. (Asked only where the first refuses, so that what
/// was met before is met the same.)
fn meet_in(
    (box_a, box_b): (&Bbox3, &Bbox3),
    near: (Option<&Bbox3>, Option<&Bbox3>),
    (within, room): (&Bbox3, f64),
    tol: f64,
    meet: impl Fn(&Bbox3) -> Result<SurfaceMeeting, GeomError>,
) -> Result<SurfaceMeeting, GeomError> {
    let first = match in_room(box_a, box_b, within, room, tol, &meet) {
        Ok(met) => return Ok(met),
        Err(error) => error,
    };
    // Past a bound in force on the work, nothing more is asked.
    if craft3d_geom::allowance::exhausted() {
        return Err(first);
    }
    let (Some(near_a), Some(near_b)) = near else {
        return Err(first);
    };
    if !near_a.meets(near_b, Band::of(tol).apart()) {
        return Ok(SurfaceMeeting::None);
    }
    let near_room = room_of_boxes(tol, near_a, near_b);
    match overlap(near_a, near_b, near_room) {
        Some(closer) if closer.diagonal() < within.diagonal() => {
            in_room(near_a, near_b, &closer, near_room, tol, &meet)
                .map_err(|later| standing(first, later))
        }
        _ => Err(first),
    }
}

/// `meet_in` by the march as it is first made (`once`), and only where
/// that refuses in every box, `meet_in` again by the march that takes a
/// branch up where its fit gave up (`again`:
/// `craft3d_geom::intersect::meet_surfaces`).
///
/// A march taken up again answers pairs that were refused (*A step of the
/// march onto the curve beside the one it follows*, docs/design/
/// booleans.md), and one of them may be a pair that a later box answered:
/// asked with `again` at once, that pair would be answered in the earlier
/// box, by other curves. So every box is asked the old way first, and
/// what was met before is met the same. Where neither answers, the first
/// refusal of the old way stands, as before.
fn meet_once_then_again(
    boxes: (&Bbox3, &Bbox3),
    near: (Option<&Bbox3>, Option<&Bbox3>),
    room: (&Bbox3, f64),
    tol: f64,
    once: impl Fn(&Bbox3) -> Result<SurfaceMeeting, GeomError>,
    again: impl Fn(&Bbox3) -> Result<SurfaceMeeting, GeomError>,
) -> Result<SurfaceMeeting, GeomError> {
    match meet_in(boxes, near, room, tol, once) {
        Err(first @ (GeomError::NoConvergence(_) | GeomError::Unsupported(_))) => {
            meet_in(boxes, near, room, tol, again).map_err(|later| standing(first, later))
        }
        met => met,
    }
}

/// How far apart, in tolerances, two faces' covers must be for the pair
/// to be passed over: beyond every distance a rule of the section reads
/// (two tolerances for faces over each other or touching, the outline's
/// margin of four for a point on a face's boundary), with room to spare.
const APART: f64 = 16.0;

pub(super) fn section(
    a: &Solid,
    b: &Solid,
    vertices: &mut Vertices,
    tolerance: &Tolerance,
    kept: Option<Kept>,
) -> Result<Sections, Stop> {
    #[cfg(not(target_arch = "wasm32"))]
    if let Some(leases) = ahead_lease(a, b) {
        let ahead = Ahead::new(a, b, tolerance.linear, leases.len());
        let (made, warmed) = std::thread::scope(|scope| {
            // Each helper holds its own thread of the pool and gives it
            // back as soon as it stops (no freeform pair left ahead).
            let helpers: Vec<_> = leases
                .into_iter()
                .filter_map(|lease| {
                    let ahead = &ahead;
                    std::thread::Builder::new()
                        .spawn_scoped(scope, move || {
                            if let Some(lease) = &lease {
                                lease.helper_starts();
                            }
                            ahead.help(a, b, tolerance);
                            drop(lease);
                        })
                        .ok()
                })
                .collect();
            let made = {
                // The helpers stop when the section does, however it ends.
                let _ending = Ending(&ahead.done);
                section_with(a, b, vertices, tolerance, kept, Some(&ahead))
            };
            // Joined here, a helper that panicked is a pair the section
            // met itself, nothing more: its panic does not reach the
            // scope (which would panic in its place, the section's
            // result lost). A helper in the middle of a meeting is
            // called off (`Ahead::help`) and waited for until its pair
            // next asks for a bound (a march asks at each of its steps
            // since 2026-12-08; until then it ran on to its own end, and
            // after a refusal the answer could come that much later).
            for helper in helpers {
                if helper.join().is_err() {
                    // Not lost: counted, for the fuzzer and the health
                    // report (`crate::work::helper_panics`).
                    crate::work::helper_panicked();
                }
            }
            (made, &ahead.warmed)
        });
        #[cfg(test)]
        tests::WARMED.with(|n| n.set(warmed.load(std::sync::atomic::Ordering::Relaxed)));
        let _ = warmed;
        return made;
    }
    section_with(a, b, vertices, tolerance, kept, None)
}

/// [`section`], with the pairs ahead of it met on helper threads when
/// `ahead` is given.
fn section_with(
    a: &Solid,
    b: &Solid,
    vertices: &mut Vertices,
    tolerance: &Tolerance,
    kept: Option<Kept>,
    ahead: Option<&Ahead>,
) -> Result<Sections, Stop> {
    let tol = tolerance.linear;
    let band = tolerance.band();
    let mut sections = Sections::default();
    // Only where both bodies are can their faces meet.
    if overlap(&a.bbox(), &b.bbox(), band.apart()).is_none() {
        return Ok(sections);
    }
    let mut tested = crate::work::Tally::faces();
    // Pairs of faces whose surfaces only touch (points, no curve), in the
    // order they were met.
    let mut touching: Vec<(usize, usize)> = Vec::new();
    // Pairs of faces on one surface: a boundary edge of either face that
    // lies on the other is imprinted on it from the edge itself, once
    // every pair has been met (`lying_edges`).
    let mut coincident: Vec<(usize, usize)> = Vec::new();
    // Where the section is among the pairs of `candidates`: the pairs met
    // ahead of it follow it ([`Ahead`]).
    let mut at = 0usize;
    for (fa, box_a) in a.boxes.iter().enumerate() {
        // The faces of B whose boxes meet this one's, in the order of B's
        // faces: the pairs, and their order, of testing every face of B.
        for fb in candidates(b, box_a, tol) {
            tested.one();
            if let Some(ahead) = ahead {
                ahead.reached(at, a, b, tol);
            }
            at = at.saturating_add(1);
            let covers = (a.covers.as_slice(), b.covers.as_slice());
            let Some(Pair {
                box_b,
                within,
                room,
                oa,
                ob,
            }) = to_meet((a, fa, box_a), (b, fb), covers, Outlines::Make, tol)?
            else {
                if beside((a, fa, box_a), (b, fb), tol) {
                    sections.beside.push((fa, fb));
                }
                continue;
            };
            sections.met.push((fa, fb));
            let named = [a.name(fa), b.name(fb)];
            crate::work::face_pairs(1);
            #[cfg(test)]
            tests::PAIRS_MET.with(|n| n.set(n.get() + 1));
            let near = (a.near.get(fa), b.near.get(fb));
            // As it always was first: every box by the march as it is
            // first made, and where none answers, whether the faces lie
            // on one another (`coincide`). Only a pair that neither
            // settles, which was refused, is asked by the march that
            // takes a branch up again (`meet_once_then_again`): a pair
            // that a box or `coincide` answered is answered by it still.
            let once = |room: &Bbox3| meet_surfaces_once(&oa.surface, &ob.surface, room, tolerance);
            let again = |room: &Bbox3| meet_surfaces(&oa.surface, &ob.surface, room, tolerance);
            // Two spline faces that both pinch to a point and are each
            // exactly a profile turned about one axis, the profiles one
            // curve, lie on one surface
            // (`one_surface`): they go to what takes two faces on one
            // surface, as two faces on one plane or one torus do, and no
            // march is asked (it cannot trace a distance that is zero over
            // an area: a pattern of a horn sector about its own axis ran
            // from 13 s to 21 minutes before it was refused; 2026-12-07).
            // No gap lies between them, and nothing was taken as one from a
            // grid of samples (nor are two freeform faces proven one surface
            // from their nets held to each other sample by sample,
            // `held_to_faces`).
            let one = one_surface(&oa.surface, &ob.surface, tol);
            // How the pair meets, and whether the intersection took the
            // surfaces as one from its grid of samples (`by_samples`, then
            // held to the faces below).
            let meet = || -> Result<(SurfaceMeeting, bool), Stop> {
                let refused = match meet_in((box_a, box_b), near, (&within, room), tol, once) {
                    Ok(met) => return Ok((met, true)),
                    Err(error @ (GeomError::NoConvergence(_) | GeomError::Unsupported(_))) => error,
                    Err(error) => return Err(geometry(error, &named)),
                };
                // Past a bound in force on the work (the pair's own, for
                // two faces that both have a pole; the operation's), nothing
                // more is asked of the pair: whoever holds the bound refuses
                // it, in its own words, whatever was found.
                if craft3d_geom::allowance::asked_reached() {
                    return Err(Stop::of(super::freeform::TOO_MUCH_WORK).at(&named));
                }
                // Surfaces that cannot be traced may be a plane through the
                // axis of a face proven a surface of revolution, away from
                // the face's turn, which meet only where the face is on the
                // axis (`pole_touch`; a march may not tell that from a touch
                // along a curve); or faces that lie on one another where one
                // is over the other, though the surfaces part beyond them
                // (`coincide`).
                if let Some(touch) = pole_touch(&oa.surface, &ob.surface, tol) {
                    return Ok((touch, false));
                }
                Ok(
                    match coincide(a, fa, b, fb, tol).map_err(|s| s.at(&named))? {
                        Coincidence::Faces(same_normal) => {
                            (SurfaceMeeting::Coincident { same_normal }, false)
                        }
                        // (An intersection refused by the net on its answer
                        // is refused in the net's words: the faces lie on
                        // one another over part, but what was found is
                        // curves that do not divide them beside that part,
                        // or that could not be checked.)
                        Coincidence::Partly if refused_by_the_net(&refused) => {
                            return Err(geometry(refused, &named));
                        }
                        Coincidence::Partly => return Err(Stop::of(PARTLY).at(&named)),
                        Coincidence::NearlyOn => return Err(Stop::of(NEARLY_ON).at(&named)),
                        // (The boxes asked the old way come from the shelf; its
                        // first refusal stands where the march taken up refuses
                        // too.)
                        Coincidence::Unknown => (
                            meet_once_then_again(
                                (box_a, box_b),
                                near,
                                (&within, room),
                                tol,
                                once,
                                again,
                            )
                            .map_err(|first| geometry(first, &named))?,
                            true,
                        ),
                    },
                )
            };
            let (met, by_samples) = if let Some(same_normal) = one {
                (SurfaceMeeting::Coincident { same_normal }, false)
            } else if cusp_pair(&oa.surface, &ob.surface) {
                // Two faces that each pinch to a point, one of them in a
                // cusp ([`cusp_pair`]): held to [`POLE_PAIR_WORK`], and
                // refused in their own words where they reach it, whatever
                // was found (a search cut short is not believed). (Two
                // freeform faces: held to each other sample by sample below
                // where the grid took them as one, unless proven one surface
                // from their nets, `held_to_faces`.)
                let start = craft3d_geom::allowance::asked();
                let met = craft3d_geom::allowance::asked_within(POLE_PAIR_WORK, meet);
                let asked = craft3d_geom::allowance::asked().saturating_sub(start);
                crate::work::pole_pair_asked(asked);
                if asked >= POLE_PAIR_WORK {
                    return Err(Stop::of(POLES_DEAR).at(&named));
                }
                met?
            } else {
                meet()?
            };
            // Surfaces the intersection took as one from a grid of samples
            // in the box it was asked in, a freeform face and a plane face
            // whose net strays from the plane, or a freeform face and a
            // cylinder, a cone, a sphere or a torus (`held_to_faces`): held
            // to the faces themselves (`coincide_within`, each sample over
            // the other face within half the tolerance of it, between the
            // samples bounded against a plane), and refused where they lie
            // on one another over part of where one is over the other and
            // apart over the rest: a ridge between the grid's samples would
            // be taken as lying on the other face (docs/design/booleans.md
            // › *A band within the tolerance hid the crossings beside it*,
            // › *The cost of the band's mend*); where holding them gave no
            // evidence either way, the grid's word stands (`held_answer`).
            if by_samples
                && matches!(met, SurfaceMeeting::Coincident { .. })
                && held_to_faces(&oa.surface, &ob.surface, band.same())
            {
                let found = coincide_within(a, fa, b, fb, tol, band.same(), true)
                    .map_err(|s| s.at(&named))?;
                if let Err(reason) = held_answer(found) {
                    return Err(Stop::of(reason).at(&named));
                }
            }
            // Faces on one surface, or on two that never cross: the same
            // surface when they are within half the tolerance of each
            // other where one is over the other, apart when twice the
            // tolerance or more lies between them, and in between neither
            // (the result would be glued together or left apart by a
            // margin nobody asked for). Faces proven on one surface have
            // no gap; read here, a patch's foot beyond the other patch
            // (on its edge) would seem one.
            // (Of one kind: not a flat face stored as a spline with a
            // spline that bends. The meeting takes such a face as the plane
            // it is, and a plane and a spline are not of one kind: the crest
            // of a roof 0.66 tolerances under a flat spline face was refused
            // here where the same crest under a plane is answered, and
            // where the march, walking the flat face, had read it as a
            // touch: `crates/kernel/tests/boolean_flat_spline_plane.rs`.)
            let alike = std::mem::discriminant(&oa.surface) == std::mem::discriminant(&ob.surface)
                && is_flat_spline(&oa.surface) == is_flat_spline(&ob.surface);
            let unsure = one.is_none()
                && match &met {
                    SurfaceMeeting::Coincident { .. } => gap((oa, box_a), (ob, box_b), tol)
                        .map_err(|s| s.at(&named))?
                        .is_some_and(|g| g > band.same()),
                    // (Within half the tolerance at such a place they touch
                    // there, as a vertex of one body on a face of the other
                    // does: a contact, which the classification handles.)
                    SurfaceMeeting::None if alike => gap((oa, box_a), (ob, box_b), tol)
                        .map_err(|s| s.at(&named))?
                        .is_some_and(|g| g > band.same()),
                    _ => false,
                };
            if unsure {
                return Err(Stop::of(NEARLY_COINCIDENT).at(&named));
            }
            match met {
                SurfaceMeeting::None => {}
                SurfaceMeeting::Coincident { same_normal } => {
                    sections
                        .coincident_a
                        .entry(fa)
                        .or_default()
                        .push((fb, same_normal));
                    sections
                        .coincident_b
                        .entry(fb)
                        .or_default()
                        .push((fa, same_normal));
                    coincident.push((fa, fb));
                }
                // Points where the surfaces only touch divide nothing.
                SurfaceMeeting::Meets(meeting) => {
                    // A point where geometry says the surfaces touch is
                    // one where they are within the tolerance of each
                    // other. Where one face is through the other there
                    // by more than half the tolerance (its nearest point
                    // lies inside the other body), the faces neither
                    // touch nor safely cross.
                    for &p in &meeting.points {
                        sections.touches.push(p);
                        let (Some(qa), Some(qb)) = (onto(oa.sheet(), p), onto(ob.sheet(), p))
                        else {
                            continue;
                        };
                        let through = outward_normal(oa.sheet(), oa.reversed, qa)
                            .is_some_and(|outward| (qb - qa).dot(outward) < 0.0);
                        if qa.distance(qb) > band.same()
                            && through
                            && oa.side(qa, tol).map_err(|r| Stop::of(r).at(&named))? != Side::Out
                            && ob.side(qb, tol).map_err(|r| Stop::of(r).at(&named))? != Side::Out
                        {
                            return Err(Stop::of(NEARLY_TOUCHING).at(&named));
                        }
                    }
                    if meeting.curves.is_empty() {
                        // Touch points and no curve: the surfaces may touch
                        // all along an edge of either face, which is then
                        // imprinted on the other face from the edge itself
                        // (once every pair has been met: `lying_edges`).
                        touching.push((fa, fb));
                        continue;
                    }
                    let mut found = Vec::new();
                    // (Some: the boxes meet within twice the tolerance.)
                    let near = overlap(box_a, box_b, band.apart()).unwrap_or(within);
                    let (ca, cb) = (a.cover(fa, tol), b.cover(fb, tol));
                    edge_cuts(a, fa, ob, &near, cb, &named, tolerance, kept, &mut found)?;
                    edge_cuts(b, fb, oa, &near, ca, &named, tolerance, kept, &mut found)?;
                    sections
                        .edge_meets
                        .extend(found.iter().map(|cut| cut.point));
                    for curve in &meeting.curves {
                        clip(
                            curve,
                            &found,
                            a,
                            fa,
                            b,
                            fb,
                            vertices,
                            tolerance,
                            kept,
                            &mut sections,
                        )?;
                    }
                }
            }
        }
    }
    for (fa, fb) in touching {
        lying_edges(
            a,
            fa,
            b,
            fb,
            Lying::Near,
            vertices,
            tolerance,
            kept,
            &mut sections,
        )?;
    }
    // The boundary edges of both bodies, once per boolean: two solids
    // have none, and then there is nothing to imprint.
    if !coincident.is_empty() {
        let (boundary_a, boundary_b) = (boundary_edges(a.body), boundary_edges(b.body));
        if !(boundary_a.is_empty() && boundary_b.is_empty()) {
            for &(fa, fb) in &coincident {
                lying_edges(
                    a,
                    fa,
                    b,
                    fb,
                    Lying::Boundary(&boundary_a, &boundary_b),
                    vertices,
                    tolerance,
                    kept,
                    &mut sections,
                )?;
            }
        }
        // The folds of faces on one surface, from the edges themselves
        // (`fold_edges`, since 2026-11-25).
        let faces_a: BTreeSet<usize> = coincident.iter().map(|&(fa, _)| fa).collect();
        let faces_b: BTreeSet<usize> = coincident.iter().map(|&(_, fb)| fb).collect();
        let (folds_a, folds_b) = (fold_edges(a, &faces_a), fold_edges(b, &faces_b));
        if !(folds_a.is_empty() && folds_b.is_empty()) {
            for &(fa, fb) in &coincident {
                lying_edges(
                    a,
                    fa,
                    b,
                    fb,
                    Lying::Fold(&folds_a, &folds_b),
                    vertices,
                    tolerance,
                    kept,
                    &mut sections,
                )?;
            }
        }
    }
    // Where a stretch lies along another of one of its faces and ends
    // between that one's ends (an operand whose wall thins to nothing:
    // `junctions`, since 2026-11-26).
    junctions(a, b, vertices, tol, &mut sections)?;
    Ok(sections)
}

/// The sine within which the two faces of an edge are taken as tangent
/// across it, for [`fold_edges`]: at a smaller angle the curve in which
/// the neighbour meets another surface the face lies on may lie a hundred
/// tolerances and more from the edge (the tolerance over the sine). The
/// sine within which `tweak` puts a vertex of two tangent faces on their
/// seam, the same.
const FOLD: f64 = 1e-2;

/// The edges of `faces` of `solid` that are folds: the two faces meet
/// there at no angle, their outward normals at the edge's middle opposite
/// to within the sine [`FOLD`] (a knife edge of no angle, a cusp; the
/// material between them or around them). A seam of one face (used twice
/// by it) is none.
///
/// **Why** (2026-11-25, random design 114519). Where a face of one body
/// lies on a face of the other (`coincident`), its edges are imprinted on
/// that face by the curves in which its neighbours meet it: the neighbour
/// across an edge meets the surface the two faces share along that edge.
/// A neighbour tangent to the face there only touches that surface, along
/// a band about `√(2 r tol)` wide (`r` the radius the two part at) where
/// they are within the tolerance of each other, and the edge may have been
/// placed anywhere in it; the curve geometry gives for the touch (a closed
/// form's tangent line, on the exact tangency) need not be the edge. A
/// shell's floor, a plane tangent to its hollowed rod, had its edge with
/// the rod 2.4e-4 along the band; the shell's mirror image in a plane
/// through the rod's axis had its own as far on the other side; each lay on
/// the other's rod face within the tolerance and divided it, and the
/// tangent line on the seam, outside both floors, imprinted neither: the
/// boolean built an invalid body (and so where the two cross for real
/// within the band, a shell a fraction of the tolerance thinner). Such an
/// edge is imprinted from itself ([`lying_edges`], [`Lying::Fold`]).
///
/// Only folds: the face operations put a vertex where two faces meet
/// tangent with their outward normals the same way (a seam held G1, a
/// blend's edge) on the seam (`tweak::on_seam`), where their neighbour's
/// curve is the edge, and imprinting those edges from themselves too cost
/// the benchmark's booleans of fillets' tools up to 18 % more edges asked
/// and changed nothing; a fold's vertex is left where Newton's steps stop
/// on it.
fn fold_edges(solid: &Solid, faces: &BTreeSet<usize>) -> BTreeSet<EdgeId> {
    let uses = craft3d_topo::edge_faces(solid.body);
    let mut found = BTreeSet::new();
    for &face in faces {
        for id in solid.edges_of(face) {
            let Some(pair) = uses.get(id.0 as usize) else {
                continue;
            };
            let [first, second] = pair.as_slice() else {
                continue;
            };
            if first == second {
                continue;
            }
            let Some(edge) = solid.body.edge(id) else {
                continue;
            };
            let middle = edge.curve.eval(0.5 * (edge.range.0 + edge.range.1));
            let outward = |face: &FaceId| -> Option<Vec3> {
                let face = solid.body.face(*face)?;
                let (u, v) = face.surface.project(middle).ok()?;
                let normal = face.surface.normal(u, v)?;
                Some(if face.reversed { -normal } else { normal })
            };
            if let (Some(n), Some(m)) = (outward(first), outward(second))
                && n.dot(m) < 0.0
                && n.cross(m).length() <= FOLD
            {
                found.insert(id);
            }
        }
    }
    found
}

/// Of `edges` of `own` (its operand `operand`), folds that lie on the face
/// `other` of the other body, those that no stretch already on `other`
/// imprints, to be imprinted from themselves.
///
/// - A fold along which a stretch on that face runs is left to it, all of
///   it: the stretch within the tolerance of the fold at seven places
///   spread over it, and [`ALONG`] tolerances long or more (shorter, or
///   further, a curve that crosses the fold at a small angle can be as
///   near; the measure [`edge_crossings`] takes for two edges that share a
///   stretch). Such a stretch is the curve in which the fold's neighbour
///   meets the face where that curve is the edge (an exact tangency: the
///   tool of a fillet, its round against the face it rounds), or the fold
///   itself where the neighbour only touches the face (`Lying::Near`), and
///   the rest of the fold lies beyond the face or where the neighbour's
///   curve leaves it. An imprint of the fold from itself beside it is a
///   second border on the face where it already has one, cut at other
///   places (where the fold crosses the face's edges by [`edge_crossings`],
///   where the stretch ends by the curve's own cuts): at a crossing of a
///   spline border, a sliver between the two, refused as an imprint that
///   does not fit (the trial Gate of 2026-11-25: a fillet's tool against a
///   wall whose other border is a spline, at 1000 times the size); and a
///   tool cut whose answer was right (*too large, below what fits*) became
///   a refusal at the edge of tolerance. The fold of the shell's floor
///   (above) has no stretch along it: the floor's curve against the other
///   rod is the tangent line on the seam, 2.4e-4 away and clipped.
/// - Otherwise each is cut where a stretch on the face ends on it, and
///   passed over where every piece lies on such a stretch at its quarters
///   and its middle (not at its ends, which a stretch that ends a little
///   short of the fold's vertex may miss by more than the tolerance): a
///   stretch that crosses a fold at its middle at a small angle, and ends
///   beyond both of its ends, runs along none of it (the review of
///   2026-11-25, read at the middle alone before).
fn not_imprinted(
    own: &Solid,
    edges: Vec<EdgeId>,
    operand: Operand,
    other: usize,
    vertices: &Vertices,
    sections: &Sections,
    tol: f64,
) -> Result<Vec<EdgeId>, Stop> {
    let on_face = |s: &&Stretch| match operand {
        Operand::A => s.fb == other,
        Operand::B => s.fa == other,
    };
    let mut left = Vec::new();
    for id in edges {
        let edge = own.body.edge(id).ok_or(Stop::of(LOST))?;
        let runs_along = |s: &Stretch| {
            let (s0, s1) = s.range;
            let mut length = 0.0;
            let mut before: Option<Vec3> = None;
            for k in 1..=7 {
                let at = s.curve.eval(s0 + (s1 - s0) * f64::from(k) / 8.0);
                if locate(&edge.curve, edge.range, at, tol).is_none() {
                    return false;
                }
                if let Some(before) = before {
                    length += at.distance(before);
                }
                before = Some(at);
            }
            length >= ALONG * tol
        };
        if sections.stretches.iter().filter(on_face).any(runs_along) {
            continue;
        }
        let (t0, t1) = edge.range;
        let mut cuts = vec![t0, t1];
        for stretch in sections.stretches.iter().filter(on_face) {
            for vertex in [stretch.start, stretch.end] {
                if let Some(&p) = vertices.points.get(vertex)
                    && let Some(t) = locate(&edge.curve, edge.range, p, tol)
                    && t > t0
                    && t < t1
                {
                    cuts.push(t);
                }
            }
        }
        cuts.sort_by(f64::total_cmp);
        cuts.dedup();
        let along = cuts.iter().zip(cuts.iter().skip(1)).all(|(&lo, &hi)| {
            (1..=3).all(|k| {
                let at = edge.curve.eval(lo + (hi - lo) * f64::from(k) / 4.0);
                sections
                    .stretches
                    .iter()
                    .filter(on_face)
                    .any(|s| locate(&s.curve, s.range, at, tol).is_some())
            })
        });
        if !along {
            left.push(id);
        }
    }
    Ok(left)
}

/// The faces of `b` whose boxes may meet `box_a`, ascending: the pairs of
/// the section, and their order, for one face of A.
fn candidates(b: &Solid, box_a: &Bbox3, tol: f64) -> Vec<usize> {
    b.candidates(|box_b| box_a.meets(box_b, Band::of(tol).apart()))
}

/// A pair of faces whose surfaces the section meets, and where.
struct Pair<'s> {
    box_b: &'s Bbox3,
    /// The box the surfaces are met in, and the room it was grown by.
    within: Bbox3,
    room: f64,
    oa: &'s Outline,
    ob: &'s Outline,
}

/// How far apart, in tolerances, the hulls of two faces [`beside`] each
/// other are not proven: twice the tolerance (from where two faces are
/// two) and the merging distance, half the tolerance, more: the band's
/// [`Band::apart`] and [`Band::same`] together, 2.5.
const BESIDE: f64 = Band::APART + Band::SAME;

/// Whether face `fa` of A and face `fb` of B, which [`to_meet`] did not
/// meet, were proven apart by their hulls at twice the tolerance but are
/// not at that and the merging distance (half the tolerance) more, where
/// both outlines are made (`Sections::beside`). Pairs the covers proved
/// apart (by sixteen tolerances) and pairs whose boxes are further apart
/// than twice the tolerance are not.
fn beside((a, fa, box_a): (&Solid, usize, &Bbox3), (b, fb): (&Solid, usize), tol: f64) -> bool {
    let band = Band::of(tol);
    let (Some(box_b), Some(hull_a), Some(hull_b)) =
        (b.boxes.get(fb), a.hulls.get(fa), b.hulls.get(fb))
    else {
        return false;
    };
    let (Some(oa), Some(ob)) = (a.outline_taken(fa), b.outline_taken(fb)) else {
        return false;
    };
    if !box_a.meets(box_b, band.apart()) {
        return false;
    }
    let apart =
        |margin: f64| clear_of(oa.sheet(), hull_b, margin) || clear_of(ob.sheet(), hull_a, margin);
    apart(band.apart()) && !apart(BESIDE * tol)
}

/// The outlines [`to_meet`] takes: made when asked (the section), or only
/// those made already ([`Ahead`]; a pair without them is not met).
#[derive(Clone, Copy, PartialEq, Eq)]
enum Outlines {
    Make,
    Made,
}

/// Whether the section meets the surfaces of face `fa` of A and `fb` of
/// B (one of the candidates of `fa`, [`candidates`]), by its tests in
/// order: the boxes, the hulls against the surfaces, the covers (from
/// `covers`, A's and B's). The one place these tests are, for the section
/// and for the pairs met ahead of it.
fn to_meet<'s>(
    (a, fa, box_a): (&'s Solid<'s>, usize, &'s Bbox3),
    (b, fb): (&'s Solid<'s>, usize),
    covers: (&'s [CoverCell], &'s [CoverCell]),
    outlines: Outlines,
    tol: f64,
) -> Result<Option<Pair<'s>>, Stop> {
    let band = Band::of(tol);
    let Some(box_b) = b.boxes.get(fb) else {
        return Err(Stop::of(LOST));
    };
    // Only where both faces are can they meet: their surfaces are
    // intersected there and nowhere else, so that what the surfaces do far
    // from the faces (cross, touch, run tangent) does not depend on what
    // else either body holds. (With room to spare, so that where a curve
    // is cut off is not where anything of either face is.)
    if !box_a.meets(box_b, band.apart()) {
        return Ok(None);
    }
    let room = room_of_boxes(tol, box_a, box_b);
    let Some(within) = overlap(box_a, box_b, room) else {
        return Ok(None);
    };
    let (Some(hull_a), Some(hull_b)) = (a.hulls.get(fa), b.hulls.get(fb)) else {
        return Err(Stop::of(LOST));
    };
    let (oa, ob) = match outlines {
        Outlines::Make => (a.outline(fa)?, b.outline(fb)?),
        Outlines::Made => match (a.outline_made(fa), b.outline_made(fb)) {
            (Some(oa), Some(ob)) => (oa, ob),
            _ => return Ok(None),
        },
    };
    if clear_of(oa.sheet(), hull_b, band.apart()) || clear_of(ob.sheet(), hull_a, band.apart()) {
        return Ok(None);
    }
    // Faces whose covers are further apart than this cannot meet
    // (`Cover`), nor come near enough for any rule of the tolerance to
    // read them together: nothing of the pair is asked for.
    let apart = APART * tol;
    let meet = match (
        a.cover_in(covers.0, fa, Some(oa), tol),
        b.cover_in(covers.1, fb, Some(ob), tol),
    ) {
        (Some((ca, of_a)), Some((cb, of_b))) => ca.meets(of_a, cb, of_b, apart),
        (Some((ca, of_a)), None) => ca.reaches(of_a, box_b, Some(&ob.surface), apart),
        (None, Some((cb, of_b))) => cb.reaches(of_b, box_a, Some(&oa.surface), apart),
        (None, None) => true,
    };
    Ok(meet.then_some(Pair {
        box_b,
        within,
        room,
        oa,
        ob,
    }))
}

/// How many pairs the helpers may run ahead of the section, per helper.
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
const AHEAD_PER_HELPER: usize = 4;

/// The section's pairs met ahead of it on helper threads (2026-11-04: the
/// fuel tank's shell met three freeform faces with their own offsets one
/// after the other, six seconds each).
///
/// **What it changes.** A numeric meeting is a function of the two
/// surfaces, the box and the tolerance alone, kept on the shelf of
/// numeric intersections (`craft3d_geom::intersect`), whose answer is the
/// one marching gives, refusals included; a hit charges the work the march
/// took. So the section, meeting a pair a helper met, finds the same
/// answer, charged the same. The helpers test the pairs with the
/// section's own tests ([`to_meet`]) but on covers of their own: a
/// cover's answers depend on what it was asked before, and the section's
/// covers are asked exactly what they are asked without helpers. They
/// take no outline that is not made yet: the section makes the outlines
/// of the pairs within the helpers' lead itself, on its thread, a few
/// pairs before it would have, and is charged for each where it first
/// asks for it itself, as making it there would have charged it
/// ([`Lazy`]: the operation's ledger and its budget of held trees).
///
/// **What it does not keep.** The ledger of the section's thread
/// (`craft3d_geom::allowance::asked`), and everything decided from it, is
/// what it is without helpers: outlines made ahead are put in it where
/// the section would have made them, and not at all past where it stops;
/// an intersection a helper kept is taken where marching it would not
/// reach the bound (`craft3d_geom::intersect`), and marched otherwise.
/// Under a bound on the count nothing is met ahead. The count itself can
/// be less, by what a helper filled in a cache both use (a tree's memos),
/// and no bound of a boolean is on it (until 2026-12-14 the outlines made
/// ahead were charged when made: a boolean refused before its end was
/// charged as many as the pool had threads free, the nineteenth review's
/// dome).
///
/// **What it wastes.** The helpers run at most [`AHEAD_PER_HELPER`]
/// pairs a helper ahead of the section, so where the section stops (a
/// refusal) at most that many pairs were met for nothing; a pair the
/// section reaches while a helper meets it waits for that helper instead
/// of meeting it twice.
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
struct Ahead {
    /// The section's pairs, in its order.
    pairs: Vec<(usize, usize)>,
    /// Per pair: [`FREE`], [`TAKEN`] by a helper, [`MET`] by one, or the
    /// [`SECTION`]'s.
    state: Vec<std::sync::atomic::AtomicU8>,
    /// The next pair a helper looks at.
    next: std::sync::atomic::AtomicUsize,
    /// The pairs below this have their outlines made (by the section).
    prepared: std::sync::atomic::AtomicUsize,
    /// Helpers take pairs below this.
    frontier: std::sync::atomic::AtomicUsize,
    /// Pairs a helper may run ahead.
    lead: usize,
    /// The section is done.
    done: std::sync::Arc<std::sync::atomic::AtomicBool>,
    /// The helpers' covers, A's and B's.
    covers: (Covers, Covers),
    /// Pairs the helpers met.
    warmed: std::sync::atomic::AtomicUsize,
    /// Past the last pair with a freeform face the helpers stop (and give
    /// their threads back): the others meet in closed form.
    freeform_until: usize,
    /// The helpers panic on their first pair (`tests::HELPERS_PANIC`).
    #[cfg(test)]
    panics: bool,
}

#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
const FREE: u8 = 0;
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
const TAKEN: u8 = 1;
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
const MET: u8 = 2;
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
const SECTION: u8 = 3;

/// How long a helper or the section waits before it looks again.
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
const WAIT: std::time::Duration = std::time::Duration::from_micros(200);

/// Sets its flag when dropped: the section done, however it ends.
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
struct Ending<'f>(&'f std::sync::atomic::AtomicBool);

#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
impl Drop for Ending<'_> {
    fn drop(&mut self) {
        self.0.store(true, std::sync::atomic::Ordering::Release);
    }
}

/// Marks a pair met when dropped, also when its meeting panicked: the
/// section never waits for a helper that is gone.
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
struct Met<'s>(&'s std::sync::atomic::AtomicU8);

#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
impl Drop for Met<'_> {
    fn drop(&mut self) {
        self.0.store(MET, std::sync::atomic::Ordering::Release);
    }
}

#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
impl Ahead {
    fn new(a: &Solid, b: &Solid, tol: f64, helpers: usize) -> Self {
        use std::sync::atomic::{AtomicBool, AtomicU8, AtomicUsize};
        let mut pairs = Vec::new();
        for (fa, box_a) in a.boxes.iter().enumerate() {
            pairs.extend(candidates(b, box_a, tol).into_iter().map(|fb| (fa, fb)));
        }
        let lead = helpers.saturating_mul(AHEAD_PER_HELPER).max(1);
        let freeform = |solid: &Solid, face: usize| {
            solid
                .body
                .faces
                .get(face)
                .is_some_and(|f| is_freeform(&f.surface))
        };
        let freeform_until = pairs
            .iter()
            .rposition(|&(fa, fb)| freeform(a, fa) || freeform(b, fb))
            .map_or(0, |last| last + 1);
        Ahead {
            freeform_until,
            #[cfg(test)]
            panics: tests::HELPERS_PANIC.with(std::cell::Cell::get),
            state: (0..pairs.len()).map(|_| AtomicU8::new(FREE)).collect(),
            pairs,
            next: AtomicUsize::new(0),
            prepared: AtomicUsize::new(0),
            frontier: AtomicUsize::new(0),
            lead,
            done: std::sync::Arc::new(AtomicBool::new(false)),
            covers: (a.fresh_covers(), b.fresh_covers()),
            warmed: AtomicUsize::new(0),
        }
    }

    /// The section is at pair `at`: it makes the outlines of the pairs
    /// up to the helpers' lead past it, as it would when it reached them
    /// (on its thread, charged where it first asks for each, [`Lazy`]; a
    /// face whose outline fails fails the same when the section asks), the
    /// helpers may run that far, and the pair is the section's, once a
    /// helper that meets it now is done. No outline more is made ahead
    /// once the trees of those made ahead, with the trees the operation
    /// holds, pass its budget of held trees (`freeform::room_ahead`; an
    /// outline whose trees pass it is given up as they do,
    /// `freeform::held_within_budget`): the section makes it itself when it
    /// gets there, as without helpers. That decides where an outline is
    /// made, never what the section has or is charged.
    fn reached(&self, at: usize, a: &Solid, b: &Solid, tol: f64) {
        use std::sync::atomic::Ordering;
        let mut until = at
            .saturating_add(1)
            .saturating_add(self.lead)
            .min(self.pairs.len());
        let from = self.prepared.load(Ordering::Relaxed);
        // Whether the outline of `face` failed, made ahead now or before;
        // `None` where the budget has no room for one more made ahead.
        let ahead = |solid: &Solid, face: usize| -> Option<bool> {
            if !solid.outline_tried(face) && !super::freeform::room_ahead() {
                return None;
            }
            Some(solid.outline_ahead(face).is_err())
        };
        for (index, &(fa, fb)) in self.pairs.iter().enumerate().take(until).skip(from) {
            let (Some(box_a), Some(box_b)) = (a.boxes.get(fa), b.boxes.get(fb)) else {
                continue;
            };
            // The section's own first tests (`to_meet`): past them it asks
            // both outlines.
            let room = room_of_boxes(tol, box_a, box_b);
            if box_a.meets(box_b, Band::of(tol).apart())
                && overlap(box_a, box_b, room).is_some()
                && a.hulls.get(fa).is_some()
                && b.hulls.get(fb).is_some()
                && (ahead(a, fa) != Some(false) || ahead(b, fb) != Some(false))
            {
                // The section stops there (or does without the face), or
                // the budget has no room for more made ahead: nothing past
                // it is made or met ahead.
                until = index;
                break;
            }
        }
        self.prepared.store(until.max(from), Ordering::Relaxed);
        self.frontier.store(until, Ordering::Release);
        let Some(state) = self.state.get(at) else {
            return;
        };
        if state
            .compare_exchange(FREE, SECTION, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
        {
            return;
        }
        while state.load(Ordering::Acquire) == TAKEN {
            std::thread::sleep(WAIT);
        }
    }

    /// A helper's loop: the pairs within the lead, in order, each tested
    /// on the helpers' covers and met into the shelf when the section
    /// would meet it numerically, until the section is done.
    fn help(&self, a: &Solid, b: &Solid, tolerance: &Tolerance) {
        use std::sync::atomic::Ordering;
        let tol = tolerance.linear;
        let covers = (self.covers.0.as_slice(), self.covers.1.as_slice());
        while !self.done.load(Ordering::Acquire) {
            let at = self.next.load(Ordering::Acquire);
            if at >= self.freeform_until {
                return;
            }
            let Some(state) = self.state.get(at) else {
                return;
            };
            if at >= self.frontier.load(Ordering::Acquire) {
                std::thread::sleep(WAIT);
                continue;
            }
            if self
                .next
                .compare_exchange(at, at + 1, Ordering::AcqRel, Ordering::Acquire)
                .is_err()
                || state
                    .compare_exchange(FREE, TAKEN, Ordering::AcqRel, Ordering::Acquire)
                    .is_err()
            {
                continue;
            }
            let _met = Met(state);
            #[cfg(test)]
            if self.panics {
                tests::HELPERS_PANICKED.fetch_add(1, Ordering::Relaxed);
                #[allow(clippy::panic)]
                {
                    panic!("a helper of the section, on purpose");
                }
            }
            let Some(&(fa, fb)) = self.pairs.get(at) else {
                continue;
            };
            let Some(box_a) = a.boxes.get(fa) else {
                continue;
            };
            // Each pair within the bound of the operation's work on the
            // ledger, as the section is held to it: a pair that would need
            // more stops (its windings refuse, a march ends short), and what
            // it found then is put on no shelf (nothing is kept once a bound
            // is reached), so the section meets that pair itself, under its
            // own bound. And called off once the section is done (refused
            // or built: `Ending`): what a helper would meet after that only
            // fills caches, so its pair stops at the next place it asks for
            // a bound (a winding, a search of a patch tree) as at its own
            // bound, keeping nothing, and the section's answer does not
            // wait for a pair that may take as long again as the
            // section's (until 2026-11-16 a refusal at the bound could
            // take up to twice as long, the review's).
            craft3d_geom::allowance::stopping_when(&self.done, || {
                craft3d_geom::allowance::asked_within(super::freeform::operation_work(), || {
                    if let Ok(Some(pair)) =
                        to_meet((a, fa, box_a), (b, fb), covers, Outlines::Made, tol)
                        && (is_freeform(&pair.oa.surface) || is_freeform(&pair.ob.surface))
                        // (Faces on one surface are not met: `one_surface`.)
                        && one_surface(&pair.oa.surface, &pair.ob.surface, tol).is_none()
                        // (Nor two faces that both have a pole, one of them in
                        // a cusp, which the section meets under a bound of
                        // their own: cut short there, a pair met ahead is
                        // kept nowhere and met again, `cusp_pair`.)
                        && !cusp_pair(&pair.oa.surface, &pair.ob.surface)
                    {
                        // Kept on the shelf; the section takes it from
                        // there, and its question is the one counted
                        // (`craft3d_geom::intersect::march_work`).
                        // (As the section asks it first: `meet_once_then_again`.)
                        let _ = craft3d_geom::intersect::ahead_of_the_asker(|| {
                            meet_surfaces_once(
                                &pair.oa.surface,
                                &pair.ob.surface,
                                &pair.within,
                                tolerance,
                            )
                        });
                        self.warmed.fetch_add(1, Ordering::Relaxed);
                    }
                })
            });
        }
    }
}

/// Threads from the process's pool (`craft3d_math::pool`) to meet the
/// section's freeform pairs ahead of it, or `None`: not under a bound on
/// the work (`allowance::scope`: an operation's count there depends on
/// what it asked before, which the helpers do not see), not for operands
/// without a freeform face (analytic faces meet in closed form, quickly),
/// not when the pool has no thread free.
#[cfg(not(target_arch = "wasm32"))]
fn ahead_lease(a: &Solid, b: &Solid) -> Option<Vec<Option<craft3d_math::pool::Lease>>> {
    #[cfg(test)]
    if tests::NO_AHEAD.with(std::cell::Cell::get) {
        return None;
    }
    // Helpers of their own for a test, whatever the pool has free.
    #[cfg(test)]
    if let Some(helpers) = tests::TEST_HELPERS.with(std::cell::Cell::get) {
        return (helpers > 0).then(|| (0..helpers).map(|_| None).collect());
    }
    let machine = craft3d_math::available_threads();
    let freeform = |solid: &Solid| solid.body.faces.iter().any(|f| is_freeform(&f.surface));
    if machine < 2 || craft3d_geom::allowance::scope().is_some() || !(freeform(a) || freeform(b)) {
        return None;
    }
    // One thread each, so that each helper gives its own back.
    let mut leases = Vec::new();
    while leases.len() < machine - 1 {
        let lease = craft3d_math::pool::lease(1);
        if lease.threads() == 0 {
            break;
        }
        leases.push(Some(lease));
    }
    (!leases.is_empty()).then_some(leases)
}

/// Which edges of a pair of faces [`lying_edges`] looks at.
#[derive(Clone, Copy)]
enum Lying<'e> {
    /// Every edge of either face near the other face.
    Near,
    /// The edges of either face that only one face of its body uses (the
    /// boundary of a sheet: these of A, these of B), which no second face
    /// of their own imprints.
    Boundary(&'e BTreeSet<EdgeId>, &'e BTreeSet<EdgeId>),
    /// The folds of either face (these of A, these of B: [`fold_edges`]),
    /// for faces that lie on one surface: the neighbour across a fold is
    /// tangent to the face, and no curve of it against the other face need
    /// be the edge, so each is imprinted from itself, as a sheet's boundary
    /// is.
    Fold(&'e BTreeSet<EdgeId>, &'e BTreeSet<EdgeId>),
}

/// The edges of `body` that one face uses, once.
fn boundary_edges(body: &Body) -> BTreeSet<EdgeId> {
    let mut uses: BTreeMap<EdgeId, usize> = BTreeMap::new();
    for face in &body.faces {
        for loop_ in face.loops.iter().filter_map(|&l| body.loop_(l)) {
            for coedge in &loop_.coedges {
                *uses.entry(coedge.edge).or_insert(0) += 1;
            }
        }
    }
    uses.into_iter()
        .filter(|&(_, n)| n == 1)
        .map(|(edge, _)| edge)
        .collect()
}

/// The most pieces [`edge_crossings`] halves an edge into, per edge of
/// the other face.
const CROSSING_PIECES: usize = 1 << 16;
/// How long, in tolerances, a piece of an edge must be (its chord) to be
/// taken to lie along another edge when it is within the tolerance of it
/// at nine places ([`edge_crossings`]): two curves that cross at an angle
/// θ are within the tolerance of each other over 2 / sin θ tolerances,
/// so only crossings flatter than about two degrees, within the
/// tolerance of each other over that length, read as a shared stretch.
const ALONG: f64 = 64.0;
/// Where an edge crosses another on one surface, when the pieces it takes
/// to tell are more than [`CROSSING_PIECES`].
const CROSSING_UNRESOLVED: Reason = "where an edge of one body crosses an edge of the other, on a surface both lie on, could not be told within the work allowed (the edges run close to each other, or bend more than can be bounded, over a long stretch)";

/// Adds to `cuts` where edge `id` of `own`, which lies on the surface of
/// face `face` of `other`, crosses an edge of that face: where it enters
/// or leaves the face. Both curves lie on one surface, so neither meets
/// the other's surface there and [`edge_cuts`] cannot see the place; it
/// is found between the two curves, for curves and surfaces of any kind.
///
/// Branch and bound over pairs of a piece of the edge and a piece of the
/// other edge, with two lower bounds on how near they come. The chords:
/// first, where both curves' bends are bounded and neither piece crosses
/// a corner of its spline (`hits::crosses_corner`), each piece lies within
/// `turn · h² / 2` of its chord (`hits::turn_bound_beside_corners`, h half
/// its range), the cheap test, main's; elsewhere (across a corner, a curve
/// that may jump, a bend not bounded)
/// `craft3d_geom::certify::pieces_apart` (the test `curves_apart` makes
/// of a pair, since 2026-11-29: one proof with the near look's, the
/// blends' and the mass's): each piece lies within a reach of its chord
/// (a line's none; an arc its sagitta up to half a turn, past that the
/// distance halfway round to its nearer end; a piece of a spline the
/// farthest control point of its Bézier pieces cut to it,
/// their convex hull, across its knots too, or within one Bézier piece
/// the error of linear interpolation `max |C''| / 8` where that is less;
/// any other that error), so the distance between the two chords (from
/// below, `segment_gap` less its rounding) less both reaches bounds the
/// distance between the pieces from below, and pieces side by side at
/// any distance beyond the tolerance are dropped as soon as their chords
/// hug them (at once for two lines). And the middle: the distance from
/// the middle of the edge's piece to the other piece (`nearest`) changes
/// along the piece by no more than the edge's speed bound
/// (`hits::speed_bound`, `NurbsCurve::speed_bound` for a spline) times the
/// change of parameter, so a middle further than the tolerance plus that
/// bound times the half width drops the pair. The longer piece of a pair
/// is halved, down to pieces of the edge a quarter of the tolerance long.
/// The bounds are proofs for every kind, a rational spline's too where
/// its weights are positive (until 2026-11-29 this said a rational
/// spline's were estimates; they have been proofs since rational faces
/// came in). Until 2026-11-29 each piece was held to its chord by
/// `hits::turn_bound · h² / 2` (h half its range), the second
/// derivative's bound inside each knot span: across a knot repeated as
/// often as the degree, where a spline's tangent turns at once (a
/// corner; a spline of degree 1 bends by 0 between its knots), a piece
/// does not keep within that of its chord, and a pair that meets at the
/// corner could be dropped. A piece
/// within the tolerance of the other edge at nine
/// places along it lies along that edge (the checker's measure of an edge
/// lying on something, sampled): the two share a stretch there, which
/// their vertices bound, and it is no crossing. Pieces left that follow
/// one another are one place where the edges meet: a vertex of either
/// edge within twice the tolerance of both edges there (next to a shared
/// stretch the run reaches from the vertex where it ends into it, all of
/// it as near the other edge), as a hit near an end is that end in
/// [`edge_cuts`]; else the point of the run nearest the other edge.
fn edge_crossings(
    own: &Solid,
    id: EdgeId,
    other: &Solid,
    face: usize,
    named: &[(Operand, FaceId)],
    tol: f64,
    cuts: &mut Vec<Cut>,
) -> Result<(), Stop> {
    let band = Band::of(tol);
    let edge = own.body.edge(id).ok_or(Stop::of(LOST))?;
    let (Some(start), Some(end)) = (own.body.vertex(edge.start), own.body.vertex(edge.end)) else {
        return Err(Stop::of(LOST));
    };
    let (t0, t1) = edge.range;
    let speed = super::hits::speed_bound(&edge.curve, edge.range);
    if !(speed.is_finite() && speed > 0.0 && t1 > t0) {
        return Err(Stop::of(LOST).at(named));
    }
    let edge_box = own.edge_box(id);
    let edge_bound = CurveBound::new(&edge.curve);
    for crossed in other.edges_near(face, |bx| bx.meets(&edge_box, band.apart())) {
        let piece = other.body.edge(crossed).ok_or(Stop::of(LOST))?;
        let (Some(p0), Some(p1)) = (other.body.vertex(piece.start), other.body.vertex(piece.end))
        else {
            return Err(Stop::of(LOST));
        };
        let distance = |t: f64| -> Result<f64, Stop> {
            nearest(&piece.curve, piece.range, edge.curve.eval(t))
                .map(|(_, d)| d)
                .ok_or(Stop::of(LOST).at(named))
        };
        let piece_bound = CurveBound::new(&piece.curve);
        // How much both curves bend, beside their corners (`None` without
        // a bound): only then is the other edge halved too, and a pair of
        // pieces across no corner of either is first told by its chords
        // less `turn · h² / 2` (the cheap test, as before 2026-11-29; the
        // merged one after it where that does not tell them apart: the
        // review of 2026-11-29, SHOULD 2, measured the merged test alone
        // 64 % dearer over `sheets.rs`).
        let bends = super::hits::turn_bound_beside_corners(&edge.curve, edge.range)
            .zip(super::hits::turn_bound_beside_corners(
                &piece.curve,
                piece.range,
            ))
            .filter(|(a, b)| a.is_finite() && b.is_finite());
        let other_speed = super::hits::speed_bound(&piece.curve, piece.range);
        let (e0, e1) = piece.range;
        // Pairs of a piece of the edge and a piece of the other edge.
        let mut open: Vec<(f64, f64, f64, f64)> = vec![(t0, t1, e0, e1)];
        let mut kept: Vec<(f64, f64, f64, f64)> = Vec::new();
        let mut pieces = 0_usize;
        while let Some((lo, hi, elo, ehi)) = open.pop() {
            pieces += 1;
            if pieces > CROSSING_PIECES {
                return Err(Stop::of(CROSSING_UNRESOLVED).at(named));
            }
            let (middle, half) = (0.5 * (lo + hi), 0.5 * (hi - lo));
            let (other_middle, other_half) = (0.5 * (elo + ehi), 0.5 * (ehi - elo));
            let reach = speed * half;
            // Apart by more than the tolerance where the chords of the
            // two pieces, less how far each piece can be from its chord,
            // are: two pieces running side by side at any distance
            // beyond the tolerance are told apart at once (the chords'
            // distance from below since the consolidation of 2026-11-28,
            // item 1 (b); the reaches since its item 5 (b)).
            // The cheap test holds only across no corner, and where the
            // other curve cannot jump (a speed bound: the edge's own is
            // finite here, or it was refused above); elsewhere the merged
            // one. (Both where the cheap one did not tell them apart cost
            // the section 76 % more over `sheets.rs` than the cheap one
            // alone, for pairs that the halving then tells apart anyway.)
            let cheap = bends.filter(|_| {
                other_speed.is_finite()
                    && !super::hits::crosses_corner(&edge.curve, (lo, hi))
                    && !super::hits::crosses_corner(&piece.curve, (elo, ehi))
            });
            let apart = match cheap {
                Some((bend, other_bend)) => {
                    let stray = 0.5 * (bend * half * half + other_bend * other_half * other_half);
                    let gap = segment_gap(
                        edge.curve.eval(lo),
                        edge.curve.eval(hi),
                        piece.curve.eval(elo),
                        piece.curve.eval(ehi),
                    );
                    gap - stray > tol
                }
                None => pieces_apart(&edge_bound, (lo, hi), &piece_bound, (elo, ehi), tol),
            };
            if apart {
                continue;
            }
            let d = nearest(&piece.curve, (elo, ehi), edge.curve.eval(middle))
                .map(|(_, d)| d)
                .ok_or(Stop::of(LOST).at(named))?;
            // (A NaN is dropped too.)
            if d.is_nan() || d > tol + reach {
                continue;
            }
            if reach <= band.placed() || !(hi > middle && middle > lo) {
                kept.push((lo, hi, middle, distance(middle)?));
                continue;
            }
            // (Only a piece much longer than the band in which a crossing
            // is within the tolerance of the other edge: a shorter one
            // around a crossing is within it at all nine places.)
            let mut along = edge.curve.eval(lo).distance(edge.curve.eval(hi)) >= ALONG * tol;
            for k in 0..=8 {
                if !along {
                    break;
                }
                let here = distance(lo + (hi - lo) * f64::from(k) / 8.0)?;
                if here.is_nan() || here > tol {
                    along = false;
                    break;
                }
            }
            if along {
                continue;
            }
            // The longer piece is halved (the other edge's only where
            // both bend by a known amount); depth first, the lower half
            // first.
            if bends.is_some()
                && other_speed * other_half > reach
                && ehi > other_middle
                && other_middle > elo
            {
                open.push((lo, hi, other_middle, ehi));
                open.push((lo, hi, elo, other_middle));
            } else {
                open.push((middle, hi, elo, ehi));
                open.push((lo, middle, elo, ehi));
            }
        }
        // A piece of the edge may be kept with more than one piece of the
        // other edge: once, in order along the edge (the pieces are
        // halves of halves of the edge's range, so the same piece has the
        // same ends).
        kept.sort_by(|p, q| p.0.total_cmp(&q.0));
        kept.dedup_by(|p, q| p.0 == q.0);
        // Runs of pieces that follow one another, each one place: the
        // range of the run, and the parameter and distance of its point
        // nearest the other edge.
        let mut runs: Vec<(f64, f64, f64, f64)> = Vec::new();
        for (lo, hi, t, d) in kept {
            match runs.last_mut() {
                Some(run) if run.1 == lo => {
                    run.1 = hi;
                    if d < run.3 {
                        (run.2, run.3) = (t, d);
                    }
                }
                _ => runs.push((lo, hi, t, d)),
            }
        }
        for (lo, hi, t, d) in runs {
            if d > tol {
                continue;
            }
            // A vertex of either edge in the run, on both edges, is the
            // place: next to a stretch the two share, the run reaches
            // from the vertex where the stretch ends into it, every point
            // of it as near the other edge as the place.
            let at = edge.curve.eval(t);
            let on_both = |v: Vec3| {
                locate(&edge.curve, (lo, hi), v, band.apart()).is_some()
                    && locate(&piece.curve, piece.range, v, band.apart()).is_some()
            };
            let point = [start.point, end.point, p0.point, p1.point]
                .into_iter()
                .filter(|&v| on_both(v))
                .min_by(|v, w| v.distance(at).total_cmp(&w.distance(at)))
                .unwrap_or(at);
            let (a_edge, b_edge) = match own.operand {
                Operand::A => (Some(id), Some(crossed)),
                Operand::B => (Some(crossed), Some(id)),
            };
            cuts.push(Cut {
                t: 0.0,
                point,
                a_edge,
                b_edge,
                end: false,
                hit: None,
            });
        }
    }
    Ok(())
}

/// Where the surfaces of face `fa` of A and `fb` of B only touch (geometry
/// gave points and no curve), the edges of either face that lie on the
/// other face's surface, imprinted on the other face from their own
/// curves; and where the faces lie on one surface (`Lying::Boundary`),
/// the boundary edges of either face (used by one face of their body: a
/// sheet's rim), which have no second face to imprint them, as a solid's
/// edges have, so that the face of the other body is divided where the
/// sheet on it ends, from where the rim enters the face to where it
/// leaves it ([`edge_crossings`]).
///
/// Two surfaces tangent along a curve with no closed form (the face of a
/// fillet, exact or approximated, against the faces it rounds; a rational
/// cylinder lying on a plane) meet in a curve along which the distance
/// between them has a valley of minima: the numeric intersection settles
/// it as touches, a disc of samples on one side around each. Where that
/// curve is the boundary of either face (the border between a fillet and
/// the strip of a tool that lies on the face it rounds), the face of the
/// other body has to be divided along it, as along any edge of one body
/// lying on a face of the other, and nothing else gives that curve: the
/// faces on either side of the edge either touch the other face too or
/// lie on its surface. So here every edge of either face near the other
/// face that comes within the tolerance of its surface is cut where it
/// meets that surface's face boundary (`edge_cuts`, as for any pair), and
/// each piece that lies on the surface at five places is a stretch of
/// touch along that edge, judged against both faces by [`clip`] like any
/// other curve in which they meet. A piece already imprinted on the same
/// face by another pair of faces (its middle on such a stretch) is left
/// out. An edge of neither face divides nothing where surfaces only
/// touch: on both sides of such a touch the face is on the same side of
/// the other body.
#[allow(clippy::too_many_arguments)]
fn lying_edges(
    a: &Solid,
    fa: usize,
    b: &Solid,
    fb: usize,
    which: Lying,
    vertices: &mut Vertices,
    tolerance: &Tolerance,
    kept: Option<Kept>,
    sections: &mut Sections,
) -> Result<(), Stop> {
    let tol = tolerance.linear;
    let named = [a.name(fa), b.name(fb)];
    let (oa, ob) = (a.outline(fa)?, b.outline(fb)?);
    let (Some(box_a), Some(box_b)) = (a.boxes.get(fa), b.boxes.get(fb)) else {
        return Err(Stop::of(LOST));
    };
    let Some(near) = overlap(box_a, box_b, Band::of(tol).apart()) else {
        return Ok(());
    };
    let reach = EDGE_REACH * tol;
    let (boundary_a, boundary_b) = match which {
        Lying::Near => (None, None),
        Lying::Boundary(of_a, of_b) | Lying::Fold(of_a, of_b) => (Some(of_a), Some(of_b)),
    };
    // The edges of each face that come within the tolerance of the other
    // face's surface somewhere (nine places along them).
    let close = |own: &Solid,
                 face: usize,
                 other: Sheet,
                 boundary: Option<&BTreeSet<EdgeId>>|
     -> Result<Vec<EdgeId>, Stop> {
        let mut found = Vec::new();
        for id in own.edges_near(face, |bx| bx.meets(&near, reach)) {
            if boundary.is_some_and(|b| !b.contains(&id)) {
                continue;
            }
            let edge = own.body.edge(id).ok_or(Stop::of(LOST))?;
            let (t0, t1) = edge.range;
            if (0..=8).any(|k| {
                let t = t0 + (t1 - t0) * f64::from(k) / 8.0;
                surface_distance(other, edge.curve.eval(t)) <= tol
            }) {
                found.push(id);
            }
        }
        Ok(found)
    };
    let (mut of_a, mut of_b) = (
        close(a, fa, ob.sheet(), boundary_a)?,
        close(b, fb, oa.sheet(), boundary_b)?,
    );
    // A fold that a stretch already runs along (where its neighbour's curve
    // is the edge: every fold of a fillet's tool, built exactly) is left to
    // it, and so one that the stretches cover all along: imprinted from
    // itself beside them it asked for edges for nothing (the benchmark's
    // tools, up to 15 % more), or divided a face into slivers where the two
    // end apart (`not_imprinted`).
    if matches!(which, Lying::Fold(..)) {
        of_a = not_imprinted(a, of_a, Operand::A, fb, vertices, sections, tol)?;
        of_b = not_imprinted(b, of_b, Operand::B, fa, vertices, sections, tol)?;
    }
    if of_a.is_empty() && of_b.is_empty() {
        return Ok(());
    }
    let mut found = Vec::new();
    edge_cuts(a, fa, ob, &near, None, &named, tolerance, kept, &mut found)?;
    edge_cuts(b, fb, oa, &near, None, &named, tolerance, kept, &mut found)?;
    // A boundary edge lies on the other face's surface, and so do that
    // face's own edges: no edge meets the other's surface where the two
    // cross, so where the boundary edge enters or leaves the other face
    // is found between the curves themselves. So for a fold of a face on
    // the other's surface.
    if matches!(which, Lying::Boundary(..) | Lying::Fold(..)) {
        for &id in &of_a {
            edge_crossings(a, id, b, fb, &named, tol, &mut found)?;
        }
        for &id in &of_b {
            edge_crossings(b, id, a, fa, &named, tol, &mut found)?;
        }
    }
    for (own, edges, other, operand) in [
        (a, &of_a, ob.sheet(), Operand::A),
        (b, &of_b, oa.sheet(), Operand::B),
    ] {
        for &id in edges {
            let edge = own.body.edge(id).ok_or(Stop::of(LOST))?;
            let (t0, t1) = edge.range;
            // The edge cut where it meets the other surface's boundary.
            let mut at: Vec<f64> = vec![t0, t1];
            for cut in &found {
                let mine = match operand {
                    Operand::A => cut.a_edge,
                    Operand::B => cut.b_edge,
                };
                if mine == Some(id)
                    && let Some(t) = locate(&edge.curve, edge.range, cut.point, tol)
                {
                    at.push(t);
                }
            }
            at.sort_by(f64::total_cmp);
            at.dedup();
            // On the surface by proof (`geom::certify`: the distance from
            // the curve to the surface bounded over every piece, pieces
            // halved where the bound is over the tolerance, at most
            // `LYING_PIECES`); five places first, to turn away the many
            // edges that are not, cheaply. A proof not reached is no
            // imprint: samples alone took a circle 5e4 tolerances off a
            // surface between them for one lying on it.
            let shape = CurveBound::new(&edge.curve);
            let lies = |from: f64, to: f64| {
                let near = (0..=4).all(|k| {
                    let t = from + (to - from) * f64::from(k) / 4.0;
                    surface_distance(other, edge.curve.eval(t)) <= tol
                });
                if !near {
                    return false;
                }
                let Some(start) = other.project(edge.curve.eval(from)) else {
                    return false;
                };
                let within = Within {
                    target: tol,
                    most: LYING_PIECES,
                };
                curve_on_surface(&shape, (from, to), other.surface, Some(start), &[], within)
                    .is_ok()
            };
            // Consecutive pieces that lie on the surface, as one.
            let mut pieces: Vec<(f64, f64)> = Vec::new();
            for (&from, &to) in at.iter().zip(at.iter().skip(1)) {
                if to > from && lies(from, to) {
                    match pieces.last_mut() {
                        Some(last) if last.1 == from => last.1 = to,
                        _ => pieces.push((from, to)),
                    }
                }
            }
            // The stretches already on the face the edge lies on: a piece
            // is cut where one of them ends on it, and what lies along
            // one of them (its middle on it) is left out.
            let on_face = |s: &&Stretch| match operand {
                Operand::A => s.fb == fb,
                Operand::B => s.fa == fa,
            };
            let mut uncovered: Vec<(f64, f64)> = Vec::new();
            for (from, to) in pieces {
                let mut cuts = vec![from, to];
                for stretch in sections.stretches.iter().filter(on_face) {
                    for vertex in [stretch.start, stretch.end] {
                        if let Some(&p) = vertices.points.get(vertex)
                            && let Some(t) = locate(&edge.curve, (from, to), p, tol)
                            && t > from
                            && t < to
                        {
                            cuts.push(t);
                        }
                    }
                }
                cuts.sort_by(f64::total_cmp);
                cuts.dedup();
                for (&lo, &hi) in cuts.iter().zip(cuts.iter().skip(1)) {
                    let middle = edge.curve.eval(0.5 * (lo + hi));
                    let imprinted = sections
                        .stretches
                        .iter()
                        .filter(on_face)
                        .any(|s| locate(&s.curve, s.range, middle, tol).is_some());
                    if hi > lo && !imprinted {
                        match uncovered.last_mut() {
                            Some(last) if last.1 == lo => last.1 = hi,
                            _ => uncovered.push((lo, hi)),
                        }
                    }
                }
            }
            for (from, to) in uncovered {
                let whole = from <= t0 && to >= t1;
                let meeting = MeetingCurve {
                    curve: edge.curve.clone(),
                    range: (from, to),
                    closed: whole && edge.start == edge.end,
                    tangent: true,
                    exact: true,
                    deviation: 0.0,
                };
                clip(
                    &meeting, &found, a, fa, b, fb, vertices, tolerance, kept, sections,
                )?;
            }
        }
    }
    Ok(())
}

#[cfg(test)]
#[path = "section_along_review.rs"]
mod along_review;

#[cfg(test)]
pub(super) mod tests {
    use craft3d_math::Portable;
    thread_local! {
        /// Booleans on this thread work without covers (`cover.rs`), to
        /// hold them to the results with covers bit for bit.
        pub(in crate::boolean) static NO_COVERS: std::cell::Cell<bool> =
            const { std::cell::Cell::new(false) };
        /// The pairs of faces whose surfaces booleans on this thread
        /// intersected.
        pub(in crate::boolean) static PAIRS_MET: std::cell::Cell<usize> =
            const { std::cell::Cell::new(0) };
        /// Booleans on this thread meet no pairs ahead (`Ahead`).
        pub(in crate::boolean) static NO_AHEAD: std::cell::Cell<bool> =
            const { std::cell::Cell::new(false) };
        /// Booleans on this thread get this many helpers, not from the
        /// process's pool (a test's own, whatever other tests hold).
        pub(in crate::boolean) static TEST_HELPERS: std::cell::Cell<Option<usize>> =
            const { std::cell::Cell::new(None) };
        /// Helpers of booleans on this thread panic on their first pair.
        pub(in crate::boolean) static HELPERS_PANIC: std::cell::Cell<bool> =
            const { std::cell::Cell::new(false) };
        /// The pairs helpers met ahead of the last section on this
        /// thread.
        pub(in crate::boolean) static WARMED: std::cell::Cell<usize> =
            const { std::cell::Cell::new(0) };
        /// A search for the nearest point of a spline on this thread
        /// that runs out of stretches answers with the nearest sample it
        /// has, as all did before 2026-11-21, and is not done again by
        /// the curve's pieces (`craft3d_geom::Search::Stretches`).
        pub(in crate::boolean) static NO_PIECES: std::cell::Cell<bool> =
            const { std::cell::Cell::new(false) };
        /// Booleans on this thread note no pair of faces whose curve has
        /// no cut at a place taken to an end of its edge (`clip`,
        /// `Sections::near`), so an imprint left open there is refused as
        /// lost, as all were before 2026-11-22.
        pub(in crate::boolean) static END_ONLY: std::cell::Cell<bool> =
            const { std::cell::Cell::new(false) };
    }

    use super::*;
    use craft3d_geom::{Cylinder, Plane, Sphere, Torus};

    /// Helpers that panicked, over the process (only those of a boolean
    /// run with [`HELPERS_PANIC`]).
    pub(in crate::boolean) static HELPERS_PANICKED: std::sync::atomic::AtomicUsize =
        std::sync::atomic::AtomicUsize::new(0);

    /// A block with a freeform roof, and a smaller one inside it whose roof
    /// runs close below (as the hollow of a shell does): their roofs are
    /// met numerically.
    fn nested_roofs(k: f64, nurbs: bool) -> (craft3d_topo::Body, craft3d_topo::Body) {
        use craft3d_math::Frame;
        let frame = |origin: Vec3| Frame::new(origin * k, Vec3::Z, Vec3::X).unwrap();
        let outer = craft3d_testkit::trimmed::domed_block(
            &frame(Vec3::ZERO),
            4.0 * k,
            3.0 * k,
            2.0 * k,
            nurbs,
        )
        .unwrap()
        .body;
        let inner = craft3d_testkit::trimmed::domed_block(
            &frame(Vec3::new(0.2, 0.2, 0.1)),
            3.6 * k,
            2.6 * k,
            1.75 * k,
            !nurbs,
        )
        .unwrap()
        .body;
        (outer, inner)
    }

    /// Helpers that panic (each on its first pair) change nothing of the
    /// section: it meets those pairs itself, and its result is the one it
    /// gives without helpers (before 2026-11-05 the scope panicked in its
    /// place, its result lost).
    #[test]
    fn a_helper_that_panics_leaves_the_section_its_result() {
        use super::super::{BooleanOp, boolean};
        use std::sync::atomic::Ordering;
        let tolerance = Tolerance::default();
        let (outer, inner) = nested_roofs(1.0, true);
        let before = HELPERS_PANICKED.load(Ordering::Relaxed);
        for op in [BooleanOp::Subtract, BooleanOp::Intersect] {
            HELPERS_PANIC.with(|c| c.set(true));
            TEST_HELPERS.with(|c| c.set(Some(2)));
            let with = boolean(&outer, &inner, op, &tolerance).map_err(|e| e.to_string());
            TEST_HELPERS.with(|c| c.set(None));
            HELPERS_PANIC.with(|c| c.set(false));
            NO_AHEAD.with(|c| c.set(true));
            let without = boolean(&outer, &inner, op, &tolerance).map_err(|e| e.to_string());
            NO_AHEAD.with(|c| c.set(false));
            match (&with, &without) {
                (Ok(x), Ok(y)) => assert!(x == y, "{op:?}: the results differ"),
                (Err(x), Err(y)) => assert_eq!(x, y, "{op:?}"),
                _ => panic!("{op:?}: {:?} against {:?}", with.is_ok(), without.is_ok()),
            }
        }
        assert!(
            HELPERS_PANICKED.load(Ordering::Relaxed) > before,
            "no helper panicked"
        );
    }

    /// The helpers stop past the last pair with a freeform face (and give
    /// their threads back), whatever the section still has to do: pairs
    /// of analytic faces meet in closed form.
    #[test]
    fn helpers_stop_past_the_last_freeform_pair() {
        use super::super::{Operand, Vertices};
        use std::sync::atomic::Ordering;
        let tolerance = Tolerance::default();
        let (outer, _) = nested_roofs(1.0, true);
        let frame = craft3d_math::Frame::new(Vec3::new(0.5, 0.5, -1.0), Vec3::Z, Vec3::X).unwrap();
        let slab = crate::primitives::block(&frame, 3.0, 2.0, 1.5).unwrap();
        let mut vertices = Vertices::new(0.5e-6, 2e-6);
        let a = prepare(&outer, Operand::A, &mut vertices, &tolerance, true).unwrap();
        let b = prepare(&slab, Operand::B, &mut vertices, &tolerance, true).unwrap();
        let mut ahead = Ahead::new(&a, &b, tolerance.linear, 2);
        let roof = outer
            .faces
            .iter()
            .position(|f| is_freeform(&f.surface))
            .unwrap();
        // The roof is the block's last face: its pairs are the last.
        let last = ahead.pairs.iter().rposition(|&(fa, _)| fa == roof).unwrap();
        assert_eq!(ahead.freeform_until, last + 1, "{:?}", ahead.pairs);
        // Were the last freeform pair earlier, the helpers would stop there.
        ahead.freeform_until = ahead.pairs.len() / 3;
        // Everything within reach: one helper (on this thread) looks at
        // the pairs up to the last freeform one, and stops there.
        ahead.frontier.store(ahead.pairs.len(), Ordering::Release);
        ahead.help(&a, &b, &tolerance);
        assert_eq!(ahead.next.load(Ordering::Acquire), ahead.freeform_until);
        assert!(!ahead.done.load(Ordering::Acquire), "it stopped by itself");
    }

    /// Pairs met ahead of the section on helper threads (`Ahead`) change
    /// nothing it gives or asks: the same results bit for bit, and the
    /// section's own covers asked the very same questions (a cover's
    /// answers depend on what it was asked before: past `OFTEN` questions
    /// its finer front, past `NODES` nodes no more; so equal histories are
    /// what makes a cover at its cap answer the same with helpers and
    /// without, on one core, in the browser and under a bound), at three
    /// scales, Bézier and NURBS roofs.
    #[test]
    fn pairs_met_ahead_change_nothing_the_section_gives_or_asks() {
        use super::super::{BooleanOp, Operand, Vertices, boolean};
        let mut warmed = 0;
        for k in [1e-3, 1.0, 1e6] {
            let tolerance = Tolerance {
                linear: 1e-6 * k,
                ..Tolerance::default()
            };
            for nurbs in [false, true] {
                let (outer, inner) = nested_roofs(k, nurbs);
                for op in [BooleanOp::Subtract, BooleanOp::Intersect, BooleanOp::Union] {
                    let name = format!("{op:?} at {k}, nurbs {nurbs}");
                    let run = |off: bool| {
                        NO_AHEAD.with(|c| c.set(off));
                        TEST_HELPERS.with(|c| c.set(Some(3)));
                        WARMED.with(|n| n.set(0));
                        let made =
                            boolean(&outer, &inner, op, &tolerance).map_err(|e| e.to_string());
                        TEST_HELPERS.with(|c| c.set(None));
                        NO_AHEAD.with(|c| c.set(false));
                        (made, WARMED.with(std::cell::Cell::get))
                    };
                    let ((with, met), (without, _)) = (run(false), run(true));
                    warmed += met;
                    match (&with, &without) {
                        (Ok(x), Ok(y)) => assert!(x == y, "{name}: the results differ"),
                        (Err(x), Err(y)) => assert_eq!(x, y, "{name}"),
                        _ => panic!("{name}: {:?} against {:?}", with.is_ok(), without.is_ok()),
                    }
                }
                // The section alone, on fresh operands: its covers asked
                // the same, and the same sections.
                let asked = |off: bool| {
                    NO_AHEAD.with(|c| c.set(off));
                    TEST_HELPERS.with(|c| c.set(Some(3)));
                    let mut vertices = Vertices::new(0.5e-6 * k, 2e-6 * k);
                    let a = prepare(&outer, Operand::A, &mut vertices, &tolerance, true).unwrap();
                    let b = prepare(&inner, Operand::B, &mut vertices, &tolerance, true).unwrap();
                    let made = section(&a, &b, &mut vertices, &tolerance, None)
                        .map(|s| (s.touches.len(), s.edge_meets.len()))
                        .map_err(|_| ());
                    TEST_HELPERS.with(|c| c.set(None));
                    NO_AHEAD.with(|c| c.set(false));
                    (made, a.cover_history(), b.cover_history())
                };
                let (with, without) = (asked(false), asked(true));
                assert_eq!(with, without, "at {k}, nurbs {nurbs}");
                assert!(
                    with.1.iter().chain(&with.2).any(Option::is_some),
                    "covers were asked"
                );
            }
        }
        // Helpers of the test's own met pairs.
        assert!(warmed > 0, "no pair was met ahead");
    }

    /// What a boolean asks of the ledger (`craft3d_geom::allowance::asked`)
    /// and what it gives are the same with no helper and with one, two,
    /// three or seven: at its end, and under bounds on the ledger placed
    /// across it, where it is refused in the same words naming the same
    /// faces, having asked the same to the unit. Until 2026-12-14 the
    /// outlines the section made for its helpers were charged when made,
    /// a few pairs before the section reached them: under a bound the
    /// section stopped elsewhere with helpers than without, and was
    /// charged the outlines past its stop. Nested domed blocks, Bézier
    /// and NURBS roofs, at three scales.
    #[test]
    fn the_ledger_and_the_words_do_not_depend_on_the_helpers() {
        use super::super::{BooleanOp, boolean};
        use craft3d_geom::allowance::{asked_within, measured_asked};
        let digest = |text: String| {
            text.bytes().fold(0xcbf2_9ce4_8422_2325_u64, |h, b| {
                (h ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3)
            })
        };
        let mut refused = 0;
        for k in [1e-3, 1.0, 1e6] {
            let tolerance = Tolerance {
                linear: 1e-6 * k,
                ..Tolerance::default()
            };
            for nurbs in [false, true] {
                let (outer, inner) = nested_roofs(k, nurbs);
                let op = BooleanOp::Subtract;
                let run = |helpers: Option<usize>, bound: u64| {
                    NO_AHEAD.with(|c| c.set(helpers.is_none()));
                    TEST_HELPERS.with(|c| c.set(helpers));
                    let (made, asked) = measured_asked(|| {
                        asked_within(bound, || boolean(&outer, &inner, op, &tolerance))
                    });
                    TEST_HELPERS.with(|c| c.set(None));
                    NO_AHEAD.with(|c| c.set(false));
                    let made = match made {
                        Ok(m) => format!("built, {:016x}", digest(format!("{:?}", m.body))),
                        Err(e) => format!("refused: {e}"),
                    };
                    (made, asked)
                };
                let (whole_made, whole) = run(None, u64::MAX);
                assert!(whole_made.starts_with("built"), "{whole_made}");
                let mut bounds = vec![u64::MAX];
                bounds.extend((1..6).map(|i| whole / 6 * i));
                for bound in bounds {
                    let alone = run(None, bound);
                    if alone.0.starts_with("refused") {
                        refused += 1;
                    }
                    for helpers in [1, 2, 3, 7] {
                        assert_eq!(
                            run(Some(helpers), bound),
                            alone,
                            "at {k}, nurbs {nurbs}, bound {bound} of {whole}, {helpers} helpers"
                        );
                    }
                }
            }
        }
        assert!(refused > 0, "no bound was reached");
    }

    /// A closed spline (a cubic through eight points round a circle of
    /// radius `r`, clamped where it starts and ends, as a trace of a
    /// closed meeting curve is) and the cut at parameter `t` of it, an
    /// edge's crossing (`a_edge` 7).
    /// A stretch's end is moved only along the passage of its cut: a loop
    /// that comes back to the vertex at its other end, nearer to it there,
    /// does not give the start that parameter.
    #[test]
    fn an_end_is_moved_along_its_own_passage_only() {
        for k in [1e-3, 1.0, 1e6] {
            let (curve, _, cut) = loop_and_place(10.0 * k, 0.0);
            let guard = 2e-6 * k;
            // The vertex lies on the curve just before its end, where the
            // loop comes back, and within the guard of the cut's point.
            let vertex = curve.eval(1.0 - 1e-8);
            assert!(vertex.distance(cut.point) < guard);
            let at = nearest_to_vertex(&curve, (cut, 0.0), (0.0, 1.0), vertex, guard);
            assert_eq!(at, 0.0, "scale {k}");
            // On its own passage (the same curve with the cut at its end)
            // the nearer point is taken.
            let end = Cut {
                t: 1.0 - 2e-8,
                point: curve.eval(1.0 - 2e-8),
                ..cut
            };
            let moved = nearest_to_vertex(&curve, (end, end.t), (0.5, 1.0), vertex, guard);
            assert!(
                curve.eval(moved).distance(vertex) < 1e-9 * k,
                "scale {k}: {}",
                curve.eval(moved).distance(vertex)
            );
            // The vertex at the cut's point: nothing moves.
            assert!(end.point.distance(vertex) < guard);
            assert!(end.point.distance(vertex) > 1e-9 * k);
            let same = nearest_to_vertex(&curve, (end, end.t), (0.5, 1.0), end.point, guard);
            assert_eq!(same, end.t);
        }
    }

    fn loop_and_place(r: f64, t: f64) -> (Curve3, (f64, f64), Cut) {
        let mut ctrl: Vec<Vec3> = (0..8)
            .map(|i| {
                let a = std::f64::consts::TAU * f64::from(i) / 8.0;
                Vec3::new(r * a.pcos(), r * a.psin(), 0.0)
            })
            .collect();
        ctrl.push(ctrl[0]);
        let mut knots = vec![0.0; 4];
        knots.extend((1..6).map(|i| f64::from(i) / 6.0));
        knots.extend([1.0; 4]);
        let curve = Curve3::Nurbs(craft3d_geom::NurbsCurve::polynomial(3, knots, ctrl).unwrap());
        let place = Cut {
            t,
            point: curve.eval(t),
            a_edge: Some(EdgeId(7)),
            b_edge: None,
            end: false,
            hit: None,
        };
        (curve, (0.0, 1.0), place)
    }

    /// The parameter on `curve` (over 0 to 1) whose point is `d` from its
    /// start (`from_end`: from its end), by bisection over the first
    /// tenth, where the distance from that end grows.
    fn at_distance(curve: &Curve3, from_end: bool, d: f64) -> f64 {
        let end = curve.eval(if from_end { 1.0 } else { 0.0 });
        let at = |s: f64| if from_end { 1.0 - s } else { s };
        let (mut lo, mut hi) = (0.0, 0.1);
        for _ in 0..200 {
            let mid = 0.5 * (lo + hi);
            if curve.eval(at(mid)).distance(end) < d {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        at(0.5 * (lo + hi))
    }

    /// The seam of a closed curve a tolerance or two from a place where an
    /// edge meets a surface, on either side of it, is that place
    /// (`ends_at_places`; the sea kayak's stitch holes, repros 21 to 24,
    /// refused "two points closer together than the tolerance can tell
    /// apart" before); one further than the guard, one within half the
    /// tolerance (one with it as any two cuts are, as before), or one the curve comes
    /// back to only round the loop, is not; an open curve's end is as it
    /// was. At three scales.
    #[test]
    fn the_seam_of_a_closed_curve_next_to_a_place_is_that_place() {
        for k in [1e-3, 1.0, 1e6] {
            let (tol, r) = (1e-2 * k, 10.0 * k);
            let guard = 2.0 * tol;
            let (curve, ..) = loop_and_place(r, 0.0);
            for (from_seam, taken) in [(1.5, true), (0.8, true), (2.5, false), (0.3, false)] {
                for t in [
                    at_distance(&curve, false, from_seam * tol),
                    at_distance(&curve, true, from_seam * tol),
                ] {
                    let (curve, range, place) = loop_and_place(r, t);
                    let seam = Cut {
                        t: 0.0,
                        point: curve.eval(0.0),
                        a_edge: None,
                        b_edge: None,
                        end: true,
                        hit: None,
                    };
                    let d = seam.point.distance(place.point);
                    assert!(
                        (d - from_seam * tol).abs() < 0.1 * tol,
                        "{d} for {from_seam} tolerances at {k}"
                    );
                    let along = vec![seam, place];
                    let found = ends_at_places(along, &curve, range, true, (0.5 * tol, guard));
                    assert_eq!(found.len(), 2, "at {k}");
                    let first = found[0];
                    assert_eq!(first.t, 0.0, "the seam stays where it is, at {k}");
                    if taken {
                        assert!(!first.end, "at {k}, {from_seam} from the seam at {t}");
                        assert_eq!(first.point, place.point, "at {k}");
                        assert_eq!(first.a_edge, Some(EdgeId(7)), "at {k}");
                    } else {
                        assert!(first.end, "at {k}, {from_seam} from the seam at {t}");
                        assert_eq!(first.point, seam.point, "at {k}");
                    }
                }
            }
            // A place halfway round the loop that the seam is near in
            // space only (the loop pinched there) is not taken: a loop
            // whose control points come back past the seam.
            let (curve, range, _) = loop_and_place(r, 0.5);
            let far = Cut {
                t: 0.5,
                point: curve.eval(0.0) + Vec3::new(0.0, tol, 0.0),
                a_edge: Some(EdgeId(7)),
                b_edge: None,
                end: false,
                hit: None,
            };
            let seam = Cut {
                t: 0.0,
                point: curve.eval(0.0),
                a_edge: None,
                b_edge: None,
                end: true,
                hit: None,
            };
            let found = ends_at_places(vec![seam, far], &curve, range, true, (0.5 * tol, guard));
            assert!(found[0].end, "at {k}: {:?}", found[0]);
            // An open curve's end next to a place it stays at is dropped
            // for the place, as before.
            let (curve, _, place) = loop_and_place(r, at_distance(&curve, false, 1.5 * tol));
            let start = Cut {
                t: 0.0,
                point: curve.eval(0.0),
                a_edge: None,
                b_edge: None,
                end: true,
                hit: None,
            };
            let end = Cut {
                t: 0.5,
                point: curve.eval(0.5),
                a_edge: None,
                b_edge: None,
                end: true,
                hit: None,
            };
            let found = ends_at_places(
                vec![start, place, end],
                &curve,
                (0.0, 0.5),
                false,
                (0.5 * tol, guard),
            );
            assert_eq!(found.len(), 2, "at {k}: {found:?}");
            assert_eq!(found[0].point, place.point, "at {k}");
        }
    }

    /// The re-ask with the smaller face's room (`in_room`, the Garabit
    /// valley's finding 5), held without a terrain: a meeting that cannot
    /// be traced wherever its box reaches a "lake" beside a small face is
    /// asked again in the small face's room, which holds both faces where
    /// they overlap and leaves the lake out; at three scales.
    #[test]
    fn a_meeting_that_fails_in_the_larger_faces_room_is_asked_in_the_smaller_ones() {
        use std::cell::RefCell;
        for k in [1e-3, 1.0, 1e3] {
            let tol = 1e-6 * k;
            let at = |lo: [f64; 3], hi: [f64; 3]| {
                Bbox3::from_points([
                    Vec3::new(lo[0] * k, lo[1] * k, lo[2] * k),
                    Vec3::new(hi[0] * k, hi[1] * k, hi[2] * k),
                ])
            };
            // A terrain face 1 km across and a pit's bottom, 30 × 20 m.
            let terrain = at([0.0, -500.0, 700.0], [1000.0, 500.0, 800.0]);
            let pit = at([400.0, 112.0, 735.0], [430.0, 132.0, 735.0]);
            // A lake 12 m beside the pit: within the terrain's room (about
            // 18 m), not within the pit's (about half a metre).
            let lake = Vec3::new(415.0 * k, 100.0 * k, 735.0 * k);
            let room = room_of_boxes(tol, &terrain, &pit);
            let within = overlap(&terrain, &pit, room).unwrap();
            assert!(within.contains(lake, 0.0), "the lake is in the larger room");
            let asked = RefCell::new(Vec::new());
            let traced = |b: &Bbox3| {
                asked.borrow_mut().push(*b);
                if b.contains(lake, 0.0) {
                    Err(GeomError::NoConvergence(
                        "an intersection curve needs more points than the cap allows",
                    ))
                } else {
                    Ok(*b)
                }
            };
            let used = in_room(&terrain, &pit, &within, room, tol, traced).unwrap();
            assert_eq!(asked.borrow().len(), 2, "asked again once at {k}");
            assert!(!used.contains(lake, 0.0), "at {k}");
            // Still everything of both faces where they overlap.
            let both = overlap(&terrain, &pit, 0.0).unwrap();
            let (lo, hi) = both.corners().unwrap();
            assert!(used.contains(lo, 0.0) && used.contains(hi, 0.0), "at {k}");
            // What cannot be traced in the smaller room either is refused
            // with the first reason.
            let never =
                |_: &Bbox3| -> Result<(), GeomError> { Err(GeomError::Unsupported("first")) };
            assert!(matches!(
                in_room(&terrain, &pit, &within, room, tol, never),
                Err(GeomError::Unsupported("first"))
            ));
            // Another failure is not asked again.
            let count = RefCell::new(0);
            let invalid = |_: &Bbox3| -> Result<(), GeomError> {
                *count.borrow_mut() += 1;
                Err(GeomError::InvalidParameter("other"))
            };
            assert!(matches!(
                in_room(&terrain, &pit, &within, room, tol, invalid),
                Err(GeomError::InvalidParameter("other"))
            ));
            assert_eq!(*count.borrow(), 1);
            // Faces of one size have no smaller room: asked once.
            let other = at([400.0, 112.0, 735.0], [1400.0, 1112.0, 835.0]);
            let room = room_of_boxes(tol, &terrain, &other);
            let within = overlap(&terrain, &other, room).unwrap();
            let count = RefCell::new(0);
            let fails = |_: &Bbox3| -> Result<(), GeomError> {
                *count.borrow_mut() += 1;
                Err(GeomError::NoConvergence("first"))
            };
            assert!(in_room(&terrain, &other, &within, room, tol, fails).is_err());
            assert_eq!(*count.borrow(), 1, "at {k}");
        }
    }

    /// Of the refusals of one pair, the net's stands where only a later
    /// box or the march taken up again gave it (`standing`): there the
    /// march answered and the net refused what it gave, and the pair is
    /// refused in the net's words, not in those of the first box's
    /// refusal (the nineteenth review: a row of wells, mirrored, whose
    /// first box stalled, refused in the words of faces lying on one
    /// another over part). A first refusal by the net, or two of other
    /// kinds, stand as before. (The boxes of the tests about it.)
    #[test]
    fn a_later_refusal_by_the_net_stands_over_a_first_of_another_kind() {
        let net = GeomError::NoConvergence(craft3d_geom::intersect::UNSEPARATED);
        assert!(refused_by_the_net(&net));
        let stalled = GeomError::NoConvergence("first");
        assert!(!refused_by_the_net(&stalled));
        assert_eq!(standing(stalled.clone(), net.clone()), net);
        assert_eq!(standing(net.clone(), stalled.clone()), net);
        assert_eq!(
            standing(stalled.clone(), GeomError::Unsupported("second")),
            stalled
        );
        // Through the boxes: the larger room stalls, the smaller one is
        // refused by the net, then the march taken up again stalls too.
        let tol = 1e-6;
        let at = |lo: [f64; 3], hi: [f64; 3]| {
            Bbox3::from_points([
                Vec3::new(lo[0], lo[1], lo[2]),
                Vec3::new(hi[0], hi[1], hi[2]),
            ])
        };
        let terrain = at([0.0, -500.0, 700.0], [1000.0, 500.0, 800.0]);
        let pit = at([400.0, 112.0, 735.0], [430.0, 132.0, 735.0]);
        let lake = Vec3::new(415.0, 100.0, 735.0);
        let room = room_of_boxes(tol, &terrain, &pit);
        let within = overlap(&terrain, &pit, room).unwrap();
        let once = |b: &Bbox3| -> Result<SurfaceMeeting, GeomError> {
            Err(if b.contains(lake, 0.0) {
                stalled.clone()
            } else {
                net.clone()
            })
        };
        let again = |_: &Bbox3| -> Result<SurfaceMeeting, GeomError> { Err(stalled.clone()) };
        let met = meet_once_then_again(
            (&terrain, &pit),
            (None, None),
            (&within, room),
            tol,
            once,
            again,
        );
        assert_eq!(met, Err(net.clone()));
        // Stalled in every box, both ways: the first refusal stands.
        let met = meet_once_then_again(
            (&terrain, &pit),
            (None, None),
            (&within, room),
            tol,
            again,
            again,
        );
        assert_eq!(met, Err(stalled));
    }

    /// The march that takes a branch up again is asked only where the
    /// march as it is first made refuses in every box
    /// (`meet_once_then_again`): a pair that a later box answered the old
    /// way keeps that answer, though the taken-up march would answer in
    /// the first box; where the old way refuses in both, the boxes are
    /// asked again in the same order; where that refuses too, the old
    /// way's first refusal stands; and a failure of another kind is not
    /// asked again at all. (The boxes of the test above: a "lake" in the
    /// larger room that the smaller leaves out.)
    #[test]
    fn the_march_taken_up_again_is_asked_only_where_the_first_refuses_in_every_box() {
        use std::cell::RefCell;
        let tol = 1e-6;
        let at = |lo: [f64; 3], hi: [f64; 3]| {
            Bbox3::from_points([
                Vec3::new(lo[0], lo[1], lo[2]),
                Vec3::new(hi[0], hi[1], hi[2]),
            ])
        };
        let terrain = at([0.0, -500.0, 700.0], [1000.0, 500.0, 800.0]);
        let pit = at([400.0, 112.0, 735.0], [430.0, 132.0, 735.0]);
        let lake = Vec3::new(415.0, 100.0, 735.0);
        let room = room_of_boxes(tol, &terrain, &pit);
        let within = overlap(&terrain, &pit, room).unwrap();
        // What was asked: how, and whether in the box that holds the lake.
        let asked = RefCell::new(Vec::new());
        let ask = |how: &'static str, b: &Bbox3| {
            asked.borrow_mut().push((how, b.contains(lake, 0.0)));
        };
        let meet =
            |once: &dyn Fn(&Bbox3) -> Result<SurfaceMeeting, GeomError>,
             again: &dyn Fn(&Bbox3) -> Result<SurfaceMeeting, GeomError>| {
                asked.borrow_mut().clear();
                let met = meet_once_then_again(
                    (&terrain, &pit),
                    (None, None),
                    (&within, room),
                    tol,
                    once,
                    again,
                );
                (met, asked.borrow().clone())
            };
        let taken_up = SurfaceMeeting::Coincident { same_normal: true };
        // Refused the old way in the larger room, answered in the smaller.
        let (met, order) = meet(
            &|b: &Bbox3| {
                ask("once", b);
                if b.contains(lake, 0.0) {
                    Err(GeomError::NoConvergence("first"))
                } else {
                    Ok(SurfaceMeeting::None)
                }
            },
            &|b: &Bbox3| {
                ask("again", b);
                Ok(taken_up.clone())
            },
        );
        assert_eq!(met, Ok(SurfaceMeeting::None));
        assert_eq!(order, vec![("once", true), ("once", false)]);
        // Refused the old way in both: asked again, the larger room first.
        let (met, order) = meet(
            &|b: &Bbox3| {
                ask("once", b);
                Err(GeomError::NoConvergence("first"))
            },
            &|b: &Bbox3| {
                ask("again", b);
                Ok(taken_up.clone())
            },
        );
        assert_eq!(met, Ok(taken_up.clone()));
        assert_eq!(
            order,
            vec![("once", true), ("once", false), ("again", true)]
        );
        // Refused both ways: the old way's first refusal stands.
        let (met, order) = meet(
            &|b: &Bbox3| {
                ask("once", b);
                Err(GeomError::NoConvergence(if b.contains(lake, 0.0) {
                    "first"
                } else {
                    "second"
                }))
            },
            &|b: &Bbox3| {
                ask("again", b);
                Err(GeomError::NoConvergence("taken up"))
            },
        );
        assert_eq!(met, Err(GeomError::NoConvergence("first")));
        assert_eq!(order.len(), 4);
        // A failure of another kind is not asked again.
        let (met, order) = meet(
            &|b: &Bbox3| {
                ask("once", b);
                Err(GeomError::InvalidParameter("other"))
            },
            &|b: &Bbox3| {
                ask("again", b);
                Ok(taken_up.clone())
            },
        );
        assert_eq!(met, Err(GeomError::InvalidParameter("other")));
        assert_eq!(order, vec![("once", true)]);
    }
    use craft3d_math::Frame;

    /// A ball of radius 2 that dips `depth` through the plane z = 0: they
    /// meet in a circle of radius √(depth (4 − depth)), and the cap below
    /// the plane is `depth` thick.
    fn dip(k: f64, depth: f64, swap: bool) -> Passage {
        let tol = 1e-6 * k;
        let plane = Surface::Plane(Plane::new(Frame::WORLD));
        let r = 2.0 * k;
        let centre = Vec3::new(0.3 * k, -0.2 * k, r - depth);
        let ball = Surface::Sphere(Sphere::new(Frame::WORLD.at(centre).unwrap(), r).unwrap());
        let rim = (depth * (2.0 * r - depth)).sqrt();
        let p = Vec3::new(centre.x + rim * 0.6, centre.y + rim * 0.8, 0.0);
        let tangent = Vec3::new(-0.8, 0.6, 0.0);
        if swap {
            passage(
                Sheet::bare(&ball),
                Sheet::bare(&plane),
                p,
                tangent,
                10.0 * k,
                tol,
            )
        } else {
            passage(
                Sheet::bare(&plane),
                Sheet::bare(&ball),
                p,
                tangent,
                10.0 * k,
                tol,
            )
        }
    }

    #[test]
    fn a_dip_thinner_than_twice_the_tolerance_is_a_lens_of_that_thickness() {
        for k in [1e-3, 1.0, 1e6] {
            let tol = 1e-6 * k;
            for swap in [false, true] {
                // Well through: a crossing, whichever surface is walked.
                for depth in [2.5 * tol, 10.0 * tol, 1e-3 * k, 0.5 * k, 2.0 * k] {
                    assert_eq!(dip(k, depth, swap), Passage::Crossing, "{depth} at {k}");
                }
                // Barely through: a lens, measured to a few percent (the
                // cap is as thick as the dip is deep).
                for parts in [0.05, 0.1, 0.4, 0.6, 1.0, 1.7] {
                    let depth = parts * tol;
                    match dip(k, depth, swap) {
                        Passage::Lens(found) => assert!(
                            (found - depth).abs() <= 0.03 * depth,
                            "{found} for a dip of {depth} at scale {k}"
                        ),
                        other => panic!("{other:?} for a dip of {parts} tolerances at {k}"),
                    }
                }
            }
        }
    }

    #[test]
    fn a_touch_is_a_touch_and_a_crossing_at_any_angle_a_crossing() {
        for k in [1e-3, 1.0, 1e6] {
            let tol = 1e-6 * k;
            // A cylinder lying on a plane touches it along a line.
            let plane = Surface::Plane(Plane::new(Frame::WORLD));
            let lying = Frame::new(Vec3::new(0.0, 0.0, k), Vec3::X, Vec3::Y).unwrap();
            let cylinder = Surface::Cylinder(Cylinder::new(lying, k).unwrap());
            let on = Vec3::new(0.4 * k, 0.0, 0.0);
            for (a, b) in [(&plane, &cylinder), (&cylinder, &plane)] {
                assert_eq!(
                    passage(Sheet::bare(a), Sheet::bare(b), on, Vec3::X, 10.0 * k, tol),
                    Passage::Touch
                );
            }
            // A plane through the top of a torus at a slant: the tube
            // bends away from its tangent plane as x^2 / 2k, so the two
            // enclose a lens slant^2 k / 2 thick. At a slant of 0.1 that
            // is five thousand tolerances, a crossing.
            let torus = Surface::Torus(Torus::new(Frame::WORLD, 4.0 * k, k).unwrap());
            let top = Vec3::new(4.0 * k, 0.0, k);
            for slant in [0.1, 1.0_f64] {
                let normal = Vec3::new(slant.psin(), 0.0, slant.pcos());
                let slanted = Surface::Plane(Plane::new(Frame::from_z(top, normal).unwrap()));
                // The curve leaves `top` along y, by symmetry.
                assert_eq!(
                    passage(
                        Sheet::bare(&torus),
                        Sheet::bare(&slanted),
                        top,
                        Vec3::Y,
                        10.0 * k,
                        tol
                    ),
                    Passage::Crossing,
                    "slant {slant} at {k}"
                );
                assert_eq!(
                    passage(
                        Sheet::bare(&slanted),
                        Sheet::bare(&torus),
                        top,
                        Vec3::Y,
                        10.0 * k,
                        tol
                    ),
                    Passage::Crossing
                );
            }
            // At a slant of 0.0006 the lens is 0.18 of a tolerance thick.
            let slant = 6e-4_f64;
            let normal = Vec3::new(slant.psin(), 0.0, slant.pcos());
            let slanted = Surface::Plane(Plane::new(Frame::from_z(top, normal).unwrap()));
            for (a, b) in [(&torus, &slanted), (&slanted, &torus)] {
                match passage(Sheet::bare(a), Sheet::bare(b), top, Vec3::Y, 10.0 * k, tol) {
                    Passage::Lens(found) => assert!(
                        (found - 0.18 * tol).abs() <= 0.01 * tol,
                        "{found} at scale {k}"
                    ),
                    other => panic!("{other:?} at scale {k}"),
                }
            }
        }
    }

    /// The face of `solid` that `p` lies inside.
    fn face_holding(solid: &Solid, p: Vec3, tol: f64) -> usize {
        (0..solid.faces())
            .find(|&f| {
                solid.outline(f).is_ok_and(|outline| {
                    outline.surface.project(p).is_ok_and(|(u, v)| {
                        let foot = outline.surface.eval(u, v);
                        foot.distance(p) <= tol && outline.side(foot, tol) == Ok(Side::In)
                    })
                })
            })
            .unwrap()
    }

    /// What `clip` makes of a stretch.
    #[derive(Clone, Copy, Debug, PartialEq)]
    enum Reading {
        /// No part of the imprint.
        LeftOut,
        /// A curve partly on and partly off the boundary.
        Refused,
        /// Along the boundary (what the imprint then holds to an edge of
        /// the face).
        Along,
    }

    /// A stretch that leaves a face's boundary is left out only where no
    /// place of it is past half the tolerance inside the face (the review
    /// of 2026-11-20: without the seven places `clip` reads, every test of
    /// the repair still passed). A plate's top face and the wall of a
    /// cylinder through it, whose circle in the top's plane comes nearest
    /// the plate at one place of its front edge; the stretch is cut at
    /// two places outside the plate either side of that place, and the
    /// crossings with the front edge are not among the cuts: a crossing
    /// whose cut was lost.
    ///
    /// - The circle 0.3 tolerances short of the edge: the stretch is
    ///   outside, and left out; by the rule for a sample clear outside
    ///   (its ends 10 tolerances out, the plate turned so that the top's
    ///   box holds them) and by the rule for three samples on the
    ///   boundary (its ends 1.9 tolerances out).
    /// - The circle 0.3 tolerances into the plate: within half the
    ///   tolerance of the edge all the way where it is not outside, which
    ///   is on the edge (the distance at which two points are one, and by
    ///   which faces that go through each other still only touch). Left
    ///   out, by either rule; without the half tolerance the sign of the
    ///   middle's offset would have it refused, or taken as along the
    ///   boundary.
    /// - The circle 0.9 tolerances into the plate: the stretch crosses the
    ///   edge twice, and its middle is inside by more than half the
    ///   tolerance. It keeps the reading it had: refused as partly on and
    ///   partly off, or taken as along the boundary, never left out.
    ///
    /// At three scales, the tolerance a quarter of a percent of the
    /// radius.
    #[test]
    fn a_stretch_past_half_the_tolerance_inside_is_not_left_out() {
        use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, TAU};
        for k in [1e-3, 1.0, 1e6] {
            let tolerance = Tolerance::new(1e-2 * k, 1e-9).unwrap();
            let tol = tolerance.linear;
            let r = 4.0 * k;
            // The plate turned by `turn`; the circle's highest point
            // `bite` tolerances inside the plate; the ends `ends`
            // tolerances outside it.
            for (turn, bite, ends, want) in [
                (0.5, -0.3, 10.3, Reading::LeftOut),
                (0.5, 0.3, 9.7, Reading::LeftOut),
                (0.5, 0.9, 9.1, Reading::Refused),
                (0.0, -0.3, 1.9, Reading::LeftOut),
                (0.0, 0.3, 1.9, Reading::LeftOut),
                (0.0, 0.9, 1.9, Reading::Along),
            ] {
                let what = format!("turned by {turn}, {bite} tolerances inside, at {k}");
                let (s, c) = f64::psin_cos(turn);
                let turned = |x: f64, y: f64, z: f64| Vec3::new(c * x - s * y, s * x + c * y, z);
                let x_axis = turned(1.0, 0.0, 0.0);
                let plate = crate::primitives::block(
                    &Frame::new(turned(-10.0 * k, 0.0, -5.0 * k), Vec3::Z, x_axis).unwrap(),
                    20.0 * k,
                    10.0 * k,
                    5.0 * k,
                )
                .unwrap();
                let centre = -r + bite * tol;
                let cylinder = crate::primitives::cylinder(
                    &Frame::new(turned(0.0, centre, -k), Vec3::Z, x_axis).unwrap(),
                    r,
                    6.0 * k,
                )
                .unwrap();
                let circle = craft3d_geom::Circle::new(
                    Frame::new(turned(0.0, centre, 0.0), Vec3::Z, x_axis).unwrap(),
                    r,
                )
                .unwrap();
                let meeting = MeetingCurve {
                    curve: Curve3::Circle(circle),
                    range: (0.0, TAU),
                    closed: true,
                    tangent: false,
                    exact: true,
                    deviation: 0.0,
                };
                // The highest point is a quarter turn round the circle.
                let away = (1.0 - (ends + bite) * tol / r).pacos();
                let cut = |angle: f64| Cut {
                    t: 0.0,
                    point: meeting.curve.eval(angle),
                    a_edge: None,
                    b_edge: None,
                    end: false,
                    hit: None,
                };
                let cuts = [cut(FRAC_PI_2 - away), cut(FRAC_PI_2 + away)];
                let mut vertices = Vertices::new(0.5 * tol, 2.0 * tol);
                let a = prepare(&plate, Operand::A, &mut vertices, &tolerance, true).unwrap();
                let b = prepare(&cylinder, Operand::B, &mut vertices, &tolerance, true).unwrap();
                let fa = face_holding(&a, turned(0.0, 5.0 * k, 0.0), tol);
                let wall = turned(-r * FRAC_1_SQRT_2, centre - r * FRAC_1_SQRT_2, 2.0 * k);
                let fb = face_holding(&b, wall, tol);
                let mut sections = Sections::default();
                let made = clip(
                    &meeting,
                    &cuts,
                    &a,
                    fa,
                    &b,
                    fb,
                    &mut vertices,
                    &tolerance,
                    None,
                    &mut sections,
                );
                let found = match &made {
                    Ok(()) if sections.stretches.is_empty() => Reading::LeftOut,
                    Ok(()) => {
                        assert_eq!(sections.stretches.len(), 1, "{what}");
                        let stretch = &sections.stretches[0];
                        assert!(!stretch.inside_a && stretch.inside_b, "{what}");
                        Reading::Along
                    }
                    Err(Stop::Unsupported { reason, .. }) if *reason == AMBIGUOUS => {
                        Reading::Refused
                    }
                    Err(other) => panic!("{what}: {other:?}"),
                };
                assert_eq!(found, want, "{what}");
            }
        }
    }

    /// What `clip` makes of the circle in which the wall of a cylinder
    /// through a plate meets the plane of the plate's top, for
    /// `an_end_is_read_at_the_vertex_it_will_be` and
    /// `an_end_at_a_vertex_of_the_face_is_on_its_boundary`. The plate is
    /// `[-10, 10] × [0, 10] × [-5, 0]` times `k`, turned by `turn` about z,
    /// its top front left vertex moved by `corner` (a loose vertex, off
    /// its edges); the cylinder of radius 4 has its axis through
    /// `centre`; `known` are vertices that are there before the bodies'
    /// own (of the other body, in a boolean); the circle is cut at the
    /// angles `cuts`. With the reading, the stretch's two vertices when it
    /// was kept. All places are given before the turn, in the top's plane.
    fn clipped_at_a_plates_edge(
        k: f64,
        turn: f64,
        corner: (f64, f64),
        centre: (f64, f64),
        known: &[(f64, f64)],
        cuts: &[f64],
    ) -> (Reading, Option<(usize, usize)>) {
        use std::f64::consts::{FRAC_1_SQRT_2, TAU};
        let tolerance = Tolerance::new(1e-2 * k, 1e-9).unwrap();
        let tol = tolerance.linear;
        let r = 4.0 * k;
        let (s, c) = f64::psin_cos(turn);
        let turned = |x: f64, y: f64, z: f64| Vec3::new(c * x - s * y, s * x + c * y, z);
        let x_axis = turned(1.0, 0.0, 0.0);
        let mut plate = crate::primitives::block(
            &Frame::new(turned(-10.0 * k, 0.0, -5.0 * k), Vec3::Z, x_axis).unwrap(),
            20.0 * k,
            10.0 * k,
            5.0 * k,
        )
        .unwrap();
        let at_corner = turned(-10.0 * k, 0.0, 0.0);
        let moved = plate
            .vertices
            .iter_mut()
            .find(|v| v.point.distance(at_corner) <= tol)
            .unwrap();
        moved.point = turned(-10.0 * k + corner.0, corner.1, 0.0);
        let cylinder = crate::primitives::cylinder(
            &Frame::new(turned(centre.0, centre.1, -k), Vec3::Z, x_axis).unwrap(),
            r,
            6.0 * k,
        )
        .unwrap();
        let circle = craft3d_geom::Circle::new(
            Frame::new(turned(centre.0, centre.1, 0.0), Vec3::Z, x_axis).unwrap(),
            r,
        )
        .unwrap();
        let meeting = MeetingCurve {
            curve: Curve3::Circle(circle),
            range: (0.0, TAU),
            closed: true,
            tangent: false,
            exact: true,
            deviation: 0.0,
        };
        let cuts: Vec<Cut> = cuts
            .iter()
            .map(|&angle| Cut {
                t: 0.0,
                point: meeting.curve.eval(angle),
                a_edge: None,
                b_edge: None,
                end: false,
                hit: None,
            })
            .collect();
        let mut vertices = Vertices::new(0.5 * tol, 2.0 * tol);
        for &(x, y) in known {
            vertices.find_or_add(turned(x, y, 0.0)).unwrap();
        }
        let a = prepare(&plate, Operand::A, &mut vertices, &tolerance, true).unwrap();
        let b = prepare(&cylinder, Operand::B, &mut vertices, &tolerance, true).unwrap();
        let fa = face_holding(&a, turned(0.0, 5.0 * k, 0.0), tol);
        let wall = turned(
            centre.0 - r * FRAC_1_SQRT_2,
            centre.1 - r * FRAC_1_SQRT_2,
            2.0 * k,
        );
        let fb = face_holding(&b, wall, tol);
        let mut sections = Sections::default();
        let made = clip(
            &meeting,
            &cuts,
            &a,
            fa,
            &b,
            fb,
            &mut vertices,
            &tolerance,
            None,
            &mut sections,
        );
        match &made {
            Ok(()) if sections.stretches.is_empty() => (Reading::LeftOut, None),
            Ok(()) => {
                assert_eq!(sections.stretches.len(), 1);
                let stretch = &sections.stretches[0];
                assert!(!stretch.inside_a && stretch.inside_b);
                (Reading::Along, Some((stretch.start, stretch.end)))
            }
            Err(Stop::Unsupported { reason, .. }) if *reason == AMBIGUOUS => {
                (Reading::Refused, None)
            }
            Err(other) => panic!("{other:?}"),
        }
    }

    /// An end of a stretch is read where the vertex it will be already is,
    /// not at its cut (`Vertices::find_with`). A circle 0.3 tolerances
    /// short of a plate's edge, cut 1.3 tolerances outside the plate either
    /// side of the place nearest the edge, where two vertices stand 0.45
    /// tolerances nearer the plate (within the merging distance of the
    /// cuts, and within the tolerance of the edge): the stretch runs
    /// between those two vertices, which are on the face's boundary, and
    /// is along it as it was before a stretch's ends were read (the
    /// imprint then holds it to the piece of the edge between them). Read
    /// at its cuts, both clear of the boundary, it would be left out, and
    /// a stretch that was imprinted would be lost. Without those vertices
    /// the same stretch ends clear of the boundary and is left out.
    #[test]
    fn an_end_is_read_at_the_vertex_it_will_be() {
        use std::f64::consts::FRAC_PI_2;
        for k in [1e-3, 1.0, 1e6] {
            let tol = 1e-2 * k;
            let r = 4.0 * k;
            let centre = (0.0, -r - 0.3 * tol);
            // The cuts 1.3 tolerances out: 1.0 below the circle's highest
            // point.
            let away = (1.0 - 1.0 * tol / r).pacos();
            let cuts = [FRAC_PI_2 - away, FRAC_PI_2 + away];
            let known = cuts.map(|angle: f64| {
                (
                    centre.0 + r * angle.pcos(),
                    centre.1 + r * angle.psin() + 0.45 * tol,
                )
            });
            for turn in [0.0, 0.5] {
                let what = format!("turned by {turn}, at {k}");
                let (found, ends) =
                    clipped_at_a_plates_edge(k, turn, (0.0, 0.0), centre, &known, &cuts);
                assert_eq!(found, Reading::Along, "{what}");
                // The two vertices that were there: the first two of all.
                let ends = ends.unwrap();
                assert!(ends == (0, 1) || ends == (1, 0), "{what}: {ends:?}");
                let (found, _) = clipped_at_a_plates_edge(k, turn, (0.0, 0.0), centre, &[], &cuts);
                assert_eq!(found, Reading::LeftOut, "{what}, no vertices");
            }
        }
    }

    /// An end at a vertex of the face is on the face's boundary wherever
    /// the vertices' merging has put it. A plate whose top front left
    /// vertex is loose, 0.9 tolerances off its edges (as far as its own
    /// tolerance lets it be), is one with a vertex of the other body 0.45
    /// tolerances beyond it: the place they share is 1.35 tolerances from
    /// the top's boundary. A circle 0.3 tolerances short of the front
    /// edge, cut where it is nearest the edge and at that vertex, is
    /// within the tolerance of the edge at its three samples and ends at a
    /// vertex of the face: along the boundary, as it was before a
    /// stretch's ends were read. Read by that vertex's distance alone it
    /// would be left out, and a stretch that was imprinted would be lost.
    #[test]
    fn an_end_at_a_vertex_of_the_face_is_on_its_boundary() {
        use std::f64::consts::FRAC_PI_2;
        for k in [1e-3, 1.0, 1e6] {
            let tol = 1e-2 * k;
            let r = 4.0 * k;
            // The circle's highest point is 0.3 tolerances short of the
            // edge; it passes 1.35 tolerances below the corner, 1.05 below
            // its highest point, that far round.
            let away = (1.0 - 1.05 * tol / r).pacos();
            let centre = (-10.0 * k + r * away.psin(), -r - 0.3 * tol);
            let cuts = [FRAC_PI_2, FRAC_PI_2 + away];
            let beyond = (centre.0 + r * cuts[1].pcos(), centre.1 + r * cuts[1].psin());
            for turn in [0.0, 0.5] {
                let what = format!("turned by {turn}, at {k}");
                let loose = (0.0, -0.9 * tol);
                let (found, ends) =
                    clipped_at_a_plates_edge(k, turn, loose, centre, &[beyond], &cuts);
                assert_eq!(found, Reading::Along, "{what}");
                // It ends at the vertex that was there, which the plate's
                // corner is one with.
                let ends = ends.unwrap();
                assert!(ends.0 == 0 || ends.1 == 0, "{what}: {ends:?}");
            }
        }
    }

    /// Where a spline edge meets the other body's surface is looked for
    /// on the edge alone, so every place found is a place of the edge.
    /// Should one not be found on it again (as when the search for the
    /// edge's nearest point answered with a sample far from it: fuzz seed
    /// 118385, the half of a cone cut level, made to happen here by
    /// switching the search by pieces off), the boolean is refused in the
    /// words of a bug with the two faces; until 2026-11-21 the place was
    /// left out, the curves it cuts were dropped as dividing nothing, and
    /// a body of two faces went to the boolean's check. With the search
    /// as it is, the same cut is built.
    #[test]
    fn a_place_of_a_spline_edge_not_found_on_it_again_is_refused() {
        use crate::boolean::BooleanOptions;
        use crate::halfspace::{Kept, keep_below};
        use craft3d_math::Frame;
        let tolerance = Tolerance::new(1e-6, 1e-9).unwrap();
        let options = BooleanOptions::default();
        let cone = crate::primitives::cone(&Frame::WORLD, 7.5, 7.5).unwrap();
        let beside = Frame::from_z(Vec3::new(0.01, 0.0, 3.75), Vec3::new(-1.0, -1.0, 0.0)).unwrap();
        let Ok(Kept::Cut(half)) = keep_below(&cone, &beside, &tolerance, &options) else {
            panic!("the plane beside the axis cuts the cone");
        };
        let level = Frame::from_z(Vec3::new(0.0, 0.0, 5.0), Vec3::Z).unwrap();
        NO_PIECES.with(|off| off.set(true));
        let without = keep_below(&half.body, &level, &tolerance, &options);
        NO_PIECES.with(|off| off.set(false));
        match without {
            Err(KernelError::Unsupported { reason, faces, .. }) => {
                assert_eq!(reason, HIT_LOST);
                assert_eq!(faces.len(), 2, "{faces:?}");
            }
            other => panic!("expected the refusal of a lost place, got {other:?}"),
        }
        let Ok(Kept::Cut(cut)) = keep_below(&half.body, &level, &tolerance, &options) else {
            panic!("the level plane cuts the half");
        };
        assert_eq!(cut.body.faces.len(), 4);
        assert_eq!(cut.body.edges.len(), 7);
        assert_eq!(cut.body.vertices.len(), 5);
    }

    /// Two planes of a hipped roof at a convex corner of its outline, at
    /// scale `k` (`tests/boolean_plane_by_vertex.rs`, where the case is
    /// told): the prism over the outline under the first plane, the vertex
    /// V that plane made on the corner's upright edge, and the second
    /// plane's normal.
    fn roof_corner(k: f64) -> (craft3d_topo::Body, Vec3, Vec3, Tolerance) {
        use crate::profile::{Curve2, SketchCurve, detect_profiles};
        let tolerance = Tolerance::new(1e-6 * k, 1e-9).unwrap();
        let corners = [[50.4, 0.0], [50.464, 9.658], [0.0, 20.0], [44.727, -8.56]]
            .map(|[x, y]: [f64; 2]| [x * k, y * k]);
        let outline: Vec<SketchCurve> = (0..4)
            .map(|i| SketchCurve {
                id: 1 + i as u64,
                curve: Curve2::Line {
                    start: corners[i],
                    end: corners[(i + 1) % 4],
                },
            })
            .collect();
        let profiles = detect_profiles(&outline, &tolerance).unwrap();
        let prism = crate::extrude::extrude(&profiles, &Frame::WORLD, 0.0, 40.0 * k, &tolerance)
            .unwrap()
            .body;
        let at = Vec3::new(50.4 * k, 0.0, 14.0 * k);
        let first = crate::boolean::boolean(
            &prism,
            &under_plane(at, Vec3::new(0.615_648, -0.004_08, 0.788_011), k),
            crate::boolean::BooleanOp::Intersect,
            &tolerance,
        )
        .unwrap()
        .body;
        let vertex = first
            .vertices
            .iter()
            .map(|v| v.point)
            .min_by(|p, q| p.distance(at).total_cmp(&q.distance(at)))
            .unwrap();
        assert!(vertex.distance(at) <= 1e-6 * tolerance.linear);
        let normal = Vec3::new(0.513_191, -0.340_109, 0.788_011)
            .normalized()
            .unwrap();
        (first, vertex, normal, tolerance)
    }

    /// A block whose top is the plane through `at` square to `normal`,
    /// reaching `150 k` to every side of `at` and down from it.
    fn under_plane(at: Vec3, normal: Vec3, k: f64) -> craft3d_topo::Body {
        let plane = Frame::from_z(at, normal).unwrap();
        let reach = 150.0 * k;
        let corner = at - plane.x() * reach - plane.y() * reach - plane.z() * reach;
        crate::primitives::block(&plane.at(corner).unwrap(), 2.0 * reach, 2.0 * reach, reach)
            .unwrap()
    }

    /// A place where an edge meets the other body's surface, taken to an
    /// end of the edge (`edge_cuts`), on a curve that runs through the
    /// place and more than the tolerance from the end, leaves that curve
    /// without a cut there (`clip`); where that leaves the imprint open,
    /// the boolean is refused as two points closer together than the
    /// tolerance can tell apart, with the pair's two faces
    /// (`Sections::near`, `super::near_places`). (Where it leaves nothing
    /// open the body is built as before: `tests/boolean_level_touch.rs` ›
    /// `what_lies_beside_it`, a block beside a slanted face moved by 0.45
    /// tolerances, refused only as zero thickness.) The roof's corner, the
    /// second plane at `t` tolerances from V: over it by 0.5, the place
    /// where the edge that leaves V along the wall crosses the plane is 1.6
    /// tolerances from V, on the curve in which the plane meets the roof's
    /// first plane, and V is 1.45 tolerances from that curve (the two
    /// planes are 20 degrees apart); under it by 0.5 the eaves' place is
    /// so; under it by 0.95 the upright edge's place, 1.2 tolerances from
    /// V, is on the curves in which the plane meets the two walls, and V
    /// more than a tolerance from both. The curve loses its piece from the
    /// place on, and the
    /// imprint of the second block's top is left open: until 2026-11-22
    /// (`END_ONLY`, which notes no pair) the boolean said "imprint lost",
    /// with no place. Where V is within the tolerance of every curve (0.3
    /// either side), or no place is taken to it (0.7 and beyond), the body
    /// is what it was, bit for bit.
    #[test]
    fn a_place_taken_to_an_end_off_a_curve_through_it_is_two_points_too_near() {
        use crate::boolean::{BooleanOp, IMPRINT_LOST, boolean};
        let each_way =
            |first: &craft3d_topo::Body, second: &craft3d_topo::Body, tol: &Tolerance| {
                let now = boolean(first, second, BooleanOp::Intersect, tol);
                END_ONLY.with(|only| only.set(true));
                let before = boolean(first, second, BooleanOp::Intersect, tol);
                END_ONLY.with(|only| only.set(false));
                (now, before)
            };
        for k in [1e-3, 1.0, 1e6] {
            let (first, vertex, normal, tolerance) = roof_corner(k);
            let block = |t: f64| under_plane(vertex + normal * (t * tolerance.linear), normal, k);
            for t in [0.5, -0.5, -0.95] {
                let what = format!("{t} tolerances from V at {k}");
                match each_way(&first, &block(t), &tolerance) {
                    (
                        Err(KernelError::Unsupported { reason, faces, .. }),
                        Err(KernelError::Unsupported { reason: was, .. }),
                    ) => {
                        assert_eq!(reason, NEAR, "{what}");
                        assert_eq!(faces.len(), 2, "{what}: {faces:?}");
                        assert_eq!(faces[0].0, Operand::A, "{what}");
                        assert_eq!(faces[1].0, Operand::B, "{what}");
                        assert_eq!(was, IMPRINT_LOST, "{what}");
                    }
                    other => panic!("{what}: {other:?}"),
                }
            }
            for (t, count) in [
                (0.0, 11),
                (0.3, 11),
                (0.7, 12),
                (2.1, 12),
                (-0.3, 11),
                (-0.7, 12),
                (-1.9, 12),
            ] {
                let what = format!("{t} tolerances from V at {k}");
                let (now, before) = each_way(&first, &block(t), &tolerance);
                let (now, before) = (now.unwrap().body, before.unwrap().body);
                assert_eq!(crate::boolean::checked(&now, &tolerance), [], "{what}");
                assert_eq!(now.vertices.len(), count, "{what}");
                assert_eq!(
                    craft3d_math::bits_of(&now),
                    craft3d_math::bits_of(&before),
                    "{what}"
                );
            }
        }
    }

    /// The review of the folds (2026-11-25): [`not_imprinted`] passes an
    /// edge over only where the stretches already on the other face run
    /// along all of it. A stretch that crosses a fold at the fold's middle,
    /// at a thousandth of a radian, and ends far beyond both of its ends
    /// (no vertex of it on the edge) is within the tolerance of the edge for
    /// two thousandths of its length; the rest of the edge is imprinted by
    /// nothing, so the edge must be kept.
    #[test]
    fn a_stretch_across_the_middle_of_a_fold_does_not_run_along_it() {
        use super::super::{Operand, Vertices};
        let tolerance = Tolerance::default();
        let tol = tolerance.linear;
        let block = crate::primitives::block(&craft3d_math::Frame::WORLD, 1.0, 1.0, 1.0).unwrap();
        let mut vertices = Vertices::new(0.5 * tol, 2.0 * tol);
        let a = prepare(&block, Operand::A, &mut vertices, &tolerance, true).unwrap();
        // The block's edge along x at y = 0, z = 0.
        let index = block
            .edges
            .iter()
            .position(|e| {
                let p = e.curve.eval(0.5 * (e.range.0 + e.range.1));
                p.y.abs() < 1e-12 && p.z.abs() < 1e-12
            })
            .unwrap();
        let id = EdgeId(u32::try_from(index).unwrap());
        // Through (0.5, 0, 0) at a slope of 1e-3, from x = -1.5 to 2.5.
        let (from, to) = (Vec3::new(-1.5, -2e-3, 0.0), Vec3::new(2.5, 2e-3, 0.0));
        let line = craft3d_geom::Line::through(from, to).unwrap();
        let start = vertices.points.len();
        vertices.points.push(from);
        vertices.points.push(to);
        let mut sections = Sections::default();
        sections.stretches.push(Stretch {
            curve: Curve3::Line(line),
            range: (0.0, from.distance(to)),
            start,
            end: start + 1,
            fa: 0,
            fb: 0,
            inside_a: true,
            inside_b: true,
            crossing: true,
        });
        let left = not_imprinted(&a, vec![id], Operand::A, 0, &vertices, &sections, tol).unwrap();
        assert_eq!(
            left,
            vec![id],
            "passed over: the stretch runs along {:e} of the edge",
            2.0 * tol / 1e-3
        );
    }

    /// The round of 2026-11-25 after the review: a fold along which a
    /// stretch on the other face runs is left to that stretch, all of it,
    /// though the stretch covers only part of it (the rest lies beyond the
    /// face, or where the neighbour's curve leaves it); a stretch shorter
    /// than [`ALONG`] tolerances, or beside the fold by more than the
    /// tolerance, leaves it to be imprinted from itself.
    #[test]
    fn a_stretch_along_part_of_a_fold_takes_all_of_it() {
        use super::super::{Operand, Vertices};
        let tolerance = Tolerance::default();
        let tol = tolerance.linear;
        let block = crate::primitives::block(&craft3d_math::Frame::WORLD, 1.0, 1.0, 1.0).unwrap();
        let mut vertices = Vertices::new(0.5 * tol, 2.0 * tol);
        let a = prepare(&block, Operand::A, &mut vertices, &tolerance, true).unwrap();
        // The block's edge along x at y = 0, z = 0.
        let index = block
            .edges
            .iter()
            .position(|e| {
                let p = e.curve.eval(0.5 * (e.range.0 + e.range.1));
                p.y.abs() < 1e-12 && p.z.abs() < 1e-12
            })
            .unwrap();
        let id = EdgeId(u32::try_from(index).unwrap());
        // (from x, to x, off in y, passed over)
        for (x0, x1, off, passed) in [
            // Along 0.3 of it, 0.3 of the tolerance beside it.
            (0.6, 0.9, 0.3 * tol, true),
            // Along it for 32 tolerances only.
            (0.5, 0.5 + 32.0 * tol, 0.0, false),
            // Along it, 3 tolerances beside it.
            (0.1, 0.9, 3.0 * tol, false),
        ] {
            let (from, to) = (Vec3::new(x0, off, 0.0), Vec3::new(x1, off, 0.0));
            let line = craft3d_geom::Line::through(from, to).unwrap();
            let start = vertices.points.len();
            vertices.points.push(from);
            vertices.points.push(to);
            let mut sections = Sections::default();
            sections.stretches.push(Stretch {
                curve: Curve3::Line(line),
                range: (0.0, from.distance(to)),
                start,
                end: start + 1,
                fa: 0,
                fb: 0,
                inside_a: true,
                inside_b: true,
                crossing: false,
            });
            let left =
                not_imprinted(&a, vec![id], Operand::A, 0, &vertices, &sections, tol).unwrap();
            let want = if passed { Vec::new() } else { vec![id] };
            assert_eq!(left, want, "x {x0} to {x1}, {off:e} beside");
        }
    }

    /// A stretch over `range` of `curve`, as `along_arc` reads one: its
    /// curve and its range (the vertices and the faces are not asked).
    fn stretch_over(curve: &Curve3, range: (f64, f64)) -> Stretch {
        Stretch {
            curve: curve.clone(),
            range,
            start: 0,
            end: 1,
            fa: 0,
            fb: 0,
            inside_a: true,
            inside_b: false,
            crossing: true,
        }
    }

    /// The straight pieces from each of nine points to the next, the
    /// parameter from 0 to 1 and point `i` at `i / 8`: a stretch whose
    /// places asked by `along_arc` are the seven points between its ends.
    fn through_eighths(points: &[Vec3; 9]) -> Curve3 {
        let mut knots = vec![0.0];
        knots.extend((0..=8).map(|i| f64::from(i) / 8.0));
        knots.push(1.0);
        Curve3::Nurbs(craft3d_geom::NurbsCurve::polynomial(1, knots, points.to_vec()).unwrap())
    }

    /// `along_arc` holds a piece to the arc it was matched with, at the
    /// seven eighths of the piece's parameters (the reviews of 2026-12-01:
    /// until the first, three places against the nearest piece of the whole
    /// boundary). True for the arc's own piece and for a curve within the
    /// tolerance of it at the seven; false for a curve that has the arc's
    /// ends, its middle and its quarter points and leaves it by two
    /// tolerances at one odd eighth, for a piece that lies along another
    /// piece of the boundary (the next piece of the same edge, or an edge
    /// two tolerances beside), and for a range or a tolerance that is no
    /// number. On a line, a circle and a spline, at four scales.
    #[test]
    fn along_arc_holds_a_piece_to_the_arc_it_was_matched_with() {
        use craft3d_math::Frame;
        for k in [1e-3, 1.0, 1e3, 1e6] {
            let tol = 1e-6 * k;

            // A straight edge along x, the arc its part from 0 to 8.
            let at = |i: u32, off: f64| Vec3::new(f64::from(i) * k, off * tol, 0.0);
            let edge = Curve3::Line(craft3d_geom::Line::through(at(0, 0.0), at(8, 0.0)).unwrap());
            let arc = (0.0, 8.0 * k);
            assert!(
                along_arc(&edge, arc, &stretch_over(&edge, arc), tol),
                "scale {k}: the arc's own piece"
            );
            let beside = |offs: [f64; 9]| {
                let mut points = [Vec3::ZERO; 9];
                for (i, (point, off)) in (0..).zip(points.iter_mut().zip(offs)) {
                    *point = at(i, off);
                }
                through_eighths(&points)
            };
            let weaving = beside([0.0, 0.5, -0.5, 0.5, -0.5, 0.5, -0.5, 0.5, 0.0]);
            assert!(
                along_arc(&edge, arc, &stretch_over(&weaving, (0.0, 1.0)), tol),
                "scale {k}: half a tolerance beside the line at the seven places"
            );
            // An edge two tolerances beside the arc, as the other side of a
            // slot that narrow.
            let other = Curve3::Line(craft3d_geom::Line::through(at(0, 2.0), at(8, 2.0)).unwrap());
            for j in 1..8_usize {
                let mut offs = [0.0; 9];
                offs[j] = 2.0;
                let curve = beside(offs);
                let stretch = stretch_over(&curve, (0.0, 1.0));
                assert!(
                    !along_arc(&edge, arc, &stretch, tol),
                    "scale {k}: two tolerances off the line at {j}/8 only"
                );
                // At every eighth it is within the tolerance of a piece of
                // the boundary, the arc or the edge beside it: the nearest
                // piece of the whole boundary does not refuse it.
                for i in 0..=8 {
                    let p = curve.eval(f64::from(i) / 8.0);
                    assert!(
                        locate(&edge, arc, p, tol).is_some()
                            || locate(&other, arc, p, tol).is_some(),
                        "scale {k}: {j}/8 off, the place {i}/8"
                    );
                }
                // Off at an odd eighth it has the arc's ends, its middle
                // and its quarter points: three places do not refuse it.
                if j % 2 == 1 {
                    for t in [0.0, 0.25, 0.5, 0.75, 1.0] {
                        assert!(
                            locate(&edge, arc, curve.eval(t), tol).is_some(),
                            "scale {k}: {j}/8 off, on the arc at {t}"
                        );
                    }
                }
            }
            // A piece that lies along another piece of the boundary: the
            // edge beside, and the same edge past the arc's end.
            assert!(
                !along_arc(&edge, arc, &stretch_over(&other, arc), tol),
                "scale {k}: along the edge two tolerances beside"
            );
            assert!(along_arc(&other, arc, &stretch_over(&other, arc), tol));
            let next = (8.0 * k, 16.0 * k);
            assert!(
                !along_arc(&edge, arc, &stretch_over(&edge, next), tol),
                "scale {k}: along the next piece of the same edge"
            );
            assert!(along_arc(&edge, next, &stretch_over(&edge, next), tol));

            // No number: refused, as a piece that is not along the arc.
            let own = stretch_over(&edge, arc);
            assert!(!along_arc(
                &edge,
                arc,
                &stretch_over(&edge, (f64::NAN, f64::NAN)),
                tol
            ));
            assert!(!along_arc(
                &edge,
                arc,
                &stretch_over(&edge, (0.0, f64::NAN)),
                tol
            ));
            assert!(!along_arc(
                &edge,
                arc,
                &stretch_over(&edge, (0.0, f64::INFINITY)),
                tol
            ));
            assert!(!along_arc(&edge, (f64::NAN, f64::NAN), &own, tol));
            assert!(!along_arc(&edge, arc, &own, f64::NAN));
            // An arc of no length is not the arc of a piece that has one.
            assert!(!along_arc(&edge, (4.0 * k, 4.0 * k), &own, tol));

            // An arc of a circle of radius 5 about the origin.
            let r = 5.0 * k;
            let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap();
            let circle = Curve3::Circle(craft3d_geom::Circle::new(frame, r).unwrap());
            let arc = (0.5, 2.0);
            assert!(
                along_arc(&circle, arc, &stretch_over(&circle, arc), tol),
                "scale {k}: the circle's own piece"
            );
            // Its chords from eighth to eighth, each of the seven points
            // between moved outwards by `out` tolerances.
            let chords = |out: [f64; 9]| {
                let mut points = [Vec3::ZERO; 9];
                for (i, (point, by)) in (0..).zip(points.iter_mut().zip(out)) {
                    let on = circle.eval(arc.0 + (arc.1 - arc.0) * f64::from(i) / 8.0);
                    *point = on * (1.0 + by * tol / r);
                }
                through_eighths(&points)
            };
            assert!(
                along_arc(
                    &circle,
                    arc,
                    &stretch_over(&chords([0.0; 9]), (0.0, 1.0)),
                    tol
                ),
                "scale {k}: the circle's chords, on it at the seven places"
            );
            for j in 1..8_usize {
                let mut out = [0.0; 9];
                out[j] = 2.0;
                assert!(
                    !along_arc(&circle, arc, &stretch_over(&chords(out), (0.0, 1.0)), tol),
                    "scale {k}: two tolerances outside the circle at {j}/8 only"
                );
                out[j] = -0.5;
                assert!(
                    along_arc(&circle, arc, &stretch_over(&chords(out), (0.0, 1.0)), tol),
                    "scale {k}: half a tolerance inside the circle at {j}/8"
                );
            }
            assert!(
                !along_arc(&circle, arc, &stretch_over(&circle, (2.0, 3.5)), tol),
                "scale {k}: along the next piece of the same circle"
            );

            // An arc of a spline, and the same spline moved off its plane.
            let spline = |off: f64| {
                let ctrl = [(0.0, 0.0), (2.0, 3.0), (6.0, -3.0), (8.0, 0.0)]
                    .iter()
                    .map(|&(x, y)| Vec3::new(x * k, y * k, off * tol))
                    .collect();
                let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
                Curve3::Nurbs(craft3d_geom::NurbsCurve::polynomial(3, knots, ctrl).unwrap())
            };
            let arc = (0.2, 0.9);
            let curve = spline(0.0);
            assert!(
                along_arc(&curve, arc, &stretch_over(&curve, arc), tol),
                "scale {k}: the spline's own piece"
            );
            assert!(
                along_arc(&curve, arc, &stretch_over(&spline(0.5), arc), tol),
                "scale {k}: half a tolerance off the spline"
            );
            assert!(
                !along_arc(&curve, arc, &stretch_over(&spline(2.0), arc), tol),
                "scale {k}: two tolerances off the spline"
            );
            assert!(
                !along_arc(&curve, arc, &stretch_over(&curve, (0.0, 0.2)), tol),
                "scale {k}: along the piece of the spline before the arc"
            );
        }
    }
}
