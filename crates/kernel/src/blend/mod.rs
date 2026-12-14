//! Blends: an edge of a solid replaced by a face. What [`crate::chamfer`]
//! and [`crate::fillet`] have in common, which is nearly everything: how
//! an edge is read from the solid, the tool that is swept along it, where
//! it ends, what happens where blends meet, and the check at the end.
//!
//! **The section.** Across the edge the two faces leave it in two
//! directions. A chamfer cuts each face back by a distance along it and
//! joins the two cut lines by a straight line; a fillet cuts both back to
//! where a ball of its radius touches them (the radius over the tangent
//! of half the angle between the two directions) and joins the two
//! tangent lines by the arc of the ball between them. Either way the
//! section of the tool is the region between the edge and that line or
//! arc. A convex edge loses it, a concave edge gains it.
//!
//! **Method: a tool per edge and the boolean.** The section is swept
//! along the edge: a prism along a straight edge between two planes, a
//! ring about the axis of a circular edge between a plane, a cylinder or
//! a cone that share that axis. The tool is taken out of the body
//! (convex) or added to it (concave) by [`crate::boolean`], one edge
//! after the other. Two faces of the tool lie in the two neighbours of
//! the edge, which the boolean treats as coincident faces; the third is
//! the blend face: a plane or a cone for a chamfer, a cylinder or a torus
//! for a fillet, which is tangent to both neighbours along the lines
//! where it ends. (Where the ball of a fillet along a circle comes nearer
//! the circle's axis than its radius, its torus would pass through itself
//! on that axis; the face is then the piece of it between the ball's
//! feet, an exact spline surface of revolution: [`spindle`]. The tools
//! of a chain with such a fillet in it are joined into one before the
//! boolean: [`join`].) Every tool is made from the body as it was given,
//! so the order of the edges does not change the solid.
//!
//! **Where an edge ends** the blend face has to stop against whatever is
//! at the vertex:
//!
//! - When every other edge at the vertex is convex like the blended one
//!   (or every one concave), the body near the vertex is what its faces
//!   leave of space, the blend is one more such face, and the tool is
//!   made longer than the edge: what sticks out meets nothing (convex) or
//!   only material (concave).
//! - Otherwise the tool ends at the vertex, in the plane across the edge
//!   there. That is right when the face the blend runs into lies in that
//!   plane (an edge of a step that ends against a wall), and when the
//!   edge continues smoothly in another blended edge (a chain: the two
//!   tools end against each other).
//! - When the one other face at the vertex is a plane at a slant to the
//!   edge (a root that ends on a chamfer, a ledge that runs into a
//!   slanted wall), the tool is made long enough to reach that plane and
//!   cut there ([`end_plane`], [`trim`]): its end lies in the plane of the
//!   face, which the boolean merges it into. A size so large that the
//!   plane leaves nothing of the blend face (or leaves it in pieces) is
//!   refused as too large.
//! - In every other case the end of the tool would be left in the result
//!   as a face nobody asked for, which the check at the end finds and
//!   refuses. A straight edge is then built in place ([`other_ends`],
//!   since 2026-12-07), where the blend is cut in the surface of the face
//!   at the vertex whatever that surface is (a wall that is a cylinder, a
//!   cone, a ball, a ring or a spline face; an inside corner, where the
//!   face is continued); what that does not build either, and an arc,
//!   keeps the tools' refusal.
//!
//! **Corners of chamfers.** Where three chamfered edges of one kind (all
//! convex or all concave) meet in a vertex with nothing else, the corner
//! is a flat face through the three points in which the cut lines cross
//! on the three faces: a triangle whatever the distances are, since three
//! points are always in a plane. (When one of the three chamfers is
//! larger than the other two reach together, it takes the corner whole:
//! those crossings are not points of the body, and there is no corner
//! face.) Where two chamfered edges meet, their faces meet in the line
//! both planes share.
//!
//! **Corners of fillets.** Two filleted edges that meet, with the other
//! edges at the vertex left sharp: each tool is its whole section near
//! the vertex, so the two faces run out into each other in the curve the
//! two surfaces share (two cylinders: an arc of an ellipse). Three
//! straight filleted edges of one kind and one radius that meet in a
//! vertex with nothing else: the ball that rolls along each of them comes
//! to rest in the corner, touching all three faces, and the corner is the
//! piece of that ball between the three planes through its centre across
//! the three edges (on a block an eighth of a sphere). Each of the three
//! cylinders has its axis through the ball's centre and ends on the ball
//! in a great circle, where the two are tangent. It is made by one more
//! boolean with the tool "the cell those three planes cut out on the
//! vertex's side, less the ball". Three or more filleted edges at a
//! vertex in any other arrangement (different radii, a circular edge, a
//! fourth edge) need a vertex blend that is not built, and are refused.
//!
//! **Never a wrong solid.** Whether a size fits is not estimated: the
//! blend is built and checked, and a size that does not build is refused
//! with the largest that does, found by building again ([`fit`]). After
//! the last boolean the result is held
//! against what a blend is: every blend face is there, in one piece,
//! borders both neighbours of its edge, and borders nothing but those,
//! the faces at the ends of its edge and the blends and corners there; no
//! other face of a tool is left; and a fillet face is tangent to both its
//! neighbours, and to the ball in a corner, within the angular tolerance
//! at points sampled along the seams. Anything else is an error that
//! names the edge.

use crate::KernelError;
use crate::boolean::probe::{OnFace, Probe};
use crate::boolean::{
    BooleanOp, BooleanOptions, BooleanResult, EdgeSource, FaceSource, Operand, VertexSource,
    boolean_with,
};
use crate::chamfer::ChamferSize;
use crate::extrude::{Role, extrude};
use crate::loose_op::Snap;
use crate::primitives;
use crate::profile::{Curve2, SketchCurve, detect_profiles};
use crate::revolve::revolve;
use crate::shared::index_u32;
use craft3d_geom::certify::{CurveBound, Within, curve_on_surface};
use craft3d_geom::{Circle, Curve3, Cylinder, GeomError, Line, Plane, Surface};
use craft3d_math::Portable;
use craft3d_math::{Frame, Tolerance, Vec3};
use craft3d_topo::{Body, BodyKind, EdgeId, EdgeUse as Use, FaceId, VertexId, edge_uses};
use std::cell::OnceCell;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{PI, TAU};

mod along;
mod carried;
mod fit;
mod join;
pub(crate) mod law;
mod rolling;
pub(crate) use rolling::rebuild;
mod section;
mod spindle;
#[cfg(test)]
mod tests;
use section::{Section, Trace};

/// Most edges one blend takes.
pub(crate) const MAX_EDGES: usize = 4096;

/// The operation an invalid body is said of where it is the body given
/// to a blend built in place that fails the check, not the one built
/// (`rolling::unsound`): said as *"the body given to a blend is invalid"*.
pub(crate) const BODY_GIVEN: &str = "the body given to a blend";

/// Which blend is asked for: the words of what is refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Kind {
    Chamfer,
    Fillet,
}

/// The size of the blend of one edge.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Size {
    Chamfer(ChamferSize),
    /// The radius of a fillet.
    Radius(f64),
    /// The radius of a fillet as a law along its edge ([`law`]): built in
    /// place along any edge.
    Law(law::RadiusLaw),
}

/// One edge to blend.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Request {
    pub edge: EdgeId,
    /// Which of the two faces of the edge is the first, when that matters
    /// (a chamfer's first distance is measured along it).
    pub first: Option<FaceId>,
    pub size: Size,
}

/// Where a face of a blended body came from.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum Face {
    /// A face of the body, cut back or grown: the faces of the body it is
    /// made of, in ascending order.
    Kept(Vec<FaceId>),
    /// The blend face of the edges with these indices in the request.
    Blend(Vec<usize>),
    /// The corner face at a vertex of the body where three blends meet.
    Corner(VertexId),
}

/// A blended body and where each of its entities came from.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Blended {
    pub body: Body,
    pub faces: Vec<Face>,
    pub edges: Vec<Option<EdgeId>>,
    pub vertices: Vec<Option<VertexId>>,
}

/// Why a blend is refused. The text depends on the kind of blend.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Reason {
    NotAnEdge,
    NotAFace,
    Twice,
    NotSolid,
    Smooth,
    Angle,
    Kind,
    KindLine,
    KindCircle,
    KindEllipse,
    KindSpline,
    /// A fillet whose radius varies along its edge: built in place
    /// whatever its edge is.
    KindLaw,
    /// A fillet whose radius varies is built only along an open edge on
    /// its own.
    LawAlone,
    /// The fades of a fillet's radius are together longer than its edge.
    LawTooLong,
    /// A fillet's radius whose border across its rim would lie so close
    /// round the rim's axis that all it leaves inside is within sixteen
    /// times the tolerance of the ball ([`BlendError::NearAxis`] without
    /// its numbers).
    NearAxis,
    /// A fillet whose torus reaches its own axis was built, and the body
    /// cannot be measured: its face's rows draw together towards the
    /// axis, and what is left of the face there the measure does not
    /// take. Not handed on.
    Unmeasured,
    /// The section of a blend along a rim reaches past the rim's axis: a
    /// fillet's ball that touches the face on one side of the rim does
    /// not touch the face across it, a chamfer's cut passes the axis. No
    /// tool is made of it (`revolve` would refuse the section as a
    /// profile that crosses its axis, in its own words, which is how
    /// this was said until 2026-12-03). A smaller size may fit; that the
    /// faces leave no room is not shown by it.
    PastAxis,
    EndsBadly,
    Reaches,
    LostNeighbour,
    InPieces,
    /// [`Reason::Reaches`], [`Reason::LostNeighbour`] and
    /// [`Reason::InPieces`] where no smaller size tried builds either: their
    /// words say that the size is too large, which sends the user to a
    /// smaller one ([`fit`], 2026-12-03).
    ReachesNoSmaller,
    LostNeighbourNoSmaller,
    InPiecesNoSmaller,
    InAFace,
    TooMany,
    NoCorner,
    CornerRadii,
    CornerKind,
    /// A measured post-check: the blend face is not tangent to a face it
    /// runs into (a bug).
    NotTangent,
    /// A face beside the blend has no normal where the check looks (a
    /// cone's tip, a sphere's pole, a collapsed edge of a freeform face).
    NoNormal,
    /// At a joint of a chain, a piece of the blend's own surface collapses
    /// (its normal has no length), so the pieces cannot be shown tangent.
    JointNoNormal,
    /// The faces across a smooth edge meet only within the angular
    /// tolerance (typical of an imported model), so the ball's section on
    /// the faces beyond does not land where it left the ones before.
    MeetsWithinAngle,
    Lost,
    FreeEnd,
    FreeClosed,
    /// Edges that go on into each other chamfered by a distance and an
    /// angle measured from faces on opposite sides of the chain.
    FreeChainAngle,
    /// A chamfer by a distance and an angle whose cut on the second face
    /// lies within sixteen tolerances of the edge at the middle of the
    /// edge (`rolling::narrow`).
    AngleNarrow,
    /// A chamfer by a distance and an angle whose cut on the second face
    /// lies outside that face at the middle of the edge
    /// (`rolling::beyond`).
    AngleBeyond,
    /// A chamfer by a distance and an angle whose line, followed out from
    /// the edge in a plane across it, stops meeting the second face before
    /// the cut on the first face comes to the distance
    /// (`rolling::grow`'s `Grown::Misses`).
    AngleMisses,
    FreeSurface,
    /// The blend's sections were followed to the end of its edge but not
    /// on past it (along the edge and its faces continued) as far as they
    /// have to go to be cut by the face at that end (2026-12-03; until
    /// then said as [`Reason::FreeSurface`]): the construction's limit.
    FreePastEnd,
    FreeApproximation,
    FreeTooLarge,
    /// [`Reason::FreeTooLarge`] of an edge whose cut at an end lies
    /// further back than the edge's middle (found going in from the end,
    /// `rolling::walked_in`, 2026-12-08): in the same words. Apart so that
    /// the edge is given to the tools as it was while such a cut was not
    /// found ([`other_ends`]): what the tools build of it they build
    /// still, and where they do not either, this is what is said.
    FreeTooLargeBack,
    /// An edge built in place whose end is no longer a corner of three
    /// faces once an earlier edge of the same blend is built, though it
    /// was one in the body given (`rolling::blend_items`, 2026-12-08;
    /// until then said as [`Reason::FreeEnd`], whose words, a corner of
    /// exactly three faces, were not true of the body the user sees): the
    /// earlier blend has taken the corner. The search for what fits reads
    /// it as no room (every edge of the size is made smaller together).
    FreeCornerTaken,
    /// The blend's sections, followed past an end of the edge as far as
    /// they may be (eight sizes, over the sine at which the edge meets
    /// the face there), never lie wholly beyond the face at that end
    /// (`rolling::march_out`, 2026-12-08; until then said as
    /// [`Reason::FreeEnd`]). A smaller size may mend it; not evidence of
    /// how much room the faces leave.
    FreeEndWide,
    FreeMeet,
    FreeMixed,
    FreeJoint,
    FreeChainSize,
    FreeRunsOver,
    /// The border is carried across a smooth edge of a face beside the
    /// edge, and the blend on the faces beyond it is not found within the
    /// tolerance (no ball rolls against them, the fit misses, the faces
    /// there have no normal or meet only within the angular tolerance):
    /// the construction's limit, not evidence of how much room the faces
    /// leave (`fit` does not read it as no room; until 2026-11-25 it was
    /// said as [`Reason::FreeRunsOver`]).
    FreeCarry,
    /// No ball of the radius touches both faces where it would have to:
    /// the two curves the faces' traces moved by the radius do not meet,
    /// or the ball's foot on a round face would lie at the edge itself,
    /// on the face's axis or more than half way round it (`section`).
    /// Until 2026-11-25 said too large *"below 0"*, which no face showed.
    NoBall,
    /// The blend face would fold through itself.
    FreeFolds,
    /// A border of a ring blend would lie off its face: not inside the
    /// face's outer loop and outside its holes all along (past a hole, or
    /// out of the face altogether; `rolling::borders_on_faces`, 2026-12-04;
    /// until then built, and the body refused only where it could not be
    /// meshed).
    FreeOffFace,
    /// A border of a ring blend crosses or touches itself (two of its
    /// points that are not neighbours within twenty tolerances), where the
    /// edge comes back near itself and the borders from its two sides
    /// meet: the blend would cross itself there
    /// (`rolling::clear_of_itself`, 2026-12-04).
    FreeCrossesItself,
    /// A border could not be shown clear of the other edges of its face,
    /// or of itself, in the work a proof is allowed: not shown to run over
    /// them, and not built (`rolling::clear_of_others`,
    /// `rolling::clear_of_itself`, 2026-12-04; until then said as
    /// [`Reason::FreeRunsOver`]). Not evidence of no room.
    FreeNotShownClear,
    /// The check of the blended body found a face beside a ring blend not
    /// bounded by its loops, where the blend's own proofs hold its border
    /// clear of the face's other edges, of itself and inside the face
    /// (`rolling::unsound`, 2026-12-04; until then said as
    /// [`Reason::FreeRunsOver`]): the check's rule of regions compares the
    /// loops' areas from polygons through them, which a border near
    /// another edge of the face can turn round. Not evidence of no room.
    FreeCheckNotShown,
    /// The blend's sections across the edge would run back along it,
    /// where the edge bends more tightly than the blend reaches from it
    /// (`rolling::folds`, along), and the fillet is not tried along the
    /// balls' own path (a closed edge, a radius that varies, borders
    /// carried across smooth edges; a chamfer).
    FreeRunsBack,
    /// The fillet tried along the balls' own path (where its sections
    /// across the edge run back) folds there too: its sections, square to
    /// the path of the balls' centres, run back along that path, which
    /// bends more tightly than the radius (`rolling::folds`, along, on the
    /// face `chain::build_alone` made).
    PathRunsBack,
    /// A chamfer face would pass through a face beside its edge: a face's
    /// trace from the edge to the cut line is shown on the other side of
    /// the chamfer's line. A fillet face would: a face's trace from the
    /// edge to the ball's foot is shown inside the ball, behind its arc.
    Through,
    /// A chamfer face or a fillet face would pass through a face beside its
    /// edge beyond its cut line or the ball's foot: that face, going on
    /// past it, comes back across the chamfer's line (the ball's arc) into
    /// what the blend changes (a face that curls back towards the edge;
    /// 2026-12-04, `rolling::shown::passes_through`).
    ThroughBeyond,
    /// Whether a chamfer's line or a fillet's arc keeps clear of a face
    /// beside its edge beyond the foot could not be settled in a plane
    /// across the edge: the look at the face beyond the foot went past its
    /// bounds (2026-12-04, `rolling::shown::passes_through`).
    Unheld,
    /// A chamfer in place whose cut line is carried across a smooth edge
    /// of a face beside the edge onto the face beyond, where that face's
    /// trace across the edge is not worked out (a cone, a spline face
    /// whose control net is not an extrusion's along the edge,
    /// `rolling::extrusion`: one whose sections change along it) or what
    /// it shows is not decided (`carried`; since 2026-12-01 also a face
    /// beyond that runs on from the foot towards the chamfer and has no
    /// straight edge along the edge to end it, where its boundary does not
    /// show whether it reaches into the region between the feet,
    /// `carried::sought`): whether the chamfer's line
    /// keeps clear of the faces is not known, so nothing is built. Not
    /// read by `fit` as no room, nor as a size a smaller one mends:
    /// nothing about the room is shown. Until 2026-11-26 such a chamfer
    /// was left to the construction's own checks, which do not hold the
    /// line there.
    CarriedUnheld,

    FreeGoesOn,
    FreeRollOver,
    TakenWhole,
    /// The faces are tangent at the edge's middle, though not all along
    /// it: where a chamfer's side is read ([`along::tangent_at_middle`];
    /// a fillet of such an edge is refused with the place).
    MiddleTangent,
    /// The faces are too close to tangent at the edge's middle, where the
    /// construction in place starts its ball, for a ball to be started
    /// (`1 + b1·b2` at most 1e-9 for the directions `b1`, `b2` into the
    /// faces: within 4.5e-5 rad of opposite), though not tangent there by
    /// the kernel's measure ([`SMOOTH_SINE`]).
    FreeNearlySmooth,
}

impl Reason {
    pub(crate) fn text(self, kind: Kind) -> &'static str {
        match kind {
            Kind::Chamfer => self.chamfer(),
            Kind::Fillet => self.fillet(),
        }
    }

    fn chamfer(self) -> &'static str {
        match self {
            Reason::NotAnEdge => "there is no such edge in the body",
            Reason::NotAFace => "the face is not one of the two faces of the edge",
            Reason::Twice => "the edge is given twice",
            Reason::NotSolid => {
                "only an edge between two faces of a solid can be chamfered (not a seam, nor the border of a sheet)"
            }
            Reason::Smooth => {
                "the two faces are tangent along this edge: there is no corner to chamfer"
            }
            Reason::Angle => {
                "the angle has to be more than zero and less than what is left of half a turn by the angle between the faces"
            }
            Reason::Kind | Reason::NearAxis | Reason::Unmeasured => {
                "this kind of edge is not built yet: a chamfer takes a straight edge between planes and cylinders along it and a circular edge between a plane, a cylinder or a cone about its axis"
            }
            Reason::KindLine => {
                "a straight edge next to a face that is neither a plane nor a cylinder along the edge (a cone, a freeform face) is not built yet (the chamfer face would not be flat)"
            }
            Reason::KindCircle => {
                "a circular edge between faces that are not a plane, a cylinder or a cone about the circle's axis is not built yet"
            }
            Reason::KindEllipse => {
                "an elliptic edge is not built yet (the chamfer face would be a ruled surface)"
            }
            Reason::KindSpline => {
                "a freeform edge is not built yet (the chamfer face would be a ruled surface)"
            }
            Reason::KindLaw | Reason::LawAlone | Reason::LawTooLong => {
                "a chamfer has no radius to vary along its edge"
            }
            Reason::EndsBadly => {
                "the chamfer does not end cleanly: at one end of the edge it would stop in a face of its own, because the faces there are neither all convex or all concave like the edge, nor square to it, nor does the edge go on in another chamfered edge; chamfer the edges it continues in as well, or leave this one out"
            }
            Reason::Reaches => {
                "the chamfer reaches a face that is neither next to the edge nor at one of its ends: the distance is too large, or two chamfers meet in the middle of a face"
            }
            Reason::PastAxis => {
                "the distance is too large for this rim: the chamfer's cut would pass the rim's axis, and take away the whole of the face it runs over"
            }
            Reason::LostNeighbour => {
                "the chamfer takes away the whole of a face next to the edge, or does not reach it: the distance is too large"
            }
            Reason::InPieces => {
                "the chamfer face came out in pieces or not at all: the distance is too large for what is near the edge"
            }
            Reason::ReachesNoSmaller => {
                "the chamfer reaches a face that is neither next to the edge nor at one of its ends, and no smaller distance tried builds either"
            }
            Reason::LostNeighbourNoSmaller => {
                "the chamfer takes away the whole of a face next to the edge, or does not reach it, and no smaller distance tried builds either"
            }
            Reason::InPiecesNoSmaller => {
                "the chamfer face came out in pieces or not at all, and no smaller distance tried builds either"
            }
            Reason::InAFace => {
                "the chamfer face lies in the surface of a face of the body and became part of it"
            }
            Reason::TooMany => "more edges than one chamfer takes",
            Reason::NoCorner | Reason::CornerRadii | Reason::CornerKind | Reason::NotTangent => {
                "the corner where three chamfers meet could not be made flat"
            }
            Reason::NoNormal => {
                "a face beside the chamfer has no normal where it meets it (a cone's tip, a sphere's pole, a collapsed edge of a freeform face); chamfer edges that keep clear of it"
            }
            Reason::JointNoNormal => {
                "two pieces of the chamfer meet at a joint where one of them collapses (its surface has no normal there), so they cannot be shown to meet smoothly; chamfer those edges apart, or with another distance"
            }
            Reason::MeetsWithinAngle => {
                "the faces across a smooth edge the chamfer runs over only meet within the angular tolerance (as in many imported models); end the chamfer before that edge"
            }
            Reason::FreeEnd => {
                "the chamfer of a freeform edge does not end cleanly: each end of the edge has to be a corner of exactly three faces whose third face the chamfer runs into across the edge"
            }
            Reason::FreeClosed => {
                "a chamfer along a closed freeform edge whose vertex other edges pass through (a seam) is not built yet"
            }
            Reason::FreeChainAngle => {
                "edges that go on smoothly into each other, both faces going on across the joint, are chamfered by a distance and an angle measured from faces on opposite sides of the chain: a chamfer along such a chain measures its angle from one of its two faces all along; give every edge of the chain the same first face"
            }
            Reason::AngleNarrow => {
                "the chamfer's line at the angle from its cut on the first face meets the second face within sixteen times the tolerance of the edge at the middle of the edge: the chamfer face would be too narrow there to be told apart; give a larger angle, or another distance"
            }
            Reason::AngleBeyond => {
                "the chamfer's line at the angle from its cut on the first face meets the second face's surface outside the face at the middle of the edge, beyond one of its other edges: the angle, or the distance, is too large for that face"
            }
            Reason::AngleMisses => {
                "the chamfer's line at the angle does not reach the second face: in a plane across the edge, its cut on the first face followed out from the edge, the line at the angle from it stops meeting the second face ahead of that cut before the cut comes to the distance; give a smaller angle, or a smaller distance"
            }
            Reason::FreeSurface => {
                "the chamfer face along this edge could not be followed: the distance does not fit on a face somewhere along it"
            }
            Reason::FreePastEnd => {
                "the chamfer face along this edge is not built: past the end of the edge 3DCraft follows it along the edge and the faces beside it continued, and there it could not be followed as far as it has to go to be cut by the face at that end; an end such as this is not built yet"
            }
            Reason::FreeApproximation => {
                "the chamfer face along this edge could not be approximated within the tolerance"
            }
            Reason::FreeTooLarge | Reason::FreeTooLargeBack => {
                "the chamfer reaches past an edge at the end of the edge: the distance is too large for that face"
            }
            Reason::FreeCornerTaken => {
                "another edge of this feature has taken the corner this edge ends in (the faces that met there no longer do): at this distance the two do not fit side by side there; a smaller distance may fit"
            }
            Reason::FreeEndWide => {
                "the chamfer is too wide for the face at one end of this edge: that face is narrower there than the chamfer is wide; a smaller distance may fit"
            }
            Reason::FreeMeet => {
                "chamfers of freeform edges that meet in a vertex are not built yet: chamfer them one by one, or leave one out"
            }
            Reason::FreeMixed => {
                "a freeform edge cannot be chamfered together with edges between planes, cylinders and cones yet: chamfer them in two features"
            }
            Reason::FreeJoint => {
                "the chamfer cannot be carried on where this edge goes on smoothly into the next: a chain of freeform chamfers is built where both faces go on across the vertex, both edges convex or both concave, and not yet where one of the faces changes"
            }
            Reason::FreeChainSize => {
                "edges that go on smoothly into each other are chamfered by different distances: a chamfer along such a chain has one size; give them the same, or chamfer them in separate features"
            }
            Reason::TakenWhole => {
                "another edge of this chamfer, built first, takes this edge whole: leave one of the two out of the chamfer"
            }
            Reason::FreeRollOver => {
                "two chamfers meet in a vertex whose third edge turns the other way (concave between convex chamfers, or convex between concave ones); that is not built yet: leave one of them out"
            }
            Reason::FreeGoesOn => {
                "the chamfer cannot stop where this edge goes on smoothly into an edge that is not selected: chamfer the edges it continues in as well (chain selects them), or leave this one out"
            }
            Reason::FreeCrossesItself => {
                "the chamfer's cut line on a face beside this edge would cross or touch itself (where the edge comes back near itself, the cut lines from its two sides meet), so the chamfer would cross itself there: the distance is too large for that face"
            }
            Reason::FreeNotShownClear => {
                "the chamfer's border on a face beside this edge could not be shown clear of that face's other edges, or of itself, in the work a proof is allowed, so it is not built (a smaller distance may be shown clear)"
            }
            Reason::FreeCheckNotShown => {
                "the check of the chamfered body could not show that a face beside this edge is still bounded by its edges, the chamfer's cut line on it lying near another of its edges (the chamfer's own proof holds it clear of them), so it is not built (a smaller distance keeps further from that edge)"
            }
            Reason::FreeOffFace => {
                "the chamfer's cut line on a face beside this edge would lie off that face (past its other edges, or out of it altogether): the distance is too large for that face"
            }
            Reason::FreeFolds => {
                "the chamfer face along this edge would fold through itself: its cut line on a face beside the edge goes past where the lines across the edge meet (over the top of a small cap, say): the distance is too large for that face"
            }
            Reason::FreeRunsBack => {
                "the chamfer face along this edge would fold over itself: the edge bends more tightly than the chamfer reaches from it, so there its lines across the edge (each in the plane square to the edge) run back along it: the distance is too large for this edge"
            }
            // Only a fillet is tried along the balls' path.
            Reason::PathRunsBack => {
                "the chamfer face along this edge would fold over itself: its lines across the edge run back along it: the distance is too large for this edge"
            }
            Reason::Through => {
                "the chamfer face would pass through a face beside the edge (its line across the edge runs through that face, as through a pipe chamfered far along it): the distance is too large for that face"
            }
            Reason::Unheld => {
                "whether the chamfer face keeps clear of a face beside the edge that goes on past the cut line could not be settled in a plane across the edge (the look along that face went past its bounds: 16 stretches come back across the chamfer's line, 256 in all, 4096 pieces): the chamfer is not built"
            }
            Reason::ThroughBeyond => {
                "the chamfer face would pass through a face beside the edge: beyond the cut line on it that face curls back across the chamfer's line, into what the chamfer cuts away or fills: give another distance, a smaller one or one that takes the cut line past where the face comes back"
            }
            Reason::CarriedUnheld => {
                "the cut line on a face beside the edge would run on across a smooth edge of that face onto this face, and whether the chamfer's line keeps clear of the faces there is not worked out for this face (a cone; a freeform face whose control net is not that of an extrusion along the edge, such as one whose section changes along it; a section that lies at the cut line's distance from the edge more than once, or is too intricate to decide; or a face that runs on past the cut line towards the chamfer and is not ended by an edge along this edge, where what ends it does not show whether it reaches into the chamfer): the chamfer is not built; give a distance that keeps the cut line on the face beside the edge"
            }
            Reason::FreeRunsOver => {
                "the chamfer's border runs off a face beside the edge across one of its other edges along the way: the distance is too large for that face, or the chamfer would have to carry on onto the next face, which is not built yet"
            }
            Reason::FreeCarry => {
                "the chamfer's cut line runs over a smooth edge of a face beside the edge, and it could not be carried on onto the face beyond within the tolerance: give another distance"
            }
            Reason::NoBall => {
                "the chamfer's cut lines do not lie on both faces beside the edge: give another distance"
            }
            Reason::MiddleTangent => {
                "the two faces are tangent at the middle of this edge, though not all along it: whether a chamfer cuts the edge away or fills it is read at its middle, where this edge has no corner; a chamfer of such an edge is not built yet"
            }
            Reason::FreeNearlySmooth => {
                "the two faces are within 0.003° of tangent at the middle of this edge: too flat a corner there for a chamfer to be started"
            }
            Reason::Lost => craft3d_math::bug_text!("the chamfer lost track of an entity"),
        }
    }

    fn fillet(self) -> &'static str {
        match self {
            Reason::NotAnEdge => "there is no such edge in the body",
            Reason::NotAFace => "the face is not one of the two faces of the edge",
            Reason::Twice => "the edge is given twice",
            Reason::NotSolid => {
                "only an edge between two faces of a solid can be filleted (not a seam, nor the border of a sheet)"
            }
            Reason::Smooth | Reason::Angle => {
                "the two faces are tangent along this edge: there is no corner to round"
            }
            Reason::Kind => {
                "this kind of edge is not built yet: a fillet takes a straight edge between planes and cylinders along it and a circular edge between a plane, a cylinder or a cone about its axis"
            }
            Reason::KindLine => {
                "a straight edge next to a face that is neither a plane nor a cylinder along the edge (a cone, a freeform face) is not built yet (the fillet face would not be a cylinder)"
            }
            Reason::KindCircle => {
                "a circular edge between faces that are not a plane, a cylinder or a cone about the circle's axis is not built yet (the fillet face would not be a torus)"
            }
            Reason::KindEllipse => {
                "an elliptic edge is not built yet (the fillet face would be a canal surface that is neither a cylinder nor a torus)"
            }
            Reason::KindSpline => {
                "a freeform edge is not built yet (the fillet face would be a canal surface that is neither a cylinder nor a torus)"
            }
            Reason::KindLaw => {
                "a fillet whose radius varies along its edge cannot be built together with these edges yet: fillet it in a feature of its own"
            }
            Reason::LawAlone => {
                "a fillet whose radius varies along its edge is built only along an open edge on its own, each end a corner of exactly three faces or a point in which its radius runs to nothing: not yet round a closed edge, in a chain, where another blended edge ends in one of its vertices, or where its border crosses a smooth edge of a face beside it; give it one radius, or leave the other edges out"
            }
            Reason::LawTooLong => {
                "the lengths over which the fillet's radius changes are together longer than the edge: give shorter ones"
            }
            Reason::Unmeasured => {
                "the fillet runs so close round the rim's axis that the body it leaves cannot be measured, and such a body is not handed on: give a smaller radius"
            }
            Reason::NearAxis => {
                "the fillet's border on the face across the rim would be a circle so close round the rim's axis that all it leaves inside lies within sixteen times the tolerance of the ball itself, which is not built; a smaller radius keeps the border clear of the axis, and the radius that puts the ball's centre on the axis makes the fillet a piece of a ball"
            }
            Reason::EndsBadly => {
                "the fillet does not end cleanly: at one end of the edge it would stop in a face of its own, because the faces there are neither all convex or all concave like the edge, nor square to it, nor does the edge go on in another filleted edge; fillet the edges it continues in as well, or leave this one out"
            }
            Reason::Reaches => {
                "the fillet reaches a face that is neither next to the edge nor at one of its ends: the radius is too large, or two fillets meet in the middle of a face"
            }
            Reason::PastAxis => {
                "the radius is too large for this rim: a ball of it that touches one of the two faces would lie past the rim's axis and not touch the other"
            }
            Reason::LostNeighbour => {
                "the fillet takes away the whole of a face next to the edge, or does not reach it: the radius is too large"
            }
            Reason::InPieces => {
                "the fillet face came out in pieces or not at all: the radius is too large for what is near the edge"
            }
            Reason::ReachesNoSmaller => {
                "the fillet reaches a face that is neither next to the edge nor at one of its ends, and no smaller radius tried builds either"
            }
            Reason::LostNeighbourNoSmaller => {
                "the fillet takes away the whole of a face next to the edge, or does not reach it, and no smaller radius tried builds either"
            }
            Reason::InPiecesNoSmaller => {
                "the fillet face came out in pieces or not at all, and no smaller radius tried builds either"
            }
            Reason::InAFace => {
                "the fillet face lies in the surface of a face of the body and became part of it"
            }
            Reason::TooMany => "more edges than one fillet takes",
            Reason::NoCorner => "the corner where three fillets meet could not be made",
            Reason::CornerRadii => {
                "fillets of different radii meet in this corner: the vertex blend between them is not built yet; give the edges that meet there one radius, or leave one of them sharp"
            }
            Reason::CornerKind => {
                "three or more fillets meet at the end of this edge in a corner that is not built yet: a corner is made where exactly three straight edges meet, all convex or all concave, all filleted with one radius; leave one of the edges sharp (two fillets run out into each other)"
            }
            Reason::NotTangent => {
                craft3d_math::bug_text!(
                    "the fillet face came out not tangent to a face it should run into smoothly"
                )
            }
            Reason::NoNormal => {
                "a face the fillet runs into has no normal where it meets it (a cone's tip, a sphere's pole, a collapsed edge of a freeform face), so the fillet cannot be made tangent there; fillet edges that keep clear of it, or a smaller radius"
            }
            Reason::JointNoNormal => {
                "two pieces of the fillet meet at a joint where one of them collapses (its surface has no normal there, as where the ball's path pinches), so they cannot be shown tangent; fillet those edges apart, or with another radius"
            }
            Reason::MeetsWithinAngle => {
                "the faces across a smooth edge the fillet rolls over only meet within the angular tolerance (as in many imported models), so the ball does not land on the faces beyond where it left the ones before; end the fillet before that edge, or rebuild the faces to meet tangentially"
            }
            Reason::FreeEnd => {
                "the fillet of a freeform edge does not end cleanly: each end of the edge has to be a corner of exactly three faces whose third face the fillet runs into across the edge"
            }
            Reason::FreeClosed => {
                "a fillet along a closed freeform edge whose vertex other edges pass through (a seam) is not built yet"
            }
            Reason::FreeChainAngle
            | Reason::AngleNarrow
            | Reason::AngleBeyond
            | Reason::AngleMisses => "a fillet has no angle",
            Reason::FreeSurface => {
                "the rolling ball along this edge could not be followed: the radius does not fit between the faces somewhere along it, or a face turns too sharply under it"
            }
            Reason::FreePastEnd => {
                "the fillet along this edge is not built: past the end of the edge 3DCraft follows the rolling ball along the edge and the faces beside it continued, and there it could not be followed as far as it has to go to be cut by the face at that end; an end such as this is not built yet"
            }
            Reason::FreeApproximation => {
                "the fillet face along this edge could not be approximated within the tolerance"
            }
            Reason::FreeTooLarge | Reason::FreeTooLargeBack => {
                "the fillet reaches past an edge at the end of the edge: the radius is too large for that face"
            }
            Reason::FreeCornerTaken => {
                "another edge of this feature has taken the corner this edge ends in (the faces that met there no longer do): at this radius the two do not fit side by side there; a smaller radius may fit"
            }
            Reason::FreeEndWide => {
                "the fillet is too wide for the face at one end of this edge: that face is narrower there than the fillet is wide; a smaller radius may fit"
            }
            Reason::FreeMeet => {
                "fillets of freeform edges that meet in a vertex are not built yet: fillet them one by one, or leave one out"
            }
            Reason::FreeMixed => {
                "a freeform edge cannot be filleted together with edges between planes, cylinders and cones yet: fillet them in two features"
            }
            Reason::FreeJoint => {
                "the fillet cannot be carried on where this edge goes on smoothly into the next: both edges have to be convex or both concave, and across the vertex either both faces go on or one of them goes on in a face tangent to it across a smooth edge, with no other edge there; otherwise the ball that touches both there could not be found"
            }
            Reason::FreeChainSize => {
                "edges that go on smoothly into each other are filleted with different radii: a fillet along such a chain has one radius; give them the same, or fillet them in separate features"
            }
            Reason::TakenWhole => {
                "another edge of this fillet, built first, takes this edge whole: leave one of the two out of the fillet"
            }
            Reason::FreeRollOver => {
                "two fillets meet in a vertex whose third edge turns the other way (concave between convex fillets, or convex between concave ones): the ball would have to roll over that edge from one fillet into the other, a patch of its own that is not built yet; leave one of them out"
            }
            Reason::FreeGoesOn => {
                "the fillet cannot stop where this edge goes on smoothly into an edge that is not selected: fillet the edges it continues in as well (chain selects them), or leave this one out"
            }
            Reason::FreeCrossesItself => {
                "the line where the rolling ball touches a face beside this edge would cross or touch itself (where the edge comes back near itself, the lines from its two sides meet), so the fillet would cross itself there: the radius is too large for that face"
            }
            Reason::FreeNotShownClear => {
                "the fillet's border on a face beside this edge could not be shown clear of that face's other edges, or of itself, in the work a proof is allowed, so it is not built (a smaller radius may be shown clear)"
            }
            Reason::FreeCheckNotShown => {
                "the check of the filleted body could not show that a face beside this edge is still bounded by its edges, the fillet's border on it lying near another of its edges (the fillet's own proof holds it clear of them), so it is not built (a smaller radius keeps further from that edge)"
            }
            Reason::FreeOffFace => {
                "where the rolling ball touches a face beside this edge would lie off that face (past its other edges, or out of it altogether): the radius is too large for that face"
            }
            Reason::FreeFolds => {
                "the fillet face along this edge would fold through itself: where the ball touches a face beside the edge goes past where the sections across the edge meet (over the top of a small cap, say): the radius is too large for that face"
            }
            Reason::FreeRunsBack => {
                "the fillet face along this edge would fold over itself: the edge bends more tightly than the fillet reaches from it, so there the rolling ball's sections across the edge (each in the plane square to the edge) run back along it; a fillet whose sections follow the ball's own path instead is built along an open edge of one radius whose borders stay on its two faces, not yet along this one: give a smaller radius"
            }
            Reason::PathRunsBack => {
                "the fillet face along this edge would fold over itself: the edge bends more tightly than the fillet reaches from it, and the path of the rolling ball's centre, along which such a fillet is built instead, bends more tightly than the radius too, so the ball's sections run back along that path as well: give a smaller radius"
            }
            Reason::Through => {
                "the fillet face would pass through a face beside the edge: between the edge and where the rolling ball touches that face, the face bulges into the ball (a bead beside a groove's rim, say); a fillet whose ball rests on the bulge instead is not built yet: give another radius"
            }
            Reason::Unheld => {
                "whether the fillet face keeps clear of a face beside the edge that goes on past where the rolling ball touches it could not be settled in a plane across the edge (the look along that face went past its bounds: 16 stretches come back across the fillet face, 256 in all, 4096 pieces): the fillet is not built"
            }
            Reason::ThroughBeyond => {
                "the fillet face would pass through a face beside the edge: beyond where the rolling ball touches that face, the face curls back across the fillet face, into what the fillet rounds off or fills: give another radius"
            }
            // Only a chamfer's cut line is held so.
            Reason::CarriedUnheld => {
                "the border on a face beside the edge would run on across a smooth edge of that face onto this face, where whether the fillet keeps clear of the faces is not worked out: give a radius that keeps the border on the face beside the edge"
            }
            Reason::FreeRunsOver => {
                "the fillet's border runs off a face beside the edge across one of its other edges along the way (where the ball would roll on over a smooth edge onto the next face, or the face is too narrow for the radius); a fillet that carries on onto the next face in the middle of an edge is not built yet: give a smaller radius"
            }
            Reason::FreeCarry => {
                "the fillet's border runs over a smooth edge of a face beside the edge, and the ball could not be rolled on against the faces beyond it within the tolerance: give another radius"
            }
            Reason::NoBall => {
                "no ball of this radius fits against both faces beside the edge (none touches both, or it would touch a round face at the edge itself or more than half way round it): give a smaller radius"
            }
            Reason::MiddleTangent => {
                "the two faces are tangent at the middle of this edge, though not all along it: the rolling ball has no corner to round there"
            }
            Reason::FreeNearlySmooth => {
                "the two faces are within 0.003° of tangent at the middle of this edge, where the rolling ball is started: too flat a corner there for the ball to be found, at any radius"
            }
            Reason::Lost => craft3d_math::bug_text!("the fillet lost track of an entity"),
        }
    }
}

/// What a blend fails with; [`crate::chamfer`] and [`crate::fillet`] say
/// it in their own variants of [`KernelError`].
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum BlendError {
    /// A size that is not one, a body that is not valid, geometry.
    Kernel(KernelError),
    /// A refusal at the size asked for which the search for a size that
    /// fits was stopped at its bound on work (`fit::SEARCH_WORK`): no
    /// size that fits is given, and that none fits was not shown.
    Unsearched(Box<BlendError>),
    /// A size that does not fit beside `face`: none from `largest` on, as
    /// `shown` says (the cut or tangent line leaves the face from it on,
    /// worked out; or every size tried from it up to the size asked
    /// failed, [`fit`]).
    TooLarge {
        edge: EdgeId,
        face: FaceId,
        size: f64,
        largest: f64,
        shown: crate::Shown,
    },
    Refused {
        edge: Option<EdgeId>,
        face: Option<FaceId>,
        reason: Reason,
    },
    /// A fillet of `radius` along a rim whose border on the face across
    /// the rim would lie so close round the rim's axis that all it leaves
    /// inside is within sixteen times the tolerance of the ball
    /// ([`spindle::near_axis`]),
    /// or whose ball's centre lies within the tolerance of the axis
    /// without lying on it ([`on_axis`]). Radii up to `below` keep the
    /// border clear, and `own` puts the centre on the axis (the fillet a
    /// piece of the ball). Until 2026-12-03 `Spindle`: every radius whose
    /// torus reaches its own axis, which is built now ([`spindle`]).
    NearAxis {
        edge: EdgeId,
        radius: f64,
        below: f64,
        own: f64,
    },
    /// The boolean refused the tool of an edge.
    Boolean {
        edge: EdgeId,
        error: Box<KernelError>,
        /// Smaller sizes, tried, fail the same way.
        smaller_fails: bool,
    },
    /// The boolean that cuts the tool of `edge` into the body, the first
    /// of the blend, or the one that trims a tool where its edge ends,
    /// built a body that fails its own check (`error`, an invalid body).
    /// Said as [`BlendError::Boolean`], the boolean's refusal, unless the
    /// search for what fits finds the largest size that fits where the
    /// faces give it and the sizes past it fail too ([`fit`]). Until
    /// 2026-11-23 it was passed on as the kernel's error, and no search
    /// ran.
    Invalid {
        edge: EdgeId,
        error: Box<KernelError>,
    },
    /// A fade of the law of `edge`'s fillet that is not built: its radius
    /// changes too fast, or runs to less than the tolerance tells from
    /// nothing ([`law::FadeFault`], with what would be built).
    Fade { edge: EdgeId, fault: law::FadeFault },
    /// The two faces of `edge` are tangent at a place strictly inside it,
    /// though not all along it: a fillet's section runs to nothing there
    /// ([`along`]); for a chamfer, the place is the edge's middle, where
    /// its side is read.
    Pinched { edge: EdgeId, pinch: along::Pinch },
}

impl From<KernelError> for BlendError {
    fn from(error: KernelError) -> Self {
        BlendError::Kernel(error)
    }
}

impl From<GeomError> for BlendError {
    fn from(error: GeomError) -> Self {
        BlendError::Kernel(KernelError::Geometry(error))
    }
}

fn refused(edge: EdgeId, reason: Reason) -> BlendError {
    BlendError::Refused {
        edge: Some(edge),
        face: None,
        reason,
    }
}

fn lost() -> BlendError {
    BlendError::Refused {
        edge: None,
        face: None,
        reason: Reason::Lost,
    }
}

/// The two uses of `edge` by two different faces: `None` for an edge that
/// is not between two faces (a seam, the border of a sheet, no edge).
fn two_faces(uses: &[Vec<Use>], edge: EdgeId) -> Option<[Use; 2]> {
    let [a, b] = <[Use; 2]>::try_from(uses.get(edge.0 as usize)?.as_slice()).ok()?;
    (a.face != b.face).then_some([a, b])
}

/// The two faces of `edge` (see [`two_faces`]).
fn faces_of(uses: &[Vec<Use>], edge: EdgeId) -> Option<[FaceId; 2]> {
    two_faces(uses, edge).map(|[a, b]| [a.face, b.face])
}

/// Per vertex, the edges that end in it.
fn vertex_edges(body: &Body) -> Vec<Vec<EdgeId>> {
    let mut edges: Vec<Vec<EdgeId>> = vec![Vec::new(); body.vertices.len()];
    for (index, edge) in body.edges.iter().enumerate() {
        let id = EdgeId(index_u32(index));
        for vertex in [edge.start, edge.end] {
            if let Some(list) = edges.get_mut(vertex.0 as usize)
                && !list.contains(&id)
            {
                list.push(id);
            }
        }
    }
    edges
}

/// The faces at `vertex`: those whose loops use an edge that ends there.
fn faces_at(at: &[Vec<EdgeId>], uses: &[Vec<Use>], vertex: VertexId) -> BTreeSet<FaceId> {
    at.get(vertex.0 as usize)
        .into_iter()
        .flatten()
        .filter_map(|e| uses.get(e.0 as usize))
        .flatten()
        .map(|u| u.face)
        .collect()
}

/// The outward normal of `face` at the point of it nearest `point`.
fn outward(body: &Body, face: FaceId, point: Vec3) -> Result<Vec3, BlendError> {
    let (_, normal) =
        body.face(face)
            .ok_or_else(lost)?
            .nearest(point)?
            .ok_or(GeomError::InvalidParameter(
                "a face has no normal where an edge runs along it",
            ))?;
    Ok(normal)
}

/// The unit tangent of an edge's curve at `t`, in the curve's direction.
fn tangent(curve: &Curve3, t: f64) -> Result<Vec3, BlendError> {
    let (_, derivative) = curve.derivatives(t);
    derivative
        .normalized()
        .ok_or(BlendError::Kernel(KernelError::Geometry(
            GeomError::InvalidParameter("an edge without a direction"),
        )))
}

/// Whether an edge that leaves along `away` goes straight on from one
/// that arrives along `arriving` (both unit directions): the test the
/// edges of a chain are picked with ([`tangent_chain`]).
fn straight_on(arriving: Vec3, away: Vec3) -> bool {
    arriving.dot(away) > 1.0 - 1e-9
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Turn {
    Convex,
    Concave,
    Smooth,
}

/// What an edge looks like across itself at the middle: the directions
/// into its two faces, at right angles to the edge.
#[derive(Clone, Copy, Debug)]
struct Across {
    /// The two faces, in the order of their uses.
    faces: [FaceId; 2],
    /// The directions along the faces away from the edge.
    into: [Vec3; 2],
    turn: Turn,
    /// How far they turn: the sine of the angle between the faces,
    /// negative where the edge is convex.
    sine: f64,
}

/// Below this sine two faces are tangent along their edge.
const SMOOTH_SINE: f64 = 1e-6;

/// How far the two faces of `edge` turn against each other where it
/// passes nearest `point` (an end of it): the sine of the angle between
/// their normals, `None` where the edge is not between two faces. Where
/// it passes nearest is the edge's own nearest point, within its range
/// (`Curve3::nearest_in`; until 2026-11-29 its whole curve's); one not
/// found is an error, as a projection that failed was.
fn sine_at(
    body: &Body,
    uses: &[Vec<Use>],
    edge: EdgeId,
    point: Vec3,
) -> Result<Option<f64>, BlendError> {
    let (Some(data), Some([a, b])) = (body.edge(edge), two_faces(uses, edge)) else {
        return Ok(None);
    };
    let (t, _) = data
        .curve
        .nearest_in(data.range, point)
        .ok_or(GeomError::InvalidParameter(
            "the nearest point of an edge to a place was not found",
        ))?;
    let at = data.curve.eval(t);
    let (na, nb) = (outward(body, a.face, at)?, outward(body, b.face, at)?);
    // Normals of opposite sense (a knife edge) are as far apart as can be.
    Ok(Some(if na.dot(nb) > 0.0 {
        na.cross(nb).length()
    } else {
        1.0
    }))
}

fn across(body: &Body, uses: &[Vec<Use>], edge: EdgeId) -> Result<Option<Across>, BlendError> {
    let Some(data) = body.edge(edge) else {
        return Ok(None);
    };
    across_at(body, uses, edge, 0.5 * (data.range.0 + data.range.1))
}

/// What `edge` looks like across itself at the parameter `t` of its
/// curve ([`across`] takes the middle).
fn across_at(
    body: &Body,
    uses: &[Vec<Use>],
    edge: EdgeId,
    t: f64,
) -> Result<Option<Across>, BlendError> {
    let (Some(data), Some([a, b])) = (body.edge(edge), two_faces(uses, edge)) else {
        return Ok(None);
    };
    let point = data.curve.eval(t);
    let along = tangent(&data.curve, t)?;
    let side = |used: Use| -> Result<(Vec3, Vec3), BlendError> {
        let normal = outward(body, used.face, point)?;
        let run = if used.reversed { -along } else { along };
        // Seen from outside the face lies to the left of its loops.
        let into = normal.cross(run).normalized().ok_or_else(lost)?;
        Ok((normal, into))
    };
    let (_, into_a) = side(a)?;
    let (normal_b, into_b) = side(b)?;
    let sine = into_a.dot(normal_b);
    let turn = if sine < -SMOOTH_SINE {
        Turn::Convex
    } else if sine > SMOOTH_SINE {
        Turn::Concave
    } else {
        Turn::Smooth
    };
    Ok(Some(Across {
        faces: [a.face, b.face],
        into: [into_a, into_b],
        turn,
        sine,
    }))
}

/// What a tool is swept along.
#[derive(Clone, Copy, Debug)]
enum Path {
    /// A straight edge from `start`, `length` along `along`.
    Line {
        start: Vec3,
        along: Vec3,
        length: f64,
    },
    /// A circle, or an arc of one, about the axis through `centre` along
    /// `axis`. `radial` points from the axis to the middle of the edge,
    /// where the directions into the faces were taken.
    Circle {
        centre: Vec3,
        axis: Vec3,
        radial: Vec3,
        radius: f64,
        /// For an arc: the direction from the axis to its start, and the
        /// angle it turns through about the axis.
        arc: Option<(Vec3, f64)>,
    },
}

/// One edge, worked out.
#[derive(Clone, Debug)]
struct Plan {
    edge: EdgeId,
    /// The first and the second face.
    faces: [FaceId; 2],
    /// The radius of a fillet; `None` for a chamfer.
    round: Option<f64>,
    /// The directions into the first and the second face from the edge,
    /// at the point the section is drawn at.
    into: [Vec3; 2],
    distances: [f64; 2],
    convex: bool,
    path: Path,
    /// The vertices at the start and the end, when the edge has ends.
    ends: Option<[VertexId; 2]>,
    /// How far the tool goes on past the start and past the end: a
    /// length along a line, an angle along an arc.
    longer: [f64; 2],
    /// Where the tool ends at a vertex against a plane that is not square
    /// to the edge: a point of that plane and its normal away from the
    /// edge. The tool is cut there, so that its end lies in the plane of
    /// the face it runs into (see [`end_plane`]).
    trims: [Option<(Vec3, Vec3)>; 2],
    /// A fillet along a circle whose ball would reach past the axis (its
    /// radius more than the rim's, along an earlier round more than the
    /// round's): the face across the rim and the radius that puts the
    /// ball's centre on the axis, which [`blend_inner`] tries.
    past_axis: Option<PastAxis>,
    /// Along a straight edge next to a cylinder: the blend in the plane
    /// across the edge ([`section`]). `None` between two planes and along
    /// a circle.
    section: Option<Section>,
    /// A chamfer whose line across the edge enters the face on this side
    /// (`section::enters`, exact for its lines and circles): no chamfer of
    /// the size exists, and [`construct`] builds nothing.
    enters: Option<usize>,
    /// What a distance along each face is in the size asked for: one for
    /// a chamfer, the radius over the distance for a fillet.
    scale: [f64; 2],
}

/// A fillet along a circle whose ball's centre lies past the circle's
/// axis, or within the tolerance of it on either side (see
/// [`Plan::past_axis`]).
#[derive(Clone, Copy, Debug)]
struct PastAxis {
    /// The face across the rim, which no ball of the size touches.
    face: FaceId,
    /// The radius that puts the ball's centre on the axis.
    own: f64,
    /// Whether the centre is within the tolerance of the axis (past it or
    /// short of it): the plan then takes it as on the axis and builds at
    /// the size asked for first, trying `own` only when that fails.
    within: bool,
}

impl Plan {
    fn distance_on(&self, face: FaceId) -> Option<f64> {
        let [a, b] = self.faces;
        let [da, db] = self.distances;
        if face == a {
            Some(da)
        } else if face == b {
            Some(db)
        } else {
            None
        }
    }

    fn largest(&self) -> f64 {
        self.distances[0].max(self.distances[1])
    }

    /// Whether the border on face `side` (0 or 1) of a blend along a
    /// circle lies on the circle's axis, within `tol`: the foot there is
    /// as far toward the axis as the rim is from it, so the border is one
    /// point (a fillet along an earlier round of its own radius: the
    /// ball's centre on the axis, the fillet a piece of the ball, which
    /// touches the face across the round only in that point).
    fn border_on_axis(&self, side: usize, tol: f64) -> bool {
        let Path::Circle { radius, radial, .. } = &self.path else {
            return false;
        };
        let Some(foot) = self.feet().get(side).copied() else {
            return false;
        };
        (radius + foot.dot(*radial)).abs() <= tol
    }

    /// The point of the circle's axis level with the foot on face `side`
    /// (0 or 1): where the border on that face is drawn together into
    /// one point when it lies on the axis ([`Plan::border_on_axis`]).
    /// `None` for a blend along a line.
    fn axis_point(&self, side: usize) -> Option<Vec3> {
        let Path::Circle { centre, axis, .. } = &self.path else {
            return None;
        };
        let foot = self.feet().get(side).copied()?;
        Some(*centre + *axis * foot.dot(*axis))
    }

    /// Where the blend leaves the first and the second face: offsets from
    /// the edge in the plane across it.
    fn feet(&self) -> [Vec3; 2] {
        match &self.section {
            Some(section) => section.feet,
            None => [
                self.into[0] * self.distances[0],
                self.into[1] * self.distances[1],
            ],
        }
    }

    /// How far into the face on `side` the point `offset` from the edge
    /// is, measured along the face across the edge.
    fn coordinate(&self, side: usize, offset: Vec3) -> f64 {
        match self.section.as_ref().and_then(|s| s.traces.get(side)) {
            Some(trace) => trace.coordinate(offset),
            None => self.into.get(side).map_or(0.0, |into| offset.dot(*into)),
        }
    }

    /// A straight edge between two planes (a line with no section next to
    /// a cylinder).
    fn between_planes(&self) -> bool {
        matches!(self.path, Path::Line { .. }) && self.section.is_none()
    }

    /// The section of a fillet along a circle in the half-plane through
    /// its axis (`[away from the axis, along it]`, from the circle's
    /// centre): `None` for a chamfer and along a line.
    fn meridian(&self) -> Result<Option<spindle::Meridian>, BlendError> {
        let (
            Some(ball),
            Path::Circle {
                axis,
                radial,
                radius,
                ..
            },
        ) = (self.round, &self.path)
        else {
            return Ok(None);
        };
        let flat = |v: Vec3| [v.dot(*radial), v.dot(*axis)];
        let [d1, d2] = self.distances;
        let [b1, b2] = self.into;
        let rim = [*radius, 0.0];
        let [x1, y1] = flat(b1 * d1);
        let [x2, y2] = flat(b2 * d2);
        let [cx, cy] = flat(ball_of(self)?);
        Ok(Some(spindle::Meridian {
            rim,
            centre: [rim[0] + cx, rim[1] + cy],
            radius: ball,
            feet: [[rim[0] + x1, rim[1] + y1], [rim[0] + x2, rim[1] + y2]],
        }))
    }
}

/// Per edge planned, the index of its plan.
fn by_edge(plans: &[Plan]) -> BTreeMap<EdgeId, usize> {
    plans.iter().enumerate().map(|(i, p)| (p.edge, i)).collect()
}

fn positive(name: &'static str, value: f64) -> Result<f64, BlendError> {
    if value.is_finite() && value > 0.0 {
        Ok(value)
    } else {
        Err(KernelError::InvalidSize { name, value }.into())
    }
}

/// The two distances of a size, given the angle between the directions
/// into the two faces. A fillet's are the same: where the ball touches.
fn distances(
    edge: EdgeId,
    size: Size,
    between: f64,
    half_tan: f64,
    tol: f64,
) -> Result<[f64; 2], BlendError> {
    let (name, pair) = match size {
        Size::Chamfer(ChamferSize::Distances { first, second }) => (
            "distance",
            [positive("distance", first)?, positive("distance", second)?],
        ),
        Size::Chamfer(ChamferSize::DistanceAngle { distance, angle }) => {
            let distance = positive("distance", distance)?;
            if !(angle.is_finite() && angle > 0.0 && angle + between < PI) {
                return Err(refused(edge, Reason::Angle));
            }
            // The sine rule in the triangle of the section.
            let second = distance * angle.psin() / (angle + between).psin();
            if !(second.is_finite() && second > 0.0) {
                return Err(refused(edge, Reason::Angle));
            }
            // The cut the angle gives on the second face narrower than
            // what the booleans tell apart: said as what it is, not as the
            // distance given (until 2026-12-04 *"distance must be a
            // positive, finite length, got"* that cut). A straight edge
            // beside a freeform face is planned here before it goes in
            // place, so the construction in place says the same
            // (`rolling::narrow`).
            if second <= 16.0 * tol && distance > 16.0 * tol {
                return Err(refused(edge, Reason::AngleNarrow));
            }
            ("distance", [distance, second])
        }
        Size::Radius(radius) => {
            let radius = positive("radius", radius)?;
            let distance = radius / half_tan;
            if !(half_tan.is_finite() && half_tan > 0.0 && distance.is_finite()) {
                return Err(refused(edge, Reason::Smooth));
            }
            // A fillet narrower than what the booleans tell apart.
            if radius <= 16.0 * tol {
                return Err(KernelError::InvalidSize {
                    name: "radius",
                    value: radius,
                }
                .into());
            }
            ("radius", [distance, distance])
        }
        // Not planned: built in place (`plan`).
        Size::Law(_) => return Err(refused(edge, Reason::KindLaw)),
    };
    for value in pair {
        // A chamfer narrower than what the booleans tell apart.
        if value <= 16.0 * tol {
            return Err(KernelError::InvalidSize { name, value }.into());
        }
    }
    Ok(pair)
}

/// The tangent of half the angle whose cosine is `cosine` (between the
/// directions into the two faces), from the cosine: exactly 1 for a
/// square corner, which the tangent of a rounded quarter turn is not.
fn half_tan(cosine: f64) -> f64 {
    (1.0 - cosine * cosine).max(0.0).sqrt() / (1.0 + cosine)
}

/// True when `surface` is turned about the line through `centre` along
/// `axis`, and is a plane across it, a cylinder or a cone.
fn about_axis(surface: &Surface, centre: Vec3, axis: Vec3, tol: f64, radius: f64) -> bool {
    let parallel = |other: Vec3| other.cross(axis).length() <= 1e-9;
    let on_axis = |point: Vec3| {
        let offset = point - centre;
        (offset - axis * offset.dot(axis)).length() <= tol.max(1e-12 * radius)
    };
    match surface {
        Surface::Plane(plane) => parallel(plane.frame().z()),
        Surface::Cylinder(cylinder) => {
            parallel(cylinder.frame().z()) && on_axis(cylinder.frame().origin())
        }
        Surface::Cone(cone) => parallel(cone.frame().z()) && on_axis(cone.frame().origin()),
        Surface::Sphere(_) | Surface::Torus(_) | Surface::Bezier(_) | Surface::Nurbs(_) => false,
    }
}

/// The faces of the requested edge, the first one first, the directions
/// into them from its middle and whether it is convex; refused for an
/// edge that is not one of the solid between two faces that meet at an
/// angle, or a first face that is not one of its two.
fn oriented(
    body: &Body,
    uses: &[Vec<Use>],
    request: &Request,
) -> Result<([FaceId; 2], [Vec3; 2], bool), BlendError> {
    let edge = request.edge;
    if body.edge(edge).is_none() {
        return Err(refused(edge, Reason::NotAnEdge));
    }
    let Some(found) = across(body, uses, edge)? else {
        return Err(refused(edge, Reason::NotSolid));
    };
    let [found_a, found_b] = found.faces;
    let [into_a, into_b] = found.into;
    let (faces, into) = match request.first {
        None => (found.faces, found.into),
        Some(first) if first == found_a => (found.faces, found.into),
        Some(first) if first == found_b => ([found_b, found_a], [into_b, into_a]),
        Some(first) => {
            return Err(BlendError::Refused {
                edge: Some(edge),
                face: Some(first),
                reason: Reason::NotAFace,
            });
        }
    };
    let convex = match found.turn {
        Turn::Convex => true,
        Turn::Concave => false,
        // Tangent at the middle: all along the edge (no corner), or only
        // there, which is said with the place.
        Turn::Smooth => {
            return Err(match along::tangent_at_middle(body, uses, edge) {
                Some(pinch) => BlendError::Pinched { edge, pinch },
                None => refused(edge, Reason::Smooth),
            });
        }
    };
    Ok((faces, into, convex))
}

fn plan(body: &Body, uses: &[Vec<Use>], request: &Request, tol: f64) -> Result<Plan, BlendError> {
    let edge = request.edge;
    let (faces, into, convex) = oriented(body, uses, request)?;
    // A radius that varies along the edge has no closed form: in place,
    // whatever the edge is.
    if matches!(request.size, Size::Law(_)) {
        return Err(refused(edge, Reason::KindLaw));
    }
    let data = body.edge(edge).ok_or_else(lost)?;
    let surfaces = [
        &body.face(faces[0]).ok_or_else(lost)?.surface,
        &body.face(faces[1]).ok_or_else(lost)?.surface,
    ];
    let (path, ends) = match &data.curve {
        Curve3::Line(line) => {
            let along = line.direction();
            let length = data.range.1 - data.range.0;
            if !(length.is_finite() && length > tol) {
                return Err(refused(edge, Reason::Kind));
            }
            (
                Path::Line {
                    start: data.curve.eval(data.range.0),
                    along,
                    length,
                },
                Some([data.start, data.end]),
            )
        }
        Curve3::Circle(circle) => {
            let (centre, axis) = (circle.frame().origin(), circle.frame().z());
            if !surfaces
                .iter()
                .all(|s| about_axis(s, centre, axis, tol, circle.radius()))
            {
                return Err(refused(edge, Reason::KindCircle));
            }
            let sweep = data.range.1 - data.range.0;
            if !(sweep.is_finite() && sweep * circle.radius() > tol && sweep <= TAU * (1.0 + 1e-9))
            {
                return Err(refused(edge, Reason::Kind));
            }
            let whole = data.start == data.end && (sweep - TAU).abs() <= 1e-9 * TAU;
            let from_axis = |t: f64| (data.curve.eval(t) - centre).normalized().ok_or_else(lost);
            let radial = from_axis(0.5 * (data.range.0 + data.range.1))?;
            let (arc, ends) = if whole {
                (None, None)
            } else if data.start == data.end {
                // An arc that closes on one vertex without being the
                // whole circle is not an edge of a valid body.
                return Err(refused(edge, Reason::Kind));
            } else {
                (
                    Some((from_axis(data.range.0)?, sweep)),
                    Some([data.start, data.end]),
                )
            };
            (
                Path::Circle {
                    centre,
                    axis,
                    radial,
                    radius: circle.radius(),
                    arc,
                },
                ends,
            )
        }
        Curve3::Ellipse(_) => return Err(refused(edge, Reason::KindEllipse)),
        Curve3::Nurbs(_) => return Err(refused(edge, Reason::KindSpline)),
    };
    let [into_first, into_second] = into;
    let cosine = into_first.dot(into_second).clamp(-1.0, 1.0);
    let between = cosine.pacos();
    let half_tan = half_tan(cosine);
    let mut distances = distances(edge, request.size, between, half_tan, tol)?;
    let round = match request.size {
        Size::Radius(radius) => Some(radius),
        Size::Law(law) => Some(law.largest()),
        Size::Chamfer(_) => None,
    };
    let mut scale = match round {
        Some(_) => [half_tan, half_tan],
        None => [1.0, 1.0],
    };
    let mut section = None;
    let mut enters = None;
    if let Path::Line { start, along, .. } = path
        && !surfaces.iter().all(|s| matches!(s, Surface::Plane(_)))
    {
        // A cylinder beside a straight edge: the blend is the same in
        // every plane across the edge (see `section`).
        let traced = [
            section::trace(surfaces[0], start, along, into_first, tol),
            section::trace(surfaces[1], start, along, into_second, tol),
        ];
        let [Some(t1), Some(t2)] = traced else {
            return Err(refused(edge, Reason::KindLine));
        };
        let normals = [
            outward(body, faces[0], start)?,
            outward(body, faces[1], start)?,
        ];
        let spread = 1.0 + cosine;
        if spread.is_nan() || spread <= 1e-12 {
            return Err(refused(edge, Reason::Smooth));
        }
        let estimate = (into_first + into_second) * (distances[0] / spread);
        let made = section::section(
            edge,
            faces,
            [t1, t2],
            normals,
            along,
            convex,
            request.size,
            estimate,
            tol,
        )?;
        distances = made.distances;
        if let Some(radius) = round {
            scale = [radius / distances[0], radius / distances[1]];
        } else {
            enters = section::enters(&made, normals, convex, tol);
        }
        section = Some(made);
    }
    let mut past_axis = None;
    if let (
        Some(radius),
        Path::Circle {
            radius: rim,
            radial,
            ..
        },
    ) = (round, &path)
    {
        // How far the middle of the ball's section lies from the axis.
        // Clear of it by more than the radius, the face is a ring torus;
        // nearer, a torus that reaches its own axis, of which the face is
        // the piece between the ball's feet (`spindle`, since 2026-12-03;
        // refused until then).
        let [distance, _] = distances;
        let centre = (into_first + into_second) * (distance / (1.0 + cosine));
        let from_axis = rim + centre.dot(*radial);
        // A torus that reaches its own axis (as `spindle::Meridian` tells
        // it) whose border on a face lies so close round the axis that
        // all it leaves inside is within sixteen times the tolerance of
        // the ball: not built, and said before anything is.
        if from_axis > tol && from_axis - radius <= 1.5 * tol {
            let nearest = [into_first * distances[0], into_second * distances[1]]
                .iter()
                .map(|foot| rim + foot.dot(*radial))
                .fold(f64::INFINITY, f64::min);
            if spindle::near_axis(nearest, radius, tol) {
                let below = spindle::band_radius(*rim, (rim - nearest) / radius, tol);
                let own = radius * rim / (rim - from_axis);
                return Err(near_axis(edge, radius, below, own));
            }
        }
        // On the axis (within the tolerance, as `revolve` takes it) the
        // fillet face is a piece of the ball about that centre: the rim
        // of an earlier round of the same radius (2026-10-21).
        // Past the axis no ball of this size touches the face across
        // the rim; the radius that puts its centre on the axis may fit
        // (`blend_inner` tries it, to say so). Within the tolerance of
        // the axis, on either side, the centre counts as on it and the
        // size asked for is built first; when that does not build, the
        // radius on the axis decides what is said (2026-10-22: the band
        // round a round's radius was refused with a search's false
        // largest, below half of it).
        if from_axis.is_finite() && from_axis <= tol && from_axis != 0.0 {
            let reach = rim - from_axis;
            let own = radius * rim / reach;
            let feet = [into_first * distances[0], into_second * distances[1]];
            let side = usize::from(feet[1].dot(*radial) < feet[0].dot(*radial));
            if own.is_finite() && own > tol && own != radius {
                past_axis = faces.get(side).map(|face| PastAxis {
                    face: *face,
                    own,
                    within: from_axis >= -tol,
                });
            }
        }
    }
    Ok(Plan {
        edge,
        faces,
        round,
        into,
        distances,
        convex,
        path,
        ends,
        longer: [0.0, 0.0],
        trims: [None, None],
        past_axis,
        section,
        enters,
        scale,
    })
}

/// The edges of the loops of `face`.
fn face_edges(body: &Body, face: FaceId) -> Vec<EdgeId> {
    let mut edges = Vec::new();
    for coedge in body
        .face(face)
        .into_iter()
        .flat_map(|f| &f.loops)
        .filter_map(|l| body.loop_(*l))
        .flat_map(|l| &l.coedges)
    {
        if !edges.contains(&coedge.edge) {
            edges.push(coedge.edge);
        }
    }
    edges
}

/// An edge at a vertex: which way it leaves, and how it turns.
struct Leaving {
    edge: EdgeId,
    direction: Vec3,
    turn: Turn,
}

fn leaving(
    body: &Body,
    uses: &[Vec<Use>],
    at: &[Vec<EdgeId>],
    vertex: VertexId,
) -> Result<Vec<Leaving>, BlendError> {
    let mut found = Vec::new();
    for &edge in at.get(vertex.0 as usize).into_iter().flatten() {
        let data = body.edge(edge).ok_or_else(lost)?;
        let turn = across(body, uses, edge)?.map_or(Turn::Smooth, |a| a.turn);
        if data.start == vertex {
            found.push(Leaving {
                edge,
                direction: tangent(&data.curve, data.range.0)?,
                turn,
            });
        }
        if data.end == vertex {
            found.push(Leaving {
                edge,
                direction: -tangent(&data.curve, data.range.1)?,
                turn,
            });
        }
    }
    Ok(found)
}

/// Works out how far each tool goes on past the ends of its edge (see
/// the module documentation).
fn lengthen(
    body: &Body,
    uses: &[Vec<Use>],
    at: &[Vec<EdgeId>],
    plans: &mut [Plan],
    tol: f64,
) -> Result<(), BlendError> {
    for plan in plans.iter_mut() {
        let Some(ends) = plan.ends else {
            continue;
        };
        // A fillet whose ball's torus reaches its own axis (`spindle`).
        let reaches = plan
            .meridian()?
            .is_some_and(|section| section.reaches_axis(tol));
        let data = body.edge(plan.edge).ok_or_else(lost)?;
        let own = if plan.convex {
            Turn::Convex
        } else {
            Turn::Concave
        };
        let [f1, f2] = plan.feet();
        let beyond = [
            -tangent(&data.curve, data.range.0)?,
            tangent(&data.curve, data.range.1)?,
        ];
        let mut longer = [0.0, 0.0];
        let mut trims = [None, None];
        for ((slot, trim), (vertex, beyond)) in longer
            .iter_mut()
            .zip(trims.iter_mut())
            .zip(ends.into_iter().zip(beyond))
        {
            let others: Vec<Leaving> = leaving(body, uses, at, vertex)?
                .into_iter()
                .filter(|l| l.edge != plan.edge)
                .collect();
            let goes_on = others.iter().any(|l| straight_on(beyond, l.direction));
            if goes_on {
                continue;
            }
            // Such a fillet ends at a vertex whose one other face lies in
            // the plane across the edge there (the second rule of the
            // module documentation), where another tool runs on past a
            // vertex whose edges all turn like it. The solid is the same.
            // The tool that ends there has the borders of its spline face
            // end on the edges of the faces beside it, where the one that
            // runs on has them cross those edges, a meeting the boolean
            // loses at some sizes (`spindle`, 2026-12-03: a quarter rod's
            // rim).
            if reaches && square_end(body, uses, at, plan, vertex, beyond) {
                continue;
            }
            if others.iter().any(|l| l.turn != own) {
                if let Some((far, reach)) = end_plane(body, uses, at, plan, vertex, beyond)? {
                    let corner = body.vertex(vertex).ok_or_else(lost)?.point;
                    *trim = Some((corner, far));
                    *slot = reach;
                }
                continue;
            }
            match plan.path {
                Path::Line { start, along, .. } => {
                    // The chamfer plane holds the edge's direction and
                    // the line between the two cut lines. How far past
                    // the vertex does it cut the other edges there?
                    let Some(normal) = along.cross(f1 - f2).normalized() else {
                        return Err(lost());
                    };
                    let corner = body.vertex(vertex).ok_or_else(lost)?.point;
                    let height = normal.dot(corner - (start + f1));
                    let mut reach = 0.0_f64;
                    for other in &others {
                        let slope = normal.dot(other.direction);
                        if slope.abs() <= 1e-12 {
                            continue;
                        }
                        let s = -height / slope;
                        if s > 0.0 {
                            reach = reach.max(s * other.direction.dot(beyond));
                        }
                    }
                    let cap = 64.0 * plan.largest();
                    *slot = (1.5 * reach).min(cap) + plan.largest();
                }
                Path::Circle { radius, arc, .. } => {
                    // By an angle: as far along the circle as the
                    // chamfer is wide, twice over, and never so far that
                    // the tool closes on itself.
                    let sweep = arc.map_or(TAU, |(_, sweep)| sweep);
                    *slot = (2.0 * plan.largest() / radius).min(0.25 * (TAU - sweep));
                }
            }
        }
        plan.longer = longer;
        plan.trims = trims;
    }
    Ok(())
}

/// Whether the one face at `vertex` that is not a face of the edge of
/// `plan` is a plane across the edge there (its normal along `beyond`,
/// the edge's direction past the vertex): the end of a tool that stops
/// at the vertex lies in it.
fn square_end(
    body: &Body,
    uses: &[Vec<Use>],
    at: &[Vec<EdgeId>],
    plan: &Plan,
    vertex: VertexId,
    beyond: Vec3,
) -> bool {
    let mut faces = faces_at(at, uses, vertex);
    for face in plan.faces {
        faces.remove(&face);
    }
    let mut others = faces.into_iter();
    let (Some(end), None) = (others.next(), others.next()) else {
        return false;
    };
    match body.face(end).map(|face| &face.surface) {
        Some(Surface::Plane(plane)) => plane.frame().z().dot(beyond).abs() >= 1.0 - 1e-9,
        _ => false,
    }
}

/// Where a straight edge ends at `vertex` against the faces there in a
/// way none of the rules above covers (not all its edges turn like the
/// blended one, and the edge does not go on): when exactly one other face
/// meets there and it is a plane that is not square to the edge, the
/// blend ends in that plane, as a fillet or chamfer that runs out on a
/// face it meets at an angle does in other modellers: the tool is made
/// long enough to reach the plane and cut there, and its end then lies
/// in the plane of that face, which the boolean merges it into. Gives the
/// normal of the plane away from the edge and how far the tool has to go
/// on past the vertex; `None` where this does not apply (the tool ends
/// at the vertex across the edge, as before).
fn end_plane(
    body: &Body,
    uses: &[Vec<Use>],
    at: &[Vec<EdgeId>],
    plan: &Plan,
    vertex: VertexId,
    beyond: Vec3,
) -> Result<Option<(Vec3, f64)>, BlendError> {
    if !matches!(plan.path, Path::Line { .. }) {
        return Ok(None);
    }
    let mut faces = faces_at(at, uses, vertex);
    for face in plan.faces {
        faces.remove(&face);
    }
    let [end] = faces.into_iter().collect::<Vec<_>>()[..] else {
        return Ok(None);
    };
    let face = body.face(end).ok_or_else(lost)?;
    let Surface::Plane(plane) = &face.surface else {
        return Ok(None);
    };
    let normal = plane.frame().z();
    let slope = normal.dot(beyond);
    // Square to the edge: the tool's own end lies in the plane already.
    // Along the edge: the plane does not cut it.
    if slope.abs() >= 1.0 - 1e-9 || slope.abs() <= 1e-6 {
        return Ok(None);
    }
    // The normal away from the edge, which lies behind the vertex.
    let far = if slope > 0.0 { normal } else { -normal };
    // How far past the vertex the plane is at the corners of the section
    // (the edge, the two feet and their sum, which hold a fillet's arc).
    let [f1, f2] = plan.feet();
    let mut reach = 0.0_f64;
    for offset in [f1, f2, f1 + f2] {
        let s = -far.dot(offset) / far.dot(beyond);
        if s.is_finite() {
            reach = reach.max(s);
        }
    }
    let largest = plan.largest();
    if reach > 64.0 * largest {
        return Ok(None);
    }
    Ok(Some((far, 1.5 * reach + largest)))
}

/// The tool of `edge` cut by the plane through `point` square to `far`:
/// what lies beyond it (along `far`) is taken off. `size` bounds the tool.
///
/// The blend face has to keep one piece. The plane passes through the
/// vertex at the end of the edge, so nothing of the blend face is left
/// when the whole of its section lies further past the plane than the
/// plane slants back along the edge from the vertex to where the tool
/// begins (with a plane at each end: when every point of the face is past
/// one of the two): the rim of a pocket, 10 long along y, whose far end
/// is a ramp with the normal (1, −1, 1) (the wall below the rim facing
/// +x) loses its whole face from a chamfer of 10 on, and from a fillet of
/// 10 / (2 − √2) (the middle of the arc is the nearest the edge). There
/// is no blend face to build then: the size is too large for what is near
/// the edge, and it is refused as the check at the end refuses a blend
/// face that is not there or not in one piece ([`Reason::InPieces`]),
/// which the search for what fits ([`fit`]) answers by building smaller.
/// A face the plane leaves in two pieces is refused alike. Until
/// 2026-11-21 both were said as a bug, "lost track of an entity" (the
/// random designs' seeds 109228 and 117254).
fn trim(
    tool: Tool,
    edge: EdgeId,
    point: Vec3,
    far: Vec3,
    size: f64,
    tolerance: &Tolerance,
) -> Result<Tool, BlendError> {
    let frame = Frame::from_z(point, far).ok_or_else(lost)?;
    let corner = frame.point(-size, -size, 0.0);
    let frame = frame.at(corner).ok_or_else(lost)?;
    let block = primitives::block(&frame, 2.0 * size, 2.0 * size, size)?;
    let options = BooleanOptions {
        merge: true,
        trust_operands: true,
        // A tool, not a result: what it touches is the next step's.
        refuse_zero_thickness: false,
        loosest: None,
    };
    // What it builds that fails its own check is its fault at this size,
    // as the boolean that cuts the tool in is (`combine`).
    let result = boolean_with(&tool.body, &block, BooleanOp::Subtract, tolerance, &options)
        .map_err(|error| match error {
            KernelError::InvalidBody { .. } => BlendError::Invalid {
                edge,
                error: Box::new(error),
            },
            other => BlendError::Kernel(other),
        })?;
    let mut slope = None;
    let mut caps = Vec::new();
    for (index, source) in result.faces.iter().enumerate() {
        if source.operand != Operand::A {
            continue;
        }
        let id = FaceId(index_u32(index));
        if tool.caps.contains(&source.face) {
            caps.push(id);
        }
        if source.face != tool.slope {
            continue;
        }
        if slope.is_some() {
            return Err(refused(edge, Reason::InPieces));
        }
        slope = Some(id);
    }
    Ok(Tool {
        body: result.body,
        slope: slope.ok_or_else(|| refused(edge, Reason::InPieces))?,
        caps,
    })
}

/// A tool and which of its faces is the chamfer face.
struct Tool {
    body: Body,
    slope: FaceId,
    /// The faces at its two ends, when it has ends: what [`join`] takes
    /// out where two tools continue each other.
    caps: Vec<FaceId>,
}

fn line(id: u64, start: [f64; 2], end: [f64; 2]) -> SketchCurve {
    SketchCurve {
        id,
        curve: Curve2::Line { start, end },
    }
}

/// The face of a swept triangle that the curve `1` swept.
fn slope_of(result: crate::extrude::OpResult) -> Result<Tool, BlendError> {
    let slope = result
        .origins
        .faces
        .iter()
        .position(|o| o.role == Role::Side && o.sources == [1])
        .ok_or_else(lost)?;
    let caps = result
        .origins
        .faces
        .iter()
        .enumerate()
        .filter(|(_, o)| matches!(o.role, Role::StartCap | Role::EndCap))
        .map(|(index, _)| FaceId(index_u32(index)))
        .collect();
    Ok(Tool {
        body: result.body,
        slope: FaceId(index_u32(slope)),
        caps,
    })
}

/// A side of a tool's section that lies in a face: a line in a plane, the
/// short arc of the circle in a cylinder.
fn along_trace(
    id: u64,
    trace: &Trace,
    from: [f64; 2],
    to: [f64; 2],
    flat: impl Fn(Vec3) -> [f64; 2],
) -> SketchCurve {
    match trace.circle() {
        None => line(id, from, to),
        Some((centre, _)) => SketchCurve {
            id,
            curve: short_arc(flat(centre), from, to),
        },
    }
}

/// The arc about `center` between two points the short way round,
/// counter-clockwise as a sketch arc runs.
fn short_arc(center: [f64; 2], p1: [f64; 2], p2: [f64; 2]) -> Curve2 {
    let turn =
        (p1[0] - center[0]) * (p2[1] - center[1]) - (p1[1] - center[1]) * (p2[0] - center[0]);
    let (start, end) = if turn > 0.0 { (p1, p2) } else { (p2, p1) };
    Curve2::Arc { center, start, end }
}

/// The curve `1` of a tool's section, from the cut line on the first
/// face to the one on the second: straight for a chamfer, and for a
/// fillet the arc of the ball that touches both faces there. `flat`
/// gives a direction in the coordinates of the section, whose origin is
/// at `rim`.
fn across_curve(
    plan: &Plan,
    rim: [f64; 2],
    p1: [f64; 2],
    p2: [f64; 2],
    flat: impl Fn(Vec3) -> [f64; 2],
) -> Result<SketchCurve, BlendError> {
    if plan.round.is_none() {
        return Ok(line(1, p1, p2));
    }
    let [cx, cy] = flat(ball_of(plan)?);
    let center = [rim[0] + cx, rim[1] + cy];
    Ok(SketchCurve {
        id: 1,
        curve: short_arc(center, p1, p2),
    })
}

/// The centre of a fillet's ball in the plane across the edge, from the
/// edge's point there.
fn ball_of(plan: &Plan) -> Result<Vec3, BlendError> {
    let [b1, b2] = plan.into;
    let [d1, _] = plan.distances;
    Ok(match plan.section.as_ref().and_then(|s| s.centre) {
        Some(centre) => centre,
        None => {
            // The ball's centre lies on the bisector, where the
            // perpendiculars of the two tangent points meet.
            let spread = 1.0 + b1.dot(b2);
            if spread <= 1e-12 {
                return Err(lost());
            }
            (b1 + b2) * (d1 / spread)
        }
    })
}

fn tool(plan: &Plan, tolerance: &Tolerance) -> Result<Tool, BlendError> {
    let [d1, d2] = plan.distances;
    let [b1, b2] = plan.into;
    match plan.path {
        Path::Line {
            start,
            along,
            length,
        } => {
            let origin = start - along * plan.longer[0];
            let frame = Frame::new(origin, along, b1).ok_or_else(lost)?;
            let flat = |v: Vec3| [v.dot(frame.x()), v.dot(frame.y())];
            let curves = match &plan.section {
                None => {
                    let p1 = [d1, 0.0];
                    let p2 = [d2 * b2.dot(frame.x()), d2 * b2.dot(frame.y())];
                    [
                        line(0, [0.0, 0.0], p1),
                        across_curve(plan, [0.0, 0.0], p1, p2, flat)?,
                        line(2, p2, [0.0, 0.0]),
                    ]
                }
                Some(section) => {
                    let [f1, f2] = section.feet;
                    let (p1, p2) = (flat(f1), flat(f2));
                    let [t1, t2] = section.traces;
                    [
                        along_trace(0, &t1, [0.0, 0.0], p1, flat),
                        across_curve(plan, [0.0, 0.0], p1, p2, flat)?,
                        along_trace(2, &t2, p2, [0.0, 0.0], flat),
                    ]
                }
            };
            let profiles = detect_profiles(&curves, tolerance)?;
            let total = length + plan.longer[0] + plan.longer[1];
            let mut made = slope_of(extrude(&profiles, &frame, 0.0, total, tolerance)?)?;
            for (point, far) in plan.trims.into_iter().flatten() {
                let size = 4.0 * (total + plan.largest());
                made = trim(made, plan.edge, point, far, size, tolerance)?;
            }
            Ok(made)
        }
        Path::Circle {
            centre,
            axis,
            radial,
            radius,
            arc,
        } => {
            // The section in the half-plane through the axis: x away
            // from the axis, y along it. For an arc it is drawn where the
            // tool starts and turned from there.
            let (from, turn) = match arc {
                None => (radial, TAU),
                Some((start, sweep)) => {
                    let back = -plan.longer[0];
                    (
                        start * back.pcos() + axis.cross(start) * back.psin(),
                        sweep + plan.longer[0] + plan.longer[1],
                    )
                }
            };
            let frame = Frame::new(centre, from.cross(axis), from).ok_or_else(lost)?;
            let flat = |v: Vec3| [v.dot(radial), v.dot(axis)];
            let rim = [radius, 0.0];
            let [x1, y1] = flat(b1 * d1);
            let [x2, y2] = flat(b2 * d2);
            let p1 = [rim[0] + x1, rim[1] + y1];
            let p2 = [rim[0] + x2, rim[1] + y2];
            // A ball whose torus reaches its own axis: the face is the
            // piece of it the arc between the feet sweeps (`spindle`).
            if let Some(section) = plan.meridian()?
                && section.reaches_axis(tolerance.linear)
            {
                if !section.clear_of_axis(tolerance.linear) {
                    let side = usize::from(p2[0] < p1[0]);
                    return Err(BlendError::Refused {
                        edge: Some(plan.edge),
                        face: plan.faces.get(side).copied(),
                        reason: Reason::LostNeighbour,
                    });
                }
                if arc.is_none() {
                    let about = Frame::new(centre, axis, radial).ok_or_else(lost)?;
                    return spindle::ring_tool(&frame, &about, &section, tolerance);
                }
            }
            // A foot past the axis: the section reaches across it, and
            // there is no tool (`Reason::PastAxis`). On the axis, within
            // the tolerance, it is the ball's piece or a cone's tip.
            if let Some(side) = [p1, p2].iter().position(|p| p[0] < -tolerance.linear) {
                return Err(BlendError::Refused {
                    edge: Some(plan.edge),
                    face: plan.faces.get(side).copied(),
                    reason: Reason::PastAxis,
                });
            }
            let curves = [
                line(0, rim, p1),
                across_curve(plan, rim, p1, p2, flat)?,
                line(2, p2, rim),
            ];
            let profiles = detect_profiles(&curves, tolerance)?;
            slope_of(revolve(
                &profiles,
                &frame,
                [0.0, 0.0],
                [0.0, 1.0],
                0.0,
                turn,
                tolerance,
            )?)
        }
    }
}

/// What a face of the body under construction is made of.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
struct Made {
    kept: BTreeSet<FaceId>,
    blends: BTreeSet<usize>,
    corners: BTreeSet<VertexId>,
    /// The edges (by their index in the request) of whose tools it is a
    /// face that is not a chamfer face.
    scrap: BTreeSet<usize>,
}

/// The body so far and where its entities came from.
#[derive(Clone)]
struct State {
    body: Body,
    faces: Vec<Made>,
    edges: Vec<Option<EdgeId>>,
    vertices: Vec<Option<VertexId>>,
    /// The snap of the booleans that cut the tools in, when this build is
    /// the second try of a blend on a body without loose entities
    /// (`loose_op::run_snapping`); `None` in every other build.
    snap: Option<Snap>,
}

impl State {
    /// Takes the result of a boolean between the body so far (A) and
    /// the tool (B) of the edge with index `plan`, whose faces in `marks`
    /// are to be known as what is given there.
    fn take(&mut self, result: BooleanResult, marks: &BTreeMap<FaceId, Made>, plan: usize) {
        let origin = |source: &FaceSource| match source.operand {
            Operand::A => self
                .faces
                .get(source.face.0 as usize)
                .cloned()
                .unwrap_or_default(),
            Operand::B => marks.get(&source.face).cloned().unwrap_or_else(|| Made {
                scrap: BTreeSet::from([plan]),
                ..Made::default()
            }),
        };
        let mut faces = Vec::with_capacity(result.faces.len());
        for (index, source) in result.faces.iter().enumerate() {
            let mut made = origin(source);
            for other in result.merged.get(index).into_iter().flatten() {
                let more = origin(other);
                made.kept.extend(more.kept);
                made.blends.extend(more.blends);
                made.corners.extend(more.corners);
                made.scrap.extend(more.scrap);
            }
            faces.push(made);
        }
        let edges = result
            .edges
            .iter()
            .map(|source| match source {
                EdgeSource::Kept {
                    operand: Operand::A,
                    edge,
                } => self.edges.get(edge.0 as usize).copied().flatten(),
                _ => None,
            })
            .collect();
        let vertices = result
            .vertices
            .iter()
            .map(|source| match source {
                VertexSource::Kept {
                    operand: Operand::A,
                    vertex,
                } => self.vertices.get(vertex.0 as usize).copied().flatten(),
                _ => None,
            })
            .collect();
        self.body = result.body;
        self.faces = faces;
        self.edges = edges;
        self.vertices = vertices;
    }
}

fn combine(
    state: &mut State,
    tool: &Body,
    add: bool,
    marks: &BTreeMap<FaceId, Made>,
    first: bool,
    (plan, edge): (usize, EdgeId),
    tolerance: &Tolerance,
) -> Result<(), BlendError> {
    let op = if add {
        BooleanOp::Union
    } else {
        BooleanOp::Subtract
    };
    let options = BooleanOptions {
        merge: true,
        // What the kernel itself made has passed the check.
        trust_operands: !first,
        // A step of the blend: regeneration checks the blended body for
        // parts that touch (and names the user's features).
        refuse_zero_thickness: false,
        loosest: None,
    };
    // A tool made from a loose body meets it as far off as two of its
    // gaps (`loose_op::for_tool`); one made from a body without loose
    // entities snaps only in the second try of a blend whose tool was
    // refused at the edge of tolerance (`loose_op::Snap`).
    let result = crate::loose_op::boolean_for_tool(
        &state.body,
        tool,
        op,
        &state.body,
        tolerance,
        &options,
        state.snap,
    )
    .map_err(|error| match error {
        // The body given fails the check (only the first boolean
        // checks it): no size mends that.
        KernelError::InvalidBody { operation, .. }
            if first && operation == crate::boolean::FIRST_OPERAND =>
        {
            BlendError::Kernel(error)
        }
        // What the first boolean built (or the tool it was given)
        // fails the check: the boolean's fault at this size, which
        // the search for what fits takes up (`fit`); a later
        // boolean's is a refusal of the boolean, as it was.
        KernelError::InvalidBody { .. } if first => BlendError::Invalid {
            edge,
            error: Box::new(error),
        },
        other => BlendError::Boolean {
            edge,
            error: Box::new(other),
            smaller_fails: false,
        },
    })?;
    state.take(result, marks, plan);
    Ok(())
}

/// A vertex where three chamfered edges meet and the corner between them.
struct Corner {
    vertex: VertexId,
    /// The indices of the three plans.
    plans: [usize; 3],
    shape: CornerShape,
    add: bool,
}

enum CornerShape {
    /// Flat, through these three points (chamfers).
    Flat([Vec3; 3]),
    /// A piece of the ball about `centre` that touches the three faces,
    /// between the planes through its centre across the three edges,
    /// which leave the vertex along `leaving` (fillets).
    Ball {
        centre: Vec3,
        radius: f64,
        leaving: [Vec3; 3],
    },
}

fn corners(
    body: &Body,
    uses: &[Vec<Use>],
    at: &[Vec<EdgeId>],
    plans: &[Plan],
    tol: f64,
) -> Result<Vec<Corner>, BlendError> {
    let planned = by_edge(plans);
    let mut found = Vec::new();
    for index in 0..body.vertices.len() {
        let vertex = VertexId(index_u32(index));
        let Some(list) = at.get(index) else { continue };
        let Ok([a, b, c]) = <[EdgeId; 3]>::try_from(list.as_slice()) else {
            continue;
        };
        let (Some(&ia), Some(&ib), Some(&ic)) = (planned.get(&a), planned.get(&b), planned.get(&c))
        else {
            continue;
        };
        let (Some(pa), Some(pb), Some(pc)) = (plans.get(ia), plans.get(ib), plans.get(ic)) else {
            continue;
        };
        if !(pa.between_planes() && pb.between_planes() && pc.between_planes())
            || pa.convex != pb.convex
            || pa.convex != pc.convex
        {
            continue;
        }
        let away = leaving(body, uses, at, vertex)?;
        let direction = |edge: EdgeId| away.iter().find(|l| l.edge == edge).map(|l| l.direction);
        let corner = body.vertex(vertex).ok_or_else(lost)?.point;
        // On the face two of the edges share, the two cut lines cross.
        let crossing = |p: &Plan, q: &Plan| -> Option<Vec3> {
            let face = p.faces.into_iter().find(|f| q.faces.contains(f))?;
            let (wp, wq) = (direction(p.edge)?, direction(q.edge)?);
            let sine = wp.cross(wq).length();
            if sine <= 1e-9 {
                return None;
            }
            Some(corner + wp * (q.distance_on(face)? / sine) + wq * (p.distance_on(face)? / sine))
        };
        let (Some(p0), Some(p1), Some(p2)) = (crossing(pa, pb), crossing(pb, pc), crossing(pc, pa))
        else {
            continue;
        };
        // Each crossing has to be a point of the chamfered body: behind
        // the chamfer of the third edge. Where one chamfer is larger than
        // the other two reach together it takes the corner whole, the
        // other two never meet, and there is no corner face.
        let behind = |point: Vec3, third: &Plan| -> bool {
            let Path::Line { start, along, .. } = third.path else {
                return false;
            };
            let [b1, b2] = third.into;
            let [d1, d2] = third.distances;
            let Some(normal) = along.cross(b1 * d1 - b2 * d2).normalized() else {
                return false;
            };
            let on = start + b1 * d1;
            let edge_side = normal.dot(start - on);
            let side = normal.dot(point - on);
            side * edge_side < 0.0 && side.abs() > 8.0 * tol
        };
        if !(behind(p0, pc) && behind(p1, pa) && behind(p2, pb)) {
            continue;
        }
        found.push(Corner {
            vertex,
            plans: [ia, ib, ic],
            shape: CornerShape::Flat([p0, p1, p2]),
            add: !pa.convex,
        });
    }
    Ok(found)
}

/// A block that lies against the plane through the corner's three points,
/// on the side of the vertex, and is as wide as the corner twice over.
fn corner_tool(
    body: &Body,
    corner: &Corner,
    edge: EdgeId,
    tolerance: &Tolerance,
) -> Result<Tool, BlendError> {
    let refuse = || BlendError::Refused {
        edge: None,
        face: None,
        reason: Reason::NoCorner,
    };
    let at = body.vertex(corner.vertex).ok_or_else(lost)?.point;
    let [p0, p1, p2] = match corner.shape {
        CornerShape::Flat(points) => points,
        CornerShape::Ball {
            centre,
            radius,
            leaving,
        } => return ball_tool(at, centre, radius, leaving, edge, tolerance),
    };
    let mut normal = (p1 - p0).cross(p2 - p0).normalized().ok_or_else(refuse)?;
    let mut depth = normal.dot(at - p0);
    if depth < 0.0 {
        normal = -normal;
        depth = -depth;
    }
    let centre = (p0 + p1 + p2) * (1.0 / 3.0);
    let half = 2.0
        * [p0, p1, p2]
            .iter()
            .map(|p| p.distance(centre))
            .fold(0.0, f64::max);
    if !(depth > 0.0 && half > 0.0) {
        return Err(refuse());
    }
    let frame = Frame::new(centre, normal, p1 - p0).ok_or_else(refuse)?;
    let frame = frame
        .at(frame.point(-half, -half, 0.0))
        .ok_or_else(refuse)?;
    let block = primitives::block(&frame, 2.0 * half, 2.0 * half, 2.0 * depth)?;
    // The face of a block at the bottom of its own axes is its first.
    Ok(Tool {
        body: block,
        slope: FaceId(0),
        caps: Vec::new(),
    })
}

/// The vertices where filleted edges meet in a corner that takes a piece
/// of a ball (see the module documentation), and a refusal for every
/// vertex where three or more of them meet in any other way.
///
/// **Why that piece of that ball.** Near a convex corner of three planes
/// the rounded solid is the union of all balls of the radius that lie
/// behind the three faces: their centres fill the corner moved inwards by
/// the radius, whose apex `c` is the radius from all three faces and
/// whose edges are the axes of the three cylinders. A point of space has
/// its nearest centre at `c` exactly when it lies in the cone at `c`
/// spanned by the three outward normals; that cone's faces are the planes
/// through `c` spanned by two normals each, which are the planes across
/// the three edges (an edge is at right angles to the normals of its two
/// faces). So inside that cone the solid is the ball about `c`, and
/// outside it the nearest centre lies on an axis or deeper, where the
/// tools of the edges have already left the cylinders. A concave corner
/// is the same with material and space changed round.
fn ball_corners(
    body: &Body,
    uses: &[Vec<Use>],
    at: &[Vec<EdgeId>],
    plans: &[Plan],
    tol: f64,
) -> Result<Vec<Corner>, BlendError> {
    let planned = by_edge(plans);
    let mut found = Vec::new();
    for index in 0..body.vertices.len() {
        let vertex = VertexId(index_u32(index));
        let Some(list) = at.get(index) else { continue };
        let here: Vec<usize> = list
            .iter()
            .filter_map(|e| planned.get(e).copied())
            .collect();
        let Some(first) = here.first().and_then(|i| plans.get(*i)) else {
            continue;
        };
        if here.len() < 3 {
            continue;
        }
        let three = <[usize; 3]>::try_from(here.as_slice()).ok();
        let (Some([ia, ib, ic]), 3) = (three, list.len()) else {
            return Err(refused(first.edge, Reason::CornerKind));
        };
        let (Some(pa), Some(pb), Some(pc)) = (plans.get(ia), plans.get(ib), plans.get(ic)) else {
            return Err(lost());
        };
        if !(pa.between_planes() && pb.between_planes() && pc.between_planes())
            || pa.convex != pb.convex
            || pa.convex != pc.convex
        {
            return Err(refused(pa.edge, Reason::CornerKind));
        }
        let (Some(ra), Some(rb), Some(rc)) = (pa.round, pb.round, pc.round) else {
            return Err(lost());
        };
        if (ra - rb).abs() > tol || (ra - rc).abs() > tol {
            return Err(refused(pa.edge, Reason::CornerRadii));
        }
        let mut faces: Vec<FaceId> = Vec::new();
        for face in [pa, pb, pc].into_iter().flat_map(|p| p.faces) {
            if !faces.contains(&face) {
                faces.push(face);
            }
        }
        let Ok([fa, fb, fc]) = <[FaceId; 3]>::try_from(faces.as_slice()) else {
            return Err(refused(pa.edge, Reason::CornerKind));
        };
        let corner = body.vertex(vertex).ok_or_else(lost)?.point;
        // The ball's centre is the radius away from the three faces: in
        // the material at a convex corner, out of it at a concave one.
        let (na, nb, nc) = (
            outward(body, fa, corner)?,
            outward(body, fb, corner)?,
            outward(body, fc, corner)?,
        );
        let det = na.dot(nb.cross(nc));
        if det.abs() <= 1e-9 {
            return Err(refused(pa.edge, Reason::CornerKind));
        }
        let side = if pa.convex { -ra } else { ra };
        let offset = (nb.cross(nc) + nc.cross(na) + na.cross(nb)) * (side / det);
        let away = leaving(body, uses, at, vertex)?;
        let direction = |edge: EdgeId| away.iter().find(|l| l.edge == edge).map(|l| l.direction);
        let (Some(wa), Some(wb), Some(wc)) =
            (direction(pa.edge), direction(pb.edge), direction(pc.edge))
        else {
            return Err(lost());
        };
        // The ball has to sit before the vertex along every edge.
        if [wa, wb, wc].iter().any(|w| offset.dot(*w) <= 8.0 * tol) {
            return Err(refused(pa.edge, Reason::CornerKind));
        }
        found.push(Corner {
            vertex,
            plans: [ia, ib, ic],
            shape: CornerShape::Ball {
                centre: corner + offset,
                radius: ra,
                leaving: [wa, wb, wc],
            },
            add: !pa.convex,
        });
    }
    Ok(found)
}

/// The tool of a ball corner: the cell that the three planes through the
/// ball's centre across the three edges cut out on the vertex's side (as
/// far as the vertex and a little further), less the ball. Its one curved
/// face is the corner face.
fn ball_tool(
    vertex: Vec3,
    centre: Vec3,
    radius: f64,
    leaving: [Vec3; 3],
    edge: EdgeId,
    tolerance: &Tolerance,
) -> Result<Tool, BlendError> {
    let refuse = || BlendError::Refused {
        edge: Some(edge),
        face: None,
        reason: Reason::NoCorner,
    };
    let refused_by = |error: KernelError| BlendError::Boolean {
        edge,
        error: Box::new(error),
        smaller_fails: false,
    };
    let reach = 1.25 * vertex.distance(centre);
    if !(reach.is_finite() && reach > 0.0) {
        return Err(refuse());
    }
    let [wa, wb, wc] = leaving;
    // Three blocks, each with a face in one of the planes. They differ
    // in size, so that no two of their other faces fall together.
    // Steps of the tool, not results: whether the blended body's parts
    // touch is checked on it.
    let tool_step = BooleanOptions {
        refuse_zero_thickness: false,
        ..BooleanOptions::default()
    };
    let mut cell: Option<Body> = None;
    for (w, hint, grow) in [(wa, wb, 1.0), (wb, wc, 1.125), (wc, wa, 1.25)] {
        let frame = Frame::new(centre, -w, hint).ok_or_else(refuse)?;
        let half = 2.0 * grow * reach;
        let frame = frame
            .at(frame.point(-half, -half, 0.0))
            .ok_or_else(refuse)?;
        let block = primitives::block(&frame, 2.0 * half, 2.0 * half, grow * reach)?;
        cell = Some(match cell {
            None => block,
            Some(so_far) => {
                boolean_with(&so_far, &block, BooleanOp::Intersect, tolerance, &tool_step)
                    .map_err(refused_by)?
                    .body
            }
        });
    }
    let cell = cell.ok_or_else(refuse)?;
    let ball = primitives::sphere(&Frame::WORLD.at(centre).ok_or_else(refuse)?, radius)?;
    let cut = boolean_with(&cell, &ball, BooleanOp::Subtract, tolerance, &tool_step)
        .map_err(refused_by)?;
    let round: Vec<usize> = cut
        .faces
        .iter()
        .enumerate()
        .filter(|(_, source)| source.operand == Operand::B)
        .map(|(index, _)| index)
        .collect();
    let [slope] = round.as_slice() else {
        return Err(refuse());
    };
    Ok(Tool {
        body: cut.body,
        slope: FaceId(index_u32(*slope)),
        caps: Vec::new(),
    })
}

/// Places along an edge at which a seam is measured, as fractions of its
/// range: away from the ends, where other faces meet it.
const SEAM_SAMPLES: [f64; 5] = [0.1, 0.3, 0.5, 0.7, 0.9];

/// A fillet face has to run into both neighbours of its edge, and into
/// the ball of a corner, without a crease: at points along every edge it
/// shares with one of them the two normals agree within the angular
/// tolerance (and never closer than rounding allows to tell).
fn smooth_seams(
    state: &State,
    now: &[Vec<Use>],
    plans: &[Plan],
    tolerance: &Tolerance,
) -> Result<(), BlendError> {
    let limit = tolerance.angular.max(SEAM_ROUNDING);
    for (index, users) in now.iter().enumerate() {
        let [a, b] = users.as_slice() else { continue };
        for (fillet, other) in [(a.face, b.face), (b.face, a.face)] {
            let (Some(made), Some(beside)) = (
                state.faces.get(fillet.0 as usize),
                state.faces.get(other.0 as usize),
            ) else {
                continue;
            };
            let own: Vec<&Plan> = made
                .blends
                .iter()
                .filter_map(|i| plans.get(*i))
                .filter(|p| p.round.is_some())
                .collect();
            let Some(plan) = own.first() else { continue };
            let neighbour = beside
                .kept
                .iter()
                .copied()
                .find(|f| own.iter().any(|p| p.faces.contains(f)));
            if neighbour.is_none() && beside.corners.is_empty() {
                continue;
            }
            let Some(data) = state.body.edge(EdgeId(index_u32(index))) else {
                continue;
            };
            for s in SEAM_SAMPLES {
                let point = data
                    .curve
                    .eval(data.range.0 + s * (data.range.1 - data.range.0));
                let one = outward(&state.body, fillet, point)?;
                let two = outward(&state.body, other, point)?;
                let sine = one.cross(two).length();
                if !(sine <= limit && one.dot(two) > 0.0) {
                    return Err(BlendError::Refused {
                        edge: Some(plan.edge),
                        face: neighbour,
                        reason: Reason::NotTangent,
                    });
                }
            }
        }
    }
    Ok(())
}

/// What rounding leaves of the angle between two normals that are the
/// same: a seam is not held to less.
const SEAM_ROUNDING: f64 = 1e-9;

/// Whether `edge` of `body` turns the other way from an edge that is
/// `convex` (or concave) somewhere along it: concave at one of the points
/// [`SEAM_SAMPLES`] where that one is convex, convex where it is concave,
/// as [`across`] tells them; smooth turns neither way, and a point where
/// a face has no normal (a cone's tip) tells nothing.
///
/// A chamfer face meets each face it was measured along in an edge that
/// turns as the edge the chamfer replaces did: the chamfer cuts a convex
/// corner off and fills a concave one, so its line across the edge leaves
/// each face into the material at a convex edge and out of it at a
/// concave one. One that turns back passes through the face beside it (a
/// chamfer next to a pipe whose line across the edge runs through the
/// pipe), and what is built is not the chamfer: it takes material from
/// the pipe while it fills the corner. This holds what the tools build to
/// it; where the faces across the edge are lines and circles,
/// `section::touching` works out the size at which it starts. A turn back
/// whose lens (`lens`, from the sine of the turn) is no deeper than
/// `limit` is within the tolerance of none, and passes.
fn turns_back(
    body: &Body,
    uses: &[Vec<Use>],
    edge: EdgeId,
    convex: bool,
    lens: &dyn Fn(f64) -> f64,
    limit: f64,
) -> bool {
    let Some(data) = body.edge(edge) else {
        return false;
    };
    let back = if convex { Turn::Concave } else { Turn::Convex };
    SEAM_SAMPLES.iter().any(|s| {
        let t = data.range.0 + s * (data.range.1 - data.range.0);
        // A NaN lens is deep.
        let deep = |a: &Across| {
            let depth = lens(a.sine.abs());
            depth > limit || depth.is_nan()
        };
        matches!(across_at(body, uses, edge, t), Ok(Some(a)) if a.turn == back && deep(&a))
    })
}

/// Every edge between a chamfer face and a face its edge was measured
/// along turns as that edge did ([`turns_back`]), or back by a lens no
/// deeper than the tolerance `tol` (as `section::enters` holds the plan);
/// else the size is too large for that face (`Reason::Through`).
fn chamfers_turn(
    state: &State,
    now: &[Vec<Use>],
    plans: &[Plan],
    tol: f64,
) -> Result<(), BlendError> {
    for (index, users) in now.iter().enumerate() {
        let [a, b] = users.as_slice() else { continue };
        for (cut, other) in [(a.face, b.face), (b.face, a.face)] {
            let (Some(made), Some(beside)) = (
                state.faces.get(cut.0 as usize),
                state.faces.get(other.0 as usize),
            ) else {
                continue;
            };
            let found = made
                .blends
                .iter()
                .filter_map(|i| plans.get(*i))
                .filter(|p| p.round.is_none())
                .find_map(|p| {
                    let face = beside.kept.iter().find(|f| p.faces.contains(f))?;
                    Some((p, *face))
                });
            let Some((plan, neighbour)) = found else {
                continue;
            };
            // The neighbour's trace across the edge (a line where the
            // plan has no section: planes, and every face along a circle)
            // and the length of the chamfer's line.
            let side = usize::from(plan.faces[1] == neighbour);
            let (trace, chord) = match &plan.section {
                Some(made) => (
                    made.traces.get(side).copied(),
                    (made.feet[0] - made.feet[1]).length(),
                ),
                None => (
                    None,
                    (plan.into[0] * plan.distances[0] - plan.into[1] * plan.distances[1]).length(),
                ),
            };
            let line = section::Trace::Line { into: plan.into[0] };
            let trace = trace.unwrap_or(line);
            let lens = |wrong: f64| section::lens(&trace, chord, wrong);
            let edge = EdgeId(index_u32(index));
            if turns_back(&state.body, now, edge, plan.convex, &lens, tol) {
                return Err(BlendError::Refused {
                    edge: Some(plan.edge),
                    face: Some(neighbour),
                    reason: Reason::Through,
                });
            }
        }
    }
    Ok(())
}

/// The faces of the body given (whose edge uses are `uses`) across the
/// edges of `face`.
fn around(uses: &[Vec<Use>], face: FaceId) -> BTreeSet<FaceId> {
    uses.iter()
        .filter(|users| users.iter().any(|u| u.face == face))
        .flat_map(|users| users.iter().map(|u| u.face))
        .filter(|f| *f != face)
        .collect()
}

/// Two surfaces that cross square through the border along which the
/// blend of `plan` leaves the face on `side`: the line or circle its foot
/// there ([`Plan::feet`]) is carried along by the motion that carries the
/// edge into itself (a translation along a line, a turn about the axis of
/// a circle). Two planes through the line, square to each other; the
/// plane square to the axis through the circle, and the cylinder about
/// the axis through it. A point within `t` of both lies within `t √2` of
/// the border. `None` where the circle is within `tol` of a point on the
/// axis ([`Plan::border_on_axis`]) or a frame cannot be had.
fn border_surfaces(plan: &Plan, side: usize, tol: f64) -> Option<[Surface; 2]> {
    let foot = plan.feet().get(side).copied()?;
    match &plan.path {
        Path::Line { start, along, .. } => {
            let along = along.normalized()?;
            let across = (foot - along * foot.dot(along)).normalized()?;
            let at = *start + foot;
            Some([
                Surface::Plane(Plane::new(Frame::from_z(at, across)?)),
                Surface::Plane(Plane::new(Frame::from_z(at, along.cross(across))?)),
            ])
        }
        Path::Circle {
            centre,
            axis,
            radial,
            radius,
            ..
        } => {
            let axis = axis.normalized()?;
            let ring = radius + foot.dot(*radial);
            if ring.is_nan() || ring <= tol {
                return None;
            }
            let frame = Frame::from_z(*centre + axis * foot.dot(axis), axis)?;
            Some([
                Surface::Plane(Plane::new(frame)),
                Surface::Cylinder(Cylinder::new(frame, ring).ok()?),
            ])
        }
    }
}

/// Whether the faces `a` and `b` of `body` (whose edge uses are `now`)
/// share at least one edge, and every edge they share lies within `tol`
/// of both `surfaces`, proven (`geom::certify::curve_on_surface`, not
/// sampled).
fn shared_on(
    body: &Body,
    now: &[Vec<Use>],
    [a, b]: [FaceId; 2],
    surfaces: &[Surface; 2],
    tol: f64,
) -> bool {
    let within = Within {
        target: tol,
        most: rolling::PROOF_PIECES,
    };
    let mut any = false;
    for (index, users) in now.iter().enumerate() {
        let has = |face: FaceId| users.iter().any(|u| u.face == face);
        if !(has(a) && has(b)) {
            continue;
        }
        let Some(edge) = body.edge(EdgeId(index_u32(index))) else {
            return false;
        };
        let curve = CurveBound::new(&edge.curve);
        let on = |surface: &Surface| {
            curve_on_surface(&curve, edge.range, surface, None, &[], within).is_ok()
        };
        if !surfaces.iter().all(on) {
            return false;
        }
        any = true;
    }
    any
}

/// The border along which the blend of `plan` leaves the face on `side`,
/// over the extent of its edge: the line through its foot there along
/// the edge, or the circle its foot turns along about the axis, as a
/// curve and the range of its parameter. `None` where the circle is
/// within `tol` of a point on the axis or a frame cannot be had.
fn border_curve(plan: &Plan, side: usize, tol: f64) -> Option<(Curve3, (f64, f64))> {
    let foot = plan.feet().get(side).copied()?;
    match &plan.path {
        Path::Line {
            start,
            along,
            length,
        } => {
            let line = Line::new(*start + foot, *along).ok()?;
            Some((Curve3::Line(line), (0.0, *length)))
        }
        Path::Circle {
            centre,
            axis,
            radial,
            radius,
            arc,
        } => {
            let axis = axis.normalized()?;
            let ring = radius + foot.dot(*radial);
            if ring.is_nan() || ring <= tol {
                return None;
            }
            let (from, sweep) = arc.unwrap_or((*radial, TAU));
            let frame = Frame::new(*centre + axis * foot.dot(axis), axis, from)?;
            let circle = Circle::new(frame, ring).ok()?;
            Some((Curve3::Circle(circle), (0.0, sweep)))
        }
    }
}

/// Whether the blends of `plan` and `with` leave one face along one
/// border, the first on its `side`, the second on its `with_side`: the
/// first's border ([`border_curve`]) proven within `tol` of the two
/// surfaces that cross through the second's ([`border_surfaces`]).
fn one_border(plan: &Plan, side: usize, with: &Plan, with_side: usize, tol: f64) -> bool {
    let (Some((curve, range)), Some(surfaces)) = (
        border_curve(plan, side, tol),
        border_surfaces(with, with_side, tol),
    ) else {
        return false;
    };
    let within = Within {
        target: tol,
        most: rolling::PROOF_PIECES,
    };
    let bound = CurveBound::new(&curve);
    surfaces
        .iter()
        .all(|surface| curve_on_surface(&bound, range, surface, None, &[], within).is_ok())
}

/// Whether `other`, a face of the result that the face `own` borders,
/// is met there by another blend `own` is made of (`owners`, fillet faces
/// on one surface the boolean made one face): a face of that blend's
/// edge, kept, and every edge `own` and `other` share proven to lie on
/// the border along which that blend leaves it ([`border_surfaces`],
/// [`shared_on`]). The part of `own` there is the other blend's, and
/// what it meets is its own business, held to its own plan.
fn partner_border(
    plans: &[Plan],
    index: usize,
    owners: &BTreeSet<usize>,
    state: &State,
    now: &[Vec<Use>],
    [own, other]: [usize; 2],
    tol: f64,
) -> bool {
    let Some(made) = state.faces.get(other) else {
        return false;
    };
    owners.iter().filter(|i| **i != index).any(|i| {
        plans.get(*i).is_some_and(|with| {
            (0..2).any(|side| {
                with.faces
                    .get(side)
                    .is_some_and(|face| made.kept.contains(face))
                    && border_surfaces(with, side, tol).is_some_and(|surfaces| {
                        shared_on(
                            &state.body,
                            now,
                            [FaceId(index_u32(own)), FaceId(index_u32(other))],
                            &surfaces,
                            tol,
                        )
                    })
            })
        })
    })
}

/// Whether the face on `side` of `plan` (the `index`th of `plans`) is used
/// up exactly between its blend and another blend of that face that is
/// one face with it (`owners`, the blends the face `own` of the result is
/// made of: fillet faces on one surface the boolean made one): the two
/// leave the face along one border ([`one_border`]), so that nothing of
/// the face lies between them, and no edge either.
fn used_within(
    plans: &[Plan],
    index: usize,
    side: usize,
    owners: &BTreeSet<usize>,
    tol: f64,
) -> bool {
    let Some(plan) = plans.get(index) else {
        return false;
    };
    let Some(face) = plan.faces.get(side) else {
        return false;
    };
    owners.iter().filter(|i| **i != index).any(|i| {
        plans.get(*i).is_some_and(|with| {
            with.faces
                .iter()
                .position(|f| f == face)
                .is_some_and(|with_side| one_border(plan, side, with, with_side, tol))
        })
    })
}

/// The side of `plan` (the `index`th of `plans`) whose face the blend
/// used up exactly where its face `own` meets `other` (faces of the body
/// `state` holds, whose edge uses are `now`), which is neither a face of
/// its edge nor one at its ends: `other` takes the place of the face on
/// that side there. It is a face that lay across an edge of that face in
/// the body given (whose edge uses are `uses`), kept whole or in part, or
/// the blend of another edge of that face; and every edge `own` and
/// `other` share is proven to lie on the border along which the blend
/// leaves that face ([`border_surfaces`]): the blend's border came to lie
/// on the face's other edges, or on the border of another blend of it,
/// and the face (or a stretch of it) is no more. `None` where neither
/// side is so: `other` is reached, the blend is too large for it
/// (`docs/design/blends.md` › *Faces the tools use up exactly*).
fn used_through(
    uses: &[Vec<Use>],
    plans: &[Plan],
    index: usize,
    state: &State,
    now: &[Vec<Use>],
    pair: [usize; 2],
    tol: f64,
) -> Option<usize> {
    (0..2).find(|side| used_through_side(uses, plans, index, state, now, pair, *side, tol))
}

/// [`used_through`] for the side `side` alone.
#[allow(clippy::too_many_arguments)]
fn used_through_side(
    uses: &[Vec<Use>],
    plans: &[Plan],
    index: usize,
    state: &State,
    now: &[Vec<Use>],
    [own, other]: [usize; 2],
    side: usize,
    tol: f64,
) -> bool {
    let (Some(plan), Some(made)) = (plans.get(index), state.faces.get(other)) else {
        return false;
    };
    let Some(face) = plan.faces.get(side) else {
        return false;
    };
    let stands = if made.kept.is_empty() {
        made.blends
            .iter()
            .any(|i| *i != index && plans.get(*i).is_some_and(|p| p.faces.contains(face)))
    } else {
        let near = around(uses, *face);
        made.kept.iter().any(|f| near.contains(f))
    };
    stands
        && border_surfaces(plan, side, tol).is_some_and(|surfaces| {
            shared_on(
                &state.body,
                now,
                [FaceId(index_u32(own)), FaceId(index_u32(other))],
                &surfaces,
                tol,
            )
        })
}

/// Whether the border of `plan` on face `side`, drawn into a point of the
/// circle's axis ([`Plan::border_on_axis`]), is drawn into a point of that
/// face in `body`, the body given: within it or within the tolerance of
/// its boundary. Only there can a face gone from the result have been
/// used up into that point; elsewhere the size only happens to be the
/// rim's radius (a rod cut short of its axis, whose top is a segment that
/// does not reach it, rounded with its radius: the top goes without the
/// blend ever meeting it). Not so where the face cannot be asked.
fn axis_point_on_face(body: &Body, plan: &Plan, side: usize, tolerance: &Tolerance) -> bool {
    let (Some(point), Some(face)) = (plan.axis_point(side), plan.faces.get(side)) else {
        return false;
    };
    let Ok(probe) = Probe::new(body, tolerance) else {
        return false;
    };
    matches!(
        probe.on_face(face.0 as usize, point),
        Ok(OnFace::In | OnFace::Boundary)
    )
}

/// What [`finish`] reads the result by: the body's edge uses, the faces
/// across the edges of each face, and the faces each blend is made of.
struct Read<'a> {
    body: &'a Body,
    tolerance: &'a Tolerance,
    uses: &'a [Vec<Use>],
    plans: &'a [Plan],
    state: &'a State,
    now: &'a [Vec<Use>],
    beside: &'a [BTreeSet<usize>],
    of_plan: &'a [Vec<usize>],
    tol: f64,
}

impl Read<'_> {
    /// Whether the blend of the `index`th plan is proven to have used up
    /// its face on `side` exactly, on its own: its border drawn into a
    /// point on the axis, one with another blend of the face that is one
    /// face with it ([`used_within`]), or its face meets what lay beyond
    /// the face along its border ([`used_through_side`]), a face of the
    /// result other than `but` (the face of the blend that asks, so that
    /// no proof rests on itself).
    fn used_up(&self, index: usize, side: usize, but: usize) -> bool {
        let Some(plan) = self.plans.get(index) else {
            return false;
        };
        let Some([own]) = self.of_plan.get(index).map(Vec::as_slice) else {
            return false;
        };
        let owners = self
            .state
            .faces
            .get(*own)
            .map(|made| made.blends.clone())
            .unwrap_or_default();
        (plan.border_on_axis(side, self.tol)
            && axis_point_on_face(self.body, plan, side, self.tolerance))
            || used_within(self.plans, index, side, &owners, self.tol)
            || self.beside.get(*own).into_iter().flatten().any(|other| {
                *other != but
                    && used_through_side(
                        self.uses,
                        self.plans,
                        index,
                        self.state,
                        self.now,
                        [*own, *other],
                        side,
                        self.tol,
                    )
            })
    }

    /// Whether the face on `side` of the `index`th plan, gone from the
    /// result, was used up exactly by the blend of another edge of it
    /// whose face the blend's face `own` borders ([`Read::used_up`]): the
    /// blend ends in that one where the face was.
    fn used_beside(&self, index: usize, side: usize, own: usize) -> bool {
        let Some(face) = self.plans.get(index).and_then(|plan| plan.faces.get(side)) else {
            return false;
        };
        self.beside.get(own).into_iter().flatten().any(|other| {
            self.state.faces.get(*other).is_some_and(|made| {
                made.kept.is_empty()
                    && made.blends.iter().any(|j| {
                        *j != index
                            && self.plans.get(*j).is_some_and(|with| {
                                with.faces
                                    .iter()
                                    .position(|f| f == face)
                                    .is_some_and(|with_side| self.used_up(*j, with_side, own))
                            })
                    })
            })
        })
    }
}

/// Holds the result against what a blend is (see the module
/// documentation) and turns it into what is reported.
fn finish(
    body: &Body,
    at: &[Vec<EdgeId>],
    uses: &[Vec<Use>],
    plans: &[Plan],
    mut state: State,
    tolerance: &Tolerance,
) -> Result<Blended, BlendError> {
    let mut faces = Vec::with_capacity(state.faces.len());
    let mut of_plan: Vec<Vec<usize>> = vec![Vec::new(); plans.len()];
    for (index, made) in state.faces.iter().enumerate() {
        let first = made
            .blends
            .iter()
            .chain(&made.scrap)
            .next()
            .and_then(|i| plans.get(*i))
            .map(|p| p.edge);
        let lone = |reason| BlendError::Refused {
            edge: first,
            face: None,
            reason,
        };
        let kinds = usize::from(!made.kept.is_empty())
            + usize::from(!made.blends.is_empty())
            + usize::from(!made.corners.is_empty());
        if kinds == 0 {
            return Err(lone(Reason::EndsBadly));
        }
        if kinds > 1 {
            return Err(lone(Reason::InAFace));
        }
        if !made.kept.is_empty() {
            faces.push(Face::Kept(made.kept.iter().copied().collect()));
        } else if let Some(vertex) = made.corners.iter().next() {
            faces.push(Face::Corner(*vertex));
        } else {
            for &plan in &made.blends {
                if let Some(list) = of_plan.get_mut(plan) {
                    list.push(index);
                }
            }
            faces.push(Face::Blend(made.blends.iter().copied().collect()));
        }
    }
    let now = edge_uses(&state.body);
    // The faces across the edges of each face.
    let mut beside: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); state.body.faces.len()];
    for users in &now {
        for a in users {
            for b in users {
                if a.face != b.face
                    && let Some(set) = beside.get_mut(a.face.0 as usize)
                {
                    set.insert(b.face.0 as usize);
                }
            }
        }
    }
    let read = Read {
        body,
        tolerance,
        uses,
        plans,
        state: &state,
        now: &now,
        beside: &beside,
        of_plan: &of_plan,
        tol: tolerance.linear,
    };
    for (index, plan) in plans.iter().enumerate() {
        let Some([own]) = of_plan.get(index).map(Vec::as_slice) else {
            return Err(refused(plan.edge, Reason::InPieces));
        };
        let ends: Vec<VertexId> = plan.ends.into_iter().flatten().collect();
        let mut allowed: BTreeSet<FaceId> = plan.faces.into_iter().collect();
        for vertex in &ends {
            allowed.extend(faces_at(at, uses, *vertex));
        }
        // The blends the face is made of: this one, and those whose faces
        // lie on one surface with it and that the boolean made one face
        // with it.
        let owners = state
            .faces
            .get(*own)
            .map(|made| made.blends.clone())
            .unwrap_or_default();
        let mut met = [false, false];
        // Per side, whether the blend meets, in place of the face there,
        // a face it used up exactly gave way to (`used_through`).
        let mut through = [false, false];
        for &other in beside.get(*own).into_iter().flatten() {
            let Some(made) = state.faces.get(other) else {
                continue;
            };
            let fine = if !made.kept.is_empty() {
                for (flag, face) in met.iter_mut().zip(plan.faces) {
                    *flag |= made.kept.contains(&face);
                }
                made.kept.iter().any(|f| allowed.contains(f))
            } else if !made.corners.is_empty() {
                made.corners.iter().any(|v| ends.contains(v))
            } else {
                // Another chamfer: of an edge that ends where this one
                // does.
                made.blends.iter().any(|i| {
                    plans.get(*i).is_some_and(|p| {
                        p.ends
                            .into_iter()
                            .flatten()
                            .any(|vertex| ends.contains(&vertex))
                    })
                })
            };
            if fine {
                continue;
            }
            // A face of another blend the face is made of, met along that
            // blend's own border with it (`partner_border`).
            if partner_border(
                plans,
                index,
                &owners,
                &state,
                &now,
                [*own, other],
                tolerance.linear,
            ) {
                continue;
            }
            // Where the blend used up a face of its edge exactly (or a
            // stretch of it), it meets what lay beyond that face along
            // the face's own boundary (since 2026-12-13).
            let Some(side) = used_through(
                uses,
                plans,
                index,
                &state,
                &now,
                [*own, other],
                tolerance.linear,
            ) else {
                return Err(BlendError::Refused {
                    edge: Some(plan.edge),
                    face: made.kept.iter().next().copied(),
                    reason: Reason::Reaches,
                });
            };
            if let Some(flag) = through.get_mut(side) {
                *flag = true;
            }
        }
        for (side, flag) in met.iter_mut().enumerate() {
            let still = plan
                .faces
                .get(side)
                .is_some_and(|face| state.faces.iter().any(|m| m.kept.contains(face)));
            // A face of the edge the blend used up exactly, whole: no
            // piece of it is left, and in its place the blend meets the
            // faces that lay across its other edges, or another blend of
            // it, on its surface (`used_through`).
            *flag |= !still && through.get(side).copied().unwrap_or(false);
            // A face of the edge used up exactly between the blend and
            // another blend of it that is one face with this one: the two
            // leave it along one border, inside the face they make
            // (`used_within`).
            *flag |= !still && used_within(plans, index, side, &owners, tolerance.linear);
            // A face of the edge used up exactly by the blend of another
            // edge of it, which this blend ends in where the face was
            // (two blends at a corner, the one using up a face of both):
            // that blend's own proof of it (`Read::used_beside`).
            *flag |= !still && read.used_beside(index, side, *own);
            // A border drawn into a point on the axis meets its face there
            // only, at a vertex, where the face is there still; where it
            // is not, the blend used it up exactly into that point (a
            // rim's chamfer whose distance across the disc inside it is
            // the rim's radius: the disc goes, the cone ends in its
            // apex), when that point lies on the face in the body given
            // (`axis_point_on_face`; until the review of 2026-12-14 not
            // asked, and a rod cut short of its axis, its top a segment,
            // was rounded with its radius though the ball never met the
            // top).
            *flag |= plan.border_on_axis(side, tolerance.linear)
                && (still || axis_point_on_face(body, plan, side, tolerance));
        }
        if met != [true, true] {
            let missing = if met[0] { plan.faces[1] } else { plan.faces[0] };
            return Err(BlendError::Refused {
                edge: Some(plan.edge),
                face: Some(missing),
                reason: Reason::LostNeighbour,
            });
        }
    }
    chamfers_turn(&state, &now, plans, tolerance.linear)?;
    smooth_seams(&state, &now, plans, tolerance)?;
    for (index, plan) in plans.iter().enumerate() {
        reframe(&mut state.body, &of_plan, index, plan, tolerance.linear);
    }
    Ok(Blended {
        body: state.body,
        faces,
        edges: state.edges,
        vertices: state.vertices,
    })
}

/// Gives the flat chamfer face of a straight edge a frame that says
/// something: z out of the body, x along the edge in the direction of the
/// cross product of the directions into the first and the second face,
/// and the origin where the cut line on the first face starts in that
/// direction. (What the boolean left is the frame of the tool's face,
/// whose origin lies wherever the tool began.) The plane is the same
/// plane.
fn reframe(body: &mut Body, of_plan: &[Vec<usize>], index: usize, plan: &Plan, tol: f64) {
    let Path::Line {
        start,
        along,
        length,
    } = plan.path
    else {
        return;
    };
    let Some([own]) = of_plan.get(index).map(Vec::as_slice) else {
        return;
    };
    // A face merged from several chamfers keeps the frame of the first.
    if of_plan
        .iter()
        .take(index)
        .any(|earlier| earlier.contains(own))
    {
        return;
    }
    let Some(face) = body.faces.get_mut(*own) else {
        return;
    };
    let Surface::Plane(plane) = &face.surface else {
        return;
    };
    let normal = plane.frame().z();
    let built = plane.frame().origin();
    let outward = if face.reversed { -normal } else { normal };
    let [b1, b2] = plan.into;
    let forward = b1.cross(b2).dot(along) >= 0.0;
    let (x, from) = if forward {
        (along, start)
    } else {
        (-along, start + along * length)
    };
    let [f1, _] = plan.feet();
    // The plan's foot on the first face lies in the plane, unless the
    // construction in place carried the cut line across a smooth edge of
    // that face onto the face beyond (`carried`): its foot is then on that
    // face, where the plane's own origin (the construction's foot) lies,
    // moved along the edge into the plane across it at `from`. Either way
    // the plane stays the plane that was built.
    let mut origin = from + f1;
    let off = (origin - built).dot(normal).abs();
    if off.is_nan() || off > tol {
        origin = built + along * (from - built).dot(along);
    }
    if let Some(frame) = Frame::new(origin, outward, x) {
        face.surface = Surface::Plane(craft3d_geom::Plane::new(frame));
        face.reversed = false;
    }
}

/// Blends `edges` of the solid `body`: see the module documentation for
/// the method, for what the corner is where blends meet, and for what is
/// refused. The result has passed `craft3d_topo::check` with `tolerance`.
///
/// With `snap` (the second try of a blend on a body without loose
/// entities whose first try was refused because a boolean that cuts a
/// tool in was refused at the edge of tolerance,
/// `loose_op::run_snapping`), those booleans snap ([`Snap`]): the result
/// has then passed the check with the tolerances its entities carry. A
/// refusal of that try is the build's own, without the search for what
/// fits ([`fit`]): the first try's refusal is the one that is said.
pub(crate) fn blend(
    body: &Body,
    edges: &[Request],
    tolerance: &Tolerance,
    snap: Option<Snap>,
) -> Result<Blended, BlendError> {
    blend_inner(body, edges, tolerance, false, true, snap)
}

/// Blends the edges no closed form covers (`free`, with every edge that
/// shares a vertex with one of them, so a chain that runs on from a
/// freeform edge into a line or an arc is one chain) in place first, and
/// then the others (`closed`, renamed to the numbers their edges and
/// faces have after that, see [`renamed`]) by the tools; the sources of
/// the second result, and the entities a refusal names, are carried back
/// to `body`.
fn mixed(
    body: &Body,
    edges: &[Request],
    mut free: Vec<usize>,
    tolerance: &Tolerance,
    snap: Option<Snap>,
) -> Result<Blended, BlendError> {
    let mut closed: Vec<usize> = (0..edges.len()).filter(|i| !free.contains(i)).collect();
    // Edges that touch a freeform one go with it.
    for _ in 0..=edges.len() {
        let touched: BTreeSet<VertexId> = free
            .iter()
            .filter_map(|i| body.edge(edges.get(*i)?.edge))
            .flat_map(|e| [e.start, e.end])
            .collect();
        let (joins, stays): (Vec<usize>, Vec<usize>) = closed.iter().partition(|i| {
            edges
                .get(**i)
                .and_then(|r| body.edge(r.edge))
                .is_some_and(|e| touched.contains(&e.start) || touched.contains(&e.end))
        });
        if joins.is_empty() {
            break;
        }
        free.extend(joins);
        free.sort_unstable();
        closed = stays;
    }
    let pick = |list: &[usize]| -> Vec<Request> {
        list.iter().filter_map(|i| edges.get(*i).copied()).collect()
    };
    let rolled = rolling::blend(body, &pick(&free), tolerance)?;
    if closed.is_empty() {
        // `free` is every request, in order.
        return Ok(rolled);
    }
    let picked = pick(&closed);
    let second = blend_inner(
        &rolled.body,
        &renamed(&rolled, &picked)?,
        tolerance,
        true,
        true,
        snap,
    )
    .map_err(|error| named_before(&rolled, body, &picked, error))?;
    Ok(carry_back(rolled, second, &free, &closed))
}

/// `requests` of the body a blend in place started from, with the
/// numbers their edges and first faces have in the body it left
/// (`rolled`): what it takes whole goes, and the edges and faces after it
/// are numbered anew (`rolling::compact`). A requested edge or face it
/// took whole is refused, naming it: the blend that took it is not built
/// together with its own.
fn renamed(rolled: &Blended, requests: &[Request]) -> Result<Vec<Request>, BlendError> {
    let id = |i: usize| u32::try_from(i).unwrap_or(u32::MAX);
    let mut edge_now = BTreeMap::new();
    for (now, was) in rolled.edges.iter().enumerate() {
        if let Some(was) = was {
            edge_now.insert(*was, EdgeId(id(now)));
        }
    }
    let mut face_now = BTreeMap::new();
    for (now, made) in rolled.faces.iter().enumerate() {
        if let Face::Kept(list) = made {
            for was in list {
                face_now.insert(*was, FaceId(id(now)));
            }
        }
    }
    requests
        .iter()
        .map(|request| {
            let edge = *edge_now
                .get(&request.edge)
                .ok_or_else(|| refused(request.edge, Reason::TakenWhole))?;
            let first = match request.first {
                None => None,
                Some(face) => Some(*face_now.get(&face).ok_or(BlendError::Refused {
                    edge: Some(request.edge),
                    face: Some(face),
                    reason: Reason::TakenWhole,
                })?),
            };
            Ok(Request {
                edge,
                first,
                ..*request
            })
        })
        .collect()
}

/// `error`, met on the body a blend in place left (`rolled`) while
/// building `requests` (numbered as in `before`, the body that blend
/// started from), naming the edges and faces of `before`. An edge or a
/// face the blend made has no name there and is never named by its
/// number in `rolled`, which in `before` is another entity: a refusal
/// leaves it out; a size too large for a face the blend made names the
/// request's own face instead (its first face, else the first face of
/// its edge); a boolean that failed at an edge with no name says only
/// what the boolean said. A kernel error (an invalid body's defects)
/// keeps the numbers of `rolled`.
fn named_before(
    rolled: &Blended,
    before: &Body,
    requests: &[Request],
    error: BlendError,
) -> BlendError {
    let edge_was = |e: EdgeId| rolled.edges.get(e.0 as usize).copied().flatten();
    let face_was = |f: FaceId| match rolled.faces.get(f.0 as usize) {
        Some(Face::Kept(list)) => list.first().copied(),
        _ => None,
    };
    match error {
        BlendError::Kernel(_) => error,
        BlendError::Unsearched(inner) => {
            BlendError::Unsearched(Box::new(named_before(rolled, before, requests, *inner)))
        }
        BlendError::TooLarge {
            edge,
            face,
            size,
            largest,
            shown,
        } => {
            let Some(edge) = edge_was(edge) else {
                return lost();
            };
            let own = || {
                requests
                    .iter()
                    .find(|r| r.edge == edge)
                    .and_then(|r| r.first)
                    .or_else(|| {
                        edge_uses(before)
                            .get(edge.0 as usize)
                            .and_then(|uses| uses.first())
                            .map(|u| u.face)
                    })
            };
            match face_was(face).or_else(own) {
                Some(face) => BlendError::TooLarge {
                    edge,
                    face,
                    size,
                    largest,
                    shown,
                },
                None => lost(),
            }
        }
        BlendError::Refused { edge, face, reason } => BlendError::Refused {
            edge: edge.and_then(edge_was),
            face: face.and_then(face_was),
            reason,
        },
        BlendError::NearAxis {
            edge,
            radius,
            below,
            own,
        } => match edge_was(edge) {
            Some(edge) => BlendError::NearAxis {
                edge,
                radius,
                below,
                own,
            },
            None => BlendError::Refused {
                edge: None,
                face: None,
                reason: Reason::NearAxis,
            },
        },
        BlendError::Boolean {
            edge,
            error,
            smaller_fails,
        } => match edge_was(edge) {
            Some(edge) => BlendError::Boolean {
                edge,
                error,
                smaller_fails,
            },
            None => BlendError::Kernel(*error),
        },
        BlendError::Invalid { edge, error } => match edge_was(edge) {
            Some(edge) => BlendError::Invalid { edge, error },
            None => BlendError::Kernel(*error),
        },
        BlendError::Pinched { edge, pinch } => match edge_was(edge) {
            Some(edge) => BlendError::Pinched { edge, pinch },
            None => lost(),
        },
        BlendError::Fade { edge, fault } => match edge_was(edge) {
            Some(edge) => BlendError::Fade { edge, fault },
            None => lost(),
        },
    }
}

/// [`named_before`] for a failed build.
fn failed_before(
    rolled: &Blended,
    before: &Body,
    requests: &[Request],
    failure: Failure,
) -> Failure {
    Failure {
        edge: failure
            .edge
            .and_then(|e| rolled.edges.get(e.0 as usize).copied().flatten()),
        error: named_before(rolled, before, requests, failure.error),
    }
}

/// The sources of `second` (the blends `closed` of a feature, made on the
/// body `rolled` left after the blends `free` were built in place),
/// carried back to the body both started from.
fn carry_back(rolled: Blended, second: Blended, free: &[usize], closed: &[usize]) -> Blended {
    let from_free = |i: &usize| free.get(*i).copied().unwrap_or(usize::MAX);
    let from_closed = |i: &usize| closed.get(*i).copied().unwrap_or(usize::MAX);
    let faces = second
        .faces
        .into_iter()
        .map(|face| match face {
            Face::Kept(list) => {
                let mut kept = BTreeSet::new();
                let mut blends = BTreeSet::new();
                for f in list {
                    match rolled.faces.get(f.0 as usize) {
                        Some(Face::Kept(origin)) => kept.extend(origin.iter().copied()),
                        Some(Face::Blend(of)) => blends.extend(of.iter().map(from_free)),
                        Some(Face::Corner(_)) | None => {}
                    }
                }
                if blends.is_empty() {
                    Face::Kept(kept.into_iter().collect())
                } else {
                    Face::Blend(blends.into_iter().collect())
                }
            }
            Face::Blend(of) => {
                let mut list: Vec<usize> = of.iter().map(from_closed).collect();
                list.sort_unstable();
                Face::Blend(list)
            }
            Face::Corner(vertex) => Face::Corner(
                rolled
                    .vertices
                    .get(vertex.0 as usize)
                    .copied()
                    .flatten()
                    .unwrap_or(vertex),
            ),
        })
        .collect();
    let edges_of = second
        .edges
        .into_iter()
        .map(|e| e.and_then(|e| rolled.edges.get(e.0 as usize).copied().flatten()))
        .collect();
    let vertices = second
        .vertices
        .into_iter()
        .map(|v| v.and_then(|v| rolled.vertices.get(v.0 as usize).copied().flatten()))
        .collect();
    Blended {
        body: second.body,
        faces,
        edges: edges_of,
        vertices,
    }
}

/// The requests built in place although a closed form covers them: the
/// classes routed so far in the migration to one blend construction
/// (`docs/design/blends.md` › *One blend construction*). A straight edge
/// between two planes or cylinders along it (the motion that carries the
/// edge and both faces into themselves is a translation), filleted or
/// chamfered, each of whose ends is a
/// vertex of three edges at which no other requested edge ends, and every
/// face at whose ends (the two beside it and the third faces) has one
/// loop: a hole or a boss in what the blend takes is taken whole by the
/// boolean of a tool, and only refused in place (`rolling`'s check that no
/// loop is left outside its face).
fn in_place(
    body: &Body,
    uses: &[Vec<Use>],
    at: &[Vec<EdgeId>],
    requests: &[Request],
    plans: &[Plan],
) -> Vec<usize> {
    let mut ends: BTreeMap<VertexId, usize> = BTreeMap::new();
    for request in requests {
        if let Some(data) = body.edge(request.edge) {
            for vertex in BTreeSet::from([data.start, data.end]) {
                *ends.entry(vertex).or_default() += 1;
            }
        }
    }
    let one_loop = |vertex: VertexId| {
        faces_at(at, uses, vertex)
            .into_iter()
            .all(|f| body.face(f).is_some_and(|f| f.loops.len() == 1))
    };
    let lone = |vertex: VertexId| {
        ends.get(&vertex) == Some(&1)
            && at.get(vertex.0 as usize).is_some_and(|e| e.len() == 3)
            && one_loop(vertex)
    };
    plans
        .iter()
        .zip(requests)
        .enumerate()
        .filter(|(_, (plan, _))| {
            matches!(plan.path, Path::Line { .. })
                && plan.ends.is_some_and(|[a, b]| a != b && lone(a) && lone(b))
        })
        .map(|(index, _)| index)
        .collect()
}

/// Builds `plans` (one per request) with the routing `routed`
/// ([`construct_routed`]); where that is refused because one construction
/// cannot end an edge, with the edges there given to the other
/// ([`other_ends`], since 2026-12-07), and where that does not build
/// either, the first refusal. The search for what fits ([`fit`]) builds
/// through it, so a size it says builds, or says none builds, is what the
/// feature builds at that size.
#[allow(clippy::too_many_arguments)]
fn construct(
    body: &Body,
    uses: &[Vec<Use>],
    at: &[Vec<EdgeId>],
    requests: &[Request],
    plans: Vec<Plan>,
    routed: &[usize],
    tolerance: &Tolerance,
    snap: Option<Snap>,
) -> Result<Blended, Failure> {
    // (Forgets what an earlier build asked for.)
    let _ = rolling::walk_wanted();
    let first = match construct_routed(
        body,
        uses,
        at,
        requests,
        plans.clone(),
        routed,
        tolerance,
        snap,
    ) {
        Ok(made) => return Ok(made),
        Err(failure) => failure,
    };
    if let Some(made) = other_ends(
        body, uses, at, requests, &plans, routed, &first, tolerance, snap,
    ) {
        return Ok(made);
    }
    // Last, behind the refusal of an end: the same with the cut at an end
    // looked for behind the edge's middle too (`rolling::walking`, since
    // 2026-12-08). Only behind all of the above, so that what was built
    // before is built as it was, bit for bit, and the walk adds what it
    // builds. What it refuses is said only where it is a size too large
    // for the faces at the end, which is true of it; otherwise the first
    // refusal stands.
    let of_an_end = matches!(
        first.error,
        BlendError::Refused {
            reason: Reason::EndsBadly
                | Reason::FreeEnd
                | Reason::FreePastEnd
                | Reason::FreeCornerTaken
                | Reason::FreeEndWide,
            ..
        }
    );
    // Only where a build above found no cut at an end the walk could be
    // asked for: elsewhere it would build the same again.
    if !(rolling::walk_wanted() && of_an_end) {
        return Err(first);
    }
    // (With no edge routed in place the first build is the tools' alone,
    // the same with the walk.)
    let second = if routed.is_empty() {
        None
    } else {
        match rolling::walking(|| {
            construct_routed(
                body,
                uses,
                at,
                requests,
                plans.clone(),
                routed,
                tolerance,
                snap,
            )
        }) {
            Ok(made) => return Ok(made),
            Err(failure) => Some(failure),
        }
    };
    let from = second.as_ref().unwrap_or(&first);
    if let Some(made) = rolling::walking(|| {
        other_ends(
            body, uses, at, requests, &plans, routed, from, tolerance, snap,
        )
    }) {
        return Ok(made);
    }
    Err(match second {
        Some(
            failure @ Failure {
                error:
                    BlendError::Refused {
                        reason: Reason::FreeTooLargeBack,
                        ..
                    },
                ..
            },
        ) => failure,
        _ => first,
    })
}

/// Builds `plans` (one per request): those `routed` in place
/// ([`in_place`]) first, the others by the tools on the body that leaves;
/// the sources carried back. With `snap`, the booleans that cut the tools
/// in snap ([`blend`]).
#[allow(clippy::too_many_arguments)]
fn construct_routed(
    body: &Body,
    uses: &[Vec<Use>],
    at: &[Vec<EdgeId>],
    requests: &[Request],
    plans: Vec<Plan>,
    routed: &[usize],
    tolerance: &Tolerance,
    snap: Option<Snap>,
) -> Result<Blended, Failure> {
    // Nothing is built of a size whose line across the edge is known to
    // run through a face: the search for what fits looks smaller. The
    // section holds each face as its whole line or circle; where a foot
    // lies off its face (a cylinder that ends at a smooth edge, the cut
    // line carried on across it) it shows nothing: there the chamfer in
    // place is held as the construction carries its cut line (below), or
    // not built where the face beyond is not worked out.
    let probe: carried::LazyProbe<'_> = OnceCell::new();
    let feet_on_faces = |plan: &Plan| {
        let (
            Some(section),
            Path::Line {
                start,
                along,
                length,
            },
        ) = (&plan.section, &plan.path)
        else {
            return true;
        };
        let middle = *start + *along * (0.5 * length);
        let Some(probe) = probe
            .get_or_init(|| Probe::new(body, tolerance).ok())
            .as_ref()
        else {
            return true;
        };
        plan.faces.iter().zip(section.feet).all(|(face, foot)| {
            !matches!(
                probe.on_face(face.0 as usize, middle + foot),
                Ok(OnFace::Out)
            )
        })
    };
    if let Some((plan, side)) = plans
        .iter()
        .find_map(|p| p.enters.filter(|_| feet_on_faces(p)).map(|side| (p, side)))
    {
        return Err(Failure {
            edge: Some(plan.edge),
            error: BlendError::Refused {
                edge: Some(plan.edge),
                face: plan.faces.get(side).copied(),
                reason: Reason::Through,
            },
        });
    }
    // A fillet round a whole circle whose ball's torus reaches its own
    // axis: its borders are looked at before a tool is made of it
    // (`spindle::no_room`).
    if let Some((plan, face, reason)) = spindle::no_room(body, &plans, &probe, tolerance) {
        return Err(Failure {
            edge: Some(plan.edge),
            error: BlendError::Refused {
                edge: Some(plan.edge),
                face: Some(face),
                reason,
            },
        });
    }
    // A chamfer in place whose cut line runs past a smooth edge of its
    // face onto the face beyond: held against both faces, as the
    // construction places it, or not built where the face beyond is not
    // worked out.
    if let Some((plan, (face, reason))) = routed
        .iter()
        .filter_map(|i| plans.get(*i))
        .find_map(|p| carried::through(body, uses, &probe, p, tolerance).map(|f| (p, f)))
    {
        return Err(Failure {
            edge: Some(plan.edge),
            error: BlendError::Refused {
                edge: Some(plan.edge),
                face: Some(face),
                reason,
            },
        });
    }
    if routed.is_empty() {
        return build(body, uses, at, plans, tolerance, snap);
    }
    // A chamfer by the straight distances in the plane across the edge
    // from the edge to its feet, which is what the construction in place
    // measures: the plan's section is the exact one, also for a distance
    // and an angle (between two planes the sine rule in the triangle of
    // the section; next to a cylinder the chord of the arc along it).
    let picked: Vec<Request> = routed
        .iter()
        .filter_map(|i| {
            let request = requests.get(*i)?;
            let plan = plans.get(*i)?;
            let size = match plan.round {
                Some(_) => request.size,
                None => {
                    let [first, second] = match &plan.section {
                        Some(section) => section.feet.map(Vec3::length),
                        None => plan.distances,
                    };
                    Size::Chamfer(ChamferSize::Distances { first, second })
                }
            };
            Some(Request { size, ..*request })
        })
        .collect();
    // An arc among them (only ever one the tools refused at an end,
    // `other_ends`) is built as the exact face of its rotation, or not.
    let mut rolled = rolling::turning(|| rolling::blend(body, &picked, tolerance))?;
    // A chamfer face gets the frame the tools give it.
    let mut of_plan: Vec<Vec<usize>> = vec![Vec::new(); routed.len()];
    for (face, made) in rolled.faces.iter().enumerate() {
        if let Face::Blend(of) = made {
            for local in of {
                if let Some(list) = of_plan.get_mut(*local) {
                    list.push(face);
                }
            }
        }
    }
    for (local, index) in routed.iter().enumerate() {
        if let Some(plan) = plans.get(*index) {
            reframe(&mut rolled.body, &of_plan, local, plan, tolerance.linear);
        }
    }
    let rest: Vec<usize> = (0..requests.len())
        .filter(|i| !routed.contains(i))
        .collect();
    if rest.is_empty() {
        // `routed` is every request, in order.
        return Ok(rolled);
    }
    let now_uses = edge_uses(&rolled.body);
    let now_at = vertex_edges(&rolled.body);
    let picked: Vec<Request> = rest
        .iter()
        .filter_map(|i| requests.get(*i).copied())
        .collect();
    let mut second_plans = Vec::with_capacity(rest.len());
    for request in &renamed(&rolled, &picked)? {
        second_plans.push(
            plan(&rolled.body, &now_uses, request, tolerance.linear)
                .map_err(|error| named_before(&rolled, body, &picked, error))?,
        );
    }
    let second = build(
        &rolled.body,
        &now_uses,
        &now_at,
        second_plans,
        tolerance,
        snap,
    )
    .map_err(|failure| failed_before(&rolled, body, &picked, failure))?;
    Ok(carry_back(rolled, second, routed, &rest))
}

fn blend_inner(
    body: &Body,
    edges: &[Request],
    tolerance: &Tolerance,
    nested: bool,
    retry: bool,
    snap: Option<Snap>,
) -> Result<Blended, BlendError> {
    // The second try of a blend, with its booleans snapping ([`blend`]):
    // what the first try's refusal says was worked out there, on the axis
    // and by the search for what fits, and is not worked out again.
    let retry = retry && snap.is_none();
    let tol = tolerance.linear;
    if !(tol.is_finite() && tol > 0.0) {
        return Err(KernelError::InvalidSize {
            name: "tolerance",
            value: tol,
        }
        .into());
    }
    if edges.len() > MAX_EDGES {
        return Err(BlendError::Refused {
            edge: None,
            face: None,
            reason: Reason::TooMany,
        });
    }
    if body.kind != BodyKind::Solid {
        return Err(BlendError::Refused {
            edge: edges.first().map(|e| e.edge),
            face: None,
            reason: Reason::NotSolid,
        });
    }
    let uses = edge_uses(body);
    let at = vertex_edges(body);
    let mut seen = BTreeSet::new();
    let mut plans = Vec::with_capacity(edges.len());
    // Edges none of the closed forms covers go to `rolling` (see
    // `mixed`).
    let mut free = Vec::new();
    for (index, request) in edges.iter().enumerate() {
        if !seen.insert(request.edge) {
            return Err(refused(request.edge, Reason::Twice));
        }
        match plan(body, &uses, request, tol) {
            Ok(made) => plans.push(made),
            Err(BlendError::Refused { reason, .. }) if rolling::takes(reason) => {
                free.push(index);
            }
            Err(error) => return Err(error),
        }
    }
    if let Some(first) = free.first() {
        if nested {
            let edge = edges.get(*first).map_or(EdgeId(u32::MAX), |r| r.edge);
            return Err(refused(edge, Reason::FreeMixed));
        }
        return mixed(body, edges, free, tolerance, snap);
    }
    // A ball past the axis of a rim: when the radius that puts its centre
    // on the axis builds (along an earlier round of that radius), that
    // is the largest that fits; the sizes between are past the axis (no
    // ball of them touches the face across) or reach it (refused).
    if retry && let Some(error) = on_axis(body, edges, &plans, tolerance, nested, false) {
        return Err(error);
    }
    let routed = in_place(body, &uses, &at, edges, &plans);
    let first = match construct(
        body,
        &uses,
        &at,
        edges,
        plans.clone(),
        &routed,
        tolerance,
        snap,
    ) {
        Ok(made) => return Ok(made),
        Err(failure) => failure,
    };
    // An end of a tool left in the body where the edge goes on smoothly
    // into an edge that is not asked for: said as that, the refusal the
    // construction in place has for it ([`Reason::FreeGoesOn`]; until
    // 2026-12-08 in the tools' words, which name it as one cause among
    // several). No size mends it, and none is searched.
    let first = match first {
        Failure {
            edge: failed,
            error:
                BlendError::Refused {
                    edge: Some(edge),
                    reason: Reason::EndsBadly,
                    ..
                },
        } if continuations(body, &uses, &at, edge)
            .iter()
            .any(|(next, _)| !edges.iter().any(|request| request.edge == *next)) =>
        {
            Failure {
                edge: failed,
                error: refused(edge, Reason::FreeGoesOn),
            }
        }
        other => other,
    };
    // No search for what fits behind the second try of a blend
    // (`snap`), nor behind the try at the radius on the axis
    // (`on_axis`, the one caller without `retry`), which reads only
    // whether it builds: until 2026-12-04 that try was followed by a
    // whole search whose answer nobody read.
    if !retry {
        return Err(first.error);
    }
    // Within the tolerance of the axis: what is said follows from
    // the radius on the axis when that builds, not from a search
    // of smaller multiples (it lands below half of it: the sizes
    // between are spindles).
    if let Some(error) = on_axis(body, edges, &plans, tolerance, nested, true) {
        return Err(error);
    }
    Err(fit::explain(
        body, &uses, &at, edges, &plans, &routed, first, tolerance,
    ))
}

/// Most builds [`other_ends`] makes behind one refusal.
const OTHER_TRIES: usize = 3;

/// The requests built with the edges at a refused end given to the other
/// construction, where [`construct_routed`] with the routing `routed` was
/// refused (`failure`) because one construction cannot end an edge; `None` where
/// the refusal is not of that kind, names no requested edge, or the other
/// construction does not build it either (the first refusal then stands,
/// word for word). It runs only behind a refusal: what the first routing
/// builds is not touched.
///
/// - **The tools leave the end of a tool in the body**
///   ([`Reason::EndsBadly`]: at the vertex not every edge turns like the
///   blended one and the third face is not a plane the tool can be cut in,
///   or the tool's square end did not become part of the face it lies
///   in). The edge named, with every requested edge the tools build that
///   shares a vertex with it, in turn (an edge that meets it: [`mixed`]
///   gathers the edges of a freeform one so), is built in place: there the
///   blend is followed past the vertex along the edge and its two faces
///   continued and cut where it crosses the third face's surface, whatever
///   that surface is (`rolling`, *Where it ends*). The strip is what the
///   tool would be, kept on the edge's side of the third face's surface:
///   the solid the boolean makes of a body blended before the third
///   face's body was united with it or cut out of it. **Edges whose face
///   in place is exact only** (`rolling::exact`): a straight one between
///   planes or along a cylinder (a cylinder, a plane), and since
///   2026-12-08 an arc between a plane, a cylinder and a cone (its
///   section turned about the arc's axis: a torus, a cone;
///   `rolling::turning`). As a spline within the tolerance of its torus or
///   cone an arc's face cost every later step on the body (a plane cut
///   30 s, a shell 29 s, a later fillet's refusal 59 s in the random
///   designs 20837226, 20839221 and 20801577, measured 2026-12-07), so an
///   arc is built with its exact face or not at all.
/// - **The construction in place refuses a routed edge at an end**
///   ([`Reason::FreeEnd`], [`Reason::FreePastEnd`], [`Reason::FreeCornerTaken`],
///   [`Reason::FreeEndWide`]: it finds no cut in the
///   third face, or the corner is no longer one of three faces once an
///   earlier edge of the blend is built): that edge is built by the tools,
///   as every such edge was before it was routed ([`in_place`]).
///
/// A request changes construction once at most, and at most
/// [`OTHER_TRIES`] builds are made.
#[allow(clippy::too_many_arguments)]
fn other_ends(
    body: &Body,
    uses: &[Vec<Use>],
    at: &[Vec<EdgeId>],
    requests: &[Request],
    plans: &[Plan],
    routed: &[usize],
    failure: &Failure,
    tolerance: &Tolerance,
    snap: Option<Snap>,
) -> Option<Blended> {
    by_turns(
        body, uses, at, requests, plans, routed, failure, tolerance, snap,
    )
}

/// [`other_ends`], the edges at the refused end given to the other
/// construction, a refusal at a time.
#[allow(clippy::too_many_arguments)]
fn by_turns(
    body: &Body,
    uses: &[Vec<Use>],
    at: &[Vec<EdgeId>],
    requests: &[Request],
    plans: &[Plan],
    routed: &[usize],
    failure: &Failure,
    tolerance: &Tolerance,
    snap: Option<Snap>,
) -> Option<Blended> {
    let mut now: BTreeSet<usize> = routed.iter().copied().collect();
    let mut moved: BTreeSet<usize> = BTreeSet::new();
    let mut named = match &failure.error {
        BlendError::Refused {
            edge: Some(edge),
            reason,
            ..
        } => (*edge, *reason),
        _ => return None,
    };
    for _ in 0..OTHER_TRIES {
        let (edge, reason) = named;
        let index = requests.iter().position(|r| r.edge == edge)?;
        let group: Vec<usize> = match reason {
            Reason::EndsBadly if !now.contains(&index) => {
                let group = touching(body, requests, index, &now);
                // Edges whose face in place is exact: a straight one, and
                // an arc between a plane, a cylinder and a cone (its
                // section turned about its axis: a torus, a cone). Any
                // other arc's face would be a spline.
                let exact = |i: &usize| {
                    plans.get(*i).is_some_and(|plan| match plan.path {
                        Path::Line { .. } => true,
                        Path::Circle { arc, .. } => {
                            arc.is_some()
                                && plan.faces.iter().all(|face| {
                                    body.face(*face).is_some_and(|f| {
                                        matches!(
                                            f.surface,
                                            Surface::Plane(_)
                                                | Surface::Cylinder(_)
                                                | Surface::Cone(_)
                                        )
                                    })
                                })
                        }
                    })
                };
                if !group.iter().all(exact) {
                    return None;
                }
                group
            }
            Reason::FreeEnd
            | Reason::FreePastEnd
            | Reason::FreeCornerTaken
            | Reason::FreeEndWide
            | Reason::FreeTooLargeBack
                if now.contains(&index) =>
            {
                vec![index]
            }
            _ => return None,
        };
        if group.iter().any(|i| moved.contains(i)) {
            return None;
        }
        for i in group {
            if !now.remove(&i) {
                now.insert(i);
            }
            moved.insert(i);
        }
        let routing: Vec<usize> = now.iter().copied().collect();
        match construct_routed(
            body,
            uses,
            at,
            requests,
            plans.to_vec(),
            &routing,
            tolerance,
            snap,
        ) {
            Ok(made) => return Some(made),
            Err(Failure {
                error:
                    BlendError::Refused {
                        edge: Some(edge),
                        reason,
                        ..
                    },
                ..
            }) => named = (edge, reason),
            Err(_) => return None,
        }
    }
    None
}

/// The request `index` and every request not in `routed` that shares a
/// vertex with it, in turn: the edges one construction has to build
/// together (a chain, edges that meet), in ascending order.
fn touching(
    body: &Body,
    requests: &[Request],
    index: usize,
    routed: &BTreeSet<usize>,
) -> Vec<usize> {
    let mut group = BTreeSet::from([index]);
    for _ in 0..=requests.len() {
        let touched: BTreeSet<VertexId> = group
            .iter()
            .filter_map(|i| body.edge(requests.get(*i)?.edge))
            .flat_map(|e| [e.start, e.end])
            .collect();
        let more: Vec<usize> = (0..requests.len())
            .filter(|i| !group.contains(i) && !routed.contains(i))
            .filter(|i| {
                requests
                    .get(*i)
                    .and_then(|r| body.edge(r.edge))
                    .is_some_and(|e| touched.contains(&e.start) || touched.contains(&e.end))
            })
            .collect();
        if more.is_empty() {
            break;
        }
        group.extend(more);
    }
    group.into_iter().collect()
}

/// What fits along a rim whose ball's centre lies past its axis (by
/// more than the tolerance, or within it when `within`), when the radius
/// that puts the centre on the axis builds: "too large" with that radius
/// as the largest when it is smaller than the size asked for; when it is
/// larger (the centre short of the axis by no more than the tolerance)
/// the size asked for is refused as near the axis, which names the rim's
/// own radius as one that builds.
/// `None` when no plan is past the axis or its radius there does not
/// build.
fn on_axis(
    body: &Body,
    edges: &[Request],
    plans: &[Plan],
    tolerance: &Tolerance,
    nested: bool,
    within: bool,
) -> Option<BlendError> {
    let (plan, past) = plans.iter().find_map(|p| {
        p.past_axis
            .filter(|past| past.within == within)
            .map(|past| (p, past))
    })?;
    let Size::Radius(asked) = edges
        .iter()
        .find(|r| r.edge == plan.edge)
        .map_or(Size::Radius(past.own), |r| r.size)
    else {
        return None;
    };
    let at_own: Vec<Request> = edges
        .iter()
        .map(|r| match r.size {
            Size::Radius(radius) if radius == asked => Request {
                size: Size::Radius(past.own),
                ..*r
            },
            _ => *r,
        })
        .collect();
    // No further retry at the radius on the axis: its centre is on the
    // axis to the last digits, and a retry of a retry would creep.
    if blend_inner(body, &at_own, tolerance, nested, false, None).is_err() {
        return None;
    }
    Some(if past.own < asked {
        // It builds, and every radius between it and the one asked is past
        // the axis (worked out): the largest that fits is it.
        BlendError::TooLarge {
            edge: plan.edge,
            face: past.face,
            size: asked,
            largest: past.own,
            shown: crate::Shown::Itself,
        }
    } else {
        // Where the border on the face across the rim comes too near the
        // axis: its foot's distance falls by `nearer` per unit of radius.
        let below = match &plan.path {
            Path::Circle {
                radius: rim,
                radial,
                ..
            } => plan
                .feet()
                .iter()
                .map(|foot| -foot.dot(*radial) / asked)
                .reduce(f64::max)
                .and_then(|nearer| spindle::band_radius(*rim, nearer, tolerance.linear)),
            Path::Line { .. } => None,
        };
        near_axis(plan.edge, asked, below, past.own)
    })
}

/// The refusal of a fillet of `radius` along a rim whose border across
/// the rim lies too close round the rim's axis ([`BlendError::NearAxis`]):
/// radii up to `below` keep it clear, `own` puts the ball's centre on the
/// axis. Without numbers that are sizes the refusal says so in words
/// only.
fn near_axis(edge: EdgeId, radius: f64, below: Option<f64>, own: f64) -> BlendError {
    match below {
        Some(below)
            if [radius, below, own]
                .iter()
                .all(|v| v.is_finite() && *v > 0.0) =>
        {
            BlendError::NearAxis {
                edge,
                radius,
                below,
                own,
            }
        }
        _ => refused(edge, Reason::NearAxis),
    }
}

/// A build that failed, with the edge it failed at when that is known.
struct Failure {
    edge: Option<EdgeId>,
    error: BlendError,
}

impl From<BlendError> for Failure {
    fn from(error: BlendError) -> Self {
        let edge = match &error {
            BlendError::Refused { edge, .. } => *edge,
            BlendError::Boolean { edge, .. }
            | BlendError::Invalid { edge, .. }
            | BlendError::TooLarge { edge, .. }
            | BlendError::NearAxis { edge, .. }
            | BlendError::Pinched { edge, .. }
            | BlendError::Fade { edge, .. } => Some(*edge),
            BlendError::Unsearched(inner) => Failure::from((**inner).clone()).edge,
            BlendError::Kernel(_) => None,
        };
        Failure { edge, error }
    }
}

/// A failure at `edge`, unless the error names one itself.
fn at_edge(edge: EdgeId) -> impl Fn(BlendError) -> Failure {
    move |error| {
        let mut failure = Failure::from(error);
        failure.edge.get_or_insert(edge);
        failure
    }
}

/// Builds the blends the plans describe, exactly, and holds the result
/// against what a blend is ([`finish`]): everything after the plans.
/// With `snap`, the booleans that cut the tools in snap ([`blend`]).
fn build(
    body: &Body,
    uses: &[Vec<Use>],
    at: &[Vec<EdgeId>],
    mut plans: Vec<Plan>,
    tolerance: &Tolerance,
    snap: Option<Snap>,
) -> Result<Blended, Failure> {
    let tol = tolerance.linear;
    lengthen(body, uses, at, &mut plans, tol)?;
    let found = if plans.iter().any(|p| p.round.is_some()) {
        ball_corners(body, uses, at, &plans, tol)?
    } else {
        corners(body, uses, at, &plans, tol)?
    };

    let mut state = State {
        body: body.clone(),
        faces: (0..body.faces.len())
            .map(|i| Made {
                kept: BTreeSet::from([FaceId(index_u32(i))]),
                ..Made::default()
            })
            .collect(),
        edges: (0..body.edges.len())
            .map(|i| Some(EdgeId(index_u32(i))))
            .collect(),
        vertices: (0..body.vertices.len())
            .map(|i| Some(VertexId(index_u32(i))))
            .collect(),
        snap,
    };
    // One tool per edge, combined one by one: where two blends continue
    // each other (a cylinder that goes on in a torus along the rim of a
    // slot) the boolean takes the contact of their tools. But for a
    // chain with a fillet in it whose torus reaches its own axis: its
    // face is a spline, whose contact with the fillet that continues it
    // has no closed form, so that chain's tools are joined into one
    // first (`join`), and go one by one only where the boolean refuses
    // the joined tool. `group[i]` is the least plan that plan `i` is
    // joined to, through any number of joints.
    let sections: Vec<Option<spindle::Meridian>> = plans
        .iter()
        .map(|plan| {
            plan.meridian()
                .ok()
                .flatten()
                .filter(|section| section.reaches_axis(tol))
        })
        .collect();
    let reaches: Vec<bool> = sections.iter().map(Option::is_some).collect();
    let mut group: Vec<usize> = (0..plans.len()).collect();
    let mut joined = Vec::new();
    if reaches.contains(&true) {
        joined = join::joints(body, uses, at, &plans, tol)?;
        for _ in 0..plans.len() {
            let mut changed = false;
            for joint in &joined {
                let [a, b] = joint.plans;
                let least = group
                    .get(a)
                    .copied()
                    .unwrap_or(a)
                    .min(group.get(b).copied().unwrap_or(b));
                for index in [a, b] {
                    if let Some(slot) = group.get_mut(index)
                        && *slot != least
                    {
                        *slot = least;
                        changed = true;
                    }
                }
            }
            if !changed {
                break;
            }
        }
        // Only the chains with such a fillet in them: every other plan
        // is its own group.
        let with: BTreeSet<usize> = group
            .iter()
            .zip(&reaches)
            .filter(|(_, reaches)| **reaches)
            .map(|(least, _)| *least)
            .collect();
        for (index, slot) in group.iter_mut().enumerate() {
            if !with.contains(slot) {
                *slot = index;
            }
        }
    }
    let blend_of = |index: usize| Made {
        blends: BTreeSet::from([index]),
        ..Made::default()
    };
    // A face beside a blended edge of which no piece is left: the tools
    // cut in so far took it whole. `finish` accepts no such result (a
    // blend face has to border both faces of its edge), so the build is
    // refused here, before the tools still to come are cut into a body
    // that has lost what they were made for (random design 20805194: a
    // round that came out through a thin wall, and after it a boolean of
    // 16 s with the next tool, six times in one search). Only where a
    // fillet's torus reaches its own axis: every other request is built
    // and refused as it was, in the words it had.
    let lost_face = |state: &State| {
        plans.iter().find_map(|plan| {
            let face = plan
                .faces
                .into_iter()
                .find(|face| !state.faces.iter().any(|made| made.kept.contains(face)))?;
            Some(BlendError::Refused {
                edge: Some(plan.edge),
                face: Some(face),
                reason: Reason::LostNeighbour,
            })
        })
    };
    let mut first = true;
    for (index, plan) in plans.iter().enumerate() {
        if group.get(index) != Some(&index) {
            // Made with the least of its group.
            continue;
        }
        let members: Vec<usize> = (index..plans.len())
            .filter(|i| group.get(*i) == Some(&index))
            .collect();
        if let [_] = members.as_slice() {
            let made = tool(plan, tolerance).map_err(at_edge(plan.edge))?;
            combine(
                &mut state,
                &made.body,
                !plan.convex,
                &BTreeMap::from([(made.slope, blend_of(index))]),
                first,
                (index, plan.edge),
                tolerance,
            )?;
        } else {
            let mut tools = Vec::with_capacity(members.len());
            for member in &members {
                let plan = plans.get(*member).ok_or_else(lost)?;
                tools.push((*member, tool(plan, tolerance).map_err(at_edge(plan.edge))?));
            }
            let between: Vec<&join::Joint> = joined
                .iter()
                .filter(|j| j.plans.iter().any(|p| members.contains(p)))
                .collect();
            let before = state.clone();
            // The joined tool cut in; `Err(None)` where the tools could
            // not be made one (their ends at a joint are not one
            // section: no refusal of the blend, the tools go one by one).
            let as_one = match join::join(body, &tools, &between, tolerance) {
                Ok(made) => {
                    let marks: BTreeMap<FaceId, Made> = made
                        .blends
                        .iter()
                        .enumerate()
                        .filter_map(|(face, plan)| {
                            Some((FaceId(index_u32(face)), blend_of((*plan)?)))
                        })
                        .collect();
                    combine(
                        &mut state,
                        &made.body,
                        !plan.convex,
                        &marks,
                        first,
                        (index, plan.edge),
                        tolerance,
                    )
                    .map_err(Some)
                }
                Err(_) => Err(None),
            };
            // Where the boolean refuses the joined tool (at the edge of
            // tolerance, where the chain's borders end on smooth edges
            // of the body), the tools one by one, as every other chain's
            // go; the refusal said is the joined tool's. Not where a
            // ball's centre is within `spindle::SHALLOW` of its radius
            // from the axis: there the boolean of two separate tools
            // spends its whole allowance on their contact and fails.
            // Where the tools could not be joined at all they go one by
            // one whatever the centre, and a refusal is that tool's own.
            if let Err(refusal) = as_one {
                let shallow = members.iter().any(|member| {
                    sections
                        .get(*member)
                        .copied()
                        .flatten()
                        .is_some_and(|section| section.shallow())
                });
                if let (true, Some(refusal)) = (shallow, &refusal) {
                    return Err(refusal.clone().into());
                }
                state = before;
                let mut each_first = first;
                for (member, made) in &tools {
                    let plan = plans.get(*member).ok_or_else(lost)?;
                    let cut = combine(
                        &mut state,
                        &made.body,
                        !plan.convex,
                        &BTreeMap::from([(made.slope, blend_of(*member))]),
                        each_first,
                        (*member, plan.edge),
                        tolerance,
                    );
                    if let Err(own) = cut {
                        return Err(refusal.clone().unwrap_or(own).into());
                    }
                    each_first = false;
                }
            }
        }
        if reaches.contains(&true)
            && let Some(refusal) = lost_face(&state)
        {
            return Err(refusal.into());
        }
        first = false;
    }
    for corner in &found {
        let index = corner.plans.first().copied().unwrap_or(usize::MAX);
        let edge = plans.get(index).map_or(EdgeId(u32::MAX), |p| p.edge);
        let made = corner_tool(body, corner, edge, tolerance).map_err(at_edge(edge))?;
        let marked = Made {
            corners: BTreeSet::from([corner.vertex]),
            ..Made::default()
        };
        combine(
            &mut state,
            &made.body,
            corner.add,
            &BTreeMap::from([(made.slope, marked)]),
            first,
            (index, edge),
            tolerance,
        )?;
        first = false;
    }
    let blended = finish(body, at, uses, &plans, state, tolerance)?;
    // A face on a torus that reaches its own axis is a spline whose rows
    // draw together towards the axis. What the measure cannot take is
    // not handed on (`Reason::Unmeasured`).
    if let Some(plan) = plans.iter().zip(&reaches).find_map(|(p, r)| r.then_some(p))
        && craft3d_topo::mass_properties(&blended.body).is_err()
    {
        return Err(refused(plan.edge, Reason::Unmeasured).into());
    }
    Ok(blended)
}

/// The edges that continue `edge` smoothly, with it: at each end the one
/// other edge that leaves the vertex straight on (the top rim of a slot:
/// lines and arcs), followed both ways until none does or the chain
/// closes. Every edge comes with the face that takes the place of `first`
/// along it: the face it has in common with the edge before it when that
/// is that edge's first face, and otherwise its other face. The edges are
/// in ascending order.
///
/// `None` when `edge` is not an edge between two faces of the solid of
/// which `first` is one.
pub fn tangent_chain(
    body: &Body,
    edge: EdgeId,
    first: FaceId,
) -> Result<Option<Vec<(EdgeId, FaceId)>>, KernelError> {
    chain_of(body, edge, first).map_err(crate::chamfer::said)
}

/// The edges `edge` goes straight on into, one at each of its ends at
/// most, each with its two faces: as a chain is followed
/// ([`tangent_chain`]), the one other edge at the vertex that leaves it
/// straight on and is not a smooth one. The first of the two faces is the
/// one that takes the place of `first` along it, as a chain has it (the
/// face both edges have where that is `first`, and otherwise the other
/// one), so a chamfer of it measured from that face goes on as this
/// edge's does. What a refusal of an edge that goes on into an edge that
/// is not selected ([`crate::GOES_ON_INTO`]) names.
pub fn goes_on_into(body: &Body, edge: EdgeId, first: FaceId) -> Vec<(EdgeId, [FaceId; 2])> {
    let uses = edge_uses(body);
    let own = faces_of(&uses, edge);
    continuations(body, &uses, &vertex_edges(body), edge)
        .into_iter()
        .map(|(next, [a, b])| {
            let shared = |face: FaceId| own.is_some_and(|own| own.contains(&face));
            let leads = match (shared(a), shared(b)) {
                (true, false) => a == first,
                (false, true) => b != first,
                _ => b != first,
            };
            (next, if leads { [a, b] } else { [b, a] })
        })
        .collect()
}

/// [`goes_on_into`], with the body's uses at hand.
fn continuations(
    body: &Body,
    uses: &[Vec<Use>],
    at: &[Vec<EdgeId>],
    edge: EdgeId,
) -> Vec<(EdgeId, [FaceId; 2])> {
    let Some(data) = body.edge(edge) else {
        return Vec::new();
    };
    if data.start == data.end {
        return Vec::new();
    }
    let (Ok(from), Ok(to)) = (
        tangent(&data.curve, data.range.0),
        tangent(&data.curve, data.range.1),
    ) else {
        return Vec::new();
    };
    let mut found: Vec<(EdgeId, [FaceId; 2])> = Vec::new();
    for (vertex, beyond) in [(data.start, -from), (data.end, to)] {
        let Ok(there) = leaving(body, uses, at, vertex) else {
            continue;
        };
        let next: Vec<&Leaving> = there
            .iter()
            .filter(|l| l.edge != edge && straight_on(beyond, l.direction))
            .collect();
        if let [next] = next.as_slice()
            && next.turn != Turn::Smooth
            && let Some(faces) = faces_of(uses, next.edge)
            && !found.iter().any(|(known, _)| *known == next.edge)
        {
            found.push((next.edge, faces));
        }
    }
    found
}

fn chain_of(
    body: &Body,
    edge: EdgeId,
    first: FaceId,
) -> Result<Option<Vec<(EdgeId, FaceId)>>, BlendError> {
    let uses = edge_uses(body);
    let at = vertex_edges(body);
    let faces = |edge: EdgeId| faces_of(&uses, edge);
    let Some(own) = faces(edge) else {
        return Ok(None);
    };
    if !own.contains(&first) {
        return Ok(None);
    }
    let mut chain: BTreeMap<EdgeId, FaceId> = BTreeMap::from([(edge, first)]);
    let mut open = vec![(edge, first)];
    while let Some((current, current_first)) = open.pop() {
        if chain.len() > MAX_EDGES {
            break;
        }
        let Some(data) = body.edge(current) else {
            continue;
        };
        if data.start == data.end {
            continue;
        }
        let Some(current_faces) = faces(current) else {
            continue;
        };
        let ends = [
            (data.start, -tangent(&data.curve, data.range.0)?),
            (data.end, tangent(&data.curve, data.range.1)?),
        ];
        for (vertex, beyond) in ends {
            let next: Vec<Leaving> = leaving(body, &uses, &at, vertex)?
                .into_iter()
                .filter(|l| l.edge != current && straight_on(beyond, l.direction))
                .collect();
            let [next] = next.as_slice() else {
                continue;
            };
            if chain.contains_key(&next.edge) || next.turn == Turn::Smooth {
                continue;
            }
            let Some(next_faces) = faces(next.edge) else {
                continue;
            };
            // The face that goes on is the one both edges have; the
            // other side goes on in whatever is tangent to it.
            let shared: Vec<FaceId> = next_faces
                .into_iter()
                .filter(|f| current_faces.contains(f))
                .collect();
            let next_first = match shared.as_slice() {
                [face] if *face == current_first => *face,
                [face] => {
                    let [a, b] = next_faces;
                    if a == *face { b } else { a }
                }
                _ => continue,
            };
            chain.insert(next.edge, next_first);
            open.push((next.edge, next_first));
        }
    }
    Ok(Some(chain.into_iter().collect()))
}

#[cfg(test)]
mod reason_tests {
    use super::{Kind, Reason};

    /// What input can reach is a refusal with a way out, never a bug
    /// report: a face without a normal (a cone's tip, a pole) and faces that
    /// meet only within the angular tolerance (an imported model). Only
    /// the measured post-check of tangency says a bug.
    #[test]
    fn what_input_reaches_is_refused_and_only_the_post_check_is_a_bug() {
        for kind in [Kind::Fillet, Kind::Chamfer] {
            for reason in [
                Reason::NoNormal,
                Reason::JointNoNormal,
                Reason::MeetsWithinAngle,
            ] {
                let text = reason.text(kind);
                assert!(!text.contains(craft3d_math::BUG), "{text}");
                assert!(text.contains(';'), "a way out: {text}");
            }
        }
        assert!(
            Reason::NotTangent
                .text(Kind::Fillet)
                .contains(craft3d_math::BUG)
        );
        assert!(Reason::NoNormal.text(Kind::Fillet).contains("no normal"));
        // A fillet whose ball takes in a face beside its edge is refused
        // for what the input is (2026-11-14), with a way out.
        let through = Reason::Through.text(Kind::Fillet);
        assert!(!through.contains(craft3d_math::BUG), "{through}");
        assert!(through.contains("another radius"), "{through}");
        assert!(
            Reason::MeetsWithinAngle
                .text(Kind::Fillet)
                .contains("angular tolerance")
        );
    }
}
