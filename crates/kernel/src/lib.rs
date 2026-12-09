//! Modelling operations on B-rep bodies. Each is a pure function that
//! returns a body which passes `craft3d_topo::check`, or an error that says
//! why it cannot (docs/design/kernel.md).
//!
//! So far: primitive solids, closed profiles from sketch curves
//! ([`profile`]), their extrusion ([`extrude`]), their revolution
//! ([`revolve`]), the solid through a row of them ([`loft`]), the solid one
//! of them sweeps along a path ([`sweep`]), booleans ([`boolean`]),
//! chamfers ([`chamfer`]), fillets ([`fillet`]) and the face operations
//! ([`offset_face`], [`shell`]).

use craft3d_math::Portable;
pub mod below;
mod blend;
pub mod boolean;
mod boxtree;
pub use boolean::{
    HELD_TOGETHER, held_keys, held_together, release_unheld, release_unused, shelf_keys, shelf_size,
};
pub mod chamfer;
pub mod delete_face;
pub mod developable;
pub mod draft;
pub mod extrude;
pub mod extrude_to;
pub mod fillet;
pub mod halfspace;
pub mod helix;
pub mod loft;
mod loose_op;
pub mod lumps;
pub mod move_face;
mod offset_blend;
pub mod offset_face;
mod offset_normal;
pub mod offset_profile;
pub mod origami;
pub mod plate;
pub mod primitives;
pub mod profile;
pub mod revolve;
mod shared;
pub mod sheetmetal;
pub mod shell;
mod spline2;
pub mod sweep;
pub mod sweep2;
pub mod thicken;
pub mod thread;
pub mod tip;
mod tweak;
pub mod unfold;
pub mod work;
pub mod wrap;

/// The test a caller gives an operation for the body of its second try
/// ([`fillet::fillet_snapping`], [`chamfer::chamfer_snapping`],
/// [`shell::shell_with_snapping`], [`thicken::thicken_with_snapping`]):
/// whether the body is free of self-intersection, as the deep check tells
/// it on a mesh (`craft3d_tess::body_self_intersections`: no certain
/// crossing, no touch, and a mesh to look at). The kernel shares a layer
/// with the tessellator and cannot ask it; regeneration, which can, gives
/// the test, and gives the whole of what it holds such a result to: that,
/// no two shells that touch, and a loose body's mesh within its entities'
/// tolerances. A second try's body that fails it is not returned: the
/// first refusal is.
pub type Sound<'a> = &'a dyn Fn(&craft3d_topo::Body) -> bool;

use craft3d_geom::GeomError;
use craft3d_topo::Defect;
use std::fmt;

/// The most curve ids, or defects, an error lists; the rest are left out.
pub const MAX_REPORTED: usize = 8;

/// Why a fillet's section runs to nothing at a place inside its edge
/// ([`KernelError::FilletPinched`]).
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub enum FilletPinch {
    /// The two faces are tangent there (the sine of the angle between
    /// them at most a millionth) and make an angle on both sides of the
    /// place.
    Tangent,
    /// The edge is convex on one side of the place and concave on the
    /// other; the two faces are tangent there.
    Flips,
}

/// What shows a blend's largest size that fits
/// ([`KernelError::FilletTooLarge`], [`KernelError::ChamferTooLarge`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Shown {
    /// The faces, worked out: from that size on, at every larger one, the
    /// line along which the blend touches the face leaves it.
    Faces,
    /// Builds: one just below that size built, and the size asked and
    /// seven sizes tried from it up to the size asked failed. A size
    /// between those tried may fit (where the faces leave a window of
    /// room between two of them), and so may one larger than the size
    /// asked (a blend that takes a pocket near its edge whole).
    Builds,
    /// That size itself builds, and the faces show that every larger one
    /// up to the size asked does not fit: a fillet's ball whose centre
    /// would pass the axis of the rim it runs round.
    Itself,
    /// The faces, worked out in one plane across the edge: the sections
    /// grown there from the edge (a fillet's ball touching both faces, or
    /// the surfaces they lie on; a chamfer's cut point on the face, or its
    /// surface, at its distance from the edge), followed to where they end,
    /// come to no more than that size, short of the size asked, and its
    /// section of that size touches the faces themselves. Not a
    /// bound on what fits: a ball apart from those sections is not looked
    /// for, and a size that builds may be well below it.
    Across,
    /// Not a largest size: an end of the edge is not built at the size
    /// asked (the blend would stop in a face of its own there), and
    /// `largest` is a smaller size that was tried and builds (the first
    /// the search for what fits built: a quarter, a sixteenth, … of the
    /// size asked), the feature's one number: asked for alone, it is that
    /// build. Sizes between may build too.
    Smaller,
    /// As [`Shown::Smaller`] where no one number of the feature gives the
    /// build (a chamfer by two different distances, a radius that
    /// varies): every size of the feature was made smaller by the same
    /// factor, which is `largest` over the size asked (the first distance
    /// and what it was made). `largest` asked for alone, the other sizes
    /// as they were, is another blend, which may be refused.
    SmallerTogether,
    /// As [`Shown::Builds`] where the room ends within the six digits
    /// shown of the size asked: `largest` is a size just below it that
    /// builds, the very number a message shows (a size that was built a
    /// few tolerances below where the room ends, cut towards zero to the
    /// digits it takes to read apart from the size asked, and built again
    /// as cut: [`cut_below`]).
    Hair,
    /// As [`Shown::Hair`], where what the blend's border comes to at the
    /// size asked is a corner (a vertex) of the face.
    HairCorner,
}

#[derive(Clone, Debug, PartialEq)]
pub enum KernelError {
    /// A size that must be positive and finite is not.
    InvalidSize {
        name: &'static str,
        value: f64,
    },
    Geometry(GeomError),
    /// There is nothing to make a profile from, or nothing to extrude.
    NoProfile,
    /// More curves than profile detection accepts.
    TooManyCurves {
        count: usize,
        limit: usize,
    },
    /// More pairs of curves, curve ends or loops lie near one another than
    /// profile detection compares (a bound on its work, far above what
    /// drawn or patterned sketches need).
    ///
    /// `curves` are where the bound was crossed (at most [`MAX_REPORTED`],
    /// ascending): the curve, end or loop searched about and curves found
    /// near it.
    CrowdedCurves {
        curves: Vec<u64>,
        limit: usize,
    },
    /// The splines of a profile have more control points in all than
    /// profile detection compares (a bound on its work); `curves` are the
    /// splines with the most (at most [`MAX_REPORTED`], ascending).
    TooManySplinePoints {
        count: usize,
        limit: usize,
        curves: Vec<u64>,
    },
    /// An offset of profiles would have more curves than it takes.
    TooManyOffsetCurves {
        count: usize,
        limit: usize,
    },
    /// The raw offset of profiles has more of something than an offset
    /// compares (a bound on its work, far above what drawn or patterned
    /// sketches need): `what` says what, `limit` how many it takes.
    ///
    /// `curves` are the curves of the input (the sketch's) whose offsets
    /// were judged when the bound was crossed (at most [`MAX_REPORTED`],
    /// ascending).
    CrowdedOffset {
        what: &'static str,
        curves: Vec<u64>,
        limit: usize,
    },
    /// Two curves were given the same id.
    DuplicateCurveId {
        id: u64,
    },
    /// A curve that is not a usable piece of boundary on its own.
    DegenerateCurve {
        id: u64,
        reason: &'static str,
    },
    /// A piece of spline `id` between two corners (inner knots repeated to
    /// the full degree), starting at `knot`, is shorter than the tolerance
    /// and cannot be kept inside its neighbours: they meet it at a corner,
    /// or it ends the spline.
    ShortSplinePiece {
        id: u64,
        knot: f64,
    },
    /// These curves have an end that meets no other curve (at most
    /// [`MAX_REPORTED`] of them, ascending).
    OpenProfile {
        curves: Vec<u64>,
    },
    /// More than two curve ends meet at one place; these curves are
    /// involved (at most [`MAX_REPORTED`], ascending).
    BranchingProfile {
        curves: Vec<u64>,
    },
    /// Two curves cross, touch or overlap away from an end they share; the
    /// same curve twice for a spline that crosses or touches itself.
    CrossingCurves {
        curves: [u64; 2],
    },
    /// A closed loop that encloses no area (at most [`MAX_REPORTED`] of its
    /// curves, ascending).
    ZeroAreaLoop {
        curves: Vec<u64>,
    },
    /// The extrusion does not run from a lower to a higher offset, or is
    /// thinner than the tolerance.
    InvalidOffsets {
        from: f64,
        to: f64,
    },
    /// A profile that `detect_profiles` would not have produced.
    InvalidProfile {
        reason: &'static str,
    },
    /// The axis of a revolution is not a line in the sketch plane.
    InvalidAxis {
        reason: &'static str,
    },
    /// The revolution does not turn from a lower to a higher angle, turns
    /// through more than a full turn, or through too little to move
    /// anything further than the tolerance.
    InvalidAngles {
        from: f64,
        to: f64,
    },
    /// The profiles have points on both sides of the axis of revolution;
    /// these curves reach across to the side with less of them (at most
    /// [`MAX_REPORTED`], ascending).
    CrossesAxis {
        curves: Vec<u64>,
    },
    /// A curve the operation cannot sweep yet.
    UnsupportedCurve {
        id: u64,
        reason: &'static str,
    },
    /// Two loops of one region each within the tolerance of the axis of a
    /// revolution, `apart` from each other along it (at most the
    /// tolerance; nothing where they overlap) at `at` along it from the
    /// axis's point: the revolution puts both on the axis there, which
    /// joins them and pinches the region between them to nothing.
    /// `curves` are a curve of each loop there; `hole` the second, where
    /// the first is the region's outline (the hole is the one to move).
    PinchedOnAxis {
        curves: [u64; 2],
        hole: Option<u64>,
        at: f64,
        apart: f64,
        tolerance: f64,
    },
    /// The operation built a body that fails the validity checker (at most
    /// [`MAX_REPORTED`] defects). The input is at the edge of what the
    /// tolerance allows, or this is a bug in the kernel.
    InvalidBody {
        operation: &'static str,
        defects: Vec<Defect>,
    },
    /// An entity of an operand has a tolerance of its own above the cap
    /// the document allows any entity (`doc::Tolerance::loosest`): the
    /// operation would work at `tolerance` and refuses, rather than let
    /// tolerances grow unseen.
    ToleranceAboveCap {
        operation: &'static str,
        tolerance: f64,
        cap: f64,
    },
    /// The operation does not handle this geometry or this kind of contact
    /// (yet). `reason` is a fixed text per cause; `faces` are the faces
    /// involved (at most [`MAX_REPORTED`]), each with the operand it is a
    /// face of.
    Unsupported {
        operation: &'static str,
        reason: &'static str,
        faces: Vec<(boolean::Operand, craft3d_topo::FaceId)>,
    },
    /// The result would have parts of one body that touch along an edge
    /// or in a point (zero thickness, refused as other modellers refuse
    /// it; the developer's decision of 2026-10-15): `at` is where, and
    /// `faces` a face of the result at each of the two, as the face of
    /// an operand it has a piece of. Separate bodies may touch; one body's
    /// parts may not.
    ZeroThickness {
        operation: &'static str,
        at: craft3d_math::Vec3,
        faces: [(boolean::Operand, craft3d_topo::FaceId); 2],
    },
    /// An extrusion up to a face has no end there; `reason` says why (the
    /// face is parallel to the direction, behind the sketch plane, or the
    /// profile misses it).
    NoEnd {
        reason: &'static str,
    },
    /// The operation cannot make what it was asked for from this input:
    /// `reason` says why and where, with the numbers (a developable whose
    /// rulings would cross, a face that is not developable and by how
    /// much). Valid input, refused rather than guessed at.
    Refused {
        operation: &'static str,
        reason: String,
    },
    /// The boolean built a valid body that is not the boolean of its
    /// operands: it breaks a rule every exact boolean keeps
    /// ([`boolean::verify`]; `violation` is the first of `count`). A bug in
    /// the kernel: the result is refused rather than returned.
    WrongResult {
        operation: &'static str,
        violation: boolean::Violation,
        count: usize,
    },
    /// A shell of the body could not be measured (`shell`, by index), so
    /// the operation cannot tell what it encloses.
    ShellUnmeasured {
        operation: &'static str,
        shell: craft3d_topo::ShellId,
        error: craft3d_topo::MassError,
    },
    /// The operation leaves nothing: an intersection of bodies that do not
    /// overlap, a body minus one that contains it.
    EmptyResult {
        operation: &'static str,
    },
    /// A chamfer `distance` along `face`, one of the two faces of `edge`,
    /// that does not fit: `largest` is the distance from which none fits,
    /// as `shown` says (from it on the cut line leaves the face, or every
    /// distance tried from it up to the one asked failed).
    ChamferTooLarge {
        edge: craft3d_topo::EdgeId,
        face: craft3d_topo::FaceId,
        distance: f64,
        largest: f64,
        shown: Shown,
    },
    /// An edge that cannot be chamfered, or is not built yet, or a chamfer
    /// that did not come out as one: the edge and the face it is about,
    /// when there is one.
    Chamfer {
        edge: Option<craft3d_topo::EdgeId>,
        face: Option<craft3d_topo::FaceId>,
        reason: &'static str,
    },
    /// The boolean refused the tool of a chamfered edge; `smaller_fails`
    /// when smaller distances were tried and fail the same way.
    ChamferBoolean {
        edge: craft3d_topo::EdgeId,
        error: Box<KernelError>,
        smaller_fails: bool,
    },
    /// A fillet `radius` that does not fit beside `face`, one of the two
    /// faces of `edge`: `largest` is the radius from which none fits, as
    /// `shown` says (from it on the line along which the ball touches the
    /// face leaves it, or every radius tried from it up to the one asked
    /// failed).
    FilletTooLarge {
        edge: craft3d_topo::EdgeId,
        face: craft3d_topo::FaceId,
        radius: f64,
        largest: f64,
        shown: Shown,
    },
    /// A fillet `radius` along a rim whose border on the face across the
    /// rim would be a circle so close round the rim's axis that all it
    /// leaves inside lies within sixteen times the tolerance of the ball
    /// itself (or the ball's centre within the tolerance of the axis
    /// without lying on it): radii up to `below` keep the border clear,
    /// and `own` puts
    /// the ball's centre on the axis, where the fillet is a piece of a
    /// ball. Until 2026-12-03 `FilletSpindle`, which was every radius
    /// whose torus reaches its own axis; those are built.
    FilletNearAxis {
        edge: craft3d_topo::EdgeId,
        radius: f64,
        below: f64,
        own: f64,
    },
    /// A fillet's or a chamfer's refusal, `error`, at the size asked,
    /// where the search for a size that fits was stopped at its bound on
    /// counted work: no size that fits is given, and that none fits was
    /// not shown.
    BlendUnsearched {
        error: Box<KernelError>,
    },
    /// An edge that cannot be filleted, or is not built yet, or a fillet
    /// that did not come out as one: the edge and the face it is about,
    /// when there is one.
    Fillet {
        edge: Option<craft3d_topo::EdgeId>,
        face: Option<craft3d_topo::FaceId>,
        reason: &'static str,
    },
    /// A fillet of `edge` whose section would run to nothing at `at`, a
    /// place strictly inside the edge (not at an end of it): `why` says
    /// what the two faces do there, `places` how many such places the
    /// edge has (`at` is the first along it). The fillet face would be
    /// pinched to a point there, which is not a face.
    FilletPinched {
        edge: craft3d_topo::EdgeId,
        at: craft3d_math::Vec3,
        why: FilletPinch,
        places: usize,
    },
    /// A fillet of `edge` whose radius varies along it by a law one of
    /// whose fades is not built: the radius changes too fast over it, or
    /// runs to less than the tolerance tells from nothing. `fault` says
    /// which, with the least length or radius that is built.
    FilletFade {
        edge: craft3d_topo::EdgeId,
        fault: fillet::FadeFault,
    },
    /// The boolean refused the tool of a filleted edge; `smaller_fails`
    /// when smaller radii were tried and fail the same way.
    FilletBoolean {
        edge: craft3d_topo::EdgeId,
        error: Box<KernelError>,
        smaller_fails: bool,
    },
    /// A face operation (offset face, shell) that is refused:
    /// the faces and the edge it is about, when there are.
    FaceOp {
        operation: &'static str,
        faces: Vec<craft3d_topo::FaceId>,
        edge: Option<craft3d_topo::EdgeId>,
        reason: &'static str,
    },
    /// A face operation whose distance or thickness `value` is so large
    /// that `edge`, or a face of `faces`, would vanish (`reason` says
    /// which and how): `largest` is a size that still fits.
    FaceOpTooFar {
        operation: &'static str,
        faces: Vec<craft3d_topo::FaceId>,
        edge: Option<craft3d_topo::EdgeId>,
        reason: &'static str,
        value: f64,
        largest: f64,
    },
    /// The boolean refused a step of a face operation.
    FaceOpBoolean {
        operation: &'static str,
        error: Box<KernelError>,
    },
    /// A loft cannot be made through these sections (counted from 0;
    /// empty when it is not about particular ones). `reason` counts them
    /// from 1, as the user does.
    Loft {
        sections: Vec<usize>,
        reason: String,
    },
    /// A profile cannot be swept along this path. `curves` are the curves
    /// of the path it is about (empty when it is not about particular
    /// ones); `reason` names them as the sketch does (`e7`).
    Sweep {
        curves: Vec<u64>,
        reason: String,
    },
    /// The closed profiles cannot be offset by this distance: `curves`
    /// are the curves of the profiles it is about (at most
    /// [`MAX_REPORTED`]), `largest` the largest distance of the same sign
    /// at which the offset still has every loop it had, when one was
    /// found.
    /// A tip cannot close this face ([`tip`]): `faces` are the end face
    /// and, where it is about one, the side behind an edge of its loop;
    /// `edge` that edge, when there is one; `blame` the input to change
    /// (`face`, `length` or `at`); `longest` the longest length found to
    /// fit over the place as it is chosen, where a length given is too
    /// long; `off` where a point given lies behind the end or beyond the
    /// tip. The lengths are model units, said by [`tip::said`] with the
    /// unit a caller gives.
    Tip {
        faces: Vec<craft3d_topo::FaceId>,
        edge: Option<craft3d_topo::EdgeId>,
        blame: &'static str,
        reason: String,
        longest: Option<f64>,
        off: Option<Box<tip::TipOff>>,
    },
    /// A plate cannot be made of these faces with these joints
    /// ([`plate`]): `edge` is the edge of the faces it is about, when
    /// there is one.
    Plate {
        edge: Option<craft3d_topo::EdgeId>,
        reason: String,
    },
    /// A sheet-metal part cannot be built ([`sheetmetal`]): `flange` is
    /// the flange it is about (its index), when there is one.
    SheetMetal {
        flange: Option<usize>,
        reason: String,
    },
    OffsetProfile {
        reason: &'static str,
        curves: Vec<u64>,
        largest: Option<f64>,
    },
}

fn id_list(ids: &[u64]) -> String {
    let parts: Vec<String> = ids.iter().map(u64::to_string).collect();
    parts.join(", ")
}

fn face_op_entities(
    f: &mut fmt::Formatter<'_>,
    faces: &[craft3d_topo::FaceId],
    edge: Option<craft3d_topo::EdgeId>,
) -> fmt::Result {
    if let Some(edge) = edge {
        write!(f, " at edge {}", edge.0)?;
    }
    for (index, face) in faces.iter().take(MAX_REPORTED).enumerate() {
        let lead = if index == 0 { " (face " } else { ", " };
        write!(f, "{lead}{}", face.0)?;
    }
    if !faces.is_empty() {
        write!(f, ")")?;
    }
    Ok(())
}

/// The text of [`KernelError::ShortSplinePiece`] with the spline named
/// `name` (its id here, its name in the sketch where regeneration says it).
pub fn short_spline_piece(name: &str, knot: f64) -> String {
    format!(
        "a piece of spline {name} shorter than the tolerance at knot {knot}: its ends cannot be told apart, and the curve turns a corner there, turns back in it or ends with it; remove the repeated knot, or make the curve run on smoothly (tangent) across it"
    )
}

impl fmt::Display for KernelError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            KernelError::InvalidSize { name, value } => {
                write!(f, "{name} must be a positive, finite length, got {value}")
            }
            KernelError::Geometry(e) => write!(f, "{e}"),
            KernelError::NoProfile => {
                write!(f, "no closed profile: there are no curves to make one from")
            }
            KernelError::TooManyCurves { count, limit } => write!(
                f,
                "{count} curves are more than profile detection accepts ({limit})"
            ),
            KernelError::CrowdedCurves { curves, limit } => write!(
                f,
                "the curves lie too close together for profile detection: more than {limit} pairs of curves, curve ends or loops are near one another (about curves {}); \
                 remove curves drawn on top of each other or loops stacked inside each other",
                id_list(curves)
            ),
            KernelError::TooManySplinePoints {
                count,
                limit,
                curves,
            } => write!(
                f,
                "the splines have {count} control points in all, more than profile detection compares ({limit}); \
                 the largest are curves {}: use fewer control points",
                id_list(curves)
            ),
            KernelError::TooManyOffsetCurves { count, limit } => write!(
                f,
                "the offset outline would have {count} curves, more than an offset of profiles takes ({limit})"
            ),
            KernelError::CrowdedOffset {
                what,
                curves,
                limit,
            } => write!(
                f,
                "the offset's curves lie too close together: it would have more than {limit} {what} (about curves {}); \
                 use a smaller distance, or fewer curves near these",
                id_list(curves)
            ),
            KernelError::DuplicateCurveId { id } => {
                write!(f, "two curves have the same id {id}")
            }
            KernelError::DegenerateCurve { id, reason } => {
                write!(f, "curve {id} cannot bound a profile: {reason}")
            }
            KernelError::ShortSplinePiece { id, knot } => {
                f.write_str(&short_spline_piece(&id.to_string(), *knot))
            }
            KernelError::OpenProfile { curves } => write!(
                f,
                "the profile is not closed: an end of curve {} meets no other curve; \
                 join the ends or remove the curve",
                id_list(curves)
            ),
            KernelError::BranchingProfile { curves } => write!(
                f,
                "more than two curve ends meet at one place (curves {}); \
                 a profile boundary cannot branch",
                id_list(curves)
            ),
            KernelError::CrossingCurves { curves: [a, b] } if a == b => write!(
                f,
                "curve {a} crosses or touches itself, or has a cusp; a profile boundary \
                 is a simple curve"
            ),
            KernelError::CrossingCurves { curves } => write!(
                f,
                "curves {} cross, touch or overlap away from a shared end; \
                 split them there or move them apart",
                id_list(curves)
            ),
            KernelError::ZeroAreaLoop { curves } => write!(
                f,
                "the loop of curves {} encloses no area: it folds back onto itself, \
                 or crosses itself into parts that cancel",
                id_list(curves)
            ),
            KernelError::InvalidOffsets { from, to } => write!(
                f,
                "an extrusion runs from a lower to a higher offset, further apart than \
                 the tolerance; got from {from} to {to}"
            ),
            KernelError::InvalidProfile { reason } => write!(f, "invalid profile: {reason}"),
            KernelError::InvalidAxis { reason } => {
                write!(f, "the axis of revolution is not usable: {reason}")
            }
            KernelError::InvalidAngles { from, to } => write!(
                f,
                "a revolution turns from a lower to a higher angle, through at most a full \
                 turn and far enough to move the profile by more than the tolerance; got \
                 from {from} to {to} radians"
            ),
            KernelError::CrossesAxis { curves } => write!(
                f,
                "the profile crosses the axis of revolution: curves {} reach across it; \
                 keep the profile on one side (it may touch the axis)",
                id_list(curves)
            ),
            KernelError::OffsetProfile {
                reason,
                curves,
                largest,
            } => {
                write!(f, "the offset {reason}")?;
                if !curves.is_empty() {
                    write!(f, " (curves {})", id_list(curves))?;
                }
                if let Some(largest) = largest {
                    write!(
                        f,
                        "; the largest distance that fits is {}",
                        fits_number(*largest)
                    )?;
                }
                Ok(())
            }
            KernelError::UnsupportedCurve { id, reason } => {
                write!(f, "curve {id} cannot be revolved yet: {reason}")
            }
            KernelError::PinchedOnAxis {
                curves: [a, b],
                hole,
                at,
                apart,
                tolerance,
            } => write!(
                f,
                "{}",
                pinched_on_axis(
                    &format!("curves {a} and {b}"),
                    hole.map(|h| format!("curve {h}")).as_deref(),
                    *at,
                    *apart,
                    *tolerance
                )
            ),
            KernelError::ToleranceAboveCap {
                operation,
                tolerance,
                cap,
            } => write!(
                f,
                "{operation} refused: an entity of an operand has a tolerance of {tolerance:e}, above the cap of {cap:e} the document allows any entity; tighten the geometry or raise the cap"
            ),
            KernelError::InvalidBody { operation, defects } => {
                // A body given produced nothing: it is what is invalid.
                if *operation == blend::BODY_GIVEN {
                    write!(f, "{operation} is invalid:")?;
                } else {
                    write!(f, "{operation} produced an invalid body:")?;
                }
                for defect in defects {
                    write!(f, " {defect};")?;
                }
                Ok(())
            }
            KernelError::Unsupported {
                operation,
                reason,
                faces,
            } => {
                write!(f, "{operation} does not support this: {reason}")?;
                for (index, (operand, face)) in faces.iter().enumerate() {
                    let body = match operand {
                        boolean::Operand::A => "first",
                        boolean::Operand::B => "second",
                    };
                    let lead = if index == 0 { " (" } else { ", " };
                    write!(f, "{lead}face {} of the {body} body", face.0)?;
                }
                if !faces.is_empty() {
                    write!(f, ")")?;
                }
                Ok(())
            }
            KernelError::ZeroThickness {
                operation,
                at,
                faces,
            } => {
                let [a, b] = faces.map(|(operand, face)| {
                    let body = match operand {
                        boolean::Operand::A => "first",
                        boolean::Operand::B => "second",
                    };
                    format!("face {} of the {body} body", face.0)
                });
                write!(
                    f,
                    "{operation}: the result would have zero thickness at ({}, {}, {}): two of its parts touch there along an edge or in a point ({a} and {b}), and no solid can be that thin; move them apart by more than the tolerance, or into each other",
                    at.x, at.y, at.z
                )
            }
            KernelError::NoEnd { reason } => write!(f, "the extrusion has no end: {reason}"),
            KernelError::Refused { operation, reason } => write!(f, "{operation}: {reason}"),
            KernelError::WrongResult {
                operation,
                violation,
                count,
            } => write!(
                f,
                "{operation}: the result is not the {operation} of its operands and was refused (a bug in the kernel; please report the model): {violation}{}",
                if *count > 1 {
                    format!(" (and {} more)", count - 1)
                } else {
                    String::new()
                }
            ),
            KernelError::ShellUnmeasured {
                operation,
                shell,
                error,
            } => write!(
                f,
                "{operation}: shell {} cannot be measured: {error}",
                shell.0
            ),
            KernelError::EmptyResult { operation } => {
                write!(f, "{operation} leaves nothing: the result is empty")
            }
            KernelError::ChamferTooLarge {
                edge,
                face,
                distance,
                largest,
                shown: Shown::Faces,
            } => write!(
                f,
                "the chamfer of edge {} is too large for face {}: the cut line at {distance} \
                 leaves the face; the distance has to stay below {}",
                edge.0,
                face.0,
                fits_number(*largest)
            ),
            KernelError::ChamferTooLarge {
                edge,
                face,
                distance,
                largest,
                shown: Shown::Builds,
            } => {
                write!(
                    f,
                    "the chamfer of edge {} is too large for face {}: the {} asked does not fit",
                    edge.0,
                    face.0,
                    short(*distance)
                )?;
                if fits_shown(*largest) < *distance {
                    write!(
                        f,
                        ", nor the distances tried from {} up to it",
                        fits_number(*largest)
                    )?;
                }
                write!(
                    f,
                    "; the largest found to fit is just below {}",
                    fits_number(*largest)
                )
            }
            KernelError::ChamferTooLarge {
                edge,
                largest,
                shown: Shown::Smaller,
                ..
            } => write!(
                f,
                "the chamfer of edge {} does not end cleanly at this distance ({largest} builds)",
                edge.0,
            ),
            KernelError::ChamferTooLarge {
                edge,
                distance,
                largest,
                shown: Shown::SmallerTogether,
                ..
            } => write!(
                f,
                "the chamfer of edge {} does not end cleanly at these distances (with each {} \
                 times as large it builds)",
                edge.0,
                largest / distance
            ),
            KernelError::ChamferTooLarge {
                edge,
                face,
                distance,
                largest,
                shown: shown @ (Shown::Hair | Shown::HairCorner),
            } => write!(
                f,
                "the chamfer of edge {} is just too large for face {}: {} does not fit{}; {} fits",
                edge.0,
                face.0,
                short(*distance),
                if *shown == Shown::HairCorner {
                    " (at it the chamfer's border would pass through a corner of the face)"
                } else {
                    ""
                },
                largest
            ),
            KernelError::ChamferTooLarge {
                edge,
                face,
                largest,
                shown: Shown::Itself,
                ..
            } => write!(
                f,
                "the chamfer of edge {} is too large for face {}: the largest distance that fits \
                 is {}",
                edge.0,
                face.0,
                short(*largest)
            ),
            KernelError::ChamferTooLarge {
                edge,
                face,
                distance,
                largest,
                shown: Shown::Across,
            } => write!(
                f,
                "the chamfer of edge {} is not built: in a plane across the edge face {}, or the \
                 surface it lies on, comes no farther from the edge than {} on its way out from \
                 it, short of the {} asked; that is what one plane shows, and a distance that \
                 builds may be well below it",
                edge.0,
                face.0,
                most_number(*largest),
                short(*distance)
            ),
            KernelError::Chamfer { edge, face, reason } => {
                write!(f, "chamfer")?;
                if let Some(edge) = edge {
                    write!(f, " of edge {}", edge.0)?;
                }
                if let Some(face) = face {
                    write!(f, " (face {})", face.0)?;
                }
                write!(f, ": {reason}")
            }
            KernelError::ChamferBoolean {
                edge,
                error,
                smaller_fails,
            } => {
                write!(f, "chamfer of edge {}: {error}", edge.0)?;
                if *smaller_fails {
                    write!(f, "; smaller distances tried fail the same way")?;
                }
                Ok(())
            }
            KernelError::FilletTooLarge {
                edge,
                face,
                radius,
                largest,
                shown: Shown::Faces,
            } => write!(
                f,
                "the fillet of edge {} is too large for face {}: with a radius of {radius} the \
                 line where it touches the face leaves the face; the radius has to stay below \
                 {}",
                edge.0,
                face.0,
                fits_number(*largest)
            ),
            KernelError::FilletTooLarge {
                edge,
                largest,
                shown: Shown::Smaller,
                ..
            } => write!(
                f,
                "the fillet of edge {} does not end cleanly at this radius ({largest} builds)",
                edge.0,
            ),
            KernelError::FilletTooLarge {
                edge,
                radius,
                largest,
                shown: Shown::SmallerTogether,
                ..
            } => write!(
                f,
                "the fillet of edge {} does not end cleanly at these radii (with each {} times \
                 as large it builds)",
                edge.0,
                largest / radius
            ),
            KernelError::FilletTooLarge {
                edge,
                face,
                radius,
                largest,
                shown: shown @ (Shown::Hair | Shown::HairCorner),
            } => write!(
                f,
                "the fillet of edge {} is just too large for face {}: {} does not fit{}; {} fits",
                edge.0,
                face.0,
                short(*radius),
                if *shown == Shown::HairCorner {
                    " (at it the fillet's border would pass through a corner of the face)"
                } else {
                    ""
                },
                largest
            ),
            KernelError::FilletTooLarge {
                edge,
                face,
                radius,
                largest,
                shown: Shown::Builds,
            } => {
                write!(
                    f,
                    "the fillet of edge {} is too large for face {}: the {} asked does not fit",
                    edge.0,
                    face.0,
                    short(*radius)
                )?;
                if fits_shown(*largest) < *radius {
                    write!(
                        f,
                        ", nor the radii tried from {} up to it",
                        fits_number(*largest)
                    )?;
                }
                write!(
                    f,
                    "; the largest found to fit is just below {}",
                    fits_number(*largest)
                )
            }
            KernelError::FilletTooLarge {
                edge,
                face,
                radius,
                largest,
                shown: Shown::Itself,
            } => write!(
                f,
                "the fillet of edge {} is too large for face {}: with a radius of {radius} the \
                 ball's centre would pass the edge's axis; the largest radius that fits is {}, \
                 which puts it on that axis",
                edge.0,
                face.0,
                short(*largest)
            ),
            KernelError::FilletTooLarge {
                edge,
                radius,
                largest,
                shown: Shown::Across,
                ..
            } => write!(
                f,
                "the fillet of edge {} is not built: in a plane across the edge the ball rolled \
                 out from the edge between its two faces, or the surfaces they lie on, comes to a \
                 radius of {} at most, short of the {} asked; that is what one plane shows, and \
                 a radius that builds may be well below it",
                edge.0,
                most_number(*largest),
                short(*radius)
            ),
            KernelError::BlendUnsearched { error } => write!(f, "{error}; {}", UNSEARCHED),
            KernelError::FilletNearAxis {
                edge,
                radius,
                below,
                own,
            } => write!(
                f,
                "fillet of edge {}: {}",
                edge.0,
                near_axis_text(*radius, *below, *own, "")
            ),
            KernelError::Fillet { edge, face, reason } => {
                write!(f, "fillet")?;
                if let Some(edge) = edge {
                    write!(f, " of edge {}", edge.0)?;
                }
                if let Some(face) = face {
                    write!(f, " (face {})", face.0)?;
                }
                write!(f, ": {reason}")
            }
            KernelError::FilletPinched {
                edge,
                at,
                why,
                places,
            } => write!(
                f,
                "fillet of edge {}: {}",
                edge.0,
                fillet_pinched_text(*at, *why, *places, "")
            ),
            KernelError::FilletFade { edge, fault } => write!(
                f,
                "fillet of edge {}: {}",
                edge.0,
                fillet_fade_text(*fault, "")
            ),
            KernelError::FilletBoolean {
                edge,
                error,
                smaller_fails,
            } => {
                write!(f, "fillet of edge {}: {error}", edge.0)?;
                if *smaller_fails {
                    write!(f, "; smaller radii tried fail the same way")?;
                }
                Ok(())
            }
            KernelError::FaceOp {
                operation,
                faces,
                edge,
                reason,
            } => {
                write!(f, "{operation}")?;
                face_op_entities(f, faces, *edge)?;
                write!(f, ": {reason}")
            }
            KernelError::FaceOpTooFar {
                operation,
                faces,
                edge,
                reason,
                value,
                largest,
            } => {
                write!(f, "{operation}")?;
                face_op_entities(f, faces, *edge)?;
                write!(
                    f,
                    ": {value} is too far: {reason}; the largest that fits is below {}",
                    fits_number(*largest)
                )
            }
            KernelError::FaceOpBoolean { operation, error } => {
                write!(f, "{operation}: {error}")
            }
            KernelError::Tip {
                faces,
                edge,
                reason,
                longest,
                off,
                ..
            } => {
                write!(f, "tip")?;
                face_op_entities(f, faces, *edge)?;
                write!(f, ": {}", tip::said(reason, *longest, off.as_deref(), ""))
            }
            KernelError::Loft { reason, .. }
            | KernelError::Sweep { reason, .. }
            | KernelError::Plate { reason, .. }
            | KernelError::SheetMetal { reason, .. } => {
                write!(f, "{reason}")
            }
        }
    }
}

impl std::error::Error for KernelError {}

/// A number as a refusal says it: at most nine significant digits, so
/// that a size worked out from others (20.000000000000004) reads as the
/// size it is.
fn short(value: f64) -> String {
    if !value.is_finite() || value == 0.0 {
        return value.to_string();
    }
    let magnitude = value.abs().plog10().floor();
    // Bounded by the clamp: 0 to 15 decimals.
    let decimals = (8.0 - magnitude).clamp(0.0, 15.0) as usize;
    let text = format!("{value:.decimals$}");
    if text.contains('.') {
        text.trim_end_matches('0').trim_end_matches('.').to_string()
    } else {
        text
    }
}

/// What [`KernelError::PinchedOnAxis`] says, the curves named by `named`
/// and the hole, where one of them is, by `hole` (the kernel's numbers, or
/// the sketch's names).
pub fn pinched_on_axis(
    named: &str,
    hole: Option<&str>,
    at: f64,
    apart: f64,
    tolerance: f64,
) -> String {
    let apart = if apart > 0.0 {
        format!("{} apart along it", short(apart))
    } else {
        "together".to_string()
    };
    let moved = match hole {
        Some(hole) => format!("the hole ({hole})"),
        None => "one of them".to_string(),
    };
    format!(
        "{named} are each within the tolerance ({}) of the axis, {apart} at {} along it: the revolve puts both on the axis there, which joins the two outlines of one region and pinches the region between them to nothing; move {moved} clear of the axis by more than {}",
        short(tolerance),
        short(at),
        short(tolerance)
    )
}

/// A number as a message to a person says it (see `short`): at most nine
/// significant digits, so 0.7999999999999998 reads 0.8.
pub fn short_number(value: f64) -> String {
    short(value)
}

/// The largest value that fits, for reading: six significant digits, cut
/// towards zero so what is shown still fits (4.99999 rather than
/// 4.999996662139893). The one rule for every value a message offers as
/// fitting. Noise of the last bits is not cut down to the digit below: a
/// value within a millionth of the sixth digit of the next one up (a
/// size worked out across a rounded corner as 0.7999999999999987) is that
/// one (0.8), some 1e-12 of it, far within any tolerance. Scaled by an
/// exact power of ten, so the value reads as its digits at every size
/// (32778300000, not 32778399999.999996). Not finite, zero, or beyond
/// ten to the ±300: the value itself.
pub fn fits_shown(largest: f64) -> f64 {
    six_digits(largest, false)
}

/// `value` cut towards zero to `digits` significant digits (one to
/// seventeen), as the decimal number of those digits: what [`fits_shown`]
/// does at six digits, at any number of them and without its rule for the
/// last bits' noise, so what comes out is never beyond `value`. For a
/// size that built just below the size asked ([`Shown::Hair`]): cut to the
/// digits it takes to read apart from the size asked, it lies on the side
/// away from that size. Not finite or zero: the value itself.
pub fn cut_below(value: f64, digits: usize) -> f64 {
    if !value.is_finite() || value == 0.0 {
        return value;
    }
    let places = digits.clamp(1, 17) - 1;
    let size = value.abs();
    let text = format!("{size:.places$e}");
    let Ok(nearest) = text.parse::<f64>() else {
        return value;
    };
    if nearest <= size {
        return nearest.copysign(value);
    }
    // Rounded up: one unit of the last digit less, from the digits as a
    // whole number (below 1e17, so exact in a `u64`).
    let Some((mantissa, exponent)) = text.split_once('e') else {
        return value;
    };
    let whole: Option<u64> = mantissa.replace('.', "").parse().ok();
    let power: Option<i64> = exponent.parse().ok();
    let (Some(whole), Some(power), Ok(shift)) = (whole, power, i64::try_from(places)) else {
        return value;
    };
    // Rounded up to a power of ten (0.99999996 to 1.00000): the number
    // below is all nines, one digit further on (0.999999).
    let carried = u32::try_from(places)
        .ok()
        .and_then(|places| 10_u64.checked_pow(places))
        == Some(whole);
    let lower = if carried {
        format!(
            "{}e{}",
            whole.saturating_mul(10).saturating_sub(1),
            power.saturating_sub(shift).saturating_sub(1)
        )
    } else {
        format!(
            "{}e{}",
            whole.saturating_sub(1),
            power.saturating_sub(shift)
        )
    };
    match lower.parse::<f64>() {
        Ok(cut) if cut <= size => cut.copysign(value),
        _ => value,
    }
}

/// The most a value comes to, for reading: six significant digits, taken
/// away from zero so what is shown is at least the value (0.793841 for
/// 0.7938403), as [`fits_shown`] cuts towards zero; noise of the last
/// bits is not taken up to the digit above. Not finite, zero, or beyond
/// ten to the ±300: the value itself.
pub fn most_shown(value: f64) -> f64 {
    six_digits(value, true)
}

/// [`most_shown`] as a message says it.
pub fn most_number(value: f64) -> String {
    most_shown(value).to_string()
}

/// `value` to six significant digits: cut towards zero, or taken away from
/// it (`up`), the last bits' noise (a millionth of the sixth digit) aside.
fn six_digits(value: f64, up: bool) -> f64 {
    if !value.is_finite() || value == 0.0 {
        return value;
    }
    let size = value.abs();
    // The power of ten that puts the size in [1e5, 1e6): its logarithm,
    // corrected by one either way where the logarithm rounds.
    let guess = size.plog10().floor();
    if !guess.is_finite() || guess.abs() > 300.0 {
        return value;
    }
    // Bounded by the check above.
    let mut shift = 5 - guess as i32;
    for _ in 0..3 {
        let scaled = scale_by_ten(size, shift);
        if scaled < 1e5 {
            shift += 1;
        } else if scaled >= 1e6 {
            shift -= 1;
        } else {
            break;
        }
    }
    let scaled = scale_by_ten(size, shift);
    if !(1e5..1e6).contains(&scaled) {
        return value;
    }
    // In millionths of the sixth digit: below 1e12, an exact integer.
    let millionths = (scaled * 1e6).round();
    // Bounded: [1e11, 1e12] by the check above.
    let whole = millionths as u64;
    let digits = if up {
        whole.div_ceil(1_000_000)
    } else {
        whole / 1_000_000
    } as f64;
    let shown = scale_by_ten(digits, -shift);
    if shown.is_finite() {
        shown.copysign(value)
    } else {
        value
    }
}

/// `value` times ten to the `power`, by an exact power of ten (exact up to
/// 1e22), so that whole digits come out as the decimal they are.
fn scale_by_ten(value: f64, power: i32) -> f64 {
    let mut ten = 1.0_f64;
    for _ in 0..power.unsigned_abs().min(400) {
        ten *= 10.0;
    }
    if power >= 0 { value * ten } else { value / ten }
}

/// [`fits_shown`] as a message says it.
pub fn fits_number(largest: f64) -> String {
    fits_shown(largest).to_string()
}

/// The words in which a blend's refusal speaks of the face it carries
/// where it names that face inside its sentence
/// ([`KernelError::Fillet`], [`KernelError::Chamfer`]: "the fillet is too
/// wide for the face at one end of this edge: that face is narrower
/// …"). A message that has the face's name puts it there, "the face F at
/// one end of this edge", instead of after the sentence, where "(the face
/// F)" reads as part of what was said last.
pub const FACE_AT_END: &str = "the face at one end of this edge";

/// The words in which a blend's refusal speaks of the edge its edge goes
/// on in smoothly where that edge is not selected ([`KernelError::Fillet`],
/// [`KernelError::Chamfer`]: "the fillet cannot stop where this edge goes
/// on smoothly into an edge that is not selected: …"). A message that can
/// name the edge (`fillet::goes_on_into` finds it) puts "the edge between
/// F and G, which is not selected" in their place.
pub const GOES_ON_INTO: &str = "an edge that is not selected";

/// What [`KernelError::BlendUnsearched`] adds to the refusal it holds.
pub const UNSEARCHED: &str =
    "what size would fit was not found: the search for it was stopped at its bound on work";

/// What [`KernelError::FilletNearAxis`] says, its sizes followed by
/// `unit` (" mm"; empty for numbers alone).
pub fn near_axis_text(radius: f64, below: f64, own: f64, unit: &str) -> String {
    format!(
        "with a radius of {}{unit} the fillet's border on the face across the rim would be a \
         circle so close round the rim's axis that all it leaves inside lies within sixteen \
         times the tolerance of the ball itself, which is not built; a radius up to \
         {below}{unit} keeps the border clear of the axis, and exactly {own}{unit} puts the \
         ball's centre on the axis (the fillet is then a piece of a ball, as along an earlier \
         round of that radius)",
        short(radius),
        below = fits_number(below),
        own = short(own)
    )
}

/// A place as a message says it: its three coordinates to six
/// significant digits of the largest of them (a place is known to about
/// the tolerance, and a coordinate that is rounding noise beside the
/// others reads 0), followed by `unit`.
pub fn place_text(at: craft3d_math::Vec3, unit: &str) -> String {
    let largest = at.x.abs().max(at.y.abs()).max(at.z.abs());
    let magnitude = if largest.is_finite() && largest > 0.0 {
        largest.plog10().floor()
    } else {
        0.0
    };
    // Bounded by the clamp: 0 to 15 decimals.
    let decimals = (5.0 - magnitude).clamp(0.0, 15.0) as usize;
    let one = |value: f64| {
        let text = format!("{value:.decimals$}");
        let text = if text.contains('.') {
            text.trim_end_matches('0').trim_end_matches('.').to_string()
        } else {
            text
        };
        if text == "-0" { "0".to_string() } else { text }
    };
    format!("({}, {}, {}){unit}", one(at.x), one(at.y), one(at.z))
}

/// What [`KernelError::FilletFade`] says, its sizes followed by `unit`
/// (" mm"; empty for numbers alone).
pub fn fillet_fade_text(fault: fillet::FadeFault, unit: &str) -> String {
    match fault {
        fillet::FadeFault::TooShort {
            change,
            over,
            least,
        } => format!(
            "the radius changes too fast along the edge: by {}{unit} over a length of {}{unit}. A fade has to be at least as long as the radius changes over it (and longer than the tolerance tells from nothing), so that the radius changes at most three times as fast as the length along the edge where it is steepest; faster, the fillet face's borders lie down along its sections and the face can no longer be measured or meshed: give an over of at least {}{unit}, or a smaller change of the radius",
            short(change),
            short(over),
            fits_at_least(least)
        ),
        fillet::FadeFault::BackTooSmall { back, least } => format!(
            "the fillet is to end in a point {}{unit} short of the end of the edge, which is not more than the tolerance tells from the end itself: give a back of more than {}{unit} (16 tolerances), or none, which ends the fillet in the edge's own vertex",
            small(back),
            short(least)
        ),
        fillet::FadeFault::BackNotATip { back, to } => format!(
            "the fade is to end {}{unit} short of the end of the edge, but it runs to a radius of {}{unit}: only a fade to nothing (a tip) ends short of the end; give no back, or a fade to nothing",
            small(back),
            short(to)
        ),
        fillet::FadeFault::CurvatureJump { at } => format!(
            "the edge's curvature jumps at {} (its curve has only a continuous tangent there, and turns markedly tighter on one side than on the other), a place the fillet runs through: a fillet whose radius varies is not built across such a place yet (its sections bunch up there, and where the radius is changing the face would crease across it); end the fillet in a point before that place, or draw the edge so that its curvature runs on smoothly (one curve, not pieces that are only tangent)",
            place_text(at, unit)
        ),
        fillet::FadeFault::TurnsBack { at, radius } => format!(
            "the fillet face would turn back on itself at {}, where the rolling ball has a radius of {}{unit}: the radius is too large there, or changes too fast, for how the edge and the faces turn (the sections across the edge would run into each other); give a smaller radius, a longer fade so that the radius has fallen further by there, or end the fillet further from that place",
            place_text(at, unit),
            short(radius)
        ),
        fillet::FadeFault::EndTooSmall { to, least } => format!(
            "the radius at the end of the fade, {}{unit}, is not more than the tolerance tells from nothing: an end radius has to be more than {}{unit} (16 tolerances), as a fillet's radius has",
            small(to),
            short(least)
        ),
        fillet::FadeFault::NoBall { at, before } => format!(
            "no ball touching both faces was found past {}, {}{unit} along the edge before the point the fillet is to end in: the faces there come together too tightly, turn too sharply under the ball, or fold (as the two halves of a hull do at its forefoot); end the fillet before that place (a back larger by {}{unit}), or fade over a longer length",
            place_text(at, unit),
            short(before),
            fits_at_least(before)
        ),
    }
}

/// A size that may be very small, as a message gives it: as [`short`]
/// does down to a billionth, in powers of ten below (so that 5e-324 is
/// not read as nothing).
fn small(value: f64) -> String {
    if value != 0.0 && value.abs() < 1e-9 {
        format!("{value:e}")
    } else {
        short(value)
    }
}

/// A least size as a message gives it: to six significant digits, rounded
/// up, so that the number given is itself enough.
fn fits_at_least(value: f64) -> String {
    if !(value.is_finite() && value > 0.0) {
        return short(value);
    }
    let magnitude = value.plog10().floor();
    let step = 10f64.ppowf(magnitude - 5.0);
    let up = (value / step - 1e-9).ceil() * step;
    short(up)
}

/// What [`KernelError::FilletPinched`] says, its place followed by `unit`
/// (" mm"; empty for numbers alone): for the kernel's own text and for the
/// document's, which names the unit (as [`spindle_text`] is).
pub fn fillet_pinched_text(
    at: craft3d_math::Vec3,
    why: FilletPinch,
    places: usize,
    unit: &str,
) -> String {
    let place = place_text(at, unit);
    let more = if places > 1 {
        format!(" (the first of {places} such places along the edge)")
    } else {
        String::new()
    };
    let not_built = "a fillet that ends before such a place and goes on after it is not built yet";
    match why {
        FilletPinch::Tangent => format!(
            "the two faces become tangent at {place}, a place inside the edge, and make an \
             angle on both sides of it{more}: the rolling ball has no corner to round there \
             and the fillet face would be pinched to a point; {not_built}, so this edge cannot \
             be rounded as it is"
        ),
        FilletPinch::Flips => format!(
            "the edge is convex on one side of {place} and concave on the other, and its two \
             faces are tangent there, a place inside the edge{more}: the fillet would have no \
             width there (it rounds the edge off on one side and fills it on the other), \
             whatever the radius; {not_built}, so this edge cannot be rounded as it is"
        ),
    }
}

impl From<GeomError> for KernelError {
    fn from(e: GeomError) -> Self {
        KernelError::Geometry(e)
    }
}
