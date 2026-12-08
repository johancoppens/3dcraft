//! Chamfers: an edge of a solid replaced by a flat or conical face. The
//! two faces next to the edge are cut back by a distance each, measured
//! along the face and at right angles to the edge, and the new face joins
//! the two cut lines. A convex edge loses material, a concave edge gains
//! it.
//!
//! The method (a tool per edge and the boolean), where an edge ends, the
//! flat corner where three chamfers meet and the check that no wrong
//! solid is returned are described in [`crate::blend`], which chamfers
//! and fillets share.

use crate::KernelError;
use crate::blend::{self, BlendError, Blended, Face, Kind, Request, Size};
use craft3d_math::Tolerance;
use craft3d_topo::{Body, EdgeId, FaceId, VertexId};

pub use crate::blend::{goes_on_into, tangent_chain};

/// Most edges one chamfer takes.
pub const MAX_CHAMFER_EDGES: usize = blend::MAX_EDGES;

/// How far back the two faces of an edge are cut.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ChamferSize {
    /// `first` along the first face, `second` along the other.
    Distances { first: f64, second: f64 },
    /// `distance` along the first face; the chamfer face leaves that face
    /// at `angle` (radians, between the first face and the chamfer face,
    /// measured inside the corner that is cut away or filled, in the plane
    /// across the edge from the first face's trace at the cut line). Where
    /// the angle between the faces changes along the edge, the cut along
    /// the second face moves with it.
    DistanceAngle { distance: f64, angle: f64 },
}

/// One edge to chamfer.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChamferEdge {
    pub edge: EdgeId,
    /// Which of the two faces of the edge the first distance is measured
    /// along.
    pub first: FaceId,
    pub size: ChamferSize,
}

/// Where a face of a chamfered body came from.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ChamferFace {
    /// A face of the body, cut back or grown: the faces of the body it is
    /// made of (more than one when the chamfer left faces on one surface
    /// that are one face now), in ascending order.
    Kept(Vec<FaceId>),
    /// The chamfer face of the edges with these indices in the request
    /// (more than one when chamfer faces in one plane became one face).
    Chamfer(Vec<usize>),
    /// The corner face at a vertex of the body where three chamfers meet.
    Corner(VertexId),
}

/// A chamfered body and where each of its entities came from:
/// `faces[i]` belongs to `FaceId(i)` of `body`, and so on. An edge or a
/// vertex has the id it had in the body when it is one of that body.
#[derive(Clone, Debug, PartialEq)]
pub struct ChamferResult {
    pub body: Body,
    pub faces: Vec<ChamferFace>,
    pub edges: Vec<Option<EdgeId>>,
    pub vertices: Vec<Option<VertexId>>,
}

/// A blend's refusal in the words of a chamfer.
pub(crate) fn said(error: BlendError) -> KernelError {
    match error {
        BlendError::Unsearched(inner) => KernelError::BlendUnsearched {
            error: Box::new(said(*inner)),
        },
        BlendError::Kernel(error) => error,
        BlendError::TooLarge {
            edge,
            face,
            size,
            largest,
            shown,
        } => KernelError::ChamferTooLarge {
            edge,
            face,
            distance: size,
            largest,
            shown,
        },
        BlendError::Refused { edge, face, reason } => KernelError::Chamfer {
            edge,
            face,
            reason: reason.text(Kind::Chamfer),
        },
        // A chamfer has no ball; said as the edge it does not take.
        BlendError::NearAxis { edge, .. } => KernelError::Chamfer {
            edge: Some(edge),
            face: None,
            reason: crate::blend::Reason::NearAxis.text(Kind::Chamfer),
        },
        BlendError::Boolean {
            edge,
            error,
            smaller_fails,
        } => KernelError::ChamferBoolean {
            edge,
            error,
            smaller_fails,
        },
        // The boolean's invalid body, where no size found fits: its
        // refusal.
        BlendError::Invalid { edge, error } => KernelError::ChamferBoolean {
            edge,
            error,
            smaller_fails: false,
        },
        // A chamfer meets it only for the middle of its edge.
        BlendError::Pinched { edge, .. } => KernelError::Chamfer {
            edge: Some(edge),
            face: None,
            reason: crate::blend::Reason::MiddleTangent.text(Kind::Chamfer),
        },
        // A chamfer has no radius to vary: never met.
        BlendError::Fade { edge, .. } => KernelError::Chamfer {
            edge: Some(edge),
            face: None,
            reason: crate::blend::Reason::KindLaw.text(Kind::Chamfer),
        },
    }
}

/// Chamfers `edges` of the solid `body`.
///
/// The result has passed `craft3d_topo::check` with `tolerance` and is
/// reported with the source of every face, edge and vertex. See
/// [`crate::blend`] for the method, for what the corner is where
/// chamfers meet, and for what is refused.
///
/// **Errors.** [`KernelError::ChamferTooLarge`] for a distance that does
/// not fit along a face, with the edge, the face and the distance from
/// which none fits, as shown (worked out, or built up to the distance
/// asked: [`crate::Shown`]); [`KernelError::Chamfer`] for an edge that cannot be
/// chamfered or is not built yet, and for a result that is not a chamfer;
/// [`KernelError::ChamferBoolean`] when the boolean refuses a tool, with
/// the edge and the boolean's own error.
pub fn chamfer(
    body: &Body,
    edges: &[ChamferEdge],
    tolerance: &Tolerance,
) -> Result<ChamferResult, KernelError> {
    chamfer_capped(body, edges, tolerance, None)
}

/// [`chamfer`] held to the document's cap on an entity's own tolerance
/// (`loosest`; `None` for the default, `topo::DEFAULT_LOOSEST` times the
/// linear tolerance): a body with loose entities above it is refused.
///
/// No second try is made here: a refusal is the first try's (the second
/// try needs the caller's test of its body, [`chamfer_snapping`]).
pub fn chamfer_capped(
    body: &Body,
    edges: &[ChamferEdge],
    tolerance: &Tolerance,
    loosest: Option<f64>,
) -> Result<ChamferResult, KernelError> {
    chamfer_held(body, edges, tolerance, loosest, None)
}

/// [`chamfer_capped`] with the second try (tolerant modelling's stage 3, the
/// developer's decision of 2026-12-01). A body without loose entities
/// whose chamfer is refused only because the boolean that cuts a tool in
/// was refused at the edge of tolerance is tried once more with that
/// boolean at four times the tolerance (at most the cap;
/// `loose_op::run_snapping`). What that builds may have loose entities
/// (`Body::tolerances`), each measured, at most at four times the
/// tolerance and never above the cap; it is returned only when it passes
/// the check at the document's tolerance with what it carries and
/// `sound` ([`crate::Sound`]: free of self-intersection, as the deep check
/// tells it), and otherwise the first refusal is returned, word for word.
/// Whatever is built without the second try is bit for bit what
/// [`chamfer_capped`] builds.
pub fn chamfer_snapping(
    body: &Body,
    edges: &[ChamferEdge],
    tolerance: &Tolerance,
    loosest: Option<f64>,
    sound: crate::Sound<'_>,
) -> Result<ChamferResult, KernelError> {
    chamfer_held(body, edges, tolerance, loosest, Some(sound))
}

/// [`chamfer_capped`], or with `sound` [`chamfer_snapping`].
fn chamfer_held(
    body: &Body,
    edges: &[ChamferEdge],
    tolerance: &Tolerance,
    loosest: Option<f64>,
    sound: Option<crate::Sound<'_>>,
) -> Result<ChamferResult, KernelError> {
    crate::loose_op::run_snapping(
        "chamfer",
        body,
        tolerance,
        loosest,
        sound,
        |at, snap| chamfer_at(body, edges, at, snap),
        |r| {
            let sources = crate::loose_op::Sources {
                faces: r
                    .faces
                    .iter()
                    .map(|f| match f {
                        ChamferFace::Kept(kept) if kept.len() == 1 => kept.first().copied(),
                        _ => None,
                    })
                    .collect(),
                edges: r.edges.clone(),
                vertices: r.vertices.clone(),
            };
            (&mut r.body, sources)
        },
    )
}

/// The operation itself, at the tolerance given.
fn chamfer_at(
    body: &Body,
    edges: &[ChamferEdge],
    tolerance: &Tolerance,
    snap: Option<crate::loose_op::Snap>,
) -> Result<ChamferResult, KernelError> {
    let requests: Vec<Request> = edges
        .iter()
        .map(|e| Request {
            edge: e.edge,
            first: Some(e.first),
            size: Size::Chamfer(e.size),
        })
        .collect();
    let Blended {
        body,
        faces,
        edges,
        vertices,
    } = blend::blend(body, &requests, tolerance, snap).map_err(said)?;
    let faces = faces
        .into_iter()
        .map(|face| match face {
            Face::Kept(faces) => ChamferFace::Kept(faces),
            Face::Blend(edges) => ChamferFace::Chamfer(edges),
            Face::Corner(vertex) => ChamferFace::Corner(vertex),
        })
        .collect();
    Ok(ChamferResult {
        body,
        faces,
        edges,
        vertices,
    })
}
