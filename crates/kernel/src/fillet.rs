//! Fillets: an edge of a solid replaced by the face a ball of the radius
//! touches as it rolls along the edge in contact with both faces. The new
//! face is tangent to both. A convex edge loses material (a round), a
//! concave edge gains it. The radius is one all along ([`fillet`]) or
//! varies along the edge by a law ([`fillet_by_law`], [`RadiusLaw`]).
//!
//! Along a straight edge between two planes the face is a piece of a
//! cylinder of the radius, whose axis runs parallel to the edge at the
//! radius from both planes; along a circular edge between a plane, a
//! cylinder or a cone about the circle's axis it is a piece of a torus
//! whose tube has the radius. Where three straight filleted edges of one
//! radius meet, the corner is a piece of the ball itself.
//!
//! The method (a tool per edge and the boolean), where an edge ends,
//! corners and the check that no wrong solid is returned are described in
//! [`crate::blend`], which fillets and chamfers share.

use crate::KernelError;
use crate::blend::{self, BlendError, Blended, Face, Kind, Request, Size};
use craft3d_math::Tolerance;
use craft3d_topo::{Body, EdgeId, FaceId, VertexId};

pub use crate::blend::law::{Fade, FadeFault, RadiusLaw};
pub use crate::blend::{goes_on_into, tangent_chain};

/// Most edges one fillet takes.
pub const MAX_FILLET_EDGES: usize = blend::MAX_EDGES;

/// One edge to fillet.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FilletEdge {
    pub edge: EdgeId,
    pub radius: f64,
}

/// One edge to fillet with a radius that may vary along it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FilletLawEdge {
    pub edge: EdgeId,
    pub law: RadiusLaw,
}

/// Where a face of a filleted body came from.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FilletFace {
    /// A face of the body, cut back or grown: the faces of the body it is
    /// made of (more than one when the fillet left faces on one surface
    /// that are one face now), in ascending order.
    Kept(Vec<FaceId>),
    /// The fillet face of the edges with these indices in the request
    /// (more than one when fillet faces on one surface became one face).
    Fillet(Vec<usize>),
    /// The piece of a ball at a vertex of the body where three fillets
    /// meet.
    Corner(VertexId),
}

/// A filleted body and where each of its entities came from: `faces[i]`
/// belongs to `FaceId(i)` of `body`, and so on. An edge or a vertex has
/// the id it had in the body when it is one of that body.
#[derive(Clone, Debug, PartialEq)]
pub struct FilletResult {
    pub body: Body,
    pub faces: Vec<FilletFace>,
    pub edges: Vec<Option<EdgeId>>,
    pub vertices: Vec<Option<VertexId>>,
}

/// A blend's refusal in the words of a fillet.
fn said(error: BlendError) -> KernelError {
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
        } => KernelError::FilletTooLarge {
            edge,
            face,
            radius: size,
            largest,
            shown,
        },
        BlendError::Refused { edge, face, reason } => KernelError::Fillet {
            edge,
            face,
            reason: reason.text(Kind::Fillet),
        },
        BlendError::NearAxis {
            edge,
            radius,
            below,
            own,
        } => KernelError::FilletNearAxis {
            edge,
            radius,
            below,
            own,
        },
        BlendError::Boolean {
            edge,
            error,
            smaller_fails,
        } => KernelError::FilletBoolean {
            edge,
            error,
            smaller_fails,
        },
        // The boolean's invalid body, where no size found fits: its
        // refusal.
        BlendError::Invalid { edge, error } => KernelError::FilletBoolean {
            edge,
            error,
            smaller_fails: false,
        },
        BlendError::Fade { edge, fault } => KernelError::FilletFade { edge, fault },
        BlendError::Pinched { edge, pinch } => KernelError::FilletPinched {
            edge,
            at: pinch.at,
            why: pinch.why,
            places: pinch.places,
        },
    }
}

/// Fillets `edges` of the solid `body`, each with its radius.
///
/// The result has passed `craft3d_topo::check` with `tolerance`, every
/// fillet face in it is tangent to both neighbours of its edge within
/// `tolerance.angular`, and it is reported with the source of every face,
/// edge and vertex. See [`crate::blend`] for the method, for corners, and
/// for what is refused.
///
/// **Errors.** [`KernelError::FilletTooLarge`] for a radius that does not
/// fit beside a face, with the edge, the face and the radius from which
/// none fits, as shown (worked out, or built up to the radius asked:
/// [`crate::Shown`]); [`KernelError::Fillet`] for an edge that cannot be filleted
/// or is not built yet, for a corner that is not built, and for a result
/// that is not a fillet; [`KernelError::FilletBoolean`] when the boolean
/// refuses a tool, with the edge and the boolean's own error.
pub fn fillet(
    body: &Body,
    edges: &[FilletEdge],
    tolerance: &Tolerance,
) -> Result<FilletResult, KernelError> {
    fillet_capped(body, edges, tolerance, None)
}

/// [`fillet`] held to the document's cap on an entity's own tolerance
/// (`loosest`; `None` for the default, `topo::DEFAULT_LOOSEST` times the
/// linear tolerance): a body with loose entities above it is refused.
///
/// No second try is made here: a refusal is the first try's (the second
/// try needs the caller's test of its body, [`fillet_snapping`]).
pub fn fillet_capped(
    body: &Body,
    edges: &[FilletEdge],
    tolerance: &Tolerance,
    loosest: Option<f64>,
) -> Result<FilletResult, KernelError> {
    fillet_held(body, edges, tolerance, loosest, None)
}

/// [`fillet_capped`] with the second try (tolerant modelling's stage 3, the
/// developer's decision of 2026-12-01). A body without loose entities
/// whose fillet is refused only because the boolean that cuts a tool in
/// was refused at the edge of tolerance is tried once more with that
/// boolean at four times the tolerance (at most the cap;
/// `loose_op::run_snapping`). What that builds may have loose entities
/// (`Body::tolerances`), each measured, at most at four times the
/// tolerance and never above the cap; it is returned only when it passes
/// the check at the document's tolerance with what it carries and
/// `sound` ([`crate::Sound`]: free of self-intersection, as the deep check
/// tells it), and otherwise the first refusal is returned, word for word.
/// Whatever is built without the second try is bit for bit what
/// [`fillet_capped`] builds.
pub fn fillet_snapping(
    body: &Body,
    edges: &[FilletEdge],
    tolerance: &Tolerance,
    loosest: Option<f64>,
    sound: crate::Sound<'_>,
) -> Result<FilletResult, KernelError> {
    fillet_held(body, edges, tolerance, loosest, Some(sound))
}

/// [`fillet_capped`], or with `sound` [`fillet_snapping`].
fn fillet_held(
    body: &Body,
    edges: &[FilletEdge],
    tolerance: &Tolerance,
    loosest: Option<f64>,
    sound: Option<crate::Sound<'_>>,
) -> Result<FilletResult, KernelError> {
    crate::loose_op::run_snapping(
        "fillet",
        body,
        tolerance,
        loosest,
        sound,
        |at, snap| fillet_at(body, edges, at, snap),
        loose_sources,
    )
}

/// Fillets `edges` of the solid `body`, each with its radius as a law
/// along the edge ([`RadiusLaw`]): one radius along it, running to another
/// at an end that has a [`Fade`], over the fade's length along the edge.
/// A fade to nothing ([`Fade::tip`]) ends the fillet in a point: the face
/// closes in a vertex on the edge, at the edge's end or `back` short of
/// it, tangent to both faces all the way, and the edge beyond that vertex
/// and whatever meets the edge's end stay as they are. Such an end asks
/// nothing of the vertex there: the edge may run on into another edge
/// between the same two faces, or end where four or more faces meet.
///
/// An edge whose law is one radius all along is filleted as [`fillet`]
/// fillets it. An edge whose radius varies is built in place by the
/// rolling ball whose radius is the law's in each plane across the edge:
/// the fillet face is the arcs between the points where those balls touch
/// the two faces, tangent to both faces along its borders. It is built
/// along an open edge on its own whose ends are corners of exactly three
/// faces or tips; round a closed edge, in a chain, where another requested edge
/// ends in one of its vertices and where its border would cross a smooth
/// edge of a face beside it, it is refused ([`KernelError::Fillet`]).
///
/// A fade has to be at least as long as the radius changes over it, and
/// its end radius and its length more than 16 tolerances: a radius that
/// changes faster gives a face that cannot be measured or meshed, and is
/// refused with the least length that is built
/// ([`KernelError::FilletFade`]).
///
/// **Errors.** Those of [`fillet`], [`KernelError::FilletFade`], and [`KernelError::InvalidSize`] for
/// a radius or a length in a law that is not a size (finite and above
/// zero; a fade's `to` may be zero, a tip, and only then its `back` more
/// than zero).
pub fn fillet_by_law(
    body: &Body,
    edges: &[FilletLawEdge],
    tolerance: &Tolerance,
) -> Result<FilletResult, KernelError> {
    fillet_by_law_capped(body, edges, tolerance, None)
}

/// [`fillet_by_law`] held to the document's cap on an entity's own
/// tolerance, as [`fillet_capped`] is.
pub fn fillet_by_law_capped(
    body: &Body,
    edges: &[FilletLawEdge],
    tolerance: &Tolerance,
    loosest: Option<f64>,
) -> Result<FilletResult, KernelError> {
    fillet_by_law_held(body, edges, tolerance, loosest, None)
}

/// [`fillet_by_law_capped`] with the second try, as [`fillet_snapping`]
/// has it.
pub fn fillet_by_law_snapping(
    body: &Body,
    edges: &[FilletLawEdge],
    tolerance: &Tolerance,
    loosest: Option<f64>,
    sound: crate::Sound<'_>,
) -> Result<FilletResult, KernelError> {
    fillet_by_law_held(body, edges, tolerance, loosest, Some(sound))
}

/// [`fillet_by_law_capped`], or with `sound` [`fillet_by_law_snapping`].
fn fillet_by_law_held(
    body: &Body,
    edges: &[FilletLawEdge],
    tolerance: &Tolerance,
    loosest: Option<f64>,
    sound: Option<crate::Sound<'_>>,
) -> Result<FilletResult, KernelError> {
    let mut requests = Vec::with_capacity(edges.len());
    for e in edges {
        let law = e.law.checked()?;
        // A fade is held to what a fade may be also where it changes
        // nothing (its length against the edge's and the tolerance).
        if law.fades.iter().any(Option::is_some)
            && let Some(data) = body.edge(e.edge)
        {
            blend::law::Along::new(law, e.edge, &data.curve, data.range, tolerance.linear)
                .map_err(said)?;
        }
        requests.push(Request {
            edge: e.edge,
            first: None,
            // One radius all along is the fillet of that radius, built as
            // every such fillet is.
            size: if law.is_constant() {
                Size::Radius(law.radius)
            } else {
                Size::Law(law)
            },
        });
    }
    crate::loose_op::run_snapping(
        "fillet",
        body,
        tolerance,
        loosest,
        sound,
        |at, snap| fillet_requests(body, &requests, at, snap),
        loose_sources,
    )
}

/// The length of the edge `edge` of `body` along its curve, as a radius
/// law measures it ([`RadiusLaw`]: a fade's `over` and `back` are lengths
/// along the edge, and together no longer than this), at the linear
/// tolerance `tolerance`. `None` when the body has no such edge or its
/// length cannot be had.
pub fn law_length(body: &Body, edge: EdgeId, tolerance: f64) -> Option<f64> {
    let data = body.edge(edge)?;
    blend::law::Along::new(
        RadiusLaw::constant(1.0),
        edge,
        &data.curve,
        data.range,
        tolerance,
    )
    .ok()
    .map(|along| along.length())
}

/// Where [`fillet_by_law`] ends the fillet of `edge` of `body` in a point
/// at the end `end` of the edge (0: its start, 1: its end) by the law
/// `law`: the point of the edge `back` short of that end along it, when
/// the fade there runs to nothing ([`Fade::tip`]). `None` without such a
/// fade, and when the law is refused along the edge.
pub fn tip_point(
    body: &Body,
    edge: EdgeId,
    law: RadiusLaw,
    end: usize,
    tolerance: f64,
) -> Option<craft3d_math::Vec3> {
    let data = body.edge(edge)?;
    let along = blend::law::Along::new(law, edge, &data.curve, data.range, tolerance).ok()?;
    let s = along.tip(end)?;
    let (t0, t1) = data.range;
    let point = data.curve.eval(t0 + s * (t1 - t0));
    point.is_finite().then_some(point)
}

/// What `loose_op` needs of a result: its body and where its entities
/// came from.
fn loose_sources(r: &mut FilletResult) -> (&mut Body, crate::loose_op::Sources) {
    let sources = crate::loose_op::Sources {
        faces: r
            .faces
            .iter()
            .map(|f| match f {
                FilletFace::Kept(kept) if kept.len() == 1 => kept.first().copied(),
                _ => None,
            })
            .collect(),
        edges: r.edges.clone(),
        vertices: r.vertices.clone(),
    };
    (&mut r.body, sources)
}

/// The operation itself, at the tolerance given.
fn fillet_at(
    body: &Body,
    edges: &[FilletEdge],
    tolerance: &Tolerance,
    snap: Option<crate::loose_op::Snap>,
) -> Result<FilletResult, KernelError> {
    let requests: Vec<Request> = edges
        .iter()
        .map(|e| Request {
            edge: e.edge,
            first: None,
            size: Size::Radius(e.radius),
        })
        .collect();
    fillet_requests(body, &requests, tolerance, snap)
}

/// The requests blended, in the words of a fillet.
fn fillet_requests(
    body: &Body,
    requests: &[Request],
    tolerance: &Tolerance,
    snap: Option<crate::loose_op::Snap>,
) -> Result<FilletResult, KernelError> {
    let Blended {
        body,
        faces,
        edges,
        vertices,
    } = blend::blend(body, requests, tolerance, snap).map_err(said)?;
    let faces = faces
        .into_iter()
        .map(|face| match face {
            Face::Kept(faces) => FilletFace::Kept(faces),
            Face::Blend(edges) => FilletFace::Fillet(edges),
            Face::Corner(vertex) => FilletFace::Corner(vertex),
        })
        .collect();
    Ok(FilletResult {
        body,
        faces,
        edges,
        vertices,
    })
}
