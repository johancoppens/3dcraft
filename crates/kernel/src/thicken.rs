//! Thicken: faces of a solid given a thickness, as a solid of their own.
//!
//! What is thickened is a set of faces of a solid (faces of a sheet, or
//! faces that end on rims of their own with joints to other plates, are
//! [`crate::plate`]'s): the layer
//! between those faces and the same faces moved along their normals by
//! the thickness, outside the solid (away from the material), inside it,
//! or half on each side. At its rim the layer is bounded by the faces
//! round the set, continued as [`crate::offset_face`] continues them: a
//! block's top thickened outward is a plate on it with the block's sides
//! carried up, the wall of a rod thickened is a tube as long as the rod,
//! the slanted top of a frustum thickened inward is a cap whose rim lies
//! in the slanted sides.
//!
//! **Method.** Two bodies made by the offset: the solid with the faces
//! moved outward by the part of the thickness that lies outside (the
//! solid itself when none does), and the solid with them moved inward by
//! the rest (the solid itself when none does). The layer is the first
//! less the second ([`crate::boolean`]): every face of it is a piece of a
//! face of one of the two, so a face of the layer is the face of the
//! solid it lies on or along ([`Skin::Outer`], from the first body) or
//! lies on the inside of ([`Skin::Inner`], from the second). Faces of the
//! set appear in both skins: the far side and the near side of the
//! layer.
//!
//! **Never a wrong solid.** A thickness at which a face of either body
//! vanishes is refused with the face or the edge and the largest that
//! fits; after the boolean every face of the set must be there on both
//! sides of the layer, or the layer is refused with that face.

use crate::KernelError;
use crate::boolean::{BooleanOp, BooleanOptions, EdgeSource, VertexSource};
use crate::offset_face::{Blends, FaceOffset, offset_for_known, refuse, usable};
use crate::shell::{Shelled, Skin};
use craft3d_math::Tolerance;
use craft3d_topo::{Body, FaceId};

const OPERATION: &str = "thicken";

/// Where the layer lies against the faces.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    /// Outside the solid: on the faces, away from the material.
    Outside,
    /// Inside the solid: under the faces, in the material.
    Inside,
    /// Half of the thickness on each side.
    Both,
}

/// The solid with `faces` moved along their normals by `distance`
/// (outward positive), or the solid itself for no distance; `taken_from`
/// the solid it is taken from, where it is the layer's inner body
/// (`tweak::Role`).
fn moved(
    body: &Body,
    faces: &[FaceId],
    distance: f64,
    blends: &Blends,
    taken_from: Option<&Body>,
    tolerance: &Tolerance,
) -> Result<Body, KernelError> {
    if distance == 0.0 {
        return Ok(body.clone());
    }
    let offsets: Vec<FaceOffset> = faces
        .iter()
        .map(|face| FaceOffset {
            face: *face,
            distance,
        })
        .collect();
    offset_for_known(
        body,
        &offsets,
        blends,
        None,
        crate::tweak::Role {
            corners: crate::tweak::Corners::Kept,
            taken_from,
        },
        OPERATION,
        tolerance,
    )
}

/// A solid between `faces` of `body` and the same faces moved by
/// `thickness` to `side` (see the module documentation). `faces` of the
/// result says which face of `body` each face lies on or along
/// ([`Skin::Outer`]) or under ([`Skin::Inner`]).
///
/// **Errors.** [`KernelError::FaceOpTooFar`] for a thickness at which an
/// edge or a face would vanish, with the largest that fits (in the whole
/// thickness, also for [`Side::Both`]); [`KernelError::FaceOp`] for what
/// is not built or not a face; [`KernelError::FaceOpBoolean`] when the
/// boolean refuses the layer.
pub fn thicken(
    body: &Body,
    faces: &[FaceId],
    thickness: f64,
    side: Side,
    tolerance: &Tolerance,
) -> Result<Shelled, KernelError> {
    thicken_with(body, faces, thickness, side, &Blends::default(), tolerance)
}

/// [`thicken`], told how faces were made (`blends`: the radius each
/// fillet face was made with).
pub fn thicken_with(
    body: &Body,
    faces: &[FaceId],
    thickness: f64,
    side: Side,
    blends: &Blends,
    tolerance: &Tolerance,
) -> Result<Shelled, KernelError> {
    thicken_with_capped(body, faces, thickness, side, blends, tolerance, None)
}

/// [`thicken_with`] held to the document's cap on an entity's own tolerance
/// (`loosest`; `None` for the default, `topo::DEFAULT_LOOSEST` times the
/// linear tolerance): a body with loose entities above it is refused.
///
/// No second try is made here: a refusal is the first try's (the second
/// try needs the caller's test of its body, [`thicken_with_snapping`]).
pub fn thicken_with_capped(
    body: &Body,
    faces: &[FaceId],
    thickness: f64,
    side: Side,
    blends: &Blends,
    tolerance: &Tolerance,
    loosest: Option<f64>,
) -> Result<Shelled, KernelError> {
    thicken_held(
        body, faces, thickness, side, blends, tolerance, loosest, None,
    )
}

/// [`thicken_with_capped`] with the second try (tolerant modelling's stage 3, the
/// developer's decision of 2026-12-01). A body without loose entities
/// whose layer is refused only because the boolean of its two bodies
/// was refused at the edge of tolerance is tried once more with that
/// boolean at four times the tolerance (at most the cap;
/// `loose_op::run_snapping`). What that builds may have loose entities
/// (`Body::tolerances`), each measured, at most at four times the
/// tolerance and never above the cap; it is returned only when it passes
/// the check at the document's tolerance with what it carries and
/// `sound` ([`crate::Sound`]: free of self-intersection, as the deep check
/// tells it), and otherwise the first refusal is returned, word for word.
/// Whatever is built without the second try is bit for bit what
/// [`thicken_with_capped`] builds. (No such layer is known:
/// the offset that makes the two bodies refuses a face within about twice
/// the tolerance of another part of the body before the boolean is asked,
/// `tests/tool_snap.rs`.)
#[allow(clippy::too_many_arguments)]
pub fn thicken_with_snapping(
    body: &Body,
    faces: &[FaceId],
    thickness: f64,
    side: Side,
    blends: &Blends,
    tolerance: &Tolerance,
    loosest: Option<f64>,
    sound: crate::Sound<'_>,
) -> Result<Shelled, KernelError> {
    thicken_held(
        body,
        faces,
        thickness,
        side,
        blends,
        tolerance,
        loosest,
        Some(sound),
    )
}

/// [`thicken_with_capped`], or with `sound` [`thicken_with_snapping`].
#[allow(clippy::too_many_arguments)]
fn thicken_held(
    body: &Body,
    faces: &[FaceId],
    thickness: f64,
    side: Side,
    blends: &Blends,
    tolerance: &Tolerance,
    loosest: Option<f64>,
    sound: Option<crate::Sound<'_>>,
) -> Result<Shelled, KernelError> {
    crate::loose_op::run_snapping(
        OPERATION,
        body,
        tolerance,
        loosest,
        sound,
        |at, snap| thicken_at(body, faces, thickness, side, blends, at, snap),
        |r| {
            let outer = |skin: crate::shell::Skin| skin == crate::shell::Skin::Outer;
            let sources = crate::loose_op::Sources {
                faces: r
                    .faces
                    .iter()
                    .map(|(skin, f)| outer(*skin).then_some(*f))
                    .collect(),
                edges: r
                    .edges
                    .iter()
                    .map(|e| e.and_then(|(skin, e)| outer(skin).then_some(e)))
                    .collect(),
                vertices: r
                    .vertices
                    .iter()
                    .map(|v| v.and_then(|(skin, v)| outer(skin).then_some(v)))
                    .collect(),
            };
            (&mut r.body, sources)
        },
    )
}

/// The operation itself, at the tolerance given.
fn thicken_at(
    body: &Body,
    faces: &[FaceId],
    thickness: f64,
    side: Side,
    blends: &Blends,
    tolerance: &Tolerance,
    snap: Option<crate::loose_op::Snap>,
) -> Result<Shelled, KernelError> {
    if !(thickness.is_finite() && thickness > 0.0) {
        return Err(KernelError::InvalidSize {
            name: "thickness",
            value: thickness,
        });
    }
    usable(body, faces, OPERATION, tolerance)?;
    let (out, into) = match side {
        Side::Outside => (thickness, 0.0),
        Side::Inside => (0.0, thickness),
        Side::Both => (0.5 * thickness, 0.5 * thickness),
    };
    if out.max(into) <= tolerance.linear {
        return Err(refuse(
            OPERATION,
            Vec::new(),
            None,
            "the thickness cannot be told from none at this tolerance",
        ));
    }
    // A distance too far is one of the whole thickness.
    let whole = |error: KernelError| match (error, side) {
        (
            KernelError::FaceOpTooFar {
                operation,
                faces,
                edge,
                reason,
                value,
                largest,
            },
            Side::Both,
        ) => KernelError::FaceOpTooFar {
            operation,
            faces,
            edge,
            reason,
            value: 2.0 * value,
            largest: 2.0 * largest,
        },
        (other, _) => other,
    };
    let outer = moved(body, faces, out, blends, None, tolerance).map_err(whole)?;
    // The layer is the outer body less the inner one: where the inner one
    // meets itself outside the outer one, nothing of that is in the layer
    // (`tweak::Role`). The outer body is the layer's far side, asked
    // whole.
    let inner = moved(body, faces, -into, blends, Some(&outer), tolerance).map_err(whole)?;
    // Both passed the checker a moment ago.
    let options = BooleanOptions {
        trust_operands: true,
        ..BooleanOptions::default()
    };
    // The two bodies are made from a loose one: their entities may meet
    // as far off as two of its gaps (`loose_op::for_tool`); made from one
    // without loose entities, they snap only in the second try of a
    // layer whose boolean was refused at the edge of tolerance
    // (`loose_op::Snap`).
    let cut = crate::loose_op::boolean_for_tool(
        &outer,
        &inner,
        BooleanOp::Subtract,
        body,
        tolerance,
        &options,
        snap,
    )
    .map_err(|error| KernelError::FaceOpBoolean {
        operation: OPERATION,
        error: Box::new(error),
    })?;
    let skins: Vec<(Skin, FaceId)> = cut
        .faces
        .iter()
        .map(|source| {
            let skin = match source.operand {
                crate::boolean::Operand::A => Skin::Outer,
                crate::boolean::Operand::B => Skin::Inner,
            };
            (skin, source.face)
        })
        .collect();
    // What a layer is: both sides of every face of the set.
    for face in faces {
        for skin in [Skin::Outer, Skin::Inner] {
            if !skins.contains(&(skin, *face)) {
                return Err(refuse(
                    OPERATION,
                    vec![*face],
                    None,
                    "the layer behind this face did not come out whole: another part of the body runs into it",
                ));
            }
        }
    }
    let skin = |operand| match operand {
        crate::boolean::Operand::A => Skin::Outer,
        crate::boolean::Operand::B => Skin::Inner,
    };
    let edges = cut
        .edges
        .iter()
        .map(|source| match source {
            EdgeSource::Kept { operand, edge } => Some((skin(*operand), *edge)),
            EdgeSource::Intersection { .. } => None,
        })
        .collect();
    let vertices = cut
        .vertices
        .iter()
        .map(|source| match source {
            VertexSource::Kept { operand, vertex } => Some((skin(*operand), *vertex)),
            VertexSource::New { .. } => None,
        })
        .collect();
    Ok(Shelled {
        body: cut.body,
        faces: skins,
        edges,
        vertices,
    })
}
