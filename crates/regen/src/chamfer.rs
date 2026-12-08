//! Chamfers in regeneration: edges of the body of an earlier feature are
//! replaced by flat or conical faces. How an edge is referred to and how
//! the result is named is in [`crate::blend`], which fillets share.

use crate::blend::{self, Picked, Roles};
use crate::datum::named_body_of;
use crate::derive::source_body;
use crate::{FeatureResult, Names, angle, length};
use craft3d_doc::{Chamfer, ChamferSize, Document, FeatureId, NameRole};
use craft3d_expr::Evaluation;
use craft3d_kernel::chamfer::{self as kernel, ChamferEdge, ChamferFace};
use craft3d_kernel::{KernelError, Shown};
use craft3d_math::Tolerance;
use craft3d_topo::{Body, EdgeId, FaceId};

const ROLES: Roles = Roles {
    face: NameRole::Chamfer,
    corner: NameRole::ChamferCorner,
    noun: "chamfer",
};

/// A kernel error in the words of the document: the reference, the names
/// of the faces, the parameter.
fn explain(
    error: KernelError,
    chamfer: &Chamfer,
    size: kernel::ChamferSize,
    body: &Body,
    picked: &[Picked],
    names: &Names,
    unit: &str,
) -> String {
    let reference = |edge: EdgeId| picked.iter().find(|p| p.edge == edge);
    let role = |edge: EdgeId| match reference(edge) {
        Some(pick) => blend::role_of(&chamfer.edges, pick.reference),
        None => "edges".to_string(),
    };
    let face_name = |face: FaceId| {
        names
            .faces
            .get(face.0 as usize)
            .map_or_else(|| format!("face {}", face.0), ToString::to_string)
    };
    match error {
        KernelError::ChamferTooLarge {
            edge,
            face,
            distance,
            largest,
            shown,
        } => {
            let on_first = reference(edge).is_some_and(|p| p.first == face);
            let parameter = match (&chamfer.size, on_first) {
                (ChamferSize::TwoDistances { .. }, false) => "size.second",
                (ChamferSize::DistanceAngle { .. }, false) => "size.angle",
                _ => "size.distance",
            };
            let below = craft3d_kernel::fits_number(largest);
            // A chamfer given by two distances has two fields to change,
            // also where both hold the same length.
            let two_fields = matches!(chamfer.size, ChamferSize::TwoDistances { .. });
            match shown {
                Shown::Faces => format!(
                    "{parameter}: too large for {}: the cut line, {} {unit} from the edge along the face {}, leaves that face; the largest distance that fits there is below {below} {unit}",
                    role(edge),
                    craft3d_kernel::short_number(distance),
                    face_name(face),
                ),
                // Shown by builds: the distance asked and seven tried between
                // it and the largest found to fit do not fit. Not every
                // distance between (where the faces leave room between two of
                // those tried, one builds), nor any larger (one may fit that
                // takes away whatever was in the way).
                Shown::Builds => {
                    let tried = if craft3d_kernel::fits_shown(largest) < distance {
                        format!(", nor the distances tried from {below} {unit} up to it")
                    } else {
                        String::new()
                    };
                    format!(
                        "{parameter}: too large for {}: the {} {unit} asked does not fit along the face {}{tried}; the largest found to fit is just below {below} {unit}",
                        role(edge),
                        craft3d_kernel::short_number(distance),
                        face_name(face),
                    )
                }
                // The room ends within the six digits shown of the
                // distance asked: a distance just below it is said that
                // builds as the number shown, and the face's corner where
                // that is what the border comes to (the fillet's words
                // say why).
                Shown::Hair | Shown::HairCorner => {
                    let asked = craft3d_kernel::short_number(distance);
                    let why = if shown == Shown::HairCorner {
                        format!(
                            " (at exactly {asked} {unit} the chamfer's border would pass through a corner of that face)"
                        )
                    } else {
                        String::new()
                    };
                    // Two distances given, the same: the one number is
                    // both of them (changed in one field alone it is
                    // another chamfer).
                    let fits = if two_fields {
                        format!("with both distances {largest} {unit} it fits")
                    } else {
                        format!("{largest} {unit} fits")
                    };
                    format!(
                        "{parameter}: too large for {}: {asked} {unit} is just too large along the face {}{why}; {fits}",
                        role(edge),
                        face_name(face),
                    )
                }
                // An end of the edge is not built at the distance asked,
                // and a smaller one builds.
                Shown::Smaller if !two_fields => format!(
                    "{}: the chamfer does not end cleanly at this distance ({largest} {unit} builds): at one end of the edge it would stop in a face of its own, because the faces there are neither all convex or all concave like the edge, nor square to it, nor does the edge go on in another chamfered edge; give a smaller distance, or chamfer the edges it continues in as well, or leave this one out",
                    role(edge),
                ),
                // The same where no one number gives the build that was
                // made: two different distances, made smaller together
                // (the first alone made smaller is another chamfer, which
                // may be refused: the third review's fix 5). Both are
                // said, as they were built; also where the two are the
                // same but given as two (the kernel sees one number, a
                // person two fields).
                Shown::Smaller | Shown::SmallerTogether => {
                    let factor = largest / distance;
                    let built = match size {
                        kernel::ChamferSize::Distances { first, second } if factor.is_finite() => {
                            format!(
                                "with distances of {} {unit} and {} {unit} it builds",
                                first * factor,
                                second * factor
                            )
                        }
                        _ => "smaller distances build".to_string(),
                    };
                    format!(
                        "{}: the chamfer does not end cleanly at these distances ({built}): at one end of the edge it would stop in a face of its own, because the faces there are neither all convex or all concave like the edge, nor square to it, nor does the edge go on in another chamfered edge; give smaller distances, or chamfer the edges it continues in as well, or leave this one out",
                        role(edge),
                    )
                }
                Shown::Itself => format!(
                    "{parameter}: too large for {}: the largest distance that fits along the face {} is {} {unit}",
                    role(edge),
                    face_name(face),
                    craft3d_kernel::short_number(largest)
                ),
                // The face's trace in one plane across the edge comes no
                // farther (worked out from the face there): not a bound on
                // what fits.
                Shown::Across => {
                    let most = craft3d_kernel::most_number(largest);
                    format!(
                        "{parameter}: not built for {}: in a plane across the edge the face {}, or the surface it lies on, comes no farther from the edge than {most} {unit} on its way out from it, short of the {} {unit} asked; that is what one plane shows, and a distance that builds may be well below {most} {unit}",
                        role(edge),
                        face_name(face),
                        craft3d_kernel::short_number(distance),
                    )
                }
            }
        }
        KernelError::BlendUnsearched { error } => format!(
            "{}; {}",
            explain(*error, chamfer, size, body, picked, names, unit),
            craft3d_kernel::UNSEARCHED
        ),
        KernelError::Chamfer { edge, face, reason } => {
            let at = edge.map_or_else(|| "edges".to_string(), role);
            // An edge that goes on smoothly into edges that are not
            // selected: those edges, each by the two faces it lies
            // between, as a feature takes an edge (first the face that
            // goes on as this edge's first face); and where those two
            // faces have more edges between them than this one, by its
            // own name as well, which picks the one. (Not by its own name
            // always: the feature takes such a name only where it is
            // proven to stay with its edge, which one made of a blend's
            // face is not; of 413 named so in a night's refusals 139 were
            // not taken.)
            if let Some(edge) = edge
                && reason.contains(craft3d_kernel::GOES_ON_INTO)
                && let Some(pick) = reference(edge)
            {
                let into: Vec<String> = kernel::goes_on_into(body, edge, pick.first)
                    .into_iter()
                    .filter(|(next, _)| reference(*next).is_none())
                    .map(|(next, [a, b])| {
                        let between = format!("between {} and {}", face_name(a), face_name(b));
                        let several = craft3d_topo::edge_faces(body)
                            .iter()
                            .filter(|faces| faces.contains(&a) && faces.contains(&b))
                            .count();
                        match names.edge_name(next.0 as usize) {
                            Some(own) if several > 1 => {
                                format!("{own} (one of {several} {between})")
                            }
                            _ => between,
                        }
                    })
                    .collect();
                let named = match into.as_slice() {
                    [one] => Some(format!("the edge {one}, which is not selected")),
                    [one, other] => Some(format!(
                        "the edges {one} and {other}, which are not selected"
                    )),
                    _ => None,
                };
                if let Some(named) = named {
                    return format!(
                        "{at}: {}",
                        reason.replacen(craft3d_kernel::GOES_ON_INTO, &named, 1)
                    );
                }
            }
            match face {
                // A reason that speaks of its face inside the sentence
                // has the name there.
                Some(face) if reason.contains(craft3d_kernel::FACE_AT_END) => format!(
                    "{at}: {}",
                    reason.replacen(
                        craft3d_kernel::FACE_AT_END,
                        &format!("the face {} at one end of this edge", face_name(face)),
                        1
                    )
                ),
                Some(face) => format!("{at}: {reason} (the face {})", face_name(face)),
                None => format!("{at}: {reason}"),
            }
        }
        KernelError::ChamferBoolean {
            edge,
            error,
            smaller_fails,
        } => format!(
            "{}: the boolean that cuts this chamfer refused it: {error}{}",
            role(edge),
            if smaller_fails {
                "; smaller distances tried fail the same way"
            } else {
                ""
            }
        ),
        other => other.to_string(),
    }
}

pub(crate) fn build(
    doc: &Document,
    variables: &Evaluation,
    feature: FeatureId,
    chamfer: &Chamfer,
    earlier: &[FeatureResult],
) -> Result<(Body, Option<Names>), String> {
    let Some(source_id) = chamfer.source() else {
        return Err("edges: a chamfer needs at least one edge".to_string());
    };
    if source_id == feature {
        return Err("edges: a chamfer cannot be of its own edges".to_string());
    }
    // The feature the faces are of has to be there, earlier, and built:
    // said with the names that are lost with it, as every reference by
    // name says it. Then its body has to be its own still.
    if let Some(edge) = chamfer.edges.first() {
        let names = edge.names();
        named_body_of(doc, earlier, edge.lead(), names.get(1).copied(), "edges.0")?;
    }
    let source = source_body(doc, earlier, source_id, "edges")?;
    let made_by = doc
        .feature(source_id)
        .map_or_else(|| source_id.to_string(), |f| f.name.clone());
    let (Some(body), Some(names)) = (&source.body, &source.names) else {
        return Err(format!(
            "edges: `{made_by}` does not name its faces, so its edges cannot be referred to"
        ));
    };
    let tolerance = Tolerance::new(doc.tolerance.linear, doc.tolerance.angular)
        .ok_or("the document's tolerance is not positive and finite".to_string())?;
    let size = match &chamfer.size {
        ChamferSize::Equal { distance } => {
            let d = length(doc, variables, "size.distance", distance)?;
            kernel::ChamferSize::Distances {
                first: d,
                second: d,
            }
        }
        ChamferSize::TwoDistances { distance, second } => kernel::ChamferSize::Distances {
            first: length(doc, variables, "size.distance", distance)?,
            second: length(doc, variables, "size.second", second)?,
        },
        ChamferSize::DistanceAngle {
            distance,
            angle: turn,
        } => kernel::ChamferSize::DistanceAngle {
            distance: length(doc, variables, "size.distance", distance)?,
            angle: angle(doc, variables, "size.angle", turn)?,
        },
    };
    let sizes = match size {
        kernel::ChamferSize::Distances { first, second } => {
            vec![("size.distance", first), ("size.second", second)]
        }
        kernel::ChamferSize::DistanceAngle { distance, angle } => {
            vec![("size.distance", distance), ("size.angle", angle)]
        }
    };
    for (name, value) in sizes {
        if !(value.is_finite() && value > 0.0) {
            return Err(format!("{name}: has to be more than zero, got {value}"));
        }
    }
    // A size the same on both sides does not ask which side is first.
    let measured = match &chamfer.size {
        ChamferSize::Equal { .. } => blend::First::Either,
        ChamferSize::TwoDistances { .. } | ChamferSize::DistanceAngle { .. } => {
            blend::First::Measured
        }
    };
    let picked = blend::pick(
        &chamfer.edges,
        chamfer.chain,
        ROLES.noun,
        measured,
        source_id,
        body,
        names,
        &made_by,
    )?;
    let requests: Vec<ChamferEdge> = picked
        .iter()
        .map(|pick| ChamferEdge {
            edge: pick.edge,
            first: pick.first,
            size,
        })
        .collect();
    let unit = doc.units.length.symbol();
    let made = kernel::chamfer_snapping(
        body,
        &requests,
        &tolerance,
        Some(doc.tolerance.loosest_linear()),
        &|second: &craft3d_topo::Body| crate::selfcheck::sound(second, tolerance.linear),
    ).map_err(|error| match error {
        KernelError::InvalidSize { value, .. } => format!(
            "size: a distance of {value} {unit} is too small to tell from the edge at this document's tolerance"
        ),
        other => explain(other, chamfer, size, body, &picked, names, unit),
    })?;

    let faces: Vec<blend::Made<'_>> = made
        .faces
        .iter()
        .map(|face| match face {
            ChamferFace::Kept(faces) => blend::Made::Kept(faces),
            ChamferFace::Chamfer(edges) => blend::Made::Blend(edges),
            ChamferFace::Corner(vertex) => blend::Made::Corner(*vertex),
        })
        .collect();
    let named = blend::name(
        feature,
        ROLES,
        body,
        names,
        &picked,
        &made.body,
        &faces,
        &made.edges,
        &made.vertices,
        tolerance.linear,
    )?;
    blend::not_through_itself(
        &made.body,
        &faces,
        named.as_ref(),
        tolerance.linear,
        ROLES,
        "size.distance",
    )?;
    Ok((made.body, named))
}
