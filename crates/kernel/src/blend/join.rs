//! The tools of blends that continue each other, joined into one body
//! before the boolean.
//!
//! Until 2026-10-18 every chain's tools were joined so (a contact the
//! boolean refused then); since that date each tool goes through the
//! boolean on its own, which takes the contact of a cylinder that goes on
//! in a torus in closed form. A fillet whose torus reaches its own axis
//! has a spline for its face ([`super::spindle`]), and its contact with
//! the cylinder of the fillet that continues it has no closed form: the
//! two touch along their common circle, and the cylinder carried on
//! crosses the spline beside its border on the flat (along
//! `cos v = (c / ρ) tan²(u / 2)` for a ball of radius `ρ` whose centre
//! runs `c` from the axis), a shallow crossing the surface intersection
//! spends its whole allowance on, or loses (measured 2026-12-03: a box
//! rounded 2 and then 1.5 on top built at the scales 1 and 1e6 and
//! turned, and was refused turned at 1e-3; 1.9 refused after 35 s). So
//! the tools of a chain with such a fillet in it are joined again
//! ([`super::build`]): the two faces then belong to one body and are
//! never intersected, and the boolean meets the chain as it meets a
//! whole rim. Every other chain goes as before, tool by tool.

use super::{BlendError, Plan, Tool, Use, by_edge, leaving, lost, straight_on};
use crate::KernelError;
use crate::shared::index_u32;
use craft3d_math::{Tolerance, Vec3};
use craft3d_topo::{Body, BodyKind, EdgeId, FaceId, VertexId};
use std::collections::{BTreeMap, BTreeSet};

/// A vertex where one filleted edge goes on smoothly in another: the
/// vertex and the two plans.
pub(super) struct Joint {
    pub(super) vertex: VertexId,
    pub(super) plans: [usize; 2],
}

/// Whether two fillets' radii are one radius for a chain: within a
/// hundredth of the document's tolerance `tol` of each other. Radii that
/// differ in their last digits (1.5 and 1.5 (1 + 1e-11), two computations
/// of one size) make ends that are one section far inside what [`join`]
/// pairs, and were joined and built right before a chain asked for one
/// radius (2026-12-04; for a day the rule was the same number to 1e-12
/// of it, which refused them). Half a tolerance apart they are two.
fn one_radius(x: f64, y: f64, tol: f64) -> bool {
    (x - y).abs() <= 0.01 * tol
}

/// The vertices at which two fillets continue each other: exactly two
/// filleted edges of one kind and one size end there, and one leaves
/// where the other arrives. Their two faces (a cylinder and a torus
/// along the rim of a slot) are tangent along the border they share,
/// which no boolean between two separate tools is asked to find: the
/// tools are joined into one first ([`join`]).
pub(super) fn joints(
    body: &Body,
    uses: &[Vec<Use>],
    at: &[Vec<EdgeId>],
    plans: &[Plan],
    tol: f64,
) -> Result<Vec<Joint>, BlendError> {
    let planned = by_edge(plans);
    let mut found = Vec::new();
    for index in 0..body.vertices.len() {
        let vertex = VertexId(index_u32(index));
        let away: Vec<(usize, Vec3)> = leaving(body, uses, at, vertex)?
            .into_iter()
            .filter_map(|l| planned.get(&l.edge).map(|i| (*i, l.direction)))
            .collect();
        let [(i, one), (j, two)] = away.as_slice() else {
            continue;
        };
        let (Some(a), Some(b)) = (plans.get(*i), plans.get(*j)) else {
            continue;
        };
        // Two chamfers whose sections are the same triangle at the
        // vertex: one distance on both sides of both edges.
        let same_chamfer = || {
            let d = a.distances[0];
            [a.distances, b.distances]
                .iter()
                .flatten()
                .all(|x| (x - d).abs() <= 1e-12 * d.abs())
        };
        // Two fillets of one radius: with two radii the tools' ends at
        // the vertex are not one section, and cannot be made one
        // (2026-12-04: a chain with two radii was joined, and ended in
        // `Reason::Lost`, the words of a bug).
        let same_radius = |x: f64, y: f64| one_radius(x, y, tol);
        let kinds = match (a.round, b.round) {
            (Some(x), Some(y)) => same_radius(x, y),
            (None, None) => same_chamfer(),
            _ => false,
        };
        if i != j && kinds && a.convex == b.convex && straight_on(-*one, *two) {
            found.push(Joint {
                vertex,
                plans: [*i, *j],
            });
        }
    }
    Ok(found)
}

/// Several tools as one body: the tools of edges that continue each other
/// smoothly, with the two ends that lie against each other at every joint
/// taken out and their borders made one. `blends[i]` is the plan whose
/// blend face `FaceId(i)` is.
pub(super) struct Joined {
    pub(super) body: Body,
    pub(super) blends: Vec<Option<usize>>,
}

/// The loop of an end of a tool: its edges, and their vertices.
fn end_of(body: &Body, face: FaceId) -> Option<(Vec<EdgeId>, Vec<VertexId>)> {
    let [only] = body.face(face)?.loops.as_slice() else {
        return None;
    };
    let mut edges = Vec::new();
    let mut vertices = Vec::new();
    for coedge in &body.loop_(*only)?.coedges {
        let data = body.edge(coedge.edge)?;
        edges.push(coedge.edge);
        for vertex in [data.start, data.end] {
            if !vertices.contains(&vertex) {
                vertices.push(vertex);
            }
        }
    }
    Some((edges, vertices))
}

pub(super) fn join(
    body: &Body,
    members: &[(usize, Tool)],
    joints: &[&Joint],
    tolerance: &Tolerance,
) -> Result<Joined, BlendError> {
    let near = 4.0 * tolerance.linear;
    // All the tools side by side in one body.
    let mut all = Body::new(BodyKind::Solid);
    let mut blends: Vec<Option<usize>> = Vec::new();
    // Per member, its ends as faces of `all`.
    let mut ends: BTreeMap<usize, Vec<FaceId>> = BTreeMap::new();
    for (plan, tool) in members {
        let (v0, e0, l0, f0) = (
            index_u32(all.vertices.len()),
            index_u32(all.edges.len()),
            index_u32(all.loops.len()),
            index_u32(all.faces.len()),
        );
        all.vertices.extend(tool.body.vertices.iter().cloned());
        for edge in &tool.body.edges {
            let mut edge = edge.clone();
            edge.start = VertexId(edge.start.0.saturating_add(v0));
            edge.end = VertexId(edge.end.0.saturating_add(v0));
            all.edges.push(edge);
        }
        for ring in &tool.body.loops {
            let mut ring = ring.clone();
            for coedge in &mut ring.coedges {
                coedge.edge = EdgeId(coedge.edge.0.saturating_add(e0));
            }
            all.loops.push(ring);
        }
        for (index, face) in tool.body.faces.iter().enumerate() {
            let mut face = face.clone();
            for id in &mut face.loops {
                id.0 = id.0.saturating_add(l0);
            }
            all.faces.push(face);
            blends.push((FaceId(index_u32(index)) == tool.slope).then_some(*plan));
        }
        ends.insert(
            *plan,
            tool.caps
                .iter()
                .map(|f| FaceId(f.0.saturating_add(f0)))
                .collect(),
        );
    }
    let mut dead_faces: BTreeSet<FaceId> = BTreeSet::new();
    let mut dead_edges: BTreeMap<EdgeId, (EdgeId, bool)> = BTreeMap::new();
    let mut dead_vertices: BTreeMap<VertexId, VertexId> = BTreeMap::new();
    for joint in joints {
        let place = body.vertex(joint.vertex).ok_or_else(lost)?.point;
        // The end of each of the two tools that has the vertex in it.
        let end_at = |plan: usize| -> Option<(FaceId, Vec<EdgeId>, Vec<VertexId>)> {
            ends.get(&plan)?.iter().find_map(|face| {
                if dead_faces.contains(face) {
                    return None;
                }
                let (edges, vertices) = end_of(&all, *face)?;
                vertices
                    .iter()
                    .any(|v| {
                        all.vertex(*v)
                            .is_some_and(|v| v.point.distance(place) <= near)
                    })
                    .then_some((*face, edges, vertices))
            })
        };
        let [first, second] = joint.plans;
        let (Some((face_a, edges_a, vertices_a)), Some((face_b, edges_b, vertices_b))) =
            (end_at(first), end_at(second))
        else {
            return Err(lost());
        };
        // The vertices and edges of the second end, as those of the first.
        let mut same_vertex: BTreeMap<VertexId, VertexId> = BTreeMap::new();
        for vb in &vertices_b {
            let point = all.vertex(*vb).ok_or_else(lost)?.point;
            let twin = vertices_a.iter().copied().find(|va| {
                all.vertex(*va)
                    .is_some_and(|v| v.point.distance(point) <= near)
            });
            same_vertex.insert(*vb, twin.ok_or_else(lost)?);
        }
        let middle = |edge: EdgeId| {
            all.edge(edge)
                .map(|e| e.curve.eval(0.5 * (e.range.0 + e.range.1)))
        };
        let mut same_edge: BTreeMap<EdgeId, (EdgeId, bool)> = BTreeMap::new();
        for eb in &edges_b {
            let data = all.edge(*eb).ok_or_else(lost)?;
            let (Some(start), Some(end)) =
                (same_vertex.get(&data.start), same_vertex.get(&data.end))
            else {
                return Err(lost());
            };
            let at_b = middle(*eb).ok_or_else(lost)?;
            let twin = edges_a.iter().copied().find_map(|ea| {
                let other = all.edge(ea)?;
                let along = other.start == *start && other.end == *end;
                let against = other.start == *end && other.end == *start;
                ((along || against) && middle(ea)?.distance(at_b) <= near).then_some((ea, against))
            });
            same_edge.insert(*eb, twin.ok_or_else(lost)?);
        }
        if same_edge.len() != edges_a.len() || same_vertex.len() != vertices_a.len() {
            return Err(lost());
        }
        for ring in &mut all.loops {
            for coedge in &mut ring.coedges {
                if let Some((twin, against)) = same_edge.get(&coedge.edge) {
                    coedge.edge = *twin;
                    coedge.reversed ^= *against;
                }
            }
        }
        for edge in &mut all.edges {
            if let Some(twin) = same_vertex.get(&edge.start) {
                edge.start = *twin;
            }
            if let Some(twin) = same_vertex.get(&edge.end) {
                edge.end = *twin;
            }
        }
        dead_faces.extend([face_a, face_b]);
        dead_edges.extend(same_edge);
        dead_vertices.extend(same_vertex);
    }
    // What is left, counted anew.
    let mut vertex_now: Vec<Option<VertexId>> = Vec::with_capacity(all.vertices.len());
    let mut vertices = Vec::new();
    for (index, vertex) in all.vertices.iter().enumerate() {
        if dead_vertices.contains_key(&VertexId(index_u32(index))) {
            vertex_now.push(None);
        } else {
            vertex_now.push(Some(VertexId(index_u32(vertices.len()))));
            vertices.push(vertex.clone());
        }
    }
    let renamed_vertex = |id: VertexId| {
        vertex_now
            .get(id.0 as usize)
            .copied()
            .flatten()
            .ok_or_else(lost)
    };
    let mut edge_now: Vec<Option<EdgeId>> = Vec::with_capacity(all.edges.len());
    let mut edges = Vec::new();
    for (index, edge) in all.edges.iter().enumerate() {
        if dead_edges.contains_key(&EdgeId(index_u32(index))) {
            edge_now.push(None);
        } else {
            edge_now.push(Some(EdgeId(index_u32(edges.len()))));
            let mut edge = edge.clone();
            edge.start = renamed_vertex(edge.start)?;
            edge.end = renamed_vertex(edge.end)?;
            edges.push(edge);
        }
    }
    let mut loops = Vec::new();
    let mut faces = Vec::new();
    let mut kept_blends = Vec::new();
    for (index, face) in all.faces.iter().enumerate() {
        if dead_faces.contains(&FaceId(index_u32(index))) {
            continue;
        }
        let mut face = face.clone();
        for id in &mut face.loops {
            let mut ring = all.loop_(*id).ok_or_else(lost)?.clone();
            for coedge in &mut ring.coedges {
                coedge.edge = edge_now
                    .get(coedge.edge.0 as usize)
                    .copied()
                    .flatten()
                    .ok_or_else(lost)?;
            }
            *id = craft3d_topo::LoopId(index_u32(loops.len()));
            loops.push(ring);
        }
        faces.push(face);
        kept_blends.push(blends.get(index).copied().flatten());
    }
    let shell = craft3d_topo::Shell {
        faces: (0..faces.len()).map(|i| FaceId(index_u32(i))).collect(),
    };
    let mut joined = Body::new(BodyKind::Solid);
    joined.vertices = vertices;
    joined.edges = edges;
    joined.loops = loops;
    joined.faces = faces;
    joined.shells = vec![shell];
    let mut defects = craft3d_topo::check_remembered(&joined, tolerance);
    if !defects.is_empty() {
        defects.truncate(crate::MAX_REPORTED);
        return Err(BlendError::Kernel(KernelError::InvalidBody {
            operation: "joining the tools of a chain of blends",
            defects,
        }));
    }
    Ok(Joined {
        body: joined,
        blends: kept_blends,
    })
}

#[cfg(test)]
mod tests {
    use super::one_radius;

    /// Radii are one radius for a chain within a hundredth of the
    /// tolerance, whatever the scale of the model: the tolerance is the
    /// document's, not a share of the radius.
    #[test]
    fn radii_within_a_hundredth_of_the_tolerance_are_one_radius() {
        for k in [1e-3, 1.0, 1e3, 1e6] {
            let tol = 1e-6 * k;
            let r = 1.5 * k;
            assert!(one_radius(r, r, tol), "the same number, at {k}");
            assert!(one_radius(r, r * (1.0 + 1e-11), tol), "1e-11 apart, at {k}");
            assert!(one_radius(r * (1.0 + 1e-11), r, tol), "1e-11 apart, at {k}");
            assert!(one_radius(r, r + 0.009 * tol, tol), "0.009 of it, at {k}");
            assert!(!one_radius(r, r + 0.011 * tol, tol), "0.011 of it, at {k}");
            assert!(!one_radius(r, r + 0.5 * tol, tol), "half of it, at {k}");
            assert!(!one_radius(r + 0.5 * tol, r, tol), "half of it, at {k}");
            assert!(!one_radius(r, r + tol, tol), "a tolerance, at {k}");
            assert!(!one_radius(1.5 * k, 1.4 * k, tol), "two radii, at {k}");
        }
        // Not a number is no radius.
        assert!(!one_radius(f64::NAN, 1.0, 1e-6));
    }
}
