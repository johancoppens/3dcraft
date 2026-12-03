//! Undoing what a boolean splits needlessly.
//!
//! **Faces.** Two faces of the result that share an edge are one face when
//! they lie on one surface, face the same way, and are either pieces of
//! one face of an operand or pieces of a face of A and a face of B that
//! are coincident. Faces joined like that, directly or through others,
//! form a group; every edge with the group on both sides goes, and the
//! group's loops are spliced together where it was. The face that remains
//! is the first of the group (the lowest-numbered face of A in it, or
//! else of B) and has its surface and its source.
//!
//! **Never a face on both sides of an edge.** Where parts of the result
//! touch along an arc, more than two faces meet there and the sewing gives
//! each fan of them its own copy of the arc. Two faces that use different
//! copies of one arc lie on its two sides; one face made of both would run
//! along the arc twice, a slit of no width (a block cut back to its top
//! edge beside a block whose top is level with its own: the two tops,
//! joined over the side the blocks share, ran along the line where the
//! blocks part on both sides of it; fuzz seeds 110965, 116424, 111609 and
//! 115646, 2026-11-22). So a group never takes in two copies of one arc:
//! the joining that would bring the second copy in (the first such, in
//! the order of the edges) is left out, and the faces stay two. The body
//! is then valid and touches itself there, which the boolean's
//! zero-thickness refusal finds, as it does where the faces do not lie on
//! one surface.
//!
//! **Never across an operand's own edge.** Two faces of one operand that
//! share an edge of it are two faces by that operand's design, whatever
//! lies on their surface: a group never takes in both, so that edge stays.
//! Joined directly they never are (they are pieces of two faces, not of
//! one); joined through a face of the other operand they were: a block
//! flush with the two caps of a half cylinder (a revolve of 180 degrees,
//! whose start and end caps lie on one plane either side of the axis)
//! joined both caps through its top, the axis between them went, and the
//! vertex where the axis ends on the half cylinder's far end, left with
//! two edges along one line, went too, so the far end the block never
//! reaches was no longer as it was, and the boolean's own check refused
//! the result as not the boolean of its operands (random designs
//! 20835318, 20811242, 20846790, 20790545, 20817664 and 20845184,
//! 2026-12-03). The joining that would bring the second face in (the
//! first such, in the order of the edges) is left out, as for the copies
//! of an arc below, and the faces stay two.
//!
//! **Vertices.** A vertex left with two edge ends, of two edges that
//! continue each other along one curve, is not needed: the edges become
//! one, with the lesser of their sources. The exception is a vertex that
//! its operand already had like that (between two edges of that operand
//! along one curve): the operand's own design is not tidied up.
//!
//! Nothing here looks at positions to decide what is connected: faces,
//! loops and edges are spliced by their uses of each other, and positions
//! only confirm that two edges continue each other.

use super::outline::nearest;
use super::sew::{Origin, Work, WorkEdge, root, unite};
use super::{EdgeSource, LOST, Operand, Stop};
use craft3d_geom::{Curve3, Surface};
use craft3d_topo::Body;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;

/// How far, in tolerances, an edge may be from the curve of the edge it
/// is joined to.
const SAME_CURVE: f64 = 1e-2;

fn closed_surface(surface: &Surface) -> bool {
    matches!(surface, Surface::Sphere(_) | Surface::Torus(_))
        || super::freeform::borderless(surface)
}

/// The two uses of each edge: `(face, loop, position)`.
fn uses(work: &Work) -> BTreeMap<usize, Vec<(usize, usize, usize)>> {
    let mut found: BTreeMap<usize, Vec<(usize, usize, usize)>> = BTreeMap::new();
    for (face_index, face) in work.faces.iter().enumerate() {
        let Some(face) = face else { continue };
        for (loop_index, loop_) in face.loops.iter().enumerate() {
            for (at, &(edge, _)) in loop_.iter().enumerate() {
                found
                    .entry(edge)
                    .or_default()
                    .push((face_index, loop_index, at));
            }
        }
    }
    found
}

/// Per face, the copy it uses of each arc the sewing gave more than one
/// edge (one per fan of faces along it: parts of the result touch there),
/// as arc to edge. Faces that use none are left out, and so is everything
/// when no arc has copies, the common case.
fn copies_used(work: &Work) -> BTreeMap<usize, BTreeMap<usize, usize>> {
    let mut copies: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
    for (index, edge) in work.edges.iter().enumerate() {
        let Some(edge) = edge else { continue };
        copies.entry(edge.arc).or_default().insert(index);
    }
    copies.retain(|_, edges| edges.len() > 1);
    let mut used: BTreeMap<usize, BTreeMap<usize, usize>> = BTreeMap::new();
    if copies.is_empty() {
        return used;
    }
    for (index, face) in work.faces.iter().enumerate() {
        let Some(face) = face else { continue };
        for &(edge, _) in face.loops.iter().flatten() {
            let Some(Some(made)) = work.edges.get(edge) else {
                continue;
            };
            if copies.contains_key(&made.arc) {
                used.entry(index).or_default().insert(made.arc, edge);
            }
        }
    }
    used
}

/// Whether the faces of the groups `x` and `y` (by their roots) use two
/// different copies of one arc, so that one face made of both would lie
/// on both sides of it.
fn on_both_sides(used: &BTreeMap<usize, BTreeMap<usize, usize>>, x: usize, y: usize) -> bool {
    let (Some(here), Some(there)) = (used.get(&x), used.get(&y)) else {
        return false;
    };
    here.iter()
        .any(|(arc, edge)| there.get(arc).is_some_and(|other| other != edge))
}

/// Per face, the edges it shares with a piece of another face of its own
/// operand: an edge the operand has between two of its faces, both of
/// which the result keeps along it. Faces that share none are left out.
fn own_edges(work: &Work) -> BTreeMap<usize, BTreeSet<usize>> {
    let mut own: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
    for (edge, sides) in uses(work) {
        let &[(f, ..), (g, ..)] = sides.as_slice() else {
            continue;
        };
        let (Some(Some(first)), Some(Some(second))) = (work.faces.get(f), work.faces.get(g)) else {
            continue;
        };
        if f != g && first.source.operand == second.source.operand && first.source != second.source
        {
            own.entry(f).or_default().insert(edge);
            own.entry(g).or_default().insert(edge);
        }
    }
    own
}

/// Whether the groups `x` and `y` (by their roots) hold the two sides of
/// an operand's own edge ([`own_edges`]): one face made of both would
/// take out the edge the operand has between two of its faces.
fn across_own_edge(own: &BTreeMap<usize, BTreeSet<usize>>, x: usize, y: usize) -> bool {
    let (Some(here), Some(there)) = (own.get(&x), own.get(&y)) else {
        return false;
    };
    !here.is_disjoint(there)
}

fn merge_faces(
    work: &mut Work,
    coincident: &BTreeMap<usize, Vec<(usize, bool)>>,
) -> Result<(), Stop> {
    let mut groups: Vec<usize> = (0..work.faces.len()).collect();
    // Per group, by its root, the copies of arcs its faces use.
    let mut used = copies_used(work);
    // Per group, by its root, the operands' own edges it has on one side.
    let mut own = own_edges(work);
    let face = |index: usize| work.faces.get(index).and_then(Option::as_ref);
    for sides in uses(work).values() {
        let &[(f, ..), (g, ..)] = sides.as_slice() else {
            continue;
        };
        let (Some(first), Some(second)) = (face(f), face(g)) else {
            continue;
        };
        if f == g {
            continue;
        }
        let one = if first.source == second.source {
            // Pieces of one face lie on its surface and were turned over
            // together or not at all.
            first.reversed == second.reversed
        } else if first.source.operand != second.source.operand
            // A face on a freeform patch ends where the patch does: a
            // piece of the other body's face beyond it (the cylinder a
            // rational quarter cylinder lies on) is not on the patch, and
            // two patches on one surface need not cover each other. Pieces
            // of one patch (a roof cut in two and put together again) are.
            && (first.surface == second.surface
                || !(super::freeform::is_freeform(&first.surface)
                    || super::freeform::is_freeform(&second.surface)))
        {
            let (of_a, of_b) = if first.source.operand == Operand::A {
                (first, second)
            } else {
                (second, first)
            };
            coincident
                .get(&(of_a.source.face.0 as usize))
                .into_iter()
                .flatten()
                .any(|&(other, same_normal)| {
                    other == of_b.source.face.0 as usize
                        && same_normal == (of_a.reversed == of_b.reversed)
                })
        } else {
            false
        };
        if !one {
            continue;
        }
        let (x, y) = (root(&mut groups, f), root(&mut groups, g));
        if x == y || on_both_sides(&used, x, y) || across_own_edge(&own, x, y) {
            continue;
        }
        unite(&mut groups, f, g);
        let joined = root(&mut groups, f);
        // The joined group's copies and own edges, under its root.
        let mut both = used.remove(&x).unwrap_or_default();
        both.extend(used.remove(&y).unwrap_or_default());
        if !both.is_empty() {
            used.insert(joined, both);
        }
        let mut edges = own.remove(&x).unwrap_or_default();
        edges.extend(own.remove(&y).unwrap_or_default());
        if !edges.is_empty() {
            own.insert(joined, edges);
        }
    }

    // Per group its members; the first is the one that stays.
    let mut members: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for index in 0..work.faces.len() {
        if work.faces.get(index).is_some_and(Option::is_some) {
            members
                .entry(root(&mut groups, index))
                .or_default()
                .push(index);
        }
    }
    for (_, group) in members {
        let [stays, rest @ ..] = group.as_slice() else {
            continue;
        };
        if rest.is_empty() {
            continue;
        }
        // The lowest-numbered face of A, else of B: faces are in that
        // order already, and pieces of one face are together.
        let mut loops = Vec::new();
        let mut contributors = Vec::new();
        let mut source = None;
        // Per edge the faces of the group that use it. An edge between
        // two of them has the merged face on both sides and goes; an edge
        // that one face uses twice (a seam of the operand) stays.
        let mut users: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
        for &index in &group {
            let Some(face) = work.faces.get_mut(index).ok_or(Stop::of(LOST))? else {
                return Err(Stop::of(LOST));
            };
            for &(edge, _) in face.loops.iter().flatten() {
                users.entry(edge).or_default().insert(index);
            }
            loops.append(&mut face.loops);
            contributors.append(&mut face.contributors);
            source = Some(source.map_or(face.source, |least: super::FaceSource| {
                least.min(face.source)
            }));
        }
        for (edge, _) in users.into_iter().filter(|(_, faces)| faces.len() == 2) {
            splice_out(&mut loops, edge)?;
            if let Some(slot) = work.edges.get_mut(edge) {
                *slot = None;
            }
        }
        for &index in rest {
            if let Some(slot) = work.faces.get_mut(index) {
                *slot = None;
            }
        }
        let Some(face) = work.faces.get_mut(*stays).ok_or(Stop::of(LOST))? else {
            return Err(Stop::of(LOST));
        };
        if loops.is_empty() && !closed_surface(&face.surface) {
            return Err(Stop::of(LOST));
        }
        face.loops = loops;
        contributors.sort();
        contributors.dedup();
        face.contributors = contributors;
        if let Some(source) = source {
            face.source = source;
        }
    }
    Ok(())
}

/// Removes an edge that the loops use twice, and joins the loops where it
/// was: two loops become one, or one loop falls into two.
fn splice_out(loops: &mut Vec<Vec<(usize, bool)>>, edge: usize) -> Result<(), Stop> {
    let mut places = Vec::with_capacity(2);
    for (loop_index, loop_) in loops.iter().enumerate() {
        for (at, &(used, _)) in loop_.iter().enumerate() {
            if used == edge {
                places.push((loop_index, at));
            }
        }
    }
    let &[(first_loop, first_at), (second_loop, second_at)] = places.as_slice() else {
        return Err(Stop::of(LOST));
    };
    if first_loop == second_loop {
        // [x, e, y, e', z] falls into [x, z] and [y].
        let loop_ = loops.get_mut(first_loop).ok_or(Stop::of(LOST))?;
        let tail: Vec<(usize, bool)> = loop_.drain(second_at..).skip(1).collect();
        let middle: Vec<(usize, bool)> = loop_.drain(first_at..).skip(1).collect();
        loop_.extend(tail);
        loops.push(middle);
    } else {
        // [a, e, b] and [c, e', d] become [a, d, c, b].
        let other = std::mem::take(loops.get_mut(second_loop).ok_or(Stop::of(LOST))?);
        let (before, after) = other.split_at(second_at.min(other.len()));
        let mut inserted: Vec<(usize, bool)> = after.iter().skip(1).copied().collect();
        inserted.extend_from_slice(before);
        let loop_ = loops.get_mut(first_loop).ok_or(Stop::of(LOST))?;
        loop_.splice(first_at..=first_at, inserted);
    }
    loops.retain(|loop_| !loop_.is_empty());
    Ok(())
}

/// The range of `first` extended over `second`, which continues it past
/// the vertex `at`, when the two run along one curve; and whether the
/// extension is at the start of `first`.
fn joined(
    first: &WorkEdge,
    second: &WorkEdge,
    at: usize,
    work: &Work,
    tol: f64,
) -> Option<(f64, f64)> {
    let at_end = first.end == at;
    let leaves = second.start == at;
    let far = if leaves { second.end } else { second.start };
    let far_point = work.vertices.get(far)?.point;
    let length = second.range.1 - second.range.0;
    // Where `first` is going at the vertex, away from itself, and where
    // `second` goes from there.
    let (edge_at, heading) = if at_end {
        (first.range.1, first.curve.derivatives(first.range.1).1)
    } else {
        (first.range.0, -first.curve.derivatives(first.range.0).1)
    };
    let onward = if leaves {
        second.curve.derivatives(second.range.0).1
    } else {
        -second.curve.derivatives(second.range.1).1
    };
    if heading.dot(onward) <= 0.99 * heading.length() * onward.length() {
        return None;
    }
    let step = if at_end { 1.0 } else { -1.0 };
    let reach = match &first.curve {
        Curve3::Line(_) => first.curve.project(far_point).ok()?,
        Curve3::Circle(_) | Curve3::Ellipse(_) => {
            // The parameter of the far end, on the turn the edge gets to.
            let expected = edge_at + step * length;
            let t = first.curve.project(far_point).ok()?;
            first.curve.lift((expected, expected), t)
        }
        Curve3::Nurbs(_) => {
            // Only the very same curve, where one edge stops and the
            // other starts.
            let meets = if at_end {
                second.range.0
            } else {
                second.range.1
            };
            let scale = (first.range.1 - first.range.0).abs() + length.abs();
            if first.curve != second.curve
                || leaves != at_end
                || (meets - edge_at).abs() > 1e-9 * scale
            {
                return None;
            }
            edge_at + step * length
        }
    };
    let range = if at_end {
        (first.range.0, reach)
    } else {
        (reach, first.range.1)
    };
    let extension = if at_end {
        (edge_at, reach)
    } else {
        (reach, edge_at)
    };
    if !(reach.is_finite() && extension.1 > extension.0) {
        return None;
    }
    if first.curve.period().is_some() && range.1 - range.0 > TAU * (1.0 + 1e-12) {
        return None;
    }
    // The other edge really runs along this curve, and ends where it says.
    let near = SAME_CURVE * tol;
    if first.curve.eval(reach).distance(far_point) > near {
        return None;
    }
    for k in [0.25, 0.5, 0.75] {
        let p = second.curve.eval(second.range.0 + length * k);
        if nearest(&first.curve, extension, p).is_none_or(|(_, d)| d > near) {
            return None;
        }
    }
    Some(range)
}

fn merge_vertices(work: &mut Work, a: &Body, b: &Body, tol: f64) -> Result<(), Stop> {
    // How many edge ends each vertex of the operands has.
    let valence = |body: &Body| {
        let mut ends = vec![0_usize; body.vertices.len()];
        for edge in &body.edges {
            for vertex in [edge.start, edge.end] {
                if let Some(slot) = ends.get_mut(vertex.0 as usize) {
                    *slot += 1;
                }
            }
        }
        ends
    };
    let (ends_a, ends_b) = (valence(a), valence(b));
    for _ in 0..=work.vertices.len() {
        let mut around: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for (index, edge) in work.edges.iter().enumerate() {
            let Some(edge) = edge else { continue };
            around.entry(edge.start).or_default().push(index);
            around.entry(edge.end).or_default().push(index);
        }
        let mut changed = false;
        // Edges that were joined or removed in this pass: what is known
        // about their ends is out of date.
        let mut touched: BTreeSet<usize> = BTreeSet::new();
        for (vertex, edges) in around {
            let &[first_index, second_index] = edges.as_slice() else {
                continue;
            };
            if first_index == second_index
                || touched.contains(&first_index)
                || touched.contains(&second_index)
            {
                continue;
            }
            let (Some(Some(first)), Some(Some(second)), Some(made)) = (
                work.edges.get(first_index),
                work.edges.get(second_index),
                work.vertices.get(vertex),
            ) else {
                return Err(Stop::of(LOST));
            };
            // The operand's own vertex between two of its own edges.
            if let Origin::Kept { operand, vertex } = made.origin {
                let own = |source: EdgeSource| matches!(source, EdgeSource::Kept { operand: o, .. } if o == operand);
                let ends = match operand {
                    Operand::A => &ends_a,
                    Operand::B => &ends_b,
                };
                if ends.get(vertex.0 as usize) == Some(&2)
                    && own(first.source)
                    && own(second.source)
                {
                    continue;
                }
            }
            let Some(range) = joined(first, second, vertex, work, tol) else {
                continue;
            };
            let at_end = first.end == vertex;
            let far = if second.start == vertex {
                second.end
            } else {
                second.start
            };
            let source = first.source.min(second.source);
            let Some(Some(first)) = work.edges.get_mut(first_index) else {
                return Err(Stop::of(LOST));
            };
            first.range = range;
            first.source = source;
            if at_end {
                first.end = far;
            } else {
                first.start = far;
            }
            if let Some(slot) = work.edges.get_mut(second_index) {
                *slot = None;
            }
            // Wherever the second edge was used, the first is next to it
            // and now covers both.
            for face in work.faces.iter_mut().flatten() {
                for loop_ in &mut face.loops {
                    loop_.retain(|&(edge, _)| edge != second_index);
                }
            }
            touched.insert(first_index);
            touched.insert(second_index);
            changed = true;
        }
        if !changed {
            return Ok(());
        }
    }
    Ok(())
}

pub(super) fn merge(
    work: &mut Work,
    coincident: &BTreeMap<usize, Vec<(usize, bool)>>,
    a: &Body,
    b: &Body,
    tol: f64,
) -> Result<(), Stop> {
    merge_faces(work, coincident)?;
    merge_vertices(work, a, b, tol)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn splicing_an_edge_out_joins_two_loops_or_parts_one() {
        // Two squares side by side, sharing edge 9: forwards in one,
        // backwards in the other.
        let mut loops = vec![
            vec![(0, false), (9, false), (1, false), (2, false)],
            vec![(3, false), (4, false), (5, false), (9, true)],
        ];
        splice_out(&mut loops, 9).unwrap();
        assert_eq!(
            loops,
            [vec![
                (0, false),
                (3, false),
                (4, false),
                (5, false),
                (1, false),
                (2, false)
            ]]
        );
        // A loop that goes out along a bridge, around a hole and back:
        // without the bridge the hole's rim is a loop of its own.
        let mut loops = vec![vec![
            (0, false),
            (9, false),
            (7, true),
            (9, true),
            (1, false),
        ]];
        splice_out(&mut loops, 9).unwrap();
        assert_eq!(loops, [vec![(0, false), (1, false)], vec![(7, true)]]);
        // A disc in a ring: the rim goes, and with it both loops.
        let mut loops = vec![vec![(0, false)], vec![(9, true)], vec![(9, false)]];
        splice_out(&mut loops, 9).unwrap();
        assert_eq!(loops, [vec![(0, false)]]);
        // An edge used once cannot be spliced out.
        assert!(splice_out(&mut loops, 0).is_err());
    }

    use super::super::FaceSource;
    use super::super::sew::WorkFace;
    use craft3d_geom::{Line, Plane};
    use craft3d_math::{Frame, Vec3};
    use craft3d_topo::{EdgeId, FaceId};

    /// A face for [`work`]: its operand, its number there, whether it lies
    /// on the level plane (else on an upright one), and its loops.
    type Made = (Operand, u32, bool, Vec<Vec<(usize, bool)>>);

    /// A body in the making for the face merge alone (its vertices and
    /// curves play no part there): its faces, and per edge the arc it was
    /// sewn from, edges of one arc being the sewing's copies of it.
    fn work(faces: &[Made], arcs: &[usize]) -> Work {
        let line = Curve3::Line(Line::new(Vec3::ZERO, Vec3::X).unwrap());
        let level = Surface::Plane(Plane::new(Frame::WORLD));
        let upright = Surface::Plane(Plane::new(Frame::from_z(Vec3::ZERO, Vec3::X).unwrap()));
        Work {
            vertices: Vec::new(),
            edges: (0_u32..)
                .zip(arcs)
                .map(|(index, &arc)| {
                    Some(WorkEdge {
                        curve: line.clone(),
                        range: (0.0, 1.0),
                        start: 0,
                        end: 1,
                        source: EdgeSource::Kept {
                            operand: Operand::A,
                            edge: EdgeId(index),
                        },
                        arc,
                    })
                })
                .collect(),
            faces: faces
                .iter()
                .map(|(operand, face, on_level, loops)| {
                    let source = FaceSource {
                        operand: *operand,
                        face: FaceId(*face),
                    };
                    Some(WorkFace {
                        surface: if *on_level {
                            level.clone()
                        } else {
                            upright.clone()
                        },
                        reversed: false,
                        loops: loops.clone(),
                        source,
                        contributors: vec![source],
                    })
                })
                .collect(),
        }
    }

    /// The faces left, by their numbers in the work.
    fn left(work: &Work) -> Vec<usize> {
        (0..work.faces.len())
            .filter(|&f| work.faces.get(f).is_some_and(Option::is_some))
            .collect()
    }

    /// Whether some face's loops use both edges.
    fn one_face_uses(work: &Work, a: usize, b: usize) -> bool {
        work.faces.iter().flatten().any(|face| {
            let edges: Vec<usize> = face.loops.iter().flatten().map(|&(e, _)| e).collect();
            edges.contains(&a) && edges.contains(&b)
        })
    }

    #[test]
    fn a_face_is_never_on_both_sides_of_an_edge() {
        // The level tops of A (face 0) and B (face 2), coincident faces of
        // both, share edge 0 (where the blocks share their side). Along the
        // line where the blocks part, A's top and A's slanted side (face 1)
        // use edge 1, B's top and B's side (face 3) edge 2: two copies of
        // arc 9, the sewing's, one per fan.
        let faces = [
            (
                Operand::A,
                0,
                true,
                vec![vec![(0, false), (1, false), (3, false)]],
            ),
            (Operand::A, 1, false, vec![vec![(1, true), (5, false)]]),
            (
                Operand::B,
                0,
                true,
                vec![vec![(0, true), (2, true), (4, false)]],
            ),
            (Operand::B, 1, false, vec![vec![(2, false), (6, false)]]),
        ];
        let coincident = BTreeMap::from([(0, vec![(0, true)])]);
        let mut slit = work(&faces, &[0, 9, 9, 3, 4, 5, 6]);
        merge_faces(&mut slit, &coincident).unwrap();
        // Joined, one face would run along the line on both sides of it.
        assert_eq!(left(&slit), [0, 1, 2, 3]);
        assert!(!one_face_uses(&slit, 1, 2));
        // The same faces where edges 1 and 2 are not copies of one arc
        // (the line is two edges of the body, not one where its parts
        // touch): the tops are one face, edge 0 gone.
        let mut apart = work(&faces, &[0, 9, 10, 3, 4, 5, 6]);
        merge_faces(&mut apart, &coincident).unwrap();
        assert_eq!(left(&apart), [0, 1, 3]);
        assert!(one_face_uses(&apart, 1, 2));
        assert!(
            !apart
                .faces
                .iter()
                .flatten()
                .any(|face| { face.loops.iter().flatten().any(|&(e, _)| e == 0) })
        );
    }

    #[test]
    fn a_group_carries_the_copies_of_its_faces_to_what_it_joins() {
        // A's top in two pieces, 0 and 1 (one face of A, sharing edge 3);
        // piece 1 shares edge 0 with B's top (face 2), coincident. Piece 0
        // and B's top use copies 1 and 2 of arc 9 with faces 3 and 4. Edge
        // 0 is taken first, so piece 1 and B's top are one group before
        // piece 0 is asked about: the group must know B's copy.
        let faces = [
            (
                Operand::A,
                0,
                true,
                vec![vec![(3, false), (1, false), (5, false)]],
            ),
            (
                Operand::A,
                0,
                true,
                vec![vec![(3, true), (0, false), (6, false)]],
            ),
            (
                Operand::B,
                0,
                true,
                vec![vec![(0, true), (2, true), (7, false)]],
            ),
            (Operand::A, 1, false, vec![vec![(1, true), (8, false)]]),
            (Operand::B, 1, false, vec![vec![(2, false), (9, false)]]),
        ];
        let coincident = BTreeMap::from([(0, vec![(0, true)])]);
        let mut chain = work(&faces, &[0, 9, 9, 3, 4, 5, 6, 7, 8, 10]);
        merge_faces(&mut chain, &coincident).unwrap();
        // Piece 1 and B's top are one face; piece 0 stays apart.
        assert_eq!(left(&chain), [0, 1, 3, 4]);
        assert!(!one_face_uses(&chain, 1, 2));
    }

    #[test]
    fn a_group_keeps_its_copies_at_its_root_and_is_asked_there() {
        // A's top in two pieces, 0 and 1, and B's top in two, 2 and 3.
        // Edge 0 joins 0 and 2 first (the group's root is 0); edge 1 then
        // joins 1, which uses copy 3 of arc 9, to that group through 2, a
        // face that is not the root, from the root 1 of its own group;
        // edge 2 then asks whether 3, which uses copy 4, joins the group
        // through 2 again. The group's copies are kept at its root, 0, and
        // asked for there: 3 stays apart.
        let faces = [
            (
                Operand::A,
                0,
                true,
                vec![vec![(0, false), (5, false), (6, false)]],
            ),
            (
                Operand::A,
                0,
                true,
                vec![vec![(1, false), (3, false), (7, false)]],
            ),
            (
                Operand::B,
                0,
                true,
                vec![vec![(0, true), (1, true), (2, false), (8, false)]],
            ),
            (
                Operand::B,
                0,
                true,
                vec![vec![(2, true), (4, true), (9, false)]],
            ),
            (Operand::A, 1, false, vec![vec![(3, true), (10, false)]]),
            (Operand::B, 1, false, vec![vec![(4, false), (11, false)]]),
        ];
        let coincident = BTreeMap::from([(0, vec![(0, true)])]);
        let mut chain = work(&faces, &[0, 1, 2, 9, 9, 20, 21, 22, 23, 24, 25, 26]);
        merge_faces(&mut chain, &coincident).unwrap();
        // 0, 1 and 2 are one face; 3 stays apart.
        assert_eq!(left(&chain), [0, 3, 4, 5]);
        assert!(!one_face_uses(&chain, 3, 4));
    }

    #[test]
    fn two_faces_of_one_operand_stay_two_through_a_face_of_the_other() {
        // A half cylinder's caps, faces 3 and 4 of A on one level plane,
        // share A's edge 0 along the axis; B's bottom (face 2 of B), on the
        // same plane and coincident with both, shares edge 1 with the
        // first cap and edge 3 with the second. Edges 2, 4 and 5 go to
        // upright faces (A's far end uses 2 and 4).
        let faces = [
            (
                Operand::A,
                3,
                true,
                vec![vec![(0, false), (1, false), (2, false)]],
            ),
            (
                Operand::A,
                4,
                true,
                vec![vec![(0, true), (3, false), (4, false)]],
            ),
            (
                Operand::B,
                2,
                true,
                vec![vec![(1, true), (3, true), (5, false)]],
            ),
            (Operand::A, 0, false, vec![vec![(2, true), (4, true)]]),
            (Operand::B, 0, false, vec![vec![(5, true)]]),
        ];
        let coincident = BTreeMap::from([(3, vec![(2, true)]), (4, vec![(2, true)])]);
        let mut caps = work(&faces, &[0, 1, 2, 3, 4, 5]);
        merge_faces(&mut caps, &coincident).unwrap();
        // The first cap and B's bottom are one face (edge 1 gone); the
        // second cap stays apart, and with it A's edge between the caps
        // and the one it shares with B's bottom.
        assert_eq!(left(&caps), [0, 1, 3, 4]);
        assert!(one_face_uses(&caps, 0, 5));
        assert!(one_face_uses(&caps, 0, 3));
        assert!(
            !caps.faces.iter().flatten().any(|face| face
                .loops
                .iter()
                .flatten()
                .any(|&(e, _)| e == 1))
        );
        // Without A's edge between them (two caps that do not meet), both
        // join B's bottom: one face of the three.
        let apart = [
            (
                Operand::A,
                3,
                true,
                vec![vec![(6, false), (1, false), (2, false)]],
            ),
            (
                Operand::A,
                4,
                true,
                vec![vec![(7, true), (3, false), (4, false)]],
            ),
            (
                Operand::B,
                2,
                true,
                vec![vec![(1, true), (3, true), (5, false)]],
            ),
            (
                Operand::A,
                0,
                false,
                vec![vec![(2, true), (4, true), (6, true), (7, false)]],
            ),
            (Operand::B, 0, false, vec![vec![(5, true)]]),
        ];
        let mut joined = work(&apart, &[0, 1, 2, 3, 4, 5, 6, 7]);
        merge_faces(&mut joined, &coincident).unwrap();
        assert_eq!(left(&joined), [0, 3, 4]);
    }
}
