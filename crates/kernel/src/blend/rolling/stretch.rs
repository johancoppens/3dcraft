//! A stretch of a face a blend uses up exactly.
//!
//! A blend cuts back the faces beside its edge to its borders. Where a
//! part of a face is exactly as wide as the blend takes (a lip or a step
//! as high as the round's radius, a tab as wide as the chamfer's
//! distance, a strip between two rounds of half its width) while the face
//! goes on elsewhere, the border comes to lie on another edge of the face
//! along a stretch, from a vertex the two share (`cut_back` takes the
//! short edge between them whole) to where the shorter of the two ends.
//! The face's loop then runs out along one of them and straight back
//! along the other: a whisker of no width, which bounds nothing. Such a
//! loop is no simple closed curve (`craft3d_topo::check` says it *runs
//! over itself*), and until 2026-12-01 the blend handed that body on as
//! the kernel's error. Here the whisker is taken out of the loop, and
//! along it the faces across the two edges share one edge: the blend face
//! and the face that was beyond the stretch (or two blend faces, where
//! two rounds meet along it). [`super::used_up`] is the same step for a
//! face whose whole boundary cancels; a loop that would be left with
//! nothing is left to it.
//!
//! **Why this is general.** Nothing here asks what the curves or the
//! surfaces are, or how the two edges came to lie on each other. Two
//! coedges of one loop are taken only where the first arrives at a vertex
//! the second leaves, they are different edges, each used once by this
//! face and once by one other face (two different ones), and one of them,
//! from that vertex to its far end, is proven one curve within the
//! tolerance with the other from that vertex to the point where the
//! first's far vertex lies on it (`craft3d_geom::certify::curves_within`:
//! every point of either near the other, not sampled). Between two curves
//! that are one there is no region of the face on any surface, so taking
//! both out of the loop changes nothing the face bounds; what is left of
//! the longer edge goes on from the shorter's far vertex. The edge kept
//! along the stretch is proven on the surface of the face that takes it
//! (to the tolerance, `curve_on_surface`): the shorter edge itself on the
//! face across the longer, or else the stretch of the longer, as an edge
//! of its own, on the face across the shorter; where neither holds the
//! loop stays as it is and the blend is refused further on. Only faces
//! the body had and whose loops the blend changed are looked at, so a
//! face it did not touch stays as it was, bit for bit.
//!
//! **When.** After each chain of a blend is built, so that the next one
//! is built on faces bounded by their loops (its corner on what is left
//! of an edge, where the stretch ends, not on a second vertex in that
//! place); but for a stretch a chain still to build stands on ([`Hold`]:
//! the chains were laid out on the body as it was given), which waits for
//! the pass at the end. While a border is held to its face inside the
//! construction the stretch it makes is still in the loop: an edge of the
//! face that ends where the shorter edge of that stretch ends is not
//! taken to run over the longer one ([`joints`]).

// `!(x > 0.0)` is deliberate: unlike `x <= 0.0` it is also true for NaN.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use super::used_up::{changed, users};
use craft3d_geom::certify::{CurveBound, Within, curve_on_surface, curves_within};
use craft3d_math::{Tolerance, Vec3};
use craft3d_topo::{Body, Coedge, Edge, EdgeId, FaceId, LoopId, VertexId};
use std::collections::BTreeSet;

/// The cosine above which two edges are taken to leave a vertex the same
/// way, before anything is proven: a first look that passes every whisker
/// (the two leave it along one curve) and few corners of a face.
const LEAVE_ALIKE: f64 = 0.5;

/// Two edges of one loop that run out and back along one curve: `short`,
/// from `hinge` to its far vertex `far`, lies on `long` from `hinge` on.
#[derive(Clone, Copy)]
struct Lying {
    short: EdgeId,
    long: EdgeId,
    hinge: VertexId,
    /// The far vertex of `short`.
    far: VertexId,
    /// Where `far` lies on `long`, strictly inside it (its parameter);
    /// `None` when `long` ends there too (`gone`, or `far` itself).
    at: Option<f64>,
    /// The far vertex of `long` when it lies at `far` and is another
    /// vertex: the two become one, `far`.
    gone: Option<VertexId>,
}

/// What the chains of a blend still to be built stand on: their edges
/// (with the smooth edges at their joints and the third edges of their
/// meets) and the vertices those end in. The chains were laid out on the
/// body as it was given, so a stretch that is one of these edges, or that
/// has one of these vertices at its hinge or where it ends, is left in
/// its loop until they are built.
#[derive(Default)]
pub(super) struct Hold {
    pub edges: BTreeSet<EdgeId>,
    pub vertices: BTreeSet<VertexId>,
}

impl Hold {
    fn holds(&self, lying: &Lying) -> bool {
        self.edges.contains(&lying.short)
            || self.edges.contains(&lying.long)
            || self.vertices.contains(&lying.hinge)
            || self.vertices.contains(&lying.far)
            || lying.gone.is_some_and(|v| self.vertices.contains(&v))
    }
}

/// A stretch of one loop that cancels, with what taking it out needs.
struct Stretch {
    ring: LoopId,
    short: EdgeId,
    long: EdgeId,
    hinge: VertexId,
    far: VertexId,
    at: Option<f64>,
    gone: Option<VertexId>,
    /// The edge kept along the stretch: `short`, or else the stretch of
    /// `long`.
    keep_short: bool,
    /// The faces across the two edges.
    across_short: FaceId,
    across_long: FaceId,
}

/// Takes out of the loops of `body` every stretch a blend of `before` used
/// up exactly (see the module), but those `hold` holds: of the faces
/// `before` had, in those whose loops the blend changed. Returns the
/// edges kept along the stretches, which lie between other faces now.
pub(super) fn cancel_stretches(
    body: &mut Body,
    before: &Body,
    hold: &Hold,
    tolerance: &Tolerance,
) -> BTreeSet<EdgeId> {
    let mut kept = BTreeSet::new();
    let mut in_shell = vec![false; body.faces.len()];
    for shell in &body.shells {
        for face in &shell.faces {
            if let Some(flag) = in_shell.get_mut(face.0 as usize) {
                *flag = true;
            }
        }
    }
    for index in 0..before.faces.len().min(body.faces.len()) {
        let face = FaceId(u32::try_from(index).unwrap_or(u32::MAX));
        if !in_shell.get(index).copied().unwrap_or(false) || !changed(body, before, face) {
            continue;
        }
        // Each stretch takes a coedge out of the face's loops: at most as
        // many as they have.
        let most: usize = body
            .face(face)
            .map(|f| {
                f.loops
                    .iter()
                    .filter_map(|l| body.loop_(*l))
                    .map(|l| l.coedges.len())
                    .sum()
            })
            .unwrap_or(0);
        for _ in 0..most {
            let Some(found) = find(body, face, hold, tolerance) else {
                break;
            };
            let Some(edge) = apply(body, &found) else {
                break;
            };
            kept.insert(edge);
        }
    }
    kept
}

/// The first stretch of a loop of `face` that cancels and `hold` does not
/// hold.
fn find(body: &Body, face: FaceId, hold: &Hold, tolerance: &Tolerance) -> Option<Stretch> {
    for id in &body.face(face)?.loops {
        let Some(ring) = body.loop_(*id) else {
            continue;
        };
        let n = ring.coedges.len();
        // Two coedges that cancel are all of a loop: the whole face's
        // matter (`used_up`).
        if n < 3 {
            continue;
        }
        for i in 0..n {
            let (Some(a), Some(b)) = (ring.coedges.get(i), ring.coedges.get((i + 1) % n)) else {
                continue;
            };
            if let Some(found) = hinge(body, face, *id, *a, *b, hold, tolerance) {
                return Some(found);
            }
        }
    }
    None
}

/// Per stretch of a loop of `face` whose shorter edge ends strictly inside
/// the longer one: the longer edge, and the vertex in which the shorter
/// ends on it. Once the stretch is taken out, what is left of the longer
/// edge ends in that vertex, so an edge of the face that ends there too
/// meets it in a vertex, as any two edges of a loop may: it does not run
/// over it ([`super::keeps_clear`]).
pub(super) fn joints(body: &Body, face: FaceId, tolerance: &Tolerance) -> Vec<(EdgeId, VertexId)> {
    let mut found = Vec::new();
    let Some(data) = body.face(face) else {
        return found;
    };
    for id in &data.loops {
        let Some(ring) = body.loop_(*id) else {
            continue;
        };
        let n = ring.coedges.len();
        if n < 3 {
            continue;
        }
        for i in 0..n {
            let (Some(a), Some(b)) = (ring.coedges.get(i), ring.coedges.get((i + 1) % n)) else {
                continue;
            };
            if let Some(Lying {
                long,
                far,
                at: Some(_),
                ..
            }) = lies_along(body, *a, *b, tolerance)
            {
                found.push((long, far));
            }
        }
    }
    found
}

/// Whether the coedges `a` and `b` of one loop, `b` following `a`, run
/// out and back along one curve from the vertex between them, proven
/// (see the module).
fn lies_along(body: &Body, a: Coedge, b: Coedge, tolerance: &Tolerance) -> Option<Lying> {
    let tol = tolerance.linear;
    if a.edge == b.edge {
        return None;
    }
    let (ea, eb) = (body.edge(a.edge)?, body.edge(b.edge)?);
    if ea.start == ea.end || eb.start == eb.end {
        return None;
    }
    let (hinge, far_a) = if a.reversed {
        (ea.start, ea.end)
    } else {
        (ea.end, ea.start)
    };
    let (leaves, far_b) = if b.reversed {
        (eb.end, eb.start)
    } else {
        (eb.start, eb.end)
    };
    if leaves != hinge {
        return None;
    }
    // A first look: both leave the vertex the same way.
    let leaving = |e: &Edge| -> Option<Vec3> {
        let (t, sign) = if e.start == hinge {
            (e.range.0, 1.0)
        } else {
            (e.range.1, -1.0)
        };
        let (_, d) = e.curve.derivatives(t);
        (d * sign).normalized()
    };
    if !(leaving(ea)?.dot(leaving(eb)?) > LEAVE_ALIKE) {
        return None;
    }
    let (pa, pb) = (body.vertex(far_a)?.point, body.vertex(far_b)?.point);
    // Which of the two ends first: both in one place, or the far vertex
    // of one strictly inside the other.
    let inside = |e: &Edge, p: Vec3| -> Option<f64> {
        let (t, d) = e.curve.nearest_in(e.range, p)?;
        let (lo, hi) = e.range;
        let span = hi - lo;
        (d <= tol && t > lo + 1e-9 * span && t < hi - 1e-9 * span).then_some(t)
    };
    let (short, long, far, at, gone) = if far_a == far_b {
        (a.edge, b.edge, far_a, None, None)
    } else if pa.distance(pb) <= tol {
        // Two vertices in one place become one: not where an edge runs
        // between them.
        let joined = body
            .edges
            .iter()
            .any(|e| (e.start == far_a && e.end == far_b) || (e.start == far_b && e.end == far_a));
        if joined {
            return None;
        }
        (a.edge, b.edge, far_a, None, Some(far_b))
    } else if let Some(t) = inside(eb, pa) {
        (a.edge, b.edge, far_a, Some(t), None)
    } else if let Some(t) = inside(ea, pb) {
        (b.edge, a.edge, far_b, Some(t), None)
    } else {
        return None;
    };
    let (es, el) = (body.edge(short)?, body.edge(long)?);
    let stretch = stretch_of(el, hinge, at);
    let same_way = (es.start == hinge) == (el.start == hinge);
    let within = Within {
        target: tol,
        most: super::PROOF_PIECES,
    };
    curves_within(
        &CurveBound::new(&es.curve),
        es.range,
        &CurveBound::new(&el.curve),
        stretch,
        same_way,
        within,
    )
    .ok()?;
    Some(Lying {
        short,
        long,
        hinge,
        far,
        at,
        gone,
    })
}

/// Whether the coedges `a` and `b` of the loop `ring` of `face`, `b`
/// following `a`, run out and back along one curve from the vertex
/// between them ([`lies_along`]) and `hold` does not hold them, with all
/// that taking the stretch out needs.
fn hinge(
    body: &Body,
    face: FaceId,
    ring: LoopId,
    a: Coedge,
    b: Coedge,
    hold: &Hold,
    tolerance: &Tolerance,
) -> Option<Stretch> {
    let lying = lies_along(body, a, b, tolerance)?;
    if hold.holds(&lying) {
        return None;
    }
    let Lying {
        short,
        long,
        hinge,
        far,
        at,
        gone,
    } = lying;
    let (es, el) = (body.edge(short)?, body.edge(long)?);
    let stretch = stretch_of(el, hinge, at);
    let within = Within {
        target: tolerance.linear,
        most: super::PROOF_PIECES,
    };
    // Each used by this face once and by one other face, not the same.
    let across = |edge: EdgeId| -> Option<FaceId> {
        match users(body, edge).as_slice() {
            [x, y] if *x == face && *y != face => Some(*y),
            [x, y] if *y == face && *x != face => Some(*x),
            _ => None,
        }
    };
    let (across_short, across_long) = (across(short)?, across(long)?);
    if across_short == across_long {
        return None;
    }
    let on = |curve: &craft3d_geom::Curve3, range: (f64, f64), face: FaceId| -> bool {
        body.face(face).is_some_and(|f| {
            curve_on_surface(
                &CurveBound::new(curve),
                range,
                &f.surface,
                None,
                &[],
                within,
            )
            .is_ok()
        })
    };
    let keep_short = on(&es.curve, es.range, across_long);
    if !keep_short && !on(&el.curve, stretch, across_short) {
        return None;
    }
    Some(Stretch {
        ring,
        short,
        long,
        hinge,
        far,
        at,
        gone,
        keep_short,
        across_short,
        across_long,
    })
}

/// The range of `long` from its end at `hinge` to `at` (all of it for
/// `None`).
fn stretch_of(long: &Edge, hinge: VertexId, at: Option<f64>) -> (f64, f64) {
    match at {
        None => long.range,
        Some(t) if long.start == hinge => (long.range.0, t),
        Some(t) => (t, long.range.1),
    }
}

/// The loop of `face` that uses `edge`, the place of that coedge in it
/// and the coedge.
fn place_in(body: &Body, face: FaceId, edge: EdgeId) -> Option<(LoopId, usize, Coedge)> {
    for id in &body.face(face)?.loops {
        let Some(ring) = body.loop_(*id) else {
            continue;
        };
        if let Some(place) = ring.coedges.iter().position(|c| c.edge == edge) {
            return Some((*id, place, *ring.coedges.get(place)?));
        }
    }
    None
}

/// Takes the stretch `s` out of its loop (see the module); the edge kept
/// along it. `None`, with nothing changed, where the body is not as
/// [`hinge`] found it.
fn apply(body: &mut Body, s: &Stretch) -> Option<EdgeId> {
    let es = body.edge(s.short)?.clone();
    let el = body.edge(s.long)?.clone();
    let long_from_hinge = el.start == s.hinge;
    let short_from_hinge = es.start == s.hinge;
    let (ring_long, place_long, co_long) = place_in(body, s.across_long, s.long)?;
    let (ring_short, place_short, co_short) = place_in(body, s.across_short, s.short)?;
    // Whether the face across the longer edge runs its stretch first, and
    // whether the face across the shorter runs it away from the hinge.
    let stretch_first = long_from_hinge != co_long.reversed;
    let short_leaves = short_from_hinge != co_short.reversed;
    let new_id = EdgeId(u32::try_from(body.edges.len()).ok()?);
    // The edge kept along the stretch, and whether it runs from the hinge
    // along its curve.
    let (kept, kept_from_hinge) = match (s.keep_short, s.at) {
        (true, _) => (s.short, short_from_hinge),
        (false, Some(_)) => (new_id, long_from_hinge),
        (false, None) => (s.long, long_from_hinge),
    };
    // Nothing fails from here on.
    if let (false, Some(t)) = (s.keep_short, s.at) {
        // The stretch of the longer edge as an edge of its own.
        body.edges.push(if long_from_hinge {
            Edge {
                curve: el.curve.clone(),
                range: (el.range.0, t),
                start: s.hinge,
                end: s.far,
            }
        } else {
            Edge {
                curve: el.curve.clone(),
                range: (t, el.range.1),
                start: s.far,
                end: s.hinge,
            }
        });
    }
    if let Some(t) = s.at {
        // What is left of the longer edge goes on from the shorter's far
        // vertex.
        if let Some(slot) = body.edges.get_mut(s.long.0 as usize) {
            if long_from_hinge {
                slot.range.0 = t;
                slot.start = s.far;
            } else {
                slot.range.1 = t;
                slot.end = s.far;
            }
        }
    }
    if let Some(gone) = s.gone {
        for edge in &mut body.edges {
            if edge.start == gone {
                edge.start = s.far;
            }
            if edge.end == gone {
                edge.end = s.far;
            }
        }
    }
    // The face across the longer edge: the kept edge along the stretch,
    // beside what is left of the longer one or in its place.
    if kept != s.long
        && let Some(ring) = body.loops.get_mut(ring_long.0 as usize)
    {
        // Run as that face ran the stretch: away from the hinge where it
        // ran it first.
        let coedge = Coedge {
            edge: kept,
            reversed: stretch_first != kept_from_hinge,
        };
        match s.at {
            Some(_) if stretch_first => ring.coedges.insert(place_long, coedge),
            Some(_) => ring.coedges.insert(place_long + 1, coedge),
            None => {
                if let Some(slot) = ring.coedges.get_mut(place_long) {
                    *slot = coedge;
                }
            }
        }
    }
    // The face across the shorter edge: the kept edge in its place.
    if kept != s.short
        && let Some(ring) = body.loops.get_mut(ring_short.0 as usize)
        && let Some(slot) = ring.coedges.get_mut(place_short)
    {
        *slot = Coedge {
            edge: kept,
            reversed: short_leaves != kept_from_hinge,
        };
    }
    // The face itself: the shorter edge goes, and the longer with it
    // where both end in one place.
    if let Some(ring) = body.loops.get_mut(s.ring.0 as usize) {
        ring.coedges
            .retain(|c| c.edge != s.short && (s.at.is_some() || c.edge != s.long));
    }
    // An edge nothing uses any more ends nowhere (`compact` drops it).
    let unused = match (s.keep_short, s.at) {
        (true, Some(_)) => None,
        (true, None) => Some(s.long),
        (false, _) => Some(s.short),
    };
    if let Some(edge) = unused
        && let Some(slot) = body.edges.get_mut(edge.0 as usize)
    {
        slot.start = VertexId(u32::MAX);
        slot.end = VertexId(u32::MAX);
    }
    Some(kept)
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::panic, clippy::indexing_slicing)]
    use super::*;
    use craft3d_geom::{Curve3, Line, Plane, Surface};
    use craft3d_math::Frame;
    use craft3d_topo::{BodyKind, Face, Loop, Shell, Vertex};

    fn coedge(edge: u32, reversed: bool) -> Coedge {
        Coedge {
            edge: EdgeId(edge),
            reversed,
        }
    }

    fn straight(from: (u32, [f64; 2]), to: (u32, [f64; 2])) -> Edge {
        let a = Vec3::new(from.1[0], from.1[1], 0.0);
        let b = Vec3::new(to.1[0], to.1[1], 0.0);
        Edge {
            curve: Curve3::Line(Line::through(a, b).unwrap()),
            range: (0.0, a.distance(b)),
            start: VertexId(from.0),
            end: VertexId(to.0),
        }
    }

    /// The plane y = 0, which holds the x axis.
    fn upright() -> Surface {
        let frame = Frame::new(
            Vec3::ZERO,
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
        );
        Surface::Plane(Plane::new(frame.unwrap()))
    }

    /// The plane z = 5, which does not.
    fn above() -> Surface {
        Surface::Plane(Plane::new(
            Frame::WORLD.at(Vec3::new(0.0, 0.0, 5.0)).unwrap(),
        ))
    }

    /// A flat face in z = 0 whose loop runs out along the x axis and back
    /// (edge 0 out, edge 1 back), then round a region; a face across each
    /// of the two, on `across`. And the same before the blend, when the
    /// first face had neither (so the blend changed it).
    fn bodies(points: &[[f64; 2]], edges: Vec<Edge>, across: [Surface; 2]) -> (Body, Body) {
        let face = |surface: Surface, l: u32| Face {
            surface,
            reversed: false,
            loops: vec![LoopId(l)],
        };
        let [x, y] = across;
        let all: Vec<Coedge> = (0..edges.len() as u32).map(|i| coedge(i, false)).collect();
        let body = |first: Vec<Coedge>| Body {
            kind: BodyKind::Solid,
            vertices: points
                .iter()
                .map(|p| Vertex {
                    point: Vec3::new(p[0], p[1], 0.0),
                })
                .collect(),
            edges: edges.clone(),
            loops: vec![
                Loop { coedges: first },
                Loop {
                    coedges: vec![coedge(0, true)],
                },
                Loop {
                    coedges: vec![coedge(1, true)],
                },
            ],
            faces: vec![
                face(Surface::Plane(Plane::new(Frame::WORLD)), 0),
                face(x.clone(), 1),
                face(y.clone(), 2),
            ],
            shells: vec![Shell {
                faces: vec![FaceId(0), FaceId(1), FaceId(2)],
            }],
            tolerances: Default::default(),
        };
        (body(all.clone()), body(all.into_iter().skip(2).collect()))
    }

    /// The border (edge 0, from (4, 0) to (10, 0)) lies on the first 6 of
    /// the edge that runs back from (10, 0) to (0, 0); what is left of the
    /// face is the rectangle 4 × 5.
    fn part(across: [Surface; 2]) -> (Body, Body) {
        let p = [[4.0, 0.0], [10.0, 0.0], [0.0, 0.0], [0.0, 5.0], [4.0, 5.0]];
        let at = |i: usize| (i as u32, p[i]);
        bodies(
            &p,
            vec![
                straight(at(0), at(1)),
                straight(at(1), at(2)),
                straight(at(2), at(3)),
                straight(at(3), at(4)),
                straight(at(4), at(0)),
            ],
            across,
        )
    }

    /// Both run between (4, 0) and (10, 0), the edge back to the border's
    /// own vertex or (`twice`) to another in its place; a triangle is
    /// left.
    fn whole(across: [Surface; 2], twice: bool) -> (Body, Body) {
        let p = [[4.0, 0.0], [10.0, 0.0], [4.0, 5.0], [0.0, 0.0], [4.0, 0.0]];
        let at = |i: usize| (i as u32, p[i]);
        let back = if twice { 4 } else { 0 };
        bodies(
            &p,
            vec![
                straight(at(0), at(1)),
                straight(at(1), at(back)),
                straight(at(back), at(2)),
                straight(at(2), at(3)),
                straight(at(3), at(0)),
            ],
            across,
        )
    }

    fn tolerance() -> Tolerance {
        Tolerance::new(1e-6, 1e-9).unwrap()
    }

    #[test]
    fn the_border_is_kept_where_it_lies_on_the_face_beyond() {
        let (mut body, before) = part([above(), upright()]);
        let kept = cancel_stretches(&mut body, &before, &Hold::default(), &tolerance());
        assert_eq!(kept.into_iter().collect::<Vec<_>>(), [EdgeId(0)]);
        assert_eq!(body.edges.len(), 5);
        // What is left of the long edge goes on from the border's far
        // vertex.
        assert_eq!(body.edges[1].start, VertexId(0));
        assert_eq!(body.edges[1].range, (6.0, 10.0));
        assert_eq!(
            body.loops[0].coedges,
            [
                coedge(1, false),
                coedge(2, false),
                coedge(3, false),
                coedge(4, false)
            ]
        );
        assert_eq!(body.loops[1].coedges, [coedge(0, true)]);
        // The face beyond runs the rest of its edge, then the border.
        assert_eq!(body.loops[2].coedges, [coedge(1, true), coedge(0, false)]);
    }

    #[test]
    fn the_stretch_of_the_long_edge_is_kept_where_the_border_is_not_on_the_face_beyond() {
        let (mut body, before) = part([upright(), above()]);
        let kept = cancel_stretches(&mut body, &before, &Hold::default(), &tolerance());
        assert_eq!(kept.into_iter().collect::<Vec<_>>(), [EdgeId(5)]);
        assert_eq!(body.edges.len(), 6);
        assert_eq!(body.edges[5].range, (0.0, 6.0));
        assert_eq!(
            (body.edges[5].start, body.edges[5].end),
            (VertexId(1), VertexId(0))
        );
        assert_eq!(body.edges[1].start, VertexId(0));
        assert_eq!(body.edges[1].range, (6.0, 10.0));
        assert_eq!(body.loops[0].coedges.len(), 4);
        assert_eq!(body.loops[0].coedges[0], coedge(1, false));
        // The blend face takes the stretch where it had the border, the
        // face beyond runs its edge in two pieces.
        assert_eq!(body.loops[1].coedges, [coedge(5, false)]);
        assert_eq!(body.loops[2].coedges, [coedge(1, true), coedge(5, true)]);
        assert_eq!(body.edges[0].start, VertexId(u32::MAX));
    }

    #[test]
    fn a_stretch_that_lies_on_neither_face_across_stays() {
        let (mut body, before) = part([above(), above()]);
        let same = body.clone();
        assert!(cancel_stretches(&mut body, &before, &Hold::default(), &tolerance()).is_empty());
        assert_eq!(body, same);
        // Unchanged since before: not looked at.
        let (mut body, _) = part([above(), upright()]);
        let same = body.clone();
        assert!(cancel_stretches(&mut body, &same, &Hold::default(), &tolerance()).is_empty());
        assert_eq!(body, same);
    }

    #[test]
    fn two_edges_that_end_in_one_place_both_go() {
        for twice in [false, true] {
            // The border kept.
            let (mut body, before) = whole([above(), upright()], twice);
            let kept = cancel_stretches(&mut body, &before, &Hold::default(), &tolerance());
            assert_eq!(kept.into_iter().collect::<Vec<_>>(), [EdgeId(0)], "{twice}");
            assert_eq!(
                body.loops[0].coedges,
                [coedge(2, false), coedge(3, false), coedge(4, false)],
                "{twice}"
            );
            assert_eq!(body.loops[2].coedges, [coedge(0, false)], "{twice}");
            assert_eq!(body.edges[1].start, VertexId(u32::MAX), "{twice}");
            // Two vertices in one place are one.
            assert_eq!(body.edges[2].start, VertexId(0), "{twice}");
            // The edge back kept.
            let (mut body, before) = whole([upright(), above()], twice);
            let kept = cancel_stretches(&mut body, &before, &Hold::default(), &tolerance());
            assert_eq!(kept.into_iter().collect::<Vec<_>>(), [EdgeId(1)], "{twice}");
            assert_eq!(body.loops[0].coedges.len(), 3, "{twice}");
            assert_eq!(body.loops[1].coedges, [coedge(1, false)], "{twice}");
            assert_eq!(body.loops[2].coedges, [coedge(1, true)], "{twice}");
            assert_eq!(body.edges[1].end, VertexId(0), "{twice}");
            assert_eq!(body.edges[0].start, VertexId(u32::MAX), "{twice}");
        }
    }

    #[test]
    fn a_stretch_a_chain_still_to_build_stands_on_stays() {
        // Its longer edge, its shorter edge, its hinge or the vertex where
        // it ends held: left in the loop; another edge or vertex held:
        // taken out.
        let held = |edges: &[u32], vertices: &[u32]| Hold {
            edges: edges.iter().map(|e| EdgeId(*e)).collect(),
            vertices: vertices.iter().map(|v| VertexId(*v)).collect(),
        };
        for hold in [
            held(&[1], &[]),
            held(&[0], &[]),
            held(&[], &[1]),
            held(&[], &[0]),
        ] {
            let (mut body, before) = part([above(), upright()]);
            let same = body.clone();
            assert!(cancel_stretches(&mut body, &before, &hold, &tolerance()).is_empty());
            assert_eq!(body, same);
        }
        let (mut body, before) = part([above(), upright()]);
        let kept = cancel_stretches(&mut body, &before, &held(&[3], &[2, 4]), &tolerance());
        assert_eq!(kept.into_iter().collect::<Vec<_>>(), [EdgeId(0)]);
    }

    #[test]
    fn a_corner_of_a_face_is_no_stretch() {
        // The rectangle alone: every pair of its edges turns a corner.
        let p = [[0.0, 0.0], [4.0, 0.0], [4.0, 5.0], [0.0, 5.0]];
        let at = |i: usize| (i as u32, p[i]);
        let (mut body, _) = bodies(
            &p,
            vec![
                straight(at(0), at(1)),
                straight(at(1), at(2)),
                straight(at(2), at(3)),
                straight(at(3), at(0)),
            ],
            [above(), upright()],
        );
        let mut before = body.clone();
        before.loops[0].coedges.clear();
        let same = body.clone();
        assert!(cancel_stretches(&mut body, &before, &Hold::default(), &tolerance()).is_empty());
        assert_eq!(body, same);
    }
}
