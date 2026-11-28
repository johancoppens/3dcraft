//! Small questions every operation asks of a body: which faces use an
//! edge, which vertices and edges bound a face, whether two such lists
//! share an entity, and which way a face points out of the body near a
//! point.

use crate::{Body, Coedge, EdgeId, Face, FaceId, VertexId};
use craft3d_geom::GeomError;
use craft3d_math::Vec3;

/// One use of an edge by a loop of a face.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EdgeUse {
    pub face: FaceId,
    /// The loop runs against the edge's direction.
    pub reversed: bool,
}

/// Per edge of `body`, every use of it by a loop of a face, in face order
/// and within a face in loop order (twice for a seam).
pub fn edge_uses(body: &Body) -> Vec<Vec<EdgeUse>> {
    per_edge(body, |face, coedge| EdgeUse {
        face,
        reversed: coedge.reversed,
    })
}

/// Per edge of `body`, the faces that use it, in face order (twice the
/// same face for a seam).
pub fn edge_faces(body: &Body) -> Vec<Vec<FaceId>> {
    per_edge(body, |face, _| face)
}

/// Per edge of `body`, `item` of every use of it, in face order and within
/// a face in loop order.
fn per_edge<T: Clone>(body: &Body, item: impl Fn(FaceId, &Coedge) -> T) -> Vec<Vec<T>> {
    let mut uses: Vec<Vec<T>> = vec![Vec::new(); body.edges.len()];
    for (index, face) in body.faces.iter().enumerate() {
        let id = FaceId(u32::try_from(index).unwrap_or(u32::MAX));
        for coedge in face
            .loops
            .iter()
            .filter_map(|l| body.loop_(*l))
            .flat_map(|l| &l.coedges)
        {
            if let Some(list) = uses.get_mut(coedge.edge.0 as usize) {
                list.push(item(id, coedge));
            }
        }
    }
    uses
}

/// The vertices of face `face`: the ends of the edges its loops use,
/// ascending and each once (none for a face, a loop or an edge that is not
/// there).
pub fn face_vertices(body: &Body, face: FaceId) -> Vec<VertexId> {
    let mut found: Vec<VertexId> = body
        .face(face)
        .into_iter()
        .flat_map(|f| &f.loops)
        .filter_map(|&l| body.loop_(l))
        .flat_map(|l| &l.coedges)
        .filter_map(|c| body.edge(c.edge))
        .flat_map(|e| [e.start, e.end])
        .collect();
    found.sort_unstable();
    found.dedup();
    found
}

/// The edges face `face`'s loops use, ascending and each once (none for a
/// face or a loop that is not there; an edge id a loop holds is listed
/// whether or not the edge is there).
pub fn face_edges(body: &Body, face: FaceId) -> Vec<EdgeId> {
    let mut found: Vec<EdgeId> = body
        .face(face)
        .into_iter()
        .flat_map(|f| &f.loops)
        .filter_map(|&l| body.loop_(l))
        .flat_map(|l| l.coedges.iter().map(|c| c.edge))
        .collect();
    found.sort_unstable();
    found.dedup();
    found
}

/// Whether two ascending lists (such as [`face_vertices`] of two faces)
/// hold a value in common: the shorter looked up in the longer.
pub fn share<T: Ord>(a: &[T], b: &[T]) -> bool {
    let (few, many) = if a.len() <= b.len() { (a, b) } else { (b, a) };
    few.iter().any(|v| many.binary_search(v).is_ok())
}

/// The values both ascending lists hold, ascending, merged in one pass.
pub fn common<T: Ord + Copy>(a: &[T], b: &[T]) -> Vec<T> {
    let (mut i, mut j, mut out) = (0, 0, Vec::new());
    while let (Some(&x), Some(&y)) = (a.get(i), b.get(j)) {
        match x.cmp(&y) {
            std::cmp::Ordering::Less => i += 1,
            std::cmp::Ordering::Greater => j += 1,
            std::cmp::Ordering::Equal => {
                out.push(x);
                i += 1;
                j += 1;
            }
        }
    }
    out
}

/// The parameters of a point of a face and the face's unit outward normal
/// there.
pub type Outward = ((f64, f64), Vec3);

impl Face {
    /// The parameters of the point of the face's surface nearest `p`, and
    /// the face's unit outward normal there (the surface's, turned round
    /// for a reversed face). `Ok(None)` where the surface has no normal
    /// there (a cone's apex); `Err` when `p` cannot be projected.
    pub fn nearest(&self, p: Vec3) -> Result<Option<Outward>, GeomError> {
        let (u, v) = self.surface.project(p)?;
        Ok(self
            .surface
            .normal(u, v)
            .map(|normal| ((u, v), if self.reversed { -normal } else { normal })))
    }

    /// The face's unit outward normal at the point of it nearest `p`:
    /// [`Face::nearest`], `None` where there is none.
    pub fn outward(&self, p: Vec3) -> Option<Vec3> {
        self.nearest(p).ok().flatten().map(|(_, normal)| normal)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::BodyKind;
    use craft3d_geom::{Curve3, Line, Plane, Surface};
    use craft3d_math::{Frame, Vec3};

    /// Two triangles on one edge, the second's loop run against the order
    /// of its edges' ids and using one of them twice, and a third face
    /// whose loop holds an edge that is not there: each face's vertices and
    /// edges ascending and each once (the edge that is not there listed,
    /// no vertex for it), and the two triangles share the ends of the edge
    /// between them, and that edge, and nothing with the third.
    #[test]
    fn a_face_lists_its_vertices_and_edges_ascending_and_each_once() {
        let mut body = Body::new(BodyKind::Sheet);
        let v: Vec<VertexId> = [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0)]
            .iter()
            .map(|&(x, y)| body.add_vertex(Vec3::new(x, y, 0.0)))
            .collect();
        let line = Curve3::Line(Line::new(Vec3::ZERO, Vec3::X).unwrap());
        let mut edge = |a: usize, b: usize| body.add_edge(line.clone(), (0.0, 1.0), v[a], v[b]);
        let e = [edge(0, 1), edge(1, 2), edge(2, 0), edge(2, 3), edge(3, 1)];
        let uses = |list: &[(EdgeId, bool)]| -> Vec<Coedge> {
            list.iter()
                .map(|&(edge, reversed)| Coedge { edge, reversed })
                .collect()
        };
        let first = body.add_loop(uses(&[(e[0], false), (e[1], false), (e[2], false)]));
        let second = body.add_loop(uses(&[
            (e[4], true),
            (e[3], true),
            (e[1], true),
            (e[4], true),
        ]));
        let third = body.add_loop(uses(&[(EdgeId(99), false), (e[0], false)]));
        let plane = Surface::Plane(Plane::new(Frame::WORLD));
        let f = [first, second, third].map(|l| body.add_face(plane.clone(), false, vec![l]));
        assert_eq!(face_vertices(&body, f[0]), vec![v[0], v[1], v[2]]);
        assert_eq!(face_vertices(&body, f[1]), vec![v[1], v[2], v[3]]);
        assert_eq!(face_vertices(&body, f[2]), vec![v[0], v[1]]);
        assert_eq!(face_edges(&body, f[0]), vec![e[0], e[1], e[2]]);
        assert_eq!(face_edges(&body, f[1]), vec![e[1], e[3], e[4]]);
        assert_eq!(face_edges(&body, f[2]), vec![e[0], EdgeId(99)]);
        assert!(
            face_vertices(&body, FaceId(7)).is_empty() && face_edges(&body, FaceId(7)).is_empty()
        );
        let (a, b) = (face_vertices(&body, f[0]), face_vertices(&body, f[1]));
        assert!(share(&a, &b) && share(&b, &a));
        assert_eq!(common(&a, &b), vec![v[1], v[2]]);
        let (a, b) = (face_edges(&body, f[0]), face_edges(&body, f[1]));
        assert_eq!(common(&a, &b), vec![e[1]]);
        let third = face_edges(&body, f[2]);
        assert!(!share(&b, &third) && common(&b, &third).is_empty());
        assert!(!share::<u32>(&[], &[1, 2]) && common::<u32>(&[1, 3, 5], &[2, 3, 4, 5]) == [3, 5]);
    }
}
