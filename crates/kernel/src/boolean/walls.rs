//! Whether two faces of one shell are joined at a place: the one reading
//! of the developer's rule of 2026-10-18, asked by every look that needs
//! it (consolidation, 2026-11-29).
//!
//! In a manifold every point of a shell is inside one face, on one edge
//! (two faces) or at one vertex (the faces around it), so two faces of one
//! shell at one place with nothing of theirs in common there are two walls
//! of the shell that meet: zero thickness, refused (2026-10-15). Something
//! of theirs joins them at the place, and nothing is refused for it, where
//!
//! - a vertex of both lies within four times the tolerance of it, or an
//!   edge of both passes that near ([`Walls::joined`]);
//! - an edge of both makes a wedge that reaches it ([`Walls::wedged`]: a
//!   wedge or a groove, a wall that thins to a knife edge, a corner of a
//!   face sharper than the tolerance resolves).
//!
//! An edge's point nearest the place is the nearest point of the edge's
//! piece within its range (`outline::nearest`: closed forms for a line and
//! a circle, branch and bound for an ellipse and a spline, the pieces
//! carried on past a spline's domain), the distance to the edge as a set
//! of points; an edge whose nearest point is not found (a spline whose
//! search runs out) joins nothing, so that a search that fails never lets
//! a touch be built.
//!
//! Who asks, and what each adds around the reading:
//!
//! - `zero_thickness`'s second half, `within_a_shell` (`mod.rs`), for two
//!   faces both at a place of the section: joined there, or their feet
//!   further apart than twice the tolerance, or wedged, or the material
//!   between them thinning to nothing (`walls_apart`), or joined through a
//!   third face at the place (the wedge read with `opening`);
//! - the face operations' look (`section/itself.rs`), through `Contacts`,
//!   which asks `within_a_shell` of one pair;
//! - the near look (`near.rs` › `Topo::joined_at`), for the walls around
//!   each of two entities that come within twice the tolerance of each
//!   other, at the place between their two points, the gap their distance:
//!   joined or wedged, without `walls_apart` or a third face.

use super::face_id;
use super::outline;
use super::regions::ANGLE_GUARD;
use craft3d_math::Vec3;
use craft3d_topo::{Body, EdgeId};

/// Face `f`'s box grown by `near` on every side: the faces' boxes of
/// `zero_thickness`, whose diagonals are the faces' sizes the reading
/// takes a tenth of ([`Walls::tenth`]). `None` where the face has none.
pub(super) fn grown_box(body: &Body, f: usize, near: f64) -> Option<(Vec3, Vec3)> {
    body.face_bbox(face_id(f)).ok().and_then(|b| {
        b.corners().map(|(lo, hi)| {
            let grow = Vec3::new(near, near, near);
            (lo - grow, hi + grow)
        })
    })
}

/// The reading of two faces of one shell at a place, for one body.
#[derive(Clone, Copy)]
pub(super) struct Walls<'w> {
    body: &'w Body,
    /// Twice the tolerance: the distance within which a place is at a
    /// face, and two faces' feet are at each other.
    near: f64,
    /// Per face, [`grown_box`], where the asker has them made; made as
    /// they are asked for otherwise.
    boxes: Option<&'w [Option<(Vec3, Vec3)>]>,
}

impl<'w> Walls<'w> {
    /// The reading of `body`'s faces, `near` twice the tolerance, with the
    /// faces' [`grown_box`]es where they are made.
    pub(super) fn new(
        body: &'w Body,
        near: f64,
        boxes: Option<&'w [Option<(Vec3, Vec3)>]>,
    ) -> Walls<'w> {
        Walls { body, near, boxes }
    }

    /// How near a vertex or an edge of both joins two faces at a place:
    /// four times the tolerance, twice what "at" is, which covers faces
    /// that meet at an edge at 29° or more (sharper ones by the wedge).
    fn reach(&self) -> f64 {
        2.0 * self.near
    }

    /// Face `f`'s size: the diagonal of its [`grown_box`], 0 where it has
    /// none.
    fn size(&self, f: usize) -> f64 {
        let grown = match self.boxes {
            Some(boxes) => boxes.get(f).copied().flatten(),
            None => grown_box(self.body, f, self.near),
        };
        grown.map_or(0.0, |(lo, hi)| lo.distance(hi))
    }

    /// A tenth of the smaller of faces `f` and `g`, which keeps a reading
    /// about a place local: how far the wedge's first reading reaches
    /// ([`Walls::wedged`]), and how far off the place `walls_apart` looks.
    pub(super) fn tenth(&self, f: usize, g: usize) -> f64 {
        0.1 * self.size(f).min(self.size(g))
    }

    /// The point of edge `e` nearest `place` within the edge's range, and
    /// its distance from `place`; `None` where it is not found.
    fn nearest(&self, e: u32, place: Vec3) -> Option<(Vec3, f64)> {
        let edge = self.body.edge(EdgeId(e))?;
        let (t, _) = outline::nearest(&edge.curve, edge.range, place)?;
        let q = edge.curve.eval(t);
        Some((q, q.distance(place)))
    }

    /// Whether `vertices` and `edges`, those two faces have in common
    /// (ascending, each once), join them at `place`: a vertex within four
    /// times the tolerance of it, or an edge that passes that near (its
    /// box first, then its nearest point).
    pub(super) fn joined(&self, vertices: &[u32], edges: &[u32], place: Vec3) -> bool {
        let reach = self.reach();
        let by_vertex = vertices.iter().any(|&v| {
            self.body
                .vertices
                .get(v as usize)
                .is_some_and(|vertex| vertex.point.distance(place) <= reach)
        });
        by_vertex
            || edges.iter().any(|&e| {
                self.body
                    .edge_bbox(EdgeId(e))
                    .is_ok_and(|b| b.contains(place, reach))
                    && self.nearest(e, place).is_some_and(|(_, d)| d <= reach)
            })
    }

    /// Whether one of `edges`, edges faces `f` and `g` have in common,
    /// joins them at `place` by the wedge they make at it, `gap` the
    /// distance between the two faces there.
    ///
    /// Faces that meet at a shared edge at an angle θ (between the planes
    /// they leave it in) stay within `near` of each other for
    /// `near / (2 sin(θ/2))` from it: past the reach of [`Walls::joined`]
    /// below about 29°. So a shared edge joins them at the place also when
    /// the place is within `near / sin(θ/2)` of the edge (twice that, for
    /// margin), θ read from the outward normals at the edge's point nearest
    /// the place (sin(θ/2) = sqrt((1 + n_f · n_g) / 2) for faces that leave
    /// the edge on one side of each other), up to `most`, a tenth of the
    /// smaller face ([`Walls::tenth`]) or four times the tolerance where
    /// that is more: one sliver of a wedge or a groove, not two walls. The
    /// edge's point nearest the place is the nearest point of its piece
    /// within its range, which is an end of it where nothing between the
    /// ends is nearer: the distance to the edge as a set of points (a
    /// wedge whose edge a third face cuts short at a vertex is still a
    /// wedge about that vertex, the Garabit pier's diagonal, 2026-10-21).
    /// Where the faces have no normal there (an apex, a pole) `most` is the
    /// margin.
    ///
    /// Beyond `most` a shared edge still joins the faces at the place when
    /// `gap` is at least half of what two planes leaving the edge at θ
    /// have at that distance (`2 d sin(θ/2)`): they do not come back
    /// towards each other, the gap is the wedge's (a crack between faces at
    /// 1.19°, cut short by a third face 55 µm from a corner of a face that
    /// is itself that small: the Garabit pier's diagonal, 2026-10-21); it
    /// reads a wedge only at a place further from the edge than four times
    /// the tolerance (a place on the edge is joined there by
    /// [`Walls::joined`], or not at all: two blocks of a grid that share an
    /// edge). That reading, by the gap, asks the faces to open at the edge
    /// (sin(θ/2) above `ANGLE_GUARD`, the guard tangency is read by): by it
    /// faces tangent there make no wedge, and two gaps that meet where
    /// faces touch tangentially are two walls of the shell that meet (the
    /// block on a saddle's tangent plane). The first reading, within
    /// `most`, does not ask it: for faces tangent at the edge its margin
    /// `near / sin(θ/2)` has no bound, so they are joined anywhere within
    /// `most` of the edge (a wall that thins to a knife edge is one wall).
    ///
    /// With `opening` (`within_a_shell`'s reading through a third face)
    /// only the reading by the gap counts, so there faces tangent at the
    /// edge make no wedge at all; the near look asks without it.
    pub(super) fn wedged(
        &self,
        f: usize,
        g: usize,
        edges: &[u32],
        place: Vec3,
        gap: f64,
        opening: bool,
    ) -> bool {
        let (near, reach) = (self.near, self.reach());
        let most = self.tenth(f, g).max(reach);
        let body = self.body;
        let faces = body.face(face_id(f)).zip(body.face(face_id(g)));
        edges.iter().any(|&e| {
            // An edge further than `most` joins nothing here by its box,
            // only by the wedge's gap below.
            let within = body
                .edge_bbox(EdgeId(e))
                .is_ok_and(|b| b.contains(place, most));
            let Some((q, d)) = self.nearest(e, place) else {
                // Its nearest point not known: no wedge.
                return false;
            };
            let normals = faces.and_then(|(sf, sg)| Some((sf.outward(q)?, sg.outward(q)?)));
            let Some((nf, ng)) = normals else {
                // No normal there (an apex, a pole): the widest margin,
                // and no further.
                return !opening && within && d <= most;
            };
            let half = (0.5 * (1.0 + nf.dot(ng))).max(0.0).sqrt();
            let margin = if half > 0.0 {
                near / half
            } else {
                f64::INFINITY
            };
            if opening && half <= ANGLE_GUARD {
                return false;
            }
            (!opening && within && d <= margin.max(reach).min(most))
                || (half > ANGLE_GUARD && d > reach && d <= margin && gap >= d * half)
        })
    }
}

#[cfg(test)]
mod tests {
    #![allow(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::indexing_slicing
    )]

    use super::*;
    use craft3d_geom::{Curve3, Line, NurbsCurve, Plane, Surface};
    use craft3d_math::{Frame, Portable};
    use craft3d_topo::{BodyKind, Coedge};

    const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

    /// Per face, a box: what `zero_thickness` makes for [`Walls::new`].
    type Boxes = Vec<Option<(Vec3, Vec3)>>;

    /// A hairpin 10 k long at scale `k`: a spline edge whose range is the
    /// first branch (y = 0) of a curve that comes back along y = 4 t, and a
    /// place 3 t off the first branch and 1 t off the second, half way
    /// along (t the tolerance, 1e-3 k).
    fn hairpin(k: f64) -> (Body, EdgeId, Vec3, f64) {
        let tol = 1e-3 * k;
        let h = 4.0 * tol;
        let ctrl = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(10.0 * k, 0.0, 0.0),
            Vec3::new(10.0 * k, h, 0.0),
            Vec3::new(0.0, h, 0.0),
        ];
        let curve = NurbsCurve::polynomial(1, vec![0.0, 0.0, 1.0, 2.0, 3.0, 3.0], ctrl).unwrap();
        let mut body = Body::new(BodyKind::Sheet);
        let a = body.add_vertex(Vec3::new(0.0, 0.0, 0.0));
        let b = body.add_vertex(Vec3::new(10.0 * k, 0.0, 0.0));
        let e = body.add_edge(Curve3::Nurbs(curve), (0.0, 1.0), a, b);
        (body, e, Vec3::new(5.0 * k, 3.0 * tol, 0.0), tol)
    }

    /// The nearest point of a spline edge is its range's, not its whole
    /// curve's (`outline::nearest`, consolidation 2026-11-29). The whole
    /// hairpin comes nearest the place on its second branch, outside the
    /// edge's range, where `Curve3::project` finds it, so the reading as
    /// `within_a_shell` had it before (a foot outside the range is no
    /// foot) did not join the faces by this edge; the edge's own piece
    /// passes 3 tolerances from the place, within the 4 that join, and the
    /// reader joins them. Its ends are 5000 tolerances away. At 5
    /// tolerances from the piece nothing joins.
    #[test]
    fn a_spline_edge_joins_by_its_own_piece_where_its_whole_curve_comes_nearer_outside_it() {
        for k in SCALES {
            let (body, e, p, tol) = hairpin(k);
            let edge = body.edge(e).unwrap();
            let t = edge.curve.project(p).unwrap();
            assert!(t > edge.range.1 + 0.5, "{k}: the whole curve's foot {t}");
            assert!(edge.curve.eval(t).distance(p) < 1.5 * tol, "{k}");
            let walls = Walls::new(&body, 2.0 * tol, None);
            let (q, d) = walls.nearest(e.0, p).unwrap();
            assert!((d - 3.0 * tol).abs() < 1e-9 * k, "{k}: {d}");
            assert!(
                q.y.abs() < 1e-9 * k && (q.x - 5.0 * k).abs() < 1e-6 * k,
                "{k}: {q:?}"
            );
            assert!(walls.joined(&[], &[e.0], p), "{k}");
            assert!(walls.joined(&[0, 1], &[e.0], p), "{k}");
            assert!(!walls.joined(&[0, 1], &[], p), "{k}: its ends are far");
            let off = Vec3::new(5.0 * k, -2.0 * tol, 0.0);
            assert!(walls.joined(&[], &[e.0], off), "{k}");
            let far = Vec3::new(5.0 * k, -5.0 * tol, 0.0);
            assert!(!walls.joined(&[0, 1], &[e.0], far), "{k}");
        }
    }

    /// Faces on one line edge along x at scale `k`: `F` on z = 0 facing
    /// down, `G` on z = 0 facing up (a knife edge: the material between
    /// them thins to nothing at the edge, θ = 0), `H` leaving the edge at
    /// 2° to `F` (a thin wedge), each given a box 10 k × 10 k × 2 k, so a
    /// tenth of a face is √204 k / 10, 1.428 k.
    fn wedges(k: f64) -> (Body, Boxes, u32, f64) {
        let tol = 1e-3 * k;
        let theta = 2.0_f64.to_radians();
        let mut body = Body::new(BodyKind::Solid);
        let a = body.add_vertex(Vec3::new(0.0, 0.0, 0.0));
        let b = body.add_vertex(Vec3::new(10.0 * k, 0.0, 0.0));
        let line = Line::new(Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)).unwrap();
        let e = body.add_edge(Curve3::Line(line), (0.0, 10.0 * k), a, b);
        let on = body.add_loop(vec![Coedge {
            edge: e,
            reversed: false,
        }]);
        let flat = Surface::Plane(Plane::new(Frame::WORLD));
        body.add_face(flat.clone(), true, vec![on]);
        body.add_face(flat, false, vec![on]);
        let tilted = Frame::new(
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, -theta.psin(), theta.pcos()),
            Vec3::new(1.0, 0.0, 0.0),
        )
        .unwrap();
        body.add_face(Surface::Plane(Plane::new(tilted)), false, vec![on]);
        let boxed = Some((Vec3::new(0.0, 0.0, -k), Vec3::new(10.0 * k, 10.0 * k, k)));
        (body, vec![boxed; 3], e.0, tol)
    }

    /// The wedge, and the reading through a third face (`opening`). A knife
    /// edge (faces tangent at their edge, θ = 0) joins its faces anywhere
    /// within a tenth of the smaller face, and no further; read with
    /// `opening` it makes no wedge at all. A thin wedge (2°) joins its
    /// faces by the first reading within `2t / sin(θ/2)` (114.6 t) whatever
    /// the gap; with `opening` only by the gap: 50 t from the edge where the
    /// gap is the wedge's (50 t sin 2°), not where it is less than half of
    /// what two planes at 2° leave there (`d sin(θ/2)`). Beyond 114.6 t
    /// neither reading joins them. A place on the edge is joined by
    /// [`Walls::joined`], never by the wedge read with `opening` (within
    /// four tolerances of the edge).
    #[test]
    fn a_wedge_joins_its_faces_and_read_through_a_third_face_only_where_they_open() {
        let (f, g, h) = (0, 1, 2);
        for k in SCALES {
            let (body, boxes, e, tol) = wedges(k);
            let walls = Walls::new(&body, 2.0 * tol, Some(&boxes));
            assert!((walls.tenth(f, g) - 0.1 * 204.0_f64.sqrt() * k).abs() < 1e-12 * k);
            let at = |d: f64| Vec3::new(5.0 * k, d, 0.0);
            // The knife edge.
            for d in [3.0 * tol, 0.5 * k, 1.4 * k] {
                assert!(walls.wedged(f, g, &[e], at(d), 0.0, false), "{k} {d}");
                assert!(!walls.wedged(f, g, &[e], at(d), 0.0, true), "{k} {d}");
            }
            assert!(!walls.wedged(f, g, &[e], at(1.5 * k), 0.0, false), "{k}");
            // The thin wedge.
            let theta = 2.0_f64.to_radians();
            let d = 50.0 * tol;
            let wedge_gap = d * theta.psin();
            assert!(walls.wedged(f, h, &[e], at(d), wedge_gap, true), "{k}");
            assert!(walls.wedged(f, h, &[e], at(d), wedge_gap, false), "{k}");
            let closing = 0.4 * d * (0.5 * theta).psin();
            assert!(!walls.wedged(f, h, &[e], at(d), closing, true), "{k}");
            assert!(walls.wedged(f, h, &[e], at(d), closing, false), "{k}");
            let beyond = 120.0 * tol;
            assert!(!walls.wedged(f, h, &[e], at(beyond), 0.0, false), "{k}");
            assert!(!walls.wedged(f, h, &[e], at(beyond), beyond, true), "{k}");
            // On the edge.
            assert!(walls.joined(&[], &[e], at(3.0 * tol)), "{k}");
            assert!(!walls.wedged(f, h, &[e], at(3.0 * tol), tol, true), "{k}");
        }
    }

    /// What a tenth of a face is (consolidation 2026-11-29): a tenth of the
    /// diagonal of its box grown by twice the tolerance ([`grown_box`], the
    /// boxes `zero_thickness` has), whether the asker has the boxes made
    /// (`within_a_shell`) or not (the near look), never of the box as it
    /// is, which the near look's copy took before.
    #[test]
    fn a_tenth_of_a_face_is_of_its_box_grown_by_twice_the_tolerance_for_every_asker() {
        for k in SCALES {
            let near = 2e-3 * k;
            let body = crate::primitives::block(&Frame::WORLD, 2.0 * k, 3.0 * k, 0.05 * k).unwrap();
            let boxes: Vec<_> = (0..body.faces.len())
                .map(|f| grown_box(&body, f, near))
                .collect();
            let made = Walls::new(&body, near, Some(&boxes));
            let asked = Walls::new(&body, near, None);
            let grown = |x: usize| {
                let (lo, hi) = body.face_bbox(face_id(x)).unwrap().corners().unwrap();
                let grow = Vec3::new(near, near, near);
                (lo - grow).distance(hi + grow)
            };
            let raw = |x: usize| body.face_bbox(face_id(x)).unwrap().diagonal();
            for f in 0..body.faces.len() {
                for g in 0..body.faces.len() {
                    let tenth = made.tenth(f, g);
                    assert_eq!(tenth.to_bits(), asked.tenth(f, g).to_bits(), "{k}");
                    let expected = 0.1 * grown(f).min(grown(g));
                    assert_eq!(tenth.to_bits(), expected.to_bits(), "{k} {f} {g}");
                    assert!(tenth > 0.1 * raw(f).min(raw(g)), "{k} {f} {g}");
                }
            }
        }
    }
}
