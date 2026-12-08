//! Shell: a solid made hollow, with walls of one thickness behind every
//! face except the ones left open.
//!
//! **Method.** The hollow is a body of its own: the solid with every
//! face that keeps a wall moved into the material by the thickness
//! ([`crate::offset_face`]: flat faces to parallel planes, cylinders,
//! cones and spheres about their axes, the edges between them found
//! again), and every open face moved outward by the same amount, so that
//! the hollow reaches through it and the opening is as wide as the
//! hollow is there; or, where an open face meets a face that keeps a
//! wall at a concave edge, every open face left in its plane (*An open
//! face with a wall in front of it*, below). The shell is the solid less
//! that body ([`crate::boolean`]), which crosses the open faces squarely
//! (or, left in their planes, lies on them) and touches nothing else.
//! Without open faces the hollow lies inside the solid and the result
//! has two shells: the skin and a cavity.
//!
//! The offset is the local operation, so the hollow has, face for face,
//! the faces of the solid: a face of the result is a piece of the skin
//! of the solid or the face of the hollow behind one, and is reported so.
//!
//! **Never a wrong solid.** A thickness at which a face of the hollow
//! vanishes (half the width of a wall, the radius of a rounded edge) is
//! refused with the face or the edge and the largest thickness that
//! fits. After the boolean the result is held against what a shell is:
//! every face that keeps a wall is there as skin and as a face of the
//! hollow, the hollow crosses no such face (it crosses open faces only),
//! and the hollow comes out through every open face.
//!
//! **An open face with a blend along it** (a box rounded all round, open
//! at its top; 2026-10-22). A blend that keeps a wall and is tangent to
//! an open face cannot follow it outward, so such a face (flat, every
//! other neighbour square to it) is moved inward like
//! every other face, the blends along it keep their walls (offset, or
//! collapsed where the thickness reaches their radius), and the hollow is
//! opened through it by the prism on the hollow's face behind it, along
//! the face's normal, as far past the face as the other open faces are
//! moved: the lip is the blend's wall, of the thickness all along, ending
//! square to the open face where the face's rim was.
//!
//! **An open face with a wall in front of it** (2026-12-08). Carried
//! outward, an open face carries the hollow past its own plane, as far as
//! the inward copies of its neighbours reach: wherever the solid lies
//! within the thickness in front of the face, the hollow takes it. Where
//! an open face meets a face that keeps a wall at a concave edge (the top
//! of a step, the floor of a pocket, the face a boss stands on), that is
//! the wall behind the other face, along the edge, over the thickness;
//! elsewhere another part of the body across a gap narrower than the
//! thickness. So when any open face meets a face that keeps a wall at a
//! concave edge, every open face stays in its plane: the hollow is the
//! solid with the faces that keep a wall moved inward and the open faces
//! where they are, the inner body of a layer `thicken` makes inside those
//! faces, whose faces in the open faces' planes the boolean takes as lying
//! on them; the prism of an open face with a blend along it reaches its
//! plane and no further. A wall that ends at an open face ends in its
//! plane. Otherwise the open faces are carried outward as before, and
//! after the boolean no face that keeps a wall may be crossed by the
//! hollow or gone from the skin: if one is, the shell is built once more
//! with the open faces in their planes (the part across a narrow gap);
//! that build's refusal, if it is refused, is the answer, and where it
//! cuts a wall too the shell is refused naming that face. Until
//! 2026-12-08 the open faces were always carried outward and such a wall
//! was cut with no error: a wrong body, not a convention
//! (docs/design/face-operations.md).

use crate::KernelError;
use crate::boolean::{
    BooleanOp, BooleanOptions, BooleanResult, EdgeSource, Operand, VertexSource, boolean_with,
};
use crate::loose_op::Snap;
use crate::offset_blend::Fillet;
use crate::offset_face::{Blends, FaceOffset, offset_for_known, refuse};
use crate::profile::{Curve2, SketchCurve, detect_profiles};
use craft3d_geom::Surface;
use craft3d_math::{Frame, Tolerance, Vec3};
use craft3d_topo::{Body, EdgeId, FaceId, VertexId, edge_faces};
use std::collections::{BTreeMap, BTreeSet};

const OPERATION: &str = "shell";

/// Which of the two skins of a shell an entity is of.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Skin {
    /// The skin of the solid that was made hollow.
    Outer,
    /// The hollow: its entities are those of the solid, moved inward.
    Inner,
}

/// A shell and where each of its entities came from: `faces[i]` says of
/// `FaceId(i)` of `body` which face of the solid it is a piece of (outer
/// skin) or lies behind (the hollow), and so on.
#[derive(Clone, Debug, PartialEq)]
pub struct Shelled {
    pub body: Body,
    pub faces: Vec<(Skin, FaceId)>,
    pub edges: Vec<Option<(Skin, EdgeId)>>,
    pub vertices: Vec<Option<(Skin, VertexId)>>,
}

const LOST: &str = craft3d_math::bug_text!("the shell lost track of a face of the hollow");

/// Normals nearer to each other than this sine are one direction (as
/// delete face takes them).
const TANGENT: f64 = 1e-6;

/// Whether `a` and `b` are tangent across `edge` (at its middle).
fn tangent_across(body: &Body, a: FaceId, b: FaceId, edge: EdgeId) -> bool {
    let Some(e) = body.edge(edge) else {
        return false;
    };
    let at = e.curve.eval(0.5 * (e.range.0 + e.range.1));
    match (
        body.face(a).and_then(|f| f.outward(at)),
        body.face(b).and_then(|f| f.outward(at)),
    ) {
        (Some(na), Some(nb)) => na.cross(nb).length() <= TANGENT && na.dot(nb) > 0.0,
        _ => false,
    }
}

/// The faces of `body` whose face of the hollow would vanish at
/// `thickness` and that the hollow does without: convex rolling-ball
/// blends whose radius the thickness reaches (within the tolerance), a
/// cylinder, a sphere or a torus's tube whose radius shrinks inward, or a
/// fillet face [`crate::offset_blend`] recognises, that keep a wall and
/// run along faces that keep one too, tangent to them: a strip (its two
/// sides tangent to the faces beside it) or a corner (tangent across
/// every edge to such blends).
///
/// **Why the hollow is then the hollow of the body with those blends
/// collapsed.** The hollow is the solid eroded by a ball of radius `t`:
/// the points at least `t` from its outside. A rolling-ball blend of
/// radius `r` is, there, the solid opened by a ball of radius `r` (eroded
/// and grown back by it). For `t ≥ r` the erosion by `t` of the opening
/// is the erosion of the solid itself: the opening lies in the solid, and
/// a point whose ball of radius `t` fits in the solid has a ball of
/// radius `t − r` round it that does, which grown by `r` lies in the
/// opening, so its ball of radius `t` fits there too. So exactly the
/// blends whose radius the thickness reaches are left out, every other
/// face keeps its own (a fillet of a larger radius is rebuilt, one of
/// the other kind grows). `open` holds the faces moved outward only: an
/// open face with a blend along it keeps a wall in the hollow and is
/// opened afterwards (see the module documentation), so the blends along
/// it may vanish like any other.
fn vanishing(
    body: &Body,
    thickness: f64,
    open: &[FaceId],
    fillets: &BTreeMap<FaceId, Fillet>,
    tolerance: &Tolerance,
) -> BTreeSet<FaceId> {
    let tol = tolerance.linear;
    let mut found: BTreeSet<FaceId> = BTreeSet::new();
    for (index, face) in body.faces.iter().enumerate() {
        let Ok(id) = u32::try_from(index).map(FaceId) else {
            continue;
        };
        if open.contains(&id) {
            continue;
        }
        // Inward, along the surface's own normal.
        let along = if face.reversed { thickness } else { -thickness };
        let radius = match &face.surface {
            Surface::Cylinder(c) => Some(c.radius()),
            Surface::Sphere(s) => Some(s.radius()),
            Surface::Torus(t) => Some(t.radii().1),
            Surface::Bezier(_) | Surface::Nurbs(_) | Surface::Plane(_) | Surface::Cone(_) => None,
        };
        if radius.is_some_and(|r| r + along <= tol) {
            found.insert(id);
        }
    }
    // The fillet faces among the freeform ones, and the faces each rolls
    // along, read off it.
    let mut supports: BTreeMap<FaceId, [FaceId; 2]> = BTreeMap::new();
    for (face, fillet) in fillets {
        if !open.contains(face) && fillet.ball.convex && fillet.ball.radius - thickness <= tol {
            found.insert(*face);
            supports.insert(*face, fillet.supports);
        }
    }
    // Only blends: a strip whose sides, the edges along which its ball
    // rolls (lines along a cylinder's axis, circles about a torus's,
    // the edges to the faces a fillet face rolls along), are tangent to
    // faces that keep a wall; a ball (a sphere) whose every edge it
    // shares tangentially with such blends. A face left without what
    // makes it one goes, until none does.
    let uses = edge_faces(body);
    let other = |edge: EdgeId, face: FaceId| -> Option<FaceId> {
        match uses.get(edge.0 as usize)?.as_slice() {
            [a, b] if *a == face && *b != face => Some(*b),
            [a, b] if *b == face && *a != face => Some(*a),
            _ => None,
        }
    };
    let rolls_along = |face: FaceId, edge: EdgeId| -> Option<bool> {
        let f = body.face(face)?;
        let e = body.edge(edge)?;
        let (at, along) = e.curve.derivatives(0.5 * (e.range.0 + e.range.1));
        let along = along.normalized()?;
        let parallel = |direction: Vec3| {
            direction
                .normalized()
                .is_some_and(|d| d.cross(along).length() <= TANGENT)
        };
        Some(match &f.surface {
            Surface::Cylinder(c) => parallel(c.frame().z()),
            Surface::Torus(t) => {
                let frame = t.frame();
                parallel(frame.z().cross(at - frame.origin()))
            }
            Surface::Bezier(_) | Surface::Nurbs(_) => supports
                .get(&face)
                .is_some_and(|s| other(edge, face).is_some_and(|o| s.contains(&o))),
            Surface::Sphere(_) | Surface::Plane(_) | Surface::Cone(_) => false,
        })
    };
    for _ in 0..=found.len() {
        let before = found.len();
        let kept: BTreeSet<FaceId> = found
            .iter()
            .copied()
            .filter(|face| {
                let Some(f) = body.face(*face) else {
                    return false;
                };
                let edges: Vec<EdgeId> = f
                    .loops
                    .iter()
                    .filter_map(|l| body.loop_(*l))
                    .flat_map(|l| l.coedges.iter().map(|c| c.edge))
                    .collect();
                let tangent = |edge: EdgeId| {
                    other(edge, *face)
                        .is_some_and(|o| !open.contains(&o) && tangent_across(body, *face, o, edge))
                };
                if matches!(f.surface, Surface::Sphere(_)) {
                    return !edges.is_empty()
                        && edges.iter().all(|e| {
                            tangent(*e) && other(*e, *face).is_some_and(|o| found.contains(&o))
                        });
                }
                let sides: Vec<EdgeId> = edges
                    .iter()
                    .copied()
                    .filter(|e| rolls_along(*face, *e) == Some(true))
                    .collect();
                sides.len() == 2 && sides.iter().all(|e| tangent(*e))
            })
            .collect();
        found = kept;
        if found.len() == before {
            break;
        }
    }
    found
}

/// The neighbours of `face` across each edge of its loops, in loop order.
fn neighbours(body: &Body, face: FaceId) -> Vec<(EdgeId, FaceId)> {
    let uses = edge_faces(body);
    let Some(f) = body.face(face) else {
        return Vec::new();
    };
    f.loops
        .iter()
        .filter_map(|l| body.loop_(*l))
        .flat_map(|l| l.coedges.iter().map(|c| c.edge))
        .flat_map(|edge| {
            uses.get(edge.0 as usize)
                .map(|faces| {
                    faces
                        .iter()
                        .filter(|o| **o != face)
                        .map(|o| (edge, *o))
                        .collect::<Vec<_>>()
                })
                .unwrap_or_default()
        })
        .collect()
}

/// Whether a blend that keeps a wall runs along the open face `face`: a
/// neighbour not left open is tangent to it across an edge they share. (A
/// tangent neighbour that is open too goes outward with it, as before.)
fn blend_along(body: &Body, face: FaceId, open: &[FaceId]) -> bool {
    neighbours(body, face)
        .iter()
        .any(|(edge, o)| !open.contains(o) && tangent_across(body, face, *o, *edge))
}

const LIP_OPEN_TANGENT: &str = "an open face has a blend along it that keeps a wall and another face tangent to it that is left open too: opening one outward and the other square to itself is not built; leave open every face tangent to it, or none";
const LIP_SLANT: &str = "an open face with a blend along it is opened square to itself, so a neighbour that is neither tangent to it nor square to it would get a wall cut thinner near the opening instead of continued: not built; round that edge too, or leave the blend along the open face out";

/// Holds an open face with a blend along it to what its opening square to
/// it builds right: every neighbour is a blend that keeps a wall (tangent
/// to it) or square to it (the prism's side then lies in the plane of the
/// neighbour's wall), at the ends and the middle of every edge they share,
/// within the sine `TANGENT`.
fn lip_fits(body: &Body, face: FaceId, open: &[FaceId]) -> Result<(), KernelError> {
    for (edge, o) in neighbours(body, face) {
        if tangent_across(body, face, o, edge) {
            if open.contains(&o) {
                return Err(refuse(
                    OPERATION,
                    vec![face, o],
                    Some(edge),
                    LIP_OPEN_TANGENT,
                ));
            }
            continue;
        }
        let Some(e) = body.edge(edge) else {
            return Err(refuse(OPERATION, vec![face], Some(edge), LOST));
        };
        let (a, b) = e.range;
        for t in [a, 0.5 * (a + b), b] {
            let at = e.curve.eval(t);
            let square = match (
                body.face(face).and_then(|f| f.outward(at)),
                body.face(o).and_then(|f| f.outward(at)),
            ) {
                (Some(nf), Some(no)) => nf.dot(no).abs() <= TANGENT,
                _ => false,
            };
            if !square {
                return Err(refuse(OPERATION, vec![face, o], Some(edge), LIP_SLANT));
            }
        }
    }
    Ok(())
}

const LIP_ROUND_GONE: &str = "an open face with a blend along it has to be flat to be opened, and this one is a round whose radius the thickness reaches: the hollow has a sharp edge behind it and no face to come out through; leave the faces it joins open with it, or open a flat face";
const LIP_CURVES: &str = "an open face with a blend along it is opened by the prism on the hollow's face behind it, whose edges have to be lines and circles: this one has another curve";

/// The prism on the flat face `face` of `hollow`, along its outward
/// normal from its plane to `height` past it: what opens the hollow
/// through an open face with a blend along it.
fn prism(
    hollow: &Body,
    face: FaceId,
    height: f64,
    open: FaceId,
    tolerance: &Tolerance,
) -> Result<Body, KernelError> {
    let refused = |reason: &'static str| refuse(OPERATION, vec![open], None, reason);
    let Some(f) = hollow.face(face) else {
        return Err(refused(LOST));
    };
    let Surface::Plane(plane) = &f.surface else {
        return Err(refused(
            "an open face with a blend along it has to be flat to be opened",
        ));
    };
    let frame = plane.frame();
    // Its z out of the hollow.
    let frame: Frame = if f.reversed {
        frame
            .reversed_at(frame.origin())
            .ok_or_else(|| refused(LOST))?
    } else {
        *frame
    };
    let flat = |p: Vec3| {
        let (a, b, _) = frame.local(p);
        [a, b]
    };
    let mut curves = Vec::new();
    for l in f.loops.iter().filter_map(|l| hollow.loop_(*l)) {
        for coedge in &l.coedges {
            let Some(edge) = hollow.edge(coedge.edge) else {
                return Err(refused(LOST));
            };
            let (Some(start), Some(end)) = (hollow.vertex(edge.start), hollow.vertex(edge.end))
            else {
                return Err(refused(LOST));
            };
            let (start, end) = (flat(start.point), flat(end.point));
            let curve = match &edge.curve {
                craft3d_geom::Curve3::Line(_) => Curve2::Line { start, end },
                craft3d_geom::Curve3::Circle(c) => {
                    let (a, b, _) = frame.local(c.frame().origin());
                    let center = [a, b];
                    let turns = c.frame().z().dot(frame.z());
                    if edge.start == edge.end {
                        Curve2::Circle {
                            center,
                            radius: c.radius(),
                        }
                    } else if turns > 0.0 {
                        Curve2::Arc { center, start, end }
                    } else {
                        Curve2::Arc {
                            center,
                            start: end,
                            end: start,
                        }
                    }
                }
                craft3d_geom::Curve3::Ellipse(_) | craft3d_geom::Curve3::Nurbs(_) => {
                    return Err(refused(LIP_CURVES));
                }
            };
            curves.push(SketchCurve {
                id: u64::from(coedge.edge.0) + 1,
                curve,
            });
        }
    }
    let profiles = detect_profiles(&curves, tolerance).map_err(|_| refused(LIP_CURVES))?;
    Ok(crate::extrude::extrude(&profiles, &frame, 0.0, height, tolerance)?.body)
}

/// Per vertex of `body`, the faces of the edges that end in it.
fn faces_round_vertices(body: &Body) -> Vec<BTreeSet<FaceId>> {
    let uses = edge_faces(body);
    let mut round: Vec<BTreeSet<FaceId>> = vec![BTreeSet::new(); body.vertices.len()];
    for (index, edge) in body.edges.iter().enumerate() {
        for vertex in [edge.start, edge.end] {
            if let (Some(list), Some(faces)) = (round.get_mut(vertex.0 as usize), uses.get(index)) {
                list.extend(faces.iter().copied());
            }
        }
    }
    round
}

fn skin(operand: Operand) -> Skin {
    match operand {
        Operand::A => Skin::Outer,
        Operand::B => Skin::Inner,
    }
}

/// One of the shell's own booleans (the hollow opened through a face, the
/// solid less the hollow): as it is without `snap`; with it (the second
/// try of a shell of a body without loose entities whose boolean was
/// refused at the edge of tolerance, `loose_op::run_snapping`) the
/// boolean snaps ([`Snap::boolean`]).
fn step(
    a: &Body,
    b: &Body,
    op: BooleanOp,
    tolerance: &Tolerance,
    options: &BooleanOptions,
    snap: Option<Snap>,
) -> Result<BooleanResult, KernelError> {
    match snap {
        Some(snap) => snap.boolean(a, b, op, tolerance, options),
        None => boolean_with(a, b, op, tolerance, options),
    }
}

/// `body` made hollow with walls of `thickness`, open at the faces
/// `open` (see the module documentation).
///
/// **Errors.** [`KernelError::FaceOpTooFar`] for a thickness at which an
/// edge or a face of the hollow would vanish, with the largest that
/// fits; [`KernelError::FaceOp`] for what is not built (the faces the
/// offset refuses) or not a face; [`KernelError::FaceOpBoolean`] when the
/// boolean refuses the hollow.
pub fn shell(
    body: &Body,
    thickness: f64,
    open: &[FaceId],
    tolerance: &Tolerance,
) -> Result<Shelled, KernelError> {
    shell_with(body, thickness, open, &Blends::default(), tolerance)
}

/// [`shell`], told how faces were made (`blends`: the radius each fillet
/// face was made with); a fillet's face of the hollow is the fillet
/// rebuilt between the faces of the hollow it rolls along
/// (`crate::offset_blend`).
pub fn shell_with(
    body: &Body,
    thickness: f64,
    open: &[FaceId],
    blends: &Blends,
    tolerance: &Tolerance,
) -> Result<Shelled, KernelError> {
    shell_with_capped(body, thickness, open, blends, tolerance, None)
}

/// [`shell_with`] held to the document's cap on an entity's own tolerance
/// (`loosest`; `None` for the default, `topo::DEFAULT_LOOSEST` times the
/// linear tolerance): a body with loose entities above it is refused.
///
/// No second try is made here: a refusal is the first try's (the second
/// try needs the caller's test of its body, [`shell_with_snapping`]).
pub fn shell_with_capped(
    body: &Body,
    thickness: f64,
    open: &[FaceId],
    blends: &Blends,
    tolerance: &Tolerance,
    loosest: Option<f64>,
) -> Result<Shelled, KernelError> {
    shell_held(body, thickness, open, blends, tolerance, loosest, None)
}

/// [`shell_with_capped`] with the second try (tolerant modelling's stage 3, the
/// developer's decision of 2026-12-01). A body without loose entities
/// whose shell is refused only because one of its own booleans
/// (the hollow opened through a face, the solid less the hollow)
/// was refused at the edge of tolerance is tried once more with that
/// boolean at four times the tolerance (at most the cap;
/// `loose_op::run_snapping`). What that builds may have loose entities
/// (`Body::tolerances`), each measured, at most at four times the
/// tolerance and never above the cap; it is returned only when it passes
/// the check at the document's tolerance with what it carries and
/// `sound` ([`crate::Sound`]: free of self-intersection, as the deep check
/// tells it), and otherwise the first refusal is returned, word for word.
/// Whatever is built without the second try is bit for bit what
/// [`shell_with_capped`] builds.
pub fn shell_with_snapping(
    body: &Body,
    thickness: f64,
    open: &[FaceId],
    blends: &Blends,
    tolerance: &Tolerance,
    loosest: Option<f64>,
    sound: crate::Sound<'_>,
) -> Result<Shelled, KernelError> {
    shell_held(
        body,
        thickness,
        open,
        blends,
        tolerance,
        loosest,
        Some(sound),
    )
}

/// [`shell_with_capped`], or with `sound` [`shell_with_snapping`].
fn shell_held(
    body: &Body,
    thickness: f64,
    open: &[FaceId],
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
        |at, snap| shell_at(body, thickness, open, blends, at, snap, true),
        |r| {
            let outer = |skin: Skin| skin == Skin::Outer;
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

/// The body [`shell`] built until 2026-12-08: every open face without a
/// blend along it carried outward by the thickness whatever lies in front
/// of it, and no check that the hollow cut a wall that stays. Where an open
/// face meets a face that keeps a wall at a concave edge, or another part
/// of the body lies within the thickness in front of one, it is a wrong
/// shell: that wall is cut (docs/design/face-operations.md › *A shell's
/// opening carried past its plane*). Kept only for tests of other
/// operations written on such a body as a solid (the booleans at random
/// design 114519's tangency, `crates/kernel/tests/boolean_mirrored_tangency.rs`):
/// never for modelling.
#[doc(hidden)]
pub fn carried_out_for_tests(
    body: &Body,
    thickness: f64,
    open: &[FaceId],
    tolerance: &Tolerance,
) -> Result<Shelled, KernelError> {
    shell_at(
        body,
        thickness,
        open,
        &Blends::default(),
        tolerance,
        None,
        false,
    )
}

/// The operation itself, at the tolerance given; `guarded` false for
/// [`carried_out_for_tests`] alone.
fn shell_at(
    body: &Body,
    thickness: f64,
    open: &[FaceId],
    blends: &Blends,
    tolerance: &Tolerance,
    snap: Option<Snap>,
    guarded: bool,
) -> Result<Shelled, KernelError> {
    if !(thickness.is_finite() && thickness > 0.0) {
        return Err(KernelError::InvalidSize {
            name: "thickness",
            value: thickness,
        });
    }
    for (index, face) in open.iter().enumerate() {
        if body.face(*face).is_none() {
            return Err(refuse(
                OPERATION,
                vec![*face],
                None,
                "there is no such face in the body",
            ));
        }
        if open.iter().take(index).any(|earlier| earlier == face) {
            return Err(refuse(
                OPERATION,
                vec![*face],
                None,
                "the face is given twice",
            ));
        }
    }
    if open.len() >= body.faces.len() {
        return Err(refuse(
            OPERATION,
            Vec::new(),
            None,
            "every face is left open: there is nothing to leave a wall behind",
        ));
    }
    // Open faces with a blend along them are moved inward like the faces
    // that keep a wall and opened afterwards (see the module
    // documentation); the others are moved outward.
    let lipped: BTreeSet<FaceId> = open
        .iter()
        .copied()
        .filter(|face| blend_along(body, *face, open))
        .collect();
    for face in &lipped {
        lip_fits(body, *face, open)?;
    }
    let outward: Vec<FaceId> = open
        .iter()
        .copied()
        .filter(|face| !lipped.contains(face))
        .collect();
    // Blends whose radius the thickness reaches leave no face in the
    // hollow: it is the hollow of the body with them collapsed into the
    // edges and corners they round (see `vanishing`).
    // The fillet faces among the freeform faces, recognised once: the
    // hollow's offset takes them as they are when nothing vanishes.
    let freeform = body
        .faces
        .iter()
        .any(|f| matches!(f.surface, Surface::Bezier(_) | Surface::Nurbs(_)));
    let fillets = if freeform {
        let all: BTreeSet<FaceId> = (0..body.faces.len())
            .filter_map(|i| u32::try_from(i).ok().map(FaceId))
            .collect();
        crate::offset_blend::fillets(body, &all, &blends.radii, tolerance)
    } else {
        BTreeMap::new()
    };
    let vanish = vanishing(body, thickness, &outward, &fillets, tolerance);
    let collapsed = if vanish.is_empty() {
        None
    } else {
        let faces: Vec<FaceId> = vanish.iter().copied().collect();
        crate::delete_face::delete_faces(body, &faces, tolerance).ok()
    };
    // The faces that keep a wall but have none behind them.
    let gone: BTreeSet<FaceId> = if collapsed.is_some() {
        vanish.clone()
    } else {
        BTreeSet::new()
    };
    // The body the hollow is offset from, and per face of it the face of
    // `body` it is (the same numbers when nothing vanishes).
    let (inner_of, inner_faces, inner_edges, inner_vertices) = match &collapsed {
        Some(c) => (
            &c.body,
            c.faces.clone(),
            c.edges.clone(),
            c.vertices.clone(),
        ),
        None => (
            body,
            (0..body.faces.len())
                .filter_map(|i| u32::try_from(i).ok().map(FaceId))
                .collect(),
            (0..body.edges.len())
                .map(|i| u32::try_from(i).ok().map(EdgeId))
                .collect(),
            (0..body.vertices.len())
                .map(|i| u32::try_from(i).ok().map(VertexId))
                .collect(),
        ),
    };
    let inner_blends = Blends {
        radii: inner_faces
            .iter()
            .enumerate()
            .filter_map(|(index, original)| {
                let radius = blends.radii.get(original)?;
                Some((FaceId(u32::try_from(index).ok()?), *radius))
            })
            .collect(),
    };
    let known = if collapsed.is_none() {
        Some(fillets)
    } else {
        None
    };
    let plan = Plan {
        body,
        thickness,
        open,
        lipped: &lipped,
        outward: &outward,
        gone: &gone,
        inner_of,
        inner_faces: &inner_faces,
        inner_edges: &inner_edges,
        inner_vertices: &inner_vertices,
        inner_blends: &inner_blends,
        known: &known,
        tolerance,
        snap,
    };
    // An open face that meets a face keeping a wall at a concave edge (the
    // top of a step, the floor of a pocket, the face a boss stands on):
    // carried out of its plane, the hollow would cut that wall open along
    // the edge, so every open face stays in its plane (see the module
    // documentation).
    if !guarded {
        return match built(&plan, false, false)? {
            Built::Made(made) => Ok(*made),
            Built::WallCut(refusal) => Err(refusal),
        };
    }
    let uses = edge_faces(body);
    let in_plane = open
        .iter()
        .any(|face| meets_a_wall_inside(body, &uses, *face, open));
    match built(&plan, in_plane, true)? {
        Built::Made(made) => Ok(*made),
        // Carried out of their planes, the open faces took material of a
        // wall (another part of the body lies within the thickness in
        // front of one): built once more with every open face in its
        // plane. Where that is refused, its own refusal is the answer (a
        // thickness too far, with what fits); where it cuts a wall too,
        // the first build's words.
        Built::WallCut(refusal) if !in_plane => match built(&plan, true, true) {
            Ok(Built::Made(made)) => Ok(*made),
            Ok(Built::WallCut(_)) => Err(refusal),
            Err(error) => Err(error),
        },
        Built::WallCut(refusal) => Err(refusal),
    }
}

/// What a shell's hollow is built from, worked out once by [`shell_at`]
/// for one build or two ([`built`]: the open faces carried outward, then
/// in their planes).
#[derive(Clone, Copy)]
struct Plan<'a> {
    body: &'a Body,
    thickness: f64,
    open: &'a [FaceId],
    /// The open faces with a blend along them, opened by a prism.
    lipped: &'a BTreeSet<FaceId>,
    /// The other open faces.
    outward: &'a [FaceId],
    /// The faces that keep a wall but have none behind them.
    gone: &'a BTreeSet<FaceId>,
    /// The body the hollow is offset from, and per face, edge and vertex of
    /// it what it is of `body`.
    inner_of: &'a Body,
    inner_faces: &'a [FaceId],
    inner_edges: &'a [Option<EdgeId>],
    inner_vertices: &'a [Option<VertexId>],
    inner_blends: &'a Blends,
    known: &'a Option<BTreeMap<FaceId, Fillet>>,
    tolerance: &'a Tolerance,
    snap: Option<Snap>,
}

/// One build of a shell: the shell, or the refusal of one whose hollow
/// took material of a wall that stays (a face not left open crossed by the
/// hollow, or gone from the skin), which a build with the open faces
/// carried outward tries again with them in their planes.
enum Built {
    Made(Box<Shelled>),
    WallCut(KernelError),
}

const WALL_CUT: &str = "the hollow cuts into the wall behind this face, which is not left open: another part of the body lies within the thickness in front of an open face";
const NOT_WHOLE: &str =
    "the wall behind this face did not come out whole: the hollow cuts through it or misses it";

/// Whether the open face `face` meets a face that keeps a wall (one not in
/// `open`) at a concave edge, at an end or the middle of an edge they
/// share (the outward normals' cross product against the way the face's
/// loop runs along the edge, which is counter-clockwise about its outward
/// normal; pairs nearer than the sine `TANGENT` are smooth there, neither
/// kind). `uses` is [`edge_faces`] of `body`.
fn meets_a_wall_inside(body: &Body, uses: &[Vec<FaceId>], face: FaceId, open: &[FaceId]) -> bool {
    let Some(f) = body.face(face) else {
        return false;
    };
    for l in f.loops.iter().filter_map(|l| body.loop_(*l)) {
        for coedge in &l.coedges {
            let Some(edge) = body.edge(coedge.edge) else {
                continue;
            };
            let walls = uses
                .get(coedge.edge.0 as usize)
                .into_iter()
                .flatten()
                .filter(|o| **o != face && !open.contains(o));
            for other in walls {
                let Some(o) = body.face(*other) else {
                    continue;
                };
                let (a, b) = edge.range;
                for t in [a, 0.5 * (a + b), b] {
                    let (at, d) = edge.curve.derivatives(t);
                    let along = if coedge.reversed { -d } else { d };
                    let (Some(along), Some(nf), Some(no)) =
                        (along.normalized(), f.outward(at), o.outward(at))
                    else {
                        continue;
                    };
                    let cross = nf.cross(no);
                    if cross.length() > TANGENT && cross.dot(along) < 0.0 {
                        return true;
                    }
                }
            }
        }
    }
    false
}

/// Whether a piece of the open face `face` left in `cut` (its skin,
/// [`Skin::Outer`] in `faces`) is bounded by an edge the hollow made: one
/// that is no piece of an edge of the solid. With the open faces in their
/// planes, the hollow's faces end in the plane of the face, so their
/// edges bound what is left of it, where crossings do with the faces
/// carried outward.
fn opened_in_plane(cut: &BooleanResult, faces: &[(Skin, FaceId)], face: FaceId) -> bool {
    let uses = edge_faces(&cut.body);
    cut.edges.iter().zip(uses.iter()).any(|(source, on)| {
        !matches!(
            source,
            EdgeSource::Kept {
                operand: Operand::A,
                ..
            }
        ) && on
            .iter()
            .any(|f| faces.get(f.0 as usize) == Some(&(Skin::Outer, face)))
    })
}

/// The hollow and the cut, with the open faces without a blend along them
/// carried outward by the thickness, or with `in_plane` left in their
/// planes (and the prism of an open face with a blend along it as high as
/// the thickness, up to the face's plane, instead of twice that); without
/// `guarded`, no look for a wall the hollow cut (as until 2026-12-08).
fn built(plan: &Plan<'_>, in_plane: bool, guarded: bool) -> Result<Built, KernelError> {
    let Plan {
        body,
        thickness,
        open,
        lipped,
        outward,
        gone,
        inner_of,
        inner_faces,
        inner_edges,
        inner_vertices,
        inner_blends,
        known,
        tolerance,
        snap,
    } = *plan;
    let offsets: Vec<FaceOffset> = inner_faces
        .iter()
        .enumerate()
        .filter_map(|(index, original)| {
            let distance = if !outward.contains(original) {
                -thickness
            } else if in_plane {
                return None;
            } else {
                thickness
            };
            u32::try_from(index).ok().map(|face| FaceOffset {
                face: FaceId(face),
                distance,
            })
        })
        .collect();
    // A vertex of four or more faces that the moved faces no longer meet in
    // becomes a tree of vertices of three faces joined by new edges
    // (`tweak::Corners::Split`; 2026-11-14): the new ones come after the
    // old ones, and the old vertex is one of them.
    let hollow = offset_for_known(
        inner_of,
        &offsets,
        inner_blends,
        known.clone(),
        // The hollow is taken from `body`: where it meets itself outside
        // `body`, nothing of that is in the shell (`tweak::Role`).
        crate::tweak::Role {
            corners: crate::tweak::Corners::Split,
            taken_from: Some(body),
        },
        OPERATION,
        tolerance,
    )?;
    // A vertex that was split is none of the solid's any more (each of its
    // pieces is named by its faces): where the faces round a vertex of the
    // hollow are not those round it in the body it was offset from.
    let mut inner_vertices: Vec<Option<VertexId>> = inner_vertices.to_vec();
    if hollow.vertices.len() > inner_of.vertices.len() {
        let before = faces_round_vertices(inner_of);
        let after = faces_round_vertices(&hollow);
        for (index, slot) in inner_vertices.iter_mut().enumerate() {
            if before.get(index) != after.get(index) {
                *slot = None;
            }
        }
    }
    // Both passed the checker a moment ago.
    let options = BooleanOptions {
        trust_operands: true,
        ..BooleanOptions::default()
    };
    // The hollow opened through each open face with a blend along it, and
    // per face, edge and vertex of it what it is of `body`: a face of the
    // prism is the hollow behind that open face.
    let mut hollow = hollow;
    let mut inner_faces: Vec<FaceId> = inner_faces.to_vec();
    let mut inner_edges: Vec<Option<EdgeId>> = inner_edges.to_vec();
    // Every face of the hollow behind an open face with a blend along it
    // (more than one when the face behind came out in pieces) gets its
    // prism, all made from the hollow as offset.
    let mut openings: Vec<(FaceId, Body)> = Vec::new();
    // In their planes, the prism reaches the face's plane and no further:
    // past it, it would reach over a wall that meets the face at a
    // concave edge.
    let height = if in_plane { thickness } else { 2.0 * thickness };
    for open_face in lipped {
        let behind: Vec<FaceId> = inner_faces
            .iter()
            .enumerate()
            .filter(|(_, f)| *f == open_face)
            .filter_map(|(i, _)| u32::try_from(i).ok().map(FaceId))
            .collect();
        if behind.is_empty() {
            // Collapsed with the blends the thickness reaches (`vanishing`
            // counts an open face with a blend along it as one that keeps
            // a wall): the open face is itself such a blend, and the
            // hollow has an edge where its face would be. Thinner, the
            // prism refuses it for not being flat; this is the same
            // refusal, said of what is left of it.
            let reason = if gone.contains(open_face) {
                LIP_ROUND_GONE
            } else {
                LOST
            };
            return Err(refuse(OPERATION, vec![*open_face], None, reason));
        }
        for face in behind {
            openings.push((
                *open_face,
                prism(&hollow, face, height, *open_face, tolerance)?,
            ));
        }
    }
    for (open_face, opening) in &openings {
        let open_face = *open_face;
        let opened = step(
            &hollow,
            opening,
            BooleanOp::Union,
            tolerance,
            &options,
            snap,
        )
        .map_err(|error| KernelError::FaceOpBoolean {
            operation: OPERATION,
            error: Box::new(error),
        })?;
        let mut faces = Vec::with_capacity(opened.faces.len());
        for source in &opened.faces {
            faces.push(match source.operand {
                Operand::A => inner_faces
                    .get(source.face.0 as usize)
                    .copied()
                    .ok_or_else(|| refuse(OPERATION, vec![open_face], None, LOST))?,
                Operand::B => open_face,
            });
        }
        inner_edges = opened
            .edges
            .iter()
            .map(|source| match source {
                EdgeSource::Kept {
                    operand: Operand::A,
                    edge,
                } => inner_edges.get(edge.0 as usize).copied().flatten(),
                _ => None,
            })
            .collect();
        inner_vertices = opened
            .vertices
            .iter()
            .map(|source| match source {
                VertexSource::Kept {
                    operand: Operand::A,
                    vertex,
                } => inner_vertices.get(vertex.0 as usize).copied().flatten(),
                _ => None,
            })
            .collect();
        inner_faces = faces;
        hollow = opened.body;
    }
    let cut = step(
        body,
        &hollow,
        BooleanOp::Subtract,
        tolerance,
        &options,
        snap,
    )
    .map_err(|error| KernelError::FaceOpBoolean {
        operation: OPERATION,
        error: Box::new(error),
    })?;
    let inner = |face: FaceId| inner_faces.get(face.0 as usize).copied();
    let mut faces: Vec<(Skin, FaceId)> = Vec::with_capacity(cut.faces.len());
    for source in &cut.faces {
        let face = match source.operand {
            Operand::A => source.face,
            Operand::B => inner(source.face).ok_or(KernelError::FaceOp {
                operation: OPERATION,
                faces: Vec::new(),
                edge: None,
                reason: LOST,
            })?,
        };
        faces.push((skin(source.operand), face));
    }
    // No wall that stays is cut: the hollow crosses only open faces. In
    // their planes, the hollow's face in the plane of an open face meets a
    // face beside it, which keeps a wall, along the edge the two share,
    // which may be read as a crossing; it is none. (Until 2026-12-08 the
    // open faces were always carried outward, and where another part of
    // the body lay within the thickness in front of one, as the wall
    // beside the top of a step or round the floor of a pocket, the hollow
    // took that wall over the thickness and the body was wrong with no
    // error: docs/design/face-operations.md, *A shell's opening carried
    // past its plane*.)
    if guarded {
        for source in &cut.edges {
            let EdgeSource::Intersection { a, b } = source else {
                continue;
            };
            if open.contains(a) || (in_plane && inner(*b).is_some_and(|f| open.contains(&f))) {
                continue;
            }
            return Ok(Built::WallCut(refuse(OPERATION, vec![*a], None, WALL_CUT)));
        }
    }
    // What a shell is.
    for index in 0..body.faces.len() {
        let Ok(face) = u32::try_from(index).map(FaceId) else {
            continue;
        };
        let has = |which: Skin| faces.contains(&(which, face));
        if open.contains(&face) {
            // The hollow comes out through it: the face is gone, or the
            // hollow cuts a hole in it. (Behind an open face between
            // walls that stand round it, as the floor of a pocket, the
            // face stays in its plane and the hollow is wider than the
            // opening: the piece of the face's copy beyond the opening is
            // the hollow's ceiling there, which the walls round the
            // opening stand on, or the end of a wall that meets the face
            // at a concave edge.)
            let crossed =
                cut.edges.iter().any(
                    |source| matches!(source, EdgeSource::Intersection { a, .. } if *a == face),
                ) || (in_plane && opened_in_plane(&cut, &faces, face));
            if has(Skin::Outer) && !crossed {
                return Err(refuse(
                    OPERATION,
                    vec![face],
                    None,
                    "the hollow does not come out through this open face: it is closed off behind it",
                ));
            }
        } else if !has(Skin::Outer) {
            // Swallowed whole by the hollow: a wall cut too.
            let refusal = refuse(OPERATION, vec![face], None, NOT_WHOLE);
            return if guarded {
                Ok(Built::WallCut(refusal))
            } else {
                Err(refusal)
            };
        } else if !has(Skin::Inner) && !gone.contains(&face) {
            return Err(refuse(OPERATION, vec![face], None, NOT_WHOLE));
        }
    }
    // An edge or a vertex of the hollow is the one of the solid it lies
    // behind, or none where blends vanished (the edge they collapsed
    // into, named by its faces).
    let edges = cut
        .edges
        .iter()
        .map(|source| match source {
            EdgeSource::Kept {
                operand: Operand::A,
                edge,
            } => Some((Skin::Outer, *edge)),
            EdgeSource::Kept {
                operand: Operand::B,
                edge,
            } => inner_edges
                .get(edge.0 as usize)
                .copied()
                .flatten()
                .map(|e| (Skin::Inner, e)),
            EdgeSource::Intersection { .. } => None,
        })
        .collect();
    let vertices = cut
        .vertices
        .iter()
        .map(|source| match source {
            VertexSource::Kept {
                operand: Operand::A,
                vertex,
            } => Some((Skin::Outer, *vertex)),
            VertexSource::Kept {
                operand: Operand::B,
                vertex,
            } => inner_vertices
                .get(vertex.0 as usize)
                .copied()
                .flatten()
                .map(|v| (Skin::Inner, v)),
            VertexSource::New { .. } => None,
        })
        .collect();
    Ok(Built::Made(Box::new(Shelled {
        body: cut.body,
        faces,
        edges,
        vertices,
    })))
}
