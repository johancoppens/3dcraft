//! The check that no body is handed on that passes through itself
//! (docs/design/regeneration.md › *Never through itself*).
//!
//! `craft3d_topo::check` sees how a body hangs together, not whether two
//! of its faces pass through each other; `tess::body_self_intersections`
//! sees that on the mesh. Every operation either cannot make such a body
//! (the reasoning is in §5.5, per operation) or is looked at here:
//! - [`crossing`], the whole body: a loft or a sweep, built from freely
//!   placed profiles, is new everywhere;
//! - [`crossing_near`], what an operation changed: the result of a
//!   boolean is pieces of the faces of two bodies that were looked at
//!   when they were made, so only where pieces of the two can meet is
//!   looked at, and a blend's new faces against what is near them.
//!
//! A body that cannot be meshed to look is not handed on either:
//! [`Crossing::Unknown`], which every caller refuses with the
//! tessellator's reason.

use crate::Contributors;
use craft3d_doc::PersistentName;
use craft3d_math::Vec3;
use craft3d_tess::{
    FaceRole, SelfCheck, SelfCheckParams, TessParams, Touched, body_self_intersections,
    body_self_intersections_near, tessellate_body,
};
use craft3d_topo::Body;

/// What looking for places where a body passes through itself gave.
pub(crate) enum Crossing {
    /// It does not.
    None,
    /// It does; the two faces that cross, by their names, when the search
    /// is certain of a pair.
    Found(Option<[String; 2]>),
    /// It touches itself (a vertex on another vertex or on an edge of
    /// its shell, or of another of its shells): the names of a face at
    /// each of the two, where, and whether two shells touch (zero
    /// thickness) rather than one shell itself.
    Touching([String; 2], Vec3, bool),
    /// The body could not be meshed to look; the tessellator's reason.
    Unknown(String),
    /// Meshing it to look took more work than a check is allowed
    /// (`craft3d_tess::SELF_CHECK_WORK`): a face that is hard to mesh,
    /// refined round after round. Not a finding about the body's shape.
    Spent,
}

impl Crossing {
    /// The refusal of a body that could not be looked at within the work
    /// a check is allowed.
    pub(crate) fn spent(param: &str, noun: &str) -> String {
        format!(
            "{param}: whether the {noun} passes through itself could not be looked at within the work a check is allowed (a face of it needs its mesh refined further than that); it is not handed on"
        )
    }
}

impl Crossing {
    /// The verdict as a feature's error: `param` is the parameter to
    /// blame, `noun` what the feature made, `advice` what to do about a
    /// crossing.
    pub(crate) fn refused(self, param: &str, noun: &str, advice: &str) -> Result<(), String> {
        match self {
            Crossing::None => Ok(()),
            Crossing::Spent => Err(Crossing::spent(param, noun)),
            Crossing::Unknown(error) => Err(format!(
                "{param}: the {noun} cannot be meshed to see whether it passes through itself ({error})"
            )),
            Crossing::Found(pair) => {
                let between = pair
                    .map(|[a, b]| format!(": {a} and {b} cross"))
                    .unwrap_or_default();
                Err(format!(
                    "{param}: the {noun} passes through itself{between}; {advice}"
                ))
            }
            Crossing::Touching([a, b], at, true) => Err(format!(
                "{param}: the {noun} would have zero thickness at ({}, {}, {}): two of its parts touch there along an edge or in a point, at {a} and {b}, and no solid can be that thin; move them apart by more than the tolerance, or into each other",
                at.x, at.y, at.z
            )),
            Crossing::Touching([a, b], at, false) => Err(format!(
                "{param}: the {noun} touches itself at ({}, {}, {}), where {a} and {b} meet in a point or along a line that is no edge of both: no valid solid or sheet has a surface like that; move what meets there apart by more than the tolerance, or into each other",
                at.x, at.y, at.z
            )),
        }
    }
}

/// The faces that have edge `edge`, or vertex `vertex` (when `edge` is
/// `None`), in face order.
fn faces_at(body: &Body, edge: Option<u32>, vertex: u32) -> Vec<usize> {
    (0..body.faces.len())
        .filter(|&f| {
            body.faces.get(f).is_some_and(|face| {
                face.loops
                    .iter()
                    .filter_map(|l| body.loop_(*l))
                    .flat_map(|l| &l.coedges)
                    .any(|c| match edge {
                        Some(edge) => c.edge.0 == edge,
                        None => body
                            .edge(c.edge)
                            .is_some_and(|e| e.start.0 == vertex || e.end.0 == vertex),
                    })
            })
        })
        .collect()
}

/// What `found` says of `body`, with the faces named by `faces`. A body
/// the mesh finds clean is also held to the rule that no two of its
/// shells touch (`craft3d_kernel::boolean::parts_touch`: a vertex or
/// the middle of an edge of one shell on a face of another, which the
/// mesh does not see), at the linear tolerance `linear`.
fn verdict(
    body: &Body,
    found: Result<SelfCheck, craft3d_tess::TessError>,
    faces: &[PersistentName],
    linear: f64,
) -> Crossing {
    let found = match found {
        Ok(found) => found,
        Err(craft3d_tess::TessError::Spent) => return Crossing::Spent,
        Err(error) => return Crossing::Unknown(error.to_string()),
    };
    let name = |face: u32| {
        faces
            .get(face as usize)
            .map_or_else(|| format!("face {face}"), ToString::to_string)
    };
    if found.is_clean() {
        let tolerance = craft3d_math::Tolerance {
            linear,
            ..craft3d_math::Tolerance::default()
        };
        return match craft3d_kernel::boolean::parts_touch(body, &tolerance) {
            Ok(None) => Crossing::None,
            Ok(Some(touch)) => Crossing::Touching(touch.faces.map(|f| name(f.0)), touch.at, true),
            Err(error) => Crossing::Unknown(error.to_string()),
        };
    }
    let certain = found.certain_crossings > 0 || found.shells.iter().any(|s| s.certain);
    if let (false, Some(touch)) = (certain, found.touching.first()) {
        let named = |face: Option<usize>| {
            face.and_then(|f| u32::try_from(f).ok())
                .map_or_else(|| "a face".to_string(), name)
        };
        // A face at each, the first two whose names differ (pieces of
        // one face have one name), else the first two.
        let here = faces_at(body, None, touch.vertex);
        let there = match touch.touches {
            Touched::Vertex(v) => faces_at(body, None, v),
            Touched::Edge(e) => faces_at(body, Some(e), 0),
        };
        let pair = here
            .iter()
            .flat_map(|&f| there.iter().map(move |&g| (f, g)))
            .map(|(f, g)| [named(Some(f)), named(Some(g))])
            .find(|[a, b]| a != b)
            .unwrap_or_else(|| [named(here.first().copied()), named(there.first().copied())]);
        return Crossing::Touching(pair, touch.at, touch.between_shells());
    }
    Crossing::Found(
        found
            .crossings
            .iter()
            .find(|c| c.certain)
            .map(|c| c.faces.map(name)),
    )
}

/// Whether `body` is one regeneration hands on, as far as passing through
/// or touching itself goes: the test regeneration gives the kernel for
/// the body of an operation's second try (`craft3d_kernel::Sound`: a
/// fillet, chamfer, shell or layer refused because its own tool boolean
/// was refused at the edge of tolerance, tried once more with that
/// boolean at four times the tolerance; docs/design/booleans.md ›
/// *Tolerant modelling, stage 3*). A body that fails it is not built, and
/// the first refusal is said.
///
/// It is the whole of [`crossing`], which regeneration holds every shell
/// and layer to and, near its new faces, every blend: the body can be
/// meshed to look within the work a check is allowed, its mesh neither
/// passes through nor touches itself, and no two of its shells touch
/// (zero thickness, which the mesh does not see). So a second try's body
/// is never refused afterwards in those words in place of the first
/// refusal. For a body with loose entities, which a second try may leave,
/// also the deep check's test of its mesh against their tolerances
/// ([`loose_mesh_problem`]); a body it cannot be asked of is not sound.
pub(crate) fn sound(body: &Body, linear: f64) -> bool {
    matches!(crossing(body, &[], linear), Crossing::None)
        && (!body.is_tolerant() || matches!(loose_mesh_problem(body, linear), Ok(None)))
}

/// The mesh check of a body with loose entities (`document.check` deep):
/// the body meshed at a thousandth of its size, every point of a face's
/// mesh within rounding of the face's surface, or, on the face's
/// boundary, within the tolerance of the edge or vertex it lies on
/// (`craft3d_tess::off_surfaces`). Rounding is a billionth of the body's
/// size, at least a hundredth of the document's tolerance. `Ok(None)`
/// when every point is where it may be, the problem when not; `Err` when
/// the body cannot be meshed or has no size. Shared with the test of a
/// second try's body (`sound`).
pub fn loose_mesh_problem(body: &Body, linear: f64) -> Result<Option<String>, String> {
    let size = body.bbox().map_err(|e| e.to_string())?.diagonal();
    if !(size.is_finite() && size > 0.0) {
        return Err("the body has no size".into());
    }
    let params = TessParams {
        chordal_tolerance: (1e-3 * size).max(linear),
        ..TessParams::default()
    };
    let mesh = tessellate_body(body, &params).map_err(|e| e.to_string())?;
    let rounding = (1e-9 * size).max(0.01 * linear);
    let off = craft3d_tess::off_surfaces(body, &mesh, linear, rounding);
    let Some(worst) = off
        .iter()
        .max_by(|a, b| (a.distance - a.allowed).total_cmp(&(b.distance - b.allowed)))
    else {
        return Ok(None);
    };
    Ok(Some(format!(
        "its mesh has {} points off their faces' surfaces by more than the tolerance of the edge or vertex they lie on (the worst {:e} off face {}, {:e} allowed)",
        off.len(),
        worst.distance,
        worst.face.0,
        worst.allowed
    )))
}

/// Looks for places where `body` passes through itself, at the linear
/// tolerance `linear`. `faces[i]` is the name of face `i`.
pub(crate) fn crossing(body: &Body, faces: &[PersistentName], linear: f64) -> Crossing {
    verdict(
        body,
        body_self_intersections(body, &SelfCheckParams::new(linear)),
        faces,
        linear,
    )
}

/// [`crossing`] near what an operation changed: `roles` says per face
/// whether it is a piece of a face of a body that was looked at (and of
/// which) or new (`craft3d_tess::body_self_intersections_near`).
pub(crate) fn crossing_near(
    body: &Body,
    faces: &[PersistentName],
    linear: f64,
    roles: &[FaceRole],
) -> Crossing {
    verdict(
        body,
        body_self_intersections_near(body, &SelfCheckParams::new(linear), roles),
        faces,
        linear,
    )
}

/// The roles of the faces of a body made from earlier bodies, from what
/// each face has a piece of: a face with pieces of one of them only is
/// known (pieces of the faces of a body that does not pass through
/// itself do not pass through each other), one merged from pieces of
/// several is new. `new_from` says of which of them the faces are new
/// all the same (a body that was not looked at on its own, as the
/// groove of a thread).
pub(crate) fn roles_of(contributors: &Contributors, new_from: &[u64]) -> Vec<FaceRole> {
    contributors
        .iter()
        .map(|sources| {
            let mut instances = sources.iter().map(|&(instance, _)| instance);
            match instances.next() {
                Some(first)
                    if !new_from.contains(&first) && instances.all(|other| other == first) =>
                {
                    u32::try_from(first).map_or(FaceRole::New, FaceRole::Known)
                }
                _ => FaceRole::New,
            }
        })
        .collect()
}

/// Marks as new, besides the faces `roles` has as new, every face that
/// shares an edge with one of them: a face next to a new one may have
/// grown into it (a wall a chamfer's tool ends in takes the tool's end
/// face), and is then no longer a piece of what it was.
pub(crate) fn with_neighbours(body: &Body, roles: &mut [FaceRole]) {
    let mut users: Vec<Vec<usize>> = vec![Vec::new(); body.edges.len()];
    for (index, face) in body.faces.iter().enumerate() {
        for coedge in face
            .loops
            .iter()
            .filter_map(|id| body.loop_(*id))
            .flat_map(|loop_| &loop_.coedges)
        {
            if let Some(list) = users.get_mut(coedge.edge.0 as usize) {
                list.push(index);
            }
        }
    }
    let new: Vec<bool> = roles.iter().map(|r| *r == FaceRole::New).collect();
    for list in &users {
        if list.iter().any(|&f| new.get(f).copied().unwrap_or(false)) {
            for &face in list {
                if let Some(role) = roles.get_mut(face) {
                    *role = FaceRole::New;
                }
            }
        }
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used)]
mod tests {
    use super::sound;
    use craft3d_kernel::primitives;
    use craft3d_math::{Frame, Vec3};
    use craft3d_topo::{Body, merge};

    fn block(corner: [f64; 3], size: [f64; 3]) -> Body {
        let frame = Frame::WORLD
            .at(Vec3::new(corner[0], corner[1], corner[2]))
            .unwrap();
        primitives::block(&frame, size[0], size[1], size[2]).unwrap()
    }

    /// A block standing on the middle of a larger one's top, as two shells
    /// of one body: the corners of its foot lie inside the larger block's
    /// top face, so the parts touch though no vertex of one lies on a
    /// vertex or an edge of the other. Regeneration refuses such a body as
    /// zero thickness; a second try that left one must not pass.
    #[test]
    fn a_body_whose_shells_touch_is_not_sound() {
        let linear = 1e-6;
        let large = block([0.0, 0.0, 0.0], [10.0, 10.0, 2.0]);
        let on_it = block([4.0, 4.0, 2.0], [2.0, 2.0, 2.0]);
        let above = block([4.0, 4.0, 3.0], [2.0, 2.0, 2.0]);
        assert!(sound(&large, linear), "one block");
        let apart = merge(&[&large, &above]).unwrap().0;
        assert!(
            sound(&apart, linear),
            "two blocks, one a unit above the other"
        );
        let touching = merge(&[&large, &on_it]).unwrap().0;
        assert!(
            !sound(&touching, linear),
            "a block standing on the other's top"
        );
    }
}
