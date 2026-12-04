//! Offset face: faces of a solid moved along their normals, with the
//! faces next to them following so that the body stays closed.
//!
//! A flat face moves to the parallel plane at the distance; a cylinder, a
//! sphere and a torus's tube grow or shrink by it, and a cone keeps its
//! angle and moves its apex along its axis; a freeform face becomes a
//! spline surface in the same parameters, held to a quarter of the
//! tolerance of its exact offset at the middles and quarters of its
//! sample steps (measured there, not bounded between), once the exact
//! offset is proven not to fold ([`craft3d_geom::offset`]); continued
//! past its borders where the face grows past them, and turned, by no
//! more than another quarter of the tolerance, along borders where it is
//! tangent to a neighbour ([`crate::offset_normal`]). Positive is outward, away
//! from the material: a boss grows and a hole narrows; negative is into
//! the material. The neighbours are not moved: their boundaries are, to
//! where their surfaces meet the moved one ([`crate::tweak`], which says
//! what is built and how a wrong solid is kept out).
//!
//! **Method: a local operation, not a tool and the boolean.** Inward, the
//! body cut by the half-space behind a moved plane would be the answer;
//! outward, the new material is bounded by the neighbours' continued
//! surfaces, which no tool that is easy to make has as its faces, and
//! which is the same computation as closing the body directly. So the
//! body is closed directly in both directions: one route, the faces stay
//! the faces they were (a block whose top moves has six faces, not
//! seven), and every entity keeps its number, which is what its name
//! follows (docs/decisions.md, 14 October 2026).
//!
//! **Too far.** A distance at which an edge shrinks to nothing, a face is
//! turned inside out, a hole leaves its face or the faces at a vertex no
//! longer meet is refused with the entity and the largest distance that
//! fits, found by halving. When no distance at all can be made, the
//! geometry is one that is not built (a neighbour whose continuation does
//! not meet the moved face in a line or a circle), and that is said
//! instead.

use crate::KernelError;
use crate::blend::rebuild::NoRebuild;
use crate::offset_blend::Fillet;
use crate::offset_normal::Turn;
use crate::tweak::{self, TweakError};
use craft3d_geom::offset::OffsetError;
use craft3d_geom::{Cone, Cylinder, NurbsSurface, Plane, Sphere, Surface, Torus};
use craft3d_math::Portable;
use craft3d_math::Tolerance;
use craft3d_topo::{Body, BodyKind, EdgeId, Face, FaceId, VertexId};
use std::collections::{BTreeMap, BTreeSet};

const OPERATION: &str = "offset face";

/// Most faces one offset takes.
pub const MAX_FACES: usize = 4096;

/// One face to move and how far along its outward normal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceOffset {
    pub face: FaceId,
    pub distance: f64,
}

/// What the caller knows of how faces of the body were made: per fillet
/// face, the radius it was made with (from its name and the feature that
/// made it). A fillet face is recognised without it, from its surface and
/// its neighbours (`crate::offset_blend`); with it, the radius made is
/// taken for the one measured when the two agree to the tolerance.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Blends {
    pub radii: BTreeMap<FaceId, f64>,
}

/// A body with faces moved and where each of its entities came from:
/// `faces[i]` is the face of the body given that `FaceId(i)` of `body`
/// is, and so on.
#[derive(Clone, Debug, PartialEq)]
pub struct Offset {
    pub body: Body,
    pub faces: Vec<FaceId>,
    pub edges: Vec<Option<EdgeId>>,
    pub vertices: Vec<Option<VertexId>>,
}

/// Why a surface has no offset.
pub(crate) enum NoOffset {
    /// The offset is nothing: a radius that reaches zero.
    Gone,
    /// A freeform face's offset folds over, or cannot be shown not to:
    /// the distance reaches a radius of curvature on that side.
    Folds,
    /// A freeform face's normal is not defined everywhere.
    NoNormal,
    /// A freeform face's offset could not be approximated.
    NoFit,
    /// Refused by the offset with this reason.
    Refused(&'static str),
}

/// How far a freeform face's offset may be from the exact one, as a share
/// of the tolerance (as the rolling-ball blends are held).
const OFFSET_SHARE: f64 = 0.25;

pub(crate) const FOLDS: &str = "the offset of the freeform face would fold over: the distance reaches a radius of curvature of the face on the side it moves to (or comes so near one that it cannot be shown not to)";
/// [`FOLDS`], said where the search for how far it can go stopped at its
/// work bound short of the fold (`bounded_fitting`).
pub(crate) const FOLDS_AT_LEAST: &str = "the offset of the freeform face would fold over: the distance reaches a radius of curvature of the face on the side it moves to (or comes so near one that it cannot be shown not to; how far it can go before it does was not found: what is said to fit here does, and more may)";
pub(crate) const RADIUS_ZERO: &str =
    "the radius of the face would reach zero: the face would vanish";
pub(crate) const RADIUS_ZERO_AT_LEAST: &str = "the radius of the face would reach zero: the face would vanish (how far it can go before it does was not found: what is said to fit here does, and more may)";
/// [`TURN_TOO_FAR`], said where the search stopped at its work bound
/// short of it.
pub(crate) const TURN_TOO_FAR_AT_LEAST: &str = "the faces are tangent here only to within an angle that, at this distance, parts their offsets by more than a quarter of the tolerance: they do not meet as tangent faces within it (how far they can go before they do not was not found: what is said to fit here does, and more may)";
pub(crate) const NO_NORMAL: &str = "the freeform face has a pole or a border or corner drawn into a point, where its normal and so its offset are not defined";
/// The work every face operation may do ([`craft3d_geom::allowance`]
/// units, about half a microsecond each in release), its tries at the
/// whole distance and its halving for the largest that fits together;
/// [`face_op_work`] adds what the faces moved and the body classified
/// against call for. The dearest face operations of the action matrix's
/// rotor: a start cap of a blade moved 0.17 mm, 82 million units on the
/// first blade and 275 and 293 million on the other two (the same
/// geometry turned: the classification casts its rays along fixed axes
/// and splits the pieces of the blades' surfaces where they lie at a
/// slant, six times as many there); the bound is half as much again as
/// the dearest, so that every copy gets the same verdict. A search on
/// blend faces of a few hundred spans ran for minutes before it ended
/// (fuzzing, 2026-10-17) and now ends at the bound.
pub const FACE_OP_WORK: u64 = 450_000_000;

/// What [`face_op_work`] adds per span of a freeform face that moves (its
/// offset is proven regular and fitted span by span) and per edge on a
/// face that moves (each is made again on its faces, and the body is
/// classified beside it).
pub const FACE_OP_WORK_PER_SPAN: u64 = 20_000;
pub const FACE_OP_WORK_PER_EDGE: u64 = 1_000_000;
/// What [`face_op_work`] adds per span of every freeform face of the body:
/// the points beside every edge made again are classified against all of
/// them.
pub const FACE_OP_WORK_PER_BODY_SPAN: u64 = 50_000;

pub(crate) const SPENT: &str = "it needs more work than one operation is allowed: each try of it is dear here (offsets of freeform faces of many spans, and the checks of the body they make), and the search for a size that fits did not end within the bound";
pub(crate) const TURN_TOO_FAR: &str = "the faces are tangent here only to within an angle that, at this distance, parts their offsets by more than a quarter of the tolerance: they do not meet as tangent faces within it";
pub(crate) const NO_FIT: &str =
    "the offset of the freeform face could not be approximated within the tolerance";

/// The surface at `distance` from that of `face`, along its outward
/// normal. A freeform face's is a B-spline surface within a share of the
/// tolerance of the exact offset ([`craft3d_geom::offset`]) of its
/// surface continued by `reach` past its borders ([`continued`]).
pub(crate) fn offset_surface(
    face: &Face,
    distance: f64,
    (reach, growth): (f64, Growth),
    turn: Option<&Turn>,
    tolerance: &Tolerance,
) -> Result<Surface, NoOffset> {
    let by = |grow: bool| if grow { reach } else { 0.0 };
    let [g0, g1, g2, g3] = growth;
    offset_surface_each(
        face,
        distance,
        [by(g0), by(g1), by(g2), by(g3)],
        turn,
        None,
        tolerance,
    )
}

/// [`offset_surface`] with a reach of its own per border
/// ([`reached_each`]). With `held`, a freeform offset is held to the
/// tolerance only within that length along the surface of its own domain
/// (`craft3d_geom::offset::Held`): the continuation is a box of
/// parameters, which can reach much further than any caller uses where
/// the surface moves fast across a border.
pub(crate) fn offset_surface_each(
    face: &Face,
    distance: f64,
    reaches: Reaches,
    turn: Option<&Turn>,
    held: Option<f64>,
    tolerance: &Tolerance,
) -> Result<Surface, NoOffset> {
    // Along the surface's own normal.
    let along = if face.reversed { -distance } else { distance };
    match &face.surface {
        Surface::Plane(plane) => {
            let frame = plane.frame();
            frame
                .at(frame.origin() + frame.z() * along)
                .map(|frame| Surface::Plane(Plane::new(frame)))
                .ok_or(NoOffset::Gone)
        }
        Surface::Cylinder(cylinder) => Cylinder::new(*cylinder.frame(), cylinder.radius() + along)
            .map(Surface::Cylinder)
            .map_err(|_| NoOffset::Gone),
        Surface::Sphere(sphere) => Sphere::new(*sphere.frame(), sphere.radius() + along)
            .map(Surface::Sphere)
            .map_err(|_| NoOffset::Gone),
        Surface::Torus(torus) => {
            let (major, minor) = torus.radii();
            Torus::new(*torus.frame(), major, minor + along)
                .map(Surface::Torus)
                .map_err(|_| NoOffset::Gone)
        }
        Surface::Cone(cone) => {
            // The same angle about the same axis; the radius at every
            // height changes by the distance over the cosine.
            let (slope, cosine) = (cone.half_angle().ptan(), cone.half_angle().pcos());
            if !(cosine > 0.0 && slope != 0.0) {
                return Err(NoOffset::Gone);
            }
            let radius = cone.radius() + along / cosine;
            let frame = cone.frame();
            let (frame, radius) = if radius >= 0.0 {
                (*frame, radius)
            } else {
                // The height the frame stands at is past the new apex:
                // stand it where the radius is what it was.
                let lift = (cone.radius() - radius) / slope;
                let Some(lifted) = frame.at(frame.origin() + frame.z() * lift) else {
                    return Err(NoOffset::Gone);
                };
                (lifted, cone.radius())
            };
            Cone::new(frame, radius, cone.half_angle())
                .map(Surface::Cone)
                .map_err(|_| NoOffset::Gone)
        }
        Surface::Bezier(_) | Surface::Nurbs(_) => {
            let (nurbs, over) =
                reached_each(&face.surface, reaches, tolerance).ok_or(NoOffset::NoFit)?;
            let turned = |u: f64, v: f64| turn.map_or(craft3d_math::Vec3::ZERO, |t| t.at(u, v));
            let held = held.map(|reach| craft3d_geom::offset::Held {
                around: nurbs.domain(),
                reach,
            });
            craft3d_geom::offset::offset_held(
                &face.surface,
                along,
                OFFSET_SHARE * tolerance.linear,
                over,
                &turned,
                held.as_ref(),
            )
            .map(Surface::Nurbs)
            .map_err(|error| match error {
                OffsetError::Folds { .. } | OffsetError::Unproven { .. } => NoOffset::Folds,
                OffsetError::NoNormal { .. } => NoOffset::NoNormal,
                OffsetError::Invalid(craft3d_geom::GeomError::Unsupported(why)) => {
                    NoOffset::Refused(why)
                }
                OffsetError::Spent => NoOffset::Refused(SPENT),
                OffsetError::OverBudget => NoOffset::Refused(
                    "the offset of the freeform face did not converge within the budget of one fit (its evaluations of the exact offset)",
                ),
                OffsetError::NoFit | OffsetError::Invalid(_) => NoOffset::NoFit,
            })
        }
    }
}

/// Which borders of a surface's parameter range to go on past: the start
/// and the end in u, the start and the end in v.
pub(crate) type Growth = [bool; 4];

/// How far to go on past each border of a surface's parameter range (the
/// start and the end in u, the start and the end in v).
pub(crate) type Reaches = [f64; 4];

/// Every border.
const ALL_BORDERS: Growth = [true; 4];

/// A freeform surface as a NURBS surface, and the box of parameters that
/// reaches about the reach of each of its borders past it (the start and
/// the end in u, the start and the end in v; nothing for one of 0), in a
/// direction in which it does not close on itself. `None` for another
/// kind of surface.
pub(crate) fn reached_each(
    surface: &Surface,
    reaches: Reaches,
    tolerance: &Tolerance,
) -> Option<(NurbsSurface, craft3d_geom::offset::Domain)> {
    let nurbs = match surface {
        Surface::Nurbs(n) => n.clone(),
        Surface::Bezier(b) => NurbsSurface::from_bezier(b).ok()?,
        _ => return None,
    };
    let ((u0, u1), (v0, v1)) = nurbs.domain();
    if !reaches.iter().any(|r| *r > 0.0 && r.is_finite()) {
        return Some((nurbs, ((u0, u1), (v0, v1))));
    }
    // How far the parameter has to go past a border for the surface to
    // reach that far: by the fastest speed across it along that border.
    let past = |reach: f64, along_u: bool, at: f64| {
        let speed = (0..=8)
            .map(|k| {
                let f = f64::from(k) / 8.0;
                let (_, du, dv) = if along_u {
                    nurbs.derivatives(at, v0 + (v1 - v0) * f)
                } else {
                    nurbs.derivatives(u0 + (u1 - u0) * f, at)
                };
                if along_u { du.length() } else { dv.length() }
            })
            .fold(0.0_f64, f64::max);
        if speed > 0.0 && speed.is_finite() {
            reach / speed
        } else {
            0.0
        }
    };
    let tol = tolerance.linear;
    let [r_u0, r_u1, r_v0, r_v1] = reaches;
    let (closes_u, closes_v) = (nurbs.closes(true, tol), nurbs.closes(false, tol));
    let by = |reach: f64, closes: bool, along_u: bool, at: f64| {
        if reach > 0.0 && reach.is_finite() && !closes {
            past(reach, along_u, at)
        } else {
            0.0
        }
    };
    let over = (
        (
            u0 - by(r_u0, closes_u, true, u0),
            u1 + by(r_u1, closes_u, true, u1),
        ),
        (
            v0 - by(r_v0, closes_v, false, v0),
            v1 + by(r_v1, closes_v, false, v1),
        ),
    );
    Some((nurbs, over))
}

/// A freeform surface continued past its borders by about `reach` along
/// it ([`reached_each`]) as the functions its end spans are, so every point of
/// it keeps its parameters: exactly where the weights allow, else within
/// a share of the tolerance; another surface, or one that cannot be
/// continued, as it is.
pub(crate) fn continued(
    surface: &Surface,
    reach: f64,
    growth: Growth,
    tolerance: &Tolerance,
) -> Surface {
    let by = |grow: bool| if grow { reach } else { 0.0 };
    let [g0, g1, g2, g3] = growth;
    continued_each(surface, [by(g0), by(g1), by(g2), by(g3)], tolerance)
}

/// [`continued`] with a reach of its own per border ([`reached_each`]).
pub(crate) fn continued_each(
    surface: &Surface,
    reaches: Reaches,
    tolerance: &Tolerance,
) -> Surface {
    let Some((nurbs, (u, v))) = reached_each(surface, reaches, tolerance) else {
        return surface.clone();
    };
    if (u, v) == nurbs.domain() {
        return surface.clone();
    }
    let tol = tolerance.linear;
    match nurbs.extended(u, v, tol) {
        Ok(wider) => Surface::Nurbs(wider),
        // A rational span continued far may need weights that are not
        // positive: the continued surface within a share of the
        // tolerance instead (its offset by nothing).
        Err(_) => craft3d_geom::offset::offset_over(surface, 0.0, OFFSET_SHARE * tol, (u, v))
            .map_or_else(|_| surface.clone(), Surface::Nurbs),
    }
}

/// How far the freeform faces are continued in the search for one that is
/// far enough, in multiples of the largest distance, growing.
const REACHES: [f64; 3] = [1.0, 4.0, 16.0];

/// Most tries of one offset in that search.
const MOST_TRIES: usize = 8;

/// Halvings in the search for the largest distance that fits.
const HALVINGS: usize = 48;

/// The work the halving for the largest distance that fits may do, after
/// the try at the whole distance has failed ([`craft3d_geom::allowance`]
/// units). The operation is refused either way; the halving only finds
/// what to tell (the largest part that fits), and it halves to the
/// tolerance, twenty tries and more. Where each try is cheap (analytic
/// faces count nothing) it goes on to the tolerance, as before. Where each
/// is dear (a shell or an offset of chamfers and fillets of cones, balls
/// and tori: 5 to 50 million units a try, and more time than that in the
/// classification of points against their faces), twenty tries ran past
/// a minute in release (the fuzzer's seeds 20795706, 20814691, 20818576,
/// 20832173 and 20833261, 2026-10-21). A try is made only while what the
/// halving has spent and the dearest try so far (the whole one included)
/// fit within this; otherwise it stops, with the largest part found to
/// fit so far (a part that does fit), or, when none was found yet, with
/// the reason the whole distance does not. Each try is itself held to
/// what is left of this, and one cut short there is not believed and
/// ends the halving: the dearest try so far says nothing of a part that
/// builds where the whole failed at once (a shell of six joined rings,
/// random design 20799495: the whole 9.5 million units, the half 852
/// million and 139 s; 2026-12-02).
pub const HALVING_WORK: u64 = 16_000_000;

pub(crate) fn refuse(
    operation: &'static str,
    faces: Vec<FaceId>,
    edge: Option<EdgeId>,
    reason: &'static str,
) -> KernelError {
    KernelError::FaceOp {
        operation,
        faces,
        edge,
        reason,
    }
}

/// The body with every face of `offsets` at `fraction` of its distance.
///
/// A freeform face that moves, or one next to a face that moves, may have
/// to go on past the borders of its surface (inward on a ball the band
/// between two planes grows toward the poles): when faces do not meet
/// where a freeform one ends, it is tried again with the freeform faces
/// among them continued, and when the same ones fail again, further
/// ([`REACHES`]).
fn at(
    body: &Body,
    offsets: &[FaceOffset],
    fillets: &BTreeMap<FaceId, Fillet>,
    fraction: f64,
    role: tweak::Role<'_>,
    operation: &'static str,
    tolerance: &Tolerance,
) -> Result<Body, TweakError> {
    let largest = offsets
        .iter()
        .map(|o| (o.distance * fraction).abs())
        .fold(0.0_f64, f64::max);
    let freeform = |face: &FaceId| {
        body.face(*face)
            .is_some_and(|data| matches!(data.surface, Surface::Bezier(_) | Surface::Nurbs(_)))
    };
    let moving: BTreeMap<FaceId, f64> = offsets
        .iter()
        .map(|o| (o.face, o.distance * fraction))
        .collect();
    // The freeform faces continued, past which borders, and how far (a
    // step of REACHES): first those the vertices are seen to pass.
    let mut grow = borders_passed(body, &moving);
    // The edges between faces that stay, along a border of one of them
    // as it is before it is continued: that border is an iso-curve of the
    // continued surface too.
    let still = crate::offset_normal::still_iso_edges(body, &moving, tolerance);
    let mut level = 0;
    let mut last = None;
    for _ in 0..MOST_TRIES {
        if craft3d_geom::allowance::pass() {
            return Err(TweakError::Unsupported {
                faces: Vec::new(),
                edge: None,
                reason: SPENT,
            });
        }
        let reach = REACHES.get(level).map_or(0.0, |times| times * largest);
        let mut wider = body.clone();
        for (face, growth) in &grow {
            if moving.contains_key(face) {
                continue;
            }
            if let Some(slot) = wider.faces.get_mut(face.0 as usize) {
                slot.surface = continued(&slot.surface, reach, *growth, tolerance);
            }
        }
        let reach_of = |face: FaceId| match grow.get(&face) {
            Some(growth) => (reach, *growth),
            None => (0.0, [false; 4]),
        };
        let got = surfaced(
            &wider, offsets, fillets, fraction, &reach_of, role, &still, operation, tolerance,
        );
        match got {
            Err(error @ (TweakError::Unsupported { .. } | TweakError::Vanishes { .. }))
                if ends_on_freeform(&error) =>
            {
                let named: Vec<FaceId> = match &error {
                    TweakError::Unsupported { faces, .. } | TweakError::Vanishes { faces, .. } => {
                        faces.iter().copied().filter(freeform).collect()
                    }
                    TweakError::Kernel(_) => Vec::new(),
                };
                // The faces named go on past every border; when they did
                // already, all of them go on further.
                let mut changed = false;
                for face in named {
                    let slot = grow.entry(face).or_insert([false; 4]);
                    if *slot != ALL_BORDERS {
                        *slot = ALL_BORDERS;
                        changed = true;
                    }
                }
                if !changed {
                    level += 1;
                }
                last = Some(error);
                if level >= REACHES.len() || grow.is_empty() {
                    break;
                }
            }
            other => return other,
        }
    }
    Err(last.unwrap_or(TweakError::Unsupported {
        faces: Vec::new(),
        edge: None,
        reason: tweak::FREEFORM,
    }))
}

/// Per freeform face, the borders of its surface's parameter range that a
/// vertex of it passes when the faces of `moving` move by their
/// distances: the new place of every vertex next to a moving face is
/// foreseen where the tangent planes of its faces, moved, meet (one step
/// of [`tweak`]'s iteration, a nearly tangent plane adding nothing), and a
/// face whose surface has its nearest point to it on a border, not square
/// below it, has to go on past that border.
fn borders_passed(body: &Body, moving: &BTreeMap<FaceId, f64>) -> BTreeMap<FaceId, Growth> {
    let uses = craft3d_topo::edge_faces(body);
    let mut around: Vec<BTreeSet<FaceId>> = vec![BTreeSet::new(); body.vertices.len()];
    for (index, edge) in body.edges.iter().enumerate() {
        for vertex in [edge.start, edge.end] {
            if let (Some(list), Some(faces)) = (around.get_mut(vertex.0 as usize), uses.get(index))
            {
                list.extend(faces.iter().copied());
            }
        }
    }
    let mut out: BTreeMap<FaceId, Growth> = BTreeMap::new();
    for (vertex, faces) in body.vertices.iter().zip(&around) {
        if !faces.iter().any(|f| moving.contains_key(f)) {
            continue;
        }
        let Some(to) = foresee(body, faces, vertex.point, moving) else {
            continue;
        };
        for face in faces.iter().filter(|f| {
            body.face(**f)
                .is_some_and(|d| matches!(d.surface, Surface::Bezier(_) | Surface::Nurbs(_)))
        }) {
            let Some(data) = body.face(*face) else {
                continue;
            };
            let Ok((u, v)) = data.surface.project(to) else {
                continue;
            };
            let Some(normal) = data.surface.normal(u, v) else {
                continue;
            };
            // Held by a border: the nearest point is not square below it
            // (by any amount: a vertex just past a border is past it).
            let off = to - data.surface.eval(u, v);
            let aside = (off - normal * off.dot(normal)).length();
            if aside <= tweak::SQUARE * off.length() + 1e-15 * (1.0 + to.length()) {
                continue;
            }
            let ((u0, u1), (v0, v1)) = data.surface.domain();
            let passed = [u <= u0, u >= u1, v <= v0, v >= v1];
            let slot = out.entry(*face).or_insert([false; 4]);
            for (s, p) in slot.iter_mut().zip(passed) {
                *s |= p;
            }
        }
    }
    out
}

/// Where a vertex at `at` of `faces` goes when the faces of `moving` move
/// by their distances, foreseen where the tangent planes of its faces,
/// moved, meet: one step of [`tweak`]'s iteration on the old surfaces, a
/// nearly tangent plane adding nothing. `None` where it cannot be had.
pub(crate) fn foresee(
    body: &Body,
    faces: &BTreeSet<FaceId>,
    at: craft3d_math::Vec3,
    moving: &BTreeMap<FaceId, f64>,
) -> Option<craft3d_math::Vec3> {
    let mut basis: Vec<craft3d_math::Vec3> = Vec::with_capacity(3);
    let mut solved: Vec<f64> = Vec::with_capacity(3);
    for face in faces {
        let Some(data) = body.face(*face) else {
            continue;
        };
        let Some(normal) = data.outward(at) else {
            continue;
        };
        let mut rest = normal;
        let mut right = moving.get(face).copied().unwrap_or(0.0);
        for (axis, c) in basis.iter().zip(&solved) {
            let along = normal.dot(*axis);
            right -= along * c;
            rest = rest - *axis * along;
        }
        let own = rest.length();
        if own <= tweak::TANGENT || basis.len() >= 3 {
            continue;
        }
        basis.push(rest * (1.0 / own));
        solved.push(right / own);
    }
    let mut to = at;
    for (axis, c) in basis.iter().zip(&solved) {
        to += *axis * *c;
    }
    to.is_finite().then_some(to)
}

/// Whether `error` is about freeform faces that no longer meet where one
/// of them ends: what continuing them may mend.
fn ends_on_freeform(error: &TweakError) -> bool {
    match error {
        TweakError::Unsupported { reason, .. } | TweakError::Vanishes { reason, .. } => {
            *reason == tweak::FREEFORM || *reason == tweak::LOST
        }
        TweakError::Kernel(_) => false,
    }
}

/// [`at`] with each freeform face that moves continued by `reach_of` it;
/// `still` are the edges between faces that do not move that lie along a
/// border of one of them before `body` continued it
/// ([`crate::offset_normal::still_iso_edges`]).
#[allow(clippy::too_many_arguments)]
fn surfaced(
    body: &Body,
    offsets: &[FaceOffset],
    fillets: &BTreeMap<FaceId, Fillet>,
    fraction: f64,
    reach_of: &dyn Fn(FaceId) -> (f64, Growth),
    role: tweak::Role<'_>,
    still: &BTreeMap<EdgeId, tweak::Iso>,
    operation: &'static str,
    tolerance: &Tolerance,
) -> Result<Body, TweakError> {
    let mut surfaces: BTreeMap<FaceId, Surface> = BTreeMap::new();
    let moving: BTreeMap<FaceId, f64> = offsets
        .iter()
        .map(|o| (o.face, o.distance * fraction))
        .collect();
    let rebuilt: BTreeSet<FaceId> = fillets.keys().copied().collect();
    let turns = crate::offset_normal::turns(body, &moving, &rebuilt, tolerance).map_err(|far| {
        TweakError::Vanishes {
            faces: far.faces,
            edge: None,
            reason: TURN_TOO_FAR,
        }
    })?;
    for offset in offsets {
        if craft3d_geom::allowance::pass() {
            return Err(TweakError::Unsupported {
                faces: vec![offset.face],
                edge: None,
                reason: SPENT,
            });
        }
        let Some(face) = body.face(offset.face) else {
            return Err(TweakError::Unsupported {
                faces: vec![offset.face],
                edge: None,
                reason: "there is no such face in the body",
            });
        };
        // A fillet is rebuilt between its supports' new surfaces, below.
        if fillets.contains_key(&offset.face) {
            continue;
        }
        let faces = vec![offset.face];
        let surface = offset_surface(
            face,
            offset.distance * fraction,
            reach_of(offset.face),
            turns.get(&offset.face),
            tolerance,
        );
        let surface = surface.map_err(|no| {
            match no {
                NoOffset::Gone => TweakError::Vanishes {
                    faces,
                    edge: None,
                    reason: RADIUS_ZERO,
                },
                // Nearer, the face bends less far than the distance.
                NoOffset::Folds => TweakError::Vanishes {
                    faces,
                    edge: None,
                    reason: FOLDS,
                },
                NoOffset::NoNormal => TweakError::Unsupported {
                    faces,
                    edge: None,
                    reason: NO_NORMAL,
                },
                NoOffset::NoFit => TweakError::Unsupported {
                    faces,
                    edge: None,
                    reason: NO_FIT,
                },
                NoOffset::Refused(why) => TweakError::Unsupported {
                    faces,
                    edge: None,
                    reason: why,
                },
            }
        })?;
        surfaces.insert(offset.face, surface);
    }
    let past = |face: FaceId| {
        let (reach, growth) = reach_of(face);
        let [start, end, _, _] = growth;
        (
            if start { reach } else { 0.0 },
            if end { reach } else { 0.0 },
        )
    };
    crate::offset_blend::rebuild_all(body, fillets, &moving, &mut surfaces, &past, tolerance)
        .map_err(|(face, why)| match why {
            NoRebuild::Vanishes => TweakError::Vanishes {
                faces: vec![face],
                edge: None,
                reason: crate::offset_blend::VANISHES,
            },
            NoRebuild::Fails(reason) => TweakError::Unsupported {
                faces: vec![face],
                edge: None,
                reason,
            },
        })?;
    let mut iso = crate::offset_normal::iso_edges(body, &moving, tolerance);
    for (edge, along) in still {
        iso.entry(*edge).or_insert(*along);
    }
    tweak::resurface_along(body, &surfaces, &iso, &rebuilt, role, operation, tolerance)
}

/// [`offset_faces`] in the words of `operation`, for the operations that
/// are made of it.
pub(crate) fn offset_for(
    body: &Body,
    offsets: &[FaceOffset],
    blends: &Blends,
    operation: &'static str,
    tolerance: &Tolerance,
) -> Result<Body, KernelError> {
    offset_for_known(
        body,
        offsets,
        blends,
        None,
        tweak::Role::RESULT,
        operation,
        tolerance,
    )
}

/// [`offset_for`], with the fillets among the faces that move already
/// recognised (`crate::offset_blend::fillets` of exactly those faces and
/// `blends`), so a caller that needed them first does not prove them
/// twice.
///
/// `role`: what becomes of a vertex of four or more faces that the moved
/// faces no longer meet in (`tweak::Corners`: split for the shell's hollow
/// only), and the solid the body made is taken from, where it is not the
/// result (`tweak::Role`).
pub(crate) fn offset_for_known(
    body: &Body,
    offsets: &[FaceOffset],
    blends: &Blends,
    known: Option<BTreeMap<FaceId, Fillet>>,
    role: tweak::Role<'_>,
    operation: &'static str,
    tolerance: &Tolerance,
) -> Result<Body, KernelError> {
    let tol = tolerance.linear;
    if !(tol.is_finite() && tol > 0.0 && tolerance.angular.is_finite() && tolerance.angular > 0.0) {
        return Err(KernelError::InvalidSize {
            name: "tolerance",
            value: tol,
        });
    }
    if body.kind != BodyKind::Solid {
        return Err(refuse(
            operation,
            Vec::new(),
            None,
            "the body is a sheet: offsetting, shelling or thickening a sheet is not built yet (only the faces of a solid can be moved)",
        ));
    }
    if offsets.len() > MAX_FACES {
        return Err(refuse(
            operation,
            Vec::new(),
            None,
            "more faces than one operation takes",
        ));
    }
    let mut largest = 0.0_f64;
    for (index, offset) in offsets.iter().enumerate() {
        if !offset.distance.is_finite() {
            return Err(KernelError::InvalidSize {
                name: "distance",
                value: offset.distance,
            });
        }
        if offsets
            .iter()
            .take(index)
            .any(|earlier| earlier.face == offset.face)
        {
            return Err(refuse(
                operation,
                vec![offset.face],
                None,
                "the face is given twice",
            ));
        }
        largest = largest.max(offset.distance.abs());
    }
    if offsets.is_empty() || largest <= tol {
        return Err(refuse(
            operation,
            Vec::new(),
            None,
            "there is nothing to move: no face, or a distance that cannot be told from none at this tolerance",
        ));
    }
    let defects = craft3d_topo::check(body, tolerance);
    if !defects.is_empty() {
        return Err(KernelError::InvalidBody {
            operation,
            defects: defects.into_iter().take(crate::MAX_REPORTED).collect(),
        });
    }
    // The fillets among the faces that move are rebuilt, not offset
    // (`crate::offset_blend`): refused before anything is built where a
    // face one rolls along stays, too far in closed form where its radius
    // would reach zero.
    let moving: BTreeMap<FaceId, f64> = offsets.iter().map(|o| (o.face, o.distance)).collect();
    let keys: BTreeSet<FaceId> = moving.keys().copied().collect();
    let fillets = match known {
        Some(known) => known,
        None => crate::offset_blend::fillets(body, &keys, &blends.radii, tolerance),
    };
    if let Some(faces) = crate::offset_blend::stays(&fillets, &moving) {
        return Err(refuse(operation, faces, None, crate::offset_blend::STAYS));
    }
    if let Some((part, face)) = crate::offset_blend::vanishing(&fillets, &moving, tolerance)
        && part < 1.0
    {
        let fits = part * largest;
        if fits.is_nan() || fits <= tol {
            return Err(refuse(
                operation,
                vec![face],
                None,
                crate::offset_blend::VANISHES,
            ));
        }
        return Err(KernelError::FaceOpTooFar {
            operation,
            faces: vec![face],
            edge: None,
            reason: crate::offset_blend::VANISHES,
            value: largest,
            largest: fits,
        });
    }
    let moved: Vec<FaceId> = offsets.iter().map(|o| o.face).collect();
    let search = |fillets: &BTreeMap<FaceId, Fillet>| {
        let unfolded = |fraction: f64| {
            offsets.iter().all(|offset| {
                if fillets.contains_key(&offset.face) {
                    return true;
                }
                let Some(face) = body.face(offset.face) else {
                    return true;
                };
                if !matches!(face.surface, Surface::Bezier(_) | Surface::Nurbs(_)) {
                    return true;
                }
                let along = offset.distance * fraction * if face.reversed { -1.0 } else { 1.0 };
                craft3d_geom::offset::regular(&face.surface, along).is_ok()
            })
        };
        fitting_with(
            |fraction| at(body, offsets, fillets, fraction, role, operation, tolerance),
            Some(&unfolded),
            largest,
            operation,
            tolerance,
            face_op_work(body, &moved),
        )
    };
    // Where the rebuilt fillets do not make a body (a fillet that cannot
    // be rebuilt, or one rebuilt that the closing of the body refuses),
    // the fillets are offset as any freeform face instead, which holds
    // each to its exact offset within its share of the tolerance or
    // refuses it; the refusal said is the first one. Both within one bound
    // on their work together.
    //
    // The second way is tried at the whole distance alone: a search builds
    // only at its whole distance (`bounded_fitting` answers with a body
    // from `attempt(1.0)` alone, and with a refusal after any halving),
    // and the second way's refusal is never said, so its halving could
    // change nothing. It took 14 of the 44 s of the random design
    // 20802370's shell (2026-11-25): the torus behind an open face thinned
    // towards nothing, its halving's two tries 4.8 and 78.8 million units.
    craft3d_geom::allowance::within(face_op_work(body, &moved), || {
        let first = search(&fillets);
        if first.is_ok() || fillets.is_empty() {
            return first;
        }
        let whole = craft3d_geom::allowance::within(face_op_work(body, &moved), || {
            let made = at(
                body,
                offsets,
                &BTreeMap::new(),
                1.0,
                role,
                operation,
                tolerance,
            );
            // A try during which the bound was reached is not believed
            // (`bounded_fitting`).
            if craft3d_geom::allowance::exhausted() {
                None
            } else {
                made.ok()
            }
        });
        whole.map_or(first, Ok)
    })
}

/// `attempt(1.0)`, the whole of an operation whose size is `largest`
/// (a length: how far the farthest thing moves); when that goes too far,
/// [`KernelError::FaceOpTooFar`] with the largest part of it that fits,
/// found by halving (`attempt(fraction)`), or, when no part of it fits,
/// [`KernelError::FaceOp`] with what is not built.
pub(crate) fn fitting(
    attempt: impl Fn(f64) -> Result<Body, TweakError>,
    largest: f64,
    operation: &'static str,
    tolerance: &Tolerance,
    bound: u64,
) -> Result<Body, KernelError> {
    fitting_with(attempt, None, largest, operation, tolerance, bound)
}

/// [`fitting`], where a freeform face's offset that folds over is told by
/// `unfolded(fraction)` (true when every freeform face's offset at that
/// part of its distance is proven not to fold): its limit is found by
/// halving on that alone. Close to a fold the offset forms a cusp, and a
/// body built there costs more the closer it comes, without bound; the
/// limit is the surface's, not the body's. When the whole is proven
/// regular after all (the fold lay where a surface was continued), the
/// halving builds the body as for any other limit.
///
/// **Bounded.** The whole search is held to [`FACE_OP_WORK`]: the tries
/// and the proofs stop when it is reached, and the operation is refused
/// with [`SPENT`]. A try during which the bound was reached is not
/// believed, whatever it gave (a check cut short could have let a body
/// through), so a body that comes out is one whose try ran to its end.
pub(crate) fn fitting_with(
    attempt: impl Fn(f64) -> Result<Body, TweakError>,
    unfolded: Option<&dyn Fn(f64) -> bool>,
    largest: f64,
    operation: &'static str,
    tolerance: &Tolerance,
    bound: u64,
) -> Result<Body, KernelError> {
    craft3d_geom::allowance::within(bound, || {
        bounded_fitting(attempt, unfolded, largest, operation, tolerance)
    })
}

/// The spans of a freeform surface (its Bézier pieces); none for another.
pub(crate) fn spans(surface: &Surface) -> u64 {
    let distinct = |knots: &[f64], (lo, hi): (f64, f64)| -> u64 {
        let mut count = 0_u64;
        let mut last = f64::NAN;
        for &k in knots {
            if k > lo && k < hi && k != last {
                count += 1;
                last = k;
            }
        }
        count + 1
    };
    match surface {
        Surface::Bezier(_) => 1,
        Surface::Nurbs(s) => {
            let (u, v) = s.domain();
            distinct(s.knots_u(), u).saturating_mul(distinct(s.knots_v(), v))
        }
        _ => 0,
    }
}

/// How much dearer the offset of a span of `surface` is than that of a
/// bicubic span: the square of its count of control points per span over
/// sixteen (at least one). The proof that an offset does not fold works on
/// forms of about four times the degrees each way, and the fit on as many
/// samples as the span's polynomial asks for; measured, a span of the
/// mouse's top (degrees 14 and 5) cost 30 to 70 times a bicubic span of
/// the fuel tank's crown (2026-11-01), and `((15 · 6) / 16)²` is 32. A
/// shell of such a face was held to what bicubic spans may cost and ran
/// out of work on its first tries.
fn degree_weight(surface: &Surface) -> u64 {
    let (p, q) = match surface {
        Surface::Nurbs(s) => s.degrees(),
        Surface::Bezier(b) => (b.degree_u(), b.degree_v()),
        _ => return 0,
    };
    let per = (p as u64 + 1).saturating_mul(q as u64 + 1);
    (per.saturating_mul(per) / 256).max(1)
}

/// The work bound of a face operation on `body` that moves `moved`:
/// [`FACE_OP_WORK`], and more the more freeform spans (each weighed by its
/// degrees, [`degree_weight`]) and edges the faces that move have, so that a shell of many faces is not held to what one
/// offset may do.
pub(crate) fn face_op_work(body: &Body, moved: &[FaceId]) -> u64 {
    let moved_spans: u64 = moved
        .iter()
        .filter_map(|f| body.face(*f))
        .map(|f| spans(&f.surface).saturating_mul(degree_weight(&f.surface)))
        .sum();
    let body_spans: u64 = body.faces.iter().map(|f| spans(&f.surface)).sum();
    let moved_edges: usize = moved
        .iter()
        .filter_map(|f| body.face(*f))
        .flat_map(|f| f.loops.iter().filter_map(|l| body.loop_(*l)))
        .map(|l| l.coedges.len())
        .sum();
    FACE_OP_WORK
        .saturating_add(moved_spans.saturating_mul(FACE_OP_WORK_PER_SPAN))
        .saturating_add((moved_edges as u64).saturating_mul(FACE_OP_WORK_PER_EDGE))
        .saturating_add(body_spans.saturating_mul(FACE_OP_WORK_PER_BODY_SPAN))
}

fn bounded_fitting(
    attempt: impl Fn(f64) -> Result<Body, TweakError>,
    unfolded: Option<&dyn Fn(f64) -> bool>,
    largest: f64,
    operation: &'static str,
    tolerance: &Tolerance,
) -> Result<Body, KernelError> {
    let tol = tolerance.linear;
    let before = craft3d_geom::allowance::spent();
    let first = attempt(1.0);
    // The dearest try so far: what the next one is taken to cost.
    let mut dearest = craft3d_geom::allowance::spent().saturating_sub(before);
    let spent = |faces: Vec<FaceId>, edge: Option<EdgeId>| refuse(operation, faces, edge, SPENT);
    if craft3d_geom::allowance::exhausted() {
        let faces = match &first {
            Err(TweakError::Unsupported { faces, .. } | TweakError::Vanishes { faces, .. }) => {
                faces.clone()
            }
            _ => Vec::new(),
        };
        return Err(spent(faces, None));
    }
    let (faces, edge, reason) = match first {
        Ok(made) => return Ok(made),
        Err(TweakError::Kernel(error)) => return Err(error),
        Err(TweakError::Unsupported {
            faces,
            edge,
            reason,
        }) => return Err(refuse(operation, faces, edge, reason)),
        Err(TweakError::Vanishes {
            faces,
            edge,
            reason,
        }) => (faces, edge, reason),
    };
    // The largest part of the distance that can be made, by halving, to
    // within the tolerance (closer to where a face vanishes or folds, each
    // try is a body more nearly degenerate, and dearer).
    let folds = match unfolded {
        Some(proven) if reason == FOLDS && !proven(1.0) => Some(proven),
        _ => None,
    };
    let (mut fits, mut fails) = (0.0_f64, 1.0_f64);
    // The two largest parts built, and what stopped the smallest part
    // that failed (the whole, until a smaller part fails by an edge or a
    // face that vanishes): for the limit's own check, below.
    let mut built: Vec<(f64, Body)> = Vec::new();
    let mut stopped = (edge, reason);
    // What the smallest part that failed was refused for, with its faces
    // and its edge, where it was refused as going too far.
    let mut nearest: Option<(Vec<FaceId>, Option<EdgeId>, &'static str)> = None;
    let halving_from = craft3d_geom::allowance::spent();
    // Whether the halving stopped at its work bound.
    let mut cut_short = false;
    // A try of the halving, held to what is left of the halving's work:
    // `None` when that was reached during it, whatever it gave (a check cut
    // short could have let a body through, or failed one that fits), so
    // that a try dearer than the ones before it cannot run on past the
    // halving's bound (2026-12-02).
    let bounded = |fraction: f64| -> Option<Result<Body, TweakError>> {
        let halved = craft3d_geom::allowance::spent().saturating_sub(halving_from);
        craft3d_geom::allowance::within(HALVING_WORK.saturating_sub(halved), || {
            let made = attempt(fraction);
            (!craft3d_geom::allowance::exhausted()).then_some(made)
        })
    };
    for _ in 0..HALVINGS {
        let spent_halving = craft3d_geom::allowance::spent().saturating_sub(halving_from);
        if spent_halving.saturating_add(dearest) > HALVING_WORK {
            cut_short = true;
            break;
        }
        let middle = 0.5 * (fits + fails);
        if middle * largest <= tol || (fails - fits) * largest <= tol {
            break;
        }
        let before = craft3d_geom::allowance::spent();
        let holds = match folds {
            Some(proven) => proven(middle),
            None => match bounded(middle) {
                // Cut short by the operation's bound, or by the halving's:
                // not believed, and the halving ends.
                None => {
                    if craft3d_geom::allowance::exhausted() {
                        return Err(spent(faces, edge));
                    }
                    cut_short = true;
                    break;
                }
                Some(Ok(made)) => {
                    if built.len() == 2 {
                        built.remove(0);
                    }
                    built.push((middle, made));
                    true
                }
                Some(Err(TweakError::Vanishes {
                    faces,
                    edge,
                    reason,
                })) => {
                    stopped = (edge, reason);
                    nearest = Some((faces, edge, reason));
                    false
                }
                Some(Err(_)) => {
                    nearest = None;
                    false
                }
            },
        };
        dearest = dearest.max(craft3d_geom::allowance::spent().saturating_sub(before));
        if craft3d_geom::allowance::exhausted() {
            return Err(spent(faces, edge));
        }
        if holds {
            fits = middle;
        } else {
            fails = middle;
        }
    }
    if fits == 0.0 {
        // Not a matter of how far, or no part found to fit within the
        // halving's work: the reason the whole does not.
        return Err(refuse(operation, faces, edge, reason));
    }
    // The whole is refused for an edge that was not found again where its
    // faces meet: somewhere on the way they stopped meeting along it as
    // they did. That says nothing of what stops the faces first, which the
    // size said to fit is about: where the smallest part that failed was
    // stopped by something else (two edges that cross, a face gone
    // through, an edge that shrinks to nothing), that is what is said,
    // with its faces and its edge (2026-12-02: a ring's cut faces moved 5
    // said the edge was not found again, with the 1.58 at which the two
    // ovals of the cut first touch).
    let (faces, edge, reason) = match nearest {
        Some(first) if reason == tweak::LOST && first.2 != tweak::LOST => first,
        _ => (faces, edge, reason),
    };
    // The lower bound: what was found to fit, said as a distance that
    // fits and that more may.
    let at_least = |faces: Vec<FaceId>| KernelError::FaceOpTooFar {
        operation,
        faces,
        edge,
        reason: tweak::EDGE_GONE_AT_LEAST,
        value: largest,
        largest: fits * largest,
    };
    // The whole fails for an edge that goes, and the smallest part that
    // failed for something else (two edges that cross where a seam's end
    // slid round the circle two halves of one turned surface meet a plane
    // in: a fault of one distance, with distances that fit on either side
    // of it): the search closed in on that, not on where the edge goes.
    // One more try, half way from there to the whole, where the halving's
    // work has room for it: where it fits, what was found is no limit,
    // and is not said as one.
    if reason == tweak::EDGE_GONE && stopped.1 != tweak::EDGE_GONE && folds.is_none() {
        let above = 0.5 * (fails + 1.0);
        let room = craft3d_geom::allowance::spent()
            .saturating_sub(halving_from)
            .saturating_add(dearest)
            <= HALVING_WORK;
        let fitted =
            room && above > fails && above < 1.0 && bounded(above).is_some_and(|made| made.is_ok());
        if craft3d_geom::allowance::exhausted() {
            return Err(spent(faces, edge));
        }
        if fitted {
            return Err(at_least(faces));
        }
    }
    // An edge that shrinks to nothing is nearly gone at the largest part
    // that fits. Where it is not (the parts tried between were stopped by
    // something else that says the same: a seam's end that slid round the
    // circle two halves of one turned surface meet a plane in), what was
    // found is no limit, and none is said.
    if reason == tweak::EDGE_GONE
        && let (Some(going), tweak::EDGE_GONE) = stopped
        && folds.is_none()
    {
        if built.len() == 1 {
            // One part built: a second, to see how fast the edge goes.
            if let Ok(made) = attempt(0.5 * fits) {
                built.insert(0, (0.5 * fits, made));
            }
            if craft3d_geom::allowance::exhausted() {
                return Err(spent(faces, edge));
            }
        }
        if !goes_at(&built, going, fails, largest, tol) {
            return Err(refuse(operation, faces, edge, tweak::EDGE_GONE_UNSAID));
        }
        // The halving stopped at its work bound with room left between
        // the largest part that fits and the smallest that failed: the
        // edge is on its way to nothing somewhere in that room, and what
        // is said to fit is short of how far the faces can go by up to
        // as much. The refusal says that it is.
        if (fails - fits) * largest > tol {
            return Err(at_least(faces));
        }
    }
    // Any other reason: where the halving stopped at its work bound with
    // room left between the largest part that fits and the smallest that
    // failed, what is said to fit does and is no limit, and the refusal
    // says so (a straight edge out through a wall of 400 spans, seen from
    // the world's axes, where each try is dear: *below 5.09* said of a
    // floor that fits to 6.79; the review of 2026-11-15).
    let at_least_reason = match reason {
        tweak::EDGE_GONE => Some(tweak::EDGE_GONE_AT_LEAST),
        tweak::THROUGH => Some(tweak::THROUGH_AT_LEAST),
        tweak::CROSSES => Some(tweak::CROSSES_AT_LEAST),
        tweak::CROSSES_NEXT => Some(tweak::CROSSES_NEXT_AT_LEAST),
        tweak::FOLDED => Some(tweak::FOLDED_AT_LEAST),
        tweak::TOUCHES => Some(tweak::TOUCHES_AT_LEAST),
        tweak::CROSSED => Some(tweak::CROSSED_AT_LEAST),
        tweak::OUTLINE => Some(tweak::OUTLINE_AT_LEAST),
        tweak::RIMS => Some(tweak::RIMS_AT_LEAST),
        tweak::NESTING => Some(tweak::NESTING_AT_LEAST),
        tweak::TURNED => Some(tweak::TURNED_AT_LEAST),
        FOLDS => Some(FOLDS_AT_LEAST),
        RADIUS_ZERO => Some(RADIUS_ZERO_AT_LEAST),
        TURN_TOO_FAR => Some(TURN_TOO_FAR_AT_LEAST),
        tweak::NO_MEETING => Some(tweak::NO_MEETING_AT_LEAST),
        tweak::OFF_SURFACE => Some(tweak::OFF_SURFACE_AT_LEAST),
        tweak::LOST => Some(tweak::LOST_AT_LEAST),
        tweak::SEAM => Some(tweak::SEAM_AT_LEAST),
        tweak::FREEFORM => Some(tweak::FREEFORM_AT_LEAST),
        crate::offset_blend::VANISHES => Some(crate::offset_blend::VANISHES_AT_LEAST),
        // Any other reason (one that does not stop a search for a size
        // that fits) is said as before.
        _ => None,
    };
    if let Some(reason) = at_least_reason.filter(|_| cut_short && (fails - fits) * largest > tol) {
        return Err(KernelError::FaceOpTooFar {
            operation,
            faces,
            edge,
            reason,
            value: largest,
            largest: fits * largest,
        });
    }
    Err(KernelError::FaceOpTooFar {
        operation,
        faces,
        edge,
        reason,
        value: largest,
        largest: fits * largest,
    })
}

/// Whether the edge `going` is on its way to nothing at `fails`, the
/// smallest part of an operation that failed for want of it, by the two
/// largest parts `built`: its length there, carried on in a line, reaches
/// nothing no later than `fails` and the room the search left (three
/// times the gap to the larger part, for an edge that goes as a root of
/// what is left of its way, as an arc cut by a plane coming up to its
/// tangent does; and four tolerances of `largest`, the operation's size).
/// `false` where there are no two parts to tell by, or the edge does not
/// shorten.
fn goes_at(built: &[(f64, Body)], going: EdgeId, fails: f64, largest: f64, tol: f64) -> bool {
    let [(f1, smaller), (f2, larger)] = built else {
        return false;
    };
    let (Some(l1), Some(l2)) = (edge_length(smaller, going), edge_length(larger, going)) else {
        return false;
    };
    if !(f2 > f1 && l1 > l2 && largest > 0.0) {
        return false;
    }
    let gone = f2 + l2 * (f2 - f1) / (l1 - l2);
    gone <= fails + 3.0 * (fails - f2) + 4.0 * tol / largest
}

/// The length of an edge, along sixteen chords of its curve.
fn edge_length(body: &Body, edge: EdgeId) -> Option<f64> {
    let edge = body.edge(edge)?;
    let at = |k: u32| {
        edge.curve
            .eval(edge.range.0 + (edge.range.1 - edge.range.0) * f64::from(k) / 16.0)
    };
    let length: f64 = (0..16).map(|k| at(k).distance(at(k + 1))).sum();
    length.is_finite().then_some(length)
}

/// `body` with the faces of `offsets` moved along their outward normals
/// and the faces next to them following (see the module documentation).
///
/// **Errors.** [`KernelError::FaceOpTooFar`] for a distance at which an
/// edge or a face would vanish, with the largest that fits;
/// [`KernelError::FaceOp`] for what is not built or not a face;
/// [`KernelError::InvalidBody`] when the body given, or (a bug, or input
/// at the edge of tolerance) the result fails the checker.
pub fn offset_faces(
    body: &Body,
    offsets: &[FaceOffset],
    tolerance: &Tolerance,
) -> Result<Offset, KernelError> {
    offset_faces_with(body, offsets, &Blends::default(), tolerance)
}

/// Which of `faces` an offset would take for rolling-ball fillets and
/// rebuild (`crate::offset_blend`): for tests that hold the recognition to
/// faces that are fillets and to faces that only look like them.
#[doc(hidden)]
pub fn fillets_recognised(body: &Body, faces: &[FaceId], tolerance: &Tolerance) -> Vec<FaceId> {
    let keys: BTreeSet<FaceId> = faces.iter().copied().collect();
    crate::offset_blend::fillets(body, &keys, &BTreeMap::new(), tolerance)
        .into_keys()
        .collect()
}

/// [`offset_faces`], told how faces were made (`blends`: the radius each
/// fillet face was made with).
pub fn offset_faces_with(
    body: &Body,
    offsets: &[FaceOffset],
    blends: &Blends,
    tolerance: &Tolerance,
) -> Result<Offset, KernelError> {
    offset_faces_with_capped(body, offsets, blends, tolerance, None)
}

/// [`offset_faces_with`] held to the document's cap on an entity's own tolerance
/// (`loosest`; `None` for the default, `topo::DEFAULT_LOOSEST` times the
/// linear tolerance): a body with loose entities above it is refused.
pub fn offset_faces_with_capped(
    body: &Body,
    offsets: &[FaceOffset],
    blends: &Blends,
    tolerance: &Tolerance,
    loosest: Option<f64>,
) -> Result<Offset, KernelError> {
    crate::loose_op::run(
        OPERATION,
        body,
        tolerance,
        loosest,
        |at| offset_faces_at(body, offsets, blends, at),
        |r| {
            let sources = crate::loose_op::Sources {
                faces: r.faces.iter().map(|f| Some(*f)).collect(),
                edges: r.edges.clone(),
                vertices: r.vertices.clone(),
            };
            (&mut r.body, sources)
        },
    )
}

/// The operation itself, at the tolerance given.
fn offset_faces_at(
    body: &Body,
    offsets: &[FaceOffset],
    blends: &Blends,
    tolerance: &Tolerance,
) -> Result<Offset, KernelError> {
    offset_for(body, offsets, blends, OPERATION, tolerance).map(same_numbers)
}

/// What every face operation that moves faces asks of its input: a
/// usable tolerance, a solid that passes the checker, and faces of it,
/// each once and not too many.
pub(crate) fn usable(
    body: &Body,
    faces: &[FaceId],
    operation: &'static str,
    tolerance: &Tolerance,
) -> Result<(), KernelError> {
    let tol = tolerance.linear;
    if !(tol.is_finite() && tol > 0.0 && tolerance.angular.is_finite() && tolerance.angular > 0.0) {
        return Err(KernelError::InvalidSize {
            name: "tolerance",
            value: tol,
        });
    }
    if body.kind != BodyKind::Solid {
        return Err(refuse(
            operation,
            Vec::new(),
            None,
            "the body is a sheet: offsetting, shelling or thickening a sheet is not built yet (only the faces of a solid can be moved)",
        ));
    }
    if faces.is_empty() {
        return Err(refuse(operation, Vec::new(), None, "no face is given"));
    }
    if faces.len() > MAX_FACES {
        return Err(refuse(
            operation,
            Vec::new(),
            None,
            "more faces than one operation takes",
        ));
    }
    for (index, face) in faces.iter().enumerate() {
        if body.face(*face).is_none() {
            return Err(refuse(
                operation,
                vec![*face],
                None,
                "there is no such face in the body",
            ));
        }
        if faces.iter().take(index).any(|earlier| earlier == face) {
            return Err(refuse(
                operation,
                vec![*face],
                None,
                "the face is given twice",
            ));
        }
    }
    let defects = craft3d_topo::check(body, tolerance);
    if !defects.is_empty() {
        return Err(KernelError::InvalidBody {
            operation,
            defects: defects.into_iter().take(crate::MAX_REPORTED).collect(),
        });
    }
    Ok(())
}

/// What a body made by [`crate::tweak`] is: every entity under its own
/// number.
pub(crate) fn same_numbers(made: Body) -> Offset {
    let numbered = |count: usize| (0..count).map(|i| u32::try_from(i).unwrap_or(u32::MAX));
    Offset {
        faces: numbered(made.faces.len()).map(FaceId).collect(),
        edges: numbered(made.edges.len())
            .map(|i| Some(EdgeId(i)))
            .collect(),
        vertices: numbered(made.vertices.len())
            .map(|i| Some(VertexId(i)))
            .collect(),
        body: made,
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::panic)]

    use super::*;
    use std::cell::Cell;

    /// The search with tries that cost `units` each and fit up to `limit`
    /// of the whole distance (1 mm): what it ends with, and how many
    /// tries it made.
    fn search(units: u64, limit: f64) -> (Result<Body, KernelError>, usize) {
        search_by(|_| units, limit)
    }

    /// [`search`] with tries that cost `units(fraction)` each.
    fn search_by(units: impl Fn(f64) -> u64, limit: f64) -> (Result<Body, KernelError>, usize) {
        let tolerance = Tolerance::new(1e-6, 1e-9).unwrap();
        let tries = Cell::new(0_usize);
        let attempt = |fraction: f64| {
            tries.set(tries.get() + 1);
            craft3d_geom::allowance::charge(units(fraction));
            if fraction <= limit {
                Ok(Body::new(BodyKind::Solid))
            } else {
                Err(TweakError::Vanishes {
                    faces: vec![FaceId(0)],
                    edge: None,
                    reason: tweak::EDGE_GONE,
                })
            }
        };
        let got = fitting_with(attempt, None, 1.0, "test", &tolerance, u64::MAX);
        (got, tries.get())
    }

    /// A search whose whole fails for an edge not found again, whose
    /// parts above `other` of it fail for that too, those down to
    /// `limit` for two edges that cross, and those below fit.
    fn lost_search(other: f64, limit: f64) -> Result<Body, KernelError> {
        let tolerance = Tolerance::new(1e-6, 1e-9).unwrap();
        let attempt = |fraction: f64| {
            if fraction <= limit {
                Ok(Body::new(BodyKind::Solid))
            } else if fraction <= other {
                Err(TweakError::Vanishes {
                    faces: vec![FaceId(3), FaceId(4)],
                    edge: Some(EdgeId(7)),
                    reason: tweak::CROSSED,
                })
            } else {
                Err(TweakError::Vanishes {
                    faces: vec![FaceId(0)],
                    edge: Some(EdgeId(1)),
                    reason: tweak::LOST,
                })
            }
        };
        fitting_with(attempt, None, 1.0, "test", &tolerance, u64::MAX)
    }

    /// The whole refused for an edge that was not found again: what is
    /// said with the size that fits is what stops the faces there, with
    /// its own faces and edge; where that is the lost edge itself, the
    /// lost edge.
    #[test]
    fn a_lost_edge_gives_way_to_what_stops_the_faces_first() {
        match lost_search(0.7, 0.3) {
            Err(KernelError::FaceOpTooFar {
                faces,
                edge,
                reason,
                largest,
                ..
            }) => {
                assert_eq!(reason, tweak::CROSSED);
                assert_eq!((faces, edge), (vec![FaceId(3), FaceId(4)], Some(EdgeId(7))));
                assert!(largest <= 0.3 && largest > 0.3 - 2e-6, "{largest}");
            }
            other => panic!("{other:?}"),
        }
        match lost_search(0.3, 0.3) {
            Err(KernelError::FaceOpTooFar {
                faces,
                edge,
                reason,
                largest,
                ..
            }) => {
                assert_eq!(reason, tweak::LOST);
                assert_eq!((faces, edge), (vec![FaceId(0)], Some(EdgeId(1))));
                assert!(largest <= 0.3 && largest > 0.3 - 2e-6, "{largest}");
            }
            other => panic!("{other:?}"),
        }
    }

    /// Tries that cost nothing (analytic faces count no work) halve to the
    /// tolerance: the largest part that fits is found to within it.
    #[test]
    fn cheap_tries_halve_to_the_tolerance() {
        let (got, tries) = search(0, 0.3);
        match got {
            Err(KernelError::FaceOpTooFar { largest, .. }) => {
                assert!(largest <= 0.3 && largest > 0.3 - 2e-6, "{largest}");
            }
            other => panic!("{other:?}"),
        }
        assert!(tries > 15, "{tries}");
    }

    /// Dear tries end the halving once it has spent [`HALVING_WORK`]: the
    /// refusal comes with the largest part found to fit so far (a part
    /// that does fit), or, when none was found yet, with the reason the
    /// whole does not fit; either way after a few tries, not twenty.
    #[test]
    fn dear_tries_end_the_halving_at_its_work_bound() {
        // The whole, then 0.5 (fails), 0.25 (fits), 0.375 and 0.3125
        // (fail): four tries of a quarter of the halving's work each.
        let (got, tries) = search(HALVING_WORK / 4, 0.3);
        match got {
            Err(KernelError::FaceOpTooFar { largest, .. }) => assert_eq!(largest, 0.25),
            other => panic!("{other:?}"),
        }
        assert_eq!(tries, 5);
        // Nothing found to fit before the bound: refused by the reason.
        let (got, tries) = search(HALVING_WORK / 2, 0.01);
        match got {
            Err(KernelError::FaceOp { reason, .. }) => assert_eq!(reason, tweak::EDGE_GONE),
            other => panic!("{other:?}"),
        }
        assert_eq!(tries, 3);
    }

    /// A try of the halving dearer than the tries before it (the whole
    /// fails at once, a part builds a body) is held to what is left of the
    /// halving's work, and one cut short there is not believed: the
    /// halving ends with what was found before it. A shell of six joined
    /// rings (random design 20799495) failed whole in 9.5 million units,
    /// and its first part, half the thickness, built in 852 million and
    /// 139 s, 53 times the halving's work (2026-12-02).
    #[test]
    fn a_try_dearer_than_what_is_left_of_the_halving_is_cut_short() {
        let dear = |fraction: f64| {
            if fraction == 1.0 {
                HALVING_WORK / 100
            } else {
                4 * HALVING_WORK
            }
        };
        // Half fits, but the try at half is cut short: no part was found
        // to fit, refused by the reason the whole does not.
        let (got, tries) = search_by(dear, 0.6);
        match got {
            Err(KernelError::FaceOp { reason, .. }) => assert_eq!(reason, tweak::EDGE_GONE),
            other => panic!("{other:?}"),
        }
        assert_eq!(tries, 2);
        // Tries within what is left of the halving are believed as before:
        // just under a fifth of its work each, the whole free; 0.5 and
        // 0.5625 fit, 0.75 and 0.625 do not, and 0.59375, the fifth, fits.
        let (got, tries) = search_by(
            |fraction| {
                if fraction == 1.0 {
                    0
                } else {
                    HALVING_WORK / 5 - 1
                }
            },
            0.6,
        );
        match got {
            Err(KernelError::FaceOpTooFar { largest, .. }) => assert_eq!(largest, 0.59375),
            other => panic!("{other:?}"),
        }
        assert_eq!(tries, 6);
    }
}

#[cfg(test)]
#[path = "offset_face_second_way_review.rs"]
mod second_way_review;
