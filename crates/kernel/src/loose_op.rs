//! An operation on one body with loose entities (fillet, chamfer, the face
//! operations, shell, thicken): the decision of 2026-10-18, option (4),
//! as the boolean has it since slice 1 (`boolean/loose.rs`), for the
//! operations that change one body (slice 2, 2026-10-22;
//! `docs/design/booleans.md`, *Tolerant modelling, the second slice*).
//!
//! - **The body given** is checked first at the document's tolerance with
//!   its own table: a gap no entity records is refused, never hidden by
//!   the working tolerance.
//! - **The working tolerance** is the body's largest (its own table and
//!   the document's); the operation runs unchanged at that number.
//! - **What the result's entities carry.** An edge whose source (the
//!   operation's own map of where each entity came from) was loose and
//!   whose curve is still that edge's curve keeps that tolerance; a vertex
//!   whose source was loose and that is still at its point keeps its. An
//!   entity with another curve or point, or none from the body, is *new*.
//!   The result is checked at the document's tolerance with what it
//!   carries, and each entity that is not within its own and that the
//!   operation could have moved (a new or loose one, an exact edge ending
//!   at one or bounding a face the operation made or changed, an exact
//!   vertex at the end of such an edge) is measured and given what it
//!   needs, never more than the working tolerance. What still fails is
//!   refused.
//! - **The cap.** The document's (`loosest`, passed by regeneration; the
//!   default when none is given): a body whose working tolerance is above
//!   it is refused ([`KernelError::ToleranceAboveCap`]), and no entity of
//!   the result is looser than the body's working tolerance, so an
//!   operation never raises the largest tolerance of a body.
//!
//! A body without loose entities is worked on as it was before tolerant
//! entities existed, and what such an operation builds is bit for bit
//! what it built then. Only where it is refused because one of its own
//! tool booleans (the boolean that cuts a fillet's or a chamfer's tool,
//! a shell's hollow, a thicken's moved copy) was refused at the edge of
//! tolerance is it tried once more with those booleans snapping
//! ([`run_snapping`], [`Snap`]; tolerant modelling's stage 3, decided by
//! the developer on 2026-12-01): the numbers that put the tool half to
//! twice the tolerance from a face are the kernel's own, so the refusal's
//! advice, to place by exact values, cannot be followed there. The second
//! try is made only for a caller that gives the test its body must pass
//! besides the checks ([`crate::Sound`]: free of self-intersection, which
//! the kernel cannot look for on a mesh itself).

use crate::{KernelError, MAX_REPORTED};
use craft3d_math::Tolerance;
use craft3d_topo::{
    Body, Defect, EdgeId, FaceId, RECORD_MARGIN, VertexId, default_loosest, edge_faces,
    measure_edge, measure_vertex,
};
use std::collections::BTreeSet;

/// Checks of the result before giving up (as the boolean's).
const ROUNDS: usize = 3;

/// The boolean between a body an operation works on and a tool the
/// operation made from it.
///
/// Without `snap` (an operation on a body with loose entities, [`run`];
/// and every operation's first try): the boolean of `a` and `b` (one of
/// them `loose`, the body given to the operation, the other a tool made
/// from it) at [`for_tool`]'s tolerance; when that is refused and is
/// wider than `at`, again at `at`, whose refusal (the operation's as it
/// was before the widening) is then the one returned. For a `loose`
/// without loose entities that is the boolean at `at` and nothing else.
///
/// With `snap` (an operation on a body without loose entities, tried
/// again by [`run_snapping`]): [`Snap::boolean`], which runs at `at`
/// first and widens only a refusal at the edge of tolerance.
pub(crate) fn boolean_for_tool(
    a: &Body,
    b: &Body,
    op: crate::boolean::BooleanOp,
    loose: &Body,
    at: &Tolerance,
    options: &crate::boolean::BooleanOptions,
    snap: Option<Snap>,
) -> Result<crate::boolean::BooleanResult, KernelError> {
    if let Some(snap) = snap {
        return snap.boolean(a, b, op, at, options);
    }
    let wide = for_tool(loose, at);
    match crate::boolean::boolean_with(a, b, op, &wide, options) {
        Ok(result) => Ok(result),
        Err(_) if wide.linear != at.linear => crate::boolean::boolean_with(a, b, op, at, options),
        Err(error) => Err(error),
    }
}

/// The snap of an operation's own tool booleans on a body without loose
/// entities (tolerant modelling's stage 3; the developer's decision of
/// 2026-12-01, `docs/decisions.md`): a tool boolean refused at the edge
/// of tolerance is run again at [`TOOL_WIDENING`] times the document's
/// tolerance, where what was neither one place nor safely two (half to
/// twice the tolerance apart) is one, and its result's entities carry
/// what they need (`boolean/loose.rs`): one within the document's
/// tolerance stays exact, one that is not is measured and recorded, at
/// most at the widened tolerance, never above the document's cap. So the
/// operation's body may have loose entities (`Body::tolerances`, which
/// `document.check` lists) where it would otherwise be refused, and
/// nowhere else.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Snap {
    /// The tolerance a refused tool boolean is run again at.
    working: f64,
    /// The cap on any entity's own tolerance.
    cap: f64,
}

impl Snap {
    /// The snap in a document of `tolerance` whose cap on an entity's own
    /// tolerance is `loosest` (`None` for the default): `None` where the
    /// cap leaves no room above the document's tolerance.
    pub(crate) fn within(tolerance: &Tolerance, loosest: Option<f64>) -> Option<Snap> {
        let linear = tolerance.linear;
        let cap = loosest.unwrap_or_else(|| default_loosest(linear));
        let working = (TOOL_WIDENING * linear).min(cap);
        (working > linear).then_some(Snap { working, cap })
    }

    /// The boolean of `a` and `b` at `at`, the document's tolerance, as
    /// it is without the snap (bit for bit where it builds; an operand an
    /// earlier snap of the same operation left loose is worked at its
    /// largest tolerance, as every boolean works a loose operand). Where
    /// that is refused at the edge of tolerance, again at the snap's
    /// tolerance when that is wider than what the operands were worked
    /// at, the result's entities carrying what they need
    /// (`boolean::boolean_widened`). Where that is refused too, the first
    /// refusal is the one returned.
    pub(crate) fn boolean(
        self,
        a: &Body,
        b: &Body,
        op: crate::boolean::BooleanOp,
        at: &Tolerance,
        options: &crate::boolean::BooleanOptions,
    ) -> Result<crate::boolean::BooleanResult, KernelError> {
        let error = match crate::boolean::boolean_with(a, b, op, at, options) {
            Ok(result) => return Ok(result),
            Err(error) => error,
        };
        let worked = a
            .working_tolerance(at.linear)
            .max(b.working_tolerance(at.linear));
        if !crate::boolean::refused_at_edge(&error)
            || self.working.is_nan()
            || self.working <= worked
        {
            return Err(error);
        }
        let capped = crate::boolean::BooleanOptions {
            loosest: Some(self.cap),
            ..*options
        };
        match crate::boolean::boolean_widened(a, b, op, at, self.working, &capped) {
            Ok(result) => Ok(result),
            Err(_) => Err(error),
        }
    }
}

/// Whether `error` is an operation's refusal because one of its own tool
/// booleans was refused at the edge of tolerance.
fn tool_refused_at_edge(error: &KernelError) -> bool {
    match error {
        KernelError::FilletBoolean { error, .. }
        | KernelError::ChamferBoolean { error, .. }
        | KernelError::FaceOpBoolean { error, .. } => crate::boolean::refused_at_edge(error),
        // The same refusal, its search for what fits stopped short.
        KernelError::BlendUnsearched { error } => tool_refused_at_edge(error),
        _ => false,
    }
}

/// [`run`] for an operation with tool booleans of its own (fillet,
/// chamfer, shell, thicken), which `op` runs with the snap it is given
/// ([`boolean_for_tool`]).
///
/// A body with loose entities is [`run`] without a snap, as before. A
/// body without is run at the document's tolerance without a snap first,
/// and what that builds, or refuses for any other reason, is the answer:
/// every body built before the snap existed is built bit for bit. Only
/// where it is refused because a tool boolean was refused at the edge of
/// tolerance is the operation run once more with its tool booleans
/// snapping ([`Snap`]). What that builds is checked at the document's
/// tolerance with the tolerances it carries, held to the document's cap,
/// and then to `sound`, the caller's test that the body is free of
/// self-intersection ([`crate::Sound`]: what a second try may build is
/// held by the boolean's check at the wider tolerance, by the measured
/// check and by the operation's own, none of which looks for a body that
/// passes through itself), and returned; where it does not build, or
/// fails either, the first refusal stands, in its own words.
///
/// Without `sound` no second try is made: the operation is [`run`], and a
/// refusal is the first try's.
pub(crate) fn run_snapping<R>(
    operation: &'static str,
    body: &Body,
    tolerance: &Tolerance,
    loosest: Option<f64>,
    sound: Option<crate::Sound<'_>>,
    op: impl Fn(&Tolerance, Option<Snap>) -> Result<R, KernelError>,
    parts: impl FnOnce(&mut R) -> (&mut Body, Sources),
) -> Result<R, KernelError> {
    let Some(sound) = sound.filter(|_| !body.is_tolerant()) else {
        return run(
            operation,
            body,
            tolerance,
            loosest,
            |at| op(at, None),
            parts,
        );
    };
    let error = match op(tolerance, None) {
        Ok(result) => return Ok(result),
        Err(error) => error,
    };
    let Some(snap) = Snap::within(tolerance, loosest).filter(|_| tool_refused_at_edge(&error))
    else {
        return Err(error);
    };
    let Ok(mut result) = op(tolerance, Some(snap)) else {
        return Err(error);
    };
    let valid = {
        let (out, _) = parts(&mut result);
        craft3d_topo::check_remembered_capped(out, tolerance, snap.cap).is_empty() && sound(&*out)
    };
    if valid { Ok(result) } else { Err(error) }
}

/// How much wider than the working tolerance the boolean between a loose
/// body and a tool made from it runs ([`for_tool`]).
pub(crate) const TOOL_WIDENING: f64 = 4.0;

/// The tolerance for a boolean between `body`, given to an operation that
/// runs at `at` (its working tolerance), and a tool the operation made
/// from it (a fillet's or chamfer's tool, thicken's moved copy): for a
/// body with loose entities [`TOOL_WIDENING`] times `at`, else `at`
/// itself, bit for bit (tolerant modelling, slice 3, 2026-10-22).
///
/// An entity of a loose body lies up to the working tolerance `W` off
/// where it belongs, and the tool's entity made from it (or from its
/// neighbour) up to `W` the other way: the two that are one may be `2W`
/// apart. The boolean merges points within half its tolerance and
/// refuses points and faces between half and twice it apart (the band,
/// `docs/design/booleans.md`), so at `W` such a pair is refused ("two
/// points closer together than the tolerance can tell apart") and at
/// `4W` it is one. What the boolean builds is measured afterwards and
/// held to `W` all the same ([`run`]'s settle step): an entity that
/// needs more is refused, never recorded looser than the body was.
///
/// The wider band also refuses what lies between `2W` and `8W` apart (a
/// step or a slot of the body that small), which at `W` alone was told
/// apart: [`boolean_for_tool`] then tries `W`.
pub(crate) fn for_tool(body: &Body, at: &Tolerance) -> Tolerance {
    if body.is_tolerant() {
        Tolerance {
            linear: TOOL_WIDENING * at.linear,
            ..*at
        }
    } else {
        *at
    }
}

/// Where the entities of an operation's result came from, in the body
/// given: per face its face when it lies on that face's surface still
/// (`None` for a face made, merged or moved), per edge and vertex its
/// source (`None` for a new one).
pub(crate) struct Sources {
    pub faces: Vec<Option<FaceId>>,
    pub edges: Vec<Option<EdgeId>>,
    pub vertices: Vec<Option<VertexId>>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Origin {
    New,
    Loose,
    Exact,
}

/// Runs `op` on `body` as the module documentation says: unchanged for a
/// body without loose entities.
pub(crate) fn run<R>(
    operation: &'static str,
    body: &Body,
    tolerance: &Tolerance,
    loosest: Option<f64>,
    op: impl FnOnce(&Tolerance) -> Result<R, KernelError>,
    parts: impl FnOnce(&mut R) -> (&mut Body, Sources),
) -> Result<R, KernelError> {
    if !body.is_tolerant() {
        return op(tolerance);
    }
    let linear = tolerance.linear;
    let working = body.working_tolerance(linear);
    let cap = loosest.unwrap_or_else(|| default_loosest(linear));
    if working.is_nan() || working > cap {
        return Err(KernelError::ToleranceAboveCap {
            operation,
            tolerance: working,
            cap,
        });
    }
    let mut defects = craft3d_topo::check_remembered_capped(body, tolerance, cap);
    if !defects.is_empty() {
        defects.truncate(MAX_REPORTED);
        return Err(KernelError::InvalidBody {
            operation: "the body given to an operation",
            defects,
        });
    }
    let at = Tolerance {
        linear: working,
        ..*tolerance
    };
    let mut result = op(&at)?;
    let (out, sources) = parts(&mut result);
    carry(operation, body, out, &sources, tolerance, cap, working)?;
    Ok(result)
}

fn carry(
    operation: &'static str,
    body: &Body,
    out: &mut Body,
    sources: &Sources,
    tolerance: &Tolerance,
    cap: f64,
    working: f64,
) -> Result<(), KernelError> {
    let lost = || KernelError::Unsupported {
        operation,
        reason: craft3d_math::bug_text!(
            "the operation's map of where its entities came from does not fit its body"
        ),
        faces: Vec::new(),
    };
    // Start from nothing: what the operation's own steps recorded was
    // recorded at the working tolerance.
    out.tolerances = craft3d_topo::Tolerances::default();
    let mut edge_origin = Vec::with_capacity(out.edges.len());
    for (i, edge) in out.edges.iter().enumerate() {
        let source = sources.edges.get(i).copied().flatten();
        let origin = match source.and_then(|e| body.edge(e).map(|s| (e, s))) {
            Some((e, s)) if s.curve == edge.curve => {
                if body.edge_tolerance(e).is_some() {
                    Origin::Loose
                } else {
                    Origin::Exact
                }
            }
            _ => Origin::New,
        };
        edge_origin.push(origin);
    }
    let mut vertex_origin = Vec::with_capacity(out.vertices.len());
    for (i, vertex) in out.vertices.iter().enumerate() {
        let source = sources.vertices.get(i).copied().flatten();
        let origin = match source.and_then(|v| body.vertex(v).map(|s| (v, s))) {
            Some((v, s)) if s.point == vertex.point => {
                if body.vertex_tolerance(v).is_some() {
                    Origin::Loose
                } else {
                    Origin::Exact
                }
            }
            _ => Origin::New,
        };
        vertex_origin.push(origin);
    }
    // Loose entities kept keep their tolerance.
    for (i, origin) in edge_origin.iter().enumerate() {
        if *origin == Origin::Loose
            && let Some(e) = sources.edges.get(i).copied().flatten()
            && let Some(t) = body.edge_tolerance(e)
        {
            out.set_edge_tolerance(EdgeId(id(i)), t)
                .map_err(|_| lost())?;
        }
    }
    for (i, origin) in vertex_origin.iter().enumerate() {
        let v = VertexId(id(i));
        if *origin == Origin::Loose
            && let Some(s) = sources.vertices.get(i).copied().flatten()
            && let Some(t) = body.vertex_tolerance(s)
            && out.vertex_tolerance(v).is_none_or(|had| had < t)
        {
            out.set_vertex_tolerance(v, t).map_err(|_| lost())?;
        }
    }
    // Which entities the operation could have moved.
    let changed = |o: Option<&Origin>| matches!(o, Some(Origin::New | Origin::Loose));
    let face_changed: Vec<bool> = out
        .faces
        .iter()
        .enumerate()
        .map(|(f, face)| {
            match sources
                .faces
                .get(f)
                .copied()
                .flatten()
                .and_then(|s| body.face(s))
            {
                Some(s) => s.surface != face.surface || s.reversed != face.reversed,
                None => true,
            }
        })
        .collect();
    let faces_of = edge_faces(out);
    let movable_edges: Vec<bool> = out
        .edges
        .iter()
        .enumerate()
        .map(|(i, e)| {
            changed(edge_origin.get(i))
                || changed(vertex_origin.get(e.start.0 as usize))
                || changed(vertex_origin.get(e.end.0 as usize))
                || faces_of.get(i).is_some_and(|faces| {
                    faces
                        .iter()
                        .any(|f| face_changed.get(f.0 as usize).copied().unwrap_or(true))
                })
        })
        .collect();
    let mut movable_vertices: Vec<bool> = vertex_origin
        .iter()
        .map(|o| matches!(o, Origin::New | Origin::Loose))
        .collect();
    for (i, e) in out.edges.iter().enumerate() {
        if movable_edges.get(i).copied().unwrap_or(false) {
            for v in [e.start, e.end] {
                if let Some(slot) = movable_vertices.get_mut(v.0 as usize) {
                    *slot = true;
                }
            }
        }
    }
    settle(
        operation,
        out,
        &movable_edges,
        &movable_vertices,
        tolerance,
        cap,
        working,
    )
}

/// Measures every entity of `out` not within its own tolerance that may
/// have moved and gives it what it needs (at most `working`), then
/// checks: what still fails is refused.
fn settle(
    operation: &'static str,
    out: &mut Body,
    movable_edges: &[bool],
    movable_vertices: &[bool],
    tolerance: &Tolerance,
    cap: f64,
    working: f64,
) -> Result<(), KernelError> {
    let linear = tolerance.linear;
    let mut defects = craft3d_topo::check_capped(out, tolerance, cap);
    for _ in 0..ROUNDS {
        if defects.is_empty() {
            break;
        }
        let mut edges: BTreeSet<EdgeId> = BTreeSet::new();
        let mut vertices: BTreeSet<VertexId> = BTreeSet::new();
        for defect in &defects {
            match *defect {
                Defect::EdgeOffSurface { edge, .. } | Defect::EdgeNotProven { edge, .. } => {
                    edges.insert(edge);
                }
                Defect::VertexOffEdge { vertex, .. }
                | Defect::VertexTighterThanEdge { vertex, .. } => {
                    vertices.insert(vertex);
                }
                _ => {}
            }
        }
        let mut given = false;
        for edge in edges {
            if !movable_edges.get(edge.0 as usize).copied().unwrap_or(false) {
                continue;
            }
            let measured = measure_edge(out, edge, tolerance, cap).ok().flatten();
            let t = needed(measured, working);
            if t > out.edge_tolerance_at(edge, linear) {
                out.set_edge_tolerance(edge, t)
                    .map_err(|_| invalid(operation, defects.clone()))?;
                given = true;
            }
        }
        for vertex in vertices {
            if !movable_vertices
                .get(vertex.0 as usize)
                .copied()
                .unwrap_or(false)
            {
                continue;
            }
            let measured = measure_vertex(out, vertex).ok().flatten();
            let t = needed(measured, working);
            if t > out.vertex_tolerance_at(vertex, linear) {
                out.set_vertex_tolerance(vertex, t)
                    .map_err(|_| invalid(operation, defects.clone()))?;
                given = true;
            }
        }
        if !given {
            break;
        }
        defects = craft3d_topo::check_capped(out, tolerance, cap);
    }
    if defects.is_empty() {
        Ok(())
    } else {
        Err(invalid(operation, defects))
    }
}

fn invalid(operation: &'static str, mut defects: Vec<Defect>) -> KernelError {
    defects.truncate(MAX_REPORTED);
    KernelError::InvalidBody { operation, defects }
}

/// What an entity measured at `measured` is given: that, a little larger
/// (`RECORD_MARGIN`), never more than the working tolerance; one that
/// could not be measured gets the working tolerance, which the final
/// check holds it to.
fn needed(measured: Option<f64>, working: f64) -> f64 {
    measured.map_or(working, |m| (m * RECORD_MARGIN).min(working))
}

fn id(index: usize) -> u32 {
    u32::try_from(index).unwrap_or(u32::MAX)
}

#[cfg(test)]
mod tests {
    //! The snap of a tool boolean ([`Snap::boolean`], [`boolean_for_tool`])
    //! on bodies without loose entities, at three scales and in a turned
    //! frame: a tool 1.5 tolerances from a face, which the boolean
    //! refuses at the edge of tolerance, is cut or joined as the tool that
    //! touches the face; what the result's entities need beyond the
    //! document's tolerance is recorded, never above four times it; and
    //! one 2.5 tolerances off is the boolean it was, bit for bit.

    use super::{Snap, boolean_for_tool};
    use crate::KernelError;
    use crate::boolean::{BooleanOp, BooleanOptions, BooleanResult, boolean_with, refused_at_edge};
    use crate::primitives;
    use craft3d_math::{Frame, Tolerance, Transform, Vec3};
    use craft3d_topo::{Body, check, mass_properties};

    const SCALES: [f64; 3] = [1e-3, 1.0, 1e6];

    fn tolerance(k: f64) -> Tolerance {
        Tolerance::new(1e-6 * k, 1e-9).unwrap()
    }

    /// The box from `lo` to `hi` (given for scale 1), moved by `map`.
    fn boxed(k: f64, lo: [f64; 3], hi: [f64; 3], map: &Transform) -> Body {
        let frame = Frame::WORLD
            .at(Vec3::new(lo[0] * k, lo[1] * k, lo[2] * k))
            .unwrap();
        primitives::block(
            &frame,
            (hi[0] - lo[0]) * k,
            (hi[1] - lo[1]) * k,
            (hi[2] - lo[2]) * k,
        )
        .unwrap()
        .transformed(map)
        .unwrap()
    }

    fn frames(k: f64) -> [(&'static str, Transform); 2] {
        let turn = Transform::rotation(Vec3::new(0.4, -1.0, 0.7), 1.1)
            .unwrap()
            .then(&Transform::translation(Vec3::new(1.0, -2.0, 0.5) * k));
        [("upright", Transform::IDENTITY), ("turned", turn)]
    }

    fn trusted() -> BooleanOptions {
        BooleanOptions {
            trust_operands: true,
            ..BooleanOptions::default()
        }
    }

    /// What a snapped result must be: valid at the document's tolerance
    /// with the tolerances it carries, each of them above the document's
    /// and at most four times it and reported as raised, and its volume
    /// the closed form's within its area times the largest of them.
    fn held(result: &BooleanResult, volume: f64, k: f64, what: &str) -> Vec<String> {
        let tol = tolerance(k);
        let mut wrong = Vec::new();
        let defects = check(&result.body, &tol);
        if !defects.is_empty() {
            wrong.push(format!("{what}: invalid: {defects:?}"));
        }
        let table = &result.body.tolerances;
        let given: Vec<f64> = table
            .vertices()
            .map(|(_, t)| t)
            .chain(table.edges().map(|(_, t)| t))
            .collect();
        if given.len() != result.raised.len() {
            wrong.push(format!(
                "{what}: {} loose entities, {} reported raised",
                given.len(),
                result.raised.len()
            ));
        }
        let largest = table.largest().unwrap_or(0.0);
        for t in &given {
            if !(*t > tol.linear && *t <= 4.0 * tol.linear) {
                wrong.push(format!("{what}: an entity recorded at {t:e}"));
            }
        }
        match mass_properties(&result.body) {
            Ok(m) => {
                let off = (m.volume - volume * k * k * k).abs();
                let bound = m.area * largest + 1e-9 * m.volume.abs();
                println!(
                    "SNAP {what}: built, {} loose, largest {:.3} tolerances, volume off {off:e} of {bound:e} allowed",
                    given.len(),
                    largest / tol.linear
                );
                if off > bound {
                    wrong.push(format!("{what}: volume off by {off:e}, allowed {bound:e}"));
                }
            }
            Err(e) => wrong.push(format!("{what}: not measured: {e:?}")),
        }
        wrong
    }

    /// Thicken's two bodies where a second lump stands `gap` tolerances
    /// beside the face the layer's rim is continued along: a block
    /// 10 × 4 × 4 with a lump beside it from 4.5 up, and the same with
    /// the block's top moved up by 1. The layer, the second less the
    /// first, is the plate 10 × 4 × 1.
    fn layer(k: f64, gap: f64, map: &Transform) -> (Body, Body) {
        let x = 10.0 + gap * 1e-6;
        let lump = boxed(k, [x, -2.0, 4.5], [x + 4.0, 6.0, 7.5], map);
        // Two lumps in one body, put there as they are (the block with
        // its top moved up stands closer to the lump than a boolean
        // joins).
        let with_lump = |top: f64| {
            let block = boxed(k, [0.0, 0.0, 0.0], [10.0, 4.0, top], map);
            craft3d_topo::merge(&[&block, &lump]).unwrap().0
        };
        (with_lump(4.0), with_lump(5.0))
    }

    #[test]
    fn a_tool_boolean_in_the_band_snaps_and_one_clear_of_it_is_as_it_was() {
        let mut wrong = Vec::new();
        for k in SCALES {
            let tol = tolerance(k);
            let snap = Snap::within(&tol, None).unwrap();
            for (frame, map) in frames(k) {
                // Cut: a cutter 3 × 6 × 3 that takes a notch 2 × 6 × 1 out
                // of the top of a cube of 10 and ends, past the cube's
                // side, 1.5 tolerances from the face of a second lump
                // 4 × 14 × 14 that it does not cut (as a blend's tool goes
                // on past the end of its edge).
                let what = format!("scale {k}, {frame}, a cutter that ends beside a lump");
                let cut = |gap: f64, snap: Option<Snap>| {
                    let cube = boxed(k, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0], &map);
                    let x = 11.0 + gap * 1e-6;
                    let lump = boxed(k, [x, -2.0, -2.0], [x + 4.0, 12.0, 12.0], &map);
                    let body = craft3d_topo::merge(&[&cube, &lump]).unwrap().0;
                    let cutter = boxed(k, [8.0, 2.0, 9.0], [11.0, 8.0, 12.0], &map);
                    boolean_for_tool(
                        &body,
                        &cutter,
                        BooleanOp::Subtract,
                        &body,
                        &tol,
                        &trusted(),
                        snap,
                    )
                };
                match cut(1.5, None) {
                    Err(e) if refused_at_edge(&e) => {}
                    other => wrong.push(format!("{what}: without the snap: {other:?}")),
                }
                match cut(1.5, Some(snap)) {
                    Ok(result) => wrong.extend(held(&result, 1000.0 - 12.0 + 784.0, k, &what)),
                    Err(e) => wrong.push(format!("{what}: with the snap: {e}")),
                }
                // 2.5 tolerances off: the boolean as it was, bit for bit.
                match (cut(2.5, None), cut(2.5, Some(snap))) {
                    (Ok(a), Ok(b)) if a == b && !a.body.is_tolerant() => {}
                    (a, b) => wrong.push(format!(
                        "{what}: 2.5 tolerances off: {a:?} without, {b:?} with"
                    )),
                }

                // Join: a boss 4 × 4 × 2 whose foot is 1.5 tolerances from
                // the face of a cube of 10 it is added to (a concave
                // blend's tool is added): one body, the boss's foot on
                // the face within what its edges record.
                let what = format!("scale {k}, {frame}, a boss on a face");
                let cube = boxed(k, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0], &map);
                let boss = |gap: f64| {
                    let x = 10.0 + gap * 1e-6;
                    boxed(k, [x, 3.0, 3.0], [x + 2.0, 7.0, 7.0], &map)
                };
                let near = boss(1.5);
                match boolean_with(&cube, &near, BooleanOp::Union, &tol, &trusted()) {
                    Err(e) if refused_at_edge(&e) => {}
                    other => wrong.push(format!("{what}: without the snap: {other:?}")),
                }
                match snap.boolean(&cube, &near, BooleanOp::Union, &tol, &trusted()) {
                    Ok(result) => {
                        if result.body.shells.len() != 1 {
                            wrong.push(format!("{what}: {} shells", result.body.shells.len()));
                        }
                        wrong.extend(held(&result, 1032.0, k, &what));
                    }
                    Err(e) => wrong.push(format!("{what}: with the snap: {e}")),
                }
                let far = boss(2.5);
                let plain = boolean_with(&cube, &far, BooleanOp::Union, &tol, &trusted());
                let snapped = snap.boolean(&cube, &far, BooleanOp::Union, &tol, &trusted());
                match (&plain, &snapped) {
                    (Ok(a), Ok(b)) if a == b && !a.body.is_tolerant() => {}
                    _ => wrong.push(format!(
                        "{what}: 2.5 tolerances off: {plain:?} without, {snapped:?} with"
                    )),
                }
            }
        }
        assert!(wrong.is_empty(), "{}", wrong.join("\n"));
    }

    /// Thicken's two bodies with a second lump beside the face the layer's
    /// rim is continued along, 1.5 tolerances off (a pair thicken itself
    /// never asks of the boolean: the offset that makes the second body
    /// refuses it first, `crates/kernel/tests/tool_snap.rs`): at four times
    /// the tolerance the boolean refuses it as well (measured 2026-12-01),
    /// and the snap then answers with the first refusal, word for word.
    /// Should the boolean come to build it, it is held as every snapped
    /// result is.
    #[test]
    fn a_tool_boolean_the_wider_tolerance_does_not_build_keeps_its_first_refusal() {
        for k in SCALES {
            let tol = tolerance(k);
            let snap = Snap::within(&tol, None).unwrap();
            for (frame, map) in frames(k) {
                let what = format!("scale {k}, {frame}, the layer beside a lump");
                let (body, outer) = layer(k, 1.5, &map);
                let ask = |snap: Option<Snap>| {
                    boolean_for_tool(
                        &outer,
                        &body,
                        BooleanOp::Subtract,
                        &body,
                        &tol,
                        &trusted(),
                        snap,
                    )
                };
                let plain = ask(None);
                assert!(
                    matches!(&plain, Err(e) if refused_at_edge(e)),
                    "{what}: {plain:?}"
                );
                match ask(Some(snap)) {
                    Ok(result) => {
                        let wrong = held(&result, 40.0, k, &what);
                        assert!(wrong.is_empty(), "{}", wrong.join("\n"));
                    }
                    refused => assert_eq!(refused, plain, "{what}"),
                }
            }
        }
    }

    #[test]
    fn a_refusal_that_is_not_at_the_edge_of_tolerance_is_not_tried_again() {
        use crate::boolean::WIDENED;
        // Nothing left: the boolean's own answer, with and without, and
        // no boolean at the wider tolerance was asked for.
        let (k, map) = (1.0, Transform::IDENTITY);
        let tol = tolerance(k);
        let snap = Snap::within(&tol, None).unwrap();
        let small = boxed(k, [1.0, 1.0, 1.0], [2.0, 2.0, 2.0], &map);
        let large = boxed(k, [0.0, 0.0, 0.0], [3.0, 3.0, 3.0], &map);
        let plain = boolean_with(&small, &large, BooleanOp::Subtract, &tol, &trusted());
        let before = WIDENED.get();
        let snapped = snap.boolean(&small, &large, BooleanOp::Subtract, &tol, &trusted());
        assert!(
            matches!(plain, Err(KernelError::EmptyResult { .. })),
            "{plain:?}"
        );
        assert_eq!(plain, snapped);
        assert_eq!(WIDENED.get(), before, "a second boolean ran");
        // The count tells: a refusal at the edge of tolerance is tried
        // again, once (the boss 1.5 tolerances from the cube's face), and
        // a boolean that builds is not (the boss 2.5 tolerances off).
        let cube = boxed(k, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0], &map);
        for (gap, again) in [(1.5, 1), (2.5, 0)] {
            let x = 10.0 + gap * 1e-6;
            let boss = boxed(k, [x, 3.0, 3.0], [x + 2.0, 7.0, 7.0], &map);
            let before = WIDENED.get();
            let joined = snap.boolean(&cube, &boss, BooleanOp::Union, &tol, &trusted());
            assert!(joined.is_ok(), "{gap}: {joined:?}");
            assert_eq!(WIDENED.get() - before, again, "{gap} tolerances off");
        }
    }

    #[test]
    fn a_cap_at_the_tolerance_leaves_no_snap_and_a_cap_below_four_times_it_bounds_it() {
        let tol = tolerance(1.0);
        assert_eq!(Snap::within(&tol, Some(tol.linear)), None);
        let narrow = Snap::within(&tol, Some(3.0 * tol.linear)).unwrap();
        assert_eq!(
            (narrow.working, narrow.cap),
            (3.0 * tol.linear, 3.0 * tol.linear)
        );
        let wide = Snap::within(&tol, None).unwrap();
        assert_eq!(wide.working, 4.0 * tol.linear);
        assert_eq!(wide.cap, craft3d_topo::default_loosest(tol.linear));
    }
}
