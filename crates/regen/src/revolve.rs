//! Revolutions in regeneration: the profiles of a solved sketch are turned
//! about a line in the sketch's plane.
//!
//! **A full turn that touches itself** (the developer's decision of
//! 2026-12-08). Where a full turn brings a profile round to meet itself in
//! a point of the axis (a corner there that no line along the axis meets,
//! a circle or an arc that touches it: `craft3d_kernel::revolve`, *Where a
//! full turn touches itself*), its body has zero thickness there, which
//! decisions.md (2026-10-18) refuses. The revolve refuses it itself, in
//! words that say where and what to do ([`standalone_refusal`]), unless its body
//! is the tool of a boolean that takes it ([`taken_as_tool`]): then the
//! boolean refuses it where its result would keep that point
//! ([`tool_refusal`]: a cut or an intersection whose target holds the
//! point, a join whose target does not hold it), and builds it where the
//! result leaves the point out. Which boolean takes the body is a matter
//! of the features after the revolve, which the cache compares for a
//! revolve that touches itself ([`takers_state`]).

use crate::extrude::{Swept, swap_start_and_end, swept};
use crate::{FeatureResult, angle};
use craft3d_doc::{
    BooleanOp, Document, Feature, FeatureId, FeatureKind, Geometry, Revolve, RevolveAxis,
};
use craft3d_expr::Evaluation;
use craft3d_kernel::KernelError;
use craft3d_kernel::extrude::Origins;
use craft3d_math::{Portable, Vec3};
use craft3d_topo::Body;
use std::f64::consts::TAU;

use craft3d_kernel::revolve::revolve_feature;

/// A point where the body of a full turn touches itself, as the feature
/// says it.
#[derive(Clone, Debug, PartialEq)]
pub struct RevolvePinch {
    /// The point, in model space.
    pub at: Vec3,
    /// The curves that meet there, as the sketch calls them: one ("e2", a
    /// circle or an arc that touches the axis) or two ("e4 and e9", a
    /// corner of the profile on the axis).
    pub curves: String,
    /// Two curves meet there at a corner.
    pub corner: bool,
}

impl RevolvePinch {
    /// What meets the axis there, and where.
    fn said(&self) -> String {
        if self.corner {
            format!(
                "{} meet on the axis at {}, where no line of the profile runs along it",
                self.curves,
                point(self.at)
            )
        } else {
            format!("{} touches the axis at {}", self.curves, point(self.at))
        }
    }

    /// What can be done about it, besides placing a tool.
    fn remedies(&self, tolerance: f64) -> String {
        let tolerance = craft3d_kernel::short_number(tolerance);
        if self.corner {
            format!(
                "turn it through less than a full turn, move the corner of {} off the axis by more than the tolerance ({tolerance}), or run the profile along the axis there (a line on the axis)",
                self.curves
            )
        } else {
            format!(
                "turn it through less than a full turn, or move {} clear of the axis by more than the tolerance ({tolerance})",
                self.curves
            )
        }
    }
}

/// What a revolve feature made: its body and origins, the faces and edges
/// that answer to another piece's name (`craft3d_kernel::revolve::Revolved`),
/// and where it touches itself.
pub(crate) struct Built {
    pub(crate) body: Body,
    pub(crate) origins: Origins,
    pub(crate) faces_whole: Vec<Option<u32>>,
    pub(crate) edges_whole: Vec<Option<u32>>,
    pub(crate) pinched: Vec<RevolvePinch>,
    /// The sketch's name, for the words.
    pub(crate) sketch: String,
}

/// A point as a message says it.
pub(crate) fn point(at: Vec3) -> String {
    let n = |v: f64| craft3d_kernel::short_number(v + 0.0);
    format!("({}, {}, {})", n(at.x), n(at.y), n(at.z))
}

/// Why a revolve whose full turn touches itself, and whose body no
/// boolean takes as its tool, is refused: where, and what to do (the
/// first point's remedies; every point is listed, three at most).
pub(crate) fn standalone_refusal(built: &Built, tolerance: f64) -> Option<String> {
    refusal(&built.sketch, &built.pinched, tolerance)
}

/// [`standalone_refusal`] of the points `pinched` of a revolve of the
/// sketch named `sketch`.
fn refusal(sketch: &str, pinched: &[RevolvePinch], tolerance: f64) -> Option<String> {
    let first = pinched.first()?;
    let mut said: Vec<String> = pinched.iter().take(3).map(RevolvePinch::said).collect();
    if pinched.len() > 3 {
        said.push(format!("{} more such points", pinched.len() - 3));
    }
    let one = pinched.len() == 1;
    Some(format!(
        "sketch `{}`: a full turn brings the profile round to meet itself on the axis ({}), so the body would touch itself there (zero thickness); {}; or make the revolve the tool of a cut or an intersection whose target leaves {} out, or of a join whose target holds {}",
        sketch,
        said.join("; "),
        first.remedies(tolerance),
        if one { "that point" } else { "those points" },
        if one { "it" } else { "them" },
    ))
}

/// Why a boolean refuses the revolve `made_by`, its tool, whose full turn
/// touches itself at `pinch`, against the target `target`: where the
/// point lies (`place`: "inside", "outside", "on the surface of"), and
/// that the result would keep it.
pub(crate) fn tool_refusal(
    op: BooleanOp,
    made_by: &str,
    target: &str,
    pinch: &RevolvePinch,
    place: &str,
    tolerance: f64,
) -> String {
    let (verb, wanted) = match op {
        BooleanOp::Union => ("join", "inside"),
        BooleanOp::Subtract => ("cut", "outside"),
        BooleanOp::Intersect => ("intersection", "outside"),
        BooleanOp::Sew => ("sewing", "outside"),
    };
    format!(
        "tool: `{made_by}` is a full turn that meets itself on the axis ({}), so the tool touches itself there (zero thickness); that point lies {place} `{target}`, so the {verb} would keep it in the result; {}, or place the tool so that point lies {wanted} `{target}`",
        pinch.said(),
        pinch.remedies(tolerance)
    )
}

/// The features after the revolve `feature` that take its body (their
/// [`FeatureKind::sources`] hold it), in history order, each with whether
/// it is built (on, and not rolled back), up to the one that decides
/// ([`taken_as_tool`]: the last of the list): the first that is built, or
/// the first that is switched off and passes the revolve's body on (a
/// pattern, a move or a blend of it, a boolean whose target it is), or the
/// first that is rolled back. One switched off that passes nothing of it
/// on (a copy that keeps its source, a layer, a boolean whose tool it is:
/// `pass::switched_off`) takes nothing and is passed over (the review of
/// 2026-12-08, round five, R5-3: a Jig's two cuts of one tool under
/// opposite conditions). Empty for a feature that is no revolve, and for
/// one whose body nothing takes. The cache compares it for a revolve that
/// touches itself.
pub(crate) fn takers_state(
    doc: &Document,
    variables: &Evaluation,
    feature: &Feature,
) -> Vec<(Feature, bool)> {
    if !matches!(feature.kind, FeatureKind::Revolve(_)) {
        return Vec::new();
    }
    let mut out = Vec::new();
    let mut after = false;
    let mut rolled_back = false;
    for later in &doc.features {
        if later.id == feature.id {
            after = true;
        } else if after && later.kind.sources().iter().any(|(id, _)| *id == feature.id) {
            let on = matches!(crate::pass::switch(variables, later), Ok(None));
            let built = !rolled_back && on;
            out.push((later.clone(), built));
            if built || rolled_back || carries_when_off(&later.kind, feature.id) {
                break;
            }
        }
        if doc.rollback == Some(later.id) {
            rolled_back = true;
        }
    }
    out
}

/// Whether a feature of `kind`, switched off, passes the body of `id` on
/// under its own name (`pass::switched_off`): a boolean passes its target
/// on, a copy that keeps its source, a layer, a sketch, a datum and a
/// split pass nothing of it, every other kind passes on the body it
/// changes.
fn carries_when_off(kind: &FeatureKind, id: FeatureId) -> bool {
    match kind {
        FeatureKind::Boolean(b) => b.target == id,
        FeatureKind::Transform(t) if t.keep => false,
        FeatureKind::Mirror(m) if m.keep => false,
        FeatureKind::PlaneCut(c) if c.keep => false,
        FeatureKind::Thicken(_)
        | FeatureKind::Plate(_)
        | FeatureKind::Sketch(_)
        | FeatureKind::DatumPlane(_)
        | FeatureKind::DatumAxis(_)
        | FeatureKind::DatumPoint(_)
        | FeatureKind::DatumHelix(_)
        | FeatureKind::OffsetProfile(_)
        | FeatureKind::Split(_) => false,
        other => other.sources().iter().any(|(source, _)| *source == id),
    }
}

/// The boolean that takes the body of the revolve `id` as its tool, when
/// the feature after it that decides ([`takers_state`], the last of
/// `takers`) is one, and is built: a union, a subtraction or an
/// intersection that does not keep its tool. The revolve then stands as
/// long as that boolean builds a result ([`fail_with_its_boolean`]).
pub(crate) fn taken_as_tool(takers: &[(Feature, bool)], id: FeatureId) -> Option<&Feature> {
    let (last, built) = takers.last()?;
    if !built {
        return None;
    }
    match &last.kind {
        FeatureKind::Boolean(b)
            if b.tool == id && b.target != id && !b.keep_tool && b.op != BooleanOp::Sew =>
        {
            Some(last)
        }
        _ => None,
    }
}

/// For a feature that is built (`feature`, not the boolean): why it is
/// refused where it reads the faces, edges or vertices of a revolve whose
/// full turn meets itself on the axis and that stands only as the tool of
/// a boolean after it (the review of 2026-12-08, round five, R5-2):
/// whether that revolve is left standing is that boolean's outcome, which
/// is not known here; after the boolean it is (`Cut` built: the faces are
/// the revolve's as it went into it; `Cut` failed: the revolve failed
/// too). `None` for every other feature.
pub(crate) fn read_before_its_boolean(
    doc: &Document,
    variables: &Evaluation,
    feature: &Feature,
    earlier: &[FeatureResult],
) -> Option<String> {
    let takes: Vec<FeatureId> = feature.kind.sources().iter().map(|(id, _)| *id).collect();
    for input in feature.kind.inputs() {
        if takes.contains(&input) {
            continue;
        }
        let Some(result) = earlier.iter().find(|r| r.id == input) else {
            continue;
        };
        let standing = result.status == crate::Status::Ok
            && result.consumed_by.is_none()
            && result.pinched.as_deref().is_some_and(|p| !p.is_empty());
        if !standing {
            continue;
        }
        let Some(revolve) = doc.feature(input) else {
            continue;
        };
        let takers = takers_state(doc, variables, revolve);
        if taken_as_tool(&takers, input).is_none() {
            continue;
        }
        // The boolean is not named: this feature's result is not made
        // from it, so a new name of it would not reach here.
        return Some(format!(
            "`{0}` is a full turn that meets itself on the axis and stands only as the tool of the boolean after this feature that takes it, so whether its faces stay is not known here; refer to them after that boolean, or turn `{0}` through less than a full turn",
            revolve.name
        ));
    }
    None
}

/// After the boolean `feature` was built (`result`): where it takes as its
/// tool a revolve whose full turn meets itself on the axis, which stands
/// only as that tool ([`taken_as_tool`]), and builds no result (it is
/// refused, the kernel fails, the result is empty, or its target is
/// absent), the revolve fails too, in its own words naming the boolean,
/// its body withdrawn, so no body that touches itself is left standing.
/// The same on every regeneration, whether the boolean was built again or
/// reused: what the revolve's result is follows from the boolean's.
/// Returns the revolve it failed, whose result changed here: what is made
/// from it after the boolean must not be reused from a regeneration in
/// which it stood (the cache gives it another stamp from here on).
pub(crate) fn fail_with_its_boolean(
    doc: &Document,
    variables: &Evaluation,
    feature: &Feature,
    result: &FeatureResult,
    results: &mut [FeatureResult],
    at: &std::collections::BTreeMap<FeatureId, usize>,
) -> Option<FeatureId> {
    let FeatureKind::Boolean(b) = &feature.kind else {
        return None;
    };
    if result.status == crate::Status::Ok && result.body.is_some() {
        return None;
    }
    let index = at.get(&b.tool).copied()?;
    let tool = results.get(index)?;
    let pinched = tool.pinched.clone()?;
    if tool.status != crate::Status::Ok || tool.consumed_by.is_some() || pinched.is_empty() {
        return None;
    }
    // Only the boolean it stands for: the one that decides.
    let revolve = doc.feature(b.tool)?;
    let takers = takers_state(doc, variables, revolve);
    if taken_as_tool(&takers, revolve.id).map(|f| f.id) != Some(feature.id) {
        return None;
    }
    let sketch = match &revolve.kind {
        FeatureKind::Revolve(r) => doc
            .feature(r.sketch)
            .map_or_else(|| r.sketch.to_string(), |f| f.name.clone()),
        _ => return None,
    };
    let first = pinched.first()?;
    // The boolean's own refusal of the point says the pinch again: what
    // follows it is where the point lies and what to do.
    let why = match (&result.status, &result.passed) {
        (crate::Status::Failed(why), _) => match why.split_once("(zero thickness); ") {
            Some((_, rest)) if why.starts_with("tool: `") => rest.to_string(),
            _ => format!(
                "{why}; until it builds, {}",
                first.remedies(doc.tolerance.linear)
            ),
        },
        (_, Some(crate::Passed::Nothing(why))) => format!(
            "its target is absent ({why}); {}",
            first.remedies(doc.tolerance.linear)
        ),
        _ => format!("it made no body; {}", first.remedies(doc.tolerance.linear)),
    };
    let mut said: Vec<String> = pinched.iter().take(3).map(RevolvePinch::said).collect();
    if pinched.len() > 3 {
        said.push(format!("{} more such points", pinched.len() - 3));
    }
    let tool = results.get_mut(index)?;
    tool.status = crate::Status::Failed(format!(
        "sketch `{sketch}`: a full turn brings the profile round to meet itself on the axis ({}), so the body would touch itself there (zero thickness); `{}`, which takes it as a tool, failed: {why}",
        said.join("; "),
        feature.name
    ));
    tool.body = None;
    tool.names = None;
    tool.instances = None;
    Some(revolve.id)
}

pub(crate) fn build(
    doc: &Document,
    variables: &Evaluation,
    feature: &Revolve,
    earlier: &[FeatureResult],
) -> Result<Built, String> {
    let Swept {
        name,
        sketch,
        solved,
        profiles,
        plane,
        tolerance,
    } = swept(doc, earlier, feature.sketch, "revolve")?;

    // The axis, in the sketch's own coordinates: a point and a direction.
    let (point, direction) = match feature.axis {
        RevolveAxis::X => ([0.0, 0.0], [1.0, 0.0]),
        RevolveAxis::Y => ([0.0, 0.0], [0.0, 1.0]),
        RevolveAxis::Line { entity } => {
            let line = sketch.entities.iter().find(|e| e.id == entity);
            let Some(&Geometry::Line { start, end }) = line.map(|e| &e.geometry) else {
                return Err(match line {
                    None => format!("axis: sketch `{name}` has no entity {entity}"),
                    Some(_) => format!(
                        "axis: {entity} of sketch `{name}` is not a line; the axis is a line of the sketch, or x or y"
                    ),
                });
            };
            let (Some(a), Some(b)) = (solved.point(start), solved.point(end)) else {
                return Err(format!(
                    "axis: {entity} of sketch `{name}` has no solved position"
                ));
            };
            let direction = [b.0 - a.0, b.1 - a.1];
            if direction[0].phypot(direction[1]) <= tolerance.linear {
                return Err(format!(
                    "axis: {entity} of sketch `{name}` has no length, so it gives no direction"
                ));
            }
            ([a.0, a.1], direction)
        }
        RevolveAxis::Datum { axis } => {
            let line = crate::datum::datum_axis(doc, earlier, axis, "axis")?;
            let made_by = doc.feature(axis).map_or("", |f| f.name.as_str());
            // A revolution turns about a line in the plane of its sketch.
            let (x, y, off) = plane.local(line.origin);
            let (dx, dy, lean) = (
                line.direction.dot(plane.x()),
                line.direction.dot(plane.y()),
                line.direction.dot(plane.z()),
            );
            let lean = lean.clamp(-1.0, 1.0).pasin();
            if lean.is_nan() || lean.abs() > tolerance.angular {
                return Err(format!(
                    "axis: `{made_by}` does not lie in the plane of sketch `{name}` (it makes {} deg with it); a revolution turns about a line in the sketch's plane",
                    lean.to_degrees()
                ));
            }
            if off.is_nan() || off.abs() > tolerance.linear {
                return Err(format!(
                    "axis: `{made_by}` does not lie in the plane of sketch `{name}` (it is {} beside it); a revolution turns about a line in the sketch's plane",
                    off.abs()
                ));
            }
            ([x, y], [dx, dy])
        }
    };

    let turn = angle(doc, variables, "angle", &feature.angle)?;
    if !turn.is_finite() || turn.abs() <= tolerance.angular {
        return Err(format!(
            "angle must be an angle other than zero, but `{}` is {} deg",
            feature.angle.source(),
            turn.to_degrees()
        ));
    }
    // A hair over a full turn is a full turn; more is a mistake.
    let size = turn.abs();
    if size > TAU * (1.0 + 1e-9) {
        return Err(format!(
            "angle is at most a full turn (360 deg), but `{}` is {} deg",
            feature.angle.source(),
            turn.to_degrees()
        ));
    }
    let size = size.min(TAU);
    let full = TAU - size <= tolerance.angular;
    let (from, to) = if full {
        (0.0, TAU)
    } else if feature.symmetric {
        (-size / 2.0, size / 2.0)
    } else if turn > 0.0 {
        (0.0, size)
    } else {
        (-size, 0.0)
    };
    // (A spline that ends on the axis sweeps a face whose surface closes
    // into a point there, a pole: measured and cut like any other since
    // 2026-10-14.)
    let revolved = revolve_feature(&profiles, &plane, point, direction, from, to, &tolerance)
        .map_err(|e| match e {
            // Curves are called what the sketch calls them.
            KernelError::CrossesAxis { curves } => {
                let list: Vec<String> = curves
                    .iter()
                    .map(|id| solved.curve_name(*id))
                    .collect();
                format!(
                    "axis: sketch `{name}` lies on both sides of the axis ({} reach across); a profile may touch the axis but not cross it",
                    list.join(", ")
                )
            }
            KernelError::UnsupportedCurve { id, reason } => {
                format!(
                    "sketch `{name}`: {} cannot be revolved about this axis: {reason}",
                    solved.curve_name(id)
                )
            }
            KernelError::PinchedOnAxis {
                curves: [a, b],
                hole,
                at,
                apart,
                tolerance,
            } => format!(
                "sketch `{name}`: {}",
                craft3d_kernel::pinched_on_axis(
                    &format!("{} and {}", solved.curve_name(a), solved.curve_name(b)),
                    hole.map(|h| solved.curve_name(h)).as_deref(),
                    at,
                    apart,
                    tolerance
                )
            ),
            other => other.to_string(),
        })?;
    let mut result = revolved.made;
    // "Start" is the cap in the sketch plane, as for an extrusion.
    if !full && !feature.symmetric && turn < 0.0 {
        swap_start_and_end(&mut result.origins);
    }
    let pinched = revolved
        .pinches
        .iter()
        .map(|pinch| {
            let [a, b] = pinch.curves.map(|id| solved.curve_name(id));
            let corner = a != b;
            RevolvePinch {
                at: pinch.at,
                curves: if corner { format!("{a} and {b}") } else { a },
                corner,
            }
        })
        .collect();
    Ok(Built {
        body: result.body,
        origins: result.origins,
        faces_whole: revolved.faces_whole,
        edges_whole: revolved.edges_whole,
        pinched,
        sketch: name.to_string(),
    })
}
