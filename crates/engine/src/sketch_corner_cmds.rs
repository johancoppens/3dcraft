//! Rounding and cutting the corners of a sketch where two lines meet:
//! `sketch.fillet` and `sketch.chamfer` (2026-12-08).
//!
//! The two lines keep their ids, so the faces an extrusion makes of them
//! keep their names (`side(e5)`): each is cut back from the corner to
//! where the new arc or line begins. The corner point stays where the
//! lines would meet, so every constraint and dimension on it keeps its
//! meaning. A constraint whose meaning is the line's own two ends (its
//! length, an equal length, a midpoint on it) is rewired to those ends as
//! they were: a length to the distance between its two points, an equal
//! length or a midpoint to a construction line between them. Nothing is
//! removed.
//!
//! The new curve is tied to the lines by ordinary constraints, counted so
//! that the sketch keeps the degrees of freedom it had and gains the size
//! of the cut when that is a plain number: one for the radius of the arcs
//! of one call (kept equal), two per corner for a chamfer's distances. A
//! size written as an expression is held by a constraint and follows the
//! variables. Only a corner of two lines is taken: one where a line meets
//! an arc, or two arcs meet, is refused (not yet).
//!
//! Every tie is signed, an angle from one line to another, so that a
//! corner has one solution: the one drawn (the review of 2026-12-09, R1-1
//! to R1-3; `sketch_shapes_cmds` holds its shapes the same way). Each
//! line is held at no angle from a construction line between its cut end
//! and the corner point, drawn the way the line runs (`tie_side`): far
//! end, cut and corner point lie in this order on one ray. An arc's
//! centre is held by a construction line from its end on the first line
//! to it, a quarter turn from that line's tie on the side the corner was
//! drawn on, and by the two ties being equally long. A cut by distances
//! lies on
//! its side of the first line by the foot of its middle on that line, a
//! quarter turn from it; a cut by a distance and an angle by that angle,
//! which is signed. One row carries the side, in each form. A `pointOn` and
//! a tangency do not know their side: with them a radius or a distance
//! taken through 0, or past what its line has, left the arc or the cut
//! on the far side of the corner with the sketch ok, a valid body that
//! was wrong (830.21 where 798.07 is right), or a sketch failed for good.
//! Now a value that cannot be drawn leaves no solution: the sketch fails,
//! nothing is stored, and the corner is whole again when the value is
//! back. That includes a corner turned inside out (a width below 0, the
//! corner's own angle through 0 or half a turn): the mirrored corner
//! could be drawn, but a sketch stored there has to cross what cannot be
//! drawn to come back, and whether it does would depend on the steps
//! taken. A corner keeps the side it was drawn on, and a corner's line
//! that is held level or upright keeps the way it was drawn (`keep_ways`):
//! a rectangle by two corners with both sizes below 0 is the rectangle
//! turned half round, which the corner's own ties allow.

use crate::commands::{Run, fail, failing, spec};
use crate::params::Params;
use crate::sketch_cmds::{change, entity_id, ids, number_expr, sketch_ref, sketch_result};
use crate::sketch_mirror_cmds::{axis_line, new_axis};
use crate::sketch_shapes_cmds::{Given, angle_value, length_value, new_point, the_tolerance};
use crate::{CommandError, CommandSpec, Session};
use craft3d_doc::{
    ConstraintId, ConstraintKind, DistanceDirection, EntityId, Expr, FeatureId, Geometry, Sketch,
    SketchError,
};
use craft3d_math::Portable;
use serde_json::{Map, Value, json};
use std::collections::{BTreeMap, BTreeSet};

pub(crate) static SPECS: &[CommandSpec] = &[
    spec!("sketch.fillet", "Sketch Fillet", r#"{"sketch": id or name, "corners": [point id or [line id, line id], ...], "radius": number or expr}"#,
        "Rounds corners of a sketch where two lines meet, in one undo step: an arc of radius tangent to both lines, the lines cut back to it and keeping their ids (an extrusion's side faces keep their names; name a cap endCap(), its full name gains the arc). A corner is the point where its two lines end (\"e2\") or the two lines ([\"e5\", \"e6\"], needed where more than two curves end at the point); one call rounds up to 50 corners with one radius. radius as a number is how the arcs are drawn (one degree of freedom more); as an expression it is held and follows the variables. The corner keeps the side and the way it was drawn: a value that cannot be drawn (the radius 0 or less or too large for a line, the corner turned inside out or its two lines laid on each other, a size below 0 of a level rectangle written with variables) fails the sketch saying what changed, nothing moves, and the corner is whole again when the value is back. Refused at the command: a radius too large or too small for a corner (with the largest or the smallest that works), a corner of a line and an arc, a corner rounded or cut before, lines in a pattern's seed or under a text. Limit: a rounded corner opened to 179 degrees or flatter is drawn, but a jump of the angle from there straight back to a sharp corner can fail the sketch; take the angle to 178 degrees or less first. The construction lines it adds are the corner's ties: leave them, and take a corner back with edit.undo. Returns arcs, centers, points (per corner the arc's ends: [on the first line, on the second]), sides (per corner [first line, second line]), corners, constraints, construction, rewired (constraints moved from a line onto its ends) and, beside redundant, kept: what each constraint listed there is kept for (a level line's way; leave it in unless the line is to tilt or turn: without it a size taken below 0 can turn the drawing half round, and the step back may then fail until undone). More: docs/guide/concepts.md, Corners and mirrors. Example, after sketch.rect {\"sketch\": \"S\", \"from\": [0, 0], \"to\": [40, 20]}: {\"sketch\": \"S\", \"corners\": [\"e1\", \"e2\", \"e3\", \"e4\"], \"radius\": 3}", doc: true, sketch_fillet),
    spec!("sketch.chamfer", "Sketch Chamfer", r#"{"sketch": id or name, "corners": [point id or [line id, line id], ...], "distance": number or expr, "second": number or expr, "angle": number or expr}"#,
        "Cuts corners of a sketch where two lines meet with a straight line, in one undo step, the lines cut back to its ends and keeping their ids; corners as for sketch.fillet (the point where two lines end, \"e2\", or the two lines, [\"e5\", \"e6\"]; up to 50 a call). Three forms: distance alone, the same along both lines; distance and second, along the corner's first line and along the other; distance and angle, the cut leaving the first line at angle inside the corner (45 deg at a square corner cuts the same along both). The first line is the one that ends at the corner, then the one that starts there, else the lower id; a pair is taken as given, and sides in the answer says which. Plain numbers are a free drawing (two degrees of freedom more per corner); once any value is an expression every value is held and follows the variables. The cut keeps the side and the way it was drawn: a value that cannot be drawn (a distance 0 or less or longer than its line, an angle whose cut misses the second line, the corner turned inside out, a size below 0 of a level rectangle written with variables) fails the sketch saying what changed, nothing moves, and the corner is whole again when the value is back. Refused at the command: a size too large or too small for a corner (with the largest or the smallest distance that works where there is one), a corner of a line and an arc, a corner rounded or cut before, lines in a pattern's seed or under a text. The construction lines it adds are the corner's ties: leave them, and take a corner back with edit.undo. Returns lines (the cuts), points (per corner the cut's ends: [on the first line, on the second]), sides, corners, constraints, construction, rewired and, beside redundant, kept (as for sketch.fillet). More: docs/guide/concepts.md, Corners and mirrors. Example, after sketch.rect {\"sketch\": \"S\", \"from\": [0, 0], \"to\": [40, 20]}: {\"sketch\": \"S\", \"corners\": [[\"e5\", \"e6\"]], \"distance\": 4, \"angle\": \"30 deg\"}", doc: true, sketch_chamfer),
];

/// Most corners one command rounds or cuts. A corner costs the solver
/// five rows (six rounded with the others of its call), and the solve
/// costs the cube of a sketch's rows: on a held polygon, 50 corners
/// rounded in one call are drawn in a seventh of a second and follow the
/// polygon's size and their own radius; 100 are drawn in five seconds and
/// no longer follow their radius (the solve passes its work limit and the
/// sketch fails); 250 are not drawn (Check 48307040810, the main server,
/// debug). The cap is what was measured to follow, and can be raised
/// later without changing any document; more corners take more calls,
/// up to what the sketch's solve can carry.
const MAX_CORNERS: usize = 50;

type Xy = (f64, f64);

fn invalid<T>(what: impl Into<String>) -> Result<T, SketchError> {
    Err(SketchError::Invalid(what.into()))
}

/// An entity kind with its article, for messages: "an arc", "a circle".
pub(crate) fn a_kind(type_name: &str) -> String {
    let name = match type_name {
        "interpolated" => "live spline",
        "formula" => "formula curve",
        "image" => "image point",
        other => other,
    };
    let article = if name.starts_with(['a', 'e', 'i', 'o', 'u']) {
        "an"
    } else {
        "a"
    };
    format!("{article} {name}")
}

/// Up to ten ids, for a message.
fn list(ids: &[EntityId]) -> String {
    let mut shown: Vec<String> = ids.iter().take(10).map(ToString::to_string).collect();
    if ids.len() > shown.len() {
        shown.push("…".into());
    }
    shown.join(", ")
}

// ---------------------------------------------------------------- corners

/// A corner as a command names it.
#[derive(Clone, Copy)]
enum CornerArg {
    /// The point where its two lines end.
    Point(EntityId),
    /// Its two lines, in the order the sizes of a cut refer to.
    Lines(EntityId, EntityId),
}

fn corner_args(p: &Params, command: &str) -> Result<Vec<CornerArg>, CommandError> {
    let Some(value) = p.get("corners") else {
        return fail(format!(
            "{command}: missing parameter `corners`: each corner the point where two lines end (\"e2\") or the two lines ([\"e5\", \"e6\"])"
        ));
    };
    let items: Vec<&Value> = match value {
        Value::Array(items) => items.iter().collect(),
        Value::String(_) | Value::Number(_) => vec![value],
        _ => {
            return fail(format!(
                "{command}: `corners` must be a list of corners, each the point where two lines end (\"e2\") or the two lines ([\"e5\", \"e6\"])"
            ));
        }
    };
    if items.is_empty() {
        return fail(format!(
            "{command}: `corners` is empty: give at least one corner"
        ));
    }
    if items.len() > MAX_CORNERS {
        return fail(format!(
            "{command}: at most {MAX_CORNERS} corners at a time, got {}: a sketch of many held corners is slow to solve and past some hundred constraints no longer follows its variables; give them in several calls, or round the edges of the body instead (feature.fillet)",
            items.len()
        ));
    }
    let mut corners = Vec::with_capacity(items.len());
    for item in items {
        corners.push(match item {
            Value::Array(pair) => match pair.as_slice() {
                [a, b] => CornerArg::Lines(
                    entity_id(command, "corners", a)?,
                    entity_id(command, "corners", b)?,
                ),
                _ => {
                    return fail(format!(
                        "{command}: a corner given by its lines is the two lines that meet there, [\"e5\", \"e6\"], got {} ids",
                        pair.len()
                    ));
                }
            },
            _ => CornerArg::Point(entity_id(command, "corners", item)?),
        });
    }
    Ok(corners)
}

/// One of the two lines of a corner, and its end there.
#[derive(Clone, Copy, PartialEq, Eq)]
struct Side {
    line: EntityId,
    at: EntityId,
}

/// A corner found in the sketch.
#[derive(Clone, Copy)]
struct Corner {
    /// The point it is named by.
    point: EntityId,
    first: Side,
    second: Side,
    /// Both lines are construction lines; the new curve is one too.
    construction: bool,
}

/// A line's two ends.
fn line_ends(s: &Sketch, id: EntityId) -> Result<(EntityId, EntityId), SketchError> {
    match &s.entity(id)?.geometry {
        Geometry::Line { start, end } => Ok((*start, *end)),
        other => invalid(format!(
            "{id} is {}: only a corner where two lines meet is rounded or cut yet, not one where a line meets an arc or another curve",
            a_kind(other.type_name())
        )),
    }
}

/// The end of the line of `side` away from the corner.
fn far_end(s: &Sketch, side: Side) -> Result<EntityId, SketchError> {
    let (start, end) = line_ends(s, side.line)?;
    Ok(if end == side.at { start } else { end })
}

/// Two points that are one, or are tied by a coincident constraint.
fn meet(s: &Sketch, p: EntityId, q: EntityId) -> bool {
    p == q
        || s.constraints.iter().any(|c| {
            matches!(c.kind, ConstraintKind::Coincident { a, b }
                if (a, b) == (p, q) || (a, b) == (q, p))
        })
}

/// The first line of a corner: the one that ends at the corner before the
/// one that starts there (round a polyline, the side before the corner);
/// when both end or both start there, the lower id.
fn ordered(s: &Sketch, a: Side, b: Side) -> (Side, Side) {
    let ends_there = |side: Side| matches!(line_ends(s, side.line), Ok((_, end)) if end == side.at);
    match (ends_there(a), ends_there(b)) {
        (true, false) => (a, b),
        (false, true) => (b, a),
        _ if a.line <= b.line => (a, b),
        _ => (b, a),
    }
}

/// The corner at a point: the two lines of the profile that end there or
/// at a point made coincident with it (construction lines when no curve
/// of the profile ends there).
fn corner_at(s: &Sketch, point: EntityId) -> Result<Corner, SketchError> {
    match &s.entity(point)?.geometry {
        Geometry::Point { .. } => {}
        Geometry::Image { .. } => {
            return invalid(format!(
                "{point} is an image point of a pattern: a corner of a pattern's images is not rounded or cut yet; do it in the seed before making the pattern"
            ));
        }
        other => {
            return invalid(format!(
                "{point} is {}, not a point: a corner is the point where two lines end (\"e2\") or the two lines as a pair ([\"e5\", \"e6\"])",
                a_kind(other.type_name())
            ));
        }
    }
    let mut here = BTreeSet::from([point]);
    for constraint in &s.constraints {
        if let ConstraintKind::Coincident { a, b } = constraint.kind {
            if a == point {
                here.insert(b);
            } else if b == point {
                here.insert(a);
            }
        }
    }
    let mut profile = Vec::new();
    let mut guides = Vec::new();
    // The ties of corners rounded or cut before (`tie_side`) are no
    // sides of a corner.
    let mut ties = Vec::new();
    for entity in &s.entities {
        let Some((start, end)) = entity.geometry.ends() else {
            continue;
        };
        let ends: Vec<EntityId> = [start, end]
            .into_iter()
            .filter(|p| here.contains(p))
            .collect();
        if ends.is_empty() {
            continue;
        }
        if is_tie(s, entity.id) {
            ties.push(entity.id);
        } else if entity.construction {
            guides.push((entity.id, ends));
        } else {
            profile.push((entity.id, ends));
        }
    }
    // Where no line of the profile ends and a tie does, the point is the
    // corner point of a corner made before, whatever else ends there.
    if profile.is_empty() && !ties.is_empty() {
        return invalid(format!(
            "the corner at {point} is rounded or cut already ({} hold{} it on its lines): delete that arc or cut to make the corner anew",
            list(&ties),
            if ties.len() == 1 { "s" } else { "" }
        ));
    }
    let chosen = if profile.is_empty() { guides } else { profile };
    let [(a, ends_a), (b, ends_b)] = chosen.as_slice() else {
        let named: Vec<String> = chosen
            .iter()
            .take(10)
            .map(|(id, _)| id.to_string())
            .collect();
        return invalid(match chosen.len() {
            0 => format!("no line ends at {point}: a corner is the point where two lines end"),
            1 => format!(
                "only {} ends at {point}: a corner is the point where two lines end",
                named.join(", ")
            ),
            n => format!(
                "{n} curves end at {point} ({}{}): give the corner as the two lines that meet there, [\"e5\", \"e6\"]",
                named.join(", "),
                if n > named.len() { ", …" } else { "" }
            ),
        });
    };
    let side = |line: EntityId, ends: &[EntityId]| -> Result<Side, SketchError> {
        line_ends(s, line)?;
        match ends {
            [at] => Ok(Side { line, at: *at }),
            _ => invalid(format!(
                "both ends of {line} are at {point}: it has no length"
            )),
        }
    };
    let (first, second) = ordered(s, side(*a, ends_a)?, side(*b, ends_b)?);
    Ok(Corner {
        point,
        first,
        second,
        construction: s.entity(first.line)?.construction,
    })
}

/// The corner where two given lines meet, at one end of each.
fn corner_of(s: &Sketch, a: EntityId, b: EntityId) -> Result<Corner, SketchError> {
    if a == b {
        return invalid(format!("a corner is two different lines, got {a} twice"));
    }
    let (a0, a1) = line_ends(s, a)?;
    let (b0, b1) = line_ends(s, b)?;
    if let Some(tie) = [a, b].into_iter().find(|line| is_tie(s, *line)) {
        return invalid(format!(
            "{tie} holds the point of a corner rounded or cut before on its line: it is no side of a corner"
        ));
    }
    let mut shared = Vec::new();
    for p in [a0, a1] {
        for q in [b0, b1] {
            if meet(s, p, q) {
                shared.push((p, q));
            }
        }
    }
    let [(pa, pb)] = shared.as_slice() else {
        return invalid(if shared.is_empty() {
            format!(
                "{a} and {b} share no end: a corner is where two lines meet, at one point or at ends made coincident"
            )
        } else {
            format!("{a} and {b} meet at both ends: there is no one corner between them")
        });
    };
    let (ca, cb) = (s.entity(a)?.construction, s.entity(b)?.construction);
    if ca != cb {
        let (guide, line) = if ca { (a, b) } else { (b, a) };
        return invalid(format!(
            "{guide} is a construction line and {line} is not: a corner is two lines of the profile, or two construction lines"
        ));
    }
    Ok(Corner {
        point: *pa,
        first: Side { line: a, at: *pa },
        second: Side { line: b, at: *pb },
        construction: ca,
    })
}

/// Refuses a corner whose lines something else follows: a pattern repeats
/// the points of its seed, and a text along a line is placed from its
/// start.
fn check_free(s: &Sketch, corner: &Corner) -> Result<(), SketchError> {
    for line in [corner.first.line, corner.second.line] {
        if let Some(pattern) = s.patterns.iter().find(|p| p.seed.contains(&line)) {
            return invalid(format!(
                "{line} is in the seed of pattern {}: a corner of a pattern's seed is not rounded or cut yet (the pattern repeats the seed's points); do it before making the pattern",
                pattern.id
            ));
        }
        let follows = |e: &&craft3d_doc::Entity| {
            matches!(&e.geometry, Geometry::Text(text)
                if text.path.as_ref().is_some_and(|path| path.curve == line))
        };
        if let Some(text) = s.entities.iter().find(follows) {
            return invalid(format!(
                "text {} follows {line}: cutting the line back would move the text along it",
                text.id
            ));
        }
    }
    Ok(())
}

/// Where a point is stored.
fn place_of(s: &Sketch, id: EntityId) -> Result<Xy, SketchError> {
    match &s.entity(id)?.geometry {
        Geometry::Point { x, y } => Ok((*x, *y)),
        Geometry::Image { .. } => invalid(format!(
            "{id} is an image point of a pattern: a line that ends at one is not cut back yet"
        )),
        other => invalid(format!(
            "{id} is {}, not a point",
            a_kind(other.type_name())
        )),
    }
}

/// A corner's place and the ways along its lines.
struct Shape {
    at: Xy,
    /// Unit directions from the corner along the first line and along the
    /// second.
    u1: Xy,
    u2: Xy,
    /// The lines' lengths now.
    len1: f64,
    len2: f64,
    /// Cosine and sine of the angle between the lines (the sine positive).
    cos: f64,
    sin: f64,
}

fn shape(s: &Sketch, corner: &Corner, tolerance: f64, angular: f64) -> Result<Shape, SketchError> {
    let at = place_of(s, corner.first.at)?;
    let way = |side: Side| -> Result<(Xy, f64), SketchError> {
        let from = place_of(s, side.at)?;
        let to = place_of(s, far_end(s, side)?)?;
        let (dx, dy) = (to.0 - from.0, to.1 - from.1);
        let len = dx.phypot(dy);
        if !(len.is_finite() && len > tolerance) {
            return invalid(format!(
                "{} has no length (not more than the document's tolerance, {tolerance})",
                side.line
            ));
        }
        Ok(((dx / len, dy / len), len))
    };
    let (u1, len1) = way(corner.first)?;
    let (u2, len2) = way(corner.second)?;
    let cos = u1.0 * u2.0 + u1.1 * u2.1;
    let sin = (u1.0 * u2.1 - u1.1 * u2.0).abs();
    if !(sin.is_finite() && sin > angular) {
        let (a, b, p) = (corner.first.line, corner.second.line, corner.point);
        return invalid(if cos > 0.0 {
            format!("{a} and {b} meet at {p} at no angle: they run back along each other")
        } else {
            format!(
                "{a} and {b} go on in one straight line at {p}: there is no corner to round or cut"
            )
        });
    }
    Ok(Shape {
        at,
        u1,
        u2,
        len1,
        len2,
        cos,
        sin,
    })
}

/// What a corner cuts from its lines: the length along each, and that
/// length for a unit of the command's one size (none for a chamfer by two
/// distances).
struct Take {
    d1: f64,
    d2: f64,
    per1: Option<f64>,
    per2: Option<f64>,
}

struct Plan {
    corner: Corner,
    shape: Shape,
    take: Take,
}

/// The corners found, each with its shape and what it cuts; a corner
/// given twice, or a line end in two corners, is refused.
fn plan(
    s: &Sketch,
    args: &[CornerArg],
    tolerance: f64,
    angular: f64,
    take: impl Fn(&Corner, &Shape) -> Result<Take, SketchError>,
) -> Result<Vec<Plan>, SketchError> {
    let mut plans: Vec<Plan> = Vec::with_capacity(args.len());
    let mut taken: Vec<(Side, EntityId)> = Vec::new();
    for arg in args {
        let corner = match *arg {
            CornerArg::Point(point) => corner_at(s, point)?,
            CornerArg::Lines(a, b) => corner_of(s, a, b)?,
        };
        for side in [corner.first, corner.second] {
            if let Some((_, other)) = taken.iter().find(|(seen, _)| *seen == side) {
                return invalid(if *other == corner.point {
                    format!("the corner at {other} is given twice")
                } else {
                    format!(
                        "the end {} of {} is in two corners, at {other} and at {}",
                        side.at, side.line, corner.point
                    )
                });
            }
        }
        taken.push((corner.first, corner.point));
        taken.push((corner.second, corner.point));
        check_free(s, &corner)?;
        let found = shape(s, &corner, tolerance, angular)?;
        let cut = take(&corner, &found)?;
        plans.push(Plan {
            corner,
            shape: found,
            take: cut,
        });
    }
    Ok(plans)
}

/// Refuses cuts the lines are too short for: what the corners of this
/// call cut from a line, together, must leave more of it than the
/// document's tolerance. `what` is the size as the message says it ("a
/// radius of 12"), `name` the size the largest that fits is said of.
fn fits(plans: &[Plan], tolerance: f64, what: &str, name: &str) -> Result<(), SketchError> {
    type Cuts = Vec<(EntityId, f64, Option<f64>)>;
    let mut lines: BTreeMap<EntityId, (f64, Cuts)> = BTreeMap::new();
    for plan in plans {
        let (corner, shape, take) = (&plan.corner, &plan.shape, &plan.take);
        for (side, len, d, per) in [
            (corner.first, shape.len1, take.d1, take.per1),
            (corner.second, shape.len2, take.d2, take.per2),
        ] {
            lines
                .entry(side.line)
                .or_insert((len, Vec::new()))
                .1
                .push((corner.point, d, per));
        }
    }
    let largest = lines
        .values()
        .map(|(len, cuts)| {
            cuts.iter()
                .map(|c| c.2)
                .sum::<Option<f64>>()
                .map(|per| len / per)
        })
        .collect::<Option<Vec<f64>>>()
        .and_then(|each| each.into_iter().reduce(f64::min))
        .filter(|max| max.is_finite());
    for (line, (len, cuts)) in &lines {
        let total: f64 = cuts.iter().map(|c| c.1).sum();
        if total.is_finite() && total < len - tolerance {
            continue;
        }
        let at: Vec<String> = cuts.iter().map(|c| c.0.to_string()).collect();
        let each: Vec<String> = cuts.iter().map(|c| c.1.to_string()).collect();
        return invalid(format!(
            "{what} does not fit: {line} is {len} long, and the corner{} at {} would cut {} of it{}",
            if cuts.len() == 1 { "" } else { "s" },
            at.join(" and "),
            each.join(" and "),
            match largest {
                Some(max) => format!("; the largest {name} that fits is less than {max}"),
                None => String::new(),
            }
        ));
    }
    Ok(())
}

/// Refuses cuts too small to be drawn. A corner's ties are lines from
/// its cuts to the corner point, held by angles, and a line no longer
/// than the document's tolerance has no direction for the solve: such a
/// corner was made and left the sketch failed on its own ties (a corner
/// of 150 degrees rounded by two tolerances begins 0.54 of a tolerance
/// from its point; the review's round two). So what a corner cuts from
/// each line, the cut from one line to the other and, where the cut's
/// side is carried by the foot of its middle (`foot`), the middle's
/// height above the first line must each be more than the tolerance.
/// `what` and `name` as for `fits`; the smallest size that works is said
/// where the command has one size.
fn reaches(
    plans: &[Plan],
    tolerance: f64,
    what: &str,
    name: &str,
    foot: bool,
) -> Result<(), SketchError> {
    for plan in plans {
        let (shape, take) = (&plan.shape, &plan.take);
        let across = |d1: f64, d2: f64| {
            (d1 * d1 + d2 * d2 - 2.0 * d1 * d2 * shape.cos)
                .max(0.0)
                .sqrt()
        };
        let both = take.per1.zip(take.per2);
        let mut pieces = vec![
            (
                format!("what it cuts from {}", plan.corner.first.line),
                take.d1,
                take.per1,
            ),
            (
                format!("what it cuts from {}", plan.corner.second.line),
                take.d2,
                take.per2,
            ),
            (
                "its cut from one line to the other".to_string(),
                across(take.d1, take.d2),
                both.map(|(a, b)| across(a, b)),
            ),
        ];
        if foot {
            pieces.push((
                format!("the middle of its cut above {}", plan.corner.first.line),
                take.d2 * shape.sin / 2.0,
                take.per2.map(|per| per * shape.sin / 2.0),
            ));
        }
        let Some((piece, length, _)) = pieces
            .iter()
            .find(|(_, length, _)| !(length.is_finite() && *length > tolerance))
        else {
            continue;
        };
        let smallest = pieces
            .iter()
            .map(|(_, _, per)| per.map(|per| tolerance / per))
            .collect::<Option<Vec<f64>>>()
            .and_then(|each| each.into_iter().reduce(f64::max))
            .filter(|min| min.is_finite());
        return invalid(format!(
            "{what} is too small for the corner at {}: {piece} would be {length} long, not more than the document's tolerance ({tolerance}), and the corner could not be held{}",
            plan.corner.point,
            match smallest {
                Some(min) => format!("; the smallest {name} that works there is more than {min}"),
                None => String::new(),
            }
        ));
    }
    Ok(())
}

/// What `keep_ways` asks of the document: the names of its variables and
/// tables (an expression written with one can change by a value), its
/// tolerance, and its variables as an expression table.
struct Ways {
    names: Vec<String>,
    tolerance: f64,
    table: Option<craft3d_expr::VariableTable>,
    /// The names written inside square brackets in the document's
    /// variables and in the sketch's dimensions: what picks a row of a
    /// table (`dims[i].w`, `sizes[size].w`).
    picks: Vec<String>,
    /// The variables at two other settings (`other_settings`), worked out
    /// when first asked for and not before: a corner none of whose lines
    /// is level now with its ends written apart never asks.
    others: std::cell::OnceCell<Vec<craft3d_expr::Evaluation>>,
}

/// The names written inside square brackets in `source`, added to `out`.
fn names_in_brackets(source: &str, out: &mut Vec<String>) {
    let mut depth = 0_usize;
    let mut from = 0_usize;
    for (at, c) in source.char_indices() {
        if c == '[' {
            if depth == 0 {
                from = at.saturating_add(1);
            }
            depth = depth.saturating_add(1);
        } else if c == ']' {
            depth = depth.saturating_sub(1);
            if depth == 0
                && let Some(inside) = source.get(from..at)
            {
                out.extend(
                    craft3d_expr::names_in(inside)
                        .into_iter()
                        .map(str::to_string),
                );
            }
        }
    }
}

fn ways(session: &Session, sketch: FeatureId, tolerance: f64) -> Result<Ways, CommandError> {
    let doc = session.document()?.history.current();
    let mut picks = Vec::new();
    for variable in &doc.variables {
        names_in_brackets(variable.expr.source(), &mut picks);
    }
    if let Ok(sketch) = doc.sketch(sketch) {
        for value in sketch.constraints.iter().filter_map(|c| c.kind.value()) {
            names_in_brackets(value.source(), &mut picks);
        }
    }
    Ok(Ways {
        picks,
        names: doc
            .variables
            .iter()
            .map(|v| v.name.clone())
            .chain(doc.tables.iter().map(|t| t.name.clone()))
            .collect(),
        tolerance,
        // A copy: nothing of the document is touched by what follows.
        table: doc.variable_table().ok(),
        others: std::cell::OnceCell::new(),
    })
}

/// The two other settings, each by a base factor and a multiplier that
/// spreads the variables: the `n`th variable of the document (from 1, in
/// the document's order) has `u = frac(n * spread)`, between 0 and 1, and
/// `d = base - 1 + 0.03 * u`: 0.02 to 0.05 at the first setting, 0.07 to
/// 0.10 at the second. Fixed numbers: the same document gives the same
/// settings on every machine and at every run.
const SETTINGS: [(f64, f64); 2] = [(1.02, 0.618_033_988_75), (1.07, 0.754_877_666_25)];

/// The document's variables at two other settings. Every variable written
/// without another variable or a table (a number, with or without a unit)
/// is moved, each by an amount of its own so that two that are equal now
/// part, and the others follow by their formulas. Not a number that picks
/// a row of a table (a name written inside square brackets somewhere:
/// `dims[i].w`, a Jig's choice `sizes[size].w`): a row and a fiftieth is
/// no row, and every size taken from the table would have no value. A
/// length or a number by
/// the factor `1 + d` (2 to 5 % more, then 7 to 10 % more; its sign kept,
/// so that a formula of ordinary dimensions stays where it has a value),
/// a length of 0 to `d` mm, an angle by `30 d` degrees more (0.6 to 1.5,
/// then 2.1 to 3). `SETTINGS` says what `d` is.
fn other_settings(ways: &Ways) -> Vec<craft3d_expr::Evaluation> {
    use craft3d_expr::Dimension;
    let Some(table) = &ways.table else {
        return Vec::new();
    };
    let now = table.evaluate();
    SETTINGS
        .iter()
        .map(|&(base, spread)| {
            let mut other = table.clone();
            for (nth, variable) in table.variables().iter().enumerate() {
                let source = variable.source();
                let follows = craft3d_expr::names_in(source)
                    .iter()
                    .any(|name| ways.names.iter().any(|known| known == name));
                let Ok(value) = now.evaluate(variable.name()) else {
                    continue;
                };
                if follows || ways.picks.iter().any(|pick| pick == variable.name()) {
                    continue;
                }
                let d = base - 1.0 + 0.03 * ((nth as f64 + 1.0) * spread).fract();
                let moved = if value.dimension == Dimension::ANGLE {
                    format!("({source}) + {} deg", 30.0 * d)
                } else if value.dimension == Dimension::LENGTH && value.value == 0.0 {
                    format!("({source}) + {d} mm")
                } else {
                    format!("({source}) * {}", 1.0 + d)
                };
                // A variable that takes no such value stays as it is.
                let _ = other.set(variable.name(), &moved);
            }
            other.evaluate()
        })
        .collect()
}

/// Whether two held coordinates are one value whatever the variables are:
/// written alike, or equal at two other settings of the document's
/// variables (`other_settings`). `"w"` and `"w + 0 mm"` are; the ends of a
/// side of a shape that turns by a variable and is drawn square to the
/// axes are not (they are one value at the angle it is drawn at, and the
/// side turns with the angle: a guard on it refused every other angle,
/// the review's round two rerun on values compared at the command alone).
/// Three settings can agree where a fourth would not (`min(h, 8 mm)`
/// beside `h` while h is below 8): such a line gets a guard though a
/// value can tilt it, and a value that does meets the guard's words and
/// its way out. An expression with no value at a setting (a row picked
/// by a formula of a moved number, a square root whose argument has
/// passed below 0) is not refuted there: the two are equal now, and they
/// count as one value. That errs toward the guard too, the side with a
/// way out; the other side stored a level rectangle half round with no
/// way back (the review's round three: sizes from a table row by an
/// index, both below 0 in one row).
fn same_for_any_value(a: &Expr, b: &Expr, ways: &Ways) -> bool {
    if a.source().trim() == b.source().trim() {
        return true;
    }
    let others = ways.others.get_or_init(|| other_settings(ways));
    others.iter().all(
        |values| match (values.evaluate(a.source()), values.evaluate(b.source())) {
            (Ok(p), Ok(q)) => {
                (p.value - q.value).abs() <= 1e-9 * p.value.abs().max(q.value.abs()).max(1.0)
            }
            _ => true,
        },
    )
}

// ---------------------------------------------------------------- making

/// What a command made, for its answer.
#[derive(Default)]
struct Made {
    /// The arc or the cut of each corner.
    curves: Vec<EntityId>,
    centers: Vec<EntityId>,
    points: Vec<[EntityId; 2]>,
    sides: Vec<[EntityId; 2]>,
    corners: Vec<EntityId>,
    constraints: Vec<ConstraintId>,
    rewired: Vec<Rewired>,
    construction: Vec<EntityId>,
}

/// A constraint moved from a line onto its ends: what it was on before
/// the command and what it is on after it (a line rounded at both ends in
/// one call moves its constraints once, onto the same ends).
struct Rewired {
    id: ConstraintId,
    was: Vec<EntityId>,
    now: Vec<EntityId>,
    type_name: &'static str,
}

/// The construction line between a line's two ends as they were, made
/// once per line: it carries what measured the line by its ends.
fn sharp_line(
    s: &mut Sketch,
    copy: &mut Option<EntityId>,
    ends: (EntityId, EntityId),
    made: &mut Made,
) -> Result<EntityId, SketchError> {
    if let Some(line) = *copy {
        return Ok(line);
    }
    let line = s.add_line(ends.0, ends.1, true)?;
    made.construction.push(line);
    *copy = Some(line);
    Ok(line)
}

/// Cuts the line of `side` back from the corner to the point `to`. First
/// the constraints whose meaning is the line's own two ends are rewired
/// to those ends as they are now: its length to the distance between
/// them, an equal length and a midpoint to a construction line between
/// them. Every other constraint on a line is about the whole line or its
/// direction (horizontal, parallel, an angle, a point on it, a distance
/// from it, symmetric about it, tangent to it), which the cut leaves as
/// it was.
fn cut_back(s: &mut Sketch, side: Side, to: EntityId, made: &mut Made) -> Result<(), SketchError> {
    let line = side.line;
    let (start, end) = line_ends(s, line)?;
    let mut copy = None;
    for index in 0..s.constraints.len() {
        let Some(constraint) = s.constraints.get(index) else {
            continue;
        };
        let (id, kind) = (constraint.id, constraint.kind.clone());
        let was = kind.entities();
        let rewired = match kind {
            ConstraintKind::Distance {
                a,
                b: None,
                direction,
                value,
            } if a == line => ConstraintKind::Distance {
                a: start,
                b: Some(end),
                direction,
                value,
            },
            ConstraintKind::Equal { a, b } if a == line || b == line => {
                let sharp = sharp_line(s, &mut copy, (start, end), made)?;
                let swap = |e: EntityId| if e == line { sharp } else { e };
                ConstraintKind::Equal {
                    a: swap(a),
                    b: swap(b),
                }
            }
            ConstraintKind::Midpoint { point, line: on } if on == line => {
                ConstraintKind::Midpoint {
                    point,
                    line: sharp_line(s, &mut copy, (start, end), made)?,
                }
            }
            _ => continue,
        };
        s.check_constraint(&rewired)?;
        let now = rewired.entities();
        match made.rewired.iter_mut().find(|r| r.id == id) {
            Some(before) => before.now = now,
            None => made.rewired.push(Rewired {
                id,
                was,
                now,
                type_name: rewired.type_name(),
            }),
        }
        if let Some(slot) = s.constraints.get_mut(index) {
            slot.kind = rewired;
        }
    }
    let geometry = if end == side.at {
        Geometry::Line { start, end: to }
    } else {
        Geometry::Line { start: to, end }
    };
    s.entity_mut(line)?.geometry = geometry;
    Ok(())
}

/// The value of the angle that ties a cut's end to its corner point.
const SAME_WAY: &str = "0 deg";

fn angled(a: EntityId, b: EntityId, value: &str) -> ConstraintKind {
    ConstraintKind::Angle {
        a,
        b,
        value: Expr::new(value),
    }
}

/// A quarter turn from a line running along `way` to the side `to` lies
/// on: counter-clockwise or clockwise, as the corner is drawn.
fn quarter(way: Xy, to: Xy) -> &'static str {
    if way.0 * to.1 - way.1 * to.0 < 0.0 {
        "-90 deg"
    } else {
        "90 deg"
    }
}

/// Whether the line of `side`, cut back, runs toward its corner (it ends
/// at the cut) or away from it (it starts there).
fn runs_toward(s: &Sketch, side: Side, cut: EntityId) -> Result<bool, SketchError> {
    let (_, end) = line_ends(s, side.line)?;
    Ok(end == cut)
}

/// Ties the corner point to the line of `side`, now cut back to `cut`: a
/// construction line between the cut and the corner point, drawn the way
/// the line runs and held at no angle from it. The far end, the cut and
/// the corner point then lie in this order on one ray: a cut that would
/// pass the corner point or the line's far end (a size too large for the
/// line, or below 0) turns one of the two round, which no solution of the
/// angle allows, so the sketch fails rather than fold over. A `pointOn`
/// would hold the corner point on the line and leave the cut free on
/// either side of it (the review of 2026-12-09, R1-1 to R1-3).
///
/// The two ties of a corner are all that ties its pieces (its cuts, an
/// arc's centre, a cut's foot) to the lines; every other constraint of
/// the corner is among those pieces and the corner point, held from a
/// tie where it could be held from the tie's line. When the lines jump
/// (a rectangle whose two sizes go below 0 at once is turned half round
/// in one step) the pieces then still agree with each other, and the
/// solve has to turn them as one, about the corner point, where held
/// from the lines each piece would start half a turn off on its own.
fn tie_side(
    s: &mut Sketch,
    side: Side,
    cut: EntityId,
    made: &mut Made,
) -> Result<EntityId, SketchError> {
    let tie = if runs_toward(s, side, cut)? {
        s.add_line(cut, side.at, true)?
    } else {
        s.add_line(side.at, cut, true)?
    };
    made.construction.push(tie);
    made.constraints
        .push(s.add_constraint(angled(side.line, tie, SAME_WAY))?);
    Ok(tie)
}

/// What the hold of a levelled line's way is there for (`keep_ways`).
const KEPT_WAY: &str = "kept to hold the way this level line was drawn: leave it in unless you want the line to tilt or turn";
/// What a mirror's hold of a shared point on its line is there for.
const KEPT_ON_MIRROR: &str = "kept to hold the mirror's shared point on its line: leave it in";

/// What a constraint is there for, when it is one that a corner or a
/// mirror adds though the sketch's other constraints imply it, so that
/// the solver lists it as redundant: the way of a corner's levelled line
/// (an angle from the sketch's x axis line, `keep_ways`), a mirror's
/// shared point on its line. An
/// answer says this of each such constraint it lists as redundant
/// (`kept`), so that nobody takes them for leftovers and deletes them:
/// each is what fails the sketch where its corner or mirror would
/// otherwise go wrong with the sketch ok. Found by what the constraint
/// ties, since a sketch keeps no record of which command made what.
pub(crate) fn kept_note(s: &Sketch, kind: &ConstraintKind) -> Option<&'static str> {
    match *kind {
        // Known as regeneration knows it, which names it where it fails
        // the sketch; also when the line's own `horizontal` is gone and
        // the guard alone holds it.
        ConstraintKind::Angle { .. } => craft3d_regen::way_guard(s, kind).map(|_| KEPT_WAY),
        ConstraintKind::PointOn { point, curve } => {
            let mut mirrors = false;
            for c in &s.constraints {
                if let ConstraintKind::Symmetric { a, b, about } = c.kind
                    && about == curve
                {
                    if a == point || b == point {
                        return None;
                    }
                    mirrors = true;
                }
            }
            mirrors.then_some(KEPT_ON_MIRROR)
        }
        _ => None,
    }
}

/// Whether an angle is written as plain zero ("0 deg", also after its
/// unit was rewritten: "0", "0 rad").
fn is_no_angle(value: &Expr) -> bool {
    let number = value
        .source()
        .trim()
        .trim_end_matches(|c: char| c.is_alphabetic() || c == '°' || c.is_whitespace());
    number.parse::<f64>().is_ok_and(|v| v == 0.0)
}

/// Whether `line` is the tie of a corner already rounded or cut: a
/// construction line held at no angle from a line it shares an end with
/// (`tie_side`).
fn is_tie(s: &Sketch, line: EntityId) -> bool {
    let Ok(entity) = s.entity(line) else {
        return false;
    };
    let Geometry::Line { start, end } = entity.geometry else {
        return false;
    };
    entity.construction
        && s.constraints.iter().any(|c| match &c.kind {
            ConstraintKind::Angle { a, b, value } if *b == line && is_no_angle(value) => {
                matches!(s.entity(*a).map(|e| &e.geometry),
                    Ok(Geometry::Line { start: p, end: q })
                        if [*p, *q].iter().any(|x| *x == start || *x == end))
            }
            _ => false,
        })
}

/// The point a line was drawn to at its end `end`: the corner point, when
/// the line is cut back there (its tie runs between the two), else the
/// end itself.
fn drawn_end(s: &Sketch, line: EntityId, end: EntityId) -> EntityId {
    s.constraints
        .iter()
        .find_map(|c| match &c.kind {
            ConstraintKind::Angle { a, b, value } if *a == line && is_no_angle(value) => {
                match s.entity(*b).map(|e| (e.construction, &e.geometry)) {
                    Ok((true, Geometry::Line { start, end: other })) if *start == end => {
                        Some(*other)
                    }
                    Ok((true, Geometry::Line { start, end: other })) if *other == end => {
                        Some(*start)
                    }
                    _ => None,
                }
            }
            _ => None,
        })
        .unwrap_or(end)
}

/// Whether an expression is written with a variable or a table of the
/// document (a unit or a function is a name too, and no value that
/// changes).
fn names_a_value(expr: &Expr, names: &[String]) -> bool {
    craft3d_expr::names_in(expr.source())
        .iter()
        .any(|name| names.iter().any(|known| known == name))
}

/// Whether `line` lies along one axis of the sketch and a value can flip
/// it: held level or upright by a constraint of its own, or drawn between
/// two points whose y (or whose x) are both held and are one value, now
/// and whatever the variables are (a rectangle drawn as a polyline from
/// `w` and `h`: its bottom runs from `["0 mm", "0 mm"]` to `["w", "0"]`;
/// the values are compared, not how they are written, the review's round
/// two: `"w"` and `"w + 0 mm"` are one upright line;
/// `same_for_any_value`). Such a line cannot turn by a value, it can only
/// flip. Not a line whose two points are held, all
/// four coordinates, at numbers a person wrote (no variable or table in
/// any of them): only an edit of those numbers moves it, and an edit that
/// tilts it is a person tilting it, which a guard would refuse.
fn levelled(s: &Sketch, line: EntityId, ways: &Ways) -> bool {
    let names = &ways.names;
    let Ok((start, end)) = line_ends(s, line) else {
        return false;
    };
    let (from, to) = (drawn_end(s, line, start), drawn_end(s, line, end));
    if from == to {
        return false;
    }
    let held = |point: EntityId, x: bool| {
        s.constraints.iter().find_map(|c| match &c.kind {
            ConstraintKind::X { point: p, value } if x && *p == point => Some(value),
            ConstraintKind::Y { point: p, value } if !x && *p == point => Some(value),
            _ => None,
        })
    };
    let coordinates = [
        held(from, true),
        held(from, false),
        held(to, true),
        held(to, false),
    ];
    if coordinates
        .iter()
        .all(|at| at.is_some_and(|expr| !names_a_value(expr, names)))
    {
        return false;
    }
    if s.constraints.iter().any(|c| {
        matches!(c.kind,
            ConstraintKind::Horizontal { a, b: None } | ConstraintKind::Vertical { a, b: None }
            if a == line)
    }) {
        return true;
    }
    let (Ok(a), Ok(b)) = (place_of(s, from), place_of(s, to)) else {
        return false;
    };
    [(true, a.0, b.0), (false, a.1, b.1)]
        .into_iter()
        .any(|(x, p, q)| {
            let (Some(one), Some(other)) = (held(from, x), held(to, x)) else {
                return false;
            };
            (p - q).abs() <= ways.tolerance && same_for_any_value(one, other, ways)
        })
}

/// A level line keeps its way. A line that can only lie along an axis
/// (`levelled`) cannot turn; it can only flip, when the sizes that place
/// its ends pass each other (a rectangle by two corners, or one drawn as a
/// polyline from its sizes, whose width goes below 0). One
/// line flipped turns its corner inside out, which the corner's ties
/// refuse; both flipped turn the drawing half round with the corner the
/// right way round, a state the ties allow and the solve reached from
/// some values and not from others: a corner once stored there did not
/// come back when the sizes did (measured: of 177 states stored by two
/// steps of both sizes, 33 half round, none of which returned to the
/// sizes drawn; the review of 2026-12-09, the decision of 2026-10-17). So
/// for each corner with a levelled line, one of them is held at the angle
/// it is drawn at (0, 90, 180 or -90 deg) from the sketch's x axis line,
/// a construction line held at plain numbers (the one `sketch.mirror`
/// makes, taken when the sketch has one). That angle is signed: the
/// flipped line has no solution, the sketch fails and nothing is stored.
/// While the line's own `horizontal` or `vertical`, or the coordinates
/// that level it, are there the solver lists this hold as redundant,
/// which is meant; with those deleted it keeps the line's direction. A corner one of whose levelled
/// lines is held so already (by a corner at its other end) gets none.
fn keep_ways(
    s: &mut Sketch,
    plans: &[Plan],
    made: &mut Made,
    ways: &Ways,
) -> Result<(), SketchError> {
    const X: Xy = (1.0, 0.0);
    let kept = |s: &Sketch, line: EntityId| {
        s.constraints.iter().any(|c| match c.kind {
            ConstraintKind::Angle { a, b, .. } => {
                b == line && axis_line(s, X, 0.0).is_some_and(|(axis, _, _)| axis == a)
            }
            _ => false,
        })
    };
    for plan in plans {
        let lines = [plan.corner.first.line, plan.corner.second.line];
        let level: Vec<EntityId> = lines
            .into_iter()
            .filter(|l| levelled(s, *l, ways))
            .collect();
        let Some(&line) = level.first() else {
            continue;
        };
        if level.iter().any(|l| kept(s, *l)) {
            continue;
        }
        let (start, end) = line_ends(s, line)?;
        let (Ok(from), Ok(to)) = (place_of(s, start), place_of(s, end)) else {
            continue;
        };
        let (axis, forward) = match axis_line(s, X, 0.0) {
            // An axis line found may run either way along the axis.
            Some((axis, a, b)) => match (place_of(s, a), place_of(s, b)) {
                (Ok(a), Ok(b)) => (axis, b.0 >= a.0),
                _ => continue,
            },
            None => {
                let axis = new_axis(s, X, plan.shape.len1, &mut made.constraints)?;
                made.construction.push(axis);
                (axis, true)
            }
        };
        // The quarter turn the line is drawn at, counted from the axis
        // line as it runs.
        let (dx, dy) = (to.0 - from.0, to.1 - from.1);
        let (dx, dy) = if forward { (dx, dy) } else { (-dx, -dy) };
        let value = if dx.abs() >= dy.abs() {
            if dx >= 0.0 { "0 deg" } else { "180 deg" }
        } else if dy >= 0.0 {
            "90 deg"
        } else {
            "-90 deg"
        };
        made.constraints
            .push(s.add_constraint(angled(axis, line, value))?);
    }
    Ok(())
}

fn along(at: Xy, u: Xy, d: f64) -> Xy {
    (at.0 + u.0 * d, at.1 + u.1 * d)
}

fn record(made: &mut Made, corner: &Corner, curve: EntityId, ends: [EntityId; 2]) {
    made.curves.push(curve);
    made.points.push(ends);
    made.sides.push([corner.first.line, corner.second.line]);
    made.corners.push(corner.point);
}

fn round_corners(
    s: &mut Sketch,
    plans: &[Plan],
    radius: &Given,
    held: bool,
    ways: &Ways,
) -> Result<Made, SketchError> {
    let mut made = Made::default();
    let r = radius.value;
    for plan in plans {
        let (corner, shape) = (&plan.corner, &plan.shape);
        let d = plan.take.d1;
        let (a1, a2) = (along(shape.at, shape.u1, d), along(shape.at, shape.u2, d));
        // The centre on the bisector, as far from the corner as the
        // hypotenuse of the cut and the radius.
        let (bx, by) = (shape.u1.0 + shape.u2.0, shape.u1.1 + shape.u2.1);
        let half = bx.phypot(by);
        let reach = d.phypot(r);
        if !(half.is_finite() && half > 0.0 && reach.is_finite()) {
            return invalid(format!(
                "the corner at {} has no side to round toward",
                corner.point
            ));
        }
        let c = (
            shape.at.0 + bx / half * reach,
            shape.at.1 + by / half * reach,
        );
        let t1 = new_point(s, a1)?;
        let t2 = new_point(s, a2)?;
        let center = new_point(s, c)?;
        // Counter-clockwise from start to end, the short way round.
        let turn = (a1.0 - c.0) * (a2.1 - c.1) - (a1.1 - c.1) * (a2.0 - c.0);
        let arc = if turn > 0.0 {
            s.add_arc(center, t1, t2, corner.construction)?
        } else {
            s.add_arc(center, t2, t1, corner.construction)?
        };
        cut_back(s, corner.first, t1, &mut made)?;
        cut_back(s, corner.second, t2, &mut made)?;
        let tie1 = tie_side(s, corner.first, t1, &mut made)?;
        let tie2 = tie_side(s, corner.second, t2, &mut made)?;
        // The first line a quarter turn from the radius at its cut, toward
        // the side the centre is on as the corner is drawn (a tangency
        // says the radius is square to the line and leaves the centre on
        // either side of it), and the two ties equally long: the centre
        // is then on the bisector of the corner, since the arc's own
        // equation keeps it as far from one cut as from the other, and the
        // arc touches the second line as it does the first. One row
        // carries the side, held from the first tie, which runs as its
        // line does: the corner's pieces are tied among themselves, and
        // to the rest of the sketch by the two ties alone (see
        // `tie_side`). Measured on a rectangle tilted 30 degrees and
        // written by its coordinates, whose lines jump half round when
        // both its sizes go below 0 (states stored by two steps of its
        // sizes, and returns to the sizes drawn from them): this form
        // 368 of 368; a radius line at each end, each a quarter turn from
        // its own tie, 310 of 359; the chord a quarter turn from the
        // bisector in place of the radius line 259 of 292, in place of the
        // equal ties 320 of 363.
        let way = if runs_toward(s, corner.first, t1)? {
            (-shape.u1.0, -shape.u1.1)
        } else {
            shape.u1
        };
        let spoke = s.add_line(t1, center, true)?;
        made.construction.push(spoke);
        let value = quarter(way, (c.0 - a1.0, c.1 - a1.1));
        made.constraints
            .push(s.add_constraint(angled(tie1, spoke, value))?);
        made.constraints
            .push(s.add_constraint(ConstraintKind::Equal { a: tie1, b: tie2 })?);
        // Those ties let the two cuts fall on one place where the corner's
        // two lines lie on each other (its angle at 0): a collapsed arc,
        // its start on its end. No row shuts that out: every row tried
        // against it steered the solve off the returns above (the chord a
        // quarter turn from the bisector 259 of 292, in place of the
        // equal ties 328 of 345; the cuts symmetric about the bisector
        // 198 of 256; a stub square to the chord on a point of its own
        // 245 of 343; a second radius line a quarter turn from the second
        // tie, added last so as to be implied by the rest, 226 of 313:
        // off the solution it is no dependent row). It is refused as a
        // state instead, where a solve is accepted: `collapsed_corner` in
        // `crates/regen/src/sketch.rs` knows a rounded corner by these
        // ties and fails the sketch when its arc's ends fall on one
        // place.
        record(&mut made, corner, arc, [t1, t2]);
        made.centers.push(center);
    }
    // One radius: the arcs of the call equal, the first held when the
    // radius is an expression.
    let arcs = made.curves.clone();
    if let Some((&first, rest)) = arcs.split_first() {
        for &other in rest {
            made.constraints
                .push(s.add_constraint(ConstraintKind::Equal { a: first, b: other })?);
        }
        if held {
            made.constraints
                .push(s.add_constraint(ConstraintKind::Radius {
                    curve: first,
                    value: radius.held(),
                })?);
        }
    }
    keep_ways(s, plans, &mut made, ways)?;
    Ok(made)
}

/// How far along the second line a chamfer cuts.
enum Second {
    /// As far as along the first.
    Same,
    /// A distance of its own.
    Distance(Given),
    /// Where the cut, leaving the first line at this angle inside the
    /// corner, meets it.
    Angle(Given),
}

struct Chamfer {
    distance: Given,
    second: Second,
    held: bool,
}

/// A held angle as the angle constraint from the first line to the cut
/// takes it: the cut turns from the way to the corner by `+angle` or
/// `-angle`.
fn signed(angle: &Given, negative: bool) -> Expr {
    match (negative, &angle.expr) {
        (false, _) => angle.held(),
        (true, Some(expr)) => Expr::new(format!("-({})", expr.source())),
        (true, None) => Expr::new(number_expr(-angle.written)),
    }
}

fn cut_corners(
    s: &mut Sketch,
    plans: &[Plan],
    chamfer: &Chamfer,
    ways: &Ways,
) -> Result<Made, SketchError> {
    let mut made = Made::default();
    for plan in plans {
        let (corner, shape) = (&plan.corner, &plan.shape);
        let (a1, a2) = (
            along(shape.at, shape.u1, plan.take.d1),
            along(shape.at, shape.u2, plan.take.d2),
        );
        let t1 = new_point(s, a1)?;
        let t2 = new_point(s, a2)?;
        // The cut runs the way the first line does when it runs toward
        // the corner (from it otherwise), so that an angle from the first
        // line to the cut is the angle inside the corner, signed.
        let toward =
            matches!(line_ends(s, corner.first.line), Ok((_, end)) if end == corner.first.at);
        let cut = if toward {
            s.add_line(t1, t2, corner.construction)?
        } else {
            s.add_line(t2, t1, corner.construction)?
        };
        cut_back(s, corner.first, t1, &mut made)?;
        cut_back(s, corner.second, t2, &mut made)?;
        let tie1 = tie_side(s, corner.first, t1, &mut made)?;
        tie_side(s, corner.second, t2, &mut made)?;
        // The side of the first line the cut lies on, as the corner is
        // drawn: by the held angle from that line to the cut, which is
        // signed, or else by the middle of the cut (a point held there)
        // and its foot on the first line, the line from the foot to the
        // middle held a quarter turn from the first line on that side.
        // Without it a corner turned inside out by its variables would
        // be a second shape the same constraints allow, and a sketch once
        // stored there would not find its way back. Both are held from
        // the first line's tie, which lies on that line and runs as it
        // does, so that the corner's own pieces are tied among themselves
        // (see `tie_side`). The middle and not the cut's far end: at a
        // right angle the foot of the far end is the corner point itself,
        // and a corner tied so did not follow its lines half round and
        // back (on a rectangle tilted 30 degrees and written by its
        // coordinates, 364 states stored by two steps of its sizes, 242
        // returns to the sizes drawn; with the middle's foot 576 of 576).
        if !(chamfer.held && matches!(chamfer.second, Second::Angle(_))) {
            let middle = ((a1.0 + a2.0) / 2.0, (a1.1 + a2.1) / 2.0);
            let half = new_point(s, middle)?;
            made.constraints
                .push(s.add_constraint(ConstraintKind::Midpoint {
                    point: half,
                    line: cut,
                })?);
            // Along the first line from the corner point: the middle's
            // own place there.
            let reach = (plan.take.d1 + plan.take.d2 * shape.cos) / 2.0;
            let down = along(shape.at, shape.u1, reach);
            let foot = new_point(s, down)?;
            let square = s.add_line(foot, half, true)?;
            made.construction.push(square);
            made.constraints
                .push(s.add_constraint(ConstraintKind::PointOn {
                    point: foot,
                    curve: tie1,
                })?);
            let way = if runs_toward(s, corner.first, t1)? {
                (-shape.u1.0, -shape.u1.1)
            } else {
                shape.u1
            };
            let value = quarter(way, (middle.0 - down.0, middle.1 - down.1));
            made.constraints
                .push(s.add_constraint(angled(tie1, square, value))?);
        }
        if chamfer.held {
            made.constraints
                .push(s.add_constraint(ConstraintKind::Distance {
                    a: corner.first.at,
                    b: Some(t1),
                    direction: DistanceDirection::Direct,
                    value: chamfer.distance.held(),
                })?);
            let hold = match &chamfer.second {
                Second::Same => ConstraintKind::Distance {
                    a: corner.second.at,
                    b: Some(t2),
                    direction: DistanceDirection::Direct,
                    value: chamfer.distance.held(),
                },
                Second::Distance(second) => ConstraintKind::Distance {
                    a: corner.second.at,
                    b: Some(t2),
                    direction: DistanceDirection::Direct,
                    value: second.held(),
                },
                Second::Angle(angle) => {
                    // From the way to the corner at t1 to the cut, turning
                    // clockwise when this is negative.
                    let to_corner = (shape.at.0 - a1.0, shape.at.1 - a1.1);
                    let to_cut = (a2.0 - a1.0, a2.1 - a1.1);
                    let turn = to_corner.0 * to_cut.1 - to_corner.1 * to_cut.0;
                    ConstraintKind::Angle {
                        a: tie1,
                        b: cut,
                        value: signed(angle, turn < 0.0),
                    }
                }
            };
            made.constraints.push(s.add_constraint(hold)?);
        }
        record(&mut made, corner, cut, [t1, t2]);
    }
    keep_ways(s, plans, &mut made, ways)?;
    Ok(made)
}

// --------------------------------------------------------------- commands

fn the_angular_tolerance(session: &Session) -> Result<f64, CommandError> {
    let angular = session.document()?.history.current().tolerance.angular;
    Ok(if angular.is_finite() && angular > 0.0 {
        angular
    } else {
        0.0
    })
}

/// A size of a cut: more than the document's tolerance.
fn size(
    session: &Session,
    p: &Params,
    command: &str,
    key: &str,
    tolerance: f64,
) -> Result<Option<Given>, CommandError> {
    let Some(value) = p.get(key) else {
        return Ok(None);
    };
    let given = length_value(&session.typed(), command, key, value)?;
    if !(given.value.is_finite() && given.value > tolerance) {
        return fail(format!(
            "{command}: `{key}` must be more than the document's tolerance ({tolerance}), got {}",
            given.value
        ));
    }
    Ok(Some(given))
}

fn answer(made: &Made, curves: &str) -> Value {
    let pairs = |list: &[[EntityId; 2]]| -> Vec<Vec<String>> {
        list.iter().map(|pair| ids(pair.as_slice())).collect()
    };
    let mut own = Map::new();
    own.insert(curves.into(), ids(&made.curves).into());
    if !made.centers.is_empty() {
        own.insert("centers".into(), ids(&made.centers).into());
    }
    own.insert("points".into(), pairs(&made.points).into());
    own.insert("sides".into(), pairs(&made.sides).into());
    own.insert("corners".into(), ids(&made.corners).into());
    let constraints: Vec<String> = made.constraints.iter().map(ToString::to_string).collect();
    own.insert("constraints".into(), constraints.into());
    if !made.rewired.is_empty() {
        let rewired: Vec<Value> = made
            .rewired
            .iter()
            .map(|r| {
                json!({
                    "constraint": r.id.to_string(),
                    "type": r.type_name,
                    "was": ids(&r.was),
                    "now": ids(&r.now),
                })
            })
            .collect();
        own.insert("rewired".into(), rewired.into());
    }
    if !made.construction.is_empty() {
        own.insert("construction".into(), ids(&made.construction).into());
    }
    Value::Object(own)
}

fn sketch_fillet(session: &mut Session, params: &Value) -> Run {
    const COMMAND: &str = "sketch.fillet";
    let p = Params::new(COMMAND, params, &["sketch", "corners", "radius"])?;
    let id = sketch_ref(session, &p, COMMAND)?;
    let corners = corner_args(&p, COMMAND)?;
    let tolerance = the_tolerance(session)?;
    let angular = the_angular_tolerance(session)?;
    let Some(radius) = size(session, &p, COMMAND, "radius", tolerance)? else {
        return fail(format!(
            "{COMMAND}: missing parameter `radius`: the radius of the arcs, a number or an expression such as \"r\""
        ));
    };
    let held = radius.expr.is_some();
    let r = radius.value;
    let ways = ways(session, id, tolerance)?;
    let label = if corners.len() == 1 {
        "Round corner"
    } else {
        "Round corners"
    };
    let before = failing(session)?;
    let made = change(session, COMMAND, label, id, |s| {
        let plans = plan(s, &corners, tolerance, angular, |_, shape| {
            // Along each line the arc begins r cot(theta / 2) from the
            // corner.
            let per = (1.0 + shape.cos) / shape.sin;
            Ok(Take {
                d1: r * per,
                d2: r * per,
                per1: Some(per),
                per2: Some(per),
            })
        })?;
        let what = format!("a radius of {r}");
        fits(&plans, tolerance, &what, "radius")?;
        reaches(&plans, tolerance, &what, "radius", false)?;
        round_corners(s, &plans, &radius, held, &ways)
    })?;
    sketch_result(session, id, Some(&before), answer(&made, "arcs"))
}

fn sketch_chamfer(session: &mut Session, params: &Value) -> Run {
    const COMMAND: &str = "sketch.chamfer";
    let p = Params::new(
        COMMAND,
        params,
        &["sketch", "corners", "distance", "second", "angle"],
    )?;
    let id = sketch_ref(session, &p, COMMAND)?;
    let corners = corner_args(&p, COMMAND)?;
    let tolerance = the_tolerance(session)?;
    let angular = the_angular_tolerance(session)?;
    let Some(distance) = size(session, &p, COMMAND, "distance", tolerance)? else {
        return fail(format!(
            "{COMMAND}: missing parameter `distance`: how far the cut is from the corner along its first line (and along the other, without second or angle)"
        ));
    };
    let second = match (
        size(session, &p, COMMAND, "second", tolerance)?,
        p.get("angle"),
    ) {
        (Some(_), Some(_)) => {
            return fail(format!(
                "{COMMAND}: give `second` (the distance along the other line) or `angle` (that of the cut from the first line), not both"
            ));
        }
        (Some(second), None) => Second::Distance(second),
        (None, Some(value)) => {
            let angle = angle_value(session, COMMAND, "angle", value)?;
            if !(angle.value > 0.0 && angle.value < std::f64::consts::PI) {
                return fail(format!(
                    "{COMMAND}: `angle` must be more than 0 and less than half a turn, got {} deg",
                    angle.value.to_degrees()
                ));
            }
            Second::Angle(angle)
        }
        (None, None) => Second::Same,
    };
    let held = distance.expr.is_some()
        || match &second {
            Second::Same => false,
            Second::Distance(g) | Second::Angle(g) => g.expr.is_some(),
        };
    let d = distance.value;
    let what = match &second {
        Second::Same => format!("a distance of {d}"),
        Second::Distance(g) => format!("a cut of {d} by {}", g.value),
        Second::Angle(g) => format!("a distance of {d} at {} deg", g.value.to_degrees()),
    };
    let chamfer = Chamfer {
        distance,
        second,
        held,
    };
    // The cut's side is carried by the foot of its middle on the first
    // line, but where its angle is held (`cut_corners`).
    let foot = !(chamfer.held && matches!(chamfer.second, Second::Angle(_)));
    let ways = ways(session, id, tolerance)?;
    let label = if corners.len() == 1 {
        "Chamfer corner"
    } else {
        "Chamfer corners"
    };
    let before = failing(session)?;
    let made = change(session, COMMAND, label, id, |s| {
        let plans = plan(s, &corners, tolerance, angular, |corner, shape| {
            Ok(match &chamfer.second {
                Second::Same => Take {
                    d1: d,
                    d2: d,
                    per1: Some(1.0),
                    per2: Some(1.0),
                },
                Second::Distance(second) => Take {
                    d1: d,
                    d2: second.value,
                    per1: None,
                    per2: None,
                },
                Second::Angle(angle) => {
                    // In the triangle of the corner and the cut's ends,
                    // the angles are the corner's and the given one at the
                    // cut's end on the first line: by the law of sines the
                    // cut meets the second line d sin(alpha) /
                    // sin(alpha + theta) from the corner.
                    let theta = shape.sin.patan2(shape.cos);
                    let alpha = angle.value;
                    let meets = (alpha + theta).psin();
                    if !(alpha + theta < std::f64::consts::PI && meets > 0.0) {
                        return invalid(format!(
                            "a cut at {} deg from {} never meets {}: the lines meet at {} deg at {}, so the angle must be less than {} deg",
                            alpha.to_degrees(),
                            corner.first.line,
                            corner.second.line,
                            theta.to_degrees(),
                            corner.point,
                            180.0 - theta.to_degrees()
                        ));
                    }
                    let per = alpha.psin() / meets;
                    Take {
                        d1: d,
                        d2: d * per,
                        per1: Some(1.0),
                        per2: Some(per),
                    }
                }
            })
        })?;
        fits(&plans, tolerance, &what, "distance")?;
        reaches(&plans, tolerance, &what, "distance", foot)?;
        cut_corners(s, &plans, &chamfer, &ways)
    })?;
    sketch_result(session, id, Some(&before), answer(&made, "lines"))
}
