//! Mirroring entities of a sketch about a line: `sketch.mirror`
//! (2026-12-08), so that a half profile drawn once becomes the whole.
//!
//! The images are ordinary entities tied to their originals by ordinary
//! constraints: each image point by `symmetric` about the mirror line, a
//! circle's image by `equal`. Nothing of the originals' own constraints is
//! copied: the images follow them through the symmetric constraints, and
//! a copy would repeat what those already say (a mirrored rectangle held
//! horizontal and vertical on both halves is over-constrained). A point on
//! the mirror line is its own image, shared by both halves, so a half
//! profile closes into one loop; it is held on the line by `pointOn`,
//! always: where the sketch holds the point there already (by its
//! coordinates, say) the solver lists that hold as redundant, and it is
//! what fails the sketch when a variable later moves the point or the
//! line off the other. Taken out when redundant, as it first was, the
//! two halves then stopped being mirror images with the sketch ok (the
//! review of 2026-12-09, R1-5). An arc's image runs the other way round,
//! so it bulges as its original does. The symmetric constraints are
//! exact and have one solution each, so an image cannot fold over; a
//! mirror line taken to no length fails the sketch.

use crate::commands::{Run, edit_merging, fail, failing, spec};
use crate::params::Params;
use crate::sketch_cmds::{entity_id, ids, number_expr, sketch_ref, sketch_result};
use crate::sketch_corner_cmds::a_kind;
use crate::sketch_shapes_cmds::{new_point, the_tolerance};
use crate::{CommandError, CommandSpec, Session};
use craft3d_doc::sketch::MAX_SKETCH_ENTITIES;
use craft3d_doc::{ConstraintId, ConstraintKind, EntityId, Expr, Geometry, Sketch, SketchError};
use craft3d_math::Portable;
use craft3d_regen::ConstraintState;
use serde_json::{Map, Value};
use std::collections::{BTreeMap, BTreeSet};

pub(crate) static SPECS: &[CommandSpec] = &[
    spec!("sketch.mirror", "Sketch Mirror", r#"{"sketch": id or name, "entities": [entity id, ...], "about": line id or "x" or "y"}"#,
        "Mirrors entities of a sketch about a line, in one undo step, so that a half profile drawn once becomes the whole: about is a line of the sketch (\"e9\": a construction line, or a line of the profile that no mirrored curve of the profile ends on, since a mirror line of the profile with a mirrored curve ending on it would lie inside the whole, which is refused: make it a construction line first) or \"x\" or \"y\" for the sketch's own axes (a construction line along that axis, held there by x and y constraints, is taken when the sketch has one, from an earlier mirror, and added otherwise; it is returned as about). Points, lines, circles, arcs and splines are mirrored, construction ones as construction. Each image point is tied to its original by a symmetric constraint about the line and a circle's image by an equal radius, so editing the originals moves the images; no constraint of the originals is copied (the images follow through the symmetric constraints, and a copy would be redundant). An arc's image runs the other way round, so it bulges as its original does. A point on the mirror line (within the document's tolerance) is its own image, shared by both halves, so a half profile closes into one loop; it is held on the line by pointOn (but for the line's own ends and a point with a pointOn or midpoint on it already). That hold is kept also where the sketch holds the point on the line by other constraints, its coordinates say: the sketch then lists it as redundant, which is harmless and meant (the answer says what it is there for under kept: leave it in), and it is what fails the sketch, naming what changed, when a variable later moves the point or the line off the other; delete it only to let the two halves part. A line or spline that lies on the mirror line, or a circle centred on it, is its own image. Refused: curves given by formulas (write the mirrored formulas with sketch.curve), texts, image points of a pattern and curves built on them, the mirror line itself among entities, an entity given twice, entities already symmetric about the line (an image that falls on another of their points) and an entity mirrored about this line before (its image is there; a second one would lie on it). Returns about, images (the image of each entity, in the order given: its own id when it is its own image), points (each point mirrored, as [original, image]), shared (the points on the line), construction (the axis line, when x or y added one) and constraints (those added; a closed periodic spline places some of its own points, so its image's are held by as many symmetric constraints fewer). Example, after sketch.polyline {\"sketch\": \"S\", \"points\": [[0, 0], [20, 0], [20, 10], [0, 15]]}: {\"sketch\": \"S\", \"entities\": [\"e5\", \"e6\", \"e7\"], \"about\": \"y\"}", doc: true, sketch_mirror),
];

type Xy = (f64, f64);

fn invalid<T>(what: impl Into<String>) -> Result<T, SketchError> {
    Err(SketchError::Invalid(what.into()))
}

/// The line entities are mirrored about.
#[derive(Clone, Copy)]
enum About {
    Line(EntityId),
    /// The sketch's x axis.
    X,
    /// The sketch's y axis.
    Y,
}

/// What a mirror made, for its answer.
struct Mirrored {
    about: EntityId,
    images: Vec<EntityId>,
    points: Vec<[EntityId; 2]>,
    shared: Vec<EntityId>,
    construction: Vec<EntityId>,
    constraints: Vec<ConstraintId>,
    /// The symmetric holds of the control points of periodic splines'
    /// images: a periodic spline places some of its own points (it is
    /// smooth where it closes), so the solver finds as many of these
    /// redundant, and the caller takes those out.
    wraps: Vec<ConstraintId>,
}

/// A coordinate held at a plain number: that number.
fn held_number(s: &Sketch, point: EntityId, x: bool) -> Option<f64> {
    s.constraints.iter().find_map(|c| match &c.kind {
        ConstraintKind::X { point: p, value } if x && *p == point => {
            value.source().trim().parse::<f64>().ok()
        }
        ConstraintKind::Y { point: p, value } if !x && *p == point => {
            value.source().trim().parse::<f64>().ok()
        }
        _ => None,
    })
}

/// The construction line an earlier mirror about this axis made (or one
/// drawn like it): both its ends held at plain numbers on the axis.
/// Mirroring about "x" again takes it, so that the sketch gets one axis
/// line and a second mirror of the same entities is seen to be one.
pub(crate) fn axis_line(
    s: &Sketch,
    way: Xy,
    tolerance: f64,
) -> Option<(EntityId, EntityId, EntityId)> {
    s.entities.iter().find_map(|entity| {
        let Geometry::Line { start, end } = entity.geometry else {
            return None;
        };
        if !entity.construction {
            return None;
        }
        let held = |p: EntityId| Some((held_number(s, p, true)?, held_number(s, p, false)?));
        let (a, b) = (held(start)?, held(end)?);
        let off = |q: Xy| (q.0 * way.1 - q.1 * way.0).abs();
        let along = (b.0 - a.0) * way.0 + (b.1 - a.1) * way.1;
        (off(a) == 0.0 && off(b) == 0.0 && along.abs() > tolerance)
            .then_some((entity.id, start, end))
    })
}

/// Where a point is stored.
fn place_of(s: &Sketch, id: EntityId) -> Result<Xy, SketchError> {
    match &s.entity(id)?.geometry {
        Geometry::Point { x, y } => Ok((*x, *y)),
        Geometry::Image { .. } => invalid(format!(
            "{id} is an image point of a pattern: images are not mirrored yet, nor mirrored about"
        )),
        other => invalid(format!(
            "{id} is {}, not a point",
            a_kind(other.type_name())
        )),
    }
}

/// The points of the entities to mirror, each once, in the order they
/// come: a point itself, a curve's points.
fn points_of(s: &Sketch, given: &[EntityId], about: About) -> Result<Vec<EntityId>, SketchError> {
    let mut seen = BTreeSet::new();
    let mut have = BTreeSet::new();
    let mut points = Vec::new();
    for &id in given {
        if !seen.insert(id) {
            return invalid(format!("{id} is given twice"));
        }
        if let About::Line(line) = about
            && line == id
        {
            return invalid(format!(
                "{id} is the mirror line: leave it out of `entities` (a line is its own mirror image)"
            ));
        }
        let entity = s.entity(id)?;
        let own = match &entity.geometry {
            Geometry::Point { .. } => vec![id],
            Geometry::Line { .. }
            | Geometry::Circle { .. }
            | Geometry::Arc { .. }
            | Geometry::Spline { .. }
            | Geometry::Interpolated { .. } => entity.geometry.points(),
            Geometry::Image { .. } => {
                return invalid(format!(
                    "{id} is an image point of a pattern: images are not mirrored yet; mirror the seed and pattern the whole"
                ));
            }
            Geometry::Formula { .. } => {
                return invalid(format!(
                    "{id} is a curve given by formulas, which is not mirrored: write the mirrored formulas with sketch.curve"
                ));
            }
            Geometry::Text(_) => {
                return invalid(format!(
                    "{id} is a text, which is not mirrored (its letters would read backwards): add the text again with sketch.text"
                ));
            }
        };
        for point in own {
            if s.is_image(point) {
                return invalid(format!(
                    "{id} is built on {point}, an image point of a pattern: a curve on images is not mirrored yet"
                ));
            }
            if have.insert(point) {
                points.push(point);
            }
        }
    }
    Ok(points)
}

/// A new construction line along an axis of the sketch (`way` its unit
/// direction), from the origin `reach` long, both ends held there by x and
/// y constraints at plain numbers, which are pushed onto `constraints`.
pub(crate) fn new_axis(
    s: &mut Sketch,
    way: Xy,
    reach: f64,
    constraints: &mut Vec<ConstraintId>,
) -> Result<EntityId, SketchError> {
    let (axis, ends) = bare_axis(s, way, reach)?;
    hold_axis(s, ends, constraints)?;
    Ok(axis)
}

/// The ends of an axis line not yet held: each point and its place.
pub(crate) type AxisEnds = [(EntityId, Xy); 2];

/// The line of [`new_axis`] before its ends are held ([`hold_axis`]): for
/// a caller that lists its own constraints in an order of its own.
pub(crate) fn bare_axis(
    s: &mut Sketch,
    way: Xy,
    reach: f64,
) -> Result<(EntityId, AxisEnds), SketchError> {
    let end = (way.0 * reach, way.1 * reach);
    let a = new_point(s, (0.0, 0.0))?;
    let b = new_point(s, end)?;
    let axis = s.add_line(a, b, true)?;
    Ok((axis, [(a, (0.0, 0.0)), (b, end)]))
}

/// Holds the ends of an axis line where they are, by x and y constraints
/// at plain numbers, pushed onto `constraints`.
pub(crate) fn hold_axis(
    s: &mut Sketch,
    ends: AxisEnds,
    constraints: &mut Vec<ConstraintId>,
) -> Result<(), SketchError> {
    for (point, (x, y)) in ends {
        constraints.push(s.add_constraint(ConstraintKind::X {
            point,
            value: Expr::new(number_expr(x)),
        })?);
        constraints.push(s.add_constraint(ConstraintKind::Y {
            point,
            value: Expr::new(number_expr(y)),
        })?);
    }
    Ok(())
}

fn mirror(
    s: &mut Sketch,
    given: &[EntityId],
    about: About,
    tolerance: f64,
) -> Result<Mirrored, SketchError> {
    let points = points_of(s, given, about)?;
    // The mirror line: a point on it and its direction, and for a line of
    // the sketch the line and its ends.
    let (origin, way, line) = match about {
        About::Line(m) => {
            let (start, end) = match &s.entity(m)?.geometry {
                Geometry::Line { start, end } => (*start, *end),
                other => {
                    return invalid(format!(
                        "the mirror line {m} is {}, not a line",
                        a_kind(other.type_name())
                    ));
                }
            };
            let (a, b) = (place_of(s, start)?, place_of(s, end)?);
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            let len = dx.phypot(dy);
            if !(len.is_finite() && len > tolerance) {
                return invalid(format!(
                    "the mirror line {m} has no length (not more than the document's tolerance, {tolerance})"
                ));
            }
            (a, (dx / len, dy / len), Some((m, start, end)))
        }
        About::X => ((0.0, 0.0), (1.0, 0.0), axis_line(s, (1.0, 0.0), tolerance)),
        About::Y => ((0.0, 0.0), (0.0, 1.0), axis_line(s, (0.0, 1.0), tolerance)),
    };
    let reflect = |p: Xy| -> Xy {
        let along = (p.0 - origin.0) * way.0 + (p.1 - origin.1) * way.1;
        let foot = (origin.0 + way.0 * along, origin.1 + way.1 * along);
        (2.0 * foot.0 - p.0, 2.0 * foot.1 - p.1)
    };
    let is_end =
        |point: EntityId| line.is_some_and(|(_, start, end)| point == start || point == end);

    // Each point on the line, or where its image goes.
    let mut at = Vec::with_capacity(points.len());
    for &point in &points {
        at.push((point, place_of(s, point)?));
    }
    let mut shared = Vec::new();
    let mut moved = Vec::new();
    for &(point, p) in &at {
        let off = ((p.0 - origin.0) * way.1 - (p.1 - origin.1) * way.0).abs();
        if is_end(point) || off <= tolerance {
            shared.push(point);
        } else {
            let image = reflect(p);
            if !(image.0.is_finite() && image.1.is_finite()) {
                return invalid(format!("the image of {point} is beyond the numbers"));
            }
            moved.push((point, image));
        }
    }
    // An image on another point of the entities: they are symmetric about
    // the line already, and mirroring them would lay curves over curves.
    let mut by_x: Vec<(f64, f64, EntityId)> = at.iter().map(|&(id, (x, y))| (x, y, id)).collect();
    by_x.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.2.cmp(&b.2)));
    for &(point, image) in &moved {
        let from = by_x.partition_point(|q| q.0 < image.0 - tolerance);
        let landed = by_x
            .iter()
            .skip(from)
            .take_while(|q| q.0 <= image.0 + tolerance)
            .find(|q| q.2 != point && (q.0 - image.0).phypot(q.1 - image.1) <= tolerance);
        if let Some(&(_, _, other)) = landed {
            return invalid(format!(
                "the image of {point} falls on {other}: these entities are symmetric about the mirror line already; mirror only what lies on one side of it"
            ));
        }
    }

    // Mirrored about this line before: an image made again would lie on
    // the one there is, curve over curve.
    if let Some((m, _, _)) = line {
        for &(point, _) in &moved {
            let before = s.constraints.iter().find_map(|c| match c.kind {
                ConstraintKind::Symmetric { a, b, about } if about == m && a == point => Some(b),
                ConstraintKind::Symmetric { a, b, about } if about == m && b == point => Some(a),
                _ => None,
            });
            if let Some(image) = before {
                return invalid(format!(
                    "{point} is mirrored about {m} already: {image} is its image, and a second one would lie on it; mirror only what has no image yet"
                ));
            }
        }
    }
    // A mirror line of the profile that a mirrored curve of the profile
    // ends on would lie inside the whole: three curves in one point, and
    // no profile.
    if let Some((m, _, _)) = line
        && !s.entity(m)?.construction
    {
        for &id in given {
            let entity = s.entity(id)?;
            if entity.construction {
                continue;
            }
            let Some((start, end)) = entity.geometry.ends() else {
                continue;
            };
            if let Some(on) = [start, end].into_iter().find(|p| shared.contains(p)) {
                return invalid(format!(
                    "the mirror line {m} is a line of the profile, and {id} ends on it at {on}: mirrored, the line would lie inside the whole, three curves meeting in one point; make {m} a construction line first (sketch.edit with entity {m} and construction: true), then mirror"
                ));
            }
        }
    }

    let mut constraints = Vec::new();
    let mut construction = Vec::new();
    let about_line = match line {
        Some((m, _, _)) => m,
        None => {
            // A construction line along the axis, from the origin as far as
            // the entities reach, held there.
            let reach = at
                .iter()
                .map(|(_, p)| p.0.abs().max(p.1.abs()))
                .fold(0.0, f64::max);
            let reach = if reach.is_finite() && reach > 2.0 * tolerance {
                reach
            } else {
                1.0
            };
            let axis = new_axis(s, way, reach, &mut constraints)?;
            construction.push(axis);
            axis
        }
    };

    // The control points of the periodic splines among the entities.
    let mut wrapped: BTreeSet<EntityId> = BTreeSet::new();
    for &id in given {
        if let Geometry::Spline {
            control,
            periodic: true,
            ..
        } = &s.entity(id)?.geometry
        {
            wrapped.extend(control.iter().copied());
        }
    }

    // The image points, each tied to its original.
    let mut image_of: BTreeMap<EntityId, EntityId> = BTreeMap::new();
    let mut wraps = Vec::new();
    for &point in &shared {
        image_of.insert(point, point);
    }
    for &(point, image) in &moved {
        let new = new_point(s, image)?;
        image_of.insert(point, new);
        let tie = s.add_constraint(ConstraintKind::Symmetric {
            a: point,
            b: new,
            about: about_line,
        })?;
        constraints.push(tie);
        if wrapped.contains(&point) {
            wraps.push(tie);
        }
    }
    let img = |p: EntityId| {
        image_of
            .get(&p)
            .copied()
            .ok_or_else(|| SketchError::Invalid(format!("{p} has no image")))
    };

    // The image curves.
    let mut images = Vec::with_capacity(given.len());
    for &id in given {
        let entity = s.entity(id)?.clone();
        let guide = entity.construction;
        let kind = entity.geometry.type_name();
        let image = match entity.geometry {
            Geometry::Point { .. } => img(id)?,
            Geometry::Line { start, end } => {
                let (a, b) = (img(start)?, img(end)?);
                if (a, b) == (start, end) {
                    id
                } else {
                    s.add_line(a, b, guide)?
                }
            }
            Geometry::Circle { center, radius } => {
                let c = img(center)?;
                if c == center {
                    id
                } else {
                    let circle = s.add_circle(c, radius, guide)?;
                    constraints.push(s.add_constraint(ConstraintKind::Equal { a: id, b: circle })?);
                    circle
                }
            }
            // Counter-clockwise from its start to its end, the original
            // runs clockwise from the start's image to the end's: the image
            // runs from the end's image to the start's.
            Geometry::Arc { center, start, end } => {
                s.add_arc(img(center)?, img(end)?, img(start)?, guide)?
            }
            Geometry::Spline {
                degree,
                control,
                periodic,
            } => {
                let mirrored = control
                    .iter()
                    .map(|p| img(*p))
                    .collect::<Result<Vec<_>, _>>()?;
                if mirrored == control {
                    id
                } else if periodic {
                    s.add_periodic_spline(degree, mirrored, guide)?
                } else {
                    s.add_spline(degree, mirrored, guide)?
                }
            }
            Geometry::Interpolated {
                degree,
                through,
                spacing,
            } => {
                let mirrored = through
                    .iter()
                    .map(|p| img(*p))
                    .collect::<Result<Vec<_>, _>>()?;
                if mirrored == through {
                    id
                } else {
                    s.add_interpolated_spaced(degree, mirrored, spacing, guide)?
                }
            }
            Geometry::Image { .. } | Geometry::Formula { .. } | Geometry::Text(_) => {
                return invalid(format!("{id} is {}, which is not mirrored", a_kind(kind)));
            }
        };
        images.push(image);
    }

    // The points on the line held there, last. Every one, also where the
    // sketch holds the point there already (by its coordinates, say): the
    // solver then lists the hold as redundant, and it is what fails the
    // sketch when the line or the point is moved off the other later,
    // where without it the two halves would no longer be mirror images
    // with the sketch ok (the review of 2026-12-09, R1-5).
    for &point in &shared {
        let held = is_end(point)
            || s.constraints.iter().any(|c| {
                matches!(c.kind,
                    ConstraintKind::PointOn { point: p, curve: on }
                    | ConstraintKind::Midpoint { point: p, line: on }
                    if p == point && on == about_line)
            });
        if !held {
            constraints.push(s.add_constraint(ConstraintKind::PointOn {
                point,
                curve: about_line,
            })?);
        }
    }

    let mut pairs = Vec::with_capacity(points.len());
    for &point in &points {
        pairs.push([point, img(point)?]);
    }
    Ok(Mirrored {
        about: about_line,
        images,
        points: pairs,
        shared,
        construction,
        constraints,
        wraps,
    })
}

fn sketch_mirror(session: &mut Session, params: &Value) -> Run {
    const COMMAND: &str = "sketch.mirror";
    let p = Params::new(COMMAND, params, &["sketch", "entities", "about"])?;
    let id = sketch_ref(session, &p, COMMAND)?;
    let about = match p.get("about") {
        None => {
            return fail(format!(
                "{COMMAND}: missing parameter `about`: the mirror line, a line id such as \"e9\", or \"x\" or \"y\" for the sketch's axes"
            ));
        }
        Some(Value::String(text)) if text == "x" => About::X,
        Some(Value::String(text)) if text == "y" => About::Y,
        Some(value) => About::Line(entity_id(COMMAND, "about", value).map_err(|_| {
            CommandError::new(format!(
                "{COMMAND}: `about` must be the mirror line: a line id such as \"e9\", or \"x\" or \"y\" for the sketch's axes"
            ))
        })?),
    };
    let items = match p.get("entities") {
        Some(Value::Array(items)) => items,
        None => return Err(p.missing("entities")),
        Some(_) => {
            return fail(format!(
                "{COMMAND}: `entities` must be a list of entity ids, such as [\"e5\", \"e6\"]"
            ));
        }
    };
    if items.is_empty() {
        return fail(format!(
            "{COMMAND}: `entities` is empty: give the entities to mirror"
        ));
    }
    if items.len() > MAX_SKETCH_ENTITIES {
        return fail(format!(
            "{COMMAND}: a sketch holds at most {MAX_SKETCH_ENTITIES} entities, got {} to mirror",
            items.len()
        ));
    }
    let mut given = Vec::with_capacity(items.len());
    for item in items {
        if let Value::String(text) = item
            && text.contains('[')
        {
            let shown: String = text.chars().take(40).collect();
            return fail(format!(
                "{COMMAND}: `entities`: {shown} is an image of a pattern, which is not mirrored yet: mirror the seed and pattern the whole"
            ));
        }
        given.push(entity_id(COMMAND, "entities", item)?);
    }
    let tolerance = the_tolerance(session)?;
    let before = failing(session)?;
    // The symmetric holds of a periodic spline's image points that the
    // solver finds redundant (the spline places as many of its points
    // itself, always) are taken out by a second edit under the same key,
    // folded into the first one's undo step.
    let key = format!("{COMMAND} {id}");
    let made = edit_merging(session, COMMAND, "Mirror", Some(&key), false, |doc| {
        doc.edit_sketch(id, |s| mirror(s, &given, about, tolerance))
    })?;
    let redundant: Vec<ConstraintId> = if made.wraps.is_empty() {
        Vec::new()
    } else {
        let regen = session.document_mut()?.regen();
        regen
            .feature(id)
            .and_then(|f| f.sketch.as_ref())
            .map(|solved| {
                solved
                    .constraints
                    .iter()
                    .filter(|c| c.state == ConstraintState::Redundant && made.wraps.contains(&c.id))
                    .map(|c| c.id)
                    .collect()
            })
            .unwrap_or_default()
    };
    if !redundant.is_empty() {
        edit_merging(session, COMMAND, "Mirror", Some(&key), true, |doc| {
            doc.edit_sketch(id, |s| {
                for constraint in &redundant {
                    s.remove_constraint(*constraint)?;
                }
                Ok(())
            })
        })?;
    }
    let constraints: Vec<String> = made
        .constraints
        .iter()
        .filter(|c| !redundant.contains(c))
        .map(ToString::to_string)
        .collect();
    let pairs: Vec<Vec<String>> = made
        .points
        .iter()
        .map(|pair| ids(pair.as_slice()))
        .collect();
    let mut own = Map::new();
    own.insert("about".into(), made.about.to_string().into());
    own.insert("images".into(), ids(&made.images).into());
    own.insert("points".into(), pairs.into());
    own.insert("shared".into(), ids(&made.shared).into());
    if !made.construction.is_empty() {
        own.insert("construction".into(), ids(&made.construction).into());
    }
    own.insert("constraints".into(), constraints.into());
    sketch_result(session, id, Some(&before), Value::Object(own))
}
