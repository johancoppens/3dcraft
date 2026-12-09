//! Shapes placed outright: a slot held by two written centres and a
//! polygon held about a written centre (`sketch_shapes_cmds`: `slot_sides`,
//! `polygon_places`) hold each of their points by x and y at expressions
//! written from the values the shape was drawn with. Their own holds (a
//! centre's x and y, the width's diameter, the radius) and those places
//! agree only through what they are written with, so a new value for one
//! of those holds alone, or a drag of one of the shape's points, would
//! answer ok and leave the shape as it was, or pull one point off it (the
//! review of 2026-12-08, round two, R2-1). `sketch.edit` refuses them in
//! the words of this module, naming what to change instead.
//!
//! No field of the document marks such a shape: it is found from the
//! sketch. A centre (of an arc or a circle) held in x and y, and the
//! points joined to it by lines, arcs and circles whose x and y holds are
//! written about it: each starts with the centre's own x or y in double
//! brackets (`((ax)) + …`), the mark `Terms` puts on every value a place
//! is written from, which nobody writes by hand.

use std::collections::{BTreeMap, BTreeSet};

use craft3d_doc::{ConstraintId, ConstraintKind, Document, EntityId, Expr, Geometry, Sketch};

/// Most points a refusal names.
const NAMED_POINTS: usize = 6;
/// Most values a refusal names.
const NAMED_VALUES: usize = 5;

/// The source of the first x hold and of the first y hold of each point.
type Holds<'a> = BTreeMap<EntityId, [Option<&'a str>; 2]>;

fn point_holds(s: &Sketch) -> Holds<'_> {
    let mut holds: Holds<'_> = BTreeMap::new();
    for c in &s.constraints {
        let (point, axis, value) = match &c.kind {
            ConstraintKind::X { point, value } => (*point, 0, value),
            ConstraintKind::Y { point, value } => (*point, 1, value),
            _ => continue,
        };
        let entry = holds.entry(point).or_insert([None, None]);
        if let Some(slot) = entry.get_mut(axis)
            && slot.is_none()
        {
            *slot = Some(value.source());
        }
    }
    holds
}

/// The points joined to `from` by the curves of the sketch (lines, arcs,
/// circles, any curve built on points), `from` included.
fn joined(s: &Sketch, from: EntityId) -> BTreeSet<EntityId> {
    let mut next: BTreeMap<EntityId, Vec<EntityId>> = BTreeMap::new();
    for entity in &s.entities {
        let points = entity.geometry.points();
        if let Some((&first, rest)) = points.split_first() {
            for &other in rest {
                next.entry(first).or_default().push(other);
                next.entry(other).or_default().push(first);
            }
        }
    }
    let mut seen = BTreeSet::from([from]);
    let mut open = vec![from];
    while let Some(point) = open.pop() {
        for &other in next.get(&point).map(Vec::as_slice).unwrap_or(&[]) {
            if seen.insert(other) {
                open.push(other);
            }
        }
    }
    seen
}

fn is_centre(s: &Sketch, point: EntityId) -> bool {
    s.entities.iter().any(|e| {
        matches!(
            e.geometry,
            Geometry::Arc { center, .. } | Geometry::Circle { center, .. } if center == point
        )
    })
}

fn marked(source: &str) -> String {
    format!("(({source}))")
}

/// Whether `point` is held at a place written about the centre `centre`.
fn is_about(holds: &Holds<'_>, point: EntityId, centre: EntityId) -> bool {
    if point == centre {
        return false;
    }
    match (holds.get(&centre), holds.get(&point)) {
        (Some([Some(cx), Some(cy)]), Some([Some(x), Some(y)])) => {
            x.starts_with(&marked(cx)) && y.starts_with(&marked(cy))
        }
        _ => false,
    }
}

/// The places written about `centre` when it is the centre of a placed
/// shape, in id order; empty for any other point.
fn about(
    s: &Sketch,
    holds: &Holds<'_>,
    joined: &BTreeSet<EntityId>,
    centre: EntityId,
) -> Vec<EntityId> {
    if !is_centre(s, centre) {
        return Vec::new();
    }
    joined
        .iter()
        .copied()
        .filter(|&q| is_about(holds, q, centre))
        .collect()
}

/// The centre of the placed shape `point` is a place of.
fn centre_of(
    s: &Sketch,
    holds: &Holds<'_>,
    joined: &BTreeSet<EntityId>,
    point: EntityId,
) -> Option<EntityId> {
    joined
        .iter()
        .copied()
        .find(|&c| is_about(holds, point, c) && is_centre(s, c))
}

/// The points among `joined` whose x or y hold has `needle` in it.
fn written_from(holds: &Holds<'_>, joined: &BTreeSet<EntityId>, needle: &str) -> Vec<EntityId> {
    joined
        .iter()
        .copied()
        .filter(|q| {
            holds
                .get(q)
                .is_some_and(|h| h.iter().flatten().any(|source| source.contains(needle)))
        })
        .collect()
}

/// The values a place is written from: the outermost groups in double
/// brackets of `source`, each once, in order.
fn marks(source: &str) -> Vec<&str> {
    let bytes = source.as_bytes();
    let mut close: BTreeMap<usize, usize> = BTreeMap::new();
    let mut open = Vec::new();
    for (i, b) in bytes.iter().enumerate() {
        match b {
            b'(' => open.push(i),
            b')' => {
                if let Some(o) = open.pop() {
                    close.insert(o, i);
                }
            }
            _ => {}
        }
    }
    let mut found: Vec<&str> = Vec::new();
    let mut i = 0;
    while i < bytes.len() {
        if let (Some(&outer), Some(&inner)) = (close.get(&i), close.get(&(i + 1)))
            && inner + 1 == outer
            && let Some(inside) = source.get(i + 2..inner)
        {
            if !found.contains(&inside) {
                found.push(inside);
            }
            i = outer + 1;
        } else {
            i += 1;
        }
    }
    found
}

fn listed(points: &[EntityId]) -> String {
    let mut named: Vec<String> = points
        .iter()
        .take(NAMED_POINTS)
        .map(ToString::to_string)
        .collect();
    if points.len() > NAMED_POINTS {
        named.push(format!("{} more", points.len() - NAMED_POINTS));
    }
    match named.split_last() {
        Some((last, rest)) if !rest.is_empty() => format!("{} and {last}", rest.join(", ")),
        _ => named.join(""),
    }
}

/// A source as a refusal quotes it: at most 80 characters.
fn quoted(source: &str) -> String {
    let short: String = source.chars().take(80).collect();
    if source.chars().count() > 80 {
        format!("`{short}…`")
    } else {
        format!("`{short}`")
    }
}

/// What to change instead: the variables `sources` are written with, or,
/// when there are none, the shape drawn again.
fn advice(doc: &Document, sources: &[&str]) -> String {
    let mut names: Vec<&str> = Vec::new();
    for source in sources {
        for name in craft3d_expr::names_in(source) {
            if doc.variable(name).is_some() && !names.contains(&name) {
                names.push(name);
            }
        }
    }
    if names.is_empty() {
        return "delete the shape and draw it again with the new value (a value written with a variable follows variable.set)".to_string();
    }
    let named: Vec<String> = names
        .iter()
        .take(NAMED_VALUES)
        .map(|n| format!("`{n}`"))
        .collect();
    format!(
        "change {} with variable.set, or delete the shape and draw it again",
        named.join(", ")
    )
}

/// Why `sketch.edit` does not give constraint `id` of sketch `s` the value
/// `value` alone: `None` unless it holds a centre, a point or a size of a
/// shape placed outright, or `value` is what it holds already.
pub(crate) fn edit_refusal(
    doc: &Document,
    s: &Sketch,
    id: ConstraintId,
    value: &Expr,
) -> Option<String> {
    let constraint = s.constraint(id).ok()?;
    let source = constraint.kind.value()?.source();
    if source == value.source() {
        return None;
    }
    let holds = point_holds(s);
    match &constraint.kind {
        ConstraintKind::X { point, .. } | ConstraintKind::Y { point, .. } => {
            let axis = match constraint.kind {
                ConstraintKind::X { .. } => "x",
                _ => "y",
            };
            let joined = joined(s, *point);
            if !about(s, &holds, &joined, *point).is_empty() {
                let from = written_from(&holds, &joined, &marked(source));
                return Some(format!(
                    "{id} holds the {axis} of {point}, a centre of a shape placed outright from the values it was drawn with (the places of {} are written from {}): a new value here would move {point} alone, not the shape. To move the shape, {}",
                    listed(&from),
                    quoted(source),
                    advice(doc, &[source])
                ));
            }
            let centre = centre_of(s, &holds, &joined, *point)?;
            let values = marks(source);
            let shown: Vec<String> = values
                .iter()
                .take(NAMED_VALUES)
                .map(|&v| quoted(v))
                .collect();
            Some(format!(
                "{id} holds the {axis} of {point}, a point of a shape placed outright about {centre}, at a place written from the values the shape was drawn with ({}): a new value here would pull {point} off its shape. To change the shape, {}",
                shown.join(", "),
                advice(doc, &values)
            ))
        }
        ConstraintKind::Radius { curve, .. } | ConstraintKind::Diameter { curve, .. } => {
            let entity = s.entity(*curve).ok()?;
            let Geometry::Circle { center, .. } = entity.geometry else {
                return None;
            };
            if !entity.construction {
                return None;
            }
            let joined = joined(s, center);
            if about(s, &holds, &joined, center).is_empty() {
                return None;
            }
            // A size written from another (the radius of a polygon given
            // across its flats) is in the places as it stands.
            let needle = if source.contains("((") {
                source.to_string()
            } else {
                marked(source)
            };
            let from = written_from(&holds, &joined, &needle);
            if from.is_empty() {
                return None;
            }
            let what = match constraint.kind {
                ConstraintKind::Radius { .. } => "radius",
                _ => "diameter",
            };
            Some(format!(
                "{id} holds the {what} of {curve}, a size of a shape placed outright from the values it was drawn with (the places of {} are written from {}): a new value here would leave the shape as it is. To change its size, {}",
                listed(&from),
                quoted(source),
                advice(doc, &[source])
            ))
        }
        _ => None,
    }
}

/// Why `sketch.edit` does not drag `point` of sketch `s`: `None` unless
/// it is a centre or a point of a shape placed outright, which its holds
/// put back where they are.
pub(crate) fn drag_refusal(doc: &Document, s: &Sketch, point: EntityId) -> Option<String> {
    let holds = point_holds(s);
    let joined = joined(s, point);
    let [Some(x), Some(y)] = *holds.get(&point)? else {
        return None;
    };
    if !about(s, &holds, &joined, point).is_empty() {
        return Some(format!(
            "{point} is a centre of a shape placed outright from the values it was drawn with, held at {} and {}: a drag would not move it. To move the shape, {}",
            quoted(x),
            quoted(y),
            advice(doc, &[x, y])
        ));
    }
    let centre = centre_of(s, &holds, &joined, point)?;
    let mut values = marks(x);
    for v in marks(y) {
        if !values.contains(&v) {
            values.push(v);
        }
    }
    Some(format!(
        "{point} is a point of a shape placed outright about {centre}, held at a place written from the values the shape was drawn with: a drag would not move it. To change the shape, {}",
        advice(doc, &values)
    ))
}

#[cfg(test)]
mod tests {
    use super::marks;

    #[test]
    fn the_values_of_a_place_are_its_outermost_double_brackets() {
        assert_eq!(
            marks("((ax)) + ((w)) * 1 mm / 2 * sin(atan2(((by)) - ((ay)), ((bx)) - ((ax))))"),
            vec!["ax", "w", "by", "ay", "bx"]
        );
        assert_eq!(marks("((((a + b)))) - (c)"), vec!["((a + b))"]);
        assert_eq!(marks("(a) + ((b)"), Vec::<&str>::new());
        assert_eq!(marks(")) ((x"), Vec::<&str>::new());
        assert_eq!(marks(""), Vec::<&str>::new());
    }
}
