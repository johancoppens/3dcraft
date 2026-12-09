//! Shapes of several entities drawn by one command in one undo step: a
//! straight slot (`sketch.slot`), a regular polygon (`sketch.polygon`) and
//! the forms of `sketch.rect` beyond two corners (by its centre and size,
//! turned, with rounded corners).
//!
//! A shape is made of ordinary points, lines, arcs and construction
//! geometry, held by ordinary constraints: what keeps it that shape, and,
//! once any of its values is written as an expression, what holds its
//! place, its sizes and its angle at their values. Each set was counted so
//! that no constraint repeats another (no redundant row for the solver):
//! the shape alone leaves the freedom of its own measures (a slot five:
//! its two centres and its width), and the holds take exactly those.
//!
//! What keeps a shape that shape is signed (`turn`): angles from one line
//! to another, counter-clockwise, where tangency, parallels, right angles
//! and equal lengths alone would leave a mirror solution beside the shape:
//! a rectangle's sides each a quarter turn from the one before; a rounded
//! corner's arc tangent to the side before it, its chord an eighth of a
//! turn from that side; a slot's first side tangent to both ends, the
//! chord of each end a quarter turn from the centre line, one each way; a
//! polygon's sides each as long as the next and a whole turn over the
//! number of sides from it. A value that passes through what cannot be
//! drawn (a radius of half a side, a length of 0) then fails the sketch
//! with nothing stored, rather than folding it over, and the shape comes
//! back whole when the value does (the review of 2026-12-08, R1-1 to
//! R1-3).
//!
//! Every hold is one of the shape's own measures, so an edit of one moves
//! the shape, and a hold deleted leaves the same shape with one more
//! freedom. No shape is placed point by point at expressions of its
//! values: such places agree with the holds of the centre and the size
//! only through the variables, so an edit of one hold, or one deleted and
//! given again, left the shape as it was or pulled a point off it with
//! the sketch ok (the review's rounds two and three).
//!
//! An angle is measured from a horizontal construction line that ends at
//! the shape's centre, coming from its left, as long as a line of the
//! shape: a sketch has no axis entity of its own for an angle constraint
//! to take.

use crate::commands::{Run, fail, failing, spec};
use crate::params::Params;
use crate::sketch_cmds::{
    Held, MAX_COORDINATE_EXPR, PointArg, change, ids, number_expr, sketch_ref, sketch_result,
};
use crate::typed::{Typed, TypedKind};
use crate::{CommandError, CommandSpec, Session};
use craft3d_doc::{
    ConstraintId, ConstraintKind, DistanceDirection, EntityId, Expr, Sketch, SketchError,
};
use craft3d_expr::Dimension;
use craft3d_math::Portable;
use serde_json::{Map, Value, json};

pub(crate) static SPECS: &[CommandSpec] = &[
    spec!("sketch.slot", "Sketch Slot", r#"{"sketch": id or name, "centers": [point id or [x, y], point id or [x, y]], "center": point id or [x, y], "length": number or expr, "angle": number or expr = 0, "width": number or expr, "construction": boolean = false}"#,
        "Adds a straight slot (two half circles joined by two straight sides) in one undo step: by the centres of its two round ends (centers) and its width, or by its middle (center), the length from one end's centre to the other's (the overall length is length + width), an angle (counter-clockwise from the sketch's x axis; a bare number is in the document's angle unit, degrees by default) and its width. Coordinates and sizes are numbers or expressions in the document's variables. Given in plain numbers alone it is a free drawing: it stays a slot (its first side tangent to both ends, the chord of each end square to the centre line on its own side, the ends equal) and the solver may move and size it, and turn it unless it is given by its middle without an angle, which keeps it level (angle left out is level; any angle given, 0 too, may turn); once any value is an expression every value given is held (a plain number at that number; a point given by id stays as free as it was), so the slot is fully defined and follows the variables; a slot held by two written centres is held by its middle, half way between them, its length, their distance (hypot), and its angle, the way from the first to the second (atan2), each written from the centres as given, with no unit added (a plain number is read in the document's unit of the moment, as a plain number held by itself is), so a second centre that passes the first turns it round; a pair of centres that mixes plain numbers with written lengths ([5, 0] and [\"20 mm\", 0]) is refused, naming them and the two ways to write them (a plain 0 is 0 in any unit and goes with either). Between points given by id the slot follows them and turns round when one passes the other by small steps; a jump across may fail with words, and undo or stepping back brings it back. A value that cannot be drawn (a length or width of 0 or less, centres at one place) fails the sketch and nothing moves; back at one that can, the slot is whole again. Returns points (the four ends of the sides, counter-clockwise: lines[0] runs from points[0] to points[1], on the right of the way from centers[0] to centers[1], lines[1] from points[2] to points[3]), centers (as given), lines (the sides), arcs (the ends, arcs[i] about centers[i]), center (the middle, when given, or when the slot is held by two written centres), construction (the line from centers[0] to centers[1]; with an angle, or held by two written centres, also the horizontal line ending at the middle that the angle is measured from; then the chords of arcs[0] and arcs[1], from points[3] to points[0] and from points[1] to points[2]) and constraints (lines[0] tangent to both arcs, the chords' angles from the centre line, the equal ends; when held, also the middle or the centres, the length of the centre line, the width as the diameter of arcs[0] and the angle). Example: {\"sketch\": \"S\", \"centers\": [[40, 10], [50, 10]], \"width\": 6}", doc: true, sketch_slot),
    spec!("sketch.polygon", "Sketch Polygon", r#"{"sketch": id or name, "center": point id or [x, y], "sides": integer, "radius": number or expr, "acrossFlats": number or expr, "angle": number or expr = 0, "construction": boolean = false}"#,
        "Adds a regular polygon in one undo step: sides (3 to 250; for more, a circle, or one side repeated round the centre with sketch.pattern) equal lines about center, its size given as radius, measured from the center to a corner, or as acrossFlats, twice the distance from the center to a side (across the flats when the sides are even, the size of a nut's spanner; a triangle of acrossFlats 10 is 15 tall), its first corner at angle from the center (counter-clockwise from the sketch's x axis; a bare number is in the document's angle unit; 0 puts a corner on +x, so a hexagon has flats at top and bottom). Coordinates and sizes are numbers or expressions in the document's variables. Given in plain numbers alone it is a free drawing: it stays regular (each side as long as the next and turned from it by a whole turn over the number of sides, counter-clockwise; level when no angle is given) and the solver may move and size it, and turn it when an angle is given; once any value is an expression every value given is held (a center given by id stays as free as it was), so it is fully defined and follows the variables: a written center by its x and y, the size as the radius of the circle through the corners or the diameter of the circle the sides touch, the angle from a horizontal line ending at the center. A size that cannot be drawn (0 or less) fails the sketch and nothing moves; back at one that can, the polygon is whole again. Returns center, points (the corners, counter-clockwise from the first), lines (lines[i] from points[i] to points[i+1], the last back to points[0]), construction (the circle through the corners, then the line from the center to points[0]; with acrossFlats then the circle the sides touch; with an angle then the horizontal line ending at the center that the angle is measured from) and constraints. Example: {\"sketch\": \"S\", \"center\": [0, 0], \"sides\": 6, \"acrossFlats\": 10}", doc: true, sketch_polygon),
];

/// Most sides one `sketch.polygon` takes. The solve of a polygon costs
/// the cube of its sides, its rows tied side by side round it (measured in
/// `crates/solve/tests/polygon_work.rs`, multiply-adds to draw it and to
/// follow ten times its radius: 250 sides 4.4e7 and 1.3e8, 500 sides 3.4e8
/// and 1.0e9, 1000 sides 2.7e9 and more than the solver's limit of 5e9;
/// some 0.1 s, 0.5 s and 4 s to draw). At 250 a held polygon follows its
/// variables at any size within the limit. A cap is raised later without
/// changing any document; lowered, it would refuse polygons documents
/// hold (the coordinator's decision of 2026-12-09, the developer's to
/// change: 250 or 500).
const MAX_SIDES: u64 = 250;

/// The parameters of `sketch.rect`, of every form.
pub(crate) const RECT_KEYS: &[&str] = &[
    "sketch",
    "from",
    "to",
    "center",
    "size",
    "angle",
    "radius",
    "construction",
];

/// The parameters that make a `sketch.rect` one of the forms of this
/// module; without them it is the rectangle of two corners, as it always
/// was.
const RECT_SHAPED: [&str; 4] = ["center", "size", "angle", "radius"];

type Xy = (f64, f64);

/// A length or an angle as given.
#[derive(Clone)]
pub(crate) struct Given {
    /// Its value now: a length in the document's unit, an angle in
    /// radians.
    pub(crate) value: f64,
    /// The number as written (a length in the document's unit, an angle
    /// in its angle unit), held at itself when the shape is held.
    pub(crate) written: f64,
    /// The expression it was written as; none for a plain number.
    pub(crate) expr: Option<Expr>,
}

impl Given {
    /// The expression a constraint holds it at.
    pub(crate) fn held(&self) -> Expr {
        match &self.expr {
            Some(expr) => expr.clone(),
            None => Expr::new(number_expr(self.written)),
        }
    }
}

/// A value as a refusal says it: nine significant digits, and from 1e9
/// or below 1e-6 as `1e300`, not three hundred digits (as the words of a
/// sketch that fails on a value, in `craft3d_regen`).
fn said(value: f64) -> String {
    if value.is_finite() && value != 0.0 && !(1e-6..1e9).contains(&value.abs()) {
        format!("{value:e}")
    } else {
        craft3d_kernel::short_number(value)
    }
}

fn shown(text: &str) -> String {
    let mut out: String = text.chars().take(40).collect();
    if text.chars().count() > 40 {
        out.push('…');
    }
    out
}

fn too_long(command: &str, key: &str, text: &str) -> Result<(), CommandError> {
    if text.chars().count() > MAX_COORDINATE_EXPR {
        return fail(format!(
            "{command}: `{key}` is longer than {MAX_COORDINATE_EXPR} characters"
        ));
    }
    Ok(())
}

/// A length: a number in the document's unit, or an expression.
pub(crate) fn length_value(
    typed: &Typed<'_>,
    command: &str,
    key: &str,
    value: &Value,
) -> Result<Given, CommandError> {
    match value {
        Value::String(text) => {
            too_long(command, key, text)?;
            let at = typed
                .evaluate(text, TypedKind::Length)
                .map_err(|e| CommandError::new(format!("{command}: `{key}`: {}", e.message())))?;
            Ok(Given {
                value: at,
                written: at,
                expr: Some(Expr::new(text.clone())),
            })
        }
        Value::Number(n) => match n.as_f64().filter(|v| v.is_finite()) {
            Some(at) => Ok(Given {
                value: at,
                written: at,
                expr: None,
            }),
            None => fail(format!(
                "{command}: `{key}` must be a finite number or an expression such as \"width / 2\""
            )),
        },
        _ => fail(format!(
            "{command}: `{key}` must be a number or an expression such as \"width / 2\""
        )),
    }
}

/// An angle: a number in the document's angle unit, or an expression (an
/// angle such as `"30 deg"`, or a bare number in that unit), read as
/// regeneration reads an angle constraint.
pub(crate) fn angle_value(
    session: &Session,
    command: &str,
    key: &str,
    value: &Value,
) -> Result<Given, CommandError> {
    let doc = session.document()?.history.current();
    let degrees = doc.units.angle == craft3d_doc::AngleUnit::Degree;
    let radians = |v: f64| if degrees { v.to_radians() } else { v };
    match value {
        Value::Number(n) => match n.as_f64().filter(|v| v.is_finite()) {
            Some(written) => Ok(Given {
                value: radians(written),
                written,
                expr: None,
            }),
            None => fail(format!(
                "{command}: `{key}` must be a finite number or an expression such as \"30 deg\""
            )),
        },
        Value::String(text) => {
            too_long(command, key, text)?;
            let table = doc
                .variable_table()
                .map_err(|e| CommandError::new(format!("{command}: `{key}`: {e}")))?;
            let quantity = table.evaluate().evaluate(text).map_err(|e| {
                CommandError::new(format!("{command}: `{key}`: `{}`: {e}", shown(text)))
            })?;
            let at = if quantity.dimension == Dimension::ANGLE {
                quantity.value
            } else if quantity.dimension.is_dimensionless() {
                radians(quantity.value)
            } else {
                return fail(format!(
                    "{command}: `{key}`: `{}` is {}, but an angle is needed{}",
                    shown(text),
                    quantity.dimension.described(),
                    quantity.dimension.unit_hint(text)
                ));
            };
            if !at.is_finite() {
                return fail(format!(
                    "{command}: `{key}`: `{}` is not a finite angle",
                    shown(text)
                ));
            }
            Ok(Given {
                value: at,
                written: at,
                expr: Some(Expr::new(text.clone())),
            })
        }
        _ => fail(format!(
            "{command}: `{key}` must be a number or an expression such as \"30 deg\""
        )),
    }
}

fn optional_angle(
    session: &Session,
    p: &Params,
    command: &str,
) -> Result<Option<Given>, CommandError> {
    match p.get("angle") {
        None => Ok(None),
        Some(value) => angle_value(session, command, "angle", value).map(Some),
    }
}

/// A point a shape is drawn about: coordinates, or a point that exists.
fn point_value(
    typed: &Typed<'_>,
    command: &str,
    key: &str,
    value: &Value,
) -> Result<PointArg, CommandError> {
    let point = PointArg::parse(typed, command, key, value)?;
    if let PointArg::Image(..) = point {
        return fail(format!(
            "{command}: `{key}` cannot be an image point of a pattern yet: give coordinates [x, y] or a point id"
        ));
    }
    Ok(point)
}

/// Whether a new point was written with an expression among its
/// coordinates.
fn written_with_expression(point: &PointArg) -> bool {
    matches!(point, PointArg::New(_, _, held) if *held != Held::default())
}

/// A new point given in plain numbers, held at them: the shape it belongs
/// to is held.
fn hold_at_numbers(point: &mut PointArg) {
    if let PointArg::New(x, y, held) = point
        && *held == Held::default()
    {
        *held = Held {
            x: Some(Expr::new(number_expr(*x))),
            y: Some(Expr::new(number_expr(*y))),
        };
    }
}

pub(crate) fn the_tolerance(session: &Session) -> Result<f64, CommandError> {
    let tolerance = session.document()?.history.current().tolerance.linear;
    // A document's tolerance is a positive number; were it not, only a
    // shape of no size at all would be refused.
    Ok(if tolerance.is_finite() && tolerance > 0.0 {
        tolerance
    } else {
        0.0
    })
}

// ---------------------------------------------------------------- drawing

fn invalid<T>(what: impl Into<String>) -> Result<T, SketchError> {
    Err(SketchError::Invalid(what.into()))
}

/// Where a point is: a new one where it is drawn, one that exists where
/// it is stored.
fn drawn_at(s: &Sketch, point: &PointArg) -> Result<Xy, SketchError> {
    match point {
        PointArg::New(x, y, _) => Ok((*x, *y)),
        PointArg::Existing(id) => s.point(*id),
        PointArg::Image(..) => invalid("an image point of a pattern cannot be used here yet"),
    }
}

/// The point's id, adding it when it is new; the constraints that hold
/// its expressions come later ([`pin`]), after those of the shape.
fn place(s: &mut Sketch, point: &PointArg) -> Result<EntityId, SketchError> {
    match point {
        PointArg::New(x, y, _) => s.add_point(*x, *y),
        PointArg::Existing(id) => s.point(*id).map(|_| *id),
        PointArg::Image(..) => invalid("an image point of a pattern cannot be used here yet"),
    }
}

/// Holds a new point at the expressions it was written with.
fn pin(
    s: &mut Sketch,
    point: &PointArg,
    id: EntityId,
    out: &mut Vec<ConstraintId>,
) -> Result<(), SketchError> {
    if let PointArg::New(_, _, held) = point {
        out.extend(held.pin(s, id)?);
    }
    Ok(())
}

pub(crate) fn new_point(s: &mut Sketch, at: (f64, f64)) -> Result<EntityId, SketchError> {
    if !(at.0.is_finite() && at.1.is_finite()) {
        return invalid("the shape is too large to draw: a point of it is beyond the numbers");
    }
    s.add_point(at.0, at.1)
}

fn add(
    s: &mut Sketch,
    out: &mut Vec<ConstraintId>,
    kind: ConstraintKind,
) -> Result<(), SketchError> {
    out.push(s.add_constraint(kind)?);
    Ok(())
}

/// The angle from line `a` to line `b`, counter-clockwise, each taken from
/// its start to its end.
///
/// The shapes are held by such angles rather than by tangency, parallels
/// and right angles, which leave which side a centre or a side is on
/// free: those have a mirror solution next to the shape (a corner whose
/// arc bites inward, a slot whose ends bulge in, a polygon folded over),
/// which a solve reaches when a value passes through zero or through what
/// cannot be (a radius of half a side or more), and every later solve
/// then starts there. An angle is signed: the mirror is no solution of it,
/// so a value that cannot be fails the sketch, nothing is stored, and the
/// next solve starts from the shape as it was (the review of 2026-12-08,
/// R1-1 to R1-3).
fn turn(a: EntityId, b: EntityId, value: &str) -> ConstraintKind {
    ConstraintKind::Angle {
        a,
        b,
        value: Expr::new(value),
    }
}

fn length_of(line: EntityId, value: Expr) -> ConstraintKind {
    ConstraintKind::Distance {
        a: line,
        b: None,
        direction: DistanceDirection::Direct,
        value,
    }
}

fn strings<T: ToString>(list: &[T]) -> Vec<String> {
    list.iter().map(ToString::to_string).collect()
}

// --------------------------------------------------------------- polyline

/// The corners of a `sketch.polyline` to draw, and the index of the one
/// left out: with `closed`, a last corner that repeats the first (the
/// same point, or new coordinates within `tolerance` of its place) is
/// left out, and the polyline closes on the first, as generators that
/// repeat the first point and set closed mean it. Two corners in a row
/// at one place (the closing pair too) are refused: their line would have
/// no length, and the sketch would fail only when a feature uses it.
pub(crate) fn polyline_corners<'a>(
    s: &Sketch,
    corners: &'a [PointArg],
    closed: bool,
    tolerance: f64,
) -> Result<(&'a [PointArg], Option<usize>), SketchError> {
    let same = |a: &PointArg, b: &PointArg| match (a, b) {
        (PointArg::Existing(p), PointArg::Existing(q)) => p == q,
        (PointArg::Image(of, at), PointArg::Image(of2, at2)) => of == of2 && at == at2,
        _ => false,
    };
    let near = |a: &PointArg, b: &PointArg| match (a.drawn(s), b.drawn(s)) {
        (Some(p), Some(q)) => {
            let gap = (p.0 - q.0).phypot(p.1 - q.1);
            gap.is_finite() && gap <= tolerance
        }
        _ => false,
    };
    let mut kept = corners;
    let mut left_out = None;
    if let (true, Some(first), Some((last, rest))) = (closed, corners.first(), corners.split_last())
        && !rest.is_empty()
        && (same(first, last) || (matches!(last, PointArg::New(..)) && near(first, last)))
    {
        kept = rest;
        left_out = Some(rest.len());
    }
    if closed && kept.len() < 3 {
        return invalid(format!(
            "a closed polyline needs at least 3 points at different places, got {}{}",
            kept.len(),
            if left_out.is_some() {
                " once the last, which repeats the first, is left out"
            } else {
                ""
            }
        ));
    }
    // Each corner with the next, and with `closed` the last with the
    // first.
    let count = kept.len();
    let lines = if closed {
        count
    } else {
        count.saturating_sub(1)
    };
    for (i, (a, b)) in kept
        .iter()
        .zip(kept.iter().cycle().skip(1))
        .enumerate()
        .take(lines)
    {
        let j = if i + 1 == count { 0 } else { i + 1 };
        if !same(a, b) && near(a, b) {
            return invalid(format!(
                "points[{i}] and points[{j}] are at one place, so the line between them would have no length; leave one of them out"
            ));
        }
    }
    Ok((kept, left_out))
}

// ------------------------------------------------------------------- slot

enum SlotAt {
    /// The centres of its two ends.
    Ends(PointArg, PointArg),
    /// Its middle, the length between the centres of its ends and its
    /// angle.
    Middle {
        center: PointArg,
        length: Given,
        angle: Option<Given>,
    },
}

struct Slot {
    at: SlotAt,
    width: Given,
    held: bool,
    construction: bool,
    tolerance: f64,
}

/// A slot held by two written centres, as the held slot by its middle
/// whose ends are at those centres (the review of 2026-12-08, round
/// three): its middle half way between them, its length the distance
/// between them and its angle the way from the first to the second, each
/// an expression of the centres as written. Every hold is then the slot's
/// own, so an edit of one moves the slot, and a second centre that passes
/// the first turns the slot round as a jump of its angle, which the
/// signed shape takes in one solve. (Placed outright instead, each point
/// at an expression of its own, the slot had holds that did not drive it:
/// a centre's or the width's hold edited, or deleted and given again,
/// left the slot as it was or pulled a point off it, with the sketch ok;
/// round two's R2-1, round three's p20.)
///
/// The coordinates are written in as they were given, with no unit
/// added (round four): when every one is a plain number they are bare, read
/// in the document's unit of the moment as a plain number held by itself
/// is, so `document.setUnit` with `keep: numbers` moves the slot as it
/// moves a plain corner of `sketch.rect`, and `keep: sizes` gives the
/// middle and the length the old unit (`atan2` is an angle whatever its
/// arguments); when every one is a length they are lengths. A plain `0`
/// is 0 in any unit and goes with either, written `0 mm` among lengths.
/// Plain numbers beside written lengths cannot be one expression that
/// keeps both readings (no term is the document's unit of the moment),
/// and holding such centres by themselves fails a return to drawable
/// values after their order changed (round five's p26: 10 of 52), so that
/// pair is refused, naming the terms and the two ways to write them; so
/// are coordinates whose expressions together are too long to keep.
/// `None` when a centre is given by id: the slot is then held by the
/// points it is given.
fn slot_middle(
    session: &Session,
    first: &PointArg,
    second: &PointArg,
) -> Result<Option<SlotAt>, CommandError> {
    const COMMAND: &str = "sketch.slot";
    let (PointArg::New(ax, ay, a), PointArg::New(bx, by, b)) = (first, second) else {
        return Ok(None);
    };
    let (Some(tax), Some(tay), Some(tbx), Some(tby)) = (&a.x, &a.y, &b.x, &b.y) else {
        return Ok(None);
    };
    let doc = session.document()?.history.current();
    let unit = doc.units.length.symbol();
    let values = doc
        .variable_table()
        .map_err(|e| CommandError::new(format!("{COMMAND}: {e}")))?
        .evaluate();
    // Each coordinate: written, a plain 0, or plain, with its value.
    let mut terms = Vec::with_capacity(4);
    for term in [tax, tay, tbx, tby] {
        let source = term.source();
        let quantity = values
            .evaluate(source)
            .map_err(|e| CommandError::new(format!("{COMMAND}: `{}`: {e}", shown(source))))?;
        let zero = source.trim().parse::<f64>().is_ok_and(|v| v == 0.0);
        let plain = quantity.dimension.is_dimensionless();
        terms.push((source, plain, zero));
    }
    let written = terms.iter().any(|&(_, plain, _)| !plain);
    let plain_numbers: Vec<&str> = terms
        .iter()
        .filter(|&&(_, plain, zero)| plain && !zero)
        .map(|&(source, ..)| source)
        .collect();
    if written && !plain_numbers.is_empty() {
        let lengths: Vec<String> = terms
            .iter()
            .filter(|&&(_, plain, _)| !plain)
            .map(|&(source, ..)| format!("`{}`", shown(source)))
            .collect();
        // Both ways out, with the person's values: every coordinate as
        // the number it is now, or every plain one with the unit.
        let mut as_numbers = Vec::with_capacity(4);
        let mut as_lengths = Vec::with_capacity(4);
        for (&(source, plain, zero), at) in terms.iter().zip([*ax, *ay, *bx, *by]) {
            // The number as it reads back to the same place exactly (the
            // shortest form of it), in any unit (round six: nine digits of
            // 20 mm in inches missed by 2e-10).
            as_numbers.push(if plain {
                shown(source)
            } else {
                number_expr(at)
            });
            as_lengths.push(if !plain {
                format!("\"{}\"", shown(source))
            } else if zero {
                "0".to_string()
            } else {
                format!("\"{} {unit}\"", shown(source))
            });
        }
        let pair = |v: &[String]| match v {
            [a, b, c, d] => format!("[[{a}, {b}], [{c}, {d}]]"),
            _ => String::new(),
        };
        let (as_numbers, as_lengths) = (pair(&as_numbers), pair(&as_lengths));
        return fail(format!(
            "{COMMAND}: `centers` mixes plain numbers ({}) with written lengths ({}): a plain number is read in the document's unit as it is when read, a length keeps its size, and the slot is held by an expression of all four. Write every coordinate as a number, {as_numbers}, or every one as a length, {as_lengths} (a plain 0 is 0 in any unit and goes with either)",
            plain_numbers
                .iter()
                .map(|n| format!("`{}`", shown(n)))
                .collect::<Vec<_>>()
                .join(", "),
            lengths.join(", ")
        ));
    }
    let [tax, tay, tbx, tby] = [0, 1, 2, 3].map(|i| match terms.get(i) {
        Some(&(_, true, true)) if written => format!("(0 {unit})"),
        Some(&(source, ..)) => format!("({source})"),
        None => String::new(),
    });
    let (dx, dy) = (format!("{tbx} - {tax}"), format!("{tby} - {tay}"));
    let sources = [
        format!("({tax} + {tbx}) / 2"),
        format!("({tay} + {tby}) / 2"),
        format!("hypot({dx}, {dy})"),
        format!("atan2({dy}, {dx})"),
    ];
    if sources
        .iter()
        .any(|e| e.len() > craft3d_expr::MAX_SOURCE_LEN)
    {
        return fail(format!(
            "{COMMAND}: the centres' coordinates are too long together to hold the slot by them (its middle, length and angle are written from all four, at most {} characters each): give each coordinate a variable of its own",
            craft3d_expr::MAX_SOURCE_LEN
        ));
    }
    let [mx, my, length, angle] = sources;
    let (along, across) = (bx - ax, by - ay);
    let distance = along.phypot(across);
    let way = across.patan2(along);
    let given = |value: f64, source: String| Given {
        value,
        written: value,
        expr: Some(Expr::new(source)),
    };
    Ok(Some(SlotAt::Middle {
        center: PointArg::New(
            (ax + bx) / 2.0,
            (ay + by) / 2.0,
            Held {
                x: Some(Expr::new(mx)),
                y: Some(Expr::new(my)),
            },
        ),
        length: given(distance, length),
        angle: Some(given(way, angle)),
    }))
}

struct SlotMade {
    points: Vec<EntityId>,
    centers: Vec<EntityId>,
    lines: Vec<EntityId>,
    arcs: Vec<EntityId>,
    center: Option<EntityId>,
    construction: Vec<EntityId>,
    constraints: Vec<ConstraintId>,
}

fn build_slot(s: &mut Sketch, slot: &Slot) -> Result<SlotMade, SketchError> {
    let tolerance = slot.tolerance;
    // The centres of the two ends, where they are, and the middle with
    // the form that gives one.
    let (middle, (c1, c2), (a, b)) = match &slot.at {
        SlotAt::Ends(first, second) => {
            let at = (drawn_at(s, first)?, drawn_at(s, second)?);
            let c1 = place(s, first)?;
            let c2 = place(s, second)?;
            if c1 == c2 {
                return invalid(format!(
                    "both centres are {c1}: a slot runs between two points"
                ));
            }
            (None, (c1, c2), at)
        }
        SlotAt::Middle {
            center,
            length,
            angle,
        } => {
            let m = drawn_at(s, center)?;
            let (sin, cos) = angle.as_ref().map_or((0.0, 1.0), |g| g.value.psin_cos());
            let half = length.value / 2.0;
            let a = (m.0 - half * cos, m.1 - half * sin);
            let b = (m.0 + half * cos, m.1 + half * sin);
            let middle = place(s, center)?;
            let c1 = new_point(s, a)?;
            let c2 = new_point(s, b)?;
            (Some((middle, m)), (c1, c2), (a, b))
        }
    };
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let length = dx.phypot(dy);
    if !(length.is_finite() && length > tolerance) {
        return invalid(if length.is_finite() {
            format!(
                "the centres are {length} apart, not more than the document's tolerance ({tolerance}): a slot needs its two centres apart (for a round hole, draw a circle)"
            )
        } else {
            "the centres are too far apart to draw".to_string()
        });
    }
    // Half the width across the slot, to the left of the way from the
    // first centre to the second.
    let r = slot.width.value / 2.0;
    let (nx, ny) = (-dy / length * r, dx / length * r);
    let p1 = new_point(s, (a.0 - nx, a.1 - ny))?;
    let p2 = new_point(s, (b.0 - nx, b.1 - ny))?;
    let p3 = new_point(s, (b.0 + nx, b.1 + ny))?;
    let p4 = new_point(s, (a.0 + nx, a.1 + ny))?;
    let line1 = s.add_line(p1, p2, slot.construction)?;
    let line2 = s.add_line(p3, p4, slot.construction)?;
    // Counter-clockwise from start to end, each round the outside of its
    // end.
    let arc1 = s.add_arc(c1, p4, p1, slot.construction)?;
    let arc2 = s.add_arc(c2, p2, p3, slot.construction)?;
    let axis = s.add_line(c1, c2, true)?;
    let mut construction = vec![axis];
    let reference = match (&slot.at, middle) {
        (SlotAt::Middle { angle: Some(_), .. }, Some((m, at))) => {
            let h = new_point(s, (at.0 - length, at.1))?;
            let line = s.add_line(h, m, true)?;
            construction.push(line);
            Some(line)
        }
        _ => None,
    };
    // The chord of each end, from the end of one side to the start of the
    // other: square to the centre line, signed, so that each end bulges
    // outward (`signed`).
    let chord1 = s.add_line(p4, p1, true)?;
    let chord2 = s.add_line(p2, p3, true)?;
    construction.extend([chord1, chord2]);

    let mut constraints = Vec::new();
    // Its shape: the first side tangent to both ends where it meets them,
    // the chords of the ends square to the centre line, turned the way
    // that puts the first side on the right of the way from the first
    // centre to the second, and the ends equal.
    for end in [arc1, arc2] {
        add(
            s,
            &mut constraints,
            ConstraintKind::Tangent { a: line1, b: end },
        )?;
    }
    add(s, &mut constraints, turn(axis, chord1, "-90 deg"))?;
    add(s, &mut constraints, turn(axis, chord2, "90 deg"))?;
    add(
        s,
        &mut constraints,
        ConstraintKind::Equal { a: arc1, b: arc2 },
    )?;
    if let Some((m, _)) = middle {
        add(
            s,
            &mut constraints,
            ConstraintKind::Midpoint {
                point: m,
                line: axis,
            },
        )?;
        match reference {
            None => add(
                s,
                &mut constraints,
                ConstraintKind::Horizontal { a: axis, b: None },
            )?,
            Some(line) => {
                add(
                    s,
                    &mut constraints,
                    ConstraintKind::Horizontal { a: line, b: None },
                )?;
                add(
                    s,
                    &mut constraints,
                    ConstraintKind::Equal { a: line, b: axis },
                )?;
            }
        }
    }
    // What holds it, once it is held.
    if slot.held {
        match &slot.at {
            SlotAt::Ends(first, second) => {
                pin(s, first, c1, &mut constraints)?;
                pin(s, second, c2, &mut constraints)?;
            }
            SlotAt::Middle { center, length, .. } => {
                if let Some((m, _)) = middle {
                    pin(s, center, m, &mut constraints)?;
                }
                add(s, &mut constraints, length_of(axis, length.held()))?;
            }
        }
        add(
            s,
            &mut constraints,
            ConstraintKind::Diameter {
                curve: arc1,
                value: slot.width.held(),
            },
        )?;
        if let (
            SlotAt::Middle {
                angle: Some(angle), ..
            },
            Some(line),
        ) = (&slot.at, reference)
        {
            add(
                s,
                &mut constraints,
                ConstraintKind::Angle {
                    a: line,
                    b: axis,
                    value: angle.held(),
                },
            )?;
        }
    }
    Ok(SlotMade {
        points: vec![p1, p2, p3, p4],
        centers: vec![c1, c2],
        lines: vec![line1, line2],
        arcs: vec![arc1, arc2],
        center: middle.map(|(m, _)| m),
        construction,
        constraints,
    })
}

fn sketch_slot(session: &mut Session, params: &Value) -> Run {
    const COMMAND: &str = "sketch.slot";
    let p = Params::new(
        COMMAND,
        params,
        &[
            "sketch",
            "centers",
            "center",
            "length",
            "angle",
            "width",
            "construction",
        ],
    )?;
    let id = sketch_ref(session, &p, COMMAND)?;
    let tolerance = the_tolerance(session)?;
    let typed = session.typed();
    let width = match p.get("width") {
        Some(value) => length_value(&typed, COMMAND, "width", value)?,
        None => {
            return fail(format!(
                "{COMMAND}: missing parameter `width`: the width of the slot, across its sides"
            ));
        }
    };
    if width.value <= tolerance {
        return fail(format!(
            "{COMMAND}: `width` must be more than the document's tolerance ({tolerance}), got {}",
            said(width.value)
        ));
    }
    let mut at = match (p.get("centers"), p.get("center")) {
        (Some(_), Some(_)) => {
            return fail(format!(
                "{COMMAND}: give `centers` (the centres of both ends) or `center` with `length` (the middle), not both"
            ));
        }
        (Some(value), None) => {
            for key in ["length", "angle"] {
                if p.get(key).is_some() {
                    return fail(format!(
                        "{COMMAND}: `{key}` goes with `center`; a slot given by `centers` runs from one centre to the other"
                    ));
                }
            }
            let Some([first, second]) = value.as_array().map(Vec::as_slice) else {
                return fail(format!(
                    "{COMMAND}: `centers` must be two points, the centres of the slot's ends: [[x, y], [x, y]] or point ids"
                ));
            };
            SlotAt::Ends(
                point_value(&typed, COMMAND, "centers", first)?,
                point_value(&typed, COMMAND, "centers", second)?,
            )
        }
        (None, Some(value)) => {
            let center = point_value(&typed, COMMAND, "center", value)?;
            let Some(length) = p.get("length") else {
                return fail(format!(
                    "{COMMAND}: `center` needs `length`: the distance from the centre of one end to the centre of the other"
                ));
            };
            let length = length_value(&typed, COMMAND, "length", length)?;
            if length.value <= tolerance {
                return fail(format!(
                    "{COMMAND}: `length` must be more than the document's tolerance ({tolerance}), got {} (for a round hole, draw a circle)",
                    said(length.value)
                ));
            }
            SlotAt::Middle {
                center,
                length,
                angle: optional_angle(session, &p, COMMAND)?,
            }
        }
        (None, None) => {
            return fail(format!(
                "{COMMAND}: give `centers` (the centres of the slot's two ends) or `center` with `length` (its middle and the distance between the centres)"
            ));
        }
    };
    let construction = p.bool("construction")?.unwrap_or(false);
    let held = width.expr.is_some()
        || match &at {
            SlotAt::Ends(first, second) => {
                written_with_expression(first) || written_with_expression(second)
            }
            SlotAt::Middle {
                center,
                length,
                angle,
            } => {
                written_with_expression(center)
                    || length.expr.is_some()
                    || angle.as_ref().is_some_and(|g| g.expr.is_some())
            }
        };
    if held {
        match &mut at {
            SlotAt::Ends(first, second) => {
                hold_at_numbers(first);
                hold_at_numbers(second);
            }
            SlotAt::Middle { center, .. } => hold_at_numbers(center),
        }
    }
    // Held by two written centres: held by its middle, length and angle
    // written from them (`slot_middle`).
    if held
        && let SlotAt::Ends(first, second) = &at
        && let Some(middle) = slot_middle(session, first, second)?
    {
        at = middle;
    }
    let slot = Slot {
        at,
        width,
        held,
        construction,
        tolerance,
    };
    let before = failing(session)?;
    let made = change(session, COMMAND, "Add slot", id, |s| build_slot(s, &slot))?;
    let mut own = Map::new();
    own.insert("points".into(), ids(&made.points).into());
    own.insert("centers".into(), ids(&made.centers).into());
    own.insert("lines".into(), ids(&made.lines).into());
    own.insert("arcs".into(), ids(&made.arcs).into());
    if let Some(center) = made.center {
        own.insert("center".into(), center.to_string().into());
    }
    own.insert("construction".into(), ids(&made.construction).into());
    own.insert("constraints".into(), strings(&made.constraints).into());
    sketch_result(session, id, Some(&before), Value::Object(own))
}

// ---------------------------------------------------------------- polygon

struct Polygon {
    center: PointArg,
    sides: u32,
    size: Given,
    /// The size is across the flats, not the radius through the corners.
    across: bool,
    angle: Option<Given>,
    held: bool,
    construction: bool,
    tolerance: f64,
}

struct PolygonMade {
    center: EntityId,
    points: Vec<EntityId>,
    lines: Vec<EntityId>,
    construction: Vec<EntityId>,
    constraints: Vec<ConstraintId>,
}

fn build_polygon(s: &mut Sketch, poly: &Polygon) -> Result<PolygonMade, SketchError> {
    let c = drawn_at(s, &poly.center)?;
    let n = f64::from(poly.sides);
    let half_turn = std::f64::consts::PI / n;
    let radius = if poly.across {
        poly.size.value / (2.0 * half_turn.pcos())
    } else {
        poly.size.value
    };
    let side = 2.0 * radius * half_turn.psin();
    if !(radius.is_finite() && side.is_finite()) {
        return invalid("the polygon is too large to draw");
    }
    if side <= poly.tolerance {
        return invalid(format!(
            "its sides would be {side} long, not more than the document's tolerance ({}): give a larger size or fewer sides",
            poly.tolerance
        ));
    }
    let center = place(s, &poly.center)?;
    let circle = s.add_circle(center, radius, true)?;
    let start = poly.angle.as_ref().map_or(0.0, |g| g.value);
    let mut points = Vec::new();
    for k in 0..poly.sides {
        let (sin, cos) = (start + 2.0 * half_turn * f64::from(k)).psin_cos();
        points.push(new_point(s, (c.0 + radius * cos, c.1 + radius * sin))?);
    }
    let mut lines = Vec::with_capacity(points.len());
    for (from, to) in points.iter().zip(points.iter().cycle().skip(1)) {
        lines.push(s.add_line(*from, *to, poly.construction)?);
    }
    let (Some(&first), Some(&first_side)) = (points.first(), lines.first()) else {
        return invalid("a polygon needs at least three sides");
    };
    let spoke = s.add_line(center, first, true)?;
    let mut construction = vec![circle, spoke];
    let inscribed = if poly.across {
        let inner = s.add_circle(center, radius * half_turn.pcos(), true)?;
        construction.push(inner);
        Some(inner)
    } else {
        None
    };
    let reference = if poly.angle.is_some() {
        let h = new_point(s, (c.0 - radius, c.1))?;
        let line = s.add_line(h, center, true)?;
        construction.push(line);
        Some((h, line))
    } else {
        None
    };

    let mut constraints = Vec::new();
    // Regular: each side as long as the next and turned from it by a
    // whole turn over the number of sides, counter-clockwise (`signed`),
    // side by side round the polygon but for the last two, which the
    // first ones close; then the circle through three corners. Ties of
    // neighbours alone still cost the solve the cube of the sides (the
    // factorisation takes every row against every row before it), which
    // `MAX_SIDES` bounds.
    let step = format!("360 deg / {}", poly.sides);
    for pair in lines.windows(2).take(lines.len().saturating_sub(2)) {
        if let &[this, next] = pair {
            add(
                s,
                &mut constraints,
                ConstraintKind::Equal { a: this, b: next },
            )?;
            add(s, &mut constraints, turn(this, next, &step))?;
        }
    }
    for &point in points.iter().take(3) {
        add(
            s,
            &mut constraints,
            ConstraintKind::PointOn {
                point,
                curve: circle,
            },
        )?;
    }
    if let Some(inner) = inscribed {
        add(
            s,
            &mut constraints,
            ConstraintKind::Tangent {
                a: first_side,
                b: inner,
            },
        )?;
    }
    match reference {
        None => add(
            s,
            &mut constraints,
            ConstraintKind::Horizontal { a: spoke, b: None },
        )?,
        Some((h, line)) => {
            add(
                s,
                &mut constraints,
                ConstraintKind::Horizontal { a: line, b: None },
            )?;
            add(
                s,
                &mut constraints,
                ConstraintKind::PointOn {
                    point: h,
                    curve: circle,
                },
            )?;
        }
    }
    if poly.held {
        pin(s, &poly.center, center, &mut constraints)?;
        let size = poly.size.held();
        let kind = match inscribed {
            Some(inner) => ConstraintKind::Diameter {
                curve: inner,
                value: size,
            },
            None => ConstraintKind::Radius {
                curve: circle,
                value: size,
            },
        };
        add(s, &mut constraints, kind)?;
        if let (Some(angle), Some((_, line))) = (&poly.angle, reference) {
            add(
                s,
                &mut constraints,
                ConstraintKind::Angle {
                    a: line,
                    b: spoke,
                    value: angle.held(),
                },
            )?;
        }
    }
    Ok(PolygonMade {
        center,
        points,
        lines,
        construction,
        constraints,
    })
}

fn sketch_polygon(session: &mut Session, params: &Value) -> Run {
    const COMMAND: &str = "sketch.polygon";
    let p = Params::new(
        COMMAND,
        params,
        &[
            "sketch",
            "center",
            "sides",
            "radius",
            "acrossFlats",
            "angle",
            "construction",
        ],
    )?;
    let id = sketch_ref(session, &p, COMMAND)?;
    let tolerance = the_tolerance(session)?;
    let typed = session.typed();
    let Some(value) = p.get("center") else {
        return fail(format!(
            "{COMMAND}: missing parameter `center`: the middle of the polygon, [x, y] or a point id"
        ));
    };
    let mut center = point_value(&typed, COMMAND, "center", value)?;
    let Some(given) = p.get("sides") else {
        return fail(format!(
            "{COMMAND}: missing parameter `sides`: how many sides, from 3 to {MAX_SIDES} (for more, a circle, or one side repeated round the centre with sketch.pattern)"
        ));
    };
    // A whole number written with a point (6.0, as a script that computes
    // it writes it) is that number (the review of 2026-12-08, R1-8).
    let whole = given.as_u64().or_else(|| {
        given
            .as_f64()
            .filter(|v| v.fract() == 0.0 && (0.0..=1e9).contains(v))
            .map(|v| v as u64)
    });
    let Some(sides) = whole
        .filter(|n| (3..=MAX_SIDES).contains(n))
        .and_then(|n| u32::try_from(n).ok())
    else {
        let shown: String = given.to_string().chars().take(40).collect();
        return fail(format!(
            "{COMMAND}: `sides` must be a whole number from 3 to {MAX_SIDES}, got {shown}; for more sides, draw a circle, or one side and repeat it round the centre with sketch.pattern (`angle` and `center`)"
        ));
    };
    let (size, across) = match (p.get("radius"), p.get("acrossFlats")) {
        (Some(value), None) => (length_value(&typed, COMMAND, "radius", value)?, false),
        (None, Some(value)) => (length_value(&typed, COMMAND, "acrossFlats", value)?, true),
        (Some(_), Some(_)) => {
            return fail(format!(
                "{COMMAND}: give `radius` (through the corners) or `acrossFlats` (the diameter of the circle the sides touch), not both"
            ));
        }
        (None, None) => {
            return fail(format!(
                "{COMMAND}: give its size: `radius` (of the circle through the corners) or `acrossFlats` (the diameter of the circle the sides touch)"
            ));
        }
    };
    let key = if across { "acrossFlats" } else { "radius" };
    if size.value <= tolerance {
        return fail(format!(
            "{COMMAND}: `{key}` must be more than the document's tolerance ({tolerance}), got {}",
            said(size.value)
        ));
    }
    let angle = optional_angle(session, &p, COMMAND)?;
    let construction = p.bool("construction")?.unwrap_or(false);
    let held = written_with_expression(&center)
        || size.expr.is_some()
        || angle.as_ref().is_some_and(|g| g.expr.is_some());
    if held {
        hold_at_numbers(&mut center);
    }
    let polygon = Polygon {
        center,
        sides,
        size,
        across,
        angle,
        held,
        construction,
        tolerance,
    };
    let before = failing(session)?;
    let made = change(session, COMMAND, "Add polygon", id, |s| {
        build_polygon(s, &polygon)
    })?;
    let own = json!({
        "center": made.center.to_string(),
        "points": ids(&made.points),
        "lines": ids(&made.lines),
        "construction": ids(&made.construction),
        "constraints": strings(&made.constraints),
    });
    sketch_result(session, id, Some(&before), own)
}

// ------------------------------------------------------------- rectangle

/// Whether a `sketch.rect` is one of the forms drawn here: given by its
/// centre, turned or rounded. A rectangle of two corners alone keeps the
/// way `sketch.rect` always drew it, and its answer.
pub(crate) fn rect_is_shaped(params: &Value) -> bool {
    params.as_object().is_some_and(|map| {
        RECT_SHAPED
            .iter()
            .any(|key| map.get(*key).is_some_and(|v| !v.is_null()))
    })
}

enum RectAt {
    /// Two opposite corners, the sides along the sketch's axes.
    Corners(PointArg, PointArg),
    Center {
        center: PointArg,
        width: Given,
        height: Given,
        angle: Option<Given>,
    },
}

struct Rect {
    at: RectAt,
    radius: Option<Given>,
    held: bool,
    construction: bool,
    tolerance: f64,
}

#[derive(Default)]
struct RectMade {
    points: Vec<EntityId>,
    lines: Vec<EntityId>,
    arcs: Vec<EntityId>,
    centers: Vec<EntityId>,
    center: Option<EntityId>,
    corners: Vec<EntityId>,
    construction: Vec<EntityId>,
    constraints: Vec<ConstraintId>,
}

/// The lines from each point to the next, the last back to the first.
fn ring(
    s: &mut Sketch,
    points: &[EntityId],
    construction: bool,
) -> Result<Vec<EntityId>, SketchError> {
    let mut lines = Vec::with_capacity(points.len());
    for (from, to) in points.iter().zip(points.iter().cycle().skip(1)) {
        lines.push(s.add_line(*from, *to, construction)?);
    }
    Ok(lines)
}

/// Four sides kept a rectangle: each turned from the one before by a
/// quarter turn counter-clockwise (`signed`), and the first along the
/// sketch's x axis when level.
fn rectangular(
    s: &mut Sketch,
    out: &mut Vec<ConstraintId>,
    sides: [EntityId; 4],
    level: bool,
) -> Result<(), SketchError> {
    let [l1, l2, l3, l4] = sides;
    if level {
        add(s, out, ConstraintKind::Horizontal { a: l1, b: None })?;
    }
    add(s, out, turn(l1, l2, "90 deg"))?;
    add(s, out, turn(l2, l3, "90 deg"))?;
    add(s, out, turn(l3, l4, "90 deg"))?;
    Ok(())
}

/// Where the point `id` is stored.
fn drawn_at_point(s: &Sketch, id: EntityId) -> Result<Xy, SketchError> {
    match s.entity(id)?.geometry {
        craft3d_doc::Geometry::Point { x, y } => Ok((x, y)),
        _ => invalid(format!("{id} is not a point")),
    }
}

fn four(list: &[EntityId]) -> Result<[EntityId; 4], SketchError> {
    match list {
        &[a, b, c, d] => Ok([a, b, c, d]),
        _ => invalid("a rectangle has four sides"),
    }
}

fn build_rect(s: &mut Sketch, rect: &Rect) -> Result<RectMade, SketchError> {
    let tolerance = rect.tolerance;
    // In its own axes: its middle, half its width and height, its turn.
    let (m, a, b, angle) = match &rect.at {
        RectAt::Corners(from, to) => {
            let (f, t) = (drawn_at(s, from)?, drawn_at(s, to)?);
            let (w, h) = ((t.0 - f.0).abs(), (t.1 - f.1).abs());
            if !(w > tolerance && h > tolerance && w.is_finite() && h.is_finite()) {
                return invalid(format!(
                    "the corners are drawn {w} apart along x and {h} along y; a rectangle needs both"
                ));
            }
            (
                ((f.0 + t.0) / 2.0, (f.1 + t.1) / 2.0),
                w / 2.0,
                h / 2.0,
                None,
            )
        }
        RectAt::Center {
            center,
            width,
            height,
            angle,
        } => (
            drawn_at(s, center)?,
            width.value / 2.0,
            height.value / 2.0,
            angle.as_ref(),
        ),
    };
    if let Some(radius) = &rect.radius {
        let r = radius.value;
        if !(2.0 * (a - r) > tolerance && 2.0 * (b - r) > tolerance) {
            return invalid(format!(
                "a corner radius of {r} does not fit a rectangle of {} by {}: it must be less than half its shorter side, {}",
                2.0 * a,
                2.0 * b,
                a.min(b)
            ));
        }
    }
    let level = angle.is_none();
    let (sin, cos) = angle.map_or((0.0, 1.0), |g| g.value.psin_cos());
    // A place given in the rectangle's own axes.
    let at = |x: f64, y: f64| (m.0 + x * cos - y * sin, m.1 + x * sin + y * cos);
    let mut made = RectMade::default();
    let mut constraints = Vec::new();
    match &rect.at {
        RectAt::Corners(from, to) => {
            let f = place(s, from)?;
            let t = place(s, to)?;
            if f == t {
                return invalid("`from` and `to` are the same point");
            }
            made.corners = vec![f, t];
        }
        RectAt::Center { center, .. } => made.center = Some(place(s, center)?),
    }

    let Some(radius) = &rect.radius else {
        // Sharp corners, by the centre: the four corners, the sides, the
        // diagonal whose middle the centre holds.
        let Some(middle) = made.center else {
            return invalid(
                "a rectangle of two corners without a radius is drawn by sketch.rect itself",
            );
        };
        let mut points = Vec::with_capacity(4);
        for corner in [at(-a, -b), at(a, -b), at(a, b), at(-a, b)] {
            points.push(new_point(s, corner)?);
        }
        let lines = ring(s, &points, rect.construction)?;
        let [k1, _, k3, _] = four(&points)?;
        let sides = four(&lines)?;
        let [l1, l2, _, _] = sides;
        let diagonal = s.add_line(k1, k3, true)?;
        made.construction.push(diagonal);
        let reference = if level {
            None
        } else {
            let h = new_point(s, (m.0 - 2.0 * a, m.1))?;
            let line = s.add_line(h, middle, true)?;
            made.construction.push(line);
            Some(line)
        };
        rectangular(s, &mut constraints, sides, level)?;
        add(
            s,
            &mut constraints,
            ConstraintKind::Midpoint {
                point: middle,
                line: diagonal,
            },
        )?;
        if let Some(line) = reference {
            add(
                s,
                &mut constraints,
                ConstraintKind::Horizontal { a: line, b: None },
            )?;
            add(
                s,
                &mut constraints,
                ConstraintKind::Equal { a: line, b: l1 },
            )?;
        }
        if let (
            true,
            RectAt::Center {
                center,
                width,
                height,
                angle,
            },
        ) = (rect.held, &rect.at)
        {
            pin(s, center, middle, &mut constraints)?;
            add(s, &mut constraints, length_of(l1, width.held()))?;
            add(s, &mut constraints, length_of(l2, height.held()))?;
            if let (Some(angle), Some(line)) = (angle, reference) {
                add(
                    s,
                    &mut constraints,
                    ConstraintKind::Angle {
                        a: line,
                        b: l1,
                        value: angle.held(),
                    },
                )?;
            }
        }
        made.points = points;
        made.lines = lines;
        made.constraints = constraints;
        return Ok(made);
    };

    // Rounded corners: the eight ends of the sides, counter-clockwise from
    // the start of the bottom one, and the centres of the four arcs, each
    // at the corner after the side of the same number.
    let r = radius.value;
    let mut points = Vec::with_capacity(8);
    for place_at in [
        at(-a + r, -b),
        at(a - r, -b),
        at(a, -b + r),
        at(a, b - r),
        at(a - r, b),
        at(-a + r, b),
        at(-a, b - r),
        at(-a, -b + r),
    ] {
        points.push(new_point(s, place_at)?);
    }
    let mut centers = Vec::with_capacity(4);
    for place_at in [
        at(a - r, -b + r),
        at(a - r, b - r),
        at(-a + r, b - r),
        at(-a + r, -b + r),
    ] {
        centers.push(new_point(s, place_at)?);
    }
    let ends = |i: usize| -> Result<(EntityId, EntityId, EntityId), SketchError> {
        match (
            points.get(2 * i),
            points.get(2 * i + 1),
            points.get((2 * i + 2) % 8),
        ) {
            (Some(&start), Some(&end), Some(&next)) => Ok((start, end, next)),
            _ => invalid("a rounded rectangle has eight points"),
        }
    };
    let mut lines = Vec::with_capacity(4);
    for i in 0..4 {
        let (start, end, _) = ends(i)?;
        lines.push(s.add_line(start, end, rect.construction)?);
    }
    let mut arcs = Vec::with_capacity(4);
    for (i, &centre) in centers.iter().enumerate() {
        let (_, end, next) = ends(i)?;
        arcs.push(s.add_arc(centre, end, next, rect.construction)?);
    }
    let sides = four(&lines)?;
    let [l1, l2, l3, l4] = sides;
    let [arc1, arc2, arc3, arc4] = four(&arcs)?;
    let [_, q2, _, q4] = four(&centers)?;
    let diagonal = match made.center {
        Some(_) => {
            let line = s.add_line(q4, q2, true)?;
            made.construction.push(line);
            Some(line)
        }
        None => None,
    };
    let reference = match (made.center, level) {
        (Some(middle), false) => {
            let h = new_point(s, (m.0 - 2.0 * (a - r), m.1))?;
            let line = s.add_line(h, middle, true)?;
            made.construction.push(line);
            Some(line)
        }
        _ => None,
    };
    // The chord of each corner's arc, from the end of the side before it
    // to the start of the side after it.
    let mut chords = Vec::with_capacity(4);
    for i in 0..4 {
        let (_, end, next) = ends(i)?;
        let chord = s.add_line(end, next, true)?;
        made.construction.push(chord);
        chords.push(chord);
    }
    let [ch1, ch2, ch3, ch4] = four(&chords)?;

    // Its shape: each side tangent to the arc after it, that arc's chord
    // turned from the side by an eighth of a turn counter-clockwise
    // (`turn`: the arc rounds the corner on its inside, a quarter turn),
    // the arcs equal, the sides a rectangle.
    for (line, arc, chord) in [
        (l1, arc1, ch1),
        (l2, arc2, ch2),
        (l3, arc3, ch3),
        (l4, arc4, ch4),
    ] {
        add(
            s,
            &mut constraints,
            ConstraintKind::Tangent { a: line, b: arc },
        )?;
        add(s, &mut constraints, turn(line, chord, "45 deg"))?;
    }
    for other in [arc2, arc3, arc4] {
        add(
            s,
            &mut constraints,
            ConstraintKind::Equal { a: arc1, b: other },
        )?;
    }
    // By two corners the first side is held along the sketch's x axis
    // the way it is drawn, by a signed angle from the sketch's x axis
    // line (the construction line `sketch.mirror` makes for "x", taken
    // when the sketch has one), where `horizontal` would leave it free to
    // run either way: with that, the rectangle turned half round about
    // its middle (`to` left of and below `from`) satisfied every tie, and
    // only the solve not reaching it kept a size below 0 from being
    // stored (0 of 720 tries; the review of the sketch corners,
    // 2026-12-09). The same row, signed: nothing redundant. The axis
    // line's own holds come last (`new_axis_ends`).
    let mut new_axis_ends = None;
    if matches!(rect.at, RectAt::Corners(..)) {
        let x = (1.0, 0.0);
        let (axis, forward) = match crate::sketch_mirror_cmds::axis_line(s, x, 0.0) {
            Some((axis, from, to)) => {
                (axis, drawn_at_point(s, to)?.0 >= drawn_at_point(s, from)?.0)
            }
            None => {
                let (axis, ends) = crate::sketch_mirror_cmds::bare_axis(s, x, 2.0 * a)?;
                made.construction.push(axis);
                new_axis_ends = Some(ends);
                (axis, true)
            }
        };
        let way = if forward { "0 deg" } else { "180 deg" };
        add(s, &mut constraints, turn(axis, l1, way))?;
        rectangular(s, &mut constraints, sides, false)?;
    } else {
        rectangular(s, &mut constraints, sides, level)?;
    }
    match (&rect.at, made.center, diagonal) {
        (RectAt::Corners(from, to), _, _) => {
            // Each given corner on the two sides that meet there.
            let (f, t) = (drawn_at(s, from)?, drawn_at(s, to)?);
            let corner = |p: Xy| match (p.0 > m.0, p.1 > m.1) {
                (false, false) => (l4, l1),
                (true, false) => (l1, l2),
                (true, true) => (l2, l3),
                (false, true) => (l3, l4),
            };
            for (point, at_corner) in made.corners.clone().into_iter().zip([f, t]) {
                let (before, after) = corner(at_corner);
                for line in [before, after] {
                    add(
                        s,
                        &mut constraints,
                        ConstraintKind::PointOn { point, curve: line },
                    )?;
                }
            }
        }
        (RectAt::Center { .. }, Some(middle), Some(line)) => {
            add(
                s,
                &mut constraints,
                ConstraintKind::Midpoint {
                    point: middle,
                    line,
                },
            )?;
            if let Some(line) = reference {
                add(
                    s,
                    &mut constraints,
                    ConstraintKind::Horizontal { a: line, b: None },
                )?;
                add(
                    s,
                    &mut constraints,
                    ConstraintKind::Equal { a: line, b: l1 },
                )?;
            }
        }
        _ => return invalid("a rectangle by its centre has a centre point"),
    }
    if rect.held {
        match (&rect.at, made.center) {
            (RectAt::Corners(from, to), _) => {
                if let [f, t] = made.corners.as_slice() {
                    let (f, t) = (*f, *t);
                    pin(s, from, f, &mut constraints)?;
                    pin(s, to, t, &mut constraints)?;
                }
            }
            (
                RectAt::Center {
                    center,
                    width,
                    height,
                    angle,
                },
                Some(middle),
            ) => {
                pin(s, center, middle, &mut constraints)?;
                // The width from the left side to the right one, the
                // height from the bottom to the top: the sides' own
                // lengths are shorter by the corners.
                let (Some(&left), Some(&bottom)) = (points.get(6), points.first()) else {
                    return invalid("a rounded rectangle has eight points");
                };
                add(
                    s,
                    &mut constraints,
                    ConstraintKind::Distance {
                        a: left,
                        b: Some(l2),
                        direction: DistanceDirection::Direct,
                        value: width.held(),
                    },
                )?;
                add(
                    s,
                    &mut constraints,
                    ConstraintKind::Distance {
                        a: bottom,
                        b: Some(l3),
                        direction: DistanceDirection::Direct,
                        value: height.held(),
                    },
                )?;
                if let (Some(angle), Some(line)) = (angle, reference) {
                    add(
                        s,
                        &mut constraints,
                        ConstraintKind::Angle {
                            a: line,
                            b: l1,
                            value: angle.held(),
                        },
                    )?;
                }
            }
            _ => return invalid("a rectangle by its centre has a centre point"),
        }
        add(
            s,
            &mut constraints,
            ConstraintKind::Radius {
                curve: arc1,
                value: radius.held(),
            },
        )?;
    }
    if let Some(ends) = new_axis_ends {
        crate::sketch_mirror_cmds::hold_axis(s, ends, &mut constraints)?;
    }
    made.points = points;
    made.lines = lines;
    made.arcs = arcs;
    made.centers = centers;
    made.constraints = constraints;
    Ok(made)
}

/// `sketch.rect` by its centre and size, turned, or with rounded corners
/// ([`rect_is_shaped`]).
pub(crate) fn sketch_rect_shaped(session: &mut Session, params: &Value) -> Run {
    const COMMAND: &str = "sketch.rect";
    let p = Params::new(COMMAND, params, RECT_KEYS)?;
    let id = sketch_ref(session, &p, COMMAND)?;
    let tolerance = the_tolerance(session)?;
    let typed = session.typed();
    let radius = match p.get("radius") {
        None => None,
        Some(value) => {
            let radius = length_value(&typed, COMMAND, "radius", value)?;
            if radius.value <= 0.0 {
                return fail(format!(
                    "{COMMAND}: `radius` rounds the corners and must be positive, got {}; leave it out for sharp corners",
                    said(radius.value)
                ));
            }
            Some(radius)
        }
    };
    let angle = optional_angle(session, &p, COMMAND)?;
    let by_corners = p.get("from").is_some() || p.get("to").is_some();
    let by_center = p.get("center").is_some() || p.get("size").is_some();
    let mut at = match (by_corners, by_center) {
        (true, true) => {
            return fail(format!(
                "{COMMAND}: give `from` and `to` (two opposite corners) or `center` and `size`, not both"
            ));
        }
        (true, false) => {
            if angle.is_some() {
                return fail(format!(
                    "{COMMAND}: `angle` turns a rectangle given by its `center` and `size`; give those instead of `from` and `to`"
                ));
            }
            let from = p.get("from").ok_or_else(|| p.missing("from"))?;
            let to = p.get("to").ok_or_else(|| p.missing("to"))?;
            RectAt::Corners(
                point_value(&typed, COMMAND, "from", from)?,
                point_value(&typed, COMMAND, "to", to)?,
            )
        }
        (false, true) => {
            let Some(center) = p.get("center") else {
                return fail(format!(
                    "{COMMAND}: `size` needs `center`: the middle of the rectangle, [x, y] or a point id"
                ));
            };
            let Some(size) = p.get("size") else {
                return fail(format!("{COMMAND}: `center` needs `size`: [width, height]"));
            };
            let Some([width, height]) = size.as_array().map(Vec::as_slice) else {
                return fail(format!(
                    "{COMMAND}: `size` must be [width, height]: two numbers or expressions"
                ));
            };
            let width = length_value(&typed, COMMAND, "size", width)?;
            let height = length_value(&typed, COMMAND, "size", height)?;
            if !(width.value > tolerance && height.value > tolerance) {
                return fail(format!(
                    "{COMMAND}: `size` must be a width and a height more than the document's tolerance ({tolerance}), got {} by {}",
                    said(width.value),
                    said(height.value)
                ));
            }
            RectAt::Center {
                center: point_value(&typed, COMMAND, "center", center)?,
                width,
                height,
                angle,
            }
        }
        (false, false) => {
            return fail(format!(
                "{COMMAND}: give `from` and `to` (two opposite corners), or `center` and `size`"
            ));
        }
    };
    let construction = p.bool("construction")?.unwrap_or(false);
    let held = radius.as_ref().is_some_and(|g| g.expr.is_some())
        || match &at {
            RectAt::Corners(from, to) => {
                written_with_expression(from) || written_with_expression(to)
            }
            RectAt::Center {
                center,
                width,
                height,
                angle,
            } => {
                written_with_expression(center)
                    || width.expr.is_some()
                    || height.expr.is_some()
                    || angle.as_ref().is_some_and(|g| g.expr.is_some())
            }
        };
    if held {
        match &mut at {
            RectAt::Corners(from, to) => {
                hold_at_numbers(from);
                hold_at_numbers(to);
            }
            RectAt::Center { center, .. } => hold_at_numbers(center),
        }
    }
    let rect = Rect {
        at,
        radius,
        held,
        construction,
        tolerance,
    };
    let before = failing(session)?;
    let made = change(session, COMMAND, "Add rectangle", id, |s| {
        build_rect(s, &rect)
    })?;
    let mut own = Map::new();
    own.insert("points".into(), ids(&made.points).into());
    own.insert("lines".into(), ids(&made.lines).into());
    if !made.arcs.is_empty() {
        own.insert("arcs".into(), ids(&made.arcs).into());
        own.insert("centers".into(), ids(&made.centers).into());
    }
    if let Some(center) = made.center {
        own.insert("center".into(), center.to_string().into());
    }
    if !made.corners.is_empty() {
        own.insert("corners".into(), ids(&made.corners).into());
    }
    own.insert("construction".into(), ids(&made.construction).into());
    own.insert("constraints".into(), strings(&made.constraints).into());
    sketch_result(session, id, Some(&before), Value::Object(own))
}
