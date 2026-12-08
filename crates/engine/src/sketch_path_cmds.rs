//! `sketch.path`: a chain of lines and arcs through shared corners, drawn
//! by one command in one undo step.
//!
//! A driver that does not read responses cannot share a corner between a
//! line and an arc drawn by `sketch.line` and `sketch.arc`: the id of the
//! corner only comes back in the response. Here the corners are implied by
//! the order of the segments, so a slot, a rounded rectangle or a keyhole
//! is written from coordinates alone, and the profile detector sees one
//! closed loop.
//!
//! An arc is stored the way `sketch.arc` stores it: a centre point, and
//! counter-clockwise from its start to its end. A segment that is walked
//! clockwise is therefore stored with its two ends swapped; the corners it
//! shares with its neighbours are the same either way.

use crate::commands::{Run, fail, spec};
use crate::params::Params;
use crate::sketch_cmds::{
    EntityArg, Held, ImagePath, MAX_COORDINATE_EXPR, PointArg, change, held_coordinates, ids,
    number_expr, sketch_ref, sketch_result,
};
use crate::typed::Typed;
use crate::{CommandError, CommandSpec, Session};
use craft3d_doc::{
    ConstraintId, ConstraintKind, EntityId, Expr, FeatureId, FeatureKind, Sketch, SketchError,
};
use craft3d_math::Portable;
use serde_json::{Map, Value, json};

const COMMAND: &str = "sketch.path";

/// Most segments one `sketch.path` takes.
const MAX_PATH_SEGMENTS: usize = 1_000;

/// What a segment may hold.
const SEGMENT_KEYS: [&str; 8] = [
    "line",
    "arc",
    "center",
    "through",
    "radius",
    "large",
    "clockwise",
    "tangent",
];

pub(crate) static SPECS: &[CommandSpec] = &[
    // The keys of a segment are spelled out in the summary, not in the
    // params: `panic_hunt` reads every quoted word before a colon in the
    // params as a parameter of the command itself.
    spec!("sketch.path", "Sketch Path", r#"{"sketch": id or name, "start": point id or [x, y], "segments": [segment, ...], "closed": boolean = false, "construction": boolean = false}"#,
        "Adds a chain of lines and arcs in one undo step. Each segment runs from where the one before it ended (the first from start) to its own end, and consecutive segments share that corner point. The start and a line's end may be an image point of a pattern (e5[last]), as sketch.line takes one; an arc may not end on one. A segment is {\"line\": end}, {\"arc\": end, \"center\": point id or [x, y], \"clockwise\": boolean = false}, {\"arc\": end, \"through\": [x, y]}, {\"arc\": end, \"radius\": number or expr, \"large\": boolean = false, \"clockwise\": boolean = false} or {\"arc\": end, \"tangent\": true}. Coordinates [x, y] (of an end, a center or a through point) are numbers or expressions in the document's variables (\"-width / 2\"), a point written with an expression held there by x and y constraints as sketch.polyline holds its corners; once one corner (the start or a segment's end) is written with an expression, every corner given as plain numbers is held at them too, so only a path of plain numbers alone is a free drawing for the solver to move. An end is a point id, coordinates, or the word \"start\" for the path's own start point, which closes the loop with that segment; closed adds a straight line back to the start instead, and with closed a last end given as coordinates at the start's place (within the document's tolerance) closes on the start as \"start\" does, with a warning that says so. An arc is given by its center (walked counter-clockwise unless clockwise), by a point it passes through, by its radius (the shorter way round unless large; counter-clockwise unless clockwise), or by tangent alone: it then leaves in the direction the segment before it arrives. A through point written with an expression becomes a point of its own, kept on the arc's circle (pointOn) and held at its expressions: the arc keeps the way round it was drawn with, so after a large change of the variables that point can lie on the circle beyond the arc's ends, and the arc no longer passes through it (draw it so that it stays between them, or give the arc a center); a radius written as an expression is held by a radius constraint. \"tangent\": true on any segment, a line too, also adds a tangent constraint between it and the segment before it; on the first segment that is the last one, in a path that ends at its start. Returns points (the corners in order, the start first), entities (one per segment, entities[i] from points[i] to points[i+1], then the closing line), centers (the centre point of each entity, null for a line), through (when an arc has one: per entity likewise, the point made for a through point written with expressions, else null) and constraints (the tangent constraints added, and those that hold a radius or a through point written as expressions). An arc given by its center whose end is farther than the document's tolerance from the circle about that center through its start (an end rounded to a few decimals): when the end is given as coordinates and is off by at most 1 % of the radius, it is put on that circle, in its direction from the centre, so the start and the segments before it stay where they are; the result then has snapped, one entry per such segment: {\"segment\": i, \"given\": [x, y], \"end\": [x, y], \"moved\": distance}. Otherwise (an end that is a point id or \"start\", or one farther off) it is drawn as given, and the result has warnings: one line per such segment (segments[i]: ...) with the distance, what the solver does (it moves those of the start, the end and the centre that are not held, at expressions or, given by id, by x and y or fixed constraints, as little as it can until both ends are on one circle, and with them the segments that share those points, which can tilt a line before the arc; the warning names which) and where the end would have to be for the start to stay. When the start, the end and the centre are all held at expressions and are not on one circle, nothing written as an expression is moved: the path is stored as given, the sketch fails, and this answer's error says why in the path's words (document.check, document.inspect and sketch.inspect give the solver's reason, the constraint that conflicts) (segments[i]: the two distances from the centre, and what to change: the centre, an end, or the arc given by through, radius or tangent instead of center). A segment's value is its end itself, with an arc's other keys beside it ({\"arc\": [x, y], \"center\": [x, y]}, not {\"arc\": {\"center\": ...}}). Example, a slot 10 between the centres of its ends and 6 wide, walked clockwise from its top left corner, each arc clockwise so that the ends bulge out (sketch.slot draws the same in one step): {\"sketch\": \"S\", \"start\": [40, 13], \"segments\": [{\"line\": [50, 13]}, {\"arc\": [50, 7], \"center\": [50, 10], \"clockwise\": true}, {\"line\": [40, 7]}, {\"arc\": \"start\", \"center\": [40, 10], \"clockwise\": true}]}", doc: true, sketch_path),
];

type Xy = (f64, f64);

/// Where a segment ends.
#[derive(Clone)]
enum End {
    /// At the path's own start point.
    Start,
    Point(PointArg),
}

/// How a segment gets from the corner before it to its end.
#[derive(Clone)]
enum Shape {
    Line,
    Center {
        center: PointArg,
        clockwise: bool,
    },
    /// Through a point; written with expressions, the point is kept on
    /// the arc and held at them.
    Through(Xy, Held),
    Radius {
        radius: f64,
        /// The radius written as an expression: held by a radius
        /// constraint.
        held: Option<Expr>,
        large: bool,
        clockwise: bool,
    },
    /// Leaving in the direction the segment before it arrives.
    Tangent,
}

#[derive(Clone)]
struct Segment {
    end: End,
    shape: Shape,
    /// Add a tangent constraint with the segment before it.
    tangent: bool,
}

struct Path {
    start: PointArg,
    segments: Vec<Segment>,
    closed: bool,
    construction: bool,
    /// The document's linear tolerance: what counts as no length at all.
    tolerance: f64,
    /// Where the image points the path names lie (`e4[last]`), as the
    /// sketch solves before the edit: what a point's stored coordinates
    /// are for a point (`image_at`).
    images: Vec<(EntityId, ImagePath, Xy)>,
}

/// Where a point the path takes lies: a point's stored coordinates, an
/// image point's place as found before the edit.
fn point_of(s: &Sketch, path: &Path, arg: &PointArg, id: EntityId) -> Result<Xy, SketchError> {
    match arg {
        PointArg::Image(of, at) => path
            .images
            .iter()
            .find(|(o, p, _)| o == of && p == at)
            .map(|(_, _, xy)| *xy)
            .ok_or_else(|| SketchError::Invalid(format!("{of}[{at}]: where it lies is not known"))),
        _ => s.point(id),
    }
}

/// The image points a path names: its start, the segments' ends and the
/// arcs' centres.
fn image_args(path: &Path) -> Vec<(EntityId, ImagePath)> {
    let mut out = Vec::new();
    let mut take = |arg: &PointArg| {
        if let PointArg::Image(of, at) = arg
            && !out.contains(&(*of, *at))
        {
            out.push((*of, *at));
        }
    };
    take(&path.start);
    for segment in &path.segments {
        if let End::Point(arg) = &segment.end {
            take(arg);
        }
        if let Shape::Center { center, .. } = &segment.shape {
            take(center);
        }
    }
    out
}

/// Where the image point `of[at]` of the sketch `sketch` lies: its stored
/// place (with the points' stored coordinates) when it has one, else as
/// the sketch solves with it added, on a copy of the document (nothing
/// changes). A path needs its corners' places to draw arcs and tell a
/// segment of no length, which `sketch.line` does not.
fn image_at(
    session: &mut Session,
    sketch: FeatureId,
    of: EntityId,
    at: ImagePath,
) -> Result<Xy, CommandError> {
    EntityArg::Image(of, at).check_instance(session, sketch, COMMAND)?;
    let mut copy = (**session.document()?.history.current()).clone();
    let Some(FeatureKind::Sketch(drawn)) = copy
        .features
        .iter_mut()
        .find(|f| f.id == sketch)
        .map(|f| &mut f.kind)
    else {
        return fail(format!("{COMMAND}: {sketch} is not a sketch"));
    };
    let image = drawn
        .image_path(of, at.levels())
        .map_err(|e| CommandError::new(format!("{COMMAND}: sketch {sketch}: {e}")))?;
    if let Some(place) = drawn.image_places.iter().find(|p| p.entity == image) {
        return Ok((place.at[0], place.at[1]));
    }
    craft3d_regen::image_places_to_record(&copy, &mut craft3d_regen::RegenCache::default())
        .into_iter()
        .filter(|(feature, _)| *feature == sketch)
        .flat_map(|(_, places)| places)
        .find(|p| p.entity == image)
        .map(|p| (p.at[0], p.at[1]))
        .ok_or_else(|| {
            CommandError::new(format!(
                "{COMMAND}: where {of}[{at}] lies is not known: the sketch does not solve cleanly as it is; draw that segment with sketch.line"
            ))
        })
}

/// What the command made, in the order of the path.
struct Built {
    points: Vec<EntityId>,
    entities: Vec<EntityId>,
    centers: Vec<Option<EntityId>>,
    /// The point each arc was given to pass through, when it was written
    /// with expressions and so made a point of its own.
    through: Vec<Option<EntityId>>,
    constraints: Vec<ConstraintId>,
    /// What the solver will have to put right, one line per segment.
    warnings: Vec<String>,
    /// Why the sketch cannot solve, in the path's words: an arc given by
    /// its centre whose start, end and centre are all held at expressions
    /// and are not on one circle. The answer's error, when the sketch
    /// fails; one line per segment.
    failures: Vec<String>,
    /// The arc ends put on their circles: the segment and the snap.
    snapped: Vec<(usize, Snap)>,
}

// ---------------------------------------------------------------- parsing

fn shown(text: &str) -> String {
    text.chars().take(40).collect()
}

fn segment_bool(
    at: &str,
    map: &Map<String, Value>,
    key: &str,
) -> Result<Option<bool>, CommandError> {
    match map.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(Value::Bool(flag)) => Ok(Some(*flag)),
        Some(_) => fail(format!("{at}: `{key}` must be true or false")),
    }
}

fn parse_segment(typed: &Typed<'_>, index: usize, value: &Value) -> Result<Segment, CommandError> {
    let at = format!("{COMMAND}: segments[{index}]");
    let Value::Object(map) = value else {
        return fail(format!(
            "{at} must be an object such as {{\"line\": [x, y]}} or {{\"arc\": [x, y], \"center\": [x, y]}}"
        ));
    };
    if let Some(unknown) = map.keys().find(|k| !SEGMENT_KEYS.contains(&k.as_str())) {
        return fail(format!(
            "{at}: unknown key `{}`; a segment holds: {}",
            shown(unknown),
            SEGMENT_KEYS.join(", ")
        ));
    }
    // As in the parameters themselves, null counts as absent.
    let get = |key: &str| map.get(key).filter(|v| !v.is_null());
    let (key, is_arc, end) = match (get("line"), get("arc")) {
        (Some(end), None) => ("line", false, end),
        (None, Some(end)) => ("arc", true, end),
        (Some(_), Some(_)) => {
            return fail(format!(
                "{at} has both `line` and `arc`; a segment is one of them"
            ));
        }
        (None, None) => {
            return fail(format!(
                "{at} needs `line` or `arc` with the point it ends at"
            ));
        }
    };
    let end = match end {
        Value::String(word) if word == "start" => End::Start,
        Value::Array(_) | Value::Number(_) | Value::String(_) => End::Point(PointArg::parse(
            typed,
            COMMAND,
            &format!("segments[{index}].{key}"),
            end,
        )?),
        Value::Object(inner) => return fail(nested(typed, index, &at, key, inner, map)),
        _ => {
            return fail(format!(
                "{at}: `{key}` must be the point the segment ends at: a point id, coordinates [x, y] or \"start\""
            ));
        }
    };
    let tangent = segment_bool(&at, map, "tangent")?.unwrap_or(false);
    let large = segment_bool(&at, map, "large")?;
    let clockwise = segment_bool(&at, map, "clockwise")?;
    let (center, through, radius) = (get("center"), get("through"), get("radius"));

    if !is_arc {
        for (key, given) in [
            ("center", center.is_some()),
            ("through", through.is_some()),
            ("radius", radius.is_some()),
            ("large", large.is_some()),
            ("clockwise", clockwise.is_some()),
        ] {
            if given {
                return fail(format!("{at}: `{key}` belongs to an arc, not to a line"));
            }
        }
        return Ok(Segment {
            end,
            shape: Shape::Line,
            tangent,
        });
    }

    let shape = match (center, through, radius) {
        (Some(center), None, None) => Shape::Center {
            center: PointArg::parse(typed, COMMAND, &format!("segments[{index}].center"), center)?,
            clockwise: clockwise.unwrap_or(false),
        },
        (None, Some(through), None) => match held_coordinates(
            typed,
            COMMAND,
            &format!("segments[{index}].through"),
            through,
        )? {
            Some((x, y, held)) => Shape::Through((x, y), held),
            None => {
                return fail(format!(
                    "{at}: `through` must be coordinates [x, y]: two finite numbers, or expressions such as \"width / 2\""
                ));
            }
        },
        (None, None, Some(radius)) => {
            let (value, held) = match radius {
                Value::String(text) => {
                    if text.chars().count() > MAX_COORDINATE_EXPR {
                        return fail(format!(
                            "{at}: `radius` is longer than {MAX_COORDINATE_EXPR} characters"
                        ));
                    }
                    let value = typed
                        .evaluate(text, crate::typed::TypedKind::Length)
                        .map_err(|e| {
                            CommandError::new(format!("{at}: `radius`: {}", e.message()))
                        })?;
                    (Some(value), Some(Expr::new(text.clone())))
                }
                other => (other.as_f64(), None),
            };
            match value.filter(|r| r.is_finite() && *r > 0.0) {
                Some(radius) => Shape::Radius {
                    radius,
                    held,
                    large: large.unwrap_or(false),
                    clockwise: clockwise.unwrap_or(false),
                },
                None => {
                    return fail(format!(
                        "{at}: `radius` must be a positive number or an expression such as \"r\""
                    ));
                }
            }
        }
        (None, None, None) if tangent => Shape::Tangent,
        (None, None, None) => {
            return fail(format!(
                "{at}: an arc needs `center`, `through`, `radius` or `tangent`: true"
            ));
        }
        _ => {
            return fail(format!(
                "{at}: give one of `center`, `through` and `radius`, not several"
            ));
        }
    };
    if large.is_some() && !matches!(shape, Shape::Radius { .. }) {
        return fail(format!(
            "{at}: `large` chooses between the two arcs of a `radius`; this arc has none"
        ));
    }
    if clockwise.is_some() && !matches!(shape, Shape::Center { .. } | Shape::Radius { .. }) {
        return fail(format!(
            "{at}: `clockwise` goes with `center` or `radius`; a `through` point or a tangent already fixes the way round"
        ));
    }
    Ok(Segment {
        end,
        shape,
        tangent,
    })
}

/// Most characters of a segment shown in a refusal.
const SHOWN_SEGMENT: usize = 300;

/// The refusal of a segment whose `line` or `arc` is an object (the end
/// and the arc's keys inside it, `{"arc": {"center": ..., "end": ...}}`),
/// a form drivers keep writing: what the right form is, and, when its
/// keys written beside the end (`end` or `to` taken as the end) make a
/// segment that is taken, that segment.
fn nested(
    typed: &Typed<'_>,
    index: usize,
    at: &str,
    key: &str,
    inner: &Map<String, Value>,
    outer: &Map<String, Value>,
) -> String {
    let form = if key == "arc" {
        "write {\"arc\": [x, y], \"center\": [x, y]}: `center`, `clockwise` and the other keys of an arc sit beside `arc` in the segment, not inside it"
    } else {
        "write {\"line\": [x, y]}"
    };
    let mut message =
        format!("{at}: `{key}` must be the point the segment ends at, not an object: {form}");
    // An end that is an object again is not looked into: one level is
    // the mistake this answers.
    let end = inner
        .get("end")
        .or_else(|| inner.get("to"))
        .filter(|end| !end.is_object());
    if let Some(end) = end {
        let mut flat = Map::new();
        flat.insert(key.to_string(), end.clone());
        for (k, v) in inner.iter().chain(outer.iter()) {
            if k != "end" && k != "to" && k != key && SEGMENT_KEYS.contains(&k.as_str()) {
                flat.insert(k.clone(), v.clone());
            }
        }
        let segment = Value::Object(flat);
        if parse_segment(typed, index, &segment).is_ok() {
            let written = segment.to_string();
            let cut: String = written.chars().take(SHOWN_SEGMENT).collect();
            let more = if written.chars().count() > SHOWN_SEGMENT {
                "…"
            } else {
                ""
            };
            message.push_str(&format!("; here: {cut}{more}"));
        }
    }
    message
}

// --------------------------------------------------------------- geometry

fn invalid<T>(what: impl Into<String>) -> Result<T, SketchError> {
    Err(SketchError::Invalid(what.into()))
}

fn sub(a: Xy, b: Xy) -> Xy {
    (a.0 - b.0, a.1 - b.1)
}

fn cross(a: Xy, b: Xy) -> f64 {
    a.0 * b.1 - a.1 * b.0
}

fn finite(point: Xy) -> Option<Xy> {
    (point.0.is_finite() && point.1.is_finite()).then_some(point)
}

/// The unit vector along `v`; `None` when it has no length or overflows.
fn unit(v: Xy) -> Option<Xy> {
    let length = v.0.phypot(v.1);
    if !(length.is_finite() && length > 0.0) {
        return None;
    }
    finite((v.0 / length, v.1 / length))
}

/// The direction in which an arc about `center` passes `point`.
fn arc_direction(center: Xy, point: Xy, ccw: bool) -> Option<Xy> {
    let (x, y) = unit(sub(point, center))?;
    Some(if ccw { (-y, x) } else { (y, -x) })
}

/// The centre of the circle through `from`, `through` and `to`, and whether
/// that order goes counter-clockwise. The circumcentre is computed from
/// `from`, so the coordinates that are squared are differences.
fn arc_through(from: Xy, through: Xy, to: Xy, tolerance: f64) -> Result<(Xy, bool), SketchError> {
    let (b, c) = (sub(to, from), sub(through, from));
    let chord = b.0.phypot(b.1);
    let turn = cross(b, c);
    // How far the through point is from the chord: with nothing in
    // between, the three points are on one line and the circle is not
    // defined (or immeasurably large).
    let sagitta = turn.abs() / chord;
    if !(sagitta.is_finite() && sagitta > tolerance) {
        return invalid(
            "the `through` point is on the line through the arc's ends (or on one of them), so no arc passes through all three",
        );
    }
    let (bb, cc) = (b.0 * b.0 + b.1 * b.1, c.0 * c.0 + c.1 * c.1);
    let d = 2.0 * turn;
    let center = (
        from.0 + (c.1 * bb - b.1 * cc) / d,
        from.1 + (b.0 * cc - c.0 * bb) / d,
    );
    match finite(center) {
        // A through point to the left of the chord is passed on the way
        // round to the right: clockwise.
        Some(center) => Ok((center, turn < 0.0)),
        None => invalid("the arc through these three points is too large to compute"),
    }
}

/// The centre of an arc of `radius` from `from` to `to`.
fn arc_by_radius(
    from: Xy,
    to: Xy,
    radius: f64,
    large: bool,
    clockwise: bool,
    tolerance: f64,
) -> Result<Xy, SketchError> {
    let chord = sub(to, from);
    let length = chord.0.phypot(chord.1);
    let half = length / 2.0;
    if radius < half - tolerance {
        return invalid(format!(
            "a radius of {radius} cannot span the {length} between the arc's ends: it must be at least half of that, {half}"
        ));
    }
    // Within the tolerance of half the chord it is a half circle.
    let height = (radius * radius - half * half).max(0.0).sqrt();
    let Some((ux, uy)) = unit(chord) else {
        return invalid("the arc's ends are too far apart to compute");
    };
    // Walking counter-clockwise the centre is on the left; the short way
    // round it is then on the left of the chord too, the long way round on
    // its right. Clockwise is the mirror image.
    let side = if clockwise == large { 1.0 } else { -1.0 };
    let center = (
        (from.0 + to.0) / 2.0 - uy * height * side,
        (from.1 + to.1) / 2.0 + ux * height * side,
    );
    finite(center).ok_or_else(|| SketchError::Invalid("the arc is too large to compute".into()))
}

/// The centre of the arc that leaves `from` in `direction` (a unit vector)
/// and ends at `to`, and whether it goes counter-clockwise.
fn arc_tangent(from: Xy, to: Xy, direction: Xy, tolerance: f64) -> Result<(Xy, bool), SketchError> {
    let chord = sub(to, from);
    let normal = (-direction.1, direction.0);
    // How far the end is from the tangent line; the centre is on the same
    // side of it.
    let offset = normal.0 * chord.0 + normal.1 * chord.1;
    if !(offset.is_finite() && offset.abs() > tolerance) {
        return invalid(
            "the end is on the line along which the segment before it arrives, so the tangent arc to it is a straight line (or a full turn back); use a line, or give the arc a `center`, `through` or `radius`",
        );
    }
    let radius = (chord.0 * chord.0 + chord.1 * chord.1) / (2.0 * offset);
    let center = (from.0 + normal.0 * radius, from.1 + normal.1 * radius);
    match finite(center) {
        Some(center) => Ok((center, offset > 0.0)),
        None => invalid("the tangent arc is too large to compute"),
    }
}

// ---------------------------------------------------------------- drawing

/// The segment before the one being drawn.
#[derive(Clone, Copy)]
struct Drawn {
    entity: EntityId,
    /// The direction in which it arrives at its end.
    arrives: Xy,
}

/// One segment added to the sketch.
struct Step {
    end: EntityId,
    end_at: Xy,
    center: Option<EntityId>,
    drawn: Drawn,
    /// An arc given by its centre whose end is not on the circle through
    /// its start: what is wrong and what the solver will do.
    warning: Option<String>,
    /// The warning says why the sketch cannot solve: its arc's start, end
    /// and centre are all held at expressions.
    fails: bool,
    /// An arc given by its centre whose end was put on the circle through
    /// its start.
    snapped: Option<Snap>,
    /// The constraints that hold what was written as expressions: a
    /// radius, a point the arc passes through.
    held: Vec<ConstraintId>,
    /// The through point made for it.
    through: Option<EntityId>,
}

/// How far an end given off its arc's circle may be put onto it, as a
/// share of the radius. Coordinates rounded to a few decimals miss the
/// circle by far less; an end farther off is more likely a mistake than
/// rounding, and moving it would hide that, so it is drawn as given and
/// warned about (the solver then puts it right, see [`off_circle`]).
const SNAP_SHARE: f64 = 0.01;

/// An arc's end put onto its circle.
#[derive(Clone, Copy)]
struct Snap {
    /// The end as given.
    given: Xy,
    /// Where it was put.
    end: Xy,
    /// How far it was moved.
    moved: f64,
}

/// The end `to` of an arc about `center` from `from`, put on the circle
/// about `center` through `from` (in the direction of `to` from the
/// centre, so the arc keeps its angles and its start stays where it is):
/// `None` when `to` is already within `tolerance` of that circle, or when
/// it is more than [`SNAP_SHARE`] of the radius off it.
fn snap(center: Xy, from: Xy, to: Xy, tolerance: f64) -> Option<Snap> {
    let radius = sub(from, center);
    let radius = radius.0.phypot(radius.1);
    let reach = sub(to, center);
    let off = (reach.0.phypot(reach.1) - radius).abs();
    if !(off.is_finite() && off > tolerance && off <= SNAP_SHARE * radius) {
        return None;
    }
    let (ux, uy) = unit(reach)?;
    let end = finite((center.0 + ux * radius, center.1 + uy * radius))?;
    let moved = sub(end, to);
    Some(Snap {
        given: to,
        end,
        moved: moved.0.phypot(moved.1),
    })
}

/// Which of an arc's points are held at expressions (corners and centres
/// written with them, or plain corners of a path whose corners are held,
/// or points given by id that an `x` and a `y` or a `fixed` constraint
/// holds): the solver cannot move those.
#[derive(Clone, Copy, Default)]
struct HeldPoints {
    start: bool,
    end: bool,
    center: bool,
}

impl HeldPoints {
    fn all(self) -> bool {
        self.start && self.end && self.center
    }
}

/// Whether a point the path takes is held: at expressions it was written
/// with, or, given by id, by an `x` and a `y` constraint or a `fixed` one
/// (the review of 2026-12-08, R1-6: such an end was said to be the one the
/// solver moves).
fn held_at(s: &Sketch, point: &PointArg) -> bool {
    match point {
        PointArg::New(_, _, held) => *held != Held::default(),
        PointArg::Existing(id) => {
            let on = |wanted: fn(&ConstraintKind, EntityId) -> bool| {
                s.constraints.iter().any(|c| wanted(&c.kind, *id))
            };
            on(|kind, id| matches!(kind, ConstraintKind::Fixed { point } if *point == id))
                || (on(|kind, id| matches!(kind, ConstraintKind::X { point, .. } if *point == id))
                    && on(
                        |kind, id| matches!(kind, ConstraintKind::Y { point, .. } if *point == id),
                    ))
        }
        PointArg::Image(..) => false,
    }
}

/// The warning for an arc about `center` from `from` that is given the
/// end `to`: `None` when `to` is within `tolerance` of the circle through
/// `from`. The solver keeps both ends of an arc on one circle about its
/// centre, by the smallest move of the points it may move
/// (`craft3d_solve`): with none of them held it moves the start, the end
/// and the centre, and with them the segments that share those points;
/// with some held at expressions only the others; with all three held
/// none, and the sketch fails with a conflict. The warning says which,
/// and where the end would have to be for the start to stay.
fn off_circle(center: Xy, from: Xy, to: Xy, tolerance: f64, held: HeldPoints) -> Option<String> {
    let radius = sub(from, center);
    let radius = radius.0.phypot(radius.1);
    let reach = sub(to, center);
    let off = reach.1.phypot(reach.0) - radius;
    if !(off.is_finite() && off.abs() > tolerance) {
        return None;
    }
    let (ux, uy) = unit(reach)?;
    let on = finite((center.0 + ux * radius, center.1 + uy * radius))?;
    let place = format!(
        "the arc's end ({}, {}) is {} {} the circle about its centre ({}, {}) through its start (radius {})",
        to.0,
        to.1,
        off.abs(),
        if off > 0.0 { "outside" } else { "inside" },
        center.0,
        center.1,
        radius,
    );
    let keep = format!(
        "to keep the start where it is, end the arc at ({}, {})",
        on.0, on.1
    );
    let points = [
        ("the start", held.start),
        ("the end", held.end),
        ("the centre", held.center),
    ];
    let named = |want: bool| -> Vec<&str> {
        points
            .iter()
            .filter(|(_, is_held)| *is_held == want)
            .map(|(name, _)| *name)
            .collect()
    };
    if held.all() {
        let reach = reach.1.phypot(reach.0);
        return Some(format!(
            "the arc's start ({}, {}), its end ({}, {}) and its centre ({}, {}) are all held at their expressions, and with the variables as they are now the end is {} from the centre where the start is {}, {} {}: no solve can put both ends on one circle, so the sketch fails. Change the centre or an end (to keep the start and the centre, end the arc at ({}, {})), or give the arc by `through`, `radius` or `tangent` instead of `center`",
            from.0,
            from.1,
            to.0,
            to.1,
            center.0,
            center.1,
            reach,
            radius,
            off.abs(),
            if off > 0.0 { "farther" } else { "nearer" },
            on.0,
            on.1
        ));
    }
    let (held, free) = (named(true), named(false));
    let list = |names: &[&str]| match names {
        [one] => (*one).to_string(),
        [a, b] => format!("{a} and {b}"),
        _ => "the start, the end and the centre".to_string(),
    };
    Some(match (held.len(), free.len()) {
        (0, _) => format!(
            "{place}: the solver moves the start, the end and the centre, as little as it can, until both ends are on one circle, and with them the segments that share those points; {keep}"
        ),
        (count, moved) => format!(
            "{place}, with the variables as they are now: {} {} held at {} expressions, so the solver moves only {}, as little as it can, until both ends are on one circle, and with {} the segments that share {}; {keep}",
            list(&held),
            if count == 1 { "is" } else { "are" },
            if count == 1 { "its" } else { "their" },
            list(&free),
            if moved == 1 { "it" } else { "them" },
            if moved == 1 {
                "that point"
            } else {
                "those points"
            },
        ),
    })
}

fn draw_segment(
    s: &mut Sketch,
    path: &Path,
    segment: &Segment,
    start: EntityId,
    from: (EntityId, Xy, bool),
    before: Option<Drawn>,
) -> Result<Step, SketchError> {
    let (from, from_at, from_held) = from;
    let tolerance = path.tolerance;
    let (end, snapped) = match (&segment.end, &segment.shape) {
        (End::Start, _) => (start, None),
        // An end given by coordinates is a new point of this arc alone, so
        // it can be put on the circle without moving anything else.
        (End::Point(PointArg::New(x, y, held)), Shape::Center { center, .. }) => {
            let (x, y) = (*x, *y);
            // An end held at expressions is not snapped: its constraints
            // would pull it back, and the solver would then move the
            // centre or the start instead. It is drawn as given, with the
            // warning of an end off its circle.
            let center_at = center.drawn(s).filter(|_| *held == Held::default());
            let (point, snapped) = match center_at.and_then(|c| snap(c, from_at, (x, y), tolerance))
            {
                Some(snap) => (s.add_point(snap.end.0, snap.end.1)?, Some(snap)),
                None => (s.add_point(x, y)?, None),
            };
            held.pin(s, point)?;
            (point, snapped)
        }
        (End::Point(point), _) => (point.place(s)?, None),
    };
    let end_at = match &segment.end {
        End::Start => point_of(s, path, &path.start, end)?,
        End::Point(point) => point_of(s, path, point, end)?,
    };
    let chord = sub(end_at, from_at);
    let length = chord.0.phypot(chord.1);
    if end == from || !(length.is_finite() && length > tolerance) {
        return invalid(if length.is_finite() {
            "it ends where it starts; a segment needs two different points"
        } else {
            "its ends are too far apart to compute"
        });
    }
    // An image point's centre lies where it was found before the edit.
    let mut center_at = None;
    let (center, ccw) = match segment.shape.clone() {
        Shape::Line => {
            let entity = s.add_line(from, end, path.construction)?;
            let Some(arrives) = unit(chord) else {
                return invalid("its ends are too far apart to compute");
            };
            return Ok(Step {
                end,
                end_at,
                center: None,
                drawn: Drawn { entity, arrives },
                warning: None,
                fails: false,
                snapped: None,
                held: Vec::new(),
                through: None,
            });
        }
        Shape::Center { center, clockwise } => {
            let id = center.place(s)?;
            center_at = Some(point_of(s, path, &center, id)?);
            (id, !clockwise)
        }
        Shape::Through(through, _) => {
            let (center, ccw) = arc_through(from_at, through, end_at, tolerance)?;
            (s.add_point(center.0, center.1)?, ccw)
        }
        Shape::Radius {
            radius,
            large,
            clockwise,
            ..
        } => {
            let center = arc_by_radius(from_at, end_at, radius, large, clockwise, tolerance)?;
            (s.add_point(center.0, center.1)?, !clockwise)
        }
        Shape::Tangent => {
            let Some(before) = before else {
                return invalid(
                    "an arc given by `tangent` alone needs a segment before it to leave from; give the first segment a `center`, `through` or `radius`",
                );
            };
            let (center, ccw) = arc_tangent(from_at, end_at, before.arrives, tolerance)?;
            (s.add_point(center.0, center.1)?, ccw)
        }
    };
    let center_at = match center_at {
        Some(at) => at,
        None => s.point(center)?,
    };
    let (warning, fails) = match (&segment.shape, snapped) {
        (Shape::Center { center, .. }, None) => {
            let held = HeldPoints {
                start: from_held,
                end: end_held(s, path, segment),
                center: held_at(s, center),
            };
            (
                off_circle(center_at, from_at, end_at, tolerance, held),
                held.all(),
            )
        }
        _ => (None, false),
    };
    for (name, corner) in [("start", from_at), ("end", end_at)] {
        let radius = sub(corner, center_at);
        let radius = radius.0.phypot(radius.1);
        if !(radius.is_finite() && radius > tolerance) {
            return invalid(format!(
                "the arc's centre is on its {name} (or immeasurably far from it): there is no radius"
            ));
        }
    }
    // Stored counter-clockwise from start to end, as `sketch.arc` does.
    let entity = if ccw {
        s.add_arc(center, from, end, path.construction)?
    } else {
        s.add_arc(center, end, from, path.construction)?
    };
    let Some(arrives) = arc_direction(center_at, end_at, ccw) else {
        return invalid("the arc's centre is on its end: there is no radius");
    };
    // What was written as expressions follows the variables: the radius
    // by a radius constraint, a point it passes through as a point of its
    // own, on the arc and held at its expressions.
    let mut held = Vec::new();
    let mut through_point = None;
    match &segment.shape {
        Shape::Radius {
            held: Some(value), ..
        } => held.push(s.add_constraint(ConstraintKind::Radius {
            curve: entity,
            value: value.clone(),
        })?),
        Shape::Through(through, at) if *at != Held::default() => {
            let point = s.add_point(through.0, through.1)?;
            held.push(s.add_constraint(ConstraintKind::PointOn {
                point,
                curve: entity,
            })?);
            held.extend(at.pin(s, point)?);
            through_point = Some(point);
        }
        _ => {}
    }
    Ok(Step {
        end,
        end_at,
        center: Some(center),
        drawn: Drawn { entity, arrives },
        warning,
        fails,
        snapped,
        held,
        through: through_point,
    })
}

fn build(s: &mut Sketch, path: &Path) -> Result<Built, SketchError> {
    let within = |index: usize| {
        move |e: SketchError| SketchError::Invalid(format!("segments[{index}]: {e}"))
    };
    let start = path.start.place(s)?;
    let start_at = point_of(s, path, &path.start, start)?;
    let mut at = (start, start_at);
    let mut at_held = held_at(s, &path.start);
    let mut built = Built {
        points: vec![start],
        entities: Vec::with_capacity(path.segments.len().saturating_add(1)),
        centers: Vec::with_capacity(path.segments.len().saturating_add(1)),
        through: Vec::with_capacity(path.segments.len().saturating_add(1)),
        constraints: Vec::new(),
        warnings: Vec::new(),
        failures: Vec::new(),
        snapped: Vec::new(),
    };
    let mut first: Option<EntityId> = None;
    let mut before: Option<Drawn> = None;
    // A closed path whose last segment ends at new coordinates within the
    // tolerance of the start's place is closed on the start there, as an
    // end of "start" closes it: generators repeat the first point and set
    // `closed` (GeoJSON rings, an SVG `Z` after an explicit point), and a
    // closing line of no length is no line.
    let last = path.segments.len().checked_sub(1);
    let closes_on_start = path.closed
        && path.segments.last().is_some_and(|segment| {
            matches!(&segment.end, End::Point(PointArg::New(x, y, _))
                if sub((*x, *y), start_at).0.phypot(sub((*x, *y), start_at).1) <= path.tolerance)
        });
    for (index, segment) in path.segments.iter().enumerate() {
        let closing;
        let segment = if closes_on_start && Some(index) == last {
            closing = Segment {
                end: End::Start,
                shape: segment.shape.clone(),
                tangent: segment.tangent,
            };
            &closing
        } else {
            segment
        };
        let step = draw_segment(s, path, segment, start, (at.0, at.1, at_held), before)
            .map_err(within(index))?;
        // The first segment's tangency is with the last one, which is not
        // drawn yet.
        if let (true, Some(before)) = (segment.tangent, before) {
            let tangent = ConstraintKind::Tangent {
                a: before.entity,
                b: step.drawn.entity,
            };
            built
                .constraints
                .push(s.add_constraint(tangent).map_err(within(index))?);
        }
        first.get_or_insert(step.drawn.entity);
        if let (Some(failure), true) = (&step.warning, step.fails) {
            built.failures.push(format!("segments[{index}]: {failure}"));
        } else if let Some(warning) = step.warning {
            built.warnings.push(format!("segments[{index}]: {warning}"));
        }
        if any_corner_held(&path.start, &path.segments)
            && matches!(
                &segment.shape,
                Shape::Center { center: PointArg::New(_, _, held), .. } if *held == Held::default()
            )
        {
            built.warnings.push(format!(
                "segments[{index}]: the centre is given as plain numbers in a path whose corners are held, so it is only a starting point and the solver may move it when a variable changes; write it as expressions (\"0 mm\") to hold it there"
            ));
        }
        if let Some(snap) = step.snapped {
            built.snapped.push((index, snap));
        }
        built.constraints.extend(step.held);
        built.points.push(step.end);
        built.entities.push(step.drawn.entity);
        built.centers.push(step.center);
        built.through.push(step.through);
        at = (step.end, step.end_at);
        at_held = end_held(s, path, segment);
        before = Some(step.drawn);
    }
    if let (true, Some(last)) = (closes_on_start, last) {
        built.warnings.push(format!(
            "segments[{last}]: it ends at the place of the start (within the document's tolerance) and `closed` is set, so the path is closed on its start point there, as an end of \"start\" closes it, with no line of no length after it"
        ));
    }
    if path.closed && !closes_on_start {
        if at.0 == start {
            return invalid(
                "the path already ends at its start, so `closed` has no line to add; leave it out",
            );
        }
        if let [only] = path.segments.as_slice()
            && matches!(only.shape, Shape::Line)
        {
            return invalid(
                "`closed` would add a second line on top of the only one; a closed path needs an arc or at least two lines",
            );
        }
        let (dx, dy) = sub(start_at, at.1);
        let length = dx.phypot(dy);
        if !(length.is_finite() && length > path.tolerance) {
            return invalid(
                "`closed` would add a line of no length: the last segment ends at another point at the place of the start; end it at \"start\" instead, so both are one point",
            );
        }
        let line = s.add_line(at.0, start, path.construction)?;
        built.entities.push(line);
        built.centers.push(None);
        built.through.push(None);
        at.0 = start;
        if let (Some(arrives), Some(last)) = (unit((dx, dy)), before.as_mut()) {
            *last = Drawn {
                entity: line,
                arrives,
            };
        }
    }
    let first_tangent = path.segments.first().is_some_and(|segment| segment.tangent);
    if let (true, Some(first), Some(last)) = (first_tangent, first, before) {
        if at.0 != start {
            return invalid(
                "segments[0]: `tangent` on the first segment is with the last one, so the path must end at its start: end the last segment at \"start\", or set `closed`",
            );
        }
        let tangent = ConstraintKind::Tangent {
            a: last.entity,
            b: first,
        };
        built
            .constraints
            .push(s.add_constraint(tangent).map_err(within(0))?);
    }
    Ok(built)
}

/// One path is drawn one way: when any of its corners (the start or a
/// segment's end) is written with an expression, and so held at it, a
/// corner given as plain numbers is held at those numbers too, so the
/// start of a profile written in units is not left free beside its held
/// corners. A path of plain numbers only stays a free drawing.
fn hold_plain_corners(start: &mut PointArg, segments: &mut [Segment]) {
    if !any_corner_held(start, segments) {
        return;
    }
    let hold = |point: &mut PointArg| {
        if let PointArg::New(x, y, held) = point
            && *held == Held::default()
        {
            *held = Held {
                x: Some(Expr::new(number_expr(*x))),
                y: Some(Expr::new(number_expr(*y))),
            };
        }
    };
    hold(start);
    for segment in segments {
        if let End::Point(point) = &mut segment.end {
            hold(point);
        }
    }
}

/// Whether a segment's end is held at expressions: the path's start, for
/// a segment that ends there.
fn end_held(s: &Sketch, path: &Path, segment: &Segment) -> bool {
    match &segment.end {
        End::Start => held_at(s, &path.start),
        End::Point(point) => held_at(s, point),
    }
}

/// Whether the start or a segment's end is held at an expression.
fn any_corner_held(start: &PointArg, segments: &[Segment]) -> bool {
    let held =
        |point: &PointArg| matches!(point, PointArg::New(_, _, held) if *held != Held::default());
    held(start)
        || segments
            .iter()
            .any(|segment| matches!(&segment.end, End::Point(point) if held(point)))
}

// ---------------------------------------------------------------- command

fn sketch_path(session: &mut Session, params: &Value) -> Run {
    let p = Params::new(
        COMMAND,
        params,
        &["sketch", "start", "segments", "closed", "construction"],
    )?;
    let id = sketch_ref(session, &p, COMMAND)?;
    let typed = session.typed();
    let start = PointArg::required(&typed, &p, COMMAND, "start")?;
    let Some(Value::Array(items)) = p.get("segments") else {
        return match p.get("segments") {
            None => Err(p.missing("segments")),
            Some(_) => fail(format!(
                "{COMMAND}: `segments` must be an array of segments such as {{\"line\": [x, y]}}"
            )),
        };
    };
    if items.is_empty() {
        return fail(format!("{COMMAND}: a path needs at least one segment"));
    }
    if items.len() > MAX_PATH_SEGMENTS {
        return fail(format!(
            "{COMMAND}: at most {MAX_PATH_SEGMENTS} segments at a time, got {}",
            items.len()
        ));
    }
    let mut segments = Vec::with_capacity(items.len());
    for (index, item) in items.iter().enumerate() {
        segments.push(parse_segment(&typed, index, item)?);
    }
    let mut start = start;
    hold_plain_corners(&mut start, &mut segments);
    let tolerance = session.document()?.history.current().tolerance.linear;
    let path = Path {
        start,
        segments,
        closed: p.bool("closed")?.unwrap_or(false),
        construction: p.bool("construction")?.unwrap_or(false),
        // A document's tolerance is a positive number; were it not, only a
        // segment of exactly no length would be refused.
        tolerance: if tolerance.is_finite() && tolerance > 0.0 {
            tolerance
        } else {
            0.0
        },
        images: Vec::new(),
    };
    let mut path = path;
    for (of, at) in image_args(&path) {
        let xy = image_at(session, id, of, at)?;
        path.images.push((of, at, xy));
    }
    let before = crate::commands::failing(session)?;
    let built = change(session, COMMAND, "Add path", id, |s| build(s, &path))?;
    let centers: Vec<Value> = built
        .centers
        .iter()
        .map(|center| center.map_or(Value::Null, |id| id.to_string().into()))
        .collect();
    let through: Vec<Value> = built
        .through
        .iter()
        .map(|point| point.map_or(Value::Null, |id| id.to_string().into()))
        .collect();
    let constraints: Vec<String> = built.constraints.iter().map(|c| c.to_string()).collect();
    let mut own = json!({
        "points": ids(&built.points),
        "entities": ids(&built.entities),
        "centers": centers,
        "constraints": constraints,
    });
    if let (true, Some(map)) = (
        built.through.iter().any(Option::is_some),
        own.as_object_mut(),
    ) {
        map.insert("through".into(), through.into());
    }
    // Only when there is something to say, so a path without one answers
    // as it always did.
    if let (false, Some(map)) = (built.warnings.is_empty(), own.as_object_mut()) {
        map.insert("warnings".into(), built.warnings.into());
    }
    if let (false, Some(map)) = (built.snapped.is_empty(), own.as_object_mut()) {
        let snapped: Vec<Value> = built
            .snapped
            .iter()
            .map(|(segment, snap)| {
                json!({
                    "segment": segment,
                    "given": [snap.given.0, snap.given.1],
                    "end": [snap.end.0, snap.end.1],
                    "moved": snap.moved,
                })
            })
            .collect();
        map.insert("snapped".into(), snapped.into());
    }
    let mut result = sketch_result(session, id, Some(&before), own)?;
    // An arc whose start, end and centre are all held at expressions not
    // on one circle: the path is stored and the sketch fails, as a
    // constraint that conflicts is stored; its error says why in the
    // path's words, not as the constraint the solver stopped at (which
    // `conflicting` and `conflicts` still name).
    if let (false, Some(map)) = (built.failures.is_empty(), result.as_object_mut()) {
        if map.get("status").and_then(Value::as_str) == Some("failed") {
            map.insert("error".into(), built.failures.join("; ").into());
        } else if let Value::Array(warnings) = map
            .entry("warnings")
            .or_insert_with(|| Value::Array(Vec::new()))
        {
            // Solved after all, within the solver's own reach: said as
            // the warning it then is.
            warnings.extend(built.failures.into_iter().map(Value::from));
        }
    }
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    const TOL: f64 = 1e-9;

    fn near(a: Xy, b: Xy) -> bool {
        (a.0 - b.0).abs() <= 1e-12 && (a.1 - b.1).abs() <= 1e-12
    }

    #[test]
    fn three_points_give_their_circle_and_the_way_round() {
        // The unit circle about (3, -2), through its east, north and west
        // points: counter-clockwise in that order, clockwise in reverse.
        let (e, n, w) = ((4.0, -2.0), (3.0, -1.0), (2.0, -2.0));
        let (center, ccw) = arc_through(e, n, w, TOL).unwrap();
        assert!(near(center, (3.0, -2.0)) && ccw, "{center:?} {ccw}");
        let (center, ccw) = arc_through(w, n, e, TOL).unwrap();
        assert!(near(center, (3.0, -2.0)) && !ccw, "{center:?} {ccw}");
        // Collinear, and a through point on an end.
        assert!(arc_through(e, (3.0, -2.0), w, TOL).is_err());
        assert!(arc_through(e, e, w, TOL).is_err());
        assert!(arc_through(e, (f64::MAX, -f64::MAX), w, TOL).is_err());
    }

    #[test]
    fn a_radius_gives_one_of_four_centres() {
        // A chord of 6 along x and a radius of 5: the centres are 4 above
        // and below its middle.
        let (a, b) = ((0.0, 0.0), (6.0, 0.0));
        for (large, clockwise, expected) in [
            (false, false, (3.0, 4.0)),
            (true, false, (3.0, -4.0)),
            (false, true, (3.0, -4.0)),
            (true, true, (3.0, 4.0)),
        ] {
            let center = arc_by_radius(a, b, 5.0, large, clockwise, TOL).unwrap();
            assert!(near(center, expected), "{large} {clockwise}: {center:?}");
        }
        // Exactly half the chord is a half circle; less is no arc.
        let center = arc_by_radius(a, b, 3.0, false, false, TOL).unwrap();
        assert!(near(center, (3.0, 0.0)), "{center:?}");
        assert!(arc_by_radius(a, b, 2.999, false, false, TOL).is_err());
        assert!(arc_by_radius(a, (f64::MAX, 0.0), f64::MAX, false, false, TOL).is_ok());
        assert!(arc_by_radius((-f64::MAX, 0.0), (f64::MAX, 0.0), 1.0, false, false, TOL).is_err());
    }

    #[test]
    fn a_tangent_arc_turns_towards_its_end() {
        // Leaving the origin along +x: an end above is reached turning
        // left (counter-clockwise), about a centre on the y axis.
        let (center, ccw) = arc_tangent((0.0, 0.0), (2.0, 2.0), (1.0, 0.0), TOL).unwrap();
        assert!(near(center, (0.0, 2.0)) && ccw, "{center:?} {ccw}");
        let (center, ccw) = arc_tangent((0.0, 0.0), (0.0, -4.0), (1.0, 0.0), TOL).unwrap();
        assert!(near(center, (0.0, -2.0)) && !ccw, "{center:?} {ccw}");
        // Straight ahead and straight back are not arcs.
        assert!(arc_tangent((0.0, 0.0), (5.0, 0.0), (1.0, 0.0), TOL).is_err());
        assert!(arc_tangent((0.0, 0.0), (-5.0, 0.0), (1.0, 0.0), TOL).is_err());
    }
}
