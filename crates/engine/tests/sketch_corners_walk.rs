//! Every command that can change a held corner of `sketch.fillet` or
//! `sketch.chamfer`, or a mirror of `sketch.mirror`, walked against each
//! of them (the developer's rule of 2026-12-09 for every sketch rule; the
//! review of the sketch corners, R1-1 to R1-5). A corner tied by
//! constraints that did not know their side, and a mirror whose shared
//! points lost their hold on the line, were left folded or lopsided with
//! the sketch ok by a variable, a drag or an edit. They are now tied by
//! signed constraints, so no command has to be guarded; this test is the
//! proof, and with `every_command_is_walked_or_said_to_change_no_sketch`
//! of `sketch_shapes_walk.rs`, whose list of the registry it shares, it
//! fails for a command added later until that command is walked here too.
//!
//! After every step of every walk the sketch is one of: refused (the
//! command answered an error and nothing changed), failed (the sketch
//! fails with words and its points stay where they were), or ok with the
//! shape's own relations holding, measured on the solved points: each cut
//! between its line's far end and the corner point, an arc's centre
//! square to both lines at its ends and inside the corner, the corner the
//! way round it was drawn, each image point the reflection of its
//! original and each shared point on the mirror line; and the body, when
//! there is one, the closed form of those points. A tie that the person
//! deletes or edits leaves a sketch that is honestly what its constraints
//! say: then also ok with freedom left, or ok as edited; never ok with a
//! wrong shape from a step that did not touch a tie. A regeneration from
//! nothing gives the same after every step.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;

use common::{session_in, workdir};
use craft3d_engine::Session;
use craft3d_math::Portable;
use serde_json::{Value, json};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;

/// The commands walked here against every shape below: every command of
/// the registry that changes a sketch or rewrites an expression a sketch
/// reads (the list `WALKED` of `sketch_shapes_walk.rs`, which judges the
/// whole registry, and the three commands of this step).
const WALKED: &[&str] = &[
    "sketch.edit",
    "sketch.delete",
    "sketch.constrain",
    "sketch.pattern",
    "sketch.point",
    "sketch.line",
    "sketch.arc",
    "sketch.circle",
    "sketch.polyline",
    "sketch.rect",
    "sketch.slot",
    "sketch.polygon",
    "sketch.path",
    "sketch.spline",
    "sketch.curve",
    "sketch.text",
    "sketch.textOnCurve",
    "sketch.textEdit",
    "sketch.create",
    "sketch.fillet",
    "sketch.chamfer",
    "sketch.mirror",
    "variable.set",
    "variable.delete",
    "variable.rename",
    "variable.publish",
    "variable.unpublish",
    "param.set",
    "document.setUnit",
    "document.setTolerance",
    "table.set",
    "table.rename",
    "table.delete",
    "edit.undo",
    "edit.redo",
    "feature.delete",
    "feature.suppress",
    "feature.move",
    "feature.when",
    "feature.edit",
    "feature.rename",
    "history.rollback",
    "jig.edit",
    "file.save",
    "file.close",
    "file.open",
];

// ----------------------------------------------------------- the shapes

#[derive(Clone, Copy, PartialEq, Debug)]
enum Kind {
    Fillet,
    Chamfer,
    Mirror,
}

struct Shape {
    name: &'static str,
    kind: Kind,
    /// What is drawn first, each with `sketch` added.
    base: Vec<(&'static str, Value)>,
    command: &'static str,
    params: Value,
    /// The points of the outline before the command, in order round it
    /// (for a mirror: of the half, from one end on the line to the other).
    outline: &'static [&'static str],
}

fn shapes() -> Vec<Shape> {
    let rect = || {
        vec![(
            "sketch.rect",
            json!({"from": ["x1", "y1"], "to": ["rw", "rh"]}),
        )]
    };
    // sketch.rect by two corners: e1 at from, e2 at to, e3 at (to.x,
    // from.y), e4 the fourth; round it e1, e3, e2, e4.
    const RECT: &[&str] = &["e1", "e3", "e2", "e4"];
    vec![
        Shape {
            name: "four rounded corners",
            kind: Kind::Fillet,
            base: rect(),
            command: "sketch.fillet",
            params: json!({"corners": ["e1", "e2", "e3", "e4"], "radius": "rr"}),
            outline: RECT,
        },
        Shape {
            name: "one corner rounded by a plain number",
            kind: Kind::Fillet,
            base: rect(),
            command: "sketch.fillet",
            params: json!({"corners": [["e5", "e6"]], "radius": 3}),
            outline: RECT,
        },
        Shape {
            name: "corners cut by one distance",
            kind: Kind::Chamfer,
            base: rect(),
            command: "sketch.chamfer",
            params: json!({"corners": ["e1", "e2", "e3", "e4"], "distance": "d"}),
            outline: RECT,
        },
        Shape {
            name: "a corner cut by two distances",
            kind: Kind::Chamfer,
            base: rect(),
            command: "sketch.chamfer",
            params: json!({"corners": ["e3"], "distance": "d", "second": "e"}),
            outline: RECT,
        },
        Shape {
            name: "a corner cut by distance and angle",
            kind: Kind::Chamfer,
            base: rect(),
            command: "sketch.chamfer",
            params: json!({"corners": ["e2"], "distance": "d", "angle": "ang"}),
            outline: RECT,
        },
        Shape {
            name: "a corner of a triangle rounded",
            kind: Kind::Fillet,
            base: vec![(
                "sketch.polyline",
                json!({"closed": true, "points": [["x1", "y1"], ["L", "y1"], ["L * cos(turn)", "L * sin(turn)"]]}),
            )],
            command: "sketch.fillet",
            params: json!({"corners": ["e1"], "radius": "rr"}),
            outline: &["e1", "e2", "e3"],
        },
        Shape {
            name: "a half mirrored about y",
            kind: Kind::Mirror,
            base: vec![(
                "sketch.polyline",
                json!({"points": [["x1", "y1"], ["rw", "y1"], ["rw - d", "rh"], ["x1", "rh"]]}),
            )],
            command: "sketch.mirror",
            params: json!({"entities": ["e5", "e6", "e7"], "about": "y"}),
            outline: &["e1", "e2", "e3", "e4"],
        },
        Shape {
            name: "a half mirrored about a turned line",
            kind: Kind::Mirror,
            base: vec![
                (
                    "sketch.line",
                    json!({"from": ["-5 mm * cos(lean)", "-5 mm * sin(lean)"], "to": ["L * cos(lean)", "L * sin(lean)"], "construction": true}),
                ),
                (
                    "sketch.polyline",
                    json!({"points": [["x1", "y1"], ["rw", "y1"], ["rw - d", "rh"], ["x1", "rh"]]}),
                ),
            ],
            command: "sketch.mirror",
            params: json!({"entities": ["e8", "e9", "e10"], "about": "e3"}),
            outline: &["e4", "e5", "e6", "e7"],
        },
    ]
}

const VARIABLES: &[(&str, &str)] = &[
    ("x1", "0 mm"),
    ("y1", "0 mm"),
    ("rw", "40 mm"),
    ("rh", "20 mm"),
    ("rr", "3 mm"),
    ("d", "3 mm"),
    ("e", "5 mm"),
    ("L", "30 mm"),
    ("ang", "30 deg"),
    ("turn", "60 deg"),
    ("lean", "90 deg"),
];

/// The depth of the body.
const DEPTH: f64 = 2.0;

/// A shape as drawn: the command's answer and what is measured of it at
/// once, to be held to after every step.
struct Drawn {
    made: Value,
    /// Per corner, which way it turns from its first line to its second.
    turns: Vec<bool>,
}

/// A document with the shape alone in sketch `S`, extruded as `Body`,
/// saving and opening in `dir`.
fn drawn(shape: &Shape, dir: &std::path::Path) -> (Session, Drawn) {
    let mut s = session_in(dir);
    let ok = |s: &mut Session, id: &str, params: Value| -> Value {
        s.execute(id, &params)
            .unwrap_or_else(|e| panic!("{}: {id} {params}: {e}", shape.name))
    };
    ok(&mut s, "file.new", json!({"units": "mm"}));
    for (name, expr) in VARIABLES {
        ok(&mut s, "variable.set", json!({"name": name, "expr": expr}));
    }
    ok(&mut s, "sketch.create", json!({"name": "S"}));
    for (id, params) in &shape.base {
        let mut params = params.clone();
        params["sketch"] = json!("S");
        ok(&mut s, id, params);
    }
    let mut params = shape.params.clone();
    params["sketch"] = json!("S");
    let made = ok(&mut s, shape.command, params);
    assert_eq!(made["status"], "ok", "{}: {made}", shape.name);
    let body = ok(
        &mut s,
        "feature.extrude",
        json!({"sketch": "S", "distance": DEPTH, "name": "Body"}),
    );
    assert_eq!(body["status"], "ok", "{}: {body}", shape.name);
    let inspected = sketch_inspect(&mut s).unwrap();
    let turns = corners(&made, &inspected)
        .unwrap_or_default()
        .iter()
        .map(|c| cross(c.u1, c.u2) > 0.0)
        .collect();
    (s, Drawn { made, turns })
}

// ------------------------------------------- what is measured after a step

type Xy = (f64, f64);

fn points(inspected: &Value) -> BTreeMap<String, Xy> {
    inspected["entities"]
        .as_array()
        .map(|all| {
            all.iter()
                .filter(|e| e["type"] == "point")
                .filter_map(|e| {
                    Some((
                        e["id"].as_str()?.to_string(),
                        (e["x"].as_f64()?, e["y"].as_f64()?),
                    ))
                })
                .collect()
        })
        .unwrap_or_default()
}

fn entity<'a>(inspected: &'a Value, id: &Value) -> Option<&'a Value> {
    inspected["entities"]
        .as_array()?
        .iter()
        .find(|e| &e["id"] == id)
}

fn ids(list: &Value) -> Vec<Value> {
    list.as_array().cloned().unwrap_or_default()
}

fn sub(a: Xy, b: Xy) -> Xy {
    (a.0 - b.0, a.1 - b.1)
}

fn dot(a: Xy, b: Xy) -> f64 {
    a.0 * b.0 + a.1 * b.1
}

fn cross(a: Xy, b: Xy) -> f64 {
    a.0 * b.1 - a.1 * b.0
}

fn length(a: Xy) -> f64 {
    dot(a, a).sqrt()
}

/// A corner as solved: its point, its cuts and the far ends of its lines,
/// and the ways from the corner point along its first and second line.
struct Solved {
    at: Xy,
    cuts: [Xy; 2],
    far: [Xy; 2],
    u1: Xy,
    u2: Xy,
}

/// The corners of a fillet's or a chamfer's answer on the solved points;
/// `None` when an entity of one is gone.
fn corners(made: &Value, inspected: &Value) -> Option<Vec<Solved>> {
    let at = points(inspected);
    let p = |id: &Value| id.as_str().and_then(|id| at.get(id)).copied();
    let mut found = Vec::new();
    for (i, corner) in ids(&made["corners"]).iter().enumerate() {
        let here = p(corner)?;
        let mut cuts = [here; 2];
        let mut far = [here; 2];
        for side in 0..2 {
            let line = entity(inspected, &made["sides"][i][side])?;
            let cut = &made["points"][i][side];
            let other = if &line["start"] == cut {
                &line["end"]
            } else if &line["end"] == cut {
                &line["start"]
            } else {
                return None;
            };
            cuts[side] = p(cut)?;
            far[side] = p(other)?;
        }
        found.push(Solved {
            at: here,
            cuts,
            far,
            u1: sub(far[0], here),
            u2: sub(far[1], here),
        });
    }
    Some(found)
}

fn shoelace(outline: &[Xy]) -> f64 {
    let mut twice = 0.0;
    for (i, a) in outline.iter().enumerate() {
        let b = outline[(i + 1) % outline.len()];
        twice += cross(*a, b);
    }
    twice.abs() / 2.0
}

/// Whether the shape holds its own relations in `inspected`: `None` when
/// one of its entities is gone, else the first relation that does not
/// hold, and the area of its closed form on the solved points.
fn wrong(shape: &Shape, drawn: &Drawn, inspected: &Value) -> Option<(Option<String>, f64)> {
    let made = &drawn.made;
    let at = points(inspected);
    let p = |id: &Value| id.as_str().and_then(|id| at.get(id)).copied();
    let scale = at
        .values()
        .map(|&(x, y)| x.abs().max(y.abs()))
        .fold(1.0, f64::max);
    let tol = 1e-7 * scale;
    let mut bad: Option<String> = None;
    let mut need = |holds: bool, what: &str| {
        if !holds && bad.is_none() {
            bad = Some(what.to_string());
        }
    };
    let outline: Option<Vec<Xy>> = shape
        .outline
        .iter()
        .map(|id| at.get(*id).copied())
        .collect();
    let outline = outline?;
    let mut area = shoelace(&outline);
    match shape.kind {
        Kind::Fillet | Kind::Chamfer => {
            let solved = corners(made, inspected)?;
            for (i, c) in solved.iter().enumerate() {
                for side in 0..2 {
                    let (cut, far) = (c.cuts[side], c.far[side]);
                    let (line, tie) = (sub(cut, far), sub(c.at, cut));
                    need(length(line) > tol, "a line of length left");
                    need(length(tie) > tol, "the cut off the corner point");
                    need(
                        cross(line, tie).abs() <= tol * length(line).max(length(tie)),
                        "the corner point on its line",
                    );
                    need(dot(line, tie) > 0.0, "the cut between far end and corner");
                }
                let (l1, l2) = (length(c.u1), length(c.u2));
                let sine = cross(c.u1, c.u2) / (l1 * l2);
                need(sine.abs() > 1e-9, "a corner with an angle");
                need(
                    drawn.turns.get(i) == Some(&(sine > 0.0)),
                    "the corner the way round it was drawn",
                );
                let theta = sine.abs().patan2(dot(c.u1, c.u2) / (l1 * l2));
                let (d1, d2) = (length(sub(c.cuts[0], c.at)), length(sub(c.cuts[1], c.at)));
                if shape.kind == Kind::Fillet {
                    let arc = entity(inspected, &made["arcs"][i])?;
                    let centre = p(&arc["center"])?;
                    let (r1, r2) = (
                        length(sub(c.cuts[0], centre)),
                        length(sub(c.cuts[1], centre)),
                    );
                    need((r1 - r2).abs() <= tol, "an arc's ends at one radius");
                    need(r1 > tol, "a radius of length");
                    need(
                        dot(sub(centre, c.cuts[0]), c.u1).abs() <= tol * l1,
                        "the first line tangent to the arc",
                    );
                    need(
                        dot(sub(centre, c.cuts[1]), c.u2).abs() <= tol * l2,
                        "the second line tangent to the arc",
                    );
                    need(
                        dot(sub(centre, c.cuts[0]), c.u2) > 0.0
                            && dot(sub(centre, c.cuts[1]), c.u1) > 0.0,
                        "the centre inside the corner",
                    );
                    let (start, end) = (p(&arc["start"])?, p(&arc["end"])?);
                    need(
                        cross(sub(start, centre), sub(end, centre)) > 0.0,
                        "the arc the short way round",
                    );
                    // The kite of the corner point, the cuts and the
                    // centre, less the arc's sector.
                    area -= r1 * d1 - r1 * r1 * (PI - theta) / 2.0;
                } else {
                    let cut = entity(inspected, &made["lines"][i])?;
                    let ends = [&cut["start"], &cut["end"]];
                    need(
                        ends.contains(&&made["points"][i][0])
                            && ends.contains(&&made["points"][i][1]),
                        "the cut from one line to the other",
                    );
                    area -= d1 * d2 * sine.abs() / 2.0;
                }
            }
        }
        Kind::Mirror => {
            let line = entity(inspected, &made["about"])?;
            let (a, b) = (p(&line["start"])?, p(&line["end"])?);
            let way = sub(b, a);
            need(length(way) > tol, "a mirror line of length");
            let reflect = |q: Xy| {
                let along = dot(sub(q, a), way) / dot(way, way);
                let foot = (a.0 + way.0 * along, a.1 + way.1 * along);
                (2.0 * foot.0 - q.0, 2.0 * foot.1 - q.1)
            };
            for pair in ids(&made["points"]) {
                let (original, image) = (p(&pair[0])?, p(&pair[1])?);
                need(
                    length(sub(reflect(original), image)) <= tol,
                    "an image the reflection of its original",
                );
            }
            for shared in ids(&made["shared"]) {
                let q = p(&shared)?;
                need(
                    cross(sub(q, a), way).abs() <= tol * length(way),
                    "a shared point on the mirror line",
                );
            }
            area *= 2.0;
        }
    }
    Some((bad, area))
}

/// What a step left.
#[derive(Debug, PartialEq)]
enum Left {
    /// The command answered an error; nothing changed.
    Refused,
    /// The sketch fails, with words; its points stay.
    Failed,
    /// The sketch is ok and the shape holds its relations.
    Right,
    /// The sketch is ok, more than 0 degrees of freedom, the shape no
    /// longer its relations (a tie of it deleted).
    Untied,
    /// The sketch is ok as edited, at 0 degrees of freedom, the shape not
    /// its relations (a tie's own value changed, or a tie deleted that
    /// the sketch held at that moment by other constraints).
    Edited,
    /// The sketch, or an entity of the shape, is gone, or another document
    /// is active.
    Gone,
}

/// What may follow a step.
#[derive(Clone, Copy, PartialEq, Debug)]
enum May {
    /// Refused, failed or right.
    Hold,
    /// Also untied: a tie of the shape is deleted.
    Untie,
    /// Also edited or untied: a tie's own value is changed, or a tie is
    /// gone.
    Edit,
    /// Also gone, untied or edited: the shape, part of it or its sketch is
    /// taken away, or another document is made active.
    Go,
}

fn sketch_inspect(s: &mut Session) -> Option<Value> {
    s.execute("sketch.inspect", &json!({"sketch": "S"})).ok()
}

fn body(s: &mut Session) -> Option<f64> {
    let document = s.execute("document.inspect", &json!({})).ok()?;
    let built = document["features"]
        .as_array()?
        .iter()
        .find(|f| f["name"] == "Body")
        .is_some_and(|f| f["status"] == "ok");
    let body = document["bodies"]
        .as_array()?
        .iter()
        .find(|b| b["name"] == "Body")?;
    (built && body["valid"] == true)
        .then(|| body["volume"].as_f64())
        .flatten()
}

/// Runs one step and says what it left, failing the test where it is not
/// what `may` allows.
fn step(
    s: &mut Session,
    shape: &Shape,
    drawn: &Drawn,
    id: &str,
    params: &Value,
    may: May,
    alone: &mut bool,
    walked: &mut BTreeSet<String>,
) -> Left {
    walked.insert(id.to_string());
    let what = format!("{}: {id} {params}", shape.name);
    let before = sketch_inspect(s);
    let answer = s.execute(id, params);
    // Once a step may have added to the sketch or taken from it, the body
    // is no longer the shape's alone.
    if may != May::Hold || (answer.is_ok() && ADDING.contains(&id)) {
        *alone = false;
    }
    assert_ne!(
        s.regeneration_matches_a_full_one(),
        Some(false),
        "{what}: the regeneration differs from one from nothing"
    );
    let after = sketch_inspect(s);
    let left = match (&answer, &after) {
        (Err(e), _) => {
            assert!(!e.to_string().is_empty(), "{what}: an error with no words");
            assert_eq!(after, before, "{what}: refused, and yet the sketch changed");
            Left::Refused
        }
        (Ok(_), None) => Left::Gone,
        (Ok(_), Some(inspected)) => match inspected["status"].as_str() {
            Some("failed") => {
                let words = inspected["error"].as_str().unwrap_or_default();
                assert!(!words.is_empty(), "{what}: failed with no words");
                // A dragged point keeps where it was dragged to, as where
                // the next solve starts.
                let dragged = params.get("at").and(params["entity"].as_str());
                if let Some(before) = &before {
                    let (was, now) = (points(before), points(inspected));
                    for (point, place) in &was {
                        if let Some(now) = now.get(point)
                            && Some(point.as_str()) != dragged
                        {
                            assert_eq!(now, place, "{what}: failed, and {point} moved");
                        }
                    }
                }
                Left::Failed
            }
            _ => match wrong(shape, drawn, inspected) {
                None => Left::Gone,
                Some((None, area)) => {
                    // The body, when the step left one, is the closed form
                    // of the solved points: while the sketch is this
                    // shape alone.
                    if *alone && let Some(volume) = body(s) {
                        let expected = area * DEPTH;
                        assert!(
                            (volume - expected).abs() <= 1e-7 * expected.abs().max(1.0),
                            "{what}: a body of {volume} where the solved points give {expected}"
                        );
                    }
                    Left::Right
                }
                Some((Some(relation), _)) => {
                    let dof = inspected["dof"].as_u64().unwrap_or(0);
                    let left = if dof > 0 { Left::Untied } else { Left::Edited };
                    let allowed = match may {
                        May::Hold => false,
                        May::Untie => left == Left::Untied,
                        May::Edit | May::Go => true,
                    };
                    assert!(
                        allowed,
                        "{what}: the sketch ok at {dof} degrees of freedom and not the shape ({relation} does not hold): {inspected}"
                    );
                    left
                }
            },
        },
    };
    if left == Left::Gone {
        assert_eq!(may, May::Go, "{what}: the shape is gone");
    }
    println!("WALK {what}: {left:?}");
    left
}

/// Commands that add geometry to the sketch: the body is then no longer
/// the shape's alone.
const ADDING: &[&str] = &[
    "sketch.point",
    "sketch.line",
    "sketch.arc",
    "sketch.circle",
    "sketch.polyline",
    "sketch.rect",
    "sketch.slot",
    "sketch.polygon",
    "sketch.path",
    "sketch.spline",
    "sketch.curve",
    "sketch.text",
    "sketch.textOnCurve",
    "sketch.textEdit",
    "sketch.pattern",
    "sketch.fillet",
    "sketch.chamfer",
    "sketch.mirror",
    "sketch.constrain",
    "sketch.edit",
    "sketch.delete",
];

/// One walk from the shape as drawn: what each step left.
fn walk(
    shape: &Shape,
    case: &str,
    steps: &[(&str, Value, May)],
    walked: &mut BTreeSet<String>,
) -> Vec<Left> {
    let dir = workdir(
        "sketch-corners-walk",
        &format!("{}-{case}", shape.name.replace([' ', ','], "-")),
    );
    let (mut s, made) = drawn(shape, &dir);
    let mut alone = true;
    steps
        .iter()
        .map(|(id, params, may)| step(&mut s, shape, &made, id, params, *may, &mut alone, walked))
        .collect()
}

/// The value an edit gives a hold: moved or larger, as the hold is.
fn changed(kind: &str, source: &str) -> String {
    match kind {
        "x" | "y" => format!("({source}) + 3 mm"),
        "angle" => format!("({source}) + 10 deg"),
        _ => format!("1.5 * ({source})"),
    }
}

/// Whether a constraint holds one of the sketch's measures (a place, a
/// size, an angle written with a variable), not a tie of a corner or a
/// mirror.
fn is_hold(constraint: &Value) -> bool {
    let kind = constraint["type"].as_str().unwrap_or_default();
    let value = constraint["value"].as_str().unwrap_or_default();
    match kind {
        "x" | "y" | "distance" | "radius" | "diameter" => true,
        // A tie's angle is one of these; a held angle is written with a
        // variable.
        "angle" => !["0 deg", "90 deg", "-90 deg"].contains(&value),
        _ => false,
    }
}

/// Each shape walked on a thread of its own; what was walked, merged.
#[test]
fn every_command_against_every_held_corner_and_mirror() {
    let mut walked: BTreeSet<String> = BTreeSet::new();
    let found: Vec<BTreeSet<String>> = std::thread::scope(|scope| {
        let threads: Vec<_> = shapes()
            .into_iter()
            .map(|shape| scope.spawn(move || walk_shape(&shape)))
            .collect();
        threads.into_iter().map(|t| t.join().unwrap()).collect()
    });
    for one in found {
        walked.extend(one);
    }
    let missing: Vec<&&str> = WALKED.iter().filter(|id| !walked.contains(**id)).collect();
    assert!(
        missing.is_empty(),
        "listed as walked but never walked: {missing:?}"
    );
    let registry: BTreeSet<&str> = Session::commands().iter().map(|c| c.id).collect();
    let gone: Vec<&&str> = WALKED
        .iter()
        .filter(|id| !registry.contains(**id))
        .collect();
    assert!(gone.is_empty(), "walked but not in the registry: {gone:?}");
}

/// Every walk of one shape; the commands walked.
fn walk_shape(shape: &Shape) -> BTreeSet<String> {
    let mut walked: BTreeSet<String> = BTreeSet::new();
    let dir = workdir(
        "sketch-corners-walk",
        &format!("{}-look", shape.name.replace([' ', ','], "-")),
    );
    let (mut s, made) = drawn(shape, &dir);
    let inspected = sketch_inspect(&mut s).unwrap();
    assert_eq!(
        wrong(shape, &made, &inspected).map(|(bad, _)| bad),
        Some(None),
        "{}",
        shape.name
    );
    let constraints = ids(&inspected["constraints"]);
    let all_points: Vec<Value> = points(&inspected).keys().map(|id| json!(id)).collect();
    let first = json!(shape.outline[0]);
    let second = json!(shape.outline[1]);
    let curve = inspected["entities"]
        .as_array()
        .unwrap()
        .iter()
        .find(|e| e["type"] == "line" && e["construction"] != true)
        .map(|e| e["id"].clone())
        .unwrap();
    let first_x = constraints
        .iter()
        .find(|c| c["type"] == "x")
        .map(|c| {
            json!({"sketch": "S", "constraint": c["id"], "value": changed("x", c["value"].as_str().unwrap_or("0"))})
        })
        .unwrap_or_else(|| json!({"sketch": "S"}));
    let entities: Vec<Value> = ids(&inspected["entities"])
        .iter()
        .map(|e| e["id"].clone())
        .collect();
    let far = |p: &Value| {
        let (x, y) = points(&inspected)[p.as_str().unwrap()];
        json!([x + 50.0, y + 30.0])
    };
    let near = |p: &Value| {
        let (x, y) = points(&inspected)[p.as_str().unwrap()];
        json!([x + 1.5, y - 1.0])
    };
    // The variables taken where the shape cannot follow, and back.
    let bad_values: Vec<(&str, &str)> = vec![
        ("rw", "-40 mm"),
        ("rw", "2 mm"),
        ("rh", "-20 mm"),
        ("rr", "0 mm"),
        ("rr", "30 mm"),
        ("rr", "-3 mm"),
        ("d", "0 mm"),
        ("d", "50 mm"),
        ("d", "-3 mm"),
        ("e", "30 mm"),
        ("ang", "-30 deg"),
        ("ang", "120 deg"),
        ("turn", "-60 deg"),
        ("turn", "0 deg"),
        ("turn", "180 deg"),
        ("lean", "85 deg"),
        ("lean", "0 deg"),
        ("L", "0 mm"),
        ("x1", "5 mm"),
    ];

    // Each constraint of the sketch: its value edited, it deleted, it
    // deleted and given again, it deleted and points dragged, it deleted
    // and the variables taken where the shape cannot follow.
    for c in &constraints {
        let id = c["id"].clone();
        let kind = c["type"].as_str().unwrap_or_default().to_string();
        let hold = is_hold(c);
        let untie = if hold { May::Hold } else { May::Edit };
        let delete = json!({"sketch": "S", "constraint": id});
        if let Some(source) = c["value"].as_str() {
            let edit = json!({"sketch": "S", "constraint": id, "value": changed(&kind, source)});
            walk(
                shape,
                &format!("edit-{id}"),
                &[("sketch.edit", edit, untie)],
                &mut walked,
            );
            let mut again = json!({"sketch": "S", "type": kind, "entities": c["entities"], "value": changed(&kind, source)});
            if let Some(direction) = c.get("direction") {
                again["direction"] = direction.clone();
            }
            walk(
                shape,
                &format!("again-{id}"),
                &[
                    ("sketch.delete", delete.clone(), untie),
                    ("sketch.constrain", again, untie),
                ],
                &mut walked,
            );
        }
        walk(
            shape,
            &format!("delete-{id}"),
            &[("sketch.delete", delete.clone(), untie)],
            &mut walked,
        );
        for point in [&first, &second] {
            walk(
                shape,
                &format!("delete-{id}-drag-{point}"),
                &[
                    ("sketch.delete", delete.clone(), untie),
                    (
                        "sketch.edit",
                        json!({"sketch": "S", "entity": point, "at": far(point)}),
                        untie,
                    ),
                ],
                &mut walked,
            );
        }
        let mut steps = vec![("sketch.delete", delete.clone(), untie)];
        for (name, expr) in &bad_values {
            steps.push(("variable.set", json!({"name": name, "expr": expr}), untie));
        }
        for (name, expr) in VARIABLES {
            steps.push(("variable.set", json!({"name": name, "expr": expr}), untie));
        }
        walk(shape, &format!("delete-{id}-values"), &steps, &mut walked);
    }

    // The variables taken where the shape cannot follow, one after the
    // other without going back, then all back: the shape, whole.
    {
        let mut steps = Vec::new();
        for (name, expr) in &bad_values {
            steps.push((
                "variable.set",
                json!({"name": name, "expr": expr}),
                May::Hold,
            ));
        }
        for (name, expr) in VARIABLES {
            steps.push((
                "variable.set",
                json!({"name": name, "expr": expr}),
                May::Hold,
            ));
        }
        let left = walk(shape, "values", &steps, &mut walked);
        assert_eq!(
            left.last(),
            Some(&Left::Right),
            "{}: the values back, and the shape is not",
            shape.name
        );
    }

    // Each point dragged, near and far; each entity deleted, and all of
    // them.
    for point in &all_points {
        for (how, to) in [("near", near(point)), ("far", far(point))] {
            walk(
                shape,
                &format!("drag-{how}-{point}"),
                &[(
                    "sketch.edit",
                    json!({"sketch": "S", "entity": point, "at": to}),
                    May::Hold,
                )],
                &mut walked,
            );
        }
    }
    for e in &entities {
        walk(
            shape,
            &format!("remove-{e}"),
            &[(
                "sketch.delete",
                json!({"sketch": "S", "entity": e}),
                May::Go,
            )],
            &mut walked,
        );
        // A piece taken away, then the values where the shape cannot
        // follow.
        let mut steps = vec![(
            "sketch.delete",
            json!({"sketch": "S", "entity": e}),
            May::Go,
        )];
        for (name, expr) in &bad_values {
            steps.push(("variable.set", json!({"name": name, "expr": expr}), May::Go));
        }
        walk(shape, &format!("remove-{e}-values"), &steps, &mut walked);
        // A curve made a construction curve, and back.
        walk(
            shape,
            &format!("construction-{e}"),
            &[
                (
                    "sketch.edit",
                    json!({"sketch": "S", "entity": e, "construction": true}),
                    May::Go,
                ),
                (
                    "sketch.edit",
                    json!({"sketch": "S", "entity": e, "construction": false}),
                    May::Go,
                ),
            ],
            &mut walked,
        );
    }
    let all: Vec<(&str, Value, May)> = entities
        .iter()
        .map(|e| {
            (
                "sketch.delete",
                json!({"sketch": "S", "entity": e}),
                May::Go,
            )
        })
        .collect();
    walk(shape, "remove-all", &all, &mut walked);

    // A new constraint on the shape: one that repeats a hold, one that
    // contradicts it.
    walk(
        shape,
        "constrain",
        &[
            (
                "sketch.constrain",
                json!({"sketch": "S", "type": "fixed", "entities": [first]}),
                May::Hold,
            ),
            (
                "sketch.constrain",
                json!({"sketch": "S", "type": "x", "entities": [second], "value": "77 mm"}),
                May::Hold,
            ),
        ],
        &mut walked,
    );

    // The step's own commands again on the shape, geometry added on its
    // points, and the shape repeated.
    let at = |p: &Value| p.clone();
    let adders: Vec<(&str, Value)> = vec![
        (
            "sketch.fillet",
            json!({"sketch": "S", "corners": [first], "radius": 1}),
        ),
        (
            "sketch.fillet",
            json!({"sketch": "S", "corners": [second], "radius": "1 mm"}),
        ),
        (
            "sketch.chamfer",
            json!({"sketch": "S", "corners": [first], "distance": 1}),
        ),
        (
            "sketch.chamfer",
            json!({"sketch": "S", "corners": [second], "distance": "1 mm", "angle": "40 deg"}),
        ),
        (
            "sketch.mirror",
            json!({"sketch": "S", "entities": [curve], "about": "x"}),
        ),
        (
            "sketch.mirror",
            json!({"sketch": "S", "entities": [first, second], "about": curve}),
        ),
        ("sketch.point", json!({"sketch": "S", "at": [300, 300]})),
        (
            "sketch.line",
            json!({"sketch": "S", "from": at(&first), "to": [300, 300]}),
        ),
        (
            "sketch.arc",
            json!({"sketch": "S", "center": at(&first), "start": [300, 0], "end": [0, 300]}),
        ),
        (
            "sketch.circle",
            json!({"sketch": "S", "center": at(&first), "radius": 1}),
        ),
        (
            "sketch.polyline",
            json!({"sketch": "S", "points": [at(&first), [300, 300], [300, 320]]}),
        ),
        (
            "sketch.rect",
            json!({"sketch": "S", "from": at(&first), "to": [300, 300]}),
        ),
        (
            "sketch.slot",
            json!({"sketch": "S", "centers": [at(&first), [300, 300]], "width": 2}),
        ),
        (
            "sketch.polygon",
            json!({"sketch": "S", "center": at(&first), "sides": 5, "radius": 2}),
        ),
        (
            "sketch.path",
            json!({"sketch": "S", "start": at(&first), "segments": [{"line": [300, 300]}, {"line": [300, 320]}]}),
        ),
        (
            "sketch.spline",
            json!({"sketch": "S", "control": [at(&first), [300, 300], [320, 300], [340, 320]]}),
        ),
        (
            "sketch.curve",
            json!({"sketch": "S", "x": "300 mm + t * 10 mm", "y": "t * 5 mm", "t": [0, 1]}),
        ),
        (
            "sketch.text",
            json!({"sketch": "S", "text": "Ab", "size": "5 mm", "font": "stroke", "at": [300, 300]}),
        ),
        (
            "sketch.textOnCurve",
            json!({"sketch": "S", "curve": curve, "text": "Ab", "size": "1 mm", "font": "stroke"}),
        ),
        (
            "sketch.pattern",
            json!({"sketch": "S", "entities": [curve], "count": 2, "step": ["200 mm", 0]}),
        ),
        ("sketch.create", json!({"name": "T"})),
    ];
    for (i, (id, params)) in adders.into_iter().enumerate() {
        // Then the values where the shape cannot follow, and back: what
        // was added does not let the shape fold.
        let mut steps = vec![(id, params, May::Hold)];
        for (name, expr) in bad_values.iter().take(6) {
            steps.push((
                "variable.set",
                json!({"name": name, "expr": expr}),
                May::Hold,
            ));
        }
        for (name, expr) in VARIABLES {
            steps.push((
                "variable.set",
                json!({"name": name, "expr": expr}),
                May::Hold,
            ));
        }
        walk(shape, &format!("add-{i}-{id}"), &steps, &mut walked);
    }
    {
        // A text added beside the shape, then changed.
        let dir = workdir(
            "sketch-corners-walk",
            &format!("{}-text-edit", shape.name.replace([' ', ','], "-")),
        );
        let (mut s, made) = drawn(shape, &dir);
        let text = json!({"sketch": "S", "text": "Ab", "size": "5 mm", "font": "stroke", "at": [300, 300]});
        let mut alone = true;
        step(
            &mut s,
            shape,
            &made,
            "sketch.text",
            &text,
            May::Hold,
            &mut alone,
            &mut walked,
        );
        let texts: Vec<Value> = sketch_inspect(&mut s)
            .map(|i| ids(&i["entities"]))
            .unwrap_or_default()
            .into_iter()
            .filter(|e| e["type"] == "text")
            .map(|e| e["id"].clone())
            .collect();
        let entity = texts.first().cloned().unwrap_or(json!("e1"));
        let edit = json!({"sketch": "S", "entity": entity, "text": "Cd"});
        step(
            &mut s,
            shape,
            &made,
            "sketch.textEdit",
            &edit,
            May::Hold,
            &mut alone,
            &mut walked,
        );
    }

    // The variables and the expressions the shape is written with.
    for (name, expr) in VARIABLES {
        let larger = if expr.ends_with("deg") {
            format!("1.1 * {expr}")
        } else {
            format!("1.5 * {expr}")
        };
        walk(
            shape,
            &format!("variable-{name}"),
            &[
                (
                    "variable.set",
                    json!({"name": name, "expr": larger}),
                    May::Hold,
                ),
                (
                    "variable.rename",
                    json!({"name": name, "to": format!("{name}_renamed")}),
                    May::Hold,
                ),
                (
                    "variable.delete",
                    json!({"name": format!("{name}_renamed")}),
                    May::Hold,
                ),
                (
                    "variable.delete",
                    json!({"name": format!("{name}_renamed"), "force": true}),
                    May::Hold,
                ),
                ("edit.undo", json!({}), May::Hold),
                ("edit.redo", json!({}), May::Hold),
                ("edit.undo", json!({}), May::Hold),
            ],
            &mut walked,
        );
    }
    walk(
        shape,
        "parameters",
        &[
            ("variable.publish", json!({"name": "rw"}), May::Hold),
            ("variable.publish", json!({"name": "rr"}), May::Hold),
            (
                "param.set",
                json!({"values": {"rw": "50 mm", "rr": "4 mm"}}),
                May::Hold,
            ),
            (
                "param.set",
                json!({"values": {"rw": "-50 mm", "rr": "40 mm"}}),
                May::Hold,
            ),
            (
                "param.set",
                json!({"values": {"rw": "40 mm", "rr": "3 mm"}}),
                May::Hold,
            ),
            ("variable.unpublish", json!({"name": "rw"}), May::Hold),
        ],
        &mut walked,
    );
    walk(
        shape,
        "tables",
        &[
            (
                "table.set",
                json!({"name": "t", "columns": ["k", {"name": "v", "unit": "mm"}], "rows": [["a", 5]]}),
                May::Hold,
            ),
            ("table.rename", json!({"name": "t", "to": "u"}), May::Hold),
            ("table.delete", json!({"name": "u"}), May::Hold),
        ],
        &mut walked,
    );
    for (units, keep) in [("in", "sizes"), ("cm", "numbers"), ("m", "sizes")] {
        walk(
            shape,
            &format!("units-{units}-{keep}"),
            &[
                (
                    "document.setUnit",
                    json!({"units": units, "keep": keep}),
                    May::Hold,
                ),
                (
                    "sketch.edit",
                    json!({"sketch": "S", "entity": first, "at": [1, 1]}),
                    May::Hold,
                ),
                (
                    "variable.set",
                    json!({"name": "rw", "expr": "45 mm"}),
                    May::Hold,
                ),
                (
                    "variable.set",
                    json!({"name": "rw", "expr": "-45 mm"}),
                    May::Hold,
                ),
                (
                    "variable.set",
                    json!({"name": "rw", "expr": "40 mm"}),
                    May::Hold,
                ),
                ("sketch.edit", first_x.clone(), May::Hold),
                // A corner already cut is known as one after the units
                // changed.
                (
                    shape.command,
                    {
                        let mut again = shape.params.clone();
                        again["sketch"] = json!("S");
                        again
                    },
                    May::Hold,
                ),
            ],
            &mut walked,
        );
    }
    walk(
        shape,
        "tolerance",
        &[
            ("document.setTolerance", json!({"linear": 1e-5}), May::Hold),
            (
                "variable.set",
                json!({"name": "rw", "expr": "-40 mm"}),
                May::Hold,
            ),
            (
                "variable.set",
                json!({"name": "rw", "expr": "40 mm"}),
                May::Hold,
            ),
        ],
        &mut walked,
    );

    // The sketch as a feature, and the documents.
    walk(
        shape,
        "features",
        &[
            (
                "feature.rename",
                json!({"feature": "S", "name": "S2"}),
                May::Go,
            ),
            (
                "feature.rename",
                json!({"feature": "S2", "name": "S"}),
                May::Hold,
            ),
            (
                "feature.when",
                json!({"feature": "S", "expr": 1}),
                May::Hold,
            ),
            (
                "feature.edit",
                json!({"feature": "Body", "distance": DEPTH}),
                May::Hold,
            ),
            (
                "feature.move",
                json!({"feature": "Body", "position": 0}),
                May::Hold,
            ),
            ("history.rollback", json!({"feature": "S"}), May::Hold),
            ("history.rollback", json!({"feature": null}), May::Hold),
            ("feature.suppress", json!({"feature": "S"}), May::Go),
            (
                "feature.suppress",
                json!({"feature": "S", "suppressed": false}),
                May::Hold,
            ),
            ("feature.delete", json!({"feature": "Body"}), May::Hold),
            ("feature.delete", json!({"feature": "S"}), May::Go),
            ("edit.undo", json!({}), May::Hold),
        ],
        &mut walked,
    );
    let left = walk(
        shape,
        "files",
        &[
            (
                "variable.set",
                json!({"name": "rw", "expr": "-40 mm"}),
                May::Hold,
            ),
            ("file.save", json!({"path": "shape.3dcraft"}), May::Hold),
            ("file.close", json!({}), May::Go),
            ("file.open", json!({"path": "shape.3dcraft"}), May::Hold),
            (
                "variable.set",
                json!({"name": "rw", "expr": "40 mm"}),
                May::Hold,
            ),
            ("jig.edit", json!({}), May::Hold),
        ],
        &mut walked,
    );
    // Saved where it failed (or, a mirror, the other way round), opened
    // and the width back: the shape.
    assert_eq!(
        left.get(4),
        Some(&Left::Right),
        "{}: saved, opened and the width back, and the shape is not",
        shape.name
    );
    walked
}
