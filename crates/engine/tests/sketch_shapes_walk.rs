//! Every command that can change a held shape of `sketch.slot`,
//! `sketch.polygon` or `sketch.rect`, a held corner of `sketch.fillet` or
//! `sketch.chamfer` or a mirror of `sketch.mirror`, walked against each of
//! them (the review of 2026-12-08, round three; the corners and mirrors
//! since the review of 2026-12-09: *The corners and the mirrors* below). A shape placed point by point at
//! expressions of its values had holds that did not drive it: an edit of
//! its centre or its width, or a hold deleted and given again, left the
//! shape where it was or pulled a point off it with the sketch ok, and a
//! guard in `sketch.edit` alone was got round by `sketch.delete` and
//! `sketch.constrain`. The shapes are now held by their own measures and
//! tied by signed constraints, so no command has to be guarded; this test
//! is the proof, and it fails for a command added later until that
//! command is listed here as walked or as changing no sketch.
//!
//! After every step of every walk the sketch is one of: refused (the
//! command answered an error and nothing changed), failed (the sketch
//! fails with words and its points stay where they were), or ok with the
//! shape's own relations holding (equal radii, tangent joints, sides square
//! or a whole turn over the sides apart, counter-clockwise; measured on
//! the solved points). A tie of the shape that the person deletes (an
//! `equal`, a `tangent`, a turn) or edits (a turn of 90 deg made 135)
//! leaves a sketch that is honestly what its constraints say: then also
//! ok with more than 0 degrees of freedom, or ok as edited, never ok with
//! a wrong shape at 0 degrees of freedom from a step that did not touch a
//! tie. A regeneration from nothing gives the same after every step.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;

use common::{session_in, workdir};
use craft3d_doc::{AngleUnit, Document};
use craft3d_engine::Session;
use craft3d_expr::{Dimension, Quantity};
use craft3d_math::Portable;
use serde_json::{Value, json};
use std::collections::BTreeMap;
use std::collections::BTreeSet;

// ------------------------------------------------------- the commands

/// Commands walked against every shape below.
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
    "sketch.fillet",
    "sketch.chamfer",
    "sketch.mirror",
    "sketch.path",
    "sketch.spline",
    "sketch.curve",
    "sketch.text",
    "sketch.textOnCurve",
    "sketch.textEdit",
    "sketch.create",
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
    "file.export",
    "file.import",
    "font.add",
];

/// Commands that change no sketch's entities or constraints and no
/// expression a sketch reads, each group with what it does instead.
const UNCHANGING: &[(&str, &[&str])] = &[
    (
        "answer from the document, the session or the files and change nothing in the document",
        &[
            "agent.log",
            "assembly.inspect",
            "assembly.solve",
            "assert.list",
            "cut.list",
            "datum.references",
            "document.check",
            "document.edges",
            "document.inspect",
            "document.interference",
            "document.measure",
            "file.list",
            "fold.check",
            "fold.inspect",
            "font.list",
            "material.presets",
            "measure.below",
            "measure.between",
            "measure.clearance",
            "measure.continuity",
            "measure.curvature",
            "measure.developability",
            "measure.distance",
            "measure.draft",
            "measure.floating",
            "measure.joint",
            "measure.levelFor",
            "measure.pose",
            "measure.ray",
            "measure.section",
            "measure.symmetry",
            "measure.thickness",
            "measure.through",
            "motion.check",
            "note.list",
            "output.list",
            "param.list",
            "recovery.list",
            "select.get",
            "select.query",
            "session.report",
            "session.whatsNew",
            "set.list",
            "sheetMetal.bendSequence",
            "sheetMetal.bends",
            "sketch.inspect",
            "table.list",
            "unfold.map",
        ],
    ),
    (
        "draw or show the document in a view, or render it, without changing it (view state)",
        &[
            "view.drive",
            "view.motion",
            "view.pick",
            "view.render",
            "view.replay",
            "view.scrub",
            "view.trace",
        ],
    ),
    (
        "write files under the write root and change nothing in the document",
        &["cut.export", "jig.export"],
    ),
    (
        "add or change a datum or a modelling feature after the sketches: such a feature reads a sketch's profiles or a body and stores nothing in a sketch",
        &[
            "body.split",
            "datum.axis",
            "datum.helix",
            "datum.plane",
            "datum.point",
            "feature.block",
            "feature.boolean",
            "feature.chamfer",
            "feature.cone",
            "feature.cylinder",
            "feature.deleteFace",
            "feature.developable",
            "feature.draft",
            "feature.extrude",
            "feature.fill",
            "feature.fillet",
            "feature.fold",
            "feature.loft",
            "feature.mirror",
            "feature.moveFace",
            "feature.offsetFace",
            "feature.offsetProfile",
            "feature.pattern",
            "feature.planeCut",
            "feature.plate",
            "feature.revolve",
            "feature.sheetMetal",
            "feature.shell",
            "feature.sphere",
            "feature.surface.coons",
            "feature.surface.grid",
            "feature.surface.network",
            "feature.surface.nsided",
            "feature.surface.trim",
            "feature.sweep",
            "feature.thicken",
            "feature.thread",
            "feature.tip",
            "feature.torus",
            "feature.transform",
            "feature.unfold",
            "fold.edit",
            "sheetMetal.edit",
        ],
    ),
    (
        "set what is shown, a look, a material, a note, an assertion, a named set of faces or edges, an output computed after regeneration from the bodies, the gallery's information, the selection or a baked motion: none of them is an entity, a constraint or a variable a sketch reads",
        &[
            "assert.add",
            "assert.delete",
            "assert.edit",
            "body.appearance",
            "body.material",
            "document.info",
            "face.appearance",
            "feature.visible",
            "material.preset",
            "motion.bake",
            "note.add",
            "note.delete",
            "note.edit",
            "note.reply",
            "note.resolve",
            "select.set",
            "set.define",
            "set.edit",
            "set.remove",
            "variable.measure",
            "variable.output",
        ],
    ),
    (
        "act on an assembly, whose instances are other documents placed by mates: a part's sketch is edited in its own document",
        &[
            "assembly.follow",
            "assembly.new",
            "assembly.pack",
            "assembly.reload",
            "assembly.unpack",
            "coupling.add",
            "coupling.delete",
            "instance.add",
            "instance.delete",
            "instance.edit",
            "instance.open",
            "joint.set",
            "mate.add",
            "mate.delete",
            "mate.edit",
        ],
    ),
    (
        "make, open or prove another document (a new one, a recovered file, samples of a copy) and change no sketch of the active one",
        &[
            "document.sample",
            "file.activate",
            "file.new",
            "recovery.discard",
            "recovery.open",
        ],
    ),
];

/// Every command of the registry is walked here or listed as changing no
/// sketch, each once: a command added later fails this test until it is
/// judged.
#[test]
fn every_command_is_walked_or_said_to_change_no_sketch() {
    let registry: BTreeSet<&str> = Session::commands().iter().map(|c| c.id).collect();
    let mut judged: BTreeMap<&str, &str> = BTreeMap::new();
    for id in WALKED {
        assert!(judged.insert(id, "walked").is_none(), "{id} twice");
    }
    for (reason, ids) in UNCHANGING {
        for id in *ids {
            assert!(judged.insert(id, reason).is_none(), "{id} twice");
        }
    }
    let unjudged: Vec<&&str> = registry
        .iter()
        .filter(|id| !judged.contains_key(*id))
        .collect();
    assert!(
        unjudged.is_empty(),
        "commands not judged for the held shapes (walk them in crates/engine/tests/sketch_shapes_walk.rs, or list them with what they change instead): {unjudged:?}"
    );
    let gone: Vec<&&str> = judged.keys().filter(|id| !registry.contains(*id)).collect();
    assert!(gone.is_empty(), "listed but not in the registry: {gone:?}");
}

// ----------------------------------------------------------- the shapes

#[derive(Clone, Copy, PartialEq, Debug)]
enum Kind {
    Slot,
    Rect,
    Rounded,
    Polygon(u32),
    /// Corners rounded or cut on a drawing made first (`base`).
    Corners,
    /// A half mirrored into its whole.
    Mirror,
}

struct Shape {
    name: &'static str,
    kind: Kind,
    command: &'static str,
    params: Value,
}

fn shapes() -> Vec<Shape> {
    vec![
        Shape {
            name: "slot by two written centres",
            kind: Kind::Slot,
            command: "sketch.slot",
            params: json!({"centers": [["x1", "y1"], ["x2", "y1"]], "width": "w"}),
        },
        Shape {
            name: "slot by its middle, turned",
            kind: Kind::Slot,
            command: "sketch.slot",
            params: json!({"center": ["cx", "cy"], "length": "L", "angle": "ang", "width": "w"}),
        },
        Shape {
            name: "slot of plain zeros beside a length",
            kind: Kind::Slot,
            command: "sketch.slot",
            params: json!({"centers": [[0, 0], ["20 mm", 0]], "width": 6}),
        },
        Shape {
            name: "slot between plain centres, held by its width",
            kind: Kind::Slot,
            command: "sketch.slot",
            params: json!({"centers": [[0, 0], [20, 0]], "width": "w"}),
        },
        Shape {
            name: "rounded rectangle by its centre, turned",
            kind: Kind::Rounded,
            command: "sketch.rect",
            params: json!({"center": ["cx", "cy"], "size": ["rw", "rh"], "angle": "ang", "radius": "rr"}),
        },
        Shape {
            name: "rounded rectangle by two corners",
            kind: Kind::Rounded,
            command: "sketch.rect",
            params: json!({"from": ["x1", "y1"], "to": ["rw", "rh"], "radius": "rr"}),
        },
        Shape {
            name: "rectangle by its centre, turned",
            kind: Kind::Rect,
            command: "sketch.rect",
            params: json!({"center": ["cx", "cy"], "size": ["rw", "rh"], "angle": "ang"}),
        },
        Shape {
            name: "hexagon about a written centre, turned",
            kind: Kind::Polygon(6),
            command: "sketch.polygon",
            params: json!({"center": ["cx", "cy"], "sides": 6, "radius": "pr", "angle": "ang"}),
        },
    ]
}

const VARIABLES: &[(&str, &str)] = &[
    ("x1", "0 mm"),
    ("y1", "0 mm"),
    ("x2", "20 mm"),
    ("w", "6 mm"),
    ("cx", "5 mm"),
    ("cy", "-3 mm"),
    ("L", "20 mm"),
    ("ang", "30 deg"),
    ("rw", "40 mm"),
    ("rh", "20 mm"),
    ("rr", "3 mm"),
    ("pr", "10 mm"),
];

/// A document with the shape alone in sketch `S`, extruded as `Body`,
/// saving and opening in `dir`; and the shape's answer.
fn drawn(shape: &Shape, dir: &std::path::Path) -> (Session, Value) {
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
    for (id, mut params) in base(shape) {
        params["sketch"] = json!("S");
        ok(&mut s, id, params);
    }
    let mut params = shape.params.clone();
    params["sketch"] = json!("S");
    let made = ok(&mut s, shape.command, params);
    assert_eq!(made["status"], "ok", "{}: {made}", shape.name);
    assert_eq!(made["dof"], 0, "{}: {made}", shape.name);
    let body = ok(
        &mut s,
        "feature.extrude",
        json!({"sketch": "S", "distance": 2, "name": "Body"}),
    );
    assert_eq!(body["status"], "ok", "{}: {body}", shape.name);
    (s, made)
}

// ------------------------------------------- what is measured after a step

fn points(inspected: &Value) -> BTreeMap<String, (f64, f64)> {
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

fn sub(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    (a.0 - b.0, a.1 - b.1)
}

fn dot(a: (f64, f64), b: (f64, f64)) -> f64 {
    a.0 * b.0 + a.1 * b.1
}

fn cross(a: (f64, f64), b: (f64, f64)) -> f64 {
    a.0 * b.1 - a.1 * b.0
}

fn length(a: (f64, f64)) -> f64 {
    dot(a, a).sqrt()
}

/// Whether the shape `made` of kind `kind` holds its own relations in
/// `inspected`: `None` when one of its entities is gone, else the first
/// relation that does not hold.
fn wrong(kind: Kind, made: &Value, inspected: &Value) -> Option<Option<String>> {
    if matches!(kind, Kind::Corners | Kind::Mirror) {
        return wrong_corner_or_mirror(kind, made, inspected);
    }
    let at = points(inspected);
    let p = |id: &Value| id.as_str().and_then(|id| at.get(id)).copied();
    let all = |list: &Value| -> Option<Vec<(f64, f64)>> { ids(list).iter().map(p).collect() };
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
    match kind {
        Kind::Slot => {
            let pts = all(&made["points"])?;
            let cs = all(&made["centers"])?;
            let (&[p1, p2, p3, p4], &[c1, c2]) = (pts.as_slice(), cs.as_slice()) else {
                return None;
            };
            let v = sub(p1, c1);
            let way = sub(c2, c1);
            need(length(v) > tol, "the width is not 0");
            need(length(way) > tol, "the centres are apart");
            need(
                dot(v, way).abs() <= tol * length(way),
                "the ends square to the centre line",
            );
            for (q, want, what) in [
                (sub(p2, c2), v, "points[1] beside centers[1]"),
                (sub(p3, c2), (-v.0, -v.1), "points[2] across centers[1]"),
                (sub(p4, c1), (-v.0, -v.1), "points[3] across centers[0]"),
            ] {
                need(length(sub(q, want)) <= tol, what);
            }
            need(cross(way, v) < 0.0, "points[0] on the right of the way");
        }
        Kind::Rect => {
            let pts = all(&made["points"])?;
            let centre = p(&made["center"])?;
            need(pts.len() == 4, "four corners");
            for i in 0..pts.len() {
                let e1 = sub(pts[(i + 1) % 4], pts[i]);
                let e2 = sub(pts[(i + 2) % 4], pts[(i + 1) % 4]);
                need(length(e1) > tol, "a side of length");
                need(
                    dot(e1, e2).abs() <= tol * length(e1).max(length(e2)),
                    "square corners",
                );
                need(cross(e1, e2) > 0.0, "counter-clockwise");
            }
            let middle = ((pts[0].0 + pts[2].0) / 2.0, (pts[0].1 + pts[2].1) / 2.0);
            need(
                length(sub(middle, centre)) <= tol,
                "the centre in the middle",
            );
        }
        Kind::Rounded => {
            let lines = ids(&made["lines"]);
            let arcs = ids(&made["arcs"]);
            let mut radius: Option<f64> = None;
            for arc in &arcs {
                let a = entity(inspected, arc)?;
                let (c, s, e) = (p(&a["center"])?, p(&a["start"])?, p(&a["end"])?);
                let (rs, re) = (length(sub(s, c)), length(sub(e, c)));
                need((rs - re).abs() <= tol, "an arc's ends at one radius");
                let r = *radius.get_or_insert(rs);
                need((rs - r).abs() <= tol, "the arcs equal");
                need(rs > tol, "a radius of length");
                need(dot(sub(s, c), sub(e, c)).abs() <= tol * rs, "a quarter arc");
                need(
                    cross(sub(s, c), sub(e, c)) > 0.0,
                    "the arc round the outside",
                );
                for line in &lines {
                    let l = entity(inspected, line)?;
                    let (ls, le) = (p(&l["start"])?, p(&l["end"])?);
                    let dir = sub(le, ls);
                    for (end, joint) in [(&a["start"], s), (&a["end"], e)] {
                        if end == &l["start"] || end == &l["end"] {
                            need(
                                dot(sub(joint, c), dir).abs() <= tol * length(dir),
                                "a side tangent to its arc",
                            );
                        }
                    }
                }
            }
            for (i, first) in lines.iter().enumerate() {
                for second in lines.iter().skip(i + 1) {
                    let (a, b) = (entity(inspected, first)?, entity(inspected, second)?);
                    let da = sub(p(&a["end"])?, p(&a["start"])?);
                    let db = sub(p(&b["end"])?, p(&b["start"])?);
                    let size = length(da) * length(db);
                    need(
                        dot(da, db).abs() <= tol * size || cross(da, db).abs() <= tol * size,
                        "sides square or parallel",
                    );
                }
            }
        }
        Kind::Polygon(n) => {
            let pts = all(&made["points"])?;
            let centre = p(&made["center"])?;
            let n = usize::try_from(n).unwrap();
            need(pts.len() == n, "its corners");
            let r = length(sub(pts[0], centre));
            let side = length(sub(pts[1], pts[0]));
            let turn = 2.0 * std::f64::consts::PI / n as f64;
            for i in 0..n {
                let e1 = sub(pts[(i + 1) % n], pts[i]);
                let e2 = sub(pts[(i + 2) % n], pts[(i + 1) % n]);
                need(
                    (length(sub(pts[i], centre)) - r).abs() <= tol,
                    "corners on one circle",
                );
                need((length(e1) - side).abs() <= tol, "equal sides");
                need(cross(e1, e2) > 0.0, "counter-clockwise");
                // cos of the turn from one side to the next, without a
                // trigonometric function of the platform: from the
                // regular polygon's own corners.
                let want = dot(sub(pts[1], pts[0]), sub(pts[2], pts[1]));
                need((dot(e1, e2) - want).abs() <= tol * side, "every turn alike");
            }
            need(side > tol && turn > 0.0, "a side of length");
        }
        Kind::Corners | Kind::Mirror => {}
    }
    Some(bad)
}

// ------------------------------------- the holds against the shape's size

/// The document as the session holds it, read back from its bytes.
fn document(s: &Session) -> Option<Document> {
    craft3d_format::from_bytes(&s.document_bytes()?).ok()
}

/// What expression `source` evaluates to in `doc` now, as regeneration
/// reads a hold: a length in the document's unit (a plain number in it as
/// it stands), an angle in radians (a plain number in the document's
/// angle unit). `None` for one that does not evaluate.
fn value_of(doc: &Document, source: &str, angle: bool) -> Option<f64> {
    let q = doc
        .variable_table()
        .ok()?
        .evaluate()
        .evaluate(source)
        .ok()?;
    if angle {
        if q.dimension == Dimension::ANGLE {
            Some(q.value)
        } else if q.dimension.is_dimensionless() {
            Some(match doc.units.angle {
                AngleUnit::Degree => q.value.to_radians(),
                AngleUnit::Radian => q.value,
            })
        } else {
            None
        }
    } else if q.dimension == Dimension::LENGTH {
        let per_mm = Quantity::new(1.0, Dimension::LENGTH)
            .to_unit(doc.units.length.as_expr_unit())
            .ok()?;
        Some(q.value * per_mm)
    } else if q.dimension.is_dimensionless() {
        Some(q.value)
    } else {
        None
    }
}

fn line_of(inspected: &Value, id: &Value) -> Option<((f64, f64), (f64, f64))> {
    let at = points(inspected);
    let l = entity(inspected, id)?;
    if l["type"] != "line" {
        return None;
    }
    let p = |v: &Value| v.as_str().and_then(|v| at.get(v)).copied();
    Some((p(&l["start"])?, p(&l["end"])?))
}

fn radius_of(inspected: &Value, id: &Value) -> Option<f64> {
    let at = points(inspected);
    let e = entity(inspected, id)?;
    let p = |v: &Value| v.as_str().and_then(|v| at.get(v)).copied();
    match e["type"].as_str()? {
        "arc" => Some(length(sub(p(&e["start"])?, p(&e["center"])?))),
        "circle" => e["radius"].as_f64(),
        _ => None,
    }
}

/// The direction of a line, as an angle.
fn way(line: ((f64, f64), (f64, f64))) -> f64 {
    let d = sub(line.1, line.0);
    d.1.patan2(d.0)
}

/// `a - b` as an angle, into (-pi, pi].
fn turn_between(a: f64, b: f64) -> f64 {
    let full = 2.0 * std::f64::consts::PI;
    let d = a - b;
    d - full * (d / full).round()
}

/// What a hold of type `kind` on `entities` measures on the solved
/// points: `None` for one this test does not measure.
fn measured(
    inspected: &Value,
    kind: &str,
    entities: &[Value],
    direction: Option<&str>,
) -> Option<f64> {
    let at = points(inspected);
    let p = |v: &Value| v.as_str().and_then(|v| at.get(v)).copied();
    let first = entities.first()?;
    match (kind, entities.len()) {
        ("x", 1) => p(first).map(|q| q.0),
        ("y", 1) => p(first).map(|q| q.1),
        ("radius", 1) => radius_of(inspected, first),
        ("diameter", 1) => radius_of(inspected, first).map(|r| 2.0 * r),
        ("distance", 1) => line_of(inspected, first).map(|(a, b)| length(sub(b, a))),
        ("distance", 2) => {
            let second = entities.get(1)?;
            match (
                p(first),
                p(second),
                line_of(inspected, first),
                line_of(inspected, second),
            ) {
                (Some(a), Some(b), _, _) => {
                    let d = sub(b, a);
                    Some(match direction {
                        Some("horizontal") => d.0.abs(),
                        Some("vertical") => d.1.abs(),
                        _ => length(d),
                    })
                }
                (Some(q), None, _, Some(l)) | (None, Some(q), Some(l), _) => {
                    let d = sub(l.1, l.0);
                    Some(cross(d, sub(q, l.0)).abs() / length(d))
                }
                (None, None, Some(a), Some(b)) => {
                    let d = sub(b.1, b.0);
                    Some(cross(d, sub(a.0, b.0)).abs() / length(d))
                }
                _ => None,
            }
        }
        ("angle", 2) => {
            let (a, b) = (
                line_of(inspected, first)?,
                line_of(inspected, entities.get(1)?)?,
            );
            Some(turn_between(way(b), way(a)))
        }
        _ => None,
    }
}

/// The first hold of the sketch whose value, as its expression has it
/// now, the solved points do not measure: every hold binds the geometry
/// it names.
fn unbound(inspected: &Value, doc: &Document) -> Option<String> {
    let scale = points(inspected)
        .values()
        .map(|&(x, y)| x.abs().max(y.abs()))
        .fold(1.0, f64::max);
    for c in ids(&inspected["constraints"]) {
        let (Some(kind), Some(source)) = (c["type"].as_str(), c["value"].as_str()) else {
            continue;
        };
        let angle = kind == "angle";
        let (Some(want), Some(found)) = (
            value_of(doc, source, angle),
            measured(
                inspected,
                kind,
                &ids(&c["entities"]),
                c["direction"].as_str(),
            ),
        ) else {
            continue;
        };
        let off = if angle {
            turn_between(found, want).abs() > 1e-7
        } else {
            (found - want.abs()).abs() > 1e-7 * scale.max(want.abs())
                && (found - want).abs() > 1e-7 * scale.max(want.abs())
        };
        if off {
            return Some(format!(
                "{} {kind} `{source}` holds {want}, the points measure {found}",
                c["id"]
            ));
        }
    }
    None
}

/// The holds of the shape `made` of kind `kind` in `inspected` that hold
/// its measures on its outline (the slot's centres, length, width and
/// angle; the rectangle's centre and sizes; the polygon's centre, radius
/// and first corner's direction): each with what the outline measures.
/// A hold not there (deleted) is not in the list.
fn outline_holds(kind: Kind, made: &Value, inspected: &Value) -> Vec<(Value, f64)> {
    let at = points(inspected);
    let p = |v: &Value| v.as_str().and_then(|v| at.get(v)).copied();
    let holds = ids(&inspected["constraints"]);
    let on = |kind: &str, entities: Value| -> Option<Value> {
        holds
            .iter()
            .find(|c| c["type"] == kind && c["entities"] == entities)
            .cloned()
    };
    let mut out = Vec::new();
    match kind {
        Kind::Slot => {
            let (Some(c1), Some(c2), Some(p1), Some(p4)) = (
                p(&made["centers"][0]),
                p(&made["centers"][1]),
                p(&made["points"][0]),
                p(&made["points"][3]),
            ) else {
                return out;
            };
            if let Some(c) = on("diameter", json!([made["arcs"][0]])) {
                out.push((c, length(sub(p1, p4))));
            }
            let middle = ((c1.0 + c2.0) / 2.0, (c1.1 + c2.1) / 2.0);
            if let Some(m) = made.get("center") {
                if let Some(c) = on("x", json!([m])) {
                    out.push((c, middle.0));
                }
                if let Some(c) = on("y", json!([m])) {
                    out.push((c, middle.1));
                }
            }
        }
        Kind::Rect => {
            if let (Some(a), Some(b), Some(m)) = (
                p(&made["points"][0]),
                p(&made["points"][2]),
                made.get("center"),
            ) {
                let middle = ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0);
                if let Some(c) = on("x", json!([m])) {
                    out.push((c, middle.0));
                }
                if let Some(c) = on("y", json!([m])) {
                    out.push((c, middle.1));
                }
            }
        }
        Kind::Rounded => {
            let centres: Option<Vec<(f64, f64)>> = ids(&made["centers"]).iter().map(&p).collect();
            if let (Some(centres), Some(m)) = (centres, made.get("center"))
                && !centres.is_empty()
            {
                let n = centres.len() as f64;
                let middle = (
                    centres.iter().map(|c| c.0).sum::<f64>() / n,
                    centres.iter().map(|c| c.1).sum::<f64>() / n,
                );
                if let Some(c) = on("x", json!([m])) {
                    out.push((c, middle.0));
                }
                if let Some(c) = on("y", json!([m])) {
                    out.push((c, middle.1));
                }
            }
        }
        Kind::Polygon(_) => {
            let corners: Option<Vec<(f64, f64)>> = ids(&made["points"]).iter().map(&p).collect();
            let Some(corners) = corners.filter(|c| !c.is_empty()) else {
                return out;
            };
            let n = corners.len() as f64;
            let middle = (
                corners.iter().map(|c| c.0).sum::<f64>() / n,
                corners.iter().map(|c| c.1).sum::<f64>() / n,
            );
            let m = &made["center"];
            if let Some(c) = on("x", json!([m])) {
                out.push((c, middle.0));
            }
            if let Some(c) = on("y", json!([m])) {
                out.push((c, middle.1));
            }
            if let Some(c) = on("radius", json!([made["construction"][0]])) {
                out.push((c, length(sub(corners[0], middle))));
            }
            // The first corner's direction from the middle, from the line
            // the angle is measured from.
            if let Some(c) = holds.iter().find(|c| {
                c["type"] == "angle" && c["entities"].get(1) == made["construction"].get(1)
            }) && let Some(from) = c["entities"].get(0).and_then(|e| line_of(inspected, e))
            {
                let spoke = sub(corners[0], middle);
                out.push((c.clone(), turn_between(spoke.1.patan2(spoke.0), way(from))));
            }
        }
        Kind::Corners => corner_holds(made, inspected, &holds, &mut out),
        // A mirror's ties have no values: its images are measured against
        // their originals in `wrong_corner_or_mirror`.
        Kind::Mirror => {}
    }
    out
}

/// The first outline measure that is not what its hold holds now.
fn off_outline(kind: Kind, made: &Value, inspected: &Value, doc: &Document) -> Option<String> {
    let scale = points(inspected)
        .values()
        .map(|&(x, y)| x.abs().max(y.abs()))
        .fold(1.0, f64::max);
    for (c, found) in outline_holds(kind, made, inspected) {
        let (Some(kind), Some(source)) = (c["type"].as_str(), c["value"].as_str()) else {
            continue;
        };
        let angle = kind == "angle";
        let Some(want) = value_of(doc, source, angle) else {
            continue;
        };
        let off = if angle {
            turn_between(found, want).abs() > 1e-7
        } else {
            (found - want).abs() > 1e-7 * scale.max(want.abs())
        };
        if off {
            return Some(format!(
                "the shape's {kind} held by {} at `{source}` is {want}, its outline measures {found}",
                c["id"]
            ));
        }
    }
    None
}

/// The holds a held shape of kind `kind` must have when drawn, on its own
/// outline or the points it is placed by: their roles, any missing.
fn missing_holds(kind: Kind, made: &Value, inspected: &Value) -> Vec<&'static str> {
    let holds = ids(&inspected["constraints"]);
    let has = |kind: &str, entities: Value| {
        holds
            .iter()
            .any(|c| c["type"] == kind && c["entities"] == entities)
    };
    let mut missing = Vec::new();
    let mut need = |there: bool, role: &'static str| {
        if !there {
            missing.push(role);
        }
    };
    match kind {
        Kind::Slot => {
            need(
                has("diameter", json!([made["arcs"][0]])),
                "the width, the diameter of arcs[0]",
            );
            match made.get("center") {
                Some(m) => {
                    need(
                        has("x", json!([m])) && has("y", json!([m])),
                        "the middle's x and y",
                    );
                    need(
                        has("distance", json!([made["construction"][0]])),
                        "the length of the centre line",
                    );
                }
                None => {
                    for c in ids(&made["centers"]) {
                        need(
                            has("x", json!([c])) && has("y", json!([c])),
                            "a centre's x and y",
                        );
                    }
                }
            }
        }
        Kind::Rect | Kind::Rounded => {
            match made.get("center") {
                Some(m) => need(
                    has("x", json!([m])) && has("y", json!([m])),
                    "the centre's x and y",
                ),
                None => {
                    for c in ids(&made["corners"]) {
                        need(
                            has("x", json!([c])) && has("y", json!([c])),
                            "a corner's x and y",
                        );
                    }
                }
            }
            if kind == Kind::Rounded {
                need(
                    has("radius", json!([made["arcs"][0]])),
                    "the radius of arcs[0]",
                );
            }
        }
        Kind::Polygon(_) => {
            let m = &made["center"];
            need(
                has("x", json!([m])) && has("y", json!([m])),
                "the centre's x and y",
            );
            need(
                has("radius", json!([made["construction"][0]])),
                "the radius of the circle through the corners",
            );
        }
        Kind::Corners => {
            if let Some(arcs) = made.get("arcs") {
                need(has("radius", json!([arcs[0]])), "the radius of arcs[0]");
            } else {
                for (i, corner) in ids(&made["corners"]).iter().enumerate() {
                    need(
                        has("distance", json!([corner, made["points"][i][0]])),
                        "a cut's distance along its first line",
                    );
                    let cut = &made["lines"][i];
                    need(
                        has("distance", json!([corner, made["points"][i][1]]))
                            || holds
                                .iter()
                                .any(|c| c["type"] == "angle" && &c["entities"][1] == cut),
                        "a cut's second distance or its angle",
                    );
                }
            }
        }
        Kind::Mirror => {
            let about = &made["about"];
            // (A point on the mirror line is its own image.)
            for pair in ids(&made["points"])
                .into_iter()
                .filter(|pair| pair[0] != pair[1])
            {
                need(
                    holds.iter().any(|c| {
                        c["type"] == "symmetric"
                            && ids(&c["entities"]).contains(&pair[0])
                            && ids(&c["entities"]).contains(&pair[1])
                            && ids(&c["entities"]).contains(about)
                    }),
                    "an image point symmetric to its original",
                );
            }
            let line = entity(inspected, about);
            for shared in ids(&made["shared"]) {
                let end = line.is_some_and(|l| l["start"] == shared || l["end"] == shared);
                need(
                    end || has("pointOn", json!([shared, about])),
                    "a shared point held on the mirror line",
                );
            }
        }
    }
    missing
}

/// The area the sketch's outline (its lines and arcs that are not
/// construction) bounds, when they make one closed loop: by Green's
/// theorem, each line from `p` to `q` adding `(p x q) / 2` and each arc
/// its sector's share, the loop followed from curve to curve by their
/// shared points. `None` for curves that are not one loop.
fn profile_area(inspected: &Value) -> Option<f64> {
    let at = points(inspected);
    let p = |v: &Value| v.as_str().and_then(|v| at.get(v)).copied();
    // Each curve as (start, end, its share of the area run forward).
    let mut curves: Vec<(String, String, f64)> = Vec::new();
    for e in ids(&inspected["entities"]) {
        if e["construction"] == true {
            continue;
        }
        let (Some(start), Some(end)) = (e["start"].as_str(), e["end"].as_str()) else {
            continue;
        };
        let (a, b) = (p(&e["start"])?, p(&e["end"])?);
        let share = match e["type"].as_str() {
            Some("line") => cross(a, b) / 2.0,
            Some("arc") => {
                let c = p(&e["center"])?;
                let r = length(sub(a, c));
                let (t0, t1) = ((a.1 - c.1).patan2(a.0 - c.0), (b.1 - c.1).patan2(b.0 - c.0));
                let full = 2.0 * std::f64::consts::PI;
                let mut sweep = t1 - t0;
                while sweep <= 0.0 {
                    sweep += full;
                }
                let t1 = t0 + sweep;
                (r * r * sweep + c.0 * r * (t1.psin() - t0.psin())
                    - c.1 * r * (t1.pcos() - t0.pcos()))
                    / 2.0
            }
            _ => continue,
        };
        curves.push((start.to_string(), end.to_string(), share));
    }
    let (first_start, mut at_point, mut area) = {
        let (s, e, a) = curves.first()?;
        (s.clone(), e.clone(), *a)
    };
    let mut used = vec![false; curves.len()];
    *used.first_mut()? = true;
    while at_point != first_start {
        let (i, forward) = curves
            .iter()
            .enumerate()
            .filter(|(i, _)| !used[*i])
            .find_map(|(i, (s, e, _))| {
                if *s == at_point {
                    Some((i, true))
                } else if *e == at_point {
                    Some((i, false))
                } else {
                    None
                }
            })?;
        used[i] = true;
        let (s, e, share) = &curves[i];
        area += if forward { *share } else { -*share };
        at_point = if forward { e.clone() } else { s.clone() };
    }
    used.iter().all(|&u| u).then_some(area.abs())
}

/// After a tie's own value is edited, the body: built and valid, its
/// volume the area the solved outline bounds times its depth (2), or the
/// body failed in words.
fn judge_body(s: &mut Session, inspected: &Value, what: &str) {
    let Ok(document) = s.execute("document.inspect", &json!({})) else {
        return;
    };
    let Some(feature) = document["features"]
        .as_array()
        .and_then(|f| f.iter().find(|f| f["name"] == "Body"))
    else {
        return;
    };
    match feature["status"].as_str() {
        Some("ok") => {
            let body = document["bodies"]
                .as_array()
                .and_then(|b| b.iter().find(|b| b["name"] == "Body"));
            assert!(
                body.is_some_and(|b| b["valid"] == true),
                "{what}: the body of the edited shape is not valid: {body:?}"
            );
            if let (Some(area), Some(volume)) = (
                profile_area(inspected),
                body.and_then(|b| b["volume"].as_f64()),
            ) {
                assert!(
                    (volume - 2.0 * area).abs() <= 1e-6 * volume.max(1.0),
                    "{what}: the body's volume {volume}, the outline bounds {area} at a depth of 2"
                );
            }
        }
        Some("failed") => {
            assert!(
                feature["error"].as_str().is_some_and(|e| !e.is_empty()),
                "{what}: the body failed with no words: {feature}"
            );
        }
        _ => {}
    }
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
    /// its relations (a tie of it edited).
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
    /// Also edited or untied: a tie's own value is changed.
    Edit,
    /// Also gone or untied: the shape, part of it or its sketch is taken
    /// away, or another document is made active.
    Go,
}

/// The points of sketch `S` as the document keeps them (where the next
/// solve starts), by number: `document.inspect` gives each feature's
/// parameters as stored.
fn stored(s: &mut Session) -> BTreeMap<u64, (f64, f64)> {
    let Ok(document) = s.execute("document.inspect", &json!({})) else {
        return BTreeMap::new();
    };
    let Some(sketch) = document["features"]
        .as_array()
        .and_then(|f| f.iter().find(|f| f["name"] == "S"))
    else {
        return BTreeMap::new();
    };
    sketch["params"]["entities"]
        .as_array()
        .map(|all| {
            all.iter()
                .filter(|e| e["geometry"]["type"] == "point")
                .filter_map(|e| {
                    Some((
                        e["id"].as_u64()?,
                        (e["geometry"]["x"].as_f64()?, e["geometry"]["y"].as_f64()?),
                    ))
                })
                .collect()
        })
        .unwrap_or_default()
}

fn sketch_inspect(s: &mut Session) -> Option<Value> {
    s.execute("sketch.inspect", &json!({"sketch": "S"})).ok()
}

/// Runs one step and says what it left, failing the test where it is not
/// what `may` allows.
fn step(
    s: &mut Session,
    shape: &Shape,
    made: &Value,
    id: &str,
    params: &Value,
    may: May,
    walked: &mut BTreeSet<String>,
) -> Left {
    walked.insert(id.to_string());
    let what = format!("{}: {id} {params}", shape.name);
    let before = sketch_inspect(s);
    let kept = stored(s);
    let answer = s.execute(id, params);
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
                // Nothing stored: the points the document keeps are where
                // they were (what `sketch.inspect` shows of a failed sketch
                // is the failed solve's), but for a dragged point, which
                // keeps where it was dragged to as where the next solve
                // starts.
                let dragged = params
                    .get("at")
                    .and(params["entity"].as_str())
                    .and_then(|e| e.strip_prefix('e'))
                    .and_then(|n| n.parse::<u64>().ok());
                let now = stored(s);
                for (point, place) in &kept {
                    if let Some(now) = now.get(point)
                        && Some(*point) != dragged
                    {
                        assert_eq!(now, place, "{what}: failed, and e{point} was stored moved");
                    }
                }
                Left::Failed
            }
            _ => match wrong(shape.kind, made, inspected) {
                None => Left::Gone,
                Some(None) => {
                    // Its form, and its size, place and angle as its holds
                    // hold them now (the review's round four): every hold
                    // binds the points it names, and, unless a tie or a
                    // piece of the shape has been taken away (a midpoint
                    // deleted frees the slot from its middle's hold), the
                    // outline measures what the shape's own holds say.
                    if let Some(doc) = document(s) {
                        if let Some(bad) = unbound(inspected, &doc) {
                            panic!("{what}: right in form, but {bad}");
                        }
                        if may == May::Hold
                            && let Some(bad) = off_outline(shape.kind, made, inspected, &doc)
                        {
                            panic!("{what}: right in form, but {bad}");
                        }
                    }
                    Left::Right
                }
                Some(Some(relation)) => {
                    let dof = inspected["dof"].as_u64().unwrap_or(0);
                    let left = if dof > 0 { Left::Untied } else { Left::Edited };
                    let allowed = match may {
                        May::Hold => false,
                        May::Untie | May::Go => left == Left::Untied,
                        May::Edit => true,
                    };
                    assert!(
                        allowed,
                        "{what}: the sketch ok at {dof} degrees of freedom and not the shape ({relation} does not hold): {inspected}"
                    );
                    if let Some(doc) = document(s)
                        && let Some(bad) = unbound(inspected, &doc)
                    {
                        panic!("{what}: {left:?}, and {bad}");
                    }
                    if left == Left::Edited {
                        judge_body(s, inspected, &what);
                    }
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

/// An empty scratch directory for the walk `case` of `shape`, named after
/// both with every character but `A-Z a-z 0-9 . _ -` written `-`, one for
/// one: a case can name an id as JSON writes it, in double quotes
/// (`remove-"e3"`), which Windows refuses in a file name. The ids are `e`
/// or `c` and digits, so the names stay as distinct as the cases.
fn scratch(shape: &Shape, case: &str) -> std::path::PathBuf {
    let name: String = format!("{}-{case}", shape.name)
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || matches!(c, '.' | '_' | '-') {
                c
            } else {
                '-'
            }
        })
        .collect();
    workdir("sketch-shapes-walk", &name)
}

fn walk(shape: &Shape, case: &str, steps: &[(&str, Value, May)], walked: &mut BTreeSet<String>) {
    let dir = scratch(shape, case);
    let (mut s, made) = drawn(shape, &dir);
    for (id, params, may) in steps {
        step(&mut s, shape, &made, id, params, *may, walked);
    }
}

/// The value an edit gives a hold: moved or larger, as the hold is.
fn changed(kind: &str, source: &str) -> String {
    match kind {
        "x" | "y" => format!("({source}) + 3 mm"),
        "angle" => format!("({source}) + 10 deg"),
        _ => format!("1.5 * ({source})"),
    }
}

/// Whether a constraint of a shape holds one of its own measures (a
/// place, a size, its angle), not a tie of the shape: an `x`, `y`,
/// `distance`, `radius` or `diameter`, or an `angle` measured from the
/// line the shape's answer gives as ending at its centre (the horizontal
/// construction line every held angle is measured from); every other
/// angle is a turn of the shape.
fn is_hold(constraint: &Value, made: &Value, inspected: &Value) -> bool {
    match constraint["type"].as_str().unwrap_or_default() {
        "x" | "y" | "distance" | "radius" | "diameter" => true,
        "angle" => {
            constraint["entities"]
            .get(0)
            .and_then(|line| entity(inspected, line))
            .is_some_and(|line| {
                line["type"] == "line"
                    && line["construction"] == true
                    && made.get("center").is_some_and(|c| &line["end"] == c)
            })
            // The held angle of a cut corner (an answer with `sides`):
            // from its first line's tie to the cut itself.
            || (made.get("sides").is_some()
                && ids(&made["lines"]).contains(&constraint["entities"][1]))
        }
        _ => false,
    }
}

/// Each shape walked on a thread of its own; what was walked, merged.
#[test]
fn every_command_against_every_held_shape() {
    let mut walked: BTreeSet<String> = BTreeSet::new();
    let found: Vec<BTreeSet<String>> = std::thread::scope(|scope| {
        let threads: Vec<_> = shapes()
            .into_iter()
            .chain(corners_and_mirrors())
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
}

/// Every walk of one shape; the commands walked.
fn walk_shape(shape: &Shape) -> BTreeSet<String> {
    let mut walked: BTreeSet<String> = BTreeSet::new();
    {
        let dir = scratch(shape, "look");
        let (mut s, made) = drawn(shape, &dir);
        let inspected = sketch_inspect(&mut s).unwrap();
        assert_eq!(
            wrong(shape.kind, &made, &inspected),
            Some(None),
            "{}",
            shape.name
        );
        let missing = missing_holds(shape.kind, &made, &inspected);
        assert!(
            missing.is_empty(),
            "{}: drawn without its own holds of {missing:?}",
            shape.name
        );
        let constraints = ids(&inspected["constraints"]);
        let shape_points: Vec<Value> = points(&inspected).keys().map(|id| json!(id)).collect();
        let (first, centre, curve) = handles(shape.kind, &made);
        let lines = made.get("lines").cloned().unwrap_or(json!([curve]));
        // An edit of the first x the shape holds, as round three's p20
        // made after a unit change.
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

        // Each constraint of the shape: its value edited, it deleted, it
        // deleted and given again, it deleted and a point dragged.
        for c in &constraints {
            let id = c["id"].clone();
            let kind = c["type"].as_str().unwrap_or_default().to_string();
            let hold = is_hold(c, &made, &inspected);
            let untie = if hold { May::Hold } else { May::Untie };
            let delete = json!({"sketch": "S", "constraint": id});
            if let Some(source) = c["value"].as_str() {
                let edit =
                    json!({"sketch": "S", "constraint": id, "value": changed(&kind, source)});
                walk(
                    shape,
                    &format!("edit-{id}"),
                    &[(
                        "sketch.edit",
                        edit,
                        if hold { May::Hold } else { May::Edit },
                    )],
                    &mut walked,
                );
                let mut again = json!({"sketch": "S", "type": kind, "entities": c["entities"], "value": changed(&kind, source)});
                if let Some(direction) = c.get("direction") {
                    again["direction"] = direction.clone();
                }
                let given = if hold { May::Hold } else { May::Edit };
                walk(
                    shape,
                    &format!("again-{id}"),
                    &[
                        ("sketch.delete", delete.clone(), May::Hold),
                        ("sketch.constrain", again, given),
                    ],
                    &mut walked,
                );
            }
            walk(
                shape,
                &format!("delete-{id}"),
                &[("sketch.delete", delete.clone(), May::Hold)],
                &mut walked,
            );
            for point in [&first, &centre] {
                walk(
                    shape,
                    &format!("delete-{id}-drag-{point}"),
                    &[
                        ("sketch.delete", delete.clone(), May::Hold),
                        (
                            "sketch.edit",
                            json!({"sketch": "S", "entity": point, "at": far(point)}),
                            untie,
                        ),
                    ],
                    &mut walked,
                );
            }
        }

        // Each point dragged far; each entity deleted, and all of them.
        for point in &shape_points {
            walk(
                shape,
                &format!("drag-{point}"),
                &[(
                    "sketch.edit",
                    json!({"sketch": "S", "entity": point, "at": far(point)}),
                    May::Hold,
                )],
                &mut walked,
            );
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
        }
        // A piece of the shape taken away, then its sizes below 0 (round
        // three's p20: the width's circle deleted, the width at -6).
        for e in &entities {
            let mut steps = vec![(
                "sketch.delete",
                json!({"sketch": "S", "entity": e}),
                May::Go,
            )];
            for name in ["w", "pr", "rr", "L", "rw"] {
                steps.push((
                    "variable.set",
                    json!({"name": name, "expr": "-6 mm"}),
                    May::Go,
                ));
            }
            walk(shape, &format!("remove-{e}-below-0"), &steps, &mut walked);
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
                    json!({"sketch": "S", "type": "x", "entities": [centre], "value": "77 mm"}),
                    May::Hold,
                ),
            ],
            &mut walked,
        );

        // Geometry added on the shape's points, and the shape repeated.
        let at = |p: &Value| p.clone();
        let adders: Vec<(&str, Value)> = vec![
            ("sketch.point", json!({"sketch": "S", "at": [300, 300]})),
            (
                "sketch.line",
                json!({"sketch": "S", "from": at(&first), "to": [300, 300]}),
            ),
            (
                "sketch.arc",
                json!({"sketch": "S", "center": at(&centre), "start": [300, 0], "end": [0, 300]}),
            ),
            (
                "sketch.circle",
                json!({"sketch": "S", "center": at(&centre), "radius": 1}),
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
                json!({"sketch": "S", "centers": [at(&centre), [300, 300]], "width": 2}),
            ),
            (
                "sketch.polygon",
                json!({"sketch": "S", "center": at(&centre), "sides": 5, "radius": 2}),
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
                json!({"sketch": "S", "entities": lines, "count": 2, "step": ["200 mm", 0]}),
            ),
            ("sketch.create", json!({"name": "T"})),
            // A corner of the shape rounded and cut, the shape mirrored.
            (
                "sketch.fillet",
                json!({"sketch": "S", "corners": [first], "radius": "1 mm"}),
            ),
            (
                "sketch.chamfer",
                json!({"sketch": "S", "corners": [first], "distance": 1}),
            ),
            (
                "sketch.mirror",
                json!({"sketch": "S", "entities": [curve], "about": "x"}),
            ),
        ];
        for (id, params) in adders {
            walk(
                shape,
                &format!("add-{id}"),
                &[(id, params, May::Hold)],
                &mut walked,
            );
        }
        {
            // A text added beside the shape, then changed.
            let dir = scratch(shape, "text-edit");
            let (mut s, made) = drawn(shape, &dir);
            let text = json!({"sketch": "S", "text": "Ab", "size": "5 mm", "font": "stroke", "at": [300, 300]});
            step(
                &mut s,
                shape,
                &made,
                "sketch.text",
                &text,
                May::Hold,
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
                &mut walked,
            );
        }

        // The variables and the expressions the shape is written with.
        for (name, _) in VARIABLES {
            walk(
                shape,
                &format!("variable-{name}"),
                &[
                    (
                        "variable.set",
                        json!({"name": name, "expr": format!("1.5 * {}", if *name == "ang" { "30 deg" } else { "10 mm" })}),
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
                ("variable.publish", json!({"name": "w"}), May::Hold),
                ("param.set", json!({"values": {"w": "8 mm"}}), May::Hold),
                ("variable.unpublish", json!({"name": "w"}), May::Hold),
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
                        json!({"sketch": "S", "entity": centre, "at": [1, 1]}),
                        May::Hold,
                    ),
                    (
                        "variable.set",
                        json!({"name": "cx", "expr": "7 mm"}),
                        May::Hold,
                    ),
                    ("sketch.edit", first_x.clone(), May::Hold),
                ],
                &mut walked,
            );
        }
        // The body written to a STEP file and read back into the
        // document: a feature of its own beside the sketch.
        walk(
            shape,
            "export-import",
            &[
                ("file.export", json!({"path": "body.step"}), May::Hold),
                ("file.import", json!({"path": "body.step"}), May::Hold),
            ],
            &mut walked,
        );
        // A font added: texts set in it change, the shapes have none.
        walk(
            shape,
            "font",
            &[(
                "font.add",
                json!({"builtin": "mono", "name": "Mono"}),
                May::Hold,
            )],
            &mut walked,
        );
        walk(
            shape,
            "tolerance",
            &[("document.setTolerance", json!({"linear": 1e-5}), May::Hold)],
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
                    json!({"feature": "Body", "distance": 3}),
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
        walk(
            shape,
            "files",
            &[
                ("file.save", json!({"path": "shape.3dcraft"}), May::Hold),
                ("file.close", json!({}), May::Go),
                ("file.open", json!({"path": "shape.3dcraft"}), May::Hold),
                ("jig.edit", json!({}), May::Hold),
            ],
            &mut walked,
        );
        if matches!(shape.kind, Kind::Corners | Kind::Mirror) {
            walk_values(shape, &constraints, &made, &inspected, &mut walked);
        }
    }
    walked
}

// ------------------------------------------- the corners and the mirrors

/// What is drawn before the command of a shape.
fn base(shape: &Shape) -> Vec<(&'static str, Value)> {
    let rect = (
        "sketch.rect",
        json!({"from": ["x1", "y1"], "to": ["rw", "rh"]}),
    );
    let half = (
        "sketch.polyline",
        json!({"points": [["x1", "y1"], ["rw", "y1"], ["rw - w", "rh"], ["x1", "rh"]]}),
    );
    match (shape.kind, shape.name) {
        (Kind::Corners, "a corner of a triangle rounded") => vec![(
            "sketch.polyline",
            json!({"closed": true, "points": [["x1", "y1"], ["L", "y1"], ["L * cos(ang)", "L * sin(ang)"]]}),
        )],
        (Kind::Corners, _) => vec![rect],
        (Kind::Mirror, "a half mirrored about a turned line") => vec![
            (
                "sketch.line",
                json!({"construction": true,
                    "from": ["-w * cos(ang + 60 deg)", "-w * sin(ang + 60 deg)"],
                    "to": ["L * cos(ang + 60 deg)", "L * sin(ang + 60 deg)"]}),
            ),
            half,
        ],
        (Kind::Mirror, _) => vec![half],
        _ => Vec::new(),
    }
}

/// Held corners and mirrors, each on a drawing held by the variables (the
/// review of the sketch corners, 2026-12-09). `sketch.rect` by two corners
/// makes e1 at `from`, e2 at `to`, e3 at (to.x, from.y) and e4, and the
/// lines e5 to e8 round it from e1 by e3. Every corner here turns left on
/// the way round its outline, its first line the one that ends at it.
fn corners_and_mirrors() -> Vec<Shape> {
    vec![
        Shape {
            name: "four rounded corners",
            kind: Kind::Corners,
            command: "sketch.fillet",
            params: json!({"corners": ["e1", "e2", "e3", "e4"], "radius": "rr"}),
        },
        Shape {
            name: "a corner rounded, given by its lines",
            kind: Kind::Corners,
            command: "sketch.fillet",
            params: json!({"corners": [["e5", "e6"]], "radius": "rr"}),
        },
        Shape {
            name: "four corners cut by one distance",
            kind: Kind::Corners,
            command: "sketch.chamfer",
            params: json!({"corners": ["e1", "e2", "e3", "e4"], "distance": "rr"}),
        },
        Shape {
            name: "a corner cut by two distances",
            kind: Kind::Corners,
            command: "sketch.chamfer",
            params: json!({"corners": ["e3"], "distance": "rr", "second": "w"}),
        },
        Shape {
            name: "a corner cut by a distance and an angle",
            kind: Kind::Corners,
            command: "sketch.chamfer",
            params: json!({"corners": ["e2"], "distance": "rr", "angle": "ang"}),
        },
        Shape {
            name: "a corner of a triangle rounded",
            kind: Kind::Corners,
            command: "sketch.fillet",
            params: json!({"corners": ["e1"], "radius": "rr"}),
        },
        Shape {
            name: "a half mirrored about y",
            kind: Kind::Mirror,
            command: "sketch.mirror",
            params: json!({"entities": ["e5", "e6", "e7"], "about": "y"}),
        },
        Shape {
            name: "a half mirrored about a turned line",
            kind: Kind::Mirror,
            command: "sketch.mirror",
            params: json!({"entities": ["e8", "e9", "e10"], "about": "e3"}),
        },
    ]
}

/// A point of the shape to drag and build on, a second one, and one of
/// its curves.
fn handles(kind: Kind, made: &Value) -> (Value, Value, Value) {
    match kind {
        Kind::Corners => (
            made["corners"][0].clone(),
            made.get("centers")
                .map_or_else(|| made["points"][0][0].clone(), |c| c[0].clone()),
            made["sides"][0][0].clone(),
        ),
        Kind::Mirror => (
            made["points"][0][0].clone(),
            made["points"][0][1].clone(),
            made["images"][0].clone(),
        ),
        _ => (
            made["points"][0].clone(),
            made.get("center")
                .cloned()
                .unwrap_or_else(|| made["centers"][0].clone()),
            made["lines"][0].clone(),
        ),
    }
}

/// The holds of the corners of a fillet's or a chamfer's answer, each with
/// what the outline measures for it: the radius of every arc for the
/// fillet's one radius hold; per cut its distance from the corner point
/// along the first line and along the second, and its angle from the
/// first line (the line itself, not the tie the constraint is written
/// from), signed as the constraint is.
fn corner_holds(made: &Value, inspected: &Value, holds: &[Value], out: &mut Vec<(Value, f64)>) {
    let at = points(inspected);
    let p = |v: &Value| v.as_str().and_then(|v| at.get(v)).copied();
    let on = |kind: &str, entities: Value| -> Option<Value> {
        holds
            .iter()
            .find(|c| c["type"] == kind && c["entities"] == entities)
            .cloned()
    };
    if let Some(arcs) = made.get("arcs") {
        if let Some(c) = on("radius", json!([arcs[0]])) {
            for arc in ids(arcs) {
                if let Some(r) = radius_of(inspected, &arc) {
                    out.push((c.clone(), r));
                }
            }
        }
        return;
    }
    for (i, corner) in ids(&made["corners"]).iter().enumerate() {
        let Some(here) = p(corner) else {
            continue;
        };
        for side in 0..2 {
            let cut = &made["points"][i][side];
            if let (Some(c), Some(q)) = (on("distance", json!([corner, cut])), p(cut)) {
                out.push((c, length(sub(q, here))));
            }
        }
        let cut = &made["lines"][i];
        let held = holds
            .iter()
            .find(|c| c["type"] == "angle" && &c["entities"][1] == cut);
        if let (Some(c), Some(first), Some(line)) = (
            held,
            line_of(inspected, &made["sides"][i][0]),
            line_of(inspected, cut),
        ) {
            out.push((c.clone(), turn_between(way(line), way(first))));
        }
    }
}

/// Whether the corners of a fillet's or a chamfer's answer, or the images
/// of a mirror's, hold their relations on the solved points: each cut
/// between its line's far end and the corner point, an arc's centre
/// square to both lines at its ends and inside the corner, the arc the
/// short way round, the corner turning left as it was drawn; each image
/// point the reflection of its original, each shared point on the mirror
/// line. `None` when an entity of the shape is gone.
fn wrong_corner_or_mirror(kind: Kind, made: &Value, inspected: &Value) -> Option<Option<String>> {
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
    if kind == Kind::Mirror {
        let line = entity(inspected, &made["about"])?;
        let (a, b) = (p(&line["start"])?, p(&line["end"])?);
        let way = sub(b, a);
        need(length(way) > tol, "a mirror line of length");
        for pair in ids(&made["points"]) {
            let (original, image) = (p(&pair[0])?, p(&pair[1])?);
            let along = dot(sub(original, a), way) / dot(way, way);
            let foot = (a.0 + way.0 * along, a.1 + way.1 * along);
            let reflected = (2.0 * foot.0 - original.0, 2.0 * foot.1 - original.1);
            need(
                length(sub(reflected, image)) <= tol,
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
        return Some(bad);
    }
    for (i, corner) in ids(&made["corners"]).iter().enumerate() {
        let here = p(corner)?;
        // Per side: the cut, and the way from the corner point to the
        // line's far end.
        let mut cuts = [here; 2];
        let mut ways = [here; 2];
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
            let (cut, far) = (p(cut)?, p(other)?);
            let (kept, tie) = (sub(cut, far), sub(here, cut));
            need(length(kept) > tol, "a line of length left");
            need(length(tie) > tol, "the cut off the corner point");
            need(
                cross(kept, tie).abs() <= tol * length(kept).max(length(tie)),
                "the corner point on its line",
            );
            need(dot(kept, tie) > 0.0, "the cut between far end and corner");
            cuts[side] = cut;
            ways[side] = sub(far, here);
        }
        let [u1, u2] = ways;
        need(
            cross(u1, u2) < -tol * tol,
            "the corner turning left, as it was drawn",
        );
        if let Some(arcs) = made.get("arcs") {
            let arc = entity(inspected, &arcs[i])?;
            let centre = p(&arc["center"])?;
            let (r1, r2) = (length(sub(cuts[0], centre)), length(sub(cuts[1], centre)));
            need((r1 - r2).abs() <= tol, "an arc's ends at one radius");
            need(r1 > tol, "a radius of length");
            need(
                dot(sub(centre, cuts[0]), u1).abs() <= tol * length(u1),
                "the first line tangent to the arc",
            );
            need(
                dot(sub(centre, cuts[1]), u2).abs() <= tol * length(u2),
                "the second line tangent to the arc",
            );
            need(
                dot(sub(centre, cuts[0]), u2) > 0.0 && dot(sub(centre, cuts[1]), u1) > 0.0,
                "the centre inside the corner",
            );
            let (start, end) = (p(&arc["start"])?, p(&arc["end"])?);
            need(
                cross(sub(start, centre), sub(end, centre)) > 0.0,
                "the arc the short way round",
            );
        } else {
            let cut = entity(inspected, &made["lines"][i])?;
            let ends = [&cut["start"], &cut["end"]];
            need(
                ends.contains(&&made["points"][i][0]) && ends.contains(&&made["points"][i][1]),
                "the cut from one line to the other",
            );
        }
    }
    Some(bad)
}

/// The walks of a corner's or a mirror's own: its variables taken where it
/// cannot follow (below 0, past what fits, inside out, the mirror line
/// turned off its shared points), one after the other without going back,
/// then all back, where the shape must be whole again; the same after a
/// save, a close and an open in the middle; and after each tie of the
/// shape was deleted, which leaves a sketch that is what its constraints
/// say (the mirror's hold of a shared point on its line among them: the
/// two halves may then part).
fn walk_values(
    shape: &Shape,
    constraints: &[Value],
    made: &Value,
    inspected: &Value,
    walked: &mut BTreeSet<String>,
) {
    const BAD: &[(&str, &str)] = &[
        ("rw", "-40 mm"),
        ("rw", "2 mm"),
        ("rh", "-20 mm"),
        ("rr", "0 mm"),
        ("rr", "30 mm"),
        ("rr", "-3 mm"),
        ("w", "0 mm"),
        ("w", "50 mm"),
        ("w", "-6 mm"),
        ("ang", "-30 deg"),
        ("ang", "120 deg"),
        ("ang", "0 deg"),
        ("ang", "180 deg"),
        ("L", "0 mm"),
        ("x1", "5 mm"),
    ];
    let set = |pairs: &[(&str, &str)], may: May| -> Vec<(&'static str, Value, May)> {
        pairs
            .iter()
            .map(|(name, expr)| ("variable.set", json!({"name": name, "expr": expr}), may))
            .collect()
    };
    // What each step of a walk left.
    let mut run = |case: &str, steps: &[(&str, Value, May)]| -> Vec<Left> {
        let dir = scratch(shape, case);
        let (mut s, made) = drawn(shape, &dir);
        steps
            .iter()
            .map(|(id, params, may)| step(&mut s, shape, &made, id, params, *may, walked))
            .collect()
    };

    let mut steps = set(BAD, May::Hold);
    steps.extend(set(VARIABLES, May::Hold));
    let left = run("values", &steps);
    assert_eq!(
        left.last(),
        Some(&Left::Right),
        "{}: the values back, and the shape is not",
        shape.name
    );

    let mut steps = set(BAD.get(..3).unwrap_or(BAD), May::Hold);
    steps.push(("file.save", json!({"path": "bad.3dcraft"}), May::Hold));
    steps.push(("file.close", json!({}), May::Go));
    steps.push(("file.open", json!({"path": "bad.3dcraft"}), May::Hold));
    steps.extend(set(VARIABLES, May::Hold));
    let left = run("values-saved", &steps);
    assert_eq!(
        left.last(),
        Some(&Left::Right),
        "{}: saved where it could not be drawn, opened and the values back, and the shape is not",
        shape.name
    );

    // Both sizes at once, below 0, ten times and a tenth, each time back
    // at once to the sizes drawn with: the shape (the decision of
    // 2026-10-17: returning the variables returns the sketch).
    for (case, rw, rh) in [
        ("below-0", "-40 mm", "-20 mm"),
        ("far-below-0", "-400 mm", "-200 mm"),
        ("ten-times", "400 mm", "200 mm"),
        ("a-fifth", "8 mm", "7 mm"),
        ("one-below-0", "-40 mm", "20 mm"),
    ] {
        let steps = vec![
            ("variable.publish", json!({"name": "rw"}), May::Hold),
            ("variable.publish", json!({"name": "rh"}), May::Hold),
            (
                "param.set",
                json!({"values": {"rw": rw, "rh": rh}}),
                May::Hold,
            ),
            (
                "param.set",
                json!({"values": {"rw": "40 mm", "rh": "20 mm"}}),
                May::Hold,
            ),
        ];
        let left = run(&format!("sizes-at-once-{case}"), &steps);
        assert_eq!(
            left.last(),
            Some(&Left::Right),
            "{}: both sizes to {rw}, {rh} and back at once, and the shape is not",
            shape.name
        );
    }

    for c in constraints.iter().filter(|c| !is_hold(c, made, inspected)) {
        let mut steps = vec![(
            "sketch.delete",
            json!({"sketch": "S", "constraint": c["id"]}),
            May::Hold,
        )];
        steps.extend(set(BAD, May::Edit));
        steps.extend(set(VARIABLES, May::Edit));
        let id = c["id"].as_str().unwrap_or_default();
        run(&format!("untied-{id}-values"), &steps);
    }
}
