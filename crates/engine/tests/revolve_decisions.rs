//! The developer's two decisions on revolve of 2026-12-08, through the
//! commands (docs/decisions.md):
//!
//! 1. A full turn that brings a profile round to meet itself in a point of
//!    the axis (a circle that touches the axis, a corner of the profile on
//!    it where no line runs along it) is refused by the revolve itself, in
//!    words that say where and what to do; as the tool of a boolean whose
//!    result leaves that point out it is built (a cut or an intersection
//!    whose target does not hold it, a join whose target holds it), and
//!    the boolean refuses it where its result would keep it.
//! 2. The faces a curve sweeps in pieces on one surface answer to its side
//!    name, and the pieces of a rim cut at the axis to the rim's name: a
//!    colour or a fillet given by the plain name keeps the whole face and
//!    the whole rim as the circle goes clear of the axis, touches it and
//!    goes clear again.
//!
//! At three scales, with a spline among the profiles; every command held
//! to a regeneration from nothing (`common::checked`).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;

use common::checked::{body, deep, failure, inspect, new_document, run};
use craft3d_engine::{Session, Workspace};
use craft3d_math::Portable;
use serde_json::{Value, json};
use std::f64::consts::PI;

const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

/// The words every refusal of a revolve's own full turn starts with.
const MEETS: &str = "a full turn brings the profile round to meet itself on the axis";

fn session(k: f64) -> Session {
    let mut s = Session::new(Workspace::none());
    new_document(&mut s, k);
    s
}

/// Sketch `Profile` (xy, about its y axis) holding `form` at scale `k`:
/// each touches the axis at the origin, the clear circle and the clear
/// two arcs do not.
fn profile(s: &mut Session, form: &str, k: f64) {
    run(s, "sketch.create", json!({"name": "Profile"}));
    let p = |s: &mut Session, id: &str, mut v: Value| {
        v["sketch"] = "Profile".into();
        run(s, id, v);
    };
    match form {
        "circle" => p(
            s,
            "sketch.circle",
            json!({"center": [5.0 * k, 0], "radius": 5.0 * k}),
        ),
        "clear circle" => p(
            s,
            "sketch.circle",
            json!({"center": [6.0 * k, 0], "radius": 5.0 * k}),
        ),
        "two arcs" => {
            p(
                s,
                "sketch.arc",
                json!({"center": [5.0 * k, 0], "start": [0, 0], "end": [10.0 * k, 0]}),
            );
            p(
                s,
                "sketch.arc",
                json!({"center": [5.0 * k, 0], "start": [10.0 * k, 0], "end": [0, 0]}),
            );
        }
        "clear two arcs" => {
            p(
                s,
                "sketch.arc",
                json!({"center": [6.0 * k, 0], "start": [1.0 * k, 0], "end": [11.0 * k, 0]}),
            );
            p(
                s,
                "sketch.arc",
                json!({"center": [6.0 * k, 0], "start": [11.0 * k, 0], "end": [1.0 * k, 0]}),
            );
        }
        "chord" => {
            p(
                s,
                "sketch.arc",
                json!({"center": [5.0 * k, 0], "start": [0, 0], "end": [10.0 * k, 0]}),
            );
            p(
                s,
                "sketch.line",
                json!({"from": [10.0 * k, 0], "to": [0, 0]}),
            );
        }
        "triangle" => p(
            s,
            "sketch.polyline",
            json!({"points": [[0, 0], [5.0 * k, -5.0 * k], [5.0 * k, 5.0 * k]], "closed": true}),
        ),
        "spline" => {
            p(
                s,
                "sketch.spline",
                json!({"control": [[0, 0], [2.0 * k, -5.0 * k], [8.0 * k, -5.0 * k], [9.0 * k, 0]]}),
            );
            p(
                s,
                "sketch.polyline",
                json!({"points": [[9.0 * k, 0], [4.0 * k, 4.0 * k], [0, 0]]}),
            );
        }
        other => panic!("{other}"),
    }
}

/// `feature.revolve` about y: alone named `Turned` (F2 after the
/// sketch); with a target, the boolean is named `Combined` and the revolve
/// gets the name the command gives it.
fn turn(s: &mut Session, angle: &str, combine: Option<(&str, &str)>) -> Value {
    let mut params = json!({"sketch": "Profile", "axis": "y", "angle": angle});
    match combine {
        Some((op, target)) => {
            params[op] = target.into();
            params["name"] = "Combined".into();
        }
        None => params["name"] = "Turned".into(),
    }
    run(s, "feature.revolve", params)
}

fn block(s: &mut Session, position: [f64; 3], size: [f64; 3], k: f64) {
    run(
        s,
        "feature.block",
        json!({"size": size.map(|v| v * k), "position": position.map(|v| v * k), "name": "Block"}),
    );
}

fn volume(s: &mut Session, name: &str) -> f64 {
    body(s, name)["volume"].as_f64().unwrap()
}

fn close(actual: f64, expected: f64, what: &str) {
    assert!(
        (actual - expected).abs() <= 1e-9 * expected.abs(),
        "{what}: {actual} vs {expected} (off by {:e})",
        (actual - expected) / expected
    );
}

#[test]
fn a_full_turn_that_meets_itself_on_the_axis_is_refused_with_what_to_do() {
    for k in SCALES {
        for (form, said) in [
            ("circle", "e2 touches the axis at (0, 0, 0)"),
            (
                "two arcs",
                "meet on the axis at (0, 0, 0), where no line of the profile runs along it",
            ),
            (
                "triangle",
                "meet on the axis at (0, 0, 0), where no line of the profile runs along it",
            ),
            (
                "spline",
                "meet on the axis at (0, 0, 0), where no line of the profile runs along it",
            ),
        ] {
            let what = format!("{form} at {k}");
            let mut s = session(k);
            profile(&mut s, form, k);
            let result = turn(&mut s, "360 deg", None);
            assert_eq!(result["status"], "failed", "{what}: {result}");
            let why = failure(&mut s, "Turned");
            for words in [
                "sketch `Profile`: ",
                MEETS,
                said,
                "so the body would touch itself there (zero thickness); turn it through less than a full turn",
                "or make the revolve the tool of a cut or an intersection whose target leaves that point out, or of a join whose target holds it",
            ] {
                assert!(why.contains(words), "{what}: `{words}` is not in: {why}");
            }
            assert!(
                why.contains(if form == "circle" {
                    "or move e2 clear of the axis by more than the tolerance"
                } else {
                    "off the axis by more than the tolerance"
                }),
                "{what}: {why}"
            );
            assert_eq!(inspect(&mut s)["bodies"], json!([]), "{what}");
            // Less than a full turn builds, and is sound.
            run(
                &mut s,
                "feature.edit",
                json!({"feature": "Turned", "angle": "359 deg"}),
            );
            assert_eq!(body(&mut s, "Turned")["valid"], true, "{what}");
            deep(&mut s);
        }
    }
}

/// The circle's segment beyond the chord `d` from its centre, its area,
/// whose centroid lies level with the centre (5 k from the axis): what a
/// block whose face is that chord shares with the turned circle.
fn segment(k: f64) -> f64 {
    let (r, d) = (5.0 * k, 2.0 * k);
    r * r * (d / r).pacos() - d * (r * r - d * d).sqrt()
}

#[test]
fn as_a_tool_it_is_built_where_the_result_leaves_the_point_out() {
    for k in SCALES {
        let tool = 2.0 * PI * PI * 5.0 * k * 25.0 * k * k;
        let shared = 2.0 * PI * 5.0 * k * segment(k);
        for form in ["circle", "two arcs"] {
            // Below the chord y = -2: the point of touch is outside it.
            let below = ([-20.0, -20.0, -20.0], [40.0, 18.0, 40.0]);
            // Up to the chord y = 2: the point of touch inside it.
            let holding = ([-20.0, -20.0, -20.0], [40.0, 22.0, 40.0]);
            let block_volume = |size: [f64; 3]| size[0] * size[1] * size[2] * k * k * k;
            for (op, (position, size), expected) in [
                ("cut", below, block_volume(below.1) - shared),
                ("intersect", below, shared),
                ("join", holding, block_volume(holding.1) + shared),
            ] {
                let what = format!("{form} {op} at {k}");
                let mut s = session(k);
                block(&mut s, position, size, k);
                profile(&mut s, form, k);
                let result = turn(&mut s, "360 deg", Some((op, "Block")));
                assert_eq!(result["status"], "ok", "{what}: {result}");
                assert_eq!(result["sweep"]["status"], "ok", "{what}: {result}");
                close(volume(&mut s, "Combined"), expected, &what);
                assert!(expected < block_volume(size) + tool, "{what}");
                deep(&mut s);
            }
        }
    }
}

#[test]
fn as_a_tool_it_is_refused_where_the_result_would_keep_the_point() {
    for k in SCALES {
        for (op, (position, size), place) in [
            ("cut", ([-2.0, -2.0, -2.0], [4.0, 4.0, 4.0]), "inside"),
            ("intersect", ([-2.0, -2.0, -2.0], [4.0, 4.0, 4.0]), "inside"),
            ("join", ([8.0, -1.0, -1.0], [4.0, 2.0, 2.0]), "outside"),
            (
                "cut",
                ([-2.0, 0.0, -2.0], [4.0, 4.0, 4.0]),
                "on the surface of",
            ),
            (
                "join",
                ([-2.0, 0.0, -2.0], [4.0, 4.0, 4.0]),
                "on the surface of",
            ),
        ] {
            for form in ["circle", "spline"] {
                let what = format!("{form} {op} {place} at {k}");
                let mut s = session(k);
                block(&mut s, position, size, k);
                profile(&mut s, form, k);
                let result = turn(&mut s, "360 deg", Some((op, "Block")));
                assert_eq!(result["status"], "failed", "{what}: {result}");
                let why = result["error"].as_str().unwrap();
                let verb = match op {
                    "cut" => "the cut",
                    "join" => "the join",
                    _ => "the intersection",
                };
                let wanted = if op == "join" { "inside" } else { "outside" };
                let made_by = result["sweep"]["name"].as_str().unwrap();
                for words in [
                    format!("tool: `{made_by}` is a full turn that meets itself on the axis ("),
                    "so the tool touches itself there (zero thickness)".to_string(),
                    format!(
                        "that point lies {place} `Block`, so {verb} would keep it in the result"
                    ),
                    "turn it through less than a full turn".to_string(),
                    format!("or place the tool so that point lies {wanted} `Block`"),
                ] {
                    assert!(why.contains(&words), "{what}: `{words}` is not in: {why}");
                }
                // The revolve fails with it, naming it: no body that meets
                // itself is left standing.
                assert_eq!(result["sweep"]["status"], "failed", "{what}: {result}");
                let own = result["sweep"]["error"].as_str().unwrap();
                assert!(own.contains(MEETS), "{what}: {own}");
                assert!(
                    own.contains(&format!(
                        "; `Combined`, which takes it as a tool, failed: that point lies {place} `Block`"
                    )),
                    "{what}: {own}"
                );
                // The pinch said once, and no advice to make it a tool.
                assert_eq!(own.matches("meet itself").count(), 1, "{what}: {own}");
                assert!(!own.contains("meets itself"), "{what}: {own}");
                assert!(!own.contains("make the revolve the tool"), "{what}: {own}");
                assert_eq!(body_names(&mut s), ["Block"], "{what}");
            }
        }
    }
}

/// The names of the document's bodies.
fn body_names(s: &mut Session) -> Vec<String> {
    inspect(s)["bodies"]
        .as_array()
        .unwrap()
        .iter()
        .map(|b| b["name"].as_str().unwrap().to_string())
        .collect()
}

/// The invariant of the developer's decision: a revolve whose full turn
/// meets itself (`revolve`, named so in the document) is ok only while the
/// boolean that takes it as its tool (`boolean`) is ok, and no body of the
/// document, listed or in the scene, is the revolve's own.
fn no_pinched_body_stands(s: &mut Session, revolve: &str, boolean: &str, what: &str) {
    let doc = inspect(s);
    let features = doc["features"].as_array().unwrap();
    let find = |name: &str| {
        features
            .iter()
            .find(|f| f["name"] == name)
            .unwrap_or_else(|| panic!("{what}: no feature {name}"))
            .clone()
    };
    let turned = find(revolve);
    if turned["status"] == "ok" {
        assert_eq!(find(boolean)["status"], "ok", "{what}: {doc}");
    }
    let listed: Vec<&str> = doc["bodies"]
        .as_array()
        .unwrap()
        .iter()
        .map(|b| b["name"].as_str().unwrap())
        .collect();
    assert!(!listed.contains(&revolve), "{what}: {listed:?}");
    let id = turned["id"].as_str().unwrap().to_string();
    let scene = s.scene(None).unwrap().unwrap();
    assert!(
        scene.bodies.iter().all(|b| b.feature != id),
        "{what}: the scene shows {revolve}"
    );
}

/// The review's 75 (2026-12-08, round five): five forms at three scales,
/// each the tool of a boolean that builds nothing (a cut and an
/// intersection whose target holds the point, a join beside it, a cut
/// whose result is empty, and a cut added after the revolve): the revolve
/// fails with it, in its own words naming it, and shows no body.
#[test]
fn no_body_that_meets_itself_stands_where_its_boolean_builds_nothing() {
    for k in SCALES {
        for form in ["circle", "two arcs", "chord", "triangle", "spline"] {
            for (case, op, position, size) in [
                (
                    "a cut holding the point",
                    "cut",
                    [-2.0, -2.0, -2.0],
                    [4.0, 4.0, 4.0],
                ),
                (
                    "a join beside it",
                    "join",
                    [8.0, -1.0, -1.0],
                    [4.0, 2.0, 2.0],
                ),
                (
                    "an intersection holding it",
                    "intersect",
                    [-2.0, -2.0, -2.0],
                    [4.0, 4.0, 4.0],
                ),
                (
                    "a cut that leaves nothing",
                    "cut",
                    [3.5, -1.5, -0.5],
                    [1.0, 1.0, 1.0],
                ),
                (
                    "a cut added after",
                    "later",
                    [-2.0, -2.0, -2.0],
                    [4.0, 4.0, 4.0],
                ),
            ] {
                let what = format!("{form}, {case}, at {k}");
                let mut s = session(k);
                block(&mut s, position, size, k);
                profile(&mut s, form, k);
                let (revolve, boolean) = if op == "later" {
                    turn(&mut s, "360 deg", None);
                    let made = run(
                        &mut s,
                        "feature.boolean",
                        json!({"op": "subtract", "target": "Block", "tool": "Turned", "name": "Cut"}),
                    );
                    assert_eq!(made["status"], "failed", "{what}: {made}");
                    ("Turned".to_string(), "Cut")
                } else {
                    let made = turn(&mut s, "360 deg", Some((op, "Block")));
                    assert_eq!(made["status"], "failed", "{what}: {made}");
                    (
                        made["sweep"]["name"].as_str().unwrap().to_string(),
                        "Combined",
                    )
                };
                let why = failure(&mut s, &revolve);
                assert!(why.contains(MEETS), "{what}: {why}");
                assert!(
                    why.contains(&format!(
                        "; `{boolean}`, which takes it as a tool, failed: "
                    )),
                    "{what}: {why}"
                );
                assert_eq!(body_names(&mut s), ["Block"], "{what}");
                no_pinched_body_stands(&mut s, &revolve, boolean, &what);
            }
        }
    }
}

/// What the revolve's result is follows from the boolean's outcome on every
/// regeneration: the target moved onto the point and back (the cache's
/// path), a pattern switched off by its condition between the revolve and
/// the cut (it takes the body first), then switched on, then deleted; and a
/// walk of edits (suppress, condition, keepTool, the target moved, delete
/// and undo, roll back and forward, save and reopen), the invariant held
/// after each.
#[test]
fn the_booleans_outcome_decides_on_every_regeneration() {
    let k = 1.0;
    let below = ([-20.0, -20.0, -20.0], [40.0, 18.0, 40.0]);
    let mut s = session(k);
    block(&mut s, below.0, below.1, k);
    profile(&mut s, "circle", k);
    let made = turn(&mut s, "360 deg", Some(("cut", "Block")));
    assert_eq!(made["status"], "ok", "{made}");
    let revolve = made["sweep"]["name"].as_str().unwrap().to_string();
    assert_eq!(body_names(&mut s), ["Combined"]);
    no_pinched_body_stands(&mut s, &revolve, "Combined", "built");
    // The target moved onto the point: the cut is refused, the revolve
    // with it; moved back, both build.
    run(
        &mut s,
        "feature.edit",
        json!({"feature": "Block", "position": [-2, -2, -2], "size": [4, 4, 4]}),
    );
    assert!(failure(&mut s, &revolve).contains("`Combined`, which takes it as a tool, failed"));
    assert_eq!(body_names(&mut s), ["Block"]);
    no_pinched_body_stands(&mut s, &revolve, "Combined", "moved onto the point");
    run(
        &mut s,
        "feature.edit",
        json!({"feature": "Block", "position": below.0, "size": below.1}),
    );
    assert_eq!(feature_status(&mut s, &revolve), "ok");
    assert_eq!(body_names(&mut s), ["Combined"]);

    // A pattern switched off by its condition takes the body first.
    let mut s = session(k);
    run(&mut s, "variable.set", json!({"name": "on", "expr": "0"}));
    block(&mut s, below.0, below.1, k);
    profile(&mut s, "circle", k);
    turn(&mut s, "360 deg", None);
    run(
        &mut s,
        "feature.pattern",
        json!({"source": "Turned", "count": 2, "step": [0, 0, 30], "when": "on", "name": "P"}),
    );
    run(
        &mut s,
        "feature.boolean",
        json!({"op": "subtract", "target": "Block", "tool": "Turned", "name": "Cut"}),
    );
    assert!(failure(&mut s, "Turned").contains(MEETS));
    assert_eq!(feature_status(&mut s, "P"), "inactive");
    assert_eq!(feature_status(&mut s, "Cut"), "failed");
    assert_eq!(body_names(&mut s), ["Block"]);
    run(&mut s, "variable.set", json!({"name": "on", "expr": "1"}));
    assert!(failure(&mut s, "Turned").contains(MEETS));
    assert_eq!(body_names(&mut s), ["Block"]);
    run(&mut s, "feature.delete", json!({"feature": "P"}));
    assert_eq!(feature_status(&mut s, "Turned"), "ok");
    assert_eq!(body_names(&mut s), ["Cut"]);

    // The walk.
    let dir = common::workdir("revolve-decisions", "walk");
    let mut s = common::session_in(&dir);
    new_document(&mut s, k);
    run(&mut s, "variable.set", json!({"name": "on", "expr": "1"}));
    block(&mut s, below.0, below.1, k);
    profile(&mut s, "triangle", k);
    turn(&mut s, "360 deg", None);
    run(
        &mut s,
        "feature.boolean",
        json!({"op": "subtract", "target": "Block", "tool": "Turned", "name": "Cut", "when": "on"}),
    );
    let steps: Vec<(&str, Value)> = vec![
        ("feature.suppress", json!({"feature": "Cut"})),
        (
            "feature.suppress",
            json!({"feature": "Cut", "suppressed": false}),
        ),
        ("variable.set", json!({"name": "on", "expr": "0"})),
        ("variable.set", json!({"name": "on", "expr": "1"})),
        ("feature.edit", json!({"feature": "Cut", "keepTool": true})),
        ("feature.edit", json!({"feature": "Cut", "keepTool": false})),
        (
            "feature.edit",
            json!({"feature": "Block", "position": [-2, -2, -2], "size": [4, 4, 4]}),
        ),
        (
            "feature.edit",
            json!({"feature": "Block", "position": below.0, "size": below.1}),
        ),
        ("feature.edit", json!({"feature": "Cut", "op": "intersect"})),
        ("feature.edit", json!({"feature": "Cut", "op": "subtract"})),
        ("feature.delete", json!({"feature": "Cut"})),
        ("edit.undo", json!({})),
        ("history.rollback", json!({"feature": "Turned"})),
        ("history.rollback", json!({"feature": null})),
        ("feature.move", json!({"feature": "Cut", "position": 0})),
        ("edit.undo", json!({})),
        ("file.save", json!({"path": "walk.3dcraft"})),
        ("file.open", json!({"path": "walk.3dcraft"})),
        // A reader of the revolve's faces put between it and its cut: it
        // is refused there (round five, R5-2), whatever the cut does.
        (
            "datum.axis",
            json!({"face": "F3:side(e5)", "name": "OnFace"}),
        ),
        ("feature.move", json!({"feature": "OnFace", "position": 3})),
        (
            "feature.edit",
            json!({"feature": "Block", "position": [-2, -2, -2], "size": [4, 4, 4]}),
        ),
        (
            "feature.edit",
            json!({"feature": "Block", "position": below.0, "size": below.1}),
        ),
        ("variable.set", json!({"name": "on", "expr": "0"})),
        ("variable.set", json!({"name": "on", "expr": "1"})),
        ("feature.move", json!({"feature": "OnFace", "position": 4})),
        ("file.save", json!({"path": "walk2.3dcraft"})),
        ("file.open", json!({"path": "walk2.3dcraft"})),
    ];
    for (id, params) in steps {
        let what = format!("after {id} {params}");
        let _ = s.execute(id, &params);
        assert_ne!(s.regeneration_matches_a_full_one(), Some(false), "{what}");
        if inspect(&mut s)["features"]
            .as_array()
            .unwrap()
            .iter()
            .any(|f| f["name"] == "Cut")
        {
            no_pinched_body_stands(&mut s, "Turned", "Cut", &what);
        } else {
            assert_ne!(feature_status(&mut s, "Turned"), "ok", "{what}");
            assert!(
                !body_names(&mut s).contains(&"Turned".to_string()),
                "{what}"
            );
        }
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// The review's F1 (round five, R5-2): a datum plane and a sketch on the
/// face of a revolve that meets itself, made after its cut and moved
/// between the two. Between, they are refused, whatever the cut does, in
/// the session as from nothing; after the cut they stand on the revolve's
/// faces where the cut builds and fail with it where it does not. Every
/// step is held to a regeneration from nothing (`common::checked`), and the
/// document saved and opened again reads the same.
#[test]
fn a_reader_of_the_revolves_faces_between_it_and_its_boolean() {
    for (case, position, size, built) in [
        (
            "the point inside the block",
            [-2.0, -2.0, -2.0],
            [4.0, 4.0, 4.0],
            false,
        ),
        (
            "the block below the point",
            [-20.0, -20.0, -20.0],
            [40.0, 18.0, 40.0],
            true,
        ),
    ] {
        let dir = common::workdir(
            "revolve-decisions",
            if built { "f1-below" } else { "f1-inside" },
        );
        let mut s = common::session_in(&dir);
        new_document(&mut s, 1.0);
        block(&mut s, position, size, 1.0);
        profile(&mut s, "chord", 1.0);
        turn(&mut s, "360 deg", None);
        run(
            &mut s,
            "feature.boolean",
            json!({"op": "subtract", "target": "Block", "tool": "Turned", "name": "Cut"}),
        );
        // The disc the chord sweeps: the chord is e7 (after the arc's
        // three points and the arc, its two points).
        run(
            &mut s,
            "datum.plane",
            json!({"from": "F3:side(e7)", "distance": 0, "name": "DP"}),
        );
        run(
            &mut s,
            "sketch.create",
            json!({"face": "F3:side(e7)", "name": "OnDisc"}),
        );
        let after = if built { "ok" } else { "failed" };
        for name in ["DP", "OnDisc"] {
            assert_eq!(
                feature_status(&mut s, name),
                after,
                "{case}: {name} after the cut"
            );
        }
        run(
            &mut s,
            "feature.move",
            json!({"feature": "DP", "position": 3}),
        );
        run(
            &mut s,
            "feature.move",
            json!({"feature": "OnDisc", "position": 3}),
        );
        for name in ["DP", "OnDisc"] {
            let why = failure(&mut s, name);
            assert!(
                why.contains("`Turned` is a full turn that meets itself on the axis and stands only as the tool of the boolean after this feature that takes it"),
                "{case}: {name}: {why}"
            );
        }
        assert_eq!(
            feature_status(&mut s, "Cut"),
            if built { "ok" } else { "failed" },
            "{case}"
        );
        let here = statuses(&mut s);
        run(&mut s, "file.save", json!({"path": "f1.3dcraft"}));
        let mut fresh = common::session_in(&dir);
        run(&mut fresh, "file.open", json!({"path": "f1.3dcraft"}));
        assert_eq!(statuses(&mut fresh), here, "{case}: from nothing");
        std::fs::remove_dir_all(&dir).unwrap();
    }
}

/// Round five, R5-3: something switched off between the revolve and its
/// boolean that takes nothing of it is passed over. A mirror copy that
/// keeps its source, switched off by its condition, between the revolve
/// and a cut that leaves the point out: the cut is built (the block less
/// the tool below y = -2: 36 pi for the triangle on its tip, 10 pi times
/// the circle's segment for the circle); switched on, the copy would copy
/// the pinched body, and the revolve is refused. A Jig's two cuts of one
/// tool under opposite conditions give the same body either way.
#[test]
fn a_feature_switched_off_between_that_takes_nothing_is_passed_over() {
    let below = ([-20.0, -20.0, -20.0], [40.0, 18.0, 40.0]);
    let block_volume = 40.0 * 18.0 * 40.0;
    for (form, shared) in [
        ("triangle", 36.0 * PI),
        ("circle", 2.0 * PI * 5.0 * segment(1.0)),
    ] {
        for on in ["0", "1"] {
            let what = format!("{form}, a kept copy between, on = {on}");
            let mut s = session(1.0);
            run(&mut s, "variable.set", json!({"name": "on", "expr": on}));
            block(&mut s, below.0, below.1, 1.0);
            profile(&mut s, form, 1.0);
            turn(&mut s, "360 deg", None);
            run(
                &mut s,
                "feature.mirror",
                json!({"source": "Turned", "normal": [0, 0, 1], "keep": true, "name": "X", "when": "on"}),
            );
            run(
                &mut s,
                "feature.boolean",
                json!({"op": "subtract", "target": "Block", "tool": "Turned", "name": "Cut"}),
            );
            if on == "0" {
                assert_eq!(feature_status(&mut s, "Turned"), "ok", "{what}");
                close(volume(&mut s, "Cut"), block_volume - shared, &what);
                deep(&mut s);
            } else {
                assert!(failure(&mut s, "Turned").contains(MEETS), "{what}");
                assert!(
                    !body_names(&mut s).contains(&"Turned".to_string()),
                    "{what}"
                );
                assert!(!body_names(&mut s).contains(&"X".to_string()), "{what}");
            }
        }
        let mut bodies = Vec::new();
        for on in ["1", "0"] {
            let what = format!("{form}, two cuts of one tool, on = {on}");
            let mut s = session(1.0);
            run(&mut s, "variable.set", json!({"name": "on", "expr": on}));
            block(&mut s, below.0, below.1, 1.0);
            profile(&mut s, form, 1.0);
            turn(&mut s, "360 deg", None);
            run(
                &mut s,
                "feature.boolean",
                json!({"op": "subtract", "target": "Block", "tool": "Turned", "name": "CutA", "when": "on"}),
            );
            run(
                &mut s,
                "feature.boolean",
                json!({"op": "subtract", "target": "CutA", "tool": "Turned", "name": "CutB", "when": "1 - on"}),
            );
            assert_eq!(feature_status(&mut s, "Turned"), "ok", "{what}");
            // Either way the body goes on under CutB's name (switched off,
            // it passes on what CutA made).
            close(volume(&mut s, "CutB"), block_volume - shared, &what);
            bodies.push(body(&mut s, "CutB")["area"].as_f64().unwrap());
            deep(&mut s);
        }
        close(
            bodies[0],
            bodies[1],
            &format!("{form}: the same body either way"),
        );
    }
}

/// Every feature's name, status and reason.
fn statuses(s: &mut Session) -> Vec<(String, String, String)> {
    inspect(s)["features"]
        .as_array()
        .unwrap()
        .iter()
        .map(|f| {
            (
                f["name"].as_str().unwrap().to_string(),
                f["status"].as_str().unwrap().to_string(),
                f["error"].as_str().unwrap_or("").to_string(),
            )
        })
        .collect()
}

fn feature_status(s: &mut Session, name: &str) -> String {
    inspect(s)["features"]
        .as_array()
        .unwrap()
        .iter()
        .find(|f| f["name"] == name)
        .unwrap_or_else(|| panic!("no feature {name}"))["status"]
        .as_str()
        .unwrap()
        .to_string()
}

/// Whether a revolve that meets itself is a tool is a matter of the
/// features after it: a boolean added later takes it, switched off or
/// keeping its tool it does not, and rolled back before it neither.
#[test]
fn what_takes_the_body_decides_and_the_cache_follows() {
    let k = 1.0;
    let mut s = session(k);
    block(&mut s, [-20.0, -20.0, -20.0], [40.0, 18.0, 40.0], k);
    profile(&mut s, "circle", k);
    turn(&mut s, "360 deg", None);
    assert!(failure(&mut s, "Turned").contains(MEETS));
    let cut = run(
        &mut s,
        "feature.boolean",
        json!({"op": "subtract", "target": "Block", "tool": "Turned", "name": "Cut"}),
    );
    assert_eq!(cut["status"], "ok", "{cut}");
    let expected = 40.0 * 18.0 * 40.0 - 2.0 * PI * 5.0 * segment(k);
    close(volume(&mut s, "Cut"), expected, "cut added later");
    run(&mut s, "feature.suppress", json!({"feature": "Cut"}));
    assert!(failure(&mut s, "Turned").contains(MEETS));
    run(
        &mut s,
        "feature.suppress",
        json!({"feature": "Cut", "suppressed": false}),
    );
    close(volume(&mut s, "Cut"), expected, "cut on again");
    run(
        &mut s,
        "feature.edit",
        json!({"feature": "Cut", "keepTool": true}),
    );
    assert!(failure(&mut s, "Turned").contains(MEETS));
    run(
        &mut s,
        "feature.edit",
        json!({"feature": "Cut", "keepTool": false}),
    );
    close(volume(&mut s, "Cut"), expected, "keeps its tool no more");
    run(&mut s, "history.rollback", json!({"feature": "Turned"}));
    assert!(failure(&mut s, "Turned").contains(MEETS));
    run(&mut s, "history.rollback", json!({"feature": null}));
    close(volume(&mut s, "Cut"), expected, "rolled forward");
    // A quarter turn needs no taker.
    run(
        &mut s,
        "feature.edit",
        json!({"feature": "Turned", "angle": "90 deg"}),
    );
    deep(&mut s);
}

/// Per face of the body of `feature` in the scene: its name and colour.
fn scene_faces(s: &mut Session, feature: &str) -> Vec<(String, Option<[u8; 3]>)> {
    let scene = s.scene(None).unwrap().unwrap();
    let body = scene
        .bodies
        .iter()
        .find(|b| b.feature == feature)
        .unwrap_or_else(|| panic!("no body of {feature} in the scene"));
    body.face_names
        .iter()
        .enumerate()
        .map(|(k, name)| {
            (
                name.clone(),
                scene
                    .face_colors
                    .get(body.first_face_id + u32::try_from(k).unwrap()),
            )
        })
        .collect()
}

const RED: [u8; 3] = [200, 16, 46];

fn red_faces(s: &mut Session) -> Vec<String> {
    scene_faces(s, "F2")
        .into_iter()
        .filter(|(_, c)| *c == Some(RED))
        .map(|(name, _)| name)
        .collect()
}

#[test]
fn side_e2_keeps_the_whole_face_as_the_circle_touches_the_axis_and_leaves_it() {
    for k in SCALES {
        let what = format!("at {k}");
        let mut s = session(k);
        profile(&mut s, "clear circle", k);
        turn(&mut s, "90 deg", None);
        run(
            &mut s,
            "face.appearance",
            json!({"faces": ["F2:side(e2)"], "color": RED}),
        );
        assert_eq!(red_faces(&mut s), ["F2:side(e2)"], "{what}");
        // Moved onto the axis: both halves answer to side(e2).
        run(
            &mut s,
            "sketch.edit",
            json!({"sketch": "Profile", "entity": "e1", "at": [5.0 * k, 0]}),
        );
        assert_eq!(
            red_faces(&mut s),
            ["F2:side(e2)", "F2:piece(1)/F2:side(e2)"],
            "{what}"
        );
        let turned = body(&mut s, "Turned");
        assert_eq!(
            turned["faceAliases"],
            json!([[], ["F2:side(e2)"], [], []]),
            "{what}: {turned}"
        );
        assert!(inspect(&mut s).get("lostFaces").is_none(), "{what}");
        // And clear again: the one face.
        run(
            &mut s,
            "sketch.edit",
            json!({"sketch": "Profile", "entity": "e1", "at": [6.0 * k, 0]}),
        );
        assert_eq!(red_faces(&mut s), ["F2:side(e2)"], "{what}");
        // A colour on the second half alone stays on it, and is listed as
        // lost while the circle is clear.
        run(
            &mut s,
            "sketch.edit",
            json!({"sketch": "Profile", "entity": "e1", "at": [5.0 * k, 0]}),
        );
        run(
            &mut s,
            "face.appearance",
            json!({"faces": ["F2:side(e2)"], "clear": true}),
        );
        run(
            &mut s,
            "face.appearance",
            json!({"faces": ["F2:piece(1)/F2:side(e2)"], "color": RED}),
        );
        assert_eq!(red_faces(&mut s), ["F2:piece(1)/F2:side(e2)"], "{what}");
        run(
            &mut s,
            "sketch.edit",
            json!({"sketch": "Profile", "entity": "e1", "at": [6.0 * k, 0]}),
        );
        assert!(
            inspect(&mut s)["lostFaces"]
                .to_string()
                .contains("F2:piece(1)/F2:side(e2)"),
            "{what}"
        );
        assert_eq!(red_faces(&mut s), Vec::<String>::new(), "{what}");
    }
}

/// A full turn of a spline: its two halves answer to its side name, so a
/// colour on it covers the whole face.
#[test]
fn a_full_turn_of_a_spline_is_one_face_by_its_side_name() {
    for k in SCALES {
        let mut s = session(k);
        run(&mut s, "sketch.create", json!({"name": "Profile"}));
        run(
            &mut s,
            "sketch.spline",
            json!({"sketch": "Profile", "control": [[2.0 * k, 0], [6.0 * k, 2.0 * k], [3.0 * k, 6.0 * k], [2.0 * k, 8.0 * k]]}),
        );
        run(
            &mut s,
            "sketch.line",
            json!({"sketch": "Profile", "from": [2.0 * k, 8.0 * k], "to": [2.0 * k, 0]}),
        );
        turn(&mut s, "360 deg", None);
        let names: Vec<String> = body(&mut s, "Turned")["faceNames"]
            .as_array()
            .unwrap()
            .iter()
            .map(|n| n.as_str().unwrap().to_string())
            .collect();
        // The spline's face: the one whose second half is there too.
        let spline = names
            .iter()
            .find(|n| names.contains(&format!("F2:piece(1)/{n}")))
            .unwrap_or_else(|| panic!("no halves among {names:?}"))
            .clone();
        run(
            &mut s,
            "face.appearance",
            json!({"faces": [spline.clone()], "color": RED}),
        );
        let red = red_faces(&mut s);
        assert_eq!(red.len(), 2, "at {k}: {red:?}");
        assert!(red.contains(&format!("F2:piece(1)/{spline}")), "{red:?}");
    }
}

/// A rim fillet by the plain names, where the rim passes through the pole
/// on the axis: it takes the whole rim (both halves), and is built right or
/// refused in words about the pole; never refused for half an edge that
/// "does not end cleanly", never a body that fails the deep check.
#[test]
fn a_rim_fillet_by_the_plain_name_takes_the_whole_rim() {
    for k in SCALES {
        for edges in [
            json!([["F2:side(e2)", "F2:startCap(e2)"]]),
            json!(["F2:startEdge(e2)"]),
        ] {
            let what = format!("{edges} at {k}");
            let mut s = session(k);
            profile(&mut s, "circle", k);
            turn(&mut s, "90 deg", None);
            let before = volume(&mut s, "Turned");
            let result = run(
                &mut s,
                "feature.fillet",
                json!({"edges": edges, "radius": 0.5 * k, "name": "Round"}),
            );
            let status = result["status"].as_str().unwrap();
            if status == "ok" {
                let after = volume(&mut s, "Round");
                assert!(after < before, "{what}: {after} vs {before}");
                deep(&mut s);
            } else {
                let why = result["error"].as_str().unwrap();
                assert!(!why.contains("does not end cleanly"), "{what}: {why}");
                assert!(
                    why.contains("pole") || why.contains("axis"),
                    "{what}: not about the pole: {why}"
                );
            }
            println!("RIM-FILLET {what}: {status} {}", result["error"]);
        }
    }
}

/// One step a person takes on what a blend's refusal advises, read from
/// its words.
#[derive(Debug)]
enum Step {
    /// "keep the curve clear of the axis": the profile moved off it.
    Clear,
    /// The reference at this place given as this pair instead.
    Replace(usize, Value),
    /// The reference at this place left out.
    Drop(usize),
    /// This pair selected as well.
    Add(Value),
}

/// The number written right after the first `lead` in `text`.
fn place_after(text: &str, lead: &str) -> Option<usize> {
    let rest = &text[text.find(lead)? + lead.len()..];
    rest.split(|c: char| !c.is_ascii_digit())
        .next()?
        .parse()
        .ok()
}

/// The pair `["…", "…"]` written right after `lead` in `text`.
fn pair_after(text: &str, lead: &str) -> Option<Value> {
    let rest = &text[text.find(lead)? + lead.len()..];
    serde_json::from_str(&rest[..=rest.find(']')?]).ok()
}

/// What the refusal `why` advises, as the steps a person takes.
fn advised(why: &str) -> Vec<Step> {
    if why.contains("keep the curve clear of the axis") {
        let mut steps = vec![Step::Clear];
        if let (Some(at), Some(pair)) = (
            place_after(why, "edges."),
            pair_after(why, "select it by the pair "),
        ) {
            steps.push(Step::Replace(at, pair));
        }
        return steps;
    }
    if let (Some(pair), Some(at)) = (
        pair_after(why, "give the pair "),
        place_after(why, "in place of edges."),
    ) {
        return vec![Step::Replace(at, pair)];
    }
    if let Some(at) = place_after(why, "; leave edges.") {
        return vec![Step::Drop(at)];
    }
    if why.contains("too; leave this one out")
        && let Some(at) = place_after(why, "edges.")
    {
        return vec![Step::Drop(at)];
    }
    let lead = "into the edge between ";
    if let Some(from) = why.find(lead)
        && let Some((names, _)) = why[from + lead.len()..].split_once(", which is not selected")
        && let Some((a, b)) = names.split_once(" and ")
    {
        return vec![Step::Add(json!([a, b]))];
    }
    Vec::new()
}

/// The steps `steps` taken on the references `edges` and on whether the
/// profile is moved clear of the axis.
fn take(steps: Vec<Step>, edges: &mut Vec<Value>, moved: &mut bool, trail: &[String]) {
    for step in steps {
        match step {
            Step::Clear => *moved = true,
            Step::Replace(at, pair) => {
                assert!(at < edges.len(), "no edges.{at}: {trail:#?}");
                edges[at] = pair;
            }
            Step::Drop(at) => {
                assert!(at < edges.len(), "no edges.{at}: {trail:#?}");
                edges.remove(at);
            }
            Step::Add(pair) => edges.push(pair),
        }
    }
}

/// A fillet of radius 0.3 on the quarter turn of `form` by `edges`, and
/// what each refusal advises taken as a person takes it (`advised`), the
/// advice to keep the curve clear of the axis by the profile `clear`,
/// until the fillet builds a body that passes the deep check: the
/// refusals met on the way and the references it built from. Fails where
/// a refusal advises nothing, where the advice goes round, and where it
/// does not lead to a body in five steps.
fn follow(form: &str, clear: &str, edges: Value, k: f64) -> (Vec<String>, Vec<Value>) {
    let mut edges = edges.as_array().unwrap().clone();
    let mut moved = false;
    let mut trail: Vec<String> = Vec::new();
    let mut seen = Vec::new();
    for _ in 0..5 {
        let mut s = session(k);
        profile(&mut s, if moved { clear } else { form }, k);
        turn(&mut s, "90 deg", None);
        let before = volume(&mut s, "Turned");
        let result = run(
            &mut s,
            "feature.fillet",
            json!({"edges": edges, "radius": 0.3 * k, "name": "Round"}),
        );
        if result["status"] == "ok" {
            let after = volume(&mut s, "Round");
            assert!(after < before, "{after} vs {before}: {trail:#?}");
            deep(&mut s);
            return (trail, edges);
        }
        let why = result["error"].as_str().unwrap().to_string();
        let steps = advised(&why);
        trail.push(why);
        assert!(!steps.is_empty(), "nothing advised: {trail:#?}");
        take(steps, &mut edges, &mut moved, &trail);
        let state = (moved, edges.clone());
        assert!(!seen.contains(&state), "the advice goes round: {trail:#?}");
        seen.push(state);
    }
    panic!("the advice did not lead to a body: {trail:#?}");
}

/// The same on the turbofan's spinner (a revolve whose side is cut in two
/// pieces on one surface, no pole): its rim fillet of 1 mm by `edges`
/// (`blend_findings` › `the_rim_of_the_spinner`).
fn follow_on_the_spinner(edges: Value) -> (Vec<String>, Vec<Value>) {
    let steps: Vec<(String, Value)> =
        serde_json::from_str(include_str!("blend_findings/turbofan-spinner-rim.json")).unwrap();
    let (fillet, before) = steps.split_last().unwrap();
    let mut edges = edges.as_array().unwrap().clone();
    let mut moved = false;
    let mut trail: Vec<String> = Vec::new();
    let mut seen = Vec::new();
    for _ in 0..5 {
        let mut s = Session::new(Workspace::none());
        run(&mut s, "file.new", json!({"units": "mm"}));
        for (id, params) in before {
            run(&mut s, id, params.clone());
        }
        let mut params = fillet.1.clone();
        params["edges"] = json!(edges);
        params["chain"] = json!(false);
        params["radius"] = json!("1 mm");
        let result = run(&mut s, &fillet.0, params);
        if result["status"] == "ok" {
            deep(&mut s);
            return (trail, edges);
        }
        let why = result["error"].as_str().unwrap().to_string();
        let steps = advised(&why);
        trail.push(why);
        assert!(!steps.is_empty(), "nothing advised: {trail:#?}");
        take(steps, &mut edges, &mut moved, &trail);
        assert!(!moved, "no pole on the spinner: {trail:#?}");
        assert!(!seen.contains(&edges), "the advice goes round: {trail:#?}");
        seen.push(edges.clone());
    }
    panic!("the advice did not lead to a body: {trail:#?}");
}

/// Round nine of the review (2026-12-09): since names A the first piece's
/// own name is the plain one and takes every piece, so the advice to
/// select the rest of an edge "between F2:side(e2) and F2:startCap(e2)"
/// named the edge already selected and was refused as given twice. Where
/// the refused edge and the edge it goes on into answer together to one
/// plain pair, that pair is advised in place of the reference; the
/// refusal of a reference given twice says which to leave out. Taken as a
/// person takes them, the words lead to a body: on the spinner straight
/// to the plain pair, on a quarter turn of a circle touching the axis
/// (whose rim runs through the pole) by way of moving the circle clear.
#[test]
fn the_advice_of_a_refused_rim_fillet_leads_to_a_body() {
    let plain = json!(["F2:side(e11)", "F2:side(e3)"]);
    let half = json!(["F2:piece(1)/F2:side(e11)", "F2:side(e3)"]);
    let (trail, edges) = follow_on_the_spinner(json!([half]));
    assert_eq!(trail.len(), 1, "{trail:#?}");
    assert!(
        trail[0].contains(r#"give the pair ["F2:side(e11)", "F2:side(e3)"] in place of edges.0"#),
        "{trail:#?}"
    );
    assert!(!trail[0].contains("chain selects them"), "{trail:#?}");
    assert_eq!(edges, vec![plain.clone()]);
    // The old advice taken (both pairs): told which to leave out.
    let (trail, edges) = follow_on_the_spinner(json!([half, plain]));
    assert!(
        trail[0].ends_with(
            "is the edge of edges.0 too; leave edges.0 out: this one takes its edge as well"
        ),
        "{trail:#?}"
    );
    assert_eq!(edges, vec![plain.clone()]);
    let (trail, edges) = follow_on_the_spinner(json!([plain, half]));
    assert!(
        trail[0].ends_with("is the edge of edges.0 too; leave this one out"),
        "{trail:#?}"
    );
    assert_eq!(edges, vec![plain]);

    let cap = "F2:startCap(e2)";
    let plain = json!(["F2:side(e2)", cap]);
    let half = json!(["F2:piece(1)/F2:side(e2)", cap]);
    for k in SCALES {
        let (trail, edges) = follow("circle", "clear circle", json!([half]), k);
        assert_eq!(trail.len(), 1, "at {k}: {trail:#?}");
        let first = &trail[0];
        assert!(
            first.starts_with(
                "edges.0 (between F2:piece(1)/F2:side(e2) and F2:startCap(e2)) runs through "
            ),
            "at {k}: {first}"
        );
        assert!(
            first.ends_with(r#"keep the curve clear of the axis to round this edge, and select it by the pair ["F2:side(e2)", "F2:startCap(e2)"], which takes the whole edge"#),
            "at {k}: {first}"
        );
        assert_eq!(edges, vec![plain.clone()], "at {k}");
        for (given, leave) in [
            (
                json!([half, plain]),
                "leave edges.0 out: this one takes its edge as well",
            ),
            (json!([plain, half]), "leave this one out"),
        ] {
            let (trail, edges) = follow("circle", "clear circle", given.clone(), k);
            assert!(trail[0].ends_with(leave), "{given} at {k}: {trail:#?}");
            assert_eq!(trail.len(), 2, "{given} at {k}: {trail:#?}");
            assert_eq!(edges, vec![plain.clone()], "{given} at {k}");
        }
    }
}

/// Round nine of the review, item 2: where a fillet's edge both goes on
/// into an edge that is not selected and runs through a pole, the pole is
/// the cause: said alone, without the advice to select the next edge as
/// well (which, taken, was refused again at the pole). Other words follow
/// the pole's. On a quarter turn of a circle touching the axis drawn as
/// two arcs; taken as a person takes them, the words lead to a body.
#[test]
fn where_a_fillets_edge_runs_through_a_pole_the_pole_is_said_first() {
    let cap = "F2:startCap(e4,e8)";
    for k in SCALES {
        let (trail, edges) = follow(
            "two arcs",
            "clear two arcs",
            json!([["F2:side(e8)", cap]]),
            k,
        );
        let first = &trail[0];
        assert!(
            first.starts_with("edges.0 (between F2:side(e8) and F2:startCap(e4,e8)) runs through "),
            "at {k}: {first}"
        );
        assert!(
            first.ends_with("keep the curve clear of the axis to round this edge"),
            "at {k}: {first}"
        );
        assert!(!first.contains("goes on smoothly"), "at {k}: {first}");
        // Clear of the axis, the next edge is the one to add.
        assert!(trail.len() >= 2, "at {k}: {trail:#?}");
        assert!(!trail[1].contains("pole"), "at {k}: {trail:#?}");
        assert_eq!(edges.len(), 2, "at {k}: {edges:?}");
        // Another reason comes after the pole's.
        let (trail, _) = follow(
            "two arcs",
            "clear two arcs",
            json!([["F2:side(e4)", cap]]),
            k,
        );
        let first = &trail[0];
        assert!(
            first.starts_with("edges.0 (between F2:side(e4) and F2:startCap(e4,e8)) runs through "),
            "at {k}: {first}"
        );
        assert!(
            first.contains("to round this edge; besides, edges.0"),
            "at {k}: {first}"
        );
    }
}

/// Bad input around the decisions: refused or failed in words, never a
/// panic, and nothing built from it.
#[test]
fn bad_input_is_an_error() {
    let mut s = session(1.0);
    profile(&mut s, "circle", 1.0);
    for params in [
        json!({"sketch": "Profile", "axis": "y", "cut": "Nothing"}),
        json!({"sketch": "Profile", "axis": "y", "join": "Profile"}),
        json!({"sketch": "Profile", "axis": "y", "intersect": 7}),
        json!({"sketch": "Profile", "axis": "y", "angle": "720 deg", "cut": "Profile"}),
        json!({"sketch": "Profile", "axis": "y", "angle": "nan", "cut": "Profile"}),
    ] {
        match s.execute("feature.revolve", &params) {
            Ok(made) => assert_ne!(made["status"], "ok", "{params}: {made}"),
            Err(e) => assert!(!e.message().contains("internal error"), "{params}: {e}"),
        }
    }
    // A boolean whose tool and target are the same revolve that meets
    // itself: failed in words.
    let _ = s.execute(
        "feature.revolve",
        &json!({"sketch": "Profile", "axis": "y", "name": "Turned"}),
    );
    match s.execute(
        "feature.boolean",
        &json!({"op": "subtract", "target": "Turned", "tool": "Turned"}),
    ) {
        Ok(made) => assert_eq!(made["status"], "failed", "{made}"),
        Err(e) => assert!(!e.message().contains("internal error"), "{e}"),
    }
}
