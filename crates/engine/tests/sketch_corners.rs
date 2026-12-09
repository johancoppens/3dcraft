//! `sketch.fillet`, `sketch.chamfer` and `sketch.mirror` (2026-12-08).
//! Each command in each form at three scales, in plain numbers (a free
//! drawing, whose degrees of freedom are counted by hand) and with
//! expressions (held), extruded and held to the closed form of its area
//! and perimeter; a change of a variable moves it and the closed form
//! holds again, with no constraint redundant or conflicting. A corner
//! keeps its point and the meaning of the constraints on its lines; a
//! feature that named the edge the corner made fails by name. A mirrored
//! half profile is its whole drawn directly, in volume and in faces, and
//! its images follow the originals. Then bad input, refused with a reason
//! and nothing changed, and one undo step each.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;

use common::checked::{body, error, failure, names_of, run, session, str_of};
use craft3d_engine::Session;
use craft3d_math::Portable;
use serde_json::{Value, json};
use std::f64::consts::PI;

/// A part of some tens of micrometres, of some tens of millimetres and of
/// some tens of metres, in a document whose tolerance is scaled with it.
const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

fn new_document(s: &mut Session, k: f64) {
    run(s, "file.new", json!({"units": "mm", "tolerance": 1e-6 * k}));
    run(s, "sketch.create", json!({"name": "S"}));
}

fn set(s: &mut Session, name: &str, expr: String) {
    let set = run(s, "variable.set", json!({"name": name, "expr": expr}));
    assert!(set.get("failed").is_none_or(|f| f == &json!([])), "{set}");
}

fn mm(v: f64) -> String {
    format!("{v} mm")
}

/// What an answer says of a corner's hold of a level line's way.
const KEPT_WAY: &str = "kept to hold the way this level line was drawn: leave it in unless you want the line to tilt or turn";

/// The constraints of the sketch that keep a levelled line of a corner
/// the way it was drawn: an angle from the sketch's x axis line (a
/// construction line both of whose ends are held by x and y) to a line
/// held `horizontal` or `vertical`. The solver lists each as redundant
/// while that constraint is there, which is meant.
fn kept_ways(inspected: &Value) -> Vec<Value> {
    let all = inspected["constraints"].as_array().unwrap();
    let held = |point: &Value, kind: &str| {
        all.iter()
            .any(|c| c["type"] == kind && c["entities"][0] == *point)
    };
    let is_axis = |id: &Value| {
        let line = entity(inspected, id.as_str().unwrap());
        line["type"] == "line"
            && line["construction"] == true
            && [&line["start"], &line["end"]]
                .iter()
                .all(|p| held(p, "x") && held(p, "y"))
    };
    let levelled = |id: &Value| {
        all.iter().any(|c| {
            (c["type"] == "horizontal" || c["type"] == "vertical") && c["entities"] == json!([id])
        })
    };
    all.iter()
        .filter(|c| {
            c["type"] == "angle" && is_axis(&c["entities"][0]) && levelled(&c["entities"][1])
        })
        .map(|c| c["id"].clone())
        .collect()
}

/// The sketch `S` solves with every constraint satisfied and `dof`
/// degrees of freedom left, none conflicting, and none redundant but the
/// kept ways of levelled lines (`kept_ways`), each of which is.
#[track_caller]
fn clean(s: &mut Session, dof: u64, what: &str) -> Value {
    let inspected = run(s, "sketch.inspect", json!({"sketch": "S"}));
    assert_eq!(inspected["status"], "ok", "{what}: {inspected}");
    assert_eq!(inspected["dof"], dof, "{what}: {inspected}");
    assert!(
        inspected.get("conflicting").is_none(),
        "{what}: {inspected}"
    );
    let kept = kept_ways(&inspected);
    let redundant = inspected
        .get("redundant")
        .and_then(Value::as_array)
        .cloned()
        .unwrap_or_default();
    assert_eq!(redundant, kept, "{what}: {inspected}");
    for constraint in inspected["constraints"].as_array().unwrap() {
        let state = if kept.contains(&constraint["id"]) {
            "redundant"
        } else {
            "satisfied"
        };
        assert_eq!(constraint["state"], state, "{what}: {constraint}");
    }
    inspected
}

/// A command that must change the sketch: its answer, with the sketch
/// solved clean at `dof`.
#[track_caller]
fn made(s: &mut Session, id: &str, params: Value, dof: u64, what: &str) -> Value {
    let made = run(s, id, params);
    assert_eq!(made["status"], "ok", "{what}: {made}");
    assert_eq!(made["dof"], dof, "{what}: {made}");
    assert!(made.get("warnings").is_none(), "{what}: {made}");
    assert!(made.get("conflicting").is_none(), "{what}: {made}");
    // Nothing redundant but the kept ways of levelled lines, which the
    // answer lists as the sketch does.
    let inspected = clean(s, dof, what);
    assert_eq!(
        made.get("redundant"),
        inspected.get("redundant"),
        "{what}: {made}"
    );
    made
}

fn extrude(s: &mut Session, depth: f64) {
    let made = run(
        s,
        "feature.extrude",
        json!({"sketch": "S", "distance": depth, "name": "Body"}),
    );
    assert_eq!(made["status"], "ok", "{made}");
}

#[track_caller]
fn close(actual: &Value, expected: f64, what: &str) {
    let found = actual
        .as_f64()
        .unwrap_or_else(|| panic!("{what}: {actual}"));
    assert!(
        (found - expected).abs() <= 1e-9 * expected.abs(),
        "{what}: {found}, expected {expected}"
    );
}

/// The body `Body` is a prism `depth` deep over a profile of this area
/// and perimeter, with `sides` side faces.
#[track_caller]
fn assert_prism(s: &mut Session, area: f64, perimeter: f64, depth: f64, sides: usize, what: &str) {
    let solid = body(s, "Body");
    assert_eq!(solid["valid"], true, "{what}: {solid}");
    close(&solid["volume"], area * depth, &format!("{what}: volume"));
    close(
        &solid["area"],
        2.0 * area + perimeter * depth,
        &format!("{what}: area"),
    );
    assert_eq!(names_of(&solid).len(), sides + 2, "{what}: {solid}");
}

/// Where a point of the sketch `S` solved.
fn xy(inspected: &Value, id: &str) -> (f64, f64) {
    let point = entity(inspected, id);
    (point["x"].as_f64().unwrap(), point["y"].as_f64().unwrap())
}

fn entity<'a>(inspected: &'a Value, id: &str) -> &'a Value {
    inspected["entities"]
        .as_array()
        .unwrap()
        .iter()
        .find(|e| e["id"] == id)
        .unwrap_or_else(|| panic!("no entity {id} in {inspected}"))
}

/// Two places within a billionth of the scale `k` of each other.
#[track_caller]
fn at(actual: (f64, f64), expected: (f64, f64), k: f64, what: &str) {
    assert!(
        (actual.0 - expected.0).abs() <= 1e-9 * k && (actual.1 - expected.1).abs() <= 1e-9 * k,
        "{what}: at {actual:?}, expected {expected:?}"
    );
}

fn ids(list: &[&str]) -> Value {
    json!(list)
}

/// The id list `c<from>` to `c<to>`.
fn constraints(from: u64, to: u64) -> Value {
    json!((from..=to).map(|i| format!("c{i}")).collect::<Vec<_>>())
}

/// The sketch `S` as it stands: its entities and constraints.
fn sketch_of(s: &mut Session) -> (Value, Value) {
    let inspected = run(s, "sketch.inspect", json!({"sketch": "S"}));
    (
        inspected["entities"].clone(),
        inspected["constraints"].clone(),
    )
}

// ------------------------------------------------------------------ fillet

/// A rectangle `w` by `h` with its corners rounded by `r`.
fn rounded_area(w: f64, h: f64, r: f64) -> f64 {
    w * h - (4.0 - PI) * r * r
}

fn rounded_perimeter(w: f64, h: f64, r: f64) -> f64 {
    2.0 * (w + h) - 8.0 * r + 2.0 * PI * r
}

#[test]
fn a_rectangle_with_its_corners_rounded_has_the_area_of_one() {
    for k in SCALES {
        let (w, h, r, depth) = (40.0 * k, 20.0 * k, 3.0 * k, 5.0 * k);
        let what = |form: &str| format!("{form} at {k}");

        // In plain numbers: the rectangle's four degrees of freedom, and
        // one for the radius of the four arcs, kept equal.
        let mut s = session();
        new_document(&mut s, k);
        made(
            &mut s,
            "sketch.rect",
            json!({"sketch": "S", "from": [0, 0], "to": [w, h]}),
            4,
            &what("the rectangle"),
        );
        let rounded = made(
            &mut s,
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e1", "e2", "e3", "e4"], "radius": r}),
            5,
            &what("plain"),
        );
        // sketch.rect's points: e1 at from, e2 at to, e3 and e4 the other
        // corners (e3 at (w, 0)); its lines e5 to e8 from e1 round by e3.
        // Per corner its ends, its centre and the arc, then its three
        // construction lines (the tie of each line to the corner point,
        // the radius at the first end), in the order given; the first
        // line ends at the corner, the second starts there.
        assert_eq!(rounded["arcs"], ids(&["e12", "e19", "e26", "e33"]));
        assert_eq!(rounded["centers"], ids(&["e11", "e18", "e25", "e32"]));
        assert_eq!(
            rounded["points"],
            json!([
                ["e9", "e10"],
                ["e16", "e17"],
                ["e23", "e24"],
                ["e30", "e31"]
            ])
        );
        // Last the sketch's x axis line (on e37 and e38), from which the
        // left side and the right side are kept the way they were drawn.
        assert_eq!(
            rounded["construction"],
            ids(&[
                "e13", "e14", "e15", "e20", "e21", "e22", "e27", "e28", "e29", "e34", "e35", "e36",
                "e39"
            ])
        );
        assert_eq!(
            rounded["sides"],
            json!([["e8", "e5"], ["e6", "e7"], ["e5", "e6"], ["e7", "e8"]])
        );
        assert_eq!(rounded["corners"], ids(&["e1", "e2", "e3", "e4"]));
        // Per corner each line's angle to its tie, the first tie's to the
        // radius line and the ties equal, then the arcs equal; then the
        // axis line's four holds and
        // the way of the left side (e8, for the corner at e1) and of the
        // right side (e6, for the corner at e2), which serve the other two
        // corners too: listed redundant beside the sides' own `vertical`.
        // Nothing rewired, nothing removed.
        assert_eq!(rounded["constraints"], constraints(5, 29), "{rounded}");
        assert_eq!(rounded["redundant"], json!(["c28", "c29"]), "{rounded}");
        // Of each the answer says what it is there for, and the sketch
        // says the same of the constraint: none is a leftover to delete.
        const WAY: &str = KEPT_WAY;
        assert_eq!(
            rounded["kept"],
            json!({"c28": WAY, "c29": WAY}),
            "{rounded}"
        );
        let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
        assert_eq!(inspected["kept"], rounded["kept"], "{inspected}");
        for constraint in inspected["constraints"].as_array().unwrap() {
            let id = constraint["id"].as_str().unwrap();
            assert_eq!(
                constraint.get("note"),
                rounded["kept"].get(id),
                "{constraint}"
            );
        }
        assert!(rounded.get("rewired").is_none(), "{rounded}");
        // The lines keep their ids, cut back to the arcs; the corners stay
        // where they were.
        let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
        let bottom = entity(&inspected, "e5");
        assert_eq!(
            (&bottom["start"], &bottom["end"]),
            (&json!("e10"), &json!("e23"))
        );
        at(xy(&inspected, "e3"), (w, 0.0), k, "the corner e3");
        at(xy(&inspected, "e23"), (w - r, 0.0), k, "the arc's start");
        at(xy(&inspected, "e25"), (w - r, r), k, "the arc's centre");
        // The ties that say a side are angles, signed: none of them a
        // tangent or a point on a line, which do not know their side.
        let kinds: Vec<&str> = inspected["constraints"]
            .as_array()
            .unwrap()
            .iter()
            .filter_map(|c| c["type"].as_str())
            .collect();
        assert_eq!(kinds.iter().filter(|k| **k == "angle").count(), 12 + 2);
        assert_eq!(kinds.iter().filter(|k| **k == "equal").count(), 4 + 3);
        assert!(!kinds.contains(&"tangent") && !kinds.contains(&"pointOn"));
        extrude(&mut s, depth);
        assert_prism(
            &mut s,
            rounded_area(w, h, r),
            rounded_perimeter(w, h, r),
            depth,
            8,
            &what("plain"),
        );

        // With expressions: the rectangle held, the radius held on the
        // first arc, none left; a change of a variable follows.
        let mut s = session();
        new_document(&mut s, k);
        set(&mut s, "w", mm(w));
        set(&mut s, "h", mm(h));
        set(&mut s, "r", mm(r));
        made(
            &mut s,
            "sketch.rect",
            json!({"sketch": "S", "from": ["0 mm", "0 mm"], "to": ["w", "h"]}),
            0,
            &what("the held rectangle"),
        );
        let rounded = made(
            &mut s,
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e1", "e2", "e3", "e4"], "radius": "r"}),
            0,
            &what("held"),
        );
        // c1 to c4 hold from and to, c5 to c8 keep it square; then per
        // corner four (two ties, the radius line, the ties equal), the
        // three arcs equal and the radius, the axis line's four and the
        // two kept ways.
        assert_eq!(rounded["constraints"], constraints(9, 34), "{rounded}");
        extrude(&mut s, depth);
        assert_prism(
            &mut s,
            rounded_area(w, h, r),
            rounded_perimeter(w, h, r),
            depth,
            8,
            &what("held"),
        );
        set(&mut s, "r", mm(5.0 * k));
        clean(&mut s, 0, &what("r changed"));
        assert_prism(
            &mut s,
            rounded_area(w, h, 5.0 * k),
            rounded_perimeter(w, h, 5.0 * k),
            depth,
            8,
            &what("r changed"),
        );
        set(&mut s, "w", mm(50.0 * k));
        clean(&mut s, 0, &what("w changed"));
        assert_prism(
            &mut s,
            rounded_area(50.0 * k, h, 5.0 * k),
            rounded_perimeter(50.0 * k, h, 5.0 * k),
            depth,
            8,
            &what("w changed"),
        );
    }
}

#[test]
fn rounding_the_corners_of_a_rectangle_is_the_rounded_rectangle_of_sketch_rect() {
    for k in SCALES {
        let (w, h, r) = (40.0 * k, 20.0 * k, 3.0 * k);
        let mut volumes = Vec::new();
        for rounded_by_rect in [false, true] {
            let mut s = session();
            new_document(&mut s, k);
            if rounded_by_rect {
                run(
                    &mut s,
                    "sketch.rect",
                    json!({"sketch": "S", "from": [0, 0], "to": [w, h], "radius": r}),
                );
            } else {
                run(
                    &mut s,
                    "sketch.rect",
                    json!({"sketch": "S", "from": [0, 0], "to": [w, h]}),
                );
                run(
                    &mut s,
                    "sketch.fillet",
                    json!({"sketch": "S", "corners": ["e1", "e2", "e3", "e4"], "radius": r}),
                );
            }
            extrude(&mut s, k);
            volumes.push(body(&mut s, "Body")["volume"].as_f64().unwrap());
        }
        close(&json!(volumes[0]), volumes[1], &format!("at {k}"));
        close(&json!(volumes[0]), rounded_area(w, h, r) * k, "closed form");
    }
}

#[test]
fn a_rounded_corner_keeps_its_point_and_what_measured_its_lines() {
    let mut s = session();
    new_document(&mut s, 1.0);
    run(
        &mut s,
        "sketch.rect",
        json!({"sketch": "S", "from": [0, 0], "to": [40, 20]}),
    );
    // c5 the length of the bottom, c6 that of the right side, c7 a point at
    // the middle of the bottom, c8 the first corner held: none left.
    run(
        &mut s,
        "sketch.constrain",
        json!({"sketch": "S", "type": "distance", "entities": ["e5"], "value": "40 mm"}),
    );
    run(
        &mut s,
        "sketch.constrain",
        json!({"sketch": "S", "type": "distance", "entities": ["e6"], "value": "20 mm"}),
    );
    run(
        &mut s,
        "sketch.point",
        json!({"sketch": "S", "at": [20, 0]}),
    );
    run(
        &mut s,
        "sketch.constrain",
        json!({"sketch": "S", "type": "midpoint", "entities": ["e9", "e5"]}),
    );
    run(
        &mut s,
        "sketch.constrain",
        json!({"sketch": "S", "type": "fixed", "entities": ["e1"]}),
    );
    clean(&mut s, 0, "before");
    let rounded = made(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e3"], "radius": "5 mm"}),
        0,
        "the corner rounded",
    );
    // The bottom's length is now the distance between its two points, the
    // midpoint on a construction line between them; the right side's
    // length likewise. Nothing removed.
    assert_eq!(
        rounded["rewired"],
        json!([
            {"constraint": "c5", "type": "distance", "was": ["e5"], "now": ["e1", "e3"]},
            {"constraint": "c7", "type": "midpoint", "was": ["e9", "e5"], "now": ["e9", "e14"]},
            {"constraint": "c6", "type": "distance", "was": ["e6"], "now": ["e3", "e2"]},
        ]),
        "{rounded}"
    );
    // The line the midpoint moved onto, then the corner's own: the tie of
    // each line and the radius at each end of the arc.
    // Then the sketch's x axis line, from which the bottom is kept the way
    // it was drawn.
    assert_eq!(
        rounded["construction"],
        ids(&["e14", "e15", "e16", "e17", "e20"])
    );
    assert_eq!(rounded["arcs"], ids(&["e13"]));
    // The two ties, the radius line, the ties equal, the radius; the
    // axis line's four holds and the bottom's way.
    assert_eq!(rounded["constraints"], constraints(9, 18), "{rounded}");
    assert_eq!(rounded["redundant"], json!(["c18"]), "{rounded}");
    let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
    assert_eq!(inspected["constraints"].as_array().unwrap().len(), 18);
    // Each tie runs from a line's new end to the corner point, or from it,
    // the way the line runs, at no angle from the line.
    let ties: Vec<&Value> = inspected["constraints"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|c| {
            c["type"] == "angle"
                && c["value"] == "0 deg"
                && (c["entities"][0] == "e5" || c["entities"][0] == "e6")
        })
        .collect();
    assert_eq!(ties.len(), 2, "{inspected}");
    for (tie, (line, ends)) in ties
        .iter()
        .zip([("e5", ("e10", "e3")), ("e6", ("e3", "e11"))])
    {
        assert_eq!(tie["entities"][0], line, "{tie}");
        let held = entity(&inspected, tie["entities"][1].as_str().unwrap());
        assert_eq!(held["construction"], true, "{held}");
        assert_eq!(
            (
                held["start"].as_str().unwrap(),
                held["end"].as_str().unwrap()
            ),
            ends,
            "{held}"
        );
    }
    // A dimension of the bottom still means the bottom from corner to
    // corner: changed, the corner moves, the middle with it.
    run(
        &mut s,
        "sketch.edit",
        json!({"sketch": "S", "constraint": "c5", "value": "50 mm"}),
    );
    let inspected = clean(&mut s, 0, "the bottom lengthened");
    at(xy(&inspected, "e3"), (50.0, 0.0), 1.0, "the corner");
    at(xy(&inspected, "e9"), (25.0, 0.0), 1.0, "the middle");
    extrude(&mut s, 2.0);
    assert_prism(
        &mut s,
        50.0 * 20.0 - (1.0 - PI / 4.0) * 25.0,
        2.0 * 70.0 - 2.0 * 5.0 + PI * 5.0 / 2.0,
        2.0,
        5,
        "one corner rounded",
    );
}

#[test]
fn a_rounded_regular_polygon_keeps_its_sides_equal() {
    for k in SCALES {
        let (radius, r) = (10.0 * k, 1.0 * k);
        let mut s = session();
        new_document(&mut s, k);
        // A free hexagon: its centre and its size, level.
        made(
            &mut s,
            "sketch.polygon",
            json!({"sketch": "S", "center": [0, 0], "sides": 6, "radius": radius}),
            3,
            "the hexagon",
        );
        let corners: Vec<String> = (1..=6).map(|i| format!("e{}", i + 2)).collect();
        let rounded = made(
            &mut s,
            "sketch.fillet",
            json!({"sketch": "S", "corners": corners, "radius": r}),
            4,
            &format!("rounded at {k}"),
        );
        // The polygon keeps each side as long as the next, for all but the
        // last two (sketch.polygon): those four equal lengths moved onto
        // construction lines between the corners, one for each of the
        // five sides they name; the turns between sides stay on the sides.
        // and three lines of its own per corner.
        assert_eq!(rounded["construction"].as_array().unwrap().len(), 5 + 6 * 3);
        assert_eq!(rounded["rewired"].as_array().unwrap().len(), 4);
        extrude(&mut s, k);
        // Per corner of 120 degrees the kite between the corner and the
        // arc's centre less the arc's sector.
        let theta = 2.0 * PI / 3.0;
        let cut = r * r * (1.0 / (theta / 2.0).ptan() - (PI - theta) / 2.0);
        let area = 1.5 * 3.0_f64.sqrt() * radius * radius - 6.0 * cut;
        let side = radius - 2.0 * r / (theta / 2.0).ptan();
        let perimeter = 6.0 * side + 6.0 * r * (PI - theta);
        assert_prism(&mut s, area, perimeter, k, 12, &format!("at {k}"));
    }
}

// ----------------------------------------------------------------- chamfer

#[test]
fn a_chamfer_in_each_form_has_the_area_of_one() {
    for k in SCALES {
        let (w, h, depth) = (40.0 * k, 20.0 * k, 5.0 * k);
        let what = |form: &str| format!("{form} at {k}");
        let all = json!(["e1", "e2", "e3", "e4"]);
        // Each corner cut by a and b along its two lines.
        let area = |a: f64, b: f64| w * h - 2.0 * a * b;
        let perimeter = |a: f64, b: f64| 2.0 * (w + h) - 4.0 * (a + b) + 4.0 * a.phypot(b);
        let (d, second, angle) = (3.0 * k, 5.0 * k, 30.0_f64);
        let along = d * angle.to_radians().ptan();

        // In plain numbers: two degrees of freedom more per corner.
        for (form, params, b) in [
            ("one distance", json!({"distance": d}), d),
            (
                "two distances",
                json!({"distance": d, "second": second}),
                second,
            ),
            (
                "a distance and an angle",
                json!({"distance": d, "angle": angle}),
                along,
            ),
        ] {
            let mut s = session();
            new_document(&mut s, k);
            run(
                &mut s,
                "sketch.rect",
                json!({"sketch": "S", "from": [0, 0], "to": [w, h]}),
            );
            let mut call = params.clone();
            call["sketch"] = json!("S");
            call["corners"] = all.clone();
            let cut = made(&mut s, "sketch.chamfer", call, 12, &what(form));
            // Per corner its two ends and the cut, the tie of each line,
            // the middle of the cut, its foot on the first line and the
            // line from the foot to the middle; five constraints each.
            assert_eq!(cut["lines"], ids(&["e11", "e19", "e27", "e35"]), "{cut}");
            // Then the x axis line's four holds and two kept ways.
            assert_eq!(cut["constraints"], constraints(5, 30), "{cut}");
            assert_eq!(cut["construction"].as_array().unwrap().len(), 13, "{cut}");
            extrude(&mut s, depth);
            assert_prism(&mut s, area(d, b), perimeter(d, b), depth, 8, &what(form));
        }

        // With expressions: held, none left, and a change follows.
        for (form, params, b, changed) in [
            ("one distance", json!({"distance": "d"}), d, 4.0 * k),
            (
                "two distances",
                json!({"distance": "d", "second": mm(second)}),
                second,
                second,
            ),
            (
                "a distance and an angle",
                json!({"distance": "d", "angle": "a"}),
                along,
                4.0 * k * angle.to_radians().ptan(),
            ),
        ] {
            let mut s = session();
            new_document(&mut s, k);
            set(&mut s, "d", mm(d));
            set(&mut s, "a", format!("{angle} deg"));
            run(
                &mut s,
                "sketch.rect",
                json!({"sketch": "S", "from": ["0 mm", "0 mm"], "to": [mm(w), mm(h)]}),
            );
            let mut call = params.clone();
            call["sketch"] = json!("S");
            call["corners"] = all.clone();
            made(&mut s, "sketch.chamfer", call, 0, &what(form));
            extrude(&mut s, depth);
            assert_prism(&mut s, area(d, b), perimeter(d, b), depth, 8, &what(form));
            set(&mut s, "d", mm(4.0 * k));
            clean(&mut s, 0, &what(form));
            assert_prism(
                &mut s,
                area(4.0 * k, changed),
                perimeter(4.0 * k, changed),
                depth,
                8,
                &what(form),
            );
        }
    }
}

#[test]
fn a_chamfer_by_an_angle_follows_it_whichever_way_its_first_line_runs() {
    // The first line of the corner at e2 runs away from it (e6 starts
    // there) and toward it (e5 ends there); at e3 likewise (e7, e6). Each
    // cut leaves its first line at the angle, inside the corner.
    for corners in [
        json!([["e6", "e5"], ["e7", "e6"]]),
        json!([["e5", "e6"], ["e6", "e7"]]),
    ] {
        let mut s = session();
        new_document(&mut s, 1.0);
        set(&mut s, "a", "30 deg".to_string());
        run(
            &mut s,
            "sketch.rect",
            json!({"sketch": "S", "from": ["0 mm", "0 mm"], "to": ["40 mm", "20 mm"]}),
        );
        made(
            &mut s,
            "sketch.chamfer",
            json!({"sketch": "S", "corners": corners, "distance": "4 mm", "angle": "a"}),
            0,
            &format!("{corners}"),
        );
        extrude(&mut s, 1.0);
        for angle in [30.0_f64, 40.0, 60.0] {
            set(&mut s, "a", format!("{angle} deg"));
            clean(&mut s, 0, &format!("{corners} at {angle}"));
            let b = 4.0 * angle.to_radians().ptan();
            let solid = body(&mut s, "Body");
            close(
                &solid["volume"],
                800.0 - 4.0 * b,
                &format!("{corners} at {angle}"),
            );
        }
    }
}

// ------------------------------------------------------------------ mirror

/// A place given along a mirror line from `origin` (`u`) and off it to
/// its left (`v`), in the sketch's axes.
#[derive(Clone, Copy)]
struct Frame {
    origin: (f64, f64),
    along: (f64, f64),
}

impl Frame {
    fn at(&self, u: f64, v: f64) -> (f64, f64) {
        let (ax, ay) = self.along;
        (
            self.origin.0 + u * ax - v * ay,
            self.origin.1 + u * ay + v * ax,
        )
    }

    fn json(&self, u: f64, v: f64) -> Value {
        let (x, y) = self.at(u, v);
        json!([x, y])
    }
}

/// Half of a profile on the left of the mirror line, its two ends on the
/// line: up from (0, 0) to (0, 20), across to (10, 20), round a quarter
/// circle about (10, 15) to (15, 15), down to (15, 0) (times `k`, in the
/// frame): a polyline of three points and two lines, an arc on a centre
/// and a start of its own, a line to a point of its own. Its four curves,
/// and its two ends on the line.
fn half(s: &mut Session, f: Frame, k: f64) -> (Vec<String>, [String; 2]) {
    let polyline = run(
        s,
        "sketch.polyline",
        json!({"sketch": "S", "points": [f.json(0.0, 0.0), f.json(0.0, 20.0 * k), f.json(10.0 * k, 20.0 * k)]}),
    );
    let arc = run(
        s,
        "sketch.arc",
        json!({"sketch": "S", "center": f.json(10.0 * k, 15.0 * k), "start": f.json(15.0 * k, 15.0 * k), "end": polyline["points"][2]}),
    );
    let line = run(
        s,
        "sketch.line",
        json!({"sketch": "S", "from": arc["start"], "to": f.json(15.0 * k, 0.0)}),
    );
    (
        vec![
            str_of(&polyline["lines"][0]),
            str_of(&polyline["lines"][1]),
            str_of(&arc["entity"]),
            str_of(&line["entity"]),
        ],
        [str_of(&polyline["points"][0]), str_of(&line["end"])],
    )
}

/// The same profile whole, drawn directly, split where the mirrored one
/// is: eight curves.
fn whole(s: &mut Session, f: Frame, k: f64) {
    let mut point = |u: f64, v: f64| -> String {
        let made = run(
            s,
            "sketch.point",
            json!({"sketch": "S", "at": f.json(u * k, v * k)}),
        );
        made["entity"].as_str().unwrap().to_string()
    };
    let ring = [
        point(0.0, 0.0),
        point(0.0, 20.0),
        point(10.0, 20.0),
        point(15.0, 15.0),
        point(15.0, 0.0),
        point(15.0, -15.0),
        point(10.0, -20.0),
        point(0.0, -20.0),
    ];
    let upper = point(10.0, 15.0);
    let lower = point(10.0, -15.0);
    for (i, from) in ring.iter().enumerate() {
        let to = &ring[(i + 1) % ring.len()];
        match i {
            2 => run(
                s,
                "sketch.arc",
                json!({"sketch": "S", "center": upper, "start": to, "end": from}),
            ),
            5 => run(
                s,
                "sketch.arc",
                json!({"sketch": "S", "center": lower, "start": to, "end": from}),
            ),
            _ => run(
                s,
                "sketch.line",
                json!({"sketch": "S", "from": from, "to": to}),
            ),
        };
    }
}

/// Twice the half: a square 15 by 15, a strip 10 by 5 and a quarter circle
/// of radius 5.
fn whole_area(k: f64) -> f64 {
    2.0 * (225.0 + 50.0 + PI * 25.0 / 4.0) * k * k
}

#[test]
fn a_mirrored_half_profile_is_its_whole() {
    for k in SCALES {
        let slant = Frame {
            origin: (5.0 * k, 3.0 * k),
            along: (30.0_f64.to_radians().pcos(), 30.0_f64.to_radians().psin()),
        };
        for (about, frame) in [
            (
                "y",
                Frame {
                    origin: (0.0, 0.0),
                    along: (0.0, 1.0),
                },
            ),
            (
                "x",
                Frame {
                    origin: (0.0, 0.0),
                    along: (-1.0, 0.0),
                },
            ),
            ("line", slant),
        ] {
            let what = format!("about {about} at {k}");
            // Drawn directly.
            let mut s = session();
            new_document(&mut s, k);
            whole(&mut s, frame, k);
            extrude(&mut s, k);
            let direct = body(&mut s, "Body");
            close(
                &direct["volume"],
                whole_area(k) * k,
                &format!("{what}: whole"),
            );

            // Mirrored: the half's 6 points less the arc's own equation, 11
            // degrees of freedom (with a mirror line of its own, 4 more);
            // the two points on the line held there, 2 less.
            let mut s = session();
            new_document(&mut s, k);
            let mirror_line = if about == "line" {
                let line = run(
                    &mut s,
                    "sketch.line",
                    json!({"sketch": "S", "from": slant.json(-5.0 * k, 0.0), "to": slant.json(30.0 * k, 0.0), "construction": true}),
                );
                Some(line["entity"].as_str().unwrap().to_string())
            } else {
                None
            };
            let (entities, ends) = half(&mut s, frame, k);
            let before = if mirror_line.is_some() { 15 } else { 11 };
            clean(&mut s, before, &what);
            let about_param = mirror_line.clone().unwrap_or_else(|| about.to_string());
            let mirrored = made(
                &mut s,
                "sketch.mirror",
                json!({"sketch": "S", "entities": entities, "about": about_param}),
                before - 2,
                &what,
            );
            // The ends on the line are shared, not doubled.
            assert_eq!(mirrored["shared"], json!(ends), "{what}: {mirrored}");
            assert_eq!(mirrored["images"].as_array().unwrap().len(), 4);
            extrude(&mut s, k);
            let solid = body(&mut s, "Body");
            assert_eq!(solid["valid"], true, "{what}: {solid}");
            close(
                &solid["volume"],
                whole_area(k) * k,
                &format!("{what}: mirrored"),
            );
            close(
                &solid["area"],
                direct["area"].as_f64().unwrap(),
                &format!("{what}: area"),
            );
            assert_eq!(names_of(&solid).len(), names_of(&direct).len(), "{what}");
            assert_eq!(names_of(&solid).len(), 10, "{what}");
        }
    }
}

#[test]
fn a_mirrored_half_follows_its_original() {
    for k in SCALES {
        let what = format!("at {k}");
        let mut s = session();
        new_document(&mut s, k);
        set(&mut s, "wide", mm(15.0 * k));
        // The half above the x axis, held at expressions but for the end of
        // the arc that the last line meets, held there by its y (a vertical
        // last line would touch the arc there, a double root the solver
        // cannot count): none left.
        let p = |u: &str, v: f64| json!([u, mm(v * k)]);
        run(
            &mut s,
            "sketch.polyline",
            json!({"sketch": "S", "points": [p("0 mm", 0.0), p("0 mm", 20.0), p(&format!("wide - {}", mm(5.0 * k)), 20.0)]}),
        );
        run(
            &mut s,
            "sketch.arc",
            json!({"sketch": "S", "center": p(&format!("wide - {}", mm(5.0 * k)), 15.0), "start": [15.0 * k, 15.0 * k], "end": "e3"}),
        );
        run(
            &mut s,
            "sketch.line",
            json!({"sketch": "S", "from": "e7", "to": p("wide", 0.0)}),
        );
        run(
            &mut s,
            "sketch.constrain",
            json!({"sketch": "S", "type": "y", "entities": ["e7"], "value": mm(15.0 * k)}),
        );
        clean(&mut s, 0, &what);
        // The ends on the axis are held there by their coordinates already:
        // their holds on the axis line are kept all the same, the last two
        // constraints, and listed as redundant (they are what fails the
        // sketch should an end leave the axis).
        let mirrored = run(
            &mut s,
            "sketch.mirror",
            json!({"sketch": "S", "entities": ["e4", "e5", "e8", "e10"], "about": "x"}),
        );
        assert_eq!(mirrored["status"], "ok", "{what}: {mirrored}");
        assert_eq!(mirrored["dof"], 0, "{what}: {mirrored}");
        let listed = mirrored["constraints"].as_array().unwrap();
        // The axis line's four holds, the four image points' symmetry and
        // the two ends on the axis.
        assert_eq!(listed.len(), 10, "{what}: {mirrored}");
        let held = json!([listed[8], listed[9]]);
        assert_eq!(mirrored["redundant"], held, "{what}: {mirrored}");
        // The answer says what each is there for.
        let kept = mirrored["kept"].as_object().unwrap();
        assert_eq!(kept.len(), held.as_array().unwrap().len(), "{mirrored}");
        for id in held.as_array().unwrap() {
            assert_eq!(
                kept[id.as_str().unwrap()],
                "kept to hold the mirror's shared point on its line: leave it in",
                "{what}: {mirrored}"
            );
        }
        let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
        let on: Vec<&Value> = inspected["constraints"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|c| c["type"] == "pointOn")
            .collect();
        assert_eq!(on.len(), 2, "{what}: {inspected}");
        for c in &on {
            assert_eq!(c["state"], "redundant", "{what}: {c}");
        }
        assert_eq!(mirrored["construction"].as_array().unwrap().len(), 1);
        extrude(&mut s, k);
        let area = |wide: f64| {
            2.0 * (wide * 15.0 * k + (wide - 5.0 * k) * 5.0 * k + PI * 25.0 * k * k / 4.0)
        };
        close(&body(&mut s, "Body")["volume"], area(15.0 * k) * k, &what);
        set(&mut s, "wide", mm(18.0 * k));
        let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
        assert_eq!(inspected["status"], "ok", "{what}: {inspected}");
        assert_eq!(inspected["dof"], 0, "{what}: {inspected}");
        assert_eq!(inspected["redundant"], held, "{what}: {inspected}");
        close(&body(&mut s, "Body")["volume"], area(18.0 * k) * k, &what);
        // One undo step takes the whole mirror away.
        let mut s = session();
        new_document(&mut s, k);
        set(&mut s, "wide", mm(15.0 * k));
        run(
            &mut s,
            "sketch.polyline",
            json!({"sketch": "S", "points": [p("0 mm", 0.0), p("0 mm", 20.0), p("wide", 20.0), p("wide", 0.0)]}),
        );
        let before = sketch_of(&mut s);
        run(
            &mut s,
            "sketch.mirror",
            json!({"sketch": "S", "entities": ["e5", "e6", "e7"], "about": "x"}),
        );
        run(&mut s, "edit.undo", json!({}));
        assert_eq!(sketch_of(&mut s), before, "{what}");
    }
}

#[test]
fn a_mirrored_half_rectangle_held_square_is_not_over_constrained() {
    let mut s = session();
    new_document(&mut s, 1.0);
    run(
        &mut s,
        "sketch.polyline",
        json!({"sketch": "S", "points": [[0, 0], [20, 0], [20, 10], [0, 10]]}),
    );
    for (kind, line) in [
        ("horizontal", "e5"),
        ("vertical", "e6"),
        ("horizontal", "e7"),
    ] {
        run(
            &mut s,
            "sketch.constrain",
            json!({"sketch": "S", "type": kind, "entities": [line]}),
        );
    }
    // Four points less three directions: 5; the two on the axis held there.
    clean(&mut s, 5, "the half");
    let mirrored = made(
        &mut s,
        "sketch.mirror",
        json!({"sketch": "S", "entities": ["e5", "e6", "e7"], "about": "y"}),
        3,
        "mirrored",
    );
    // No direction of the original is copied: the images follow by their
    // symmetry alone.
    let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
    let directions = inspected["constraints"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|c| c["type"] == "horizontal" || c["type"] == "vertical")
        .count();
    assert_eq!(directions, 3, "{inspected}");
    assert_eq!(mirrored["images"].as_array().unwrap().len(), 3);
    extrude(&mut s, 1.0);
    close(&body(&mut s, "Body")["volume"], 400.0, "the whole");
}

#[test]
fn a_mirror_carries_construction_circles_and_splines() {
    let mut s = session();
    new_document(&mut s, 1.0);
    // e1, e2 and the construction line e3; the circle e5 about e4 off the
    // axis and e7 about e6 on it; the spline e12 on e8..e11.
    run(
        &mut s,
        "sketch.line",
        json!({"sketch": "S", "from": [-30, 5], "to": [-10, 25], "construction": true}),
    );
    run(
        &mut s,
        "sketch.circle",
        json!({"sketch": "S", "center": [-20, 0], "radius": 4}),
    );
    run(
        &mut s,
        "sketch.circle",
        json!({"sketch": "S", "center": [0, 30], "radius": 3}),
    );
    run(
        &mut s,
        "sketch.spline",
        json!({"sketch": "S", "control": [[-5, 10], [-15, 12], [-8, 20], [-2, 18]]}),
    );
    // The line's two points, each circle's centre and radius, the
    // spline's four points.
    clean(&mut s, 4 + 3 + 3 + 8, "the originals");
    let mirrored = made(
        &mut s,
        "sketch.mirror",
        json!({"sketch": "S", "entities": ["e3", "e5", "e7", "e12"], "about": "y"}),
        // The centre e6 on the axis, held there: one less.
        4 + 3 + 3 + 8 - 1,
        "mirrored",
    );
    // The circle about the axis is its own image.
    let images = mirrored["images"].as_array().unwrap();
    assert_eq!(images[2], "e7", "{mirrored}");
    let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
    let line = entity(&inspected, images[0].as_str().unwrap());
    assert_eq!(line["construction"], true, "{line}");
    at(
        xy(&inspected, line["start"].as_str().unwrap()),
        (30.0, 5.0),
        1.0,
        "line",
    );
    at(
        xy(&inspected, line["end"].as_str().unwrap()),
        (10.0, 25.0),
        1.0,
        "line",
    );
    let circle = entity(&inspected, images[1].as_str().unwrap());
    assert_eq!(circle["type"], "circle");
    at(
        xy(&inspected, circle["center"].as_str().unwrap()),
        (20.0, 0.0),
        1.0,
        "circle",
    );
    let spline = entity(&inspected, images[3].as_str().unwrap());
    assert_eq!(spline["type"], "spline");
    let control: Vec<(f64, f64)> = spline["control"]
        .as_array()
        .unwrap()
        .iter()
        .map(|p| xy(&inspected, p.as_str().unwrap()))
        .collect();
    for (got, want) in control
        .iter()
        .zip([(5.0, 10.0), (15.0, 12.0), (8.0, 20.0), (2.0, 18.0)])
    {
        at(*got, want, 1.0, "spline");
    }
    // The originals edited, the images follow.
    run(
        &mut s,
        "sketch.constrain",
        json!({"sketch": "S", "type": "radius", "entities": ["e5"], "value": "6 mm"}),
    );
    let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
    close(
        &entity(&inspected, images[1].as_str().unwrap())["radius"],
        6.0,
        "the image's radius",
    );
}

// ------------------------------------------------------------------ names

#[test]
fn a_feature_on_the_rounded_corners_edge_fails_by_name() {
    let mut s = session();
    new_document(&mut s, 1.0);
    run(
        &mut s,
        "sketch.rect",
        json!({"sketch": "S", "from": [0, 0], "to": [40, 20]}),
    );
    extrude(&mut s, 10.0);
    for (name, edge) in [
        ("Round", ["Body:side(e5)", "Body:side(e6)"]),
        ("Other", ["Body:side(e7)", "Body:side(e8)"]),
    ] {
        let made = run(
            &mut s,
            "feature.fillet",
            json!({"edges": [edge], "radius": 2, "name": name}),
        );
        assert_eq!(made["status"], "ok", "{made}");
    }
    let rounded = run(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e3"], "radius": 3}),
    );
    assert_eq!(rounded["status"], "ok", "{rounded}");
    // The side faces keep their names; the edge between them is gone, and
    // the fillet that named it fails saying so; the other edge's builds.
    let reason = failure(&mut s, "Round");
    assert!(
        reason.contains("side(e5)")
            && reason.contains("side(e6)")
            && reason.contains("do not meet in an edge"),
        "{reason}"
    );
    assert_eq!(rounded["failed"].as_array().unwrap().len(), 1, "{rounded}");
    // Undone, the fillet builds again.
    run(&mut s, "edit.undo", json!({}));
    let rebuilt = common::checked::feature(&mut s, "Round");
    assert_eq!(rebuilt["status"], "ok", "{rebuilt}");

    // The extruded corner without fillets: its side faces keep their
    // names, and the arc e12 has one of its own
    let mut s = session();
    new_document(&mut s, 1.0);
    run(
        &mut s,
        "sketch.rect",
        json!({"sketch": "S", "from": [0, 0], "to": [40, 20]}),
    );
    extrude(&mut s, 10.0);
    let before = names_of(&body(&mut s, "Body"));
    run(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e3"], "radius": 3}),
    );
    let after = names_of(&body(&mut s, "Body"));
    // (the caps are named by the curves of their loop, which gained one)
    for face in before.iter().filter(|n| n.contains("side(")) {
        assert!(after.contains(face), "{face}: {after:?}");
    }
    assert_eq!(after.len(), before.len() + 1, "{after:?}");
    assert!(after.iter().any(|n| n.ends_with("side(e12)")), "{after:?}");
}

// ---------------------------------------------------------------- refusals

/// A command that must be refused, saying `words`, the sketch as it was.
#[track_caller]
fn refused(s: &mut Session, id: &str, params: Value, words: &str) {
    let before = sketch_of(s);
    let message = error(s, id, params.clone());
    assert!(message.contains(words), "{id} {params}: {message}");
    assert_eq!(sketch_of(s), before, "{id} {params} changed the sketch");
}

#[test]
fn bad_corners_and_sizes_are_refused() {
    let mut s = session();
    new_document(&mut s, 1.0);
    // A rectangle e1..e8; an open polyline e9..e11, e12, e13 whose middle
    // corner is straight; a line e15 from the rectangle's corner e4 to e14.
    run(
        &mut s,
        "sketch.rect",
        json!({"sketch": "S", "from": [0, 0], "to": [40, 20]}),
    );
    run(
        &mut s,
        "sketch.polyline",
        json!({"sketch": "S", "points": [[0, 50], [10, 50], [20, 50]]}),
    );
    run(
        &mut s,
        "sketch.line",
        json!({"sketch": "S", "from": "e4", "to": [60, 40]}),
    );
    let fillet = |corners: Value, radius: Value| json!({"sketch": "S", "corners": corners, "radius": radius});
    for (params, words) in [
        (fillet(json!(["e99"]), json!(1)), "no entity e99"),
        (fillet(json!(["e5"]), json!(1)), "e5 is a line, not a point"),
        (fillet(json!(["e2", "e2"]), json!(1)), "given twice"),
        (fillet(json!([["e5", "e6"], "e3"]), json!(1)), "given twice"),
        (fillet(json!(["e9"]), json!(1)), "only e12 ends at e9"),
        (fillet(json!(["e10"]), json!(1)), "one straight line"),
        (fillet(json!(["e4"]), json!(1)), "3 curves end at e4"),
        (fillet(json!([["e5", "e7"]]), json!(1)), "share no end"),
        (fillet(json!([["e5", "e5"]]), json!(1)), "got e5 twice"),
        (
            fillet(json!([["e5"]]), json!(1)),
            "two lines that meet there",
        ),
        (fillet(json!([]), json!(1)), "is empty"),
        (
            fillet(json!(vec!["e2"; 51]), json!(1)),
            "at most 50 corners at a time, got 51",
        ),
        (
            fillet(json!({"a": 1}), json!(1)),
            "must be a list of corners",
        ),
        (
            fillet(json!(["e2"]), json!(0)),
            "more than the document's tolerance",
        ),
        (
            fillet(json!(["e2"]), json!(-3)),
            "more than the document's tolerance",
        ),
        (fillet(json!(["e2"]), json!("nope")), "radius"),
        (fillet(json!(["e2"]), json!("1 +")), "radius"),
        (fillet(json!(["e2"]), json!("30 deg")), "radius"),
        (
            json!({"sketch": "S", "corners": ["e2"]}),
            "missing parameter `radius`",
        ),
        (
            fillet(json!(["e1", "e2", "e3"]), json!(15)),
            "the largest radius that fits is less than 10",
        ),
        (fillet(json!(["e2"]), json!("1e300 mm")), "does not fit"),
    ] {
        refused(&mut s, "sketch.fillet", params, words);
    }
    let chamfer = |more: Value| {
        let mut params = json!({"sketch": "S", "corners": ["e2"]});
        for (key, value) in more.as_object().unwrap() {
            params[key] = value.clone();
        }
        params
    };
    for (params, words) in [
        (
            chamfer(json!({"distance": 2, "second": 3, "angle": 30})),
            "not both",
        ),
        (chamfer(json!({"distance": 2, "angle": 0})), "more than 0"),
        (chamfer(json!({"distance": 2, "angle": 100})), "never meets"),
        (
            chamfer(json!({"second": 3})),
            "missing parameter `distance`",
        ),
        (
            chamfer(json!({"distance": 30})),
            "the largest distance that fits is less than 20",
        ),
        (
            chamfer(json!({"distance": 3, "second": 45})),
            "does not fit",
        ),
    ] {
        refused(&mut s, "sketch.chamfer", params, words);
    }

    // A corner where a line meets an arc, a line in a pattern's seed.
    let mut s = session();
    new_document(&mut s, 1.0);
    run(
        &mut s,
        "sketch.path",
        json!({"sketch": "S", "start": [0, 0], "segments": [{"line": [20, 0]}, {"arc": [20, 10], "center": [20, 5]}, {"line": [0, 10]}], "closed": true}),
    );
    let path = sketch_of(&mut s).0;
    let corner = path
        .as_array()
        .unwrap()
        .iter()
        .find(|e| e["type"] == "point" && e["x"] == 20.0 && e["y"] == 0.0)
        .unwrap()["id"]
        .clone();
    refused(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": [corner], "radius": 1}),
        "is an arc: only a corner where two lines meet",
    );
    let mut s = session();
    new_document(&mut s, 1.0);
    run(
        &mut s,
        "sketch.rect",
        json!({"sketch": "S", "from": [0, 0], "to": [4, 2]}),
    );
    run(
        &mut s,
        "sketch.pattern",
        json!({"sketch": "S", "entities": ["e5", "e6", "e7", "e8"], "count": 3, "step": [10, 0]}),
    );
    refused(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e2"], "radius": 0.5}),
        "in the seed of pattern p1",
    );
}

#[test]
fn bad_mirrors_are_refused() {
    let mut s = session();
    new_document(&mut s, 1.0);
    // A polyline e1..e3 with lines e4, e5; a construction line e8 on e6,
    // e7; a line e11 across the y axis on e9, e10; a point e12; a formula
    // curve e15 on e13, e14.
    run(
        &mut s,
        "sketch.polyline",
        json!({"sketch": "S", "points": [[-10, 0], [-10, 10], [-5, 12]]}),
    );
    run(
        &mut s,
        "sketch.line",
        json!({"sketch": "S", "from": [0, -5], "to": [0, 30], "construction": true}),
    );
    run(
        &mut s,
        "sketch.line",
        json!({"sketch": "S", "from": [-5, 20], "to": [5, 20]}),
    );
    run(&mut s, "sketch.point", json!({"sketch": "S", "at": [3, 3]}));
    run(
        &mut s,
        "sketch.curve",
        json!({"sketch": "S", "x": "-20 mm - 5 mm * t", "y": "5 mm * t", "t": [0, 1]}),
    );
    let mirror = |entities: Value, about: Value| json!({"sketch": "S", "entities": entities, "about": about});
    for (params, words) in [
        (mirror(json!(["e99"]), json!("y")), "no entity e99"),
        (mirror(json!(["e4", "e4"]), json!("y")), "e4 is given twice"),
        (
            mirror(json!(["e4", "e8"]), json!("e8")),
            "e8 is the mirror line",
        ),
        (
            mirror(json!(["e4"]), json!("e12")),
            "the mirror line e12 is a point",
        ),
        (
            mirror(json!(["e4"]), json!("z")),
            "`about` must be the mirror line",
        ),
        (
            mirror(json!(["e4"]), json!(null)),
            "missing parameter `about`",
        ),
        (mirror(json!([]), json!("y")), "is empty"),
        (
            mirror(json!("e4"), json!("y")),
            "must be a list of entity ids",
        ),
        (mirror(json!(["e4[2]"]), json!("y")), "image of a pattern"),
        (mirror(json!(["e15"]), json!("y")), "given by formulas"),
        (
            mirror(json!(["e11"]), json!("y")),
            "symmetric about the mirror line already",
        ),
        (mirror(json!(["e4"]), json!("e99")), "no entity e99"),
    ] {
        refused(&mut s, "sketch.mirror", params, words);
    }
    // A mirror line of no length.
    run(
        &mut s,
        "sketch.line",
        json!({"sketch": "S", "from": [50, 50], "to": [50, 60]}),
    );
    run(
        &mut s,
        "sketch.constrain",
        json!({"sketch": "S", "type": "coincident", "entities": ["e16", "e17"]}),
    );
    refused(
        &mut s,
        "sketch.mirror",
        mirror(json!(["e4"]), json!("e18")),
        "has no length",
    );
}

// ------------------------------------------- the review of 2026-12-09

/// The most corners one call takes, on a held polygon: drawn, and
/// following the polygon's size and their own radius (100 in one call
/// were drawn and no longer followed their radius: the cap is what was
/// measured to follow).
#[test]
fn fifty_corners_in_one_call_follow_their_variables() {
    let n = 50.0_f64;
    let mut s = session();
    new_document(&mut s, 1.0);
    set(&mut s, "pr", mm(100.0));
    set(&mut s, "rr", mm(1.0));
    let polygon = run(
        &mut s,
        "sketch.polygon",
        json!({"sketch": "S", "center": ["0 mm", "0 mm"], "sides": 50, "radius": "pr"}),
    );
    assert_eq!(polygon["dof"], 0, "{polygon}");
    let rounded = made(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": polygon["points"], "radius": "rr"}),
        0,
        "fifty corners",
    );
    assert_eq!(rounded["arcs"].as_array().unwrap().len(), 50, "{rounded}");
    extrude(&mut s, 1.0);
    // A regular polygon of n sides in a circle of radius R, each corner
    // (of pi - 2 pi / n) rounded by r: the kite less the sector.
    let area = |big: f64, r: f64| {
        n / 2.0 * big * big * (2.0 * PI / n).psin() - n * r * r * ((PI / n).ptan() - PI / n)
    };
    close(&body(&mut s, "Body")["volume"], area(100.0, 1.0), "drawn");
    for (name, value, big, r) in [
        ("pr", 200.0, 200.0, 1.0),
        ("rr", 2.0, 200.0, 2.0),
        ("pr", 50.0, 50.0, 2.0),
        ("rr", 1.0, 50.0, 1.0),
    ] {
        set(&mut s, name, mm(value));
        clean(&mut s, 0, &format!("{name} {value}"));
        close(
            &body(&mut s, "Body")["volume"],
            area(big, r),
            &format!("{name} {value}"),
        );
    }
}

/// More corners than one call takes, in further calls on the same
/// polygon: 75 (50 and 25) follow the polygon's size and their radius as
/// 50 do; 100 (50 and 50) are drawn, and a change of a variable then
/// either follows or fails the sketch saying that the solve exceeded its
/// work limit (measured: it fails), with the sketch right again at the
/// values it was drawn with. Where that stops is the sketch's solve, not
/// the command.
#[test]
fn corners_in_further_calls_follow_up_to_what_the_solve_carries() {
    for (sides, must_follow) in [(75_usize, true), (100, false)] {
        let n = sides as f64;
        let mut s = session();
        new_document(&mut s, 1.0);
        set(&mut s, "pr", mm(100.0));
        set(&mut s, "rr", mm(1.0));
        let polygon = run(
            &mut s,
            "sketch.polygon",
            json!({"sketch": "S", "center": ["0 mm", "0 mm"], "sides": sides, "radius": "pr"}),
        );
        assert_eq!(polygon["dof"], 0, "{polygon}");
        let corners = polygon["points"].as_array().unwrap().clone();
        for chunk in corners.chunks(50) {
            // Each call with a radius of its own, held at the same
            // variable.
            let rounded = run(
                &mut s,
                "sketch.fillet",
                json!({"sketch": "S", "corners": chunk, "radius": "rr"}),
            );
            assert_eq!(rounded["status"], "ok", "{sides}: {rounded}");
            assert_eq!(rounded["dof"], 0, "{sides}: {rounded}");
        }
        extrude(&mut s, 1.0);
        let area = |big: f64, r: f64| {
            n / 2.0 * big * big * (2.0 * PI / n).psin() - n * r * r * ((PI / n).ptan() - PI / n)
        };
        close(&body(&mut s, "Body")["volume"], area(100.0, 1.0), "drawn");
        for (name, value, big, r) in [("pr", 200.0, 200.0, 1.0), ("rr", 2.0, 200.0, 2.0)] {
            run(
                &mut s,
                "variable.set",
                json!({"name": name, "expr": mm(value)}),
            );
            let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
            let what = format!("{sides} corners, {name} {value}");
            if inspected["status"] == "ok" {
                close(&body(&mut s, "Body")["volume"], area(big, r), &what);
            } else {
                assert!(!must_follow, "{what}: {}", inspected["error"]);
                let words = inspected["error"].as_str().unwrap();
                assert!(words.contains("exceeded its work limit"), "{what}: {words}");
                assert!(
                    words.contains(&format!("`{name}`, now ")),
                    "{what}: {words}"
                );
            }
        }
        // (Not `set`: with one of the two back the sketch may still fail.)
        for (name, value) in [("pr", 100.0), ("rr", 1.0)] {
            run(
                &mut s,
                "variable.set",
                json!({"name": name, "expr": mm(value)}),
            );
        }
        clean(
            &mut s,
            0,
            &format!("{sides} corners, the values drawn with"),
        );
        close(
            &body(&mut s, "Body")["volume"],
            area(100.0, 1.0),
            &format!("{sides} corners, the values drawn with"),
        );
    }
}

/// The check of the solved state that refuses a collapsed rounded corner
/// (`collapsed_corner` in `crates/regen/src/sketch.rs`), met by a drawing
/// made by hand of raw sketch commands: an arc whose two ends are joined
/// to one point by construction lines, each held by an angle constraint
/// (here from a free construction line, so that the sketch keeps two
/// degrees of freedom and nothing is held twice). Every point of the arc
/// is held by its coordinates, the ends 0, a half, 2, 10 and 100
/// tolerances apart and a quarter turn apart: the sketch fails only where
/// the ends lie within the document's tolerance of each other, at every
/// tolerance and scale, and an arc however small beside that solves as
/// it would without the check. The same arc with its ends on one place
/// and one of the two lines held by no angle constraint (a person's own
/// drawing, no corner's ties) is not looked at: it solves, as the solve
/// alone says it does.
#[test]
fn only_an_arc_tied_as_a_corner_with_its_ends_within_the_tolerance_is_refused() {
    for (tolerance, k) in [
        (1e-9, 1e-3),
        (1e-9, 1.0),
        (1e-9, 1e3),
        (1e-6, 1e-3),
        (1e-6, 1.0),
        (1e-6, 1e3),
        (1e-3, 1.0),
        (1e-3, 1e3),
    ] {
        for (apart, tied, collapsed) in [
            (Some(0.0), true, true),
            (Some(0.5), true, true),
            (Some(2.0), true, false),
            (Some(10.0), true, false),
            (Some(100.0), true, false),
            (None, true, false),
            (Some(0.0), false, false),
        ] {
            let what = format!(
                "tolerance {tolerance}, scale {k}, ends {apart:?} tolerances apart, tied {tied}"
            );
            let mut s = session();
            run(
                &mut s,
                "file.new",
                json!({"units": "mm", "tolerance": tolerance}),
            );
            run(&mut s, "sketch.create", json!({"name": "S"}));
            let r = 10.0 * k;
            // The arc from (r, 0) counter-clockwise about the origin: its
            // chord is `apart` tolerances long (2 r sin(turn / 2), which
            // is r turn to twelve digits at these sizes).
            let turn = apart.map_or(PI / 2.0, |m| m * tolerance / r);
            let held = |s: &mut Session, x: f64, y: f64| {
                let made = run(
                    s,
                    "sketch.point",
                    json!({"sketch": "S", "at": [mm(x), mm(y)]}),
                );
                made["entity"].as_str().unwrap().to_string()
            };
            let free = |s: &mut Session, x: f64, y: f64| {
                let made = run(s, "sketch.point", json!({"sketch": "S", "at": [x, y]}));
                made["entity"].as_str().unwrap().to_string()
            };
            let line = |s: &mut Session, from: &str, to: &str| {
                let made = run(
                    s,
                    "sketch.line",
                    json!({"sketch": "S", "from": from, "to": to, "construction": true}),
                );
                made["entity"].as_str().unwrap().to_string()
            };
            let center = held(&mut s, 0.0, 0.0);
            let start = held(&mut s, r, 0.0);
            // The end drawn a quarter turn on and then held where it is
            // wanted, so that the arc is drawn as an arc.
            let end = free(&mut s, 0.0, r);
            let corner = held(&mut s, 2.0 * r, 0.0);
            run(
                &mut s,
                "sketch.arc",
                json!({"sketch": "S", "center": center, "start": start, "end": end}),
            );
            for (kind, value) in [("x", r * turn.pcos()), ("y", r * turn.psin())] {
                run(
                    &mut s,
                    "sketch.constrain",
                    json!({"sketch": "S", "type": kind, "entities": [end], "value": mm(value)}),
                );
            }
            let tie1 = line(&mut s, &start, &corner);
            let tie2 = line(&mut s, &corner, &end);
            // Each tie held 30 degrees from a free line at its end of the
            // arc.
            let (down, up) = (-PI / 6.0, 5.0 * PI / 6.0);
            let q1 = free(&mut s, r + r * down.pcos(), r * down.psin());
            let q2 = free(
                &mut s,
                r * turn.pcos() + r * up.pcos(),
                r * turn.psin() + r * up.psin(),
            );
            let from1 = line(&mut s, &start, &q1);
            let from2 = line(&mut s, &end, &q2);
            let mut pairs = vec![(from1, tie1)];
            if tied {
                pairs.push((from2, tie2));
            }
            for (from, tie) in pairs {
                run(
                    &mut s,
                    "sketch.constrain",
                    json!({"sketch": "S", "type": "angle", "entities": [from, tie], "value": "30 deg"}),
                );
            }
            let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
            if collapsed {
                assert_eq!(inspected["status"], "failed", "{what}: {inspected}");
                let words = inspected["error"].as_str().unwrap();
                assert!(
                    words.starts_with(&format!(
                        "the rounded corner at {corner} has collapsed: the two ends of its arc"
                    )),
                    "{what}: {words}"
                );
            } else {
                assert_eq!(inspected["status"], "ok", "{what}: {inspected}");
                assert!(
                    inspected.get("conflicting").is_none(),
                    "{what}: {inspected}"
                );
            }
        }
    }
}

// ------------------------------------------ the review's round two

/// The sketch `S` solved and held, whatever it lists as redundant on
/// purpose.
#[track_caller]
fn clean_but_kept(s: &mut Session, what: &str) {
    let inspected = run(s, "sketch.inspect", json!({"sketch": "S"}));
    assert_eq!(inspected["status"], "ok", "{what}: {inspected}");
    assert_eq!(inspected["dof"], 0, "{what}: {inspected}");
    assert!(
        inspected.get("conflicting").is_none(),
        "{what}: {inspected}"
    );
}

/// What a fillet of radius `r` takes from a corner of angle `theta`.
fn rounded_off(r: f64, theta: f64) -> f64 {
    r * r * (1.0 / (theta / 2.0).ptan() - (PI - theta) / 2.0)
}

/// R2-1 (a). A line whose two points are held at numbers a person wrote
/// (no variable or table in any of the four coordinates) is turned by
/// nothing but an edit of those numbers, so its corner puts no guard on
/// it: a person who tilts it tilts it. The bottom of a rectangle written
/// at `5 mm` twice, its right end taken to `8 mm`: the quadrilateral, with
/// its corner rounded or cut, against the closed form.
#[test]
fn a_line_held_at_plain_numbers_has_no_guard_and_tilts() {
    for form in ["rounded", "cut"] {
        let mut s = session();
        new_document(&mut s, 1.0);
        let drawn = run(
            &mut s,
            "sketch.polyline",
            json!({"sketch": "S", "closed": true, "points": [
                ["0 mm", "5 mm"], ["40 mm", "5 mm"], ["40 mm", "25 mm"], ["0 mm", "25 mm"]]}),
        );
        assert_eq!(drawn["dof"], 0, "{drawn}");
        let cornered = if form == "rounded" {
            made(
                &mut s,
                "sketch.fillet",
                json!({"sketch": "S", "corners": ["e2"], "radius": "3 mm"}),
                0,
                form,
            )
        } else {
            made(
                &mut s,
                "sketch.chamfer",
                json!({"sketch": "S", "corners": ["e2"], "distance": "3 mm"}),
                0,
                form,
            )
        };
        // No guard, no axis line: the corner's three ties alone.
        assert!(cornered.get("redundant").is_none(), "{form}: {cornered}");
        assert!(cornered.get("kept").is_none(), "{form}: {cornered}");
        assert_eq!(
            cornered["construction"].as_array().unwrap().len(),
            3,
            "{form}: {cornered}"
        );
        extrude(&mut s, 1.0);
        // The y of e2 (c4) from 5 to 8 mm.
        run(
            &mut s,
            "sketch.edit",
            json!({"sketch": "S", "constraint": "c4", "value": "8 mm"}),
        );
        clean(&mut s, 0, &format!("{form}, tilted"));
        // (0, 5), (40, 8), (40, 25), (0, 25): 740, less the corner at
        // (40, 8), whose angle is a quarter turn and atan(3 / 40).
        let theta = PI / 2.0 + 3.0_f64.patan2(40.0);
        let taken = if form == "rounded" {
            rounded_off(3.0, theta)
        } else {
            4.5 * theta.psin()
        };
        close(&body(&mut s, "Body")["volume"], 740.0 - taken, form);
        // And back.
        run(
            &mut s,
            "sketch.edit",
            json!({"sketch": "S", "constraint": "c4", "value": "5 mm"}),
        );
        clean(&mut s, 0, &format!("{form}, level again"));
    }
}

/// R2-1 (b). Where the guard stays (a rectangle written with `w` and `h`:
/// a size below 0 would flip its lines) and a person tilts the guarded
/// line by hand, the sketch fails, and its words say what the blamed
/// constraint is and that deleting it lets the line tilt; the guard's
/// note says the same. With the guard deleted the corner follows the
/// tilt and the sizes. What the guard kept is then gone with it: a size
/// taken below 0 is drawn or fails the sketch, and the step back is right
/// or fails with words that name the size, and undoing the two steps is the sketch as it was (measured: from
/// (-40, -20), drawn there, the step back fails; the far jump owed in the
/// design note, which the guard is there to keep a level rectangle from).
#[test]
fn a_guarded_line_tilted_by_hand_names_its_guard_and_follows_once_it_is_deleted() {
    let mut s = session();
    new_document(&mut s, 1.0);
    set(&mut s, "w", mm(40.0));
    set(&mut s, "h", mm(20.0));
    run(
        &mut s,
        "sketch.polyline",
        json!({"sketch": "S", "closed": true, "points": [
            ["0 mm", "0 mm"], ["w", "0 mm"], ["w", "h"], ["0 mm", "h"]]}),
    );
    let rounded = run(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e2"], "radius": "3 mm"}),
    );
    assert_eq!(rounded["status"], "ok", "{rounded}");
    assert_eq!(rounded["dof"], 0, "{rounded}");
    // One guard, on the bottom (e5, the line that ends at the corner).
    let kept = rounded["kept"].as_object().unwrap();
    assert_eq!(kept.len(), 1, "{rounded}");
    let (guard, note) = kept.iter().next().unwrap();
    assert_eq!(note, KEPT_WAY, "{rounded}");
    assert_eq!(rounded["redundant"], json!([guard]), "{rounded}");
    extrude(&mut s, 1.0);
    for name in ["w", "h"] {
        run(&mut s, "variable.publish", json!({"name": name}));
    }
    // The y of e2 (c4) to 8 mm: the bottom tilted by hand.
    run(
        &mut s,
        "sketch.edit",
        json!({"sketch": "S", "constraint": "c4", "value": "8 mm"}),
    );
    let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
    assert_eq!(inspected["status"], "failed", "{inspected}");
    let words = str_of(&inspected["error"]);
    assert!(
        words.contains(&format!(
            ". {guard} keeps the line e5 the way it was drawn (level, running to the right); to let the line tilt or turn, delete {guard}; without it a size taken below 0 can turn the drawing half round, and the step back may then fail until undone. "
        )),
        "{words}"
    );
    assert!(
        words.contains("c4 holds the y of e2 at `8 mm`, now 8 mm"),
        "{words}"
    );
    let entry = inspected["constraints"]
        .as_array()
        .unwrap()
        .iter()
        .find(|c| c["id"] == guard.as_str())
        .unwrap();
    assert_eq!(entry["note"], KEPT_WAY, "{entry}");
    // The guard deleted: the tilt is drawn.
    let deleted = run(
        &mut s,
        "sketch.delete",
        json!({"sketch": "S", "constraint": guard}),
    );
    assert_eq!(deleted["status"], "ok", "{deleted}");
    assert_eq!(deleted["dof"], 0, "{deleted}");
    assert!(deleted.get("redundant").is_none(), "{deleted}");
    // (0, 0), (w, 8), (w, h), (0, h): w (2 h - 8) / 2, less the corner
    // at (w, 8), a quarter turn and atan(8 / w).
    let right =
        |w: f64, h: f64| w * (2.0 * h - 8.0) / 2.0 - rounded_off(3.0, PI / 2.0 + 8.0_f64.patan2(w));
    close(&body(&mut s, "Body")["volume"], right(40.0, 20.0), "tilted");
    run(
        &mut s,
        "variable.set",
        json!({"name": "w", "expr": "30 mm"}),
    );
    clean(&mut s, 0, "tilted, w 30");
    close(
        &body(&mut s, "Body")["volume"],
        right(30.0, 20.0),
        "tilted, w 30",
    );
    // Sizes above 0, far ones too, and back in one step: as it was.
    for (w, h) in [(400.0, 200.0), (10.0, 12.0), (100.0, 30.0)] {
        run(
            &mut s,
            "param.set",
            json!({"values": {"w": mm(w), "h": mm(h)}}),
        );
        clean(&mut s, 0, &format!("({w}, {h})"));
        close(
            &body(&mut s, "Body")["volume"],
            right(w, h),
            &format!("({w}, {h})"),
        );
        run(
            &mut s,
            "param.set",
            json!({"values": {"w": "40 mm", "h": "20 mm"}}),
        );
        clean(&mut s, 0, &format!("back from ({w}, {h})"));
        close(
            &body(&mut s, "Body")["volume"],
            right(40.0, 20.0),
            &format!("back from ({w}, {h})"),
        );
    }
    // Both sizes below 0 in one step, each from the sketch as drawn (a
    // failed return is undone): drawn there or failed; the step back
    // right, or failed with words, and then undone to the sketch as drawn.
    for (w, h) in [(-40.0, -20.0), (-400.0, -200.0), (-10.0, -20.0)] {
        run(
            &mut s,
            "param.set",
            json!({"values": {"w": mm(w), "h": mm(h)}}),
        );
        let there = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
        run(
            &mut s,
            "param.set",
            json!({"values": {"w": "40 mm", "h": "20 mm"}}),
        );
        let back = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
        println!(
            "TILTED without its guard at ({w}, {h}): {}; back: {}",
            there["status"], back["status"]
        );
        if back["status"] == "ok" {
            clean(&mut s, 0, &format!("back from ({w}, {h})"));
            close(
                &body(&mut s, "Body")["volume"],
                right(40.0, 20.0),
                &format!("back from ({w}, {h})"),
            );
        } else {
            let words = str_of(&back["error"]);
            assert!(
                words.contains("`w`, now 40 mm"),
                "back from ({w}, {h}): {words}"
            );
            // Out of it by undoing both steps.
            run(&mut s, "edit.undo", json!({}));
            run(&mut s, "edit.undo", json!({}));
            clean(&mut s, 0, &format!("undone from ({w}, {h})"));
        }
        close(
            &body(&mut s, "Body")["volume"],
            right(40.0, 20.0),
            &format!("after ({w}, {h})"),
        );
    }
}

/// R2-2. A rectangle whose lines are level only by the values of their
/// ends, written apart (`"w"` and `"w + 0 mm"`, `"0"` and `"0 mm"`), is
/// guarded as one written alike: both sizes below 0 in one step fail the
/// sketch naming the size, nothing is stored half round, and the sizes
/// back are the rectangle (the review's round two: without a guard it was
/// stored half round at (-400, -200) and the step back failed). The grid
/// of `sketch_corners_fold.rs` walks these and their kin.
#[test]
fn a_rectangle_level_by_values_written_apart_is_guarded() {
    let mut s = session();
    new_document(&mut s, 1.0);
    set(&mut s, "w", mm(40.0));
    set(&mut s, "h", mm(20.0));
    run(
        &mut s,
        "sketch.polyline",
        json!({"sketch": "S", "closed": true, "points": [
            ["0 mm", "0 mm"], ["w", "0"], ["w + 0 mm", "h"], ["0", "h"]]}),
    );
    let rounded = run(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e2"], "radius": "3 mm"}),
    );
    assert_eq!(rounded["status"], "ok", "{rounded}");
    let kept = rounded["kept"].as_object().unwrap();
    assert_eq!(kept.len(), 1, "{rounded}");
    assert!(kept.values().all(|note| note == KEPT_WAY), "{rounded}");
    extrude(&mut s, 1.0);
    let right = 800.0 - (1.0 - PI / 4.0) * 9.0;
    close(&body(&mut s, "Body")["volume"], right, "drawn");
    for name in ["w", "h"] {
        run(&mut s, "variable.publish", json!({"name": name}));
    }
    for (w, h) in [(-400.0, -200.0), (-40.0, -20.0), (-40.0, 20.0)] {
        run(
            &mut s,
            "param.set",
            json!({"values": {"w": mm(w), "h": mm(h)}}),
        );
        let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
        assert_eq!(inspected["status"], "failed", "({w}, {h}): {inspected}");
        let words = str_of(&inspected["error"]);
        assert!(words.contains("`w`, now "), "({w}, {h}): {words}");
        run(
            &mut s,
            "param.set",
            json!({"values": {"w": "40 mm", "h": "20 mm"}}),
        );
        close(
            &body(&mut s, "Body")["volume"],
            right,
            &format!("back from ({w}, {h})"),
        );
    }
}

/// A line that is level only at the values of the moment is not level
/// for a corner, and gets no guard: the ends of a bottom written with two
/// different variables that are equal when the corner is made (the
/// bottom tilts when one of them changes), and the sides of a rectangle
/// written in a frame that turns by an angle and drawn at 0 degrees (it
/// turns with the angle, through any angle and back). Told by evaluating
/// the ends' coordinates at other values of the variables.
#[test]
fn a_line_level_only_at_the_values_of_the_moment_has_no_guard() {
    // Two variables, equal now.
    let mut s = session();
    new_document(&mut s, 1.0);
    for (name, value) in [("w", 40.0), ("h", 20.0), ("ya", 0.0), ("yb", 0.0)] {
        set(&mut s, name, mm(value));
    }
    run(
        &mut s,
        "sketch.polyline",
        json!({"sketch": "S", "closed": true, "points": [
            ["0 mm", "ya"], ["w", "yb"], ["w", "h"], ["0 mm", "h"]]}),
    );
    let rounded = run(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e2"], "radius": "3 mm"}),
    );
    assert_eq!(rounded["status"], "ok", "{rounded}");
    // One guard, and it is the upright side's (e6, both ends at `w`), not
    // the bottom's.
    let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
    let guarded: Vec<&Value> = inspected["constraints"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|c| c.get("note").is_some())
        .map(|c| &c["entities"][1])
        .collect();
    assert_eq!(guarded, [&json!("e6")], "{inspected}");
    extrude(&mut s, 1.0);
    set(&mut s, "yb", mm(8.0));
    clean_but_kept(&mut s, "the bottom tilted by its variable");
    close(
        &body(&mut s, "Body")["volume"],
        640.0 - rounded_off(3.0, PI / 2.0 + 8.0_f64.patan2(40.0)),
        "the bottom tilted by its variable",
    );
    set(&mut s, "yb", mm(0.0));
    close(
        &body(&mut s, "Body")["volume"],
        800.0 - (1.0 - PI / 4.0) * 9.0,
        "level again",
    );

    // A frame that turns, drawn square to the axes.
    let mut s = session();
    new_document(&mut s, 1.0);
    set(&mut s, "w", mm(40.0));
    set(&mut s, "h", mm(20.0));
    run(
        &mut s,
        "variable.set",
        json!({"name": "ang", "expr": "0 deg"}),
    );
    run(
        &mut s,
        "sketch.polyline",
        json!({"sketch": "S", "closed": true, "points": [
            ["0 mm", "0 mm"],
            ["w * cos(ang)", "w * sin(ang)"],
            ["w * cos(ang) - h * sin(ang)", "w * sin(ang) + h * cos(ang)"],
            ["-h * sin(ang)", "h * cos(ang)"]]}),
    );
    let rounded = made(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e2"], "radius": "3 mm"}),
        0,
        "a corner on the frame",
    );
    assert!(rounded.get("kept").is_none(), "{rounded}");
    assert!(rounded.get("redundant").is_none(), "{rounded}");
    extrude(&mut s, 1.0);
    let right = 800.0 - (1.0 - PI / 4.0) * 9.0;
    for degrees in [30.0, 90.0, 200.0, -45.0, 0.0] {
        run(
            &mut s,
            "variable.set",
            json!({"name": "ang", "expr": format!("{degrees} deg")}),
        );
        clean(&mut s, 0, &format!("turned to {degrees}"));
        close(
            &body(&mut s, "Body")["volume"],
            right,
            &format!("turned to {degrees}"),
        );
    }
}

/// "One value whatever the variables are" is told at the document's values
/// and at two other settings of its variables (each number a few percent
/// more, its sign kept). The bottom of a rectangle from `["0 mm", "h0"]`
/// to `["w", <another spelling of h0>]`: guarded (the guard is the
/// bottom's, e5) where the spelling is the same value by another formula
/// (`sqrt(h0 * h0)`, `h0 / 1`, a variable defined as `h0 + 0 mm`), and
/// also where three settings agree and a fourth would not (`min(h0, 8
/// mm)` with h0 at 5: h0 at 10 then meets the guard's words); not guarded
/// where the other end is a variable of its own that is equal now (the
/// guard is then the upright side's, e6). The command leaves the
/// document's variables as they were.
#[test]
fn one_value_is_told_at_two_other_settings_of_the_variables() {
    for (spelling, guarded) in [
        ("sqrt(h0 * h0)", "e5"),
        ("h0 / 1", "e5"),
        ("h1", "e5"),
        ("min(h0, 8 mm)", "e5"),
        // No value at another setting (k1 passes k2, or does not): equal
        // now and not refuted, one value (the review's round three).
        (
            "h0 + sqrt(k2 * k2 - k1 * k1) - sqrt(k2 * k2 - k1 * k1)",
            "e5",
        ),
        ("h2", "e6"),
    ] {
        let mut s = session();
        new_document(&mut s, 1.0);
        for (name, expr) in [
            ("w", "40 mm"),
            ("h", "20 mm"),
            ("h0", "5 mm"),
            ("h1", "h0 + 0 mm"),
            ("h2", "5 mm"),
            ("k1", "10 mm"),
            ("k2", "10.01 mm"),
        ] {
            run(&mut s, "variable.set", json!({"name": name, "expr": expr}));
        }
        let drawn = run(
            &mut s,
            "sketch.polyline",
            json!({"sketch": "S", "closed": true, "points": [
                ["0 mm", "h0"], ["w", spelling], ["w", "h"], ["0 mm", "h"]]}),
        );
        assert_eq!(drawn["dof"], 0, "{spelling}: {drawn}");
        let variables = run(&mut s, "document.inspect", json!({}))["variables"].clone();
        assert!(variables.is_array(), "{variables}");
        let rounded = run(
            &mut s,
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e2"], "radius": "3 mm"}),
        );
        assert_eq!(rounded["status"], "ok", "{spelling}: {rounded}");
        assert_eq!(
            run(&mut s, "document.inspect", json!({}))["variables"],
            variables,
            "{spelling}: the command changed the variables"
        );
        let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
        let guards: Vec<(&Value, &Value)> = inspected["constraints"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|c| c.get("note").is_some())
            .map(|c| (&c["id"], &c["entities"][1]))
            .collect();
        assert_eq!(guards.len(), 1, "{spelling}: {inspected}");
        assert_eq!(guards[0].1, guarded, "{spelling}: {inspected}");
        if spelling == "min(h0, 8 mm)" {
            // Past 8 mm the two ends part, and the guard says what it is.
            let guard = guards[0].0.as_str().unwrap().to_string();
            run(
                &mut s,
                "variable.set",
                json!({"name": "h0", "expr": "10 mm"}),
            );
            let failed = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
            assert_eq!(failed["status"], "failed", "{failed}");
            let words = str_of(&failed["error"]);
            assert!(
                words.contains(&format!(
                    "{guard} keeps the line e5 the way it was drawn (level, running to the right); to let the line tilt or turn, delete {guard}"
                )),
                "{words}"
            );
        }
    }
}

/// R3-2. A guard is known by what it ties: an angle of quarter turns from
/// the sketch's x axis line as the commands make it (a construction line
/// held at plain numbers on the x axis). A person's own angle from
/// another reference line (held at plain numbers off the x axis, or with
/// an end held by an expression) is no guard: no note, nothing under
/// `kept`, and a failure does not speak of a corner. One from a line like
/// the axis line itself is the same hold and is taken for one.
#[test]
fn a_persons_own_angle_is_a_guard_only_from_the_x_axis_line() {
    for (from, to, guard) in [
        (["0", "5"], ["20", "5"], false),
        (["0", "0"], ["20", "0 mm"], false),
        (["0", "0"], ["20", "0"], true),
    ] {
        let what = format!("a reference line from {from:?} to {to:?}");
        let mut s = session();
        new_document(&mut s, 1.0);
        let point = |s: &mut Session, at: Value| {
            let made = run(s, "sketch.point", json!({"sketch": "S", "at": at}));
            made["entity"].as_str().unwrap().to_string()
        };
        let (a, b) = (point(&mut s, json!(from)), point(&mut s, json!(to)));
        let (p, q) = (
            point(&mut s, json!([10, 10])),
            point(&mut s, json!([30, 10])),
        );
        let line = |s: &mut Session, from: &str, to: &str, construction: bool| {
            let made = run(
                s,
                "sketch.line",
                json!({"sketch": "S", "from": from, "to": to, "construction": construction}),
            );
            made["entity"].as_str().unwrap().to_string()
        };
        let reference = line(&mut s, &a, &b, true);
        let held = line(&mut s, &p, &q, false);
        let made = run(
            &mut s,
            "sketch.constrain",
            json!({"sketch": "S", "type": "angle", "entities": [reference, held], "value": "0 deg"}),
        );
        assert_eq!(made["status"], "ok", "{what}: {made}");
        assert!(made.get("kept").is_none(), "{what}: {made}");
        let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
        let noted = inspected["constraints"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|c| c.get("note").is_some())
            .count();
        assert_eq!(noted, usize::from(guard), "{what}: {inspected}");
    }
}

/// R2-3. A size whose cut would be shorter than the document's tolerance
/// is refused at the command, with the smallest that works: a corner's
/// ties are lines from its cuts to the corner point, and a line no longer
/// than the tolerance has no direction for the solve (the sketch was left
/// failed on its own ties). A corner of 150 degrees at a tolerance of
/// 1e-6: a radius of two tolerances begins 0.54 of a tolerance from the
/// corner point; a cut by a distance of two tolerances has its middle
/// half a tolerance above the first line.
#[test]
fn a_cut_shorter_than_the_tolerance_is_refused_with_the_smallest_that_works() {
    let drawn = || -> Session {
        let mut s = session();
        new_document(&mut s, 1.0);
        // The corner at e2 = (20, 0): the way turns left by 30 degrees
        // there, so its angle is 150.
        let (c, sn) = (30.0_f64.to_radians().pcos(), 30.0_f64.to_radians().psin());
        run(
            &mut s,
            "sketch.polyline",
            json!({"sketch": "S", "closed": true, "points": [
                [0, 0], [20, 0], [20.0 + 20.0 * c, 20.0 * sn], [0, 30]]}),
        );
        s
    };
    let mut s = drawn();
    refused(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e2"], "radius": 2e-6}),
        "is too small for the corner at e2: what it cuts from e5 would be",
    );
    refused(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e2"], "radius": 2e-6}),
        "the smallest radius that works there is more than 0.00000373",
    );
    // Five tolerances: 1.34 of a tolerance along each line, drawn.
    let rounded = run(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e2"], "radius": 5e-6}),
    );
    assert_eq!(rounded["status"], "ok", "{rounded}");
    let mut s = drawn();
    refused(
        &mut s,
        "sketch.chamfer",
        json!({"sketch": "S", "corners": ["e2"], "distance": 2e-6}),
        "is too small for the corner at e2: the middle of its cut above e5 would be",
    );
    refused(
        &mut s,
        "sketch.chamfer",
        json!({"sketch": "S", "corners": ["e2"], "distance": 2e-6}),
        "the smallest distance that works there is more than 0.00000",
    );
    let cut = run(
        &mut s,
        "sketch.chamfer",
        json!({"sketch": "S", "corners": ["e2"], "distance": 8e-6}),
    );
    assert_eq!(cut["status"], "ok", "{cut}");
}

/// A person who deletes the `horizontal` of a line whose corner guards
/// its way is told that the line is still held, and by what; the guard
/// keeps its note when it is no longer redundant.
#[test]
fn a_lines_own_level_deleted_says_the_guard_still_holds_it() {
    let mut s = session();
    new_document(&mut s, 1.0);
    made(
        &mut s,
        "sketch.rect",
        json!({"sketch": "S", "from": ["0 mm", "0 mm"], "to": ["40 mm", "20 mm"]}),
        0,
        "the rectangle",
    );
    let rounded = made(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e3"], "radius": "3 mm"}),
        0,
        "rounded",
    );
    let kept = rounded["kept"].as_object().unwrap();
    assert_eq!(kept.len(), 1, "{rounded}");
    let guard = kept.keys().next().unwrap().clone();
    let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
    let level = inspected["constraints"]
        .as_array()
        .unwrap()
        .iter()
        .find(|c| c["type"] == "horizontal" && c["entities"] == json!(["e5"]))
        .unwrap()["id"]
        .clone();
    let deleted = run(
        &mut s,
        "sketch.delete",
        json!({"sketch": "S", "constraint": level}),
    );
    assert_eq!(deleted["dof"], 0, "{deleted}");
    let warning = str_of(&deleted["warnings"][0]);
    assert!(
        warning.starts_with(&format!(
            "e5 is still held level by {guard}, the corner's guard of the way it was drawn"
        )),
        "{warning}"
    );
    assert!(deleted.get("redundant").is_none(), "{deleted}");
    let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
    let entry = inspected["constraints"]
        .as_array()
        .unwrap()
        .iter()
        .find(|c| c["id"] == guard.as_str())
        .unwrap();
    assert_eq!(entry["state"], "satisfied", "{entry}");
    assert_eq!(entry["note"], KEPT_WAY, "{entry}");
}

#[test]
fn a_corner_rounded_or_cut_before_is_refused_and_a_cuts_own_corner_is_taken() {
    let mut s = session();
    new_document(&mut s, 1.0);
    run(
        &mut s,
        "sketch.rect",
        json!({"sketch": "S", "from": ["0 mm", "0 mm"], "to": ["40 mm", "20 mm"]}),
    );
    let rounded = made(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e3"], "radius": "3 mm"}),
        0,
        "rounded",
    );
    let cut = made(
        &mut s,
        "sketch.chamfer",
        json!({"sketch": "S", "corners": ["e2"], "distance": "4 mm", "second": "6 mm"}),
        0,
        "cut",
    );
    // The corner points are held by the ties of their corners: no corner
    // is made of those.
    for corner in ["e3", "e2"] {
        for (id, params) in [
            (
                "sketch.fillet",
                json!({"sketch": "S", "corners": [corner], "radius": 1}),
            ),
            (
                "sketch.chamfer",
                json!({"sketch": "S", "corners": [corner], "distance": 1}),
            ),
        ] {
            refused(&mut s, id, params, "is rounded or cut already");
        }
    }
    let ties = rounded["construction"].as_array().unwrap();
    refused(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": [[ties[0], ties[1]]], "radius": 1}),
        "it is no side of a corner",
    );
    // The corner a cut makes with its line is a corner of two lines:
    // rounded, the cut's own ties still hold it (the cut's end on the
    // right side, 4 below the corner at (40, 20), rounded by 1).
    let end = cut["points"][0][0].clone();
    let line = cut["lines"][0].clone();
    let again = made(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": [end], "radius": "1 mm"}),
        0,
        "the cut's corner rounded",
    );
    assert_eq!(again["sides"][0][1], line, "{again}");
    extrude(&mut s, 1.0);
    // From the side onto the cut (6 across for 4 up) the way turns by
    // atan(6 / 4).
    let turn = 6.0_f64.patan2(4.0);
    let theta = PI - turn;
    let small = 1.0 / (theta / 2.0).ptan() - (PI - theta) / 2.0;
    close(
        &body(&mut s, "Body")["volume"],
        800.0 - (1.0 - PI / 4.0) * 9.0 - 12.0 - small,
        "a rounded corner, a cut and the cut's corner rounded",
    );
}

#[test]
fn a_mirror_made_twice_is_refused_and_an_axis_is_made_once() {
    let mut s = session();
    new_document(&mut s, 1.0);
    // e1 to e4 and the lines e5 to e7: a half with its ends on the y axis.
    run(
        &mut s,
        "sketch.polyline",
        json!({"sketch": "S", "points": [[0, 0], [20, 0], [20, 10], [0, 15]]}),
    );
    let mirror =
        |entities: Value, about: &str| json!({"sketch": "S", "entities": entities, "about": about});
    let first = run(
        &mut s,
        "sketch.mirror",
        mirror(json!(["e5", "e6", "e7"]), "y"),
    );
    assert_eq!(first["status"], "ok", "{first}");
    let axis = first["about"].clone();
    assert_eq!(first["construction"], json!([axis]), "{first}");
    // The same entities again, and their images back: an image would lie
    // on a curve that is there.
    refused(
        &mut s,
        "sketch.mirror",
        mirror(json!(["e5", "e6", "e7"]), "y"),
        "is mirrored about",
    );
    refused(
        &mut s,
        "sketch.mirror",
        mirror(first["images"].clone(), "y"),
        "is mirrored about",
    );
    refused(
        &mut s,
        "sketch.mirror",
        mirror(json!(["e6"]), axis.as_str().unwrap()),
        "is mirrored about",
    );
    // Something else about the same axis: the axis line there is, no
    // second one.
    let circle = run(
        &mut s,
        "sketch.circle",
        json!({"sketch": "S", "center": [8, 5], "radius": 2}),
    );
    let second = run(
        &mut s,
        "sketch.mirror",
        mirror(json!([circle["entity"]]), "y"),
    );
    assert_eq!(second["status"], "ok", "{second}");
    assert_eq!(second["about"], axis, "{second}");
    assert!(second.get("construction").is_none(), "{second}");
    extrude(&mut s, 1.0);
    // The whole (a trapezoid twice) less the two holes.
    close(
        &body(&mut s, "Body")["volume"],
        2.0 * 250.0 - 2.0 * PI * 4.0,
        "the whole with its two holes",
    );
    // About the other axis a line of its own.
    let other = run(
        &mut s,
        "sketch.mirror",
        mirror(json!([circle["entity"]]), "x"),
    );
    assert_ne!(other["about"], axis, "{other}");
    assert_eq!(other["construction"], json!([other["about"]]), "{other}");
}

#[test]
fn a_mirror_about_a_line_of_the_profile_its_curves_end_on_is_refused() {
    let mut s = session();
    new_document(&mut s, 1.0);
    // A closed half: e8 runs back along the y axis from (0, 15) to (0, 0).
    run(
        &mut s,
        "sketch.polyline",
        json!({"sketch": "S", "closed": true, "points": [[0, 0], [20, 0], [20, 10], [0, 15]]}),
    );
    refused(
        &mut s,
        "sketch.mirror",
        json!({"sketch": "S", "entities": ["e5", "e6", "e7"], "about": "e8"}),
        "e8 is a line of the profile, and e5 ends on it at e1",
    );
    // Made a construction line, it is the mirror line of the whole.
    run(
        &mut s,
        "sketch.edit",
        json!({"sketch": "S", "entity": "e8", "construction": true}),
    );
    let mirrored = made(
        &mut s,
        "sketch.mirror",
        json!({"sketch": "S", "entities": ["e5", "e6", "e7"], "about": "e8"}),
        // The polyline's four points, less nothing: the ends are the
        // line's own.
        8,
        "about the closing line",
    );
    assert_eq!(mirrored["shared"], json!(["e1", "e4"]), "{mirrored}");
    extrude(&mut s, 1.0);
    close(&body(&mut s, "Body")["volume"], 500.0, "the whole");
    // A line of the profile that no mirrored curve ends on is taken: a
    // hole mirrored about an edge of another loop.
    let mut s = session();
    new_document(&mut s, 1.0);
    run(
        &mut s,
        "sketch.rect",
        json!({"sketch": "S", "from": [0, 0], "to": [40, 20]}),
    );
    let circle = run(
        &mut s,
        "sketch.circle",
        json!({"sketch": "S", "center": [10, 10], "radius": 2}),
    );
    // e6 is the right side of the rectangle: the image lies outside it.
    let mirrored = run(
        &mut s,
        "sketch.mirror",
        json!({"sketch": "S", "entities": [circle["entity"]], "about": "e6"}),
    );
    assert_eq!(mirrored["status"], "ok", "{mirrored}");
}

#[test]
fn a_mirrored_closed_spline_has_no_redundant_constraint() {
    for degree in [2, 3, 4, 5] {
        let control = json!([
            [10, 0],
            [20, 5],
            [22, 12],
            [15, 15],
            [8, 12],
            [5, 6],
            [6, 2]
        ]);
        let spline = json!({"sketch": "S", "control": control, "closed": true, "degree": degree});
        // Alone.
        let mut s = session();
        new_document(&mut s, 1.0);
        let made_alone = run(&mut s, "sketch.spline", spline.clone());
        assert_eq!(made_alone["status"], "ok", "{made_alone}");
        extrude(&mut s, 1.0);
        let one = body(&mut s, "Body")["volume"].as_f64().unwrap();
        // Mirrored about y: twice, each image point the reflection of its
        // original, nothing redundant and no freedom gained.
        let mut s = session();
        new_document(&mut s, 1.0);
        let drawn = run(&mut s, "sketch.spline", spline);
        let dof = drawn["dof"].as_u64().unwrap();
        let mirrored = made(
            &mut s,
            "sketch.mirror",
            json!({"sketch": "S", "entities": [drawn["entity"]], "about": "y"}),
            dof,
            &format!("a closed spline of degree {degree}"),
        );
        let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
        for pair in mirrored["points"].as_array().unwrap() {
            let (original, image) = (
                xy(&inspected, pair[0].as_str().unwrap()),
                xy(&inspected, pair[1].as_str().unwrap()),
            );
            at(image, (-original.0, original.1), 1.0, "an image point");
        }
        extrude(&mut s, 1.0);
        close(
            &body(&mut s, "Body")["volume"],
            2.0 * one,
            &format!("degree {degree}"),
        );
        // A control point moved: the image follows.
        let moved = mirrored["points"][1].clone();
        run(
            &mut s,
            "sketch.edit",
            json!({"sketch": "S", "entity": moved[0], "at": [24, 6]}),
        );
        let inspected = clean(&mut s, dof, "a control point moved");
        let (original, image) = (
            xy(&inspected, moved[0].as_str().unwrap()),
            xy(&inspected, moved[1].as_str().unwrap()),
        );
        at(
            image,
            (-original.0, original.1),
            1.0,
            "the moved point's image",
        );
    }
}

/// Sizes written as plain numbers follow `document.setUnit` as any plain
/// hold does: with `keep: "sizes"` the drawing is as large as it was, with
/// `keep: "numbers"` a plain number is of the new unit and a size written
/// with its unit stays that size; held corners and a free drawing alike.
#[test]
fn a_corners_plain_and_held_sizes_follow_a_change_of_unit() {
    // Held, every size written bare but one cut's distance, written "2 mm":
    // a cut by a distance and an angle, a rounded corner, a cut by two
    // distances.
    let held = |s: &mut Session| {
        new_document(s, 1.0);
        made(
            s,
            "sketch.rect",
            json!({"sketch": "S", "from": ["0", "0"], "to": ["40", "20"]}),
            0,
            "the rectangle",
        );
        made(
            s,
            "sketch.chamfer",
            json!({"sketch": "S", "corners": ["e3"], "distance": 2, "angle": "30 deg"}),
            0,
            "a cut by a distance and an angle",
        );
        made(
            s,
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e1"], "radius": "3"}),
            0,
            "a rounded corner",
        );
        made(
            s,
            "sketch.chamfer",
            json!({"sketch": "S", "corners": ["e2"], "distance": "2 mm", "second": 4}),
            0,
            "a cut by two distances",
        );
        extrude(s, 1.0);
    };
    // The volume with plain numbers of `unit` millimetres each.
    let volume = |unit: f64| {
        let angled = 2.0 * 2.0 * 30.0_f64.to_radians().ptan() / 2.0;
        let round = (1.0 - PI / 4.0) * 9.0;
        let two = (2.0 / unit) * 4.0 / 2.0;
        800.0 - angled - round - two
    };
    // (To the seven digits a converted number is written with.)
    let close = |actual: &Value, expected: f64, what: &str| {
        let found = actual
            .as_f64()
            .unwrap_or_else(|| panic!("{what}: {actual}"));
        assert!(
            (found - expected).abs() <= 1e-7 * expected,
            "{what}: {found}, expected {expected}"
        );
    };
    // Each way of keeping on a document of its own (keeping the sizes
    // writes the plain numbers with their unit, after which there is none
    // left to keep): there, and back.
    for (keep, there, back) in [
        (
            "sizes",
            ("in", volume(1.0) / 25.4_f64.ppowi(3)),
            ("mm", volume(1.0)),
        ),
        // Every plain number a centimetre, the cut written "2 mm" still
        // 2 mm; then every plain number a millimetre again.
        ("numbers", ("cm", volume(10.0)), ("mm", volume(1.0))),
    ] {
        let mut s = session();
        held(&mut s);
        close(&body(&mut s, "Body")["volume"], volume(1.0), "drawn in mm");
        for (units, expected) in [there, back] {
            run(
                &mut s,
                "document.setUnit",
                json!({"units": units, "keep": keep}),
            );
            let what = format!("held, {units}, the {keep} kept");
            clean(&mut s, 0, &what);
            close(&body(&mut s, "Body")["volume"], expected, &what);
        }
    }

    // A free drawing: nothing held, the sizes how it is drawn (the
    // rectangle's four degrees of freedom, a radius, two for a cut).
    let free = 800.0 - (1.0 - PI / 4.0) * 9.0 - 4.0;
    for (keep, there, back) in [
        ("sizes", ("in", free / 25.4_f64.ppowi(3)), ("mm", free)),
        ("numbers", ("cm", free), ("mm", free)),
    ] {
        let mut s = session();
        new_document(&mut s, 1.0);
        run(
            &mut s,
            "sketch.rect",
            json!({"sketch": "S", "from": [0, 0], "to": [40, 20]}),
        );
        run(
            &mut s,
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e1"], "radius": 3}),
        );
        run(
            &mut s,
            "sketch.chamfer",
            json!({"sketch": "S", "corners": ["e2"], "distance": 2, "second": 4}),
        );
        extrude(&mut s, 1.0);
        close(&body(&mut s, "Body")["volume"], free, "free, drawn");
        for (units, expected) in [there, back] {
            run(
                &mut s,
                "document.setUnit",
                json!({"units": units, "keep": keep}),
            );
            let what = format!("free, {units}, the {keep} kept");
            clean(&mut s, 7, &what);
            close(&body(&mut s, "Body")["volume"], expected, &what);
        }
    }
}

/// What a corner adds beside its arc is construction geometry, marked so
/// in `sketch.inspect`, and no part of the profile: the body of a rounded
/// and cut rectangle is the same, to the last bit, with the kept way of
/// its levelled lines and the sketch's x axis line taken away again.
#[test]
fn a_corners_ties_are_construction_and_leave_the_profile_as_it_is() {
    let mut s = session();
    new_document(&mut s, 1.0);
    made(
        &mut s,
        "sketch.rect",
        json!({"sketch": "S", "from": ["0 mm", "0 mm"], "to": ["40 mm", "20 mm"]}),
        0,
        "the rectangle",
    );
    let rounded = made(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e3"], "radius": "3 mm"}),
        0,
        "a corner rounded",
    );
    let cut = made(
        &mut s,
        "sketch.chamfer",
        json!({"sketch": "S", "corners": ["e4"], "distance": "2 mm", "second": "5 mm"}),
        0,
        "a corner cut",
    );
    let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
    // Every line the commands list under construction is one, and every
    // line they made that is not the cut itself is listed there.
    let listed: Vec<Value> = [&rounded, &cut]
        .iter()
        .flat_map(|made| made["construction"].as_array().unwrap().clone())
        .collect();
    for id in &listed {
        let line = entity(&inspected, id.as_str().unwrap());
        assert_eq!(line["type"], "line", "{line}");
        assert_eq!(line["construction"], true, "{line}");
    }
    let lines_of_the_profile: Vec<&Value> = inspected["entities"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|e| e["type"] == "line" && e["construction"] != true)
        .map(|e| &e["id"])
        .collect();
    // The rectangle's four sides and the cut.
    assert_eq!(
        lines_of_the_profile,
        [
            &json!("e5"),
            &json!("e6"),
            &json!("e7"),
            &json!("e8"),
            &cut["lines"][0]
        ],
        "{inspected}"
    );
    extrude(&mut s, 2.0);
    let with = body(&mut s, "Body");
    close(
        &with["volume"],
        2.0 * (800.0 - (1.0 - PI / 4.0) * 9.0 - 5.0),
        "rounded and cut",
    );
    // The kept ways (listed redundant) and the axis line taken away: the
    // same sketch but for them, and the same body.
    let kept = kept_ways(&inspected);
    assert_eq!(kept.len(), 2, "{inspected}");
    for constraint in &kept {
        run(
            &mut s,
            "sketch.delete",
            json!({"sketch": "S", "constraint": constraint}),
        );
    }
    let axis = rounded["construction"].as_array().unwrap().last().unwrap();
    run(
        &mut s,
        "sketch.delete",
        json!({"sketch": "S", "entity": axis}),
    );
    let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
    assert_eq!(inspected["status"], "ok", "{inspected}");
    assert_eq!(inspected["dof"], 0, "{inspected}");
    assert!(inspected.get("redundant").is_none(), "{inspected}");
    let without = body(&mut s, "Body");
    assert_eq!(names_of(&with), names_of(&without));
    assert_eq!(without["valid"], true, "{without}");
    for key in ["volume", "area"] {
        let (a, b) = (with[key].as_f64().unwrap(), without[key].as_f64().unwrap());
        // The same number: the kept ways hold nothing the sketch did not
        // hold already, so taking them away moves no point.
        println!(
            "TIES {key}: {a} with the kept ways, {b} without ({})",
            if a.to_bits() == b.to_bits() {
                "the same bits"
            } else {
                "not the same bits"
            }
        );
        assert!((a - b).abs() <= 1e-12 * a.abs(), "{key}: {a} and {b}");
    }
}

/// What a failed sketch says of its dimensions (the review of 2026-12-09,
/// R1-3): the constraint blamed is often a tie of a corner, made after
/// the hold that changed, so the words end with every dimension whose
/// value is no longer what the sketch was last solved with, each
/// expression once, three at most and how many more.
#[test]
fn a_failed_sketch_says_which_dimensions_changed_since_it_last_solved() {
    let error = |s: &mut Session| -> String {
        let inspected = run(s, "sketch.inspect", json!({"sketch": "S"}));
        assert_eq!(inspected["status"], "failed", "{inspected}");
        str_of(&inspected["error"])
    };
    let mut s = session();
    new_document(&mut s, 1.0);
    for (name, value) in [
        ("w", 40.0),
        ("h", 20.0),
        ("d", 3.0),
        ("x0", 0.0),
        ("y0", 0.0),
    ] {
        run(
            &mut s,
            "variable.set",
            json!({"name": name, "expr": mm(value)}),
        );
    }
    made(
        &mut s,
        "sketch.rect",
        json!({"sketch": "S", "from": ["x0", "y0"], "to": ["w", "h"]}),
        0,
        "the rectangle",
    );
    made(
        &mut s,
        "sketch.chamfer",
        json!({"sketch": "S", "corners": ["e1", "e2", "e3", "e4"], "distance": "d"}),
        0,
        "four corners cut",
    );
    // The width below what the cuts leave: ties and a cut's distance are
    // blamed. What changed is said first, the width, with its value now
    // and the one the sketch is drawn at; then the blamed distance, which
    // is as it was (the review's round two: what changed comes first);
    // the ties themselves (written `0 deg`, `90 deg`) are not described.
    run(&mut s, "variable.set", json!({"name": "w", "expr": "2 mm"}));
    let words = error(&mut s);
    assert!(
        words.ends_with(
            ". Changed since the sketch last solved: c3 holds the x of e2 at `w`, now 2 mm (drawn at 40 mm). As before: c29 holds the distance from e3 to e26 at `d`, now 3 mm"
        ),
        "{words}"
    );
    assert!(!words.contains("deg`"), "{words}");
    // Four values at once: three named in the order of the constraints,
    // and how many more.
    for (name, value) in [("x0", 50.0), ("y0", 50.0), ("h", -20.0)] {
        run(
            &mut s,
            "variable.set",
            json!({"name": name, "expr": mm(value)}),
        );
    }
    let words = error(&mut s);
    assert!(
        words.contains(
            ". Changed since the sketch last solved: c1 holds the x of e1 at `x0`, now 50 mm (drawn at 0 mm); c2 holds the y of e1 at `y0`, now 50 mm (drawn at 0 mm); c3 holds the x of e2 at `w`, now 2 mm (drawn at 40 mm); and 1 more"
        ),
        "{words}"
    );
    // Nothing a failure names comes before what changed, but a guard's
    // own words.
    let before = words.split(". Changed since").next().unwrap();
    assert!(!before.contains(" holds "), "{words}");
    // Back: the sketch as drawn.
    for (name, value) in [("x0", 0.0), ("y0", 0.0), ("h", 20.0), ("w", 40.0)] {
        run(
            &mut s,
            "variable.set",
            json!({"name": name, "expr": mm(value)}),
        );
    }
    clean(&mut s, 0, "back");
    // The cuts' own distance at 0: one expression holds all eight, and is
    // said once.
    run(&mut s, "variable.set", json!({"name": "d", "expr": "0 mm"}));
    let words = error(&mut s);
    assert_eq!(words.matches("at `d`, now 0 mm").count(), 1, "{words}");
    assert!(!words.contains("more"), "{words}");
}
