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

/// The sketch `S` solves with every constraint satisfied (none redundant,
/// none conflicting) and `dof` degrees of freedom left.
#[track_caller]
fn clean(s: &mut Session, dof: u64, what: &str) -> Value {
    let inspected = run(s, "sketch.inspect", json!({"sketch": "S"}));
    assert_eq!(inspected["status"], "ok", "{what}: {inspected}");
    assert_eq!(inspected["dof"], dof, "{what}: {inspected}");
    assert!(
        inspected.get("redundant").is_none() && inspected.get("conflicting").is_none(),
        "{what}: {inspected}"
    );
    for constraint in inspected["constraints"].as_array().unwrap() {
        assert_eq!(constraint["state"], "satisfied", "{what}: {constraint}");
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
    assert!(made.get("redundant").is_none(), "{what}: {made}");
    clean(s, dof, what);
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
        // Per corner its ends, its centre and the arc, in the order given;
        // the first line ends at the corner, the second starts there.
        assert_eq!(rounded["arcs"], ids(&["e12", "e16", "e20", "e24"]));
        assert_eq!(rounded["centers"], ids(&["e11", "e15", "e19", "e23"]));
        assert_eq!(
            rounded["points"],
            json!([
                ["e9", "e10"],
                ["e13", "e14"],
                ["e17", "e18"],
                ["e21", "e22"]
            ])
        );
        assert_eq!(
            rounded["sides"],
            json!([["e8", "e5"], ["e6", "e7"], ["e5", "e6"], ["e7", "e8"]])
        );
        assert_eq!(rounded["corners"], ids(&["e1", "e2", "e3", "e4"]));
        // Per corner two tangents and the corner point on both lines, then
        // the arcs equal; nothing rewired, nothing removed.
        assert_eq!(rounded["constraints"], constraints(5, 23), "{rounded}");
        assert!(rounded.get("rewired").is_none(), "{rounded}");
        assert!(rounded.get("construction").is_none(), "{rounded}");
        // The lines keep their ids, cut back to the arcs; the corners stay
        // where they were.
        let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
        let bottom = entity(&inspected, "e5");
        assert_eq!(
            (&bottom["start"], &bottom["end"]),
            (&json!("e10"), &json!("e17"))
        );
        at(xy(&inspected, "e3"), (w, 0.0), k, "the corner e3");
        at(xy(&inspected, "e17"), (w - r, 0.0), k, "the arc's start");
        at(xy(&inspected, "e19"), (w - r, r), k, "the arc's centre");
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
        // corner four, the three arcs equal and the radius.
        assert_eq!(rounded["constraints"], constraints(9, 28), "{rounded}");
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
    assert_eq!(rounded["construction"], ids(&["e14"]));
    assert_eq!(rounded["arcs"], ids(&["e13"]));
    // Two tangents, the corner on both lines, the radius.
    assert_eq!(rounded["constraints"], constraints(9, 13), "{rounded}");
    let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
    assert_eq!(inspected["constraints"].as_array().unwrap().len(), 13);
    let on: Vec<&Value> = inspected["constraints"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|c| c["type"] == "pointOn")
        .collect();
    assert_eq!(on.len(), 2, "{inspected}");
    for c in &on {
        assert_eq!(c["entities"][0], "e3", "{c}");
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
        assert_eq!(rounded["construction"].as_array().unwrap().len(), 5);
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
            assert_eq!(cut["lines"], ids(&["e11", "e14", "e17", "e20"]), "{cut}");
            assert_eq!(cut["constraints"], constraints(5, 12), "{cut}");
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
        // a hold on the axis line would be redundant, and is taken out.
        let mirrored = made(
            &mut s,
            "sketch.mirror",
            json!({"sketch": "S", "entities": ["e4", "e5", "e8", "e10"], "about": "x"}),
            0,
            &what,
        );
        let listed = mirrored["constraints"].as_array().unwrap().len();
        let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
        assert!(
            inspected["constraints"]
                .as_array()
                .unwrap()
                .iter()
                .all(|c| c["type"] != "pointOn"),
            "{what}: {inspected}"
        );
        // The axis line's four holds and the four image points' symmetry.
        assert_eq!(listed, 8, "{what}: {mirrored}");
        assert_eq!(mirrored["construction"].as_array().unwrap().len(), 1);
        extrude(&mut s, k);
        let area = |wide: f64| {
            2.0 * (wide * 15.0 * k + (wide - 5.0 * k) * 5.0 * k + PI * 25.0 * k * k / 4.0)
        };
        close(&body(&mut s, "Body")["volume"], area(15.0 * k) * k, &what);
        set(&mut s, "wide", mm(18.0 * k));
        clean(&mut s, 0, &what);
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
