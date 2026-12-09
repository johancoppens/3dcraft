//! `sketch.slot`, `sketch.polygon` and the forms of `sketch.rect` by its
//! centre, turned and rounded (2026-12-08). Each shape in each form at
//! three scales, in plain numbers (a free drawing, whose degrees of
//! freedom are counted by hand) and with expressions (held: none left),
//! extruded and held to the closed form of its area and perimeter; a
//! change of a variable moves it and it stays that shape (the closed form
//! holds again, no constraint redundant or conflicting). Then bad input,
//! refused with a reason and nothing changed; the cases of the findings of
//! a model driving 3DCraft 0.3.1 through its commands (sketch.path's
//! nested segments, an arc off its circle written with expressions, a
//! pattern of a circle's centre alone, the slot whose arcs bent inward);
//! and every example quoted in the sketch commands' summaries, run.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;

use common::checked::{body, error, run, session, session_in};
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

fn deg(v: f64) -> String {
    format!("{v} deg")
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

/// A shape command that must draw: its answer, with the sketch solved.
#[track_caller]
fn drawn(s: &mut Session, id: &str, params: Value, dof: u64, what: &str) -> Value {
    let made = run(s, id, params);
    assert_eq!(made["status"], "ok", "{what}: {made}");
    assert_eq!(made["dof"], dof, "{what}: {made}");
    assert!(made.get("warnings").is_none(), "{what}: {made}");
    assert!(made.get("conflicting").is_none(), "{what}: {made}");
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
/// and perimeter: its volume and its area by their closed forms.
#[track_caller]
fn assert_prism(s: &mut Session, area: f64, perimeter: f64, depth: f64, what: &str) {
    let solid = body(s, "Body");
    assert_eq!(solid["valid"], true, "{what}: {solid}");
    close(&solid["volume"], area * depth, &format!("{what}: volume"));
    close(
        &solid["area"],
        2.0 * area + perimeter * depth,
        &format!("{what}: area"),
    );
}

/// Where a point of the sketch `S` solved.
fn xy(inspected: &Value, id: &Value) -> (f64, f64) {
    let id = id.as_str().unwrap_or_else(|| panic!("not an id: {id}"));
    let point = inspected["entities"]
        .as_array()
        .unwrap()
        .iter()
        .find(|e| e["id"] == id)
        .unwrap_or_else(|| panic!("no entity {id}"));
    (point["x"].as_f64().unwrap(), point["y"].as_f64().unwrap())
}

/// Two places within a billionth of the scale `k` of each other.
#[track_caller]
fn at(actual: (f64, f64), expected: (f64, f64), k: f64, what: &str) {
    assert!(
        (actual.0 - expected.0).abs() <= 1e-9 * k && (actual.1 - expected.1).abs() <= 1e-9 * k,
        "{what}: at {actual:?}, expected {expected:?}"
    );
}

fn turned(center: (f64, f64), angle_deg: f64, x: f64, y: f64) -> (f64, f64) {
    let (sin, cos) = angle_deg.to_radians().psin_cos();
    (center.0 + x * cos - y * sin, center.1 + x * sin + y * cos)
}

// ------------------------------------------------------------------ slot

/// A slot `l` between the centres of its ends and `w` wide: a rectangle
/// l by w and a circle of diameter w.
fn slot_area(l: f64, w: f64) -> f64 {
    l * w + PI * w * w / 4.0
}

fn slot_perimeter(l: f64, w: f64) -> f64 {
    2.0 * l + PI * w
}

#[test]
fn a_slot_in_each_form_has_the_area_of_a_slot() {
    for k in SCALES {
        let (cx, cy, l, w, depth) = (45.0 * k, 10.0 * k, 10.0 * k, 6.0 * k, 5.0 * k);
        let what = |form: &str| format!("{form} at {k}");

        // By the centres of its ends, in plain numbers: a free drawing
        // that stays a slot. Its own measures are free: two centres and
        // the width, 5 degrees of freedom.
        let mut s = session();
        new_document(&mut s, k);
        let made = drawn(
            &mut s,
            "sketch.slot",
            json!({"sketch": "S", "centers": [[cx - l / 2.0, cy], [cx + l / 2.0, cy]], "width": w}),
            5,
            &what("ends, plain"),
        );
        // The sides lie on either side of the way from the first centre
        // to the second, lines[0] on its right.
        let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
        at(
            xy(&inspected, &made["points"][0]),
            (cx - l / 2.0, cy - w / 2.0),
            k,
            "points[0]",
        );
        at(
            xy(&inspected, &made["points"][2]),
            (cx + l / 2.0, cy + w / 2.0),
            k,
            "points[2]",
        );
        extrude(&mut s, depth);
        assert_prism(
            &mut s,
            slot_area(l, w),
            slot_perimeter(l, w),
            depth,
            &what("ends, plain"),
        );

        // By its middle, level: the middle, the length and the width
        // free, 4; turned by a plain angle, the angle free too, 5.
        let mut s = session();
        new_document(&mut s, k);
        drawn(
            &mut s,
            "sketch.slot",
            json!({"sketch": "S", "center": [cx, cy], "length": l, "width": w}),
            4,
            &what("middle, plain"),
        );
        extrude(&mut s, depth);
        assert_prism(
            &mut s,
            slot_area(l, w),
            slot_perimeter(l, w),
            depth,
            &what("middle, plain"),
        );
        let mut s = session();
        new_document(&mut s, k);
        let made = drawn(
            &mut s,
            "sketch.slot",
            json!({"sketch": "S", "center": [cx, cy], "length": l, "angle": 30, "width": w}),
            5,
            &what("middle, turned, plain"),
        );
        let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
        at(
            xy(&inspected, &made["centers"][1]),
            turned((cx, cy), 30.0, l / 2.0, 0.0),
            k,
            "the second centre",
        );
        extrude(&mut s, depth);
        assert_prism(
            &mut s,
            slot_area(l, w),
            slot_perimeter(l, w),
            depth,
            &what("middle, turned, plain"),
        );
    }
}

#[test]
fn a_slot_written_with_expressions_is_held_and_follows_its_variables() {
    for k in SCALES {
        let (cx, cy, l, w, depth) = (45.0 * k, 10.0 * k, 10.0 * k, 6.0 * k, 5.0 * k);
        let what = |form: &str| format!("{form} at {k}");

        // By the centres of its ends.
        let mut s = session();
        new_document(&mut s, k);
        for (name, value) in [("cx", cx), ("cy", cy), ("len", l), ("w", w)] {
            set(&mut s, name, mm(value));
        }
        let made = drawn(
            &mut s,
            "sketch.slot",
            json!({"sketch": "S", "centers": [["cx - len / 2", "cy"], ["cx + len / 2", "cy"]], "width": "w"}),
            0,
            &what("ends, held"),
        );
        extrude(&mut s, depth);
        assert_prism(
            &mut s,
            slot_area(l, w),
            slot_perimeter(l, w),
            depth,
            &what("ends, held"),
        );
        set(&mut s, "w", mm(1.5 * w));
        clean(&mut s, 0, &what("ends, wider"));
        assert_prism(
            &mut s,
            slot_area(l, 1.5 * w),
            slot_perimeter(l, 1.5 * w),
            depth,
            &what("ends, wider"),
        );
        set(&mut s, "len", mm(2.0 * l));
        let inspected = clean(&mut s, 0, &what("ends, longer"));
        at(
            xy(&inspected, &made["centers"][1]),
            (cx + l, cy),
            k,
            "the second centre",
        );
        assert_prism(
            &mut s,
            slot_area(2.0 * l, 1.5 * w),
            slot_perimeter(2.0 * l, 1.5 * w),
            depth,
            &what("ends, longer"),
        );

        // By its middle, turned.
        let mut s = session();
        new_document(&mut s, k);
        for (name, value) in [("cx", cx), ("cy", cy), ("len", l), ("w", w)] {
            set(&mut s, name, mm(value));
        }
        set(&mut s, "ang", deg(30.0));
        let made = drawn(
            &mut s,
            "sketch.slot",
            json!({"sketch": "S", "center": ["cx", "cy"], "length": "len", "angle": "ang", "width": "w"}),
            0,
            &what("middle, held"),
        );
        extrude(&mut s, depth);
        assert_prism(
            &mut s,
            slot_area(l, w),
            slot_perimeter(l, w),
            depth,
            &what("middle, held"),
        );
        set(&mut s, "ang", deg(75.0));
        let inspected = clean(&mut s, 0, &what("middle, turned further"));
        at(
            xy(&inspected, &made["centers"][1]),
            turned((cx, cy), 75.0, l / 2.0, 0.0),
            k,
            "the second centre turned",
        );
        at(xy(&inspected, &made["center"]), (cx, cy), k, "the middle");
        assert_prism(
            &mut s,
            slot_area(l, w),
            slot_perimeter(l, w),
            depth,
            &what("middle, turned further"),
        );
        set(&mut s, "len", mm(1.5 * l));
        set(&mut s, "w", mm(0.5 * w));
        clean(&mut s, 0, &what("middle, resized"));
        assert_prism(
            &mut s,
            slot_area(1.5 * l, 0.5 * w),
            slot_perimeter(1.5 * l, 0.5 * w),
            depth,
            &what("middle, resized"),
        );

        // One expression holds the whole slot: the plain numbers beside it
        // are held at themselves.
        let mut s = session();
        new_document(&mut s, k);
        set(&mut s, "len", mm(l));
        drawn(
            &mut s,
            "sketch.slot",
            json!({"sketch": "S", "centers": [[0, 0], ["len", 0]], "width": w}),
            0,
            &what("one expression"),
        );
        extrude(&mut s, depth);
        set(&mut s, "len", mm(3.0 * l));
        clean(&mut s, 0, &what("one expression, longer"));
        assert_prism(
            &mut s,
            slot_area(3.0 * l, w),
            slot_perimeter(3.0 * l, w),
            depth,
            &what("one expression, longer"),
        );
    }
}

// --------------------------------------------------------------- polygon

/// A regular polygon of `n` sides whose corners are `r` from its centre.
fn polygon_area(n: u32, r: f64) -> f64 {
    let n = f64::from(n);
    n / 2.0 * r * r * (2.0 * PI / n).psin()
}

fn polygon_perimeter(n: u32, r: f64) -> f64 {
    let n = f64::from(n);
    2.0 * n * r * (PI / n).psin()
}

/// The radius through the corners of a polygon `across` across the flats.
fn corner_radius(n: u32, across: f64) -> f64 {
    across / 2.0 / (PI / f64::from(n)).pcos()
}

#[test]
fn a_regular_polygon_has_its_area_by_either_size_and_any_angle() {
    for k in SCALES {
        let (cx, cy, r, depth) = (3.0 * k, -2.0 * k, 10.0 * k, 4.0 * k);
        for n in [3_u32, 4, 6, 7] {
            let what = |form: &str| format!("{n} sides, {form} at {k}");

            // By the radius through its corners, level: a corner on +x.
            // The centre and the size free, 3 degrees of freedom.
            let mut s = session();
            new_document(&mut s, k);
            let made = drawn(
                &mut s,
                "sketch.polygon",
                json!({"sketch": "S", "center": [cx, cy], "sides": n, "radius": r}),
                3,
                &what("radius"),
            );
            assert_eq!(made["points"].as_array().unwrap().len(), n as usize);
            assert_eq!(made["lines"].as_array().unwrap().len(), n as usize);
            let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
            at(
                xy(&inspected, &made["points"][0]),
                (cx + r, cy),
                k,
                "the first corner",
            );
            at(
                xy(&inspected, &made["points"][1]),
                turned((cx, cy), 360.0 / f64::from(n), r, 0.0),
                k,
                "the second corner",
            );
            extrude(&mut s, depth);
            assert_prism(
                &mut s,
                polygon_area(n, r),
                polygon_perimeter(n, r),
                depth,
                &what("radius"),
            );

            // Across the flats, turned: the angle free too, 4.
            let across = 2.0 * r * (PI / f64::from(n)).pcos();
            let mut s = session();
            new_document(&mut s, k);
            let made = drawn(
                &mut s,
                "sketch.polygon",
                json!({"sketch": "S", "center": [cx, cy], "sides": n, "acrossFlats": across, "angle": 20}),
                4,
                &what("across the flats, turned"),
            );
            let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
            at(
                xy(&inspected, &made["points"][0]),
                turned((cx, cy), 20.0, r, 0.0),
                k,
                "the first corner, turned",
            );
            extrude(&mut s, depth);
            assert_prism(
                &mut s,
                polygon_area(n, r),
                polygon_perimeter(n, r),
                depth,
                &what("across the flats, turned"),
            );
        }
    }
}

#[test]
fn a_polygon_written_with_expressions_is_held_and_follows_its_variables() {
    for k in SCALES {
        let (cx, cy, depth) = (3.0 * k, -2.0 * k, 4.0 * k);
        for n in [3_u32, 6] {
            let what = |form: &str| format!("{n} sides, {form} at {k}");
            let across = 13.0 * k;

            // Across the flats, turned, all by variables.
            let mut s = session();
            new_document(&mut s, k);
            set(&mut s, "px", mm(cx));
            set(&mut s, "py", mm(cy));
            set(&mut s, "af", mm(across));
            set(&mut s, "rot", deg(15.0));
            let made = drawn(
                &mut s,
                "sketch.polygon",
                json!({"sketch": "S", "center": ["px", "py"], "sides": n, "acrossFlats": "af", "angle": "rot"}),
                0,
                &what("held"),
            );
            extrude(&mut s, depth);
            let r = corner_radius(n, across);
            assert_prism(
                &mut s,
                polygon_area(n, r),
                polygon_perimeter(n, r),
                depth,
                &what("held"),
            );
            set(&mut s, "af", mm(1.25 * across));
            set(&mut s, "rot", deg(50.0));
            let inspected = clean(&mut s, 0, &what("held, changed"));
            let r = corner_radius(n, 1.25 * across);
            at(
                xy(&inspected, &made["points"][0]),
                turned((cx, cy), 50.0, r, 0.0),
                k,
                "the first corner",
            );
            assert_prism(
                &mut s,
                polygon_area(n, r),
                polygon_perimeter(n, r),
                depth,
                &what("held, changed"),
            );

            // By the radius, level.
            let mut s = session();
            new_document(&mut s, k);
            set(&mut s, "pr", mm(9.0 * k));
            drawn(
                &mut s,
                "sketch.polygon",
                json!({"sketch": "S", "center": [cx, cy], "sides": n, "radius": "pr"}),
                0,
                &what("radius held"),
            );
            extrude(&mut s, depth);
            set(&mut s, "pr", mm(4.0 * k));
            clean(&mut s, 0, &what("radius held, smaller"));
            assert_prism(
                &mut s,
                polygon_area(n, 4.0 * k),
                polygon_perimeter(n, 4.0 * k),
                depth,
                &what("radius held, smaller"),
            );
        }
    }
}

// ------------------------------------------------------------- rectangle

fn rounded_area(w: f64, h: f64, r: f64) -> f64 {
    w * h - (4.0 - PI) * r * r
}

fn rounded_perimeter(w: f64, h: f64, r: f64) -> f64 {
    2.0 * (w + h) - 8.0 * r + 2.0 * PI * r
}

#[test]
fn a_rectangle_by_its_centre_turned_or_rounded_has_its_area() {
    for k in SCALES {
        let (cx, cy, w, h, r, depth) = (5.0 * k, -3.0 * k, 40.0 * k, 20.0 * k, 3.0 * k, 2.0 * k);
        let what = |form: &str| format!("{form} at {k}");
        // (params, its degrees of freedom when drawn in plain numbers,
        // area, perimeter, where points[0] is)
        let cases = [
            (
                json!({"center": [cx, cy], "size": [w, h]}),
                4,
                w * h,
                2.0 * (w + h),
                (cx - w / 2.0, cy - h / 2.0),
                "centre",
            ),
            (
                json!({"center": [cx, cy], "size": [w, h], "angle": 30}),
                5,
                w * h,
                2.0 * (w + h),
                turned((cx, cy), 30.0, -w / 2.0, -h / 2.0),
                "centre, turned",
            ),
            (
                json!({"center": [cx, cy], "size": [w, h], "radius": r}),
                5,
                rounded_area(w, h, r),
                rounded_perimeter(w, h, r),
                (cx - w / 2.0 + r, cy - h / 2.0),
                "centre, rounded",
            ),
            (
                json!({"center": [cx, cy], "size": [w, h], "angle": 30, "radius": r}),
                6,
                rounded_area(w, h, r),
                rounded_perimeter(w, h, r),
                turned((cx, cy), 30.0, -w / 2.0 + r, -h / 2.0),
                "centre, turned, rounded",
            ),
            (
                json!({"from": [cx - w / 2.0, cy - h / 2.0], "to": [cx + w / 2.0, cy + h / 2.0], "radius": r}),
                5,
                rounded_area(w, h, r),
                rounded_perimeter(w, h, r),
                (cx - w / 2.0 + r, cy - h / 2.0),
                "corners, rounded",
            ),
            (
                json!({"from": [cx + w / 2.0, cy + h / 2.0], "to": [cx - w / 2.0, cy - h / 2.0], "radius": r}),
                5,
                rounded_area(w, h, r),
                rounded_perimeter(w, h, r),
                (cx - w / 2.0 + r, cy - h / 2.0),
                "corners the other way round, rounded",
            ),
        ];
        for (mut params, dof, area, perimeter, first, form) in cases {
            params["sketch"] = json!("S");
            let mut s = session();
            new_document(&mut s, k);
            let made = drawn(&mut s, "sketch.rect", params, dof, &what(form));
            let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
            at(xy(&inspected, &made["points"][0]), first, k, form);
            extrude(&mut s, depth);
            assert_prism(&mut s, area, perimeter, depth, &what(form));
        }
    }
}

#[test]
fn a_rectangle_written_with_expressions_is_held_and_follows_its_variables() {
    for k in SCALES {
        let (cx, cy, w, h, r, depth) = (5.0 * k, -3.0 * k, 40.0 * k, 20.0 * k, 3.0 * k, 2.0 * k);
        let what = |form: &str| format!("{form} at {k}");
        let variables = |s: &mut Session| {
            for (name, value) in [("rx", cx), ("ry", cy), ("rw", w), ("rh", h), ("rr", r)] {
                set(s, name, mm(value));
            }
            set(s, "ra", deg(30.0));
        };

        // By its centre, turned and rounded.
        let mut s = session();
        new_document(&mut s, k);
        variables(&mut s);
        let made = drawn(
            &mut s,
            "sketch.rect",
            json!({"sketch": "S", "center": ["rx", "ry"], "size": ["rw", "rh"], "angle": "ra", "radius": "rr"}),
            0,
            &what("turned, rounded"),
        );
        extrude(&mut s, depth);
        assert_prism(
            &mut s,
            rounded_area(w, h, r),
            rounded_perimeter(w, h, r),
            depth,
            &what("turned, rounded"),
        );
        set(&mut s, "rr", mm(2.0 * r));
        set(&mut s, "ra", deg(75.0));
        let inspected = clean(&mut s, 0, &what("turned further, rounder"));
        at(
            xy(&inspected, &made["points"][0]),
            turned((cx, cy), 75.0, -w / 2.0 + 2.0 * r, -h / 2.0),
            k,
            "points[0]",
        );
        assert_prism(
            &mut s,
            rounded_area(w, h, 2.0 * r),
            rounded_perimeter(w, h, 2.0 * r),
            depth,
            &what("turned further, rounder"),
        );
        set(&mut s, "rw", mm(1.5 * w));
        clean(&mut s, 0, &what("turned, wider"));
        assert_prism(
            &mut s,
            rounded_area(1.5 * w, h, 2.0 * r),
            rounded_perimeter(1.5 * w, h, 2.0 * r),
            depth,
            &what("turned, wider"),
        );

        // By its centre, sharp and level.
        let mut s = session();
        new_document(&mut s, k);
        variables(&mut s);
        drawn(
            &mut s,
            "sketch.rect",
            json!({"sketch": "S", "center": ["rx", "ry"], "size": ["rw", "rh"]}),
            0,
            &what("sharp"),
        );
        extrude(&mut s, depth);
        set(&mut s, "rh", mm(0.5 * h));
        clean(&mut s, 0, &what("sharp, lower"));
        assert_prism(
            &mut s,
            w * 0.5 * h,
            2.0 * (w + 0.5 * h),
            depth,
            &what("sharp, lower"),
        );

        // By its corners, rounded.
        let mut s = session();
        new_document(&mut s, k);
        variables(&mut s);
        drawn(
            &mut s,
            "sketch.rect",
            json!({"sketch": "S", "from": ["rx - rw / 2", "ry - rh / 2"], "to": ["rx + rw / 2", "ry + rh / 2"], "radius": "rr"}),
            0,
            &what("corners, rounded"),
        );
        extrude(&mut s, depth);
        set(&mut s, "rw", mm(0.75 * w));
        clean(&mut s, 0, &what("corners, narrower"));
        assert_prism(
            &mut s,
            rounded_area(0.75 * w, h, r),
            rounded_perimeter(0.75 * w, h, r),
            depth,
            &what("corners, narrower"),
        );

        // A plain size beside an expression is held at itself.
        let mut s = session();
        new_document(&mut s, k);
        set(&mut s, "rw", mm(w));
        drawn(
            &mut s,
            "sketch.rect",
            json!({"sketch": "S", "center": [0, 0], "size": ["rw", h], "radius": r}),
            0,
            &what("one expression"),
        );
        extrude(&mut s, depth);
        set(&mut s, "rw", mm(2.0 * w));
        clean(&mut s, 0, &what("one expression, wider"));
        assert_prism(
            &mut s,
            rounded_area(2.0 * w, h, r),
            rounded_perimeter(2.0 * w, h, r),
            depth,
            &what("one expression, wider"),
        );
    }
}

/// A rectangle of two corners alone answers as it always did, in plain
/// numbers and with expressions: what saved scripts and earlier tests
/// read. A regression pin (no oracle): the ids are the order of making.
#[test]
fn a_rectangle_of_two_corners_answers_as_before() {
    let mut s = session();
    run(&mut s, "file.new", json!({"units": "mm"}));
    run(&mut s, "sketch.create", json!({"name": "P"}));
    let rect = run(
        &mut s,
        "sketch.rect",
        json!({"sketch": "P", "from": [0, 0], "to": [40, 30]}),
    );
    assert_eq!(
        rect,
        json!({"id": "F1", "name": "P", "status": "ok", "dof": 4,
               "points": ["e1", "e3", "e2", "e4"], "lines": ["e5", "e6", "e7", "e8"],
               "constraints": ["c1", "c2", "c3", "c4"]})
    );
    let mut s = session();
    run(&mut s, "file.new", json!({"units": "mm"}));
    set(&mut s, "w", mm(40.0));
    set(&mut s, "h", mm(30.0));
    run(&mut s, "sketch.create", json!({"name": "P"}));
    let rect = run(
        &mut s,
        "sketch.rect",
        json!({"sketch": "P", "from": ["-w / 2", 0], "to": ["w / 2", "h"], "radius": null}),
    );
    assert_eq!(
        rect,
        json!({"id": "F1", "name": "P", "status": "ok", "dof": 0,
               "points": ["e1", "e3", "e2", "e4"], "lines": ["e5", "e6", "e7", "e8"],
               "constraints": ["c5", "c6", "c7", "c8"]})
    );
}

/// What each shape answers, in a sketch of its own: the ids in the order
/// the summaries document. A regression pin (no oracle) of that order.
#[test]
fn the_shapes_answer_their_ids_in_the_documented_order() {
    let cases = [
        (
            "sketch.slot",
            json!({"sketch": "S", "centers": [[0, 0], [10, 0]], "width": 4}),
            json!({"id": "F1", "name": "S", "status": "ok", "dof": 5,
                   "points": ["e3", "e4", "e5", "e6"], "centers": ["e1", "e2"],
                   "lines": ["e7", "e8"], "arcs": ["e9", "e10"], "construction": ["e11", "e12", "e13"],
                   "constraints": ["c1", "c2", "c3", "c4", "c5"]}),
        ),
        (
            "sketch.slot",
            json!({"sketch": "S", "center": ["0 mm", "0 mm"], "length": 10, "angle": 15, "width": 4}),
            json!({"id": "F1", "name": "S", "status": "ok", "dof": 0,
                   "center": "e1", "centers": ["e2", "e3"], "points": ["e4", "e5", "e6", "e7"],
                   "lines": ["e8", "e9"], "arcs": ["e10", "e11"], "construction": ["e12", "e14", "e15", "e16"],
                   "constraints": ["c1", "c2", "c3", "c4", "c5", "c6", "c7", "c8", "c9", "c10",
                                   "c11", "c12", "c13"]}),
        ),
        (
            "sketch.polygon",
            json!({"sketch": "S", "center": [0, 0], "sides": 6, "radius": 5}),
            json!({"id": "F1", "name": "S", "status": "ok", "dof": 3,
                   "center": "e1", "points": ["e3", "e4", "e5", "e6", "e7", "e8"],
                   "lines": ["e9", "e10", "e11", "e12", "e13", "e14"], "construction": ["e2", "e15"],
                   "constraints": ["c1", "c2", "c3", "c4", "c5", "c6", "c7", "c8", "c9", "c10",
                                   "c11", "c12"]}),
        ),
        (
            "sketch.rect",
            json!({"sketch": "S", "center": [0, 0], "size": [10, 6]}),
            json!({"id": "F1", "name": "S", "status": "ok", "dof": 4,
                   "center": "e1", "points": ["e2", "e3", "e4", "e5"],
                   "lines": ["e6", "e7", "e8", "e9"], "construction": ["e10"],
                   "constraints": ["c1", "c2", "c3", "c4", "c5"]}),
        ),
        (
            "sketch.rect",
            json!({"sketch": "S", "center": [0, 0], "size": [10, 6], "radius": 1}),
            json!({"id": "F1", "name": "S", "status": "ok", "dof": 5,
                   "center": "e1", "points": ["e2", "e3", "e4", "e5", "e6", "e7", "e8", "e9"],
                   "centers": ["e10", "e11", "e12", "e13"], "lines": ["e14", "e15", "e16", "e17"],
                   "arcs": ["e18", "e19", "e20", "e21"], "construction": ["e22", "e23", "e24", "e25", "e26"],
                   "constraints": ["c1", "c2", "c3", "c4", "c5", "c6", "c7", "c8", "c9", "c10",
                                   "c11", "c12", "c13", "c14", "c15", "c16"]}),
        ),
    ];
    for (id, params, expected) in cases {
        let mut s = session();
        run(&mut s, "file.new", json!({"units": "mm"}));
        run(&mut s, "sketch.create", json!({"name": "S"}));
        let made = run(&mut s, id, params.clone());
        assert_eq!(made, expected, "{id} {params}");
    }
}

// ------------------------------------------------------- one undo, a file

#[test]
fn one_undo_takes_a_shape_back_and_a_saved_one_reopens_as_it_was() {
    let dir = common::workdir("sketch-shapes", "saved");
    let mut s = session_in(&dir);
    run(&mut s, "file.new", json!({"units": "mm"}));
    set(&mut s, "w", mm(6.0));
    set(&mut s, "af", mm(10.0));
    set(&mut s, "rr", mm(2.0));
    run(&mut s, "sketch.create", json!({"name": "S"}));
    for (id, params) in [
        (
            "sketch.slot",
            json!({"sketch": "S", "centers": [[0, 0], [20, 0]], "width": "w"}),
        ),
        (
            "sketch.polygon",
            json!({"sketch": "S", "center": [10, 30], "sides": 6, "acrossFlats": "af"}),
        ),
        (
            "sketch.rect",
            json!({"sketch": "S", "center": [10, 60], "size": [30, 12], "radius": "rr"}),
        ),
    ] {
        let before = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
        run(&mut s, id, params);
        run(&mut s, "edit.undo", json!({}));
        let undone = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
        assert_eq!(undone["entities"], before["entities"], "{id}");
        assert_eq!(undone["constraints"], before["constraints"], "{id}");
        run(&mut s, "edit.redo", json!({}));
    }
    clean(&mut s, 0, "three shapes");
    extrude(&mut s, 3.0);
    let r = corner_radius(6, 10.0);
    let area = slot_area(20.0, 6.0) + polygon_area(6, r) + rounded_area(30.0, 12.0, 2.0);
    let volume = body(&mut s, "Body")["volume"].clone();
    close(&volume, 3.0 * area, "three shapes");
    run(&mut s, "file.save", json!({"path": "shapes.3dcraft"}));
    run(&mut s, "file.close", json!({}));
    run(&mut s, "file.open", json!({"path": "shapes.3dcraft"}));
    clean(&mut s, 0, "reopened");
    close(&body(&mut s, "Body")["volume"], 3.0 * area, "reopened");
}

/// The faces extruded from a shape are named after its lines and arcs, as
/// those of any sketch are.
#[test]
fn the_faces_of_an_extruded_shape_are_named_after_its_curves() {
    let mut s = session();
    run(&mut s, "file.new", json!({"units": "mm"}));
    run(&mut s, "sketch.create", json!({"name": "S"}));
    let made = run(
        &mut s,
        "sketch.slot",
        json!({"sketch": "S", "centers": [[0, 0], [20, 0]], "width": 6}),
    );
    extrude(&mut s, 3.0);
    let names = common::names_of(&body(&mut s, "Body"));
    for curve in ["lines", "arcs"] {
        for id in made[curve].as_array().unwrap() {
            let name = format!("F2:side({})", id.as_str().unwrap());
            assert!(names.contains(&name), "{name} in {names:?}");
        }
    }
}

// ------------------------------------------------------------ refused

#[test]
fn bad_shapes_are_refused_with_what_to_give_and_change_nothing() {
    let mut s = session();
    run(&mut s, "file.new", json!({"units": "mm"}));
    set(&mut s, "w", mm(6.0));
    run(&mut s, "sketch.create", json!({"name": "S"}));
    // e1 and e2 are points, e3 a line, e4 a point with a pattern p1 (so
    // e4[1] is an image point).
    run(
        &mut s,
        "sketch.line",
        json!({"sketch": "S", "from": [0, 0], "to": [10, 0]}),
    );
    run(
        &mut s,
        "sketch.point",
        json!({"sketch": "S", "at": [30, 30]}),
    );
    run(
        &mut s,
        "sketch.pattern",
        json!({"sketch": "S", "entities": ["e4"], "count": 2, "step": [5, 0]}),
    );
    let slot = |extra: Value| {
        let mut params = json!({"sketch": "S"});
        for (key, value) in extra.as_object().unwrap() {
            params[key] = value.clone();
        }
        params
    };
    let cases: Vec<(&str, Value, &str)> = vec![
        // sketch.slot
        (
            "sketch.slot",
            slot(json!({"centers": [[0, 0], [10, 0]]})),
            "missing parameter `width`",
        ),
        (
            "sketch.slot",
            slot(json!({"centers": [[0, 0], [10, 0]], "width": 0})),
            "`width` must be more than the document's tolerance",
        ),
        (
            "sketch.slot",
            slot(json!({"centers": [[0, 0], [10, 0]], "width": -2})),
            "`width` must be more than the document's tolerance",
        ),
        (
            "sketch.slot",
            slot(json!({"centers": [[0, 0], [10, 0]], "width": "-w"})),
            "`width` must be more than the document's tolerance",
        ),
        (
            "sketch.slot",
            slot(json!({"centers": [[0, 0], [10, 0]], "width": "nope"})),
            "`width`",
        ),
        (
            "sketch.slot",
            slot(json!({"centers": [[0, 0], [10, 0]], "width": "5 deg"})),
            "a length is needed",
        ),
        (
            "sketch.slot",
            slot(json!({"centers": [[0, 0], [10, 0]], "width": "1e999"})),
            "`width`",
        ),
        (
            "sketch.slot",
            slot(json!({"centers": [[0, 0], [10, 0]], "width": true})),
            "`width` must be a number or an expression",
        ),
        (
            "sketch.slot",
            slot(json!({"centers": [[5, 5], [5, 5]], "width": 2})),
            "a slot needs its two centres apart",
        ),
        (
            "sketch.slot",
            slot(json!({"centers": [[1e308, 0], [-1e308, 0]], "width": 2})),
            "too far apart",
        ),
        (
            "sketch.slot",
            slot(json!({"centers": [[0, 0]], "width": 2})),
            "`centers` must be two points",
        ),
        (
            "sketch.slot",
            slot(json!({"centers": "e1", "width": 2})),
            "`centers` must be two points",
        ),
        (
            "sketch.slot",
            slot(json!({"centers": ["e1", "e1"], "width": 2})),
            "both centres are e1",
        ),
        (
            "sketch.slot",
            slot(json!({"centers": ["e1", "e3"], "width": 2})),
            "not a point",
        ),
        (
            "sketch.slot",
            slot(json!({"centers": ["e99", [1, 1]], "width": 2})),
            "e99",
        ),
        (
            "sketch.slot",
            slot(json!({"centers": ["e4[1]", [1, 1]], "width": 2})),
            "image point",
        ),
        (
            "sketch.slot",
            slot(json!({"centers": [[0, 0], [10, 0]], "center": [5, 0], "width": 2})),
            "not both",
        ),
        (
            "sketch.slot",
            slot(json!({"centers": [[0, 0], [10, 0]], "length": 4, "width": 2})),
            "`length` goes with `center`",
        ),
        (
            "sketch.slot",
            slot(json!({"center": [0, 0], "width": 2})),
            "`center` needs `length`",
        ),
        (
            "sketch.slot",
            slot(json!({"center": [0, 0], "length": 0, "width": 2})),
            "`length` must be more than the document's tolerance",
        ),
        (
            "sketch.slot",
            slot(json!({"center": [0, 0], "length": 10, "angle": "5 mm", "width": 2})),
            "an angle is needed",
        ),
        ("sketch.slot", slot(json!({"width": 2})), "give `centers`"),
        (
            "sketch.slot",
            slot(json!({"centres": [[0, 0], [10, 0]], "width": 2})),
            "unknown parameter `centres`",
        ),
        (
            "sketch.slot",
            json!({"centers": [[0, 0], [10, 0]], "width": 2}),
            "`sketch`",
        ),
        // sketch.polygon
        (
            "sketch.polygon",
            slot(json!({"center": [0, 0], "sides": 2, "radius": 5})),
            "`sides` must be a whole number from 3 to 250",
        ),
        (
            "sketch.polygon",
            slot(json!({"center": [0, 0], "sides": 251, "radius": 5})),
            "`sides` must be a whole number from 3 to 250",
        ),
        (
            "sketch.polygon",
            slot(json!({"center": [0, 0], "sides": 6.5, "radius": 5})),
            "`sides` must be a whole number from 3 to 250",
        ),
        (
            "sketch.polygon",
            slot(json!({"center": [0, 0], "sides": "6", "radius": 5})),
            "`sides` must be a whole number from 3 to 250",
        ),
        (
            "sketch.polygon",
            slot(json!({"center": [0, 0], "radius": 5})),
            "missing parameter `sides`",
        ),
        (
            "sketch.polygon",
            slot(json!({"sides": 6, "radius": 5})),
            "missing parameter `center`",
        ),
        (
            "sketch.polygon",
            slot(json!({"center": [0, 0], "sides": 6, "radius": 5, "acrossFlats": 8})),
            "not both",
        ),
        (
            "sketch.polygon",
            slot(json!({"center": [0, 0], "sides": 6})),
            "give its size",
        ),
        (
            "sketch.polygon",
            slot(json!({"center": [0, 0], "sides": 6, "radius": 0})),
            "`radius` must be more than the document's tolerance",
        ),
        (
            "sketch.polygon",
            slot(json!({"center": [0, 0], "sides": 6, "acrossFlats": "-w"})),
            "`acrossFlats` must be more than the document's tolerance",
        ),
        (
            "sketch.polygon",
            slot(json!({"center": "e3", "sides": 6, "radius": 5})),
            "not a point",
        ),
        (
            "sketch.polygon",
            slot(json!({"center": [0, 0], "sides": 6, "radius": 5, "angle": "1 mm"})),
            "an angle is needed",
        ),
        (
            "sketch.polygon",
            slot(json!({"center": [1e308, 1e308], "sides": 3, "radius": 1e308})),
            "too large to draw",
        ),
        // sketch.rect, its new forms
        (
            "sketch.rect",
            slot(json!({"center": [0, 0], "size": [10, 4], "radius": 2})),
            "does not fit a rectangle of 10 by 4",
        ),
        (
            "sketch.rect",
            slot(json!({"from": [0, 0], "to": [10, 4], "radius": 2.5})),
            "does not fit a rectangle of 10 by 4",
        ),
        (
            "sketch.rect",
            slot(json!({"center": [0, 0], "size": [10, 4], "radius": 0})),
            "`radius` rounds the corners and must be positive",
        ),
        (
            "sketch.rect",
            slot(json!({"from": [0, 0], "to": [10, 4], "angle": 30})),
            "`angle` turns a rectangle given by its `center` and `size`",
        ),
        (
            "sketch.rect",
            slot(json!({"from": [0, 0], "to": [10, 4], "center": [5, 2], "size": [10, 4]})),
            "not both",
        ),
        (
            "sketch.rect",
            slot(json!({"center": [0, 0]})),
            "`center` needs `size`",
        ),
        (
            "sketch.rect",
            slot(json!({"size": [10, 4]})),
            "`size` needs `center`",
        ),
        (
            "sketch.rect",
            slot(json!({"center": [0, 0], "size": [10]})),
            "`size` must be [width, height]",
        ),
        (
            "sketch.rect",
            slot(json!({"center": [0, 0], "size": [0, 4]})),
            "more than the document's tolerance",
        ),
        (
            "sketch.rect",
            slot(json!({"radius": 2})),
            "give `from` and `to`",
        ),
        (
            "sketch.rect",
            slot(json!({"from": [0, 0], "to": [0, 10], "radius": 1})),
            "a rectangle needs both",
        ),
        (
            "sketch.rect",
            slot(json!({"from": [0, 0], "radius": 1})),
            "missing parameter `to`",
        ),
        (
            "sketch.rect",
            slot(json!({"center": [0, 0], "size": [10, 4], "angle": "1 mm"})),
            "an angle is needed",
        ),
        (
            "sketch.rect",
            slot(json!({"center": "e4[1]", "size": [10, 4]})),
            "image point",
        ),
    ];
    for (id, params, expected) in cases {
        let revision = s.document_revision();
        let before = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
        let message = error(&mut s, id, params.clone());
        assert!(
            message.contains(expected),
            "{id} {params}: {message}\nexpected: {expected}"
        );
        assert_eq!(s.document_revision(), revision, "{id} {params}");
        let after = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
        assert_eq!(after["entities"], before["entities"], "{id} {params}");
    }
}

// ---------------------------------------------- the findings of 2026-12-08

/// The variables and sketch of the findings' slots (a model's run with
/// 3DCraft 0.3.1, /home/johan/code/3dcraft-webmcp/findings/
/// 2026-12-08-sketch-path-and-pattern.json, sketch_path).
fn findings_slot_sketch(s: &mut Session) {
    run(s, "file.new", json!({"units": "mm"}));
    for (name, expr) in [
        ("slotW", "6 mm"),
        ("slotLen", "16 mm"),
        ("slotCx", "45 mm"),
        ("slotCy1", "10 mm"),
    ] {
        set(s, name, expr.to_string());
    }
    run(s, "sketch.create", json!({"name": "S"}));
}

#[test]
fn a_nested_segment_is_refused_with_the_form_it_should_have() {
    let mut s = session();
    findings_slot_sketch(&mut s);
    let left = "slotCx - (slotLen - slotW) / 2";
    let right = "slotCx + (slotLen - slotW) / 2";
    // Turn 29: the arc's keys inside it, with both a centre and a radius:
    // the right form in general (its own keys beside the end would still
    // be refused).
    let message = error(
        &mut s,
        "sketch.path",
        json!({"sketch": "S", "closed": true, "start": [left, "slotCy1 - slotW / 2"], "segments": [
            {"arc": {"center": [left, "slotCy1"], "clockwise": true, "end": "start", "radius": "slotW / 2"}},
            {"line": {"end": [right, "slotCy1 - slotW / 2"]}},
            {"arc": {"center": [right, "slotCy1"], "end": "start", "radius": "slotW / 2"}},
            {"line": {"end": "start"}}]}),
    );
    assert!(
        message.contains(
            "segments[0]: `arc` must be the point the segment ends at, not an object: write {\"arc\": [x, y], \"center\": [x, y]}: `center`, `clockwise` and the other keys of an arc sit beside `arc` in the segment, not inside it"
        ),
        "{message}"
    );
    assert!(!message.contains("here:"), "{message}");

    // Turn 45: written beside the end, its own keys make a segment that is
    // taken; the refusal shows it.
    let end = json!([right, "slotCy1 - slotW / 2"]);
    let center = json!([right, "slotCy1"]);
    let message = error(
        &mut s,
        "sketch.path",
        json!({"sketch": "S", "closed": false, "start": [left, "slotCy1 + slotW / 2"], "segments": [
            {"arc": {"center": center, "clockwise": true, "end": end}},
            {"line": [left, "slotCy1 - slotW / 2"]}]}),
    );
    let right_form = json!({"arc": end, "center": center, "clockwise": true});
    assert!(
        message.ends_with(&format!("; here: {right_form}")),
        "{message}"
    );
    // A line's end inside an object.
    let message = error(
        &mut s,
        "sketch.path",
        json!({"sketch": "S", "start": [0, 0], "segments": [{"line": {"end": [5, 0]}}]}),
    );
    assert!(
        message.contains(
            "segments[0]: `line` must be the point the segment ends at, not an object: write {\"line\": [x, y]}; here: {\"line\":[5,0]}"
        ),
        "{message}"
    );
    // Nothing was added.
    let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
    assert_eq!(inspected["entities"], json!([]));
}

#[test]
fn an_arc_off_its_circle_written_with_expressions_fails_in_the_paths_words() {
    let mut s = session();
    findings_slot_sketch(&mut s);
    let left = "slotCx - (slotLen - slotW) / 2";
    let right = "slotCx + (slotLen - slotW) / 2";
    // Turn 37: three segments, the first line left out, so the first arc
    // starts at (40, 7), 10.44 from its centre (50, 10), and ends 3 from
    // it at (50, 13). Its start, end and centre are all held at their
    // expressions: nothing is moved, the path is stored, the sketch fails
    // (0.3.1 too), and the error says why in the path's own words, at the
    // variables' values, where 0.3.1 said "constraint c6 conflicts".
    let path = run(
        &mut s,
        "sketch.path",
        json!({"sketch": "S", "closed": false, "start": [left, "slotCy1 - slotW / 2"], "segments": [
            {"arc": [right, "slotCy1 + slotW / 2"], "center": [right, "slotCy1"]},
            {"line": [left, "slotCy1 + slotW / 2"]},
            {"arc": [left, "slotCy1 - slotW / 2"], "center": [left, "slotCy1"]}]}),
    );
    assert_eq!(path["status"], "failed", "{path}");
    let error = path["error"].as_str().unwrap();
    assert!(
        error.starts_with(
            "segments[0]: the arc's start (40, 7), its end (50, 13) and its centre (50, 10) are all held at their expressions, and with the variables as they are now the end is 3 from the centre where the start is 10.44"
        ),
        "{error}"
    );
    assert!(
        error.contains("no solve can put both ends on one circle, so the sketch fails")
            && error
                .contains("give the arc by `through`, `radius` or `tangent` instead of `center`"),
        "{error}"
    );
    assert!(path.get("warnings").is_none(), "{path}");
    // The constraint the solver stopped at is still named.
    assert!(path["conflicting"].as_array().is_some(), "{path}");
    // Stored as given: the end is where its expressions put it.
    let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
    at(xy(&inspected, &path["points"][1]), (50.0, 13.0), 1.0, "end");
    run(&mut s, "edit.undo", json!({}));

    // The same mistake in plain numbers (turn 47): a free drawing, which
    // the solver moves, with the warning as before.
    let path = run(
        &mut s,
        "sketch.path",
        json!({"sketch": "S", "closed": false, "start": [40, 13], "segments": [
            {"arc": [50, 7], "center": [50, 10], "clockwise": true},
            {"line": [40, 7]},
            {"arc": [40, 13], "center": [40, 10], "clockwise": true}]}),
    );
    assert_eq!(path["status"], "ok", "{path}");
    let warning = path["warnings"][0].as_str().unwrap();
    assert!(
        warning.contains("the solver moves the start, the end and the centre, as little as it can"),
        "{warning}"
    );
    run(&mut s, "edit.undo", json!({}));

    // Held corners and a centre in plain numbers (the path's rule holds
    // corners, not centres): the centre is free, so only it moves and the
    // path builds; the warnings say both.
    let path = run(
        &mut s,
        "sketch.path",
        json!({"sketch": "S", "start": ["10 mm", "0 mm"], "segments": [
            {"arc": ["0 mm", "10 mm"], "center": [1, 2]}], "closed": true}),
    );
    assert_eq!(path["status"], "ok", "{path}");
    let said: Vec<&str> = path["warnings"]
        .as_array()
        .unwrap()
        .iter()
        .map(|w| w.as_str().unwrap())
        .collect();
    assert!(
        said.iter().any(|w| w.contains(
            "the start and the end are held at their expressions, so the solver moves only the centre, as little as it can"
        )),
        "{said:?}"
    );
    clean(&mut s, 1, "a plain centre");
}

/// The two-command script of the report on the public repository (issue
/// 6, point 6; under the MIT licence), as written: an arc whose centre is
/// written with expressions and does not fit its ends. 0.2.1 to 0.3.1
/// answered "constraint c8 conflicts with the constraints before it";
/// the error now names the segment, the two distances (5 and 4.12) and
/// what to change. In plain numbers it is a free drawing that builds
/// with a warning; with its centre put right it builds, fully held.
#[test]
fn the_arc_of_issue_6_fails_naming_its_segment_and_builds_when_put_right() {
    let script = |end: Value, center: Value| {
        let mut s = session();
        run(&mut s, "file.new", json!({"units": "mm"}));
        run(&mut s, "sketch.create", json!({"plane": "xy", "name": "s"}));
        let path = run(
            &mut s,
            "sketch.path",
            json!({"sketch": "s", "start": ["0 mm", "0 mm"], "segments": [
                {"line": ["20 mm", "0 mm"]}, {"arc": end, "center": center}]}),
        );
        (s, path)
    };
    let (_, path) = script(json!(["24 mm", "4 mm"]), json!(["20 mm", "5 mm"]));
    assert_eq!(path["status"], "failed", "{path}");
    let error = path["error"].as_str().unwrap();
    assert!(
        error.starts_with(
            "segments[1]: the arc's start (20, 0), its end (24, 4) and its centre (20, 5) are all held at their expressions, and with the variables as they are now the end is 4.12"
        ) && error.contains("from the centre where the start is 5, 0.87")
            && error.contains("nearer"),
        "{error}"
    );
    assert!(!error.contains("constraint c8"), "{error}");

    // In plain numbers: a free drawing, moved and warned about.
    let mut s = session();
    run(&mut s, "file.new", json!({"units": "mm"}));
    run(&mut s, "sketch.create", json!({"plane": "xy", "name": "s"}));
    let path = run(
        &mut s,
        "sketch.path",
        json!({"sketch": "s", "start": [0, 0], "segments": [
            {"line": [20, 0]}, {"arc": [24, 4], "center": [20, 5]}]}),
    );
    assert_eq!(path["status"], "ok", "{path}");
    assert!(
        path["warnings"][0]
            .as_str()
            .unwrap()
            .starts_with("segments[1]: the arc's end (24, 4) is "),
        "{path}"
    );

    // The centre put where both ends are 4 from it: it builds, held. (An
    // arc whose start, end and centre are all held has one hold more than
    // it needs, its own equation keeping both ends equally far from the
    // centre, which the solver lists as redundant; it holds.)
    let (mut s, path) = script(json!(["24 mm", "4 mm"]), json!(["20 mm", "4 mm"]));
    assert_eq!(path["status"], "ok", "{path}");
    assert!(path.get("warnings").is_none(), "{path}");
    assert!(path.get("conflicting").is_none(), "{path}");
    assert_eq!(path["dof"], 0, "{path}");
    let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "s"}));
    assert_eq!(inspected["status"], "ok", "{inspected}");
}

// ------------------------------------- a closed path that repeats its start

/// The report on the public repository, issue 12 (its scripts under the
/// MIT licence): a closed `sketch.path` or `sketch.polyline` whose last
/// point repeats the start. The path was refused ("`closed` would add a
/// line of no length"); the polyline was taken with a line of no length,
/// and the extrusion after it failed ("e10: the line has no length").
/// Both now close on the start there, with a warning, and the plate is
/// 40 x 20 x 10.
#[test]
fn a_closed_outline_whose_last_point_repeats_the_start_closes_on_it() {
    let plate = 40.0 * 20.0 * 10.0;
    let script = |steps: Value| {
        let mut s = session();
        run(&mut s, "file.new", json!({"units": "mm"}));
        let mut answers = Vec::new();
        for step in steps.as_array().unwrap() {
            answers.push(run(&mut s, step[0].as_str().unwrap(), step[1].clone()));
        }
        (s, answers)
    };
    // repro.json, with the extrusion.
    let (mut s, answers) = script(json!([
        ["sketch.create", {"plane": "xy", "name": "s"}],
        ["sketch.path", {"sketch": "s", "start": [0, 0], "segments": [{"line": [40, 0]}, {"line": [40, 20]}, {"line": [0, 20]}, {"line": [0, 0]}], "closed": true}],
        ["feature.extrude", {"sketch": "s", "distance": 10, "name": "plate"}]
    ]));
    let path = &answers[1];
    assert_eq!(path["status"], "ok", "{path}");
    assert_eq!(
        path["points"],
        json!(["e1", "e2", "e4", "e6", "e1"]),
        "{path}"
    );
    assert_eq!(path["entities"].as_array().unwrap().len(), 4, "{path}");
    assert_eq!(
        path["warnings"],
        json!([
            "segments[3]: it ends at the place of the start (within the document's tolerance) and `closed` is set, so the path is closed on its start point there, as an end of \"start\" closes it, with no line of no length after it"
        ]),
        "{path}"
    );
    assert_eq!(answers[2]["status"], "ok", "{}", answers[2]);
    close(&body(&mut s, "plate")["volume"], plate, "repro.json");

    // polyline.json.
    let (mut s, answers) = script(json!([
        ["sketch.create", {"plane": "xy", "name": "s"}],
        ["sketch.polyline", {"sketch": "s", "points": [[0, 0], [40, 0], [40, 20], [0, 20], [0, 0]], "closed": true}],
        ["feature.extrude", {"sketch": "s", "distance": 10, "name": "plate"}]
    ]));
    let polyline = &answers[1];
    assert_eq!(
        polyline,
        &json!({"id": "F1", "name": "s", "status": "ok", "dof": 8,
                "points": ["e1", "e2", "e3", "e4"], "lines": ["e5", "e6", "e7", "e8"],
                "warnings": ["points[4] repeats points[0] and `closed` is set, so it is left out and the polyline closes on points[0], with no line of no length between them"]})
    );
    assert_eq!(answers[2]["status"], "ok", "{}", answers[2]);
    close(&body(&mut s, "plate")["volume"], plate, "polyline.json");

    // control-start-word.json and control-no-closed.json build, as they
    // did.
    for segments in [
        json!([{"line": [40, 0]}, {"line": [40, 20]}, {"line": [0, 20]}, {"line": "start"}]),
        json!([{"line": [40, 0]}, {"line": [40, 20]}, {"line": [0, 20]}, {"line": [0, 0]}]),
    ] {
        let (mut s, answers) = script(json!([
            ["sketch.create", {"plane": "xy", "name": "s"}],
            ["sketch.path", {"sketch": "s", "start": [0, 0], "segments": segments}],
            ["feature.extrude", {"sketch": "s", "distance": 10, "name": "plate"}]
        ]));
        assert_eq!(answers[1]["status"], "ok", "{}", answers[1]);
        assert!(answers[1].get("warnings").is_none(), "{}", answers[1]);
        assert_eq!(answers[2]["status"], "ok", "{}", answers[2]);
        close(&body(&mut s, "plate")["volume"], plate, "a control");
    }

    // A closed polyline whose last point is its first point by id closes
    // on it too; with expressions, the corners held where they are.
    let (mut s, answers) = script(json!([
        ["variable.set", {"name": "w", "expr": "40 mm"}],
        ["sketch.create", {"plane": "xy", "name": "s"}],
        ["sketch.point", {"sketch": "s", "at": ["0 mm", "0 mm"]}],
        ["sketch.polyline", {"sketch": "s", "points": ["e1", ["w", 0], ["w", "20 mm"], [0, "20 mm"], "e1"], "closed": true}],
        ["feature.extrude", {"sketch": "s", "distance": 10, "name": "plate"}]
    ]));
    assert_eq!(
        answers[3]["points"],
        json!(["e1", "e2", "e3", "e4"]),
        "{}",
        answers[3]
    );
    assert!(
        answers[3]["warnings"][0]
            .as_str()
            .unwrap()
            .starts_with("points[4] repeats points[0]")
    );
    close(&body(&mut s, "plate")["volume"], plate, "by id");
    run(
        &mut s,
        "variable.set",
        json!({"name": "w", "expr": "50 mm"}),
    );
    close(
        &body(&mut s, "plate")["volume"],
        plate * 50.0 / 40.0,
        "by id, wider",
    );

    // No polyline leaves a line of no length: two points in a row at one
    // place are refused, the closing pair too, and nothing is added.
    let (mut s, _) = script(json!([["sketch.create", {"plane": "xy", "name": "s"}]]));
    for (points, closed, expected) in [
        (
            json!([[0, 0], [10, 0], [10, 0], [10, 5]]),
            false,
            "points[1] and points[2] are at one place",
        ),
        (
            json!([[0, 0], [10, 0], [10, 1e-9], [10, 5]]),
            true,
            "points[1] and points[2] are at one place",
        ),
        (
            json!([[0, 0], [10, 0], [0, 0]]),
            true,
            "a closed polyline needs at least 3 points at different places, got 2 once the last",
        ),
        (
            json!([[0, 0], [10, 0], [10, 5], [0, 5], [0, 0], [0, 0]]),
            true,
            "points[4] and points[0] are at one place",
        ),
    ] {
        let message = error(
            &mut s,
            "sketch.polyline",
            json!({"sketch": "s", "points": points, "closed": closed}),
        );
        assert!(message.contains(expected), "{points}: {message}");
        let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "s"}));
        assert_eq!(inspected["entities"], json!([]), "{points}");
    }
}

#[test]
fn a_pattern_of_a_circles_centre_alone_says_the_circle_is_not_repeated() {
    // The flange of the findings (sketch_pattern): its bolt hole's centre
    // patterned alone.
    let mut s = session();
    run(&mut s, "file.new", json!({"units": "mm"}));
    for (name, expr) in [
        ("n_holes", "4"),
        ("flange_d", "40 mm"),
        ("flange_t", "5 mm"),
        ("bore_d", "10 mm"),
        ("hole_d", "4 mm"),
        ("bolt_circle_d", "30 mm"),
    ] {
        set(&mut s, name, expr.to_string());
    }
    run(&mut s, "sketch.create", json!({"name": "S"}));
    for (center, radius) in [
        (json!([0, 0]), "flange_d / 2"),
        (json!([0, 0]), "bore_d / 2"),
        (json!(["bolt_circle_d / 2", 0]), "hole_d / 2"),
    ] {
        run(
            &mut s,
            "sketch.circle",
            json!({"sketch": "S", "center": center, "radius": radius}),
        );
    }
    let pattern = |entities: Value| json!({"sketch": "S", "entities": entities, "count": "n_holes", "angle": "360 deg / n_holes", "center": [0, 0]});
    let made = run(&mut s, "sketch.pattern", pattern(json!(["e5"])));
    assert_eq!(made["status"], "ok", "{made}");
    assert_eq!(
        made["warnings"],
        json!([
            "only points are repeated; circle e6 has e5 as its centre. To repeat a curve, put it in the seed (\"entities\": [\"e6\"]): the points it is built on come along"
        ]),
        "{made}"
    );
    run(&mut s, "edit.undo", json!({}));
    // The circle itself: four holes, and nothing to say.
    let made = run(&mut s, "sketch.pattern", pattern(json!(["e6"])));
    assert!(made.get("warnings").is_none(), "{made}");
    let extruded = run(
        &mut s,
        "feature.extrude",
        json!({"sketch": "S", "distance": "flange_t", "name": "Body"}),
    );
    assert_eq!(extruded["status"], "ok", "{extruded}");
    close(
        &body(&mut s, "Body")["volume"],
        PI * (400.0 - 25.0 - 4.0 * 4.0) * 5.0,
        "the flange",
    );
    // Loose points are repeated as they are, without a word.
    run(&mut s, "sketch.create", json!({"name": "Dots"}));
    run(
        &mut s,
        "sketch.point",
        json!({"sketch": "Dots", "at": [3, 4]}),
    );
    let made = run(
        &mut s,
        "sketch.pattern",
        json!({"sketch": "Dots", "entities": ["e1"], "count": 3, "step": [5, 0]}),
    );
    assert_eq!(made["status"], "ok", "{made}");
    assert!(made.get("warnings").is_none(), "{made}");
}

/// The model's slot (turn 49): both arcs given by their centres without
/// `clockwise`, so each runs counter-clockwise and bends into the slot:
/// 158.63 where 441.37 was meant. The same slot by `sketch.slot`, and the
/// path of sketch.path's summary, have the slot's area.
#[test]
fn the_slot_whose_arcs_bent_inward_is_right_by_sketch_slot() {
    let depth = 5.0;
    let meant = slot_area(10.0, 6.0) * depth;
    let inward = (10.0 * 6.0 - PI * 9.0) * depth;
    let volume_of = |command: &str, params: Value| {
        let mut s = session();
        run(&mut s, "file.new", json!({"units": "mm"}));
        run(&mut s, "sketch.create", json!({"name": "S"}));
        let made = run(&mut s, command, params);
        assert_eq!(made["status"], "ok", "{made}");
        extrude(&mut s, depth);
        body(&mut s, "Body")["volume"].as_f64().unwrap()
    };
    let wrong = volume_of(
        "sketch.path",
        json!({"sketch": "S", "closed": false, "start": [40, 13], "segments": [
            {"line": [50, 13]}, {"arc": [50, 7], "center": [50, 10]},
            {"line": [40, 7]}, {"arc": [40, 13], "center": [40, 10]}]}),
    );
    close(&json!(wrong), inward, "the model's path");
    let slot = volume_of(
        "sketch.slot",
        json!({"sketch": "S", "centers": [[40, 10], [50, 10]], "width": 6}),
    );
    close(&json!(slot), meant, "sketch.slot");
    close(&json!(meant), 441.371_669_4, "the slot meant");
    let path = volume_of(
        "sketch.path",
        json!({"sketch": "S", "start": [40, 13], "segments": [
            {"line": [50, 13]}, {"arc": [50, 7], "center": [50, 10], "clockwise": true},
            {"line": [40, 7]}, {"arc": "start", "center": [40, 10], "clockwise": true}]}),
    );
    close(&json!(path), meant, "the path of the summary");
}

// ------------------------------------------------ the summaries' examples

/// The first JSON object in `text`, and the text after it.
fn json_object<'a>(text: &'a str, summary: &str) -> (Value, &'a str) {
    let Some(open) = text.find('{') else {
        panic!("an example without a JSON object in: {summary}");
    };
    let text = &text[open..];
    let (mut depth, mut in_string, mut escaped, mut end) = (0_usize, false, false, None);
    for (i, c) in text.char_indices() {
        if in_string {
            match c {
                _ if escaped => escaped = false,
                '\\' => escaped = true,
                '"' => in_string = false,
                _ => {}
            }
            continue;
        }
        match c {
            '"' => in_string = true,
            '{' => depth += 1,
            '}' => {
                depth -= 1;
                if depth == 0 {
                    end = Some(i);
                    break;
                }
            }
            _ => {}
        }
    }
    let end = end.unwrap_or_else(|| panic!("an example not closed in: {summary}"));
    let json = &text[..=end];
    let value = serde_json::from_str(json).unwrap_or_else(|e| panic!("{e}: {json}"));
    (value, &text[end + 1..])
}

/// The JSON objects that follow the word "Example" in a summary, each with
/// the step it is written to run after, when it says one: "Example, after
/// sketch.rect {...}: {...}" (a command that works on what is drawn).
fn examples(summary: &str) -> Vec<(Option<(String, Value)>, Value)> {
    let mut found = Vec::new();
    let mut rest = summary;
    while let Some(word) = rest.find("Example") {
        let after = &rest[word..];
        let (first, tail) = json_object(after, summary);
        let head = &after[..after.find('{').unwrap()];
        if let Some(command) = head.strip_prefix("Example, after ") {
            let (params, tail) = json_object(tail, summary);
            found.push((Some((command.trim().to_string(), first)), params));
            rest = tail;
        } else {
            found.push((None, first));
            rest = tail;
        }
    }
    found
}

/// Every example the sketch commands' summaries quote runs as written in
/// a new document with a sketch of its name: it draws without a warning
/// or a conflict, and its profile extrudes to a valid solid. So the
/// examples cannot go stale.
#[test]
fn every_example_in_the_sketch_summaries_runs() {
    let mut with_examples = Vec::new();
    for command in Session::commands()
        .iter()
        .filter(|c| c.id.starts_with("sketch."))
    {
        for (setup, params) in examples(command.summary) {
            let sketch = params["sketch"].as_str().unwrap().to_string();
            let mut s = session();
            run(&mut s, "file.new", json!({"units": "mm"}));
            run(&mut s, "sketch.create", json!({"name": sketch}));
            if let Some((id, setup)) = setup {
                let drawn = run(&mut s, &id, setup);
                assert_eq!(drawn["status"], "ok", "{id}: {drawn}");
            }
            let made = run(&mut s, command.id, params.clone());
            let what = format!("{} {params}", command.id);
            assert_eq!(made["status"], "ok", "{what}: {made}");
            assert!(made.get("warnings").is_none(), "{what}: {made}");
            assert!(made.get("conflicting").is_none(), "{what}: {made}");
            // Nothing redundant, but for what a rounded or cut corner adds
            // on purpose and says so under `kept`: an angle from the
            // sketch's x axis line (a construction line the command
            // lists) to a side that is held horizontal or vertical
            // already (the way it was drawn).
            if let Some(listed) = made.get("redundant") {
                assert!(
                    matches!(command.id, "sketch.fillet" | "sketch.chamfer"),
                    "{what}: {made}"
                );
                let lines = made["construction"].as_array().unwrap();
                let inspected = run(&mut s, "sketch.inspect", json!({"sketch": sketch}));
                for id in listed.as_array().unwrap() {
                    let constraint = inspected["constraints"]
                        .as_array()
                        .unwrap()
                        .iter()
                        .find(|c| &c["id"] == id)
                        .unwrap();
                    assert_eq!(constraint["type"], "angle", "{what}: {constraint}");
                    assert!(
                        lines.contains(&constraint["entities"][0]),
                        "{what}: {constraint}"
                    );
                    // And the answer says what it is kept for.
                    assert!(
                        made["kept"].get(id.as_str().unwrap()).is_some(),
                        "{what}: {id} is redundant and not listed under kept: {made}"
                    );
                }
            }
            let extruded = run(
                &mut s,
                "feature.extrude",
                json!({"sketch": sketch, "distance": 1, "name": "Body"}),
            );
            assert_eq!(extruded["status"], "ok", "{what}: {extruded}");
            assert_eq!(body(&mut s, "Body")["valid"], true, "{what}");
            with_examples.push(command.id);
        }
    }
    for id in [
        "sketch.slot",
        "sketch.polygon",
        "sketch.rect",
        "sketch.path",
        "sketch.fillet",
        "sketch.chamfer",
        "sketch.mirror",
    ] {
        assert!(with_examples.contains(&id), "{id} has no example");
    }
}
