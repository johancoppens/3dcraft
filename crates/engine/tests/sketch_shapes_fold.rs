//! The held shapes of `sketch.slot`, `sketch.polygon` and `sketch.rect`
//! through values that cannot be drawn, and back (the review of
//! 2026-12-08, R1-1 to R1-3). Before, a rounded rectangle whose radius
//! went to 0 or past half a side, a slot whose length or width went
//! through 0 or whose centres passed each other, and a polygon whose
//! radius went to 0 were stored folded over with the sketch ok, and stayed
//! so when the values came back: corners that bite in, a slot of 183.45
//! where 296.55 is right (54.87 for 105.13 by its centres), a polygon whose
//! sides cross. Now no state is a wrong body with the sketch ok, and back
//! at values that can be drawn every shape is its closed form again, with
//! nothing left to move (dof 0), whatever path the values took: through 0,
//! through the fold, one variable at a time, ten times larger and a tenth.
//! At 1e-3, 1 and 1e3, on the xy plane and on a datum plane turned 30
//! degrees about x and moved 7 along its normal.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;

use common::checked::{run, session, session_in};
use common::workdir;
use craft3d_engine::Session;
use craft3d_math::Portable;
use serde_json::{Value, json};
use std::f64::consts::PI;

const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

/// A new document at scale `k` with the sketch `S`, on the xy plane or on
/// the turned and moved plane `Tilt`.
fn new_document(s: &mut Session, k: f64, tilted: bool) {
    run(s, "file.new", json!({"units": "mm", "tolerance": 1e-6 * k}));
    if tilted {
        run(
            s,
            "datum.plane",
            json!({"from": "xy", "angle": "30 deg", "about": "x", "name": "Turn"}),
        );
        run(
            s,
            "datum.plane",
            json!({"from": "Turn", "distance": 7.0 * k, "name": "Tilt"}),
        );
        run(s, "sketch.create", json!({"name": "S", "plane": "Tilt"}));
    } else {
        run(s, "sketch.create", json!({"name": "S"}));
    }
}

fn set(s: &mut Session, name: &str, value: f64) {
    run(
        s,
        "variable.set",
        json!({"name": name, "expr": format!("{value} mm")}),
    );
}

fn set_angle(s: &mut Session, name: &str, degrees: f64) {
    run(
        s,
        "variable.set",
        json!({"name": name, "expr": format!("{degrees} deg")}),
    );
}

/// The body `Body` when it is built: its volume and whether it is valid.
fn body(s: &mut Session) -> Option<(f64, bool)> {
    let document = run(s, "document.inspect", json!({}));
    let found = document["bodies"]
        .as_array()?
        .iter()
        .find(|b| b["name"] == "Body")?
        .clone();
    Some((found["volume"].as_f64()?, found["valid"] == true))
}

fn extruded_ok(s: &mut Session) -> bool {
    let document = run(s, "document.inspect", json!({}));
    document["features"]
        .as_array()
        .and_then(|f| f.iter().find(|f| f["name"] == "Body"))
        .is_some_and(|f| f["status"] == "ok")
}

/// What a state of the values must give.
#[derive(Clone, Copy)]
enum Want {
    /// Values that can be drawn: the shape, of this area, held (dof 0), no
    /// constraint redundant or conflicting.
    Right(f64),
    /// Values that cannot be drawn: the sketch fails, or the extrusion
    /// does, or the body is the limit of the shape there (this area, as a
    /// rectangle whose radius went to 0 is its sharp rectangle) to a
    /// millionth of `scale`; never another body.
    Bad(Option<f64>, f64),
}

/// The sketch and the body `depth` deep in the state `want` says.
#[track_caller]
fn check(s: &mut Session, want: Want, depth: f64, what: &str) {
    let inspected = run(s, "sketch.inspect", json!({"sketch": "S"}));
    let sketch_ok = inspected["status"] == "ok";
    let built = extruded_ok(s);
    let body = body(s);
    let shown = || format!("{what}: sketch {inspected}, body {body:?}");
    match want {
        Want::Right(area) => {
            assert!(sketch_ok, "{}", shown());
            assert_eq!(inspected["dof"], 0, "{}", shown());
            assert!(
                inspected.get("redundant").is_none() && inspected.get("conflicting").is_none(),
                "{}",
                shown()
            );
            assert!(built, "{}", shown());
            let (volume, valid) = body.unwrap_or_else(|| panic!("{}", shown()));
            assert!(valid, "{}", shown());
            let expected = area * depth;
            assert!(
                (volume - expected).abs() <= 1e-9 * expected,
                "{what}: volume {volume}, expected {expected}"
            );
        }
        Want::Bad(limit, scale) => {
            if sketch_ok
                && built
                && let Some((volume, true)) = body
            {
                let near = limit.is_some_and(|area| (volume - area * depth).abs() <= 1e-6 * scale);
                assert!(
                    near,
                    "{what}: a valid body of {volume} with the sketch ok, where the values cannot be drawn ({})",
                    shown()
                );
            }
        }
    }
}

fn extrude(s: &mut Session, depth: f64) {
    let made = run(
        s,
        "feature.extrude",
        json!({"sketch": "S", "distance": depth, "name": "Body"}),
    );
    assert_eq!(made["status"], "ok", "{made}");
}

// ------------------------------------------------------- rounded rectangle

fn rounded_area(w: f64, h: f64, r: f64) -> f64 {
    w * h - (4.0 - PI) * r * r
}

/// Whether a rounded rectangle can be drawn: sizes more than twice the
/// radius, a positive radius.
fn roundable(w: f64, h: f64, r: f64) -> bool {
    r > 0.0 && w > 2.0 * r && h > 2.0 * r
}

#[test]
fn a_held_rounded_rectangle_comes_back_whole_whatever_its_values_went_through() {
    for k in SCALES {
        for tilted in [false, true] {
            let what = |step: &str| format!("rounded rect, {step}, at {k} tilted {tilted}");
            let mut s = session();
            new_document(&mut s, k, tilted);
            let (mut w, mut h, mut r) = (40.0, 20.0, 3.0);
            set(&mut s, "cx", 5.0 * k);
            set(&mut s, "cy", -3.0 * k);
            set(&mut s, "rw", w * k);
            set(&mut s, "rh", h * k);
            set(&mut s, "rr", r * k);
            set_angle(&mut s, "ang", 30.0);
            let made = run(
                &mut s,
                "sketch.rect",
                json!({"sketch": "S", "center": ["cx", "cy"], "size": ["rw", "rh"], "angle": "ang", "radius": "rr"}),
            );
            assert_eq!(made["status"], "ok", "{made}");
            let depth = 2.0 * k;
            extrude(&mut s, depth);
            let scale = rounded_area(w, h, r) * k * k * depth;
            check(
                &mut s,
                Want::Right(rounded_area(w, h, r) * k * k),
                depth,
                &what("drawn"),
            );

            // The radius to 0 (the sharp rectangle is its limit), to half
            // the shorter side (the limit a stadium), past it and below 0,
            // back each time.
            for (bad, limit) in [
                (0.0, Some(w * h)),
                (10.0, Some(rounded_area(w, h, 10.0))),
                (12.0, None),
                (-3.0, None),
            ] {
                set(&mut s, "rr", bad * k);
                check(
                    &mut s,
                    Want::Bad(limit.map(|a| a * k * k), scale),
                    depth,
                    &what(&format!("radius {bad}")),
                );
                set(&mut s, "rr", r * k);
                check(
                    &mut s,
                    Want::Right(rounded_area(w, h, r) * k * k),
                    depth,
                    &what(&format!("radius back from {bad}")),
                );
            }
            // The width through 0 and below, back.
            for bad in [0.0, -40.0] {
                set(&mut s, "rw", bad * k);
                check(
                    &mut s,
                    Want::Bad(None, scale),
                    depth,
                    &what(&format!("width {bad}")),
                );
            }
            set(&mut s, "rw", w * k);
            check(
                &mut s,
                Want::Right(rounded_area(w, h, r) * k * k),
                depth,
                &what("width back"),
            );
            // Sizes set one variable at a time, through states that cannot
            // be drawn (a radius of more than half a side) and states that
            // can, ten times larger and a tenth.
            for (tw, th, tr) in [
                (400.0, 200.0, 30.0),
                (4.0, 2.0, 0.3),
                (40.0, 20.0, 3.0),
                (20.0, 40.0, 9.99),
                (400.0, 200.0, 30.0),
                (40.0, 20.0, 3.0),
            ] {
                for (name, value) in [("rw", tw), ("rh", th), ("rr", tr)] {
                    match name {
                        "rw" => w = value,
                        "rh" => h = value,
                        _ => r = value,
                    }
                    set(&mut s, name, value * k);
                    let state = format!("{w} x {h} r {r}");
                    let want = if roundable(w, h, r) {
                        Want::Right(rounded_area(w, h, r) * k * k)
                    } else {
                        Want::Bad(None, scale)
                    };
                    check(&mut s, want, depth, &what(&state));
                }
            }
        }
    }
}

#[test]
fn a_held_sharp_rectangle_comes_back_whole() {
    for k in SCALES {
        for tilted in [false, true] {
            let what = |step: &str| format!("sharp rect, {step}, at {k} tilted {tilted}");
            let mut s = session();
            new_document(&mut s, k, tilted);
            set(&mut s, "rw", 40.0 * k);
            set(&mut s, "rh", 20.0 * k);
            set_angle(&mut s, "ang", 10.0);
            let made = run(
                &mut s,
                "sketch.rect",
                json!({"sketch": "S", "center": [0, 0], "size": ["rw", "rh"], "angle": "ang"}),
            );
            assert_eq!(made["status"], "ok", "{made}");
            let depth = 2.0 * k;
            extrude(&mut s, depth);
            let area = 800.0 * k * k;
            check(&mut s, Want::Right(area), depth, &what("drawn"));
            for (bad, limit) in [(0.0, Some(0.0)), (-40.0, None)] {
                set(&mut s, "rw", bad * k);
                check(
                    &mut s,
                    Want::Bad(limit, area * depth),
                    depth,
                    &what(&format!("width {bad}")),
                );
                set(&mut s, "rw", 40.0 * k);
                check(&mut s, Want::Right(area), depth, &what("width back"));
            }
            set(&mut s, "rw", 400.0 * k);
            set(&mut s, "rh", 200.0 * k);
            check(&mut s, Want::Right(100.0 * area), depth, &what("x10"));
            set(&mut s, "rw", 4.0 * k);
            check(
                &mut s,
                Want::Right(4.0 * 200.0 * k * k),
                depth,
                &what("4 x 200"),
            );
            set(&mut s, "rh", 2.0 * k);
            check(&mut s, Want::Right(area / 100.0), depth, &what("x0.1"));
        }
    }
}

// -------------------------------------------------------------------- slot

fn slot_area(l: f64, w: f64) -> f64 {
    l * w + PI * w * w / 4.0
}

#[test]
fn a_held_slot_comes_back_whole_by_its_middle_and_by_its_centres() {
    for k in SCALES {
        for tilted in [false, true] {
            // By its middle, turned: length and width through 0 and below.
            let what = |step: &str| format!("slot by its middle, {step}, at {k} tilted {tilted}");
            let mut s = session();
            new_document(&mut s, k, tilted);
            set(&mut s, "cx", 10.0 * k);
            set(&mut s, "cy", -4.0 * k);
            set(&mut s, "L", 20.0 * k);
            set(&mut s, "w", 6.0 * k);
            set_angle(&mut s, "ang", 30.0);
            let made = run(
                &mut s,
                "sketch.slot",
                json!({"sketch": "S", "center": ["cx", "cy"], "length": "L", "angle": "ang", "width": "w"}),
            );
            assert_eq!(made["status"], "ok", "{made}");
            let depth = 2.0 * k;
            extrude(&mut s, depth);
            let area = slot_area(20.0, 6.0) * k * k;
            check(&mut s, Want::Right(area), depth, &what("drawn"));
            for (l, w, limit) in [
                (0.0, 6.0, Some(slot_area(0.0, 6.0))),
                (-20.0, 6.0, None),
                (20.0, 0.0, Some(0.0)),
                (20.0, -6.0, None),
                (0.0, -6.0, None),
                (20.0, 6.0, None),
            ] {
                set(&mut s, "L", l * k);
                set(&mut s, "w", w * k);
                let state = format!("length {l} width {w}");
                let want = if l > 0.0 && w > 0.0 {
                    Want::Right(slot_area(l, w) * k * k)
                } else {
                    Want::Bad(limit.map(|a| a * k * k), area * depth)
                };
                check(&mut s, want, depth, &what(&state));
            }
            // Ten times larger, a tenth, one variable at a time.
            for (l, w) in [
                (200.0, 6.0),
                (200.0, 60.0),
                (2.0, 60.0),
                (2.0, 0.6),
                (20.0, 6.0),
            ] {
                set(&mut s, "L", l * k);
                set(&mut s, "w", w * k);
                check(
                    &mut s,
                    Want::Right(slot_area(l, w) * k * k),
                    depth,
                    &what(&format!("length {l} width {w}")),
                );
            }
        }
    }
}

/// Where the centres of the slot `made` are solved, against where they
/// are written, at scale `k`.
#[track_caller]
fn centres_at(s: &mut Session, made: &Value, a: (f64, f64), b: (f64, f64), k: f64, what: &str) {
    let inspected = run(s, "sketch.inspect", json!({"sketch": "S"}));
    for (id, (x, y)) in [(&made["centers"][0], a), (&made["centers"][1], b)] {
        let found = point_at(&inspected, id);
        assert!(
            (found.0 - x).abs() <= 1e-9 * k && (found.1 - y).abs() <= 1e-9 * k,
            "{what}: centre {id} at {found:?}, written at ({x}, {y})"
        );
    }
}

fn point_at(inspected: &Value, id: &Value) -> (f64, f64) {
    let entity = inspected["entities"]
        .as_array()
        .unwrap()
        .iter()
        .find(|e| &e["id"] == id)
        .unwrap_or_else(|| panic!("no {id}"));
    (entity["x"].as_f64().unwrap(), entity["y"].as_f64().unwrap())
}

/// A slot held by two written centres is held by its middle, its length
/// and its angle written from them (the review's round three): each step
/// the second centre takes, through the first, back and on both axes, and
/// the width through 0 and below, gives the slot of its closed form with
/// its centres where they are written, or a failed sketch with words and
/// nothing stored; undone, redone, saved and opened in the middle, it
/// comes back. The path that broke a slot held by its centres themselves
/// (0.1, -0.1, -10, 10: the large turn back could not be made) is among
/// them.
#[test]
fn a_slot_held_by_two_written_centres_comes_back_whole() {
    for k in SCALES {
        for tilted in [false, true] {
            let what = |step: &str| format!("slot by its centres, {step}, at {k} tilted {tilted}");
            let dir = workdir("fold-slot", &format!("{k}-{tilted}"));
            let mut s = session_in(&dir);
            new_document(&mut s, k, tilted);
            set(&mut s, "d", 10.0 * k);
            set(&mut s, "e", 0.0);
            set(&mut s, "w", 4.0 * k);
            let made = run(
                &mut s,
                "sketch.slot",
                json!({"sketch": "S", "centers": [["0 mm", "0 mm"], ["d", "e"]], "width": "w"}),
            );
            assert_eq!(made["status"], "ok", "{made}");
            let depth = 2.0 * k;
            extrude(&mut s, depth);
            let drawn = slot_area(10.0, 4.0) * k * k * depth;
            let right = |s: &mut Session, d: f64, e: f64, w: f64, step: &str| {
                let area = slot_area(d.phypot(e), w) * k * k;
                check(s, Want::Right(area), depth, &what(step));
                centres_at(s, &made, (0.0, 0.0), (d * k, e * k), k, &what(step));
            };
            right(&mut s, 10.0, 0.0, 4.0, "drawn");
            // Along x: through the first centre in a small step and back
            // in a large one.
            for d in [100.0, 1.0, 0.1, -0.1, -10.0, 10.0, -10.0, 10.0] {
                set(&mut s, "d", d * k);
                right(&mut s, d, 0.0, 4.0, &format!("d {d}"));
            }
            // On both axes.
            for (d, e) in [
                (10.0, 5.0),
                (-10.0, -5.0),
                (10.0, 5.0),
                (0.1, -0.1),
                (-0.1, 0.1),
                (3.0, 4.0),
                (10.0, 0.0),
            ] {
                set(&mut s, "d", d * k);
                set(&mut s, "e", e * k);
                right(&mut s, d, e, 4.0, &format!("d {d} e {e}"));
            }
            // The centres at one place: a slot of no length, a round hole
            // (its limit), or a failed sketch; then back.
            set(&mut s, "d", 0.0);
            let round = Some(slot_area(0.0, 4.0) * k * k);
            check(
                &mut s,
                Want::Bad(round, drawn),
                depth,
                &what("centres at one place"),
            );
            set(&mut s, "d", 10.0 * k);
            right(&mut s, 10.0, 0.0, 4.0, "centres apart again");
            // The width to 0 and below, and back.
            set(&mut s, "w", 0.0);
            check(&mut s, Want::Bad(Some(0.0), drawn), depth, &what("width 0"));
            set(&mut s, "w", -4.0 * k);
            check(&mut s, Want::Bad(None, drawn), depth, &what("width -4"));
            let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
            assert_eq!(inspected["status"], "failed", "{inspected}");
            let words = inspected["error"].as_str().unwrap_or_default().to_string();
            assert!(words.contains("`w`"), "{words}");
            set(&mut s, "w", 4.0 * k);
            right(&mut s, 10.0, 0.0, 4.0, "width back");
            // Undone, redone, saved and opened in a refused state.
            set(&mut s, "w", -4.0 * k);
            run(&mut s, "edit.undo", json!({}));
            right(&mut s, 10.0, 0.0, 4.0, "the width below 0 undone");
            run(&mut s, "edit.redo", json!({}));
            check(&mut s, Want::Bad(None, drawn), depth, &what("redone"));
            run(&mut s, "file.save", json!({"path": "refused.3dcraft"}));
            run(&mut s, "file.close", json!({}));
            run(&mut s, "file.open", json!({"path": "refused.3dcraft"}));
            check(
                &mut s,
                Want::Bad(None, drawn),
                depth,
                &what("reopened refused"),
            );
            set(&mut s, "w", 4.0 * k);
            right(&mut s, 10.0, 0.0, 4.0, "reopened, the width back");
            // Saved turned round, opened, and turned back.
            set(&mut s, "d", -10.0 * k);
            right(&mut s, -10.0, 0.0, 4.0, "turned round");
            run(&mut s, "file.save", json!({"path": "turned.3dcraft"}));
            run(&mut s, "file.close", json!({}));
            run(&mut s, "file.open", json!({"path": "turned.3dcraft"}));
            right(&mut s, -10.0, 0.0, 4.0, "reopened turned round");
            set(&mut s, "d", 10.0 * k);
            right(&mut s, 10.0, 0.0, 4.0, "reopened, turned back");
        }
    }
}

/// A slot between written centres follows `document.setUnit` as a point
/// and the corners of a `sketch.rect` given the same numbers do (the
/// review's round four): plain numbers, lengths, and lengths beside a
/// plain 0 (0 in any unit), through millimetres to inches keeping sizes,
/// to inches keeping numbers (a plain number stays that number in the new
/// unit, a length keeps its size), and to centimetres keeping numbers,
/// each back to millimetres the same way. After every change the slot's
/// centres sit where the points and the rectangle's corners sit, and
/// where the rule puts them. Plain numbers beside written lengths are
/// refused (round five), in words that name them and both ways out.
#[test]
fn a_slot_between_written_centres_changes_unit_as_points_and_rectangles_do() {
    let variants = [
        ("plain", json!([5, 0]), json!([20, 10]), true),
        (
            "written",
            json!(["5 mm", "0 mm"]),
            json!(["20 mm", "10 mm"]),
            true,
        ),
        (
            "written beside a plain 0",
            json!(["5 mm", 0]),
            json!(["20 mm", "10 mm"]),
            true,
        ),
    ];
    let mm_of = |unit: &str| match unit {
        "in" => 25.4,
        "cm" => 10.0,
        _ => 1.0,
    };
    let changes: [[(&str, &str); 2]; 3] = [
        [("in", "sizes"), ("mm", "sizes")],
        [("in", "numbers"), ("mm", "numbers")],
        [("cm", "numbers"), ("mm", "numbers")],
    ];
    for (name, a, b, by_middle) in &variants {
        for there_and_back in &changes {
            let what = format!("{name} centres, {there_and_back:?}");
            let mut s = session();
            run(&mut s, "file.new", json!({"units": "mm"}));
            set(&mut s, "w", 2.0);
            run(&mut s, "sketch.create", json!({"name": "S"}));
            let slot = run(
                &mut s,
                "sketch.slot",
                json!({"sketch": "S", "centers": [a, b], "width": "w"}),
            );
            assert_eq!(slot["status"], "ok", "{what}: {slot}");
            assert_eq!(
                slot.get("center").is_some(),
                *by_middle,
                "{what}: held by its middle, or by its centres: {slot}"
            );
            let points: Vec<Value> = [a, b]
                .into_iter()
                .map(|at| {
                    run(&mut s, "sketch.point", json!({"sketch": "S", "at": at}))["entity"].clone()
                })
                .collect();
            let rect = run(
                &mut s,
                "sketch.rect",
                json!({"sketch": "S", "from": a, "to": b}),
            );
            let corners = [rect["points"][0].clone(), rect["points"][2].clone()];
            // Each written coordinate: a plain number (`Some(number)`)
            // until sizes are kept, then a size in millimetres.
            let mut terms: Vec<(Option<f64>, f64)> = [a, b]
                .into_iter()
                .flat_map(|pair| [pair[0].clone(), pair[1].clone()])
                .map(|term| match term {
                    Value::Number(n) => (n.as_f64(), 0.0),
                    Value::String(text) => {
                        (None, text.trim_end_matches(" mm").parse::<f64>().unwrap())
                    }
                    _ => panic!("{term}"),
                })
                .collect();
            let mut unit = "mm";
            for &(to, keep) in there_and_back {
                if keep == "sizes" {
                    for term in &mut terms {
                        if let (Some(number), _) = *term {
                            *term = (None, number * mm_of(unit));
                        }
                    }
                }
                unit = to;
                run(
                    &mut s,
                    "document.setUnit",
                    json!({"units": to, "keep": keep}),
                );
                let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
                assert_eq!(inspected["status"], "ok", "{what}: {inspected}");
                let value =
                    |(number, size): (Option<f64>, f64)| number.unwrap_or(size / mm_of(unit));
                for i in 0..2 {
                    let want = (value(terms[2 * i]), value(terms[2 * i + 1]));
                    for (id, of) in [
                        (&slot["centers"][i], "the slot's centre"),
                        (&points[i], "the point"),
                        (&corners[i], "the rectangle's corner"),
                    ] {
                        let found = point_at(&inspected, id);
                        assert!(
                            (found.0 - want.0).abs() <= 1e-9 * 30.0
                                && (found.1 - want.1).abs() <= 1e-9 * 30.0,
                            "{what}, in {unit}: {of} {i} at {found:?}, not {want:?}"
                        );
                    }
                }
            }
        }
    }
}

/// The two ways out of the mixed centres' refusal, pasted back, draw the
/// slot meant to the place, in inches too (round six: a length printed
/// with nine digits, 20 mm as `0.787401575`, missed by 2e-10): its centres
/// sit where points held at the given coordinates sit.
#[test]
fn the_ways_out_of_the_mixed_centres_refusal_draw_the_slot_meant() {
    let mut s = session();
    run(&mut s, "file.new", json!({"units": "in"}));
    run(
        &mut s,
        "variable.set",
        json!({"name": "w", "expr": "0.1 in"}),
    );
    run(&mut s, "sketch.create", json!({"name": "S"}));
    let words = common::refused(
        &mut s,
        "sketch.slot",
        json!({"sketch": "S", "centers": [[5, 0], ["20 mm", 10]], "width": "w"}),
    );
    let between = |from: &str, to: &str| -> Value {
        let start = words.find(from).map(|i| i + from.len()).unwrap();
        let end = start + words[start..].find(to).unwrap();
        serde_json::from_str(&words[start..end]).unwrap()
    };
    let as_numbers = between("as a number, ", ", or every one");
    let as_lengths = between("as a length, ", " (a plain 0");
    println!("WORDS in inches: {words}\n  numbers {as_numbers}\n  lengths {as_lengths}");
    let a = run(
        &mut s,
        "sketch.point",
        json!({"sketch": "S", "at": [5, "0 in"]}),
    );
    let b = run(
        &mut s,
        "sketch.point",
        json!({"sketch": "S", "at": ["20 mm", 10]}),
    );
    for centers in [as_numbers, as_lengths] {
        let slot = run(
            &mut s,
            "sketch.slot",
            json!({"sketch": "S", "centers": centers, "width": "w"}),
        );
        assert_eq!(slot["status"], "ok", "{centers}: {slot}");
        let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
        for (centre, point) in [
            (&slot["centers"][0], &a["entity"]),
            (&slot["centers"][1], &b["entity"]),
        ] {
            let (found, want) = (point_at(&inspected, centre), point_at(&inspected, point));
            assert!(
                (found.0 - want.0).abs() <= 1e-12 && (found.1 - want.1).abs() <= 1e-12,
                "{centers}: the centre at {found:?}, the point at {want:?}"
            );
        }
    }
}

/// Centres that mix plain numbers with written lengths are refused before
/// anything changes, naming the terms and both ways to write them with the
/// person's own values (round five: held by themselves, such centres did
/// not always come back after passing each other).
#[test]
fn a_slot_between_centres_mixing_numbers_and_lengths_is_refused_saying_how() {
    let mut s = session();
    run(&mut s, "file.new", json!({"units": "mm"}));
    set(&mut s, "w", 2.0);
    set(&mut s, "L", 20.0);
    run(&mut s, "sketch.create", json!({"name": "S"}));
    let before = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
    let words = common::refused(
        &mut s,
        "sketch.slot",
        json!({"sketch": "S", "centers": [[5, 0], ["L", 10]], "width": "w"}),
    );
    println!("WORDS mixed centres: {words}");
    for wanted in [
        "mixes plain numbers (`5`, `10`) with written lengths (`L`)",
        "[[5, 0], [20, 10]]",
        "[[\"5 mm\", 0], [\"L\", \"10 mm\"]]",
        "a plain 0 is 0 in any unit",
    ] {
        assert!(words.contains(wanted), "{wanted} in {words}");
    }
    assert_eq!(
        run(&mut s, "sketch.inspect", json!({"sketch": "S"})),
        before
    );
    // A plain 0 beside lengths is not a mix; nor are plain numbers alone.
    for centers in [
        json!([["5 mm", 0], ["L", 0]]),
        json!([[0, 0], ["L", "0 mm"]]),
        json!([[5, 0], [20, 0]]),
    ] {
        let made = run(
            &mut s,
            "sketch.slot",
            json!({"sketch": "S", "centers": centers, "width": "w"}),
        );
        assert_eq!(made["status"], "ok", "{centers}: {made}");
        assert!(made.get("center").is_some(), "{centers}: {made}");
    }
}

// ----------------------------------------------------------------- polygon

fn polygon_area(n: u32, r: f64) -> f64 {
    let n = f64::from(n);
    n / 2.0 * r * r * (2.0 * PI / n).psin()
}

#[test]
fn a_held_polygon_comes_back_whole() {
    for k in SCALES {
        for tilted in [false, true] {
            // By its radius, five sides: to 0 and below, and a ten-millionth.
            let what = |step: &str| format!("pentagon, {step}, at {k} tilted {tilted}");
            let mut s = session();
            new_document(&mut s, k, tilted);
            set(&mut s, "pr", 10.0 * k);
            let made = run(
                &mut s,
                "sketch.polygon",
                json!({"sketch": "S", "center": ["0 mm", "0 mm"], "sides": 5, "radius": "pr"}),
            );
            assert_eq!(made["status"], "ok", "{made}");
            let depth = 2.0 * k;
            extrude(&mut s, depth);
            let area = polygon_area(5, 10.0) * k * k;
            check(&mut s, Want::Right(area), depth, &what("drawn"));
            for bad in [0.0, -10.0, 1e-7] {
                set(&mut s, "pr", bad * k);
                check(
                    &mut s,
                    Want::Bad(Some(0.0), area * depth),
                    depth,
                    &what(&format!("radius {bad}")),
                );
                set(&mut s, "pr", 10.0 * k);
                check(&mut s, Want::Right(area), depth, &what("radius back"));
            }
            set(&mut s, "pr", 100.0 * k);
            check(&mut s, Want::Right(100.0 * area), depth, &what("x10"));
            set(&mut s, "pr", 1.0 * k);
            check(&mut s, Want::Right(area / 100.0), depth, &what("x0.1"));

            // Across its flats, six sides, turned: to 0 and back.
            let what = |step: &str| format!("hexagon, {step}, at {k} tilted {tilted}");
            let mut s = session();
            new_document(&mut s, k, tilted);
            set(&mut s, "af", 12.0 * k);
            set_angle(&mut s, "ang", 15.0);
            let made = run(
                &mut s,
                "sketch.polygon",
                json!({"sketch": "S", "center": ["-3 mm", "7 mm"], "sides": 6, "acrossFlats": "af", "angle": "ang"}),
            );
            assert_eq!(made["status"], "ok", "{made}");
            extrude(&mut s, depth);
            // Across the flats 12: the radius through the corners 6 / cos 30.
            let radius = 6.0 / (PI / 6.0).pcos();
            let area = polygon_area(6, radius) * k * k;
            check(&mut s, Want::Right(area), depth, &what("drawn"));
            for bad in [0.0, -12.0] {
                set(&mut s, "af", bad * k);
                check(
                    &mut s,
                    Want::Bad(Some(0.0), area * depth),
                    depth,
                    &what(&format!("across {bad}")),
                );
                set(&mut s, "af", 12.0 * k);
                check(&mut s, Want::Right(area), depth, &what("across back"));
            }
            set_angle(&mut s, "ang", 200.0);
            check(&mut s, Want::Right(area), depth, &what("turned 200"));
        }
    }
}

/// A polygon held about a written centre, its sides tied side by side as
/// a free one's are (the review's round three: placed corner by corner,
/// its centre's and its radius's holds did not drive it), at 3, 4, 5, 6
/// and 12 sides at three scales on both planes and at the cap of 250 sides:
/// its radius ten times larger and a tenth, to 0 and below and back, its
/// centre moved far and back, each step the polygon of its closed form
/// with its first corner where the values put it, or a failed sketch
/// with nothing stored.
#[test]
fn a_polygon_held_about_a_written_centre_comes_back_whole() {
    let all = [
        (1e-3, false),
        (1e-3, true),
        (1.0, false),
        (1.0, true),
        (1e3, false),
        (1e3, true),
    ];
    for n in [3_u32, 4, 5, 6, 12, 250] {
        let cases: &[(f64, bool)] = if n == 250 { &all[2..3] } else { &all };
        for &(k, tilted) in cases {
            let what = |step: &str| format!("{n} sides, {step}, at {k} tilted {tilted}");
            let mut s = session();
            new_document(&mut s, k, tilted);
            set(&mut s, "cx", -3.0 * k);
            set(&mut s, "cy", 7.0 * k);
            set(&mut s, "pr", 10.0 * k);
            let made = run(
                &mut s,
                "sketch.polygon",
                json!({"sketch": "S", "center": ["cx", "cy"], "sides": n, "radius": "pr"}),
            );
            assert_eq!(made["status"], "ok", "{made}");
            let depth = 2.0 * k;
            extrude(&mut s, depth);
            let drawn = polygon_area(n, 10.0) * k * k * depth;
            let first = made["points"][0].clone();
            let right = |s: &mut Session, r: f64, cx: f64, cy: f64, step: &str| {
                check(
                    s,
                    Want::Right(polygon_area(n, r) * k * k),
                    depth,
                    &what(step),
                );
                let inspected = run(s, "sketch.inspect", json!({"sketch": "S"}));
                let (x, y) = point_at(&inspected, &first);
                let (wx, wy) = ((cx + r) * k, cy * k);
                let near = 1e-9 * k * (cx.abs() + cy.abs() + r);
                assert!(
                    (x - wx).abs() <= near && (y - wy).abs() <= near,
                    "{}: the first corner at ({x}, {y}), not ({wx}, {wy})",
                    what(step)
                );
            };
            right(&mut s, 10.0, -3.0, 7.0, "drawn");
            for (r, step) in [(100.0, "x10"), (1.0, "x0.1"), (10.0, "back")] {
                set(&mut s, "pr", r * k);
                right(&mut s, r, -3.0, 7.0, step);
            }
            for bad in [0.0, -10.0] {
                set(&mut s, "pr", bad * k);
                check(
                    &mut s,
                    Want::Bad(Some(0.0), drawn),
                    depth,
                    &what(&format!("radius {bad}")),
                );
                set(&mut s, "pr", 10.0 * k);
                right(&mut s, 10.0, -3.0, 7.0, "radius back");
            }
            set(&mut s, "cx", 5000.0 * k);
            set(&mut s, "cy", -3000.0 * k);
            right(&mut s, 10.0, 5000.0, -3000.0, "the centre far away");
            set(&mut s, "cx", -3.0 * k);
            set(&mut s, "cy", 7.0 * k);
            right(&mut s, 10.0, -3.0, 7.0, "the centre back");
        }
    }
}

/// A polygon of 250 sides, the cap, held about a written centre follows
/// its radius ten times larger and a tenth; one side more is refused in
/// words that say what to draw instead.
#[test]
fn a_held_polygon_at_the_cap_follows_its_radius() {
    let mut s = session();
    new_document(&mut s, 1.0, false);
    set(&mut s, "pr", 10.0);
    let made = run(
        &mut s,
        "sketch.polygon",
        json!({"sketch": "S", "center": ["3 mm", "-2 mm"], "sides": 250, "radius": "pr"}),
    );
    assert_eq!(made["status"], "ok", "{}", made["error"]);
    assert_eq!(made["dof"], 0);
    let first = made["points"][0].clone();
    for r in [100.0, 1.0, 10.0] {
        set(&mut s, "pr", r);
        let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
        assert_eq!(inspected["status"], "ok", "{}", inspected["error"]);
        assert_eq!(inspected["dof"], 0);
        let (x, y) = point_at(&inspected, &first);
        assert!(
            (x - (3.0 + r)).abs() <= 1e-9 * r && (y + 2.0).abs() <= 1e-9 * r,
            "radius {r}: the first corner at ({x}, {y})"
        );
    }
    let words = common::refused(
        &mut s,
        "sketch.polygon",
        json!({"sketch": "S", "center": [0, 0], "sides": 251, "radius": 5}),
    );
    for wanted in ["from 3 to 250", "got 251", "a circle", "sketch.pattern"] {
        assert!(words.contains(wanted), "{wanted} in {words}");
    }
}

/// What a held polygon of 100 and of 250 sides (the cap) costs at its
/// worst, for the record (`--release --ignored --nocapture`, on a quiet
/// machine): one regeneration, timed around `variable.set`, of its radius
/// set to 0 (the sketch fails), back, its centre moved 1e4 away, and back;
/// three times each. For the developer's decision on the cap (the
/// coordinator, 2026-12-09).
#[test]
#[ignore = "a measurement in seconds, for the record"]
fn the_time_of_a_held_polygon_at_its_worst() {
    for n in [100_u32, 250] {
        for round in 0..3 {
            let mut s = session();
            new_document(&mut s, 1.0, false);
            set(&mut s, "cx", -3.0);
            set(&mut s, "cy", 7.0);
            set(&mut s, "pr", 10.0);
            let made = s
                .execute(
                    "sketch.polygon",
                    &json!({"sketch": "S", "center": ["cx", "cy"], "sides": n, "radius": "pr"}),
                )
                .unwrap();
            assert_eq!(made["status"], "ok", "{made}");
            s.execute(
                "feature.extrude",
                &json!({"sketch": "S", "distance": 2, "name": "Body"}),
            )
            .unwrap();
            for (name, value, step) in [
                ("pr", 0.0, "radius 0"),
                ("pr", 10.0, "radius back"),
                ("cx", 1e4, "centre 1e4 away"),
                ("cx", -3.0, "centre back"),
            ] {
                let start = std::time::Instant::now();
                s.execute(
                    "variable.set",
                    &json!({"name": name, "expr": format!("{value} mm")}),
                )
                .unwrap();
                let seconds = start.elapsed().as_secs_f64();
                let status = s
                    .execute("sketch.inspect", &json!({"sketch": "S"}))
                    .map(|i| i["status"].clone())
                    .unwrap_or_default();
                println!("TIME {n} sides, round {round}, {step}: {seconds:.3} s, sketch {status}");
            }
        }
    }
}

// ------------------------------------------- the words of values that fail

/// What a person reads when a value takes a held shape where it cannot be
/// drawn: the answer of `variable.set`, `document.check` and the sketch's
/// own error (what the features panel shows). Printed for the record
/// (`--nocapture`); the failures name the variable to change.
#[track_caller]
fn words(s: &mut Session, name: &str, value: f64, what: &str) -> String {
    let answer = run(
        s,
        "variable.set",
        json!({"name": name, "expr": format!("{value} mm")}),
    );
    let check = run(s, "document.check", json!({}));
    let document = run(s, "document.inspect", json!({}));
    let sketch = document["features"]
        .as_array()
        .and_then(|f| f.iter().find(|f| f["name"] == "S"))
        .cloned()
        .unwrap_or_default();
    println!(
        "WORDS {what}, {name} = {value}: sketch {} {}\n  variable.set failed: {}\n  document.check: {}",
        sketch["status"], sketch["error"], answer["failed"], check["problems"]
    );
    sketch["error"].as_str().unwrap_or_default().to_string()
}

#[test]
fn values_that_cannot_be_drawn_fail_naming_their_variable() {
    let mut s = session();
    new_document(&mut s, 1.0, false);
    // At creation, the command's own words.
    let refused = |s: &mut Session, id: &str, params: serde_json::Value| -> String {
        let message = common::error(s, id, params);
        println!("WORDS at creation, {id}: {message}");
        message
    };
    let message = refused(
        &mut s,
        "sketch.slot",
        json!({"sketch": "S", "centers": [[0, 0], [10, 0]], "width": 0}),
    );
    assert!(message.contains("`width` must be more than"), "{message}");
    let message = refused(
        &mut s,
        "sketch.rect",
        json!({"sketch": "S", "center": [0, 0], "size": [40, 20], "radius": 12}),
    );
    assert!(
        message.contains("less than half its shorter side"),
        "{message}"
    );
    let message = refused(
        &mut s,
        "sketch.polygon",
        json!({"sketch": "S", "center": [0, 0], "sides": 5, "radius": 0}),
    );
    assert!(message.contains("`radius` must be more than"), "{message}");

    // After a variable change: the sketch fails naming the variable.
    set(&mut s, "w", 6.0);
    set(&mut s, "rr", 3.0);
    set(&mut s, "pr", 10.0);
    set(&mut s, "L", 20.0);
    set(&mut s, "af", 12.0);
    for (id, params) in [
        (
            "sketch.slot",
            json!({"sketch": "S", "centers": [["0 mm", "0 mm"], ["20 mm", "0 mm"]], "width": "w"}),
        ),
        (
            "sketch.rect",
            json!({"sketch": "S", "center": ["0 mm", "40 mm"], "size": ["40 mm", "20 mm"], "radius": "rr"}),
        ),
        (
            "sketch.polygon",
            json!({"sketch": "S", "center": ["0 mm", "80 mm"], "sides": 5, "radius": "pr"}),
        ),
        (
            "sketch.slot",
            json!({"sketch": "S", "center": ["0 mm", "120 mm"], "length": "L", "angle": "30 deg", "width": "w"}),
        ),
        (
            "sketch.polygon",
            json!({"sketch": "S", "center": ["0 mm", "160 mm"], "sides": 6, "acrossFlats": "af"}),
        ),
    ] {
        let made = run(&mut s, id, params);
        assert_eq!(made["status"], "ok", "{made}");
    }
    for (name, bad, good, words_wanted) in [
        ("w", -6.0, 6.0, ["`w`", "cannot be negative"]),
        ("rr", -3.0, 3.0, ["`rr`", "cannot be negative"]),
        ("rr", 12.0, 3.0, ["`rr`", "the radius of"]),
        ("pr", -10.0, 10.0, ["`pr`", "cannot be negative"]),
        ("af", -12.0, 12.0, ["`af`", "cannot be negative"]),
        ("L", -20.0, 20.0, ["`L`", "cannot be negative"]),
    ] {
        let error = words(&mut s, name, bad, "four held shapes");
        for wanted in words_wanted {
            assert!(error.contains(wanted), "{name} = {bad}: {error}");
        }
        assert!(
            !error.contains("sqrt") && !error.contains("division"),
            "{name} = {bad}: {error}"
        );
        words(&mut s, name, good, "four held shapes, back");
    }
    // Values of 0: a shape of no size, which the sketch draws and no
    // extrusion takes; printed.
    for (name, good) in [
        ("w", 6.0),
        ("rr", 3.0),
        ("pr", 10.0),
        ("L", 20.0),
        ("af", 12.0),
    ] {
        words(&mut s, name, 0.0, "four held shapes");
        words(&mut s, name, good, "four held shapes, back");
    }
    let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
    assert_eq!(inspected["status"], "ok", "{inspected}");
    assert_eq!(inspected["dof"], 0, "{inspected}");
}

/// The words name a horizontal or vertical distance by its direction and
/// print an angle as a person writes it, `30 deg`, not
/// `29.999999999999996 deg` (the review's round two, R2-3).
#[test]
fn the_words_name_the_direction_of_a_distance_and_print_values_short() {
    let mut s = session();
    run(&mut s, "file.new", json!({"units": "mm"}));
    run(&mut s, "sketch.create", json!({"name": "S"}));
    set(&mut s, "d", 10.0);
    set_angle(&mut s, "t", 30.0);
    let a = run(
        &mut s,
        "sketch.point",
        json!({"sketch": "S", "at": ["0 mm", "0 mm"]}),
    );
    let b = run(
        &mut s,
        "sketch.point",
        json!({"sketch": "S", "at": ["10 mm", "3 mm"]}),
    );
    let (a, b) = (&a["entity"], &b["entity"]);
    run(
        &mut s,
        "sketch.constrain",
        json!({"sketch": "S", "type": "distance", "entities": [a, b], "value": "d", "direction": "horizontal"}),
    );
    // Both points held: the distance repeats them at 10, and conflicts
    // with them at 7.
    let error = words(
        &mut s,
        "d",
        7.0,
        "a horizontal distance against held points",
    );
    assert!(
        error.contains("the horizontal distance from") && error.contains("at `d`, now 7 mm"),
        "{error}"
    );
    words(&mut s, "d", 10.0, "a horizontal distance, back");
    // An angle held against a horizontal and a vertical line.
    let h = run(
        &mut s,
        "sketch.line",
        json!({"sketch": "S", "from": [0, 20], "to": [10, 20]}),
    );
    let v = run(
        &mut s,
        "sketch.line",
        json!({"sketch": "S", "from": [20, 20], "to": [20, 30]}),
    );
    let (h, v) = (&h["entity"], &v["entity"]);
    run(
        &mut s,
        "sketch.constrain",
        json!({"sketch": "S", "type": "horizontal", "entities": [h]}),
    );
    run(
        &mut s,
        "sketch.constrain",
        json!({"sketch": "S", "type": "vertical", "entities": [v]}),
    );
    run(
        &mut s,
        "sketch.constrain",
        json!({"sketch": "S", "type": "angle", "entities": [h, v], "value": "t"}),
    );
    let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
    let error = inspected["error"].as_str().unwrap_or_default().to_string();
    println!(
        "WORDS an angle against a vertical: {} {error}",
        inspected["status"]
    );
    assert!(error.contains("at `t`, now 30 deg"), "{inspected}");
    assert!(!error.contains("29.99"), "{error}");
}

// ------------------------------------------------- words of the same review

/// An arc's end given by the id of a point that its `x` and `y` hold is
/// held as an end written with expressions is (R1-6): with the start and
/// the centre held too and not on one circle, the path's error says so in
/// its own words, where the warning said the solver would move the end and
/// the sketch failed on "constraint c8 conflicts".
#[test]
fn an_arc_end_given_by_a_held_point_is_known_to_be_held() {
    let mut s = session();
    run(&mut s, "file.new", json!({"units": "mm"}));
    run(&mut s, "sketch.create", json!({"plane": "xy", "name": "s"}));
    let point = run(
        &mut s,
        "sketch.point",
        json!({"sketch": "s", "at": ["24 mm", "4 mm"]}),
    );
    let path = run(
        &mut s,
        "sketch.path",
        json!({"sketch": "s", "start": ["0 mm", "0 mm"], "segments": [
            {"line": ["20 mm", "0 mm"]}, {"arc": point["entity"], "center": ["20 mm", "5 mm"]}]}),
    );
    assert_eq!(path["status"], "failed", "{path}");
    let error = path["error"].as_str().unwrap();
    assert!(
        error.starts_with(
            "segments[1]: the arc's start (20, 0), its end (24, 4) and its centre (20, 5) are all held"
        ),
        "{error}"
    );
    assert!(path.get("warnings").is_none(), "{path}");

    // The same point free: the solver may move it, and the warning says so.
    let mut s = session();
    run(&mut s, "file.new", json!({"units": "mm"}));
    run(&mut s, "sketch.create", json!({"plane": "xy", "name": "s"}));
    let point = run(
        &mut s,
        "sketch.point",
        json!({"sketch": "s", "at": [24, 4]}),
    );
    let path = run(
        &mut s,
        "sketch.path",
        json!({"sketch": "s", "start": ["0 mm", "0 mm"], "segments": [
            {"line": ["20 mm", "0 mm"]}, {"arc": point["entity"], "center": ["20 mm", "5 mm"]}]}),
    );
    let warning = path["warnings"][0].as_str().unwrap_or_default().to_string();
    assert!(warning.contains("moves only the end"), "{path}");
}

/// A seed of points one of which only construction geometry is built on
/// (a construction line's end) is patterned without a warning (R1-10); a
/// curve of the profile on it still warns.
#[test]
fn a_pattern_of_a_construction_lines_end_does_not_warn() {
    let mut s = session();
    run(&mut s, "file.new", json!({"units": "mm"}));
    run(&mut s, "sketch.create", json!({"name": "S"}));
    run(
        &mut s,
        "sketch.line",
        json!({"sketch": "S", "from": [0, 0], "to": [10, 0], "construction": true}),
    );
    let made = run(
        &mut s,
        "sketch.pattern",
        json!({"sketch": "S", "entities": ["e1"], "count": 3, "step": [0, 5]}),
    );
    assert_eq!(made["status"], "ok", "{made}");
    assert!(made.get("warnings").is_none(), "{made}");
    run(
        &mut s,
        "sketch.circle",
        json!({"sketch": "S", "center": "e2", "radius": 1}),
    );
    let made = run(
        &mut s,
        "sketch.pattern",
        json!({"sketch": "S", "entities": ["e2"], "count": 3, "step": [0, 5]}),
    );
    assert!(made.get("warnings").is_some(), "{made}");
}
