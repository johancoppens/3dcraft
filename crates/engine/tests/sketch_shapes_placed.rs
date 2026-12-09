//! Shapes placed outright edited by their own holds (the review of
//! 2026-12-08, round two, R2-1). A slot held by two written centres and a
//! polygon held about a written centre hold each point at a place written
//! from the values they were drawn with; their width, radius and centres
//! are holds of their own. A new value for one of those holds alone, or a
//! drag of one of their points, answered ok and changed nothing (a slot
//! 6 wide beside "diameter 9"), or would pull one point off the shape.
//! Now `sketch.edit` refuses each in words that name what to change, and
//! the document is left as it was; the signed shapes beside them, and
//! holds that only share a value with them, edit as before.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;

use common::checked::{run, session};
use craft3d_engine::Session;
use serde_json::{Value, json};

/// A sketch `S` with, in this order: a slot by two written centres
/// (`x1`, `y1` to `x2`, `y1`, width `w`); a hexagon about a written centre
/// (`cx`, `cy`, radius `pr`); a hexagon across its flats `af` about
/// (`cx`, `cy + 40 mm`); a slot by its middle (`0 mm`, `-40 mm`), length
/// `L`, width `w`, signed; a circle of radius 2 about a point written at
/// `cx`, `cy` like the first hexagon's centre. Their answers, in order.
fn drawn(s: &mut Session) -> Vec<Value> {
    run(s, "file.new", json!({"units": "mm"}));
    for (name, value) in [
        ("x1", "0 mm"),
        ("y1", "0 mm"),
        ("x2", "20 mm"),
        ("w", "6 mm"),
        ("cx", "60 mm"),
        ("cy", "0 mm"),
        ("pr", "10 mm"),
        ("af", "12 mm"),
        ("L", "20 mm"),
    ] {
        run(s, "variable.set", json!({"name": name, "expr": value}));
    }
    run(s, "sketch.create", json!({"name": "S"}));
    let mut made = Vec::new();
    for (id, params) in [
        (
            "sketch.slot",
            json!({"sketch": "S", "centers": [["x1", "y1"], ["x2", "y1"]], "width": "w"}),
        ),
        (
            "sketch.polygon",
            json!({"sketch": "S", "center": ["cx", "cy"], "sides": 6, "radius": "pr"}),
        ),
        (
            "sketch.polygon",
            json!({"sketch": "S", "center": ["cx", "cy + 40 mm"], "sides": 6, "acrossFlats": "af"}),
        ),
        (
            "sketch.slot",
            json!({"sketch": "S", "center": ["0 mm", "-40 mm"], "length": "L", "width": "w"}),
        ),
        (
            "sketch.circle",
            json!({"sketch": "S", "center": ["cx", "cy"], "radius": 2}),
        ),
    ] {
        let answer = run(s, id, params);
        assert_eq!(answer["status"], "ok", "{answer}");
        made.push(answer);
    }
    made
}

fn inspect(s: &mut Session) -> Value {
    run(s, "sketch.inspect", json!({"sketch": "S"}))
}

/// The id of the constraint of `kind` on `entities` whose value is
/// `value` (any value when `None`).
fn constraint(ins: &Value, kind: &str, entities: &Value, value: Option<&str>) -> String {
    ins["constraints"]
        .as_array()
        .unwrap()
        .iter()
        .find(|c| {
            c["type"] == kind && &c["entities"] == entities && value.is_none_or(|v| c["value"] == v)
        })
        .unwrap_or_else(|| panic!("no {kind} on {entities} at {value:?} in {ins}"))["id"]
        .as_str()
        .unwrap()
        .to_string()
}

/// `sketch.edit` with `params` refused, the document as it was; the
/// refusal's words.
#[track_caller]
fn refused(s: &mut Session, params: Value) -> String {
    let before = inspect(s);
    let error = match s.execute("sketch.edit", &params) {
        Ok(answer) => panic!("not refused: {params}: {answer}"),
        Err(error) => error.to_string(),
    };
    println!("REFUSED {params}: {error}");
    assert_eq!(inspect(s), before, "{params}");
    error
}

#[track_caller]
fn says(error: &str, words: &[&str]) {
    for w in words {
        assert!(error.contains(w), "{w} in: {error}");
    }
}

#[test]
fn the_width_of_a_slot_placed_by_its_centres_is_refused_naming_its_variable() {
    let mut s = session();
    let made = drawn(&mut s);
    let ins = inspect(&mut s);
    // The width's circle, drawn last.
    let circle = made[0]["construction"].as_array().unwrap().last().unwrap();
    let width = constraint(&ins, "diameter", &json!([circle]), Some("w"));
    let error = refused(
        &mut s,
        json!({"sketch": "S", "constraint": width, "value": "1.5 * w"}),
    );
    says(
        &error,
        &[
            &format!("{width} holds the diameter of {}", circle.as_str().unwrap()),
            "placed outright",
            "written from `w`",
            "change `w` with variable.set",
            "draw it again",
        ],
    );
    // The same value again is no change, and taken.
    let answer = run(
        &mut s,
        "sketch.edit",
        json!({"sketch": "S", "constraint": width, "value": "w"}),
    );
    assert_eq!(answer["status"], "ok", "{answer}");
    // And `w` moves the slot, as the words say.
    let before = inspect(&mut s);
    run(&mut s, "variable.set", json!({"name": "w", "expr": "9 mm"}));
    let after = inspect(&mut s);
    assert_eq!(after["status"], "ok", "{after}");
    assert_ne!(after["entities"], before["entities"]);
}

#[test]
fn the_size_of_a_polygon_placed_about_its_centre_is_refused_naming_its_variable() {
    let mut s = session();
    let made = drawn(&mut s);
    let ins = inspect(&mut s);
    // By its radius.
    let circle = &made[1]["construction"][0];
    let radius = constraint(&ins, "radius", &json!([circle]), Some("pr"));
    let error = refused(
        &mut s,
        json!({"sketch": "S", "constraint": radius, "value": "1.5 * pr"}),
    );
    says(
        &error,
        &[
            &format!("{radius} holds the radius of {}", circle.as_str().unwrap()),
            "written from `pr`",
            "change `pr` with variable.set",
        ],
    );
    // Across its flats: the inner circle's diameter, and the outer
    // circle's radius worked out from it.
    let construction = made[2]["construction"].as_array().unwrap();
    let inner = &construction[2];
    let across = constraint(&ins, "diameter", &json!([inner]), Some("af"));
    let error = refused(
        &mut s,
        json!({"sketch": "S", "constraint": across, "value": "15 mm"}),
    );
    says(
        &error,
        &["holds the diameter of", "change `af` with variable.set"],
    );
    let outer = &construction[0];
    let radius = constraint(&ins, "radius", &json!([outer]), None);
    let error = refused(
        &mut s,
        json!({"sketch": "S", "constraint": radius, "value": "9 mm"}),
    );
    says(
        &error,
        &["holds the radius of", "change `af` with variable.set"],
    );
}

#[test]
fn a_centre_of_a_placed_shape_is_refused_by_its_holds() {
    let mut s = session();
    let made = drawn(&mut s);
    let ins = inspect(&mut s);
    for (centre, axis, value, variable) in [
        (&made[0]["centers"][0], "x", "x1", "`x1`"),
        (&made[0]["centers"][1], "x", "x2", "`x2`"),
        (&made[0]["centers"][1], "y", "y1", "`y1`"),
        (&made[1]["center"], "x", "cx", "`cx`"),
        (&made[2]["center"], "y", "cy + 40 mm", "`cy`"),
    ] {
        let id = constraint(&ins, axis, &json!([centre]), Some(value));
        let error = refused(
            &mut s,
            json!({"sketch": "S", "constraint": id, "value": format!("({value}) + 3 mm")}),
        );
        says(
            &error,
            &[
                &format!("holds the {axis} of {}, a centre", centre.as_str().unwrap()),
                "would move",
                &format!("change {variable} with variable.set"),
            ],
        );
    }
}

#[test]
fn a_point_of_a_placed_shape_is_refused_by_its_holds() {
    let mut s = session();
    let made = drawn(&mut s);
    let ins = inspect(&mut s);
    for (shape, centre, variables) in [
        (&made[0], &made[0]["centers"][0], ["`x1`", "`w`"]),
        (&made[1], &made[1]["center"], ["`cx`", "`pr`"]),
    ] {
        let point = &shape["points"][0];
        for axis in ["x", "y"] {
            let id = constraint(&ins, axis, &json!([point]), None);
            let error = refused(
                &mut s,
                json!({"sketch": "S", "constraint": id, "value": "3 mm"}),
            );
            says(
                &error,
                &[
                    &format!(
                        "holds the {axis} of {}, a point of a shape placed outright about {}",
                        point.as_str().unwrap(),
                        centre.as_str().unwrap()
                    ),
                    "off its shape",
                ],
            );
            if axis == "x" {
                says(&error, &variables);
            }
        }
    }
}

#[test]
fn a_drag_of_a_point_of_a_placed_shape_is_refused() {
    let mut s = session();
    let made = drawn(&mut s);
    for (point, words) in [
        (&made[0]["centers"][0], ["a centre", "change `x1`, `y1`"]),
        (&made[1]["center"], ["a centre", "change `cx`, `cy`"]),
        (&made[0]["points"][2], ["a point", "`w`"]),
        (&made[1]["points"][3], ["a point", "`pr`"]),
    ] {
        let error = refused(
            &mut s,
            json!({"sketch": "S", "entity": point, "at": [50, 50]}),
        );
        says(&error, &["a drag would not move it"]);
        says(&error, &words);
    }
}

#[test]
fn holds_beside_a_placed_shape_that_share_its_values_edit_as_before() {
    let mut s = session();
    let made = drawn(&mut s);
    let ins = inspect(&mut s);
    // The signed slot drawn with the same `w`: its width, the diameter
    // of its first end, follows an edit.
    let arc = &made[3]["arcs"][0];
    let width = constraint(&ins, "diameter", &json!([arc]), Some("w"));
    let before = inspect(&mut s);
    let answer = run(
        &mut s,
        "sketch.edit",
        json!({"sketch": "S", "constraint": width, "value": "1.5 * w"}),
    );
    assert_eq!(answer["status"], "ok", "{answer}");
    assert_ne!(inspect(&mut s)["entities"], before["entities"]);
    // A circle about a point written at the hexagon's centre, not joined
    // to it: its centre moves.
    let centre = &made[4]["center"];
    let x = constraint(&ins, "x", &json!([centre]), Some("cx"));
    let answer = run(
        &mut s,
        "sketch.edit",
        json!({"sketch": "S", "constraint": x, "value": "cx + 5 mm"}),
    );
    assert_eq!(answer["status"], "ok", "{answer}");
    run(
        &mut s,
        "sketch.edit",
        json!({"sketch": "S", "entity": centre, "at": [10, 10]}),
    );
    // A slot by its middle is not placed: its middle's hold moves it.
    let middle = &made[3]["center"];
    let y = constraint(&ins, "y", &json!([middle]), None);
    let before = inspect(&mut s);
    let answer = run(
        &mut s,
        "sketch.edit",
        json!({"sketch": "S", "constraint": y, "value": "-50 mm"}),
    );
    assert_eq!(answer["status"], "ok", "{answer}");
    assert_ne!(inspect(&mut s)["entities"], before["entities"]);
}

#[test]
fn a_placed_slot_of_plain_numbers_is_refused_naming_a_new_drawing() {
    let mut s = session();
    run(&mut s, "file.new", json!({"units": "mm"}));
    run(&mut s, "sketch.create", json!({"name": "S"}));
    let made = run(
        &mut s,
        "sketch.slot",
        json!({"sketch": "S", "centers": [["0 mm", "0 mm"], ["20 mm", "5 mm"]], "width": 6}),
    );
    assert_eq!(made["status"], "ok", "{made}");
    let ins = inspect(&mut s);
    let circle = made["construction"].as_array().unwrap().last().unwrap();
    let width = constraint(&ins, "diameter", &json!([circle]), None);
    let error = refused(
        &mut s,
        json!({"sketch": "S", "constraint": width, "value": "9"}),
    );
    says(
        &error,
        &[
            "holds the diameter of",
            "delete the shape and draw it again with the new value",
        ],
    );
}
