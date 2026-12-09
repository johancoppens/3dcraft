//! Probes of the corner ties (2026-12-09), printing `PROBE` lines and
//! failing nothing: the commands' own ties (handed: a corner keeps the
//! side it was drawn on) and, built by hand from raw sketch commands, the
//! same corners without the handed tie, walked through rectangles turned
//! inside out and round by their variables. Not a test of the gate: read
//! from a Check's log.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;

use craft3d_engine::Session;
use serde_json::{Value, json};
use std::f64::consts::PI;

fn run(s: &mut Session, id: &str, params: Value) -> Value {
    match s.execute(id, &params) {
        Ok(v) => v,
        Err(e) => {
            println!("PROBE REFUSED {id} {params}: {e}");
            Value::Null
        }
    }
}

fn cut(text: &str, n: usize) -> String {
    text.chars().take(n).collect()
}

fn entity(answer: &Value) -> String {
    answer["entity"].as_str().unwrap_or("?").to_string()
}

fn point(s: &mut Session, x: f64, y: f64) -> String {
    entity(&run(
        s,
        "sketch.point",
        json!({"sketch": "S", "at": [x, y]}),
    ))
}

fn line(s: &mut Session, from: &str, to: &str, construction: bool) -> String {
    entity(&run(
        s,
        "sketch.line",
        json!({"sketch": "S", "from": from, "to": to, "construction": construction}),
    ))
}

fn tie(s: &mut Session, kind: &str, entities: &[&str], value: Option<&str>) {
    let mut params = json!({"sketch": "S", "type": kind, "entities": entities});
    if let Some(value) = value {
        params["value"] = json!(value);
    }
    run(s, "sketch.constrain", params);
}

fn set(s: &mut Session, name: &str, value: f64) {
    run(
        s,
        "variable.set",
        json!({"name": name, "expr": format!("{value} mm")}),
    );
}

/// The state in one line: the sketch's status and what the body is
/// against the closed form `area` (depth 1), `None` where nothing can be
/// drawn.
fn state(s: &mut Session, area: Option<f64>, what: &str) {
    let ins = run(s, "sketch.inspect", json!({"sketch": "S"}));
    let doc = run(s, "document.inspect", json!({}));
    let body = doc["bodies"]
        .as_array()
        .and_then(|b| b.iter().find(|b| b["name"] == "Body"))
        .map(|b| (b["volume"].as_f64().unwrap_or(f64::NAN), b["valid"] == true));
    let feature = doc["features"]
        .as_array()
        .and_then(|f| f.iter().find(|f| f["name"] == "Body").cloned())
        .unwrap_or(Value::Null);
    let ok = ins["status"] == "ok";
    let built = feature["status"] == "ok";
    let verdict = match (ok, built, body, area) {
        (true, true, Some((v, true)), Some(a)) if (v - a).abs() <= 1e-9 * a => "RIGHT".to_string(),
        (true, true, Some((v, valid)), Some(a)) => format!("WRONG body {v} valid {valid} for {a}"),
        (true, true, Some((v, valid)), None) => format!("WRONG body {v} valid {valid} for nothing"),
        (true, _, _, Some(_)) => "SKETCH-OK-NO-BODY (drawable)".to_string(),
        (true, _, _, None) => "SKETCH-OK-NO-BODY".to_string(),
        (false, _, _, Some(_)) => "FAILED (drawable)".to_string(),
        (false, _, _, None) => "FAILED".to_string(),
    };
    let mut words = String::new();
    if !ok {
        words = format!(" :: {}", cut(ins["error"].as_str().unwrap_or(""), 600));
    } else if !built {
        words = format!(
            " :: extrude {}",
            cut(feature["error"].as_str().unwrap_or(""), 200)
        );
    }
    let redundant = ins
        .get("redundant")
        .map(|r| format!(" redundant {r}"))
        .unwrap_or_default();
    println!(
        "PROBE {what}: {verdict} dof {}{redundant}{words}",
        ins["dof"]
    );
}

fn new_document(s: &mut Session) {
    run(s, "file.new", json!({"units": "mm"}));
    for (name, value) in [("w", 40.0), ("h", 20.0), ("d", 3.0), ("e", 5.0), ("r", 3.0)] {
        set(s, name, value);
    }
    run(s, "sketch.create", json!({"name": "S"}));
}

fn extrude(s: &mut Session) {
    run(
        s,
        "feature.extrude",
        json!({"sketch": "S", "distance": 1, "name": "Body"}),
    );
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Corner {
    Chamfer,
    Fillet,
}

/// A rectangle from (0, 0) to (w, h) with its corner at (w, 0) cut or
/// rounded, built by hand with the two ties that order each cut on its
/// line and nothing handed.
fn by_hand(s: &mut Session, corner: Corner) {
    new_document(s);
    let a = point(s, 0.0, 0.0);
    let b = point(s, 40.0, 20.0);
    let dd = point(s, 0.0, 20.0);
    let p = point(s, 40.0, 0.0);
    let (t1, t2) = match corner {
        Corner::Chamfer => (point(s, 37.0, 0.0), point(s, 40.0, 5.0)),
        Corner::Fillet => (point(s, 37.0, 0.0), point(s, 40.0, 3.0)),
    };
    let bottom = line(s, &a, &t1, false);
    let right = line(s, &t2, &b, false);
    let top = line(s, &b, &dd, false);
    let left = line(s, &dd, &a, false);
    tie(s, "x", &[&a], Some("0 mm"));
    tie(s, "y", &[&a], Some("0 mm"));
    tie(s, "x", &[&b], Some("w"));
    tie(s, "y", &[&b], Some("h"));
    tie(s, "horizontal", &[&bottom], None);
    tie(s, "vertical", &[&right], None);
    tie(s, "horizontal", &[&top], None);
    tie(s, "vertical", &[&left], None);
    let k1 = line(s, &t1, &p, true);
    let k2 = line(s, &p, &t2, true);
    tie(s, "angle", &[&bottom, &k1], Some("0 deg"));
    tie(s, "angle", &[&right, &k2], Some("0 deg"));
    match corner {
        Corner::Chamfer => {
            line(s, &t1, &t2, false);
            tie(s, "distance", &[&p, &t1], Some("d"));
            tie(s, "distance", &[&p, &t2], Some("e"));
        }
        Corner::Fillet => {
            let c = point(s, 37.0, 3.0);
            let arc = entity(&run(
                s,
                "sketch.arc",
                json!({"sketch": "S", "center": c, "start": t1, "end": t2}),
            ));
            tie(s, "equal", &[&k1, &k2], None);
            tie(s, "tangent", &[&bottom, &arc], None);
            tie(s, "radius", &[&arc], Some("r"));
        }
    }
    extrude(s);
}

/// The same corner by the commands.
fn by_command(s: &mut Session, corner: Corner) {
    new_document(s);
    run(
        s,
        "sketch.rect",
        json!({"sketch": "S", "from": ["0 mm", "0 mm"], "to": ["w", "h"]}),
    );
    match corner {
        Corner::Chamfer => run(
            s,
            "sketch.chamfer",
            json!({"sketch": "S", "corners": ["e3"], "distance": "d", "second": "e"}),
        ),
        Corner::Fillet => run(
            s,
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e3"], "radius": "r"}),
        ),
    };
    extrude(s);
}

/// The area of the rectangle `w` by `h` with its one corner cut by 3 and
/// 5 or rounded by 3, where that can be drawn.
fn area(corner: Corner, w: f64, h: f64) -> Option<f64> {
    let (w, h) = (w.abs(), h.abs());
    match corner {
        Corner::Chamfer => (w > 3.0 && h > 5.0).then_some(w * h - 7.5),
        Corner::Fillet => (w > 3.0 && h > 3.0).then_some(w * h - (1.0 - PI / 4.0) * 9.0),
    }
}

const WALKS: &[(&str, &[(f64, f64)])] = &[
    (
        "w jumps",
        &[(-40.0, 20.0), (40.0, 20.0), (-40.0, 20.0), (40.0, 20.0)],
    ),
    (
        "w creeps",
        &[
            (10.0, 20.0),
            (4.0, 20.0),
            (3.5, 20.0),
            (3.0, 20.0),
            (2.0, 20.0),
            (0.0, 20.0),
            (-2.0, 20.0),
            (-3.5, 20.0),
            (-4.0, 20.0),
            (-10.0, 20.0),
            (-40.0, 20.0),
            (-10.0, 20.0),
            (-4.0, 20.0),
            (-3.5, 20.0),
            (-2.0, 20.0),
            (0.0, 20.0),
            (2.0, 20.0),
            (3.5, 20.0),
            (4.0, 20.0),
            (10.0, 20.0),
            (40.0, 20.0),
        ],
    ),
    (
        "h jumps and creeps",
        &[
            (40.0, -20.0),
            (40.0, 20.0),
            (40.0, 6.0),
            (40.0, 4.0),
            (40.0, 0.0),
            (40.0, -4.0),
            (40.0, -6.0),
            (40.0, -20.0),
            (40.0, 20.0),
        ],
    ),
    (
        "turned round by both",
        &[
            (-40.0, 20.0),
            (-40.0, -20.0),
            (-4.0, -20.0),
            (2.0, -20.0),
            (40.0, -20.0),
            (40.0, 20.0),
            (-40.0, -20.0),
            (40.0, 20.0),
        ],
    ),
    (
        "turned round, creeping back",
        &[
            (40.0, -20.0),
            (-40.0, -20.0),
            (-10.0, -20.0),
            (-10.0, -6.0),
            (-10.0, 6.0),
            (10.0, 6.0),
            (40.0, 20.0),
        ],
    ),
    (
        "ten times and a tenth",
        &[
            (400.0, 20.0),
            (400.0, 200.0),
            (4.0, 200.0),
            (4.0, 2.0),
            (40.0, 2.0),
            (40.0, 20.0),
        ],
    ),
];

#[test]
fn probe_corner_ties_by_hand_and_by_command() {
    for corner in [Corner::Chamfer, Corner::Fillet] {
        for (name, how) in [("handed command", true), ("unhanded by hand", false)] {
            for (walk, states) in WALKS {
                let mut s = common::session();
                if how {
                    by_command(&mut s, corner);
                } else {
                    by_hand(&mut s, corner);
                }
                state(
                    &mut s,
                    area(corner, 40.0, 20.0),
                    &format!("{corner:?} {name} / {walk} / drawn"),
                );
                let (mut w, mut h) = (40.0, 20.0);
                for &(nw, nh) in *states {
                    // One variable at a time, as a person changes them.
                    if (nw - w).abs() > 0.0 {
                        w = nw;
                        set(&mut s, "w", w);
                        if (nh - h).abs() > 0.0 {
                            let mirrored = (w < 0.0) != (h < 0.0);
                            let want = if how && mirrored {
                                None
                            } else {
                                area(corner, w, h)
                            };
                            state(
                                &mut s,
                                want,
                                &format!("{corner:?} {name} / {walk} / w {w} h {h} (between)"),
                            );
                        }
                    }
                    if (nh - h).abs() > 0.0 {
                        h = nh;
                        set(&mut s, "h", h);
                    }
                    let mirrored = (w < 0.0) != (h < 0.0);
                    // A corner by the commands keeps the side it was drawn
                    // on: turned inside out it cannot be drawn.
                    let want = if how && mirrored {
                        None
                    } else {
                        area(corner, w, h)
                    };
                    state(
                        &mut s,
                        want,
                        &format!("{corner:?} {name} / {walk} / w {w} h {h}"),
                    );
                }
                // Saved where the walk ended and opened again: the same.
                let _ = s.regeneration_matches_a_full_one();
            }
        }
    }
}

/// The words of the failures a person meets, in full.
#[test]
fn probe_the_words() {
    for (corner, changes) in [
        (
            Corner::Fillet,
            vec![
                ("r", 0.0),
                ("r", 12.0),
                ("r", -3.0),
                ("r", 3.0),
                ("w", 2.0),
                ("w", -40.0),
                ("w", 40.0),
                ("h", 3.0),
                ("h", 20.0),
            ],
        ),
        (
            Corner::Chamfer,
            vec![
                ("d", 0.0),
                ("d", 50.0),
                ("d", -3.0),
                ("d", 3.0),
                ("e", 0.0),
                ("e", 30.0),
                ("e", 5.0),
                ("w", 2.0),
                ("w", -40.0),
                ("w", 40.0),
            ],
        ),
    ] {
        let mut s = common::session();
        by_command(&mut s, corner);
        for (name, value) in changes {
            let answer = run(
                &mut s,
                "variable.set",
                json!({"name": name, "expr": format!("{value} mm")}),
            );
            let ins = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
            println!(
                "PROBE WORDS {corner:?} {name} = {value}: status {} :: {} :: set answered failed {}",
                ins["status"],
                ins["error"].as_str().unwrap_or(""),
                answer.get("failed").unwrap_or(&Value::Null)
            );
        }
    }
}

/// Many corners in one call: whether the sketch still follows a variable
/// (the solver's work limit), and how long it takes.
#[test]
fn probe_many_corners() {
    for sides in [50_u32, 100, 250] {
        let mut s = common::session();
        run(&mut s, "file.new", json!({"units": "mm"}));
        set(&mut s, "pr", 100.0);
        set(&mut s, "rr", 1.0);
        run(&mut s, "sketch.create", json!({"name": "S"}));
        let started = std::time::Instant::now();
        let polygon = run(
            &mut s,
            "sketch.polygon",
            json!({"sketch": "S", "center": ["0 mm", "0 mm"], "sides": sides, "radius": "pr"}),
        );
        let drawn = started.elapsed();
        let corners = polygon["points"].clone();
        let started = std::time::Instant::now();
        let rounded = run(
            &mut s,
            "sketch.fillet",
            json!({"sketch": "S", "corners": corners, "radius": "rr"}),
        );
        let filleted = started.elapsed();
        println!(
            "PROBE MANY {sides} corners: polygon {} in {drawn:?}; fillet status {} dof {} in {filleted:?} :: {}",
            polygon["status"],
            rounded["status"],
            rounded["dof"],
            cut(rounded["error"].as_str().unwrap_or(""), 200)
        );
        for (name, value) in [
            ("pr", 200.0),
            ("rr", 2.0),
            ("rr", 0.0),
            ("rr", 1.0),
            ("pr", 100.0),
        ] {
            let started = std::time::Instant::now();
            set(&mut s, name, value);
            let ins = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
            println!(
                "PROBE MANY {sides} corners: {name} = {value}: status {} in {:?} :: {}",
                ins["status"],
                started.elapsed(),
                cut(ins["error"].as_str().unwrap_or(""), 300)
            );
        }
    }
}
