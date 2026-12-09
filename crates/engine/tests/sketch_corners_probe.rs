//! Probes of the corner ties (2026-12-09), printing `PROBE` lines and
//! failing nothing: the commands' own ties (handed: a corner keeps the
//! side it was drawn on) and, built by hand from raw sketch commands, the
//! same corners without the handed tie, walked through rectangles turned
//! inside out and round by their variables. Not a test of the gate: read
//! from a Check's log.

#![allow(
    clippy::all,
    clippy::type_complexity,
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

/// Many corners on one sketch, 50 a call: whether the sketch still follows
/// its variables (the solver's work limit), and how long it takes.
#[test]
fn probe_many_corners() {
    for sides in [25_usize, 50, 60, 75, 100, 150] {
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
        let corners = polygon["points"].as_array().cloned().unwrap_or_default();
        println!(
            "PROBE MANY {sides} corners: polygon {} in {drawn:?}",
            polygon["status"]
        );
        for (call, chunk) in corners.chunks(50).enumerate() {
            let started = std::time::Instant::now();
            let rounded = run(
                &mut s,
                "sketch.fillet",
                json!({"sketch": "S", "corners": chunk, "radius": "rr"}),
            );
            println!(
                "PROBE MANY {sides} corners: call {call} of {} corners: status {} dof {} in {:?} :: {}",
                chunk.len(),
                rounded["status"],
                rounded["dof"],
                started.elapsed(),
                cut(rounded["error"].as_str().unwrap_or(""), 200)
            );
        }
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

/// A closed polygon through the held points `at`, its corner at the
/// second of them rounded by hand by `r`: the cuts and the centre drawn at
/// `drawn`, each line tied to its cut, a radius line a quarter turn from
/// the first tie, and then by `variant`: `E` the two ties equal, `S` the
/// cuts symmetric about the line from the corner point to the centre, `W`
/// the chord a signed quarter turn from that line. Its cuts and centre.
fn rounded_by_hand(
    s: &mut Session,
    at: &[(&str, &str)],
    drawn: [(f64, f64); 3],
    variant: u8,
) -> [String; 3] {
    let points: Vec<String> = at
        .iter()
        .map(|(x, y)| {
            entity(&run(
                s,
                "sketch.point",
                json!({"sketch": "S", "at": [x, y]}),
            ))
        })
        .collect();
    let [t1, t2, centre] = drawn.map(|(x, y)| point(s, x, y));
    let l1 = line(s, &points[0], &t1, false);
    let l2 = line(s, &t2, &points[2], false);
    for i in 2..points.len() {
        line(s, &points[i], &points[(i + 1) % points.len()], false);
    }
    let arc = entity(&run(
        s,
        "sketch.arc",
        json!({"sketch": "S", "center": centre, "start": t1, "end": t2}),
    ));
    let k1 = line(s, &t1, &points[1], true);
    let k2 = line(s, &points[1], &t2, true);
    tie(s, "angle", &[&l1, &k1], Some("0 deg"));
    tie(s, "angle", &[&l2, &k2], Some("0 deg"));
    let spoke = line(s, &t1, &centre, true);
    tie(s, "angle", &[&k1, &spoke], Some("90 deg"));
    match variant {
        b'E' => tie(s, "equal", &[&k1, &k2], None),
        b'T' => {
            let second = line(s, &t2, &centre, true);
            tie(s, "angle", &[&k2, &second], Some("90 deg"));
        }
        b'S' => {
            let bisector = line(s, &points[1], &centre, true);
            tie(s, "symmetric", &[&t1, &t2, &bisector], None);
        }
        _ => {
            let chord = line(s, &t1, &t2, true);
            let bisector = line(s, &points[1], &centre, true);
            tie(s, "angle", &[&chord, &bisector], Some("90 deg"));
        }
    }
    tie(s, "radius", &[&arc], Some("r"));
    [t1, t2, centre]
}

/// The rectangle tilted 30 degrees, written by its coordinates, its corner
/// at the end of its first side rounded by hand by 3.
fn tilted_by_hand(s: &mut Session, variant: u8) -> [String; 3] {
    let (c, sn) = (0.866_025_403_784_438_6_f64, 0.5_f64);
    rounded_by_hand(
        s,
        &[
            ("0 mm", "0 mm"),
            ("w * cos(30 deg)", "w * sin(30 deg)"),
            (
                "w * cos(30 deg) - h * sin(30 deg)",
                "w * sin(30 deg) + h * cos(30 deg)",
            ),
            ("-h * sin(30 deg)", "h * cos(30 deg)"),
        ],
        [
            (37.0 * c, 37.0 * sn),
            (40.0 * c - 3.0 * sn, 40.0 * sn + 3.0 * c),
            (37.0 * c - 3.0 * sn, 37.0 * sn + 3.0 * c),
        ],
        variant,
    )
}

/// The triangle (L cos t, L sin t), (0, 0), (L, 0), drawn at t = 60 deg
/// and L = 20: its corner of angle t at the origin rounded by hand by 3.
fn triangle_by_hand(s: &mut Session, variant: u8) -> [String; 3] {
    let d = 3.0 * 3.0_f64.sqrt();
    rounded_by_hand(
        s,
        &[
            ("L * cos(t)", "L * sin(t)"),
            ("0 mm", "0 mm"),
            ("L", "0 mm"),
        ],
        [(d * 0.5, d * 3.0_f64.sqrt() / 2.0), (d, 0.0), (d, 3.0)],
        variant,
    )
}

/// The rounded corner of angle t at and beside no corner at all (t = 0):
/// for the command's ties (`C`), the same by hand (`E`) and two candidates
/// (`S`, `W`), each angle reached by a jump from the drawn corner, by
/// small steps from it, and coming back out of 0: the sketch's status,
/// whether the corner is whole or collapsed (its cuts on one place), the
/// extrusion's status and volume against the sharp sliver's and the
/// rounded sliver's closed forms; then t back at 60 degrees: the corner as
/// drawn, or not.
#[test]
fn probe_collapse() {
    const HAIRS: &[&str] = &[
        "0",
        "0.000000001",
        "0.000001",
        "0.0001",
        "0.001",
        "0.01",
        "-0.000000001",
        "-0.000001",
        "-0.0001",
        "-0.001",
        "-0.01",
    ];
    const WAYS: &[(&str, &[&str])] = &[
        ("a jump", &[]),
        (
            "small steps",
            &["30 deg", "20 deg", "18 deg", "10 deg", "5 deg", "1 deg"],
        ),
        ("out of 0", &["0 deg"]),
    ];
    let (len, r) = (20.0_f64, 3.0_f64);
    let places = |ins: &Value, ids: &[String; 3]| -> Vec<(f64, f64)> {
        ids.iter()
            .map(|id| {
                ins["entities"]
                    .as_array()
                    .and_then(|e| e.iter().find(|e| e["id"] == id.as_str()))
                    .map_or((f64::NAN, f64::NAN), |e| {
                        (
                            e["x"].as_f64().unwrap_or(f64::NAN),
                            e["y"].as_f64().unwrap_or(f64::NAN),
                        )
                    })
            })
            .collect()
    };
    let body = |s: &mut Session| -> (String, Option<f64>, bool) {
        let doc = run(s, "document.inspect", json!({}));
        let feature = doc["features"]
            .as_array()
            .and_then(|f| f.iter().find(|f| f["name"] == "Body").cloned())
            .unwrap_or(Value::Null);
        let found = doc["bodies"]
            .as_array()
            .and_then(|b| b.iter().find(|b| b["name"] == "Body").cloned());
        let status = if feature["status"] == "ok" {
            "ok".to_string()
        } else {
            format!(
                "failed ({})",
                cut(feature["error"].as_str().unwrap_or(""), 160)
            )
        };
        (
            status,
            found.as_ref().and_then(|b| b["volume"].as_f64()),
            found.is_some_and(|b| b["valid"] == true),
        )
    };
    for variant in [b'C', b'E', b'S', b'W'] {
        let name = variant as char;
        for (way, steps) in WAYS {
            for hair in HAIRS {
                let mut s = common::session();
                new_document(&mut s);
                for (var, expr) in [("t", "60 deg"), ("L", "20 mm")] {
                    run(&mut s, "variable.set", json!({"name": var, "expr": expr}));
                }
                let ids = if variant == b'C' {
                    run(
                        &mut s,
                        "sketch.polyline",
                        json!({"sketch": "S", "closed": true,
                            "points": [["0 mm", "0 mm"], ["L", "0 mm"], ["L * cos(t)", "L * sin(t)"]]}),
                    );
                    let made = run(
                        &mut s,
                        "sketch.fillet",
                        json!({"sketch": "S", "corners": ["e1"], "radius": "r"}),
                    );
                    let id = |v: &Value| v.as_str().unwrap_or("?").to_string();
                    // The first line of the corner at e1 is the one that
                    // ends there, from (L cos t, L sin t).
                    [
                        id(&made["points"][0][0]),
                        id(&made["points"][0][1]),
                        id(&made["centers"][0]),
                    ]
                } else {
                    triangle_by_hand(&mut s, variant)
                };
                extrude(&mut s);
                let drawn = places(&run(&mut s, "sketch.inspect", json!({"sketch": "S"})), &ids);
                for step in *steps {
                    run(&mut s, "variable.set", json!({"name": "t", "expr": step}));
                }
                let expr = format!("{hair} rad");
                run(&mut s, "variable.set", json!({"name": "t", "expr": expr}));
                let t: f64 = hair.parse().unwrap_or(f64::NAN);
                let ins = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
                let at = places(&ins, &ids);
                let apart = (at[0].0 - at[1].0).hypot(at[0].1 - at[1].1);
                let corner = if ins["status"] != "ok" {
                    "not solved".to_string()
                } else if apart < 1e-6 {
                    format!("COLLAPSED (cuts {apart:.3e} apart)")
                } else {
                    format!(
                        "whole (cuts {apart:.6} apart, {:.6} for the arc)",
                        2.0 * r * (t / 2.0).cos()
                    )
                };
                let (built, volume, valid) = body(&mut s);
                let sharp = len * len * t.sin() / 2.0;
                let fits = r / (t / 2.0).tan() < len && t > 0.0;
                let rounded = sharp - r * r * (1.0 / (t / 2.0).tan() - (PI - t) / 2.0);
                println!(
                    "PROBE COLLAPSE {name} by {way} to t = {hair} rad: sketch {} dof {}; corner {corner}; body {built} volume {volume:?} valid {valid}; closed forms: sharp sliver {sharp:.6e}, rounded {}; words: {}",
                    ins["status"],
                    ins["dof"],
                    if fits {
                        format!("{rounded:.6e}")
                    } else {
                        "none (the radius does not fit)".to_string()
                    },
                    cut(ins["error"].as_str().unwrap_or(""), 400)
                );
                run(
                    &mut s,
                    "variable.set",
                    json!({"name": "t", "expr": "60 deg"}),
                );
                let ins = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
                let back = places(&ins, &ids);
                let same = back
                    .iter()
                    .zip(&drawn)
                    .all(|(a, b)| (a.0 - b.0).hypot(a.1 - b.1) < 1e-6);
                let (built, volume, valid) = body(&mut s);
                println!(
                    "PROBE COLLAPSE {name} by {way} to t = {hair} rad, then t = 60 deg: sketch {}; {}; body {built} volume {volume:?} valid {valid}",
                    ins["status"],
                    if ins["status"] == "ok" && same {
                        "BACK"
                    } else {
                        "NOT BACK"
                    }
                );
            }
        }
    }
}

/// The corner of angle t all but flat (t toward 180 degrees, where the
/// arc and its ties shrink to nothing), reached by a jump from 60 degrees,
/// and from there t back at 60 degrees in one step, and by way of 120
/// degrees: for the command's fillet (`C`), the same by hand (`E`), two
/// radius lines by hand (`T`) and the command's cut by one distance
/// (`K`).
#[test]
fn probe_flat() {
    let places = |ins: &Value| -> Vec<(String, f64, f64)> {
        ins["entities"]
            .as_array()
            .map(|e| {
                e.iter()
                    .filter(|e| e["type"] == "point")
                    .map(|e| {
                        (
                            e["id"].as_str().unwrap_or("?").to_string(),
                            e["x"].as_f64().unwrap_or(f64::NAN),
                            e["y"].as_f64().unwrap_or(f64::NAN),
                        )
                    })
                    .collect()
            })
            .unwrap_or_default()
    };
    for (variant, len, radius) in [
        (b'C', "20 mm", "3 mm"),
        (b'C', "40 mm", "2 mm"),
        (b'C', "40 mm", "3 mm"),
        (b'C', "20 mm", "2 mm"),
        (b'C', "100 mm", "1 mm"),
        (b'C', "10 mm", "4 mm"),
        (b'E', "20 mm", "3 mm"),
        (b'T', "20 mm", "3 mm"),
        (b'K', "20 mm", "3 mm"),
        (b'K', "40 mm", "2 mm"),
    ] {
        let name = format!("{} L {len} r {radius}", variant as char);
        for far in [
            "120", "150", "160", "170", "175", "178", "179", "179.5", "179.9", "179.99",
        ] {
            for way in [
                &["60 deg"][..],
                &["120 deg", "60 deg"][..],
                &["90 deg"][..],
                &["30 deg"][..],
                &["178 deg", "60 deg"][..],
                &["179 deg", "178 deg", "175 deg", "60 deg"][..],
                &["175 deg", "60 deg"][..],
                &["170 deg", "120 deg", "60 deg"][..],
            ] {
                let mut s = common::session();
                new_document(&mut s);
                for (var, expr) in [("t", "60 deg"), ("L", "20 mm")] {
                    run(&mut s, "variable.set", json!({"name": var, "expr": expr}));
                }
                if variant == b'C' || variant == b'K' {
                    // Drawn at these sizes (by hand the drawing is at 20
                    // and 3).
                    for (var, expr) in [("L", len), ("r", radius), ("d", radius)] {
                        run(&mut s, "variable.set", json!({"name": var, "expr": expr}));
                    }
                }
                if variant == b'C' || variant == b'K' {
                    run(
                        &mut s,
                        "sketch.polyline",
                        json!({"sketch": "S", "closed": true,
                            "points": [["0 mm", "0 mm"], ["L", "0 mm"], ["L * cos(t)", "L * sin(t)"]]}),
                    );
                    if variant == b'C' {
                        run(
                            &mut s,
                            "sketch.fillet",
                            json!({"sketch": "S", "corners": ["e1"], "radius": "r"}),
                        );
                    } else {
                        run(
                            &mut s,
                            "sketch.chamfer",
                            json!({"sketch": "S", "corners": ["e1"], "distance": "d"}),
                        );
                    }
                } else {
                    triangle_by_hand(&mut s, variant);
                }
                extrude(&mut s);
                let drawn = places(&run(&mut s, "sketch.inspect", json!({"sketch": "S"})));
                run(
                    &mut s,
                    "variable.set",
                    json!({"name": "t", "expr": format!("{far} deg")}),
                );
                let there = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
                let mut last = Value::Null;
                for step in way {
                    run(&mut s, "variable.set", json!({"name": "t", "expr": step}));
                    last = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
                }
                let back = places(&last);
                // Back at 60 degrees the points are where they were
                // drawn; at another angle the sketch solving is all that
                // is read here.
                let same = way.last() != Some(&"60 deg")
                    || (back.len() == drawn.len()
                        && back
                            .iter()
                            .zip(&drawn)
                            .all(|(a, b)| (a.1 - b.1).hypot(a.2 - b.2) < 1e-6));
                println!(
                    "PROBE FLAT {name} t {far} deg: sketch {}; then {way:?}: sketch {}; {} :: {}",
                    there["status"],
                    last["status"],
                    if last["status"] == "ok" && same {
                        "BACK"
                    } else {
                        "NOT BACK"
                    },
                    cut(last["error"].as_str().unwrap_or(""), 160)
                );
            }
        }
    }
}

/// A shape drawn with two published variables, walked over a grid of
/// their values.
struct Case {
    name: &'static str,
    /// Two variables: name, unit, the value it is drawn with, the grid.
    vars: [(&'static str, &'static str, f64, &'static [f64]); 2],
}

const WIDTHS: &[f64] = &[-400.0, -40.0, -10.0, -4.0, 4.0, 10.0, 40.0, 400.0];
const HEIGHTS: &[f64] = &[-200.0, -20.0, -6.0, 6.0, 20.0, 200.0];
const TURNS: &[f64] = &[
    -150.0, -90.0, -60.0, -20.0, 20.0, 60.0, 120.0, 170.0, 200.0, 240.0, 300.0, 420.0,
];
const LENGTHS: &[f64] = &[-200.0, -20.0, 10.0, 20.0, 200.0];
const SIZES: [(&str, &str, f64, &[f64]); 2] =
    [("w", "mm", 40.0, WIDTHS), ("h", "mm", 20.0, HEIGHTS)];
const ANGLED: [(&str, &str, f64, &[f64]); 2] =
    [("t", "deg", 60.0, TURNS), ("L", "mm", 20.0, LENGTHS)];
const TURNED: [(&str, &str, f64, &[f64]); 2] = [
    ("t", "deg", 60.0, TURNS),
    ("w", "mm", 40.0, &[10.0, 40.0, 400.0]),
];

const CASES: [Case; 41] = [
    Case {
        name: "a plain rectangle of sketch.rect",
        vars: SIZES,
    },
    Case {
        name: "step 1's rounded rectangle by two corners",
        vars: SIZES,
    },
    Case {
        name: "one corner cut by two distances",
        vars: SIZES,
    },
    Case {
        name: "one corner cut by a distance and an angle",
        vars: SIZES,
    },
    Case {
        name: "one corner rounded",
        vars: SIZES,
    },
    Case {
        name: "four corners rounded",
        vars: SIZES,
    },
    Case {
        name: "four corners cut",
        vars: SIZES,
    },
    Case {
        name: "a corner of angle t rounded",
        vars: ANGLED,
    },
    Case {
        name: "a corner of angle t cut by a distance and an angle",
        vars: ANGLED,
    },
    Case {
        name: "a corner of angle t cut by two distances",
        vars: ANGLED,
    },
    Case {
        name: "a turned rectangle of step 1, a corner rounded",
        vars: TURNED,
    },
    Case {
        name: "a turned rectangle of step 1, a corner cut by two distances",
        vars: TURNED,
    },
    Case {
        name: "a turned rectangle of step 1 alone",
        vars: TURNED,
    },
    Case {
        name: "a half mirrored about y",
        vars: SIZES,
    },
    Case {
        name: "a half mirrored about a line turned by t (drawn at 60 + 30)",
        vars: TURNED,
    },
    Case {
        name: "a rectangle drawn as a polyline by its coordinates, one corner rounded",
        vars: SIZES,
    },
    Case {
        name: "a rectangle drawn as a polyline by its coordinates, one corner cut by two distances",
        vars: SIZES,
    },
    Case {
        name: "two opposite corners of a rectangle rounded",
        vars: SIZES,
    },
    Case {
        name: "step 1's rounded rectangle by its centre, turned",
        vars: TURNED,
    },
    Case {
        name: "step 1's slot by its middle, turned",
        vars: TURNED,
    },
    Case {
        name: "step 1's pentagon, turned (radius w)",
        vars: TURNED,
    },
    Case {
        name: "step 1's pentagon, level (radius w, centre x h)",
        vars: SIZES,
    },
    Case {
        name: "a rectangle tilted 30 deg, by its coordinates, one corner rounded",
        vars: SIZES,
    },
    Case {
        name: "a rectangle tilted 30 deg, by its coordinates, one corner cut by two distances",
        vars: SIZES,
    },
    Case {
        name: "a rectangle tilted 30 deg, by its coordinates, one corner cut by distance + angle",
        vars: SIZES,
    },
    Case {
        name: "a rectangle drawn as a polyline by its coordinates, one corner cut by distance + angle",
        vars: SIZES,
    },
    Case {
        name: "BY HAND, tilted rectangle, two distances, no handed tie",
        vars: SIZES,
    },
    Case {
        name: "BY HAND, tilted rectangle, two distances, the foot of the cut's middle",
        vars: SIZES,
    },
    Case {
        name: "a corner of 120 deg cut by d and 2 d (the middle's foot falls on the corner point)",
        vars: [
            ("L", "mm", 20.0, LENGTHS),
            ("d", "mm", 3.0, &[1.0, 3.0, 5.0]),
        ],
    },
    Case {
        name: "BY HAND, tilted rectangle, rounded: a radius line from the first tie, the chord square to the bisector",
        vars: SIZES,
    },
    Case {
        name: "BY HAND, tilted rectangle, rounded: a radius line from the first tie, the ties equal",
        vars: SIZES,
    },
    Case {
        name: "BY HAND, tilted rectangle, rounded: a radius line, the cuts symmetric about the bisector",
        vars: SIZES,
    },
    Case {
        name: "BY HAND, tilted rectangle, rounded: a radius line, the chord a signed quarter turn from the bisector",
        vars: SIZES,
    },
    Case {
        name: "BY HAND, a corner of angle t, rounded: a radius line, the cuts symmetric about the bisector",
        vars: ANGLED,
    },
    Case {
        name: "BY HAND, a corner of angle t, rounded: a radius line, the chord a signed quarter turn from the bisector",
        vars: ANGLED,
    },
    Case {
        name: "a level rectangle spelled apart (w + 0 mm), one corner rounded",
        vars: SIZES,
    },
    Case {
        name: "a level rectangle spelled apart (w + 0 mm), one corner cut by two distances",
        vars: SIZES,
    },
    Case {
        name: "a level rectangle spelled apart (w * 1), one corner rounded",
        vars: SIZES,
    },
    Case {
        name: "a level rectangle spelled apart ((w)), one corner rounded",
        vars: SIZES,
    },
    Case {
        name: "a level rectangle spelled apart (a table cell), one corner rounded",
        vars: SIZES,
    },
    Case {
        name: "a level rectangle spelled apart (a table cell), one corner cut by two distances",
        vars: SIZES,
    },
];

fn draw_case(which: usize, s: &mut Session) {
    let rect = json!({"sketch": "S", "from": ["0 mm", "0 mm"], "to": ["w", "h"]});
    let all = json!(["e1", "e2", "e3", "e4"]);
    let triangle = json!({"sketch": "S", "closed": true,
        "points": [["0 mm", "0 mm"], ["L", "0 mm"], ["L * cos(t)", "L * sin(t)"]]});
    let turned =
        json!({"sketch": "S", "center": ["5 mm", "-3 mm"], "size": ["w", "20 mm"], "angle": "t"});
    let half = json!({"sketch": "S",
        "points": [["0 mm", "0 mm"], ["w", "0 mm"], ["w", "h"], ["0 mm", "h"]]});
    match which {
        0 => {
            run(s, "sketch.rect", rect);
        }
        1 => {
            run(
                s,
                "sketch.rect",
                json!({"sketch": "S", "from": ["0 mm", "0 mm"], "to": ["w", "h"], "radius": "r"}),
            );
        }
        2 => {
            run(s, "sketch.rect", rect);
            run(
                s,
                "sketch.chamfer",
                json!({"sketch": "S", "corners": ["e3"], "distance": "d", "second": "e"}),
            );
        }
        3 => {
            run(s, "sketch.rect", rect);
            run(
                s,
                "sketch.chamfer",
                json!({"sketch": "S", "corners": ["e3"], "distance": "d", "angle": "45 deg"}),
            );
        }
        4 => {
            run(s, "sketch.rect", rect);
            run(
                s,
                "sketch.fillet",
                json!({"sketch": "S", "corners": ["e3"], "radius": "r"}),
            );
        }
        5 => {
            run(s, "sketch.rect", rect);
            run(
                s,
                "sketch.fillet",
                json!({"sketch": "S", "corners": all, "radius": "r"}),
            );
        }
        6 => {
            run(s, "sketch.rect", rect);
            run(
                s,
                "sketch.chamfer",
                json!({"sketch": "S", "corners": all, "distance": "d"}),
            );
        }
        7 => {
            run(s, "sketch.polyline", triangle);
            run(
                s,
                "sketch.fillet",
                json!({"sketch": "S", "corners": ["e1"], "radius": "r"}),
            );
        }
        8 => {
            run(s, "sketch.polyline", triangle);
            run(
                s,
                "sketch.chamfer",
                json!({"sketch": "S", "corners": ["e1"], "distance": "d", "angle": "40 deg"}),
            );
        }
        9 => {
            run(s, "sketch.polyline", triangle);
            run(
                s,
                "sketch.chamfer",
                json!({"sketch": "S", "corners": ["e1"], "distance": "d", "second": "e"}),
            );
        }
        10 => {
            let made = run(s, "sketch.rect", turned);
            run(
                s,
                "sketch.fillet",
                json!({"sketch": "S", "corners": [made["points"][0]], "radius": "r"}),
            );
        }
        11 => {
            let made = run(s, "sketch.rect", turned);
            run(
                s,
                "sketch.chamfer",
                json!({"sketch": "S", "corners": [made["points"][0]], "distance": "d", "second": "e"}),
            );
        }
        12 => {
            run(s, "sketch.rect", turned);
        }
        15 | 16 => {
            // (0, 0), (w, 0), (w, h), (0, h): e1 to e4, the lines e5 to e8.
            run(
                s,
                "sketch.polyline",
                json!({"sketch": "S", "closed": true,
                    "points": [["0 mm", "0 mm"], ["w", "0 mm"], ["w", "h"], ["0 mm", "h"]]}),
            );
            if which == 15 {
                run(
                    s,
                    "sketch.fillet",
                    json!({"sketch": "S", "corners": ["e2"], "radius": "r"}),
                );
            } else {
                run(
                    s,
                    "sketch.chamfer",
                    json!({"sketch": "S", "corners": ["e2"], "distance": "d", "second": "e"}),
                );
            }
        }
        22..=24 => {
            // (0, 0), then w along 30 degrees, then h a quarter turn on:
            // e1 to e4, the lines e5 to e8; the corner at e2.
            run(
                s,
                "sketch.polyline",
                json!({"sketch": "S", "closed": true, "points": [
                    ["0 mm", "0 mm"],
                    ["w * cos(30 deg)", "w * sin(30 deg)"],
                    ["w * cos(30 deg) - h * sin(30 deg)", "w * sin(30 deg) + h * cos(30 deg)"],
                    ["-h * sin(30 deg)", "h * cos(30 deg)"]]}),
            );
            match which {
                22 => run(
                    s,
                    "sketch.fillet",
                    json!({"sketch": "S", "corners": ["e2"], "radius": "r"}),
                ),
                23 => run(
                    s,
                    "sketch.chamfer",
                    json!({"sketch": "S", "corners": ["e2"], "distance": "d", "second": "e"}),
                ),
                _ => run(
                    s,
                    "sketch.chamfer",
                    json!({"sketch": "S", "corners": ["e2"], "distance": "d", "angle": "45 deg"}),
                ),
            };
        }
        29 | 30 => {
            // The tilted rectangle by hand, its corner at p1 rounded by 3.
            let (c, sn) = (0.866_025_403_784_438_6_f64, 0.5_f64);
            let held = |s: &mut Session, x: &str, y: &str| {
                entity(&run(
                    s,
                    "sketch.point",
                    json!({"sketch": "S", "at": [x, y]}),
                ))
            };
            let p0 = held(s, "0 mm", "0 mm");
            let p1 = held(s, "w * cos(30 deg)", "w * sin(30 deg)");
            let p2 = held(
                s,
                "w * cos(30 deg) - h * sin(30 deg)",
                "w * sin(30 deg) + h * cos(30 deg)",
            );
            let p3 = held(s, "-h * sin(30 deg)", "h * cos(30 deg)");
            let t1 = point(s, 37.0 * c, 37.0 * sn);
            let t2 = point(s, 40.0 * c - 3.0 * sn, 40.0 * sn + 3.0 * c);
            let centre = point(s, 37.0 * c - 3.0 * sn, 37.0 * sn + 3.0 * c);
            let l1 = line(s, &p0, &t1, false);
            let l2 = line(s, &t2, &p2, false);
            line(s, &p2, &p3, false);
            line(s, &p3, &p0, false);
            let arc = entity(&run(
                s,
                "sketch.arc",
                json!({"sketch": "S", "center": centre, "start": t1, "end": t2}),
            ));
            let k1 = line(s, &t1, &p1, true);
            let k2 = line(s, &p1, &t2, true);
            tie(s, "angle", &[&l1, &k1], Some("0 deg"));
            tie(s, "angle", &[&l2, &k2], Some("0 deg"));
            let spoke = line(s, &t1, &centre, true);
            tie(s, "angle", &[&k1, &spoke], Some("90 deg"));
            if which == 29 {
                let chord = line(s, &t1, &t2, true);
                let bisector = line(s, &p1, &centre, true);
                tie(s, "perpendicular", &[&chord, &bisector], None);
            } else {
                tie(s, "equal", &[&k1, &k2], None);
            }
            tie(s, "radius", &[&arc], Some("r"));
        }
        31 | 32 => {
            tilted_by_hand(s, if which == 31 { b'S' } else { b'W' });
        }
        33 | 34 => {
            triangle_by_hand(s, if which == 33 { b'S' } else { b'W' });
        }
        35..=40 => {
            run(
                s,
                "table.set",
                json!({"name": "nought", "columns": ["row", {"name": "z", "unit": "mm"}], "rows": [[1, 0]]}),
            );
            let points = match which {
                35 | 36 => json!([["0 mm", "0 mm"], ["w", "0"], ["w + 0 mm", "h"], ["0", "h"]]),
                37 => json!([
                    ["0 mm", "0 mm"],
                    ["w * 1", "0 mm"],
                    ["w", "h * 1"],
                    ["0 mm", "h"]
                ]),
                38 => json!([
                    ["0 mm", "0 mm"],
                    ["(w)", "0 mm"],
                    ["w", "(h)"],
                    ["0 mm", "h"]
                ]),
                _ => json!([
                    ["0 mm", "0 mm"],
                    ["w", "nought[1].z"],
                    ["w + nought[1].z", "h"],
                    ["nought[1].z", "h"]
                ]),
            };
            run(
                s,
                "sketch.polyline",
                json!({"sketch": "S", "closed": true, "points": points}),
            );
            if which == 36 || which == 40 {
                run(
                    s,
                    "sketch.chamfer",
                    json!({"sketch": "S", "corners": ["e2"], "distance": "d", "second": "e"}),
                );
            } else {
                run(
                    s,
                    "sketch.fillet",
                    json!({"sketch": "S", "corners": ["e2"], "radius": "r"}),
                );
            }
        }
        28 => {
            run(
                s,
                "sketch.polyline",
                json!({"sketch": "S", "closed": true,
                    "points": [["0 mm", "0 mm"], ["L", "0 mm"], ["L * cos(120 deg)", "L * sin(120 deg)"]]}),
            );
            run(
                s,
                "sketch.chamfer",
                json!({"sketch": "S", "corners": ["e1"], "distance": "d", "second": "2 * d"}),
            );
        }
        25 => {
            run(
                s,
                "sketch.polyline",
                json!({"sketch": "S", "closed": true,
                    "points": [["0 mm", "0 mm"], ["w", "0 mm"], ["w", "h"], ["0 mm", "h"]]}),
            );
            run(
                s,
                "sketch.chamfer",
                json!({"sketch": "S", "corners": ["e2"], "distance": "d", "angle": "45 deg"}),
            );
        }
        26 | 27 => {
            // The tilted rectangle by hand, its corner at p1 cut by 3 and 5.
            let (c, sn) = (0.866_025_403_784_438_6_f64, 0.5_f64);
            let held = |s: &mut Session, x: &str, y: &str| {
                entity(&run(
                    s,
                    "sketch.point",
                    json!({"sketch": "S", "at": [x, y]}),
                ))
            };
            let p0 = held(s, "0 mm", "0 mm");
            let p1 = held(s, "w * cos(30 deg)", "w * sin(30 deg)");
            let p2 = held(
                s,
                "w * cos(30 deg) - h * sin(30 deg)",
                "w * sin(30 deg) + h * cos(30 deg)",
            );
            let p3 = held(s, "-h * sin(30 deg)", "h * cos(30 deg)");
            let t1 = point(s, 37.0 * c, 37.0 * sn);
            let t2 = point(s, 40.0 * c - 5.0 * sn, 40.0 * sn + 5.0 * c);
            let l1 = line(s, &p0, &t1, false);
            let l2 = line(s, &t2, &p2, false);
            line(s, &p2, &p3, false);
            line(s, &p3, &p0, false);
            let cut = line(s, &t1, &t2, false);
            let k1 = line(s, &t1, &p1, true);
            let k2 = line(s, &p1, &t2, true);
            tie(s, "angle", &[&l1, &k1], Some("0 deg"));
            tie(s, "angle", &[&l2, &k2], Some("0 deg"));
            if which == 27 {
                // The middle of the cut, and its foot on the first line.
                let m = point(
                    s,
                    (37.0 * c + 40.0 * c - 5.0 * sn) / 2.0,
                    (37.0 * sn + 40.0 * sn + 5.0 * c) / 2.0,
                );
                tie(s, "midpoint", &[&m, &cut], None);
                let g = point(s, 38.5 * c, 38.5 * sn);
                let down = line(s, &g, &m, true);
                tie(s, "pointOn", &[&g, &k1], None);
                tie(s, "angle", &[&k1, &down], Some("90 deg"));
            }
            tie(s, "distance", &[&p1, &t1], Some("d"));
            tie(s, "distance", &[&p1, &t2], Some("e"));
        }
        18 => {
            run(
                s,
                "sketch.rect",
                json!({"sketch": "S", "center": ["5 mm", "-3 mm"], "size": ["w", "20 mm"], "angle": "t", "radius": "r"}),
            );
        }
        19 => {
            run(
                s,
                "sketch.slot",
                json!({"sketch": "S", "center": ["5 mm", "-3 mm"], "length": "w", "angle": "t", "width": "e"}),
            );
        }
        20 => {
            run(
                s,
                "sketch.polygon",
                json!({"sketch": "S", "center": ["5 mm", "-3 mm"], "sides": 5, "radius": "w", "angle": "t"}),
            );
        }
        21 => {
            run(
                s,
                "sketch.polygon",
                json!({"sketch": "S", "center": ["h", "0 mm"], "sides": 5, "radius": "w"}),
            );
        }
        17 => {
            run(s, "sketch.rect", rect);
            run(
                s,
                "sketch.fillet",
                json!({"sketch": "S", "corners": ["e1", "e2"], "radius": "r"}),
            );
        }
        13 => {
            let made = run(s, "sketch.polyline", half);
            run(
                s,
                "sketch.mirror",
                json!({"sketch": "S", "entities": made["lines"], "about": "y"}),
            );
        }
        _ => {
            // The mirror line through the origin at t + 30 degrees (the y
            // axis as drawn), the half's ends on it at 0 and 20.
            let line = run(
                s,
                "sketch.line",
                json!({"sketch": "S", "construction": true,
                    "from": ["-5 mm * cos(t + 30 deg)", "-5 mm * sin(t + 30 deg)"],
                    "to": ["50 mm * cos(t + 30 deg)", "50 mm * sin(t + 30 deg)"]}),
            );
            let made = run(
                s,
                "sketch.polyline",
                json!({"sketch": "S",
                    "points": [["0 mm", "0 mm"], ["w", "0 mm"], ["w", "20 mm"], ["0 mm", "20 mm"]]}),
            );
            run(
                s,
                "sketch.mirror",
                json!({"sketch": "S", "entities": made["lines"], "about": line["entity"]}),
            );
        }
    }
}

/// The decision of 2026-10-17, measured: from every state a walk of two
/// variables stores, both set back in one step to the values the shape
/// was drawn with must give the shape as drawn (the sketch ok, nothing
/// left to move, the body's volume the one it was drawn with). Every
/// state of the grid reached from the drawn state in one step, every
/// such state reached from each stored one in one more step, and the
/// ends of every path of three changes of one variable: where the sketch
/// solved (so the state is stored), the return in one step. Printed:
/// states tried, stored, returns right; every return that is not right.
fn returns_from_every_stored_state(which: usize) {
    let case = &CASES[which];
    let [a, b] = case.vars;
    let drawn = || -> Session {
        let mut s = common::session();
        new_document(&mut s);
        run(
            &mut s,
            "variable.set",
            json!({"name": "t", "expr": "60 deg"}),
        );
        run(
            &mut s,
            "variable.set",
            json!({"name": "L", "expr": "20 mm"}),
        );
        draw_case(which, &mut s);
        extrude(&mut s);
        for (name, ..) in case.vars {
            run(&mut s, "variable.publish", json!({"name": name}));
        }
        s
    };
    let both = |s: &mut Session, x: f64, y: f64| {
        let mut values = serde_json::Map::new();
        values.insert(a.0.into(), json!(format!("{x} {}", a.1)));
        values.insert(b.0.into(), json!(format!("{y} {}", b.1)));
        run(s, "param.set", json!({"values": values}));
    };
    let one = |s: &mut Session, var: (&str, &str, f64, &[f64]), value: f64| {
        run(
            s,
            "variable.set",
            json!({"name": var.0, "expr": format!("{value} {}", var.1)}),
        );
    };
    let ok = |s: &mut Session| -> bool {
        run(s, "sketch.inspect", json!({"sketch": "S"}))["status"] == "ok"
    };
    let volume = |s: &mut Session| -> Option<f64> {
        let doc = run(s, "document.inspect", json!({}));
        doc["bodies"]
            .as_array()
            .and_then(|b| b.iter().find(|b| b["name"] == "Body"))
            .filter(|b| b["valid"] == true)
            .and_then(|b| b["volume"].as_f64())
    };
    let Some(as_drawn) = volume(&mut drawn()) else {
        println!("PROBE RETURN {}: NOT DRAWN", case.name);
        return;
    };
    // Where every point of the sketch lies.
    let places = |s: &mut Session| -> Vec<(f64, f64)> {
        run(s, "sketch.inspect", json!({"sketch": "S"}))["entities"]
            .as_array()
            .map(|all| {
                all.iter()
                    .filter(|e| e["type"] == "point")
                    .filter_map(|e| Some((e["x"].as_f64()?, e["y"].as_f64()?)))
                    .collect()
            })
            .unwrap_or_default()
    };
    let drawn_at = places(&mut drawn());
    // The shape as drawn: the sketch ok, nothing left to move, the body's
    // volume, and every point where it was (a shape turned half round has
    // the same volume).
    let right = |s: &mut Session| -> bool {
        let ins = run(s, "sketch.inspect", json!({"sketch": "S"}));
        let now = places(s);
        ins["status"] == "ok"
            && ins["dof"] == 0
            && volume(s).is_some_and(|v| (v - as_drawn).abs() <= 1e-9 * as_drawn)
            && now.len() == drawn_at.len()
            && now
                .iter()
                .zip(&drawn_at)
                .all(|(a, b)| (a.0 - b.0).abs() <= 1e-6 && (a.1 - b.1).abs() <= 1e-6)
    };
    let name = case.name;
    let (mut tried, mut stored, mut returned) = (0_u32, 0_u32, 0_u32);
    let mut first: Vec<(f64, f64)> = Vec::new();
    for &x in a.3 {
        for &y in b.3 {
            let mut s = drawn();
            both(&mut s, x, y);
            tried += 1;
            if !ok(&mut s) {
                continue;
            }
            stored += 1;
            first.push((x, y));
            both(&mut s, a.2, b.2);
            if right(&mut s) {
                returned += 1;
            } else {
                println!("PROBE RETURN {name}: NOT BACK from ({x}, {y})");
            }
        }
    }
    println!(
        "PROBE RETURN {name}: one step from the drawn state ({as_drawn}): {tried} states, {stored} stored, {returned} returns right; stored at {first:?}"
    );
    let (mut tried, mut stored, mut returned) = (0_u32, 0_u32, 0_u32);
    for &(ax, ay) in &first {
        for &x in a.3 {
            for &y in b.3 {
                let mut s = drawn();
                both(&mut s, ax, ay);
                both(&mut s, x, y);
                tried += 1;
                if !ok(&mut s) {
                    continue;
                }
                stored += 1;
                both(&mut s, a.2, b.2);
                if right(&mut s) {
                    returned += 1;
                } else {
                    println!("PROBE RETURN {name}: NOT BACK from ({ax}, {ay}) then ({x}, {y})");
                }
            }
        }
    }
    println!(
        "PROBE RETURN {name}: two steps from the drawn state: {tried} states, {stored} stored, {returned} returns right"
    );
    // One variable at a time, as a person changes them: the end of every
    // path of three changes among the first values of each grid.
    let (mut tried, mut stored, mut returned) = (0_u32, 0_u32, 0_u32);
    let mut changes: Vec<(usize, f64)> = Vec::new();
    for (i, var) in case.vars.iter().enumerate() {
        for &value in var.3.iter().filter(|v| (**v - var.2).abs() > 0.0).take(4) {
            changes.push((i, value));
        }
    }
    for &p in &changes {
        for &q in &changes {
            for &r in &changes {
                if p.0 == q.0 && q.0 == r.0 {
                    continue;
                }
                let mut s = drawn();
                for (i, value) in [p, q, r] {
                    one(&mut s, case.vars[i], value);
                }
                tried += 1;
                if !ok(&mut s) {
                    continue;
                }
                stored += 1;
                both(&mut s, a.2, b.2);
                if right(&mut s) {
                    returned += 1;
                } else {
                    println!("PROBE RETURN {name}: NOT BACK after {p:?}, {q:?}, {r:?}");
                }
            }
        }
    }
    println!(
        "PROBE RETURN {name}: three changes of one variable: {tried} ends, {stored} stored, {returned} returns right"
    );
}

macro_rules! probe_returns {
    ($($name:ident: $which:expr,)*) => {
        $(
            #[test]
            fn $name() {
                returns_from_every_stored_state($which);
            }
        )*
    };
}

probe_returns! {
    probe_returns_00: 0,
    probe_returns_01: 1,
    probe_returns_02: 2,
    probe_returns_03: 3,
    probe_returns_04: 4,
    probe_returns_05: 5,
    probe_returns_06: 6,
    probe_returns_07: 7,
    probe_returns_08: 8,
    probe_returns_09: 9,
    probe_returns_10: 10,
    probe_returns_11: 11,
    probe_returns_12: 12,
    probe_returns_13: 13,
    probe_returns_14: 14,
    probe_returns_15: 15,
    probe_returns_16: 16,
    probe_returns_17: 17,
    probe_returns_18: 18,
    probe_returns_19: 19,
    probe_returns_20: 20,
    probe_returns_21: 21,
    probe_returns_22: 22,
    probe_returns_23: 23,
    probe_returns_24: 24,
    probe_returns_25: 25,
    probe_returns_26: 26,
    probe_returns_27: 27,
    probe_returns_28: 28,
    probe_returns_29: 29,
    probe_returns_30: 30,
    probe_returns_31: 31,
    probe_returns_32: 32,
    probe_returns_33: 33,
    probe_returns_34: 34,
    probe_returns_35: 35,
    probe_returns_36: 36,
    probe_returns_37: 37,
    probe_returns_38: 38,
    probe_returns_39: 39,
    probe_returns_40: 40,
}

/// What a person sees of four rounded corners on a rectangle: the sketch
/// as `sketch.inspect` lists it, in one line, for a picture drawn from it.
#[test]
fn probe_picture() {
    let mut s = common::session();
    new_document(&mut s);
    run(
        &mut s,
        "sketch.rect",
        json!({"sketch": "S", "from": ["0 mm", "0 mm"], "to": ["w", "h"]}),
    );
    let before = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
    let made = run(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e1", "e2", "e3", "e4"], "radius": "r"}),
    );
    let after = run(&mut s, "sketch.inspect", json!({"sketch": "S"}));
    let count = |ins: &Value, key: &str| ins[key].as_array().map_or(0, Vec::len);
    println!(
        "PROBE PICTURE before: {} entities, {} constraints; after: {} entities, {} constraints",
        count(&before, "entities"),
        count(&before, "constraints"),
        count(&after, "entities"),
        count(&after, "constraints")
    );
    println!("PROBE PICTURE ANSWER {made}");
    println!("PROBE PICTURE INSPECT {after}");
}
