//! A reviewer's probes of the branch check/sketch-corners-2 (2026-12-09):
//! `sketch.fillet`, `sketch.chamfer` and `sketch.mirror`. NEVER MERGED: it
//! lives on check/review-sketch-corners only. It does not fail on what it
//! finds: every finding is printed as a line starting with `FINDING`, every
//! measure as `PROBE`, so one run answers many questions (run with
//! `-- --nocapture --test-threads=1`).

#![allow(clippy::all, unused_must_use, unused)]
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::too_many_lines,
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    dead_code,
    unused_variables,
    unused_mut
)]

mod common;

use craft3d_engine::Session;
use craft3d_math::Portable;
use serde_json::{Value, json};
use std::f64::consts::PI;
use std::panic::{AssertUnwindSafe, catch_unwind};

// ------------------------------------------------------------ the harness

fn short(v: &Value) -> String {
    let text = v.to_string();
    if text.chars().count() > 300 {
        let cut: String = text.chars().take(300).collect();
        format!("{cut}…")
    } else {
        text
    }
}

fn cut(text: &str, n: usize) -> String {
    if text.chars().count() > n {
        let c: String = text.chars().take(n).collect();
        format!("{c}…")
    } else {
        text.to_string()
    }
}

/// A command; a panic (caught here or by the session) is a finding.
fn ex(s: &mut Session, id: &str, params: &Value) -> Result<Value, String> {
    let out = catch_unwind(AssertUnwindSafe(|| s.execute(id, params)));
    match out {
        Err(_) => {
            println!("FINDING PANIC escaped: {id} {}", short(params));
            Err("PANIC".into())
        }
        Ok(Err(e)) => {
            let e = e.to_string();
            if e.contains("internal error") {
                println!("FINDING PANIC {id} {}: {e}", short(params));
            }
            Err(e)
        }
        Ok(Ok(v)) => {
            if v.to_string().contains("internal error") {
                println!("FINDING BUG {id} {}: {}", short(params), short(&v));
            }
            Ok(v)
        }
    }
}

/// A command that should run: its answer, or Null with a finding.
fn ok(s: &mut Session, what: &str, id: &str, params: Value) -> Value {
    match ex(s, id, &params) {
        Ok(v) => v,
        Err(e) => {
            println!("FINDING {what}: {id} {} refused: {e}", short(&params));
            Value::Null
        }
    }
}

const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

fn mm(v: f64) -> String {
    format!("{v} mm")
}

fn new_doc(s: &mut Session, k: f64, tilted: bool) {
    ok(
        s,
        "new",
        "file.new",
        json!({"units": "mm", "tolerance": 1e-6 * k}),
    );
    if tilted {
        ok(
            s,
            "turn",
            "datum.plane",
            json!({"from": "xy", "angle": "30 deg", "about": "x", "name": "Turn"}),
        );
        ok(
            s,
            "tilt",
            "datum.plane",
            json!({"from": "Turn", "distance": 7.0 * k, "name": "Tilt"}),
        );
        ok(
            s,
            "sketch",
            "sketch.create",
            json!({"name": "S", "plane": "Tilt"}),
        );
    } else {
        ok(s, "sketch", "sketch.create", json!({"name": "S"}));
    }
}

fn set(s: &mut Session, name: &str, expr: &str) -> Value {
    ok(
        s,
        "set",
        "variable.set",
        json!({"name": name, "expr": expr}),
    )
}

fn inspect(s: &mut Session) -> Value {
    ok(s, "inspect", "sketch.inspect", json!({"sketch": "S"}))
}

fn entity(ins: &Value, id: &str) -> Option<Value> {
    ins["entities"]
        .as_array()?
        .iter()
        .find(|e| e["id"] == id)
        .cloned()
}

fn pt(ins: &Value, id: &str) -> (f64, f64) {
    match entity(ins, id) {
        Some(e) => (
            e["x"].as_f64().unwrap_or(f64::NAN),
            e["y"].as_f64().unwrap_or(f64::NAN),
        ),
        None => (f64::NAN, f64::NAN),
    }
}

fn sv(v: &Value) -> String {
    v.as_str().unwrap_or("").to_string()
}

fn sub(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    (a.0 - b.0, a.1 - b.1)
}

fn len(a: (f64, f64)) -> f64 {
    a.0.phypot(a.1)
}

fn dot(a: (f64, f64), b: (f64, f64)) -> f64 {
    a.0 * b.0 + a.1 * b.1
}

fn cross(a: (f64, f64), b: (f64, f64)) -> f64 {
    a.0 * b.1 - a.1 * b.0
}

fn shoelace(p: &[(f64, f64)]) -> f64 {
    let n = p.len();
    let mut a = 0.0;
    for i in 0..n {
        let (x0, y0) = p[i];
        let (x1, y1) = p[(i + 1) % n];
        a += x0 * y1 - x1 * y0;
    }
    a.abs() / 2.0
}

/// The interior angle at `b` of the corner a-b-c.
fn corner_angle(a: (f64, f64), b: (f64, f64), c: (f64, f64)) -> f64 {
    let u = sub(a, b);
    let v = sub(c, b);
    cross(u, v).abs().patan2(dot(u, v))
}

/// The area a fillet of radius r takes from a corner of angle theta.
fn fillet_cut(r: f64, theta: f64) -> f64 {
    r * r * (1.0 / (theta / 2.0).ptan() - (PI - theta) / 2.0)
}

/// The sketch and its state in one line.
fn sketch_line(ins: &Value) -> String {
    let mut out = format!("status {} dof {}", ins["status"], ins["dof"]);
    if ins["status"] != "ok" {
        out.push_str(&format!(" error {}", cut(&ins["error"].to_string(), 400)));
    }
    if ins.get("redundant").is_some() {
        out.push_str(&format!(" redundant {}", ins["redundant"]));
    }
    if ins.get("conflicting").is_some() {
        out.push_str(&format!(" conflicting {}", ins["conflicting"]));
    }
    out
}

/// The sketch clean: status ok, dof as given, nothing redundant or
/// conflicting, every constraint satisfied.
fn clean(s: &mut Session, dof: Option<u64>, what: &str) -> Value {
    let ins = inspect(s);
    let mut said = Vec::new();
    if ins["status"] != "ok" {
        said.push(format!("status {} error {}", ins["status"], ins["error"]));
    }
    if let Some(dof) = dof
        && ins["dof"] != dof
    {
        said.push(format!("dof {} (expected {dof})", ins["dof"]));
    }
    if ins.get("redundant").is_some() {
        said.push(format!("redundant {}", ins["redundant"]));
    }
    if ins.get("conflicting").is_some() {
        said.push(format!("conflicting {}", ins["conflicting"]));
    }
    for c in ins["constraints"].as_array().cloned().unwrap_or_default() {
        if c["state"] != "satisfied" {
            said.push(format!("{} {} {}", c["id"], c["type"], c["state"]));
        }
    }
    if !said.is_empty() {
        println!("FINDING {what}: sketch not clean: {}", said.join("; "));
    }
    ins
}

fn document(s: &mut Session) -> Value {
    ok(s, "document", "document.inspect", json!({}))
}

fn feature_state(s: &mut Session, name: &str) -> Value {
    let doc = document(s);
    doc["features"]
        .as_array()
        .and_then(|f| f.iter().find(|f| f["name"] == name).cloned())
        .unwrap_or(Value::Null)
}

/// The body `name`: its volume, its validity and the whole entry.
fn body(s: &mut Session, name: &str) -> Option<(f64, bool, Value)> {
    let doc = document(s);
    let found = doc["bodies"]
        .as_array()?
        .iter()
        .find(|b| b["name"] == name)?
        .clone();
    Some((
        found["volume"].as_f64().unwrap_or(f64::NAN),
        found["valid"] == true,
        found,
    ))
}

fn extrude(s: &mut Session, depth: f64, what: &str) {
    let made = ok(
        s,
        what,
        "feature.extrude",
        json!({"sketch": "S", "distance": depth, "name": "Body"}),
    );
    if made["status"] != "ok" {
        println!("FINDING {what}: extrude {}", short(&made));
    }
}

fn full_regen(s: &mut Session, what: &str) {
    if s.regeneration_matches_a_full_one() == Some(false) {
        println!("FINDING {what}: incremental regeneration differs from a full one");
    }
}

/// The body `Body` is a prism of this area and depth (to 1e-9), valid.
fn prism(s: &mut Session, area: f64, depth: f64, what: &str) -> bool {
    match body(s, "Body") {
        Some((volume, valid, _)) => {
            let expected = area * depth;
            let off = (volume - expected).abs() / expected.abs();
            if !valid || !(off <= 1e-9) {
                println!(
                    "FINDING {what}: body volume {volume} valid {valid}, closed form {expected} (off {off:e})"
                );
                false
            } else {
                println!("PROBE {what}: volume {volume} = closed form");
                true
            }
        }
        None => {
            let state = feature_state(s, "Body");
            println!("FINDING {what}: no body Body; extrude {}", short(&state));
            false
        }
    }
}

/// What a state of the values must give: Some(area) the closed form (the
/// sketch must be ok, the body valid and of that area); None a state that
/// cannot be drawn (the sketch must fail in words, or the extrusion fail;
/// a valid body with the sketch ok is a finding). With `either`, a
/// drawable state the solve may refuse (the shape turned round): the
/// closed form or a failure, never another body.
fn state(s: &mut Session, want: Option<f64>, either: bool, depth: f64, what: &str) {
    let ins = inspect(s);
    let sketch_ok = ins["status"] == "ok";
    let feature = feature_state(s, "Body");
    let built = feature["status"] == "ok";
    let found = body(s, "Body");
    let line = sketch_line(&ins);
    let body_line = match &found {
        Some((v, valid, _)) if built => format!("body {v} valid {valid}"),
        _ => format!(
            "extrude {} {}",
            feature["status"],
            cut(&feature["error"].to_string(), 300)
        ),
    };
    match want {
        Some(area) => {
            let expected = area * depth;
            match (&found, sketch_ok, built) {
                (Some((v, true, _)), true, true)
                    if ((v - expected).abs() / expected.abs()) <= 1e-9 =>
                {
                    println!("PROBE {what}: right ({v}); {line}");
                }
                (Some((v, valid, _)), true, true) => {
                    println!(
                        "FINDING WRONG-BODY {what}: sketch ok, body {v} valid {valid}, closed form {expected}; {line}"
                    );
                }
                _ if either => {
                    println!("PROBE {what}: refused (allowed): {line}; {body_line}");
                }
                _ => {
                    println!(
                        "FINDING NOT-BACK {what}: drawable values, closed form {expected}, but {line}; {body_line}"
                    );
                }
            }
        }
        None => match (&found, sketch_ok, built) {
            (Some((v, true, _)), true, true) => {
                println!("FINDING IMPOSSIBLE-OK {what}: sketch ok and a valid body {v}; {line}");
            }
            (_, true, _) => {
                println!("PROBE {what}: impossible: sketch ok, {body_line}; {line}");
            }
            _ => {
                println!("PROBE {what}: impossible: sketch fails: {line}");
            }
        },
    }
}

fn snapshot(s: &mut Session) -> (Value, Value) {
    let ins = inspect(s);
    (ins["entities"].clone(), ins["constraints"].clone())
}

/// A command that must be refused with a reason, the sketch as it was.
fn refused(s: &mut Session, id: &str, params: Value, what: &str) -> Option<String> {
    let before = snapshot(s);
    let out = ex(s, id, &params);
    let after = snapshot(s);
    match out {
        Ok(v) => {
            println!(
                "PROBE ACCEPTED {what}: {id} {} -> {}",
                short(&params),
                short(&v)
            );
            None
        }
        Err(e) => {
            if after != before {
                println!(
                    "FINDING {what}: {id} {} refused but the sketch changed",
                    short(&params)
                );
            }
            println!("PROBE REFUSED {what}: {}", cut(&e, 400));
            Some(e)
        }
    }
}

// ------------------------------------------------------------------ P1

/// A triangle (free, then held), its corners rounded and cut in each
/// form, at three scales, on xy and on a turned and moved plane: the
/// closed form, the degrees of freedom, the ids in the documented order.
#[test]
fn p1_triangle_forms() {
    for k in SCALES {
        for tilted in [false, true] {
            let tag = format!("p1 k {k} tilted {tilted}");
            let a = (0.0, 0.0);
            let b = (50.0 * k, 0.0);
            let c = (15.0 * k, 35.0 * k);
            let tri = shoelace(&[a, b, c]);
            let th = [
                corner_angle(c, a, b),
                corner_angle(a, b, c),
                corner_angle(b, c, a),
            ];
            let depth = 3.0 * k;

            // Fillet, plain.
            let mut s = common::session();
            new_doc(&mut s, k, tilted);
            let poly = ok(
                &mut s,
                &tag,
                "sketch.polyline",
                json!({"sketch": "S", "points": [[a.0, a.1], [b.0, b.1], [c.0, c.1]], "closed": true}),
            );
            println!("PROBE {tag}: polyline {}", short(&poly));
            clean(&mut s, Some(6), &format!("{tag} triangle"));
            let pts: Vec<String> = poly["points"].as_array().unwrap().iter().map(sv).collect();
            let r = 4.0 * k;
            let made = ok(
                &mut s,
                &tag,
                "sketch.fillet",
                json!({"sketch": "S", "corners": pts, "radius": r}),
            );
            println!("PROBE {tag}: fillet {}", short(&made));
            let ins = clean(&mut s, Some(7), &format!("{tag} fillet plain"));
            // Each arc's ends on its sides, in the order given.
            for i in 0..3 {
                let arc = sv(&made["arcs"][i]);
                let p0 = sv(&made["points"][i][0]);
                let p1 = sv(&made["points"][i][1]);
                let l0 = sv(&made["sides"][i][0]);
                let l1 = sv(&made["sides"][i][1]);
                let e0 = entity(&ins, &l0).unwrap_or(Value::Null);
                let e1 = entity(&ins, &l1).unwrap_or(Value::Null);
                if !(e0["start"] == json!(p0) || e0["end"] == json!(p0)) {
                    println!(
                        "FINDING {tag}: points[{i}][0] {p0} is not an end of sides[{i}][0] {l0}: {e0}"
                    );
                }
                if !(e1["start"] == json!(p1) || e1["end"] == json!(p1)) {
                    println!(
                        "FINDING {tag}: points[{i}][1] {p1} is not an end of sides[{i}][1] {l1}: {e1}"
                    );
                }
                let ea = entity(&ins, &arc).unwrap_or(Value::Null);
                if ea["type"] != "arc" {
                    println!("FINDING {tag}: arcs[{i}] {arc} is {ea}");
                }
                if ea["center"] != made["centers"][i] {
                    println!("FINDING {tag}: centers[{i}] is not the arc's centre: {ea}");
                }
            }
            let area = tri - th.iter().map(|t| fillet_cut(r, *t)).sum::<f64>();
            extrude(&mut s, depth, &tag);
            prism(&mut s, area, depth, &format!("{tag} fillet plain"));
            full_regen(&mut s, &tag);

            // Fillet, held: the triangle by expressions, the radius "r".
            let mut s = common::session();
            new_doc(&mut s, k, tilted);
            set(&mut s, "r", &mm(r));
            set(&mut s, "cx", &mm(c.0));
            set(&mut s, "cy", &mm(c.1));
            ok(
                &mut s,
                &tag,
                "sketch.polyline",
                json!({"sketch": "S", "points": [["0 mm", "0 mm"], [mm(b.0), "0 mm"], ["cx", "cy"]], "closed": true}),
            );
            clean(&mut s, Some(0), &format!("{tag} held triangle"));
            let made = ok(
                &mut s,
                &tag,
                "sketch.fillet",
                json!({"sketch": "S", "corners": ["e1", "e2", "e3"], "radius": "r"}),
            );
            clean(&mut s, Some(0), &format!("{tag} fillet held"));
            extrude(&mut s, depth, &tag);
            prism(&mut s, area, depth, &format!("{tag} fillet held"));
            // The radius and the triangle change.
            set(&mut s, "r", &mm(2.0 * k));
            let area2 = tri - th.iter().map(|t| fillet_cut(2.0 * k, *t)).sum::<f64>();
            state(&mut s, Some(area2), false, depth, &format!("{tag} r 2"));
            set(&mut s, "cy", &mm(20.0 * k));
            let c2 = (c.0, 20.0 * k);
            let th2 = [
                corner_angle(c2, a, b),
                corner_angle(a, b, c2),
                corner_angle(b, c2, a),
            ];
            let area3 =
                shoelace(&[a, b, c2]) - th2.iter().map(|t| fillet_cut(2.0 * k, *t)).sum::<f64>();
            state(&mut s, Some(area3), false, depth, &format!("{tag} cy 20"));
            full_regen(&mut s, &tag);

            // Chamfers, plain and held, each form.
            let d = 3.0 * k;
            let e = 5.0 * k;
            let alpha: f64 = 40.0;
            for (form, extra, held) in [
                ("one", json!({"distance": d}), false),
                ("two", json!({"distance": d, "second": e}), false),
                ("angle", json!({"distance": d, "angle": alpha}), false),
                ("one held", json!({"distance": mm(d)}), true),
                (
                    "two held",
                    json!({"distance": mm(d), "second": mm(e)}),
                    true,
                ),
                (
                    "angle held",
                    json!({"distance": mm(d), "angle": format!("{alpha} deg")}),
                    true,
                ),
            ] {
                let what = format!("{tag} chamfer {form}");
                let mut s = common::session();
                new_doc(&mut s, k, tilted);
                if held {
                    ok(
                        &mut s,
                        &what,
                        "sketch.polyline",
                        json!({"sketch": "S", "points": [["0 mm", "0 mm"], [mm(b.0), "0 mm"], [mm(c.0), mm(c.1)]], "closed": true}),
                    );
                } else {
                    ok(
                        &mut s,
                        &what,
                        "sketch.polyline",
                        json!({"sketch": "S", "points": [[a.0, a.1], [b.0, b.1], [c.0, c.1]], "closed": true}),
                    );
                }
                let mut params = extra.clone();
                params["sketch"] = json!("S");
                params["corners"] = json!(["e1", "e2", "e3"]);
                let made = ok(&mut s, &what, "sketch.chamfer", params);
                let ins = clean(&mut s, Some(if held { 0 } else { 12 }), &what);
                // The removed area from where the ends are along the sides.
                let mut removed = 0.0;
                for i in 0..3 {
                    let corner = sv(&made["corners"][i]);
                    let p = pt(&ins, &corner);
                    let q0 = pt(&ins, &sv(&made["points"][i][0]));
                    let q1 = pt(&ins, &sv(&made["points"][i][1]));
                    let theta = corner_angle(q0, p, q1);
                    let d0 = len(sub(q0, p));
                    let d1 = len(sub(q1, p));
                    let want1 = match form {
                        "two" | "two held" => e,
                        "angle" | "angle held" => {
                            let al = alpha.to_radians();
                            d * al.psin() / (al + theta).psin()
                        }
                        _ => d,
                    };
                    if (d0 - d).abs() > 1e-9 * k || (d1 - want1).abs() > 1e-9 * k {
                        println!(
                            "FINDING {what}: corner {corner}: cut {d0} along the first and {d1} along the second, expected {d} and {want1}"
                        );
                    }
                    removed += 0.5 * d * want1 * theta.psin();
                }
                extrude(&mut s, depth, &what);
                prism(&mut s, tri - removed, depth, &what);
                full_regen(&mut s, &what);
            }
        }
    }
}

/// Acute and obtuse corners, a corner by a pair in both orders, a
/// corner of construction lines, a corner of ends made coincident, a
/// chamfer's corner rounded after it.
#[test]
fn p1_odd_corners() {
    let tag = "p1 odd";
    // A thin triangle: about 8 degrees at A, 114 at C.
    let a = (0.0, 0.0);
    let b = (60.0, 0.0);
    let c = (55.0, 8.0);
    let mut s = common::session();
    new_doc(&mut s, 1.0, false);
    ok(
        &mut s,
        tag,
        "sketch.polyline",
        json!({"sketch": "S", "points": [[a.0, a.1], [b.0, b.1], [c.0, c.1]], "closed": true}),
    );
    let r = 1.0;
    let made = ok(
        &mut s,
        tag,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e1", "e3"], "radius": r}),
    );
    println!("PROBE {tag} acute+obtuse: {}", short(&made));
    clean(&mut s, Some(7), tag);
    let area = shoelace(&[a, b, c])
        - fillet_cut(r, corner_angle(c, a, b))
        - fillet_cut(r, corner_angle(b, c, a));
    extrude(&mut s, 1.0, tag);
    prism(&mut s, area, 1.0, &format!("{tag} acute+obtuse fillet"));

    // A pair in both orders: the first named line gets `distance`.
    for pair in [json!([["e6", "e5"]]), json!([["e5", "e6"]])] {
        let what = format!("{tag} pair {pair}");
        let mut s = common::session();
        new_doc(&mut s, 1.0, false);
        ok(
            &mut s,
            &what,
            "sketch.polyline",
            json!({"sketch": "S", "points": [[0, 0], [40, 0], [40, 20], [0, 20]], "closed": true}),
        );
        let made = ok(
            &mut s,
            &what,
            "sketch.chamfer",
            json!({"sketch": "S", "corners": pair, "distance": 3, "second": 7}),
        );
        let ins = inspect(&mut s);
        let corner = pt(&ins, &sv(&made["corners"][0]));
        let first = sv(&made["sides"][0][0]);
        let q0 = pt(&ins, &sv(&made["points"][0][0]));
        let q1 = pt(&ins, &sv(&made["points"][0][1]));
        println!(
            "PROBE {what}: sides {} corner {corner:?} first-end {q0:?} ({}) second-end {q1:?} ({})",
            made["sides"],
            len(sub(q0, corner)),
            len(sub(q1, corner))
        );
        if sv(&made["sides"][0][0]) != sv(&pair[0][0]) {
            println!(
                "FINDING {what}: a pair is not taken as given: sides {}",
                made["sides"]
            );
        }
        if (len(sub(q0, corner)) - 3.0).abs() > 1e-9 {
            println!("FINDING {what}: distance not along the first line");
        }
        extrude(&mut s, 1.0, &what);
        prism(&mut s, 800.0 - 0.5 * 3.0 * 7.0, 1.0, &what);
    }

    // Construction lines: the arc is construction too.
    let what = format!("{tag} construction");
    let mut s = common::session();
    new_doc(&mut s, 1.0, false);
    ok(
        &mut s,
        &what,
        "sketch.polyline",
        json!({"sketch": "S", "points": [[0, 0], [40, 0], [40, 20]], "construction": true}),
    );
    let made = ok(
        &mut s,
        &what,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e2"], "radius": 5}),
    );
    let ins = inspect(&mut s);
    let arc = entity(&ins, &sv(&made["arcs"][0])).unwrap_or(Value::Null);
    if arc["construction"] != true {
        println!("FINDING {what}: arc of construction lines not construction: {arc}");
    } else {
        println!("PROBE {what}: arc construction {arc}");
    }
    refused(
        &mut s,
        "sketch.chamfer",
        json!({"sketch": "S", "corners": ["e1"], "distance": 1}),
        &format!("{what}: chamfer at an open end"),
    );

    // Ends made coincident: two separate lines tied at the corner.
    let what = format!("{tag} coincident ends");
    let mut s = common::session();
    new_doc(&mut s, 1.0, false);
    ok(
        &mut s,
        &what,
        "sketch.line",
        json!({"sketch": "S", "from": [0, 0], "to": [40, 0]}),
    );
    ok(
        &mut s,
        &what,
        "sketch.line",
        json!({"sketch": "S", "from": [40, 0], "to": [40, 20]}),
    );
    ok(
        &mut s,
        &what,
        "sketch.line",
        json!({"sketch": "S", "from": [40, 20], "to": [0, 20]}),
    );
    ok(
        &mut s,
        &what,
        "sketch.line",
        json!({"sketch": "S", "from": [0, 20], "to": [0, 0]}),
    );
    for (p, q) in [("e2", "e4"), ("e5", "e7"), ("e8", "e10"), ("e11", "e1")] {
        ok(
            &mut s,
            &what,
            "sketch.constrain",
            json!({"sketch": "S", "type": "coincident", "entities": [p, q]}),
        );
    }
    let before = clean(&mut s, None, &what);
    println!("PROBE {what}: dof before {}", before["dof"]);
    let made = ok(
        &mut s,
        &what,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e2", "e7"], "radius": 3}),
    );
    println!("PROBE {what}: fillet {}", short(&made));
    let after = clean(&mut s, None, &what);
    println!("PROBE {what}: dof after {}", after["dof"]);
    extrude(&mut s, 1.0, &what);
    prism(&mut s, 800.0 - 2.0 * fillet_cut(3.0, PI / 2.0), 1.0, &what);

    // A chamfer's corner rounded after it, and a fillet's corner cut again.
    let what = format!("{tag} chamfer then fillet");
    let mut s = common::session();
    new_doc(&mut s, 1.0, false);
    ok(
        &mut s,
        &what,
        "sketch.rect",
        json!({"sketch": "S", "from": [0, 0], "to": [40, 20]}),
    );
    let cutm = ok(
        &mut s,
        &what,
        "sketch.chamfer",
        json!({"sketch": "S", "corners": ["e3"], "distance": 6}),
    );
    // The cut's end on e5 is a corner of two lines now.
    let p0 = sv(&cutm["points"][0][0]);
    let made = ok(
        &mut s,
        &what,
        "sketch.fillet",
        json!({"sketch": "S", "corners": [p0], "radius": 1}),
    );
    println!("PROBE {what}: {}", short(&made));
    clean(&mut s, None, &what);
    extrude(&mut s, 1.0, &what);
    prism(
        &mut s,
        800.0 - 18.0 - fillet_cut(1.0, 3.0 * PI / 4.0),
        1.0,
        &what,
    );
    // The corner e3 again: no line ends there now.
    refused(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e3"], "radius": 1}),
        &format!("{what}: e3 again"),
    );
}

// ---------------------------------------------------------- P1 mirror

/// Mirrors of a whole closed triangle, a circle, a point, a half circle,
/// a live spline and a periodic spline about a sloped line, the axes and
/// a profile line, at three scales and on the turned plane: twice the
/// area, the images where the reflection puts them, construction flags.
#[test]
fn p1_mirror_forms() {
    for k in SCALES {
        for tilted in [false, true] {
            let tag = format!("p1m k {k} tilted {tilted}");
            // The sloped mirror line through (5k, 3k) at 30 degrees.
            let o = (5.0 * k, 3.0 * k);
            let u = (30.0_f64.to_radians().pcos(), 30.0_f64.to_radians().psin());
            let at = |a: f64, b: f64| (o.0 + a * u.0 - b * u.1, o.1 + a * u.1 + b * u.0);
            let reflect = |p: (f64, f64)| {
                let d = sub(p, o);
                let along = dot(d, u);
                let foot = (o.0 + u.0 * along, o.1 + u.1 * along);
                (2.0 * foot.0 - p.0, 2.0 * foot.1 - p.1)
            };
            let mut s = common::session();
            new_doc(&mut s, k, tilted);
            let m0 = at(-40.0 * k, 0.0);
            let m1 = at(40.0 * k, 0.0);
            let line = ok(
                &mut s,
                &tag,
                "sketch.line",
                json!({"sketch": "S", "from": [m0.0, m0.1], "to": [m1.0, m1.1], "construction": true}),
            );
            let mline = sv(&line["entity"]);
            // A whole triangle off the line, a circle, a point.
            let t = [
                at(5.0 * k, 4.0 * k),
                at(20.0 * k, 6.0 * k),
                at(10.0 * k, 15.0 * k),
            ];
            let tri = ok(
                &mut s,
                &tag,
                "sketch.polyline",
                json!({"sketch": "S", "points": [[t[0].0, t[0].1], [t[1].0, t[1].1], [t[2].0, t[2].1]], "closed": true}),
            );
            let cc = at(-20.0 * k, 8.0 * k);
            let circle = ok(
                &mut s,
                &tag,
                "sketch.circle",
                json!({"sketch": "S", "center": [cc.0, cc.1], "radius": 3.0 * k}),
            );
            let lone = at(-30.0 * k, 2.0 * k);
            let point = ok(
                &mut s,
                &tag,
                "sketch.point",
                json!({"sketch": "S", "at": [lone.0, lone.1]}),
            );
            // A half circle on the line: centre and ends on it.
            let hc = at(30.0 * k, 0.0);
            let hs = at(34.0 * k, 0.0);
            let he = at(26.0 * k, 0.0);
            let half = ok(
                &mut s,
                &tag,
                "sketch.arc",
                json!({"sketch": "S", "center": [hc.0, hc.1], "start": [hs.0, hs.1], "end": [he.0, he.1]}),
            );
            let diam = ok(
                &mut s,
                &tag,
                "sketch.line",
                json!({"sketch": "S", "from": [hs.0, hs.1], "to": [he.0, he.1], "construction": true}),
            );
            let before = clean(&mut s, None, &tag);
            let mut entities: Vec<String> =
                tri["lines"].as_array().unwrap().iter().map(sv).collect();
            entities.push(sv(&circle["entity"]));
            entities.push(sv(&point["entity"]));
            entities.push(sv(&half["entity"]));
            let made = ok(
                &mut s,
                &tag,
                "sketch.mirror",
                json!({"sketch": "S", "entities": entities, "about": mline}),
            );
            println!("PROBE {tag}: mirror {}", short(&made));
            let ins = clean(&mut s, None, &tag);
            println!(
                "PROBE {tag}: dof before {} after {}",
                before["dof"], ins["dof"]
            );
            // Each image point at the reflection of its original.
            for pair in made["points"].as_array().cloned().unwrap_or_default() {
                let p = pt(&ins, &sv(&pair[0]));
                let q = pt(&ins, &sv(&pair[1]));
                let want = reflect(p);
                if len(sub(q, want)) > 1e-9 * k {
                    println!(
                        "FINDING {tag}: image {} at {q:?}, reflection {want:?}",
                        pair[1]
                    );
                }
            }
            // The half circle and its image: a whole circle of radius 4k;
            // the triangle twice; the circle twice.
            let area = 2.0 * shoelace(&t) + 2.0 * PI * 9.0 * k * k + PI * 16.0 * k * k;
            extrude(&mut s, k, &tag);
            match body(&mut s, "Body") {
                Some((v, valid, b)) => {
                    let off = (v - area * k).abs() / (area * k);
                    if off > 1e-9 || !valid {
                        println!(
                            "FINDING {tag}: mirrored volume {v} valid {valid}, closed form {}",
                            area * k
                        );
                    } else {
                        println!("PROBE {tag}: mirrored volume right {v}");
                    }
                }
                None => println!(
                    "FINDING {tag}: no body: {}",
                    short(&feature_state(&mut s, "Body"))
                ),
            }
            full_regen(&mut s, &tag);
            // Undo, redo.
            let after = snapshot(&mut s);
        }
    }

    // A live spline and a periodic spline mirrored about y: the half
    // closed on the axis, twice, against the whole mirrored.
    for (kind, spline) in [
        (
            "live",
            json!({"sketch": "S", "through": [[0, -10], [12, -8], [18, 0], [12, 8], [0, 10]], "live": true}),
        ),
        (
            "control",
            json!({"sketch": "S", "control": [[0, -10], [14, -10], [20, 0], [14, 10], [0, 10]]}),
        ),
    ] {
        let what = format!("p1m spline {kind}");
        // The half closed by a line on the axis.
        let mut s = common::session();
        new_doc(&mut s, 1.0, false);
        let sp = ok(&mut s, &what, "sketch.spline", spline.clone());
        println!("PROBE {what}: spline {}", short(&sp));
        let ends: Vec<Value> = ["through", "control"]
            .iter()
            .filter_map(|k| sp[*k].as_array().cloned())
            .next()
            .unwrap_or_default();
        let first = ends.first().cloned().unwrap_or(Value::Null);
        let last = ends.last().cloned().unwrap_or(Value::Null);
        ok(
            &mut s,
            &what,
            "sketch.line",
            json!({"sketch": "S", "from": last, "to": first}),
        );
        extrude(&mut s, 1.0, &what);
        let half = body(&mut s, "Body").map(|b| b.0).unwrap_or(f64::NAN);
        // Mirrored.
        let mut s = common::session();
        new_doc(&mut s, 1.0, false);
        let sp = ok(&mut s, &what, "sketch.spline", spline.clone());
        let made = ok(
            &mut s,
            &what,
            "sketch.mirror",
            json!({"sketch": "S", "entities": [sv(&sp["entity"])], "about": "y"}),
        );
        println!("PROBE {what}: mirror {}", short(&made));
        clean(&mut s, None, &what);
        extrude(&mut s, 1.0, &what);
        match body(&mut s, "Body") {
            Some((v, valid, _)) => {
                if (v - 2.0 * half).abs() > 1e-9 * v.abs() || !valid {
                    println!(
                        "FINDING {what}: whole {v} valid {valid}, twice the half {}",
                        2.0 * half
                    );
                } else {
                    println!("PROBE {what}: whole {v} = twice the half");
                }
            }
            None => println!(
                "FINDING {what}: no body: {}",
                short(&feature_state(&mut s, "Body"))
            ),
        }
    }

    // A periodic spline (closed) mirrored: two closed curves, twice the
    // volume.
    let what = "p1m periodic";
    let mut s = common::session();
    new_doc(&mut s, 1.0, false);
    let sp = ok(
        &mut s,
        what,
        "sketch.spline",
        json!({"sketch": "S", "control": [[10, 0], [20, 5], [15, 15], [5, 10]], "closed": true}),
    );
    extrude(&mut s, 1.0, what);
    let one = body(&mut s, "Body").map(|b| b.0).unwrap_or(f64::NAN);
    ok(&mut s, what, "edit.undo", json!({}));
    let made = ok(
        &mut s,
        what,
        "sketch.mirror",
        json!({"sketch": "S", "entities": [sv(&sp["entity"])], "about": "y"}),
    );
    println!("PROBE {what}: {}", short(&made));
    extrude(&mut s, 1.0, what);
    match body(&mut s, "Body") {
        Some((v, valid, _)) if (v - 2.0 * one).abs() <= 1e-9 * v.abs() && valid => {
            println!("PROBE {what}: twice {v}");
        }
        other => println!(
            "FINDING {what}: {:?}, twice one {}",
            other.map(|o| (o.0, o.1)),
            2.0 * one
        ),
    }

    // About a profile line: the half's own closing line as the mirror.
    let what = "p1m about a profile line";
    let mut s = common::session();
    new_doc(&mut s, 1.0, false);
    ok(
        &mut s,
        what,
        "sketch.polyline",
        json!({"sketch": "S", "points": [[0, 0], [20, 0], [20, 10], [0, 15]], "closed": true}),
    );
    let made = ok(
        &mut s,
        what,
        "sketch.mirror",
        json!({"sketch": "S", "entities": ["e5", "e6", "e7"], "about": "e8"}),
    );
    println!("PROBE {what}: {}", short(&made));
    extrude(&mut s, 1.0, what);
    let st = feature_state(&mut s, "Body");
    println!(
        "PROBE {what}: extrude {} {} body {:?}",
        st["status"],
        cut(&st["error"].to_string(), 200),
        body(&mut s, "Body").map(|b| (b.0, b.1))
    );

    // The guide's two examples as written, and with w and h set.
    for vars in [false, true] {
        let what = format!("guide example 1 vars {vars}");
        let mut s = common::session();
        ok(&mut s, &what, "file.new", json!({"units": "mm"}));
        if vars {
            set(&mut s, "w", "40 mm");
            set(&mut s, "h", "20 mm");
        }
        ok(&mut s, &what, "sketch.create", json!({"name": "Plate"}));
        for (id, p) in [
            (
                "sketch.rect",
                json!({"sketch": "Plate", "from": [0, 0], "to": ["w", "h"]}),
            ),
            (
                "sketch.fillet",
                json!({"sketch": "Plate", "corners": ["e1", "e2", "e3"], "radius": "3 mm"}),
            ),
            (
                "sketch.chamfer",
                json!({"sketch": "Plate", "corners": ["e4"], "distance": 2, "angle": "30 deg"}),
            ),
        ] {
            match ex(&mut s, id, &p) {
                Ok(v) => println!(
                    "PROBE {what}: {id} status {} dof {} error {}",
                    v["status"],
                    v["dof"],
                    cut(&v["error"].to_string(), 200)
                ),
                Err(e) => println!("PROBE {what}: {id} refused: {}", cut(&e, 300)),
            }
        }
        if vars {
            ok(
                &mut s,
                &what,
                "feature.extrude",
                json!({"sketch": "Plate", "distance": 1, "name": "Body"}),
            );
            let along = 2.0 * 30.0_f64.to_radians().ptan();
            let area = 800.0 - 3.0 * fillet_cut(3.0, PI / 2.0) - 0.5 * 2.0 * along;
            prism(&mut s, area, 1.0, &what);
        }
    }
    let what = "guide example 2";
    let mut s = common::session();
    ok(&mut s, what, "file.new", json!({"units": "mm"}));
    ok(&mut s, what, "sketch.create", json!({"name": "Half"}));
    ok(
        &mut s,
        what,
        "sketch.polyline",
        json!({"sketch": "Half", "points": [[0, 0], [20, 0], [20, 10], [0, 15]]}),
    );
    let m = ok(
        &mut s,
        what,
        "sketch.mirror",
        json!({"sketch": "Half", "entities": ["e5", "e6", "e7"], "about": "y"}),
    );
    println!("PROBE {what}: {}", short(&m));
    ok(
        &mut s,
        what,
        "feature.extrude",
        json!({"sketch": "Half", "distance": 1, "name": "Body"}),
    );
    prism(&mut s, 2.0 * (200.0 + 0.5 * 20.0 * 5.0), 1.0, what);
}

// ------------------------------------------------------------------ P2

/// A held rectangle with its four corners rounded by `r`, driven through
/// states that cannot be drawn and back, in small steps and large ones,
/// one variable at a time, at three scales (the last on the turned plane).
#[test]
fn p2_fold_fillet_rect() {
    for (k, tilted) in [(1.0, false), (1e-3, false), (1e3, true)] {
        let tag = format!("p2 fillet4 k {k} tilted {tilted}");
        let depth = 5.0 * k;
        let fresh = |s: &mut Session| {
            new_doc(s, k, tilted);
            set(s, "w", &mm(40.0 * k));
            set(s, "h", &mm(20.0 * k));
            set(s, "r", &mm(3.0 * k));
            ok(
                s,
                "rect",
                "sketch.rect",
                json!({"sketch": "S", "from": ["0 mm", "0 mm"], "to": ["w", "h"]}),
            );
            ok(
                s,
                "fillet",
                "sketch.fillet",
                json!({"sketch": "S", "corners": ["e1", "e2", "e3", "e4"], "radius": "r"}),
            );
            ok(
                s,
                "extrude",
                "feature.extrude",
                json!({"sketch": "S", "distance": depth, "name": "Body"}),
            );
        };
        let rounded = |w: f64, h: f64, r: f64| -> Option<f64> {
            if r > 0.0 && 2.0 * r < w && 2.0 * r < h {
                Some((w * h - (4.0 - PI) * r * r) * k * k)
            } else {
                None
            }
        };
        let sequences: Vec<(&str, Vec<(&str, f64)>)> = vec![
            (
                "r through 0",
                vec![
                    ("r", 1.0),
                    ("r", 0.1),
                    ("r", 0.0),
                    ("r", -1.0),
                    ("r", 0.1),
                    ("r", 3.0),
                ],
            ),
            (
                "r small steps past half h",
                vec![
                    ("r", 9.0),
                    ("r", 9.9),
                    ("r", 9.99),
                    ("r", 10.0),
                    ("r", 10.01),
                    ("r", 12.0),
                    ("r", 15.0),
                    ("r", 25.0),
                    ("r", 9.0),
                    ("r", 3.0),
                ],
            ),
            ("r one step to 12 and back", vec![("r", 12.0), ("r", 3.0)]),
            ("r one step to 30 and back", vec![("r", 30.0), ("r", 3.0)]),
            ("r one step to -3 and back", vec![("r", -3.0), ("r", 3.0)]),
            ("r to 0 and back", vec![("r", 0.0), ("r", 3.0)]),
            (
                "w small steps through 0",
                vec![
                    ("w", 20.0),
                    ("w", 10.0),
                    ("w", 6.5),
                    ("w", 6.0),
                    ("w", 5.0),
                    ("w", 0.0),
                    ("w", -10.0),
                    ("w", -40.0),
                    ("w", -10.0),
                    ("w", 0.0),
                    ("w", 10.0),
                    ("w", 40.0),
                ],
            ),
            (
                "w one step to -40 and back",
                vec![("w", -40.0), ("w", 40.0)],
            ),
            ("w one step to 5 and back", vec![("w", 5.0), ("w", 40.0)]),
            ("h one step to 4 and back", vec![("h", 4.0), ("h", 20.0)]),
            (
                "h through 0",
                vec![
                    ("h", 6.1),
                    ("h", 6.0),
                    ("h", 3.0),
                    ("h", 0.0),
                    ("h", -20.0),
                    ("h", 20.0),
                ],
            ),
            (
                "x10 then x0.1 one at a time",
                vec![
                    ("w", 400.0),
                    ("h", 200.0),
                    ("r", 30.0),
                    ("w", 40.0),
                    ("h", 20.0),
                    ("r", 3.0),
                ],
            ),
            (
                "x0.1 first",
                vec![
                    ("r", 30.0),
                    ("w", 400.0),
                    ("h", 200.0),
                    ("h", 20.0),
                    ("w", 40.0),
                    ("r", 3.0),
                ],
            ),
            (
                "r grows with h",
                vec![("h", 200.0), ("r", 15.0), ("h", 20.0), ("r", 3.0)],
            ),
        ];
        for (name, steps) in sequences {
            let mut s = common::session();
            fresh(&mut s);
            let (mut w, mut h, mut r) = (40.0, 20.0, 3.0);
            state(
                &mut s,
                rounded(w, h, r),
                false,
                depth,
                &format!("{tag} [{name}] start"),
            );
            for (var, value) in steps {
                match var {
                    "w" => w = value,
                    "h" => h = value,
                    _ => r = value,
                }
                set(&mut s, var, &mm(value * k));
                // A negative width turns the rectangle round: a rectangle
                // all the same, which the solve may or may not reach.
                let (want, either) = if w < 0.0 && h > 0.0 {
                    (rounded(-w, h, r), true)
                } else if h < 0.0 && w > 0.0 {
                    (rounded(w, -h, r), true)
                } else {
                    (rounded(w, h, r), false)
                };
                state(
                    &mut s,
                    want,
                    either,
                    depth,
                    &format!("{tag} [{name}] {var}={value} (w {w} h {h} r {r})"),
                );
            }
            full_regen(&mut s, &tag);
        }
    }
}

/// One corner of a held rectangle rounded, its radius past the side.
#[test]
fn p2_fold_fillet_one_corner() {
    for (k, tilted) in [(1.0, false), (1e3, true)] {
        let tag = format!("p2 fillet1 k {k} tilted {tilted}");
        let depth = k;
        let one = |w: f64, h: f64, r: f64| -> Option<f64> {
            if r > 0.0 && r < w && r < h {
                Some((w * h - fillet_cut(r, PI / 2.0)) * k * k)
            } else {
                None
            }
        };
        for (name, steps) in [
            (
                "r past h and back",
                vec![
                    (15.0, 40.0),
                    (19.9, 40.0),
                    (20.0, 40.0),
                    (25.0, 40.0),
                    (39.0, 40.0),
                    (45.0, 40.0),
                    (3.0, 40.0),
                ],
            ),
            ("r one step past", vec![(25.0, 40.0), (3.0, 40.0)]),
            (
                "w below r",
                vec![
                    (3.0, 10.0),
                    (3.0, 3.0),
                    (3.0, 2.0),
                    (3.0, -5.0),
                    (3.0, 40.0),
                ],
            ),
        ] {
            let mut s = common::session();
            new_doc(&mut s, k, tilted);
            set(&mut s, "w", &mm(40.0 * k));
            set(&mut s, "h", &mm(20.0 * k));
            set(&mut s, "r", &mm(3.0 * k));
            ok(
                &mut s,
                &tag,
                "sketch.rect",
                json!({"sketch": "S", "from": ["0 mm", "0 mm"], "to": ["w", "h"]}),
            );
            ok(
                &mut s,
                &tag,
                "sketch.fillet",
                json!({"sketch": "S", "corners": ["e3"], "radius": "r"}),
            );
            ok(
                &mut s,
                &tag,
                "feature.extrude",
                json!({"sketch": "S", "distance": depth, "name": "Body"}),
            );
            state(
                &mut s,
                one(40.0, 20.0, 3.0),
                false,
                depth,
                &format!("{tag} [{name}] start"),
            );
            for (r, w) in steps {
                set(&mut s, "r", &mm(r * k));
                set(&mut s, "w", &mm(w * k));
                let (want, either) = if w < 0.0 {
                    (one(-w, 20.0, r), true)
                } else {
                    (one(w, 20.0, r), false)
                };
                state(
                    &mut s,
                    want,
                    either,
                    depth,
                    &format!("{tag} [{name}] r {r} w {w}"),
                );
            }
        }
    }
}

/// A held corner of a held angle `t`, rounded by `r` and cut by `d`, the
/// angle through 0 and a half turn, flipped, and back.
#[test]
fn p2_fold_corner_angle() {
    for (k, tilted) in [(1.0, false), (1e3, true)] {
        let depth = k;
        for form in ["fillet", "chamfer", "chamfer angle"] {
            let tag = format!("p2 angle {form} k {k} tilted {tilted}");
            let big = 40.0;
            let r = 2.0;
            let d = 3.0;
            let alpha = 30.0_f64;
            // The triangle P (0, 0), B (L, 0), C (L cos t, L sin t), its
            // corner at P rounded or cut.
            let want = |t_deg: f64| -> Option<f64> {
                let t = t_deg.to_radians();
                let theta = t.psin().patan2(t.pcos()).abs();
                if theta < 1e-9 || (PI - theta) < 1e-9 {
                    return None;
                }
                let tri = 0.5 * big * big * theta.psin();
                let cut = match form {
                    "fillet" => {
                        let along = r / (theta / 2.0).ptan();
                        if along >= big {
                            return None;
                        }
                        fillet_cut(r, theta)
                    }
                    "chamfer" => {
                        if d >= big {
                            return None;
                        }
                        0.5 * d * d * theta.psin()
                    }
                    _ => {
                        let al = alpha.to_radians();
                        if al + theta >= PI {
                            return None;
                        }
                        let second = d * al.psin() / (al + theta).psin();
                        if second >= big {
                            return None;
                        }
                        0.5 * d * second * theta.psin()
                    }
                };
                Some((tri - cut) * k * k)
            };
            for (name, steps) in [
                (
                    "down through 0",
                    vec![30.0, 10.0, 5.0, 3.0, 1.0, 0.0, -10.0, -30.0, 30.0],
                ),
                (
                    "up through 180",
                    vec![120.0, 170.0, 179.0, 180.0, 190.0, 120.0, 60.0],
                ),
                ("one step flipped", vec![-60.0, 60.0]),
                ("one step 300", vec![300.0, 60.0]),
                ("one step 179.9", vec![179.9, 60.0]),
            ] {
                let mut s = common::session();
                new_doc(&mut s, k, tilted);
                set(&mut s, "L", &mm(big * k));
                set(&mut s, "t", "60 deg");
                set(&mut s, "r", &mm(r * k));
                set(&mut s, "d", &mm(d * k));
                set(&mut s, "a", &format!("{alpha} deg"));
                ok(
                    &mut s,
                    &tag,
                    "sketch.polyline",
                    json!({"sketch": "S", "points": [["0 mm", "0 mm"], ["L", "0 mm"], ["L * cos(t)", "L * sin(t)"]], "closed": true}),
                );
                let made = match form {
                    "fillet" => ok(
                        &mut s,
                        &tag,
                        "sketch.fillet",
                        json!({"sketch": "S", "corners": ["e1"], "radius": "r"}),
                    ),
                    "chamfer" => ok(
                        &mut s,
                        &tag,
                        "sketch.chamfer",
                        json!({"sketch": "S", "corners": ["e1"], "distance": "d"}),
                    ),
                    _ => ok(
                        &mut s,
                        &tag,
                        "sketch.chamfer",
                        json!({"sketch": "S", "corners": ["e1"], "distance": "d", "angle": "a"}),
                    ),
                };
                ok(
                    &mut s,
                    &tag,
                    "feature.extrude",
                    json!({"sketch": "S", "distance": depth, "name": "Body"}),
                );
                state(
                    &mut s,
                    want(60.0),
                    false,
                    depth,
                    &format!("{tag} [{name}] start"),
                );
                for t in steps {
                    let t: f64 = t;
                    set(&mut s, "t", &format!("{t} deg"));
                    let flipped = t.to_radians().psin() < 0.0;
                    let th = t.to_radians().psin().patan2(t.to_radians().pcos()).abs();
                    let thin = th < 2.0_f64.to_radians() || th > 178.0_f64.to_radians();
                    state(
                        &mut s,
                        want(t),
                        flipped || thin,
                        depth,
                        &format!("{tag} [{name}] t {t}"),
                    );
                }
            }
        }
    }
}

/// Held chamfers of a held rectangle in each form, their sizes through 0,
/// past what fits, negative, and back.
#[test]
fn p2_fold_chamfer() {
    for (k, tilted) in [(1.0, false), (1e-3, false), (1e3, true)] {
        let depth = k;
        for form in ["one", "two", "angle"] {
            let tag = format!("p2 chamfer {form} k {k} tilted {tilted}");
            // Corners e1 [e8, e5], e2 [e6, e7], e3 [e5, e6], e4 [e7, e8]:
            // the first line gets d, the second e (or d tan a).
            let want = |w: f64, h: f64, d: f64, e: f64, a: f64| -> Option<f64> {
                if !(w > 0.0 && h > 0.0 && d > 0.0) {
                    return None;
                }
                let second = match form {
                    "one" => d,
                    "two" => e,
                    _ => {
                        if !(a > 0.0 && a < 90.0) {
                            return None;
                        }
                        d * a.to_radians().ptan()
                    }
                };
                if !(second > 0.0) {
                    return None;
                }
                // Each side has one d and one second.
                if d + second >= w.min(h) {
                    return None;
                }
                Some((w * h - 2.0 * d * second) * k * k)
            };
            let seqs: Vec<(&str, Vec<(&str, f64)>)> = match form {
                "one" => vec![
                    (
                        "d through 0",
                        vec![("d", 1.0), ("d", 0.0), ("d", -1.0), ("d", 1.0), ("d", 3.0)],
                    ),
                    (
                        "d past half h",
                        vec![
                            ("d", 9.9),
                            ("d", 10.0),
                            ("d", 12.0),
                            ("d", 25.0),
                            ("d", 3.0),
                        ],
                    ),
                    (
                        "d one step",
                        vec![("d", 15.0), ("d", 3.0), ("d", -3.0), ("d", 3.0)],
                    ),
                    (
                        "h below",
                        vec![
                            ("h", 7.0),
                            ("h", 6.0),
                            ("h", 2.0),
                            ("h", 0.0),
                            ("h", -20.0),
                            ("h", 20.0),
                        ],
                    ),
                ],
                "two" => vec![
                    (
                        "e through 0",
                        vec![("e", 1.0), ("e", 0.0), ("e", -2.0), ("e", 5.0)],
                    ),
                    (
                        "e past",
                        vec![("e", 16.9), ("e", 17.0), ("e", 30.0), ("e", 5.0)],
                    ),
                    ("e one step", vec![("e", 40.0), ("e", 5.0)]),
                ],
                _ => vec![
                    (
                        "a up",
                        vec![
                            ("a", 60.0),
                            ("a", 75.0),
                            ("a", 79.0),
                            ("a", 80.0),
                            ("a", 85.0),
                            ("a", 89.9),
                            ("a", 90.0),
                            ("a", 100.0),
                            ("a", 30.0),
                        ],
                    ),
                    (
                        "a through 0",
                        vec![("a", 10.0), ("a", 0.0), ("a", -30.0), ("a", 30.0)],
                    ),
                    (
                        "a one step",
                        vec![("a", 170.0), ("a", 30.0), ("a", -30.0), ("a", 30.0)],
                    ),
                    ("d through 0", vec![("d", 0.0), ("d", -3.0), ("d", 3.0)]),
                ],
            };
            for (name, steps) in seqs {
                let mut s = common::session();
                new_doc(&mut s, k, tilted);
                set(&mut s, "w", &mm(40.0 * k));
                set(&mut s, "h", &mm(20.0 * k));
                set(&mut s, "d", &mm(3.0 * k));
                set(&mut s, "e", &mm(5.0 * k));
                set(&mut s, "a", "30 deg");
                ok(
                    &mut s,
                    &tag,
                    "sketch.rect",
                    json!({"sketch": "S", "from": ["0 mm", "0 mm"], "to": ["w", "h"]}),
                );
                let params = match form {
                    "one" => {
                        json!({"sketch": "S", "corners": ["e1", "e2", "e3", "e4"], "distance": "d"})
                    }
                    "two" => {
                        json!({"sketch": "S", "corners": ["e1", "e2", "e3", "e4"], "distance": "d", "second": "e"})
                    }
                    _ => {
                        json!({"sketch": "S", "corners": ["e1", "e2", "e3", "e4"], "distance": "d", "angle": "a"})
                    }
                };
                ok(&mut s, &tag, "sketch.chamfer", params);
                ok(
                    &mut s,
                    &tag,
                    "feature.extrude",
                    json!({"sketch": "S", "distance": depth, "name": "Body"}),
                );
                let (mut w, mut h, mut d, mut e, mut a) = (40.0, 20.0, 3.0, 5.0, 30.0);
                state(
                    &mut s,
                    want(w, h, d, e, a),
                    false,
                    depth,
                    &format!("{tag} [{name}] start"),
                );
                for (var, value) in steps {
                    match var {
                        "w" => w = value,
                        "h" => h = value,
                        "d" => d = value,
                        "e" => e = value,
                        _ => a = value,
                    }
                    if var == "a" {
                        set(&mut s, "a", &format!("{value} deg"));
                    } else {
                        set(&mut s, var, &mm(value * k));
                    }
                    let either = h < 0.0;
                    let wanted = if h < 0.0 {
                        want(w, -h, d, e, a)
                    } else {
                        want(w, h, d, e, a)
                    };
                    state(
                        &mut s,
                        wanted,
                        either,
                        depth,
                        &format!("{tag} [{name}] {var}={value}"),
                    );
                }
            }
        }
    }
}

/// Free drawings dragged: a corner of a rounded rectangle and of a cut
/// one, far and back.
#[test]
fn p2_drag() {
    for form in ["fillet", "chamfer"] {
        let tag = format!("p2 drag {form}");
        let mut s = common::session();
        new_doc(&mut s, 1.0, false);
        ok(
            &mut s,
            &tag,
            "sketch.rect",
            json!({"sketch": "S", "from": [0, 0], "to": [40, 20]}),
        );
        let made = if form == "fillet" {
            ok(
                &mut s,
                &tag,
                "sketch.fillet",
                json!({"sketch": "S", "corners": ["e1", "e2", "e3", "e4"], "radius": "3 mm"}),
            )
        } else {
            ok(
                &mut s,
                &tag,
                "sketch.chamfer",
                json!({"sketch": "S", "corners": ["e1", "e2", "e3", "e4"], "distance": "3 mm"}),
            )
        };
        ok(
            &mut s,
            &tag,
            "feature.extrude",
            json!({"sketch": "S", "distance": 1, "name": "Body"}),
        );
        let cutoff = if form == "fillet" {
            (4.0 - PI) * 9.0
        } else {
            18.0
        };
        for (to, back) in [
            ((50.0, 30.0), false),
            ((10.0, 8.0), false),
            ((5.0, 5.0), false),
            ((-20.0, 10.0), false),
            ((40.0, 20.0), true),
        ] {
            let r = ex(
                &mut s,
                "sketch.edit",
                &json!({"sketch": "S", "entity": "e2", "at": [to.0, to.1]}),
            );
            let ins = inspect(&mut s);
            let p1 = pt(&ins, "e1");
            let p2 = pt(&ins, "e2");
            let (w, h) = ((p2.0 - p1.0).abs(), (p2.1 - p1.1).abs());
            let drawable = w > 6.0 && h > 6.0;
            let want = if drawable { Some(w * h - cutoff) } else { None };
            let msg = match &r {
                Ok(v) => format!("edit ok dof {}", v["dof"]),
                Err(e) => format!("edit refused {}", cut(e, 200)),
            };
            state(
                &mut s,
                want,
                !back,
                1.0,
                &format!("{tag} e2 to {to:?} ({msg}; solved {w} x {h})"),
            );
        }
    }
}

// ---------------------------------------------------------- P2 mirror

/// A mirrored half held by variables: its sizes through 0 and negative,
/// the mirror line turned through the copy (the half held in the line's
/// frame, and the half held by fixed coordinates), and back.
#[test]
fn p2_mirror_fold() {
    for (k, tilted) in [(1.0, false), (1e3, true)] {
        // (a) A half rectangle held about y, sizes through 0.
        let tag = format!("p2m sizes k {k} tilted {tilted}");
        let mut s = common::session();
        new_doc(&mut s, k, tilted);
        set(&mut s, "wide", &mm(15.0 * k));
        set(&mut s, "tall", &mm(20.0 * k));
        ok(
            &mut s,
            &tag,
            "sketch.polyline",
            json!({"sketch": "S", "points": [["0 mm", "0 mm"], ["wide", "0 mm"], ["wide", "tall"], ["0 mm", "tall"]]}),
        );
        let m = ok(
            &mut s,
            &tag,
            "sketch.mirror",
            json!({"sketch": "S", "entities": ["e5", "e6", "e7"], "about": "y"}),
        );
        println!("PROBE {tag}: {}", short(&m));
        clean(&mut s, Some(0), &tag);
        ok(
            &mut s,
            &tag,
            "feature.extrude",
            json!({"sketch": "S", "distance": k, "name": "Body"}),
        );
        let (mut wide, mut tall) = (15.0, 20.0);
        for (var, value) in [
            ("wide", 5.0),
            ("wide", 0.0),
            ("wide", -15.0),
            ("wide", 15.0),
            ("tall", 0.0),
            ("tall", -20.0),
            ("tall", 20.0),
            ("wide", -15.0),
            ("tall", -20.0),
            ("wide", 15.0),
            ("tall", 20.0),
        ] {
            if var == "wide" {
                wide = value
            } else {
                tall = value
            }
            set(&mut s, var, &mm(value * k));
            let want = if wide != 0.0 && tall != 0.0 {
                Some(2.0 * (wide * tall).abs() * k * k)
            } else {
                None
            };
            state(&mut s, want, false, k, &format!("{tag} {var}={value}"));
        }

        // (b) The half held in the frame of a mirror line turned by m.
        let tag = format!("p2m line turned, half in its frame, k {k} tilted {tilted}");
        let mut s = common::session();
        new_doc(&mut s, k, tilted);
        set(&mut s, "ang", "90 deg");
        set(&mut s, "L", &mm(k));
        let fp = |u: f64, v: f64| {
            json!([
                format!("({u}) * L * cos(ang) - ({v}) * L * sin(ang)"),
                format!("({u}) * L * sin(ang) + ({v}) * L * cos(ang)")
            ])
        };
        let line = ok(
            &mut s,
            &tag,
            "sketch.line",
            json!({"sketch": "S", "from": fp(-5.0, 0.0), "to": fp(40.0, 0.0), "construction": true}),
        );
        let mline = sv(&line["entity"]);
        // The half on the right of the line (v < 0): a trapezoid.
        let poly = ok(
            &mut s,
            &tag,
            "sketch.polyline",
            json!({"sketch": "S", "points": [fp(0.0, 0.0), fp(0.0, -15.0), fp(20.0, -10.0), fp(20.0, 0.0)]}),
        );
        let lines: Vec<String> = poly["lines"].as_array().unwrap().iter().map(sv).collect();
        let m = ok(
            &mut s,
            &tag,
            "sketch.mirror",
            json!({"sketch": "S", "entities": lines, "about": mline}),
        );
        println!("PROBE {tag}: {}", short(&m));
        clean(&mut s, Some(0), &tag);
        ok(
            &mut s,
            &tag,
            "feature.extrude",
            json!({"sketch": "S", "distance": k, "name": "Body"}),
        );
        let area = 2.0 * shoelace(&[(0.0, 0.0), (0.0, -15.0), (20.0, -10.0), (20.0, 0.0)]) * k * k;
        for mdeg in [60.0, 0.0, -30.0, -90.0, 90.0, 270.0, 90.0, -89.0, 91.0] {
            set(&mut s, "ang", &format!("{mdeg} deg"));
            state(&mut s, Some(area), false, k, &format!("{tag} m={mdeg}"));
        }

        // (c) The half held by fixed coordinates, the line turned: the
        // shared points stay; the images reflect about the turned line.
        let tag = format!("p2m line turned, half fixed, k {k} tilted {tilted}");
        let mut s = common::session();
        new_doc(&mut s, k, tilted);
        set(&mut s, "ang", "90 deg");
        set(&mut s, "L", &mm(k));
        let line = ok(
            &mut s,
            &tag,
            "sketch.line",
            json!({"sketch": "S", "from": fp(-5.0, 0.0), "to": fp(40.0, 0.0), "construction": true}),
        );
        let mline = sv(&line["entity"]);
        let p = |x: f64, y: f64| json!([mm(x * k), mm(y * k)]);
        // At m = 90 the line is the y axis; the half on its right.
        let poly = ok(
            &mut s,
            &tag,
            "sketch.polyline",
            json!({"sketch": "S", "points": [p(0.0, 0.0), p(15.0, 0.0), p(10.0, 20.0), p(0.0, 20.0)]}),
        );
        let lines: Vec<String> = poly["lines"].as_array().unwrap().iter().map(sv).collect();
        let m = ok(
            &mut s,
            &tag,
            "sketch.mirror",
            json!({"sketch": "S", "entities": lines, "about": mline}),
        );
        println!("PROBE {tag}: {}", short(&m));
        clean(&mut s, Some(0), &tag);
        ok(
            &mut s,
            &tag,
            "feature.extrude",
            json!({"sketch": "S", "distance": k, "name": "Body"}),
        );
        let area = 2.0 * shoelace(&[(0.0, 0.0), (15.0, 0.0), (10.0, 20.0), (0.0, 20.0)]) * k * k;
        state(&mut s, Some(area), false, k, &format!("{tag} m=90"));
        for mdeg in [85.0, 60.0, 90.0] {
            set(&mut s, "ang", &format!("{mdeg} deg"));
            let ins = inspect(&mut s);
            // Is each image the reflection of its original about the line
            // as solved, and are the shared points on it?
            let l = entity(&ins, &mline).unwrap_or(Value::Null);
            let a = pt(&ins, &sv(&l["start"]));
            let b = pt(&ins, &sv(&l["end"]));
            let u = sub(b, a);
            let un = (u.0 / len(u), u.1 / len(u));
            let mut worst: f64 = 0.0;
            for pair in m["points"].as_array().cloned().unwrap_or_default() {
                let o = pt(&ins, &sv(&pair[0]));
                let q = pt(&ins, &sv(&pair[1]));
                let along = dot(sub(o, a), un);
                let foot = (a.0 + un.0 * along, a.1 + un.1 * along);
                let want = (2.0 * foot.0 - o.0, 2.0 * foot.1 - o.1);
                worst = worst.max(len(sub(q, want)));
            }
            let sh = state(
                &mut s,
                if mdeg == 90.0 { Some(area) } else { None },
                false,
                k,
                &format!("{tag} m={mdeg}"),
            );
            println!(
                "PROBE {tag} m={mdeg}: {} worst image off its reflection {worst:e}",
                sketch_line(&ins)
            );
            if ins["status"] == "ok" && mdeg != 90.0 {
                println!(
                    "FINDING DETACHED {tag} m={mdeg}: the line turned off the shared points and the sketch is ok (worst image off {worst:e})"
                );
            }
        }

        // (d) A free half and free line: drags of an original, of the
        // line's end through the copy, and back.
        let tag = format!("p2m drags k {k} tilted {tilted}");
        let mut s = common::session();
        new_doc(&mut s, k, tilted);
        let line = ok(
            &mut s,
            &tag,
            "sketch.line",
            json!({"sketch": "S", "from": [0.0, -5.0 * k], "to": [0.0, 40.0 * k], "construction": true}),
        );
        let mline = sv(&line["entity"]);
        let poly = ok(
            &mut s,
            &tag,
            "sketch.polyline",
            json!({"sketch": "S", "points": [[0.0, 0.0], [15.0 * k, 0.0], [10.0 * k, 20.0 * k], [0.0, 20.0 * k]]}),
        );
        let lines: Vec<String> = poly["lines"].as_array().unwrap().iter().map(sv).collect();
        let pts: Vec<String> = poly["points"].as_array().unwrap().iter().map(sv).collect();
        let m = ok(
            &mut s,
            &tag,
            "sketch.mirror",
            json!({"sketch": "S", "entities": lines, "about": mline}),
        );
        let ins = clean(&mut s, None, &tag);
        println!("PROBE {tag}: mirror {} dof {}", short(&m), ins["dof"]);
        ok(
            &mut s,
            &tag,
            "feature.extrude",
            json!({"sketch": "S", "distance": k, "name": "Body"}),
        );
        let line_end = sv(&entity(&ins, &mline).unwrap_or(Value::Null)["end"]);
        for (who, to, back) in [
            (pts[1].clone(), (18.0 * k, 3.0 * k), false),
            (line_end.clone(), (10.0 * k, 40.0 * k), false),
            (line_end.clone(), (30.0 * k, 30.0 * k), false),
            (line_end.clone(), (40.0 * k, 0.0), false),
            (line_end.clone(), (0.0, 40.0 * k), true),
        ] {
            let r = ex(
                &mut s,
                "sketch.edit",
                &json!({"sketch": "S", "entity": who, "at": [to.0, to.1]}),
            );
            let ins = inspect(&mut s);
            let l = entity(&ins, &mline).unwrap_or(Value::Null);
            let a = pt(&ins, &sv(&l["start"]));
            let b = pt(&ins, &sv(&l["end"]));
            let u = sub(b, a);
            let un = (u.0 / len(u), u.1 / len(u));
            let mut worst: f64 = 0.0;
            for pair in m["points"].as_array().cloned().unwrap_or_default() {
                let o = pt(&ins, &sv(&pair[0]));
                let q = pt(&ins, &sv(&pair[1]));
                let along = dot(sub(o, a), un);
                let foot = (a.0 + un.0 * along, a.1 + un.1 * along);
                let want = (2.0 * foot.0 - o.0, 2.0 * foot.1 - o.1);
                worst = worst.max(len(sub(q, want)));
            }
            let half: Vec<(f64, f64)> = pts.iter().map(|p| pt(&ins, p)).collect();
            // The half on one side of the line: twice its area.
            let side: Vec<f64> = half.iter().map(|p| cross(un, sub(*p, a))).collect();
            let one_side =
                side.iter().all(|c| *c <= 1e-9 * k) || side.iter().all(|c| *c >= -1e-9 * k);
            let want = if one_side {
                Some(2.0 * shoelace(&half))
            } else {
                None
            };
            let msg = match &r {
                Ok(v) => format!("edit ok dof {}", v["dof"]),
                Err(e) => format!("edit refused {}", cut(e, 200)),
            };
            if worst > 1e-9 * k && ins["status"] == "ok" {
                println!(
                    "FINDING {tag}: after dragging {who} to {to:?} an image is {worst:e} off the reflection, sketch ok"
                );
            }
            state(
                &mut s,
                want,
                true,
                k,
                &format!(
                    "{tag} drag {who} to {to:?} ({msg}; worst {worst:e}; one side {one_side})"
                ),
            );
        }
    }
}

// ------------------------------------------------------------------ P3

/// Undo and redo after each command restore the sketch exactly; a saved
/// file opened in a fresh session is the same sketch and body; upstream
/// edits (deleting the corner's line, its point, the arc, the mirror
/// line) are refused or repaired in words, never a panic.
#[test]
fn p3_history() {
    // The five commands, each next one's ids from the answers before.
    fn steps(s: &mut Session, history: &mut Vec<(Value, Value)>, what: &str) -> Vec<String> {
        let mut names = Vec::new();
        let mut step =
            |s: &mut Session, id: &str, p: Value, history: &mut Vec<(Value, Value)>| -> Value {
                let out = ex(s, id, &p);
                println!(
                    "PROBE {what} {id}: {}",
                    match &out {
                        Ok(v) => short(v),
                        Err(e) => cut(e, 300),
                    }
                );
                history.push(snapshot(s));
                names.push(id.to_string());
                out.unwrap_or(Value::Null)
            };
        step(
            s,
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e3", "e2"], "radius": "r"}),
            history,
        );
        let c = step(
            s,
            "sketch.chamfer",
            json!({"sketch": "S", "corners": ["e4"], "distance": "d", "angle": "30 deg"}),
            history,
        );
        let poly = step(
            s,
            "sketch.polyline",
            json!({"sketch": "S", "points": [[0, 30], [10, 30], [10, 40], [0, 45]]}),
            history,
        );
        step(
            s,
            "sketch.mirror",
            json!({"sketch": "S", "entities": poly["lines"].clone(), "about": "y"}),
            history,
        );
        step(
            s,
            "sketch.mirror",
            json!({"sketch": "S", "entities": [c["lines"][0].clone()], "about": "x"}),
            history,
        );
        names
    }
    let setup = |s: &mut Session| {
        set(s, "r", "3 mm");
        set(s, "d", "2 mm");
        set(s, "w", "40 mm");
        ok(
            s,
            "p3",
            "sketch.rect",
            json!({"sketch": "S", "from": ["0 mm", "0 mm"], "to": ["w", "20 mm"]}),
        );
        // A midpoint on the bottom, rewired by the fillet.
        ok(
            s,
            "p3",
            "sketch.point",
            json!({"sketch": "S", "at": [20, 0]}),
        );
        ok(
            s,
            "p3",
            "sketch.constrain",
            json!({"sketch": "S", "type": "midpoint", "entities": ["e9", "e5"]}),
        );
        ok(
            s,
            "p3",
            "feature.extrude",
            json!({"sketch": "S", "distance": 2, "name": "Body"}),
        );
    };
    // Undo and redo.
    let mut s = common::session();
    new_doc(&mut s, 1.0, false);
    setup(&mut s);
    let mut history = vec![snapshot(&mut s)];
    let names = steps(&mut s, &mut history, "p3");
    let vol = body(&mut s, "Body").map(|b| b.0);
    // Undo all, compare each; redo all, compare each.
    for i in (0..names.len()).rev() {
        ok(&mut s, "p3", "edit.undo", json!({}));
        if snapshot(&mut s) != history[i] {
            println!(
                "FINDING p3: undo of step {i} ({}) does not restore the sketch",
                names[i]
            );
        }
    }
    for i in 0..names.len() {
        ok(&mut s, "p3", "edit.redo", json!({}));
        if snapshot(&mut s) != history[i + 1] {
            println!(
                "FINDING p3: redo of step {i} ({}) does not restore the sketch",
                names[i]
            );
        }
    }
    if body(&mut s, "Body").map(|b| b.0) != vol {
        println!("FINDING p3: body after redo differs");
    }
    full_regen(&mut s, "p3 undo/redo");
    println!(
        "PROBE p3: undo/redo compared over {} steps; body {vol:?}; {}",
        names.len(),
        sketch_line(&inspect(&mut s))
    );

    // Save and open.
    let dir = common::workdir("sketch-corners-review", "saved");
    let mut s = common::session_in(&dir);
    ok(&mut s, "p3 save", "file.new", json!({"units": "mm"}));
    ok(&mut s, "p3 save", "sketch.create", json!({"name": "S"}));
    setup(&mut s);
    let mut history = Vec::new();
    steps(&mut s, &mut history, "p3 save");
    let before = inspect(&mut s);
    let vol = body(&mut s, "Body").map(|b| b.0);
    println!("PROBE p3 save: {} body {vol:?}", sketch_line(&before));
    ok(
        &mut s,
        "p3 save",
        "file.save",
        json!({"path": "corners.3dcraft"}),
    );
    let mut t = common::session_in(&dir);
    ok(
        &mut t,
        "p3 open",
        "file.open",
        json!({"path": "corners.3dcraft"}),
    );
    let after = inspect(&mut t);
    if after["entities"] != before["entities"] || after["constraints"] != before["constraints"] {
        println!("FINDING p3: reopened sketch differs");
    }
    let vol2 = body(&mut t, "Body").map(|b| b.0);
    if vol2 != vol {
        println!("FINDING p3: reopened body {vol2:?} vs {vol:?}");
    }
    set(&mut t, "w", "50 mm");
    set(&mut s, "w", "50 mm");
    let (a, b) = (inspect(&mut s), inspect(&mut t));
    if a["entities"] != b["entities"] {
        println!("FINDING p3: after w = 50 the reopened sketch solves elsewhere");
    }
    println!(
        "PROBE p3 reopened: {} body {vol2:?}; after w=50 {} / {}",
        sketch_line(&after),
        sketch_line(&a),
        sketch_line(&b)
    );

    // Upstream edits after a fillet.
    for (what, del) in [
        ("delete first line", json!({"sketch": "S", "entity": "e5"})),
        ("delete second line", json!({"sketch": "S", "entity": "e6"})),
        (
            "delete corner point",
            json!({"sketch": "S", "entity": "e3"}),
        ),
        ("delete arc", json!({"sketch": "S", "entity": "e12"})),
        ("delete centre", json!({"sketch": "S", "entity": "e11"})),
        (
            "delete a tangent",
            json!({"sketch": "S", "constraint": "c9"}),
        ),
        (
            "delete a pointOn",
            json!({"sketch": "S", "constraint": "c11"}),
        ),
        (
            "delete the radius",
            json!({"sketch": "S", "constraint": "c13"}),
        ),
    ] {
        let tag = format!("p3 upstream {what}");
        let mut s = common::session();
        new_doc(&mut s, 1.0, false);
        set(&mut s, "r", "3 mm");
        ok(
            &mut s,
            &tag,
            "sketch.rect",
            json!({"sketch": "S", "from": ["0 mm", "0 mm"], "to": ["40 mm", "20 mm"]}),
        );
        let made = ok(
            &mut s,
            &tag,
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e3"], "radius": "r"}),
        );
        if what == "delete first line" {
            println!("PROBE {tag}: fillet {}", short(&made));
        }
        ok(
            &mut s,
            &tag,
            "feature.extrude",
            json!({"sketch": "S", "distance": 2, "name": "Body"}),
        );
        let out = ex(&mut s, "sketch.delete", &del);
        let ins = inspect(&mut s);
        let st = feature_state(&mut s, "Body");
        println!(
            "PROBE {tag}: {} -> {}; extrude {} {}",
            match &out {
                Ok(v) => format!("ok {}", short(v)),
                Err(e) => format!("refused {}", cut(e, 200)),
            },
            sketch_line(&ins),
            st["status"],
            cut(&st["error"].to_string(), 200)
        );
        set(&mut s, "r", "5 mm");
        let ins = inspect(&mut s);
        println!("PROBE {tag}: then r = 5: {}", sketch_line(&ins));
        full_regen(&mut s, &tag);
    }

    // Upstream edits after a mirror.
    for (what, about) in [("delete mirror line", "line"), ("delete axis line", "y")] {
        let tag = format!("p3 upstream {what}");
        let mut s = common::session();
        new_doc(&mut s, 1.0, false);
        let mut entities = vec!["e5", "e6", "e7"];
        let mut about_id = json!("y");
        if about == "line" {
            ok(
                &mut s,
                &tag,
                "sketch.line",
                json!({"sketch": "S", "from": [0, -5], "to": [0, 30], "construction": true}),
            );
            ok(
                &mut s,
                &tag,
                "sketch.polyline",
                json!({"sketch": "S", "points": [[0, 0], [20, 0], [20, 10], [0, 15]]}),
            );
            entities = vec!["e8", "e9", "e10"];
            about_id = json!("e3");
        } else {
            ok(
                &mut s,
                &tag,
                "sketch.polyline",
                json!({"sketch": "S", "points": [[0, 0], [20, 0], [20, 10], [0, 15]]}),
            );
        }
        let m = ok(
            &mut s,
            &tag,
            "sketch.mirror",
            json!({"sketch": "S", "entities": entities, "about": about_id}),
        );
        let line = sv(&m["about"]);
        ok(
            &mut s,
            &tag,
            "feature.extrude",
            json!({"sketch": "S", "distance": 1, "name": "Body"}),
        );
        let out = ex(
            &mut s,
            "sketch.delete",
            &json!({"sketch": "S", "entity": line}),
        );
        let ins = inspect(&mut s);
        println!(
            "PROBE {tag}: {} -> {}",
            match &out {
                Ok(v) => format!("ok {}", short(v)),
                Err(e) => format!("refused {}", cut(e, 200)),
            },
            sketch_line(&ins)
        );
        // Drag an original: does the image follow?
        let first = sv(&m["points"][1][0]);
        let image = sv(&m["points"][1][1]);
        let before = pt(&ins, &image);
        ex(
            &mut s,
            "sketch.edit",
            &json!({"sketch": "S", "entity": first, "at": [25, -3]}),
        );
        let ins = inspect(&mut s);
        println!(
            "PROBE {tag}: original {first} dragged to (25, -3): image {image} from {before:?} to {:?}; {}",
            pt(&ins, &image),
            sketch_line(&ins)
        );
    }
}

// ------------------------------------------------------------------ P4

/// Names: features downstream of an extrusion whose corner is rounded in
/// the sketch afterwards, against the same features built on the rounded
/// sketch from the start.
#[test]
fn p4_names() {
    let build = |s: &mut Session, rounded_first: bool| -> Vec<(String, Value)> {
        new_doc(s, 1.0, false);
        ok(
            s,
            "p4",
            "sketch.rect",
            json!({"sketch": "S", "from": [0, 0], "to": [40, 20]}),
        );
        if rounded_first {
            ok(
                s,
                "p4",
                "sketch.fillet",
                json!({"sketch": "S", "corners": ["e3"], "radius": 3}),
            );
        }
        ok(
            s,
            "p4",
            "feature.extrude",
            json!({"sketch": "S", "distance": 10, "name": "Body"}),
        );
        let b = body(s, "Body").map(|b| b.2).unwrap_or(Value::Null);
        let names: Vec<String> = b["faceNames"]
            .as_array()
            .cloned()
            .unwrap_or_default()
            .iter()
            .map(sv)
            .collect();
        if !rounded_first {
            println!("PROBE p4 face names before: {names:?}");
            let edges = ex(s, "document.edges", &json!({"feature": "Body"}));
            println!(
                "PROBE p4 edges: {}",
                match &edges {
                    Ok(v) => cut(&v.to_string(), 1500),
                    Err(e) => e.clone(),
                }
            );
        }
        let top = names
            .iter()
            .find(|n| n.contains("end") || n.contains("top"))
            .cloned()
            .unwrap_or_default();
        // An untouched corner's edge, a fillet; the shortened side's edge
        // with the top, a chamfer; a sketch on the top with a hole; a sketch
        // on the shortened side.
        ok(
            s,
            "p4",
            "feature.fillet",
            json!({"edges": [["Body:side(e7)", "Body:side(e8)"]], "radius": 2, "name": "Far"}),
        );
        ok(
            s,
            "p4",
            "feature.chamfer",
            json!({"edges": [["Body:side(e5)", top.clone()]], "distance": 1, "name": "Short"}),
        );
        ok(
            s,
            "p4",
            "sketch.create",
            json!({"face": top.clone(), "name": "Top"}),
        );
        ok(
            s,
            "p4",
            "sketch.circle",
            json!({"sketch": "Top", "center": [0, 0], "radius": 1.5}),
        );
        ok(
            s,
            "p4",
            "sketch.create",
            json!({"face": "Body:side(e6)", "name": "Side"}),
        );
        ok(
            s,
            "p4",
            "sketch.circle",
            json!({"sketch": "Side", "center": [0, 0], "radius": 1}),
        );
        let mut out = Vec::new();
        for name in ["Body", "Far", "Short", "Top", "Side"] {
            out.push((name.to_string(), feature_state(s, name)));
        }
        out.push(("top".into(), json!(top)));
        out
    };
    let mut s = common::session();
    let before = build(&mut s, false);
    for (n, f) in &before {
        println!("PROBE p4 before {n}: {}", cut(&f.to_string(), 300));
    }
    // Round the corner upstream.
    let r = ok(
        &mut s,
        "p4",
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e3"], "radius": 3}),
    );
    println!("PROBE p4 rounded upstream: failed {}", r["failed"]);
    let mut after = Vec::new();
    for name in ["Body", "Far", "Short", "Top", "Side"] {
        let f = feature_state(&mut s, name);
        println!(
            "PROBE p4 after {name}: status {} error {}",
            f["status"],
            cut(&f["error"].to_string(), 300)
        );
        after.push(f);
    }
    let vol_after = body(&mut s, "Body");
    let mut t = common::session();
    let fresh = build(&mut t, true);
    let vol_fresh = body(&mut t, "Body");
    for (n, f) in &fresh {
        println!(
            "PROBE p4 fresh {n}: status {} error {}",
            f["status"],
            cut(&f["error"].to_string(), 200)
        );
    }
    let names_after: Vec<String> = vol_after
        .as_ref()
        .map(|b| {
            b.2["faceNames"]
                .as_array()
                .cloned()
                .unwrap_or_default()
                .iter()
                .map(sv)
                .collect()
        })
        .unwrap_or_default();
    let names_fresh: Vec<String> = vol_fresh
        .as_ref()
        .map(|b| {
            b.2["faceNames"]
                .as_array()
                .cloned()
                .unwrap_or_default()
                .iter()
                .map(sv)
                .collect()
        })
        .unwrap_or_default();
    println!(
        "PROBE p4 volumes: edited {:?} fresh {:?}",
        vol_after.as_ref().map(|b| b.0),
        vol_fresh.as_ref().map(|b| b.0)
    );
    if vol_after.as_ref().map(|b| b.0) != vol_fresh.as_ref().map(|b| b.0) {
        println!("FINDING p4: the edited history and the fresh one differ in volume");
    }
    if names_after != names_fresh {
        println!("FINDING p4: face names differ: edited {names_after:?} fresh {names_fresh:?}");
    }
    // The edge between the shortened side and the arc's face, by its own
    // name from document.edges, before and after.
    let mut s = common::session();
    new_doc(&mut s, 1.0, false);
    ok(
        &mut s,
        "p4 edge",
        "sketch.rect",
        json!({"sketch": "S", "from": [0, 0], "to": [40, 20]}),
    );
    ok(
        &mut s,
        "p4 edge",
        "feature.extrude",
        json!({"sketch": "S", "distance": 10, "name": "Body"}),
    );
    let edges = ex(
        &mut s,
        "document.edges",
        &json!({"feature": "Body", "between": ["Body:side(e5)", "Body:side(e6)"]}),
    );
    let name = edges
        .as_ref()
        .ok()
        .and_then(|v| v["edges"][0]["name"].as_str().map(String::from));
    println!(
        "PROBE p4 edge by name: {name:?} from {}",
        match &edges {
            Ok(v) => cut(&v.to_string(), 300),
            Err(e) => e.clone(),
        }
    );
    if let Some(name) = name {
        ok(
            &mut s,
            "p4 edge",
            "feature.chamfer",
            json!({"edges": [name], "distance": 1, "name": "ByName"}),
        );
        ok(
            &mut s,
            "p4 edge",
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e3"], "radius": 3}),
        );
        let f = feature_state(&mut s, "ByName");
        println!(
            "PROBE p4 edge by name after rounding: status {} error {}",
            f["status"],
            cut(&f["error"].to_string(), 300)
        );
        if f["status"] == "ok" {
            println!(
                "FINDING p4: a chamfer on the corner's edge by its own name builds after the corner is rounded: {}",
                short(&f)
            );
        }
    }
}

// ------------------------------------------------------------------ P5

/// Bad input for every parameter and the semantic cases panic_hunt cannot
/// guess: each is refused in words, the sketch as it was, never a panic.
#[test]
fn p5_bad_input() {
    let base = |s: &mut Session| {
        new_doc(s, 1.0, false);
        ok(
            s,
            "p5",
            "sketch.rect",
            json!({"sketch": "S", "from": [0, 0], "to": [40, 20]}),
        );
        ok(
            s,
            "p5",
            "sketch.polyline",
            json!({"sketch": "S", "points": [[0, 50], [10, 50], [10, 60]]}),
        );
        ok(
            s,
            "p5",
            "sketch.circle",
            json!({"sketch": "S", "center": [60, 0], "radius": 3}),
        );
        ok(
            s,
            "p5",
            "sketch.line",
            json!({"sketch": "S", "from": [70, -5], "to": [70, 30], "construction": true}),
        );
        ok(s, "p5", "sketch.create", json!({"name": "S2"}));
        ok(
            s,
            "p5",
            "sketch.rect",
            json!({"sketch": "S2", "from": [0, 0], "to": [4, 2]}),
        );
        ok(
            s,
            "p5",
            "sketch.polyline",
            json!({"sketch": "S2", "points": [[0, 50], [10, 50], [10, 60], [20, 60], [20, 70], [30, 70], [30, 80], [40, 80], [40, 90]]}),
        );
    };
    let bad: Vec<Value> = vec![
        Value::Null,
        json!(true),
        json!(1.5),
        json!(-1),
        json!(0),
        json!(1e300),
        json!(-1e300),
        json!(""),
        json!("e"),
        json!("e0"),
        json!("e-1"),
        json!("e1.5"),
        json!("E5"),
        json!("e18446744073709551615"),
        json!("e99999999999999999999999"),
        json!("NaN"),
        json!("nan mm"),
        json!("inf"),
        json!("1e300"),
        json!("1e300 mm"),
        json!("-1e300 mm"),
        json!("1e-300 mm"),
        json!("0 mm"),
        json!("-0"),
        json!("r"),
        json!("1/0"),
        json!("sqrt(-1) * 1 mm"),
        json!("30 deg"),
        json!("x".repeat(5000)),
        json!([]),
        json!([[]]),
        json!([[[]]]),
        json!({}),
        json!(["e1"]),
        json!([["e1", "e2", "e3"]]),
        json!([["e5", "e6"], ["e5", "e6"]]),
        json!([null]),
        json!([1, 2]),
        json!(["e5", ["e6"]]),
        Value::Array(vec![json!("e1"); 1001]),
    ];
    let bases = [
        (
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e3"], "radius": 2}),
        ),
        (
            "sketch.chamfer",
            json!({"sketch": "S", "corners": ["e3"], "distance": 2}),
        ),
        (
            "sketch.chamfer",
            json!({"sketch": "S", "corners": ["e3"], "distance": 2, "second": 3}),
        ),
        (
            "sketch.chamfer",
            json!({"sketch": "S", "corners": ["e3"], "distance": 2, "angle": 30}),
        ),
        (
            "sketch.mirror",
            json!({"sketch": "S", "entities": ["e12", "e13"], "about": "e18"}),
        ),
    ];
    let mut s = common::session();
    base(&mut s);
    let mut counts = (0, 0);
    for (id, params) in &bases {
        let keys: Vec<String> = params.as_object().unwrap().keys().cloned().collect();
        for key in &keys {
            for value in &bad {
                let mut p = params.clone();
                p[key.as_str()] = value.clone();
                let before = snapshot(&mut s);
                let out = ex(&mut s, id, &p);
                match out {
                    Ok(v) => {
                        counts.0 += 1;
                        println!(
                            "PROBE P5 ACCEPTED {id} {key}={}: status {} {}",
                            cut(&value.to_string(), 60),
                            v["status"],
                            cut(&v.to_string(), 200)
                        );
                        // Back to the base, for the next.
                        ok(&mut s, "p5", "edit.undo", json!({}));
                        if snapshot(&mut s) != before {
                            println!(
                                "FINDING p5: undo after an accepted {id} {key} does not restore"
                            );
                        }
                    }
                    Err(e) => {
                        counts.1 += 1;
                        if snapshot(&mut s) != before {
                            println!(
                                "FINDING p5: {id} {key}={} refused but changed the sketch",
                                cut(&value.to_string(), 60)
                            );
                        }
                        println!(
                            "PROBE P5 REFUSED {id} {key}={}: {}",
                            cut(&value.to_string(), 60),
                            cut(&e, 220)
                        );
                    }
                }
            }
            // Missing.
            let mut p = params.clone();
            p.as_object_mut().unwrap().remove(key.as_str());
            match ex(&mut s, id, &p) {
                Ok(v) => {
                    println!(
                        "PROBE P5 ACCEPTED {id} without {key}: {}",
                        cut(&v.to_string(), 200)
                    );
                    ok(&mut s, "p5", "edit.undo", json!({}));
                }
                Err(e) => println!("PROBE P5 REFUSED {id} without {key}: {}", cut(&e, 220)),
            }
        }
        for p in [json!([]), json!("x"), json!(null), json!(3)] {
            match ex(&mut s, id, &p) {
                Ok(v) => println!("FINDING p5: {id} {p} accepted: {}", short(&v)),
                Err(e) => println!("PROBE P5 REFUSED {id} {p}: {}", cut(&e, 150)),
            }
        }
        let mut p = params.clone();
        p["extra"] = json!(1);
        match ex(&mut s, id, &p) {
            Ok(v) => {
                println!("PROBE P5 ACCEPTED {id} with an extra key");
                ok(&mut s, "p5", "edit.undo", json!({}));
            }
            Err(e) => println!("PROBE P5 REFUSED {id} extra key: {}", cut(&e, 200)),
        }
    }
    println!(
        "PROBE P5 counts: accepted {} refused {}",
        counts.0, counts.1
    );

    // Semantic cases, each on a fresh base.
    let cases: Vec<(&str, &str, Value)> = vec![
        (
            "an id only in another sketch",
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e20"], "radius": 1}),
        ),
        (
            "a pair of another sketch's lines",
            "sketch.fillet",
            json!({"sketch": "S", "corners": [["e21", "e22"]], "radius": 1}),
        ),
        (
            "a sketch that is not one",
            "sketch.fillet",
            json!({"sketch": "Nope", "corners": ["e3"], "radius": 1}),
        ),
        (
            "a circle as a corner",
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e15"], "radius": 1}),
        ),
        (
            "a circle's centre",
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e14"], "radius": 1}),
        ),
        (
            "a circle and a line",
            "sketch.fillet",
            json!({"sketch": "S", "corners": [["e5", "e15"]], "radius": 1}),
        ),
        (
            "parallel lines",
            "sketch.fillet",
            json!({"sketch": "S", "corners": [["e5", "e7"]], "radius": 1}),
        ),
        (
            "lines that do not meet",
            "sketch.fillet",
            json!({"sketch": "S", "corners": [["e5", "e12"]], "radius": 1}),
        ),
        (
            "a construction line and a profile line",
            "sketch.fillet",
            json!({"sketch": "S", "corners": [["e5", "e18"]], "radius": 1}),
        ),
        (
            "radius just too large for one corner",
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e3"], "radius": 20}),
        ),
        (
            "radius 1e300",
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e3"], "radius": 1e300}),
        ),
        (
            "radius 1e-300",
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e3"], "radius": 1e-300}),
        ),
        (
            "radius an unknown variable",
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e3"], "radius": "nothere"}),
        ),
        (
            "radius a unitless string",
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e3"], "radius": "2"}),
        ),
        (
            "radius in inches",
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e3"], "radius": "0.1 in"}),
        ),
        (
            "chamfer second 0",
            "sketch.chamfer",
            json!({"sketch": "S", "corners": ["e3"], "distance": 2, "second": 0}),
        ),
        (
            "chamfer angle 180",
            "sketch.chamfer",
            json!({"sketch": "S", "corners": ["e3"], "distance": 2, "angle": 180}),
        ),
        (
            "chamfer angle -30",
            "sketch.chamfer",
            json!({"sketch": "S", "corners": ["e3"], "distance": 2, "angle": -30}),
        ),
        (
            "chamfer angle 1e300",
            "sketch.chamfer",
            json!({"sketch": "S", "corners": ["e3"], "distance": 2, "angle": 1e300}),
        ),
        (
            "chamfer angle a length",
            "sketch.chamfer",
            json!({"sketch": "S", "corners": ["e3"], "distance": 2, "angle": "3 mm"}),
        ),
        (
            "chamfer angle in radians",
            "sketch.chamfer",
            json!({"sketch": "S", "corners": ["e3"], "distance": 2, "angle": "0.5 rad"}),
        ),
        (
            "chamfer at an open end",
            "sketch.chamfer",
            json!({"sketch": "S", "corners": ["e9"], "distance": 1}),
        ),
        (
            "chamfer a corner of an open polyline",
            "sketch.chamfer",
            json!({"sketch": "S", "corners": ["e10"], "distance": 1}),
        ),
        (
            "mirror about a circle",
            "sketch.mirror",
            json!({"sketch": "S", "entities": ["e5"], "about": "e15"}),
        ),
        (
            "mirror about a point",
            "sketch.mirror",
            json!({"sketch": "S", "entities": ["e5"], "about": "e1"}),
        ),
        (
            "mirror about X",
            "sketch.mirror",
            json!({"sketch": "S", "entities": ["e5"], "about": "X"}),
        ),
        (
            "mirror about a number",
            "sketch.mirror",
            json!({"sketch": "S", "entities": ["e5"], "about": 3}),
        ),
        (
            "mirror about a list",
            "sketch.mirror",
            json!({"sketch": "S", "entities": ["e5"], "about": ["e18"]}),
        ),
        (
            "mirror a point on the line",
            "sketch.mirror",
            json!({"sketch": "S", "entities": ["e16"], "about": "e18"}),
        ),
        (
            "mirror the whole rectangle about its own side",
            "sketch.mirror",
            json!({"sketch": "S", "entities": ["e6", "e7", "e8"], "about": "e5"}),
        ),
        (
            "mirror a line lying on the mirror line",
            "sketch.mirror",
            json!({"sketch": "S", "entities": ["e8"], "about": "y"}),
        ),
        (
            "mirror about the line's own end",
            "sketch.mirror",
            json!({"sketch": "S", "entities": ["e5"], "about": "e17"}),
        ),
        (
            "mirror a sketch's points",
            "sketch.mirror",
            json!({"sketch": "S", "entities": ["e1", "e2", "e3", "e4"], "about": "e18"}),
        ),
        (
            "mirror into another sketch's id",
            "sketch.mirror",
            json!({"sketch": "S", "entities": ["e20"], "about": "y"}),
        ),
    ];
    for (what, id, p) in cases {
        let mut s = common::session();
        base(&mut s);
        refused(&mut s, id, p, &format!("p5 {what}"));
    }

    // A deleted entity; the corner of a fillet again; mirroring a mirror.
    let mut s = common::session();
    base(&mut s);
    ok(
        &mut s,
        "p5",
        "sketch.delete",
        json!({"sketch": "S", "entity": "e6"}),
    );
    refused(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": [["e5", "e6"]], "radius": 1}),
        "p5 a deleted line",
    );
    refused(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e3"], "radius": 1}),
        "p5 the corner of a deleted line",
    );
    let mut s = common::session();
    base(&mut s);
    let f = ok(
        &mut s,
        "p5",
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e3"], "radius": 2}),
    );
    refused(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e3"], "radius": 1}),
        "p5 a rounded corner again",
    );
    refused(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": [["e5", "e6"]], "radius": 1}),
        "p5 a rounded corner again by its lines",
    );
    let arc = sv(&f["arcs"][0]);
    let tp = sv(&f["points"][0][0]);
    refused(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": [tp], "radius": 1}),
        "p5 the arc's end (line meets arc)",
    );
    refused(
        &mut s,
        "sketch.chamfer",
        json!({"sketch": "S", "corners": [[arc, "e5"]], "distance": 1}),
        "p5 the arc and a line",
    );
    refused(
        &mut s,
        "sketch.mirror",
        json!({"sketch": "S", "entities": [arc], "about": "e5"}),
        "p5 mirror about a line cut back",
    );
    let mut s = common::session();
    base(&mut s);
    let m = ok(
        &mut s,
        "p5",
        "sketch.mirror",
        json!({"sketch": "S", "entities": ["e12", "e13"], "about": "e18"}),
    );
    println!("PROBE p5 first mirror: {}", short(&m));
    let images: Vec<String> = m["images"].as_array().unwrap().iter().map(sv).collect();
    refused(
        &mut s,
        "sketch.mirror",
        json!({"sketch": "S", "entities": images.clone(), "about": "e18"}),
        "p5 mirror the images back",
    );
    let mut all = vec!["e12".to_string(), "e13".to_string()];
    all.extend(images.clone());
    refused(
        &mut s,
        "sketch.mirror",
        json!({"sketch": "S", "entities": all, "about": "e18"}),
        "p5 mirror originals and images",
    );
    let again = refused(
        &mut s,
        "sketch.mirror",
        json!({"sketch": "S", "entities": ["e12", "e13"], "about": "e18"}),
        "p5 mirror the originals again",
    );
    let m2 = ex(
        &mut s,
        "sketch.mirror",
        &json!({"sketch": "S", "entities": images.clone(), "about": "y"}),
    );
    println!(
        "PROBE p5 mirror the images about y: {}",
        match &m2 {
            Ok(v) => short(v),
            Err(e) => cut(e, 200),
        }
    );
    let ins = inspect(&mut s);
    println!(
        "PROBE p5 after the mirror of a mirror: {}",
        sketch_line(&ins)
    );
    // A fillet on the image's corner (lines held by symmetry).
    let m3 = ex(
        &mut s,
        "sketch.fillet",
        &json!({"sketch": "S", "corners": [[images[0].clone(), images[1].clone()]], "radius": 1}),
    );
    println!(
        "PROBE p5 fillet the image's corner: {}",
        match &m3 {
            Ok(v) => short(v),
            Err(e) => cut(e, 200),
        }
    );
    let ins = inspect(&mut s);
    println!("PROBE p5 after: {}", sketch_line(&ins));
    // About "y" twice: two axis lines?
    let mut s = common::session();
    base(&mut s);
    let a = ok(
        &mut s,
        "p5",
        "sketch.mirror",
        json!({"sketch": "S", "entities": ["e5"], "about": "x"}),
    );
    let b = ok(
        &mut s,
        "p5",
        "sketch.mirror",
        json!({"sketch": "S", "entities": ["e12"], "about": "x"}),
    );
    println!("PROBE p5 x twice: {} / {}", a["about"], b["about"]);
    let ins = clean(&mut s, None, "p5 x twice");
    // A fillet in a sketch with a text on a line and in a pattern's seed.
    let mut s = common::session();
    base(&mut s);
    let t = ex(
        &mut s,
        "sketch.textOnCurve",
        &json!({"sketch": "S", "curve": "e7", "text": "AB", "size": "3 mm"}),
    );
    println!(
        "PROBE p5 text on e7: {}",
        match &t {
            Ok(_) => "ok".to_string(),
            Err(e) => cut(e, 200),
        }
    );
    refused(
        &mut s,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e2"], "radius": 1}),
        "p5 a line a text follows",
    );
    refused(
        &mut s,
        "sketch.chamfer",
        json!({"sketch": "S", "corners": ["e4"], "distance": 1}),
        "p5 a line a text follows (chamfer)",
    );
    // A mirror of a line whose end is a pattern's image.
    let mut s = common::session();
    base(&mut s);
    let pat = ok(
        &mut s,
        "p5",
        "sketch.pattern",
        json!({"sketch": "S", "entities": ["e15"], "count": 3, "step": [10, 0]}),
    );
    println!("PROBE p5 pattern: {}", short(&pat));
    refused(
        &mut s,
        "sketch.mirror",
        json!({"sketch": "S", "entities": ["e15"], "about": "e18"}),
        "p5 mirror a pattern's seed",
    );
    refused(
        &mut s,
        "sketch.mirror",
        json!({"sketch": "S", "entities": ["e15[2]"], "about": "e18"}),
        "p5 mirror an image",
    );
}

// ------------------------------------------------------------- round 2

/// A held rectangle 40 by 20 from (0, 0) to (w, h), and the corner
/// command `call` on it, extruded 1 deep.
fn held_rect(s: &mut Session, call: (&str, Value)) {
    new_doc(s, 1.0, false);
    set(s, "w", "40 mm");
    set(s, "h", "20 mm");
    set(s, "r", "3 mm");
    set(s, "d", "3 mm");
    set(s, "e", "5 mm");
    ok(
        s,
        "q",
        "sketch.rect",
        json!({"sketch": "S", "from": ["0 mm", "0 mm"], "to": ["w", "h"]}),
    );
    ok(s, "q", call.0, call.1);
    ok(
        s,
        "q",
        "feature.extrude",
        json!({"sketch": "S", "distance": 1, "name": "Body"}),
    );
}

/// The minimal scripts: one variable away and back.
#[test]
fn q_minimal() {
    let four = (
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e1", "e2", "e3", "e4"], "radius": "r"}),
    );
    let one = (
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e3"], "radius": "r"}),
    );
    let cham1 = (
        "sketch.chamfer",
        json!({"sketch": "S", "corners": ["e1", "e2", "e3", "e4"], "distance": "d"}),
    );
    let cham2 = (
        "sketch.chamfer",
        json!({"sketch": "S", "corners": ["e1", "e2", "e3", "e4"], "distance": "d", "second": "e"}),
    );
    let cham1one = (
        "sketch.chamfer",
        json!({"sketch": "S", "corners": ["e3"], "distance": "d"}),
    );
    let cham2one = (
        "sketch.chamfer",
        json!({"sketch": "S", "corners": ["e3"], "distance": "d", "second": "e"}),
    );
    let f4 = |w: f64, h: f64, r: f64| w * h - (4.0 - PI) * r * r;
    let f1 = |w: f64, h: f64, r: f64| w * h - fillet_cut(r, PI / 2.0);
    let cases: Vec<(&str, (&str, Value), Vec<(&str, &str)>, f64)> = vec![
        (
            "four fillets r 0 back",
            four.clone(),
            vec![("r", "0 mm"), ("r", "3 mm")],
            f4(40.0, 20.0, 3.0),
        ),
        (
            "four fillets r 0.001 back",
            four.clone(),
            vec![("r", "0.001 mm"), ("r", "3 mm")],
            f4(40.0, 20.0, 3.0),
        ),
        (
            "four fillets r 1e-7 back",
            four.clone(),
            vec![("r", "0.0000001 mm"), ("r", "3 mm")],
            f4(40.0, 20.0, 3.0),
        ),
        (
            "four fillets w -40 back",
            four.clone(),
            vec![("w", "-40 mm"), ("w", "40 mm")],
            f4(40.0, 20.0, 3.0),
        ),
        (
            "one fillet r 0 back",
            one.clone(),
            vec![("r", "0 mm"), ("r", "3 mm")],
            f1(40.0, 20.0, 3.0),
        ),
        (
            "one fillet w 3 back",
            one.clone(),
            vec![("w", "3 mm"), ("w", "40 mm")],
            f1(40.0, 20.0, 3.0),
        ),
        (
            "one fillet w 2 back",
            one.clone(),
            vec![("w", "2 mm"), ("w", "40 mm")],
            f1(40.0, 20.0, 3.0),
        ),
        (
            "one fillet w -5 back",
            one.clone(),
            vec![("w", "-5 mm"), ("w", "40 mm")],
            f1(40.0, 20.0, 3.0),
        ),
        (
            "one fillet w 0 back",
            one.clone(),
            vec![("w", "0 mm"), ("w", "40 mm")],
            f1(40.0, 20.0, 3.0),
        ),
        (
            "one fillet w 2.9 back",
            one.clone(),
            vec![("w", "2.9 mm"), ("w", "40 mm")],
            f1(40.0, 20.0, 3.0),
        ),
        (
            "one fillet w 3.1 then 2.9 back",
            one.clone(),
            vec![("w", "3.1 mm"), ("w", "2.9 mm"), ("w", "40 mm")],
            f1(40.0, 20.0, 3.0),
        ),
        (
            "one fillet r 39 back",
            one.clone(),
            vec![("r", "39 mm"), ("r", "3 mm")],
            f1(40.0, 20.0, 3.0),
        ),
        (
            "one fillet r 45 back",
            one.clone(),
            vec![("r", "45 mm"), ("r", "3 mm")],
            f1(40.0, 20.0, 3.0),
        ),
        (
            "chamfer d 0 back",
            cham1.clone(),
            vec![("d", "0 mm"), ("d", "3 mm")],
            800.0 - 18.0,
        ),
        (
            "chamfer d 0.001 back",
            cham1.clone(),
            vec![("d", "0.001 mm"), ("d", "3 mm")],
            800.0 - 18.0,
        ),
        (
            "chamfer two e 0 back",
            cham2.clone(),
            vec![("e", "0 mm"), ("e", "5 mm")],
            800.0 - 30.0,
        ),
        (
            "chamfer two e 0.001 back",
            cham2.clone(),
            vec![("e", "0.001 mm"), ("e", "5 mm")],
            800.0 - 30.0,
        ),
        (
            "one chamfer d 0 back",
            cham1one.clone(),
            vec![("d", "0 mm"), ("d", "3 mm")],
            800.0 - 4.5,
        ),
        (
            "one chamfer two e 0 back",
            cham2one.clone(),
            vec![("e", "0 mm"), ("e", "5 mm")],
            800.0 - 7.5,
        ),
        (
            "one chamfer w 2 back",
            cham1one.clone(),
            vec![("w", "2 mm"), ("w", "40 mm")],
            800.0 - 4.5,
        ),
        (
            "one chamfer w -5 back",
            cham1one.clone(),
            vec![("w", "-5 mm"), ("w", "40 mm")],
            800.0 - 4.5,
        ),
        (
            "one chamfer h -20 back",
            cham1one.clone(),
            vec![("h", "-20 mm"), ("h", "20 mm")],
            800.0 - 4.5,
        ),
    ];
    for (name, call, steps, back) in cases {
        let mut s = common::session();
        held_rect(&mut s, call);
        state(&mut s, Some(back), false, 1.0, &format!("q [{name}] start"));
        let last = steps.len() - 1;
        for (i, (var, value)) in steps.iter().enumerate() {
            set(&mut s, var, value);
            let want = if i == last { Some(back) } else { None };
            state(
                &mut s,
                want,
                false,
                1.0,
                &format!("q [{name}] {var}={value}"),
            );
        }
        // Stuck or wrong: undo the last two variable changes, and a fresh
        // session from the saved file.
        let ins = inspect(&mut s);
        let body_now = body(&mut s, "Body").map(|b| b.0);
        let wrong =
            ins["status"] != "ok" || body_now.is_none_or(|v| (v - back).abs() > 1e-9 * back);
        if wrong {
            // The sketch's points as stored now.
            let pts: Vec<String> = ins["entities"]
                .as_array()
                .cloned()
                .unwrap_or_default()
                .iter()
                .filter(|e| e["type"] == "point")
                .map(|e| {
                    format!(
                        "{}({:.3},{:.3})",
                        sv(&e["id"]),
                        e["x"].as_f64().unwrap_or(f64::NAN),
                        e["y"].as_f64().unwrap_or(f64::NAN)
                    )
                })
                .collect();
            println!("PROBE q [{name}] points now: {}", pts.join(" "));
            for _ in 0..2 {
                ok(&mut s, "q", "edit.undo", json!({}));
            }
            state(
                &mut s,
                Some(back),
                true,
                1.0,
                &format!("q [{name}] after two undos"),
            );
            for _ in 0..2 {
                ok(&mut s, "q", "edit.redo", json!({}));
            }
            state(
                &mut s,
                Some(back),
                true,
                1.0,
                &format!("q [{name}] after two redos"),
            );
        }
    }
    // The same values through sketch.rect's own radius (step 1).
    for (name, steps) in [
        ("rect radius r 0 back", vec![("r", "0 mm"), ("r", "3 mm")]),
        (
            "rect radius w -40 back",
            vec![("w", "-40 mm"), ("w", "40 mm")],
        ),
    ] {
        let mut s = common::session();
        new_doc(&mut s, 1.0, false);
        set(&mut s, "w", "40 mm");
        set(&mut s, "h", "20 mm");
        set(&mut s, "r", "3 mm");
        ok(
            &mut s,
            "q",
            "sketch.rect",
            json!({"sketch": "S", "from": ["0 mm", "0 mm"], "to": ["w", "h"], "radius": "r"}),
        );
        ok(
            &mut s,
            "q",
            "feature.extrude",
            json!({"sketch": "S", "distance": 1, "name": "Body"}),
        );
        for (var, value) in steps {
            set(&mut s, var, value);
            state(
                &mut s,
                None,
                true,
                1.0,
                &format!("q step1 [{name}] {var}={value}"),
            );
        }
        state(
            &mut s,
            Some(800.0 - (4.0 - PI) * 9.0),
            false,
            1.0,
            &format!("q step1 [{name}] back"),
        );
    }
    // A triangle's corner angle narrowed: which step breaks it.
    for (name, steps) in [
        ("t 5 back", vec!["5 deg", "60 deg"]),
        ("t 0 back", vec!["0 deg", "60 deg"]),
        ("t -10 back", vec!["-10 deg", "60 deg"]),
        ("t 7 back", vec!["7 deg", "60 deg"]),
    ] {
        let mut s = common::session();
        new_doc(&mut s, 1.0, false);
        set(&mut s, "L", "40 mm");
        set(&mut s, "t", "60 deg");
        set(&mut s, "r", "2 mm");
        ok(
            &mut s,
            "q",
            "sketch.polyline",
            json!({"sketch": "S", "points": [["0 mm", "0 mm"], ["L", "0 mm"], ["L * cos(t)", "L * sin(t)"]], "closed": true}),
        );
        ok(
            &mut s,
            "q",
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e1"], "radius": "r"}),
        );
        ok(
            &mut s,
            "q",
            "feature.extrude",
            json!({"sketch": "S", "distance": 1, "name": "Body"}),
        );
        let back = 0.5 * 1600.0 * 60.0_f64.to_radians().psin() - fillet_cut(2.0, PI / 3.0);
        for (i, value) in steps.iter().enumerate() {
            set(&mut s, "t", value);
            let want = if i == steps.len() - 1 {
                Some(back)
            } else {
                None
            };
            state(
                &mut s,
                want,
                false,
                1.0,
                &format!("q angle fillet [{name}] t={value}"),
            );
        }
    }
}

/// Saved while stuck: does a fresh session open it stuck too?
#[test]
fn q_saved_stuck() {
    let dir = common::workdir("sketch-corners-review", "stuck");
    let mut s = common::session_in(&dir);
    ok(&mut s, "q", "file.new", json!({"units": "mm"}));
    ok(&mut s, "q", "sketch.create", json!({"name": "S"}));
    set(&mut s, "w", "40 mm");
    set(&mut s, "h", "20 mm");
    set(&mut s, "r", "3 mm");
    ok(
        &mut s,
        "q",
        "sketch.rect",
        json!({"sketch": "S", "from": ["0 mm", "0 mm"], "to": ["w", "h"]}),
    );
    ok(
        &mut s,
        "q",
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e1", "e2", "e3", "e4"], "radius": "r"}),
    );
    ok(
        &mut s,
        "q",
        "feature.extrude",
        json!({"sketch": "S", "distance": 1, "name": "Body"}),
    );
    set(&mut s, "r", "0 mm");
    ok(&mut s, "q", "file.save", json!({"path": "zero.3dcraft"}));
    set(&mut s, "r", "3 mm");
    state(
        &mut s,
        Some(800.0 - (4.0 - PI) * 9.0),
        false,
        1.0,
        "q saved-stuck: in the session",
    );
    ok(&mut s, "q", "file.save", json!({"path": "stuck.3dcraft"}));
    let mut t = common::session_in(&dir);
    ok(&mut t, "q", "file.open", json!({"path": "stuck.3dcraft"}));
    state(
        &mut t,
        Some(800.0 - (4.0 - PI) * 9.0),
        false,
        1.0,
        "q saved-stuck: reopened",
    );
    let mut u = common::session_in(&dir);
    ok(&mut u, "q", "file.open", json!({"path": "zero.3dcraft"}));
    set(&mut u, "r", "3 mm");
    state(
        &mut u,
        Some(800.0 - (4.0 - PI) * 9.0),
        false,
        1.0,
        "q saved at r 0, reopened, r 3",
    );
}

/// The periodic spline's redundant ties; a mirror twice over the same
/// entities; the names of a downstream chamfer on the top cap through an
/// intermediate fillet when a corner is rounded upstream.
#[test]
fn q_more() {
    let mut s = common::session();
    new_doc(&mut s, 1.0, false);
    let sp = ok(
        &mut s,
        "q",
        "sketch.spline",
        json!({"sketch": "S", "control": [[10, 0], [20, 5], [15, 15], [5, 10]], "closed": true}),
    );
    println!("PROBE q periodic spline: {}", short(&sp));
    let before = inspect(&mut s);
    println!(
        "PROBE q periodic before: {} entity {}",
        sketch_line(&before),
        short(&entity(&before, &sv(&sp["entity"])).unwrap_or(Value::Null))
    );
    let m = ok(
        &mut s,
        "q",
        "sketch.mirror",
        json!({"sketch": "S", "entities": [sv(&sp["entity"])], "about": "y"}),
    );
    let ins = inspect(&mut s);
    println!(
        "PROBE q periodic mirrored: {} answer {}",
        sketch_line(&ins),
        short(&m)
    );
    for c in ins["constraints"].as_array().cloned().unwrap_or_default() {
        println!("PROBE q periodic constraint {}", short(&c));
    }
    // A live closed spline too.
    let mut s = common::session();
    new_doc(&mut s, 1.0, false);
    let sp = ok(
        &mut s,
        "q",
        "sketch.spline",
        json!({"sketch": "S", "through": [[10, 0], [20, 5], [15, 15], [5, 10]], "closed": true, "live": true}),
    );
    let m = ok(
        &mut s,
        "q",
        "sketch.mirror",
        json!({"sketch": "S", "entities": [sv(&sp["entity"])], "about": "y"}),
    );
    println!(
        "PROBE q live closed spline mirrored: {} answer {}",
        sketch_line(&inspect(&mut s)),
        short(&m)
    );

    // The same mirror twice: curves over curves?
    let mut s = common::session();
    new_doc(&mut s, 1.0, false);
    ok(
        &mut s,
        "q",
        "sketch.polyline",
        json!({"sketch": "S", "points": [[0, 0], [20, 0], [20, 10], [0, 15]]}),
    );
    ok(
        &mut s,
        "q",
        "sketch.mirror",
        json!({"sketch": "S", "entities": ["e5", "e6", "e7"], "about": "y"}),
    );
    ok(
        &mut s,
        "q",
        "feature.extrude",
        json!({"sketch": "S", "distance": 1, "name": "Body"}),
    );
    state(&mut s, Some(500.0), false, 1.0, "q mirror once");
    let again = ex(
        &mut s,
        "sketch.mirror",
        &json!({"sketch": "S", "entities": ["e5", "e6", "e7"], "about": "y"}),
    );
    println!(
        "PROBE q mirror twice: {}",
        match &again {
            Ok(v) => short(v),
            Err(e) => cut(e, 300),
        }
    );
    state(&mut s, Some(500.0), true, 1.0, "q mirror twice");
    ok(&mut s, "q", "edit.undo", json!({}));
    let back = ex(
        &mut s,
        "sketch.mirror",
        &json!({"sketch": "S", "entities": ["e13", "e14", "e15"], "about": "e10"}),
    );
    println!(
        "PROBE q mirror the images back: {}",
        match &back {
            Ok(v) => short(v),
            Err(e) => cut(e, 300),
        }
    );
    state(&mut s, Some(500.0), true, 1.0, "q mirror the images back");

    // Names through an intermediate feature.
    let build = |s: &mut Session, rounded_first: bool| {
        new_doc(s, 1.0, false);
        ok(
            s,
            "q",
            "sketch.rect",
            json!({"sketch": "S", "from": [0, 0], "to": [40, 20]}),
        );
        if rounded_first {
            ok(
                s,
                "q",
                "sketch.fillet",
                json!({"sketch": "S", "corners": ["e3"], "radius": 3}),
            );
        }
        ok(
            s,
            "q",
            "feature.extrude",
            json!({"sketch": "S", "distance": 10, "name": "Body"}),
        );
        let b = body(s, "Body").map(|b| b.2).unwrap_or(Value::Null);
        let names: Vec<String> = b["faceNames"]
            .as_array()
            .cloned()
            .unwrap_or_default()
            .iter()
            .map(sv)
            .collect();
        let top = names
            .iter()
            .find(|n| n.contains("endCap"))
            .cloned()
            .unwrap_or_default();
        ok(
            s,
            "q",
            "feature.fillet",
            json!({"edges": [["Body:side(e6)", "Body:side(e7)"]], "radius": 2, "name": "Far"}),
        );
        ok(
            s,
            "q",
            "feature.chamfer",
            json!({"edges": [["Body:side(e8)", top.clone()]], "distance": 1, "name": "Left"}),
        );
        top
    };
    let mut s = common::session();
    let top = build(&mut s, false);
    let r = ok(
        &mut s,
        "q",
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e3"], "radius": 3}),
    );
    println!(
        "PROBE q names: cap was {top}; rounding answered failed {}",
        r["failed"]
    );
    let edited: Vec<Value> = ["Body", "Far", "Left"]
        .iter()
        .map(|n| feature_state(&mut s, n))
        .collect();
    let v1 = body(&mut s, "Body").map(|b| b.0);
    let mut t = common::session();
    let top2 = build(&mut t, true);
    let fresh: Vec<Value> = ["Body", "Far", "Left"]
        .iter()
        .map(|n| feature_state(&mut t, n))
        .collect();
    let v2 = body(&mut t, "Body").map(|b| b.0);
    for (i, n) in ["Body", "Far", "Left"].iter().enumerate() {
        println!(
            "PROBE q names {n}: edited {} {} / fresh {} {}",
            edited[i]["status"],
            cut(&edited[i]["error"].to_string(), 300),
            fresh[i]["status"],
            cut(&fresh[i]["error"].to_string(), 200)
        );
    }
    println!("PROBE q names: volumes edited {v1:?} fresh {v2:?}; fresh cap {top2}");
    if edited[2]["status"] != fresh[2]["status"] {
        println!(
            "FINDING q names: a chamfer on the top cap's edge through an earlier fillet {} after the corner is rounded upstream, {} when built on the rounded sketch",
            edited[2]["status"], fresh[2]["status"]
        );
    }
    // Directly on the extrusion's body.
    let mut s = common::session();
    new_doc(&mut s, 1.0, false);
    ok(
        &mut s,
        "q",
        "sketch.rect",
        json!({"sketch": "S", "from": [0, 0], "to": [40, 20]}),
    );
    ok(
        &mut s,
        "q",
        "feature.extrude",
        json!({"sketch": "S", "distance": 10, "name": "Body"}),
    );
    ok(
        &mut s,
        "q",
        "feature.chamfer",
        json!({"edges": [["Body:side(e8)", "Body:endCap(e5,e6,e7,e8)"]], "distance": 1, "name": "Left"}),
    );
    ok(
        &mut s,
        "q",
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e3"], "radius": 3}),
    );
    let f = feature_state(&mut s, "Left");
    println!(
        "PROBE q names direct: Left {} {}",
        f["status"],
        cut(&f["error"].to_string(), 300)
    );
}

// ------------------------------------------------------------- round 3

#[test]
fn r3_fillet_wrong_body_and_short_cap() {
    let one = (
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e3"], "radius": "r"}),
    );
    let back = 800.0 - fillet_cut(3.0, PI / 2.0);
    for (name, steps) in [
        (
            "w 10 3 2 -5 40",
            vec!["10 mm", "3 mm", "2 mm", "-5 mm", "40 mm"],
        ),
        ("w 3 2 -5 40", vec!["3 mm", "2 mm", "-5 mm", "40 mm"]),
        ("w 2 -5 40", vec!["2 mm", "-5 mm", "40 mm"]),
        ("w 3 -5 40", vec!["3 mm", "-5 mm", "40 mm"]),
        ("w 3 2 40", vec!["3 mm", "2 mm", "40 mm"]),
        ("w 10 3 40", vec!["10 mm", "3 mm", "40 mm"]),
    ] {
        let mut s = common::session();
        held_rect(&mut s, one.clone());
        let last = steps.len() - 1;
        for (i, value) in steps.iter().enumerate() {
            set(&mut s, "w", value);
            let want = if i == last { Some(back) } else { None };
            state(&mut s, want, false, 1.0, &format!("r3 [{name}] w={value}"));
        }
    }
    // The cap by its short name, and by its full name, on a chamfer.
    for cap in ["Body:endCap()", "Body:endCap(e5,e6,e7,e8)"] {
        let mut s = common::session();
        new_doc(&mut s, 1.0, false);
        ok(
            &mut s,
            "r3",
            "sketch.rect",
            json!({"sketch": "S", "from": [0, 0], "to": [40, 20]}),
        );
        ok(
            &mut s,
            "r3",
            "feature.extrude",
            json!({"sketch": "S", "distance": 10, "name": "Body"}),
        );
        ok(
            &mut s,
            "r3",
            "feature.chamfer",
            json!({"edges": [["Body:side(e8)", cap]], "distance": 1, "name": "Left"}),
        );
        let before = body(&mut s, "Left").map(|b| b.0);
        ok(
            &mut s,
            "r3",
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e3"], "radius": 3}),
        );
        let f = feature_state(&mut s, "Left");
        let after = body(&mut s, "Left").map(|b| b.0);
        println!(
            "PROBE r3 cap {cap}: Left {} {}; volume before {before:?} after {after:?} (the rounding takes {})",
            f["status"],
            cut(&f["error"].to_string(), 200),
            10.0 * fillet_cut(3.0, PI / 2.0)
        );
    }
}
