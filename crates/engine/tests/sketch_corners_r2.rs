//! A reviewer's probes, round two (2026-12-09), of check/sketch-corners-2
//! e0debe9a0: the shapes the builder's grid lacks (an L, a T, a slot-like
//! outline, a short line, unequal lines, a notch, polygons, corners on a
//! line cut before, corners on a mirrored half), states set in one step by
//! `param.set` and by a table row, and the one-step return to the drawn
//! values; `collapsed_corner` against right sketches; the level guard.
//! NEVER MERGED. Prints `FINDING` and `PROBE` lines; never fails.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::too_many_lines,
    clippy::type_complexity,
    clippy::cast_precision_loss,
    dead_code,
    unused_variables,
    unused_mut
)]

mod common;

use craft3d_engine::Session;
use craft3d_math::Portable;
use serde_json::{Map, Value, json};
use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::panic::{AssertUnwindSafe, catch_unwind};

// ------------------------------------------------------------ harness

fn cut(text: &str, n: usize) -> String {
    if text.chars().count() > n {
        let c: String = text.chars().take(n).collect();
        format!("{c}…")
    } else {
        text.to_string()
    }
}

fn short(v: &Value) -> String {
    cut(&v.to_string(), 300)
}

fn ex(s: &mut Session, id: &str, params: &Value) -> Result<Value, String> {
    match catch_unwind(AssertUnwindSafe(|| s.execute(id, params))) {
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

fn ok(s: &mut Session, what: &str, id: &str, params: Value) -> Value {
    match ex(s, id, &params) {
        Ok(v) => v,
        Err(e) => {
            println!(
                "FINDING {what}: {id} {} refused: {}",
                short(&params),
                cut(&e, 400)
            );
            Value::Null
        }
    }
}

fn sv(v: &Value) -> String {
    v.as_str().unwrap_or("").to_string()
}

fn inspect(s: &mut Session) -> Value {
    ex(s, "sketch.inspect", &json!({"sketch": "S"})).unwrap_or(Value::Null)
}

fn document(s: &mut Session) -> Value {
    ex(s, "document.inspect", &json!({})).unwrap_or(Value::Null)
}

fn sketch_line(ins: &Value) -> String {
    let mut out = format!("status {} dof {}", ins["status"], ins["dof"]);
    if ins["status"] != "ok" {
        out.push_str(&format!(" error {}", cut(&ins["error"].to_string(), 500)));
    }
    if ins.get("redundant").is_some() {
        out.push_str(&format!(" redundant {}", ins["redundant"]));
    }
    if ins.get("conflicting").is_some() {
        out.push_str(&format!(" conflicting {}", ins["conflicting"]));
    }
    out
}

/// The body of the last feature that made one, by the extrusion `Body`.
fn body_state(s: &mut Session) -> (bool, Option<(f64, bool)>, String) {
    let doc = document(s);
    let f = doc["features"]
        .as_array()
        .and_then(|f| f.iter().find(|f| f["name"] == "Body").cloned())
        .unwrap_or(Value::Null);
    let built = f["status"] == "ok";
    let b = doc["bodies"]
        .as_array()
        .and_then(|b| b.iter().find(|b| b["name"] == "Body").cloned())
        .map(|b| (b["volume"].as_f64().unwrap_or(f64::NAN), b["valid"] == true));
    (built, b, cut(&f["error"].to_string(), 300))
}

/// The verdict on a state: Some(volume) drawable (must be that), None not
/// drawable (must fail; a valid body with the sketch ok is a finding),
/// `either`: drawable but may be refused (turned round), never another body.
fn state(s: &mut Session, want: Option<f64>, either: bool, what: &str) -> bool {
    let ins = inspect(s);
    let ok_sketch = ins["status"] == "ok";
    let (built, b, err) = body_state(s);
    let line = sketch_line(&ins);
    match want {
        Some(expected) => match (b, ok_sketch, built) {
            (Some((v, true)), true, true) if (v - expected).abs() <= 1e-9 * expected.abs() => {
                println!("PROBE {what}: right ({v})");
                true
            }
            (Some((v, valid)), true, true) => {
                println!(
                    "FINDING WRONG-BODY {what}: sketch ok, body {v} valid {valid}, closed form {expected}; {line}"
                );
                false
            }
            _ if either => {
                println!("PROBE {what}: refused (allowed): {line}; extrude {err}");
                false
            }
            _ => {
                println!(
                    "FINDING NOT-RIGHT {what}: drawable, closed form {expected}, but {line}; extrude {err}"
                );
                false
            }
        },
        None => match (b, ok_sketch, built) {
            (Some((v, true)), true, true) => {
                println!("FINDING IMPOSSIBLE-OK {what}: sketch ok and a valid body {v}; {line}");
                false
            }
            (_, true, _) => {
                println!("PROBE {what}: impossible: sketch ok, extrude {err}");
                false
            }
            _ => {
                println!("PROBE {what}: impossible: sketch fails: {line}");
                false
            }
        },
    }
}

fn mm(v: f64) -> String {
    format!("{v} mm")
}

fn new_doc(s: &mut Session, k: f64, tol: f64, tilted: bool) {
    ok(
        s,
        "new",
        "file.new",
        json!({"units": "mm", "tolerance": tol}),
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

fn fillet_cut(r: f64, theta: f64) -> f64 {
    r * r * (1.0 / (theta / 2.0).ptan() - (PI - theta) / 2.0)
}

fn cross(a: (f64, f64), b: (f64, f64)) -> f64 {
    a.0 * b.1 - a.1 * b.0
}

fn sub(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    (a.0 - b.0, a.1 - b.1)
}

fn len(a: (f64, f64)) -> f64 {
    a.0.phypot(a.1)
}

fn signed_area(p: &[(f64, f64)]) -> f64 {
    let n = p.len();
    (0..n).map(|i| cross(p[i], p[(i + 1) % n])).sum::<f64>() / 2.0
}

/// Two closed segments meet.
fn segments_meet(a: (f64, f64), b: (f64, f64), c: (f64, f64), d: (f64, f64)) -> bool {
    let d1 = cross(sub(b, a), sub(c, a));
    let d2 = cross(sub(b, a), sub(d, a));
    let d3 = cross(sub(d, c), sub(a, c));
    let d4 = cross(sub(d, c), sub(b, c));
    if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0))
        && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0))
    {
        return true;
    }
    let on = |p: (f64, f64), q: (f64, f64), r: (f64, f64)| {
        cross(sub(q, p), sub(r, p)).abs() <= 1e-12 * (1.0 + len(sub(q, p)) * len(sub(r, p)))
            && r.0 >= p.0.min(q.0) - 1e-12
            && r.0 <= p.0.max(q.0) + 1e-12
            && r.1 >= p.1.min(q.1) - 1e-12
            && r.1 <= p.1.max(q.1) + 1e-12
    };
    on(a, b, c) || on(a, b, d) || on(c, d, a) || on(c, d, b)
}

fn simple(p: &[(f64, f64)]) -> bool {
    let n = p.len();
    for i in 0..n {
        if len(sub(p[(i + 1) % n], p[i])) <= 0.0 {
            return false;
        }
        for j in (i + 1)..n {
            if j == i + 1 || (i == 0 && j == n - 1) {
                continue;
            }
            if segments_meet(p[i], p[(i + 1) % n], p[j], p[(j + 1) % n]) {
                return false;
            }
        }
    }
    true
}

/// A corner operation of a shape: which vertices, and the sizes by name.
#[derive(Clone)]
enum Op {
    Fillet(Vec<usize>, &'static str),
    Cham1(Vec<usize>, &'static str),
    Cham2(Vec<usize>, &'static str, &'static str),
    ChamA(Vec<usize>, &'static str, &'static str),
}

type Vals = BTreeMap<String, f64>;

/// The closed form of an outline with its corners: (area, turned round)
/// or None when it cannot be drawn. Lengths unscaled.
fn outline_area(
    v: &[(f64, f64)],
    ops: &[Op],
    vals: &Vals,
    drawn_sign: f64,
    tol: f64,
) -> Option<(f64, bool)> {
    let n = v.len();
    if !v.iter().all(|p| p.0.is_finite() && p.1.is_finite()) || !simple(v) {
        return None;
    }
    let a = signed_area(v);
    if a == 0.0 {
        return None;
    }
    let sign = a.signum();
    let mut area = a.abs();
    // Cuts: at the start (outgoing) and end (incoming) of each edge i
    // (from v[i] to v[i+1]).
    let mut at_start = vec![0.0; n];
    let mut at_end = vec![0.0; n];
    for op in ops {
        let (corners, kind) = match op {
            Op::Fillet(c, _) | Op::Cham1(c, _) | Op::Cham2(c, _, _) | Op::ChamA(c, _, _) => (c, op),
        };
        for &i in corners {
            let prev = v[(i + n - 1) % n];
            let p = v[i];
            let next = v[(i + 1) % n];
            let (u, w) = (sub(prev, p), sub(next, p));
            let theta = cross(u, w).abs().patan2(u.0 * w.0 + u.1 * w.1);
            if !(theta > 1e-6 && theta < PI - 1e-6) {
                return None;
            }
            let convex = cross(sub(p, prev), sub(next, p)) * sign > 0.0;
            let (d_in, d_out, piece) = match kind {
                Op::Fillet(_, r) => {
                    let r = vals[*r];
                    if !(r > tol) {
                        return None;
                    }
                    let d = r / (theta / 2.0).ptan();
                    (d, d, fillet_cut(r, theta))
                }
                Op::Cham1(_, d) => {
                    let d = vals[*d];
                    if !(d > tol) {
                        return None;
                    }
                    (d, d, 0.5 * d * d * theta.psin())
                }
                Op::Cham2(_, d, e) => {
                    let (d, e) = (vals[*d], vals[*e]);
                    if !(d > tol && e > tol) {
                        return None;
                    }
                    (d, e, 0.5 * d * e * theta.psin())
                }
                Op::ChamA(_, d, al) => {
                    let (d, al) = (vals[*d], vals[*al].to_radians());
                    if !(d > tol && al > 0.0 && al + theta < PI - 1e-9) {
                        return None;
                    }
                    let e = d * al.psin() / (al + theta).psin();
                    (d, e, 0.5 * d * e * theta.psin())
                }
            };
            at_end[(i + n - 1) % n] += d_in;
            at_start[i] += d_out;
            if convex {
                area -= piece;
            } else {
                area += piece;
            }
        }
    }
    for i in 0..n {
        let l = len(sub(v[(i + 1) % n], v[i]));
        if !(at_start[i] + at_end[i] < l - tol - 1e-9 * l) {
            return None;
        }
    }
    Some((area, sign != drawn_sign))
}

struct Shape {
    name: &'static str,
    /// name, drawn value, is an angle.
    vars: Vec<(&'static str, f64, bool)>,
    pts: Vec<[String; 2]>,
    verts: Box<dyn Fn(&Vals) -> Vec<(f64, f64)>>,
    ops: Vec<Op>,
    /// Values to try, per variable.
    tries: Vec<(&'static str, Vec<f64>)>,
    /// Groups of variables set at once (param.set), each with its values.
    together: Vec<Vec<(&'static str, f64)>>,
}

fn value_text(v: f64, angle: bool, k: f64) -> String {
    if angle { format!("{v} deg") } else { mm(v * k) }
}

/// Builds the shape at scale k: variables published, the outline, the
/// corner commands, the extrusion; returns the polyline's points.
fn build(s: &mut Session, sh: &Shape, k: f64, tol: f64, tilted: bool, tag: &str) -> bool {
    new_doc(s, k, tol, tilted);
    for (name, v, angle) in &sh.vars {
        ok(
            s,
            tag,
            "variable.set",
            json!({"name": name, "expr": value_text(*v, *angle, k)}),
        );
        ok(
            s,
            tag,
            "variable.publish",
            json!({"name": name, "label": name, "unit": if *angle { "deg" } else { "mm" }}),
        );
    }
    let poly = ok(
        s,
        tag,
        "sketch.polyline",
        json!({"sketch": "S", "points": sh.pts, "closed": true}),
    );
    let pts: Vec<String> = poly["points"]
        .as_array()
        .cloned()
        .unwrap_or_default()
        .iter()
        .map(sv)
        .collect();
    if pts.len() != sh.pts.len() {
        println!("FINDING {tag}: polyline gave {}", short(&poly));
        return false;
    }
    for op in &sh.ops {
        let (id, params) = match op {
            Op::Fillet(c, r) => ("sketch.fillet", json!({"radius": r})),
            Op::Cham1(c, d) => ("sketch.chamfer", json!({"distance": d})),
            Op::Cham2(c, d, e) => ("sketch.chamfer", json!({"distance": d, "second": e})),
            Op::ChamA(c, d, a) => ("sketch.chamfer", json!({"distance": d, "angle": a})),
        };
        let corners = match op {
            Op::Fillet(c, _) | Op::Cham1(c, _) | Op::Cham2(c, _, _) | Op::ChamA(c, _, _) => {
                c.clone()
            }
        };
        let mut p = params;
        p["sketch"] = json!("S");
        p["corners"] = json!(corners.iter().map(|i| pts[*i].clone()).collect::<Vec<_>>());
        let made = ex(s, id, &p);
        match made {
            Ok(v) => {
                if v["status"] != "ok" {
                    println!("FINDING {tag}: {id} drawn values: {}", short(&v));
                }
            }
            Err(e) => {
                println!(
                    "FINDING {tag}: {id} refused at the drawn values: {}",
                    cut(&e, 300)
                );
                return false;
            }
        }
    }
    ok(
        s,
        tag,
        "feature.extrude",
        json!({"sketch": "S", "distance": k, "name": "Body"}),
    );
    true
}

fn pset(s: &mut Session, sh: &Shape, vals: &[(&str, f64)], k: f64) -> Result<Value, String> {
    let mut m = Map::new();
    for (name, v) in vals {
        let angle = sh.vars.iter().find(|x| x.0 == *name).is_some_and(|x| x.2);
        m.insert((*name).to_string(), Value::from(value_text(*v, angle, k)));
    }
    ex(s, "param.set", &json!({"values": Value::Object(m)}))
}

/// Every try: from the drawn state one step to it (param.set), the
/// verdict there, then one step back to the drawn values: the closed form.
fn sweep(sh: &Shape, k: f64, tol: f64, tilted: bool) {
    let tag = format!("{} k {k} tol {tol} tilted {tilted}", sh.name);
    let drawn: Vals = sh
        .vars
        .iter()
        .map(|(n, v, _)| ((*n).to_string(), *v))
        .collect();
    let drawn_v = (sh.verts)(&drawn);
    let drawn_sign = signed_area(&drawn_v).signum();
    let Some((drawn_area, _)) = outline_area(&drawn_v, &sh.ops, &drawn, drawn_sign, tol / k) else {
        println!("FINDING {tag}: my closed form has no drawn state");
        return;
    };
    let scale = k * k * k;
    let mut s = common::session();
    if !build(&mut s, sh, k, tol, tilted, &tag) {
        return;
    }
    state(
        &mut s,
        Some(drawn_area * scale),
        false,
        &format!("{tag} drawn"),
    );
    let back: Vec<(&str, f64)> = sh.vars.iter().map(|(n, v, _)| (*n, *v)).collect();
    let mut steps: Vec<Vec<(&str, f64)>> = Vec::new();
    for (name, values) in &sh.tries {
        for v in values {
            steps.push(vec![(*name, *v)]);
        }
    }
    steps.extend(sh.together.iter().map(|g| g.clone()).collect::<Vec<_>>());
    let (mut stored, mut returned, mut failed_back) = (0, 0, 0);
    for step in steps {
        let mut vals = drawn.clone();
        for (n, v) in &step {
            vals.insert((*n).to_string(), *v);
        }
        let v = (sh.verts)(&vals);
        let want = outline_area(&v, &sh.ops, &vals, drawn_sign, tol / k);
        let label = step
            .iter()
            .map(|(n, v)| format!("{n}={v}"))
            .collect::<Vec<_>>()
            .join(",");
        let set = pset(&mut s, sh, &step, k);
        if let Err(e) = &set {
            println!("PROBE {tag} [{label}] param.set refused: {}", cut(e, 200));
        }
        let (want_v, either) = match want {
            Some((a, turned)) => (Some(a * scale), turned),
            None => (None, false),
        };
        state(&mut s, want_v, either, &format!("{tag} [{label}]"));
        if inspect(&mut s)["status"] == "ok" {
            stored += 1;
        }
        let _ = pset(&mut s, sh, &back, k);
        let right = state(
            &mut s,
            Some(drawn_area * scale),
            false,
            &format!("{tag} [{label}] back in one step"),
        );
        if right {
            returned += 1;
        } else {
            failed_back += 1;
            // Start over from a fresh drawing.
            s = common::session();
            build(&mut s, sh, k, tol, tilted, &tag);
        }
    }
    println!(
        "PROBE {tag} SUMMARY: states stored {stored}, returns right {returned}, returns wrong {failed_back}"
    );
}

fn rect_pts() -> Vec<[String; 2]> {
    vec![
        ["0 mm".into(), "0 mm".into()],
        ["W".into(), "0 mm".into()],
        ["W".into(), "H".into()],
        ["0 mm".into(), "H".into()],
    ]
}

fn shapes() -> Vec<Shape> {
    let g = |v: &Vals, n: &str| v[n];
    let mut out = Vec::new();
    // An L: all six corners rounded (one reflex).
    let l_pts: Vec<[String; 2]> = vec![
        ["0 mm".into(), "0 mm".into()],
        ["W".into(), "0 mm".into()],
        ["W".into(), "t".into()],
        ["t".into(), "t".into()],
        ["t".into(), "H".into()],
        ["0 mm".into(), "H".into()],
    ];
    let l_verts = |v: &Vals| {
        let (w, h, t) = (v["W"], v["H"], v["t"]);
        vec![(0.0, 0.0), (w, 0.0), (w, t), (t, t), (t, h), (0.0, h)]
    };
    let l_tries = vec![
        ("W", vec![25.0, 12.0, 10.5, 10.0, 8.0, -40.0]),
        ("H", vec![15.0, 12.0, 10.0, -30.0]),
        ("t", vec![5.0, 1.0, 0.0, -5.0, 20.0, 29.0]),
    ];
    let l_together = vec![
        vec![("W", -40.0), ("H", -30.0)],
        vec![("W", -40.0), ("H", -30.0), ("t", -10.0)],
        vec![("W", 20.0), ("H", 15.0), ("t", 5.0)],
        vec![("W", 400.0), ("H", 300.0), ("t", 100.0)],
        vec![("W", 4.0), ("H", 3.0), ("t", 1.0)],
    ];
    let mut l_r = l_tries.clone();
    l_r.push(("r", vec![0.5, 0.0, -1.0, 3.0, 4.9, 5.0, 6.0]));
    let mut l_rt = l_together.clone();
    l_rt.push(vec![("t", 4.0), ("r", 1.9)]);
    l_rt.push(vec![("t", 4.0), ("r", 2.1)]);
    out.push(Shape {
        name: "L rounded",
        vars: vec![
            ("W", 40.0, false),
            ("H", 30.0, false),
            ("t", 10.0, false),
            ("r", 2.0, false),
        ],
        pts: l_pts.clone(),
        verts: Box::new(l_verts),
        ops: vec![Op::Fillet(vec![0, 1, 2, 3, 4, 5], "r")],
        tries: l_r.clone(),
        together: l_rt.clone(),
    });
    let mut l_de = l_tries.clone();
    l_de.push(("d", vec![0.5, 0.0, 4.0, 5.0, 7.0]));
    l_de.push(("e", vec![0.5, 0.0, 4.0, 6.9, 7.0]));
    out.push(Shape {
        name: "L cut two",
        vars: vec![
            ("W", 40.0, false),
            ("H", 30.0, false),
            ("t", 10.0, false),
            ("d", 2.0, false),
            ("e", 3.0, false),
        ],
        pts: l_pts.clone(),
        verts: Box::new(l_verts),
        ops: vec![Op::Cham2(vec![0, 1, 2, 3, 4, 5], "d", "e")],
        tries: l_de,
        together: l_together.clone(),
    });
    let mut l_reflex = l_tries.clone();
    l_reflex.push(("r", vec![10.0, 19.0, 20.0, 25.0, 0.0]));
    out.push(Shape {
        name: "L reflex only",
        vars: vec![
            ("W", 40.0, false),
            ("H", 30.0, false),
            ("t", 10.0, false),
            ("r", 2.0, false),
        ],
        pts: l_pts.clone(),
        verts: Box::new(l_verts),
        ops: vec![Op::Fillet(vec![3], "r")],
        tries: l_reflex,
        together: l_together.clone(),
    });
    // A T: eight corners rounded (two reflex).
    out.push(Shape {
        name: "T rounded",
        vars: vec![
            ("W", 40.0, false),
            ("H", 30.0, false),
            ("b", 8.0, false),
            ("s", 10.0, false),
            ("r", 1.5, false),
        ],
        pts: vec![
            ["-s / 2".into(), "0 mm".into()],
            ["s / 2".into(), "0 mm".into()],
            ["s / 2".into(), "H - b".into()],
            ["W / 2".into(), "H - b".into()],
            ["W / 2".into(), "H".into()],
            ["-W / 2".into(), "H".into()],
            ["-W / 2".into(), "H - b".into()],
            ["-s / 2".into(), "H - b".into()],
        ],
        verts: Box::new(|v: &Vals| {
            let (w, h, b, s) = (v["W"], v["H"], v["b"], v["s"]);
            vec![
                (-s / 2.0, 0.0),
                (s / 2.0, 0.0),
                (s / 2.0, h - b),
                (w / 2.0, h - b),
                (w / 2.0, h),
                (-w / 2.0, h),
                (-w / 2.0, h - b),
                (-s / 2.0, h - b),
            ]
        }),
        ops: vec![Op::Fillet(vec![0, 1, 2, 3, 4, 5, 6, 7], "r")],
        tries: vec![
            ("W", vec![20.0, 11.0, 10.0, 5.0, -40.0]),
            ("b", vec![4.0, 3.0, 2.9, 0.0, 30.0]),
            ("s", vec![5.0, 3.0, 0.0, 40.0, -10.0]),
            ("r", vec![0.0, 2.9, 3.0, 4.0, 7.4, 8.0]),
        ],
        together: vec![
            vec![("W", -40.0), ("H", -30.0)],
            vec![("W", 20.0), ("H", 15.0), ("b", 4.0), ("s", 5.0)],
            vec![("b", 6.0), ("r", 3.1)],
        ],
    });
    // A slot-like outline: both corners of a short side.
    out.push(Shape {
        name: "slot-like rounded",
        vars: vec![("W", 40.0, false), ("H", 6.0, false), ("r", 2.0, false)],
        pts: rect_pts(),
        verts: Box::new(|v: &Vals| {
            vec![(0.0, 0.0), (v["W"], 0.0), (v["W"], v["H"]), (0.0, v["H"])]
        }),
        ops: vec![Op::Fillet(vec![1, 2], "r")],
        tries: vec![
            ("r", vec![2.9, 2.99, 3.0, 3.01, 3.5, 6.0, 0.0]),
            ("H", vec![4.1, 4.0, 3.9, 0.0, -6.0]),
            ("W", vec![3.0, 2.0, 0.0, -40.0]),
        ],
        together: vec![
            vec![("H", 10.0), ("r", 5.0)],
            vec![("H", 10.0), ("r", 4.99)],
            vec![("W", -40.0), ("H", -6.0)],
        ],
    });
    out.push(Shape {
        name: "slot-like cut",
        vars: vec![("W", 40.0, false), ("H", 6.0, false), ("d", 2.0, false)],
        pts: rect_pts(),
        verts: Box::new(|v: &Vals| {
            vec![(0.0, 0.0), (v["W"], 0.0), (v["W"], v["H"]), (0.0, v["H"])]
        }),
        ops: vec![Op::Cham1(vec![1, 2], "d")],
        tries: vec![
            ("d", vec![2.9, 3.0, 3.5, 0.0]),
            ("H", vec![4.1, 4.0, 3.9, 0.0, -6.0]),
            ("W", vec![2.0, 0.0, -40.0]),
        ],
        together: vec![
            vec![("H", 10.0), ("d", 5.0)],
            vec![("W", -40.0), ("H", -6.0)],
        ],
    });
    // A short line next to the corners (a trapezoid with a short right side).
    out.push(Shape {
        name: "short side",
        vars: vec![
            ("B", 40.0, false),
            ("sh", 2.0, false),
            ("L", 20.0, false),
            ("r", 0.5, false),
        ],
        pts: vec![
            ["0 mm".into(), "0 mm".into()],
            ["B".into(), "0 mm".into()],
            ["B".into(), "sh".into()],
            ["0 mm".into(), "L".into()],
        ],
        verts: Box::new(|v: &Vals| {
            vec![(0.0, 0.0), (v["B"], 0.0), (v["B"], v["sh"]), (0.0, v["L"])]
        }),
        ops: vec![Op::Fillet(vec![1, 2], "r")],
        tries: vec![
            ("r", vec![0.9, 1.0, 1.1, 2.0, 5.0]),
            ("sh", vec![1.0, 0.5, 0.0, -2.0, 19.0, 25.0]),
            ("L", vec![2.0, 1.0, 0.0]),
        ],
        together: vec![
            vec![("sh", 20.0), ("r", 5.0)],
            vec![("sh", 0.2), ("r", 0.05)],
        ],
    });
    // Lines of very unequal length.
    out.push(Shape {
        name: "unequal",
        vars: vec![("B", 1000.0, false), ("H", 1.0, false), ("r", 0.3, false)],
        pts: rect_pts(),
        verts: Box::new(|v: &Vals| {
            vec![(0.0, 0.0), (v["B"], 0.0), (v["B"], v["H"]), (0.0, v["H"])]
        }),
        ops: vec![Op::Fillet(vec![0, 1, 2, 3], "r")],
        tries: vec![
            ("B", vec![10000.0, 2.0, 0.61, 0.6, -1000.0]),
            ("H", vec![0.61, 0.6, 0.5, 0.0, -1.0]),
            ("r", vec![0.49, 0.5, 0.01, 0.0]),
        ],
        together: vec![
            vec![("B", -1000.0), ("H", -1.0)],
            vec![("H", 100.0), ("r", 40.0)],
        ],
    });
    // A notch: obtuse convex shoulders and a reflex tip, rounded.
    let notch_pts: Vec<[String; 2]> = vec![
        ["0 mm".into(), "0 mm".into()],
        ["40 mm".into(), "0 mm".into()],
        ["40 mm".into(), "20 mm".into()],
        ["20 mm + a".into(), "20 mm".into()],
        ["20 mm".into(), "20 mm - p".into()],
        ["20 mm - a".into(), "20 mm".into()],
        ["0 mm".into(), "20 mm".into()],
    ];
    let notch_verts = |v: &Vals| {
        let (a, p) = (v["a"], v["p"]);
        vec![
            (0.0, 0.0),
            (40.0, 0.0),
            (40.0, 20.0),
            (20.0 + a, 20.0),
            (20.0, 20.0 - p),
            (20.0 - a, 20.0),
            (0.0, 20.0),
        ]
    };
    out.push(Shape {
        name: "notch rounded",
        vars: vec![("a", 5.0, false), ("p", 8.0, false), ("r", 1.0, false)],
        pts: notch_pts.clone(),
        verts: Box::new(notch_verts),
        ops: vec![Op::Fillet(vec![3, 4, 5], "r")],
        tries: vec![
            ("p", vec![4.0, 1.0, 0.1, 0.0, -8.0, 19.0, 25.0]),
            ("a", vec![1.0, 0.1, 0.0, 15.0, 20.0, -5.0]),
            ("r", vec![2.0, 3.0, 4.0, 0.0]),
        ],
        together: vec![vec![("a", 1.0), ("p", 1.0)], vec![("a", -5.0), ("p", -8.0)]],
    });
    out.push(Shape {
        name: "notch cut angle",
        vars: vec![
            ("a", 5.0, false),
            ("p", 8.0, false),
            ("d", 1.0, false),
            ("al", 40.0, true),
        ],
        pts: notch_pts,
        verts: Box::new(notch_verts),
        ops: vec![Op::ChamA(vec![3, 4, 5], "d", "al")],
        tries: vec![
            ("p", vec![4.0, 1.0, 0.0, -8.0, 19.0]),
            ("a", vec![1.0, 0.0, 15.0, -5.0]),
            ("al", vec![10.0, 60.0, 100.0, 0.0, -40.0]),
        ],
        together: vec![vec![("a", -5.0), ("p", -8.0)]],
    });
    // Corners made by separate calls on the lines another corner cut.
    out.push(Shape {
        name: "corners on cut lines",
        vars: vec![
            ("W", 40.0, false),
            ("H", 20.0, false),
            ("r1", 3.0, false),
            ("r2", 5.0, false),
            ("r3", 2.0, false),
            ("d", 2.0, false),
            ("e", 4.0, false),
        ],
        pts: rect_pts(),
        verts: Box::new(|v: &Vals| {
            vec![(0.0, 0.0), (v["W"], 0.0), (v["W"], v["H"]), (0.0, v["H"])]
        }),
        ops: vec![
            Op::Fillet(vec![1], "r1"),
            Op::Fillet(vec![2], "r2"),
            Op::Cham2(vec![3], "d", "e"),
            Op::Fillet(vec![0], "r3"),
        ],
        tries: vec![
            ("r1", vec![10.0, 14.9, 15.0, 17.0, 0.0]),
            ("r2", vec![10.0, 16.9, 17.0, 20.0]),
            ("H", vec![8.1, 8.0, 0.0, -20.0]),
            ("e", vec![15.9, 16.0, 30.0]),
        ],
        together: vec![
            vec![("r1", 10.0), ("r2", 10.0)],
            vec![("r1", 12.0), ("r2", 12.0)],
            vec![("W", -40.0), ("H", -20.0)],
            vec![("H", 200.0), ("r1", 90.0), ("r2", 100.0)],
        ],
    });
    // Tilted rectangle, all four corners cut by two distances (by coordinates).
    let _ = g;
    out
}

#[test]
fn r2a_shapes() {
    for sh in shapes() {
        for (k, tol, tilted) in [(1.0, 1e-6, false), (1e-3, 1e-9, true), (1e3, 1e-3, false)] {
            sweep(&sh, k, tol, tilted);
        }
    }
}

/// Polygons with every corner rounded: step 1's sketch.polygon (held) and
/// one drawn by hand from expressions; the radius and the size through
/// small, 0 and negative, one at a time and together, and back.
#[test]
fn r2b_polygons() {
    for n in [5_usize, 6, 12] {
        for by_hand in [false, true] {
            for (k, tol, tilted) in [(1.0, 1e-6, false), (1e3, 1e-3, true)] {
                let tag = format!("polygon {n} by hand {by_hand} k {k}");
                let area = |pr: f64, r: f64| -> Option<f64> {
                    let theta = PI - 2.0 * PI / n as f64;
                    let side = 2.0 * pr * (PI / n as f64).psin();
                    if !(pr > 0.0 && r > tol / k && 2.0 * r / (theta / 2.0).ptan() < side - tol / k)
                    {
                        return None;
                    }
                    Some(
                        n as f64 / 2.0 * pr * pr * (2.0 * PI / n as f64).psin()
                            - n as f64 * fillet_cut(r, theta),
                    )
                };
                let make = |s: &mut Session| -> bool {
                    new_doc(s, k, tol, tilted);
                    for (name, v) in [("pr", 10.0), ("r", 1.0)] {
                        ok(
                            s,
                            &tag,
                            "variable.set",
                            json!({"name": name, "expr": mm(v * k)}),
                        );
                        ok(
                            s,
                            &tag,
                            "variable.publish",
                            json!({"name": name, "label": name, "unit": "mm"}),
                        );
                    }
                    let points: Vec<String> = if by_hand {
                        let pts: Vec<Value> = (0..n)
                            .map(|i| {
                                let a = 360.0 * i as f64 / n as f64;
                                json!([format!("pr * cos({a} deg)"), format!("pr * sin({a} deg)")])
                            })
                            .collect();
                        let p = ok(
                            s,
                            &tag,
                            "sketch.polyline",
                            json!({"sketch": "S", "points": pts, "closed": true}),
                        );
                        p["points"]
                            .as_array()
                            .cloned()
                            .unwrap_or_default()
                            .iter()
                            .map(sv)
                            .collect()
                    } else {
                        let p = ok(
                            s,
                            &tag,
                            "sketch.polygon",
                            json!({"sketch": "S", "center": ["0 mm", "0 mm"], "sides": n, "radius": "pr"}),
                        );
                        p["points"]
                            .as_array()
                            .cloned()
                            .unwrap_or_default()
                            .iter()
                            .map(sv)
                            .collect()
                    };
                    let f = ex(
                        s,
                        "sketch.fillet",
                        &json!({"sketch": "S", "corners": points, "radius": "r"}),
                    );
                    match &f {
                        Ok(v) if v["status"] == "ok" => {}
                        other => {
                            println!(
                                "FINDING {tag}: the fillet at the drawn values: {}",
                                match other {
                                    Ok(v) => short(v),
                                    Err(e) => cut(e, 300),
                                }
                            );
                            return false;
                        }
                    }
                    ok(
                        s,
                        &tag,
                        "feature.extrude",
                        json!({"sketch": "S", "distance": k, "name": "Body"}),
                    );
                    true
                };
                let mut s = common::session();
                if !make(&mut s) {
                    continue;
                }
                let scale = k * k * k;
                state(
                    &mut s,
                    area(10.0, 1.0).map(|a| a * scale),
                    false,
                    &format!("{tag} drawn"),
                );
                let steps: Vec<Vec<(&str, f64)>> = vec![
                    vec![("pr", 5.0)],
                    vec![("pr", 2.0)],
                    vec![("pr", 1.0)],
                    vec![("pr", 0.5)],
                    vec![("pr", 0.0)],
                    vec![("pr", -10.0)],
                    vec![("pr", 100.0)],
                    vec![("r", 0.2)],
                    vec![("r", 0.0)],
                    vec![("r", 3.0)],
                    vec![("r", 6.0)],
                    vec![("r", 50.0)],
                    vec![("pr", 100.0), ("r", 20.0)],
                    vec![("pr", 2.0), ("r", 0.1)],
                    vec![("pr", -10.0), ("r", 1.0)],
                ];
                let (mut ret, mut bad) = (0, 0);
                for step in steps {
                    let (mut pr, mut r) = (10.0, 1.0);
                    let mut m = Map::new();
                    for (name, v) in &step {
                        if *name == "pr" {
                            pr = *v
                        } else {
                            r = *v
                        }
                        m.insert((*name).to_string(), Value::from(mm(v * k)));
                    }
                    let label = format!("{step:?}");
                    let _ = ex(&mut s, "param.set", &json!({"values": Value::Object(m)}));
                    state(
                        &mut s,
                        area(pr, r).map(|a| a * scale),
                        false,
                        &format!("{tag} {label}"),
                    );
                    let _ = ex(
                        &mut s,
                        "param.set",
                        &json!({"values": {"pr": mm(10.0 * k), "r": mm(k)}}),
                    );
                    if state(
                        &mut s,
                        area(10.0, 1.0).map(|a| a * scale),
                        false,
                        &format!("{tag} {label} back in one step"),
                    ) {
                        ret += 1;
                    } else {
                        bad += 1;
                        s = common::session();
                        make(&mut s);
                    }
                }
                println!("PROBE {tag} SUMMARY: returns right {ret}, wrong {bad}");
            }
        }
    }
}

/// A table row sets several values at once: the L by rows.
#[test]
fn r2c_table_rows() {
    for (k, tilted) in [(1.0, false), (1e3, true)] {
        let tag = format!("table L k {k}");
        let mut s = common::session();
        new_doc(&mut s, k, 1e-6 * k, tilted);
        let rows = vec![
            vec![40.0, 30.0, 10.0, 2.0],
            vec![-40.0, -30.0, 10.0, 2.0],
            vec![40.0, 30.0, 0.0, 2.0],
            vec![20.0, 15.0, 5.0, 1.0],
            vec![40.0, 30.0, 10.0, 6.0],
            vec![-40.0, -30.0, -10.0, 2.0],
            vec![400.0, 300.0, 100.0, 20.0],
        ];
        let table_rows: Vec<Value> = rows
            .iter()
            .enumerate()
            .map(|(i, r)| json!([i as f64 + 1.0, r[0] * k, r[1] * k, r[2] * k, r[3] * k]))
            .collect();
        ok(
            &mut s,
            &tag,
            "table.set",
            json!({"name": "dims", "columns": ["row", {"name": "W", "unit": "mm"}, {"name": "H", "unit": "mm"}, {"name": "t", "unit": "mm"}, {"name": "r", "unit": "mm"}], "rows": table_rows}),
        );
        ok(
            &mut s,
            &tag,
            "variable.set",
            json!({"name": "i", "expr": "1"}),
        );
        for name in ["W", "H", "t", "r"] {
            ok(
                &mut s,
                &tag,
                "variable.set",
                json!({"name": name, "expr": format!("dims[i].{name}")}),
            );
        }
        let pts = vec![
            json!(["0 mm", "0 mm"]),
            json!(["W", "0 mm"]),
            json!(["W", "t"]),
            json!(["t", "t"]),
            json!(["t", "H"]),
            json!(["0 mm", "H"]),
        ];
        let poly = ok(
            &mut s,
            &tag,
            "sketch.polyline",
            json!({"sketch": "S", "points": pts, "closed": true}),
        );
        let p: Vec<String> = poly["points"]
            .as_array()
            .cloned()
            .unwrap_or_default()
            .iter()
            .map(sv)
            .collect();
        ok(
            &mut s,
            &tag,
            "sketch.fillet",
            json!({"sketch": "S", "corners": p, "radius": "r"}),
        );
        ok(
            &mut s,
            &tag,
            "feature.extrude",
            json!({"sketch": "S", "distance": k, "name": "Body"}),
        );
        let ops = vec![Op::Fillet(vec![0, 1, 2, 3, 4, 5], "r")];
        let area = |r: &Vec<f64>| -> Option<(f64, bool)> {
            let v = vec![
                (0.0, 0.0),
                (r[0], 0.0),
                (r[0], r[2]),
                (r[2], r[2]),
                (r[2], r[1]),
                (0.0, r[1]),
            ];
            let vals: Vals = [("r".to_string(), r[3])].into_iter().collect();
            outline_area(&v, &ops, &vals, 1.0, 1e-6)
        };
        for (i, row) in rows.iter().enumerate().skip(1) {
            ok(
                &mut s,
                &tag,
                "variable.set",
                json!({"name": "i", "expr": format!("{}", i + 1)}),
            );
            let (want, either) = match area(row) {
                Some((a, turned)) => (Some(a * k * k * k), turned),
                None => (None, false),
            };
            state(
                &mut s,
                want,
                either,
                &format!("{tag} row {} {row:?}", i + 1),
            );
            ok(
                &mut s,
                &tag,
                "variable.set",
                json!({"name": "i", "expr": "1"}),
            );
            state(
                &mut s,
                area(&rows[0]).map(|a| a.0 * k * k * k),
                false,
                &format!("{tag} row {} back to row 1", i + 1),
            );
        }
    }
}

/// A corner on a mirrored half (the original's and the image's), the
/// mirror line turned by `ang` with the half held in its frame; and the
/// half held by its own coordinates with the line turned (R1-5).
#[test]
fn r2d_mirror_corners() {
    for (k, tilted) in [(1.0, false), (1e3, true)] {
        for held_in_frame in [true, false] {
            let tag = format!("mirror corner k {k} in frame {held_in_frame}");
            let mut s = common::session();
            new_doc(&mut s, k, 1e-6 * k, tilted);
            ok(
                &mut s,
                &tag,
                "variable.set",
                json!({"name": "ang", "expr": "90 deg"}),
            );
            ok(
                &mut s,
                &tag,
                "variable.set",
                json!({"name": "L", "expr": mm(k)}),
            );
            ok(
                &mut s,
                &tag,
                "variable.set",
                json!({"name": "r", "expr": mm(2.0 * k)}),
            );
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
            let half = [(0.0, 0.0), (0.0, -15.0), (20.0, -10.0), (20.0, 0.0)];
            let pts: Vec<Value> = if held_in_frame {
                half.iter().map(|(u, v)| fp(*u, *v)).collect()
            } else {
                // At ang = 90 the frame's (u, v) is (-v, u).
                half.iter()
                    .map(|(u, v)| json!([mm(-v * k), mm(u * k)]))
                    .collect()
            };
            let poly = ok(
                &mut s,
                &tag,
                "sketch.polyline",
                json!({"sketch": "S", "points": pts}),
            );
            let lines: Vec<String> = poly["lines"]
                .as_array()
                .cloned()
                .unwrap_or_default()
                .iter()
                .map(sv)
                .collect();
            let ppts: Vec<String> = poly["points"]
                .as_array()
                .cloned()
                .unwrap_or_default()
                .iter()
                .map(sv)
                .collect();
            let m = ok(
                &mut s,
                &tag,
                "sketch.mirror",
                json!({"sketch": "S", "entities": lines, "about": mline}),
            );
            println!("PROBE {tag}: mirror {}", short(&m));
            // The image of the corner (20, -10).
            let image = m["points"]
                .as_array()
                .cloned()
                .unwrap_or_default()
                .iter()
                .find(|p| p[0] == json!(ppts[2]))
                .map(|p| sv(&p[1]))
                .unwrap_or_default();
            let f1 = ex(
                &mut s,
                "sketch.fillet",
                &json!({"sketch": "S", "corners": [ppts[2]], "radius": "r"}),
            );
            println!(
                "PROBE {tag}: fillet of the original's corner: {}",
                match &f1 {
                    Ok(v) => short(v),
                    Err(e) => cut(e, 300),
                }
            );
            let f2 = ex(
                &mut s,
                "sketch.fillet",
                &json!({"sketch": "S", "corners": [image], "radius": "r"}),
            );
            println!(
                "PROBE {tag}: fillet of the image's corner: {}",
                match &f2 {
                    Ok(v) => short(v),
                    Err(e) => cut(e, 300),
                }
            );
            ok(
                &mut s,
                &tag,
                "feature.extrude",
                json!({"sketch": "S", "distance": k, "name": "Body"}),
            );
            let theta = {
                let (u, w) = ((-20.0_f64, -5.0_f64), (0.0_f64, 10.0_f64));
                cross(u, w).abs().patan2(u.0 * w.0 + u.1 * w.1)
            };
            let half_area =
                signed_area(&[(0.0, -15.0), (20.0, -10.0), (20.0, 0.0), (0.0, 0.0)]).abs();
            let whole = |r: f64| (2.0 * half_area - 2.0 * fillet_cut(r, theta)) * k * k * k;
            state(&mut s, Some(whole(2.0)), false, &format!("{tag} drawn"));
            for (ang, r) in [
                (60.0, 2.0),
                (0.0, 2.0),
                (-90.0, 2.0),
                (270.0, 2.0),
                (90.0, 5.0),
                (90.0, 12.0),
                (90.0, 13.0),
                (90.0, 2.0),
                (85.0, 2.0),
                (90.0, 2.0),
            ] {
                ok(
                    &mut s,
                    &tag,
                    "variable.set",
                    json!({"name": "ang", "expr": format!("{ang} deg")}),
                );
                ok(
                    &mut s,
                    &tag,
                    "variable.set",
                    json!({"name": "r", "expr": mm(r * k)}),
                );
                let d = r / (theta / 2.0).ptan();
                let want = if !held_in_frame && (ang - 90.0_f64).abs() > 1e-9 {
                    None
                } else if d < 10.0 - 1e-6 {
                    Some(whole(r))
                } else {
                    None
                };
                state(&mut s, want, false, &format!("{tag} ang {ang} r {r}"));
            }
        }
    }
}

/// `collapsed_corner` against right sketches: the tie pattern by hand
/// with a small real arc, tiny fillets of 2 and 5 tolerances at corners of
/// 90 to 178 degrees, and a part of tens of micrometres at a tolerance of
/// 1e-3.
#[test]
fn r2e_collapsed() {
    // By hand: two lines meeting at P = (0, 0) at an angle theta, an arc
    // tangent to both cut d from P, the construction lines from each cut
    // to P, held at 0 deg from their lines.
    for tol in [1e-6, 1e-3] {
        for chord_tols in [0.5, 0.9, 1.1, 2.0, 5.0] {
            for theta_deg in [90.0_f64, 170.0] {
                let tag = format!("by hand tol {tol} chord {chord_tols} tol theta {theta_deg}");
                let theta = theta_deg.to_radians();
                // chord = 2 r cos(theta / 2); d = r / tan(theta / 2).
                let chord = chord_tols * tol;
                let r = chord / (2.0 * (theta / 2.0).pcos());
                let d = r / (theta / 2.0).ptan();
                let u1 = (1.0, 0.0);
                let u2 = (theta.pcos(), theta.psin());
                let far = 40.0 * tol.max(1e-3) * 1000.0;
                let a = (u1.0 * far, u1.1 * far);
                let b = (u2.0 * far, u2.1 * far);
                let t1 = (u1.0 * d, u1.1 * d);
                let t2 = (u2.0 * d, u2.1 * d);
                let bis = ((u1.0 + u2.0), (u1.1 + u2.1));
                let bl = len(bis);
                let reach = d.phypot(r);
                let c = (bis.0 / bl * reach, bis.1 / bl * reach);
                let mut s = common::session();
                ok(
                    &mut s,
                    &tag,
                    "file.new",
                    json!({"units": "mm", "tolerance": tol}),
                );
                ok(&mut s, &tag, "sketch.create", json!({"name": "S"}));
                let pt = |s: &mut Session, p: (f64, f64)| {
                    sv(&ok(
                        s,
                        &tag,
                        "sketch.point",
                        json!({"sketch": "S", "at": [p.0, p.1]}),
                    )["entity"])
                };
                let (pa, pb, p1, p2, pc, pp) = (
                    pt(&mut s, a),
                    pt(&mut s, b),
                    pt(&mut s, t1),
                    pt(&mut s, t2),
                    pt(&mut s, c),
                    pt(&mut s, (0.0, 0.0)),
                );
                let l1 = sv(&ok(
                    &mut s,
                    &tag,
                    "sketch.line",
                    json!({"sketch": "S", "from": pa, "to": p1}),
                )["entity"]);
                let l2 = sv(&ok(
                    &mut s,
                    &tag,
                    "sketch.line",
                    json!({"sketch": "S", "from": p2, "to": pb}),
                )["entity"]);
                let arc = ok(
                    &mut s,
                    &tag,
                    "sketch.arc",
                    json!({"sketch": "S", "center": pc, "start": p2, "end": p1}),
                );
                let k1 = sv(&ok(
                    &mut s,
                    &tag,
                    "sketch.line",
                    json!({"sketch": "S", "from": p1, "to": pp, "construction": true}),
                )["entity"]);
                let k2 = sv(&ok(
                    &mut s,
                    &tag,
                    "sketch.line",
                    json!({"sketch": "S", "from": pp, "to": p2, "construction": true}),
                )["entity"]);
                let c1 = ex(
                    &mut s,
                    "sketch.constrain",
                    &json!({"sketch": "S", "type": "angle", "entities": [l1, k1], "value": "0 deg"}),
                );
                let c2 = ex(
                    &mut s,
                    "sketch.constrain",
                    &json!({"sketch": "S", "type": "angle", "entities": [l2, k2], "value": "0 deg"}),
                );
                let closing = ok(
                    &mut s,
                    &tag,
                    "sketch.line",
                    json!({"sketch": "S", "from": pb, "to": pa}),
                );
                let ins = inspect(&mut s);
                ok(
                    &mut s,
                    &tag,
                    "feature.extrude",
                    json!({"sketch": "S", "distance": 1, "name": "Body"}),
                );
                let (built, body, err) = body_state(&mut s);
                println!(
                    "PROBE {tag}: arc {} constrain {} / {}; sketch {}; extrude built {built} body {body:?} {err}",
                    if arc.is_null() { "refused" } else { "drawn" },
                    match &c1 {
                        Ok(v) => format!("{}", v["status"]),
                        Err(e) => cut(e, 120),
                    },
                    match &c2 {
                        Ok(v) => format!("{}", v["status"]),
                        Err(e) => cut(e, 120),
                    },
                    sketch_line(&ins)
                );
            }
        }
    }
    // The same tiny arcs with no ties: what the profile says of them.
    // Tiny fillets by the command.
    for (tol, k) in [(1e-6, 1.0), (1e-3, 1.0), (1e-3, 1e-3), (1e-9, 1e-3)] {
        for theta_deg in [90.0_f64, 150.0, 170.0, 178.0] {
            for r_tols in [2.0, 5.0, 20.0] {
                let tag = format!("tiny fillet tol {tol} k {k} theta {theta_deg} r {r_tols} tol");
                let theta = theta_deg.to_radians();
                // A triangle with its corner P at the origin, sides 40k.
                let side = 40.0 * k;
                let mut s = common::session();
                ok(
                    &mut s,
                    &tag,
                    "file.new",
                    json!({"units": "mm", "tolerance": tol}),
                );
                ok(&mut s, &tag, "sketch.create", json!({"name": "S"}));
                let b = (side, 0.0);
                let c = (side * theta.pcos(), side * theta.psin());
                ok(
                    &mut s,
                    &tag,
                    "sketch.polyline",
                    json!({"sketch": "S", "points": [[0.0, 0.0], [b.0, b.1], [c.0, c.1]], "closed": true}),
                );
                let r = r_tols * tol;
                let f = ex(
                    &mut s,
                    "sketch.fillet",
                    &json!({"sketch": "S", "corners": ["e1"], "radius": r}),
                );
                ok(
                    &mut s,
                    &tag,
                    "feature.extrude",
                    json!({"sketch": "S", "distance": k, "name": "Body"}),
                );
                let (built, body, err) = body_state(&mut s);
                let area = 0.5 * side * side * theta.psin() - fillet_cut(r, theta);
                let chord = 2.0 * r * (theta / 2.0).pcos();
                let d = r / (theta / 2.0).ptan();
                let right =
                    body.is_some_and(|(v, valid)| valid && (v - area * k).abs() <= 1e-9 * area * k);
                println!(
                    "PROBE {tag}: chord {:.3} tol, cut {:.3} tol; fillet {}; extrude built {built} right {right} {err}",
                    chord / tol,
                    d / tol,
                    match &f {
                        Ok(v) => format!("{} {}", v["status"], cut(&v["error"].to_string(), 250)),
                        Err(e) => format!("refused: {}", cut(e, 250)),
                    }
                );
                if built && !right {
                    println!(
                        "FINDING {tag}: built but not the closed form: {body:?} vs {}",
                        area * k
                    );
                }
            }
        }
    }
    // A part of tens of micrometres at a tolerance of 1e-3 mm: four
    // corners rounded, the radius swept.
    let tag = "micro part tol 1e-3";
    let k = 1e-3;
    let mut s = common::session();
    ok(
        &mut s,
        tag,
        "file.new",
        json!({"units": "mm", "tolerance": 1e-3}),
    );
    ok(&mut s, tag, "sketch.create", json!({"name": "S"}));
    for (n, v) in [("w", 40.0), ("h", 20.0), ("r", 3.0)] {
        ok(
            &mut s,
            tag,
            "variable.set",
            json!({"name": n, "expr": mm(v * k)}),
        );
    }
    ok(
        &mut s,
        tag,
        "sketch.rect",
        json!({"sketch": "S", "from": ["0 mm", "0 mm"], "to": ["w", "h"]}),
    );
    let f = ex(
        &mut s,
        "sketch.fillet",
        &json!({"sketch": "S", "corners": ["e1", "e2", "e3", "e4"], "radius": "r"}),
    );
    println!(
        "PROBE {tag}: fillet {}",
        match &f {
            Ok(v) => short(v),
            Err(e) => cut(e, 300),
        }
    );
    ok(
        &mut s,
        tag,
        "feature.extrude",
        json!({"sketch": "S", "distance": k, "name": "Body"}),
    );
    for r in [3.0, 2.0, 1.5, 1.1, 0.9, 5.0, 8.0, 8.9, 9.0, 9.5, 3.0] {
        ok(
            &mut s,
            tag,
            "variable.set",
            json!({"name": "r", "expr": mm(r * k)}),
        );
        // The vertical sides keep 20 - 2 r tolerances (1 tolerance = 1 unit of r here).
        let want = if r > 1.0 && 20.0 - 2.0 * r > 1.0 {
            Some((800.0 - (4.0 - PI) * r * r) * k * k * k)
        } else {
            None
        };
        state(&mut s, want, false, &format!("{tag} r {r} tol"));
    }
}

/// The level guard: a `horizontal` deleted after the corner; a line level
/// by equal numbers then tilted; a line level by two different
/// expressions of one value, turned half round and back.
#[test]
fn r2f_level_guard() {
    // (a) sketch.rect held, a corner rounded, the bottom's horizontal deleted.
    let tag = "guard a";
    let mut s = common::session();
    new_doc(&mut s, 1.0, 1e-6, false);
    ok(
        &mut s,
        tag,
        "variable.set",
        json!({"name": "w", "expr": "40 mm"}),
    );
    ok(
        &mut s,
        tag,
        "variable.set",
        json!({"name": "h", "expr": "20 mm"}),
    );
    ok(
        &mut s,
        tag,
        "sketch.rect",
        json!({"sketch": "S", "from": ["0 mm", "0 mm"], "to": ["w", "h"]}),
    );
    let f = ok(
        &mut s,
        tag,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e3"], "radius": "3 mm"}),
    );
    println!("PROBE {tag}: fillet {}", short(&f));
    let ins = inspect(&mut s);
    println!("PROBE {tag}: {} kept {}", sketch_line(&ins), ins["kept"]);
    let constraints = ins["constraints"].as_array().cloned().unwrap_or_default();
    for c in &constraints {
        if c["type"] == "angle" || c["type"] == "horizontal" || c.get("note").is_some() {
            println!("PROBE {tag}: constraint {}", short(c));
        }
    }
    let hor = constraints
        .iter()
        .find(|c| c["type"] == "horizontal" && c["entities"] == json!(["e5"]))
        .map(|c| sv(&c["id"]));
    if let Some(h) = hor {
        let d = ex(
            &mut s,
            "sketch.delete",
            &json!({"sketch": "S", "constraint": h}),
        );
        println!(
            "PROBE {tag}: delete {h}: {}",
            match &d {
                Ok(v) => short(v),
                Err(e) => cut(e, 200),
            }
        );
        let ins = inspect(&mut s);
        println!(
            "PROBE {tag}: after: {} kept {}",
            sketch_line(&ins),
            ins["kept"]
        );
        for c in ins["constraints"].as_array().cloned().unwrap_or_default() {
            if c["type"] == "angle"
                && c["entities"]
                    .as_array()
                    .is_some_and(|e| e.contains(&json!("e5")))
            {
                println!("PROBE {tag}: the guard now: {}", short(&c));
            }
        }
        let dr = ex(
            &mut s,
            "sketch.edit",
            &json!({"sketch": "S", "entity": "e3", "at": [40, 6]}),
        );
        let ins = inspect(&mut s);
        println!(
            "PROBE {tag}: drag e3 to (40, 6): {}; {}",
            match &dr {
                Ok(v) => format!("ok dof {}", v["dof"]),
                Err(e) => cut(e, 200),
            },
            sketch_line(&ins)
        );
    } else {
        println!("PROBE {tag}: no horizontal on e5 found");
    }
    // (b) a polyline rectangle level by equal numbers, then one y changed.
    for which in ["fillet", "cut"] {
        let tag = format!("guard b {which}");
        let mut s = common::session();
        new_doc(&mut s, 1.0, 1e-6, false);
        ok(
            &mut s,
            &tag,
            "sketch.polyline",
            json!({"sketch": "S", "points": [["0 mm", "5 mm"], ["40 mm", "5 mm"], ["40 mm", "25 mm"], ["0 mm", "25 mm"]], "closed": true}),
        );
        let f = if which == "fillet" {
            ok(
                &mut s,
                &tag,
                "sketch.fillet",
                json!({"sketch": "S", "corners": ["e2"], "radius": "3 mm"}),
            )
        } else {
            ok(
                &mut s,
                &tag,
                "sketch.chamfer",
                json!({"sketch": "S", "corners": ["e2"], "distance": "3 mm", "second": "4 mm"}),
            )
        };
        ok(
            &mut s,
            &tag,
            "feature.extrude",
            json!({"sketch": "S", "distance": 1, "name": "Body"}),
        );
        let ins = inspect(&mut s);
        println!("PROBE {tag}: {} kept {}", sketch_line(&ins), ins["kept"]);
        let ycon = ins["constraints"]
            .as_array()
            .cloned()
            .unwrap_or_default()
            .into_iter()
            .find(|c| c["type"] == "y" && c["entities"] == json!(["e2"]))
            .map(|c| sv(&c["id"]));
        let Some(yc) = ycon else {
            println!("PROBE {tag}: no y of e2");
            continue;
        };
        let e = ex(
            &mut s,
            "sketch.edit",
            &json!({"sketch": "S", "constraint": yc, "value": "8 mm"}),
        );
        let ins = inspect(&mut s);
        // The quadrilateral (0,5) (40,8) (40,25) (0,25) less the corner at (40, 8).
        let v = [(0.0, 5.0), (40.0, 8.0), (40.0, 25.0), (0.0, 25.0)];
        let ops = if which == "fillet" {
            vec![Op::Fillet(vec![1], "r")]
        } else {
            vec![Op::Cham2(vec![1], "d", "e")]
        };
        let vals: Vals = [
            ("r".to_string(), 3.0),
            ("d".to_string(), 3.0),
            ("e".to_string(), 4.0),
        ]
        .into_iter()
        .collect();
        let want = outline_area(&v, &ops, &vals, 1.0, 1e-6).map(|a| a.0);
        println!(
            "PROBE {tag}: y of e2 to 8 mm: {}",
            match &e {
                Ok(v) => format!("{} {}", v["status"], cut(&v["error"].to_string(), 300)),
                Err(e) => cut(e, 300),
            }
        );
        state(&mut s, want, false, &format!("{tag} tilted bottom"));
    }
    // (c) level by two different expressions of one value: no guard? Half
    // turn and back in one step.
    for which in ["fillet", "cut two"] {
        let tag = format!("guard c {which}");
        let make = |s: &mut Session| {
            new_doc(s, 1.0, 1e-6, false);
            for (n, v) in [("w", "40 mm"), ("h", "20 mm")] {
                ok(s, &tag, "variable.set", json!({"name": n, "expr": v}));
                ok(
                    s,
                    &tag,
                    "variable.publish",
                    json!({"name": n, "label": n, "unit": "mm"}),
                );
            }
            ok(
                s,
                &tag,
                "sketch.polyline",
                json!({"sketch": "S", "points": [["0 mm", "0 mm"], ["w", "0"], ["w", "h"], ["0", "h"]], "closed": true}),
            );
            let f = if which == "fillet" {
                ok(
                    s,
                    &tag,
                    "sketch.fillet",
                    json!({"sketch": "S", "corners": ["e2"], "radius": "3 mm"}),
                )
            } else {
                ok(
                    s,
                    &tag,
                    "sketch.chamfer",
                    json!({"sketch": "S", "corners": ["e2"], "distance": "3 mm", "second": "4 mm"}),
                )
            };
            println!("PROBE {tag}: made {}", short(&f));
            ok(
                s,
                &tag,
                "feature.extrude",
                json!({"sketch": "S", "distance": 1, "name": "Body"}),
            );
        };
        let mut s = common::session();
        make(&mut s);
        let drawn = if which == "fillet" {
            800.0 - fillet_cut(3.0, PI / 2.0)
        } else {
            800.0 - 6.0
        };
        state(&mut s, Some(drawn), false, &format!("{tag} drawn"));
        let (mut ret, mut bad) = (0, 0);
        for (w, h) in [
            (-40.0, -20.0),
            (-10.0, -4.0),
            (-400.0, -200.0),
            (-4.0, -6.0),
            (-40.0, 20.0),
            (40.0, -20.0),
            (4.0, 6.0),
        ] {
            let _ = ex(
                &mut s,
                "param.set",
                &json!({"values": {"w": mm(w), "h": mm(h)}}),
            );
            let v = [(0.0, 0.0), (w, 0.0), (w, h), (0.0, h)];
            let ops = if which == "fillet" {
                vec![Op::Fillet(vec![1], "r")]
            } else {
                vec![Op::Cham2(vec![1], "d", "e")]
            };
            let vals: Vals = [
                ("r".to_string(), 3.0),
                ("d".to_string(), 3.0),
                ("e".to_string(), 4.0),
            ]
            .into_iter()
            .collect();
            let (want, either) = match outline_area(&v, &ops, &vals, 1.0, 1e-6) {
                Some((a, turned)) => (Some(a), turned),
                None => (None, false),
            };
            state(&mut s, want, either, &format!("{tag} w {w} h {h}"));
            let _ = ex(
                &mut s,
                "param.set",
                &json!({"values": {"w": "40 mm", "h": "20 mm"}}),
            );
            if state(
                &mut s,
                Some(drawn),
                false,
                &format!("{tag} w {w} h {h} back in one step"),
            ) {
                ret += 1;
            } else {
                bad += 1;
                s = common::session();
                make(&mut s);
            }
        }
        println!("PROBE {tag} SUMMARY: returns right {ret}, wrong {bad}");
    }
}

/// The words a failed sketch gains, on sketches that never had a corner.
#[test]
fn r2g_words() {
    // (1) A dimension that conflicts, added last.
    let mut s = common::session();
    new_doc(&mut s, 1.0, 1e-6, false);
    ok(
        &mut s,
        "w1",
        "sketch.rect",
        json!({"sketch": "S", "from": [0, 0], "to": [40, 20]}),
    );
    ok(
        &mut s,
        "w1",
        "sketch.constrain",
        json!({"sketch": "S", "type": "distance", "entities": ["e5"], "value": "40 mm"}),
    );
    let c = ex(
        &mut s,
        "sketch.constrain",
        &json!({"sketch": "S", "type": "distance", "entities": ["e7"], "value": "30 mm"}),
    );
    println!(
        "PROBE WORDS conflicting dimension added: {}",
        match &c {
            Ok(v) => cut(&v.to_string(), 600),
            Err(e) => cut(e, 600),
        }
    );
    println!("PROBE WORDS inspect: {}", sketch_line(&inspect(&mut s)));
    // (2) A variable taken where the sketch cannot follow.
    let mut s = common::session();
    new_doc(&mut s, 1.0, 1e-6, false);
    ok(
        &mut s,
        "w2",
        "variable.set",
        json!({"name": "w", "expr": "40 mm"}),
    );
    ok(
        &mut s,
        "w2",
        "sketch.circle",
        json!({"sketch": "S", "center": [0, 0], "radius": "w"}),
    );
    let v = ex(
        &mut s,
        "variable.set",
        &json!({"name": "w", "expr": "-5 mm"}),
    );
    println!(
        "PROBE WORDS negative radius: {}",
        sketch_line(&inspect(&mut s))
    );
    // (3) A triangle whose sides cannot close.
    let mut s = common::session();
    new_doc(&mut s, 1.0, 1e-6, false);
    for (n, val) in [("a", "10 mm"), ("b", "10 mm"), ("c", "10 mm")] {
        ok(
            &mut s,
            "w3",
            "variable.set",
            json!({"name": n, "expr": val}),
        );
    }
    ok(
        &mut s,
        "w3",
        "sketch.polyline",
        json!({"sketch": "S", "points": [[0, 0], [10, 0], [5, 8]], "closed": true}),
    );
    for (line, n) in [("e4", "a"), ("e5", "b"), ("e6", "c")] {
        ok(
            &mut s,
            "w3",
            "sketch.constrain",
            json!({"sketch": "S", "type": "distance", "entities": [line], "value": n}),
        );
    }
    ok(
        &mut s,
        "w3",
        "variable.set",
        json!({"name": "c", "expr": "30 mm"}),
    );
    println!(
        "PROBE WORDS triangle that cannot close: {}",
        sketch_line(&inspect(&mut s))
    );
    // (4) Many dimensions changed at once.
    ok(
        &mut s,
        "w3",
        "variable.set",
        json!({"name": "c", "expr": "10 mm"}),
    );
    ok(
        &mut s,
        "w3",
        "variable.set",
        json!({"name": "a", "expr": "1 mm"}),
    );
    println!(
        "PROBE WORDS triangle a 1: {}",
        sketch_line(&inspect(&mut s))
    );
}

// ------------------------------------------------------------- round 3

/// The notch at scales 1e-3 and 1e3 (its fixed sizes scaled), the
/// unequal rectangle (its width named `W`), two-step paths on the L.
#[test]
fn r3a_fixed_shapes() {
    for (k, tol, tilted) in [(1e-3, 1e-9, true), (1e3, 1e-3, false)] {
        let notch_pts: Vec<[String; 2]> = vec![
            [mm(0.0), mm(0.0)],
            [mm(40.0 * k), mm(0.0)],
            [mm(40.0 * k), mm(20.0 * k)],
            [format!("{} + a", mm(20.0 * k)), mm(20.0 * k)],
            [mm(20.0 * k), format!("{} - p", mm(20.0 * k))],
            [format!("{} - a", mm(20.0 * k)), mm(20.0 * k)],
            [mm(0.0), mm(20.0 * k)],
        ];
        let notch_verts = |v: &Vals| {
            let (a, p) = (v["a"], v["p"]);
            vec![
                (0.0, 0.0),
                (40.0, 0.0),
                (40.0, 20.0),
                (20.0 + a, 20.0),
                (20.0, 20.0 - p),
                (20.0 - a, 20.0),
                (0.0, 20.0),
            ]
        };
        let rounded = Shape {
            name: "notch rounded (scaled)",
            vars: vec![("a", 5.0, false), ("p", 8.0, false), ("r", 1.0, false)],
            pts: notch_pts.clone(),
            verts: Box::new(notch_verts),
            ops: vec![Op::Fillet(vec![3, 4, 5], "r")],
            tries: vec![
                ("p", vec![4.0, 1.0, 0.1, 0.0, -8.0, 19.0, 25.0]),
                ("a", vec![1.0, 0.1, 0.0, 15.0, 20.0, -5.0]),
                ("r", vec![2.0, 3.0, 4.0, 0.0]),
            ],
            together: vec![vec![("a", 1.0), ("p", 1.0)], vec![("a", -5.0), ("p", -8.0)]],
        };
        sweep(&rounded, k, tol, tilted);
        let cut = Shape {
            name: "notch cut angle (scaled)",
            vars: vec![
                ("a", 5.0, false),
                ("p", 8.0, false),
                ("d", 1.0, false),
                ("al", 40.0, true),
            ],
            pts: notch_pts,
            verts: Box::new(notch_verts),
            ops: vec![Op::ChamA(vec![3, 4, 5], "d", "al")],
            tries: vec![
                ("p", vec![4.0, 1.0, 0.0, -8.0, 19.0]),
                ("a", vec![1.0, 0.0, 15.0, -5.0]),
                ("al", vec![10.0, 60.0, 100.0, 0.0, -40.0]),
            ],
            together: vec![vec![("a", -5.0), ("p", -8.0)]],
        };
        sweep(&cut, k, tol, tilted);
    }
    for (k, tol, tilted) in [(1.0, 1e-6, false), (1e-3, 1e-9, true), (1e3, 1e-3, false)] {
        let unequal = Shape {
            name: "unequal",
            vars: vec![("W", 1000.0, false), ("H", 1.0, false), ("r", 0.3, false)],
            pts: rect_pts(),
            verts: Box::new(|v: &Vals| {
                vec![(0.0, 0.0), (v["W"], 0.0), (v["W"], v["H"]), (0.0, v["H"])]
            }),
            ops: vec![Op::Fillet(vec![0, 1, 2, 3], "r")],
            tries: vec![
                ("W", vec![10000.0, 2.0, 0.61, 0.6, -1000.0]),
                ("H", vec![0.61, 0.6, 0.5, 0.0, -1.0]),
                ("r", vec![0.49, 0.5, 0.01, 0.0]),
            ],
            together: vec![
                vec![("W", -1000.0), ("H", -1.0)],
                vec![("H", 100.0), ("r", 40.0)],
            ],
        };
        sweep(&unequal, k, tol, tilted);
    }
}

/// Two steps away and one back, on the L rounded and cut.
#[test]
fn r3b_two_steps() {
    for sh in shapes().into_iter().take(2) {
        let (k, tol) = (1.0, 1e-6);
        let tag = format!("{} two steps", sh.name);
        let drawn: Vals = sh
            .vars
            .iter()
            .map(|(n, v, _)| ((*n).to_string(), *v))
            .collect();
        let dv = (sh.verts)(&drawn);
        let sign = signed_area(&dv).signum();
        let back_area = outline_area(&dv, &sh.ops, &drawn, sign, tol)
            .map(|a| a.0)
            .unwrap_or(f64::NAN);
        let back: Vec<(&str, f64)> = sh.vars.iter().map(|(n, v, _)| (*n, *v)).collect();
        let singles: Vec<(&str, f64)> = sh
            .tries
            .iter()
            .flat_map(|(n, vs)| vs.iter().map(move |v| (*n, *v)))
            .collect();
        let mut s = common::session();
        build(&mut s, &sh, k, tol, false, &tag);
        let (mut right, mut wrong) = (0, 0);
        for (i, a) in singles.iter().enumerate() {
            for b in singles.iter().skip(i + 1).step_by(3) {
                if a.0 == b.0 {
                    continue;
                }
                let mut vals = drawn.clone();
                vals.insert(a.0.to_string(), a.1);
                let _ = pset(&mut s, &sh, &[*a], k);
                let va = (sh.verts)(&vals);
                let wa = outline_area(&va, &sh.ops, &vals, sign, tol);
                state(
                    &mut s,
                    wa.map(|x| x.0),
                    wa.is_some_and(|x| x.1),
                    &format!("{tag} [{}={} then {}={}] first", a.0, a.1, b.0, b.1),
                );
                vals.insert(b.0.to_string(), b.1);
                let _ = pset(&mut s, &sh, &[*b], k);
                let vb = (sh.verts)(&vals);
                let wb = outline_area(&vb, &sh.ops, &vals, sign, tol);
                state(
                    &mut s,
                    wb.map(|x| x.0),
                    wb.is_some_and(|x| x.1),
                    &format!("{tag} [{}={} then {}={}] second", a.0, a.1, b.0, b.1),
                );
                let _ = pset(&mut s, &sh, &back, k);
                if state(
                    &mut s,
                    Some(back_area),
                    false,
                    &format!(
                        "{tag} [{}={} then {}={}] back in one step",
                        a.0, a.1, b.0, b.1
                    ),
                ) {
                    right += 1;
                } else {
                    wrong += 1;
                    s = common::session();
                    build(&mut s, &sh, k, tol, false, &tag);
                }
            }
        }
        println!("PROBE {tag} SUMMARY: returns right {right}, wrong {wrong}");
    }
}

/// A part of tens of micrometres at a tolerance of 1e-3 mm, extruded ten
/// tolerances deep; tiny fillets there; a held fillet shrunk below what a
/// corner's cut can take.
#[test]
fn r3c_micro_and_tiny() {
    let tag = "micro part tol 1e-3 (deep)";
    let k = 1e-3;
    let mut s = common::session();
    ok(
        &mut s,
        tag,
        "file.new",
        json!({"units": "mm", "tolerance": 1e-3}),
    );
    ok(&mut s, tag, "sketch.create", json!({"name": "S"}));
    for (n, v) in [("w", 40.0), ("h", 20.0), ("r", 3.0)] {
        ok(
            &mut s,
            tag,
            "variable.set",
            json!({"name": n, "expr": mm(v * k)}),
        );
    }
    ok(
        &mut s,
        tag,
        "sketch.rect",
        json!({"sketch": "S", "from": ["0 mm", "0 mm"], "to": ["w", "h"]}),
    );
    ok(
        &mut s,
        tag,
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e1", "e2", "e3", "e4"], "radius": "r"}),
    );
    ok(
        &mut s,
        tag,
        "feature.extrude",
        json!({"sketch": "S", "distance": 10.0 * k, "name": "Body"}),
    );
    for r in [3.0, 2.0, 1.5, 1.1, 0.9, 5.0, 8.0, 8.9, 9.0, 9.5, 3.0] {
        ok(
            &mut s,
            tag,
            "variable.set",
            json!({"name": "r", "expr": mm(r * k)}),
        );
        let want = if r > 1.0 && 20.0 - 2.0 * r > 1.0 {
            Some((800.0 - (4.0 - PI) * r * r) * k * k * 10.0 * k)
        } else {
            None
        };
        state(&mut s, want, false, &format!("{tag} r {r} tol"));
    }
    for theta_deg in [90.0_f64, 150.0, 170.0] {
        for r_tols in [2.0, 5.0, 20.0] {
            let tag =
                format!("tiny fillet tol 1e-3 k 1e-3 (deep) theta {theta_deg} r {r_tols} tol");
            let theta = theta_deg.to_radians();
            let side = 40.0 * k;
            let mut s = common::session();
            ok(
                &mut s,
                &tag,
                "file.new",
                json!({"units": "mm", "tolerance": 1e-3}),
            );
            ok(&mut s, &tag, "sketch.create", json!({"name": "S"}));
            ok(
                &mut s,
                &tag,
                "sketch.polyline",
                json!({"sketch": "S", "points": [[0.0, 0.0], [side, 0.0], [side * theta.pcos(), side * theta.psin()]], "closed": true}),
            );
            let r = r_tols * 1e-3;
            let f = ex(
                &mut s,
                "sketch.fillet",
                &json!({"sketch": "S", "corners": ["e1"], "radius": r}),
            );
            ok(
                &mut s,
                &tag,
                "feature.extrude",
                json!({"sketch": "S", "distance": 10.0 * k, "name": "Body"}),
            );
            let area = 0.5 * side * side * theta.psin() - fillet_cut(r, theta);
            let (built, body, err) = body_state(&mut s);
            let right = body.is_some_and(|(v, valid)| {
                valid && (v - area * 10.0 * k).abs() <= 1e-9 * area * 10.0 * k
            });
            println!(
                "PROBE {tag}: fillet {}; extrude built {built} right {right} {err}",
                match &f {
                    Ok(v) => format!("{} {}", v["status"], cut(&v["error"].to_string(), 250)),
                    Err(e) => format!("refused: {}", cut(e, 250)),
                }
            );
        }
    }
    // A held fillet at a corner of 170 degrees, its radius shrunk until its
    // cut is below the tolerance, and back.
    let tag = "held fillet shrunk at 170 degrees";
    let mut s = common::session();
    ok(
        &mut s,
        tag,
        "file.new",
        json!({"units": "mm", "tolerance": 1e-6}),
    );
    ok(&mut s, tag, "sketch.create", json!({"name": "S"}));
    ok(
        &mut s,
        tag,
        "variable.set",
        json!({"name": "r", "expr": "0.00002 mm"}),
    );
    let theta = 170.0_f64.to_radians();
    ok(
        &mut s,
        tag,
        "sketch.polyline",
        json!({"sketch": "S", "points": [["0 mm", "0 mm"], ["40 mm", "0 mm"], [mm(40.0 * theta.pcos()), mm(40.0 * theta.psin())]], "closed": true}),
    );
    let f = ex(
        &mut s,
        "sketch.fillet",
        &json!({"sketch": "S", "corners": ["e1"], "radius": "r"}),
    );
    println!(
        "PROBE {tag}: fillet {}",
        match &f {
            Ok(v) => cut(&v.to_string(), 300),
            Err(e) => cut(e, 300),
        }
    );
    ok(
        &mut s,
        tag,
        "feature.extrude",
        json!({"sketch": "S", "distance": 1, "name": "Body"}),
    );
    for r in [2e-5, 1e-5, 5e-6, 2e-6, 2e-5, 1.0, 2e-5] {
        ok(
            &mut s,
            tag,
            "variable.set",
            json!({"name": "r", "expr": mm(r)}),
        );
        let d = r / (theta / 2.0).ptan();
        let want = if d > 1e-6 {
            Some(800.0 * theta.psin() - fillet_cut(r, theta))
        } else {
            None
        };
        state(&mut s, want, false, &format!("{tag} r {r} (cut {d:e})"));
    }
}

/// The level guard where both lines of the corner are level only by
/// coordinates written differently ("0 mm" and "0", "w" and "w + 0 mm"):
/// no guard; the half turn and back.
#[test]
fn r3d_unlevelled_spelling() {
    for which in ["fillet", "cut two"] {
        let tag = format!("spelled apart {which}");
        let make = |s: &mut Session| {
            new_doc(s, 1.0, 1e-6, false);
            for (n, v) in [("w", "40 mm"), ("h", "20 mm")] {
                ok(s, &tag, "variable.set", json!({"name": n, "expr": v}));
                ok(
                    s,
                    &tag,
                    "variable.publish",
                    json!({"name": n, "label": n, "unit": "mm"}),
                );
            }
            ok(
                s,
                &tag,
                "sketch.polyline",
                json!({"sketch": "S", "points": [["0 mm", "0 mm"], ["w", "0"], ["w + 0 mm", "h"], ["0", "h"]], "closed": true}),
            );
            let f = if which == "fillet" {
                ok(
                    s,
                    &tag,
                    "sketch.fillet",
                    json!({"sketch": "S", "corners": ["e2"], "radius": "3 mm"}),
                )
            } else {
                ok(
                    s,
                    &tag,
                    "sketch.chamfer",
                    json!({"sketch": "S", "corners": ["e2"], "distance": "3 mm", "second": "4 mm"}),
                )
            };
            println!(
                "PROBE {tag}: made kept {} redundant {} construction {}",
                f["kept"], f["redundant"], f["construction"]
            );
            ok(
                s,
                &tag,
                "feature.extrude",
                json!({"sketch": "S", "distance": 1, "name": "Body"}),
            );
        };
        let mut s = common::session();
        make(&mut s);
        let drawn = if which == "fillet" {
            800.0 - fillet_cut(3.0, PI / 2.0)
        } else {
            794.0
        };
        state(&mut s, Some(drawn), false, &format!("{tag} drawn"));
        let (mut ret, mut bad, mut stored_turned) = (0, 0, 0);
        for (w, h) in [
            (-40.0, -20.0),
            (-10.0, -4.0),
            (-400.0, -200.0),
            (-4.0, -6.0),
            (-40.0, 20.0),
            (40.0, -20.0),
            (-80.0, -40.0),
            (-20.0, -10.0),
        ] {
            let _ = ex(
                &mut s,
                "param.set",
                &json!({"values": {"w": mm(w), "h": mm(h)}}),
            );
            let v = [(0.0, 0.0), (w, 0.0), (w, h), (0.0, h)];
            let ops = if which == "fillet" {
                vec![Op::Fillet(vec![1], "r")]
            } else {
                vec![Op::Cham2(vec![1], "d", "e")]
            };
            let vals: Vals = [
                ("r".to_string(), 3.0),
                ("d".to_string(), 3.0),
                ("e".to_string(), 4.0),
            ]
            .into_iter()
            .collect();
            let (want, either) = match outline_area(&v, &ops, &vals, 1.0, 1e-6) {
                Some((a, turned)) => (Some(a), turned),
                None => (None, false),
            };
            if state(&mut s, want, either, &format!("{tag} w {w} h {h}")) && w < 0.0 && h < 0.0 {
                stored_turned += 1;
            }
            let _ = ex(
                &mut s,
                "param.set",
                &json!({"values": {"w": "40 mm", "h": "20 mm"}}),
            );
            if state(
                &mut s,
                Some(drawn),
                false,
                &format!("{tag} w {w} h {h} back in one step"),
            ) {
                ret += 1;
            } else {
                bad += 1;
                s = common::session();
                make(&mut s);
            }
        }
        println!(
            "PROBE {tag} SUMMARY: half turns stored {stored_turned}, returns right {ret}, wrong {bad}"
        );
    }
}
