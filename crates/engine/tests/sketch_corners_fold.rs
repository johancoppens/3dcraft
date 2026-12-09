//! Held corners of `sketch.fillet` and `sketch.chamfer` and the images of
//! `sketch.mirror` through values that cannot be drawn, and back (the
//! review of 2026-12-09, R1-1 to R1-3, R1-5). Before, a corner was tied
//! by constraints that did not know which side they were on (a tangency
//! leaves the centre on either side of its line, a distance from the
//! corner point leaves the cut on either side of it), so a radius, a
//! distance or a width taken through 0, below it or past what fits left
//! a valid body that was wrong with the sketch ok (830.21 where 798.07,
//! 807.5 where 792.5), or a sketch failed for good, and the file kept it.
//!
//! Now a state that cannot be drawn fails the sketch, in words that name
//! what was changed and its value, and stores nothing; back at values
//! that can be drawn the body is the closed form, with nothing left to
//! move. A corner keeps the side it was drawn on: values that would turn
//! it inside out (a width below 0, the corner's angle through 0 or half a
//! turn) fail the same way. One variable at a time and several at once,
//! with undo and redo and a save and open in the middle, at 1e-3, 1 and
//! 1e3, on the xy plane and on a datum plane turned 30 degrees about x
//! and moved 7 along its normal.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;

use common::checked::run;
use common::{session_in, workdir};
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

/// What a state of the values must give.
#[derive(Clone, Copy)]
enum Want<'a> {
    /// Values that can be drawn: the shape, of this area, held (0 degrees
    /// of freedom), no constraint conflicting, and none redundant but
    /// those that were when it was drawn (the kept way of a levelled
    /// line, a mirror's hold of a shared point: `Walk::redundant`).
    Right(f64),
    /// Values that cannot be drawn, or that would turn a corner inside
    /// out: the sketch fails, its words name each of these (a variable,
    /// or the expression a hold is written with) with its value now, and
    /// every point stays where the last state that could be drawn left it.
    Fails(&'a [&'a str]),
}

/// A document walked through states of its variables.
struct Walk {
    s: Session,
    /// Where its session saves and opens.
    dir: std::path::PathBuf,
    /// The scale of the document, and the depth of the body.
    k: f64,
    depth: f64,
    /// The constraints the solver lists as redundant, as it did when the
    /// shape was drawn: the kept ways of levelled lines, a mirror's holds
    /// of shared points. Exactly these, in every state that is right.
    redundant: Vec<Value>,
    /// The sketch's entities as the document keeps them (where the next
    /// solve starts), as the last state that could be drawn left them.
    drawn: Option<Value>,
    what: String,
}

impl Walk {
    fn new(k: f64, tilted: bool, what: &str) -> Self {
        let dir = workdir(
            "sketch-corners-fold",
            &format!("{}-{k}-{tilted}", what.replace([' ', ','], "-")),
        );
        let mut s = session_in(&dir);
        new_document(&mut s, k, tilted);
        Self {
            s,
            dir,
            k,
            depth: 2.0 * k,
            redundant: Vec::new(),
            drawn: None,
            what: format!("{what} at {k}{}", if tilted { " tilted" } else { "" }),
        }
    }

    fn run(&mut self, id: &str, params: Value) -> Value {
        run(&mut self.s, id, params)
    }

    /// A length variable, in units of the scale.
    fn set(&mut self, name: &str, value: f64) {
        let expr = format!("{} mm", value * self.k);
        self.run("variable.set", json!({"name": name, "expr": expr}));
    }

    fn set_angle(&mut self, name: &str, degrees: f64) {
        self.run(
            "variable.set",
            json!({"name": name, "expr": format!("{degrees} deg")}),
        );
    }

    fn extrude(&mut self) {
        let depth = self.depth;
        let made = self.run(
            "feature.extrude",
            json!({"sketch": "S", "distance": depth, "name": "Body"}),
        );
        assert_eq!(made["status"], "ok", "{}: {made}", self.what);
    }

    fn inspect(&mut self) -> Value {
        self.run("sketch.inspect", json!({"sketch": "S"}))
    }

    /// The entities of the sketch as the document keeps them: what a
    /// failed solve must leave alone (`sketch.inspect` shows a failed
    /// sketch where the failed solve put it).
    fn stored(&mut self) -> Value {
        let document = self.run("document.inspect", json!({}));
        document["features"]
            .as_array()
            .and_then(|f| f.iter().find(|f| f["name"] == "S"))
            .map_or(Value::Null, |f| f["params"]["entities"].clone())
    }

    /// The body `Body`: whether its feature is ok, and its volume and
    /// validity.
    fn body(&mut self) -> (bool, Option<(f64, bool)>) {
        let document = self.run("document.inspect", json!({}));
        let built = document["features"]
            .as_array()
            .and_then(|f| f.iter().find(|f| f["name"] == "Body"))
            .is_some_and(|f| f["status"] == "ok");
        let body = document["bodies"]
            .as_array()
            .and_then(|b| b.iter().find(|b| b["name"] == "Body"))
            .and_then(|b| Some((b["volume"].as_f64()?, b["valid"] == true)));
        (built, body)
    }

    /// The state `want` says, after `step`. `area` is in units of the
    /// scale squared.
    #[track_caller]
    fn check(&mut self, want: Want, step: &str) {
        let what = format!("{}, {step}", self.what);
        let inspected = self.inspect();
        let stored = self.stored();
        assert!(stored.is_array(), "{what}: no stored sketch");
        let (built, body) = self.body();
        let shown = format!("{what}: sketch {inspected}, body {body:?}");
        if self.drawn.is_none() && self.redundant.is_empty() {
            self.redundant = inspected
                .get("redundant")
                .and_then(Value::as_array)
                .cloned()
                .unwrap_or_default();
        }
        let right = |area: f64| -> Result<(), String> {
            if inspected["status"] != "ok" {
                return Err(format!("the sketch is not ok: {shown}"));
            }
            if inspected["dof"] != 0 {
                return Err(format!("degrees of freedom left: {shown}"));
            }
            let listed = inspected
                .get("redundant")
                .and_then(Value::as_array)
                .cloned()
                .unwrap_or_default();
            if listed != self.redundant || inspected.get("conflicting").is_some() {
                return Err(format!("redundant or conflicting constraints: {shown}"));
            }
            let Some((volume, true)) = body.filter(|_| built) else {
                return Err(format!("no valid body: {shown}"));
            };
            let expected = area * self.k * self.k * self.depth;
            if (volume - expected).abs() > 1e-9 * expected {
                return Err(format!("{what}: volume {volume}, expected {expected}"));
            }
            Ok(())
        };
        let fails = |names: &[&str]| -> Result<(), String> {
            if inspected["status"] != "failed" {
                return Err(format!(
                    "values that cannot be drawn, and the sketch does not fail: {shown}"
                ));
            }
            let words = inspected["error"].as_str().unwrap_or_default();
            for name in names {
                if !words.contains(&format!("`{name}`, now ")) {
                    return Err(format!(
                        "{what}: the words do not name `{name}` and its value: {words}"
                    ));
                }
            }
            if let Some(drawn) = &self.drawn
                && drawn != &stored
            {
                return Err(format!(
                    "{what}: the failed sketch was stored moved: {stored} where it was drawn {drawn}"
                ));
            }
            if built {
                return Err(format!("a body of a sketch that fails: {shown}"));
            }
            Ok(())
        };
        match want {
            Want::Right(area) => {
                if let Err(why) = right(area) {
                    panic!("{why}");
                }
                println!("FOLD {what}: right");
                self.drawn = Some(stored);
            }
            Want::Fails(names) => {
                if let Err(why) = fails(names) {
                    panic!("{why}");
                }
                println!(
                    "FOLD {what}: fails: {}",
                    inspected["error"].as_str().unwrap_or_default()
                );
            }
        }
    }
}

// ------------------------------------------------------------- the shapes

/// A rectangle `w` by `h` with `n` of its corners rounded by `r`.
fn rounded(w: f64, h: f64, r: f64, n: f64) -> f64 {
    w * h - n * (1.0 - PI / 4.0) * r * r
}

/// The rectangle from (0, 0) to (`w`, `h`), held, at 40 by 20.
fn held_rectangle(walk: &mut Walk) {
    walk.set("w", 40.0);
    walk.set("h", 20.0);
    let made = walk.run(
        "sketch.rect",
        json!({"sketch": "S", "from": ["0 mm", "0 mm"], "to": ["w", "h"]}),
    );
    assert_eq!(made["dof"], 0, "{made}");
}

/// Whether four corners rounded by `r` fit a rectangle `w` by `h` drawn
/// the way it was (both sizes above 0).
fn roundable(w: f64, h: f64, r: f64) -> bool {
    r > 0.0 && w > 2.0 * r && h > 2.0 * r
}

#[test]
fn four_rounded_corners_come_back_whatever_their_values_went_through() {
    for k in SCALES {
        for tilted in [false, true] {
            let mut walk = Walk::new(k, tilted, "four fillets");
            held_rectangle(&mut walk);
            walk.set("r", 3.0);
            let made = walk.run(
                "sketch.fillet",
                json!({"sketch": "S", "corners": ["e1", "e2", "e3", "e4"], "radius": "r"}),
            );
            assert_eq!(made["status"], "ok", "{made}");
            walk.extrude();
            let right = Want::Right(rounded(40.0, 20.0, 3.0, 4.0));
            walk.check(right, "drawn");

            // The radius to 0, to half the shorter side, past it, far past
            // it and below 0: back each time.
            for bad in [0.0, 10.0, 10.01, 12.0, 30.0, -3.0] {
                walk.set("r", bad);
                walk.check(Want::Fails(&["r"]), &format!("r {bad}"));
                walk.set("r", 3.0);
                walk.check(right, &format!("r back from {bad}"));
            }
            // The width down to what the arcs leave, through 0 and below
            // it (the rectangle inside out): back in one step, and step
            // by step.
            walk.set("w", 10.0);
            walk.check(Want::Right(rounded(10.0, 20.0, 3.0, 4.0)), "w 10");
            for bad in [6.0, 3.0, 2.0, 0.0, -2.0, -5.0, -40.0] {
                walk.set("w", bad);
                walk.check(Want::Fails(&["w"]), &format!("w {bad}"));
            }
            walk.set("w", 40.0);
            walk.check(right, "w back");
            for bad in [-40.0, 0.0] {
                walk.set("w", bad);
                walk.check(Want::Fails(&["w"]), &format!("w {bad} in one step"));
                walk.set("w", 40.0);
                walk.check(right, &format!("w back from {bad}"));
            }
            walk.set("h", -20.0);
            walk.check(Want::Fails(&["h"]), "h -20");
            walk.set("h", 20.0);
            walk.check(right, "h back");

            // Sizes set one variable at a time, through states that cannot
            // be drawn and states that can, ten times larger and a tenth.
            let (mut w, mut h, mut r) = (40.0, 20.0, 3.0);
            let mut changed: Vec<&str> = Vec::new();
            for (tw, th, tr) in [
                (400.0, 200.0, 30.0),
                (4.0, 2.0, 0.3),
                (40.0, 20.0, 3.0),
                (20.0, 40.0, 9.99),
                (400.0, 200.0, 30.0),
                (40.0, 20.0, 3.0),
            ] {
                for (name, value) in [("w", tw), ("h", th), ("r", tr)] {
                    match name {
                        "w" => w = value,
                        "h" => h = value,
                        _ => r = value,
                    }
                    walk.set(name, value);
                    if !changed.contains(&name) {
                        changed.push(name);
                    }
                    let step = format!("{w} x {h} r {r}");
                    if roundable(w, h, r) {
                        walk.check(Want::Right(rounded(w, h, r, 4.0)), &step);
                        changed.clear();
                    } else {
                        // Every variable changed since the sketch last
                        // solved is named.
                        walk.check(Want::Fails(&changed), &step);
                    }
                }
            }
        }
    }
}

#[test]
fn one_rounded_corner_comes_back() {
    for k in SCALES {
        let mut walk = Walk::new(k, false, "one fillet");
        held_rectangle(&mut walk);
        walk.set("r", 3.0);
        walk.run(
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e3"], "radius": "r"}),
        );
        walk.extrude();
        let right = Want::Right(rounded(40.0, 20.0, 3.0, 1.0));
        walk.check(right, "drawn");
        // The review's script: 10, 3 (the radius), 40.
        walk.set("w", 10.0);
        walk.check(Want::Right(rounded(10.0, 20.0, 3.0, 1.0)), "w 10");
        walk.set("w", 3.0);
        walk.check(Want::Fails(&["w"]), "w 3");
        walk.set("w", 40.0);
        walk.check(right, "w 40");
        for bad in [3.0, 2.0, -5.0, -40.0] {
            walk.set("w", bad);
            walk.check(Want::Fails(&["w"]), &format!("w {bad}"));
        }
        walk.set("w", 40.0);
        walk.check(right, "w back");
        for bad in [3.0, 0.0, -20.0] {
            walk.set("h", bad);
            walk.check(Want::Fails(&["h"]), &format!("h {bad}"));
            walk.set("h", 20.0);
            walk.check(right, &format!("h back from {bad}"));
        }
        // Both sizes below 0 would turn the rectangle half round, the
        // corner the right way round: its level lines keep their way, so
        // that fails too, and nothing is stored there.
        walk.set("w", -40.0);
        walk.check(Want::Fails(&["w"]), "w -40");
        walk.set("h", -20.0);
        walk.check(Want::Fails(&["w", "h"]), "w -40 h -20");
        walk.set("w", 40.0);
        walk.check(Want::Fails(&["h"]), "w 40 h -20");
        walk.set("h", 20.0);
        walk.check(right, "back from the half turn");
    }
}

// --------------------------------------------------------------- chamfers

#[test]
fn cut_corners_come_back_whatever_their_values_went_through() {
    for k in SCALES {
        for tilted in [false, true] {
            // Four corners cut by one distance.
            let mut walk = Walk::new(k, tilted, "four chamfers");
            held_rectangle(&mut walk);
            walk.set("d", 3.0);
            walk.run(
                "sketch.chamfer",
                json!({"sketch": "S", "corners": ["e1", "e2", "e3", "e4"], "distance": "d"}),
            );
            walk.extrude();
            let area = |w: f64, h: f64, d: f64| w * h - 2.0 * d * d;
            let right = Want::Right(area(40.0, 20.0, 3.0));
            walk.check(right, "drawn");
            for bad in [0.0, 10.0, 12.0, 30.0, -3.0] {
                walk.set("d", bad);
                walk.check(Want::Fails(&["d"]), &format!("d {bad}"));
                walk.set("d", 3.0);
                walk.check(right, &format!("d back from {bad}"));
            }
            for bad in [6.0, 2.0, 0.0, -40.0] {
                walk.set("w", bad);
                walk.check(Want::Fails(&["w"]), &format!("w {bad}"));
            }
            walk.set("w", 40.0);
            walk.check(right, "w back");
            walk.set("h", -20.0);
            walk.check(Want::Fails(&["h"]), "h -20");
            walk.set("h", 20.0);
            walk.check(right, "h back");
            walk.set("d", 9.0);
            walk.check(Want::Right(area(40.0, 20.0, 9.0)), "d 9");

            // One corner cut by two distances: 3 along the bottom, 5 up
            // the right side.
            let mut walk = Walk::new(k, tilted, "a chamfer by two distances");
            held_rectangle(&mut walk);
            walk.set("d", 3.0);
            walk.set("e", 5.0);
            walk.run(
                "sketch.chamfer",
                json!({"sketch": "S", "corners": ["e3"], "distance": "d", "second": "e"}),
            );
            walk.extrude();
            let right = Want::Right(800.0 - 7.5);
            walk.check(right, "drawn");
            for (name, bad) in [
                ("e", 0.0),
                ("e", 20.0),
                ("e", 30.0),
                ("e", -5.0),
                ("d", 0.0),
                ("d", 40.0),
                ("d", 50.0),
                ("d", -3.0),
                ("h", 5.0),
                ("h", 2.0),
                ("h", 0.0),
                ("h", -20.0),
                ("w", 3.0),
                ("w", -40.0),
            ] {
                let good = match name {
                    "e" => 5.0,
                    "d" => 3.0,
                    "h" => 20.0,
                    _ => 40.0,
                };
                walk.set(name, bad);
                walk.check(Want::Fails(&[name]), &format!("{name} {bad}"));
                walk.set(name, good);
                walk.check(right, &format!("{name} back from {bad}"));
            }
            walk.set("e", 19.0);
            walk.set("d", 39.0);
            walk.check(Want::Right(800.0 - 19.0 * 39.0 / 2.0), "e 19 d 39");

            // One corner cut by a distance and an angle.
            let mut walk = Walk::new(k, tilted, "a chamfer by distance and angle");
            held_rectangle(&mut walk);
            walk.set("d", 4.0);
            walk.set_angle("a", 30.0);
            walk.run(
                "sketch.chamfer",
                json!({"sketch": "S", "corners": ["e3"], "distance": "d", "angle": "a"}),
            );
            walk.extrude();
            let cut = |d: f64, degrees: f64| d * d * degrees.to_radians().ptan() / 2.0;
            let right = Want::Right(800.0 - cut(4.0, 30.0));
            walk.check(right, "drawn");
            for bad in [0.0, -30.0, 90.0, 100.0, 180.0, 210.0, 80.0] {
                // At 80 degrees the cut would leave the right side past
                // its far end: 4 tan(80 deg) is 22.7 of 20.
                walk.set_angle("a", bad);
                walk.check(Want::Fails(&["a"]), &format!("a {bad}"));
                walk.set_angle("a", 30.0);
                walk.check(right, &format!("a back from {bad}"));
            }
            walk.set_angle("a", 60.0);
            walk.check(Want::Right(800.0 - cut(4.0, 60.0)), "a 60");
            walk.set_angle("a", 30.0);
            walk.check(right, "a 30 again");
            for (name, bad, good) in [
                ("d", 0.0, 4.0),
                ("d", 40.0, 4.0),
                ("d", -4.0, 4.0),
                ("w", 4.0, 40.0),
                ("w", -40.0, 40.0),
                ("h", 2.0, 20.0),
                ("h", -20.0, 20.0),
            ] {
                walk.set(name, bad);
                walk.check(Want::Fails(&[name]), &format!("{name} {bad}"));
                walk.set(name, good);
                walk.check(right, &format!("{name} back from {bad}"));
            }
        }
    }
}

// ------------------------------------------------------ a corner of angle t

/// The triangle (0, 0), (L, 0), (L cos t, L sin t): its corner at the
/// first point has the angle `t`.
fn triangle(walk: &mut Walk, degrees: f64) {
    walk.set("L", 20.0);
    walk.set_angle("t", degrees);
    let made = walk.run(
        "sketch.polyline",
        json!({"sketch": "S", "closed": true,
            "points": [["0 mm", "0 mm"], ["L", "0 mm"], ["L * cos(t)", "L * sin(t)"]]}),
    );
    assert_eq!(made["dof"], 0, "{made}");
}

fn triangle_area(degrees: f64) -> f64 {
    200.0 * degrees.to_radians().psin()
}

/// What a fillet of radius `r` takes from a corner of this angle.
fn fillet_cut(r: f64, degrees: f64) -> f64 {
    let theta = degrees.to_radians();
    r * r * (1.0 / (theta / 2.0).ptan() - (PI - theta) / 2.0)
}

#[test]
fn a_corner_keeps_its_side_through_any_angle() {
    for k in SCALES {
        for tilted in [false, true] {
            // Rounded by 2: it fits from about 12 degrees on.
            let mut walk = Walk::new(k, tilted, "a rounded corner of angle t");
            triangle(&mut walk, 60.0);
            walk.set("r", 2.0);
            walk.run(
                "sketch.fillet",
                json!({"sketch": "S", "corners": ["e1"], "radius": "r"}),
            );
            walk.extrude();
            let right =
                |degrees: f64| Want::Right(triangle_area(degrees) - fillet_cut(2.0, degrees));
            walk.check(right(60.0), "drawn");
            for good in [90.0, 120.0, 170.0, 20.0, 60.0] {
                walk.set_angle("t", good);
                walk.check(right(good), &format!("t {good}"));
            }
            // An arc that does not fit, no corner at all, the corner
            // inside out (below 0, past half a turn): back each time.
            for bad in [5.0, 0.0, -5.0, -60.0, 180.0, 200.0, 300.0, -120.0] {
                walk.set_angle("t", bad);
                walk.check(Want::Fails(&["L * sin(t)"]), &format!("t {bad}"));
                walk.set_angle("t", 60.0);
                walk.check(right(60.0), &format!("t back from {bad}"));
            }
            // Step by step through 0 and back.
            for bad in [
                10.0, 5.0, 1.0, 0.0, -1.0, -5.0, -10.0, -60.0, -10.0, -1.0, 0.0, 1.0, 5.0,
            ] {
                walk.set_angle("t", bad);
                walk.check(
                    Want::Fails(&["L * sin(t)"]),
                    &format!("t {bad}, step by step"),
                );
            }
            walk.set_angle("t", 20.0);
            walk.check(right(20.0), "t 20 after the steps");
            // A whole turn on is the same corner.
            walk.set_angle("t", 420.0);
            walk.check(right(60.0), "t 420");

            // Cut by a distance and an angle.
            let mut walk = Walk::new(k, tilted, "a cut corner of angle t");
            triangle(&mut walk, 60.0);
            walk.set("d", 4.0);
            walk.set_angle("a", 40.0);
            walk.run(
                "sketch.chamfer",
                json!({"sketch": "S", "corners": ["e1"], "distance": "d", "angle": "a"}),
            );
            walk.extrude();
            // The cut's triangle: 4 along the first line, the angle `a` at
            // that end, the corner's angle `t`.
            let cut = |degrees: f64| {
                let (t, a) = (degrees.to_radians(), 40.0_f64.to_radians());
                let second = 4.0 * a.psin() / (a + t).psin();
                4.0 * second * t.psin() / 2.0
            };
            let right = |degrees: f64| Want::Right(triangle_area(degrees) - cut(degrees));
            walk.check(right(60.0), "drawn");
            for good in [90.0, 120.0, 20.0, 60.0] {
                walk.set_angle("t", good);
                walk.check(right(good), &format!("t {good}"));
            }
            // At 140 degrees and more the cut never meets the second line.
            for bad in [140.0, 170.0, 0.0, -60.0, 180.0, 300.0] {
                walk.set_angle("t", bad);
                walk.check(Want::Fails(&["L * sin(t)"]), &format!("t {bad}"));
                walk.set_angle("t", 60.0);
                walk.check(right(60.0), &format!("t back from {bad}"));
            }
        }
    }
}

/// Where a rounded corner stops: its arc of radius r leaves each line at
/// r / tan(t / 2) from the corner point, which is the whole line of
/// length L at t = 2 atan(r / L) (11.42 degrees for 2 on 20): right just
/// above, failed just below, and failed a hair either side of no corner
/// at all (t at 1e-9, 1e-6 and 1e-3 rad and below 0 by as much), where
/// the corner's two lines all but lie on each other: with words that name
/// the variable, nothing stored, and the corner whole when t is back.
#[test]
fn a_rounded_corner_fails_where_its_arc_no_longer_fits_and_a_hair_from_no_corner() {
    for k in SCALES {
        let mut walk = Walk::new(k, false, "a rounded corner near no corner");
        triangle(&mut walk, 60.0);
        walk.set("r", 2.0);
        walk.run(
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e1"], "radius": "r"}),
        );
        walk.extrude();
        let right = |degrees: f64| Want::Right(triangle_area(degrees) - fillet_cut(2.0, degrees));
        walk.check(right(60.0), "drawn");
        for hair in [
            "0.001",
            "0.000001",
            "0.000000001",
            "0",
            "-0.000000001",
            "-0.000001",
            "-0.001",
        ] {
            walk.run(
                "variable.set",
                json!({"name": "t", "expr": format!("{hair} rad")}),
            );
            walk.check(Want::Fails(&["L * sin(t)"]), &format!("t {hair} rad"));
            if hair == "0" {
                // The solve ends on the collapsed corner, which is
                // refused in its own words.
                let words = walk.inspect()["error"].to_string();
                assert!(
                    words.contains("the rounded corner at e1 has collapsed"),
                    "{words}"
                );
            }
            walk.set_angle("t", 60.0);
            walk.check(right(60.0), &format!("t back from {hair} rad"));
        }
        // Either side of where the arc takes the whole line.
        walk.set_angle("t", 20.0);
        walk.check(right(20.0), "t 20");
        walk.set_angle("t", 12.0);
        walk.check(right(12.0), "t 12");
        walk.set_angle("t", 11.0);
        walk.check(Want::Fails(&["L * sin(t)"]), "t 11");
        walk.set_angle("t", 12.0);
        walk.check(right(12.0), "t 12 again");
        walk.set_angle("t", 60.0);
        walk.check(right(60.0), "t 60 again");
    }
}

/// A rounded corner opened toward a straight line (the corner's angle
/// toward 180 degrees, where the arc and its ties shrink to nothing): up
/// to 178 degrees it is drawn and comes back to the angle it was drawn
/// with in one step, in every size. From 179 degrees on it is drawn too
/// (the sketch ok and held), and the one step back is right or fails the
/// sketch with words that name what changed, nothing stored (measured:
/// it fails in five of these six sizes; the solve starts from the stored
/// state, and ties a hundredth of the radius long are a poor start for a
/// far jump: the far drag owed in the design note); by way of 175 degrees
/// it comes back, always. The same when the angle and the radius change
/// together in one step, as a table's row or `param.set` changes them.
#[test]
fn a_rounded_corner_all_but_flat_comes_back_by_way_of_a_smaller_angle() {
    for (len, r) in [
        (20.0, 3.0),
        (20.0, 2.0),
        (40.0, 2.0),
        (40.0, 3.0),
        (100.0, 1.0),
        (10.0, 4.0),
    ] {
        let area = |degrees: f64, r: f64| {
            len * len * degrees.to_radians().psin() / 2.0 - fillet_cut(r, degrees)
        };
        let drawn = |what: &str| -> Walk {
            let mut walk = Walk::new(1.0, false, what);
            walk.set("L", len);
            walk.set_angle("t", 60.0);
            let made = walk.run(
                "sketch.polyline",
                json!({"sketch": "S", "closed": true,
                    "points": [["0 mm", "0 mm"], ["L", "0 mm"], ["L * cos(t)", "L * sin(t)"]]}),
            );
            assert_eq!(made["dof"], 0, "{made}");
            walk.set("r", r);
            walk.run(
                "sketch.fillet",
                json!({"sketch": "S", "corners": ["e1"], "radius": "r"}),
            );
            walk.extrude();
            walk.check(Want::Right(area(60.0, r)), "drawn");
            for name in ["t", "r"] {
                walk.run("variable.publish", json!({"name": name}));
            }
            walk
        };
        for far in [120.0, 150.0, 170.0, 175.0, 178.0] {
            let mut walk = drawn(&format!("side {len} rounded by {r}, opened to {far}"));
            walk.set_angle("t", far);
            walk.check(Want::Right(area(far, r)), &format!("t {far}"));
            walk.set_angle("t", 60.0);
            walk.check(Want::Right(area(60.0, r)), &format!("t back from {far}"));
        }
        // Back by the angle alone, and by the angle and the radius (halved)
        // together.
        for (far, both) in [
            (179.0, false),
            (179.5, false),
            (179.9, false),
            (179.99, false),
            (179.0, true),
            (179.9, true),
            (179.99, true),
        ] {
            let what = format!("side {len} rounded by {r}, flat at {far}, both {both}");
            let mut walk = drawn(&what);
            walk.set_angle("t", far);
            let there = walk.inspect();
            assert_eq!(there["status"], "ok", "{what}: {there}");
            assert_eq!(there["dof"], 0, "{what}: {there}");
            let flat = walk.stored();
            let then = if both { r / 2.0 } else { r };
            let back = |walk: &mut Walk| {
                if both {
                    walk.run(
                        "param.set",
                        json!({"values": {"t": "60 deg", "r": format!("{then} mm")}}),
                    );
                } else {
                    walk.set_angle("t", 60.0);
                }
            };
            back(&mut walk);
            if walk.inspect()["status"] == "ok" {
                walk.check(Want::Right(area(60.0, then)), "back in one step");
                continue;
            }
            println!("FOLD {what}: no one step back");
            let words = walk.inspect()["error"].to_string();
            assert!(words.contains("`L * sin(t)`, now "), "{what}: {words}");
            assert_eq!(walk.stored(), flat, "{what}: a failed sketch stored moved");
            // The angle first to 175 degrees (the radius as the failed
            // step left it: halved, where both changed).
            walk.set_angle("t", 175.0);
            walk.check(Want::Right(area(175.0, then)), "t 175 from the flat corner");
            back(&mut walk);
            walk.check(Want::Right(area(60.0, then)), "back by way of 175");
        }
    }
}

// ------------------------------------------------- history, files, several

#[test]
fn a_corner_that_failed_is_whole_again_after_undo_a_save_and_an_open() {
    let mut walk = Walk::new(1.0, false, "history");
    held_rectangle(&mut walk);
    walk.set("r", 3.0);
    walk.run(
        "sketch.fillet",
        json!({"sketch": "S", "corners": ["e1", "e2", "e3", "e4"], "radius": "r"}),
    );
    walk.extrude();
    let right = Want::Right(rounded(40.0, 20.0, 3.0, 4.0));
    walk.check(right, "drawn");
    // Undo and redo through a value that cannot be drawn.
    walk.set("r", 12.0);
    walk.check(Want::Fails(&["r"]), "r 12");
    walk.run("edit.undo", json!({}));
    walk.check(right, "undone");
    walk.run("edit.redo", json!({}));
    walk.check(Want::Fails(&["r"]), "redone");
    walk.run("edit.undo", json!({}));
    walk.check(right, "undone again");
    // Saved while it fails (the radius at 0, the review's file that stayed
    // failed), opened in a session of its own: it fails the same way, and
    // is whole when the radius is back.
    walk.set("r", 0.0);
    walk.check(Want::Fails(&["r"]), "r 0");
    walk.run("file.save", json!({"path": "stuck.3dcraft"}));
    let dir = walk.dir.clone();
    let mut opened = Walk {
        s: session_in(&dir),
        dir: dir.clone(),
        k: 1.0,
        depth: 2.0,
        redundant: walk.redundant.clone(),
        drawn: walk.drawn.clone(),
        what: "history, opened".into(),
    };
    opened.run("file.open", json!({"path": "stuck.3dcraft"}));
    opened.check(Want::Fails(&["r"]), "opened at r 0");
    opened.set("w", -40.0);
    opened.check(Want::Fails(&["r", "w"]), "w -40 too");
    opened.set("w", 40.0);
    opened.set("r", 3.0);
    opened.check(right, "r back in the opened file");
    // Saved whole and opened: it follows as the session that saved it.
    opened.run("file.save", json!({"path": "whole.3dcraft"}));
    let mut again = Walk {
        s: session_in(&dir),
        dir: dir.clone(),
        k: 1.0,
        depth: 2.0,
        redundant: Vec::new(),
        drawn: None,
        what: "history, opened whole".into(),
    };
    again.run("file.open", json!({"path": "whole.3dcraft"}));
    again.check(right, "opened whole");
    again.set("w", 50.0);
    again.check(Want::Right(rounded(50.0, 20.0, 3.0, 4.0)), "w 50");
    again.set("r", 10.0);
    again.check(Want::Fails(&["r"]), "r 10");
    again.set("r", 3.0);
    again.check(Want::Right(rounded(50.0, 20.0, 3.0, 4.0)), "r back");
}

#[test]
fn several_values_at_once_take_a_corner_there_and_back() {
    for k in SCALES {
        let mut walk = Walk::new(k, false, "several at once");
        held_rectangle(&mut walk);
        walk.set("d", 3.0);
        walk.set("e", 5.0);
        walk.run(
            "sketch.chamfer",
            json!({"sketch": "S", "corners": ["e2"], "distance": "d", "second": "e"}),
        );
        walk.run(
            "sketch.fillet",
            json!({"sketch": "S", "corners": ["e1", "e3"], "radius": "d"}),
        );
        walk.extrude();
        let area =
            |w: f64, h: f64, d: f64, e: f64| w * h - d * e / 2.0 - 2.0 * (1.0 - PI / 4.0) * d * d;
        let right = Want::Right(area(40.0, 20.0, 3.0, 5.0));
        walk.check(right, "drawn");
        for name in ["w", "h", "d", "e"] {
            walk.run("variable.publish", json!({"name": name}));
        }
        let mm = |v: f64| format!("{} mm", v * k);
        let all = |walk: &mut Walk, w: f64, h: f64, d: f64, e: f64| {
            walk.run(
                "param.set",
                json!({"values": {"w": mm(w), "h": mm(h), "d": mm(d), "e": mm(e)}}),
            );
        };
        all(&mut walk, 4.0, 2.0, 0.3, 0.5);
        walk.check(Want::Right(area(4.0, 2.0, 0.3, 0.5)), "a tenth");
        all(&mut walk, 400.0, 200.0, 30.0, 50.0);
        walk.check(
            Want::Right(area(400.0, 200.0, 30.0, 50.0)),
            "a hundred times",
        );
        all(&mut walk, 40.0, 20.0, 12.0, 5.0);
        walk.check(
            Want::Fails(&["w", "h", "d"]),
            "the arcs past half the height",
        );
        all(&mut walk, -40.0, 20.0, 3.0, 5.0);
        walk.check(Want::Fails(&["w", "h", "d"]), "inside out");
        all(&mut walk, 40.0, 20.0, 3.0, 5.0);
        walk.check(right, "back");
    }
}

// ----------------------------------------------------------------- mirror

#[test]
fn a_mirror_whose_line_or_shared_points_move_apart_fails_and_comes_back() {
    for k in SCALES {
        for tilted in [false, true] {
            // A half held by its coordinates, its two ends on a
            // construction line through the origin that a variable turns:
            // at 90 degrees the y axis.
            let mut walk = Walk::new(k, tilted, "a mirror about a line that turns");
            for (name, value) in [
                ("L", 40.0),
                ("b", 5.0),
                ("wide", 15.0),
                ("narrow", 10.0),
                ("tall", 20.0),
            ] {
                walk.set(name, value);
            }
            walk.set_angle("lean", 90.0);
            // e1, e2 and the line e3; the half's points e4 to e7 and its
            // lines e8 to e10.
            walk.run(
                "sketch.line",
                json!({"sketch": "S", "construction": true,
                    "from": ["-b * cos(lean)", "-b * sin(lean)"], "to": ["L * cos(lean)", "L * sin(lean)"]}),
            );
            walk.run(
                "sketch.polyline",
                json!({"sketch": "S",
                    "points": [["0 mm", "0 mm"], ["wide", "0 mm"], ["narrow", "tall"], ["0 mm", "tall"]]}),
            );
            let mirrored = walk.run(
                "sketch.mirror",
                json!({"sketch": "S", "entities": ["e8", "e9", "e10"], "about": "e3"}),
            );
            assert_eq!(mirrored["status"], "ok", "{mirrored}");
            assert_eq!(mirrored["shared"], json!(["e4", "e7"]), "{mirrored}");
            // The two ends are held on the line although their coordinates
            // hold them there already: listed, and kept.
            walk.redundant = mirrored["redundant"]
                .as_array()
                .cloned()
                .unwrap_or_default();
            assert_eq!(walk.redundant.len(), 2, "{mirrored}");
            walk.extrude();
            let right = Want::Right(500.0);
            walk.check(right, "drawn");
            // The line turned off the ends: no whole that closes.
            for bad in [85.0, 60.0, 0.0, 180.0, 89.9] {
                walk.set_angle("lean", bad);
                walk.check(Want::Fails(&["-b * cos(lean)"]), &format!("lean {bad}"));
                walk.set_angle("lean", 90.0);
                walk.check(right, &format!("lean back from {bad}"));
            }
            // Turned half round it is the same line.
            walk.set_angle("lean", 270.0);
            walk.check(right, "lean 270");
            walk.set_angle("lean", 90.0);
            walk.check(right, "lean 90 again");
            // The half's own sizes: the images follow.
            walk.set("wide", 30.0);
            walk.check(Want::Right(800.0), "wide 30");
            walk.set("tall", 5.0);
            walk.check(Want::Right(200.0), "tall 5");
            walk.set("tall", 20.0);
            walk.set("wide", 15.0);
            walk.check(right, "sizes back");
            // The mirror line taken to no length.
            walk.set("L", -5.0);
            walk.check(Want::Fails(&["L * sin(lean)"]), "the line of no length");
            walk.set("L", 40.0);
            walk.check(right, "the line back");

            // A half whose ends on the y axis are written with a variable,
            // mirrored about "y": moved off the axis, no whole.
            let mut walk = Walk::new(k, tilted, "a mirror whose shared points leave the axis");
            for (name, value) in [("a", 0.0), ("wide", 15.0), ("tall", 20.0)] {
                walk.set(name, value);
            }
            walk.run(
                "sketch.polyline",
                json!({"sketch": "S",
                    "points": [["a", "0 mm"], ["wide", "0 mm"], ["wide", "tall"], ["a", "tall"]]}),
            );
            let mirrored = walk.run(
                "sketch.mirror",
                json!({"sketch": "S", "entities": ["e5", "e6", "e7"], "about": "y"}),
            );
            assert_eq!(mirrored["status"], "ok", "{mirrored}");
            walk.redundant = mirrored["redundant"]
                .as_array()
                .cloned()
                .unwrap_or_default();
            assert_eq!(walk.redundant.len(), 2, "{mirrored}");
            walk.extrude();
            let right = Want::Right(600.0);
            walk.check(right, "drawn");
            for bad in [2.0, -2.0, 15.0, 30.0] {
                walk.set("a", bad);
                walk.check(Want::Fails(&["a"]), &format!("a {bad}"));
                walk.set("a", 0.0);
                walk.check(right, &format!("a back from {bad}"));
            }
            // The half on the other side of the axis is the same whole.
            walk.set("wide", -15.0);
            walk.check(right, "wide -15");
            walk.set("tall", -20.0);
            walk.check(right, "tall -20");
            walk.set("wide", 25.0);
            walk.set("tall", 20.0);
            walk.check(Want::Right(1000.0), "wide 25");
        }
    }
}

// ------------------------------------------------------ a drawing dragged

/// The width and height of the rectangle of `sketch.rect`, as solved: from
/// its first corner to its second.
fn solved_rectangle(inspected: &Value) -> (f64, f64) {
    let at = |id: &str| {
        let point = inspected["entities"]
            .as_array()
            .unwrap()
            .iter()
            .find(|e| e["id"] == id)
            .unwrap();
        (point["x"].as_f64().unwrap(), point["y"].as_f64().unwrap())
    };
    let (from, to) = (at("e1"), at("e2"));
    (to.0 - from.0, to.1 - from.1)
}

#[test]
fn a_free_rectangle_with_held_corners_dragged_is_right_or_refused() {
    for k in SCALES {
        for (command, size) in [("sketch.chamfer", "distance"), ("sketch.fillet", "radius")] {
            let mut walk = Walk::new(k, false, &format!("dragged, {command}"));
            walk.set("d", 3.0);
            walk.run(
                "sketch.rect",
                json!({"sketch": "S", "from": [0, 0], "to": [40.0 * k, 20.0 * k]}),
            );
            let mut params = json!({"sketch": "S", "corners": ["e1", "e2", "e3", "e4"]});
            params[size] = json!("d");
            let made = walk.run(command, params);
            assert_eq!(made["status"], "ok", "{made}");
            walk.extrude();
            let cut = if command == "sketch.chamfer" {
                4.0 * 4.5
            } else {
                (4.0 - PI) * 9.0
            };
            // The corner at (40, 20) dragged in, near, far, past the
            // opposite corner and back: after each the sketch is the
            // rectangle it solved to with its four corners, or it failed
            // or the drag was refused; never another body.
            for to in [
                (35.0, 18.0),
                (10.0, 8.0),
                (5.0, 5.0),
                (-10.0, -10.0),
                (-40.0, 20.0),
                (40.0, 20.0),
            ] {
                let step = format!("{}: e2 to {to:?}", walk.what);
                let answer = walk.s.execute(
                    "sketch.edit",
                    &json!({"sketch": "S", "entity": "e2", "at": [to.0 * k, to.1 * k]}),
                );
                let inspected = walk.inspect();
                let (built, body) = walk.body();
                if answer.is_err() || inspected["status"] != "ok" {
                    println!("FOLD {step}: refused or failed");
                    continue;
                }
                let (w, h) = solved_rectangle(&inspected);
                assert!(
                    w > 0.0 && h > 0.0,
                    "{step}: the rectangle inside out with the sketch ok: {inspected}"
                );
                let Some((volume, true)) = body.filter(|_| built) else {
                    panic!("{step}: the sketch ok and no valid body: {inspected}");
                };
                let expected = (w * h - cut * k * k) * walk.depth;
                assert!(
                    (volume - expected).abs() <= 1e-9 * expected,
                    "{step}: volume {volume}, the solved rectangle {w} by {h} gives {expected}"
                );
                println!("FOLD {step}: right, {w} by {h}");
            }
            let inspected = walk.inspect();
            assert_eq!(inspected["status"], "ok", "{}: {inspected}", walk.what);
        }
    }
}

// ----------------------------------------------------------- a half turn

/// A rectangle by two corners with a rounded or cut corner keeps the way
/// it was drawn: a size taken below 0 fails the sketch naming the
/// variable, and it is right again when the value comes back. One size
/// below 0 would turn the corner inside out; both would turn the
/// rectangle half round with the corner the right way round, a state the
/// corner's own ties allow, which the solve reached from some values and
/// not from others and did not always leave again (measured before the
/// rule: 57 of 355 stored states of single corners did not return to the
/// sizes drawn, every one of them half round). The level lines of the
/// rectangle now keep their way (`keep_ways`), so no state with a size
/// below 0 is ever stored.
#[test]
fn a_rectangle_with_a_corner_keeps_the_way_it_was_drawn() {
    for k in SCALES {
        for fillet in [false, true] {
            let mut walk = Walk::new(
                k,
                false,
                if fillet {
                    "half turn, fillet"
                } else {
                    "half turn, chamfer"
                },
            );
            held_rectangle(&mut walk);
            walk.set("d", 3.0);
            walk.set("e", 5.0);
            if fillet {
                walk.run(
                    "sketch.fillet",
                    json!({"sketch": "S", "corners": ["e3"], "radius": "d"}),
                );
            } else {
                walk.run(
                    "sketch.chamfer",
                    json!({"sketch": "S", "corners": ["e3"], "distance": "d", "second": "e"}),
                );
            }
            walk.extrude();
            let area = |w: f64, h: f64| -> Option<f64> {
                if fillet {
                    (w > 3.0 && h > 3.0).then_some(rounded(w, h, 3.0, 1.0))
                } else {
                    (w > 3.0 && h > 5.0).then_some(w * h - 7.5)
                }
            };
            walk.check(Want::Right(area(40.0, 20.0).unwrap()), "drawn");
            let (mut w, mut h) = (40.0, 20.0);
            for (name, value) in [
                ("w", -40.0),
                ("h", -20.0),
                ("w", -10.0),
                ("h", -6.0),
                ("h", 6.0),
                ("w", 10.0),
                ("w", 40.0),
                ("h", 20.0),
                ("h", -20.0),
                ("w", -40.0),
                ("w", 2.0),
                ("h", 2.0),
                ("w", 40.0),
                ("h", 20.0),
            ] {
                if name == "w" {
                    w = value;
                } else {
                    h = value;
                }
                walk.set(name, value);
                let step = format!("w {w} h {h}");
                match area(w, h) {
                    Some(area) => walk.check(Want::Right(area), &step),
                    None => walk.check(Want::Fails(&[]), &step),
                }
            }
        }
    }
}

// ------------------------------- sizes from a table (the review's round three)

/// A level rectangle whose sizes come from a row of a table, picked by an
/// index variable or by a Jig's choice, its corners written apart (one
/// end by the variable, the other by the table's cell): the corner's
/// guard must see its lines as level (a number that picks a row is not
/// moved when the rule looks at other values, and a coordinate with no
/// value at another setting is not refuted). Rows with both sizes above 0
/// and rows with a size below 0, every row from the drawn one and every
/// row from every row that was drawn, each then back to the drawn row in
/// one step: a row that can be drawn is its closed form, a row with a
/// size below 0 fails the sketch and is never stored, and the drawn row
/// comes back, always. (Without a guard the row of -400 by -200 was
/// stored half round and the step back failed.)
#[test]
fn a_rectangle_sized_by_a_table_row_or_a_choice_keeps_its_way_and_comes_back() {
    const ROWS: [(f64, f64); 7] = [
        (40.0, 20.0),
        (400.0, 200.0),
        (-400.0, -200.0),
        (-40.0, -20.0),
        (10.0, 12.0),
        (-40.0, 20.0),
        (40.0, -20.0),
    ];
    for (table, pick, keys) in [
        ("dims", "i", None),
        ("sizes", "size", Some(["S", "T", "U", "V", "W", "X", "Y"])),
    ] {
        for form in ["rounded", "cut"] {
            let what = format!("{form}, sized by {table}[{pick}]");
            let drawn = || -> Session {
                let mut s = common::session();
                run(&mut s, "file.new", json!({"units": "mm"}));
                let rows: Vec<Value> = ROWS
                    .iter()
                    .enumerate()
                    .map(|(n, (w, h))| match keys {
                        Some(keys) => json!([keys[n], w, h]),
                        None => json!([n + 1, w, h]),
                    })
                    .collect();
                run(
                    &mut s,
                    "table.set",
                    json!({"name": table, "columns": [
                        "key", {"name": "w", "unit": "mm"}, {"name": "h", "unit": "mm"}],
                        "rows": rows}),
                );
                for (name, expr) in [
                    (pick, "1".to_string()),
                    ("w", format!("{table}[{pick}].w")),
                    ("h", format!("{table}[{pick}].h")),
                ] {
                    run(&mut s, "variable.set", json!({"name": name, "expr": expr}));
                }
                run(&mut s, "sketch.create", json!({"name": "S"}));
                let made = run(
                    &mut s,
                    "sketch.polyline",
                    json!({"sketch": "S", "closed": true, "points": [
                        ["0 mm", "0 mm"],
                        ["w", format!("{table}[{pick}].h - h")],
                        [format!("{table}[{pick}].w"), "h"],
                        ["0 mm", "h"]]}),
                );
                assert_eq!(made["dof"], 0, "{what}: {made}");
                let cornered = if form == "rounded" {
                    run(
                        &mut s,
                        "sketch.fillet",
                        json!({"sketch": "S", "corners": ["e2"], "radius": "3 mm"}),
                    )
                } else {
                    run(
                        &mut s,
                        "sketch.chamfer",
                        json!({"sketch": "S", "corners": ["e2"], "distance": "3 mm", "second": "5 mm"}),
                    )
                };
                assert_eq!(cornered["status"], "ok", "{what}: {cornered}");
                // The guard is there.
                assert!(
                    cornered["kept"]
                        .as_object()
                        .is_some_and(|kept| !kept.is_empty()),
                    "{what}: no guard: {cornered}"
                );
                run(
                    &mut s,
                    "feature.extrude",
                    json!({"sketch": "S", "distance": 1, "name": "Body"}),
                );
                s
            };
            let area = |row: usize| -> Option<f64> {
                let (w, h) = ROWS[row - 1];
                if form == "rounded" {
                    (w > 3.0 && h > 3.0).then_some(rounded(w, h, 3.0, 1.0))
                } else {
                    (w > 3.0 && h > 5.0).then_some(w * h - 7.5)
                }
            };
            // The sketch at a row: its closed form (true), or failed with
            // words and no body where a size is below 0 (false).
            let at = |s: &mut Session, row: usize, step: &str| -> bool {
                run(
                    s,
                    "variable.set",
                    json!({"name": pick, "expr": row.to_string()}),
                );
                let inspected = run(s, "sketch.inspect", json!({"sketch": "S"}));
                let document = run(s, "document.inspect", json!({}));
                let volume = document["bodies"]
                    .as_array()
                    .and_then(|b| b.iter().find(|b| b["name"] == "Body"))
                    .filter(|b| b["valid"] == true)
                    .and_then(|b| b["volume"].as_f64());
                let built = document["features"]
                    .as_array()
                    .and_then(|f| f.iter().find(|f| f["name"] == "Body"))
                    .is_some_and(|f| f["status"] == "ok");
                match area(row) {
                    Some(area) => {
                        assert_eq!(inspected["status"], "ok", "{what}, {step}: {inspected}");
                        assert_eq!(inspected["dof"], 0, "{what}, {step}: {inspected}");
                        assert!(
                            built && volume.is_some_and(|v| (v - area).abs() <= 1e-9 * area),
                            "{what}, {step}: a body of {volume:?} where the closed form is {area}"
                        );
                        true
                    }
                    None => {
                        assert_eq!(
                            inspected["status"], "failed",
                            "{what}, {step}: the sketch ok at a size below 0: {inspected}"
                        );
                        assert!(
                            !inspected["error"].as_str().unwrap_or_default().is_empty() && !built,
                            "{what}, {step}: failed without words, or with a body: {inspected}"
                        );
                        false
                    }
                }
            };
            for first in 1..=ROWS.len() {
                let mut s = drawn();
                at(&mut s, first, &format!("row {first}"));
                assert!(at(&mut s, 1, &format!("back from row {first}")));
                for second in 1..=ROWS.len() {
                    let mut s = drawn();
                    at(&mut s, first, &format!("row {first}"));
                    at(&mut s, second, &format!("row {first} then {second}"));
                    assert!(at(
                        &mut s,
                        1,
                        &format!("back from row {first} then {second}")
                    ));
                }
            }
        }
    }
}

// ------------------------------------------- back in one step (2026-10-17)

/// A corner shape on a rectangle `w` by `h`, with its area for sizes above
/// 0 at which it can be drawn.
struct Cornered {
    name: &'static str,
    /// Drawn by `sketch.rect` from (0, 0) to (`w`, `h`), whose sides are
    /// level and upright and keep their way; or tilted 30 degrees and
    /// written by the coordinates of its corners, no line of it level:
    /// that one turns half round when both sizes go below 0, with the
    /// corner the right way round.
    tilted: bool,
    /// Or a level rectangle drawn as a polyline through these points
    /// (its corners at (0, 0), (w, 0), (w, h), (0, h), each coordinate an
    /// expression), where a level or upright line is level only by the
    /// values of its two ends: the same value written apart (`"w"` and
    /// `"w + 0 mm"`; the review's round two), which the corner's guard
    /// must see as it sees a side of `sketch.rect`.
    spelled: Option<fn() -> Value>,
    command: &'static str,
    params: fn() -> Value,
    area: fn(f64, f64) -> Option<f64>,
}

/// A way of writing the level rectangle's corners: its name and the points.
type Spelling = (&'static str, fn() -> Value);

/// The level rectangle's corners written apart, four ways: the reviewer's
/// (a bare 0 beside `0 mm`, `w + 0 mm` beside `w`), a product by 1,
/// brackets, and a cell of a table (0) added.
fn spellings() -> [Spelling; 4] {
    [
        ("w + 0 mm", || {
            json!([["0 mm", "0 mm"], ["w", "0"], ["w + 0 mm", "h"], ["0", "h"]])
        }),
        ("w * 1", || {
            json!([
                ["0 mm", "0 mm"],
                ["w * 1", "0 mm"],
                ["w", "h * 1"],
                ["0 mm", "h"]
            ])
        }),
        ("(w)", || {
            json!([
                ["0 mm", "0 mm"],
                ["(w)", "0 mm"],
                ["w", "(h)"],
                ["0 mm", "h"]
            ])
        }),
        ("a table cell", || {
            json!([
                ["0 mm", "0 mm"],
                ["w", "nought[1].z"],
                ["w + nought[1].z", "h"],
                ["nought[1].z", "h"]
            ])
        }),
    ]
}

fn cornered() -> Vec<Cornered> {
    let mut all = level_cornered();
    // The single corners again on the tilted rectangle, at its second
    // point: e2, between the lines e5 and e6.
    for shape in level_cornered() {
        fn rounded_at_e2() -> Value {
            json!({"corners": ["e2"], "radius": "d"})
        }
        fn cut_by_two_at_e2() -> Value {
            json!({"corners": ["e2"], "distance": "d", "second": "e"})
        }
        fn cut_by_angle_at_e2() -> Value {
            json!({"corners": ["e2"], "distance": "d", "angle": "45 deg"})
        }
        let (name, params): (&str, fn() -> Value) = match shape.name {
            "one corner rounded" => ("one corner rounded, tilted", rounded_at_e2 as fn() -> Value),
            "one corner cut by two distances" => (
                "one corner cut by two distances, tilted",
                cut_by_two_at_e2 as fn() -> Value,
            ),
            "one corner cut by a distance and an angle" => (
                "one corner cut by a distance and an angle, tilted",
                cut_by_angle_at_e2 as fn() -> Value,
            ),
            _ => continue,
        };
        all.push(Cornered {
            name,
            tilted: true,
            params,
            ..shape
        });
    }
    // And on the level rectangle written apart, at its second point.
    for (spelling, points) in spellings() {
        for shape in level_cornered() {
            fn rounded_at_e2() -> Value {
                json!({"corners": ["e2"], "radius": "d"})
            }
            fn cut_by_two_at_e2() -> Value {
                json!({"corners": ["e2"], "distance": "d", "second": "e"})
            }
            let params: fn() -> Value = match shape.name {
                "one corner rounded" => rounded_at_e2,
                "one corner cut by two distances" => cut_by_two_at_e2,
                _ => continue,
            };
            let name: &'static str = match (spelling, shape.name) {
                ("w + 0 mm", "one corner rounded") => "one corner rounded, spelled w + 0 mm",
                ("w + 0 mm", _) => "one corner cut by two distances, spelled w + 0 mm",
                ("w * 1", "one corner rounded") => "one corner rounded, spelled w * 1",
                ("w * 1", _) => "one corner cut by two distances, spelled w * 1",
                ("(w)", "one corner rounded") => "one corner rounded, spelled (w)",
                ("(w)", _) => "one corner cut by two distances, spelled (w)",
                (_, "one corner rounded") => "one corner rounded, spelled by a table cell",
                _ => "one corner cut by two distances, spelled by a table cell",
            };
            all.push(Cornered {
                name,
                spelled: Some(points),
                params,
                ..shape
            });
        }
    }
    all
}

fn level_cornered() -> Vec<Cornered> {
    vec![
        Cornered {
            name: "one corner rounded",
            tilted: false,
            spelled: None,
            command: "sketch.fillet",
            params: || json!({"corners": ["e3"], "radius": "d"}),
            area: |w, h| (w > 3.0 && h > 3.0).then_some(rounded(w, h, 3.0, 1.0)),
        },
        Cornered {
            name: "four corners rounded",
            tilted: false,
            spelled: None,
            command: "sketch.fillet",
            params: || json!({"corners": ["e1", "e2", "e3", "e4"], "radius": "d"}),
            area: |w, h| (w > 6.0 && h > 6.0).then_some(rounded(w, h, 3.0, 4.0)),
        },
        Cornered {
            name: "one corner cut by two distances",
            tilted: false,
            spelled: None,
            command: "sketch.chamfer",
            params: || json!({"corners": ["e3"], "distance": "d", "second": "e"}),
            area: |w, h| (w > 3.0 && h > 5.0).then_some(w * h - 7.5),
        },
        Cornered {
            name: "one corner cut by a distance and an angle",
            tilted: false,
            spelled: None,
            command: "sketch.chamfer",
            params: || json!({"corners": ["e3"], "distance": "d", "angle": "45 deg"}),
            area: |w, h| (w > 3.0 && h > 3.0).then_some(w * h - 4.5),
        },
        Cornered {
            name: "four corners cut",
            tilted: false,
            spelled: None,
            command: "sketch.chamfer",
            params: || json!({"corners": ["e1", "e2", "e3", "e4"], "distance": "d"}),
            area: |w, h| (w > 6.0 && h > 6.0).then_some(w * h - 18.0),
        },
    ]
}

/// How many states of the grid that can be drawn fail the sketch today,
/// by shape: far jumps from the state the sketch is stored at. None on
/// the level rectangles, written alike or apart, and none for a cut
/// corner on the tilted one.
fn far_jumps_refused(name: &str) -> u32 {
    match name {
        // Of 35 states in one step and 35 more from each one stored
        // (Check 48367909959).
        "one corner rounded, tilted" => 47,
        _ => 0,
    }
}

/// The shape drawn at 40 by 20 and extruded 1 deep, its sizes published
/// so that both change in one step.
fn drawn_cornered(shape: &Cornered) -> Session {
    let mut s = common::session();
    run(&mut s, "file.new", json!({"units": "mm"}));
    for (name, value) in [("w", 40.0), ("h", 20.0), ("d", 3.0), ("e", 5.0)] {
        run(
            &mut s,
            "variable.set",
            json!({"name": name, "expr": format!("{value} mm")}),
        );
    }
    run(
        &mut s,
        "table.set",
        json!({"name": "nought", "columns": ["row", {"name": "z", "unit": "mm"}], "rows": [[1, 0]]}),
    );
    run(&mut s, "sketch.create", json!({"name": "S"}));
    if let Some(points) = shape.spelled {
        let made = run(
            &mut s,
            "sketch.polyline",
            json!({"sketch": "S", "closed": true, "points": points()}),
        );
        assert_eq!(made["dof"], 0, "{}: {made}", shape.name);
    } else if shape.tilted {
        run(
            &mut s,
            "sketch.polyline",
            json!({"sketch": "S", "closed": true, "points": [
                ["0 mm", "0 mm"],
                ["w * cos(30 deg)", "w * sin(30 deg)"],
                ["w * cos(30 deg) - h * sin(30 deg)", "w * sin(30 deg) + h * cos(30 deg)"],
                ["-h * sin(30 deg)", "h * cos(30 deg)"]]}),
        );
    } else {
        run(
            &mut s,
            "sketch.rect",
            json!({"sketch": "S", "from": ["0 mm", "0 mm"], "to": ["w", "h"]}),
        );
    }
    let mut params = (shape.params)();
    params["sketch"] = json!("S");
    run(&mut s, shape.command, params);
    run(
        &mut s,
        "feature.extrude",
        json!({"sketch": "S", "distance": 1, "name": "Body"}),
    );
    for name in ["w", "h"] {
        run(&mut s, "variable.publish", json!({"name": name}));
    }
    s
}

fn both_sizes(s: &mut Session, w: f64, h: f64) {
    run(
        s,
        "param.set",
        json!({"values": {"w": format!("{w} mm"), "h": format!("{h} mm")}}),
    );
}

/// The sketch at sizes `w` by `h`: true when it is the shape's closed form
/// there with nothing left to move, false when it failed with words and no
/// body; a panic for anything else: a body that is not the closed form, a
/// sketch ok where nothing can be drawn, and a failed sketch where the
/// tilted rectangle can be drawn the right way up (it has no level line
/// to keep its way: its corner follows it half round, from most places,
/// and back, always).
#[track_caller]
fn right_or_failed(s: &mut Session, shape: &Cornered, w: f64, h: f64, what: &str) -> bool {
    let inspected = run(s, "sketch.inspect", json!({"sketch": "S"}));
    let document = run(s, "document.inspect", json!({}));
    let built = document["features"]
        .as_array()
        .and_then(|f| f.iter().find(|f| f["name"] == "Body"))
        .is_some_and(|f| f["status"] == "ok");
    // A rectangle by two corners keeps the way it was drawn: with a size
    // below 0 nothing is drawn, and so nothing is ever stored there. The
    // tilted one is drawn the right way up and half round (both sizes
    // below 0), never inside out (one).
    let area = if shape.tilted && w < 0.0 && h < 0.0 {
        (shape.area)(-w, -h)
    } else {
        (shape.area)(w, h)
    };
    if inspected["status"] == "failed" {
        assert!(
            !inspected["error"].as_str().unwrap_or_default().is_empty() && !built,
            "{what}: failed without words, or with a body: {inspected}"
        );
        // On the tilted rectangle a state that can be drawn may fail
        // all the same when it is far from the one the sketch is stored
        // at (from half round to another size, (-400, -200) then (4, 6):
        // the far drag owed in the design note): it fails with words,
        // nothing is stored, and from wherever the sketch was drawn the
        // sizes it was drawn with return it (the caller, which counts
        // these refusals against a bound).
        return false;
    }
    let Some(area) = area else {
        panic!("{what}: the sketch ok where nothing can be drawn: {inspected}");
    };
    let volume = document["bodies"]
        .as_array()
        .and_then(|b| b.iter().find(|b| b["name"] == "Body"))
        .filter(|b| built && b["valid"] == true)
        .and_then(|b| b["volume"].as_f64());
    assert_eq!(inspected["dof"], 0, "{what}: {inspected}");
    assert!(
        volume.is_some_and(|v| (v - area).abs() <= 1e-9 * area),
        "{what}: a body of {volume:?} where the closed form is {area}: {inspected}"
    );
    true
}

/// Returning the variables returns the sketch (the decision of
/// 2026-10-17), from every state these walks store: both sizes of the
/// rectangle taken in one step to every pair of a grid (both signs, a
/// tenth to ten times), from there to every pair again, and from each
/// state where the sketch solved (so that it is what the next solve
/// starts from) back in one step to the sizes the shape was drawn with:
/// the shape as drawn, always. Every state on the way is the closed form
/// or a failed sketch, never another body; on the rectangle by two corners
/// no state with a size below 0 solves; on the tilted rectangle written
/// by its coordinates a state solves, half round too, or fails
/// (`right_or_failed`).
#[test]
fn the_drawn_sizes_in_one_step_return_the_corner_from_every_state_stored() {
    const WIDTHS: [f64; 7] = [-400.0, -40.0, -10.0, 4.0, 10.0, 40.0, 400.0];
    const HEIGHTS: [f64; 5] = [-200.0, -20.0, 6.0, 20.0, 200.0];
    let found: Vec<(&str, u32, u32)> = std::thread::scope(|scope| {
        let threads: Vec<_> = cornered()
            .into_iter()
            .map(|shape| {
                scope.spawn(move || {
                    let mut stored = 0_u32;
                    // States that can be drawn and failed the sketch.
                    let mut refused = 0_u32;
                    let can_be_drawn = |w: f64, h: f64| {
                        if shape.tilted && w < 0.0 && h < 0.0 {
                            (shape.area)(-w, -h).is_some()
                        } else {
                            (shape.area)(w, h).is_some()
                        }
                    };
                    // The return from a stored state.
                    let mut back = |s: &mut Session, what: &str| {
                        let what = format!("{}: back from {what}", shape.name);
                        both_sizes(s, 40.0, 20.0);
                        assert!(
                            right_or_failed(s, &shape, 40.0, 20.0, &what),
                            "{what}: the drawn sizes did not return the shape"
                        );
                        stored += 1;
                    };
                    let mut first = Vec::new();
                    for w in WIDTHS {
                        for h in HEIGHTS {
                            let mut s = drawn_cornered(&shape);
                            both_sizes(&mut s, w, h);
                            let what = format!("({w}, {h})");
                            if right_or_failed(&mut s, &shape, w, h, &what) {
                                first.push((w, h));
                                back(&mut s, &what);
                            } else if can_be_drawn(w, h) {
                                refused += 1;
                            }
                        }
                    }
                    for (aw, ah) in first {
                        for w in WIDTHS {
                            for h in HEIGHTS {
                                let mut s = drawn_cornered(&shape);
                                both_sizes(&mut s, aw, ah);
                                both_sizes(&mut s, w, h);
                                let what = format!("({aw}, {ah}) then ({w}, {h})");
                                if right_or_failed(&mut s, &shape, w, h, &what) {
                                    back(&mut s, &what);
                                } else if can_be_drawn(w, h) {
                                    refused += 1;
                                }
                            }
                        }
                    }
                    (shape.name, stored, refused)
                })
            })
            .collect();
        threads.into_iter().map(|t| t.join().unwrap()).collect()
    });
    for (name, stored, refused) in found {
        println!(
            "FOLD {name}: {stored} states stored, every one returned; {refused} states that can be drawn refused"
        );
        // A state that can be drawn and fails the sketch all the same is
        // a far jump from the stored state (the class owed in the design
        // note): counted, so that a change that refuses more is seen.
        // What was measured when the bound was set is the bound.
        assert!(
            refused <= far_jumps_refused(name),
            "{name}: {refused} states that can be drawn were refused, where {} were",
            far_jumps_refused(name)
        );
    }
}
