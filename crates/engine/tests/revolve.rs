//! `feature.revolve`: volumes and centroids against Pappus and the closed
//! forms of the solids of revolution, through the command layer.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_math::Portable;
mod common;

use common::checked::{feature_brief as feature, run};
use craft3d_engine::{Session, Workspace};
use serde_json::{Value, json};
use std::f64::consts::PI;

/// A document with sketch `Profile` (F1) on the xy plane holding a closed
/// polygon through `points`: points e1..en, sides e(n+1)..e(2n).
fn polygon(points: &[[f64; 2]]) -> Session {
    let mut s = Session::new(Workspace::none());
    run(&mut s, "file.new", json!({}));
    run(&mut s, "sketch.create", json!({"name": "Profile"}));
    run(
        &mut s,
        "sketch.polyline",
        json!({"sketch": "Profile", "closed": true, "points": points}),
    );
    s
}

/// The rectangle 10 <= x <= 20, 0 <= y <= 5: area 50, centroid (15, 2.5).
fn rectangle() -> Session {
    polygon(&[[10.0, 0.0], [20.0, 0.0], [20.0, 5.0], [10.0, 5.0]])
}

fn revolve(session: &mut Session, params: Value) -> Value {
    let mut params = params;
    params["sketch"] = "Profile".into();
    params["name"] = "Turned".into();
    run(session, "feature.revolve", params)
}

fn body(session: &mut Session) -> Value {
    let document = run(session, "document.inspect", json!({}));
    document["bodies"]
        .as_array()
        .unwrap()
        .iter()
        .find(|b| b["name"] == "Turned")
        .unwrap_or_else(|| panic!("no body: {}", document["features"]))
        .clone()
}

fn assert_turned(session: &mut Session, volume: f64, centroid: [f64; 3]) {
    let found = body(session);
    let actual = found["volume"].as_f64().unwrap();
    assert!(
        (actual - volume).abs() <= 1e-9 * volume,
        "volume {actual}, expected {volume}"
    );
    for axis in 0..3 {
        let c = found["centroid"][axis].as_f64().unwrap();
        assert!(
            (c - centroid[axis]).abs() <= 1e-8 * (1.0 + volume.pcbrt()),
            "centroid {}, expected {centroid:?}",
            found["centroid"]
        );
    }
    let check = run(session, "document.check", json!({"deep": true}));
    assert_eq!(check["ok"], true, "{check}");
}

fn assert_failed(session: &mut Session, words: &[&str]) {
    let state = feature(session, "Turned");
    assert_eq!(state["status"], "failed", "{state}");
    let reason = state["error"].as_str().unwrap();
    for word in words {
        assert!(reason.contains(word), "`{word}` is not in: {reason}");
    }
}

/// The distance from the axis to the centroid of a ring sector between
/// radii `inner` and `outer` that spans `angle`.
fn sector_centroid(inner: f64, outer: f64, angle: f64) -> f64 {
    let radial = 2.0 / 3.0 * (outer.ppowi(3) - inner.ppowi(3)) / (outer.ppowi(2) - inner.ppowi(2));
    radial * (angle / 2.0).psin() / (angle / 2.0)
}

#[test]
fn a_full_turn_of_a_rectangle_is_a_ring() {
    let mut s = rectangle();
    let made = revolve(&mut s, json!({"axis": "y"}));
    assert_eq!(made["status"], "ok", "{made}");
    // Pappus: area 50 times the path 2 pi 15 of its centroid.
    assert_turned(&mut s, 1500.0 * PI, [0.0, 2.5, 0.0]);
    // About x the rectangle touches the axis along its bottom: a disc
    // with a bore, pi (5^2) 10 ... the rectangle is 0 <= y <= 5, so the
    // solid is a full cylinder of radius 5 and length 10.
    run(&mut s, "feature.delete", json!({"feature": "Turned"}));
    revolve(&mut s, json!({"axis": "x"}));
    assert_turned(&mut s, 250.0 * PI, [15.0, 0.0, 0.0]);
    // A full turn has no caps: four faces, one per side that is off the
    // axis, each named after its side.
    let names = body(&mut s)["faceNames"].clone();
    let mut names: Vec<&str> = names
        .as_array()
        .unwrap()
        .iter()
        .map(|n| n.as_str().unwrap())
        .collect();
    names.sort_unstable();
    assert_eq!(names, ["F3:side(e6)", "F3:side(e7)", "F3:side(e8)"]);
}

#[test]
fn a_part_turn_goes_counter_clockwise_about_the_axis() {
    let mut s = rectangle();
    revolve(&mut s, json!({"axis": "y", "angle": "90 deg"}));
    // Seen from the tip of +Y, counter-clockwise takes +X towards -Z: the
    // quarter ring lies in x > 0, z < 0, its centroid on the bisector.
    let r = sector_centroid(10.0, 20.0, PI / 2.0);
    let d = r * (PI / 4.0).pcos();
    assert_turned(&mut s, 375.0 * PI, [d, 2.5, -d]);
    // The other way.
    run(
        &mut s,
        "feature.edit",
        json!({"feature": "Turned", "angle": "-90 deg"}),
    );
    assert_turned(&mut s, 375.0 * PI, [d, 2.5, d]);
    // Half to each side of the sketch plane.
    run(
        &mut s,
        "feature.edit",
        json!({"feature": "Turned", "angle": "90 deg", "symmetric": true}),
    );
    assert_turned(&mut s, 375.0 * PI, [r, 2.5, 0.0]);
    // Three quarters, from a variable.
    run(
        &mut s,
        "variable.set",
        json!({"name": "sweep", "expr": "270 deg"}),
    );
    run(
        &mut s,
        "feature.edit",
        json!({"feature": "Turned", "angle": "sweep", "symmetric": false}),
    );
    let r = sector_centroid(10.0, 20.0, 1.5 * PI);
    let bisector = 0.75 * PI;
    assert_turned(
        &mut s,
        1125.0 * PI,
        [r * bisector.pcos(), 2.5, -r * bisector.psin()],
    );
    // A part turn has two caps, named like those of an extrusion: the
    // start cap lies in the sketch plane.
    let names = body(&mut s)["faceNames"].clone();
    let names: Vec<&str> = names
        .as_array()
        .unwrap()
        .iter()
        .map(|n| n.as_str().unwrap())
        .collect();
    assert_eq!(names.len(), 6, "{names:?}");
    for name in [
        "F2:startCap(e5,e6,e7,e8)",
        "F2:endCap(e5,e6,e7,e8)",
        "F2:side(e5)",
        "F2:side(e8)",
    ] {
        assert!(names.contains(&name), "{name} is not in {names:?}");
    }
}

#[test]
fn a_line_of_the_sketch_is_an_axis_with_a_direction() {
    let mut s = rectangle();
    // A construction line along the sketch's y axis, upwards, at x = 4:
    // the ring is now between radii 6 and 16.
    run(
        &mut s,
        "sketch.line",
        json!({"sketch": "Profile", "from": [4, -3], "to": [4, 9], "construction": true}),
    );
    revolve(&mut s, json!({"axis": "e11", "angle": "90 deg"}));
    let r = sector_centroid(6.0, 16.0, PI / 2.0);
    let d = r * (PI / 4.0).pcos();
    assert_turned(&mut s, 50.0 * 2.0 * PI * 11.0 / 4.0, [4.0 + d, 2.5, -d]);
    // The same line drawn downwards turns the other way.
    run(&mut s, "feature.delete", json!({"feature": "Turned"}));
    run(
        &mut s,
        "sketch.delete",
        json!({"sketch": "Profile", "entity": "e11"}),
    );
    run(
        &mut s,
        "sketch.line",
        json!({"sketch": "Profile", "from": [4, 9], "to": [4, -3], "construction": true}),
    );
    revolve(&mut s, json!({"axis": "e14", "angle": "90 deg"}));
    assert_turned(&mut s, 50.0 * 2.0 * PI * 11.0 / 4.0, [4.0 + d, 2.5, d]);
    // The axis moves with the sketch: at x = 0 the ring is between 10 and
    // 20 again.
    run(
        &mut s,
        "sketch.edit",
        json!({"sketch": "Profile", "entity": "e12", "at": [0, 9]}),
    );
    run(
        &mut s,
        "sketch.edit",
        json!({"sketch": "Profile", "entity": "e13", "at": [0, -3]}),
    );
    let r = sector_centroid(10.0, 20.0, PI / 2.0);
    let d = r * (PI / 4.0).pcos();
    assert_turned(&mut s, 375.0 * PI, [d, 2.5, d]);
}

#[test]
fn the_classic_solids_have_their_closed_forms() {
    // A right triangle with a leg on the y axis: a cone of radius 6 and
    // height 9, its centroid a quarter of the height above the base.
    let mut s = polygon(&[[0.0, 0.0], [6.0, 0.0], [0.0, 9.0]]);
    revolve(&mut s, json!({"axis": "y"}));
    assert_turned(&mut s, PI * 36.0 * 9.0 / 3.0, [0.0, 2.25, 0.0]);

    // Half a disc with its diameter on the y axis: a sphere of radius 5.
    let mut s = Session::new(Workspace::none());
    run(&mut s, "file.new", json!({}));
    run(&mut s, "sketch.create", json!({"name": "Profile"}));
    run(
        &mut s,
        "sketch.arc",
        json!({"sketch": "Profile", "center": [0, 2], "start": [0, -3], "end": [0, 7]}),
    );
    run(
        &mut s,
        "sketch.line",
        json!({"sketch": "Profile", "from": "e3", "to": "e2"}),
    );
    revolve(&mut s, json!({"axis": "y"}));
    assert_turned(&mut s, 4.0 / 3.0 * PI * 125.0, [0.0, 2.0, 0.0]);

    // A circle off the axis: a torus, 2 pi^2 R r^2.
    let mut s = Session::new(Workspace::none());
    run(&mut s, "file.new", json!({}));
    run(
        &mut s,
        "sketch.create",
        json!({"name": "Profile", "plane": "yz"}),
    );
    run(
        &mut s,
        "sketch.circle",
        json!({"sketch": "Profile", "center": [12, 1], "radius": 3}),
    );
    // On yz the sketch's x is world Y and its y is world Z: about the
    // sketch's y axis the ring lies round world Z, at height 1.
    revolve(&mut s, json!({"axis": "y"}));
    assert_turned(&mut s, 2.0 * PI * PI * 12.0 * 9.0, [0.0, 0.0, 1.0]);

    // A profile with a hole, half a turn: Pappus with the net area.
    let mut s = rectangle();
    run(
        &mut s,
        "sketch.circle",
        json!({"sketch": "Profile", "center": [15, 2.5], "radius": 1}),
    );
    revolve(&mut s, json!({"axis": "y", "angle": "180 deg"}));
    let volume = (50.0 - PI) * PI * 15.0;
    let found = body(&mut s);
    let actual = found["volume"].as_f64().unwrap();
    assert!(
        (actual - volume).abs() <= 1e-9 * volume,
        "{actual} vs {volume}"
    );
    let check = run(&mut s, "document.check", json!({}));
    assert_eq!(check["ok"], true, "{check}");
}

#[test]
fn what_cannot_be_revolved_fails_with_the_reason() {
    let mut s = rectangle();
    revolve(&mut s, json!({"axis": "y"}));
    for (params, words) in [
        (json!({"angle": 0}), vec!["angle", "other than zero"]),
        (
            json!({"angle": "400 deg"}),
            vec!["angle", "at most a full turn"],
        ),
        (json!({"angle": "5 mm"}), vec!["angle", "angle is needed"]),
        (json!({"angle": "nope"}), vec!["angle", "nope"]),
    ] {
        let mut params = params;
        params["feature"] = "Turned".into();
        run(&mut s, "feature.edit", params);
        assert_failed(&mut s, &words);
        run(&mut s, "edit.undo", json!({}));
        assert_eq!(feature(&mut s, "Turned")["status"], "ok");
    }
    // Slightly over a full turn by rounding is a full turn.
    run(
        &mut s,
        "feature.edit",
        json!({"feature": "Turned", "angle": "360.0000000001 deg"}),
    );
    assert_turned(&mut s, 1500.0 * PI, [0.0, 2.5, 0.0]);
    run(&mut s, "feature.delete", json!({"feature": "Turned"}));

    // An axis that is not there, is not a line, or has no direction.
    for (axis, words) in [
        ("e99", vec!["axis", "no entity e99"]),
        ("e1", vec!["axis", "e1", "not a line"]),
    ] {
        revolve(&mut s, json!({"axis": axis}));
        assert_failed(&mut s, &words);
        run(&mut s, "feature.delete", json!({"feature": "Turned"}));
    }
    // The profile on both sides of the axis.
    run(
        &mut s,
        "sketch.line",
        json!({"sketch": "Profile", "from": [15, -3], "to": [15, 9], "construction": true}),
    );
    revolve(&mut s, json!({"axis": "e11"}));
    assert_failed(&mut s, &["axis", "Profile", "both sides", "e5"]);
    // An arc clear of the axis by more than its radius sweeps a torus;
    // about the line through the profile, it is on both sides.
    run(&mut s, "feature.delete", json!({"feature": "Turned"}));
    run(
        &mut s,
        "sketch.delete",
        json!({"sketch": "Profile", "entity": "e6"}),
    );
    run(
        &mut s,
        "sketch.arc",
        json!({"sketch": "Profile", "center": [16, 2.5], "start": "e2", "end": "e3"}),
    );
    revolve(&mut s, json!({"axis": "y"}));
    let state = feature(&mut s, "Turned");
    assert_eq!(
        state["status"], "ok",
        "an arc clear of the axis is a torus: {state}"
    );
    run(&mut s, "feature.delete", json!({"feature": "Turned"}));
    revolve(&mut s, json!({"axis": "e11"}));
    assert_failed(&mut s, &["Profile", "both sides"]);
    run(&mut s, "feature.delete", json!({"feature": "Turned"}));

    // Malformed requests are refused.
    for (params, words) in [
        (
            json!({"sketch": "Profile"}),
            vec!["missing parameter `axis`"],
        ),
        (
            json!({"sketch": "Profile", "axis": "z"}),
            vec!["`axis` must be"],
        ),
        (
            json!({"sketch": "Profile", "axis": [0, 1]}),
            vec!["`axis` must be"],
        ),
        (
            json!({"sketch": "Profile", "axis": -1}),
            vec!["`axis` must be"],
        ),
        (json!({"axis": "x"}), vec!["missing parameter `sketch`"]),
        (
            json!({"sketch": "Nope", "axis": "x"}),
            vec!["no feature named `Nope`"],
        ),
        (
            json!({"sketch": "Profile", "axis": "x", "angle": [1]}),
            vec!["angle"],
        ),
        (
            json!({"sketch": "Profile", "axis": "x", "taper": 1}),
            vec!["unknown parameter `taper`"],
        ),
    ] {
        let e = s
            .execute("feature.revolve", &params)
            .unwrap_err()
            .to_string();
        for word in &words {
            assert!(e.contains(word), "{params}: `{word}` is not in: {e}");
        }
    }
}

#[test]
fn a_sketch_lies_on_the_cap_of_a_part_turn() {
    let mut s = rectangle();
    revolve(&mut s, json!({"axis": "y", "angle": "90 deg"}));
    // The end cap is the profile turned a quarter round: it lies in the
    // plane x = 0 and faces -X (the way the turn was going).
    let seat = run(
        &mut s,
        "sketch.create",
        json!({"name": "Seat", "face": "F2:endCap()"}),
    );
    assert_eq!(seat["status"], "ok", "{seat}");
    let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "Seat"}));
    let axis = |key: &str| -> [f64; 3] {
        let v = &inspected["frame"][key];
        [0, 1, 2].map(|i| v[i].as_f64().unwrap())
    };
    let (x, y) = (axis("x"), axis("y"));
    let normal = [
        x[1] * y[2] - x[2] * y[1],
        x[2] * y[0] - x[0] * y[2],
        x[0] * y[1] - x[1] * y[0],
    ];
    for (actual, expected) in normal.iter().zip([-1.0, 0.0, 0.0]) {
        assert!((actual - expected).abs() < 1e-12, "normal {normal:?}");
    }
    // The start cap is the profile where it was drawn, facing +Z (against
    // the turn).
    run(
        &mut s,
        "sketch.edit",
        json!({"sketch": "Seat", "face": "F2:startCap()"}),
    );
    let inspected = run(&mut s, "sketch.inspect", json!({"sketch": "Seat"}));
    assert_eq!(inspected["status"], "ok", "{inspected}");
    let z = |key: &str| inspected["frame"][key][2].as_f64().unwrap();
    assert!(z("x").abs() < 1e-12 && z("y").abs() < 1e-12, "{inspected}");
}

/// A spline profile that meets the axis at right angles turns into a dome
/// whose pole is as smooth as a sphere's: the mesh's normals there are
/// the axis, at any size (lamp T1, 2026-10-15: the vertices at the pole
/// had no normal, and the dome was shaded with a starburst there).
#[test]
fn a_revolved_spline_dome_is_shaded_with_the_axis_at_its_pole() {
    for k in [1e-3, 1.0, 1e3] {
        let mut s = Session::new(Workspace::none());
        run(&mut s, "file.new", json!({}));
        run(
            &mut s,
            "sketch.create",
            json!({"plane": "zx", "name": "Profile"}),
        );
        let control =
            [[50.0, 0.0], [50.0, 30.0], [20.0, 40.0], [0.0, 40.0]].map(|[a, b]| [a * k, b * k]);
        run(
            &mut s,
            "sketch.spline",
            json!({"sketch": "Profile", "control": control}),
        );
        run(
            &mut s,
            "sketch.line",
            json!({"sketch": "Profile", "from": "e4", "to": [0, 0]}),
        );
        run(
            &mut s,
            "sketch.line",
            json!({"sketch": "Profile", "from": "e6", "to": "e1"}),
        );
        revolve(&mut s, json!({"axis": "x"}));
        for tolerance in [None, Some(1e-2 * k)] {
            let scene = s.scene(tolerance).unwrap().unwrap();
            let mesh = &scene.mesh;
            let middle = mesh.bbox().center().unwrap();
            let mut at_pole = 0;
            for (p, n) in mesh.positions.iter().zip(&mesh.normals) {
                // The pole: on the axis (the sketch's x axis, which on
                // the zx plane is the world's z), away from the flat end.
                if p.x.abs() > 1e-9 * k || p.y.abs() > 1e-9 * k || p.z.abs() < k {
                    continue;
                }
                at_pole += 1;
                let outward = (p.z - middle.z).signum();
                let angle = n.x.phypot(n.y).patan2(n.z * outward);
                assert!(
                    (n.length() - 1.0).abs() < 1e-9 && angle < 1e-4,
                    "size {k}, tolerance {tolerance:?}: normal {n:?} at the pole {p:?}"
                );
            }
            assert!(at_pole > 0, "size {k}: no vertex at the pole");
        }
    }
}

/// Integrals over the region left of a counter-clockwise arc and the y
/// axis, by Green's theorem along the arc (Simpson, which is exact far
/// below the test's bound for these smooth integrands): `∫∫ x dA` and
/// `∫∫ x y dA` are `∮ x²/2 dy` and `∮ x² y/2 dy`, and the parts of the
/// boundary on the axis or level add nothing.
fn arc_moments(centre: [f64; 2], radius: f64, from: f64, to: f64) -> (f64, f64) {
    let steps = 4000;
    let h = (to - from) / f64::from(steps);
    let (mut first, mut second) = (0.0, 0.0);
    for i in 0..=steps {
        let t = from + h * f64::from(i);
        let (x, y) = (centre[0] + radius * t.pcos(), centre[1] + radius * t.psin());
        let dy = radius * t.pcos();
        let weight = if i == 0 || i == steps {
            1.0
        } else if i % 2 == 1 {
            4.0
        } else {
            2.0
        };
        first += weight * x * x / 2.0 * dy;
        second += weight * x * x * y / 2.0 * dy;
    }
    (first * h / 3.0, second * h / 3.0)
}

/// An ogive (a spinner's nose): an arc about a point of the axis from the
/// tip, then an arc whose circle reaches across the axis (its torus would
/// be a spindle torus) while the arc itself keeps clear of it. Its face is
/// a rational surface of revolution; Pappus by Green's theorem.
#[test]
fn an_ogive_whose_arc_lies_on_a_spindle_torus_is_revolved() {
    // The turbofan's spinner as it was found (2026-10-15): refused with
    // "its circle reaches the axis without being centred on it".
    let mut s = Session::new(Workspace::none());
    run(&mut s, "file.new", json!({}));
    run(&mut s, "sketch.create", json!({"name": "Profile"}));
    run(
        &mut s,
        "sketch.path",
        json!({"sketch": "Profile", "start": [0, 0], "segments": [
            {"arc": [1.4358, 0.4534], "center": [0, 2.5]},
            {"arc": [22, 40], "center": [-26.3077, 40]},
            {"line": [0, 40]},
            {"line": "start"}
        ]}),
    );
    revolve(&mut s, json!({"axis": "y"}));
    let state = feature(&mut s, "Turned");
    assert_eq!(state["status"], "ok", "{state}");
    let check = run(&mut s, "document.check", json!({"deep": true}));
    assert_eq!(check["ok"], true, "{check}");

    // The same shape with corners exactly on both circles (3² + 4² = 5²,
    // 20² + 21² = 29²), whole and as a part turn.
    for (angle, sweep) in [(None, 2.0 * PI), (Some("100 deg"), 100f64.to_radians())] {
        let mut s = Session::new(Workspace::none());
        run(&mut s, "file.new", json!({}));
        run(&mut s, "sketch.create", json!({"name": "Profile"}));
        run(
            &mut s,
            "sketch.path",
            json!({"sketch": "Profile", "start": [0, 0], "segments": [
                {"arc": [3, 1], "center": [0, 5]},
                {"arc": [12, 22], "center": [-17, 22]},
                {"line": [0, 22]},
                {"line": "start"}
            ]}),
        );
        let mut params = json!({"axis": "y"});
        if let Some(angle) = angle {
            params["angle"] = angle.into();
        }
        revolve(&mut s, params);
        let (a1, b1) = arc_moments([0.0, 5.0], 5.0, -PI / 2.0, (-4.0f64).patan2(3.0));
        let (a2, b2) = arc_moments([-17.0, 22.0], 29.0, (-21.0f64).patan2(20.0), 0.0);
        let (moment, cross) = (a1 + a2, b1 + b2);
        if angle.is_none() {
            assert_turned(&mut s, sweep * moment, [0.0, cross / moment, 0.0]);
            // Booleans on the rational faces: a block across the axis
            // above the corner cuts the spindle arc's face in a circle,
            // and the part it removes and the part it keeps add up.
            let mut parts = 0.0;
            for op in ["subtract", "intersect"] {
                let mut s = s.clone();
                run(
                    &mut s,
                    "feature.block",
                    json!({"size": [100, 100, 100], "position": [-50, 15, -50], "name": "Box"}),
                );
                run(
                    &mut s,
                    "feature.boolean",
                    json!({"op": op, "target": "Turned", "tool": "Box", "name": "Cut"}),
                );
                let document = run(&mut s, "document.inspect", json!({}));
                let cut = document["bodies"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .find(|b| b["name"] == "Cut")
                    .unwrap_or_else(|| panic!("{op}: {}", document["features"]))
                    .clone();
                let volume = cut["volume"].as_f64().unwrap();
                assert!(volume > 0.1 * sweep * moment, "{op}: {volume}");
                parts += volume;
                let check = run(&mut s, "document.check", json!({"deep": true}));
                assert_eq!(check["ok"], true, "{op}: {check}");
            }
            let whole = sweep * moment;
            assert!((parts - whole).abs() <= 1e-9 * whole, "{parts} vs {whole}");
        } else {
            let found = body(&mut s);
            let actual = found["volume"].as_f64().unwrap();
            let volume = sweep * moment;
            assert!(
                (actual - volume).abs() <= 1e-9 * volume,
                "{actual} vs {volume}"
            );
            let check = run(&mut s, "document.check", json!({"deep": true}));
            assert_eq!(check["ok"], true, "{check}");
        }
    }
}

/// A binary STL read back: closed (every edge once each way) and manifold
/// (the triangles round every vertex one fan), its points matched by
/// their bits as the file has them.
fn stl_closed_and_manifold(bytes: &[u8]) -> bool {
    let count = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
    assert_eq!(bytes.len(), 84 + 50 * count);
    let mut ids: std::collections::BTreeMap<[u32; 3], u32> = std::collections::BTreeMap::new();
    let mut triangles = Vec::with_capacity(count);
    for t in 0..count {
        let at = 84 + 50 * t + 12;
        let mut corner = [0_u32; 3];
        for (c, slot) in corner.iter_mut().enumerate() {
            let mut key = [0_u32; 3];
            for (axis, k) in key.iter_mut().enumerate() {
                let o = at + 12 * c + 4 * axis;
                // −0 and 0 are the same place.
                *k = (f32::from_le_bytes(bytes[o..o + 4].try_into().unwrap()) + 0.0).to_bits();
            }
            let next = u32::try_from(ids.len()).unwrap();
            *slot = *ids.entry(key).or_insert(next);
        }
        triangles.push(corner);
    }
    let mut edges = std::collections::BTreeMap::new();
    let mut around: std::collections::BTreeMap<u32, std::collections::BTreeMap<u32, u32>> =
        std::collections::BTreeMap::new();
    for &[a, b, c] in &triangles {
        for (v, x, y) in [(a, b, c), (b, c, a), (c, a, b)] {
            *edges.entry((v, x)).or_insert(0) += 1;
            around.entry(v).or_default().insert(x, y);
        }
    }
    let closed = edges
        .iter()
        .all(|(&(a, b), &n)| n == 1 && edges.get(&(b, a)) == Some(&1));
    let fans = around.values().all(|next| {
        let Some((&first, _)) = next.iter().next() else {
            return true;
        };
        let (mut at, mut steps) = (first, 0);
        while let Some(&to) = next.get(&at) {
            at = to;
            steps += 1;
            if at == first || steps > next.len() {
                break;
            }
        }
        at == first && steps == next.len()
    });
    closed && fans
}

/// A circle that touches the axis, turned through part of a turn
/// (2026-12-07; refused as "the circle touches the axis" before): made of
/// its two halves either side of the touch, at Pappus (the disc's area
/// 25 pi times the way its centroid, 5 from the axis, goes round; its
/// centroid by the moments of the disc), the deep check clean, exported
/// as a mesh that is closed and manifold. The halves are named after the
/// circle, `side(e2)` and `piece(1)/side(e2)`: a colour given to the
/// second stays on it as the angle changes, is listed as lost while the
/// circle is moved off the axis (one face of a ring torus then), and
/// colours it again when the circle is moved back. A full turn is refused
/// in the same words as before.
#[test]
fn a_circle_that_touches_the_axis_turns_through_part_of_a_turn() {
    let dir = common::workdir("revolve", "axis-touch");
    let mut s = common::session_in(&dir);
    run(&mut s, "file.new", json!({"units": "mm"}));
    run(&mut s, "sketch.create", json!({"name": "Profile"}));
    run(
        &mut s,
        "sketch.circle",
        json!({"sketch": "Profile", "center": [5, 0], "radius": 5}),
    );
    revolve(&mut s, json!({"axis": "y", "angle": "90 deg"}));
    let names = |s: &mut Session| -> Vec<String> {
        body(s)["faceNames"]
            .as_array()
            .unwrap()
            .iter()
            .map(|n| n.as_str().unwrap().to_string())
            .collect()
    };
    assert_eq!(
        names(&mut s),
        [
            "F2:side(e2)",
            "F2:piece(1)/F2:side(e2)",
            "F2:startCap(e2)",
            "F2:endCap(e2)"
        ]
    );
    run(
        &mut s,
        "face.appearance",
        json!({"faces": ["F2:piece(1)/F2:side(e2)"], "color": "#d03020"}),
    );
    for degrees in [30.0_f64, 90.0, 180.0, 359.0] {
        run(
            &mut s,
            "feature.edit",
            json!({"feature": "Turned", "angle": format!("{degrees} deg")}),
        );
        let angle = degrees.to_radians();
        // The disc's moments about the axis: 25 pi * 5 and 25 pi (5^2 + 5^2 / 4).
        let radial = 6.25 * (angle / 2.0).psin() / (angle / 2.0);
        assert_turned(
            &mut s,
            125.0 * PI * angle,
            [
                radial * (angle / 2.0).pcos(),
                0.0,
                -radial * (angle / 2.0).psin(),
            ],
        );
        let found = body(&mut s);
        let area = found["area"].as_f64().unwrap();
        let expected = 50.0 * PI * angle + 50.0 * PI;
        assert!(
            (area - expected).abs() <= 1e-9 * expected,
            "{area} vs {expected}"
        );
        let inspect = run(&mut s, "document.inspect", json!({}));
        assert!(inspect.get("lostFaces").is_none(), "{degrees}: {inspect}");
        let path = format!("turned-{degrees}.stl");
        let exported = run(&mut s, "file.export", json!({"path": path}));
        assert_eq!(exported["closed"], 1, "{exported}");
        let bytes = std::fs::read(dir.join(&path)).unwrap();
        assert!(stl_closed_and_manifold(&bytes), "{degrees} deg: {exported}");
    }
    // A full turn: the halves meet at the touch from either side, and the
    // revolve says so itself, with what to do (the developer's decision of
    // 2026-12-08; it refused in the kernel's words for the circle before:
    // "e2 cannot be revolved about this axis: the circle touches the
    // axis, ...").
    run(
        &mut s,
        "feature.edit",
        json!({"feature": "Turned", "angle": "360 deg"}),
    );
    assert_failed(
        &mut s,
        &[
            "sketch `Profile`: a full turn brings the profile round to meet itself on the axis (e2 touches the axis at (0, 0, 0)), so the body would touch itself there (zero thickness); turn it through less than a full turn, or move e2 clear of the axis by more than the tolerance",
        ],
    );
    run(
        &mut s,
        "feature.edit",
        json!({"feature": "Turned", "angle": "90 deg"}),
    );
    // Off the axis the circle sweeps one torus face; the coloured half is
    // gone and said to be, until the circle touches the axis again.
    run(
        &mut s,
        "sketch.edit",
        json!({"sketch": "Profile", "entity": "e1", "at": [6, 0]}),
    );
    assert_eq!(
        names(&mut s),
        ["F2:side(e2)", "F2:startCap(e2)", "F2:endCap(e2)"]
    );
    let inspect = run(&mut s, "document.inspect", json!({}));
    assert!(
        inspect["lostFaces"]
            .to_string()
            .contains("F2:piece(1)/F2:side(e2)"),
        "{inspect}"
    );
    run(
        &mut s,
        "sketch.edit",
        json!({"sketch": "Profile", "entity": "e1", "at": [5, 0]}),
    );
    assert_eq!(names(&mut s).len(), 4);
    let inspect = run(&mut s, "document.inspect", json!({}));
    assert!(inspect.get("lostFaces").is_none(), "{inspect}");
    std::fs::remove_dir_all(&dir).unwrap();
}

/// The horn sector as a tool (the nightly random designs' cut and join
/// steps that failed for it): a quarter turn cut from a block whose face
/// y = -2 crosses it, and a half turn joined to a block below that face.
/// What the block and the tool share is the turn of the circle's segment
/// below the chord y = -2: area r^2 acos(d/r) - d sqrt(r^2 - d^2) with
/// r = 5, d = 2, its centroid 5 from the axis (the chord is level with the
/// centre's x).
#[test]
fn a_horn_sector_cuts_and_joins() {
    let (r, d) = (5.0_f64, 2.0_f64);
    let segment = r * r * (d / r).pacos() - d * (r * r - d * d).sqrt();
    for (op, degrees, position, size) in [
        ("cut", 90.0_f64, [-20.0, -2.0, -20.0], [40.0, 22.0, 40.0]),
        ("join", 180.0, [-20.0, -20.0, -20.0], [40.0, 18.0, 40.0]),
    ] {
        let mut s = Session::new(Workspace::none());
        run(&mut s, "file.new", json!({"units": "mm"}));
        run(
            &mut s,
            "feature.block",
            json!({"size": size, "position": position, "name": "Block"}),
        );
        run(&mut s, "sketch.create", json!({"name": "Profile"}));
        run(
            &mut s,
            "sketch.circle",
            json!({"sketch": "Profile", "center": [5, 0], "radius": 5}),
        );
        let mut params = json!({"axis": "y", "angle": format!("{degrees} deg")});
        params[op] = "Block".into();
        revolve(&mut s, params);
        let angle = degrees.to_radians();
        let tool = 125.0 * PI * angle;
        let shared = angle * 5.0 * segment;
        let block = size[0] * size[1] * size[2];
        let volume = if op == "cut" {
            block - (tool - shared)
        } else {
            block + tool - shared
        };
        let found = body(&mut s);
        let actual = found["volume"].as_f64().unwrap();
        assert!(
            (actual - volume).abs() <= 1e-9 * volume,
            "{op}: {actual} vs {volume}"
        );
        let check = run(&mut s, "document.check", json!({"deep": true}));
        assert_eq!(check["ok"], true, "{op}: {check}");
    }
}
