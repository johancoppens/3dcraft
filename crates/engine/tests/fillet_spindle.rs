//! A fillet whose ball comes nearer to its rim's axis than its radius,
//! through the commands (2026-12-03; docs/design/blends.md › *A fillet
//! whose torus reaches its own axis*): a domed pin, the rim of a rod
//! rounded by three quarters of the rod's radius. Refused until then.
//! Measured against Pappus's rule on the section, checked deep (meshed
//! and searched for self-crossings), named, followed through an edit
//! upstream, saved and reopened, exported as STEP and as a mesh and read
//! back, and what comes after it built on it: a second round, a boolean
//! whose pieces add up, a shell, and planes through the special points
//! of the round: cut by them, sectioned and measured below them.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;

use common::plain::run;
use common::{session_in, workdir};
use craft3d_engine::Session;
use serde_json::{Value, json};
use std::f64::consts::PI;

/// What a round of radius `r` takes from the rim of a rod of radius
/// `rod` (wall and flat end square to each other) and the change of its
/// area: Pappus's rule on the square of side `r` at the rim less the
/// quarter disc of the ball, whose centre is `rod − r` from the axis.
fn round_of(rod: f64, r: f64) -> (f64, f64) {
    let square = 2.0 * PI * r * r * (rod - r / 2.0);
    let quarter = 2.0 * PI * (PI * r * r / 4.0) * (rod - r + 4.0 * r / (3.0 * PI));
    let face = 2.0 * PI * (PI * r / 2.0) * (rod - r + 2.0 * r / PI);
    let flat = PI * (rod * rod - (rod - r) * (rod - r));
    let wall = 2.0 * PI * rod * r;
    (square - quarter, face - flat - wall)
}

/// The volume and the area of a pin of radius `rod` and height `h` whose
/// top rim is rounded with `r`.
fn pin(rod: f64, h: f64, r: f64) -> (f64, f64) {
    let (taken, area) = round_of(rod, r);
    (
        PI * rod * rod * h - taken,
        2.0 * PI * rod * h + 2.0 * PI * rod * rod + area,
    )
}

fn only_body(s: &mut Session) -> Value {
    let inspected = run(s, "document.inspect", json!({}));
    let bodies = inspected["bodies"].as_array().unwrap();
    assert_eq!(bodies.len(), 1, "{inspected}");
    bodies[0].clone()
}

#[track_caller]
fn close(actual: f64, expected: f64, relative: f64, what: &str) {
    assert!(
        (actual - expected).abs() <= relative * expected.abs(),
        "{what}: {actual} is not {expected}"
    );
}

fn deep_ok(s: &mut Session, what: &str) {
    let check: Value = run(s, "document.check", json!({"deep": true}));
    assert_eq!(check["ok"], true, "{what}: {check}");
}

/// A pin of radius 10 and height 30 (the tolerance 1e-6 times `k`), its
/// top rim rounded with `r`.
fn domed(dir: &std::path::Path, k: f64, r: f64) -> Session {
    let mut s = session_in(dir);
    run(
        &mut s,
        "file.new",
        json!({"units": "mm", "tolerance": 1e-6 * k}),
    );
    run(
        &mut s,
        "feature.cylinder",
        json!({"radius": 10.0 * k, "height": 30.0 * k, "name": "Pin"}),
    );
    // A cylinder's faces: 0 the wall, 1 the bottom, 2 the top.
    let round = run(
        &mut s,
        "feature.fillet",
        json!({"edges": [["F1:face(0)", "F1:face(2)"]], "radius": r * k, "name": "Dome"}),
    );
    assert_eq!(round["status"], "ok", "{round}");
    s
}

#[test]
fn a_domed_pin_is_built_measured_named_and_followed() {
    for k in [1e-3, 1.0, 1e3] {
        let dir = workdir("fillet-spindle", &format!("pin-{k}"));
        let r = 7.5;
        let mut s = domed(&dir, k, r);
        let body = only_body(&mut s);
        let (volume, area) = pin(10.0, 30.0, r);
        close(
            body["volume"].as_f64().unwrap(),
            volume * k * k * k,
            1e-9,
            "volume",
        );
        close(body["area"].as_f64().unwrap(), area * k * k, 1e-9, "area");
        assert_eq!(body["faces"], 4, "{body}");
        deep_ok(&mut s, "the domed pin");
        // The round's face has the name every fillet face has, and its
        // edges are found by it: the seam with the flat end is smooth,
        // which a later round is told in words.
        let names: Vec<String> = body["faceNames"]
            .as_array()
            .unwrap()
            .iter()
            .map(|n| n.as_str().unwrap().to_string())
            .collect();
        assert!(names.iter().any(|n| n == "F2:fillet(0)"), "{names:?}");
        let again = run(
            &mut s,
            "feature.fillet",
            json!({"edges": [["F2:fillet(0)", "F2:copy(0)/F1:face(2)"]], "radius": k, "name": "Seam"}),
        );
        assert_eq!(again["status"], "failed", "{again}");
        let reason = again["error"].as_str().unwrap();
        assert!(reason.contains("tangent along this edge"), "{reason}");
        run(&mut s, "feature.delete", json!({"feature": "Seam"}));
        // An edit upstream: a thicker pin, the same round; and the round
        // itself, to a radius whose ball keeps clear of the axis by more
        // than its radius (a ring torus, as it always was).
        let edited = run(
            &mut s,
            "feature.edit",
            json!({"feature": "Pin", "radius": 12.0 * k}),
        );
        assert_eq!(edited["status"], "ok", "{edited}");
        let (volume, _) = pin(12.0, 30.0, r);
        close(
            only_body(&mut s)["volume"].as_f64().unwrap(),
            volume * k * k * k,
            1e-9,
            "the thicker pin",
        );
        let edited = run(
            &mut s,
            "feature.edit",
            json!({"feature": "Dome", "radius": 3.0 * k}),
        );
        assert_eq!(edited["status"], "ok", "{edited}");
        let (volume, _) = pin(12.0, 30.0, 3.0);
        close(
            only_body(&mut s)["volume"].as_f64().unwrap(),
            volume * k * k * k,
            1e-9,
            "a small round",
        );
        // Undone twice: the domed pin again.
        run(&mut s, "edit.undo", json!({}));
        run(&mut s, "edit.undo", json!({}));
        let (volume, _) = pin(10.0, 30.0, r);
        close(
            only_body(&mut s)["volume"].as_f64().unwrap(),
            volume * k * k * k,
            1e-9,
            "undone",
        );
        // Saved and opened: the same body.
        let before = only_body(&mut s);
        run(&mut s, "file.save", json!({"path": "pin.3dcraft"}));
        let mut opened = session_in(&dir);
        run(&mut opened, "file.open", json!({"path": "pin.3dcraft"}));
        let after = only_body(&mut opened);
        assert_eq!(before["volume"], after["volume"], "saved and opened");
        assert_eq!(before["area"], after["area"], "saved and opened");
        deep_ok(&mut opened, "opened");
    }
}

#[test]
fn a_domed_pin_goes_out_as_step_and_as_a_mesh_and_comes_back() {
    for k in [1e-3, 1.0, 1e3] {
        let dir = workdir("fillet-spindle", &format!("export-{k}"));
        let r = 7.5;
        let mut s = domed(&dir, k, r);
        let (volume, area) = pin(10.0, 30.0, r);
        // STEP: the exact B-rep, read back as the same solid.
        let exported = run(&mut s, "file.export", json!({"path": "pin.step"}));
        assert_eq!(exported["solids"], 1, "{exported}");
        let mut back = session_in(&dir);
        run(
            &mut back,
            "file.new",
            json!({"units": "mm", "tolerance": 1e-6 * k}),
        );
        let imported = run(&mut back, "file.import", json!({"path": "pin.step"}));
        assert_eq!(
            imported["bodies"][0]["import"]["turnedShells"], 0,
            "{imported}"
        );
        deep_ok(&mut back, "the pin read back from STEP");
        let read = only_body(&mut back);
        close(
            read["volume"].as_f64().unwrap(),
            volume * k * k * k,
            1e-9,
            "the volume read back",
        );
        close(
            read["area"].as_f64().unwrap(),
            area * k * k,
            1e-9,
            "the area read back",
        );
        assert_eq!(read["faces"], 4, "{read}");
        // A mesh: closed.
        let exported = run(&mut s, "file.export", json!({"path": "pin.3mf"}));
        assert_eq!(exported["closed"], exported["bodies"], "{exported}");
        let exported = run(&mut s, "file.export", json!({"path": "pin.stl"}));
        assert_eq!(exported["closed"], exported["bodies"], "{exported}");
    }
}

#[test]
fn features_after_a_domed_pin_build_on_it() {
    let k = 1.0;
    let r = 7.5;
    let (volume, _) = pin(10.0, 30.0, r);
    // The bottom rim rounded after it, with a ring torus (2) and with a
    // second torus that reaches its axis (7): both rims' closed forms.
    for second in [2.0, 7.0] {
        let dir = workdir("fillet-spindle", &format!("second-{second}"));
        let mut s = domed(&dir, k, r);
        let round = run(
            &mut s,
            "feature.fillet",
            json!({"edges": [["F2:copy(0)/F1:face(0)", "F2:copy(0)/F1:face(1)"]],
                   "radius": second, "name": "Foot"}),
        );
        assert_eq!(round["status"], "ok", "{round}");
        let (taken, _) = round_of(10.0, second);
        close(
            only_body(&mut s)["volume"].as_f64().unwrap(),
            volume - taken,
            1e-9,
            "both rims",
        );
        deep_ok(&mut s, "both rims");
    }
    // A block through the round, subtracted and intersected: the pieces
    // add up to the pin, and by the mirror plane y = 0 each is half.
    let mut pieces = 0.0;
    for op in ["subtract", "intersect"] {
        let dir = workdir("fillet-spindle", &format!("block-{op}"));
        let mut s = domed(&dir, k, r);
        run(
            &mut s,
            "feature.block",
            json!({"size": [40, 20, 60], "position": [-20, 0, -10], "name": "Cutter"}),
        );
        let cut = run(
            &mut s,
            "feature.boolean",
            json!({"target": "Dome", "tool": "Cutter", "op": op, "name": "Cut"}),
        );
        assert_eq!(cut["status"], "ok", "{cut}");
        deep_ok(&mut s, op);
        let part = only_body(&mut s)["volume"].as_f64().unwrap();
        close(part, volume / 2.0, 1e-7, op);
        pieces += part;
    }
    close(pieces, volume, 1e-7, "the two pieces");
    // Shelled 1 open at the bottom: the hollow is the pin of radius 9
    // and height 29 rounded 6.5 (the round's offset is the round between
    // the offset faces: the ball's radius less the wall, about the same
    // centres), within the tolerance times the area.
    let dir = workdir("fillet-spindle", "shell");
    let mut s = domed(&dir, k, r);
    let shelled = run(
        &mut s,
        "feature.shell",
        json!({"source": "Dome", "thickness": 1.0, "open": ["F2:copy(0)/F1:face(1)"], "name": "Cup"}),
    );
    assert_eq!(shelled["status"], "ok", "{shelled}");
    deep_ok(&mut s, "the shell");
    let body = only_body(&mut s);
    let (hollow, _) = pin(9.0, 29.0, r - 1.0);
    let wall = body["volume"].as_f64().unwrap();
    assert!(
        (wall - (volume - hollow)).abs() <= 1e-6 * body["area"].as_f64().unwrap(),
        "the shell: {wall} against {}",
        volume - hollow
    );
}

#[test]
fn radii_that_do_not_fit_a_rim_say_what_does() {
    let dir = workdir("fillet-spindle", "refused");
    let mut s = session_in(&dir);
    run(
        &mut s,
        "file.new",
        json!({"units": "mm", "tolerance": 1e-6}),
    );
    run(
        &mut s,
        "feature.cylinder",
        json!({"radius": 10.0, "height": 30.0, "name": "Pin"}),
    );
    // So near the pin's own radius that the flat left of its end lies
    // within sixteen times the tolerance of the ball: `(10 − r)² ≤ 32 r
    // tol`, from 9.98212 on (the smaller root, 9.982127449).
    let round = run(
        &mut s,
        "feature.fillet",
        json!({"edges": [["F1:face(0)", "F1:face(2)"]], "radius": 9.999, "name": "Dome"}),
    );
    assert_eq!(round["status"], "failed", "{round}");
    let reason = round["error"].as_str().unwrap();
    for words in [
        "radius: not built for edges.0 (between F1:face(0) and F1:face(2))",
        "with a radius of 9.999 mm",
        "so close round the rim's axis",
        "a radius up to 9.98212 mm keeps the border clear of the axis",
        "exactly 10 mm puts the ball's centre on the axis",
    ] {
        assert!(reason.contains(words), "{words}: {reason}");
    }
    // What it says is clear builds.
    let fits = run(
        &mut s,
        "feature.edit",
        json!({"feature": "Dome", "radius": 9.9821}),
    );
    assert_eq!(fits["status"], "ok", "{fits}");
    let (volume, _) = pin(10.0, 30.0, 9.9821);
    close(
        only_body(&mut s)["volume"].as_f64().unwrap(),
        volume,
        1e-9,
        "the largest round",
    );
    deep_ok(&mut s, "the largest round");
    // The pin's own radius: the ball's centre on the axis, the end used
    // up into the point where the ball touches it, a half ball:
    // `π 10² (30 − 10) + 2π 10³ / 3`. An expectation changed on
    // 2026-12-14: until then too large, with 9.98212 as what was found to
    // fit, a refusal of the half ball, which exists.
    let own = run(
        &mut s,
        "feature.edit",
        json!({"feature": "Dome", "radius": 10.0}),
    );
    assert_eq!(own["status"], "ok", "{own}");
    close(
        only_body(&mut s)["volume"].as_f64().unwrap(),
        PI * 100.0 * 20.0 + 2.0 * PI * 1000.0 / 3.0,
        1e-9,
        "the pin's own radius",
    );
    deep_ok(&mut s, "the pin's own radius");
    // Two tolerances past it and more: too large, with the pin's own
    // radius, which builds, as what fits (until 2026-12-14 just below
    // 9.98212).
    for radius in [10.000002, 12.5] {
        let large = run(
            &mut s,
            "feature.edit",
            json!({"feature": "Dome", "radius": radius}),
        );
        assert_eq!(large["status"], "failed", "{large}");
        let reason = large["error"].as_str().unwrap();
        for words in [
            "radius: too large for edges.0",
            "the largest radius that fits there is 10 mm, which puts it on that axis",
        ] {
            assert!(reason.contains(words), "{radius}: {words}: {reason}");
        }
    }
}

/// "Round all edges of a box in two steps" with a smaller radius on top
/// (refused from half the first rounds' radius up to it until
/// 2026-12-03): the upright edges of a block of 40 × 30 × 20 rounded 4,
/// then the rim of its top as a chain with 3. The second step takes the
/// straight rounds (the spandrel `(1 − π/4) r²` along what the upright
/// rounds leave of the four edges) and, at the four corners together,
/// one whole rim of a rod of radius 4.
#[test]
fn a_box_rounded_in_two_steps_with_a_smaller_radius_on_top() {
    let (w, d, h, first) = (40.0, 30.0, 20.0, 4.0);
    let rounded = |w: f64, r: f64| {
        let upright = (4.0 - PI) * first * first * h;
        let straight = 2.0 * (w + d - 4.0 * first) * (1.0 - PI / 4.0) * r * r;
        w * d * h - upright - straight - round_of(first, r).0
    };
    for k in [1e-3, 1.0, 1e3] {
        let dir = workdir("fillet-spindle", &format!("box-{k}"));
        let mut s = session_in(&dir);
        run(
            &mut s,
            "file.new",
            json!({"units": "mm", "tolerance": 1e-6 * k}),
        );
        run(&mut s, "variable.set", json!({"name": "w", "expr": w * k}));
        run(
            &mut s,
            "feature.block",
            json!({"name": "Box", "size": ["w", d * k, h * k]}),
        );
        // A block's faces: 0 and 1 the bottom and the top, 2 to 5 the
        // sides.
        let upright = run(
            &mut s,
            "feature.fillet",
            json!({"edges": [["F1:face(2)", "F1:face(4)"], ["F1:face(2)", "F1:face(5)"],
                             ["F1:face(3)", "F1:face(4)"], ["F1:face(3)", "F1:face(5)"]],
                   "radius": first * k, "name": "Upright"}),
        );
        assert_eq!(upright["status"], "ok", "{upright}");
        let top = run(
            &mut s,
            "feature.fillet",
            json!({"edges": [["F1:face(1)", "F1:face(2)"]], "chain": true,
                   "radius": 3.0 * k, "name": "Top"}),
        );
        assert_eq!(top["status"], "ok", "at scale {k}: {top}");
        let body = only_body(&mut s);
        close(
            body["volume"].as_f64().unwrap(),
            rounded(w, 3.0) * k * k * k,
            1e-9,
            "two steps",
        );
        let names: Vec<&str> = body["faceNames"]
            .as_array()
            .unwrap()
            .iter()
            .map(|n| n.as_str().unwrap())
            .collect();
        assert_eq!(
            names.iter().filter(|n| n.starts_with("F3:fillet(")).count(),
            8,
            "{names:?}"
        );
        deep_ok(&mut s, "two steps");
        // A wider box, and a smaller round on top (ring tori, as it
        // always was).
        run(
            &mut s,
            "variable.set",
            json!({"name": "w", "expr": 50.0 * k}),
        );
        close(
            only_body(&mut s)["volume"].as_f64().unwrap(),
            rounded(50.0, 3.0) * k * k * k,
            1e-9,
            "a wider box",
        );
        let edited = run(
            &mut s,
            "feature.edit",
            json!({"feature": "Top", "radius": 1.5 * k}),
        );
        assert_eq!(edited["status"], "ok", "{edited}");
        close(
            only_body(&mut s)["volume"].as_f64().unwrap(),
            rounded(50.0, 1.5) * k * k * k,
            1e-9,
            "a smaller round on top",
        );
    }
}

/// The point where the edge of `feature` between the round's face and
/// the face `other` starts: the one vertex of that border of the round.
fn border_vertex(s: &mut Session, other: &str) -> [f64; 3] {
    let edges = run(s, "document.edges", json!({"feature": "Dome"}));
    let edge = edges["edges"]
        .as_array()
        .unwrap()
        .iter()
        .find(|e| {
            let faces = e["faces"].as_array().unwrap();
            faces.iter().any(|f| f == other) && faces.iter().any(|f| f == "F2:fillet(0)")
        })
        .unwrap_or_else(|| panic!("no edge between the round and {other}: {edges}"));
    let start = edge["start"].as_array().unwrap();
    [0, 1, 2].map(|i| start[i].as_f64().unwrap())
}

/// A plane cut, a section and the volume below a plane after a domed pin
/// (random design 20791229, 2026-12-03, cut such a round by a plane
/// through the one vertex of its border and was told of a bug in
/// 3DCraft): through the vertex of each border of the round, leaning; all
/// along the meridian through both vertices, where the round's surface
/// closes on itself (the plane through the axis: half the pin, and the
/// section the pin's own outline); and all along the border on the wall
/// (the plane across the axis: the rod below the dome, the section its
/// disc). The two sides of every plane add up to the pin, and
/// `measure.below` says of each plane what the cut leaves.
#[test]
fn a_domed_pin_is_cut_sectioned_and_measured_below_a_plane() {
    for k in [1e-3, 1.0, 1e3] {
        let r = 7.5;
        let (volume, _) = pin(10.0, 30.0, r);
        let (volume, cube, square) = (volume * k * k * k, k * k * k, k * k);
        let dir = workdir("fillet-spindle", &format!("cut-{k}"));
        let mut s = domed(&dir, k, r);
        // A cylinder's faces: 0 the wall, 2 the top.
        let wall = border_vertex(&mut s, "F2:copy(0)/F1:face(0)");
        let top = border_vertex(&mut s, "F2:copy(0)/F1:face(2)");
        // Both on one meridian: the direction from the axis to it.
        let from_axis = (wall[0] * wall[0] + wall[1] * wall[1]).sqrt();
        let (ex, ey) = (wall[0] / from_axis, wall[1] / from_axis);
        close(from_axis, 10.0 * k, 1e-12, "the wall's vertex");
        close(wall[2], (30.0 - r) * k, 1e-12, "the wall's vertex, up");
        close(top[2], 30.0 * k, 1e-12, "the top's vertex, up");
        assert!(
            (top[0] - (10.0 - r) * k * ex).abs() <= 1e-9 * k
                && (top[1] - (10.0 - r) * k * ey).abs() <= 1e-9 * k,
            "the two vertices lie on one meridian: {wall:?}, {top:?}"
        );
        let mut planes = vec![
            // Through the axis and both vertices: along the whole seam.
            (
                "through the axis along the seam",
                [0.0, 0.0, 10.0 * k],
                [-ey, ex, 0.0],
                Some((
                    volume / 2.0,
                    2.0 * (300.0 - (r * r - PI * r * r / 4.0)) * square,
                )),
            ),
            // Across the axis, along the whole border on the wall.
            (
                "across the axis along the border on the wall",
                wall,
                [0.0, 0.0, 1.0],
                Some((PI * 100.0 * (30.0 - r) * cube, PI * 100.0 * square)),
            ),
        ];
        // Leaning through each vertex: along the rim both ways, towards
        // the axis and away from it.
        for (name, vertex) in [("the wall's vertex", wall), ("the top's vertex", top)] {
            for (out, along, up) in [
                (1.0, 3.0, 1.0),
                (1.0, -3.0, 1.0),
                (-1.0, 3.0, 1.0),
                (-1.0, -3.0, -1.0),
            ] {
                planes.push((
                    name,
                    vertex,
                    [out * ex - along * ey, out * ey + along * ex, up],
                    None,
                ));
            }
        }
        for (name, point, normal, expected) in planes {
            let what = format!("{name} at scale {k}, normal {normal:?}");
            let plane = json!({"point": point, "normal": normal});
            let below = run(&mut s, "measure.below", json!({"plane": plane}));
            let section = run(
                &mut s,
                "measure.section",
                json!({"plane": plane, "torsion": false}),
            );
            let under = below["volume"].as_f64().unwrap();
            let cut_area = below["section"]["area"].as_f64().unwrap();
            close(
                section["area"].as_f64().unwrap(),
                cut_area,
                1e-9,
                &format!("{what}: the section, measured twice"),
            );
            if let Some((half, area)) = expected {
                close(under, half, 1e-6, &format!("{what}: below"));
                close(cut_area, area, 1e-6, &format!("{what}: the section"));
            }
            // The cut itself, each side, in a document of its own.
            let mut sides = 0.0;
            for side in ["below", "above"] {
                let dir = workdir("fillet-spindle", &format!("cut-{k}-{side}"));
                let mut s = domed(&dir, k, r);
                let cut = run(
                    &mut s,
                    "feature.planeCut",
                    json!({"target": "Dome", "name": "Cut",
                           "planes": [{"point": point, "normal": normal, "side": side}]}),
                );
                assert_eq!(cut["status"], "ok", "{what}, {side}: {cut}");
                deep_ok(&mut s, &format!("{what}, {side}"));
                let part = only_body(&mut s)["volume"].as_f64().unwrap();
                if side == "below" {
                    close(
                        part,
                        under,
                        1e-6,
                        &format!("{what}: the cut against measure.below"),
                    );
                }
                sides += part;
            }
            close(sides, volume, 1e-6, &format!("{what}: the two sides"));
        }
    }
}
