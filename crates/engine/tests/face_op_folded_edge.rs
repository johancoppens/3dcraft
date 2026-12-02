//! An edge made again that folds back on itself (2026-12-02;
//! `docs/design/face-operations.md` › *Wrong bodies the review found on
//! main*): random design 20796079 group 7, two pairs of crossing cones of
//! radius 10 000 and height 12 500 mm shelled closed. Near the thickness
//! at which the curve two cones of the hollow meet in parts (1 133.19 mm,
//! what `main` and 0.3.1 said fits), that curve, fitted again, ran back the
//! way it came, and the hollow's cone face had a loop that crosses itself:
//! `topo::check` passed it, and the regeneration refused the shell, *the
//! shell cannot be meshed to see whether it passes through itself (face 8
//! … the boundary crosses itself in parameter space)*, at the very size
//! it had said fits. Now the shell is refused there as too far, and the
//! size it says builds: the shell regenerated, meshed and checked deep.
//! At the design's own scale, a thousandth of it and ten times it, and
//! turned.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_engine::{Session, Workspace};
use craft3d_math::Portable;
use serde_json::{Value, json};

/// The design as the fuzzer wrote it (`plan/face-op-refind`'s probe,
/// `review_said.json`), its shell last.
const SCRIPT: &str = r#"[{"command": "file.new", "params": {"tolerance": 0.001, "units": "mm"}}, {"command": "feature.cone", "params": {"angle": "0 deg", "axis": [0.0, 0.0, 1.0], "height": 12500.0, "name": "N0", "position": [7500.0, 10000.0, -2500.0], "radius": 2500.0}}, {"command": "feature.transform", "params": {"angle": "45 deg", "axis": [1.0, 0.0, 0.0], "keep": true, "name": "N1", "pivot": [10000.0, 7510.664559262414, 10000.0], "source": "N0", "translate": [-5000.0, 0.0, 0.0]}}, {"command": "feature.edit", "params": {"feature": "N0", "radius": 10000.0}}, {"command": "feature.boolean", "params": {"keepTool": false, "name": "N3", "op": "union", "target": "N0", "tool": "N1"}}, {"command": "feature.transform", "params": {"angle": "180 deg", "axis": [0.0, 0.0, 1.0], "keep": true, "name": "N4", "pivot": [2500.0, 10000.0, 10000.0], "source": "N3", "translate": [0.0, 0.0, 15625.0]}}, {"command": "feature.boolean", "params": {"keepTool": true, "name": "N5", "op": "union", "target": "N4", "tool": "N3"}}, {"command": "feature.shell", "params": {"name": "N7", "open": [], "source": "N5", "thickness": 1250.0}}]"#;

/// What `main` said fits.
const SAID_ON_MAIN: f64 = 1133.19;

/// A turn about the axis (1, 2, 3) by 0.7 radians, or none.
fn turn(v: [f64; 3], turned: bool) -> [f64; 3] {
    if !turned {
        return v;
    }
    let l = 14.0_f64.sqrt();
    let k = [1.0 / l, 2.0 / l, 3.0 / l];
    let (s, c) = (0.7_f64.psin(), 0.7_f64.pcos());
    let dot = k[0] * v[0] + k[1] * v[1] + k[2] * v[2];
    let cross = [
        k[1] * v[2] - k[2] * v[1],
        k[2] * v[0] - k[0] * v[2],
        k[0] * v[1] - k[1] * v[0],
    ];
    [
        v[0] * c + cross[0] * s + k[0] * dot * (1.0 - c),
        v[1] * c + cross[1] * s + k[1] * dot * (1.0 - c),
        v[2] * c + cross[2] * s + k[2] * dot * (1.0 - c),
    ]
}

fn triple(value: &Value) -> [f64; 3] {
    let a = value.as_array().unwrap();
    [
        a[0].as_f64().unwrap(),
        a[1].as_f64().unwrap(),
        a[2].as_f64().unwrap(),
    ]
}

/// The design `k` times as large, turned or not, its shell `thickness`
/// (of the design as it was; scaled with it).
fn script(k: f64, turned: bool, thickness: f64) -> Vec<Value> {
    let mut steps: Vec<Value> = serde_json::from_str(SCRIPT).unwrap();
    for step in &mut steps {
        let params = &mut step["params"];
        for key in ["position", "pivot", "translate"] {
            if params.get(key).is_some() {
                let p = triple(&params[key]);
                params[key] = json!(turn([p[0] * k, p[1] * k, p[2] * k], turned));
            }
        }
        if params.get("axis").is_some() {
            params["axis"] = json!(turn(triple(&params["axis"]), turned));
        }
        for key in ["tolerance", "radius", "height"] {
            if let Some(v) = params.get(key).and_then(Value::as_f64) {
                params[key] = json!(v * k);
            }
        }
        if params.get("thickness").is_some() {
            params["thickness"] = json!(thickness * k);
        }
    }
    steps
}

fn run(steps: &[Value]) -> Session {
    let mut session = Session::new(Workspace::unrestricted());
    for step in steps {
        let id = step["command"].as_str().unwrap();
        session
            .execute(id, &step["params"])
            .unwrap_or_else(|e| panic!("{id} {}: {e}", step["params"]));
    }
    session
}

/// The shell's status and error.
fn shell(session: &mut Session) -> (String, String) {
    let document = session.execute("document.inspect", &json!({})).unwrap();
    let found = document["features"]
        .as_array()
        .unwrap()
        .iter()
        .find(|f| f["name"] == "N7")
        .unwrap()
        .clone();
    (
        found["status"].as_str().unwrap_or("?").to_string(),
        found["error"].as_str().unwrap_or("").to_string(),
    )
}

/// The shell built, its body valid and the deep check clean.
fn builds(k: f64, turned: bool, thickness: f64) {
    let mut s = run(&script(k, turned, thickness));
    let (status, error) = shell(&mut s);
    assert_eq!(status, "ok", "k {k} turned {turned}, {thickness}: {error}");
    let check = s.execute("document.check", &json!({"deep": true})).unwrap();
    assert_eq!(
        check["ok"], true,
        "k {k} turned {turned}, {thickness}: {check}"
    );
}

/// At the design's own numbers, `main`'s said size is refused as too far
/// and what is said instead builds; scaled and turned, every thickness
/// about it either builds, meshed and checked deep, or is refused as too
/// far with a size that builds: never a shell the regeneration cannot
/// mesh.
#[test]
fn the_cones_shelled_where_their_curve_folds_are_refused_and_what_fits_builds() {
    for (k, turned) in [(1.0, false), (1.0, true), (1e-3, false), (10.0, true)] {
        builds(k, turned, 1100.0);
        for thickness in [1133.0, 1133.18, SAID_ON_MAIN, 1140.0] {
            let mut s = run(&script(k, turned, thickness));
            let (status, error) = shell(&mut s);
            println!("k {k} turned {turned}, {thickness}: {status}: {error}");
            if status == "ok" {
                assert!(
                    k != 1.0 || turned || thickness < SAID_ON_MAIN,
                    "the design's own {thickness} built"
                );
                builds(k, turned, thickness);
                continue;
            }
            assert!(
                error.contains("is too far") && !error.contains("cannot be meshed"),
                "k {k} turned {turned}, {thickness}: {error}"
            );
            let said = error
                .split("what fits is below ")
                .nth(1)
                .and_then(|rest| rest.split(' ').next())
                .and_then(|n| n.parse::<f64>().ok())
                .unwrap_or_else(|| panic!("k {k} turned {turned}, {thickness}: no size: {error}"));
            assert!(
                said < thickness * k && said > 1100.0 * k,
                "k {k} turned {turned}, {thickness}: {said} said"
            );
            // What is said to fit builds.
            builds(k, turned, said / k);
        }
    }
}
