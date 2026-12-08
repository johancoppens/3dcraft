//! Random design 307 (`cargo xtask fuzz --from 0`) through its commands: a
//! torus joined to a rod that cuts its tube and to an extrusion that dents
//! it, the union mirrored.
//!
//! On `main` until 2026-12-08, and in 0.3.1, the mirror image could not be
//! meshed at any tolerance: *"face 8 cannot be tessellated: its loops do
//! not bound a region: the boundary crosses itself in parameter space"*,
//! so the deep check could not search it for self-intersections (the
//! fuzz's verdict: wrong), and it could not be exported. The body itself
//! was right. A mirror turns a torus's parameter around the tube round
//! (`craft3d_geom::MirrorRule::NegatesV`), and there the rod's hole came to
//! lie under the far end of the dent's loop, which spans 351° of the tube
//! past the end of the parameter's range: the tessellator opened the face
//! along a circle through that loop (`crates/tess/src/face.rs`,
//! `clear_of`; the face built by hand: `crates/tess/tests/
//! torus_hole_past_the_seam.rs`).
//!
//! Held to here, at scales 1e-3, 1 and 1e3 (the document's tolerance a
//! millionth of the scale) and with the union turned before the mirror:
//! the deep check passes, and the mirror image has the union's volume and
//! area.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::print_stdout
)]

use craft3d_engine::{Session, Workspace};
use serde_json::{Value, json};

/// The design at scale `s` (its numbers were at 1000), the union turned
/// by `turn` degrees about an oblique axis before it is mirrored.
fn steps(s: f64, turn: f64) -> Vec<(&'static str, Value)> {
    let k = s / 1000.0;
    let mut steps = vec![
        ("file.new", json!({"units": "mm", "tolerance": 1e-6 * s})),
        (
            "feature.torus",
            json!({"name": "N0", "axis": [0, -1, 0], "major": 12500.0 * k, "minor": 5000.0 * k,
                   "position": [-10000.0 * k, 7500.0 * k, -7500.0 * k]}),
        ),
        (
            "feature.cylinder",
            json!({"name": "N1", "axis": [0, 0, 1], "height": 15000.0 * k, "radius": 2500.0 * k,
                   "position": [-27475.197174343335 * k, 12500.0 * k, -24993.79819466042 * k]}),
        ),
        (
            "sketch.create",
            json!({"name": "S2", "plane": "xy", "offset": 0.0}),
        ),
        (
            "sketch.circle",
            json!({"sketch": "S2", "center": [-2500.0 * k, 5000.0 * k], "radius": 7500.0 * k}),
        ),
        (
            "feature.extrude",
            json!({"name": "N2", "sketch": "S2", "distance": 15000.0 * k}),
        ),
        (
            "feature.boolean",
            json!({"name": "N3", "op": "union", "target": "N1", "tool": "N0"}),
        ),
        (
            "feature.boolean",
            json!({"name": "N4", "op": "union", "target": "N2", "tool": "N3"}),
        ),
    ];
    let source = if turn == 0.0 {
        "N4"
    } else {
        steps.push((
            "feature.transform",
            json!({"name": "T4", "source": "N4", "angle": format!("{turn} deg"),
                   "axis": [1, 2, 3], "pivot": [-5000.0 * k, 0, 0], "keep": true}),
        ));
        "T4"
    };
    steps.push((
        "feature.mirror",
        json!({"name": "N5", "source": source, "normal": [0, 0, 1],
               "point": [-5000.0 * k, 10000.0 * k, 0], "keep": true}),
    ));
    steps
}

/// The volume and area of the bodies of `features`, or why a step failed
/// or the deep check did not pass.
fn built(steps: &[(&str, Value)], features: &[&str]) -> Result<Vec<(f64, f64)>, String> {
    let mut s = Session::new(Workspace::unrestricted());
    for (id, params) in steps {
        let made = s
            .execute(id, params)
            .map_err(|e| format!("{id}: {}", e.message()))?;
        if made["status"] == "failed" {
            return Err(format!("{id}: {}", made["error"]));
        }
    }
    let check = s.execute("document.check", &json!({"deep": true})).unwrap();
    if check["ok"] != true {
        return Err(format!("the deep check: {}", check["problems"]));
    }
    let mut out = Vec::new();
    for feature in features {
        let m = s
            .execute(
                "document.measure",
                &json!({"feature": feature, "inertia": false}),
            )
            .unwrap();
        match (m["volume"].as_f64(), m["area"].as_f64()) {
            (Some(volume), Some(area)) => out.push((volume, area)),
            _ => return Err(format!("{feature} not measured: {m}")),
        }
    }
    Ok(out)
}

#[test]
fn the_mirrored_union_is_checked_and_has_the_unions_volume_and_area() {
    let mut wrong = Vec::new();
    for s in [1e-3, 1.0, 1e3] {
        for turn in [0.0, 37.0] {
            let got = built(&steps(s, turn), &["N4", "N5"]);
            println!("307 s={s:e} turn {turn}: {got:?}");
            let measures = match got {
                Ok(measures) => measures,
                Err(why) => {
                    wrong.push(format!("s={s:e} turn {turn}: {why}"));
                    continue;
                }
            };
            let [(v4, a4), (v5, a5)] = measures.as_slice() else {
                wrong.push(format!("s={s:e} turn {turn}: {measures:?}"));
                continue;
            };
            // The same body seen in a mirror: its volume within the
            // tolerance times its area, its area within a ten-millionth
            // (the measure integrates over the faces' parameters, which
            // the mirror turns round: they agreed to 3e-9 of each).
            if (v4 - v5).abs() > 1e-6 * s * a4 || (a4 - a5).abs() > 1e-7 * a4 {
                wrong.push(format!(
                    "s={s:e} turn {turn}: volume {v5:e} vs {v4:e}, area {a5:e} vs {a4:e}"
                ));
            }
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}
