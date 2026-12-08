//! The review's ring with a ridge against a block, through the commands
//! (docs/design/booleans.md › *A band within the tolerance hid the
//! crossings beside it*; the kernel's family in its
//! `boolean_coincident_band.rs`): a sketch on yz with the profile, its top
//! a quadratic spline that lies 0.3 tolerances above z = 1 over a band
//! with a ridge and a hump beside it, turned about z; a square on xy one
//! up, extruded one; `feature.boolean`. On `main` 9a803381 and on 0.3.1
//! the differences were the operands unchanged, status ok and the deep
//! check clean: a user got the wrong body. Now the crossings beside the
//! band are imprinted: the differences and the union are built at their
//! closed forms (integrated over the spline's pieces, split at its roots,
//! in the kernel's test), and the intersection, thinner than the
//! tolerance over the band, fails in the words of zero thickness.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;

use common::plain::{run, session};
use craft3d_engine::Session;
use serde_json::{Value, json};

/// The spline's inner control points (radius, height above z = 1); its
/// ends are the profile's corners (10.5, 0.99) and (8.5, 0.99).
const INNER: [[f64; 2]; 9] = [
    [10.06, -0.01],
    [10.0, 0.01],
    [9.96, 3e-7],
    [9.90, 3e-7],
    [9.50, 3e-7],
    [9.12, 3e-7],
    [9.06, 3e-7],
    [9.02, 0.02],
    [8.98, -0.02],
];

/// The ring's volume, the part of it above z = 1 (`crates/kernel/tests/
/// boolean_coincident_band.rs`, the band 3e-7).
const RING: f64 = 118.868012802;
const ABOVE: f64 = 0.051108139;
const BLOCK: f64 = 484.0;

/// A new document at scale `k` with the bodies "Ring" and "Block".
fn operands(s: &mut Session, k: f64) {
    run(s, "file.new", json!({"units": "mm", "tolerance": 1e-6 * k}));
    run(s, "sketch.create", json!({"plane": "yz", "name": "S"}));
    let path = run(
        s,
        "sketch.path",
        json!({"sketch": "S", "start": [8.5 * k, 0.99 * k], "segments": [
            {"line": [8.5 * k, 0.0]}, {"line": [10.5 * k, 0.0]}, {"line": [10.5 * k, 0.99 * k]}]}),
    );
    let points = &path["points"];
    let mut control = vec![points[3].clone()];
    control.extend(INNER.iter().map(|p| json!([p[0] * k, (1.0 + p[1]) * k])));
    control.push(points[0].clone());
    run(
        s,
        "sketch.spline",
        json!({"sketch": "S", "control": control, "degree": 2}),
    );
    let axis = run(
        s,
        "sketch.line",
        json!({"sketch": "S", "from": [0.0, 0.0], "to": [0.0, k], "construction": true}),
    );
    let ring = run(
        s,
        "feature.revolve",
        json!({"sketch": "S", "axis": axis["entity"], "name": "Ring"}),
    );
    assert_eq!(ring["status"], "ok", "{ring}");
    run(
        s,
        "sketch.create",
        json!({"plane": "xy", "name": "B", "offset": k}),
    );
    run(
        s,
        "sketch.path",
        json!({"sketch": "B", "start": [-11.0 * k, -11.0 * k], "closed": true, "segments": [
            {"line": [11.0 * k, -11.0 * k]}, {"line": [11.0 * k, 11.0 * k]}, {"line": [-11.0 * k, 11.0 * k]}]}),
    );
    let block = run(
        s,
        "feature.extrude",
        json!({"sketch": "B", "distance": k, "name": "Block"}),
    );
    assert_eq!(block["status"], "ok", "{block}");
}

fn body(s: &mut Session, name: &str) -> Value {
    let document = run(s, "document.inspect", json!({}));
    document["bodies"]
        .as_array()
        .unwrap()
        .iter()
        .find(|b| b["name"] == name)
        .unwrap_or_else(|| panic!("no body {name} in {document}"))
        .clone()
}

#[test]
fn the_ring_with_a_ridge_and_the_block_through_the_commands() {
    for k in [1e-3, 1.0, 1e3] {
        // The allowance: the volume within the tolerance of the faces in
        // contact, the band's area times its gap, far below this.
        let close = |found: &Value, expected: f64| {
            let v = found["volume"].as_f64().unwrap();
            let k3 = k * k * k;
            assert!(
                (v - expected * k3).abs() <= 1e-6 * expected * k3,
                "volume {v}, expected {} at {k}",
                expected * k3
            );
        };
        for (op, target, tool, expected) in [
            ("subtract", "Ring", "Block", RING - ABOVE),
            ("subtract", "Block", "Ring", BLOCK - ABOVE),
            ("union", "Ring", "Block", RING + BLOCK - ABOVE),
        ] {
            let mut s = session();
            operands(&mut s, k);
            let r = run(
                &mut s,
                "feature.boolean",
                json!({"op": op, "target": target, "tool": tool, "name": "R"}),
            );
            assert_eq!(r["status"], "ok", "{target} {op} {tool} at {k}: {r}");
            let found = body(&mut s, "R");
            assert_eq!(found["valid"], true, "{found}");
            close(&found, expected);
            let check = run(&mut s, "document.check", json!({"deep": true}));
            assert_eq!(check["ok"], true, "{check}");
            assert_eq!(check["problems"], json!([]), "{check}");
        }
        let mut s = session();
        operands(&mut s, k);
        let r = run(
            &mut s,
            "feature.boolean",
            json!({"op": "intersect", "target": "Ring", "tool": "Block", "name": "R"}),
        );
        assert_eq!(r["status"], "failed", "{r}");
        let error = r["error"].as_str().unwrap();
        assert!(
            error.contains("the result would have zero thickness"),
            "at {k}: {error}"
        );
    }
}
