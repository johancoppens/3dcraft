//! Random designs whose blend, built in place, handed its own invalid body
//! on as the kernel's error (*"a blend along a freeform edge produced an
//! invalid body: loop … is not a simple closed curve: it runs over itself
//! along edges … and …"*; the nightly run of 2026-11-30, 97 such refusals
//! in 48 750 designs; `docs/design/blends.md` › *A stretch of a face used
//! up exactly*), each as the fuzzer made it, with its own scale and
//! tolerance.
//!
//! Four build since 2026-12-01: the blend is exactly as wide as an arm of
//! its face (a profile on the fuzzer's grid, a size on the same grid), so
//! its border lies on the arm's far edge while the face goes on past the
//! arm. Each is held to the deep check and to its volume worked out by
//! hand from the profile (an L, its area times the height of the
//! extrusion) less what each blend takes (a prism over its section, a
//! right triangle or the corner left by a quarter circle, as long as its
//! edge: the blends run into a wall square to their edge at one end and
//! out through a face square to it at the other, and no two of them
//! overlap).
//!
//! Two are refused in the chamfer's own words: its cut at the end of the
//! edge would run over the other edges of the face there (a wall thinner
//! than the chamfer), and what fits is the size at which the cut reaches
//! them, worked out by hand.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::print_stdout
)]

use craft3d_engine::{Session, Workspace};
use serde_json::{Value, json};
use std::f64::consts::PI;

type Steps = Vec<(&'static str, Value)>;

/// The names of an extrusion's caps over a six-sided profile.
const START: &str = "F2:startCap(e7,e8,e9,e10,e11,e12)";
const END: &str = "F2:endCap(e7,e8,e9,e10,e11,e12)";

/// A document at the fuzzer's tolerance for the scale `k`, and the
/// six-sided profile `points` on `plane` at `offset`, extruded by
/// `distance`: the feature `F2`.
fn extruded(k: f64, plane: &str, offset: f64, points: [[f64; 2]; 6], distance: f64) -> Steps {
    vec![
        ("file.new", json!({"units": "mm", "tolerance": 1e-6 * k})),
        (
            "sketch.create",
            json!({"name": "S0", "offset": offset, "plane": plane}),
        ),
        (
            "sketch.polyline",
            json!({"closed": true, "points": points, "sketch": "S0"}),
        ),
        (
            "feature.extrude",
            json!({"distance": distance, "name": "N0", "sketch": "S0"}),
        ),
    ]
}

/// The steps run, the last through the deep check: the volume of the
/// document, or why it is not built and checked.
fn built_volume(steps: &Steps) -> Result<f64, String> {
    let mut s = Session::new(Workspace::unrestricted());
    for (id, params) in steps {
        let made = s.execute(id, params).unwrap();
        if made["status"] == "failed" {
            return Err(format!("{id}: {}", made["error"]));
        }
    }
    let check = s.execute("document.check", &json!({"deep": true})).unwrap();
    if check["ok"] != true {
        return Err(format!("the deep check: {check}"));
    }
    let measured = s
        .execute("document.measure", &json!({"inertia": false}))
        .unwrap();
    measured["volume"]
        .as_f64()
        .ok_or_else(|| format!("not measured: {measured}"))
}

/// The steps run, every one built but the last: what the last is refused
/// with.
fn refusal(steps: &Steps) -> String {
    let mut s = Session::new(Workspace::unrestricted());
    let (last, before) = steps.split_last().unwrap();
    for (id, params) in before {
        let made = s.execute(id, params).unwrap();
        assert_ne!(made["status"], "failed", "{id} {params}: {made}");
    }
    let made = s.execute(last.0, &last.1).unwrap();
    assert_eq!(made["status"], "failed", "{} built: {made}", last.0);
    made["error"].as_str().unwrap().to_string()
}

/// Built, deep-checked, and the volume `volume` to a part in a thousand
/// million.
#[track_caller]
fn holds(label: &str, steps: &Steps, volume: f64) {
    let got = built_volume(steps).unwrap_or_else(|why| panic!("{label}: {why}"));
    println!("{label}: {got} against {volume}");
    assert!(
        (got - volume).abs() <= 1e-9 * volume,
        "{label}: volume {got} is not {volume}"
    );
}

#[test]
fn seed_20794391_a_round_as_wide_as_the_arm_of_its_cap_is_built() {
    // An L in zx, its arm from z = 0 to 10000 between x = −10000 and
    // −5000 (5000 wide), 12500 long; the edge of the arm's inside wall
    // with the start cap rounded 5000: tangent to the cap along the arm's
    // outside edge. The L is 75e6; the round takes (1 − π/4) 5000² over
    // the wall's 5000.
    let mut steps = extruded(
        1e3,
        "zx",
        7500.0,
        [
            [0.0, -10000.0],
            [10000.0, -10000.0],
            [10000.0, -5000.0],
            [5000.0, -5000.0],
            [5000.0, 0.0],
            [0.0, 0.0],
        ],
        12500.0,
    );
    steps.push((
        "feature.fillet",
        json!({"chain": false, "edges": [["F2:side(e9)", START]], "name": "N1", "radius": 5000.0}),
    ));
    let volume = 75e6 * 12500.0 - (1.0 - PI / 4.0) * 25e6 * 5000.0;
    holds("20794391", &steps, volume);
}

#[test]
fn seed_20811657_a_chamfer_that_takes_an_arm_of_the_cap_and_the_whole_wall_is_built() {
    // An L in xy, its arm from x = −7.5 to 2.5 between y = 0 and 5 (5
    // wide), 5 tall; the edge of the arm's inside wall (7.5 long, 5 tall)
    // with the start cap chamfered 5 by 5: all of the wall, and the arm's
    // width of the cap. The L is 62.5; the chamfer takes the triangle
    // 12.5 over 7.5.
    let mut steps = extruded(
        1.0,
        "xy",
        0.0,
        [
            [-7.5, 0.0],
            [2.5, 0.0],
            [2.5, 5.0],
            [-5.0, 5.0],
            [-5.0, 10.0],
            [-7.5, 10.0],
        ],
        5.0,
    );
    steps.push((
        "feature.chamfer",
        json!({"chain": false, "distance": 5.0, "edges": [["F2:side(e9)", START]], "name": "N1"}),
    ));
    holds("20811657", &steps, 62.5 * 5.0 - 12.5 * 7.5);
}

#[test]
fn seed_20800834_a_round_along_an_arm_beside_a_round_of_its_corner_is_built() {
    // An L in zx, its arm from z = −10 to 0 between x = −2.5 and 0 (2.5
    // wide), 10 long. The edge of the arm's inside wall (7.5 long) with
    // the end cap rounded 2.5, tangent to the cap along the arm's outside
    // edge; and the upright at the L's outside corner (10 long) rounded
    // 2.5, whose cut on the cap ends where the first round's border does.
    // The L is 43.75; each round takes (1 − π/4) 2.5² over its edge, and
    // they share no more than a line.
    let mut steps = extruded(
        1.0,
        "zx",
        0.0,
        [
            [-10.0, -2.5],
            [0.0, -2.5],
            [0.0, 0.0],
            [-7.5, 0.0],
            [-7.5, 7.5],
            [-10.0, 7.5],
        ],
        10.0,
    );
    steps.push((
        "feature.fillet",
        json!({
            "chain": false,
            "edges": [["F2:side(e9)", END], ["F2:side(e7)", "F2:side(e12)"]],
            "name": "N1",
            "radius": 2.5,
        }),
    ));
    let volume = 43.75 * 10.0 - (1.0 - PI / 4.0) * 6.25 * (7.5 + 10.0);
    holds("20800834", &steps, volume);
}

#[test]
fn seed_20785459_two_rounds_of_half_its_width_along_an_arm_are_built() {
    // An L in zx, its arm from z = −10 to 0 between x = 0 and 2.5 (2.5
    // wide), 17.5 long. Both long edges of the arm on the start cap
    // rounded 1.25, half its width (the outside one 10 long, the inside
    // one 7.5): their borders meet along the arm's middle. And the arm's
    // end (2.5 long) on the end cap. The L is 43.75; each round takes
    // (1 − π/4) 1.25² over its edge.
    let mut steps = extruded(
        1.0,
        "zx",
        0.0,
        [
            [-10.0, 0.0],
            [0.0, 0.0],
            [0.0, 2.5],
            [-7.5, 2.5],
            [-7.5, 10.0],
            [-10.0, 10.0],
        ],
        17.5,
    );
    steps.push((
        "feature.fillet",
        json!({
            "chain": false,
            "edges": [["F2:side(e7)", START], ["F2:side(e8)", END], ["F2:side(e9)", START]],
            "name": "N1",
            "radius": 1.25,
        }),
    ));
    let volume = 43.75 * 17.5 - (1.0 - PI / 4.0) * 1.5625 * (10.0 + 2.5 + 7.5);
    holds("20785459", &steps, volume);
}

/// The size a too-large refusal says is the least that does not fit.
fn below(text: &str) -> Option<f64> {
    text.rsplit("below ")
        .next()?
        .strip_suffix(" mm")?
        .parse()
        .ok()
}

/// Refused as too large in the chamfer's words, with what fits at `limit`
/// to a part in ten thousand, and never as an invalid body.
#[track_caller]
fn too_large(label: &str, steps: &Steps, limit: f64) {
    let words = refusal(steps);
    println!("{label}: {words}");
    assert!(
        words.starts_with("size.distance: too large for edges.0 (between ")
            && !words.contains("invalid body"),
        "{label}: {words}"
    );
    let fits = below(&words).unwrap_or_else(|| panic!("{label}: no size said: {words}"));
    assert!(
        (fits - limit).abs() <= 1e-4 * limit,
        "{label}: {fits} is not {limit}: {words}"
    );
}

#[test]
fn seed_20802329_a_chamfer_wider_than_a_shell_s_wall_at_its_rim_is_too_large() {
    // A block 5 × 15 × 20 shelled 0.625 thick with two faces open, a
    // cylinder joined to it; an outside edge between two of its walls
    // chamfered 2.5. At the open end the walls' rim is 0.625 wide: the
    // cut across the corner of the rim, from d along one wall to d along
    // the other, reaches the rim's inside corner at d = 2 × 0.625.
    let steps: Steps = vec![
        ("file.new", json!({"units": "mm", "tolerance": 1e-6})),
        (
            "feature.block",
            json!({"angle": "0 deg", "axis": [0.0, 0.0, 1.0], "name": "N0",
                   "position": [0.0, 2.5, 7.5], "size": [5.0, 15.0, 20.0]}),
        ),
        (
            "feature.shell",
            json!({"name": "N1", "open": ["F1:face(5)", "F1:face(3)"], "source": "N0",
                   "thickness": 0.625}),
        ),
        (
            "sketch.create",
            json!({"name": "S2", "offset": 5.0, "plane": "yz"}),
        ),
        (
            "sketch.circle",
            json!({"center": [-5.0, -2.5], "radius": 2.5, "sketch": "S2"}),
        ),
        (
            "feature.extrude",
            json!({"distance": -12.5, "join": "N1", "name": "N2", "sketch": "S2"}),
        ),
        (
            "feature.chamfer",
            json!({"chain": false, "distance": 2.5,
                   "edges": [["F5:copy(0)/F1:face(1)", "F5:copy(0)/F1:face(4)"]], "name": "N3"}),
        ),
    ];
    too_large("20802329", &steps, 1.25);
}

#[test]
fn seed_20815711_a_chamfer_wider_than_the_rim_of_a_shell_is_too_large() {
    // A block shelled 0.0003125 thick with two faces open (the scale
    // 1e-3, the tolerance 1e-9); the inside edge of the rim at an open
    // face chamfered 0.005. The rim is as wide as the wall is thick: the
    // cut line on it would lie past its outside edge from 0.0003125 on.
    let steps: Steps = vec![
        ("file.new", json!({"units": "mm", "tolerance": 1e-9})),
        (
            "feature.block",
            json!({"angle": "0 deg", "axis": [0.0, 0.0, 1.0], "name": "N0",
                   "position": [0.0075, 0.0025, 0.0025], "size": [0.0125, 0.0175, 0.0025]}),
        ),
        (
            "feature.shell",
            json!({"name": "N1", "open": ["F1:face(2)", "F1:face(4)"], "source": "N0",
                   "thickness": 0.0003125}),
        ),
        (
            "feature.chamfer",
            json!({"chain": false, "distance": 0.005,
                   "edges": [["F2:copy(0)/F1:face(4)", "F2:copy(1)/F1:face(3)"]], "name": "N3"}),
        ),
    ];
    too_large("20815711", &steps, 0.0003125);
}
