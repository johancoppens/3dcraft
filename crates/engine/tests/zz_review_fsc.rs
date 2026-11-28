//! Review probes for `check/face-self-cross` through the commands (never
//! merged): run the same on the branch's head and on its base, compared
//! by hand. Nothing here asserts; every probe prints a line starting
//! `REVIEW`. The construction helpers are copied from
//! `face_op_freeform_known.rs`, the same on both commits.

#![allow(warnings, clippy::all)]
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;

use common::plain::{new_document, run, session};
use craft3d_engine::Session;
use serde_json::{Value, json};

const T: f64 = 1e-6;

/// A body of a session by name, if there is one.
fn the_body(s: &mut Session, name: &str) -> Option<Value> {
    let document = run(s, "document.inspect", json!({}));
    document["bodies"]
        .as_array()?
        .iter()
        .find(|b| b["name"] == name)
        .cloned()
}

/// A block 30 x 30, its bottom at `bottom` and its top at 20, about the z
/// axis, with a bowl turned about it taken out from the top (a spline
/// from the pole at 10 up to the rim): the body `Bowled`.
fn bowled(bottom: f64) -> Session {
    let mut s = session();
    new_document(&mut s, 1.0);
    run(
        &mut s,
        "feature.block",
        json!({"size": [30.0, 30.0, 20.0 - bottom], "position": [-15.0, -15.0, bottom], "name": "Block"}),
    );
    run(
        &mut s,
        "sketch.create",
        json!({"plane": "yz", "name": "Bowl"}),
    );
    run(
        &mut s,
        "sketch.polyline",
        json!({"sketch": "Bowl", "points": [[9.0, 40.0], [0.0, 40.0], [0.0, 10.0]]}),
    );
    run(
        &mut s,
        "sketch.spline",
        json!({"sketch": "Bowl", "control": [[0.0, 10.0], [5.0, 10.0], [9.0, 22.0], [9.0, 40.0]]}),
    );
    run(
        &mut s,
        "feature.revolve",
        json!({"sketch": "Bowl", "axis": "y", "name": "Plug"}),
    );
    run(
        &mut s,
        "feature.boolean",
        json!({"op": "subtract", "target": "Block", "tool": "Plug", "name": "Bowled"}),
    );
    s
}

/// A spline over x from 30 to 0 (clamped, uniform knots), the top of the
/// prism under the arm.
const BUMP: [[f64; 2]; 6] = [
    [30.0, 20.0],
    [24.0, 19.0],
    [18.0, 25.0],
    [12.0, 23.0],
    [6.0, 18.0],
    [0.0, 20.0],
];

/// The clamped uniform cubic B-spline of `ctrl` at `t` in [0, 1].
fn uniform_cubic(ctrl: &[[f64; 2]], t: f64) -> [f64; 2] {
    let n = ctrl.len();
    let spans = n - 3;
    let mut knots = vec![0.0; 4];
    knots.extend((1..spans).map(|i| i as f64 / spans as f64));
    knots.extend([1.0; 4]);
    let mut span = 3;
    while span + 1 < n && knots[span + 1] <= t {
        span += 1;
    }
    let mut d: Vec<[f64; 2]> = (0..=3).map(|j| ctrl[j + span - 3]).collect();
    for r in 1..=3 {
        for j in (r..=3).rev() {
            let i = j + span - 3;
            let den = knots[i + 4 - r] - knots[i];
            let a = if den == 0.0 {
                0.0
            } else {
                (t - knots[i]) / den
            };
            d[j] = [
                (1.0 - a) * d[j - 1][0] + a * d[j][0],
                (1.0 - a) * d[j - 1][1] + a * d[j][1],
            ];
        }
    }
    d[3]
}

/// The bump's highest point.
fn bump_peak() -> [f64; 2] {
    (0..=20000)
        .map(|i| uniform_cubic(&BUMP, f64::from(i) / 20000.0))
        .max_by(|a, b| a[1].total_cmp(&b[1]))
        .unwrap()
}

/// The control points of a spline underside of the arm, 3 over the bump's
/// peak and dipping 1.5 over it.
fn ceiling() -> Vec<[f64; 2]> {
    let [xp, yp] = bump_peak();
    let top = yp + 3.0;
    vec![
        [35.0, top],
        [32.0, top],
        [xp + 3.0, top - 1.2],
        [xp, top - 1.5],
        [xp - 3.0, top - 1.2],
        [6.0, top],
        [2.0, top],
    ]
}

/// The height of the clamped uniform cubic of `ctrl` (x falling along it)
/// at `x`.
fn graph_at(ctrl: &[[f64; 2]], x: f64) -> f64 {
    let (mut lo, mut hi) = (0.0_f64, 1.0_f64);
    for _ in 0..200 {
        let m = 0.5 * (lo + hi);
        if uniform_cubic(ctrl, m)[0] > x {
            lo = m;
        } else {
            hi = m;
        }
    }
    uniform_cubic(ctrl, 0.5 * (lo + hi))[1]
}

/// A prism 30 long under the spline top `BUMP` lifted by `lift`, a tower
/// at x 30, and an arm from the tower over the bump, 2 over its peak: a
/// flat block, or (`spline_arm`) one whose underside is [`ceiling`]. The
/// body `Armed`, and the name of the bump's face.
fn under_arm(lift: f64, spline_arm: bool) -> (Session, String) {
    let arm = bump_peak()[1] + 2.0;
    let mut s = session();
    new_document(&mut s, 1.0);
    run(
        &mut s,
        "sketch.create",
        json!({"plane": "xy", "name": "Bump"}),
    );
    run(
        &mut s,
        "sketch.polyline",
        json!({"sketch": "Bump", "points": [[0.0, 20.0 + lift], [0.0, 0.0], [30.0, 0.0], [30.0, 20.0 + lift]]}),
    );
    let lifted: Vec<[f64; 2]> = BUMP.iter().map(|p| [p[0], p[1] + lift]).collect();
    let spline = run(
        &mut s,
        "sketch.spline",
        json!({"sketch": "Bump", "control": lifted}),
    );
    let entity = spline["entity"].as_str().unwrap_or("e?").to_string();
    run(
        &mut s,
        "feature.extrude",
        json!({"sketch": "Bump", "distance": 30.0, "name": "Prism"}),
    );
    run(
        &mut s,
        "feature.block",
        json!({"size": [5.0, arm + 4.0, 20.0], "position": [30.0, 0.0, 5.0], "name": "Tower"}),
    );
    if spline_arm {
        let c = ceiling();
        let top = c[0][1];
        run(
            &mut s,
            "sketch.create",
            json!({"plane": "xy", "offset": 5.0, "name": "Ceiling"}),
        );
        run(
            &mut s,
            "sketch.polyline",
            json!({"sketch": "Ceiling", "points": [[2.0, top], [2.0, top + 3.0], [35.0, top + 3.0], [35.0, top]]}),
        );
        run(
            &mut s,
            "sketch.spline",
            json!({"sketch": "Ceiling", "control": c}),
        );
        run(
            &mut s,
            "feature.extrude",
            json!({"sketch": "Ceiling", "distance": 20.0, "name": "Arm"}),
        );
    } else {
        run(
            &mut s,
            "feature.block",
            json!({"size": [33.0, 3.0, 20.0], "position": [2.0, arm, 5.0], "name": "Arm"}),
        );
    }
    run(
        &mut s,
        "feature.boolean",
        json!({"op": "union", "target": "Prism", "tool": "Tower", "name": "Towered"}),
    );
    run(
        &mut s,
        "feature.boolean",
        json!({"op": "union", "target": "Towered", "tool": "Arm", "name": "Armed"}),
    );
    let names: Vec<String> = the_body(&mut s, "Armed")
        .and_then(|b| b["faceNames"].as_array().cloned())
        .unwrap_or_default()
        .iter()
        .filter_map(|n| n.as_str().map(str::to_string))
        .collect();
    let face = names
        .iter()
        .find(|n| n.ends_with(&format!("F2:side({entity})")))
        .cloned()
        .unwrap_or_else(|| format!("no face for {entity} in {names:?}"));
    (s, face)
}

/// How far the bump has to rise to touch the spline arm (1.6).
fn gap_to_spline_arm() -> f64 {
    let c = ceiling();
    (0..=20000)
        .map(|i| uniform_cubic(&BUMP, f64::from(i) / 20000.0))
        .filter(|p| p[0] > 3.0 && p[0] < 30.0)
        .map(|p| graph_at(&c, p[0]) - p[1])
        .fold(f64::MAX, f64::min)
}

/// What a move gave: the status and error, the deep check, the volume.
fn line(s: &mut Session, made: &Value) -> String {
    let check = run(s, "document.check", json!({"deep": true}));
    let volume = the_body(s, "Moved").and_then(|b| b["volume"].as_f64());
    format!(
        "status {} ({}), deep check {}, volume {volume:?}",
        made["status"],
        made["error"].as_str().unwrap_or(""),
        check["ok"]
    )
}

/// The depths past the other face, in model units.
fn depths() -> Vec<f64> {
    vec![
        -1e-2,
        -10.0 * T,
        -3.0 * T,
        0.0,
        T,
        2.0 * T,
        3.0 * T,
        5.0 * T,
        10.0 * T,
        30.0 * T,
        100.0 * T,
        1e-3,
    ]
}

/// A freeform pair a few tolerances in: the bottom past the pole of the
/// turned spline bowl (at 10), the spline bump into the flat arm (2 over
/// its peak) and into the spline arm (`gap_to_spline_arm` over it). Past
/// the limit no body that keeps every face is right.
#[test]
fn review_a_face_a_few_tolerances_into_a_freeform_face() {
    for d in depths() {
        let mut s = bowled(0.0);
        let made = run(
            &mut s,
            "feature.moveFace",
            json!({"faces": ["F4:copy(0)/F1:face(0)"], "translate": [0.0, 0.0, 10.0 + d], "name": "Moved"}),
        );
        let said = line(&mut s, &made);
        let direct = the_body(&mut bowled(10.0 + d), "Bowled").and_then(|b| b["volume"].as_f64());
        println!(
            "REVIEW bowl {:+.1} tol past the pole: {said}; boolean {direct:?}",
            d / T
        );
    }
    let gap = gap_to_spline_arm();
    println!("REVIEW the spline arm's gap {gap}");
    for (spline_arm, limit) in [(false, 2.0), (true, gap)] {
        for d in depths() {
            let (mut s, face) = under_arm(0.0, spline_arm);
            let made = run(
                &mut s,
                "feature.moveFace",
                json!({"faces": [face], "translate": [0.0, limit + d, 0.0], "name": "Moved"}),
            );
            let said = line(&mut s, &made);
            let direct = the_body(&mut under_arm(limit + d, spline_arm).0, "Armed")
                .and_then(|b| b["volume"].as_f64());
            println!(
                "REVIEW arm spline {spline_arm} {:+.1} tol past: {said}; boolean {direct:?}",
                d / T
            );
        }
    }
}

/// A disk of radius 2n + 5 and height 10 about z, turned from a comb:
/// `n` ring grooves 1 wide and 3 deep, 2 apart, from radius 3 out. Its
/// faces' boxes nest (every ring's box holds the rings inside it), and
/// none shares a vertex with a face of another groove: a closed shell asks
/// every face of the hollow against all of those.
fn grooved(n: usize) -> Session {
    let mut s = session();
    new_document(&mut s, 1.0);
    run(
        &mut s,
        "sketch.create",
        json!({"plane": "yz", "name": "Comb"}),
    );
    let outer = 2.0 * n as f64 + 5.0;
    let mut points = vec![[0.0, 0.0], [outer, 0.0], [outer, 10.0]];
    for i in (0..n).rev() {
        let r = 3.0 + 2.0 * i as f64;
        points.extend([[r + 1.0, 10.0], [r + 1.0, 7.0], [r, 7.0], [r, 10.0]]);
    }
    points.push([0.0, 10.0]);
    run(
        &mut s,
        "sketch.polyline",
        json!({"sketch": "Comb", "points": points, "closed": true}),
    );
    run(
        &mut s,
        "feature.revolve",
        json!({"sketch": "Comb", "axis": "y", "name": "Disk"}),
    );
    s
}

#[test]
fn review_a_shell_of_a_disk_with_many_ring_grooves() {
    for n in [10, 30, 60] {
        let mut s = grooved(n);
        let disk = the_body(&mut s, "Disk");
        let faces = disk
            .as_ref()
            .and_then(|b| b["faceNames"].as_array().map(Vec::len));
        let volume = disk.as_ref().and_then(|b| b["volume"].as_f64());
        for thickness in [0.3, 0.45] {
            let mut s = grooved(n);
            let clock = std::time::Instant::now();
            let made = run(
                &mut s,
                "feature.shell",
                json!({"source": "Disk", "thickness": thickness, "name": "Hollow"}),
            );
            let ms = clock.elapsed().as_secs_f64() * 1e3;
            let shelled = the_body(&mut s, "Hollow").and_then(|b| b["volume"].as_f64());
            println!(
                "REVIEW grooved n {n} ({faces:?} faces, volume {volume:?}) shell {thickness}: status {} ({}), volume {shelled:?}, {ms:.0} ms",
                made["status"],
                made["error"].as_str().unwrap_or("")
            );
        }
    }
}
