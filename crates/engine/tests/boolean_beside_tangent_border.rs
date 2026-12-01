//! Random designs 20787031 and 20812206 of `main`'s Heavy 46334163526
//! through their commands: a fillet's face against a face of another body
//! that lies on the face the fillet rounds, the two tangent along the
//! fillet's border (docs/design/booleans.md › *A seed beside a border of
//! tangency*). Beside that border the march's `f` is rounding, seeds fell
//! there, and the booleans were refused, *"an intersection curve could
//! not be fitted within the tolerance"*. The kernel's reduction, with the
//! meeting held to both surfaces, is
//! `crates/kernel/tests/boolean_beside_tangent_border.rs`.
//!
//! - 20787031: a ring about x less a torus, its outer cylinder filleted to
//!   the torus by 1.25 (`N3`), and its mirror image in the plane
//!   y = −2.25e-10 (`N6`), which is `N3` moved 4.5e-10 along y (`N3` is
//!   symmetric in y = 0). `N6 − N3` and `N3 − N6` leave nothing; the union
//!   and the intersection are `N3`, to the tolerance times the area.
//! - 20812206: a torus `N0`, the cylinder `N1` less it (`N2`) filleted
//!   along its edges on the torus's face and on its start cap (`N4`), and
//!   `N0 ∪ N4` (groups 5 and 7 of the design). `N4` is `N2` less what the
//!   fillet takes off or with what it adds inside the torus, so the union
//!   is the torus's closed form and `N4`, or the torus and `N2`.
//!
//! Each at the design's scale and at 1e3 times it (the tolerance a
//! millionth of the scale), each body passing the deep check.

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

/// The ring of 20787031 at scale `k`, filleted (`N3`), and its mirror
/// image (`N6`).
fn ring(k: f64) -> Vec<(&'static str, Value)> {
    vec![
        ("file.new", json!({"units": "mm", "tolerance": 1e-6 * k})),
        (
            "sketch.create",
            json!({"name": "S0", "offset": 0.0, "plane": "zx"}),
        ),
        (
            "sketch.polyline",
            json!({"closed": true, "points": [[5.0 * k, -10.0 * k], [10.0 * k, -10.0 * k], [10.0 * k, 7.5 * k], [5.0 * k, 7.5 * k]], "sketch": "S0"}),
        ),
        (
            "feature.revolve",
            json!({"angle": "360 deg", "axis": "y", "name": "N0", "sketch": "S0"}),
        ),
        (
            "sketch.create",
            json!({"name": "S2", "offset": -10.0 * k, "plane": "yz"}),
        ),
        (
            "sketch.circle",
            json!({"center": [12.5 * k, 5.0 * k], "radius": 7.5 * k, "sketch": "S2"}),
        ),
        (
            "feature.revolve",
            json!({"angle": "360 deg", "axis": "y", "cut": "N0", "name": "N2", "sketch": "S2"}),
        ),
        (
            "feature.fillet",
            json!({"chain": false, "edges": [["F5:copy(0)/F2:side(e6)", "F5:copy(1)/F4:side(e2)"]], "name": "N3", "radius": 1.25 * k}),
        ),
        (
            "feature.mirror",
            json!({"keep": true, "name": "N6", "normal": [0.0, 1.0, 0.0], "point": [-1.2500000000000013 * k, -2.2529444976271407e-10 * k, 0.0], "source": "N3"}),
        ),
    ]
}

/// The torus and the cylinder less it of 20812206 at scale `k` (the
/// design's is 1e-3), and the fillet ([`fillet`]).
fn torus_and_cylinder(k: f64) -> Vec<(&'static str, Value)> {
    vec![
        ("file.new", json!({"units": "mm", "tolerance": 1e-6 * k})),
        (
            "feature.torus",
            json!({"angle": "45 deg", "axis": [0.0, 0.0, 1.0], "major": 10.0 * k, "minor": 7.5 * k, "name": "N0", "position": [5.0 * k, 1.25 * k, -7.5 * k]}),
        ),
        (
            "sketch.create",
            json!({"name": "S1", "offset": -7.5 * k, "plane": "zx"}),
        ),
        (
            "sketch.circle",
            json!({"center": [-5.0 * k, -5.0 * k], "radius": 7.5 * k, "sketch": "S1"}),
        ),
        (
            "feature.extrude",
            json!({"distance": 7.5 * k, "name": "N1", "sketch": "S1"}),
        ),
        (
            "feature.boolean",
            json!({"keepTool": true, "name": "N2", "op": "subtract", "target": "N1", "tool": "N0"}),
        ),
    ]
}

/// `N2` filleted along its edges on the torus's face and its start cap.
fn fillet(k: f64) -> Vec<(&'static str, Value)> {
    vec![(
        "feature.fillet",
        json!({"chain": true, "edges": [["F4:copy(0)/F3:startCap(e2)", "F4:copy(1)/F1:face(0)"], ["F4:copy(0)/F3:side(e2)", "F4:copy(0)/F3:endCap(e2)"]], "name": "N4", "radius": 1.25 * k}),
    )]
}

/// Runs the steps; a step refused is a failure of the test.
fn built(label: &str, steps: Vec<(&'static str, Value)>) -> Session {
    let mut s = Session::new(Workspace::unrestricted());
    for (id, params) in steps {
        let made = s.execute(id, &params).unwrap();
        assert!(
            made["status"] != "failed",
            "{label}: {id} refused: {}",
            made["error"]
        );
    }
    s
}

/// The volume and area of a feature's body.
fn measure(s: &mut Session, feature: &str) -> (f64, f64) {
    let m = s
        .execute("document.measure", &json!({"feature": feature}))
        .unwrap();
    (m["volume"].as_f64().unwrap(), m["area"].as_f64().unwrap())
}

/// What is wrong with the boolean `op` of `target` and `tool` made in `s`:
/// refused where it should be answered, built where it should leave
/// nothing (`expected` `None`), the deep check failed, or a volume
/// further from `expected` than the tolerance (`tol`) times its area.
fn wrong(
    label: &str,
    s: &mut Session,
    (op, target, tool): (&str, &str, &str),
    tol: f64,
    expected: Option<f64>,
) -> Option<String> {
    let made = s
        .execute(
            "feature.boolean",
            &json!({"keepTool": true, "name": "R", "op": op, "target": target, "tool": tool}),
        )
        .unwrap();
    let error = made["error"].as_str().unwrap_or("").to_string();
    match (made["status"] == "failed", expected) {
        (true, None) if error.contains("leaves nothing") => {
            println!("{label}: nothing, as expected");
            return None;
        }
        (true, _) => return Some(format!("{label}: refused: {error}")),
        (false, None) => return Some(format!("{label}: built where it leaves nothing")),
        (false, Some(_)) => {}
    }
    let check = s
        .execute("document.check", &json!({"deep": true, "feature": "R"}))
        .unwrap();
    if check["ok"] != true {
        return Some(format!("{label}: the deep check failed: {check}"));
    }
    let (volume, area) = measure(s, "R");
    let expected = expected.unwrap_or(0.0);
    let allowed = tol * area;
    println!("{label}: volume {volume:.12e} against {expected:.12e}, allowed {allowed:.1e}");
    ((volume - expected).abs() > allowed)
        .then(|| format!("{label}: volume {volume} where {expected} is expected"))
}

#[test]
fn a_ring_less_its_mirror_image_a_hair_away_leaves_nothing() {
    let mut found = Vec::new();
    for k in [1.0, 1e3] {
        let tol = 1e-6 * k;
        let mut volume = None;
        for (op, target, tool, nothing) in [
            ("subtract", "N6", "N3", true),
            ("subtract", "N3", "N6", true),
            ("union", "N6", "N3", false),
            ("intersect", "N6", "N3", false),
        ] {
            let label = format!("20787031 k={k} {target} {op} {tool}");
            let mut s = built(&label, ring(k));
            let whole = *volume.get_or_insert_with(|| measure(&mut s, "N3").0);
            let expected = (!nothing).then_some(whole);
            found.extend(wrong(&label, &mut s, (op, target, tool), tol, expected));
        }
    }
    assert!(found.is_empty(), "{}", found.join("\n"));
}

#[test]
fn a_torus_and_a_cylinder_it_bites_filleted_on_its_face_are_united() {
    let mut found = Vec::new();
    for k in [1e-3, 1.0] {
        let tol = 1e-6 * k;
        let label = format!("20812206 k={k} N0 union N4");
        let mut s = built(&label, torus_and_cylinder(k));
        let (bitten, _) = measure(&mut s, "N2");
        for (id, params) in fillet(k) {
            let made = s.execute(id, &params).unwrap();
            assert!(
                made["status"] != "failed",
                "{label}: {id} refused: {}",
                made["error"]
            );
        }
        let torus = 2.0 * PI * PI * 10.0 * 7.5 * 7.5 * k * k * k;
        let (round, _) = measure(&mut s, "N4");
        // The fillet takes material off `N2` (they touch along its border)
        // or adds it inside the torus.
        let union = if round <= bitten {
            torus + round
        } else {
            torus + bitten
        };
        println!("{label}: N2 {bitten:.12e}, N4 {round:.12e}");
        found.extend(wrong(
            &label,
            &mut s,
            ("union", "N0", "N4"),
            tol,
            Some(union),
        ));
    }
    assert!(found.is_empty(), "{}", found.join("\n"));
}
