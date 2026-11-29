//! A fillet beside a bead on a revolved spline wall, through the commands
//! (docs/design/blends.md › *A fillet beside a bead on a revolved wall*):
//! the review's walls w68g (a groove) and w68r (a ridge) of 2026-11-14,
//! re-measured on the candidate fbca501f and on 0.2.1
//! (plan/owed-recheck-2026-11-26, item 5). The section in the yz plane, the
//! block 30 x 20 with the groove (or ridge) between y = 6 and 21.5, its
//! wall a cubic spline with a bead on it; extruded 40 along x, revolved
//! 1.5 rad about the sketch's line y = -10, or swept along an arc about
//! that line. The edge at (21.5, 20) between the top and the wall is
//! filleted. At 7.75 the ball the construction finds takes the bead in,
//! 1.666e-2 deep (16 662 tolerances): no fillet with that ball exists. The
//! extruded one was refused; the revolved and the swept ones were built,
//! valid, a deep check clean, and a point of the groove's air was inside
//! them. The section's oracle, at four scales and in a tilted frame, is in
//! the kernel's `fillet_through_revolved.rs`; here the words, and the
//! bodies that were built right, bit for bit.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;

use common::plain::{failure, run, session};
use craft3d_engine::Session;
use serde_json::{Value, json};

/// The review's wall up the ridge: its inner control points from the edge
/// (21.5, 20) to (6, 20), in the sketch (y, z), as the review drew them
/// (68° to the top, three of them lifted 0.20, 0.42 and 0.15 times 3.1
/// towards the ball's side from 0.30 along; written out to the last digit,
/// so that the commands get the numbers the bodies pinned below were built
/// from); its ends are the path's points.
const RIDGE: [[f64; 2]; 9] = [
    [21.36064634724928, 20.344912393898845],
    [21.72646985795461, 21.094537072664977],
    [22.126553158851294, 21.924872759206036],
    [21.118244184661027, 22.18618103034833],
    [20.43162199557782, 22.644328353224477],
    [20.164527494472274, 23.305410441530597],
    [19.293567164780278, 25.461112903398377],
    [18.293567164780278, 33.0],
    [6.0, 33.0],
];

/// The wall's inner control points: the ridge's, or mirrored in the top
/// (z = 20) down into a groove.
fn wall(groove: bool) -> Vec<[f64; 2]> {
    RIDGE
        .into_iter()
        .map(|[y, z]| if groove { [y, 40.0 - z] } else { [y, z] })
        .collect()
}

/// The section in a sketch `name` on the yz plane moved `offset` along x:
/// the lines and the wall.
fn section(s: &mut Session, groove: bool, name: &str, offset: f64) {
    run(
        s,
        "sketch.create",
        json!({"plane": "yz", "name": name, "offset": offset}),
    );
    let path = run(
        s,
        "sketch.path",
        json!({"sketch": name, "start": [21.5, 20.0], "segments": [
            {"line": [30.0, 20.0]}, {"line": [30.0, 0.0]}, {"line": [0.0, 0.0]},
            {"line": [0.0, 20.0]}, {"line": [6.0, 20.0]}]}),
    );
    let points = &path["points"];
    let mut control = vec![points[0].clone()];
    control.extend(wall(groove).into_iter().map(|p| json!(p)));
    control.push(points[5].clone());
    run(
        s,
        "sketch.spline",
        json!({"sketch": name, "control": control}),
    );
}

/// The faces of the edge of `feature`'s body that starts or ends at the
/// rim's point (0, 21.5, 20) on neither cap.
fn rim(s: &mut Session, feature: &str) -> Value {
    let listing = run(s, "document.edges", json!({"feature": feature}));
    let at_rim = |p: &Value| {
        let c = |i: usize| p[i].as_f64().unwrap();
        c(0).abs() < 1e-6 && (c(1) - 21.5).abs() < 1e-6 && (c(2) - 20.0).abs() < 1e-6
    };
    listing["edges"]
        .as_array()
        .unwrap()
        .iter()
        .find(|e| {
            (at_rim(&e["start"]) || at_rim(&e["end"]))
                && e["faces"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .all(|f| !f.as_str().unwrap().contains("Cap"))
        })
        .unwrap_or_else(|| panic!("no rim in {listing}"))["faces"]
        .clone()
}

/// A new document with the section's body made by `how`: its rim's faces.
fn made(s: &mut Session, groove: bool, how: &str) -> Value {
    run(s, "file.new", json!({"units": "mm"}));
    section(s, groove, "S", 0.0);
    match how {
        "extrude" => {
            run(
                s,
                "feature.extrude",
                json!({"sketch": "S", "distance": 40.0, "name": "Body"}),
            );
        }
        "revolve" => {
            let axis = run(
                s,
                "sketch.line",
                json!({"sketch": "S", "from": [-10.0, 0.0], "to": [-10.0, 1.0], "construction": true}),
            );
            run(
                s,
                "feature.revolve",
                json!({"sketch": "S", "axis": axis["entity"], "angle": "1.5 rad", "name": "Body"}),
            );
        }
        "arc" => {
            // From the origin about (0, -10) in the xy plane, leaving the
            // section's plane square to it: the revolve's turn.
            run(s, "sketch.create", json!({"plane": "xy", "name": "P"}));
            // (-10 sin 1.5, -10 + 10 cos 1.5), to the last digit.
            let end = [-9.974949866040545, -9.292627983322971];
            run(
                s,
                "sketch.arc",
                json!({"sketch": "P", "center": [0.0, -10.0], "start": [0.0, 0.0], "end": end}),
            );
            run(
                s,
                "feature.sweep",
                json!({"sketch": "S", "path": "P", "name": "Body"}),
            );
        }
        "spline" => {
            run(s, "sketch.create", json!({"plane": "xy", "name": "P"}));
            run(
                s,
                "sketch.spline",
                json!({"sketch": "P", "control": [[0.0, 0.0], [10.0, 0.0], [20.0, 1.5], [30.0, 1.5], [40.0, 0.0]]}),
            );
            run(
                s,
                "feature.sweep",
                json!({"sketch": "S", "path": "P", "name": "Body"}),
            );
        }
        "loft" => {
            // Three sections, the same, 20 apart: geometrically the
            // extrusion, its spline of degree three along the rim.
            section(s, groove, "S1", 20.0);
            section(s, groove, "S2", 40.0);
            run(
                s,
                "feature.loft",
                json!({"sections": ["S", "S1", "S2"], "name": "Body"}),
            );
        }
        _ => panic!("{how}"),
    }
    rim(s, "Body")
}

/// The fillet `R` of the rim of radius `r`: its error, or none and the
/// body's volume, its deep check clean.
fn fillet(s: &mut Session, faces: &Value, r: f64) -> Result<f64, String> {
    let made = run(
        s,
        "feature.fillet",
        json!({"edges": [faces], "radius": r, "name": "R"}),
    );
    let outcome = if made["status"] == "ok" {
        let check = run(s, "document.check", json!({"deep": true}));
        assert_eq!(check["ok"], true, "{r}: {check}");
        let measure = run(
            s,
            "document.measure",
            json!({"feature": "R", "inertia": false}),
        );
        Ok(measure["volume"].as_f64().unwrap())
    } else {
        Err(failure(s, "R"))
    };
    run(s, "feature.delete", json!({"feature": "R"}));
    outcome
}

/// The words of the refusal, as the extruded wall's.
const THROUGH: &str = "the fillet face would pass through a face beside the edge: between \
                       the edge and where the rolling ball touches that face, the face bulges \
                       into the ball (a bead beside a groove's rim, say); a fillet whose ball \
                       rests on the bulge instead is not built yet: give another radius";

#[test]
fn a_fillet_beside_a_bead_on_a_revolved_wall_is_refused_as_the_extruded_one_is() {
    for groove in [true, false] {
        let mut s = session();
        let faces = made(&mut s, groove, "extrude");
        let extruded = fillet(&mut s, &faces, 7.75).unwrap_err();
        assert!(extruded.contains(THROUGH), "{groove}: {extruded}");
        for how in ["revolve", "arc"] {
            let faces = made(&mut s, groove, how);
            let said = fillet(&mut s, &faces, 7.75).unwrap_err();
            assert!(said.contains(THROUGH), "{groove} {how}: {said}");
            assert!(!said.contains("internal error"), "{said}");
            // The same words, naming the same edge and wall (the revolve's
            // faces are named as the extrusion's).
            if how == "revolve" {
                assert_eq!(said, extruded, "{groove}");
            }
            let wall = faces
                .as_array()
                .unwrap()
                .iter()
                .map(|f| f.as_str().unwrap().to_string())
                .find(|f| said.ends_with(&format!("(the face {f})")));
            assert!(wall.is_some(), "{groove} {how}: {said}");
        }
    }
}

#[test]
fn the_fillets_clear_of_the_bead_are_built_as_before_bit_for_bit() {
    // Measured on the candidate fbca501f, through these commands: a
    // regression pin, not a proof (the kernel's test holds the same
    // fillets to the section turned, Pappus:
    // `a_fillet_clear_of_the_bead_is_built`). The revolve without the
    // groove at 8.5 measured again on 2026-11-29 (27937.99273999098
    // before, one unit in the last place more): where a
    // fillet's corner lies on a spline edge beside it (`rolling.rs` ›
    // `parameter_on`), that edge's nearest point is found within its range
    // by `Curve3::nearest_in` (branch and bound, then Newton's method over
    // the range) where `Curve3::project` sampled the whole curve and
    // finished by Newton's method over its domain: two finishes of one
    // nearest point, 10 of the 32 such asks of this file a few units in
    // the last place apart (the parameter by at most 1.9e-16, the distance
    // by at most 4.7e-15, both as near as the nearest of 20 001 samples of
    // the range: probe Check 46298642118), and so the volume's last bit:
    // one unit in the last place (1.3e-16 of it), the other seven the
    // same bits, measured both ways by the review (Check 46308683417).
    let before = [
        (true, "revolve", 0.6, 17341.349001034152),
        (true, "revolve", 8.5, 17062.007266858804),
        (false, "revolve", 0.6, 27658.65100054633),
        (false, "revolve", 8.5, 27937.992739990976),
        (true, "arc", 0.6, 17341.349008317444),
        (true, "arc", 8.5, 17062.007266858804),
        (false, "arc", 0.6, 27658.65099309878),
        (false, "arc", 8.5, 27937.992739990983),
    ];
    let mut s = session();
    for (groove, how, r, volume) in before {
        let faces = made(&mut s, groove, how);
        let got = fillet(&mut s, &faces, r).unwrap_or_else(|e| panic!("{groove} {how} {r}: {e}"));
        assert_eq!(
            got.to_bits(),
            f64::to_bits(volume),
            "{groove} {how} {r}: {got}"
        );
    }
}

#[test]
fn a_fillet_beside_a_bead_on_a_wall_lofted_through_one_section_is_refused() {
    // The loft through three sections that are the same: geometrically the
    // extrusion, and every section across the rim is the same as the
    // extruded wall's, so the fillet of 7.75 has the bead 1.666e-2 inside
    // its ball (the section's oracle in the kernel's
    // `fillet_through_revolved.rs`). Its net has more than two rows along
    // the rim (a loft through two sections has two, of degree one), each
    // the first moved along the rim at one parameter for every column:
    // an extrusion by its definition, held by its profile carried into
    // each plane across the rim since 2026-11-29 (`rolling::extrusion`).
    // Until then it was held at points and built wrong (fbca501f, 0.3.0:
    // 17920.692296972466 for the groove, 30079.30770302756 for the ridge;
    // ignored as owed from 2026-11-26).
    for groove in [true, false] {
        let mut s = session();
        let faces = made(&mut s, groove, "loft");
        match fillet(&mut s, &faces, 7.75) {
            Err(said) => assert!(said.contains(THROUGH), "{groove}: {said}"),
            Ok(volume) => panic!("{groove}: built, {volume}"),
        }
    }
}

#[test]
#[ignore = "owed: a wall swept along a spline is a fitted face, whose trace across the edge \
            the bead search holds only at its points; built wrong today (fbca501f: \
            19008.8781740054 for the groove, 31814.98131585737 for the ridge)"]
fn owed_a_fillet_beside_a_bead_on_a_wall_swept_along_a_spline_is_refused() {
    // The section carried square to a gentle planar spline: every plane
    // across the rim holds the section (within half the tolerance, as the
    // sweep fits its faces), so the fillet of 7.75 has the bead 1.666e-2
    // inside its ball.
    for groove in [true, false] {
        let mut s = session();
        let faces = made(&mut s, groove, "spline");
        match fillet(&mut s, &faces, 7.75) {
            Err(said) => assert!(said.contains(THROUGH), "{groove}: {said}"),
            Ok(volume) => panic!("{groove}: built, {volume}"),
        }
    }
}
