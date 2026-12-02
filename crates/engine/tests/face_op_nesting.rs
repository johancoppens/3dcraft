//! A ring between two faces that move past each other, through the
//! commands (the random designs of 2026-11-30; docs/design/face-operations.md
//! › *A ring whose outline and hole change places*): a cup shelled again
//! and a tube one wall of which is offset through the other said *"shell
//! produced an invalid body: loop # of face # does not lie where the
//! face's other loops leave it room"*. They are too far now, naming the
//! rim and the two walls, with what fits: half the wall where both its
//! faces move, the wall where one does. Short of it the feature builds,
//! to its closed form, checked deep, and the same feature edited past it
//! and back follows. The closed forms are derived in
//! `crates/kernel/tests/face_op_nesting.rs`, where they are also held
//! turned off every axis.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;

use common::checked::{assert_solid, built, failed, new_document, session};
use craft3d_engine::Session;
use serde_json::json;
use std::f64::consts::PI;

const SCALES: [f64; 3] = [1e-3, 1.0, 1e6];

/// What the refusal of a ring whose loops changed places says.
const NESTING: &str = "is too far: the outline of the face and a hole in it would change places";

/// What may lie between the size said to fit and the limit `limit` (at
/// scale 1): eight tolerances (the search closes in on where the two
/// loops come within a few tolerances of each other) and half a unit of
/// the sixth figure, which is where the words stop.
fn short_of(limit: f64, k: f64) -> f64 {
    let figure = if limit < 1.0 { 1e-6 } else { 1e-5 };
    (8e-6 + 0.5 * figure) * k
}

/// The size the refusal says fits, after `what fits is below` or `above`.
fn fits(reason: &str, bound: &str) -> f64 {
    let lead = format!("what fits is {bound} ");
    reason
        .split_once(&lead)
        .and_then(|(_, rest)| rest.split_once(" mm"))
        .and_then(|(number, _)| number.parse().ok())
        .unwrap_or_else(|| panic!("no `{lead}# mm` in: {reason}"))
}

/// A block 10 × 8 × 6 shelled 1, open at its top (a cup whose walls and
/// floor are 1 thick), shelled again open at its rim: the hollow lies in
/// the walls and under the floor. Half the wall is all there is.
#[test]
fn a_cup_shelled_again_says_that_half_its_wall_fits() {
    // What of the second hollow lies in the cup: the outside moved in,
    // up to the rim, less the inside moved out.
    let hollow = |t: f64| {
        (10.0 - 2.0 * t) * (8.0 - 2.0 * t) * (6.0 - t)
            - (8.0 + 2.0 * t) * (6.0 + 2.0 * t) * (5.0 + t)
    };
    for k in SCALES {
        let mut s = session();
        new_document(&mut s, k);
        built(
            &mut s,
            "feature.block",
            json!({"name": "Box", "size": [10.0 * k, 8.0 * k, 6.0 * k]}),
        );
        built(
            &mut s,
            "feature.shell",
            json!({"source": "Box", "thickness": k, "open": ["F1:face(1)"], "name": "Cup"}),
        );
        assert_solid(&mut s, "Cup", 240.0, None, k);
        let rim = "F2:copy(0)/F1:face(1)";
        built(
            &mut s,
            "feature.shell",
            json!({"source": "Cup", "thickness": 0.3 * k, "open": [rim], "name": "Twin"}),
        );
        assert_solid(&mut s, "Twin", 240.0 - hollow(0.3), None, k);
        // As thick as the wall, and twice that.
        for t in [1.0, 2.0] {
            let reason = failed(
                &mut s,
                "feature.edit",
                json!({"feature": "Twin", "thickness": t * k}),
            );
            assert!(reason.starts_with("thickness: "), "{reason}");
            assert!(reason.contains(NESTING), "{reason}");
            assert!(!reason.contains("invalid body"), "{reason}");
            // The rim, and the two walls across its loops: the cup's
            // outside and its hollow.
            assert!(reason.contains(rim), "{reason}");
            assert!(reason.contains("F2:copy(0)/F1:face("), "{reason}");
            assert!(reason.contains("F2:copy(1)/F1:face("), "{reason}");
            let said = fits(&reason, "below");
            assert!(
                said <= 0.5 * k && said >= 0.5 * k - short_of(0.5, k),
                "{reason}"
            );
        }
        built(
            &mut s,
            "feature.edit",
            json!({"feature": "Twin", "thickness": 0.45 * k}),
        );
        assert_solid(&mut s, "Twin", 240.0 - hollow(0.45), None, k);
    }
}

/// A new document with `Tube` (F2): a rod of radius 7.5 and height 7.5
/// shelled 2.5 open at both ends, a tube from radius 5 to 7.5.
fn tube(k: f64) -> Session {
    let mut s = session();
    new_document(&mut s, k);
    built(
        &mut s,
        "feature.cylinder",
        json!({"name": "Rod", "radius": 7.5 * k, "height": 7.5 * k}),
    );
    built(
        &mut s,
        "feature.shell",
        json!({"source": "Rod", "thickness": 2.5 * k,
               "open": ["F1:face(1)", "F1:face(2)"], "name": "Tube"}),
    );
    assert_solid(&mut s, "Tube", PI * 31.25 * 7.5, None, k);
    s
}

/// The tube's outside offset inward, and its hole offset into the
/// material (a negative distance: the hole grows). The other wall stays,
/// so the wall of 2.5 is what fits.
#[test]
fn a_wall_of_a_tube_offset_through_the_other_says_that_the_wall_fits() {
    let outside = "F2:copy(0)/F1:face(0)";
    let hole = "F2:copy(1)/F1:face(0)";
    for k in SCALES {
        for face in [outside, hole] {
            let mut s = tube(k);
            let wall = |d: f64| {
                let (outer, inner) = if face == outside {
                    (7.5 - d, 5.0)
                } else {
                    (7.5, 5.0 + d)
                };
                PI * (outer * outer - inner * inner) * 7.5
            };
            built(
                &mut s,
                "feature.offsetFace",
                json!({"faces": [face], "distance": -k, "name": "Moved"}),
            );
            assert_solid(&mut s, "Moved", wall(1.0), None, k);
            let reason = failed(
                &mut s,
                "feature.edit",
                json!({"feature": "Moved", "distance": -5.0 * k}),
            );
            assert!(reason.starts_with("distance: "), "{reason}");
            assert!(reason.contains(NESTING), "{reason}");
            assert!(!reason.contains("invalid body"), "{reason}");
            // The rim, and the two walls across its loops.
            assert!(reason.contains(outside), "{reason}");
            assert!(reason.contains(hole), "{reason}");
            let said = fits(&reason, "above");
            assert!(
                said >= -2.5 * k && said <= -2.5 * k + short_of(2.5, k),
                "{reason}"
            );
            built(
                &mut s,
                "feature.edit",
                json!({"feature": "Moved", "distance": -2.0 * k}),
            );
            assert_solid(&mut s, "Moved", wall(2.0), None, k);
        }
    }
}

/// The tube shelled with nothing open: a ring inside its wall, a cavity.
/// Half the wall is all there is.
#[test]
fn a_tube_shelled_says_that_half_its_wall_fits() {
    for k in SCALES {
        let mut s = tube(k);
        built(
            &mut s,
            "feature.shell",
            json!({"source": "Tube", "thickness": k, "open": [], "name": "Double"}),
        );
        let ring = PI * (6.5 * 6.5 - 6.0 * 6.0) * 5.5;
        assert_solid(&mut s, "Double", PI * 31.25 * 7.5 - ring, None, k);
        let reason = failed(
            &mut s,
            "feature.edit",
            json!({"feature": "Double", "thickness": 2.5 * k}),
        );
        assert!(reason.starts_with("thickness: "), "{reason}");
        assert!(reason.contains(NESTING), "{reason}");
        assert!(!reason.contains("invalid body"), "{reason}");
        let said = fits(&reason, "below");
        assert!(
            said <= 1.25 * k && said >= 1.25 * k - short_of(1.25, k),
            "{reason}"
        );
        built(
            &mut s,
            "feature.edit",
            json!({"feature": "Double", "thickness": 0.5 * k}),
        );
        let ring = PI * (7.0 * 7.0 - 5.5 * 5.5) * 6.5;
        assert_solid(&mut s, "Double", PI * 31.25 * 7.5 - ring, None, k);
    }
}
