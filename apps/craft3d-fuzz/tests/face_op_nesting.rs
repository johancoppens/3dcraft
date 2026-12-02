//! Random designs whose shell, face offset or face deletion handed the
//! kernel's own invalid body on as its refusal (the nightly run
//! 46334163526 of `main` ab43cc1c, 2026-11-30: 63 shells and 16 face
//! offsets as *"… produced an invalid body: loop # of face # does not lie
//! where the face's other loops leave it room"*, and a few deletions;
//! docs/design/face-operations.md › *A ring whose outline and hole change
//! places*), each reduced to the groups that still gave it
//! (`face_op_nesting/<seed>-<group>.json`, as `craft3d-fuzz check FILE`
//! takes them) and replayed with every group checked deep. The last group
//! is the one that was refused so: it is refused in the operation's own
//! words now, with what fits where that is a matter of how far.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use craft3d_fuzz::{Deep, Design, Options, Report, run_design};
use std::path::PathBuf;

/// The design `name` replayed: its groups and the report.
fn replay(name: &str) -> (usize, Report) {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/face_op_nesting")
        .join(format!("{name}.json"));
    let value: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
    let design = Design::from_json(&value).unwrap();
    let options = Options {
        deep: Deep::EveryGroup,
        identities: false,
        determinism: false,
        scratch: PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("face-op-nesting"),
    };
    let runner = run_design(&design, options).unwrap();
    (design.groups.len(), runner.report)
}

/// The words the last group of the design `name` is refused in, every
/// group before it built and held to the oracles.
fn refusal(name: &str) -> String {
    let (groups, report) = replay(name);
    assert!(report.finding.is_none(), "{name}: {:?}", report.finding);
    assert_eq!(report.groups, groups, "{name}");
    assert_eq!(report.accepted + 1, groups, "{name}: {:?}", report.refused);
    let [refused] = report.refused.as_slice() else {
        panic!("{name}: {:?}", report.refused);
    };
    assert_eq!(refused.group + 1, groups, "{name}");
    // (With `--nocapture`, for the records.)
    eprintln!("{name}: {}: {}", refused.command, refused.reason);
    refused.reason.clone()
}

#[track_caller]
fn assert_says(name: &str, parts: &[&str]) {
    let reason = refusal(name);
    assert!(!reason.contains("invalid body"), "{name}: {reason}");
    for part in parts {
        assert!(reason.contains(part), "{name}: no `{part}` in: {reason}");
    }
}

/// What the refusal of a ring whose loops changed places says.
const NESTING: &str = "is too far: the outline of the face and a hole in it would change places";

/// A block shelled 0.3125 open at its top, the cup shelled again 1.25
/// open at its rim: its walls are 0.3125 thick, and half of that fits.
#[test]
fn a_cup_shelled_again_thicker_than_half_its_wall() {
    assert_says(
        "20785100-3",
        &[
            "thickness: 1.25 mm",
            NESTING,
            "what fits is below 0.15625 mm",
        ],
    );
}

/// A tube from radius 5 to 7.5 (at a thousandth), shelled as thick as its
/// wall with nothing open.
#[test]
fn a_tube_shelled_as_thick_as_its_wall() {
    assert_says("20790964-1", &[NESTING, "what fits is below 0.00125 mm"]);
}

/// A tube from radius 5000 to 7500, its outside offset inward to 2500:
/// through the hole.
#[test]
fn a_tube_whose_outside_is_offset_through_its_hole() {
    assert_says(
        "20792318-1",
        &["distance: -5000 mm", NESTING, "what fits is above -2500 mm"],
    );
}

/// A rod shelled open at an end: the hollow's wall offset outward past
/// the outside (20823116's third group), and the cup shelled again as
/// thick as its wall (its fifth).
#[test]
fn a_cup_of_a_rod_offset_and_shelled_through_its_wall() {
    assert_says(
        "20823116-3",
        &[
            "distance: -1.25 mm",
            NESTING,
            "what fits is above -0.3125 mm",
        ],
    );
    assert_says(
        "20823116-5",
        &[
            "thickness: 0.3125 mm",
            NESTING,
            "what fits is below 0.15625 mm",
        ],
    );
}

/// A cup with a chamfer where its hollow's wall meets its floor: the wall
/// deleted (the chamfer and the rim continued until they meet: the rim's
/// hole would grow past its outline), and the cup shelled again.
#[test]
fn a_chamfered_cup_whose_wall_is_deleted_or_shelled() {
    assert_says(
        "20829022-5",
        &["the outline of the face and a hole in it would change places"],
    );
    assert_says("20829022-6", &[NESTING]);
}

/// The same on a face that is not flat: a hole of a cylinder's face that
/// would grow past its outline (the checker's "loops of face # do not
/// bound a region").
#[test]
fn a_hole_of_a_round_face_that_would_outgrow_it() {
    assert_says("20822297-11", &[NESTING]);
}

/// Half a ring whose side is deleted: its two ends lie in one plane.
#[test]
fn half_a_ring_whose_side_is_deleted() {
    assert_says(
        "20789807-1",
        &["the faces beside it, continued, do not meet where it was in a line or a circle"],
    );
}

/// One ring of a chain of four deleted, and a chamfer between two rings:
/// faces that join parts of the body which would each close on their own.
#[test]
fn a_face_that_joins_two_parts_is_deleted_as_no_hole() {
    assert_says("20791197-5", &["would fall into pieces that share no edge"]);
    assert_says("20806535-10", &[]);
}
