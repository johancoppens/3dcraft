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
//! words now, with what fits where that is a matter of how far (and one,
//! 20788393-2, is built since 2026-12-08, its open face in its plane).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_fuzz::{Deep, Design, Options, Report, Runner, run_design};
use std::path::PathBuf;

/// The design `name` replayed: its groups and the report.
fn replay(name: &str) -> (usize, Report) {
    let (groups, runner) = replayed(name);
    (groups, runner.report)
}

/// The design `name` replayed: its groups and the runner after it.
fn replayed(name: &str) -> (usize, Runner) {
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
    (design.groups.len(), runner)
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

/// The design's last group is refused in words that hold every one of
/// `parts`, and not as an invalid body: the words.
#[track_caller]
fn assert_says(name: &str, parts: &[&str]) -> String {
    let reason = refusal(name);
    assert!(!reason.contains("invalid body"), "{name}: {reason}");
    for part in parts {
        assert!(reason.contains(part), "{name}: no `{part}` in: {reason}");
    }
    reason
}

/// What the refusal of a ring whose loops changed places says.
const NESTING: &str = "is too far: the outline of the face and a hole in it would change places";

/// The design's last group is too far for a ring whose loops change
/// places, and what is said to fit is the closed form `limit` (in mm,
/// with the sign the size has): not past it, and within a ten-thousandth
/// of it (the search closes in on it to a few tolerances, and the words
/// show six digits).
#[track_caller]
fn assert_fits(name: &str, size: &str, limit: f64) {
    let reason = assert_says(name, &[size, NESTING]);
    let bound = if limit < 0.0 { "above" } else { "below" };
    let lead = format!("what fits is {bound} ");
    let said: f64 = reason
        .split_once(&lead)
        .and_then(|(_, rest)| rest.split_once(" mm"))
        .and_then(|(number, _)| number.parse().ok())
        .unwrap_or_else(|| panic!("{name}: no `{lead}# mm` in: {reason}"));
    assert!(
        said.abs() <= limit.abs() && (said - limit).abs() <= 1e-4 * limit.abs(),
        "{name}: {said} for {limit}: {reason}"
    );
}

/// A block shelled 0.3125 open at its top, the cup shelled again 1.25
/// open at its rim: its walls are 0.3125 thick, and half of that fits.
#[test]
fn a_cup_shelled_again_thicker_than_half_its_wall() {
    assert_fits("20785100-3", "thickness: 1.25 mm", 0.15625);
}

/// A tube from radius 5 to 7.5 (at a thousandth), shelled as thick as its
/// wall with nothing open: half its wall fits.
#[test]
fn a_tube_shelled_as_thick_as_its_wall() {
    assert_fits("20790964-1", "thickness: 0.0025 mm", 0.00125);
}

/// A tube from radius 5000 to 7500, its outside offset inward to 2500,
/// through the hole: its wall fits.
#[test]
fn a_tube_whose_outside_is_offset_through_its_hole() {
    assert_fits("20792318-1", "distance: -5000 mm", -2500.0);
}

/// A rod shelled 0.3125 open at an end: the hollow's wall offset outward
/// past the outside (20823116's third group: the wall fits), and the cup
/// shelled again as thick as its wall (its fifth: half the wall fits).
#[test]
fn a_cup_of_a_rod_offset_and_shelled_through_its_wall() {
    assert_fits("20823116-3", "distance: -1.25 mm", -0.3125);
    assert_fits("20823116-5", "thickness: 0.3125 mm", 0.15625);
}

/// A cup of a rod, its wall 1.25 thick (at a thousandth), with a chamfer
/// where its hollow's wall meets its floor: the wall deleted (the chamfer
/// and the rim continued until they meet: the rim's hole would grow past
/// its outline), and the cup shelled again 2.5: half its wall fits.
#[test]
fn a_chamfered_cup_whose_wall_is_deleted_or_shelled() {
    assert_says(
        "20829022-5",
        &["faces: the outline of the face and a hole in it would change places"],
    );
    assert_fits("20829022-6", "thickness: 0.0025 mm", 0.000625);
}

/// The same on a face that is not flat: a hole of a cylinder's face that
/// would grow past its outline (the checker's "loops of face # do not
/// bound a region"), in a wall 0.625 thick.
#[test]
fn a_hole_of_a_round_face_that_would_outgrow_it() {
    assert_fits("20822297-11", "thickness: 1.25 mm", 0.3125);
}

/// No wall, but a ledge: a cone of radius 7.5 and height 5 with its copy
/// 2.5 higher, shelled 1.25 open at the lower cone's side, which meets
/// the ledge under the upper cone (a ring from 3.75 to 7.5) at a concave
/// edge. Until 2026-12-08 the open cone was carried out by the thickness:
/// the hole of the ledge's copy went out by `t (1 − cos a) / sin a` while
/// its outline came in by `t (1 + cos a) / sin a` (the upper cone and its
/// base both move, at the sharp rim between them; `a` the base angle,
/// `tan a = 5 / 7.5`), they met at `t = 3.75 sin a / 2` (1.04), and the
/// shell was refused as too far with that; carried out, the hollow would
/// also have cut the ledge's wall at the concave edge
/// (docs/design/face-operations.md › *A shell's opening carried past its
/// plane*). Now the open cone stays where it is: the ledge's copy runs
/// from `3.75 − 1.5 t` (the open cone continued) to
/// `7.5 − t (1 + cos a) / sin a`, which leaves it room up to
/// `t = 3.75 / ((1 + cos a) / sin a − 1.5)` (2.08), and the shell is
/// built. Its volume by Pappus: the section of the two cones about their
/// axis, `(0, 0), (7.5, 0), (3.75, 2.5), (7.5, 2.5), (0, 7.5)`, less the
/// hollow's, the base and the ledge moved up by `t`, the upper cone in by
/// `t`, the open cone and the axis where they are.
#[test]
fn a_ledge_between_a_wall_and_an_open_face() {
    let name = "20788393-2";
    let (groups, mut runner) = replayed(name);
    let report = &runner.report;
    assert!(report.finding.is_none(), "{name}: {:?}", report.finding);
    assert_eq!(report.groups, groups, "{name}");
    assert_eq!(report.accepted, groups, "{name}: {:?}", report.refused);
    let t = 1.25;
    let hypotenuse = (5.0_f64 * 5.0 + 7.5 * 7.5).sqrt();
    let (sine, cosine) = (5.0 / hypotenuse, 7.5 / hypotenuse);
    // `∫ r dA` over a counter-clockwise polygon in (r, z).
    let moment = |p: &[[f64; 2]]| -> f64 {
        (0..p.len())
            .map(|i| {
                let ([r0, z0], [r1, z1]) = (p[i], p[(i + 1) % p.len()]);
                (z1 - z0) * (r0 * r0 + r0 * r1 + r1 * r1) / 6.0
            })
            .sum()
    };
    let solid = [[0.0, 0.0], [7.5, 0.0], [3.75, 2.5], [7.5, 2.5], [0.0, 7.5]];
    let hollow = [
        [0.0, t],
        [7.5 - 1.5 * t, t],
        [3.75 - 1.5 * t, 2.5 + t],
        [7.5 - t * (1.0 + cosine) / sine, 2.5 + t],
        [0.0, 7.5 - t / cosine],
    ];
    let want = 2.0 * std::f64::consts::PI * (moment(&solid) - moment(&hollow));
    let (volume, _, _, shells) = measured(&mut runner, "N2");
    assert!(
        (volume - want).abs() <= 1e-9 * want,
        "{name}: {volume} is not {want}"
    );
    // Two pieces: with the lower cone open, the base's wall (z 0 to t) and
    // the upper cone's cup (its wall and the ledge's, from z 2.5 up) do not
    // touch.
    assert_eq!(shells, 2, "{name}");
}

/// Half a ring whose side is deleted: its two ends lie in one plane.
#[test]
fn half_a_ring_whose_side_is_deleted() {
    assert_says(
        "20789807-1",
        &["faces: the faces beside it, continued, do not meet where it was in a line or a circle"],
    );
}

/// The volume, the area and the body of the feature `name` of `runner`'s
/// document: (volume, area, faces, shells).
fn measured(runner: &mut craft3d_fuzz::Runner, name: &str) -> (f64, f64, u64, u64) {
    let measure = runner
        .query("document.measure", &serde_json::json!({"feature": name}))
        .unwrap();
    let inspect = runner
        .query("document.inspect", &serde_json::json!({}))
        .unwrap();
    let body = inspect["bodies"]
        .as_array()
        .unwrap()
        .iter()
        .find(|b| b["name"] == name)
        .unwrap()
        .clone();
    assert_eq!(body["valid"], true, "{name}: {body}");
    (
        measure["volume"].as_f64().unwrap(),
        measure["area"].as_f64().unwrap(),
        body["faces"].as_u64().unwrap(),
        body["shells"].as_u64().unwrap(),
    )
}

/// One ring of a chain of four deleted, and a chamfer between two rings:
/// faces bounded by whole holes of the faces round them, which filled
/// would leave those faces in pieces that share no edge (two rings, each
/// whole again). They are no holes: each is a strip between two faces.
/// The chain's ring is refused: its sides, continued, do not meet as an
/// edge between them.
///
/// The chamfer between two united rings, less the first ring (20806535)
/// is built, the two rings continued until they meet. **Expectation
/// changed** (2026-12-02, candidate k; it was refused, *"the edge shrinks
/// to nothing or turns round"*, the dev log's "Expectation changed"):
/// 1. the reason, a fact of the solids: the chamfer is a strip between two
///    rings that cross, and deleted, the rings continued meet along one
///    closed curve, the edge they had before the chamfer cut it off; that
///    edge is found now where the two surfaces meet (`tweak::fitted`'s
///    third way, docs/design/face-operations.md › *An edge found again
///    where its faces meet now*);
/// 2. not weaker: every group built and held to the deep check, and the
///    body held to being the same solid as one made another way;
/// 3. pinned by another route: the same design without the chamfer and
///    the deletion, the rings united less the first ring by the booleans
///    alone, their edge sharp: the same volume within the tolerance over
///    its area, the same faces and shells (two, and one);
/// 4. logged in the dev log.
#[test]
fn a_face_that_joins_two_parts_is_deleted_as_no_hole() {
    assert_says(
        "20791197-5",
        &["faces: the edge could not be found again where its faces meet"],
    );
    let path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/face_op_nesting/20806535-10.json");
    let value: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
    let options = || Options {
        deep: Deep::EveryGroup,
        identities: false,
        determinism: false,
        scratch: PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("face-op-nesting"),
    };
    let design = Design::from_json(&value).unwrap();
    let mut deleted = run_design(&design, options()).unwrap();
    let report = &deleted.report;
    assert!(report.finding.is_none(), "{:?}", report.finding);
    assert!(report.refused.is_empty(), "{:?}", report.refused);
    assert_eq!(report.accepted, design.groups.len());
    let (volume, area, faces, shells) = measured(&mut deleted, "N10");
    // Without the chamfer and its deletion: the rings united, less the
    // first ring.
    let mut plain = value.clone();
    let groups: Vec<serde_json::Value> = plain["groups"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|g| g["step"] != "blend" && g["step"] != "deleteFace")
        .cloned()
        .map(|mut g| {
            if g["commands"][0]["params"]["target"] == "N8" {
                g["commands"][0]["params"]["target"] = serde_json::json!("N7");
            }
            g
        })
        .collect();
    plain["groups"] = serde_json::Value::Array(groups);
    let other = Design::from_json(&plain).unwrap();
    let mut made = run_design(&other, options()).unwrap();
    assert!(made.report.finding.is_none() && made.report.refused.is_empty());
    let (want, want_area, want_faces, want_shells) = measured(&mut made, "N9");
    eprintln!(
        "20806535-10: built, volume {volume} against {want}, area {area} against {want_area}"
    );
    // The document's tolerance is 1e-6 of its unit (scale 1).
    assert!(
        (volume - want).abs() <= 1e-6 * area,
        "{volume} against {want}"
    );
    assert!(
        (area - want_area).abs() <= 1e-6 * area,
        "{area} against {want_area}"
    );
    assert_eq!((faces, shells), (want_faces, want_shells));
    assert_eq!((faces, shells), (2, 1));
}
