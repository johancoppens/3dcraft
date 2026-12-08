//! Random designs of the nightly run 47002440004 whose boolean was refused
//! where it should not have been, replayed from their designs up to that
//! group (`refusals/<seed>.json`, as `craft3d-fuzz check FILE` takes them)
//! with every oracle on, as the nightly runs them: each must end without
//! a finding, the group built or refused in the words that are true of it
//! (docs/design/booleans.md › *A vertex of a face out of the other's
//! reach, taken out by the merge*, *Two edges of a face within the tolerance of each
//! other from a vertex they leave tangent*).
//!
//! - The boolean's own check refused a union whose merge took a vertex
//!   off a face out of the other's reach (two caps of one operand joined
//!   with a face of the other): 20835318, 20811242, 20846790
//!   and 20845184 are built now; 20817664's two instances touch (zero
//!   thickness); 20790545's fillet is built on its first edge and refused
//!   on its second, where it does not end cleanly.
//! - A face whose loop ran along an arc and straight back (two of its
//!   edges one arc for a while from a vertex they leave tangent) was
//!   refused as one that could not be divided into regions: 20846000,
//!   20838476, 20797167 (a plane cut) and 20796331 (a fillet) are built
//!   now; 20797613's union and 20792985's pattern have parts that touch
//!   (zero thickness).
//!
//! And three shells that `main` builds, which the branch refused before
//! 2026-12-04 (the candidate's fuzz run): `thin.rs` took for a sliver a
//! part of the shell's cut that is not one, or one `main` keeps, and the
//! shell's check then missed the wall behind a face. 20834195's hollow is
//! three balls of radius 2.5 in a row, each touching the next, its points
//! all beside the touches; 20808679's four such balls; 20806661's hollow
//! touches a plane of the body, where the cut keeps a lens a thousandth
//! of a tolerance thick that the shell's check counts on. Each is built,
//! its volume `main`'s bit for bit (and 20834195's that of three balls of
//! radius 5, five apart, less three of radius 2.5: 1000 π / 3), but
//! 20808679's: its open face, the ring of the third instance, meets the
//! rings of the second and the fourth at concave edges, and until
//! 2026-12-08 the shell carried it out by the thickness and cut the walls
//! behind them there (35 052.218 where 37 490.566 is right: 2 438 of
//! wall taken). Its open face stays in its plane now
//! (docs/design/face-operations.md › *A shell's opening carried past its
//! plane*), and its volume is held to its closed form (37 490.566) and to
//! the same body made another way: the layer `feature.thicken` makes
//! inside every face but the open one, before the shell takes the solid.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_fuzz::runner::Applied;
use craft3d_fuzz::{Deep, Design, Options, Report, Runner};
use craft3d_math::Portable;
use std::path::PathBuf;

/// Replays `seed` as the nightly runs a design, and its report.
fn replay(seed: u64) -> Report {
    replayed(seed).report
}

/// Replays `seed` as the nightly runs a design: the runner after it.
fn replayed(seed: u64) -> Runner {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/refusals")
        .join(format!("{seed}.json"));
    let value: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
    let design = Design::from_json(&value).unwrap();
    let options = Options {
        deep: Deep::EveryGroup,
        identities: true,
        determinism: true,
        scratch: PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!("refusals-{seed}")),
    };
    let mut runner = Runner::new(design.setup, options).unwrap();
    for group in &design.groups {
        let applied = runner.apply(group);
        assert!(
            applied != Applied::Found,
            "{seed}: {:?}",
            runner.report.finding
        );
    }
    runner.finish();
    assert!(
        runner.report.finding.is_none(),
        "{seed}: {:?}",
        runner.report.finding
    );
    runner
}

/// The refusal of `group`, if it was refused.
fn refusal(report: &Report, group: usize) -> Option<String> {
    report
        .refused
        .iter()
        .find(|r| r.group == group)
        .map(|r| r.reason.clone())
}

#[track_caller]
fn built(seed: u64, group: usize) {
    let report = replay(seed);
    assert_eq!(refusal(&report, group), None, "{seed}, group {group}");
}

#[track_caller]
fn refused(seed: u64, group: usize, words: &str) {
    let report = replay(seed);
    let reason = refusal(&report, group).unwrap_or_default();
    assert!(reason.contains(words), "{seed}, group {group}: {reason}");
}

#[test]
fn unions_the_merge_made_of_two_faces_of_one_operand() {
    built(20835318, 5);
    built(20811242, 1);
    built(20846790, 3);
    built(20845184, 8);
    refused(20817664, 3, "zero thickness");
    refused(20790545, 7, "edges.1 ");
    refused(20790545, 7, "the fillet does not end cleanly");
}

#[test]
fn faces_whose_loop_ran_along_an_arc_and_back() {
    built(20846000, 4);
    built(20838476, 8);
    built(20797167, 5);
    built(20796331, 7);
    refused(20797613, 6, "zero thickness");
    refused(20797613, 9, "zero thickness");
    refused(20792985, 2, "zero thickness");
}

#[test]
fn shells_whose_hollow_touches_itself_or_a_plane() {
    // The shell's group, its body's name, and its volume on `main`.
    let shells: [(u64, usize, &str, f64); 2] = [
        (20806661, 6, "N6", 8.94822126266627e-9),
        (20834195, 5, "N5", 1047.1975511965986),
    ];
    for (seed, group, name, volume) in shells {
        let mut runner = replayed(seed);
        assert_eq!(
            refusal(&runner.report, group),
            None,
            "{seed}, group {group}"
        );
        let inspect = runner
            .query("document.inspect", &serde_json::json!({}))
            .unwrap();
        let body = inspect["bodies"]
            .as_array()
            .unwrap()
            .iter()
            .find(|b| b["name"] == name)
            .unwrap_or_else(|| panic!("{seed}: no body {name}: {inspect}"));
        let made = body["volume"].as_f64().unwrap();
        assert_eq!(
            made.to_bits(),
            volume.to_bits(),
            "{seed}: {made} is not {volume}"
        );
        if seed == 20834195 {
            let exact = 1000.0 * std::f64::consts::PI / 3.0;
            let area = body["area"].as_f64().unwrap();
            assert!((made - exact).abs() <= 1e-6 * area, "{made} is not {exact}");
        }
    }
}

/// Replays the first `groups` groups of `seed`'s design, each held to the
/// oracles as the nightly holds it: the document before a later group.
fn replayed_before(seed: u64, groups: usize) -> Runner {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/refusals")
        .join(format!("{seed}.json"));
    let value: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
    let design = Design::from_json(&value).unwrap();
    let options = Options {
        deep: Deep::EveryGroup,
        identities: true,
        determinism: false,
        scratch: PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
            .join(format!("refusals-{seed}-before-{groups}")),
    };
    let mut runner = Runner::new(design.setup, options).unwrap();
    for group in design.groups.iter().take(groups) {
        let applied = runner.apply(group);
        assert!(
            applied != Applied::Found,
            "{seed}: {:?}",
            runner.report.finding
        );
    }
    runner
}

/// The body named `name` in `runner`'s document, as `document.inspect`
/// lists it.
fn body_named(runner: &mut Runner, seed: u64, name: &str) -> serde_json::Value {
    let inspect = runner
        .query("document.inspect", &serde_json::json!({}))
        .unwrap();
    inspect["bodies"]
        .as_array()
        .unwrap()
        .iter()
        .find(|b| b["name"] == name)
        .unwrap_or_else(|| panic!("{seed}: no body {name}"))
        .clone()
}

/// 20808679 (see the module documentation): the shell, open at the third
/// instance's ring, against its closed form, and against the layer
/// `feature.thicken` makes inside every other face of the solid before the
/// shell takes it (the solid less the same hollow, by another route), each
/// within the tolerance over the area (the rings' meeting curves are
/// fitted).
#[test]
fn a_shell_open_at_a_ring_its_neighbours_meet_keeps_their_walls() {
    let seed = 20808679;
    let mut runner = replayed(seed);
    assert_eq!(refusal(&runner.report, 4), None, "{seed}, group 4");
    let shell = body_named(&mut runner, seed, "N4");
    let (made, area) = (
        shell["volume"].as_f64().unwrap(),
        shell["area"].as_f64().unwrap(),
    );
    let slack = 1e-6 * area;
    // Its closed form: the rings are coaxial, so each section is discs of
    // the tube about r = 15 and Pappus takes each lens at r = 15. The
    // rings: four of radius 10, 15 apart (three lenses), less the hollow,
    // the open third whole and the others' tubes of radius 7.5 (two
    // lenses with the third; the first two touch along a circle). The
    // balls, a lump of their own with nothing open: four of radius 10, 15
    // apart, less four of radius 7.5 touching at points. 2438 more than
    // the body that cut the walls (35 052.218).
    let pi = std::f64::consts::PI;
    let (ring, gap) = (15.0, 15.0);
    let tube = |a: f64| 2.0 * pi * pi * ring * a * a;
    let lens = |a: f64, b: f64| {
        let area = a * a * ((gap * gap + a * a - b * b) / (2.0 * gap * a)).pacos()
            + b * b * ((gap * gap + b * b - a * a) / (2.0 * gap * b)).pacos()
            - 0.5 * ((a + b - gap) * (gap + a - b) * (gap - a + b) * (gap + a + b)).sqrt();
        2.0 * pi * ring * area
    };
    let ball = |r: f64| 4.0 / 3.0 * pi * r * r * r;
    let balls_lens = |r: f64| pi * (4.0 * r + gap) * (2.0 * r - gap) * (2.0 * r - gap) / 12.0;
    let exact = (4.0 * tube(10.0) - 3.0 * lens(10.0, 10.0))
        - (tube(10.0) + 3.0 * tube(7.5) - 2.0 * lens(10.0, 7.5))
        + (4.0 * ball(10.0) - 3.0 * balls_lens(10.0))
        - 4.0 * ball(7.5);
    assert!(
        (made - exact).abs() <= slack,
        "{seed}: {made} is not {exact}"
    );
    // The layer, on the solid as it is before the shell (group 4) takes it.
    let mut before = replayed_before(seed, 4);
    let id = |name: &str| {
        before
            .names()
            .iter()
            .find(|(_, n)| n.as_str() == name)
            .map(|(id, _)| id.clone())
            .unwrap_or_else(|| panic!("{seed}: no feature {name}"))
    };
    let open = format!("{}:copy(2)/{}:face(0)", id("N3"), id("N0"));
    let solid = body_named(&mut before, seed, "N3");
    let names: Vec<String> = solid["faceNames"]
        .as_array()
        .unwrap()
        .iter()
        .map(|n| n.as_str().unwrap().to_string())
        .collect();
    assert!(names.contains(&open), "{seed}: no face {open} in {names:?}");
    let mut kept: Vec<String> = Vec::new();
    for name in names {
        if name != open && !kept.contains(&name) {
            kept.push(name);
        }
    }
    before
        .query(
            "feature.thicken",
            &serde_json::json!({"name": "Layer", "faces": kept, "thickness": 2.5, "side": "inside"}),
        )
        .unwrap_or_else(|| panic!("{seed}: the layer was not made"));
    let layer = body_named(&mut before, seed, "Layer");
    let want = layer["volume"].as_f64().unwrap();
    let slack = slack + 1e-6 * layer["area"].as_f64().unwrap();
    assert!((made - want).abs() <= slack, "{seed}: {made} is not {want}");
}
