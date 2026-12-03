//! Random designs of the nightly run 47002440004 whose boolean was refused
//! where it should not have been, replayed from their designs up to that
//! group (`refusals/<seed>.json`, as `craft3d-fuzz check FILE` takes them)
//! with every oracle on, as the nightly runs them: each must end without
//! a finding, the group built or refused in the words that are true of it
//! (docs/design/booleans.md › *Two faces of one operand joined through a
//! face of the other*, *Two edges of a face within the tolerance of each
//! other from a vertex they leave tangent*).
//!
//! - The boolean's own check refused a union the merge had made of two
//!   faces of one operand and a face of the other, the far face out of
//!   the other's reach no longer as it was: 20835318, 20811242, 20846790
//!   and 20845184 are built now; 20817664's two instances touch (zero
//!   thickness); 20790545's fillet is built on its first edge and refused
//!   on its second, where it does not end cleanly.
//! - A face whose loop ran along an arc and straight back (two of its
//!   edges one arc for a while from a vertex they leave tangent) was
//!   refused as one that could not be divided into regions: 20846000,
//!   20838476, 20797167 (a plane cut) and 20796331 (a fillet) are built
//!   now; 20797613's union and 20792985's pattern have parts that touch
//!   (zero thickness).

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use craft3d_fuzz::runner::Applied;
use craft3d_fuzz::{Deep, Design, Options, Report, Runner};
use std::path::PathBuf;

/// Replays `seed` as the nightly runs a design, and its report.
fn replay(seed: u64) -> Report {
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
    runner.report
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
