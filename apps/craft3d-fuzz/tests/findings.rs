//! Random designs the nightly run found wrong, replayed from their
//! shrunk reproducers (`findings/<seed>.json`, as `craft3d-fuzz check FILE`
//! takes them) with every oracle on, as the nightly runs them: each must
//! end without a finding, every group accepted as it was.
//!
//! - 20814570 (`cut-below`, every nightly from 0.3.0 to 2026-12-02;
//!   docs/design/plane-cut.md › *Findings*): a torus's top cut 12.6
//!   tolerances under it, then a plane across the crescent in two places
//!   19 apart. The cut is right; `measure.below` refused it, "a face in the
//!   plane whose loops enclose no area": the section's sums were taken
//!   along the edges' curves alone, which end up to 0.08 tolerances off
//!   their vertices, about a point 9.6 from each lens. The loops are closed
//!   at their vertices now (`craft3d_kernel::below`, `cap_sums`).

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use craft3d_fuzz::runner::Applied;
use craft3d_fuzz::{Deep, Design, Options, Runner};
use std::path::PathBuf;

/// Replays `seed` as the nightly runs a design, and its report.
fn replay(seed: &str) -> craft3d_fuzz::Report {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/findings")
        .join(format!("{seed}.json"));
    let value: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
    let design = Design::from_json(&value).unwrap();
    let options = Options {
        deep: Deep::EveryGroup,
        identities: true,
        determinism: true,
        scratch: PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!("findings-{seed}")),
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

/// Every group built, both cuts changed their target, and every plane of
/// both held to `measure.below`.
#[test]
fn a_crescent_cut_across_in_two_places_is_measured() {
    let report = replay("20814570");
    assert!(report.refused.is_empty(), "{:?}", report.refused);
    assert_eq!((report.groups, report.accepted), (4, 4));
    assert_eq!((report.cuts_changed, report.cuts_unchanged), (2, 0));
    assert_eq!(report.cut_below.checked, 2, "{:?}", report.cut_below);
    assert_eq!(report.cut_below.skipped, 0, "{:?}", report.cut_below);
}
