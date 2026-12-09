//! Random designs whose refusal of one fillet took half a minute to two
//! minutes to find, replayed up to that fillet from their designs
//! (`dear/<seed>.json`), with the work it asks for counted
//! (`craft3d_geom::allowance::asked`, the ledger: an evaluation of a
//! freeform curve or surface is a unit, charged whether it was worked
//! out or answered from a cache, so what a fillet asks for is the same
//! on every machine, on every run and whatever ran before in the
//! process, and a bound on it is a bound on the time that does not
//! depend on the machine; of a whole replay 280 units in 44.5 million
//! were seen to differ, outside the fillets: the last test). Not the
//! count (`allowance::spent`), which these tests read for a day: a
//! cache's hit is not counted there, and the same fillet counted 4 to
//! 40 % less the second time in one process (the review of 2026-12-04).
//!
//! Found on 2026-12-03, the day a fillet whose torus reaches its own axis
//! was first built instead of refused at once (docs/design/blends.md ›
//! *A fillet whose torus reaches its own axis* › *What a refusal may
//! cost*): the search for what fits builds a size dozens of times, and
//! where every build is dear a refusal cost what all of them cost.
//!
//! - 20805194: a hollow cone, the rim of its base and a rim inside it
//!   rounded 5 in one feature. 101 to 141 s, about 650 million units of
//!   the count: the
//!   first round, at the radius that puts its ball on the rim's axis,
//!   came through the wall, and the second tool was cut into what was
//!   left, six times.
//! - 20794433: three rods, two rims rounded, then three more rims
//!   rounded 5: 27 to 35 s, a search of 25 builds on a body with spline
//!   faces.
//! - 20795747: a rod with a bite out of its side, the rims of its wall
//!   rounded 5000 (of 6250): 31 to 34 s, a search of 27 builds of rounds
//!   that nearly meet, ring tori alone.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use craft3d_fuzz::runner::Applied;
use craft3d_fuzz::{Deep, Design, Options, Runner};
use std::path::PathBuf;

/// Replays the design of `seed`; what its last group was refused with,
/// and the work the whole replay asked for.
fn replay(seed: &str) -> (String, u64) {
    let (reason, work, _) = replayed(seed);
    (reason, work)
}

/// [`replay`], and the work the last group alone asked for (the fillet
/// that is refused).
fn replayed(seed: &str) -> (String, u64, u64) {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/dear")
        .join(format!("{seed}.json"));
    let value: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
    let design = Design::from_json(&value).unwrap();
    let options = Options {
        deep: Deep::AtEnd,
        identities: false,
        determinism: false,
        scratch: PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!("dear-{seed}")),
    };
    let before = craft3d_geom::allowance::asked();
    let counted = craft3d_geom::allowance::spent();
    let mut runner = Runner::new(design.setup, options).unwrap();
    let mut last = Applied::Accepted;
    let mut at_last = before;
    for group in &design.groups {
        at_last = craft3d_geom::allowance::asked();
        last = runner.apply(group);
        assert!(
            last != Applied::Found,
            "{seed}: {:?}",
            runner.report.finding
        );
    }
    let work = craft3d_geom::allowance::asked() - before;
    let of_last = craft3d_geom::allowance::asked() - at_last;
    assert!(
        last == Applied::Refused,
        "{seed}: its last group is not refused"
    );
    let reason = runner
        .report
        .refused
        .iter()
        .rfind(|r| r.group + 1 == design.groups.len())
        .map(|r| r.reason.clone())
        .expect("the last group's refusal");
    // The count beside the ledger, to be read in a run's output: it is
    // not held to anything.
    let counted = craft3d_geom::allowance::spent() - counted;
    println!("{seed}: work {work} (counted {counted}), of its last group {of_last}: {reason}");
    (reason, work, of_last)
}

/// The most work a replay may ask for: 100 million units, three times
/// the bound on one search for what fits (32.3 million,
/// `blend::fit::SEARCH_WORK`: a search can pass it by a build, and a
/// design has more than one fillet). Measured 2026-12-04 at the head, in
/// the ledger's units (Check 47260419663): 28 083 655, 44 509 085 and
/// 45 447 213 for 20805194, 20794433 and 20795747 (the first two's
/// searches, 27.95 and 36.75 million, end by themselves; the third's is
/// stopped at the bound), the third the same to the unit in four replays
/// in one process. Before the bound, in the count: 630, 280 and 636
/// million (166 s). On 2026-12-08 (Check 48142166384, check/spline-on-spline
/// merged with main 573ed8b9): 28 386 568, 44 532 433 and 42 037 130 (the
/// boxes of a long spline edge by its stretches spare nearest points in
/// every boolean, `boolean/outline.rs` › `chunk_boxes`).
const MOST_WORK: u64 = 100_000_000;

const UNSEARCHED: &str =
    "what size would fit was not found: the search for it was stopped at its bound on work";

#[test]
fn a_round_that_comes_through_a_wall_is_refused_before_the_next_is_cut_in() {
    let (reason, work) = replay("20805194");
    assert!(!reason.contains("axis of revolution"), "{reason}");
    assert!(work <= MOST_WORK, "{work} units of work");
}

#[test]
fn a_search_on_a_body_with_spline_faces_stops_at_its_bound() {
    let (reason, work) = replay("20794433");
    assert!(!reason.contains("axis of revolution"), "{reason}");
    assert!(work <= MOST_WORK, "{work} units of work");
}

#[test]
fn a_search_among_rounds_that_nearly_meet_stops_at_its_bound_and_says_so() {
    let (reason, work) = replay("20795747");
    assert!(reason.contains(UNSEARCHED), "{reason}");
    assert!(work <= MOST_WORK, "{work} units of work");
}

/// The same search stops at the same build whatever ran before it in the
/// process: 20795747, whose search ends at its bound on work (ring tori
/// alone), and 20794433, whose search passes the bound in its last build
/// (on a body with spline faces, where the caches answer most), each
/// replayed three times in a row, as it comes (cold, where this test is
/// the process's first), again with the caches of the first replay warm,
/// and again after the caches of intersections and projections are let
/// go. The refusal is the same words each time, and the fillet asked for
/// the same work to the unit: a search that stopped a build sooner or
/// later would have asked for a build less or more. The bound read the
/// count (`allowance::spent`) for a day, in which a cache's hit is not
/// counted (the review of 2026-12-04: the same fillet 4 to 40 % less the
/// second time), so that a search near its bound could name a size in
/// one run and none in the next.
///
/// The work of the whole replay is printed and not held: the first
/// replay of 20794433 in a process asks for 280 units more (44 509 085
/// against 44 508 805), all of them in the group of its first fillet,
/// one that is built (2 048 084 against 2 047 804; Check 47268449821).
/// The kernel's fillet of that rim asks for the same work cold and warm
/// (`crates/kernel/tests/fillet_spindle.rs` ›
/// `the_work_a_fillet_asks_for_is_the_same_cold_and_warm`), so the 280
/// are in what the session does with a feature that is built, not in a
/// blend or its search: owed, docs/design/blends.md.
#[test]
fn the_same_search_stops_at_the_same_build_cold_and_warm() {
    for seed in ["20795747", "20794433"] {
        let first = replayed(seed);
        let warm = replayed(seed);
        craft3d_geom::intersect::forget_kept();
        craft3d_geom::forget_projections();
        let forgotten = replayed(seed);
        assert_eq!(
            first.0.contains(UNSEARCHED),
            seed == "20795747",
            "{seed}: {}",
            first.0
        );
        for (pass, again) in [("warm", &warm), ("forgotten", &forgotten)] {
            assert_eq!(again.0, first.0, "{seed}, {pass}: the refusal");
            assert_eq!(
                again.2, first.2,
                "{seed}, {pass}: the work the fillet asked for"
            );
        }
    }
}
