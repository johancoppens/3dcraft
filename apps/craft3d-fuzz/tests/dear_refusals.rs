//! Random designs whose refusal of one fillet took half a minute to two
//! minutes to find, replayed up to that fillet from their designs
//! (`dear/<seed>.json`), with the work it takes counted
//! (`craft3d_geom::allowance`: an evaluation of a freeform curve or
//! surface is a unit, the same on every machine and every run, so a
//! bound on it is a bound on the time that does not depend on the
//! machine).
//!
//! Found on 2026-12-03, the day a fillet whose torus reaches its own axis
//! was first built instead of refused at once (docs/design/blends.md ›
//! *A fillet whose torus reaches its own axis* › *What a refusal may
//! cost*): the search for what fits builds a size dozens of times, and
//! where every build is dear a refusal cost what all of them cost.
//!
//! - 20805194: a hollow cone, the rim of its base and a rim inside it
//!   rounded 5 in one feature. 101 to 141 s, about 650 million units: the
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
/// and the counted work of the whole replay.
fn replay(seed: &str) -> (String, u64) {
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
    let before = craft3d_geom::allowance::spent();
    let mut runner = Runner::new(design.setup, options).unwrap();
    let mut last = Applied::Accepted;
    for group in &design.groups {
        last = runner.apply(group);
        assert!(
            last != Applied::Found,
            "{seed}: {:?}",
            runner.report.finding
        );
    }
    let work = craft3d_geom::allowance::spent() - before;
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
    println!("{seed}: work {work}: {reason}");
    (reason, work)
}

/// The most counted work a replay may take: 100 million units, three
/// times the bound on one search for what fits (32 million,
/// `blend::fit::SEARCH_WORK`: a search can pass it by a build, and a
/// design has more than one fillet). Measured 2026-12-04 at the head:
/// 27.5, 40.9 and 37.0 million for 20805194, 20794433 and 20795747 (12 s
/// for the three); before the bound 630, 280 and 636 million (166 s).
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
