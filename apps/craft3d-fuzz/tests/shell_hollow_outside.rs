//! Random designs whose shell's hollow passes through itself outside the
//! solid (2026-12-02; docs/design/face-operations.md › *Wrong bodies the
//! review found on main* › *A body taken from another solid*): cones
//! patterned about a point all their rims pass through, shelled open at
//! their bases. The hollow cannot keep the vertex where every cone and
//! the base meet and places it beyond the moved open face, the cone walls
//! through that face there; the shell, the solid less the hollow, takes
//! nothing from beyond the solid and is right. Candidate l refused both
//! (*two faces that border each other would cross away from where they
//! meet … what fits is below 0.0000721216 mm*, and *0.000013709 mm*);
//! `main` built them, and the review of candidate l measured `main`'s
//! shells equal to the source less the union of its cones each offset
//! inward (4 310.649 168 74 and 126.911 305 35, to 2.7e-11 and 6.9e-11).
//! Every group as `main` ran it, the shells built, held to the deep check
//! and of `main`'s volumes.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_fuzz::{Deep, Generator, Options, Setup, run_seed};
use std::path::PathBuf;

/// Seed 20832818: six cones of radius 10 and height 15 pointing down,
/// shelled 2.5 open at their flat top (group 4, `N4`); of seven groups
/// five built, a sketch on a cone face and a fillet of a tangent edge
/// refused (as on `main`).
#[test]
fn six_cones_shelled_open_at_their_top_are_built() {
    built("20832818", 20832818, 4, "N4", 4310.64916874473, (7, 5));
}

/// Seed 20844886: three cones of radius 2.5 and height 20, shelled 0.3125
/// open at their base (group 6, `N6`); of eleven groups ten built, a
/// plane cut that leaves nothing refused (as on `main`).
#[test]
fn three_cones_shelled_open_at_their_base_are_built() {
    built("20844886", 20844886, 6, "N6", 126.91130535081, (11, 10));
}

/// The seed's design run as the large run runs it, every group checked
/// deep: no finding, `groups` groups of which `accepted` built, the shell
/// (group `group`, the feature `name`) among them, of the volume `volume`
/// that `main` built.
#[track_caller]
fn built(tag: &str, seed: u64, group: usize, name: &str, volume: f64, counts: (usize, usize)) {
    let setup = Setup {
        seed,
        scale: Generator::scale_of(seed),
    };
    let options = Options {
        deep: Deep::EveryGroup,
        identities: true,
        determinism: false,
        scratch: PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("shell-hollow-outside"),
    };
    let (_, mut runner) = run_seed(setup, options, &mut |_| {}).unwrap();
    let report = &runner.report;
    for refused in &report.refused {
        eprintln!("{tag}: group {} refused: {}", refused.group, refused.reason);
    }
    assert!(report.finding.is_none(), "{tag}: {:?}", report.finding);
    assert!(
        report.refused.iter().all(|refused| refused.group != group),
        "{tag}: the shell is refused: {:?}",
        report.refused
    );
    assert_eq!((report.groups, report.accepted), counts, "{tag}");
    let measure = runner
        .query("document.measure", &serde_json::json!({"feature": name}))
        .unwrap();
    let got = measure["volume"].as_f64().unwrap();
    eprintln!("{tag}: {name} built, volume {got} against main's {volume}");
    assert!(
        (got - volume).abs() <= 1e-8 * volume,
        "{tag}: {got} against main's {volume}"
    );
}
