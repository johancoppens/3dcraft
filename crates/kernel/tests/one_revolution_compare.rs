//! What a boolean of sectors of one horn torus gives, printed so that two
//! builds can be compared bit for bit (2026-12-07): the sectors drawn as
//! two arcs (as `main` builds them), about their own axis, overlapping,
//! one inside the other, abutting and apart. Run by hand on both builds
//! and compare the `COMPARE` lines (the bound of work given does not stop
//! a march, which asks for none: `main` marched the overlapping pair for
//! 24 and 30 minutes, Check 47924864523):
//!
//! `cargo test -p craft3d-kernel --release --test one_revolution_compare -- --ignored --nocapture --test-threads=1`

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_kernel::boolean::{BooleanOp, boolean};
use craft3d_kernel::profile::{Curve2, SketchCurve, detect_profiles};
use craft3d_kernel::revolve::revolve;
use craft3d_math::{Frame, Tolerance, Transform, Vec3};
use craft3d_topo::{Body, mass_properties};
use std::f64::consts::{FRAC_PI_2, PI};
use std::time::Instant;

fn tolerance() -> Tolerance {
    Tolerance::new(1e-6, 1e-9).unwrap()
}

/// The circle of radius 2 about (2, 0.3) as two arcs that meet on the
/// sketch's y axis, turned about it from `from` to `to`.
fn sector(from: f64, to: f64) -> Body {
    let curves = [
        SketchCurve {
            id: 1,
            curve: Curve2::Arc {
                center: [2.0, 0.3],
                start: [0.0, 0.3],
                end: [4.0, 0.3],
            },
        },
        SketchCurve {
            id: 2,
            curve: Curve2::Arc {
                center: [2.0, 0.3],
                start: [4.0, 0.3],
                end: [0.0, 0.3],
            },
        },
    ];
    let tol = tolerance();
    let profiles = detect_profiles(&curves, &tol).unwrap();
    revolve(
        &profiles,
        &Frame::WORLD,
        [0.0, 0.0],
        [0.0, 1.0],
        from,
        to,
        &tol,
    )
    .unwrap()
    .body
}

fn turned(body: &Body, angle: f64) -> Body {
    body.transformed(&Transform::rotation_about(Vec3::ZERO, Vec3::Y, angle).unwrap())
        .unwrap()
}

/// FNV-1a of the body written out in full (every number to the bit).
fn digest(body: &Body) -> u64 {
    let text = format!("{body:?}");
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    for byte in text.bytes() {
        hash ^= u64::from(byte);
        hash = hash.wrapping_mul(0x0100_0000_01b3);
    }
    hash
}

fn compare(case: &str, a: &Body, b: &Body) {
    for (op, name) in [
        (BooleanOp::Union, "union"),
        (BooleanOp::Intersect, "intersect"),
        (BooleanOp::Subtract, "subtract"),
    ] {
        let started = Instant::now();
        let result =
            craft3d_geom::allowance::within(300_000_000, || boolean(a, b, op, &tolerance()));
        let seconds = started.elapsed().as_secs_f64();
        let said = match &result {
            Ok(r) => format!(
                "built {:016x}, {} faces, volume {:?}",
                digest(&r.body),
                r.body.faces.len(),
                mass_properties(&r.body).map(|m| m.volume).ok()
            ),
            Err(e) => format!("refused: {e}"),
        };
        println!("COMPARE {case} {name}: {said} ({seconds:.3} s)");
    }
}

/// A sector against itself, made again or made elsewhere and turned back:
/// where `main` may build through its own look for faces that lie on one
/// another.
#[test]
#[ignore = "a comparison of two builds, run by hand"]
fn sectors_of_one_horn_torus_compared_the_same() {
    let quarter = sector(0.0, FRAC_PI_2);
    compare("the same", &quarter, &sector(0.0, FRAC_PI_2));
    compare(
        "the same, turned back",
        &quarter,
        &turned(&sector(-1.0, FRAC_PI_2 - 1.0), 1.0),
    );
}

/// One sector inside the other: `main` refused each after 9 to 15 minutes
/// (Check 47945414384, *"the surfaces are tangent or nearly coincident
/// over too large an area to intersect"*).
#[test]
#[ignore = "a comparison of two builds, run by hand"]
fn sectors_of_one_horn_torus_compared_one_inside_the_other() {
    let quarter = sector(0.0, FRAC_PI_2);
    compare("inside", &quarter, &sector(PI / 6.0, PI / 3.0));
    compare("around", &sector(PI / 6.0, PI / 3.0), &quarter);
}

/// Where `main` marches for many minutes (the overlapping pair 24 and 30
/// minutes, Check 47924864523): run on the branch.
#[test]
#[ignore = "a comparison of two builds, run by hand"]
fn sectors_of_one_horn_torus_compared_where_main_marches() {
    let quarter = sector(0.0, FRAC_PI_2);
    compare("overlapping", &quarter, &sector(PI / 4.0, 3.0 * PI / 4.0));
    compare("overlapping, moved", &quarter, &turned(&quarter, PI / 4.0));
    compare("abutting", &quarter, &turned(&quarter, FRAC_PI_2));
    let sixth = sector(0.0, PI / 3.0);
    compare("apart", &sixth, &turned(&sixth, 2.0 * PI / 3.0));
}
