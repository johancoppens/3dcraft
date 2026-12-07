//! Booleans of faces on one surface of revolution (2026-12-07): sectors
//! of one horn torus (a circle that touches the axis, turned through part
//! of a turn) about their own axis, overlapping, abutting, one inside the
//! other, and apart but for the pole. Their curved faces are proven one
//! surface (`craft3d_geom::swept`) and taken as faces on one surface,
//! without a march: held to Pappus where a body is built, to the
//! zero-thickness refusal where parts touch at the pole, at three scales,
//! on a turned plane about a slanted axis, from either side; each answer
//! in about a second at most (a test build), where before it took from 13
//! s to 21 minutes (`docs/design/booleans.md` › *Faces on one surface of
//! revolution*).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::{BooleanOp, boolean};
use craft3d_kernel::profile::{Curve2, SketchCurve, detect_profiles};
use craft3d_kernel::revolve::revolve;
use craft3d_math::{Frame, Portable, Tolerance, Transform, Vec3};
use craft3d_topo::{Body, check, mass_properties};
use std::f64::consts::{FRAC_PI_2, PI};
use std::time::Instant;

/// A plane, an axis in it (a point and a direction in the plane's x, y),
/// and the side of the axis the profile is on.
#[derive(Clone, Copy, Debug)]
struct Setting {
    plane: Frame,
    point: [f64; 2],
    direction: [f64; 2],
    side: f64,
}

fn settings(k: f64) -> Vec<Setting> {
    let turned = Frame::new(
        Vec3::new(3.0 * k, -2.0 * k, 5.0 * k),
        Vec3::new(1.0, 2.0, 3.0),
        Vec3::new(1.0, 0.0, 0.2),
    )
    .unwrap();
    let mut out = Vec::new();
    for side in [1.0, -1.0] {
        out.push(Setting {
            plane: Frame::WORLD,
            point: [0.0, 0.0],
            direction: [0.0, 1.0],
            side,
        });
        out.push(Setting {
            plane: turned,
            point: [-2.0 * k, 0.5 * k],
            direction: [-1.0, 0.4],
            side,
        });
    }
    out
}

fn tolerance(k: f64) -> Tolerance {
    Tolerance::new(1e-6 * k, 1e-9).unwrap()
}

/// The circle of radius 2k whose centre is 2k from the axis (it touches
/// it), turned from `from` to `to`.
fn sector(k: f64, s: &Setting, from: f64, to: f64) -> Body {
    let length = s.direction[0].phypot(s.direction[1]);
    let d = [s.direction[0] / length, s.direction[1] / length];
    let left = [-d[1] * s.side, d[0] * s.side];
    let centre = [
        s.point[0] + 2.0 * k * left[0] + 0.3 * k * d[0],
        s.point[1] + 2.0 * k * left[1] + 0.3 * k * d[1],
    ];
    let curves = [SketchCurve {
        id: 7,
        curve: Curve2::Circle {
            center: centre,
            radius: 2.0 * k,
        },
    }];
    let tol = tolerance(k);
    let profiles = detect_profiles(&curves, &tol).unwrap();
    revolve(&profiles, &s.plane, s.point, s.direction, from, to, &tol)
        .unwrap()
        .body
}

/// `body` turned through `angle` about the setting's axis, the way the
/// revolution turns.
fn turned(body: &Body, s: &Setting, angle: f64) -> Body {
    let point = s.plane.point(s.point[0], s.point[1], 0.0);
    let axis = s.plane.vector(s.direction[0], s.direction[1], 0.0);
    body.transformed(&Transform::rotation_about(point, axis, angle).unwrap())
        .unwrap()
}

/// Pappus for the sector through `angle`: the disc (area 4 pi k^2, its
/// centre 2k from the axis) and its rim (length 4 pi k, its centre there
/// too), and the two caps.
fn pappus(k: f64, angle: f64) -> (f64, f64) {
    let volume = 4.0 * PI * k * k * 2.0 * k * angle;
    let area = 4.0 * PI * k * 2.0 * k * angle + 2.0 * 4.0 * PI * k * k;
    (volume, area)
}

/// The boolean, timed: its result, and the seconds it took.
fn run(a: &Body, b: &Body, op: BooleanOp, k: f64) -> (Result<Body, KernelError>, f64) {
    let started = Instant::now();
    let result = boolean(a, b, op, &tolerance(k)).map(|r| r.body);
    (result, started.elapsed().as_secs_f64())
}

fn assert_sector(result: &Result<Body, KernelError>, k: f64, angle: f64, what: &str) {
    let body = result
        .as_ref()
        .unwrap_or_else(|e| panic!("{what}: refused: {e}"));
    assert_eq!(check(body, &tolerance(k)), vec![], "{what}");
    assert_eq!(body.shells.len(), 1, "{what}");
    let mass = mass_properties(body).unwrap_or_else(|e| panic!("{what}: {e}"));
    let (volume, area) = pappus(k, angle);
    assert!(
        (mass.volume - volume).abs() <= 1e-9 * volume,
        "{what}: volume {} for {volume}",
        mass.volume
    );
    assert!(
        (mass.area - area).abs() <= 1e-9 * area,
        "{what}: area {} for {area}",
        mass.area
    );
}

fn assert_touch(result: &Result<Body, KernelError>, what: &str) {
    match result {
        Err(KernelError::ZeroThickness { .. }) => {}
        other => panic!("{what}: not refused as zero thickness: {other:?}"),
    }
}

fn assert_empty(result: &Result<Body, KernelError>, what: &str) {
    match result {
        Err(KernelError::EmptyResult { .. }) => {}
        other => panic!("{what}: not empty: {other:?}"),
    }
}

/// The slowest answer allowed: what a march took before was 13 s at the
/// least, a test build of a body of a few faces does this in well under
/// a second.
const QUICK: f64 = 5.0;

#[test]
fn sectors_of_one_horn_torus_overlap_abut_nest_and_touch_at_the_pole() {
    let mut slowest: (f64, String) = (0.0, String::new());
    for k in [1e-3, 1.0, 1e3] {
        for s in settings(k) {
            let at = |what: &str| format!("scale {k}, {s:?}: {what}");
            let mut timed = |(result, seconds): (Result<Body, KernelError>, f64), what: String| {
                assert!(seconds < QUICK, "{what}: {seconds} s");
                if seconds > slowest.0 {
                    slowest = (seconds, what);
                }
                result
            };
            // Abutting quarters: the half sector.
            let quarter = sector(k, &s, 0.0, FRAC_PI_2);
            let next = turned(&quarter, &s, FRAC_PI_2);
            let half = timed(
                run(&quarter, &next, BooleanOp::Union, k),
                at("quarters joined"),
            );
            assert_sector(&half, k, PI, &at("quarters joined"));
            assert_empty(
                &timed(
                    run(&quarter, &next, BooleanOp::Intersect, k),
                    at("quarters met"),
                ),
                &at("quarters met"),
            );
            let less = timed(
                run(&quarter, &next, BooleanOp::Subtract, k),
                at("quarter less the next"),
            );
            assert_sector(&less, k, FRAC_PI_2, &at("quarter less the next"));
            // Four quarters: the whole turn, which touches itself at the
            // pole.
            let half = half.unwrap();
            let other_half = turned(&half, &s, PI);
            assert_touch(
                &timed(
                    run(&half, &other_half, BooleanOp::Union, k),
                    at("halves joined"),
                ),
                &at("halves joined"),
            );
            // Overlapping: a quarter and a quarter turned on by an eighth
            // (made by the revolution from there, not moved).
            let later = sector(k, &s, PI / 4.0, 3.0 * PI / 4.0);
            assert_sector(
                &timed(
                    run(&quarter, &later, BooleanOp::Union, k),
                    at("overlapping joined"),
                ),
                k,
                3.0 * PI / 4.0,
                &at("overlapping joined"),
            );
            assert_sector(
                &timed(
                    run(&quarter, &later, BooleanOp::Intersect, k),
                    at("overlapping met"),
                ),
                k,
                PI / 4.0,
                &at("overlapping met"),
            );
            assert_sector(
                &timed(
                    run(&quarter, &later, BooleanOp::Subtract, k),
                    at("overlapping less"),
                ),
                k,
                PI / 4.0,
                &at("overlapping less"),
            );
            // One inside the other: a twelfth inside the quarter.
            let inner = sector(k, &s, PI / 6.0, PI / 3.0);
            assert_sector(
                &timed(
                    run(&quarter, &inner, BooleanOp::Union, k),
                    at("inner joined"),
                ),
                k,
                FRAC_PI_2,
                &at("inner joined"),
            );
            assert_sector(
                &timed(
                    run(&quarter, &inner, BooleanOp::Intersect, k),
                    at("inner met"),
                ),
                k,
                PI / 6.0,
                &at("inner met"),
            );
            // What is left of the quarter is two wedges that touch at the
            // pole.
            assert_touch(
                &timed(
                    run(&quarter, &inner, BooleanOp::Subtract, k),
                    at("quarter less inner"),
                ),
                &at("quarter less inner"),
            );
            // Apart but for the pole: sixths a third of a turn apart.
            let sixth = sector(k, &s, 0.0, PI / 3.0);
            let away = turned(&sixth, &s, 2.0 * PI / 3.0);
            assert_touch(
                &timed(run(&sixth, &away, BooleanOp::Union, k), at("sixths joined")),
                &at("sixths joined"),
            );
            assert_empty(
                &timed(
                    run(&sixth, &away, BooleanOp::Intersect, k),
                    at("sixths met"),
                ),
                &at("sixths met"),
            );
            assert_sector(
                &timed(
                    run(&sixth, &away, BooleanOp::Subtract, k),
                    at("sixth less the other"),
                ),
                k,
                PI / 3.0,
                &at("sixth less the other"),
            );
        }
    }
    println!("slowest: {:.3} s, {}", slowest.0, slowest.1);
}
