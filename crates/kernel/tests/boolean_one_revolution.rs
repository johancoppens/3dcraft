//! Booleans of faces on one surface of revolution (2026-12-07): sectors
//! of one horn torus (a circle that touches the axis, turned through part
//! of a turn) about their own axis, overlapping, abutting (patterns of
//! two, three and four quarters), one inside the other, mirrored in the
//! plane of an end (2026-12-08), and apart but for the pole. Their curved
//! faces are proven one surface (`craft3d_geom::swept`) and taken as faces
//! on one surface, without a march; a cap's plane through the axis away
//! from a face's turn meets it only at its pole (`pole_touch`). Held to
//! Pappus where a body is built, to the zero-thickness refusal where parts
//! touch at the pole, at three scales, from either side, about the world
//! plane's y axis and (copies that abut, a mirror image, sixths apart) on a
//! turned plane about a slanted axis; each answer in a second or two in
//! release, where before it took from 13 s to 21 minutes
//! (`docs/design/booleans.md` › *Faces on one surface of revolution*). The
//! rest on the turned plane is owed (`sectors_on_a_turned_plane_owed`).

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
/// The boolean, timed and counted: its result, the seconds it took and
/// the work it asked for (`craft3d_geom::allowance::asked`, the same on
/// every run and machine).
fn run(a: &Body, b: &Body, op: BooleanOp, k: f64) -> (Result<Body, KernelError>, f64, u64) {
    let started = Instant::now();
    let before = craft3d_geom::allowance::asked();
    let result = boolean(a, b, op, &tolerance(k)).map(|r| r.body);
    let asked = craft3d_geom::allowance::asked().saturating_sub(before);
    (result, started.elapsed().as_secs_f64(), asked)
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

/// The slowest answer allowed: a guard against a march that runs for
/// minutes (what a march took before was 13 s to 21 minutes in release,
/// `docs/design/booleans.md` › *Faces on one surface of revolution*), not
/// the measure of what a case costs, since the time moves with the build
/// and with what else the machine runs. The slowest case took 2.8 to 3.0 s
/// in a release build, and once 60.1 s in the build `cargo xtask ci`
/// tests, which is not a release build and runs this file beside the
/// other test binaries. The bound that is the same on every run and
/// machine is the count of work below.
const QUICK: f64 = 120.0;

/// The most work a case may ask for: two hundred million units of the
/// ledger, the same on every run and machine (the time above is not). The
/// march these cases took before asked from 220 million (the sixths) to
/// ten billion (the quarters); the dearest case here asks 41.8 million
/// (Check 47980471518), so the bound leaves nearly five times that, and
/// the test prints its dearest case.
const WORK: u64 = 200_000_000;

/// What a boolean is held to.
#[derive(Clone, Copy, Debug)]
enum Expect {
    /// A sector through this angle (Pappus).
    Sector(f64),
    /// Refused as zero thickness: parts that touch at the pole.
    Touch,
    /// Refused as empty.
    Empty,
}

/// `body` mirrored in the plane through the axis a quarter turn on from
/// where the revolution starts (the plane of a quarter sector's end).
fn mirrored_at_quarter(body: &Body, s: &Setting) -> Body {
    let length = s.direction[0].phypot(s.direction[1]);
    let d = [s.direction[0] / length, s.direction[1] / length];
    let towards = s.plane.vector(-d[1] * s.side, d[0] * s.side, 0.0);
    let point = s.plane.point(s.point[0], s.point[1], 0.0);
    body.transformed(&Transform::mirror(point, towards).unwrap())
        .unwrap()
}

/// Runs `case`; what it panicked with, if it did.
fn failed(case: impl FnOnce()) -> Option<String> {
    let caught = std::panic::catch_unwind(std::panic::AssertUnwindSafe(case)).err()?;
    Some(
        caught
            .downcast_ref::<String>()
            .cloned()
            .or_else(|| caught.downcast_ref::<&str>().map(|s| (*s).to_string()))
            .unwrap_or_default(),
    )
}

/// Which of the cases [`cases`] runs.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Which {
    /// Those that hold in every setting: copies that abut (two quarters),
    /// a quarter and its mirror image, sixths apart but for the pole.
    Everywhere,
    /// Those that hold about the world plane's y axis and are owed on a
    /// turned plane about a slanted axis (`sectors_on_a_turned_plane_owed`):
    /// patterns of three and four quarters and of two halves, overlapping
    /// copies, one inside the other, sectors of 100 degrees a third of a
    /// turn apart.
    AboutTheWorldAxis,
}

/// Runs the cases `which` in setting `s` at scale `k`, each timed and held
/// to what it should give; every failure is added to `failures`.
fn cases(
    k: f64,
    s: &Setting,
    which: Which,
    failures: &mut Vec<String>,
    slowest: &mut (f64, u64, String),
) {
    let at = |what: &str| format!("scale {k}, {s:?}: {what}");
    let mut case = |what: &str, a: &Body, b: &Body, op: BooleanOp, expect: Expect| {
        let what = at(what);
        let (result, seconds, asked) = run(a, b, op, k);
        if seconds > slowest.0 {
            slowest.0 = seconds;
            slowest.2.clone_from(&what);
        }
        slowest.1 = slowest.1.max(asked);
        failures.extend(failed(|| {
            assert!(seconds < QUICK, "{what}: {seconds} s");
            assert!(asked <= WORK, "{what}: asked {asked} units of work");
            match expect {
                Expect::Sector(angle) => assert_sector(&result, k, angle, &what),
                Expect::Touch => assert_touch(&result, &what),
                Expect::Empty => assert_empty(&result, &what),
            }
        }));
        result.ok()
    };
    let union = BooleanOp::Union;
    let quarter = sector(k, s, 0.0, FRAC_PI_2);
    let second = turned(&quarter, s, FRAC_PI_2);
    if which == Which::Everywhere {
        // Abutting quarters: the half sector.
        case(
            "quarters joined",
            &quarter,
            &second,
            union,
            Expect::Sector(PI),
        );
        case(
            "quarters met",
            &quarter,
            &second,
            BooleanOp::Intersect,
            Expect::Empty,
        );
        case(
            "quarter less the next",
            &quarter,
            &second,
            BooleanOp::Subtract,
            Expect::Sector(FRAC_PI_2),
        );
        // The quarter mirrored in the plane of its end: the half.
        let mirrored = mirrored_at_quarter(&quarter, s);
        case(
            "quarter and its mirror image joined",
            &quarter,
            &mirrored,
            union,
            Expect::Sector(PI),
        );
        case(
            "quarter and its mirror image met",
            &quarter,
            &mirrored,
            BooleanOp::Intersect,
            Expect::Empty,
        );
        case(
            "quarter less its mirror image",
            &quarter,
            &mirrored,
            BooleanOp::Subtract,
            Expect::Sector(FRAC_PI_2),
        );
        // Apart but for the pole: sixths a third of a turn apart.
        let sixth = sector(k, s, 0.0, PI / 3.0);
        let away = turned(&sixth, s, 2.0 * PI / 3.0);
        case("sixths joined", &sixth, &away, union, Expect::Touch);
        case(
            "sixths met",
            &sixth,
            &away,
            BooleanOp::Intersect,
            Expect::Empty,
        );
        case(
            "sixth less the other",
            &sixth,
            &away,
            BooleanOp::Subtract,
            Expect::Sector(PI / 3.0),
        );
        return;
    }
    // A pattern of three quarters, three quarters of a turn; of four, the
    // whole turn, which touches itself at the pole; two halves the same.
    let half = case(
        "quarters joined, for the patterns",
        &quarter,
        &second,
        union,
        Expect::Sector(PI),
    );
    if let Some(half) = &half {
        let third = turned(&quarter, s, PI);
        let three = case(
            "three quarters",
            half,
            &third,
            union,
            Expect::Sector(1.5 * PI),
        );
        if let Some(three) = &three {
            let fourth = turned(&quarter, s, 1.5 * PI);
            case("four quarters", three, &fourth, union, Expect::Touch);
        }
        let other_half = turned(half, s, PI);
        case("halves joined", half, &other_half, union, Expect::Touch);
    }
    // Overlapping: a quarter and a quarter turned on by an eighth (made by
    // the revolution from there, not moved).
    let later = sector(k, s, PI / 4.0, 3.0 * PI / 4.0);
    case(
        "overlapping joined",
        &quarter,
        &later,
        union,
        Expect::Sector(3.0 * PI / 4.0),
    );
    case(
        "overlapping met",
        &quarter,
        &later,
        BooleanOp::Intersect,
        Expect::Sector(PI / 4.0),
    );
    case(
        "overlapping less",
        &quarter,
        &later,
        BooleanOp::Subtract,
        Expect::Sector(PI / 4.0),
    );
    // One inside the other: a twelfth inside the quarter. What is left of
    // the quarter is two wedges that touch at the pole.
    let inner = sector(k, s, PI / 6.0, PI / 3.0);
    case(
        "inner joined",
        &quarter,
        &inner,
        union,
        Expect::Sector(FRAC_PI_2),
    );
    case(
        "inner met",
        &quarter,
        &inner,
        BooleanOp::Intersect,
        Expect::Sector(PI / 6.0),
    );
    case(
        "quarter less inner",
        &quarter,
        &inner,
        BooleanOp::Subtract,
        Expect::Touch,
    );
    // Sectors of 100 degrees a third of a turn apart (a pattern of three):
    // they meet only at the pole.
    let hundred = sector(k, s, 0.0, 100.0 * PI / 180.0);
    let next_hundred = turned(&hundred, s, 2.0 * PI / 3.0);
    case(
        "100 degrees, a third of a turn apart, joined",
        &hundred,
        &next_hundred,
        union,
        Expect::Touch,
    );
    case(
        "100 degrees, a third of a turn apart, met",
        &hundred,
        &next_hundred,
        BooleanOp::Intersect,
        Expect::Empty,
    );
}

/// The review's patterns (2026-12-08) among them: copies about the axis
/// that abut (two, three and four quarters, the last the whole turn,
/// pinched at the pole), a quarter and its mirror image in the plane of
/// its end, two halves, and sectors of 100 degrees a third of a turn
/// apart, which meet only at the pole. Every case is run and every
/// failure listed.
#[test]
fn sectors_of_one_horn_torus_overlap_abut_nest_and_touch_at_the_pole() {
    let mut failures: Vec<String> = Vec::new();
    let mut slowest: (f64, u64, String) = (0.0, 0, String::new());
    for k in [1e-3, 1.0, 1e3] {
        for s in settings(k) {
            cases(k, &s, Which::Everywhere, &mut failures, &mut slowest);
            if s.plane == Frame::WORLD {
                cases(k, &s, Which::AboutTheWorldAxis, &mut failures, &mut slowest);
            }
        }
    }
    println!(
        "slowest: {:.3} s, {}; the dearest case asked {} units",
        slowest.0, slowest.2, slowest.1
    );
    assert!(
        failures.is_empty(),
        "{} failed: {failures:#?}",
        failures.len()
    );
}

/// Owed, found by the test above (2026-12-08): on a turned plane about a
/// slanted axis off its origin, at every scale and from either side,
/// overlapping copies, one inside the other and sectors of 100 degrees a
/// third of a turn apart are refused as *"surfaces that touch along a
/// curve, or with more than second-order contact, without a closed form"*,
/// for a cap's plane through the axis and the other copy's curved face,
/// which it crosses along a meridian into the pole, where the face's cusp
/// lies along the axis in the plane; and three quarters (scales 1e-3 and
/// 1, one side) and two halves (scale 1, one side) as the side of a face
/// not told beside its cusp (until 2026-12-08 in the words of a bug,
/// Check 47956405156; pinned by `beside_the_cusp_the_side_not_told_is_said`). The
/// same about the world plane's y axis is built (or refused as zero
/// thickness) as it should be. Run by hand (`--ignored --nocapture`): it
/// lists every case that fails.
#[test]
#[ignore = "owed: a cap through the axis crossing a horn's face into its pole, and the nearest point beside the cusp, on a turned plane"]
fn sectors_on_a_turned_plane_owed() {
    let mut failures: Vec<String> = Vec::new();
    let mut slowest: (f64, u64, String) = (0.0, 0, String::new());
    for k in [1e-3, 1.0, 1e3] {
        for s in settings(k) {
            if s.plane != Frame::WORLD {
                cases(k, &s, Which::AboutTheWorldAxis, &mut failures, &mut slowest);
            }
        }
    }
    println!("{} failed: {failures:#?}", failures.len());
    assert!(failures.is_empty());
}

/// The words of the refusal where the side of a face beside the point it
/// pinches to could not be told (`hits::SIDE_UNKNOWN`).
const SIDE_UNKNOWN: &str = "which side of a curved face a curve passes on could not be told";

/// Pinned (the review of 2026-12-08): on the turned plane about its own y
/// axis (the reviewer's setting) and about this file's slanted axis, eight
/// joins and meets of copies that abut, or of a quarter and its image in
/// the plane of its start, were refused in the words of a bug (*"… a
/// freeform … surface that was not indexed for booleans"*), where the
/// nearest point of a face beside the point it pinches to was not found,
/// or has no normal there (Checks 47956405156, 47977255005). They are
/// refused in true words now. Should one be built, it is held to Pappus
/// in place of its pin here.
#[test]
fn beside_the_cusp_the_side_not_told_is_said() {
    let union = BooleanOp::Union;
    let mut failures: Vec<String> = Vec::new();
    for (k, setting, side) in [
        (1e-3, "its y axis", -1.0),
        (1.0, "its y axis", 1.0),
        (1e3, "its y axis", 1.0),
        (1e-3, "slanted", 1.0),
        (1.0, "slanted", 1.0),
    ] {
        let s = Setting {
            plane: settings(k)[1].plane,
            point: if setting == "slanted" {
                [-2.0 * k, 0.5 * k]
            } else {
                [0.0, 0.0]
            },
            direction: if setting == "slanted" {
                [-1.0, 0.4]
            } else {
                [0.0, 1.0]
            },
            side,
        };
        let at = |what: &str| format!("scale {k}, turned plane, {setting}, side {side}: {what}");
        let pinned = |what: &str, result: &Result<Body, KernelError>| match result {
            Err(KernelError::Unsupported { reason, faces, .. })
                if reason.contains(SIDE_UNKNOWN) && !faces.is_empty() =>
            {
                None
            }
            Err(other) => Some(format!("{}: refused otherwise: {other}", at(what))),
            Ok(_) => Some(format!("{}: built", at(what))),
        };
        let quarter = sector(k, &s, 0.0, FRAC_PI_2);
        let second = turned(&quarter, &s, FRAC_PI_2);
        let half = run(&quarter, &second, union, k).0;
        if (k, setting) == (1.0, "its y axis") {
            failures.extend(pinned("quarters joined", &half));
            continue;
        }
        if (k, setting) == (1e3, "its y axis") {
            let point = s.plane.point(s.point[0], s.point[1], 0.0);
            let image = quarter
                .transformed(&Transform::mirror(point, s.plane.z()).unwrap())
                .unwrap();
            for (what, op) in [
                (
                    "quarter and its image in the plane of its start, joined",
                    union,
                ),
                (
                    "quarter and its image in the plane of its start, met",
                    BooleanOp::Intersect,
                ),
            ] {
                failures.extend(pinned(what, &run(&quarter, &image, op, k).0));
            }
        }
        let Ok(half) = half else {
            failures.push(at("quarters joined, on the way: refused"));
            continue;
        };
        if (k, setting) == (1.0, "slanted") {
            let other = turned(&half, &s, PI);
            failures.extend(pinned("halves joined", &run(&half, &other, union, k).0));
        }
        let three = run(&half, &turned(&quarter, &s, PI), union, k).0;
        if setting == "slanted" {
            failures.extend(pinned("three quarters", &three));
            continue;
        }
        let Ok(three) = three else {
            failures.push(at("three quarters, on the way: refused"));
            continue;
        };
        let fourth = turned(&quarter, &s, 1.5 * PI);
        failures.extend(pinned("four quarters", &run(&three, &fourth, union, k).0));
    }
    assert!(failures.is_empty(), "{failures:#?}");
}
