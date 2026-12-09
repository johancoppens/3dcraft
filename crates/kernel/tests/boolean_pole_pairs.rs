//! Two faces that each pinch to a point, met under a bound of their own
//! (2026-12-08): copies of a horn sector (a circle that touches the axis,
//! turned half a turn) turned about another axis, as random design
//! 20809961 patterns them. Joined two and two they are built, as before;
//! the two joined pairs joined marched one pair of their curved faces for
//! 43 s (437 million units of work) and then refused it as touching along
//! a curve. The pair is held to `POLE_PAIR_WORK` now and refused in its own
//! words when it reaches it (`docs/design/booleans.md` › *Two faces that
//! both have a pole*).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::{BooleanOp, boolean};
use craft3d_kernel::profile::{Curve2, SketchCurve, Spline2, detect_profiles};
use craft3d_kernel::revolve::revolve;
use craft3d_math::{Frame, Tolerance, Transform, Vec3};
use craft3d_topo::{Body, check};
use std::f64::consts::PI;
use std::time::Instant;

fn tolerance(k: f64) -> Tolerance {
    Tolerance::new(1e-6 * k, 1e-9).unwrap()
}

/// The design's sector: in the plane of world y and z (the sketch's x and
/// y), the circle about (y, z) = (5k, 5k) of radius 5k, which touches the
/// sketch's y axis (world z), turned half a turn about it.
fn horn(k: f64) -> Body {
    let plane = Frame::new(
        Vec3::ZERO,
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
    )
    .unwrap();
    let curves = [SketchCurve {
        id: 2,
        curve: Curve2::Circle {
            center: [5.0 * k, 5.0 * k],
            radius: 5.0 * k,
        },
    }];
    let tol = tolerance(k);
    let profiles = detect_profiles(&curves, &tol).unwrap();
    revolve(&profiles, &plane, [0.0, 0.0], [0.0, 1.0], 0.0, PI, &tol)
        .unwrap()
        .body
}

/// Instance `i` of the design's pattern: turned a sixth of a turn `i`
/// times about the line along z through (-5k, 0, 5k), parallel to the
/// sector's own axis and 5k from it.
fn instance(body: &Body, i: u32, k: f64) -> Body {
    let turn = Transform::rotation_about(
        Vec3::new(-5.0 * k, 0.0, 5.0 * k),
        Vec3::new(0.0, 0.0, 1.0),
        f64::from(i) * PI / 3.0,
    )
    .unwrap();
    body.transformed(&turn).unwrap()
}

#[test]
fn copies_of_a_horn_turned_about_another_axis_are_joined_or_refused_at_their_bound() {
    for k in [1.0, 1e3] {
        let tol = tolerance(k);
        let sector = horn(k);
        let copies: Vec<Body> = (0..4).map(|i| instance(&sector, i, k)).collect();
        // Two and two: built, as before.
        let mut joined = Vec::new();
        for pair in [(0, 1), (2, 3)] {
            let started = Instant::now();
            let made = boolean(&copies[pair.0], &copies[pair.1], BooleanOp::Union, &tol)
                .unwrap_or_else(|e| panic!("scale {k}, {pair:?}: {e}"));
            println!(
                "scale {k}, instances {pair:?} joined in {:.3} s",
                started.elapsed().as_secs_f64()
            );
            assert_eq!(check(&made.body, &tol), vec![], "scale {k}, {pair:?}");
            joined.push(made.body);
        }
        // The two joined: refused at the bound of a pair of faces with a
        // pole, in its words, naming the pair.
        let started = Instant::now();
        let refused = boolean(&joined[0], &joined[1], BooleanOp::Union, &tol);
        let seconds = started.elapsed().as_secs_f64();
        println!(
            "scale {k}, (0, 1) and (2, 3) joined: {seconds:.3} s, {:?}",
            refused.as_ref().err()
        );
        match &refused {
            Err(KernelError::Unsupported { reason, faces, .. }) => {
                assert!(
                    reason.contains("each pinch to a point")
                        && reason.contains("are not known to lie on one surface"),
                    "scale {k}: {reason}"
                );
                assert_eq!(faces.len(), 2, "scale {k}");
            }
            Err(other) => panic!("scale {k}: not refused at the pole pair's bound: {other}"),
            Ok(_) => panic!("scale {k}: built"),
        }
    }
}

/// Clamped uniform knots of a cubic spline of `spans` spans.
fn cubic_knots(spans: usize) -> Vec<f64> {
    let mut knots = vec![0.0; 4];
    for i in 1..spans {
        knots.push(i as f64 / spans as f64);
    }
    knots.extend([1.0; 4]);
    knots
}

/// A cubic spline of `spans` spans whose control points lie on `shape`
/// (a point of the plane for each share of the curve) at their Greville
/// abscissae: the spline follows the shape within the shape's curvature
/// over a span.
fn spline_on(id: u64, spans: usize, shape: &dyn Fn(f64) -> [f64; 2]) -> SketchCurve {
    let knots = cubic_knots(spans);
    let control = (0..spans + 3)
        .map(|i| shape((knots[i + 1] + knots[i + 2] + knots[i + 3]) / 3.0))
        .collect();
    SketchCurve {
        id,
        curve: Curve2::Spline(Spline2 {
            degree: 3,
            knots,
            control,
        }),
    }
}

/// Half a turn about the sketch's y axis (world z) of `curves`, in the
/// plane of world y and z, as [`horn`] is turned.
fn turned_half(curves: &[SketchCurve], tol: &Tolerance) -> Body {
    let plane = Frame::new(
        Vec3::ZERO,
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
    )
    .unwrap();
    let profiles = detect_profiles(curves, tol).unwrap();
    revolve(&profiles, &plane, [0.0, 0.0], [0.0, 1.0], 0.0, PI, tol)
        .unwrap()
        .body
}

/// A dome: a cubic spline of `spans` spans from the axis at height 5k out
/// to (5k, 0) along a quarter of an ellipse, the base back to the axis and
/// the axis up: its curved face pinches to a point at the top.
fn spline_dome(k: f64, spans: usize, tol: &Tolerance) -> Body {
    use craft3d_math::Portable;
    let r = 5.0 * k;
    let curves = [
        spline_on(1, spans, &|g| {
            let (s, c) = (g * PI / 2.0).psin_cos();
            [r * s, r * c]
        }),
        SketchCurve {
            id: 2,
            curve: Curve2::Line {
                start: [r, 0.0],
                end: [0.0, 0.0],
            },
        },
        SketchCurve {
            id: 3,
            curve: Curve2::Line {
                start: [0.0, 0.0],
                end: [0.0, r],
            },
        },
    ];
    turned_half(&curves, tol)
}

/// A horn of splines: the circle about (5k, 5k) of radius 5k that touches
/// the axis at (0, 5k), drawn as two cubic splines of `spans / 2` spans
/// each from the touch to the far point and back: its curved faces pinch
/// to a point where the loop touches the axis.
fn spline_horn(k: f64, spans: usize, tol: &Tolerance) -> Body {
    use craft3d_math::Portable;
    let r = 5.0 * k;
    let on = |from: f64| {
        move |g: f64| {
            let (s, c) = ((from + g) * PI).psin_cos();
            [r - r * c, r - r * s]
        }
    };
    let half = (spans / 2).max(1);
    let curves = [spline_on(1, half, &on(0.0)), spline_on(2, half, &on(1.0))];
    turned_half(&curves, tol)
}

/// Joins copies `pair` of `body` (a sixth of a turn apart about an axis 5k
/// from its own, as the sectors above): what it gave, the work it asked
/// for, the dearest pair of faces that both pinch to a point among it
/// (`craft3d_kernel::work::take_dearest_pole_pair`) and the seconds.
fn joined(copies: &[Body], pair: (usize, usize), tol: &Tolerance) -> (String, u64, u64, f64) {
    let _ = craft3d_kernel::work::take_dearest_pole_pair();
    let started = Instant::now();
    let before = craft3d_geom::allowance::asked();
    let made = boolean(&copies[pair.0], &copies[pair.1], BooleanOp::Union, tol);
    let units = craft3d_geom::allowance::asked() - before;
    let pole_pair = craft3d_kernel::work::take_dearest_pole_pair();
    let seconds = started.elapsed().as_secs_f64();
    let said = match &made {
        Ok(m) => {
            let defects = check(&m.body, tol);
            if defects.is_empty() {
                "built".to_string()
            } else {
                format!("built with defects {defects:?}")
            }
        }
        Err(e) => format!("refused: {e}"),
    };
    (said, units, pole_pair, seconds)
}

/// Pairs of faces that both pinch to a point with fine profiles, neither
/// in a cusp: spline domes of 8 and 128 spans along the curve their copies
/// meet in, at the tolerance of the scale and at one a hundred times finer,
/// joined two and two as the sectors above are: every union built, and no
/// pair held to the bound of a pair with a cusp (`section.rs` ›
/// `cusp_pair`: they are met as `main` meets them). The breadth:
/// [`fine_profiles_with_poles_probe`].
#[test]
fn fine_profiles_with_poles_joined_two_and_two() {
    let mut failures = Vec::new();
    for spans in [8, 128] {
        for fine in [1.0, 0.01] {
            let k = 1.0;
            let tol = Tolerance::new(1e-6 * k * fine, 1e-9).unwrap();
            let body = spline_dome(k, spans, &tol);
            let copies: Vec<Body> = (0..4).map(|i| instance(&body, i, k)).collect();
            for pair in [(0, 1), (2, 3)] {
                let what = format!("dome {spans} spans, tolerance x{fine}, {pair:?}");
                let (said, units, pole_pair, seconds) = joined(&copies, pair, &tol);
                println!(
                    "{what}: {units} units, a pole pair held {pole_pair}, {seconds:.2} s, {said}"
                );
                if said != "built" {
                    failures.push(format!("{what}: {said}"));
                }
                if pole_pair != 0 {
                    failures.push(format!(
                        "{what}: held as a pair with a cusp ({pole_pair} units)"
                    ));
                }
            }
        }
    }
    assert!(failures.is_empty(), "{failures:#?}");
}

/// The design's horn sector (a circle about (5, 5) of radius 5 touching
/// the axis, half a turn: its faces pinch in a cusp) joined with itself
/// tilted about the x axis through `pivot`: what the union gave, its work,
/// its pole pair's meet, its seconds, and the boolean identity.
fn tilted_horns(degrees: f64, pivot: Vec3) -> (String, u64, u64, f64, f64) {
    let tol = tolerance(1.0);
    let a = horn(1.0);
    let b = a
        .transformed(
            &Transform::rotation_about(pivot, Vec3::new(1.0, 0.0, 0.0), degrees * PI / 180.0)
                .unwrap(),
        )
        .unwrap();
    let va = craft3d_topo::mass_properties(&a).unwrap().volume;
    let _ = craft3d_kernel::work::take_dearest_pole_pair();
    let started = Instant::now();
    let before = craft3d_geom::allowance::asked();
    let made = boolean(&a, &b, BooleanOp::Union, &tol);
    let units = craft3d_geom::allowance::asked() - before;
    let pole_pair = craft3d_kernel::work::take_dearest_pole_pair();
    let seconds = started.elapsed().as_secs_f64();
    let (said, union) = match &made {
        Ok(m) if check(&m.body, &tol).is_empty() => (
            "built".to_string(),
            craft3d_topo::mass_properties(&m.body).map_or(f64::NAN, |p| p.volume),
        ),
        Ok(_) => ("built with defects".to_string(), f64::NAN),
        Err(e) => (format!("refused: {e}"), f64::NAN),
    };
    let common = boolean(&a, &b, BooleanOp::Intersect, &tol)
        .ok()
        .and_then(|m| craft3d_topo::mass_properties(&m.body).ok())
        .map_or(f64::NAN, |m| m.volume);
    (
        said,
        units,
        pole_pair,
        seconds,
        (union + common - 2.0 * va) / va,
    )
}

/// Two horn sectors whose faces pinch in a cusp, crossing near their poles
/// at a shallow angle: the horn joined with itself tilted 10°, 6° and 3°
/// about a line through its base, built and right, its pole pair's meet
/// held to at most a fifth over what was measured (2026-12-08: 20.75,
/// 23.49 and 36.89 million units) and at least half of it, so that a
/// change that makes such pairs dearer fails here before the bound of
/// fifty million refuses them (at 3° the bound is 36 % over); and tilted
/// 0.5° about its pole (the poles together), refused in the words of a
/// touch along a curve, not at the bound (its pole pair asked 0.85
/// million). The breadth: [`horns_tilted_probe`].
#[test]
fn horns_tilted_are_built_within_the_bound_or_refused_as_touching() {
    let mut failures = Vec::new();
    for (degrees, measured) in [(10.0, 20_752_022_u64), (6.0, 23_489_860), (3.0, 36_890_678)] {
        let (said, units, pole_pair, seconds, identity) = tilted_horns(degrees, Vec3::ZERO);
        let what = format!("horn tilted {degrees} about its base");
        println!(
            "{what}: {said}, {units} units, its pole pair {pole_pair} (measured {measured}), {seconds:.2} s, identity {identity:.2e}"
        );
        if said != "built" {
            failures.push(format!("{what}: {said}"));
        }
        if identity.is_nan() || identity.abs() >= 1e-9 {
            failures.push(format!("{what}: the identity is off by {identity:e}"));
        }
        if pole_pair == 0 || pole_pair > measured + measured / 5 || 2 * pole_pair < measured {
            failures.push(format!(
                "{what}: its pole pair asked {pole_pair} units, measured {measured}"
            ));
        }
    }
    let (said, units, pole_pair, seconds, _) = tilted_horns(0.5, Vec3::new(0.0, 0.0, 5.0));
    let what = "horn tilted 0.5 about its pole";
    println!("{what}: {said}, {units} units, its pole pair {pole_pair}, {seconds:.2} s");
    if !said.contains("touch along a curve") {
        failures.push(format!("{what}: {said}"));
    }
    if pole_pair >= craft3d_kernel::boolean::POLE_PAIR_WORK {
        failures.push(format!("{what}: held to the bound ({pole_pair} units)"));
    }
    assert!(failures.is_empty(), "{failures:#?}");
}

/// The horn sector joined with itself tilted 0.5° to 10°, about a line
/// through its pole and about one through its base, by hand
/// (`--ignored --nocapture`, release). Measured 2026-12-08 with the bound
/// of a pair with a cusp lifted and the operation's held to 500 million
/// (Check 48152851933, the Strix; seconds cold):
///
/// | tilt | about its base: the union | its pole pair's meet |
/// |---|---|---|
/// | 0.5° | refused at the operation's bound, 57 s | 677 M |
/// | 1° / 2° / 2.5° | refused, *"tangent or nearly coincident over too large an area"*, 29 to 30 s | 483 / 465 / 454 M |
/// | 3° | built, 10.9 s | 36.9 M |
/// | 4° | built, 8.9 s | 29.3 M |
/// | 5° | built, 8.0 s | 27.0 M |
/// | 6° | built, 5.7 s | 23.5 M |
/// | 10° | built, 4.7 s | 20.8 M |
///
/// About its pole (the poles together) every tilt is refused: at 0.5° as
/// a touch along a curve (0.85 M), from 1° to 10° at the operation's bound
/// after 50 to 70 s. Every union built is right by the identity (to 2e-11).
/// At the bound of fifty million (Check 48158536570) the tilts that build
/// are built with the same units; 0.5° to 2.5° about its base and 1° to
/// 10° about its pole are refused at the bound in 6.4 to 9.6 s, the meet
/// stopping within 209 units of it.
#[test]
#[ignore = "the horn sweep, by hand: --ignored --nocapture"]
fn horns_tilted_probe() {
    for pivot in [Vec3::new(0.0, 0.0, 5.0), Vec3::ZERO] {
        for degrees in [0.5, 1.0, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 10.0] {
            let (said, units, pole_pair, seconds, identity) = tilted_horns(degrees, pivot);
            println!(
                "HORNS tilt {degrees} about {pivot:?}: {said}, {units} units, the pole pair {pole_pair}, {seconds:.2} s, identity {identity:.2e}"
            );
        }
    }
}

/// The breadth [`fine_profiles_with_poles_joined_two_and_two`] stands on,
/// run by hand (`--ignored --nocapture`): spline domes and horns of 8, 32
/// and 128 spans, at the tolerance of the scale and a hundred times finer,
/// at scales 1e-3, 1 and 1e3, joined two and two. Measured 2026-12-08
/// (Check 48126030062, release, when every pair of faces that both pinch
/// to a point was held to a bound; the dearest such pair in each union,
/// over both unions and the three scales, counted from the pair's start,
/// its setup with its meet):
///
/// | domes | tolerance x1 | tolerance x0.01 |
/// |---|---|---|
/// | 8 spans | 1.27 million | 1.29 million |
/// | 32 spans | 0.92 million | 0.93 million |
/// | 128 spans | 0.91 million | 0.92 million |
///
/// The meet alone, which is what a bound holds
/// (`work::take_dearest_pole_pair`), asked 20 to 40 thousand units of
/// those (the review of 2026-12-08, round seven: at most 39 989 over the 72
/// unions). Every union built (the whole union 1.75 to 2.45 million
/// units); the cost does not grow with the spans nor with a finer
/// tolerance, nor with the scale. The horns (a loop of two cubics touching
/// the axis at its ends) are refused at once at every size, 0.3 to 0.7
/// million units, in words that are not a bound's (*"a freeform face that
/// closes into a point too sharply or too unevenly …"*).
#[test]
#[ignore = "the breadth of the fine profiles, by hand: --ignored --nocapture"]
fn fine_profiles_with_poles_probe() {
    let mut dearest = (0_u64, String::new());
    for (shape, make) in [
        ("dome", spline_dome as fn(f64, usize, &Tolerance) -> Body),
        ("horn", spline_horn),
    ] {
        for spans in [8, 32, 128] {
            for fine in [1.0, 0.01] {
                for k in [1e-3, 1.0, 1e3] {
                    let tol = Tolerance::new(1e-6 * k * fine, 1e-9).unwrap();
                    let body = make(k, spans, &tol);
                    let copies: Vec<Body> = (0..4).map(|i| instance(&body, i, k)).collect();
                    for pair in [(0, 1), (2, 3)] {
                        let what = format!(
                            "{shape} {spans} spans, tolerance x{fine}, scale {k}, {pair:?}"
                        );
                        let (said, units, pole_pair, seconds) = joined(&copies, pair, &tol);
                        println!(
                            "FINE {what}: {units} units, the dearest pole pair {pole_pair}, {seconds:.2} s, {said}"
                        );
                        if said == "built" && pole_pair > dearest.0 {
                            dearest = (pole_pair, what);
                        }
                    }
                }
            }
        }
    }
    println!(
        "FINE the dearest pole pair of a union built: {} units, {}",
        dearest.0, dearest.1
    );
}

/// The review's dome (round seven): a cubic of 8 spans from the axis at
/// height `h` out to (`r`, 0) along a quarter of an ellipse, the base and
/// the axis, turned half a turn about world z: its curved face pinches to a
/// point at the top, smoothly (no cusp: its meridians leave the pole at an
/// angle to the axis).
fn dome(r: f64, h: f64, tol: &Tolerance) -> Body {
    use craft3d_math::Portable;
    let curves = [
        spline_on(1, 8, &|g| {
            let (s, c) = (g * PI / 2.0).psin_cos();
            [r * s, h * c]
        }),
        SketchCurve {
            id: 2,
            curve: Curve2::Line {
                start: [r, 0.0],
                end: [0.0, 0.0],
            },
        },
        SketchCurve {
            id: 3,
            curve: Curve2::Line {
                start: [0.0, 0.0],
                end: [0.0, h],
            },
        },
    ];
    turned_half(&curves, tol)
}

/// The dome `(r, h)` and itself tilted `degrees` about the x axis through
/// the centre of its base, joined and met: what the union gave, its work,
/// the dearest pole pair's meet in it, its seconds, and the boolean
/// identity V(A u B) + V(A n B) - 2 V(A), over V(A).
fn tilted_domes(r: f64, h: f64, degrees: f64) -> (String, u64, u64, f64, f64, u64) {
    let tol = Tolerance::new(1e-6, 1e-9).unwrap();
    let a = dome(r, h, &tol);
    let b = a
        .transformed(
            &Transform::rotation_about(Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0), degrees * PI / 180.0)
                .unwrap(),
        )
        .unwrap();
    let va = craft3d_topo::mass_properties(&a).unwrap().volume;
    let _ = craft3d_kernel::work::take_dearest_pole_pair();
    let started = Instant::now();
    let before = craft3d_geom::allowance::asked();
    let made = boolean(&a, &b, BooleanOp::Union, &tol);
    let units = craft3d_geom::allowance::asked() - before;
    let pole_pair = craft3d_kernel::work::take_dearest_pole_pair();
    let seconds = started.elapsed().as_secs_f64();
    let (said, union) = match &made {
        Ok(m) if check(&m.body, &tol).is_empty() => (
            "built".to_string(),
            craft3d_topo::mass_properties(&m.body).map_or(f64::NAN, |p| p.volume),
        ),
        Ok(_) => ("built with defects".to_string(), f64::NAN),
        Err(e) => (format!("refused: {e}"), f64::NAN),
    };
    let common = boolean(&a, &b, BooleanOp::Intersect, &tol)
        .ok()
        .and_then(|m| craft3d_topo::mass_properties(&m.body).ok())
        .map_or(f64::NAN, |m| m.volume);
    (
        said,
        units,
        pole_pair,
        seconds,
        (union + common - 2.0 * va) / va,
        union.to_bits(),
    )
}

/// Where neither face of a pair pinches in a cusp, the pair is met as
/// `main` meets it, to the bit and to the unit (`section.rs` ›
/// `cusp_pair`): the review's dome joined with itself tilted a few degrees
/// (two faces with a pole crossing at a shallow angle near it, which a bound
/// on every such pair refused on 2026-12-08 where `main` builds them), each
/// built, right by the boolean identity, the union's volume `main`'s to
/// the bit, and asking for the work `main` asks less what the box chunks
/// of spline pieces save every boolean (`outline.rs` › `chunk_boxes`,
/// spline-on-spline). `main` 573ed8b9 (Checks 48151046905, 48151052859 and
/// 48158544313, release): the flat dome (5, 2) at 4° 14 915 901 units and at
/// 3° 26 778 594, the dome (5, 3) at 4° 50 050 527; with the box chunks
/// (Check 48176432386) 4 199, 5 228 and 5 234 units fewer. The sweep it is
/// taken from: [`domes_tilted_probe`].
#[test]
fn domes_tilted_as_main_builds_them() {
    let mut failures = Vec::new();
    for (r, h, degrees, main, volume) in [
        (5.0, 2.0, 4.0, 14_911_702_u64, 0x404c_60f8_46a5_6cd5_u64),
        (5.0, 2.0, 3.0, 26_773_366, 0x404b_bb02_c978_183e),
        (5.0, 3.0, 4.0, 50_045_293, 0x4054_7e17_013c_f5b9),
    ] {
        let (said, units, pole_pair, seconds, identity, bits) = tilted_domes(r, h, degrees);
        let what = format!("dome ({r}, {h}) tilted {degrees}");
        println!(
            "{what}: {said}, {units} units (main with the box chunks {main}), volume bits {bits:016x} (main {volume:016x}), the pole pair {pole_pair}, {seconds:.2} s, identity {identity:.2e}"
        );
        if said != "built" {
            failures.push(format!("{what}: {said}"));
        }
        if units != main {
            failures.push(format!("{what}: {units} units, where main asks {main}"));
        }
        if bits != volume {
            failures.push(format!(
                "{what}: volume bits {bits:016x}, where main's are {volume:016x}"
            ));
        }
        if identity.is_nan() || identity.abs() >= 1e-9 {
            failures.push(format!("{what}: the identity is off by {identity:e}"));
        }
        if pole_pair != 0 {
            failures.push(format!(
                "{what}: held as a pair with a cusp ({pole_pair} units)"
            ));
        }
    }
    assert!(failures.is_empty(), "{failures:#?}");
}

/// The sweep [`domes_tilted_as_main_builds_them`] is taken from, by hand
/// (`--ignored --nocapture`, release; the same lines on `main`, with no
/// pole pair counted, are to be the same to the unit): the flat dome
/// (5, 2) and the dome (5, 3) joined with themselves tilted 0.5° to 10°.
/// Measured 2026-12-08 on `main` 573ed8b9 (Checks 48151046905,
/// 48151052859; seconds cold, one thread, the Strix), the union's work:
///
/// | tilt | flat (5, 2) | (5, 3) |
/// |---|---|---|
/// | 0.5° | refused (*"an imprinted face could not be divided"*), 162 M, 24 s | 210 M, 31 s |
/// | 1° | 135 M, 19 s | 119 M, 17 s |
/// | 2° | 101 M, 14 s | refused (*"zero thickness"*), 113 M |
/// | 2.5° | 48.9 M, 7.2 s | refused (*"zero thickness"*), 96.5 M |
/// | 3° | 26.8 M, 4.2 s | 113 M, 16 s |
/// | 4° | 14.9 M, 2.5 s | 50.1 M, 7.2 s |
/// | 5° | 10.7 M, 1.7 s | 20.7 M, 3.7 s |
/// | 6° | 6.9 M, 1.1 s | 11.5 M, 2.0 s |
/// | 10° | 2.6 M, 0.35 s | 3.4 M, 0.5 s |
///
/// Every union built is right by the identity (to 3e-10). The work grows
/// as the crossing near the pole flattens, with no tilt below which
/// nothing builds: no bound on such pairs refuses only what cannot be
/// built.
#[test]
#[ignore = "the dome sweep, by hand: --ignored --nocapture"]
fn domes_tilted_probe() {
    for (r, h) in [(5.0, 2.0), (5.0, 3.0)] {
        for degrees in [0.5, 1.0, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 10.0] {
            let (said, units, pole_pair, seconds, identity, _) = tilted_domes(r, h, degrees);
            println!(
                "DOMES ({r}, {h}) tilt {degrees}: {said}, {units} units, the pole pair {pole_pair}, {seconds:.2} s, identity {identity:.2e}"
            );
        }
    }
}
