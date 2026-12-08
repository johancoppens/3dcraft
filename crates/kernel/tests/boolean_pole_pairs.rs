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

/// Honest pairs of faces that both pinch to a point, with fine profiles:
/// spline domes of 8 and 128 spans along the curve their copies meet in,
/// at the tolerance of the scale and at one a hundred times finer, joined
/// two and two as the sectors above are: every union built, and the dearest
/// pair of faces with a pole in it under a fifth of the bound such a pair
/// is held to (`boolean::POLE_PAIR_WORK`), so that a change that makes such
/// pairs dearer fails here instead of refusing a sound design. The breadth
/// it stands on: [`fine_profiles_with_poles_probe`].
#[test]
fn fine_profiles_with_poles_joined_two_and_two() {
    let most = craft3d_kernel::boolean::POLE_PAIR_WORK / 5;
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
                    "{what}: {units} units, the dearest pole pair {pole_pair}, {seconds:.2} s, {said}"
                );
                if said != "built" {
                    failures.push(format!("{what}: {said}"));
                }
                if pole_pair == 0 || pole_pair >= most {
                    failures.push(format!(
                        "{what}: the dearest pole pair asked {pole_pair} units, the most allowed here {most}"
                    ));
                }
            }
        }
    }
    assert!(failures.is_empty(), "{failures:#?}");
}

/// The breadth [`fine_profiles_with_poles_joined_two_and_two`] stands on,
/// run by hand (`--ignored --nocapture`): spline domes and horns of 8, 32
/// and 128 spans, at the tolerance of the scale and a hundred times finer,
/// at scales 1e-3, 1 and 1e3, joined two and two. Measured 2026-12-08
/// (Check 48126030062, release; the dearest pair of faces that both pinch
/// to a point in each union, over both unions and the three scales):
///
/// | domes | tolerance x1 | tolerance x0.01 |
/// |---|---|---|
/// | 8 spans | 1.27 million | 1.29 million |
/// | 32 spans | 0.92 million | 0.93 million |
/// | 128 spans | 0.91 million | 0.92 million |
///
/// every union built (the whole union 1.75 to 2.45 million units); the
/// cost does not grow with the spans nor with a finer tolerance, nor with
/// the scale. The horns (a loop of two cubics touching the axis at its
/// ends) are refused at once at every size, 0.3 to 0.7 million units, in
/// words that are not the bound's (*"a freeform face that closes into a
/// point too sharply or too unevenly …"*): not sound designs the bound
/// could refuse.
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
