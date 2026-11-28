//! The review of the bound of an edge against a face (2026-11-26; the
//! workshop's `plan/near-edge-face/review/`; docs/design/booleans.md ›
//! *An edge against a face bounded from below*): bodies two parts whose
//! least distance is between an edge of one and a face of the other, at one
//! short stretch of the edge, where the bound passes over the rest:
//!
//! - the lowest edge of a wedge over the top of a ring's tube (its middle,
//!   and a tenth of the way along it);
//! - the outer corner edge of a square rod through a ring's hole, nearest
//!   the inner equator at the rod's middle;
//! - the bore's bottom circle of a washer around a cone's tip (a tenth and a
//!   fiftieth of the cone's height from its apex);
//! - the edges of a spline's narrow dip over a plate;
//! - the bore's bottom circle of a washer over a ball;
//! - the highest point of the ellipse where a rod is cut aslant, beside a
//!   ball.
//!
//! At 1.5 and 1.9 tolerances apart their union is refused and their
//! interference is not clear (the developer's rule of 2026-10-22), on the
//! candidate and on the branch alike; at 2.5 the answers are printed. At
//! 1e-3, 1 and 1e3, in the world's axes and turned in space. Run with
//! `--nocapture` for the answers.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_geom::Curve3;
use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::{BooleanOp, BooleanResult, Interference, boolean, interference};
use craft3d_kernel::extrude::extrude;
use craft3d_kernel::primitives;
use craft3d_kernel::profile::{Curve2, SketchCurve, Spline2, detect_profiles};
use craft3d_math::{Frame, Portable, Tolerance, Transform, Vec3};
use craft3d_topo::Body;

/// The tolerance at scale `k`: a hundredth of it.
fn tolerance(k: f64) -> Tolerance {
    Tolerance::new(0.01 * k, 1e-9).unwrap()
}

/// A frame turned in space, at scale `k` (the near-approach tests').
fn turned(k: f64) -> Frame {
    Frame::new(
        Vec3::new(13.0 * k, -7.0 * k, 3.0 * k),
        Vec3::new(0.3, -0.5, 0.81),
        Vec3::new(1.0, 0.2, 0.0),
    )
    .unwrap()
}

/// What a boolean said, in a word.
fn said(r: &Result<BooleanResult, KernelError>) -> String {
    match r {
        Ok(r) => format!("built ({} shells)", r.body.shells.len()),
        Err(KernelError::ZeroThickness { .. }) => "zero thickness".to_string(),
        Err(KernelError::Unsupported { reason, .. }) => format!("refused: {reason}"),
        Err(e) => format!("error: {e}"),
    }
}

/// A refusal of the band: too near to tell apart, or zero thickness.
fn refused(r: &Result<BooleanResult, KernelError>) -> bool {
    matches!(
        r,
        Err(KernelError::Unsupported { .. } | KernelError::ZeroThickness { .. })
    )
}

/// The interference in a word.
fn contact(found: &Result<Interference, KernelError>) -> &'static str {
    match found {
        Ok(Interference::Clear) => "clear",
        Ok(Interference::Touch { .. }) => "touch",
        Ok(Interference::Overlap(_)) => "overlap",
        Err(_) => "unknown",
    }
}

#[derive(Clone, Copy, Debug)]
enum Case {
    /// The lowest edge of a wedge over the top of a ring's tube, at its
    /// middle.
    WedgeOverRing,
    /// The same, a tenth of the way along the edge.
    WedgeOverRingOffMiddle,
    /// The outer corner edge of a square rod through a ring's hole.
    RodThroughRing,
    /// A washer around a cone's tip, a tenth of its height from the apex.
    WasherAroundTip,
    /// The same, a fiftieth of its height from the apex.
    WasherNearApex,
    /// A spline's narrow dip over a plate.
    SplineDip,
    /// A washer over a ball.
    WasherOverBall,
    /// The highest point of a rod's slanted cut beside a ball.
    EllipseBesideBall,
}

/// A block of `size` (times `k`) in `frame` (from its origin along its
/// axes).
fn block(frame: &Frame, size: [f64; 3], k: f64) -> Body {
    primitives::block(frame, size[0] * k, size[1] * k, size[2] * k).unwrap()
}

/// A washer about the world's z axis from height `z0` up `h`, outer radius
/// `outer`, bore `bore`.
fn washer(z0: f64, h: f64, outer: f64, bore: f64, tol: &Tolerance) -> Body {
    let up = |z: f64| Frame::WORLD.at(Vec3::new(0.0, 0.0, z)).unwrap();
    let disc = primitives::cylinder(&up(z0), outer, h).unwrap();
    let hole = primitives::cylinder(&up(z0 - 0.2 * h), bore, 1.4 * h).unwrap();
    boolean(&disc, &hole, BooleanOp::Subtract, tol)
        .unwrap()
        .body
}

/// The least of `f` over [0, 1] by 20 001 samples and a golden search
/// about the least.
fn least_of(f: impl Fn(f64) -> f64) -> f64 {
    let n = 20_000;
    let (mut best, mut at) = (f64::INFINITY, 0.0);
    for i in 0..=n {
        let s = f64::from(i) / f64::from(n);
        let v = f(s);
        if v < best {
            best = v;
            at = s;
        }
    }
    let step = 1.0 / f64::from(n);
    let (mut a, mut b) = ((at - step).max(0.0), (at + step).min(1.0));
    let g = 0.618_033_988_749_895;
    for _ in 0..100 {
        let (c, d) = (b - g * (b - a), a + g * (b - a));
        if f(c) <= f(d) {
            b = d;
        } else {
            a = c;
        }
    }
    best.min(f(0.5 * (a + b)))
}

/// The two bodies of a case, `gap` tolerances apart at scale `k`, in the
/// world's axes (turned by the caller).
fn pair(case: Case, gap: f64, k: f64) -> (Body, Body) {
    let tol = tolerance(k);
    let g = gap * tol.linear;
    let p = |x: f64, y: f64, z: f64| Vec3::new(x * k, y * k, z * k);
    match case {
        Case::WedgeOverRing | Case::WedgeOverRingOffMiddle => {
            let ring = primitives::torus(&Frame::WORLD, 3.0 * k, k).unwrap();
            // A block whose lowest edge runs along x at y = 3, z = 1 + gap:
            // its sides rise from it at 45 degrees either way.
            let (s, c) = 45.0_f64.to_radians().psin_cos();
            let start = if matches!(case, Case::WedgeOverRing) {
                -5.0
            } else {
                -1.0
            };
            let frame = Frame::new(
                p(start, 3.0, 1.0) + Vec3::Z * g,
                Vec3::new(0.0, -s, c),
                Vec3::X,
            )
            .unwrap();
            (ring, block(&frame, [10.0, 2.0, 2.0], k))
        }
        Case::RodThroughRing => {
            let ring = primitives::torus(&Frame::WORLD, 3.0 * k, k).unwrap();
            // A square rod along z whose corner edge, its furthest from
            // the axis, runs at 2 - gap from it: the inner equator's radius
            // less the gap.
            let half = 0.5_f64.sqrt();
            let frame = Frame::new(
                p(0.0, 2.0, 3.0) - Vec3::Y * g,
                -Vec3::Z,
                Vec3::new(half, -half, 0.0),
            )
            .unwrap();
            (ring, block(&frame, [0.6, 0.6, 6.0], k))
        }
        Case::WasherAroundTip | Case::WasherNearApex => {
            // Radius 2 at its base, apex at 5: at height z the radius is
            // 2 - 0.4 z, the sheet at cos α = 5 / √29 of the radial gap.
            let cone = primitives::cone(&Frame::WORLD, 2.0 * k, 5.0 * k).unwrap();
            let z0 = if matches!(case, Case::WasherAroundTip) {
                4.5
            } else {
                4.9
            };
            let radius = (2.0 - 0.4 * z0) * k;
            let bore = radius + g * 29.0_f64.sqrt() / 5.0;
            (cone, washer(z0 * k, 0.6 * k, k, bore, &tol))
        }
        Case::SplineDip => {
            let xs = [
                0.0, 1.0, 2.0, 3.0, 4.0, 4.5, 5.0, 5.5, 6.0, 7.0, 8.0, 9.0, 10.0,
            ];
            // The seventh point (x = 5) pulled down: a dip a unit wide.
            let control: Vec<[f64; 2]> = xs
                .iter()
                .enumerate()
                .map(|(i, &x)| [x * k, if i == 6 { -0.5 * k } else { k }])
                .collect();
            let n = control.len();
            let mut knots = vec![0.0; 4];
            knots.extend((1..n - 3).map(|i| i as f64 / (n - 3) as f64));
            knots.extend([1.0; 4]);
            let curve = |id: u64, a: [f64; 2], b: [f64; 2]| SketchCurve {
                id,
                curve: Curve2::Line { start: a, end: b },
            };
            let curves = vec![
                SketchCurve {
                    id: 1,
                    curve: Curve2::Spline(Spline2 {
                        degree: 3,
                        knots,
                        control,
                    }),
                },
                curve(2, [10.0 * k, k], [10.0 * k, 3.0 * k]),
                curve(3, [10.0 * k, 3.0 * k], [0.0, 3.0 * k]),
                curve(4, [0.0, 3.0 * k], [0.0, k]),
            ];
            let profiles = detect_profiles(&curves, &tol).unwrap();
            let dipped = extrude(&profiles, &Frame::WORLD, 0.0, 4.0 * k, &tol)
                .unwrap()
                .body;
            // The lowest the spline's edges come.
            let low = dipped
                .edges
                .iter()
                .filter(|e| matches!(e.curve, Curve3::Nurbs(_)))
                .map(|e| {
                    let (t0, t1) = e.range;
                    least_of(|s| e.curve.eval(t0 + (t1 - t0) * s).y)
                })
                .fold(f64::INFINITY, f64::min);
            assert!(low.is_finite() && low < 0.5 * k, "the dip: {low}");
            let plate = block(
                &Frame::WORLD
                    .at(Vec3::new(2.0 * k, low - g - 2.0 * k, -k))
                    .unwrap(),
                [6.0, 2.0, 6.0],
                k,
            );
            (dipped, plate)
        }
        Case::WasherOverBall => {
            let ball = primitives::sphere(&Frame::WORLD, 2.0 * k).unwrap();
            // The bore's bottom circle (radius 1 at height z0) is 2 + gap
            // from the ball's centre.
            let z0 = ((2.0 * k + g) * (2.0 * k + g) - k * k).sqrt();
            (ball, washer(z0, k, 2.5 * k, k, &tol))
        }
        Case::EllipseBesideBall => {
            let rod = primitives::cylinder(&Frame::WORLD, k, 4.0 * k).unwrap();
            let (s, c) = 40.0_f64.to_radians().psin_cos();
            let n = Vec3::new(-s, 0.0, c);
            let on = p(0.0, 0.0, 2.0);
            let above = Frame::new(on, n, Vec3::Y).unwrap();
            let cutter = block(
                &above.at(above.point(-5.0 * k, -5.0 * k, 0.0)).unwrap(),
                [10.0, 10.0, 10.0],
                k,
            );
            let cut = boolean(&rod, &cutter, BooleanOp::Subtract, &tol)
                .unwrap()
                .body;
            // The highest point of the cut, x = 1, z = 2 + tan 40°; the
            // ball out from it between the side's and the cut's normals.
            let top = p(1.0, 0.0, 2.0 + s / c);
            let out = (Vec3::X + n).normalized().unwrap();
            let r = 0.5 * k;
            let ball =
                primitives::sphere(&Frame::WORLD.at(top + out * (r + g)).unwrap(), r).unwrap();
            (cut, ball)
        }
    }
}

const CASES: [Case; 8] = [
    Case::WedgeOverRing,
    Case::WedgeOverRingOffMiddle,
    Case::RodThroughRing,
    Case::WasherAroundTip,
    Case::WasherNearApex,
    Case::SplineDip,
    Case::WasherOverBall,
    Case::EllipseBesideBall,
];

/// Every case at 1.5 and 1.9 tolerances is refused and touches; see the
/// module.
#[test]
fn an_edge_passing_a_face_in_the_band_on_one_short_stretch_is_refused() {
    let mut faults = Vec::new();
    for case in CASES {
        for gap in [1.5, 1.9, 2.5] {
            for k in [1e-3, 1.0, 1e3] {
                for turn in [false, true] {
                    let tol = tolerance(k);
                    let (a, b) = pair(case, gap, k);
                    let (a, b) = if turn {
                        let place = Transform::from_frame(&turned(k));
                        (
                            a.transformed(&place).unwrap(),
                            b.transformed(&place).unwrap(),
                        )
                    } else {
                        (a, b)
                    };
                    let united = boolean(&a, &b, BooleanOp::Union, &tol);
                    let touch = interference(&a, &b, &tol);
                    let what = format!(
                        "{case:?} {gap} tolerances apart at {k}{}",
                        if turn { ", turned" } else { "" }
                    );
                    println!(
                        "edge_face_review: {what}: union {}; interference {}",
                        said(&united),
                        contact(&touch)
                    );
                    if gap < 2.0 {
                        if !refused(&united) {
                            faults.push(format!("{what}: the union {}", said(&united)));
                        }
                        if matches!(touch, Ok(Interference::Clear)) {
                            faults.push(format!("{what}: the interference clear"));
                        }
                    }
                }
            }
        }
    }
    assert!(
        faults.is_empty(),
        "{} wrong answers:\n  {}",
        faults.len(),
        faults.join("\n  ")
    );
}
