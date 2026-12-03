//! A freeform face that lies within the tolerance of a face of the other
//! operand over a band and leaves it elsewhere, inside both faces
//! (docs/design/booleans.md › *A face within the tolerance of another
//! over a band, taken as coincident whole*; found 2026-12-03 by the review
//! of check/boolean-refused-bug, its finding R4).
//!
//! The faces lie on one another over the band (0.3 tolerances apart,
//! within half the tolerance) and part elsewhere by thousands of
//! tolerances (a ridge 0.0125 high, a hump 0.005 high), with no edge of
//! either face where they part: the region they share is bounded by no
//! edge, so the boolean refuses in the words of `coincide::PARTLY`. On
//! `main` 9a803381 and on 0.3.1 the pair was taken as coincident whole and
//! the results were wrong (the intersection empty, the differences the
//! operands unchanged), `topo::check` clean.
//!
//! The family: the band a ring (a spline turned about an axis, against a
//! plane, a cylinder, a cone and another turned spline), a strip (the
//! spline extruded, against a plane) and a patch (the strip against a
//! block that covers part of it); touching from outside (the normals
//! opposite) and from inside (the same); at 1e-3, 1 and 1e3, as given and
//! turned. Beside them the controls: the same faces against a tool whose
//! face is over the band only, which lie on one another wherever one is
//! over the other and are built, at their closed forms (the volumes of
//! revolution and of extrusion integrated here, by Gauss–Legendre on the
//! spline's polynomial pieces split where they cross the reference).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::needless_range_loop,
    clippy::type_complexity
)]

use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::BooleanOp::{self, Intersect, Subtract, Union};
use craft3d_kernel::boolean::{VerifyOptions, boolean, verify};
use craft3d_kernel::extrude::extrude;
use craft3d_kernel::primitives;
use craft3d_kernel::profile::{Curve2, SketchCurve, Spline2, detect_profiles};
use craft3d_kernel::revolve::revolve;
use craft3d_math::{Frame, Tolerance, Transform, Vec3};
use craft3d_topo::{Body, check, mass_properties};
use std::f64::consts::PI;

const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

fn tolerance(k: f64) -> Tolerance {
    Tolerance::new(1e-6 * k, 1e-9).unwrap()
}

/// How far the band lies from the reference, at scale 1: a tenth of the
/// tolerance (within the quarter `coincide` counts a sample near at) and
/// 0.3 tolerances (within half of it, where the band takes two faces as
/// one, but beyond the quarter).
const BANDS: [f64; 2] = [1e-7, 3e-7];

/// The spline's control points (s, h): `s` runs from 10.5 down to 8.5
/// along the face, `h` is the height above the reference surface (into
/// the tool where it is positive). The band lies `band` above it from
/// s ≈ 9.09 to 9.93, between a ridge of about 0.0125 at s ≈ 9.025 and a
/// hump of about 0.005 at s ≈ 10.0; the ends are 0.01 below it.
fn control(band: f64) -> Vec<[f64; 2]> {
    vec![
        [10.5, -0.01],
        [10.06, -0.01],
        [10.0, 0.01],
        [9.96, band],
        [9.90, band],
        [9.50, band],
        [9.12, band],
        [9.06, band],
        [9.02, 0.02],
        [8.98, -0.02],
        [8.5, -0.01],
    ]
}

/// Clamped uniform knots of a quadratic spline on `points` control points.
fn knots(points: usize) -> Vec<f64> {
    let spans = points - 2;
    let mut knots = vec![0.0, 0.0, 0.0];
    for i in 1..spans {
        knots.push(i as f64 / spans as f64);
    }
    knots.extend([1.0, 1.0, 1.0]);
    knots
}

/// The quadratic B-spline on clamped uniform knots at `t` (de Boor), and
/// its derivative.
fn spline_at(control: &[[f64; 2]], t: f64) -> ([f64; 2], [f64; 2]) {
    let n = control.len();
    let kn = knots(n);
    let span = (2..n).rev().find(|&i| kn[i] <= t).unwrap_or(2).min(n - 1);
    let lerp =
        |a: [f64; 2], b: [f64; 2], x: f64| [a[0] + (b[0] - a[0]) * x, a[1] + (b[1] - a[1]) * x];
    let (p0, p1, p2) = (control[span - 2], control[span - 1], control[span]);
    let a1 = (t - kn[span - 1]) / (kn[span + 1] - kn[span - 1]);
    let a2 = (t - kn[span]) / (kn[span + 2] - kn[span]);
    let (q0, q1) = (lerp(p0, p1, a1), lerp(p1, p2, a2));
    let w = kn[span + 1] - kn[span];
    let a = (t - kn[span]) / w;
    // The derivative of a quadratic: twice the last leg over the span.
    (
        lerp(q0, q1, a),
        [2.0 * (q1[0] - q0[0]) / w, 2.0 * (q1[1] - q0[1]) / w],
    )
}

/// ∫ f(s, h) (−ds/dt) dt over the spline (s decreases along it), each knot
/// span split where `cut(s, h)` changes sign and integrated by five-point
/// Gauss–Legendre: exact on pieces where `f` is a polynomial of degree up
/// to nine in t.
fn integral(
    control: &[[f64; 2]],
    cut: impl Fn(f64, f64) -> f64,
    f: impl Fn(f64, f64) -> f64,
) -> f64 {
    const X: [f64; 5] = [
        0.0,
        -0.538_469_310_105_683,
        0.538_469_310_105_683,
        -0.906_179_845_938_664,
        0.906_179_845_938_664,
    ];
    const W: [f64; 5] = [
        0.568_888_888_888_889,
        0.478_628_670_499_366,
        0.478_628_670_499_366,
        0.236_926_885_056_189,
        0.236_926_885_056_189,
    ];
    let spans = control.len() - 2;
    let g = |t: f64| {
        let (p, _) = spline_at(control, t);
        cut(p[0], p[1])
    };
    let mut total = 0.0;
    for j in 0..spans {
        let (a, b) = (j as f64 / spans as f64, (j + 1) as f64 / spans as f64);
        let mut cuts = vec![a];
        let m = 4000;
        for i in 0..m {
            let (t0, t1) = (
                a + (b - a) * i as f64 / m as f64,
                a + (b - a) * (i + 1) as f64 / m as f64,
            );
            let (g0, g1) = (g(t0), g(t1));
            if g0 * g1 < 0.0 {
                let (mut lo, mut hi) = (t0, t1);
                for _ in 0..200 {
                    let mid = 0.5 * (lo + hi);
                    if g(mid) * g0 > 0.0 {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                cuts.push(0.5 * (lo + hi));
            }
        }
        cuts.push(b);
        for w in cuts.windows(2) {
            let (c, d) = (w[0], w[1]);
            for k in 0..5 {
                let t = 0.5 * (c + d) + 0.5 * (d - c) * X[k];
                let (p, dp) = spline_at(control, t);
                total += 0.5 * (d - c) * W[k] * f(p[0], p[1]) * (-dp[0]);
            }
        }
    }
    total
}

fn line(id: u64, start: [f64; 2], end: [f64; 2]) -> SketchCurve {
    SketchCurve {
        id,
        curve: Curve2::Line { start, end },
    }
}

fn spline(id: u64, control: Vec<[f64; 2]>) -> SketchCurve {
    SketchCurve {
        id,
        curve: Curve2::Spline(Spline2 {
            degree: 2,
            knots: knots(control.len()),
            control,
        }),
    }
}

/// The plane of the profiles: sketch x along world x, sketch y along
/// world z, the axis of revolution the sketch's y axis (world z).
fn profile_plane() -> Frame {
    Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::X).unwrap()
}

/// The profile `curves` (at scale 1) turned a whole turn about world z.
fn turned(curves: &[SketchCurve], k: f64) -> Body {
    let tol = tolerance(k);
    let curves = scaled(curves, k);
    let profiles = detect_profiles(&curves, &tol).unwrap();
    revolve(
        &profiles,
        &profile_plane(),
        [0.0, 0.0],
        [0.0, 1.0],
        0.0,
        2.0 * PI,
        &tol,
    )
    .unwrap()
    .body
}

/// The profile `curves` (at scale 1) extruded from y = 0 to y = LONG.
fn extruded(curves: &[SketchCurve], k: f64) -> Body {
    let tol = tolerance(k);
    let curves = scaled(curves, k);
    let profiles = detect_profiles(&curves, &tol).unwrap();
    extrude(&profiles, &profile_plane(), -LONG * k, 0.0, &tol)
        .unwrap()
        .body
}

const LONG: f64 = 6.0;

fn scaled(curves: &[SketchCurve], k: f64) -> Vec<SketchCurve> {
    let s = |p: [f64; 2]| [p[0] * k, p[1] * k];
    curves
        .iter()
        .map(|c| SketchCurve {
            id: c.id,
            curve: match &c.curve {
                &Curve2::Line { start, end } => Curve2::Line {
                    start: s(start),
                    end: s(end),
                },
                Curve2::Spline(sp) => Curve2::Spline(Spline2 {
                    degree: sp.degree,
                    knots: sp.knots.clone(),
                    control: sp.control.iter().map(|&p| s(p)).collect(),
                }),
                other => other.clone(),
            },
        })
        .collect()
}

/// The profile under the spline as a top (x = s, y = 1 + h), from y = 0.
fn top_profile(band: f64) -> Vec<SketchCurve> {
    let top: Vec<[f64; 2]> = control(band).iter().map(|&[s, h]| [s, 1.0 + h]).collect();
    vec![
        line(1, [8.5, 0.0], [10.5, 0.0]),
        line(2, [10.5, 0.0], [10.5, 0.99]),
        spline(3, top),
        line(4, [8.5, 0.99], [8.5, 0.0]),
    ]
}

/// The tube's radius, the cylinder's and the cone's at z = 0.
const R: f64 = 5.0;
/// The cone's radius grows by this much a unit up.
const SLOPE: f64 = 0.3;

/// The point of the wall at `(s, h)`: z = 10.5 − s up the wall, `h` into
/// the tool, which is inside radius `R + SLOPE z` (`inward`: the wall is
/// a tube's inner wall around the tool) or outside it.
fn wall_point(s: f64, h: f64, slope: f64, inward: bool) -> [f64; 2] {
    let z = 10.5 - s;
    let r = R + slope * z;
    // The unit normal of the line r = R + slope z, away from the axis.
    let n = (1.0 + slope * slope).sqrt();
    let (nr, nz) = (1.0 / n, -slope / n);
    let into = if inward { -1.0 } else { 1.0 };
    [r + into * h * nr, z + into * h * nz]
}

/// A tube from z = 0 to 2 around the axis whose inner wall (`inward`) or
/// outer wall is the spline laid along the line r = R + slope z, the
/// other wall at radius `other`.
fn tube(slope: f64, inward: bool, other: f64, band: f64) -> Vec<SketchCurve> {
    let wall: Vec<[f64; 2]> = control(band)
        .iter()
        .map(|&[s, h]| wall_point(s, h, slope, inward))
        .collect();
    let (start, end) = (wall[0], wall[wall.len() - 1]);
    vec![
        spline(1, wall),
        line(2, end, [other, end[1]]),
        line(3, [other, end[1]], [other, start[1]]),
        line(4, [other, start[1]], start),
    ]
}

/// The tool for the tubes: the cone (or cylinder, `slope` 0) of radius
/// R + slope z from z = -1 to 3, turned from its profile.
fn round_tool(slope: f64) -> Vec<SketchCurve> {
    let (r0, r1) = (R - slope, R + 3.0 * slope);
    vec![
        line(1, [0.0, -1.0], [r0, -1.0]),
        line(2, [r0, -1.0], [r1, 3.0]),
        line(3, [r1, 3.0], [0.0, 3.0]),
        line(4, [0.0, 3.0], [0.0, -1.0]),
    ]
}

/// A ring above the turned top, its bottom another spline that lies on
/// the plane z = 1 from s = 8.98 to 10.06 and rises to 1.002 beyond
/// 8.5 and 10.5; up to z = 2, between radii 8.4 and 10.6.
fn upper_ring() -> Vec<SketchCurve> {
    let bottom: Vec<[f64; 2]> = vec![
        [10.6, 1.002],
        [10.3, 1.0],
        [10.06, 1.0],
        [10.0, 1.0],
        [9.5, 1.0],
        [9.02, 1.0],
        [8.98, 1.0],
        [8.7, 1.0],
        [8.4, 1.002],
    ];
    vec![
        spline(1, bottom),
        line(2, [8.4, 1.002], [8.4, 2.0]),
        line(3, [8.4, 2.0], [10.6, 2.0]),
        line(4, [10.6, 2.0], [10.6, 1.002]),
    ]
}

fn block(k: f64, lo: [f64; 3], hi: [f64; 3]) -> Body {
    let frame = Frame::WORLD.at(Vec3::new(lo[0], lo[1], lo[2]) * k).unwrap();
    primitives::block(
        &frame,
        (hi[0] - lo[0]) * k,
        (hi[1] - lo[1]) * k,
        (hi[2] - lo[2]) * k,
    )
    .unwrap()
}

fn turn(k: f64) -> Transform {
    Transform::rotation_about(Vec3::new(1.0, -2.0, 0.5) * k, Vec3::new(1.0, 2.0, 3.0), 0.7).unwrap()
}

fn volume(body: &Body) -> f64 {
    mass_properties(body).unwrap().volume
}

fn area(body: &Body) -> f64 {
    mass_properties(body).unwrap().area
}

/// What a boolean is to give.
#[derive(Clone, Copy, Debug)]
enum Expect {
    /// Refused: the faces share a region bounded by no edge of either.
    Partly,
    /// Built, with this volume at scale 1.
    Volume(f64),
    /// Nothing in common.
    Empty,
}

/// The words of `coincide::PARTLY`.
const PARTLY: &str = "two faces lie on one another over part of where one is over the other and apart over the rest, so the region they share is bounded by no edge of either (surfaces that part inside both faces)";

/// Runs `a op b` at scale `k` in both placings; returns a line per
/// boolean that is not as expected.
fn held(case: &str, a: &Body, b: &Body, ops: &[(BooleanOp, bool, Expect)], k: f64) -> Vec<String> {
    let tol = tolerance(k);
    let mut wrong = Vec::new();
    for how in ["given", "turned"] {
        let (a, b) = if how == "given" {
            (a.clone(), b.clone())
        } else {
            (
                a.transformed(&turn(k)).unwrap(),
                b.transformed(&turn(k)).unwrap(),
            )
        };
        for &(op, swapped, expect) in ops {
            let (x, y) = if swapped { (&b, &a) } else { (&a, &b) };
            let label = format!(
                "{case} {op:?}{} k={k} {how}",
                if swapped { " (b, a)" } else { "" }
            );
            let got = boolean(x, y, op, &tol);
            let unit = tol.linear * (area(x) + area(y));
            let said = match &got {
                Ok(r) => {
                    let full = VerifyOptions {
                        volumes: true,
                        points: 256,
                    };
                    let violations = verify(x, y, op, &r.body, &tol, &full)
                        .map(|v| v.violations.len())
                        .unwrap_or(999);
                    format!(
                        "built: {} faces, volume {:.9e}, check {:?}, violations {violations}",
                        r.body.faces.len(),
                        volume(&r.body),
                        check(&r.body, &tol)
                    )
                }
                Err(e) => format!("refused: {e}"),
            };
            println!("BAND {label}: {said}");
            let fine = match (expect, &got) {
                (Expect::Partly, Err(e)) => e.to_string().contains(PARTLY),
                (Expect::Empty, Err(KernelError::EmptyResult { .. })) => true,
                (Expect::Volume(v), Ok(r)) => {
                    let full = VerifyOptions {
                        volumes: true,
                        points: 256,
                    };
                    check(&r.body, &tol).is_empty()
                        && verify(x, y, op, &r.body, &tol, &full)
                            .is_ok_and(|v| v.violations.is_empty())
                        && (volume(&r.body) - v * k * k * k).abs() <= 4.0 * unit
                }
                _ => false,
            };
            if !fine {
                wrong.push(format!("{label}: expected {expect:?}, {said}"));
            }
        }
    }
    wrong
}

fn all_four(expect: Expect) -> Vec<(BooleanOp, bool, Expect)> {
    vec![
        (Intersect, false, expect),
        (Subtract, false, expect),
        (Subtract, true, expect),
        (Union, false, expect),
    ]
}

fn finish(wrong: Vec<String>) {
    assert!(
        wrong.is_empty(),
        "{} not as expected:\n{}",
        wrong.len(),
        wrong.join("\n")
    );
}

/// The review's ring: a spline top turned about z, against the block
/// above z = 1 (touching from outside) and below it (from inside). The
/// true common part above z = 1 is printed with the answers.
#[test]
fn ring_band_against_a_plane() {
    let mut wrong = Vec::new();
    for band in BANDS {
        let c = control(band);
        let above = integral(&c, |_, h| h, |s, h| 2.0 * PI * s * h.max(0.0));
        let ring = integral(&c, |_, h| h, |s, h| 2.0 * PI * s * (1.0 + h));
        println!(
            "BAND ring band={band}: volume {ring:.9}, above z = 1 {above:.9} (the true intersection with the block above)"
        );
        for k in SCALES {
            let a = turned(&top_profile(band), k);
            assert!((volume(&a) - ring * k * k * k).abs() <= 1e-9 * ring * k * k * k);
            let over = block(k, [-11.0, -11.0, 1.0], [11.0, 11.0, 2.0]);
            let under = block(k, [-11.0, -11.0, -1.0], [11.0, 11.0, 1.0]);
            let partly = all_four(Expect::Partly);
            wrong.extend(held(
                &format!("ring/outside band={band}"),
                &a,
                &over,
                &partly,
                k,
            ));
            wrong.extend(held(
                &format!("ring/inside band={band}"),
                &a,
                &under,
                &partly,
                k,
            ));
        }
    }
    finish(wrong);
}

/// The control: the same ring against a ring-shaped tool over the band
/// only (radii 9.2 to 9.8, z from 1 to 2): the faces lie on one another
/// wherever one is over the other, and touch.
#[test]
fn ring_band_against_a_plane_over_the_band_only() {
    let tool = PI * (9.8 * 9.8 - 9.2 * 9.2);
    let annulus = vec![
        line(1, [9.2, 1.0], [9.8, 1.0]),
        line(2, [9.8, 1.0], [9.8, 2.0]),
        line(3, [9.8, 2.0], [9.2, 2.0]),
        line(4, [9.2, 2.0], [9.2, 1.0]),
    ];
    let mut wrong = Vec::new();
    for band in BANDS {
        let c = control(band);
        let ring = integral(&c, |_, h| h, |s, h| 2.0 * PI * s * (1.0 + h));
        for k in SCALES {
            let a = turned(&top_profile(band), k);
            let b = turned(&annulus, k);
            wrong.extend(held(
                &format!("ring/over-the-band band={band}"),
                &a,
                &b,
                &[
                    (Intersect, false, Expect::Empty),
                    (Subtract, false, Expect::Volume(ring)),
                    (Subtract, true, Expect::Volume(tool)),
                    (Union, false, Expect::Volume(ring + tool)),
                ],
                k,
            ));
        }
    }
    finish(wrong);
}

/// The spline extruded along y (the band a strip), against a block
/// above z = 1 over all of it, below it, and above it over y from 2 to
/// 4 only (the band over the block a patch).
#[test]
fn strip_band_against_a_plane() {
    let mut wrong = Vec::new();
    for band in BANDS {
        let c = control(band);
        let above = LONG * integral(&c, |_, h| h, |_, h| h.max(0.0));
        println!("BAND strip band={band}: above z = 1 {above:.9}");
        for k in SCALES {
            let a = extruded(&top_profile(band), k);
            let over = block(k, [8.0, -1.0, 1.0], [11.0, 7.0, 2.0]);
            let under = block(k, [8.0, -1.0, -1.0], [11.0, 7.0, 1.0]);
            let patch = block(k, [8.0, 2.0, 1.0], [11.0, 4.0, 2.0]);
            let partly = all_four(Expect::Partly);
            wrong.extend(held(
                &format!("strip/outside band={band}"),
                &a,
                &over,
                &partly,
                k,
            ));
            wrong.extend(held(
                &format!("strip/inside band={band}"),
                &a,
                &under,
                &partly,
                k,
            ));
            wrong.extend(held(
                &format!("strip/patch band={band}"),
                &a,
                &patch,
                &partly,
                k,
            ));
        }
    }
    finish(wrong);
}

/// The control of the strip: a block over the band only (x from 9.2 to
/// 9.8).
#[test]
fn strip_band_against_a_plane_over_the_band_only() {
    let tool = 0.6 * 8.0;
    let mut wrong = Vec::new();
    for band in BANDS {
        let c = control(band);
        let strip = LONG * integral(&c, |_, h| h, |_, h| 1.0 + h);
        for k in SCALES {
            let a = extruded(&top_profile(band), k);
            let b = block(k, [9.2, -1.0, 1.0], [9.8, 7.0, 2.0]);
            wrong.extend(held(
                &format!("strip/over-the-band band={band}"),
                &a,
                &b,
                &[
                    (Intersect, false, Expect::Empty),
                    (Subtract, false, Expect::Volume(strip)),
                    (Subtract, true, Expect::Volume(tool)),
                    (Union, false, Expect::Volume(strip + tool)),
                ],
                k,
            ));
        }
    }
    finish(wrong);
}

/// A tube whose inner wall is the spline laid along the cylinder of
/// radius R (the band inside it, the ridge and the hump into it), around
/// that cylinder (from outside); and a tube whose outer wall is the
/// spline, inside the cylinder (from inside). Then the same against the
/// cone r = R + 0.3 z.
#[test]
fn ring_band_against_a_cylinder_and_a_cone() {
    let mut wrong = Vec::new();
    for band in BANDS {
        for slope in [0.0, SLOPE] {
            let name = if slope == 0.0 { "cylinder" } else { "cone" };
            for k in SCALES {
                let tool = turned(&round_tool(slope), k);
                let around = turned(&tube(slope, true, 8.0, band), k);
                let inside = turned(&tube(slope, false, 2.0, band), k);
                let partly = all_four(Expect::Partly);
                wrong.extend(held(
                    &format!("{name}/outside band={band}"),
                    &around,
                    &tool,
                    &partly,
                    k,
                ));
                wrong.extend(held(
                    &format!("{name}/inside band={band}"),
                    &inside,
                    &tool,
                    &partly,
                    k,
                ));
            }
        }
    }
    finish(wrong);
}

/// Two turned splines: the ring's top against the bottom of a ring above
/// it that lies on z = 1 over the band and beyond the ridge and the hump.
#[test]
fn ring_band_against_another_spline() {
    let mut wrong = Vec::new();
    for band in BANDS {
        for k in SCALES {
            let a = turned(&top_profile(band), k);
            let b = turned(&upper_ring(), k);
            let partly = all_four(Expect::Partly);
            wrong.extend(held(
                &format!("two-splines band={band}"),
                &a,
                &b,
                &partly,
                k,
            ));
        }
    }
    finish(wrong);
}
