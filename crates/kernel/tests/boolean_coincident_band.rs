//! A freeform face that lies within the tolerance of a face of the other
//! operand over a band and crosses it beside the band (docs/design/
//! booleans.md › *A band within the tolerance hid the crossings beside
//! it*; found 2026-12-03 by the review of check/boolean-refused-bug, its
//! finding R4).
//!
//! The spline lies a tenth or three tenths of the tolerance into the
//! tool over a band, with a ridge 0.0125 high and a hump 0.005 high
//! beside it, and crosses the tool's face beside those at slopes of order
//! one. On `main` 9a803381 and on 0.3.1 the march met the pair as the
//! band's touch points and no curve (stationary points of the band whose
//! Hessian was rounding were taken for crossings, whose zones covered
//! every seed), so the crossings were never imprinted: the differences
//! were the operands unchanged, `topo::check` and the boolean's own check
//! clean (the intersection "empty", the union refused). Now the crossings
//! are traced: what can be built is built at its closed form, and what
//! cannot (a result thinner than the tolerance over the band, a curve of
//! a face that runs within the tolerance of another face) is refused in
//! the words of the rule it meets.
//!
//! The family: the band a ring (the spline turned about an axis, against
//! a plane, a cylinder, a cone and another turned spline), a strip (the
//! spline extruded, against a plane) and a patch (the strip against a
//! block over part of it); touching from outside (the normals opposite)
//! and from inside (the same); at 1e-3, 1 and 1e3, as given and turned.
//! Beside them: a tool whose face is over the band only, and a narrow
//! ridge in the band under such a tool (*Faces taken as one by samples*:
//! a ridge between the places a grid of samples looks at). Closed forms:
//! the volumes of revolution and of extrusion integrated here, by
//! Gauss–Legendre on the spline's polynomial pieces split where they
//! cross the reference.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::needless_range_loop,
    clippy::type_complexity
)]

use craft3d_kernel::boolean::BooleanOp::{self, Intersect, Subtract, Union};
use craft3d_kernel::boolean::{VerifyOptions, boolean, verify};
use craft3d_kernel::extrude::extrude;
use craft3d_kernel::primitives;
use craft3d_kernel::profile::{Curve2, SketchCurve, Spline2, detect_profiles};
use craft3d_kernel::revolve::revolve;
use craft3d_math::Portable;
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
    top_of(&control(band))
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
    tube_on(&control(band), slope, inward, other)
}

/// [`tube`] with the wall's spline on `control`.
fn tube_on(control: &[[f64; 2]], slope: f64, inward: bool, other: f64) -> Vec<SketchCurve> {
    let wall: Vec<[f64; 2]> = control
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

/// The spline with a narrow ridge at `s = c` in the band, 0.01 at its
/// control point (about 0.005 high, 0.06 wide), in place of the band's
/// middle control point.
fn ridged(band: f64, c: f64) -> Vec<[f64; 2]> {
    control(band)
        .into_iter()
        .flat_map(|p| {
            if p[0] == 9.50 {
                vec![[c + 0.02, band], [c, 0.01], [c - 0.02, band]]
            } else {
                vec![p]
            }
        })
        .collect()
}

/// [`top_profile`] with the narrow ridge.
fn ridged_profile(band: f64, c: f64) -> Vec<SketchCurve> {
    let top: Vec<[f64; 2]> = ridged(band, c).iter().map(|&[s, h]| [s, 1.0 + h]).collect();
    vec![
        line(1, [8.5, 0.0], [10.5, 0.0]),
        line(2, [10.5, 0.0], [10.5, 0.99]),
        spline(3, top),
        line(4, [8.5, 0.99], [8.5, 0.0]),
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
    /// Built, its checks clean, with this volume at scale 1.
    Volume(f64),
    /// Refused, in one of these words.
    Refused(&'static [&'static str]),
    /// Built at this volume, or refused in one of these words (an answer
    /// that differs by placing).
    Either(f64, &'static [&'static str]),
}

/// The words of the refusals the family meets: a result thinner than the
/// tolerance over the band (`ZERO`), a face within the tolerance of a
/// face of the other body it does not lie on (`WITHIN`), a curve of one
/// that runs along the other within the tolerance (`ALONG`), an edge of
/// one that runs within the tolerance of the other's face (`NOT_FIT`),
/// more than two faces along an edge, two of them tangent
/// (`TANGENT_EDGE`), faces that lie on one another over part of where
/// one is over the other and apart over the rest (`coincide::PARTLY`).
const ZERO: &str = "the result would have zero thickness";
const WITHIN: &str = "a piece of a face lies within tolerance of a face it is not coincident with";
const ALONG: &str = "a curve that runs along a surface within the tolerance without lying on it";
const NOT_FIT: &str = "an imprinted curve that does not fit the edges it should coincide with";
const TANGENT_EDGE: &str =
    "more than two faces meet along an edge and two of them are tangent there";
const PARTLY: &str =
    "two faces lie on one another over part of where one is over the other and apart over the rest";
/// Refusals by the boolean's own check of its result and by the imprint:
/// no wrong body, but work owed (docs/design/booleans.md › *A band
/// within the tolerance hid the crossings beside it*, Owed).
const INVALID: &str = "boolean produced an invalid body";
const LOST: &str = "imprint lost";
/// The net's refusal of curves that do not divide the faces as they lie
/// (a curve left out, or one given twice), in the words it gives.
const LEFT_OUT: &str = craft3d_geom::intersect::UNSEPARATED;
/// A stretch of a curve on a face's boundary over part of its length and
/// off it over the rest, with no cut between (`section::along_boundary`).
const AMBIGUOUS: &str = "a curve that is partly on and partly off a face boundary";

/// Runs `a op b` at scale `k` in both placings; returns a line per
/// boolean that is not as expected.
fn held(case: &str, a: &Body, b: &Body, ops: &[(BooleanOp, bool, Expect)], k: f64) -> Vec<String> {
    held_in(case, a, b, ops, k, &[])
}

/// [`held`] in the placings `more` too.
fn held_in(
    case: &str,
    a: &Body,
    b: &Body,
    ops: &[(BooleanOp, bool, Expect)],
    k: f64,
    more: &[(String, Transform)],
) -> Vec<String> {
    let tol = tolerance(k);
    let mut wrong = Vec::new();
    let mut placings: Vec<(String, Option<Transform>)> = vec![
        ("given".to_string(), None),
        ("turned".to_string(), Some(turn(k))),
    ];
    placings.extend(more.iter().map(|(how, t)| (how.clone(), Some(*t))));
    for (how, placing) in &placings {
        let (a, b) = match placing {
            None => (a.clone(), b.clone()),
            Some(t) => (a.transformed(t).unwrap(), b.transformed(t).unwrap()),
        };
        for &(op, swapped, expect) in ops {
            let (x, y) = if swapped { (&b, &a) } else { (&a, &b) };
            let label = format!(
                "{case} {op:?}{} k={k} {how}",
                if swapped { " (b, a)" } else { "" }
            );
            let got = boolean(x, y, op, &tol);
            // What lies within the tolerance of either operand's boundary,
            // `2 t (S(A) + S(B))`: the most a boolean that decides what is
            // that near may differ from the exact set by (`verify.rs`,
            // rule 1). A region of the result misplaced is far more.
            let allowance = 2.0 * tol.linear * (area(x) + area(y));
            let full = VerifyOptions {
                volumes: true,
                points: 256,
            };
            let said = match &got {
                Ok(r) => {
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
            let built_at = |v: f64| match &got {
                Ok(r) => {
                    check(&r.body, &tol).is_empty()
                        && verify(x, y, op, &r.body, &tol, &full)
                            .is_ok_and(|v| v.violations.is_empty())
                        && (volume(&r.body) - v * k * k * k).abs() <= allowance
                }
                Err(_) => false,
            };
            let refused_in = |words: &[&str]| match &got {
                Err(e) => {
                    let e = e.to_string();
                    words.iter().any(|w| e.contains(w))
                }
                Ok(_) => false,
            };
            let fine = match expect {
                Expect::Volume(v) => built_at(v),
                Expect::Refused(words) => refused_in(words),
                Expect::Either(v, words) => built_at(v) || refused_in(words),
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
/// crossings at r = 9.0 and 10.03 are imprinted; what lies between them
/// above z = 1 (the ridge, the hump and the band, a tenth or three
/// tenths of the tolerance thick) is the intersection with the block
/// above, thinner than the tolerance over the band and refused so; the
/// rest is built.
#[test]
fn ring_band_against_a_plane() {
    let mut wrong = Vec::new();
    for band in BANDS {
        let c = control(band);
        let above = integral(&c, |_, h| h, |s, h| 2.0 * PI * s * h.max(0.0));
        let ring = integral(&c, |_, h| h, |s, h| 2.0 * PI * s * (1.0 + h));
        let (over, under) = (22.0 * 22.0, 22.0 * 22.0 * 2.0);
        println!("BAND ring band={band}: volume {ring:.9}, above z = 1 {above:.9}");
        for k in SCALES {
            let a = turned(&top_profile(band), k);
            assert!((volume(&a) - ring * k * k * k).abs() <= 1e-9 * ring * k * k * k);
            let above_block = block(k, [-11.0, -11.0, 1.0], [11.0, 11.0, 2.0]);
            let below_block = block(k, [-11.0, -11.0, -1.0], [11.0, 11.0, 1.0]);
            wrong.extend(held(
                &format!("ring/outside band={band}"),
                &a,
                &above_block,
                &[
                    (Intersect, false, Expect::Refused(&[ZERO])),
                    (Subtract, false, Expect::Volume(ring - above)),
                    (Subtract, true, Expect::Volume(over - above)),
                    (Union, false, Expect::Volume(ring + over - above)),
                ],
                k,
            ));
            wrong.extend(held(
                &format!("ring/inside band={band}"),
                &a,
                &below_block,
                &[
                    (Intersect, false, Expect::Volume(ring - above)),
                    (Subtract, false, Expect::Refused(&[ZERO])),
                    (Subtract, true, Expect::Volume(under - (ring - above))),
                    (Union, false, Expect::Volume(under + above)),
                ],
                k,
            ));
        }
    }
    finish(wrong);
}

/// The same ring against a ring-shaped tool over the band only (radii
/// 9.2 to 9.8, z from 1 to 2): the band lies within the tolerance of the
/// tool's bottom without lying on it (the march meets them as touching),
/// which the classification refuses.
#[test]
fn ring_band_against_a_plane_over_the_band_only() {
    let annulus = vec![
        line(1, [9.2, 1.0], [9.8, 1.0]),
        line(2, [9.8, 1.0], [9.8, 2.0]),
        line(3, [9.8, 2.0], [9.2, 2.0]),
        line(4, [9.2, 2.0], [9.2, 1.0]),
    ];
    let mut wrong = Vec::new();
    for band in BANDS {
        for k in SCALES {
            let a = turned(&top_profile(band), k);
            let b = turned(&annulus, k);
            wrong.extend(held(
                &format!("ring/over-the-band band={band}"),
                &a,
                &b,
                &all_four(Expect::Refused(&[WITHIN])),
                k,
            ));
        }
    }
    finish(wrong);
}

/// The spline extruded along y (the band a strip), against a block
/// above z = 1 over all of it and below it: the ends of the strip are
/// planes whose edge is the spline, within the tolerance of the block's
/// face over the band, refused. Above it over y from 2 to 4 only (the
/// band over the block a patch): built at the closed forms but the
/// intersection, thinner than the tolerance over the band.
#[test]
fn strip_band_against_a_plane() {
    let mut wrong = Vec::new();
    for band in BANDS {
        let c = control(band);
        let strip = LONG * integral(&c, |_, h| h, |_, h| 1.0 + h);
        let above = 2.0 * integral(&c, |_, h| h, |_, h| h.max(0.0));
        println!("BAND strip band={band}: volume {strip:.9}, above z = 1 over 2 of y {above:.9}");
        let slab = 3.0 * 2.0;
        for k in SCALES {
            let a = extruded(&top_profile(band), k);
            let over = block(k, [8.0, -1.0, 1.0], [11.0, 7.0, 2.0]);
            let under = block(k, [8.0, -1.0, -1.0], [11.0, 7.0, 1.0]);
            let patch = block(k, [8.0, 2.0, 1.0], [11.0, 4.0, 2.0]);
            let edge = Expect::Refused(&[NOT_FIT, INVALID, LOST, AMBIGUOUS]);
            wrong.extend(held(
                &format!("strip/outside band={band}"),
                &a,
                &over,
                &all_four(edge),
                k,
            ));
            wrong.extend(held(
                &format!("strip/inside band={band}"),
                &a,
                &under,
                &all_four(edge),
                k,
            ));
            let words: &'static [&'static str] = &[ZERO, WITHIN, NOT_FIT, LOST, AMBIGUOUS];
            wrong.extend(held(
                &format!("strip/patch band={band}"),
                &a,
                &patch,
                &[
                    (Intersect, false, Expect::Either(above, words)),
                    (Subtract, false, Expect::Either(strip - above, words)),
                    (Subtract, true, Expect::Either(slab - above, words)),
                    (Union, false, Expect::Either(strip + slab - above, words)),
                ],
                k,
            ));
        }
    }
    finish(wrong);
}

/// The strip against a block over the band only (x from 9.2 to 9.8):
/// built where the march takes the faces as one in the box they share,
/// refused where it meets them as touching (by placing).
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
            let words: &'static [&'static str] = &[WITHIN];
            wrong.extend(held(
                &format!("strip/over-the-band band={band}"),
                &a,
                &b,
                &[
                    (
                        Intersect,
                        false,
                        Expect::Refused(&[WITHIN, "the result is empty"]),
                    ),
                    (Subtract, false, Expect::Either(strip, words)),
                    (Subtract, true, Expect::Either(tool, words)),
                    (Union, false, Expect::Either(strip + tool, words)),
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
/// cone r = R + 0.3 z. The band lies within the tolerance of the tool's
/// side without lying on it: refused.
#[test]
fn ring_band_against_a_cylinder_and_a_cone() {
    let mut wrong = Vec::new();
    for band in BANDS {
        for slope in [0.0, SLOPE] {
            let (name, words): (&str, &'static [&'static str]) = if slope == 0.0 {
                ("cylinder", &[WITHIN])
            } else {
                ("cone", &[ALONG])
            };
            for k in SCALES {
                let tool = turned(&round_tool(slope), k);
                let around = turned(&tube(slope, true, 8.0, band), k);
                let inside = turned(&tube(slope, false, 2.0, band), k);
                let refused = all_four(Expect::Refused(words));
                wrong.extend(held(
                    &format!("{name}/outside band={band}"),
                    &around,
                    &tool,
                    &refused,
                    k,
                ));
                wrong.extend(held(
                    &format!("{name}/inside band={band}"),
                    &inside,
                    &tool,
                    &refused,
                    k,
                ));
            }
        }
    }
    finish(wrong);
}

/// Two turned splines: the ring's top against the bottom of a ring above
/// it that lies on z = 1 from r = 8.84 to 10.18, where the ring's top
/// rises above it (from 9.0 to 10.03), and rises to 1.002 beyond: what
/// they share is the ring above z = 1.
#[test]
fn ring_band_against_another_spline() {
    let bottom: Vec<[f64; 2]> = match &upper_ring()[0].curve {
        Curve2::Spline(s) => s.control.iter().map(|&[r, z]| [r, z - 1.0]).collect(),
        _ => panic!("the upper ring's bottom is its spline"),
    };
    let upper = integral(&bottom, |_, h| h, |s, h| 2.0 * PI * s * (1.0 - h));
    let mut wrong = Vec::new();
    for band in BANDS {
        let c = control(band);
        let above = integral(&c, |_, h| h, |s, h| 2.0 * PI * s * h.max(0.0));
        let ring = integral(&c, |_, h| h, |s, h| 2.0 * PI * s * (1.0 + h));
        for k in SCALES {
            let a = turned(&top_profile(band), k);
            let b = turned(&upper_ring(), k);
            assert!((volume(&b) - upper * k * k * k).abs() <= 1e-9 * upper * k * k * k);
            wrong.extend(held(
                &format!("two-splines band={band}"),
                &a,
                &b,
                &[
                    (Intersect, false, Expect::Refused(&[ZERO, TANGENT_EDGE])),
                    (Subtract, false, Expect::Volume(ring - above)),
                    (Subtract, true, Expect::Volume(upper - above)),
                    (Union, false, Expect::Volume(ring + upper - above)),
                ],
                k,
            ));
        }
    }
    finish(wrong);
}

/// A narrow ridge in the band (about 0.005 high and 0.06 wide) at the
/// middle of a tool whose face is over the band only (x, or the radius,
/// from 9.2 to 9.8): the band lies within the tolerance of the tool's
/// face around the ridge and inside the tool, so the band and the ridge
/// lie inside the tool as one region, which a point on the ridge tells.
/// Built at the closed forms on `main` and here; a pair taken as one by
/// samples that miss the ridge would lose it (the intersection empty, the
/// difference the target). Owed: the tool less the strip at the band 0.3,
/// 1e3, turned, is refused as zero thickness at a touch point of the band
/// on the strip's end (y = 6), where the result has the tool's bottom
/// beside the strip's top 0.3 tolerances above it; built without that
/// refusal it is `main`'s body, one shell at the closed form
/// (docs/design/booleans.md › *A band within the tolerance hid the
/// crossings beside it* › *Owed*).
#[test]
fn narrow_ridge_under_a_tool_over_the_band() {
    let mut wrong = Vec::new();
    let c = 9.5;
    for band in BANDS {
        let r = ridged(band, c);
        let inside = |s: f64| (9.2..=9.8).contains(&s);
        let cut = |s: f64, h: f64| (s - 9.2) * (9.8 - s) * h.signum();
        let strip = LONG * integral(&r, |_, h| h, |_, h| 1.0 + h);
        let strip_in = LONG * integral(&r, cut, |s, h| if inside(s) { h.max(0.0) } else { 0.0 });
        let ring = integral(&r, |_, h| h, |s, h| 2.0 * PI * s * (1.0 + h));
        let ring_in = integral(&r, cut, |s, h| {
            if inside(s) {
                2.0 * PI * s * h.max(0.0)
            } else {
                0.0
            }
        });
        let slab = 0.6 * 8.0;
        let annulus = PI * (9.8 * 9.8 - 9.2 * 9.2);
        println!(
            "BAND narrow ridge band={band} c={c}: strip {strip:.9}, into the tool {strip_in:.9}; ring {ring:.9}, into the tool {ring_in:.9}"
        );
        let tool_ring = vec![
            line(1, [9.2, 1.0], [9.8, 1.0]),
            line(2, [9.8, 1.0], [9.8, 2.0]),
            line(3, [9.8, 2.0], [9.2, 2.0]),
            line(4, [9.2, 2.0], [9.2, 1.0]),
        ];
        for k in SCALES {
            let a = extruded(&ridged_profile(band, c), k);
            let b = block(k, [9.2, -1.0, 1.0], [9.8, 7.0, 2.0]);
            wrong.extend(held(
                &format!("strip/narrow-ridge band={band} c={c}"),
                &a,
                &b,
                &[
                    (Intersect, false, Expect::Volume(strip_in)),
                    (Subtract, false, Expect::Volume(strip - strip_in)),
                    (Subtract, true, Expect::Either(slab - strip_in, &[ZERO])),
                    (Union, false, Expect::Volume(strip + slab - strip_in)),
                ],
                k,
            ));
            let a = turned(&ridged_profile(band, c), k);
            let b = turned(&tool_ring, k);
            wrong.extend(held(
                &format!("ring/narrow-ridge band={band} c={c}"),
                &a,
                &b,
                &[
                    (Intersect, false, Expect::Volume(ring_in)),
                    (Subtract, false, Expect::Volume(ring - ring_in)),
                    (Subtract, true, Expect::Volume(annulus - ring_in)),
                    (Union, false, Expect::Volume(ring + annulus - ring_in)),
                ],
                k,
            ));
        }
    }
    finish(wrong);
}

/// The hump beside the band's end narrowed to about `2 w` wide, its
/// crossing of the reference at s ≈ 10 + w / 2 (the review of
/// 2026-12-04, finding 1).
fn narrow_hump(band: f64, w: f64) -> Vec<[f64; 2]> {
    vec![
        [10.5, -0.01],
        [10.0 + w, -0.01],
        [10.0, 0.01],
        [10.0 - w, band],
        [10.0 - 2.0 * w, band],
        [9.50, band],
        [9.12, band],
        [9.06, band],
        [9.02, 0.02],
        [8.98, -0.02],
        [8.5, -0.01],
    ]
}

/// A needle about `2 w` wide whose control point is `h` high, at `c` in
/// the band (the review of 2026-12-04).
fn needle(band: f64, c: f64, w: f64, h: f64) -> Vec<[f64; 2]> {
    control(band)
        .into_iter()
        .flat_map(|p| {
            if p[0] == 9.50 {
                vec![[c + w, band], [c, h], [c - w, band]]
            } else {
                vec![p]
            }
        })
        .collect()
}

/// The profile under the spline on `control` as a top, from y = 0.
fn top_of(control: &[[f64; 2]]) -> Vec<SketchCurve> {
    let top: Vec<[f64; 2]> = control.iter().map(|&[s, h]| [s, 1.0 + h]).collect();
    vec![
        line(1, [8.5, 0.0], [10.5, 0.0]),
        line(2, [10.5, 0.0], [10.5, 0.99]),
        spline(3, top),
        line(4, [8.5, 0.99], [8.5, 0.0]),
    ]
}

/// The placings of [`held_in`] beside the given one and [`turn`]: turned
/// about the same axis by four more angles.
fn frames(k: f64) -> Vec<(String, Transform)> {
    [0.3, 1.1, 2.0, 2.9]
        .into_iter()
        .map(|angle| {
            (
                format!("turned by {angle}"),
                Transform::rotation_about(
                    Vec3::new(1.0, -2.0, 0.5) * k,
                    Vec3::new(1.0, 2.0, 3.0),
                    angle,
                )
                .unwrap(),
            )
        })
        .collect()
}

/// The strip on `control` less, with and into the block over y from 2 to
/// 4 above z = 1 (the patch), at the three scales, as given, turned and
/// in the four [`frames`] where `framed`: each built at its closed form
/// or refused in the words of the rule it meets.
fn patch_held(
    case: &str,
    control: &[[f64; 2]],
    ops: &[(BooleanOp, bool)],
    framed: bool,
) -> Vec<String> {
    let strip = LONG * integral(control, |_, h| h, |_, h| 1.0 + h);
    let above = 2.0 * integral(control, |_, h| h, |_, h| h.max(0.0));
    let slab = 3.0 * 2.0;
    println!("BAND {case}: strip {strip:.9}, above z = 1 over 2 of y {above:.9}");
    // (The needle's differences are refused by the boolean's own check in
    // some placings, a loop that runs over itself: owed, docs/design/
    // booleans.md › *A band within the tolerance hid the crossings beside
    // it* › *Owed*.)
    // (The needle's four settings in which the intersection of the strip
    // and the block's bottom leaves out the crossing at s = 10.03, which
    // lies on the strip's first knot line: refused before by `NOT_FIT` or
    // `AMBIGUOUS`, since the net on the answer by `LEFT_OUT`.)
    let words: &'static [&'static str] = if case.starts_with("patch/needle") {
        &[ZERO, WITHIN, NOT_FIT, LOST, AMBIGUOUS, INVALID, LEFT_OUT]
    } else {
        &[ZERO, WITHIN, NOT_FIT, LOST, AMBIGUOUS, INVALID]
    };
    let value = |op: BooleanOp, swapped: bool| match (op, swapped) {
        (Intersect, _) => above,
        (Subtract, false) => strip - above,
        (Subtract, true) => slab - above,
        (Union, _) => strip + slab - above,
    };
    let expect: Vec<(BooleanOp, bool, Expect)> = ops
        .iter()
        .map(|&(op, swapped)| (op, swapped, Expect::Either(value(op, swapped), words)))
        .collect();
    let mut wrong = Vec::new();
    for k in SCALES {
        let a = extruded(&top_of(control), k);
        let b = block(k, [8.0, 2.0, 1.0], [11.0, 4.0, 2.0]);
        let more = if framed { frames(k) } else { Vec::new() };
        wrong.extend(held_in(case, &a, &b, &expect, k, &more));
    }
    wrong
}

/// The patch with the hump beside the band narrowed, from 0.02 to 0.001
/// (about 0.04 to 0.002 wide), at the band 0.3 tolerances above the
/// block's face (the review of 2026-12-04, finding 1). The stretch in
/// which the block's side meets the strip runs within the tolerance of
/// the side's bottom edge over the band and leaves it over the hump; on
/// `main` 9a803381, and on the branch while a stretch along a boundary
/// was asked at 64 places, w = 0.002 at 1 as given was built with the
/// hump's walls left out: the difference 11.944006473 where 11.942724483
/// is true, ten times the allowance, every check clean.
#[test]
fn narrow_hump_beside_the_band_under_a_patch() {
    let mut wrong = Vec::new();
    for w in [0.02, 0.006, 0.003, 0.002, 0.0015, 0.001] {
        wrong.extend(patch_held(
            &format!("patch/narrow-hump band=3e-7 w={w}"),
            &narrow_hump(3e-7, w),
            &[(Subtract, false), (Subtract, true), (Union, false)],
            true,
        ));
    }
    finish(wrong);
}

/// A needle 0.02 high and about 0.006 wide in the band, at sixteen
/// places across it, under the patch, as given and turned (the review of
/// 2026-12-04).
#[test]
fn needle_in_the_band_under_a_patch() {
    let mut wrong = Vec::new();
    for i in 0..16 {
        let c = 9.2 + 0.6 * f64::from(i) / 15.0;
        wrong.extend(patch_held(
            &format!("patch/needle band=3e-7 c={c:.4}"),
            &needle(3e-7, c, 0.003, 0.02),
            &[(Subtract, false), (Subtract, true), (Union, false)],
            false,
        ));
    }
    finish(wrong);
}

/// ∫ f(p, p′) dt along the quadratic spline on `control` (any points),
/// each knot span split where `cut(p)` changes sign, by five-point
/// Gauss–Legendre.
fn along(
    control: &[[f64; 2]],
    cut: impl Fn([f64; 2]) -> f64,
    f: impl Fn([f64; 2], [f64; 2]) -> f64,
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
    let g = |t: f64| cut(spline_at(control, t).0);
    let mut total = 0.0;
    for j in 0..spans {
        let (a, b) = (j as f64 / spans as f64, (j + 1) as f64 / spans as f64);
        let mut cuts = vec![a];
        let m = 400;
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
                total += 0.5 * (d - c) * W[k] * f(p, dp);
            }
        }
    }
    total
}

/// The ball's polar angles the wall runs over, and how many control
/// points it has: evenly spaced, so that a quadratic spline on them lies
/// on a circle to `R x⁴ / 256` (`x` their spacing, 1.5°: 2e-8).
const POLAR: (f64, f64) = (60.0, 120.0);
const WALL_POINTS: usize = 41;
/// The radius of the control points' circle.
const R0: f64 = 10.0;

/// The heights of the wall's control points off that circle: the band
/// (`band`) from 69° to 108°, a hump of 0.01 at 67.5° and a ridge of
/// 0.02 at 109.5° beside it, 0.01 inside beyond.
fn ball_heights(band: f64) -> Vec<f64> {
    (0..WALL_POINTS)
        .map(|j| {
            let angle = POLAR.0 + (POLAR.1 - POLAR.0) * j as f64 / (WALL_POINTS - 1) as f64;
            if (angle - 67.5).abs() < 1e-9 {
                0.01
            } else if (angle - 109.5).abs() < 1e-9 {
                0.02
            } else if (69.0 - 1e-9..=108.0 + 1e-9).contains(&angle) {
                band
            } else {
                -0.01
            }
        })
        .collect()
}

/// The wall's control points in the profile's (r, z).
fn ball_wall(band: f64) -> Vec<[f64; 2]> {
    ball_heights(band)
        .iter()
        .enumerate()
        .map(|(j, h)| {
            let angle =
                (POLAR.0 + (POLAR.1 - POLAR.0) * j as f64 / (WALL_POINTS - 1) as f64).to_radians();
            let rho = R0 + h;
            [rho * angle.psin(), rho * angle.pcos()]
        })
        .collect()
}

/// The ball the wall hugs: the radius of the spline on a circle of
/// radius R0 at the spacing, the mean of its radius at its knots and at
/// its spans' middles (`cos(x/2)` and `(3 + cos x)/4` of R0).
fn ball_radius() -> f64 {
    let x = ((POLAR.1 - POLAR.0) / (WALL_POINTS - 1) as f64).to_radians();
    R0 * 0.5 * ((0.5 * x).pcos() + 0.25 * (3.0 + x.pcos()))
}

/// A ring inside the ball, its outer wall the spline, its inner wall the
/// cylinder of radius 3.
fn ball_ring(band: f64) -> Vec<SketchCurve> {
    let wall = ball_wall(band);
    let (top, bottom) = (wall[0], wall[wall.len() - 1]);
    vec![
        spline(1, wall),
        line(2, bottom, [3.0, bottom[1]]),
        line(3, [3.0, bottom[1]], [3.0, top[1]]),
        line(4, [3.0, top[1]], top),
    ]
}

/// The ring inside the ball whose outer wall lies a band outside the
/// ball over most of the wall, with a hump and a ridge reaching out of
/// it (touching from inside, the normals the same). What lies outside
/// the ball is the band's film with the hump and the ridge on it. The
/// band lies within the tolerance of the ball without lying on it:
/// refused (the band 0.1: the faces lie on one another over part of
/// where one is over the other; 0.3: a piece of a face within the
/// tolerance of a face it does not lie on), or built at the closed form.
#[test]
fn ring_band_against_a_ball() {
    let rs = ball_radius();
    let mut wrong = Vec::new();
    for band in BANDS {
        let wall = ball_wall(band);
        // The ring by Green: ∫∫ r dA = ∮ r²/2 dz, the wall from top to
        // bottom then the lines (the bottom and top lines add nothing,
        // the inner wall −9/2 Δz).
        let (top, bottom) = (wall[0], wall[wall.len() - 1]);
        let wall_part = along(&wall, |_| 1.0, |p, d| 0.5 * p[0] * p[0] * d[1]);
        let ring = 2.0 * PI * (-(wall_part) - 4.5 * (top[1] - bottom[1]));
        // Outside the ball: between the wall and the ball where the wall
        // is outside, ∮ r²/2 dz along the wall where ρ > rs and back
        // along the ball, `−rs³/2 ∫ sin³` between the crossings.
        let outside_wall = along(
            &wall,
            |p| p[0].phypot(p[1]) - rs,
            |p, d| {
                if p[0].phypot(p[1]) > rs {
                    0.5 * p[0] * p[0] * d[1]
                } else {
                    0.0
                }
            },
        );
        // The crossings' polar angles, in pairs along the wall.
        let mut crossings = Vec::new();
        let n = 20_000;
        let rho = |t: f64| {
            let p = spline_at(&wall, t).0;
            p[0].phypot(p[1]) - rs
        };
        for i in 0..n {
            let (t0, t1) = (i as f64 / n as f64, (i + 1) as f64 / n as f64);
            if rho(t0) * rho(t1) < 0.0 {
                let (mut lo, mut hi) = (t0, t1);
                for _ in 0..200 {
                    let mid = 0.5 * (lo + hi);
                    if rho(mid) * rho(t0) > 0.0 {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                let p = spline_at(&wall, 0.5 * (lo + hi)).0;
                crossings.push(p[0].patan2(p[1]));
            }
        }
        assert_eq!(crossings.len(), 2, "band {band}: crossings {crossings:?}");
        // Back along the ball from the last crossing to the first (z up):
        // ∫ r²/2 dz with r = rs sin θ, z = rs cos θ.
        let sin3 = |t: f64| -t.pcos() + t.pcos() * t.pcos() * t.pcos() / 3.0;
        let ball_part = -0.5 * rs * rs * rs * (sin3(crossings[0]) - sin3(crossings[1]));
        let outside = 2.0 * PI * -(outside_wall + ball_part);
        let ball = 4.0 / 3.0 * PI * rs * rs * rs;
        println!(
            "BAND ball band={band}: ball radius {rs:.12}, ring {ring:.9}, outside the ball {outside:.9}"
        );
        for k in SCALES {
            let a = turned(&ball_ring(band), k);
            assert!((volume(&a) - ring * k * k * k).abs() <= 1e-8 * ring * k * k * k);
            let b = primitives::sphere(&Frame::WORLD, rs * k).unwrap();
            let words: &'static [&'static str] = &[PARTLY, WITHIN, ZERO];
            wrong.extend(held(
                &format!("ball/inside band={band}"),
                &a,
                &b,
                &[
                    (Intersect, false, Expect::Either(ring - outside, words)),
                    (Subtract, false, Expect::Refused(words)),
                    (
                        Subtract,
                        true,
                        Expect::Either(ball - (ring - outside), words),
                    ),
                    (Union, false, Expect::Either(ball + outside, words)),
                ],
                k,
            ));
        }
    }
    finish(wrong);
}

// ----- a ridge between the lines of the march's grid (2026-12-07) ---------

/// A wall that lies on the reference from s = 10.5 to 8.5, on 74 control
/// points at their Greville abscissae (so the spline's parameter is its
/// length's share), each on the reference but control point `m`, `d`
/// into the tool. The ridge it raises lies over the parameter from
/// (m − 2)/72 to (m + 1)/72; the march's 9 × 9 grid looks at
/// (8 j + 4)/72, so for m = 16 and 40 the ridge lies between two of its
/// lines, two spans clear of each (the third review of the band's mend,
/// its finding R3-1).
fn grid_ridge(m: Option<usize>, d: f64) -> Vec<[f64; 2]> {
    let kn = knots(74);
    (0..74)
        .map(|i| {
            let greville = 0.5 * (kn[i + 1] + kn[i + 2]);
            [10.5 - 2.0 * greville, if Some(i) == m { d } else { 0.0 }]
        })
        .collect()
}

/// The volume of the tube [`tube_on`] turns (at scale 1), by Green:
/// 2π |∮ r²/2 dz| round its profile, the wall's part by Gauss–Legendre on
/// the spline's pieces, the other wall's −other² Δz / 2, the ends none.
fn tube_volume(control: &[[f64; 2]], slope: f64, inward: bool, other: f64) -> f64 {
    let wall: Vec<[f64; 2]> = control
        .iter()
        .map(|&[s, h]| wall_point(s, h, slope, inward))
        .collect();
    let rise = wall[wall.len() - 1][1] - wall[0][1];
    let on_wall = along(&wall, |_| 1.0, |p, d| 0.5 * p[0] * p[0] * d[1]);
    2.0 * PI * (on_wall - 0.5 * other * other * rise).abs()
}

/// A tube whose wall lies on the cylinder r = R (`slope` 0) or the cone
/// r = R + 0.3 z from z = 0 to 2 but for a ridge 0.003 high (3 000
/// tolerances) where `m` says ([`grid_ridge`], none for the plain wall),
/// against that cylinder or cone from z = −1 to 3: around it (its inner
/// wall the spline, the ridge into the tool) and inside it (its outer
/// wall the spline, the ridge out of it). The march takes the wall and
/// the tool's side as one surface from its grid, which misses the ridge;
/// held to its own samples, eight a span, the wall is shown to lie on the
/// side over part of where it is over it and apart over the rest. Each
/// boolean is built at its closed form (those the ridge does not change:
/// the union around, the tool less the tube inside) or refused in those
/// words; never another volume. With the confirmation asked of a freeform
/// face and a plane alone (f5b86c1d, the cost round), the ridge was not
/// seen: the tube less the cylinder 245.047716871 (the tube unchanged)
/// where 245.044226981 is true, the cylinder less the tube 314.159265359
/// (the cylinder) for 314.155775468, the tube inside ∩ the cylinder the
/// tube for 131.946891451, every check clean; the intersection around
/// *"the result is empty"* where 0.00349 is shared. The plain wall is
/// built at the closed forms, its empty results refused as empty.
fn ridge_held(slope: f64, m: Option<usize>) -> Vec<String> {
    let name = if slope == 0.0 { "cylinder" } else { "cone" };
    let empty: &'static [&'static str] = &[EMPTY];
    let words: &'static [&'static str] = if m.is_some() { &[PARTLY] } else { empty };
    wall_held(
        &format!("gridtube {name} m={m:?}"),
        &grid_ridge(m, 0.004),
        slope,
        (words, words),
    )
}

/// The words of an empty result.
const EMPTY: &str = "the result is empty";

/// The booleans of [`ridge_held`] for any wall `ridge` on the reference
/// (control points as [`grid_ridge`]'s, each `h` into the tool, none
/// out of it): each built at its closed form or refused in `words.0`
/// (`words.1` where what it is to give is less than the allowance, a
/// result as near to nothing as the tolerance tells; nothing at all is
/// "the result is empty").
fn wall_held(
    case: &str,
    ridge: &[[f64; 2]],
    slope: f64,
    words: (&'static [&'static str], &'static [&'static str]),
) -> Vec<String> {
    let plain = grid_ridge(None, 0.0);
    let (r0, r1) = (R - slope, R + 3.0 * slope);
    let tool = PI * 4.0 * (r0 * r0 + r0 * r1 + r1 * r1) / 3.0;
    let empty: &'static [&'static str] = &[EMPTY];
    let mut wrong = Vec::new();
    for (around, other) in [(true, 8.0), (false, 2.0)] {
        let tube = tube_volume(ridge, slope, around, other);
        let raised = (tube - tube_volume(&plain, slope, around, other)).abs();
        let (common, apart) = if around {
            (raised, tube - raised)
        } else {
            (tube - raised, raised)
        };
        let either = |v: f64| {
            if v == 0.0 {
                Expect::Either(0.0, empty)
            } else if v < 1e-4 {
                Expect::Either(v, words.1)
            } else {
                Expect::Either(v, words.0)
            }
        };
        println!("BAND {case} around={around}: tube {tube:.9}, tool {tool:.9}, ridge {raised:.9}");
        for k in SCALES {
            let a = turned(&tube_on(ridge, slope, around, other), k);
            let b = turned(&round_tool(slope), k);
            let k3 = k * k * k;
            assert!((volume(&a) - tube * k3).abs() <= 1e-8 * tube * k3);
            wrong.extend(held(
                &format!("{case} {}", if around { "around" } else { "inside" }),
                &a,
                &b,
                &[
                    (Intersect, false, either(common)),
                    (Subtract, false, either(apart)),
                    (Subtract, true, either(tool - common)),
                    (Union, false, either(tool + apart)),
                ],
                k,
            ));
        }
    }
    wrong
}

/// [`ridge_held`]: the ridge over the parameter from 14/72 to 17/72,
/// between the grid's lines at 12/72 and 20/72, on a cylinder.
#[test]
fn a_ridge_between_the_grid_lines_of_a_wall_on_a_cylinder() {
    finish(ridge_held(0.0, Some(16)));
}

/// [`ridge_held`]: the ridge from 38/72 to 41/72, between the lines at
/// 36/72 and 44/72, on a cylinder.
#[test]
fn a_ridge_further_along_between_the_grid_lines_of_a_wall_on_a_cylinder() {
    finish(ridge_held(0.0, Some(40)));
}

/// [`ridge_held`]: the ridge from 38/72 to 41/72 on a cone.
#[test]
fn a_ridge_between_the_grid_lines_of_a_wall_on_a_cone() {
    finish(ridge_held(SLOPE, Some(40)));
}

/// [`ridge_held`]: the plain wall on the cylinder and on the cone, held
/// to their faces as one, built at the closed forms.
#[test]
fn a_wall_on_a_cylinder_or_a_cone_without_a_ridge_is_built() {
    let mut wrong = ridge_held(0.0, None);
    wrong.extend(ridge_held(SLOPE, None));
    finish(wrong);
}

/// The words for faces that lie on one another over part of where one is
/// over the other and between half and twice the tolerance apart over
/// the rest (`coincide::NEARLY_ON`), which end as every refusal at the
/// edge of tolerance does, the ending regeneration adds what to do to.
const NEARLY: &str = "two faces lie on one another over part of where one is over the other and between half and twice the tolerance apart over the rest: neither one surface there nor safely two (at the edge of tolerance)";

/// A wall within the tolerance of the cylinder but more than half of it
/// off it over part: 0.7 tolerances into it over a bump from 0.275 to
/// 0.475 of the wall (control points `0.7 t sin²`, clear of the places
/// the gap rule asks), and a ridge 1 tolerance high between the grid's
/// lines (control point 16 raised 1 / 0.75 tolerances). Refused in
/// `NEARLY`'s words, not in `PARTLY`'s (which the fourth review of the
/// band's mend found untrue of them: they are not apart), or built at
/// the closed forms; a ridge 3 tolerances high is apart, `PARTLY`'s
/// words; a wall 0.4 tolerances off all over, within half the
/// tolerance, built (2026-12-07, R4-3).
#[test]
fn a_wall_within_the_tolerance_of_a_cylinder_but_not_half_of_it_is_refused_as_nearly_on_it() {
    let t = 1e-6;
    let bump = |e: f64, lo: f64, width: f64| -> Vec<[f64; 2]> {
        let kn = knots(74);
        (0..74)
            .map(|i| {
                let g = 0.5 * (kn[i + 1] + kn[i + 2]);
                let h = if g > lo && g < lo + width {
                    let s = (PI * (g - lo) / width).psin();
                    e * s * s
                } else {
                    0.0
                };
                [10.5 - 2.0 * g, h]
            })
            .collect()
    };
    let nearly: &'static [&'static str] = &[NEARLY];
    let nearly_or_empty: &'static [&'static str] = &[NEARLY, EMPTY];
    let partly: &'static [&'static str] = &[PARTLY];
    let partly_or_empty: &'static [&'static str] = &[PARTLY, EMPTY];
    let empty: &'static [&'static str] = &[EMPTY];
    let mut wrong = Vec::new();
    wrong.extend(wall_held(
        "near-band e=0.7t",
        &bump(0.7 * t, 0.275, 0.2),
        0.0,
        (nearly, nearly_or_empty),
    ));
    wrong.extend(wall_held(
        "height h=1t",
        &grid_ridge(Some(16), t / 0.75),
        0.0,
        (nearly, nearly_or_empty),
    ));
    wrong.extend(wall_held(
        "height h=3t",
        &grid_ridge(Some(16), 3.0 * t / 0.75),
        0.0,
        (partly, partly_or_empty),
    ));
    // (Within half the tolerance all over: one surface, built; only a
    // result less than the allowance may be said to be empty.)
    wrong.extend(wall_held(
        "near-band e=0.4t all over",
        &bump(0.4 * t, 0.0, 1.0),
        0.0,
        (&[], empty),
    ));
    finish(wrong);
}

// ----- what the mend costs (the cost round, 2026-12-04) -------------------

/// `x op y` with the work it charged, in `craft3d_geom::allowance` units
/// (an evaluation of a freeform surface or curve each, what helpers did
/// counted when they are joined: the same on every machine), and its
/// volume or its refusal's words.
fn costed(x: &Body, y: &Body, op: BooleanOp, tol: &Tolerance) -> (u64, Result<f64, String>) {
    let (got, units) = craft3d_geom::allowance::measured(|| boolean(x, y, op, tol));
    (
        units,
        got.map(|r| volume(&r.body)).map_err(|e| e.to_string()),
    )
}

/// Each boolean `(op, expect, most)` of `ops` on `a` and `b` at scale `k`,
/// as given and turned: its work and its answer printed (`COST`), the
/// answer held to `expect` and the work to at most `most` units, the
/// benchmark's way (`main`'s work, the largest over the six placings,
/// with a tenth to spare, measured on `main` 2683a080 beside the head:
/// probe Check 47357717568).
fn cost_held(
    case: &str,
    a: &Body,
    b: &Body,
    ops: &[(BooleanOp, Expect, u64)],
    k: f64,
) -> Vec<String> {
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
        for &(op, expect, most) in ops {
            let (units, got) = costed(&a, &b, op, &tol);
            let label = format!("{case} {op:?} k={k} {how}");
            println!("COST {label}: {units} units, {got:?}");
            let allowance = 2.0 * tol.linear * (area(&a) + area(&b));
            let fine = match (expect, &got) {
                (Expect::Volume(v) | Expect::Either(v, _), Ok(got)) => {
                    (got - v * k * k * k).abs() <= allowance
                }
                (Expect::Refused(words) | Expect::Either(_, words), Err(e)) => {
                    words.iter().any(|w| e.contains(w))
                }
                _ => false,
            };
            if !fine {
                wrong.push(format!("{label}: expected {expect:?}, {got:?}"));
            }
            if units > most {
                wrong.push(format!("{label}: {units} units, more than {most}"));
            }
        }
    }
    wrong
}

/// Two copies of one strip, the second moved half its length along it:
/// their spline tops lie on one surface over the half they share, as the
/// copies of a pattern along a body's extrusion do (random designs
/// 20787031, 20787920, 20805480, 20833802). The march takes the two tops
/// as one surface from its grid; held to each other sample by sample as
/// well, as first handed in, every such pair cost 9 to 32 s in those
/// designs, which `main` does not ask. Built at the closed forms, at the
/// work `main` does; the difference and the intersection at it with the
/// net's work on the answer counted besides (`craft3d_geom`,
/// `intersect/march/proven/net.rs`, charged to the operation since the
/// nineteenth review of the net: by the same rule, the largest of the six
/// placings with a tenth to spare, measured on the head that charges it,
/// where `main` 2683a080 gave 249 600 and 250 900).
#[test]
fn copies_of_a_spline_face_cost_what_they_did() {
    let c = control(3e-7);
    let section = integral(&c, |_, h| h, |_, h| 1.0 + h);
    let mut wrong = Vec::new();
    for k in SCALES {
        let a = extruded(&top_profile(3e-7), k);
        let b = a
            .transformed(&Transform::translation(Vec3::new(0.0, 0.5 * LONG * k, 0.0)))
            .unwrap();
        wrong.extend(cost_held(
            "copies/strip",
            &a,
            &b,
            &[
                (Union, Expect::Volume(1.5 * LONG * section), 1_292_700),
                (Subtract, Expect::Volume(0.5 * LONG * section), 281_000),
                (Intersect, Expect::Volume(0.5 * LONG * section), 282_400),
            ],
            k,
        ));
    }
    finish(wrong);
}

/// The words in which `main` and this branch refuse a spline dome whose
/// apex, on its axis, touches a plane: a contact the Hessian does not
/// classify, at the pole of the dome's chart.
const TOUCH_CURVE: &str = "surfaces that touch along a curve, or with more than second-order contact, without a closed form";

/// A spline face that touches the block above along a line (its top a
/// knot whose two control points lie on z = 1, the rest below), and a
/// dome turned from a spline whose apex touches it at a point: touches
/// the march finds as stationary points within the tolerance. Each takes
/// `main`'s path at `main`'s work, to the same answer: the line's
/// difference built, its union refused as zero thickness and its
/// intersection as empty; the dome's refused, as on `main`. The line's
/// intersection with the net's work on its answer counted besides (charged
/// to the operation since the nineteenth review of the net: by the same
/// rule, measured on the head that charges it, where `main` gave 112 300).
#[test]
fn a_touch_along_a_line_and_at_a_point_costs_what_it_did() {
    let ridge = vec![
        [10.5, -0.01],
        [10.0, -0.05],
        [9.6, 0.0],
        [9.4, 0.0],
        [9.0, -0.05],
        [8.5, -0.01],
    ];
    let strip = LONG * integral(&ridge, |_, h| h, |_, h| 1.0 + h);
    let dome_wall = vec![[2.0, 0.9], [1.0, 0.95], [0.5, 1.0], [0.0, 1.0]];
    let dome_profile = vec![
        line(1, [0.0, 0.0], [2.0, 0.0]),
        line(2, [2.0, 0.0], [2.0, 0.9]),
        spline(3, dome_wall),
        line(4, [0.0, 1.0], [0.0, 0.0]),
    ];
    let empty: &'static [&'static str] = &["the result is empty"];
    let mut wrong = Vec::new();
    for k in SCALES {
        let a = extruded(&top_of(&ridge), k);
        let b = block(k, [8.0, 2.0, 1.0], [11.0, 4.0, 2.0]);
        wrong.extend(cost_held(
            "touch/line",
            &a,
            &b,
            &[
                (Subtract, Expect::Volume(strip), 272_700),
                (Union, Expect::Refused(&[ZERO]), 189_800),
                (Intersect, Expect::Refused(empty), 123_900),
            ],
            k,
        ));
        let a = turned(&dome_profile, k);
        let b = block(k, [-3.0, -3.0, 1.0], [3.0, 3.0, 2.0]);
        wrong.extend(cost_held(
            "touch/point",
            &a,
            &b,
            &[
                (Subtract, Expect::Refused(&[TOUCH_CURVE]), 725_900),
                (Union, Expect::Refused(&[TOUCH_CURVE]), 725_900),
                (Intersect, Expect::Refused(&[TOUCH_CURVE]), 725_900),
            ],
            k,
        ));
    }
    finish(wrong);
}

/// The band itself (the ring against the block above, the band 0.3
/// tolerances), the plateau's dear path: its work counted and held to a
/// bound (the march's own caps; 6.8 million units at most over the six
/// placings, where `main`, which builds the difference wrong, does 2.5 to
/// 3.7 million).
#[test]
fn a_band_costs_a_bounded_work() {
    let c = control(3e-7);
    let above = integral(&c, |_, h| h, |s, h| 2.0 * PI * s * h.max(0.0));
    let ring = integral(&c, |_, h| h, |s, h| 2.0 * PI * s * (1.0 + h));
    let over = 22.0 * 22.0;
    let mut wrong = Vec::new();
    for k in SCALES {
        let a = turned(&top_profile(3e-7), k);
        let b = block(k, [-11.0, -11.0, 1.0], [11.0, 11.0, 2.0]);
        wrong.extend(cost_held(
            "band/ring",
            &a,
            &b,
            &[
                (Subtract, Expect::Volume(ring - above), 7_500_000),
                (Union, Expect::Volume(ring + over - above), 7_500_000),
            ],
            k,
        ));
    }
    finish(wrong);
}

/// The most work, in `craft3d_geom::allowance` units, the union of the
/// plain tube's wall of 72 spans and its cylinder may take (see
/// [`a_wall_on_a_cylinder_is_confirmed_at_a_bounded_cost`]): 2.7 to 4.1
/// million measured with the loops drawn once, the wall in its own
/// parameters (probe Checks 47915303724 and 47917814698; the count moves
/// by what other tests in the same process leave in the shared memos);
/// 8.2 to 10.1 million while the cylinder's side was still told the long
/// way (Checks 47904006124 and 47907569625).
const CONFIRMED_WALL_MOST: u64 = 6_000_000;

/// The plain tube (its wall a spline of 72 spans on the cylinder r = 5)
/// united with its cylinder: the march takes the wall and the cylinder's
/// side as one surface from its grid, and the confirmation holds them to
/// each other at 19 041 samples of the wall, each told inside or outside
/// both faces (2026-12-07, the fourth review of the band's mend, R4-2:
/// 0.43 to 0.51 s a pair where `main` takes 5 to 7 ms for the whole
/// boolean, the outline's winding number found again for every sample).
/// Its work counted (`COST`, with the time it took), held to
/// [`CONFIRMED_WALL_MOST`]; the union at its closed form.
#[test]
fn a_wall_on_a_cylinder_is_confirmed_at_a_bounded_cost() {
    let wall = grid_ridge(None, 0.0);
    let tube = tube_volume(&wall, 0.0, true, 8.0);
    let union = PI * 100.0 + tube;
    let mut wrong = Vec::new();
    for k in SCALES {
        let a = turned(&tube_on(&wall, 0.0, true, 8.0), k);
        let b = turned(&round_tool(0.0), k);
        let tol = tolerance(k);
        let started = std::time::Instant::now();
        let (units, got) = costed(&a, &b, Union, &tol);
        let took = started.elapsed().as_secs_f64();
        println!("COST confirmed wall k={k}: {units} units, {took:.3} s, {got:?}");
        let allowance = 2.0 * tol.linear * (area(&a) + area(&b));
        if !got
            .as_ref()
            .is_ok_and(|v| (v - union * k * k * k).abs() <= allowance)
        {
            wrong.push(format!("k={k}: {got:?}, not {union}"));
        }
        if units > CONFIRMED_WALL_MOST {
            wrong.push(format!(
                "k={k}: {units} units, more than {CONFIRMED_WALL_MOST}"
            ));
        }
    }
    finish(wrong);
}
