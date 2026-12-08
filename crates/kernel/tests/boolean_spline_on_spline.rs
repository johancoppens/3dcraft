//! A spline face that lies on another spline face but for a ridge
//! (2026-12-08; the fourth review of the band's mend, its finding R4-1,
//! `main`'s and 0.3.1's own wrong body): the march takes two spline faces
//! as one surface from its grid of 9 × 9 samples, and a ridge between its
//! lines went unseen. The third review's tube (its inner wall a quadratic
//! spline of 72 spans on the cylinder r = 5 but for a ridge) against a
//! cylinder whose side is itself a spline of other knots on r = 5; ridges
//! of every height from 0.4 to ten tolerances, between the grid's lines,
//! on one and at the border; both faces with ridges; a spline ball, a
//! spline cone and an extruded spline wall on a copy with other knots;
//! the three operations; three scales, as given and turned. Every answer
//! is held to a closed form that owes nothing to the boolean (the
//! profile's integrals by composite Simpson, 256 pieces a span): built
//! within the allowance 2t(S(A) + S(B)), or refused in the words of faces
//! that lie on one another over part of where one is over the other; never
//! another body, never "the result is empty" where something is shared.
//! A ridge within half the tolerance is one surface with the other face
//! (the band), and its body is built.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::needless_range_loop
)]

use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::BooleanOp::{self, Intersect, Subtract, Union};
use craft3d_kernel::boolean::boolean;
use craft3d_kernel::extrude::extrude;
use craft3d_kernel::profile::{Curve2, SketchCurve, Spline2, detect_profiles};
use craft3d_kernel::revolve::revolve;
use craft3d_math::Portable;
use craft3d_math::{Frame, Tolerance, Transform, Vec3};
use craft3d_topo::{Body, mass_properties};
use std::f64::consts::PI;

const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];
const DEG: f64 = PI / 180.0;
/// The words of a refusal of faces that lie on one another over part of
/// where one is over the other (`coincide::PARTLY`, `NEARLY_ON`).
const PART_OVER: &str = "lie on one another over part of where one is over the other";

fn tolerance(k: f64) -> Tolerance {
    Tolerance::new(1e-6 * k, 1e-9).unwrap()
}

// ----- splines ---------------------------------------------------------------

/// A quadratic spline in the sketch: clamped knots and control points.
#[derive(Clone)]
struct Spl {
    knots: Vec<f64>,
    ctrl: Vec<[f64; 2]>,
}

fn uniform(spans: usize) -> Vec<f64> {
    let mut k = vec![0.0; 3];
    for i in 1..spans {
        k.push(i as f64 / spans as f64);
    }
    k.extend([1.0; 3]);
    k
}

fn greville(knots: &[f64], i: usize) -> f64 {
    0.5 * (knots[i + 1] + knots[i + 2])
}

fn lerp(a: [f64; 2], b: [f64; 2], x: f64) -> [f64; 2] {
    [a[0] + (b[0] - a[0]) * x, a[1] + (b[1] - a[1]) * x]
}

/// The point and the derivative of span `s` (knots `s` to `s + 1`) at `t`.
fn at_span(w: &Spl, s: usize, t: f64) -> ([f64; 2], [f64; 2]) {
    let kn = &w.knots;
    let (p0, p1, p2) = (w.ctrl[s - 2], w.ctrl[s - 1], w.ctrl[s]);
    let a1 = (t - kn[s - 1]) / (kn[s + 1] - kn[s - 1]);
    let a2 = (t - kn[s]) / (kn[s + 2] - kn[s]);
    let (q0, q1) = (lerp(p0, p1, a1), lerp(p1, p2, a2));
    let h = kn[s + 1] - kn[s];
    (
        lerp(q0, q1, (t - kn[s]) / h),
        [2.0 * (q1[0] - q0[0]) / h, 2.0 * (q1[1] - q0[1]) / h],
    )
}

/// ∫ g(point, derivative) dt over the spline: composite Simpson, 256
/// pieces a span (exact to rounding for the polynomials below).
fn integral(w: &Spl, g: &dyn Fn([f64; 2], [f64; 2]) -> f64) -> f64 {
    let n = w.ctrl.len();
    let mut total = 0.0;
    for s in 2..n {
        let (a, b) = (w.knots[s], w.knots[s + 1]);
        if b <= a {
            continue;
        }
        let m = 256;
        let h = (b - a) / m as f64;
        let mut sum = 0.0;
        for i in 0..=m {
            let (p, d) = at_span(w, s, a + h * i as f64);
            let weight = if i == 0 || i == m {
                1.0
            } else if i % 2 == 1 {
                4.0
            } else {
                2.0
            };
            sum += weight * g(p, d);
        }
        total += sum * h / 3.0;
    }
    total
}

/// ∫ r² dz along the spline (r the sketch's x, z its y).
fn r2dz(w: &Spl) -> f64 {
    integral(w, &|p, d| p[0] * p[0] * d[1])
}

/// A wall whose control point `i`, at the Greville abscissa `g`, is at
/// `r(i, g)` and at the height `z0 + (z1 − z0) g`.
fn wall(knots: Vec<f64>, r: &dyn Fn(usize, f64) -> f64, z0: f64, z1: f64) -> Spl {
    let n = knots.len() - 3;
    let ctrl = (0..n)
        .map(|i| {
            let g = greville(&knots, i);
            [r(i, g), z0 + (z1 - z0) * g]
        })
        .collect();
    Spl { knots, ctrl }
}

/// The arc of the circle about (0, 0) of radius `rad` from the angle `a` to
/// `b` as a polynomial quadratic spline of `n` equal spans, each span the
/// parabola tangent to the circle at its ends (at most rad Δ⁴ / 128 off).
fn arc(rad: f64, a: f64, b: f64, n: usize) -> Spl {
    let step = (b - a) / n as f64;
    let reach = rad / (0.5 * step).pcos();
    let at = |angle: f64, r: f64| {
        let (s, c) = angle.psin_cos();
        [r * c, r * s]
    };
    let mut ctrl = vec![at(a, rad)];
    for i in 1..=n {
        ctrl.push(at(a + (i as f64 - 0.5) * step, reach));
    }
    ctrl.push(at(b, rad));
    Spl {
        knots: uniform(n),
        ctrl,
    }
}

/// `w` with control point `m` moved by `d` towards the axis.
fn inward(w: &Spl, m: usize, d: f64) -> Spl {
    let mut out = w.clone();
    out.ctrl[m][0] -= d;
    out
}

/// `w` with a knot inserted in the middle of every span (Boehm): the same
/// curve on twice the spans.
fn refined(w: &Spl) -> Spl {
    let mut s = w.clone();
    let mut t = 0;
    while t + 3 < s.knots.len() {
        let (a, b) = (s.knots[t + 2], s.knots[t + 3]);
        if b > a {
            let knot = 0.5 * (a + b);
            let span = t + 2;
            let mut ctrl = Vec::with_capacity(s.ctrl.len() + 1);
            for i in 0..=s.ctrl.len() {
                if i + 1 < span || i > span {
                    let j = if i > span { i - 1 } else { i };
                    ctrl.push(s.ctrl[j]);
                } else {
                    let alpha = (knot - s.knots[i]) / (s.knots[i + 2] - s.knots[i]);
                    ctrl.push(lerp(s.ctrl[i - 1], s.ctrl[i], alpha));
                }
            }
            s.ctrl = ctrl;
            s.knots.insert(span + 1, knot);
            t += 2;
        } else {
            t += 1;
        }
    }
    s
}

fn line(id: u64, start: [f64; 2], end: [f64; 2]) -> SketchCurve {
    SketchCurve {
        id,
        curve: Curve2::Line { start, end },
    }
}

fn spline(id: u64, w: &Spl) -> SketchCurve {
    SketchCurve {
        id,
        curve: Curve2::Spline(Spline2 {
            degree: 2,
            knots: w.knots.clone(),
            control: w.ctrl.clone(),
        }),
    }
}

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

/// The profile (r, z) turned a whole turn about the world z axis.
fn turned(curves: &[SketchCurve], k: f64) -> Body {
    let tol = tolerance(k);
    let curves = scaled(curves, k);
    let profiles = detect_profiles(&curves, &tol).unwrap();
    let plane = Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::X).unwrap();
    revolve(
        &profiles,
        &plane,
        [0.0, 0.0],
        [0.0, 1.0],
        0.0,
        2.0 * PI,
        &tol,
    )
    .unwrap()
    .body
}

/// The region of the sketch's (x, y) plane bounded by `curves`, slid up by
/// 2 along z.
fn slid(curves: &[SketchCurve], k: f64) -> Body {
    let tol = tolerance(k);
    let curves = scaled(curves, k);
    let profiles = detect_profiles(&curves, &tol).unwrap();
    extrude(&profiles, &Frame::WORLD, 0.0, 2.0 * k, &tol)
        .unwrap()
        .body
}

/// The tube whose inner wall is `w` and whose outer wall is r = `outer`.
fn around(w: &Spl, outer: f64) -> Vec<SketchCurve> {
    let (start, end) = (w.ctrl[0], *w.ctrl.last().unwrap());
    vec![
        spline(1, w),
        line(2, end, [outer, end[1]]),
        line(3, [outer, end[1]], [outer, start[1]]),
        line(4, [outer, start[1]], start),
    ]
}

/// π ∫ (outer² − r²) dz: the volume of [`around`].
fn around_volume(w: &Spl, outer: f64) -> f64 {
    let (start, end) = (w.ctrl[0], *w.ctrl.last().unwrap());
    PI * (outer * outer * (end[1] - start[1]) - r2dz(w))
}

/// The body inside the wall `w`, closed to the axis by discs (or by the
/// wall itself where it ends on the axis).
fn inside(w: &Spl) -> Vec<SketchCurve> {
    let (start, end) = (w.ctrl[0], *w.ctrl.last().unwrap());
    let mut curves = vec![spline(1, w)];
    if end[0] > 0.0 {
        curves.push(line(2, end, [0.0, end[1]]));
    }
    curves.push(line(3, [0.0, end[1]], [0.0, start[1]]));
    if start[0] > 0.0 {
        curves.push(line(4, [0.0, start[1]], start));
    }
    curves
}

/// π ∫ r² dz: the volume of [`inside`].
fn inside_volume(w: &Spl) -> f64 {
    PI * r2dz(w)
}

/// The cylinder r = 5 from z = −1 to 3, its side a spline on 37 control
/// points (35 spans: not the knots of the tube's wall).
fn cylinder_side() -> Spl {
    wall(uniform(35), &|_, _| 5.0, -1.0, 3.0)
}

fn turn(k: f64) -> Transform {
    Transform::rotation_about(Vec3::new(1.0, -2.0, 0.5) * k, Vec3::new(1.0, 2.0, 3.0), 0.7).unwrap()
}

// ----- judging -------------------------------------------------------------

/// The volumes of A and B and of what they share, at scale 1.
#[derive(Clone, Copy, Debug)]
struct Truth {
    a: f64,
    b: f64,
    common: f64,
}

fn truth_of(t: Truth, op: BooleanOp, swapped: bool) -> f64 {
    match (op, swapped) {
        (Intersect, _) => t.common,
        (Union, _) => t.a + t.b - t.common,
        (Subtract, false) => t.a - t.common,
        (Subtract, true) => t.b - t.common,
    }
}

/// What may be said of a case.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum May {
    /// Only built, right.
    Build,
    /// Built right, or refused as faces that lie on one another over part
    /// of where one is over the other.
    BuildOrPartly,
    /// Built right, or refused by the march as surfaces nearly coincident
    /// over too large an area, as `main` refuses it (a ridge within half
    /// the tolerance at control point 16 or 1: owed, `main`'s own).
    BuildOrMarch,
}

/// The march's words for surfaces it could not trace that lie within the
/// tolerance of each other over an area.
const MARCH_AREA: &str =
    "the surfaces are tangent or nearly coincident over too large an area to intersect";

/// The four booleans, or those of `ops`, of `a` and `b` at scale `k`,
/// as given or turned: each built within the allowance of the closed
/// form or refused as `may` allows. Failures are listed in `failures`, a
/// line for each answer printed.
#[allow(clippy::too_many_arguments)]
fn judge(
    case: &str,
    a: &Body,
    b: &Body,
    truth: Truth,
    k: f64,
    turned_too: bool,
    ops: &[(BooleanOp, bool)],
    may: May,
    failures: &mut Vec<String>,
) {
    let tol = tolerance(k);
    let k3 = k * k * k;
    let placings: &[bool] = if turned_too { &[false, true] } else { &[false] };
    for &is_turned in placings {
        let (a, b) = if is_turned {
            (
                a.transformed(&turn(k)).unwrap(),
                b.transformed(&turn(k)).unwrap(),
            )
        } else {
            (a.clone(), b.clone())
        };
        let sa = mass_properties(&a).map_or(f64::NAN, |m| m.area);
        let sb = mass_properties(&b).map_or(f64::NAN, |m| m.area);
        let allowance = 2.0 * tol.linear * (sa + sb) / k3;
        for &(op, swapped) in ops {
            let (x, y) = if swapped { (&b, &a) } else { (&a, &b) };
            let started = std::time::Instant::now();
            let got = boolean(x, y, op, &tol);
            let took = started.elapsed().as_secs_f64();
            let want = truth_of(truth, op, swapped);
            let label = format!(
                "{case} {op:?}{} k={k}{}",
                if swapped { " (swapped)" } else { "" },
                if is_turned { " turned" } else { "" }
            );
            let said = match &got {
                Ok(r) => {
                    let v = mass_properties(&r.body).map_or(f64::NAN, |m| m.volume) / k3;
                    let off = (v - want).abs() / allowance;
                    if off <= 1.0 {
                        format!("built right: {v:.9} for {want:.9}")
                    } else {
                        failures.push(format!(
                            "{label}: WRONG, {v:.9} where {want:.9} is true ({off:.2} allowances off)"
                        ));
                        format!("built WRONG: {v:.9} for {want:.9}")
                    }
                }
                Err(KernelError::EmptyResult { .. }) if want <= allowance => {
                    "empty, rightly".to_string()
                }
                Err(e @ KernelError::EmptyResult { .. }) => {
                    failures.push(format!("{label}: said empty where {want:.9} is true: {e}"));
                    format!("UNTRUE EMPTY: {e}")
                }
                Err(e) => {
                    let words = e.to_string();
                    let allowed = match may {
                        May::Build => false,
                        May::BuildOrPartly => words.contains(PART_OVER),
                        May::BuildOrMarch => words.contains(MARCH_AREA),
                    };
                    if !allowed {
                        failures.push(format!("{label}: refused: {words}"));
                    }
                    format!("refused: {words}")
                }
            };
            println!("{label}: {said} [{took:.3} s]");
        }
    }
}

const ALL: [(BooleanOp, bool); 4] = [
    (Subtract, false),
    (Subtract, true),
    (Intersect, false),
    (Union, false),
];

/// The difference and the intersection.
const TWO: [(BooleanOp, bool); 2] = [(Subtract, false), (Intersect, false)];

fn done(failures: &[String]) {
    assert!(
        failures.is_empty(),
        "{} failed: {failures:#?}",
        failures.len()
    );
}

// ----- the cases -----------------------------------------------------------

/// The tube of the third review, its inner wall the cylinder r = 5 from
/// z = 0 to 2 on 72 spans with control point `m` moved `d` into the tool,
/// against the cylinder r = 5 from −1 to 3 with a spline side of 35
/// spans: the tube, the tool and the closed form.
fn tube_and_tool(m: Option<usize>, d: f64, k: f64) -> (Body, Body, Truth) {
    let plain = wall(uniform(72), &|_, _| 5.0, 0.0, 2.0);
    let w = m.map_or_else(|| plain.clone(), |m| inward(&plain, m, d));
    tube_on_tool(&plain, &w, k)
}

/// The tube whose inner wall is `w` (on the cylinder r = 5 but where it is
/// moved from `plain`) against the cylinder of [`tube_and_tool`].
fn tube_on_tool(plain: &Spl, w: &Spl, k: f64) -> (Body, Body, Truth) {
    let (plain, w) = (plain.clone(), w.clone());
    let side = cylinder_side();
    let tool = vec![
        line(1, [0.0, -1.0], [5.0, -1.0]),
        spline(2, &side),
        line(3, [5.0, 3.0], [0.0, 3.0]),
        line(4, [0.0, 3.0], [0.0, -1.0]),
    ];
    let va = around_volume(&w, 8.0);
    let truth = Truth {
        a: va,
        b: PI * 25.0 * 4.0,
        common: va - around_volume(&plain, 8.0),
    };
    (turned(&around(&w, 8.0), k), turned(&tool, k), truth)
}

/// The review's case, as it gave it (Checks 47891474666, 47891481990): a
/// ridge 0.003 high (control point 16 or 40 moved 0.004) between the
/// grid's lines; `main` built 24 bodies of 48 wrong and said 12 times that
/// nothing is left.
#[test]
fn the_reviewers_ridged_tube_on_a_spline_cylinder() {
    let mut failures = Vec::new();
    for m in [16, 40] {
        for k in SCALES {
            let (a, b, truth) = tube_and_tool(Some(m), 0.004, k);
            judge(
                &format!("tube, ridge 0.003 at control point {m}"),
                &a,
                &b,
                truth,
                k,
                true,
                &ALL,
                May::BuildOrPartly,
                &mut failures,
            );
        }
    }
    done(&failures);
}

/// The review of spline-on-spline (2026-12-08, R1-1): the tube's wall on
/// a thousand spans, control points 186 to 190 moved 0.03 into the tool (a
/// ridge 0.03 high between the grid's lines). Eight samples a span of
/// such a face pass the most one comparison asks, and it was not sampled
/// at all: the grid's word stood, the tube less the tool 245.053626123
/// where 245.044226980 is true, and "the result is empty" where 0.0094 is
/// shared (as on `main`). Sampled more thinly now (four a span), it is
/// refused as faces partly on one another, or built right.
#[test]
fn a_ridge_on_a_wall_of_a_thousand_spans_is_held_too() {
    let mut failures = Vec::new();
    let plain = wall(uniform(1000), &|_, _| 5.0, 0.0, 2.0);
    let w = (186..=190).fold(plain.clone(), |w, m| inward(&w, m, 0.03));
    let (a, b, truth) = tube_on_tool(&plain, &w, 1.0);
    judge(
        "tube of 1000 spans, ridge 0.03 at control points 186-190",
        &a,
        &b,
        truth,
        1.0,
        false,
        &TWO,
        May::BuildOrPartly,
        &mut failures,
    );
    done(&failures);
}

/// The tube without a ridge on the spline cylinder of other knots: one
/// surface within the tolerance, built right in every operation.
#[test]
fn a_plain_tube_on_a_spline_cylinder_is_built() {
    let mut failures = Vec::new();
    for k in SCALES {
        let (a, b, truth) = tube_and_tool(None, 0.0, k);
        judge(
            "plain tube",
            &a,
            &b,
            truth,
            k,
            true,
            &ALL,
            May::Build,
            &mut failures,
        );
    }
    done(&failures);
}

/// Ridges from 0.4 to ten tolerances high (a quadratic B-spline's bump is
/// three quarters of its control point's move), between the grid's lines
/// (control point 16), on one (19, about z = 0.5) and at the border (1):
/// within half the tolerance built as on one surface, or refused by the
/// march as `main` refuses it (at 16 and 1: the march cannot trace a
/// distance between nothing and 0.4 tolerances over an area, and nothing
/// tells it the faces are on one another there; owed); higher, built right
/// or refused as faces partly on one another, never another body.
#[test]
fn ridges_of_every_height_between_on_and_at_the_border() {
    let mut failures = Vec::new();
    for (k, turned_too, heights) in [
        (1.0, false, &[0.4, 0.75, 1.5, 3.0, 10.0][..]),
        (1e3, true, &[0.75, 3.0][..]),
    ] {
        let t = tolerance(k).linear;
        for &h in heights {
            for m in [16, 19, 1] {
                let (a, b, truth) = tube_and_tool(Some(m), h * t / 0.75 / k, k);
                judge(
                    &format!("ridge {h} t at control point {m}"),
                    &a,
                    &b,
                    truth,
                    k,
                    turned_too,
                    &TWO,
                    if h < 0.5 {
                        May::BuildOrMarch
                    } else {
                        May::BuildOrPartly
                    },
                    &mut failures,
                );
            }
        }
    }
    done(&failures);
}

/// Both faces with ridges: the tube's into the tool at control point 16
/// (z near 0.43), the tool's side moved in at its control point 20 (z near
/// 1.2), away from the tube.
#[test]
fn both_faces_with_ridges() {
    let mut failures = Vec::new();
    for k in SCALES {
        let plain = wall(uniform(72), &|_, _| 5.0, 0.0, 2.0);
        let w = inward(&plain, 16, 0.004);
        let side = inward(&cylinder_side(), 20, 0.004);
        let tool = vec![
            line(1, [0.0, -1.0], [5.0, -1.0]),
            spline(2, &side),
            line(3, [5.0, 3.0], [0.0, 3.0]),
            line(4, [0.0, 3.0], [0.0, -1.0]),
        ];
        let va = around_volume(&w, 8.0);
        let truth = Truth {
            a: va,
            b: PI * r2dz(&side),
            common: va - around_volume(&plain, 8.0),
        };
        judge(
            "both ridged",
            &turned(&around(&w, 8.0), k),
            &turned(&tool, k),
            truth,
            k,
            k == 1.0,
            &ALL,
            May::BuildOrPartly,
            &mut failures,
        );
    }
    done(&failures);
}

/// A spline ball (a meridian of 181 polynomial spans from pole to pole,
/// within 4e-9 of the sphere r = 5) and, on it, a tube whose inner wall is
/// the meridian from −40° to 40° on 117 spans: plain, built; with control
/// point 13 moved 0.008 into the ball, built right or refused.
#[test]
fn a_tube_on_a_spline_ball() {
    let mut failures = Vec::new();
    let mut meridian = arc(5.0, -90.0 * DEG, 90.0 * DEG, 181);
    // Its ends on the axis exactly (the cosine of a right angle is not 0).
    let last = meridian.ctrl.len() - 1;
    meridian.ctrl[0][0] = 0.0;
    meridian.ctrl[last][0] = 0.0;
    let plain = arc(5.0, -40.0 * DEG, 40.0 * DEG, 117);
    for (ridge, may) in [(None, May::Build), (Some(13), May::BuildOrPartly)] {
        let w = ridge.map_or_else(|| plain.clone(), |m| inward(&plain, m, 0.008));
        let va = around_volume(&w, 8.0);
        let truth = Truth {
            a: va,
            b: inside_volume(&meridian),
            common: va - around_volume(&plain, 8.0),
        };
        for (k, turned_too) in [(1.0, true), (1e-3, false), (1e3, false)] {
            judge(
                &format!("tube on a spline ball, ridge {ridge:?}"),
                &turned(&around(&w, 8.0), k),
                &turned(&inside(&meridian), k),
                truth,
                k,
                turned_too,
                &TWO,
                may,
                &mut failures,
            );
        }
    }
    done(&failures);
}

/// A spline cone (r = 5 − z / 2 from z = −1 to 3 on 35 spans) and, on it,
/// a tube whose inner wall is the same line from z = 0 to 2 on 72 spans:
/// plain, built; with control point 16 moved 0.004 into the cone, built
/// right or refused.
#[test]
fn a_tube_on_a_spline_cone() {
    let mut failures = Vec::new();
    let r = |z: f64| 5.0 - 0.5 * z;
    let side = wall(uniform(35), &|_, g| r(-1.0 + 4.0 * g), -1.0, 3.0);
    let plain = wall(uniform(72), &|_, g| r(2.0 * g), 0.0, 2.0);
    for (ridge, may) in [(None, May::Build), (Some(16), May::BuildOrPartly)] {
        let w = ridge.map_or_else(|| plain.clone(), |m| inward(&plain, m, 0.004));
        let va = around_volume(&w, 8.0);
        let truth = Truth {
            a: va,
            b: inside_volume(&side),
            common: va - around_volume(&plain, 8.0),
        };
        for (k, turned_too) in [(1.0, true), (1e-3, false), (1e3, false)] {
            judge(
                &format!("tube on a spline cone, ridge {ridge:?}"),
                &turned(&around(&w, 8.0), k),
                &turned(&inside(&side), k),
                truth,
                k,
                turned_too,
                &TWO,
                may,
                &mut failures,
            );
        }
    }
    done(&failures);
}

/// An extruded spline wall on a copy of itself with other knots: the
/// region under a wavy spline y = f(x) (24 spans) slid up by 2, against
/// the region above it to y = 3 whose edge is the same curve with a knot
/// in the middle of every span (48 spans); plain, built; with the lower
/// region's control point 9 moved 0.004 up into the other, built right or
/// refused.
#[test]
fn an_extruded_spline_wall_on_a_copy_with_other_knots() {
    let mut failures = Vec::new();
    let knots = uniform(24);
    let wave = Spl {
        ctrl: (0..26)
            .map(|i| {
                let g = greville(&knots, i);
                [6.0 * g, 1.5 + 0.3 * (i as f64).psin()]
            })
            .collect(),
        knots,
    };
    let finer = refined(&wave);
    // Areas by Green: ∫ y dx along the curve, x rising.
    let under = |w: &Spl| integral(w, &|p, d| p[1] * d[0]);
    for (ridge, may) in [(None, May::Build), (Some(9), May::BuildOrPartly)] {
        let mut low = wave.clone();
        if let Some(m) = ridge {
            low.ctrl[m][1] += 0.004;
        }
        let (l0, l1) = (low.ctrl[0], *low.ctrl.last().unwrap());
        let below = vec![
            spline(1, &low),
            line(2, l1, [6.0, 0.0]),
            line(3, [6.0, 0.0], [0.0, 0.0]),
            line(4, [0.0, 0.0], l0),
        ];
        let (f0, f1) = (finer.ctrl[0], *finer.ctrl.last().unwrap());
        let above = vec![
            spline(5, &finer),
            line(6, f1, [6.0, 3.0]),
            line(7, [6.0, 3.0], [0.0, 3.0]),
            line(8, [0.0, 3.0], f0),
        ];
        let truth = Truth {
            a: 2.0 * under(&low),
            b: 2.0 * (18.0 - under(&finer)),
            common: 2.0 * (under(&low) - under(&wave)),
        };
        for (k, turned_too) in [(1.0, true), (1e-3, false), (1e3, false)] {
            judge(
                &format!("extruded wall on a copy with other knots, ridge {ridge:?}"),
                &slid(&below, k),
                &slid(&above, k),
                truth,
                k,
                turned_too,
                &ALL,
                may,
                &mut failures,
            );
        }
    }
    done(&failures);
}

/// The price (run by hand: `--ignored --nocapture --test-threads=1`): the
/// time and the counted work of booleans between two spline faces that do
/// lie on each other, the tube's wall on the spline cylinder, the wall on
/// 72, 300 and 980 even spans and on 300 uneven ones, each asked twice
/// (cold, warm); and walls off the cylinder by 0.3, 0.7, 1.2 and 1.9
/// tolerances (within the tolerance, so `main` takes them as one; held to
/// each other, those beyond half of it are refused): what each gives.
#[test]
#[ignore = "the price, measured by hand"]
fn the_price_of_holding_spline_faces_to_each_other() {
    let k = 1.0;
    let tol = tolerance(k);
    let side = cylinder_side();
    let tool = turned(
        &[
            line(1, [0.0, -1.0], [5.0, -1.0]),
            spline(2, &side),
            line(3, [5.0, 3.0], [0.0, 3.0]),
            line(4, [0.0, 3.0], [0.0, -1.0]),
        ],
        k,
    );
    let uneven = |spans: usize| {
        let mut knots = vec![0.0; 3];
        for i in 1..spans {
            let x = i as f64 / spans as f64;
            knots.push(x + 0.3 * x * (1.0 - x) * (7.0 * x).psin());
        }
        knots.extend([1.0; 3]);
        knots
    };
    let mut walls: Vec<(String, Spl)> = Vec::new();
    for spans in [72, 300, 980] {
        walls.push((
            format!("{spans} even spans"),
            wall(uniform(spans), &|_, _| 5.0, 0.0, 2.0),
        ));
    }
    walls.push((
        "300 uneven spans".to_string(),
        wall(uneven(300), &|_, _| 5.0, 0.0, 2.0),
    ));
    for off in [0.3, 0.7, 1.2, 1.9] {
        walls.push((
            format!("72 spans, {off} t off the cylinder"),
            wall(uniform(72), &|_, _| 5.0 + off * 1e-6, 0.0, 2.0),
        ));
    }
    for (what, w) in &walls {
        let tube = turned(&around(w, 8.0), k);
        for op in [Subtract, Intersect, Union] {
            for round in ["cold", "warm"] {
                let before = craft3d_geom::allowance::asked();
                let started = std::time::Instant::now();
                let got = boolean(&tube, &tool, op, &tol);
                let took = started.elapsed().as_secs_f64();
                let asked = craft3d_geom::allowance::asked().saturating_sub(before);
                let said = match &got {
                    Ok(r) => format!(
                        "built, {:.9}",
                        mass_properties(&r.body).map_or(f64::NAN, |m| m.volume)
                    ),
                    Err(e) => format!("refused: {e}"),
                };
                println!("PRICE {what} {op:?} {round}: {took:.3} s, {asked} units, {said}");
            }
        }
    }
}
