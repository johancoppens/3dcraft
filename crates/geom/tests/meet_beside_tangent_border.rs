//! Real crossings beside a border along which the surfaces are tangent
//! (the review of 2026-12-01 of docs/design/booleans.md › *A seed beside a
//! border of tangency*): a spline patch tangent to the plane z = 0 along
//! its border x = 0 that also crosses it cleanly further out. A seed on
//! such a crossing is no seed beside the border, and the crossing is found
//! as `main` found it before the rule (`Marcher::beside_tangent`), while
//! the border, which lies on the plane, is a curve of its own.
//!
//! - *A*: `z = β x² (x − xs)`, dipping below the plane by half a tolerance
//!   at most and crossing it at `x = xs`, a thousand tolerances out, at a
//!   sine of 3.4e-3. The three samples the rule first took read 0.85
//!   tolerance at most there, and every seed of the line was dropped: the
//!   border alone came back.
//! - *C*: `z = A ξ³ (ξ − ¼)(ξ − ½)(ξ − ¾)(ξ − 1)`, `ξ = x / xs`, `xs` ten
//!   thousand tolerances: crossings at a quarter, half, three quarters and
//!   the whole of `xs`. From the last, nearly square to the plane, the
//!   three samples fell on the other three, and it was lost.
//!
//! Each at 1e-3, 1 and 1e3 times its size (the tolerance a millionth of
//! the scale), as built and turned out of the axes: the meeting is the
//! border and every crossing, each curve on both surfaces within half the
//! tolerance at 129 places and by its own deviation, along its line.

#![allow(
    clippy::unwrap_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::print_stdout
)]

use craft3d_geom::intersect::{SurfaceMeeting, meet_surfaces};
use craft3d_geom::{NurbsSurface, Plane, Surface};
use craft3d_math::{Bbox3, Frame, Tolerance, Transform, Vec3};

const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

fn tolerance(k: f64) -> Tolerance {
    Tolerance::new(1e-6 * k, 1e-9).unwrap()
}

fn binom(n: usize, k: usize) -> f64 {
    let mut r = 1.0;
    for i in 0..k {
        r *= (n - i) as f64 / (i + 1) as f64;
    }
    r
}

/// The Bernstein coefficients on [0, 1] of the polynomial with power
/// coefficients `a`.
fn bernstein(a: &[f64]) -> Vec<f64> {
    let n = a.len() - 1;
    (0..=n)
        .map(|i| (0..=i).map(|j| binom(i, j) / binom(n, j) * a[j]).sum())
        .collect()
}

fn mul(p: &[f64], q: &[f64]) -> Vec<f64> {
    let mut r = vec![0.0; p.len() + q.len() - 1];
    for (i, a) in p.iter().enumerate() {
        for (j, b) in q.iter().enumerate() {
            r[i + j] += a * b;
        }
    }
    r
}

/// The patch `x = l u`, `y = w v`, `z = z(u)` (power coefficients in `u`),
/// a NURBS surface of degree (n, 1), each control point turned by `turn`.
fn patch(l: f64, w: f64, z: &[f64], turn: &Transform) -> Surface {
    let n = z.len() - 1;
    let b = bernstein(z);
    let mut ctrl = Vec::new();
    for (i, zi) in b.iter().enumerate() {
        let x = l * i as f64 / n as f64;
        ctrl.push(turn.point(Vec3::new(x, 0.0, *zi)));
        ctrl.push(turn.point(Vec3::new(x, w, *zi)));
    }
    let mut knots_u = vec![0.0; n + 1];
    knots_u.extend(vec![1.0; n + 1]);
    Surface::Nurbs(
        NurbsSurface::new(
            n,
            1,
            knots_u,
            vec![0.0, 0.0, 1.0, 1.0],
            n + 1,
            2,
            ctrl,
            vec![1.0; 2 * (n + 1)],
        )
        .unwrap(),
    )
}

/// The plane z = 0, turned.
fn plane(turn: &Transform) -> Surface {
    Surface::Plane(Plane::new(turn.frame(&Frame::WORLD).unwrap()))
}

fn off(surface: &Surface, p: Vec3) -> f64 {
    let (u, v) = surface.project(p).unwrap();
    surface.eval(u, v).distance(p)
}

/// The box of the patch, sampled, grown by a tenth of its size.
fn room(chart: &Surface) -> Bbox3 {
    let ((u0, u1), (v0, v1)) = chart.domain();
    let mut places = Vec::new();
    for i in 0..=64 {
        for j in 0..=8 {
            let (s, r) = (f64::from(i) / 64.0, f64::from(j) / 8.0);
            places.push(chart.eval(u0 + (u1 - u0) * s, v0 + (v1 - v0) * r));
        }
    }
    let (lo, hi) = Bbox3::from_points(places).corners().unwrap();
    let g = 0.1 * lo.distance(hi);
    Bbox3::from_corners(lo - Vec3::new(g, g, g), hi + Vec3::new(g, g, g))
}

/// What is wrong with the meeting of `chart` and the plane: not one curve
/// along each of the lines `x = c` of `lines` (in the patch's own frame,
/// `back` turning a place into it) across the patch's width `w`, or a
/// curve off either surface by more than half the tolerance.
fn wrong(
    label: &str,
    (chart, field): (&Surface, &Surface),
    tol: &Tolerance,
    (lines, w): (&[f64], f64),
    back: &Transform,
) -> Vec<String> {
    let t = tol.linear;
    let met = match meet_surfaces(chart, field, &room(chart), tol) {
        Ok(SurfaceMeeting::Meets(m)) => m,
        Ok(other) => return vec![format!("{label}: {other:?}")],
        Err(e) => return vec![format!("{label}: refused: {e}")],
    };
    let mut found = Vec::new();
    // Each curve's x (the place of its line) and its spread in y.
    let mut along: Vec<(f64, f64, f64)> = Vec::new();
    for (n, c) in met.curves.iter().enumerate() {
        let (mut x0, mut x1, mut y0, mut y1, mut worst) = (
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
            0.0_f64,
        );
        for i in 0..=128 {
            let p = c
                .curve
                .eval(c.range.0 + (c.range.1 - c.range.0) * f64::from(i) / 128.0);
            worst = worst.max(off(chart, p)).max(off(field, p));
            let q = back.point(p);
            (x0, x1) = (x0.min(q.x), x1.max(q.x));
            (y0, y1) = (y0.min(q.y), y1.max(q.y));
        }
        println!(
            "{label}: curve {n}: x [{:.4}, {:.4}] tol, y [{:.3}, {:.3}] of the width, {:.3e} tol off, deviation {:.3e} tol",
            x0 / t,
            x1 / t,
            y0 / w,
            y1 / w,
            worst / t,
            c.deviation / t
        );
        if !(worst <= 0.5 * t && c.deviation <= 0.5 * t) {
            found.push(format!(
                "{label}: curve {n} is {:e} tolerances off the surfaces (deviation {:e})",
                worst / t,
                c.deviation / t
            ));
        }
        along.push((0.5 * (x0 + x1), x1 - x0, y1 - y0));
    }
    if met.curves.len() != lines.len() {
        found.push(format!(
            "{label}: {} curves where the border and {} crossings are {}",
            met.curves.len(),
            lines.len() - 1,
            lines.len()
        ));
    }
    // A curve on none of the lines (a second trace beside the border, as
    // `main` gave turned): where it lies and how far from the border.
    for (n, &(x, spread, width)) in along.iter().enumerate() {
        let on_a_line = lines
            .iter()
            .any(|&c| (x - c).abs() <= t && spread <= t && width >= 0.99 * w);
        if !on_a_line {
            found.push(format!(
                "{label}: curve {n} lies on none of the lines: at x = {:.4} tolerances from the border (spread {:.4}), over {:.3} of the width",
                x / t,
                spread / t,
                width / w
            ));
        }
    }
    for &c in lines {
        let on_line = along
            .iter()
            .any(|&(x, spread, width)| (x - c).abs() <= t && spread <= t && width >= 0.99 * w);
        if !on_line {
            found.push(format!(
                "{label}: no curve along x = {:.1} tolerances across the patch",
                c / t
            ));
        }
    }
    found
}

/// The turns: none, and 0.7 about (1, 2, 3).
fn turns() -> [(&'static str, Transform); 2] {
    [
        ("", Transform::translation(Vec3::new(0.0, 0.0, 0.0))),
        (
            " turned",
            Transform::rotation(Vec3::new(1.0, 2.0, 3.0), 0.7).unwrap(),
        ),
    ]
}

#[test]
fn a_clean_crossing_a_thousand_tolerances_beside_a_border_of_tangency_is_found() {
    let mut found = Vec::new();
    for k in SCALES {
        for (name, turn) in turns() {
            let tol = tolerance(k);
            let t = tol.linear;
            let xs = 1000.0 * t;
            let (l, w) = (4.0 * xs, 4.0 * xs);
            // Its least, at x = 2 xs / 3, half a tolerance below the plane.
            let beta = 6.75 * 0.5 * t / (xs * xs * xs);
            let z = [0.0, 0.0, -beta * xs * l * l, beta * l * l * l];
            let chart = patch(l, w, &z, &turn);
            let field = plane(&turn);
            let back = turn.inverse().unwrap();
            found.extend(wrong(
                &format!("A k={k}{name}"),
                (&chart, &field),
                &tol,
                (&[0.0, xs], w),
                &back,
            ));
        }
    }
    assert!(found.is_empty(), "{}", found.join("\n"));
}

#[test]
fn a_crossing_whose_way_to_the_border_crosses_three_times_is_found() {
    let mut found = Vec::new();
    for k in SCALES {
        for (name, turn) in turns() {
            let tol = tolerance(k);
            let t = tol.linear;
            let xs = 1e4 * t;
            let (l, w) = (1.05 * xs, xs);
            // A ξ³ (ξ − ¼)(ξ − ½)(ξ − ¾)(ξ − 1) at ξ = 1.05 u, A = 2e5 tol.
            let mut z = vec![2e5 * t];
            for _ in 0..3 {
                z = mul(&z, &[0.0, 1.05]);
            }
            for zero in [0.25, 0.5, 0.75, 1.0] {
                z = mul(&z, &[-zero, 1.05]);
            }
            let chart = patch(l, w, &z, &turn);
            let field = plane(&turn);
            let back = turn.inverse().unwrap();
            found.extend(wrong(
                &format!("C k={k}{name}"),
                (&chart, &field),
                &tol,
                (&[0.0, 0.25 * xs, 0.5 * xs, 0.75 * xs, xs], w),
                &back,
            ));
        }
    }
    assert!(found.is_empty(), "{}", found.join("\n"));
}
