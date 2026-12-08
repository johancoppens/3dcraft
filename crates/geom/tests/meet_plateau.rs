//! A spline surface that lies within the tolerance of another over a band
//! (a plateau of the field, `f` constant to rounding) and crosses it
//! elsewhere at slopes of order one (docs/design/booleans.md › *A band
//! within the tolerance hid the crossings beside it*; found 2026-12-03 by
//! the review of check/boolean-refused-bug, R4).
//!
//! The march found stationary points all over the plateau, as it should,
//! and took some of them for crossings: their Hessian, central differences
//! of a gradient that is rounding there, passed the relative test for
//! flatness by chance, and its sign said saddle. A crossing's arms lie four
//! times `sqrt(2 |f| / λ)` out, `λ` the weaker eigenvalue, here rounding:
//! zones larger than the chart, which covered every seed, so the two
//! crossings beside the band were never traced and the meeting was the
//! band's touch points alone.
//!
//! The surfaces: a quadratic spline (11 control points, uniform knots) a
//! band above a reference over the middle of its length, with a ridge and
//! a hump beside the band; turned about z against the plane z = 1 (the
//! band a ring), extruded along y against that plane (a strip), and turned
//! as the wall of a tube around the cylinder of radius 5. The spline
//! crosses the reference exactly at two of its knots (`s` = 10.03 and 9.0,
//! where its height is the mean of two control points ±0.01 and ±0.02),
//! so the curves are known: circles and lines. At 1e-3, 1 and 1e3, as
//! given and turned.

// Test code: a failure in a helper is a failed test.
#![allow(clippy::unwrap_used, clippy::panic, clippy::indexing_slicing)]

use craft3d_geom::intersect::{SurfaceMeeting, meet_surfaces};
use craft3d_geom::{Cylinder, NurbsSurface, Plane, Surface};
use craft3d_math::Portable;
use craft3d_math::{Bbox3, Frame, Tolerance, Transform, Vec3};

const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

/// How far the band lies from the reference at scale 1: a tenth, three
/// tenths of the tolerance, and none.
const BANDS: [f64; 3] = [1e-7, 3e-7, 0.0];

/// The spline's control points `(s, h)`: `h` above the reference.
fn profile(band: f64) -> Vec<[f64; 2]> {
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

fn knots(points: usize) -> Vec<f64> {
    let spans = points - 2;
    let mut knots = vec![0.0, 0.0, 0.0];
    for i in 1..spans {
        knots.push(i as f64 / spans as f64);
    }
    knots.extend([1.0, 1.0, 1.0]);
    knots
}

/// The surface turned about z from the profile `(r, z)` of each control
/// point (`at`), times `k`: the rational quadratic circle along u.
fn turned_about_z(k: f64, band: f64, at: impl Fn(f64, f64) -> (f64, f64)) -> Surface {
    let half = std::f64::consts::FRAC_1_SQRT_2;
    let circle: [(f64, f64, f64); 9] = [
        (1.0, 0.0, 1.0),
        (1.0, 1.0, half),
        (0.0, 1.0, 1.0),
        (-1.0, 1.0, half),
        (-1.0, 0.0, 1.0),
        (-1.0, -1.0, half),
        (0.0, -1.0, 1.0),
        (1.0, -1.0, half),
        (1.0, 0.0, 1.0),
    ];
    let p = profile(band);
    let (mut ctrl, mut weights) = (Vec::new(), Vec::new());
    for &(cx, cy, w) in &circle {
        for &[s, h] in &p {
            let (r, z) = at(s, h);
            ctrl.push(Vec3::new(cx * r, cy * r, z) * k);
            weights.push(w);
        }
    }
    let knots_u = vec![
        0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0,
    ];
    Surface::Nurbs(
        NurbsSurface::new(2, 2, knots_u, knots(p.len()), 9, p.len(), ctrl, weights).unwrap(),
    )
}

/// The spline `(x = s, z = 1 + h)` extruded along y from 0 to 6.
fn extruded(k: f64, band: f64) -> Surface {
    let p = profile(band);
    let mut ctrl = Vec::new();
    for &[s, h] in &p {
        for y in [0.0, 6.0] {
            ctrl.push(Vec3::new(s, y, 1.0 + h) * k);
        }
    }
    let n = p.len();
    Surface::Nurbs(
        NurbsSurface::new(
            2,
            1,
            knots(n),
            vec![0.0, 0.0, 1.0, 1.0],
            n,
            2,
            ctrl,
            vec![1.0; 2 * n],
        )
        .unwrap(),
    )
}

fn turn(k: f64) -> Transform {
    Transform::rotation_about(Vec3::new(1.0, -2.0, 0.5) * k, Vec3::new(1.0, 2.0, 3.0), 0.7).unwrap()
}

/// The box around the corners `lo`, `hi` (times `k`), turned by `t`.
fn boxed(k: f64, lo: [f64; 3], hi: [f64; 3], t: Option<&Transform>) -> Bbox3 {
    let mut corners = Vec::new();
    for x in [lo[0], hi[0]] {
        for y in [lo[1], hi[1]] {
            for z in [lo[2], hi[2]] {
                let p = Vec3::new(x, y, z) * k;
                corners.push(t.map_or(p, |t| t.point(p)));
            }
        }
    }
    Bbox3::from_points(corners)
}

/// Meets `a` and `b` in the box, both turned by `t`; every curve's
/// points brought back by `t`'s inverse and handed to `place`, which
/// says which of the expected curves a point lies on (`None`: on none).
/// The meeting must be two curves, one on each.
#[allow(clippy::too_many_arguments)]
fn crossings(
    what: &str,
    a: &Surface,
    b: &Surface,
    within: &Bbox3,
    t: Option<&Transform>,
    tol: &Tolerance,
    closed: bool,
    place: impl Fn(Vec3) -> Option<usize>,
) -> Option<String> {
    let (a, b) = match t {
        Some(t) => (a.transformed(t).unwrap(), b.transformed(t).unwrap()),
        None => (a.clone(), b.clone()),
    };
    let back = t.map(|t| t.inverse().unwrap());
    let met = match meet_surfaces(&a, &b, within, tol) {
        Ok(met) => met,
        Err(e) => return Some(format!("{what}: refused: {e}")),
    };
    let SurfaceMeeting::Meets(m) = met else {
        return Some(format!("{what}: no curves: {met:?}"));
    };
    let summary = format!("{} curves, {} points", m.curves.len(), m.points.len());
    println!("PLATEAU {what}: {summary}");
    if m.curves.len() != 2 {
        return Some(format!("{what}: {summary}, two curves expected"));
    }
    let mut seen = [false; 2];
    for c in &m.curves {
        if c.closed != closed {
            return Some(format!(
                "{what}: a curve closed {}, expected {closed}",
                c.closed
            ));
        }
        let mut on = None;
        for i in 0..=32 {
            let x = c.range.0 + (c.range.1 - c.range.0) * f64::from(i) / 32.0;
            let p = c.curve.eval(x);
            let p = back.as_ref().map_or(p, |t| t.point(p));
            match (place(p), on) {
                (None, _) => return Some(format!("{what}: a point {p:?} on neither crossing")),
                (Some(n), None) => on = Some(n),
                (Some(n), Some(m)) if n != m => {
                    return Some(format!("{what}: a curve along both crossings"));
                }
                _ => {}
            }
        }
        if let Some(n) = on {
            seen[n] = true;
        }
    }
    (!(seen[0] && seen[1])).then(|| format!("{what}: one crossing twice, the other missed"))
}

/// The two crossings, with the place along the profile each is at: `s`
/// = 10.03 and 9.0 (the knots where the height is zero).
const AT: [f64; 2] = [10.03, 9.0];

#[test]
fn a_band_within_the_tolerance_hides_no_crossing_beside_it() {
    let mut wrong = Vec::new();
    for band in BANDS {
        for k in SCALES {
            let tol = Tolerance::new(1e-6 * k, 1e-9).unwrap();
            // A hair more than where the curve is placed across, at the
            // slopes of the crossings (a third and one).
            let near = |x: f64, at: f64| (x - at * k).abs() <= 1e-4 * k;
            let plane =
                Surface::Plane(Plane::new(Frame::WORLD.at(Vec3::new(0.0, 0.0, k)).unwrap()));
            let cylinder = Surface::Cylinder(Cylinder::new(Frame::WORLD, 5.0 * k).unwrap());
            for (how, t) in [("given", None), ("turned", Some(turn(k)))] {
                let t = t.as_ref();
                let ring = turned_about_z(k, band, |s, h| (s, 1.0 + h));
                let label = format!("ring band={band} k={k} {how}");
                wrong.extend(crossings(
                    &label,
                    &ring,
                    &plane,
                    &boxed(k, [-11.0, -11.0, 0.9], [11.0, 11.0, 1.1], t),
                    t,
                    &tol,
                    true,
                    |p| {
                        let r = p.x.phypot(p.y);
                        ((p.z - k).abs() <= tol.linear)
                            .then(|| AT.iter().position(|&at| near(r, at)))
                            .flatten()
                    },
                ));
                let strip = extruded(k, band);
                let label = format!("strip band={band} k={k} {how}");
                wrong.extend(crossings(
                    &label,
                    &strip,
                    &plane,
                    &boxed(k, [8.0, -1.0, 0.9], [11.0, 7.0, 1.1], t),
                    t,
                    &tol,
                    false,
                    |p| {
                        ((p.z - k).abs() <= tol.linear)
                            .then(|| AT.iter().position(|&at| near(p.x, at)))
                            .flatten()
                    },
                ));
                // The wall of a tube around the cylinder: r = 5 − h at
                // z = 10.5 − s, the crossings at z = 0.47 and 1.5.
                let wall = turned_about_z(k, band, |s, h| (5.0 - h, 10.5 - s));
                let label = format!("wall band={band} k={k} {how}");
                wrong.extend(crossings(
                    &label,
                    &wall,
                    &cylinder,
                    &boxed(k, [-6.0, -6.0, -0.5], [6.0, 6.0, 2.5], t),
                    t,
                    &tol,
                    true,
                    |p| {
                        let r = p.x.phypot(p.y);
                        ((r - 5.0 * k).abs() <= tol.linear)
                            .then(|| AT.iter().position(|&at| near(10.5 * k - p.z, at)))
                            .flatten()
                    },
                ));
            }
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}
