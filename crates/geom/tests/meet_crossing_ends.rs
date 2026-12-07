//! A march that has two crossing points ahead within its reach ends on the
//! first it comes to (docs/design/geometry.md › *A run that ends on a
//! crossing point beyond the next*).
//!
//! Two equal rings, the second the first moved square to their parallel
//! axes by a little less than twice their major radius: the rings' top
//! circles cross at two points `2b` apart (`b = √(R² − c²)`), and so do
//! their bottom circles; at each of the four the surfaces are tangent and
//! four curves meet (the midway plane's and the elliptic cylinder's). The
//! stretch of the plane's curve between two of them is shorter than a
//! step, so a run along the plane's curve towards them had both within its
//! reach and ended on the further one, over the nearer: a curve through a
//! crossing point that is not its end, which a boolean refused as an
//! imprint lost. Every crossing point is the end of four curves and lies
//! inside none; every crossing a scan finds lies on a curve. At 1e-3, 1
//! and 1e3, in a tilted frame and a turned one.

// Test code: a failure in a helper is a failed test.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_math::Portable;
mod common;

use common::*;
use craft3d_geom::intersect::{SurfaceMeeting, meet_surfaces};
use craft3d_math::{Frame, Vec3};
use std::f64::consts::TAU;

/// The crossings of the second ring on the first: along circles of the
/// first ring around its axis and around its tube, each change of sign of
/// the distance to the second bisected.
fn crossings(a: &craft3d_geom::Torus, b: &craft3d_geom::Torus) -> Vec<Vec3> {
    let sa = craft3d_geom::Surface::Torus(*a);
    let gap = |p: Vec3| {
        let (x, y, z) = b.frame().local(p);
        (x.phypot(y) - b.radii().0).phypot(z) - b.radii().1
    };
    let mut out = Vec::new();
    let n = 720;
    for along_u in [false, true] {
        for i in 0..n {
            let fixed = TAU * (i as f64 + 0.37) / n as f64;
            let at = |s: f64| {
                if along_u {
                    sa.eval(s, fixed)
                } else {
                    sa.eval(fixed, s)
                }
            };
            let steps = 2 * n;
            let mut prev = gap(at(0.0));
            for k in 1..=steps {
                let s = TAU * k as f64 / steps as f64;
                let here = gap(at(s));
                if (prev < 0.0) != (here < 0.0) {
                    let (mut lo, mut hi) = (TAU * (k - 1) as f64 / steps as f64, s);
                    for _ in 0..64 {
                        let mid = 0.5 * (lo + hi);
                        if (gap(at(mid)) < 0.0) == (prev < 0.0) {
                            lo = mid;
                        } else {
                            hi = mid;
                        }
                    }
                    out.push(at(0.5 * (lo + hi)));
                }
                prev = here;
            }
        }
    }
    out
}

#[test]
fn rings_just_inside_twice_their_radius_end_every_curve_on_its_crossing_points() {
    // (R, r, (R − c) / r)
    let positions = [
        (15.0, 5.0, 1e-3),
        (15.0, 5.0, 4e-3),
        (20.0, 1.0, 1e-3),
        (10.0, 5.0, 2e-3),
        (1.3, 1.0, 1e-3),
        (6.0, 2.0, 1e-3),
        (100.0, 1.0, 1e-2),
    ];
    for s in [1e-3, 1.0, 1e3] {
        let t = tol(s);
        let frames = [
            ("tilted", tilted(s)),
            (
                "turned",
                Frame::new(
                    Vec3::new(-2.0, 0.7, 3.0) * s,
                    Vec3::new(-0.6, 0.2, 0.7),
                    Vec3::new(0.3, 1.0, 0.1),
                )
                .unwrap(),
            ),
        ];
        for (name, f) in frames {
            for (i, &(major, minor, short)) in positions.iter().enumerate() {
                let c = major - short * minor;
                let turn = 0.9 * i as f64 - 0.4;
                let toward = f.vector(turn.pcos(), turn.psin(), 0.0);
                let across = f.z().cross(toward);
                let flip = i % 2 == 1;
                let axis = if flip { f.z() * -1.0 } else { f.z() };
                let second = Frame::new(f.origin() + toward * (2.0 * c * s), axis, across).unwrap();
                let ta = craft3d_geom::Torus::new(f, major * s, minor * s).unwrap();
                let tb = craft3d_geom::Torus::new(second, major * s, minor * s).unwrap();
                let (a, b) = (
                    craft3d_geom::Surface::Torus(ta),
                    craft3d_geom::Surface::Torus(tb),
                );
                let what = format!("R {major} r {minor} c {c} at {s} {name}");
                let reach = (major + minor + 2.0 * c) * s;
                let within = cube(f.origin() + toward * (c * s), 1.2 * reach);
                let m = match meet_surfaces(&a, &b, &within, &t) {
                    Ok(SurfaceMeeting::Meets(m)) => m,
                    other => panic!("{what}: {other:?}"),
                };
                check_meeting(&m, &a, &b, &within, &t);
                // The four points where the top and bottom circles cross.
                let half = ((major - c) * (major + c)).sqrt() * s;
                let middle = f.origin() + toward * (c * s);
                let points: Vec<Vec3> = [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)]
                    .iter()
                    .map(|(sw, sn)| middle + across * (sw * half) + f.z() * (sn * minor * s))
                    .collect();
                let near = 64.0 * t.linear;
                for (k, q) in points.iter().enumerate() {
                    let ends = m
                        .curves
                        .iter()
                        .map(|cv| {
                            usize::from(start(cv).distance(*q) <= near)
                                + usize::from(end(cv).distance(*q) <= near)
                        })
                        .sum::<usize>();
                    assert_eq!(ends, 4, "{what}: crossing point {k} ends {ends} curves");
                    // None passes through it: away from their ends, the
                    // curves keep clear of it.
                    for (j, cv) in m.curves.iter().enumerate() {
                        let pts = samples(cv, 2000);
                        let (first, last) = (pts[0], pts[2000]);
                        for p in &pts {
                            if p.distance(first) > 0.05 * minor * s
                                && p.distance(last) > 0.05 * minor * s
                            {
                                assert!(
                                    p.distance(*q) > near,
                                    "{what}: curve {j} passes through crossing point {k}"
                                );
                            }
                        }
                    }
                }
                // Every crossing lies on a curve.
                let lines = Lines::of(&m, 4000);
                let scan = crossings(&ta, &tb);
                assert!(scan.len() > 100, "{what}: the scan found {}", scan.len());
                for p in scan {
                    let sine = match (normal_at(&a, p), normal_at(&b, p)) {
                        (Some(na), Some(nb)) => na.cross(nb).length(),
                        _ => 0.0,
                    };
                    // (A chord of 4000 per curve is within 2e-6 of the
                    // curve's radius of the curve; the slack of a curve
                    // within the tolerance of both at the angle there.)
                    let allowed = 2.0 * t.linear
                        + 2.0 * t.linear / sine.max(1e-12)
                        + 4e-6 * (major + minor) * s;
                    let d = lines.distance(p);
                    assert!(
                        d <= allowed,
                        "{what}: a crossing at {p:?} is {:.3e} tolerances from every curve",
                        d / t.linear
                    );
                }
            }
        }
    }
}
