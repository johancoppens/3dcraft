//! Surface pairs with a closed-form intersection, against independent
//! formulas, at three scales.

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
use craft3d_geom::intersect::{Meeting, SurfaceMeeting, meet_surfaces, meet_surfaces_numeric};
use craft3d_geom::{Curve3, Surface};
use craft3d_math::{Bbox3, Frame, Tolerance, Vec3};
use std::f64::consts::{FRAC_PI_2, TAU};

struct Setup {
    s: f64,
    f: Frame,
    within: Bbox3,
    t: Tolerance,
}

fn setups() -> Vec<Setup> {
    SCALES
        .iter()
        .map(|&s| {
            let f = tilted(s);
            Setup {
                s,
                f,
                within: cube(f.origin(), 40.0 * s),
                t: tol(s),
            }
        })
        .collect()
}

impl Setup {
    fn meet(&self, a: &Surface, b: &Surface) -> SurfaceMeeting {
        let found = meet_surfaces(a, b, &self.within, &self.t).unwrap();
        // The order of the surfaces does not matter, and neither does asking twice.
        assert_eq!(found, meet_surfaces(b, a, &self.within, &self.t).unwrap());
        assert_eq!(found, meet_surfaces(a, b, &self.within, &self.t).unwrap());
        if let SurfaceMeeting::Meets(m) = &found {
            check_meeting(m, a, b, &self.within, &self.t);
        }
        found
    }

    fn curves(&self, a: &Surface, b: &Surface, count: usize) -> Meeting {
        let m = meeting(self.meet(a, b));
        assert_eq!(m.curves.len(), count, "{m:?}");
        assert!(m.points.is_empty());
        assert!(m.curves.iter().all(|c| c.exact));
        m
    }

    fn touch(&self, a: &Surface, b: &Surface, at: Vec3) {
        let m = meeting(self.meet(a, b));
        assert!(m.curves.is_empty(), "{m:?}");
        assert_eq!(m.points.len(), 1);
        assert!(m.points[0].distance(at) <= 2.0 * self.t.linear);
    }

    /// The only curve is a full circle with this centre and radius.
    fn circle(&self, m: &Meeting, index: usize, center: Vec3, radius: f64) {
        let c = &m.curves[index];
        let Curve3::Circle(circle) = &c.curve else {
            panic!("expected a circle, got {c:?}");
        };
        assert!(c.closed && c.range == (0.0, TAU));
        assert!(
            circle.frame().origin().distance(center) <= 1e-9 * self.s,
            "centre {:?} instead of {center:?}",
            circle.frame().origin()
        );
        assert!(
            (circle.radius() - radius).abs() <= 1e-9 * self.s,
            "radius {} instead of {radius}",
            circle.radius()
        );
    }
}

#[test]
fn a_plane_cuts_a_sphere_in_a_circle_or_touches_it() {
    for x in setups() {
        let (s, f) = (x.s, x.f);
        let ball = sphere(f, 3.0 * s);
        let n = f.vector(0.2, 0.5, 1.0).normalized().unwrap();
        let at = |d: f64| plane(Frame::new(f.origin() + n * (d * s), n, f.x()).unwrap());
        let m = x.curves(&at(1.2), &ball, 1);
        x.circle(
            &m,
            0,
            f.origin() + n * (1.2 * s),
            (9.0_f64 - 1.44).sqrt() * s,
        );
        assert!(!m.curves[0].tangent);
        x.touch(&at(3.0), &ball, f.origin() + n * (3.0 * s));
        x.touch(&at(-3.0), &ball, f.origin() - n * (3.0 * s));
        assert_eq!(x.meet(&at(3.1), &ball), SurfaceMeeting::None);
    }
}

#[test]
fn a_plane_cuts_a_cone_in_every_conic() {
    for x in setups() {
        let (s, f) = (x.s, x.f);
        let alpha: f64 = 0.4;
        let k = alpha.ptan();
        let c = cone(f, 1.5 * s, alpha);
        let apex = f.point(0.0, 0.0, -1.5 * s / k);

        // Across the axis: a circle whose angle is the cone's u.
        let m = x.curves(&plane(f.at(f.point(s, s, 2.0 * s)).unwrap()), &c, 1);
        x.circle(&m, 0, f.point(0.0, 0.0, 2.0 * s), (1.5 + 2.0 * k) * s);
        let (u, _) = c.project(m.curves[0].curve.eval(1.25)).unwrap();
        assert!((u - 1.25).abs() < 1e-12);
        // Behind the apex: nothing.
        let behind = plane(f.at(f.point(0.0, 0.0, -5.0 * s)).unwrap());
        assert_eq!(x.meet(&behind, &c), SurfaceMeeting::None);

        // Steeper than the rulings: an ellipse of eccentricity
        // cos(plane to axis) / cos(half-angle).
        let lean: f64 = 0.5; // between the plane's normal and the axis
        let through = f.point(0.0, 0.0, 2.0 * s);
        let oblique =
            plane(Frame::new(through, f.vector(lean.psin(), 0.0, lean.pcos()), f.y()).unwrap());
        let m = x.curves(&oblique, &c, 1);
        let Curve3::Ellipse(e) = &m.curves[0].curve else {
            panic!("expected an ellipse: {m:?}");
        };
        assert!(m.curves[0].closed);
        let (major, minor) = e.semi_axes();
        let eccentricity = (1.0 - (minor / major).ppowi(2)).sqrt();
        assert!((eccentricity - lean.psin() / alpha.pcos()).abs() < 1e-12);

        // Parallel to a ruling: a parabola, a polynomial quadratic that
        // runs to the box.
        let lean = FRAC_PI_2 - alpha;
        let parallel =
            plane(Frame::new(through, f.vector(lean.psin(), 0.0, lean.pcos()), f.y()).unwrap());
        let m = x.curves(&parallel, &c, 1);
        let Curve3::Nurbs(parabola) = &m.curves[0].curve else {
            panic!("expected a NURBS parabola: {m:?}");
        };
        assert!(parabola.degree() == 2 && parabola.weights().iter().all(|w| *w == 1.0));
        let inner = cube(f.origin(), 40.0 * s - 1e-3 * s);
        assert!(!inner.contains(start(&m.curves[0]), 0.0));
        assert!(!inner.contains(end(&m.curves[0]), 0.0));
        assert!(!m.curves[0].closed && !m.curves[0].tangent);
        // The same plane on the far side of the apex misses this nappe.
        let far = plane(
            Frame::new(
                f.point(0.0, 0.0, -9.0 * s),
                f.vector(lean.psin(), 0.0, lean.pcos()),
                f.y(),
            )
            .unwrap(),
        );
        assert_eq!(x.meet(&far, &c), SurfaceMeeting::None);

        // Along the axis, beside it: one branch of a hyperbola, a rational
        // quadratic that runs to the box. In the cone's frame the plane is
        // x = 1 and the curve y² = (1.5 + k z)² - 1.
        let beside = plane(Frame::new(f.point(s, 0.0, 0.0), f.x(), f.z()).unwrap());
        let m = x.curves(&beside, &c, 1);
        let Curve3::Nurbs(hyperbola) = &m.curves[0].curve else {
            panic!("expected a NURBS hyperbola: {m:?}");
        };
        assert!(hyperbola.degree() == 2 && hyperbola.weights().iter().any(|w| *w > 1.0));
        assert!(!inner.contains(start(&m.curves[0]), 0.0));
        assert!(!inner.contains(end(&m.curves[0]), 0.0));
        for p in samples(&m.curves[0], 50) {
            let (px, py, pz) = f.local(p);
            assert!((px - s).abs() <= 1e-9 * s);
            assert!((py * py - ((1.5 * s + k * pz).ppowi(2) - s * s)).abs() <= 1e-9 * s * s * 40.0);
            assert!(pz > -1.5 * s / k);
        }

        // Through the apex: the apex alone, two rulings, or one (tangent).
        let across = plane(Frame::new(apex, f.vector(0.3, 0.0, 1.0), f.y()).unwrap());
        x.touch(&across, &c, apex);
        let along = plane(Frame::new(apex, f.vector(1.0, 0.3, 0.0), f.z()).unwrap());
        let m = x.curves(&along, &c, 2);
        for ray in &m.curves {
            assert!(matches!(ray.curve, Curve3::Line(_)) && !ray.tangent);
            assert!(
                start(ray).distance(apex) <= 1e-9 * s,
                "rays start on the apex"
            );
            assert!(!inner.contains(end(ray), 0.0));
        }
        assert!(end(&m.curves[0]).distance(end(&m.curves[1])) > s);
        let grazing =
            plane(Frame::new(apex, f.vector(alpha.pcos(), 0.0, -alpha.psin()), f.y()).unwrap());
        let m = x.curves(&grazing, &c, 1);
        assert!(matches!(m.curves[0].curve, Curve3::Line(_)) && m.curves[0].tangent);
        assert!(start(&m.curves[0]).distance(apex) <= 1e-9 * s);

        // A cone that narrows along its axis.
        let down = cone(f, 1.5 * s, -0.7);
        let m = x.curves(&plane(f.at(f.point(0.0, 0.0, -s)).unwrap()), &down, 1);
        x.circle(&m, 0, f.point(0.0, 0.0, -s), (1.5 + 0.7_f64.ptan()) * s);
        let above = plane(f.at(f.point(0.0, 0.0, 3.0 * s)).unwrap());
        assert_eq!(x.meet(&above, &down), SurfaceMeeting::None);
    }
}

#[test]
fn spheres_meet_in_a_circle_or_touch_or_coincide() {
    for x in setups() {
        let (s, f) = (x.s, x.f);
        let (r1, r2) = (3.0 * s, 2.0 * s);
        let toward = f.vector(0.5, -0.2, 0.7).normalized().unwrap();
        let a = sphere(f, r1);
        let other = |d: f64, r: f64| sphere(f.at(f.origin() + toward * (d * s)).unwrap(), r);
        let m = x.curves(&a, &other(4.0, r2), 1);
        // Heron: the circle's radius is the height of the triangle of the
        // two radii over the line of centres.
        let d = 4.0 * s;
        let half = 0.5 * (r1 + r2 + d);
        let area = (half * (half - r1) * (half - r2) * (half - d)).sqrt();
        let along = (d * d + r1 * r1 - r2 * r2) / (2.0 * d);
        x.circle(&m, 0, f.origin() + toward * along, 2.0 * area / d);
        x.touch(&a, &other(5.0, r2), f.origin() + toward * r1);
        x.touch(&a, &other(1.0, r2), f.origin() + toward * r1);
        assert_eq!(x.meet(&a, &other(5.5, r2)), SurfaceMeeting::None);
        assert_eq!(x.meet(&a, &other(0.5, r2)), SurfaceMeeting::None);
        assert_eq!(x.meet(&a, &other(0.0, r2)), SurfaceMeeting::None);
        let turned = sphere(Frame::new(f.origin(), f.x(), f.y()).unwrap(), r1);
        assert_eq!(
            x.meet(&a, &turned),
            SurfaceMeeting::Coincident { same_normal: true }
        );
    }
}

#[test]
fn surfaces_about_one_axis_meet_in_circles() {
    for x in setups() {
        let (s, f) = (x.s, x.f);
        let up = |z: f64| f.point(0.0, 0.0, z * s);
        let ball = sphere(f.at(up(1.0)).unwrap(), 3.0 * s);

        // Cylinder and sphere.
        let m = x.curves(&cylinder(f, 2.0 * s), &ball, 2);
        let w = 5.0_f64.sqrt();
        x.circle(&m, 0, up(1.0 - w), 2.0 * s);
        x.circle(&m, 1, up(1.0 + w), 2.0 * s);
        let (u, _) = cylinder(f, 2.0 * s)
            .project(m.curves[0].curve.eval(2.5))
            .unwrap();
        assert!((u - 2.5).abs() < 1e-12, "the angle is the cylinder's u");
        let m = x.curves(&ball, &cylinder(f, 3.0 * s), 1);
        x.circle(&m, 0, up(1.0), 3.0 * s);
        assert!(m.curves[0].tangent, "the sphere fits the cylinder");
        assert_eq!(x.meet(&ball, &cylinder(f, 3.5 * s)), SurfaceMeeting::None);

        // Cylinder and cone, the cylinder's axis either way round.
        let alpha: f64 = 0.4;
        let k = alpha.ptan();
        let c = cone(f, 1.5 * s, alpha);
        for axis in [f, f.reversed_at(up(7.0)).unwrap()] {
            let m = x.curves(&cylinder(axis, 2.5 * s), &c, 1);
            x.circle(&m, 0, up(1.0 / k), 2.5 * s);
        }

        // Cone and a sphere about its apex.
        let apex = up(-1.5 / k);
        let m = x.curves(&c, &sphere(f.at(apex).unwrap(), 4.0 * s), 1);
        x.circle(
            &m,
            0,
            apex + f.z() * (4.0 * s * alpha.pcos()),
            4.0 * s * alpha.psin(),
        );

        // Two cones facing each other: ρ = 1.5 + k z and ρ = 1 + k2 (6 - z).
        let k2 = 0.3_f64.ptan();
        let facing = cone(f.reversed_at(up(6.0)).unwrap(), s, 0.3);
        let z = (6.0 * k2 - 0.5) / (k + k2);
        let m = x.curves(&c, &facing, 1);
        x.circle(&m, 0, up(z), (1.5 + k * z) * s);
        // Apex to apex: a point.
        let mirrored = cone(f.reversed_at(up(-3.0 / k)).unwrap(), 1.5 * s, alpha);
        x.touch(&c, &mirrored, apex);

        // Torus with cylinders, a sphere and another torus.
        let ring = torus(f, 4.0 * s, s);
        let m = x.curves(&cylinder(f, 4.0 * s), &ring, 2);
        x.circle(&m, 0, up(-1.0), 4.0 * s);
        x.circle(&m, 1, up(1.0), 4.0 * s);
        for r in [3.0, 5.0] {
            let m = x.curves(&cylinder(f, r * s), &ring, 1);
            x.circle(&m, 0, up(0.0), r * s);
            assert!(m.curves[0].tangent);
        }
        assert_eq!(x.meet(&cylinder(f, 2.9 * s), &ring), SurfaceMeeting::None);
        let m = x.curves(&sphere(f, 4.5 * s), &ring, 2);
        let along = (16.0 + 20.25 - 1.0) / 8.0;
        let half = (20.25_f64 - along * along).sqrt();
        for (curve, side) in [(0, -1.0), (1, 1.0)] {
            let c = &m.curves[curve];
            let Curve3::Circle(circle) = &c.curve else {
                panic!()
            };
            assert!((circle.radius() - along * s).abs() <= 1e-9 * s);
            let height = f.local(circle.frame().origin()).2;
            assert!((height.abs() - half * s).abs() <= 1e-9 * s);
            let _ = side;
        }
        let lifted = torus(f.at(up(1.0)).unwrap(), 4.0 * s, s);
        let m = x.curves(&ring, &lifted, 2);
        let w = 0.75_f64.sqrt();
        let mut radii: Vec<f64> = m
            .curves
            .iter()
            .map(|c| match &c.curve {
                Curve3::Circle(circle) => {
                    assert!(circle.frame().origin().distance(up(0.5)) <= 1e-9 * s);
                    circle.radius() / s
                }
                _ => panic!(),
            })
            .collect();
        radii.sort_by(f64::total_cmp);
        assert!((radii[0] - (4.0 - w)).abs() < 1e-9 && (radii[1] - (4.0 + w)).abs() < 1e-9);

        // The same surface placed differently is coincident.
        let same = SurfaceMeeting::Coincident { same_normal: true };
        assert_eq!(
            x.meet(
                &c,
                &cone(f.at(up(2.0)).unwrap(), (1.5 + 2.0 * k) * s, alpha)
            ),
            same
        );
        assert_eq!(
            x.meet(
                &c,
                &cone(f.reversed_at(up(2.0)).unwrap(), (1.5 + 2.0 * k) * s, -alpha)
            ),
            same
        );
        assert_eq!(
            x.meet(
                &ring,
                &torus(f.reversed_at(f.origin()).unwrap(), 4.0 * s, s)
            ),
            same
        );
        assert_eq!(
            x.meet(&ring, &torus(f, 4.0 * s, 0.9 * s)),
            SurfaceMeeting::None
        );
        assert_eq!(x.meet(&c, &cone(f, 1.6 * s, alpha)), SurfaceMeeting::None);
    }
}

#[test]
fn a_plane_cuts_a_torus_across_or_through_its_axis() {
    for x in setups() {
        let (s, f) = (x.s, x.f);
        let ring = torus(f, 4.0 * s, s);
        let level = |z: f64| plane(f.at(f.point(s, -s, z * s)).unwrap());
        let m = x.curves(&level(0.5), &ring, 2);
        let w = 0.75_f64.sqrt();
        x.circle(&m, 0, f.point(0.0, 0.0, 0.5 * s), (4.0 - w) * s);
        x.circle(&m, 1, f.point(0.0, 0.0, 0.5 * s), (4.0 + w) * s);
        let m = x.curves(&level(-1.0), &ring, 1);
        x.circle(&m, 0, f.point(0.0, 0.0, -s), 4.0 * s);
        assert!(m.curves[0].tangent, "the torus lies on the plane");
        assert_eq!(x.meet(&level(1.2), &ring), SurfaceMeeting::None);

        let through = plane(Frame::new(f.point(0.0, 0.0, 3.0 * s), f.x(), f.z()).unwrap());
        let m = x.curves(&through, &ring, 2);
        let mut sides = Vec::new();
        for (k, curve) in m.curves.iter().enumerate() {
            let Curve3::Circle(circle) = &curve.curve else {
                panic!()
            };
            let (cx, cy, cz) = f.local(circle.frame().origin());
            assert!(cx.abs() <= 1e-9 * s && cz.abs() <= 1e-9 * s);
            assert!((cy.abs() - 4.0 * s).abs() <= 1e-9 * s);
            sides.push(cy > 0.0);
            x.circle(&m, k, circle.frame().origin(), s);
            let (_, v) = ring.project(curve.curve.eval(0.7)).unwrap();
            assert!((v - 0.7).abs() < 1e-12, "the angle is the torus' v");
        }
        assert_ne!(sides[0], sides[1]);
    }
}

#[test]
fn equal_cylinders_whose_axes_cross_meet_in_four_half_ellipses() {
    for x in setups() {
        let (s, f) = (x.s, x.f);
        let r = 2.0 * s;
        let a = cylinder(f, r);
        let cross = f.point(0.0, 0.0, s);
        let g = Frame::new(cross, f.vector(1.0, 0.0, 0.5), f.z()).unwrap();
        let b = cylinder(g, r);
        let m = x.curves(&a, &b, 4);
        // The two points where the cylinders are tangent.
        let common = f.z().cross(g.z()).normalized().unwrap();
        let poles = [cross + common * r, cross - common * r];
        let angle = f.z().dot(g.z()).pacos();
        let mut majors = Vec::new();
        for curve in &m.curves {
            let Curve3::Ellipse(e) = &curve.curve else {
                panic!("expected ellipses: {curve:?}");
            };
            assert!(!curve.closed && !curve.tangent);
            let (p0, p1) = (start(curve), end(curve));
            assert!(p0.distance(p1) > r, "half an ellipse runs pole to pole");
            for p in [p0, p1] {
                assert!(poles.iter().any(|q| q.distance(p) <= 1e-9 * s));
            }
            assert!((curve.range.1 - curve.range.0 - TAU / 2.0).abs() < 1e-9);
            assert!((e.semi_axes().1 - r).abs() <= 1e-9 * s);
            majors.push(e.semi_axes().0 / r);
        }
        majors.sort_by(f64::total_cmp);
        assert!((majors[0] - 1.0 / (0.5 * angle).pcos()).abs() < 1e-9);
        assert!((majors[3] - 1.0 / (0.5 * angle).psin()).abs() < 1e-9);
        // The four halves are different curves.
        for i in 0..4 {
            for j in 0..i {
                let (mi, mj) = (samples(&m.curves[i], 2)[1], samples(&m.curves[j], 2)[1]);
                assert!(mi.distance(mj) > 0.1 * s);
            }
        }
    }
}

#[test]
fn equal_cones_with_parallel_axes_meet_in_a_plane() {
    for x in setups() {
        let (s, f) = (x.s, x.f);
        let a = cone(f, 1.5 * s, 0.4);
        // Shifted along the axis, the second cone is inside the first:
        // nothing (the plane they would meet in cuts the other nappe).
        let lifted = cone(f.at(f.point(0.2 * s, 0.0, 3.0 * s)).unwrap(), 1.5 * s, 0.4);
        assert_eq!(x.meet(&a, &lifted), SurfaceMeeting::None);
        for i in 0..40 {
            let p = lifted.eval(f64::from(i), f64::from(i % 7) * s);
            let (px, py, pz) = f.local(p);
            assert!(
                px.phypot(py) < 1.5 * s + pz * 0.4_f64.ptan(),
                "inside the first"
            );
        }
        // Shifted across: one branch of a hyperbola.
        let beside = cone(f.at(f.point(2.0 * s, 0.5 * s, s)).unwrap(), 1.5 * s, 0.4);
        let m = x.curves(&a, &beside, 1);
        assert!(matches!(m.curves[0].curve, Curve3::Nurbs(_)) && !m.curves[0].closed);
        // Turned upside down above it: an ellipse.
        let facing = cone(
            f.reversed_at(f.point(0.3 * s, 0.0, 9.0 * s)).unwrap(),
            1.5 * s,
            0.4,
        );
        let m = x.curves(&a, &facing, 1);
        assert!(matches!(m.curves[0].curve, Curve3::Ellipse(_)) && m.curves[0].closed);
        // Upside down far beside it: the radii add up to less than the
        // distance between the axes at every height.
        let upside = cone(
            f.reversed_at(f.point(12.0 * s, 0.5 * s, 2.0 * s)).unwrap(),
            1.5 * s,
            0.4,
        );
        assert_eq!(x.meet(&a, &upside), SurfaceMeeting::None);
    }
}

#[test]
fn curves_are_clipped_to_the_box() {
    for x in setups() {
        let (s, f) = (x.s, x.f);
        let t = x.t;
        // A line through a box: it ends on the box.
        let a = plane(f);
        let b = plane(Frame::new(f.origin(), f.x(), f.z()).unwrap());
        let small = cube(f.origin(), 2.0 * s);
        let m = meeting(meet_surfaces(&a, &b, &small, &t).unwrap());
        assert_eq!(m.curves.len(), 1);
        check_meeting(&m, &a, &b, &small, &t);
        let shrunk = cube(f.origin(), 2.0 * s - 1e-3 * s);
        assert!(!shrunk.contains(start(&m.curves[0]), 0.0));
        assert!(!shrunk.contains(end(&m.curves[0]), 0.0));
        assert!(start(&m.curves[0]).distance(end(&m.curves[0])) >= 4.0 * s);
        // A box the line misses.
        let away = cube(f.origin() + f.z() * (9.0 * s), s);
        assert_eq!(
            meet_surfaces(&a, &b, &away, &t).unwrap(),
            SurfaceMeeting::None
        );

        // A circle of radius 3 against boxes: every part of the circle in
        // the box is returned, and nothing else.
        let ball = sphere(f, 3.0 * s);
        for (center, half) in [
            (f.point(3.0 * s, 0.0, 0.0), 1.5 * s),
            (f.origin(), 2.5 * s),
            (f.origin(), 2.2 * s),
            (f.point(0.5 * s, 0.4 * s, 0.0), 2.6 * s),
        ] {
            let within = cube(center, half);
            let found = meet_surfaces(&a, &ball, &within, &t).unwrap();
            assert_eq!(found, meet_surfaces(&ball, &a, &within, &t).unwrap());
            let m = match found {
                SurfaceMeeting::Meets(m) => m,
                _ => Meeting {
                    curves: Vec::new(),
                    points: Vec::new(),
                },
            };
            check_meeting(&m, &a, &ball, &within, &t);
            assert!(m.curves.iter().all(|c| !c.closed));
            let mut inside = 0;
            let lines = Lines::of(&m, 400);
            for k in 0..3600 {
                let angle = TAU * f64::from(k) / 3600.0;
                let p = f.point(3.0 * s * angle.pcos(), 3.0 * s * angle.psin(), 0.0);
                if cube(center, half - 0.01 * s).contains(p, 0.0) {
                    inside += 1;
                    assert!(lines.distance(p) <= 1e-3 * s, "missing at {angle}");
                }
            }
            let length: f64 = m
                .curves
                .iter()
                .map(|c| (c.range.1 - c.range.0) * 3.0 * s)
                .sum();
            let expected = f64::from(inside) * TAU * 3.0 * s / 3600.0;
            assert!(
                (length - expected).abs() <= 0.2 * s,
                "{length} vs {expected}"
            );
        }
        // Wholly inside: closed.
        let m = meeting(meet_surfaces(&a, &ball, &cube(f.origin(), 4.0 * s), &t).unwrap());
        assert!(m.curves.len() == 1 && m.curves[0].closed);
    }
}

#[test]
fn hostile_input_is_an_error() {
    let f = tilted(1.0);
    let (a, b) = (plane(f), sphere(f, 1.0));
    let within = cube(f.origin(), 5.0);
    let t = tol(1.0);
    assert!(meet_surfaces(&a, &b, &Bbox3::EMPTY, &t).is_err());
    let infinite = Bbox3::from_points([Vec3::ZERO, Vec3::new(f64::INFINITY, 1.0, 1.0)]);
    assert!(meet_surfaces(&a, &b, &infinite, &t).is_err());
    for bad in [f64::NAN, 0.0, -1.0, f64::INFINITY] {
        let linear = Tolerance {
            linear: bad,
            angular: 1e-9,
        };
        let angular = Tolerance {
            linear: 1e-6,
            angular: bad,
        };
        assert!(meet_surfaces(&a, &b, &within, &linear).is_err());
        assert!(meet_surfaces(&a, &b, &within, &angular).is_err());
    }
}

/// A cylinder that goes on in a torus (the tube's radius, its axis tangent
/// to the tube's middle circle): tangent along the circle they share, and
/// crossing in a closed curve through the top and bottom of that circle.
/// In the frame at the place of contact (x along the cylinder, y to the
/// torus' centre, z along its axis) the second curve is `x² = 4 R y`,
/// `y² + z² = r²`, which the test holds the points to; that nothing is
/// missing is checked against a scan of the cylinder for changes of sign
/// of the torus' own equation.
#[test]
fn a_cylinder_that_goes_on_in_a_torus() {
    for setup in setups() {
        let (s, f) = (setup.s, &setup.f);
        for (major, minor, turn) in [(4.0, 1.0, 0.7_f64), (0.7, 0.3, 2.9), (25.0, 0.5, -1.3)] {
            let (major, minor) = (major * s, minor * s);
            let ring = torus(*f, major, minor);
            let at = f.point(major * turn.pcos(), major * turn.psin(), 0.0);
            let along = f.vector(-turn.psin(), turn.pcos(), 0.0);
            let inward = f.vector(-turn.pcos(), -turn.psin(), 0.0);
            let lying = Frame::new(at - along * (3.0 * s), along, f.z()).unwrap();
            let rod = cylinder(lying, minor);
            let m = meeting(setup.meet(&rod, &ring));
            assert!(m.points.is_empty());
            assert_eq!(m.curves.len(), 4, "{m:?}");
            let (top, bottom) = (at + f.z() * minor, at - f.z() * minor);
            let local = |p: Vec3| {
                (
                    (p - at).dot(along),
                    (p - at).dot(inward),
                    (p - at).dot(f.z()),
                )
            };
            let (mut halves, mut lobes) = (0, 0);
            for curve in &m.curves {
                // Each runs between the top and the bottom of the circle.
                let (a, b) = (start(curve), end(curve));
                let ends = a.distance(top).min(a.distance(bottom))
                    + b.distance(top).min(b.distance(bottom));
                assert!(ends <= 1e-9 * s && a.distance(b) > minor, "{curve:?}");
                assert!(!curve.closed);
                if curve.tangent {
                    halves += 1;
                    let Curve3::Circle(circle) = &curve.curve else {
                        panic!("expected a circle, got {curve:?}");
                    };
                    assert!(circle.frame().origin().distance(at) <= 1e-9 * s);
                    assert!((circle.radius() - minor).abs() <= 1e-12 * s);
                    for p in samples(curve, 16) {
                        assert!(local(p).0.abs() <= 1e-9 * s);
                    }
                } else {
                    lobes += 1;
                    assert!(!curve.exact);
                    let side = local(samples(curve, 2)[1]).0;
                    for p in samples(curve, 400) {
                        let (x, y, z) = local(p);
                        let near = setup.t.linear;
                        assert!(x * side >= -near, "a lobe stays on its side");
                        assert!((x * x - 4.0 * major * y).abs() <= 8.0 * major.max(x.abs()) * near);
                        assert!((y * y + z * z - minor * minor).abs() <= 4.0 * minor * near);
                    }
                }
            }
            assert_eq!((halves, lobes), (2, 2));
            // Nothing missing: every place where the torus' equation
            // changes sign along a grid on the cylinder is on a curve.
            let lines = Lines::of(&m, 4000);
            let value = |x: f64, angle: f64| {
                let p = at + along * x + (inward * angle.pcos() + f.z() * angle.psin()) * minor;
                let q = p - f.origin();
                let h = q.dot(f.z());
                let rho = (q - f.z() * h).length();
                (rho - major).phypot(h) - minor
            };
            let reach = 2.5 * (major * minor).sqrt();
            let mut found = 0;
            for i in 0..=96 {
                let angle = TAU * (f64::from(i) + 0.37) / 97.0;
                for k in 0..200 {
                    let (mut lo, mut hi) = (
                        -reach + 2.0 * reach * f64::from(k) / 200.0,
                        -reach + 2.0 * reach * f64::from(k + 1) / 200.0,
                    );
                    let (below, above) = (value(lo, angle), value(hi, angle));
                    if (below < 0.0) == (above < 0.0) {
                        continue;
                    }
                    for _ in 0..60 {
                        let mid = 0.5 * (lo + hi);
                        if (value(mid, angle) < 0.0) == (below < 0.0) {
                            lo = mid;
                        } else {
                            hi = mid;
                        }
                    }
                    let p =
                        at + along * lo + (inward * angle.pcos() + f.z() * angle.psin()) * minor;
                    assert!(lines.distance(p) <= 1e-3 * s, "a crossing off every curve");
                    found += 1;
                }
            }
            assert!(found >= 90, "the scan found {found} crossings");
            // In a box that cuts the second curve, pieces of it.
            let small = cube(top, 0.5 * minor);
            let cut = meeting(meet_surfaces(&rod, &ring, &small, &setup.t).unwrap());
            check_meeting(&cut, &rod, &ring, &small, &setup.t);
            assert_eq!(cut.curves.len(), 4, "{cut:?}");
            // A rod that is a hair too thick is not this case.
            let thick = cylinder(lying, minor + 3.0 * setup.t.linear);
            if let Ok(SurfaceMeeting::Meets(other)) =
                meet_surfaces(&thick, &ring, &setup.within, &setup.t)
            {
                assert!(other.curves.iter().all(|c| !c.tangent), "{other:?}");
            }
        }
    }
}

/// Two tubes of one radius whose middle circles lie in one plane and touch,
/// from outside or from inside, with their axes the same way or opposite:
/// what a fillet along two arcs of a chain is made of. They are tangent
/// along the circle of the tube's radius across the point of contact `O`,
/// and cross along a second closed curve through its top and bottom. That
/// curve is held to both tori's own equations and, independently of how
/// it was derived, to `|δ₁| = |δ₂|` and `z² = r² − δ₁²` (in-plane signed
/// distances to the two middle circles); nothing is missing, by a scan of
/// the first torus for changes of sign of the second's equation.
#[test]
fn a_torus_that_goes_on_in_a_torus() {
    let mut crossings = 0;
    for setup in setups() {
        let (s, f) = (setup.s, &setup.f);
        // (R₁, R₂, r, from outside, direction to the second centre, flip)
        for (r1, r2, minor, outside, turn, flip) in [
            (4.0, 2.5, 1.0, true, 0.7_f64, false),
            (3.0, 3.0, 0.5, true, 2.9, true),
            (5.0, 2.0, 0.8, false, -1.3, false),
            (6.0, 1.5, 1.2, false, 0.2, true),
        ] {
            let (r1, r2, minor) = (r1 * s, r2 * s, minor * s);
            let first = torus(*f, r1, minor);
            let toward = f.vector(turn.pcos(), turn.psin(), 0.0);
            let apart = if outside { r1 + r2 } else { r1 - r2 };
            let centre2 = f.origin() + toward * apart;
            let axis2 = if flip { f.z() * -1.0 } else { f.z() };
            let second = torus(Frame::new(centre2, axis2, f.x()).unwrap(), r2, minor);
            let at = f.origin() + toward * r1;
            let m = meeting(setup.meet(&first, &second));
            assert!(m.points.is_empty());
            assert_eq!(m.curves.len(), 4, "{m:?}");
            let (top, bottom) = (at + f.z() * minor, at - f.z() * minor);
            let along = f.z().cross(toward);
            let signed = |p: Vec3, centre: Vec3, major: f64| {
                let q = p - centre;
                (q - f.z() * q.dot(f.z())).length() - major
            };
            let (mut halves, mut lobes) = (0, 0);
            for curve in &m.curves {
                let (a, b) = (start(curve), end(curve));
                let ends = a.distance(top).min(a.distance(bottom))
                    + b.distance(top).min(b.distance(bottom));
                assert!(ends <= 1e-9 * s && a.distance(b) > minor, "{curve:?}");
                if curve.tangent {
                    halves += 1;
                    let Curve3::Circle(circle) = &curve.curve else {
                        panic!("expected a circle, got {curve:?}");
                    };
                    assert!(circle.frame().origin().distance(at) <= 1e-9 * s);
                    assert!((circle.radius() - minor).abs() <= 1e-12 * s);
                } else {
                    lobes += 1;
                    assert!(!curve.exact);
                    let side = (samples(curve, 2)[1] - at).dot(along);
                    let near = setup.t.linear;
                    let mut furthest = 0.0_f64;
                    for p in samples(curve, 400) {
                        let x = (p - at).dot(along);
                        let z = (p - at).dot(f.z());
                        let (d1, d2) = (signed(p, f.origin(), r1), signed(p, centre2, r2));
                        assert!(x * side >= -near, "a lobe stays on its side");
                        assert!((d1.abs() - d2.abs()).abs() <= 4.0 * near, "{d1} {d2}");
                        assert!((z * z + d1 * d1 - minor * minor).abs() <= 4.0 * minor * near);
                        furthest = furthest.max(d1.abs());
                    }
                    // It reaches the plane, where |δ| = r.
                    assert!((furthest - minor).abs() <= 1e-3 * minor, "{furthest}");
                }
            }
            assert_eq!((halves, lobes), (2, 2));
            // Nothing missing: a grid on the first torus near the contact.
            let lines = Lines::of(&m, 4000);
            let value = |p: Vec3| {
                let q = p - centre2;
                let h = q.dot(f.z());
                let rho = (q - f.z() * h).length();
                (rho - r2).phypot(h) - minor
            };
            let base = turn;
            let reach = 2.5 * (minor / r1.min(r2)).sqrt() * (r1.min(r2) / r1);
            let point = |angle: f64, around: f64| {
                let dir = f.vector(angle.pcos(), angle.psin(), 0.0);
                f.origin() + dir * (r1 + minor * around.pcos()) + f.z() * (minor * around.psin())
            };
            for i in 0..=96 {
                let around = TAU * (f64::from(i) + 0.37) / 97.0;
                for k in 0..200 {
                    let (mut lo, mut hi) = (
                        base - reach + 2.0 * reach * f64::from(k) / 200.0,
                        base - reach + 2.0 * reach * f64::from(k + 1) / 200.0,
                    );
                    let (below, above) = (value(point(lo, around)), value(point(hi, around)));
                    if (below < 0.0) == (above < 0.0) {
                        continue;
                    }
                    for _ in 0..60 {
                        let mid = 0.5 * (lo + hi);
                        if (value(point(mid, around)) < 0.0) == (below < 0.0) {
                            lo = mid;
                        } else {
                            hi = mid;
                        }
                    }
                    let p = point(lo, around);
                    assert!(
                        lines.distance(p) <= 1e-3 * s,
                        "a crossing off every curve: {p:?}"
                    );
                    crossings += 1;
                }
            }
            // A tube a hair too thick is not this case.
            let thick = torus(
                Frame::new(centre2, axis2, f.x()).unwrap(),
                r2,
                minor + 3.0 * setup.t.linear,
            );
            if let Ok(SurfaceMeeting::Meets(other)) =
                meet_surfaces(&first, &thick, &setup.within, &setup.t)
            {
                assert!(other.curves.iter().all(|c| !c.tangent), "{other:?}");
            }
        }
    }
    assert!(crossings >= 500, "the scan found {crossings} crossings");
}

/// Two equal rings, the second the first moved square to their parallel
/// axes (a ring patterned about a line along its axis, or mirrored in a
/// plane along it): random designs 20820198 (rings 5000 and 2500 moved
/// about 17), 20799495 and 20828049, whose patterns of such rings were
/// marched pair by pair. Closed form (`exact::translated_tori`): two
/// curves in the plane midway between the axes and two on the elliptic
/// cylinder with the axes as foci, each in two halves between the four
/// points where the rings' top and bottom circles cross. Held: every
/// curve on both rings (`check_meeting`), its ends at those points, a scan
/// of the first ring finding no crossing off the curves, and the marcher's
/// own curves (`meet_surfaces_numeric`) within the tolerance of them and
/// they of the marcher's; at three scales, in a turned frame, closer and
/// further apart than the tube's radius, nearly one ring, and a thin ring
/// (a hundred times its tube, as a fillet's round is).
#[test]
fn equal_rings_moved_across_their_axes_meet_in_curves_of_closed_form() {
    let mut crossings = 0;
    for setup in setups() {
        let (s, f) = (setup.s, &setup.f);
        // (R, r, half the distance between the axes, direction, flip,
        // whether the marcher is asked too)
        for (major, minor, half_apart, turn, flip, marched) in [
            (10.0, 5.0, 1.4, 0.4_f64, false, true),
            (15.0, 5.0, 8.6, 2.0, true, true),
            (12.0, 2.0, 3.5, -2.6, false, true),
            (10.0, 3.0, 0.02, -1.0, false, false),
            (20.0, 0.2, 0.5, 1.7, true, false),
        ] {
            let what = format!("scale {s}: R {major}, r {minor}, c {half_apart}");
            let (major, minor, c) = (major * s, minor * s, half_apart * s);
            let first = torus(*f, major, minor);
            let toward = f.vector(turn.pcos(), turn.psin(), 0.0);
            let centre2 = f.origin() + toward * (2.0 * c);
            let axis2 = if flip { f.z() * -1.0 } else { f.z() };
            let second = torus(Frame::new(centre2, axis2, f.x()).unwrap(), major, minor);
            let m = meeting(setup.meet(&first, &second));
            assert!(m.points.is_empty(), "{what}");
            assert_eq!(m.curves.len(), 8, "{what}: {m:?}");
            let middle = f.origin() + toward * c;
            let across = f.z().cross(toward);
            let b = ((major - c) * (major + c)).sqrt();
            let tangent_points: Vec<Vec3> = [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)]
                .iter()
                .map(|(sw, sn)| middle + across * (sw * b) + f.z() * (sn * minor))
                .collect();
            let nearest_end = |p: Vec3| {
                tangent_points
                    .iter()
                    .map(|q| q.distance(p))
                    .fold(f64::INFINITY, f64::min)
            };
            for curve in &m.curves {
                assert!(!curve.exact && !curve.tangent, "{what}: {curve:?}");
                assert!(
                    nearest_end(start(curve)) <= 1e-9 * s && nearest_end(end(curve)) <= 1e-9 * s,
                    "{what}: a curve that does not end where the top and bottom circles cross"
                );
                assert!(start(curve).distance(end(curve)) > minor, "{what}");
            }
            // Nothing missing: circles around the first ring's tube, each
            // crossing of the second ring found by halving and held to lie
            // on a curve.
            let lines = Lines::of(&m, 4000);
            let value = |p: Vec3| {
                let q = p - centre2;
                let h = q.dot(f.z());
                let rho = (q - f.z() * h).length();
                (rho - major).phypot(h) - minor
            };
            let point = |angle: f64, around: f64| {
                let dir = f.vector(angle.pcos(), angle.psin(), 0.0);
                f.origin() + dir * (major + minor * around.pcos()) + f.z() * (minor * around.psin())
            };
            for i in 0..=96 {
                let around = TAU * (f64::from(i) + 0.37) / 97.0;
                for k in 0..400 {
                    let (mut lo, mut hi) =
                        (TAU * f64::from(k) / 400.0, TAU * f64::from(k + 1) / 400.0);
                    let (below, above) = (value(point(lo, around)), value(point(hi, around)));
                    if (below < 0.0) == (above < 0.0) {
                        continue;
                    }
                    for _ in 0..60 {
                        let mid = 0.5 * (lo + hi);
                        if (value(point(mid, around)) < 0.0) == (below < 0.0) {
                            lo = mid;
                        } else {
                            hi = mid;
                        }
                    }
                    let p = point(lo, around);
                    assert!(
                        lines.distance(p) <= 1e-3 * s,
                        "{what}: a crossing off every curve: {p:?}"
                    );
                    crossings += 1;
                }
            }
            // The marcher's curves, where it is asked, and these are the
            // same curves within the tolerance.
            if marched {
                let numeric = meeting(
                    meet_surfaces_numeric(&first, &second, &setup.within, &setup.t).unwrap(),
                );
                let reach = 4.0 * setup.t.linear;
                let theirs = Lines::of(&numeric, 2000);
                for curve in &m.curves {
                    for p in samples(curve, 200) {
                        let d = theirs.distance(p);
                        assert!(d <= reach, "{what}: {d} from the marcher's curves");
                    }
                }
                for curve in &numeric.curves {
                    for p in samples(curve, 200) {
                        let d = lines.distance(p);
                        assert!(d <= reach, "{what}: the marcher's curve {d} from these");
                    }
                }
            }
        }
    }
    assert!(crossings >= 2000, "the scan found {crossings} crossings");
}

/// The value at `p` of a function that is zero on the own nappe of the
/// cone with this apex, axis and half-angle, and changes sign through it
/// (and nowhere else).
fn cone_side(p: Vec3, apex: Vec3, axis: Vec3, alpha: f64) -> f64 {
    let q = p - apex;
    let h = q.dot(axis);
    (q - axis * h).length() * alpha.pcos() - h * alpha.psin()
}

/// Walks circles of the first cone and asserts that every place where the
/// second cone's equation changes sign along them, inside the box, is on
/// a curve of `m`. Returns the number of such places.
fn scan_cones(
    setup: &Setup,
    m: &Meeting,
    (apex1, axis1, alpha1): (Vec3, Vec3, f64),
    (apex2, axis2, alpha2): (Vec3, Vec3, f64),
) -> usize {
    let s = setup.s;
    let drawn = Lines::of(m, 4000);
    let frame = Frame::from_z(apex1, axis1).unwrap();
    let point = |height: f64, angle: f64| {
        apex1
            + (axis1 + (frame.x() * angle.pcos() + frame.y() * angle.psin()) * alpha1.ptan())
                * (height * s)
    };
    let value = |height: f64, angle: f64| cone_side(point(height, angle), apex2, axis2, alpha2);
    let mut crossings = 0;
    for i in 1..=60 {
        let height = 12.0 * f64::from(i) / 60.0;
        for k in 0..360 {
            let (mut lo, mut hi) = (
                TAU * (f64::from(k) + 0.31) / 360.0,
                TAU * (f64::from(k) + 1.31) / 360.0,
            );
            let (below, above) = (value(height, lo), value(height, hi));
            if (below < 0.0) == (above < 0.0) {
                continue;
            }
            for _ in 0..60 {
                let mid = 0.5 * (lo + hi);
                if (value(height, mid) < 0.0) == (below < 0.0) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            let p = point(height, lo);
            if !setup.within.contains(p, -0.5 * s) {
                continue;
            }
            crossings += 1;
            assert!(
                drawn.distance(p) <= 2e-2 * s,
                "angles {alpha1} {alpha2}: a crossing at {p:?} is {} off every curve of {m:?}",
                drawn.distance(p)
            );
        }
    }
    crossings
}

/// Two cones with one apex: the rulings they share (two where they cross,
/// one where they touch, from outside or from inside), or the apex alone.
#[test]
fn cones_with_one_apex() {
    let mut crossings = 0;
    for setup in setups() {
        let (s, f) = (setup.s, &setup.f);
        let apex = f.origin();
        let build = |axis: Vec3, alpha: f64| {
            let frame = Frame::from_z(apex + axis * s, axis).unwrap();
            cone(frame, alpha.ptan() * s, alpha)
        };
        for (alpha1, alpha2) in [(0.5_f64, 0.3_f64), (0.3, 0.9), (0.7, 0.7)] {
            let axis1 = f.z();
            let leaning = |by: f64| f.vector(by.psin() * 0.6, by.psin() * 0.8, by.pcos());
            let one = build(axis1, alpha1);
            // (the angle between the axes, the rulings, a touch)
            let cases = [
                (alpha1 + alpha2, 1, true),
                (0.5 * (alpha1 + alpha2 + (alpha1 - alpha2).abs()), 2, false),
                (alpha1 + alpha2 + 0.2, 0, false),
                (alpha1 + alpha2 - 1e-3, 2, false),
            ];
            let inside = [
                ((alpha1 - alpha2).abs(), 1, true),
                (0.5 * (alpha1 - alpha2).abs(), 0, false),
            ];
            let all = cases
                .iter()
                .chain(inside.iter().filter(|_| alpha1 != alpha2));
            for &(between, rulings, touch) in all {
                let axis2 = leaning(between);
                let two = build(axis2, alpha2);
                let m = meeting(setup.meet(&one, &two));
                assert_eq!(m.curves.len(), rulings, "{between}: {m:?}");
                if rulings == 0 {
                    assert_eq!(m.points.len(), 1);
                    assert!(m.points[0].distance(apex) <= 1e-9 * s);
                } else {
                    assert!(m.points.is_empty());
                }
                for curve in &m.curves {
                    assert!(curve.exact && curve.tangent == touch);
                    assert!(matches!(curve.curve, Curve3::Line(_)));
                    assert!(start(curve).distance(apex) <= 1e-9 * s, "{curve:?}");
                }
                crossings += scan_cones(&setup, &m, (apex, axis1, alpha1), (apex, axis2, alpha2));
            }
        }
    }
    assert!(crossings > 1000, "{crossings}");
}

/// Two cones tangent along a ruling they share: the stretch of that
/// ruling on both nappes, flagged as a touch, and the conic in which they
/// cross besides, both cut where they cross each other. The cones are
/// built from the line, the plane tangent to both along it, two apexes on
/// the line and two half-angles, with the axes to either side of the
/// plane and along the line either way. Every curve is held to both
/// surfaces by `check_meeting`; that nothing is missing is checked against
/// a scan of the first cone for changes of sign of the second cone's own
/// equation.
#[test]
fn cones_tangent_along_a_ruling() {
    let mut crossings = 0;
    let mut with_conic = 0;
    let mut cut_lines = 0;
    for setup in setups() {
        let (s, f) = (setup.s, &setup.f);
        let (along, n) = (f.x(), f.z());
        let at = |x: f64| f.origin() + along * (x * s);
        for (alpha1, alpha2, gap) in [(0.5_f64, 0.3_f64, 2.0), (0.7, 0.75, 0.5), (0.25, 1.1, 5.0)] {
            // The axis of each cone along the line (forwards or back) and
            // to either side of the plane.
            for signs in 0..16 {
                let sign = |bit: u32| if signs >> bit & 1 == 0 { 1.0 } else { -1.0 };
                let axis1 = along * (sign(0) * alpha1.pcos()) + n * (sign(1) * alpha1.psin());
                let axis2 = along * (sign(2) * alpha2.pcos()) + n * (sign(3) * alpha2.psin());
                let (apex1, apex2) = (at(0.0), at(gap));
                let build = |apex: Vec3, axis: Vec3, alpha: f64| {
                    let frame = Frame::from_z(apex + axis * s, axis).unwrap();
                    cone(frame, alpha.ptan() * s, alpha)
                };
                let (one, two) = (build(apex1, axis1, alpha1), build(apex2, axis2, alpha2));
                let found = setup.meet(&one, &two);
                let m = match found {
                    SurfaceMeeting::Meets(m) => m,
                    SurfaceMeeting::None => Meeting {
                        curves: Vec::new(),
                        points: Vec::new(),
                    },
                    other => panic!("{other:?}"),
                };
                assert!(m.points.is_empty());
                // The ruling: where both nappes have it.
                let (mut low, mut high) = (f64::NEG_INFINITY, f64::INFINITY);
                for (bit, apex) in [(0, 0.0), (2, gap)] {
                    if sign(bit) > 0.0 {
                        low = low.max(apex);
                    } else {
                        high = high.min(apex);
                    }
                }
                let lines: Vec<_> = m.curves.iter().filter(|c| c.tangent).collect();
                let conics: Vec<_> = m.curves.iter().filter(|c| !c.tangent).collect();
                assert_eq!(lines.is_empty(), low >= high, "signs {signs}: {m:?}");
                assert!(lines.len() <= 2);
                cut_lines += usize::from(lines.len() == 2);
                with_conic += usize::from(!conics.is_empty());
                for line in &lines {
                    assert!(matches!(line.curve, Curve3::Line(_)) && line.exact);
                    for p in samples(line, 8) {
                        let x = (p - f.origin()).dot(along) / s;
                        let off = (p - f.origin() - along * (x * s)).length();
                        assert!(off <= 1e-9 * s && x >= low - 1e-9 && x <= high + 1e-9);
                    }
                }
                // Curves meet only at their ends.
                for (i, a) in m.curves.iter().enumerate() {
                    for b in m.curves.iter().skip(i + 1) {
                        let other = samples(b, 400);
                        for p in samples(a, 400).iter().skip(1).take(399) {
                            let nearest = other
                                .iter()
                                .skip(1)
                                .take(399)
                                .map(|q| q.distance(*p))
                                .fold(f64::INFINITY, f64::min);
                            let ends = [start(a), end(a), start(b), end(b)];
                            let from_end = ends
                                .iter()
                                .map(|q| q.distance(*p))
                                .fold(f64::INFINITY, f64::min);
                            assert!(
                                nearest > 1e-3 * s.min(from_end),
                                "signs {signs}: curves {a:?} and {b:?} cross at {p:?}"
                            );
                        }
                    }
                }
                // Nothing missing.
                crossings += scan_cones(&setup, &m, (apex1, axis1, alpha1), (apex2, axis2, alpha2));
            }
        }
    }
    println!(
        "{crossings} crossings scanned, {with_conic} pairs with a conic, {cut_lines} with the ruling cut"
    );
    assert!(crossings > 300 && with_conic > 10 && cut_lines > 10);
}
