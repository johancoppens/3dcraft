//! A face of a spline torus (a NURBS surface that closes on itself both
//! ways) one of whose edges runs along the seam where the surface closes
//! in v (2026-12-08, ABC 00005758: eleven such faces of a wheel's rim,
//! 66.69 mm² each by the mesh, were measured 39 244.76 each, the body
//! 2 233 442 mm³ against its mesh's 102 632, on main and on the measure's
//! mend alike). A point of the seam is the surface's at v = 0 and at v = 1
//! both; the measure's inner integral from a value of v is not the same at
//! the two, by a whole turn of the tube. Measured against the torus's
//! closed form, at three scales and two frames: right, or not measured;
//! never another number.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::too_many_lines
)]

use craft3d_geom::{Circle, Curve3, NurbsSurface, Surface};
use craft3d_math::{Frame, Portable, Vec3};
use craft3d_topo::{Body, BodyKind, Coedge, EdgeId, VertexId, face_areas, measured_as_before};
use std::f64::consts::{PI, TAU};

/// The rational quadratic unit circle in nine points: its points, weights
/// and knots.
fn unit_circle() -> (Vec<(f64, f64)>, Vec<f64>, Vec<f64>) {
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let points = vec![
        (1.0, 0.0),
        (1.0, 1.0),
        (0.0, 1.0),
        (-1.0, 1.0),
        (-1.0, 0.0),
        (-1.0, -1.0),
        (0.0, -1.0),
        (1.0, -1.0),
        (1.0, 0.0),
    ];
    let weights = vec![1.0, s, 1.0, s, 1.0, s, 1.0, s, 1.0];
    let knots = vec![
        0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0,
    ];
    (points, weights, knots)
}

/// The torus about `frame`'s z of radii `big` (around the axis, u) and
/// `small` (around the tube, v) as a NURBS surface: the tensor product of
/// two rational circles, so that it closes on itself both ways; the seam
/// where it closes in v (v = 0 and v = 1) is its outer equator.
fn torus(frame: &Frame, big: f64, small: f64) -> Surface {
    let (circle, weights, knots) = unit_circle();
    let mut ctrl = Vec::new();
    let mut w = Vec::new();
    for (&(cu, su), &wu) in circle.iter().zip(&weights) {
        for (&(cv, sv), &wv) in circle.iter().zip(&weights) {
            let radius = big + small * cv;
            ctrl.push(frame.point(radius * cu, radius * su, small * sv));
            w.push(wu * wv);
        }
    }
    Surface::Nurbs(NurbsSurface::new(2, 2, knots.clone(), knots, 9, 9, ctrl, w).unwrap())
}

/// The circle about the axis at the tube's angle `phi`.
fn around(frame: &Frame, (big, small): (f64, f64), phi: f64) -> Curve3 {
    let (s, c) = phi.psin_cos();
    let centre = frame.point(0.0, 0.0, small * s);
    let f = Frame::new(centre, frame.z(), frame.x()).unwrap();
    Curve3::Circle(Circle::new(f, big + small * c).unwrap())
}

/// The circle around the tube at the angle `theta` about the axis, its
/// angle the tube's.
fn across(frame: &Frame, big: f64, small: f64, theta: f64) -> Curve3 {
    let (s, c) = theta.psin_cos();
    let radial = frame.vector(c, s, 0.0);
    let centre = frame.point(big * c, big * s, 0.0);
    let f = Frame::new(centre, radial.cross(frame.z()), radial).unwrap();
    Curve3::Circle(Circle::new(f, small).unwrap())
}

/// The face of the torus between the angles `thetas` about the axis and
/// `phis` around the tube, as a sheet; `reversed` its sense (its loop
/// then clockwise in the surface's parameters, as a reversed face's
/// outer loop runs). Its area by the closed form.
fn patch(
    frame: &Frame,
    (big, small): (f64, f64),
    (ta, tb): (f64, f64),
    (pa, pb): (f64, f64),
    reversed: bool,
) -> (Body, f64) {
    let mut body = Body::new(BodyKind::Sheet);
    let lower = around(frame, (big, small), pa);
    let upper = around(frame, (big, small), pb);
    let left = across(frame, big, small, ta);
    let right = across(frame, big, small, tb);
    let a = body.add_vertex(lower.eval(ta));
    let b = body.add_vertex(lower.eval(tb));
    let c = body.add_vertex(upper.eval(ta));
    let d = body.add_vertex(upper.eval(tb));
    let edge = |body: &mut Body, curve: Curve3, range: (f64, f64), ends: (VertexId, VertexId)| {
        body.add_edge(curve, range, ends.0, ends.1)
    };
    let bottom: EdgeId = edge(&mut body, lower, (ta, tb), (a, b));
    let top = edge(&mut body, upper, (ta, tb), (c, d));
    let l = edge(&mut body, left, (pa, pb), (a, c));
    let r = edge(&mut body, right, (pa, pb), (b, d));
    let use_of = |edge, reversed| Coedge { edge, reversed };
    let coedges = if reversed {
        // Clockwise in (u, v): back along the bottom, up the left side,
        // along the top, down the right side.
        vec![
            use_of(bottom, true),
            use_of(l, false),
            use_of(top, false),
            use_of(r, true),
        ]
    } else {
        vec![
            use_of(bottom, false),
            use_of(r, false),
            use_of(top, true),
            use_of(l, true),
        ]
    };
    let lp = body.add_loop(coedges);
    let face = body.add_face(torus(frame, big, small), reversed, vec![lp]);
    body.add_shell(vec![face]);
    let area = (tb - ta) * small * (big * (pb - pa) + small * (pb.psin() - pa.psin()));
    (body, area)
}

fn frames(k: f64) -> [Frame; 2] {
    [
        Frame::WORLD,
        Frame::new(
            Vec3::new(3.0 * k, -2.0 * k, 1.5 * k),
            Vec3::new(0.3, -0.5, 0.8),
            Vec3::new(0.9, 0.4, 0.1),
        )
        .unwrap(),
    ]
}

/// A strip of the torus 0.065 rad about the axis (as the wheel's), half
/// way around the tube, one of its edges on the seam where the surface
/// closes in v, the face on either side of the seam, either sense; a
/// strip whose edges keep off the seam; and a strip across the seam in v
/// one of whose edges runs along the seam in u (measured against `dv`,
/// where the seam in u is the one that matters). Each measured to its
/// closed form within 1e-9, or not measured; before the seam's side
/// (main, 0.3.1) some faces with an edge on the seam came out as the whole
/// torus less a band of the tube as wide as the strip, plus the strip,
/// with no error (Check 47977410300: 6 of 36, at scales 1 and 1e3 in the
/// world's frame, 58 911.32 against 306.31 at scale 1).
#[test]
fn a_face_with_an_edge_on_the_seam_of_a_spline_torus_measures_right_or_not_at_all() {
    let (big, small) = (100.0, 15.0);
    let (mut right, mut refused, mut wrong, mut wrong_before) = (0, 0, Vec::new(), 0);
    for k in [1e-3, 1.0, 1e3] {
        for (f, frame) in frames(k).iter().enumerate() {
            for (what, thetas, phis) in [
                (
                    "above the seam, below it the strip",
                    (0.4, 0.465),
                    (PI, TAU),
                ),
                (
                    "below the seam, above it the strip",
                    (0.4, 0.465),
                    (0.0, PI),
                ),
                ("off the seam", (0.4, 0.465), (PI, 1.8 * PI)),
                (
                    "across the seam in v, an edge on the seam in u",
                    (0.0, 0.065),
                    (-0.6, 0.6),
                ),
            ] {
                for reversed in [true, false] {
                    let (body, area) = patch(frame, (big * k, small * k), thetas, phis, reversed);
                    let whole = 4.0 * PI * PI * big * small * k * k;
                    let now = face_areas(&body).remove(0);
                    let then = measured_as_before(|| face_areas(&body)).remove(0);
                    let case = format!(
                        "{what}, reversed {reversed}, scale {k}, frame {f}: closed form {area:.9e}, whole torus {whole:.6e}"
                    );
                    let said = |m: &Result<f64, craft3d_topo::MassError>| match m {
                        Ok(a) => format!("{a:.9e} ({:+.3e} of it)", (a - area) / area),
                        Err(e) => format!("not measured ({e})"),
                    };
                    println!("{case}; now {}; before {}", said(&now), said(&then));
                    if then.as_ref().is_ok_and(|a| (a - area).abs() > 1e-9 * area) {
                        wrong_before += 1;
                    }
                    match now {
                        Ok(a) if (a - area).abs() <= 1e-9 * area => right += 1,
                        Ok(a) => wrong.push(format!("{case}: measured {a:e}")),
                        Err(_) => refused += 1,
                    }
                }
            }
        }
    }
    println!(
        "strips of a spline torus: {right} right, {refused} not measured, {} wrong; before, {wrong_before} wrong",
        wrong.len()
    );
    assert!(wrong.is_empty(), "measured wrong:\n{}", wrong.join("\n"));
    assert!(
        wrong_before > 0,
        "the measure before was never wrong: not the case meant"
    );
}
