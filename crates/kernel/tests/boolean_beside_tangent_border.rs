//! A fillet's face against a face of another body that lies on the face
//! the fillet rounds (random design 20812206 of `main`'s Heavy 46334163526,
//! reduced; docs/design/booleans.md › *A seed beside a border of
//! tangency*).
//!
//! The torus `T` of the design (major 10, minor 7.5, about z), the
//! cylinder `C` it bites into (radius 7.5, along y), and `F`: `C − T` with
//! the edge between its start cap and its torus face filleted by 1.25. The
//! fillet's border on that face lies on `T`, and the two are tangent along
//! it. The march walks the fillet's patch with `T` as the field; beside
//! that border the surfaces part as the square of the way across, so over
//! a strip hundreds of tolerances wide `f` is rounding, and seeds fell
//! there: runs from them followed rounding, and `T ∪ F`, `T − F` and
//! `T ∩ F` were refused, *"an intersection curve could not be fitted
//! within the tolerance"*.
//!
//! Held to: the meeting of the fillet's surface and the torus answered in
//! the fillet's box, each curve on both surfaces within half the tolerance
//! at 512 places and by its own deviation; the four booleans of `T` and
//! `F` answered, each body passing `topo::check` and the boolean's full
//! check, and of the volume set algebra gives from the torus's closed
//! form and the volumes of `F` and of `C − T` (`F` is `C − T` less what
//! the fillet takes off, or with what it adds, so the two touch along the
//! border or share what it adds); at three scales, as built and turned.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::print_stdout
)]

use craft3d_geom::Surface;
use craft3d_geom::intersect::{SurfaceMeeting, meet_surfaces};
use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::BooleanOp::{self, Intersect, Subtract, Union};
use craft3d_kernel::boolean::{VerifyOptions, boolean, verify};
use craft3d_kernel::extrude::extrude;
use craft3d_kernel::fillet::{FilletEdge, fillet};
use craft3d_kernel::primitives;
use craft3d_kernel::profile::{Curve2, SketchCurve, detect_profiles};
use craft3d_math::{Bbox3, Frame, Portable, Tolerance, Transform, Vec3};
use craft3d_topo::{Body, EdgeId, check, mass_properties};
use std::f64::consts::PI;

/// The scales the pair is built at; the tolerance is a millionth of the
/// scale (the design is at 1e-3).
const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

/// The torus's radii and the fillet's at scale 1.
const MAJOR: f64 = 10.0;
const MINOR: f64 = 7.5;
const ROUND: f64 = 1.25;

fn tolerance(k: f64) -> Tolerance {
    Tolerance::new(1e-6 * k, 1e-9).unwrap()
}

/// The torus of the design, as `feature.torus` places it: about z through
/// (5, 1.25, −7.5), its frame turned 45 degrees about the axis.
fn torus(k: f64) -> Body {
    let origin = Vec3::new(5.0, 1.25, -7.5) * k;
    let axis = Vec3::new(0.0, 0.0, 1.0);
    let upright = Frame::from_z(origin, axis).unwrap();
    let turn = 0.25 * PI;
    let x = upright.x() * turn.pcos() + upright.y() * turn.psin();
    let frame = Frame::new(origin, axis, x).unwrap();
    primitives::torus(&frame, MAJOR * k, MINOR * k).unwrap()
}

/// The cylinder of the design: a circle of radius 7.5 about (−5, −5) in
/// the sketch on the zx plane at y = −7.5 (x along z, y along x), extruded
/// 7.5 along y.
fn cylinder(k: f64) -> Body {
    let tol = tolerance(k);
    let plane = Frame::new(
        Vec3::new(0.0, -7.5 * k, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    )
    .unwrap();
    let circle = SketchCurve {
        id: 1,
        curve: Curve2::Circle {
            center: [-5.0 * k, -5.0 * k],
            radius: 7.5 * k,
        },
    };
    let profiles = detect_profiles(&[circle], &tol).unwrap();
    extrude(&profiles, &plane, 0.0, 7.5 * k, &tol).unwrap().body
}

/// The edges between the start cap (the plane y = −7.5) and the torus's
/// face.
fn cap_edges(body: &Body, k: f64) -> Vec<EdgeId> {
    let edges_of = |face: usize| -> Vec<EdgeId> {
        body.faces[face]
            .loops
            .iter()
            .flat_map(|l| body.loops[l.0 as usize].coedges.iter().map(|c| c.edge))
            .collect()
    };
    let cap = body
        .faces
        .iter()
        .position(|f| match &f.surface {
            Surface::Plane(p) => {
                p.frame().z().cross(Vec3::new(0.0, 1.0, 0.0)).length() < 1e-9
                    && (p.frame().origin().y + 7.5 * k).abs() < 1e-9 * k
            }
            _ => false,
        })
        .expect("the start cap");
    let round = body
        .faces
        .iter()
        .position(|f| matches!(f.surface, Surface::Torus(_)))
        .expect("the torus's face");
    let on_round = edges_of(round);
    let mut edges: Vec<EdgeId> = edges_of(cap)
        .into_iter()
        .filter(|e| on_round.contains(e))
        .collect();
    edges.sort();
    edges.dedup();
    assert!(!edges.is_empty(), "no edge between the cap and the torus");
    edges
}

/// `T`, `C − T` and `F` at scale `k`.
fn bodies(k: f64) -> (Body, Body, Body) {
    let tol = tolerance(k);
    let t = torus(k);
    let bitten = boolean(&cylinder(k), &t, Subtract, &tol).unwrap().body;
    let edges: Vec<FilletEdge> = cap_edges(&bitten, k)
        .into_iter()
        .map(|edge| FilletEdge {
            edge,
            radius: ROUND * k,
        })
        .collect();
    let rounded = fillet(&bitten, &edges, &tol).unwrap().body;
    (t, bitten, rounded)
}

/// Out of the axes: a turn of 0.7 about (1, 2, 3).
fn turn() -> Transform {
    Transform::rotation(Vec3::new(1.0, 2.0, 3.0), 0.7).unwrap()
}

/// How far `p` is from `surface`, by its nearest point.
fn off(surface: &Surface, p: Vec3) -> f64 {
    let (u, v) = surface.project(p).unwrap();
    surface.eval(u, v).distance(p)
}

/// The fillet's face of `F` and the torus's surface: their meeting in the
/// fillet's box (its surface sampled, grown by 1.3 % and 16 tolerances, as
/// the section grows a pair's box), every curve on both surfaces within
/// half the tolerance at 512 places and by its own deviation.
fn meeting_wrong(label: &str, t: &Body, f: &Body, k: f64) -> Vec<String> {
    let tol = tolerance(k);
    let torus = &t.faces[0].surface;
    let Some(round) = f
        .faces
        .iter()
        .find(|face| matches!(face.surface, Surface::Nurbs(_)))
        .map(|face| &face.surface)
    else {
        return vec![format!("{label}: the fillet has no spline face")];
    };
    let ((u0, u1), (v0, v1)) = round.domain();
    let mut places = Vec::new();
    for i in 0..=64 {
        for j in 0..=8 {
            let (s, r) = (f64::from(i) / 64.0, f64::from(j) / 8.0);
            places.push(round.eval(u0 + (u1 - u0) * s, v0 + (v1 - v0) * r));
        }
    }
    let (lo, hi) = Bbox3::from_points(places).corners().unwrap();
    let grow = 0.013 * lo.distance(hi) + 16.0 * tol.linear;
    let within = Bbox3::from_corners(
        lo - Vec3::new(grow, grow, grow),
        hi + Vec3::new(grow, grow, grow),
    );
    let met = match meet_surfaces(round, torus, &within, &tol) {
        Ok(SurfaceMeeting::Meets(m)) => m,
        Ok(other) => return vec![format!("{label}: the fillet and the torus: {other:?}")],
        Err(e) => return vec![format!("{label}: the fillet and the torus refused: {e}")],
    };
    let mut found = Vec::new();
    if met.curves.is_empty() {
        found.push(format!(
            "{label}: no curve where the fillet meets the torus"
        ));
    }
    for (n, c) in met.curves.iter().enumerate() {
        let worst = (0..=512)
            .map(|i| {
                let p = c
                    .curve
                    .eval(c.range.0 + (c.range.1 - c.range.0) * f64::from(i) / 512.0);
                off(round, p).max(off(torus, p))
            })
            .fold(0.0_f64, f64::max);
        println!(
            "{label}: curve {n} of {}: {worst:.2e} off at most, its deviation {:.2e}",
            met.curves.len(),
            c.deviation
        );
        if !(worst <= 0.5 * tol.linear && c.deviation <= 0.5 * tol.linear) {
            found.push(format!(
                "{label}: curve {n} is {worst:e} off the surfaces (its deviation {:e}), past half the tolerance",
                c.deviation
            ));
        }
    }
    found
}

/// What is wrong with `op` of `a` and `b`: refused where it should be
/// answered, built where it should leave nothing (`expected` `None`), or
/// built and failing `topo::check` or the boolean's full check, of more
/// than one shell, or of a volume further from `expected` than the
/// tolerance times its area.
fn wrong(
    label: &str,
    (a, b): (&Body, &Body),
    op: BooleanOp,
    k: f64,
    expected: Option<f64>,
) -> Option<String> {
    let tol = tolerance(k);
    let body = match (boolean(a, b, op, &tol), expected) {
        (Ok(made), Some(_)) => made.body,
        (Err(KernelError::EmptyResult { .. }), None) => {
            println!("{label}: nothing, as expected");
            return None;
        }
        (Ok(made), None) => {
            let v = mass_properties(&made.body)
                .map(|m| m.volume)
                .unwrap_or(f64::NAN);
            return Some(format!(
                "{label}: built (volume {v:e}) where it leaves nothing"
            ));
        }
        (Err(e), _) => return Some(format!("{label}: refused: {e}")),
    };
    let expected = expected.unwrap_or(0.0);
    let mut problems: Vec<String> = check(&body, &tol).iter().map(ToString::to_string).collect();
    match verify(a, b, op, &body, &tol, &VerifyOptions::default()) {
        Ok(found) => problems.extend(found.violations.iter().map(ToString::to_string)),
        Err(e) => problems.push(format!("the boolean's check cannot run: {e}")),
    }
    if body.shells.len() != 1 {
        problems.push(format!("{} shells", body.shells.len()));
    }
    if !problems.is_empty() {
        return Some(format!("{label}: built, but {problems:?}"));
    }
    let mass = mass_properties(&body).unwrap();
    let allowed = tol.linear * mass.area;
    println!(
        "{label}: volume {:.12e} against {expected:.12e}, allowed {allowed:.1e}",
        mass.volume
    );
    ((mass.volume - expected).abs() > allowed).then(|| {
        format!(
            "{label}: volume {} where set algebra gives {expected}",
            mass.volume
        )
    })
}

/// The pair at three scales, as built and turned: the meeting of the
/// fillet and the torus answered and on both, and the four booleans
/// answered with the volumes set algebra gives.
#[test]
fn a_fillet_on_a_face_that_lies_on_the_other_body_meets_it_along_its_border() {
    let mut found = Vec::new();
    for k in SCALES {
        let (t, bitten, rounded) = bodies(k);
        let tol = tolerance(k);
        let volume = |b: &Body| mass_properties(b).unwrap().volume;
        // The torus's closed form, held to the kernel's measure first.
        let torus = 2.0 * PI * PI * MAJOR * MINOR * MINOR * k * k * k;
        assert!(
            (volume(&t) - torus).abs() <= tol.linear * mass_properties(&t).unwrap().area,
            "k={k}: the torus measures {} where its closed form is {torus}",
            volume(&t)
        );
        let (cut, round) = (volume(&bitten), volume(&rounded));
        // What the fillet takes off `C − T` (positive) or adds inside `T`
        // (negative): `F` touches `T` along the border, or shares what it
        // adds.
        let taken = cut - round;
        println!("k={k}: C − T {cut:.12e}, F {round:.12e}, the fillet takes {taken:e}");
        let added = (-taken).max(0.0);
        let union = if taken >= 0.0 {
            torus + round
        } else {
            torus + cut
        };
        let expected: [(BooleanOp, bool, Option<f64>); 4] = [
            (Union, false, Some(union)),
            (Subtract, false, Some(torus - added)),
            (Intersect, false, (added > 0.0).then_some(added)),
            (Subtract, true, Some(round - added)),
        ];
        for (label, (a, b)) in [
            (format!("k={k}"), (t.clone(), rounded.clone())),
            (
                format!("k={k} turned"),
                (
                    t.transformed(&turn()).unwrap(),
                    rounded.transformed(&turn()).unwrap(),
                ),
            ),
        ] {
            found.extend(meeting_wrong(&label, &a, &b, k));
            for (op, swapped, want) in expected {
                let name = format!("{label} {}{op:?}", if swapped { "F " } else { "T " });
                let pair = if swapped { (&b, &a) } else { (&a, &b) };
                found.extend(wrong(&name, pair, op, k, want));
            }
        }
    }
    assert!(found.is_empty(), "{}", found.join("\n"));
}
