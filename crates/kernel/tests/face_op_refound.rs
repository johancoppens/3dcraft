//! An edge the face operations lost is found again where its two
//! surfaces meet (`kernel::tweak::met_again`; docs/design/face-operations.md
//! › *An edge found again where its faces meet now*; the random designs
//! of 2026-11-30, whose offsets and shells said *the edge could not be
//! found again where its faces meet* with a size that was no limit).
//!
//! Five bodies whose edges are the curves two surfaces meet in, none a
//! line or a circle: a rod cut at a slant (an ellipse, a ring on one
//! vertex), a cone cut at a slant (an ellipse that changes its size and
//! its place as the cone's wall moves), a ring cut through its middle (two
//! ovals, splines), and a rod and a ring cut by two planes (arcs of such
//! curves between two vertices). A face of each moves by a tenth to three
//! quarters of the body's size, either way. Each body built is sound
//! (valid, measured, meshed to its measure, not through itself) and of
//! the volume of its closed form, or, of the ring, of the same solid made
//! another way (the ring cut by the planes where they have moved to). Past
//! where its faces stop meeting along the edge the operation is too far,
//! and what it says fits is not past the closed form's limit.
//!
//! At 1e-3, 1 and 1e3, on the world frame, a tilted one and a tilted one
//! far from the origin. Every probe prints what it did.

// Test code: a failure in a helper is a failed test.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod boolean_common;
mod hunt_common;

use craft3d_geom::Surface;
use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::BooleanOptions;
use craft3d_kernel::halfspace::{Kept, keep_below};
use craft3d_kernel::offset_face::{FaceOffset, offset_faces};
use craft3d_kernel::primitives;
use craft3d_kernel::shell::shell;
use craft3d_math::{Frame, Portable, Tolerance, Vec3};
use craft3d_topo::{Body, FaceId};
use hunt_common::{Found, crosses_itself, digest, measured, sound, tolerance};
use std::f64::consts::PI;

const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

/// The world, a tilted frame, and a tilted frame far from the origin.
fn frames(k: f64) -> [Frame; 3] {
    [
        Frame::WORLD,
        Frame::new(
            Vec3::new(3.0 * k, -2.0 * k, 5.0 * k),
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(1.0, 0.0, 0.2),
        )
        .unwrap(),
        Frame::new(
            Vec3::new(4000.0 * k, -3000.0 * k, 2500.0 * k),
            Vec3::new(-2.0, 1.0, 2.0),
            Vec3::new(0.0, 1.0, -0.5),
        )
        .unwrap(),
    ]
}

/// What of `body` lies below the plane through `origin` whose normal is
/// `normal` (the side the normal points away from).
fn below(body: &Body, origin: Vec3, normal: Vec3, tol: &Tolerance) -> Body {
    let plane = Frame::from_z(origin, normal).unwrap();
    match keep_below(body, &plane, tol, &BooleanOptions::default()).unwrap() {
        Kept::Cut(result) => result.body,
        Kept::Whole => panic!("the plane cut nothing"),
    }
}

/// The flat faces of `body` in the plane through `origin` with the normal
/// `normal`.
fn flat(body: &Body, origin: Vec3, normal: Vec3, k: f64) -> Vec<FaceId> {
    let normal = normal.normalized().unwrap();
    (0..body.faces.len() as u32)
        .map(FaceId)
        .filter(|f| match &body.face(*f).unwrap().surface {
            Surface::Plane(plane) => {
                let n = plane.frame().z();
                n.cross(normal).length() < 1e-9
                    && n.dot(normal) > 0.0
                    && (origin - plane.frame().origin()).dot(n).abs() < 1e-7 * k
            }
            _ => false,
        })
        .collect()
}

/// The faces of `body` that are not flat.
fn round(body: &Body) -> Vec<FaceId> {
    (0..body.faces.len() as u32)
        .map(FaceId)
        .filter(|f| !matches!(body.face(*f).unwrap().surface, Surface::Plane(_)))
        .collect()
}

/// `faces` of `body` each moved by `distance`.
fn moved(
    body: &Body,
    faces: &[FaceId],
    distance: f64,
    tol: &Tolerance,
) -> Result<Body, KernelError> {
    let offsets: Vec<FaceOffset> = faces
        .iter()
        .map(|face| FaceOffset {
            face: *face,
            distance,
        })
        .collect();
    offset_faces(body, &offsets, tol).map(|made| made.body)
}

/// Holds a body built to being sound, not through itself, and of
/// `volume` within the measure's own bound, `slack` (the bound of the
/// measure it is compared with, when that is a measure) and a tolerance
/// over its area.
fn built(
    what: &str,
    did: Result<Body, KernelError>,
    volume: f64,
    slack: f64,
    tol: &Tolerance,
    wrong: &mut Vec<String>,
) {
    let body = match did {
        Ok(body) => body,
        Err(error) => {
            println!("probe {what}: refused: {error}");
            wrong.push(format!("{what}: refused: {error}"));
            return;
        }
    };
    println!("probe {what}: built {:016x}", digest(&body));
    let mut found = Found::default();
    let Some(m) = sound(&body, tol, &mut found) else {
        wrong.push(format!("{what}: built and not sound: {:?}", found.problems));
        return;
    };
    if !found.problems.is_empty() {
        wrong.push(format!("{what}: {:?}", found.problems));
    }
    if crosses_itself(&body, tol) {
        wrong.push(format!("{what}: built, and passes through itself"));
    }
    let allowed = m.bound + slack + 2.0 * tol.linear * m.area + 1e-9 * volume.abs();
    if (m.volume - volume).abs() > allowed {
        wrong.push(format!(
            "{what}: volume {} for {volume} (allowed {allowed})",
            m.volume
        ));
    }
}

/// Holds an operation past its limit to a refusal: as too far, with a
/// size said to fit that is not past `limit` (by more than eight
/// tolerances: what lies nearer than that to what ends it cannot be told
/// from touching it) and, with `near`, within a thousandth of it; or,
/// without `near`, as not built at all.
fn refused(
    what: &str,
    did: Result<Body, KernelError>,
    limit: f64,
    near: bool,
    tol: &Tolerance,
    wrong: &mut Vec<String>,
) {
    match did {
        Ok(body) => {
            println!("probe {what}: built {:016x}", digest(&body));
            wrong.push(format!("{what}: built past its limit"));
        }
        Err(error) => {
            println!("probe {what}: refused: {error}");
            match &error {
                KernelError::FaceOpTooFar { largest, .. } => {
                    if *largest > limit * (1.0 + 1e-12) + 8.0 * tol.linear {
                        wrong.push(format!(
                            "{what}: what fits is said to be below {largest}, past the limit {limit}"
                        ));
                    }
                    if near && *largest < limit * (1.0 - 1e-3) {
                        wrong.push(format!(
                            "{what}: what fits is said to be below {largest}, the limit is {limit}"
                        ));
                    }
                }
                KernelError::FaceOp { .. } if !near => {}
                other => wrong.push(format!("{what}: refused, but not as too far: {other}")),
            }
        }
    }
}

/// The measure of a body made another way, to hold a body against: its
/// volume and the bound of that.
fn another(body: &Body) -> (f64, f64) {
    let m = measured(body).unwrap();
    (m.volume, m.bound)
}

/// A rod of radius 8 standing on the frame, cut at 30 degrees through the
/// point 15 up its axis: what lies below the cut. Its top is an ellipse,
/// one edge on one vertex.
fn slanted_rod(frame: &Frame, k: f64, radius: f64, tol: &Tolerance) -> Body {
    let rod = primitives::cylinder(frame, radius * k, 40.0 * k).unwrap();
    below(&rod, frame.point(0.0, 0.0, 15.0 * k), slant(frame), tol)
}

/// The normal of the slanted cuts: 30 degrees off the frame's z, towards
/// its x.
fn slant(frame: &Frame) -> Vec3 {
    frame.vector(0.5, 0.0, 0.75_f64.sqrt())
}

/// The rod's wall moved: the ellipse grows and shrinks about the axis,
/// far more than its vertex moves along it. Up to where it reaches the
/// floor (the radius 15 √3), the rod is the slanted rod of the new
/// radius, `π r² · 15`.
#[test]
fn the_wall_of_a_rod_cut_at_a_slant_moves() {
    let mut wrong = Vec::new();
    for k in SCALES {
        let tol = tolerance(k);
        for (index, frame) in frames(k).iter().enumerate() {
            let body = slanted_rod(frame, k, 8.0, &tol);
            let wall = round(&body);
            assert_eq!(wall.len(), 1);
            let base = PI * 64.0 * 15.0 * k * k * k;
            built(
                &format!("slanted rod, scale {k}, frame {index}"),
                Ok(body.clone()),
                base,
                0.0,
                &tol,
                &mut wrong,
            );
            for d in [0.5, 2.0, 6.0, 12.0, -1.0, -3.0, -6.0] {
                let what = format!("slanted rod's wall by {d}, scale {k}, frame {index}");
                let r = 8.0 + d;
                built(
                    &what,
                    moved(&body, &wall, d * k, &tol),
                    PI * r * r * 15.0 * k * k * k,
                    0.0,
                    &tol,
                    &mut wrong,
                );
            }
            // The ellipse reaches the floor where the radius is 15 / tan 30°.
            let limit = (15.0 * 3.0_f64.sqrt() - 8.0) * k;
            for d in [18.5, 30.0] {
                let what = format!("slanted rod's wall by {d}, scale {k}, frame {index}");
                refused(
                    &what,
                    moved(&body, &wall, d * k, &tol),
                    limit,
                    true,
                    &tol,
                    &mut wrong,
                );
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// The rod's slanted top moved along its normal, and the rod shelled open
/// at it: the hollow's top is the ellipse of a rod of the radius less the
/// thickness.
#[test]
fn the_slanted_top_of_a_rod_moves_and_the_rod_is_shelled() {
    let mut wrong = Vec::new();
    for k in SCALES {
        let tol = tolerance(k);
        for (index, frame) in frames(k).iter().enumerate() {
            let body = slanted_rod(frame, k, 8.0, &tol);
            let top = flat(&body, frame.point(0.0, 0.0, 15.0 * k), slant(frame), k);
            assert_eq!(top.len(), 1);
            let cosine = 0.75_f64.sqrt();
            for d in [3.0, 20.0, -5.0] {
                let what = format!("slanted rod's top by {d}, scale {k}, frame {index}");
                built(
                    &what,
                    moved(&body, &top, d * k, &tol),
                    PI * 64.0 * (15.0 + d / cosine) * k * k * k,
                    0.0,
                    &tol,
                    &mut wrong,
                );
            }
            // Down to where the ellipse reaches the floor.
            let limit = (15.0 - 8.0 / 3.0_f64.sqrt()) * cosine * k;
            let what = format!("slanted rod's top by -10, scale {k}, frame {index}");
            refused(
                &what,
                moved(&body, &top, -10.0 * k, &tol),
                limit,
                true,
                &tol,
                &mut wrong,
            );
            for t in [1.0, 3.0] {
                let what = format!("slanted rod shelled {t}, scale {k}, frame {index}");
                let hollow = PI * (8.0 - t) * (8.0 - t) * (15.0 - t);
                built(
                    &what,
                    shell(&body, t * k, &top, &tol).map(|made| made.body),
                    (PI * 64.0 * 15.0 - hollow) * k * k * k,
                    0.0,
                    &tol,
                    &mut wrong,
                );
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// The volume of a cone of base radius `radius` and height `height` below
/// the plane that crosses its axis at `cut` over the base, tilted 25
/// degrees: the cone less the slanted cone over the section, a third of
/// the section's area times the apex's distance from the plane. With `α`
/// the cone's half-angle, `p` that distance and `t₊`, `t₋` the lengths of
/// the two rulings in the plane of the tilt down to the section
/// (`p / cos(α ± 25°)`), the section is the ellipse with half-axes half
/// the distance between those rulings' ends and `√(t₊ t₋) sin α`.
fn slanted_cone_volume(radius: f64, height: f64, cut: f64) -> f64 {
    let tilt = 25.0_f64.to_radians();
    let alpha = (radius / height).patan();
    let p = (height - cut) * tilt.pcos();
    let (plus, minus) = (p / (alpha + tilt).pcos(), p / (alpha - tilt).pcos());
    let (sine, cosine) = (alpha.psin(), alpha.pcos());
    let across = (plus + minus) * sine;
    let along = (plus - minus) * cosine;
    let a = 0.5 * (across * across + along * along).sqrt();
    let b = (plus * minus).sqrt() * sine;
    PI * radius * radius * height / 3.0 - PI * a * b * p / 3.0
}

/// The normal of the cone's cut: 25 degrees off the frame's z.
fn tilt(frame: &Frame) -> Vec3 {
    let angle = 25.0_f64.to_radians();
    frame.vector(angle.psin(), 0.0, angle.pcos())
}

/// A cone of base radius 10 and height 40 cut at 25 degrees through the
/// point 12 up its axis: what lies below the cut.
fn slanted_cone(frame: &Frame, k: f64, tol: &Tolerance) -> Body {
    let cone = primitives::cone(frame, 10.0 * k, 40.0 * k).unwrap();
    below(&cone, frame.point(0.0, 0.0, 12.0 * k), tilt(frame), tol)
}

/// The cone's wall moved by `d` along its normals is the cone whose apex
/// is `d / sin α` higher and whose base is `d / cos α` wider: the section
/// changes its size and its place (random design 20797014: *what fits is
/// above -255.495 mm* of a wall that moves 625 and further); and the
/// cone's slanted top moved.
#[test]
fn the_wall_and_the_top_of_a_cone_cut_at_a_slant_move() {
    let mut wrong = Vec::new();
    for k in SCALES {
        let tol = tolerance(k);
        for (index, frame) in frames(k).iter().enumerate() {
            let body = slanted_cone(frame, k, &tol);
            let wall = round(&body);
            assert_eq!(wall.len(), 1);
            let cube = k * k * k;
            built(
                &format!("slanted cone, scale {k}, frame {index}"),
                Ok(body.clone()),
                slanted_cone_volume(10.0, 40.0, 12.0) * cube,
                0.0,
                &tol,
                &mut wrong,
            );
            let alpha = (10.0_f64 / 40.0).patan();
            for d in [0.4, 1.5, 4.0, -0.5, -2.0, -4.0] {
                let what = format!("slanted cone's wall by {d}, scale {k}, frame {index}");
                let (radius, height) = (10.0 + d / alpha.pcos(), 40.0 + d / alpha.psin());
                built(
                    &what,
                    moved(&body, &wall, d * k, &tol),
                    slanted_cone_volume(radius, height, 12.0) * cube,
                    0.0,
                    &tol,
                    &mut wrong,
                );
            }
            // The apex comes down to the cut: the section shrinks to it.
            let limit = 28.0 * alpha.psin() * k;
            let what = format!("slanted cone's wall by -8, scale {k}, frame {index}");
            refused(
                &what,
                moved(&body, &wall, -8.0 * k, &tol),
                limit,
                false,
                &tol,
                &mut wrong,
            );
            let top = flat(&body, frame.point(0.0, 0.0, 12.0 * k), tilt(frame), k);
            assert_eq!(top.len(), 1);
            for d in [5.0, -3.0] {
                let what = format!("slanted cone's top by {d}, scale {k}, frame {index}");
                let cut = 12.0 + d / 25.0_f64.to_radians().pcos();
                built(
                    &what,
                    moved(&body, &top, d * k, &tol),
                    slanted_cone_volume(10.0, 40.0, cut) * cube,
                    0.0,
                    &tol,
                    &mut wrong,
                );
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// The normal of the ring's cut: equally along the frame's three axes.
fn diagonal(frame: &Frame) -> Vec3 {
    frame.vector(1.0, 1.0, 1.0).normalized().unwrap()
}

/// A ring of radii 5 and 2.5 about the frame's z, cut through its middle
/// by the plane with the normal (1, 1, 1), moved `d` along it: what lies
/// below. The section is two ovals, one round each arm of the tube.
fn cut_ring(frame: &Frame, k: f64, d: f64, tol: &Tolerance) -> Body {
    let ring = primitives::torus(frame, 5.0 * k, 2.5 * k).unwrap();
    let normal = diagonal(frame);
    below(&ring, frame.origin() + normal * (d * k), normal, tol)
}

/// The ring's two cut faces moved together (random design 20788619: *what
/// fits is below 0.0291752 mm* of 5): each body is the ring cut where the
/// plane has moved to. The two ovals meet where the plane touches the
/// ring from inside, at a saddle: where the ring's normal is the plane's
/// on its inner half, `(R − r n) n − r a²` from the middle, with `n` and
/// `a` the parts of the plane's normal across and along the axis, √(2/3)
/// and 1/√3: 1.58249. Past it the two ovals are one curve.
#[test]
fn the_cut_faces_of_a_ring_move_up_to_where_its_two_ovals_meet() {
    let mut wrong = Vec::new();
    let across = (2.0_f64 / 3.0).sqrt();
    let limit = (5.0 - 2.5 * across) * across - 2.5 / 3.0;
    for k in SCALES {
        let tol = tolerance(k);
        for (index, frame) in frames(k).iter().enumerate().take(2) {
            let body = cut_ring(frame, k, 0.0, &tol);
            let cuts = flat(&body, frame.origin(), diagonal(frame), k);
            assert_eq!(cuts.len(), 2);
            for d in [0.05, 0.6, 1.5, -0.6, -1.5] {
                let what = format!("cut ring's faces by {d}, scale {k}, frame {index}");
                let (volume, slack) = another(&cut_ring(frame, k, d, &tol));
                built(
                    &what,
                    moved(&body, &cuts, d * k, &tol),
                    volume,
                    slack,
                    &tol,
                    &mut wrong,
                );
            }
            for d in [1.7, 5.0, -1.7] {
                let what = format!("cut ring's faces by {d}, scale {k}, frame {index}");
                refused(
                    &what,
                    moved(&body, &cuts, d * k, &tol),
                    limit * k,
                    true,
                    &tol,
                    &mut wrong,
                );
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// The rod of radius `radius` cut at a slant, with a flat side at x = 5:
/// its top's edge on the wall is an arc of the ellipse, between the two
/// lines the flat meets the wall in.
fn flat_sided_rod(frame: &Frame, k: f64, radius: f64, tol: &Tolerance) -> Body {
    let body = slanted_rod(frame, k, radius, tol);
    below(&body, frame.point(5.0 * k, 0.0, 0.0), frame.x(), tol)
}

/// The wall of the flat-sided rod moved: the arc of the ellipse grows and
/// shrinks between its two ends. Each body is the rod of the new radius
/// cut by the same two planes. At a radius of 5 the flat side is gone.
#[test]
fn the_wall_of_a_flat_sided_rod_cut_at_a_slant_moves() {
    let mut wrong = Vec::new();
    for k in SCALES {
        let tol = tolerance(k);
        for (index, frame) in frames(k).iter().enumerate() {
            let body = flat_sided_rod(frame, k, 8.0, &tol);
            let wall = round(&body);
            assert_eq!(wall.len(), 1);
            for d in [0.5, 2.0, 6.0, -1.5, -2.5] {
                let what = format!("flat-sided rod's wall by {d}, scale {k}, frame {index}");
                let (volume, slack) = another(&flat_sided_rod(frame, k, 8.0 + d, &tol));
                built(
                    &what,
                    moved(&body, &wall, d * k, &tol),
                    volume,
                    slack,
                    &tol,
                    &mut wrong,
                );
            }
            let what = format!("flat-sided rod's wall by -4, scale {k}, frame {index}");
            refused(
                &what,
                moved(&body, &wall, -4.0 * k, &tol),
                3.0 * k,
                false,
                &tol,
                &mut wrong,
            );
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// A ring of radii 5 and 2.5 about the frame's z, cut by the plane
/// x = 2 + `d` and by the plane z = 1: what lies below both. Each of the
/// two ovals round the tube's arms is cut to an arc by the second plane.
fn twice_cut_ring(frame: &Frame, k: f64, d: f64, tol: &Tolerance) -> Body {
    let ring = primitives::torus(frame, 5.0 * k, 2.5 * k).unwrap();
    let body = below(&ring, frame.point((2.0 + d) * k, 0.0, 0.0), frame.x(), tol);
    below(&body, frame.point(0.0, 0.0, k), frame.z(), tol)
}

/// The two faces at x = 2 of the twice cut ring moved together: each body
/// is the ring cut where the plane has moved to. At x = 2.5, the ring's
/// inner radius, the two ovals meet.
#[test]
fn the_faces_across_the_arms_of_a_twice_cut_ring_move() {
    let mut wrong = Vec::new();
    for k in SCALES {
        let tol = tolerance(k);
        for (index, frame) in frames(k).iter().enumerate().take(2) {
            let body = twice_cut_ring(frame, k, 0.0, &tol);
            let cuts = flat(&body, frame.point(2.0 * k, 0.0, 0.0), frame.x(), k);
            assert_eq!(cuts.len(), 2);
            for d in [0.05, 0.3, 0.45, -0.8, -1.5] {
                let what = format!("twice cut ring's faces by {d}, scale {k}, frame {index}");
                let (volume, slack) = another(&twice_cut_ring(frame, k, d, &tol));
                built(
                    &what,
                    moved(&body, &cuts, d * k, &tol),
                    volume,
                    slack,
                    &tol,
                    &mut wrong,
                );
            }
            for d in [0.6, 2.0] {
                let what = format!("twice cut ring's faces by {d}, scale {k}, frame {index}");
                refused(
                    &what,
                    moved(&body, &cuts, d * k, &tol),
                    0.5 * k,
                    true,
                    &tol,
                    &mut wrong,
                );
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}
