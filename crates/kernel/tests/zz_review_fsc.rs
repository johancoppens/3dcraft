//! Review probes for `check/face-self-cross` (never merged): run the same
//! on the branch's head and on its base, and compared by hand. Nothing
//! here asserts; every probe prints one line starting `REVIEW`.
//!
//! The oracle is the geometry: each hollow's limit is a closed form, a
//! body built short of it has a closed-form volume, and a body built past
//! it (with every face kept) passes through itself.

#![allow(warnings, clippy::all)]
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_geom::Surface;
use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::{BooleanOp, boolean};
use craft3d_kernel::move_face::{Motion, move_faces};
use craft3d_kernel::offset_face::{FaceOffset, offset_faces};
use craft3d_kernel::primitives;
use craft3d_math::{Frame, Tolerance, Vec3};
use craft3d_tess::{SelfCheckParams, body_self_intersections};
use craft3d_topo::{Body, FaceId, check, mass_bound};
use std::f64::consts::PI;

const SCALES: [f64; 4] = [1e-3, 1.0, 1e3, 1e6];

fn tol(k: f64) -> Tolerance {
    Tolerance::new(1e-6 * k, 1e-9).unwrap()
}

/// FNV-1a over the body's debug text: every bit of it.
fn digest(body: &Body) -> u64 {
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    for byte in format!("{body:?}").bytes() {
        hash ^= u64::from(byte);
        hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
    }
    hash
}

/// The world, and a turned frame far from the origin (not the author's).
fn frames(k: f64) -> Vec<(&'static str, Frame)> {
    vec![
        ("world", Frame::WORLD),
        (
            "turned",
            Frame::new(
                Vec3::new(-700.0 * k, 1300.0 * k, -400.0 * k),
                Vec3::new(-0.3, 0.9, 0.4),
                Vec3::new(1.0, 0.5, 0.3),
            )
            .unwrap(),
        ),
    ]
}

/// Valid, the mesh, and the volume against `expected`.
fn judged(body: &Body, expected: f64, t: &Tolerance) -> String {
    let valid = check(body, t).is_empty();
    let crosses =
        body_self_intersections(body, &SelfCheckParams::new(t.linear)).is_ok_and(|c| !c.is_clean());
    match mass_bound(body) {
        Ok((m, bound)) => {
            let allowed = bound.volume + 2.0 * t.linear * m.area + 1e-9 * expected.abs();
            let right = (m.volume - expected).abs() <= allowed;
            format!(
                "valid {valid}, mesh crosses {crosses}, volume {} for {expected}: {}",
                m.volume,
                if right { "right" } else { "VOLUME WRONG" }
            )
        }
        Err(e) => format!("valid {valid}, mesh crosses {crosses}, no measure: {e:?}"),
    }
}

/// `a` less `b`, or `None` with the reason printed.
fn less(what: &str, a: &Body, b: &Body, t: &Tolerance) -> Option<Body> {
    match boolean(a, b, BooleanOp::Subtract, t) {
        Ok(made) => Some(made.body),
        Err(e) => {
            println!("REVIEW {what}: the body could not be made: {e}");
            None
        }
    }
}

/// The flat faces through `p` (scale `k`, in `frame`) with their normal
/// along `normal`, either way.
fn flats(body: &Body, frame: &Frame, k: f64, p: [f64; 3], normal: Vec3) -> Vec<FaceId> {
    let point = frame.point(p[0] * k, p[1] * k, p[2] * k);
    (0..body.faces.len() as u32)
        .map(FaceId)
        .filter(|f| match body.face(*f).map(|face| &face.surface) {
            Some(Surface::Plane(plane)) => {
                let n = plane.frame().z();
                n.cross(normal).length() < 1e-9
                    && (point - plane.frame().origin()).dot(n).abs() < 1e-7 * k
            }
            _ => false,
        })
        .collect()
}

/// `faces` moved along `frame`'s z by `by` (scale 1), or offset inward
/// by it.
fn raised(
    body: &Body,
    faces: &[FaceId],
    frame: &Frame,
    k: f64,
    by: f64,
    as_move: bool,
    t: &Tolerance,
) -> Result<Body, KernelError> {
    if as_move {
        let motion = Motion {
            translate: frame.z() * (by * k),
            pivot: frame.origin(),
            axis: frame.z(),
            angle: 0.0,
        };
        move_faces(body, faces, &motion, t).map(|m| m.body)
    } else {
        let offsets: Vec<FaceOffset> = faces
            .iter()
            .map(|&face| FaceOffset {
                face,
                distance: -by * k,
            })
            .collect();
        offset_faces(body, &offsets, t).map(|m| m.body)
    }
}

fn reason_of(error: &KernelError) -> String {
    match error {
        KernelError::FaceOpTooFar {
            reason,
            value,
            largest,
            ..
        } => format!("too far {value}, largest {largest}: {reason}"),
        other => format!("{other}"),
    }
}

/// One probe: a body raised by `by` (scale 1) whose limit is `limit`;
/// short of it the body must have `volume(by)` (scale 1).
#[allow(clippy::too_many_arguments)]
fn probe(
    what: &str,
    body: &Body,
    faces: &[FaceId],
    frame: &Frame,
    k: f64,
    by: f64,
    limit: f64,
    as_move: bool,
    volume: &dyn Fn(f64) -> f64,
    t: &Tolerance,
) {
    let way = if as_move { "move" } else { "offset" };
    let off = (by - limit) / 1e-6;
    let head =
        format!("REVIEW {what} k {k:e} {way} by {by} ({off:+.3} tol from the limit {limit})");
    match raised(body, faces, frame, k, by, as_move, t) {
        Ok(made) => {
            let side = if by > limit + 2e-6 {
                "PAST THE LIMIT: BUILT"
            } else if by > limit - 2e-6 {
                "in the band: built"
            } else {
                "short: built"
            };
            println!(
                "{head}: {side} {:016x}; {}",
                digest(&made),
                judged(&made, volume(by.min(limit)) * k * k * k, t)
            );
        }
        Err(error) => {
            let mut line = format!("{head}: refused: {}", reason_of(&error));
            // What fits, held to the limit, and built there.
            if let KernelError::FaceOpTooFar { largest, .. } = &error {
                let fits = *largest / k;
                line.push_str(&format!(
                    "; what fits {:+.3} tol from the limit",
                    (fits - limit) / 1e-6
                ));
                if fits > limit + 2e-6 {
                    line.push_str(" (SAID PAST THE LIMIT)");
                }
                for at in [fits, fits - 2e-6] {
                    match raised(body, faces, frame, k, at, as_move, t) {
                        Ok(made) => line.push_str(&format!(
                            "; at {at}: built, {}",
                            judged(&made, volume(at.min(limit)) * k * k * k, t)
                        )),
                        Err(e) => line.push_str(&format!("; at {at}: refused: {}", reason_of(&e))),
                    }
                }
            }
            println!("{line}");
        }
    }
}

/// The raises past, in, and short of the limit, at scale 1: the depths
/// of the brief past it, the tolerance band, and short of it.
fn raises(limit: f64) -> Vec<f64> {
    let t = 1e-6;
    let mut out: Vec<f64> = [0.002, 0.005, 0.01, 0.1, 1.0]
        .iter()
        .map(|d| limit + d)
        .collect();
    out.extend(
        [-2.5, -1.5, -0.5, 0.0, 0.5, 1.5, 3.0]
            .iter()
            .map(|c| limit + c * t),
    );
    out.extend([-10.0 * t, -0.002, -0.5].iter().map(|d| limit + d));
    out
}

/// A block 40 x 30 x 20 less a ball of radius 6 about (20, 15, 23), the
/// ball's frame turned so that the dimple's lowest point (17 up) lies on
/// its equator, not at a pole.
fn dimpled(frame: &Frame, k: f64, t: &Tolerance) -> Option<Body> {
    let block = primitives::block(frame, 40.0 * k, 30.0 * k, 20.0 * k).unwrap();
    let centre = Frame::new(
        frame.point(20.0 * k, 15.0 * k, 23.0 * k),
        frame.x(),
        frame.y(),
    )
    .unwrap();
    let ball = primitives::sphere(&centre, 6.0 * k).unwrap();
    less("dimple", &block, &ball, t)
}

#[test]
fn review_the_dimple_at_depths_scales_and_frames() {
    // The cap of height 3 of a ball of radius 6.
    let cap = PI * 9.0 * (18.0 - 3.0) / 3.0;
    let volume = |h: f64| 1200.0 * (20.0 - h) - cap;
    for k in SCALES {
        let t = tol(k);
        for (name, frame) in frames(k) {
            let Some(body) = dimpled(&frame, k, &t) else {
                continue;
            };
            let bottom = flats(&body, &frame, k, [20.0, 15.0, 0.0], frame.z());
            println!("REVIEW dimple {name} k {k:e}: bottom {bottom:?}");
            for as_move in [false, true] {
                for by in raises(17.0) {
                    probe(
                        &format!("dimple {name}"),
                        &body,
                        &bottom,
                        &frame,
                        k,
                        by,
                        17.0,
                        as_move,
                        &volume,
                        &t,
                    );
                }
            }
        }
    }
}

/// A block 40 x 30 x 20 with a through hole A of radius 3 along y about
/// x 15, z 10, and a closed cavity B of radius 3 along y about x 25, z 10,
/// from y 5 to 25, each with its seam on the side away from the other.
/// A's wall grown by g (an offset of -g) meets B's at g = 4, along a line
/// inside both faces: a cylinder into a cylinder, no vertex in the way.
#[test]
fn review_a_hole_grown_into_a_cavity_beside_it() {
    let volume = |g: f64| 24000.0 - PI * (3.0 + g) * (3.0 + g) * 30.0 - PI * 9.0 * 20.0;
    for k in [1e-3, 1.0, 1e6] {
        let t = tol(k);
        for (name, frame) in frames(k) {
            let block = primitives::block(&frame, 40.0 * k, 30.0 * k, 20.0 * k).unwrap();
            let a = Frame::new(
                frame.point(15.0 * k, -1.0 * k, 10.0 * k),
                frame.y(),
                frame.x() * -1.0,
            )
            .unwrap();
            let hole = primitives::cylinder(&a, 3.0 * k, 32.0 * k).unwrap();
            let b = Frame::new(
                frame.point(25.0 * k, 5.0 * k, 10.0 * k),
                frame.y(),
                frame.x(),
            )
            .unwrap();
            let cavity = primitives::cylinder(&b, 3.0 * k, 20.0 * k).unwrap();
            let Some(once) = less("holes", &block, &hole, &t) else {
                continue;
            };
            let Some(body) = less("holes", &once, &cavity, &t) else {
                continue;
            };
            let axis_point = frame.point(15.0 * k, 0.0, 10.0 * k);
            let walls: Vec<FaceId> = (0..body.faces.len() as u32)
                .map(FaceId)
                .filter(|f| match body.face(*f).map(|face| &face.surface) {
                    Some(Surface::Cylinder(c)) => {
                        (c.radius() - 3.0 * k).abs() < 1e-9 * k
                            && (c.frame().origin() - axis_point).cross(frame.y()).length()
                                < 1e-7 * k
                    }
                    _ => false,
                })
                .collect();
            println!("REVIEW holes {name} k {k:e}: A's wall {walls:?}");
            let offsets = |g: f64| -> Vec<FaceOffset> {
                walls
                    .iter()
                    .map(|&face| FaceOffset {
                        face,
                        distance: -g * k,
                    })
                    .collect()
            };
            let mut gs = raises(4.0);
            gs.extend([3.0, -1.0]);
            for g in gs {
                let off = (g - 4.0) / 1e-6;
                let head = format!(
                    "REVIEW holes {name} k {k:e} grown by {g} ({off:+.3} tol from the limit 4)"
                );
                match offset_faces(&body, &offsets(g), &t) {
                    Ok(made) => {
                        let side = if g > 4.0 + 2e-6 {
                            "PAST THE LIMIT: BUILT"
                        } else if g > 4.0 - 2e-6 {
                            "in the band: built"
                        } else {
                            "short: built"
                        };
                        println!(
                            "{head}: {side} {:016x}; {}",
                            digest(&made.body),
                            judged(&made.body, volume(g.min(4.0)) * k * k * k, &t)
                        );
                    }
                    Err(error) => {
                        let mut line = format!("{head}: refused: {}", reason_of(&error));
                        if let KernelError::FaceOpTooFar { largest, .. } = &error {
                            let fits = *largest / k;
                            line.push_str(&format!(
                                "; what fits {:+.3} tol from the limit",
                                (fits - 4.0) / 1e-6
                            ));
                            match offset_faces(&body, &offsets(fits), &t) {
                                Ok(made) => line.push_str(&format!(
                                    "; at {fits}: built, {}",
                                    judged(&made.body, volume(fits.min(4.0)) * k * k * k, &t)
                                )),
                                Err(e) => line
                                    .push_str(&format!("; at {fits}: refused: {}", reason_of(&e))),
                            }
                        }
                        println!("{line}");
                    }
                }
            }
        }
    }
}

/// A block 40 x 30 x 20 with a closed spherical cavity of radius 4 about
/// (20, 15, 8), its frame turned so that its lowest point (4 up) is no
/// pole and lies off its seam: the bottom raised into it.
#[test]
fn review_the_bottom_raised_into_a_ball_shaped_cavity() {
    let volume = |h: f64| 1200.0 * (20.0 - h) - 4.0 / 3.0 * PI * 64.0;
    for k in [1e-3, 1.0, 1e6] {
        let t = tol(k);
        for (name, frame) in frames(k) {
            let block = primitives::block(&frame, 40.0 * k, 30.0 * k, 20.0 * k).unwrap();
            let centre = Frame::new(
                frame.point(20.0 * k, 15.0 * k, 8.0 * k),
                frame.x(),
                frame.z(),
            )
            .unwrap();
            let ball = primitives::sphere(&centre, 4.0 * k).unwrap();
            let Some(body) = less("cavity", &block, &ball, &t) else {
                continue;
            };
            let bottom = flats(&body, &frame, k, [20.0, 15.0, 0.0], frame.z());
            println!(
                "REVIEW cavity {name} k {k:e}: bottom {bottom:?}, {} faces",
                body.faces.len()
            );
            for as_move in [false, true] {
                for by in raises(4.0) {
                    probe(
                        &format!("cavity {name}"),
                        &body,
                        &bottom,
                        &frame,
                        k,
                        by,
                        4.0,
                        as_move,
                        &volume,
                        &t,
                    );
                }
            }
        }
    }
}

/// Two channels that cross: one along x in the top (y 16 to 18, from 15
/// up), one along y in the bottom (x from `x0` to `x0 + 2`, up to 5). The
/// bottom channel's ceiling raised by 10 lies in the plane of the top
/// channel's floor, the two over each other in a square 2 x 2: no
/// thickness between them. With `x0` 22 no place of either face's boundary
/// that `lying` asks at (the ends and quarters of each edge) lies inside
/// the other; with `x0` 19 one does (x 20 on the top floor's edge).
#[test]
fn review_two_channels_whose_floors_meet_in_one_plane() {
    let t1 = 1e-6;
    for x0 in [22.0, 19.0] {
        for k in [1.0, 1e3] {
            let t = tol(k);
            for (name, frame) in frames(k) {
                let block = primitives::block(&frame, 40.0 * k, 30.0 * k, 20.0 * k).unwrap();
                let top = primitives::block(
                    &Frame::new(
                        frame.point(-1.0 * k, 16.0 * k, 15.0 * k),
                        frame.z(),
                        frame.x(),
                    )
                    .unwrap(),
                    42.0 * k,
                    2.0 * k,
                    6.0 * k,
                )
                .unwrap();
                let under = primitives::block(
                    &Frame::new(
                        frame.point(x0 * k, -1.0 * k, -1.0 * k),
                        frame.z(),
                        frame.x(),
                    )
                    .unwrap(),
                    2.0 * k,
                    32.0 * k,
                    6.0 * k,
                )
                .unwrap();
                let Some(once) = less("channels", &block, &top, &t) else {
                    continue;
                };
                let Some(body) = less("channels", &once, &under, &t) else {
                    continue;
                };
                let ceiling = flats(&body, &frame, k, [x0 + 1.0, 15.0, 5.0], frame.z());
                println!(
                    "REVIEW channels x0 {x0} {name} k {k:e}: ceiling {ceiling:?}, {} faces",
                    body.faces.len()
                );
                let volume = |m: f64| 24000.0 - 400.0 - 60.0 * (5.0 + m);
                for as_move in [false, true] {
                    let mut ms: Vec<f64> = [-10.0, -2.5, -1.5, -0.5, 0.0, 0.5, 1.5, 3.0, 10.0]
                        .iter()
                        .map(|c| 10.0 + c * t1)
                        .collect();
                    ms.extend([10.002, 10.1]);
                    for m in ms {
                        let way = if as_move { "move" } else { "offset" };
                        let head = format!(
                            "REVIEW channels x0 {x0} {name} k {k:e} {way} by {m} ({:+.3} tol from the touch)",
                            (m - 10.0) / t1
                        );
                        match raised(&body, &ceiling, &frame, k, m, as_move, &t) {
                            Ok(made) => {
                                // Faces in the plane 15 up, of either
                                // sense: both senses there is a touch.
                                let at15 =
                                    flats(&made, &frame, k, [x0 + 1.0, 17.0, 15.0], frame.z());
                                let senses: Vec<bool> = at15
                                    .iter()
                                    .filter_map(|f| made.face(*f))
                                    .filter_map(|face| match &face.surface {
                                        Surface::Plane(p) => {
                                            let up = p.frame().z().dot(frame.z()) > 0.0;
                                            Some(up != face.reversed)
                                        }
                                        _ => None,
                                    })
                                    .collect();
                                let touch = senses.iter().any(|s| *s) && senses.iter().any(|s| !*s);
                                println!(
                                    "{head}: built {:016x}; faces at 15 {at15:?} outward up {senses:?}{}; {}",
                                    digest(&made),
                                    if touch {
                                        " TWO FACES OVER EACH OTHER"
                                    } else {
                                        ""
                                    },
                                    judged(&made, volume(m.min(10.0)) * k * k * k, &t)
                                );
                            }
                            Err(error) => println!("{head}: refused: {}", reason_of(&error)),
                        }
                    }
                }
            }
        }
    }
}
