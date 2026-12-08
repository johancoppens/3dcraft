//! A whole torus but for holes, one of which runs past the end of a
//! parameter's range and on round the circle, over the place of another
//! hole (random design 307, 2026-12-08).
//!
//! The tessellator opens such a face along a circle of each parameter that
//! no hole reaches (`face.rs`, `clear_of`). In the design a union left the
//! torus with a dent of an extrusion whose loop spans 351° of the tube,
//! from 183° on round past 360° to 174°, and the small hole of a rod at
//! 32° to 55°, under that loop's far end. The gap was counted from the end
//! of the small hole, as though the long loop ended at 360°: the seam ran
//! at 119° through the dent's loop, and the face could not be meshed ("its
//! loops do not bound a region: the boundary crosses itself in parameter
//! space"), at any tolerance; so the body could not be checked for
//! self-intersection, exported nor drawn. The mirror image of the union
//! (which turns the tube's parameter round, so the small hole lay after
//! the loop's start) had been meshed.
//!
//! The bodies here are whole solid tori cut into the face with the holes
//! and the patches that fill them, rectangles of the torus's parameters
//! bounded by arcs of its parallels and meridians, built by hand: their
//! volume is the torus's, `2π² R r²`, and each patch's area is
//! `r (u₁ − u₀) (R (v₁ − v₀) + r (sin v₁ − sin v₀))` (oracle 4 of
//! docs/testing.md). Held at scales 1e-3, 1 and 1e3, in the world frame
//! and a turned one, as built and mirrored.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_geom::{Circle, Curve3, Surface, Torus};
use craft3d_math::Portable;
use craft3d_math::{Frame, Tolerance, Transform, Vec3};
use craft3d_tess::{SelfCheckParams, TessParams, body_self_intersections, tessellate_body};
use craft3d_topo::{Body, BodyKind, Coedge, check, mass_properties};
use std::f64::consts::PI;

fn params(tolerance: f64) -> TessParams {
    TessParams {
        chordal_tolerance: tolerance,
        ..TessParams::default()
    }
}

/// A rectangle of the torus's parameters, in degrees: `u` around the
/// axis, `v` around the tube (0 on the outer equator), each from the first
/// value up to the second, less than a turn on.
#[derive(Clone, Copy)]
struct Patch {
    u: (f64, f64),
    v: (f64, f64),
}

struct Solid {
    name: String,
    body: Body,
    volume: f64,
    area: f64,
}

/// The solid torus of radii `major` and `minor` about the z axis of
/// `frame`, as one face with a hole for each patch and a face for each
/// patch.
fn holed_torus(frame: &Frame, major: f64, minor: f64, patches: &[Patch], name: &str) -> Solid {
    let (c, x, y, z) = (frame.origin(), frame.x(), frame.y(), frame.z());
    let out = |u: f64| x * u.pcos() + y * u.psin();
    let along = |u: f64| y * u.pcos() - x * u.psin();
    let at = |u: f64, v: f64| c + out(u) * (major + minor * v.pcos()) + z * (minor * v.psin());
    let mut body = Body::new(BodyKind::Solid);
    let mut holes = Vec::new();
    let mut faces = Vec::new();
    let mut area = 0.0;
    for patch in patches {
        let (u0, u1) = (patch.u.0.to_radians(), patch.u.1.to_radians());
        let (v0, v1) = (patch.v.0.to_radians(), patch.v.1.to_radians());
        // The arc of the parallel at `v` from `u0` to `u1`, its angle 0
        // at `u0`; the arc of the meridian at `u` from `v0` to `v1`.
        let parallel = |v: f64| {
            let centre = c + z * (minor * v.psin());
            let frame = Frame::new(centre, z, out(u0)).unwrap();
            Curve3::Circle(Circle::new(frame, major + minor * v.pcos()).unwrap())
        };
        let meridian = |u: f64| {
            let start = out(u) * v0.pcos() + z * v0.psin();
            let frame = Frame::new(c + out(u) * major, -along(u), start).unwrap();
            Curve3::Circle(Circle::new(frame, minor).unwrap())
        };
        let corners = [
            body.add_vertex(at(u0, v0)),
            body.add_vertex(at(u1, v0)),
            body.add_vertex(at(u1, v1)),
            body.add_vertex(at(u0, v1)),
        ];
        let bottom = body.add_edge(parallel(v0), (0.0, u1 - u0), corners[0], corners[1]);
        let top = body.add_edge(parallel(v1), (0.0, u1 - u0), corners[3], corners[2]);
        let left = body.add_edge(meridian(u0), (0.0, v1 - v0), corners[0], corners[3]);
        let right = body.add_edge(meridian(u1), (0.0, v1 - v0), corners[1], corners[2]);
        let use_of = |edge, reversed| Coedge { edge, reversed };
        // The patch runs counter-clockwise in (u, v), the surface's
        // normal (∂u × ∂v, out of the tube) its outside; its hole in the
        // rest the other way round.
        let fill = body.add_loop(vec![
            use_of(bottom, false),
            use_of(right, false),
            use_of(top, true),
            use_of(left, true),
        ]);
        holes.push(body.add_loop(vec![
            use_of(left, false),
            use_of(top, false),
            use_of(right, true),
            use_of(bottom, true),
        ]));
        let torus = Torus::new(*frame, major, minor).unwrap();
        faces.push(body.add_face(Surface::Torus(torus), false, vec![fill]));
        area += minor * (u1 - u0) * (major * (v1 - v0) + minor * (v1.psin() - v0.psin()));
    }
    let torus = Torus::new(*frame, major, minor).unwrap();
    let rest = body.add_face(Surface::Torus(torus), false, holes);
    faces.insert(0, rest);
    body.add_shell(faces);
    let whole = 4.0 * PI * PI * major * minor;
    assert!(
        area < whole,
        "{name}: the patches overlap or cover the torus"
    );
    Solid {
        name: name.to_string(),
        body,
        volume: 2.0 * PI * PI * major * minor * minor,
        area: whole,
    }
}

fn frames(scale: f64) -> [Frame; 2] {
    [
        Frame::WORLD,
        Frame::new(
            Vec3::new(1.0, -2.0, 0.5) * scale,
            Vec3::new(0.3, -0.4, 1.0),
            Vec3::new(1.0, 0.2, 0.0),
        )
        .unwrap(),
    ]
}

/// The holes, as the design had them and as they could be.
fn layouts() -> Vec<(&'static str, Vec<Patch>)> {
    let dent = Patch {
        u: (30.0, 90.0),
        v: (200.0, 530.0),
    };
    vec![
        // As in the design: a long hole from 200° round past 360° to 170°
        // of the tube, and a small one at 30° to 55°, under its far end.
        // The seam was put at 127.5°, through the long hole.
        (
            "a small hole under the far end of a long one",
            vec![
                dent,
                Patch {
                    u: (190.0, 200.0),
                    v: (30.0, 55.0),
                },
            ],
        ),
        // The same around the axis: the seam was put at u = 127.5°.
        (
            "the same around the axis",
            vec![
                Patch {
                    u: (200.0, 530.0),
                    v: (30.0, 90.0),
                },
                Patch {
                    u: (30.0, 55.0),
                    v: (190.0, 200.0),
                },
            ],
        ),
        // Two small holes under the far end: the widest gap between them
        // and the long hole's start (120° to 200°) was taken.
        (
            "two small holes under the far end of a long one",
            vec![
                dent,
                Patch {
                    u: (190.0, 200.0),
                    v: (30.0, 55.0),
                },
                Patch {
                    u: (250.0, 270.0),
                    v: (100.0, 120.0),
                },
            ],
        ),
        // What was meshed before: the small hole after the long one's
        // start, as in the mirror image of the design.
        (
            "a small hole after the start of a long one",
            vec![
                Patch {
                    u: (30.0, 90.0),
                    v: (190.0, 520.0),
                },
                Patch {
                    u: (190.0, 200.0),
                    v: (305.0, 330.0),
                },
            ],
        ),
    ]
}

/// Every layout in `frame` at `scale`, as built and mirrored in a plane
/// through the torus's axis and in one across it.
fn solids(frame: &Frame, scale: f64) -> Vec<Solid> {
    let (major, minor) = (12.5 * scale, 5.0 * scale);
    let mirrors = [
        ("mirrored across its axis", frame.x()),
        ("mirrored along its axis", frame.z()),
    ];
    let mut all = Vec::new();
    for (name, patches) in layouts() {
        let solid = holed_torus(frame, major, minor, &patches, name);
        for (how, normal) in mirrors {
            let mirror = Transform::mirror(frame.origin(), normal).unwrap();
            all.push(Solid {
                name: format!("{name}, {how}"),
                body: solid.body.transformed(&mirror).unwrap(),
                volume: solid.volume,
                area: solid.area,
            });
        }
        all.push(solid);
    }
    all
}

#[test]
fn the_bodies_are_valid_and_their_closed_forms_are_theirs() {
    for scale in [1e-3, 1.0, 1e3] {
        let tolerance = Tolerance::new(1e-6 * scale, 1e-9).unwrap();
        for frame in frames(scale) {
            for solid in solids(&frame, scale) {
                let what = format!("{} at scale {scale}", solid.name);
                assert_eq!(check(&solid.body, &tolerance), vec![], "{what}");
                let mass = mass_properties(&solid.body).unwrap();
                assert!(
                    (mass.volume - solid.volume).abs() <= 1e-9 * solid.volume,
                    "{what}: volume {} vs {}",
                    mass.volume,
                    solid.volume
                );
                assert!(
                    (mass.area - solid.area).abs() <= 1e-9 * solid.area,
                    "{what}: area {} vs {}",
                    mass.area,
                    solid.area
                );
            }
        }
    }
}

#[test]
fn the_face_with_the_holes_is_meshed_closed_outward_and_within_tolerance() {
    for scale in [1e-3, 1.0, 1e3] {
        for frame in frames(scale) {
            for solid in solids(&frame, scale) {
                for rel in [1e-1, 2e-2, 4e-3] {
                    let tolerance = rel * scale;
                    let what = format!("{} at scale {scale}, tolerance {rel}", solid.name);
                    let mesh = match tessellate_body(&solid.body, &params(tolerance)) {
                        Ok(mesh) => mesh,
                        Err(e) => panic!("{what}: {e}"),
                    };
                    let welded = mesh.weld().unwrap();
                    assert!(welded.is_closed(), "{what}: not a closed manifold");
                    for (t, &face) in mesh.face_ids.iter().enumerate() {
                        let face = &solid.body.faces[face as usize];
                        let [a, b, c] = mesh.corners(t).unwrap();
                        let centroid = (a + b + c) * (1.0 / 3.0);
                        let (u, v) = face.surface.project(centroid).unwrap();
                        let off = face.surface.eval(u, v).distance(centroid);
                        assert!(
                            off <= tolerance * (1.0 + 1e-9),
                            "{what}: centroid {off:e} from the surface"
                        );
                        let outward = face.surface.normal(u, v).unwrap()
                            * if face.reversed { -1.0 } else { 1.0 };
                        assert!(
                            (b - a).cross(c - a).dot(outward) > 0.0,
                            "{what}: triangle {t} faces inward"
                        );
                    }
                    // Within `tolerance` of the surface everywhere, so the
                    // volume is off by at most area × tolerance.
                    let volume = welded.volume();
                    assert!(
                        (volume - solid.volume).abs() <= solid.area * tolerance,
                        "{what}: volume {volume} vs {}",
                        solid.volume
                    );
                }
            }
        }
    }
}

#[test]
fn the_bodies_are_searched_for_self_intersection_and_found_clean() {
    // What the random design's check could not do: its search meshes the
    // body first.
    for scale in [1e-3, 1.0, 1e3] {
        for frame in frames(scale) {
            for solid in solids(&frame, scale) {
                let what = format!("{} at scale {scale}", solid.name);
                let params = SelfCheckParams::new(1e-6 * scale);
                match body_self_intersections(&solid.body, &params) {
                    Ok(found) => assert!(found.is_clean(), "{what}: {found}"),
                    Err(e) => panic!("{what}: {e}"),
                }
            }
        }
    }
}

#[test]
fn the_volume_converges_to_the_torus() {
    for solid in solids(&frames(1.0)[1], 1.0) {
        let mut previous = f64::INFINITY;
        for tolerance in [1e-1, 1e-2, 1e-3] {
            let mesh = tessellate_body(&solid.body, &params(tolerance)).unwrap();
            let error = (mesh.weld().unwrap().volume() - solid.volume).abs() / solid.volume;
            assert!(
                error <= previous,
                "{}: {error:e} after {previous:e}",
                solid.name
            );
            previous = error;
        }
        // At a chord of 1e-3 the mesh is within 1e-3 of the surface: off
        // by at most its area times that, about 4e-4 of the volume.
        let bound = solid.area * 1e-3 / solid.volume;
        assert!(
            previous <= bound,
            "{}: {previous:e} > {bound:e}",
            solid.name
        );
    }
}
