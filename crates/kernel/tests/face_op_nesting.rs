//! A ring between two faces that move past each other (the random designs
//! of 2026-11-30, docs/design/face-operations.md › *A ring whose outline
//! and hole change places*): the rim of a cup shelled again, of a tube
//! shelled, of a tube one wall of which is offset through the other. The
//! rim's outline and its hole are parallel curves: they change places
//! without ever crossing, so only the checker saw it, and the operation
//! handed its verdict on as the kernel's own invalid body. It is too far
//! now, with what fits, which is known in closed form: half the wall where
//! both faces move, the wall where one does. Short of it the body is built
//! and held to its closed form; at three scales, upright and turned off
//! every axis.
//!
//! And what delete face handed on the same way: half a ring whose side is
//! deleted (its two ends are discs side by side in one plane), and a face
//! that joins two parts of a body, each of which would close on its own.

// Test code: a failure in a helper is a failed test.
#![allow(clippy::unwrap_used, clippy::panic, clippy::indexing_slicing)]

mod boolean_common;

use boolean_common::{SCALES, boxed, mass, ring, rod, solve, tolerance};
use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::BooleanOp;
use craft3d_kernel::delete_face::delete_faces;
use craft3d_kernel::offset_face::{FaceOffset, offset_faces};
use craft3d_kernel::profile::{Curve2, SketchCurve, detect_profiles};
use craft3d_kernel::revolve::revolve;
use craft3d_kernel::shell::shell;
use craft3d_math::{Frame, Transform, Vec3};
use craft3d_tess::{SelfCheckParams, TessParams, body_self_intersections, tessellate_body};
use craft3d_topo::{Body, FaceId, check};
use std::f64::consts::PI;

/// What the refusal of a ring whose loops changed places begins with.
const NESTING: &str = "the outline of the face and a hole in it would change places";

/// What delete face says of a strip whose neighbours meet in no curve.
const NO_COLLAPSE: &str =
    "the faces beside it, continued, do not meet where it was in a line or a circle";

/// What delete face says of faces whose holes, filled, would leave the
/// faces round them in pieces.
const APART: &str = "with the holes it leaves filled, the faces round it would fall into pieces";

fn at(k: f64, p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0] * k, p[1] * k, p[2] * k)
}

/// The face on a surface of `kind` nearest `target`.
fn face_at(body: &Body, kind: &str, target: Vec3) -> FaceId {
    let (index, _) = body
        .faces
        .iter()
        .enumerate()
        .filter(|(_, face)| face.surface.kind() == kind)
        .map(|(i, face)| {
            let (u, v) = face.surface.project(target).unwrap();
            (i, face.surface.eval(u, v).distance(target))
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap();
    FaceId(index as u32)
}

/// The turn every case is also built in: off every axis.
fn turn() -> Transform {
    Transform::rotation(Vec3::new(0.4, -1.0, 0.7), 1.1).unwrap()
}

/// `body` upright and turned: the faces keep their numbers.
fn frames(body: &Body) -> [(Body, &'static str); 2] {
    [
        (body.clone(), "upright"),
        (body.transformed(&turn()).unwrap(), "turned"),
    ]
}

/// What a document asks of a body before it hands it on: valid, meshed
/// watertight with the volume it encloses, and clear of itself on the mesh
/// of the self-check.
#[track_caller]
fn sound(body: &Body, k: f64, what: &str) {
    let tol = tolerance(k);
    assert_eq!(check(body, &tol), [], "{what}");
    let exact = mass(body);
    let params = TessParams {
        chordal_tolerance: 0.01 * k,
        ..TessParams::default()
    };
    let mesh = tessellate_body(body, &params).unwrap_or_else(|e| panic!("{what}: {e}"));
    let welded = mesh.weld().unwrap_or_else(|e| panic!("{what}: {e:?}"));
    assert!(welded.is_closed(), "{what}: the mesh is not watertight");
    assert!(
        (welded.volume() - exact.volume).abs() <= exact.area * 0.01 * k,
        "{what}: mesh volume {} against {}",
        welded.volume(),
        exact.volume
    );
    let found = body_self_intersections(body, &SelfCheckParams::new(tol.linear))
        .unwrap_or_else(|e| panic!("{what}: the self-check cannot mesh it: {e}"));
    assert!(
        found.crossings.is_empty() && found.certain_crossings == 0,
        "{what}: {} crossings",
        found.crossings.len()
    );
}

/// `got` against `want` (at scale 1, for scale `k`): to 1e-9, or within
/// the tolerance over the area where the body is turned.
#[track_caller]
fn assert_volume(got: &Body, want: f64, k: f64, what: &str) {
    let m = mass(got);
    let want = want * k * k * k;
    let slack = (1e-9 * want).max(tolerance(k).linear * m.area);
    assert!(
        (m.volume - want).abs() <= slack,
        "{what}: volume {} against {want} (off {:e}, slack {slack:e})",
        m.volume,
        m.volume - want
    );
}

/// Too far for the ring `rim`, with what fits just below `limit` (at
/// scale 1).
#[track_caller]
fn assert_ring_too_far(error: &KernelError, rim: FaceId, limit: f64, k: f64, what: &str) {
    match error {
        KernelError::FaceOpTooFar {
            reason,
            faces,
            largest,
            ..
        } => {
            assert!(reason.starts_with(NESTING), "{what}: {error}");
            assert_eq!(faces.first(), Some(&rim), "{what}: {error}");
            // The rim and the two faces across its loops.
            assert!(faces.len() >= 3, "{what}: {error}");
            assert!(
                *largest > 0.999 * limit * k && *largest <= limit * k * (1.0 + 1e-9),
                "{what}: the largest that fits is {largest}, for {}",
                limit * k
            );
        }
        other => panic!("{what}: {other}"),
    }
}

/// A block 10 × 8 × 6 shelled 1, open at its top: a cup whose walls and
/// floor are 1 thick; and its rim, what is left of the top.
fn cup(k: f64) -> (Body, FaceId) {
    let block = boxed(k, [0.0, 0.0, 0.0], [10.0, 8.0, 6.0]);
    let top = face_at(&block, "plane", at(k, [5.0, 4.0, 6.0]));
    let made = shell(&block, k, &[top], &tolerance(k)).unwrap().body;
    assert_volume(&made, 480.0 - 8.0 * 6.0 * 5.0, k, "the cup");
    let rim = face_at(&made, "plane", at(k, [0.5, 4.0, 6.0]));
    (made, rim)
}

/// A rod of radius 7.5 and height 7.5 shelled 2.5, open at both ends: a
/// tube whose wall is 2.5 thick, from radius 5 to 7.5.
fn tube(k: f64) -> Body {
    let body = rod(k, [0.0, 0.0, 0.0], 7.5, 7.5);
    let lid = face_at(&body, "plane", at(k, [0.0, 0.0, 7.5]));
    let floor = face_at(&body, "plane", at(k, [0.0, 0.0, 0.0]));
    let made = shell(&body, 2.5 * k, &[lid, floor], &tolerance(k))
        .unwrap()
        .body;
    assert_eq!(made.faces.len(), 4);
    assert_volume(&made, PI * (56.25 - 25.0) * 7.5, k, "the tube");
    made
}

/// The cup shelled again, open at its rim: the hollow lies in the walls
/// and under the floor, between the outside moved in and the cup's inside
/// moved out, and comes out through the rim. Each wall is 1 thick, so half
/// of that is all there is: from 0.5 on the rim's outline and its hole
/// have changed places.
#[test]
fn a_cup_shelled_again_is_too_far_from_half_its_wall() {
    for k in SCALES {
        let (upright, rim) = cup(k);
        for (body, frame) in frames(&upright) {
            for t in [0.2, 0.3, 0.45] {
                let what = format!("the cup shelled {t} at scale {k}, {frame}");
                let made = shell(&body, t * k, &[rim], &tolerance(k))
                    .unwrap_or_else(|e| panic!("{what}: {e}"))
                    .body;
                sound(&made, k, &what);
                // The cup less what of the hollow lies in it: the outside
                // moved in, up to the rim, less the inside moved out.
                let hollow = (10.0 - 2.0 * t) * (8.0 - 2.0 * t) * (6.0 - t)
                    - (8.0 + 2.0 * t) * (6.0 + 2.0 * t) * (5.0 + t);
                assert_volume(&made, 240.0 - hollow, k, &what);
            }
            for t in [0.75, 1.0, 2.0] {
                let what = format!("the cup shelled {t} at scale {k}, {frame}");
                let error = shell(&body, t * k, &[rim], &tolerance(k))
                    .err()
                    .unwrap_or_else(|| panic!("{what}: built"));
                assert_ring_too_far(&error, rim, 0.5, k, &what);
            }
            // At the wall's half the two walls of the hollow lie in each
            // other: too far, by whichever check meets it first.
            let what = format!("the cup shelled 0.5 at scale {k}, {frame}");
            match shell(&body, 0.5 * k, &[rim], &tolerance(k)) {
                Err(KernelError::FaceOpTooFar { largest, .. }) => {
                    assert!(largest < 0.5 * k * (1.0 + 1e-9), "{what}: {largest}");
                }
                Err(other) => panic!("{what}: {other}"),
                Ok(_) => panic!("{what}: built"),
            }
        }
    }
}

/// The tube shelled with nothing open: the hollow is a ring inside its
/// wall, a cavity. The wall is 2.5 thick: from 1.25 on, too far.
#[test]
fn a_tube_shelled_is_too_far_from_half_its_wall() {
    for k in SCALES {
        let upright = tube(k);
        for (body, frame) in frames(&upright) {
            for t in [0.5, 1.0] {
                let what = format!("the tube shelled {t} at scale {k}, {frame}");
                let made = shell(&body, t * k, &[], &tolerance(k))
                    .unwrap_or_else(|e| panic!("{what}: {e}"))
                    .body;
                sound(&made, k, &what);
                assert_eq!(made.shells.len(), 2, "{what}");
                let (outer, inner) = (7.5 - t, 5.0 + t);
                let hollow = PI * (outer * outer - inner * inner) * (7.5 - 2.0 * t);
                assert_volume(&made, PI * 31.25 * 7.5 - hollow, k, &what);
            }
            for t in [2.0, 2.5, 3.0] {
                let what = format!("the tube shelled {t} at scale {k}, {frame}");
                let error = shell(&body, t * k, &[], &tolerance(k))
                    .err()
                    .unwrap_or_else(|| panic!("{what}: built"));
                // Either end's rim is the first the checker names.
                match &error {
                    KernelError::FaceOpTooFar { faces, .. } => {
                        let named = faces.first().copied().unwrap();
                        assert_eq!(body.faces[named.0 as usize].surface.kind(), "plane");
                        assert_ring_too_far(&error, named, 1.25, k, &what);
                    }
                    other => panic!("{what}: {other}"),
                }
            }
        }
    }
}

/// One wall of the tube offset towards the other: the outside inward, or
/// the hole outward (into the material: a negative distance, the hole
/// grows). The other wall stays, so the whole wall of 2.5 is what fits.
#[test]
fn a_wall_of_a_tube_offset_through_the_other_is_too_far() {
    for k in SCALES {
        let upright = tube(k);
        let outside = face_at(&upright, "cylinder", at(k, [7.5, 0.0, 3.0]));
        let hole = face_at(&upright, "cylinder", at(k, [5.0, 0.0, 3.0]));
        assert_ne!(outside, hole);
        for (body, frame) in frames(&upright) {
            for (face, name) in [(outside, "outside"), (hole, "hole")] {
                for d in [1.0, 2.0] {
                    let what = format!("the tube's {name} moved in {d} at scale {k}, {frame}");
                    let offsets = [FaceOffset {
                        face,
                        distance: -d * k,
                    }];
                    let made = offset_faces(&body, &offsets, &tolerance(k))
                        .unwrap_or_else(|e| panic!("{what}: {e}"))
                        .body;
                    sound(&made, k, &what);
                    let (outer, inner) = if face == outside {
                        (7.5 - d, 5.0)
                    } else {
                        (7.5, 5.0 + d)
                    };
                    let want = PI * (outer * outer - inner * inner) * 7.5;
                    assert_volume(&made, want, k, &what);
                }
                for d in [3.0, 5.0] {
                    let what = format!("the tube's {name} moved in {d} at scale {k}, {frame}");
                    let offsets = [FaceOffset {
                        face,
                        distance: -d * k,
                    }];
                    let error = offset_faces(&body, &offsets, &tolerance(k))
                        .err()
                        .unwrap_or_else(|| panic!("{what}: built"));
                    match &error {
                        KernelError::FaceOpTooFar { faces, .. } => {
                            let named = faces.first().copied().unwrap();
                            assert_eq!(body.faces[named.0 as usize].surface.kind(), "plane");
                            assert_ring_too_far(&error, named, 2.5, k, &what);
                            // The two walls are named with the rim.
                            assert!(faces.contains(&outside), "{what}: {error}");
                            assert!(faces.contains(&hole), "{what}: {error}");
                        }
                        other => panic!("{what}: {other}"),
                    }
                }
            }
        }
    }
}

/// A circle of radius 2.5 about (7.5, 0) turned through `sweep` about the
/// y axis: a piece of a ring with a flat end at either side.
fn piece_of_a_ring(k: f64, sweep: f64) -> Body {
    let tol = tolerance(k);
    let curves = [SketchCurve {
        id: 1,
        curve: Curve2::Circle {
            center: [7.5 * k, 0.0],
            radius: 2.5 * k,
        },
    }];
    let profiles = detect_profiles(&curves, &tol).unwrap();
    revolve(
        &profiles,
        &Frame::WORLD,
        [0.0, 0.0],
        [0.0, 1.0],
        0.0,
        sweep,
        &tol,
    )
    .unwrap()
    .body
}

/// Half a ring has its two ends in one plane, discs side by side. With
/// its side deleted they would be continued until they meet, and they
/// meet in no curve: refused in delete face's words (it was the checker's
/// "every loop runs clockwise" of one disc bounded by the other's rim).
#[test]
fn the_side_of_half_a_ring_cannot_be_deleted() {
    for k in SCALES {
        let upright = piece_of_a_ring(k, PI);
        assert_eq!(upright.faces.len(), 3);
        let side = face_at(&upright, "torus", at(k, [0.0, 0.0, 10.0]));
        for (body, frame) in frames(&upright) {
            let what = format!("half a ring at scale {k}, {frame}");
            match delete_faces(&body, &[side], &tolerance(k)) {
                Err(KernelError::FaceOp { reason, faces, .. }) => {
                    assert!(reason.starts_with(NO_COLLAPSE), "{what}: {reason}");
                    assert_eq!(faces.first(), Some(&side), "{what}");
                    assert_eq!(faces.len(), 3, "{what}");
                }
                Err(other) => panic!("{what}: {other}"),
                Ok(_) => panic!("{what}: built"),
            }
        }
        // A quarter of a ring: its ends meet in the axis, a line that is
        // no continuation of the circles they end in. Refused in words
        // too.
        let quarter = piece_of_a_ring(k, 0.5 * PI);
        let side = face_at(&quarter, "torus", at(k, [7.5, 0.0, 7.5]));
        match delete_faces(&quarter, &[side], &tolerance(k)) {
            Err(KernelError::FaceOp { .. }) => {}
            Err(other) => panic!("a quarter of a ring at scale {k}: {other}"),
            Ok(_) => panic!("a quarter of a ring at scale {k}: built"),
        }
    }
}

/// Two plates joined by a post through both. The post's wall is bounded
/// by a hole of either plate, so its deletion was taken for a hole's:
/// the holes filled, which leaves two plates that share no edge, in one
/// shell (the checker's "faces of shell 0 fall into 2 pieces"). It is no
/// hole and no strip between faces that meet: refused in delete face's
/// words. (The two plates as two lumps are owed.)
#[test]
fn a_post_that_joins_two_plates_is_not_deleted_as_a_hole() {
    for k in SCALES {
        let low = boxed(k, [0.0, 0.0, 0.0], [10.0, 10.0, 2.0]);
        let high = boxed(k, [0.0, 0.0, 6.0], [10.0, 10.0, 8.0]);
        let post = rod(k, [5.0, 5.0, 1.0], 2.0, 6.0);
        let joined = solve(&low, &post, BooleanOp::Union, k).body;
        let upright = solve(&joined, &high, BooleanOp::Union, k).body;
        let wall = face_at(&upright, "cylinder", at(k, [7.0, 5.0, 4.0]));
        for (body, frame) in frames(&upright) {
            let what = format!("the post at scale {k}, {frame}");
            match delete_faces(&body, &[wall], &tolerance(k)) {
                Err(KernelError::FaceOp { reason, faces, .. }) => {
                    assert!(reason.starts_with(NO_COLLAPSE), "{what}: {reason}");
                    assert_eq!(faces.first(), Some(&wall), "{what}");
                }
                Err(other) => panic!("{what}: {other}"),
                Ok(_) => panic!("{what}: built"),
            }
        }
    }
}

/// The same with a square post, its four walls deleted together: bounded
/// by a hole of either plate, which filled would leave the plates in
/// pieces. No hole, and no group of blends: refused in delete face's
/// words.
#[test]
fn a_square_post_that_joins_two_plates_is_not_deleted_as_a_hole() {
    for k in SCALES {
        let low = boxed(k, [0.0, 0.0, 0.0], [10.0, 10.0, 2.0]);
        let high = boxed(k, [0.0, 0.0, 6.0], [10.0, 10.0, 8.0]);
        let post = boxed(k, [4.0, 4.0, 1.0], [6.0, 6.0, 7.0]);
        let joined = solve(&low, &post, BooleanOp::Union, k).body;
        let upright = solve(&joined, &high, BooleanOp::Union, k).body;
        let walls: Vec<FaceId> = [
            [4.0, 5.0, 4.0],
            [6.0, 5.0, 4.0],
            [5.0, 4.0, 4.0],
            [5.0, 6.0, 4.0],
        ]
        .into_iter()
        .map(|p| face_at(&upright, "plane", at(k, p)))
        .collect();
        for (body, frame) in frames(&upright) {
            let what = format!("the square post at scale {k}, {frame}");
            match delete_faces(&body, &walls, &tolerance(k)) {
                Err(KernelError::FaceOp { reason, .. }) => {
                    println!("{what}: {reason}");
                    assert!(
                        reason.starts_with(NO_COLLAPSE) || reason.starts_with(APART),
                        "{what}: {reason}"
                    );
                }
                Err(other) => panic!("{what}: {other}"),
                Ok(_) => panic!("{what}: built"),
            }
        }
    }
}

/// A bead round an island of a block's top (a ring half sunk into it):
/// the two faces beside it lie in one plane too, but one outside its side
/// of the bead and one inside its own. They are the top the bead divided,
/// and the bead collapses into the edge between them, as it did: the
/// block, its top in two faces.
#[test]
fn a_bead_round_an_island_of_a_face_is_still_deleted() {
    for k in SCALES {
        let block = boxed(k, [0.0, 0.0, 0.0], [40.0, 30.0, 20.0]);
        let bead = ring(k, [20.0, 15.0, 20.0], 8.0, 3.0);
        let upright = solve(&block, &bead, BooleanOp::Union, k).body;
        assert_eq!(upright.faces.len(), 8);
        let side = face_at(&upright, "torus", at(k, [28.0, 15.0, 23.0]));
        for (body, frame) in frames(&upright) {
            let what = format!("the bead at scale {k}, {frame}");
            let made = delete_faces(&body, &[side], &tolerance(k))
                .unwrap_or_else(|e| panic!("{what}: {e}"))
                .body;
            sound(&made, k, &what);
            assert_eq!(made.faces.len(), 7, "{what}");
            assert_volume(&made, 24000.0, k, &what);
        }
    }
}
