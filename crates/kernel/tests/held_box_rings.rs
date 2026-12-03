//! The box of what a face of joined rings holds (`Body::held_face_bbox`),
//! made by walks from the ring's extreme points to its boundary, each walk
//! sampling every edge of the face (random design 20828049, reduced;
//! docs/design/booleans.md › *A torus face that no circle misses* › *What
//! the designs that build cost*).
//!
//! A ring (major radius 15, minor 5) and its mirror image in a plane along
//! its axis 0.0088 from its centre, joined: the two rings nearly coincide,
//! and the faces of their union are bounded by long fitted curves. Up to
//! some two hundred walks a face each sampled every edge of the face anew,
//! up to 4 096 points of a spline an edge: in the random design the boxes
//! made by the zero-thickness reading and the near look of each join were
//! 7.4 s of its 9.9 s. The points are now made once per face
//! (`topo::transform::Sampled`) and every box is the same to the bit.
//!
//! Held here: each box holds the face's mesh (the tessellator, which does
//! not use the box), and the evaluations of curves it counts
//! (`craft3d_geom::allowance`, the same on every machine) are held to a
//! fifth of what they were; at three scales and in a turned frame.

// Test code: a failure in a helper is a failed test.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_kernel::boolean::{BooleanOp, boolean};
use craft3d_kernel::primitives;
use craft3d_math::{Frame, Tolerance, Transform, Vec3};
use craft3d_tess::{TessParams, tessellate_body};
use craft3d_topo::{FaceId, check};

const MAJOR: f64 = 15.0;
const MINOR: f64 = 5.0;
/// How far from the ring's centre the mirror plane lies, along x.
const MIRROR_AT: f64 = -0.008_782_305_448_308_492;

/// The most units of work the boxes of all the union's faces may count: a
/// fifth of the least the walks counted when each sampled the edges anew
/// (101 032 to 105 218 at the six placings; 9 415 to 10 237 once per face:
/// Checks 47178269938 and 47178276702, 2026-12-03).
const MOST_WORK: u64 = 20_000;

const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

fn turned() -> Transform {
    Transform::rotation(Vec3::new(0.3, -0.5, 0.8), 0.7).unwrap()
}

#[test]
fn the_boxes_of_joined_rings_sample_each_edge_once_and_hold_their_faces() {
    for k in SCALES {
        for (frame, place) in [("world", Transform::IDENTITY), ("turned", turned())] {
            let what = format!("scale {k}, {frame}");
            let tol = Tolerance::new(1e-6 * k, 1e-9).unwrap();
            let ring = primitives::torus(
                &Frame::WORLD.at(Vec3::new(0.0, -2.5 * k, 2.5 * k)).unwrap(),
                MAJOR * k,
                MINOR * k,
            )
            .unwrap();
            let mirror =
                Transform::mirror(Vec3::new(MIRROR_AT * k, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0))
                    .unwrap();
            let a = ring.transformed(&place).unwrap();
            let b = ring.transformed(&mirror.then(&place)).unwrap();
            let union = boolean(&a, &b, BooleanOp::Union, &tol).unwrap().body;
            assert!(
                check(&union, &tol).is_empty(),
                "{what}: the union fails the checker"
            );
            let (boxes, work) = craft3d_geom::allowance::measured(|| {
                (0..union.faces.len())
                    .map(|f| union.held_face_bbox(FaceId(f as u32)).unwrap())
                    .collect::<Vec<_>>()
            });
            assert!(
                work <= MOST_WORK,
                "{what}: the boxes counted {work} units of work, more than {MOST_WORK}"
            );
            let mesh = tessellate_body(&union, &TessParams::default()).unwrap();
            for (triangle, face) in mesh.triangles.iter().zip(&mesh.face_ids) {
                let held = &boxes[*face as usize];
                for &corner in triangle {
                    let p = mesh.positions[corner as usize];
                    assert!(
                        held.contains(p, 4.0 * tol.linear),
                        "{what}: face {face}'s box does not hold {p:?}"
                    );
                }
            }
        }
    }
}
