//! Where the points of a face's loops are placed in its surface's
//! parameters (`docs/design/tessellator.md` › *A loop's points on their
//! own sheet*, 2026-12-01): a point the search over the whole surface
//! found on the surface keeps its foot, so the meshes of faces whose every
//! loop point was found are the meshes made before, bit for bit. The
//! digests below were recorded from the tessellator of `origin/main` at
//! 428fc4e0e7a0 (before the walk along every spline face's loops), with
//! this file (on the Strix, Check 46734252818).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_math::{Frame, Vec3};
use craft3d_tess::{Mesh, TessParams, tessellate_body};
use craft3d_testkit::solids;

/// FNV-1a over the bits of a mesh: its positions, normals, triangles and
/// faces.
fn digest(mesh: &Mesh) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    let mut eat = |bytes: &[u8]| {
        for &b in bytes {
            h ^= u64::from(b);
            h = h.wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    for p in mesh.positions.iter().chain(&mesh.normals) {
        for x in [p.x, p.y, p.z] {
            eat(&x.to_bits().to_le_bytes());
        }
    }
    for t in &mesh.triangles {
        for k in t {
            eat(&k.to_le_bytes());
        }
    }
    for f in &mesh.face_ids {
        eat(&f.to_le_bytes());
    }
    h
}

/// The digests of `origin/main` at 428fc4e0e7a0: body, tolerance, angle in
/// degrees (0 for none), triangles, digest.
const BEFORE: &[(&str, f64, f64, usize, u64)] = &[
    ("cylinder", 1e-2, 0.0, 108, 0xd36a54a49ed9245d),
    ("cylinder", 1e-2, 10.0, 140, 0xf3ee08e29f8e1086),
    ("cylinder", 2e-3, 5.0, 284, 0x3b37c4d1ea2916a6),
    ("sphere", 1e-2, 0.0, 2400, 0x5422a02748ec6a86),
    ("sphere", 1e-2, 10.0, 2550, 0x71e2aa6b1e84ff97),
    ("sphere", 2e-3, 5.0, 12320, 0x64f4289ee7cb9f58),
    ("torus", 1e-2, 0.0, 4032, 0xf4567d40115a5394),
    ("torus", 1e-2, 10.0, 5544, 0x48439eb74b3b05ba),
    ("torus", 2e-3, 5.0, 23688, 0xe9e571bb08ed2528),
    ("hemisphere", 1e-2, 0.0, 1116, 0xb952df9f534219af),
    ("hemisphere", 1e-2, 10.0, 1318, 0xa2a23069faf0246e),
    ("hemisphere", 2e-3, 5.0, 5386, 0x846d1d37ea52c1ef),
    ("spline cone", 1e-2, 0.0, 4622, 0xfaa06ee8174e86c1),
    ("spline cone", 1e-2, 10.0, 5518, 0xdfd392febcacebf0),
    ("spline cone", 2e-3, 5.0, 26120, 0x9950bdeac15e2198),
];

#[test]
fn analytic_faces_and_a_spline_face_found_on_its_surface_are_meshed_as_before_bit_for_bit() {
    let frame = Frame::new(
        Vec3::new(1.0, -2.0, 0.5),
        Vec3::new(0.3, -0.4, 1.0),
        Vec3::new(1.0, 0.2, 0.0),
    )
    .unwrap();
    let bodies = [
        solids::cylinder(&frame, 1.5, 4.0).unwrap(),
        solids::sphere(&frame, 2.5).unwrap(),
        solids::torus(&frame, 3.0, 1.0).unwrap(),
        solids::hemisphere(&frame, 2.0).unwrap(),
        solids::spline_cone(&frame, 3.0, 6.0).unwrap(),
    ];
    let mut now = Vec::new();
    for solid in &bodies {
        for (tolerance, degrees) in [(1e-2, 0.0), (1e-2, 10.0), (2e-3, 5.0)] {
            let params = TessParams {
                chordal_tolerance: tolerance,
                max_angle: (degrees > 0.0).then(|| f64::to_radians(degrees)),
                ..TessParams::default()
            };
            let mesh = tessellate_body(&solid.body, &params).unwrap();
            let found = (
                solid.name,
                tolerance,
                degrees,
                mesh.triangles.len(),
                digest(&mesh),
            );
            println!(
                "    (\"{}\", {:e}, {:.1}, {}, 0x{:016x}),",
                found.0, found.1, found.2, found.3, found.4
            );
            now.push(found);
        }
    }
    assert_eq!(now.len(), BEFORE.len(), "every mesh has its digest");
    for (found, before) in now.iter().zip(BEFORE) {
        assert_eq!(
            found, before,
            "the mesh is the one made before, bit for bit"
        );
    }
}
