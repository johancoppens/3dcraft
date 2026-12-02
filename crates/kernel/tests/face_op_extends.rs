//! A face moved past where its neighbour once ended, on a body that no
//! longer has that end: the neighbour goes on (2026-12-02;
//! `docs/design/face-operations.md` › *Wrong bodies the review found on
//! main*). The review of check/face-op-refind took two offsets of cut
//! cones for wrong bodies built on `main` (the random sweep's cuts_b #59
//! and #15): a cone's tip cut off by a plane that leaves none of its base,
//! the cut face moved out until the plane runs below where the base was
//! (the body built larger than the whole cone), and a cone cut by two
//! planes, its wall moved out until the cone it lies on reaches below its
//! old base. Neither body has a base: the cone is the cut face's (or the
//! cut faces') only neighbour, and the Method carries it on until it meets
//! the moved face; what was built is the cone so carried on, cut by the
//! planes, to within the measure's bound. The review's reference was the
//! cone with its base, a solid with a face the body does not have.
//!
//! Each case at its own numbers and at 1e-3, 1 and 1e3, on the world's
//! frame, a tilted one and a tilted one far from the origin, against the
//! closed form (the tip of a cone cut by one plane is an elliptic cone: a
//! third of the ellipse's area times the apex's height over the plane) and
//! against the same solid made another way (a cone with the same apex and
//! angle and its base far below, cut by the planes with the boolean).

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
use craft3d_kernel::boolean::BooleanOptions;
use craft3d_kernel::halfspace::{Kept, keep_below};
use craft3d_kernel::offset_face::{FaceOffset, offset_faces};
use craft3d_kernel::primitives;
use craft3d_math::{Frame, Portable, Tolerance, Vec3};
use craft3d_topo::{Body, FaceId};
use hunt_common::{Found, crosses_itself, measured, sound, tolerance};
use std::f64::consts::PI;

struct Place {
    frame: Frame,
    k: f64,
    tol: Tolerance,
    name: String,
}

fn places() -> Vec<Place> {
    let tilted = |k: f64, far: f64| {
        Frame::new(
            Vec3::new(3.0 * k * far, -2.0 * k * far, 5.0 * k * far),
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(1.0, 0.0, 0.2),
        )
        .unwrap()
    };
    let mut out = Vec::new();
    for k in [1e-3, 1.0, 1e3] {
        for (name, frame) in [
            ("world", Frame::WORLD),
            ("tilted", tilted(k, 1.0)),
            ("far", tilted(k, 300.0)),
        ] {
            out.push(Place {
                frame,
                k,
                tol: tolerance(k),
                name: format!("{name} at {k}"),
            });
        }
    }
    out
}

fn unit(n: [f64; 3]) -> [f64; 3] {
    let l = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    [n[0] / l, n[1] / l, n[2] / l]
}

fn along(o: [f64; 3], n: [f64; 3], d: f64) -> [f64; 3] {
    [o[0] + n[0] * d, o[1] + n[1] * d, o[2] + n[2] * d]
}

impl Place {
    /// A cone about the local z axis, its base of radius `r` at the local
    /// height `z`, its apex `h` above.
    fn cone(&self, z: f64, r: f64, h: f64) -> Body {
        let frame = Frame::new(
            self.frame.point(0.0, 0.0, z * self.k),
            self.frame.z(),
            self.frame.x(),
        )
        .unwrap();
        primitives::cone(&frame, r * self.k, h * self.k).unwrap()
    }

    /// What of `body` lies on the side of the plane through the local
    /// point `o` that its local normal `n` points away from.
    fn below(&self, body: Body, o: [f64; 3], n: [f64; 3]) -> Body {
        let plane = Frame::from_z(
            self.frame
                .point(o[0] * self.k, o[1] * self.k, o[2] * self.k),
            self.frame.vector(n[0], n[1], n[2]),
        )
        .unwrap();
        match keep_below(&body, &plane, &self.tol, &BooleanOptions::default()).unwrap() {
            Kept::Cut(result) => result.body,
            Kept::Whole => body,
        }
    }

    /// The faces of `body` on a surface `pick` takes.
    fn faces(&self, body: &Body, pick: &dyn Fn(&Surface) -> bool) -> Vec<FaceId> {
        (0..body.faces.len() as u32)
            .map(FaceId)
            .filter(|f| body.face(*f).is_some_and(|face| pick(&face.surface)))
            .collect()
    }

    /// The flat face of `body` in the plane through local `o` facing along
    /// the local `n`.
    fn flat(&self, body: &Body, o: [f64; 3], n: [f64; 3]) -> Vec<FaceId> {
        let normal = self.frame.vector(n[0], n[1], n[2]).normalized().unwrap();
        let origin = self
            .frame
            .point(o[0] * self.k, o[1] * self.k, o[2] * self.k);
        let k = self.k;
        self.faces(body, &|s| match s {
            Surface::Plane(plane) => {
                let z = plane.frame().z();
                z.cross(normal).length() < 1e-9
                    && z.dot(normal) > 0.0
                    && (origin - plane.frame().origin()).dot(z).abs() < 1e-7 * k
            }
            _ => false,
        })
    }

    fn moved(&self, body: &Body, faces: &[FaceId], d: f64) -> Body {
        assert!(!faces.is_empty(), "{}: the faces to move", self.name);
        let offsets: Vec<FaceOffset> = faces
            .iter()
            .map(|&face| FaceOffset {
                face,
                distance: d * self.k,
            })
            .collect();
        offset_faces(body, &offsets, &self.tol)
            .unwrap_or_else(|e| panic!("{} by {d}: {e}", self.name))
            .body
    }

    /// `made` is sound, not through itself, and of the volume `want` (in
    /// local units) within the bounds of the two measures and the
    /// tolerance over the area; `other` is the same solid made another way.
    fn holds(&self, what: &str, made: &Body, want: f64, other: &Body) {
        let mut found = Found::default();
        let m = sound(made, &self.tol, &mut found)
            .unwrap_or_else(|| panic!("{} {what}: not sound: {:?}", self.name, found.problems));
        assert!(
            found.problems.is_empty(),
            "{} {what}: {:?}",
            self.name,
            found.problems
        );
        assert!(
            !crosses_itself(made, &self.tol),
            "{} {what}: through itself",
            self.name
        );
        let o = measured(other).unwrap();
        let k3 = self.k * self.k * self.k;
        let allowed = m.bound + o.bound + 2.0 * self.tol.linear * m.area;
        println!(
            "{} {what}: built {:.12} (closed form {want:.12}, made another way {:.12})",
            self.name,
            m.volume / k3,
            o.volume / k3
        );
        assert!(
            (m.volume - want * k3).abs() <= allowed + 1e-12 * want.abs() * k3,
            "{} {what}: {} for the closed form {}",
            self.name,
            m.volume / k3,
            want
        );
        assert!(
            (m.volume - o.volume).abs() <= allowed,
            "{} {what}: {} for the same solid made another way {}",
            self.name,
            m.volume / k3,
            o.volume / k3
        );
    }
}

/// The volume of the tip of a cone (its apex at the local height `apex`
/// on the axis, its half angle `alpha`, widening downward without end) on
/// the apex's side of the plane through `o` with the unit normal `n`,
/// which points away from the apex: an elliptic cone, a third of its
/// base's area times the apex's height over the plane. The plane makes
/// the angle `theta` with the axis's normal; its section is an ellipse
/// whose ends lie on the two generators in the plane of the axis and the
/// normal, `p / cos(theta -+ alpha)` from the apex.
fn tip_volume(apex: f64, alpha: f64, o: [f64; 3], n: [f64; 3]) -> f64 {
    let n = unit(n);
    let p = o[0] * n[0] + o[1] * n[1] + (o[2] - apex) * n[2];
    let theta = (-n[2]).clamp(-1.0, 1.0).pacos();
    assert!(
        theta + alpha < 0.5 * PI,
        "the plane cuts the cone in an ellipse"
    );
    let near = p / (theta - alpha).pcos();
    let far = p / (theta + alpha).pcos();
    let ends = [
        [near * alpha.psin(), near * alpha.pcos()],
        [-far * alpha.psin(), far * alpha.pcos()],
    ];
    let (dx, dz) = (ends[0][0] - ends[1][0], ends[0][1] - ends[1][1]);
    let a = 0.5 * (dx * dx + dz * dz).sqrt();
    let (cx, cz) = (
        0.5 * (ends[0][0] + ends[1][0]),
        0.5 * (ends[0][1] + ends[1][1]),
    );
    let reach = cz * alpha.ptan();
    let b = (reach * reach - cx * cx).sqrt();
    PI * a * b * p / 3.0
}

/// cuts_b #59: a cone of radius 3.872 and height 8.251, its tip kept above
/// a plane that leaves none of its base (its rim 0.264 clear of it).
const A_R: f64 = 3.8720066551245496;
const A_H: f64 = 8.251390109538773;
const A_O: [f64; 3] = [
    0.21014424957595867,
    -0.11589680427165251,
    3.0611646705108706,
];
const A_N: [f64; 3] = [-0.58587976331711, 0.1279046881907965, -0.8002407723143719];
/// How far the review moved the cut face out.
const A_D: f64 = 2.3453164782708944;

#[test]
fn a_cut_cones_face_moved_out_past_its_old_base_carries_the_cone_on() {
    let n = unit(A_N);
    let alpha = A_R.patan2(A_H);
    // The plane clears the base's rim before the move, and crosses where
    // it was after: the body has no base.
    let rim = A_R * (n[0] * n[0] + n[1] * n[1]).sqrt();
    let clear = -(A_O[0] * n[0] + A_O[1] * n[1] + A_O[2] * n[2]) - rim;
    assert!(clear > 0.2 && clear < A_D, "{clear}");
    let whole = PI * A_R * A_R * A_H / 3.0;
    for place in places() {
        let body = place.below(place.cone(0.0, A_R, A_H), A_O, A_N);
        assert!(
            place
                .faces(&body, &|s| matches!(s, Surface::Plane(_)))
                .len()
                == 1,
            "{}: the base is gone",
            place.name
        );
        let flat = place.flat(&body, A_O, A_N);
        for d in [0.5, A_D, 3.0] {
            let made = place.moved(&body, &flat, d);
            let moved_to = along(A_O, n, d);
            let want = tip_volume(A_H, alpha, moved_to, n);
            // A cone of the same apex and angle, its base three heights
            // below the old one, cut by the moved plane.
            let deep = -3.0 * A_H;
            let tall = place.below(
                place.cone(deep, A_R * (A_H - deep) / A_H, A_H - deep),
                moved_to,
                A_N,
            );
            place.holds(&format!("flat face by {d}"), &made, want, &tall);
            if d >= A_D {
                assert!(
                    want > whole,
                    "past the old base: {want} against the cone's {whole}"
                );
            }
        }
    }
}

/// cuts_b #15: a cone of radius 5.183 and height 25.865 cut by two planes
/// (its base and its apex cut off), its wall moved out by 2.1233. The
/// slices of the cone carried on below its old base and cut by both
/// planes, integrated outside the kernel (the exact area of a disc cut by
/// two half-planes, Gauss-Legendre over 16 000 pieces of the height):
/// 353.30059195 at the review's distance.
const B_R: f64 = 5.183246788210054;
const B_H: f64 = 25.864641381234918;
const B_CUTS: [([f64; 3], [f64; 3]); 2] = [
    (
        [0.8079458728298434, -2.1350184399663044, 12.66675727277626],
        [
            -0.37336746091421674,
            -0.791172439843867,
            -0.4843995350554887,
        ],
    ),
    (
        [1.7900991299774918, 2.321896951467744, 6.385426080231535],
        [-0.7170158753288471, 0.69172921958434, 0.08601698262347511],
    ),
];
const B_D: f64 = 2.1232851486996207;
const B_SLICES: f64 = 353.30059195;

#[test]
fn a_cut_cones_wall_moved_out_past_its_old_base_carries_the_cone_on() {
    let alpha = B_R.patan2(B_H);
    for place in places() {
        let mut body = place.cone(0.0, B_R, B_H);
        for (o, n) in B_CUTS {
            body = place.below(body, o, n);
        }
        assert!(
            place
                .faces(&body, &|s| matches!(s, Surface::Plane(_)))
                .len()
                == 2,
            "{}: the base and the apex are gone",
            place.name
        );
        let wall = place.faces(&body, &|s| matches!(s, Surface::Cone(_)));
        for (d, slices) in [(0.5, None), (B_D, Some(B_SLICES))] {
            let made = place.moved(&body, &wall, d);
            // The cone the moved wall lies on: the same angle, its apex
            // d / sin(alpha) higher; carried on to 40 below the old base.
            let apex = B_H + d / alpha.psin();
            let deep = -40.0;
            let reach = (apex - deep) * alpha.ptan();
            let mut tall = place.cone(deep, reach, apex - deep);
            for (o, n) in B_CUTS {
                tall = place.below(tall, o, n);
            }
            let other = measured(&tall).unwrap().volume / (place.k * place.k * place.k);
            // The slices are given to eight places: the other way held to
            // them to a part in ten million.
            if let Some(slices) = slices {
                assert!(
                    (other - slices).abs() <= 1e-7 * slices,
                    "{} by {d}: {other} against the slices' {slices}",
                    place.name
                );
            }
            place.holds(&format!("wall by {d}"), &made, other, &tall);
        }
    }
}
