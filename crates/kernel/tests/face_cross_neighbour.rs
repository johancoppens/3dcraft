//! A face moved into a face it borders, away from where it does
//! (2026-12-02; `docs/design/face-operations.md` › *Wrong bodies the
//! review found on main*). The review of check/face-op-refind found it built on
//! `main` and in 0.3.1: a ring with a rod across its hole that meets the
//! ring's tube at one arm and passes the other arm clear of it (the random
//! sweep's tubes #19, at its own numbers), the rod's wall moved out. Past
//! the gap at the second arm the rod's wall runs into the tube there, away
//! from the edge the two faces share at the first, and the body that was
//! returned passed through itself (1 % over the right volume, every check
//! of the kernel passed).
//!
//! Each case at 1e-3, 1 and 1e3, on the world's frame, a tilted one, and a
//! tilted one far from the origin. The limit is where the rod's wall first
//! reaches the tube at the second arm: the least distance from the rod's
//! axis to the tube's middle circle there, less the tube's radius and the
//! rod's (a search along the circle, independent of the kernel). Short of
//! it the offset is built and is the union of the ring with the fatter rod
//! (an independent construction: the boolean); past it the offset is
//! refused as too far, in the words for faces that border each other,
//! and the size said lies within a hundred-thousandth of the limit
//! below it and eight tolerances above it: a crossing is told from two
//! tolerances deep (the band within which two places are not told apart),
//! so what fits is said 1.4 to 1.9 tolerances past the limit (measured
//! 2026-12-02, Check 46816527233).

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
use craft3d_kernel::boolean::{BooleanOp, boolean};
use craft3d_kernel::offset_face::{FaceOffset, offset_faces};
use craft3d_kernel::primitives;
use craft3d_math::{Frame, Portable, Tolerance, Vec3};
use craft3d_topo::{Body, FaceId};
use hunt_common::{Found, crosses_itself, measured, sound, tolerance};

/// The ring's radii, the rod's middle, direction, radius and length (the
/// sweep's tubes #19, `review_met_again.rs` on the review's probe branch).
const BIG: f64 = 5.354449429012433;
const SMALL: f64 = 1.1849039941350887;
const CENTRE: [f64; 3] = [0.0, 0.0, 0.342346888516626];
const DIR: [f64; 3] = [
    -0.16644927785975344,
    0.9434938806330341,
    0.28655529153722614,
];
const RHO: f64 = 0.6264422653260562;
const LENGTH: f64 = 26.15741369259009;
/// How far the review moved the rod's wall.
const REVIEWED: f64 = 1.0588471070187309;

/// The words of the refusal.
const WORDS: &str = "two faces that border each other would cross away from where they meet";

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

impl Place {
    fn ring(&self) -> Body {
        primitives::torus(&self.frame, BIG * self.k, SMALL * self.k).unwrap()
    }

    fn rod(&self, r: f64) -> Body {
        let d = self
            .frame
            .vector(DIR[0], DIR[1], DIR[2])
            .normalized()
            .unwrap();
        let base = self
            .frame
            .point(CENTRE[0] * self.k, CENTRE[1] * self.k, CENTRE[2] * self.k)
            - d * (0.5 * LENGTH * self.k);
        let frame = Frame::new(base, d, self.frame.z()).unwrap();
        primitives::cylinder(&frame, r * self.k, LENGTH * self.k).unwrap()
    }

    fn union(&self, r: f64) -> Body {
        boolean(&self.ring(), &self.rod(r), BooleanOp::Union, &self.tol)
            .unwrap()
            .body
    }

    /// The rod's wall in the union.
    fn wall(&self, body: &Body) -> Vec<FaceId> {
        (0..body.faces.len() as u32)
            .map(FaceId)
            .filter(|f| {
                body.face(*f).is_some_and(|face| match &face.surface {
                    Surface::Cylinder(c) => (c.radius() - RHO * self.k).abs() <= 1e-9 * self.k,
                    _ => false,
                })
            })
            .collect()
    }

    fn moved(&self, body: &Body, d: f64) -> Result<Body, KernelError> {
        let offsets: Vec<FaceOffset> = self
            .wall(body)
            .into_iter()
            .map(|face| FaceOffset {
                face,
                distance: d * self.k,
            })
            .collect();
        assert!(!offsets.is_empty(), "{}: the rod's wall", self.name);
        offset_faces(body, &offsets, &self.tol).map(|m| m.body)
    }
}

/// The distance from the point at the angle `a` on the ring's middle
/// circle to the rod's axis.
fn axis_distance(a: f64) -> f64 {
    let length = (DIR[0] * DIR[0] + DIR[1] * DIR[1] + DIR[2] * DIR[2]).sqrt();
    let d = [DIR[0] / length, DIR[1] / length, DIR[2] / length];
    let q = [
        BIG * a.pcos() - CENTRE[0],
        BIG * a.psin() - CENTRE[1],
        -CENTRE[2],
    ];
    let t = q[0] * d[0] + q[1] * d[1] + q[2] * d[2];
    let perp = [q[0] - t * d[0], q[1] - t * d[1], q[2] - t * d[2]];
    (perp[0] * perp[0] + perp[1] * perp[1] + perp[2] * perp[2]).sqrt()
}

/// The least distance from the rod's axis to the ring's middle circle
/// near the angle `near` (radians): a scan of a radian either way, then a
/// golden-section search.
fn least_distance(near: f64) -> f64 {
    let mut best = (f64::INFINITY, near);
    for i in 0..=4000 {
        let a = near - 1.0 + f64::from(i) * 0.0005;
        let d = axis_distance(a);
        if d < best.0 {
            best = (d, a);
        }
    }
    let (mut lo, mut hi) = (best.1 - 0.001, best.1 + 0.001);
    let g = (5.0_f64.sqrt() - 1.0) / 2.0;
    for _ in 0..200 {
        let x1 = hi - g * (hi - lo);
        let x2 = lo + g * (hi - lo);
        if axis_distance(x1) < axis_distance(x2) {
            hi = x2;
        } else {
            lo = x1;
        }
    }
    axis_distance(0.5 * (lo + hi))
}

/// How far the rod's wall can move out before it reaches the tube at the
/// arm it passes clear of (at 100 degrees), and how far it is from the
/// tube at the arm it meets (at 280 degrees: less than the two radii).
fn limit() -> f64 {
    let clear = least_distance(100.0_f64.to_radians());
    let met = least_distance(280.0_f64.to_radians());
    assert!(
        clear > SMALL + RHO,
        "the rod passes the first arm clear: {clear}"
    );
    assert!(
        met < SMALL + RHO,
        "the rod meets the tube at the second arm: {met}"
    );
    clear - SMALL - RHO
}

#[test]
fn the_rods_wall_moved_into_the_arm_it_passed_is_refused() {
    let limit = limit();
    println!("the rod's wall reaches the far arm at {limit:.12}");
    assert!((limit - 0.0510).abs() < 1e-3, "{limit}");
    for place in places() {
        let body = place.union(RHO);
        for d in [REVIEWED, 0.5, 2.0 * limit, 1.2 * limit] {
            match place.moved(&body, d) {
                Err(KernelError::FaceOpTooFar {
                    reason, largest, ..
                }) => {
                    let said = largest / place.k;
                    println!(
                        "{} by {d:.6}: refused, what fits said {said:.9} ({:.6} of the limit)",
                        place.name,
                        said / limit
                    );
                    assert!(reason.contains(WORDS), "{}: {reason}", place.name);
                    // Eight tolerances (of 1e-6 at scale 1) past it at
                    // the most, and a hundred-thousandth short at the most.
                    assert!(
                        said <= limit + 8e-6,
                        "{} by {d}: {said} said to fit, past the limit {limit}",
                        place.name
                    );
                    assert!(
                        said >= limit * (1.0 - 1e-5),
                        "{} by {d}: {said} said to fit, for the limit {limit}",
                        place.name
                    );
                }
                Err(other) => panic!("{} by {d}: refused for another reason: {other}", place.name),
                Ok(made) => panic!(
                    "{} by {d}: built, through itself: {}",
                    place.name,
                    crosses_itself(&made, &place.tol)
                ),
            }
        }
    }
}

#[test]
fn the_rods_wall_moved_short_of_the_arm_it_passes_is_built_as_the_union() {
    let limit = limit();
    for place in places() {
        let body = place.union(RHO);
        for d in [-0.3, 0.01, 0.5 * limit, 0.98 * limit] {
            let made = place
                .moved(&body, d)
                .unwrap_or_else(|e| panic!("{} by {d}: {e}", place.name));
            let mut found = Found::default();
            let m = sound(&made, &place.tol, &mut found).unwrap_or_else(|| {
                panic!("{} by {d}: not sound: {:?}", place.name, found.problems)
            });
            assert!(
                found.problems.is_empty(),
                "{} by {d}: {:?}",
                place.name,
                found.problems
            );
            assert!(
                !crosses_itself(&made, &place.tol),
                "{} by {d}: through itself",
                place.name
            );
            let reference = measured(&place.union(RHO + d)).unwrap();
            let allowed = m.bound + reference.bound + 2.0 * place.tol.linear * m.area;
            println!(
                "{} by {d:.6}: built, {:.12e} against the union's {:.12e}",
                place.name, m.volume, reference.volume
            );
            assert!(
                (m.volume - reference.volume).abs() <= allowed,
                "{} by {d}: {} against the union's {} (allowed {allowed})",
                place.name,
                m.volume,
                reference.volume
            );
        }
    }
}
