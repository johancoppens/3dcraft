//! A flat face stored as a spline is a plane to the boolean's band rule
//! (2026-12-10, the fourteenth review's R14-2; `section.rs` ›
//! `section_with`, its `alike`; `craft3d_geom::intersect::is_flat_spline`).
//!
//! Two faces of one kind that never cross and lie between half and twice
//! the tolerance apart are refused (*"two faces between half and twice the
//! tolerance apart"*); a plane and a spline are not of one kind and are
//! answered. A flat face stored as a spline (a plane as STEP files often
//! hold it) counted as of one kind with a spline that bends, so the crest
//! of a roof 0.66 tolerances under such a face was refused where the same
//! crest under a true plane is answered, and where 0.3 answered it (its
//! march walked the flat face, whose floor cells are larger, and read the
//! crest as a touch, and a meeting with a touch point is not asked the
//! rule). The meeting already takes such a face as the plane it is; so
//! does the rule now.
//!
//! The twin test: a block under a roof with a gentle crest, and over it a
//! plate whose bottom is a plane or a flat bilinear spline, the gap swept
//! across both lines of the band (0.45 to 2.1 tolerances), at 1e-3, 1 and
//! 1e6 model units. The two answer alike: the same refusal, or a body of
//! the same counts. Before the rule's change the flat spline plate 0.66
//! tolerances over the weakest crest at 1e-3 units was refused by the band
//! rule, all three booleans, and its plane twin answered.

#![allow(clippy::unwrap_used, clippy::panic, clippy::indexing_slicing)]

use craft3d_geom::NurbsSurface;
use craft3d_kernel::boolean::BooleanOp::{self, Intersect, Subtract};
use craft3d_kernel::boolean::boolean;
use craft3d_kernel::primitives;
use craft3d_math::{Frame, Tolerance, Transform, Vec3};
use craft3d_testkit::trimmed::block_under;
use craft3d_topo::Body;

const ROOF: f64 = 3.0;
const A: f64 = 0.1;
const T: f64 = 0.6;
const X0: f64 = 0.11;
const Y0: f64 = 0.23;

fn knots(n: usize) -> Vec<f64> {
    let mut t = vec![0.0; 3];
    t.extend((1..n).map(|i| i as f64 / n as f64));
    t.extend([1.0; 3]);
    t
}

/// The roof `z = 3 − (A (1 + T (y − Y0)) (x − X0)² + b (y − Y0)²)` over
/// [-1, 1]² at scale `k`: a quadratic spline of 12 by 4 spans, exact (its
/// control points by blossoming), a crest along y with its top at `(X0,
/// Y0)` whose curvature across tapers along it (the fourteenth review's
/// roof: with `b` = 1.5e-4 at a scale of 1e-3 and a tolerance of 1e-6 the
/// march reads no touch 0.66 tolerances under the flat spline, the
/// meeting is none, and the band rule was asked).
fn roof(b: f64, k: f64) -> NurbsSurface {
    let (tu, tv) = (knots(12), knots(4));
    let (mu, mv) = (14, 6);
    let pair = |t: &[f64], i: usize| (2.0 * t[i + 1] - 1.0, 2.0 * t[i + 2] - 1.0);
    let mut ctrl = Vec::with_capacity(mu * mv);
    for i in 0..mu {
        for j in 0..mv {
            let ((x1, x2), (y1, y2)) = (pair(&tu, i), pair(&tv, j));
            let (x, y) = (0.5 * (x1 + x2), 0.5 * (y1 + y2));
            let across = A * (1.0 + T * (y - Y0)) * (x1 - X0) * (x2 - X0);
            let z = ROOF - across - b * (y1 - Y0) * (y2 - Y0);
            ctrl.push(Vec3::new(x, y, z) * k);
        }
    }
    NurbsSurface::new(2, 2, tu, tv, mu, mv, ctrl, vec![1.0; mu * mv]).unwrap()
}

/// The plate over the crest, its bottom `d` over the crest's top: a plane,
/// or (`flat`) a flat bilinear spline of 4 by 4 spans, every control point
/// on that plane.
fn plate(flat: bool, d: f64, k: f64) -> Body {
    if !flat {
        let frame = Frame::WORLD
            .at(Vec3::new(-2.0, -2.0, ROOF + d) * k)
            .unwrap();
        return primitives::block(&frame, 4.0 * k, 4.0 * k, 0.5 * k).unwrap();
    }
    let t = vec![0.0, 0.0, 0.25, 0.5, 0.75, 1.0, 1.0];
    let mut ctrl = Vec::new();
    for i in 0..5 {
        for j in 0..5 {
            ctrl.push(Vec3::new(-2.0 + f64::from(i), -2.0 + f64::from(j), 0.5) * k);
        }
    }
    let face = NurbsSurface::new(1, 1, t.clone(), t, 5, 5, ctrl, vec![1.0; 25]).unwrap();
    // The block under the flat face, turned over and set on the crest.
    let over = Transform::rotation_about(Vec3::ZERO, Vec3::X, std::f64::consts::PI)
        .unwrap()
        .then(&Transform::translation(
            Vec3::new(0.0, 0.0, ROOF + d + 0.5) * k,
        ));
    block_under(face).unwrap().transformed(&over).unwrap()
}

/// What a boolean answered, as far as a plane and a flat spline must
/// agree: a body's counts, or the refusal's words up to the place and the
/// faces they name.
fn answer(a: &Body, b: &Body, op: BooleanOp, tol: &Tolerance) -> String {
    match boolean(a, b, op, tol) {
        Ok(r) => format!(
            "built: {} faces, {} edges, {} vertices",
            r.body.faces.len(),
            r.body.edges.len(),
            r.body.vertices.len()
        ),
        Err(e) => {
            let words = e.to_string();
            let cut = [" (face", " at ("]
                .iter()
                .filter_map(|mark| words.find(mark))
                .min()
                .unwrap_or(words.len());
            words[..cut].to_string()
        }
    }
}

#[test]
fn a_flat_spline_plate_near_a_crest_answers_as_a_plane_does() {
    let mut asked = 0;
    let mut differ = Vec::new();
    let mut refused = Vec::new();
    for (k, tol) in [(1e-3, 1e-6), (1e-3, 1e-9), (1.0, 1e-6), (1e6, 1.0)] {
        let t = Tolerance::new(tol, 1e-9).unwrap();
        for b in [1.5e-4, 1e-2] {
            let block = block_under(roof(b, k)).unwrap();
            for c in [0.45, 0.55, 0.66, 1.0, 1.5, 1.9, 2.1] {
                let d = c * tol / k;
                let (plane, flat) = (plate(false, d, k), plate(true, d, k));
                for (name, swap, op) in [
                    ("A∩B", false, Intersect),
                    ("A−B", false, Subtract),
                    ("B−A", true, Subtract),
                ] {
                    let ask = |other: &Body| {
                        if swap {
                            answer(other, &block, op, &t)
                        } else {
                            answer(&block, other, op, &t)
                        }
                    };
                    let (on_plane, on_flat) = (ask(&plane), ask(&flat));
                    let what = format!("k={k:e} tol={tol:e} b={b:e} gap={c}t {name}");
                    asked += 1;
                    if on_flat.contains("between half and twice the tolerance apart") {
                        refused.push(format!("{what}: {on_flat}"));
                    }
                    if on_plane != on_flat {
                        differ.push(format!("{what}: plane {on_plane} | flat spline {on_flat}"));
                    }
                }
            }
        }
    }
    println!(
        "{asked} booleans each way: {} differ, {} refused by the band rule against the flat spline",
        differ.len(),
        refused.len()
    );
    assert!(
        refused.is_empty(),
        "a flat spline face and a spline that bends are not of one kind:\n{}",
        refused.join("\n")
    );
    assert!(
        differ.is_empty(),
        "a flat spline plate answers as a plane does:\n{}",
        differ.join("\n")
    );
}
