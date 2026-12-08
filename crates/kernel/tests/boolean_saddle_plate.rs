//! A block under a saddle roof `z = 1 + a (x² − y²)` (over [-h, h]², a
//! bicubic net by degree elevation, so the roof is exactly that) and a
//! plate whose bottom face lies `d` tolerances off the saddle's point:
//! booleans whose faces meet along two hyperbola branches, or along the X
//! where the plate lies on the saddle's point (the seventh review of
//! check/coincident-band, R7-1: the march of check/march-arms gave one
//! branch of such a meeting twice; `craft3d-geom`'s `meet_saddle_plane.rs`
//! holds the meetings). Every boolean is right (its volume the closed
//! form, its checks clean) or refused: never a wrong body.
//!
//! The volumes: the inner integral of `max(0, a (x² − y²) + c)` exact, the
//! outer by a fine midpoint rule; a result is measured moved back to the
//! origin. Right is within a thousandth of the shared part and the
//! tolerance over the band where the faces lie within twice it of one
//! another (a saddle of 1e-5 on the plate, 1e5 out and turned, is built
//! 1.6e-7 off its closed form, on `main` as with march-arms: within the
//! 1e-6 that band allows, where the curve may lie anywhere across it).

// Test code: a failure in a helper is a failed test.
#![allow(clippy::unwrap_used, clippy::panic, clippy::indexing_slicing)]

use craft3d_kernel::boolean::BooleanOp::{Intersect, Subtract, Union};
use craft3d_kernel::boolean::{VerifyOptions, boolean, verify};
use craft3d_kernel::primitives;
use craft3d_math::{Frame, Tolerance, Transform, Vec3};
use craft3d_testkit::trimmed::roofed_block;
use craft3d_topo::{Body, check, mass_properties};
use std::collections::BTreeMap;

fn tolerance(k: f64) -> Tolerance {
    Tolerance::new(1e-6 * k, 1e-9).unwrap()
}

/// The cubic Bernstein coefficients of `x²` over [-1, 1] (degree
/// elevation of `(2t − 1)²`).
const SQUARE: [f64; 4] = [1.0, -1.0 / 3.0, -1.0 / 3.0, 1.0];

/// The block under the roof `z = 1 + a (x² − y²)` over [-h, h]², times
/// `k`.
fn saddle_block(k: f64, a: f64, h: f64) -> Body {
    let mut heights = [[0.0; 4]; 4];
    for (i, row) in heights.iter_mut().enumerate() {
        for (j, z) in row.iter_mut().enumerate() {
            *z = k * (1.0 + a * h * h * (SQUARE[i] - SQUARE[j]));
        }
    }
    let frame = Frame::WORLD.at(Vec3::new(-h * k, -h * k, 0.0)).unwrap();
    roofed_block(&frame, 2.0 * h * k, 2.0 * h * k, heights, true)
        .unwrap()
        .body
}

/// The plate over [-2, 2]² from `1 + δ` to 1.5, times `k`.
fn plate(k: f64, delta: f64) -> Body {
    let frame = Frame::WORLD
        .at(Vec3::new(-2.0 * k, -2.0 * k, (1.0 + delta) * k))
        .unwrap();
    primitives::block(&frame, 4.0 * k, 4.0 * k, (0.5 - delta) * k).unwrap()
}

/// `∫∫ max(0, a (x² − y²) + c)` over [-1, 1]²: the inner integral exact,
/// the outer by the midpoint rule.
fn above(a: f64, c: f64) -> f64 {
    let inner = |y: f64| {
        let s = y * y - c / a;
        if s <= 0.0 {
            2.0 * a / 3.0 + 2.0 * (c - a * y * y)
        } else if s < 1.0 {
            2.0 * a * (1.0 / 3.0 - s + 2.0 / 3.0 * s * s.sqrt())
        } else {
            0.0
        }
    };
    const N: usize = 400_000;
    let step = 2.0 / N as f64;
    (0..N)
        .map(|i| inner(-1.0 + (i as f64 + 0.5) * step))
        .sum::<f64>()
        * step
}

/// The area of [-h, h]² over which the roof `a (x² − y²)` lies within
/// twice the tolerance (at 1, `2e-6`) of the height `c` (a grid of 400 by
/// 400): where the meeting curve may lie anywhere across the band of
/// places within the tolerance of both faces, and a result within the
/// tolerance of the truth may differ from it by the tolerance over it.
fn within_band(a: f64, c: f64, h: f64) -> f64 {
    const N: u32 = 400;
    let cell = 2.0 * h / f64::from(N);
    let mut count = 0_u32;
    for i in 0..N {
        let x = -h + (f64::from(i) + 0.5) * cell;
        for j in 0..N {
            let y = -h + (f64::from(j) + 0.5) * cell;
            count += u32::from((a * (x * x - y * y) - c).abs() <= 2e-6);
        }
    }
    f64::from(count) * cell * cell
}

fn placing(k: f64, offset: Vec3, turned: bool) -> Transform {
    let shift = Transform::translation(offset * k);
    if turned {
        let about = offset * k + Vec3::new(1.0, -2.0, 0.5) * k;
        shift.then(&Transform::rotation_about(about, Vec3::new(1.0, 2.0, 3.0), 0.7).unwrap())
    } else {
        shift
    }
}

#[derive(Default)]
struct Tally {
    right: usize,
    refused: BTreeMap<String, usize>,
    wrong: Vec<String>,
}

impl Tally {
    /// Every boolean of the block and the plate, against its closed form.
    fn ask(&mut self, a: f64, d: f64, k: f64, h: f64, offset: Vec3, turned: bool) {
        let tol = tolerance(k);
        let delta = d * 1e-6;
        let place = placing(k, offset, turned);
        let back = place.inverse().unwrap();
        let block = saddle_block(k, a, h).transformed(&place).unwrap();
        let slab = plate(k, delta).transformed(&place).unwrap();
        let k3 = k * k * k;
        // The roof over [-h, h]² is the saddle `a h²` over [-1, 1]².
        let shared = h * h * above(a * h * h, -delta);
        let (vb, vs) = (4.0 * h * h, 16.0 * (0.5 - delta));
        // Right: within a thousandth of the shared part, and the tolerance
        // over the band where the faces lie within it of one another.
        let allowed = 1e-3 * shared + 1e-6 * within_band(a, delta, h) + 1e-10;
        for (name, (x, y), op, expected) in [
            ("A∩B", (&block, &slab), Intersect, shared),
            ("A−B", (&block, &slab), Subtract, vb - shared),
            ("B−A", (&slab, &block), Subtract, vs - shared),
            ("A∪B", (&block, &slab), Union, vb + vs - shared),
        ] {
            let what = format!(
                "saddle a={a} d={d} k={k} h={h} off={} {} {name}",
                offset.length(),
                if turned { "turned" } else { "given" }
            );
            match boolean(x, y, op, &tol) {
                Err(e) => {
                    // (The words without the faces they name.)
                    let words = e.to_string();
                    let words = words.split(" (face").next().unwrap_or(&words).to_string();
                    *self.refused.entry(words).or_default() += 1;
                }
                Ok(r) => {
                    let defects = check(&r.body, &tol);
                    let violations = verify(x, y, op, &r.body, &tol, &VerifyOptions::default())
                        .map(|f| f.violations.len());
                    let volume = r
                        .body
                        .transformed(&back)
                        .ok()
                        .and_then(|b| mass_properties(&b).ok())
                        .map_or(f64::NAN, |m| m.volume / k3);
                    let off = volume - expected;
                    if defects.is_empty() && matches!(violations, Ok(0)) && off.abs() <= allowed {
                        self.right += 1;
                    } else {
                        self.wrong.push(format!(
                            "{what}: built {volume:.12} for {expected:.12} (the shared part {shared:.3e}, {allowed:.1e} allowed), {} defects, {:?} violations",
                            defects.len(),
                            violations.ok()
                        ));
                    }
                }
            }
        }
    }
}

/// The review's saddles (1e-2, 1e-3 and 1e-5) 0.9 tolerances above and
/// below the plate's bottom and on it, the roof over the patch and over
/// the review's box, at three scales, as given and turned, and 1e5 from
/// the origin: no wrong body.
#[test]
fn a_saddle_roof_against_a_plate_is_built_right_or_refused() {
    let mut tally = Tally::default();
    for a in [1e-2, 1e-3, 1e-5] {
        for d in [-0.9, 0.0, 0.9] {
            for h in [1.0, 1.1] {
                for turned in [false, true] {
                    for k in [1e-3, 1.0, 1e3] {
                        tally.ask(a, d, k, h, Vec3::ZERO, turned);
                    }
                    tally.ask(a, d, 1.0, h, Vec3::new(1.0, 0.7, 0.4) * 1e5, turned);
                }
            }
        }
    }
    let refused: usize = tally.refused.values().sum();
    println!(
        "saddle roof against a plate: {} right, {refused} refused {:?}",
        tally.right, tally.refused
    );
    assert!(
        tally.wrong.is_empty(),
        "wrong bodies:\n  {}",
        tally.wrong.join("\n  ")
    );
}
