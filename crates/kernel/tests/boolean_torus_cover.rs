//! Booleans on a torus face whose boundary crosses every circle around
//! the torus's axis and every circle around its tube
//! (docs/design/booleans.md › *A torus face that no circle misses*).
//!
//! Inside and outside on a torus face were told in a chart that cuts the
//! torus open along a circle its boundary does not cross, and where every
//! circle of both kinds is crossed there is no such chart: the boolean
//! refused, *"a face on a torus whose boundary crosses every circle
//! around its axis and every circle around its tube"* (130 refusals in 99
//! of 48 750 random designs, Heavy 46334163526). Such a face is now told
//! in the torus's cover (`boolean/unroll.rs`). The cases here are of that
//! kind, each refused in those words before:
//!
//! - a ring and a slab at a slant through its middle: what the slab keeps
//!   is a band with a hole in the torus's own sense (it goes around the
//!   axis and around the tube), bounded by two closed curves that each
//!   cross every circle; what it leaves is two caps;
//! - the same slab's two planes cut one after the other;
//! - two equal rings side by side with their axes parallel, a quarter of
//!   their size apart, through each other (random design 20784086, group
//!   2, reduced to its two rings);
//! - two equal fat rings about one centre (but for a hundredth), one
//!   turned a sixth of a turn about a line across both axes (random
//!   design 20824342, group 1: the first two instances of its pattern).
//!
//! Every result is held to `topo::check`, to the boolean's full check, to
//! the volumes its set algebra and its symmetry give (A = (A ∩ B) +
//! (A − B); the two caps of a slab through the centre are equal; a plane
//! through the centre halves the ring, whose volume is `2π² R r²`), and to
//! where the points of a grid lie by the closed forms (in a tube, between
//! two planes), at three scales, in the axes and turned out of them.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod boolean_common;

use boolean_common::{mass, shell_alone, tolerance, verified};
use craft3d_geom::Surface;
use craft3d_kernel::boolean::BooleanOp::{self, Intersect, Subtract, Union};
use craft3d_kernel::boolean::probe::{OnFace, Probe};
use craft3d_kernel::boolean::{Place, boolean, classify_points};
use craft3d_kernel::primitives;
use craft3d_math::Portable;
use craft3d_math::{Frame, Tolerance, Vec3};
use craft3d_topo::{Body, check};
use std::f64::consts::{PI, TAU};

/// The scales the cases run at (the tolerance scales along).
const AT: [f64; 3] = [1e-3, 1.0, 1e3];

/// The frames a case is built in: the world's, and one turned and moved
/// out of the axes.
fn frames(k: f64) -> [Frame; 2] {
    [
        Frame::WORLD,
        Frame::new(
            Vec3::new(3.0, -2.0, 1.5) * k,
            Vec3::new(0.3, -0.4, 0.8),
            Vec3::new(1.0, 0.2, 0.0),
        )
        .unwrap(),
    ]
}

#[track_caller]
fn op(a: &Body, b: &Body, op: BooleanOp, tol: &Tolerance, what: &str) -> Body {
    let body = match boolean(a, b, op, tol) {
        Ok(r) => r.body,
        Err(e) => panic!("{what}: {op:?}: {e}"),
    };
    assert_eq!(check(&body, tol), [], "{what}: {op:?}");
    verified(a, b, op, &body, tol, what);
    body
}

/// How far `p` is outside the tube of the ring about `frame`'s z axis
/// (negative inside it).
fn outside_tube(frame: &Frame, major: f64, minor: f64, p: Vec3) -> f64 {
    let (x, y, z) = frame.local(p);
    (x.phypot(y) - major).phypot(z) - minor
}

/// The points of an `n³` grid through the cube of half side `reach`
/// about `centre` that are further than `clear` from every surface
/// (`gaps` gives a point's distances from them, signed or not).
fn grid(
    n: usize,
    centre: Vec3,
    reach: f64,
    clear: f64,
    gaps: &dyn Fn(Vec3) -> Vec<f64>,
) -> Vec<Vec3> {
    let at = |i: usize| -reach + 2.0 * reach * (i as f64 + 0.5) / n as f64;
    let mut points = Vec::new();
    for i in 0..n {
        for j in 0..n {
            for l in 0..n {
                let p = centre + Vec3::new(at(i), at(j), at(l));
                if gaps(p).iter().all(|gap| gap.abs() > clear) {
                    points.push(p);
                }
            }
        }
    }
    points
}

/// Every point is inside `body` exactly when `inside` says so.
#[track_caller]
fn placed_as(
    body: &Body,
    points: &[Vec3],
    tol: &Tolerance,
    inside: &dyn Fn(Vec3) -> bool,
    what: &str,
) {
    let found = classify_points(body, points, tol).unwrap();
    let mut wrong = Vec::new();
    let mut within = 0;
    for (p, place) in points.iter().zip(&found) {
        let is = match place {
            Place::Inside => true,
            Place::Outside => false,
            other => panic!("{what}: {p:?} is {other:?}"),
        };
        within += usize::from(is);
        if is != inside(*p) {
            wrong.push(*p);
        }
    }
    assert!(
        wrong.is_empty(),
        "{what}: {} of {} points placed wrong, the first {:?}",
        wrong.len(),
        points.len(),
        wrong.first()
    );
    assert!(within > 0, "{what}: no point of the grid is inside");
}

/// How many loops each face on a torus has, in ascending order.
fn torus_loops(body: &Body) -> Vec<usize> {
    let mut loops: Vec<usize> = body
        .faces
        .iter()
        .filter(|f| matches!(f.surface, Surface::Torus(_)))
        .map(|f| f.loops.len())
        .collect();
    loops.sort_unstable();
    loops
}

/// `a + b = whole` to what the areas allow at the tolerance.
#[track_caller]
fn adds_up(a: &Body, b: &Body, whole: f64, tol: &Tolerance, what: &str) {
    let (ma, mb) = (mass(a), mass(b));
    let band = 4.0 * tol.linear * (ma.area + mb.area) + 1e-9 * whole.abs();
    let total = ma.volume + mb.volume;
    assert!(
        (total - whole).abs() <= band,
        "{what}: {} + {} = {total} against {whole} (band {band})",
        ma.volume,
        mb.volume
    );
}

/// The slab between the planes `half` either side of the plane through
/// the origin of `world` whose normal is its z axis leant by `tilt`
/// towards −y: the slab's normal, and the block from `low` to `high`
/// along it, wide enough to hold a ring of size 13 `k`.
fn slanted(world: &Frame, tilt: f64, low: f64, high: f64, k: f64) -> (Vec3, Body) {
    let (sin, cos) = tilt.psin_cos();
    let normal = world.vector(0.0, -sin, cos);
    let across = world.vector(0.0, cos, sin);
    let wide = 20.0 * k;
    let corner = world.origin() - world.x() * wide - across * wide + normal * low;
    let frame = Frame::new(corner, normal, world.x()).unwrap();
    (
        normal,
        primitives::block(&frame, 2.0 * wide, 2.0 * wide, high - low).unwrap(),
    )
}

/// The tilts and half thicknesses of the slabs: at each, no circle around
/// the ring's axis and none around its tube misses both planes' curves,
/// and neither plane touches the ring (a plane at the tilt `t` does at
/// `10 sin t ± 3` from the centre: 0.26 and 6.26, 1.23 and 7.23).
const SLABS: [(f64, f64); 2] = [(19.0, 1.0), (25.0, 2.0)];

#[test]
fn a_slanted_slab_through_a_ring() {
    for k in AT {
        for (turned, world) in frames(k).into_iter().enumerate() {
            for (degrees, half) in SLABS {
                let tol = tolerance(k);
                let what = format!("slab at {degrees} degrees, scale {k}, frame {turned}");
                let (major, minor) = (10.0 * k, 3.0 * k);
                let half = half * k;
                let ring = primitives::torus(&world, major, minor).unwrap();
                let (normal, slab) = slanted(&world, degrees.to_radians(), -half, half, k);
                let whole = mass(&ring).volume;
                let exact = 2.0 * PI * PI * major * minor * minor;
                assert!((whole - exact).abs() < 1e-9 * exact, "{what}: {whole}");

                let band = op(&ring, &slab, Intersect, &tol, &what);
                let caps = op(&ring, &slab, Subtract, &tol, &what);
                // The band is one face of the torus with two rims; each
                // cap one with one.
                assert_eq!(torus_loops(&band), [2], "{what}: the band");
                assert_eq!(torus_loops(&caps), [1, 1], "{what}: the caps");
                adds_up(&band, &caps, whole, &tol, &what);
                // The ring is the same seen from the other side of its
                // centre, and so is the slab: the caps are equal.
                assert_eq!(caps.shells.len(), 2, "{what}: two caps");
                let (one, other) = (
                    mass(&shell_alone(&caps, 0)).volume,
                    mass(&shell_alone(&caps, 1)).volume,
                );
                assert!(
                    (one - other).abs() <= 1e-6 * whole,
                    "{what}: caps of {one} and {other}"
                );

                let height = |p: Vec3| (p - world.origin()).dot(normal);
                let gaps = |p: Vec3| {
                    vec![
                        outside_tube(&world, major, minor, p),
                        height(p) - half,
                        height(p) + half,
                    ]
                };
                let points = grid(11, world.origin(), 13.5 * k, 1e-3 * k, &gaps);
                let in_tube = |p: Vec3| outside_tube(&world, major, minor, p) < 0.0;
                placed_as(
                    &band,
                    &points,
                    &tol,
                    &|p| in_tube(p) && height(p).abs() < half,
                    &what,
                );
                placed_as(
                    &caps,
                    &points,
                    &tol,
                    &|p| in_tube(p) && height(p).abs() > half,
                    &what,
                );

                // The band's face itself: every point of the torus is on
                // it exactly when it lies between the planes.
                let face = band
                    .faces
                    .iter()
                    .position(|f| matches!(f.surface, Surface::Torus(_)))
                    .unwrap();
                let probe = Probe::new(&band, &tol).unwrap();
                let (mut on, mut off) = (0, 0);
                for i in 0..36 {
                    for j in 0..18 {
                        let (u, v) = (
                            0.01 + TAU * f64::from(i) / 36.0,
                            0.02 + TAU * f64::from(j) / 18.0,
                        );
                        let reach = major + minor * v.pcos();
                        let p = world.point(reach * u.pcos(), reach * u.psin(), minor * v.psin());
                        if (height(p).abs() - half).abs() < 1e-3 * k {
                            continue;
                        }
                        let expected = if height(p).abs() < half {
                            on += 1;
                            OnFace::In
                        } else {
                            off += 1;
                            OnFace::Out
                        };
                        assert_eq!(
                            probe.on_face(face, p).unwrap(),
                            expected,
                            "{what}: the torus at ({u}, {v})"
                        );
                    }
                }
                assert!(on > 20 && off > 100, "{what}: {on} on, {off} off");
            }
        }
    }
}

#[test]
fn a_ring_cut_by_two_slanted_planes_in_turn() {
    for k in AT {
        for (turned, world) in frames(k).into_iter().enumerate() {
            for (degrees, half) in SLABS {
                let tol = tolerance(k);
                let what = format!("two planes at {degrees} degrees, scale {k}, frame {turned}");
                let (major, minor) = (10.0 * k, 3.0 * k);
                let half = half * k;
                let tilt = degrees.to_radians();
                let ring = primitives::torus(&world, major, minor).unwrap();
                let whole = mass(&ring).volume;
                let (_, above) = slanted(&world, tilt, half, 20.0 * k, k);
                let (_, below) = slanted(&world, tilt, -20.0 * k, -half, k);
                // The first plane's curves leave circles of the torus
                // clear; with the second's none is.
                let first = op(&ring, &above, Subtract, &tol, &what);
                let second = op(&first, &below, Subtract, &tol, &what);
                assert_eq!(torus_loops(&second), [2], "{what}");
                // The two caps are equal (the ring and the planes are the
                // same seen from the other side of the centre), so what
                // both cuts leave is twice what the first leaves, less
                // the ring.
                let (v1, v2) = (mass(&first).volume, mass(&second).volume);
                let band =
                    4.0 * tol.linear * (mass(&first).area + mass(&second).area) + 1e-9 * whole;
                assert!(
                    (v2 - (2.0 * v1 - whole)).abs() <= band,
                    "{what}: {v2} against 2 × {v1} − {whole} (band {band})"
                );
                // A plane through the centre halves the ring.
                let (_, over) = slanted(&world, tilt, 0.0, 20.0 * k, k);
                let halved = op(&ring, &over, Subtract, &tol, &what);
                let exact = PI * PI * major * minor * minor;
                let v = mass(&halved).volume;
                assert!(
                    (v - exact).abs() <= 4.0 * tol.linear * mass(&halved).area + 1e-9 * exact,
                    "{what}: half the ring is {v} against {exact}"
                );
            }
        }
    }
}

/// The union and the common part of two bodies, each held to the checks,
/// to the set algebra's volumes (`A ∪ B + A ∩ B = A + B`) and to where a
/// grid's points lie: `gaps` gives a point's signed distances outside `a`
/// and `b`.
#[allow(clippy::too_many_arguments)]
fn joined_and_common(
    a: &Body,
    b: &Body,
    centre: Vec3,
    reach: f64,
    k: f64,
    tol: &Tolerance,
    gaps: &dyn Fn(Vec3) -> [f64; 2],
    what: &str,
) {
    let (va, vb) = (mass(a).volume, mass(b).volume);
    let union = op(a, b, Union, tol, what);
    let common = op(a, b, Intersect, tol, what);
    adds_up(&union, &common, va + vb, tol, what);
    let points = grid(11, centre, reach, 1e-3 * k, &|p| gaps(p).to_vec());
    let within = |p: Vec3| gaps(p).map(|gap| gap < 0.0);
    placed_as(&union, &points, tol, &|p| within(p) != [false, false], what);
    placed_as(&common, &points, tol, &|p| within(p) == [true, true], what);
}

/// Random design 20784086, group 2: a ring of radii 5 and 2.5 and its
/// copy moved by (2.5, 1.25, 0) across the axis, united. Each ring's face
/// is cut by the other's into pieces whose boundaries, together, no
/// circle of the torus misses. The rings' top circles cross in two
/// points, and so do their bottom ones: the rings touch there, on the
/// same side of one plane, which the union and the common part pass
/// through as a corner of four faces, while either ring less the other
/// would be two parts that meet in those points, refused as zero
/// thickness as it must be.
#[test]
fn two_rings_side_by_side_through_each_other() {
    for k in AT {
        for (turned, world) in frames(k).into_iter().enumerate() {
            let tol = tolerance(k);
            let what = format!("two rings side by side, scale {k}, frame {turned}");
            let (major, minor) = (5.0 * k, 2.5 * k);
            let beside = world.at(world.point(2.5 * k, 1.25 * k, 0.0)).unwrap();
            let a = primitives::torus(&world, major, minor).unwrap();
            let b = primitives::torus(&beside, major, minor).unwrap();
            joined_and_common(
                &a,
                &b,
                world.point(1.25 * k, 0.625 * k, 0.0),
                9.5 * k,
                k,
                &tol,
                &|p| {
                    [
                        outside_tube(&world, major, minor, p),
                        outside_tube(&beside, major, minor, p),
                    ]
                },
                &what,
            );
            for (target, tool) in [(&a, &b), (&b, &a)] {
                let refused = match boolean(target, tool, Subtract, &tol) {
                    Ok(_) => panic!("{what}: one ring less the other is built"),
                    Err(e) => e.to_string(),
                };
                assert!(
                    refused.contains("zero thickness"),
                    "{what}: one ring less the other: {refused}"
                );
            }
        }
    }
}

/// Random design 20824342, group 1 (the first two instances of its
/// pattern, which it joins): a fat ring of radii 12.5 and 7.5 about the y
/// axis and the same ring turned a sixth of a turn about the line along z
/// through a point 0.0152 from its centre.
#[test]
fn two_fat_rings_turned_against_each_other() {
    for k in AT {
        for (turned, world) in frames(k).into_iter().enumerate() {
            let tol = tolerance(k);
            let what = format!("two fat rings turned, scale {k}, frame {turned}");
            let (major, minor) = (12.5 * k, 7.5 * k);
            let pivot = 0.015_184_835_666_836_705 * k;
            let (sin, cos) = (TAU / 6.0).psin_cos();
            let first = Frame::new(
                world.origin(),
                world.vector(0.0, 1.0, 0.0),
                world.vector(1.0, 0.0, 0.0),
            )
            .unwrap();
            // Turned about the line along z through (pivot, 0, 0): the
            // centre goes to pivot (1 − cos, −sin, 0), the axis y to
            // (−sin, cos, 0) and x to (cos, sin, 0).
            let second = Frame::new(
                world.point(pivot * (1.0 - cos), -pivot * sin, 0.0),
                world.vector(-sin, cos, 0.0),
                world.vector(cos, sin, 0.0),
            )
            .unwrap();
            let a = primitives::torus(&first, major, minor).unwrap();
            let b = primitives::torus(&second, major, minor).unwrap();
            joined_and_common(
                &a,
                &b,
                world.origin(),
                21.0 * k,
                k,
                &tol,
                &|p| {
                    [
                        outside_tube(&first, major, minor, p),
                        outside_tube(&second, major, minor, p),
                    ]
                },
                &what,
            );
        }
    }
}
