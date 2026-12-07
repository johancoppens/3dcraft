//! [`Surface::clear_of`], the proof that a point keeps clear of a surface:
//! never proven where a point of the surface is nearer (on the sweep's
//! sheets: lopsided, stretched or clustered knots, weights from 1e-3 to
//! 1e3, turned, far from the origin; on a strip wound many turns, a point
//! of one turn asked about the next; on a wavy sheet), proven for a point
//! off a wavy sheet asked for its distance less a hundred-thousandth of
//! the sheet (what a face's measure asks), within its work; the same
//! answer every time and on a clone; hostile input unproven, never a
//! panic.

use super::project_sweep::{Random, point_near, sheets};
use super::{CLEAR_MOST_WORK, Clear, Plane, Surface};
use crate::NurbsSurface;
use craft3d_math::{Frame, Portable, Vec3};

/// The least distance from `p` of the surface at `n + 1` × `n + 1`
/// parameters evenly over its domain: a point of the surface that near.
fn sampled_least(surface: &Surface, p: Vec3, n: usize) -> f64 {
    let ((u0, u1), (v0, v1)) = surface.domain();
    let mut least = f64::INFINITY;
    for i in 0..=n {
        for j in 0..=n {
            let u = u0 + (u1 - u0) * i as f64 / n as f64;
            let v = v0 + (v1 - v0) * j as f64 / n as f64;
            least = least.min(surface.eval(u, v).distance(p));
        }
    }
    least
}

/// `clear_of`, held to its work bound.
fn clear(surface: &Surface, p: Vec3, distance: f64, toward: Vec3) -> Clear {
    let found = surface.clear_of(p, distance, toward);
    assert!(
        found.work <= CLEAR_MOST_WORK + 5,
        "work {} past the bound",
        found.work
    );
    found
}

/// Clamped uniform cubic knots for `n` control points.
fn knots(n: usize) -> Vec<f64> {
    let mut k = vec![0.0; 4];
    k.extend((1..n - 3).map(|i| i as f64));
    k.extend([(n - 3) as f64; 4]);
    k
}

/// A wavy bicubic sheet of `n` × `n` control points (as the review of the
/// measure's foot built it, 2026-12-07), `k` its scale.
fn wavy(frame: &Frame, k: f64, n: usize) -> Surface {
    let mut ctrl = Vec::with_capacity(n * n);
    for i in 0..n {
        for j in 0..n {
            let (x, y) = (i as f64, j as f64);
            let z = 0.8 * (0.7 * x).psin() * (0.5 * y).pcos();
            ctrl.push(frame.point(x * k, y * k, z * k));
        }
    }
    Surface::Nurbs(
        NurbsSurface::new(3, 3, knots(n), knots(n), n, n, ctrl, vec![1.0; n * n]).unwrap(),
    )
}

/// A strip wound `turns` turns (radii 4 to 6, pitch 0.7, 12 control points
/// a turn), `k` its scale.
fn wound(frame: &Frame, k: f64, turns: usize) -> Surface {
    const PER_TURN: usize = 12;
    let n = turns * PER_TURN;
    let row = |r: f64| {
        (0..n).map(move |i| {
            let t = i as f64 / PER_TURN as f64;
            let (s, c) = (std::f64::consts::TAU * t).psin_cos();
            frame.point(r * c * k, r * s * k, 0.7 * t * k)
        })
    };
    let ctrl: Vec<Vec3> = row(4.0).chain(row(6.0)).collect();
    Surface::Nurbs(
        NurbsSurface::new(
            1,
            3,
            vec![0.0, 0.0, 1.0, 1.0],
            knots(n),
            2,
            n,
            ctrl,
            vec![1.0; 2 * n],
        )
        .unwrap(),
    )
}

fn frames(k: f64) -> [Frame; 2] {
    [
        Frame::WORLD,
        Frame::new(
            Vec3::new(3.0 * k, -2.0 * k, 1.5 * k),
            Vec3::new(0.3, -0.5, 0.8),
            Vec3::new(0.9, 0.4, 0.1),
        )
        .unwrap(),
    ]
}

/// Never proven where a point of the surface is nearer than asked: on
/// every sheet of the sweep, points near it at two heights, asked about a
/// distance a little past that of the projection's point and of the
/// nearest of a grid of samples. Asked about half of it, what is proven
/// is counted.
#[test]
fn it_never_proves_a_point_clear_of_a_surface_with_a_nearer_point() {
    let mut random = Random(7);
    let (mut asked, mut proven_half) = (0_usize, 0_usize);
    for (kind, how, _, sheet) in sheets("plane,cylinder,sphere,pin", &[1.0], &mut random) {
        let surface = &sheet.surface;
        for lift in [1e-3, 0.3] {
            for _ in 0..2 {
                let (p, _) = point_near(&sheet, lift, &mut random);
                let what = format!("{kind} {how}, lift {lift}");
                let least = sampled_least(surface, p, 24);
                let projected = surface
                    .project(p)
                    .map(|(u, v)| surface.eval(u, v))
                    .unwrap_or(p);
                let own = projected.distance(p);
                for near in [least, own] {
                    if !near.is_finite() {
                        continue;
                    }
                    let past = near * (1.0 + 1e-9);
                    let found = clear(surface, p, past, projected);
                    assert!(
                        !found.proven,
                        "{what}: proven clear of {past:e}, with a point {near:e} away"
                    );
                }
                let half = 0.5 * least.min(own);
                if half.is_finite() && half > 0.0 {
                    asked += 1;
                    if clear(surface, p, half, projected).proven {
                        proven_half += 1;
                    }
                }
            }
        }
    }
    println!("asked about half the distance: {asked}, proven {proven_half}");
    assert!(asked > 0);
}

/// What a face's measure asks: a point `h` off a wavy sheet along its
/// normal over an inner point, at 10 and 300 hundred-thousandths of the
/// sheet, is proven clear of the distance less one hundred-thousandth,
/// within the work, at three scales and two frames; and never where the
/// distance is past the nearest sample. (Half of them at least proven, or
/// the proof does not tell the measure's common case.)
#[test]
fn a_point_off_a_wavy_sheet_is_proven_clear_of_its_distance_less_the_reach() {
    let mut random = Random(11);
    let (mut asked, mut proven, mut most) = (0_usize, 0_usize, 0_u64);
    for k in [1e-3, 1.0, 1e3] {
        for frame in frames(k) {
            for n in [12, 40] {
                let surface = wavy(&frame, k, n);
                let d = (n - 3) as f64;
                let reach = 1e-5 * (d * k) * std::f64::consts::SQRT_2;
                for lifts in [10.0, 300.0] {
                    for _ in 0..6 {
                        let (u, v) = (random.between(0.1, 0.9) * d, random.between(0.1, 0.9) * d);
                        let (s, su, sv) = surface.derivatives(u, v);
                        let normal = su.cross(sv).normalized().unwrap();
                        let h = lifts * reach;
                        let p = s + normal * h;
                        let found = clear(&surface, p, h - reach, s);
                        asked += 1;
                        most = most.max(found.work);
                        if found.proven {
                            proven += 1;
                        }
                        let least = sampled_least(&surface, p, 3 * n);
                        assert!(
                            !clear(&surface, p, least * (1.0 + 1e-9), s).proven,
                            "proven past the nearest sample, {least:e}"
                        );
                    }
                }
            }
        }
    }
    println!("off a wavy sheet: {proven} of {asked} proven, the most work {most}");
    assert!(
        proven * 2 >= asked,
        "{proven} of {asked} proven: the proof does not tell the measure's common case"
    );
}

/// On a strip wound many turns, a point of one turn asked about the
/// point a turn away (where a projection that settled on the next turn
/// would put it): never proven, the point's own turn is nearer.
#[test]
fn a_point_asked_about_the_next_turn_of_a_wound_strip_is_not_proven_clear() {
    for k in [1e-3, 1.0, 1e3] {
        for frame in frames(k) {
            let surface = wound(&frame, k, 12);
            let ((_, _), (v0, v1)) = surface.domain();
            for step in 1..10 {
                let v = v0 + (v1 - v0) * f64::from(step) / 10.0;
                let p = surface.eval(0.5, v);
                // The same place a turn on: twelve spans along.
                let next = (v + 12.0).min(v1);
                let other = surface.eval(0.5, next);
                let off = other.distance(p);
                let found = clear(&surface, p, off - 1e-5 * k, other);
                assert!(!found.proven, "k {k}, v {v}: proven clear of the next turn");
            }
        }
    }
}

/// The same answer asked twice, on a clone made before the tree was, and
/// on a surface made afresh from the same numbers.
#[test]
fn the_answer_is_the_same_every_time() {
    let make = || wavy(&Frame::WORLD, 1.0, 12);
    let surface = make();
    let clone = surface.clone();
    let (s, su, sv) = surface.derivatives(4.0, 5.0);
    let p = s + su.cross(sv).normalized().unwrap() * 2e-3;
    let first = surface.clear_of(p, 1.5e-3, s);
    println!("{first:?}");
    assert_eq!(surface.clear_of(p, 1.5e-3, s), first);
    assert_eq!(clone.clear_of(p, 1.5e-3, s), first);
    assert_eq!(make().clear_of(p, 1.5e-3, s), first);
}

/// Hostile input: unproven, never a panic; a distance of nothing or less
/// proven with no work; an analytic surface not answered.
#[test]
fn hostile_input_is_not_proven_and_never_panics() {
    let surface = wavy(&Frame::WORLD, 1.0, 12);
    let s = surface.eval(4.0, 5.0);
    let p = s + Vec3::Z * 0.01;
    for (point, distance, toward) in [
        (Vec3::new(f64::NAN, 0.0, 0.0), 1e-3, s),
        (Vec3::new(f64::INFINITY, 0.0, 0.0), 1e-3, s),
        (p, f64::NAN, s),
        (p, f64::INFINITY, s),
        (p, 1e300, s),
        (p, 1e-3, Vec3::new(f64::NAN, 0.0, 0.0)),
        (p, 1e-3, p),
    ] {
        let found = clear(&surface, point, distance, toward);
        if !distance.is_finite() || !point.is_finite() || distance > 1.0 {
            assert!(!found.proven, "{point:?} {distance:e}: {found:?}");
        }
    }
    for distance in [0.0, -1.0, f64::NEG_INFINITY] {
        assert_eq!(
            surface.clear_of(p, distance, s),
            Clear {
                proven: true,
                work: 0
            }
        );
    }
    let plane = Surface::Plane(Plane::new(Frame::WORLD));
    assert!(!plane.clear_of(Vec3::Z, 0.5, Vec3::ZERO).proven);
}
