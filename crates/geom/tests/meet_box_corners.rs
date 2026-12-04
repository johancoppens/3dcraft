//! Every crossing inside a box lies on a curve the intersection returns,
//! or the intersection refuses: pairs whose curves the box cuts, its
//! corners and sides passing through the curves between the points a march
//! put on them (docs/design/geometry.md › *A curve through a corner of the
//! box between two of its points*).
//!
//! The crossings are found here, independently of the marcher: along the
//! iso-lines of one surface's parameters, the sign of the other's implicit
//! distance (closed form), each change bisected. Each is held to the
//! nearest point of the returned curves (their samples, then a golden
//! search on the curve), within what two surfaces crossing at the angle
//! there leave a curve within the tolerance of both:
//! `2 tol + 2 tol / sin θ`. Every curve lies inside the box and on both
//! surfaces. Two equal rings moved square to their axes (the review of
//! 2026-12-03 found the march's curves leaving out crossings in boxes that
//! cut them), and pairs with the same shape of crossing: a ring and a
//! cylinder, a ring and a ball, two cones, two cylinders, a patch and a
//! cylinder. At scales 1e-3, 1 and 1e3, in a tilted frame and a turned one.

// Test code: a failure in a helper is a failed test.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_math::Portable;
mod common;

use common::*;
use craft3d_geom::intersect::{Meeting, SurfaceMeeting, meet_surfaces};
use craft3d_geom::{BezierPatch, Surface};
use craft3d_math::{Bbox3, Frame, Tolerance, Vec3};
use std::collections::BTreeMap;
use std::f64::consts::TAU;

/// The signed distance from `p` to an analytic surface (for a cone a
/// function with the same zero set and sign, its radial gap).
fn implicit(surface: &Surface, p: Vec3) -> f64 {
    match surface {
        Surface::Plane(s) => s.frame().local(p).2,
        Surface::Cylinder(s) => {
            let (x, y, _) = s.frame().local(p);
            x.phypot(y) - s.radius()
        }
        Surface::Cone(s) => {
            let (x, y, z) = s.frame().local(p);
            x.phypot(y) - (s.radius() + z * s.half_angle().ptan())
        }
        Surface::Sphere(s) => p.distance(s.frame().origin()) - s.radius(),
        Surface::Torus(s) => {
            let (x, y, z) = s.frame().local(p);
            (x.phypot(y) - s.radii().0).phypot(z) - s.radii().1
        }
        _ => panic!("the crossings are scanned against an analytic surface"),
    }
}

/// A pair: `a` is scanned along its iso-lines over `domain`, `b` is
/// analytic; `size` is how large the boxes are made.
struct Pair {
    label: String,
    a: Surface,
    b: Surface,
    domain: ((f64, f64), (f64, f64)),
    size: f64,
}

/// The crossings of `b` on `a`: along `n` lines of each parameter, each
/// change of sign of `b`'s implicit distance bisected.
fn crossings(pair: &Pair, n: usize) -> Vec<Vec3> {
    let ((u0, u1), (v0, v1)) = pair.domain;
    let f = |u: f64, v: f64| implicit(&pair.b, pair.a.eval(u, v));
    let mut out = Vec::new();
    let steps = 2 * n;
    for along_u in [false, true] {
        for i in 0..n {
            let fixed = (i as f64 + 0.37) / n as f64;
            let place = |s: f64| {
                if along_u {
                    (u0 + (u1 - u0) * s, v0 + (v1 - v0) * fixed)
                } else {
                    (u0 + (u1 - u0) * fixed, v0 + (v1 - v0) * s)
                }
            };
            let g = |s: f64| {
                let (u, v) = place(s);
                f(u, v)
            };
            let mut prev = g(0.0);
            for k in 1..=steps {
                let s = k as f64 / steps as f64;
                let here = g(s);
                if (prev < 0.0) != (here < 0.0) {
                    let (mut lo, mut hi) = (s - 1.0 / steps as f64, s);
                    for _ in 0..64 {
                        let mid = 0.5 * (lo + hi);
                        if (g(mid) < 0.0) == (prev < 0.0) {
                            lo = mid;
                        } else {
                            hi = mid;
                        }
                    }
                    let (u, v) = place(0.5 * (lo + hi));
                    out.push(pair.a.eval(u, v));
                }
                prev = here;
            }
        }
    }
    out
}

fn golden(f: &dyn Fn(f64) -> f64, mut a: f64, mut b: f64) -> f64 {
    let g = 0.618_033_988_749_894_9;
    let mut c = b - g * (b - a);
    let mut d = a + g * (b - a);
    let (mut fc, mut fd) = (f(c), f(d));
    for _ in 0..90 {
        if fc < fd {
            b = d;
            d = c;
            fd = fc;
            c = b - g * (b - a);
            fc = f(c);
        } else {
            a = c;
            c = d;
            fc = fd;
            d = a + g * (b - a);
            fd = f(d);
        }
    }
    fc.min(fd)
}

/// The meeting's curves sampled, to find the nearest point of them.
struct Near<'a> {
    m: &'a Meeting,
    samples: Vec<Vec<(f64, Vec3)>>,
}

impl<'a> Near<'a> {
    fn of(m: &'a Meeting) -> Self {
        let n = 1000;
        let samples = m
            .curves
            .iter()
            .map(|c| {
                let (t0, t1) = c.range;
                (0..=n)
                    .map(|k| {
                        let t = t0 + (t1 - t0) * k as f64 / n as f64;
                        (t, c.curve.eval(t))
                    })
                    .collect()
            })
            .collect();
        Near { m, samples }
    }

    /// The distance from `p` to the nearest curve or point: below
    /// `enough`, as soon as a sample or a chord shows it; otherwise the
    /// least of a golden search about the nearest sample of each curve and
    /// about its ends (one point on a closed curve).
    fn distance(&self, p: Vec3, enough: f64) -> f64 {
        let mut best = self
            .m
            .points
            .iter()
            .map(|q| q.distance(p))
            .fold(f64::INFINITY, f64::min);
        for (curve, pts) in self.m.curves.iter().zip(&self.samples) {
            let (mut kb, mut db) = (0_usize, f64::INFINITY);
            for (k, (_, q)) in pts.iter().enumerate() {
                let d = q.distance(p);
                if d < db {
                    (kb, db) = (k, d);
                }
            }
            best = best.min(db);
            if best <= enough {
                return best;
            }
            let n = pts.len() - 1;
            let f = |t: f64| curve.curve.eval(t).distance(p);
            for k in [kb, 0, n] {
                if k > 0 {
                    best = best.min(golden(&f, pts[k - 1].0, pts[k].0));
                }
                if k < n {
                    best = best.min(golden(&f, pts[k].0, pts[k + 1].0));
                }
            }
        }
        best
    }
}

/// The sine of the angle between the two surfaces at `p`.
fn sine_at(pair: &Pair, p: Vec3) -> f64 {
    match (normal_at(&pair.a, p), normal_at(&pair.b, p)) {
        (Some(na), Some(nb)) => na.cross(nb).length(),
        _ => 0.0,
    }
}

/// How far a point of a curve may be from a surface: its deviation, and
/// for a cone's radial gap that over the cosine of its half-angle.
fn off(surface: &Surface, p: Vec3) -> f64 {
    match surface {
        Surface::Cone(c) => implicit(surface, p).abs() * c.half_angle().pcos(),
        Surface::Bezier(_) | Surface::Nurbs(_) => distance(surface, p),
        _ => implicit(surface, p).abs(),
    }
}

enum Outcome {
    Whole { asked: usize },
    Refused(String),
}

/// The pair asked in `within`: complete (every crossing of `scan` inside
/// it lies on a curve) or refused; never less than the whole crossing.
fn asked(pair: &Pair, scan: &[Vec3], within: &Bbox3, t: &Tolerance, what: &str) -> Outcome {
    let m = match meet_surfaces(&pair.a, &pair.b, within, t) {
        Ok(SurfaceMeeting::Meets(m)) => m,
        Ok(SurfaceMeeting::None) => Meeting {
            curves: Vec::new(),
            points: Vec::new(),
        },
        Ok(other) => panic!("{what}: {other:?}"),
        Err(e) => return Outcome::Refused(e.to_string()),
    };
    for (i, c) in m.curves.iter().enumerate() {
        let (t0, t1) = c.range;
        for k in 0..=64 {
            let p = c.curve.eval(t0 + (t1 - t0) * f64::from(k) / 64.0);
            assert!(
                within.contains(p, 2.0 * t.linear),
                "{what}: curve {i} leaves the box at {p:?}"
            );
            let bound = c.deviation + 1e-3 * t.linear;
            assert!(
                off(&pair.a, p) <= bound && off(&pair.b, p) <= bound,
                "{what}: curve {i} off a surface at {p:?}: {} and {}",
                off(&pair.a, p),
                off(&pair.b, p)
            );
        }
    }
    let near = Near::of(&m);
    let mut asked = 0;
    for &p in scan {
        if !within.contains(p, -4.0 * t.linear) {
            continue;
        }
        asked += 1;
        let allowed = 2.0 * t.linear + 2.0 * t.linear / sine_at(pair, p).max(1e-12);
        let d = near.distance(p, allowed);
        assert!(
            d <= allowed,
            "{what}: the surfaces cross at {p:?}, {:.3e} tolerances from every curve of {} (allowed {:.3e})",
            d / t.linear,
            m.curves.len(),
            allowed / t.linear
        );
    }
    Outcome::Whole { asked }
}

/// Two equal rings, the second the first moved `2c` along `turn` in its
/// plane (its axis reversed where `flip`), in `f`.
fn rings(f: &Frame, s: f64, (major, minor, c): (f64, f64, f64), turn: f64, flip: bool) -> Pair {
    let toward = f.vector(turn.pcos(), turn.psin(), 0.0);
    let axis = if flip { f.z() * -1.0 } else { f.z() };
    let x2 = f.z().cross(toward).normalized().unwrap();
    let second = Frame::new(f.origin() + toward * (2.0 * c * s), axis, x2).unwrap();
    Pair {
        label: format!("rings R {major} r {minor} c {c} turn {turn} flip {flip}"),
        a: torus(*f, major * s, minor * s),
        b: torus(second, major * s, minor * s),
        domain: ((0.0, TAU), (0.0, TAU)),
        size: minor * s,
    }
}

/// The other pairs, in `f` at scale `s`.
fn others(f: &Frame, s: f64) -> Vec<Pair> {
    let at = |x: f64, y: f64, z: f64, axis: Vec3, xdir: Vec3| {
        Frame::new(
            f.point(x * s, y * s, z * s),
            f.vector(axis.x, axis.y, axis.z),
            f.vector(xdir.x, xdir.y, xdir.z),
        )
        .unwrap()
    };
    let up = Vec3::new(0.0, 0.0, 1.0);
    let ex = Vec3::new(1.0, 0.0, 0.0);
    // A patch bumped in its middle, lying across a cylinder.
    let mut ctrl = Vec::new();
    for i in 0..4 {
        for j in 0..4 {
            let bump = if (1..3).contains(&i) && (1..3).contains(&j) {
                1.6
            } else {
                -0.4
            };
            ctrl.push(f.point(
                (-3.0 + 2.0 * i as f64) * s,
                (-3.0 + 2.0 * j as f64) * s,
                bump * s,
            ));
        }
    }
    let patch = Surface::Bezier(BezierPatch::new(3, 3, ctrl).unwrap());
    vec![
        Pair {
            label: "a ring and a cylinder through its tube".into(),
            a: torus(at(0.0, 0.0, 0.0, up, ex), 3.0 * s, 1.0 * s),
            b: cylinder(at(3.1, 0.2, 0.0, Vec3::new(0.3, 1.0, 0.4), ex), 0.8 * s),
            domain: ((0.0, TAU), (0.0, TAU)),
            size: 1.0 * s,
        },
        Pair {
            label: "a ring and a ball on its tube".into(),
            a: torus(at(0.0, 0.0, 0.0, up, ex), 3.0 * s, 1.0 * s),
            b: sphere(at(2.6, 0.9, 0.7, up, ex), 1.3 * s),
            domain: ((0.0, TAU), (0.0, TAU)),
            size: 1.0 * s,
        },
        Pair {
            label: "two cones crossing".into(),
            a: cone(at(0.0, 0.0, -3.0, up, ex), 0.5 * s, 0.4),
            b: cone(
                at(1.2, -0.3, -3.0, Vec3::new(0.5, 0.2, 1.0), ex),
                0.4 * s,
                0.6,
            ),
            domain: ((0.0, TAU), (0.0, 6.0 * s)),
            size: 1.5 * s,
        },
        Pair {
            label: "two cylinders of two radii crossing".into(),
            a: cylinder(at(0.0, 0.0, -4.0, up, ex), 1.5 * s),
            b: cylinder(at(0.4, -4.0, 0.0, Vec3::new(0.2, 1.0, 0.1), ex), 1.2 * s),
            domain: ((0.0, TAU), (0.0, 8.0 * s)),
            size: 1.2 * s,
        },
        Pair {
            label: "a bumped patch and a cylinder".into(),
            a: patch,
            b: cylinder(at(0.0, -4.0, 0.4, Vec3::new(0.1, 1.0, 0.0), ex), 0.9 * s),
            domain: ((0.0, 1.0), (0.0, 1.0)),
            size: 1.0 * s,
        },
    ]
}

/// The frames the pairs are placed in: tilted, and turned another way.
fn frames(s: f64) -> [(&'static str, Frame); 2] {
    [
        ("tilted", tilted(s)),
        (
            "turned",
            Frame::new(
                Vec3::new(-2.0, 0.7, 3.0) * s,
                Vec3::new(-0.6, 0.2, 0.7),
                Vec3::new(0.3, 1.0, 0.1),
            )
            .unwrap(),
        ),
    ]
}

/// Seeded boxes about the crossing: each centred near a crossing of the
/// scan, between a tenth and one and a half `size` across each way.
fn boxes(scan: &[Vec3], size: f64, count: usize, seed: u64) -> Vec<Bbox3> {
    let mut rng = Rng(seed);
    let mut out = Vec::new();
    if scan.is_empty() {
        return out;
    }
    for _ in 0..count {
        let q = scan[(rng.next() % scan.len() as u64) as usize];
        let centre = q + rng.vec(0.8 * size);
        let half = Vec3::new(
            rng.range(0.1, 1.5) * size,
            rng.range(0.1, 1.5) * size,
            rng.range(0.1, 1.5) * size,
        );
        out.push(Bbox3::from_corners(centre - half, centre + half));
    }
    out
}

/// Asks every pair in its boxes: what was refused, by its words.
fn run(
    pairs: Vec<(String, Pair, Tolerance)>,
    per: usize,
) -> (usize, usize, BTreeMap<String, usize>) {
    let (mut whole, mut asked) = (0, 0);
    let mut refused: BTreeMap<String, usize> = BTreeMap::new();
    for (i, (what, pair, t)) in pairs.into_iter().enumerate() {
        let scan = crossings(&pair, 360);
        assert!(!scan.is_empty(), "{what}: the scan found no crossing");
        for (k, within) in boxes(&scan, pair.size, per, 0x51DE_B0C5 + i as u64)
            .iter()
            .enumerate()
        {
            match asked_in(&pair, &scan, within, &t, &format!("{what} box {k}")) {
                Outcome::Whole { asked: n } => {
                    whole += 1;
                    asked += n;
                }
                Outcome::Refused(e) => *refused.entry(e).or_default() += 1,
            }
        }
    }
    (whole, asked, refused)
}

/// The refusals a march may give where a box cuts a crossing near where
/// its curves nearly touch (docs/design/geometry.md, *Owed* of *A curve
/// through a corner of the box between two of its points*): each in
/// these words, and in at most `most` boxes. Measured on 2026-12-03 (probe
/// Check 47211541449, the code these tests hold): one of the ring pairs'
/// 720 boxes refused at the cap, none of the other pairs' 480; `most` is
/// that and two boxes more for the ring pairs, none for the others.
fn refusals_hold(refused: &BTreeMap<String, usize>, most: usize, what: &str) {
    let allowed = [
        "an intersection curve could not be fitted within the tolerance",
        "an intersection curve needs more points than the cap allows",
    ];
    let mut count = 0;
    for (words, n) in refused {
        assert!(
            allowed.iter().any(|a| words.contains(a)),
            "{what}: refused in {n} boxes: {words}"
        );
        count += n;
    }
    assert!(
        count <= most,
        "{what}: refused in {count} boxes, at most {most}: {refused:?}"
    );
}

fn asked_in(pair: &Pair, scan: &[Vec3], within: &Bbox3, t: &Tolerance, what: &str) -> Outcome {
    asked(pair, scan, within, t, &format!("{} ({what})", pair.label))
}

/// A box of the review: the rings `(R, r, c)`, the turn and flip of the
/// second, and the box's centre and half sizes as printed there.
type ReviewBox = ((f64, f64, f64), f64, bool, Vec3, Vec3);

/// The four boxes of the review in which the march left out crossings
/// (each a stretch between two points of a branch outside the box passing
/// through a corner of it), at three scales: every one answered, whole.
#[test]
fn the_reviews_boxes_are_answered_whole() {
    let cases: [ReviewBox; 4] = [
        (
            (10.0, 5.0, 5.0),
            5.5600000000000005,
            false,
            Vec3::new(8.401769276012574, 3.3204679983336503, -0.8950318898437437),
            Vec3::new(8.11807057997385, 3.4487285884406305, 4.908795669288663),
        ),
        (
            (10.0, 5.0, 5.5),
            8.15,
            true,
            Vec3::new(5.17648265559033, -3.181142802527226, -0.6490806200390847),
            Vec3::new(3.1216859826649204, 9.98210299781087, 4.060807497287247),
        ),
        (
            (1.3, 1.0, 0.25100000000000006),
            2.6,
            true,
            Vec3::new(0.13097613962164295, -3.9704082658559887, 0.4626494859639332),
            Vec3::new(1.843821937900617, 1.8088464129358766, 0.6860470329674564),
        ),
        (
            (1.3, 1.0, 1.29),
            10.0,
            false,
            Vec3::new(-0.21516941368727777, -1.629467042188158, 0.9739236954930687),
            Vec3::new(0.9681086642795871, 1.4131260911469534, 1.814985574134851),
        ),
    ];
    for s in [1e-3, 1.0, 1e3] {
        let t = tol(s);
        for (radii, turn, flip, centre, half) in &cases {
            let pair = rings(&tilted(s), s, *radii, *turn, *flip);
            let scan = crossings(&pair, 720);
            let within = Bbox3::from_corners((*centre - *half) * s, (*centre + *half) * s);
            let what = format!("scale {s}");
            match asked(
                &pair,
                &scan,
                &within,
                &t,
                &format!("{} ({what})", pair.label),
            ) {
                Outcome::Whole { asked } => assert!(asked > 0, "{}: no crossing asked", pair.label),
                Outcome::Refused(e) => panic!("{} ({what}): refused: {e}", pair.label),
            }
        }
    }
}

/// Two equal rings, the second moved square to their parallel axes, at
/// distances the closed form takes and those it leaves to the march, in
/// boxes that cut their curves.
#[test]
fn ring_pairs_in_boxes_that_cut_their_curves() {
    let positions = [
        (10.0, 5.0, 4.0),
        (10.0, 5.0, 5.5),
        (10.0, 5.0, 7.5),
        (15.0, 5.0, 9.9),
        (15.0, 5.0, 15.05),
        (12.0, 2.0, 3.5),
        (20.0, 1.0, 19.5),
        (1.3, 1.0, 0.251),
        (1.3, 1.0, 1.29),
        (1.3, 1.0, 1.6),
    ];
    let mut pairs = Vec::new();
    for s in [1e-3, 1.0, 1e3] {
        for (name, f) in frames(s) {
            for (i, &radii) in positions.iter().enumerate() {
                let pair = rings(&f, s, radii, 0.7 * i as f64 - 1.3, i % 3 == 1);
                let what = format!("scale {s} {name}");
                pairs.push((what, pair, tol(s)));
            }
        }
    }
    let boxes = 12 * pairs.len();
    let (whole, asked, refused) = run(pairs, 12);
    println!("ring pairs: {whole} boxes whole, {asked} crossings asked; refused {refused:?}");
    assert!(
        whole + 3 >= boxes && asked > 0,
        "{whole} of {boxes} boxes whole"
    );
    refusals_hold(&refused, 3, "ring pairs");
}

/// Pairs of other kinds whose curves the boxes cut the same way.
#[test]
fn other_pairs_in_boxes_that_cut_their_curves() {
    let mut pairs = Vec::new();
    for s in [1e-3, 1.0, 1e3] {
        for (name, f) in frames(s) {
            for pair in others(&f, s) {
                pairs.push((format!("scale {s} {name}"), pair, tol(s)));
            }
        }
    }
    let boxes = 16 * pairs.len();
    let (whole, asked, refused) = run(pairs, 16);
    println!("other pairs: {whole} boxes whole, {asked} crossings asked; refused {refused:?}");
    assert!(
        whole == boxes && asked > 0,
        "{whole} of {boxes} boxes whole"
    );
    refusals_hold(&refused, 0, "other pairs");
}
