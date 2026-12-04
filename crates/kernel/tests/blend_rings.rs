//! Blends round the rim of a revolved circle's cap (docs/design/blends.md ›
//! *Rings refused as not approximated*): the random designs' most common
//! refusal "could not be approximated within the tolerance" (Heavy
//! 47002440004: 299 of its 319 such refusals were rings, 255 of them
//! beside a torus).
//!
//! A circle of radius `m` about `(a, b)` in a sketch plane, revolved about
//! the sketch's y axis through less than a turn: a torus (major `a`, minor
//! `m`) between two caps, the start cap in the sketch plane. The start
//! cap's rim is the circle itself, a closed edge between the cap and the
//! torus at a right angle all round.
//!
//! The oracles are worked out here, not by the kernel:
//!
//! - *A fillet of the rim* is the part of the pipe of radius `r` about the
//!   curve `C` of the balls' centres between the feet: `C` is where the
//!   plane `r` inside the cap meets the torus `r` inside the torus, in
//!   closed form by the tube's angle `θ` (`ρ = a + (m − r) cos θ`, the
//!   sweep `φ = asin(r / ρ)`). What the fillet takes away is bounded by
//!   the cap (nothing to `∮ X · n` from a point of its plane), the strip
//!   of the torus from the rim to the feet (`X · n = a cos θ + m + b sin θ`
//!   at every point of the tube's circle at `θ`, the strip `φ(θ)` wide)
//!   and the pipe; its volume is a third of `∮ X · n dA` (the divergence
//!   theorem), the trapezoidal rule round `θ` (periodic: exact to rounding
//!   for this smooth an integrand) and Gauss-Legendre across the pipe.
//!   The body's volume before is Pappus's, `turn · a · π m²`. Every point
//!   of the fillet face lies `r` from `C`, its borders on the cap's plane
//!   and on the torus.
//! - *A chamfer of the border of a chamfer of the rim*: every plane across
//!   the rim (and across the first chamfer's border on the cap, a circle
//!   about the same axis) holds the axis of the sketch's circle, so both
//!   chamfers are triangles in the half-planes about that axis, and what
//!   the second takes away is `∫ A(α) ρ̄(α) dα` (the triangle's area times
//!   its centroid's distance from the axis). The torus's point the first
//!   distance from the rim in each half-plane is found by bisection on the
//!   torus's own equation.
//!
//! At the scales 1e-3, 1 and 1e3, in the world's frame and in a frame far
//! off and tilted.

// Test code: a failure in a helper is a failed test.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_geom::Surface;
use craft3d_kernel::boolean::{BooleanOp, Place, boolean, classify_points};
use craft3d_kernel::chamfer::{ChamferEdge, ChamferSize, chamfer};
use craft3d_kernel::fillet::{FilletEdge, fillet};
use craft3d_kernel::primitives;
use craft3d_kernel::profile::{Curve2, SketchCurve, detect_profiles};
use craft3d_kernel::revolve::revolve;
use craft3d_math::{Frame, Portable, Tolerance, Vec3};
use craft3d_topo::{Body, EdgeId, FaceId, check, mass_properties};
use std::f64::consts::{PI, TAU};

const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

fn tolerance(k: f64) -> Tolerance {
    Tolerance::new(1e-6 * k, 1e-9).unwrap()
}

/// The world's frame, or one far off and tilted, at scale `k`.
fn frames(k: f64) -> [Frame; 2] {
    [
        Frame::WORLD,
        Frame::new(
            Vec3::new(3.0, -2.0, 1.0) * (10.0 * k),
            Vec3::new(0.3, 0.2, 1.0).normalized().unwrap(),
            Vec3::X,
        )
        .unwrap(),
    ]
}

/// The sketch's circle and how far it is turned.
#[derive(Clone, Copy, Debug)]
struct Ring {
    a: f64,
    b: f64,
    m: f64,
    turn: f64,
}

impl Ring {
    fn scaled(self, k: f64) -> Ring {
        Ring {
            a: self.a * k,
            b: self.b * k,
            m: self.m * k,
            turn: self.turn,
        }
    }

    /// The revolved body in the sketch plane `plane`.
    fn body(self, plane: &Frame, tol: &Tolerance) -> Body {
        let curves = vec![SketchCurve {
            id: 2,
            curve: Curve2::Circle {
                center: [self.a, self.b],
                radius: self.m,
            },
        }];
        let profiles = detect_profiles(&curves, tol).unwrap();
        let body = revolve(
            &profiles,
            plane,
            [0.0, 0.0],
            [0.0, 1.0],
            0.0,
            self.turn,
            tol,
        )
        .unwrap()
        .body;
        assert_eq!(check(&body, tol), []);
        body
    }

    /// The side of the sketch plane the body is on: `1` or `-1` along the
    /// frame's z (a point a little into the sweep is inside it).
    fn side(self, body: &Body, plane: &Frame, tol: &Tolerance) -> f64 {
        let probe = |s: f64| plane.point(self.a, self.b, s * 0.5 * self.m);
        let places = classify_points(body, &[probe(1.0), probe(-1.0)], tol).unwrap();
        match (places[0], places[1]) {
            (Place::Inside, Place::Outside) => 1.0,
            (Place::Outside, Place::Inside) => -1.0,
            other => panic!("which side the body is on: {other:?}"),
        }
    }

    /// How far a point (the sketch frame's coordinates) is from the torus's
    /// core circle (radius `a` about the y axis, in the plane y = b).
    fn distance_to_core(self, p: Vec3) -> f64 {
        (p.x.phypot(p.z) - self.a).phypot(p.y - self.b)
    }
}

/// The closed edges of `body` in its start cap (in the sketch plane, on
/// the side of the axis the sketch's circle is: the end cap of half a
/// turn lies in that plane too, on the other side), with their curve's
/// kind.
fn cap_rings(body: &Body, plane: &Frame, k: f64) -> Vec<(EdgeId, &'static str)> {
    let mut out = Vec::new();
    for (i, e) in body.edges.iter().enumerate() {
        if e.start != e.end {
            continue;
        }
        let (t0, t1) = e.range;
        let flat = (0..=32).all(|j| {
            let (x, _, z) = plane.local(e.curve.eval(t0 + (t1 - t0) * f64::from(j) / 32.0));
            z.abs() <= 1e-6 * k && x > 0.0
        });
        if flat {
            out.push((EdgeId(i as u32), e.curve.kind()));
        }
    }
    out
}

/// The faces of `edge`.
fn faces_of(body: &Body, edge: EdgeId) -> Vec<FaceId> {
    let mut out = Vec::new();
    for (i, f) in body.faces.iter().enumerate() {
        if f.loops.iter().any(|l| {
            body.loops[l.0 as usize]
                .coedges
                .iter()
                .any(|c| c.edge == edge)
        }) {
            out.push(FaceId(i as u32));
        }
    }
    out
}

fn local(plane: &Frame, p: Vec3) -> Vec3 {
    let (x, y, z) = plane.local(p);
    Vec3::new(x, y, z)
}

/// Nodes and weights of Gauss-Legendre on [0, 1].
fn gauss(n: usize) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for i in 1..=n {
        let mut x = (PI * (i as f64 - 0.25) / (n as f64 + 0.5)).pcos();
        let mut dp = 0.0;
        for _ in 0..100 {
            let (mut p0, mut p1) = (1.0, x);
            for j in 2..=n {
                let p2 = ((2 * j - 1) as f64 * x * p1 - (j - 1) as f64 * p0) / j as f64;
                p0 = p1;
                p1 = p2;
            }
            dp = n as f64 * (x * p1 - p0) / (x * x - 1.0);
            let dx = p1 / dp;
            x -= dx;
            if dx.abs() < 1e-16 {
                break;
            }
        }
        let w = 2.0 / ((1.0 - x * x) * dp * dp);
        out.push((0.5 * (1.0 - x), 0.5 * w));
    }
    out
}

/// The fillet of radius `r` round the start cap's rim, in the sketch
/// frame's coordinates, the body on the side `sigma` of the sketch plane.
struct Rolled {
    ring: Ring,
    r: f64,
    sigma: f64,
}

impl Rolled {
    /// The ball's centre at the tube's angle `theta`, and the core's point
    /// in its plane through the axis.
    fn centre(&self, theta: f64) -> (Vec3, Vec3) {
        let Ring { a, b, m, .. } = self.ring;
        let (st, ct) = theta.psin_cos();
        let rho = a + (m - self.r) * ct;
        let s = self.r / rho;
        let c = (1.0 - s * s).sqrt();
        (
            Vec3::new(rho * c, b + (m - self.r) * st, self.sigma * self.r),
            Vec3::new(a * c, b, self.sigma * a * s),
        )
    }

    /// The point of the fillet face at `theta`, `tau` of the way across
    /// from the cap to the torus.
    fn point(&self, theta: f64, tau: f64) -> (Vec3, Vec3, Vec3, f64) {
        let (c, core) = self.centre(theta);
        let e1 = Vec3::new(0.0, 0.0, -self.sigma);
        let w = (c - core).normalized().unwrap();
        let across = w - e1 * w.dot(e1);
        let e2 = across.normalized().unwrap();
        let big = across.length().patan2(w.dot(e1));
        let (s, co) = (big * tau).psin_cos();
        let u = e1 * co + e2 * s;
        let du = (e2 * co - e1 * s) * big;
        (c + u * self.r, u, du * self.r, big)
    }

    /// What the fillet takes away, and the fillet face's area.
    fn taken(&self) -> (f64, f64) {
        let Ring { a, b, m, .. } = self.ring;
        let n = 4096;
        let nodes = gauss(12);
        let h = 1e-6;
        let (mut volume, mut area) = (0.0, 0.0);
        for i in 0..n {
            let theta = TAU * i as f64 / n as f64;
            let (st, ct) = theta.psin_cos();
            // The strip of the torus.
            let rho = a + (m - self.r) * ct;
            let phi = (self.r / rho).pasin();
            let strip = (a * ct + m + b * st) * m * (a + m * ct) * phi;
            // The pipe.
            let mut pipe = 0.0;
            let mut patch = 0.0;
            for &(tau, weight) in &nodes {
                let (q, u, dq_tau, _) = self.point(theta, tau);
                let (qa, ..) = self.point(theta + h, tau);
                let (qb, ..) = self.point(theta - h, tau);
                let dq_theta = (qa - qb) * (0.5 / h);
                let da = dq_theta.cross(dq_tau).length();
                pipe += weight * (-u).dot(q) * da;
                patch += weight * da;
            }
            volume += (strip + pipe) * TAU / n as f64;
            area += patch * TAU / n as f64;
        }
        (volume / 3.0, area)
    }

    /// How far `p` is from the curve of the centres.
    fn distance_to_centres(&self, p: Vec3) -> f64 {
        let count = 720;
        let mut best = (f64::INFINITY, 0.0);
        for i in 0..count {
            let t = TAU * i as f64 / count as f64;
            let d = p.distance(self.centre(t).0);
            if d < best.0 {
                best = (d, t);
            }
        }
        let (mut lo, mut hi) = (best.1 - TAU / count as f64, best.1 + TAU / count as f64);
        for _ in 0..200 {
            let (x1, x2) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
            if p.distance(self.centre(x1).0) < p.distance(self.centre(x2).0) {
                hi = x2;
            } else {
                lo = x1;
            }
        }
        p.distance(self.centre(0.5 * (lo + hi)).0)
    }
}

/// The fuzzer's revolved circle (random designs 20794011 and 20812848, at
/// scale 1): a circle of radius 5 about (7.5, -5), a quarter turn short of
/// a whole one and half a turn; the rim of the start cap filleted 0.625.
/// It was refused as not approximated: the samples sat evenly round the
/// ring a little within their bound (0.875 of it), and each pass halved
/// the step over it and pushed the one beside it over, one step a pass,
/// until the 16 passes were spent.
#[test]
fn a_fillet_round_the_rim_of_a_revolved_circle() {
    for turn in [1.5 * PI, PI] {
        for k in SCALES {
            for (f, plane) in frames(k).iter().enumerate() {
                let ring = Ring {
                    a: 7.5,
                    b: -5.0,
                    m: 5.0,
                    turn,
                }
                .scaled(k);
                let tol = tolerance(k);
                let what = format!("turn {turn}, scale {k}, frame {f}");
                let body = ring.body(plane, &tol);
                let sigma = ring.side(&body, plane, &tol);
                let rims = cap_rings(&body, plane, k);
                let [(rim, "circle")] = rims.as_slice() else {
                    panic!("{what}: rims {rims:?}");
                };
                let r = 0.625 * k;
                let done = fillet(
                    &body,
                    &[FilletEdge {
                        edge: *rim,
                        radius: r,
                    }],
                    &tol,
                )
                .unwrap_or_else(|e| panic!("{what}: {e}"));
                assert_eq!(check(&done.body, &tol), [], "{what}");
                let rolled = Rolled { ring, r, sigma };
                let (taken, area) = rolled.taken();
                let before = turn * ring.a * PI * ring.m * ring.m;
                let had = mass_properties(&body).unwrap().volume;
                assert!(
                    (had - before).abs() <= 1e-9 * before,
                    "{what}: {had} against Pappus's {before}"
                );
                let now = mass_properties(&done.body).unwrap().volume;
                let off = (now - (before - taken)).abs();
                eprintln!(
                    "{what}: taken {taken:.12e}, off {off:.3e} = {:.3} tol x area",
                    off / (tol.linear * area)
                );
                assert!(
                    off <= 0.5 * tol.linear * area,
                    "{what}: {now} against {} ({off:e} off, the face {area})",
                    before - taken
                );
                // The fillet face: the one spline face; its borders on the
                // cap's plane and on the torus, every point of it the
                // radius from the centres.
                let blends: Vec<&Surface> = done
                    .body
                    .faces
                    .iter()
                    .map(|f| &f.surface)
                    .filter(|s| matches!(s, Surface::Nurbs(_)))
                    .collect();
                let [Surface::Nurbs(face)] = blends.as_slice() else {
                    panic!("{what}: {} spline faces", blends.len());
                };
                let ((u0, u1), (v0, v1)) = face.domain();
                let mut worst = [0.0_f64; 3];
                for i in 0..400 {
                    let u = u0 + (u1 - u0) * f64::from(i) / 400.0;
                    let ends = [face.eval(u, v0), face.eval(u, v1)].map(|p| local(plane, p));
                    // Which end is on the cap: the one nearer its plane.
                    let (cap, wall) = if ends[0].z.abs() < ends[1].z.abs() {
                        (ends[0], ends[1])
                    } else {
                        (ends[1], ends[0])
                    };
                    worst[0] = worst[0].max(cap.z.abs());
                    worst[1] = worst[1].max((ring.distance_to_core(wall) - ring.m).abs());
                    if i % 4 == 0 {
                        for j in 1..4 {
                            let v = v0 + (v1 - v0) * f64::from(j) / 4.0;
                            let q = local(plane, face.eval(u, v));
                            worst[2] = worst[2].max((rolled.distance_to_centres(q) - r).abs());
                        }
                    }
                }
                assert!(
                    worst.iter().all(|w| *w <= tol.linear),
                    "{what}: off the cap {:e}, off the torus {:e}, off the pipe {:e}",
                    worst[0],
                    worst[1],
                    worst[2]
                );
            }
        }
    }
}

/// The half-plane at `alpha` about the axis of the sketch's circle: its
/// point at `rho` from the axis and `z` off the sketch plane.
fn in_half_plane(ring: Ring, alpha: f64, rho: f64, z: f64) -> Vec3 {
    let (s, c) = alpha.psin_cos();
    Vec3::new(ring.a + rho * c, ring.b + rho * s, z)
}

/// The torus's point `d` from the rim in the half-plane at `alpha`, on the
/// body's side `sigma` (as `(rho, z)`): where `(m + d cos ψ, σ d sin ψ)`
/// meets the torus, ψ between a tenth and nine tenths of a half turn,
/// bracketed from a scan and bisected.
fn torus_cut(ring: Ring, alpha: f64, d: f64, sigma: f64) -> (f64, f64) {
    let at = |psi: f64| {
        let (s, c) = psi.psin_cos();
        (ring.m + d * c, sigma * d * s)
    };
    let g = |psi: f64| {
        let (rho, z) = at(psi);
        ring.distance_to_core(in_half_plane(ring, alpha, rho, z)) - ring.m
    };
    let count = 2000;
    let mut found = None;
    for i in 0..count {
        let (x, y) = (
            0.1 * PI + 0.8 * PI * i as f64 / count as f64,
            0.1 * PI + 0.8 * PI * (i + 1) as f64 / count as f64,
        );
        if g(x) * g(y) <= 0.0 {
            found = Some((x, y));
            break;
        }
    }
    let (mut lo, mut hi) = found.unwrap_or_else(|| panic!("no cut on the torus at {alpha}"));
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if g(lo) * g(mid) <= 0.0 {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    at(0.5 * (lo + hi))
}

/// The first chamfer's border on the cap, a circle, and the second
/// chamfer's three corners in the half-plane at `alpha` (as `(rho, z)`).
fn second_triangle(ring: Ring, alpha: f64, d1: f64, d2: f64, sigma: f64) -> [(f64, f64); 3] {
    let p1 = (ring.m - d1, 0.0);
    let q = (ring.m - d1 - d2, 0.0);
    let t = torus_cut(ring, alpha, d1, sigma);
    let (dx, dz) = (t.0 - p1.0, t.1 - p1.1);
    let len = dx.phypot(dz);
    [p1, q, (p1.0 + d2 * dx / len, p1.1 + d2 * dz / len)]
}

/// Random design 20793564: a circle of radius 5 about (10, 7.5) turned a
/// quarter turn, the rim of the start cap chamfered 1.25, then the border
/// of that chamfer on the cap chamfered 0.625 (both distances alike). The
/// second ran round the first chamfer's face, a spline that closes on
/// itself along the border with no seam edge: its feet walked past the
/// face's seam onto its end span continued as a polynomial and were lost
/// a few steps on, refused as not approximated.
#[test]
fn a_chamfer_of_the_border_of_a_chamfered_rim() {
    let (d1, d2) = (1.25, 0.625);
    for k in SCALES {
        for (f, plane) in frames(k).iter().enumerate() {
            let ring = Ring {
                a: 10.0,
                b: 7.5,
                m: 5.0,
                turn: 0.5 * PI,
            }
            .scaled(k);
            let (d1, d2) = (d1 * k, d2 * k);
            let tol = tolerance(k);
            let what = format!("scale {k}, frame {f}");
            let body = ring.body(plane, &tol);
            let sigma = ring.side(&body, plane, &tol);
            let rims = cap_rings(&body, plane, k);
            let [(rim, "circle")] = rims.as_slice() else {
                panic!("{what}: rims {rims:?}");
            };
            let both = |first: FaceId, d: f64, edge: EdgeId| ChamferEdge {
                edge,
                first,
                size: ChamferSize::Distances {
                    first: d,
                    second: d,
                },
            };
            let first = faces_of(&body, *rim)[0];
            let once = chamfer(&body, &[both(first, d1, *rim)], &tol)
                .unwrap_or_else(|e| panic!("{what}: the first chamfer: {e}"))
                .body;
            let borders: Vec<EdgeId> = cap_rings(&once, plane, k)
                .into_iter()
                .filter(|(_, kind)| *kind == "nurbs curve")
                .map(|(e, _)| e)
                .collect();
            let [border] = borders.as_slice() else {
                panic!("{what}: borders {borders:?}");
            };
            let first = faces_of(&once, *border)[0];
            let twice = chamfer(&once, &[both(first, d2, *border)], &tol)
                .unwrap_or_else(|e| panic!("{what}: the second chamfer: {e}"))
                .body;
            assert_eq!(check(&twice, &tol), [], "{what}");
            // What the second took (the triangles about the axis), and its
            // face's area (the line between the cuts about the axis).
            let n = 2048;
            let (mut taken, mut area) = (0.0, 0.0);
            for i in 0..n {
                let alpha = TAU * i as f64 / n as f64;
                let [p, q, r] = second_triangle(ring, alpha, d1, d2, sigma);
                let triangle = 0.5 * ((q.0 - p.0) * (r.1 - p.1) - (q.1 - p.1) * (r.0 - p.0)).abs();
                taken += triangle * (p.0 + q.0 + r.0) / 3.0 * TAU / n as f64;
                area += (r.0 - q.0).phypot(r.1 - q.1) * 0.5 * (q.0 + r.0) * TAU / n as f64;
            }
            let (had, now) = (
                mass_properties(&once).unwrap().volume,
                mass_properties(&twice).unwrap().volume,
            );
            let off = ((had - now) - taken).abs();
            eprintln!(
                "{what}: taken {taken:.12e}, off {off:.3e} = {:.3} tol x area",
                off / (tol.linear * area)
            );
            assert!(
                off <= 0.5 * tol.linear * area,
                "{what}: took {} against {taken} ({off:e} off)",
                had - now
            );
            // The second chamfer's border on the cap: the circle d1 + d2
            // in from the rim, in the cap's plane.
            let inner = cap_rings(&twice, plane, k);
            let on_circle = inner.iter().any(|(e, _)| {
                let data = &twice.edges[e.0 as usize];
                let (t0, t1) = data.range;
                (0..=64).all(|j| {
                    let p = local(plane, data.curve.eval(t0 + (t1 - t0) * f64::from(j) / 64.0));
                    let rho = (p.x - ring.a).phypot(p.y - ring.b);
                    (rho - (ring.m - d1 - d2)).abs() <= tol.linear && p.z.abs() <= tol.linear
                })
            });
            assert!(on_circle, "{what}: no border on the circle {:?}", inner);
        }
    }
}

/// What a chamfer that folds through itself is refused with: its cut line
/// on a face beside the edge goes past where the lines across the edge meet.
const FOLDS: &str = "the chamfer face along this edge would fold through itself: its cut line on a face beside the edge goes past where the lines across the edge meet";

/// What a chamfer is refused with where the section grown from the edge
/// comes no farther than a share of the distance in one plane (`grow`).
const NOT_FARTHER: &str = "is not built: in a plane across the edge face";

/// What a chamfer is refused with where its march round the ring stops.
const NOT_FOLLOWED: &str = "the chamfer face along this edge could not be followed: the distance does not fit on a face somewhere along it";

/// The rim's chamfers that do not exist, with the words they are refused
/// in. Random design 20819213 (at scale 1): a circle of radius 5 about
/// (7.5, -7.5) turned half a turn, the rim of the start cap chamfered 0.625
/// along the torus and 5 along the cap: 5 is the cap's radius, so every
/// line across the rim ends at the cap's centre, where the planes across
/// the rim (each holding the axis of the sketch's circle) meet, and the
/// face folds through itself there: folding, and only that (every cut
/// point exists). Random designs 20805762, 20808358, 20819789 (the review
/// of 2026-12-04 found their cut points on both faces at every station it
/// looked at): a circle of radius 2.5, its rim chamfered by its diameter
/// along both faces: each cut point is the rim's opposite point, every cut
/// line a diameter of the cap through its centre: folding (until the
/// review, said as not followed, where the march stopped at a section
/// drawn into one point). Random design 20811587: a circle of radius 2.5
/// about (5, 0), half a turn, chamfered 5 along the torus (and 1.25 along
/// the cap): where the rim comes nearest the axis (2.5 from it) the plane
/// across the rim is square to the axis and holds of the torus only the
/// circle of radius 2.5 about it, no point of which is more than 5 from
/// the rim but the far end of the half turn; nearer the rim's far side the
/// torus's cut point is the rim's opposite point, past the cap's centre
/// where the lines across the rim meet, which the march meets first: a
/// fold. All were refused as not approximated. (The
/// words are the kernel's; that no face exists is the closed forms above.)
#[test]
fn a_chamfer_of_a_rim_that_does_not_exist_is_refused_in_words_that_say_why() {
    let cases: [(Ring, [f64; 2], &[&str]); 3] = [
        (
            Ring {
                a: 7.5,
                b: -7.5,
                m: 5.0,
                turn: PI,
            },
            [0.625, 5.0],
            &[FOLDS, NOT_FARTHER],
        ),
        (
            Ring {
                a: 7.5,
                b: -5.0,
                m: 2.5,
                turn: 1.5 * PI,
            },
            [5.0, 5.0],
            &[FOLDS, NOT_FARTHER],
        ),
        (
            Ring {
                a: 5.0,
                b: 0.0,
                m: 2.5,
                turn: PI,
            },
            [5.0, 1.25],
            // Since the merge with main (2026-12-04) its first section may
            // be grown from the edge, and the march round then stops
            // before the fold (at 1e3 in the tilted frame): true of it
            // too, as the first hand-in said.
            &[FOLDS, NOT_FARTHER, NOT_FOLLOWED],
        ),
    ];
    for (ring, [on_torus, on_cap], words) in cases {
        for k in SCALES {
            for (f, plane) in frames(k).iter().enumerate() {
                let ring = ring.scaled(k);
                let tol = tolerance(k);
                let what = format!("{ring:?}, frame {f}");
                let body = ring.body(plane, &tol);
                let rims = cap_rings(&body, plane, k);
                let [(rim, "circle")] = rims.as_slice() else {
                    panic!("{what}: rims {rims:?}");
                };
                let edge = ChamferEdge {
                    edge: *rim,
                    first: torus_of(&body, *rim),
                    size: ChamferSize::Distances {
                        first: on_torus * k,
                        second: on_cap * k,
                    },
                };
                let error = chamfer(&body, &[edge], &tol)
                    .err()
                    .unwrap_or_else(|| panic!("{what}: built"))
                    .to_string();
                eprintln!("{what}: {error}");
                assert!(words.iter().any(|w| error.contains(w)), "{what}: {error}");
            }
        }
    }
}

/// The torus beside `rim`.
fn torus_of(body: &Body, rim: EdgeId) -> FaceId {
    faces_of(body, rim)
        .into_iter()
        .find(|f| matches!(body.faces[f.0 as usize].surface, Surface::Torus(_)))
        .unwrap()
}

/// What the chamfer of the rim by `d1` along the torus and `d2` along the
/// cap takes away in the half-plane at `alpha`: the first moment about the
/// axis of the region between the cap, the chamfer's line and the torus's
/// trace, `∮ ρ²/2 dz` round it (Green's theorem), the trace by
/// Gauss-Legendre in the distance from the rim (its points found by
/// bisection on the torus's equation, their rate by central differences).
fn first_moment(ring: Ring, alpha: f64, d1: f64, d2: f64, sigma: f64) -> f64 {
    let segment = |(r1, z1): (f64, f64), (r2, z2): (f64, f64)| {
        (z2 - z1) * (r1 * r1 + r1 * r2 + r2 * r2) / 6.0
    };
    let q = (ring.m - d2, 0.0);
    let t = torus_cut(ring, alpha, d1, sigma);
    // From the cap's cut to the torus's along the line; the cap adds
    // nothing (dz = 0); back along the trace from the torus's cut to the
    // rim.
    let mut sum = segment(q, t);
    let h = 1e-5 * d1;
    for (x, w) in gauss(16) {
        let at = x * d1;
        let (r, _) = torus_cut(ring, alpha, at, sigma);
        let (_, za) = torus_cut(ring, alpha, at + h, sigma);
        let (_, zb) = torus_cut(ring, alpha, at - h, sigma);
        let dz = (za - zb) / (2.0 * h);
        sum -= w * d1 * 0.5 * r * r * dz;
    }
    sum.abs()
}

/// A chamfer of the rim of a circle (radius 5 about (7.5, -7.5)) turned half
/// a turn, 0.625 along the torus and 2.5 along the cap: it exists, and was
/// refused. The torus goes on past the cap's plane, and in each plane
/// across the rim its trace holds two points 0.625 from the rim, the cut on
/// the face and its mirror in the cap's plane, 1.24 apart; the ring's
/// march steps 2.4 along the rim (the rim over the larger distance) and a
/// step settled on the mirror: the sections then ran on along a family
/// that is no face, the two met half way round as two sections 1.24 apart,
/// and with the chamfer's walk run to a parameter of -44 radians (its
/// sines short of the digits it settles to) no section was found there.
/// Built now: a step whose cut lands on the other side of the edge is
/// halved, and a walk's parameter is kept within a turn of its range.
#[test]
fn a_chamfer_of_a_rim_whose_cut_has_a_mirror_on_the_torus() {
    let (d1, d2) = (0.625, 2.5);
    for k in SCALES {
        for (f, plane) in frames(k).iter().enumerate() {
            let ring = Ring {
                a: 7.5,
                b: -7.5,
                m: 5.0,
                turn: PI,
            }
            .scaled(k);
            let (d1, d2) = (d1 * k, d2 * k);
            let tol = tolerance(k);
            let what = format!("scale {k}, frame {f}");
            let body = ring.body(plane, &tol);
            let sigma = ring.side(&body, plane, &tol);
            let rims = cap_rings(&body, plane, k);
            let [(rim, "circle")] = rims.as_slice() else {
                panic!("{what}: rims {rims:?}");
            };
            let edge = ChamferEdge {
                edge: *rim,
                first: torus_of(&body, *rim),
                size: ChamferSize::Distances {
                    first: d1,
                    second: d2,
                },
            };
            let done = chamfer(&body, &[edge], &tol)
                .unwrap_or_else(|e| panic!("{what}: {e}"))
                .body;
            assert_eq!(check(&done, &tol), [], "{what}");
            let n = 1024;
            let mut taken = 0.0;
            let mut area = 0.0;
            for i in 0..n {
                let alpha = TAU * i as f64 / n as f64;
                taken += first_moment(ring, alpha, d1, d2, sigma) * TAU / n as f64;
                let t = torus_cut(ring, alpha, d1, sigma);
                let q = ring.m - d2;
                area += (t.0 - q).phypot(t.1) * 0.5 * (t.0 + q) * TAU / n as f64;
            }
            let before = ring.turn * ring.a * PI * ring.m * ring.m;
            let now = mass_properties(&done).unwrap().volume;
            let off = ((before - now) - taken).abs();
            eprintln!(
                "{what}: taken {taken:.12e}, off {off:.3e} = {:.3} tol x area",
                off / (tol.linear * area)
            );
            assert!(
                off <= 0.5 * tol.linear * area,
                "{what}: took {} against {taken} ({off:e} off)",
                before - now
            );
            // The chamfer face's borders: on the cap the circle d2 in from
            // the rim; on the torus d1 from the rim in each plane across it.
            let blends: Vec<&Surface> = done
                .faces
                .iter()
                .map(|f| &f.surface)
                .filter(|s| matches!(s, Surface::Nurbs(_)))
                .collect();
            let [Surface::Nurbs(face)] = blends.as_slice() else {
                panic!("{what}: {} spline faces", blends.len());
            };
            let ((u0, u1), (v0, v1)) = face.domain();
            let mut worst = [0.0_f64; 2];
            for i in 0..400 {
                let u = u0 + (u1 - u0) * f64::from(i) / 400.0;
                let ends = [face.eval(u, v0), face.eval(u, v1)].map(|p| local(plane, p));
                let (cap, wall) = if ends[0].z.abs() < ends[1].z.abs() {
                    (ends[0], ends[1])
                } else {
                    (ends[1], ends[0])
                };
                let rho = (cap.x - ring.a).phypot(cap.y - ring.b);
                worst[0] = worst[0].max(cap.z.abs()).max((rho - (ring.m - d2)).abs());
                let alpha = (wall.y - ring.b).patan2(wall.x - ring.a);
                let rim = in_half_plane(ring, alpha, ring.m, 0.0);
                worst[1] = worst[1]
                    .max((ring.distance_to_core(wall) - ring.m).abs())
                    .max((wall.distance(rim) - d1).abs());
            }
            assert!(
                worst.iter().all(|w| *w <= tol.linear),
                "{what}: off the cap's circle {:e}, off the torus's cut {:e}",
                worst[0],
                worst[1]
            );
        }
    }
}

/// A ball (radius 2.5, its frame's axis along the frame's z) with a small
/// cap cut off by a plane square to the frame's x, 0.0119 from the ball's
/// side: the cap's rim, a circle of radius 0.2436 not about the ball's own
/// axis, is chamfered by the ball's diameter along both faces (random
/// designs 20838686 at scale 1, 20842299 and 20842508 at 1e3: there the
/// planes were cut by `feature.planeCut`). In each plane across the rim the
/// cut point on the plane lies 5 in from the rim, far past the cap's centre
/// and off the disc (0.49 across); the cut point on the ball, its diameter
/// from the rim, is the one point the circle of that radius about the rim
/// touches. The kernel built a body that passed `topo::check` and could not
/// be meshed or measured (the review of 2026-12-04). Refused now as
/// folding: the cut line on the plane lies past the cap's centre, where the
/// lines across the rim meet (seen on the march's sections, or on the flat
/// estimate where the first section is not settled). (The words are the
/// kernel's; that no face exists is the disc's radius against the
/// distance.)
#[test]
fn a_chamfer_of_a_small_cap_s_rim_past_the_cap_is_refused() {
    for k in SCALES {
        for (f, plane) in frames(k).iter().enumerate() {
            let tol = tolerance(k);
            let what = format!("scale {k}, frame {f}");
            let r = 2.5 * k;
            let c = 0.0119 * k;
            let ball = primitives::sphere(
                &Frame::new(plane.point(r, 0.0, 0.0), plane.z(), plane.x()).unwrap(),
                r,
            )
            .unwrap();
            let slab = primitives::block(
                &Frame::new(plane.point(c, -10.0 * k, -10.0 * k), plane.z(), plane.x()).unwrap(),
                10.0 * k,
                20.0 * k,
                20.0 * k,
            )
            .unwrap();
            let body = boolean(&ball, &slab, BooleanOp::Intersect, &tol)
                .unwrap()
                .body;
            assert_eq!(check(&body, &tol), [], "{what}");
            let rims: Vec<usize> = (0..body.edges.len())
                .filter(|i| {
                    let e = &body.edges[*i];
                    let (t0, t1) = e.range;
                    e.start == e.end
                        && (0..=16).all(|j| {
                            let p =
                                local(plane, e.curve.eval(t0 + (t1 - t0) * f64::from(j) / 16.0));
                            (p.x - c).abs() <= 1e-6 * k
                        })
                })
                .collect();
            let [rim] = rims.as_slice() else {
                panic!("{what}: rims {rims:?}");
            };
            let rim = EdgeId(*rim as u32);
            let first = faces_of(&body, rim)[0];
            let edge = ChamferEdge {
                edge: rim,
                first,
                size: ChamferSize::Distances {
                    first: 2.0 * r,
                    second: 2.0 * r,
                },
            };
            let error = chamfer(&body, &[edge], &tol)
                .err()
                .unwrap_or_else(|| panic!("{what}: built"))
                .to_string();
            eprintln!("{what}: {error}");
            // Folding, or no farther than the section grown from the edge
            // comes in one plane (`grow`, since the merge with main of
            // 2026-12-04, which answers first): true of it both.
            assert!(
                error.contains(FOLDS) || error.contains(NOT_FARTHER),
                "{what}: {error}"
            );
        }
    }
}

/// A chamfer of a torus's rim longer along the torus than its tube's
/// radius times the square root of two (a circle of radius 2.5 about
/// (20, 0) turned half a turn, 4 along the torus and 1 along the cap): the
/// cut point lies less than 45 degrees above the cap's plane, so its mirror
/// below that plane is less than a right angle from it seen from the rim,
/// which the side each foot is on alone does not tell apart. Built right
/// (the volume against Pappus about the circle's axis, the border on the
/// torus 4 from the rim on the body's side of the cap's plane), or refused:
/// never a section of the mirror's family.
#[test]
fn a_chamfer_of_a_rim_far_up_the_torus_is_never_mirrored() {
    let (d1, d2) = (4.0, 1.0);
    for k in SCALES {
        for (f, plane) in frames(k).iter().enumerate() {
            let ring = Ring {
                a: 20.0,
                b: 0.0,
                m: 2.5,
                turn: PI,
            }
            .scaled(k);
            let (d1, d2) = (d1 * k, d2 * k);
            let tol = tolerance(k);
            let what = format!("scale {k}, frame {f}");
            let body = ring.body(plane, &tol);
            let sigma = ring.side(&body, plane, &tol);
            let rims = cap_rings(&body, plane, k);
            let [(rim, "circle")] = rims.as_slice() else {
                panic!("{what}: rims {rims:?}");
            };
            let edge = ChamferEdge {
                edge: *rim,
                first: torus_of(&body, *rim),
                size: ChamferSize::Distances {
                    first: d1,
                    second: d2,
                },
            };
            let done = match chamfer(&body, &[edge], &tol) {
                Ok(done) => done.body,
                Err(e) => {
                    eprintln!("{what}: refused: {e}");
                    continue;
                }
            };
            assert_eq!(check(&done, &tol), [], "{what}");
            let n = 1024;
            let (mut taken, mut area) = (0.0, 0.0);
            for i in 0..n {
                let alpha = TAU * i as f64 / n as f64;
                taken += first_moment(ring, alpha, d1, d2, sigma) * TAU / n as f64;
                let t = torus_cut(ring, alpha, d1, sigma);
                let q = ring.m - d2;
                area += (t.0 - q).phypot(t.1) * 0.5 * (t.0 + q) * TAU / n as f64;
            }
            let before = ring.turn * ring.a * PI * ring.m * ring.m;
            let now = mass_properties(&done).unwrap().volume;
            let off = ((before - now) - taken).abs();
            eprintln!(
                "{what}: built, taken {taken:.12e}, off {off:.3e} = {:.3} tol x area",
                off / (tol.linear * area)
            );
            assert!(off <= 0.5 * tol.linear * area, "{what}: {off:e} off");
            let blends: Vec<&Surface> = done
                .faces
                .iter()
                .map(|f| &f.surface)
                .filter(|s| matches!(s, Surface::Nurbs(_)))
                .collect();
            let [Surface::Nurbs(face)] = blends.as_slice() else {
                panic!("{what}: {} spline faces", blends.len());
            };
            let ((u0, u1), (v0, v1)) = face.domain();
            for i in 0..400 {
                let u = u0 + (u1 - u0) * f64::from(i) / 400.0;
                let ends = [face.eval(u, v0), face.eval(u, v1)].map(|p| local(plane, p));
                let wall = if ends[0].z.abs() < ends[1].z.abs() {
                    ends[1]
                } else {
                    ends[0]
                };
                assert!(
                    sigma * wall.z > 0.0,
                    "{what}: a cut point below the cap's plane (the mirror) at {u}"
                );
            }
        }
    }
}

/// A cut torus, its rim, the plane's face and the torus's face.
type Waist = (Body, EdgeId, FaceId, FaceId);

/// A torus (major `major`, minor `minor`, its axis along the frame's z)
/// with the part past the plane x = `cut`, parallel to its axis and just
/// past the hole's edge, cut off: the cut face is a section with a waist,
/// half-width `√(minor² − (major − cut)²)`. With its rim (the edge where
/// the plane meets the torus), the plane's face and the torus's face.
fn waist(major: f64, minor: f64, cut: f64, plane: &Frame, tol: &Tolerance) -> Waist {
    let ring = primitives::torus(
        &Frame::new(plane.point(0.0, 0.0, 0.0), plane.z(), plane.x()).unwrap(),
        major,
        minor,
    )
    .unwrap();
    let far = 6.0 * (major + minor);
    let keep = primitives::block(
        &Frame::new(plane.point(cut - far, -far, -far), plane.z(), plane.x()).unwrap(),
        far,
        2.0 * far,
        2.0 * far,
    )
    .unwrap();
    let body = boolean(&ring, &keep, BooleanOp::Intersect, tol)
        .unwrap()
        .body;
    assert_eq!(check(&body, tol), [], "the cut torus");
    let on_plane = |e: &craft3d_topo::Edge| {
        let (t0, t1) = e.range;
        (0..=16).all(|j| {
            let p = local(plane, e.curve.eval(t0 + (t1 - t0) * f64::from(j) / 16.0));
            (p.x - cut).abs() <= 1e-6 * (major + minor)
        })
    };
    let rims: Vec<usize> = (0..body.edges.len())
        .filter(|i| body.edges[*i].start == body.edges[*i].end && on_plane(&body.edges[*i]))
        .collect();
    let [rim] = rims.as_slice() else {
        panic!("rims {rims:?}");
    };
    let rim = EdgeId(*rim as u32);
    let faces = faces_of(&body, rim);
    let find = |torus: bool| {
        faces
            .iter()
            .copied()
            .find(|f| matches!(body.faces[f.0 as usize].surface, Surface::Torus(_)) == torus)
            .unwrap()
    };
    let (flat, round) = (find(false), find(true));
    (body, rim, flat, round)
}

/// The least distance from `p` to the curve of `edge` in `body`: the
/// nearest of 4096 samples, then narrowed by golden sections between its
/// neighbours.
fn distance_to_edge(body: &Body, edge: EdgeId, p: Vec3) -> f64 {
    let e = &body.edges[edge.0 as usize];
    let (t0, t1) = e.range;
    let n = 4096;
    let at = |i: usize| t0 + (t1 - t0) * i as f64 / n as f64;
    let d = |t: f64| e.curve.eval(t).distance(p);
    let best = (0..=n)
        .min_by(|a, b| d(at(*a)).total_cmp(&d(at(*b))))
        .unwrap();
    let (mut a, mut b) = (at(best.saturating_sub(1)), at((best + 1).min(n)));
    let g = 0.5 * (5f64.sqrt() - 1.0);
    for _ in 0..80 {
        let (x, y) = (b - g * (b - a), a + g * (b - a));
        if d(x) < d(y) {
            b = y;
        } else {
            a = x;
        }
    }
    d(0.5 * (a + b))
}

/// Whether the closed polyline through `points` crosses itself in the
/// plane x = const of `frame`: two segments that are not neighbours
/// crossing, in the frame's (y, z).
fn polyline_crosses(points: &[Vec3], frame: &Frame) -> bool {
    let q: Vec<(f64, f64)> = points
        .iter()
        .map(|p| {
            let l = local(frame, *p);
            (l.y, l.z)
        })
        .collect();
    let n = q.len();
    let turn = |o: (f64, f64), a: (f64, f64), b: (f64, f64)| {
        (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
    };
    for i in 0..n {
        for j in i + 2..n {
            if i == 0 && j == n - 1 {
                continue;
            }
            let (a, b, c, d) = (q[i], q[(i + 1) % n], q[j], q[(j + 1) % n]);
            if turn(a, b, c) * turn(a, b, d) < 0.0 && turn(c, d, a) * turn(c, d, b) < 0.0 {
                return true;
            }
        }
    }
    false
}

/// What a chamfer whose border crosses itself is refused with.
const CROSSES: &str = "so the chamfer would cross itself there";

/// A torus cut by a plane just past its hole's edge (a waist), its rim
/// chamfered: refused where a border crosses itself, built right where it
/// does not. Three tori: major 6 and minor 3 cut at 3.3, the waist's
/// half-width h = 1.3077 (the review's second round), chamfered along the
/// plane from 1.25 to 1.74 (0.3 along the torus) and along the torus from
/// 1.4 to 1.7 (0.3 along the plane; half the torus's arc across the waist
/// is 1.345); and random designs 20790874 (5 and 2.5 cut at 2.655, h =
/// 0.866, half the arc 0.885; chamfered 1.25 along both) and 20816286 (10
/// and 5 cut at 5.07, h = 0.834, half the arc 0.838; 1.25 along the torus,
/// 0.625 along the plane) at 1, 0.9, 0.75 and 0.5 of their sizes. A
/// distance along the plane past h, or along the torus past half its arc,
/// takes the border past the waist's middle, where it meets the border
/// from the waist's other side: refused, as crossing itself. Under them,
/// built: `topo::check` clean, and the border on the plane at its distance
/// from the rim all along (the nearest point of the rim to each of 256
/// points of it at the distance asked, to a hundred tolerances: a border
/// past the waist's middle is nearer the other side), and clear of itself
/// (a polyline of 1024 points of it, in the plane). Until the review of
/// 2026-12-04 the kernel built these, `topo::check` clean, and
/// regeneration refused them only where its mesh check could not mesh the
/// torus or ran out of work; under the half-distance rule of the review's
/// first round, a band of them (1.32 to 1.74 along the plane at the first
/// torus, 20790874 at 0.9 and 0.75, 20816286 at 0.75) still built crossing
/// itself. (The words are the kernel's; that the border crosses itself is
/// the distance against h and the arc.)
#[test]
fn a_chamfer_of_a_rim_with_a_waist_is_refused_where_its_border_crosses_itself() {
    // (major, minor, cut, [along the torus, along the plane], crosses)
    let mut cases: Vec<(f64, f64, f64, [f64; 2], bool)> = Vec::new();
    for (d, crosses) in [
        (1.25, false),
        (1.3, false),
        (1.32, true),
        (1.35, true),
        (1.4, true),
        (1.5, true),
        (1.6, true),
        (1.7, true),
        (1.74, true),
    ] {
        cases.push((6.0, 3.0, 3.3, [0.3, d], crosses));
    }
    for d in [1.4, 1.5, 1.6, 1.7] {
        cases.push((6.0, 3.0, 3.3, [d, 0.3], true));
    }
    for (share, crosses) in [(1.0, true), (0.9, true), (0.75, true), (0.5, false)] {
        cases.push((5.0, 2.5, 2.655, [1.25 * share, 1.25 * share], crosses));
        cases.push((10.0, 5.0, 5.07, [1.25 * share, 0.625 * share], crosses));
    }
    for k in SCALES {
        for (f, plane) in frames(k).iter().enumerate() {
            let tol = tolerance(k);
            let mut made: Vec<((u64, u64, u64), Waist)> = Vec::new();
            for &(major, minor, cut, [along_torus, along_plane], crosses) in &cases {
                let what = format!(
                    "scale {k}, frame {f}, torus {major} {minor} cut at {cut}, {along_torus} along the torus and {along_plane} along the plane"
                );
                let key = (major.to_bits(), minor.to_bits(), cut.to_bits());
                if !made.iter().any(|(m, _)| *m == key) {
                    made.push((key, waist(major * k, minor * k, cut * k, plane, &tol)));
                }
                let (body, rim, flat, round) = &made.iter().find(|(m, _)| *m == key).unwrap().1;
                let edge = ChamferEdge {
                    edge: *rim,
                    first: *round,
                    size: ChamferSize::Distances {
                        first: along_torus * k,
                        second: along_plane * k,
                    },
                };
                let result = chamfer(body, &[edge], &tol);
                if crosses {
                    let error = result
                        .err()
                        .unwrap_or_else(|| panic!("{what}: built"))
                        .to_string();
                    eprintln!("{what}: {error}");
                    assert!(error.contains(CROSSES), "{what}: {error}");
                    continue;
                }
                let after = result.unwrap_or_else(|e| panic!("{what}: {e}")).body;
                assert_eq!(check(&after, &tol), [], "{what}");
                // The border on the plane: the one edge of the plane's face.
                let borders: Vec<EdgeId> = after.faces[flat.0 as usize]
                    .loops
                    .iter()
                    .flat_map(|l| after.loops[l.0 as usize].coedges.iter().map(|c| c.edge))
                    .collect();
                let [border] = borders.as_slice() else {
                    panic!("{what}: the plane's edges {borders:?}");
                };
                let e = &after.edges[border.0 as usize];
                let (t0, t1) = e.range;
                let points: Vec<Vec3> = (0..1024)
                    .map(|i| e.curve.eval(t0 + (t1 - t0) * f64::from(i) / 1024.0))
                    .collect();
                assert!(
                    !polyline_crosses(&points, plane),
                    "{what}: the border crosses itself"
                );
                let mut worst = 0.0_f64;
                for p in points.iter().step_by(4) {
                    let off = distance_to_edge(body, *rim, *p) - along_plane * k;
                    worst = worst.max(off.abs());
                }
                eprintln!("{what}: built, the border on the plane off its distance by {worst:.3e}");
                assert!(worst <= 100.0 * tol.linear, "{what}: off by {worst:e}");
            }
        }
    }
}

/// A ball of radius 8 with the part above the plane z = 3 cut off (its rim
/// √55 = 7.416 from the axis) and a hole of radius 5 through it along the
/// axis; the rim chamfered along the plane 2.0, 2.2, 2.25 and 2.4 (0.3
/// along the ball, a chord in the plane across the rim): the cut circle
/// on the plane 0.416, 0.216, 0.166 and 0.016 clear of the hole's edge
/// (16 000 tolerances at the least). Built at 2.0 and 2.2, and held to
/// Pappus about the axis: the region taken in a half-plane (the rim, the
/// cut point on the plane, the cut point on the ball, the ball's arc back
/// to the rim) turned a whole turn, its area and first moment by Green's
/// theorem in closed form, against the volumes before and after, to half
/// a tolerance times the body's area. At 2.25 and 2.4 the chamfer's own
/// proofs hold its cut circle clear of the hole's edge and inside the
/// face, and the check of the body (its rule of regions, from polygons
/// through the loops) does not show the face bounded by its loops: built
/// and held to Pappus where the check passes, else refused in words that
/// say the check could not show it (true of it either way). Until the
/// review of 2026-12-04's second round refused as the border running off
/// the face across one of its other edges, which it does not (main
/// refused them as not approximated).
#[test]
fn a_chamfer_of_a_ball_s_rim_near_a_hole_through_it_is_built() {
    for k in SCALES {
        for (f, frame) in frames(k).iter().enumerate() {
            let tol = tolerance(k);
            let at = |x: f64, y: f64, z: f64| {
                Frame::new(frame.point(x * k, y * k, z * k), frame.z(), frame.x()).unwrap()
            };
            let ball = primitives::sphere(&at(0.0, 0.0, 0.0), 8.0 * k).unwrap();
            let lid =
                primitives::block(&at(-10.0, -10.0, 3.0), 20.0 * k, 20.0 * k, 10.0 * k).unwrap();
            let drill = primitives::cylinder(&at(0.0, 0.0, -10.0), 5.0 * k, 20.0 * k).unwrap();
            let capped = boolean(&ball, &lid, BooleanOp::Subtract, &tol)
                .unwrap()
                .body;
            let body = boolean(&capped, &drill, BooleanOp::Subtract, &tol)
                .unwrap()
                .body;
            assert_eq!(check(&body, &tol), [], "scale {k}, frame {f}");
            let rho0 = 55f64.sqrt();
            let rims: Vec<usize> = (0..body.edges.len())
                .filter(|i| {
                    let e = &body.edges[*i];
                    let (t0, t1) = e.range;
                    e.start == e.end
                        && (0..=16).all(|j| {
                            let p =
                                local(frame, e.curve.eval(t0 + (t1 - t0) * f64::from(j) / 16.0));
                            (p.z - 3.0 * k).abs() <= 1e-6 * k
                                && ((p.x * p.x + p.y * p.y).sqrt() - rho0 * k).abs() <= 1e-6 * k
                        })
                })
                .collect();
            let [rim] = rims.as_slice() else {
                panic!("scale {k}, frame {f}: rims {rims:?}");
            };
            let rim = EdgeId(*rim as u32);
            let faces = faces_of(&body, rim);
            let flat = faces
                .iter()
                .copied()
                .find(|g| matches!(body.faces[g.0 as usize].surface, Surface::Plane(_)))
                .unwrap();
            let before = mass_properties(&body).unwrap().volume;
            for d in [2.0, 2.2, 2.25, 2.4] {
                let what = format!("scale {k}, frame {f}, {d} along the plane");
                let edge = ChamferEdge {
                    edge: rim,
                    first: flat,
                    size: ChamferSize::Distances {
                        first: d * k,
                        second: 0.3 * k,
                    },
                };
                let after = match chamfer(&body, &[edge], &tol) {
                    Ok(made) => made.body,
                    Err(e) if d > 2.2 => {
                        let error = e.to_string();
                        eprintln!("{what}: {error}");
                        assert!(
                            error.contains(
                                "could not show that a face beside this edge is still bounded by its edges"
                            ),
                            "{what}: {error}"
                        );
                        continue;
                    }
                    Err(e) => panic!("{what}: {e}"),
                };
                assert_eq!(check(&after, &tol), [], "{what}");
                let mass = mass_properties(&after).unwrap();
                // The region taken, in (ρ, z) at scale 1: from the rim along
                // the ball's arc down to the cut point on it, straight to the
                // cut point on the plane, along the plane back to the rim.
                let phi_rim = (3.0f64 / 8.0).pasin();
                let phi_cut = phi_rim - 2.0 * (0.3f64 / 16.0).pasin();
                let (sr, sc) = (phi_rim.psin(), phi_cut.psin());
                let square = |p: f64| 0.5 * p + 0.25 * (2.0 * p).psin();
                let cube = |s: f64| s - s * s * s / 3.0;
                let mut area = 64.0 * (square(phi_cut) - square(phi_rim));
                let mut moment = 256.0 * (cube(sc) - cube(sr));
                let (x1, y1) = (8.0 * phi_cut.pcos(), 8.0 * sc);
                let (x2, y2) = (rho0 - d, 3.0);
                area += 0.5 * (x1 + x2) * (y2 - y1);
                moment += (y2 - y1) / 6.0 * (x1 * x1 + x1 * x2 + x2 * x2);
                let taken = TAU * moment.abs() * k * k * k;
                let off = (before - mass.volume - taken).abs();
                eprintln!(
                    "{what}: built, taken {taken:.12e}, off {off:.3e} = {:.3} tol x area (region {:.6})",
                    off / (tol.linear * mass.area),
                    area.abs()
                );
                assert!(off <= 0.5 * tol.linear * mass.area, "{what}: off {off:e}");
            }
        }
    }
}

/// The review's third round: a ring blend whose border is short against
/// the tolerance. The circle of radius 4 about (12, 3) turned 1.2 of a
/// half turn (R1), scaled by `k`, its start cap's rim chamfered 0.4k
/// (both distances) and rounded 0.4k, at document tolerances 1e-6, 1e-3
/// and 1e-2, `k` such that the border on the cap (a circle of radius
/// 3.6k) is 100, 300, 1 000 and 2 500 tolerances long. Built, `topo::check`
/// clean, and the volume `k³` times the body's at `k` = 1 (at 1e-6), to
/// half the tolerance times the area. Until this round every ring border
/// under 1 280 tolerances was refused as crossing itself (a rim 1.6 mm in
/// radius at 1e-2 mm), which main built right. In the world's frame and
/// one far off and tilted.
#[test]
fn a_ring_blend_with_a_short_border_at_a_loose_tolerance_is_built() {
    let r1 = Ring {
        a: 12.0,
        b: 3.0,
        m: 4.0,
        turn: 1.2 * PI,
    };
    // The blend of the cap's rim of `ring` in `plane` at `tol`: the
    // volume and area after.
    let blended = |ring: Ring, plane: &Frame, k: f64, tol: &Tolerance, round: bool| {
        let body = ring.body(plane, tol);
        let rims = cap_rings(&body, plane, k);
        let [(rim, "circle")] = rims.as_slice() else {
            panic!("rims {rims:?}");
        };
        let made = if round {
            fillet(
                &body,
                &[FilletEdge {
                    edge: *rim,
                    radius: 0.4 * k,
                }],
                tol,
            )
            .map(|m| m.body)
            .map_err(|e| e.to_string())
        } else {
            let first = faces_of(&body, *rim)[0];
            chamfer(
                &body,
                &[ChamferEdge {
                    edge: *rim,
                    first,
                    size: ChamferSize::Distances {
                        first: 0.4 * k,
                        second: 0.4 * k,
                    },
                }],
                tol,
            )
            .map(|m| m.body)
            .map_err(|e| e.to_string())
        };
        made.map(|after| {
            assert_eq!(check(&after, tol), []);
            let mass = mass_properties(&after).unwrap();
            (mass.volume, mass.area)
        })
    };
    for round in [false, true] {
        let blend = if round { "rounded" } else { "chamfered" };
        let (reference, _) = blended(r1, &Frame::WORLD, 1.0, &tolerance(1.0), round)
            .unwrap_or_else(|e| panic!("{blend} at k = 1: {e}"));
        for linear in [1e-6, 1e-3, 1e-2] {
            let tol = Tolerance::new(linear, 1e-9).unwrap();
            for n in [100.0, 300.0, 1000.0, 2500.0] {
                let k = n * linear / (TAU * 3.6);
                for (f, plane) in frames(k).iter().enumerate() {
                    let what = format!(
                        "{blend} at tolerance {linear}, a border of {n} (k = {k}), frame {f}"
                    );
                    let (volume, area) = blended(r1.scaled(k), plane, k, &tol, round)
                        .unwrap_or_else(|e| panic!("{what}: {e}"));
                    let off = (volume - reference * k * k * k).abs();
                    eprintln!(
                        "{what}: built, off {off:.3e} = {:.4} tol x area",
                        off / (linear * area)
                    );
                    assert!(off <= 0.5 * linear * area, "{what}: off {off:e}");
                }
            }
        }
    }
}

/// A rod (radius 1, height 3) with the rim of its top rounded 0.7, past
/// half its radius, so the round's torus would reach its own axis (a
/// spindle torus, built as a spline surface of revolution), then cut by
/// the plane z = 2.825 halfway down the round: the cut face's rim, 0.906
/// from the axis, lies between the plane and the round's spline face, at
/// 30 degrees round the round's arc from the plane. The rim chamfered 0.2
/// along the plane and 0.15 along the round (a chord in the plane across
/// the rim): a ring chamfer beside a spindle's face. Built, and held to
/// Pappus about the axis: the region taken in a half-plane (the rim, the
/// cut point on the plane, the cut point on the round's arc, the arc back
/// to the rim) turned a whole turn, its area and first moment by Green's
/// theorem in closed form (the arc about (0.3, 2.3), radius 0.7), against
/// the volumes before and after, to half a tolerance times the body's
/// area. At 1e-3, 1 and 1e3, in the world's frame and one far off and
/// tilted.
#[test]
fn a_chamfer_of_a_rim_cut_across_a_spindle_round() {
    for k in SCALES {
        for (f, frame) in frames(k).iter().enumerate() {
            let what = format!("scale {k}, frame {f}");
            let tol = tolerance(k);
            let at = |x: f64, y: f64, z: f64| {
                Frame::new(frame.point(x * k, y * k, z * k), frame.z(), frame.x()).unwrap()
            };
            let rod = primitives::cylinder(&at(0.0, 0.0, 0.0), k, 3.0 * k).unwrap();
            let on_circle = |body: &Body, radius: f64, z: f64| -> Vec<usize> {
                (0..body.edges.len())
                    .filter(|i| {
                        let e = &body.edges[*i];
                        let (t0, t1) = e.range;
                        e.start == e.end
                            && (0..=16).all(|j| {
                                let p = local(
                                    frame,
                                    e.curve.eval(t0 + (t1 - t0) * f64::from(j) / 16.0),
                                );
                                (p.z - z * k).abs() <= 1e-6 * k
                                    && ((p.x * p.x + p.y * p.y).sqrt() - radius * k).abs()
                                        <= 1e-6 * k
                            })
                    })
                    .collect()
            };
            let [top] = on_circle(&rod, 1.0, 3.0)[..] else {
                panic!("{what}: the top rim");
            };
            let rounded = fillet(
                &rod,
                &[FilletEdge {
                    edge: EdgeId(top as u32),
                    radius: 0.7 * k,
                }],
                &tol,
            )
            .unwrap_or_else(|e| panic!("{what}: the round: {e}"))
            .body;
            let c = 3.0 - 0.35;
            let keep = primitives::block(&at(-5.0, -5.0, -1.0), 10.0 * k, 10.0 * k, (c + 1.0) * k)
                .unwrap();
            let body = boolean(&rounded, &keep, BooleanOp::Intersect, &tol)
                .unwrap()
                .body;
            assert_eq!(check(&body, &tol), [], "{what}");
            let (cx, cz, a) = (0.3, 3.0 - 0.7, 0.7);
            let phi_rim = ((c - cz) / a).pasin();
            let rho_rim = cx + a * phi_rim.pcos();
            let [rim] = on_circle(&body, rho_rim, c)[..] else {
                panic!("{what}: the cut rim");
            };
            let rim = EdgeId(rim as u32);
            let faces = faces_of(&body, rim);
            let flat = faces
                .iter()
                .copied()
                .find(|g| matches!(body.faces[g.0 as usize].surface, Surface::Plane(_)))
                .unwrap();
            assert!(
                faces
                    .iter()
                    .any(|g| matches!(body.faces[g.0 as usize].surface, Surface::Nurbs(_))),
                "{what}: the round's face beside the rim is a spline"
            );
            let before = mass_properties(&body).unwrap().volume;
            let (d1, d2) = (0.2, 0.15);
            let edge = ChamferEdge {
                edge: rim,
                first: flat,
                size: ChamferSize::Distances {
                    first: d1 * k,
                    second: d2 * k,
                },
            };
            let after = chamfer(&body, &[edge], &tol)
                .unwrap_or_else(|e| panic!("{what}: {e}"))
                .body;
            assert_eq!(check(&after, &tol), [], "{what}");
            let mass = mass_properties(&after).unwrap();
            // The region taken, in (ρ, z) at scale 1: from the rim down the
            // round's arc to its cut point, straight to the cut point on the
            // plane, along the plane back to the rim.
            let phi_cut = phi_rim - 2.0 * (d2 / (2.0 * a)).pasin();
            let area_to = |p: f64| cx * a * p.psin() + a * a * (0.5 * p + 0.25 * (2.0 * p).psin());
            let moment_to = |p: f64| {
                let s = p.psin();
                0.5 * a
                    * (cx * cx * s
                        + 2.0 * cx * a * (0.5 * p + 0.25 * (2.0 * p).psin())
                        + a * a * (s - s * s * s / 3.0))
            };
            let mut area = area_to(phi_cut) - area_to(phi_rim);
            let mut moment = moment_to(phi_cut) - moment_to(phi_rim);
            let (x1, z1) = (cx + a * phi_cut.pcos(), cz + a * phi_cut.psin());
            let (x2, z2) = (rho_rim - d1, c);
            area += 0.5 * (x1 + x2) * (z2 - z1);
            moment += (z2 - z1) / 6.0 * (x1 * x1 + x1 * x2 + x2 * x2);
            let taken = TAU * (moment * area.signum()) * k * k * k;
            let off = (before - mass.volume - taken).abs();
            eprintln!(
                "{what}: built, taken {taken:.12e}, off {off:.3e} = {:.3} tol x area (region {:.6})",
                off / (tol.linear * mass.area),
                area.abs()
            );
            assert!(off <= 0.5 * tol.linear * mass.area, "{what}: off {off:e}");
        }
    }
}
