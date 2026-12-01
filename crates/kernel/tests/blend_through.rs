//! A chamfer is the face that joins two cut lines, each its distance from
//! the edge along its face: it cuts a convex corner off and fills a
//! concave one. Where the line across the edge from one cut line to the
//! other would pass through a face beside the edge (a pipe lying in a
//! plate, chamfered far along the pipe: the line runs through the pipe),
//! there is no chamfer of that size, and it is refused as too large. What
//! was built there until 2026-11-13 was a solid that passed every check
//! and was not the chamfer: material taken from the pipe at a concave
//! edge, material added to a groove at a convex one.
//!
//! The oracles are the sections across the edge worked out by hand in 2D
//! (docs/design/blends.md › *A chamfer through a face beside it*): what a
//! chamfer adds or takes is the triangle of the edge and its two feet,
//! less the circular segment of the pipe between the edge and the foot on
//! it (a Bézier hump's by Gauss-Legendre, exact for its polynomial); the
//! size past which the line enters the pipe is where the lens it cuts
//! from the pipe, `R (1 - cos α)` (α the angle between the line and the
//! pipe's tangent at the foot on it), grows past the tolerance: short of
//! that the line is within the tolerance of one that stays clear, and the
//! chamfer builds.
//! Found by bisection on that depth. At the scales 1e-3, 1 and 1e6, in the
//! world and in a tilted frame away from the origin.
//!
//! The plate is 60 x 40 x 10 (x along the pipe, y across, z up, in the
//! frame of the test); the pipe has radius 10 and its axis at
//! (y, z) = (20, 16). United with the plate it rises 16 above the top
//! between y = 12 and y = 28, at concave edges; taken out of the plate it
//! leaves a groove 4 deep, whose rims are convex.

// Test code: a failure in a helper is a failed test.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_math::Portable;
mod boolean_common;
mod common;

use boolean_common::{SCALES, assert_close, mass, tolerance};
use craft3d_geom::Surface;
use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::probe::{OnFace, Probe};
use craft3d_kernel::boolean::{BooleanOp, Place, boolean, classify_points};
use craft3d_kernel::chamfer::{ChamferEdge, ChamferFace, ChamferSize, chamfer};
use craft3d_kernel::extrude::extrude;
use craft3d_kernel::primitives;
use craft3d_kernel::profile::{Curve2, SketchCurve, Spline2, detect_profiles};
use craft3d_math::{Frame, Tolerance, Vec3};
use craft3d_topo::{Body, EdgeId, FaceId, check};
use std::f64::consts::PI;

type P = [f64; 2];

/// The pipe's radius and axis, and the high edge where it leaves the
/// top, in the section (y, z).
const R: f64 = 10.0;
const C: P = [20.0, 16.0];
const E: P = [28.0, 10.0];

/// The world and two frames away from the origin, one of them tilted.
fn frames(k: f64) -> Vec<Frame> {
    let mut all = common::frames(k);
    all.push(
        Frame::new(
            Vec3::new(400.0 * k, -300.0 * k, 250.0 * k),
            Vec3::new(-2.0, 1.0, 2.0),
            Vec3::new(0.0, 1.0, -0.5),
        )
        .unwrap(),
    );
    all
}

fn triangle(p: P, q: P, r: P) -> f64 {
    0.5 * ((q[0] - p[0]) * (r[1] - p[1]) - (r[0] - p[0]) * (q[1] - p[1])).abs()
}

/// The foot on the pipe `b` of arc from the edge: up its wall (the pipe
/// on the plate) or down it (the groove).
fn on_pipe(b: f64, up: bool) -> P {
    let start = (E[1] - C[1]).patan2(E[0] - C[0]);
    let t = start + if up { b / R } else { -b / R };
    [C[0] + R * t.pcos(), C[1] + R * t.psin()]
}

/// What the chamfer `a` along the top and `b` along the pipe adds (the
/// pipe) or takes (the groove) per unit of length: the triangle of the
/// edge and the two feet less the segment of the pipe's circle between
/// the edge and the foot on it, which lies inside the triangle.
fn section_area(a: f64, b: f64, up: bool) -> f64 {
    let phi = b / R;
    triangle(E, [E[0] + a, E[1]], on_pipe(b, up)) - 0.5 * R * R * (phi - phi.psin())
}

/// `(G1 - G2) . (G2 - C)`, G1 the foot on the top and G2 the one on the
/// pipe: positive while the line from G2 to G1 leaves the pipe's circle
/// outward, so it meets the circle nowhere else between them; zero where
/// it is tangent there.
fn clearance(a: f64, b: f64, up: bool) -> f64 {
    let (g1, g2) = ([E[0] + a, E[1]], on_pipe(b, up));
    (g1[0] - g2[0]) * (g2[0] - C[0]) + (g1[1] - g2[1]) * (g2[1] - C[1])
}

/// How deep the lens is that the line from G2 to G1 cuts from the pipe's
/// circle where it enters it at G2 (scale 1): `R (1 - cos α)`, the sine of
/// α the clearance over the line's length and the radius; none where it
/// leaves the circle outward.
fn lens(a: f64, b: f64, up: bool) -> f64 {
    let (g1, g2) = ([E[0] + a, E[1]], on_pipe(b, up));
    let sine = clearance(a, b, up) / ((g1[0] - g2[0]).phypot(g1[1] - g2[1]) * R);
    if sine >= 0.0 {
        0.0
    } else {
        R * (1.0 - (1.0 - sine * sine).sqrt())
    }
}

/// The tolerance at scale 1: a lens no deeper is within the tolerance of
/// none.
const DEEP: f64 = 1e-6;

/// The scale of the size `(a, b)` at which its line enters the pipe by a
/// lens deeper than [`DEEP`]: bisection between a scale where it does
/// not and one where it does.
fn touching(a: f64, b: f64, up: bool) -> f64 {
    let (mut lo, mut hi) = (1e-6, 1.0);
    assert!(lens(lo * a, lo * b, up) <= DEEP && lens(a, b, up) > DEEP);
    for _ in 0..200 {
        let middle = 0.5 * (lo + hi);
        if lens(middle * a, middle * b, up) <= DEEP {
            lo = middle;
        } else {
            hi = middle;
        }
    }
    0.5 * (lo + hi)
}

/// The pipe's segment below the top (the union) or the groove's area.
fn dip() -> f64 {
    let t = C[1] - 10.0;
    R * R * (t / R).pacos() - t * (R * R - t * t).sqrt()
}

/// The plate and the pipe, united or the pipe taken out, built from a
/// block and a cylinder in `frame` at scale `k`.
fn plate_and_pipe(frame: &Frame, k: f64, op: BooleanOp) -> Body {
    let plate = primitives::block(frame, 60.0 * k, 40.0 * k, 10.0 * k).unwrap();
    let axis = Frame::new(frame.point(0.0, C[0] * k, C[1] * k), frame.x(), frame.y()).unwrap();
    let pipe = primitives::cylinder(&axis, R * k, 60.0 * k).unwrap();
    boolean(&plate, &pipe, op, &tolerance(k)).unwrap().body
}

/// The edge whose middle is nearest `point`.
fn edge_near(body: &Body, point: Vec3) -> EdgeId {
    let (index, _) = body
        .edges
        .iter()
        .enumerate()
        .map(|(i, e)| {
            (
                i,
                e.curve.eval(0.5 * (e.range.0 + e.range.1)).distance(point),
            )
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap();
    EdgeId(index as u32)
}

fn faces_of(body: &Body, edge: EdgeId) -> Vec<FaceId> {
    (0..body.faces.len())
        .filter(|i| {
            body.faces[*i]
                .loops
                .iter()
                .flat_map(|l| &body.loop_(*l).unwrap().coedges)
                .any(|c| c.edge == edge)
        })
        .map(|i| FaceId(i as u32))
        .collect()
}

/// The edge where the pipe leaves the top at `y` (12 or 28, in the
/// section), with the face beside it that is not a plane first: the size
/// is `(b, a)`, `b` along the pipe and `a` along the top.
fn pipe_edge(body: &Body, frame: &Frame, k: f64, y: f64, a: f64, b: f64) -> (ChamferEdge, FaceId) {
    let edge = edge_near(body, frame.point(30.0 * k, y * k, 10.0 * k));
    let pipe = faces_of(body, edge)
        .into_iter()
        .find(|f| !matches!(body.faces[f.0 as usize].surface, Surface::Plane(_)))
        .unwrap();
    (
        ChamferEdge {
            edge,
            first: pipe,
            size: ChamferSize::Distances {
                first: b * k,
                second: a * k,
            },
        },
        pipe,
    )
}

/// The chamfer of the pipe's edges at the scale of the size `s`: both,
/// or the high one alone.
fn bevel(body: &Body, frame: &Frame, k: f64, a: f64, b: f64, both: bool) -> Vec<ChamferEdge> {
    let mut edges = vec![pipe_edge(body, frame, k, E[0], a, b).0];
    if both {
        edges.push(pipe_edge(body, frame, k, 40.0 - E[0], a, b).0);
    }
    edges
}

#[test]
fn a_chamfer_beside_a_pipe_is_the_section_until_its_line_enters_the_pipe() {
    let a = 1.0;
    let v0 = 24000.0 + 60.0 * (PI * R * R - dip());
    for k in SCALES {
        let tol = tolerance(k);
        for frame in frames(k) {
            let body = plate_and_pipe(&frame, k, BooleanOp::Union);
            assert_close(mass(&body).volume, v0 * k * k * k, "the union");
            // Up to 4.4657 of arc along the pipe its line stays outside
            // it, and up to 4.4702 it enters it by a lens no deeper than the
            // tolerance (4.467: 8.2e-8, 4.469: 5.4e-7): the chamfer adds the
            // section, on one edge or both, as 0.1.0 built it.
            for (b, both) in [(2.0, false), (4.0, true), (4.467, false), (4.469, false)] {
                assert!(lens(a, b, true) <= DEEP);
                let made = chamfer(&body, &bevel(&body, &frame, k, a, b, both), &tol)
                    .unwrap_or_else(|e| panic!("{b} at {k}: {e}"));
                assert_eq!(check(&made.body, &tol), [], "{b} at {k}");
                let edges = if both { 2.0 } else { 1.0 };
                let expected = (v0 + edges * 60.0 * section_area(a, b, true)) * k * k * k;
                let got = mass(&made.body).volume;
                assert_close(got, expected, "volume");
                assert!(got > v0 * k * k * k, "a concave chamfer adds");
            }
            // Past it no chamfer of the size exists: too large for the
            // pipe, and what fits is the size whose lens is the tolerance
            // deep, as a whole (both distances scaled together).
            for b in [4.6, 8.0, 30.0] {
                assert!(lens(a, b, true) > DEEP);
                let (edge, pipe) = pipe_edge(&body, &frame, k, E[0], a, b);
                let error = chamfer(&body, &[edge], &tol).unwrap_err();
                let KernelError::ChamferTooLarge {
                    face,
                    distance,
                    largest,
                    ..
                } = error
                else {
                    panic!("{b} at {k}: {error}");
                };
                assert_eq!(face, pipe, "{b} at {k}");
                assert_close(distance, b * k, "the distance said");
                let at = touching(a, b, true);
                assert!(
                    (largest - at * b * k).abs() <= 1e-4 * at * b * k,
                    "{b} at {k}: {largest} for {}",
                    at * b * k
                );
                // Just below it the chamfer is built and is the section;
                // just past it, refused.
                let s = 0.99 * largest / (b * k);
                let made = chamfer(&body, &bevel(&body, &frame, k, a * s, b * s, false), &tol)
                    .unwrap_or_else(|e| panic!("{b} scaled by {s} at {k}: {e}"));
                assert_eq!(check(&made.body, &tol), []);
                let expected = (v0 + 60.0 * section_area(a * s, b * s, true)) * k * k * k;
                assert_close(mass(&made.body).volume, expected, "volume at what fits");
                let s = 1.01 * largest / (b * k);
                let past = chamfer(&body, &bevel(&body, &frame, k, a * s, b * s, false), &tol);
                assert!(
                    matches!(past, Err(KernelError::ChamferTooLarge { .. })),
                    "{past:?}"
                );
            }
        }
    }
}

#[test]
fn a_chamfer_along_a_groove_is_the_section_until_its_line_leaves_the_material() {
    // The rims of the groove are convex: the chamfer takes the section,
    // until its line runs out of the material into the groove (3.35575 of
    // arc down the groove with 1 along the top) by a lens deeper than the
    // tolerance (3.36023). Past it what was built added
    // material to the groove: 8 gave 21576.95 against the grooved plate's
    // 21316.23 (2026-11-13).
    let a = 1.0;
    let v0 = 24000.0 - 60.0 * dip();
    for k in SCALES {
        let tol = tolerance(k);
        for frame in frames(k) {
            let body = plate_and_pipe(&frame, k, BooleanOp::Subtract);
            assert_close(mass(&body).volume, v0 * k * k * k, "the groove");
            for (b, both) in [(1.0, false), (2.0, true), (3.357, false), (3.359, false)] {
                assert!(lens(a, b, false) <= DEEP);
                let made = chamfer(&body, &bevel(&body, &frame, k, a, b, both), &tol)
                    .unwrap_or_else(|e| panic!("{b} at {k}: {e}"));
                assert_eq!(check(&made.body, &tol), [], "{b} at {k}");
                let edges = if both { 2.0 } else { 1.0 };
                let expected = (v0 - edges * 60.0 * section_area(a, b, false)) * k * k * k;
                let got = mass(&made.body).volume;
                assert_close(got, expected, "volume");
                assert!(got < v0 * k * k * k, "a convex chamfer takes");
            }
            for b in [3.4, 5.0, 8.0] {
                assert!(lens(a, b, false) > DEEP);
                let (edge, pipe) = pipe_edge(&body, &frame, k, E[0], a, b);
                let error = chamfer(&body, &[edge], &tol).unwrap_err();
                let KernelError::ChamferTooLarge { face, largest, .. } = error else {
                    panic!("{b} at {k}: {error}");
                };
                assert_eq!(face, pipe, "{b} at {k}");
                let at = touching(a, b, false);
                assert!(
                    (largest - at * b * k).abs() <= 1e-4 * at * b * k,
                    "{b} at {k}: {largest} for {}",
                    at * b * k
                );
                let s = 0.99 * largest / (b * k);
                let made = chamfer(&body, &bevel(&body, &frame, k, a * s, b * s, false), &tol)
                    .unwrap_or_else(|e| panic!("{b} scaled by {s} at {k}: {e}"));
                let expected = (v0 - 60.0 * section_area(a * s, b * s, false)) * k * k * k;
                assert_close(mass(&made.body).volume, expected, "volume at what fits");
            }
        }
    }
}

/// A cubic Bézier in the section.
struct Bez([P; 4]);

impl Bez {
    fn at(&self, u: f64) -> P {
        let w = [
            (1.0 - u) * (1.0 - u) * (1.0 - u),
            3.0 * u * (1.0 - u) * (1.0 - u),
            3.0 * u * u * (1.0 - u),
            u * u * u,
        ];
        let p = &self.0;
        [
            w[0] * p[0][0] + w[1] * p[1][0] + w[2] * p[2][0] + w[3] * p[3][0],
            w[0] * p[0][1] + w[1] * p[1][1] + w[2] * p[2][1] + w[3] * p[3][1],
        ]
    }

    fn d(&self, u: f64) -> P {
        let w = [
            -3.0 * (1.0 - u) * (1.0 - u),
            3.0 * (1.0 - u) * (1.0 - u) - 6.0 * u * (1.0 - u),
            6.0 * u * (1.0 - u) - 3.0 * u * u,
            3.0 * u * u,
        ];
        let p = &self.0;
        [
            w[0] * p[0][0] + w[1] * p[1][0] + w[2] * p[2][0] + w[3] * p[3][0],
            w[0] * p[0][1] + w[1] * p[1][1] + w[2] * p[2][1] + w[3] * p[3][1],
        ]
    }

    /// Half the integral of y z' - z y' from `u0` to `u1`: Gauss-Legendre
    /// with five points, exact for the polynomial of degree five.
    fn green(&self, u0: f64, u1: f64) -> f64 {
        const X: [f64; 5] = [
            -0.906_179_845_938_664,
            -0.538_469_310_105_683_1,
            0.0,
            0.538_469_310_105_683_1,
            0.906_179_845_938_664,
        ];
        const W: [f64; 5] = [
            0.236_926_885_056_189_1,
            0.478_628_670_499_366_5,
            0.568_888_888_888_888_9,
            0.478_628_670_499_366_5,
            0.236_926_885_056_189_1,
        ];
        let (m, h) = (0.5 * (u0 + u1), 0.5 * (u1 - u0));
        X.iter()
            .zip(W)
            .map(|(x, w)| {
                let u = m + h * x;
                let (p, q) = (self.at(u), self.d(u));
                w * 0.5 * (p[0] * q[1] - p[1] * q[0])
            })
            .sum::<f64>()
            * h
    }

    /// The parameter of the point `d` from the start, near the start.
    fn at_distance(&self, d: f64) -> f64 {
        let start = self.at(0.0);
        let (mut lo, mut hi) = (0.0, 0.5);
        for _ in 0..200 {
            let middle = 0.5 * (lo + hi);
            let q = self.at(middle);
            if (q[0] - start[0]).phypot(q[1] - start[1]) < d {
                lo = middle;
            } else {
                hi = middle;
            }
        }
        0.5 * (lo + hi)
    }
}

/// A hump on the plate in place of the pipe: a cubic Bézier from the edge
/// at (28, 10) up and over to (12, 10), bulging out over the top like the
/// pipe. A straight edge between a plane and a spline face, which the
/// construction in place chamfers, measuring each distance straight in
/// the plane across the edge.
const HUMP: Bez = Bez([[28.0, 10.0], [34.0, 22.0], [6.0, 22.0], [12.0, 10.0]]);

fn hump_profile(k: f64) -> Vec<SketchCurve> {
    let line = |id: u64, s: P, e: P| SketchCurve {
        id,
        curve: Curve2::Line {
            start: [s[0] * k, s[1] * k],
            end: [e[0] * k, e[1] * k],
        },
    };
    vec![
        line(1, [0.0, 0.0], [40.0, 0.0]),
        line(2, [40.0, 0.0], [40.0, 10.0]),
        line(3, [40.0, 10.0], E),
        SketchCurve {
            id: 4,
            curve: Curve2::Spline(Spline2 {
                degree: 3,
                knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
                control: HUMP.0.iter().map(|p| [p[0] * k, p[1] * k]).collect(),
            }),
        },
        line(5, [12.0, 10.0], [0.0, 10.0]),
        line(6, [0.0, 10.0], [0.0, 0.0]),
    ]
}

/// The foot on the hump `b` from the edge (straight), and what the
/// chamfer `a` along the top and `b` adds per unit of length: the region
/// bounded by the top from the edge to its foot, the line to the foot on
/// the hump and the hump back to the edge (Green's theorem: the triangle
/// of the two lines from the edge less the hump's piece).
fn hump_section(a: f64, b: f64) -> (P, f64, f64) {
    let u = HUMP.at_distance(b);
    let (g1, g2) = ([E[0] + a, E[1]], HUMP.at(u));
    let lines = 0.5 * ((E[0] * g1[1] - g1[0] * E[1]) + (g1[0] * g2[1] - g2[0] * g1[1]));
    let added = lines - HUMP.green(0.0, u);
    // The hump's outward normal at G2: the profile runs round it
    // counter-clockwise, so out is to the right of the way it runs.
    let t = HUMP.d(u);
    let n = [t[1], -t[0]];
    let clearance = (g1[0] - g2[0]) * n[0] + (g1[1] - g2[1]) * n[1];
    (g2, added, clearance)
}

#[test]
fn a_chamfer_beside_a_spline_hump_is_refused_where_its_line_enters_the_hump() {
    // The same, with a spline face: its line enters the hump from 3.5098
    // along it (straight, with 1 along the top). Past it what was built in
    // place filled the corner and cut into the hump.
    let a = 1.0;
    for k in SCALES {
        let tol = tolerance(k);
        for frame in frames(k) {
            let profiles = detect_profiles(&hump_profile(k), &tol).unwrap();
            // The profile's (u, v) are the frame's (y, z); the extrusion
            // runs along the frame's x.
            let along = Frame::new(frame.origin(), frame.x(), frame.y()).unwrap();
            let body = extrude(&profiles, &along, 0.0, 60.0 * k, &tol)
                .unwrap()
                .body;
            let v0 = mass(&body).volume;
            for b in [2.0, 3.0] {
                let (_, added, clearance) = hump_section(a, b);
                assert!(clearance > 0.0);
                let made = chamfer(&body, &bevel(&body, &frame, k, a, b, false), &tol)
                    .unwrap_or_else(|e| panic!("{b} at {k}: {e}"));
                assert_eq!(check(&made.body, &tol), [], "{b} at {k}");
                let got = mass(&made.body).volume;
                let expected = v0 + 60.0 * added * k * k * k;
                assert!(
                    (got - expected).abs() <= 1e-7 * expected,
                    "{b} at {k}: {got} for {expected}"
                );
            }
            for b in [4.0, 6.0] {
                let (_, _, clearance) = hump_section(a, b);
                assert!(clearance < 0.0);
                let error =
                    chamfer(&body, &bevel(&body, &frame, k, a, b, false), &tol).unwrap_err();
                assert!(
                    error
                        .to_string()
                        .contains("pass through a face beside the edge"),
                    "{b} at {k}: {error}"
                );
            }
        }
    }
}

/// An ogee on the plate in place of the pipe: a clamped cubic B-spline
/// from the edge at (28, 10) out over the top and back (its nose overhangs
/// the top between z = 12 and 17), up to z = 24 and down to (12, 10); it
/// bends one way and then the other.
const OGEE: [P; 7] = [
    [28.0, 10.0],
    [31.0, 12.0],
    [31.0, 15.0],
    [26.0, 17.0],
    [27.0, 24.0],
    [12.0, 24.0],
    [12.0, 10.0],
];
const OGEE_KNOTS: [f64; 11] = [0.0, 0.0, 0.0, 0.0, 0.25, 0.5, 0.75, 1.0, 1.0, 1.0, 1.0];

/// The ogee's point and derivative at `u`, by de Boor's algorithm (and
/// the derivative's, the B-spline of the differences).
fn ogee_at(u: f64) -> (P, P) {
    let span = (3..7)
        .rev()
        .find(|&i| OGEE_KNOTS[i] <= u)
        .unwrap_or(3)
        .min(6);
    let mut d: Vec<P> = (0..4).map(|j| OGEE[span - 3 + j]).collect();
    // The derivative's control points, degree 2.
    let mut q: Vec<P> = (0..3)
        .map(|j| {
            let i = span - 3 + j + 1;
            let h = 3.0 / (OGEE_KNOTS[i + 3] - OGEE_KNOTS[i]);
            [
                h * (OGEE[i][0] - OGEE[i - 1][0]),
                h * (OGEE[i][1] - OGEE[i - 1][1]),
            ]
        })
        .collect();
    for r in 1..=3 {
        for j in (r..=3).rev() {
            let i = span - 3 + j;
            let a = (u - OGEE_KNOTS[i]) / (OGEE_KNOTS[i + 4 - r] - OGEE_KNOTS[i]);
            d[j] = [
                (1.0 - a) * d[j - 1][0] + a * d[j][0],
                (1.0 - a) * d[j - 1][1] + a * d[j][1],
            ];
        }
    }
    for r in 1..=2 {
        for j in (r..=2).rev() {
            let i = span - 3 + j + 1;
            let a = (u - OGEE_KNOTS[i]) / (OGEE_KNOTS[i + 3 - r] - OGEE_KNOTS[i]);
            q[j] = [
                (1.0 - a) * q[j - 1][0] + a * q[j][0],
                (1.0 - a) * q[j - 1][1] + a * q[j][1],
            ];
        }
    }
    (d[3], q[2])
}

fn ogee_profile(k: f64) -> Vec<SketchCurve> {
    let line = |id: u64, s: P, e: P| SketchCurve {
        id,
        curve: Curve2::Line {
            start: [s[0] * k, s[1] * k],
            end: [e[0] * k, e[1] * k],
        },
    };
    vec![
        line(1, [0.0, 0.0], [40.0, 0.0]),
        line(2, [40.0, 0.0], [40.0, 10.0]),
        line(3, [40.0, 10.0], E),
        SketchCurve {
            id: 4,
            curve: Curve2::Spline(Spline2 {
                degree: 3,
                knots: OGEE_KNOTS.to_vec(),
                control: OGEE.iter().map(|p| [p[0] * k, p[1] * k]).collect(),
            }),
        },
        line(5, [12.0, 10.0], [0.0, 10.0]),
        line(6, [0.0, 10.0], [0.0, 0.0]),
    ]
}

#[test]
fn a_chamfer_beside_an_ogee_is_refused_where_the_ogee_bends_back_across_its_line() {
    // 8 along the ogee (straight, as the construction in place measures)
    // and 3 along the top: the feet at (31, 10) and (26.958, 17.933), and
    // the chamfer face meets both faces turning as the concave edge does
    // (sines 0.891 and 0.084). Yet the line between the feet cuts the
    // ogee's nose off: (30, 13.5) is inside the nose and beyond the line,
    // and the region the chamfer would add crosses itself. Until
    // 2026-11-13 (after the check at the borders) it was built and lost
    // about 147 mm³; so did 9 and 2, and 8 and 4.
    let line_side = |a: f64, b: f64, p: P| {
        // Which side of the line between the feet `p` is on, the edge's
        // side positive: the foot on the ogee where it first comes the
        // straight distance `b` from the edge (found in steps of 1/1000,
        // then by bisection).
        let away = |u: f64| {
            let q = ogee_at(u).0;
            (q[0] - E[0]).phypot(q[1] - E[1])
        };
        let first = (1..=1000)
            .map(|i| f64::from(i) / 1000.0)
            .find(|u| away(*u) >= b)
            .unwrap();
        let (mut lo, mut hi) = (first - 1e-3, first);
        for _ in 0..200 {
            let m = 0.5 * (lo + hi);
            let q = ogee_at(m).0;
            if (q[0] - E[0]).phypot(q[1] - E[1]) < b {
                lo = m;
            } else {
                hi = m;
            }
        }
        let (g1, g2) = ([E[0] + a, E[1]], ogee_at(0.5 * (lo + hi)).0);
        let side = |q: P| (g2[0] - g1[0]) * (q[1] - g1[1]) - (g2[1] - g1[1]) * (q[0] - g1[0]);
        side(p) * side(E) > 0.0
    };
    for (a, b) in [(3.0, 8.0), (2.0, 9.0), (4.0, 8.0)] {
        // The nose's point lies inside the ogee (left of it as it runs
        // from the edge) and beyond the line.
        assert!(!line_side(a, b, [30.0, 13.5]), "{a} {b}");
    }
    for k in SCALES {
        let tol = tolerance(k);
        for frame in frames(k) {
            let profiles = detect_profiles(&ogee_profile(k), &tol).unwrap();
            let along = Frame::new(frame.origin(), frame.x(), frame.y()).unwrap();
            let body = extrude(&profiles, &along, 0.0, 60.0 * k, &tol)
                .unwrap()
                .body;
            for (a, b) in [(3.0, 8.0), (2.0, 9.0), (4.0, 8.0)] {
                match chamfer(&body, &bevel(&body, &frame, k, a, b, false), &tol) {
                    Err(error) => assert!(
                        error
                            .to_string()
                            .contains("pass through a face beside the edge"),
                        "{a} {b} at {k}: {error}"
                    ),
                    Ok(made) => panic!(
                        "{a} {b} at {k}: built, {} to {}",
                        mass(&body).volume,
                        mass(&made.body).volume
                    ),
                }
            }
            // A small one, whose trace on the ogee runs before it bends
            // back, is built and fills the corner.
            let made = chamfer(&body, &bevel(&body, &frame, k, 0.5, 1.0, false), &tol)
                .unwrap_or_else(|e| panic!("0.5 and 1 at {k}: {e}"));
            assert_eq!(check(&made.body, &tol), []);
            assert!(mass(&made.body).volume > mass(&body).volume);
        }
    }
}

#[test]
fn a_chamfer_beside_a_cone_is_refused_where_its_line_enters_the_cone_near_one_end() {
    // The plate and a cone along x in place of the pipe: its axis at
    // (y, z) = (20, 16), radius 10 at x = 0 narrowing to 7 at the plate's
    // end (its apex at x = 200). Its sections across the edge where it
    // leaves the top change along the edge, and the line from 1 along the
    // top to b along the cone first enters the cone near the narrow end.
    // Worked out in each plane across the edge (the cone's trace there a
    // conic, the feet straight from the edge, x of the edge in steps of
    // 1/60): up to 3.4907 it enters the cone only where the plane has
    // left the face (past x = 60, the plate's end); at 3.5 on the face by
    // a lens up to 5.9e-6 deep at x 59.77 to 59.99, in the planes through
    // the edge at x 59.53 to 59.75; at 3.55 in those from x 57.37, at 3.6
    // from 55.07. The planes looked at, a sixty-fourth of the edge's
    // parameter apart, are at x 58.78, 59.39 and 60 near that end.
    for k in SCALES {
        let tol = tolerance(k);
        for frame in frames(k) {
            let plate = primitives::block(&frame, 60.0 * k, 40.0 * k, 10.0 * k).unwrap();
            let axis =
                Frame::new(frame.point(0.0, C[0] * k, C[1] * k), frame.x(), frame.y()).unwrap();
            let cone = primitives::cone(&axis, R * k, 200.0 * k).unwrap();
            let joined = boolean(&plate, &cone, BooleanOp::Union, &tol).unwrap().body;
            let beyond = primitives::block(
                &Frame::new(
                    frame.point(60.0 * k, -50.0 * k, -50.0 * k),
                    frame.z(),
                    frame.x(),
                )
                .unwrap(),
                300.0 * k,
                150.0 * k,
                150.0 * k,
            )
            .unwrap();
            let body = boolean(&joined, &beyond, BooleanOp::Subtract, &tol)
                .unwrap()
                .body;
            // The high edge where the cone leaves the top, at x = 30
            // (radius 8.5: 6.02 off the axis's plane).
            let edge = edge_near(&body, frame.point(30.0 * k, 26.02 * k, 10.0 * k));
            let curved = faces_of(&body, edge)
                .into_iter()
                .find(|f| !matches!(body.faces[f.0 as usize].surface, Surface::Plane(_)))
                .unwrap();
            let request = |b: f64| ChamferEdge {
                edge,
                first: curved,
                size: ChamferSize::Distances {
                    first: b * k,
                    second: k,
                },
            };
            // Clear on the face: built, and it fills the corner; points
            // just off the chamfer face near the narrow end, on the side
            // it leaves empty, are outside.
            for b in [1.0, 3.49] {
                let made = chamfer(&body, &[request(b)], &tol)
                    .unwrap_or_else(|e| panic!("{b} at {k}: {e}"));
                assert_eq!(check(&made.body, &tol), []);
                assert!(mass(&made.body).volume > mass(&body).volume);
                let points = off_the_chamfer(&made.body, &made.faces, &frame, k, &tol);
                assert!(points.len() >= 10, "{b} at {k}: {}", points.len());
                let places = classify_points(&made.body, &points, &tol).unwrap();
                assert!(
                    places.iter().all(|p| *p == Place::Outside),
                    "{b} at {k}: {places:?}"
                );
            }
            // 3.5 enters the cone on the face only between the last two
            // planes looked at: not seen, and built as 0.1.0 built it,
            // wrong by that lens. What the search can miss (a crossing
            // shorter than a sixty-fourth of the edge), pinned.
            assert!(
                chamfer(&body, &[request(3.5)], &tol).is_ok(),
                "3.5 at {k}: the plane at x 59.39 now sees it"
            );
            // From 3.52 the stretch reaches the plane at x 59.39: refused.
            for b in [3.52, 3.55, 3.6] {
                let error = chamfer(
                    &body,
                    &[ChamferEdge {
                        edge,
                        first: curved,
                        size: ChamferSize::Distances {
                            first: b * k,
                            second: k,
                        },
                    }],
                    &tol,
                )
                .unwrap_err();
                assert!(
                    error.to_string().contains("pass through"),
                    "{b} at {k}: {error}"
                );
            }
        }
    }
}

/// Points just off the chamfer face of `body` (`faces` saying which face
/// is what) on the side it leaves empty, where the plate's frame puts x
/// between 59.8 and 59.99 (of 60), inside the face and away from its
/// borders.
fn off_the_chamfer(
    body: &Body,
    faces: &[ChamferFace],
    frame: &Frame,
    k: f64,
    tol: &craft3d_math::Tolerance,
) -> Vec<Vec3> {
    let index = faces
        .iter()
        .position(|f| matches!(f, ChamferFace::Chamfer(_)))
        .unwrap();
    let face = &body.faces[index];
    let probe = Probe::new(body, tol).unwrap();
    let ((u0, u1), (v0, v1)) = face.surface.domain();
    let mut points = Vec::new();
    for i in 0..=400 {
        for j in 2..19 {
            let u = u0 + (u1 - u0) * f64::from(i) / 400.0;
            let v = v0 + (v1 - v0) * f64::from(j) / 20.0;
            let p = face.surface.eval(u, v);
            let x = (p - frame.origin()).dot(frame.x()) / k;
            if !(59.8..59.99).contains(&x) || probe.on_face(index, p).unwrap() != OnFace::In {
                continue;
            }
            let n = face.surface.normal(u, v).unwrap();
            let out = if face.reversed { -n } else { n };
            points.push(p + out * (1e-5 * k));
        }
    }
    points
}

// ----------------------------------------------------------------- a rim

/// A block 20 x 20 x 20 in `frame` less a hole of radius 5 through it
/// along y whose axis is at (x, z) = (10, `zc`).
fn holed(frame: &Frame, k: f64, zc: f64) -> Body {
    let block = primitives::block(frame, 20.0 * k, 20.0 * k, 20.0 * k).unwrap();
    let axis = Frame::new(frame.point(10.0 * k, 0.0, zc * k), frame.y(), frame.x()).unwrap();
    let hole = primitives::cylinder(&axis, 5.0 * k, 20.0 * k).unwrap();
    boolean(&block, &hole, BooleanOp::Subtract, &tolerance(k))
        .unwrap()
        .body
}

/// Every edge of the rim at y = 0 (one circle, or two arcs where the rim
/// touches the bottom), the front face first.
fn rim(body: &Body, frame: &Frame, k: f64, d: f64) -> Vec<ChamferEdge> {
    let mut found = Vec::new();
    for (index, data) in body.edges.iter().enumerate() {
        let middle = data.curve.eval(0.5 * (data.range.0 + data.range.1));
        let local = middle - frame.origin();
        let edge = EdgeId(index as u32);
        let faces = faces_of(body, edge);
        let front = faces
            .iter()
            .copied()
            .find(|f| matches!(body.faces[f.0 as usize].surface, Surface::Plane(_)));
        let hole = faces
            .iter()
            .any(|f| matches!(body.faces[f.0 as usize].surface, Surface::Cylinder(_)));
        if local.dot(frame.y()).abs() <= 1e-9 * k
            && let (Some(front), true) = (front, hole)
        {
            found.push(ChamferEdge {
                edge,
                first: front,
                size: ChamferSize::Distances {
                    first: d * k,
                    second: d * k,
                },
            });
        }
    }
    assert!(!found.is_empty());
    found
}

/// What the chamfer `d` of the rim of the hole that touches the bottom
/// takes from the block: the chamfer's ring where it lies in the block.
/// At `ρ` from the axis (5 to 5 + d) its section is `d - (ρ - 5)` deep, and
/// its circle lies in the block (above the bottom, 5 below the axis) for
/// the angle `2π - 2 acos(5 / ρ)`; with `ρ = 5 + t²`, which takes away the
/// root at `ρ = 5`, Simpson's rule.
fn rim_ring(d: f64) -> f64 {
    let n = 4000;
    let h = d.sqrt() / f64::from(n);
    let mut sum = 0.0;
    for i in 0..=n {
        let t = h * f64::from(i);
        let rho = 5.0 + t * t;
        let angle = 2.0 * PI - 2.0 * (5.0 / rho).min(1.0).pacos();
        let f = (d - (rho - 5.0)) * rho * angle * 2.0 * t;
        let w = if i == 0 || i == n {
            1.0
        } else if i % 2 == 1 {
            4.0
        } else {
            2.0
        };
        sum += w * f;
    }
    sum * h / 3.0
}

#[test]
fn a_chamfer_on_the_rim_of_a_hole_that_touches_the_bottom_is_the_ring_in_the_block() {
    // The hole touches the bottom along a line; the rim is two arcs that
    // go on into each other where they meet the bottom, where the front
    // face has no width under the rim. The chamfer of both is the block
    // less the chamfer's ring where it lies in the block (6289.508178 at
    // 3), its face pinched to a point where the hole touches the bottom:
    // the material is the chamfer's.
    let v0 = 8000.0 - 25.0 * PI * 20.0;
    for k in SCALES {
        let tol = tolerance(k);
        for frame in frames(k) {
            let body = holed(&frame, k, 5.0);
            for d in [3.0, 1.0, 0.25] {
                let edges = rim(&body, &frame, k, d);
                assert_eq!(edges.len(), 2, "two arcs");
                let made =
                    chamfer(&body, &edges, &tol).unwrap_or_else(|e| panic!("{d} at {k}: {e}"));
                assert_eq!(check(&made.body, &tol), [], "{d} at {k}");
                let expected = (v0 - rim_ring(d)) * k * k * k;
                assert_close(mass(&made.body).volume, expected, "volume");
            }
            // With a wall of 1 under the hole the rim is one circle, and
            // a chamfer up to that wall is the block less the ring the
            // chamfer's triangle sweeps (Pappus: its centroid is d / 3
            // out from the rim).
            let body = holed(&frame, k, 6.0);
            let d = 0.5;
            let made = chamfer(&body, &rim(&body, &frame, k, d), &tol).unwrap();
            assert_eq!(check(&made.body, &tol), []);
            let ring = 2.0 * PI * (5.0 + d / 3.0) * 0.5 * d * d;
            assert_close(mass(&made.body).volume, (v0 - ring) * k * k * k, "volume");
            match chamfer(&body, &rim(&body, &frame, k, 1.5), &tol) {
                Err(KernelError::ChamferTooLarge { largest, .. }) => {
                    assert!((largest - k).abs() <= 1e-3 * k, "1.5 at {k}: {largest}");
                }
                other => panic!("1.5 at {k}: {other:?}"),
            }
        }
    }
}

// ------------------------------------------------------------ a bead

/// A clamped cubic B-spline in the section (uniform interior knots).
struct Spline {
    control: Vec<P>,
    knots: Vec<f64>,
}

impl Spline {
    fn new(control: Vec<P>) -> Spline {
        let spans = control.len() - 3;
        let mut knots = vec![0.0; 4];
        knots.extend((1..spans).map(|i| i as f64 / spans as f64));
        knots.extend([1.0; 4]);
        Spline { control, knots }
    }

    /// Its point at `t` (de Boor).
    fn at(&self, t: f64) -> P {
        let p = 3;
        let n = self.control.len();
        let mut span = p;
        while span + 1 < n && self.knots[span + 1] <= t {
            span += 1;
        }
        let mut d: Vec<P> = (0..=p).map(|j| self.control[span - p + j]).collect();
        for r in 1..=p {
            for j in (r..=p).rev() {
                let i = span - p + j;
                let den = self.knots[i + p + 1 - r] - self.knots[i];
                let a = if den > 0.0 {
                    (t - self.knots[i]) / den
                } else {
                    0.0
                };
                d[j] = [
                    (1.0 - a) * d[j - 1][0] + a * d[j][0],
                    (1.0 - a) * d[j - 1][1] + a * d[j][1],
                ];
            }
        }
        d[p]
    }

    /// Half the integral of y z' - z y' from 0 to `t1`: five-point
    /// Gauss-Legendre on each knot span (in each a polynomial of degree
    /// five), with the derivative exact ([`Spline::derivative`]).
    fn green(&self, t1: f64) -> f64 {
        const X: [f64; 5] = [
            -0.906_179_845_938_664,
            -0.538_469_310_105_683_1,
            0.0,
            0.538_469_310_105_683_1,
            0.906_179_845_938_664,
        ];
        const W: [f64; 5] = [
            0.236_926_885_056_189_1,
            0.478_628_670_499_366_5,
            0.568_888_888_888_888_9,
            0.478_628_670_499_366_5,
            0.236_926_885_056_189_1,
        ];
        let mut breaks: Vec<f64> = self.knots.iter().copied().filter(|k| *k < t1).collect();
        breaks.dedup();
        breaks.push(t1);
        let mut sum = 0.0;
        for pair in breaks.windows(2) {
            let (m, h) = (0.5 * (pair[0] + pair[1]), 0.5 * (pair[1] - pair[0]));
            for (x, w) in X.iter().zip(W) {
                let u = m + h * x;
                let (p, q) = (self.at(u), self.derivative(u));
                sum += w * h * 0.5 * (p[0] * q[1] - p[1] * q[0]);
            }
        }
        sum
    }

    /// The derivative exactly: the spline of degree two of the control
    /// points' differences.
    fn derivative(&self, t: f64) -> P {
        let p = 3;
        let n = self.control.len();
        let mut span = p;
        while span + 1 < n && self.knots[span + 1] <= t {
            span += 1;
        }
        // Basis of degree two on the knots without their ends.
        let q: Vec<P> = (0..n - 1)
            .map(|i| {
                let den = self.knots[i + p + 1] - self.knots[i + 1];
                let s = if den > 0.0 { p as f64 / den } else { 0.0 };
                [
                    s * (self.control[i + 1][0] - self.control[i][0]),
                    s * (self.control[i + 1][1] - self.control[i][1]),
                ]
            })
            .collect();
        let knots = &self.knots[1..self.knots.len() - 1];
        let p = 2;
        let span = span - 1;
        let mut d: Vec<P> = (0..=p).map(|j| q[span - p + j]).collect();
        for r in 1..=p {
            for j in (r..=p).rev() {
                let i = span - p + j;
                let den = knots[i + p + 1 - r] - knots[i];
                let a = if den > 0.0 { (t - knots[i]) / den } else { 0.0 };
                d[j] = [
                    (1.0 - a) * d[j - 1][0] + a * d[j][0],
                    (1.0 - a) * d[j - 1][1] + a * d[j][1],
                ];
            }
        }
        d[p]
    }
}

/// The knife edge with a bead: a wedge of 15° between the bottom (y from
/// 0 to 12) and a clamped cubic spline face from the edge at the origin,
/// its control points `s (cos 15°, sin 15°) + n (-sin 15°, cos 15°)`, `n`
/// lifting the third and fourth into a bead near the edge; closed by
/// lines over to the spline's end.
fn bead() -> Spline {
    let (c, s) = (15.0_f64.to_radians().pcos(), 15.0_f64.to_radians().psin());
    let along = [0.0, 0.15, 0.35, 0.55, 0.75, 0.95, 1.3, 2.5, 4.0, 6.0];
    let lift = [0.0, 0.0, 0.45, 0.45, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    Spline::new(
        along
            .iter()
            .zip(lift)
            .map(|(a, n)| [a * c - n * s, a * s + n * c])
            .collect(),
    )
}

fn bead_profile(spline: &Spline, k: f64) -> Vec<SketchCurve> {
    let end = *spline.control.last().unwrap();
    let line = |id: u64, s: P, e: P| SketchCurve {
        id,
        curve: Curve2::Line {
            start: [s[0] * k, s[1] * k],
            end: [e[0] * k, e[1] * k],
        },
    };
    vec![
        line(1, [0.0, 0.0], [12.0, 0.0]),
        line(2, [12.0, 0.0], [12.0, end[1]]),
        line(3, [12.0, end[1]], end),
        SketchCurve {
            id: 4,
            curve: Curve2::Spline(Spline2 {
                degree: 3,
                knots: spline.knots.clone(),
                control: spline
                    .control
                    .iter()
                    .map(|p| [p[0] * k, p[1] * k])
                    .collect(),
            }),
        },
    ]
}

/// What the chamfer `d1` along the spline and `d2` along the bottom takes
/// per unit of length (scale 1): the region bounded by the spline from
/// the edge to its foot (`d1` straight from the edge), the line to the
/// foot on the bottom and the bottom back (Green's theorem); and how far
/// past the line between the feet the spline runs between the edge and its
/// foot, with where along the line (from the foot on the spline towards
/// the other) that is.
fn bead_section(spline: &Spline, d1: f64, d2: f64) -> (f64, f64, f64) {
    let (mut lo, mut hi) = (0.0, 1.0);
    for _ in 0..200 {
        let middle = 0.5 * (lo + hi);
        let p = spline.at(middle);
        if p[0].phypot(p[1]) < d1 {
            lo = middle;
        } else {
            hi = middle;
        }
    }
    let t1 = 0.5 * (lo + hi);
    let (g1, g2) = (spline.at(t1), [d2, 0.0]);
    // Counter-clockwise: the bottom out to G2, the line to G1, the
    // spline back to the edge.
    let lines = 0.5 * (g2[0] * g1[1] - g1[0] * g2[1]);
    let taken = lines - spline.green(t1);
    let length = (g2[0] - g1[0]).phypot(g2[1] - g1[1]);
    let along = [(g2[0] - g1[0]) / length, (g2[1] - g1[1]) / length];
    // Towards the edge (the origin), square to the line.
    let towards = {
        let off = [-g1[0], -g1[1]];
        let a = off[0] * along[0] + off[1] * along[1];
        let t = [off[0] - a * along[0], off[1] - a * along[1]];
        let n = t[0].phypot(t[1]);
        [t[0] / n, t[1] / n]
    };
    let (mut worst, mut at) = (f64::INFINITY, 0.0);
    for i in 0..=4000 {
        let p = spline.at(t1 * f64::from(i) / 4000.0);
        let c = (p[0] - g1[0]) * towards[0] + (p[1] - g1[1]) * towards[1];
        if c < worst {
            worst = c;
            at = (p[0] - g1[0]) * along[0] + (p[1] - g1[1]) * along[1];
        }
    }
    (taken, worst, at)
}

#[test]
fn a_chamfer_beside_a_bead_that_lies_past_its_line_beyond_the_foot_is_built() {
    // The bead lies past the line between the feet only beyond the foot on
    // the spline (along the line's extension, away from the other foot):
    // the line between the feet meets neither face, the spline comes to its
    // foot from the edge's side, and the chamfer is the region between
    // them (0.6943880902 per unit of length for 1 and 4, 0.4355690451 for 1
    // and 2), as 0.1.0 built it. Held against the line rather than the
    // segment between the feet it was refused (2026-11-14).
    let spline = bead();
    let (taken, worst, at) = bead_section(&spline, 1.0, 4.0);
    assert!((taken - 0.694_388_090_2).abs() < 1e-9, "{taken}");
    assert!(
        (worst + 0.2226).abs() < 1e-4 && (at + 0.626).abs() < 1e-3,
        "{worst} at {at}"
    );
    let (taken_2, _, _) = bead_section(&spline, 1.0, 2.0);
    assert!((taken_2 - 0.435_569_045_1).abs() < 1e-9, "{taken_2}");
    for k in SCALES {
        let tol = tolerance(k);
        for frame in frames(k) {
            let profiles = detect_profiles(&bead_profile(&spline, k), &tol).unwrap();
            let along = Frame::new(frame.origin(), frame.x(), frame.y()).unwrap();
            let body = extrude(&profiles, &along, 0.0, 40.0 * k, &tol)
                .unwrap()
                .body;
            let v0 = mass(&body).volume;
            let edge = edge_near(&body, frame.point(20.0 * k, 0.0, 0.0));
            let curved = faces_of(&body, edge)
                .into_iter()
                .find(|f| !matches!(body.faces[f.0 as usize].surface, Surface::Plane(_)))
                .unwrap();
            for d2 in [4.0, 2.0] {
                let (taken, _, _) = bead_section(&spline, 1.0, d2);
                let request = ChamferEdge {
                    edge,
                    first: curved,
                    size: ChamferSize::Distances {
                        first: k,
                        second: d2 * k,
                    },
                };
                let made = chamfer(&body, &[request], &tol)
                    .unwrap_or_else(|e| panic!("1 and {d2} at {k}: {e}"));
                assert_eq!(check(&made.body, &tol), [], "1 and {d2} at {k}");
                let expected = v0 - 40.0 * taken * k * k * k;
                let got = mass(&made.body).volume;
                assert!(
                    (got - expected).abs() <= 1e-7 * v0,
                    "1 and {d2} at {k}: {got} for {expected}"
                );
            }
        }
    }
}

/// Down the bead's far slope: for the chamfer `d1` along the spline and
/// `d2` along the bottom (scale 1), how far the spline beyond its foot runs
/// into the region between the feet (on the edge's side of the line,
/// between the feet), and how far the stretch before the foot lies past
/// the line next to the foot.
fn bead_beyond(spline: &Spline, d1: f64, d2: f64) -> (f64, f64) {
    let (mut lo, mut hi) = (0.0, 1.0);
    for _ in 0..200 {
        let middle = 0.5 * (lo + hi);
        let p = spline.at(middle);
        if p[0].phypot(p[1]) < d1 {
            lo = middle;
        } else {
            hi = middle;
        }
    }
    let t1 = 0.5 * (lo + hi);
    let (g1, g2) = (spline.at(t1), [d2, 0.0]);
    let length = (g2[0] - g1[0]).phypot(g2[1] - g1[1]);
    let along = [(g2[0] - g1[0]) / length, (g2[1] - g1[1]) / length];
    let towards = {
        let off = [-g1[0], -g1[1]];
        let a = off[0] * along[0] + off[1] * along[1];
        let t = [off[0] - a * along[0], off[1] - a * along[1]];
        let n = t[0].phypot(t[1]);
        [t[0] / n, t[1] / n]
    };
    let clearance = |p: P| (p[0] - g1[0]) * towards[0] + (p[1] - g1[1]) * towards[1];
    let at = |p: P| (p[0] - g1[0]) * along[0] + (p[1] - g1[1]) * along[1];
    let mut beyond: f64 = 0.0;
    for i in 1..=200_000 {
        let p = spline.at((t1 + 0.1 * f64::from(i) / 200_000.0).min(1.0));
        let (c, a) = (clearance(p), at(p));
        if !(c > 0.0 && a > 0.0 && a < length) {
            break;
        }
        beyond = beyond.max(c);
    }
    let mut before: f64 = 0.0;
    for i in 1..=200_000 {
        let c = clearance(spline.at(t1 * (1.0 - f64::from(i) / 200_000.0)));
        if c >= 0.0 {
            break;
        }
        before = before.max(-c);
    }
    (beyond, before)
}

#[test]
fn a_chamfer_that_runs_out_tangent_down_a_beads_far_slope_is_built_within_the_tolerance() {
    // The knife edge with the bead, 4 along the bottom and `d1` along the
    // spline, its foot down the bead's far slope: at 0.8373004 the line
    // between the feet is tangent to the spline at its foot. Just short of
    // that the spline comes to its foot from past the line (the bead lies
    // 0.27 past it, along its extension beyond the foot), and the face
    // beyond the foot runs back into the region between the feet: by
    // 2.65e-7 at 0.8370 (within the tolerance: built, the region by
    // Green's theorem, 0.6310934807 per unit of length, and 0.6310930555
    // at 0.8373), by 3.0e-4 at 0.8273 and more further down (refused). Held by the
    // depth of the stretch before the foot, 0.8370 and 0.8373 were refused
    // (2026-11-14); 0.1.0 built them, the same region.
    let spline = bead();
    for (d1, area) in [(0.8370, 0.631_093_480_7), (0.8373, 0.631_093_055_5)] {
        let (taken, _, _) = bead_section(&spline, d1, 4.0);
        assert!((taken - area).abs() < 1e-9, "{d1}: {taken}");
        let (beyond, before) = bead_beyond(&spline, d1, 4.0);
        assert!(beyond <= 1e-6 && before > 0.2, "{d1}: {beyond} {before}");
    }
    for d1 in [0.80, 0.83] {
        let (beyond, _) = bead_beyond(&spline, d1, 4.0);
        assert!(beyond > 1e-4, "{d1}: {beyond}");
    }
    for k in SCALES {
        let tol = tolerance(k);
        for frame in frames(k) {
            let profiles = detect_profiles(&bead_profile(&spline, k), &tol).unwrap();
            let along = Frame::new(frame.origin(), frame.x(), frame.y()).unwrap();
            let body = extrude(&profiles, &along, 0.0, 40.0 * k, &tol)
                .unwrap()
                .body;
            let v0 = mass(&body).volume;
            let edge = edge_near(&body, frame.point(20.0 * k, 0.0, 0.0));
            let curved = faces_of(&body, edge)
                .into_iter()
                .find(|f| !matches!(body.faces[f.0 as usize].surface, Surface::Plane(_)))
                .unwrap();
            let request = |d1: f64| ChamferEdge {
                edge,
                first: curved,
                size: ChamferSize::Distances {
                    first: d1 * k,
                    second: 4.0 * k,
                },
            };
            for d1 in [0.8370, 0.8373] {
                let (taken, _, _) = bead_section(&spline, d1, 4.0);
                let made = chamfer(&body, &[request(d1)], &tol)
                    .unwrap_or_else(|e| panic!("{d1} at {k}: {e}"));
                assert_eq!(check(&made.body, &tol), [], "{d1} at {k}");
                let expected = v0 - 40.0 * taken * k * k * k;
                let got = mass(&made.body).volume;
                assert!(
                    (got - expected).abs() <= 1e-7 * v0,
                    "{d1} at {k}: {got} for {expected}"
                );
            }
            for d1 in [0.80, 0.83] {
                let error = chamfer(&body, &[request(d1)], &tol).unwrap_err();
                assert!(
                    error.to_string().contains("pass through"),
                    "{d1} at {k}: {error}"
                );
            }
        }
    }
}

// A chamfer whose cut line runs past a smooth edge of its face onto the
// face beyond (2026-11-14): a boss whose wall leaves the top as an arc and
// goes on as its tangent plane.

/// How far the boss's wall runs on as its tangent plane.
const RUN: f64 = 10.0;

/// The angle about C of the edge E, where the wall leaves the top.
fn at_edge() -> f64 {
    (E[1] - C[1]).patan2(E[0] - C[0])
}

/// Where the wall's arc ends (`phi` degrees about C) and the unit
/// direction in which its tangent plane goes on from there.
fn tangent_point(phi: f64) -> (P, P) {
    let t = phi.to_radians();
    (
        [C[0] + R * t.pcos(), C[1] + R * t.psin()],
        [-t.psin(), t.pcos()],
    )
}

/// The section (y, z) of the plate (y from 0 to 40, z from 0 to 10) with
/// the boss on its top: its wall leaves the top at E as the arc of the
/// circle about C (the pipe's) counter-clockwise up to `phi` degrees, goes
/// on as the arc's tangent plane for [`RUN`], over to y = 10 and down to
/// the top. Its outline, closed, counter-clockwise; the arc from E (index
/// 3) to the tangent point.
fn boss_outline(phi: f64) -> Vec<P> {
    let (t, dir) = tangent_point(phi);
    let q = [t[0] + RUN * dir[0], t[1] + RUN * dir[1]];
    vec![
        [0.0, 0.0],
        [40.0, 0.0],
        [40.0, 10.0],
        E,
        t,
        q,
        [10.0, q[1]],
        [10.0, 10.0],
        [0.0, 10.0],
    ]
}

/// The area of the polygon through `points` (counter-clockwise: positive).
fn polygon_area(points: &[P]) -> f64 {
    let n = points.len();
    (0..n)
        .map(|i| {
            let (p, q) = (points[i], points[(i + 1) % n]);
            0.5 * (p[0] * q[1] - q[0] * p[1])
        })
        .sum()
}

/// The boss's section: its area and the length round it (scale 1). The
/// arc bulges out of the outline's polygon by its circular segment.
fn boss_section(phi: f64) -> (f64, f64) {
    let outline = boss_outline(phi);
    let theta = phi.to_radians() - at_edge();
    let n = outline.len();
    let mut round = R * theta;
    for i in (0..n).filter(|i| *i != 3) {
        let (p, q) = (outline[i], outline[(i + 1) % n]);
        round += (q[0] - p[0]).phypot(q[1] - p[1]);
    }
    (
        polygon_area(&outline) + 0.5 * R * R * (theta - theta.psin()),
        round,
    )
}

/// The boss along x of `frame`, 40 long, at scale `k`.
fn boss(frame: &Frame, k: f64, phi: f64, tol: &Tolerance) -> Body {
    let outline = boss_outline(phi);
    let n = outline.len();
    let curves: Vec<SketchCurve> = (0..n)
        .map(|i| {
            let (p, q) = (outline[i], outline[(i + 1) % n]);
            let (start, end) = ([p[0] * k, p[1] * k], [q[0] * k, q[1] * k]);
            SketchCurve {
                id: i as u64 + 1,
                curve: if i == 3 {
                    Curve2::Arc {
                        center: [C[0] * k, C[1] * k],
                        start,
                        end,
                    }
                } else {
                    Curve2::Line { start, end }
                },
            }
        })
        .collect();
    let profiles = detect_profiles(&curves, tol).unwrap();
    let along = Frame::new(frame.origin(), frame.x(), frame.y()).unwrap();
    extrude(&profiles, &along, 0.0, 40.0 * k, tol).unwrap().body
}

/// A chamfer of the boss's edge E, `b` of arc along the wall and `a`
/// along the top, worked out in the section (scale 1). The construction
/// in place measures each cut line as the point of its face at the
/// straight distance from the edge that the distance gives on that face
/// (on the wall's circle the chord `2 R sin(b / 2R)`); where the arc ends
/// short of that, the cut line is the point of the tangent plane at that
/// straight distance, the arc goes whole, and the chamfer's line runs
/// from there (docs/design/blends.md › *A cut line carried onto the face
/// beyond*).
struct Cut {
    /// The foot on the wall, and how far along the tangent plane it lies
    /// (zero on the arc).
    foot: P,
    run: f64,
    /// What the chamfer adds per unit of length: the region between the
    /// wall from E to the foot, the line to the top's foot and the top.
    added: f64,
    /// The length of the wall from E to the foot, and of the line.
    wall: f64,
    line: f64,
    /// How far the arc reaches past the line, between the feet, found
    /// among 40001 points of it (negative where it keeps clear); on the
    /// tangent plane the wall runs on from the arc's end to the foot on
    /// the line, a segment no further past it than the arc's end.
    past: f64,
}

fn cut(phi: f64, b: f64, a: f64) -> Cut {
    let theta = phi.to_radians() - at_edge();
    let (t, dir) = tangent_point(phi);
    let chord = 2.0 * R * (b / (2.0 * R)).psin();
    let g = [E[0] + a, E[1]];
    let (foot, run, arc) = if b <= R * theta {
        (on_pipe(b, true), 0.0, b / R)
    } else {
        // |T - E + s dir| = chord.
        let w = [t[0] - E[0], t[1] - E[1]];
        let half = w[0] * dir[0] + w[1] * dir[1];
        let s = -half + (half * half - (w[0] * w[0] + w[1] * w[1]) + chord * chord).sqrt();
        ([t[0] + s * dir[0], t[1] + s * dir[1]], s, theta)
    };
    let mut outline = vec![E];
    if run > 0.0 {
        outline.push(t);
    }
    outline.push(foot);
    outline.push(g);
    // Clockwise (E up the wall, over to G and back): the arc bulges into
    // the polygon by its segment.
    let added = -polygon_area(&outline) - 0.5 * R * R * (arc - arc.psin());
    let line = (g[0] - foot[0]).phypot(g[1] - foot[1]);
    let w = [(g[0] - foot[0]) / line, (g[1] - foot[1]) / line];
    let mut n = [-w[1], w[0]];
    if (E[0] - foot[0]) * n[0] + (E[1] - foot[1]) * n[1] > 0.0 {
        n = [w[1], -w[0]];
    }
    let mut past = f64::NEG_INFINITY;
    let start = at_edge();
    let steps = 40_000;
    for i in 0..=steps {
        let angle = start + arc * f64::from(i) / f64::from(steps);
        let p = [C[0] + R * angle.pcos(), C[1] + R * angle.psin()];
        let along = (p[0] - foot[0]) * w[0] + (p[1] - foot[1]) * w[1];
        let height = (p[0] - foot[0]) * n[0] + (p[1] - foot[1]) * n[1];
        if (0.0..=line).contains(&along) && height > past {
            past = height;
        }
    }
    Cut {
        foot,
        run,
        added,
        wall: R * arc + run,
        line,
        past,
    }
}

/// The edge E of the boss, its wall (the cylinder face) and its top.
fn boss_edge(body: &Body, frame: &Frame, k: f64) -> (EdgeId, FaceId, FaceId) {
    let edge = edge_near(body, frame.point(20.0 * k, E[0] * k, E[1] * k));
    let faces = faces_of(body, edge);
    let wall = *faces
        .iter()
        .find(|f| matches!(body.faces[f.0 as usize].surface, Surface::Cylinder(_)))
        .unwrap();
    let top = *faces.iter().find(|f| **f != wall).unwrap();
    (edge, wall, top)
}

/// The chamfer of the boss's edge, `b` along the wall and `a` along the
/// top (scale 1), with the wall or the top as the first face.
#[allow(clippy::too_many_arguments)]
fn boss_chamfer(
    body: &Body,
    frame: &Frame,
    k: f64,
    b: f64,
    a: f64,
    wall_first: bool,
    tol: &Tolerance,
) -> Result<craft3d_kernel::chamfer::ChamferResult, KernelError> {
    let (edge, wall, top) = boss_edge(body, frame, k);
    let (first, size) = if wall_first {
        (
            wall,
            ChamferSize::Distances {
                first: b * k,
                second: a * k,
            },
        )
    } else {
        (
            top,
            ChamferSize::Distances {
                first: a * k,
                second: b * k,
            },
        )
    };
    chamfer(body, &[ChamferEdge { edge, first, size }], tol)
}

/// The chamfer built of the boss's edge, held to the section: valid, its
/// volume and area, and its face the plane through both cut lines with its
/// origin where the cut line on the first face starts.
#[allow(clippy::too_many_arguments)]
fn assert_boss_chamfer(
    body: &Body,
    frame: &Frame,
    k: f64,
    phi: f64,
    b: f64,
    a: f64,
    wall_first: bool,
    tol: &Tolerance,
) {
    let (section, round) = boss_section(phi);
    let (v0, a0) = (40.0 * section, 40.0 * round + 2.0 * section);
    let c = cut(phi, b, a);
    let what = format!("{phi}° {b} and {a} at {k}, the wall first {wall_first}");
    let made = boss_chamfer(body, frame, k, b, a, wall_first, tol)
        .unwrap_or_else(|e| panic!("{what}: {e}"));
    assert_eq!(check(&made.body, tol), [], "{what}");
    let m = mass(&made.body);
    assert_close(m.volume, (v0 + 40.0 * c.added) * k * k * k, &what);
    let area = a0 + 40.0 * (c.line - a - c.wall) + 2.0 * c.added;
    assert_close(m.area, area * k * k, &what);
    let faces: Vec<usize> = made
        .faces
        .iter()
        .enumerate()
        .filter(|(_, f)| matches!(f, ChamferFace::Chamfer(_)))
        .map(|(i, _)| i)
        .collect();
    let [face] = faces[..] else {
        panic!("{what}: {faces:?}")
    };
    let Surface::Plane(plane) = &made.body.faces[face].surface else {
        panic!("{what}: not a plane")
    };
    let g = [E[0] + a, E[1]];
    let point = |x: f64, p: P| frame.point(x * k, p[0] * k, p[1] * k);
    let (origin, normal) = (plane.frame().origin(), plane.frame().z());
    for x in [0.0, 40.0] {
        for p in [c.foot, g] {
            let off = (point(x, p) - origin).dot(normal);
            assert!(off.abs() <= 1e-9 * k, "{what}: {off}");
        }
    }
    let first = if wall_first { c.foot } else { g };
    let from = point(0.0, first)
        .distance(origin)
        .min(point(40.0, first).distance(origin));
    assert!(from <= 1e-9 * k, "{what}: the frame's origin {from} off");
}

#[test]
fn a_chamfer_whose_cut_line_runs_past_the_end_of_an_arc_onto_its_tangent_plane_is_built() {
    // Until 2026-11-14 the chamfer face was moved to pass through the
    // plan's foot on the wall's circle, which lies off the tangent plane:
    // with the tangent point at -15°, 4.2 along the wall and 1 along the
    // top left the chamfer face's borders 7.24e-3 off it, an invalid body
    // (in the released 0.1.0 and 0.1.1, where regeneration failed the
    // feature as "not a valid body").
    for k in SCALES {
        let tol = tolerance(k);
        for frame in frames(k) {
            for (phi, sizes) in [(-15.0, [4.2, 4.6, 5.0, 5.5]), (-20.0, [3.5, 4.2, 6.0, 9.0])] {
                let body = boss(&frame, k, phi, &tol);
                let (section, _) = boss_section(phi);
                assert_close(mass(&body).volume, 40.0 * section * k * k * k, "the boss");
                for b in sizes {
                    // On the tangent plane, the line between the feet clear
                    // of the arc.
                    let c = cut(phi, b, 1.0);
                    assert!(c.run > 0.0 && c.run < RUN - 1.0, "{phi} {b}: {}", c.run);
                    assert!(c.past < -1e-3, "{phi} {b}: {}", c.past);
                    for wall_first in [true, false] {
                        assert_boss_chamfer(&body, &frame, k, phi, b, 1.0, wall_first, &tol);
                    }
                }
            }
        }
    }
}

/// The size `a` along the top at which the line of the chamfer 5 along the
/// wall (the tangent point at -15°, the foot on the tangent plane) reaches
/// `target` past the arc (by bisection: the less along the top, the
/// steeper the line and the further the arc reaches past it).
fn along_top_at(target: f64) -> f64 {
    let (mut lo, mut hi) = (0.5, 1.0);
    assert!(cut(-15.0, 5.0, lo).past > target && cut(-15.0, 5.0, hi).past < target);
    for _ in 0..60 {
        let middle = 0.5 * (lo + hi);
        if cut(-15.0, 5.0, middle).past > target {
            lo = middle;
        } else {
            hi = middle;
        }
    }
    0.5 * (lo + hi)
}

#[test]
fn a_chamfer_carried_onto_the_tangent_plane_is_refused_where_its_line_cuts_the_arc() {
    // With the tangent point at -10° the line from the foot on the tangent
    // plane to the top's foot runs through the arc (5 along the wall: by
    // 8.4e-3; 5.5: 1.65e-2): no chamfer of the size exists. Built invalid
    // before 2026-11-14, as above; now too large for the wall, saying the
    // size (both distances together) at which the line enters the wall's
    // circle by the tolerance, the foot then on the arc, which builds.
    // 4.6 (the foot on the arc, its line into the circle) was refused so
    // before.
    for k in SCALES {
        let tol = tolerance(k);
        for frame in frames(k) {
            let body = boss(&frame, k, -10.0, &tol);
            let (_, wall, _) = boss_edge(&body, &frame, k);
            for b in [4.6, 5.0, 5.5] {
                let c = cut(-10.0, b, 1.0);
                assert!(
                    c.past > 1e-3 || lens(1.0, b, true) > 1e-4,
                    "{b}: {}",
                    c.past
                );
                let what = format!("{b} at {k}");
                let error = boss_chamfer(&body, &frame, k, b, 1.0, true, &tol).unwrap_err();
                let KernelError::ChamferTooLarge {
                    face,
                    distance,
                    largest,
                    ..
                } = error
                else {
                    panic!("{what}: {error}");
                };
                assert_eq!(face, wall, "{what}");
                assert_close(distance, b * k, "the distance said");
                let at = touching(1.0, b, true);
                assert!(
                    (largest - at * b * k).abs() <= 1e-4 * at * b * k,
                    "{what}: {largest} for {}",
                    at * b * k
                );
                let s = 0.99 * largest / (b * k);
                assert_boss_chamfer(&body, &frame, k, -10.0, b * s, s, true, &tol);
            }
        }
    }
}

#[test]
fn a_chamfer_carried_onto_the_tangent_plane_with_the_top_first_is_refused_where_its_line_cuts_the_arc()
 {
    // The same chamfers with the top as the first face. Until 2026-11-14
    // the frame kept the plan's foot on the top, which lies on the plane
    // built, so nothing moved and the body was valid, and wrong: the
    // solid bounded by the top, the line and the tangent plane, whose
    // volume grows by the length times the signed area of the region that
    // crosses itself (measured on release/0.1: 1 along the top and 5 along
    // the wall +50.679729, 40 x 1.2669932; 0.5 and 6 -6.535122, a chamfer
    // of a concave edge that takes material away). Now too large for the
    // wall, as with the wall first, with the size at which the line enters
    // the wall's circle by the tolerance, which builds.
    for (b, a) in [(5.0, 1.0), (6.0, 0.5)] {
        let c = cut(-10.0, b, a);
        assert!(c.run > 0.0 && c.past > 1e-3, "{b} {a}: {}", c.past);
    }
    assert!(cut(-10.0, 6.0, 0.5).added < 0.0);
    for k in SCALES {
        let tol = tolerance(k);
        for frame in frames(k) {
            let body = boss(&frame, k, -10.0, &tol);
            let (_, wall, _) = boss_edge(&body, &frame, k);
            for (b, a) in [(5.0, 1.0), (6.0, 0.5)] {
                let what = format!("{a} along the top and {b} along the wall at {k}");
                let error = boss_chamfer(&body, &frame, k, b, a, false, &tol).unwrap_err();
                let KernelError::ChamferTooLarge {
                    face,
                    distance,
                    largest,
                    ..
                } = error
                else {
                    panic!("{what}: {error}");
                };
                assert_eq!(face, wall, "{what}");
                assert_close(distance, b * k, "the distance said");
                let at = touching(a, b, true);
                assert!(
                    (largest - at * b * k).abs() <= 1e-4 * at * b * k,
                    "{what}: {largest} for {}",
                    at * b * k
                );
                let s = 0.99 * largest / (b * k);
                assert_boss_chamfer(&body, &frame, k, -10.0, b * s, a * s, false, &tol);
            }
        }
    }
}

#[test]
fn a_chamfer_carried_onto_the_tangent_plane_is_built_up_to_where_its_line_cuts_the_arc_by_the_tolerance()
 {
    // The tangent point at -15°, 5 along the wall: the line from the foot
    // on the tangent plane clears the arc for `a` along the top from about
    // 0.75 on. Just past that it is clear (by 5e-6) and within the
    // tolerance (the arc 5e-7 past it): built, the section; 2e-6 past it,
    // refused as too large for the wall, with a size that builds.
    let (clear, within, over) = (along_top_at(-5e-6), along_top_at(5e-7), along_top_at(2e-6));
    assert!(
        clear > within && within > over && clear - over < 1e-4,
        "{clear} {within} {over}"
    );
    for k in SCALES {
        let tol = tolerance(k);
        for frame in frames(k) {
            let body = boss(&frame, k, -15.0, &tol);
            let (_, wall, _) = boss_edge(&body, &frame, k);
            for a in [clear, within] {
                for wall_first in [true, false] {
                    assert_boss_chamfer(&body, &frame, k, -15.0, 5.0, a, wall_first, &tol);
                }
            }
            for wall_first in [true, false] {
                let what = format!("{over} at {k}, the wall first {wall_first}");
                let error =
                    boss_chamfer(&body, &frame, k, 5.0, over, wall_first, &tol).unwrap_err();
                let KernelError::ChamferTooLarge {
                    face,
                    distance,
                    largest,
                    ..
                } = error
                else {
                    panic!("{what}: {error}");
                };
                // The distance along the wall, and the largest of it.
                assert_eq!(face, wall, "{what}");
                assert_close(distance, 5.0 * k, "the distance said");
                let s = largest / distance;
                assert!(s < 1.0, "{what}: {largest}");
                assert_boss_chamfer(&body, &frame, k, -15.0, 5.0 * s, over * s, wall_first, &tol);
            }
        }
    }
}

#[test]
fn chamfers_of_bosses_whose_wall_goes_on_as_its_tangent_plane_are_built_where_their_line_is_clear()
{
    // A sweep for refusals of right chamfers and chamfers built wrong: the
    // tangent point from -25° to -5°, from 2.5 to 16 along the wall (on the
    // arc, on the tangent plane and past it) and 0.5 to 2 along the top. On
    // the arc the chamfer is refused exactly where its line enters the
    // wall's circle by a lens deeper than the tolerance; on the tangent
    // plane where the arc reaches past its line by more than the tolerance;
    // past the plane's sharp far edge always; every other one is built and
    // is the section. Sizes within a factor of two of the tolerance from the
    // limit, a foot within 0.05 of the end of the arc or 0.5 of the end of
    // the tangent plane are left out. (2026-11-14: 232 built, 118 refused.)
    let tol = tolerance(1.0);
    let (mut built, mut refused) = (0, 0);
    for frame in [Frame::WORLD, frames(1.0)[2]] {
        for phi in [-25.0, -20.0, -15.0, -12.0, -11.0, -10.0, -5.0] {
            let body = boss(&frame, 1.0, phi, &tol);
            let theta = phi.to_radians() - at_edge();
            let sizes = [2.5, 3.5, 4.5, 5.5, 6.5, 8.0, 10.0, 12.0, 14.0, 16.0];
            for b in sizes {
                let tops: &[f64] = if b > 12.0 { &[1.0] } else { &[0.5, 1.0, 2.0] };
                for &a in tops {
                    let c = cut(phi, b, a);
                    if c.run > RUN + 0.5 {
                        // Past the tangent plane's sharp far edge: no chamfer
                        // that carries its cut line once.
                        let made = boss_chamfer(&body, &frame, 1.0, b, a, true, &tol);
                        assert!(made.is_err(), "{phi}° {b} and {a}: built past the plane");
                        refused += 1;
                        continue;
                    }
                    if (b - R * theta).abs() < 0.05 || c.run > RUN - 0.5 {
                        continue;
                    }
                    let deep = if c.run == 0.0 {
                        lens(a, b, true)
                    } else {
                        c.past
                    };
                    if deep > 0.5 * DEEP && deep < 2.0 * DEEP {
                        continue;
                    }
                    let what = format!("{phi}° {b} and {a}");
                    if deep > DEEP {
                        let made = boss_chamfer(&body, &frame, 1.0, b, a, true, &tol);
                        assert!(
                            made.is_err(),
                            "{what}: built, its line {deep} into the wall"
                        );
                        refused += 1;
                    } else {
                        assert_boss_chamfer(&body, &frame, 1.0, phi, b, a, true, &tol);
                        built += 1;
                    }
                }
            }
        }
    }
    println!("{built} built, {refused} refused");
    assert!(
        built > 100 && refused > 40,
        "{built} built, {refused} refused"
    );
}

/// A plate whose top goes on into a round: the section (y, z) from y = 0 to
/// 40 and z = 0 to 20 with a step down to the top z = 10 at y = 28 (the
/// wall, from z = 10 up), the top running to y = 36 and on into a round of
/// radius 4 about (36, 6) down to the side y = 40. Its outline, and the
/// round's centre and radius.
const ROUND: (P, f64) = ([36.0, 6.0], 4.0);

fn rounded_outline() -> Vec<P> {
    vec![
        [0.0, 0.0],
        [40.0, 0.0],
        [40.0, 6.0],
        [36.0, 10.0],
        E,
        [28.0, 20.0],
        [0.0, 20.0],
    ]
}

/// The rounded plate along x of `frame`, 40 long, at scale `k`; the round
/// is the curve from index 2.
fn rounded(frame: &Frame, k: f64, tol: &Tolerance) -> Body {
    let outline = rounded_outline();
    let n = outline.len();
    let curves: Vec<SketchCurve> = (0..n)
        .map(|i| {
            let (p, q) = (outline[i], outline[(i + 1) % n]);
            let (start, end) = ([p[0] * k, p[1] * k], [q[0] * k, q[1] * k]);
            SketchCurve {
                id: i as u64 + 1,
                curve: if i == 2 {
                    Curve2::Arc {
                        center: [ROUND.0[0] * k, ROUND.0[1] * k],
                        start,
                        end,
                    }
                } else {
                    Curve2::Line { start, end }
                },
            }
        })
        .collect();
    let profiles = detect_profiles(&curves, tol).unwrap();
    let along = Frame::new(frame.origin(), frame.x(), frame.y()).unwrap();
    extrude(&profiles, &along, 0.0, 40.0 * k, tol).unwrap().body
}

/// The chamfer of the rounded plate's edge E, `d` along the top and `e` up
/// the wall (scale 1), past the round's tangent line at y = 36: the foot
/// on the round `d` (straight) from E, the region it fills (between the
/// top, the round, the line to the wall's foot and the wall), the length
/// of the top and round it covers and of its line, and how far the top and
/// the round from E to the foot reach past the line between the feet
/// (among 40001 points; negative where they keep clear).
fn rounded_cut(d: f64, e: f64) -> (P, f64, f64, f64, f64) {
    let ([kx, ky], r) = ROUND;
    let s = [36.0, 10.0];
    // |K + r u(φ) - E|² = d²: 8 cos φ - 4 sin φ = (d² - 96) / 8.
    let amplitude = 80.0_f64.sqrt();
    let phi = ((d * d - 96.0) / (8.0 * amplitude)).pacos() - 4.0_f64.patan2(8.0);
    let foot = [kx + r * phi.pcos(), ky + r * phi.psin()];
    let theta = PI / 2.0 - phi;
    let g = [E[0], E[1] + e];
    let added = polygon_area(&[E, s, foot, g]) - 0.5 * r * r * (theta - theta.psin());
    let line = (g[0] - foot[0]).phypot(g[1] - foot[1]);
    let w = [(g[0] - foot[0]) / line, (g[1] - foot[1]) / line];
    let mut n = [-w[1], w[0]];
    if (E[0] - foot[0]) * n[0] + (E[1] - foot[1]) * n[1] > 0.0 {
        n = [w[1], -w[0]];
    }
    let mut past = f64::NEG_INFINITY;
    for i in 0..=40_000 {
        let u = f64::from(i) / 40_000.0;
        let p = if u <= 0.5 {
            [E[0] + 16.0 * u, E[1]]
        } else {
            let angle = PI / 2.0 - theta * (2.0 * u - 1.0);
            [kx + r * angle.pcos(), ky + r * angle.psin()]
        };
        let along = (p[0] - foot[0]) * w[0] + (p[1] - foot[1]) * w[1];
        if (1e-9..=line).contains(&along) {
            past = past.max((p[0] - foot[0]) * n[0] + (p[1] - foot[1]) * n[1]);
        }
    }
    (foot, added, 8.0 + r * theta, line, past)
}

#[test]
fn a_chamfer_whose_cut_line_runs_past_a_tops_edge_onto_a_round_is_built_or_refused_by_its_line() {
    // A straight edge between two planes, chamfered in place: past y = 36
    // the cut line on the top is carried onto the round, at the straight
    // distance from the edge. Built invalid before 2026-11-14 (the face
    // moved to pass through the top's plane continued); now built, the
    // section, where its line clears the top and the round, and refused as
    // too large where it runs through the top (9 along the top and 1 up the
    // wall: the line from the round to the wall's foot dips under the top)
    // or through the round (11 and 9: it leaves the round inward at its
    // foot and comes out 8.7e-3 above it further up).
    let profile = polygon_area(&rounded_outline()) + 8.0 * (PI / 2.0 - 1.0);
    let perimeter = 40.0 + 6.0 + 2.0 * PI + 8.0 + 10.0 + 28.0 + 20.0;
    let (v0, a0) = (40.0 * profile, 40.0 * perimeter + 2.0 * profile);
    for k in SCALES {
        let tol = tolerance(k);
        for frame in frames(k) {
            let body = rounded(&frame, k, &tol);
            assert_close(mass(&body).volume, v0 * k * k * k, "the rounded plate");
            let edge = edge_near(&body, frame.point(20.0 * k, E[0] * k, E[1] * k));
            let faces = faces_of(&body, edge);
            let top = *faces
                .iter()
                .find(|f| {
                    let Surface::Plane(p) = &body.faces[f.0 as usize].surface else {
                        return false;
                    };
                    p.frame().z().dot(frame.z()).abs() > 0.5
                })
                .unwrap();
            let wall = *faces.iter().find(|f| **f != top).unwrap();
            let request = |d: f64, e: f64, top_first: bool| ChamferEdge {
                edge,
                first: if top_first { top } else { wall },
                size: if top_first {
                    ChamferSize::Distances {
                        first: d * k,
                        second: e * k,
                    }
                } else {
                    ChamferSize::Distances {
                        first: e * k,
                        second: d * k,
                    }
                },
            };
            for (d, e) in [(9.0, 9.0), (10.0, 9.0), (9.5, 6.0)] {
                let (_, added, covered, line, past) = rounded_cut(d, e);
                assert!(past <= 0.0, "{d} {e}: {past}");
                for top_first in [true, false] {
                    let what = format!("{d} and {e} at {k}, the top first {top_first}");
                    let made = chamfer(&body, &[request(d, e, top_first)], &tol)
                        .unwrap_or_else(|error| panic!("{what}: {error}"));
                    assert_eq!(check(&made.body, &tol), [], "{what}");
                    let m = craft3d_topo::mass_properties(&made.body)
                        .unwrap_or_else(|error| panic!("{what}: {error}"));
                    assert_close(m.volume, (v0 + 40.0 * added) * k * k * k, &what);
                    let area = a0 + 40.0 * (line - covered - e) + 2.0 * added;
                    assert_close(m.area, area * k * k, &what);
                }
            }
            for (d, e) in [(9.0, 1.0), (10.0, 3.0), (11.0, 9.0)] {
                let (_, _, _, _, past) = rounded_cut(d, e);
                assert!(past > 1e-3, "{d} {e}: {past}");
                let what = format!("{d} and {e} at {k}");
                let error = chamfer(&body, &[request(d, e, true)], &tol).unwrap_err();
                assert!(
                    matches!(error, KernelError::ChamferTooLarge { .. }),
                    "{what}: {error}"
                );
            }
        }
    }
}

/// The plate and the pipe as one extruded section whose arc above the top
/// is two arcs of the pipe's circle that meet at `split` degrees (a smooth
/// edge between two faces of one cylinder), 40 long along x of `frame`.
fn split_pipe(frame: &Frame, k: f64, split: f64, tol: &Tolerance) -> Body {
    let t = split.to_radians();
    let p1 = [C[0] + R * t.pcos(), C[1] + R * t.psin()];
    let s = |p: P| [p[0] * k, p[1] * k];
    let line = |id: u64, a: P, b: P| SketchCurve {
        id,
        curve: Curve2::Line {
            start: s(a),
            end: s(b),
        },
    };
    let arc = |id: u64, a: P, b: P| SketchCurve {
        id,
        curve: Curve2::Arc {
            center: s(C),
            start: s(a),
            end: s(b),
        },
    };
    let curves = vec![
        line(1, [0.0, 0.0], [40.0, 0.0]),
        line(2, [40.0, 0.0], [40.0, 10.0]),
        line(3, [40.0, 10.0], E),
        arc(4, E, p1),
        arc(5, p1, [12.0, 10.0]),
        line(6, [12.0, 10.0], [0.0, 10.0]),
        line(7, [0.0, 10.0], [0.0, 0.0]),
    ];
    let profiles = detect_profiles(&curves, tol).unwrap();
    let along = Frame::new(frame.origin(), frame.x(), frame.y()).unwrap();
    extrude(&profiles, &along, 0.0, 40.0 * k, tol).unwrap().body
}

#[test]
fn a_chamfer_whose_cut_line_runs_onto_the_next_face_of_one_cylinder_is_the_pipes() {
    // The pipe on the plate with its wall made of two faces of one
    // cylinder, split 2.07 of arc above the edge: the cut line along the
    // wall is carried onto the second face, on the same circle, and the
    // chamfer is the pipe's (built as 0.1.0 built it up to where its line
    // enters the pipe by the tolerance). Past that 0.1.0 built it wrong,
    // as the pipe in one face was until 2026-11-13 (the plan's section,
    // whose foot lies off the first face, stood down): now too large, with
    // the size the pipe in one face is given.
    let v0 = 40.0 * (400.0 + PI * R * R - dip());
    for k in SCALES {
        let tol = tolerance(k);
        for frame in frames(k) {
            let body = split_pipe(&frame, k, -25.0, &tol);
            assert_close(mass(&body).volume, v0 * k * k * k, "the split pipe");
            let edge = edge_near(&body, frame.point(20.0 * k, E[0] * k, E[1] * k));
            let wall = faces_of(&body, edge)
                .into_iter()
                .find(|f| matches!(body.faces[f.0 as usize].surface, Surface::Cylinder(_)))
                .unwrap();
            let request = |b: f64, a: f64| ChamferEdge {
                edge,
                first: wall,
                size: ChamferSize::Distances {
                    first: b * k,
                    second: a * k,
                },
            };
            for b in [1.5, 3.0, 4.0, 4.467, 4.469] {
                let what = format!("{b} at {k}");
                let made = chamfer(&body, &[request(b, 1.0)], &tol)
                    .unwrap_or_else(|e| panic!("{what}: {e}"));
                assert_eq!(check(&made.body, &tol), [], "{what}");
                let expected = (v0 + 40.0 * section_area(1.0, b, true)) * k * k * k;
                assert_close(mass(&made.body).volume, expected, &what);
            }
            for b in [4.6, 8.0] {
                let what = format!("{b} at {k}");
                let error = chamfer(&body, &[request(b, 1.0)], &tol).unwrap_err();
                let KernelError::ChamferTooLarge { largest, .. } = error else {
                    panic!("{what}: {error}");
                };
                let at = touching(1.0, b, true);
                assert!(
                    (largest - at * b * k).abs() <= 1e-4 * at * b * k,
                    "{what}: {largest} for {}",
                    at * b * k
                );
            }
        }
    }
}

/// The control points of the cubic Bézier spline that goes on from the
/// end of the wall's arc at `phi` degrees tangentially, [`RUN`] long, its
/// end `bend` to the left of the tangent (0: the tangent plane itself, as
/// a spline).
fn spline_control(phi: f64, bend: f64) -> [P; 4] {
    let (t, dir) = tangent_point(phi);
    let side = [-dir[1], dir[0]];
    let at = |s: f64, off: f64| {
        [
            t[0] + s * dir[0] + off * side[0],
            t[1] + s * dir[1] + off * side[1],
        ]
    };
    [
        t,
        at(RUN / 3.0, 0.0),
        at(2.0 * RUN / 3.0, bend / 3.0),
        at(RUN, bend),
    ]
}

/// The boss whose wall leaves the top at E as the arc about C up to `phi`
/// degrees and goes on tangentially as a cubic Bézier spline [`RUN`] long
/// whose end lies `bend` to the left of the tangent (0: the tangent plane
/// itself, as a spline face), 40 long along x of `frame`; and its control
/// points.
fn spline_boss(frame: &Frame, k: f64, phi: f64, bend: f64, tol: &Tolerance) -> (Body, [P; 4]) {
    let control = spline_control(phi, bend);
    let t = control[0];
    let q = control[3];
    let s = |p: P| [p[0] * k, p[1] * k];
    let line = |id: u64, a: P, b: P| SketchCurve {
        id,
        curve: Curve2::Line {
            start: s(a),
            end: s(b),
        },
    };
    let curves = vec![
        line(1, [0.0, 0.0], [40.0, 0.0]),
        line(2, [40.0, 0.0], [40.0, 10.0]),
        line(3, [40.0, 10.0], E),
        SketchCurve {
            id: 4,
            curve: Curve2::Arc {
                center: s(C),
                start: s(E),
                end: s(t),
            },
        },
        SketchCurve {
            id: 5,
            curve: Curve2::Spline(Spline2 {
                degree: 3,
                knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
                control: control.iter().map(|p| s(*p)).collect(),
            }),
        },
        line(6, q, [10.0, q[1]]),
        line(7, [10.0, q[1]], [10.0, 10.0]),
        line(8, [10.0, 10.0], [0.0, 10.0]),
        line(9, [0.0, 10.0], [0.0, 0.0]),
    ];
    let profiles = detect_profiles(&curves, tol).unwrap();
    let along = Frame::new(frame.origin(), frame.x(), frame.y()).unwrap();
    (
        extrude(&profiles, &along, 0.0, 40.0 * k, tol).unwrap().body,
        control,
    )
}

/// The plate and the pipe as one extruded section, 40 long along x of
/// `frame`, with the top beside E made of two faces of one plane that meet
/// at y = `split` (or of one face).
fn split_top(frame: &Frame, k: f64, split: Option<f64>, tol: &Tolerance) -> Body {
    let s = |p: P| [p[0] * k, p[1] * k];
    let line = |id: u64, a: P, b: P| SketchCurve {
        id,
        curve: Curve2::Line {
            start: s(a),
            end: s(b),
        },
    };
    let mut curves = vec![
        line(1, [0.0, 0.0], [40.0, 0.0]),
        line(2, [40.0, 0.0], [40.0, 10.0]),
    ];
    match split {
        Some(y) => {
            curves.push(line(3, [40.0, 10.0], [y, 10.0]));
            curves.push(line(4, [y, 10.0], E));
        }
        None => curves.push(line(3, [40.0, 10.0], E)),
    }
    curves.push(SketchCurve {
        id: 5,
        curve: Curve2::Arc {
            center: s(C),
            start: s(E),
            end: s([12.0, 10.0]),
        },
    });
    curves.push(line(6, [12.0, 10.0], [0.0, 10.0]));
    curves.push(line(7, [0.0, 10.0], [0.0, 0.0]));
    let profiles = detect_profiles(&curves, tol).unwrap();
    let along = Frame::new(frame.origin(), frame.x(), frame.y()).unwrap();
    extrude(&profiles, &along, 0.0, 40.0 * k, tol).unwrap().body
}

#[test]
fn a_chamfer_beside_a_pipe_whose_top_is_two_faces_of_one_plane_is_the_whole_tops() {
    // The top beside the pipe made of two faces of one plane, 1.5 from the
    // edge: a cut line on the top past 1.5 is carried onto the second face.
    // Until 2026-11-14 the plan's section stood down there (its foot off
    // the first face) and the chamfer was built where its line runs
    // through the pipe (8 along the pipe and 2 or 3 along the top: built,
    // 26914.246 for 2 at scale 1, where the top of one face is refused with
    // 5.069 as what fits). Now every size is what the top of one face
    // gives: the same volume, or the same refusal.
    let mut refused = 0;
    for (k, frame) in [(1.0, Frame::WORLD), (1e6, frames(1e6)[2])] {
        let tol = tolerance(k);
        let whole = split_top(&frame, k, None, &tol);
        let split = split_top(&frame, k, Some(29.5), &tol);
        for b in [2.0, 3.0, 4.0, 4.4, 4.5, 4.6, 5.0, 6.0, 8.0] {
            for a in [1.0, 2.0, 3.0, 5.0] {
                let what = format!("{b} along the pipe and {a} along the top at {k}");
                let outcome = |body: &Body| {
                    let edge = edge_near(body, frame.point(20.0 * k, E[0] * k, E[1] * k));
                    let pipe = faces_of(body, edge)
                        .into_iter()
                        .find(|f| matches!(body.faces[f.0 as usize].surface, Surface::Cylinder(_)))
                        .unwrap();
                    let request = ChamferEdge {
                        edge,
                        first: pipe,
                        size: ChamferSize::Distances {
                            first: b * k,
                            second: a * k,
                        },
                    };
                    chamfer(body, &[request], &tol).map(|m| {
                        assert_eq!(check(&m.body, &tol), [], "{what}");
                        mass(&m.body).volume
                    })
                };
                match (outcome(&whole), outcome(&split)) {
                    (Ok(one), Ok(two)) => assert_close(two, one, &what),
                    (
                        Err(KernelError::ChamferTooLarge { largest: one, .. }),
                        Err(KernelError::ChamferTooLarge { largest: two, .. }),
                    ) => {
                        assert!((two - one).abs() <= 1e-6 * one, "{what}: {two} for {one}");
                        refused += 1;
                    }
                    (one, two) => panic!("{what}: one face {one:?}, two faces {two:?}"),
                }
            }
        }
    }
    assert!(refused > 10, "{refused}");
}

// A cut line carried onto a spline face beyond the arc (2026-11-26): the
// spline's trace across the edge is a cubic Bézier curve, evaluated here
// on its own; what the chamfer adds or takes is worked out by Green's
// theorem round the region it changes (the arc in closed form, the spline
// by Gauss-Legendre in three points, exact for the degree-five integrand).

/// The point of the cubic Bézier curve `ctrl` at `t`, and its derivative.
fn bezier(ctrl: &[P; 4], t: f64) -> (P, P) {
    let u = 1.0 - t;
    let w = [u * u * u, 3.0 * u * u * t, 3.0 * u * t * t, t * t * t];
    let dw = [
        -3.0 * u * u,
        3.0 * u * u - 6.0 * u * t,
        6.0 * u * t - 3.0 * t * t,
        3.0 * t * t,
    ];
    let (mut p, mut d) = ([0.0; 2], [0.0; 2]);
    for ((c, wi), di) in ctrl.iter().zip(w).zip(dw) {
        p = [p[0] + wi * c[0], p[1] + wi * c[1]];
        d = [d[0] + di * c[0], d[1] + di * c[1]];
    }
    (p, d)
}

/// `½ ∮ (x dy - y dx)` along a segment, along the wall's circle
/// counter-clockwise from the angle `from` to `to`, and along the spline
/// from 0 to `t`.
fn segment_green(p: P, q: P) -> f64 {
    0.5 * (p[0] * q[1] - q[0] * p[1])
}

fn arc_green(from: f64, to: f64) -> f64 {
    0.5 * (R * R * (to - from)
        + R * (C[0] * (to.psin() - from.psin()) - C[1] * (to.pcos() - from.pcos())))
}

fn spline_green(ctrl: &[P; 4], t: f64) -> f64 {
    let root = 0.6_f64.sqrt();
    [(-root, 5.0 / 9.0), (0.0, 8.0 / 9.0), (root, 5.0 / 9.0)]
        .iter()
        .map(|(x, weight)| {
            let (p, d) = bezier(ctrl, 0.5 * t * (1.0 + x));
            weight * 0.5 * t * 0.5 * (p[0] * d[1] - p[1] * d[0])
        })
        .sum()
}

/// The section of the spline boss (scale 1), counter-clockwise.
fn spline_boss_section(phi: f64, ctrl: &[P; 4]) -> f64 {
    let q = ctrl[3];
    let lines = [
        ([0.0, 0.0], [40.0, 0.0]),
        ([40.0, 0.0], [40.0, 10.0]),
        ([40.0, 10.0], E),
        (q, [10.0, q[1]]),
        ([10.0, q[1]], [10.0, 10.0]),
        ([10.0, 10.0], [0.0, 10.0]),
        ([0.0, 10.0], [0.0, 0.0]),
    ];
    lines
        .iter()
        .map(|(p, q)| segment_green(*p, *q))
        .sum::<f64>()
        + arc_green(at_edge(), phi.to_radians())
        + spline_green(ctrl, 1.0)
}

/// How high the wedge rises.
const WEDGE: f64 = 30.0;

/// The wedge between the top and the wall: the section bounded by the top
/// from E to y = 40, up to [`WEDGE`], over to above the spline's end, down
/// to it and back along the spline and the arc to E (the same wall as the
/// spline boss's, the material on its other side: E a convex edge), 40
/// long along x of `frame`.
fn spline_wedge(frame: &Frame, k: f64, ctrl: &[P; 4], tol: &Tolerance) -> Body {
    let q = ctrl[3];
    let s = |p: P| [p[0] * k, p[1] * k];
    let line = |id: u64, a: P, b: P| SketchCurve {
        id,
        curve: Curve2::Line {
            start: s(a),
            end: s(b),
        },
    };
    let curves = vec![
        line(1, E, [40.0, 10.0]),
        line(2, [40.0, 10.0], [40.0, WEDGE]),
        line(3, [40.0, WEDGE], [q[0], WEDGE]),
        line(4, [q[0], WEDGE], q),
        SketchCurve {
            id: 5,
            curve: Curve2::Spline(Spline2 {
                degree: 3,
                knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
                control: ctrl.iter().map(|p| s(*p)).collect(),
            }),
        },
        SketchCurve {
            id: 6,
            curve: Curve2::Arc {
                center: s(C),
                start: s(E),
                end: s(ctrl[0]),
            },
        },
    ];
    let profiles = detect_profiles(&curves, tol).unwrap();
    let along = Frame::new(frame.origin(), frame.x(), frame.y()).unwrap();
    extrude(&profiles, &along, 0.0, 40.0 * k, tol).unwrap().body
}

/// The wedge's section (scale 1), counter-clockwise.
fn wedge_section(phi: f64, ctrl: &[P; 4]) -> f64 {
    let q = ctrl[3];
    let lines = [
        (E, [40.0, 10.0]),
        ([40.0, 10.0], [40.0, WEDGE]),
        ([40.0, WEDGE], [q[0], WEDGE]),
        ([q[0], WEDGE], q),
    ];
    lines
        .iter()
        .map(|(p, q)| segment_green(*p, *q))
        .sum::<f64>()
        - spline_green(ctrl, 1.0)
        - arc_green(at_edge(), phi.to_radians())
}

/// A chamfer of the edge E beside the wall that leaves it as the arc up to
/// `phi` degrees and goes on as the spline `ctrl`, `b` along the wall and
/// `a` along the top (scale 1), as the construction in place measures it:
/// the foot on the wall the chord of `b` (straight) from E, on the arc, or
/// carried onto the spline at its first point that far from E.
struct SplineCut {
    foot: P,
    /// The spline's parameter at the foot, where it lies on the spline.
    on_spline: Option<f64>,
    /// The area between the wall from E to the foot, the line to the top's
    /// foot and the top: what the chamfer adds at a concave edge and takes
    /// at a convex one (signed; positive where it does not cross itself).
    area: f64,
    /// How far the wall from E to the foot reaches past the line between
    /// the feet, among 40001 points of the arc and of the spline, and the
    /// point of the arc where it reaches furthest.
    past: f64,
    deepest: P,
    /// Where the spline comes to the foot from past the line: how deep it
    /// goes into the region between the feet beyond the foot, followed
    /// while it stays there (40000 steps up to its end); zero otherwise.
    runs: f64,
    /// The top's foot, and the unit normal of the line away from E.
    top: P,
    away: P,
}

/// The cut, or `None` where the spline ends short of the foot's distance
/// or meets it more than once (the construction's foot not one point).
fn spline_cut(phi: f64, ctrl: &[P; 4], b: f64, a: f64) -> Option<SplineCut> {
    let start = at_edge();
    let end = phi.to_radians();
    let chord = 2.0 * R * (b / (2.0 * R)).psin();
    let g = [E[0] + a, E[1]];
    let gap = |t: f64| {
        let (p, _) = bezier(ctrl, t);
        (p[0] - E[0]).phypot(p[1] - E[1]) - chord
    };
    let (foot, on_spline, to) = if b <= R * (end - start) {
        (on_pipe(b, true), None, start + b / R)
    } else {
        let steps = 4096;
        let crossings: Vec<(f64, f64)> = (0..steps)
            .map(|i| {
                (
                    f64::from(i) / f64::from(steps),
                    f64::from(i + 1) / f64::from(steps),
                )
            })
            .filter(|(t0, t1)| (gap(*t0) < 0.0) != (gap(*t1) < 0.0))
            .collect();
        let [(mut lo, mut hi)] = crossings[..] else {
            return None;
        };
        for _ in 0..200 {
            let middle = 0.5 * (lo + hi);
            if gap(middle) < 0.0 {
                lo = middle;
            } else {
                hi = middle;
            }
        }
        let t = 0.5 * (lo + hi);
        (bezier(ctrl, t).0, Some(t), end)
    };
    // Round the region: up the wall from E to the foot, to the top's foot,
    // back to E (clockwise where it does not cross itself).
    let mut signed = arc_green(start, to) + segment_green(foot, g) + segment_green(g, E);
    if let Some(t) = on_spline {
        signed += spline_green(ctrl, t);
    }
    let line = (g[0] - foot[0]).phypot(g[1] - foot[1]);
    let w = [(g[0] - foot[0]) / line, (g[1] - foot[1]) / line];
    let mut n = [-w[1], w[0]];
    if (E[0] - foot[0]) * n[0] + (E[1] - foot[1]) * n[1] > 0.0 {
        n = [w[1], -w[0]];
    }
    let at = |p: P| {
        let o = [p[0] - foot[0], p[1] - foot[1]];
        (o[0] * w[0] + o[1] * w[1], o[0] * n[0] + o[1] * n[1])
    };
    let (mut past, mut deepest) = (f64::NEG_INFINITY, E);
    let steps = 40_000;
    for i in 0..=steps {
        let angle = start + (to - start) * f64::from(i) / f64::from(steps);
        let p = [C[0] + R * angle.pcos(), C[1] + R * angle.psin()];
        let (along, height) = at(p);
        if (0.0..=line).contains(&along) && height > past {
            (past, deepest) = (height, p);
        }
    }
    let mut runs = 0.0_f64;
    if let Some(t) = on_spline {
        for i in 0..=steps {
            let (along, height) = at(bezier(ctrl, t * f64::from(i) / f64::from(steps)).0);
            if (0.0..=line).contains(&along) {
                past = past.max(height);
            }
        }
        let (_, d) = bezier(ctrl, t);
        if (d[0] * n[0] + d[1] * n[1]) / d[0].phypot(d[1]) < 1e-6 {
            for i in 1..=steps {
                let s = t + (1.0 - t) * f64::from(i) / f64::from(steps);
                let (along, height) = at(bezier(ctrl, s).0);
                if height > 0.0 || along < 0.0 || along > line {
                    break;
                }
                runs = runs.max(-height);
            }
        }
    }
    Some(SplineCut {
        foot,
        on_spline,
        area: -signed,
        past,
        deepest,
        runs,
        top: g,
        away: n,
    })
}

/// How deep the faces run through the chamfer's line, where it is so: the
/// lens the line cuts from the wall's circle with the foot on the arc,
/// otherwise how far the wall reaches past it or the spline beyond the
/// foot into the region between the feet. A chamfer exists where it is no
/// deeper than [`DEEP`].
fn spline_depth(c: &SplineCut, a: f64, b: f64) -> f64 {
    match c.on_spline {
        None => lens(a, b, true),
        Some(_) => c.past.max(c.runs),
    }
}

/// The angle about C at which the wall's stretch on the arc ends, from E
/// up to the foot: the foot's own on the arc, `phi` where the foot is on
/// the spline.
fn arc_end(phi: f64, c: &SplineCut) -> f64 {
    match c.on_spline {
        None => (c.foot[1] - C[1]).patan2(c.foot[0] - C[0]),
        Some(_) => phi.to_radians(),
    }
}

/// A point inside the region the chamfer changes, at least `margin` from
/// its border (the wall sampled, the line, the top), on the way from the
/// top's foot to the middle of E and the foot on the wall.
fn in_region(phi: f64, ctrl: &[P; 4], c: &SplineCut, margin: f64) -> Option<P> {
    let (start, to) = (at_edge(), arc_end(phi, c));
    let mut border: Vec<P> = (0..=200)
        .map(|i| {
            let angle = start + (to - start) * f64::from(i) / 200.0;
            [C[0] + R * angle.pcos(), C[1] + R * angle.psin()]
        })
        .collect();
    if let Some(t) = c.on_spline {
        border.extend((1..=200).map(|i| bezier(ctrl, t * f64::from(i) / 200.0).0));
    }
    border.push(c.top);
    border.push(E);
    let near = |p: P| {
        border.windows(2).fold(f64::INFINITY, |best, pair| {
            let (u, v) = (pair[0], pair[1]);
            let d = [v[0] - u[0], v[1] - u[1]];
            let l2 = d[0] * d[0] + d[1] * d[1];
            let s = (((p[0] - u[0]) * d[0] + (p[1] - u[1]) * d[1]) / l2).clamp(0.0, 1.0);
            best.min((p[0] - u[0] - s * d[0]).phypot(p[1] - u[1] - s * d[1]))
        })
    };
    let inside = |p: P| {
        let mut crossings = 0;
        for pair in border.windows(2) {
            let (u, v) = (pair[0], pair[1]);
            if (u[1] > p[1]) != (v[1] > p[1])
                && p[0] < u[0] + (p[1] - u[1]) * (v[0] - u[0]) / (v[1] - u[1])
            {
                crossings += 1;
            }
        }
        crossings % 2 == 1
    };
    let middle = [0.5 * (E[0] + c.foot[0]), 0.5 * (E[1] + c.foot[1])];
    (3..=17)
        .map(|i| {
            let s = 0.05 * f64::from(i);
            [
                c.top[0] + s * (middle[0] - c.top[0]),
                c.top[1] + s * (middle[1] - c.top[1]),
            ]
        })
        .find(|p| inside(*p) && near(*p) >= margin)
}

/// The wall's face (the cylinder) of the edge E of `body`, and the edge.
fn wall_of(body: &Body, frame: &Frame, k: f64) -> (EdgeId, FaceId) {
    let edge = edge_near(body, frame.point(20.0 * k, E[0] * k, E[1] * k));
    let wall = faces_of(body, edge)
        .into_iter()
        .find(|f| matches!(body.faces[f.0 as usize].surface, Surface::Cylinder(_)))
        .unwrap();
    (edge, wall)
}

/// The chamfer of the edge E of `body`, `b` along the wall (the first
/// face) and `a` along the top, at scale `k`.
fn wall_chamfer(
    body: &Body,
    frame: &Frame,
    k: f64,
    b: f64,
    a: f64,
) -> Result<craft3d_kernel::chamfer::ChamferResult, KernelError> {
    let (edge, wall) = wall_of(body, frame, k);
    let request = ChamferEdge {
        edge,
        first: wall,
        size: ChamferSize::Distances {
            first: b * k,
            second: a * k,
        },
    };
    chamfer(body, &[request], &tolerance(k))
}

/// Asserts that the chamfer of `body` (the spline boss, or the wedge where
/// `convex`), `b` along the wall and `a` along the top (scale 1), is built
/// and is the cut `c`: valid; the volume of the section with the region
/// added (the boss) or taken (the wedge); a point of the region filled or
/// emptied, a point just inside the arc and one just past the line as
/// they were.
#[allow(clippy::too_many_arguments)]
fn assert_spline_chamfer(
    body: &Body,
    frame: &Frame,
    k: f64,
    (phi, ctrl): (f64, &[P; 4]),
    (b, a): (f64, f64),
    convex: bool,
    c: &SplineCut,
    what: &str,
) {
    let tol = tolerance(k);
    let made = wall_chamfer(body, frame, k, b, a).unwrap_or_else(|e| panic!("{what}: {e}"));
    assert_eq!(check(&made.body, &tol), [], "{what}");
    let section = if convex {
        wedge_section(phi, ctrl) - c.area
    } else {
        spline_boss_section(phi, ctrl) + c.area
    };
    assert_close(mass(&made.body).volume, 40.0 * section * k * k * k, what);
    let margin = 0.02;
    let region = in_region(phi, ctrl, c, margin).unwrap_or_else(|| panic!("{what}: no point"));
    let angle = 0.5 * (at_edge() + arc_end(phi, c));
    let on_arc = [C[0] + R * angle.pcos(), C[1] + R * angle.psin()];
    let inner = [
        on_arc[0] + (C[0] - on_arc[0]) * (margin / R),
        on_arc[1] + (C[1] - on_arc[1]) * (margin / R),
    ];
    let mid = [0.5 * (c.foot[0] + c.top[0]), 0.5 * (c.foot[1] + c.top[1])];
    let beyond = [mid[0] + margin * c.away[0], mid[1] + margin * c.away[1]];
    let place = |b: &Body, p: P| -> Vec<Place> {
        let points: Vec<Vec3> = [5.0, 20.0, 35.0]
            .iter()
            .map(|x| frame.point(x * k, p[0] * k, p[1] * k))
            .collect();
        classify_points(b, &points, &tol).unwrap()
    };
    let (material, air) = (Place::Inside, Place::Outside);
    let checks = if convex {
        [
            ("the region", region, material, air),
            ("just inside the arc", inner, air, air),
            ("just past the line", beyond, material, material),
        ]
    } else {
        [
            ("the region", region, air, material),
            ("just inside the arc", inner, material, material),
            ("just past the line", beyond, air, air),
        ]
    };
    for (name, p, was, now) in checks {
        let before = place(body, p);
        let after = place(&made.body, p);
        assert!(
            before.iter().all(|x| *x == was),
            "{what}: {name} before {before:?}"
        );
        assert!(
            after.iter().all(|x| *x == now),
            "{what}: {name} after {after:?}"
        );
    }
}

/// Chamfers carried onto the spline beyond the arc whose line runs through
/// the arc: built wrong from 0.1.0 until 2026-11-26, the feature ok and
/// the deep check clean (pinned as `KNOWN_WRONG` from 2026-11-14 with what
/// the wrong body added per unit of length, the same on release/0.1 and
/// on 0.2.1: 1.2669932362, -0.1633780466 and -0.1716772343, the last two
/// a chamfer of a concave edge that takes material away). The tangent
/// point (degrees), the spline's bend, the distance along the wall and
/// along the top.
const THROUGH_THE_ARC: [(f64, f64, f64, f64); 3] = [
    (-10.0, 0.0, 5.0, 1.0),
    (-10.0, 0.0, 6.0, 0.5),
    (-10.0, 0.2, 6.0, 0.5),
];

/// The other chamfers of the review that were built so
/// (plan/owed-recheck-2026-11-26, item 4: 14 of the 14 probed).
const THROUGH_TOO: [(f64, f64, f64, f64); 11] = [
    (-10.0, 0.0, 5.5, 1.0),
    (-10.0, 0.0, 5.0, 0.5),
    (-10.0, 0.2, 5.0, 1.0),
    (-10.0, 0.2, 5.5, 1.0),
    (-10.0, 0.2, 5.0, 0.5),
    (-10.0, -0.2, 5.0, 1.0),
    (-10.0, -0.2, 5.5, 1.0),
    (-10.0, -0.2, 5.0, 0.5),
    (-10.0, -0.2, 6.0, 0.5),
    (-15.0, 0.2, 5.0, 0.5),
    (-15.0, 0.2, 6.0, 0.5),
];

/// The chamfer of the spline boss's edge E, `b` along the wall and `a`
/// along the top, whose line runs through the arc: refused as too large
/// for the wall; every size from the largest said up to the one asked
/// (both distances scaled together, as the search scales them) too large
/// by the section, so the words are true; a hundredth under it built and
/// the section; and the point of the boss just inside the arc where it
/// reaches past the line at the size asked kept by it.
fn assert_refused_through(frame: &Frame, k: f64, case: (f64, f64, f64, f64)) {
    let (phi, bend, _, _) = case;
    let (body, ctrl) = spline_boss(frame, k, phi, bend, &tolerance(k));
    assert_refused_through_on(&body, &ctrl, frame, k, case);
}

/// [`assert_refused_through`] on `body`, the spline boss or the same boss
/// with its spline face drawn otherwise, `ctrl` the spline's points; the
/// largest size said.
fn assert_refused_through_on(
    body: &Body,
    ctrl: &[P; 4],
    frame: &Frame,
    k: f64,
    (phi, bend, b, a): (f64, f64, f64, f64),
) -> f64 {
    let what = format!("{phi}° bend {bend}, {b} and {a} at {k}");
    let tol = tolerance(k);
    let ctrl = *ctrl;
    let v0 = 40.0 * spline_boss_section(phi, &ctrl) * k * k * k;
    assert_close(mass(body).volume, v0, "the spline boss");
    let c = spline_cut(phi, &ctrl, b, a).unwrap();
    assert!(c.on_spline.is_some() && c.past > 1e-3, "{what}: {}", c.past);
    let (_, wall) = wall_of(body, frame, k);
    let error = wall_chamfer(body, frame, k, b, a).unwrap_err();
    let KernelError::ChamferTooLarge {
        face,
        distance,
        largest,
        ..
    } = error
    else {
        panic!("{what}: {error}");
    };
    assert_eq!(face, wall, "{what}");
    assert_close(distance, b * k, "the distance said");
    let said = largest;
    let s = largest / (b * k);
    assert!(s > 0.0 && s < 1.0, "{what}: {largest}");
    for i in 1..=8 {
        let t = s + (1.0 - s) * f64::from(i) / 8.0;
        let at = spline_cut(phi, &ctrl, t * b, t * a).unwrap();
        assert!(
            spline_depth(&at, t * a, t * b) > DEEP,
            "{what}: {} along the wall fits by the section",
            t * b
        );
    }
    let s = 0.99 * s;
    let fits = spline_cut(phi, &ctrl, s * b, s * a).unwrap();
    assert!(spline_depth(&fits, s * a, s * b) <= DEEP, "{what}: {s}");
    assert_spline_chamfer(
        body,
        frame,
        k,
        (phi, &ctrl),
        (s * b, s * a),
        false,
        &fits,
        &what,
    );
    let made = wall_chamfer(body, frame, k, s * b, s * a).unwrap();
    let inward = [C[0] - c.deepest[0], C[1] - c.deepest[1]];
    let reach = inward[0].phypot(inward[1]);
    let q = [
        c.deepest[0] + inward[0] / reach * 0.5 * c.past,
        c.deepest[1] + inward[1] / reach * 0.5 * c.past,
    ];
    let points: Vec<Vec3> = [5.0, 20.0, 35.0]
        .iter()
        .map(|x| frame.point(x * k, q[0] * k, q[1] * k))
        .collect();
    for (name, solid) in [("before", body), ("after", &made.body)] {
        let places = classify_points(solid, &points, &tol).unwrap();
        assert!(
            places.iter().all(|p| *p == Place::Inside),
            "{what}: {name} {places:?}"
        );
    }
    said
}

#[test]
fn chamfers_carried_onto_a_spline_beyond_the_arc_are_refused_where_their_line_cuts_the_arc() {
    // The spline's trace across the edge is its profile, a cubic: the cut
    // line carried onto it is held as onto the tangent plane, the foot the
    // one point of it at the straight distance, the arc and the spline up
    // to the foot held against the line by their exact traces (until
    // 2026-11-26 nothing held it: `carried` stood down for a face beyond
    // that was not a plane or a cylinder along the edge). At the four
    // scales in three frames, and the rest of the review's at scale 1 in
    // two.
    for k in [1e-3, 1.0, 1e3, 1e6] {
        for frame in frames(k) {
            for case in THROUGH_THE_ARC {
                assert_refused_through(&frame, k, case);
            }
        }
    }
    for frame in [Frame::WORLD, frames(1.0)[2]] {
        for case in THROUGH_TOO {
            assert_refused_through(&frame, 1.0, case);
        }
    }
}

#[test]
fn chamfers_carried_onto_a_spline_beyond_the_arc_are_built_where_their_line_is_clear() {
    // A sweep for refusals of right chamfers and chamfers built wrong, by
    // the section: the tangent point at -15° and -10°, the spline straight
    // or bent 0.3 either way, 5 to 8 along the wall (the foot on the
    // spline) and 0.5 to 3 along the top, on the boss (E concave: the
    // chamfer adds the region) and on the wedge (E convex: it takes it).
    // Refused where the wall reaches past the line between the feet, or
    // the spline beyond the foot into the region, by more than the
    // tolerance, and then as decided (too large, or through a face), never
    // as not held; every other one built and the section, a point of its
    // region filled or emptied and the points beside it as they were.
    // Depths within a factor of two of the tolerance and feet within a
    // hundredth of the spline's parameter of its start or within its last
    // twentieth are left out (none here, 2026-11-26).
    let (mut built, mut refused) = (0, 0);
    let tol = tolerance(1.0);
    for frame in [Frame::WORLD, frames(1.0)[2]] {
        for phi in [-15.0, -10.0] {
            for bend in [0.0, 0.3, -0.3] {
                let (boss, ctrl) = spline_boss(&frame, 1.0, phi, bend, &tol);
                let wedge = spline_wedge(&frame, 1.0, &ctrl, &tol);
                assert_close(
                    mass(&boss).volume,
                    40.0 * spline_boss_section(phi, &ctrl),
                    "the boss",
                );
                assert_close(
                    mass(&wedge).volume,
                    40.0 * wedge_section(phi, &ctrl),
                    "the wedge",
                );
                for b in [5.0, 6.5, 8.0] {
                    for a in [0.5, 1.0, 2.0, 3.0] {
                        let Some(c) = spline_cut(phi, &ctrl, b, a) else {
                            continue;
                        };
                        let Some(t) = c.on_spline else {
                            continue;
                        };
                        let deep = spline_depth(&c, a, b);
                        let near_an_end = t <= 0.01 || t >= 0.95;
                        if near_an_end || (deep > 0.5 * DEEP && deep < 2.0 * DEEP) {
                            continue;
                        }
                        for (body, convex) in [(&boss, false), (&wedge, true)] {
                            let what = format!("{phi}° bend {bend}, {b} and {a}, convex {convex}");
                            if deep > DEEP {
                                let error = match wall_chamfer(body, &frame, 1.0, b, a) {
                                    Ok(_) => {
                                        panic!("{what}: built, the wall {deep} through its line")
                                    }
                                    Err(error) => format!("{error}"),
                                };
                                assert!(!error.contains("not worked out"), "{what}: {error}");
                                refused += 1;
                            } else {
                                assert_spline_chamfer(
                                    body,
                                    &frame,
                                    1.0,
                                    (phi, &ctrl),
                                    (b, a),
                                    convex,
                                    &c,
                                    &what,
                                );
                                built += 1;
                            }
                        }
                    }
                }
            }
        }
    }
    println!("{built} built, {refused} refused");
    assert!(
        built > 100 && refused > 60,
        "{built} built, {refused} refused"
    );
    // At the four scales in three frames: two built and one refused, on
    // both bodies.
    let (phi, bend) = (-10.0, 0.3);
    let ctrl = spline_control(phi, bend);
    for k in [1e-3, 1.0, 1e3, 1e6] {
        let tol = tolerance(k);
        for frame in frames(k) {
            let (boss, _) = spline_boss(&frame, k, phi, bend, &tol);
            let wedge = spline_wedge(&frame, k, &ctrl, &tol);
            for (body, convex) in [(&boss, false), (&wedge, true)] {
                for (b, a) in [(5.0, 2.0), (6.0, 3.0)] {
                    let c = spline_cut(phi, &ctrl, b, a).unwrap();
                    assert!(c.on_spline.is_some() && spline_depth(&c, a, b) <= 0.5 * DEEP);
                    let what = format!("{b} and {a} at {k}, convex {convex}");
                    assert_spline_chamfer(body, &frame, k, (phi, &ctrl), (b, a), convex, &c, &what);
                }
                let c = spline_cut(phi, &ctrl, 6.0, 0.5).unwrap();
                assert!(spline_depth(&c, 0.5, 6.0) > 1e-3);
                // Too large, or through a face where the search for what
                // fits does not show a size.
                let error = wall_chamfer(body, &frame, k, 6.0, 0.5).unwrap_err();
                let decided = match &error {
                    KernelError::ChamferTooLarge { .. } => true,
                    KernelError::Chamfer { reason, .. } => reason.contains("pass through a face"),
                    _ => false,
                };
                assert!(decided, "6 and 0.5 at {k}, convex {convex}: {error}");
            }
        }
    }
}

/// The spline boss with its spline face bulged between its ends: the same
/// edges, its surface of degree two along the edge, the middle row's third
/// point moved `bulge` (scale 1) to the left of the spline, so that its
/// section across the edge changes along it (tangent to the arc's face
/// still, along their edge). The body and that face.
fn bulged_boss(frame: &Frame, k: f64, phi: f64, bulge: f64, tol: &Tolerance) -> (Body, FaceId) {
    let (mut body, _) = spline_boss(frame, k, phi, 0.0, tol);
    let index = body
        .faces
        .iter()
        .position(|f| matches!(f.surface, Surface::Nurbs(_)))
        .unwrap();
    let Surface::Nurbs(spline) = &body.faces[index].surface else {
        panic!("not a spline");
    };
    let ((du, dv), (nu, nv)) = (spline.degrees(), spline.counts());
    assert_eq!((dv, nv), (1, 2));
    let (_, dir) = tangent_point(phi);
    let left = frame.y() * (-dir[1]) + frame.z() * dir[0];
    let mut control = Vec::new();
    for (i, row) in spline.control_points().chunks(nv).enumerate() {
        let (p, q) = (row[0], row[1]);
        let lift = if i == 2 {
            left * (bulge * k)
        } else {
            Vec3::ZERO
        };
        control.extend([p, (p + q) * 0.5 + lift, q]);
    }
    let surface = craft3d_geom::NurbsSurface::new(
        du,
        2,
        spline.knots_u().to_vec(),
        vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        nu,
        3,
        control,
        vec![1.0; nu * 3],
    )
    .unwrap();
    body.faces[index].surface = Surface::Nurbs(surface);
    assert_eq!(check(&body, tol), [], "the bulged boss");
    (body, FaceId(index as u32))
}

#[test]
fn a_chamfer_carried_onto_a_spline_whose_section_changes_along_the_edge_is_not_built() {
    // The face beyond is not carried into itself along the edge: its trace
    // in each plane across the edge is another curve, and nothing here
    // holds the chamfer's line against it. Until 2026-11-26 it was left to
    // the construction, which does not hold it either (built, unchecked);
    // now not built, the face beyond named and the words saying why. A
    // chamfer whose cut line stays on the arc is built as beside the
    // extruded spline: the section's region added. Its net: a column whose
    // middle point lies off the line of its first and last
    // (`rolling::extrusion` holds every column to one line along one
    // vector; the other two ways a net is no extrusion are below).
    for k in [1e-3, 1.0, 1e3, 1e6] {
        let tol = tolerance(k);
        for frame in frames(k) {
            let (body, bulged) = bulged_boss(&frame, k, -10.0, 0.3, &tol);
            let what = format!("at {k}");
            for (b, a) in [(5.0, 2.0), (6.0, 0.5)] {
                let error = wall_chamfer(&body, &frame, k, b, a).unwrap_err();
                let KernelError::Chamfer { face, reason, .. } = &error else {
                    panic!("{what}: {error}");
                };
                assert_eq!(*face, Some(bulged), "{what}: {error}");
                assert!(reason.contains("not worked out"), "{what}: {reason}");
            }
            let made =
                wall_chamfer(&body, &frame, k, 4.0, 2.0).unwrap_or_else(|e| panic!("{what}: {e}"));
            assert_eq!(check(&made.body, &tol), [], "{what}");
            let added = mass(&made.body).volume - mass(&body).volume;
            assert_close(
                added,
                40.0 * section_area(2.0, 4.0, true) * k * k * k,
                &what,
            );
        }
    }
}

/// How the spline boss's spline face is drawn over again with three rows
/// along the edge, the middle one halfway between the first and the last
/// (the same surface, the review's family C: plan/chamfer-spline-beyond/
/// review): of degree two, or of degree one with a knot in the middle.
#[derive(Clone, Copy, Debug)]
enum Rows {
    Quadratic,
    Knot,
}

/// What is changed at the third column's middle control point (of four;
/// the first two, which give the face's tangent plane along the arc, are
/// left as they are), so that the net is not in the form read: its weight
/// times a factor (the weights not in product form: the section changes
/// along the edge), or the point moved along its column's line to another
/// part of the way (the columns' parameters not the same: the same
/// extrusion, not read as one).
#[derive(Clone, Copy, Debug)]
enum Change {
    None,
    Weight(f64),
    Along(f64),
}

/// The spline boss of `phi` and `bend` with its spline face drawn with
/// three rows (`rows`) and `change` made, valid: the body, that face and
/// the spline's points.
fn rowed_boss(
    frame: &Frame,
    k: f64,
    (phi, bend): (f64, f64),
    rows: Rows,
    change: Change,
    tol: &Tolerance,
) -> (Body, FaceId, [P; 4]) {
    let (body, ctrl) = spline_boss(frame, k, phi, bend, tol);
    let (body, face) = with_three_rows(body, rows, change, tol);
    (body, face, ctrl)
}

/// `body` with its one spline face (an extruded sketch's wall, two rows of
/// degree one along the edge) drawn with three rows (`rows`) and `change`
/// made, valid: the body and that face.
fn with_three_rows(mut body: Body, rows: Rows, change: Change, tol: &Tolerance) -> (Body, FaceId) {
    let index = body
        .faces
        .iter()
        .position(|f| matches!(f.surface, Surface::Nurbs(_)))
        .unwrap();
    let Surface::Nurbs(spline) = &body.faces[index].surface else {
        panic!("not a spline");
    };
    let ((du, dv), (nu, nv)) = (spline.degrees(), spline.counts());
    assert_eq!((dv, nv), (1, 2));
    let mut control = Vec::new();
    let mut weights = Vec::new();
    let pairs = spline.control_points().chunks(nv);
    for (i, (row, w)) in pairs.zip(spline.weights().chunks(nv)).enumerate() {
        let (p, q) = (row[0], row[1]);
        let (middle, factor) = match change {
            Change::Along(part) if i == 2 => (p + (q - p) * part, 1.0),
            Change::Weight(factor) if i == 2 => ((p + q) * 0.5, factor),
            _ => ((p + q) * 0.5, 1.0),
        };
        control.extend([p, middle, q]);
        weights.extend([w[0], w[0] * factor, w[1]]);
    }
    let (degree, knots) = match rows {
        Rows::Quadratic => (2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0]),
        Rows::Knot => (1, vec![0.0, 0.0, 0.5, 1.0, 1.0]),
    };
    let surface = craft3d_geom::NurbsSurface::new(
        du,
        degree,
        spline.knots_u().to_vec(),
        knots,
        nu,
        3,
        control,
        weights,
    )
    .unwrap();
    body.faces[index].surface = Surface::Nurbs(surface);
    assert_eq!(check(&body, tol), [], "the body with three rows");
    (body, FaceId(index as u32))
}

/// The review's family C (plan/chamfer-spline-beyond/review/README.md):
/// the boss at −10° bent 0.3 chamfered `b` along the wall and `a` along
/// the top, and its volume per k³ by the review's oracle (`oracle.py`,
/// independent of the kernel: the section after the chamfer by Green's
/// theorem round it, the spline in the power basis and the arcs in closed
/// form, exact; the foot on the spline by its one sign change; times the
/// length 40). The first three are carried onto the spline, the last
/// stays on the arc.
const ROWED: [(f64, f64, f64); 4] = [
    (5.0, 2.0, 27_568.646_167_564_17),
    (6.0, 3.0, 27_696.445_308_187_45),
    (8.0, 3.0, 27_765.230_055_621_523),
    (4.0, 2.0, 27_549.025_440_279_43),
];

/// How near the review's oracle, relatively, a chamfer of the boss is
/// built: the review found every right chamfer of the boss with two rows
/// within 4.5e-15 of it at every scale and frame, and its probe found
/// these with three rows within 1.1e-15 at 1 and 1e6 (2026-11-29, Check
/// 46266678886): to fourteen digits.
const ORACLE: f64 = 1e-14;

#[test]
fn chamfers_carried_onto_a_spline_extruded_with_three_rows_are_held_as_with_two() {
    // The same extruded face drawn with three rows along the edge, of
    // degree two or of degree one with an inner knot: an extrusion by its
    // definition (every column of its net on one line along one vector,
    // at the same parameters, its weights in product form), so its trace
    // across the edge is its profile carried there, as with two rows.
    // Until 2026-11-29 only two rows of degree one were read so, and these
    // chamfers, built right by 0.3.0, were refused as not held (the
    // review's 18 of 18). Built, the review's oracle to `ORACLE` and the
    // section by this file's own to 1e-9, a point of the region filled and
    // the points beside it as they were; 6 along the wall and 0.5 along
    // the top, whose line runs through the arc, refused as too large for
    // the wall as with two rows (`assert_refused_through_on`), the size
    // said the two rows' to 1e-9. At the four scales in three frames.
    let (phi, bend) = (-10.0, 0.3);
    let mut worst = 0.0_f64;
    for k in [1e-3, 1.0, 1e3, 1e6] {
        let tol = tolerance(k);
        for frame in frames(k) {
            let (two, ctrl) = spline_boss(&frame, k, phi, bend, &tol);
            let largest = assert_refused_through_on(&two, &ctrl, &frame, k, (phi, bend, 6.0, 0.5));
            for rows in [Rows::Quadratic, Rows::Knot] {
                let (body, _, ctrl) = rowed_boss(&frame, k, (phi, bend), rows, Change::None, &tol);
                for (b, a, oracle) in ROWED {
                    let what = format!("{rows:?}, {b} and {a} at {k}");
                    let made = wall_chamfer(&body, &frame, k, b, a)
                        .unwrap_or_else(|e| panic!("{what}: {e}"));
                    assert_eq!(check(&made.body, &tol), [], "{what}");
                    let volume = mass(&made.body).volume / (k * k * k);
                    let off = (volume - oracle).abs() / oracle;
                    worst = worst.max(off);
                    assert!(off <= ORACLE, "{what}: {volume} against {oracle}");
                    let c = spline_cut(phi, &ctrl, b, a).unwrap();
                    if c.on_spline.is_some() {
                        let carried = (phi, &ctrl);
                        assert_spline_chamfer(&body, &frame, k, carried, (b, a), false, &c, &what);
                    }
                }
                let case = (phi, bend, 6.0, 0.5);
                let said = assert_refused_through_on(&body, &ctrl, &frame, k, case);
                assert_close(said, largest, "the size said");
            }
        }
    }
    println!("three rows: within {worst:e} of the review's oracle");
}

/// Asserts that the chamfers of `body` (the spline boss whose spline face,
/// `face`, is drawn with three rows as no extrusion) carried onto that
/// face are not built, the face named and the words saying why, and that
/// one whose cut line stays on the arc is built, the section's region
/// added.
fn assert_not_held(body: &Body, face: FaceId, frame: &Frame, k: f64, what: &str) {
    let tol = tolerance(k);
    for (b, a) in [(5.0, 2.0), (6.0, 0.5)] {
        let error = wall_chamfer(body, frame, k, b, a).unwrap_err();
        let KernelError::Chamfer {
            face: named,
            reason,
            ..
        } = &error
        else {
            panic!("{what}: {error}");
        };
        assert_eq!(*named, Some(face), "{what}: {error}");
        assert!(reason.contains("not worked out"), "{what}: {reason}");
    }
    let made = wall_chamfer(body, frame, k, 4.0, 2.0).unwrap_or_else(|e| panic!("{what}: {e}"));
    assert_eq!(check(&made.body, &tol), [], "{what}");
    let added = mass(&made.body).volume - mass(body).volume;
    assert_close(added, 40.0 * section_area(2.0, 4.0, true) * k * k * k, what);
}

#[test]
fn a_chamfer_carried_onto_three_rows_whose_weights_do_not_factor_is_not_built() {
    // The third column's middle weight half as much again: every column
    // still on its line at the same parameters, but the weights are not
    // the profile's times the row's, so from row to row the profile's
    // points are weighted otherwise and the section changes along the
    // edge. Not held, as a face whose section changes along the edge is.
    for k in [1e-3, 1.0, 1e3, 1e6] {
        let tol = tolerance(k);
        for frame in frames(k) {
            for rows in [Rows::Quadratic, Rows::Knot] {
                let change = Change::Weight(1.5);
                let (body, face, _) = rowed_boss(&frame, k, (-10.0, 0.3), rows, change, &tol);
                assert_not_held(&body, face, &frame, k, &format!("{rows:?} at {k}"));
            }
        }
    }
}

#[test]
fn a_chamfer_carried_onto_three_rows_whose_columns_lie_at_other_parameters_is_not_built() {
    // The third column's middle point moved along its line to 0.6 of the
    // way, the others' at a half: every column still on a line along one
    // vector, the weights in product form, at other parameters. The face
    // is still the extrusion (each column runs from the first row to the
    // last without turning back, `1.2 v - 0.2 v²` for the quadratic and
    // piecewise linear for the knot, so its points are the two-row boss's
    // and its trace in every plane across the edge the same profile), and
    // the chamfer refused here is a right one: refused because the reader
    // asks one parameter per row of every column (enough for the form, and
    // what lets `carried` hold the foot's place on the face for the whole
    // trace), not because the section changes. A limitation, pinned as it
    // is (docs/design/blends.md › *A spline extrusion told by its
    // definition*, Open).
    for k in [1e-3, 1.0, 1e3, 1e6] {
        let tol = tolerance(k);
        for frame in frames(k) {
            for rows in [Rows::Quadratic, Rows::Knot] {
                let change = Change::Along(0.6);
                let (body, face, _) = rowed_boss(&frame, k, (-10.0, 0.3), rows, change, &tol);
                assert_not_held(&body, face, &frame, k, &format!("{rows:?} at {k}"));
            }
        }
    }
}

/// A boss whose wall leaves the top at E as a plane 1 high and goes on,
/// tangentially, as a cubic spline that curls over and comes down as a lip
/// to `LIP[3]`, 0.4 above the top; from there a plane up to [`LIP_RISE`],
/// up to 16 and back (the section (y, z) at scale 1, counter-clockwise).
const LIP: [P; 4] = [[28.0, 11.0], [28.0, 14.0], [30.0, 13.5], [33.0, 10.4]];

/// Where the plane up from the lip's end goes to.
const LIP_RISE: P = [35.0, 12.0];

/// The lip's outline but for the spline, as segments.
fn lip_lines() -> [(P, P); 8] {
    let (q, r) = (LIP[3], LIP_RISE);
    [
        ([0.0, 0.0], [40.0, 0.0]),
        ([40.0, 0.0], [40.0, 10.0]),
        ([40.0, 10.0], E),
        (E, LIP[0]),
        (q, r),
        (r, [r[0], 16.0]),
        ([r[0], 16.0], [0.0, 16.0]),
        ([0.0, 16.0], [0.0, 0.0]),
    ]
}

/// The lip boss, 40 long along x of `frame`, at scale `k`.
fn lip_boss(frame: &Frame, k: f64, tol: &Tolerance) -> Body {
    let s = |p: P| [p[0] * k, p[1] * k];
    let mut curves: Vec<SketchCurve> = lip_lines()
        .iter()
        .enumerate()
        .map(|(i, (a, b))| SketchCurve {
            id: i as u64 + 1,
            curve: Curve2::Line {
                start: s(*a),
                end: s(*b),
            },
        })
        .collect();
    curves.push(SketchCurve {
        id: 9,
        curve: Curve2::Spline(Spline2 {
            degree: 3,
            knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            control: LIP.iter().map(|p| s(*p)).collect(),
        }),
    });
    let profiles = detect_profiles(&curves, tol).unwrap();
    let along = Frame::new(frame.origin(), frame.x(), frame.y()).unwrap();
    extrude(&profiles, &along, 0.0, 40.0 * k, tol).unwrap().body
}

/// The lip boss's section (scale 1) by Green's theorem.
fn lip_section() -> f64 {
    lip_lines()
        .iter()
        .map(|(p, q)| segment_green(*p, *q))
        .sum::<f64>()
        + spline_green(&LIP, 1.0)
}

/// The chamfer of the lip boss's edge E, `b` along the wall (a plane, so
/// the straight distance) and `a` along the top, carried onto the lip, as
/// the construction in place measures it, worked out in the section: the
/// foot (the one point of the lip at the distance `b` from E: the
/// distance grows along it, checked at 4096 points), the region's area
/// (Green's theorem: the wall, the lip by Gauss–Legendre, exact for its
/// degree, and the line to the top's foot); how far the wall and the lip
/// up to the foot reach past the line between the feet and how deep the
/// lip beyond the foot reaches into the region between them (between the
/// lines square to it through the feet), among 40001 points each; and how
/// the lip arrives at the foot, against the line's normal away from E
/// (negative: from past the line).
struct LipCut {
    area: f64,
    past: f64,
    depth: f64,
    arrives: f64,
}

fn lip_cut(b: f64, a: f64) -> LipCut {
    let distance = |t: f64| {
        let (p, _) = bezier(&LIP, t);
        (p[0] - E[0]).phypot(p[1] - E[1])
    };
    let steps = 4096;
    for i in 0..steps {
        let (t0, t1) = (f64::from(i) / 4096.0, f64::from(i + 1) / 4096.0);
        assert!(distance(t1) > distance(t0), "the distance turns at {t0}");
    }
    assert!(distance(0.0) < b && distance(1.0) > b, "{b}");
    let (mut lo, mut hi) = (0.0, 1.0);
    for _ in 0..200 {
        let middle = 0.5 * (lo + hi);
        if distance(middle) < b {
            lo = middle;
        } else {
            hi = middle;
        }
    }
    let t = 0.5 * (lo + hi);
    let (foot, d) = bezier(&LIP, t);
    let g = [E[0] + a, E[1]];
    let signed = segment_green(E, LIP[0])
        + spline_green(&LIP, t)
        + segment_green(foot, g)
        + segment_green(g, E);
    let line = (g[0] - foot[0]).phypot(g[1] - foot[1]);
    let w = [(g[0] - foot[0]) / line, (g[1] - foot[1]) / line];
    let mut n = [-w[1], w[0]];
    if (E[0] - foot[0]) * n[0] + (E[1] - foot[1]) * n[1] > 0.0 {
        n = [w[1], -w[0]];
    }
    let at = |p: P| {
        let o = [p[0] - foot[0], p[1] - foot[1]];
        (o[0] * w[0] + o[1] * w[1], o[0] * n[0] + o[1] * n[1])
    };
    let (mut past, mut depth) = (f64::NEG_INFINITY, 0.0_f64);
    let samples = 40_000;
    for i in 0..=samples {
        let u = f64::from(i) / f64::from(samples);
        let on_wall = [E[0] + (LIP[0][0] - E[0]) * u, E[1] + (LIP[0][1] - E[1]) * u];
        for (p, before) in [(on_wall, true), (bezier(&LIP, t * u).0, true)]
            .into_iter()
            .chain([(bezier(&LIP, t + (1.0 - t) * u).0, false)])
        {
            let (along, height) = at(p);
            if (0.0..=line).contains(&along) {
                if before {
                    past = past.max(height);
                } else {
                    depth = depth.max(-height);
                }
            }
        }
    }
    LipCut {
        area: -signed,
        past,
        depth,
        arrives: (d[0] * n[0] + d[1] * n[1]) / d[0].phypot(d[1]),
    }
}

/// `body` (the lip boss) with the lip face's far edge, along x at the lip's
/// end, drawn as a cubic spline on four points of its line, as a fitted or
/// an imported face's edge may be: the same edge, valid.
fn with_spline_far_edge(mut body: Body, frame: &Frame, k: f64, tol: &Tolerance) -> Body {
    let q = LIP[3];
    let edge = edge_near(&body, frame.point(20.0 * k, q[0] * k, q[1] * k));
    let data = &body.edges[edge.0 as usize];
    assert!(matches!(data.curve, craft3d_geom::Curve3::Line(_)));
    let a = body.vertices[data.start.0 as usize].point;
    let b = body.vertices[data.end.0 as usize].point;
    let points = vec![a, a + (b - a) * (1.0 / 3.0), a + (b - a) * (2.0 / 3.0), b];
    let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
    let spline = craft3d_geom::NurbsCurve::new(3, knots, points, vec![1.0; 4]).unwrap();
    let data = &mut body.edges[edge.0 as usize];
    data.curve = craft3d_geom::Curve3::Nurbs(spline);
    data.range = (0.0, 1.0);
    assert_eq!(check(&body, tol), [], "the lip with a spline far edge");
    body
}

#[test]
fn a_chamfer_carried_onto_a_lip_that_runs_into_its_region_is_refused_whatever_its_far_edge() {
    // The lip boss chamfered 4 along the wall and 8 along the top: the cut
    // line carried onto the lip, which comes to its foot from past the
    // line between the feet and goes on into the region between them, 0.71
    // deep by the section (the wall and the lip up to the foot keep clear):
    // no chamfer of that size exists, and the face beyond is followed from
    // the foot to where it ends, its far edge along the edge. With that
    // edge a line (as extruded) the rule holds it, with two rows and (since
    // 2026-11-29) with three; with that edge a spline on its line (a fitted
    // or an imported face's), the edge was not found until 2026-11-29 (a
    // line alone was taken: `carried::along_edges`), the face beyond not
    // followed and the chamfer built through the lip. Refused now, every
    // way, as through a face or too large; 4 and 4, which keeps clear, is
    // built every way and is the section. At three scales in three frames.
    let wrong = lip_cut(4.0, 8.0);
    assert!(
        wrong.past <= 1e-9 && wrong.arrives < -0.2 && wrong.depth > 0.5,
        "{} {} {}",
        wrong.past,
        wrong.arrives,
        wrong.depth
    );
    let right = lip_cut(4.0, 4.0);
    assert!(
        right.past <= 1e-9 && right.arrives > 0.5 && right.depth <= 0.0,
        "{} {} {}",
        right.past,
        right.arrives,
        right.depth
    );
    for k in [1e-3, 1.0, 1e6] {
        let tol = tolerance(k);
        for frame in frames(k) {
            let two = lip_boss(&frame, k, &tol);
            assert_close(
                mass(&two).volume,
                40.0 * lip_section() * k * k * k,
                "the lip",
            );
            let wall = faces_of(
                &two,
                edge_near(&two, frame.point(20.0 * k, E[0] * k, E[1] * k)),
            )
            .into_iter()
            .find(|f| match &two.faces[f.0 as usize].surface {
                Surface::Plane(p) => p.frame().z().cross(frame.z()).length() > 1e-9,
                _ => false,
            })
            .unwrap();
            let three = with_three_rows(two.clone(), Rows::Quadratic, Change::None, &tol).0;
            let ways = [
                ("two rows, a line", two.clone()),
                ("three rows, a line", three.clone()),
                (
                    "two rows, a spline",
                    with_spline_far_edge(two, &frame, k, &tol),
                ),
                (
                    "three rows, a spline",
                    with_spline_far_edge(three, &frame, k, &tol),
                ),
            ];
            for (way, body) in &ways {
                let what = format!("{way} at {k}");
                let edge = edge_near(body, frame.point(20.0 * k, E[0] * k, E[1] * k));
                let request = |b: f64, a: f64| ChamferEdge {
                    edge,
                    first: wall,
                    size: ChamferSize::Distances {
                        first: b * k,
                        second: a * k,
                    },
                };
                let error = chamfer(body, &[request(4.0, 8.0)], &tol).unwrap_err();
                let decided = match &error {
                    KernelError::ChamferTooLarge { .. } => true,
                    KernelError::Chamfer { reason, .. } => reason.contains("pass through a face"),
                    _ => false,
                };
                assert!(decided, "{what}: {error}");
                let made = chamfer(body, &[request(4.0, 4.0)], &tol)
                    .unwrap_or_else(|e| panic!("{what}: {e}"));
                assert_eq!(check(&made.body, &tol), [], "{what}");
                let section = lip_section() + right.area;
                assert_close(mass(&made.body).volume, 40.0 * section * k * k * k, &what);
            }
        }
    }
}

// A face beyond with no straight far edge along the edge (2026-12-01): the
// rule of a face beyond the foot that runs into the region between the feet,
// held from the face's own boundary.

/// A piece of a lip's wall in the section (y, z), from its start to its
/// end.
#[derive(Clone, Copy, Debug)]
enum Run {
    Line(P, P),
    /// About `c` with the radius `r`, from the angle `from` to `to`
    /// (clockwise: `to` the smaller).
    Arc {
        c: P,
        r: f64,
        from: f64,
        to: f64,
    },
    Cubic([P; 4]),
}

impl Run {
    /// The point at `t` (0 at its start, 1 at its end) and the way it runs
    /// on there.
    fn at(&self, t: f64) -> (P, P) {
        match *self {
            Run::Line(p, q) => (
                [p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])],
                [q[0] - p[0], q[1] - p[1]],
            ),
            Run::Arc { c, r, from, to } => {
                let a = from + t * (to - from);
                let turn = (to - from).signum();
                (
                    [c[0] + r * a.pcos(), c[1] + r * a.psin()],
                    [-turn * a.psin(), turn * a.pcos()],
                )
            }
            Run::Cubic(ctrl) => bezier(&ctrl, t),
        }
    }

    /// `½ ∮ (x dy - y dx)` along it from its start to `t`: a segment's and
    /// an arc's in closed form, a cubic's by Gauss–Legendre, exact for its
    /// degree.
    fn green(&self, t: f64) -> f64 {
        match *self {
            Run::Line(p, _) => segment_green(p, self.at(t).0),
            Run::Arc { c, r, from, to } => {
                let a = from + t * (to - from);
                0.5 * (r * r * (a - from)
                    + r * (c[0] * (a.psin() - from.psin()) - c[1] * (a.pcos() - from.pcos())))
            }
            Run::Cubic(ctrl) => spline_green(&ctrl, t),
        }
    }
}

/// A boss whose wall leaves the top at E, curls over and comes down as a
/// lip to 0.4 or so above the top (the section (y, z) at scale 1): the
/// face beside the edge, and the face beyond it that the wall goes on as,
/// tangentially. `Spline`: the lip of [`LIP`], a plane 1 high and a cubic.
/// `Plane`: the arc of radius 2.5 about (30.5, 10) from E over to 45°, and
/// its tangent plane down to z = 10.4. `Round`: a plane 1 high and the arc
/// of radius 2.5 about (30.5, 11) over and down to −10°. From the lip's
/// end a plane goes up and out, then up to the block's top and back.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Lip {
    Spline,
    Plane,
    Round,
}

impl Lip {
    /// The wall from E: the face beside the edge and the face beyond it.
    fn wall(self) -> [Run; 2] {
        match self {
            Lip::Spline => [Run::Line(E, LIP[0]), Run::Cubic(LIP)],
            Lip::Plane => {
                let before = Run::Arc {
                    c: [30.5, 10.0],
                    r: 2.5,
                    from: PI,
                    to: 0.25 * PI,
                };
                let (t, d) = before.at(1.0);
                let run = (t[1] - 10.4) / -d[1];
                [before, Run::Line(t, [t[0] + run * d[0], t[1] + run * d[1]])]
            }
            Lip::Round => [
                Run::Line(E, [28.0, 11.0]),
                Run::Arc {
                    c: [30.5, 11.0],
                    r: 2.5,
                    from: PI,
                    to: -PI / 18.0,
                },
            ],
        }
    }

    /// Where the lip ends, where the plane up from there goes to, and the
    /// block's top.
    fn tip(self) -> P {
        let [_, beyond] = self.wall();
        beyond.at(1.0).0
    }

    fn rise(self) -> P {
        let q = self.tip();
        [q[0] + 2.0, q[1] + 1.6]
    }

    fn height(self) -> f64 {
        match self {
            Lip::Spline => 16.0,
            Lip::Plane | Lip::Round => 18.0,
        }
    }

    /// The outline but for the wall, as segments, counter-clockwise.
    fn lines(self) -> [(P, P); 7] {
        let (q, r, h) = (self.tip(), self.rise(), self.height());
        [
            ([0.0, 0.0], [40.0, 0.0]),
            ([40.0, 0.0], [40.0, 10.0]),
            ([40.0, 10.0], E),
            (q, r),
            (r, [r[0], h]),
            ([r[0], h], [0.0, h]),
            ([0.0, h], [0.0, 0.0]),
        ]
    }

    /// The section's area, by Green's theorem.
    fn section(self) -> f64 {
        let [before, beyond] = self.wall();
        self.lines()
            .iter()
            .map(|(p, q)| segment_green(*p, *q))
            .sum::<f64>()
            + before.green(1.0)
            + beyond.green(1.0)
    }

    /// The boss, 40 long along x of `frame`, at scale `k`.
    fn body(self, frame: &Frame, k: f64, tol: &Tolerance) -> Body {
        let s = |p: P| [p[0] * k, p[1] * k];
        let mut curves: Vec<Curve2> = self
            .lines()
            .iter()
            .map(|(a, b)| Curve2::Line {
                start: s(*a),
                end: s(*b),
            })
            .collect();
        for run in self.wall() {
            curves.push(match run {
                Run::Line(a, b) => Curve2::Line {
                    start: s(a),
                    end: s(b),
                },
                // Counter-clockwise, so from its end to its start.
                Run::Arc { c, .. } => Curve2::Arc {
                    center: s(c),
                    start: s(run.at(1.0).0),
                    end: s(run.at(0.0).0),
                },
                Run::Cubic(ctrl) => Curve2::Spline(Spline2 {
                    degree: 3,
                    knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
                    control: ctrl.iter().map(|p| s(*p)).collect(),
                }),
            });
        }
        let curves: Vec<SketchCurve> = curves
            .into_iter()
            .enumerate()
            .map(|(i, curve)| SketchCurve {
                id: i as u64 + 1,
                curve,
            })
            .collect();
        let profiles = detect_profiles(&curves, tol).unwrap();
        let along = Frame::new(frame.origin(), frame.x(), frame.y()).unwrap();
        extrude(&profiles, &along, 0.0, 40.0 * k, tol).unwrap().body
    }

    /// The parameter of the face beyond up to which its distance from E
    /// grows: its end, or on the arc the point farthest from E.
    fn farthest(self) -> f64 {
        match self.wall() {
            [_, Run::Arc { c, from, to, .. }] => {
                ((c[1] - E[1]).patan2(c[0] - E[0]) - from) / (to - from)
            }
            _ => 1.0,
        }
    }

    /// The parameter at which the face beyond lies at `y`, on the stretch
    /// from the foot on where its y grows (on the arc up to its point
    /// farthest out).
    fn at_y(self, y: f64) -> f64 {
        let [_, beyond] = self.wall();
        let most = match beyond {
            Run::Arc { from, to, .. } => -from / (to - from),
            _ => 1.0,
        };
        let (mut lo, mut hi) = (0.0, most);
        assert!(beyond.at(lo).0[0] < y && beyond.at(hi).0[0] > y, "{y}");
        for _ in 0..200 {
            let middle = 0.5 * (lo + hi);
            if beyond.at(middle).0[0] < y {
                lo = middle;
            } else {
                hi = middle;
            }
        }
        0.5 * (lo + hi)
    }
}

/// The chamfer of a lip's edge E, `b` along the wall and `a` along the top,
/// carried onto the face beyond, as the construction in place measures it,
/// worked out in the section: the foot (the first point of the face beyond
/// at the straight distance from E that `b` gives on the wall, its chord on
/// an arc: the distance grows up to [`Lip::farthest`], checked at 4096
/// points), at the parameter `at`; the region's area (Green's theorem);
/// how far the wall up to the foot reaches past the line between the feet
/// (between the lines square to it through the feet, among 40001 points of
/// each face); and how the face beyond arrives at the foot, against the
/// line's normal away from E (negative: from past the line).
struct Hung {
    lip: Lip,
    at: f64,
    foot: P,
    area: f64,
    past: f64,
    arrives: f64,
    /// The line between the feet: its unit direction, its unit normal away
    /// from E, its length.
    line: (P, P, f64),
}

impl Hung {
    fn of(lip: Lip, b: f64, a: f64) -> Hung {
        let [before, beyond] = lip.wall();
        let d = match before {
            Run::Arc { r, .. } => 2.0 * r * (b / (2.0 * r)).psin(),
            _ => b,
        };
        let distance = |t: f64| {
            let (p, _) = beyond.at(t);
            (p[0] - E[0]).phypot(p[1] - E[1])
        };
        let most = lip.farthest();
        for i in 0..4096 {
            let (t0, t1) = (
                most * f64::from(i) / 4096.0,
                most * f64::from(i + 1) / 4096.0,
            );
            assert!(distance(t1) > distance(t0), "the distance turns at {t0}");
        }
        assert!(distance(0.0) < d && distance(most) > d, "{lip:?} {b}");
        let (mut lo, mut hi) = (0.0, most);
        for _ in 0..200 {
            let middle = 0.5 * (lo + hi);
            if distance(middle) < d {
                lo = middle;
            } else {
                hi = middle;
            }
        }
        let at = 0.5 * (lo + hi);
        let (foot, way) = beyond.at(at);
        let g = [E[0] + a, E[1]];
        let signed =
            before.green(1.0) + beyond.green(at) + segment_green(foot, g) + segment_green(g, E);
        let len = (g[0] - foot[0]).phypot(g[1] - foot[1]);
        let w = [(g[0] - foot[0]) / len, (g[1] - foot[1]) / len];
        let mut n = [-w[1], w[0]];
        if (E[0] - foot[0]) * n[0] + (E[1] - foot[1]) * n[1] > 0.0 {
            n = [w[1], -w[0]];
        }
        let mut hung = Hung {
            lip,
            at,
            foot,
            area: -signed,
            past: f64::NEG_INFINITY,
            arrives: (way[0] * n[0] + way[1] * n[1]) / way[0].phypot(way[1]),
            line: (w, n, len),
        };
        for i in 0..=40_000 {
            let u = f64::from(i) / 40_000.0;
            for p in [before.at(u).0, beyond.at(at * u).0] {
                let (along, height) = hung.against(p);
                if (0.0..=len).contains(&along) {
                    hung.past = hung.past.max(height);
                }
            }
        }
        hung
    }

    /// `p` along the line between the feet from the foot, and past it.
    fn against(&self, p: P) -> (f64, f64) {
        let (w, n, _) = self.line;
        let o = [p[0] - self.foot[0], p[1] - self.foot[1]];
        (o[0] * w[0] + o[1] * w[1], o[0] * n[0] + o[1] * n[1])
    }

    /// How deep the face beyond reaches into the region between the feet
    /// from the foot up to its parameter `upto`, among 40001 points.
    fn depth(&self, upto: f64) -> f64 {
        let [_, beyond] = self.lip.wall();
        let mut depth = 0.0_f64;
        for i in 0..=40_000 {
            let t = self.at + (upto - self.at) * f64::from(i) / 40_000.0;
            let (along, height) = self.against(beyond.at(t).0);
            if (0.0..=self.line.2).contains(&along) {
                depth = depth.max(-height);
            }
        }
        depth
    }
}

/// What cuts a lip off across the edge, from 0.2 above the top up: all of
/// the boss beyond a plane upright on the top and slanted to the edge,
/// `y = at + slope (x − 20)`, or within a cylinder upright on the top about
/// `(x, y) = (20, at + radius)`. Either way the lip ends at `y = at` in the
/// plane across the edge at its middle, at an edge that is no line along
/// the edge: a spline's or a plane's curve across it, an ellipse's arc.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Trim {
    Slant { at: f64, slope: f64 },
    Round { at: f64, radius: f64 },
}

impl Trim {
    fn at(self) -> f64 {
        match self {
            Trim::Slant { at, .. } | Trim::Round { at, .. } => at,
        }
    }
}

/// `body` (a lip's boss in `frame` at scale `k`) cut off by `trim`.
fn trimmed(
    body: &Body,
    frame: &Frame,
    k: f64,
    trim: Trim,
    tol: &Tolerance,
) -> Result<Body, KernelError> {
    let tool = match trim {
        Trim::Slant { at, slope } => {
            let origin = frame.point(-10.0 * k, (at - 30.0 * slope) * k, 10.2 * k);
            let slanted = Frame::new(origin, frame.z(), frame.x() + frame.y() * slope).unwrap();
            primitives::block(&slanted, 70.0 * k, 20.0 * k, 15.0 * k)?
        }
        Trim::Round { at, radius } => {
            let base = frame
                .at(frame.point(20.0 * k, (at + radius) * k, 10.2 * k))
                .unwrap();
            primitives::cylinder(&base, radius * k, 15.0 * k)?
        }
    };
    Ok(boolean(body, &tool, BooleanOp::Subtract, tol)?.body)
}

/// The chamfer of the edge E of `body` (a lip's boss, whole or cut off),
/// `b` along the wall (the face beside E that is not the top) and `a`
/// along the top, at scale `k`.
fn lip_chamfer(
    body: &Body,
    frame: &Frame,
    k: f64,
    b: f64,
    a: f64,
) -> Result<craft3d_kernel::chamfer::ChamferResult, KernelError> {
    let edge = edge_near(body, frame.point(20.0 * k, E[0] * k, E[1] * k));
    let wall = faces_of(body, edge)
        .into_iter()
        .find(|f| match &body.faces[f.0 as usize].surface {
            Surface::Plane(p) => p.frame().z().cross(frame.z()).length() > 1e-9,
            _ => true,
        })
        .unwrap();
    let request = ChamferEdge {
        edge,
        first: wall,
        size: ChamferSize::Distances {
            first: b * k,
            second: a * k,
        },
    };
    chamfer(body, &[request], &tolerance(k))
}

/// A lip with a chamfer `b` along its wall, the distance along the top with
/// which the lip runs into the region between the feet (`wrong`) and the
/// one with which it keeps clear (`right`), whether that chamfer is built
/// (`built`), and the ways it is cut off across the edge. The plane lip's
/// is not built: with 4 along the top its lip leaves the foot away from the
/// region (0.90 against the line's normal) and the wall keeps clear, so by
/// its section the chamfer exists, but a cut line carried from its arc of
/// 135° onto the tangent plane is refused as too large for the wall, the
/// arc's length 5.890486 said as what fits, whole or cut off, before
/// 2026-12-01 as after: found here, not looked into, and pinned as it is
/// answered so that a change of it shows.
struct HungCase {
    lip: Lip,
    b: f64,
    wrong: f64,
    right: f64,
    built: bool,
    trims: Vec<Trim>,
}

fn hung_cases() -> Vec<HungCase> {
    vec![
        HungCase {
            lip: Lip::Spline,
            b: 4.0,
            wrong: 8.0,
            right: 4.0,
            built: true,
            trims: vec![
                Trim::Slant {
                    at: 32.5,
                    slope: 0.02,
                },
                Trim::Round {
                    at: 32.5,
                    radius: 6.0,
                },
            ],
        },
        HungCase {
            lip: Lip::Plane,
            b: 6.35,
            wrong: 8.0,
            right: 4.0,
            built: false,
            trims: vec![
                Trim::Slant {
                    at: 33.1,
                    slope: 0.015,
                },
                Trim::Round {
                    at: 33.1,
                    radius: 6.0,
                },
            ],
        },
        HungCase {
            lip: Lip::Round,
            b: 5.1,
            wrong: 8.0,
            right: 4.0,
            built: true,
            trims: vec![Trim::Slant {
                at: 32.65,
                slope: 0.012,
            }],
        },
    ]
}

#[test]
fn a_chamfer_carried_onto_a_lip_cut_off_across_the_edge_is_held_from_the_lips_boundary() {
    // Three bosses whose wall curls over into a lip, the face beyond a
    // spline, a plane or a cylinder. With the larger distance along the top
    // the cut line is carried onto the lip, which comes to its foot from
    // past the line between the feet and goes on into the region between
    // them (the wall and the lip up to the foot keep clear): no chamfer of
    // that size exists. Whole, the lip ends at a line along the edge, and
    // the rule holds it. Cut off across the edge (beyond a slanted plane,
    // within a cylinder across), it ends at a curve that is no line along
    // the edge: until 2026-12-01 no far edge was found there, the face
    // beyond the foot was not followed, and the chamfer went to the
    // construction unheld. Now where the face ends in the plane across the
    // edge is found from its boundary, and the lip, which reaches 0.15 and
    // more into the region before it ends there, shows the chamfer through
    // it: refused, as through a face or too large. With the smaller
    // distance the lip leaves its foot away from the region: built, and the
    // body it was with the region added (the spline and the cylinder lip;
    // the plane lip's is not built, and is pinned as refused with the arc's
    // length said: `HungCase`). At three scales in three frames.
    for HungCase {
        lip,
        b,
        wrong,
        right,
        built,
        trims,
    } in hung_cases()
    {
        let through = Hung::of(lip, b, wrong);
        assert!(
            through.past <= 1e-9 && through.arrives < -0.1,
            "{lip:?}: {} {}",
            through.past,
            through.arrives
        );
        for end in trims.iter().map(|t| lip.at_y(t.at())).chain([1.0]) {
            assert!(end > through.at, "{lip:?}: {end}");
            let depth = through.depth(end);
            assert!(depth > 0.15, "{lip:?} to {end}: {depth}");
        }
        let clear = Hung::of(lip, b, right);
        assert!(
            clear.past <= 1e-9 && clear.arrives > 0.5,
            "{lip:?}: {} {}",
            clear.past,
            clear.arrives
        );
        for k in [1e-3, 1.0, 1e6] {
            let tol = tolerance(k);
            for frame in frames(k) {
                let whole = lip.body(&frame, k, &tol);
                assert_close(
                    mass(&whole).volume,
                    40.0 * lip.section() * k * k * k,
                    &format!("{lip:?} at {k}"),
                );
                let mut bodies = vec![("whole".to_string(), whole.clone())];
                for trim in &trims {
                    let what = format!("{lip:?} {trim:?} at {k}");
                    let cut = trimmed(&whole, &frame, k, *trim, &tol)
                        .unwrap_or_else(|e| panic!("{what}: {e}"));
                    assert_eq!(check(&cut, &tol), [], "{what}");
                    bodies.push((format!("{trim:?}"), cut));
                }
                for (way, body) in &bodies {
                    let what = format!("{lip:?} {way} at {k}");
                    let error = lip_chamfer(body, &frame, k, b, wrong)
                        .err()
                        .unwrap_or_else(|| panic!("{what}: built"));
                    let decided = match &error {
                        KernelError::ChamferTooLarge { .. } => true,
                        KernelError::Chamfer { reason, .. } => {
                            reason.contains("pass through a face")
                        }
                        _ => false,
                    };
                    assert!(decided, "{what}: {error}");
                    if !built {
                        // The plane lip, as it is answered today: too large
                        // for the wall, the arc's length said.
                        let error = lip_chamfer(body, &frame, k, b, right)
                            .err()
                            .unwrap_or_else(|| panic!("{what}: built"));
                        let KernelError::ChamferTooLarge { largest, .. } = &error else {
                            panic!("{what}: {error}");
                        };
                        let [Run::Arc { r, from, to, .. }, _] = lip.wall() else {
                            panic!("{what}: the wall is no arc");
                        };
                        let arc = r * (from - to);
                        assert!((largest / k - arc).abs() <= 1e-6, "{what}: {largest}");
                        continue;
                    }
                    let made = lip_chamfer(body, &frame, k, b, right)
                        .unwrap_or_else(|e| panic!("{what}: {e}"));
                    assert_eq!(check(&made.body, &tol), [], "{what}");
                    assert_close(
                        mass(&made.body).volume,
                        mass(body).volume + 40.0 * clear.area * k * k * k,
                        &what,
                    );
                }
            }
        }
    }
}

#[test]
fn a_chamfer_carried_onto_a_lip_cut_off_at_its_cut_line_is_not_built() {
    // The lips cut off by a cylinder across the edge that touches the cut
    // line itself: in the plane across the edge at its middle the lip ends
    // at its foot, so nothing of it is shown to lie in the region there,
    // while its surface runs in and the lip does, whole, a little way
    // along the edge to either side: no chamfer of that size exists, and
    // what the middle plane shows does not say so. Not held, and not
    // built: refused in the words of a face beyond that is not worked out
    // (until 2026-12-01 the rule was passed over, and the construction
    // refused it on its own, as a border that runs off its face or past an
    // edge at the end). At three scales in three frames.
    for HungCase { lip, b, wrong, .. } in hung_cases() {
        let through = Hung::of(lip, b, wrong);
        assert!(through.arrives < -0.1, "{lip:?}: {}", through.arrives);
        let trim = Trim::Round {
            at: through.foot[0],
            radius: 6.0,
        };
        for k in [1e-3, 1.0, 1e6] {
            let tol = tolerance(k);
            for frame in frames(k) {
                let what = format!("{lip:?} at {k}");
                let whole = lip.body(&frame, k, &tol);
                let cut = trimmed(&whole, &frame, k, trim, &tol)
                    .unwrap_or_else(|e| panic!("{what}: {e}"));
                assert_eq!(check(&cut, &tol), [], "{what}");
                let error = lip_chamfer(&cut, &frame, k, b, wrong)
                    .err()
                    .unwrap_or_else(|| panic!("{what}: built"));
                let not_held = match &error {
                    KernelError::Chamfer { reason, .. } => {
                        reason.contains("not worked out") && reason.contains("not ended by an edge")
                    }
                    _ => false,
                };
                assert!(not_held, "{what}: {error}");
            }
        }
    }
}
