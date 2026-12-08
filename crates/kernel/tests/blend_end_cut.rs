//! A fillet or a chamfer of an edge the tools take (a straight edge
//! between planes, the rim of a rod) that ends in a corner of three faces
//! where the third face cuts across it, and is not a plane the tool can be
//! cut in: a wall the edge runs into (a rod, a cone, a ball, a ring, a
//! spline wall standing on the edge's two faces), an inside corner (the
//! same wall level with one of the two faces), an end face a concave edge
//! runs out through (a ball's, a rod's). Not every one of these was
//! refused before: measured on `main` b7b4699fe (2026-12-08, the review
//! of `check/blend-end`), the edge that runs into a rod, a cone and a
//! spline wall, the inside corner at a rod level with a face and the
//! concave edge out through a ball's end faces were refused as "does not
//! end cleanly" until 2026-12-07 (90 of the 150 cases) and are built in
//! place since (`blend::other_ends`: the tools' refusal, at a corner one
//! of whose faces has more than one loop); the ball as a wall, the ring,
//! the spline wall level with a face and the concave edge out through a
//! rod's end faces `main` built already in place (60 cases): those are
//! ends that must not break. A rim (of a rod, of a cone) that ends in the
//! flat wall of a block is built since 2026-12-08, its face the torus or
//! the cone its section sweeps about the axis.
//!
//! **The oracle is another construction of the same solid**, which owes
//! nothing to how a blend ends: the edge blended on the body it belongs
//! to *before* the third face's body is united with it (or cut out of
//! it), where its ends are corners of a block or square end faces, which
//! the tools have built since the first blend, and the boolean after
//! that. The blend's strip is the same strip; the boolean keeps of it
//! what lies on the edge's side of the third face's surface, which is
//! what is built where the strip does not come out of the wall again:
//! the blend is cut where it first meets the wall's surface going out
//! from the edge, and what lies beyond is left as it is, where blending
//! first would blend that too
//! (`a_wall_the_blend_comes_out_of_again_ends_it_at_the_first_crossing`,
//! held to closed forms). Held to it:
//! the volume and the area (by bounds from the tolerance, below), which
//! points are inside (a grid about the end, by the boolean's own point
//! classification, which does not use the measure), `check`, the deep
//! check for self-intersection, a blend face per edge with the surface
//! kind it should have, and a fillet's tangency to the two faces beside
//! its edge at 33 points along each border (dense samples, not a bound).
//! At three scales, in the world's frame and in a turned one.

// Test code: a failure in a helper is a failed test.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod boolean_common;

use boolean_common::{mass, tolerance};
use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::{BooleanOp, boolean, contains_points};
use craft3d_kernel::chamfer::{ChamferEdge, ChamferFace, ChamferSize, chamfer};
use craft3d_kernel::extrude::extrude;
use craft3d_kernel::fillet::{FilletEdge, FilletFace, fillet};
use craft3d_kernel::primitives;
use craft3d_kernel::profile::{Curve2, SketchCurve, Spline2, detect_profiles};
use craft3d_math::{Frame, Portable, Vec3};
use craft3d_tess::{SelfCheckParams, body_self_intersections};
use craft3d_topo::{Body, EdgeId, FaceId, check, edge_faces};

/// The scales every case is built at; the tolerance scales along.
const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

/// The frames every case is built in: the world's and a turned one.
fn frames(k: f64) -> [Frame; 2] {
    [
        Frame::WORLD,
        Frame::new(
            Vec3::new(0.3, -0.2, 0.5) * k,
            Vec3::new(0.2, 0.3, 1.0),
            Vec3::new(1.0, 0.0, -0.2),
        )
        .unwrap(),
    ]
}

fn point(f: &Frame, k: f64, p: [f64; 3]) -> Vec3 {
    f.point(p[0] * k, p[1] * k, p[2] * k)
}

/// The block from `lo` to `hi` in `f`, times `k`.
fn block(f: &Frame, k: f64, lo: [f64; 3], hi: [f64; 3]) -> Body {
    let at = f.at(point(f, k, lo)).unwrap();
    primitives::block(
        &at,
        (hi[0] - lo[0]) * k,
        (hi[1] - lo[1]) * k,
        (hi[2] - lo[2]) * k,
    )
    .unwrap()
}

/// A cylinder along the frame's z, standing on `base`.
fn rod(f: &Frame, k: f64, base: [f64; 3], radius: f64, height: f64) -> Body {
    let at = f.at(point(f, k, base)).unwrap();
    primitives::cylinder(&at, radius * k, height * k).unwrap()
}

/// A cone along the frame's z, standing on `base`, its apex `height` up.
fn spike(f: &Frame, k: f64, base: [f64; 3], radius: f64, height: f64) -> Body {
    let at = f.at(point(f, k, base)).unwrap();
    primitives::cone(&at, radius * k, height * k).unwrap()
}

fn ball(f: &Frame, k: f64, centre: [f64; 3], radius: f64) -> Body {
    let at = f.at(point(f, k, centre)).unwrap();
    primitives::sphere(&at, radius * k).unwrap()
}

/// A ring about the frame's z through `centre`.
fn ring(f: &Frame, k: f64, centre: [f64; 3], major: f64, minor: f64) -> Body {
    let at = f.at(point(f, k, centre)).unwrap();
    primitives::torus(&at, major * k, minor * k).unwrap()
}

/// A prism from `from` to `to` along the frame's z whose wall towards the
/// block is a cubic spline (a freeform face): it crosses the line y = 0
/// near x = 6.3, at a slant, bowed.
fn bowed(f: &Frame, k: f64, from: f64, to: f64) -> Body {
    let tol = tolerance(k);
    let p = |x: f64, y: f64| [x * k, y * k];
    let line = |id: u64, start: [f64; 2], end: [f64; 2]| SketchCurve {
        id,
        curve: Curve2::Line { start, end },
    };
    let curves = vec![
        SketchCurve {
            id: 1,
            curve: Curve2::Spline(Spline2 {
                degree: 3,
                knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
                control: vec![p(7.0, -2.0), p(5.5, 0.5), p(8.0, 2.5), p(6.5, 6.0)],
            }),
        },
        line(2, p(6.5, 6.0), p(14.0, 6.0)),
        line(3, p(14.0, 6.0), p(14.0, -2.0)),
        line(4, p(14.0, -2.0), p(7.0, -2.0)),
    ];
    let profiles = detect_profiles(&curves, &tol).unwrap();
    let plane = f.at(point(f, k, [0.0, 0.0, from])).unwrap();
    extrude(&profiles, &plane, 0.0, (to - from) * k, &tol)
        .unwrap()
        .body
}

/// The block every straight convex edge is an edge of: its top front
/// edge runs along x at y = 0, z = 3.
fn slab(f: &Frame, k: f64) -> Body {
    block(f, k, [0.0, 0.0, 0.0], [10.0, 4.0, 3.0])
}

/// An L along x: its inside (concave) edge runs along x at y = 2, z = 2.
fn ell(f: &Frame, k: f64) -> Body {
    let low = block(f, k, [0.0, 0.0, 0.0], [10.0, 6.0, 2.0]);
    let high = block(f, k, [0.0, 0.0, 0.0], [10.0, 2.0, 6.0]);
    boolean(&low, &high, BooleanOp::Union, &tolerance(k))
        .unwrap()
        .body
}

fn samples(body: &Body, edge: EdgeId) -> Vec<Vec3> {
    let e = body.edge(edge).unwrap();
    (0..=32)
        .map(|j| {
            e.curve
                .eval(e.range.0 + (e.range.1 - e.range.0) * f64::from(j) / 32.0)
        })
        .collect()
}

/// The edge of `body` that passes nearest `p`.
fn edge_near(body: &Body, p: Vec3) -> EdgeId {
    let (i, _) = (0..body.edges.len())
        .map(|i| {
            let d = samples(body, EdgeId(i as u32))
                .iter()
                .map(|q| q.distance(p))
                .fold(f64::INFINITY, f64::min);
            (i, d)
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap();
    EdgeId(i as u32)
}

/// The edges of `body` every sampled point of which satisfies `on` (given
/// in the frame's own coordinates, unscaled).
fn edges_where(body: &Body, f: &Frame, k: f64, on: &dyn Fn([f64; 3]) -> bool) -> Vec<EdgeId> {
    (0..body.edges.len())
        .map(|i| EdgeId(i as u32))
        .filter(|e| {
            samples(body, *e).iter().all(|p| {
                let (x, y, z) = f.local(*p);
                on([x / k, y / k, z / k])
            })
        })
        .collect()
}

/// The outward normal of `face` at the point of it nearest `p`.
fn normal_at(body: &Body, face: FaceId, p: Vec3) -> Vec3 {
    let face = body.face(face).unwrap();
    let (u, v) = face.surface.project(p).unwrap();
    let n = face.surface.normal(u, v).unwrap();
    if face.reversed { -n } else { n }
}

#[derive(Clone, Copy, Debug)]
enum Blend {
    /// A fillet of this radius.
    Round(f64),
    /// A chamfer by these distances, the first along the face of the edge
    /// that looks more along the frame's z.
    Cut(f64, f64),
    /// A chamfer by a distance along that face and an angle from it, in
    /// degrees (planned as two distances, exactly: the sine rule in the
    /// section's triangle, which the construction in place is given).
    Slant(f64, f64),
}

/// A blended body: per face, the request indices of a blend face (empty
/// for a kept face) and the faces a kept face is made of.
struct Made {
    body: Body,
    blends: Vec<Vec<usize>>,
    kept: Vec<Vec<FaceId>>,
}

fn blended(
    body: &Body,
    edges: &[EdgeId],
    blend: Blend,
    f: &Frame,
    k: f64,
) -> Result<Made, KernelError> {
    let tol = tolerance(k);
    match blend {
        Blend::Round(r) => {
            let list: Vec<FilletEdge> = edges
                .iter()
                .map(|e| FilletEdge {
                    edge: *e,
                    radius: r * k,
                })
                .collect();
            let made = fillet(body, &list, &tol)?;
            let mut blends = Vec::new();
            let mut kept = Vec::new();
            for face in &made.faces {
                match face {
                    FilletFace::Fillet(of) => {
                        blends.push(of.clone());
                        kept.push(Vec::new());
                    }
                    FilletFace::Kept(of) => {
                        blends.push(Vec::new());
                        kept.push(of.clone());
                    }
                    FilletFace::Corner(_) => panic!("a corner face"),
                }
            }
            Ok(Made {
                body: made.body,
                blends,
                kept,
            })
        }
        Blend::Cut(..) | Blend::Slant(..) => {
            let size = match blend {
                Blend::Slant(distance, degrees) => ChamferSize::DistanceAngle {
                    distance: distance * k,
                    angle: degrees.to_radians(),
                },
                Blend::Cut(first, second) => ChamferSize::Distances {
                    first: first * k,
                    second: second * k,
                },
                Blend::Round(_) => panic!("a fillet has no chamfer size"),
            };
            let uses = edge_faces(body);
            let list: Vec<ChamferEdge> = edges
                .iter()
                .map(|e| {
                    let middle = samples(body, *e)[16];
                    let face = uses[e.0 as usize]
                        .iter()
                        .copied()
                        .max_by(|a, b| {
                            let za = normal_at(body, *a, middle).dot(f.z());
                            let zb = normal_at(body, *b, middle).dot(f.z());
                            za.total_cmp(&zb)
                        })
                        .unwrap();
                    ChamferEdge {
                        edge: *e,
                        first: face,
                        size,
                    }
                })
                .collect();
            let made = chamfer(body, &list, &tol)?;
            let mut blends = Vec::new();
            let mut kept = Vec::new();
            for face in &made.faces {
                match face {
                    ChamferFace::Chamfer(of) => {
                        blends.push(of.clone());
                        kept.push(Vec::new());
                    }
                    ChamferFace::Kept(of) => {
                        blends.push(Vec::new());
                        kept.push(of.clone());
                    }
                    ChamferFace::Corner(_) => panic!("a corner face"),
                }
            }
            Ok(Made {
                body: made.body,
                blends,
                kept,
            })
        }
    }
}

/// The largest sine of the angle between the normals of two faces at 33
/// points along each edge they share; `None` when they share none.
fn crease(body: &Body, uses: &[Vec<FaceId>], a: FaceId, b: FaceId) -> Option<f64> {
    let mut worst: Option<f64> = None;
    for (index, users) in uses.iter().enumerate() {
        if !(users.contains(&a) && users.contains(&b)) {
            continue;
        }
        for p in samples(body, EdgeId(index as u32)) {
            let (n, m) = (normal_at(body, a, p), normal_at(body, b, p));
            let sine = if n.dot(m) > 0.0 {
                n.cross(m).length()
            } else {
                1.0
            };
            worst = Some(worst.map_or(sine, |w| w.max(sine)));
        }
    }
    worst
}

/// One case: `a` and `c` joined by `op`, the edges `pick` finds in the
/// result blended, held against `a` blended first (the edges `pick` finds
/// in `a`) and joined after. `kind` is the surface a blend face has to
/// have; `about` the corner of the grid of points that are classified,
/// and its size.
#[allow(clippy::too_many_arguments)]
fn holds(
    what: &str,
    f: &Frame,
    k: f64,
    (a, c, op): (&Body, &Body, BooleanOp),
    pick: &dyn Fn(&Body) -> Vec<EdgeId>,
    blend: Blend,
    kind: &str,
    (about, size): ([f64; 3], [f64; 3]),
) {
    let tol = tolerance(k);
    let joined = boolean(a, c, op, &tol).unwrap().body;
    let edges = pick(&joined);
    assert!(!edges.is_empty(), "{what}: no edge found");
    let made = match blended(&joined, &edges, blend, f, k) {
        Ok(made) => made,
        Err(error) => panic!("{what}: {error}"),
    };
    assert_eq!(check(&made.body, &tol), [], "{what}");
    let deep = body_self_intersections(&made.body, &SelfCheckParams::new(tol.linear)).unwrap();
    assert_eq!(deep.certain_crossings, 0, "{what}: {deep:?}");
    // A blend face per edge, of the kind it should be; every other face a
    // face of the body.
    let faces: Vec<usize> = (0..made.body.faces.len())
        .filter(|i| !made.blends[*i].is_empty())
        .collect();
    assert_eq!(faces.len(), edges.len(), "{what}: a blend face per edge");
    for i in &faces {
        assert_eq!(made.body.faces[*i].surface.kind(), kind, "{what}");
    }
    for (i, (blends, kept)) in made.blends.iter().zip(&made.kept).enumerate() {
        assert!(
            !blends.is_empty() || !kept.is_empty(),
            "{what}: face {i} has no source"
        );
    }
    // A fillet face is tangent to the faces beside its edge along the
    // borders it shares with them: to ten times the bound its normals are
    // refined to (the tolerance over the radius), as the kernel holds it.
    if let Blend::Round(r) = blend {
        let before = edge_faces(&joined);
        let uses = edge_faces(&made.body);
        let limit = 10.0 * (tol.linear / (r * k)).max(1e-9);
        for i in &faces {
            let mut borders = 0;
            let mut worst = 0.0_f64;
            for request in &made.blends[*i] {
                let beside = &before[edges[*request].0 as usize];
                for (j, of) in made.kept.iter().enumerate() {
                    if !of.iter().any(|face| beside.contains(face)) {
                        continue;
                    }
                    if let Some(sine) =
                        crease(&made.body, &uses, FaceId(*i as u32), FaceId(j as u32))
                    {
                        borders += 1;
                        worst = worst.max(sine);
                    }
                }
            }
            assert!(borders >= 2, "{what}: {borders} borders of face {i}");
            assert!(
                worst <= limit,
                "{what}: a crease of {worst} (at most {limit})"
            );
        }
    }
    // The other construction: blended first, joined after.
    let alone = pick(a);
    assert!(!alone.is_empty(), "{what}: no edge found alone");
    let first = match blended(a, &alone, blend, f, k) {
        Ok(first) => first,
        Err(error) => panic!("{what}, blended first: {error}"),
    };
    let oracle = boolean(&first.body, c, op, &tol).unwrap().body;
    assert_eq!(check(&oracle, &tol), [], "{what}, the oracle");
    let (m, o) = (mass(&made.body), mass(&oracle));
    // Both solids' faces and edges lie within the tolerance of the true
    // ones (fitted curves and surfaces are held to a quarter of it): a
    // boundary that far off moves the volume by at most the tolerance
    // times the area, and the area by at most the tolerance times the
    // length of the edges, each for either solid.
    let length: f64 = (0..made.body.edges.len())
        .map(|i| {
            samples(&made.body, EdgeId(i as u32))
                .windows(2)
                .map(|w| w[0].distance(w[1]))
                .sum::<f64>()
        })
        .sum();
    let (dv, da) = ((m.volume - o.volume).abs(), (m.area - o.area).abs());
    eprintln!(
        "{what}: volume off by {:.2e} of the bound, area by {:.2e} of the bound ({:.2e} and {:.2e} relative)",
        dv / (2.0 * tol.linear * o.area),
        da / (2.0 * tol.linear * length),
        dv / o.volume,
        da / o.area
    );
    assert!(
        dv <= 2.0 * tol.linear * o.area,
        "{what}: volume {} against {}",
        m.volume,
        o.volume
    );
    assert!(
        da <= 2.0 * tol.linear * length,
        "{what}: area {} against {}",
        m.area,
        o.area
    );
    // Which points are inside: a grid about the end, off the faces.
    let mut points = Vec::new();
    for i in 0..12 {
        for j in 0..9 {
            for l in 0..9 {
                let at = |n: i32, m: f64, lo: f64, w: f64| lo + w * (f64::from(n) + 0.37) / m;
                points.push(point(
                    f,
                    k,
                    [
                        at(i, 12.0, about[0], size[0]),
                        at(j, 9.0, about[1], size[1]),
                        at(l, 9.0, about[2], size[2]),
                    ],
                ));
            }
        }
    }
    let inside = contains_points(&made.body, &points, &tol).unwrap();
    let wanted = contains_points(&oracle, &points, &tol).unwrap();
    let mut compared = 0;
    let mut within = 0;
    for ((p, got), want) in points.iter().zip(&inside).zip(&wanted) {
        if let (Some(got), Some(want)) = (got, want) {
            assert_eq!(got, want, "{what}: at {p:?}");
            compared += 1;
            within += usize::from(*got);
        }
    }
    assert!(compared >= 900, "{what}: {compared} points compared");
    assert!(
        within >= 50 && compared - within >= 50,
        "{what}: {within} of {compared} points inside"
    );
}

/// The top front edge of the slab, in whatever is left of it: the edge
/// through (2, 0, 3).
fn front(f: &Frame, k: f64) -> impl Fn(&Body) -> Vec<EdgeId> + '_ {
    move |body: &Body| vec![edge_near(body, point(f, k, [2.0, 0.0, 3.0]))]
}

/// The grid about the end of the slab's front edge, where the walls stand.
const END: ([f64; 3], [f64; 3]) = ([4.0, -0.6, 1.4], [5.0, 2.6, 2.2]);

/// The bodies an edge ends against, each with its name, in a frame at a
/// scale.
type Walls = dyn Fn(&Frame, f64) -> Vec<(&'static str, Body)>;

/// Every wall and inside corner of `walls` (a name, the body, the kind of
/// its face), each blended by `blend` at every scale in both frames.
fn against_walls(walls: &Walls, blend: Blend, kind: &str) {
    for k in SCALES {
        for (turned, f) in frames(k).iter().enumerate() {
            let a = slab(f, k);
            for (name, c) in walls(f, k) {
                let what = format!("{name}, {blend:?}, scale {k}, frame {turned}");
                holds(
                    &what,
                    f,
                    k,
                    (&a, &c, BooleanOp::Union),
                    &front(f, k),
                    blend,
                    kind,
                    END,
                );
            }
        }
    }
}

/// Walls the front edge runs into: each rises above the slab's top and
/// stands out in front of it, so both other edges at the vertex are
/// concave, and meets the edge at a slant.
fn walls(f: &Frame, k: f64) -> Vec<(&'static str, Body)> {
    vec![
        ("a rod", rod(f, k, [9.0, 0.8, -1.0], 2.5, 7.0)),
        ("a cone", spike(f, k, [9.0, 0.8, -1.0], 3.5, 12.0)),
        ("a ball", ball(f, k, [9.5, 0.5, 2.5], 3.0)),
        ("a spline wall", bowed(f, k, -1.0, 6.0)),
    ]
}

/// The same walls level with the slab's top (their top faces in its
/// plane, one face with it): an inside corner, the edge between the top
/// and the wall convex, the one between the front and the wall concave.
fn inside_corners(f: &Frame, k: f64) -> Vec<(&'static str, Body)> {
    vec![
        (
            "a rod level with the top",
            rod(f, k, [9.0, 0.8, -1.0], 2.5, 4.0),
        ),
        ("a spline wall level with the top", bowed(f, k, -1.0, 3.0)),
    ]
}

#[test]
fn a_fillet_that_runs_into_a_wall_ends_in_its_surface() {
    against_walls(&walls, Blend::Round(1.0), "cylinder");
}

#[test]
fn a_chamfer_that_runs_into_a_wall_ends_in_its_surface() {
    against_walls(&walls, Blend::Cut(0.8, 0.5), "plane");
}

#[test]
fn a_chamfer_by_an_angle_that_runs_into_a_wall_ends_in_its_surface() {
    against_walls(&walls, Blend::Slant(0.8, 30.0), "plane");
}

#[test]
fn a_fillet_that_ends_in_an_inside_corner_ends_in_the_wall_continued() {
    against_walls(&inside_corners, Blend::Round(1.0), "cylinder");
}

#[test]
fn a_chamfer_that_ends_in_an_inside_corner_ends_in_the_wall_continued() {
    against_walls(&inside_corners, Blend::Cut(0.8, 0.5), "plane");
}

#[test]
fn a_chamfer_by_an_angle_that_ends_in_an_inside_corner_ends_in_the_wall_continued() {
    against_walls(&inside_corners, Blend::Slant(0.8, 30.0), "plane");
}

/// A shorter slab whose end lies inside the tube of a ring about the
/// vertical through (10, 1, 3): the edge runs into the ring's outside.
#[test]
fn a_fillet_that_runs_into_a_ring_ends_in_its_surface() {
    for k in SCALES {
        for (turned, f) in frames(k).iter().enumerate() {
            let a = block(f, k, [0.0, 0.0, 0.0], [7.5, 2.0, 3.0]);
            let c = ring(f, k, [10.0, 1.0, 3.0], 3.0, 1.2);
            holds(
                &format!("a ring, scale {k}, frame {turned}"),
                f,
                k,
                (&a, &c, BooleanOp::Union),
                &front(f, k),
                Blend::Round(0.8),
                "cylinder",
                ([3.6, -0.6, 1.6], [3.4, 2.4, 2.0]),
            );
        }
    }
}

/// Simpson's rule on `[a, b]` with `2 n` intervals.
fn simpson(a: f64, b: f64, n: usize, f: &dyn Fn(f64) -> f64) -> f64 {
    let h = (b - a) / (2 * n) as f64;
    let mut sum = f(a) + f(b);
    for i in 1..2 * n {
        let weight = if i % 2 == 1 { 4.0 } else { 2.0 };
        sum += weight * f(a + h * i as f64);
    }
    sum * h / 3.0
}

/// How far along x the slab's material lies in front of a wall, on the
/// line through `(y, z)`.
type Reach<'a> = dyn Fn(f64, f64) -> f64 + 'a;

/// The volume `blend` takes off the slab's front edge (along x at y = 0,
/// z = 3) up to a wall, unscaled: the integral over the blend's section
/// (the corner between the edge and a fillet's arc, a chamfer's triangle)
/// of `reach(y, z)`, how far along x from the slab's start its material
/// lies in front of the wall on the line through `(y, z)`.
fn taken(blend: Blend, reach: &Reach<'_>) -> f64 {
    // The section's column at `y`, from its lower end `from` up to the top.
    let column = |y: f64, from: f64| simpson(from, 3.0, 200, &|z| reach(y, z));
    let triangle = |first: f64, second: f64| {
        simpson(0.0, first, 400, &|y| {
            column(y, 3.0 - second * (1.0 - y / first))
        })
    };
    match blend {
        // The arc about (r, 3 - r), by its angle (the columns' lower ends
        // leave the front face square to it, which the angle takes out).
        Blend::Round(r) => simpson(0.0, std::f64::consts::FRAC_PI_2, 400, &|t: f64| {
            let (sin, cos) = t.psin_cos();
            column(r * (1.0 - cos), 3.0 - r + r * sin) * r * sin
        }),
        Blend::Cut(first, second) => triangle(first, second),
        // Between faces at a right angle the second distance is the first
        // times the tangent of the angle.
        Blend::Slant(first, degrees) => triangle(first, first * degrees.to_radians().ptan()),
    }
}

/// A closed form that owes nothing to any blend: the body joined (a
/// boolean of primitives, measured) less the integral over the blend's
/// section of how far the slab's material runs along the edge before the
/// wall ([`taken`]). The slab's front edge into the rod (about the
/// vertical through (9, 0.8), radius 2.5) and into the cone (radius 3.5 at
/// z = -1, its apex 12 above), where the line through a point of the
/// section enters the wall at x = 9 - sqrt(rho^2 - (y - 0.8)^2) and stays
/// in it to the slab's end; a fillet, a chamfer by two distances and one
/// by a distance and an angle, at three scales, in both frames. Held to
/// twice the tolerance times the body's area.
#[test]
fn what_an_end_in_a_rod_or_a_cone_takes_is_the_closed_form() {
    for blend in [
        Blend::Round(1.0),
        Blend::Cut(0.8, 0.5),
        Blend::Slant(0.8, 30.0),
    ] {
        for k in SCALES {
            for (turned, f) in frames(k).iter().enumerate() {
                let tol = tolerance(k);
                let a = slab(f, k);
                let in_front = |rho: f64, y: f64| 9.0 - (rho * rho - (y - 0.8) * (y - 0.8)).sqrt();
                let rod_reach = |y: f64, _z: f64| in_front(2.5, y);
                let cone_reach = |y: f64, z: f64| in_front(3.5 * (1.0 - (z + 1.0) / 12.0), y);
                let cases: [(&str, Body, &Reach<'_>); 2] = [
                    ("a rod", rod(f, k, [9.0, 0.8, -1.0], 2.5, 7.0), &rod_reach),
                    (
                        "a cone",
                        spike(f, k, [9.0, 0.8, -1.0], 3.5, 12.0),
                        &cone_reach,
                    ),
                ];
                for (name, c, reach) in cases {
                    let what = format!("{name}, {blend:?}, scale {k}, frame {turned}");
                    let joined = boolean(&a, &c, BooleanOp::Union, &tol).unwrap().body;
                    let edges = front(f, k)(&joined);
                    let made = match blended(&joined, &edges, blend, f, k) {
                        Ok(made) => made,
                        Err(error) => panic!("{what}: {error}"),
                    };
                    let (before, after) = (mass(&joined), mass(&made.body));
                    let expected = before.volume - taken(blend, reach) * k * k * k;
                    let off = (after.volume - expected).abs();
                    eprintln!(
                        "{what}: the closed form off by {:.2e} of the bound ({:.2e} relative)",
                        off / (2.0 * tol.linear * before.area),
                        off / expected
                    );
                    assert!(
                        off <= 2.0 * tol.linear * before.area,
                        "{what}: volume {} against {expected}",
                        after.volume
                    );
                }
            }
        }
    }
}

/// A wall that comes back along the edge: a rod, and a ball, of radius 6
/// about (5, 5.5), which a shorter slab's front edge enters at x = 2.6
/// while the blend's border on the top, one unit in, meets it at x = 1.03.
/// The cut reaches back 60 % of what is left of the edge, past its
/// middle, where the cut was not looked for until 2026-12-08 (`rolling` ›
/// `walked_in`): refused as "does not end cleanly" by `main` and by the
/// routing of 2026-12-07 alike. Held to the edge blended first and the
/// wall joined after (`holds`), and to the closed form ([`taken`]: the
/// wall is entered at x = 5 - sqrt(36 - (y - 5.5)^2), for the ball less
/// (z - 3)^2 under the root). The third face a cylinder and a sphere:
/// the surfaces a straight line meets twice at most, for which the walk
/// in from the end is asked.
#[test]
fn a_cut_that_reaches_back_past_the_middle_of_the_edge_is_found() {
    for blend in [
        Blend::Round(1.0),
        Blend::Cut(1.0, 0.6),
        Blend::Slant(1.0, 30.0),
    ] {
        let kind = match blend {
            Blend::Round(_) => "cylinder",
            Blend::Cut(..) | Blend::Slant(..) => "plane",
        };
        for k in SCALES {
            for (turned, f) in frames(k).iter().enumerate() {
                let tol = tolerance(k);
                let a = block(f, k, [0.0, 0.0, 0.0], [7.0, 4.0, 3.0]);
                let entered = |under: f64| 5.0 - under.sqrt();
                let rod_reach = |y: f64, _z: f64| entered(36.0 - (y - 5.5) * (y - 5.5));
                let ball_reach =
                    |y: f64, z: f64| entered(36.0 - (y - 5.5) * (y - 5.5) - (z - 3.0) * (z - 3.0));
                let cases: [(&str, Body, &Reach<'_>); 2] = [
                    (
                        "a rod that comes back",
                        rod(f, k, [5.0, 5.5, -1.0], 6.0, 7.0),
                        &rod_reach,
                    ),
                    (
                        "a ball that comes back",
                        ball(f, k, [5.0, 5.5, 3.0], 6.0),
                        &ball_reach,
                    ),
                ];
                let near = |body: &Body| vec![edge_near(body, point(f, k, [1.0, 0.0, 3.0]))];
                for (name, c, reach) in cases {
                    let what = format!("{name}, {blend:?}, scale {k}, frame {turned}");
                    holds(
                        &what,
                        f,
                        k,
                        (&a, &c, BooleanOp::Union),
                        &near,
                        blend,
                        kind,
                        ([0.3, -0.6, 1.4], [3.4, 2.6, 2.2]),
                    );
                    let joined = boolean(&a, &c, BooleanOp::Union, &tol).unwrap().body;
                    let made = match blended(&joined, &near(&joined), blend, f, k) {
                        Ok(made) => made,
                        Err(error) => panic!("{what}: {error}"),
                    };
                    let (before, after) = (mass(&joined), mass(&made.body));
                    let expected = before.volume - taken(blend, reach) * k * k * k;
                    let off = (after.volume - expected).abs();
                    eprintln!(
                        "{what}: the closed form off by {:.2e} of the bound ({:.2e} relative)",
                        off / (2.0 * tol.linear * before.area),
                        off / expected
                    );
                    assert!(
                        off <= 2.0 * tol.linear * before.area,
                        "{what}: volume {} against {expected}",
                        after.volume
                    );
                }
            }
        }
    }
}

/// A wall the blend comes out of again. A ball of radius 3 about
/// (8, 0, 4.8) sits on the slab's front edge: the edge enters it at
/// x = 5.6 and stays in it to the slab's end, but the blend's border on
/// the front face, one unit down, enters it at x = 6.92 and leaves it
/// again at x = 9.08, short of the end. **What is built is the blend cut
/// where it first meets the wall's surface going out from the edge; what
/// lies beyond is left as it is**: the slab keeps its sharp corner where
/// it comes out of the ball again. That is not the solid of the edge
/// blended first and the ball joined after, which rounds or cuts that
/// corner too, a sliver of blend beyond the ball: the two differ by
/// exactly that corner, 5.58e-3 for the fillet (the second review of
/// `check/blend-end-2`, 2026-12-08, with a ball that left 3.2e-6 and
/// 7.2e-5, which the bound of [`holds`], twice the tolerance times the
/// area, 4e-4, does not see; it is how `main` ends a blend in place too).
/// So this end is held to closed forms, to a hundredth of that bound: the
/// volume to the joined body less the integral over the blend's section
/// of how far the slab runs before the line first enters the ball
/// ([`taken`]); its difference to the body blended first to the integral
/// over the section of what lies past the line's second crossing, the
/// corner left, which is some thousand times the bound; and points in
/// that corner are inside the body, and outside the body blended first.
/// A fillet and a chamfer by two distances, at three scales, in both
/// frames.
#[test]
fn a_wall_the_blend_comes_out_of_again_ends_it_at_the_first_crossing() {
    for blend in [Blend::Round(1.0), Blend::Cut(0.8, 1.0)] {
        for k in SCALES {
            for (turned, f) in frames(k).iter().enumerate() {
                let what = format!("{blend:?}, scale {k}, frame {turned}");
                let tol = tolerance(k);
                let a = slab(f, k);
                let c = ball(f, k, [8.0, 0.0, 4.8], 3.0);
                // Half the chord of the ball on the line through (y, z),
                // squared.
                let under = |y: f64, z: f64| 9.0 - y * y - (z - 4.8) * (z - 4.8);
                let entered = |y: f64, z: f64| 8.0 - under(y, z).sqrt();
                let left = |y: f64, z: f64| (2.0 - under(y, z).sqrt()).max(0.0);
                let joined = boolean(&a, &c, BooleanOp::Union, &tol).unwrap().body;
                let made = match blended(&joined, &front(f, k)(&joined), blend, f, k) {
                    Ok(made) => made,
                    Err(error) => panic!("{what}: {error}"),
                };
                assert_eq!(check(&made.body, &tol), [], "{what}");
                let deep =
                    body_self_intersections(&made.body, &SelfCheckParams::new(tol.linear)).unwrap();
                assert_eq!(deep.certain_crossings, 0, "{what}: {deep:?}");
                let (before, after) = (mass(&joined), mass(&made.body));
                let fine = 0.01 * 2.0 * tol.linear * before.area;
                // The first crossing.
                let expected = before.volume - taken(blend, &entered) * k * k * k;
                let off = (after.volume - expected).abs();
                eprintln!(
                    "{what}: the closed form of the first crossing off by {:.2e} of the fine bound",
                    off / fine
                );
                assert!(
                    off <= fine,
                    "{what}: volume {} against {expected}",
                    after.volume
                );
                // Not the edge blended first: that takes the corner beyond
                // the ball as well.
                let alone = match blended(&a, &front(f, k)(&a), blend, f, k) {
                    Ok(alone) => alone,
                    Err(error) => panic!("{what}, blended first: {error}"),
                };
                let first = boolean(&alone.body, &c, BooleanOp::Union, &tol)
                    .unwrap()
                    .body;
                assert_eq!(check(&first, &tol), [], "{what}, blended first");
                let corner = taken(blend, &left) * k * k * k;
                assert!(
                    corner > 100.0 * fine,
                    "{what}: the corner left, {corner}, is not seen at {fine}"
                );
                let more = after.volume - mass(&first).volume;
                eprintln!(
                    "{what}: {more:.6e} more than blended first, the corner left {corner:.6e} ({:.2e} of the fine bound apart)",
                    (more - corner).abs() / fine
                );
                assert!(
                    (more - corner).abs() <= fine,
                    "{what}: {more} more than blended first, the corner left is {corner}"
                );
                // Points in the corner beyond the ball, between the edge
                // and where the blend would be.
                let points: Vec<Vec3> = [[9.9, 0.03, 2.4], [9.7, 0.02, 2.3], [9.95, 0.05, 2.45]]
                    .iter()
                    .map(|p| point(f, k, *p))
                    .collect();
                let kept = contains_points(&made.body, &points, &tol).unwrap();
                let gone = contains_points(&first, &points, &tol).unwrap();
                for ((p, here), there) in points.iter().zip(&kept).zip(&gone) {
                    assert_eq!(*here, Some(true), "{what}: at {p:?}");
                    assert_eq!(*there, Some(false), "{what}, blended first: at {p:?}");
                }
            }
        }
    }
}

/// The inside edge of the L, through (5, 2, 2).
fn inside(f: &Frame, k: f64) -> impl Fn(&Body) -> Vec<EdgeId> + '_ {
    move |body: &Body| vec![edge_near(body, point(f, k, [5.0, 2.0, 2.0]))]
}

/// A concave edge that runs out through an end face that is not flat at
/// both its ends: what a ball, and an upright rod, leave of the L. The
/// blend adds material up to that face.
#[test]
fn a_concave_edge_that_runs_out_through_a_round_end_face() {
    for blend in [
        Blend::Round(1.0),
        Blend::Cut(0.8, 0.5),
        Blend::Slant(0.8, 30.0),
    ] {
        let kind = match blend {
            Blend::Round(_) => "cylinder",
            Blend::Cut(..) | Blend::Slant(..) => "plane",
        };
        for k in SCALES {
            for (turned, f) in frames(k).iter().enumerate() {
                let a = ell(f, k);
                let ends = [
                    ("a ball's end faces", ball(f, k, [5.0, 2.5, 2.5], 4.2)),
                    ("a rod's end faces", rod(f, k, [5.0, 2.5, -1.0], 4.0, 8.0)),
                ];
                for (name, c) in ends {
                    holds(
                        &format!("{name}, {blend:?}, scale {k}, frame {turned}"),
                        f,
                        k,
                        (&a, &c, BooleanOp::Intersect),
                        &inside(f, k),
                        blend,
                        kind,
                        ([0.4, 1.6, 1.6], [2.4, 2.0, 2.0]),
                    );
                }
            }
        }
    }
}

/// The rim of an upright rod of radius 4 and height 3, and the base rim
/// of a cone of that radius 6 high, with a block joined that takes more
/// than half of it: what is left of the rim (an arc of 151 degrees) ends
/// at both ends in the block's flat wall, at a slant. **Built since
/// 2026-12-08**, in place behind the tools' refusal, where what is left of
/// the rim is one arc: its face is the torus (a fillet) or the cone (a
/// chamfer) its section sweeps about the axis (`rolling::exact`, the
/// rotation), not the spline within the tolerance of it that cost every
/// later step on the body. Held against the rim blended first (a whole
/// rim, the tools' since the first blend) and the block joined after
/// ([`holds`]: the two are the same solid here, each circle of the blend
/// crossing the wall's plane once at either end), and the rod's rim to a
/// closed form that owes nothing to any blend: the joined body less the
/// integral over the blend's section of the arc of the circle through
/// each of its points that lies clear of the wall, `rho (pi - 2 asin(1 /
/// rho))` ([`taken`], the section's `y` the distance in from the rod's
/// side). Where the rod's seam lies in what is left, the rim is two arcs
/// through the seam's vertex, a chain, which is refused still, in the
/// tools' words (owed: the two are one rotation).
#[test]
fn a_rim_that_runs_into_a_flat_wall_ends_in_it() {
    for blend in [
        Blend::Round(1.0),
        Blend::Cut(0.8, 0.5),
        Blend::Slant(0.8, 30.0),
    ] {
        let kind = match blend {
            Blend::Round(_) => "torus",
            Blend::Cut(..) | Blend::Slant(..) => "cone",
        };
        for k in SCALES {
            for (turned, f) in frames(k).iter().enumerate() {
                let tol = tolerance(k);
                // The rim at `level`: of the rod's top, of the cone's base.
                let rims: [(&str, Body, f64); 2] = [
                    ("a rod's rim", rod(f, k, [0.0, 0.0, 0.0], 4.0, 3.0), 3.0),
                    ("a cone's rim", spike(f, k, [0.0, 0.0, 0.0], 4.0, 6.0), 0.0),
                ];
                let mut built = 0;
                for (name, a, level) in rims {
                    // A wall across y = 1 and one across x = 1, with the
                    // corner of the grid of points about one end of the rim.
                    let walls = [
                        (
                            block(f, k, [-8.0, -8.0, -2.0], [8.0, 1.0, 5.0]),
                            [3.2, 0.4, level - 1.2],
                            [1.0, 1.4, 1.4],
                        ),
                        (
                            block(f, k, [-8.0, -8.0, -2.0], [1.0, 8.0, 5.0]),
                            [0.4, 3.2, level - 1.2],
                            [1.4, 1.0, 1.4],
                        ),
                    ];
                    for (wall, (c, about, size)) in walls.into_iter().enumerate() {
                        let what =
                            format!("{name}, wall {wall}, {blend:?}, scale {k}, frame {turned}");
                        let on_rim = move |p: [f64; 3]| {
                            (p[2] - level).abs() <= 1e-6
                                && ((p[0] * p[0] + p[1] * p[1]).sqrt() - 4.0).abs() <= 1e-6
                        };
                        let pick = |body: &Body| edges_where(body, f, k, &on_rim);
                        let joined = boolean(&a, &c, BooleanOp::Union, &tol).unwrap().body;
                        let rim = pick(&joined);
                        assert!(!rim.is_empty(), "{what}: no rim");
                        if rim.len() > 1 {
                            // Two arcs through the seam's vertex: a chain.
                            match blended(&joined, &rim, blend, f, k) {
                                Ok(_) => eprintln!("{what}: two arcs, built"),
                                Err(error) => {
                                    let said = error.to_string();
                                    eprintln!("{what}: two arcs, refused: {said}");
                                    assert!(
                                        said.contains("does not end cleanly"),
                                        "{what}: {said}"
                                    );
                                    continue;
                                }
                            }
                        }
                        built += 1;
                        holds(
                            &what,
                            f,
                            k,
                            (&a, &c, BooleanOp::Union),
                            &pick,
                            blend,
                            kind,
                            (about, size),
                        );
                        if level != 3.0 {
                            continue;
                        }
                        // The rod's rim: the closed form.
                        let made = match blended(&joined, &rim, blend, f, k) {
                            Ok(made) => made,
                            Err(error) => panic!("{what}: {error}"),
                        };
                        let clear = |y: f64, _z: f64| {
                            let rho = 4.0 - y;
                            rho * (std::f64::consts::PI - 2.0 * (1.0 / rho).pasin())
                        };
                        let (before, after) = (mass(&joined), mass(&made.body));
                        let expected = before.volume - taken(blend, &clear) * k * k * k;
                        let off = (after.volume - expected).abs();
                        eprintln!(
                            "{what}: the closed form off by {:.2e} of the bound ({:.2e} relative)",
                            off / (2.0 * tol.linear * before.area),
                            off / expected
                        );
                        assert!(
                            off <= 2.0 * tol.linear * before.area,
                            "{what}: volume {} against {expected}",
                            after.volume
                        );
                    }
                }
                assert!(
                    built >= 2,
                    "{blend:?}, scale {k}, frame {turned}: {built} rims of one arc"
                );
            }
        }
    }
}
