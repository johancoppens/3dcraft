//! Blends built with tools (a boolean of a tool per edge) that use a face
//! beside the edge up exactly: the blend's border on that face comes to
//! lie on its other edges, on the border of another blend of it, or on
//! the axis of the circle the edge runs round. Until 2026-12-13 each was
//! refused as just too large ("at exactly 4 mm the fillet's border would
//! pass through a corner of that face; 3.99993 mm fits"): the boolean
//! made the body, and the check of what a blend is refused it, since the
//! blend face met what lay beyond the face it used up, or the face was no
//! more (`blend::finish`, `docs/design/blends.md` › *Faces the tools use
//! up exactly*). Now the face goes, as the faces a blend built in place
//! uses up do (`blend_used_up.rs`).
//!
//! Every volume is worked out by hand: a prism's from its section, a
//! ring's round an axis by Pappus. At three scales, on the world frame,
//! on a tilted one away from the origin and on a tilted one far from it;
//! one ulp either side of the exact size builds it, a size ten
//! tolerances under it builds as it did before, and one two tolerances
//! over it is still refused as too large.

// Test code: a failure in a helper is a failed test.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod boolean_common;
mod common;

use boolean_common::{SCALES, assert_close, mass, tolerance};
use craft3d_geom::Surface;
use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::{BooleanOp, boolean};
use craft3d_kernel::chamfer::{ChamferEdge, ChamferFace, ChamferSize, chamfer};
use craft3d_kernel::fillet::{FilletEdge, FilletFace, FilletResult, fillet};
use craft3d_kernel::primitives;
use craft3d_math::{Frame, Vec3};
use craft3d_tess::{SelfCheckParams, TessParams, body_self_intersections, tessellate_body};
use craft3d_topo::{Body, EdgeId, FaceId, check};
use std::f64::consts::PI;

/// The frames every case is built on: the world, a tilted one away from
/// the origin, and a tilted one far from it.
fn frames(k: f64) -> Vec<Frame> {
    let mut out = common::frames(k);
    out.push(
        Frame::new(
            Vec3::new(1000.0 * k, -700.0 * k, 300.0 * k),
            Vec3::new(-2.0, 1.0, 4.0),
            Vec3::new(0.3, 1.0, 0.0),
        )
        .unwrap(),
    );
    out
}

/// The edge whose middle is nearest `middle` (in `frame`, at scale 1).
fn edge_at(body: &Body, frame: &Frame, k: f64, middle: [f64; 3]) -> EdgeId {
    let target = frame.point(middle[0] * k, middle[1] * k, middle[2] * k);
    let (index, off) = body
        .edges
        .iter()
        .enumerate()
        .map(|(i, e)| {
            (
                i,
                e.curve.eval(0.5 * (e.range.0 + e.range.1)).distance(target),
            )
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap();
    assert!(off < 1e-6 * k, "no edge at {middle:?}");
    EdgeId(index as u32)
}

/// The circle of a rod in `frame` at the height `z` (at scale 1).
fn rim_at(body: &Body, frame: &Frame, k: f64, z: f64) -> EdgeId {
    let found: Vec<usize> = (0..body.edges.len())
        .filter(|i| {
            let e = &body.edges[*i];
            e.curve.kind() == "circle"
                && (frame.local(e.curve.eval(e.range.0)).2 - z * k).abs() < 1e-6 * k
        })
        .collect();
    assert_eq!(found.len(), 1, "no one rim at {z}");
    EdgeId(found[0] as u32)
}

/// The faces that use `edge`, in ascending order.
fn faces_of(body: &Body, edge: EdgeId) -> Vec<FaceId> {
    (0..body.faces.len())
        .map(|i| FaceId(i as u32))
        .filter(|f| {
            body.face(*f)
                .unwrap()
                .loops
                .iter()
                .flat_map(|l| &body.loop_(*l).unwrap().coedges)
                .any(|c| c.edge == edge)
        })
        .collect()
}

/// The face two edges share.
fn shared(body: &Body, a: EdgeId, b: EdgeId) -> FaceId {
    let of_b = faces_of(body, b);
    let both: Vec<FaceId> = faces_of(body, a)
        .into_iter()
        .filter(|f| of_b.contains(f))
        .collect();
    assert_eq!(both.len(), 1);
    both[0]
}

/// The face of `edge` other than `face`.
fn across(body: &Body, edge: EdgeId, face: FaceId) -> FaceId {
    let faces = faces_of(body, edge);
    assert_eq!(faces.len(), 2);
    if faces[0] == face { faces[1] } else { faces[0] }
}

/// The face of `edge` on a cylinder (a rod's side).
fn side_of(body: &Body, edge: EdgeId) -> FaceId {
    let sides: Vec<FaceId> = faces_of(body, edge)
        .into_iter()
        .filter(|f| matches!(body.face(*f).unwrap().surface, Surface::Cylinder(_)))
        .collect();
    assert_eq!(sides.len(), 1);
    sides[0]
}

/// Whether two faces of `body` share an edge.
fn neighbours(body: &Body, a: FaceId, b: FaceId) -> bool {
    (0..body.edges.len()).any(|i| {
        let users = faces_of(body, EdgeId(i as u32));
        users.contains(&a) && users.contains(&b)
    })
}

/// What a document asks of a body before it hands it on: valid, meshed
/// watertight with the volume it encloses, and clear of itself on the
/// mesh of the self-check.
fn sound(body: &Body, k: f64, what: &str) {
    let tol = tolerance(k);
    assert_eq!(check(body, &tol), [], "{what}");
    let exact = mass(body);
    for chord in [0.05, 0.005] {
        let params = TessParams {
            chordal_tolerance: chord * k,
            ..TessParams::default()
        };
        let mesh = tessellate_body(body, &params).unwrap_or_else(|e| panic!("{what}: {e}"));
        let welded = mesh.weld().unwrap_or_else(|e| panic!("{what}: {e:?}"));
        assert!(welded.is_closed(), "{what}: the mesh is not watertight");
        assert!(
            (welded.volume() - exact.volume).abs() <= exact.area * chord * k,
            "{what}: mesh volume {} against {}",
            welded.volume(),
            exact.volume
        );
    }
    let found = body_self_intersections(body, &SelfCheckParams::new(tol.linear))
        .unwrap_or_else(|e| panic!("{what}: the self-check cannot mesh it: {e}"));
    assert!(
        found.crossings.is_empty() && found.certain_crossings == 0,
        "{what}: {} crossings",
        found.crossings.len()
    );
}

/// The volume at scale 1, held at scale `k`.
#[track_caller]
fn assert_volume(body: &Body, volume: f64, k: f64, what: &str) {
    assert_close(
        mass(body).volume,
        volume * k * k * k,
        &format!("{what}: volume"),
    );
}

/// The faces a fillet kept, by the faces of the body given they are made of.
fn kept_fillet(faces: &[FilletFace]) -> Vec<FaceId> {
    faces
        .iter()
        .filter_map(|f| match f {
            FilletFace::Kept(from) => Some(from.clone()),
            _ => None,
        })
        .flatten()
        .collect()
}

/// The faces a chamfer kept, by the faces of the body given they are made
/// of.
fn kept_chamfer(faces: &[ChamferFace]) -> Vec<FaceId> {
    faces
        .iter()
        .filter_map(|f| match f {
            ChamferFace::Kept(from) => Some(from.clone()),
            _ => None,
        })
        .flatten()
        .collect()
}

/// The faces of a result that are blends, in ascending order.
fn fillet_faces(faces: &[FilletFace]) -> Vec<FaceId> {
    (0..faces.len())
        .filter(|i| matches!(faces[*i], FilletFace::Fillet(_)))
        .map(|i| FaceId(i as u32))
        .collect()
}

/// The face of a result kept from `face` of the body given.
fn kept_as(faces: &[FilletFace], face: FaceId) -> FaceId {
    let found: Vec<usize> = (0..faces.len())
        .filter(|i| matches!(&faces[*i], FilletFace::Kept(from) if from.contains(&face)))
        .collect();
    assert_eq!(found.len(), 1);
    FaceId(found[0] as u32)
}

/// What a fillet of radius `r` takes from a convex rim of radius `rim`
/// between a face square to the axis and the cylinder of the rim, by
/// Pappus: the spandrel `(1 − π/4) r²` between the rim's corner and the
/// quarter circle, whose centroid lies `r (10 − 3π) / (12 − 3π)` in from
/// the corner along both faces, turned round the axis.
fn ring(rim: f64, r: f64) -> f64 {
    let centroid = rim - r * (10.0 - 3.0 * PI) / (12.0 - 3.0 * PI);
    2.0 * PI * centroid * (1.0 - PI / 4.0) * r * r
}

/// What a chamfer of `radial` across the end and `axial` along the side
/// takes from a convex rim of radius `rim`: the triangle of those legs,
/// whose centroid lies a third of `radial` in from the rim, turned round
/// the axis.
fn cone_ring(rim: f64, radial: f64, axial: f64) -> f64 {
    2.0 * PI * (rim - radial / 3.0) * radial * axial / 2.0
}

/// A size refused as too large: a fillet's radius or a chamfer's
/// distance, with what fits no more than what was asked.
#[track_caller]
fn too_large(result: Result<Body, KernelError>, asked: f64, what: &str) {
    match result {
        Err(KernelError::FilletTooLarge {
            radius, largest, ..
        }) => {
            assert_close(radius, asked, what);
            assert!(largest <= asked, "{what}: {largest} said to fit");
        }
        Err(KernelError::ChamferTooLarge {
            distance, largest, ..
        }) => {
            assert_close(distance, asked, what);
            assert!(largest <= asked, "{what}: {largest} said to fit");
        }
        Err(other) => {
            let text = other.to_string();
            assert!(text.contains("too large"), "{what}: {text}");
        }
        Ok(_) => panic!("{what}: built"),
    }
}

/// A size one tolerance past a point on the axis, which is on it to the
/// tolerance (the kernel's test for a cut's foot or a ball's centre on
/// the axis, and for a border drawn into a point there): built, valid and
/// as large as at the size on the axis (`volume` at scale 1) to within
/// the tolerance over its area, or refused as too large; never other.
#[track_caller]
fn on_axis_or_too_large(
    result: Result<Body, KernelError>,
    asked: f64,
    volume: f64,
    k: f64,
    what: &str,
) {
    let tol = tolerance(k);
    match result {
        Ok(body) => {
            assert_eq!(check(&body, &tol), [], "{what}");
            let m = mass(&body);
            let off = (m.volume - volume * k * k * k).abs();
            assert!(off <= m.area * tol.linear, "{what}: off by {off:e}");
        }
        other => too_large(other, asked, what),
    }
}

/// The sizes a case is tried at about the exact size `exact` (at scale
/// `k`, tolerance `tol`): one ulp under and over it, which are it within
/// the tolerance and build to its closed form; ten tolerances under it,
/// which built before; and two tolerances over it, still too large.
fn guards(exact: f64, tol: f64) -> ([f64; 2], f64, f64) {
    (
        [exact.next_down(), exact.next_up()],
        exact - 10.0 * tol,
        exact + 2.0 * tol,
    )
}

/// A block 10 × 8 × 4 with a hole of radius 1 through it along its
/// length, its axis 6 in from the front and 2 up (so that each end face
/// has two loops and the edges along the top are built with tools); the
/// top front edge rounded with the block's height uses up the front: the
/// round meets the bottom along the front's bottom edge. What goes is the
/// spandrel `(1 − π/4) 4²` along the 10 of the block: the volume is
/// `320 − 10π − 160 (1 − π/4) = 160 + 30π`. Chamfered by the height on
/// both faces the front goes too, and the triangle of 4 by 4 along the
/// length: `320 − 10π − 80`.
#[test]
fn a_face_beside_a_straight_edge_used_up_by_its_round_or_chamfer() {
    for k in SCALES {
        let tol = tolerance(k);
        for (index, frame) in frames(k).iter().enumerate() {
            let at = Frame::new(frame.origin(), frame.z(), frame.x()).unwrap();
            let solid = primitives::block(&at, 10.0 * k, 8.0 * k, 4.0 * k).unwrap();
            let bore = Frame::new(frame.point(-k, 6.0 * k, 2.0 * k), frame.x(), frame.y()).unwrap();
            let hole = primitives::cylinder(&bore, k, 12.0 * k).unwrap();
            let body = boolean(&solid, &hole, BooleanOp::Subtract, &tol)
                .unwrap()
                .body;
            let edge = edge_at(&body, frame, k, [5.0, 0.0, 4.0]);
            let below = edge_at(&body, frame, k, [5.0, 0.0, 0.0]);
            let front = shared(&body, edge, below);
            let bottom = across(&body, below, front);
            let left = 320.0 - 10.0 * PI;
            let rounded = |r: f64| left - 10.0 * (1.0 - PI / 4.0) * r * r;
            let exact = 4.0 * k;
            let (ulps, under, over) = guards(exact, tol.linear);
            for r in [exact, ulps[0], ulps[1]] {
                let what = format!("rounded {r} at scale {k}, frame {index}");
                let made = fillet(&body, &[FilletEdge { edge, radius: r }], &tol)
                    .unwrap_or_else(|e| panic!("{what}: {e}"));
                sound(&made.body, k, &what);
                assert_volume(&made.body, rounded(4.0), k, &what);
                assert!(
                    !kept_fillet(&made.faces).contains(&front),
                    "{what}: the front is left"
                );
                let [round] = fillet_faces(&made.faces)[..] else {
                    panic!("{what}: not one round");
                };
                let floor = kept_as(&made.faces, bottom);
                assert!(neighbours(&made.body, round, floor), "{what}");
                assert_eq!(made.body.faces.len(), 7, "{what}");
            }
            let what = format!("rounded just under at scale {k}, frame {index}");
            let made = fillet(
                &body,
                &[FilletEdge {
                    edge,
                    radius: under,
                }],
                &tol,
            )
            .unwrap_or_else(|e| panic!("{what}: {e}"));
            assert_eq!(check(&made.body, &tol), [], "{what}");
            assert_volume(&made.body, rounded(under / k), k, &what);
            let what = format!("rounded just over at scale {k}, frame {index}");
            too_large(
                fillet(&body, &[FilletEdge { edge, radius: over }], &tol).map(|m| m.body),
                over,
                &what,
            );
            // The chamfer: the distances on both faces alike.
            let cut = |d: f64| ChamferEdge {
                edge,
                first: front,
                size: ChamferSize::Distances {
                    first: d,
                    second: d,
                },
            };
            for d in [exact, ulps[0], ulps[1]] {
                let what = format!("chamfered {d} at scale {k}, frame {index}");
                let made =
                    chamfer(&body, &[cut(d)], &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
                sound(&made.body, k, &what);
                assert_volume(&made.body, left - 80.0, k, &what);
                assert!(
                    !kept_chamfer(&made.faces).contains(&front),
                    "{what}: the front is left"
                );
                assert_eq!(made.body.faces.len(), 7, "{what}");
            }
            let what = format!("chamfered just under at scale {k}, frame {index}");
            let made =
                chamfer(&body, &[cut(under)], &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
            assert_eq!(check(&made.body, &tol), [], "{what}");
            let d = under / k;
            assert_volume(&made.body, left - 10.0 * d * d / 2.0, k, &what);
            let what = format!("chamfered just over at scale {k}, frame {index}");
            too_large(
                chamfer(&body, &[cut(over)], &tol).map(|m| m.body),
                over,
                &what,
            );
        }
    }
}

/// A rod of radius 5 and height 2 whose top rim is rounded with its
/// height (a ring torus: the ball's centre 3 from the axis): the round
/// uses up the side and meets the base along its rim, square. Three faces
/// are left: the base, what is left of the top, and the round. Chamfered
/// by 2 on both faces the side goes too, and a cone meets the base.
#[test]
fn a_rods_side_used_up_by_the_round_or_chamfer_of_its_top_rim() {
    let (radius, height) = (5.0, 2.0);
    let whole = PI * radius * radius * height;
    for k in SCALES {
        let tol = tolerance(k);
        for (index, frame) in frames(k).iter().enumerate() {
            let body = primitives::cylinder(frame, radius * k, height * k).unwrap();
            let edge = rim_at(&body, frame, k, height);
            let side = side_of(&body, edge);
            let exact = height * k;
            let (ulps, under, over) = guards(exact, tol.linear);
            for r in [exact, ulps[0], ulps[1]] {
                let what = format!("rounded {r} at scale {k}, frame {index}");
                let made = fillet(&body, &[FilletEdge { edge, radius: r }], &tol)
                    .unwrap_or_else(|e| panic!("{what}: {e}"));
                sound(&made.body, k, &what);
                assert_volume(&made.body, whole - ring(radius, height), k, &what);
                assert!(
                    !kept_fillet(&made.faces).contains(&side),
                    "{what}: the side is left"
                );
                assert_eq!(made.body.faces.len(), 3, "{what}");
            }
            let what = format!("rounded just under at scale {k}, frame {index}");
            let made = fillet(
                &body,
                &[FilletEdge {
                    edge,
                    radius: under,
                }],
                &tol,
            )
            .unwrap_or_else(|e| panic!("{what}: {e}"));
            assert_eq!(check(&made.body, &tol), [], "{what}");
            assert_volume(&made.body, whole - ring(radius, under / k), k, &what);
            let what = format!("rounded just over at scale {k}, frame {index}");
            too_large(
                fillet(&body, &[FilletEdge { edge, radius: over }], &tol).map(|m| m.body),
                over,
                &what,
            );
            let cut = |d: f64| ChamferEdge {
                edge,
                first: side,
                size: ChamferSize::Distances {
                    first: d,
                    second: d,
                },
            };
            for d in [exact, ulps[0], ulps[1]] {
                let what = format!("chamfered {d} at scale {k}, frame {index}");
                let made =
                    chamfer(&body, &[cut(d)], &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
                sound(&made.body, k, &what);
                let taken = cone_ring(radius, height, height);
                assert_volume(&made.body, whole - taken, k, &what);
                assert!(
                    !kept_chamfer(&made.faces).contains(&side),
                    "{what}: the side is left"
                );
                assert_eq!(made.body.faces.len(), 3, "{what}");
            }
            let what = format!("chamfered just under at scale {k}, frame {index}");
            let made =
                chamfer(&body, &[cut(under)], &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
            assert_eq!(check(&made.body, &tol), [], "{what}");
            let d = under / k;
            assert_volume(&made.body, whole - cone_ring(radius, d, d), k, &what);
            let what = format!("chamfered just over at scale {k}, frame {index}");
            too_large(
                chamfer(&body, &[cut(over)], &tol).map(|m| m.body),
                over,
                &what,
            );
        }
    }
}

/// The block of the first case with the front's top and bottom edges
/// rounded with half its height: the two rounds lie on one cylinder (its
/// axis 2 in from the front, 2 up) and are one face of it, the front used
/// up between them; what goes is two spandrels `(1 − π/4) 2²` along the
/// 10 of the block: `320 − 10π − 80 (1 − π/4) = 240 + 10π`. Both edges
/// chamfered by 2 on both faces use the front up too, the two chamfers
/// meeting in its middle: `320 − 10π − 40`.
#[test]
fn a_front_used_up_by_two_rounds_on_one_cylinder_or_two_chamfers() {
    for k in SCALES {
        let tol = tolerance(k);
        for (index, frame) in frames(k).iter().enumerate() {
            let at = Frame::new(frame.origin(), frame.z(), frame.x()).unwrap();
            let solid = primitives::block(&at, 10.0 * k, 8.0 * k, 4.0 * k).unwrap();
            let bore = Frame::new(frame.point(-k, 6.0 * k, 2.0 * k), frame.x(), frame.y()).unwrap();
            let hole = primitives::cylinder(&bore, k, 12.0 * k).unwrap();
            let body = boolean(&solid, &hole, BooleanOp::Subtract, &tol)
                .unwrap()
                .body;
            let top = edge_at(&body, frame, k, [5.0, 0.0, 4.0]);
            let base = edge_at(&body, frame, k, [5.0, 0.0, 0.0]);
            let front = shared(&body, top, base);
            let left = 320.0 - 10.0 * PI;
            let exact = 2.0 * k;
            let (ulps, under, over) = guards(exact, tol.linear);
            let rounds = |a: f64, b: f64| {
                [
                    FilletEdge {
                        edge: top,
                        radius: a,
                    },
                    FilletEdge {
                        edge: base,
                        radius: b,
                    },
                ]
            };
            for (a, b) in [(exact, exact), (ulps[0], ulps[1]), (ulps[1], ulps[0])] {
                let what = format!("rounded {a} and {b} at scale {k}, frame {index}");
                let made =
                    fillet(&body, &rounds(a, b), &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
                sound(&made.body, k, &what);
                assert_volume(&made.body, 240.0 + 10.0 * PI, k, &what);
                assert!(
                    !kept_fillet(&made.faces).contains(&front),
                    "{what}: the front is left"
                );
                let rounds = fillet_faces(&made.faces);
                match rounds[..] {
                    [one] => assert_eq!(
                        made.faces[one.0 as usize],
                        FilletFace::Fillet(vec![0, 1]),
                        "{what}"
                    ),
                    [one, other] => assert!(neighbours(&made.body, one, other), "{what}"),
                    _ => panic!("{what}: rounds {rounds:?}"),
                }
            }
            let what = format!("rounded just under at scale {k}, frame {index}");
            let made = fillet(&body, &rounds(under, under), &tol)
                .unwrap_or_else(|e| panic!("{what}: {e}"));
            assert_eq!(check(&made.body, &tol), [], "{what}");
            let r = under / k;
            assert_volume(
                &made.body,
                left - 2.0 * 10.0 * (1.0 - PI / 4.0) * r * r,
                k,
                &what,
            );
            let what = format!("rounded just over at scale {k}, frame {index}");
            too_large(
                fillet(&body, &rounds(over, over), &tol).map(|m| m.body),
                over,
                &what,
            );
            let cuts = |d: f64| {
                [top, base].map(|edge| ChamferEdge {
                    edge,
                    first: front,
                    size: ChamferSize::Distances {
                        first: d,
                        second: d,
                    },
                })
            };
            for d in [exact, ulps[0], ulps[1]] {
                let what = format!("chamfered {d} at scale {k}, frame {index}");
                let made = chamfer(&body, &cuts(d), &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
                sound(&made.body, k, &what);
                assert_volume(&made.body, left - 40.0, k, &what);
                assert!(
                    !kept_chamfer(&made.faces).contains(&front),
                    "{what}: the front is left"
                );
            }
            let what = format!("chamfered just under at scale {k}, frame {index}");
            let made = chamfer(&body, &cuts(under), &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
            assert_eq!(check(&made.body, &tol), [], "{what}");
            let d = under / k;
            assert_volume(&made.body, left - 10.0 * d * d, k, &what);
            let what = format!("chamfered just over at scale {k}, frame {index}");
            too_large(
                chamfer(&body, &cuts(over), &tol).map(|m| m.body),
                over,
                &what,
            );
        }
    }
}

/// A block 2.5 × 7.5 × 7.5, two edges of its bottom that meet at a corner
/// rounded with 2.5, the bottom's width: the round along the long edge
/// uses the bottom up (random designs 20800918 and 20803358, refused as
/// just too large), and the round along the short edge, which has the
/// bottom too, ends in it where the bottom was. What goes is the union of
/// the two spandrels: `(1 − π/4) r²` along 7.5 and along 2.5, less what
/// they share at the corner, `∫ w(z)² dz = r³ (5/3 − π/2)` (`w` the
/// spandrel's width at the height `z`). Chamfered by 2.5 on both faces,
/// the triangles `d²/2` along both, less `d³/3`.
#[test]
fn two_blends_at_a_corner_the_one_using_up_a_face_of_both() {
    let whole = 2.5 * 7.5 * 7.5;
    let rounded = |r: f64| (1.0 - PI / 4.0) * r * r * 10.0 - r * r * r * (5.0 / 3.0 - PI / 2.0);
    let cut = |d: f64| d * d / 2.0 * 10.0 - d * d * d / 3.0;
    for k in SCALES {
        let tol = tolerance(k);
        for (index, frame) in frames(k).iter().enumerate() {
            let at = Frame::new(frame.origin(), frame.z(), frame.x()).unwrap();
            let body = primitives::block(&at, 2.5 * k, 7.5 * k, 7.5 * k).unwrap();
            let long = edge_at(&body, frame, k, [0.0, 3.75, 0.0]);
            let short = edge_at(&body, frame, k, [1.25, 7.5, 0.0]);
            let bottom = shared(&body, long, short);
            let exact = 2.5 * k;
            let (ulps, under, over) = guards(exact, tol.linear);
            let rounds = |r: f64| [long, short].map(|edge| FilletEdge { edge, radius: r });
            for r in [exact, ulps[0], ulps[1]] {
                let what = format!("rounded {r} at scale {k}, frame {index}");
                let made =
                    fillet(&body, &rounds(r), &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
                sound(&made.body, k, &what);
                assert_volume(&made.body, whole - rounded(2.5), k, &what);
                assert!(
                    !kept_fillet(&made.faces).contains(&bottom),
                    "{what}: the bottom is left"
                );
                let [one, other] = fillet_faces(&made.faces)[..] else {
                    panic!("{what}: not two rounds");
                };
                assert!(neighbours(&made.body, one, other), "{what}");
            }
            let what = format!("rounded just under at scale {k}, frame {index}");
            let made =
                fillet(&body, &rounds(under), &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
            assert_eq!(check(&made.body, &tol), [], "{what}");
            assert_volume(&made.body, whole - rounded(under / k), k, &what);
            let what = format!("rounded just over at scale {k}, frame {index}");
            too_large(
                fillet(&body, &rounds(over), &tol).map(|m| m.body),
                over,
                &what,
            );
            let cuts = |d: f64| {
                [long, short].map(|edge| ChamferEdge {
                    edge,
                    first: bottom,
                    size: ChamferSize::Distances {
                        first: d,
                        second: d,
                    },
                })
            };
            for d in [exact, ulps[0], ulps[1]] {
                let what = format!("chamfered {d} at scale {k}, frame {index}");
                let made = chamfer(&body, &cuts(d), &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
                sound(&made.body, k, &what);
                assert_volume(&made.body, whole - cut(2.5), k, &what);
                assert!(
                    !kept_chamfer(&made.faces).contains(&bottom),
                    "{what}: the bottom is left"
                );
            }
            let what = format!("chamfered just under at scale {k}, frame {index}");
            let made = chamfer(&body, &cuts(under), &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
            assert_eq!(check(&made.body, &tol), [], "{what}");
            assert_volume(&made.body, whole - cut(under / k), k, &what);
            let what = format!("chamfered just over at scale {k}, frame {index}");
            too_large(
                chamfer(&body, &cuts(over), &tol).map(|m| m.body),
                over,
                &what,
            );
        }
    }
}

/// The two rounds of a result, each of one edge, that share an edge (four
/// faces left of a rod, `faces` of them in all); or, where they lie on
/// one surface (two rims of a rod rounded with half its height: one
/// torus), the one face the two became, one face fewer.
#[track_caller]
fn two_rounds(made: &FilletResult, what: &str) {
    let rounds = fillet_faces(&made.faces);
    match rounds[..] {
        [one, other] => {
            assert!(neighbours(&made.body, one, other), "{what}");
            assert_eq!(made.body.faces.len(), 4, "{what}");
        }
        [one] => {
            assert_eq!(
                made.faces[one.0 as usize],
                FilletFace::Fillet(vec![0, 1]),
                "{what}"
            );
            assert_eq!(made.body.faces.len(), 3, "{what}");
        }
        _ => panic!("{what}: rounds {rounds:?}"),
    }
}

/// A rod of radius 6 and height 4, both rims rounded so that the two
/// rounds meet on the side, which they use up: 2 and 2 (one torus, the
/// rounds one face of it), and 1.5 at the top with 2.5 at the base (the
/// balls touch the side at one height, 2.5 up; ring tori, the balls'
/// centres off the axis by more than their radii; the two rounds share an
/// edge, and four faces are left). Both rims chamfered by 2 on both faces
/// use up the side as well.
#[test]
fn a_rods_side_used_up_by_two_rounds_or_chamfers_that_meet_on_it() {
    let (radius, height) = (6.0, 4.0);
    let whole = PI * radius * radius * height;
    for k in SCALES {
        let tol = tolerance(k);
        for (index, frame) in frames(k).iter().enumerate() {
            let body = primitives::cylinder(frame, radius * k, height * k).unwrap();
            let top = rim_at(&body, frame, k, height);
            let base = rim_at(&body, frame, k, 0.0);
            let side = side_of(&body, top);
            let rounds = |a: f64, b: f64| {
                [
                    FilletEdge {
                        edge: top,
                        radius: a,
                    },
                    FilletEdge {
                        edge: base,
                        radius: b,
                    },
                ]
            };
            let exact = 2.0 * k;
            let (ulps, under, over) = guards(exact, tol.linear);
            for (a, b) in [
                (exact, exact),
                (ulps[0], ulps[1]),
                (ulps[1], ulps[0]),
                (1.5 * k, 2.5 * k),
            ] {
                let what = format!("rounded {a} and {b} at scale {k}, frame {index}");
                let made =
                    fillet(&body, &rounds(a, b), &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
                sound(&made.body, k, &what);
                let taken = ring(radius, a / k) + ring(radius, b / k);
                assert_volume(&made.body, whole - taken, k, &what);
                assert!(
                    !kept_fillet(&made.faces).contains(&side),
                    "{what}: the side is left"
                );
                two_rounds(&made, &what);
            }
            let what = format!("rounded just under at scale {k}, frame {index}");
            let made = fillet(&body, &rounds(under, under), &tol)
                .unwrap_or_else(|e| panic!("{what}: {e}"));
            assert_eq!(check(&made.body, &tol), [], "{what}");
            assert_volume(&made.body, whole - 2.0 * ring(radius, under / k), k, &what);
            let what = format!("rounded just over at scale {k}, frame {index}");
            too_large(
                fillet(&body, &rounds(over, over), &tol).map(|m| m.body),
                over,
                &what,
            );
            let cuts = |d: f64| {
                [top, base].map(|edge| ChamferEdge {
                    edge,
                    first: side,
                    size: ChamferSize::Distances {
                        first: d,
                        second: d,
                    },
                })
            };
            for d in [exact, ulps[0], ulps[1]] {
                let what = format!("chamfered {d} at scale {k}, frame {index}");
                let made = chamfer(&body, &cuts(d), &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
                sound(&made.body, k, &what);
                let taken = 2.0 * cone_ring(radius, 2.0, 2.0);
                assert_volume(&made.body, whole - taken, k, &what);
                assert!(
                    !kept_chamfer(&made.faces).contains(&side),
                    "{what}: the side is left"
                );
                assert_eq!(made.body.faces.len(), 4, "{what}");
            }
            let what = format!("chamfered just under at scale {k}, frame {index}");
            let made = chamfer(&body, &cuts(under), &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
            assert_eq!(check(&made.body, &tol), [], "{what}");
            let d = under / k;
            assert_volume(&made.body, whole - 2.0 * cone_ring(radius, d, d), k, &what);
            let what = format!("chamfered just over at scale {k}, frame {index}");
            too_large(
                chamfer(&body, &cuts(over), &tol).map(|m| m.body),
                over,
                &what,
            );
        }
    }
}

/// A rod of radius 2 and height 5 whose top rim is chamfered by its
/// radius on both faces: the cut across the top reaches the axis, the top
/// is used up into the apex of the cone, and the rod ends in a cone of
/// height 2 (`12π + 8π/3`). Rounded with its radius the top is used up
/// into the point where the ball touches it, and the rod ends in a half
/// ball (`12π + 16π/3`; random designs 20814295 and 20852608, which were
/// refused as too large).
#[test]
fn a_rods_top_used_up_into_a_point_on_its_axis() {
    let (radius, height) = (2.0, 5.0);
    let whole = PI * radius * radius * height;
    for k in SCALES {
        let tol = tolerance(k);
        for (index, frame) in frames(k).iter().enumerate() {
            let body = primitives::cylinder(frame, radius * k, height * k).unwrap();
            let edge = rim_at(&body, frame, k, height);
            let side = side_of(&body, edge);
            let end = across(&body, edge, side);
            let exact = radius * k;
            let (ulps, under, over) = guards(exact, tol.linear);
            let cut = |d: f64| ChamferEdge {
                edge,
                first: end,
                size: ChamferSize::Distances {
                    first: d,
                    second: d,
                },
            };
            for d in [exact, ulps[0], ulps[1]] {
                let what = format!("chamfered {d} at scale {k}, frame {index}");
                let made =
                    chamfer(&body, &[cut(d)], &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
                sound(&made.body, k, &what);
                assert_volume(&made.body, 12.0 * PI + 8.0 * PI / 3.0, k, &what);
                assert!(
                    !kept_chamfer(&made.faces).contains(&end),
                    "{what}: the top is left"
                );
                assert_eq!(made.body.faces.len(), 3, "{what}");
            }
            let what = format!("chamfered just under at scale {k}, frame {index}");
            let made =
                chamfer(&body, &[cut(under)], &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
            assert_eq!(check(&made.body, &tol), [], "{what}");
            let d = under / k;
            assert_volume(&made.body, whole - cone_ring(radius, d, d), k, &what);
            let what = format!("chamfered just over at scale {k}, frame {index}");
            too_large(
                chamfer(&body, &[cut(over)], &tol).map(|m| m.body),
                over,
                &what,
            );
            // One tolerance past the axis: on it, to the tolerance.
            let what = format!("chamfered one tolerance over at scale {k}, frame {index}");
            let d = exact + tol.linear;
            on_axis_or_too_large(
                chamfer(&body, &[cut(d)], &tol).map(|m| m.body),
                d,
                12.0 * PI + 8.0 * PI / 3.0,
                k,
                &what,
            );
            // The half ball.
            let what = format!("rounded {exact} at scale {k}, frame {index}");
            let made = fillet(
                &body,
                &[FilletEdge {
                    edge,
                    radius: exact,
                }],
                &tol,
            )
            .unwrap_or_else(|e| panic!("{what}: {e}"));
            sound(&made.body, k, &what);
            assert_volume(&made.body, 12.0 * PI + 16.0 * PI / 3.0, k, &what);
            assert!(
                !kept_fillet(&made.faces).contains(&end),
                "{what}: the top is left"
            );
            assert_eq!(made.body.faces.len(), 3, "{what}");
            // Past the axis: two tolerances over the rod's radius the
            // ball's centre lies past the axis by more than the tolerance,
            // and the round is too large, with the rod's radius as what
            // fits; one tolerance over it is on the axis to the tolerance.
            let round = |r: f64| fillet(&body, &[FilletEdge { edge, radius: r }], &tol);
            let what = format!("rounded just over at scale {k}, frame {index}");
            match round(over) {
                Err(KernelError::FilletTooLarge { largest, .. }) => {
                    assert_close(largest, exact, &what);
                }
                other => panic!("{what}: expected too large, got {other:?}"),
            }
            let what = format!("rounded one tolerance over at scale {k}, frame {index}");
            let r = exact + tol.linear;
            on_axis_or_too_large(
                round(r).map(|m| m.body),
                r,
                12.0 * PI + 16.0 * PI / 3.0,
                k,
                &what,
            );
            // Both rims: a capsule, the side 1 long between two half balls
            // (`4π + 32π/3`; random designs 20857375 and 20831234).
            let base = rim_at(&body, frame, k, 0.0);
            let bottom = across(&body, base, side);
            let what = format!("both rims rounded {exact} at scale {k}, frame {index}");
            let rims = [edge, base].map(|edge| FilletEdge {
                edge,
                radius: exact,
            });
            let made = fillet(&body, &rims, &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
            sound(&made.body, k, &what);
            assert_volume(&made.body, 4.0 * PI + 32.0 * PI / 3.0, k, &what);
            let kept = kept_fillet(&made.faces);
            assert!(
                !kept.contains(&end) && !kept.contains(&bottom),
                "{what}: an end is left"
            );
            assert_eq!(made.body.faces.len(), 3, "{what}");
        }
    }
}

/// The volume at scale 1, held at scale `k` to the tolerance the body is
/// built to: within its area times the linear tolerance. The D-rod's
/// blends are cut by a plane through the axis, the round's ball through
/// its pole, and at 1e-3 on the world frame the half dome comes within
/// 5.2e-9 of its closed form, relative, where the area times the
/// tolerance allows about 1e-6 (the review's oracle held these bodies to
/// twice that).
fn to_the_tolerance(body: &Body, volume: f64, k: f64, what: &str) {
    let found = mass(body);
    let off = (found.volume - volume * k * k * k).abs();
    let allowed = found.area * tolerance(k).linear;
    assert!(
        off <= allowed,
        "{what}: volume {} is {off} from {}, past {allowed}",
        found.volume,
        volume * k * k * k
    );
}

/// A rod of radius 5 and height 6 cut by a plane parallel to its axis,
/// `a` from it, and only the part on the far side kept (x ≤ −a, in the
/// rod's frame): its top a segment of the disc. The top rim, an arc,
/// chamfered by 5 across the top and 2 down the side, or rounded with 5:
/// at 5 the border on the top is drawn into the point of the axis level
/// with it.
fn segment_rod(frame: &Frame, k: f64, a: f64, tol: &craft3d_math::Tolerance) -> Body {
    let rod = primitives::cylinder(frame, 5.0 * k, 6.0 * k).unwrap();
    let corner = Frame::new(frame.point(-a * k, -20.0 * k, -k), frame.z(), frame.x()).unwrap();
    let cutter = primitives::block(&corner, 40.0 * k, 40.0 * k, 8.0 * k).unwrap();
    boolean(&rod, &cutter, BooleanOp::Subtract, tol)
        .unwrap()
        .body
}

/// A border drawn into a point of the axis stands for a face gone from the
/// result only where that point lies on the face (the review of
/// 2026-12-14, its F1). Cut 2 short of the axis (`segment_rod`, a = 2) the
/// top does not reach it: chamfered or rounded with 5, the rod's radius,
/// and half a tolerance either side, the top would go without the blend
/// ever meeting it, and that is refused, as 4 and 4.5 are (and as before
/// the branch that builds faces used up exactly; it built them until the
/// review). Cut through the axis (a D-shaped rod, a = 0) the point is on
/// the top's boundary, its chord: the half cone `(π 5² · 4 + π 5² · 2/3)
/// / 2` and the half dome `(π 5² · 1 + 2π 5³/3) / 2` are built (the
/// whole rod's apex and dome: `a_rods_top_used_up_into_a_point_on_its_axis`).
#[test]
fn a_border_on_the_axis_stands_for_a_face_only_where_that_point_is_on_it() {
    let half_cone = (PI * 25.0 * 4.0 + PI * 25.0 * 2.0 / 3.0) / 2.0;
    let half_dome = (PI * 25.0 * 1.0 + 2.0 * PI * 125.0 / 3.0) / 2.0;
    assert_close(half_cone, 183.25957145940447, "the half cone");
    assert_close(half_dome, 170.16960206944714, "the half dome");
    for k in SCALES {
        let tol = tolerance(k);
        for (index, frame) in frames(k).iter().enumerate() {
            for a in [2.0, 0.0] {
                let body = segment_rod(frame, k, a, &tol);
                let rim = rim_at(&body, frame, k, 6.0);
                let side = side_of(&body, rim);
                let top = across(&body, rim, side);
                let cut = |d: f64| ChamferEdge {
                    edge: rim,
                    first: top,
                    size: ChamferSize::Distances {
                        first: d,
                        second: 2.0 * k,
                    },
                };
                let round = |r: f64| FilletEdge {
                    edge: rim,
                    radius: r,
                };
                let exact = 5.0 * k;
                if a > 0.0 {
                    let half = 0.5 * tol.linear;
                    for s in [4.0 * k, 4.5 * k, exact - half, exact, exact + half] {
                        let what =
                            format!("cut short of the axis, {s} at scale {k}, frame {index}");
                        assert!(
                            chamfer(&body, &[cut(s)], &tol).is_err(),
                            "{what}: chamfered"
                        );
                        assert!(fillet(&body, &[round(s)], &tol).is_err(), "{what}: rounded");
                    }
                    continue;
                }
                let what = format!("a D-rod chamfered {exact} at scale {k}, frame {index}");
                let made =
                    chamfer(&body, &[cut(exact)], &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
                sound(&made.body, k, &what);
                to_the_tolerance(&made.body, half_cone, k, &what);
                assert!(
                    !kept_chamfer(&made.faces).contains(&top),
                    "{what}: the top is left"
                );
                let what = format!("a D-rod rounded {exact} at scale {k}, frame {index}");
                let made =
                    fillet(&body, &[round(exact)], &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
                sound(&made.body, k, &what);
                to_the_tolerance(&made.body, half_dome, k, &what);
                assert!(
                    !kept_fillet(&made.faces).contains(&top),
                    "{what}: the top is left"
                );
            }
        }
    }
}

/// The words of a size *just too large*, one tolerance short of the exact
/// size (where the band under it still refuses), each held to what it
/// says: the size it names builds, and is the closed form (the review of
/// 2026-12-14, its F2: since the exact sizes build, the tests of these
/// words had gone with them). A rod of radius 5 and height 2 whose top rim
/// is rounded with 2 less a tolerance ([`crate::Shown::Hair`]); the block
/// of the first case whose top front edge is chamfered or rounded with 4
/// less a tolerance, the border then at the front's bottom corners
/// (`Shown::HairCorner`). At the settings where the band gives these words
/// (measured on the probe branch `check/blend-exact-size-diag3`: at scale
/// 1e-3 the block's case is refused by the tool's boolean instead).
#[test]
fn the_words_of_a_size_just_too_large_name_one_that_builds() {
    use craft3d_kernel::Shown;
    // The rod.
    let (radius, height) = (5.0, 2.0);
    let whole = PI * radius * radius * height;
    for (k, index) in [(1e-3, 0), (1.0, 0), (1.0, 1), (1.0, 2), (1e6, 0)] {
        let tol = tolerance(k);
        let all = frames(k);
        let frame = &all[index];
        let body = primitives::cylinder(frame, radius * k, height * k).unwrap();
        let edge = rim_at(&body, frame, k, height);
        let asked = height * k - tol.linear;
        let what = format!("the rod rounded {asked} at scale {k}, frame {index}");
        let refused = fillet(
            &body,
            &[FilletEdge {
                edge,
                radius: asked,
            }],
            &tol,
        )
        .err()
        .unwrap_or_else(|| panic!("{what}: built"));
        let KernelError::FilletTooLarge {
            edge: named,
            face,
            radius: said,
            largest,
            shown: Shown::Hair,
        } = refused
        else {
            panic!("{what}: {refused:?}");
        };
        assert_eq!((named, face), (edge, side_of(&body, edge)), "{what}");
        assert_close(said, asked, &what);
        assert!(
            largest < asked && largest > asked - 1e-4 * k,
            "{what}: {largest}"
        );
        assert_eq!(
            refused.to_string(),
            format!(
                "the fillet of edge {} is just too large for face {}: {} does not fit; {largest} fits",
                edge.0,
                face.0,
                craft3d_kernel::short_number(asked)
            ),
            "{what}"
        );
        let what = format!("{what}, at the {largest} said to fit");
        let made = fillet(
            &body,
            &[FilletEdge {
                edge,
                radius: largest,
            }],
            &tol,
        )
        .unwrap_or_else(|e| panic!("{what}: {e}"));
        assert_eq!(check(&made.body, &tol), [], "{what}");
        assert_volume(&made.body, whole - ring(radius, largest / k), k, &what);
    }
    // The block.
    let left = 320.0 - 10.0 * PI;
    for (k, index) in [(1.0, 0), (1.0, 1), (1.0, 2), (1e6, 0)] {
        let tol = tolerance(k);
        let all = frames(k);
        let frame = &all[index];
        let at = Frame::new(frame.origin(), frame.z(), frame.x()).unwrap();
        let solid = primitives::block(&at, 10.0 * k, 8.0 * k, 4.0 * k).unwrap();
        let bore = Frame::new(frame.point(-k, 6.0 * k, 2.0 * k), frame.x(), frame.y()).unwrap();
        let hole = primitives::cylinder(&bore, k, 12.0 * k).unwrap();
        let body = boolean(&solid, &hole, BooleanOp::Subtract, &tol)
            .unwrap()
            .body;
        let edge = edge_at(&body, frame, k, [5.0, 0.0, 4.0]);
        let below = edge_at(&body, frame, k, [5.0, 0.0, 0.0]);
        let front = shared(&body, edge, below);
        let top = across(&body, edge, front);
        let asked = 4.0 * k - tol.linear;
        let cut = |d: f64| ChamferEdge {
            edge,
            first: top,
            size: ChamferSize::Distances {
                first: d,
                second: d,
            },
        };
        let what = format!("the block chamfered {asked} at scale {k}, frame {index}");
        let refused = chamfer(&body, &[cut(asked)], &tol)
            .err()
            .unwrap_or_else(|| panic!("{what}: built"));
        let KernelError::ChamferTooLarge {
            edge: named,
            face,
            distance,
            largest,
            shown: Shown::HairCorner,
        } = refused
        else {
            panic!("{what}: {refused:?}");
        };
        assert_eq!((named, face), (edge, front), "{what}");
        assert_close(distance, asked, &what);
        assert!(
            largest < asked && largest > asked - 1e-4 * k,
            "{what}: {largest}"
        );
        assert_eq!(
            refused.to_string(),
            format!(
                "the chamfer of edge {} is just too large for face {}: {} does not fit (at it the chamfer's border would pass through a corner of the face); {largest} fits",
                edge.0,
                front.0,
                craft3d_kernel::short_number(asked)
            ),
            "{what}"
        );
        let what = format!("{what}, at the {largest} said to fit");
        let made = chamfer(&body, &[cut(largest)], &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
        assert_eq!(check(&made.body, &tol), [], "{what}");
        let d = largest / k;
        assert_volume(&made.body, left - 10.0 * d * d / 2.0, k, &what);
        let what = format!("the block rounded {asked} at scale {k}, frame {index}");
        let refused = fillet(
            &body,
            &[FilletEdge {
                edge,
                radius: asked,
            }],
            &tol,
        )
        .err()
        .unwrap_or_else(|| panic!("{what}: built"));
        let KernelError::FilletTooLarge {
            edge: named,
            face,
            radius: said,
            largest,
            shown: Shown::HairCorner,
        } = refused
        else {
            panic!("{what}: {refused:?}");
        };
        assert_eq!((named, face), (edge, front), "{what}");
        assert_close(said, asked, &what);
        assert!(
            largest < asked && largest > asked - 1e-4 * k,
            "{what}: {largest}"
        );
        assert_eq!(
            refused.to_string(),
            format!(
                "the fillet of edge {} is just too large for face {}: {} does not fit (at it the fillet's border would pass through a corner of the face); {largest} fits",
                edge.0,
                front.0,
                craft3d_kernel::short_number(asked)
            ),
            "{what}"
        );
        let what = format!("{what}, at the {largest} said to fit");
        let made = fillet(
            &body,
            &[FilletEdge {
                edge,
                radius: largest,
            }],
            &tol,
        )
        .unwrap_or_else(|e| panic!("{what}: {e}"));
        assert_eq!(check(&made.body, &tol), [], "{what}");
        let r = largest / k;
        assert_volume(&made.body, left - 10.0 * (1.0 - PI / 4.0) * r * r, k, &what);
    }
}
