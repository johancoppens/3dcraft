//! Blends that use up a stretch of a face exactly, while the face goes on
//! elsewhere: a tab as wide as the chamfer's distance, a lip as high as the
//! round's radius, a strip between two rounds of half its width. The
//! border comes to lie on another edge of the face from a vertex the two
//! share, and until 2026-12-01 the face's loop ran out along one and back
//! along the other (*"a blend along a freeform edge produced an invalid
//! body: loop … is not a simple closed curve: it runs over itself along
//! edges … and …"*, 86 of the 97 such refusals in the 48 750 random designs
//! of the nightly run of 2026-11-30). Now the stretch goes out of the loop
//! and the faces across it share one edge (`blend::rolling::stretch`).
//!
//! And blends whose cut at an end of the edge, or whose border, runs over
//! the other edges of a face (the other 11): refused as too large, with
//! what fits, no longer handed on as an invalid body.
//!
//! Every volume and area here is worked out by hand from the sections
//! (a prism's volume is its section's area times its length), at three
//! scales, on the world frame, on a tilted one away from the origin, and
//! on a tilted one far from it.

// Test code: a failure in a helper is a failed test.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::print_stdout
)]

mod boolean_common;
mod common;

use boolean_common::{SCALES, assert_close, mass, tolerance};
use common::line;
use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::{BooleanOp, boolean};
use craft3d_kernel::chamfer::{ChamferEdge, ChamferFace, ChamferSize, chamfer};
use craft3d_kernel::extrude::extrude;
use craft3d_kernel::fillet::{FilletEdge, FilletFace, fillet};
use craft3d_kernel::primitives;
use craft3d_kernel::profile::{SketchCurve, detect_profiles};
use craft3d_math::{Frame, Vec3};
use craft3d_tess::{SelfCheckParams, TessParams, body_self_intersections, tessellate_body};
use craft3d_topo::{Body, EdgeId, FaceId, check, face_areas};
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

/// The box from `lo` with `size`, in `frame`, at scale `k`.
fn block(frame: &Frame, k: f64, lo: [f64; 3], size: [f64; 3]) -> Body {
    let corner = frame.point(lo[0] * k, lo[1] * k, lo[2] * k);
    let at = Frame::new(corner, frame.z(), frame.x()).unwrap();
    primitives::block(&at, size[0] * k, size[1] * k, size[2] * k).unwrap()
}

/// The prism of `height` over the closed outline through `points` (given
/// at scale 1), in `frame`, at scale `k`.
fn prism(frame: &Frame, k: f64, points: &[[f64; 2]], height: f64) -> Body {
    let tol = tolerance(k);
    let curves: Vec<SketchCurve> = (0..points.len())
        .map(|i| line(i as u64 + 1, points[i], points[(i + 1) % points.len()]))
        .collect();
    let profiles = detect_profiles(&common::scale_curves(&curves, k), &tol).unwrap();
    extrude(&profiles, frame, 0.0, height * k, &tol)
        .unwrap()
        .body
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

/// The face of `edge` that is not `face`.
fn across(body: &Body, edge: EdgeId, face: FaceId) -> FaceId {
    let users = faces_of(body, edge);
    assert_eq!(users.len(), 2);
    if users[0] == face { users[1] } else { users[0] }
}

/// Whether two faces of `body` share an edge.
fn neighbours(body: &Body, a: FaceId, b: FaceId) -> bool {
    (0..body.edges.len()).any(|i| {
        let users = faces_of(body, EdgeId(i as u32));
        users.contains(&a) && users.contains(&b)
    })
}

/// How many coedges the loops of `face` have.
fn sides(body: &Body, face: FaceId) -> usize {
    body.face(face)
        .unwrap()
        .loops
        .iter()
        .map(|l| body.loop_(*l).unwrap().coedges.len())
        .sum()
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

/// Volume and area at scale 1, held at scale `k`.
#[track_caller]
fn assert_mass(body: &Body, volume: f64, area: f64, k: f64, what: &str) {
    let m = mass(body);
    assert_close(m.volume, volume * k * k * k, &format!("{what}: volume"));
    assert_close(m.area, area * k * k, &format!("{what}: area"));
}

/// The face of the result that is the kept `face` of the body given.
fn kept_chamfer(faces: &[ChamferFace], face: FaceId) -> FaceId {
    let at = faces
        .iter()
        .position(|f| matches!(f, ChamferFace::Kept(from) if from.contains(&face)))
        .unwrap();
    FaceId(at as u32)
}

fn kept_fillet(faces: &[FilletFace], face: FaceId) -> FaceId {
    let at = faces
        .iter()
        .position(|f| matches!(f, FilletFace::Kept(from) if from.contains(&face)))
        .unwrap();
    FaceId(at as u32)
}

/// An L 10 tall: the outline (0, 0), (10, 0), (10, 4), (4, 4), (4, 10),
/// (0, 10). Its arm along x is 4 wide (y from 0 to 4) and 6 long past the
/// other arm (x from 4 to 10); the other arm is 4 wide too.
const ELL: [[f64; 2]; 6] = [
    [0.0, 0.0],
    [10.0, 0.0],
    [10.0, 4.0],
    [4.0, 4.0],
    [4.0, 10.0],
    [0.0, 10.0],
];

/// The L's section 64, its perimeter 40: volume 640, area 2 × 64 + 400.
const ELL_AREA: f64 = 528.0;

#[test]
fn a_chamfer_as_wide_as_the_arm_of_an_l_takes_the_arm_s_top_and_leaves_the_rest() {
    // The top edge of the arm's inside wall (y = 4, x from 4 to 10, z =
    // 10) chamfered 4 along the top and 3 down the wall: the cut line on
    // the top lies on the top's front edge (y = 0) from x = 4 to 10. The
    // chamfer takes the prism over the right triangle of legs 4 and 3, 6
    // long: V = 640 − 36. The top is left a rectangle 4 × 10 (it loses 24),
    // the wall loses 18, the chamfer face is 5 × 6, the arm's end face
    // loses the triangle (6) and the wall of the other arm, into which
    // the chamfer runs, gains it.
    let (volume, area) = (640.0 - 36.0, ELL_AREA - 24.0 - 18.0 + 30.0);
    for k in SCALES {
        for (index, frame) in frames(k).iter().enumerate() {
            let body = prism(frame, k, &ELL, 10.0);
            let edge = edge_at(&body, frame, k, [7.0, 4.0, 10.0]);
            let front = edge_at(&body, frame, k, [5.0, 0.0, 10.0]);
            let top = shared(&body, edge, front);
            let wall = across(&body, edge, top);
            let front_wall = across(&body, front, top);
            for (first, distances) in [(top, (4.0, 3.0)), (wall, (3.0, 4.0))] {
                let what = format!("scale {k}, frame {index}, first face {}", first.0);
                let made = chamfer(
                    &body,
                    &[ChamferEdge {
                        edge,
                        first,
                        size: ChamferSize::Distances {
                            first: distances.0 * k,
                            second: distances.1 * k,
                        },
                    }],
                    &tolerance(k),
                )
                .unwrap_or_else(|e| panic!("{what}: {e}"));
                sound(&made.body, k, &what);
                assert_mass(&made.body, volume, area, k, &what);
                assert_eq!(made.body.faces.len(), 9, "{what}");
                // The top is a rectangle now (its side along the other
                // arm's wall in two edges: the wall's own, and the one
                // that goes on from it to the chamfer's corner), and the
                // chamfer meets the front wall where the top's stretch
                // was.
                let top_now = kept_chamfer(&made.faces, top);
                assert_eq!(sides(&made.body, top_now), 5, "{what}");
                let flat = made
                    .faces
                    .iter()
                    .position(|f| matches!(f, ChamferFace::Chamfer(_)))
                    .unwrap();
                let front_now = kept_chamfer(&made.faces, front_wall);
                assert!(
                    neighbours(&made.body, FaceId(flat as u32), front_now),
                    "{what}"
                );
                assert!(
                    !neighbours(&made.body, FaceId(flat as u32), top_now),
                    "{what}"
                );
            }
        }
    }
}

#[test]
fn a_blend_wider_than_the_arm_is_too_large_and_one_within_the_tolerance_of_it_builds() {
    // The same edge, the blend half a tolerance narrower or wider than
    // the arm: the border lies within the tolerance of the top's front
    // edge, and the body is the exact one's within the tolerance times
    // its area. Wider by an eighth of the arm: too large, with the arm's
    // width as what fits.
    for k in SCALES {
        for (index, frame) in frames(k).iter().enumerate() {
            let body = prism(frame, k, &ELL, 10.0);
            let edge = edge_at(&body, frame, k, [7.0, 4.0, 10.0]);
            let front = edge_at(&body, frame, k, [5.0, 0.0, 10.0]);
            let top = shared(&body, edge, front);
            let cut = |along: f64| {
                chamfer(
                    &body,
                    &[ChamferEdge {
                        edge,
                        first: top,
                        size: ChamferSize::Distances {
                            first: along * k,
                            second: 3.0 * k,
                        },
                    }],
                    &tolerance(k),
                )
            };
            let round = |r: f64| {
                fillet(
                    &body,
                    &[FilletEdge {
                        edge,
                        radius: r * k,
                    }],
                    &tolerance(k),
                )
            };
            for off in [-0.5e-6, 0.5e-6] {
                let what = format!("scale {k}, frame {index}, off by {off}");
                let made = cut(4.0 + off).unwrap_or_else(|e| panic!("{what}: chamfer: {e}"));
                sound(&made.body, k, &what);
                let m = mass(&made.body);
                assert!(
                    (m.volume - 604.0 * k * k * k).abs() <= m.area * 1e-6 * k,
                    "{what}: chamfer volume {}",
                    m.volume
                );
                assert_eq!(made.body.faces.len(), 9, "{what}");
                let made = round(4.0 + off).unwrap_or_else(|e| panic!("{what}: round: {e}"));
                sound(&made.body, k, &what);
                let m = mass(&made.body);
                assert!(
                    (m.volume - (544.0 + 24.0 * PI) * k * k * k).abs() <= m.area * 1e-6 * k,
                    "{what}: round volume {}",
                    m.volume
                );
                assert_eq!(made.body.faces.len(), 9, "{what}");
            }
            let what = format!("scale {k}, frame {index}");
            let error = cut(4.5)
                .err()
                .unwrap_or_else(|| panic!("{what}: a chamfer of 4.5 built"));
            let (fits, face) = largest(&error, k)
                .unwrap_or_else(|| panic!("{what}: chamfer 4.5 not too large: {error}"));
            assert!(
                (fits - 4.0).abs() <= 1e-4 && face == top,
                "{what}: chamfer 4.5: {fits} is not 4 on the top: {error}"
            );
            let error = round(4.5)
                .err()
                .unwrap_or_else(|| panic!("{what}: a round of 4.5 built"));
            let (fits, face) = largest(&error, k)
                .unwrap_or_else(|| panic!("{what}: round 4.5 not too large: {error}"));
            assert!(
                (fits - 4.0).abs() <= 1e-4 && face == top,
                "{what}: round 4.5: {fits} is not 4 on the top: {error}"
            );
        }
    }
}

#[test]
fn a_round_as_wide_as_the_arm_of_an_l_takes_the_arm_s_top_and_leaves_the_rest() {
    // The same edge rounded 4: the round is tangent to the top along its
    // front edge from x = 4 to 10. It takes the spandrel (1 − π/4) 16 over
    // 6: V = 640 − 96 + 24 π. The top loses 24, the wall 24, the round is
    // a quarter cylinder 2 π × 6, the end face loses the spandrel and the
    // other arm's wall gains it.
    let (volume, area) = (544.0 + 24.0 * PI, ELL_AREA - 48.0 + 12.0 * PI);
    for k in SCALES {
        for (index, frame) in frames(k).iter().enumerate() {
            let what = format!("scale {k}, frame {index}");
            let body = prism(frame, k, &ELL, 10.0);
            let edge = edge_at(&body, frame, k, [7.0, 4.0, 10.0]);
            let front = edge_at(&body, frame, k, [5.0, 0.0, 10.0]);
            let top = shared(&body, edge, front);
            let front_wall = across(&body, front, top);
            let made = fillet(
                &body,
                &[FilletEdge {
                    edge,
                    radius: 4.0 * k,
                }],
                &tolerance(k),
            )
            .unwrap_or_else(|e| panic!("{what}: {e}"));
            sound(&made.body, k, &what);
            assert_mass(&made.body, volume, area, k, &what);
            assert_eq!(made.body.faces.len(), 9, "{what}");
            let top_now = kept_fillet(&made.faces, top);
            assert_eq!(sides(&made.body, top_now), 5, "{what}");
            let round = made
                .faces
                .iter()
                .position(|f| matches!(f, FilletFace::Fillet(_)))
                .unwrap();
            let front_now = kept_fillet(&made.faces, front_wall);
            assert!(
                neighbours(&made.body, FaceId(round as u32), front_now),
                "{what}"
            );
        }
    }
}

#[test]
fn two_rounds_of_half_its_width_meet_along_the_arm_of_an_l() {
    // Both long top edges of the arm rounded 2, half its width: the front
    // one (y = 0, 10 long) and the inside one (y = 4, 6 long). Their
    // borders on the top meet along y = 2 from x = 4 to 10, where nothing
    // of the top is left between them, and the two rounds share that line.
    // Each takes the spandrel 4 − π over its length: V = 640 − 16 (4 − π).
    // The top is left the rectangle x 0 to 4, y 2 to 10 (32); the front
    // wall loses 20, the inside wall 12; the rounds are π × 16; the arm's
    // end loses two spandrels, the far end one, the other arm's wall gains
    // one.
    let spandrel = 4.0 - PI;
    let volume = 640.0 - 16.0 * spandrel;
    let area = ELL_AREA - 32.0 - 20.0 - 12.0 + 16.0 * PI - 2.0 * spandrel;
    for k in SCALES {
        for (index, frame) in frames(k).iter().enumerate() {
            let body = prism(frame, k, &ELL, 10.0);
            let inside = edge_at(&body, frame, k, [7.0, 4.0, 10.0]);
            let front = edge_at(&body, frame, k, [5.0, 0.0, 10.0]);
            let top = shared(&body, inside, front);
            for turned in [false, true] {
                let what = format!("scale {k}, frame {index}, turned {turned}");
                let mut edges = vec![
                    FilletEdge {
                        edge: inside,
                        radius: 2.0 * k,
                    },
                    FilletEdge {
                        edge: front,
                        radius: 2.0 * k,
                    },
                ];
                if turned {
                    edges.reverse();
                }
                let made =
                    fillet(&body, &edges, &tolerance(k)).unwrap_or_else(|e| panic!("{what}: {e}"));
                sound(&made.body, k, &what);
                assert_mass(&made.body, volume, area, k, &what);
                assert_eq!(made.body.faces.len(), 10, "{what}");
                let top_now = kept_fillet(&made.faces, top);
                assert_eq!(sides(&made.body, top_now), 5, "{what}");
                let rounds: Vec<FaceId> = (0..made.faces.len())
                    .filter(|i| matches!(made.faces[*i], FilletFace::Fillet(_)))
                    .map(|i| FaceId(i as u32))
                    .collect();
                assert_eq!(rounds.len(), 2, "{what}");
                assert!(neighbours(&made.body, rounds[0], rounds[1]), "{what}");
            }
        }
    }
}

#[test]
fn a_blend_as_wide_as_the_arm_and_as_deep_as_its_wall_takes_both() {
    // The L only as tall as the blend is deep: the chamfer 4 along the
    // top and 3 down the wall on an L 3 tall, the round of 4 on an L 4
    // tall. The wall is used up whole and goes; the top loses its arm.
    // The blend meets the front wall along the top's front edge and the
    // bottom along the wall's foot. Chamfer: V = 64 × 3 − 36; the area
    // 2 × 64 + 40 × 3, less 24 of the top and the wall's 18, with the
    // chamfer's 30. Round: V = 64 × 4 − 6 (16 − 4 π); the area 2 × 64 +
    // 40 × 4, less 24 of the top and the wall's 24, with the round's 12 π.
    for k in SCALES {
        for (index, frame) in frames(k).iter().enumerate() {
            let what = format!("scale {k}, frame {index}");
            let body = prism(frame, k, &ELL, 3.0);
            let edge = edge_at(&body, frame, k, [7.0, 4.0, 3.0]);
            let front = edge_at(&body, frame, k, [5.0, 0.0, 3.0]);
            let foot = edge_at(&body, frame, k, [7.0, 4.0, 0.0]);
            let top = shared(&body, edge, front);
            let wall = across(&body, edge, top);
            let (front_wall, bottom) = (across(&body, front, top), across(&body, foot, wall));
            let made = chamfer(
                &body,
                &[ChamferEdge {
                    edge,
                    first: top,
                    size: ChamferSize::Distances {
                        first: 4.0 * k,
                        second: 3.0 * k,
                    },
                }],
                &tolerance(k),
            )
            .unwrap_or_else(|e| panic!("{what}: chamfer: {e}"));
            sound(&made.body, k, &what);
            assert_mass(
                &made.body,
                192.0 - 36.0,
                248.0 - 24.0 - 18.0 + 30.0,
                k,
                &what,
            );
            assert_eq!(made.body.faces.len(), 8, "{what}");
            let flat = made
                .faces
                .iter()
                .position(|f| matches!(f, ChamferFace::Chamfer(_)))
                .unwrap();
            for face in &made.faces {
                if let ChamferFace::Kept(from) = face {
                    assert!(!from.contains(&wall), "{what}: the wall is left");
                }
            }
            for beyond in [front_wall, bottom] {
                let now = kept_chamfer(&made.faces, beyond);
                assert!(neighbours(&made.body, FaceId(flat as u32), now), "{what}");
            }

            let body = prism(frame, k, &ELL, 4.0);
            let edge = edge_at(&body, frame, k, [7.0, 4.0, 4.0]);
            let front = edge_at(&body, frame, k, [5.0, 0.0, 4.0]);
            let foot = edge_at(&body, frame, k, [7.0, 4.0, 0.0]);
            let top = shared(&body, edge, front);
            let wall = across(&body, edge, top);
            let (front_wall, bottom) = (across(&body, front, top), across(&body, foot, wall));
            let made = fillet(
                &body,
                &[FilletEdge {
                    edge,
                    radius: 4.0 * k,
                }],
                &tolerance(k),
            )
            .unwrap_or_else(|e| panic!("{what}: round: {e}"));
            sound(&made.body, k, &what);
            assert_mass(
                &made.body,
                256.0 - 6.0 * (16.0 - 4.0 * PI),
                288.0 - 48.0 + 12.0 * PI,
                k,
                &what,
            );
            assert_eq!(made.body.faces.len(), 8, "{what}");
            let round = made
                .faces
                .iter()
                .position(|f| matches!(f, FilletFace::Fillet(_)))
                .unwrap();
            for face in &made.faces {
                if let FilletFace::Kept(from) = face {
                    assert!(!from.contains(&wall), "{what}: the wall is left");
                }
            }
            for beyond in [front_wall, bottom] {
                let now = kept_fillet(&made.faces, beyond);
                assert!(neighbours(&made.body, FaceId(round as u32), now), "{what}");
            }
        }
    }
}

#[test]
fn a_chamfer_whose_cut_line_lies_on_two_edges_in_a_row_takes_the_whole_top() {
    // A box 10 × 4 × 10 with a taller box against half its front (x 0 to
    // 5, y −3 to 0, 14 tall): the top's front edge is two edges in a row,
    // against the taller box's back from x = 0 to 5 and against the front
    // wall from 5 to 10. The top's back edge chamfered 4 along the top (all
    // of its 4) and 3 down the back: the cut line lies on both, the top is
    // used up, and the chamfer meets the taller box's back and the front
    // wall. V = 400 + 210 − 60. The area: 514 for the two boxes joined
    // (360 + 254 less the 50 they share, twice), less the top (40) and
    // 30 of the back, with the chamfer's 50, less a triangle of 6 at each
    // end.
    let (volume, area) = (550.0, 514.0 - 40.0 - 30.0 + 50.0 - 12.0);
    for k in SCALES {
        for (index, frame) in frames(k).iter().enumerate() {
            let what = format!("scale {k}, frame {index}");
            let low = block(frame, k, [0.0, 0.0, 0.0], [10.0, 4.0, 10.0]);
            let tall = block(frame, k, [0.0, -3.0, 0.0], [5.0, 3.0, 14.0]);
            let body = boolean(&low, &tall, BooleanOp::Union, &tolerance(k))
                .unwrap()
                .body;
            let edge = edge_at(&body, frame, k, [5.0, 4.0, 10.0]);
            let left = edge_at(&body, frame, k, [2.5, 0.0, 10.0]);
            let right = edge_at(&body, frame, k, [7.5, 0.0, 10.0]);
            let top = shared(&body, edge, left);
            assert_eq!(top, shared(&body, edge, right), "{what}");
            let (behind, before) = (across(&body, left, top), across(&body, right, top));
            let made = chamfer(
                &body,
                &[ChamferEdge {
                    edge,
                    first: top,
                    size: ChamferSize::Distances {
                        first: 4.0 * k,
                        second: 3.0 * k,
                    },
                }],
                &tolerance(k),
            )
            .unwrap_or_else(|e| panic!("{what}: {e}"));
            sound(&made.body, k, &what);
            assert_mass(&made.body, volume, area, k, &what);
            assert_eq!(made.body.faces.len(), body.faces.len(), "{what}");
            let flat = made
                .faces
                .iter()
                .position(|f| matches!(f, ChamferFace::Chamfer(_)))
                .unwrap();
            for face in &made.faces {
                if let ChamferFace::Kept(from) = face {
                    assert!(!from.contains(&top), "{what}: the top is left");
                }
            }
            for beyond in [behind, before] {
                let now = kept_chamfer(&made.faces, beyond);
                assert!(neighbours(&made.body, FaceId(flat as u32), now), "{what}");
            }
        }
    }
}

/// A base 20 × 4 with a tab 4 × 4 standing on its back edge from x = 8 to
/// 12: the outline (0, 0), (20, 0), (20, 4), (12, 4), (12, 8), (8, 8),
/// (8, 4), (0, 4). The tab's far wall ends where the base's back edge
/// goes on. Its section is 96, its perimeter 56.
const TEE: [[f64; 2]; 8] = [
    [0.0, 0.0],
    [20.0, 0.0],
    [20.0, 4.0],
    [12.0, 4.0],
    [12.0, 8.0],
    [8.0, 8.0],
    [8.0, 4.0],
    [0.0, 4.0],
];

#[test]
fn a_tab_blended_by_its_own_width_loses_its_top() {
    // The top edge of the tab's near side (x = 8, y from 4 to 8), 10 tall,
    // chamfered 4 along the top by 3 down, or rounded 4: the border lies
    // on the top edge of the tab's far wall from end to end, and ends in
    // the corner where the base's back edge goes on (the blend's corner a
    // second vertex in that place, until the stretch is out). The top is
    // left the base's 20 × 4. The chamfer takes 6 over 4: V = 960 − 24;
    // the area 2 × 96 + 560, less the tab's top (16) and 12 of the near
    // wall, with the chamfer's 20. The round takes 16 − 4 π over 4:
    // V = 896 + 16 π; less 16 and 16, with 8 π.
    for k in SCALES {
        for (index, frame) in frames(k).iter().enumerate() {
            let what = format!("scale {k}, frame {index}");
            let body = prism(frame, k, &TEE, 10.0);
            let edge = edge_at(&body, frame, k, [8.0, 6.0, 10.0]);
            let end = edge_at(&body, frame, k, [10.0, 8.0, 10.0]);
            let far = edge_at(&body, frame, k, [12.0, 6.0, 10.0]);
            let top = shared(&body, edge, end);
            let far_wall = across(&body, far, top);
            let made = chamfer(
                &body,
                &[ChamferEdge {
                    edge,
                    first: top,
                    size: ChamferSize::Distances {
                        first: 4.0 * k,
                        second: 3.0 * k,
                    },
                }],
                &tolerance(k),
            )
            .unwrap_or_else(|e| panic!("{what}: chamfer: {e}"));
            sound(&made.body, k, &what);
            assert_mass(&made.body, 936.0, 752.0 - 16.0 - 12.0 + 20.0, k, &what);
            assert_eq!(made.body.faces.len(), 11, "{what}");
            let flat = made
                .faces
                .iter()
                .position(|f| matches!(f, ChamferFace::Chamfer(_)))
                .unwrap();
            let far_now = kept_chamfer(&made.faces, far_wall);
            assert!(
                neighbours(&made.body, FaceId(flat as u32), far_now),
                "{what}"
            );
            let made = fillet(
                &body,
                &[FilletEdge {
                    edge,
                    radius: 4.0 * k,
                }],
                &tolerance(k),
            )
            .unwrap_or_else(|e| panic!("{what}: round: {e}"));
            sound(&made.body, k, &what);
            assert_mass(
                &made.body,
                896.0 + 16.0 * PI,
                752.0 - 32.0 + 8.0 * PI,
                k,
                &what,
            );
            assert_eq!(made.body.faces.len(), 11, "{what}");
        }
    }
}

#[test]
fn a_blend_whose_border_lies_on_two_edges_in_a_row_takes_the_arm_and_leaves_the_rest() {
    // The L with a taller box against its front from x = 6 to 10 (y −3 to
    // 0, 14 tall): the top's front edge is two edges in a row, against
    // the taller box's back from 6 to 10 and against the front wall from
    // 0 to 6. The arm's inside wall's top edge (x from 4 to 10) blended by
    // the arm's width: the border lies on all of the first and on a part
    // of the second, and the top goes on past it. The chamfer 4 by 3
    // takes 36: V = 640 + 168 − 36. The round takes 6 (16 − 4 π):
    // V = 808 − 96 + 24 π.
    for k in SCALES {
        for (index, frame) in frames(k).iter().enumerate() {
            let what = format!("scale {k}, frame {index}");
            let ell = prism(frame, k, &ELL, 10.0);
            let tall = block(frame, k, [6.0, -3.0, 0.0], [4.0, 3.0, 14.0]);
            let body = boolean(&ell, &tall, BooleanOp::Union, &tolerance(k))
                .unwrap()
                .body;
            let edge = edge_at(&body, frame, k, [7.0, 4.0, 10.0]);
            let front = edge_at(&body, frame, k, [3.0, 0.0, 10.0]);
            let top = shared(&body, edge, front);
            let made = chamfer(
                &body,
                &[ChamferEdge {
                    edge,
                    first: top,
                    size: ChamferSize::Distances {
                        first: 4.0 * k,
                        second: 3.0 * k,
                    },
                }],
                &tolerance(k),
            )
            .unwrap_or_else(|e| panic!("{what}: chamfer: {e}"));
            sound(&made.body, k, &what);
            assert_close(
                mass(&made.body).volume,
                772.0 * k * k * k,
                &format!("{what}: chamfer volume"),
            );
            assert_eq!(made.body.faces.len(), body.faces.len() + 1, "{what}");
            let made = fillet(
                &body,
                &[FilletEdge {
                    edge,
                    radius: 4.0 * k,
                }],
                &tolerance(k),
            )
            .unwrap_or_else(|e| panic!("{what}: round: {e}"));
            sound(&made.body, k, &what);
            assert_close(
                mass(&made.body).volume,
                (712.0 + 24.0 * PI) * k * k * k,
                &format!("{what}: round volume"),
            );
            assert_eq!(made.body.faces.len(), body.faces.len() + 1, "{what}");
        }
    }
}

#[test]
fn a_small_blend_that_ends_past_a_corner_is_built() {
    // The L's inside wall's top edge runs into the other arm's wall at
    // x = 4, where the blend's corner on the top is reached along that
    // wall's plane carried on. A round of 20, 24 or 30 tolerances, a
    // chamfer of 20 or 30: the cut on that wall passes within ten
    // tolerances of the vertex the edge ended in (a round's at 0.41 of
    // its radius), near because the blend is small, not because it runs
    // over anything. Built: sound, one blend face of the area its section
    // gives over the edge's 6 (a quarter circle's 3 π r, a chamfer's
    // 6 √2 d).
    const T: f64 = 1e-6;
    for k in SCALES {
        for (index, frame) in frames(k).iter().enumerate() {
            let body = prism(frame, k, &ELL, 10.0);
            let edge = edge_at(&body, frame, k, [7.0, 4.0, 10.0]);
            let front = edge_at(&body, frame, k, [5.0, 0.0, 10.0]);
            let top = shared(&body, edge, front);
            for n in [20.0, 24.0, 30.0] {
                let what = format!("scale {k}, frame {index}, a round of {n} tolerances");
                let made = fillet(
                    &body,
                    &[FilletEdge {
                        edge,
                        radius: n * T * k,
                    }],
                    &tolerance(k),
                )
                .unwrap_or_else(|e| panic!("{what}: {e}"));
                sound(&made.body, k, &what);
                assert_eq!(made.body.faces.len(), 9, "{what}");
                let round = made
                    .faces
                    .iter()
                    .position(|f| matches!(f, FilletFace::Fillet(_)))
                    .unwrap();
                let area = *face_areas(&made.body)[round].as_ref().unwrap();
                let want = 3.0 * PI * n * T * k * k;
                assert!(
                    (area - want).abs() <= 1e-3 * want,
                    "{what}: the round's area {area} is not {want}"
                );
            }
            for n in [20.0, 30.0] {
                let what = format!("scale {k}, frame {index}, a chamfer of {n} tolerances");
                let made = chamfer(
                    &body,
                    &[ChamferEdge {
                        edge,
                        first: top,
                        size: ChamferSize::Distances {
                            first: n * T * k,
                            second: n * T * k,
                        },
                    }],
                    &tolerance(k),
                )
                .unwrap_or_else(|e| panic!("{what}: {e}"));
                sound(&made.body, k, &what);
                assert_eq!(made.body.faces.len(), 9, "{what}");
                let flat = made
                    .faces
                    .iter()
                    .position(|f| matches!(f, ChamferFace::Chamfer(_)))
                    .unwrap();
                let area = *face_areas(&made.body)[flat].as_ref().unwrap();
                let want = 6.0 * 2.0_f64.sqrt() * n * T * k * k;
                assert!(
                    (area - want).abs() <= 1e-3 * want,
                    "{what}: the chamfer's area {area} is not {want}"
                );
            }
        }
    }
}

/// A thin L 10 tall: the outline (0, 0), (10, 0), (10, 10), (9, 10),
/// (9, 2), (0, 2): a wall 2 thick along x and one 1 thick along y, their
/// inside corner at (9, 2). Its section is 28.
const THIN: [[f64; 2]; 6] = [
    [0.0, 0.0],
    [10.0, 0.0],
    [10.0, 10.0],
    [9.0, 10.0],
    [9.0, 2.0],
    [0.0, 2.0],
];

/// What a refusal as too large says fits, at scale 1, with the face it
/// names.
fn largest(error: &KernelError, k: f64) -> Option<(f64, FaceId)> {
    match error {
        KernelError::ChamferTooLarge { face, largest, .. }
        | KernelError::FilletTooLarge { face, largest, .. } => Some((*largest / k, *face)),
        _ => None,
    }
}

#[test]
fn a_chamfer_whose_end_cut_would_run_through_the_inside_corner_is_too_large() {
    // The outside upright of the thin L (at (10, 0)) chamfered d: the cut
    // on the top runs from (10 − d, 0) to (10, d), and reaches the inside
    // corner (9, 2) at d = 3. Past it the cut runs over the top's inside
    // edges: too large, with 3 as what fits; 2.9 builds, V = 280 − 5 d².
    for k in SCALES {
        for (index, frame) in frames(k).iter().enumerate() {
            let what = format!("scale {k}, frame {index}");
            let body = prism(frame, k, &THIN, 10.0);
            let edge = edge_at(&body, frame, k, [10.0, 0.0, 5.0]);
            let first = faces_of(&body, edge)[0];
            let at = |d: f64| {
                chamfer(
                    &body,
                    &[ChamferEdge {
                        edge,
                        first,
                        size: ChamferSize::Distances {
                            first: d * k,
                            second: d * k,
                        },
                    }],
                    &tolerance(k),
                )
            };
            for d in [3.5, 5.0, 8.0] {
                let error = at(d).err().unwrap_or_else(|| panic!("{what}: {d} built"));
                println!("{what}: {d}: {error}");
                let (fits, _) = largest(&error, k)
                    .unwrap_or_else(|| panic!("{what}: {d} not too large: {error}"));
                assert!(
                    (fits - 3.0).abs() <= 1e-4,
                    "{what}: {d}: {fits} is not 3: {error}"
                );
            }
            let made = at(2.9).unwrap_or_else(|e| panic!("{what}: 2.9: {e}"));
            sound(&made.body, k, &what);
            let m = mass(&made.body);
            assert_close(
                m.volume,
                (280.0 - 5.0 * 2.9 * 2.9) * k * k * k,
                &format!("{what}: volume"),
            );
        }
    }
}

#[test]
fn a_round_whose_end_cut_would_run_through_the_inside_corner_is_too_large() {
    // The same upright rounded r: the arc on the top, about (10 − r, r),
    // passes through the inside corner (9, 2) where (r − 1)² + (r − 2)² =
    // r², at r = 5 (and at 1, where the corner is not yet in the square
    // the round takes). Past 5 the arc runs over the top's inside edges;
    // 4.9 builds, V = 280 − 10 (1 − π/4) r².
    for k in SCALES {
        for (index, frame) in frames(k).iter().enumerate() {
            let what = format!("scale {k}, frame {index}");
            let body = prism(frame, k, &THIN, 10.0);
            let edge = edge_at(&body, frame, k, [10.0, 0.0, 5.0]);
            let at = |r: f64| {
                fillet(
                    &body,
                    &[FilletEdge {
                        edge,
                        radius: r * k,
                    }],
                    &tolerance(k),
                )
            };
            for r in [5.5, 6.0, 8.0] {
                let error = at(r).err().unwrap_or_else(|| panic!("{what}: {r} built"));
                println!("{what}: {r}: {error}");
                let (fits, _) = largest(&error, k)
                    .unwrap_or_else(|| panic!("{what}: {r} not too large: {error}"));
                assert!(
                    (fits - 5.0).abs() <= 1e-4,
                    "{what}: {r}: {fits} is not 5: {error}"
                );
            }
            let made = at(4.9).unwrap_or_else(|e| panic!("{what}: 4.9: {e}"));
            sound(&made.body, k, &what);
            let m = mass(&made.body);
            let volume = (280.0 - 10.0 * (1.0 - PI / 4.0) * 4.9 * 4.9) * k * k * k;
            assert!(
                (m.volume - volume).abs() <= 1e-6 * volume,
                "{what}: volume {} is not {volume}",
                m.volume
            );
        }
    }
}

/// A plate 20 × 10, 8 thick, with a slot 4 wide from its front edge 7
/// deep: the outline (0, 0), (8, 0), (8, 7), (12, 7), (12, 0), (20, 0),
/// (20, 10), (0, 10). Past the slot's end the top is 3 wide. Its section
/// is 172.
const SLOTTED: [[f64; 2]; 8] = [
    [0.0, 0.0],
    [8.0, 0.0],
    [8.0, 7.0],
    [12.0, 7.0],
    [12.0, 0.0],
    [20.0, 0.0],
    [20.0, 10.0],
    [0.0, 10.0],
];

#[test]
fn a_blend_wider_than_the_face_past_the_end_of_a_slot_is_too_large() {
    // The top edge of the slot's end wall (y = 7, x from 8 to 12)
    // chamfered or rounded: the blend runs into the slot's sides at both
    // ends, where its border on the top is reached along the sides'
    // planes carried on. The top is 3 wide there: at 5 the border would
    // lie 2 past the plate's back edge. Too large, with 3 as what fits;
    // 2.5 builds: the chamfer (2.5 on the top, 1 down the wall) takes
    // 1.25 × 4, the round (1 − π/4) 6.25 × 4.
    for k in SCALES {
        for (index, frame) in frames(k).iter().enumerate() {
            let what = format!("scale {k}, frame {index}");
            let body = prism(frame, k, &SLOTTED, 8.0);
            let edge = edge_at(&body, frame, k, [10.0, 7.0, 8.0]);
            let back = edge_at(&body, frame, k, [10.0, 10.0, 8.0]);
            let top = shared(&body, edge, back);
            let cut = |d: f64| {
                chamfer(
                    &body,
                    &[ChamferEdge {
                        edge,
                        first: top,
                        size: ChamferSize::Distances {
                            first: d * k,
                            second: 1.0 * k,
                        },
                    }],
                    &tolerance(k),
                )
            };
            let round = |r: f64| {
                fillet(
                    &body,
                    &[FilletEdge {
                        edge,
                        radius: r * k,
                    }],
                    &tolerance(k),
                )
            };
            for size in [3.5, 5.0] {
                let error = cut(size)
                    .err()
                    .unwrap_or_else(|| panic!("{what}: a chamfer of {size} built"));
                println!("{what}: chamfer {size}: {error}");
                let (fits, face) = largest(&error, k)
                    .unwrap_or_else(|| panic!("{what}: chamfer {size} not too large: {error}"));
                assert!(
                    (fits - 3.0).abs() <= 1e-4 && face == top,
                    "{what}: chamfer {size}: {fits} is not 3 on the top: {error}"
                );
                let error = round(size)
                    .err()
                    .unwrap_or_else(|| panic!("{what}: a round of {size} built"));
                println!("{what}: round {size}: {error}");
                let (fits, face) = largest(&error, k)
                    .unwrap_or_else(|| panic!("{what}: round {size} not too large: {error}"));
                assert!(
                    (fits - 3.0).abs() <= 1e-4 && face == top,
                    "{what}: round {size}: {fits} is not 3 on the top: {error}"
                );
            }
            let made = cut(2.5).unwrap_or_else(|e| panic!("{what}: chamfer 2.5: {e}"));
            sound(&made.body, k, &what);
            assert_close(
                mass(&made.body).volume,
                (1376.0 - 5.0) * k * k * k,
                &format!("{what}: chamfer volume"),
            );
            let made = round(2.5).unwrap_or_else(|e| panic!("{what}: round 2.5: {e}"));
            sound(&made.body, k, &what);
            let volume = (1376.0 - 25.0 * (1.0 - PI / 4.0)) * k * k * k;
            let m = mass(&made.body);
            assert!(
                (m.volume - volume).abs() <= 1e-6 * volume,
                "{what}: round volume {} is not {volume}",
                m.volume
            );
        }
    }
}
