//! The two constructions held against each other on the same edges: a
//! class the migration routes in place (`in_place`, built by `construct`)
//! gives the solid the tools and the boolean give (`build`), for the same
//! requests. Each is an independent reference for the other: they share
//! the plans (the section in closed form) and nothing of the construction.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use super::*;
use crate::boolean::{BooleanOp, boolean};
use craft3d_topo::{check, mass_properties};

const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

fn tolerance(k: f64) -> Tolerance {
    Tolerance::new(1e-6 * k, 1e-9).unwrap()
}

/// The straight edge whose middle is nearest `p`.
fn edge_at(body: &Body, p: Vec3) -> EdgeId {
    let (index, _) = body
        .edges
        .iter()
        .enumerate()
        .map(|(i, e)| (i, e.curve.eval(0.5 * (e.range.0 + e.range.1)).distance(p)))
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap();
    EdgeId(u32::try_from(index).unwrap())
}

fn length_of_edges(body: &Body) -> f64 {
    body.edges
        .iter()
        .map(|e| {
            (0..64)
                .map(|j| {
                    let t = |i: u32| e.range.0 + (e.range.1 - e.range.0) * f64::from(i) / 64.0;
                    e.curve.eval(t(j)).distance(e.curve.eval(t(j + 1)))
                })
                .sum::<f64>()
        })
        .sum()
}

/// The foot of a boss standing `d` behind a wall's face, whose cylinder's
/// seam lies at `turn` about its axis (engine-block finding E2): both
/// root edges rounded or chamfered in place and by the tools, the same
/// solid within the tolerance (volume within the tolerance times the
/// area, area within it times the length of the edges, the same counts),
/// whatever the seam's angle.
#[test]
fn a_boss_root_in_place_is_the_tools_result_at_every_seam_angle() {
    let (big, d, height) = (1.0_f64, 0.3_f64, 2.0_f64);
    let ex = (big * big - d * d).sqrt();
    let frame = Frame::new(
        Vec3::new(0.3, -0.2, 0.5),
        Vec3::new(0.2, 0.3, 1.0),
        Vec3::new(1.0, 0.0, -0.2),
    )
    .unwrap();
    let sizes = [
        Size::Radius(0.5),
        Size::Chamfer(ChamferSize::Distances {
            first: 0.4,
            second: 0.4,
        }),
        Size::Chamfer(ChamferSize::Distances {
            first: 0.25,
            second: 0.45,
        }),
    ];
    for k in SCALES {
        let tol = tolerance(k);
        let at = |x: f64, y: f64, z: f64| frame.point(x * k, y * k, z * k);
        for degrees in [0.0_f64, 45.0, 90.0, 180.0, 270.0] {
            let turn = degrees.to_radians();
            let wall_frame = frame.at(at(-4.0, -3.0, 0.0)).unwrap();
            let wall = primitives::block(&wall_frame, 8.0 * k, 3.0 * k, height * k).unwrap();
            let boss_frame = Frame::new(
                at(0.0, d, 0.0),
                frame.z(),
                frame.vector(turn.pcos(), turn.psin(), 0.0),
            )
            .unwrap();
            let boss = primitives::cylinder(&boss_frame, big * k, height * k).unwrap();
            let body = boolean(&wall, &boss, BooleanOp::Union, &tol).unwrap().body;
            let edges = [
                edge_at(&body, at(ex, 0.0, 0.5 * height)),
                edge_at(&body, at(-ex, 0.0, 0.5 * height)),
            ];
            for size in sizes {
                let size = match size {
                    Size::Radius(r) => Size::Radius(r * k),
                    Size::Chamfer(ChamferSize::Distances { first, second }) => {
                        Size::Chamfer(ChamferSize::Distances {
                            first: first * k,
                            second: second * k,
                        })
                    }
                    other => other,
                };
                let requests: Vec<Request> = edges
                    .iter()
                    .map(|edge| Request {
                        edge: *edge,
                        first: None,
                        size,
                    })
                    .collect();
                let uses = edge_uses(&body);
                let at_vertex = vertex_edges(&body);
                let plans: Vec<Plan> = requests
                    .iter()
                    .map(|r| plan(&body, &uses, r, tol.linear).unwrap())
                    .collect();
                let routed = in_place(&body, &uses, &at_vertex, &requests, &plans);
                assert_eq!(routed, [0, 1], "both edges go in place");
                let what = format!("scale {k}, seam at {degrees}°, {size:?}");
                let rolled = construct(
                    &body,
                    &uses,
                    &at_vertex,
                    &requests,
                    plans.clone(),
                    &routed,
                    &tol,
                    None,
                )
                .unwrap_or_else(|f| panic!("{what}: in place: {:?}", f.error));
                let tools = build(&body, &uses, &at_vertex, plans, &tol, None)
                    .unwrap_or_else(|f| panic!("{what}: tools: {:?}", f.error));
                assert_eq!(check(&rolled.body, &tol), [], "{what}");
                let (a, b) = (
                    mass_properties(&rolled.body).unwrap(),
                    mass_properties(&tools.body).unwrap(),
                );
                let edges_long = length_of_edges(&tools.body);
                assert!(
                    (a.volume - b.volume).abs() <= tol.linear * b.area,
                    "{what}: volume {} against {}",
                    a.volume,
                    b.volume
                );
                assert!(
                    (a.area - b.area).abs() <= 2.0 * tol.linear * edges_long,
                    "{what}: area {} against {}",
                    a.area,
                    b.area
                );
                assert_eq!(
                    (
                        rolled.body.faces.len(),
                        rolled.body.edges.len(),
                        rolled.body.vertices.len()
                    ),
                    (
                        tools.body.faces.len(),
                        tools.body.edges.len(),
                        tools.body.vertices.len()
                    ),
                    "{what}: counts"
                );
            }
        }
    }
}

/// A block 20 × 30 × 10 with a pocket 3 deep in its top that ends in a
/// ramp (as `crates/engine/tests/blend_common` › `ramp_pocket` makes it
/// with a plane cut; here by booleans), at scale `k`: the pocket is the
/// part of x + z ≥ y ≥ 5 with 5 ≤ x ≤ 15 and 7 ≤ z ≤ 10 (405), so the
/// body is 6000 − 405 = 5595. Its rim along the wall x = 5, 10 long, ends
/// square against the wall y = 5 at (5, 5, 10) and at a slant in the
/// ramp, the plane x − y + z = 0, at (5, 15, 10). The body, the rim and
/// the wall below it.
fn ramp_pocket(k: f64, tol: &Tolerance) -> (Body, EdgeId, FaceId) {
    let at = |x: f64, y: f64, z: f64| Vec3::new(x * k, y * k, z * k);
    let base = primitives::block(&Frame::WORLD, 20.0 * k, 30.0 * k, 10.0 * k).unwrap();
    let pocket_frame = Frame::WORLD.at(at(5.0, 5.0, 7.0)).unwrap();
    let pocket = primitives::block(&pocket_frame, 10.0 * k, 25.0 * k, 5.0 * k).unwrap();
    // What lies on the side of the ramp's plane its normal (1, −1, 1)
    // points away from goes.
    let away = Frame::from_z(at(5.0, 15.0, 10.0), Vec3::new(-1.0, 1.0, -1.0)).unwrap();
    let big = 100.0 * k;
    let away = away.at(away.point(-big, -big, 0.0)).unwrap();
    let behind = primitives::block(&away, 2.0 * big, 2.0 * big, big).unwrap();
    let pocket = boolean(&pocket, &behind, BooleanOp::Subtract, tol)
        .unwrap()
        .body;
    let body = boolean(&base, &pocket, BooleanOp::Subtract, tol)
        .unwrap()
        .body;
    let middle = at(5.0, 10.0, 10.0);
    let rim = edge_at(&body, middle);
    let wall = faces_of(&edge_uses(&body), rim)
        .unwrap()
        .into_iter()
        .find(|f| outward(&body, *f, middle).unwrap().dot(Vec3::X) > 0.5)
        .unwrap();
    (body, rim, wall)
}

/// The rim of a pocket that ends in a ramp (`ramp_pocket`) chamfered and
/// rounded with sizes from 0.25 to three times its length. Below the
/// wall's height, 3, the blend is built and is the closed form: across
/// the rim the corner's section (the triangle u + w ≤ d for a chamfer of
/// d, u along the top and w down the wall; for a fillet of r the spandrel
/// outside the ball's circle about (r, r)) runs from the square end at
/// y = 5 to the ramp's plane, which it meets at y = 15 − u − w, so what
/// goes is 10 times the section's area less the integral of u + w over
/// it: 5 d² − d³/3, and 10 r² (1 − π/4) − 2 r³ (5/6 − π/4). From 3 on it
/// is too large for the wall, with 3 as the largest that fits; also from
/// the size on which the ramp's plane, cutting the tool where the rim
/// ends in it ([`trim`]), leaves nothing of its blend face: a chamfer of
/// 10 (both cut lines 10 past the plane at the corner, which slants back
/// 10 to the square end), a fillet of 10 / (2 − √2) = 17.0711 (the
/// middle of the arc the nearest). There the blend was a bug's words,
/// "lost track of an entity", until 2026-11-21 (the random designs'
/// seeds 109228 and 117254).
#[test]
fn a_blend_that_ends_in_a_slanted_plane_is_built_or_too_large_at_every_size() {
    let sizes = [
        (false, 0.25),
        (false, 1.0),
        (false, 2.999),
        (false, 3.0),
        (false, 3.001),
        (false, 9.999),
        (false, 10.0),
        (false, 10.001),
        (false, 20.0),
        (false, 30.0),
        (true, 0.25),
        (true, 2.999),
        (true, 3.0),
        (true, 3.001),
        (true, 17.07),
        (true, 17.08),
        (true, 30.0),
    ];
    for k in [1e-3, 1.0, 1e6] {
        let tol = tolerance(k);
        let (body, rim, wall) = ramp_pocket(k, &tol);
        for (round, s) in sizes {
            // The request of a size in model units.
            let asked = |value: f64| Request {
                edge: rim,
                first: None,
                size: if round {
                    Size::Radius(value)
                } else {
                    Size::Chamfer(ChamferSize::Distances {
                        first: value,
                        second: value,
                    })
                },
            };
            // What is built is the closed form, for a size `s` times `k`.
            let held = |made: &Blended, s: f64, what: &str| {
                assert_eq!(check(&made.body, &tol), [], "{what}");
                let gone = if round {
                    10.0 * s * s * (1.0 - PI / 4.0) - 2.0 * s * s * s * (5.0 / 6.0 - PI / 4.0)
                } else {
                    5.0 * s * s - s * s * s / 3.0
                };
                let expected = (5595.0 - gone) * k * k * k;
                let volume = mass_properties(&made.body).unwrap().volume;
                assert!(
                    (volume - expected).abs() <= 1e-9 * expected,
                    "{what}: volume {volume} against {expected}"
                );
            };
            let request = asked(s * k);
            let what = format!("scale {k}, {:?}", request.size);
            let made = blend(&body, &[request], &tol, None);
            if s < 3.0 {
                let made = made.unwrap_or_else(|e| panic!("{what}: {e:?}"));
                held(&made, s, &what);
                continue;
            }
            match made {
                Err(BlendError::TooLarge {
                    edge,
                    face,
                    largest,
                    shown,
                    ..
                }) => {
                    assert_eq!((edge, face), (rim, wall), "{what}");
                    if s == 3.0 {
                        // At the limit itself, which six digits do not
                        // tell from the size asked, a size just below it
                        // is given that builds as the number it is, and
                        // that the border comes to the wall's corners
                        // there (since 2026-12-08; until then the limit,
                        // "just below" which it fits: an expectation
                        // changed with the meaning of the number). That
                        // size is built here and is the closed form.
                        assert_eq!(shown, crate::Shown::HairCorner, "{what}");
                        assert!(
                            largest < 3.0 * k && largest > 3.0 * k - 2048.0 * tol.linear,
                            "{what}: {largest} is said to fit"
                        );
                        assert_eq!(crate::cut_below(largest, 9), largest, "{what}: {largest}");
                        let made = blend(&body, &[asked(largest)], &tol, None)
                            .unwrap_or_else(|e| panic!("{what}: at {largest}: {e:?}"));
                        held(&made, largest / k, &format!("{what} at {largest}"));
                        // And the limit is held to one tolerance as it was:
                        // a few tolerances past it the refusal gives it.
                        let past = 3.0 * k + 64.0 * tol.linear;
                        match blend(&body, &[asked(past)], &tol, None) {
                            Err(BlendError::TooLarge {
                                edge,
                                face,
                                largest,
                                shown: crate::Shown::Builds,
                                ..
                            }) => {
                                assert_eq!((edge, face), (rim, wall), "{what} at {past}");
                                assert!(
                                    (largest - 3.0 * k).abs() <= tol.linear,
                                    "{what} at {past}: the largest that fits is {largest}"
                                );
                            }
                            other => panic!("{what} at {past}: {:?}", other.map(|_| "built")),
                        }
                    } else {
                        assert_eq!(shown, crate::Shown::Builds, "{what}");
                        assert!(
                            (largest - 3.0 * k).abs() <= tol.linear,
                            "{what}: the largest that fits is {largest}"
                        );
                    }
                }
                Err(other) => panic!("{what}: {other:?}"),
                Ok(_) => panic!("{what}: built"),
            }
        }
    }
}

/// An arc the tools refuse at an end (the rim of a rod of radius 4 that a
/// block cuts off across y = 1, so the rim ends in the block's flat wall
/// at a slant), built in place two ways: as `blend` builds it since
/// 2026-12-08, behind the tools' refusal, with the exact face its section
/// sweeps about the rod's axis (a torus, a cone: `rolling::turning`), and
/// as the construction in place builds an arc otherwise (`rolling::blend`:
/// the face fitted through its sections, a spline, which is how an arc
/// beside a freeform edge is built). The same solid within the tolerance:
/// both sound, the volumes within twice the tolerance times the area, the
/// areas within twice the tolerance times the length of the edges, and
/// the one face a torus or a cone where the other is a spline.
#[test]
fn an_arc_built_as_its_rotation_is_the_solid_its_fitted_face_gives() {
    for k in SCALES {
        let tol = tolerance(k);
        let rod = primitives::cylinder(&Frame::WORLD, 4.0 * k, 3.0 * k).unwrap();
        let corner = Frame::WORLD
            .at(Vec3::new(-8.0 * k, -8.0 * k, -2.0 * k))
            .unwrap();
        let wall = primitives::block(&corner, 16.0 * k, 9.0 * k, 7.0 * k).unwrap();
        let body = boolean(&rod, &wall, BooleanOp::Union, &tol).unwrap().body;
        let rim = edge_at(&body, Vec3::new(0.0, 4.0 * k, 3.0 * k));
        let sizes = [
            (Size::Radius(k), "torus"),
            (
                Size::Chamfer(ChamferSize::Distances {
                    first: 0.8 * k,
                    second: 0.5 * k,
                }),
                "cone",
            ),
        ];
        for (size, kind) in sizes {
            let what = format!("scale {k}, {size:?}");
            let request = Request {
                edge: rim,
                first: None,
                size,
            };
            let exact =
                blend(&body, &[request], &tol, None).unwrap_or_else(|e| panic!("{what}: {e:?}"));
            let fitted = rolling::blend(&body, &[request], &tol)
                .unwrap_or_else(|e| panic!("{what}, fitted: {e:?}"));
            let face_of = |made: &Blended| {
                let faces: Vec<usize> = made
                    .faces
                    .iter()
                    .enumerate()
                    .filter(|(_, face)| matches!(face, Face::Blend(_)))
                    .map(|(i, _)| i)
                    .collect();
                assert_eq!(faces.len(), 1, "{what}: one blend face");
                made.body.faces[faces[0]].surface.kind()
            };
            assert_eq!(face_of(&exact), kind, "{what}");
            assert_eq!(face_of(&fitted), "nurbs surface", "{what}, fitted");
            assert_eq!(check(&exact.body, &tol), [], "{what}");
            assert_eq!(check(&fitted.body, &tol), [], "{what}, fitted");
            let (e, f) = (
                mass_properties(&exact.body).unwrap(),
                mass_properties(&fitted.body).unwrap(),
            );
            let length = length_of_edges(&exact.body);
            eprintln!(
                "{what}: the exact face's body and the fitted one's: volume {:.2e}, area {:.2e} of the bounds apart",
                (e.volume - f.volume).abs() / (2.0 * tol.linear * e.area),
                (e.area - f.area).abs() / (2.0 * tol.linear * length)
            );
            assert!(
                (e.volume - f.volume).abs() <= 2.0 * tol.linear * e.area,
                "{what}: volume {} against {} fitted",
                e.volume,
                f.volume
            );
            assert!(
                (e.area - f.area).abs() <= 2.0 * tol.linear * length,
                "{what}: area {} against {} fitted",
                e.area,
                f.area
            );
        }
    }
}

/// The refusal of an edge that goes on smoothly into an edge that is not
/// selected speaks of that edge in the words a message puts its name into
/// ([`crate::GOES_ON_INTO`]), and says what to do without a word about
/// sizes: no size mends it.
#[test]
fn the_refusal_of_an_edge_that_goes_on_speaks_of_the_edge_where_its_name_goes() {
    for kind in [Kind::Fillet, Kind::Chamfer] {
        let text = Reason::FreeGoesOn.text(kind);
        assert!(text.contains(crate::GOES_ON_INTO), "{text}");
        assert!(text.contains("the edges it continues in as well"), "{text}");
        assert!(!text.contains("smaller"), "{text}");
    }
}

/// The refusal of a blend too wide for the face at an end of its edge
/// speaks of that face in the words a message puts the face's name into
/// ([`crate::FACE_AT_END`]).
#[test]
fn the_too_wide_refusal_speaks_of_its_face_where_the_name_goes() {
    for kind in [Kind::Fillet, Kind::Chamfer] {
        let text = Reason::FreeEndWide.text(kind);
        assert!(text.contains(crate::FACE_AT_END), "{text}");
        assert!(
            text.contains(": that face is narrower there than"),
            "{text}"
        );
    }
}

/// What a blend in place took whole is gone from the body it leaves, and
/// the edges and faces after it are numbered anew: requests built on that
/// body are renamed through where its entities came from, a request of an
/// edge or a face it took whole is refused naming it, and a refusal met
/// on that body names the entities of the body the blend started from.
#[test]
fn requests_after_a_blend_in_place_follow_the_renumbering() {
    let body = crate::primitives::block(&craft3d_math::Frame::WORLD, 1.0, 1.0, 1.0).unwrap();
    // Edge 1 and face 1 were taken whole; face 2 now is a blend face.
    let rolled = Blended {
        body,
        faces: vec![
            Face::Kept(vec![FaceId(0)]),
            Face::Kept(vec![FaceId(2)]),
            Face::Blend(vec![0]),
        ],
        edges: vec![Some(EdgeId(0)), Some(EdgeId(2)), Some(EdgeId(3)), None],
        vertices: Vec::new(),
    };
    let request = |edge: u32, first: Option<u32>| Request {
        edge: EdgeId(edge),
        first: first.map(FaceId),
        size: Size::Radius(0.1),
    };
    let now = renamed(&rolled, &[request(3, Some(2)), request(0, None)]).unwrap();
    assert_eq!(now, [request(2, Some(1)), request(0, None)]);
    assert!(matches!(
        renamed(&rolled, &[request(1, None)]),
        Err(BlendError::Refused {
            edge: Some(EdgeId(1)),
            face: None,
            reason: Reason::TakenWhole
        })
    ));
    assert!(matches!(
        renamed(&rolled, &[request(2, Some(1))]),
        Err(BlendError::Refused {
            edge: Some(EdgeId(2)),
            face: Some(FaceId(1)),
            reason: Reason::TakenWhole
        })
    ));
    let before = rolled.body.clone();
    let too_large = |face: u32| BlendError::TooLarge {
        edge: EdgeId(2),
        face: FaceId(face),
        size: 1.0,
        largest: 0.5,
        shown: crate::Shown::Builds,
    };
    let named = named_before(&rolled, &before, &[], too_large(1));
    assert!(matches!(
        named,
        BlendError::TooLarge {
            edge: EdgeId(3),
            face: FaceId(2),
            ..
        }
    ));
    // A face the blend made (2) is never named by its number now: a size
    // too large names the request's own face, else the first of its edge.
    let named = named_before(&rolled, &before, &[request(3, Some(5))], too_large(2));
    assert!(matches!(
        named,
        BlendError::TooLarge {
            edge: EdgeId(3),
            face: FaceId(5),
            ..
        }
    ));
    let first_of_edge = edge_uses(&before)[3][0].face;
    let named = named_before(&rolled, &before, &[], too_large(2));
    assert!(matches!(named, BlendError::TooLarge { face, .. } if face == first_of_edge));
    // A refusal leaves out what has no name before the blend.
    let named = named_before(
        &rolled,
        &before,
        &[],
        BlendError::Refused {
            edge: Some(EdgeId(3)),
            face: Some(FaceId(2)),
            reason: Reason::Reaches,
        },
    );
    assert!(matches!(
        named,
        BlendError::Refused {
            edge: None,
            face: None,
            ..
        }
    ));
    // A boolean that failed at an edge the blend made says what it said.
    let named = named_before(
        &rolled,
        &before,
        &[],
        BlendError::Boolean {
            edge: EdgeId(3),
            error: Box::new(KernelError::InvalidSize {
                name: "test",
                value: 0.0,
            }),
            smaller_fails: false,
        },
    );
    assert!(matches!(
        named,
        BlendError::Kernel(KernelError::InvalidSize { .. })
    ));
}
