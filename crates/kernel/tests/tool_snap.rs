//! The snap of an operation's own tool booleans (tolerant modelling's
//! stage 3; the developer's decision of 2026-12-01, docs/decisions.md;
//! docs/design/blends.md › *A tool at the edge of tolerance*).
//!
//! A fillet, a chamfer and a shell whose tool ends 1.5 tolerances from a
//! face of the body (a second lump that stands there): the boolean that
//! cuts the tool refuses that at the edge of tolerance ("two faces between
//! half and twice the tolerance apart"), and until 2026-12-01 the
//! operation was refused with it. The numbers that put the tool there are
//! the kernel's own (how far a blend's tool goes on past the end of its
//! edge, how far a shell's hollow comes out through an open face), so the
//! operation now tries once more with that boolean at four times the
//! tolerance, where the tool touches the face, and what it builds is the
//! body the tool that touches gives: valid at the document's tolerance
//! with the tolerances its entities carry, free of self-intersection, and
//! of the closed form's volume within its area times the largest
//! tolerance recorded. Held at three scales and in a turned frame.
//!
//! Beside each: the same body with the lump 2.5 tolerances off, clear of
//! the band, which builds as it always did, without a loose entity; and
//! the body 1.5 tolerances off under a cap that allows no entity a
//! tolerance of its own (`loosest` at the document's tolerance), where no
//! snap is tried and the refusal is the one it was.
//!
//! A thicken has no such case on a body without loose entities: the faces
//! its two bodies are made of are moved by the offset, whose own check
//! refuses a face that comes within about twice the tolerance of another
//! part of the body before the boolean is asked
//! (`a_layer_beside_a_lump_is_the_offsets_to_refuse`); its boolean in the
//! band is held where it is called, in `kernel/src/loose_op.rs`'s tests.

// Test code: a failure in a helper is a failed test.
#![allow(clippy::unwrap_used, clippy::panic, clippy::indexing_slicing)]

mod boolean_common;

use boolean_common::{SCALES, boxed, mass, rod, tolerance};
use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::{BooleanOp, boolean};
use craft3d_kernel::chamfer::{ChamferEdge, ChamferSize, chamfer, chamfer_capped};
use craft3d_kernel::fillet::{FilletEdge, fillet, fillet_capped};
use craft3d_kernel::offset_face::Blends;
use craft3d_kernel::shell::{shell, shell_with_capped};
use craft3d_kernel::thicken::{Side, thicken};
use craft3d_math::{Transform, Vec3};
use craft3d_tess::{SelfCheckParams, body_self_intersections};
use craft3d_topo::{Body, EdgeId, FaceId, check, merge};
use std::f64::consts::PI;

/// Tolerances off: in the band (half to twice the tolerance), and clear
/// of it.
const IN_BAND: f64 = 1.5;
const CLEAR: f64 = 2.5;

fn frames(k: f64) -> [(&'static str, Transform); 2] {
    let turn = Transform::rotation(Vec3::new(0.4, -1.0, 0.7), 1.1)
        .unwrap()
        .then(&Transform::translation(Vec3::new(1.0, -2.0, 0.5) * k));
    [("upright", Transform::IDENTITY), ("turned", turn)]
}

/// `point` (given for scale 1) at scale `k`, moved by `map`.
fn at(map: &Transform, k: f64, point: [f64; 3]) -> Vec3 {
    map.point(Vec3::new(point[0] * k, point[1] * k, point[2] * k))
}

/// The edge whose middle is nearest `target`.
fn edge_at(body: &Body, target: Vec3) -> EdgeId {
    let (index, _) = body
        .edges
        .iter()
        .enumerate()
        .map(|(i, e)| {
            let p = e.curve.eval(0.5 * (e.range.0 + e.range.1));
            (i, p.distance(target))
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap();
    EdgeId(index as u32)
}

/// The faces that use `edge`, in ascending order.
fn faces_of(body: &Body, edge: EdgeId) -> Vec<FaceId> {
    let mut found = Vec::new();
    for (index, face) in body.faces.iter().enumerate() {
        let uses = face
            .loops
            .iter()
            .flat_map(|l| &body.loop_(*l).unwrap().coedges)
            .any(|c| c.edge == edge);
        if uses {
            found.push(FaceId(index as u32));
        }
    }
    found
}

/// The face the middles of whose edges lie nearest `target` together.
fn face_at(body: &Body, target: Vec3) -> FaceId {
    let (index, _) = body
        .faces
        .iter()
        .enumerate()
        .map(|(i, face)| {
            let far = face
                .loops
                .iter()
                .flat_map(|l| &body.loop_(*l).unwrap().coedges)
                .map(|c| {
                    let e = body.edge(c.edge).unwrap();
                    e.curve.eval(0.5 * (e.range.0 + e.range.1)).distance(target)
                })
                .fold(0.0_f64, f64::max);
            (i, far)
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap();
    FaceId(index as u32)
}

/// Whether `error` is an operation's refusal because its own boolean was
/// refused at the edge of tolerance.
fn tool_in_band(error: &KernelError) -> bool {
    let inner = match error {
        KernelError::FilletBoolean { error, .. }
        | KernelError::ChamferBoolean { error, .. }
        | KernelError::FaceOpBoolean { error, .. } => error,
        _ => return false,
    };
    matches!(
        inner.as_ref(),
        KernelError::Unsupported { reason, .. } if reason.ends_with("(at the edge of tolerance)")
    )
}

/// What a body built with the lump `gap` tolerances off must be, said as
/// what is wrong with it (nothing, when it holds): valid at the
/// document's tolerance with the tolerances it carries, free of
/// self-intersection, every tolerance recorded above the document's and
/// at most four times it, and its volume the closed form's (`volume`,
/// for scale 1) within its area times the largest of them. Clear of the
/// band it has no loose entity.
fn held(made: Result<Body, KernelError>, volume: f64, k: f64, gap: f64, what: &str) -> Vec<String> {
    let tol = tolerance(k);
    let body = match made {
        Ok(body) => body,
        Err(e) => return vec![format!("{what}: refused: {e}")],
    };
    let mut wrong = Vec::new();
    let defects = check(&body, &tol);
    if !defects.is_empty() {
        wrong.push(format!("{what}: invalid: {defects:?}"));
    }
    match body_self_intersections(&body, &SelfCheckParams::new(tol.linear)) {
        Ok(deep) if deep.certain_crossings == 0 => {}
        Ok(deep) => wrong.push(format!("{what}: crosses itself: {deep:?}")),
        Err(e) => wrong.push(format!("{what}: the deep check cannot run: {e:?}")),
    }
    let table = &body.tolerances;
    let given: Vec<f64> = table
        .vertices()
        .map(|(_, t)| t)
        .chain(table.edges().map(|(_, t)| t))
        .collect();
    for t in &given {
        if !(*t > tol.linear && *t <= 4.0 * tol.linear) {
            wrong.push(format!("{what}: an entity recorded at {t:e}"));
        }
    }
    if gap > 2.0 && !given.is_empty() {
        wrong.push(format!(
            "{what}: clear of the band, yet {} loose entities",
            given.len()
        ));
    }
    let largest = table.largest().unwrap_or(0.0);
    let m = mass(&body);
    let off = (m.volume - volume * k * k * k).abs();
    let bound = m.area * largest + 1e-9 * m.volume.abs();
    println!(
        "SNAP {what}: built, {} loose, largest {:.3} tolerances, volume off {off:e} of {bound:e} allowed",
        given.len(),
        largest / tol.linear
    );
    if off > bound {
        wrong.push(format!("{what}: volume off by {off:e}, allowed {bound:e}"));
    }
    wrong
}

/// A block 10 × 6 × 4 with a hole of radius 1 through its top (so the
/// edge along x between its top and its front, from (0, 0, 4) to
/// (10, 0, 4), is blended by a tool and the boolean, not in place), and a
/// second lump whose near face stands `gap` tolerances past where the
/// tool of a blend of size 1 on that edge ends: the tool goes on past the
/// end of its edge by its own size, to x = 11. Gives the body and the
/// edge.
fn drilled_block_and_lump(k: f64, gap: f64, map: &Transform) -> (Body, EdgeId) {
    let tol = tolerance(k);
    let block = boxed(k, [0.0, 0.0, 0.0], [10.0, 6.0, 4.0]);
    let hole = rod(k, [5.0, 4.0, -1.0], 1.0, 6.0);
    let drilled = boolean(&block, &hole, BooleanOp::Subtract, &tol)
        .unwrap()
        .body;
    let x = 11.0 + gap * 1e-6;
    let lump = boxed(k, [x, -2.0, -2.0], [x + 4.0, 8.0, 6.0]);
    let body = merge(&[&drilled, &lump])
        .unwrap()
        .0
        .transformed(map)
        .unwrap();
    assert_eq!(check(&body, &tol), [], "the body given");
    let edge = edge_at(&body, at(map, k, [5.0, 0.0, 4.0]));
    (body, edge)
}

/// The drilled block and the lump, their volume at scale 1.
const DRILLED_AND_LUMP: f64 = 240.0 - 4.0 * PI + 320.0;

#[test]
fn a_chamfer_whose_tool_ends_beside_a_lump() {
    let mut wrong = Vec::new();
    for k in SCALES {
        let tol = tolerance(k);
        for (frame, map) in frames(k) {
            for gap in [IN_BAND, CLEAR] {
                let what = format!("chamfer, scale {k}, {frame}, {gap} tolerances off");
                let (body, edge) = drilled_block_and_lump(k, gap, &map);
                let edges = [ChamferEdge {
                    edge,
                    first: faces_of(&body, edge)[0],
                    size: ChamferSize::Distances {
                        first: k,
                        second: k,
                    },
                }];
                // The prism 1 × 1 / 2 along the edge of 10 is gone.
                let made = chamfer(&body, &edges, &tol).map(|r| r.body);
                wrong.extend(held(made, DRILLED_AND_LUMP - 5.0, k, gap, &what));
                // No entity may be looser than the document's tolerance:
                // no snap, and in the band the refusal it was.
                let capped = chamfer_capped(&body, &edges, &tol, Some(tol.linear));
                match (gap < 2.0, &capped) {
                    (true, Err(e)) if tool_in_band(e) => {}
                    (false, Ok(r)) if !r.body.is_tolerant() => {}
                    _ => wrong.push(format!("{what}: under a cap at the tolerance: {capped:?}")),
                }
            }
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

#[test]
fn a_fillet_whose_tool_ends_beside_a_lump() {
    let mut wrong = Vec::new();
    for k in SCALES {
        let tol = tolerance(k);
        for (frame, map) in frames(k) {
            for gap in [IN_BAND, CLEAR] {
                let what = format!("fillet, scale {k}, {frame}, {gap} tolerances off");
                let (body, edge) = drilled_block_and_lump(k, gap, &map);
                let edges = [FilletEdge { edge, radius: k }];
                // What a ball of radius 1 leaves of the corner along the
                // edge of 10 is gone: (1 − π/4) · 10.
                let gone = (1.0 - 0.25 * PI) * 10.0;
                let made = fillet(&body, &edges, &tol).map(|r| r.body);
                wrong.extend(held(made, DRILLED_AND_LUMP - gone, k, gap, &what));
                let capped = fillet_capped(&body, &edges, &tol, Some(tol.linear));
                match (gap < 2.0, &capped) {
                    (true, Err(e)) if tool_in_band(e) => {}
                    (false, Ok(r)) if !r.body.is_tolerant() => {}
                    _ => wrong.push(format!("{what}: under a cap at the tolerance: {capped:?}")),
                }
            }
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

#[test]
fn a_shell_whose_hollow_comes_out_beside_a_lump() {
    let mut wrong = Vec::new();
    for k in SCALES {
        let tol = tolerance(k);
        for (frame, map) in frames(k) {
            for gap in [IN_BAND, CLEAR] {
                let what = format!("shell, scale {k}, {frame}, {gap} tolerances off");
                // A block 10 × 4 × 4 open at its face x = 10, with walls
                // of 1: its hollow comes out through that face by the
                // thickness, to x = 11, and a lump 4 × 8 × 8 stands `gap`
                // tolerances past that.
                let block = boxed(k, [0.0, 0.0, 0.0], [10.0, 4.0, 4.0]);
                let x = 11.0 + gap * 1e-6;
                let lump = boxed(k, [x, -2.0, -2.0], [x + 4.0, 6.0, 6.0]);
                let body = merge(&[&block, &lump])
                    .unwrap()
                    .0
                    .transformed(&map)
                    .unwrap();
                let open = [face_at(&body, at(&map, k, [10.0, 2.0, 2.0]))];
                // The block less its hollow 9 × 2 × 2, and the lump less
                // its cavity 2 × 6 × 6.
                let volume = (160.0 - 36.0) + (256.0 - 72.0);
                let made = shell(&body, k, &open, &tol).map(|r| r.body);
                wrong.extend(held(made, volume, k, gap, &what));
                let capped =
                    shell_with_capped(&body, k, &open, &Blends::default(), &tol, Some(tol.linear));
                match (gap < 2.0, &capped) {
                    (true, Err(e)) if tool_in_band(e) => {}
                    (false, Ok(r)) if !r.body.is_tolerant() => {}
                    _ => wrong.push(format!("{what}: under a cap at the tolerance: {capped:?}")),
                }
            }
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// A thicken's two bodies are the body with faces moved, and moving a
/// face refuses one that comes within about twice the tolerance of
/// another part of the body (`KernelError::FaceOpTooFar`), before the
/// boolean of the two is asked: a block 10 × 4 × 4 whose top is given a
/// layer of 1 outside, with a lump beside where its side is continued,
/// 1.5 tolerances off, is refused by the offset, as it was before the
/// snap, and 2.5 tolerances off the layer is the plate 10 × 4 × 1.
#[test]
fn a_layer_beside_a_lump_is_the_offsets_to_refuse() {
    for k in SCALES {
        let tol = tolerance(k);
        for (frame, map) in frames(k) {
            let given = |gap: f64| {
                let block = boxed(k, [0.0, 0.0, 0.0], [10.0, 4.0, 4.0]);
                let x = 10.0 + gap * 1e-6;
                let lump = boxed(k, [x, -2.0, 4.5], [x + 4.0, 6.0, 7.5]);
                let body = merge(&[&block, &lump])
                    .unwrap()
                    .0
                    .transformed(&map)
                    .unwrap();
                let top = face_at(&body, at(&map, k, [5.0, 2.0, 4.0]));
                (body, top)
            };
            let (body, top) = given(IN_BAND);
            let refused = thicken(&body, &[top], k, Side::Outside, &tol);
            assert!(
                matches!(refused, Err(KernelError::FaceOpTooFar { .. })),
                "scale {k}, {frame}: {refused:?}"
            );
            let (body, top) = given(CLEAR);
            let made = thicken(&body, &[top], k, Side::Outside, &tol).map(|r| r.body);
            let what = format!("thicken, scale {k}, {frame}, {CLEAR} tolerances off");
            let wrong = held(made, 40.0, k, CLEAR, &what);
            assert!(wrong.is_empty(), "{}", wrong.join("\n"));
        }
    }
}
