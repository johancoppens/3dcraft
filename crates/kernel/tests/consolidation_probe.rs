//! A probe, not a test to keep (the consolidation of 2026-11-28, item 1,
//! step (a)): the copies of the distance, box and adjacency primitives as
//! they were on main bb8748ac, written out verbatim, against their one
//! home in `craft3d_math` and `craft3d_topo` as the kernel and `geom` now
//! call it, bit for bit, on random, wild and degenerate inputs. It is
//! removed in the commit after the Check that runs it; the copies live
//! only here and in git history.

// Test code: a failure in a helper is a failed test.
#![allow(clippy::unwrap_used, clippy::panic, clippy::indexing_slicing)]

use craft3d_kernel::boolean::{BooleanOp, boolean};
use craft3d_kernel::primitives;
use craft3d_math::planar;
use craft3d_math::segment::{
    nearest_params, nearest_points, nearest_points_unbranched, point_segment, segment_gap,
    segments_apart,
};
use craft3d_math::{Bbox3, Frame, Portable, Tolerance, Vec3};
use craft3d_topo::{Body, Coedge, EdgeId, FaceId, LoopId, VertexId};
use std::collections::BTreeSet;

// ---- The copies as they were (bb8748ac), verbatim but for their names. ----

/// `boolean/near.rs` `point_segment`.
fn old_near_point_segment(p: Vec3, s0: Vec3, s1: Vec3) -> f64 {
    let (w, d) = (p - s0, s1 - s0);
    if !(w.is_finite() && d.is_finite()) {
        return f64::NAN;
    }
    let (wd, dd) = (w.dot(d), d.dot(d));
    let t = if wd.is_finite() && dd.is_finite() {
        if dd > 0.0 {
            (wd / dd).clamp(0.0, 1.0)
        } else {
            0.0
        }
    } else {
        let m = [w.y, w.z, d.x, d.y, d.z]
            .into_iter()
            .fold(w.x.abs(), |most, v| most.max(v.abs()));
        let scaled = |v: Vec3| Vec3::new(v.x / m, v.y / m, v.z / m);
        let (w, d) = (scaled(w), scaled(d));
        let dd = d.dot(d);
        if dd > 0.0 {
            (w.dot(d) / dd).clamp(0.0, 1.0)
        } else {
            0.0
        }
    };
    p.distance(s0 + d * t)
}

/// `boolean/near.rs` `segment_gap`.
fn old_near_segment_gap(a0: Vec3, a1: Vec3, b0: Vec3, b1: Vec3) -> f64 {
    if !(a0.is_finite() && a1.is_finite() && b0.is_finite() && b1.is_finite()) {
        return 0.0;
    }
    let to = old_near_point_segment;
    let ends = [
        to(a0, b0, b1),
        to(a1, b0, b1),
        to(b0, a0, a1),
        to(b1, a0, a1),
    ];
    if ends.iter().any(|d| d.is_nan()) {
        return 0.0;
    }
    let [e0, e1, e2, e3] = ends;
    let mut gap = e0.min(e1).min(e2).min(e3);
    let (d1, d2) = (a1 - a0, b1 - b0);
    let n = d1.cross(d2);
    let length = n.length();
    if length > 0.0 {
        let r = a0 - b0;
        let error = 16.0 * f64::EPSILON * r.length() * d1.length() * d2.length();
        let lines = (r.dot(n).abs() - error) / length;
        gap = gap.min(lines.max(0.0));
    }
    if gap.is_finite() { gap } else { 0.0 }
}

/// `boolean/near.rs` `segments`.
fn old_near_segments(p0: Vec3, p1: Vec3, q0: Vec3, q1: Vec3) -> Option<(f64, f64)> {
    let d1 = p1 - p0;
    let d2 = q1 - q0;
    let r = p0 - q0;
    let a = d1.dot(d1);
    let e = d2.dot(d2);
    let f = d2.dot(r);
    if !(a > 0.0 && e > 0.0) {
        return None;
    }
    let c = d1.dot(r);
    let b = d1.dot(d2);
    let denom = a * e - b * b;
    let mut s = if denom > 1e-14 * a * e {
        ((b * f - c * e) / denom).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let mut t = (b * s + f) / e;
    if t < 0.0 {
        t = 0.0;
        s = (-c / a).clamp(0.0, 1.0);
    } else if t > 1.0 {
        t = 1.0;
        s = ((b - c) / a).clamp(0.0, 1.0);
    }
    (s.is_finite() && t.is_finite()).then_some((s, t))
}

/// `boolean/near.rs` `box_gap`.
fn old_near_box_gap(a: Vec3, b: Vec3, lo: Vec3, hi: Vec3) -> f64 {
    if !(a.is_finite() && b.is_finite() && lo.is_finite() && hi.is_finite()) {
        return 0.0;
    }
    let (s_lo, s_hi) = (a.min(b), a.max(b));
    let apart = |s0: f64, s1: f64, b0: f64, b1: f64| (b0 - s1).max(s0 - b1).max(0.0);
    let gap = Vec3::new(
        apart(s_lo.x, s_hi.x, lo.x, hi.x),
        apart(s_lo.y, s_hi.y, lo.y, hi.y),
        apart(s_lo.z, s_hi.z, lo.z, hi.z),
    )
    .length();
    if gap.is_finite() { gap } else { 0.0 }
}

/// `boolean/near.rs` `box_gap` as it is now.
fn new_near_box_gap(a: Vec3, b: Vec3, lo: Vec3, hi: Vec3) -> f64 {
    if !(a.is_finite() && b.is_finite() && lo.is_finite() && hi.is_finite()) {
        return 0.0;
    }
    let gap = Bbox3::from_corners(a.min(b), a.max(b)).gap(&Bbox3::from_corners(lo, hi));
    if gap.is_finite() { gap } else { 0.0 }
}

/// `boolean/section.rs` `segments_apart`.
fn old_section_segments_apart(a: (Vec3, Vec3), b: (Vec3, Vec3)) -> f64 {
    let to_segment = |p: Vec3, (s0, s1): (Vec3, Vec3)| {
        let d = s1 - s0;
        let len2 = d.dot(d);
        let t = if len2 > 0.0 {
            ((p - s0).dot(d) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        p.distance(s0 + d * t)
    };
    let mut best = to_segment(a.0, b)
        .min(to_segment(a.1, b))
        .min(to_segment(b.0, a))
        .min(to_segment(b.1, a));
    let (u, v, w) = (a.1 - a.0, b.1 - b.0, a.0 - b.0);
    let (uu, uv, vv, uw, vw) = (u.dot(u), u.dot(v), v.dot(v), u.dot(w), v.dot(w));
    let det = uu * vv - uv * uv;
    if det > 0.0 {
        let s = ((uv * vw - vv * uw) / det).clamp(0.0, 1.0);
        let t = ((uu * vw - uv * uw) / det).clamp(0.0, 1.0);
        best = best.min((a.0 + u * s).distance(b.0 + v * t));
    }
    if [a.0, a.1, b.0, b.1].iter().any(|p| !p.is_finite()) {
        return f64::NAN;
    }
    best
}

/// `tweak/passes.rs` `segments`.
fn old_passes_segments(p0: Vec3, p1: Vec3, q0: Vec3, q1: Vec3) -> (f64, f64, f64) {
    let (d1, d2, r) = (p1 - p0, q1 - q0, p0 - q0);
    let (a, e, f) = (d1.dot(d1), d2.dot(d2), d2.dot(r));
    let (s, t);
    if a <= 0.0 && e <= 0.0 {
        (s, t) = (0.0, 0.0);
    } else if a <= 0.0 {
        s = 0.0;
        t = (f / e).clamp(0.0, 1.0);
    } else {
        let c = d1.dot(r);
        if e <= 0.0 {
            t = 0.0;
            s = (-c / a).clamp(0.0, 1.0);
        } else {
            let b = d1.dot(d2);
            let denominator = a * e - b * b;
            let mut along = if denominator > 0.0 {
                ((b * f - c * e) / denominator).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut across = (b * along + f) / e;
            if across < 0.0 {
                across = 0.0;
                along = (-c / a).clamp(0.0, 1.0);
            } else if across > 1.0 {
                across = 1.0;
                along = ((b - c) / a).clamp(0.0, 1.0);
            }
            (s, t) = (along, across);
        }
    }
    let gap = (p0 + d1 * s).distance(q0 + d2 * t);
    (s, t, gap)
}

/// `geom/src/certify.rs` `segments`.
fn old_certify_segments(a0: Vec3, a1: Vec3, b0: Vec3, b1: Vec3) -> (f64, f64, f64) {
    let (d1, d2, r) = (a1 - a0, b1 - b0, a0 - b0);
    let (a, e, f) = (d1.dot(d1), d2.dot(d2), d2.dot(r));
    let (c, b) = (d1.dot(r), d1.dot(d2));
    let denominator = a * e - b * b;
    let mut s = if denominator > 0.0 {
        ((b * f - c * e) / denominator).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let mut t = if e > 0.0 { (b * s + f) / e } else { 0.0 };
    if t < 0.0 {
        t = 0.0;
        s = if a > 0.0 {
            (-c / a).clamp(0.0, 1.0)
        } else {
            0.0
        };
    } else if t > 1.0 {
        t = 1.0;
        s = if a > 0.0 {
            ((b - c) / a).clamp(0.0, 1.0)
        } else {
            0.0
        };
    }
    ((a0 + d1 * s).distance(b0 + d2 * t), s, t)
}

/// `geom/src/certify.rs` `box_distance`.
fn old_certify_box_distance((a0, a1): (Vec3, Vec3), (b0, b1): (Vec3, Vec3)) -> f64 {
    let gap = |lo_a: f64, hi_a: f64, lo_b: f64, hi_b: f64| (lo_b - hi_a).max(lo_a - hi_b).max(0.0);
    Vec3::new(
        gap(a0.x, a1.x, b0.x, b1.x),
        gap(a0.y, a1.y, b0.y, b1.y),
        gap(a0.z, a1.z, b0.z, b1.z),
    )
    .length()
}

/// `boolean/freeform.rs` `box_distance`.
fn old_freeform_box_distance(bbox: &Bbox3, p: Vec3) -> f64 {
    let Some((lo, hi)) = bbox.corners() else {
        return f64::INFINITY;
    };
    let d = Vec3::new(
        (lo.x - p.x).max(p.x - hi.x).max(0.0),
        (lo.y - p.y).max(p.y - hi.y).max(0.0),
        (lo.z - p.z).max(p.z - hi.z).max(0.0),
    );
    d.length()
}

/// `boolean/verify.rs` `gap`.
fn old_verify_gap(a: &Bbox3, b: &Bbox3) -> f64 {
    let (Some((a0, a1)), Some((b0, b1))) = (a.corners(), b.corners()) else {
        return f64::INFINITY;
    };
    let along = |a0: f64, a1: f64, b0: f64, b1: f64| (b0 - a1).max(a0 - b1).max(0.0);
    Vec3::new(
        along(a0.x, a1.x, b0.x, b1.x),
        along(a0.y, a1.y, b0.y, b1.y),
        along(a0.z, a1.z, b0.z, b1.z),
    )
    .length()
}

/// `boolean/outline.rs` `boxes_meet`.
fn old_outline_boxes_meet(a: &Bbox3, b: &Bbox3, margin: f64) -> bool {
    let (Some((alo, ahi)), Some((blo, bhi))) = (a.corners(), b.corners()) else {
        return false;
    };
    alo.x <= bhi.x + margin
        && blo.x <= ahi.x + margin
        && alo.y <= bhi.y + margin
        && blo.y <= ahi.y + margin
        && alo.z <= bhi.z + margin
        && blo.z <= ahi.z + margin
}

/// `tweak/passes.rs`, `origami/collide.rs` and `origami/thick.rs`
/// `boxes_meet` (one text).
fn old_passes_boxes_meet(a: &Bbox3, b: &Bbox3) -> bool {
    match (a.corners(), b.corners()) {
        (Some((alo, ahi)), Some((blo, bhi))) => {
            alo.x <= bhi.x
                && blo.x <= ahi.x
                && alo.y <= bhi.y
                && blo.y <= ahi.y
                && alo.z <= bhi.z
                && blo.z <= ahi.z
        }
        _ => false,
    }
}

/// `tweak/passes.rs` `boxes_near`, its paths as their corners.
fn old_passes_boxes_near(a: (Vec3, Vec3), b: (Vec3, Vec3), reach: f64) -> bool {
    let (a_lo, a_hi) = a;
    let (b_lo, b_hi) = b;
    a_lo.x <= b_hi.x + reach
        && b_lo.x <= a_hi.x + reach
        && a_lo.y <= b_hi.y + reach
        && b_lo.y <= a_hi.y + reach
        && a_lo.z <= b_hi.z + reach
        && b_lo.z <= a_hi.z + reach
}

/// `boolean/contact.rs` `boxes_meet`.
fn old_contact_boxes_meet(a: &Body, b: &Body, margin: f64) -> bool {
    let corners = |body: &Body| body.bbox().ok().as_ref().and_then(Bbox3::corners);
    let (Some((alo, ahi)), Some((blo, bhi))) = (corners(a), corners(b)) else {
        return true;
    };
    alo.x <= bhi.x + margin
        && blo.x <= ahi.x + margin
        && alo.y <= bhi.y + margin
        && blo.y <= ahi.y + margin
        && alo.z <= bhi.z + margin
        && blo.z <= ahi.z + margin
}

/// `boolean/contact.rs` `boxes_meet` as it is now.
fn new_contact_boxes_meet(a: &Body, b: &Body, margin: f64) -> bool {
    let boxed = |body: &Body| body.bbox().ok().filter(|b| !b.is_empty());
    let (Some(a), Some(b)) = (boxed(a), boxed(b)) else {
        return true;
    };
    a.meets(&b, margin)
}

type P2 = [f64; 2];

/// `spline2.rs`'s helpers.
mod spline2 {
    use super::P2;
    use craft3d_math::Portable;

    pub fn sub(a: P2, b: P2) -> P2 {
        [a[0] - b[0], a[1] - b[1]]
    }
    pub fn lerp(a: P2, b: P2, t: f64) -> P2 {
        [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
    }
    pub fn dot(a: P2, b: P2) -> f64 {
        a[0] * b[0] + a[1] * b[1]
    }
    pub fn distance(a: P2, b: P2) -> f64 {
        (a[0] - b[0]).phypot(a[1] - b[1])
    }
}

/// `spline2.rs` `point_segment`.
fn old_spline2_point_segment(p: P2, a: P2, b: P2) -> f64 {
    use spline2::{distance, dot, lerp, sub};
    let (w, d) = (sub(p, a), sub(b, a));
    let (wd, l2) = (dot(w, d), dot(d, d));
    let t = if wd.is_finite() && l2.is_finite() {
        if l2 > 0.0 {
            (wd / l2).clamp(0.0, 1.0)
        } else {
            0.0
        }
    } else {
        let m = w[0].abs().max(w[1].abs()).max(d[0].abs()).max(d[1].abs());
        let (w, d) = ([w[0] / m, w[1] / m], [d[0] / m, d[1] / m]);
        let l2 = dot(d, d);
        if l2 > 0.0 {
            (dot(w, d) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        }
    };
    distance(p, lerp(a, b, t))
}

/// `spline2.rs` `segment_segment`.
fn old_spline2_segment_segment(a: P2, b: P2, c: P2, d: P2) -> f64 {
    use spline2::sub;
    let point_segment = old_spline2_point_segment;
    let side = |p: P2, q: P2, r: P2| {
        let (u, v) = (sub(q, p), sub(r, p));
        u[0] * v[1] - u[1] * v[0]
    };
    let (d1, d2) = (side(a, b, c), side(a, b, d));
    let (d3, d4) = (side(c, d, a), side(c, d, b));
    if d1 * d2 < 0.0 && d3 * d4 < 0.0 {
        return 0.0;
    }
    point_segment(a, c, d)
        .min(point_segment(b, c, d))
        .min(point_segment(c, a, b))
        .min(point_segment(d, a, b))
}

/// `spline2.rs` `box_gap`.
fn old_spline2_box_gap(a: [f64; 4], b: [f64; 4]) -> f64 {
    let dx = (b[0] - a[2]).max(a[0] - b[2]).max(0.0);
    let dy = (b[1] - a[3]).max(a[1] - b[3]).max(0.0);
    dx.phypot(dy)
}

/// `profile.rs`'s and `sheetmetal.rs`'s helpers.
mod sheet {
    use super::P2;
    use craft3d_math::Portable;

    pub fn sub(a: P2, b: P2) -> P2 {
        [a[0] - b[0], a[1] - b[1]]
    }
    pub fn add(a: P2, b: P2) -> P2 {
        [a[0] + b[0], a[1] + b[1]]
    }
    pub fn scale(a: P2, s: f64) -> P2 {
        [a[0] * s, a[1] * s]
    }
    pub fn dot(a: P2, b: P2) -> f64 {
        a[0] * b[0] + a[1] * b[1]
    }
    fn length(a: P2) -> f64 {
        a[0].phypot(a[1])
    }
    pub fn distance(a: P2, b: P2) -> f64 {
        length(sub(a, b))
    }
}

/// `sheetmetal.rs` `point_to_segment`.
fn old_sheetmetal_point_to_segment(p: P2, a: P2, b: P2) -> (f64, P2) {
    use sheet::{add, distance, dot, scale, sub};
    let d = sub(b, a);
    let l2 = dot(d, d);
    let t = if l2 > 0.0 {
        (dot(sub(p, a), d) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let q = add(a, scale(d, t));
    (distance(p, q), q)
}

/// `sheetmetal/jog.rs` `segment_distance`'s `leg`.
fn old_jog_leg(p: P2, a: P2, b: P2) -> f64 {
    use sheet::{add, distance, dot, scale, sub};
    let ab = sub(b, a);
    let l2 = dot(ab, ab);
    let t = if l2 > 0.0 {
        (dot(sub(p, a), ab) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    distance(p, add(a, scale(ab, t)))
}

/// `boolean/section/itself.rs` `corners`.
fn old_itself_corners(body: &Body) -> Vec<Vec<VertexId>> {
    body.faces
        .iter()
        .map(|face| {
            let mut found: Vec<VertexId> = face
                .loops
                .iter()
                .filter_map(|&l| body.loop_(l))
                .flat_map(|l| &l.coedges)
                .filter_map(|c| body.edge(c.edge))
                .flat_map(|e| [e.start, e.end])
                .collect();
            found.sort_unstable();
            found.dedup();
            found
        })
        .collect()
}

/// `boolean/near.rs` `Topo::ensure_vertices`'s list.
fn old_near_vertices(body: &Body, f: u32) -> Vec<u32> {
    let mut out = Vec::new();
    if let Some(face) = body.faces.get(f as usize) {
        for l in &face.loops {
            let Some(lp) = body.loop_(*l) else {
                continue;
            };
            for c in &lp.coedges {
                if let Some(edge) = body.edge(c.edge) {
                    out.push(edge.start.0);
                    out.push(edge.end.0);
                }
            }
        }
    }
    out.sort_unstable();
    out.dedup();
    out
}

/// `boolean/near.rs` `Topo::ensure_edges`'s list.
fn old_near_edges(body: &Body, f: u32) -> Vec<u32> {
    let mut out: Vec<u32> = body
        .faces
        .get(f as usize)
        .into_iter()
        .flat_map(|face| &face.loops)
        .filter_map(|l| body.loop_(*l))
        .flat_map(|lp| lp.coedges.iter().map(|c| c.edge.0))
        .collect();
    out.sort_unstable();
    out.dedup();
    out
}

/// `boolean/mod.rs` `within_a_shell`'s `parts_of`.
fn old_parts_of(body: &Body, f: usize) -> (Vec<u32>, Vec<u32>) {
    let face_id = |index: usize| FaceId(u32::try_from(index).unwrap_or(u32::MAX));
    let mut vertices = Vec::new();
    let mut edges = Vec::new();
    let coedges = body
        .face(face_id(f))
        .into_iter()
        .flat_map(|face| &face.loops)
        .filter_map(|l| body.loop_(*l))
        .flat_map(|l| &l.coedges);
    for coedge in coedges {
        edges.push(coedge.edge.0);
        if let Some(edge) = body.edge(coedge.edge) {
            vertices.extend([edge.start.0, edge.end.0]);
        }
    }
    for list in [&mut vertices, &mut edges] {
        list.sort_unstable();
        list.dedup();
    }
    (vertices, edges)
}

/// `tweak.rs` `face_vertices`.
fn old_tweak_face_vertices(body: &Body, face: FaceId) -> BTreeSet<VertexId> {
    body.face(face)
        .into_iter()
        .flat_map(|f| &f.loops)
        .filter_map(|l| body.loop_(*l))
        .flat_map(|l| &l.coedges)
        .filter_map(|c| body.edge(c.edge))
        .flat_map(|e| [e.start, e.end])
        .collect()
}

/// `boolean/section.rs` `Solid::edges_of`.
fn old_section_edges_of(body: &Body, face: usize) -> Vec<EdgeId> {
    let mut edges = BTreeSet::new();
    if let Some(f) = body.faces.get(face) {
        for loop_ in f.loops.iter().filter_map(|&l| body.loop_(l)) {
            edges.extend(loop_.coedges.iter().map(|c| c.edge));
        }
    }
    edges.into_iter().collect()
}

/// `boolean/near.rs` and `boolean/section/itself.rs` `share` (one text).
fn old_share(a: &[u32], b: &[u32]) -> bool {
    let (few, many) = if a.len() <= b.len() { (a, b) } else { (b, a) };
    few.iter().any(|v| many.binary_search(v).is_ok())
}

/// `boolean/near.rs` and `boolean/mod.rs` `common` (one text).
fn old_common(a: &[u32], b: &[u32]) -> Vec<u32> {
    let (mut i, mut j, mut out) = (0, 0, Vec::new());
    while let (Some(&x), Some(&y)) = (a.get(i), b.get(j)) {
        match x.cmp(&y) {
            std::cmp::Ordering::Less => i += 1,
            std::cmp::Ordering::Greater => j += 1,
            std::cmp::Ordering::Equal => {
                out.push(x);
                i += 1;
                j += 1;
            }
        }
    }
    out
}

// ---- Inputs. ----

fn next(state: &mut u64) -> u64 {
    *state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
    let mut z = *state;
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

fn unit(state: &mut u64) -> f64 {
    (next(state) >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
}

const SPECIAL: [f64; 14] = [
    0.0,
    -0.0,
    f64::INFINITY,
    f64::NEG_INFINITY,
    f64::NAN,
    f64::MIN_POSITIVE,
    5e-324,
    -5e-324,
    f64::MAX,
    -f64::MAX,
    1.0,
    -1.0,
    1.3e154,
    -1.5e308,
];

const SCALES: [f64; 15] = [
    1e-300, 1e-160, 1e-150, 1e-8, 1e-3, 1.0, 1.0, 1.0, 1e3, 1e6, 1e150, 1.3e154, 1e155, 1e200,
    1e300,
];

/// A number: wild (a special value), a small integer, or a scaled one.
fn wild(state: &mut u64) -> f64 {
    let r = next(state);
    match r % 8 {
        0 => SPECIAL[(r >> 8) as usize % SPECIAL.len()],
        1 | 2 => ((r >> 8) % 9) as f64 - 4.0,
        _ => unit(state) * SCALES[(r >> 8) as usize % SCALES.len()],
    }
}

/// Four points: of one scale about one centre (the usual case), wild
/// coordinates, or a degenerate arrangement of the usual case.
fn four(state: &mut u64) -> [Vec3; 4] {
    let mode = next(state) % 8;
    let k = SCALES[next(state) as usize % SCALES.len()];
    let centre = Vec3::new(unit(state), unit(state), unit(state)) * (k * 100.0);
    let point = |s: &mut u64| centre + Vec3::new(unit(s), unit(s), unit(s)) * k;
    let [p0, p1, q0, q1] = [point(state), point(state), point(state), point(state)];
    match mode {
        0 | 1 | 2 => [p0, p1, q0, q1],
        3 => {
            let w = |s: &mut u64| Vec3::new(wild(s), wild(s), wild(s));
            [w(state), w(state), w(state), w(state)]
        }
        _ => {
            let d = p1 - p0;
            match next(state) % 9 {
                0 => [p0, p0, q0, q1],
                1 => [p0, p1, q0, q0],
                2 => [p0, p0, q0, q0],
                3 => [p0, p1, q0, q0 + d],
                4 => [p0, p1, q0, q0 + d * -2.5],
                5 => [p0, p1, p0, q1],
                6 => [p0, p1, p0 + d * unit(state), p0 + d * (1.0 + unit(state))],
                7 => {
                    let tiny = Vec3::new(unit(state), unit(state), unit(state)) * (k * 1e-9);
                    [p0, p1, q0, q0 + d * (1.0 + 1e-9) + tiny]
                }
                _ => [p0, p1, p0, p1],
            }
        }
    }
}

/// Whether two numbers are the same bits; two numbers that are not
/// numbers whose bits differ are counted apart (they cannot move an
/// answer, but would say an operation moved).
fn same(a: f64, b: f64, nan_bits: &mut u64) -> bool {
    if a.to_bits() == b.to_bits() {
        return true;
    }
    if a.is_nan() && b.is_nan() {
        *nan_bits += 1;
        return true;
    }
    false
}

const CASES: usize = 1 << 20;

/// The 3D segment copies against their one home.
#[test]
fn the_segments_in_space_give_the_bits_of_their_copies() {
    let mut state = 20_261_128_u64;
    let mut nan_bits = 0;
    for case in 0..CASES {
        let [p0, p1, q0, q1] = four(&mut state);
        let pts = (p0, p1, q0, q1);
        let a = old_near_point_segment(p0, q0, q1);
        let b = point_segment(p0, q0, q1);
        assert!(
            same(a, b, &mut nan_bits),
            "{case} point_segment {pts:?}: {a:e} {b:e}"
        );
        let a = old_near_segment_gap(p0, p1, q0, q1);
        let b = segment_gap(p0, p1, q0, q1);
        assert!(
            same(a, b, &mut nan_bits),
            "{case} segment_gap {pts:?}: {a:e} {b:e}"
        );
        let a = old_near_segments(p0, p1, q0, q1);
        let b = nearest_params(p0, p1, q0, q1);
        match (a, b) {
            (None, None) => {}
            (Some((s1, t1)), Some((s2, t2))) => assert!(
                same(s1, s2, &mut nan_bits) && same(t1, t2, &mut nan_bits),
                "{case} nearest_params {pts:?}: {a:?} {b:?}"
            ),
            _ => panic!("{case} nearest_params {pts:?}: {a:?} {b:?}"),
        }
        let a = old_section_segments_apart((p0, p1), (q0, q1));
        let b = segments_apart((p0, p1), (q0, q1));
        assert!(
            same(a, b, &mut nan_bits),
            "{case} segments_apart {pts:?}: {a:e} {b:e}"
        );
        let (s1, t1, d1) = old_passes_segments(p0, p1, q0, q1);
        let (s2, t2, d2) = nearest_points(p0, p1, q0, q1);
        assert!(
            same(s1, s2, &mut nan_bits)
                && same(t1, t2, &mut nan_bits)
                && same(d1, d2, &mut nan_bits),
            "{case} nearest_points {pts:?}"
        );
        let (d1, s1, t1) = old_certify_segments(p0, p1, q0, q1);
        let (s2, t2, d2) = nearest_points_unbranched(p0, p1, q0, q1);
        assert!(
            same(s1, s2, &mut nan_bits)
                && same(t1, t2, &mut nan_bits)
                && same(d1, d2, &mut nan_bits),
            "{case} nearest_points_unbranched {pts:?}"
        );
        // The box of the first segment against the box of the second's
        // corners as they come (a box may be inside out: corners are not
        // ordered by the copies that take them).
        let a = old_near_box_gap(p0, p1, q0, q1);
        let b = new_near_box_gap(p0, p1, q0, q1);
        assert!(
            same(a, b, &mut nan_bits),
            "{case} near box_gap {pts:?}: {a:e} {b:e}"
        );
        let a = old_certify_box_distance((p0, p1), (q0, q1));
        let b = Bbox3::from_corners(p0, p1).gap(&Bbox3::from_corners(q0, q1));
        assert!(
            same(a, b, &mut nan_bits),
            "{case} certify box {pts:?}: {a:e} {b:e}"
        );
        let (boxa, boxb) = (Bbox3::from_corners(p0, p1), Bbox3::from_corners(q0, q1));
        let (a, b) = (old_verify_gap(&boxa, &boxb), boxa.gap(&boxb));
        assert!(
            same(a, b, &mut nan_bits),
            "{case} verify gap {pts:?}: {a:e} {b:e}"
        );
        let (a, b) = (old_freeform_box_distance(&boxa, q0), boxa.gap_to(q0));
        assert!(
            same(a, b, &mut nan_bits),
            "{case} gap_to {pts:?}: {a:e} {b:e}"
        );
        let margin = [0.0, -0.0, wild(&mut state), unit(&mut state).abs()][case % 4];
        assert_eq!(
            old_outline_boxes_meet(&boxa, &boxb, margin),
            boxa.meets(&boxb, margin),
            "{case} meets {pts:?} {margin:e}"
        );
        assert_eq!(
            old_passes_boxes_meet(&boxa, &boxb),
            boxa.meets(&boxb, 0.0),
            "{case} meets {pts:?}"
        );
        assert_eq!(
            old_passes_boxes_near((p0, p1), (q0, q1), margin),
            Bbox3::from_corners(p0, p1).meets(&Bbox3::from_corners(q0, q1), margin),
            "{case} boxes_near {pts:?} {margin:e}"
        );
        // Boxes made by adding points, and the empty box.
        let grown = Bbox3::from_points([p0, p1]);
        for other in [Bbox3::EMPTY, Bbox3::from_points([q0, q1]), grown] {
            for (x, y) in [(&grown, &other), (&other, &grown)] {
                assert!(
                    same(old_verify_gap(x, y), x.gap(y), &mut nan_bits),
                    "{case}"
                );
                assert_eq!(old_outline_boxes_meet(x, y, margin), x.meets(y, margin));
                assert_eq!(old_passes_boxes_meet(x, y), x.meets(y, 0.0));
            }
            let (a, b) = (old_freeform_box_distance(&other, p0), other.gap_to(p0));
            assert!(same(a, b, &mut nan_bits), "{case} gap_to {pts:?}");
        }
    }
    println!("3D: {CASES} cases, {nan_bits} differing only in the bits of a not-a-number");
}

/// The plane's copies against their one home.
#[test]
fn the_segments_in_the_plane_give_the_bits_of_their_copies() {
    let mut state = 11_281_u64;
    let mut nan_bits = 0;
    for case in 0..CASES {
        let [p0, p1, q0, q1] = four(&mut state);
        let flat = |v: Vec3| [v.x, v.y];
        let (a, b, c, d) = (flat(p0), flat(p1), flat(q0), flat(q1));
        let x = old_spline2_point_segment(a, c, d);
        let y = planar::point_segment(a, c, d);
        assert!(
            same(x, y, &mut nan_bits),
            "{case} point_segment {a:?} {c:?} {d:?}: {x:e} {y:e}"
        );
        let x = old_spline2_segment_segment(a, b, c, d);
        let y = planar::segment_segment(a, b, c, d);
        assert!(
            same(x, y, &mut nan_bits),
            "{case} segment_segment: {x:e} {y:e}"
        );
        let (x, xq) = old_sheetmetal_point_to_segment(a, c, d);
        let (y, yq) = planar::nearest_on_segment_unscaled(a, c, d);
        assert!(
            same(x, y, &mut nan_bits)
                && same(xq[0], yq[0], &mut nan_bits)
                && same(xq[1], yq[1], &mut nan_bits),
            "{case} nearest_on_segment_unscaled {a:?} {c:?} {d:?}"
        );
        let x = old_jog_leg(a, c, d);
        let y = planar::nearest_on_segment_unscaled(a, c, d).0;
        assert!(same(x, y, &mut nan_bits), "{case} leg: {x:e} {y:e}");
        let (ba, bb) = ([a[0], a[1], b[0], b[1]], [c[0], c[1], d[0], d[1]]);
        let x = old_spline2_box_gap(ba, bb);
        let y = planar::box_gap(ba, bb);
        assert!(same(x, y, &mut nan_bits), "{case} box_gap: {x:e} {y:e}");
    }
    println!("2D: {CASES} cases, {nan_bits} differing only in the bits of a not-a-number");
}

/// Ascending lists of ids, some sharing values.
fn ids(state: &mut u64) -> Vec<u32> {
    let len = (next(state) % 12) as usize;
    let top = 1 + (next(state) % 40) as u32;
    let mut out: Vec<u32> = (0..len)
        .map(|_| (next(state) % u64::from(top)) as u32)
        .collect();
    out.sort_unstable();
    out.dedup();
    out
}

/// Bodies of many kinds: primitives, the results of booleans (faces with
/// holes, seams), and bodies whose loops hold ids that are not there.
fn bodies() -> Vec<Body> {
    let tolerance = Tolerance::default();
    let frame = Frame::WORLD;
    let block = primitives::block(&frame, 4.0, 3.0, 2.0).unwrap();
    let at = |x: f64, y: f64, z: f64| Frame::WORLD.at(Vec3::new(x, y, z)).unwrap();
    let cylinder = primitives::cylinder(&at(1.0, 1.0, -1.0), 0.6, 4.0).unwrap();
    let sphere = primitives::sphere(&at(4.0, 3.0, 2.0), 1.1).unwrap();
    let torus = primitives::torus(&at(2.0, 1.5, 2.0), 1.0, 0.3).unwrap();
    let cone = primitives::cone(&at(3.0, 2.0, -1.0), 0.8, 2.5).unwrap();
    let mut out = vec![
        block.clone(),
        cylinder.clone(),
        sphere.clone(),
        torus.clone(),
        cone.clone(),
    ];
    for (a, b, op) in [
        (&block, &cylinder, BooleanOp::Subtract),
        (&block, &sphere, BooleanOp::Union),
        (&block, &torus, BooleanOp::Subtract),
        (&block, &cone, BooleanOp::Intersect),
        (&block, &sphere, BooleanOp::Subtract),
    ] {
        if let Ok(result) = boolean(a, b, op, &tolerance) {
            out.push(result.body);
        }
    }
    let mut broken = block.clone();
    if let Some(l) = broken.loops.first_mut() {
        l.coedges.push(Coedge {
            edge: EdgeId(9_999),
            reversed: false,
        });
        let again = l.coedges.first().copied();
        l.coedges.extend(again);
    }
    if let Some(f) = broken.faces.get_mut(1) {
        f.loops.push(LoopId(77_777));
        f.loops.push(LoopId(0));
    }
    if let Some(e) = broken.edges.get_mut(2) {
        e.start = VertexId(55_555);
    }
    out.push(broken);
    out
}

/// The topology lists against their one home.
#[test]
fn the_face_lists_give_the_lists_of_their_copies() {
    let mut faces = 0;
    for body in bodies() {
        let corners = old_itself_corners(&body);
        let n = body.faces.len();
        assert_eq!(corners.len(), n);
        for f in 0..n + 3 {
            let id = FaceId(f as u32);
            let vertices = craft3d_topo::face_vertices(&body, id);
            let edges = craft3d_topo::face_edges(&body, id);
            if let Some(old) = corners.get(f) {
                assert_eq!(old, &vertices, "itself corners of face {f}");
            }
            let as_u32 = |v: &[VertexId]| v.iter().map(|v| v.0).collect::<Vec<u32>>();
            let edges_u32 = edges.iter().map(|e| e.0).collect::<Vec<u32>>();
            assert_eq!(old_near_vertices(&body, f as u32), as_u32(&vertices));
            assert_eq!(old_near_edges(&body, f as u32), edges_u32);
            assert_eq!(
                old_parts_of(&body, f),
                (as_u32(&vertices), edges_u32.clone())
            );
            let set = old_tweak_face_vertices(&body, id);
            assert_eq!(set.iter().copied().collect::<Vec<_>>(), vertices);
            assert_eq!(old_section_edges_of(&body, f), edges);
            for g in 0..n {
                let other = craft3d_topo::face_vertices(&body, FaceId(g as u32));
                let other_set = old_tweak_face_vertices(&body, FaceId(g as u32));
                assert_eq!(
                    set.is_disjoint(&other_set),
                    !craft3d_topo::share(&vertices, &other)
                );
                assert_eq!(
                    old_share(&as_u32(&vertices), &as_u32(&other)),
                    craft3d_topo::share(&vertices, &other)
                );
                let (ve, oe) = (
                    old_near_edges(&body, f as u32),
                    old_near_edges(&body, g as u32),
                );
                assert_eq!(old_common(&ve, &oe), craft3d_topo::common(&ve, &oe));
                for v in &other {
                    assert_eq!(set.contains(v), vertices.binary_search(v).is_ok());
                }
            }
            faces += 1;
        }
    }
    let mut state = 7_u64;
    for _ in 0..200_000 {
        let (a, b) = (ids(&mut state), ids(&mut state));
        assert_eq!(
            old_share(&a, &b),
            craft3d_topo::share(&a, &b),
            "{a:?} {b:?}"
        );
        assert_eq!(
            old_common(&a, &b),
            craft3d_topo::common(&a, &b),
            "{a:?} {b:?}"
        );
    }
    println!("lists: {faces} faces");
}

/// The contact's boxes of two bodies, placed at random (and one with a
/// corner that is not a number, which has no box).
#[test]
fn the_boxes_of_two_bodies_meet_as_their_copy_said() {
    let mut state = 3_u64;
    let mut unboxed = primitives::block(&Frame::WORLD, 1.0, 1.0, 1.0).unwrap();
    unboxed.vertices[0].point = Vec3::new(f64::NAN, 0.0, 0.0);
    for case in 0..2_000 {
        let place = |s: &mut u64| {
            let k = [1e-3, 1.0, 1e3][(next(s) % 3) as usize];
            let at = Vec3::new(unit(s), unit(s), unit(s)) * (3.0 * k);
            primitives::block(&Frame::WORLD.at(at).unwrap(), k, 2.0 * k, 0.5 * k).unwrap()
        };
        let (a, b) = (place(&mut state), place(&mut state));
        let margin = [0.0, 1e-6, unit(&mut state).abs() * 2.0][case % 3];
        for (x, y) in [(&a, &b), (&b, &a), (&a, &unboxed), (&unboxed, &b)] {
            assert_eq!(
                old_contact_boxes_meet(x, y, margin),
                new_contact_boxes_meet(x, y, margin),
                "{case}"
            );
        }
    }
}
