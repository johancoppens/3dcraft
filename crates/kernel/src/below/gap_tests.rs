//! A section face whose loop's curves end a little off their vertices,
//! summed far from it (random design 20814570, the nightly's `cut-below`
//! since 0.3.0, mended 2026-12-02; docs/design/plane-cut.md › *Findings*,
//! docs/design/sections-and-levels.md › *Findings*).
//!
//! A torus's top cut 12.6 tolerances under it leaves a crescent 0.026
//! wide; a plane across it cuts it in two places 19 apart, two lenses of
//! 2.8e-7 whose edges are a line and the boolean's cubic, which ends 0.05
//! to 0.08 tolerances off its vertices (a valid body). The section's sums
//! were taken along the curves alone about the middle of the section, 9.6
//! from each lens, so the gaps counted 9.6 times over: one lens summed to
//! −5.2e-8 ("a face in the plane whose loops enclose no area") and the
//! other to twice its area. Each gap is now closed by its segment.
//!
//! - Two such lenses made by hand, a parabola's arc whose ends are off
//!   the chord's ends across it, at 1e-3, 1 and 1e6 and in three planes:
//!   each lens's sums are the closed form of the region the arc, the
//!   chord and the gaps bound, about the section's middle and about a
//!   point three times as far; along the curves alone (as before) the
//!   first lens encloses no area.
//! - The same lenses with their arcs ending at their vertices, where the
//!   curves meet to rounding: summed as before, to the bit.
//! - A lens whose arc ends further from a vertex than twice its
//!   tolerance: an open loop, refused in its words, not closed by a chord
//!   (the review of 2026-12-02); within the tolerance, or within a looser
//!   vertex's own, closed.
//! - The reduced design, a torus cut as the seed cut it and measured by
//!   the seed's plane across the crescent, at 1e-3, 1 and 1e6, upright
//!   and turned: `below` answers; each section face's sums are its area
//!   by the topology's integrator within the tolerance times its size;
//!   the two sides add up to the body and have the one section.

use super::*;
use crate::boolean::BooleanOptions;
use crate::halfspace::{Kept, keep_below};
use crate::primitives::torus;
use craft3d_geom::{Line, NurbsCurve, Plane};
use craft3d_math::Transform;
use craft3d_topo::{BodyKind, Coedge, VertexId, face_areas};

const SCALES: [f64; 3] = [1e-3, 1.0, 1e6];

fn tol(k: f64) -> Tolerance {
    Tolerance::new(1e-6 * k, 1e-9).unwrap()
}

/// The seed's plane (its x axis the world's z, as `measure.below` takes
/// it), one square to z, and one slanted to every axis.
fn planes() -> [CutPlane; 3] {
    let seed = Vec3::new(-3.0, -2.0, 0.0).normalized().unwrap();
    let slanted = Vec3::new(0.3, -0.5, 0.8).normalized().unwrap();
    [
        CutPlane::new(seed, Vec3::Z).unwrap(),
        CutPlane::new(Vec3::Z, Vec3::new(0.6, 0.8, 0.0)).unwrap(),
        CutPlane::new(slanted, slanted.cross(Vec3::Z).normalized().unwrap()).unwrap(),
    ]
}

/// A lens of `side`'s plane from `c` (in its axes `u`, `v`): the chord
/// from `(s − w/2, 0)` to `(s + w/2, 0)`, a line between two vertices, and
/// over it a parabola's arc of height `h`, a cubic, that begins `gap.1`
/// above the right vertex and ends `gap.0` above the left one. The loop
/// runs counter-clockwise about the normal: the chord, then the arc. The
/// region the arc, the chord and the two gaps bound has the area
/// `w (gap.0 + gap.1) / 2 + 2 w h / 3`.
fn lens(body: &mut Body, side: &CutPlane, c: Vec3, (s, w, h): (f64, f64, f64), gap: (f64, f64)) {
    let at = |u: f64, v: f64| c + side.x_axis * u + side.y_axis() * v;
    let (left, right) = (at(s - 0.5 * w, 0.0), at(s + 0.5 * w, 0.0));
    let (begins, ends) = (at(s + 0.5 * w, gap.1), at(s - 0.5 * w, gap.0));
    let middle = at(s, 2.0 * h + 0.5 * (gap.0 + gap.1));
    // The quadratic Bézier `begins, middle, ends` raised to degree 3.
    let ctrl = vec![
        begins,
        (begins + middle * 2.0) * (1.0 / 3.0),
        (middle * 2.0 + ends) * (1.0 / 3.0),
        ends,
    ];
    let arc = NurbsCurve::new(
        3,
        vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
        ctrl,
        vec![1.0; 4],
    )
    .unwrap();
    let (vl, vr) = (body.add_vertex(left), body.add_vertex(right));
    let chord = body.add_edge(
        Curve3::Line(Line::through(left, right).unwrap()),
        (0.0, (right - left).length()),
        vl,
        vr,
    );
    let over = body.add_edge(Curve3::Nurbs(arc), (0.0, 1.0), vr, vl);
    let lp = body.add_loop(vec![
        Coedge {
            edge: chord,
            reversed: false,
        },
        Coedge {
            edge: over,
            reversed: false,
        },
    ]);
    let frame = Frame::new(c, side.normal, side.x_axis).unwrap();
    body.add_face(Surface::Plane(Plane::new(frame)), false, vec![lp]);
}

/// The six sums of face `face` along its curves alone, the gaps left
/// open, about `o`, added up as `cap_sums` added them until 2026-12-02.
fn open_sums(body: &Body, face: usize, side: &CutPlane, (o, size): (Vec3, f64)) -> [f64; 6] {
    let rule = (Rule::new(8), Rule::new(16));
    let mut budget = MAX_PANELS;
    let mut sums = [0.0; 6];
    for &id in &body.faces[face].loops {
        for coedge in &body.loop_(id).unwrap().coedges {
            let edge = body.edge(coedge.edge).unwrap();
            let along = edge_sums(
                &edge.curve,
                edge.range,
                side,
                (o, size),
                &rule,
                &mut budget,
                Held::Strict,
            )
            .unwrap();
            let sign = if coedge.reversed { -1.0 } else { 1.0 };
            for (sum, part) in sums.iter_mut().zip(along) {
                *sum += sign * part;
            }
        }
    }
    sums
}

#[test]
fn a_loop_open_at_its_vertices_is_summed_closed() {
    let rule = (Rule::new(8), Rule::new(16));
    for side in planes() {
        for k in SCALES {
            let what = format!("normal {:?} at scale {k}", side.normal);
            // The seed's lenses: 0.0275 wide, 1.5e-5 high, 19.2 apart; the
            // first one's arc begins 4.5e-8 and ends 8.0e-8 off its chord,
            // the second's 1.7e-8 and 4.6e-8.
            let (w, h, apart) = (0.0275 * k, 1.5e-5 * k, 9.59 * k);
            let gaps = [(8.0e-8 * k, 4.5e-8 * k), (4.6e-8 * k, 1.7e-8 * k)];
            let c = side.normal * (3.7 * k) + side.x_axis * (12.3 * k) - side.y_axis() * (4.1 * k);
            let mut body = Body::new(BodyKind::Solid);
            lens(&mut body, &side, c, (-apart, w, h), gaps[0]);
            lens(&mut body, &side, c, (apart, w, h), gaps[1]);
            let size = apart + 0.5 * w;
            let far = c + side.x_axis * (3.0 * size) + side.y_axis() * (2.0 * size);
            for (face, gap) in gaps.iter().enumerate() {
                let exact = w * (gap.0 + gap.1) / 2.0 + 2.0 * w * h / 3.0;
                for (point, o) in [("the middle", c), ("a point three times as far", far)] {
                    let sums = faces_sums(
                        &body,
                        &[face],
                        &side,
                        (o, size),
                        &rule,
                        Held::Strict,
                        tol(k).linear,
                    )
                    .unwrap_or_else(|e| panic!("{what}, lens {face}, about {point}: {e}"));
                    let area = sums[0][0];
                    assert!(
                        (area - exact).abs() <= 1e-9 * exact,
                        "{what}, lens {face}, about {point}: {area:e}, want {exact:e}"
                    );
                }
            }
            // Along the curves alone the first lens encloses no area, the
            // refusal of the seed, and the second about twice its own.
            let first = open_sums(&body, 0, &side, (c, size))[0];
            assert!(first <= 0.0, "{what}: the open sum {first:e}");
            let second = open_sums(&body, 1, &side, (c, size))[0];
            let exact = w * (gaps[1].0 + gaps[1].1) / 2.0 + 2.0 * w * h / 3.0;
            assert!(
                second > 1.8 * exact,
                "{what}: the open sum {second:e}, the lens {exact:e}"
            );
        }
    }
}

/// The same lenses with their arcs ending at their vertices: the curves
/// meet to the rounding of their points, there is no gap to close, and
/// the sums are those taken along the curves alone before 2026-12-02, to
/// the bit, about the middle and about the far point alike.
#[test]
fn a_loop_whose_curves_meet_to_rounding_is_summed_as_before() {
    let rule = (Rule::new(8), Rule::new(16));
    for side in planes() {
        for k in SCALES {
            let what = format!("normal {:?} at scale {k}", side.normal);
            let (w, h, apart) = (0.0275 * k, 1.5e-5 * k, 9.59 * k);
            let c = side.normal * (3.7 * k) + side.x_axis * (12.3 * k) - side.y_axis() * (4.1 * k);
            let mut body = Body::new(BodyKind::Solid);
            lens(&mut body, &side, c, (-apart, w, h), (0.0, 0.0));
            lens(&mut body, &side, c, (apart, w, h), (0.0, 0.0));
            let size = apart + 0.5 * w;
            let far = c + side.x_axis * (3.0 * size) + side.y_axis() * (2.0 * size);
            for face in [0, 1] {
                for o in [c, far] {
                    let closed = faces_sums(
                        &body,
                        &[face],
                        &side,
                        (o, size),
                        &rule,
                        Held::Strict,
                        tol(k).linear,
                    )
                    .unwrap_or_else(|e| panic!("{what}, lens {face}: {e}"));
                    let open = open_sums(&body, face, &side, (o, size));
                    assert_eq!(
                        closed[0].map(f64::to_bits),
                        open.map(f64::to_bits),
                        "{what}, lens {face}"
                    );
                }
            }
        }
    }
}

/// A lens whose arc ends further from its chord's ends than twice the
/// vertices' tolerance is not a loop with a gap but an open one: refused
/// in its words, not closed by a chord; one whose arc ends within the
/// tolerance of them, as a valid body's may, is closed and summed to its
/// closed form. With a tolerance of its own at a vertex (a loose body),
/// that vertex's tolerance is the one that holds.
#[test]
fn a_loop_open_by_more_than_its_vertex_tolerance_is_refused() {
    let rule = (Rule::new(8), Rule::new(16));
    for side in planes() {
        for k in SCALES {
            let what = format!("normal {:?} at scale {k}", side.normal);
            let t = tol(k).linear;
            let (w, h) = (0.0275 * k, 1.5e-5 * k);
            let c = side.normal * (3.7 * k) + side.x_axis * (12.3 * k) - side.y_axis() * (4.1 * k);
            let size = 9.59 * k;
            let sums = |gap: (f64, f64), loose: Option<f64>| {
                let mut body = Body::new(BodyKind::Solid);
                lens(&mut body, &side, c, (-size, w, h), gap);
                if let Some(loose) = loose {
                    for v in [VertexId(0), VertexId(1)] {
                        body.set_vertex_tolerance(v, loose).unwrap();
                    }
                }
                faces_sums(&body, &[0], &side, (c, size), &rule, Held::Strict, t)
            };
            let within = (0.9 * t, 0.6 * t);
            let exact = w * (within.0 + within.1) / 2.0 + 2.0 * w * h / 3.0;
            let area = sums(within, None).unwrap_or_else(|e| panic!("{what}: {e}"))[0][0];
            assert!(
                (area - exact).abs() <= 1e-9 * exact,
                "{what}: {area:e}, want {exact:e}"
            );
            assert_eq!(sums((2.5 * t, 0.0), None).err(), Some(OPEN_LOOP), "{what}");
            assert_eq!(sums((0.0, 2.5 * t), None).err(), Some(OPEN_LOOP), "{what}");
            // Vertices of tolerance 2t: a gap of 2.5t is within twice it.
            let loose = sums((2.5 * t, 0.0), Some(2.0 * t));
            assert!(loose.is_ok(), "{what}: {loose:?}");
        }
    }
}

/// The seed's crescent, `turn` applied and scaled by `k`: a torus (major
/// 10, minor 6.875, about y through (−7.5, 5, −10)) cut as random design
/// 20814570 cut it, to `y ≥ 0`, `x ≤ −5` and `y ≥ 11.874987352509102`,
/// 12.6 tolerances under its top; with the seed's measuring plane across
/// it, `3x + 2y = −7.391…` (its x axis the world's z turned) and that
/// plane's offset.
fn crescent(k: f64, turn: &Transform) -> (Body, CutPlane, f64) {
    let point = |x: f64, y: f64, z: f64| turn.point(Vec3::new(x, y, z) * k);
    let way = |x: f64, y: f64, z: f64| turn.vector(Vec3::new(x, y, z));
    let frame = Frame::new(
        point(-7.5, 5.0, -10.0),
        way(0.0, 1.0, 0.0),
        way(1.0, 0.0, 0.0),
    )
    .unwrap();
    let mut body = torus(&frame, 10.0 * k, 6.875 * k).unwrap();
    let t = tol(k);
    let options = BooleanOptions::default();
    for (at, away) in [
        (point(-5.0, 0.0, 0.0), way(0.0, -1.0, 0.0)),
        (point(-5.0, 0.0, 0.0), way(1.0, 0.0, 0.0)),
        (point(0.0, 11.874987352509102, 0.0), way(0.0, -1.0, 0.0)),
    ] {
        let plane = Frame::from_z(at, away).unwrap();
        body = match keep_below(&body, &plane, &t, &options).unwrap() {
            Kept::Cut(cut) => cut.body,
            Kept::Whole => panic!("scale {k}: a plane of the seed cuts nothing"),
        };
    }
    let side = CutPlane::new(way(-3.0, -2.0, 0.0), way(0.0, 0.0, 1.0)).unwrap();
    let offset = point(-9.130362333498192, 10.0, -10.0).dot(side.normal);
    (body, side, offset)
}

#[test]
fn the_seeds_crescent_is_measured_across() {
    let turns = [
        ("upright", Transform::IDENTITY),
        (
            "turned",
            Transform::rotation(Vec3::new(1.0, 2.0, 3.0).normalized().unwrap(), 0.7).unwrap(),
        ),
    ];
    let rule = (Rule::new(8), Rule::new(16));
    let mut wrong = Vec::new();
    for (how, turn) in &turns {
        for k in SCALES {
            let what = format!("{how} at scale {k}");
            let t = tol(k);
            let (body, side, offset) = crescent(k, turn);
            let whole = mass_properties(&body).unwrap();
            let prepared = prepare(&[&body], side.normal).unwrap();
            let (below_it, parts) = match below_parts(&prepared, &side, offset, &t) {
                Ok(found) => found,
                Err(e) => {
                    wrong.push(format!("{what}: {e}"));
                    continue;
                }
            };
            let Some(Some((cut, caps))) = parts.first().map(|p| p.cut.as_ref()) else {
                panic!("{what}: the plane cuts nothing");
            };
            assert_eq!(caps.len(), 2, "{what}: two lenses");
            // Each lens's sums against its area by the topology's own
            // integrator (in the face's parameters, not the section's
            // sums), about the section's centroid, between the lenses,
            // and held to the section's size, as the section is summed:
            // within the tolerance times the lens's size, the most its
            // curves may be off their vertices.
            let mut extent = Bbox3::EMPTY;
            for &face in caps {
                let (lo, hi) = cut
                    .face_bbox(FaceId(face as u32))
                    .unwrap()
                    .corners()
                    .unwrap();
                extent.add(lo);
                extent.add(hi);
            }
            let size = 0.5 * extent.diagonal();
            let areas = face_areas(cut);
            let o = below_it.section.centroid.unwrap();
            let mut total = 0.0;
            for &face in caps {
                let lens = cut.face_bbox(FaceId(face as u32)).unwrap().diagonal();
                let exact = *areas[face].as_ref().unwrap();
                let area = held_sums(
                    |held| faces_sums(cut, &[face], &side, (o, size), &rule, held, t.linear),
                    true,
                    None,
                )
                .unwrap_or_else(|e| panic!("{what}, face {face}: {e}"))[0][0];
                println!("CRESCENT {what}: face {face}: {area:e}, by topo {exact:e}");
                if (area - exact).abs() > t.linear * lens {
                    wrong.push(format!("{what}, face {face}: {area:e}, by topo {exact:e}"));
                }
                total += exact;
            }
            let area = below_it.section.area;
            if (area - total).abs() > t.linear * extent.diagonal() {
                wrong.push(format!("{what}: the section {area:e}, its faces {total:e}"));
            }
            // The other side: the same section, and the two add up to the
            // body, within what a boolean may decide either way.
            let turned = CutPlane::new(-side.normal, side.x_axis).unwrap();
            let above = match below(&[&body], &turned, -offset, &t) {
                Ok(found) => found,
                Err(e) => {
                    wrong.push(format!("{what}, above: {e}"));
                    continue;
                }
            };
            if (above.section.area - area).abs() > 2.0 * t.linear * extent.diagonal() {
                wrong.push(format!(
                    "{what}: the section from above {:e}, from below {area:e}",
                    above.section.area
                ));
            }
            let allowed = 2.0 * t.linear * (2.0 * whole.area + 2.0 * area) + 1e-9 * whole.volume;
            let gap = below_it.volume + above.volume - whole.volume;
            if gap.abs() > allowed {
                wrong.push(format!(
                    "{what}: {:e} + {:e} − {:e} = {gap:e}, allowed {allowed:e}",
                    below_it.volume, above.volume, whole.volume
                ));
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}
