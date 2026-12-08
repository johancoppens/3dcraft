//! A shell open at a face with a wall in front of it (2026-12-08;
//! docs/design/face-operations.md › *A shell's opening carried past its
//! plane*): an open face that meets a face keeping a wall at a concave
//! edge (the top of a step, the floor of a pocket or of a channel, a
//! shoulder), or one with another part of the body within the thickness in
//! front of it, against closed forms of our own. The hollow is the solid
//! with every face that keeps a wall moved inward by the thickness and
//! continued, the open faces where they are: worked out here from the
//! section (its sides moved in and met again, the open ones left where
//! they are; areas by the shoelace and circular segments, a revolved
//! body's volume by Pappus, a spline wall's by Gauss–Legendre along its
//! offset, a slotted ring's by the integral of each circle's arc between
//! the slot's walls), at three scales and turned. And, asked of the body
//! alone, every face that keeps a wall keeps the whole of its skin.
//!
//! Until 2026-12-08 the open faces were carried the thickness past their
//! planes and the hollow cut that wall open, with no error: 1430 for the L
//! below where 1448 is right. Each case here was measured so on 0.3.1
//! (plan/shell-open-step/RECORDS.md in the workshop).

// Test code: a failure in a helper is a failed test.
#![allow(clippy::unwrap_used, clippy::panic, clippy::indexing_slicing)]

mod boolean_common;

use boolean_common::{SCALES, boxed, mass, solve, tolerance};
use craft3d_kernel::boolean::BooleanOp;
use craft3d_kernel::extrude::{OpResult, Role, extrude};
use craft3d_kernel::profile::{Curve2, SketchCurve, Spline2, detect_profiles};
use craft3d_kernel::revolve::revolve;
use craft3d_kernel::shell::{Shelled, Skin, shell};
use craft3d_math::quadrature::gauss_legendre;
use craft3d_math::{Frame, Portable, Transform, Vec3};
use craft3d_topo::{Body, FaceId, check, face_areas};
use std::f64::consts::PI;

/// How far every prism here is extruded.
const HEIGHT: f64 = 20.0;

/// The L of the finding: a short leg 20 x 5 and a tall leg 5 x 20. Curve 4
/// (the tall leg's face x = 15) and curve 5 (the short leg's face y = 5)
/// meet at the step, a concave edge; curve `i + 1` runs from corner `i`.
const L: [[f64; 2]; 6] = [
    [0.0, 0.0],
    [20.0, 0.0],
    [20.0, 20.0],
    [15.0, 20.0],
    [15.0, 5.0],
    [0.0, 5.0],
];

/// A piece of a section.
#[derive(Clone, Copy)]
enum Piece {
    Line([f64; 2], [f64; 2]),
    /// Counter-clockwise about `center` from the first point to the second.
    Arc([f64; 2], [f64; 2], [f64; 2]),
    /// A cubic Bézier curve by its four control points.
    Bezier([[f64; 2]; 4]),
}

fn polygon(points: &[[f64; 2]]) -> Vec<Piece> {
    (0..points.len())
        .map(|i| Piece::Line(points[i], points[(i + 1) % points.len()]))
        .collect()
}

/// The section's curves at scale `k`, curve `i + 1` from `pieces[i]`.
fn section(pieces: &[Piece], k: f64) -> Vec<SketchCurve> {
    let s = |p: [f64; 2]| [p[0] * k, p[1] * k];
    pieces
        .iter()
        .enumerate()
        .map(|(i, piece)| SketchCurve {
            id: i as u64 + 1,
            curve: match *piece {
                Piece::Line(a, b) => Curve2::Line {
                    start: s(a),
                    end: s(b),
                },
                Piece::Arc(center, start, end) => Curve2::Arc {
                    center: s(center),
                    start: s(start),
                    end: s(end),
                },
                Piece::Bezier(control) => Curve2::Spline(Spline2 {
                    degree: 3,
                    knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
                    control: control.iter().map(|p| s(*p)).collect(),
                }),
            },
        })
        .collect()
}

/// A turn about a slanted axis and a shift, scaled with the model.
fn turning(k: f64) -> Transform {
    Transform::rotation(Vec3::new(0.4, -1.0, 0.7), 1.1)
        .unwrap()
        .then(&Transform::translation(Vec3::new(
            3.0 * k,
            -2.0 * k,
            5.0 * k,
        )))
}

/// A body and where each of its faces came from.
struct Made {
    body: Body,
    origins: Vec<(Role, Vec<u64>)>,
    k: f64,
}

impl Made {
    fn of(result: OpResult, k: f64, turned: bool) -> Self {
        let origins = result
            .origins
            .faces
            .iter()
            .map(|o| (o.role, o.sources.clone()))
            .collect();
        let body = if turned {
            result.body.transformed(&turning(k)).unwrap()
        } else {
            result.body
        };
        Self { body, origins, k }
    }

    /// Every face (each half of a full revolution) swept by curve `curve`.
    fn side(&self, curve: u64) -> Vec<FaceId> {
        let found: Vec<FaceId> = self
            .origins
            .iter()
            .enumerate()
            .filter(|(_, (role, sources))| *role == Role::Side && sources.as_slice() == &[curve])
            .map(|(i, _)| FaceId(i as u32))
            .collect();
        assert!(!found.is_empty(), "no face of curve {curve}");
        found
    }

    fn cap(&self, which: Role) -> Vec<FaceId> {
        self.origins
            .iter()
            .enumerate()
            .filter(|(_, (role, _))| *role == which)
            .map(|(i, _)| FaceId(i as u32))
            .collect()
    }
}

/// The section extruded `HEIGHT` along z, at scale `k`, turned or not.
fn prism(pieces: &[Piece], k: f64, turned: bool) -> Made {
    let tol = tolerance(k);
    let profiles = detect_profiles(&section(pieces, k), &tol).unwrap();
    let result = extrude(&profiles, &Frame::WORLD, 0.0, HEIGHT * k, &tol).unwrap();
    Made::of(result, k, turned)
}

/// The section (in x > 0) turned by `angle` about the y axis.
fn revolved(pieces: &[Piece], angle: f64, k: f64, turned: bool) -> Made {
    let tol = tolerance(k);
    let profiles = detect_profiles(&section(pieces, k), &tol).unwrap();
    let result = revolve(
        &profiles,
        &Frame::WORLD,
        [0.0, 0.0],
        [0.0, 1.0],
        0.0,
        angle,
        &tol,
    )
    .unwrap();
    Made::of(result, k, turned)
}

/// The shell of `made`, `t` thick at scale 1, open at `open`: valid, with
/// every face that keeps a wall whole in its skin (the pieces of it in the
/// shell have its area).
#[track_caller]
fn shelled(made: &Made, t: f64, open: &[FaceId], what: &str) -> Shelled {
    let tol = tolerance(made.k);
    let s = shell(&made.body, t * made.k, open, &tol).unwrap_or_else(|e| panic!("{what}: {e}"));
    assert_eq!(check(&s.body, &tol), [], "{what}");
    let before = face_areas(&made.body);
    let after = face_areas(&s.body);
    for (index, area) in before.iter().enumerate() {
        let face = FaceId(index as u32);
        if open.contains(&face) {
            continue;
        }
        let area = *area.as_ref().unwrap();
        let skin: f64 = s
            .faces
            .iter()
            .zip(&after)
            .filter(|((skin, f), _)| *skin == Skin::Outer && *f == face)
            .map(|(_, a)| *a.as_ref().unwrap())
            .sum();
        assert!(
            (skin - area).abs() <= 1e-7 * area,
            "{what}: the skin of face {index}, which keeps a wall, is {skin} of {area}"
        );
    }
    s
}

/// The volume against `want` (at scale 1): within 1e-9 of it, or of the
/// tolerance over the area where edges are found again turned or fitted.
#[track_caller]
fn assert_volume(got: &Body, want: f64, k: f64, what: &str) {
    let m = mass(got);
    let want = want * k * k * k;
    let slack = (1e-9 * want).max(tolerance(k).linear * m.area);
    assert!(
        (m.volume - want).abs() <= slack,
        "{what}: volume {} against {want} (off {:e}, slack {slack:e})",
        m.volume,
        m.volume - want
    );
}

#[track_caller]
fn assert_area(got: &Body, want: f64, k: f64, what: &str) {
    let area = mass(got).area;
    let want = want * k * k;
    assert!(
        (area - want).abs() <= 1e-8 * want,
        "{what}: area {area} against {want}"
    );
}

// The closed forms, from the section.

/// Two closed forms worked out two ways agree.
#[track_caller]
fn same(a: f64, b: f64) {
    assert!((a - b).abs() <= 1e-12 * b.abs(), "{a} is not {b}");
}

/// Twice the signed area of the triangle (0, a, b).
fn cross(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

/// The area of a polygon, counter-clockwise positive.
fn area(points: &[[f64; 2]]) -> f64 {
    0.5 * (0..points.len())
        .map(|i| cross(points[i], points[(i + 1) % points.len()]))
        .sum::<f64>()
}

/// `∫ x dA` over a counter-clockwise polygon: its volume turned a full
/// turn about the y axis is `2π` times this.
fn moment(points: &[[f64; 2]]) -> f64 {
    (0..points.len())
        .map(|i| {
            let ([x0, y0], [x1, y1]) = (points[i], points[(i + 1) % points.len()]);
            (y1 - y0) * (x0 * x0 + x0 * x1 + x1 * x1) / 6.0
        })
        .sum()
}

/// The section with side `i` (from corner `i` to the next) moved to its
/// left, into the material of a counter-clockwise section, by `inward[i]`,
/// and each corner where the moved sides meet.
fn mitred(points: &[[f64; 2]], inward: &[f64]) -> Vec<[f64; 2]> {
    let n = points.len();
    let moved = |i: usize| {
        let (a, b) = (points[i % n], points[(i + 1) % n]);
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let length = (dx * dx + dy * dy).sqrt();
        let (nx, ny) = (-dy / length * inward[i % n], dx / length * inward[i % n]);
        ([a[0] + nx, a[1] + ny], [dx, dy])
    };
    (0..n)
        .map(|i| {
            let (p, d) = moved(i + n - 1);
            let (q, e) = moved(i);
            let s = cross([q[0] - p[0], q[1] - p[1]], e) / cross(d, e);
            [p[0] + s * d[0], p[1] + s * d[1]]
        })
        .collect()
}

/// The walls' thicknesses: `t` behind every side but the open ones.
fn walls(n: usize, open: &[usize], t: f64) -> Vec<f64> {
    (0..n)
        .map(|i| if open.contains(&i) { 0.0 } else { t })
        .collect()
}

/// A prism of a polygon `HEIGHT` high less its hollow: the section's
/// sides but `open` (by index) moved in by `t`, between the caps moved in.
fn prism_volume(points: &[[f64; 2]], open: &[usize], t: f64) -> f64 {
    let inner = mitred(points, &walls(points.len(), open, t));
    area(points) * HEIGHT - area(&inner) * (HEIGHT - 2.0 * t)
}

/// A full turn of a polygon less its hollow.
fn turned_volume(points: &[[f64; 2]], open: &[usize], t: f64) -> f64 {
    let inner = mitred(points, &walls(points.len(), open, t));
    2.0 * PI * (moment(points) - moment(&inner))
}

/// The circular segment of radius `r` cut off by the chord from `a` to `b`.
fn segment(r: f64, a: [f64; 2], b: [f64; 2]) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let chord = (dx * dx + dy * dy).sqrt();
    let angle = 2.0 * (0.5 * chord / r).pasin();
    0.5 * r * r * (angle - angle.psin())
}

/// The L with its free wedge at the step `alpha` degrees wide: the tall
/// leg's face leaves the step at `180 - alpha` degrees and runs up to
/// y = 20; the body is wide enough to the right to keep that leg 5 wide
/// or more.
fn wedge(alpha: f64) -> Vec<[f64; 2]> {
    let a = (180.0 - alpha).to_radians();
    let top = 15.0 + 15.0 * a.pcos() / a.psin();
    let right = (top + 6.0).max(20.0);
    vec![
        [0.0, 0.0],
        [right, 0.0],
        [right, 20.0],
        [top, 20.0],
        [15.0, 5.0],
        [0.0, 5.0],
    ]
}

#[test]
fn an_l_open_at_its_step_keeps_the_wall_beside_it() {
    for k in SCALES {
        for turned in [false, true] {
            let made = prism(&polygon(&L), k, turned);
            // Open at the short leg's face at the step (the finding), or at
            // the tall leg's: the L is symmetric about the line through the
            // step and (20, 0), so both are 1448 and 2970. The hollow's
            // section is 18 x 4 + 3 x 14; the wall beside the opening is 1
            // thick down to the opening's plane.
            for open in [5, 4] {
                let what = format!("open at curve {open}, scale {k}, turned {turned}");
                let s = shelled(&made, 1.0, &made.side(open), &what);
                assert_volume(&s.body, 1448.0, k, &what);
                assert_area(&s.body, 2970.0, k, &what);
                assert_eq!(s.body.shells.len(), 1, "{what}");
            }
        }
    }
    // From a tenth of the thickness to nearly half the tall leg's width.
    for t in [0.1, 0.5, 2.0, 2.4] {
        for turned in [false, true] {
            let made = prism(&polygon(&L), 1.0, turned);
            let what = format!("{t} thick, turned {turned}");
            let s = shelled(&made, t, &made.side(5), &what);
            assert_volume(&s.body, prism_volume(&L, &[4], t), 1.0, &what);
        }
    }
}

#[test]
fn steps_at_other_angles_open_on_either_side() {
    for alpha in [60.0, 120.0, 135.0] {
        let points = wedge(alpha);
        for k in SCALES {
            for turned in [false, true] {
                let made = prism(&polygon(&points), k, turned);
                for open in [5_usize, 4] {
                    let what = format!("{alpha} deg, open at {open}, scale {k}, turned {turned}");
                    let s = shelled(&made, 1.0, &made.side(open as u64), &what);
                    let want = prism_volume(&points, &[open - 1], 1.0);
                    assert_volume(&s.body, want, k, &what);
                }
            }
        }
    }
}

#[test]
fn two_open_faces_one_of_them_at_the_step() {
    for k in SCALES {
        for turned in [false, true] {
            let made = prism(&polygon(&L), k, turned);
            // With the short leg's end, with the tall leg's top, and both
            // faces of the step (built right before too).
            for (pair, want) in [([5, 6], 1376.0), ([5, 3], 1394.0), ([5, 4], 1196.0)] {
                let what = format!("open at {pair:?}, scale {k}, turned {turned}");
                let open: Vec<FaceId> = pair.iter().flat_map(|c| made.side(*c)).collect();
                let s = shelled(&made, 1.0, &open, &what);
                assert_volume(&s.body, want, k, &what);
                let indices: Vec<usize> = pair.iter().map(|c| *c as usize - 1).collect();
                same(prism_volume(&L, &indices, 1.0), want);
            }
        }
    }
}

/// The face of `body` whose plane holds `point` (at scale 1, then scaled
/// and turned as the body is) and that lies nearest it.
fn plane_at(body: &Body, point: [f64; 3], k: f64, turned: bool) -> FaceId {
    let mut at = Vec3::new(point[0] * k, point[1] * k, point[2] * k);
    if turned {
        at = turning(k).point(at);
    }
    let (index, _) = body
        .faces
        .iter()
        .enumerate()
        .filter(|(_, f)| f.surface.kind() == "plane")
        .map(|(i, f)| {
            let (u, v) = f.surface.project(at).unwrap();
            (i, f.surface.eval(u, v).distance(at))
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap();
    FaceId(index as u32)
}

#[test]
fn a_pocket_a_channel_and_a_shoulder_open_at_their_floors() {
    for k in SCALES {
        for turned in [false, true] {
            // A block 20 x 20 x 10 with a pocket 10 x 10 x 5 in its top,
            // open at the pocket's floor: the hollow, 18 x 18 x 4 under the
            // floor's plane and 18 x 18 less the pocket's walls moved out,
            // 12 x 12, for 4 above it. The pocket's walls stand 1 thick
            // down to the floor's plane, on the hollow's ceiling.
            let block = boxed(k, [0.0, 0.0, 0.0], [20.0, 20.0, 10.0]);
            let cutter = boxed(k, [5.0, 5.0, 5.0], [15.0, 15.0, 11.0]);
            let mut body = solve(&block, &cutter, BooleanOp::Subtract, k).body;
            if turned {
                body = body.transformed(&turning(k)).unwrap();
            }
            let made = Made {
                body,
                origins: Vec::new(),
                k,
            };
            let floor = plane_at(&made.body, [10.0, 10.0, 5.0], k, turned);
            let what = format!("the pocket's floor, scale {k}, turned {turned}");
            let s = shelled(&made, 1.0, &[floor], &what);
            assert_volume(&s.body, 3500.0 - (324.0 * 4.0 + 180.0 * 4.0), k, &what);
            // At its top instead: convex edges only, built so before too.
            let top = plane_at(&made.body, [2.0, 2.0, 10.0], k, turned);
            let what = format!("the pocket's top, scale {k}, turned {turned}");
            let s = shelled(&made, 1.0, &[top], &what);
            assert_volume(&s.body, 3500.0 - (324.0 * 9.0 - 144.0 * 6.0), k, &what);

            // A channel open at its floor, a step at each end of it.
            let channel = [
                [0.0, 0.0],
                [20.0, 0.0],
                [20.0, 15.0],
                [15.0, 15.0],
                [15.0, 5.0],
                [5.0, 5.0],
                [5.0, 15.0],
                [0.0, 15.0],
            ];
            let made = prism(&polygon(&channel), k, turned);
            let what = format!("the channel's floor, scale {k}, turned {turned}");
            let s = shelled(&made, 1.0, &made.side(5), &what);
            assert_volume(&s.body, prism_volume(&channel, &[4], 1.0), k, &what);
            same(prism_volume(&channel, &[4], 1.0), 1732.0);

            // A T open under a shoulder, which meets the stem at a step.
            let tee = [
                [5.0, 0.0],
                [15.0, 0.0],
                [15.0, 10.0],
                [20.0, 10.0],
                [20.0, 15.0],
                [0.0, 15.0],
                [0.0, 10.0],
                [5.0, 10.0],
            ];
            let made = prism(&polygon(&tee), k, turned);
            let what = format!("the T's shoulder, scale {k}, turned {turned}");
            let s = shelled(&made, 1.0, &made.side(3), &what);
            assert_volume(&s.body, prism_volume(&tee, &[2], 1.0), k, &what);
            same(prism_volume(&tee, &[2], 1.0), 1498.0);
            // Its stem's end: convex edges only, built so before too.
            let what = format!("the T's stem end, scale {k}, turned {turned}");
            let s = shelled(&made, 1.0, &made.side(1), &what);
            assert_volume(&s.body, prism_volume(&tee, &[0], 1.0), k, &what);
            same(prism_volume(&tee, &[0], 1.0), 1444.0);
        }
    }
}

/// Sections of flanged tubes, turned about the y axis clear of it: a
/// flange 10 in radius and 5 high, a tube 15 higher on it (outside 5 in
/// radius; a cone from 6 to 5; a cone from 4 to 6) round a bore. The
/// shoulder, curve 3, meets the tube's outside at a concave edge.
const TUBE: [[f64; 2]; 6] = [
    [2.0, 0.0],
    [10.0, 0.0],
    [10.0, 5.0],
    [5.0, 5.0],
    [5.0, 20.0],
    [2.0, 20.0],
];
const NARROWING: [[f64; 2]; 6] = [
    [1.0, 0.0],
    [10.0, 0.0],
    [10.0, 5.0],
    [6.0, 5.0],
    [5.0, 20.0],
    [1.0, 20.0],
];
const WIDENING: [[f64; 2]; 6] = [
    [1.0, 0.0],
    [10.0, 0.0],
    [10.0, 5.0],
    [4.0, 5.0],
    [6.0, 20.0],
    [1.0, 20.0],
];

#[test]
fn round_walls_at_the_step() {
    for k in SCALES {
        for turned in [false, true] {
            // The tall leg's face a cylinder of radius 12.5 about (25, 12.5),
            // bulging out of the leg, and about (5, 12.5), into it; its wall
            // is the cylinder of the radius less, or more, 1.
            for convex in [true, false] {
                let (c, r) = (if convex { [25.0, 12.5] } else { [5.0, 12.5] }, 12.5);
                let wall = if convex {
                    Piece::Arc(c, [15.0, 20.0], [15.0, 5.0])
                } else {
                    Piece::Arc(c, [15.0, 5.0], [15.0, 20.0])
                };
                let pieces = [
                    Piece::Line([0.0, 0.0], [20.0, 0.0]),
                    Piece::Line([20.0, 0.0], [20.0, 20.0]),
                    Piece::Line([20.0, 20.0], [15.0, 20.0]),
                    wall,
                    Piece::Line([15.0, 5.0], [0.0, 5.0]),
                    Piece::Line([0.0, 5.0], [0.0, 0.0]),
                ];
                // The body's section is the polygon with the segment of the
                // chord x = 15 added (convex) or taken away; the hollow's
                // likewise, its wall's ends where the radius 11.5 or 13.5
                // crosses y = 19 and y = 5 (the open face's plane).
                let sign = if convex { 1.0 } else { -1.0 };
                let solid = area(&L) + sign * segment(r, [15.0, 20.0], [15.0, 5.0]);
                let inner_r = r - sign;
                let x = |y: f64| {
                    let dy = y - c[1];
                    c[0] - sign * (inner_r * inner_r - dy * dy).sqrt()
                };
                let (top, foot) = ([x(19.0), 19.0], [x(5.0), 5.0]);
                let hollow = area(&[[1.0, 1.0], [19.0, 1.0], [19.0, 19.0], top, foot, [1.0, 5.0]])
                    + sign * segment(inner_r, top, foot);
                let want = solid * HEIGHT - hollow * (HEIGHT - 2.0);
                let what = format!("cylinder, convex {convex}, scale {k}, turned {turned}");
                let made = prism(&pieces, k, turned);
                let s = shelled(&made, 1.0, &made.side(5), &what);
                assert_volume(&s.body, want, k, &what);
            }
            // A flanged tube, turned about the y axis clear of it, open at
            // its shoulder: the tube's outside a cylinder, or a cone either
            // way; and open at the tube's outside instead.
            let cases: [(&[[f64; 2]], usize); 4] =
                [(&TUBE, 2), (&NARROWING, 2), (&WIDENING, 2), (&TUBE, 3)];
            for (points, open) in cases {
                let what =
                    format!("a flanged tube {points:?} open at {open}, scale {k}, turned {turned}");
                let made = revolved(&polygon(points), 2.0 * PI, k, turned);
                let s = shelled(&made, 1.0, &made.side(open as u64 + 1), &what);
                assert_volume(&s.body, turned_volume(points, &[open], 1.0), k, &what);
            }
        }
    }
}

/// The cubic Bézier curve of `control` and its first two derivatives at `u`.
fn bezier(control: &[[f64; 2]; 4], u: f64) -> [[f64; 2]; 3] {
    let v = 1.0 - u;
    let [p0, p1, p2, p3] = *control;
    let along = |c: usize| {
        [
            v * v * v * p0[c]
                + 3.0 * u * v * v * p1[c]
                + 3.0 * u * u * v * p2[c]
                + u * u * u * p3[c],
            3.0 * (v * v * (p1[c] - p0[c])
                + 2.0 * u * v * (p2[c] - p1[c])
                + u * u * (p3[c] - p2[c])),
            6.0 * (v * (p2[c] - 2.0 * p1[c] + p0[c]) + u * (p3[c] - 2.0 * p2[c] + p1[c])),
        ]
    };
    let (x, y) = (along(0), along(1));
    [[x[0], y[0]], [x[1], y[1]], [x[2], y[2]]]
}

/// The point of the curve moved `t` to its left, and its derivative.
fn moved_bezier(control: &[[f64; 2]; 4], t: f64, u: f64) -> ([f64; 2], [f64; 2]) {
    let [p, d, dd] = bezier(control, u);
    let l2 = d[0] * d[0] + d[1] * d[1];
    let l = l2.sqrt();
    // The unit normal to the left, (-d_y, d_x) / |d|, and its derivative.
    let n = [-d[1] / l, d[0] / l];
    let dot = d[0] * dd[0] + d[1] * dd[1];
    let dn = [
        (-dd[1] * l2 + d[1] * dot) / (l2 * l),
        (dd[0] * l2 - d[0] * dot) / (l2 * l),
    ];
    (
        [p[0] + t * n[0], p[1] + t * n[1]],
        [d[0] + t * dn[0], d[1] + t * dn[1]],
    )
}

/// Where the curve moved `t` to its left reaches height `y`, between `lo`
/// and `hi` (bisection).
fn bezier_at(control: &[[f64; 2]; 4], t: f64, y: f64, mut lo: f64, mut hi: f64) -> f64 {
    let below = |u: f64| moved_bezier(control, t, u).0[1] - y;
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if below(lo) * below(mid) <= 0.0 {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    0.5 * (lo + hi)
}

/// `∮ (x dy − y dx) / 2` along the curve moved `t` to its left from `a` to `b`.
fn bezier_area(control: &[[f64; 2]; 4], t: f64, a: f64, b: f64) -> f64 {
    gauss_legendre(48)
        .into_iter()
        .map(|(x, w)| {
            let u = a + 0.5 * (b - a) * (x + 1.0);
            let (p, d) = moved_bezier(control, t, u);
            w * 0.5 * cross(p, d) * 0.5 * (b - a)
        })
        .sum()
}

#[test]
fn a_spline_wall_at_the_step() {
    // The tall leg's face a cubic Bézier curve from (15, 20) by (12, 15) and
    // (17, 10) to (15, 5), the open face curve 1, from (15, 5) to (0, 5).
    let control = [[15.0, 20.0], [12.0, 15.0], [17.0, 10.0], [15.0, 5.0]];
    let pieces = [
        Piece::Line([15.0, 5.0], [0.0, 5.0]),
        Piece::Line([0.0, 5.0], [0.0, 0.0]),
        Piece::Line([0.0, 0.0], [20.0, 0.0]),
        Piece::Line([20.0, 0.0], [20.0, 20.0]),
        Piece::Line([20.0, 20.0], [15.0, 20.0]),
        Piece::Bezier(control),
    ];
    let corners = [
        [15.0, 5.0],
        [0.0, 5.0],
        [0.0, 0.0],
        [20.0, 0.0],
        [20.0, 20.0],
        [15.0, 20.0],
    ];
    let open_corners =
        |p: &[[f64; 2]]| 0.5 * (0..p.len() - 1).map(|i| cross(p[i], p[i + 1])).sum::<f64>();
    let solid = open_corners(&corners) + bezier_area(&control, 0.0, 0.0, 1.0);
    for t in [1.0, 0.3] {
        // The wall's ends: where the curve moved in reaches the top's wall
        // and the open face's plane.
        let (top, foot) = (
            bezier_at(&control, t, 20.0 - t, 0.0, 0.5),
            bezier_at(&control, t, 5.0, 0.5, 1.0),
        );
        let inner = [
            moved_bezier(&control, t, foot).0,
            [t, 5.0],
            [t, t],
            [20.0 - t, t],
            [20.0 - t, 20.0 - t],
            moved_bezier(&control, t, top).0,
        ];
        let hollow = open_corners(&inner) + bezier_area(&control, t, top, foot);
        let want = solid * HEIGHT - hollow * (HEIGHT - 2.0 * t);
        for k in SCALES {
            for turned in [false, true] {
                let what = format!("{t} thick, scale {k}, turned {turned}");
                let made = prism(&pieces, k, turned);
                let s = shelled(&made, t, &made.side(1), &what);
                assert_volume(&s.body, want, k, &what);
            }
        }
    }
}

#[test]
fn a_round_along_the_open_face_and_a_round_in_the_step() {
    for k in SCALES {
        for turned in [false, true] {
            // The short leg's end rounded with radius 2 into the open face,
            // which is then opened by a prism on the hollow's face behind
            // it; the step stays sharp. The hollow: 1 in from every side,
            // with the round's wall of radius 1, and the open face's plane.
            let pieces = [
                Piece::Line([0.0, 0.0], [20.0, 0.0]),
                Piece::Line([20.0, 0.0], [20.0, 20.0]),
                Piece::Line([20.0, 20.0], [15.0, 20.0]),
                Piece::Line([15.0, 20.0], [15.0, 5.0]),
                Piece::Line([15.0, 5.0], [2.0, 5.0]),
                Piece::Arc([2.0, 3.0], [2.0, 5.0], [0.0, 3.0]),
                Piece::Line([0.0, 3.0], [0.0, 0.0]),
            ];
            let solid = area(&[
                [0.0, 0.0],
                [20.0, 0.0],
                [20.0, 20.0],
                [15.0, 20.0],
                [15.0, 5.0],
                [2.0, 5.0],
                [0.0, 3.0],
            ]) + segment(2.0, [2.0, 5.0], [0.0, 3.0]);
            let hollow = area(&[
                [1.0, 1.0],
                [19.0, 1.0],
                [19.0, 19.0],
                [16.0, 19.0],
                [16.0, 5.0],
                [2.0, 5.0],
                [2.0, 4.0],
                [1.0, 3.0],
            ]) + segment(1.0, [2.0, 4.0], [1.0, 3.0]);
            let what = format!("a round along the open face, scale {k}, turned {turned}");
            let made = prism(&pieces, k, turned);
            let s = shelled(&made, 1.0, &made.side(5), &what);
            assert_volume(&s.body, solid * HEIGHT - hollow * 18.0, k, &what);

            // A round of radius 2 in the step itself, the open face tangent
            // to it: no concave edge, built so before too. The round's wall
            // (radius 3) ends square to the open face where it leaves it.
            let pieces = [
                Piece::Line([0.0, 0.0], [20.0, 0.0]),
                Piece::Line([20.0, 0.0], [20.0, 20.0]),
                Piece::Line([20.0, 20.0], [15.0, 20.0]),
                Piece::Line([15.0, 20.0], [15.0, 7.0]),
                Piece::Arc([13.0, 7.0], [13.0, 5.0], [15.0, 7.0]),
                Piece::Line([13.0, 5.0], [0.0, 5.0]),
                Piece::Line([0.0, 5.0], [0.0, 0.0]),
            ];
            let solid = area(&[
                [0.0, 0.0],
                [20.0, 0.0],
                [20.0, 20.0],
                [15.0, 20.0],
                [15.0, 7.0],
                [13.0, 5.0],
                [0.0, 5.0],
            ]) - segment(2.0, [15.0, 7.0], [13.0, 5.0]);
            let hollow = area(&[
                [1.0, 1.0],
                [19.0, 1.0],
                [19.0, 19.0],
                [16.0, 19.0],
                [16.0, 7.0],
                [13.0, 4.0],
                [13.0, 5.0],
                [1.0, 5.0],
            ]) - segment(3.0, [16.0, 7.0], [13.0, 4.0]);
            let what = format!("a round in the step, scale {k}, turned {turned}");
            let made = prism(&pieces, k, turned);
            let s = shelled(&made, 1.0, &made.side(6), &what);
            assert_volume(&s.body, solid * HEIGHT - hollow * 18.0, k, &what);
        }
    }
}

#[test]
fn another_part_of_the_body_close_in_front_of_an_open_face_with_convex_edges() {
    for k in SCALES {
        for turned in [false, true] {
            // A ring of section 5 x 10 (radii 5 to 10), turned all but 0.05
            // about its axis: a slot 0.25 to 0.5 wide, open at one end of
            // the slot, 1 thick. Its edges are all convex; carried 1 out,
            // the hollow would cross the slot into the other end's wall.
            // The hollow: radii 6 to 9, heights 1 to 9, and at each radius
            // `r` the arc from the open end to where the far end's wall
            // leaves room, `asin(1 / r)` short of it.
            let angle = 2.0 * PI - 0.05;
            let made = revolved(
                &polygon(&[[5.0, 0.0], [10.0, 0.0], [10.0, 10.0], [5.0, 10.0]]),
                angle,
                k,
                turned,
            );
            // ∫ r (angle − asin(1 / r)) dr.
            let primitive = |r: f64| {
                0.5 * angle * r * r - (0.5 * r * r * (1.0 / r).pasin() + 0.5 * (r * r - 1.0).sqrt())
            };
            let want =
                angle * 0.5 * (100.0 - 25.0) * 10.0 - 8.0 * (primitive(9.0) - primitive(6.0));
            let what = format!("a slotted ring, scale {k}, turned {turned}");
            let s = shelled(&made, 1.0, &made.cap(Role::StartCap), &what);
            assert_volume(&s.body, want, k, &what);

            // A post whose top, open, lies 0.5 under an overhang of the
            // body: the post's top has convex edges only; carried 1 out, the
            // hollow would cut into the overhang's underside.
            let post = [
                [0.0, 0.0],
                [20.0, 0.0],
                [20.0, 14.0],
                [6.0, 14.0],
                [6.0, 10.5],
                [16.0, 10.5],
                [16.0, 4.0],
                [12.0, 4.0],
                [12.0, 10.0],
                [8.0, 10.0],
                [8.0, 4.0],
                [0.0, 4.0],
            ];
            let made = prism(&polygon(&post), k, turned);
            let what = format!("a post under an overhang, scale {k}, turned {turned}");
            let s = shelled(&made, 1.0, &made.side(9), &what);
            assert_volume(&s.body, prism_volume(&post, &[8], 1.0), k, &what);
            same(prism_volume(&post, &[8], 1.0), 2050.0);
        }
    }
}

#[test]
fn an_l_open_at_its_end_only_is_built_as_before() {
    // Convex edges only and nothing in front: carried outward, as before.
    for k in SCALES {
        let made = prism(&polygon(&L), k, false);
        let what = format!("open at its end, scale {k}");
        let s = shelled(&made, 1.0, &made.side(6), &what);
        assert_volume(&s.body, prism_volume(&L, &[5], 1.0), k, &what);
        same(prism_volume(&L, &[5], 1.0), 1664.0);
    }
}
