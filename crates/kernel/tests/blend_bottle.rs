//! Fillets and chamfers of an edge between a plane and a spline face whose
//! section widens (a bulb), narrows (a neck) and widens again: the bottle
//! of the review of 2026-12-03 (its design B). Along the curve of balls
//! grown from the edge in the plane across it, the radius is not monotone:
//! it rises to r1 ≈ 0.794 (the ball in the bulb), falls to r2 ≈ 0.204 (the
//! ball under the neck) and rises again past every size asked here, so a
//! ball of every radius asked touches both faces, past the neck if not
//! before it. The distance from the edge along the spline is not monotone
//! either (the neck comes back towards the edge), and the spline reaches
//! past every distance asked.
//!
//! What holds: no size here is refused as too large in a plane across the
//! edge (`Shown::Across`: the curve of sections grown from the edge is
//! followed through its turns, on to the size); every body built is valid
//! and has the volume worked out in the section for the first section of
//! the size along that curve (the region between the edge, the two feet
//! and the ball's arc, or the cut line; Green's theorem along the spline,
//! sampled finely); and the sizes built and refused are the ones pinned
//! below (those refused are work owed, docs/design/blends.md › *A ball the
//! flat estimate does not settle*). Extruded (convex: the material between
//! the faces; concave: the air between them), three scales, unturned and
//! turned.

// Test code: a failure in a helper is a failed test.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_kernel::chamfer::{ChamferEdge, ChamferSize, chamfer};
use craft3d_kernel::extrude::extrude;
use craft3d_kernel::fillet::{FilletEdge, fillet};
use craft3d_kernel::profile::{Curve2, SketchCurve, Spline2, detect_profiles};
use craft3d_kernel::{KernelError, Shown};
use craft3d_math::{Frame, Portable, Tolerance, Vec3};
use craft3d_topo::{Body, EdgeId, FaceId, check, mass_properties};

/// The spline's control points: from the edge at the origin up into the
/// bulb, over it, down to the neck at about (3, 0.4), and up and away.
const BOTTLE: [[f64; 2]; 11] = [
    [0.0, 0.0],
    [0.4, 0.4],
    [0.41, 1.42],
    [2.02, 1.75],
    [2.89, 0.97],
    [3.0, 0.35],
    [3.6, 0.4],
    [5.0, 1.9],
    [8.0, 4.9],
    [11.0, 7.9],
    [14.0, 10.9],
];
const LENGTH: f64 = 20.0;
const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];
const RADII: [f64; 12] = [
    0.3, 0.5, 0.7, 0.78, 0.79, 0.8, 0.85, 1.0, 1.5, 2.0, 3.0, 4.0,
];
const DISTANCES: [f64; 11] = [0.5, 1.0, 1.5, 2.0, 2.5, 2.8, 3.0, 3.2, 3.5, 4.0, 6.0];
/// The fillets refused, by radius: at every scale, unturned and turned,
/// convex and concave (each refusal's words are checked to be other than
/// too large in a plane across the edge).
const FILLETS_REFUSED: [f64; 0] = [];
/// The chamfers refused, by distance, as [`FILLETS_REFUSED`].
const CHAMFERS_REFUSED: [f64; 0] = [];

/// The clamped cubic spline of [`BOTTLE`], in the section.
struct Spline {
    ctrl: Vec<[f64; 2]>,
    knots: Vec<f64>,
}

impl Spline {
    fn new() -> Spline {
        let inner = BOTTLE.len() - 4;
        let mut knots = vec![0.0; 4];
        for i in 1..=inner {
            knots.push(i as f64 / (inner + 1) as f64);
        }
        knots.extend([1.0; 4]);
        Spline {
            ctrl: BOTTLE.to_vec(),
            knots,
        }
    }

    fn at(&self, t: f64) -> [f64; 2] {
        de_boor(&self.ctrl, &self.knots, 3, t)
    }

    fn deriv(&self, t: f64) -> [f64; 2] {
        let k = &self.knots;
        let c = &self.ctrl;
        let q: Vec<[f64; 2]> = (0..c.len() - 1)
            .map(|i| {
                let den = k[i + 4] - k[i + 1];
                let s = if den > 0.0 { 3.0 / den } else { 0.0 };
                [s * (c[i + 1][0] - c[i][0]), s * (c[i + 1][1] - c[i][1])]
            })
            .collect();
        de_boor(&q, &k[1..k.len() - 1], 2, t)
    }

    /// The ball resting on the line v = 0 whose foot on the spline is at
    /// `t`: its radius and centre.
    fn ball_at(&self, t: f64) -> Option<(f64, [f64; 2])> {
        let p = self.at(t);
        let d = self.deriv(t);
        let l = d[0].phypot(d[1]);
        if l.is_nan() || l <= 0.0 {
            return None;
        }
        let n = [d[1] / l, -d[0] / l];
        let den = 1.0 - n[1];
        if den.is_nan() || den <= 1e-12 {
            return None;
        }
        let r = p[1] / den;
        Some((r, [p[0] + r * n[0], r]))
    }

    /// The first `t` from the edge out at which `f` crosses nothing.
    fn first_root(f: impl Fn(f64) -> Option<f64>) -> Option<f64> {
        let n = 20_000;
        let mut prev = (1e-6, f(1e-6));
        for i in 1..=n {
            let t = 1e-6 + (1.0 - 2e-6) * f64::from(i) / f64::from(n);
            let now = f(t);
            if let (Some(a), Some(b)) = (prev.1, now)
                && a * b <= 0.0
                && a != b
            {
                let (mut lo, mut hi) = (prev.0, t);
                for _ in 0..80 {
                    let m = 0.5 * (lo + hi);
                    if f(m).unwrap_or(0.0) * a > 0.0 {
                        lo = m;
                    } else {
                        hi = m;
                    }
                }
                return Some(0.5 * (lo + hi));
            }
            prev = (t, now);
        }
        None
    }

    /// The area of the region bounded by the edge (the origin), the line
    /// v = 0 out to `foot`, the path `between` from there to the spline at
    /// `ts`, and the spline back to the edge (Green's theorem, the path
    /// and the spline sampled finely).
    fn area(&self, foot: f64, between: &[[f64; 2]], ts: f64) -> f64 {
        let mut pts: Vec<[f64; 2]> = vec![[0.0, 0.0], [foot, 0.0]];
        pts.extend_from_slice(between);
        let m = 40_000;
        for i in (0..=m).rev() {
            pts.push(self.at(ts * f64::from(i) / f64::from(m)));
        }
        let s: f64 = pts
            .windows(2)
            .map(|w| w[0][0] * w[1][1] - w[1][0] * w[0][1])
            .sum();
        0.5 * s.abs()
    }

    /// The fillet of radius `r`: the first ball of that radius along the
    /// curve grown from the edge, and the area it takes from the section.
    fn fillet_area(&self, r: f64) -> f64 {
        let ts = Spline::first_root(|t| self.ball_at(t).map(|(x, _)| x - r)).unwrap();
        let (_, c) = self.ball_at(ts).unwrap();
        let f2 = self.at(ts);
        // The arc from the foot on the line (straight below the centre) to
        // the foot on the spline, on the edge's side.
        let a1 = -0.5 * std::f64::consts::PI;
        let a2 = (f2[1] - c[1]).patan2(f2[0] - c[0]);
        let tau = 2.0 * std::f64::consts::PI;
        let mut ccw = a2 - a1;
        while ccw < 0.0 {
            ccw += tau;
        }
        let cw = ccw - tau;
        let mid = |sweep: f64| {
            let a = a1 + 0.5 * sweep;
            [c[0] + r * a.pcos(), c[1] + r * a.psin()]
        };
        let near = |p: [f64; 2]| p[0].phypot(p[1]);
        let sweep = if near(mid(ccw)) < near(mid(cw)) {
            ccw
        } else {
            cw
        };
        let m = 40_000;
        let arc: Vec<[f64; 2]> = (1..=m)
            .map(|i| {
                let a = a1 + sweep * f64::from(i) / f64::from(m);
                [c[0] + r * a.pcos(), c[1] + r * a.psin()]
            })
            .collect();
        self.area(c[0], &arc, ts)
    }

    /// The chamfer of `d` along both faces: its cut point on the spline the
    /// first point of it `d` from the edge, and the area it takes.
    fn chamfer_area(&self, d: f64) -> f64 {
        let ts = Spline::first_root(|t| {
            let p = self.at(t);
            Some(p[0].phypot(p[1]) - d)
        })
        .unwrap();
        self.area(d, &[self.at(ts)], ts)
    }
}

fn de_boor(ctrl: &[[f64; 2]], knots: &[f64], p: usize, t: f64) -> [f64; 2] {
    let n = ctrl.len();
    let mut span = p;
    while span + 1 < n && knots[span + 1] <= t {
        span += 1;
    }
    let mut d: Vec<[f64; 2]> = (0..=p).map(|j| ctrl[span - p + j]).collect();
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

/// Unturned, and turned and moved away from the origin.
fn frames(k: f64) -> [(Frame, &'static str); 2] {
    [
        (
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap(),
            "unturned",
        ),
        (
            Frame::new(
                Vec3::new(130.0, -70.0, 45.0) * k,
                Vec3::new(1.0, 2.0, 3.0),
                Vec3::new(1.0, 0.0, 0.2),
            )
            .unwrap(),
            "turned",
        ),
    ]
}

/// The edge nearest `p`.
fn edge_near(body: &Body, p: Vec3) -> EdgeId {
    let (i, _) = body
        .edges
        .iter()
        .enumerate()
        .map(|(i, e)| {
            let d = (0..=64)
                .map(|j| {
                    let t = e.range.0 + (e.range.1 - e.range.0) * f64::from(j) / 64.0;
                    e.curve.eval(t).distance(p)
                })
                .fold(f64::INFINITY, f64::min);
            (i, d)
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap();
    EdgeId(i as u32)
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

/// The bottle extruded [`LENGTH`], times `k`, in `frame` (convex: the
/// material between the line and the spline; concave: the air between
/// them); its edge at the origin and the spline's face there.
fn bottle(k: f64, frame: &Frame, concave: bool, tol: &Tolerance) -> (Body, EdgeId, FaceId) {
    let s = |p: [f64; 2]| [p[0] * k, p[1] * k];
    let line = |id: u64, a: [f64; 2], b: [f64; 2]| SketchCurve {
        id,
        curve: Curve2::Line {
            start: s(a),
            end: s(b),
        },
    };
    let knots = Spline::new().knots;
    let spline = |id: u64, c: Vec<[f64; 2]>| SketchCurve {
        id,
        curve: Curve2::Spline(Spline2 {
            degree: 3,
            knots: knots.clone(),
            control: c.into_iter().map(s).collect(),
        }),
    };
    let curves = if concave {
        vec![
            spline(1, BOTTLE.to_vec()),
            line(2, [14.0, 10.9], [14.0, 20.0]),
            line(3, [14.0, 20.0], [-10.0, 20.0]),
            line(4, [-10.0, 20.0], [-10.0, -10.0]),
            line(5, [-10.0, -10.0], [30.0, -10.0]),
            line(6, [30.0, -10.0], [30.0, 0.0]),
            line(7, [30.0, 0.0], [0.0, 0.0]),
        ]
    } else {
        vec![
            line(1, [0.0, 0.0], [30.0, 0.0]),
            line(2, [30.0, 0.0], [30.0, 10.9]),
            line(3, [30.0, 10.9], [14.0, 10.9]),
            spline(4, BOTTLE.iter().rev().copied().collect()),
        ]
    };
    let profiles = detect_profiles(&curves, tol).unwrap();
    let body = extrude(&profiles, frame, 0.0, LENGTH * k, tol)
        .unwrap()
        .body;
    assert_eq!(check(&body, tol), [], "the bottle itself");
    let edge = edge_near(&body, frame.origin() + frame.z() * (0.5 * LENGTH * k));
    let spline_face = *faces_of(&body, edge)
        .iter()
        .find(|f| body.face(**f).unwrap().surface.kind() != "plane")
        .unwrap();
    (body, edge, spline_face)
}

/// What one blend did, for the summary.
fn outcome(
    what: &str,
    size: f64,
    result: Result<Body, KernelError>,
    (before, expected, k, sign): (f64, f64, f64, f64),
    tol: &Tolerance,
    (refused, wrong): (&mut Vec<f64>, &mut Vec<String>),
) {
    match result {
        Err(
            e @ (KernelError::FilletTooLarge {
                shown: Shown::Across,
                ..
            }
            | KernelError::ChamferTooLarge {
                shown: Shown::Across,
                ..
            }),
        ) => wrong.push(format!(
            "{what} {size}: said too large in a plane across the edge, though the curve grown from the edge reaches it: {e}"
        )),
        Err(e) => {
            println!("BOTTLE {what} {size}: refused: {e}");
            refused.push(size);
        }
        Ok(body) => {
            let defects = check(&body, tol);
            let after = mass_properties(&body).unwrap().volume;
            let dv = (after - before) / (k * k * k);
            let want = sign * LENGTH * expected;
            let rel = (dv - want).abs() / want.abs();
            println!("BOTTLE {what} {size}: built, dV {dv:.9} against {want:.9}, off {rel:.1e}");
            if !defects.is_empty() || rel.is_nan() || rel > 1e-6 {
                wrong.push(format!(
                    "{what} {size}: built, dV {dv:.9} against {want:.9} (off {rel:.1e}), defects {defects:?}"
                ));
            }
        }
    }
}

#[test]
fn a_neck_past_the_bulb_bounds_no_blend() {
    let spline = Spline::new();
    let fillets: Vec<f64> = RADII.iter().map(|r| spline.fillet_area(*r)).collect();
    let chamfers: Vec<f64> = DISTANCES.iter().map(|d| spline.chamfer_area(*d)).collect();
    let mut wrong = Vec::new();
    for concave in [false, true] {
        // A convex fillet or chamfer takes the region away, a concave one
        // fills it.
        let sign = if concave { 1.0 } else { -1.0 };
        for k in SCALES {
            let tol = Tolerance::new(1e-6 * k, 1e-9).unwrap();
            for (frame, name) in frames(k) {
                let (body, edge, spline_face) = bottle(k, &frame, concave, &tol);
                let before = mass_properties(&body).unwrap().volume;
                let what = format!(
                    "{} k={k} {name}",
                    if concave { "concave" } else { "convex" }
                );
                let mut refused = Vec::new();
                for (r, area) in RADII.iter().zip(&fillets) {
                    let made = fillet(
                        &body,
                        &[FilletEdge {
                            edge,
                            radius: r * k,
                        }],
                        &tol,
                    )
                    .map(|m| m.body);
                    outcome(
                        &format!("{what} fillet"),
                        *r,
                        made,
                        (before, *area, k, sign),
                        &tol,
                        (&mut refused, &mut wrong),
                    );
                }
                if refused != FILLETS_REFUSED {
                    wrong.push(format!(
                        "{what}: fillets refused {refused:?}, pinned {FILLETS_REFUSED:?}"
                    ));
                }
                let mut refused = Vec::new();
                for (d, area) in DISTANCES.iter().zip(&chamfers) {
                    let made = chamfer(
                        &body,
                        &[ChamferEdge {
                            edge,
                            first: spline_face,
                            size: ChamferSize::Distances {
                                first: d * k,
                                second: d * k,
                            },
                        }],
                        &tol,
                    )
                    .map(|m| m.body);
                    outcome(
                        &format!("{what} chamfer"),
                        *d,
                        made,
                        (before, *area, k, sign),
                        &tol,
                        (&mut refused, &mut wrong),
                    );
                }
                if refused != CHAMFERS_REFUSED {
                    wrong.push(format!(
                        "{what}: chamfers refused {refused:?}, pinned {CHAMFERS_REFUSED:?}"
                    ));
                }
            }
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}
