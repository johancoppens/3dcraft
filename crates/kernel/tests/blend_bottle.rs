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
//! The chamfer's counterpart, a hook (the distance from the edge along the
//! spline rises to 4.727, falls to 2.489 as the spline curls back towards
//! the edge, and rises again along the floor): a cut point at every
//! distance asked lies on the spline, the first one out from the edge on
//! the branch out at 45° for a distance below 4.727, and past the curl on
//! the branch along the floor beyond it. Between 2.489 and 4.727 the line
//! to the first one crosses the curl for most distances (3 and 4 here):
//! such a chamfer passes through the face: built on main and in 0.3.1,
//! refused since 2026-12-04 (below; its kin in `blend_curl.rs`).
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
/// The bottle with a neck so narrow that the ball under it is 0.0032 (the
/// second review's design C), below the share a growing that ends at half
/// its first share would follow: 1/128.
const NECK: [[f64; 2]; 11] = [
    [0.0, 0.0],
    [0.4, 0.4],
    [0.41, 1.42],
    [2.02, 1.75],
    [2.89, 0.97],
    [3.0, -0.058],
    [3.6, -0.042],
    [5.0, 1.9],
    [8.0, 4.9],
    [11.0, 7.9],
    [14.0, 10.9],
];
/// The hook's control points: from the edge out at 45°, over a curl that
/// comes back towards the edge to about (2.4, 0.64), and away along the
/// floor 0.45 to 1 above it.
const HOOK: [[f64; 2]; 11] = [
    [0.0, 0.0],
    [0.6, 0.6],
    [2.2, 2.2],
    [4.0, 3.0],
    [4.4, 1.6],
    [3.0, 0.9],
    [2.0, 0.6],
    [3.5, 0.45],
    [7.0, 0.5],
    [10.0, 0.7],
    [14.0, 1.0],
];
const LENGTH: f64 = 20.0;
const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

/// One spline and the sizes asked of it, with those refused (at every
/// scale, unturned and turned, convex and concave; each refusal's words
/// are checked to be other than too large in a plane across the edge).
struct Design {
    name: &'static str,
    ctrl: &'static [[f64; 2]],
    radii: &'static [f64],
    fillets_refused: &'static [f64],
    distances: &'static [f64],
    chamfers_refused: &'static [f64],
}

const DESIGNS: [Design; 3] = [
    Design {
        name: "bottle",
        ctrl: &BOTTLE,
        radii: &[
            0.3, 0.5, 0.7, 0.78, 0.79, 0.8, 0.82, 0.85, 0.9, 1.0, 1.5, 2.0, 3.0, 4.0,
        ],
        // 0.7, 0.78 and 0.79, whose ball grown from the edge is the one in
        // the bulb (clear of the spline): the blend's body is invalid
        // (*"a blend along a freeform edge produced an invalid body: the
        // loops of face 6 do not bound a region"*), as on main; owed.
        fillets_refused: &[0.7, 0.78, 0.79],
        distances: &[0.5, 1.0, 1.5, 2.0, 2.5, 2.8, 3.0, 3.2, 3.5, 4.0, 6.0],
        chamfers_refused: &[],
    },
    Design {
        name: "hook",
        ctrl: &HOOK,
        radii: &[],
        fillets_refused: &[],
        // 2.6: the line to the cut point out at 45° clear of the curl; 5 and
        // 6: past the curl's turn, on the branch along the floor.
        distances: &[1.0, 2.0, 2.6, 5.0, 6.0],
        chamfers_refused: &[],
    },
    Design {
        name: "neck",
        ctrl: &NECK,
        radii: &[0.3, 0.5, 0.8, 0.85, 0.9, 1.0, 1.5, 2.0, 3.0, 4.0],
        fillets_refused: &[],
        distances: &[],
        chamfers_refused: &[],
    },
];

/// The clamped cubic spline of a design, in the section.
struct Spline {
    ctrl: Vec<[f64; 2]>,
    knots: Vec<f64>,
}

impl Spline {
    fn new(ctrl: &[[f64; 2]]) -> Spline {
        let inner = ctrl.len() - 4;
        let mut knots = vec![0.0; 4];
        for i in 1..=inner {
            knots.push(i as f64 / (inner + 1) as f64);
        }
        knots.extend([1.0; 4]);
        Spline {
            ctrl: ctrl.to_vec(),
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
        // The oracle's premise: the ball is clear of the spline.
        let clear = (0..=40_000)
            .map(|j| {
                let q = self.at(f64::from(j) / 40_000.0);
                (q[0] - c[0]).phypot(q[1] - c[1])
            })
            .fold(f64::INFINITY, f64::min);
        assert!(clear >= r - 1e-6, "the ball of {r} enters the spline");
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
        // The oracle's premise: the line from the floor to the cut point
        // crosses the spline nowhere else.
        assert!(
            !self.crosses([d, 0.0], self.at(ts), ts),
            "the line of {d} crosses the spline"
        );
        self.area(d, &[self.at(ts)], ts)
    }

    /// Whether the segment from `a` to `b` (the spline's point at `tb`)
    /// crosses the spline away from `b` (the spline sampled finely).
    fn crosses(&self, a: [f64; 2], b: [f64; 2], tb: f64) -> bool {
        let side = |p: [f64; 2], q: [f64; 2], r: [f64; 2]| {
            (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
        };
        let n = 20_000;
        (0..n).any(|j| {
            let (t0, t1) = (f64::from(j) / f64::from(n), f64::from(j + 1) / f64::from(n));
            if (t0 - tb).abs() < 3e-4 || (t1 - tb).abs() < 3e-4 {
                return false;
            }
            let (c, d) = (self.at(t0), self.at(t1));
            side(a, b, c) * side(a, b, d) < 0.0 && side(c, d, a) * side(c, d, b) < 0.0
        })
    }

    /// The first cut point `d` out from the edge, and its parameter.
    fn cut_point(&self, d: f64) -> ([f64; 2], f64) {
        let ts = Spline::first_root(|t| {
            let p = self.at(t);
            Some(p[0].phypot(p[1]) - d)
        })
        .unwrap();
        (self.at(ts), ts)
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

/// The spline `ctrl` with the floor extruded [`LENGTH`], times `k`, in
/// `frame` (convex: the material between the line and the spline; concave:
/// the air between them); its edge at the origin and the spline's face
/// there.
fn body_of(
    ctrl: &[[f64; 2]],
    k: f64,
    frame: &Frame,
    concave: bool,
    tol: &Tolerance,
) -> (Body, EdgeId, FaceId) {
    let end = *ctrl.last().unwrap();
    let s = |p: [f64; 2]| [p[0] * k, p[1] * k];
    let line = |id: u64, a: [f64; 2], b: [f64; 2]| SketchCurve {
        id,
        curve: Curve2::Line {
            start: s(a),
            end: s(b),
        },
    };
    let knots = Spline::new(ctrl).knots;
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
            spline(1, ctrl.to_vec()),
            line(2, end, [end[0], 20.0]),
            line(3, [end[0], 20.0], [-10.0, 20.0]),
            line(4, [-10.0, 20.0], [-10.0, -10.0]),
            line(5, [-10.0, -10.0], [30.0, -10.0]),
            line(6, [30.0, -10.0], [30.0, 0.0]),
            line(7, [30.0, 0.0], [0.0, 0.0]),
        ]
    } else {
        vec![
            line(1, [0.0, 0.0], [30.0, 0.0]),
            line(2, [30.0, 0.0], [30.0, end[1]]),
            line(3, [30.0, end[1]], end),
            spline(4, ctrl.iter().rev().copied().collect()),
        ]
    };
    let profiles = detect_profiles(&curves, tol).unwrap();
    let body = extrude(&profiles, frame, 0.0, LENGTH * k, tol)
        .unwrap()
        .body;
    assert_eq!(check(&body, tol), [], "the body itself");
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
    let mut wrong = Vec::new();
    for design in &DESIGNS {
        run(design, &mut wrong);
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// Every size of `design`, every scale, frame and side; what is wrong into
/// `wrong`.
fn run(design: &Design, wrong: &mut Vec<String>) {
    let spline = Spline::new(design.ctrl);
    let fillets: Vec<f64> = design
        .radii
        .iter()
        .map(|r| spline.fillet_area(*r))
        .collect();
    let chamfers: Vec<f64> = design
        .distances
        .iter()
        .map(|d| spline.chamfer_area(*d))
        .collect();
    for concave in [false, true] {
        // A convex fillet or chamfer takes the region away, a concave one
        // fills it.
        let sign = if concave { 1.0 } else { -1.0 };
        for k in SCALES {
            let tol = Tolerance::new(1e-6 * k, 1e-9).unwrap();
            for (frame, name) in frames(k) {
                let (body, edge, spline_face) = body_of(design.ctrl, k, &frame, concave, &tol);
                let before = mass_properties(&body).unwrap().volume;
                let what = format!(
                    "{} {} k={k} {name}",
                    design.name,
                    if concave { "concave" } else { "convex" }
                );
                let mut refused = Vec::new();
                for (r, area) in design.radii.iter().zip(&fillets) {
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
                        (&mut refused, &mut *wrong),
                    );
                }
                if refused != design.fillets_refused {
                    wrong.push(format!(
                        "{what}: fillets refused {refused:?}, pinned {:?}",
                        design.fillets_refused
                    ));
                }
                let mut refused = Vec::new();
                for (d, area) in design.distances.iter().zip(&chamfers) {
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
                        (&mut refused, &mut *wrong),
                    );
                }
                if refused != design.chamfers_refused {
                    wrong.push(format!(
                        "{what}: chamfers refused {refused:?}, pinned {:?}",
                        design.chamfers_refused
                    ));
                }
            }
        }
    }
}

/// The hook's chamfers of 3 and 4, whose line from the floor to the first
/// cut point out from the edge crosses the curl (worked out in the
/// section), passing through the face: built on main and in 0.3.1 (a wrong
/// body found here, 2026-12-04: the region the body lost held air, 0.060
/// and 0.566 per unit of length), refused since (`Reason::ThroughBeyond`,
/// `rolling::shown::passes_through`; the curl's kin in `blend_curl.rs`).
/// Convex and concave, at 1e-3, 1 and 1e3, unturned and turned.
#[test]
fn a_chamfer_line_through_the_curl_is_refused() {
    let spline = Spline::new(&HOOK);
    let mut wrong = Vec::new();
    for d in [3.0, 4.0] {
        let (point, t) = spline.cut_point(d);
        assert!(
            spline.crosses([d, 0.0], point, t),
            "{d}: the line misses the curl"
        );
        for concave in [false, true] {
            for k in SCALES {
                let tol = Tolerance::new(1e-6 * k, 1e-9).unwrap();
                for (frame, name) in frames(k) {
                    let (body, edge, spline_face) = body_of(&HOOK, k, &frame, concave, &tol);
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
                    );
                    match made {
                        Ok(_) => wrong.push(format!("{d} concave={concave} k={k} {name}: built")),
                        Err(e)
                            if !e
                                .to_string()
                                .contains("curls back across the chamfer's line") =>
                        {
                            wrong.push(format!("{d} concave={concave} k={k} {name}: {e}"));
                        }
                        Err(_) => {}
                    }
                }
            }
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// The bottle with its neck control points lowered to `a` (0.35 is the
/// bottle's, -0.058 the narrow neck's): the two at the neck, the second
/// kept as far above the first as the two designs have it, in proportion.
fn necked(a: f64) -> Vec<[f64; 2]> {
    let mut ctrl = BOTTLE.to_vec();
    ctrl[5][1] = a;
    ctrl[6][1] = a + 0.016 + 0.034 * (a + 0.058) / 0.408;
    ctrl
}

/// The radius of the ball under the neck of `ctrl`: the least along the
/// curve of balls past the bulb (half the gap at the neck's bottom, near
/// enough), by samples and a golden section about the least.
fn neck_ball(ctrl: &[[f64; 2]]) -> f64 {
    let spline = Spline::new(ctrl);
    let r = |t: f64| spline.ball_at(t).map_or(f64::INFINITY, |(r, _)| r);
    let (lo, hi) = (0.35, 0.8);
    let n = 20_000;
    let step = (hi - lo) / f64::from(n);
    let (mut best, mut best_t) = (f64::INFINITY, lo);
    for i in 0..=n {
        let t = lo + step * f64::from(i);
        if r(t) < best {
            (best, best_t) = (r(t), t);
        }
    }
    let (mut a, mut b) = (best_t - step, best_t + step);
    for _ in 0..100 {
        let m1 = a + (b - a) * 0.381_966;
        let m2 = b - (b - a) * 0.381_966;
        if r(m1) < r(m2) {
            b = m2;
        } else {
            a = m1;
        }
    }
    best.min(r(0.5 * (a + b)))
}

/// The bottle's neck narrowed until the ball under it is 1/100, 1/1000 and
/// 1/10 000 of the radius asked (1) and twice the tolerance (2e-6 at every
/// scale): the ball rolled out from the edge reaches 0.8, 1 and 1.5 past
/// the neck, so none of them is refused as what one plane shows; each one
/// built is right by Green's theorem (the first ball of the radius along
/// the curve of balls, past the neck), and those refused are pinned with
/// their neck (the growing's steps through a neck of a few tolerances run
/// out: the refusal as before).
#[test]
fn a_neck_of_any_width_is_followed_through() {
    let mut wrong = Vec::new();
    for (target, refused_pinned) in [
        (1e-2, &[][..]),
        (1e-3, &[][..]),
        (1e-4, &[][..]),
        (2e-6, &[][..]),
    ] {
        let (mut lo, mut hi) = (-0.1, 0.35);
        for _ in 0..80 {
            let middle = 0.5 * (lo + hi);
            if neck_ball(&necked(middle)) < target {
                lo = middle;
            } else {
                hi = middle;
            }
        }
        let ctrl = necked(0.5 * (lo + hi));
        let found = neck_ball(&ctrl);
        assert!(
            (found - target).abs() <= 1e-3 * target,
            "the neck for {target}: {found}"
        );
        let design = Design {
            name: "narrowed",
            ctrl: Box::leak(ctrl.into_boxed_slice()),
            radii: &[0.8, 1.0, 1.5],
            fillets_refused: refused_pinned,
            distances: &[],
            chamfers_refused: &[],
        };
        println!(
            "BOTTLE narrowed to {target}: neck point {:.12}",
            0.5 * (lo + hi)
        );
        run(&design, &mut wrong);
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}
