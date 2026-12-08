//! Chamfers and fillets beside a face that curls back towards the edge
//! beyond the cut line or the ball's foot (2026-12-04: a wrong body found
//! on main and in 0.3.1, the hook of `blend_bottle.rs`). A straight edge
//! between the plane v = 0 and an extruded clamped cubic spline that runs
//! out from the edge, over a curl that comes back towards the edge, and
//! away along the floor; in a plane across the edge the chamfer's line
//! from the floor to the first cut point out from the edge (the fillet's
//! arc) can cross the curl. A chamfer or a fillet whose face the curl
//! crosses (worked out in the section, by the spline's own points) passes
//! through that face, and is refused; one whose face it keeps clear of is
//! built, and takes away (adds) what Green's theorem gives for the region
//! between the edge, the two feet and the line (the arc), times the
//! length, or Pappus's for a ring.
//!
//! The kin: the curl on the face the second distance is measured along
//! (the hook mirrored), on both faces (the hook and its mirror image
//! across the floor), a wall that waves across the line several times,
//! the curl deep enough to cross a fillet's arc, a curl that only touches
//! the line (within the tolerance: built, as a chamfer within the
//! tolerance of one is; past it by four tolerances: refused), the hook and
//! the deep curl revolved into rings. Convex (the material between the faces) and
//! concave (the air), at 1e-3, 1 and 1e3, unturned and turned.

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
use craft3d_kernel::revolve::revolve;
use craft3d_math::{Frame, Portable, Tolerance, Vec3};
use craft3d_topo::{Body, EdgeId, FaceId, check, mass_properties};

/// Out from the edge at 45°, over a curl that comes back towards the edge
/// to about (2.4, 0.64), and away along the floor 0.45 to 1 above it.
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

/// The hook with its curl coming back to about (0.89, 0.25), deep enough
/// into the corner to cross the arc of a fillet of 0.7.
const DEEP: [[f64; 2]; 11] = [
    [0.0, 0.0],
    [0.6, 0.6],
    [2.2, 2.2],
    [4.0, 3.0],
    [4.4, 1.6],
    [2.2, 0.7],
    [0.4, 0.22],
    [1.6, 0.12],
    [6.0, 0.2],
    [10.0, 0.6],
    [14.0, 1.0],
];

/// The hook whose curl waves back and forth on its way down: the chamfer's
/// line crosses it four or six times.
const WAVE: [[f64; 2]; 14] = [
    [0.0, 0.0],
    [0.6, 0.6],
    [2.2, 2.2],
    [4.0, 3.0],
    [5.0, 2.2],
    [1.6, 2.0],
    [4.6, 1.45],
    [1.6, 1.1],
    [4.4, 0.75],
    [1.8, 0.55],
    [3.5, 0.4],
    [7.0, 0.5],
    [10.0, 0.7],
    [14.0, 1.0],
];

const LENGTH: f64 = 20.0;
const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];
/// The revolved hook's axis: parallel to v at u = -AXIS.
const AXIS: f64 = 30.0;

/// How the spline makes the body.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Kind {
    /// The spline and the floor v = 0.
    Floor,
    /// The same mirrored across u = v: the curl on the face the second
    /// distance is measured along.
    Mirrored,
    /// The spline and its mirror image across the floor, instead of it.
    Both,
}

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

    /// The ball resting on the floor whose foot on the spline is at `t`:
    /// its radius and centre.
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

    /// The region bounded by the edge (the origin), the floor out to
    /// `foot`, the path `between` from there to the spline at `ts`, and the
    /// spline back to the edge: its area and its first moment about the
    /// axis u = -AXIS (Green's theorem, the path and the spline sampled
    /// finely).
    fn region(&self, foot: f64, between: &[[f64; 2]], ts: f64) -> (f64, f64) {
        let mut pts: Vec<[f64; 2]> = vec![[0.0, 0.0], [foot, 0.0]];
        pts.extend_from_slice(between);
        let m = 40_000;
        for i in (0..=m).rev() {
            pts.push(self.at(ts * f64::from(i) / f64::from(m)));
        }
        let (mut s, mut moment) = (0.0, 0.0);
        for w in pts.windows(2) {
            let (p, q) = (w[0], w[1]);
            s += p[0] * q[1] - q[0] * p[1];
            let (x0, x1) = (p[0] + AXIS, q[0] + AXIS);
            moment += 0.5 * (x0 * x0 + x0 * x1 + x1 * x1) / 3.0 * (q[1] - p[1]);
        }
        let sign = if s < 0.0 { -1.0 } else { 1.0 };
        (0.5 * s.abs(), sign * moment)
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

    /// How far the spline beyond `tb` comes onto the edge's side (the
    /// origin's) of the segment from `a` to `b`, where it lies between the
    /// segment's ends, at most: negative where it never does.
    fn penetration(&self, a: [f64; 2], b: [f64; 2], tb: f64) -> f64 {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let len = dx.phypot(dy);
        let along = [dx / len, dy / len];
        let mut normal = [-along[1], along[0]];
        if normal[0] * (0.0 - a[0]) + normal[1] * (0.0 - a[1]) < 0.0 {
            normal = [-normal[0], -normal[1]];
        }
        let measure = |t: f64| {
            let p = self.at(t);
            let (u, v) = (p[0] - a[0], p[1] - a[1]);
            let at = u * along[0] + v * along[1];
            if at > 0.0 && at < len {
                u * normal[0] + v * normal[1]
            } else {
                f64::NEG_INFINITY
            }
        };
        let n = 40_000;
        let start = tb + 1e-4;
        let step = (1.0 - start) / f64::from(n);
        let (mut best, mut best_t) = (f64::NEG_INFINITY, start);
        for i in 0..=n {
            let t = start + step * f64::from(i);
            let c = measure(t);
            if c > best {
                (best, best_t) = (c, t);
            }
        }
        if !best.is_finite() {
            return best;
        }
        // Golden section about the best sample.
        let (mut lo, mut hi) = ((best_t - step).max(start), (best_t + step).min(1.0));
        for _ in 0..80 {
            let m1 = lo + (hi - lo) * 0.381_966;
            let m2 = hi - (hi - lo) * 0.381_966;
            if measure(m1) < measure(m2) {
                lo = m1;
            } else {
                hi = m2;
            }
        }
        best.max(measure(0.5 * (lo + hi)))
    }

    /// The fillet of radius `r`: the first ball of that radius along the
    /// curve grown from the edge, its region (area and moment), and how far
    /// the spline beyond its foot comes out of the ball between the rays
    /// through the feet, at most (negative where it never does).
    fn fillet(&self, r: f64) -> ((f64, f64), f64) {
        let ts = Spline::first_root(|t| self.ball_at(t).map(|(x, _)| x - r)).unwrap();
        let (_, c) = self.ball_at(ts).unwrap();
        let f2 = self.at(ts);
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
        let region = self.region(c[0], &arc, ts);
        // Between the rays: on the second ray's side of the first and the
        // first's of the second, turned the way the arc turns.
        let ra = [0.0, -r];
        let rb = [f2[0] - c[0], f2[1] - c[1]];
        let turn = if ra[0] * rb[1] - ra[1] * rb[0] > 0.0 {
            1.0
        } else {
            -1.0
        };
        let mut out = f64::NEG_INFINITY;
        let n = 40_000;
        for i in 0..=n {
            let t = ts + 1e-4 + (1.0 - ts - 1e-4) * f64::from(i) / f64::from(n);
            let p = self.at(t);
            let q = [p[0] - c[0], p[1] - c[1]];
            let s1 = turn * (ra[0] * q[1] - ra[1] * q[0]);
            let s2 = turn * (q[0] * rb[1] - q[1] * rb[0]);
            if s1 > 0.0 && s2 > 0.0 {
                out = out.max(q[0].phypot(q[1]) - r);
            }
        }
        (region, out)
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

/// The edges whose points all lie within `near` of where `on` puts them
/// nowhere (`on` of a point: how far it is from where the edge should be).
fn edges_where(body: &Body, on: impl Fn(Vec3) -> f64, near: f64) -> Vec<EdgeId> {
    body.edges
        .iter()
        .enumerate()
        .filter(|(_, e)| {
            (0..=16).all(|j| {
                let t = e.range.0 + (e.range.1 - e.range.0) * f64::from(j) / 16.0;
                on(e.curve.eval(t)) <= near
            })
        })
        .map(|(i, _)| EdgeId(i as u32))
        .collect()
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

/// The profile curves of `kind` for `ctrl`, times `k`.
fn curves(ctrl: &[[f64; 2]], kind: Kind, k: f64, concave: bool) -> Vec<SketchCurve> {
    let mirror = |p: [f64; 2]| match kind {
        Kind::Mirrored => [p[1], p[0]],
        Kind::Floor | Kind::Both => p,
    };
    let s = |p: [f64; 2]| {
        let p = mirror(p);
        [p[0] * k, p[1] * k]
    };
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
    let end = *ctrl.last().unwrap();
    let below: Vec<[f64; 2]> = ctrl.iter().map(|p| [p[0], -p[1]]).collect();
    match (kind, concave) {
        (Kind::Both, false) => vec![
            spline(1, ctrl.to_vec()),
            line(2, end, [end[0], -end[1]]),
            spline(3, below.iter().rev().copied().collect()),
        ],
        (Kind::Both, true) => vec![
            spline(1, ctrl.to_vec()),
            line(2, end, [end[0], 20.0]),
            line(3, [end[0], 20.0], [-10.0, 20.0]),
            line(4, [-10.0, 20.0], [-10.0, -20.0]),
            line(5, [-10.0, -20.0], [end[0], -20.0]),
            line(6, [end[0], -20.0], [end[0], -end[1]]),
            spline(7, below.iter().rev().copied().collect()),
        ],
        (_, true) => vec![
            spline(1, ctrl.to_vec()),
            line(2, end, [end[0], 20.0]),
            line(3, [end[0], 20.0], [-10.0, 20.0]),
            line(4, [-10.0, 20.0], [-10.0, -10.0]),
            line(5, [-10.0, -10.0], [30.0, -10.0]),
            line(6, [30.0, -10.0], [30.0, 0.0]),
            line(7, [30.0, 0.0], [0.0, 0.0]),
        ],
        (_, false) => vec![
            line(1, [0.0, 0.0], [30.0, 0.0]),
            line(2, [30.0, 0.0], [30.0, end[1]]),
            line(3, [30.0, end[1]], end),
            spline(4, ctrl.iter().rev().copied().collect()),
        ],
    }
}

/// The body of `ctrl` and `kind` extruded [`LENGTH`], times `k`, in
/// `frame`; its edge at the origin, and the face the first distance is
/// measured along (the floor where the curl is on the other face).
fn body_of(
    ctrl: &[[f64; 2]],
    kind: Kind,
    k: f64,
    frame: &Frame,
    concave: bool,
    tol: &Tolerance,
) -> (Body, EdgeId, FaceId) {
    let profiles = detect_profiles(&curves(ctrl, kind, k, concave), tol).unwrap();
    let body = extrude(&profiles, frame, 0.0, LENGTH * k, tol)
        .unwrap()
        .body;
    assert_eq!(check(&body, tol), [], "the body itself");
    let o = frame.origin();
    let (x, y) = (frame.x(), frame.y());
    let found = edges_where(
        &body,
        |p| {
            let q = p - o;
            q.dot(x).abs().max(q.dot(y).abs())
        },
        1e-9 * k,
    );
    assert_eq!(found.len(), 1, "the edge at the origin: {found:?}");
    let edge = found[0];
    let faces = faces_of(&body, edge);
    let plane = |f: &FaceId| body.face(*f).unwrap().surface.kind() == "plane";
    let first = match kind {
        Kind::Mirrored => *faces.iter().find(|f| plane(f)).unwrap(),
        // Both: the face above the floor's line, the hook itself.
        Kind::Floor | Kind::Both => *faces
            .iter()
            .find(|f| {
                !plane(f) && {
                    let face = body.face(**f).unwrap();
                    let (u, v) = face.surface.project(o + x * k + y * k).unwrap();
                    (face.surface.eval(u, v) - o).dot(y) > 0.0
                }
            })
            .unwrap(),
    };
    (body, edge, first)
}

/// The chamfer of `d` on `kind`: whether its line crosses the curl (by
/// more than `margin`, worked out), and its region's area.
fn chamfer_case(spline: &Spline, kind: Kind, d: f64) -> (f64, f64) {
    let (point, t) = spline.cut_point(d);
    let deep = match kind {
        Kind::Floor | Kind::Mirrored => spline.penetration([d, 0.0], point, t),
        // The line from the mirror image of the cut point to it: square to
        // the floor; each half against its own spline.
        Kind::Both => spline.penetration([point[0], -point[1]], point, t),
    };
    let area = match kind {
        Kind::Floor | Kind::Mirrored => spline.region(d, &[point], t).0,
        Kind::Both => 2.0 * spline.region(point[0], &[point], t).0,
    };
    (deep, area)
}

/// Every chamfer of `ctrl` and `kind` at `distances`: refused, in the
/// blend's words, where its line crosses the curl by more than three
/// tolerances; built, valid and with the volume of its region (to 1e-6),
/// where it keeps clear of it by more than half a tolerance. What is wrong
/// into `wrong`; how many were refused into `refused`.
fn chamfers(
    name: &str,
    ctrl: &[[f64; 2]],
    kind: Kind,
    distances: &[f64],
    wrong: &mut Vec<String>,
) -> usize {
    let spline = Spline::new(ctrl);
    let cases: Vec<(f64, f64, f64)> = distances
        .iter()
        .map(|d| {
            let (deep, area) = chamfer_case(&spline, kind, *d);
            (*d, deep, area)
        })
        .collect();
    let mut refused = 0;
    for concave in [false, true] {
        let sign = if concave { 1.0 } else { -1.0 };
        for k in SCALES {
            let tol = Tolerance::new(1e-6 * k, 1e-9).unwrap();
            for (frame, frame_name) in frames(k) {
                let (body, edge, first) = body_of(ctrl, kind, k, &frame, concave, &tol);
                measured_as_main(&body, "a curled wall");
                let before = mass_properties(&body).unwrap().volume;
                for &(d, deep, area) in &cases {
                    let what =
                        format!("{name} {kind:?} concave={concave} k={k} {frame_name} d={d}");
                    let made = chamfer(
                        &body,
                        &[ChamferEdge {
                            edge,
                            first,
                            size: ChamferSize::Distances {
                                first: d * k,
                                second: d * k,
                            },
                        }],
                        &tol,
                    );
                    judge(
                        &what,
                        made.map(|m| m.body),
                        deep,
                        (before, area, k, sign),
                        &tol,
                        wrong,
                        &mut refused,
                    );
                }
            }
        }
    }
    refused
}

/// One blend against what the section says: `deep`, how far the face
/// crosses the blend's face (scale 1); `area`, the region's per unit of
/// length.
fn judge(
    what: &str,
    made: Result<Body, craft3d_kernel::KernelError>,
    deep: f64,
    (before, area, k, sign): (f64, f64, f64, f64),
    tol: &Tolerance,
    wrong: &mut Vec<String>,
    refused: &mut usize,
) {
    let crossed = deep > 3e-6;
    let clear = deep < 0.5e-6;
    match made {
        Ok(body) => {
            measured_as_main(&body, "a curled wall, chamfered");
            let after = mass_properties(&body).unwrap().volume;
            let dv = (after - before) / (k * k * k);
            let want = sign * LENGTH * area;
            let rel = (dv - want).abs() / want.abs();
            println!(
                "CURL {what}: built, dV {dv:.9} against {want:.9} (off {rel:.1e}), deep {deep:.3e}"
            );
            if crossed {
                wrong.push(format!(
                    "{what}: built through the curl (crosses by {deep:.3e}), dV {dv:.9}"
                ));
            } else if clear && (!check(&body, tol).is_empty() || rel.is_nan() || rel > 1e-6) {
                wrong.push(format!(
                    "{what}: built, dV {dv:.9} against {want:.9} (off {rel:.1e})"
                ));
            }
        }
        Err(e) => {
            let text = e.to_string();
            println!("CURL {what}: refused: {text}");
            *refused += 1;
            if clear {
                wrong.push(format!(
                    "{what}: refused, though clear of the curl by {:.3e}: {text}",
                    -deep
                ));
            } else if crossed && !text.contains("would pass through a face beside the edge") {
                wrong.push(format!("{what}: refused in other words: {text}"));
            }
        }
    }
}

/// The chamfers of the hook, its mirror image (the curl on the face the
/// second distance is measured along), the hook with its mirror image
/// across the floor (a curl on both faces), and the waving wall: every
/// line that crosses the curl refused, as passing through the face; every
/// one clear of it built right.
#[test]
fn a_chamfer_line_through_a_curl_is_refused_and_one_clear_of_it_is_right() {
    let mut wrong = Vec::new();
    let mut counts = Vec::new();
    for (name, ctrl, kind, distances) in [
        (
            "hook",
            &HOOK[..],
            Kind::Floor,
            &[1.0, 2.0, 2.6, 3.0, 3.5, 4.0, 4.5, 5.0, 6.0][..],
        ),
        (
            "hook",
            &HOOK[..],
            Kind::Mirrored,
            &[1.0, 2.6, 3.0, 4.0, 5.0][..],
        ),
        (
            "hook",
            &HOOK[..],
            Kind::Both,
            &[1.0, 2.0, 3.0, 4.0, 5.0, 6.0][..],
        ),
        (
            "wave",
            &WAVE[..],
            Kind::Floor,
            &[2.5, 3.0, 3.5, 4.0, 4.5, 5.0, 6.0][..],
        ),
    ] {
        let refused = chamfers(name, ctrl, kind, distances, &mut wrong);
        counts.push(format!("{name} {kind:?}: {refused} refused"));
    }
    println!("CURL counts: {}", counts.join("; "));
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// Fillets beside the deep curl and the hook: a fillet whose arc the curl
/// comes back across (beyond the ball's foot, out of the ball between the
/// rays, by more than three tolerances) is refused as passing through the
/// face; one it keeps clear of is built right, also where the curl enters
/// the ball outside the arc's region (behind the arc), which leaves the
/// region the fillet changes whole.
#[test]
fn a_fillet_arc_through_a_curl_is_refused_and_one_clear_of_it_is_right() {
    let mut wrong = Vec::new();
    for (name, ctrl, radii) in [
        ("deep", &DEEP[..], &[0.2, 0.3, 0.5, 0.7][..]),
        ("hook", &HOOK[..], &[0.3, 0.7, 1.0][..]),
    ] {
        let spline = Spline::new(ctrl);
        let cases: Vec<(f64, f64, f64)> = radii
            .iter()
            .map(|r| {
                let ((area, _), out) = spline.fillet(*r);
                (*r, out, area)
            })
            .collect();
        let mut refused = 0;
        for concave in [false, true] {
            let sign = if concave { 1.0 } else { -1.0 };
            for k in SCALES {
                let tol = Tolerance::new(1e-6 * k, 1e-9).unwrap();
                for (frame, frame_name) in frames(k) {
                    let (body, edge, _) = body_of(ctrl, Kind::Floor, k, &frame, concave, &tol);
                    let before = mass_properties(&body).unwrap().volume;
                    for &(r, out, area) in &cases {
                        let what =
                            format!("{name} fillet concave={concave} k={k} {frame_name} r={r}");
                        let made = fillet(
                            &body,
                            &[FilletEdge {
                                edge,
                                radius: r * k,
                            }],
                            &tol,
                        );
                        judge(
                            &what,
                            made.map(|m| m.body),
                            out,
                            (before, area, k, sign),
                            &tol,
                            &mut wrong,
                            &mut refused,
                        );
                    }
                }
            }
        }
        println!("CURL {name} fillets: {refused} refused");
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// The hook's chamfer where its line just touches the curl: found by
/// halving between 2.6 (clear) and 2.7 (through), the distance at which
/// the curl comes half a tolerance past the line is built (within the
/// tolerance a chamfer is one), and the one at which it comes four
/// tolerances past it is refused. At each scale the tolerance is 1e-6
/// times the scale, as the crossing is.
#[test]
fn a_curl_that_touches_the_chamfer_line() {
    let spline = Spline::new(&HOOK);
    let depth_at = |d: f64| {
        let (point, t) = spline.cut_point(d);
        spline.penetration([d, 0.0], point, t)
    };
    let distance_for = |target: f64| {
        let (mut lo, mut hi) = (2.6, 2.7);
        assert!(depth_at(lo) < target && depth_at(hi) > target);
        for _ in 0..60 {
            let middle = 0.5 * (lo + hi);
            if depth_at(middle) < target {
                lo = middle;
            } else {
                hi = middle;
            }
        }
        0.5 * (lo + hi)
    };
    let inside = distance_for(0.5e-6);
    let through = distance_for(4e-6);
    println!("CURL touching: within the tolerance at {inside:.12}, past it at {through:.12}");
    let mut wrong = Vec::new();
    for concave in [false, true] {
        let sign = if concave { 1.0 } else { -1.0 };
        for k in SCALES {
            let tol = Tolerance::new(1e-6 * k, 1e-9).unwrap();
            for (frame, frame_name) in frames(k) {
                let (body, edge, first) = body_of(&HOOK, Kind::Floor, k, &frame, concave, &tol);
                let before = mass_properties(&body).unwrap().volume;
                for d in [inside, through] {
                    let (point, t) = spline.cut_point(d);
                    let deep = depth_at(d);
                    let area = spline.region(d, &[point], t).0;
                    let what = format!("touching concave={concave} k={k} {frame_name} d={d:.9}");
                    let made = chamfer(
                        &body,
                        &[ChamferEdge {
                            edge,
                            first,
                            size: ChamferSize::Distances {
                                first: d * k,
                                second: d * k,
                            },
                        }],
                        &tol,
                    );
                    let mut refused = 0;
                    // Within the tolerance: the volume to the overlap's
                    // order, the tolerance times the line's length.
                    let built_ok = deep < 1e-6;
                    match (&made, built_ok) {
                        (Ok(_), true) | (Err(_), false) => {}
                        (Ok(_), false) => {
                            wrong.push(format!("{what}: built, {deep:.3e} past the line"))
                        }
                        (Err(e), true) => {
                            wrong.push(format!("{what}: refused within the tolerance: {e}"))
                        }
                    }
                    judge(
                        &what,
                        made.map(|m| m.body),
                        if built_ok { -1.0 } else { deep },
                        (before, area, k, sign),
                        &tol,
                        &mut wrong,
                        &mut refused,
                    );
                }
            }
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// The hook revolved a whole turn about an axis AXIS from the edge, so
/// that the edge is a circle (a ring, in two edges): a chamfer whose line
/// crosses the curl is never built; one clear of it, where it is built,
/// takes away what Pappus gives (2π times the region's first moment about
/// the axis). (Measured 2026-12-04: none is built, the two edges' chain
/// refused as not carried on across their vertex, which is not built yet
/// for freeform chamfers.) Convex, at the three scales, unturned and
/// turned.
#[test]
fn a_revolved_hook() {
    let spline = Spline::new(&HOOK);
    let mut wrong = Vec::new();
    for k in SCALES {
        let tol = Tolerance::new(1e-6 * k, 1e-9).unwrap();
        for (frame, frame_name) in frames(k) {
            let profiles = detect_profiles(&curves(&HOOK, Kind::Floor, k, false), &tol).unwrap();
            let body = revolve(
                &profiles,
                &frame,
                [-AXIS * k, 0.0],
                [0.0, 1.0],
                0.0,
                2.0 * std::f64::consts::PI,
                &tol,
            )
            .unwrap()
            .body;
            assert_eq!(check(&body, &tol), [], "the ring itself");
            let before = mass_properties(&body).unwrap().volume;
            let (o, x, y, z) = (frame.origin(), frame.x(), frame.y(), frame.z());
            // The circle the edge turns on: AXIS from the axis, in v = 0.
            let rim = edges_where(
                &body,
                |p| {
                    let q = p - o;
                    let (u, v, w) = (q.dot(x) + AXIS * k, q.dot(y), q.dot(z));
                    v.abs().max((u.phypot(w) - AXIS * k).abs())
                },
                1e-9 * k,
            );
            for d in [1.0, 2.0, 3.0, 4.0] {
                let (point, t) = spline.cut_point(d);
                let deep = spline.penetration([d, 0.0], point, t);
                let (_, moment) = spline.region(d, &[point], t);
                let asked: Vec<ChamferEdge> = rim
                    .iter()
                    .map(|e| ChamferEdge {
                        edge: *e,
                        first: *faces_of(&body, *e)
                            .iter()
                            .find(|f| body.face(**f).unwrap().surface.kind() != "plane")
                            .unwrap(),
                        size: ChamferSize::Distances {
                            first: d * k,
                            second: d * k,
                        },
                    })
                    .collect();
                let what = format!("ring k={k} {frame_name} d={d} ({} edges)", rim.len());
                match chamfer(&body, &asked, &tol) {
                    Ok(made) => {
                        let after = mass_properties(&made.body).unwrap().volume;
                        let dv = (after - before) / (k * k * k);
                        let want = -2.0 * std::f64::consts::PI * moment.abs();
                        let rel = (dv - want).abs() / want.abs();
                        println!(
                            "CURL {what}: built, dV {dv:.9} against {want:.9} (off {rel:.1e})"
                        );
                        if deep > 3e-6 {
                            wrong.push(format!("{what}: built through the curl, dV {dv:.9}"));
                        } else if !check(&made.body, &tol).is_empty() || rel.is_nan() || rel > 1e-6
                        {
                            wrong.push(format!("{what}: built, dV {dv:.9} against {want:.9}"));
                        }
                    }
                    Err(e) => println!("CURL {what}: refused: {e}"),
                }
            }
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// The deep curl revolved a whole turn about an axis AXIS from the edge
/// (a ring): a fillet whose arc the curl comes back across (0.7) is
/// refused, never built; one it keeps clear of (0.3), where it is built,
/// takes away what Pappus gives. Convex, at the three scales, unturned and
/// turned.
#[test]
fn a_revolved_deep_curl_filleted() {
    let spline = Spline::new(&DEEP);
    let mut wrong = Vec::new();
    for k in SCALES {
        let tol = Tolerance::new(1e-6 * k, 1e-9).unwrap();
        for (frame, frame_name) in frames(k) {
            let profiles = detect_profiles(&curves(&DEEP, Kind::Floor, k, false), &tol).unwrap();
            let body = revolve(
                &profiles,
                &frame,
                [-AXIS * k, 0.0],
                [0.0, 1.0],
                0.0,
                2.0 * std::f64::consts::PI,
                &tol,
            )
            .unwrap()
            .body;
            assert_eq!(check(&body, &tol), [], "the ring itself");
            let before = mass_properties(&body).unwrap().volume;
            let (o, x, y, z) = (frame.origin(), frame.x(), frame.y(), frame.z());
            let rim = edges_where(
                &body,
                |p| {
                    let q = p - o;
                    let (u, v, w) = (q.dot(x) + AXIS * k, q.dot(y), q.dot(z));
                    v.abs().max((u.phypot(w) - AXIS * k).abs())
                },
                1e-9 * k,
            );
            for r in [0.3, 0.7] {
                let ((_, moment), out) = spline.fillet(r);
                let asked: Vec<FilletEdge> = rim
                    .iter()
                    .map(|e| FilletEdge {
                        edge: *e,
                        radius: r * k,
                    })
                    .collect();
                let what = format!("ring fillet k={k} {frame_name} r={r} ({} edges)", rim.len());
                match fillet(&body, &asked, &tol) {
                    Ok(made) => {
                        let after = mass_properties(&made.body).unwrap().volume;
                        let dv = (after - before) / (k * k * k);
                        let want = -2.0 * std::f64::consts::PI * moment.abs();
                        let rel = (dv - want).abs() / want.abs();
                        println!(
                            "CURL {what}: built, dV {dv:.9} against {want:.9} (off {rel:.1e})"
                        );
                        if out > 3e-6 {
                            wrong.push(format!("{what}: built through the curl, dV {dv:.9}"));
                        } else if !check(&made.body, &tol).is_empty() || rel.is_nan() || rel > 1e-5
                        {
                            // The ring's fillet face is within a quarter of
                            // the tolerance of the ball's tube, over some 130
                            // square units: 2e-5 of the volume of 21 lost.
                            wrong.push(format!("{what}: built, dV {dv:.9} against {want:.9}"));
                        }
                    }
                    Err(e) => println!("CURL {what}: refused: {e}"),
                }
            }
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// The second review's two random walls (2026-12-04), whose curl comes
/// back across the chamfer's line close to its own cut point: the trace's
/// ends were each found as the curve's nearest point, which fell on the
/// returning branch, and the plane was then held by points only (built
/// through: 0.377 and 1.340 deep).
const CLOSE_BY: [[f64; 2]; 11] = [
    [0.0, 0.0],
    [0.39472974326254917, 0.6377901487805664],
    [1.162789815080412, 1.8787940402742525],
    [4.117719579415917, 3.2596930672044406],
    [0.9500370744777564, 1.6984451719758795],
    [5.216173437463525, 3.4142116594046827],
    [2.6428742329255455, 0.906301372822016],
    [4.25324093335898, 0.5988162634266229],
    [7.0, 0.5],
    [10.0, 0.7],
    [14.0, 1.0],
];
const CLOSE_BY_TOO: [[f64; 2]; 10] = [
    [0.0, 0.0],
    [0.48373362714372664, 0.44764520051086604],
    [1.5160473366936276, 1.4029442567914403],
    [3.5656088018462997, 1.2501645038419071],
    [5.02247989207858, 0.930169377563923],
    [2.0472725043063034, 1.5022584537819599],
    [2.746692144703695, 0.4525269868553778],
    [7.0, 0.5],
    [10.0, 0.7],
    [14.0, 1.0],
];

/// How deep the spline beyond `tb` comes onto the edge's side of the
/// segment from `a` to `b`, having come there across the segment between
/// its ends, or at its end at the foot (negative where it never does).
fn across_segment(spline: &Spline, a: [f64; 2], b: [f64; 2], tb: f64) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len = dx.phypot(dy);
    let along = [dx / len, dy / len];
    let mut normal = [-along[1], along[0]];
    if normal[0] * (0.0 - a[0]) + normal[1] * (0.0 - a[1]) < 0.0 {
        normal = [-normal[0], -normal[1]];
    }
    let measure = |p: [f64; 2]| {
        let (u, v) = (p[0] - a[0], p[1] - a[1]);
        (u * normal[0] + v * normal[1], u * along[0] + v * along[1])
    };
    let n = 40_000;
    let (mut prev_c, mut prev_x) = measure(spline.at(tb));
    let (mut inside, mut best) = (false, f64::NEG_INFINITY);
    for i in 1..=n {
        let p = spline.at(tb + (1.0 - tb) * f64::from(i) / f64::from(n));
        let (c, x) = measure(p);
        if !inside && prev_c <= 0.0 && c > 0.0 {
            let f = -prev_c / (c - prev_c);
            let crossing = prev_x + f * (x - prev_x);
            inside = crossing >= -1e-9 && crossing <= len + 1e-9;
        } else if inside && c <= 0.0 {
            inside = false;
        }
        if inside {
            best = best.max(c);
        }
        (prev_c, prev_x) = (c, x);
    }
    best
}

/// The fillet of radius `r`: how deep the spline beyond the foot of the
/// first ball of that radius along the curve of balls comes out of the
/// ball between the rays through its feet, having come out across the arc
/// (negative where it never does), and its region's area.
fn across_arc(spline: &Spline, r: f64) -> Option<(f64, f64)> {
    let ts = Spline::first_root(|t| spline.ball_at(t).map(|(x, _)| x - r))?;
    let (_, c) = spline.ball_at(ts)?;
    let f2 = spline.at(ts);
    let ra = [0.0, -r];
    let rb = [f2[0] - c[0], f2[1] - c[1]];
    let turn = if ra[0] * rb[1] - ra[1] * rb[0] > 0.0 {
        1.0
    } else {
        -1.0
    };
    let between = |p: [f64; 2]| {
        let q = [p[0] - c[0], p[1] - c[1]];
        turn * (ra[0] * q[1] - ra[1] * q[0]) > 0.0 && turn * (q[0] * rb[1] - q[1] * rb[0]) > 0.0
    };
    let out = |p: [f64; 2]| (p[0] - c[0]).phypot(p[1] - c[1]) - r;
    let n = 40_000;
    let (mut prev, mut prev_o) = (f2, 0.0_f64);
    let (mut inside, mut best) = (false, f64::NEG_INFINITY);
    for i in 1..=n {
        let p = spline.at(ts + (1.0 - ts) * f64::from(i) / f64::from(n));
        let o = out(p);
        if !inside && prev_o <= 0.0 && o > 0.0 && i > 1 {
            let f = -prev_o / (o - prev_o);
            let q = [
                prev[0] + f * (p[0] - prev[0]),
                prev[1] + f * (p[1] - prev[1]),
            ];
            inside = between(q);
        } else if inside && o <= 0.0 {
            inside = false;
        }
        if inside && between(p) {
            best = best.max(o);
        }
        (prev, prev_o) = (p, o);
    }
    Some((best, spline.fillet(r).0.0))
}

/// A small seeded generator of numbers in [0, 1).
struct Draw(u64);

impl Draw {
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1_u64 << 53) as f64
    }
}

/// A curled wall of `seed`: out from the edge at 25° to 75°, through two to
/// five points of a box over the corner (where it may curl), down near the
/// floor and away along it to (14, 1).
fn curled_wall(seed: u64) -> Vec<[f64; 2]> {
    let mut draw = Draw(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    for _ in 0..4 {
        draw.next();
    }
    let angle = (25.0 + 50.0 * draw.next()) * std::f64::consts::PI / 180.0;
    let dir = [angle.pcos(), angle.psin()];
    let near = 0.3 + 0.6 * draw.next();
    let far = near * (2.0 + 2.5 * draw.next());
    let mut ctrl = vec![
        [0.0, 0.0],
        [near * dir[0], near * dir[1]],
        [far * dir[0], far * dir[1]],
    ];
    let m = 2 + (draw.next() * 4.0) as usize;
    for _ in 0..m {
        ctrl.push([0.6 + 5.0 * draw.next(), 0.3 + 3.4 * draw.next()]);
    }
    ctrl.push([2.0 + 2.5 * draw.next(), 0.35 + 0.3 * draw.next()]);
    ctrl.extend([[7.0, 0.5], [10.0, 0.7], [14.0, 1.0]]);
    ctrl
}

/// Whether the segments `p1`–`p2` and `p3`–`p4` cross.
fn segments_cross(p1: [f64; 2], p2: [f64; 2], p3: [f64; 2], p4: [f64; 2]) -> bool {
    let side = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    };
    side(p3, p4, p1) * side(p3, p4, p2) < 0.0 && side(p1, p2, p3) * side(p1, p2, p4) < 0.0
}

/// Whether the wall makes convex and concave profiles that cross
/// themselves nowhere and keep off the floor (and its spline's polygon,
/// sampled, crosses itself nowhere).
fn curled_wall_valid(ctrl: &[[f64; 2]]) -> bool {
    let spline = Spline::new(ctrl);
    let pts: Vec<[f64; 2]> = (0..=400).map(|i| spline.at(f64::from(i) / 400.0)).collect();
    if !pts
        .iter()
        .enumerate()
        .all(|(i, p)| p[0] > -5.0 && p[0] < 29.0 && p[1] < 15.0 && (i < 20 || p[1] > 0.03))
    {
        return false;
    }
    let closed = |extra: &[[f64; 2]]| {
        let mut poly = pts.clone();
        poly.extend_from_slice(extra);
        let n = poly.len();
        (0..n).all(|i| {
            ((i + 2)..n).all(|j| {
                (i == 0 && j == n - 1)
                    || !segments_cross(poly[i], poly[(i + 1) % n], poly[j], poly[(j + 1) % n])
            })
        })
    };
    closed(&[[30.0, 1.0], [30.0, 0.0]])
        && closed(&[
            [14.0, 20.0],
            [-10.0, 20.0],
            [-10.0, -10.0],
            [30.0, -10.0],
            [30.0, 0.0],
        ])
}

/// The body of a random wall, where it can be made and measured.
fn try_body(
    ctrl: &[[f64; 2]],
    k: f64,
    frame: &Frame,
    concave: bool,
    tol: &Tolerance,
) -> Option<(Body, EdgeId, FaceId, f64)> {
    let profiles = detect_profiles(&curves(ctrl, Kind::Floor, k, concave), tol).ok()?;
    let body = extrude(&profiles, frame, 0.0, LENGTH * k, tol).ok()?.body;
    if !check(&body, tol).is_empty() {
        return None;
    }
    let before = mass_properties(&body).ok()?.volume;
    let o = frame.origin();
    let (x, y) = (frame.x(), frame.y());
    let found = edges_where(
        &body,
        |p| {
            let q = p - o;
            q.dot(x).abs().max(q.dot(y).abs())
        },
        1e-9 * k,
    );
    let &[edge] = found.as_slice() else {
        return None;
    };
    let first = *faces_of(&body, edge)
        .iter()
        .find(|f| body.face(**f).unwrap().surface.kind() != "plane")?;
    Some((body, edge, first, before))
}

/// One blend of a random wall against the section: built with the wall
/// across its face (deeper than three tolerances) where its volume shows
/// the cut the section takes (the first point out from the edge at the
/// distance, the first ball along the curve of balls) is wrong; one the
/// kernel cut elsewhere (another point at the distance) is noted, not
/// judged here.
fn judge_random(
    what: &str,
    made: Result<Body, craft3d_kernel::KernelError>,
    (deep, area): (f64, f64),
    (before, k, sign): (f64, f64, f64),
    wrong: &mut Vec<String>,
    tally: &mut [usize; 5],
) {
    match made {
        Err(e) => {
            tally[0] += 1;
            if deep > 3e-6 {
                tally[1] += 1;
            }
            // The look beyond the foot refuses nothing the section shows
            // clear: neither as passing through nor as unsettled.
            let text = e.to_string();
            let through = text.contains("curls back across");
            let unsettled = text.contains("could not be settled");
            if unsettled {
                tally[4] += 1;
            }
            if deep < 0.5e-6 && (through || unsettled) {
                wrong.push(format!(
                    "{what}: refused by the look though clear ({deep:.3e}): {text}"
                ));
            }
        }
        Ok(body) => {
            tally[2] += 1;
            let Ok(m) = mass_properties(&body) else {
                println!("CURL {what}: built, no volume");
                return;
            };
            let dv = (m.volume - before) / (k * k * k);
            let rel = (dv - sign * LENGTH * area).abs() / (LENGTH * area).abs();
            if deep > 3e-6 {
                if rel <= 1e-6 {
                    wrong.push(format!(
                        "{what}: built through the wall ({deep:.3e} deep), dV {dv:.9}"
                    ));
                } else {
                    tally[3] += 1;
                    println!(
                        "CURL {what}: built, cut elsewhere (dV {dv:.9}, the section's {:.9})",
                        sign * LENGTH * area
                    );
                }
            }
        }
    }
}

/// The second review's two walls, at three scales, unturned and turned,
/// convex and concave: the chamfers whose line the curl comes back across
/// near its cut point refused, the rest (where built) right.
#[test]
fn a_curl_that_comes_back_near_its_cut_point() {
    let mut wrong = Vec::new();
    for (name, ctrl, distances) in [
        ("close-by", &CLOSE_BY[..], &[2.0, 3.0, 3.5, 4.0][..]),
        ("close-by-too", &CLOSE_BY_TOO[..], &[2.0, 3.0, 3.5, 4.0][..]),
    ] {
        let spline = Spline::new(ctrl);
        for &d in distances {
            let (point, t) = spline.cut_point(d);
            let deep = across_segment(&spline, [d, 0.0], point, t);
            let area = spline.region(d, &[point], t).0;
            for concave in [false, true] {
                let sign = if concave { 1.0 } else { -1.0 };
                for k in SCALES {
                    let tol = Tolerance::new(1e-6 * k, 1e-9).unwrap();
                    for (frame, frame_name) in frames(k) {
                        let what = format!("{name} concave={concave} k={k} {frame_name} d={d}");
                        let Some((body, edge, first, before)) =
                            try_body(ctrl, k, &frame, concave, &tol)
                        else {
                            println!("CURL {what}: no body or no volume");
                            continue;
                        };
                        let made = chamfer(
                            &body,
                            &[ChamferEdge {
                                edge,
                                first,
                                size: ChamferSize::Distances {
                                    first: d * k,
                                    second: d * k,
                                },
                            }],
                            &tol,
                        );
                        match &made {
                            Ok(_) if deep > 3e-6 => {
                                println!("CURL {what}: built, {deep:.3e} across");
                            }
                            Ok(_) => println!("CURL {what}: built, clear"),
                            Err(e) => println!("CURL {what}: refused ({deep:.3e} across): {e}"),
                        }
                        let mut tally = [0; 5];
                        judge_random(
                            &what,
                            made.map(|m| m.body),
                            (deep, area),
                            (before, k, sign),
                            &mut wrong,
                            &mut tally,
                        );
                    }
                }
            }
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// 200 random curled walls (of the seeds that make valid profiles), each
/// at a scale and in a frame its seed picks, convex and concave: chamfers
/// of 2, 3 and 4 and fillets of 0.6, against the section worked out from
/// the spline's own points. None is built with the wall across its face
/// where the kernel cut where the section does.
#[test]
fn random_curled_walls_are_never_built_through() {
    let mut wrong = Vec::new();
    let mut tally = [0_usize; 5];
    let (mut found, mut seed) = (0, 0_u64);
    while found < 200 && seed < 20_000 {
        seed += 1;
        let ctrl = curled_wall(seed);
        if !curled_wall_valid(&ctrl) {
            continue;
        }
        found += 1;
        let spline = Spline::new(&ctrl);
        let k = SCALES[(seed % 3) as usize];
        let (frame, frame_name) = frames(k)
            .into_iter()
            .nth(((seed / 3) % 2) as usize)
            .unwrap();
        let tol = Tolerance::new(1e-6 * k, 1e-9).unwrap();
        let chamfers: Vec<(f64, f64, f64)> = [2.0, 3.0, 4.0]
            .iter()
            .map(|d| {
                let (point, t) = spline.cut_point(*d);
                (
                    *d,
                    across_segment(&spline, [*d, 0.0], point, t),
                    spline.region(*d, &[point], t).0,
                )
            })
            .collect();
        let fillets: Vec<(f64, f64, f64)> = [0.6]
            .iter()
            .filter_map(|r| across_arc(&spline, *r).map(|(deep, area)| (*r, deep, area)))
            .collect();
        for concave in [false, true] {
            let sign = if concave { 1.0 } else { -1.0 };
            let Some((body, edge, first, before)) = try_body(&ctrl, k, &frame, concave, &tol)
            else {
                continue;
            };
            for &(d, deep, area) in &chamfers {
                let what = format!("wall {seed} concave={concave} k={k} {frame_name} chamfer {d}");
                let made = chamfer(
                    &body,
                    &[ChamferEdge {
                        edge,
                        first,
                        size: ChamferSize::Distances {
                            first: d * k,
                            second: d * k,
                        },
                    }],
                    &tol,
                );
                judge_random(
                    &what,
                    made.map(|m| m.body),
                    (deep, area),
                    (before, k, sign),
                    &mut wrong,
                    &mut tally,
                );
            }
            for &(r, deep, area) in &fillets {
                let what = format!("wall {seed} concave={concave} k={k} {frame_name} fillet {r}");
                let made = fillet(
                    &body,
                    &[FilletEdge {
                        edge,
                        radius: r * k,
                    }],
                    &tol,
                );
                judge_random(
                    &what,
                    made.map(|m| m.body),
                    (deep, area),
                    (before, k, sign),
                    &mut wrong,
                    &mut tally,
                );
            }
        }
    }
    println!(
        "CURL random walls: {found} designs to seed {seed}; refused {} ({} of them across, {} unsettled), built {}, cut elsewhere {}",
        tally[0], tally[1], tally[4], tally[2], tally[3]
    );
    assert!(found >= 200, "{found} walls");
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// The measure reads `body` as it did before the shared foot, to the bit
/// (2026-12-07, docs/design/topology.md › *The measure's foot*): the
/// earlier probe of the measure's boundary nodes on main found nodes that
/// are not their feet in this file's bodies (borders, poles, loose edges
/// within their tolerance), and the shared foot replaces none of them.
/// Main's reading is `topo::measured_as_before`, the projection's point
/// wherever it lies; the file's own pins and closed forms hold the values.
#[track_caller]
fn measured_as_main(body: &Body, what: &str) {
    let bits = |m: craft3d_topo::MassProperties| (m.area.to_bits(), m.volume.to_bits());
    let now = craft3d_topo::mass_properties(body).map(bits);
    let then = craft3d_topo::measured_as_before(|| craft3d_topo::mass_properties(body)).map(bits);
    assert_eq!(now, then, "{what}: the shared foot moved the measure");
}
