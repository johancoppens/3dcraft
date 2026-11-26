//! A fillet beside a bead on a revolved spline wall (docs/design/blends.md
//! › *A fillet beside a bead on a revolved wall*). The wall of a groove (or
//! a ridge) whose spline profile has a bead on it, revolved about an axis
//! beside the block; the rim where the wall leaves the top is a circle
//! about that axis, filleted. Where the ball of the radius, resting on the
//! top and touching the wall below the bead (where the construction finds
//! it), takes the bead in between the edge and its foot, no fillet with
//! that ball exists, and the same profile extruded is refused
//! (`fillet_through.rs`). The revolved one was built, valid and wrong: the
//! review of 2026-11-14 (its walls w68g and w68r), re-measured on the
//! candidate fbca501f and on 0.2.1 (plan/owed-recheck-2026-11-26, item 5):
//! at 7.75 the wall lies 1.666e-2 inside the ball, and a point of the
//! groove's air there is inside the body built.
//!
//! The oracles are the section's, worked out here and not by the kernel:
//! the wall is the test's own clamped cubic (de Boor), the ball by Newton
//! on its centre and the parameter of its foot, how deep the wall between
//! the edge and the foot lies inside it between the rays to its feet
//! (sampled finely), the radius at which it touches the bead and the wall
//! below it at once (Newton on the centre, the radius and both
//! parameters), and what a fillet takes or adds as the region of the
//! section turned about the axis (Pappus: the angle times the region's
//! first moment about the axis, `∮ ρ²/2 dz` by Green's theorem; the wall
//! by five-point Gauss-Legendre on its spans, exact for them, the arc in
//! closed form). Every plane through the axis meets the faces in the
//! section turned, and the ball's centre and feet lie in it, so the
//! section decides every plane alike. The point of the groove's air (of
//! the ridge's material) is the wall's deepest point inside the ball moved
//! half that depth on away from the centre: a fillet of the convex rim only
//! takes material away and one of the concave foot only adds it, so that
//! point stays where it was. At the scales 1e-3, 1, 1e3 and 1e6, the axis
//! along the world's z and in a frame far off and tilted, over 1.5 rad and
//! 3.5 rad (more than half a turn) and the full turn.

// Test code: a failure in a helper is a failed test.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_math::Portable;
mod boolean_common;

use boolean_common::{mass, tolerance};
use craft3d_geom::Surface;
use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::{Place, classify_points};
use craft3d_kernel::fillet::{FilletEdge, fillet};
use craft3d_kernel::profile::{Curve2, SketchCurve, Spline2, detect_profiles};
use craft3d_kernel::revolve::revolve;
use craft3d_math::{Frame, Vec3};
use craft3d_topo::{Body, EdgeId, FaceId, check};

type P = [f64; 2];

/// Where the wall leaves the top, where the spline comes back to it, and
/// how high the ridge stands.
const A: f64 = 21.5;
const B: f64 = 6.0;
const H: f64 = 13.0;

/// The axis: the sketch's line x = -`OFF`, along its y.
const OFF: f64 = 10.0;

/// The tolerance at scale 1.
const TOL: f64 = 1e-6;

const SCALES: [f64; 4] = [1e-3, 1.0, 1e3, 1e6];

/// A little less than a quarter turn, and more than half a turn.
const TURNS: [f64; 2] = [1.5, 3.5];

/// The groove (its rim convex, the ball under the top) and the ridge (its
/// foot concave, the ball over the top): the ridge's wall is the groove's
/// mirrored in the top, and so is every ball.
const SIDES: [(bool, f64); 2] = [(true, -1.0), (false, 1.0)];

/// The sketch's planes: on the world's yz plane (its x along the world's
/// y, its y and the axis along the world's z), and far off and tilted.
fn planes(k: f64) -> [Frame; 2] {
    [
        Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).unwrap(),
        Frame::new(
            Vec3::new(400.0 * k, -300.0 * k, 250.0 * k),
            Vec3::new(-2.0, 1.0, 2.0),
            Vec3::new(0.0, 1.0, -0.5),
        )
        .unwrap(),
    ]
}

/// The wall's clamped cubic spline in the section (the sketch's x and y),
/// from the edge.
struct Wall {
    control: Vec<P>,
    knots: Vec<f64>,
}

impl Wall {
    /// The review's wall: 68° to the top, three control points lifted 0.20,
    /// 0.42 and 0.15 (times 3.1) towards the ball's side from 0.30 along it,
    /// down into a groove (`groove`) or up a ridge.
    fn new(groove: bool) -> Wall {
        let slope = 68.0_f64.to_radians();
        let w = 3.1;
        let along = [-slope.pcos(), slope.psin()];
        let out = [slope.psin(), slope.pcos()];
        let at = |u: f64, off: f64| {
            [
                A + along[0] * u * w + out[0] * off * w,
                20.0 + along[1] * u * w + out[1] * off * w,
            ]
        };
        let from = 0.30;
        let top = at(1.9, 0.0);
        let control = [
            [A, 20.0],
            at(0.12, 0.0),
            at(from, 0.20),
            at(from + 0.2, 0.42),
            at(from + 0.4, 0.15),
            at(from + 0.62, 0.0),
            at(from + 0.85, 0.0),
            top,
            [top[0] - 1.0, 20.0 + H],
            [B, 20.0 + H],
            [B, 20.0],
        ]
        .into_iter()
        .map(|[y, z]| if groove { [y, 40.0 - z] } else { [y, z] })
        .collect();
        let mut knots = vec![0.0; 4];
        knots.extend((1..=7).map(|i| f64::from(i) / 8.0));
        knots.extend([1.0; 4]);
        Wall { control, knots }
    }

    fn span(&self, t: f64) -> usize {
        let mut span = 3;
        while span + 1 < self.control.len() && self.knots[span + 1] <= t {
            span += 1;
        }
        span
    }

    /// Its point at `t` (de Boor).
    fn at(&self, t: f64) -> P {
        let p = 3;
        let span = self.span(t);
        let mut d: Vec<P> = (0..=p).map(|j| self.control[span - p + j]).collect();
        for r in 1..=p {
            for j in (r..=p).rev() {
                let i = span - p + j;
                let den = self.knots[i + p + 1 - r] - self.knots[i];
                let a = if den > 0.0 {
                    (t - self.knots[i]) / den
                } else {
                    0.0
                };
                d[j] = [
                    (1.0 - a) * d[j - 1][0] + a * d[j][0],
                    (1.0 - a) * d[j - 1][1] + a * d[j][1],
                ];
            }
        }
        d[p]
    }

    /// Its derivative at `t`, exactly: the spline of degree two of the
    /// control points' differences.
    fn derivative(&self, t: f64) -> P {
        let p = 3;
        let n = self.control.len();
        let q: Vec<P> = (0..n - 1)
            .map(|i| {
                let s = p as f64 / (self.knots[i + p + 1] - self.knots[i + 1]);
                [
                    s * (self.control[i + 1][0] - self.control[i][0]),
                    s * (self.control[i + 1][1] - self.control[i][1]),
                ]
            })
            .collect();
        let knots = &self.knots[1..self.knots.len() - 1];
        let p = 2;
        let span = self.span(t) - 1;
        let mut d: Vec<P> = (0..=p).map(|j| q[span - p + j]).collect();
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

    /// Half the integral of ρ² z' along the wall from 0 to `t1` (ρ = x +
    /// `OFF`, the distance from the axis): five-point Gauss-Legendre on
    /// each knot span, in each a polynomial of degree eight.
    fn moment_along(&self, t1: f64) -> f64 {
        const X: [f64; 5] = [
            -0.906_179_845_938_664,
            -0.538_469_310_105_683_1,
            0.0,
            0.538_469_310_105_683_1,
            0.906_179_845_938_664,
        ];
        const W: [f64; 5] = [
            0.236_926_885_056_189_1,
            0.478_628_670_499_366_5,
            0.568_888_888_888_888_9,
            0.478_628_670_499_366_5,
            0.236_926_885_056_189_1,
        ];
        let mut breaks: Vec<f64> = self.knots.iter().copied().filter(|k| *k < t1).collect();
        breaks.dedup();
        breaks.push(t1);
        let mut sum = 0.0;
        for pair in breaks.windows(2) {
            let (m, h) = (0.5 * (pair[0] + pair[1]), 0.5 * (pair[1] - pair[0]));
            for (x, w) in X.iter().zip(W) {
                let u = m + h * x;
                let (p, q) = (self.at(u), self.derivative(u));
                let rho = p[0] + OFF;
                sum += w * h * 0.5 * rho * rho * q[1];
            }
        }
        sum
    }

    /// The ball of radius `r` resting on the top (its centre `sigma` r
    /// above it) that touches the wall near the parameter `t0`: its
    /// centre's x and its foot's parameter, by Newton on the distance (the
    /// radius) and the squareness there.
    fn ball(&self, r: f64, sigma: f64, t0: f64) -> (f64, f64) {
        let f = |y: f64, t: f64| {
            let (p, d) = (self.at(t), self.derivative(t));
            let q = [y - p[0], 20.0 + sigma * r - p[1]];
            [q[0].phypot(q[1]) - r, q[0] * d[0] + q[1] * d[1]]
        };
        let (p, d) = (self.at(t0), self.derivative(t0));
        let n = d[0].phypot(d[1]);
        let mut x = [p[0] + r * d[1].abs() / n, t0];
        for _ in 0..100 {
            let now = f(x[0], x[1]);
            if now.iter().all(|v| v.abs() < 1e-14) {
                break;
            }
            let h = 1e-8;
            let (dy, dt) = (
                [
                    (f(x[0] + h, x[1])[0] - f(x[0] - h, x[1])[0]) / (2.0 * h),
                    (f(x[0] + h, x[1])[1] - f(x[0] - h, x[1])[1]) / (2.0 * h),
                ],
                [
                    (f(x[0], x[1] + h)[0] - f(x[0], x[1] - h)[0]) / (2.0 * h),
                    (f(x[0], x[1] + h)[1] - f(x[0], x[1] - h)[1]) / (2.0 * h),
                ],
            );
            let det = dy[0] * dt[1] - dt[0] * dy[1];
            x[0] -= (now[0] * dt[1] - dt[0] * now[1]) / det;
            x[1] -= (dy[0] * now[1] - now[0] * dy[1]) / det;
        }
        let now = f(x[0], x[1]);
        assert!(
            now.iter().all(|v| v.abs() < 1e-11),
            "no ball of {r} near {t0}: {now:?}"
        );
        (x[0], x[1])
    }

    /// How deep the wall between the edge and the foot `t1` of the ball of
    /// radius `r` centred at (`y`, 20 + `sigma` r) lies inside it, between
    /// the rays from the centre to its two feet, and the parameter where it
    /// is deepest (0 and none where it keeps clear).
    fn deepest(&self, y: f64, r: f64, sigma: f64, t1: f64) -> (f64, f64) {
        let c = [y, 20.0 + sigma * r];
        let g = self.at(t1);
        let (a1, a2) = ([0.0, -sigma * r], [g[0] - c[0], g[1] - c[1]]);
        let cross = |u: P, v: P| u[0] * v[1] - u[1] * v[0];
        let turn = cross(a1, a2).signum();
        let steps = 200_000;
        let mut best = (0.0_f64, 0.0);
        for i in 1..steps {
            let t = t1 * f64::from(i) / f64::from(steps);
            let p = self.at(t);
            let q = [p[0] - c[0], p[1] - c[1]];
            if cross(a1, q) * turn > 0.0 && cross(q, a2) * turn > 0.0 {
                let depth = r - q[0].phypot(q[1]);
                if depth > best.0 {
                    best = (depth, t);
                }
            }
        }
        best
    }

    /// The radius at which the ball resting on the top touches the wall at
    /// two places, Newton from `guess` (its centre's x, the radius and the
    /// two parameters): all four.
    fn twice(&self, sigma: f64, guess: [f64; 4]) -> [f64; 4] {
        let f = |x: [f64; 4]| {
            let c = [x[0], 20.0 + sigma * x[1]];
            let mut out = [0.0; 4];
            for (k, s) in [x[2], x[3]].into_iter().enumerate() {
                let (p, d) = (self.at(s), self.derivative(s));
                let q = [c[0] - p[0], c[1] - p[1]];
                out[2 * k] = q[0].phypot(q[1]) - x[1];
                out[2 * k + 1] = q[0] * d[0] + q[1] * d[1];
            }
            out
        };
        let mut x = guess;
        for _ in 0..100 {
            let now = f(x);
            if now.iter().all(|v| v.abs() < 1e-14) {
                break;
            }
            let mut jac = [[0.0; 4]; 4];
            for j in 0..4 {
                let h = 1e-7;
                let (mut up, mut down) = (x, x);
                up[j] += h;
                down[j] -= h;
                let (fu, fd) = (f(up), f(down));
                for i in 0..4 {
                    jac[i][j] = (fu[i] - fd[i]) / (2.0 * h);
                }
            }
            let step = solve4(jac, now.map(|v| -v));
            for j in 0..4 {
                x[j] += step[j];
            }
        }
        assert!(f(x).iter().all(|v| v.abs() < 1e-12), "{x:?}: {:?}", f(x));
        x
    }

    /// The first moment about the axis (`∫∫ ρ dA`) of what the fillet of
    /// radius `r` whose ball is centred at (`y`, 20 + `sigma` r) and
    /// touches the wall at `t1` takes or adds in the section: the region
    /// from the edge along the top to the foot on it, round the arc to the
    /// foot on the wall and down the wall back to the edge; `∮ ρ²/2 dz`
    /// (Green's theorem), nothing along the top.
    fn moment(&self, y: f64, r: f64, sigma: f64, t1: f64) -> f64 {
        let (f1, g) = ([y, 20.0], self.at(t1));
        let c = [y, 20.0 + sigma * r];
        let p0 = (f1[1] - c[1]).patan2(f1[0] - c[0]);
        let mut turn = (g[1] - c[1]).patan2(g[0] - c[0]) - p0;
        if turn > std::f64::consts::PI {
            turn -= std::f64::consts::TAU;
        }
        if turn < -std::f64::consts::PI {
            turn += std::f64::consts::TAU;
        }
        let p1 = p0 + turn;
        // Along the arc ρ = cρ + r cos φ, z = cz + r sin φ: the integral
        // of ρ² r cos φ / 2 in closed form.
        let cr = c[0] + OFF;
        let along = |phi: f64| {
            let (s, co) = (phi.psin(), phi.pcos());
            0.5 * r
                * (cr * cr * s
                    + 2.0 * cr * r * (0.5 * phi + 0.5 * s * co)
                    + r * r * (s - s * s * s / 3.0))
        };
        (along(p1) - along(p0) - self.moment_along(t1)).abs()
    }
}

/// The solution of four linear equations (partial pivoting).
fn solve4(mut a: [[f64; 4]; 4], mut b: [f64; 4]) -> [f64; 4] {
    for c in 0..4 {
        let pivot = (c..4)
            .max_by(|i, j| a[*i][c].abs().total_cmp(&a[*j][c].abs()))
            .unwrap();
        a.swap(c, pivot);
        b.swap(c, pivot);
        let row = a[c];
        for r in 0..4 {
            if r != c {
                let m = a[r][c] / row[c];
                for (x, p) in a[r].iter_mut().zip(row) {
                    *x -= m * p;
                }
                b[r] -= m * b[c];
            }
        }
    }
    [
        b[0] / a[0][0],
        b[1] / a[1][1],
        b[2] / a[2][2],
        b[3] / a[3][3],
    ]
}

/// The block 30 x 20 with the wall's groove or ridge, at scale `k` in the
/// sketch plane `plane`, revolved through `turn` about the axis.
fn body(wall: &Wall, plane: &Frame, k: f64, turn: f64) -> Body {
    let tol = tolerance(k);
    let line = |id: u64, s: P, e: P| SketchCurve {
        id,
        curve: Curve2::Line {
            start: [s[0] * k, s[1] * k],
            end: [e[0] * k, e[1] * k],
        },
    };
    let curves = vec![
        line(1, [0.0, 0.0], [30.0, 0.0]),
        line(2, [30.0, 0.0], [30.0, 20.0]),
        line(3, [30.0, 20.0], [A, 20.0]),
        SketchCurve {
            id: 4,
            curve: Curve2::Spline(Spline2 {
                degree: 3,
                knots: wall.knots.clone(),
                control: wall.control.iter().map(|p| [p[0] * k, p[1] * k]).collect(),
            }),
        },
        line(5, [B, 20.0], [0.0, 20.0]),
        line(6, [0.0, 20.0], [0.0, 0.0]),
    ];
    let profiles = detect_profiles(&curves, &tol).unwrap();
    let body = revolve(
        &profiles,
        plane,
        [-OFF * k, 0.0],
        [0.0, 1.0],
        0.0,
        turn,
        &tol,
    )
    .unwrap()
    .body;
    assert_eq!(check(&body, &tol), []);
    body
}

/// A point of the axis and its direction.
fn axis(plane: &Frame, k: f64) -> (Vec3, Vec3) {
    (plane.point(-OFF * k, 0.0, 0.0), plane.y())
}

/// The edges of the rim (the circle the point (A, 20) of the section turns
/// on; two halves of it in a full turn) and the walls beside them.
fn rim(body: &Body, plane: &Frame, k: f64) -> (Vec<EdgeId>, Vec<FaceId>) {
    let (o, a) = axis(plane, k);
    let on_rim = |p: Vec3| {
        let d = p - o;
        let h = d.dot(a);
        let rho = (d - a * h).length();
        (rho - (A + OFF) * k).abs() <= 1e-4 * k && (h - 20.0 * k).abs() <= 1e-4 * k
    };
    let edges: Vec<EdgeId> = (0..body.edges.len())
        .filter(|i| {
            let e = &body.edges[*i];
            (0..=8).all(|j| {
                let u = e.range.0 + (e.range.1 - e.range.0) * f64::from(j) / 8.0;
                on_rim(e.curve.eval(u))
            })
        })
        .map(|i| EdgeId(i as u32))
        .collect();
    assert!(!edges.is_empty() && edges.len() <= 2, "{edges:?}");
    let walls = (0..body.faces.len())
        .filter(|i| {
            !matches!(body.faces[*i].surface, Surface::Plane(_))
                && body.faces[*i]
                    .loops
                    .iter()
                    .flat_map(|l| &body.loop_(*l).unwrap().coedges)
                    .any(|c| edges.contains(&c.edge))
        })
        .map(|i| FaceId(i as u32))
        .collect();
    (edges, walls)
}

/// The point `q` of the section (scale 1) in the meridian of the middle of
/// the rim edge `edge`, at scale `k`.
fn placed(body: &Body, edge: EdgeId, plane: &Frame, k: f64, q: P) -> Vec3 {
    let data = &body.edges[edge.0 as usize];
    let middle = data.curve.eval(0.5 * (data.range.0 + data.range.1));
    let (o, a) = axis(plane, k);
    let d = middle - o;
    let out = (d - a * d.dot(a)).normalized().unwrap();
    o + a * (q[1] * k) + out * ((q[0] + OFF) * k)
}

/// The fillet of the rim's edges, radius `r` at scale 1.
fn filleted(body: &Body, edges: &[EdgeId], r: f64, k: f64) -> Result<Body, KernelError> {
    let requests: Vec<FilletEdge> = edges
        .iter()
        .map(|&edge| FilletEdge {
            edge,
            radius: r * k,
        })
        .collect();
    fillet(body, &requests, &tolerance(k)).map(|made| made.body)
}

fn place(body: &Body, p: Vec3, k: f64) -> Place {
    classify_points(body, &[p], &tolerance(k)).unwrap()[0]
}

/// The bead inside the ball of radius `r` (scale 1) the construction finds
/// (resting on the top, touching the wall below the bead, from `t0`): how
/// deep, and the point of the groove's air (the ridge's material) half as
/// deep inside the ball beyond the wall there.
fn bead(wall: &Wall, r: f64, sigma: f64, t0: f64) -> (f64, P) {
    let (y, t1) = wall.ball(r, sigma, t0);
    let (depth, t) = wall.deepest(y, r, sigma, t1);
    let w = wall.at(t);
    let c = [y, 20.0 + sigma * r];
    let d = (w[0] - c[0]).phypot(w[1] - c[1]);
    let u = [(w[0] - c[0]) / d, (w[1] - c[1]) / d];
    (
        depth,
        [w[0] + 0.5 * depth * u[0], w[1] + 0.5 * depth * u[1]],
    )
}

/// The radius at which the ball touches the bead and the wall below it at
/// once, and the parameter of its foot below the bead.
fn touching(wall: &Wall, sigma: f64) -> (f64, f64) {
    let (y, t1) = wall.ball(7.9, sigma, 0.75);
    let [_, star, s0, s1] = wall.twice(sigma, [y, 7.9, 0.272, t1]);
    assert!(
        star > 7.75 && star < 8.0 && s0 < 0.3 && s1 > 0.7,
        "{star} {s0} {s1}"
    );
    (star, s1)
}

/// The fillet of radius `r` (scale 1) refused on every body, naming a rim
/// edge and its wall, as passing through it; where one is built instead,
/// what it did to the point `air` of the section says how it is wrong.
fn refused(groove: bool, r: f64, air: P, turns: &[f64]) {
    let wall = Wall::new(groove);
    for k in SCALES {
        for plane in planes(k) {
            for &turn in turns {
                let body = body(&wall, &plane, k, turn);
                let (edges, walls) = rim(&body, &plane, k);
                let what = format!("{groove} {r} at {k}, {turn} rad, {:?}", plane.origin());
                match filleted(&body, &edges, r, k) {
                    Err(KernelError::Fillet {
                        edge: Some(e),
                        face: Some(f),
                        reason,
                    }) => {
                        assert!(
                            edges.contains(&e) && walls.contains(&f),
                            "{what}: {e:?} {f:?} {reason}"
                        );
                        assert!(reason.contains("pass through"), "{what}: {reason}");
                    }
                    Err(other) => panic!("{what}: refused otherwise: {other}"),
                    Ok(made) => {
                        let p = placed(&body, edges[0], &plane, k, air);
                        panic!(
                            "{what}: built, valid {}, the point {air:?} of the section {:?} \
                             before and {:?} after",
                            check(&made, &tolerance(k)).is_empty(),
                            place(&body, p, k),
                            place(&made, p, k)
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn a_fillet_whose_ball_takes_in_the_bead_is_refused() {
    // At 7.75 the bead lies 1.666e-2 inside the ball the construction
    // finds (16 662 tolerances), between the edge and its foot: the
    // extruded wall is refused there, and so is the revolved one.
    for (groove, sigma) in SIDES {
        let wall = Wall::new(groove);
        let (depth, air) = bead(&wall, 7.75, sigma, 0.75);
        assert!((depth - 1.666e-2).abs() < 1e-5, "{groove}: {depth}");
        // The point of the section beyond the wall there: in the groove's
        // air, in the ridge's material, before the fillet.
        let plain = body(&wall, &planes(1.0)[0], 1.0, 1.5);
        let (edges, _) = rim(&plain, &planes(1.0)[0], 1.0);
        let p = placed(&plain, edges[0], &planes(1.0)[0], 1.0, air);
        let before = if groove {
            Place::Outside
        } else {
            Place::Inside
        };
        assert_eq!(place(&plain, p, 1.0), before, "{groove}");
        refused(groove, 7.75, air, &TURNS);
    }
}

#[test]
fn a_fillet_whose_ball_takes_in_the_bead_by_a_few_tolerances_is_refused() {
    // Two millionths of the radius short of where the ball touches the
    // bead and the wall below it at once, the bead lies a few tolerances
    // inside it: refused, as the extruded wall is there.
    for (groove, sigma) in SIDES {
        let wall = Wall::new(groove);
        let (star, s1) = touching(&wall, sigma);
        let r = star * (1.0 - 2e-6);
        let (depth, air) = bead(&wall, r, sigma, s1);
        assert!(depth > 2.0 * TOL && depth < 1e-5, "{groove}: {depth}");
        refused(groove, r, air, &TURNS[..1]);
    }
}

/// The fillets of the radii `r` (scale 1) built on every body over
/// `turns`, each valid, its volume the body's less (the groove) or more
/// (the ridge) than the section's region turned through the angle
/// (Pappus): `radii` holds each radius with that region's first moment
/// about the axis at scale 1.
fn built(groove: bool, radii: &[(f64, f64)], scales: &[f64], turns: &[f64]) {
    let wall = Wall::new(groove);
    for &k in scales {
        let tol = tolerance(k);
        for plane in planes(k) {
            for &turn in turns {
                let body = body(&wall, &plane, k, turn);
                let (edges, _) = rim(&body, &plane, k);
                let v0 = mass(&body).volume;
                for &(r, moment) in radii {
                    let what = format!("{groove} {r} at {k}, {turn} rad, {:?}", plane.origin());
                    let made =
                        filleted(&body, &edges, r, k).unwrap_or_else(|e| panic!("{what}: {e}"));
                    assert_eq!(check(&made, &tol), [], "{what}");
                    let change = turn * moment * k * k * k;
                    let expected = if groove { v0 - change } else { v0 + change };
                    let got = mass(&made).volume;
                    assert!(
                        (got - expected).abs() <= 1e-7 * v0,
                        "{what}: {got} for {expected}"
                    );
                }
            }
        }
    }
}

#[test]
fn a_fillet_clear_of_the_bead_is_built() {
    // The ball of 0.6 touches the wall above the bead, the ball a
    // thousandth past the radius that touches the bead and the wall below
    // it at once keeps clear of the bead, and so does the ball of 8.5:
    // each fillet is the section's region turned, as it was built before.
    for (groove, sigma) in SIDES {
        let wall = Wall::new(groove);
        let (star, s1) = touching(&wall, sigma);
        let mut radii = Vec::new();
        for (r, t0) in [(0.6, 0.05), (star * (1.0 + 1e-3), s1), (8.5, 0.75)] {
            let (y, t1) = wall.ball(r, sigma, t0);
            let (depth, _) = wall.deepest(y, r, sigma, t1);
            assert!(depth <= 1e-9, "{groove} {r}: {depth}");
            radii.push((r, wall.moment(y, r, sigma, t1)));
        }
        built(groove, &radii, &SCALES, &TURNS);
    }
}

#[test]
fn a_fillet_whose_ball_takes_in_the_bead_by_less_than_the_tolerance_is_built() {
    // A ten-millionth short of the radius that touches the bead and the
    // wall below it at once the bead lies inside the ball by less than the
    // tolerance, and a ten-millionth past it outside: both built, as
    // before, the section's region turned.
    for (groove, sigma) in SIDES {
        let wall = Wall::new(groove);
        let (star, s1) = touching(&wall, sigma);
        let mut radii = Vec::new();
        for step in [-1e-7, 1e-7] {
            let r = star * (1.0 + step);
            let (y, t1) = wall.ball(r, sigma, s1);
            let (depth, _) = wall.deepest(y, r, sigma, t1);
            assert!(depth < TOL, "{groove} {step}: {depth}");
            radii.push((r, wall.moment(y, r, sigma, t1)));
        }
        built(groove, &radii, &[1.0, 1e6], &TURNS[..1]);
    }
}

#[test]
fn a_full_turn_is_not_built_wrong() {
    // A full turn: the rim is two half circles, filleted together. At 0.6
    // the fillet is the section's region turned all round; at 7.75 the
    // construction refuses it (the ball is not followed round, a reason of
    // its own, said first), and whatever it does, the point of the
    // groove's air (the ridge's material) stays where it was.
    let full = std::f64::consts::TAU;
    for (groove, sigma) in SIDES {
        let wall = Wall::new(groove);
        let (y, t1) = wall.ball(0.6, sigma, 0.05);
        built(
            groove,
            &[(0.6, wall.moment(y, 0.6, sigma, t1))],
            &SCALES,
            &[full],
        );
        let (_, air) = bead(&wall, 7.75, sigma, 0.75);
        for k in SCALES {
            for plane in planes(k) {
                let body = body(&wall, &plane, k, full);
                let (edges, _) = rim(&body, &plane, k);
                assert_eq!(edges.len(), 2, "{groove} at {k}");
                if let Ok(made) = filleted(&body, &edges, 7.75, k) {
                    let p = placed(&body, edges[0], &plane, k, air);
                    assert_eq!(
                        place(&made, p, k),
                        place(&body, p, k),
                        "{groove} at {k}: built, valid {}",
                        check(&made, &tolerance(k)).is_empty()
                    );
                }
            }
        }
    }
}
