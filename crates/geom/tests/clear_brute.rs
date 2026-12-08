//! `Surface::clear_of` (the proof that a point keeps clear of a surface,
//! `crates/geom/src/surface/clear.rs`) against a brute-force nearest
//! point: written by the second review of the measure's foot (2026-12-07,
//! its probe `check/review-measure-foot-r2` d2e4058f), kept as this
//! crate's test with its findings made assertions (no proof past a point
//! of the surface; the kept samples the same feet as a surface made
//! afresh; the work within its bound). A grid of 101 × 101 samples over the domain,
//! descents from its six nearest, the projection and the shared foot; the
//! least of their distances, `d*`, is the distance of a point of the
//! surface as a reader evaluates it. Asked about `d*` and past it, a proof
//! that says "clear" lies (a point of the surface is nearer than it says).
//! Rational, unclamped, creased, broken, bilinear, high-degree, closed,
//! nearly repeated knots, Bézier and wound surfaces, at scales 1e-6, 1 and
//! 1e6, near the origin and far from it. Also: the search's kept samples
//! give the same feet as a surface made afresh, asked in another order.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::too_many_lines,
    clippy::cast_precision_loss
)]

use craft3d_geom::{BezierPatch, NurbsSurface, Surface};
use craft3d_math::{Portable, Vec3};

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1_u64 << 53) as f64
    }

    fn range(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.next()
    }

    fn unit(&mut self) -> Vec3 {
        loop {
            let v = Vec3::new(
                self.range(-1.0, 1.0),
                self.range(-1.0, 1.0),
                self.range(-1.0, 1.0),
            );
            if let Some(n) = v.normalized()
                && v.length() <= 1.0
            {
                return n;
            }
        }
    }
}

/// A NURBS net: what `NurbsSurface::new` takes.
#[derive(Clone)]
struct Net {
    du: usize,
    dv: usize,
    ku: Vec<f64>,
    kv: Vec<f64>,
    nu: usize,
    nv: usize,
    ctrl: Vec<Vec3>,
    w: Vec<f64>,
}

impl Net {
    fn surface(&self) -> Result<Surface, String> {
        NurbsSurface::new(
            self.du,
            self.dv,
            self.ku.clone(),
            self.kv.clone(),
            self.nu,
            self.nv,
            self.ctrl.clone(),
            self.w.clone(),
        )
        .map(Surface::Nurbs)
        .map_err(|e| format!("{e:?}"))
    }
}

fn clamped(n: usize, d: usize) -> Vec<f64> {
    let mut k = vec![0.0; d + 1];
    k.extend((1..n - d).map(|i| i as f64));
    k.extend(vec![(n - d) as f64; d + 1]);
    k
}

fn unclamped(n: usize, d: usize) -> Vec<f64> {
    (0..n + d + 1).map(|i| i as f64).collect()
}

/// A wavy net of `nu` × `nv` points at spacing 1, scaled by `k` and
/// moved by `o`.
fn wavy_points(nu: usize, nv: usize, k: f64, o: Vec3) -> Vec<Vec3> {
    let mut ctrl = Vec::with_capacity(nu * nv);
    for i in 0..nu {
        for j in 0..nv {
            let (x, y) = (i as f64, j as f64);
            let z = 0.8 * (0.9 * x).psin() * (0.6 * y).pcos();
            ctrl.push(o + Vec3::new(x, y, z) * k);
        }
    }
    ctrl
}

/// The quadratic rational circle of radius `r` in nine points (closed),
/// its weights and knots.
fn circle(r: f64) -> (Vec<(f64, f64)>, Vec<f64>, Vec<f64>) {
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let pts = vec![
        (r, 0.0),
        (r, r),
        (0.0, r),
        (-r, r),
        (-r, 0.0),
        (-r, -r),
        (0.0, -r),
        (r, -r),
        (r, 0.0),
    ];
    let w = vec![1.0, s, 1.0, s, 1.0, s, 1.0, s, 1.0];
    let knots = vec![
        0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0,
    ];
    (pts, w, knots)
}

/// Every family of surfaces, at scale `k` moved by `o`.
fn families(k: f64, o: Vec3, rng: &mut Rng) -> Vec<(String, Surface, Option<Net>)> {
    let mut out: Vec<(String, Surface, Option<Net>)> = Vec::new();
    let mut add = |name: &str, net: Net| match net.surface() {
        Ok(s) => out.push((name.to_string(), s, Some(net))),
        Err(e) => println!("FAMILY {name}: not built ({e})"),
    };
    let n = 8;
    let poly = Net {
        du: 3,
        dv: 3,
        ku: clamped(n, 3),
        kv: clamped(n, 3),
        nu: n,
        nv: n,
        ctrl: wavy_points(n, n, k, o),
        w: vec![1.0; n * n],
    };
    add("bicubic", poly.clone());
    let spread = |rng: &mut Rng, e: f64| -> Vec<f64> {
        (0..n * n)
            .map(|_| 10.0_f64.ppowf(rng.range(-e, e)))
            .collect()
    };
    add(
        "rational spread 1e2",
        Net {
            w: spread(rng, 1.0),
            ..poly.clone()
        },
    );
    add(
        "rational spread 1e4",
        Net {
            w: spread(rng, 2.0),
            ..poly.clone()
        },
    );
    let mut one = vec![1.0; n * n];
    one[3 * n + 4] = 1e-6;
    add(
        "one weight 1e-6",
        Net {
            w: one.clone(),
            ..poly.clone()
        },
    );
    one[3 * n + 4] = 1e6;
    add(
        "one weight 1e6",
        Net {
            w: one,
            ..poly.clone()
        },
    );
    add(
        "unclamped cubic",
        Net {
            ku: unclamped(n, 3),
            kv: unclamped(n, 3),
            ..poly.clone()
        },
    );
    add(
        "unclamped quadratic",
        Net {
            du: 2,
            dv: 2,
            ku: unclamped(n, 2),
            kv: unclamped(n, 2),
            ..poly.clone()
        },
    );
    add(
        "unclamped rational",
        Net {
            ku: unclamped(n, 3),
            kv: unclamped(n, 3),
            w: spread(rng, 1.0),
            ..poly.clone()
        },
    );
    let n9 = 9;
    let base9 = Net {
        du: 3,
        dv: 3,
        ku: clamped(n9, 3),
        kv: clamped(n9, 3),
        nu: n9,
        nv: n9,
        ctrl: wavy_points(n9, n9, k, o),
        w: vec![1.0; n9 * n9],
    };
    add(
        "crease (a knot of multiplicity 3)",
        Net {
            ku: vec![
                0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 3.0, 4.0, 4.0, 4.0, 4.0,
            ],
            ..base9.clone()
        },
    );
    add(
        "break (a knot of multiplicity 4)",
        Net {
            ku: vec![
                0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0, 3.0, 3.0, 3.0, 3.0,
            ],
            ..base9.clone()
        },
    );
    let n10 = 10;
    add(
        "knots 1e-9 apart",
        Net {
            ku: vec![
                0.0,
                0.0,
                0.0,
                0.0,
                1.0,
                1.0 + 1e-9,
                2.0,
                3.0,
                4.0,
                5.0,
                6.0,
                6.0,
                6.0,
                6.0,
            ],
            kv: clamped(n10, 3),
            nu: n10,
            nv: n10,
            ctrl: wavy_points(n10, n10, k, o),
            w: vec![1.0; n10 * n10],
            ..poly.clone()
        },
    );
    let n6 = 6;
    add(
        "bilinear",
        Net {
            du: 1,
            dv: 1,
            ku: clamped(n6, 1),
            kv: clamped(n6, 1),
            nu: n6,
            nv: n6,
            ctrl: wavy_points(n6, n6, k, o),
            w: vec![1.0; n6 * n6],
        },
    );
    add(
        "degree 7, one span",
        Net {
            du: 7,
            dv: 7,
            ku: clamped(8, 7),
            kv: clamped(8, 7),
            nu: 8,
            nv: 8,
            ctrl: wavy_points(8, 8, k, o),
            w: vec![1.0; 64],
        },
    );
    add(
        "degree 9, rational, one span",
        Net {
            du: 9,
            dv: 9,
            ku: clamped(10, 9),
            kv: clamped(10, 9),
            nu: 10,
            nv: 10,
            ctrl: wavy_points(10, 10, k, o),
            w: (0..100)
                .map(|_| 10.0_f64.ppowf(rng.range(-1.0, 1.0)))
                .collect(),
        },
    );
    // A cylinder of radius 3 and height 5, closed round (rational).
    let (c, cw, cknots) = circle(3.0);
    let mut ctrl = Vec::new();
    let mut w = Vec::new();
    for (i, &(x, y)) in c.iter().enumerate() {
        for z in [0.0, 5.0] {
            ctrl.push(o + Vec3::new(x, y, z) * k);
            w.push(cw[i]);
        }
    }
    add(
        "closed rational cylinder",
        Net {
            du: 2,
            dv: 1,
            ku: cknots.clone(),
            kv: vec![0.0, 0.0, 1.0, 1.0],
            nu: 9,
            nv: 2,
            ctrl,
            w,
        },
    );
    // A torus, radii 4 and 1, rational both ways.
    let (big, bw, _) = circle(4.0);
    let (small, sw, _) = circle(1.0);
    let mut ctrl = Vec::new();
    let mut w = Vec::new();
    for (i, &(bx, by)) in big.iter().enumerate() {
        let len = (bx * bx + by * by).sqrt();
        let (ux, uy) = if len > 0.0 {
            (bx / len, by / len)
        } else {
            (1.0, 0.0)
        };
        for (j, &(sx, sy)) in small.iter().enumerate() {
            // The small circle's point in the plane through the axis and
            // the big circle's control point (scaled with it, as a
            // tensor-product torus is).
            let scale = len / 4.0;
            let rho = len + sx * scale;
            ctrl.push(o + Vec3::new(ux * rho, uy * rho, sy * scale) * k);
            w.push(bw[i] * sw[j]);
        }
    }
    add(
        "closed rational tube (torus-like)",
        Net {
            du: 2,
            dv: 2,
            ku: cknots.clone(),
            kv: cknots,
            nu: 9,
            nv: 9,
            ctrl,
            w,
        },
    );
    // A strip wound 4 turns (the measure's kind), radii 5 to 5.2, pitch
    // 0.7, 16 points a turn.
    let m = 4 * 16;
    let mut ctrl = Vec::new();
    for a in [0.0, 1.0] {
        for i in 0..m {
            let turns = i as f64 / 16.0;
            let r = 5.0 + 0.2 * a;
            let (s, cs) = (std::f64::consts::TAU * turns).psin_cos();
            ctrl.push(o + Vec3::new(r * cs, r * s, 0.7 * turns) * k);
        }
    }
    add(
        "wound strip",
        Net {
            du: 1,
            dv: 3,
            ku: vec![0.0, 0.0, 1.0, 1.0],
            kv: clamped(m, 3),
            nu: 2,
            nv: m,
            ctrl,
            w: vec![1.0; 2 * m],
        },
    );
    // A Bézier patch (Surface::Bezier).
    let bez = BezierPatch::new(3, 3, wavy_points(4, 4, k, o)).map(Surface::Bezier);
    match bez {
        Ok(s) => out.push(("bezier bicubic".to_string(), s, None)),
        Err(e) => println!("FAMILY bezier: not built ({e:?})"),
    }
    out
}

/// The least distance from `p` of points of `s` the brute force reaches,
/// and one such point.
fn brute(s: &Surface, p: Vec3) -> (f64, Vec3) {
    let ((u0, u1), (v0, v1)) = s.domain();
    let g = 100;
    let mut all: Vec<(f64, (f64, f64))> = Vec::with_capacity((g + 1) * (g + 1));
    for i in 0..=g {
        for j in 0..=g {
            let u = u0 + (u1 - u0) * i as f64 / g as f64;
            let v = v0 + (v1 - v0) * j as f64 / g as f64;
            let d = s.eval(u, v).distance(p);
            if d.is_finite() {
                all.push((d, (u, v)));
            }
        }
    }
    all.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut best = (f64::INFINITY, p);
    let mut consider = |uv: (f64, f64)| {
        let q = s.eval(uv.0, uv.1);
        let d = q.distance(p);
        if d < best.0 {
            best = (d, q);
        }
    };
    for &(_, uv) in all.iter().take(6) {
        consider(uv);
        if let Ok(found) = s.project_from(p, uv) {
            consider(found);
        }
    }
    if let Ok(found) = s.project(p) {
        consider(found);
    }
    if let Ok(Some(foot)) = s.nearest_foot(p) {
        consider(foot.at);
    }
    best
}

fn size_of(s: &Surface) -> f64 {
    let ((u0, u1), (v0, v1)) = s.domain();
    let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for i in 0..=10 {
        for j in 0..=10 {
            let q = s.eval(
                u0 + (u1 - u0) * f64::from(i) / 10.0,
                v0 + (v1 - v0) * f64::from(j) / 10.0,
            );
            lo = Vec3::new(lo.x.min(q.x), lo.y.min(q.y), lo.z.min(q.z));
            hi = Vec3::new(hi.x.max(q.x), hi.y.max(q.y), hi.z.max(q.z));
        }
    }
    hi.distance(lo)
}

/// Points about `s`: off it along its normal at several heights, past its
/// borders, near its control points' middle, and far.
fn points_about(s: &Surface, rng: &mut Rng, size: f64) -> Vec<Vec3> {
    let ((u0, u1), (v0, v1)) = s.domain();
    let mut out = Vec::new();
    for h in [1e-7, 1e-4, 1e-2, 0.2, 1.0] {
        for _ in 0..6 {
            let (u, v) = (rng.range(u0, u1), rng.range(v0, v1));
            let q = s.eval(u, v);
            let n = s.normal(u, v).unwrap_or_else(|| rng.unit());
            let sign = if rng.next() < 0.5 { -1.0 } else { 1.0 };
            out.push(q + n * (sign * h * size));
        }
    }
    for (u, v) in [
        (u0, v0),
        (u0, v1),
        (u1, v0),
        (u1, v1),
        (u0, 0.5 * (v0 + v1)),
    ] {
        let q = s.eval(u, v);
        out.push(q + rng.unit() * (0.1 * size));
    }
    let mid = s.eval(0.5 * (u0 + u1), 0.5 * (v0 + v1));
    out.push(mid + rng.unit() * (3.0 * size));
    out.push(mid + rng.unit() * (0.01 * size));
    out
}

#[test]
fn clear_of_never_proves_a_point_clear_of_a_nearer_surface_point() {
    let mut rng = Rng(0x9E37_79B9_7F4A_7C15);
    let (mut queries, mut lies, mut cache_mismatch, mut most_work) = (0_u64, 0_u64, 0_u64, 0_u64);
    let mut lie_lines = Vec::new();
    for k in [1e-6, 1.0, 1e6] {
        let offsets = if k == 1.0 {
            vec![Vec3::ZERO, Vec3::new(1e9, -7e8, 3e8)]
        } else {
            vec![Vec3::ZERO, Vec3::new(3.0, -2.0, 1.5) * k]
        };
        for o in offsets {
            for (name, s, net) in families(k, o, &mut rng) {
                let size = size_of(&s);
                let points = points_about(&s, &mut rng, size);
                let (mut asked, mut lied, mut below) = (0_u64, 0_u64, [0_u64; 3]);
                for &p in &points {
                    let (dstar, q) = brute(&s, p);
                    if !(dstar.is_finite() && dstar > 0.0) {
                        continue;
                    }
                    let toward = s.project(p).map_or(q, |(u, v)| s.eval(u, v));
                    let ((u0, u1), (v0, v1)) = s.domain();
                    let elsewhere = s.eval(rng.range(u0, u1), rng.range(v0, v1));
                    for f in [1.0 + 1e-3, 1.0 + 1e-6, 1.0 + 1e-9, 1.0 + 1e-12, 1.0] {
                        for t in [toward, elsewhere, p] {
                            let c = s.clear_of(p, dstar * f, t);
                            asked += 1;
                            most_work = most_work.max(c.work);
                            if c.proven {
                                lied += 1;
                                if lie_lines.len() < 40 {
                                    lie_lines.push(format!(
                                        "LIE {name}, k {k}, o {o:?}: p {p:?}, a point of the surface {:.6e} away (at {q:?}), proven clear of {:.6e} ({c:?})",
                                        dstar,
                                        dstar * f
                                    ));
                                }
                            }
                        }
                    }
                    for (slot, f) in [0.999, 0.9, 0.5].iter().enumerate() {
                        let c = s.clear_of(p, dstar * f, toward);
                        most_work = most_work.max(c.work);
                        if c.proven {
                            below[slot] += 1;
                        }
                    }
                }
                // The kept samples: the same feet as on a surface made
                // afresh, asked in the other order.
                let mut mismatch = 0;
                if let Some(net) = &net
                    && let Ok(fresh) = net.surface()
                {
                    let warm: Vec<_> = points.iter().map(|&p| s.nearest_foot(p)).collect();
                    let cold: Vec<_> = points
                        .iter()
                        .rev()
                        .map(|&p| fresh.nearest_foot(p))
                        .collect();
                    for (a, b) in warm.iter().zip(cold.iter().rev()) {
                        let bits = |r: &Result<Option<craft3d_geom::SurfaceFoot>, _>| {
                            r.as_ref().ok().and_then(|f| {
                                f.map(|f| {
                                    (f.at.0.to_bits(), f.at.1.to_bits(), f.distance.to_bits())
                                })
                            })
                        };
                        if bits(a) != bits(b) {
                            mismatch += 1;
                        }
                    }
                }
                cache_mismatch += mismatch;
                queries += asked;
                lies += lied;
                println!(
                    "FAMILY {name}, k {k}, far {}: {} points, {asked} asked at d* or past it, {lied} proven (lies); proven at 0.999 / 0.9 / 0.5 of d*: {:?}; kept samples differing {mismatch}",
                    o.length() > 1e3 * k,
                    points.len(),
                    below
                );
            }
        }
    }
    for line in &lie_lines {
        println!("{line}");
    }
    println!(
        "TOTAL {queries} asked at d* or past it, {lies} proven (lies); kept samples differing {cache_mismatch}; most work {most_work}"
    );
    assert!(queries > 10_000, "only {queries} asked");
    assert_eq!(lies, 0, "proven clear past a point of the surface");
    assert_eq!(cache_mismatch, 0, "the kept samples gave other feet");
    assert!(
        most_work <= craft3d_geom::CLEAR_MOST_WORK + 5,
        "work {most_work} past the bound"
    );
}
