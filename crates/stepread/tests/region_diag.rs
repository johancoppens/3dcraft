//! A diagnosis, ignored (2026-12-08): ABC 00005758 body 0 measures
//! 2 233 442 against its mesh's 102 632, six spline faces each measured
//! 39 244.76 against their mesh's 66.69. Read from the copy of the ABC
//! data on the machine that runs it (`CRAFT3D_DIAG_STEP`, or the Strix's
//! path); nothing where the file is not there. Prints, per face measured
//! far larger than it can be (more than its surface's area at a coarse
//! grid's measure, or the largest few): its surface (kind, degrees,
//! knots, weights, domain, where it closes, its poles, its whole area),
//! the face's sense, and its loops in the surface's parameters (each
//! coedge's places, the loop's signed area and its jumps across the
//! domain). Run with `--ignored --nocapture`.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::too_many_lines,
    clippy::cast_precision_loss
)]

use craft3d_geom::{Curve3, Surface};
use craft3d_math::{Tolerance, Vec3};
use craft3d_stepread::{Options, parse};
use craft3d_topo::{Body, face_areas, mass_properties};

const STRIX: &str = "/home/edugo/3dcraft-abc/abc_0000_step/00005758/00005758_f2a9b692cdb9401494281a4f_step_000.step";

/// The whole area of `surface` over its domain, by the midpoint rule on an
/// `n` × `n` grid (a coarse oracle, to a few parts in ten thousand).
fn whole_area(surface: &Surface, n: usize) -> f64 {
    let ((u0, u1), (v0, v1)) = surface.domain();
    let (du, dv) = ((u1 - u0) / n as f64, (v1 - v0) / n as f64);
    let mut total = 0.0;
    for i in 0..n {
        for j in 0..n {
            let (u, v) = (u0 + (i as f64 + 0.5) * du, v0 + (j as f64 + 0.5) * dv);
            let (_, su, sv) = surface.derivatives(u, v);
            total += su.cross(sv).length() * du * dv;
        }
    }
    total
}

fn kind(c: &Curve3) -> &'static str {
    match c {
        Curve3::Line(_) => "line",
        Curve3::Circle(_) => "circle",
        Curve3::Ellipse(_) => "ellipse",
        Curve3::Nurbs(_) => "nurbs",
    }
}

fn short(v: &[f64]) -> String {
    if v.len() <= 12 {
        format!("{v:?}")
    } else {
        format!(
            "[{:?} … {:?}] ({} knots)",
            &v[..6],
            &v[v.len() - 6..],
            v.len()
        )
    }
}

fn describe(body: &Body, index: usize, measured: f64) {
    let face = &body.faces[index];
    let s = &face.surface;
    let ((u0, u1), (v0, v1)) = s.domain();
    println!(
        "FACE {index}: measured {measured:.6e}; reversed {}; surface {}; domain u [{u0}, {u1}] v [{v0}, {v1}]; closes {:?}; poles {:?}; whole area {:.6e} (grid 400)",
        face.reversed,
        s.kind(),
        craft3d_geom::closure::closes(s),
        craft3d_geom::pole::poles(s)
            .iter()
            .map(|p| format!("{:?}", p.border))
            .collect::<Vec<_>>(),
        whole_area(s, 400)
    );
    if let Surface::Nurbs(n) = s {
        let (lo, hi) = n
            .weights()
            .iter()
            .fold((f64::INFINITY, 0.0_f64), |(a, b), &w| (a.min(w), b.max(w)));
        println!(
            "  nurbs degrees {:?} counts {:?}; knots u {}; knots v {}; weights {lo:e} to {hi:e}",
            n.degrees(),
            n.counts(),
            short(n.knots_u()),
            short(n.knots_v())
        );
        let (cu, cv) = n.counts();
        let p = n.control_points();
        let row = |i: usize| -> Vec<Vec3> { (0..cv).map(|j| p[i * cv + j]).collect() };
        let col = |j: usize| -> Vec<Vec3> { (0..cu).map(|i| p[i * cv + j]).collect() };
        let spread = |pts: &[Vec3]| {
            pts.iter()
                .map(|q| q.distance(pts[0]))
                .fold(0.0_f64, f64::max)
        };
        let gap = |a: &[Vec3], b: &[Vec3]| {
            a.iter()
                .zip(b)
                .map(|(x, y)| x.distance(*y))
                .fold(0.0_f64, f64::max)
        };
        println!(
            "  rows: u-first spread {:.3e}, u-last spread {:.3e}, v-first spread {:.3e}, v-last spread {:.3e}; u-first to u-last {:.3e}; v-first to v-last {:.3e}",
            spread(&row(0)),
            spread(&row(cu - 1)),
            spread(&col(0)),
            spread(&col(cv - 1)),
            gap(&row(0), &row(cu - 1)),
            gap(&col(0), &col(cv - 1))
        );
    }
    for (l, lp) in face.loops.iter().enumerate() {
        let lp = body.loop_(*lp).unwrap();
        let mut uv: Vec<(f64, f64)> = Vec::new();
        let mut line = String::new();
        for c in &lp.coedges {
            let e = body.edge(c.edge).unwrap();
            let (t0, t1) = e.range;
            line.push_str(&format!(
                " [e{} {} {:.4}..{:.4}{}",
                c.edge.0,
                kind(&e.curve),
                t0,
                t1,
                if c.reversed { " rev" } else { "" }
            ));
            for k in 0..=8 {
                let f = f64::from(k) / 8.0;
                let t = if c.reversed {
                    t1 + (t0 - t1) * f
                } else {
                    t0 + (t1 - t0) * f
                };
                let q = e.curve.eval(t);
                match s.project(q) {
                    Ok((u, v)) => {
                        let off = s.eval(u, v).distance(q);
                        if k % 4 == 0 {
                            line.push_str(&format!(" ({u:.5},{v:.5}|{off:.1e})"));
                        }
                        uv.push((u, v));
                    }
                    Err(e) => line.push_str(&format!(" (no foot: {e})")),
                }
            }
            line.push(']');
        }
        let n = uv.len();
        let mut area = 0.0;
        let (mut jumps_u, mut jumps_v) = (0_i32, 0_i32);
        for k in 0..n {
            let (a, b) = (uv[k], uv[(k + 1) % n]);
            area += a.0 * b.1 - b.0 * a.1;
            if (b.0 - a.0).abs() > 0.5 * (u1 - u0) {
                jumps_u += if b.0 < a.0 { 1 } else { -1 };
            }
            if (b.1 - a.1).abs() > 0.5 * (v1 - v0) {
                jumps_v += if b.1 < a.1 { 1 } else { -1 };
            }
        }
        println!(
            "  loop {l}: {} coedges; signed area in (u, v) {:.6e}; jumps across u {jumps_u}, across v {jumps_v};{line}",
            lp.coedges.len(),
            0.5 * area
        );
    }
}

#[test]
#[ignore = "a diagnosis of ABC 00005758 on the machine that has the file"]
fn abc_00005758_faces_measured_larger_than_their_surface() {
    let path = std::env::var("CRAFT3D_DIAG_STEP").unwrap_or_else(|_| STRIX.to_string());
    let Ok(bytes) = std::fs::read(&path) else {
        println!("no file at {path}: nothing diagnosed");
        return;
    };
    let parsed = parse(&bytes).unwrap();
    let options = Options {
        metres_per_unit: 1e-3,
        tolerance: Tolerance::new(1e-6, 1e-9).unwrap(),
        loosest: 1e-2,
    };
    let imported = parsed.build(0, &options).unwrap();
    let body = &imported.body;
    let mass = mass_properties(body);
    println!(
        "BODY: {} faces, {} edges; volume {:?}; area {:?}",
        body.faces.len(),
        body.edges.len(),
        mass.as_ref().map(|m| m.volume),
        mass.as_ref().map(|m| m.area)
    );
    let areas = face_areas(body);
    let mut ranked: Vec<(usize, f64)> = areas
        .iter()
        .enumerate()
        .filter_map(|(i, a)| a.as_ref().ok().map(|a| (i, *a)))
        .collect();
    ranked.sort_by(|a, b| b.1.total_cmp(&a.1));
    println!(
        "the largest measured faces: {:?}",
        ranked.iter().take(16).collect::<Vec<_>>()
    );
    let not_measured = areas.iter().filter(|a| a.is_err()).count();
    println!("faces not measured: {not_measured}");
    for &(i, a) in ranked.iter().take(10) {
        describe(body, i, a);
    }
    for i in [1147, 1150, 1200, 1228, 1229, 1253] {
        if i < body.faces.len() && !ranked.iter().take(10).any(|r| r.0 == i) {
            describe(body, i, areas[i].as_ref().copied().unwrap_or(f64::NAN));
        }
    }
}
