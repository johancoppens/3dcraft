//! The twelfth review's probe of the missed-loop mend (2026-12-09, its
//! R12-1), taken in as a test with `main`'s outcomes held: a block under a
//! weighted spline roof (the bowl `1e-3 (x² + y²)` or the saddle, degree
//! 2, weights 1 to 1.3, 16 or 100 spans) against a plate whose bottom
//! touches the bowl's bottom or lies 5 t under it, and against a rod whose
//! top line does the same. The cap on a disc where no bound is had (the
//! span the point lies in) refused 16 of these that `main` builds (at a
//! touch: the cells about it ran out); at a touch the disc is `main`'s
//! again. Each operation as `main` gives it (`main` 80040ecf, Check
//! 48312784815): built with its shells and faces, a clean check and no
//! violation, or refused.

#![allow(
    clippy::unwrap_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::needless_range_loop
)]

use craft3d_geom::NurbsSurface;
use craft3d_kernel::boolean::BooleanOp::{Intersect, Subtract, Union};
use craft3d_kernel::boolean::{VerifyOptions, boolean, verify};
use craft3d_kernel::primitives;
use craft3d_math::{Frame, Tolerance, Vec3};
use craft3d_testkit::trimmed::block_under;
use craft3d_topo::{Body, check};

const ROOF: f64 = 3.0;
const RADIUS: f64 = 5.0;

fn square_blossom(a: &[f64], q: f64) -> f64 {
    let p = a.len();
    let mut e2 = 0.0;
    for u in 0..p {
        for w in u + 1..p {
            e2 += (a[u] - q) * (a[w] - q);
        }
    }
    e2 / ((p * (p - 1) / 2) as f64)
}

/// The roof `ROOF + ax x² + ay y² + c` over [-1, 1]², degree 2, `n`
/// spans each way, weighted 1 to 1.3.
fn roof(n: usize, ax: f64, ay: f64, c: f64) -> NurbsSurface {
    let p = 2;
    let mut t = vec![0.0; p + 1];
    t.extend((1..n).map(|i| i as f64 / n as f64));
    t.extend(vec![1.0; p + 1]);
    let m = t.len() - p - 1;
    let xs: Vec<f64> = t.iter().map(|s| 2.0 * s - 1.0).collect();
    let knots_of = |i: usize| &xs[i + 1..i + 1 + p];
    let greville = |i: usize| knots_of(i).iter().sum::<f64>() / p as f64;
    let mut ctrl = Vec::new();
    let mut weights = Vec::new();
    for i in 0..m {
        for j in 0..m {
            let z = ROOF
                + ax * square_blossom(knots_of(i), 0.0)
                + ay * square_blossom(knots_of(j), 0.0)
                + c;
            ctrl.push(Vec3::new(greville(i), greville(j), z));
            weights.push(1.0 + 0.3 * (((i * 7 + j * 3) % 5) as f64) / 4.0);
        }
    }
    NurbsSurface::new(p, p, t.clone(), t, m, m, ctrl, weights).unwrap()
}

fn plate() -> Body {
    let frame = Frame::WORLD.at(Vec3::new(-2.0, -2.0, ROOF)).unwrap();
    primitives::block(&frame, 4.0, 4.0, 0.5).unwrap()
}

fn rod() -> Body {
    let frame = Frame::new(Vec3::new(-2.0, 0.0, ROOF - RADIUS), Vec3::X, Vec3::Z).unwrap();
    primitives::cylinder(&frame, RADIUS, 4.0).unwrap()
}

/// What `main` gives: built with (shells, faces), or refused.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Main {
    Built(usize, usize),
    Refused,
}

/// `main`'s outcome of each case (Check 48312784815), in the order the
/// test asks them: the operations A∩B, A−B, B−A, A∪B of each roof against
/// the plate, then the rod.
fn mains() -> Vec<Main> {
    use Main::{Built, Refused};
    let bowl_plate = [Built(1, 6), Built(1, 6), Built(1, 11), Built(1, 11)];
    let bowl_rod = [Built(1, 6), Built(1, 6), Built(1, 8), Built(1, 8)];
    let refused = [Refused; 4];
    let mut all = Vec::new();
    // bowl touching 16, bowl 5 t clear 16: plate and rod built.
    for _ in 0..2 {
        all.extend(bowl_plate);
        all.extend(bowl_rod);
    }
    // bowl touching 100: plate built, rod refused.
    all.extend(bowl_plate);
    all.extend(refused);
    // bowl 5 t clear 100: both built.
    all.extend(bowl_plate);
    all.extend(bowl_rod);
    // saddle crossing 16: plate refused, rod built.
    all.extend(refused);
    all.extend(bowl_rod);
    all
}

#[test]
fn weighted_roofs_touching_or_clear_as_main_builds_them() {
    let tol = Tolerance::new(1e-6, 1e-9).unwrap();
    let mains = mains();
    let mut asked = 0;
    let mut failures = Vec::new();
    for (what, n, ax, ay, c) in [
        ("bowl touching", 16, 1e-3, 1e-3, 0.0),
        ("bowl 5t clear", 16, 1e-3, 1e-3, 5e-6),
        ("bowl touching", 100, 1e-3, 1e-3, 0.0),
        ("bowl 5t clear", 100, 1e-3, 1e-3, 5e-6),
        ("saddle crossing", 16, 1e-3, -1e-3, 0.0),
    ] {
        for (oname, other) in [("plate", plate()), ("rod", rod())] {
            let block = block_under(roof(n, ax, ay, c)).unwrap();
            for (name, (x, y), op) in [
                ("A∩B", (&block, &other), Intersect),
                ("A−B", (&block, &other), Subtract),
                ("B−A", (&other, &block), Subtract),
                ("A∪B", (&block, &other), Union),
            ] {
                let label = format!("rational {what} n={n} {oname} {name}");
                let want = mains[asked];
                asked += 1;
                let started = std::time::Instant::now();
                let (got, units) = craft3d_geom::allowance::measured(|| boolean(x, y, op, &tol));
                let took = started.elapsed().as_secs_f64();
                let outcome = match &got {
                    Err(e) => {
                        let words = e.to_string();
                        format!(
                            "refused: {}",
                            words
                                .split(" (face")
                                .next()
                                .unwrap_or(&words)
                                .chars()
                                .take(110)
                                .collect::<String>()
                        )
                    }
                    Ok(r) => {
                        let defects = check(&r.body, &tol).len();
                        let viol = match verify(x, y, op, &r.body, &tol, &VerifyOptions::default())
                        {
                            Ok(v) => v.violations.len().to_string(),
                            Err(e) => format!("? {e}"),
                        };
                        format!(
                            "built shells={} faces={} defects={defects} violations={viol}",
                            r.body.shells.len(),
                            r.body.faces.len()
                        )
                    }
                };
                println!("R12B {label}: {outcome} [{took:.2}s] <{units} units>");
                let right = match (&got, want) {
                    (Ok(r), Main::Built(shells, faces)) => {
                        r.body.shells.len() == shells
                            && r.body.faces.len() == faces
                            && outcome.contains("defects=0 violations=0")
                    }
                    (Err(_), Main::Refused) => true,
                    _ => false,
                };
                if !right {
                    failures.push(format!("{label}: {outcome}, main {want:?}"));
                }
            }
        }
    }
    assert_eq!(asked, mains.len());
    assert!(failures.is_empty(), "{failures:#?}");
}

/// PROBE (ignored): weighted roofs at and near a touch, the cap's
/// remaining ground sought: the trough `1e-3 x²` (a touch along a line),
/// the bowl and the saddle, 16 and 100 spans, touching, half a tolerance
/// into and out of the plate's bottom (or the rod's top line), and 5
/// tolerances clear; every operation's outcome and work (`R12C` lines).
#[test]
#[ignore = "probe: cargo test --release -- --ignored --nocapture"]
fn probe_weighted_roofs_near_a_touch() {
    let tol = Tolerance::new(1e-6, 1e-9).unwrap();
    for (what, ax, ay) in [
        ("trough", 1e-3, 0.0),
        ("bowl", 1e-3, 1e-3),
        ("saddle", 1e-3, -1e-3),
    ] {
        for n in [16, 100] {
            for (place, c) in [
                ("touching", 0.0),
                ("0.5t in", -0.5e-6),
                ("0.5t out", 0.5e-6),
                ("1.5t in", -1.5e-6),
                ("1.5t out", 1.5e-6),
                ("3t out", 3e-6),
                ("5t clear", 5e-6),
            ] {
                for (oname, other) in [("plate", plate()), ("rod", rod())] {
                    let block = block_under(roof(n, ax, ay, c)).unwrap();
                    for (name, (x, y), op) in [
                        ("A∩B", (&block, &other), Intersect),
                        ("A−B", (&block, &other), Subtract),
                        ("B−A", (&other, &block), Subtract),
                        ("A∪B", (&block, &other), Union),
                    ] {
                        let started = std::time::Instant::now();
                        let (got, units) =
                            craft3d_geom::allowance::measured(|| boolean(x, y, op, &tol));
                        let took = started.elapsed().as_secs_f64();
                        let outcome = match &got {
                            Err(e) => {
                                let words = e.to_string();
                                format!(
                                    "refused: {}",
                                    words
                                        .split(" (face")
                                        .next()
                                        .unwrap_or(&words)
                                        .chars()
                                        .take(90)
                                        .collect::<String>()
                                )
                            }
                            Ok(r) => {
                                let volume = craft3d_topo::mass_properties(&r.body)
                                    .map_or(f64::NAN, |m| m.volume);
                                format!(
                                    "built shells={} faces={} defects={} volume={volume:.12e}",
                                    r.body.shells.len(),
                                    r.body.faces.len(),
                                    check(&r.body, &tol).len()
                                )
                            }
                        };
                        println!(
                            "R12C weighted {what} n={n} {place} {oname} {name}: {outcome} [{took:.2}s] <{units} units>"
                        );
                    }
                }
            }
        }
    }
}
