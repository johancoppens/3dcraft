//! A face that pinches to a point, cut a little short of that point, is
//! measured (2026-12-09, random design 20842083 of candidate j's fuzz):
//! the quarter of the ring a circle touching its axis sweeps, cut below
//! a plane square to the axis between 0.005 and 0.1 below the pole, was
//! built and meshed right but its measure did not settle ("a boundary
//! integral that does not settle … too close to where the surface's
//! parametrisation collapses"), and `measure.below` of the ring and the
//! cylinder it was joined with was refused, which the fuzz called wrong.
//! Held to closed forms (Pappus for the ring, the circle's segment for
//! the cylinder), the ring as a circle and as the two arcs `main` draws it
//! with.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_engine::{Session, Workspace};
use craft3d_math::Portable;
use serde_json::{Value, json};
use std::f64::consts::PI;

fn session() -> Session {
    let mut s = Session::new(Workspace::unrestricted());
    s.execute("file.new", &json!({"units": "mm", "tolerance": 1e-6}))
        .unwrap();
    s
}

fn run(s: &mut Session, command: &str, params: Value) -> Result<Value, String> {
    s.execute(command, &params)
        .map_err(|e| e.message().to_string())
}

/// The quarter ring N0: the circle about (2.5, 7.5) of radius 2.5 in the
/// plane z = 5, touching the sketch's y axis at (0, 7.5), turned a quarter
/// turn about it; as one circle or as two arcs that end at the touch.
fn ring(s: &mut Session, arcs: bool) {
    run(
        s,
        "sketch.create",
        json!({"name": "S0", "offset": 5.0, "plane": "xy"}),
    )
    .unwrap();
    if arcs {
        for (start, end) in [([0.0, 7.5], [5.0, 7.5]), ([5.0, 7.5], [0.0, 7.5])] {
            run(
                s,
                "sketch.arc",
                json!({"center": [2.5, 7.5], "start": start, "end": end, "sketch": "S0"}),
            )
            .unwrap();
        }
    } else {
        run(
            s,
            "sketch.circle",
            json!({"center": [2.5, 7.5], "radius": 2.5, "sketch": "S0"}),
        )
        .unwrap();
    }
    run(
        s,
        "feature.revolve",
        json!({"angle": "90 deg", "axis": "y", "name": "N0", "sketch": "S0"}),
    )
    .unwrap();
}

/// The area of the disc of radius `r` below a line `d` above its centre.
fn segment(r: f64, d: f64) -> f64 {
    let d = d.clamp(-r, r);
    r * r * (-d / r).pacos() + d * (r * r - d * d).sqrt()
}

/// The quarter ring's volume below y = h: by Pappus, each strip of the
/// disc at a height has its centroid 2.5 from the axis.
fn ring_below(h: f64) -> f64 {
    PI / 2.0 * 2.5 * segment(2.5, h - 7.5)
}

/// The volume and its bound, by `document.measure`.
fn measured(s: &mut Session, feature: &str) -> Result<(f64, f64), String> {
    let m = run(
        s,
        "document.measure",
        json!({"feature": feature, "inertia": false, "bound": true}),
    )?;
    Ok((
        m["volume"].as_f64().unwrap(),
        m["volumeBound"].as_f64().unwrap(),
    ))
}

/// Within the integrator's own account of itself, or a millionth of a
/// unit of volume (the rounding of a closed form evaluated in floating
/// point is far below either).
fn near(got: f64, want: f64, bound: f64) -> bool {
    (got - want).abs() <= bound.max(1e-6)
}

#[test]
fn a_ring_cut_short_of_its_pole_is_measured() {
    let mut failures = Vec::new();
    for arcs in [false, true] {
        for d in [0.005, 0.0127, 0.03, 0.1] {
            let h = 7.5 - d;
            let what = format!(
                "{} cut {d} below its pole",
                if arcs {
                    "the two arcs' ring"
                } else {
                    "the ring"
                }
            );
            let mut s = session();
            ring(&mut s, arcs);
            let want = ring_below(h);
            match run(
                &mut s,
                "measure.below",
                json!({"of": "N0", "plane": "zx", "offset": h}),
            ) {
                Ok(below) => {
                    let got = below["volume"].as_f64().unwrap();
                    if !near(got, want, 0.0) {
                        failures.push(format!("{what}: measure.below {got}, closed form {want}"));
                    }
                }
                Err(e) => failures.push(format!("{what}: measure.below refused: {e}")),
            }
            let cut = run(
                &mut s,
                "feature.planeCut",
                json!({"keep": true, "name": "C", "target": "N0", "planes": [
                    {"offset": h, "plane": "zx", "side": "below"}]}),
            )
            .unwrap();
            assert_ne!(cut["status"], "failed", "{what}: {cut}");
            match measured(&mut s, "C") {
                Ok((got, bound)) => {
                    println!("{what}: {got} (bound {bound:e}), closed form {want}");
                    if !near(got, want, bound) {
                        failures.push(format!(
                            "{what}: measured {got} (bound {bound:e}), closed form {want}"
                        ));
                    }
                }
                Err(e) => failures.push(format!("{what}: not measured: {e}")),
            }
            let check = run(
                &mut s,
                "document.check",
                json!({"deep": true, "feature": "C"}),
            )
            .unwrap();
            if check["problems"].as_array().is_some_and(|p| !p.is_empty()) {
                failures.push(format!("{what}: {}", check["problems"]));
            }
        }
    }
    assert!(failures.is_empty(), "{failures:#?}");
}

/// Random design 20842083 itself: the ring joined with a cylinder clear of
/// it, `measure.below` by the plane the cut's first plane is (0.0127 below
/// the ring's pole), against the closed forms of both.
#[test]
fn the_ring_and_the_cylinder_below_the_plane_of_random_design_20842083() {
    let mut s = session();
    ring(&mut s, false);
    run(
        &mut s,
        "feature.cylinder",
        json!({"height": 10.0, "name": "N2", "position": [-10.0, 0.0, 0.0], "radius": 10.0}),
    )
    .unwrap();
    run(
        &mut s,
        "feature.boolean",
        json!({"keepTool": false, "name": "N4", "op": "union", "target": "N0", "tool": "N2"}),
    )
    .unwrap();
    let h = 7.487276802351166;
    let below = run(
        &mut s,
        "measure.below",
        json!({"of": "N4", "plane": "zx", "offset": h}),
    )
    .unwrap_or_else(|e| panic!("measure.below refused: {e}"));
    let got = below["volume"].as_f64().unwrap();
    let want = ring_below(h) + 10.0 * segment(10.0, h);
    assert!(near(got, want, 0.0), "{got} against {want}");
}
