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

/// The area of the quarter ring below y = h, every face: the ring's face
/// (Pappus: a quarter turn of the arc below h, whose points lie 2.5 from
/// the axis on average weighted by length), the cut (a quarter of an
/// annulus) and the two ends (the disc below h, twice).
fn ring_area_below(h: f64) -> f64 {
    let d = (7.5 - h).clamp(-2.5, 2.5);
    let w = (6.25 - d * d).max(0.0).sqrt();
    PI / 2.0 * 6.25 * (PI - 2.0 * (d / 2.5).pasin()) + PI / 2.0 * 5.0 * w + 2.0 * segment(2.5, -d)
}

/// The volume, the area and their bounds, by `document.measure`
/// (`mass_bound`).
fn measured(s: &mut Session, feature: &str) -> Result<[f64; 4], String> {
    let m = run(
        s,
        "document.measure",
        json!({"feature": feature, "inertia": false, "bound": true}),
    )?;
    Ok([
        m["volume"].as_f64().unwrap(),
        m["volumeBound"].as_f64().unwrap(),
        m["area"].as_f64().unwrap(),
        m["areaBound"].as_f64().unwrap(),
    ])
}

/// Within the integrator's own account of itself, and the rounding of the
/// closed form (Pappus and the segment agree with an independent
/// quadrature to 2e-13 of the volume: the review of 2026-12-09, M1-8).
fn near(got: f64, want: f64, bound: f64) -> bool {
    (got - want).abs() <= bound + 1e-14 * want.abs()
}

/// The quarter ring cut below y = h, measured: the cut's volume and area
/// against their closed forms within their bounds, `measure.below` of the
/// uncut ring within the cut's bound, the deep check clean, and the
/// volume `mass_and_inertia` gives the very value `mass_properties` gives
/// (the review's M1-3), each in a session of its own so that nothing
/// remembered answers for it: `mass_and_inertia` with a material and the
/// inertia and no bound (the engine measures such a body ahead by it, and
/// its mass and volume are what it gave; the inertia in the answer shows
/// it ran), `mass_properties` with neither and no bound.
fn ring_cut(arcs: bool, d: f64, failures: &mut Vec<String>) {
    let h = 7.5 - d;
    let what = format!(
        "{} cut {d} below its pole",
        if arcs {
            "the two arcs' ring"
        } else {
            "the ring"
        }
    );
    let cut = |s: &mut Session| {
        ring(s, arcs);
        let made = run(
            s,
            "feature.planeCut",
            json!({"keep": true, "name": "C", "target": "N0", "planes": [
                {"offset": h, "plane": "zx", "side": "below"}]}),
        )
        .unwrap();
        assert_ne!(made["status"], "failed", "{what}: {made}");
    };
    let (volume, area) = (ring_below(h), ring_area_below(h));
    let mut s = session();
    cut(&mut s);
    let Ok([got, bound, got_area, area_bound]) =
        measured(&mut s, "C").map_err(|e| failures.push(format!("{what}: not measured: {e}")))
    else {
        return;
    };
    println!(
        "{what}: volume {got} (bound {bound:e}, closed form {volume}), area {got_area} (bound {area_bound:e}, closed form {area})"
    );
    if !near(got, volume, bound) {
        failures.push(format!(
            "{what}: volume {got} (bound {bound:e}), closed form {volume}"
        ));
    }
    if !near(got_area, area, area_bound) {
        failures.push(format!(
            "{what}: area {got_area} (bound {area_bound:e}), closed form {area}"
        ));
    }
    match run(
        &mut s,
        "measure.below",
        json!({"of": "N0", "plane": "zx", "offset": h}),
    ) {
        Ok(below) => {
            let below = below["volume"].as_f64().unwrap();
            if !near(below, volume, bound) {
                failures.push(format!(
                    "{what}: measure.below {below} (the cut's bound {bound:e}), closed form {volume}"
                ));
            }
        }
        Err(e) => failures.push(format!("{what}: measure.below refused: {e}")),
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
    let mut with = session();
    cut(&mut with);
    run(
        &mut with,
        "body.material",
        json!({"body": "C", "name": "steel", "density": 7850.0}),
    )
    .unwrap();
    let both = run(
        &mut with,
        "document.measure",
        json!({"feature": "C", "inertia": true}),
    );
    let mut plain = session();
    cut(&mut plain);
    let first = run(
        &mut plain,
        "document.measure",
        json!({"feature": "C", "inertia": false}),
    );
    match (both, first) {
        (Ok(both), Ok(first)) => {
            let reached = both["bodies"][0].get("inertia").is_some();
            let (v, p) = (both["volume"].as_f64(), first["volume"].as_f64());
            println!(
                "{what}: mass_and_inertia {v:?} (its inertia in the answer: {reached}), mass_properties {p:?}"
            );
            if !reached {
                failures.push(format!(
                    "{what}: mass_and_inertia was not reached: {}",
                    both["bodies"][0]
                ));
            }
            if v.map(f64::to_bits) != p.map(f64::to_bits) {
                failures.push(format!(
                    "{what}: mass_and_inertia {v:?}, mass_properties {p:?}"
                ));
            }
        }
        (both, first) => failures.push(format!(
            "{what}: mass_and_inertia {both:?}, mass_properties {first:?}"
        )),
    }
}

#[test]
fn a_ring_cut_short_of_its_pole_is_measured() {
    let mut failures = Vec::new();
    for arcs in [false, true] {
        for d in [0.005, 0.0127, 0.03, 0.1] {
            ring_cut(arcs, d, &mut failures);
        }
    }
    assert!(failures.is_empty(), "{failures:#?}");
}

/// Random design 20842083 itself: the ring joined with a cylinder clear of
/// it, `measure.below` by the plane the cut's first plane is (0.0127 below
/// the ring's pole), against the closed forms of both, within the bound of
/// the same part cut off and measured.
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
    let made = run(
        &mut s,
        "feature.planeCut",
        json!({"keep": true, "name": "C", "target": "N4", "planes": [
            {"offset": h, "plane": "zx", "side": "below"}]}),
    )
    .unwrap();
    assert_ne!(made["status"], "failed", "{made}");
    let [cut, bound, ..] = measured(&mut s, "C").unwrap();
    println!("below {got}, the cut {cut} (bound {bound:e}), closed form {want}");
    assert!(
        near(got, want, bound),
        "{got} against {want}, bound {bound:e}"
    );
    assert!(
        near(cut, want, bound),
        "{cut} against {want}, bound {bound:e}"
    );
}
