//! A chamfer by a distance and an angle along a freeform edge, through the
//! commands: the rim of a spline wall's top, at three scales, against the
//! volume worked out by hand, checked deep; an angle the faces leave no
//! room for refused with the parameter and the reason.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_math::Portable;
mod common;

use common::checked::{body, built, failed, names_of, new_document, run, session};
use serde_json::json;

/// The volume a chamfer of the hump's rim on its top takes, `a` along the
/// top and `b` down the wall, at scale 1. The spline is one cubic Bézier
/// piece, `x(t) = 3t(1−t)² + 9t²(1−t) + 4t³`, `y(t) = 6t(1−t)`: the point
/// `s` in from it along its normal (into the hump) loses `b (1 − s / a)`
/// of height (the top square to the wall all along, the section the right
/// triangle with legs `a` and `b`), over the strip along the spline (area
/// element `|c'| (1 − κ s)`) where it is still above the base line; by
/// Simpson's rule along the spline and in closed form across it.
fn rim_volume(a: f64, b: f64) -> f64 {
    let column = |t: f64| {
        let y = 6.0 * t * (1.0 - t);
        let dx = 3.0 + 6.0 * t - 6.0 * t * t;
        let dy = 6.0 - 12.0 * t;
        let (ddx, ddy) = (6.0 - 12.0 * t, -12.0);
        let speed = dx.phypot(dy);
        let ny = -dx / speed;
        let kappa = (dy * ddx - dx * ddy) / speed.ppowi(3);
        let m = if ny < 0.0 { (y / -ny).min(a) } else { a };
        speed * b * (m - m * m / (2.0 * a) - kappa * (m * m / 2.0 - m.ppowi(3) / (3.0 * a)))
    };
    let n = 20_000;
    let h = 1.0 / f64::from(n);
    let inner: f64 = (1..n)
        .map(|i| f64::from(if i % 2 == 1 { 4 } else { 2 }) * column(f64::from(i) * h))
        .sum();
    (column(0.0) + inner + column(1.0)) * h / 3.0
}

/// The hump of `crates/engine/tests/chamfer.rs` (a spline arch closed by
/// a line, extruded 2), its top's rim along the spline chamfered by 0.2 at
/// 30° and at 60°, measured from the top and from the wall: the volume is
/// that of the right triangle with legs `0.2` and `0.2 tan α` along the
/// spline, the leg along the first face the distance; the document checks
/// deep. An angle of 90°, which leaves nothing of half a turn by the right
/// angle between top and wall, fails with the edge and the reason.
#[test]
fn the_rim_of_a_spline_wall_chamfered_by_a_distance_and_an_angle() {
    let d = 0.2;
    for k in [1e-3, 1.0, 1e3] {
        let mut s = session();
        new_document(&mut s, k);
        run(&mut s, "sketch.create", json!({"name": "Outline"}));
        run(
            &mut s,
            "sketch.spline",
            json!({"sketch": "Outline", "control": [[0.0, 0.0], [k, 2.0 * k], [3.0 * k, 2.0 * k], [4.0 * k, 0.0]], "degree": 3}),
        );
        run(
            &mut s,
            "sketch.line",
            json!({"sketch": "Outline", "from": "e4", "to": "e1"}),
        );
        built(
            &mut s,
            "feature.extrude",
            json!({"sketch": "Outline", "distance": 2.0 * k, "name": "Hump"}),
        );
        let hump = body(&mut s, "Hump");
        let before = hump["volume"].as_f64().unwrap();
        let names = names_of(&hump);
        let wall = names.iter().find(|n| n.contains("side(e5)")).unwrap();
        let top = names.iter().find(|n| n.contains("endCap")).unwrap();
        for degrees in [30.0_f64, 60.0] {
            let other = d * (degrees * std::f64::consts::PI / 180.0).ptan();
            for (first, second, along_top, down_wall) in
                [(top, wall, d, other), (wall, top, other, d)]
            {
                built(
                    &mut s,
                    "feature.chamfer",
                    json!({"edges": [[first, second]], "distance": d * k, "angle": format!("{degrees} deg"), "name": "Bevel"}),
                );
                let after = body(&mut s, "Bevel")["volume"].as_f64().unwrap();
                let taken = rim_volume(along_top, down_wall) * k * k * k;
                // The face within a quarter of the tolerance of the exact
                // one: the volume within the tolerance times its area (the
                // spline's length, under 6, by the section's width).
                let bound = 1e-6 * k * 6.0 * k * along_top.phypot(down_wall) * k;
                assert!(
                    ((before - after) - taken).abs() <= bound,
                    "{degrees}° from {first} at {k}: took {} instead of {taken}",
                    before - after
                );
                if degrees > 45.0 && first == wall {
                    let check = run(&mut s, "document.check", json!({"deep": true}));
                    assert_eq!(check["ok"], true, "{check}");
                }
                run(&mut s, "feature.delete", json!({"feature": "Bevel"}));
            }
        }
        let reason = failed(
            &mut s,
            "feature.chamfer",
            json!({"edges": [[top, wall]], "distance": d * k, "angle": "90 deg", "name": "Bevel"}),
        );
        assert!(reason.starts_with("edges.0"), "{reason}");
        assert!(
            reason.contains(
                "the angle has to be more than zero and less than what is left of half a turn by the angle between the faces"
            ),
            "{reason}"
        );
    }
}
