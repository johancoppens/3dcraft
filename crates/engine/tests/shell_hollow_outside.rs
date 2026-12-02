//! A shell whose hollow passes through itself outside the solid, through
//! the commands (2026-12-02; `docs/design/face-operations.md` › *Wrong
//! bodies the review found on main* › *A body taken from another solid*):
//! the review of candidate l's reduction of random design 20844886, a
//! cone of radius 2.5 and height 20 patterned three times about a point
//! of its rim (the seam's), so all three rims pass through it, shelled
//! open at the base. The hollow cannot keep the vertex where the three
//! cones and the base meet and places it beyond the moved open face, the
//! cone walls through that face there; the shell is the solid less the
//! hollow, and nothing beyond the solid is taken. Candidate l refused it
//! (*two faces that border each other would cross away from where they
//! meet*) at every thickness down to 1.4e-5 mm. It is built, and it is
//! the solid less the union of its cones each shrunk by the thickness
//! (made another way: the same axis and angle, the apex `t / sin α` nearer
//! the base, carried on past the base plane), in volume, area and faces.
//! At the design's scale, a thousandth of it and a thousand times it, and
//! turned (the cone's seam turned with it).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;

use common::checked::{body, built, deep, new_document, session};
use craft3d_engine::Session;
use craft3d_math::{Frame, Portable, Vec3};
use serde_json::json;

/// The cone's base centre, the point it is patterned about (on its rim,
/// 45 degrees round from its x axis, where its seam is), its radius and
/// height (the fuzzer's numbers).
const POSITION: [f64; 3] = [-2.5, -10.0, 2.5];
const POINT: [f64; 3] = [-0.7322330470336311, -8.232233047033631, 2.5];
const RADIUS: f64 = 2.5;
const HEIGHT: f64 = 20.0;
/// The base of the first cone, the three bases' one face.
const OPEN: &str = "F2:copy(0)/F1:face(1)";

/// A turn about the axis (1, 2, 3) by 0.7 radians, or none.
fn turn(v: [f64; 3], turned: bool) -> [f64; 3] {
    if !turned {
        return v;
    }
    let l = 14.0_f64.sqrt();
    let k = [1.0 / l, 2.0 / l, 3.0 / l];
    let (s, c) = (0.7_f64.psin(), 0.7_f64.pcos());
    let dot = k[0] * v[0] + k[1] * v[1] + k[2] * v[2];
    let cross = [
        k[1] * v[2] - k[2] * v[1],
        k[2] * v[0] - k[0] * v[2],
        k[0] * v[1] - k[1] * v[0],
    ];
    [
        v[0] * c + cross[0] * s + k[0] * dot * (1.0 - c),
        v[1] * c + cross[1] * s + k[1] * dot * (1.0 - c),
        v[2] * c + cross[2] * s + k[2] * dot * (1.0 - c),
    ]
}

/// A point of the design `k` times as large, turned or not.
fn at(p: [f64; 3], k: f64, turned: bool) -> [f64; 3] {
    turn([p[0] * k, p[1] * k, p[2] * k], turned)
}

/// The cone's `angle`: its seam at 45 degrees round from the world's x
/// axis, turned with the design (the angle about the turned axis from the
/// x axis of its frame, `Frame::from_z`'s, as the regeneration places a
/// primitive), so the seam's vertex lies at the point patterned about. (A
/// seam elsewhere leaves the three cones touching there in a point, which
/// the pattern's union refuses as zero thickness.)
fn seam(turned: bool) -> String {
    if !turned {
        return "45 deg".to_string();
    }
    let axis = turn([0.0, 0.0, 1.0], true);
    let upright = Frame::from_z(Vec3::ZERO, Vec3::new(axis[0], axis[1], axis[2])).unwrap();
    let half = 0.5_f64.sqrt();
    let d = turn([half, half, 0.0], true);
    let d = Vec3::new(d[0], d[1], d[2]);
    let mut degrees = d.dot(upright.y()).patan2(d.dot(upright.x())).to_degrees();
    if degrees < 0.0 {
        degrees += 360.0;
    }
    format!("{degrees} deg")
}

/// The three cones (`N1`, the pattern of `N0`), `k` times as large,
/// turned or not.
fn cones(s: &mut Session, k: f64, turned: bool) {
    new_document(s, k);
    let axis = turn([0.0, 0.0, 1.0], turned);
    built(
        s,
        "feature.cone",
        json!({"name": "N0", "radius": RADIUS * k, "height": HEIGHT * k,
               "position": at(POSITION, k, turned), "axis": axis, "angle": seam(turned)}),
    );
    built(
        s,
        "feature.pattern",
        json!({"name": "N1", "source": "N0", "count": 3, "angle": "360 deg / 3",
               "axis": axis, "point": at(POINT, k, turned)}),
    );
}

/// Volume, area and faces of the body `name`, valid.
fn measured(s: &mut Session, name: &str) -> (f64, f64, u64) {
    let found = body(s, name);
    assert_eq!(found["valid"], true, "{name}: {found}");
    (
        found["volume"].as_f64().unwrap(),
        found["area"].as_f64().unwrap(),
        found["faces"].as_u64().unwrap(),
    )
}

/// The three cones less the union of each shrunk by `t` (of the design as
/// it is; scaled with it), each carried on to a base of its own below the
/// base plane (by `t + 0.5 + 0.1 i`): volume, area and faces.
fn made_another_way(k: f64, turned: bool, t: f64) -> (f64, f64, u64) {
    let mut s = session();
    cones(&mut s, k, turned);
    let axis = turn([0.0, 0.0, 1.0], turned);
    let tan = RADIUS / HEIGHT;
    let sin = RADIUS / (RADIUS * RADIUS + HEIGHT * HEIGHT).sqrt();
    let apex = POSITION[2] + HEIGHT - t / sin;
    let (dx, dy) = (POSITION[0] - POINT[0], POSITION[1] - POINT[1]);
    for i in 0..3_u32 {
        let by = f64::from(i) * std::f64::consts::TAU / 3.0;
        let (sn, cs) = (by.psin(), by.pcos());
        let base = POSITION[2] - (t + 0.5 + 0.1 * f64::from(i));
        let centre = [
            POINT[0] + cs * dx - sn * dy,
            POINT[1] + sn * dx + cs * dy,
            base,
        ];
        let height = apex - base;
        built(
            &mut s,
            "feature.cone",
            json!({"name": format!("S{i}"), "radius": height * tan * k, "height": height * k,
                   "position": at(centre, k, turned), "axis": axis}),
        );
    }
    built(
        &mut s,
        "feature.boolean",
        json!({"name": "U1", "op": "union", "target": "S0", "tool": "S1"}),
    );
    built(
        &mut s,
        "feature.boolean",
        json!({"name": "U2", "op": "union", "target": "U1", "tool": "S2"}),
    );
    built(
        &mut s,
        "feature.boolean",
        json!({"name": "D", "op": "subtract", "target": "N1", "tool": "U2"}),
    );
    measured(&mut s, "D")
}

#[test]
fn cones_meeting_in_a_point_shelled_open_are_the_solid_less_the_shrunk_cones() {
    for (k, turned) in [(1.0, false), (1.0, true), (1e-3, false), (1e3, false)] {
        for t in [0.3125, 0.05] {
            let mut s = session();
            cones(&mut s, k, turned);
            built(
                &mut s,
                "feature.shell",
                json!({"name": "N6", "source": "N1", "thickness": t * k, "open": [OPEN]}),
            );
            let (volume, area, faces) = measured(&mut s, "N6");
            deep(&mut s);
            let (want, want_area, want_faces) = made_another_way(k, turned, t);
            println!(
                "k {k} turned {turned}, {t}: volume {volume:.15e} against {want:.15e}, \
                 area {area:.15e} against {want_area:.15e}, faces {faces} and {want_faces}"
            );
            assert!(
                (volume - want).abs() <= 1e-7 * want,
                "k {k} turned {turned}, {t}: volume {volume} against {want}"
            );
            assert!(
                (area - want_area).abs() <= 1e-7 * want_area,
                "k {k} turned {turned}, {t}: area {area} against {want_area}"
            );
            assert_eq!(faces, want_faces, "k {k} turned {turned}, {t}");
        }
    }
}
