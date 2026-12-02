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
//!
//! At the design's scale, a thousandth of it and a thousand times it, on
//! the world's frame and turned a quarter about x (the cones along −y),
//! which turns every coordinate exactly. Turned by 0.7 radians about
//! (1, 2, 3) the three cones themselves are not built, on `main` too: the
//! material thins to nothing at the point their rims pass through, between
//! the air above it and the air below the base, and the pattern's union
//! refuses that as two parts that touch, where on these two frames it
//! builds one part (probe 46890580871; the boolean's, owed:
//! `face-operations.md` › *A body taken from another solid* › *Owed*).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;

use common::checked::{body, new_document, run, session};
use craft3d_engine::Session;
use craft3d_math::Portable;
use serde_json::{Value, json};

/// The cone's base centre, the point it is patterned about (on its rim,
/// 45 degrees round from its x axis, where its seam is), its radius and
/// height (the fuzzer's numbers).
const POSITION: [f64; 3] = [-2.5, -10.0, 2.5];
const POINT: [f64; 3] = [-0.7322330470336311, -8.232233047033631, 2.5];
const RADIUS: f64 = 2.5;
const HEIGHT: f64 = 20.0;
/// The base of the first cone, the three bases' one face.
const OPEN: &str = "F2:copy(0)/F1:face(1)";

/// A quarter turn about x, (x, y, z) to (x, −z, y), or none. The cone's
/// frame turns with it exactly (`Frame::from_z` of (0, −1, 0) has the x
/// axis (1, 0, 0) and the y axis (0, 0, 1)), so its seam stays at 45
/// degrees.
fn turn(v: [f64; 3], turned: bool) -> [f64; 3] {
    if turned { [v[0], -v[2], v[1]] } else { v }
}

/// A point of the design `k` times as large, turned or not.
fn at(p: [f64; 3], k: f64, turned: bool) -> [f64; 3] {
    turn([p[0] * k, p[1] * k, p[2] * k], turned)
}

/// What is wrong with the command's result, or nothing where its feature
/// is built.
fn not_built(s: &mut Session, id: &str, params: Value) -> Option<String> {
    let result = run(s, id, params.clone());
    (result["status"] != "ok").then(|| format!("{id} {params}: {result}"))
}

/// The three cones (`N1`, the pattern of `N0`), `k` times as large,
/// turned or not.
fn cones(s: &mut Session, k: f64, turned: bool) -> Option<String> {
    new_document(s, k);
    let axis = turn([0.0, 0.0, 1.0], turned);
    not_built(
        s,
        "feature.cone",
        json!({"name": "N0", "radius": RADIUS * k, "height": HEIGHT * k,
               "position": at(POSITION, k, turned), "axis": axis, "angle": "45 deg"}),
    )
    .or_else(|| {
        not_built(
            s,
            "feature.pattern",
            json!({"name": "N1", "source": "N0", "count": 3, "angle": "360 deg / 3",
                   "axis": axis, "point": at(POINT, k, turned)}),
        )
    })
}

/// Volume, area and faces of the body `name`, or why there is none.
fn measured(s: &mut Session, name: &str) -> Result<(f64, f64, u64), String> {
    let found = body(s, name);
    if found["valid"] != true {
        return Err(format!("{name} not valid: {found}"));
    }
    Ok((
        found["volume"].as_f64().unwrap(),
        found["area"].as_f64().unwrap(),
        found["faces"].as_u64().unwrap(),
    ))
}

/// The three cones less the union of each shrunk by `t` (of the design as
/// it is; scaled with it), each carried on to a base of its own below the
/// base plane (by `t + 0.5 + 0.1 i`): volume, area and faces.
fn made_another_way(k: f64, turned: bool, t: f64) -> Result<(f64, f64, u64), String> {
    let mut s = session();
    if let Some(wrong) = cones(&mut s, k, turned) {
        return Err(wrong);
    }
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
        if let Some(wrong) = not_built(
            &mut s,
            "feature.cone",
            json!({"name": format!("S{i}"), "radius": height * tan * k, "height": height * k,
                   "position": at(centre, k, turned), "axis": axis}),
        ) {
            return Err(wrong);
        }
    }
    for (name, target, tool, op) in [
        ("U1", "S0", "S1", "union"),
        ("U2", "U1", "S2", "union"),
        ("D", "N1", "U2", "subtract"),
    ] {
        if let Some(wrong) = not_built(
            &mut s,
            "feature.boolean",
            json!({"name": name, "op": op, "target": target, "tool": tool}),
        ) {
            return Err(wrong);
        }
    }
    measured(&mut s, "D")
}

/// What is wrong with the shell of thickness `t` (of the design as it is)
/// at scale `k`, turned or not, or nothing.
fn shell_wrong(k: f64, turned: bool, t: f64) -> Option<String> {
    let mut s = session();
    if let Some(wrong) = cones(&mut s, k, turned) {
        return Some(format!("the cones: {wrong}"));
    }
    if let Some(wrong) = not_built(
        &mut s,
        "feature.shell",
        json!({"name": "N6", "source": "N1", "thickness": t * k, "open": [OPEN]}),
    ) {
        return Some(wrong);
    }
    let (volume, area, faces) = match measured(&mut s, "N6") {
        Ok(found) => found,
        Err(wrong) => return Some(wrong),
    };
    let check = run(&mut s, "document.check", json!({"deep": true}));
    if check["ok"] != true {
        return Some(format!("the deep check: {check}"));
    }
    let (want, want_area, want_faces) = match made_another_way(k, turned, t) {
        Ok(found) => found,
        Err(wrong) => return Some(format!("made another way: {wrong}")),
    };
    println!(
        "k {k} turned {turned}, {t}: volume {volume:.15e} against {want:.15e}, \
         area {area:.15e} against {want_area:.15e}, faces {faces} and {want_faces}"
    );
    let off = |a: f64, b: f64| (a - b).abs() > 1e-7 * b.abs();
    (off(volume, want) || off(area, want_area) || faces != want_faces).then(|| {
        format!(
            "volume {volume} against {want}, area {area} against {want_area}, \
             faces {faces} against {want_faces}"
        )
    })
}

#[test]
fn cones_meeting_in_a_point_shelled_open_are_the_solid_less_the_shrunk_cones() {
    let mut wrong = Vec::new();
    for k in [1.0, 1e-3, 1e3] {
        for turned in [false, true] {
            for t in [0.3125, 0.05] {
                if let Some(what) = shell_wrong(k, turned, t) {
                    println!("k {k} turned {turned}, {t}: {what}");
                    wrong.push(format!("k {k} turned {turned}, {t}: {what}"));
                }
            }
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}
