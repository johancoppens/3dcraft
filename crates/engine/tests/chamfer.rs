//! Chamfers through the commands (M9, the first blend): every body is
//! measured against a closed form worked out by hand, at three scales, and
//! checked deep; the references follow upstream edits and fail by name;
//! the faces a chamfer makes carry names later features build on; a saved
//! document reopens to the same bodies; and what is not built, or does not
//! fit, is refused with the edge, the face and the reason.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_math::Portable;
mod blend_common;
mod common;

use blend_common::*;
use common::checked::{
    assert_solid, body, built, failed, feature, inspect, names_of, new_document, refused, run,
    session,
};
use craft3d_engine::{Access, Session, Workspace};
use serde_json::{Value, json};
use std::f64::consts::PI;
use std::path::PathBuf;

fn workdir(name: &str) -> PathBuf {
    common::workdir("chamfer", name)
}

// ------------------------------------------------------------- one distance

#[test]
fn one_edge_of_a_block_loses_a_prism() {
    for k in SCALES {
        let mut s = session();
        new_document(&mut s, k);
        block(&mut s, k);
        let d = 0.5;
        built(
            &mut s,
            "feature.chamfer",
            json!({"edges": [[TOP, FRONT]], "distance": d * k, "name": "Bevel"}),
        );
        // The top and the front lose a strip of d by 4 each, the two ends
        // a triangle each, and the new face is d * sqrt(2) wide.
        let area = 52.0 - 2.0 * d * 4.0 - d * d + 2.0_f64.sqrt() * d * 4.0;
        let solid = assert_solid(&mut s, "Bevel", 24.0 - d * d / 2.0 * 4.0, Some(area), k);
        assert_eq!(
            (&solid["faces"], &solid["edges"], &solid["vertices"]),
            (&json!(7), &json!(15), &json!(10))
        );
        let mut names = names_of(&solid);
        names.sort();
        assert_eq!(
            names,
            [
                "F2:chamfer(0)",
                "F2:copy(0)/F1:face(0)",
                "F2:copy(0)/F1:face(1)",
                "F2:copy(0)/F1:face(2)",
                "F2:copy(0)/F1:face(3)",
                "F2:copy(0)/F1:face(4)",
                "F2:copy(0)/F1:face(5)",
            ]
        );
        // The block's body went into the chamfer.
        assert_eq!(feature(&mut s, "Base")["bodyUsedBy"], "F2");
        // Every edge and vertex has a name of its own, and those the block
        // had answer to the name they had there.
        let listed = run(&mut s, "document.edges", json!({"feature": "Bevel"}));
        for key in ["edges", "vertices"] {
            let mut names: Vec<&str> = listed[key]
                .as_array()
                .unwrap()
                .iter()
                .map(|e| e["name"].as_str().unwrap())
                .collect();
            let count = names.len();
            names.sort_unstable();
            names.dedup();
            assert_eq!(names.len(), count, "{key}: {listed}");
        }
        let kept = listed["edges"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|e| {
                e["aliases"]
                    .as_array()
                    .is_some_and(|a| a.iter().any(|n| n.as_str().unwrap().contains("F1:edge(")))
            })
            .count();
        assert_eq!(kept, 11, "{listed}");
    }
}

#[test]
fn all_twelve_edges_of_a_block_with_their_eight_corners() {
    for k in SCALES {
        let mut s = session();
        new_document(&mut s, k);
        block(&mut s, k);
        let d = 0.25;
        let pairs = [
            (TOP, FRONT),
            (TOP, BACK),
            (TOP, LEFT),
            (TOP, RIGHT),
            (BOTTOM, FRONT),
            (BOTTOM, BACK),
            (BOTTOM, LEFT),
            (BOTTOM, RIGHT),
            (FRONT, LEFT),
            (FRONT, RIGHT),
            (BACK, LEFT),
            (BACK, RIGHT),
        ];
        let edges: Vec<Value> = pairs.iter().map(|(a, b)| json!([a, b])).collect();
        built(
            &mut s,
            "feature.chamfer",
            json!({"edges": edges, "distance": d * k, "name": "Bevel"}),
        );
        // Twelve prisms, less what two share at each of 24 meetings, plus
        // what three share at each of 8 corners, less the tip each corner
        // face takes off: d^3 (1/3 * 3 - 1/4 + 1/12) per corner.
        let (l, w, h) = (4.0, 3.0, 2.0);
        let volume = l * w * h - 2.0 * d * d * (l + w + h) + 16.0 * d * d * d / 3.0;
        let (a, b, c) = (l - 2.0 * d, w - 2.0 * d, h - 2.0 * d);
        let area = 2.0 * (a * b + a * c + b * c)
            + 4.0 * 2.0_f64.sqrt() * d * (a + b + c)
            + 8.0 * 3.0_f64.sqrt() / 2.0 * d * d;
        let solid = assert_solid(&mut s, "Bevel", volume, Some(area), k);
        assert_eq!(
            (&solid["faces"], &solid["edges"], &solid["vertices"]),
            (&json!(26), &json!(48), &json!(24))
        );
        let names = names_of(&solid);
        let count = |part: &str| names.iter().filter(|n| n.contains(part)).count();
        assert_eq!(count(":chamfer("), 12);
        assert_eq!(count(":chamferCorner("), 8);
        assert_eq!(count(":copy(0)/"), 6);
        // The corner where the first, third and ninth edge meet.
        assert!(
            names.contains(&"F2:chamferCorner(0,2,8)".to_string()),
            "{names:?}"
        );
    }
}

// ----------------------------------------- two distances, distance and angle

/// The vertices `datum.references` lists for `feature`.
fn vertices(session: &mut Session, feature: &str) -> Vec<[f64; 3]> {
    let listed = run(session, "datum.references", json!({"feature": feature}));
    listed["vertices"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| point(&v["at"]))
        .collect()
}

#[track_caller]
fn assert_has_vertex(found: &[[f64; 3]], at: [f64; 3], k: f64) {
    let near = found
        .iter()
        .any(|p| (0..3).all(|i| (p[i] - at[i] * k).abs() <= 1e-9 * k));
    assert!(near, "no vertex at {at:?} (times {k}) among {found:?}");
}

#[test]
fn the_first_distance_is_along_the_first_face_of_the_pair() {
    for k in SCALES {
        let (d1, d2) = (0.9, 0.3);
        for (pair, on_top, on_front) in [([TOP, FRONT], d1, d2), ([FRONT, TOP], d2, d1)] {
            let mut s = session();
            new_document(&mut s, k);
            block(&mut s, k);
            built(
                &mut s,
                "feature.chamfer",
                json!({"edges": [pair], "distance": d1 * k, "second": d2 * k, "name": "Bevel"}),
            );
            let area = 52.0 - (d1 + d2) * 4.0 - d1 * d2 + d1.phypot(d2) * 4.0;
            assert_solid(&mut s, "Bevel", 24.0 - d1 * d2 / 2.0 * 4.0, Some(area), k);
            // The cut line on the top is `on_top` from the edge y = 0, the
            // one on the front `on_front` below the top.
            let found = vertices(&mut s, "Bevel");
            assert_has_vertex(&found, [0.0, on_top, 2.0], k);
            assert_has_vertex(&found, [4.0, 0.0, 2.0 - on_front], k);
        }
        // A distance and an angle: 30 degrees between the top and the new
        // face, so the front is cut d1 tan(30 deg) down.
        let mut s = session();
        new_document(&mut s, k);
        block(&mut s, k);
        built(
            &mut s,
            "feature.chamfer",
            json!({"edges": [[TOP, FRONT]], "distance": d1 * k, "angle": "30 deg", "name": "Bevel"}),
        );
        let down = d1 * (PI / 6.0).ptan();
        assert_solid(&mut s, "Bevel", 24.0 - d1 * down / 2.0 * 4.0, None, k);
        let found = vertices(&mut s, "Bevel");
        assert_has_vertex(&found, [0.0, d1, 2.0], k);
        assert_has_vertex(&found, [4.0, 0.0, 2.0 - down], k);
        // The same pair the other way round: 30 degrees with the front.
        built(
            &mut s,
            "feature.edit",
            json!({"feature": "Bevel", "edges": [[FRONT, TOP]]}),
        );
        let found = vertices(&mut s, "Bevel");
        assert_has_vertex(&found, [0.0, down, 2.0], k);
        assert_has_vertex(&found, [4.0, 0.0, 2.0 - d1], k);
    }
}

// ------------------------------------------------------------ circular edges

/// The volume a triangle in the half-plane (r, z) sweeps in a full turn
/// about the axis (Pappus).
fn ring(corners: [[f64; 2]; 3]) -> f64 {
    let [a, b, c] = corners;
    let area = 0.5 * ((b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])).abs();
    2.0 * PI * (a[0] + b[0] + c[0]) / 3.0 * area
}

#[test]
fn the_rim_of_a_rod_becomes_a_cone() {
    for k in SCALES {
        let mut s = session();
        new_document(&mut s, k);
        let (r, h) = (1.0, 3.0);
        built(
            &mut s,
            "feature.cylinder",
            json!({"name": "Rod", "radius": r * k, "height": h * k}),
        );
        // A cylinder's faces: 0 the wall, 1 the bottom, 2 the top.
        let (d1, d2) = (0.4, 0.25);
        built(
            &mut s,
            "feature.chamfer",
            json!({"edges": [["F1:face(2)", "F1:face(0)"]], "distance": d1 * k, "second": d2 * k, "name": "Bevel"}),
        );
        // What is left is the rod less a ring; the cone between radius r
        // and r - d1 has the slant hypot(d1, d2).
        let removed = ring([[r, h], [r - d1, h], [r, h - d2]]);
        let area = PI * r * r
            + 2.0 * PI * r * (h - d2)
            + PI * (r - d1) * (r - d1)
            + PI * (2.0 * r - d1) * d1.phypot(d2);
        let solid = assert_solid(&mut s, "Bevel", PI * r * r * h - removed, Some(area), k);
        assert_eq!(solid["faces"], 4);
        // Both ends, one distance: the frustum closed form at each.
        built(
            &mut s,
            "feature.edit",
            json!({"feature": "Bevel", "distance": d2 * k,
                   "edges": [["F1:face(2)", "F1:face(0)"], ["F1:face(1)", "F1:face(0)"]]}),
        );
        let removed = 2.0 * PI * d2 * d2 * (r - d2 / 3.0);
        assert_solid(&mut s, "Bevel", PI * r * r * h - removed, None, k);
    }
}

#[test]
fn the_mouth_of_a_hole_loses_material_and_inside_rims_gain_it() {
    for k in SCALES {
        let mut s = session();
        new_document(&mut s, k);
        drilled_plate(&mut s, k);
        let (r, d) = (0.5, 0.2);
        let plain = 48.0 - PI * r * r * 2.0 - PI * r * r * 1.0 + PI * r * r * 1.0;
        assert_solid(&mut s, "Part", plain, None, k);
        // The rims, as document.edges lists them: closed circles.
        let rim = |s: &mut Session, x: f64, z: f64| {
            edge_between(s, "Part", k, [x + r, 1.5, z], [x + r, 1.5, z])
        };
        let mouth = rim(&mut s, 1.5, 2.0);
        let blind_mouth = rim(&mut s, 4.0, 2.0);
        let floor = rim(&mut s, 4.0, 1.0);
        let foot = rim(&mut s, 6.5, 2.0);
        let crown = rim(&mut s, 6.5, 3.0);
        built(
            &mut s,
            "feature.chamfer",
            json!({"edges": [mouth], "distance": d * k, "name": "Bevel"}),
        );
        // The mouth of a hole is an outside edge of the plate: the ring
        // outside the hole's wall goes.
        let outside = ring([[r, 2.0], [r + d, 2.0], [r, 2.0 - d]]);
        let inside = ring([[r, 1.0], [r - d, 1.0], [r, 1.0 + d]]);
        assert_solid(&mut s, "Bevel", plain - outside, None, k);
        // All five at once: two mouths and the crown lose, the floor of
        // the blind hole and the foot of the boss are inside corners and
        // gain.
        built(
            &mut s,
            "feature.edit",
            json!({"feature": "Bevel", "edges": [mouth, blind_mouth, floor, foot, crown]}),
        );
        let crown_ring = ring([[r, 3.0], [r - d, 3.0], [r, 3.0 - d]]);
        let foot_ring = ring([[r, 2.0], [r + d, 2.0], [r, 2.0 + d]]);
        let volume = plain - 2.0 * outside - crown_ring + inside + foot_ring;
        let solid = assert_solid(&mut s, "Bevel", volume, None, k);
        let names = names_of(&solid);
        for index in 0..5 {
            assert!(names.contains(&format!("F8:chamfer({index})")), "{names:?}");
        }
    }
}

// ------------------------------------------------------------ inside corners

#[test]
fn the_inside_corner_of_an_l_gains_a_prism() {
    for k in SCALES {
        let mut s = session();
        new_document(&mut s, k);
        ell(&mut s, k);
        let d = 0.4;
        let inner = edge_between(&mut s, "Ell", k, [1.5, 1.5, 0.0], [1.5, 1.5, 2.0]);
        let ledge = edge_between(&mut s, "Ell", k, [1.5, 1.5, 2.0], [1.5, 3.0, 2.0]);
        let outer = edge_between(&mut s, "Ell", k, [0.0, 0.0, 0.0], [0.0, 0.0, 2.0]);
        built(
            &mut s,
            "feature.chamfer",
            json!({"edges": [inner], "distance": d * k, "name": "Web"}),
        );
        let area = 2.0 * 8.25 + 14.0 * 2.0 - 2.0 * d * 2.0 + d * d + 2.0_f64.sqrt() * d * 2.0;
        let solid = assert_solid(&mut s, "Web", 16.5 + d * d / 2.0 * 2.0, Some(area), k);
        assert_eq!(solid["faces"], 9);
        // An outside edge that ends in the inside corner: it stops against
        // the wall across it, which grows by a triangle and stays one
        // face.
        built(
            &mut s,
            "feature.edit",
            json!({"feature": "Web", "edges": [ledge]}),
        );
        let solid = assert_solid(&mut s, "Web", 16.5 - d * d / 2.0 * 1.5, None, k);
        assert_eq!(solid["faces"], 9);
        // The inside corner and an outside corner at once.
        built(
            &mut s,
            "feature.edit",
            json!({"feature": "Web", "edges": [inner, outer]}),
        );
        assert_solid(&mut s, "Web", 16.5 + d * d - d * d, None, k);
        // The inside corner and the ledge that ends in it, one gaining and
        // one losing at the same vertex: not built, and refused rather
        // than made into something with a stray face.
        let reason = failed(
            &mut s,
            "feature.edit",
            json!({"feature": "Web", "edges": [inner, ledge]}),
        );
        assert!(reason.starts_with("edges.1 (between "), "{reason}");
        assert!(reason.contains("does not end cleanly"), "{reason}");
    }
}

// ------------------------------------------------------------------- chains

#[test]
fn a_chain_of_lines_and_arcs_is_picked_by_one_of_its_edges() {
    for k in SCALES {
        let mut s = session();
        new_document(&mut s, k);
        slot(&mut s, k);
        let whole = (6.0 + PI) * 2.0;
        assert_solid(&mut s, "Slot", whole, None, k);
        // One straight edge of the top rim, the top face first.
        let pair = edge_between(&mut s, "Slot", k, [0.0, -1.0, 2.0], [3.0, -1.0, 2.0]);
        let names: Vec<&str> = pair
            .as_array()
            .unwrap()
            .iter()
            .map(|n| n.as_str().unwrap())
            .collect();
        let top = names.iter().find(|n| n.contains("endCap")).unwrap();
        let wall = names.iter().find(|n| n.contains("side")).unwrap();
        let (d1, d2) = (0.3, 0.2);
        built(
            &mut s,
            "feature.chamfer",
            json!({"edges": [[top, wall]], "distance": d1 * k, "second": d2 * k, "chain": true, "name": "Rim"}),
        );
        // Two prisms 3 long and a ring in two halves.
        let removed =
            2.0 * 3.0 * d1 * d2 / 2.0 + ring([[1.0, 2.0], [1.0 - d1, 2.0], [1.0, 2.0 - d2]]);
        let solid = assert_solid(&mut s, "Rim", whole - removed, None, k);
        assert_eq!(solid["faces"], 10);
        let names = names_of(&solid);
        for index in 0..4 {
            assert!(
                names.contains(&format!("F3:chamfer(0,{index})")),
                "{names:?}"
            );
        }
        // Without the chain the one edge would stop in the middle of the
        // rim: refused, with the way out.
        let reason = failed(
            &mut s,
            "feature.edit",
            json!({"feature": "Rim", "chain": false}),
        );
        assert!(reason.starts_with("edges.0 (between "), "{reason}");
        // The straight edge goes on into the rim's arcs at both its ends,
        // and the refusal names them (since 2026-12-08; until then "the
        // chamfer does not end cleanly: at one end of the edge it would
        // stop in a face of its own, because …", the tools' words for
        // several causes, of which this was one: an expectation changed,
        // the words).
        assert!(
            reason.contains(
                "): the chamfer cannot stop where this edge goes on smoothly into the edges "
            ),
            "{reason}"
        );
        assert!(
            reason.ends_with(
                ", which are not selected: chamfer the edges it continues in as well (chain selects them), or leave this one out"
            ),
            "{reason}"
        );
        // Each is named, by its own name and by its two faces, the top
        // first: the face the first distance goes on along. Selecting
        // what a refusal names, with that face, refusal by refusal, ends
        // in the chamfer the chain gives.
        assert_eq!(named_edges(&reason).len(), 2, "{reason}");
        let mut edges = vec![json!([top, wall])];
        let mut reason = reason;
        let mut rounds = 0;
        loop {
            rounds += 1;
            assert!(rounds <= 4, "{reason}");
            let named = named_edges(&reason);
            assert!(!named.is_empty(), "{reason}");
            for (own, faces) in named {
                assert_eq!(faces[0], *top, "{reason}");
                edges.push(match own {
                    Some(edge) => json!([edge, faces[0]]),
                    None => json!(faces),
                });
            }
            let result = run(
                &mut s,
                "feature.edit",
                json!({"feature": "Rim", "chain": false, "edges": edges}),
            );
            if result["status"] == "ok" {
                break;
            }
            reason = result["error"].as_str().unwrap().to_string();
            assert!(
                reason.contains("cannot stop where this edge goes on smoothly into the edge"),
                "{reason}"
            );
        }
        assert_eq!(edges.len(), 4, "{edges:?}");
        assert_solid(&mut s, "Rim", whole - removed, None, k);
    }
}

// ----------------------------------------------------------- what is refused

/// What fits is said as a person reads it: worked out across a rounded
/// corner it came out as 0.7999999999999987 mm (seen 2026-11-04 on a
/// plate made thinner than its chamfer), now 0.8 mm.
#[test]
fn what_fits_is_said_without_rounding_noise() {
    let mut s = session();
    run(&mut s, "file.new", json!({"units": "mm"}));
    run(&mut s, "feature.block", json!({"size": [140, 60, 0.8]}));
    run(
        &mut s,
        "feature.fillet",
        json!({"edges": [["F1:face(2)", "F1:face(4)"]], "radius": 5}),
    );
    let reason = failed(
        &mut s,
        "feature.chamfer",
        json!({"edges": [["F1:face(1)", "F1:face(2)"]], "distance": 1, "chain": true}),
    );
    // What the builds showed (since 2026-11-25; until then "the largest
    // distance that fits there is below 0.8 mm").
    assert!(
        reason.contains("the 1 mm asked does not fit along the face")
            && reason.contains(", nor the distances tried from 0.8 mm up to it")
            && reason.ends_with("; the largest found to fit is just below 0.8 mm"),
        "{reason}"
    );
}

#[test]
fn a_distance_too_large_names_the_edge_the_face_and_what_fits() {
    for k in SCALES {
        let mut s = session();
        new_document(&mut s, k);
        block(&mut s, k);
        // The top is 3 deep from its front edge; the front 2 high.
        let reason = failed(
            &mut s,
            "feature.chamfer",
            json!({"edges": [[TOP, FRONT]], "distance": 2.5 * k, "name": "Bevel"}),
        );
        assert!(
            reason.starts_with(
                "size.distance: too large for edges.0 (between F1:face(1) and F1:face(2))"
            ),
            "{reason}"
        );
        // What the builds showed: until 2026-11-25 "the cut line … leaves
        // that face; the largest distance that fits there is below 2 mm",
        // more than the builds show.
        assert!(
            reason.contains(&format!(
                " asked does not fit along the face F1:face(2), nor the distances tried from {} mm up to it",
                2.0 * k
            )),
            "{reason}"
        );
        assert!(
            reason.ends_with(&format!(
                "; the largest found to fit is just below {} mm",
                2.0 * k
            )),
            "{reason}"
        );
        assert_eq!(inspect(&mut s)["bodies"].as_array().unwrap().len(), 1);
        // The second distance is the one that does not fit.
        let reason = failed(
            &mut s,
            "feature.edit",
            json!({"feature": "Bevel", "distance": 0.5 * k, "second": 2.5 * k}),
        );
        assert!(
            reason.starts_with("size.second: too large for edges.0"),
            "{reason}"
        );
        // Two chamfers that would meet in the middle of the top: of one
        // size they fit up to half its depth each (until 2026-10-15 the
        // hint held the other at 1.6 and said 1.4).
        let reason = failed(
            &mut s,
            "feature.edit",
            json!({"feature": "Bevel", "distance": 1.6 * k, "second": 0.5 * k,
                   "edges": [[TOP, FRONT], [TOP, BACK]]}),
        );
        assert!(reason.contains("too large for edges."), "{reason}");
        assert!(reason.contains("the face F1:face(1)"), "{reason}");
        assert!(
            reason.contains(&format!("below {} mm", 1.5 * k)),
            "{reason}"
        );
        // A size that fits repairs it.
        built(
            &mut s,
            "feature.edit",
            json!({"feature": "Bevel", "distance": 1.0 * k, "second": 0.5 * k}),
        );
        assert_solid(&mut s, "Bevel", 24.0 - 2.0 * 0.5 * 4.0 / 2.0, None, k);
    }
}

/// The rim of a pocket that ends in a ramp (`ramp_pocket`: 10 long, the
/// wall below it 3 high), chamfered by distances from 0.25 to three times
/// the rim's length. Below 3 the chamfer is built, and it is the closed
/// form: across the rim the triangle `u + w ≤ d` (u along the top, w down
/// the wall) is taken from the square end at y = 5 to the ramp's plane,
/// which it meets at y = 15 − u − w, so `10 d²/2 − d³/3` goes (10 times
/// the triangle's area less the integral of u + w over it). At 3 the cut
/// line on the wall is its foot, the wall is used up exactly, and that is
/// built too: until 2026-12-14 it was refused as just too large, with a
/// distance just below it that fits (an expectation changed: the body
/// exists, and it is the closed form). Past 3 (two tolerances on) it is
/// too large, with 3 as the largest that fits, at every distance
/// tried: also from 10 on, the rim's length, from which the ramp's plane
/// leaves nothing of the tool's chamfer face. There the chamfer failed
/// with a bug's words, "the chamfer lost track of an entity", until
/// 2026-11-21 (the random designs' seeds 109228 and 117254:
/// `a_chamfer_never_loses_track_of_an_entity`).
#[test]
fn a_chamfer_that_ends_in_a_slanted_plane_is_built_or_too_large_at_every_distance() {
    for k in SCALES {
        let mut s = session();
        new_document(&mut s, k);
        let rim = ramp_pocket(&mut s, k);
        let (top, wall) = (rim[0].as_str().unwrap(), rim[1].as_str().unwrap());
        built(
            &mut s,
            "feature.chamfer",
            json!({"edges": [rim], "distance": 0.25 * k, "name": "Bevel"}),
        );
        let gone = |d: f64| 5.0 * d * d - d * d * d / 3.0;
        assert_solid(&mut s, "Bevel", 5595.0 - gone(0.25), None, k);
        for d in [
            1.0, 2.0, 2.999, 2.999999, 3.0, 3.000002, 3.001, 5.0, 9.999, 10.0, 10.001, 12.0, 20.0,
            30.0,
        ] {
            let params = json!({"feature": "Bevel", "distance": d * k});
            if d == 2.999999 {
                // One tolerance short of the limit (the cut line through
                // the corners of the wall, by the closed form) the
                // boolean leaves a sliver of the wall it cannot tell, and
                // the words say why it does not fit and a distance just
                // below it that does (since 2026-12-08; until 2026-12-14
                // said at 3 itself, which builds now). That distance, as
                // it is said, is built here and held to the closed form:
                // it lies within a thousandth of the limit, below it.
                let reason = failed(&mut s, "feature.edit", params);
                let asked = craft3d_kernel::short_number(d * k);
                assert!(
                    reason.starts_with(&format!(
                        "size.distance: too large for edges.0 (between {top} and {wall}): {asked} mm is just too large along the face {wall} (at exactly {asked} mm the chamfer's border would pass through a corner of that face); "
                    )),
                    "{k} {d}: {reason}"
                );
                let said = reason.rsplit("; ").next().unwrap();
                let fits: f64 = said.strip_suffix(" mm fits").unwrap().parse().unwrap();
                assert!(fits < 3.0 * k && fits > 2.997 * k, "{k} {d}: {reason}");
                built(
                    &mut s,
                    "feature.edit",
                    json!({"feature": "Bevel", "distance": fits}),
                );
                assert_solid(&mut s, "Bevel", 5595.0 - gone(fits / k), None, k);
                continue;
            }
            if d <= 3.0 {
                built(&mut s, "feature.edit", params);
                assert_solid(&mut s, "Bevel", 5595.0 - gone(d), None, k);
                continue;
            }
            let reason = failed(&mut s, "feature.edit", params);
            assert!(!reason.contains(craft3d_engine::BUG), "{k} {d}: {reason}");
            // What the builds showed (until 2026-11-25 "the cut line …
            // leaves that face; the largest distance that fits there is
            // below 3 mm").
            let begins =
                format!("size.distance: too large for edges.0 (between {top} and {wall}): ");
            assert!(
                reason.starts_with(&format!("{begins}the ")),
                "{k} {d}: {reason}"
            );
            assert!(
                reason.contains(&format!(" asked does not fit along the face {wall}")),
                "{k} {d}: {reason}"
            );
            assert!(
                reason.contains(&format!(
                    ", nor the distances tried from {} mm up to it",
                    3.0 * k
                )),
                "{k} {d}: {reason}"
            );
            assert!(
                reason.ends_with(&format!(
                    "; the largest found to fit is just below {} mm",
                    3.0 * k
                )),
                "{k} {d}: {reason}"
            );
        }
    }
}

/// The ramp pocket's rim chamfered by 3 and 3, the second distance given
/// as well and the same: the kernel sees one number, a person two fields.
/// At 3 the wall is used up exactly, and the chamfer builds and is the
/// closed form (until 2026-12-14 refused as just too large: an
/// expectation changed, the body exists); two tolerances over it is too
/// large. One tolerance short of 3 it is refused as just too large (the
/// boolean cannot tell the sliver of the wall left), and the distance that
/// fits just below is said as both (the third review of
/// `check/blend-end`: said as one number, a person who changes
/// `distance` alone changes one of two fields). Asked for in both, it
/// builds and is the closed form.
#[test]
fn a_second_distance_given_equal_to_the_first_is_named_with_it() {
    let gone = |d: f64| 5.0 * d * d - d * d * d / 3.0;
    for k in SCALES {
        let mut s = session();
        new_document(&mut s, k);
        let rim = ramp_pocket(&mut s, k);
        let exact = 3.0 * k;
        built(
            &mut s,
            "feature.chamfer",
            json!({"edges": [rim], "distance": exact, "second": exact, "name": "Bevel"}),
        );
        assert_solid(&mut s, "Bevel", 5595.0 - gone(3.0), None, k);
        let over = exact + 2e-6 * k;
        let reason = failed(
            &mut s,
            "feature.edit",
            json!({"feature": "Bevel", "distance": over, "second": over}),
        );
        assert!(reason.contains(": too large for edges.0"), "{k}: {reason}");
        let asked = exact - 1e-6 * k;
        let reason = failed(
            &mut s,
            "feature.edit",
            json!({"feature": "Bevel", "distance": asked, "second": asked}),
        );
        let shown = craft3d_kernel::short_number(asked);
        assert!(
            reason.contains(&format!(": {shown} mm is just too large along the face ")),
            "{k}: {reason}"
        );
        let said = reason.rsplit("; ").next().unwrap();
        let fits: f64 = said
            .strip_prefix("with both distances ")
            .and_then(|rest| rest.strip_suffix(" mm it fits"))
            .unwrap_or_else(|| panic!("{k}: {reason}"))
            .parse()
            .unwrap();
        assert!(fits < 3.0 * k && fits > 2.997 * k, "{k}: {reason}");
        built(
            &mut s,
            "feature.edit",
            json!({"feature": "Bevel", "distance": fits, "second": fits}),
        );
        assert_solid(&mut s, "Bevel", 5595.0 - gone(fits / k), None, k);
    }
}

#[test]
fn bad_parameters_are_errors_and_what_is_not_built_says_its_kind() {
    let mut s = session();
    let k = 1.0;
    // No document.
    refused(
        &mut s,
        "feature.chamfer",
        json!({"edges": [[TOP, FRONT]], "distance": 1}),
    );
    new_document(&mut s, k);
    block(&mut s, k);
    for params in [
        json!({}),
        json!({"distance": 1}),
        json!({"edges": [[TOP, FRONT]]}),
        json!({"edges": [], "distance": 1}),
        json!({"edges": "all", "distance": 1}),
        json!({"edges": [TOP, FRONT], "distance": 1}),
        json!({"edges": [[TOP]], "distance": 1}),
        json!({"edges": [[TOP, FRONT, LEFT]], "distance": 1}),
        json!({"edges": [[TOP, 3]], "distance": 1}),
        json!({"edges": [[TOP, "roof"]], "distance": 1}),
        json!({"edges": [[TOP, "F1:edge(0)"]], "distance": 1}),
        json!({"edges": [[TOP, TOP]], "distance": 1}),
        json!({"edges": [[TOP, FRONT], [FRONT, TOP]], "distance": 1}),
        json!({"edges": [[TOP, "F9:face(0)"]], "distance": 1}),
        json!({"edges": [[TOP, FRONT]], "distance": 1, "second": 1, "angle": 30}),
        json!({"edges": [[TOP, FRONT]], "distance": [1]}),
        json!({"edges": [[TOP, FRONT]], "distance": 1, "chain": "yes"}),
        json!({"edges": [[TOP, FRONT]], "distance": 1, "radius": 2}),
    ] {
        refused(&mut s, "feature.chamfer", params);
    }
    // Accepted, and failed with the parameter.
    for (params, parameter) in [
        (json!({"distance": 0}), "size.distance"),
        (json!({"distance": -1}), "size.distance"),
        (json!({"distance": "1 deg"}), "size.distance"),
        (json!({"distance": "nothing"}), "size.distance"),
        (json!({"distance": 1, "second": 0}), "size.second"),
        (json!({"distance": 1, "angle": 0}), "size.angle"),
        (json!({"distance": 1, "angle": "1 mm"}), "size.angle"),
        (json!({"distance": 1e-9}), "size"),
        // 90 degrees against a square corner leaves no triangle.
        (json!({"distance": 1, "angle": 90}), "edges.0"),
    ] {
        let mut params = params;
        params["edges"] = json!([[TOP, FRONT]]);
        params["name"] = json!("Bevel");
        let reason = failed(&mut s, "feature.chamfer", params.clone());
        assert!(reason.starts_with(parameter), "{params}: {reason}");
        run(&mut s, "feature.delete", json!({"feature": "Bevel"}));
    }
    // Faces that are there and do not meet.
    let reason = failed(
        &mut s,
        "feature.chamfer",
        json!({"edges": [[TOP, BOTTOM]], "distance": 1, "name": "Bevel"}),
    );
    assert!(
        reason.starts_with("edges.0: the faces F1:face(1) and F1:face(0) of `Base` do not meet"),
        "{reason}"
    );
    // A face that is not there.
    let reason = failed(
        &mut s,
        "feature.edit",
        json!({"feature": "Bevel", "edges": [[TOP, "F1:face(9)"]]}),
    );
    assert!(
        reason.starts_with(
            "edges.0: `Base` no longer has a face F1:face(9); its faces are: F1:face(0)"
        ),
        "{reason}"
    );
    // Its own faces; and faces of a feature that is not there.
    let own = feature(&mut s, "Bevel")["id"].as_str().unwrap().to_string();
    let reason = failed(
        &mut s,
        "feature.edit",
        json!({"feature": "Bevel",
               "edges": [[format!("{own}:chamfer(0)"), format!("{own}:copy(0)/F1:face(1)")]]}),
    );
    assert!(
        reason.starts_with("edges: a chamfer cannot be of its own edges"),
        "{reason}"
    );
    let reason = failed(
        &mut s,
        "feature.edit",
        json!({"feature": "Bevel", "edges": [["F99:face(0)", "F99:face(1)"]]}),
    );
    assert!(
        reason.starts_with("edges.0: there is no feature F99 for F99:face(0) and F99:face(1)"),
        "{reason}"
    );
    run(&mut s, "feature.delete", json!({"feature": "Bevel"}));

    // A straight edge between a flat face and a round one, and the edge
    // of a spline wall: not built, and said so.
    let mut s = session();
    new_document(&mut s, k);
    run(&mut s, "sketch.create", json!({"name": "Outline"}));
    run(
        &mut s,
        "sketch.path",
        json!({"sketch": "Outline", "start": [0.0, 0.0], "segments": [
            {"line": [4.0, 0.0]},
            {"line": [4.0, 2.0]},
            {"arc": [0.0, 2.0], "center": [2.0, 2.0]},
            {"line": "start"},
        ]}),
    );
    built(
        &mut s,
        "feature.extrude",
        json!({"sketch": "Outline", "distance": 2.0, "name": "Arch"}),
    );
    let upright = edge_between(&mut s, "Arch", k, [4.0, 2.0, 0.0], [4.0, 2.0, 2.0]);
    let reason = failed(
        &mut s,
        "feature.chamfer",
        json!({"edges": [upright], "distance": 0.2, "name": "Bevel"}),
    );
    assert!(reason.starts_with("edges.0 (between "), "{reason}");
    assert!(reason.contains("tangent along this edge"), "{reason}");

    let mut s = session();
    new_document(&mut s, k);
    run(&mut s, "sketch.create", json!({"name": "Outline"}));
    run(
        &mut s,
        "sketch.spline",
        json!({"sketch": "Outline", "control": [[0.0, 0.0], [1.0, 2.0], [3.0, 2.0], [4.0, 0.0]], "degree": 3}),
    );
    run(
        &mut s,
        "sketch.line",
        json!({"sketch": "Outline", "from": "e4", "to": "e1"}),
    );
    built(
        &mut s,
        "feature.extrude",
        json!({"sketch": "Outline", "distance": 2.0, "name": "Hump"}),
    );
    let hump = body(&mut s, "Hump");
    let names = names_of(&hump);
    let wall = names.iter().find(|n| n.contains("side(e5)")).unwrap();
    let top = names.iter().find(|n| n.contains("endCap")).unwrap();
    // The edge along the spline wall is freeform: its chamfer is a ruled
    // spline surface (kernel::blend's `rolling`). Across the edge the wall
    // is upright and the top flat, so the chamfer cuts away the right
    // triangle with legs d: the point s in from the spline along its
    // normal loses the height d − s. Over the strip along the spline
    // (whose area element is |c'| (1 − κ s) ds dt, κ its curvature) and
    // where the strip is still above the base line y = 0, by Simpson's
    // rule along the spline and in closed form across it.
    let d = 0.2;
    built(
        &mut s,
        "feature.chamfer",
        json!({"edges": [[top, wall]], "distance": d, "name": "Bevel"}),
    );
    {
        // c(t) and its derivatives.
        let c = |t: f64| {
            let x = 3.0 * t * (1.0 - t).ppowi(2) + 9.0 * t * t * (1.0 - t) + 4.0 * t.ppowi(3);
            let y = 6.0 * t * (1.0 - t);
            let dx = 3.0 + 6.0 * t - 6.0 * t * t;
            let dy = 6.0 - 12.0 * t;
            let ddx = 6.0 - 12.0 * t;
            let ddy = -12.0;
            (x, y, dx, dy, ddx, ddy)
        };
        let column = |t: f64| {
            let (_, y, dx, dy, ddx, ddy) = c(t);
            let speed = dx.phypot(dy);
            // The normal into the hump (below the arch) and the curvature
            // that shrinks the strip on that side.
            let ny = -dx / speed;
            let kappa = (dy * ddx - dx * ddy) / speed.ppowi(3);
            let reach = if ny < 0.0 { (y / -ny).min(d) } else { d };
            // ∫ (1 − κ s)(d − s) ds from 0 to reach.
            let m = reach;
            let inner = d * m - m * m / 2.0 - kappa * (d * m * m / 2.0 - m.ppowi(3) / 3.0);
            speed * inner
        };
        let n = 20_000;
        let h = 1.0 / f64::from(n);
        let cut = ((1..n)
            .map(|i| f64::from(if i % 2 == 1 { 4 } else { 2 }) * column(f64::from(i) * h))
            .sum::<f64>()
            + column(0.0)
            + column(1.0))
            * h
            / 3.0;
        let before = hump["volume"].as_f64().unwrap();
        let after = body(&mut s, "Bevel")["volume"].as_f64().unwrap();
        assert!(
            ((before - after) - cut).abs() <= 1e-7 * cut,
            "the chamfer took {} instead of {cut}",
            before - after
        );
        let check = run(&mut s, "document.check", json!({"deep": true}));
        assert_eq!(check["ok"], true, "{check}");
    }
    // The flat edge of the same body is an edge like any other: the
    // freeform wall is only what its ends run into. The spline is one
    // cubic Bezier piece, x(t) = 3t(1-t)^2 + 9t^2(1-t) + 4t^3 and
    // y(t) = 6t(1-t), so the part is as wide as 4 - 2x at the height y,
    // and the chamfer takes (d - y) of it there: both integrals by
    // Simpson's rule, written out here.
    let flat = names.iter().find(|n| n.contains("side(e6)")).unwrap();
    built(
        &mut s,
        "feature.edit",
        json!({"feature": "Bevel", "edges": [[top, flat]], "distance": d}),
    );
    let x = |t: f64| 3.0 * t * (1.0 - t).ppowi(2) + 9.0 * t * t * (1.0 - t) + 4.0 * t.ppowi(3);
    let dx = |t: f64| 3.0 * (1.0 - t).ppowi(2) + 12.0 * t * (1.0 - t) + 3.0 * t * t;
    let simpson = |f: &dyn Fn(f64) -> f64, from: f64, to: f64| {
        let n = 20_000;
        let h = (to - from) / f64::from(n);
        let inner: f64 = (1..n)
            .map(|i| f64::from(if i % 2 == 1 { 4 } else { 2 }) * f(from + f64::from(i) * h))
            .sum();
        (f(from) + inner + f(to)) * h / 3.0
    };
    let profile = simpson(&|t| 6.0 * t * (1.0 - t) * dx(t), 0.0, 1.0);
    let width = |y: f64| 4.0 - 2.0 * x((1.0 - (1.0 - 2.0 * y / 3.0).sqrt()) / 2.0);
    let removed = simpson(&|y| (d - y) * width(y), 0.0, d);
    let solid = body(&mut s, "Bevel");
    let volume = solid["volume"].as_f64().unwrap();
    let expected = profile * 2.0 - removed;
    assert!(
        (volume - expected).abs() <= 1e-8 * expected,
        "{volume} is not {expected}"
    );
    let check = run(&mut s, "document.check", json!({"deep": true}));
    assert_eq!(check["ok"], true, "{check}");
}

// ----------------------------------------------------- names and the history

#[test]
fn the_chamfer_follows_an_edge_that_moves_and_fails_by_name_when_it_goes() {
    for k in SCALES {
        let mut s = session();
        new_document(&mut s, k);
        run(
            &mut s,
            "variable.set",
            json!({"name": "width", "expr": 4.0 * k}),
        );
        run(
            &mut s,
            "variable.set",
            json!({"name": "bevel", "expr": 0.5 * k}),
        );
        run(
            &mut s,
            "variable.set",
            json!({"name": "reach", "expr": 1.0 * k}),
        );
        built(
            &mut s,
            "feature.block",
            json!({"name": "Base", "size": ["width", 3.0 * k, 2.0 * k]}),
        );
        // A notch in the front, as deep as `reach`, from x = 1 to 2.
        built(
            &mut s,
            "feature.block",
            json!({"name": "Cutter", "position": [k, -k, -k],
                   "size": [1.0 * k, format!("reach + {}", k), 4.0 * k]}),
        );
        let made = built(
            &mut s,
            "feature.boolean",
            json!({"op": "subtract", "target": "Base", "tool": "Cutter", "name": "Notched"}),
        );
        assert_eq!(made["id"], "F3");
        // The edge where the notch's back wall meets the top; the back
        // wall is the cutter's +y face.
        let top = "F3:copy(0)/F1:face(1)";
        let wall = "F3:copy(1)/F2:face(3)";
        built(
            &mut s,
            "feature.chamfer",
            json!({"edges": [[top, wall]], "distance": "bevel", "name": "Bevel"}),
        );
        // A sketch on the chamfer face, so that something is made from it.
        built(
            &mut s,
            "sketch.create",
            json!({"name": "Mark", "face": "F4:chamfer(0)"}),
        );
        let d = 0.5;
        let notched = |width: f64, reach: f64| width * 3.0 * 2.0 - reach * 2.0;
        assert_solid(&mut s, "Bevel", notched(4.0, 1.0) - d * d / 2.0, None, k);
        // Upstream edits that move the edge: the block grows, the notch
        // deepens, the bevel follows a variable.
        run(
            &mut s,
            "variable.set",
            json!({"name": "width", "expr": 6.0 * k}),
        );
        run(
            &mut s,
            "variable.set",
            json!({"name": "reach", "expr": 1.5 * k}),
        );
        run(
            &mut s,
            "variable.set",
            json!({"name": "bevel", "expr": 0.25 * k}),
        );
        assert_eq!(feature(&mut s, "Bevel")["status"], "ok");
        assert_eq!(feature(&mut s, "Mark")["status"], "ok");
        assert_solid(
            &mut s,
            "Bevel",
            notched(6.0, 1.5) - 0.25 * 0.25 / 2.0,
            None,
            k,
        );
        // An edit that removes the edge: the notch goes right through, so
        // its back wall is gone. The chamfer fails with the parameter, the
        // feature and the name it lost; the sketch on it names the
        // chamfer; the notched body is its own again.
        run(
            &mut s,
            "variable.set",
            json!({"name": "reach", "expr": 4.0 * k}),
        );
        let bevel = feature(&mut s, "Bevel");
        assert_eq!(bevel["status"], "failed", "{bevel}");
        let reason = bevel["error"].as_str().unwrap();
        assert!(
            reason.starts_with(
                "edges.0: `Notched` no longer has a face F3:copy(1)/F2:face(3); its faces are: "
            ),
            "{reason}"
        );
        let mark = feature(&mut s, "Mark");
        assert_eq!(mark["status"], "failed", "{mark}");
        assert!(
            mark["error"].as_str().unwrap().contains("`Bevel`"),
            "{mark}"
        );
        assert_eq!(mark["causedBy"], "F4", "{mark}");
        let document = inspect(&mut s);
        let bodies: Vec<&str> = document["bodies"]
            .as_array()
            .unwrap()
            .iter()
            .map(|b| b["name"].as_str().unwrap())
            .collect();
        assert_eq!(bodies, ["Notched"], "{document}");
        // Putting the edge back repairs both.
        run(
            &mut s,
            "variable.set",
            json!({"name": "reach", "expr": 1.5 * k}),
        );
        assert_eq!(feature(&mut s, "Bevel")["status"], "ok");
        assert_eq!(feature(&mut s, "Mark")["status"], "ok");
        // And so does pointing the chamfer at another edge, with the
        // notch through: the edge between the top and the notch's side.
        run(
            &mut s,
            "variable.set",
            json!({"name": "reach", "expr": 4.0 * k}),
        );
        built(
            &mut s,
            "feature.edit",
            json!({"feature": "Bevel", "edges": [[top, "F3:copy(1)/F2:face(4)"]]}),
        );
        assert_eq!(feature(&mut s, "Mark")["status"], "ok");
        let split = 6.0 * 3.0 * 2.0 - 3.0 * 2.0;
        assert_solid(&mut s, "Bevel", split - 0.25 * 0.25 / 2.0 * 3.0, None, k);
        // The repaired document is the one built that way from the start.
        let repaired = inspect(&mut s)["bodies"].clone();
        let mut fresh = session();
        new_document(&mut fresh, k);
        run(
            &mut fresh,
            "variable.set",
            json!({"name": "width", "expr": 6.0 * k}),
        );
        run(
            &mut fresh,
            "variable.set",
            json!({"name": "bevel", "expr": 0.25 * k}),
        );
        run(
            &mut fresh,
            "variable.set",
            json!({"name": "reach", "expr": 4.0 * k}),
        );
        built(
            &mut fresh,
            "feature.block",
            json!({"name": "Base", "size": ["width", 3.0 * k, 2.0 * k]}),
        );
        built(
            &mut fresh,
            "feature.block",
            json!({"name": "Cutter", "position": [k, -k, -k],
                   "size": [1.0 * k, format!("reach + {}", k), 4.0 * k]}),
        );
        built(
            &mut fresh,
            "feature.boolean",
            json!({"op": "subtract", "target": "Base", "tool": "Cutter", "name": "Notched"}),
        );
        built(
            &mut fresh,
            "feature.chamfer",
            json!({"edges": [[top, "F3:copy(1)/F2:face(4)"]], "distance": "bevel", "name": "Bevel"}),
        );
        assert_eq!(inspect(&mut fresh)["bodies"], repaired);
    }
}

#[test]
fn a_sketch_on_the_chamfer_face_and_a_chamfer_on_an_edge_of_a_chamfer() {
    for k in SCALES {
        let mut s = session();
        new_document(&mut s, k);
        block(&mut s, k);
        let d = 1.0;
        built(
            &mut s,
            "feature.chamfer",
            json!({"edges": [[TOP, FRONT]], "distance": d * k, "name": "Bevel"}),
        );
        // The face's frame: z out of the body; x along the edge, in the
        // direction of (into the top) x (into the front), which is -x of
        // the block; the origin where the cut line on the first face (the
        // top) starts, at (4, d, 2); so y runs down the face, which is
        // d sqrt(2) wide. A boss at (1, half the width) of the sketch
        // stands at x = 3 in the middle of the face.
        built(
            &mut s,
            "sketch.create",
            json!({"name": "Mark", "face": "F2:chamfer(0)"}),
        );
        let across = d * 2.0_f64.sqrt() / 2.0;
        let (r, tall) = (0.3, 0.5);
        run(
            &mut s,
            "sketch.circle",
            json!({"sketch": "Mark", "center": [1.0 * k, across * k], "radius": r * k}),
        );
        built(
            &mut s,
            "feature.extrude",
            json!({"sketch": "Mark", "distance": tall * k, "join": "Bevel", "name": "Bossed"}),
        );
        let chamfered = 24.0 - d * d / 2.0 * 4.0;
        let boss = PI * r * r * tall;
        let solid = assert_solid(&mut s, "Bossed", chamfered + boss, None, k);
        // Where it stands: the centre of mass of the block, less the
        // prism, plus the boss, whose own centre is a quarter of a unit
        // out of the middle of the face along (0, -1, 1) / sqrt(2).
        let prism = d * d / 2.0 * 4.0;
        let out = tall / 2.0 * 0.5_f64.sqrt();
        let parts = [
            (24.0, [2.0, 1.5, 1.0]),
            (-prism, [2.0, d / 3.0, 2.0 - d / 3.0]),
            (boss, [3.0, d / 2.0 - out, 2.0 - d / 2.0 + out]),
        ];
        let total: f64 = parts.iter().map(|p| p.0).sum();
        let got = point(&solid["centroid"]);
        for axis in 0..3 {
            let want: f64 = parts.iter().map(|(v, c)| v * c[axis]).sum::<f64>() / total;
            assert!(
                (got[axis] - want * k).abs() <= 1e-9 * k,
                "centroid {got:?}, axis {axis} should be {want} times {k}"
            );
        }
        run(&mut s, "edit.undo", json!({}));
        run(&mut s, "edit.undo", json!({}));
        run(&mut s, "edit.undo", json!({}));
        // A second chamfer, on the edge between the first one's face and
        // the top: the two meet at 135 degrees.
        let e = 0.3;
        built(
            &mut s,
            "feature.chamfer",
            json!({"edges": [["F2:chamfer(0)", "F2:copy(0)/F1:face(1)"]], "distance": e * k, "name": "Eased"}),
        );
        let eased = chamfered - e * e / 2.0 * (PI * 0.75).psin() * 4.0;
        let solid = assert_solid(&mut s, "Eased", eased, None, k);
        assert_eq!(solid["faces"], 8);
        let names = names_of(&solid);
        assert!(names.contains(&"F3:chamfer(0)".to_string()), "{names:?}");
        assert!(
            names.contains(&"F3:copy(0)/F2:chamfer(0)".to_string()),
            "{names:?}"
        );
        assert!(
            names.contains(&"F3:copy(0)/F1:face(1)".to_string()),
            "{names:?}"
        );
        // The first chamfer grows: the second follows its edge.
        built(
            &mut s,
            "feature.edit",
            json!({"feature": "Bevel", "distance": 1.5 * k}),
        );
        let chamfered = 24.0 - 1.5 * 1.5 / 2.0 * 4.0;
        let eased = chamfered - e * e / 2.0 * (PI * 0.75).psin() * 4.0;
        assert_solid(&mut s, "Eased", eased, None, k);
    }
}

#[test]
fn saved_and_reopened_the_bodies_are_the_same() {
    let dir = workdir("files");
    let mut s = Session::new(Workspace {
        read: Access::Root(dir.clone()),
        write: Access::Root(dir.clone()),
    });
    let k = 1.0;
    new_document(&mut s, k);
    drilled_plate(&mut s, k);
    let mouth = edge_between(&mut s, "Part", k, [2.0, 1.5, 2.0], [2.0, 1.5, 2.0]);
    let foot = edge_between(&mut s, "Part", k, [7.0, 1.5, 2.0], [7.0, 1.5, 2.0]);
    let long = edge_between(&mut s, "Part", k, [0.0, 0.0, 2.0], [8.0, 0.0, 2.0]);
    let short = edge_between(&mut s, "Part", k, [0.0, 0.0, 2.0], [0.0, 3.0, 2.0]);
    let upright = edge_between(&mut s, "Part", k, [0.0, 0.0, 0.0], [0.0, 0.0, 2.0]);
    built(
        &mut s,
        "feature.chamfer",
        json!({"edges": [mouth, foot], "distance": 0.2, "second": 0.1, "name": "Rims"}),
    );
    // The straight edges are now edges of `Rims`: the same faces, one
    // feature on.
    let on = |pair: &Value| -> Value {
        pair.as_array()
            .unwrap()
            .iter()
            .map(|n| json!(format!("F8:copy(0)/{}", n.as_str().unwrap())))
            .collect()
    };
    built(
        &mut s,
        "feature.chamfer",
        json!({"edges": [on(&long), on(&short), on(&upright)], "distance": 0.3, "angle": "40 deg", "name": "Corner"}),
    );
    let before = inspect(&mut s);
    assert_eq!(before["bodies"].as_array().unwrap().len(), 1);
    // Undo and redo are exact.
    run(&mut s, "edit.undo", json!({}));
    assert_ne!(inspect(&mut s)["bodies"], before["bodies"]);
    run(&mut s, "edit.redo", json!({}));
    assert_eq!(inspect(&mut s)["bodies"], before["bodies"]);
    run(&mut s, "file.save", json!({"path": "chamfers.3dcraft"}));
    run(&mut s, "file.close", json!({}));
    run(&mut s, "file.open", json!({"path": "chamfers.3dcraft"}));
    let after = inspect(&mut s);
    assert_eq!(after["bodies"], before["bodies"]);
    assert_eq!(after["features"], before["features"]);
    let check = run(&mut s, "document.check", json!({"deep": true}));
    assert_eq!(check["ok"], true, "{check}");
}

// ------------------------------------------------- found by random designs

/// Two designs of the random-design fuzzer whose last step, a chamfer,
/// failed with a bug the code caught itself, "the chamfer lost track of an
/// entity" (`kernel::blend`, `Reason::Lost`; found 2026-11-20, owed until
/// 2026-11-21). Seed 109228 (scale 1e-3, tolerance 1e-9): a cone's rim
/// chamfered, cut by four planes to a slab (`feature.planeCut`; the first
/// and the last change nothing), the slab taken out of a slanted cylinder,
/// and the edge between the cylinder's end and the slab's cut face, 0.0012
/// long, chamfered by 0.005. Seed 117254 (scale 1): a block's chamfered
/// edges patterned five times round an axis, so that five chamfer faces
/// make a pit shaped like an upside-down pyramid in the top, cut by an
/// extrusion, filleted, and three edges chamfered by 5, one of them a rim
/// of the pit, 0.908 long. In both the chamfered edge ends in the plane of
/// a face at a slant to it (the slab's other cut face; the pit's walls on
/// either side), which takes the whole chamfer face off the tool from a
/// distance of 0.00207 and 1.3976 on: there is no chamfer face, and the
/// distance is too large (`ramp_pocket` is the family, reduced). Now:
/// 109228 is refused as a chamfer face in pieces, the distance too large
/// for what is near the edge, and a smaller distance builds: the edge's
/// other end runs into the cone, which until 2026-12-07 was refused at
/// every distance as not ending cleanly, so that from 2026-12-03 the
/// refusal said *"no smaller distance tried builds either"*. Since
/// 2026-12-07 that end is built, cut in the cone's surface
/// (docs/design/blends.md › *An edge one construction cannot end, built
/// by the other*): of the distances the search tries, a quarter at a
/// time, 0.00125 is refused still and 0.0003125 builds, so the words
/// that none builds would be untrue and are not said (an expectation
/// changed: the kernel's `blend_end_cut.rs` holds a straight edge's end
/// in a cone to a closed form that owes nothing to any blend, the joined
/// body's volume less an integral over the chamfer's section, and to the
/// same edge blended before the cone is joined; the body built here
/// passes the deep check; no closed form is worked out for this design
/// itself). Since the cut at an end is found also behind the edge's
/// middle (2026-12-08, `rolling` › `walked_in`) that end builds up to
/// 0.000919 mm, and the refusal at 0.005 says so: too large, the largest
/// found to fit just below 0.000919095 mm (an expectation changed again:
/// 0.0009 builds and passes the deep check here, 0.00125 is refused).
/// 117254 as too large,
/// with the largest that fits, which builds. The steps are the fuzzer's
/// shrunk designs (the build server's fuzz run 44825476736), with ids as
/// they ran; the last step names its features, `{N5}`, and those are
/// filled in here, also in what is said.
#[test]
fn a_chamfer_never_loses_track_of_an_entity() {
    let cases = [
        (
            "109228",
            1e-9,
            json!([
                {"command": "feature.cone", "params": {"angle": "0 deg", "axis": [0.01, 0.01, 1.0], "height": 0.01, "name": "N0", "position": [0.005, -0.0075, -0.005], "radius": 0.0075}},
                {"command": "feature.chamfer", "params": {"chain": false, "distance": 0.005, "edges": [["F1:face(0)", "F1:face(1)"]], "name": "N1"}},
                {"command": "feature.planeCut", "params": {"name": "N2", "planes": [{"normal": [0.01, 0.0, 0.0], "point": [0.0, -0.005, 0.01], "side": "above"}, {"normal": [0.01, 0.0, 0.0], "offset": -0.00125, "point": [0.005, -0.01, 0.01], "side": "above"}, {"offset": -0.00125, "plane": "F2:copy(0)/F1:face(1)", "side": "above"}, {"offset": 0.0, "plane": "F2:copy(0)/F1:face(1)", "side": "below"}], "target": "N1"}},
                {"command": "feature.cylinder", "params": {"angle": "0 deg", "axis": [1.0, 1.0, 1.0], "height": 0.005, "name": "N3", "position": [0.005930193622728132, -0.0075, -0.0043749999999999995], "radius": 0.01}},
                {"command": "feature.boolean", "params": {"keepTool": false, "name": "N5", "op": "subtract", "target": "N3", "tool": "N2"}},
                {"command": "feature.chamfer", "params": {"chain": false, "distance": 0.005, "edges": [["{N5}:copy(0)/{N3}:face(1)", "{N5}:copy(1)/{N2}:cut(2)"]], "name": "N7"}}
            ]),
            "size.distance: too large for edges.0 (between {N5}:copy(0)/{N3}:face(1) and {N5}:copy(1)/{N2}:cut(2)): the 0.005 mm asked does not fit along the face {N5}:copy(1)/{N2}:cut(2), nor the distances tried from 0.000919095 mm up to it; the largest found to fit is just below 0.000919095 mm",
            // What it says fits is built (since 2026-12-08, the cut at the
            // end in the cone found also where it lies behind the edge's
            // middle: until then 0.001 was refused for that end and the
            // refusal at 0.005 named no size).
            (0.0009, None::<&str>),
            // The distance asked, and the first of the search's smaller
            // sizes that builds: those before it are refused.
            Some((0.005, 0.0003125)),
        ),
        (
            "117254",
            1e-6,
            json!([
                {"command": "feature.block", "params": {"angle": "45 deg", "axis": [0.0, 0.0, 10.0], "name": "N0", "position": [-3.75, -3.75, -5.0], "size": [15.0, 20.0, 20.0]}},
                {"command": "feature.chamfer", "params": {"chain": false, "distance": 0.625, "edges": [["F1:face(3)", "F1:face(4)"], ["F1:face(1)", "F1:face(2)"], ["F1:face(2)", "F1:face(5)"]], "name": "N1"}},
                {"command": "feature.pattern", "params": {"angle": "360 deg / 5", "axis": [0.0, 0.0, 10.0], "count": 5, "name": "N2", "point": [5.0, 5.0, -5.0], "source": "N1"}},
                {"command": "sketch.create", "params": {"face": "F3:copy(0)/F2:chamfer(0)", "name": "S3"}},
                {"command": "sketch.circle", "params": {"center": [10.0, -5.0], "radius": 10.0, "sketch": "S3"}},
                {"command": "feature.extrude", "params": {"cut": "N2", "distance": 10.0, "name": "N3", "sketch": "S3"}},
                {"command": "feature.fillet", "params": {"chain": false, "edges": [["F6:copy(0)/F1:face(0)", "F6:copy(0)/F1:face(5)"], ["F6:copy(0)/F3:copy(2)/F1:face(3)", "F6:copy(0)/F3:copy(2)/F1:face(5)"]], "name": "N4", "radius": 1.25}},
                {"command": "feature.chamfer", "params": {"chain": false, "distance": 5.0, "edges": [["{N4}:copy(0)/{N0}:face(1)", "{N4}:copy(0)/{N2}:copy(4)/{N1}:chamfer(1)"], ["{N4}:copy(0)/{N0}:face(1)", "{N4}:copy(0)/{N2}:copy(3)/{N0}:face(5)"], ["{N4}:copy(0)/{N0}:face(1)", "{N4}:copy(0)/{N2}:copy(3)/{N0}:face(3)"]], "name": "N5"}}
            ]),
            "size.distance: too large for edges.2 (between {N4}:copy(0)/{N0}:face(1) and {N4}:copy(0)/{N2}:copy(3)/{N0}:face(3)): the 5 mm asked does not fit along the face {N4}:copy(0)/{N0}:face(1), nor the distances tried from 0.625 mm up to it; the largest found to fit is just below 0.625 mm",
            // What it says fits is built.
            (0.624, None),
            None,
        ),
    ];
    for (seed, tolerance, steps, said, (smaller, then), searched) in cases {
        let mut s = Session::new(Workspace::unrestricted());
        s.execute("file.new", &json!({"units": "mm", "tolerance": tolerance}))
            .unwrap();
        let steps = steps.as_array().unwrap();
        let (last, before) = steps.split_last().unwrap();
        for step in before {
            let id = step["command"].as_str().unwrap();
            let result = s.execute(id, &step["params"]).unwrap();
            if result.get("status").is_some() {
                assert_eq!(result["status"], "ok", "{seed}: {step}: {result}");
            }
        }
        // The last step's features by name, as the fuzzer's runner fills
        // them in.
        let features = inspect(&mut s)["features"].clone();
        let fill = |text: &str| {
            let mut text = text.to_string();
            for f in features.as_array().unwrap() {
                let (name, id) = (f["name"].as_str().unwrap(), f["id"].as_str().unwrap());
                text = text.replace(&format!("{{{name}}}"), id);
            }
            text
        };
        let params: Value = serde_json::from_str(&fill(&last["params"].to_string())).unwrap();
        let result = s
            .execute(last["command"].as_str().unwrap(), &params)
            .unwrap();
        assert_eq!(result["status"], "failed", "{seed}: {result}");
        let reason = result["error"].as_str().unwrap();
        assert!(!reason.contains(craft3d_engine::BUG), "{seed}: {reason}");
        assert_eq!(reason, fill(said), "{seed}");
        let name = last["params"]["name"].as_str().unwrap();
        let result = s
            .execute(
                "feature.edit",
                &json!({"feature": name, "distance": smaller}),
            )
            .unwrap();
        match then {
            None => {
                assert_eq!(result["status"], "ok", "{seed}: {result}");
                let check = s.execute("document.check", &json!({"deep": true})).unwrap();
                assert_eq!(check["ok"], true, "{seed}: {check}");
            }
            Some(words) => {
                assert_eq!(result["status"], "failed", "{seed}: {result}");
                let reason = result["error"].as_str().unwrap();
                assert!(!reason.contains(craft3d_engine::BUG), "{seed}: {reason}");
                assert!(reason.contains(words), "{seed}: {reason}");
                if words.contains("at this distance") {
                    // A quarter of the distance asked is the first the
                    // search tries, and builds.
                    assert!(
                        reason.contains(&format!("({} mm builds)", smaller / 4.0)),
                        "{seed}: {reason}"
                    );
                }
            }
        }
        // The smaller distances the search for what fits tries: a quarter
        // of the size asked at a time, down to max(64 tolerances / size,
        // 1/1024) of it (the kernel's `blend/fit.rs` › `explain`), until
        // one builds. The refusal does not say that none builds: one of
        // them does. Each before it, asked for, is refused; that one,
        // asked for, is built and passes the deep check.
        if let Some((asked, builds)) = searched {
            let floor = f64::max(64.0 * tolerance / asked, 1.0 / 1024.0);
            let tried: Vec<f64> = std::iter::successors(Some(0.25), |scale| Some(scale * 0.25))
                .take_while(|&scale| scale >= floor)
                .map(|scale| asked * scale)
                .collect();
            assert!(tried.contains(&builds), "{seed}: {builds} is not tried");
            for distance in tried {
                let result = s
                    .execute(
                        "feature.edit",
                        &json!({"feature": name, "distance": distance}),
                    )
                    .unwrap();
                if distance == builds {
                    assert_eq!(result["status"], "ok", "{seed} at {distance}: {result}");
                    let check = s.execute("document.check", &json!({"deep": true})).unwrap();
                    assert_eq!(check["ok"], true, "{seed} at {distance}: {check}");
                    break;
                }
                assert_eq!(result["status"], "failed", "{seed} at {distance}: {result}");
                let reason = result["error"].as_str().unwrap();
                assert!(!reason.contains(craft3d_engine::BUG), "{seed}: {reason}");
            }
        }
    }
}

/// Random design 20798935, step 4 (the third review of `check/blend-end`,
/// fix 5): four shelled rods in a ring, a turned rectangle's ring taken
/// out of them by intersection, and an edge of what is left chamfered by
/// 2.5 and 5. The chamfer's end is not built at those distances, and the
/// search for what fits builds it at a quarter of both. The refusal said
/// *"(0.625 mm builds)"*, the first distance alone, and with 0.625 typed
/// into `distance` and `second` left at 5 the chamfer is refused: the
/// search makes every size of the feature smaller together, so no one
/// number is that build. Both distances are said now, and asked for as
/// they are said they build.
#[test]
fn two_distances_that_build_made_smaller_together_are_both_said() {
    let mut s = Session::new(Workspace::unrestricted());
    s.execute("file.new", &json!({"units": "mm", "tolerance": 1e-6}))
        .unwrap();
    let steps = json!([
        {"command": "feature.cylinder", "params": {"angle": "0 deg", "axis": [0.0, 0.0, -1.0], "height": 15.0, "name": "N0", "position": [-7.5, 2.5, 5.0], "radius": 5.0}},
        {"command": "feature.pattern", "params": {"angle": "90 deg", "axis": [0.0, 0.0, 1.0], "count": 4, "name": "N1", "point": [0.0, 7.5, 2.5], "source": "N0"}},
        {"command": "feature.shell", "params": {"name": "N2", "open": [], "source": "N1", "thickness": 0.625}},
        {"command": "sketch.create", "params": {"name": "S3", "offset": 2.5, "plane": "yz"}},
        {"command": "sketch.polyline", "params": {"closed": true, "points": [[5.0, -7.5], [10.0, -7.5], [10.0, 2.5], [5.0, 2.5]], "sketch": "S3"}},
        {"command": "feature.revolve", "params": {"angle": "360 deg", "axis": "y", "intersect": "N2", "name": "N3", "sketch": "S3"}}
    ]);
    for step in steps.as_array().unwrap() {
        let id = step["command"].as_str().unwrap();
        let result = s.execute(id, &step["params"]).unwrap();
        if result.get("status").is_some() {
            assert_eq!(result["status"], "ok", "{step}: {result}");
        }
    }
    // The features by name, as the fuzzer's runner fills them in.
    let features = inspect(&mut s)["features"].clone();
    let fill = |text: &str| {
        let mut text = text.to_string();
        for f in features.as_array().unwrap() {
            let (name, id) = (f["name"].as_str().unwrap(), f["id"].as_str().unwrap());
            text = text.replace(&format!("{{{name}}}"), id);
        }
        text
    };
    let edge = [
        fill("{N3}:copy(1)/{Revolve1}:side(e5)"),
        fill("{N3}:copy(1)/{Revolve1}:side(e8)"),
    ];
    let result = s
        .execute(
            "feature.chamfer",
            &json!({"chain": false, "distance": 2.5, "second": 5.0, "name": "N4",
                    "edges": [edge]}),
        )
        .unwrap();
    assert_eq!(result["status"], "failed", "{result}");
    let reason = result["error"].as_str().unwrap();
    assert!(
        reason.starts_with(&format!(
            "edges.0 (between {} and {}): the chamfer does not end cleanly at these distances (with distances of ",
            edge[0], edge[1]
        )),
        "{reason}"
    );
    let said = reason.split("(with distances of ").nth(1).unwrap();
    let (first, rest) = said.split_once(" mm and ").unwrap();
    let (second, rest) = rest.split_once(" mm it builds): ").unwrap();
    assert!(
        rest.ends_with(
            "; give smaller distances, or chamfer the edges it continues in as well, or leave this one out"
        ),
        "{reason}"
    );
    let (first, second): (f64, f64) = (first.parse().unwrap(), second.parse().unwrap());
    // Both smaller, by the same factor.
    assert!(
        first > 0.0 && first < 2.5 && second == 2.0 * first,
        "{reason}"
    );
    let result = s
        .execute(
            "feature.edit",
            &json!({"feature": "N4", "distance": first, "second": second}),
        )
        .unwrap();
    assert_eq!(result["status"], "ok", "at {first} and {second}: {result}");
    let check = s.execute("document.check", &json!({"deep": true})).unwrap();
    assert_eq!(check["ok"], true, "at {first} and {second}: {check}");
    assert_eq!(
        check["problems"],
        json!([]),
        "at {first} and {second}: {check}"
    );
}

/// What a refusal names as the edge its edge goes on in is something the
/// feature takes as a selection (the review of `check/blend-end-3`, fix
/// 1): three random designs whose refusal named a form it rejects
/// outright.
///
/// - 20856243: a rod patterned five times round an axis; a rim goes on into edges
///   whose own names tell them apart only by a number at their end (where
///   they lie in space), `F2:between[…](0)`: such a name is refused.
/// - 20836864: an edge that goes on into one whose own name holds a
///   blend's face, `F4:between[…|…,F4:copy(1)/F3:fillet(0),…]`: refused.
/// - 20822284: a disc joined to a block; the edge goes on at both its
///   ends into edges between the same two faces by name (the block's face
///   is in two pieces of one name): the pair was named twice, which is
///   refused as given twice.
///
/// Now, in the first two, such an edge is named by its two faces alone,
/// with how many edges lie between them where that is more than the ones
/// meant; in the third, where the two names have two edges between them
/// and each has a name of its own the feature takes, each edge by that
/// name. Held: those forms at the first refusal; an own name never with a
/// number at its end nor holding a blend's face; nothing named twice; and
/// what each refusal names, added to `edges`, is accepted by the command,
/// refusal by refusal (accepted: the feature may still fail for another
/// end).
#[test]
fn what_a_refusal_names_as_the_edge_it_goes_on_in_is_taken_as_a_selection() {
    let cases = [
        (
            "20856243",
            false,
            1e-3,
            json!([
                {"command": "feature.cylinder", "params": {"angle": "0 deg", "axis": [0.0, 0.0, 1.0], "height": 2500.0, "name": "N0", "position": [7500.0, -2500.0, 10000.0], "radius": 5000.0}},
                {"command": "feature.pattern", "params": {"angle": "360 deg / 5", "axis": [0.0, 0.0, 1.0], "count": 5, "name": "N1", "point": [12500.0, -7496.33090525405, 10000.0], "source": "N0", "step": 2500.0}},
                {"command": "feature.chamfer", "params": {"chain": false, "distance": 2500.0, "edges": [["{N1}:copy(0)/{N0}:face(0)", "{N1}:copy(0)/{N0}:face(1)"], ["{N1}:copy(2)/{N0}:face(0)", "{N1}:copy(2)/{N0}:face(1)"]], "name": "N2"}}
            ]),
        ),
        (
            "20836864",
            false,
            1e-3,
            json!([
                {"command": "sketch.create", "params": {"name": "S0", "offset": 0.0, "plane": "yz"}},
                {"command": "sketch.polyline", "params": {"closed": true, "points": [[7500.0, -10000.0], [17500.0, -10000.0], [17500.0, 5000.0], [7500.0, 5000.0]], "sketch": "S0"}},
                {"command": "feature.revolve", "params": {"angle": "360 deg", "axis": "y", "name": "N0", "sketch": "S0"}},
                {"command": "feature.fillet", "params": {"chain": false, "edges": [["{N0}:side(e6)", "{N0}:side(e7)"]], "name": "N1", "radius": 5000.0}},
                {"command": "feature.pattern", "params": {"angle": "45 deg", "axis": [0.0, 0.0, 1.0], "count": 3, "name": "N3", "point": [17474.612853621406, -17500.0, 5000.0], "source": "N1", "step": 15000.0}},
                {"command": "feature.fillet", "params": {"chain": false, "edges": [["{N3}:copy(2)/{N0}:side(e5)", "{N3}:copy(2)/{N0}:side(e6)"], ["{N3}:copy(1)/{N0}:side(e8)", "{N3}:copy(2)/{N0}:side(e5)"]], "name": "N4", "radius": 625.0}}
            ]),
        ),
        (
            "20822284",
            true,
            1e-9,
            json!([
                {"command": "feature.block", "params": {"angle": "0 deg", "axis": [0.0, 0.0, 1.0], "name": "N0", "position": [0.0075, 0.0, -0.0025], "size": [0.0175, 0.02, 0.0125]}},
                {"command": "sketch.create", "params": {"name": "S1", "offset": 0.0, "plane": "yz"}},
                {"command": "sketch.circle", "params": {"center": [0.0075, 0.0075], "radius": 0.0075, "sketch": "S1"}},
                {"command": "feature.extrude", "params": {"distance": 0.0075, "join": "N0", "name": "N1", "sketch": "S1"}},
                {"command": "feature.chamfer", "params": {"chain": false, "distance": 0.005, "edges": [["{N1}:copy(0)/{N0}:face(1)", "{N1}:copy(1)/{Extrude1}:endCap(e2)"]], "name": "N2"}}
            ]),
        ),
    ];
    for (seed, by_own_name, tolerance, steps) in cases {
        let mut s = Session::new(Workspace::unrestricted());
        s.execute("file.new", &json!({"units": "mm", "tolerance": tolerance}))
            .unwrap();
        let steps = steps.as_array().unwrap();
        let (last, before) = steps.split_last().unwrap();
        for step in before {
            // The steps name their features, `{N0}`, filled in as the
            // fuzzer's runner fills them in.
            let features = inspect(&mut s)["features"].clone();
            let mut text = step["params"].to_string();
            for f in features.as_array().unwrap() {
                let (name, id) = (f["name"].as_str().unwrap(), f["id"].as_str().unwrap());
                text = text.replace(&format!("{{{name}}}"), id);
            }
            let params: Value = serde_json::from_str(&text).unwrap();
            let id = step["command"].as_str().unwrap();
            let result = s.execute(id, &params).unwrap();
            if result.get("status").is_some() {
                assert_eq!(result["status"], "ok", "{seed}: {step}: {result}");
            }
        }
        let features = inspect(&mut s)["features"].clone();
        let mut text = last["params"].to_string();
        for f in features.as_array().unwrap() {
            let (name, id) = (f["name"].as_str().unwrap(), f["id"].as_str().unwrap());
            text = text.replace(&format!("{{{name}}}"), id);
        }
        let params: Value = serde_json::from_str(&text).unwrap();
        let command = last["command"].as_str().unwrap();
        let name = params["name"].as_str().unwrap().to_string();
        let mut edges: Vec<Value> = params["edges"].as_array().unwrap().clone();
        let mut result = s.execute(command, &params).unwrap();
        let mut named_at_all = false;
        for round in 0..6 {
            if result["status"] != "failed" {
                break;
            }
            let reason = result["error"].as_str().unwrap().to_string();
            assert!(!reason.contains(craft3d_engine::BUG), "{seed}: {reason}");
            let named = named_edges(&reason);
            if named.is_empty() {
                break;
            }
            named_at_all = true;
            // No own name where the feature would not take it, and
            // nothing twice.
            for (i, (own, faces)) in named.iter().enumerate() {
                if round == 0 {
                    assert_eq!(own.is_some(), by_own_name, "{seed}: {reason}");
                }
                for (other, others) in named.iter().skip(i + 1) {
                    let same = match (own, other) {
                        (Some(a), Some(b)) => a == b,
                        (None, None) => {
                            (faces[0] == others[0] && faces[1] == others[1])
                                || (faces[0] == others[1] && faces[1] == others[0])
                        }
                        _ => false,
                    };
                    assert!(!same, "{seed}, round {round}: {reason}");
                }
                match own {
                    Some(own) => {
                        assert!(
                            own.ends_with(']')
                                && !own.contains(":fillet(")
                                && !own.contains(":chamfer("),
                            "{seed}, round {round}: {reason}"
                        );
                        // A fillet takes an edge by its name alone; a
                        // chamfer with the face its first distance is on.
                        edges.push(if command == "feature.chamfer" {
                            json!([own, faces[0]])
                        } else {
                            json!(own)
                        });
                    }
                    None => edges.push(json!(faces)),
                }
            }
            // Taken by the command: built, or failed as a feature, never
            // refused as a selection.
            result = s
                .execute("feature.edit", &json!({"feature": name, "edges": edges}))
                .unwrap_or_else(|e| panic!("{seed}, round {round}: {reason}: {e}"));
        }
        assert!(named_at_all, "{seed}: {result}");
    }
}
