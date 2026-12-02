//! A face moved into a face it borders, away from where they meet,
//! through the commands (2026-12-02; `docs/design/face-operations.md` ›
//! *Wrong bodies the review found on main*): the ring with a rod across
//! its hole of `crates/kernel/tests/face_cross_neighbour.rs` (the review's
//! sweep case tubes #19, at its own numbers, in millimetres). The rod
//! meets the ring's tube at one arm and passes the other clear by
//! 0.050 989 686 mm (the closed form there). Its wall moved out further is
//! refused, naming both faces and what fits; on `main` the kernel built it
//! and the regeneration's check of the mesh refused it (*the body with the
//! faces moved passes through itself*, by 0.06 mm too), saying nothing of
//! what fits. Short of the gap the wall moved out is the union of the ring
//! with the fatter rod.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;

use common::checked::{body, built, failed, new_document, run, session};
use craft3d_engine::Session;
use serde_json::json;

const BIG: f64 = 5.354449429012433;
const SMALL: f64 = 1.1849039941350887;
const CENTRE: [f64; 3] = [0.0, 0.0, 0.342346888516626];
const DIR: [f64; 3] = [
    -0.16644927785975344,
    0.9434938806330341,
    0.28655529153722614,
];
const RHO: f64 = 0.6264422653260562;
const LENGTH: f64 = 26.15741369259009;
/// Where the rod's wall reaches the tube at the arm it passes clear
/// (`face_cross_neighbour.rs` › `limit`).
const LIMIT: f64 = 0.050_989_686;

/// The rod's wall in `Joined`: the cylinder's face 0, of the tool.
const WALL: &str = "F3:copy(1)/F2:face(0)";
const RING: &str = "F1:face(0)";

/// The ring (F1) and a rod of radius `rho` across its hole (F2) united
/// (F3, `Joined`).
fn ring_and_rod(s: &mut Session, rho: f64) {
    new_document(s, 1.0);
    built(
        s,
        "feature.torus",
        json!({"name": "Ring", "major": BIG, "minor": SMALL}),
    );
    let length = (DIR[0] * DIR[0] + DIR[1] * DIR[1] + DIR[2] * DIR[2]).sqrt();
    let axis = [DIR[0] / length, DIR[1] / length, DIR[2] / length];
    let base = [
        CENTRE[0] - 0.5 * LENGTH * axis[0],
        CENTRE[1] - 0.5 * LENGTH * axis[1],
        CENTRE[2] - 0.5 * LENGTH * axis[2],
    ];
    built(
        s,
        "feature.cylinder",
        json!({"name": "Rod", "radius": rho, "height": LENGTH, "position": base, "axis": axis}),
    );
    built(
        s,
        "feature.boolean",
        json!({"name": "Joined", "op": "union", "target": "Ring", "tool": "Rod"}),
    );
}

/// Past the gap: refused, what fits said at the gap. By 0.06 mm the
/// crossing at the far arm is what stops the move, and the words say so;
/// further out the curve where the two meet at the first arm can no longer
/// be followed either, and the whole move is refused for that first (the
/// words of `main` there), what fits still said at the gap.
#[test]
fn a_rods_wall_moved_into_the_ring_it_crosses_is_refused_with_what_fits() {
    for (d, crossing) in [(0.06, true), (0.2, false), (1.0588471070187309, false)] {
        let mut s = session();
        ring_and_rod(&mut s, RHO);
        let reason = failed(
            &mut s,
            "feature.offsetFace",
            json!({"faces": [WALL], "distance": d, "name": "Fatter"}),
        );
        println!("out by {d}: {reason}");
        assert!(reason.contains("is too far"), "{d}: {reason}");
        if crossing {
            assert!(
                reason.contains(
                    "two faces that border each other would cross away from where they meet"
                ),
                "{d}: {reason}"
            );
        }
        assert!(
            reason.contains(WALL) && reason.contains(RING),
            "{d}: {reason}"
        );
        let said = reason
            .split("what fits is below ")
            .nth(1)
            .and_then(|rest| rest.split(' ').next())
            .and_then(|n| n.parse::<f64>().ok())
            .unwrap_or_else(|| panic!("{d}: no size said: {reason}"));
        // Within a hundred-thousandth short of the limit and eight
        // tolerances (of 1e-6 mm) past it: a crossing is told from two
        // tolerances deep (`face_cross_neighbour.rs`).
        assert!(
            (LIMIT * (1.0 - 1e-5)..=LIMIT + 8e-6).contains(&said),
            "{d}: {said} said for the limit {LIMIT}"
        );
    }
}

#[test]
fn a_rods_wall_moved_short_of_the_ring_is_the_union_with_a_fatter_rod() {
    for d in [0.02, 0.04] {
        let mut s = session();
        ring_and_rod(&mut s, RHO);
        built(
            &mut s,
            "feature.offsetFace",
            json!({"faces": [WALL], "distance": d, "name": "Fatter"}),
        );
        let made = body(&mut s, "Fatter");
        assert_eq!(made["valid"], true, "{made}");
        let check = run(&mut s, "document.check", json!({"deep": true}));
        assert_eq!(check["ok"], true, "{d}: {check}");
        let mut other = session();
        ring_and_rod(&mut other, RHO + d);
        let want = body(&mut other, "Joined")["volume"].as_f64().unwrap();
        let got = made["volume"].as_f64().unwrap();
        println!("out by {d}: {got:.12} against the union's {want:.12}");
        assert!(
            (got - want).abs() <= 1e-7 * want,
            "{d}: {got} against the union's {want}"
        );
    }
}
