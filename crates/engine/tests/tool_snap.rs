//! A fillet, a chamfer and a shell whose own cut ends a hair before
//! another part of the body, through the commands (the kernel's side:
//! crates/kernel/tests/tool_snap.rs; docs/design/booleans.md ›
//! *Tolerant modelling, stage 3*; the developer's decision of 2026-12-01).
//!
//! The shape cut for a blend goes on past the end of its edge by the
//! blend's size, and a shell's hollow comes out through an open face by
//! the thickness. Where a second part of the body stands 1.5 tolerances
//! past that, the boolean that makes the cut refuses it at the edge of
//! tolerance, and until 2026-12-01 the feature failed with it. Now the
//! feature is tried once more with that boolean at four times the
//! tolerance and builds the body the same feature gives when the part
//! touches: here with no entity looser than the document's tolerance
//! (the cut only touches the other part), valid to the deep check, and of
//! the volume worked out by hand. At the scales 1e-3, 1 and 1e6.
//!
//! Beside each: the part 2.5 tolerances off, clear of the band, which
//! builds as it always did; and both in a document whose cap on an
//! entity's own tolerance is the tolerance itself (`loosest`), where no
//! second try is made: 1.5 tolerances off the feature fails in the words
//! it had, 2.5 off it builds.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;

use common::checked::{assert_solid, built, failed, run, session};
use craft3d_engine::Session;
use serde_json::{Value, json};
use std::f64::consts::PI;

const SCALES: [f64; 3] = [1e-3, 1.0, 1e6];

/// Tolerances off: in the band (half to twice the tolerance), and clear
/// of it.
const GAPS: [f64; 2] = [1.5, 2.5];

/// A new document in millimetres whose tolerance fits parts of size `k`;
/// `capped`: no entity may be looser than that tolerance.
fn document(s: &mut Session, k: f64, capped: bool) {
    let mut params = json!({"units": "mm", "tolerance": 1e-6 * k});
    if capped {
        params["loosest"] = json!(1e-6 * k);
    }
    run(s, "file.new", params);
}

/// The top and the front of the drilled block, as the union with the
/// lump names them.
const TOP: &str = "F5:copy(0)/F3:copy(0)/F1:face(1)";
const FRONT: &str = "F5:copy(0)/F3:copy(0)/F1:face(2)";

/// A block 10 × 6 × 4 with a hole of radius 1 through its top (so the
/// edge between its top and its front is blended by a tool and the
/// boolean, not in place), and a lump 4 × 10 × 8 in the same body whose
/// near face stands `gap` tolerances past x = 11, where the tool of a
/// blend of size 1 on that edge ends.
fn drilled_block_and_lump(s: &mut Session, k: f64, gap: f64) {
    built(
        s,
        "feature.block",
        json!({"size": [10.0 * k, 6.0 * k, 4.0 * k], "name": "Block"}),
    );
    built(
        s,
        "feature.cylinder",
        json!({"radius": k, "height": 6.0 * k, "position": [5.0 * k, 4.0 * k, -k],
               "name": "Drill"}),
    );
    built(
        s,
        "feature.boolean",
        json!({"op": "subtract", "target": "Block", "tool": "Drill", "name": "Drilled"}),
    );
    let x = (11.0 + gap * 1e-6) * k;
    built(
        s,
        "feature.block",
        json!({"size": [4.0 * k, 10.0 * k, 8.0 * k], "position": [x, -2.0 * k, -2.0 * k],
               "name": "Lump"}),
    );
    built(
        s,
        "feature.boolean",
        json!({"op": "union", "target": "Drilled", "tool": "Lump", "name": "Both"}),
    );
}

/// The drilled block and the lump, their volume at scale 1.
const DRILLED_AND_LUMP: f64 = 240.0 - 4.0 * PI + 320.0;

/// No body of the document has an entity with a tolerance of its own.
fn no_loose_body(s: &mut Session, what: &str) {
    let check = run(s, "document.check", json!({}));
    let loose = check.get("loose").cloned().unwrap_or(Value::Null);
    assert!(
        loose.is_null() || loose == json!([]),
        "{what}: loose bodies: {loose}"
    );
}

/// The blend `command` of size 1 along the drilled block's front edge:
/// built with the volume `volume` (at scale 1) whatever the gap, and in a
/// capped document failed in the band as it was.
fn blend_beside_a_lump(command: &str, size: &str, cuts: &str, volume: f64) {
    for k in SCALES {
        for gap in GAPS {
            for capped in [false, true] {
                let what = format!("{command}, scale {k}, {gap} tolerances off, capped {capped}");
                let mut s = session();
                document(&mut s, k, capped);
                drilled_block_and_lump(&mut s, k, gap);
                let mut params = json!({"edges": [[TOP, FRONT]], "name": "Blend"});
                params[size] = json!(k);
                if capped && gap < 2.0 {
                    let why = failed(&mut s, command, params);
                    assert!(
                        why.contains(cuts) && why.contains("(at the edge of tolerance)"),
                        "{what}: {why}"
                    );
                    continue;
                }
                built(&mut s, command, params);
                assert_solid(&mut s, "Blend", volume, None, k);
                no_loose_body(&mut s, &what);
            }
        }
    }
}

#[test]
fn a_chamfer_whose_cut_ends_beside_another_part() {
    // The prism 1 × 1 / 2 along the edge of 10 is gone.
    blend_beside_a_lump(
        "feature.chamfer",
        "distance",
        "the boolean that cuts this chamfer refused it",
        DRILLED_AND_LUMP - 5.0,
    );
}

#[test]
fn a_fillet_whose_cut_ends_beside_another_part() {
    // What a ball of radius 1 leaves of the corner along the edge of 10 is
    // gone: (1 − π/4) · 10.
    blend_beside_a_lump(
        "feature.fillet",
        "radius",
        "the boolean that cuts this fillet refused it",
        DRILLED_AND_LUMP - (1.0 - 0.25 * PI) * 10.0,
    );
}

#[test]
fn a_shell_whose_hollow_comes_out_beside_another_part() {
    for k in SCALES {
        for gap in GAPS {
            for capped in [false, true] {
                let what = format!("shell, scale {k}, {gap} tolerances off, capped {capped}");
                let mut s = session();
                document(&mut s, k, capped);
                // A block 10 × 4 × 4 open at its face x = 10 with walls
                // of 1: its hollow comes out to x = 11, and a lump
                // 4 × 8 × 8 of the same body stands `gap` tolerances past
                // that.
                built(
                    &mut s,
                    "feature.block",
                    json!({"size": [10.0 * k, 4.0 * k, 4.0 * k], "name": "Block"}),
                );
                let x = (11.0 + gap * 1e-6) * k;
                built(
                    &mut s,
                    "feature.block",
                    json!({"size": [4.0 * k, 8.0 * k, 8.0 * k],
                           "position": [x, -2.0 * k, -2.0 * k], "name": "Lump"}),
                );
                built(
                    &mut s,
                    "feature.boolean",
                    json!({"op": "union", "target": "Block", "tool": "Lump", "name": "Both"}),
                );
                let params = json!({"source": "Both", "thickness": k,
                                    "open": ["F3:copy(0)/F1:face(5)"], "name": "Hollow"});
                if capped && gap < 2.0 {
                    let why = failed(&mut s, "feature.shell", params);
                    assert!(
                        why.contains("the boolean that makes this refused it")
                            && why.contains("(at the edge of tolerance)"),
                        "{what}: {why}"
                    );
                    continue;
                }
                built(&mut s, "feature.shell", params);
                // The block less its hollow 9 × 2 × 2, and the lump less
                // its cavity 2 × 6 × 6.
                assert_solid(&mut s, "Hollow", (160.0 - 36.0) + (256.0 - 72.0), None, k);
                no_loose_body(&mut s, &what);
            }
        }
    }
}
