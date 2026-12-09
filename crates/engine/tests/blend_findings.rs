//! Freeform blends that showcases found refused or wrong, run from their
//! reproducers (a compressor wheel's blades, a lamp shade's cells, a
//! bicycle frame's welds, the turbofan's casing and spinner;
//! docs/design/blends.md › *Blend findings of the impeller and the lamp*,
//! *of the bike and the turbofan*): each builds now and passes the deep
//! check, or is refused with the reason that holds.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;

use common::plain::run;
use craft3d_engine::{Access, Session, Workspace};
use serde_json::{Value, json};

/// A session with the steps of a reproducer run (its `document.check`
/// steps left out), and the results of its steps by feature name.
fn replay(steps: &str) -> (Session, Vec<Value>) {
    let steps: Vec<(String, Value)> = serde_json::from_str(steps).unwrap();
    let mut s = Session::new(Workspace {
        read: Access::None,
        write: Access::None,
    });
    let mut results = Vec::new();
    // `craft3d-cli run` starts from a new document (at the default
    // tolerance) when the script does not open one.
    if steps.first().is_none_or(|(id, _)| id != "file.new") {
        run(&mut s, "file.new", json!({"units": "mm"}));
    }
    for (id, params) in &steps {
        if id == "document.check" {
            continue;
        }
        results.push(run(&mut s, id, params.clone()));
    }
    (s, results)
}

fn feature(session: &mut Session, name: &str) -> Value {
    let document = run(session, "document.inspect", json!({}));
    document["features"]
        .as_array()
        .unwrap()
        .iter()
        .find(|f| f["name"] == name)
        .unwrap_or_else(|| panic!("no feature {name}: {document}"))
        .clone()
}

fn deep_ok(session: &mut Session) {
    let check = run(session, "document.check", json!({"deep": true}));
    assert_eq!(check["ok"], true, "{check}");
}

/// F3: a spline wall's top rim and the edge where it meets a flat end,
/// rounded together (the side meets the spline at 85.5°: the two fillets
/// reach the end's top edge two hundredths of a millimetre apart).
#[test]
fn the_cap_and_the_end_of_a_spline_wall() {
    let (mut s, _) = replay(include_str!("blend_findings/meet-cap-and-end.json"));
    let wall = feature(&mut s, "Wall");
    assert_eq!(wall["status"], "ok", "{wall}");
    deep_ok(&mut s);
}

/// F3 and F4 on the blades themselves: the leading edge and the tip of
/// the full blade and of the splitter, rounded together. The splitter's
/// four fillets build (they had made an invalid body: the shared curve's
/// end was found a third of a tenth of a millimetre off the other
/// fillet's border); on the full blade, whose end face is a strip 0.6 mm
/// wide meeting the blade's sides at a sharp angle, the two meets at the
/// tip take more than the whole tip edge at 0.12 mm and are refused as
/// too large, and build at 0.08 mm.
#[test]
fn the_leading_edges_and_tips_of_the_blades() {
    let (mut s, _) = replay(include_str!("blend_findings/meet-le-tip-blade.json"));
    let splitter = feature(&mut s, "Splitter");
    assert_eq!(splitter["status"], "ok", "{splitter}");
    let blade = feature(&mut s, "Blade");
    assert_eq!(blade["status"], "failed", "{blade}");
    let error = blade["error"].as_str().unwrap_or_default().to_owned();
    assert!(error.contains("too large"), "{error}");
    run(
        &mut s,
        "variable.set",
        json!({"name": "edgeR", "expr": "0.08 mm"}),
    );
    let blade = feature(&mut s, "Blade");
    assert_eq!(blade["status"], "ok", "{blade}");
    deep_ok(&mut s);
}

/// F2: the top rim of a spline blade whose end is buried in a wall: the
/// fillet runs into the wall's face (met at concave edges) and is cut
/// there.
#[test]
fn a_blade_rim_that_runs_into_a_wall() {
    let (mut s, _) = replay(include_str!("blend_findings/edge-into-wall.json"));
    let top = feature(&mut s, "Top");
    assert_eq!(top["status"], "ok", "{top}");
    deep_ok(&mut s);
}

/// F6: a lofted blade's tip fillet at the default tolerance (1e-6 mm)
/// needs more samples than a dense interpolation took.
#[test]
fn a_blade_tip_at_the_default_tolerance() {
    let (mut s, _) = replay(include_str!(
        "blend_findings/approx-tip-fillet-default-tol.json"
    ));
    let blade = feature(&mut s, "Blade");
    assert_eq!(blade["status"], "ok", "{blade}");
    deep_ok(&mut s);
}

/// F1: the root of a spline blade on a plate, extruded and lofted: the
/// root fillet runs out at the blade's end faces, past the corners of
/// the plate's edges along them (lengthened), and the lofted blade's end
/// face is grown to take it.
#[test]
fn the_root_of_a_blade_on_a_plate() {
    for steps in [
        include_str!("blend_findings/root-plate-extruded-spline.json"),
        include_str!("blend_findings/root-plate-loft.json"),
    ] {
        let (mut s, _) = replay(steps);
        let root = feature(&mut s, "Root");
        assert_eq!(root["status"], "ok", "{root}");
        deep_ok(&mut s);
    }
}

/// The lamp shade's B2: the rim of a closed-spline cell cut through the
/// revolved shade, rounded all round. Where the rim crosses from one piece
/// of the shade to the next, the two are tangent only to about 2e-6 rad
/// (cells 70 and 92, refused or not depending on where the cell's seam
/// lay, since that was judged halfway along the edge between the pieces);
/// cell 22 needed more samples than a dense interpolation took.
#[test]
fn the_rims_of_lamp_shade_cells() {
    for steps in [
        include_str!("blend_findings/lamp-cell22-rim-fillet.json"),
        include_str!("blend_findings/lamp-cell70-rim-fillet.json"),
        include_str!("blend_findings/lamp-cell92-rim-fillet.json"),
    ] {
        let (mut s, _) = replay(steps);
        let round = feature(&mut s, "Round");
        assert_eq!(round["status"], "ok", "{round}");
        deep_ok(&mut s);
    }
}

/// The bike's B7: a tube welded into a tube (one closed edge where two
/// cylinders meet, a fitted spline with continuous tangents only), square
/// and at 35°, a stay into the seat tube, the seat tube into the bottom
/// bracket shell. The planes across such an edge turn unevenly at every
/// knot of its curve; the ring's balls are taken in the planes square to
/// the closed path of their centres.
#[test]
fn welds_of_a_tube_into_a_tube() {
    for steps in [
        include_str!("blend_findings/bike-weld-tee-90.json"),
        include_str!("blend_findings/bike-weld-tee-35.json"),
        include_str!("blend_findings/bike-weld-stay-seat-tube.json"),
        include_str!("blend_findings/bike-weld-seat-tube-bb.json"),
    ] {
        let (mut s, _) = replay(steps);
        let weld = feature(&mut s, "Weld");
        assert_eq!(weld["status"], "ok", "{weld}");
        deep_ok(&mut s);
    }
}

/// The bike's B1: welds all round tubes lofted from an oval of tangent
/// arcs into a circle (two sections, and three: the down tube, the top
/// tube, the down tube into the head tube's cone). The lofted faces met at
/// creases between the sections (up to 1.6°), so the weld's chain stopped
/// at the first one ("does not end cleanly"); the loft is tangent there
/// now and the whole weld is built.
#[test]
fn welds_round_tubes_lofted_from_an_oval() {
    for steps in [
        include_str!("blend_findings/bike-weld-tapered-oval.json"),
        include_str!("blend_findings/bike-weld-down-tube.json"),
        include_str!("blend_findings/bike-weld-top-tube.json"),
        include_str!("blend_findings/bike-weld-down-tube-head-tube.json"),
    ] {
        let (mut s, _) = replay(steps);
        let weld = feature(&mut s, "Weld");
        assert_eq!(weld["status"], "ok", "{weld}");
        deep_ok(&mut s);
    }
}

/// The bike's B5: a stay welded to a dropout plate near the weld's size
/// limit. The refinement of the weld's face crept (each pass pushed the
/// steps next to the ones it halved over the bound) and gave up as "could
/// not be approximated"; it builds now, and the same weld on a plain
/// cylinder stay is refused with what stops it, its border running off
/// the stay's wall.
#[test]
fn welds_of_a_stay_to_a_dropout() {
    let (mut s, _) = replay(include_str!("blend_findings/bike-weld-stay-dropout.json"));
    let rear = feature(&mut s, "RearL");
    assert_eq!(rear["status"], "ok", "{rear}");
    deep_ok(&mut s);
    let (mut s, _) = replay(include_str!("blend_findings/bike-weld-cyl-dropout.json"));
    let weld = feature(&mut s, "Weld");
    assert_eq!(weld["status"], "failed", "{weld}");
    let error = weld["error"].as_str().unwrap_or_default().to_owned();
    assert!(error.contains("runs off a face"), "{error}");
}

/// The bike's B2: an oval tube welded to a conical head tube so near the
/// head tube's end that the weld's ball runs past it. Refused as running
/// off the face (the border crosses the end's rim on the cone, which
/// chords of the two curves did not see), no longer an invalid body that
/// could not be meshed.
#[test]
fn a_weld_that_runs_past_the_end_of_the_head_tube() {
    let (mut s, _) = replay(include_str!("blend_findings/bike-weld-oval-head-tube.json"));
    let weld = feature(&mut s, "Weld");
    assert_eq!(weld["status"], "failed", "{weld}");
    let error = weld["error"].as_str().unwrap_or_default().to_owned();
    assert!(error.contains("runs off a face"), "{error}");
}

/// The turbofan's F8: the rim of a spinner whose revolved spline side is
/// two faces (each half of the rim an edge). One half alone goes on
/// smoothly into the other at both ends, so it cannot stop there: refused
/// with that reason (it was "the rolling ball could not be followed"), and
/// with chain the whole rim is built, from 0.5 mm to 2 mm.
///
/// Since 2026-12-08 (the developer's decision on names, option A) both
/// halves of the side answer to its plain name `F2:side(e11)`, so the pair
/// of the finding, `[F2:side(e11), F2:side(e3)]`, takes the whole rim and
/// is built, the body the chain builds; one half alone is named by its own
/// name, `F2:piece(1)/F2:side(e11)`, and refused as before. (Until then the
/// plain pair named the first half and was refused: expectation changed,
/// docs/design/names.md › *Pieces on one surface answer to the first
/// piece's name*.)
#[test]
fn the_rim_of_the_spinner() {
    let steps = include_str!("blend_findings/turbofan-spinner-rim.json");
    let with = |edges: Value, chain: bool, radius: &str| {
        let mut changed: Vec<(String, Value)> = serde_json::from_str(steps).unwrap();
        let last = changed.last_mut().unwrap();
        last.1["edges"] = edges;
        last.1["chain"] = json!(chain);
        last.1["radius"] = json!(radius);
        serde_json::to_string(&changed).unwrap()
    };
    let half = json!([["F2:piece(1)/F2:side(e11)", "F2:side(e3)"]]);
    let (mut s, _) = replay(&with(half, false, "1 mm"));
    let spinner = feature(&mut s, "Spinner");
    assert_eq!(spinner["status"], "failed", "{spinner}");
    let error = spinner["error"].as_str().unwrap_or_default().to_owned();
    assert!(error.contains("goes on smoothly"), "{error}");
    let volume_and_area = |s: &mut Session| {
        let document = run(s, "document.inspect", json!({}));
        let body = document["bodies"]
            .as_array()
            .unwrap()
            .iter()
            .find(|b| b["name"] == "Spinner")
            .unwrap_or_else(|| panic!("no body Spinner: {document}"))
            .clone();
        (
            body["volume"].as_f64().unwrap(),
            body["area"].as_f64().unwrap(),
        )
    };
    let (mut s, _) = replay(steps);
    let spinner = feature(&mut s, "Spinner");
    assert_eq!(spinner["status"], "ok", "the plain pair: {spinner}");
    deep_ok(&mut s);
    let plain = volume_and_area(&mut s);
    let whole = json!([["F2:side(e11)", "F2:side(e3)"]]);
    for radius in ["0.5 mm", "1 mm", "2 mm"] {
        let (mut s, _) = replay(&with(whole.clone(), true, radius));
        let spinner = feature(&mut s, "Spinner");
        assert_eq!(spinner["status"], "ok", "{radius}: {spinner}");
        deep_ok(&mut s);
        if radius == "1 mm" {
            let chained = volume_and_area(&mut s);
            for (a, b) in [(plain.0, chained.0), (plain.1, chained.1)] {
                assert!(
                    (a - b).abs() <= 1e-9 * b.abs(),
                    "the plain pair {plain:?}, the chain {chained:?}"
                );
            }
        }
    }
}

/// The turbofan's F11: the cut edges of a casing whose bore has a groove
/// (cone, cylinder, cone), all rounded in one feature. Where the
/// cylinder's cut edge meets a cone's, the bore's edge between them is
/// concave and the two fillets convex: the ball rolls over that edge from
/// one fillet into the other, a patch not built yet. Refused saying so (it
/// was "fillets of freeform edges that meet in a vertex are not built yet:
/// fillet them one by one", which does not build either); without the
/// cylinder's cut edges the rest is built.
#[test]
fn the_cut_edges_of_a_grooved_casing() {
    let steps = include_str!("blend_findings/turbofan-cut-edges-of-a-grooved-casing.json");
    let (mut s, _) = replay(steps);
    let cut = feature(&mut s, "CutEdges");
    assert_eq!(cut["status"], "failed", "{cut}");
    let error = cut["error"].as_str().unwrap_or_default().to_owned();
    assert!(error.contains("roll over that edge"), "{error}");
    let mut fewer: Vec<(String, Value)> = serde_json::from_str(steps).unwrap();
    let last = fewer.last_mut().unwrap();
    let kept: Vec<Value> = last.1["edges"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|pair| !pair[0].as_str().unwrap().ends_with("side(e11)"))
        .cloned()
        .collect();
    last.1["edges"] = Value::Array(kept);
    let (mut s, _) = replay(&serde_json::to_string(&fewer).unwrap());
    let cut = feature(&mut s, "CutEdges");
    assert_eq!(cut["status"], "ok", "{cut}");
    deep_ok(&mut s);
}
