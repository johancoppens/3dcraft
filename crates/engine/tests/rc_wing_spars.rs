//! The RC wing Jig's spars against its ribs (`3dcraft-jigs`, jig 23, as
//! published; the Jig itself is the fixture: its two bodies as STEP are
//! larger, a rib carrying the whole wing's skin, and the sweep below sets
//! its parameters). The top spar's top face holds the line of the rib's
//! upper skin at 30 % of the chord, the skin's crest, which stands up to
//! two thirds of the tolerance over the spar's plane and falls below it on
//! both sides; the faces never meet (the rib's slot cuts the skin away
//! over the spar). The bound of a touch along a curve (2026-12-08) took
//! the crest past half the tolerance for a crossing and refused the
//! meeting as a touch along a curve without a closed form, at four of the
//! Jig's 133 range points and at 55 of 212 measures near them
//! (2026-12-10); `main` answers them clear. The bound went: the disc of a
//! touch along a curve is its rings' again (`docs/design/booleans.md` ›
//! *A closed curve inside a disc*).
//!
//! Each clearance is held two ways. The proof, from the Jig's own
//! dimensions: the spar lies `slot_floor_gap` (0.05 mm) over its slot's
//! floor and the slot cuts the rib's skin away over it, so its least
//! clearance to the ribs is more than 0 and no more than that gap plus the
//! tolerance (0.01 mm; the Jig's assertion 10 measures the gap at 0.05 ±
//! 0.02). The pin, a regression test only: what `main` before the bound
//! (7e7d5052) answers by the same path (the Jig opened, the point set,
//! both spars measured; Check 48473902699), to 1e-12.

#![allow(clippy::unwrap_used, clippy::panic, clippy::indexing_slicing)]

use craft3d_engine::{Session, Workspace};
use serde_json::{Value, json};

/// The Jig's `slot_floor_gap` and its document's tolerance, in mm.
const SLOT_FLOOR_GAP: f64 = 0.05;
const TOLERANCE: f64 = 0.01;

const JIG: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/tests/rc_wing/rc-wing.3dcraftjig"
);

/// The clearance of `spar` to the ribs, or the words of the refusal.
fn clearance(s: &mut Session, spar: &str) -> Result<f64, String> {
    let out = s
        .execute("measure.clearance", &json!({"from": spar, "to": "Ribs"}))
        .map_err(|e| e.to_string())?;
    if out["least"]["status"] != "clear" {
        return Err(format!("not clear: {out}"));
    }
    out["clearance"]
        .as_f64()
        .ok_or_else(|| format!("no clearance: {out}"))
}

/// The Jig at `values`, both spars measured against `main`'s answers
/// (`None`: `main` refused it too).
fn held(what: &str, values: &Value, top: Option<f64>, bottom: Option<f64>) -> Vec<String> {
    let mut s = Session::new(Workspace::unrestricted());
    s.execute("file.open", &json!({"path": JIG})).unwrap();
    if let Err(e) = s.execute("param.set", &json!({"values": values})) {
        return vec![format!("{what}: param.set: {e}")];
    }
    let mut wrong = Vec::new();
    for (spar, main) in [("Top spar", top), ("Bottom spar", bottom)] {
        let got = clearance(&mut s, spar);
        println!("WING {what} {spar}: {got:?} (main {main:?})");
        match (got, main) {
            // The proof (the Jig's dimensions) and the pin (`main`'s digits).
            (Ok(c), Some(m))
                if c > 0.0 && c <= SLOT_FLOOR_GAP + TOLERANCE && (c - m).abs() <= 1e-12 => {}
            (Err(_), None) => {}
            (got, main) => wrong.push(format!("{what} {spar}: {got:?}, main {main:?}")),
        }
    }
    wrong
}

/// The four range points the bound refused (65, 90: choices; 124, 128:
/// random points of seed 1), the top spar's crest 0.505 to 0.66
/// tolerances over its plane.
#[test]
fn the_spars_are_clear_of_the_ribs_at_the_four_points() {
    let mut wrong = Vec::new();
    for (index, values, top, bottom) in [
        (
            65,
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            0.04999890089292545,
            0.04999863104263793,
        ),
        (
            90,
            json!({"camber_choice": "27", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            0.04999352413228494,
            0.04999999427202157,
        ),
        (
            124,
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            0.04998064766093367,
            0.049996966669513296,
        ),
        (
            128,
            json!({"camber_choice": "18", "covering": "2", "flying_weight": "560 g", "rib_count": "16", "rib_sheet": "2 mm", "root_chord": "210 mm", "spar_choice": "4", "sweep_angle": "15 deg", "thickness_digits": "13", "tip_chord": "130 mm", "washout": "1.5 deg", "wing_span": "1020 mm"}),
            0.04999347327622861,
            0.0499995466184498,
        ),
    ] {
        wrong.extend(held(
            &format!("point {index}"),
            &values,
            Some(top),
            Some(bottom),
        ));
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
}

/// PROBE (ignored, some minutes): settings near the four points, one
/// parameter changed (washout, sweep, rib count and sheet, spar stock,
/// camber), as `main` answers them: 211 measures clear, and one `main`
/// refuses too (point 124 at a sweep of 15 degrees, the top spar).
#[test]
#[ignore = "probe: cargo test --release -- --ignored --nocapture"]
fn probe_the_spars_near_the_four_points() {
    let mut wrong = Vec::new();
    let settings: Vec<(&str, Value, Option<f64>, Option<f64>)> = vec![
        (
            "p65 washout 0 deg",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "0 deg", "wing_span": "1200 mm"}),
            Some(0.049998774756718864),
            Some(0.049998774756690546),
        ),
        (
            "p65 washout 0.5 deg",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "0.5 deg", "wing_span": "1200 mm"}),
            Some(0.04999880732824918),
            Some(0.04999784347445919),
        ),
        (
            "p65 washout 1 deg",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "1 deg", "wing_span": "1200 mm"}),
            Some(0.04999810186358832),
            Some(0.04999819011027486),
        ),
        (
            "p65 washout 1.5 deg",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "1.5 deg", "wing_span": "1200 mm"}),
            Some(0.04999887050852679),
            Some(0.04999822140090847),
        ),
        (
            "p65 washout 2 deg",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999890089292545),
            Some(0.04999863104263793),
        ),
        (
            "p65 washout 2.5 deg",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2.5 deg", "wing_span": "1200 mm"}),
            Some(0.049998930530141504),
            Some(0.04999783746213804),
        ),
        (
            "p65 washout 3 deg",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "3 deg", "wing_span": "1200 mm"}),
            Some(0.04999895943163741),
            Some(0.04999856152330224),
        ),
        (
            "p65 washout 4 deg",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "4 deg", "wing_span": "1200 mm"}),
            Some(0.049998670698590236),
            Some(0.04999848357382858),
        ),
        (
            "p124 washout 0 deg",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "0 deg", "wing_span": "1270 mm"}),
            Some(0.049977500457690886),
            Some(0.04999708982073048),
        ),
        (
            "p124 washout 0.5 deg",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "0.5 deg", "wing_span": "1270 mm"}),
            Some(0.049978265021813524),
            Some(0.04999702882810849),
        ),
        (
            "p124 washout 1 deg",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04998064766093367),
            Some(0.049996966669513296),
        ),
        (
            "p124 washout 1.5 deg",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1.5 deg", "wing_span": "1270 mm"}),
            Some(0.0499769809584432),
            Some(0.0499969033332695),
        ),
        (
            "p124 washout 2 deg",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "2 deg", "wing_span": "1270 mm"}),
            Some(0.049977373117418435),
            Some(0.04999683880778755),
        ),
        (
            "p124 washout 2.5 deg",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "2.5 deg", "wing_span": "1270 mm"}),
            Some(0.04998107499055519),
            Some(0.04999677308164323),
        ),
        (
            "p124 washout 3 deg",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "3 deg", "wing_span": "1270 mm"}),
            Some(0.049977052450000954),
            Some(0.04999612795409116),
        ),
        (
            "p124 washout 4 deg",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "4 deg", "wing_span": "1270 mm"}),
            Some(0.04998109991629974),
            Some(0.04999561497729636),
        ),
        (
            "p65 sweep 0 deg",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "0 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999829461304546),
            Some(0.04999852567366041),
        ),
        (
            "p65 sweep 3 deg",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "3 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.049998389057013294),
            Some(0.04999858197223037),
        ),
        (
            "p65 sweep 6 deg",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999890089292545),
            Some(0.04999863104263793),
        ),
        (
            "p65 sweep 9 deg",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "9 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999890089294621),
            Some(0.049998228028335194),
        ),
        (
            "p65 sweep 12 deg",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "12 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.049998687326148795),
            Some(0.04999863592741416),
        ),
        (
            "p65 sweep 15 deg",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "15 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999890089292545),
            Some(0.049998241877081365),
        ),
        (
            "p65 sweep 19 deg",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "19 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999867240917676),
            Some(0.04999816151798062),
        ),
        (
            "p65 sweep 22 deg",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "22 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999840969995266),
            Some(0.04999856362829676),
        ),
        (
            "p65 sweep 25 deg",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "25 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999802200210562),
            Some(0.04999792383082836),
        ),
        (
            "p124 sweep 0 deg",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "0 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04997811149549239),
            Some(0.049996489861323164),
        ),
        (
            "p124 sweep 3 deg",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "3 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.03467288011733364),
            Some(0.034660408945282516),
        ),
        (
            "p124 sweep 6 deg",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "6 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04997858460569693),
            Some(0.049996803363240847),
        ),
        (
            "p124 sweep 9 deg",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "9 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04998064766097116),
            Some(0.049996474239948935),
        ),
        (
            "p124 sweep 12 deg",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "12 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04997861875394671),
            Some(0.04999696666952435),
        ),
        (
            "p124 sweep 15 deg",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "15 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            None,
            Some(0.0499969666695181),
        ),
        (
            "p124 sweep 19 deg",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04998064766093367),
            Some(0.049996966669513296),
        ),
        (
            "p124 sweep 22 deg",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "22 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04998064766096978),
            Some(0.04999648986129474),
        ),
        (
            "p124 sweep 25 deg",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "25 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.049978138847949084),
            Some(0.0499969666695181),
        ),
        (
            "p65 ribs 8",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "8", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.049997947239595816),
            Some(0.049998411622129195),
        ),
        (
            "p65 ribs 10",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "10", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999834998102692),
            Some(0.04999816778239128),
        ),
        (
            "p65 ribs 12",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999890089292545),
            Some(0.04999863104263793),
        ),
        (
            "p65 ribs 14",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "14", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.0499989008929291),
            Some(0.04999863592741547),
        ),
        (
            "p65 ribs 16",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "16", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.049998863704926906),
            Some(0.04999822420098008),
        ),
        (
            "p65 ribs 18",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "18", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999838688244455),
            Some(0.04999863592741374),
        ),
        (
            "p65 ribs 20",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "20", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999890089293265),
            Some(0.04999863592741395),
        ),
        (
            "p65 sheet 1.5 mm",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999890089294153),
            Some(0.049998300684322615),
        ),
        (
            "p65 sheet 2 mm",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "2 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999890089294013),
            Some(0.04999863592738088),
        ),
        (
            "p65 sheet 2.5 mm",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "2.5 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.049998395190603444),
            Some(0.04999816778232899),
        ),
        (
            "p65 sheet 3 mm",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999890089292545),
            Some(0.04999863104263793),
        ),
        (
            "p65 sheet 4 mm",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "4 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999869952221608),
            Some(0.04999863592740209),
        ),
        (
            "p124 ribs 8",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "8", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04997910436983369),
            Some(0.04999666293862469),
        ),
        (
            "p124 ribs 10",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "10", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04998064766097511),
            Some(0.04999657709409636),
        ),
        (
            "p124 ribs 12",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04998064766093367),
            Some(0.049996966669513296),
        ),
        (
            "p124 ribs 14",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "14", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04997581333823667),
            Some(0.04999696666951716),
        ),
        (
            "p124 ribs 16",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "16", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04997910436985976),
            Some(0.049996375226525155),
        ),
        (
            "p124 ribs 18",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "18", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04998035008651181),
            Some(0.04999666858269366),
        ),
        (
            "p124 ribs 20",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "20", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.049980647660953795),
            Some(0.049996966669513296),
        ),
        (
            "p124 sheet 1.5 mm",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04998064766093367),
            Some(0.049996966669513296),
        ),
        (
            "p124 sheet 2 mm",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "2 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.049977780918514986),
            Some(0.049996297585853264),
        ),
        (
            "p124 sheet 2.5 mm",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "2.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04998064766097472),
            Some(0.049996898420478074),
        ),
        (
            "p124 sheet 3 mm",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04997889416216483),
            Some(0.04999696666952565),
        ),
        (
            "p65 spar 3",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999890089292545),
            Some(0.04999863104263793),
        ),
        (
            "p65 spar 5",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "5", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999808839796638),
            Some(0.04999863592737077),
        ),
        (
            "p65 spar 6",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "6", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999824298557765),
            Some(0.04999863592737602),
        ),
        (
            "p90 spar 3",
            json!({"camber_choice": "27", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999352413228494),
            Some(0.04999999427202157),
        ),
        (
            "p90 spar 5",
            json!({"camber_choice": "27", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "5", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999325928418),
            Some(0.049999517434922876),
        ),
        (
            "p90 spar 6",
            json!({"camber_choice": "27", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "6", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999543130659333),
            Some(0.049999575578678866),
        ),
        (
            "p124 spar 1",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "1", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04997910436977694),
            Some(0.04999696666952528),
        ),
        (
            "p124 spar 2",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04998064766093367),
            Some(0.049996966669513296),
        ),
        (
            "p124 spar 3",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "3", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04998047150874212),
            Some(0.049996966669513296),
        ),
        (
            "p124 spar 4",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "4", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04998064766097945),
            Some(0.049996966669515065),
        ),
        (
            "p124 spar 5",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "5", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04997885253985891),
            Some(0.04999695178323898),
        ),
        (
            "p124 spar 6",
            json!({"camber_choice": "18", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "6", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.049979104369834444),
            Some(0.04999696666951392),
        ),
        (
            "p128 spar 1",
            json!({"camber_choice": "18", "covering": "2", "flying_weight": "560 g", "rib_count": "16", "rib_sheet": "2 mm", "root_chord": "210 mm", "spar_choice": "1", "sweep_angle": "15 deg", "thickness_digits": "13", "tip_chord": "130 mm", "washout": "1.5 deg", "wing_span": "1020 mm"}),
            Some(0.04999165054234965),
            Some(0.049998313157950953),
        ),
        (
            "p128 spar 3",
            json!({"camber_choice": "18", "covering": "2", "flying_weight": "560 g", "rib_count": "16", "rib_sheet": "2 mm", "root_chord": "210 mm", "spar_choice": "3", "sweep_angle": "15 deg", "thickness_digits": "13", "tip_chord": "130 mm", "washout": "1.5 deg", "wing_span": "1020 mm"}),
            Some(0.04999088756964408),
            Some(0.049999308202034715),
        ),
        (
            "p128 spar 4",
            json!({"camber_choice": "18", "covering": "2", "flying_weight": "560 g", "rib_count": "16", "rib_sheet": "2 mm", "root_chord": "210 mm", "spar_choice": "4", "sweep_angle": "15 deg", "thickness_digits": "13", "tip_chord": "130 mm", "washout": "1.5 deg", "wing_span": "1020 mm"}),
            Some(0.04999347327622861),
            Some(0.0499995466184498),
        ),
        (
            "p128 spar 5",
            json!({"camber_choice": "18", "covering": "2", "flying_weight": "560 g", "rib_count": "16", "rib_sheet": "2 mm", "root_chord": "210 mm", "spar_choice": "5", "sweep_angle": "15 deg", "thickness_digits": "13", "tip_chord": "130 mm", "washout": "1.5 deg", "wing_span": "1020 mm"}),
            Some(0.049989696044542405),
            Some(0.04999850258094825),
        ),
        (
            "p128 spar 6",
            json!({"camber_choice": "18", "covering": "2", "flying_weight": "560 g", "rib_count": "16", "rib_sheet": "2 mm", "root_chord": "210 mm", "spar_choice": "6", "sweep_angle": "15 deg", "thickness_digits": "13", "tip_chord": "130 mm", "washout": "1.5 deg", "wing_span": "1020 mm"}),
            Some(0.04999088756962129),
            Some(0.049998397801843626),
        ),
        (
            "p65 camber 1",
            json!({"camber_choice": "1", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999890089292545),
            Some(0.04999863104263793),
        ),
        (
            "p65 camber 3",
            json!({"camber_choice": "3", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999847959477615),
            Some(0.04999903318023695),
        ),
        (
            "p65 camber 5",
            json!({"camber_choice": "5", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999760358958909),
            Some(0.04999892572913003),
        ),
        (
            "p65 camber 7",
            json!({"camber_choice": "7", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999679246231508),
            Some(0.04999935374064226),
        ),
        (
            "p65 camber 9",
            json!({"camber_choice": "9", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999711918964265),
            Some(0.04999867190165904),
        ),
        (
            "p65 camber 11",
            json!({"camber_choice": "11", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999798987756778),
            Some(0.0499986794379319),
        ),
        (
            "p65 camber 13",
            json!({"camber_choice": "13", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999614075160841),
            Some(0.04999903756439582),
        ),
        (
            "p65 camber 15",
            json!({"camber_choice": "15", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.049996537419421394),
            Some(0.049999296692232326),
        ),
        (
            "p65 camber 17",
            json!({"camber_choice": "17", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.049996851183058307),
            Some(0.04999980656087295),
        ),
        (
            "p65 camber 19",
            json!({"camber_choice": "19", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.049995054537648194),
            Some(0.04999977187273108),
        ),
        (
            "p65 camber 21",
            json!({"camber_choice": "21", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.049997423360376395),
            Some(0.04999962023740854),
        ),
        (
            "p65 camber 23",
            json!({"camber_choice": "23", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999611255758365),
            Some(0.049999936292995005),
        ),
        (
            "p65 camber 25",
            json!({"camber_choice": "25", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.049996665229145205),
            Some(0.04999984435741967),
        ),
        (
            "p65 camber 27",
            json!({"camber_choice": "27", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999352413228494),
            Some(0.04999999427202157),
        ),
        (
            "p65 camber 29",
            json!({"camber_choice": "29", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.04999358983553333),
            Some(0.049999029053547854),
        ),
        (
            "p65 camber 31",
            json!({"camber_choice": "31", "covering": "2", "flying_weight": "950 g", "rib_count": "12", "rib_sheet": "3 mm", "root_chord": "200 mm", "spar_choice": "3", "sweep_angle": "6 deg", "thickness_digits": "12", "tip_chord": "130 mm", "washout": "2 deg", "wing_span": "1200 mm"}),
            Some(0.049995016844346034),
            Some(0.04999962525131275),
        ),
        (
            "p124 camber 1",
            json!({"camber_choice": "1", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04998872865589484),
            Some(0.04998685515260529),
        ),
        (
            "p124 camber 3",
            json!({"camber_choice": "3", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.0499886008603964),
            Some(0.04999154355503389),
        ),
        (
            "p124 camber 5",
            json!({"camber_choice": "5", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04998896215601886),
            Some(0.04998812575154921),
        ),
        (
            "p124 camber 7",
            json!({"camber_choice": "7", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.049986264499633185),
            Some(0.04999333583839332),
        ),
        (
            "p124 camber 9",
            json!({"camber_choice": "9", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04998495345574194),
            Some(0.04999212941946796),
        ),
        (
            "p124 camber 11",
            json!({"camber_choice": "11", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04998542130256749),
            Some(0.04999149001306574),
        ),
        (
            "p124 camber 13",
            json!({"camber_choice": "13", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.049983530364317644),
            Some(0.04999566203151221),
        ),
        (
            "p124 camber 15",
            json!({"camber_choice": "15", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.049984836097427),
            Some(0.04999445317734063),
        ),
        (
            "p124 camber 17",
            json!({"camber_choice": "17", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.0499788582950659),
            Some(0.04999624969307371),
        ),
        (
            "p124 camber 19",
            json!({"camber_choice": "19", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04998139580859448),
            Some(0.04999599252814156),
        ),
        (
            "p124 camber 21",
            json!({"camber_choice": "21", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.049983551657285366),
            Some(0.049995384196581935),
        ),
        (
            "p124 camber 23",
            json!({"camber_choice": "23", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04997371943493779),
            Some(0.04999803861499505),
        ),
        (
            "p124 camber 25",
            json!({"camber_choice": "25", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04998008506742548),
            Some(0.049995474489915426),
        ),
        (
            "p124 camber 27",
            json!({"camber_choice": "27", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04997064527123499),
            Some(0.049998758023878834),
        ),
        (
            "p124 camber 29",
            json!({"camber_choice": "29", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.0499755055413993),
            Some(0.049998599481956396),
        ),
        (
            "p124 camber 31",
            json!({"camber_choice": "31", "covering": "1", "flying_weight": "1670 g", "rib_count": "12", "rib_sheet": "1.5 mm", "root_chord": "300 mm", "spar_choice": "2", "sweep_angle": "19 deg", "thickness_digits": "18", "tip_chord": "163 mm", "washout": "1 deg", "wing_span": "1270 mm"}),
            Some(0.04997701864312873),
            Some(0.04999648685141949),
        ),
    ];
    for (what, values, top, bottom) in &settings {
        wrong.extend(held(what, values, *top, *bottom));
    }
    println!(
        "WING-TOTAL {} settings, {} measures not as main",
        settings.len(),
        wrong.len()
    );
    assert!(wrong.is_empty(), "{wrong:#?}");
}
