//! Through the commands: a face moved on a body whose wall already thins
//! to nothing within one shell is built, as 0.3.0 built it; two shells
//! that touch, or one shell meeting itself across air, are refused as on
//! `main` since 2026-11-28 (docs/design/face-operations.md › *A face moved
//! into a face it does not border* › *A touch read as the boolean reads
//! it*; the workshop's `plan/graze-pocket/` and
//! `plan/fuzz-2026-11-28/RECORDS.md`).
//!
//! For a day the face operations' look for faces that meet called every
//! touch inside two faces a body without thickness, also the wall the
//! boolean builds by the developer's rule of 2026-10-18 (a hole whose wall
//! touches a side along a line): no face next to such a wall could be
//! moved. The look now asks the boolean's own rule (`boolean::Contacts`).
//!
//! Each design is a script in `face_op_thinning_wall/` as `craft3d-cli
//! run --script` takes it, `file.new` with its tolerance first. Built: the
//! graze pocket's top moved up 1 mm, the design's form with its back moved
//! out 1 mm (both against their closed forms), random designs 20792406
//! (its bottom moved up 0.5 and 0.1 mm beside a cylinder its revolve cut
//! left tangent to a side: the closed form, block less the disk's part
//! above the bottom times the cylinder's length, which 0.3.0's volumes
//! agree with to 1e-10) and 20813969 (0.3.0's volume). Refused: 20787364,
//! 20794189 and 20815586 (two shells whose faces touch) and 20793748 at
//! −0.0025 mm (a fillet 4.6e-13 mm from a face across air).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::print_stdout
)]

use craft3d_engine::{Session, Workspace};
use serde_json::{Value, json};
use std::path::PathBuf;

/// The session after the design `name`'s steps, each run (a step that
/// fails does not stop the rest).
fn replay(name: &str) -> Session {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/face_op_thinning_wall")
        .join(format!("{name}.json"));
    let steps: Vec<Value> = serde_json::from_str(&std::fs::read_to_string(&path).unwrap()).unwrap();
    let mut session = Session::new(Workspace::unrestricted());
    for step in &steps {
        let (id, params) = (step["command"].as_str().unwrap(), &step["params"]);
        session
            .execute(id, params)
            .unwrap_or_else(|e| panic!("{name}: {id}: {e}"));
    }
    session
}

/// The feature named `feature` of the session's document.
fn feature(session: &mut Session, feature: &str) -> Value {
    let document = session.execute("document.inspect", &json!({})).unwrap();
    document["features"]
        .as_array()
        .unwrap()
        .iter()
        .find(|f| f["name"] == feature)
        .unwrap_or_else(|| panic!("no feature {feature}"))
        .clone()
}

/// The design `name` builds `last` (its status ok, the deep check with no
/// problem for it), of `volume` within the tolerance times its area.
fn builds(name: &str, last: &str, volume: f64) {
    let mut session = replay(name);
    let found = feature(&mut session, last);
    assert_eq!(found["status"], "ok", "{name}: {found}");
    let document = session.execute("document.inspect", &json!({})).unwrap();
    let tol = document["tolerance"]["linear"].as_f64().unwrap();
    let measured = session
        .execute("document.measure", &json!({"feature": last}))
        .unwrap();
    let (got, area) = (
        measured["volume"].as_f64().unwrap(),
        measured["area"].as_f64().unwrap(),
    );
    println!("{name}: {last} built, volume {got} against {volume}");
    assert!(
        (got - volume).abs() <= tol * area,
        "{name}: volume {got} against {volume}, allowed {}",
        tol * area
    );
    let check = session
        .execute("document.check", &json!({"deep": true}))
        .unwrap();
    for problem in check["problems"].as_array().unwrap() {
        assert_ne!(problem["feature"], found["id"], "{name}: {problem}");
    }
}

/// The design `name` refuses `last`, in words that contain `words`; the
/// refusal.
fn refuses(name: &str, last: &str, words: &str) -> String {
    let mut session = replay(name);
    let found = feature(&mut session, last);
    assert_eq!(found["status"], "failed", "{name}: {last} built");
    let error = found["error"].as_str().unwrap_or_default().to_string();
    println!("{name}: {last} refused: {error}");
    assert!(error.contains(words), "{name}: {error}");
    error
}

#[test]
fn a_face_moved_beside_a_wall_that_thins_to_nothing_is_built() {
    // 20 x 20 x 31 less the disk of radius 12 about x = -2 within the
    // section, 402.829 629 6, times 6.
    builds("graze_top", "O", 9_983.022_226_989_151);
    // 7.5 x 13.5 x 7.5 less the disk of radius 5 within x -5..2.5,
    // z -3.75..3.75, times 2.5.
    builds("seed_back", "O", 628.491_221_887_119_3);
}

#[test]
fn random_designs_with_such_a_wall_move_their_faces_as_0_3_0_did() {
    // The block x -5..2.5, y 3.75..11.25, z from the moved bottom to 8.75,
    // less the cylinder of radius 5 about the y axis for y 5..7.5, within
    // x <= 2.5 and above the bottom (0.3.0: 538.157 828 875 and
    // 554.542 307 164).
    builds("s20792406_n7_0_5", "N7", 538.157_828_874_943_2);
    builds("s20792406_n7_0_1", "N7", 554.542_307_163_676_5);
    // 0.3.0's body.
    builds("s20813969", "N8", 7_990.183_497_126_206);
    // Further, the bottom comes to the cylinder's wall: refused, saying
    // what fits (0.3.0 said above -0.78509 mm, which did not fit).
    refuses(
        "s20792406_n7_1_25",
        "N7",
        "would pass through another part of the body",
    );
}

#[test]
fn two_shells_that_touch_and_a_shell_that_meets_itself_across_air_stay_refused() {
    let touch = "would touch another part of the body";
    refuses("s20787364", "N6", touch);
    refuses("s20794189", "N9", touch);
    refuses("s20815586", "N3", touch);
    refuses("s20793748_n7", "N7", touch);
}
