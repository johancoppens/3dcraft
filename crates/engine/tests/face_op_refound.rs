//! Through the commands: an offset or a shell whose edge is no line and no
//! circle is built, or refused saying what fits, where it said *"the edge
//! could not be found again where its faces meet"* with a size that was
//! no limit (docs/design/face-operations.md › *An edge found again where
//! its faces meet now*; the random designs of 2026-11-30, the workshop's
//! `plan/face-op-refind/RECORDS.md`).
//!
//! Four of those designs, reduced: each a script in `face_op_refound/` as
//! `craft3d-cli run --script` takes it, `file.new` with its tolerance
//! first.
//!
//! - 20788619: a ring cut through its middle at a slant, its two cut
//!   faces moved out 5 mm. Too far: the two ovals of the cut meet at
//!   1.58249 mm (closed form); `main` said *below 0.0291752 mm*. Moved
//!   1 mm, the ring cut where the plane has moved to.
//! - 20798212 (at a thousandth): the tube of a ring ended by the side of
//!   a box, the side moved out 5 µm. Too far: at 2.5 µm the plane reaches
//!   the ring's inner radius and the oval round the tube is one curve
//!   with the oval round its other arm; `main` said *below 0.0000308501
//!   mm*. Moved 1.5 µm, the ring within the wider box.
//! - 20797014 (a thousand times): the tip of a cone above a slanted cut,
//!   its wall moved in 625 mm: built, the tip of the thinner cone, by its
//!   closed form; `main` said *above -255.495 mm*.
//! - 20785242: half a ring, shelled 1.25 mm open at its cut: built, the
//!   half ring less the half ring of a tube 1.25 mm thinner; `main` said
//!   *below 0.00816822 mm*.
//! - 20784158 (the review of 2026-12-02): a ring and a rod united, cut by
//!   a plane, shelled 0.625 mm closed. Too far, the face on the ring
//!   leaving too little room for its mesh's seam; the size said builds,
//!   the body less the ring and the rod each worn by it, cut by the plane
//!   moved in by it. Without the hold of a ring's face to room for its
//!   seams (`tweak::chart::seam_room`) it said *below 0.201796 mm*, a size
//!   the regeneration's mesh refused; `main` said *below 0.115634 mm*.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::print_stdout
)]

use craft3d_engine::{Session, Workspace};
use serde_json::{Value, json};
use std::f64::consts::PI;
use std::path::PathBuf;

/// The session after `steps`, each run (a feature that fails does not
/// stop the rest).
fn run(name: &str, steps: &[Value]) -> Session {
    let mut session = Session::new(Workspace::unrestricted());
    for step in steps {
        let (id, params) = (step["command"].as_str().unwrap(), &step["params"]);
        session
            .execute(id, params)
            .unwrap_or_else(|e| panic!("{name}: {id}: {e}"));
    }
    session
}

/// The steps of the design `name`.
fn design(name: &str) -> Vec<Value> {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/face_op_refound")
        .join(format!("{name}.json"));
    serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap()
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

/// The volume and the area of the feature `last`, which is built (its
/// status ok, the deep check with no problem for it).
fn built(what: &str, session: &mut Session, last: &str) -> (f64, f64) {
    let found = feature(session, last);
    assert_eq!(found["status"], "ok", "{what}: {found}");
    let measured = session
        .execute("document.measure", &json!({"feature": last}))
        .unwrap();
    let check = session
        .execute("document.check", &json!({"deep": true}))
        .unwrap();
    for problem in check["problems"].as_array().unwrap() {
        assert_ne!(problem["feature"], found["id"], "{what}: {problem}");
    }
    (
        measured["volume"].as_f64().unwrap(),
        measured["area"].as_f64().unwrap(),
    )
}

/// Holds the feature `last` to being built, of `volume` within the
/// tolerance times its area.
fn builds(what: &str, session: &mut Session, last: &str, volume: f64) {
    let (got, area) = built(what, session, last);
    let document = session.execute("document.inspect", &json!({})).unwrap();
    let tol = document["tolerance"]["linear"].as_f64().unwrap();
    println!("{what}: {last} built, volume {got} against {volume}");
    assert!(
        (got - volume).abs() <= tol * area,
        "{what}: volume {got} against {volume}, allowed {}",
        tol * area
    );
}

/// The refusal of the feature `last`, which failed.
fn refusal(what: &str, session: &mut Session, last: &str) -> String {
    let found = feature(session, last);
    assert_eq!(found["status"], "failed", "{what}: {last} built");
    let error = found["error"].as_str().unwrap_or_default().to_string();
    println!("{what}: {last} refused: {error}");
    error
}

/// The size the refusal says fits, after `what fits is below` or `above`.
fn fits(reason: &str, bound: &str) -> f64 {
    let lead = format!("what fits is {bound} ");
    reason
        .split_once(&lead)
        .and_then(|(_, rest)| rest.split_once(" mm"))
        .and_then(|(number, _)| number.parse().ok())
        .unwrap_or_else(|| panic!("no `{lead}# mm` in: {reason}"))
}

/// Random design 20788619. The cut is through the ring's middle, its
/// normal (1, 1, 1) across an axis along y: the two ovals meet where the
/// plane touches the ring from inside, `(R − r n) n − r a²` from the
/// middle with `n = √(2/3)` and `a = 1/√3`, 1.58249 for radii 5 and 2.5.
#[test]
fn the_cut_faces_of_a_ring_move_until_its_two_ovals_meet() {
    let name = "s20788619";
    let across = (2.0_f64 / 3.0).sqrt();
    let limit = (5.0 - 2.5 * across) * across - 2.5 / 3.0;
    let mut session = run(name, &design(name));
    let reason = refusal(name, &mut session, "N2");
    assert!(
        reason.starts_with("distance: 5 mm is too far: "),
        "{reason}"
    );
    let said = fits(&reason, "below");
    assert!((limit - 1e-4..=limit).contains(&said), "{reason}");
    // Short of it: the ring cut where the plane has moved to, 1 mm out of
    // the half that is kept (the side its normal points to).
    session
        .execute("feature.edit", &json!({"feature": "N2", "distance": 1.0}))
        .unwrap();
    let shift = 1.0 / 3.0_f64.sqrt();
    let mut other = run(
        name,
        &[
            json!({"command": "file.new", "params": {"tolerance": 1e-6, "units": "mm"}}),
            json!({"command": "feature.torus", "params": {"angle": "0 deg",
                "axis": [0.0, 1.0, 0.0], "major": 5.0, "minor": 2.5, "name": "N0",
                "position": [2.5, 10.0, -10.0]}}),
            json!({"command": "feature.planeCut", "params": {"name": "N1", "target": "N0",
                "planes": [{"normal": [1.0, 1.0, 1.0], "side": "above",
                    "point": [2.5 - shift, 10.0 - shift, -10.0 - shift]}]}}),
        ],
    );
    let (volume, _) = built(name, &mut other, "N1");
    // Half the ring is π² R r²; a millimetre more of it is more.
    assert!(volume > PI * PI * 5.0 * 6.25 + 10.0, "{volume}");
    builds(name, &mut session, "N2", volume);
}

/// Random design 20798212, at a thousandth. The ring (radii 7.5 and 2.5
/// µm about an axis along y through x = 7.5 µm) within the box x 0 to 10,
/// z −7.5 to 2.5: the box's side at x = 10 ends the tube, 2.5 from the
/// axis. Moved out, it reaches the ring's inner radius at 2.5 µm.
#[test]
fn the_side_that_ends_a_ring_s_tube_moves_until_the_two_arms_sections_meet() {
    let name = "s20798212";
    let mut session = run(name, &design(name));
    let reason = refusal(name, &mut session, "N4");
    assert!(
        reason.starts_with("distance: 0.005 mm is too far: "),
        "{reason}"
    );
    let said = fits(&reason, "below");
    assert!((0.0025 - 1e-7..=0.0025).contains(&said), "{reason}");
    session
        .execute(
            "feature.edit",
            &json!({"feature": "N4", "distance": 0.0015}),
        )
        .unwrap();
    // The same ring within the box whose side is at x = 11.5 µm.
    let mut steps = design(name);
    steps.pop();
    steps[3]["params"]["points"] = json!([
        [-0.0075, 0.0],
        [0.0025, 0.0],
        [0.0025, 0.0115],
        [-0.0075, 0.0115]
    ]);
    let mut other = run(name, &steps);
    let (volume, _) = built(name, &mut other, "N2");
    builds(name, &mut session, "N4", volume);
}

/// Random design 20797014, a thousand times. What the cut leaves is the
/// tip of the cone (radius 2 500, height 20 000) over the plane through
/// (9916.137, −13457.387, 12500) with the normal (−1, −3, −2): a slanted
/// cone over an ellipse, a third of the ellipse's area times the apex's
/// distance `p` from the plane. With `α` the cone's half-angle, `φ` the
/// plane's tilt and `t₊`, `t₋` the lengths of the two rulings in the
/// plane of the tilt down to the cut (`p / cos(α ± φ)`), the ellipse has
/// the half-axes half the distance between those rulings' ends and
/// `√(t₊ t₋) sin α`. The wall moved in by `d` is the cone with its apex
/// `d / sin α` lower, `p` less by that times `cos φ`, and the tip is the
/// same shape, smaller: its volume goes with the cube of `p`.
#[test]
fn the_wall_of_a_cone_s_tip_over_a_slanted_cut_moves_in() {
    let name = "s20797014";
    let mut session = run(name, &design(name));
    let length = 14.0_f64.sqrt();
    // The apex (7500, −10000, 17500) from the plane.
    let dot = (7500.0_f64 - 9916.136914673523) + (-10000.0 + 13457.38737523991) * 3.0;
    let p = (dot + (17500.0 - 12500.0) * 2.0).abs() / length;
    let slant = (2500.0_f64 * 2500.0 + 20000.0 * 20000.0).sqrt();
    let (sine, cosine) = (2500.0 / slant, 20000.0 / slant);
    let (tilt_cosine, tilt_sine) = (2.0 / length, (10.0_f64 / 14.0).sqrt());
    let plus = p / (cosine * tilt_cosine - sine * tilt_sine);
    let minus = p / (cosine * tilt_cosine + sine * tilt_sine);
    let (across, along) = ((plus + minus) * sine, (plus - minus) * cosine);
    let a = 0.5 * (across * across + along * along).sqrt();
    let b = (plus * minus).sqrt() * sine;
    let tip = PI * a * b * p / 3.0;
    let smaller = (p - 625.0 / sine * tilt_cosine) / p;
    builds(name, &mut session, "N5", tip * smaller * smaller * smaller);
}

/// Random design 20785242. A ring of radii 15 and 5 cut by a plane near
/// its middle, shelled 1.25 open at the cut: the hollow is the ring of
/// radii 15 and 3.75 on the same side of the same plane.
#[test]
fn half_a_ring_is_shelled_open_at_its_cut() {
    let name = "s20785242";
    let mut session = run(name, &design(name));
    let mut steps = design(name);
    steps.pop();
    let mut plain = run(name, &steps);
    let (solid, _) = built(name, &mut plain, "N1");
    steps[1]["params"]["minor"] = json!(3.75);
    let mut other = run(name, &steps);
    let (hollow, _) = built(name, &mut other, "N1");
    builds(name, &mut session, "N2", solid - hollow);
}

/// Random design 20784158 (the review of 2026-12-02). A ring of radii 7.5
/// and 5 and a rod of radius 2.5 standing across its inner equator,
/// united, cut by the plane x = 5.40359, shelled 0.625 closed: too far.
/// The hollow is the ring and the rod each worn by the thickness, united,
/// on the kept side of the plane moved in by it, so the shell at the size
/// said is the body less that. The faces meet up to 0.20179728, where the
/// plane moved in touches the worn ring's inner equator; short of it the
/// hole the plane cuts in the hollow's ring goes so nearly round the tube
/// that the mesh cannot open the face along a seam (from 0.20159), and the
/// refusal says so, in its own words: the size said is short of that, and
/// builds, the deep check clean.
#[test]
fn a_ring_and_a_rod_shelled_say_a_size_that_builds() {
    let name = "s20784158";
    let seam =
        "the face on the ring would leave too little room for the seam its mesh is opened along";
    let mut session = run(name, &design(name));
    let reason = refusal(name, &mut session, "N5");
    assert!(
        reason.starts_with(&format!("thickness: 0.625 mm is too far: {seam} (")),
        "{reason}"
    );
    let said = fits(&reason, "below");
    // More than `main` said; short of the band the mesh refuses (0.20159
    // and up, the review's).
    assert!(said > 0.115634 && said < 0.20159, "{reason}");
    // In the band, where the faces still meet and the body would be
    // right: the same words, the same size.
    session
        .execute(
            "feature.edit",
            &json!({"feature": "N5", "thickness": 0.2013924}),
        )
        .unwrap();
    let within = refusal(name, &mut session, "N5");
    assert!(
        within.starts_with(&format!("thickness: 0.2013924 mm is too far: {seam} (")),
        "{within}"
    );
    let again = fits(&within, "below");
    assert!(again > 0.2 && again <= 0.2013924, "{within}");
    let (solid, _) = built(name, &mut session, "N4");
    session
        .execute("feature.edit", &json!({"feature": "N5", "thickness": said}))
        .unwrap();
    // The hollow, made from the same primitives worn by `said`.
    let mut steps = design(name);
    steps.pop();
    steps[1]["params"]["radius"] = json!(2.5 - said);
    steps[1]["params"]["height"] = json!(2.5 - 2.0 * said);
    steps[1]["params"]["position"] = json!([2.5, 8.75, 1.25 + said]);
    steps[2]["params"]["minor"] = json!(5.0 - said);
    steps[5]["params"]["planes"][0]["offset"] = json!(-1.25 + said);
    let mut other = run(name, &steps);
    let (hollow, _) = built(name, &mut other, "N4");
    builds(name, &mut session, "N5", solid - hollow);
}
