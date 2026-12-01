//! Fillets whose first tool's boolean builds an invalid body (random
//! designs 103578, 110541, 121649, 124545 and 128676: a tool's tangent
//! edge, on a face it is coincident with, crosses that face's spline
//! border; `docs/design/blends.md` › *A tool boolean's invalid body*). The
//! fillet passed the boolean's *"boolean produced an invalid body"* on as
//! its own error, and its search for what fits never ran. Now the search
//! runs; a largest radius that fits is said only where the faces give it
//! (the border reaches something of its face there) and every size tried
//! between it and the radius asked fails too; otherwise the fillet's
//! refusal names the boolean's reason.
//!
//! Each case is built by commands at scales 1e-3, 1, 1e3 and 1e6 (the
//! document's tolerance 1e-6 times the scale) and turned (X to Y, Y to Z,
//! Z to X; and 30 degrees about Z). What fits is held to the faces' own
//! limit worked out by hand; a radius just under it builds and passes the
//! deep check.
//!
//! Since 2026-11-24 the boolean builds those tools' cuts
//! (docs/design/booleans.md › *A tangent edge across a spline border*):
//! 124545's fillet builds at the radii that fit and is said too large past
//! them, 121649's and 128676's are refused in the fillet's own words (the
//! fillet reaches the cone's face at the rim's vertex; a fillet by the
//! hole's own radius does not end cleanly), no longer as the boolean's
//! invalid body.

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

#[derive(Clone, Copy, Debug)]
enum Turn {
    None,
    /// (x, y, z) to (z, x, y): X to Y, Y to Z, Z to X.
    Cycle,
    /// 30 degrees about Z.
    Z30,
}

const TURNS: [Turn; 3] = [Turn::None, Turn::Cycle, Turn::Z30];
const SCALES: [f64; 4] = [1e-3, 1.0, 1e3, 1e6];

/// The sine of 30 degrees; its cosine is [`c30`].
const S30: f64 = 0.5;

fn c30() -> f64 {
    0.75_f64.sqrt()
}

fn v(t: Turn, k: f64, p: [f64; 3]) -> Value {
    let [x, y, z] = [p[0] * k, p[1] * k, p[2] * k];
    match t {
        Turn::None => json!([x, y, z]),
        Turn::Cycle => json!([z, x, y]),
        Turn::Z30 => json!([x * c30() - y * S30, x * S30 + y * c30(), z]),
    }
}

fn axis(t: Turn, p: [f64; 3]) -> Value {
    v(t, 1.0, p)
}

/// The world plane that the XY plane turns to, its sketch axes the
/// turned X and Y.
fn plane(t: Turn) -> &'static str {
    match t {
        Turn::None | Turn::Z30 => "xy",
        Turn::Cycle => "yz",
    }
}

/// A point of a sketch on [`plane`].
fn uv(t: Turn, k: f64, p: [f64; 2]) -> Value {
    let [x, y] = [p[0] * k, p[1] * k];
    match t {
        Turn::None | Turn::Cycle => json!([x, y]),
        Turn::Z30 => json!([x * c30() - y * S30, x * S30 + y * c30()]),
    }
}

type Steps = Vec<(&'static str, Value)>;
type Make = fn(f64, Turn, f64) -> Steps;

fn new(k: f64) -> (&'static str, Value) {
    ("file.new", json!({"units": "mm", "tolerance": 1e-6 * k}))
}

/// `steps` in a document whose cap on an entity's own tolerance is its
/// tolerance (`loosest`): no entity may be looser, so a fillet refused by
/// the boolean that cuts its tool is not tried a second time with that
/// boolean at four times the tolerance (the tool snap, 2026-12-01), and
/// answers as it did before that day.
fn capped(mut steps: Steps, k: f64) -> Steps {
    steps[0].1["loosest"] = json!(1e-6 * k);
    steps
}

fn fillet(name: &str, faces: [&str; 2], r: f64) -> (&'static str, Value) {
    (
        "feature.fillet",
        json!({"chain": false, "edges": [faces], "name": name, "radius": r}),
    )
}

/// Random design 124545 as reduced: a torus about Z through (0, 8.75), R
/// 7.5, r 2.5, at z = -7.5, cut to the cylinder of radius 7.5 about X from
/// x = 0 to 10; the rim at x = 0, between the cap (a lens) and the wall
/// (whose other border is a spline that ends where the rim ends),
/// filleted. The cap leaves room up to 7.5 - (sqrt(1.25² + 7.5²) - 2.5).
fn s124545(k: f64, t: Turn, r: f64) -> Steps {
    vec![
        new(k),
        (
            "feature.torus",
            json!({"angle": "90 deg", "axis": axis(t, [0.0, 0.0, 1.0]), "major": 7.5 * k, "minor": 2.5 * k, "name": "N0", "position": v(t, k, [0.0, 8.75, -7.5])}),
        ),
        (
            "feature.cylinder",
            json!({"name": "C", "position": v(t, k, [0.0, 0.0, 0.0]), "axis": axis(t, [1.0, 0.0, 0.0]), "radius": 7.5 * k, "height": 10.0 * k}),
        ),
        (
            "feature.boolean",
            json!({"name": "N1", "op": "intersect", "target": "C", "tool": "N0"}),
        ),
        fillet(
            "N4",
            ["F3:copy(0)/F2:face(0)", "F3:copy(0)/F2:face(1)"],
            r * k,
        ),
    ]
}

/// [`s124545`] with the rim chamfered by `d` instead.
fn c124545(k: f64, t: Turn, d: f64) -> Steps {
    let mut steps = s124545(k, t, 1.0);
    steps.pop();
    steps.push((
        "feature.chamfer",
        json!({"edges": [["F3:copy(0)/F2:face(0)", "F3:copy(0)/F2:face(1)"]], "name": "N4", "distance": d * k}),
    ));
    steps
}

/// Random design 121649 as reduced: a cylinder of radius 2.5 about X from
/// x = -10 to -7.5, less a cone whose base circle passes through the
/// rim's one vertex; the rim at x = -10 filleted.
fn s121649(k: f64, t: Turn, r: f64) -> Steps {
    vec![
        new(k),
        (
            "feature.cylinder",
            json!({"axis": axis(t, [1.0, 0.0, 0.0]), "height": 2.5 * k, "name": "N0", "position": v(t, k, [-10.0, 0.0, 0.0]), "radius": 2.5 * k, "angle": "0 deg"}),
        ),
        (
            "feature.cone",
            json!({"axis": axis(t, [0.0, 0.0, 1.0]), "height": 10.0 * k, "name": "N1", "position": v(t, k, [-7.5, 2.5, 0.0]), "radius": 2.5 * k}),
        ),
        (
            "feature.boolean",
            json!({"name": "N3", "op": "subtract", "target": "N0", "tool": "N1"}),
        ),
        fillet(
            "N6",
            ["F3:copy(0)/F1:face(0)", "F3:copy(0)/F1:face(1)"],
            r * k,
        ),
    ]
}

/// Random design 128676 as reduced: a hole of radius 5 cut down through a
/// torus's tube, its rim filleted by the hole's own radius.
fn s128676(k: f64, t: Turn, r: f64) -> Steps {
    vec![
        new(k),
        (
            "feature.torus",
            json!({"angle": "0 deg", "axis": axis(t, [1.0, 1.0, 0.0]), "major": 15.0 * k, "minor": 2.5 * k, "name": "N0", "position": v(t, k, [5.0, 0.0, 10.0])}),
        ),
        (
            "sketch.create",
            json!({"name": "S2", "offset": 0.0, "plane": plane(t)}),
        ),
        (
            "sketch.circle",
            json!({"center": uv(t, k, [-5.0, 5.0]), "radius": 5.0 * k, "sketch": "S2"}),
        ),
        (
            "feature.extrude",
            json!({"cut": "N0", "name": "N2", "reversed": true, "sketch": "S2", "throughAll": true}),
        ),
        fillet(
            "N4",
            ["F4:copy(1)/F3:side(e2)", "F4:copy(1)/F3:startCap(e2)"],
            r * k,
        ),
    ]
}

/// Random design 103578 as reduced: a cylinder of radius 5 about Z from
/// z = 10 to 15 cut to a torus about Y; the wall's lower border (a spline)
/// is highest, at z = 10 + 12.5 - sqrt(75), where y = ±5. What fits the
/// top rim is below 15 - that, 5 sqrt(3) - 7.5.
fn s103578(k: f64, t: Turn, r: f64) -> Steps {
    vec![
        new(k),
        (
            "feature.torus",
            json!({"name": "Tor", "position": v(t, k, [0.0, 0.0, 10.0]), "axis": axis(t, [0.0, 1.0, 0.0]), "major": 12.5 * k, "minor": 10.0 * k}),
        ),
        (
            "feature.cylinder",
            json!({"name": "Cyl", "position": v(t, k, [0.0, 0.0, 10.0]), "axis": axis(t, [0.0, 0.0, 1.0]), "radius": 5.0 * k, "height": 5.0 * k}),
        ),
        (
            "feature.boolean",
            json!({"name": "N5", "op": "intersect", "target": "Cyl", "tool": "Tor"}),
        ),
        fillet(
            "F",
            ["F3:copy(0)/F2:face(0)", "F3:copy(0)/F2:face(2)"],
            r * k,
        ),
    ]
}

/// Random design 110541 as reduced: a cone (base radius 7.5 at z = 3.75
/// about (-2.5, 0.02)) less a hole of radius 2.5 about Z; the hole's rim
/// in the base filleted. The base's outer circle comes nearest the hole's
/// axis at 7.5 - sqrt(2.5² + 0.02²): what fits is below that less 2.5.
fn s110541(k: f64, t: Turn, r: f64) -> Steps {
    vec![
        new(k),
        (
            "feature.cylinder",
            json!({"name": "Hole", "position": v(t, k, [0.0, 0.0, 0.0]), "axis": axis(t, [0.0, 0.0, 1.0]), "radius": 2.5 * k, "height": 20.0 * k}),
        ),
        (
            "feature.cone",
            json!({"name": "Cone", "position": v(t, k, [-2.5, 0.02, 3.75]), "axis": axis(t, [0.0, 0.0, 1.0]), "radius": 7.5 * k, "height": 12.5 * k, "angle": "0 deg"}),
        ),
        (
            "feature.boolean",
            json!({"name": "N3", "op": "subtract", "target": "Cone", "tool": "Hole"}),
        ),
        fillet(
            "F",
            ["F3:copy(0)/F2:face(1)", "F3:copy(1)/F1:face(0)"],
            r * k,
        ),
    ]
}

/// A cylinder of radius 5 about Z from z = 10 to 15, less a ball about
/// (0, 8, 8) of radius sqrt(45): the wall's lower border is the spline in
/// which they meet, highest at y = 5, z = 14. What fits the top rim is
/// below 1.
fn ball_rim(k: f64, t: Turn, r: f64) -> Steps {
    vec![
        new(k),
        (
            "feature.cylinder",
            json!({"name": "Cyl", "position": v(t, k, [0.0, 0.0, 10.0]), "axis": axis(t, [0.0, 0.0, 1.0]), "radius": 5.0 * k, "height": 5.0 * k}),
        ),
        (
            "feature.sphere",
            json!({"name": "Ball", "position": v(t, k, [0.0, 8.0, 8.0]), "radius": 45.0_f64.sqrt() * k}),
        ),
        (
            "feature.boolean",
            json!({"name": "N", "op": "subtract", "target": "Cyl", "tool": "Ball"}),
        ),
        fillet(
            "F",
            ["F3:copy(0)/F1:face(0)", "F3:copy(0)/F1:face(2)"],
            r * k,
        ),
    ]
}

/// The same cylinder cut by the plane z = 11.5 + y / 2: the wall's lower
/// border is an ellipse, highest at y = 5, z = 14. What fits the top rim
/// is below 1.
fn plane_rim(k: f64, t: Turn, r: f64) -> Steps {
    vec![
        new(k),
        (
            "feature.cylinder",
            json!({"name": "Cyl", "position": v(t, k, [0.0, 0.0, 10.0]), "axis": axis(t, [0.0, 0.0, 1.0]), "radius": 5.0 * k, "height": 5.0 * k}),
        ),
        (
            "feature.planeCut",
            json!({"name": "P", "target": "Cyl", "planes": [{"normal": axis(t, [0.0, 0.5, -1.0]), "point": v(t, k, [0.0, 5.0, 14.0]), "side": "below"}]}),
        ),
        fillet(
            "F",
            ["F2:copy(0)/F1:face(0)", "F2:copy(0)/F1:face(2)"],
            r * k,
        ),
    ]
}

/// What the last step answered.
#[derive(Debug)]
enum Answer {
    /// Built, and whether the deep check passed.
    Built {
        deep: bool,
    },
    Refused(String),
}

thread_local! {
    /// What the last step of the last [`answer`] on this thread cost: the
    /// kernel's booleans (counted for the whole process: exact with one
    /// test thread) and the work units of this thread.
    static COST: std::cell::RefCell<String> = const { std::cell::RefCell::new(String::new()) };
}

fn answer(steps: &Steps) -> Answer {
    let mut s = Session::new(Workspace::unrestricted());
    let (last, before) = steps.split_last().unwrap();
    for (id, params) in before {
        let made = s.execute(id, params).unwrap();
        assert_ne!(made["status"], "failed", "{id} {params}: {made}");
    }
    let booleans = craft3d_kernel::work::work().booleans;
    let (made, work) = craft3d_geom::allowance::measured(|| s.execute(last.0, &last.1));
    let booleans = craft3d_kernel::work::work().booleans - booleans;
    COST.with(|cost| *cost.borrow_mut() = format!("[{booleans} booleans, {work} units]"));
    let made = made.unwrap();
    if made["status"] == "failed" {
        return Answer::Refused(made["error"].as_str().unwrap().to_string());
    }
    let check = s.execute("document.check", &json!({"deep": true})).unwrap();
    Answer::Built {
        deep: check["ok"] == true,
    }
}

/// The size a too-large refusal says is the least that does not fit:
/// worked out (*"… the largest radius that fits there is below X mm"*) or
/// shown by builds up to the size asked (*"no radius from X mm up to the
/// … asked fits …; one fits just below X mm"*, since 2026-11-25).
fn below(text: &str) -> Option<f64> {
    if !text.contains(": too large for edges") {
        return None;
    }
    text.rsplit("below ")
        .next()?
        .strip_suffix(" mm")?
        .parse()
        .ok()
}

/// Every case is answered before any is held, so that one run shows them
/// all; `wrong` collects what is not right.
fn said(label: &str, answer: &Answer) {
    let text = match answer {
        Answer::Built { deep } => format!("built, deep check ok: {deep}"),
        Answer::Refused(words) => words.chars().take(400).collect(),
    };
    let cost = COST.with(|cost| cost.borrow().clone());
    println!("{label}: {text} {cost}");
}

/// The radius `r` (at scale 1) is too large, with what fits said at
/// `limit`, the faces' own limit (at scale 1): never below it but for the
/// sixth digit a message cuts it to, and above it by no more than a
/// ten-thousandth (where the search finds the limit at a vertex beside it).
fn too_large(
    wrong: &mut Vec<String>,
    label: &str,
    make: Make,
    k: f64,
    t: Turn,
    r: f64,
    limit: f64,
) {
    let got = answer(&make(k, t, r));
    said(label, &got);
    let fits = match &got {
        Answer::Refused(words) if words.starts_with("radius: too large for edges.0") => {
            below(words)
        }
        _ => None,
    };
    match fits {
        Some(x) if x >= limit * k * (1.0 - 1e-5) && x <= limit * k * (1.0 + 1e-4) => {}
        _ => wrong.push(format!("{label}: not too large below {limit}: {got:?}")),
    }
}

/// The steps run, the last through the deep check: the volume and area of
/// the document, or why it is not built and checked.
fn built_volume(steps: &Steps) -> Result<(f64, f64), String> {
    built_measured(steps).map(|(volume, area, _)| (volume, area))
}

/// [`built_volume`], and the largest tolerance any entity of a body has
/// of its own (`document.check` › `loose`; 0 when no body has one).
fn built_measured(steps: &Steps) -> Result<(f64, f64, f64), String> {
    let mut s = Session::new(Workspace::unrestricted());
    for (id, params) in steps {
        let made = s.execute(id, params).unwrap();
        if made["status"] == "failed" {
            return Err(format!("{id}: {}", made["error"]));
        }
    }
    let check = s.execute("document.check", &json!({"deep": true})).unwrap();
    if check["ok"] != true {
        return Err(format!("the deep check: {check}"));
    }
    let loosest = check["loose"].as_array().map_or(0.0, |bodies| {
        bodies
            .iter()
            .filter_map(|body| body["largest"].as_f64())
            .fold(0.0, f64::max)
    });
    let measured = s
        .execute("document.measure", &json!({"inertia": false}))
        .unwrap();
    match (measured["volume"].as_f64(), measured["area"].as_f64()) {
        (Some(volume), Some(area)) => Ok((volume, area, loosest)),
        _ => Err(format!("not measured: {measured}")),
    }
}

/// The radius `r` (at scale 1) builds, and the body passes the deep check.
fn builds(wrong: &mut Vec<String>, label: &str, make: Make, k: f64, t: Turn, r: f64) {
    let got = answer(&make(k, t, r));
    said(label, &got);
    if !matches!(got, Answer::Built { deep: true }) {
        wrong.push(format!("{label}: not built and checked: {got:?}"));
    }
}

/// The radius `r` (at scale 1) is refused by the fillet of the edge in
/// its own words, `words`, and not as the boolean's invalid body.
fn refused_saying(
    wrong: &mut Vec<String>,
    label: &str,
    (make, k, t, r): (Make, f64, Turn, f64),
    words: &str,
) {
    let got = answer(&make(k, t, r));
    said(label, &got);
    match &got {
        Answer::Refused(said)
            if said.starts_with("edges.0 (between ")
                && said.contains(words)
                && !said.contains("invalid body") => {}
        _ => wrong.push(format!("{label}: not refused saying {words:?}: {got:?}")),
    }
}

fn held(wrong: &[String]) {
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// A rim whose wall ends below on the spline in which it meets a ball
/// (made for it) is refused as too large, with what fits where the wall is
/// narrowest, at the radii at which the first tool's boolean built an
/// invalid body (1.3, 1.45, 1.49, 1.5; on `main` before 2026-11-23 *"boolean
/// produced an invalid body"*); a radius just under that builds. The same
/// rim whose wall ends on an ellipse (a plane cut, exact) answers the same.
#[test]
fn a_rim_whose_wall_ends_on_a_spline_is_too_large_past_the_narrowest_of_the_wall() {
    let mut wrong = Vec::new();
    for (name, make) in [("ball", ball_rim as Make), ("plane", plane_rim as Make)] {
        for k in SCALES {
            for t in TURNS {
                for r in [1.3, 1.45, 1.49, 1.5] {
                    let label = format!("{name} rim k={k:e} {t:?} r={r}");
                    too_large(&mut wrong, &label, make, k, t, r, 1.0);
                }
                let label = format!("{name} rim k={k:e} {t:?} r=0.9999");
                builds(&mut wrong, &label, make, k, t, 0.9999);
            }
        }
    }
    held(&wrong);
}

/// Random designs 103578 and 110541 (group B, where it was first
/// described), refused as *"boolean produced an invalid body"* on `main`
/// before 2026-11-23, are too large, with what fits where the faces give
/// it: the narrowest of 103578's wall, 5 sqrt(3) - 7.5, and where the
/// base of 110541's cone comes nearest the hole; just under that builds.
#[test]
fn seeds_103578_and_110541_are_too_large_with_what_their_faces_leave() {
    let narrowest = 5.0 * 3.0_f64.sqrt() - 7.5;
    let nearest = 7.5 - (2.5_f64 * 2.5 + 0.02 * 0.02).sqrt() - 2.5;
    let mut wrong = Vec::new();
    for k in SCALES {
        for t in TURNS {
            for r in [1.17, 1.2, 1.25, 1.3] {
                let label = format!("103578 k={k:e} {t:?} r={r}");
                too_large(&mut wrong, &label, s103578, k, t, r, narrowest);
            }
            let label = format!("103578 k={k:e} {t:?} just under");
            builds(&mut wrong, &label, s103578, k, t, narrowest * 0.9999);
            for r in [4.5, 4.99, 5.0] {
                let label = format!("110541 k={k:e} {t:?} r={r}");
                too_large(&mut wrong, &label, s110541, k, t, r, nearest);
            }
            let label = format!("110541 k={k:e} {t:?} just under");
            builds(&mut wrong, &label, s110541, k, t, nearest * 0.9999);
        }
    }
    held(&wrong);
}

/// Random design 124545's fillet near its cap, (radius, volume): the
/// volume of the same set made the other way round, `(C \ T) ∩ N0` (the
/// cylinder less the fillet's tool, then the torus), by the kernel as it
/// was before 2026-11-25, at scale 1 not turned (the probe of the folds,
/// Checks 45676888557 and 45681945069 of the workshop).
const OTHER_WAY: [(f64, f64); 2] = [(2.39437, 50.91545176504402), (2.396, 50.90830442300714)];

/// Random design 124545: the cap leaves room up to 2.39655, where the
/// fillet would take the whole cap (a chamfer of the rim, whose tool has no
/// tangent edge, finds it: *"below 2.39654"*). Before 2026-11-24 the first
/// tool's boolean built an invalid body at 1.25 to 3 and the fillet was
/// refused in the boolean's words, also at radii that fit.
///
/// A regression test of today's answer, not of the right one. Radii build
/// and pass the deep check up to 2.394358 (held here at 0.9 to 2.39435),
/// and since 2026-11-25 also at 2.39437 to 2.396 (below); at 2.3963 the
/// tool's cut was refused as an imprint that does not fit (on `main`
/// before 2026-11-25 the boolean's invalid body) and is built since
/// 2026-12-01 (below); from 2.3964 it is refused at the edge of tolerance
/// (held here at 2.3964; the review of 2026-11-24, which swept 2.3943 to
/// 2.397). Past the cap (2.45, 2.5 and 3; at every scale and turned at
/// 2.5) the fillet is refused as the result shows it, *"the fillet takes
/// away the whole of a face next to the edge, or does not reach it: the
/// radius is too large"*: true by the closed form, each radius being past
/// the 2.39655 the cap leaves.
///
/// An expectation changed on 2026-11-25 (docs/design/booleans.md › *Two
/// operands' edges placed apart on one tangency line*): 2.39437 was held
/// refused, the tool's cut the boolean's invalid body from 2.394360 to
/// 2.3963. There the round's curve against the cap is lost where the cap's
/// border meets it at a shallow angle, and nothing divided the cap along
/// the tool's fold (its strip on the cap against its round, at no angle);
/// a fold of a face that lies on the other body's face, which no stretch
/// runs along, is now imprinted from itself. The bodies at 2.39437 and
/// 2.396 are held to the same set made the other way round, the cylinder
/// less the tool and then the torus, with the code before that day (the
/// kernel's volumes [`OTHER_WAY`], `boolean_tangent_edge_border.rs`'s
/// probe in Checks 45676888557 and 45681945069 of the workshop), within
/// the tolerance times the area: 2.0e-7 and 8.8e-7 off, against 9.7e-5.
///
/// An expectation changed on 2026-11-25 (docs/design/blends.md › *Too
/// large only where it is shown*): until then the fillet said what fits
/// where the builds stop, *"below 2.39435"* or *"below 2.39436"*, held here
/// to 2.39435 to 2.39437. That size is where the boolean's faults begin,
/// not where the faces end, and was found by a bisection that ended on the
/// boolean's invalid body: no evidence of room from the result, so it is
/// not said. The words have no oracle of their own; what they claim, that
/// the radius is past what the cap leaves, is held to the closed form.
///
/// An expectation changed on 2026-12-01 (docs/design/booleans.md ›
/// *Tolerant modelling, stage 3*; the developer's decision of that day):
/// 2.3963 was held refused. The radius is below the 2.39655 the cap
/// leaves, so by the closed form the fillet fits and the right answer is
/// a body; what refused it was the boolean that cuts the fillet's tool,
/// at the edge of tolerance (*"an imprinted curve that does not fit the
/// edges it should coincide with"*), and a fillet refused so is now tried
/// once more with that boolean at four times the tolerance. The body it
/// builds is held, beside the deep check, to where the bodies at 2.3960,
/// 2.3961 and 2.3962 lead (their volumes carried on by their second
/// difference: the volume is smooth in the radius below the cap, and the
/// third difference at this step is some 1e-9), built in a document whose
/// cap on an entity's own tolerance is its tolerance, where no second try
/// is made and none of them has a loose entity: within the tolerance
/// times the area (measured 2.0e-7 off, against 9.7e-5; the two bodies
/// held to the other way round are 2.0e-7 and 8.8e-7 off theirs). Its
/// entities carry at most four times the tolerance (measured: two edges
/// and four vertices, the largest 2.73 tolerances). In the capped
/// document 2.3963 is refused as it was, and 2.3964 is refused in both.
///
/// Held at every scale and turn (the review of 2026-12-01, which measured
/// all twelve: built, the deep check clean, one loose body with its
/// largest tolerance 2.73 tolerances, 2.47 turned 30 degrees, the volume
/// within 2e-3 of the bound unturned and 1.4e-2 turned 30 degrees, and
/// refused in the capped document). At 1e3 turned 30 degrees one of the
/// three radii below it is itself not built without a second try, so
/// nothing leads there: that body is held to the one at scale 1 in the
/// same turn, scaled, which is held to its own three.
#[test]
fn seed_124545_builds_what_fits_and_is_too_large_past_its_cap() {
    const WHOLE: &str = "the fillet takes away the whole of a face next to the edge, or does not reach it: the radius is too large";
    let cap = 7.5 - ((1.25_f64 * 1.25 + 7.5 * 7.5).sqrt() - 2.5);
    let (builds_up_to, snapped, refused_from) = (2.39435, 2.3963, 2.3964);
    let mut wrong = Vec::new();
    for r in [0.9, 1.25, 1.3, builds_up_to] {
        let label = format!("124545 k=1 r={r}");
        builds(&mut wrong, &label, s124545, 1.0, Turn::None, r);
    }
    for (r, other_way) in OTHER_WAY {
        let label = format!("124545 k=1 r={r}");
        let got = built_volume(&s124545(1.0, Turn::None, r));
        println!("{label}: {got:?}, the other way round {other_way}");
        match got {
            Ok((volume, area)) if (volume - other_way).abs() <= 1e-6 * area => {}
            _ => wrong.push(format!(
                "{label}: not built, checked and {other_way}: {got:?}"
            )),
        }
    }
    // Built by the second try (the expectation changed on 2026-12-01,
    // above), at every scale and turn: where the three radii below it
    // lead, by bodies built without one.
    let boolean_refused = |wrong: &mut Vec<String>, label: &str, steps: &Steps| {
        let got = answer(steps);
        said(label, &got);
        match &got {
            Answer::Refused(words)
                if words.contains("the boolean that cuts this fillet refused it")
                    && words.contains("(at the edge of tolerance)") => {}
            _ => wrong.push(format!("{label}: not the boolean's refusal: {got:?}")),
        }
    };
    for t in TURNS {
        // The body at scale 1 in this turn, which the others are, scaled.
        let unit = built_measured(&s124545(1.0, t, snapped));
        for k in SCALES {
            let leading: Vec<Result<(f64, f64, f64), String>> = [2.3960, 2.3961, 2.3962]
                .into_iter()
                .map(|r| built_measured(&capped(s124545(k, t, r), k)))
                .collect();
            let led = match leading.as_slice() {
                [Ok((v0, _, l0)), Ok((v1, _, l1)), Ok((v2, _, l2))]
                    if [*l0, *l1, *l2] == [0.0; 3] =>
                {
                    Some(3.0 * v2 - 3.0 * v1 + v0)
                }
                // One of the three is not built without a second try: the
                // body at scale 1, scaled.
                _ => unit.as_ref().ok().map(|(volume, _, _)| volume * k * k * k),
            };
            let label = format!("124545 k={k:e} {t:?} r={snapped}");
            let got = built_measured(&s124545(k, t, snapped));
            println!("{label}: {got:?}, held to {led:?}; the radii below it {leading:?}");
            match (led, &got) {
                (Some(led), Ok((volume, area, loosest)))
                    if (volume - led).abs() <= 1e-6 * k * area
                        && *loosest > 1e-6 * k
                        && *loosest <= 4.0e-6 * k => {}
                _ => wrong.push(format!(
                    "{label}: not built, checked, loose within four tolerances and where the radii below it lead ({led:?}): {got:?}, from {leading:?}"
                )),
            }
            // Where no entity may be looser than the tolerance it is
            // refused as it was.
            let label = format!("124545 k={k:e} {t:?} r={snapped}, capped at the tolerance");
            boolean_refused(&mut wrong, &label, &capped(s124545(k, t, snapped), k));
        }
    }
    // A radius further on is refused in every document.
    let label = format!("124545 k=1 r={refused_from}");
    boolean_refused(&mut wrong, &label, &s124545(1.0, Turn::None, refused_from));
    let mut past = vec![(1.0, Turn::None, 2.45), (1.0, Turn::None, 3.0)];
    for k in SCALES {
        past.push((k, Turn::None, 2.5));
    }
    past.push((1.0, Turn::Cycle, 2.5));
    for (k, t, r) in past {
        assert!(r > cap);
        let label = format!("124545 k={k:e} {t:?} r={r}");
        let got = answer(&s124545(k, t, r));
        said(&label, &got);
        match &got {
            Answer::Refused(words)
                if words.starts_with("edges.0 (between ")
                    && words.contains(WHOLE)
                    && below(words).is_none() => {}
            _ => wrong.push(format!("{label}: not refused saying {WHOLE:?}: {got:?}")),
        }
    }
    let chamfer = answer(&c124545(1.0, Turn::None, 2.5));
    said("124545 chamfer 2.5", &chamfer);
    match &chamfer {
        Answer::Refused(words)
            if below(words).is_some_and(|x| x >= cap * (1.0 - 1e-5) && x <= cap * (1.0 + 1e-4)) => {
        }
        _ => wrong.push(format!(
            "124545 chamfer: not too large below {cap}: {chamfer:?}"
        )),
    }
    held(&wrong);
}

/// Random designs 121649 and 128676: refused in the fillet's own words, at
/// every radius tried and every scale, where before 2026-11-24 they were
/// refused in the boolean's words (*"the boolean that cuts this fillet
/// refused it: boolean produced an invalid body"*), the boolean now
/// building the tool's cut. 121649: the cone's base circle passes through
/// the rim's one vertex, and the fillet reaches the cone's face; 128676: a
/// fillet by the hole's own radius (a piece of a ball) does not end
/// cleanly. A regression test of wording: the words have no oracle of
/// their own; the cuts the boolean now builds are held in the kernel's
/// tests (`boolean_tangent_edge_border.rs`: 121649 to a volume written
/// without the kernel, 128676 by the identity of sets).
#[test]
fn seeds_121649_and_128676_are_refused_in_the_fillets_own_words() {
    const REACHES: &str =
        "the fillet reaches a face that is neither next to the edge nor at one of its ends";
    const ENDS: &str = "the fillet does not end cleanly";
    let mut wrong = Vec::new();
    for r in [0.62, 0.625, 0.63, 0.7, 0.8] {
        let label = format!("121649 k=1 r={r}");
        refused_saying(&mut wrong, &label, (s121649, 1.0, Turn::None, r), REACHES);
    }
    for k in [1e-3, 1e3, 1e6] {
        let label = format!("121649 k={k:e} r=0.625");
        refused_saying(&mut wrong, &label, (s121649, k, Turn::None, 0.625), REACHES);
    }
    for k in SCALES {
        for t in TURNS {
            let label = format!("128676 k={k:e} {t:?} r=5");
            refused_saying(&mut wrong, &label, (s128676, k, t, 5.0), ENDS);
        }
    }
    held(&wrong);
}

/// A cylinder of radius 5 about Z from z = 10 to 15 less a ball about
/// (0, a, b) of radius `rho` (the ball clear of the top): the wall's lower
/// border is highest at y = 5, z = b + sqrt(rho² - (a - 5)²).
fn ball_rim_at(k: f64, t: Turn, r: f64, [a, b, rho]: [f64; 3]) -> Steps {
    let mut steps = ball_rim(k, t, r);
    steps[2] = (
        "feature.sphere",
        json!({"name": "Ball", "position": v(t, k, [0.0, a, b]), "radius": rho * k}),
    );
    steps
}

/// [`s103578`] with the torus's minor radius `minor`: the wall's lower
/// border is highest at z = 22.5 - sqrt(minor² - 25).
fn s103578_minor(k: f64, t: Turn, r: f64, minor: f64) -> Steps {
    let mut steps = s103578(k, t, r);
    steps[1] = (
        "feature.torus",
        json!({"name": "Tor", "position": v(t, k, [0.0, 0.0, 10.0]), "axis": axis(t, [0.0, 1.0, 0.0]), "major": 12.5 * k, "minor": minor * k}),
    );
    steps
}

/// [`s110541`] with the cone's base about (cx, cy) and its height `h`.
fn s110541_at(k: f64, t: Turn, r: f64, [cx, cy, h]: [f64; 3]) -> Steps {
    let mut steps = s110541(k, t, r);
    steps[2] = (
        "feature.cone",
        json!({"name": "Cone", "position": v(t, k, [cx, cy, 3.75]), "axis": axis(t, [0.0, 0.0, 1.0]), "radius": 7.5 * k, "height": h * k, "angle": "0 deg"}),
    );
    steps
}

fn ball_rim_6_8_6(k: f64, t: Turn, r: f64) -> Steps {
    ball_rim_at(k, t, r, [6.0, 8.0, 6.0])
}

fn torus_rim_9_5(k: f64, t: Turn, r: f64) -> Steps {
    s103578_minor(k, t, r, 9.5)
}

fn cone_hole_off(k: f64, t: Turn, r: f64) -> Steps {
    s110541_at(k, t, r, [-2.5, 0.5, 12.5])
}

fn cone_hole_short(k: f64, t: Turn, r: f64) -> Steps {
    s110541_at(k, t, r, [-2.5, 0.02, 6.0])
}

/// What fits the hole's rim of [`cone_hole_short`]: the lowest point of
/// the cone's meeting with the hole, h (1 - (|c| + 2.5) / 7.5), 1.999936
/// (the base's circle leaves 2.49992).
fn short_cone_limit() -> f64 {
    let c = (2.5_f64 * 2.5 + 0.02 * 0.02).sqrt();
    6.0 * (1.0 - (c + 2.5) / 7.5)
}

/// The configuration of group B made anew (the review of 2026-11-23):
/// a rim whose wall ends below on a spline (a ball of another size and
/// place, a torus of another minor radius), and a hole's rim in a cone's
/// base where the cone is moved off the hole or so short that the wall's
/// upper border (cone ∩ hole) is nearer than the base's circle. At these
/// radii (multiples of the limit) the first tool's boolean built an invalid
/// body at scale 1, unturned; each is too large, with what fits worked
/// out by hand: the ball's 15 - b - sqrt(rho² - (a - 5)²), the torus's
/// 15 - (22.5 - sqrt(minor² - 25)), the cone's least of 7.5 - |c| - 2.5
/// (its base's circle) and h (1 - (|c| + 2.5) / 7.5) (the lowest point of
/// its meeting with the hole); just under it (0.999 of it, the short cone
/// 0.98: [`a_short_cone_builds_at_radii_that_fit_near_the_tangency`])
/// builds and passes the deep check. At every scale and turn, whether or
/// not the boolean's body is invalid there.
#[test]
fn rims_made_anew_whose_wall_ends_on_a_spline_are_too_large_past_what_the_faces_leave() {
    let ball = 15.0 - 8.0 - (36.0_f64 - 1.0).sqrt();
    let torus = 15.0 - (22.5 - (9.5_f64 * 9.5 - 25.0).sqrt());
    let off = 7.5 - (2.5_f64 * 2.5 + 0.5 * 0.5).sqrt() - 2.5;
    let short = short_cone_limit();
    let cases: [(&str, Make, f64, &[u32], f64); 4] = [
        (
            "ball (0, 6, 8) r 6",
            ball_rim_6_8_6,
            ball,
            &[51, 55, 65],
            0.999,
        ),
        (
            "torus minor 9.5",
            torus_rim_9_5,
            torus,
            &[54, 57, 63],
            0.999,
        ),
        (
            "cone off (-2.5, 0.5)",
            cone_hole_off,
            off,
            &[89, 90, 93],
            0.999,
        ),
        ("cone of height 6", cone_hole_short, short, &[54, 61], 0.98),
    ];
    let mut wrong = Vec::new();
    for (name, make, limit, factors, under) in cases {
        for k in SCALES {
            for t in TURNS {
                for &i in factors {
                    // As the review's sweep made them: the limit times i / 50.
                    let r = limit * f64::from(i) * 0.02;
                    let label = format!("{name} k={k:e} {t:?} r={r}");
                    too_large(&mut wrong, &label, make, k, t, r, limit);
                }
                let label = format!("{name} k={k:e} {t:?} r={} (just under)", under * limit);
                builds(&mut wrong, &label, make, k, t, under * limit);
            }
        }
    }
    // The release note's example: 103578's rim at 1.16, under 5 sqrt(3) -
    // 7.5 = 1.160254, builds.
    builds(
        &mut wrong,
        "103578 k=1 r=1.16",
        s103578,
        1.0,
        Turn::None,
        1.16,
    );
    held(&wrong);
}

/// What comes after the loose body: 124545's fillet at 2.3963 is the one
/// body through the commands whose entities carry a tolerance of their
/// own though nothing loose went in (two edges and four vertices, the
/// largest 2.73 tolerances), and later features take it as they take an
/// import (found right by the review of 2026-12-01, held here).
///
/// - *A box that holds it whole, less the body* (the loose body as the
///   tool; the box 12 × 17 × 17 about it): built, the deep check clean,
///   the volume the box's less the body's within the tolerance times the
///   area (measured 6.5e-7 off, against 1.5e-3), and the loose entities
///   kept at the tolerance they had.
/// - *Saved and opened in another session:* the body is derived again
///   from the history, and its volume, its area and its largest tolerance
///   are the same bits.
#[test]
fn the_loose_body_of_124545_goes_on_through_a_boolean_and_a_saved_file() {
    let base = s124545(1.0, Turn::None, 2.3963);
    let (volume, _, loosest) = built_measured(&base).unwrap();
    assert!(loosest > 1e-6 && loosest <= 4.0e-6, "{loosest}");

    let mut steps = base.clone();
    steps.push((
        "feature.block",
        json!({"size": [12.0, 17.0, 17.0], "position": [-1.0, -8.5, -8.5], "name": "Box"}),
    ));
    steps.push((
        "feature.boolean",
        json!({"op": "subtract", "target": "Box", "tool": "N4", "name": "Cavity"}),
    ));
    let cavity = built_measured(&steps);
    let expected = 12.0 * 17.0 * 17.0 - volume;
    println!("the box less the body: {cavity:?}, expected {expected}");
    match &cavity {
        Ok((left, area, kept))
            if (left - expected).abs() <= 1e-6 * area && kept.to_bits() == loosest.to_bits() => {}
        _ => panic!("the box less the body: {cavity:?}, expected {expected}, loose {loosest}"),
    }

    // The volume, the area and the largest loose tolerance of the document,
    // as bits, after the deep check.
    let bits = |s: &mut Session| {
        let check = s.execute("document.check", &json!({"deep": true})).unwrap();
        assert_eq!(check["ok"], true, "{check}");
        let measured = s
            .execute("document.measure", &json!({"inertia": false}))
            .unwrap();
        let largest = check["loose"][0]["largest"].as_f64().unwrap();
        [
            measured["volume"].as_f64().unwrap().to_bits(),
            measured["area"].as_f64().unwrap().to_bits(),
            largest.to_bits(),
        ]
    };
    let mut s = Session::new(Workspace::unrestricted());
    for (id, params) in &base {
        let made = s.execute(id, params).unwrap();
        assert_ne!(made["status"], "failed", "{id} {params}: {made}");
    }
    let before = bits(&mut s);
    assert_eq!(before[2], loosest.to_bits());
    let path =
        std::path::PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("tool-snap-124545.3dcraft");
    let path = path.to_string_lossy();
    s.execute("file.save", &json!({"path": path, "overwrite": true}))
        .unwrap();
    let mut opened = Session::new(Workspace::unrestricted());
    opened.execute("file.open", &json!({"path": path})).unwrap();
    let after = bits(&mut opened);
    let _ = std::fs::remove_file(&*path);
    assert_eq!(before, after, "saved and opened again");
}

/// The short cone's rim ([`cone_hole_short`]) at 0.999 of what fits,
/// unturned and turned X to Y to Z, at every scale: the boolean that cuts
/// the fillet's tool refuses it near the tangency (*"a curve that runs
/// along a surface within the tolerance"*), at a radius that fits; turned
/// 30 degrees about Z it builds, and so does the limit itself, 1.999936,
/// which passes the deep check. The right answer is a body (found by the
/// review of 2026-11-23). Until 2026-11-25 it was said too large, *"below
/// 1.99793"*, by the search on builds alone from that refusal (`main`
/// 1f196da4 to 22f0bb13); from then until 2026-12-01 it was said as the
/// boolean's refusal, and this test was owed (ignored, as
/// `owed_a_short_cone_is_never_said_too_large_below_a_radius_that_builds`).
/// Since 2026-12-01 a fillet refused so is tried once more with that
/// boolean at four times the tolerance (docs/design/booleans.md ›
/// *Tolerant modelling, stage 3*), and it builds, with no entity looser
/// than the tolerance.
///
/// The body is held to a closed form in which the kernel has no part but
/// the volume it measures before the fillet: all round the rim (the wall
/// stands higher than the radius everywhere, the base reaches further)
/// the fillet takes away what the corner's spandrel, of area r² (1 - π/4)
/// with its centroid r (5/6 - π/4) / (1 - π/4) from the wall, sweeps about
/// the hole's axis at radius 2.5: 2π (2.5 r² (1 - π/4) + r³ (5/6 - π/4)).
/// Within the tolerance times the area (measured: to rounding, 3e-13 of
/// 280). The radius 0.9995 of what fits, which builds without a second
/// try, is held to the same. Where no entity may be looser than the
/// tolerance, 0.999 is the boolean's refusal still
/// (`blend_too_large_shown.rs`).
#[test]
fn a_short_cone_builds_at_radii_that_fit_near_the_tangency() {
    let limit = short_cone_limit();
    let mut wrong = Vec::new();
    builds(
        &mut wrong,
        "short cone k=1 at the limit",
        cone_hole_short,
        1.0,
        Turn::None,
        limit,
    );
    for k in SCALES {
        for t in [Turn::None, Turn::Cycle] {
            let mut steps = cone_hole_short(k, t, limit);
            steps.pop();
            let whole = built_volume(&steps);
            for r in [0.999 * limit, 0.9995 * limit] {
                let label = format!("short cone k={k:e} {t:?} r={r}");
                let got = built_measured(&cone_hole_short(k, t, r));
                let spandrel =
                    2.5 * r * r * (1.0 - 0.25 * PI) + r * r * r * (5.0 / 6.0 - 0.25 * PI);
                let gone = 2.0 * PI * spandrel * k * k * k;
                println!("{label}: {got:?}, before the fillet {whole:?}, the fillet takes {gone}");
                match (&whole, &got) {
                    (Ok((before, _)), Ok((volume, area, loosest)))
                        if (volume - (before - gone)).abs() <= 1e-6 * k * area
                            && *loosest == 0.0 => {}
                    _ => wrong.push(format!(
                        "{label}: not built, checked and the closed form: {got:?}, before the fillet {whole:?}, the fillet takes {gone}"
                    )),
                }
            }
        }
    }
    held(&wrong);
}

/// 124545 turned 30 degrees about Z, and at radii where the boolean
/// refused in other words (at the edge of tolerance), was said to be too
/// large with a largest radius that fits found by builds alone, below what
/// fits (2.39655): on `main` before 2026-11-24, *"below 2.06238"* at 2.5
/// turned, *"below 0.6528"* at 1, *"below 0.5109"* at 1.5; and before
/// 2026-11-25, *"below 2.39436"* at 2.5 turned. Since 2026-11-24 the radii
/// up to 2.394 build; since 2026-11-25 a size found where the builds fail
/// at the boolean is not said (docs/design/blends.md › *Too large only
/// where it is shown*), and this test, owed until then, holds.
#[test]
fn seed_124545_is_never_said_too_large_below_what_fits() {
    let cap = 7.5 - ((1.25_f64 * 1.25 + 7.5 * 7.5).sqrt() - 2.5);
    let mut wrong = Vec::new();
    for (t, r) in [
        (Turn::Z30, 2.5),
        (Turn::None, 1.0),
        (Turn::None, 1.5),
        (Turn::None, 2.0),
    ] {
        let got = answer(&s124545(1.0, t, r));
        let label = format!("124545 {t:?} r={r}");
        said(&label, &got);
        match &got {
            Answer::Refused(words) if below(words).is_some_and(|x| x < cap * (1.0 - 1e-5)) => {
                wrong.push(format!("{label}: too large below what fits: {words}"));
            }
            _ => {}
        }
    }
    held(&wrong);
}
