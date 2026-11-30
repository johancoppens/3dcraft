//! An outside user's roofs, run as they were given: the six command
//! scripts maarteNNNN wrote for public issue 3
//! (<https://github.com/johancoppens/3dcraft/issues/3>; MIT, their author
//! and the permission in `nearly_meeting_planes/README.md`), prisms over an
//! L and a T trimmed by roof planes, each plane a slab, and 3DCraft's
//! rebuild of the L with `feature.planeCut`. Each runs as
//! `craft3d-cli run --script` runs it: a new document, then the steps in
//! order, stopping at the first that fails; its export goes into a folder
//! of the test's own instead of the working folder.
//!
//! Three build, closed and valid to the deep check, at the volume of the
//! body the script's own numbers describe, worked out here without the
//! kernel (`roof_volume`: the prism as two boxes, each wing a convex
//! polytope of half-spaces, the union by inclusion and exclusion), and the
//! two exact roofs also in closed form; their triangles at the default
//! quality are pinned. The rebuild with `feature.planeCut` is the slabs' L
//! to the rounding of the numbers each is given by.
//!
//! Three are refused at the union of the wings (`union_7`), each in its
//! own words: their planes, perturbed by a few centimetres at a tolerance
//! of 1 cm, leave faces and points between half and twice the tolerance
//! apart, and the boolean refuses them, as the developer decided on
//! 2026-10-22 (docs/decisions.md: exact bodies stay exact; a snap at a
//! working tolerance only when a real model needs it). At the default
//! tolerance of 1e-6 m the same three build, closed and valid to the deep
//! check, at the volume `roof_volume` gives for their numbers (375.86995,
//! 376.88800 and 376.46680 m³ for `_a`, `_b` and `_c`), their corners
//! split as the split L's are. They are not test cases for that snap,
//! which retries the refused union at one working tolerance, four times
//! theirs: run at ten document tolerances from 1e-6 m to 0.2 m (Check
//! 46373532406, 2026-11-30), each is refused at the union at every one
//! run from 1 cm up (1, 2, 4, 10 and 20 cm), the document at 4 cm standing
//! in for the snap's. For `_a` a pair of nearly coplanar roof planes lies
//! in the band at 1, 2 and 4 cm: taking the west pair (6.3 to 9.0 mm
//! apart) as one needs 1.8 cm or more, keeping the south pair (25.6 to
//! 29.9 mm apart) as two 1.28 cm or less, and from 6 cm both pairs are
//! one; at 10 and 20 cm its refusals come from elsewhere in the
//! construction, naming a slab's far face 37 to 40 m below the roof (as
//! `_b`'s at 2 cm and `_c`'s at 20 cm do). What their author wants, planes
//! that meet in one point, means moving the planes they were given.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_engine::{Session, Workspace};
use serde_json::{Value, json};
use std::path::PathBuf;
use std::sync::atomic::{AtomicUsize, Ordering};

/// How far a measured volume may lie from the one worked out here. Both
/// are exact for a body whose faces are all planes, so only rounding
/// separates them: on 0.3.0 they agree within 3e-13 m³. 1e-9 m³ leaves a
/// few thousand times that for a kernel that splits the faces another way,
/// and is still what moving every face by 3e-12 m does over the roofs' 345
/// to 403 m² of surface, six orders below the documents' tolerance of
/// 1e-6 m: no change to the body hides in it.
const VOLUME: f64 = 1e-9;

/// The rise per metre of the exact roofs' planes (35°) as their scripts
/// give it: each plane runs through a point and the point one unit up the
/// slope from it, `(0, 0.819152044, 0.573576436)` away (to rounding), with
/// nine decimals.
const EXACT_SLOPE: f64 = 0.573_576_436 / 0.819_152_044;

/// The same in the rebuild with `feature.planeCut`, whose planes are
/// given by normals to twelve decimals, `(0, ±0.573576436351,
/// 0.819152044289)` and its turns about z.
const PLANE_CUT_SLOPE: f64 = 0.573_576_436_351 / 0.819_152_044_289;

fn folder() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/nearly_meeting_planes")
}

/// The steps of the script `name`, `[id, params]` pairs.
fn script(name: &str) -> Vec<(String, Value)> {
    let text = std::fs::read_to_string(folder().join(format!("{name}.json"))).unwrap();
    serde_json::from_str(&text).unwrap()
}

/// What a run of a script left.
struct Ran {
    session: Session,
    /// Each step that ran, with its result.
    results: Vec<(String, Value)>,
    /// The step that failed and its error, where the run stopped.
    stopped: Option<(String, String)>,
}

impl Ran {
    /// The result of the last step `id`.
    fn last(&self, id: &str) -> &Value {
        &self
            .results
            .iter()
            .rev()
            .find(|(step, _)| step == id)
            .unwrap_or_else(|| panic!("no {id} in the run"))
            .1
    }

    /// The result of the step that made the feature `name`.
    fn feature(&self, name: &str) -> &Value {
        &self
            .results
            .iter()
            .find(|(_, result)| result["name"] == name)
            .unwrap_or_else(|| panic!("no feature {name} in the run"))
            .1
    }
}

/// Runs so far, for each its own folder.
static RUNS: AtomicUsize = AtomicUsize::new(0);

/// Runs the script `name`, then the steps `more`, as
/// `craft3d-cli run --script` runs them (apps/craft3d-cli/src/local.rs):
/// the CLI's own new document first, each step in order, the run stopped
/// at the first that fails. A `file.export` writes into a folder of this
/// run's own.
fn run_script(name: &str, more: &[(&str, Value)]) -> Ran {
    run_steps(name, script(name), more)
}

/// Runs `steps`, the script `name` as given or changed, then the steps
/// `more`, as `run_script` runs them.
fn run_steps(name: &str, mut steps: Vec<(String, Value)>, more: &[(&str, Value)]) -> Ran {
    let mut session = Session::new(Workspace::unrestricted());
    session.execute("file.new", &json!({})).unwrap();
    let run = RUNS.fetch_add(1, Ordering::Relaxed);
    let out = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join(format!("nearly-meeting-planes-{name}-{run}"));
    std::fs::create_dir_all(&out).unwrap();
    steps.extend(
        more.iter()
            .map(|(id, params)| ((*id).to_string(), params.clone())),
    );
    let mut results = Vec::new();
    for (id, mut params) in steps {
        if id == "file.export" {
            let file = params["path"].as_str().unwrap().to_string();
            params["path"] = json!(out.join(file).to_string_lossy());
        }
        match session.execute(&id, &params) {
            Ok(result) => results.push((id, result)),
            Err(error) => {
                return Ran {
                    session,
                    results,
                    stopped: Some((id, error.to_string())),
                };
            }
        }
    }
    Ran {
        session,
        results,
        stopped: None,
    }
}

/// A script that builds: no step failed and no feature, the result is one
/// closed mesh at the default quality and valid to the deep check. Its
/// measured volume and its triangles.
fn built(name: &str, more: &[(&str, Value)]) -> (f64, u64) {
    closed_and_valid(name, run_script(name, more))
}

/// What `built` asks of a run of the script `name`.
fn closed_and_valid(name: &str, mut ran: Ran) -> (f64, u64) {
    assert_eq!(ran.stopped, None, "{name}");
    for (id, result) in &ran.results {
        assert_ne!(result["status"], "failed", "{name}: {id} {result}");
    }
    let volume = ran.last("document.measure")["volume"].as_f64().unwrap();
    let export = ran.last("file.export").clone();
    assert_eq!(export["bodies"], 1, "{name}: {export}");
    assert_eq!(export["closed"], 1, "{name}: {export}");
    assert_eq!(export["quality"], "normal", "{name}: {export}");
    let check = ran
        .session
        .execute("document.check", &json!({"deep": true}))
        .unwrap();
    assert_eq!(check["ok"], true, "{name}: {check}");
    assert_eq!(check["problems"], json!([]), "{name}: {check}");
    (volume, export["triangles"].as_u64().unwrap())
}

#[track_caller]
fn assert_volume(measured: f64, expected: f64, what: &str) {
    assert!(
        (measured - expected).abs() <= VOLUME,
        "{what}: measured {measured} m³, expected {expected} m³, {:e} apart",
        measured - expected
    );
}

// ------------------------------------------------- the volume without the kernel

type P = [f64; 3];

fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: P, b: P) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: P, b: P) -> P {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn mean(points: &[P]) -> P {
    let sum = points
        .iter()
        .fold([0.0; 3], |s, p| [s[0] + p[0], s[1] + p[1], s[2] + p[2]]);
    sum.map(|c| c / points.len() as f64)
}

/// The half-space `n · x <= d`, `n` of unit length.
#[derive(Clone, Copy, Debug)]
struct Half {
    n: P,
    d: f64,
}

impl Half {
    /// The side of the plane through `point` that `normal` points away
    /// from.
    fn below(normal: P, point: P) -> Self {
        let length = dot(normal, normal).sqrt();
        let n = normal.map(|c| c / length);
        Self {
            n,
            d: dot(n, point),
        }
    }
}

/// The box from `low` to `high` as six half-spaces.
fn cuboid(low: P, high: P) -> Vec<Half> {
    let mut halves = Vec::new();
    for (axis, (lo, hi)) in low.into_iter().zip(high).enumerate() {
        let mut n = [0.0; 3];
        n[axis] = 1.0;
        halves.push(Half { n, d: hi });
        halves.push(Half {
            n: n.map(|c| -c),
            d: -lo,
        });
    }
    halves
}

/// How far a corner may lie outside a half-space and still be the
/// polytope's, how near two corners are one and how near a plane a corner
/// on it: rounding, at these sizes. In these scripts' polytopes a corner
/// breaks a half-space it belongs to by 6e-14 m at most, while distinct
/// corners lie 3e-4 m apart or more and a point that is not a corner, or a
/// corner off a plane, lies 1.7e-4 m off or more.
const NEAR: f64 = 1e-9;

/// The area of the convex polygon whose corners are `points`, in no
/// order, on a plane of unit normal `n`: the corners sorted round their
/// mean by a measure that grows with the angle (no trigonometry), then
/// summed as triangles from the mean.
fn area(points: &[P], n: P) -> f64 {
    let centre = mean(points);
    let across = if n[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let e1 = cross(n, across);
    let length = dot(e1, e1).sqrt();
    let e1 = e1.map(|c| c / length);
    let e2 = cross(n, e1);
    let turn = |p: &P| {
        let (x, y) = (dot(sub(*p, centre), e1), dot(sub(*p, centre), e2));
        let size = x.abs() + y.abs();
        if size == 0.0 {
            0.0
        } else if y >= 0.0 {
            1.0 - x / size
        } else {
            3.0 + x / size
        }
    };
    let mut sorted = points.to_vec();
    sorted.sort_by(|p, q| turn(p).total_cmp(&turn(q)));
    let twice: f64 = sorted
        .iter()
        .zip(sorted.iter().cycle().skip(1))
        .map(|(&p, &q)| dot(cross(sub(p, centre), sub(q, centre)), n))
        .sum();
    twice / 2.0
}

/// The volume of the convex polytope where all of `halves` hold (bounded:
/// a box among them). Its corners are the points where three of the
/// planes meet that break none of the half-spaces; each face, the corners
/// on one plane, is the base of a pyramid from the corners' mean. A plane
/// given twice (two slabs of the exact L on one plane) bounds one face.
fn convex_volume(halves: &[Half]) -> f64 {
    let mut corners: Vec<P> = Vec::new();
    for (i, a) in halves.iter().enumerate() {
        for (j, b) in halves.iter().enumerate().skip(i + 1) {
            for c in halves.iter().skip(j + 1) {
                let (bc, ca, ab) = (cross(b.n, c.n), cross(c.n, a.n), cross(a.n, b.n));
                let det = dot(a.n, bc);
                if det.abs() < 1e-12 {
                    continue;
                }
                let x: P = std::array::from_fn(|k| (a.d * bc[k] + b.d * ca[k] + c.d * ab[k]) / det);
                if halves.iter().all(|h| dot(h.n, x) <= h.d + NEAR)
                    && corners
                        .iter()
                        .all(|&v| dot(sub(v, x), sub(v, x)) > NEAR * NEAR)
                {
                    corners.push(x);
                }
            }
        }
    }
    if corners.len() < 4 {
        return 0.0;
    }
    let centre = mean(&corners);
    let mut faces: Vec<Half> = Vec::new();
    let mut volume = 0.0;
    for h in halves {
        if faces
            .iter()
            .any(|f| dot(f.n, h.n) > 1.0 - 1e-12 && (f.d - h.d).abs() <= NEAR)
        {
            continue;
        }
        faces.push(*h);
        let on: Vec<P> = corners
            .iter()
            .copied()
            .filter(|&v| (dot(h.n, v) - h.d).abs() <= NEAR)
            .collect();
        if on.len() >= 3 {
            volume += area(&on, h.n) * (h.d - dot(h.n, centre)) / 3.0;
        }
    }
    volume
}

fn polytope(base: &[Half], more: &[Half]) -> f64 {
    convex_volume(&[base, more].concat())
}

/// A length of a script, such as "5.000000000 m", in metres.
fn metres(text: &Value) -> f64 {
    text.as_str()
        .unwrap()
        .strip_suffix(" m")
        .unwrap()
        .parse()
        .unwrap()
}

fn point(value: &Value) -> P {
    std::array::from_fn(|k| metres(&value[k]))
}

/// The half-spaces a script's slabs or plane cuts keep, in its order and
/// by name. A slab's datum plane runs through three points `p0, p1, p2`,
/// its normal `(p1 - p0) × (p2 - p0)` points out of the solid, and the
/// slab is extruded against it (`reversed`) from a rectangle of ±40 m
/// about `p0`, 37 or 40 m deep. Every point of the prism lies within 20 m
/// of every `p0` and no more than 10 m below any of the planes, so within
/// the prism a slab is its half-space; the rectangles and depths are asserted
/// here, which ties that reading to the files. A plane cut keeps the side
/// its normal points away from (`side` left at `below`), its planes named
/// `<feature><index>`, and cuts a block that holds the prism, asserted
/// likewise.
fn half_spaces(steps: &[(String, Value)]) -> Vec<(String, Half)> {
    let mut found = Vec::new();
    for (id, params) in steps {
        match id.as_str() {
            "datum.plane" => {
                let [p0, p1, p2] = [0_usize, 1, 2].map(|i| point(&params["through"][i]));
                let name = params["name"].as_str().unwrap();
                let name = name.strip_suffix("_plane").unwrap().to_string();
                found.push((name, Half::below(cross(sub(p1, p0), sub(p2, p0)), p0)));
            }
            "sketch.rect" => {
                let corner = |key: &str| [0_usize, 1].map(|k| metres(&params[key][k]));
                assert_eq!(corner("from"), [-40.0, -40.0], "{params}");
                assert_eq!(corner("to"), [40.0, 40.0], "{params}");
            }
            "feature.extrude" if params["sketch"] != "Outline" => {
                assert_eq!(params["reversed"], true, "{params}");
                let depth = metres(&params["distance"]);
                assert!(depth == 37.0 || depth == 40.0, "{params}");
            }
            "feature.block" => {
                let (at, size) = (point(&params["position"]), point(&params["size"]));
                assert!(at[0] <= 0.0 && at[1] <= 0.0 && at[2] <= 0.0, "{params}");
                let far = [12.0, 12.0, 10.0];
                assert!((0..3).all(|k| at[k] + size[k] >= far[k]), "{params}");
            }
            "feature.planeCut" => {
                let feature = params["name"].as_str().unwrap();
                for (i, plane) in params["planes"].as_array().unwrap().iter().enumerate() {
                    assert!(plane.get("side").is_none(), "{plane}");
                    let normal: P = std::array::from_fn(|k| plane["normal"][k].as_f64().unwrap());
                    let at = point(&plane["point"]);
                    found.push((format!("{feature}{i}"), Half::below(normal, at)));
                }
            }
            _ => {}
        }
    }
    found
}

/// The L's volume from its wings' planes (those whose names start with
/// `wings[0]` and `wings[1]`): `PRISM ∩ (A ∪ B)`, the prism the boxes of
/// its two arms, `[0, 10] × [0, 6]` and `[0, 6] × [6, 12]`, which share a
/// face; per arm `|arm ∩ A| + |arm ∩ B| - |arm ∩ A ∩ B|`, each convex.
fn l_hip_volume(halves: &[(String, Half)], wings: [&str; 2]) -> f64 {
    let [a, b] = wings.map(|wing| {
        halves
            .iter()
            .filter(|(name, _)| name.starts_with(wing))
            .map(|(_, h)| *h)
            .collect::<Vec<_>>()
    });
    assert_eq!((a.len(), b.len()), (4, 4));
    let both = [a.as_slice(), b.as_slice()].concat();
    [
        cuboid([0.0, 0.0, 0.0], [10.0, 6.0, 10.0]),
        cuboid([0.0, 6.0, 0.0], [6.0, 12.0, 10.0]),
    ]
    .iter()
    .map(|arm| polytope(arm, &a) + polytope(arm, &b) - polytope(arm, &both))
    .sum()
}

/// The T's: `PRISM ∩ (S ∩ (N ∪ (E ∩ W)))`, the prism the boxes of its bar,
/// `[0, 12] × [0, 6]`, and its stem, `[3, 9] × [6, 12]`; per box
/// `|S ∩ N| + |S ∩ E ∩ W| - |S ∩ N ∩ E ∩ W|`.
fn t_cross_volume(halves: &[(String, Half)]) -> f64 {
    let plane = |name: &str| {
        halves
            .iter()
            .find(|(label, _)| label.as_str() == name)
            .unwrap()
            .1
    };
    let [s, n, e, w] = ["S", "N", "E", "W"].map(plane);
    [
        cuboid([0.0, 0.0, 0.0], [12.0, 6.0, 10.0]),
        cuboid([3.0, 6.0, 0.0], [9.0, 12.0, 10.0]),
    ]
    .iter()
    .map(|part| {
        polytope(part, &[s, n]) + polytope(part, &[s, e, w]) - polytope(part, &[s, n, e, w])
    })
    .sum()
}

/// The volume of the body the script `name` describes, from its own
/// numbers.
fn roof_volume(name: &str) -> f64 {
    let halves = half_spaces(&script(name));
    if name == "l_hip_planecut" {
        l_hip_volume(&halves, ["wingA", "wingB"])
    } else if name.starts_with("l_hip") {
        l_hip_volume(&halves, ["A_", "B_"])
    } else {
        t_cross_volume(&halves)
    }
}

// ------------------------------------------------------------ the three that build

/// The exact L in closed form: `288 + 126 s` for planes of slope `s`. The
/// walls up to the eaves are 3 m over the L's 96 m²; above them the roof
/// rises `s` times the distance `d` it runs in from the eaves, and the
/// integral of `d` over the L is 126 m³: 54 over the square where the
/// arms cross (`d = min(m, 6 - m)` with `m = min(x, y)`), 27 over the rest
/// of arm A (4 × 6 m) and 45 over the rest of arm B (6 × 6 m). Its
/// triangles: 26 = 2 × 15 - 4, a closed mesh of triangles with no corners
/// but the body's 15 (six on the ground, six at the eaves, three where
/// ridges end, one of them where four planes meet at (3, 3)).
#[test]
fn l_hip_exact_builds_closed_at_its_closed_form() {
    let (volume, triangles) = built("l_hip_exact", &[]);
    assert_volume(volume, roof_volume("l_hip_exact"), "the half-spaces");
    assert_volume(volume, 288.0 + 126.0 * EXACT_SLOPE, "the closed form");
    assert_eq!(triangles, 26);
}

/// Every plane's height and pitch perturbed (seed 13) at a tolerance of
/// 1e-6 m: the points where four planes met split into edges of 0.94 to
/// 8 mm. 82 triangles, 2 × 43 - 4, a regression pin: the body its numbers
/// describe has 32 corners (counted as for the three refused at 1 cm,
/// below), and the tessellator cuts long straight edges in front of those
/// short ones at eleven points more (`crates/tess/src/long.rs`: seven
/// along arm A's 4.06 m ridge, four on two valleys from the split hip).
/// Its volume is its planes', worked out without the kernel (the outside
/// user measured 375.9154 m³ on 0.2.1).
#[test]
fn l_hip_noisy_split_builds_closed_with_its_corners_split() {
    let (volume, triangles) = built("l_hip_noisy_split", &[]);
    assert_volume(volume, roof_volume("l_hip_noisy_split"), "the half-spaces");
    assert_eq!(triangles, 82);
}

/// The T in closed form: `324 + 171 s`. The walls are 3 m over the T's
/// 108 m²; the integral of `d` is 171 m³: 27 over each end of the bar
/// beside the stem (3 × 6 m), 54 over the stem (6 × 6 m), whose ridge runs
/// into the bar's, and 63 over the bar's middle (6 × 6 m), where
/// `d = min(y, max(6 - y, c))` with `c` the distance in from the stem's
/// sides, `9 + c²/2` across. Its triangles: 36 = 2 × 20 - 4 (eight
/// corners on the ground, eight at the eaves, the three gables' apexes,
/// and the point (6, 3) where the ridges and both valleys meet).
#[test]
fn t_cross_gable_exact_builds_closed_at_its_closed_form() {
    let (volume, triangles) = built("t_cross_gable_exact", &[]);
    assert_volume(
        volume,
        roof_volume("t_cross_gable_exact"),
        "the half-spaces",
    );
    assert_volume(volume, 324.0 + 171.0 * EXACT_SLOPE, "the closed form");
    assert_eq!(triangles, 36);
}

/// The rebuild with `feature.planeCut` (8 history entries instead of 34)
/// is the slabs' L: the same 26 triangles, and the same volume but for
/// the numbers each is given by. The slabs' planes run through points to
/// nine decimals, the cut's have normals to twelve, so their slopes differ
/// by 1.8e-10 and the volumes by 126 m³ times that, 2.3e-8 m³; nothing
/// else may part them.
#[test]
fn the_l_hip_cut_by_planes_is_the_l_hip_of_slabs() {
    let more = [
        (
            "document.measure",
            json!({"feature": "Result", "inertia": false}),
        ),
        (
            "file.export",
            json!({"path": "l_hip_planecut.stl", "bodies": ["Result"]}),
        ),
    ];
    let (volume, triangles) = built("l_hip_planecut", &more);
    assert_volume(volume, roof_volume("l_hip_planecut"), "the half-spaces");
    assert_volume(volume, 288.0 + 126.0 * PLANE_CUT_SLOPE, "the closed form");
    assert_eq!(triangles, 26);
    let (slabs, _) = built("l_hip_exact", &[]);
    let digits = 126.0 * (PLANE_CUT_SLOPE - EXACT_SLOPE);
    assert!(
        (volume - slabs - digits).abs() <= 2.0 * VOLUME,
        "cut by planes {volume} m³, of slabs {slabs} m³: {:e} apart, the digits explain {digits:e}",
        volume - slabs
    );
}

// ----------------------------------- the three refused at 1 cm, built at 1e-6 m

/// The script `name` refused at the union of its wings in the words
/// `kind`: every step before the union regenerated, both wings built, the
/// union failed with that refusal at the edge of tolerance, the final
/// intersection failed because of it, and the run stopped at
/// `document.measure` (the CLI's exit code 1), the result having no body.
/// The faces each refusal names are left out: they are the kernel's
/// choice of where it first saw the trouble. So, too, is which of the
/// refusals at the edge of tolerance a case meets (`_c`'s words changed
/// between 0.2.1 and 0.3.0): other words here are not a regression by
/// themselves, so long as the union is still refused at the edge of
/// tolerance: the expectation then follows the new words, with the reason
/// logged. A body built here is a change to look at: a document at 4 cm,
/// standing in for a snap at one working tolerance, did not build them
/// (the module's text).
fn refused_at_the_union(name: &str, kind: &str) {
    let ran = run_script(name, &[]);
    let (id, error) = ran
        .stopped
        .clone()
        .unwrap_or_else(|| panic!("{name} ran to the end"));
    assert_eq!(id, "document.measure", "{name}: {error}");
    assert!(error.contains("has no body"), "{name}: {error}");
    let at = ran
        .results
        .iter()
        .position(|(_, result)| result["name"] == "union_7")
        .unwrap();
    for (step, result) in &ran.results[..at] {
        assert_ne!(result["status"], "failed", "{name}: {step} {result}");
    }
    for wing in ["intersect_3", "intersect_6"] {
        let state = ran.feature(wing);
        assert_eq!(state["status"], "ok", "{name}: {state}");
    }
    let union = ran.feature("union_7");
    assert_eq!(union["status"], "failed", "{name}: {union}");
    let words = union["error"].as_str().unwrap();
    assert!(words.contains(kind), "{name}: {words}");
    assert!(
        words.contains("(at the edge of tolerance)"),
        "{name}: {words}"
    );
    let last = ran.feature("intersect_8");
    assert_eq!(last["status"], "failed", "{name}: {last}");
    assert_eq!(last["causedBy"], union["id"], "{name}: {last}");
}

/// Seed 10: faces of `A_west` and `B_west` between half and twice the
/// tolerance apart.
#[test]
fn l_hip_noisy_refused_1cm_a_is_refused_as_faces_neither_one_nor_two() {
    refused_at_the_union(
        "l_hip_noisy_refused_1cm_a",
        "two faces between half and twice the tolerance apart",
    );
}

/// Seed 1: points of `A_south`'s and `B_west`'s faces closer together than
/// the tolerance can tell apart.
#[test]
fn l_hip_noisy_refused_1cm_b_is_refused_as_points_too_close_to_tell_apart() {
    refused_at_the_union(
        "l_hip_noisy_refused_1cm_b",
        "two points closer together than the tolerance can tell apart",
    );
}

/// Seed 4: a piece of a face within tolerance of a face of `B_south` it
/// is not coincident with (on 0.2.1 the words were "a curve that is partly
/// on and partly off a face boundary").
#[test]
fn l_hip_noisy_refused_1cm_c_is_refused_as_a_piece_of_a_face_within_tolerance() {
    refused_at_the_union(
        "l_hip_noisy_refused_1cm_c",
        "a piece of a face lies within tolerance of a face it is not coincident with",
    );
}

/// The script `name` run at the default tolerance, 1e-6 m: its own
/// `file.new` given no `tolerance` (the 1 cm it gives is asserted), the
/// same document as the probe of Check 46373532406 made by setting the
/// tolerance to 1e-6. What `built` asks of it, and its volume and
/// triangles.
///
/// The numbers the three tests below hold come from that probe's run (on
/// ab43cc1c, 2026-11-30, never merged), not from this code: each built one
/// closed body valid to the deep check, 5.7e-14, 0 and 1.1e-13 m³ from
/// `roof_volume`, with 56, 48 and 58 triangles. 56 and 48 are 2 × 30 - 4
/// and 2 × 26 - 4: the bodies the numbers of `_a` and `_b` describe have
/// 30 and 26 corners, counted without the kernel (the points where three
/// of their sixteen planes meet at which the planes that bound the body
/// there span space; with the edges and faces counted alike, V - E + F =
/// 2), so their meshes have no vertex but the corners. `_c`'s body has 30
/// corners too: its 58 has one point more, the middle of the 4.71 m valley
/// between `A_north`'s and `B_west`'s roofs, which the tessellator cuts
/// because the split hip's short edges lie in front of it
/// (`crates/tess/src/long.rs`). Such a cut adds two triangles wherever
/// that rule asks for one, so all three counts pin the tessellator too;
/// the corners explain 56 and 48, they do not require them.
fn built_at_the_default_tolerance(name: &str) -> (f64, u64) {
    let mut steps = script(name);
    let (id, params) = &mut steps[0];
    assert_eq!(id.as_str(), "file.new", "{name}");
    let given = params.as_object_mut().unwrap().remove("tolerance");
    assert_eq!(given, Some(json!(0.01)), "{name}");
    closed_and_valid(name, run_steps(name, steps, &[]))
}

/// Seed 10 at 1e-6 m: the west pair of planes, 6.3 to 9.0 mm apart, is two
/// places.
#[test]
fn l_hip_noisy_refused_1cm_a_builds_at_the_default_tolerance() {
    let name = "l_hip_noisy_refused_1cm_a";
    let (volume, triangles) = built_at_the_default_tolerance(name);
    assert_volume(volume, roof_volume(name), "the half-spaces");
    assert_eq!(triangles, 56);
}

/// Seed 1 at 1e-6 m: its nearest two corners, 0.3 mm apart, are two
/// places.
#[test]
fn l_hip_noisy_refused_1cm_b_builds_at_the_default_tolerance() {
    let name = "l_hip_noisy_refused_1cm_b";
    let (volume, triangles) = built_at_the_default_tolerance(name);
    assert_volume(volume, roof_volume(name), "the half-spaces");
    assert_eq!(triangles, 48);
}

/// Seed 4 at 1e-6 m: the south pair of planes, 7.7 to 20.6 mm apart, is
/// two places.
#[test]
fn l_hip_noisy_refused_1cm_c_builds_at_the_default_tolerance() {
    let name = "l_hip_noisy_refused_1cm_c";
    let (volume, triangles) = built_at_the_default_tolerance(name);
    assert_volume(volume, roof_volume(name), "the half-spaces");
    assert_eq!(triangles, 58);
}
