//! `file.export` holds the angle criterion as a wish (the developer, 2026-12-01, after the
//! VisionCraft probe), in every mesh format (STL, 3MF, OBJ, glTF): a body the tessellator cannot
//! mesh with the angle is meshed without it, at the same tolerance, as the window draws such a
//! body, and named in the answer's `warnings` with the tessellator's reason, instead of the whole
//! export being refused.
//!
//! Oracles, none of them the code that decides:
//! - such a file is, byte for byte, the file of the same export asked without the angle
//!   (`"angle": 0`, or a `tolerance` alone), which `file.export` wrote before as it writes it now;
//!   also for an STL or 3MF file at normal, which keeps the print's finer chord;
//! - in a file of several bodies only the body that cannot hold the angle loses it: another body's
//!   triangles are those of its export alone with the angle, and not those without it;
//! - a design whose every body holds the angle is written as before: its files hold the
//!   tessellator's triangles with the angle at the answer's tolerance, and nothing is said;
//! - a body the tessellator refuses without the angle too is refused as before, with its refusal
//!   with the angle (for the rod here the same words as without it), and nothing is written.
//!
//! The body that refuses the angle is the dome of `pole_fan.rs`, built the same way here: a dome
//! over an ellipse 1 by 0.01 mm closed across a seam in a tip over 0.9 of its half axis, in a
//! turned frame, written to a STEP file and read by `file.import`. The tessellator refuses the angle
//! on it at its automatic tolerance (1.304e-3 mm, quality normal) and at coarse in every format
//! ("face 0 cannot be tessellated: the surface turns away from the chords …"; measured on the branch
//! `check/tess-loop-place`, probe Check 46772320334: from about 8e-4 to 1.3e-3 mm and at twice that,
//! where it holds it from 1.9e-3 mm to 2.8 mm but at 0.55 mm).
//!
//! **Expectation changed** (2026-12-01, `check/tess-loop-place`; docs/testing.md › *Changing an
//! expectation*). Until then the body was the published ship propeller,
//! `docs/examples/published/ship-propeller.3dcraft`, refused with the angle at its automatic
//! tolerance, at coarse and at a print's chord of 0.62 and 0.82 mm. (1) The reason is a fact: the
//! search for a point's place put two points of each blade's edge across its nose, 0.99 and 0.89 mm
//! off the edge, which no triangle could follow; they now lie on the edge (docs/design/tessellator.md
//! › *A loop's points on their own sheet*), and the propeller holds the angle at every setting these
//! tests used. (2) Not weaker: every claim of the wish is held as before on the dome, which still
//! cannot hold the angle (as `pole_fan.rs` pins), and the propeller's own pin turns into the claim
//! that it is written with the angle, without a word. (3) Pinned independently of the code: the
//! dome's files are byte for byte the exports with `"angle": 0`, closed; the propeller's mesh with the
//! angle is closed, within the tolerance of its surfaces and facing them by a search of its own
//! (`tess_loop_place.rs`). (4) Logged in the dev log, 2026-12-02. The propeller over a
//! plate pinned a print's second try (the angle refused at the print's finer chord, held at the
//! automatic tolerance) and its third (refused at both, the mesh at the chord without it); the dome
//! 128 times as large pins the second again, and the third has no body now: the dome at its own size
//! holds the angle at every print chord of 0.1 mm and more, 128 times as large at every automatic
//! tolerance a plate gave it (1.67 to 3.34 mm), and the propeller at every chord; owed (M3's Open).
//! The fourth try (the chord refused without the angle too) was never pinned.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;

use common::plain::run;
use common::{error, session_in, workdir};
use craft3d_engine::Session;
use craft3d_geom::{Curve3, NurbsCurve, NurbsSurface, Plane, Surface};
use craft3d_io::{StepBody, StepOptions, export_step};
use craft3d_math::{Frame, Vec3};
use craft3d_testkit::readers::gltf::{GltfNode, read_glb};
use craft3d_topo::{Body, BodyKind, Coedge};
use serde_json::{Value, json};
use std::f64::consts::FRAC_1_SQRT_2;
use std::path::{Path, PathBuf};

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// A dome over the ellipse with the half axes `a` and `b`, closed across a
/// seam on `+x` in a tip `length` over `foot`, on a flat base (as
/// `pole_fan.rs` builds it).
fn seamed_dome(frame: &Frame, (a, b): (f64, f64), foot: [f64; 2], length: f64) -> Body {
    let ring = [
        (1.0, 0.0),
        (1.0, 1.0),
        (0.0, 1.0),
        (-1.0, 1.0),
        (-1.0, 0.0),
        (-1.0, -1.0),
        (0.0, -1.0),
        (1.0, -1.0),
        (1.0, 0.0),
    ];
    let top = frame.point(foot[0], foot[1], length);
    let (mut net, mut weights, mut rim, mut rim_weights) = (vec![], vec![], vec![], vec![]);
    for (i, &(x, y)) in ring.iter().enumerate() {
        let w = if i % 2 == 1 { FRAC_1_SQRT_2 } else { 1.0 };
        let low = frame.point(a * x, b * y, 0.0);
        net.extend([low, frame.point(a * x, b * y, length), top]);
        weights.extend([w; 3]);
        rim.push(low);
        rim_weights.push(w);
    }
    let knots = vec![
        0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0,
    ];
    let ends = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
    let surface = NurbsSurface::new(
        2,
        2,
        knots.clone(),
        ends.clone(),
        9,
        3,
        net.clone(),
        weights,
    )
    .unwrap();
    let rim = NurbsCurve::new(2, knots, rim, rim_weights).unwrap();
    let seam = NurbsCurve::new(2, ends, net[..3].to_vec(), vec![1.0; 3]).unwrap();
    let forward = |edge| Coedge {
        edge,
        reversed: false,
    };
    let backward = |edge| Coedge {
        edge,
        reversed: true,
    };
    let mut body = Body::new(BodyKind::Solid);
    let (start, apex) = (body.add_vertex(net[0]), body.add_vertex(top));
    let rim = body.add_edge(Curve3::Nurbs(rim), (0.0, 1.0), start, start);
    let seam = body.add_edge(Curve3::Nurbs(seam), (0.0, 1.0), start, apex);
    let outline = body.add_loop(vec![forward(rim), forward(seam), backward(seam)]);
    let dome = body.add_face(Surface::Nurbs(surface), false, vec![outline]);
    let down = frame.reversed_at(frame.origin()).unwrap();
    let outline = body.add_loop(vec![backward(rim)]);
    let base = body.add_face(Surface::Plane(Plane::new(down)), false, vec![outline]);
    body.add_shell(vec![dome, base]);
    body
}

/// A session in `dir` with the dome that refuses the angle read from a STEP
/// file (`pole_fan.rs`: 1 by 0.01 mm, its tip over 0.9, its seam on +x, in
/// the turned frame of `crates/kernel/tests/pole_measure.rs`): its body is
/// the feature `Dome (F1)`.
fn dome(dir: &Path) -> Session {
    dome_at(dir, 1.0)
}

/// [`dome`] made `k` times as large, its frame's origin too.
fn dome_at(dir: &Path, k: f64) -> Session {
    let frame = Frame::new(
        Vec3::new(3.0, -2.0, 5.0) * k,
        Vec3::new(2.0, -3.0, 6.0),
        Vec3::new(1.0, 0.3, 0.0),
    )
    .unwrap();
    let body = seamed_dome(&frame, (k, 0.01 * k), [0.9 * k, 0.0], 0.5 * k);
    let (bytes, _) = export_step(&[StepBody::new("Dome", &body)], &StepOptions::default()).unwrap();
    std::fs::write(dir.join("dome.step"), bytes).unwrap();
    let mut s = session_in(dir);
    run(&mut s, "file.new", json!({"units": "mm"}));
    let imported = run(&mut s, "file.import", json!({"path": "dome.step"}));
    assert_eq!(imported["bodies"][0]["status"], "ok", "{imported}");
    s
}

/// The dome's automatic tolerance (quality normal), in mm.
const DOME_TOLERANCE: f64 = 0.0013042854850886139;

/// A session in `dir` with the published ship propeller open.
fn propeller(dir: &Path) -> Session {
    std::fs::copy(
        root().join("docs/examples/published/ship-propeller.3dcraft"),
        dir.join("ship-propeller.3dcraft"),
    )
    .unwrap();
    let mut s = session_in(dir);
    run(
        &mut s,
        "file.open",
        json!({"path": "ship-propeller.3dcraft"}),
    );
    s
}

fn read(dir: &Path, name: &str) -> Vec<u8> {
    std::fs::read(dir.join(name)).unwrap()
}

fn warnings(out: &Value) -> Vec<String> {
    out.get("warnings")
        .and_then(Value::as_array)
        .map(|said| {
            said.iter()
                .map(|w| w.as_str().unwrap().to_string())
                .collect()
        })
        .unwrap_or_default()
}

/// The answer says one thing: that the dome's body (feature F1) is meshed
/// without the angle of `degrees`, and why (the tessellator's refusal,
/// which names the face).
fn says_the_dome_lost_its_angle(out: &Value, degrees: &str) {
    let said = warnings(out);
    assert_eq!(said.len(), 1, "{out}");
    assert!(
        said[0].starts_with(&format!(
            "Dome (F1): meshed without the angle criterion of {degrees}°, which could not be held on it at this tolerance (face "
        )),
        "{out}"
    );
    assert!(said[0].contains("cannot be tessellated"), "{out}");
    // Nothing fell together in the file's numbers.
    assert!(out.get("mergedPoints").is_none(), "{out}");
}

/// An export's answer and its file.
type Written = (Value, Vec<u8>);

/// Exports `params` to `name`, then the same without the angle (`plain`)
/// to the same name (an OBJ names its material library after itself):
/// both answers and both files.
fn wish_and_plain(
    s: &mut Session,
    dir: &Path,
    name: &str,
    mut params: Value,
    mut plain: Value,
) -> (Written, Written) {
    params["path"] = json!(name);
    let wish = run(s, "file.export", params);
    let wish_bytes = read(dir, name);
    plain["path"] = json!(name);
    let alone = run(s, "file.export", plain);
    let alone_bytes = read(dir, name);
    ((wish, wish_bytes), (alone, alone_bytes))
}

#[test]
fn a_body_that_cannot_hold_the_angle_is_written_without_it_and_said_so() {
    let dir = workdir("export-angle-wish", "dome");
    let mut s = dome(&dir);
    // glTF at the default quality (normal: the automatic tolerance, 10°),
    // refused before the angle was a wish.
    let ((wish, wish_file), (plain, plain_file)) =
        wish_and_plain(&mut s, &dir, "dome.glb", json!({}), json!({"angle": 0}));
    says_the_dome_lost_its_angle(&wish, "10");
    assert_eq!(
        (&wish["quality"], &wish["angle"]),
        (&json!("normal"), &json!(10.0)),
        "{wish}"
    );
    assert!(warnings(&plain).is_empty(), "{plain}");
    assert_eq!(plain["angle"], Value::Null, "{plain}");
    for key in [
        "tolerance",
        "triangles",
        "bodies",
        "closed",
        "hiddenLeftOut",
    ] {
        assert_eq!(wish[key], plain[key], "{key}: {wish} {plain}");
    }
    assert_eq!(wish["bodies"], 1, "{wish}");
    assert_eq!(wish["tolerance"], DOME_TOLERANCE, "{wish}");
    assert_eq!(wish["closed"], 1, "{wish}");
    assert!(wish_file == plain_file, "the glTF files differ");
    let tolerance = wish["tolerance"].as_f64().unwrap();

    // STL at quality coarse (twice the tolerance, 20°; the dome's automatic
    // tolerance is finer than a print's chord), refused before.
    let ((wish, wish_file), (plain, plain_file)) = wish_and_plain(
        &mut s,
        &dir,
        "dome.stl",
        json!({"quality": "coarse"}),
        json!({"quality": "coarse", "angle": 0}),
    );
    says_the_dome_lost_its_angle(&wish, "20");
    assert_eq!(wish["tolerance"], plain["tolerance"]);
    assert!(
        (wish["tolerance"].as_f64().unwrap() - 2.0 * tolerance).abs() <= 1e-12 * tolerance,
        "{wish}"
    );
    assert!(wish_file == plain_file, "the STL files differ");

    // A tolerance and an angle given, in 3MF and OBJ: the file of the
    // tolerance alone, which has no angle.
    for name in ["dome.3mf", "dome.obj"] {
        let ((wish, wish_file), (plain, plain_file)) = wish_and_plain(
            &mut s,
            &dir,
            name,
            json!({"tolerance": tolerance, "angle": 10}),
            json!({"tolerance": tolerance}),
        );
        says_the_dome_lost_its_angle(&wish, "10");
        assert_eq!(wish["triangles"], plain["triangles"], "{name}");
        assert!(wish_file == plain_file, "{name}: the files differ");
    }
}

/// The published ship propeller, which these tests used as the body that
/// refuses the angle until 2026-12-01 (the expectation changed, above): written
/// with the angle at the settings they used, without a word.
#[test]
fn the_propeller_is_written_with_the_angle_now() {
    let dir = workdir("export-angle-wish", "propeller");
    let mut s = propeller(&dir);
    for (name, quality, degrees) in [
        ("propeller.glb", "normal", 10.0),
        ("propeller.stl", "coarse", 20.0),
    ] {
        let out = run(
            &mut s,
            "file.export",
            json!({"path": name, "quality": quality}),
        );
        assert!(warnings(&out).is_empty(), "{name}: {out}");
        assert_eq!(out["angle"], json!(degrees), "{name}: {out}");
        assert_eq!(out["closed"], 1, "{name}: {out}");
    }
}

/// A primitive's positions and triangles.
type Primitive = (Vec<[f64; 3]>, Vec<[usize; 3]>);

/// The triangles of each primitive of a node: positions and indices.
fn triangles(node: &GltfNode) -> Vec<Primitive> {
    node.primitives
        .iter()
        .map(|p| (p.positions.clone(), p.triangles.clone()))
        .collect()
}

#[test]
fn only_the_body_that_cannot_hold_the_angle_is_meshed_without_it() {
    let dir = workdir("export-angle-wish", "per-body");
    let mut s = dome(&dir);
    // A pin beside the dome, small enough to leave the dome's tolerance its
    // own: the dome's automatic tolerance is given, at which the dome
    // refuses the angle and the pin is kept round by it.
    run(
        &mut s,
        "feature.cylinder",
        json!({"name": "Pin", "radius": 0.1, "height": 0.2, "position": [10, 10, 0]}),
    );
    let given = json!({"tolerance": DOME_TOLERANCE, "angle": 10});
    let mut both_params = given.clone();
    both_params["path"] = json!("both.glb");
    let both = run(&mut s, "file.export", both_params);
    says_the_dome_lost_its_angle(&both, "10");
    let file = read_glb(&read(&dir, "both.glb")).unwrap();
    let names: Vec<&str> = file.nodes.iter().map(|n| n.name.as_str()).collect();
    assert_eq!(names, ["Dome", "Pin"]);
    // The pin with the angle: as its export alone, and not as without it.
    let mut pin_params = given.clone();
    pin_params["path"] = json!("pin.glb");
    pin_params["bodies"] = json!(["Pin"]);
    let pin = run(&mut s, "file.export", pin_params);
    assert!(warnings(&pin).is_empty(), "{pin}");
    let pin_plain = run(
        &mut s,
        "file.export",
        json!({"path": "pin-plain.glb", "bodies": ["Pin"], "tolerance": DOME_TOLERANCE}),
    );
    let alone = read_glb(&read(&dir, "pin.glb")).unwrap();
    let plain = read_glb(&read(&dir, "pin-plain.glb")).unwrap();
    assert_eq!(triangles(&file.nodes[1]), triangles(&alone.nodes[0]));
    assert_ne!(triangles(&file.nodes[1]), triangles(&plain.nodes[0]));
    assert!(
        pin["triangles"].as_u64().unwrap() > pin_plain["triangles"].as_u64().unwrap(),
        "{pin} {pin_plain}"
    );
    // The dome without it: as its export alone without the angle.
    run(
        &mut s,
        "file.export",
        json!({"path": "dome-plain.glb", "bodies": ["Dome"], "tolerance": DOME_TOLERANCE}),
    );
    let dome = read_glb(&read(&dir, "dome-plain.glb")).unwrap();
    assert_eq!(triangles(&file.nodes[0]), triangles(&dome.nodes[0]));
}

/// A plate, a pin far from it (which the angle keeps round) and a ring.
fn parts(dir: &Path) -> Session {
    let mut s = session_in(dir);
    run(&mut s, "file.new", json!({"units": "mm"}));
    run(
        &mut s,
        "feature.block",
        json!({"name": "Plate", "size": [1000, 800, 10]}),
    );
    run(
        &mut s,
        "feature.cylinder",
        json!({"name": "Pin", "radius": 10, "height": 20, "position": [1200, 0, 0]}),
    );
    run(
        &mut s,
        "feature.torus",
        json!({"name": "Ring", "major": 40, "minor": 6, "position": [0, 1000, 0]}),
    );
    s
}

/// A triangle as the 32-bit corners a file holds (a zero of either sign
/// as +0), turned so that its least corner is first (its orientation
/// kept).
type Corners = [[u32; 3]; 3];

fn unsigned_zero(bits: u32) -> u32 {
    if bits == 0x8000_0000 { 0 } else { bits }
}

fn turned(t: Corners) -> Corners {
    let least = (0..3).min_by_key(|&k| t[k]).unwrap();
    [t[least], t[(least + 1) % 3], t[(least + 2) % 3]]
}

/// The triangles of a binary STL file, sorted.
fn stl_triangles(bytes: &[u8]) -> Vec<Corners> {
    let count = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
    assert_eq!(bytes.len(), 84 + 50 * count);
    let mut out: Vec<Corners> = (0..count)
        .map(|t| {
            let at = 84 + t * 50 + 12;
            let corner = |k: usize| {
                let p = at + k * 12;
                [0, 1, 2].map(|i| {
                    unsigned_zero(u32::from_le_bytes(
                        bytes[p + i * 4..p + i * 4 + 4].try_into().unwrap(),
                    ))
                })
            };
            turned([corner(0), corner(1), corner(2)])
        })
        .collect();
    out.sort_unstable();
    out
}

/// FNV-1a over the bytes (as `mesh_digests.rs`), for the record.
fn fnv(bytes: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for &b in bytes {
        h ^= u64::from(b);
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    h
}

#[test]
fn a_design_whose_every_body_holds_the_angle_is_written_as_before() {
    let dir = workdir("export-angle-wish", "as-before");
    let mut s = parts(&dir);
    run(&mut s, "file.save", json!({"path": "parts.3dcraft"}));
    let doc = craft3d_format::load(&dir.join("parts.3dcraft")).unwrap();
    let regen = craft3d_regen::regenerate(&doc);
    // The tessellator's triangles of every body with the angle of
    // `degrees` at `tolerance`, as 32-bit corners, sorted (those with two
    // corners at one place left out, as every mesh file leaves them out).
    let tessellated = |tolerance: f64, degrees: f64| -> Vec<Corners> {
        let params = craft3d_tess::TessParams {
            chordal_tolerance: tolerance,
            max_angle: Some(degrees.to_radians()),
            ..craft3d_tess::TessParams::default()
        };
        let mut out = Vec::new();
        for (_, body) in regen.bodies() {
            let mesh = craft3d_tess::tessellate_body(body, &params).unwrap();
            for t in 0..mesh.triangles.len() {
                let corners = mesh.corners(t).unwrap();
                let bits = corners.map(|p| [p.x + 0.0, p.y + 0.0, p.z + 0.0].map(f64::to_bits));
                if bits[0] == bits[1] || bits[1] == bits[2] || bits[2] == bits[0] {
                    continue;
                }
                out.push(turned(corners.map(|p| {
                    [p.x as f32, p.y as f32, p.z as f32].map(|c| unsigned_zero(c.to_bits()))
                })));
            }
        }
        out.sort_unstable();
        out
    };
    // STL at normal (held to a print's finer chord) and at coarse, and the
    // formats that are not printed at normal.
    for (name, quality, degrees) in [
        ("parts.stl", "normal", 10.0),
        ("coarse.stl", "coarse", 20.0),
        ("parts.obj", "normal", 10.0),
        ("parts.3mf", "normal", 10.0),
        ("parts.glb", "normal", 10.0),
    ] {
        let out = run(
            &mut s,
            "file.export",
            json!({"path": name, "quality": quality}),
        );
        assert!(out.get("warnings").is_none(), "{name}: {out}");
        assert_eq!(out["angle"], degrees, "{name}: {out}");
        assert_eq!(out["bodies"], 3, "{name}: {out}");
        assert_eq!(out["closed"], 3, "{name}: {out}");
        let tolerance = out["tolerance"].as_f64().unwrap();
        let expected = tessellated(tolerance, degrees);
        assert_eq!(
            out["triangles"].as_u64(),
            Some(expected.len() as u64),
            "{name}: {out}"
        );
        if name.ends_with(".stl") {
            assert!(
                stl_triangles(&read(&dir, name)) == expected,
                "{name}: not the tessellator's triangles with the angle"
            );
        }
        let bytes = read(&dir, name);
        println!(
            "digest {name} {quality} {:016x} {} bytes, {} triangles, tolerance {tolerance}",
            fnv(&bytes),
            bytes.len(),
            out["triangles"]
        );
    }
}

#[test]
fn a_body_refused_without_the_angle_too_is_refused_as_before() {
    let dir = workdir("export-angle-wish", "refused");
    let mut s = session_in(&dir);
    run(&mut s, "file.new", json!({"units": "mm"}));
    run(
        &mut s,
        "feature.cylinder",
        json!({"name": "Rod", "radius": 10, "height": 5}),
    );
    // Far more points on its rims than the tessellator makes, with the
    // angle or without it.
    for name in ["rod.stl", "rod.glb"] {
        let with = error(
            &mut s,
            "file.export",
            json!({"path": name, "tolerance": 1e-7, "angle": 10}),
        );
        let without = error(
            &mut s,
            "file.export",
            json!({"path": name, "tolerance": 1e-7}),
        );
        assert_eq!(with, without, "{name}");
        assert!(
            with.contains("Rod: ") && with.contains("segments"),
            "{with}"
        );
        assert!(!dir.join(name).exists(), "{name}");
    }
}

/// The propeller, written alone (`bodies`), with a plate 1 mm thick far
/// below it that makes the automatic tolerance `k` times the propeller's own
/// (0.82 mm): a session, and that automatic tolerance.
fn propeller_over_a_plate(dir: &Path, k: f64) -> (Session, f64) {
    let mut s = propeller(dir);
    let automatic = over_a_plate(&mut s, "Propeller", k, 20_000.0);
    (s, automatic)
}

/// Adds to the design of the body `name` alone a plate 1 mm thick, `depth`
/// below the origin, that makes the automatic tolerance `k` times the
/// body's own: that automatic tolerance.
fn over_a_plate(s: &mut Session, name: &str, k: f64, depth: f64) -> f64 {
    let alone = run(
        s,
        "file.export",
        json!({"path": "alone.glb", "angle": 0, "bodies": [name]}),
    )["tolerance"]
        .as_f64()
        .unwrap();
    // The area is the square of a thousand tolerances; the plate's (two
    // faces of side l and four of 1 by l) makes it k² times as large.
    let more = (k * k - 1.0) * (alone * 1e3) * (alone * 1e3);
    let side = ((16.0 + 8.0 * more).sqrt() - 4.0) / 4.0;
    run(
        s,
        "feature.block",
        json!({"name": "Plate", "size": [side, side, 1],
               "position": [-side / 2.0, -side / 2.0, -depth]}),
    );
    let automatic = run(
        s,
        "file.export",
        json!({"path": "automatic.glb", "angle": 0, "bodies": [name]}),
    )["tolerance"]
        .as_f64()
        .unwrap();
    assert!((automatic / alone - k).abs() < 1e-6, "{automatic} {alone}");
    automatic
}

/// STL and 3MF at normal hold a print's finer chord (the automatic tolerance
/// over 16 here, above 0.1 mm), and try in turn that chord with the angle
/// held, the automatic tolerance with it held, that chord with the angle a
/// wish and the automatic tolerance with it a wish.
///
/// With the automatic tolerance twelve and sixteen times the propeller's own
/// the print's chord is 0.62 and 0.82 mm, and the propeller holds the angle
/// there (until 2026-12-01 it refused it there: with twelve at the chord and
/// at the automatic tolerance, the third try, with sixteen at the chord
/// alone, the second; the expectation changed, above): it is written at the
/// print's chord with the angle, without a word, byte for byte the export
/// of that tolerance with the angle (the first try).
///
/// The second try: the dome 128 times as large (128 by 1.28 mm) over a
/// plate that makes its automatic tolerance eleven times its own, 1.84 mm,
/// refuses the angle at the print's chord of 0.115 mm and holds it at the
/// automatic tolerance (measured on `check/tess-loop-place`, probe Check
/// 46778391293; the window is narrow: from 0.077 to 0.42 mm it refuses the
/// angle at some tolerances and holds it at others, and at 100 times its
/// size it holds it at every one): it is written at the automatic tolerance
/// with the angle, without a word, byte for byte the export of that
/// tolerance with the angle.
///
/// Where the print's chord is the automatic tolerance (a body under about
/// 100 mm across: the dome), a body that refuses the angle there is written
/// without it at that tolerance, byte for byte the export with `"angle": 0`.
/// The third try (the angle refused at the chord and at the automatic
/// tolerance, a mesh at the chord without it) has no body now, and the
/// fourth (the chord refused without the angle too) never had one (owed).
#[test]
fn a_print_keeps_its_finer_chord_with_the_angle_and_a_body_that_cannot_hold_it_is_written_without_it()
 {
    for k in [12.0, 16.0] {
        let dir = workdir("export-angle-wish", &format!("print-{k}"));
        let (mut s, automatic) = propeller_over_a_plate(&dir, k);
        let chord = automatic / 16.0;
        for name in ["propeller.stl", "propeller.3mf"] {
            let ((print, print_file), (held, held_file)) = wish_and_plain(
                &mut s,
                &dir,
                name,
                json!({"bodies": ["Propeller"]}),
                json!({"bodies": ["Propeller"], "tolerance": chord, "angle": 10}),
            );
            assert!(warnings(&print).is_empty(), "{name}: {print}");
            let tolerance = print["tolerance"].as_f64().unwrap();
            assert!(
                (tolerance - chord).abs() <= 1e-12 * chord,
                "{name}: {print}"
            );
            assert_eq!(print["angle"], 10.0, "{name}: {print}");
            assert_eq!(print["triangles"], held["triangles"], "{name}");
            assert!(print_file == held_file, "{name}: the files differ");
        }
    }

    let dir = workdir("export-angle-wish", "print-dome-128");
    let mut s = dome_at(&dir, 128.0);
    let automatic = over_a_plate(&mut s, "Dome", 11.0, 20_000.0 * 128.0);
    let chord = automatic / 16.0;
    assert!(chord > 0.1, "{chord}");
    // The chord refuses the angle: asked for it, the dome is written
    // without it.
    let at_the_chord = run(
        &mut s,
        "file.export",
        json!({"path": "chord.3mf", "bodies": ["Dome"], "tolerance": chord, "angle": 10}),
    );
    says_the_dome_lost_its_angle(&at_the_chord, "10");
    for name in ["dome.stl", "dome.3mf"] {
        let ((print, print_file), (held, held_file)) = wish_and_plain(
            &mut s,
            &dir,
            name,
            json!({"bodies": ["Dome"]}),
            json!({"bodies": ["Dome"], "tolerance": automatic, "angle": 10}),
        );
        assert!(warnings(&print).is_empty(), "{name}: {print}");
        assert!(warnings(&held).is_empty(), "{name}: {held}");
        assert_eq!(print["tolerance"], automatic, "{name}: {print}");
        assert_eq!(print["angle"], 10.0, "{name}: {print}");
        assert_eq!(print["triangles"], held["triangles"], "{name}");
        assert!(print_file == held_file, "{name}: the files differ");
    }

    let dir = workdir("export-angle-wish", "print-dome");
    let mut s = dome(&dir);
    for name in ["dome.stl", "dome.3mf"] {
        let ((wish, wish_file), (plain, plain_file)) =
            wish_and_plain(&mut s, &dir, name, json!({}), json!({"angle": 0}));
        says_the_dome_lost_its_angle(&wish, "10");
        assert_eq!(wish["tolerance"], DOME_TOLERANCE, "{name}: {wish}");
        assert_eq!(wish["tolerance"], plain["tolerance"], "{name}");
        assert_eq!(wish["triangles"], plain["triangles"], "{name}");
        assert!(wish_file == plain_file, "{name}: the files differ");
    }
}
