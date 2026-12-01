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
//! The design whose bodies refuse the angle is the published ship propeller,
//! `docs/examples/published/ship-propeller.3dcraft` (from johancoppens/3dcraft-examples at
//! 972be4092e7d, `examples/17-ship-propeller`, MIT; VisionCraft's test copy of it is the same file
//! with its picture): the tessellator refuses the angle on its blades' faces at the automatic
//! tolerance and at coarse (docs/design/tessellator.md, 2026-12-01). Should a rebuilt example or a
//! better tessellator hold the angle there, these tests need another such body.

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
use craft3d_testkit::readers::gltf::{GltfNode, read_glb};
use serde_json::{Value, json};
use std::path::{Path, PathBuf};

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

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

/// The answer says one thing: that the propeller's body (feature F33) is
/// meshed without the angle of `degrees`, and why (the tessellator's
/// refusal, which names the face).
fn says_the_propeller_lost_its_angle(out: &Value, degrees: &str) {
    let said = warnings(out);
    assert_eq!(said.len(), 1, "{out}");
    assert!(
        said[0].starts_with(&format!(
            "Propeller (F33): meshed without the angle criterion of {degrees}°, which could not be held on it at this tolerance (face "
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
fn the_propeller_is_written_without_the_angle_where_it_cannot_be_held_and_said_so() {
    let dir = workdir("export-angle-wish", "propeller");
    let mut s = propeller(&dir);
    // glTF at the default quality (normal: the automatic tolerance, 10°),
    // refused before.
    let ((wish, wish_file), (plain, plain_file)) = wish_and_plain(
        &mut s,
        &dir,
        "propeller.glb",
        json!({}),
        json!({"angle": 0}),
    );
    says_the_propeller_lost_its_angle(&wish, "10");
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
    assert_eq!(wish["closed"], 1, "{wish}");
    assert!(wish_file == plain_file, "the glTF files differ");
    let tolerance = wish["tolerance"].as_f64().unwrap();

    // STL at quality coarse (twice the tolerance, 20°; not held to a
    // print's finer chord), refused before.
    let ((wish, wish_file), (plain, plain_file)) = wish_and_plain(
        &mut s,
        &dir,
        "propeller.stl",
        json!({"quality": "coarse"}),
        json!({"quality": "coarse", "angle": 0}),
    );
    says_the_propeller_lost_its_angle(&wish, "20");
    assert_eq!(wish["tolerance"], plain["tolerance"]);
    assert!(
        (wish["tolerance"].as_f64().unwrap() - 2.0 * tolerance).abs() <= 1e-12 * tolerance,
        "{wish}"
    );
    assert!(wish_file == plain_file, "the STL files differ");

    // A tolerance and an angle given, in 3MF and OBJ: the file of the
    // tolerance alone, which has no angle.
    for name in ["propeller.3mf", "propeller.obj"] {
        let ((wish, wish_file), (plain, plain_file)) = wish_and_plain(
            &mut s,
            &dir,
            name,
            json!({"tolerance": tolerance, "angle": 10}),
            json!({"tolerance": tolerance}),
        );
        says_the_propeller_lost_its_angle(&wish, "10");
        assert_eq!(wish["triangles"], plain["triangles"], "{name}");
        assert!(wish_file == plain_file, "{name}: the files differ");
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
    let mut s = propeller(&dir);
    // The hub (hidden, so named) and the propeller, in history order.
    let both = run(
        &mut s,
        "file.export",
        json!({"path": "both.glb", "bodies": ["Propeller", "Hub"]}),
    );
    says_the_propeller_lost_its_angle(&both, "10");
    let file = read_glb(&read(&dir, "both.glb")).unwrap();
    let names: Vec<&str> = file.nodes.iter().map(|n| n.name.as_str()).collect();
    assert_eq!(names, ["Hub", "Propeller"]);
    // The hub with the angle: as its export alone, and not as without it.
    let hub = run(
        &mut s,
        "file.export",
        json!({"path": "hub.glb", "bodies": ["Hub"]}),
    );
    assert!(warnings(&hub).is_empty(), "{hub}");
    let hub_plain = run(
        &mut s,
        "file.export",
        json!({"path": "hub-plain.glb", "bodies": ["Hub"], "angle": 0}),
    );
    assert_eq!(hub["tolerance"], both["tolerance"]);
    assert_eq!(hub_plain["tolerance"], both["tolerance"]);
    let alone = read_glb(&read(&dir, "hub.glb")).unwrap();
    let plain = read_glb(&read(&dir, "hub-plain.glb")).unwrap();
    assert_eq!(triangles(&file.nodes[0]), triangles(&alone.nodes[0]));
    assert_ne!(triangles(&file.nodes[0]), triangles(&plain.nodes[0]));
    assert!(
        hub["triangles"].as_u64().unwrap() > hub_plain["triangles"].as_u64().unwrap(),
        "{hub} {hub_plain}"
    );
    // The propeller without it: as its export alone without the angle.
    run(
        &mut s,
        "file.export",
        json!({"path": "propeller-plain.glb", "bodies": ["Propeller"], "angle": 0}),
    );
    let propeller = read_glb(&read(&dir, "propeller-plain.glb")).unwrap();
    assert_eq!(triangles(&file.nodes[1]), triangles(&propeller.nodes[0]));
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
    let alone = run(
        &mut s,
        "file.export",
        json!({"path": "alone.glb", "angle": 0, "bodies": ["Propeller"]}),
    )["tolerance"]
        .as_f64()
        .unwrap();
    // The area is the square of a thousand tolerances; the plate's (two
    // faces of side l and four of 1 by l) makes it k² times as large.
    let more = (k * k - 1.0) * (alone * 1e3) * (alone * 1e3);
    let side = ((16.0 + 8.0 * more).sqrt() - 4.0) / 4.0;
    run(
        &mut s,
        "feature.block",
        json!({"name": "Plate", "size": [side, side, 1],
               "position": [-side / 2.0, -side / 2.0, -20000]}),
    );
    let automatic = run(
        &mut s,
        "file.export",
        json!({"path": "automatic.glb", "angle": 0, "bodies": ["Propeller"]}),
    )["tolerance"]
        .as_f64()
        .unwrap();
    assert!((automatic / alone - k).abs() < 1e-6, "{automatic} {alone}");
    (s, automatic)
}

/// STL and 3MF at normal hold a print's finer chord (the automatic tolerance
/// over 16 here, above 0.1 mm), and try in turn that chord with the angle
/// held, the automatic tolerance with it held, that chord with the angle a
/// wish and the automatic tolerance with it a wish.
///
/// With the automatic tolerance twelve times the propeller's own the print's
/// chord is 0.62 mm and the automatic tolerance 9.9 mm, and the propeller
/// refuses the angle at both: it keeps the print's chord without the angle,
/// the file of the same export with `"angle": 0`, and not the automatic
/// tolerance's (the third try).
///
/// With it sixteen times as large the propeller refuses the angle at the
/// print's chord (0.82 mm) and holds it at the automatic tolerance (13.2
/// mm): it is written there with the angle, without a word, byte for byte
/// the file of that tolerance with the angle, as before 2026-12-01 (the
/// second try comes before the third).
#[test]
fn a_print_keeps_its_finer_chord_for_a_body_meshed_without_the_angle() {
    let dir = workdir("export-angle-wish", "print-12");
    let (mut s, automatic) = propeller_over_a_plate(&dir, 12.0);
    let chord = automatic / 16.0;
    for name in ["propeller.stl", "propeller.3mf"] {
        let ((wish, wish_file), (plain, plain_file)) = wish_and_plain(
            &mut s,
            &dir,
            name,
            json!({"bodies": ["Propeller"]}),
            json!({"bodies": ["Propeller"], "angle": 0}),
        );
        says_the_propeller_lost_its_angle(&wish, "10");
        let tolerance = wish["tolerance"].as_f64().unwrap();
        assert!((tolerance - chord).abs() <= 1e-12 * chord, "{name}: {wish}");
        assert_eq!(wish["tolerance"], plain["tolerance"], "{name}");
        assert_eq!(wish["triangles"], plain["triangles"], "{name}");
        assert!(wish_file == plain_file, "{name}: the files differ");
    }

    let dir = workdir("export-angle-wish", "print-16");
    let (mut s, automatic) = propeller_over_a_plate(&dir, 16.0);
    for name in ["propeller.stl", "propeller.3mf"] {
        let ((print, print_file), (held, held_file)) = wish_and_plain(
            &mut s,
            &dir,
            name,
            json!({"bodies": ["Propeller"]}),
            json!({"bodies": ["Propeller"], "tolerance": automatic, "angle": 10}),
        );
        assert!(warnings(&print).is_empty(), "{name}: {print}");
        assert!(warnings(&held).is_empty(), "{name}: {held}");
        assert_eq!(print["tolerance"], automatic, "{name}: {print}");
        assert_eq!(print["angle"], 10.0, "{name}: {print}");
        assert_eq!(print["triangles"], held["triangles"], "{name}");
        assert!(print_file == held_file, "{name}: the files differ");
    }
}
