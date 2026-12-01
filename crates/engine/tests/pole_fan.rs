//! Domes closed across a seam in a tip, as a STEP file holds them (no
//! command builds one), through the commands: read by `file.import`,
//! measured, and written by `file.export` to STL and OBJ, the files read
//! back here by their coordinates as another program reads them. Until
//! 2026-11-15 such a dome's STL could be a mesh that is no manifold,
//! written without a word (docs/design/tessellator.md › *Sideways at a
//! seam*); every file is now the closed surface of a solid.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;

use common::{session_in, workdir};
use craft3d_geom::{Curve3, NurbsCurve, NurbsSurface, Plane, Surface};
use craft3d_io::{StepBody, StepOptions, export_step};
use craft3d_math::{Frame, Vec3};
use craft3d_topo::{Body, BodyKind, Coedge};
use serde_json::json;
use std::collections::BTreeMap;
use std::f64::consts::{FRAC_1_SQRT_2, PI};

/// A dome over the ellipse with the half axes `a` and `b`, closed across
/// a seam (on `+x`, or `−x` with `flip`) in a tip `length` over `foot`,
/// on a flat base (as `crates/kernel/tests/pole_fan.rs` builds it).
fn seamed_dome(frame: &Frame, (a, b): (f64, f64), flip: bool, foot: [f64; 2], length: f64) -> Body {
    let s = if flip { -1.0 } else { 1.0 };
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
        let low = frame.point(s * a * x, s * b * y, 0.0);
        net.extend([low, frame.point(s * a * x, s * b * y, length), top]);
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
    let (forward, backward) = (
        |edge| Coedge {
            edge,
            reversed: false,
        },
        |edge| Coedge {
            edge,
            reversed: true,
        },
    );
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

/// What keeps the triangles from being the closed surface of a solid,
/// their corners taken as the same point where they are the same bits:
/// a triangle with two corners at one point (or, with `drop_lines`, none:
/// such triangles left out, as a reader's repair drops them), a side not
/// used once each way, a corner whose triangles make more than one fan.
fn not_closed(triangles: &[[[u32; 3]; 3]], drop_lines: bool) -> Option<String> {
    let mut index: BTreeMap<[u32; 3], u32> = BTreeMap::new();
    let mut corners = Vec::with_capacity(triangles.len());
    for t in triangles {
        let mut c = [0_u32; 3];
        for (slot, p) in c.iter_mut().zip(t) {
            let next = index.len() as u32;
            *slot = *index.entry(*p).or_insert(next);
        }
        if c[0] == c[1] || c[1] == c[2] || c[2] == c[0] {
            if drop_lines {
                continue;
            }
            return Some(format!("a triangle with two corners at one point: {t:?}"));
        }
        corners.push(c);
    }
    if corners.is_empty() {
        return Some("no triangle".to_string());
    }
    let mut sides: BTreeMap<(u32, u32), u32> = BTreeMap::new();
    let mut round: BTreeMap<u32, BTreeMap<u32, u32>> = BTreeMap::new();
    for &[a, b, c] in &corners {
        for (from, to, other) in [(a, b, c), (b, c, a), (c, a, b)] {
            *sides.entry((from, to)).or_insert(0) += 1;
            round.entry(from).or_default().insert(to, other);
        }
    }
    for (&(a, b), &n) in &sides {
        let back = sides.get(&(b, a)).copied().unwrap_or(0);
        if n != 1 || back != 1 {
            return Some(format!(
                "a side used {n} times one way and {back} the other"
            ));
        }
    }
    for next in round.values() {
        let Some((&start, _)) = next.iter().next() else {
            continue;
        };
        let (mut here, mut count) = (start, 0);
        loop {
            here = next[&here];
            count += 1;
            if here == start || count > next.len() {
                break;
            }
        }
        if count != next.len() {
            return Some("a corner whose triangles make more than one fan".to_string());
        }
    }
    None
}

/// A triangle's corners, each the bits of its single-precision
/// coordinates.
type Corners = [[u32; 3]; 3];

/// The triangles of a binary STL, by the bits of their corners.
fn stl_triangles(bytes: &[u8]) -> Vec<Corners> {
    let count = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
    assert_eq!(bytes.len(), 84 + 50 * count, "the STL's length");
    (0..count)
        .map(|t| {
            let at = 84 + 50 * t + 12;
            let corner = |i: usize| {
                let o = at + 12 * i;
                [0, 1, 2].map(|j| {
                    u32::from_le_bytes(bytes[o + 4 * j..o + 4 * j + 4].try_into().unwrap())
                })
            };
            [corner(0), corner(1), corner(2)]
        })
        .collect()
}

/// The triangles of an OBJ file, by the bits of their corners as written
/// (as `f32`, the precision the STL has, so both are read alike).
fn obj_triangles(text: &str) -> Vec<Corners> {
    let mut points: Vec<[u32; 3]> = Vec::new();
    let mut triangles = Vec::new();
    for line in text.lines() {
        let mut words = line.split_whitespace();
        match words.next() {
            Some("v") => {
                let p: Vec<f64> = words.take(3).map(|w| w.parse().unwrap()).collect();
                points.push([p[0], p[1], p[2]].map(|x| (x as f32).to_bits()));
            }
            Some("f") => {
                let c: Vec<usize> = words
                    .map(|w| w.split('/').next().unwrap().parse::<usize>().unwrap() - 1)
                    .collect();
                assert_eq!(c.len(), 3, "a face of {} corners", c.len());
                triangles.push([points[c[0]], points[c[1]], points[c[2]]]);
            }
            _ => {}
        }
    }
    triangles
}

/// The turned frame of the finding (`crates/kernel/tests/pole_measure.rs`).
fn turned() -> Frame {
    Frame::new(
        Vec3::new(3.0, -2.0, 5.0),
        Vec3::new(2.0, -3.0, 6.0),
        Vec3::new(1.0, 0.3, 0.0),
    )
    .unwrap()
}

/// A session with the dome written to a STEP file and read by
/// `file.import`, its import and its measure held to its closed form.
fn imported(
    dir: &std::path::Path,
    index: usize,
    (frame, (a, b), flip, x): (&Frame, (f64, f64), bool, f64),
    what: &str,
) -> craft3d_engine::Session {
    let body = seamed_dome(frame, (a, b), flip, [x * a, 0.0], 0.5);
    let (bytes, _) = export_step(&[StepBody::new("Dome", &body)], &StepOptions::default()).unwrap();
    let file = format!("dome-{index}.step");
    std::fs::write(dir.join(&file), bytes).unwrap();
    let mut s = session_in(dir);
    s.execute("file.new", &json!({"units": "mm"})).unwrap();
    let imported = s.execute("file.import", &json!({"path": file})).unwrap();
    assert_eq!(imported["bodies"][0]["status"], "ok", "{what}: {imported}");
    let measured = s.execute("document.measure", &json!({})).unwrap();
    let volume = 11.0 / 15.0 * PI * a * b * 0.5;
    let got = measured["volume"].as_f64().unwrap();
    assert!(
        (got - volume).abs() <= 1e-12 * volume,
        "{what}: {got} against {volume}"
    );
    s
}

/// The triangles `file.export` writes to `out` with `params`, read back,
/// and the export's own count of closed meshes; or its refusal.
fn exported(
    s: &mut craft3d_engine::Session,
    dir: &std::path::Path,
    out: &str,
    mut params: serde_json::Value,
) -> Result<(Vec<Corners>, serde_json::Value), String> {
    params["path"] = json!(out);
    let result = s
        .execute("file.export", &params)
        .map_err(|e| e.message().to_string())?;
    let bytes = std::fs::read(dir.join(out)).unwrap();
    let triangles = if out.ends_with(".stl") {
        stl_triangles(&bytes)
    } else {
        obj_triangles(std::str::from_utf8(&bytes).unwrap())
    };
    Ok((triangles, result["closed"].clone()))
}

#[test]
fn an_imported_dome_closed_across_a_seam_is_written_as_a_closed_surface() {
    // On 0.1.x (and until 2026-11-15) the first two in the turned frame
    // were written as no manifold at 0.002 and 0.02 (12,004 triangles with
    // sides used twice each way, 1,378 with one used four times), and
    // more of these with triangles that the file's single precision folds
    // to a line.
    let dir = workdir("pole-fan", "dome");
    let mut cases = Vec::new();
    for (frame_name, frame) in [("turned", turned()), ("world", Frame::WORLD)] {
        for (flip, x) in [
            (false, 0.9),
            (true, 0.9),
            (false, 0.5),
            (true, 0.99),
            (false, 0.0),
        ] {
            cases.push((frame_name, frame, (1.0, 0.01), flip, x));
        }
        cases.push((frame_name, frame, (0.3, 0.003), false, 0.0));
    }
    let mut faults = Vec::new();
    for (index, (frame_name, frame, dims, flip, x)) in cases.into_iter().enumerate() {
        let what = format!(
            "the dome {} x {} with its tip over {x} of its half axis, its seam on {}x, in {frame_name}",
            dims.0,
            dims.1,
            if flip { "-" } else { "+" }
        );
        let mut s = imported(&dir, index, (&frame, dims, flip, x), &what);
        // At a tolerance, without an angle: every export made. With the
        // qualities' angles, in the model's frame, refusals are counted:
        // the angle is a wish that so sharp a nose cannot always meet (in
        // a turned frame, see the test below).
        let mut exports = vec![
            (
                format!("dome-{index}-a.stl"),
                json!({"tolerance": 0.002}),
                true,
            ),
            (
                format!("dome-{index}-a.obj"),
                json!({"tolerance": 0.002}),
                true,
            ),
            (
                format!("dome-{index}-b.stl"),
                json!({"tolerance": 0.02}),
                true,
            ),
        ];
        if frame_name == "world" {
            exports.push((
                format!("dome-{index}-c.stl"),
                json!({"quality": "coarse"}),
                false,
            ));
            exports.push((
                format!("dome-{index}-d.stl"),
                json!({"quality": "normal"}),
                false,
            ));
        }
        let mut made = Vec::new();
        for (out, params, required) in exports {
            match exported(&mut s, &dir, &out, params.clone()) {
                Err(error) if required => {
                    faults.push(format!("{what}, {out} at {params}: refused: {error}"));
                }
                Err(error) => made.push(format!("{out} at {params}: refused ({error})")),
                Ok((triangles, closed)) => {
                    if let Some(fault) = not_closed(&triangles, false) {
                        faults.push(format!("{what}, {out} at {params}: {fault}"));
                    }
                    if closed != 1 {
                        faults.push(format!("{what}, {out} at {params}: closed {closed}"));
                    }
                    made.push(format!("{out} at {params}: {}", triangles.len()));
                }
            }
        }
        println!("{what}: {}", made.join(", "));
    }
    assert!(faults.is_empty(), "{faults:#?}");
}

#[test]
fn a_turned_dome_s_stl_with_the_angle_is_known_to_hold_triangles_of_no_area() {
    // KNOWN, owed (docs/design/tessellator.md › *Sideways at a seam*, on
    // 0.1.x as well): with the angles of the export's qualities, along a
    // nose far sharper than the tolerance, the angle asks for points about
    // 1e-7 from the seam: two places to the mesh (a closed manifold), one
    // to an STL file's single precision. Of the fifteen exports of the
    // five turned domes of the test above at `coarse`, `normal` and `fine`
    // (2026-11-15, a triangle with two corners at one point counted as a
    // fault): before, 14 so and 1 a closed surface; now 10 so, 1 a closed
    // surface and 4 refused ("the surface turns away from the chords …"),
    // each of the four one that folded before. This one at `normal`
    // (2026-11-15): 6 points fall on others, each the end of a side whose
    // two triangles become lines, 12 triangles of no area; with those left
    // out, as a reader's repair drops them, the file is a closed surface,
    // and the export counts it so and says why (`mergedPoints`,
    // `foldedTriangles`, a warning). On 0.1.x its file had 226 such
    // triangles and, with them left out, 16 sides not used once each way,
    // counted closed without a word. When this fails because the file has
    // no triangle of no area (or the export is refused with a reason), the
    // pin goes.
    let dir = workdir("pole-fan", "angle");
    let what = "the dome 1 x 0.01 with its tip over 0.9, its seam on -x, turned";
    let mut s = imported(&dir, 0, (&turned(), (1.0, 0.01), true, 0.9), what);
    let mut params = json!({"quality": "normal", "path": "dome.stl"});
    let result = s
        .execute("file.export", &params)
        .unwrap_or_else(|e| panic!("{what}: refused now, take the pin off: {}", e.message()));
    let triangles = stl_triangles(&std::fs::read(dir.join("dome.stl")).unwrap());
    let (as_written, repaired) = (not_closed(&triangles, false), not_closed(&triangles, true));
    println!(
        "{what}: {} triangles, {as_written:?}, {repaired:?}, {result}",
        triangles.len()
    );
    // The file as the test reads it (corners the same bits, the same point):
    // triangles of no area, and a closed surface without them.
    assert!(
        as_written
            .as_ref()
            .is_some_and(|fault| fault.contains("two corners at one point")),
        "{what}: no triangle of no area now, take the pin off: {as_written:?}"
    );
    assert_eq!(repaired, None, "{what}: {result}");
    // What the export says of it: closed, and what the file holds.
    assert_eq!(result["closed"], 1, "{result}");
    assert!(
        result["mergedPoints"].as_u64().is_some_and(|n| n > 0),
        "{result}"
    );
    assert!(
        result["foldedTriangles"].as_u64().is_some_and(|n| n > 0),
        "{result}"
    );
    let said = result["warnings"][0].as_str().unwrap_or_default();
    assert!(
        said.contains("single precision")
            && said.contains("is a closed surface with")
            && said.contains("triangles of no area"),
        "{result}"
    );
    // The same mesh written in full (ASCII STL): every point as it is,
    // the file a closed surface, counted so, nothing to say.
    params["path"] = json!("dome-ascii.stl");
    params["format"] = json!("stl-ascii");
    let result = s.execute("file.export", &params).unwrap();
    assert_eq!(result["closed"], 1, "{result}");
    assert!(result.get("warnings").is_none(), "{result}");
}

/// A triangle turned so that its least corner is first (its orientation
/// kept), each coordinate's zero of either sign taken as +0.
fn turned_first(t: Corners) -> Corners {
    let t = t.map(|c| c.map(|bits| if bits == 0x8000_0000 { 0 } else { bits }));
    let least = (0..3).min_by_key(|&k| t[k]).unwrap();
    [t[least], t[(least + 1) % 3], t[(least + 2) % 3]]
}

#[test]
fn a_dome_s_export_with_the_angle_in_a_turned_frame_is_written_without_it() {
    // The same dome with its seam on +x, at the `normal` quality: 0.1.x
    // wrote a file that folds in single precision; from 2026-11-15 it was
    // refused ("face 0 … turns away from the chords …": its mesh with the
    // angle had points within the rounding of their coordinates, and the
    // strict mesh could not be made; docs/design/tessellator.md ›
    // *Sideways at a seam*). Since 2026-12-01 the angle is a wish
    // (docs/file-formats.md › *Meshes*): the dome is written without it, at
    // the same tolerance, a closed surface in its file, and the one warning
    // names its body and why. Oracles: the file is the same export with
    // `"angle": 0`; its triangles are the tessellator's mesh of the dome
    // without the angle at the answer's tolerance (each held to the
    // tolerance and facing the surface by the tessellator's own measure);
    // the surface they make is closed as a reader welds it, and encloses
    // the closed form's volume to within the tolerance times the area.
    let dir = workdir("pole-fan", "wished");
    let what = "the dome 1 x 0.01 with its tip over 0.9, its seam on +x, turned";
    let (a, b) = (1.0, 0.01);
    let mut s = imported(&dir, 0, (&turned(), (a, b), false, 0.9), what);
    let inspected = s.execute("document.inspect", &json!({})).unwrap();
    let feature = &inspected["features"][0];
    let (name, id) = (
        feature["name"].as_str().unwrap(),
        feature["id"].as_str().unwrap(),
    );
    let result = s
        .execute(
            "file.export",
            &json!({"quality": "normal", "path": "dome.stl"}),
        )
        .unwrap_or_else(|e| panic!("{what}: refused: {}", e.message()));
    println!("{what}: {result}");
    // The one warning: the dome's body, meshed without the angle, and why.
    let said: Vec<&str> = result["warnings"]
        .as_array()
        .unwrap_or_else(|| panic!("{what}: no warning: {result}"))
        .iter()
        .map(|w| w.as_str().unwrap())
        .collect();
    assert_eq!(said.len(), 1, "{result}");
    assert!(
        said[0].starts_with(&format!(
            "{name} ({id}): meshed without the angle criterion of 10°, which could not be held on it at this tolerance (face 0"
        )) && said[0].contains("turns away from the chords"),
        "{result}"
    );
    assert!(result.get("mergedPoints").is_none(), "{result}");
    assert_eq!(result["angle"], 10.0, "{result}");
    assert_eq!(result["closed"], 1, "{result}");
    let bytes = std::fs::read(dir.join("dome.stl")).unwrap();
    let triangles = stl_triangles(&bytes);
    assert_eq!(not_closed(&triangles, false), None, "{what}: {result}");
    // The same export without the angle.
    let plain = s
        .execute(
            "file.export",
            &json!({"quality": "normal", "angle": 0, "path": "plain.stl"}),
        )
        .unwrap();
    assert_eq!(plain["tolerance"], result["tolerance"], "{plain}");
    assert!(plain.get("warnings").is_none(), "{plain}");
    assert!(
        bytes == std::fs::read(dir.join("plain.stl")).unwrap(),
        "{what}: not the file of the same export without the angle"
    );
    // The tessellator's mesh of the dome without the angle, as the
    // document holds the dome, and with the angle its refusal.
    let tolerance = result["tolerance"].as_f64().unwrap();
    let doc = craft3d_format::from_bytes(&s.document_bytes().unwrap()).unwrap();
    let regen = craft3d_regen::regenerate(&doc);
    let (_, body) = regen.bodies().next().unwrap();
    let params = craft3d_tess::TessParams {
        chordal_tolerance: tolerance,
        ..craft3d_tess::TessParams::default()
    };
    let with_angle = craft3d_tess::TessParams {
        max_angle: Some(10f64.to_radians()),
        ..params
    };
    assert!(
        craft3d_tess::tessellate_body(body, &with_angle).is_err(),
        "{what}: meshed with the angle now"
    );
    let mesh = craft3d_tess::tessellate_body(body, &params).unwrap();
    let mut expected: Vec<Corners> = Vec::new();
    for t in 0..mesh.triangles.len() {
        let corners = mesh.corners(t).unwrap();
        let bits = corners.map(|p| [p.x + 0.0, p.y + 0.0, p.z + 0.0].map(f64::to_bits));
        if bits[0] == bits[1] || bits[1] == bits[2] || bits[2] == bits[0] {
            continue;
        }
        expected.push(turned_first(
            corners.map(|p| [p.x as f32, p.y as f32, p.z as f32].map(f32::to_bits)),
        ));
    }
    expected.sort_unstable();
    let mut written: Vec<Corners> = triangles.iter().map(|&t| turned_first(t)).collect();
    written.sort_unstable();
    assert!(
        written == expected,
        "{what}: not the tessellator's mesh without the angle"
    );
    // Closed, facing out, and within the tolerance of the dome: its
    // volume, positive, within the tolerance times the area of the closed
    // form's.
    let point = |c: [u32; 3]| c.map(|bits| f64::from(f32::from_bits(bits)));
    let volume: f64 = triangles
        .iter()
        .map(|t| {
            let [p, q, r] = t.map(point);
            (p[0] * (q[1] * r[2] - q[2] * r[1]) - p[1] * (q[0] * r[2] - q[2] * r[0])
                + p[2] * (q[0] * r[1] - q[1] * r[0]))
                / 6.0
        })
        .sum();
    let measured = s.execute("document.measure", &json!({})).unwrap();
    let area = measured["area"].as_f64().unwrap();
    let exact = 11.0 / 15.0 * PI * a * b * 0.5;
    assert!(
        volume > 0.0 && (volume - exact).abs() <= tolerance * area,
        "{what}: volume {volume} against {exact}, tolerance {tolerance}, area {area}"
    );
}
