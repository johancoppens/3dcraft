//! The tessellator places each point of a face's loops on its own sheet
//! of the face's surface (`docs/design/tessellator.md` › *A loop's points
//! on their own sheet*, 2026-12-01). The published ship propeller
//! (`docs/examples/published/ship-propeller.3dcraft`) was refused with the
//! angle criterion at its automatic tolerance and at coarse: near the tip
//! of each blade the search over the whole surface placed two points of
//! the blade's leading edge across the blade's nose, about a millimetre
//! off, and no triangle on their chords faced the way the surface does.
//! Those points are now carried along the loop from their neighbours, and
//! the propeller meshes.
//!
//! Oracles, none of them the code that places the points: the mesh of the
//! propeller's body is closed; every triangle's middle and the middles of
//! its sides lie within the chordal tolerance of their face's surface, and
//! every triangle faces the way its face does, measured against each
//! spline surface by a search of this file's own: a corner of a triangle
//! lies on the surface, and its foot is the walk from the nearest of 256 by
//! 256 samples of the whole surface that ends on it (or the nearest of the
//! walks from 64 of them); a point between the corners is walked to from
//! their feet. And `file.export` writes the body at both qualities with
//! the angle held.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;

use common::plain::run;
use common::{session_in, workdir};
use craft3d_engine::Session;
use craft3d_geom::Surface;
use craft3d_math::Vec3;
use craft3d_tess::{Mesh, TessParams};
use craft3d_topo::Body;
use serde_json::{Value, json};
use std::collections::{BTreeMap, BTreeSet};
use std::path::PathBuf;
use std::sync::Arc;

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

const PROPELLER: &str = "docs/examples/published/ship-propeller.3dcraft";

/// Held by each test of this file, so that one reads the process's count of
/// points carried (`craft3d_tess::loop_placing`) while no other meshes.
static ONE_AT_A_TIME: std::sync::Mutex<()> = std::sync::Mutex::new(());

/// The body of the propeller's feature named `name`.
fn body_named(name: &str) -> Arc<Body> {
    let doc = craft3d_format::from_bytes(&std::fs::read(root().join(PROPELLER)).unwrap()).unwrap();
    let regen = craft3d_regen::regenerate(&doc);
    let found = regen
        .bodies()
        .find(|(id, _)| doc.feature(*id).is_some_and(|f| f.name == name));
    found.map(|(_, body)| body.clone()).unwrap()
}

/// The body of the feature named Propeller.
fn propeller() -> Arc<Body> {
    body_named("Propeller")
}

fn cell_of(p: Vec3, cell: f64) -> [i64; 3] {
    [
        (p.x / cell).floor() as i64,
        (p.y / cell).floor() as i64,
        (p.z / cell).floor() as i64,
    ]
}

/// The nearest point of a spline surface to a point: walks from the
/// nearest of a grid of samples of the whole surface, kept in cells of
/// space as large as the samples are apart at most.
struct Feet<'a> {
    surface: &'a Surface,
    samples: Vec<((f64, f64), Vec3)>,
    cell: f64,
    cells: BTreeMap<[i64; 3], Vec<usize>>,
}

impl<'a> Feet<'a> {
    fn new(surface: &'a Surface) -> Self {
        const N: usize = 256;
        let ((u0, u1), (v0, v1)) = surface.domain();
        let mut samples = Vec::with_capacity((N + 1) * (N + 1));
        for i in 0..=N {
            for j in 0..=N {
                let u = u0 + (u1 - u0) * i as f64 / N as f64;
                let v = v0 + (v1 - v0) * j as f64 / N as f64;
                samples.push(((u, v), surface.eval(u, v)));
            }
        }
        let at = |i: usize, j: usize| samples[i * (N + 1) + j].1;
        let mut cell = 0.0_f64;
        for i in 0..=N {
            for j in 0..=N {
                if i < N {
                    cell = cell.max(at(i, j).distance(at(i + 1, j)));
                }
                if j < N {
                    cell = cell.max(at(i, j).distance(at(i, j + 1)));
                }
            }
        }
        assert!(cell > 0.0 && cell.is_finite());
        let mut cells: BTreeMap<[i64; 3], Vec<usize>> = BTreeMap::new();
        for (k, (_, p)) in samples.iter().enumerate() {
            cells.entry(cell_of(*p, cell)).or_default().push(k);
        }
        Feet {
            surface,
            samples,
            cell,
            cells,
        }
    }

    /// The foot of a point of the mesh's corners, which lie on the
    /// surface (an edge's points to its tolerance): the walk from the
    /// nearest sample that ends on the point, or else the nearest of the
    /// walks from the 64 nearest samples.
    fn corner(&self, p: Vec3, on: f64) -> (f64, f64) {
        let [x, y, z] = cell_of(p, self.cell);
        let mut near: Vec<(f64, usize)> = Vec::new();
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(ks) = self.cells.get(&[x + dx, y + dy, z + dz]) {
                        near.extend(ks.iter().map(|&k| (self.samples[k].1.distance(p), k)));
                    }
                }
            }
        }
        if near.is_empty() {
            near = self
                .samples
                .iter()
                .enumerate()
                .map(|(k, s)| (s.1.distance(p), k))
                .collect();
        }
        near.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut best = (f64::INFINITY, self.samples[near[0].1].0);
        for &(_, k) in near.iter().take(64) {
            if let Ok((u, v)) = self.surface.project_from(p, self.samples[k].0) {
                let d = self.surface.eval(u, v).distance(p);
                if d < best.0 {
                    best = (d, (u, v));
                }
                if d <= on {
                    break;
                }
            }
        }
        best.1
    }

    /// The foot of a point of a triangle: the nearest of the walks from
    /// the feet of its corners, the first that ends within `near` of it
    /// taken at once (nearer than another sheet of the surface lies).
    fn between(&self, p: Vec3, corners: &[(f64, f64)], near: f64) -> ((f64, f64), f64) {
        let mut best = ((0.0, 0.0), f64::INFINITY);
        for &start in corners {
            if let Ok((u, v)) = self.surface.project_from(p, start) {
                let d = self.surface.eval(u, v).distance(p);
                if d < best.1 {
                    best = ((u, v), d);
                }
                if d <= near {
                    break;
                }
            }
        }
        best
    }
}

/// The mesh is closed, and every triangle lies within `tolerance` of its
/// face's surface (its middle and its sides' middles) and faces the way
/// its face does (at its middle's foot).
fn holds(body: &Body, mesh: &Mesh, tolerance: f64, what: &str) {
    let welded = mesh.weld().unwrap();
    assert!(welded.is_closed(), "{what}: the mesh is not closed");
    assert_eq!(welded.triangles.len(), mesh.triangles.len(), "{what}");
    let feet: Vec<Option<Feet>> = body
        .faces
        .iter()
        .map(|face| {
            matches!(face.surface, Surface::Bezier(_) | Surface::Nurbs(_))
                .then(|| Feet::new(&face.surface))
        })
        .collect();
    let mut most = 0.0_f64;
    // The feet of the corners, once each, and the sides looked at.
    let mut corners: Vec<Option<(f64, f64)>> = vec![None; mesh.positions.len()];
    let mut sides: BTreeSet<(u32, u32)> = BTreeSet::new();
    for (t, &f) in mesh.face_ids.iter().enumerate() {
        let face = &body.faces[f as usize];
        let tri = mesh.triangles[t];
        let [a, b, c] = mesh.corners(t).unwrap();
        // The blade's nose sets its two sides about 0.9 mm apart: a foot a
        // quarter of the tolerance away (0.41 mm at coarse) is on the
        // point's own side.
        let foot = |p: Vec3, starts: &[(f64, f64)]| match &feet[f as usize] {
            Some(feet) => feet.between(p, starts, 0.25 * tolerance),
            None => {
                let (u, v) = face.surface.project(p).unwrap();
                ((u, v), face.surface.eval(u, v).distance(p))
            }
        };
        let starts: Vec<(f64, f64)> = match &feet[f as usize] {
            Some(feet) => tri
                .iter()
                .map(|&i| {
                    *corners[i as usize].get_or_insert_with(|| {
                        feet.corner(mesh.positions[i as usize], 1e-9 * tolerance)
                    })
                })
                .collect(),
            None => Vec::new(),
        };
        for (name, (i, j), p) in [
            ("side ab", (tri[0], tri[1]), a.lerp(b, 0.5)),
            ("side bc", (tri[1], tri[2]), b.lerp(c, 0.5)),
            ("side ca", (tri[2], tri[0]), c.lerp(a, 0.5)),
        ] {
            // (A side two triangles share once.)
            if !sides.insert((i.min(j), i.max(j))) {
                continue;
            }
            let off = foot(p, &starts).1;
            most = most.max(off);
            assert!(
                off <= tolerance * (1.0 + 1e-9),
                "{what}: {name} of triangle {t} (face {f}) is {off:e} from its surface"
            );
        }
        let ((u, v), off) = foot((a + b + c) * (1.0 / 3.0), &starts);
        most = most.max(off);
        assert!(
            off <= tolerance * (1.0 + 1e-9),
            "{what}: the middle of triangle {t} (face {f}) is {off:e} from its surface"
        );
        // Facing: against the surface's normal at the foot of its middle,
        // or, where the surface turns round within the triangle (across a
        // blade's nose, closer than the tolerance), at the mean of its
        // corners' parameters, as the tessellator holds it.
        let sign = if face.reversed { -1.0 } else { 1.0 };
        let facing = (b - a).cross(c - a);
        let at_middle = face
            .surface
            .normal(u, v)
            .map(|n| facing.dot(n) * sign > 0.0);
        let at_mean = (starts.len() == 3).then(|| {
            let (mu, mv) = starts
                .iter()
                .fold((0.0, 0.0), |(x, y), &(su, sv)| (x + su / 3.0, y + sv / 3.0));
            face.surface
                .normal(mu, mv)
                .is_some_and(|n| facing.dot(n) * sign > 0.0)
        });
        assert!(
            at_middle == Some(true) || at_mean == Some(true),
            "{what}: triangle {t} (face {f}) faces away from its surface"
        );
    }
    println!(
        "{what}: {} triangles, closed, at most {:.3} of the tolerance off",
        mesh.triangles.len(),
        most / tolerance
    );
}

#[test]
fn the_ship_propeller_meshes_with_the_angle_at_normal_and_at_coarse() {
    let _alone = ONE_AT_A_TIME
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let dir = workdir("tess-loop-place", "propeller");
    std::fs::copy(root().join(PROPELLER), dir.join("ship-propeller.3dcraft")).unwrap();
    let mut s = session_in(&dir);
    run(
        &mut s,
        "file.open",
        json!({"path": "ship-propeller.3dcraft"}),
    );
    let body = propeller();
    for (quality, degrees) in [("normal", 10.0), ("coarse", 20.0)] {
        // Refused before at both ("face 0 cannot be tessellated: the
        // surface turns away from the chords of edge 2 ...").
        let out = run(
            &mut s,
            "file.export",
            json!({"path": format!("propeller-{quality}.obj"), "quality": quality}),
        );
        assert_eq!(out["angle"].as_f64(), Some(degrees), "{out}");
        let said = out.get("warnings").cloned().unwrap_or(Value::Null);
        assert!(!said.to_string().contains("angle"), "{out}");
        let tolerance = out["tolerance"].as_f64().unwrap();
        let params = TessParams {
            chordal_tolerance: tolerance,
            max_angle: Some(f64::to_radians(degrees)),
            ..TessParams::default()
        };
        let before = craft3d_tess::loop_placing();
        let mesh = craft3d_tess::tessellate_body(&body, &params).unwrap();
        let after = craft3d_tess::loop_placing();
        // Points of the loops were carried along them (the tests of this
        // file run one at a time: nothing else meshes meanwhile).
        assert!(after.carried > before.carried, "{before:?} {after:?}");
        holds(
            &body,
            &mesh,
            tolerance,
            &format!("the propeller at {quality} ({tolerance} mm, {degrees}°)"),
        );
    }
}

/// The cuts for triangles that face away from the surface are bounded
/// (`docs/design/tessellator.md` › *Facing cuts that run away*). With the
/// blades' edges placed right, the warped plane of a blade face near its
/// tip ran on: the hidden One blade at 1.65 mm and 20° made 1,091,490
/// triangles (606,996 of the refinement's cuts for facing), the propeller
/// 2,455,478 at 2 mm and 20°, and more than the budget of 4 M at 1 mm and
/// 10°; main refused all four. Now the face is left to the plane of the
/// scales past the bound, and each meshes closed within a few times its
/// neighbours' counts (9,678, 7,030, 33,864 and 106,372 measured).
#[test]
fn facing_cuts_do_not_run_away_on_the_propeller_s_blades() {
    let _alone = ONE_AT_A_TIME
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let blade = body_named("One blade");
    let propeller = propeller();
    for (what, body, tolerance, degrees, most) in [
        ("the One blade", &blade, 1.65, 20.0, 30_000),
        ("the One blade", &blade, 2.6, 20.0, 30_000),
        ("the propeller", &propeller, 2.0, 20.0, 100_000),
        ("the propeller", &propeller, 1.0, 10.0, 300_000),
    ] {
        let params = TessParams {
            chordal_tolerance: tolerance,
            max_angle: Some(f64::to_radians(degrees)),
            max_triangles: Some(4_000_000),
            ..TessParams::default()
        };
        let mesh = craft3d_tess::tessellate_body(body, &params)
            .unwrap_or_else(|e| panic!("{what} at {tolerance} mm, {degrees}°: {e}"));
        println!(
            "{what} at {tolerance} mm, {degrees}°: {} triangles",
            mesh.triangles.len()
        );
        assert!(
            mesh.triangles.len() <= most,
            "{what} at {tolerance} mm, {degrees}°: {} triangles",
            mesh.triangles.len()
        );
        assert!(mesh.weld().unwrap().is_closed(), "{what}");
        // Within the tolerance of its surfaces and facing them, by this
        // file's own search (the One blade's mesh comes from the plane of
        // the scales past the bound).
        if mesh.triangles.len() <= 50_000 {
            holds(
                body,
                &mesh,
                tolerance,
                &format!("{what} at {tolerance} mm, {degrees}°"),
            );
        }
    }
}

/// The automatic tolerance of the propeller's document as `file.export`
/// works it out (a thousandth of the side of a square with its bodies'
/// area) and its body named Propeller.
fn propeller_and_its_tolerance() -> (Arc<Body>, f64) {
    let doc = craft3d_format::from_bytes(&std::fs::read(root().join(PROPELLER)).unwrap()).unwrap();
    let regen = craft3d_regen::regenerate(&doc);
    let area: f64 = regen
        .bodies()
        .filter_map(|(_, b)| craft3d_topo::mass_properties(b).ok())
        .map(|m| m.area)
        .filter(|a| a.is_finite())
        .sum();
    let body = regen
        .bodies()
        .find(|(id, _)| doc.feature(*id).is_some_and(|f| f.name == "Propeller"))
        .map(|(_, body)| body.clone())
        .unwrap();
    (body, area.sqrt() * 1e-3)
}

/// Under a bound on the work (`craft3d_geom::allowance::within`, as the
/// self-check of an import or a feature) the loops are placed as before
/// 2026-12-01: the propeller's mesh without the angle at its automatic
/// tolerance is 31,948 triangles, as main made it (measured, probe Check
/// 46766869528), with no point carried; free, its two misplaced points per
/// blade are carried and it is 32,132. The meshes kept for later
/// (`remembered`) keep the two apart, whichever is made first.
#[test]
fn under_a_bound_the_loops_are_placed_as_before_and_kept_apart() {
    let _alone = ONE_AT_A_TIME
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let (body, tolerance) = propeller_and_its_tolerance();
    let params = TessParams {
        chordal_tolerance: tolerance,
        ..TessParams::default()
    };
    let free = || {
        let before = craft3d_tess::loop_placing();
        let mesh = craft3d_tess::tessellate_body(&body, &params).unwrap();
        let carried = craft3d_tess::loop_placing().carried - before.carried;
        (mesh, carried)
    };
    let bounded = || {
        let before = craft3d_tess::loop_placing();
        let mesh = craft3d_geom::allowance::within(craft3d_tess::SELF_CHECK_WORK, || {
            craft3d_tess::tessellate_body(&body, &params)
        })
        .unwrap();
        let carried = craft3d_tess::loop_placing().carried - before.carried;
        (mesh, carried)
    };
    craft3d_tess::forget_kept_meshes();
    let (free_first, carried) = free();
    assert!(carried > 0, "{carried}");
    assert_eq!(free_first.triangles.len(), 32_132);
    let (bounded_second, carried) = bounded();
    assert_eq!(carried, 0);
    assert_eq!(bounded_second.triangles.len(), 31_948);
    craft3d_tess::forget_kept_meshes();
    let (bounded_first, _) = bounded();
    let (free_second, _) = free();
    assert!(bounded_first == bounded_second, "the bounded meshes differ");
    assert!(free_first == free_second, "the free meshes differ");
    assert!(free_first != bounded_first);
}

/// The band between two spirals of `spiral_and_thread_faces.rs` (five and
/// a half turns, `k` times the size there), extruded, in a session.
fn spiral_band(s: &mut Session, k: f64) {
    let (a, w, c, h) = (3.0 * k, 0.15 * k, 0.5 * k, 3.3 * k);
    run(
        s,
        "sketch.create",
        json!({"plane": "xy", "offset": format!("{} mm", 2.0 * k), "name": "Coil"}),
    );
    for inner in [a, a + w] {
        let r = format!("({inner} mm + {c} mm * t / (2 * pi))");
        run(
            s,
            "sketch.curve",
            json!({"sketch": "Coil", "x": format!("{r} * cos(t)"), "y": format!("{r} * sin(t)"),
                   "t": ["0", "11 * pi"]}),
        );
    }
    run(
        s,
        "sketch.line",
        json!({"sketch": "Coil", "from": "e1", "to": "e4"}),
    );
    run(
        s,
        "sketch.line",
        json!({"sketch": "Coil", "from": "e2", "to": "e5"}),
    );
    run(
        s,
        "feature.extrude",
        json!({"sketch": "Coil", "distance": format!("{h} mm"), "name": "Band"}),
    );
}

/// A loop that jumps across its surface as the search placed it is walked
/// whatever the body's tolerances, as before 2026-12-01 (the review of
/// 2026-12-02): the band between two spirals, whose loops jump, with every
/// edge given a tolerance of its own (500 and 1,000 times the linear
/// tolerance at 1e-3, 500 at 1), meshes bit for bit as the exact band,
/// free and under the self-check's bound. (Refused before the fix: "its
/// boundary … jumps across the surface", and under the bound out of work.)
#[test]
fn a_loose_band_whose_loops_jump_meshes_as_the_exact_band() {
    let _alone = ONE_AT_A_TIME
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    for (k, loose) in [(1e-3, vec![5e-4, 1e-3]), (1.0, vec![0.5])] {
        let dir = workdir("tess-loop-place", &format!("band-{k:e}"));
        let mut s = session_in(&dir);
        run(
            &mut s,
            "file.new",
            json!({"units": "mm", "tolerance": 1e-6 * f64::max(k, 1.0)}),
        );
        spiral_band(&mut s, k);
        let doc = craft3d_format::from_bytes(&s.document_bytes().unwrap()).unwrap();
        let regen = craft3d_regen::regenerate(&doc);
        let band: Body = regen
            .bodies()
            .find(|(id, _)| doc.feature(*id).is_some_and(|f| f.name == "Band"))
            .map(|(_, b)| Body::clone(b))
            .unwrap();
        let area = craft3d_topo::mass_properties(&band).unwrap().area;
        let automatic = area.sqrt() * 1e-3;
        for angle in [None, Some(10.0)] {
            let params = TessParams {
                chordal_tolerance: automatic,
                max_angle: angle.map(f64::to_radians),
                ..TessParams::default()
            };
            let mesh = |body: &Body, bound: bool| {
                craft3d_tess::forget_kept_meshes();
                let made = if bound {
                    craft3d_geom::allowance::within(craft3d_tess::SELF_CHECK_WORK, || {
                        craft3d_tess::tessellate_body(body, &params)
                    })
                } else {
                    craft3d_tess::tessellate_body(body, &params)
                };
                made.unwrap_or_else(|e| panic!("the band at {k}, {angle:?}, bound {bound}: {e}"))
            };
            let exact = mesh(&band, false);
            assert!(mesh(&band, true) == exact, "{k} {angle:?}: bounded");
            for &t in &loose {
                let mut body = band.clone();
                for e in 0..body.edges.len() {
                    body.set_edge_tolerance(craft3d_topo::EdgeId(e as u32), t)
                        .unwrap();
                }
                for bound in [false, true] {
                    assert!(
                        mesh(&body, bound) == exact,
                        "the band at {k}, its edges at {t}, {angle:?}, bound {bound}"
                    );
                }
            }
        }
    }
}
