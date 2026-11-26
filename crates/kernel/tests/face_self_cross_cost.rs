//! What the face operations cost on bodies of some size, timed and
//! counted: run by hand, in release, on the commit before a change to
//! their checks and on the commit after
//! (`cargo test --release -p craft3d-kernel --test face_self_cross_cost --
//! --ignored --nocapture --test-threads=1`), and compared line by line.
//! Written for the look at the faces an operation changed against the
//! faces they do not border (2026-11-26, `docs/design/face-operations.md`
//! › *A face moved into a face it does not border*); it asks nothing that
//! the commit before does not have, so the same file runs on both.
//!
//! Each line: the operation, the least of three wall-clock times, the
//! work it counted against its bound (`craft3d_geom::allowance`: the same
//! on every machine) and what it gave (a digest of the body built, or
//! that it was refused).

// Test code: a failure in a helper is a failed test.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod boolean_common;
mod hunt_common;

use craft3d_geom::Surface;
use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::probe::Probe;
use craft3d_kernel::boolean::{BooleanOp, boolean};
use craft3d_kernel::extrude::extrude;
use craft3d_kernel::move_face::{Motion, move_faces};
use craft3d_kernel::offset_face::{FaceOffset, offset_faces};
use craft3d_kernel::primitives;
use craft3d_kernel::profile::{Curve2, SketchCurve, Spline2, detect_profiles};
use craft3d_kernel::shell::shell;
use craft3d_math::{Frame, Tolerance, Vec3};
use craft3d_topo::{Body, FaceId};
use hunt_common::{digest, tolerance};

/// The prism of closed outlines in the plane z = 0, `height` high.
fn prism(outlines: Vec<Curve2>, height: f64, tol: &Tolerance) -> Body {
    let curves: Vec<SketchCurve> = outlines
        .into_iter()
        .enumerate()
        .map(|(i, curve)| SketchCurve {
            id: i as u64 + 1,
            curve,
        })
        .collect();
    let profiles = detect_profiles(&curves, tol).unwrap();
    extrude(&profiles, &Frame::WORLD, 0.0, height, tol)
        .unwrap()
        .body
}

fn line(start: [f64; 2], end: [f64; 2]) -> Curve2 {
    Curve2::Line { start, end }
}

fn rectangle(wide: f64, deep: f64) -> Vec<Curve2> {
    vec![
        line([0.0, 0.0], [wide, 0.0]),
        line([wide, 0.0], [wide, deep]),
        line([wide, deep], [0.0, deep]),
        line([0.0, deep], [0.0, 0.0]),
    ]
}

/// A plate 5 high with `n` by `n` round holes of radius 1, 4 apart.
fn holed(n: usize, tol: &Tolerance) -> Body {
    let wide = 4.0 * n as f64 + 4.0;
    let mut outlines = rectangle(wide, wide);
    for i in 0..n {
        for j in 0..n {
            outlines.push(Curve2::Circle {
                center: [4.0 + 4.0 * i as f64, 4.0 + 4.0 * j as f64],
                radius: 1.0,
            });
        }
    }
    prism(outlines, 5.0, tol)
}

/// A clamped cubic of `spans` spans from (`x`, 5) to (`x`, 55) that bows
/// out by `bow` and whose control points wave by 0.4 from one to the next;
/// `back`: run from the far end.
fn wavy(x: f64, bow: f64, spans: usize, back: bool) -> Curve2 {
    let count = spans + 3;
    let mut control: Vec<[f64; 2]> = (0..count)
        .map(|i| {
            let along = i as f64 / (count - 1) as f64;
            let aside = if i == 0 || i == count - 1 {
                0.0
            } else {
                bow + if i % 2 == 0 { 0.4 } else { -0.4 }
            };
            [x + aside, 5.0 + 50.0 * along]
        })
        .collect();
    if back {
        control.reverse();
    }
    let mut knots = vec![0.0; 4];
    knots.extend((1..spans).map(|i| i as f64 / spans as f64));
    knots.extend([1.0; 4]);
    Curve2::Spline(Spline2 {
        degree: 3,
        knots,
        control,
    })
}

/// A plate 60 deep and 5 high with `slots` slots through it, each between
/// two wavy splines of `spans` spans, `pitch` from one slot to the next
/// (at 3.3 the web between two slots is 0.3 thick along its length).
fn webbed(slots: usize, spans: usize, pitch: f64, tol: &Tolerance) -> Body {
    let wide = pitch * slots as f64 + 20.0;
    let mut outlines = rectangle(wide, 60.0);
    for i in 0..slots {
        let x = 10.0 + pitch * (i as f64 + 0.5);
        outlines.push(wavy(x, 1.5, spans, false));
        outlines.push(wavy(x, -1.5, spans, true));
    }
    prism(outlines, 5.0, tol)
}

/// A plate 120 wide and 30 long whose top is 240 spline faces side by
/// side, each a cubic from 20 down by 0.75 to 1.125 and back.
fn dipped(tol: &Tolerance) -> Body {
    let (w, n) = (120.0, 240);
    let piece = w / n as f64;
    let mut outlines = vec![line([0.0, 0.0], [w, 0.0]), line([w, 0.0], [w, 20.0])];
    for i in 0..n {
        let (x0, x1) = (w - piece * i as f64, w - piece * (i + 1) as f64);
        let dip = 1.0 + 0.5 * ((i * 7) % 5) as f64 / 4.0;
        outlines.push(Curve2::Spline(Spline2 {
            degree: 3,
            knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            control: vec![
                [x0, 20.0],
                [x0 + (x1 - x0) / 3.0, 20.0 - dip],
                [x0 + 2.0 * (x1 - x0) / 3.0, 20.0 - dip],
                [x1, 20.0],
            ],
        }));
    }
    outlines.push(line([0.0, 20.0], [0.0, 0.0]));
    prism(outlines, 30.0, tol)
}

/// A block 40 x 30 x 20 with a dimple, a ring groove and a drilled hole
/// in its top and a rod standing on it: an analytic body with smooth faces
/// over its bottom.
fn hollowed(tol: &Tolerance) -> Body {
    let at = |x: f64, y: f64, z: f64| Frame::WORLD.at(Vec3::new(x, y, z)).unwrap();
    let less =
        |body: &Body, tool: &Body| boolean(body, tool, BooleanOp::Subtract, tol).unwrap().body;
    let block = primitives::block(&Frame::WORLD, 40.0, 30.0, 20.0).unwrap();
    let ball = primitives::sphere(&at(8.0, 8.0, 23.0), 6.0).unwrap();
    let ring = primitives::torus(&at(28.0, 18.0, 20.0), 6.0, 2.0).unwrap();
    let hole = primitives::cylinder(&at(10.0, 23.0, 12.0), 3.0, 20.0).unwrap();
    let rod = primitives::cylinder(&at(28.0, 18.0, 19.0), 2.0, 8.0).unwrap();
    let cut = less(&less(&less(&block, &ball), &ring), &hole);
    boolean(&cut, &rod, BooleanOp::Union, tol).unwrap().body
}

/// The flat face of `body` whose normal runs along `axis` (0, 1 or 2) at
/// the height `at` along it.
fn level(body: &Body, axis: usize, at: f64) -> FaceId {
    let part = |v: Vec3| [v.x, v.y, v.z][axis];
    let found: Vec<FaceId> = (0..body.faces.len() as u32)
        .map(FaceId)
        .filter(|f| match &body.face(*f).unwrap().surface {
            Surface::Plane(p) => {
                part(p.frame().z()).abs() > 0.99 && (part(p.frame().origin()) - at).abs() < 1e-6
            }
            _ => false,
        })
        .collect();
    assert_eq!(found.len(), 1, "one flat face at {at} along axis {axis}");
    found[0]
}

/// Times `work` three times and prints the least, with what it counted
/// and gave.
fn timed(what: &str, body: &Body, work: impl Fn() -> Result<Body, KernelError>) {
    let mut least = f64::INFINITY;
    let mut counted = 0;
    let mut gave = String::new();
    for _ in 0..3 {
        let clock = std::time::Instant::now();
        let (made, units) = craft3d_geom::allowance::measured(&work);
        least = least.min(clock.elapsed().as_secs_f64());
        counted = units;
        gave = match made {
            Ok(made) => format!("built {:016x}", digest(&made)),
            Err(error) => {
                let text = error.to_string();
                format!("refused: {}", text.chars().take(400).collect::<String>())
            }
        };
    }
    println!(
        "COST {what} ({} faces, {} edges): {:.3} ms, {counted} units, {gave}",
        body.faces.len(),
        body.edges.len(),
        least * 1e3
    );
}

/// The outline of every freeform face of `body` made (each is asked where
/// a point of its surface lies), timed twice: what a question to a
/// freeform face costs before it is answered, the first time and again.
fn outlines_timed(what: &str, body: &Body, tol: &Tolerance) {
    for turn in ["first", "again"] {
        let clock = std::time::Instant::now();
        let probe = Probe::new(body, tol).unwrap();
        let ready = clock.elapsed().as_secs_f64();
        let mut count = 0;
        for (index, face) in body.faces.iter().enumerate() {
            if face.surface.is_freeform() {
                let ((u0, u1), (v0, v1)) = face.surface.domain();
                let point = face.surface.eval(0.5 * (u0 + u1), 0.5 * (v0 + v1));
                let _ = probe.on_face(index, point);
                count += 1;
            }
        }
        println!(
            "PART {what}, {turn}: the solid made ready in {:.3} ms, the outlines of {count} freeform faces in {:.3} ms",
            ready * 1e3,
            (clock.elapsed().as_secs_f64() - ready) * 1e3
        );
    }
}

fn offset(body: &Body, face: FaceId, distance: f64, tol: &Tolerance) -> Result<Body, KernelError> {
    offset_faces(body, &[FaceOffset { face, distance }], tol).map(|made| made.body)
}

fn moved(body: &Body, face: FaceId, by: Vec3, tol: &Tolerance) -> Result<Body, KernelError> {
    let motion = Motion {
        translate: by,
        pivot: Vec3::new(0.0, 0.0, 0.0),
        axis: Vec3::new(0.0, 0.0, 1.0),
        angle: 0.0,
    };
    move_faces(body, &[face], &motion, tol).map(|made| made.body)
}

#[test]
#[ignore = "a timing, run by hand in release"]
fn the_face_operations_timed_on_bodies_of_some_size() {
    let tol = tolerance(1.0);

    for n in [5, 15, 45] {
        let body = holed(n, &tol);
        let (top, bottom, side) = (
            level(&body, 2, 5.0),
            level(&body, 2, 0.0),
            level(&body, 0, 0.0),
        );
        let wall = (0..body.faces.len() as u32)
            .map(FaceId)
            .find(|f| matches!(body.face(*f).unwrap().surface, Surface::Cylinder(_)))
            .unwrap();
        let name = format!("plate of {} holes", n * n);
        timed(&format!("{name}, top offset 1"), &body, || {
            offset(&body, top, 1.0, &tol)
        });
        timed(&format!("{name}, bottom moved up 2"), &body, || {
            moved(&body, bottom, Vec3::new(0.0, 0.0, 2.0), &tol)
        });
        timed(&format!("{name}, side moved out 1"), &body, || {
            moved(&body, side, Vec3::new(-1.0, 0.0, 0.0), &tol)
        });
        timed(&format!("{name}, a hole's wall offset 0.3"), &body, || {
            offset(&body, wall, 0.3, &tol)
        });
        timed(&format!("{name}, shell 0.4 open at the top"), &body, || {
            shell(&body, 0.4, &[top], &tol).map(|made| made.body)
        });
        timed(
            &format!("{name}, top offset past the bottom"),
            &body,
            || offset(&body, top, -5.5, &tol),
        );
    }

    for (slots, spans) in [(12, 16), (40, 16)] {
        let body = webbed(slots, spans, 3.3, &tol);
        let (top, side) = (level(&body, 2, 5.0), level(&body, 0, 0.0));
        let name = format!("webbed plate of {slots} slots of {spans} spans");
        outlines_timed(&name, &body, &tol);
        timed(&format!("{name}, top offset 1"), &body, || {
            offset(&body, top, 1.0, &tol)
        });
        timed(&format!("{name}, side moved out 1"), &body, || {
            moved(&body, side, Vec3::new(-1.0, 0.0, 0.0), &tol)
        });
    }

    {
        let body = dipped(&tol);
        let bottom = level(&body, 1, 0.0);
        let name = "plate of 240 spline faces";
        outlines_timed(name, &body, &tol);
        for (what, rise) in [
            ("up to 10 under them", 8.875),
            ("up to 0.05 under them", 18.825),
            ("up to 0.0001 under them", 18.8749),
            ("0.05 into them", 18.925),
        ] {
            timed(&format!("{name}, bottom moved {what}"), &body, || {
                moved(&body, bottom, Vec3::new(0.0, rise, 0.0), &tol)
            });
        }
    }

    {
        let body = hollowed(&tol);
        let bottom = level(&body, 2, 0.0);
        let name = "hollowed block";
        for (what, rise) in [
            ("in 5", 5.0),
            ("to 0.1 under the hole's floor", 11.9),
            ("past the hole's floor", 12.5),
        ] {
            timed(&format!("{name}, bottom offset {what}"), &body, || {
                offset(&body, bottom, -rise, &tol)
            });
        }
        timed(&format!("{name}, shell 1"), &body, || {
            shell(&body, 1.0, &[], &tol).map(|made| made.body)
        });
    }

    // The hole left out, so that the dimple (lowest at 17) and the ring
    // groove (lowest at 18) are what the bottom comes to first.
    {
        let at = |x: f64, y: f64, z: f64| Frame::WORLD.at(Vec3::new(x, y, z)).unwrap();
        let block = primitives::block(&Frame::WORLD, 40.0, 30.0, 20.0).unwrap();
        let ball = primitives::sphere(&at(8.0, 8.0, 23.0), 6.0).unwrap();
        let ring = primitives::torus(&at(28.0, 18.0, 20.0), 6.0, 2.0).unwrap();
        let less =
            |body: &Body, tool: &Body| boolean(body, tool, BooleanOp::Subtract, &tol).unwrap().body;
        let body = less(&less(&block, &ball), &ring);
        let bottom = level(&body, 2, 0.0);
        let name = "block with a dimple and a ring groove";
        for (what, rise) in [
            ("to 1 under the dimple", 16.0),
            ("to 0.001 under the dimple", 16.999),
            ("0.002 into the dimple", 17.002),
            ("0.5 into the dimple", 17.5),
        ] {
            timed(&format!("{name}, bottom offset {what}"), &body, || {
                offset(&body, bottom, -rise, &tol)
            });
        }
    }
}
