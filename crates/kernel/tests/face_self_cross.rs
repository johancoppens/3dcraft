//! A face moved into the middle of a smooth face it does not border, with
//! no vertex and no edge in its way: refused since 2026-11-26
//! (`craft3d_kernel::boolean::meets_itself` and the face operations'
//! check of the faces they changed, `docs/design/face-operations.md` › *A
//! face moved into a face it does not border*). Until then it was built,
//! by the kernel at every depth and through the commands from a few
//! tolerances to hundredths of a millimetre deep: status ok, the deep
//! check ok.
//!
//! Four hollows in the top of a block 40 x 30 x 20, each with the block's
//! bottom raised towards it: a dimple (a ball), a ring groove (a torus,
//! touched along a circle), a blind groove (a lying rod with flat ends,
//! touched along a line) and a drilled hole's point (a cone's apex, which
//! is no vertex). At 1e-3, 1, 1e3 and 1e6, on the world frame, a tilted
//! one and a tilted one far from the origin, as an offset of the bottom
//! and as a move of it.
//!
//! **The oracle is the geometry, not the operation.** The hollow's lowest
//! point is known in closed form (17 over the bottom; the cone's point 9):
//! a bottom raised past it has gone through the hollow's face, which it
//! does not border, and an operation that keeps every face has no right
//! body there; a bottom that stays under it gives the block that much
//! thinner less the hollow, whose volume is a closed form. So past the
//! lowest point by three tolerances or more every probe must be refused,
//! and short of it by ten tolerances or more every probe must be built
//! with that volume. Within a tolerance of touching, short of it or past
//! it, the faces touch (the band in which the surfaces' intersection calls
//! a plane and a ball, a ring, a rod or a cone's point touching), and the
//! touch is read as the boolean reads it (2026-11-28): the floor under the
//! dimple, the blind groove and the drill's point is a wall of one shell
//! that thins to nothing there, in a point or along a line that ends
//! inside the bottom, which the developer's rule of 2026-10-18 keeps:
//! built at the touch for the dimple and the groove, with the block that
//! much thinner less the hollow; under the ring groove the island inside
//! the ring and the block outside it meet only along the circle, two parts
//! that touch (2026-10-15): refused. Half a tolerance either side of the
//! touch, and at the drill's point, which the reading may not tell, either
//! is allowed, and a body built there must be right; through the hollow's
//! face by a tolerance and a half, a lens deeper than the half tolerance
//! the section counts as a touch, refused; a tolerance and a half clear,
//! built.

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
use craft3d_kernel::boolean::{BooleanOp, SelfMeet, boolean, meets_itself};
use craft3d_kernel::move_face::{Motion, move_faces};
use craft3d_kernel::offset_face::{FaceOffset, offset_faces};
use craft3d_kernel::primitives;
use craft3d_kernel::shell::shell;
use craft3d_kernel::thicken::{Side, thicken};
use craft3d_math::{Frame, Portable, Tolerance, Vec3};
use craft3d_topo::{Body, FaceId, check};
use hunt_common::{crosses_itself, digest, measured, tolerance};
use std::f64::consts::PI;

const SCALES: [f64; 4] = [1e-3, 1.0, 1e3, 1e6];

/// The world, a tilted frame, and a tilted frame far from the origin.
fn frames(k: f64) -> [Frame; 3] {
    [
        Frame::WORLD,
        Frame::new(
            Vec3::new(3.0 * k, -2.0 * k, 5.0 * k),
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(1.0, 0.0, 0.2),
        )
        .unwrap(),
        Frame::new(
            Vec3::new(4000.0 * k, -3000.0 * k, 2500.0 * k),
            Vec3::new(-2.0, 1.0, 2.0),
            Vec3::new(0.0, 1.0, -0.5),
        )
        .unwrap(),
    ]
}

/// The frame at `(x, y, z)` of `frame` (scale `k`) with its z along `z`
/// and its x along `x`.
fn at(frame: &Frame, k: f64, p: [f64; 3], z: Vec3, x: Vec3) -> Frame {
    Frame::new(frame.point(p[0] * k, p[1] * k, p[2] * k), z, x).unwrap()
}

/// The block 40 x 30 x 20 times `k` on `frame`.
fn block(frame: &Frame, k: f64) -> Body {
    primitives::block(frame, 40.0 * k, 30.0 * k, 20.0 * k).unwrap()
}

/// The flat face through `p` (in `frame`, scale `k`) whose normal runs
/// along `normal`, either way.
fn flat_face(body: &Body, frame: &Frame, k: f64, p: [f64; 3], normal: Vec3) -> FaceId {
    let point = frame.point(p[0] * k, p[1] * k, p[2] * k);
    let found: Vec<FaceId> = (0..body.faces.len() as u32)
        .map(FaceId)
        .filter(|f| match &body.face(*f).unwrap().surface {
            Surface::Plane(plane) => {
                let n = plane.frame().z();
                n.cross(normal).length() < 1e-9
                    && (point - plane.frame().origin()).dot(n).abs() < 1e-7 * k
            }
            _ => false,
        })
        .collect();
    assert_eq!(found.len(), 1, "one flat face through {p:?}");
    found[0]
}

/// A hollow in the block's top.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Hollow {
    /// A ball of radius 6 about a point 3 over the middle of the top.
    Dimple,
    /// A ring of radii 8 and 3 about the middle of the top.
    Ring,
    /// A rod of radius 6 along x from 8 to 32, its axis 3 over the top.
    Groove,
    /// A hole of radius 4 down to 13, and a cone under it to a point at 9.
    Drill,
}

const HOLLOWS: [Hollow; 4] = [Hollow::Dimple, Hollow::Ring, Hollow::Groove, Hollow::Drill];

impl Hollow {
    /// How far over the bottom the hollow's lowest point is.
    fn low(self) -> f64 {
        match self {
            Hollow::Drill => 9.0,
            _ => 17.0,
        }
    }

    /// The volume the hollow takes out of the block, at scale 1.
    fn volume(self) -> f64 {
        match self {
            // The cap of height 3 of a ball of radius 6.
            Hollow::Dimple => PI * 9.0 * (18.0 - 3.0) / 3.0,
            // Half a torus: its lower half lies in the block.
            Hollow::Ring => PI * PI * 8.0 * 9.0,
            // A segment of a disc of radius 6, its chord 3 from the
            // centre, 24 long.
            Hollow::Groove => 24.0 * (36.0 * (0.5_f64).pacos() - 3.0 * (27.0_f64).sqrt()),
            Hollow::Drill => PI * 16.0 * 7.0 + PI * 16.0 * 4.0 / 3.0,
        }
    }

    /// The kind of the face the bottom runs into.
    fn met(self) -> &'static str {
        match self {
            Hollow::Dimple => "sphere",
            Hollow::Ring => "torus",
            Hollow::Groove => "cylinder",
            Hollow::Drill => "cone",
        }
    }

    /// The block with the hollow taken out of its top.
    fn body(self, frame: &Frame, k: f64, tol: &Tolerance) -> Body {
        let less = |body: &Body, tool: &Body| {
            boolean(body, tool, BooleanOp::Subtract, tol)
                .unwrap_or_else(|e| panic!("{self:?} at scale {k}: {e}"))
                .body
        };
        let whole = block(frame, k);
        match self {
            Hollow::Dimple => {
                let ball = primitives::sphere(
                    &at(frame, k, [20.0, 15.0, 23.0], frame.z(), frame.x()),
                    6.0 * k,
                )
                .unwrap();
                less(&whole, &ball)
            }
            Hollow::Ring => {
                let ring = primitives::torus(
                    &at(frame, k, [20.0, 15.0, 20.0], frame.z(), frame.x()),
                    8.0 * k,
                    3.0 * k,
                )
                .unwrap();
                less(&whole, &ring)
            }
            Hollow::Groove => {
                let rod = primitives::cylinder(
                    &at(frame, k, [8.0, 15.0, 23.0], frame.x(), frame.y()),
                    6.0 * k,
                    24.0 * k,
                )
                .unwrap();
                less(&whole, &rod)
            }
            Hollow::Drill => {
                let hole = primitives::cylinder(
                    &at(frame, k, [20.0, 15.0, 13.0], frame.z(), frame.x()),
                    4.0 * k,
                    20.0 * k,
                )
                .unwrap();
                let point = primitives::cone(
                    &at(frame, k, [20.0, 15.0, 13.0], frame.z() * -1.0, frame.x()),
                    4.0 * k,
                    4.0 * k,
                )
                .unwrap();
                less(&less(&whole, &hole), &point)
            }
        }
    }
}

/// The bottom of `body` raised by `rise` (at scale 1): as an offset of
/// it, or as a move of it along the frame's z.
fn raised(
    body: &Body,
    frame: &Frame,
    k: f64,
    rise: f64,
    as_move: bool,
    tol: &Tolerance,
) -> Result<Body, KernelError> {
    let bottom = flat_face(body, frame, k, [20.0, 15.0, 0.0], frame.z());
    if as_move {
        let motion = Motion {
            translate: frame.z() * (rise * k),
            pivot: frame.origin(),
            axis: frame.z(),
            angle: 0.0,
        };
        move_faces(body, &[bottom], &motion, tol).map(|made| made.body)
    } else {
        let moved = FaceOffset {
            face: bottom,
            distance: -rise * k,
        };
        offset_faces(body, &[moved], tol).map(|made| made.body)
    }
}

/// What holds of a body built with the bottom under the hollow: valid,
/// not through itself by the mesh nor by the faces' intersection, and of
/// the closed form's volume. What does not is said.
fn right(made: &Body, volume: f64, tol: &Tolerance) -> Result<(), String> {
    if let Some(defect) = check(made, tol).first() {
        return Err(format!("invalid: {defect:?}"));
    }
    if crosses_itself(made, tol) {
        return Err("the mesh passes through itself".to_string());
    }
    match meets_itself(made, tol) {
        Ok(None) => {}
        other => return Err(format!("its faces meet: {other:?}")),
    }
    let m = measured(made).ok_or("no measure")?;
    let allowed = m.bound + 2.0 * tol.linear * m.area + 1e-9 * volume.abs();
    if (m.volume - volume).abs() > allowed {
        return Err(format!("volume {} for {volume}", m.volume));
    }
    Ok(())
}

/// Every hollow, scale, frame and way of raising the bottom, at depths
/// from three tolerances into the hollow to past the block's top, and
/// short of it from ten tolerances to half a unit.
#[test]
fn a_bottom_raised_into_a_hollow_of_the_top_is_refused_and_under_it_built() {
    let clock = std::time::Instant::now();
    let mut unexpected = Vec::new();
    let (mut refused, mut built, mut band) = (0_usize, 0_usize, [0_usize; 2]);
    for hollow in HOLLOWS {
        for k in SCALES {
            let tol = tolerance(k);
            // In model units over `k`: a tolerance is a millionth.
            let t = 1e-6;
            for (index, frame) in frames(k).iter().enumerate() {
                let body = hollow.body(frame, k, &tol);
                assert!(
                    meets_itself(&body, &tol) == Ok(None),
                    "{hollow:?}, scale {k}, frame {index}: the body as made meets itself"
                );
                let v0 = 1200.0 * 20.0 - hollow.volume();
                for as_move in [false, true] {
                    let way = if as_move { "moved" } else { "offset" };
                    // Past the lowest point: no right body.
                    for depth in [
                        3.0 * t,
                        10.0 * t,
                        0.002,
                        0.017,
                        0.1,
                        1.0,
                        20.5 - hollow.low(),
                    ] {
                        let what =
                            format!("{hollow:?}, scale {k}, frame {index}, {way} {depth:e} in");
                        match raised(&body, frame, k, hollow.low() + depth, as_move, &tol) {
                            Ok(made) => unexpected.push(format!(
                                "{what}: built {:016x}, through the {}",
                                digest(&made),
                                hollow.met()
                            )),
                            Err(error) => {
                                refused += 1;
                                // A largest distance that fits is not past
                                // the lowest point.
                                if let KernelError::FaceOpTooFar { largest, .. } = &error
                                    && *largest > (hollow.low() + 2.0 * t) * k
                                {
                                    unexpected.push(format!(
                                        "{what}: said to fit: {largest}, past {}",
                                        hollow.low() * k
                                    ));
                                }
                                println!("probe {what}: refused: {error}");
                            }
                        }
                    }
                    // Short of it: the block thinner, less the hollow.
                    for short in [10.0 * t, 0.002, 0.5] {
                        let rise = hollow.low() - short;
                        let what =
                            format!("{hollow:?}, scale {k}, frame {index}, {way} {short:e} short");
                        match raised(&body, frame, k, rise, as_move, &tol) {
                            Ok(made) => {
                                built += 1;
                                println!("probe {what}: built {:016x}", digest(&made));
                                let volume = (v0 - 1200.0 * rise) * k * k * k;
                                if let Err(why) = right(&made, volume, &tol) {
                                    unexpected.push(format!("{what}: built, and {why}"));
                                }
                            }
                            Err(error) => unexpected.push(format!("{what}: refused: {error}")),
                        }
                    }
                    // At the touch. Within a tolerance of the hollow's
                    // lowest point, short of it or past it, the two faces
                    // touch: the surfaces' intersection calls a plane
                    // within the tolerance of a ball, a ring, a rod or a
                    // cone's point a touch, read by the boolean's rule
                    // (the file's documentation). Within half a tolerance
                    // of each other, apart or through (the section's
                    // touch), the floor under the dimple, the groove and
                    // the drill's point is a wall that thins to nothing:
                    // built; under the ring two parts: refused. Further
                    // apart or through, up to a tolerance and a half, the
                    // band of 2026-10-22: refused, as before. Half a
                    // tolerance (the band's own edge) and one tolerance
                    // under (the edge of the closed form's touch), and the
                    // groove and the drill 0.4 past (where the groove's
                    // flat ends dip into the bottom too, a second curve of
                    // touch at the end of the first, and the cone cuts a
                    // circle), either. Clear by a tolerance and a half
                    // and more, the wall under the hollow is one the
                    // tolerance tells from none: built, the block that
                    // much thinner (the mesh is not asked of a wall so
                    // thin against its chord).
                    let depths = [
                        -2.5, -1.5, -1.0, -0.6, -0.5, -0.4, 0.0, 0.4, 0.5, 0.6, 0.75, 0.99, 1.5,
                    ];
                    for depth in depths.map(|d| d * t) {
                        let d = depth / t;
                        let wall = hollow != Hollow::Ring;
                        // Past the touch the groove's flat ends and the
                        // drill's cone dip into the bottom too: either.
                        let past = d > 0.1 && matches!(hollow, Hollow::Groove | Hollow::Drill);
                        let must_build =
                            d < -1.25 || (wall && (-0.45..=0.45).contains(&d) && !past);
                        let must_refuse = !must_build
                            && ((-0.95..=-0.55).contains(&d)
                                || d > 0.55
                                || (hollow == Hollow::Ring && d > -0.95));
                        let what = format!(
                            "{hollow:?}, scale {k}, frame {index}, {way} {depth:e} at the touch"
                        );
                        let rise = hollow.low() + depth;
                        match raised(&body, frame, k, rise, as_move, &tol) {
                            Ok(made) => {
                                band[0] += 1;
                                println!("probe {what}: built {:016x}", digest(&made));
                                if must_refuse {
                                    unexpected.push(format!(
                                        "{what}: built within a tolerance of the {}",
                                        hollow.met()
                                    ));
                                }
                                let volume = (v0 - 1200.0 * rise) * k * k * k;
                                let held = check(&made, &tol).is_empty()
                                    && meets_itself(&made, &tol) == Ok(None)
                                    && measured(&made).is_some_and(|m| {
                                        let allowed = m.bound
                                            + 2.0 * tol.linear * m.area
                                            + 1e-9 * volume.abs();
                                        (m.volume - volume).abs() <= allowed
                                    });
                                if !held {
                                    unexpected.push(format!("{what}: built, and not right"));
                                }
                            }
                            Err(error) => {
                                band[1] += 1;
                                println!("probe {what}: refused: {error}");
                                if must_build {
                                    unexpected.push(format!(
                                        "{what}: refused where the {} is clear or the wall thins to nothing: {error}",
                                        hollow.met()
                                    ));
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    println!(
        "into the hollow: {refused} refused; under it: {built} built; at the touch: {} built, {} refused",
        band[0], band[1]
    );
    let (pairs, untold) = craft3d_kernel::work::self_meeting();
    println!(
        "the looks met {pairs} pairs of faces and could not tell {untold} ({:.1} s)",
        clock.elapsed().as_secs_f64()
    );
    assert!(unexpected.is_empty(), "{unexpected:#?}");
}

/// What the refusal says, at scale 1 on the world frame: too far, the
/// reason, the bottom and the face it would run into, and a largest
/// distance that fits within a few tolerances under the hollow's lowest
/// point; and that distance builds.
#[test]
fn the_refusal_names_the_two_faces_and_a_distance_that_fits() {
    let (k, frame) = (1.0, Frame::WORLD);
    let tol = tolerance(k);
    for hollow in HOLLOWS {
        let body = hollow.body(&frame, k, &tol);
        let bottom = flat_face(&body, &frame, k, [20.0, 15.0, 0.0], frame.z());
        let error = raised(&body, &frame, k, hollow.low() + 0.002, false, &tol)
            .map(|made| digest(&made))
            .expect_err("built");
        println!("{hollow:?}: {error}");
        let (faces, reason, value, largest) = match error {
            KernelError::FaceOpTooFar {
                faces,
                reason,
                value,
                largest,
                ..
            } => (faces, reason, value, largest),
            other => panic!("{hollow:?}: not refused as too far: {other}"),
        };
        assert!(
            reason.contains("would pass through another part of the body")
                && reason.contains("do not border each other"),
            "{hollow:?}: {reason}"
        );
        assert!((value - (hollow.low() + 0.002)).abs() < 1e-12, "{value}");
        assert_eq!(faces.len(), 2, "{hollow:?}: {faces:?}");
        assert_eq!(faces[0], bottom, "{hollow:?}: the face that moved first");
        // (The groove's flat ends are in the bottom's way as its round
        // floor is: whichever comes first in the order of the faces.)
        let met = body.face(faces[1]).unwrap().surface.kind();
        assert!(
            met == hollow.met() || (hollow == Hollow::Groove && met == "plane"),
            "{hollow:?}: the face met is a {met}"
        );
        assert_ne!(faces[1], bottom, "{hollow:?}: two faces");
        assert!(
            largest <= hollow.low() + 0.5 * tol.linear + 1e-12
                && largest >= hollow.low() - 8.0 * tol.linear,
            "{hollow:?}: {largest} said to fit for {}",
            hollow.low()
        );
        let made = raised(&body, &frame, k, largest, false, &tol)
            .unwrap_or_else(|e| panic!("{hollow:?}: what is said to fit does not: {e}"));
        let volume = 1200.0 * (20.0 - largest) - hollow.volume();
        right(&made, volume, &tol).unwrap_or_else(|why| panic!("{hollow:?}: at {largest}: {why}"));
    }
}

/// The look itself, asked of whole bodies: a block whose bottom stands 0.5
/// under the dimple meets itself nowhere; a ball in a cavity of a block
/// meets nothing while it floats, and resting on the cavity's floor it
/// touches it (two shells whose faces share no vertex: a touch with no
/// vertex and no middle of an edge there, which
/// `craft3d_kernel::boolean::parts_touch` does not see).
#[test]
fn the_look_finds_nothing_in_a_right_body_and_a_ball_resting_on_a_floor() {
    let tol = tolerance(1.0);
    let frame = Frame::WORLD;
    let body = Hollow::Dimple.body(&frame, 1.0, &tol);
    let made = raised(&body, &frame, 1.0, 16.5, false, &tol).unwrap();
    assert_eq!(meets_itself(&made, &tol), Ok(None));
    // A cavity 10 x 10 x 10 in the block, its floor 5 up, and a ball of
    // radius 2 in it.
    let cavity = primitives::block(
        &at(&frame, 1.0, [15.0, 10.0, 5.0], frame.z(), frame.x()),
        10.0,
        10.0,
        10.0,
    )
    .unwrap();
    let hollowed = boolean(&block(&frame, 1.0), &cavity, BooleanOp::Subtract, &tol)
        .unwrap()
        .body;
    for (lift, want) in [(0.5, None), (0.0, Some(SelfMeet::Touching))] {
        let ball = primitives::sphere(
            &at(&frame, 1.0, [20.0, 15.0, 7.0 + lift], frame.z(), frame.x()),
            2.0,
        )
        .unwrap();
        let (both, _) = craft3d_topo::merge(&[&hollowed, &ball]).unwrap();
        assert!(
            check(&both, &tol).is_empty(),
            "the block with the ball in it"
        );
        let found = meets_itself(&both, &tol).unwrap();
        println!("the ball {lift} over the floor: {found:?}");
        assert_eq!(
            found.map(|met| met.how),
            want,
            "the ball {lift} over the floor"
        );
    }
}

/// Hostile input: a tolerance that is no tolerance and a sheet are errors,
/// not panics.
#[test]
fn the_look_refuses_what_it_cannot_ask() {
    let body = block(&Frame::WORLD, 1.0);
    for linear in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let bad = Tolerance {
            linear,
            ..tolerance(1.0)
        };
        assert!(
            matches!(
                meets_itself(&body, &bad),
                Err(KernelError::InvalidSize { .. })
            ),
            "{linear}"
        );
    }
    let mut sheet = body.clone();
    sheet.kind = craft3d_topo::BodyKind::Sheet;
    assert!(matches!(
        meets_itself(&sheet, &tolerance(1.0)),
        Err(KernelError::Unsupported { .. })
    ));
}

/// The other operations that give faces new surfaces pass through the same
/// check. A shell of a block 80 x 60 x 20 with the dimple in its top: the
/// hollow's floor stands `t` over the bottom and the hollow's dimple, a
/// ball of radius 6 + t about the same centre, comes down to 17 - t, so
/// from a thickness of 8.5 the hollow passes through itself (its sides are
/// far, and its roof and floor meet at 10 only). And a layer under the
/// bottom of the block 40 x 30 x 20, thicker than the block is under the
/// dimple. Neither is built; thinner, both are, with their closed forms'
/// volumes.
#[test]
fn a_shell_and_a_layer_that_would_pass_through_the_dimple_are_not_built() {
    let tol = tolerance(1.0);
    let frame = Frame::WORLD;
    let wide = primitives::block(&frame, 80.0, 60.0, 20.0).unwrap();
    let ball = primitives::sphere(
        &at(&frame, 1.0, [40.0, 30.0, 23.0], frame.z(), frame.x()),
        6.0,
    )
    .unwrap();
    let dimpled = boolean(&wide, &ball, BooleanOp::Subtract, &tol)
        .unwrap()
        .body;
    for thickness in [2.0, 8.0, 8.6, 9.5] {
        let made = shell(&dimpled, thickness, &[], &tol).map(|made| made.body);
        match &made {
            Ok(made) => println!("a shell of {thickness}: built {:016x}", digest(made)),
            Err(error) => println!("a shell of {thickness}: refused: {error}"),
        }
        if thickness > 8.5 {
            assert!(made.is_err(), "a shell of {thickness} is built");
            continue;
        }
        let made = made.unwrap_or_else(|e| panic!("a shell of {thickness}: {e}"));
        assert!(check(&made, &tol).is_empty(), "a shell of {thickness}");
        assert!(!crosses_itself(&made, &tol), "a shell of {thickness}");
        // The block less its dimple, less the hollow: a block smaller by
        // the thickness all round, less the cap of height 3 of the ball
        // of radius 6 + t.
        let t = thickness;
        let cap = |r: f64| PI * 9.0 * (3.0 * r - 3.0) / 3.0;
        let hollow = (80.0 - 2.0 * t) * (60.0 - 2.0 * t) * (20.0 - 2.0 * t) - cap(6.0 + t);
        let volume = 96000.0 - cap(6.0) - hollow;
        let m = measured(&made).unwrap();
        assert!(
            (m.volume - volume).abs() <= m.bound + 1e-9 * volume,
            "a shell of {thickness}: volume {} for {volume}",
            m.volume
        );
    }
    let body = Hollow::Dimple.body(&frame, 1.0, &tol);
    let bottom = flat_face(&body, &frame, 1.0, [20.0, 15.0, 0.0], frame.z());
    for thickness in [2.0, 16.5, 17.5] {
        let made = thicken(&body, &[bottom], thickness, Side::Inside, &tol).map(|made| made.body);
        match &made {
            Ok(made) => println!("a layer of {thickness}: built {:016x}", digest(made)),
            Err(error) => println!("a layer of {thickness}: refused: {error}"),
        }
        if thickness > 17.0 {
            assert!(made.is_err(), "a layer of {thickness} is built");
            continue;
        }
        let made = made.unwrap_or_else(|e| panic!("a layer of {thickness}: {e}"));
        assert!(check(&made, &tol).is_empty(), "a layer of {thickness}");
        let m = measured(&made).unwrap();
        assert!(
            (m.volume - 1200.0 * thickness).abs() <= m.bound + 1e-9 * 1200.0 * thickness,
            "a layer of {thickness}: volume {}",
            m.volume
        );
    }
}

/// A draft passes through the same check. A block 40 x 30 x 20 with a
/// ball-shaped void of radius 4 about (6, 15, 10) in it; its side at
/// x = 0 drafted about the bottom (the neutral plane z = 0, pulled along
/// z): at the angle `a` the side is the plane through the line x = 0,
/// z = 0 that leans in by `tan a`, which lies `6 cos a - 10 sin a` from
/// the void's centre, so it reaches the void at 10.9 degrees. The void's
/// face has no vertex and no edge, and the side does not border it. At 8
/// degrees, and leaning outward by 12, the body is built: the block less
/// the wedge (or with it), less the ball. At 12 degrees the side is 0.21
/// into the void: refused.
#[test]
fn a_side_drafted_into_a_void_is_refused() {
    use craft3d_kernel::draft::{Draft, draft};
    let tol = tolerance(1.0);
    let frame = Frame::WORLD;
    let ball = primitives::sphere(
        &at(&frame, 1.0, [6.0, 15.0, 10.0], frame.z(), frame.x()),
        4.0,
    )
    .unwrap();
    let body = boolean(&block(&frame, 1.0), &ball, BooleanOp::Subtract, &tol)
        .unwrap()
        .body;
    let side = flat_face(&body, &frame, 1.0, [0.0, 15.0, 10.0], frame.x());
    for degrees in [8.0_f64, -12.0, 12.0] {
        let how = Draft {
            faces: vec![side],
            point: Vec3::new(0.0, 0.0, 0.0),
            pull: Vec3::Z,
            angle: degrees.to_radians(),
        };
        let made = draft(&body, &how, &tol).map(|made| made.body);
        match &made {
            Ok(made) => println!("drafted {degrees}: built {:016x}", digest(made)),
            Err(error) => println!("drafted {degrees}: refused: {error}"),
        }
        let a = degrees.to_radians();
        let off = 6.0 * a.pcos() - 10.0 * a.psin() - 4.0;
        if off < 0.0 {
            let error = made.map(|made| digest(&made)).expect_err("built");
            let text = error.to_string();
            assert!(
                text.contains("would pass through another part of the body"),
                "drafted {degrees}: {text}"
            );
            continue;
        }
        let made = made.unwrap_or_else(|e| panic!("drafted {degrees}, {off} clear: {e}"));
        let volume = 24000.0 - 6000.0 * a.ptan() - 4.0 / 3.0 * PI * 64.0;
        right(&made, volume, &tol).unwrap_or_else(|why| panic!("drafted {degrees}: {why}"));
    }
}
