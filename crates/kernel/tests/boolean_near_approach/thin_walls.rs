//! Two walls of one shell within half the tolerance of each other that the
//! near look finds (2026-12-01; docs/design/booleans.md › *Two walls of one
//! shell within half the tolerance, read where the near look finds them*).
//!
//! The near look left two walls of one shell within half the tolerance of
//! each other, not joined at the place by the walls' reading, as they
//! were; now the place between its two points is read as a place of the
//! section is, by `within_a_shell`: where the material lies between the
//! two walls and thins to nothing there, a wall that thins to nothing
//! within one shell (the developer's rule of 2026-10-18), the body is
//! kept; where each wall is on the outer side of the other, so that the
//! space between them closes up, the shell meets itself (2026-10-15),
//! refused as zero thickness. Six forms, the two readings at the tip of a
//! cone and at a point between two round walls, each with the walls 0,
//! 0.25 and 0.4 tolerances apart (one place), 1 and 1.5 (the band: refused,
//! 2026-10-22, in the band's words, or for a form the rules refuse also as
//! zero thickness where the section takes the walls for touching) and 2.5
//! (two places: built):
//!
//! - A cone whose tip rests on a rod of its own shell (a rod, a post and a
//!   slab one body, the cone's base in the slab): the section makes no
//!   place at a cone's apex on a cylinder (as for the corpus's
//!   `contact/cylinder-cone/014`), so only the near look finds the tip.
//!   One shell whose walls meet at the tip with nothing between them:
//!   refused, where 0.3.x built it (one shell, passing the checker; the
//!   test holds that body, made without the refusal, as meeting itself at
//!   the tip). This form fails without the look's reading.
//! - A block with a bore less a cone pocket whose tip touches the bore's
//!   top, out through the block's top: the material between the pocket and
//!   the bore thins to a point there, only the near look finds it. Kept.
//! - A block less a cone standing on its floor with its tip on the ceiling
//!   (the corpus's `flush/block-cone/028` and `/030`, in a block of its own
//!   size): the roof over the cone, ρ / tan α thick at ρ from the axis,
//!   thins to nothing at the tip, the material between the two walls.
//!   Kept, as FreeCAD keeps it.
//! - A cone whose tip rests on the floor of the body it is united with,
//!   its base inside a round post of that body: one shell whose walls meet
//!   at the tip with nothing between them. Refused.
//! - A rod lying across another, both ending in one wall: one shell, the
//!   rods resting on each other in a point. Refused.
//! - A block less two holes, one across the other, their walls touching in
//!   a point: the material between them thins to nothing there. Kept.
//!
//! The last four answer as before the near look read such places
//! (measured 2026-12-01: the plane through a cone's apex within the
//! tolerance meets it there, and two cylinders across each other meet in
//! a point the section finds, so `zero_thickness` reads the place
//! already); they hold the two readings whichever look gives the place.
//! Held to closed forms written here without the kernel (the volumes, and
//! which points about the place lie in the body), at 1e-3, 1 and 1e6, as
//! built and turned out of the axes; a refused result also as made without
//! the refusal, one shell meeting itself at the place. Every case is
//! reported, and the test fails at the end with every case that does not
//! hold.

use super::SCALES;
use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::BooleanOp::{Subtract, Union};
use craft3d_kernel::boolean::{
    BooleanOp, BooleanOptions, BooleanResult, VerifyOptions, boolean, boolean_with,
    contains_points, verify,
};
use craft3d_kernel::primitives;
use craft3d_math::{Frame, Tolerance, Transform, Vec3};
use craft3d_topo::{Body, check, mass_properties};
use std::f64::consts::{FRAC_1_SQRT_2, PI, SQRT_2};

/// The tolerance at scale 1, in the test's units: the corpus's.
const TOL: f64 = 1e-6;

/// How far apart the two walls are, in tolerances: within half the
/// tolerance, in the band, beyond it.
const GAPS: [f64; 6] = [0.0, 0.25, 0.4, 1.0, 1.5, 2.5];

/// How far from the place the points about it are looked at.
const ABOUT: [f64; 2] = [0.05, 0.2];

/// Where a gap is: within half the tolerance (one place), in the band
/// (refused, 2026-10-22), or beyond twice the tolerance (two places).
#[derive(Clone, Copy, Debug, PartialEq)]
enum Zone {
    Touch,
    Band,
    Apart,
}

fn zone(gap: f64) -> Zone {
    if gap <= 0.5 {
        Zone::Touch
    } else if gap < 2.0 {
        Zone::Band
    } else {
        Zone::Apart
    }
}

/// What the rules want of the two walls at one place.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Want {
    /// The material between them thins to nothing: one shell, built
    /// (2026-10-18).
    Kept,
    /// Each on the outer side of the other: the shell meets itself,
    /// refused as zero thickness (2026-10-15).
    Refused,
}

#[derive(Clone, Copy, Debug)]
struct Setting {
    k: f64,
    turned: bool,
}

impl Setting {
    fn all() -> Vec<Setting> {
        SCALES
            .iter()
            .flat_map(|&k| [false, true].map(|turned| Setting { k, turned }))
            .collect()
    }

    fn turn(self) -> Transform {
        Transform::rotation(Vec3::new(0.3, -0.5, 0.8), 0.7)
            .unwrap()
            .then(&Transform::translation(Vec3::new(1.5, -2.0, 0.7) * self.k))
    }

    fn put(self, body: Body) -> Body {
        if self.turned {
            body.transformed(&self.turn()).unwrap()
        } else {
            body
        }
    }

    /// `p`, in the test's axes and units, where the setting has it.
    fn world(self, p: Vec3) -> Vec3 {
        let p = p * self.k;
        if self.turned { self.turn().point(p) } else { p }
    }

    /// `p` back in the test's axes and units.
    fn local(self, p: Vec3) -> Vec3 {
        let p = if self.turned {
            self.turn().inverse().unwrap().point(p)
        } else {
            p
        };
        p * (1.0 / self.k)
    }

    fn tolerance(self) -> Tolerance {
        Tolerance::new(TOL * self.k, 1e-9).unwrap()
    }

    /// The block from corner `at` with sides `size`.
    fn block(self, at: Vec3, size: [f64; 3]) -> Body {
        let frame = Frame::WORLD.at(at * self.k).unwrap();
        let [dx, dy, dz] = size.map(|s| s * self.k);
        self.put(primitives::block(&frame, dx, dy, dz).unwrap())
    }

    /// A cone whose tip is `tip`, about `axis` (a unit vector from the tip
    /// into it), its half-angle's tangent `tan`, `height` along the axis.
    fn cone(self, tip: Vec3, axis: Vec3, tan: f64, height: f64) -> Body {
        let base = tip + axis * height;
        let frame = Frame::new(base * self.k, -axis, Vec3::Y).unwrap();
        let body = primitives::cone(&frame, tan * height * self.k, height * self.k);
        self.put(body.unwrap())
    }

    /// A cylinder about `axis` from `base`, of radius `r` and length `h`
    /// (its circles' vertices on the side `Vec3::Y` leans to, away from
    /// the places looked at).
    fn cylinder(self, base: Vec3, axis: Vec3, r: f64, h: f64) -> Body {
        let frame = Frame::new(base * self.k, axis, Vec3::Y).unwrap();
        self.put(primitives::cylinder(&frame, r * self.k, h * self.k).unwrap())
    }

    /// `a` united with or less `b`, which must be built.
    fn solve(self, a: &Body, b: &Body, op: BooleanOp) -> Body {
        boolean(a, b, op, &self.tolerance()).unwrap().body
    }
}

/// One form: its operands with the walls `gap` tolerances apart, and what
/// the result must be.
struct Form {
    name: &'static str,
    op: BooleanOp,
    /// Within half the tolerance.
    want: Want,
    /// The operands.
    pair: fn(Setting, f64) -> (Body, Body),
    /// The result's volume in the test's units, given the first operand's
    /// (measured, where it is itself a boolean's result) and the gap.
    volume: fn(f64, f64) -> f64,
    /// Where the walls come nearest, in the test's units.
    place: fn(f64) -> Vec3,
    /// Points about the place, each with whether it is in the result.
    about: fn(f64) -> Vec<(Vec3, bool)>,
}

/// What a boolean answered, in words for the report.
fn said(result: &Result<BooleanResult, KernelError>) -> String {
    match result {
        Ok(r) => format!("built, {} shell(s)", r.body.shells.len()),
        Err(KernelError::ZeroThickness { .. }) => "refused as zero thickness".to_string(),
        Err(KernelError::Unsupported { reason, .. }) => format!("refused: {reason}"),
        Err(other) => format!("failed: {other}"),
    }
}

/// A refusal of the band: in its words, *"… (at the edge of tolerance)"*;
/// for walls the rules refuse where they touch (`want`), also as zero
/// thickness (the section takes a plane within the tolerance of a cone's
/// apex for a touch there, and the walls' reading refuses it).
fn in_the_band(result: &Result<BooleanResult, KernelError>, want: Want) -> bool {
    match result {
        Err(KernelError::Unsupported { reason, .. }) => reason.contains("at the edge of tolerance"),
        Err(KernelError::ZeroThickness { .. }) => want == Want::Refused,
        _ => false,
    }
}

/// `body` (a result of `a` and `b` by `op`, as built or as made without
/// the refusal) held to the checker, the boolean's full check, one shell,
/// the volume `expected` (in the test's units, within the tolerance times
/// its area) and the points `want` says. Every miss goes to `faults`.
#[allow(clippy::too_many_arguments)]
fn holds(
    s: Setting,
    label: &str,
    (a, b, op): (&Body, &Body, BooleanOp),
    body: &Body,
    expected: f64,
    want: &[(Vec3, bool)],
    faults: &mut Vec<String>,
) {
    let tol = s.tolerance();
    let defects = check(body, &tol);
    if !defects.is_empty() {
        faults.push(format!("{label}: {defects:?}"));
    }
    match verify(a, b, op, body, &tol, &VerifyOptions::default()) {
        Ok(found) if !found.violations.is_empty() => {
            faults.push(format!("{label}: {:?}", found.violations));
        }
        Ok(_) => {}
        Err(e) => faults.push(format!("{label}: not verified: {e}")),
    }
    if body.shells.len() != 1 {
        faults.push(format!("{label}: {} shells", body.shells.len()));
    }
    let mass = mass_properties(body).unwrap();
    let k3 = s.k * s.k * s.k;
    if (mass.volume - expected * k3).abs() > tol.linear * mass.area {
        faults.push(format!(
            "{label}: volume {:e} against {:e}",
            mass.volume,
            expected * k3
        ));
    }
    let points: Vec<Vec3> = want.iter().map(|&(p, _)| s.world(p)).collect();
    let found = contains_points(body, &points, &tol).unwrap();
    for ((p, inside), got) in want.iter().zip(found) {
        if got != Some(*inside) {
            faults.push(format!("{label}: {p:?} in the body: {got:?}, not {inside}"));
        }
    }
}

/// Every setting and gap of `form`, its misses in `faults`.
fn judge(form: &Form, faults: &mut Vec<String>) {
    for s in Setting::all() {
        for gap in GAPS {
            let label = format!("{}, {gap} tolerances apart, at {s:?}", form.name);
            let (a, b) = (form.pair)(s, gap);
            let first = mass_properties(&a).unwrap().volume / (s.k * s.k * s.k);
            let (volume, place) = ((form.volume)(first, gap), (form.place)(gap));
            let tol = s.tolerance();
            let result = boolean(&a, &b, form.op, &tol);
            println!("{label}: {}", said(&result));
            match (zone(gap), form.want, result) {
                (Zone::Band, want, result) if in_the_band(&result, want) => {}
                (Zone::Touch, Want::Refused, Err(KernelError::ZeroThickness { at, .. })) => {
                    let off = s.local(at).distance(place);
                    if off > 2.0 * TOL {
                        faults.push(format!("{label}: refused {off:e} from the place"));
                    }
                    // Made without the refusal (as it was built before):
                    // one shell, which meets itself at the place.
                    let unrefused = BooleanOptions {
                        refuse_zero_thickness: false,
                        ..BooleanOptions::default()
                    };
                    match boolean_with(&a, &b, form.op, &tol, &unrefused) {
                        Ok(made) => holds(
                            s,
                            &format!("{label}, made without the refusal"),
                            (&a, &b, form.op),
                            &made.body,
                            volume,
                            &(form.about)(gap),
                            faults,
                        ),
                        Err(e) => faults.push(format!("{label}: not made without it: {e}")),
                    }
                }
                (Zone::Touch, Want::Kept, Ok(r)) | (Zone::Apart, _, Ok(r)) => holds(
                    s,
                    &label,
                    (&a, &b, form.op),
                    &r.body,
                    volume,
                    &(form.about)(gap),
                    faults,
                ),
                (_, _, other) => faults.push(format!("{label}: {}", said(&other))),
            }
        }
    }
}

// ---------------------------------------------------------------------
// A block less a cone standing on its floor, its tip on the ceiling (after
// the corpus's flush/block-cone/030: its cone, in a block 3 × 2.5 × 1.125).

const ROOM: (Vec3, [f64; 3]) = (Vec3::new(0.0, 0.0, 0.0), [3.0, 2.5, 1.125]);
const UNDER: Vec3 = Vec3::new(1.5, 1.25, 1.125);
const UNDER_TAN: f64 = 0.5 / 1.125;

fn under_the_ceiling(s: Setting, gap: f64) -> (Body, Body) {
    let tip = UNDER - Vec3::new(0.0, 0.0, gap * TOL);
    (
        s.block(ROOM.0, ROOM.1),
        s.cone(tip, -Vec3::Z, UNDER_TAN, tip.z),
    )
}

/// The block less the cone, its tip `gap` tolerances under the ceiling.
fn room_volume(block: f64, gap: f64) -> f64 {
    let height = UNDER.z - gap * TOL;
    block - PI / 3.0 * (UNDER_TAN * height) * (UNDER_TAN * height) * height
}

/// About the tip: over the ceiling, in the cone under the tip, and in the
/// roof beside the cone at the depth `d`.
fn about_the_ceiling(_gap: f64) -> Vec<(Vec3, bool)> {
    let mut out = Vec::new();
    for d in ABOUT {
        let r = UNDER_TAN * d;
        out.extend([
            (UNDER + Vec3::new(0.0, 0.0, d), false),
            (UNDER + Vec3::new(0.0, 0.0, -d), false),
            (UNDER + Vec3::new(0.5 * r, 0.0, -d), false),
            (UNDER + Vec3::new(2.0 * r, 0.0, -d), true),
            (UNDER + Vec3::new(0.0, -2.0 * r, -d), true),
        ]);
    }
    out
}

#[test]
fn a_cone_whose_tip_touches_the_ceiling_is_a_wall_that_thins_to_a_point() {
    let mut faults = Vec::new();
    judge(
        &Form {
            name: "a cone's tip under the ceiling",
            op: Subtract,
            want: Want::Kept,
            pair: under_the_ceiling,
            volume: room_volume,
            place: |gap| UNDER - Vec3::new(0.0, 0.0, 0.5 * gap * TOL),
            about: about_the_ceiling,
        },
        &mut faults,
    );
    assert!(faults.is_empty(), "{}", faults.join("\n"));
}

// ---------------------------------------------------------------------
// A cone whose tip rests on a floor, its base inside a round post: the
// floor and the post one body, united with the cone.

const FLOOR: (Vec3, [f64; 3]) = (Vec3::new(-6.0, -4.0, -2.0), [12.0, 8.0, 2.0]);
const TAN: f64 = 0.25;
const HEIGHT: f64 = 8.0;
/// The post about the cone's axis, from this far along it from the tip on
/// the floor, its radius and its length.
const POST: (f64, f64, f64) = (2.0, 3.0, 7.0);

/// The cone's axis from its tip, 45 degrees up towards −x: its rulings
/// rise from the tip at 45 degrees less the half-angle or more, so that
/// the cone comes to the floor at its tip alone.
fn rising() -> Vec3 {
    Vec3::new(-FRAC_1_SQRT_2, 0.0, FRAC_1_SQRT_2)
}

fn on_the_floor(s: Setting, gap: f64) -> (Body, Body) {
    let floor = s.block(FLOOR.0, FLOOR.1);
    let post = s.cylinder(rising() * POST.0, rising(), POST.1, POST.2);
    let tip = Vec3::new(0.0, 0.0, gap * TOL);
    (
        s.solve(&floor, &post, Union),
        s.cone(tip, rising(), TAN, HEIGHT),
    )
}

/// The floor and the post with the cone: the cone adds itself up to the
/// post's bottom, whose plane is square to the axis (the rest of the cone
/// is inside the post).
fn with_the_cone(first: f64, gap: f64) -> f64 {
    let d = POST.0 - gap * TOL * rising().z;
    first + PI / 3.0 * (TAN * d) * (TAN * d) * d
}

/// About the tip: over the floor outside the cone (the space between the
/// two walls), in the cone, and in the floor.
fn about_the_tip(gap: f64) -> Vec<(Vec3, bool)> {
    let tip = Vec3::new(0.0, 0.0, gap * TOL);
    let mut out = Vec::new();
    for d in ABOUT {
        out.extend([
            (tip + Vec3::new(0.0, 0.0, d), false),
            (tip + Vec3::new(d, 0.0, 0.1 * d), false),
            (tip + Vec3::new(-d, 0.0, 0.2 * d), false),
            (tip + rising() * d, true),
            (tip + Vec3::new(0.0, 0.0, -d), true),
        ]);
    }
    out
}

#[test]
fn a_cone_whose_tip_rests_on_a_floor_of_its_own_shell_is_refused() {
    let mut faults = Vec::new();
    judge(
        &Form {
            name: "a cone's tip on the floor",
            op: Union,
            want: Want::Refused,
            pair: on_the_floor,
            volume: with_the_cone,
            place: |gap| Vec3::new(0.0, 0.0, 0.5 * gap * TOL),
            about: about_the_tip,
        },
        &mut faults,
    );
    assert!(faults.is_empty(), "{}", faults.join("\n"));
}

// ---------------------------------------------------------------------
// Two rods across each other, touching in a point: a rod lying across
// another, or two holes in a block, one across the other. The lower along
// x about the line y = 0, z = 0; the upper about the line through
// (−4, 0, 2) along (1, 1, 0), raised by the gap; both of radius 1, so that
// they touch at (−4, 0, 1).

/// The upper rod's axis.
fn across() -> Vec3 {
    Vec3::new(FRAC_1_SQRT_2, FRAC_1_SQRT_2, 0.0)
}

/// Where the upper rod's axis passes over the lower's.
fn over(gap: f64) -> Vec3 {
    Vec3::new(-4.0, 0.0, 2.0 + gap * TOL)
}

/// The wall both rods end in.
const WALL: (Vec3, [f64; 3]) = (Vec3::new(0.0, -8.0, -3.0), [3.0, 16.0, 8.0]);

/// The lower rod ended in the wall, one body; and the upper rod, from
/// three before the place along its axis to eight past it, ending in the
/// wall too (its axis meets the wall's face x = 0 at 4√2 past the place).
fn rod_on_a_rod(s: Setting, gap: f64) -> (Body, Body) {
    let wall = s.block(WALL.0, WALL.1);
    let lower = s.cylinder(Vec3::new(-8.0, 0.0, 0.0), Vec3::X, 1.0, 9.5);
    let upper = s.cylinder(over(gap) - across() * 3.0, across(), 1.0, 11.0);
    (s.solve(&wall, &lower, Union), upper)
}

/// The lower rod and the wall with the upper rod: the upper rod adds its
/// length before the wall's face, where its axis meets that face (a cut
/// slanted across the whole rod takes as much as it leaves).
fn with_the_upper_rod(first: f64, _gap: f64) -> f64 {
    first + PI * (3.0 + 4.0 * SQRT_2)
}

/// About the place: beside it between the rods (the space between the
/// two walls), in the lower rod and in the upper.
fn about_the_rods(gap: f64, between: bool) -> Vec<(Vec3, bool)> {
    let place = Vec3::new(-4.0, 0.0, 1.0 + 0.5 * gap * TOL);
    let mut out = Vec::new();
    for d in ABOUT {
        out.extend([
            (place + Vec3::new(0.0, d, 0.0), between),
            (place + Vec3::new(0.0, -d, 0.0), between),
            (place + Vec3::new(d, -d, 0.0), between),
            (place + Vec3::new(0.0, 0.0, -d), !between),
            (place + Vec3::new(0.0, 0.0, d), !between),
        ]);
    }
    out
}

#[test]
fn a_rod_resting_across_a_rod_of_its_own_shell_is_refused() {
    let mut faults = Vec::new();
    judge(
        &Form {
            name: "a rod across a rod",
            op: Union,
            want: Want::Refused,
            pair: rod_on_a_rod,
            volume: with_the_upper_rod,
            place: |gap| Vec3::new(-4.0, 0.0, 1.0 + 0.5 * gap * TOL),
            about: |gap| about_the_rods(gap, false),
        },
        &mut faults,
    );
    assert!(faults.is_empty(), "{}", faults.join("\n"));
}

/// The block the holes are in.
const HOLED: (Vec3, [f64; 3]) = (Vec3::new(-8.0, -8.0, -4.0), [16.0, 16.0, 10.0]);

/// The block less the lower hole, through it along x; and the upper hole,
/// through it from the face x = −8 (its axis 4√2 before the place) to the
/// face y = 8 (8√2 past it).
fn hole_by_a_hole(s: Setting, gap: f64) -> (Body, Body) {
    let block = s.block(HOLED.0, HOLED.1);
    let lower = s.cylinder(Vec3::new(-9.0, 0.0, 0.0), Vec3::X, 1.0, 18.0);
    let upper = s.cylinder(over(gap) - across() * 8.0, across(), 1.0, 22.0);
    (s.solve(&block, &lower, Subtract), upper)
}

/// The block less both holes: the lower 16 long in it, the upper 12√2
/// between the faces its axis meets (slanted cuts across the whole rod).
fn less_both_holes(_first: f64, _gap: f64) -> f64 {
    let [x, y, z] = HOLED.1;
    x * y * z - PI * 16.0 - PI * 12.0 * SQRT_2
}

#[test]
fn two_holes_whose_walls_touch_in_a_point_are_a_wall_that_thins_to_a_point() {
    let mut faults = Vec::new();
    judge(
        &Form {
            name: "a hole across a hole",
            op: Subtract,
            want: Want::Kept,
            pair: hole_by_a_hole,
            volume: less_both_holes,
            place: |gap| Vec3::new(-4.0, 0.0, 1.0 + 0.5 * gap * TOL),
            about: |gap| about_the_rods(gap, true),
        },
        &mut faults,
    );
    assert!(faults.is_empty(), "{}", faults.join("\n"));
}

// ---------------------------------------------------------------------
// A cone's tip on a round face (the review's forms, 2026-12-01): the
// section makes no place at a cone's apex on a cylinder, so only the near
// look finds the tip there. Both cones stand on their tips, their axes
// along +z, the tip `gap` tolerances over (0, 0, 1), the top of a rod or a
// bore of radius 1 along x.

/// Where the tip touches at no gap.
const ON_THE_ROUND: Vec3 = Vec3::new(0.0, 0.0, 1.0);

fn tip_over_the_round(gap: f64) -> Vec3 {
    ON_THE_ROUND + Vec3::Z * (gap * TOL)
}

/// The rod (x from −5 to 5), a post standing on it and a slab over it
/// (z from 5 to 7), one body; and a cone 5.5 tall standing on its tip on
/// the rod's top, its base in the slab.
fn on_a_rod(s: Setting, gap: f64) -> (Body, Body) {
    let rod = s.cylinder(Vec3::new(-5.0, 0.0, 0.0), Vec3::X, 1.0, 10.0);
    let post = s.block(Vec3::new(2.0, -0.5, 0.0), [2.0, 1.0, 5.5]);
    let slab = s.block(Vec3::new(-6.0, -4.0, 5.0), [12.0, 8.0, 2.0]);
    let first = s.solve(&s.solve(&rod, &post, Union), &slab, Union);
    (first, s.cone(tip_over_the_round(gap), Vec3::Z, TAN, 5.5))
}

/// The rod, the post and the slab with the cone: the cone adds itself from
/// its tip up to the slab's underside (z = 5).
fn with_the_cone_on_the_rod(first: f64, gap: f64) -> f64 {
    let h = 4.0 - gap * TOL;
    first + PI / 3.0 * (TAN * h) * (TAN * h) * h
}

/// A block 12 × 8 × 8 less a bore of radius 1 along x through it; and a
/// cone 4.5 tall standing on its tip on the bore's top, out through the
/// block's top (z = 4).
fn over_a_bore(s: Setting, gap: f64) -> (Body, Body) {
    let block = s.block(Vec3::new(-6.0, -4.0, -4.0), [12.0, 8.0, 8.0]);
    let bore = s.cylinder(Vec3::new(-7.0, 0.0, 0.0), Vec3::X, 1.0, 14.0);
    let first = s.solve(&block, &bore, Subtract);
    (first, s.cone(tip_over_the_round(gap), Vec3::Z, TAN, 4.5))
}

/// The block less the bore (12 long in it) less the pocket from the tip up
/// to the block's top.
fn less_the_pocket(_first: f64, gap: f64) -> f64 {
    let h = 3.0 - gap * TOL;
    12.0 * 8.0 * 8.0 - PI * 12.0 - PI / 3.0 * (TAN * h) * (TAN * h) * h
}

/// About the tip: under it, in the cone over it, and beside it at its
/// height and just over it; `solid` where the cone and what is under the
/// tip are material (the rod), not where they are empty (the bore).
fn about_the_round(gap: f64, solid: bool) -> Vec<(Vec3, bool)> {
    let tip = tip_over_the_round(gap);
    let mut out = Vec::new();
    for d in ABOUT {
        out.extend([
            (tip + Vec3::new(0.0, 0.0, -d), solid),
            (tip + Vec3::new(0.0, 0.0, d), solid),
            (tip + Vec3::new(0.5 * TAN * d, 0.0, d), solid),
            (tip + Vec3::new(d, 0.0, 0.1 * d), !solid),
            (tip + Vec3::new(0.0, d, 0.0), !solid),
        ]);
    }
    out
}

/// The body 0.3.x built, one shell meeting itself at the cone's tip, which
/// only the look's reading of its place refuses: this fails without it.
#[test]
fn a_cone_whose_tip_rests_on_a_rod_of_its_own_shell_is_refused() {
    let mut faults = Vec::new();
    judge(
        &Form {
            name: "a cone's tip on a rod of its own shell",
            op: Union,
            want: Want::Refused,
            pair: on_a_rod,
            volume: with_the_cone_on_the_rod,
            place: |gap| ON_THE_ROUND + Vec3::Z * (0.5 * gap * TOL),
            about: |gap| about_the_round(gap, true),
        },
        &mut faults,
    );
    assert!(faults.is_empty(), "{}", faults.join("\n"));
}

#[test]
fn a_cone_pocket_whose_tip_touches_a_bore_is_a_wall_that_thins_to_a_point() {
    let mut faults = Vec::new();
    judge(
        &Form {
            name: "a cone pocket's tip on a bore",
            op: Subtract,
            want: Want::Kept,
            pair: over_a_bore,
            volume: less_the_pocket,
            place: |gap| ON_THE_ROUND + Vec3::Z * (0.5 * gap * TOL),
            about: |gap| about_the_round(gap, false),
        },
        &mut faults,
    );
    assert!(faults.is_empty(), "{}", faults.join("\n"));
}
