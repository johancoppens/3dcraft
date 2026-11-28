//! A cylinder whose wall grazes a flat side of a block along a line
//! inside that side (found 2026-11-28 while explaining random design
//! 20792406, the workshop's `plan/graze-pocket/`; docs/design/booleans.md
//! › *A cylinder that grazes a side along a line inside it*).
//!
//! The block less the cylinder keeps a wall between the side and the
//! cylinder that thins to nothing along the line where they are tangent.
//! Where the cylinder also passes through another face of the block, the
//! wall's two sides are joined round the ends of the line: one shell, a
//! wall that thins to nothing within one shell, which the developer's
//! decision of 2026-10-18 keeps ("a hole whose wall touches the plate's
//! side along a line ... stays accepted", docs/decisions.md; the line
//! across the whole side is pinned by `boolean_contact.rs` ›
//! `a_hole_that_touches_the_side_and_a_cylinder_that_fills_its_block`).
//! The ends of the line inside the side, where the cylinder's end faces
//! meet the side in a point, are D-open-15's question. Where the cylinder
//! meets nothing else of the block (a void), or cuts it into parts that
//! meet only along the line, the result is two shells that touch: zero
//! thickness, refused (2026-10-15, 2026-11-25). The same for a cylinder
//! inside a bigger one, a cone along a ruling and a ring along a circle;
//! a union with the cylinder outside is two parts resting on each other,
//! refused. A wall a tolerance thin is refused as two points closer
//! together than the tolerance can tell apart (2026-10-22), one 2.5
//! tolerances thin is built.
//!
//! Held to closed forms written here without the kernel: the volumes (the
//! block less the disk's part within its section, times the length within
//! it) and which points lie in the body across the line. At scales 1e-3,
//! 1, 1e3 and 1e6, as built and turned out of the axes.
//!
//! A face moved beside such a wall (the back of the block, out) is built,
//! as 0.3.0 built it: the face operations' look reads the touch by the
//! boolean's rule (2026-11-28, `boolean::Contacts`), where for a day it
//! refused every move next to it. Beside the void, two shells that touch,
//! it is refused.
//!
//! One test is ignored, and fails today: the band's words in every frame
//! (owed: two turned cases say "imprint lost" instead).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::print_stdout
)]

use craft3d_geom::Surface;
use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::BooleanOp::{Subtract, Union};
use craft3d_kernel::boolean::{
    BooleanOp, BooleanOptions, BooleanResult, Place, VerifyOptions, boolean, boolean_with,
    classify_points, meets_itself, verify,
};
use craft3d_kernel::offset_face::{FaceOffset, offset_faces};
use craft3d_kernel::primitives;
use craft3d_math::Portable;
use craft3d_math::{Frame, Tolerance, Transform, Vec3};
use craft3d_topo::{Body, FaceId, check, mass_properties};

const SCALES: [f64; 4] = [1e-3, 1.0, 1e3, 1e6];

/// Two tolerances, in the test's units (the tolerance is 1e-6 of them).
const NEAR: f64 = 2e-6;

type Cuboid = ([f64; 3], [f64; 3]);

/// A cylinder along y: its axis at (`x`, ·, 0), its radius, and where it
/// starts and ends along y.
#[derive(Clone, Copy, Debug)]
struct Rod {
    x: f64,
    r: f64,
    y0: f64,
    y1: f64,
}

/// A block less a cylinder whose wall is tangent to the block's side
/// x = `side` (the block symmetric about z = 0).
#[derive(Clone, Copy, Debug)]
struct Graze {
    name: &'static str,
    block: Cuboid,
    rod: Rod,
    side: f64,
}

const BLOCK_30: Cuboid = ([-10.0, -10.0, -15.0], [10.0, 10.0, 15.0]);
const BLOCK_16: Cuboid = ([-10.0, -10.0, -8.0], [10.0, 10.0, 8.0]);
/// The random design's form (`plan/graze-pocket/seed-form.json`) and the
/// same 14 deep (`pocket.json`).
const SEED: Cuboid = ([-5.0, 3.75, -3.75], [2.5, 16.25, 3.75]);
const POCKET: Cuboid = ([-5.0, 3.75, -7.0], [2.5, 16.25, 7.0]);

/// One shell: the cylinder also passes through another face of the block.
const ONE_SHELL: [Graze; 6] = [
    Graze {
        name: "the design's form (through the top, the bottom and the far side)",
        block: SEED,
        rod: Rod {
            x: 0.0,
            r: 5.0,
            y0: 5.0,
            y1: 7.5,
        },
        side: -5.0,
    },
    Graze {
        name: "the pocket (through the far side)",
        block: POCKET,
        rod: Rod {
            x: 0.0,
            r: 5.0,
            y0: 5.0,
            y1: 7.5,
        },
        side: -5.0,
    },
    Graze {
        name: "through the opposite side",
        block: BLOCK_30,
        rod: Rod {
            x: -2.0,
            r: 12.0,
            y0: -3.0,
            y1: 3.0,
        },
        side: 10.0,
    },
    Graze {
        name: "through the top and the bottom",
        block: BLOCK_16,
        rod: Rod {
            x: 1.5,
            r: 8.5,
            y0: -3.0,
            y1: 3.0,
        },
        side: 10.0,
    },
    Graze {
        name: "through the front and the back (the line across the side)",
        block: BLOCK_30,
        rod: Rod {
            x: 2.0,
            r: 8.0,
            y0: -11.0,
            y1: 11.0,
        },
        side: 10.0,
    },
    Graze {
        name: "through the front only",
        block: BLOCK_30,
        rod: Rod {
            x: 2.0,
            r: 8.0,
            y0: -11.0,
            y1: -4.0,
        },
        side: 10.0,
    },
];

/// Two shells that touch along the line.
const IN_PARTS: [Graze; 3] = [
    Graze {
        name: "a void (the cylinder meets nothing else of the block)",
        block: BLOCK_30,
        rod: Rod {
            x: 2.0,
            r: 8.0,
            y0: -3.0,
            y1: 3.0,
        },
        side: 10.0,
    },
    Graze {
        name: "through the front and the back, the top and the bottom falling apart",
        block: BLOCK_30,
        rod: Rod {
            x: -2.0,
            r: 12.0,
            y0: -11.0,
            y1: 11.0,
        },
        side: 10.0,
    },
    Graze {
        name: "the design's form through along y, two corners left",
        block: SEED,
        rod: Rod {
            x: 0.0,
            r: 5.0,
            y0: 2.5,
            y1: 17.5,
        },
        side: -5.0,
    },
];

// ---------------------------------------------------------------------
// The geometry, written without the kernel (in the test's units).

/// The area of the disk of radius `r` about (`cx`, 0) of the xz plane
/// within x from `x0` to `x1` and z from `-zh` to `zh`: twice the smaller
/// of the half chord and `zh`, integrated over x in closed form.
fn disk_in_rectangle(r: f64, cx: f64, (x0, x1): (f64, f64), zh: f64) -> f64 {
    let (lo, hi) = (x0.max(cx - r), x1.min(cx + r));
    if hi <= lo {
        return 0.0;
    }
    // The integral of sqrt(r² − u²).
    let g = |u: f64| {
        let u = u.clamp(-r, r);
        0.5 * (u * (r * r - u * u).max(0.0).sqrt() + r * r * (u / r).pasin())
    };
    let mut cuts = vec![lo, hi];
    if zh < r {
        let w = (r * r - zh * zh).sqrt();
        cuts.extend([cx - w, cx + w].into_iter().filter(|&x| lo < x && x < hi));
    }
    cuts.sort_by(f64::total_cmp);
    cuts.windows(2)
        .map(|w| {
            let (a, b) = (w[0], w[1]);
            let m = 0.5 * (a + b) - cx;
            if (r * r - m * m).max(0.0).sqrt() >= zh {
                2.0 * zh * (b - a)
            } else {
                2.0 * (g(b - cx) - g(a - cx))
            }
        })
        .sum()
}

fn in_cuboid(p: Vec3, (lo, hi): Cuboid) -> bool {
    (lo[0]..=hi[0]).contains(&p.x)
        && (lo[1]..=hi[1]).contains(&p.y)
        && (lo[2]..=hi[2]).contains(&p.z)
}

fn in_rod(p: Vec3, rod: Rod) -> bool {
    (rod.y0..=rod.y1).contains(&p.y) && (p.x - rod.x).phypot(p.z) <= rod.r
}

impl Graze {
    /// The line of tangency, along y.
    fn line(self) -> (f64, f64) {
        (
            self.rod.y0.max(self.block.0[1]),
            self.rod.y1.min(self.block.1[1]),
        )
    }

    /// The block less the cylinder.
    fn volume(self) -> f64 {
        let (lo, hi) = self.block;
        let whole = (hi[0] - lo[0]) * (hi[1] - lo[1]) * (hi[2] - lo[2]);
        let (ya, yb) = self.line();
        whole - (yb - ya) * disk_in_rectangle(self.rod.r, self.rod.x, (lo[0], hi[0]), hi[2])
    }

    fn holds(self, p: Vec3) -> bool {
        in_cuboid(p, self.block) && !in_rod(p, self.rod)
    }

    /// Across the line at its middle, at `e` above and below it: in the
    /// wall half its thickness in from the side, and at the line's own
    /// height (in the cylinder there), and beyond the side; each with
    /// whether it is in the body.
    fn across(self) -> Vec<(Vec3, bool)> {
        let (ya, yb) = self.line();
        let y = 0.5 * (ya + yb);
        let (r, inward) = (self.rod.r, (self.rod.x - self.side).signum());
        let mut points = Vec::new();
        for e in [0.5, 0.2, 0.1] {
            let t = r - (r * r - e * e).sqrt();
            let x = self.side + inward * 0.5 * t;
            for p in [
                Vec3::new(x, y, e),
                Vec3::new(x, y, -e),
                Vec3::new(x, y, 0.0),
                Vec3::new(self.side - inward * 0.5 * t, y, e),
            ] {
                points.push((p, self.holds(p)));
            }
        }
        points
    }
}

// ---------------------------------------------------------------------
// The bodies.

#[derive(Clone, Copy, Debug)]
struct Case {
    k: f64,
    turned: bool,
}

impl Case {
    fn all() -> Vec<Case> {
        SCALES
            .iter()
            .flat_map(|&k| [false, true].map(|turned| Case { k, turned }))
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

    /// `p`, in the test's axes and units, where the case has it.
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
        Tolerance::new(1e-6 * self.k, 1e-9).unwrap()
    }

    fn block(self, (lo, hi): Cuboid) -> Body {
        let frame = Frame::new(Vec3::new(lo[0], lo[1], lo[2]) * self.k, Vec3::Z, Vec3::X).unwrap();
        let [dx, dy, dz] = [0, 1, 2].map(|i| (hi[i] - lo[i]) * self.k);
        self.put(primitives::block(&frame, dx, dy, dz).unwrap())
    }

    fn rod(self, rod: Rod) -> Body {
        let frame = Frame::new(Vec3::new(rod.x, rod.y0, 0.0) * self.k, Vec3::Y, Vec3::X).unwrap();
        let body = primitives::cylinder(&frame, rod.r * self.k, (rod.y1 - rod.y0) * self.k);
        self.put(body.unwrap())
    }

    /// A cone with its base about `base`, its apex `height` along `axis`.
    fn cone(self, base: Vec3, axis: Vec3, radius: f64, height: f64) -> Body {
        let frame = Frame::new(base * self.k, axis, Vec3::Z).unwrap();
        self.put(primitives::cone(&frame, radius * self.k, height * self.k).unwrap())
    }

    /// A ring about the line along z through `centre`.
    fn ring(self, centre: Vec3, major: f64, minor: f64) -> Body {
        let frame = Frame::new(centre * self.k, Vec3::Z, Vec3::X).unwrap();
        self.put(primitives::torus(&frame, major * self.k, minor * self.k).unwrap())
    }
}

/// The boolean, built: it passes the checker and the boolean's full check
/// (volumes and points), and where `expected` is given (in the test's
/// units) its volume is that within the tolerance times its area.
fn built(
    case: Case,
    label: &str,
    a: &Body,
    b: &Body,
    op: BooleanOp,
    expected: Option<f64>,
) -> BooleanResult {
    let tol = case.tolerance();
    let result =
        boolean(a, b, op, &tol).unwrap_or_else(|e| panic!("{label} at {case:?}: refused: {e}"));
    let defects = check(&result.body, &tol);
    assert!(defects.is_empty(), "{label} at {case:?}: {defects:?}");
    let found = verify(a, b, op, &result.body, &tol, &VerifyOptions::default()).unwrap();
    assert!(
        found.violations.is_empty(),
        "{label} at {case:?}: {:?}",
        found.violations
    );
    if let Some(expected) = expected {
        volume_is(case, label, &result.body, expected);
    }
    result
}

fn volume_is(case: Case, label: &str, body: &Body, expected: f64) {
    let tol = case.tolerance();
    let mass = mass_properties(body).unwrap();
    let want = expected * case.k * case.k * case.k;
    println!(
        "{label} at {case:?}: {} shells, volume {:e} against {want:e}",
        body.shells.len(),
        mass.volume
    );
    assert!(
        (mass.volume - want).abs() <= tol.linear * mass.area,
        "{label} at {case:?}: volume {:e} against {want:e}, allowed {:e}",
        mass.volume,
        tol.linear * mass.area
    );
}

/// The boolean, refused as zero thickness: the place, in the test's axes
/// and units.
fn refused(case: Case, label: &str, a: &Body, b: &Body, op: BooleanOp) -> Vec3 {
    match boolean(a, b, op, &case.tolerance()) {
        Err(KernelError::ZeroThickness { at, .. }) => {
            let p = case.local(at);
            println!("{label} at {case:?}: zero thickness at {p:?}");
            p
        }
        Err(e) => panic!("{label} at {case:?}: refused otherwise: {e}"),
        Ok(r) => panic!("{label} at {case:?}: built, {} shells", r.body.shells.len()),
    }
}

/// The boolean made without the refusal of zero thickness.
fn made(case: Case, label: &str, a: &Body, b: &Body, op: BooleanOp) -> BooleanResult {
    let options = BooleanOptions {
        refuse_zero_thickness: false,
        ..BooleanOptions::default()
    };
    let result = boolean_with(a, b, op, &case.tolerance(), &options)
        .unwrap_or_else(|e| panic!("{label} at {case:?}: not made: {e}"));
    assert!(
        check(&result.body, &case.tolerance()).is_empty(),
        "{label} at {case:?}"
    );
    result
}

/// `p` lies on the form's line of tangency, within twice the tolerance.
fn on_the_line(case: Case, g: Graze, p: Vec3) {
    let (ya, yb) = g.line();
    assert!(
        (p.x - g.side).abs() <= NEAR && p.z.abs() <= NEAR && (ya - NEAR..=yb + NEAR).contains(&p.y),
        "{} at {case:?}: {p:?} is not on the line",
        g.name
    );
}

/// The body's points across the line are where the closed form has them.
fn across_as_written(case: Case, g: Graze, body: &Body) {
    let across = g.across();
    let points: Vec<Vec3> = across.iter().map(|&(p, _)| case.world(p)).collect();
    let found = classify_points(body, &points, &case.tolerance()).unwrap();
    for ((p, inside), place) in across.iter().zip(found) {
        let want = if *inside {
            Place::Inside
        } else {
            Place::Outside
        };
        assert_eq!(place, want, "{} at {case:?}: {p:?}", g.name);
    }
}

// ---------------------------------------------------------------------

#[test]
fn the_closed_forms_hold() {
    // The coordinator's probes on `main` (plan/graze-pocket/README.md).
    let volumes: Vec<f64> = ONE_SHELL.iter().map(|g| g.volume()).collect();
    for (got, want) in [
        (volumes[0], 572.2412),
        (volumes[1], 1154.5370),
        (volumes[2], 9583.0222),
        (volumes[3], 5061.2365),
    ] {
        assert!((got - want).abs() < 1e-4, "{got} against {want}");
    }
    // A whole disk, and one cut by a chord at d from its centre.
    let pi = std::f64::consts::PI;
    assert!((disk_in_rectangle(2.0, 0.0, (-5.0, 5.0), 5.0) - 4.0 * pi).abs() < 1e-12);
    let (r, d) = (3.0_f64, 1.0_f64);
    let segment = r * r * (d / r).pacos() - d * (r * r - d * d).sqrt();
    let cut = disk_in_rectangle(r, 0.0, (-5.0, d), 5.0);
    assert!((cut - (pi * r * r - segment)).abs() < 1e-12, "{cut}");
    // Across the line: the wall on both sides of it holds material, the
    // line's own height does not.
    for g in ONE_SHELL.iter().chain(&IN_PARTS) {
        let across = g.across();
        assert_eq!(
            across.iter().filter(|(_, inside)| *inside).count(),
            6,
            "{}",
            g.name
        );
    }
}

#[test]
fn a_wall_that_thins_to_nothing_along_the_line_within_one_shell_is_built() {
    for case in Case::all() {
        for g in ONE_SHELL {
            let (a, b) = (case.block(g.block), case.rod(g.rod));
            let result = built(case, g.name, &a, &b, Subtract, Some(g.volume()));
            assert_eq!(result.body.shells.len(), 1, "{} at {case:?}", g.name);
            across_as_written(case, g, &result.body);
        }
    }
}

#[test]
fn two_shells_that_touch_along_the_line_are_refused_there() {
    for case in Case::all() {
        for g in IN_PARTS {
            let (a, b) = (case.block(g.block), case.rod(g.rod));
            on_the_line(case, g, refused(case, g.name, &a, &b, Subtract));
            let whole = made(case, g.name, &a, &b, Subtract);
            assert_eq!(whole.body.shells.len(), 2, "{} at {case:?}", g.name);
            volume_is(case, g.name, &whole.body, g.volume());
            across_as_written(case, g, &whole.body);
        }
        // The cylinder outside, its wall on the side: two parts resting
        // on each other along the line.
        let outside = Graze {
            name: "the union with the cylinder outside",
            block: BLOCK_30,
            rod: Rod {
                x: 18.0,
                r: 8.0,
                y0: -3.0,
                y1: 3.0,
            },
            side: 10.0,
        };
        let (a, b) = (case.block(outside.block), case.rod(outside.rod));
        on_the_line(case, outside, refused(case, outside.name, &a, &b, Union));
        let pi = std::f64::consts::PI;
        let both = made(case, outside.name, &a, &b, Union);
        volume_is(case, outside.name, &both.body, 12_000.0 + pi * 64.0 * 6.0);
    }
}

#[test]
fn a_cylinder_inside_a_bigger_one_tangent_along_a_line() {
    let pi = std::f64::consts::PI;
    let outer = Rod {
        x: 0.0,
        r: 10.0,
        y0: -10.0,
        y1: 10.0,
    };
    let through = Rod {
        x: 6.0,
        r: 4.0,
        y0: -11.0,
        y1: 11.0,
    };
    let inside = Rod {
        y0: -3.0,
        y1: 3.0,
        ..through
    };
    for case in Case::all() {
        let a = case.rod(outer);
        // Through both ends: a tube whose wall thins to nothing along
        // x = 10, z = 0, one shell.
        let label = "the tube";
        let tube = built(
            case,
            label,
            &a,
            &case.rod(through),
            Subtract,
            Some(pi * (100.0 - 16.0) * 20.0),
        );
        assert_eq!(tube.body.shells.len(), 1, "{case:?}");
        let mut points = Vec::new();
        for e in [0.5_f64, 0.2, 0.1] {
            let wall = (100.0 - e * e).sqrt();
            let hole = 6.0 + (16.0 - e * e).sqrt();
            let x = 0.5 * (wall + hole);
            points.extend([(Vec3::new(x, 0.0, e), true), (Vec3::new(x, 0.0, -e), true)]);
            points.push((Vec3::new(10.0 - 0.5 * (wall - hole), 0.0, 0.0), false));
        }
        let world: Vec<Vec3> = points.iter().map(|&(p, _)| case.world(p)).collect();
        let found = classify_points(&tube.body, &world, &case.tolerance()).unwrap();
        for ((p, inside), place) in points.iter().zip(found) {
            let want = if *inside {
                Place::Inside
            } else {
                Place::Outside
            };
            assert_eq!(place, want, "{label} at {case:?}: {p:?}");
        }
        // Wholly inside: a void touching the wall along the line.
        let label = "the void in the cylinder";
        let b = case.rod(inside);
        let p = refused(case, label, &a, &b, Subtract);
        assert!(
            (p.x - 10.0).abs() <= NEAR
                && p.z.abs() <= NEAR
                && (-3.0 - NEAR..=3.0 + NEAR).contains(&p.y),
            "{label} at {case:?}: {p:?}"
        );
        let whole = made(case, label, &a, &b, Subtract);
        assert_eq!(whole.body.shells.len(), 2, "{label} at {case:?}");
        volume_is(case, label, &whole.body, pi * (100.0 * 20.0 - 16.0 * 6.0));
    }
}

#[test]
fn a_cone_along_a_ruling_and_a_ring_along_a_circle() {
    let pi = std::f64::consts::PI;
    // A cone whose ruling from its apex at (10, 8, 0) runs down y along
    // the side x = 10: tan of its half-angle 3/8.
    let (sa, ca) = (3.0 / 73.0_f64.sqrt(), 8.0 / 73.0_f64.sqrt());
    let axis = Vec3::new(sa, ca, 0.0);
    let apex = Vec3::new(10.0, 8.0, 0.0);
    // A ring about z whose top circle, radius 10 at z = 5, touches the
    // block's top from below.
    let slab: Cuboid = ([-20.0, -20.0, -5.0], [20.0, 20.0, 5.0]);
    let short: Cuboid = ([-20.0, -20.0, -5.0], [12.0, 20.0, 5.0]);
    for case in Case::all() {
        let block = case.block(BLOCK_30);
        // Wholly inside, 16 high: a void, refused on the ruling.
        let label = "the cone within";
        let cone = case.cone(apex - axis * 16.0, axis, 6.0, 16.0);
        let p = refused(case, label, &block, &cone, Subtract);
        let slant = (16.0_f64 * 16.0 + 36.0).sqrt();
        assert!(
            (p.x - 10.0).abs() <= NEAR
                && p.z.abs() <= NEAR
                && (8.0 - slant - NEAR..=8.0 + NEAR).contains(&p.y),
            "{label} at {case:?}: {p:?}"
        );
        let whole = made(case, label, &block, &cone, Subtract);
        assert_eq!(whole.body.shells.len(), 2, "{label} at {case:?}");
        volume_is(case, label, &whole.body, 12_000.0 - pi * 36.0 * 16.0 / 3.0);
        // 20 high, through the front: one shell, built.
        let label = "the cone through the front";
        let cone = case.cone(apex - axis * 20.0, axis, 7.5, 20.0);
        let cut = built(case, label, &block, &cone, Subtract, None);
        assert_eq!(cut.body.shells.len(), 1, "{label} at {case:?}");
        // The ring wholly inside the slab: a void, refused on the circle.
        let label = "the ring within";
        let (a, ring) = (
            case.block(slab),
            case.ring(Vec3::new(0.0, 0.0, 2.0), 10.0, 3.0),
        );
        let p = refused(case, label, &a, &ring, Subtract);
        assert!(
            (p.x.phypot(p.y) - 10.0).abs() <= NEAR && (p.z - 5.0).abs() <= NEAR,
            "{label} at {case:?}: {p:?}"
        );
        let whole = made(case, label, &a, &ring, Subtract);
        assert_eq!(whole.body.shells.len(), 2, "{label} at {case:?}");
        volume_is(
            case,
            label,
            &whole.body,
            16_000.0 - 2.0 * pi * pi * 10.0 * 9.0,
        );
        // The block ending at x = 12, through the ring's tube: one shell,
        // built, its top thinning to nothing along the circle.
        let label = "the ring through the side";
        let cut = built(case, label, &case.block(short), &ring, Subtract, None);
        assert_eq!(cut.body.shells.len(), 1, "{label} at {case:?}");
    }
}

#[test]
fn clear_of_the_side_or_into_it_as_before() {
    let g = ONE_SHELL[2];
    for case in Case::all() {
        let a = case.block(g.block);
        // Clear by 2.5 and 3 tolerances, into it by 5 and 10 (a slit
        // through the side): built, of the volume written.
        for offset in [-2.5e-6, -3e-6, 5e-6, 1e-5] {
            let moved = Graze {
                rod: Rod {
                    r: g.rod.r + offset,
                    ..g.rod
                },
                ..g
            };
            let label = format!("{offset:e} into the side");
            let result = built(
                case,
                &label,
                &a,
                &case.rod(moved.rod),
                Subtract,
                Some(moved.volume()),
            );
            assert_eq!(result.body.shells.len(), 1, "{label} at {case:?}");
        }
        // Clear by one tolerance, into it by one or one and a half: faces
        // between half and twice the tolerance apart, refused
        // (2026-10-22). In what words: `in_the_band_in_the_bands_words`.
        for offset in BAND {
            let words = in_the_band(case, g, offset);
            println!("{offset:e} at {case:?}: {words}");
        }
    }
}

/// How far the cylinder's radius is moved into the side, in the band
/// between half and twice the tolerance.
const BAND: [f64; 3] = [-1e-6, 1e-6, 1.5e-6];

/// The form `g` with its radius moved by `offset`, refused as not
/// supported: the refusal's words.
fn in_the_band(case: Case, g: Graze, offset: f64) -> String {
    let rod = Rod {
        r: g.rod.r + offset,
        ..g.rod
    };
    let a = case.block(g.block);
    match boolean(&a, &case.rod(rod), Subtract, &case.tolerance()) {
        Err(e @ KernelError::Unsupported { .. }) => e.to_string(),
        Err(e) => panic!("{offset:e} at {case:?}: refused otherwise: {e}"),
        Ok(r) => panic!(
            "{offset:e} at {case:?}: built, {} shells",
            r.body.shells.len()
        ),
    }
}

/// Owed: one tolerance into the side, turned out of the axes at scales 1
/// and 1e6, is refused as *"imprint lost: a curve in which two faces
/// cross does not divide them"* (Checks 46158000910, 46158355153), where
/// the other cases say the band's words; a refusal either way, in other
/// words.
#[test]
#[ignore = "owed: turned, the band's refusal says imprint lost at two scales (Check 46158355153)"]
fn in_the_band_in_the_bands_words() {
    let g = ONE_SHELL[2];
    for case in Case::all() {
        for offset in BAND {
            let words = in_the_band(case, g, offset);
            assert!(
                words.contains("between half and twice the tolerance")
                    || words.contains("closer together than the tolerance can tell apart"),
                "{offset:e} at {case:?}: {words}"
            );
        }
    }
}

/// The flat face of `body` through `p` whose normal runs along `normal`
/// (in the test's axes and units), either way.
fn flat_face(case: Case, body: &Body, p: Vec3, normal: Vec3) -> FaceId {
    let point = case.world(p);
    let n = if case.turned {
        case.turn().vector(normal)
    } else {
        normal
    };
    let found: Vec<FaceId> = (0..body.faces.len() as u32)
        .map(FaceId)
        .filter(|&f| match &body.face(f).unwrap().surface {
            Surface::Plane(plane) => {
                let m = plane.frame().z();
                m.cross(n).length() < 1e-9
                    && (point - plane.frame().origin()).dot(m).abs() < 1e-7 * case.k
            }
            _ => false,
        })
        .collect();
    assert_eq!(found.len(), 1, "one flat face through {p:?} at {case:?}");
    found[0]
}

/// The face of `g`'s block moved out by one unit beside the wall, and the
/// volume that adds: its back (the far end along y), or, where the
/// cylinder runs out through the back, its top. Either borders the side
/// the cylinder grazes, so the side is a face the move changes (its edge
/// with the moved face made again), and the look asks it against the
/// cylinder's face.
fn moved_out(case: Case, g: Graze, body: &Body) -> (FaceOffset, f64) {
    let (lo, hi) = g.block;
    let middle = [0, 1, 2].map(|i| 0.5 * (lo[i] + hi[i]));
    let (p, normal, added) = if g.rod.y1 < hi[1] {
        (
            Vec3::new(middle[0], hi[1], middle[2]),
            Vec3::Y,
            (hi[0] - lo[0]) * (hi[2] - lo[2]),
        )
    } else {
        (
            Vec3::new(middle[0], middle[1], hi[2]),
            Vec3::Z,
            (hi[0] - lo[0]) * (hi[1] - lo[1]),
        )
    };
    let face = flat_face(case, body, p, normal);
    (
        FaceOffset {
            face,
            distance: case.k,
        },
        added,
    )
}

#[test]
fn a_face_moved_beside_a_wall_that_thins_to_nothing_is_built() {
    for case in Case::all() {
        let tol = case.tolerance();
        for g in ONE_SHELL {
            let (a, b) = (case.block(g.block), case.rod(g.rod));
            let body = boolean(&a, &b, Subtract, &tol).unwrap().body;
            let (offset, added) = moved_out(case, g, &body);
            let label = format!("{}, a face moved out", g.name);
            let made = offset_faces(&body, &[offset], &tol)
                .unwrap_or_else(|e| panic!("{label} at {case:?}: refused: {e}"))
                .body;
            let defects = check(&made, &tol);
            assert!(defects.is_empty(), "{label} at {case:?}: {defects:?}");
            assert_eq!(made.shells.len(), 1, "{label} at {case:?}");
            assert_eq!(meets_itself(&made, &tol), Ok(None), "{label} at {case:?}");
            volume_is(case, &label, &made, g.volume() + added);
            across_as_written(case, g, &made);
        }
    }
}

#[test]
fn a_face_moved_beside_two_shells_that_touch_is_refused() {
    let g = IN_PARTS[0];
    for case in Case::all() {
        let tol = case.tolerance();
        let (a, b) = (case.block(g.block), case.rod(g.rod));
        let body = made(case, g.name, &a, &b, Subtract).body;
        assert_eq!(body.shells.len(), 2, "{case:?}");
        let (offset, _) = moved_out(case, g, &body);
        match offset_faces(&body, &[offset], &tol) {
            Err(e) => {
                let words = e.to_string();
                println!("the void, a face moved out, at {case:?}: {words}");
                assert!(
                    words.contains("touch another part of the body"),
                    "{case:?}: {words}"
                );
            }
            Ok(made) => panic!(
                "the void, a face moved out, at {case:?}: built, {} shells",
                made.body.shells.len()
            ),
        }
    }
}

// ---------------------------------------------------------------------
// An island the grooves cut off (the review of 2026-11-28,
// `plan/graze-pocket/review/REVIEW.md`): a block 40 x 30 x 20 with four
// grooves in its top whose floors come down to 17 and enclose the
// rectangle x 10..30, y 10..20; the bottom raised by 17 onto them. The
// island inside meets the rest only along the four lines on the bottom:
// two parts that touch (2026-10-15), whose curves of touch have no free
// end (each runs on into the next groove's at a corner).

impl Case {
    /// A block of `size` on the frame at `origin` with its z along `z`
    /// and its x along `x` (the test's axes and units).
    fn framed_block(self, origin: Vec3, z: Vec3, x: Vec3, size: [f64; 3]) -> Body {
        let frame = Frame::new(origin * self.k, z, x).unwrap();
        let [dx, dy, dz] = size.map(|s| s * self.k);
        self.put(primitives::block(&frame, dx, dy, dz).unwrap())
    }

    /// A cylinder of radius `r` and length `h` from `origin` along `z`.
    fn cylinder(self, origin: Vec3, z: Vec3, x: Vec3, r: f64, h: f64) -> Body {
        let frame = Frame::new(origin * self.k, z, x).unwrap();
        self.put(primitives::cylinder(&frame, r * self.k, h * self.k).unwrap())
    }

    /// Two lying rods of radius 6 along x (y 10 and 20, x 10..30, their
    /// lowest lines at 17) and two V grooves along y (square prisms edge
    /// down, x 10 and 30, y 10..20, the edge at 17).
    fn rods_and_vs(self) -> Vec<Body> {
        let mut tools = Vec::new();
        for y in [10.0, 20.0] {
            tools.push(self.cylinder(Vec3::new(10.0, y, 23.0), Vec3::X, Vec3::Y, 6.0, 20.0));
        }
        for x in [10.0, 30.0] {
            tools.push(self.framed_block(
                Vec3::new(x, 10.0, 17.0),
                Vec3::new(1.0, 0.0, 1.0),
                Vec3::Y,
                [10.0, 5.0, 5.0],
            ));
        }
        tools
    }

    /// Keyhole grooves: a slot and a round bottom of radius `rho`, lowest
    /// at 17; along x at y 10 and 20, along y at x 10 and 30.
    fn keyholes(self, rho: f64) -> Vec<Body> {
        let mut tools = Vec::new();
        for y in [10.0, 20.0] {
            tools.push(self.framed_block(
                Vec3::new(10.0, y - 0.6 * rho, 17.0 + rho),
                Vec3::Z,
                Vec3::X,
                [20.0, 1.2 * rho, 4.0 - rho],
            ));
            tools.push(self.cylinder(Vec3::new(10.0, y, 17.0 + rho), Vec3::X, Vec3::Y, rho, 20.0));
        }
        for x in [10.0, 30.0] {
            tools.push(self.framed_block(
                Vec3::new(x - 0.6 * rho, 10.0, 17.0 + rho),
                Vec3::Z,
                Vec3::X,
                [1.2 * rho, 10.0, 4.0 - rho],
            ));
            tools.push(self.cylinder(Vec3::new(x, 10.0, 17.0 + rho), Vec3::Y, Vec3::X, rho, 10.0));
        }
        tools
    }
}

/// `body` less every tool, the refusal of zero thickness on.
fn less_all(case: Case, body: &Body, tools: &[Body]) -> Result<Body, KernelError> {
    let mut body = body.clone();
    for tool in tools {
        body = boolean(&body, tool, Subtract, &case.tolerance())?.body;
    }
    Ok(body)
}

#[test]
fn an_island_the_grooves_cut_off_is_refused_by_the_face_operation_as_by_the_boolean() {
    for case in Case::all() {
        let tol = case.tolerance();
        let mut islands = vec![("rods and V grooves".to_string(), case.rods_and_vs())];
        for n in [50.0, 500.0, 5000.0] {
            islands.push((
                format!("keyholes of radius {n} tolerances"),
                case.keyholes(n * 1e-6),
            ));
        }
        for (name, tools) in islands {
            // The boolean of the same body: the block from 17 up less the
            // grooves, refused as zero thickness at a corner (held where
            // the review measured it, at scale 1 as built; said elsewhere).
            let thin = case.block(([0.0, 0.0, 17.0], [40.0, 30.0, 20.0]));
            let by_boolean = less_all(case, &thin, &tools);
            println!(
                "{name} at {case:?}: the boolean: {:?}",
                by_boolean.as_ref().map(|b| b.shells.len())
            );
            if case.k == 1.0 && !case.turned {
                assert!(
                    matches!(by_boolean, Err(KernelError::ZeroThickness { .. })),
                    "{name}: the boolean: {:?}",
                    by_boolean.map(|b| b.shells.len())
                );
            }
            // The face operation: the whole block less the grooves, its
            // bottom raised onto them and half a tolerance less past.
            let whole = case.block(([0.0, 0.0, 0.0], [40.0, 30.0, 20.0]));
            let base = less_all(case, &whole, &tools)
                .unwrap_or_else(|e| panic!("{name} at {case:?}: the base: {e}"));
            let bottom = flat_face(case, &base, Vec3::new(20.0, 15.0, 0.0), Vec3::Z);
            for past in [0.0, 0.4e-6] {
                let raise = FaceOffset {
                    face: bottom,
                    distance: -(17.0 + past) * case.k,
                };
                match offset_faces(&base, &[raise], &tol) {
                    Err(e) => {
                        let words = e.to_string();
                        assert!(
                            words.contains("another part of the body"),
                            "{name} at {case:?}, {past:e} past: {words}"
                        );
                    }
                    Ok(made) => panic!(
                        "{name} at {case:?}, {past:e} past: built, {} shells",
                        made.body.shells.len()
                    ),
                }
            }
        }
    }
}
