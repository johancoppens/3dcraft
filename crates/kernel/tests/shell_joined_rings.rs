//! A shell of rings joined to their turned copies (random design
//! 20799495, reduced; docs/design/face-operations.md › *An edge made
//! again lies on the surfaces of its own faces*).
//!
//! Six rings (major radius 10, minor 5) whose axes are parallel, turned in
//! sixths of a turn about a line beside their axes, joined as a pattern
//! joins its instances (in pairs, then pairs of pairs), and shelled 1.25
//! thick with no face open. Each ring's surface is many faces of the
//! union (the pieces of it that lie outside the other five), and each
//! face of the hollow is a piece of a ring of minor radius 3.75. An edge
//! made again lies on the surfaces of its two faces, and the check of
//! where such an edge goes through a face not its own (`tweak::passes::
//! pierced`) asked it of the other pieces of those surfaces as well: the
//! edge's distance from them is rounding, and every change of its sign
//! was taken for a crossing (on a ring a face cannot say whether a point
//! is on it, and every place was taken to be). The hollow's 228 edges
//! were cut into tens of thousands of stretches, each asked about by
//! points on either side: 359 million units of work and 51 s of the
//! shell's 52 (the test profile, 2026-12-03).
//!
//! Held here: the shell is built and checked, its volume is that of the
//! rings joined less that of the six rings of minor radius 3.75 joined
//! (made by the boolean, not by the shell), and the work it counts
//! (`craft3d_geom::allowance`, the same on every machine) is at most a
//! tenth of what it counted before; at three scales and in a turned frame.

// Test code: a failure in a helper is a failed test.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_kernel::boolean::{BooleanOp, boolean};
use craft3d_kernel::primitives;
use craft3d_kernel::shell::shell;
use craft3d_math::{Frame, Tolerance, Transform, Vec3};
use craft3d_topo::{Body, check, mass_properties};

const MAJOR: f64 = 10.0;
const MINOR: f64 = 5.0;
const THICKNESS: f64 = 1.25;
/// The first ring's centre, and the line its copies are turned about
/// (parallel to the rings' axes): random design 20799495's.
const CENTRE: [f64; 3] = [-8.75, -10.0, -3.75];
const ABOUT: [f64; 2] = [-10.0, -7.5];
const COUNT: usize = 6;

/// What the shell counted before the fix: 358 672 284 units (random design
/// 20799495's shell, the cost probe of 2026-12-03). Held at a tenth.
const MOST_WORK: u64 = 35_867_228;

/// The scales and the frame turned out of the world's axes.
const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

fn turned() -> Transform {
    Transform::rotation(Vec3::new(0.3, -0.5, 0.8), 0.7).unwrap()
}

/// The six rings of minor radius `minor`, at scale `k`, moved by `place`.
fn rings(k: f64, minor: f64, place: &Transform) -> Vec<Body> {
    let centre = Vec3::new(CENTRE[0] * k, CENTRE[1] * k, CENTRE[2] * k);
    let first = primitives::torus(&Frame::WORLD.at(centre).unwrap(), MAJOR * k, minor * k).unwrap();
    let about = Vec3::new(ABOUT[0] * k, ABOUT[1] * k, 0.0);
    (0..COUNT)
        .map(|i| {
            let angle = std::f64::consts::TAU * i as f64 / COUNT as f64;
            let turn = Transform::rotation_about(about, Vec3::new(0.0, 0.0, 1.0), angle).unwrap();
            first.transformed(&turn.then(place)).unwrap()
        })
        .collect()
}

/// The bodies joined as a pattern joins its instances: neighbours in
/// pairs, then neighbouring pairs, the lower first.
fn joined(mut parts: Vec<Body>, tol: &Tolerance) -> Body {
    while parts.len() > 1 {
        let mut next = Vec::with_capacity(parts.len().div_ceil(2));
        let mut it = parts.into_iter();
        while let Some(a) = it.next() {
            match it.next() {
                Some(b) => next.push(boolean(&a, &b, BooleanOp::Union, tol).unwrap().body),
                None => next.push(a),
            }
        }
        parts = next;
    }
    parts.pop().unwrap()
}

#[test]
fn a_shell_of_rings_joined_to_their_turned_copies_does_not_ask_its_edges_of_their_own_surfaces() {
    for k in SCALES {
        for (frame, place) in [("world", Transform::IDENTITY), ("turned", turned())] {
            let what = format!("scale {k}, {frame}");
            let tol = Tolerance::new(1e-6 * k, 1e-9).unwrap();
            let outer = joined(rings(k, MINOR, &place), &tol);
            let inner = joined(rings(k, MINOR - THICKNESS, &place), &tol);
            let (made, work) =
                craft3d_geom::allowance::measured(|| shell(&outer, THICKNESS * k, &[], &tol));
            let made = match made {
                Ok(made) => made,
                Err(e) => panic!("{what}: the shell is refused: {e}"),
            };
            assert!(
                check(&made.body, &tol).is_empty(),
                "{what}: the shell fails the checker"
            );
            let volume = |body: &Body| mass_properties(body).unwrap().volume;
            let expected = volume(&outer) - volume(&inner);
            let got = volume(&made.body);
            assert!(
                (got - expected).abs() <= 1e-6 * expected,
                "{what}: the shell's volume {got} is not the rings' {expected}"
            );
            assert!(
                work <= MOST_WORK,
                "{what}: the shell counted {work} units of work, more than {MOST_WORK}"
            );
        }
    }
}
