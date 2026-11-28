//! The review of the bound of an edge against a face (2026-11-26; the
//! workshop's `plan/near-edge-face/review/`; docs/design/booleans.md ›
//! *An edge against a face bounded from below*).
//!
//! - [`surface_gap`] at the ends of what each kind of surface allows: a
//!   cone's half-angle from a billionth of a radian to a ten-billionth short
//!   of a right angle, either sign, its radius from none to its size,
//!   segments through and past its apex; a ring as thin as a millionth of
//!   its radius and as fat as a trillionth short of reaching its axis; radii
//!   from a millionth to ten thousand sizes; frames turned, reversed and on
//!   the world's axes, at the origin and three hundred thousand sizes away;
//!   at 1e-3, 1 and 1e6. Held against the distance worked out here in closed
//!   form (a cone's to the ray of its sheet in the point's half-plane,
//!   stopping at the apex) at 401 points of each segment and a golden search
//!   about the least: never more than it by more than the margin of
//!   rounding [`edge_off_face`] adds.
//! - [`edge_off_face`] against edges made to come nearest one short stretch
//!   of a surface: lines and arcs tangent to it, ellipses whose major axis
//!   points at it (as eccentric as a thousand to one), splines of degree 2
//!   to 9 with one control point pulled towards it, rational with that
//!   point's weight 1e-3 or 1e3; on either side of planes, cylinders, cones
//!   (at a size and near the apex, half-angles from a millionth of a radian
//!   to a millionth short of a right angle), balls, rings (at both equators
//!   and the top, a ring nearly reaching its axis) and a bicubic patch; with
//!   the face's boxes around everything or with the nearest point just
//!   outside them (by less than twice the tolerance, which a point the look
//!   takes as inside may be). Passed over only where no point of the edge
//!   (1001 sampled, golden searches about the five least) is nearer the
//!   surface than `near` with its nearest point within `near` of the boxes;
//!   `near` 1.0001, 1.01 and 1.5 times the least.
//! - [`own_box`] holds every point the look takes as inside faces on a
//!   cylinder across its seam (half a drum about the seam, a drum less a
//!   slot through the seam's far side), drilled across (the side with two
//!   holes and the bore's two pieces), a cone's side cut flat (a frustum)
//!   and aslant, and a cone drilled across, turned in space at 1e-3, 1 and
//!   1e3: within twice the tolerance (what the bound assumes), and the most
//!   any lies outside is printed.
//! - Hostile input (numbers that are not, a range that is none, a box that
//!   is not one, sizes near the largest number) is never read as apart.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use super::*;
use crate::boolean::{BooleanOp, boolean};
use crate::primitives;
use craft3d_geom::{Circle, Ellipse, Line, NurbsSurface, Torus};
use craft3d_math::{Frame, Tolerance};
use craft3d_topo::VertexId;

/// A number in [0, 1) (SplitMix64).
fn random(state: &mut u64) -> f64 {
    *state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
    let mut z = *state;
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^= z >> 31;
    (z >> 11) as f64 / (1_u64 << 53) as f64
}

fn random_unit(state: &mut u64) -> Vec3 {
    loop {
        let v = Vec3::new(
            2.0 * random(state) - 1.0,
            2.0 * random(state) - 1.0,
            2.0 * random(state) - 1.0,
        );
        if v.length() > 0.2
            && let Some(u) = v.normalized()
        {
            return u;
        }
    }
}

fn random_frame(state: &mut u64, origin: Vec3) -> Frame {
    loop {
        if let Some(f) = Frame::new(origin, random_unit(state), random_unit(state)) {
            return f;
        }
    }
}

fn edge(curve: Curve3, range: (f64, f64)) -> Edge {
    Edge {
        curve,
        range,
        start: VertexId(0),
        end: VertexId(0),
    }
}

/// The largest coordinate of a point.
fn big(p: Vec3) -> f64 {
    p.x.abs().max(p.y.abs()).max(p.z.abs())
}

/// The distance from `p` to `surface`, worked out here in closed form
/// rather than by the surface's projection: a plane by the height, a
/// cylinder and a ball by the radius, a ring by the tube's radius about its
/// middle circle, a cone in the point's half-plane through its axis to the
/// sheet, the ray `ρ = R + z tan α` where that is not negative (the foot on
/// the line through it where it falls on the ray, the apex where not).
/// Not a number for a freeform surface.
fn closed_distance(surface: &Surface, p: Vec3) -> f64 {
    match surface {
        Surface::Plane(s) => s.frame().local(p).2.abs(),
        Surface::Cylinder(c) => {
            let (x, y, _) = c.frame().local(p);
            (x.phypot(y) - c.radius()).abs()
        }
        Surface::Sphere(s) => (p.distance(s.frame().origin()) - s.radius()).abs(),
        Surface::Torus(t) => {
            let (major, minor) = t.radii();
            let (x, y, z) = t.frame().local(p);
            ((x.phypot(y) - major).phypot(z) - minor).abs()
        }
        Surface::Cone(c) => {
            let (x, y, z) = c.frame().local(p);
            let (rho, r, slope) = (x.phypot(y), c.radius(), c.half_angle().ptan());
            let foot = ((rho - r) * slope + z) / (slope * slope + 1.0);
            if r + foot * slope >= 0.0 {
                (rho - r - z * slope).abs() / slope.phypot(1.0)
            } else {
                rho.phypot(z - c.apex_v())
            }
        }
        Surface::Bezier(_) | Surface::Nurbs(_) => f64::NAN,
    }
}

/// The least of `f` over [0, 1] as far as `n + 1` samples and a golden
/// search of 80 steps about each of the `searches` least samples find it
/// (a bound from above of the least).
fn least_over(n: u32, searches: usize, f: impl Fn(f64) -> f64) -> f64 {
    let at = |s: f64| {
        let d = f(s);
        if d.is_nan() { f64::INFINITY } else { d }
    };
    let samples: Vec<f64> = (0..=n).map(|i| at(f64::from(i) / f64::from(n))).collect();
    let mut least = samples.iter().copied().fold(f64::INFINITY, f64::min);
    let mut order: Vec<usize> = (0..samples.len()).collect();
    order.sort_by(|&i, &j| samples[i].total_cmp(&samples[j]));
    let step = 1.0 / f64::from(n);
    for &i in order.iter().take(searches) {
        let s = i as f64 * step;
        let (mut a, mut b) = ((s - step).max(0.0), (s + step).min(1.0));
        let g = INVERSE_GOLDEN;
        let mut c = b - g * (b - a);
        let mut d = a + g * (b - a);
        let (mut fc, mut fd) = (at(c), at(d));
        for _ in 0..80 {
            if fc <= fd {
                b = d;
                d = c;
                fd = fc;
                c = b - g * (b - a);
                fc = at(c);
            } else {
                a = c;
                c = d;
                fc = fd;
                d = a + g * (b - a);
                fd = at(d);
            }
        }
        least = least.min(fc).min(fd);
    }
    least
}

/// The surfaces of [`the_gap_of_a_segment_and_a_surface_holds_at_the_extremes`]
/// on `frame`, of size about `k`.
fn extreme_surfaces(frame: Frame, k: f64) -> Vec<Surface> {
    let mut out = vec![Surface::Plane(Plane::new(frame))];
    for r in [1e-6, 1.0, 1e4] {
        out.push(Surface::Cylinder(Cylinder::new(frame, r * k).unwrap()));
        out.push(Surface::Sphere(Sphere::new(frame, r * k).unwrap()));
    }
    let right = std::f64::consts::FRAC_PI_2;
    for r in [0.0, 1e-6, 1.0] {
        for a in [1e-9, 1e-6, 0.3, 1.2, right - 1e-6, right - 1e-10] {
            for sign in [1.0, -1.0] {
                out.push(Surface::Cone(Cone::new(frame, r * k, sign * a).unwrap()));
            }
        }
    }
    for (major, minor) in [
        (1.0, 1e-6),
        (1.0, 0.5),
        (1.0, 1.0 - 1e-6),
        (1.0, 1.0 - 1e-12),
        (1e4, 1.0),
    ] {
        out.push(Surface::Torus(
            Torus::new(frame, major * k, minor * k).unwrap(),
        ));
    }
    out
}

/// A point of `surface` (on a cone's sheet), its normal there (along the
/// axis at a cone's apex) and its size there (a radius, or `k`).
fn surface_point(surface: &Surface, state: &mut u64, k: f64) -> (Vec3, Vec3, f64) {
    let u = 2.0 * PI * random(state) - PI;
    match surface {
        Surface::Plane(_) => {
            let (a, b) = (
                k * (2.0 * random(state) - 1.0),
                k * (2.0 * random(state) - 1.0),
            );
            (surface.eval(a, b), surface.normal(a, b).unwrap(), k)
        }
        Surface::Cylinder(c) => {
            let v = k * (2.0 * random(state) - 1.0);
            (
                surface.eval(u, v),
                surface.normal(u, v).unwrap(),
                c.radius(),
            )
        }
        Surface::Sphere(s) => {
            let v = PI * random(state) - 0.5 * PI;
            (
                surface.eval(u, v),
                surface.normal(u, v).unwrap(),
                s.radius(),
            )
        }
        Surface::Torus(t) => {
            let v = match (random(state) * 4.0) as usize {
                0 => 0.0,
                1 => PI,
                2 => 0.5 * PI,
                _ => 2.0 * PI * random(state),
            };
            (
                surface.eval(u, v),
                surface.normal(u, v).unwrap(),
                t.radii().1,
            )
        }
        Surface::Cone(c) => {
            // The radius there: none (the apex), a little, or its size.
            let want = [0.0, 1e-9 * k, 1e-3 * k, k][(random(state) * 4.0) as usize % 4];
            let slope = c.half_angle().ptan();
            let v = (want - c.radius()) / slope;
            let p = surface.eval(u, v);
            let n = surface.normal(u, v).unwrap_or_else(|| c.frame().z());
            (p, n, want.max(1e-3 * k))
        }
        Surface::Bezier(_) | Surface::Nurbs(_) => {
            let (a, b) = (random(state), random(state));
            (surface.eval(a, b), surface.normal(a, b).unwrap(), k)
        }
    }
}

/// A special point of `surface`: a cone's apex, the centre of a ball, a
/// point of a cylinder's axis or of a ring's middle circle, a plane's
/// origin.
fn middle_of(surface: &Surface) -> Vec3 {
    match surface {
        Surface::Cone(c) => c.frame().point(0.0, 0.0, c.apex_v()),
        Surface::Torus(t) => t.frame().point(t.radii().0, 0.0, 0.0),
        Surface::Plane(s) => s.frame().origin(),
        Surface::Cylinder(c) => c.frame().origin(),
        Surface::Sphere(s) => s.frame().origin(),
        Surface::Bezier(_) | Surface::Nurbs(_) => Vec3::ZERO,
    }
}

/// [`surface_gap`] is never more than the least distance from a segment to
/// the surface by more than the margin of rounding [`edge_off_face`] adds
/// (64 rounding errors of the largest coordinate of the segment, the
/// surface's origin and its radii): see the module. The segments: about a
/// point of the surface (on the sheet of a cone, at its apex and near it),
/// from on it to a size off it on either side, from a point to ten sizes
/// long; through the apex, the centre, the axis, the middle circle; and at
/// random about the surface.
#[test]
fn the_gap_of_a_segment_and_a_surface_holds_at_the_extremes() {
    let mut state = 20261126_u64;
    let (mut checked, mut worst, mut failures) = (0usize, f64::NEG_INFINITY, Vec::new());
    for k in [1e-3, 1.0, 1e6] {
        for origin in [
            Vec3::ZERO,
            Vec3::new(3.0, -2.0, 5.0) * k,
            Vec3::new(1e5, -2e5, 3e5) * k,
        ] {
            let turned = random_frame(&mut state, origin);
            for frame in [
                turned,
                turned.reversed_at(origin).unwrap(),
                Frame::WORLD.at(origin).unwrap(),
            ] {
                for surface in extreme_surfaces(frame, k) {
                    for case in 0..24 {
                        let (a, b) = if case < 16 {
                            let (s, n, size) = surface_point(&surface, &mut state, k);
                            let off = [0.0, 1e-9, 1e-3, 1.0][case % 4] * size.min(k);
                            let side = if case % 8 < 4 { 1.0 } else { -1.0 };
                            let length = [0.0, 1e-9, 1e-3, 1.0, 10.0]
                                [(random(&mut state) * 5.0) as usize % 5]
                                * size.min(k).max(1e-3 * k);
                            let at = s + n * (side * off);
                            let along = random_unit(&mut state);
                            let shift = random(&mut state);
                            (
                                at - along * (length * shift),
                                at + along * (length * (1.0 - shift)),
                            )
                        } else if case < 20 {
                            let m = middle_of(&surface);
                            let along = random_unit(&mut state);
                            let length = k * [1e-6, 1e-3, 1.0, 10.0][case % 4];
                            (m - along * length, m + along * (0.7 * length))
                        } else {
                            let m = middle_of(&surface);
                            let reach = 3.0 * surface_size_of(&surface).min(1e3 * k).max(k);
                            (
                                m + random_unit(&mut state) * (reach * random(&mut state)),
                                m + random_unit(&mut state) * (reach * random(&mut state)),
                            )
                        };
                        let gap = surface_gap(&surface, a, b);
                        let least = least_over(400, 3, |s| closed_distance(&surface, a.lerp(b, s)));
                        let largest = big(a).max(big(b)).max(surface_size(&surface));
                        let margin = 64.0 * f64::EPSILON * largest;
                        checked += 1;
                        let over = (gap - least) / margin;
                        if over.is_finite() {
                            worst = worst.max(over);
                        }
                        if !(0.0..=least + margin).contains(&gap) {
                            failures.push(format!(
                                "at {k}, case {case}: the gap {gap:e} against {least:e} (margin {margin:e}) from {a:?} to {b:?}: {surface:?}"
                            ));
                        }
                    }
                }
            }
        }
    }
    eprintln!(
        "surface_gap at the extremes: {checked} segments, the most over the least distance {worst:.3} margins, {} past the margin",
        failures.len()
    );
    assert!(
        failures.is_empty(),
        "{} segments whose gap is more than their distance:\n{}",
        failures.len(),
        failures
            .iter()
            .take(20)
            .cloned()
            .collect::<Vec<_>>()
            .join("\n")
    );
}

/// The size of a surface's numbers without its origin: its radii.
fn surface_size_of(surface: &Surface) -> f64 {
    match surface {
        Surface::Cylinder(c) => c.radius(),
        Surface::Cone(c) => c.radius(),
        Surface::Sphere(s) => s.radius(),
        Surface::Torus(t) => t.radii().0 + t.radii().1,
        _ => 0.0,
    }
}

/// Edges that come nearest about `s + n d`, along `t` (unit, square to
/// `n`), of a size about `size`: a line; arcs of circles bulging towards
/// it (radii a tenth of, one and ten times the size; from a thousandth of a
/// radian to more than half a turn); ellipses with the major axis pointing
/// at it (b/a 1e-3 and 0.1) and lying along it; splines of degree 2, 3, 5
/// and 9 with a control point at the middle pulled towards it, polynomial
/// and rational with that point's weight 1e-3 or 1e3, whole and in part.
fn dips(s: Vec3, n: Vec3, t: Vec3, d: f64, size: f64, state: &mut u64) -> Vec<Edge> {
    let at = s + n * d;
    let side = n.cross(t);
    let mut out = vec![edge(Curve3::Line(Line::new(at, t).unwrap()), (-size, size))];
    for rho in [0.1 * size, size, 10.0 * size] {
        let frame = Frame::new(at + n * rho, side, -n).unwrap();
        for sweep in [1e-3, 0.5, 0.5 * PI, 2.6] {
            out.push(edge(
                Curve3::Circle(Circle::new(frame, rho).unwrap()),
                (-sweep, sweep),
            ));
        }
    }
    for ratio in [1e-3, 0.1] {
        let (a, b) = (size, size * ratio);
        // The major axis along -n: the point at 0 is `at`.
        let pointing = Frame::new(at + n * a, side, -n).unwrap();
        // The major axis along t, the minor along -n: the point at π/2.
        let lying = Frame::new(at + n * b, side, t).unwrap();
        for sweep in [0.05, 0.5 * PI, 3.0] {
            out.push(edge(
                Curve3::Ellipse(Ellipse::new(pointing, a, b).unwrap()),
                (-sweep, sweep),
            ));
            out.push(edge(
                Curve3::Ellipse(Ellipse::new(lying, a, b).unwrap()),
                (0.5 * PI - sweep, 0.5 * PI + sweep),
            ));
        }
    }
    for p in [2_usize, 3, 5, 9] {
        let m = 2 * p + 3;
        let middle = m / 2;
        let points: Vec<Vec3> = (0..m)
            .map(|i| {
                let x = size * (2.0 * i as f64 / (m - 1) as f64 - 1.0);
                let lift = if i == middle { -0.3 * size } else { 0.5 * size };
                let wobble = side * (0.05 * size * (2.0 * random(state) - 1.0));
                at + t * x + n * lift + wobble
            })
            .collect();
        let inner = m - p - 1;
        let mut knots: Vec<f64> = vec![0.0; p + 1];
        knots.extend((1..=inner).map(|i| i as f64 / (inner + 1) as f64));
        knots.extend(vec![1.0; p + 1]);
        for weight in [1.0, 1e-3, 1e3] {
            let weights: Vec<f64> = (0..m)
                .map(|i| if i == middle { weight } else { 1.0 })
                .collect();
            let curve = NurbsCurve::new(p, knots.clone(), points.clone(), weights).unwrap();
            for range in [(0.0, 1.0), (0.3, 0.7)] {
                out.push(edge(Curve3::Nurbs(curve.clone()), range));
            }
        }
    }
    out
}

/// How far `q` lies outside the box `bx` (0 inside it).
fn off_box(q: Vec3, bx: &Bbox3) -> f64 {
    let (lo, hi) = bx.corners().unwrap();
    let gap = |v: f64, l: f64, h: f64| (l - v).max(v - h).max(0.0);
    Vec3::new(
        gap(q.x, lo.x, hi.x),
        gap(q.y, lo.y, hi.y),
        gap(q.z, lo.z, hi.z),
    )
    .length()
}

/// `p` in the coordinates of `frame`.
fn in_frame(frame: &Frame, p: Vec3) -> Vec3 {
    let (x, y, z) = frame.local(p);
    Vec3::new(x, y, z)
}

/// The least distance from a point of `edge` to its nearest point of
/// `surface` (`outline::onto`, the point the look's search takes) where
/// that lies within `near` of `face_box` and of `own` (read in the
/// surface's frame): [`least_over`] with 1001 samples and five searches
/// (201 and three on a spline surface, whose nearest points are dear).
fn least_within(
    edge: &Edge,
    surface: &Surface,
    face_box: &Bbox3,
    own: Option<&Bbox3>,
    near: f64,
) -> f64 {
    let frame = ruled_frame(surface).copied();
    let (t0, t1) = edge.range;
    let (n, searches) = if is_freeform(surface) {
        (200, 3)
    } else {
        (1000, 5)
    };
    least_over(n, searches, |s| {
        let p = edge.curve.eval(t0 + (t1 - t0) * s);
        let Some(q) = outline::onto(Sheet::bare(surface), p) else {
            return f64::INFINITY;
        };
        let held = off_box(q, face_box) <= near
            && own.is_none_or(|bx| frame.is_some_and(|f| off_box(in_frame(&f, q), bx) <= near));
        if held { p.distance(q) } else { f64::INFINITY }
    })
}

/// The surfaces of [`the_bound_never_passes_over_a_short_dip`] on `frame`
/// at size `k`, each with the points of it to dip to: (surface, point,
/// normal, the size of edges there).
fn dip_surfaces(frame: Frame, k: f64) -> Vec<(Surface, Vec3, Vec3, f64)> {
    let mut out = Vec::new();
    let mut add = |surface: Surface, points: Vec<(f64, f64)>, size: f64| {
        for (u, v) in points {
            let p = surface.eval(u, v);
            // Along the axis at a cone's apex, which has no normal.
            let n = surface
                .normal(u, v)
                .or_else(|| ruled_frame(&surface).map(|f| f.z()))
                .unwrap();
            out.push((surface.clone(), p, n, size));
        }
    };
    add(
        Surface::Plane(Plane::new(frame)),
        vec![(0.3 * k, -0.2 * k)],
        k,
    );
    for r in [k, 0.05 * k] {
        add(
            Surface::Cylinder(Cylinder::new(frame, r).unwrap()),
            vec![(0.7, 0.2 * k)],
            k,
        );
    }
    let right = std::f64::consts::FRAC_PI_2;
    for a in [0.3, -0.3, 1.2, -1.2, right - 1e-6, 1e-6] {
        let cone = Cone::new(frame, k, a).unwrap();
        let slope = a.ptan();
        // At its size, a thousandth of it from the apex, and the apex.
        let points = [k, 1e-3 * k, 0.0].map(|want| (0.4, (want - k) / slope));
        add(Surface::Cone(cone), points.to_vec(), k);
    }
    add(
        Surface::Sphere(Sphere::new(frame, k).unwrap()),
        vec![(0.3, 0.4)],
        k,
    );
    for (major, minor) in [(3.0 * k, k), (k, (1.0 - 1e-6) * k)] {
        add(
            Surface::Torus(Torus::new(frame, major, minor).unwrap()),
            vec![(0.2, 0.0), (0.2, PI), (0.2, 0.5 * PI), (0.2, 2.0)],
            k,
        );
    }
    let mut state = 77_u64;
    let net: Vec<Vec3> = (0..16)
        .map(|i| {
            let (x, y) = ((i % 4) as f64, (i / 4) as f64);
            frame.point(k * x, k * y, k * 0.5 * (2.0 * random(&mut state) - 1.0))
        })
        .collect();
    let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
    let patch = Surface::Nurbs(
        NurbsSurface::new(3, 3, knots.clone(), knots, 4, 4, net, vec![1.0; 16]).unwrap(),
    );
    add(patch, vec![(0.4, 0.6)], k);
    out
}

/// [`edge_off_face`] passes over no edge that comes nearer the surface
/// than `near` at a point whose nearest point of the surface lies within
/// `near` of the face's boxes, for edges that come nearest at one short
/// stretch (see the module). `near` 1.0001, 1.01 and 1.5 times the least
/// distance; the boxes around everything, or with the point of the surface
/// the edge dips to just outside them (0.87 of `near` past a corner of the
/// pairing's box, and for a ruled surface also past a corner of the box in
/// its frame); at 1e-3, 1 and 1e6, near the origin and far from it. Of
/// use: below the least (half and 0.99 of it), how many are proven apart is
/// printed.
#[test]
fn the_bound_never_passes_over_a_short_dip() {
    let mut state = 4242_u64;
    let (mut asked, mut below, mut proven_below) = (0usize, 0usize, 0usize);
    let mut failures = Vec::new();
    for k in [1e-3, 1.0, 1e6] {
        for origin in [Vec3::new(3.0, -2.0, 5.0) * k, Vec3::new(1e5, -2e5, 3e5) * k] {
            let frame = random_frame(&mut state, origin);
            for (surface, s, normal, size) in dip_surfaces(frame, k) {
                let tangent = {
                    let r = random_unit(&mut state);
                    (r - normal * r.dot(normal)).normalized().unwrap()
                };
                for side in [1.0, -1.0] {
                    let n = normal * side;
                    let d = 0.01 * k;
                    for (e, edge) in dips(s, n, tangent, d, size, &mut state)
                        .into_iter()
                        .enumerate()
                    {
                        let everything = Bbox3::from_corners(
                            s - Vec3::new(1.0, 1.0, 1.0) * (20.0 * size),
                            s + Vec3::new(1.0, 1.0, 1.0) * (20.0 * size),
                        );
                        let frame_of = ruled_frame(&surface).copied();
                        let own_everything = frame_of.map(|f| {
                            let c = in_frame(&f, s);
                            Bbox3::from_corners(
                                c - Vec3::new(1.0, 1.0, 1.0) * (20.0 * size),
                                c + Vec3::new(1.0, 1.0, 1.0) * (20.0 * size),
                            )
                        });
                        let least = least_within(
                            &edge,
                            &surface,
                            &everything,
                            own_everything.as_ref(),
                            f64::INFINITY,
                        );
                        if !(least.is_finite() && least > 0.0) {
                            continue;
                        }
                        let work = Work::new();
                        for f in [0.5, 0.99, 1.0001, 1.01, 1.5] {
                            let near = least * f;
                            // Just outside: the box ends 0.5 near short of s
                            // on each axis (0.87 near past its corner).
                            let short = Vec3::new(1.0, 1.0, 1.0) * (0.5 * near);
                            let tight = Bbox3::from_corners(
                                s - short - Vec3::new(1.0, 1.0, 1.0) * size,
                                s - short,
                            );
                            let own_tight = frame_of.map(|fr| {
                                let c = in_frame(&fr, s);
                                Bbox3::from_corners(
                                    c + short,
                                    c + short + Vec3::new(1.0, 1.0, 1.0) * size,
                                )
                            });
                            let variants: [(&Bbox3, Option<&Bbox3>, &str); 4] = [
                                (&everything, None, "everything"),
                                (
                                    &everything,
                                    own_everything.as_ref(),
                                    "everything in its frame",
                                ),
                                (&tight, None, "just outside the box"),
                                (
                                    &everything,
                                    own_tight.as_ref(),
                                    "just outside the box in its frame",
                                ),
                            ];
                            for (face_box, own, what) in variants {
                                if own.is_none() && what.ends_with("frame") {
                                    continue;
                                }
                                let apart =
                                    edge_off_face(&edge, &surface, face_box, own, near, &work);
                                if f < 1.0 {
                                    below += 1;
                                    proven_below += usize::from(apart);
                                    continue;
                                }
                                asked += 1;
                                if apart {
                                    let held = least_within(&edge, &surface, face_box, own, near);
                                    if held < near {
                                        failures.push(format!(
                                            "at {k}, edge {e}, {what}, side {side}: apart at near {near:e} (x{f}), yet a point {held:e} from the surface within near of the boxes: {edge:?} {surface:?} {face_box:?} {own:?}"
                                        ));
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    eprintln!(
        "edges that dip: {asked} asked within their least distance, {} passed over wrongly; below it {proven_below} of {below} proven apart",
        failures.len()
    );
    assert!(
        failures.is_empty(),
        "{} passed over wrongly:\n{}",
        failures.len(),
        failures
            .iter()
            .take(10)
            .cloned()
            .collect::<Vec<_>>()
            .join("\n")
    );
}

/// [`own_box`] holds every point [`inside`] takes as inside a face on a
/// plane, a cylinder or a cone (the surface on a grid of 101 by 101 of its
/// parameters over the whole turn and past the face's box in its frame on
/// either side; a cone's sheet only), for the faces of the module's bodies,
/// within twice the tolerance; the most any lies outside is printed.
#[test]
fn the_box_in_the_surfaces_frame_holds_more_faces() {
    let (mut faces, mut points, mut worst) = (0usize, 0usize, 0.0_f64);
    let mut failures = Vec::new();
    for k in [1e-3, 1.0, 1e3] {
        let tol = Tolerance::new(0.01 * k, 1e-9).unwrap();
        let turned = Frame::new(
            Vec3::new(13.0 * k, -7.0 * k, 3.0 * k),
            Vec3::new(0.3, -0.5, 0.81),
            Vec3::new(1.0, 0.2, 0.0),
        )
        .unwrap();
        let at = |x: f64, y: f64, z: f64| turned.at(turned.point(x * k, y * k, z * k)).unwrap();
        let less = |a: &Body, b: &Body| boolean(a, b, BooleanOp::Subtract, &tol).unwrap().body;
        let drum = primitives::cylinder(&turned, 3.0 * k, 4.0 * k).unwrap();
        // Half a drum about its seam (the circles' vertex is on x).
        let half = less(
            &drum,
            &primitives::block(&at(-5.0, -5.0, -1.0), 5.0 * k, 10.0 * k, 6.0 * k).unwrap(),
        );
        // A drum less a slot through the far side from its seam.
        let slotted = less(
            &drum,
            &primitives::block(&at(-5.0, -0.5, -1.0), 4.0 * k, 1.0 * k, 6.0 * k).unwrap(),
        );
        // A drum drilled across, square to its axis.
        let across = Frame::new(
            turned.point(-5.0 * k, 0.4 * k, 2.0 * k),
            turned.x(),
            turned.z(),
        )
        .unwrap();
        let drilled = less(
            &drum,
            &primitives::cylinder(&across, 1.0 * k, 10.0 * k).unwrap(),
        );
        let cone = primitives::cone(&turned, 2.0 * k, 5.0 * k).unwrap();
        // A frustum: the cone less a block over its top.
        let frustum = less(
            &cone,
            &primitives::block(&at(-5.0, -5.0, 3.0), 10.0 * k, 10.0 * k, 5.0 * k).unwrap(),
        );
        // The cone cut aslant.
        let slant = Frame::new(
            turned.point(0.0, 0.0, 2.5 * k),
            turned.vector(0.4, 0.0, 1.0),
            turned.x(),
        )
        .unwrap();
        let cut = less(
            &cone,
            &primitives::block(
                &slant.at(slant.point(-5.0 * k, -5.0 * k, 0.0)).unwrap(),
                10.0 * k,
                10.0 * k,
                5.0 * k,
            )
            .unwrap(),
        );
        // The cone drilled across near its apex.
        let near_apex =
            Frame::new(turned.point(-5.0 * k, 0.0, 3.8 * k), turned.x(), turned.z()).unwrap();
        let pierced = less(
            &cone,
            &primitives::cylinder(&near_apex, 0.2 * k, 10.0 * k).unwrap(),
        );
        for (what, body) in [
            ("half", &half),
            ("slotted", &slotted),
            ("drilled", &drilled),
            ("frustum", &frustum),
            ("cut aslant", &cut),
            ("pierced cone", &pierced),
        ] {
            for (f, face) in body.faces.iter().enumerate() {
                let Some(own) = own_box(body, index(f)) else {
                    continue;
                };
                faces += 1;
                let frame = *ruled_frame(&face.surface).unwrap();
                let o = section::face_outline(body, f, tol.linear).unwrap();
                let (lo, hi) = own.corners().unwrap();
                let span = hi - lo;
                let n = 100;
                for i in 0..=n {
                    for j in 0..=n {
                        let (s, t) = (f64::from(i) / f64::from(n), f64::from(j) / f64::from(n));
                        let p = match &face.surface {
                            Surface::Plane(_) => frame.point(
                                lo.x - span.x + 3.0 * span.x * s,
                                lo.y - span.y + 3.0 * span.y * t,
                                0.0,
                            ),
                            other => {
                                let v = lo.z - 0.5 * span.z + 2.0 * span.z * t;
                                if let Surface::Cone(c) = other
                                    && c.radius() + v * c.half_angle().ptan() < 0.0
                                {
                                    continue;
                                }
                                other.eval(-PI + 2.0 * PI * s, v)
                            }
                        };
                        if !inside(&o, p, tol.linear) {
                            continue;
                        }
                        points += 1;
                        let q = in_frame(&frame, p);
                        let off = off_box(q, &own);
                        worst = worst.max(off / tol.linear);
                        if off > 2.0 * tol.linear {
                            failures.push(format!(
                                "{what}, face {f} at {k}: {q:?} {off:e} outside {own:?}"
                            ));
                        }
                    }
                }
            }
        }
    }
    eprintln!(
        "own boxes: {faces} faces, {points} points inside, the most outside {worst:.3e} tolerances"
    );
    assert!(faces >= 30, "{faces} faces boxed");
    assert!(
        failures.is_empty(),
        "{} points outside:\n{}",
        failures.len(),
        failures
            .iter()
            .take(10)
            .cloned()
            .collect::<Vec<_>>()
            .join("\n")
    );
}

/// Numbers that are not numbers, ranges that are none, boxes that are not
/// boxes and sizes near the largest number: the bound says apart for none
/// of an edge that lies on the surface, and panics for none.
#[test]
fn hostile_input_is_never_read_as_apart() {
    let work = Work::new();
    let frame = Frame::WORLD;
    let k = 1.0;
    let on = Surface::Cylinder(Cylinder::new(frame, k).unwrap());
    let circle = Circle::new(frame, k).unwrap();
    let lying = edge(Curve3::Circle(circle), (0.0, 1.0));
    let unit = Vec3::new(1.0, 1.0, 1.0);
    let good = Bbox3::from_corners(unit * -2.0, unit * 2.0);
    let nan = Bbox3::from_corners(unit * f64::NAN, unit * f64::NAN);
    let infinite = Bbox3::from_corners(unit * f64::NEG_INFINITY, unit * f64::INFINITY);
    let far_inf = Bbox3::from_corners(unit * f64::INFINITY, unit * f64::INFINITY);
    let inverted = Bbox3::from_corners(unit * 2.0, unit * -2.0);
    // (A `near` that is not more than 0 the look never asks: `look`.)
    for near in [0.02, 0.0, f64::NAN, f64::INFINITY, f64::MIN_POSITIVE] {
        for face_box in [&good, &nan, &infinite, &far_inf, &inverted] {
            for own in [
                None,
                Some(&good),
                Some(&nan),
                Some(&infinite),
                Some(&far_inf),
            ] {
                let apart = edge_off_face(&lying, &on, face_box, own, near, &work);
                // Only a box that is a box, and lies far, may prove it.
                let may = std::ptr::eq(face_box, &far_inf)
                    || own.is_some_and(|o| std::ptr::eq(o, &far_inf))
                    || std::ptr::eq(face_box, &inverted);
                assert!(
                    !apart || may,
                    "near {near}, box {face_box:?}, own {own:?}: an edge on the surface apart"
                );
            }
        }
    }
    // Ranges that are none, and curves that are not numbers.
    for range in [
        (0.0, 0.0),
        (1.0, 0.0),
        (f64::NAN, 1.0),
        (0.0, f64::INFINITY),
        (f64::NEG_INFINITY, f64::INFINITY),
    ] {
        let e = edge(Curve3::Circle(circle), range);
        assert!(
            !edge_off_face(&e, &on, &good, None, 0.02, &work),
            "{range:?}"
        );
    }
    let knots = vec![0.0, 0.0, 1.0, 1.0];
    let bad = NurbsCurve::polynomial(1, knots, vec![Vec3::new(f64::NAN, 0.0, 0.0), Vec3::X]);
    if let Ok(bad) = bad {
        let e = edge(Curve3::Nurbs(bad), (0.0, 1.0));
        assert!(!edge_off_face(&e, &on, &good, None, 0.02, &work));
    }
    // Sizes near the largest number: a ring, a ball and a cylinder of 1e300
    // with an edge on them, and with the edge 1e300 away.
    let huge = 1e300;
    let wide = Frame::WORLD;
    for surface in [
        Surface::Cylinder(Cylinder::new(wide, huge).unwrap()),
        Surface::Sphere(Sphere::new(wide, huge).unwrap()),
        Surface::Torus(Torus::new(wide, 2.0 * huge, huge).unwrap()),
        Surface::Cone(Cone::new(wide, huge, 1.0).unwrap()),
        Surface::Plane(Plane::new(wide)),
    ] {
        for (r, z) in [(huge, 0.0), (2.0 * huge, 0.0), (huge, huge), (0.0, 0.0)] {
            let lifted = wide.at(wide.point(0.0, 0.0, z)).unwrap();
            let Ok(c) = Circle::new(lifted, r.max(1.0)) else {
                continue;
            };
            let e = edge(Curve3::Circle(c), (0.0, 2.0 * PI));
            let bx = Bbox3::from_corners(unit * -4e300, unit * 4e300);
            let near = 1e290;
            let apart = edge_off_face(&e, &surface, &bx, None, near, &work);
            // Where the circle comes within `near` it is never apart.
            let least = (0..64)
                .map(|i| closed_distance(&surface, e.curve.eval(f64::from(i) * 0.098)))
                .fold(f64::INFINITY, f64::min);
            assert!(
                !apart || least >= near,
                "{surface:?}: an edge {least:e} from it apart at {r}, {z}"
            );
        }
    }
}

/// A segment longer than about 1.3e154 across the axis of a cylinder: the
/// square of its length across the axis overflows in [`axis_reach`], the
/// parameter of its nearest point to the axis is not a number, `f64::min`
/// drops it, and the least distance from the axis is taken at an end. A
/// line through a cylinder of radius 1, half a unit from its axis, from
/// -1e200 to 1e200, is then proven 1e200 from the cylinder it crosses. (No
/// body of such a size is built in practice; the rule is that a number
/// that is not one never reads as far.)
#[test]
fn a_segment_across_a_cylinder_longer_than_1e154_is_not_proven_apart() {
    let work = Work::new();
    let cylinder = Surface::Cylinder(Cylinder::new(Frame::WORLD, 1.0).unwrap());
    let line = Line::new(Vec3::new(-1e200, 0.5, 0.0), Vec3::X).unwrap();
    let across = edge(Curve3::Line(line), (0.0, 2e200));
    let unit = Vec3::new(1.0, 1.0, 1.0);
    let everything = Bbox3::from_corners(unit * -4e200, unit * 4e200);
    let gap = surface_gap(&cylinder, across.curve.eval(0.0), across.curve.eval(2e200));
    let apart = edge_off_face(&across, &cylinder, &everything, None, 2.0, &work);
    eprintln!("a line across a cylinder at 1e200: the gap {gap:e}, apart {apart}");
    assert!(
        gap <= 0.0 && !apart,
        "a line crossing a cylinder of radius 1 proven {gap:e} from it (apart: {apart})"
    );
}
