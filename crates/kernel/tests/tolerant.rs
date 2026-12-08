//! The perturbed-body oracle of tolerant modelling (the decision of
//! 2026-10-18; `docs/design/booleans.md`, Method › *Tolerant operands*).
//!
//! Valid bodies (blocks, cylinders, spheres, tori, a freeform face, a
//! boolean of two of them) are perturbed the way STEP files are: a face's
//! surface moved off its edges, a vertex nudged off its edges' ends, an
//! edge's curve moved off its faces, a curve refitted coarser. Each gap is
//! measured and recorded as the entity's tolerance (`topo::record_edge`,
//! `topo::record_vertex`). Then:
//!
//! - (a) the perturbed body passes `topo::check` with the recorded
//!   tolerances, and fails without them and with a tenth of them, where
//!   the gap is one the check's own places see (a vertex or an edge's end
//!   moved);
//! - (b) a boolean between perturbed bodies is right (its volume within a
//!   bound derived from the tolerances of the boolean of the unperturbed
//!   bodies, and valid with its own table) or refused, never invalid, at
//!   1e-3, 1 and 1e6.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_geom::{Curve3, NurbsCurve};
use craft3d_kernel::KernelError;
use craft3d_kernel::boolean::{BooleanOp, boolean};
use craft3d_kernel::primitives;
use craft3d_math::{Frame, Tolerance, Transform, Vec3, bits_of};
use craft3d_testkit::parallel::map_parallel;
use craft3d_testkit::trimmed;
use craft3d_topo::{
    Body, EdgeId, FaceId, VertexId, check, check_capped, mass_properties, record_edge,
    record_vertex,
};

/// SplitMix64: seeded, the same numbers everywhere.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    /// In `[0, 1)`.
    fn unit(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }

    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }

    fn direction(&mut self) -> Vec3 {
        loop {
            let v = Vec3::new(
                2.0 * self.unit() - 1.0,
                2.0 * self.unit() - 1.0,
                2.0 * self.unit() - 1.0,
            );
            let l = v.length();
            if l > 0.1 && l <= 1.0 {
                return v * (1.0 / l);
            }
        }
    }
}

fn tolerance(scale: f64) -> Tolerance {
    Tolerance {
        linear: 1e-6 * scale,
        angular: 1e-9,
    }
}

fn at(x: f64, y: f64, z: f64, scale: f64) -> Frame {
    Frame::WORLD.at(Vec3::new(x, y, z) * scale).unwrap()
}

/// The first operand: a 2 × 2 × 2 block, or the block less a cylinder
/// through it along x (a boolean of two bodies).
fn first(kind: usize, scale: f64) -> Body {
    let block = primitives::block(
        &at(0.0, 0.0, 0.0, scale),
        2.0 * scale,
        2.0 * scale,
        2.0 * scale,
    )
    .unwrap();
    if kind == 0 {
        return block;
    }
    let along_x = Frame::new(Vec3::new(-0.5, 1.0, 0.8) * scale, Vec3::X, Vec3::Y).unwrap();
    let hole = primitives::cylinder(&along_x, 0.4 * scale, 3.0 * scale).unwrap();
    boolean(&block, &hole, BooleanOp::Subtract, &tolerance(scale))
        .unwrap()
        .body
}

/// The second operand: a cylinder, a sphere, a torus, a freeform face (a
/// block with a NURBS roof) or a block, each through a face of the first.
fn second(kind: usize, scale: f64) -> Body {
    match kind {
        0 => primitives::cylinder(&at(1.1, 0.9, -0.5, scale), 0.6 * scale, 3.0 * scale).unwrap(),
        1 => primitives::sphere(&at(2.1, 1.05, 0.95, scale), 0.8 * scale).unwrap(),
        2 => primitives::torus(&at(0.95, 1.1, 2.05, scale), 0.7 * scale, 0.25 * scale).unwrap(),
        3 => {
            trimmed::domed_block(
                &at(0.6, 0.5, 0.4, scale),
                2.2 * scale,
                1.1 * scale,
                1.2 * scale,
                true,
            )
            .unwrap()
            .body
        }
        _ => primitives::block(
            &at(0.7, 0.6, 0.5, scale),
            1.9 * scale,
            1.8 * scale,
            1.7 * scale,
        )
        .unwrap(),
    }
}

const SECONDS: usize = 5;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Perturbation {
    /// A face's surface moved off its edges.
    FaceMoved,
    /// A vertex moved off the ends of its edges.
    VertexNudged,
    /// An edge's curve moved off its faces (and its ends off its vertices).
    EdgeMoved,
    /// An edge's curve refitted as a coarse cubic spline.
    Refitted,
}

/// The edges a face's loops use.
fn edges_of(body: &Body, face: FaceId) -> Vec<EdgeId> {
    let f = body.face(face).unwrap();
    let mut edges: Vec<EdgeId> = f
        .loops
        .iter()
        .flat_map(|l| body.loop_(*l).unwrap().coedges.iter().map(|c| c.edge))
        .collect();
    edges.sort();
    edges.dedup();
    edges
}

/// `curve` over `range` as a cubic spline through `spans + 1` of its
/// points with its tangents there (piecewise cubic Hermite, C1), on the
/// same parameters: the ends are the curve's, the rest lies off it by the
/// interpolation error.
fn hermite(curve: &Curve3, range: (f64, f64), spans: usize) -> Curve3 {
    let (t0, t1) = range;
    let h = (t1 - t0) / spans as f64;
    let mut points = Vec::new();
    let mut knots = vec![t0; 4];
    for i in 0..spans {
        let (a, b) = (t0 + h * i as f64, t0 + h * (i + 1) as f64);
        let (pa, da) = curve.derivatives(a);
        let (pb, db) = curve.derivatives(b);
        if i == 0 {
            points.push(pa);
        }
        points.push(pa + da * (h / 3.0));
        points.push(pb - db * (h / 3.0));
        points.push(pb);
        if i + 1 < spans {
            knots.extend([b, b, b]);
        }
    }
    knots.extend([t1; 4]);
    Curve3::Nurbs(NurbsCurve::polynomial(3, knots, points).unwrap())
}

/// The farthest of `samples` places of `a` from `b`'s points at the same
/// parameters.
fn apart(a: &Curve3, b: &Curve3, range: (f64, f64)) -> f64 {
    (0..=64)
        .map(|k| {
            let t = range.0 + (range.1 - range.0) * f64::from(k) / 64.0;
            a.eval(t).distance(b.eval(t))
        })
        .fold(0.0, f64::max)
}

/// `body` perturbed twice by up to `gap`, each gap measured and recorded;
/// the perturbations made and whether one of them moved a vertex or an
/// edge's end, which the check's own places see.
fn perturbed(
    body: &Body,
    rng: &mut Rng,
    gap: f64,
    tol: &Tolerance,
    cap: f64,
) -> (Body, Vec<Perturbation>, bool) {
    let mut out = body.clone();
    let mut made = Vec::new();
    let mut seen = false;
    for _ in 0..2 {
        let delta = gap * (0.5 + 0.5 * rng.unit());
        let dir = rng.direction();
        match rng.below(4) {
            0 => {
                let with_loops: Vec<usize> = (0..out.faces.len())
                    .filter(|&f| !out.faces[f].loops.is_empty())
                    .collect();
                if with_loops.is_empty() {
                    continue;
                }
                let face = FaceId(with_loops[rng.below(with_loops.len())] as u32);
                let f = &mut out.faces[face.0 as usize];
                f.surface = f
                    .surface
                    .transformed(&Transform::translation(dir * delta))
                    .unwrap();
                for edge in edges_of(&out, face) {
                    record_edge(&mut out, edge, tol, cap).unwrap();
                }
                made.push(Perturbation::FaceMoved);
            }
            1 if !out.vertices.is_empty() => {
                let v = VertexId(rng.below(out.vertices.len()) as u32);
                out.vertices[v.0 as usize].point += dir * delta;
                record_vertex(&mut out, v, tol, cap).unwrap();
                made.push(Perturbation::VertexNudged);
                seen |= delta > tol.linear;
            }
            2 if !out.edges.is_empty() => {
                let e = EdgeId(rng.below(out.edges.len()) as u32);
                let edge = &mut out.edges[e.0 as usize];
                edge.curve = edge
                    .curve
                    .transformed(&Transform::translation(dir * delta))
                    .unwrap();
                let ends = [edge.start, edge.end];
                record_edge(&mut out, e, tol, cap).unwrap();
                for v in ends {
                    record_vertex(&mut out, v, tol, cap).unwrap();
                }
                made.push(Perturbation::EdgeMoved);
                seen |= delta > tol.linear;
            }
            1 | 2 => continue,
            _ => {
                let curved: Vec<usize> = (0..out.edges.len())
                    .filter(|&e| !matches!(out.edges[e].curve, Curve3::Line(_)))
                    .collect();
                if curved.is_empty() {
                    continue;
                }
                let e = EdgeId(curved[rng.below(curved.len())] as u32);
                let edge = out.edges[e.0 as usize].clone();
                // As coarse as stays within the gap of the curve.
                let mut spans = 1;
                let fit = loop {
                    let fit = hermite(&edge.curve, edge.range, spans);
                    if apart(&fit, &edge.curve, edge.range) <= 0.5 * delta || spans >= 256 {
                        break fit;
                    }
                    spans *= 2;
                };
                out.edges[e.0 as usize].curve = fit;
                record_edge(&mut out, e, tol, cap).unwrap();
                made.push(Perturbation::Refitted);
            }
        }
    }
    (out, made, seen)
}

/// The total length of the body's edges (64 chords each, a little short
/// of it), and its area.
fn sizes(body: &Body) -> (f64, f64) {
    let length = body
        .edges
        .iter()
        .map(|e| {
            let (t0, t1) = e.range;
            (0..64)
                .map(|k| {
                    let t = |k: f64| t0 + (t1 - t0) * k / 64.0;
                    e.curve
                        .eval(t(f64::from(k)))
                        .distance(e.curve.eval(t(f64::from(k + 1))))
                })
                .sum::<f64>()
        })
        .sum::<f64>();
    measured_as_main(body, "a perturbed body");
    (1.1 * length, mass_properties(body).unwrap().area)
}

#[derive(Debug, Default)]
struct Tally {
    bodies: usize,
    perturbations: std::collections::BTreeMap<String, usize>,
    fail_without: usize,
    fail_tenth: usize,
    seen: usize,
    booleans: usize,
    right: usize,
    /// Results that carry a table of their own.
    tolerant: usize,
    /// Results with other shell or face counts than the reference's.
    other_topology: usize,
    refused: std::collections::BTreeMap<String, usize>,
    reference_refused: usize,
    worst_ratio: f64,
}

fn refusal(error: &KernelError) -> String {
    match error {
        KernelError::Unsupported { reason, .. } => (*reason).to_string(),
        KernelError::InvalidBody { .. } => "invalid body (refused)".to_string(),
        other => format!("{other}").chars().take(60).collect(),
    }
}

fn run_case(scale: f64, k: f64, a_kind: usize, b_kind: usize, seed: u64) -> Tally {
    run_case_capped(
        scale,
        k,
        a_kind,
        b_kind,
        seed,
        1000.0 * tolerance(scale).linear,
    )
}

/// [`run_case`] with the gaps recorded under `cap`.
fn run_case_capped(scale: f64, k: f64, a_kind: usize, b_kind: usize, seed: u64, cap: f64) -> Tally {
    let tol = tolerance(scale);
    let gap = k * tol.linear;
    let mut rng = Rng(seed);
    let mut tally = Tally::default();
    let a0 = first(a_kind, scale);
    let b0 = second(b_kind, scale);
    let mut operands = Vec::new();
    for body in [&a0, &b0] {
        let (p, made, seen) = perturbed(body, &mut rng, gap, &tol, cap);
        tally.bodies += 1;
        for m in &made {
            *tally.perturbations.entry(format!("{m:?}")).or_default() += 1;
        }
        // (a) With the recorded tolerances it passes.
        assert_eq!(
            check(&p, &tol),
            Vec::new(),
            "scale {scale}, k {k}, kinds {a_kind}/{b_kind}, seed {seed}: {made:?}"
        );
        let mut bare = p.clone();
        bare.tolerances = Default::default();
        let mut tenth = p.clone();
        for (e, t) in p.tolerances.edges() {
            tenth.set_edge_tolerance(e, t / 10.0).unwrap();
        }
        for (v, t) in p.tolerances.vertices() {
            tenth.set_vertex_tolerance(v, t / 10.0).unwrap();
        }
        let without = !check(&bare, &tol).is_empty();
        let with_tenth = !check(&tenth, &tol).is_empty();
        if seen {
            tally.seen += 1;
            assert!(
                without,
                "scale {scale}, k {k}, seed {seed}: {made:?} passes without"
            );
            assert!(
                with_tenth,
                "scale {scale}, k {k}, seed {seed}: {made:?} passes a tenth"
            );
        }
        tally.fail_without += usize::from(without);
        tally.fail_tenth += usize::from(with_tenth);
        operands.push(p);
    }
    let (a, b) = (&operands[0], &operands[1]);
    let working = a
        .working_tolerance(tol.linear)
        .max(b.working_tolerance(tol.linear));
    let (la, aa) = sizes(&a0);
    let (lb, ab) = sizes(&b0);
    let diagonal = {
        let (bb_a, bb_b) = (a0.bbox().unwrap(), b0.bbox().unwrap());
        let (a_lo, a_hi) = bb_a.corners().unwrap();
        let (b_lo, b_hi) = bb_b.corners().unwrap();
        craft3d_math::Bbox3::from_points([a_lo, a_hi, b_lo, b_hi]).diagonal()
    };
    for op in [BooleanOp::Union, BooleanOp::Subtract, BooleanOp::Intersect] {
        let Ok(reference) = boolean(&a0, &b0, op, &tol) else {
            tally.reference_refused += 1;
            continue;
        };
        let v0 = mass_properties(&reference.body).unwrap().volume;
        tally.booleans += 1;
        match boolean(a, b, op, &tol) {
            Ok(result) => {
                // (b) Never invalid: it passes with its own table...
                assert_eq!(
                    check_capped(&result.body, &tol, cap),
                    Vec::new(),
                    "scale {scale}, k {k}, kinds {a_kind}/{b_kind}, seed {seed}, {op:?}"
                );
                // ... and its tolerances are those it was built at, at most.
                assert!(result.body.working_tolerance(tol.linear) <= working);
                measured_as_main(&result.body, "a boolean of perturbed bodies");
                let v = mass_properties(&result.body).unwrap().volume;
                // The bound, derived. Every point of a perturbed operand
                // is within `W` (the working tolerance) of the unperturbed
                // one's boundary, so each solid differs from its original
                // by at most the shell of half-width `W` about its
                // boundary, `2 W A`, and a boolean's result by at most the
                // sum over both operands (the symmetric difference of the
                // results lies in the union of the operands'). The
                // measure integrates each face over its own surface within
                // its projected boundary (`topo::mass_properties`), so
                // where an edge lies off a face the gap between the faces
                // is a surface the integral leaves out: at most `W` wide
                // along each edge, with `(x - c) · n / 3` at most `D / 3`
                // on it (`c` the middle of the body, inside the box of
                // diagonal `D`): `W L D / 3` over the edges' length `L`.
                // Plus the integrator's own rounding.
                let bound = 2.0 * working * (aa + ab)
                    + working * (la + lb) * diagonal / 3.0
                    + 1e-9 * v0.abs();
                let ratio = (v - v0).abs() / bound;
                tally.worst_ratio = tally.worst_ratio.max(ratio);
                assert!(
                    ratio <= 1.0,
                    "scale {scale}, k {k}, kinds {a_kind}/{b_kind}, seed {seed}, {op:?}: volume {v} against {v0}, bound {bound:e}"
                );
                // Perturbing within the tolerances changes no topology: the
                // result has the reference's shells and faces.
                let counts = |b: &Body| (b.shells.len(), b.faces.len());
                if counts(&result.body) != counts(&reference.body) {
                    tally.other_topology += 1;
                }
                tally.right += 1;
                tally.tolerant += usize::from(result.body.is_tolerant());
                // The same operands give the same body, bit for bit.
                let again = boolean(a, b, op, &tol).unwrap();
                assert_eq!(bits_of(&again.body), bits_of(&result.body));
            }
            Err(error) => {
                *tally.refused.entry(refusal(&error)).or_default() += 1;
            }
        }
    }
    tally
}

#[test]
fn perturbed_bodies_pass_with_their_tolerances_and_booleans_on_them_are_right_or_refused() {
    let mut cases = Vec::new();
    for scale in [1e-3_f64, 1.0, 1e6] {
        for k in [3.0_f64, 30.0, 300.0] {
            for a_kind in 0..2 {
                for b_kind in 0..SECONDS {
                    for s in 0..2u64 {
                        let seed = (scale.to_bits() ^ k.to_bits())
                            .wrapping_mul(31)
                            .wrapping_add((a_kind * 10 + b_kind) as u64 * 1000 + s);
                        cases.push((scale, k, a_kind, b_kind, seed));
                    }
                }
            }
        }
    }
    let tallies = map_parallel(cases, |(scale, k, a, b, seed)| {
        run_case(scale, k, a, b, seed)
    });
    let total = summed(tallies);
    println!("{total:#?}");
    // Most of them are results, not refusals.
    assert!(total.right * 2 > total.booleans, "{total:#?}");
    assert_eq!(total.other_topology, 0, "{total:#?}");
}

/// The tallies of many cases, added up.
fn summed(tallies: Vec<Tally>) -> Tally {
    let mut total = Tally::default();
    for t in tallies {
        total.bodies += t.bodies;
        for (m, n) in t.perturbations {
            *total.perturbations.entry(m).or_default() += n;
        }
        total.fail_without += t.fail_without;
        total.fail_tenth += t.fail_tenth;
        total.seen += t.seen;
        total.booleans += t.booleans;
        total.right += t.right;
        total.tolerant += t.tolerant;
        total.other_topology += t.other_topology;
        for (r, n) in t.refused {
            *total.refused.entry(r).or_default() += n;
        }
        total.reference_refused += t.reference_refused;
        total.worst_ratio = total.worst_ratio.max(t.worst_ratio);
    }
    total
}

/// Gaps of a thousand to ten thousand tolerances, as real files have them
/// (the default cap is 10 000 tolerances since the developer's decision
/// of 2026-12-01; 12 % of the Onshape models of the ABC dataset's first
/// chunk had gaps above 1000): each body perturbed twice by `k` = 1000,
/// 2500 and 4500 tolerances (so that two perturbations of one entity
/// stay within the cap, as 300 did under the cap of 1000 above) and
/// recorded under the default cap. The perturbed bodies pass with their
/// tolerances and fail with a tenth of them, and the booleans on them are
/// right within the bound or refused, never invalid, at 1e-3, 1 and 1e6.
/// The torus is left out: its tube crosses the block's top 5.1e-3 of the
/// scale from the block's side (its outer equator, 0.05 above the top,
/// touches the plane of that side), within these gaps, so a perturbation
/// may carry it across that side, which changes the topology the oracle
/// holds the result to.
#[test]
fn gaps_up_to_the_default_cap_pass_and_booleans_on_them_are_right_or_refused() {
    let mut cases = Vec::new();
    for scale in [1e-3_f64, 1.0, 1e6] {
        for k in [1000.0_f64, 2500.0, 4500.0] {
            for a_kind in 0..2 {
                for b_kind in [0, 1, 3, 4] {
                    for s in 0..2u64 {
                        let seed = (scale.to_bits() ^ k.to_bits())
                            .wrapping_mul(37)
                            .wrapping_add((a_kind * 10 + b_kind) as u64 * 1000 + s);
                        cases.push((scale, k, a_kind, b_kind, seed));
                    }
                }
            }
        }
    }
    let tallies = map_parallel(cases, |(scale, k, a, b, seed)| {
        let cap = craft3d_topo::default_loosest(tolerance(scale).linear);
        run_case_capped(scale, k, a, b, seed, cap)
    });
    let total = summed(tallies);
    println!("{total:#?}");
    assert!(total.seen > 0, "{total:#?}");
    assert!(total.right * 2 > total.booleans, "{total:#?}");
    assert_eq!(total.other_topology, 0, "{total:#?}");
}

#[test]
fn a_boolean_on_an_entity_above_the_cap_is_refused() {
    use craft3d_kernel::boolean::{BooleanOptions, boolean_with};
    let tol = tolerance(1.0);
    let a = first(0, 1.0);
    // An edge 2e-3 off: above a cap of 1e-3 given, built within the
    // default (`DEFAULT_LOOSEST` times the tolerance, 1e-2 since the
    // developer's decision of 2026-12-01; until then 1e-3, and this
    // boolean was refused by default).
    let mut b = second(0, 1.0);
    b.set_edge_tolerance(EdgeId(0), 2e-3).unwrap();
    let capped = |loosest: Option<f64>| BooleanOptions {
        loosest,
        ..Default::default()
    };
    match boolean_with(&a, &b, BooleanOp::Union, &tol, &capped(Some(1e-3))) {
        Err(KernelError::ToleranceAboveCap { tolerance, cap, .. }) => {
            assert_eq!((tolerance, cap), (2e-3, 1e-3));
        }
        other => panic!("{other:?}"),
    }
    let made = boolean(&a, &b, BooleanOp::Union, &tol).unwrap();
    assert!(made.body.is_tolerant());
    // An edge at twice the default cap is refused by default, and built
    // under a cap that holds it.
    let cap = craft3d_topo::default_loosest(tol.linear);
    let mut c = second(0, 1.0);
    c.set_edge_tolerance(EdgeId(0), 2.0 * cap).unwrap();
    match boolean(&a, &c, BooleanOp::Union, &tol) {
        Err(KernelError::ToleranceAboveCap {
            tolerance,
            cap: refused_at,
            ..
        }) => {
            assert_eq!((tolerance, refused_at), (2.0 * cap, cap));
        }
        other => panic!("{other:?}"),
    }
    let made = boolean_with(&a, &c, BooleanOp::Union, &tol, &capped(Some(4.0 * cap))).unwrap();
    assert!(made.body.is_tolerant());
}

#[test]
fn exact_operands_give_an_exact_result() {
    let tol = tolerance(1.0);
    let made = boolean(&first(0, 1.0), &second(0, 1.0), BooleanOp::Subtract, &tol).unwrap();
    assert!(!made.body.is_tolerant());
}

/// The probe of the review of 2026-10-21: an operand whose gap no entity
/// records is invalid, and stays so when the other operand is loose (the
/// working tolerance must not hide it).
#[test]
fn an_unrecorded_gap_in_an_operand_is_refused_beside_a_loose_one() {
    let tol = tolerance(1.0);
    let mut a = first(0, 1.0);
    a.set_edge_tolerance(EdgeId(0), 1e-4).unwrap();
    assert_eq!(check(&a, &tol), Vec::new());
    let mut b = second(0, 1.0);
    let f = &mut b.faces[1];
    f.surface = f
        .surface
        .transformed(&Transform::translation(Vec3::new(0.0, 0.0, 5e-5)))
        .unwrap();
    assert!(!check(&b, &tol).is_empty());
    let exact = first(0, 1.0);
    for (x, y) in [(&exact, &b), (&a, &b), (&b, &a)] {
        match boolean(x, y, BooleanOp::Union, &tol) {
            Err(KernelError::InvalidBody { operation, .. }) => {
                assert!(operation.contains("operand"), "{operation}");
            }
            other => panic!("{:?}", other.map(|r| r.raised)),
        }
    }
}

/// New entities get a tolerance only where they need one, measured: a row
/// of cuts on a block with one loose face does not spread looseness to
/// what the cuts make away from it.
#[test]
fn looseness_does_not_spread_through_a_row_of_booleans() {
    let tol = tolerance(1.0);
    let cap = 1000.0 * tol.linear;
    let mut body = first(0, 1.0);
    // The top face moved 3e-4 off its four edges, recorded.
    let top = (0..body.faces.len())
        .max_by(|&x, &y| {
            let z = |f: usize| {
                let e = &body.edges[edges_of(&body, FaceId(f as u32))[0].0 as usize];
                e.curve.eval(e.range.0).z + e.curve.eval(e.range.1).z
            };
            z(x).total_cmp(&z(y))
        })
        .unwrap();
    let f = &mut body.faces[top];
    f.surface = f
        .surface
        .transformed(&Transform::translation(Vec3::new(0.0, 0.0, 3e-4)))
        .unwrap();
    for edge in edges_of(&body, FaceId(top as u32)) {
        record_edge(&mut body, edge, &tol, cap).unwrap();
    }
    let loose = |b: &Body| b.tolerances.edges().count() + b.tolerances.vertices().count();
    let start = loose(&body);
    assert_eq!(start, 8);
    // Sixteen holes: eight from below that stop short of the top, eight
    // through the top (whose circles lie on the moved plane exactly).
    for i in 0..16 {
        let (x, y) = (0.3 + 0.2 * f64::from(i % 8), 0.5 + f64::from(i / 8));
        let (z, h) = if i < 8 { (-0.5, 1.5) } else { (1.0, 1.5) };
        let tool = primitives::cylinder(&at(x, y, z, 1.0), 0.07, h).unwrap();
        let made = boolean(&body, &tool, BooleanOp::Subtract, &tol).unwrap();
        assert_eq!(check(&made.body, &tol), Vec::new());
        // Whatever it was given is reported, and is not more than the
        // body's largest.
        for r in &made.raised {
            assert!(r.tolerance <= body.working_tolerance(tol.linear));
        }
        body = made.body;
        assert!(body.working_tolerance(tol.linear) <= 3.375e-4 * 1.0001);
    }
    // The four edges of the top and their vertices are still the only
    // loose entities; the holes' edges and vertices are exact.
    assert_eq!(loose(&body), start, "{:?}", body.tolerances);
}

/// The measure reads `body` as it did before the shared foot, to the bit
/// (2026-12-07, docs/design/topology.md › *The measure's foot*): the
/// earlier probe of the measure's boundary nodes on main found nodes that
/// are not their feet in this file's bodies (borders, poles, loose edges
/// within their tolerance), and the shared foot replaces none of them.
/// Main's reading is `topo::measured_as_before`, the projection's point
/// wherever it lies; the file's own pins and closed forms hold the values.
#[track_caller]
fn measured_as_main(body: &Body, what: &str) {
    let bits = |m: craft3d_topo::MassProperties| (m.area.to_bits(), m.volume.to_bits());
    let now = craft3d_topo::mass_properties(body).map(bits);
    let then = craft3d_topo::measured_as_before(|| craft3d_topo::mass_properties(body)).map(bits);
    assert_eq!(now, then, "{what}: the shared foot moved the measure");
}
