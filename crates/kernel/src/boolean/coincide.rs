//! Faces that lie on one another where one is over the other, though their
//! surfaces part beyond them (docs/design/booleans.md › *Faces that lie on
//! one another over a region*).
//!
//! `meet_surfaces` takes two surfaces for one when a grid of one lies on
//! the other everywhere in the box it is asked in. Two freeform faces can
//! lie on one another over the whole of where they overlap while their
//! surfaces, continued past the faces, part: a plate's rim cut from the
//! skin of the plate over it and traced past its ends, the same skin
//! fitted twice over different ranges, a patch and a patch that agrees
//! with it only over the first spans. Inside the box the surfaces are then
//! neither one (the grid finds them apart past the faces) nor two that
//! cross (the distance between them is zero over an area, which the
//! marcher cannot trace), and the pair was refused.
//!
//! What the boolean needs is not that the surfaces are one, but that the
//! *faces* are, wherever one is over the other: then the region they share
//! is bounded by edges of the faces (which the faces beside them imprint,
//! as for coincident planes), and its class is the same or the opposite
//! orientation, as for any coincident pair. That is what [`coincide`]
//! tells, by sampling each freeform face of the pair over its own trimmed
//! parameters, span by span of its surface:
//!
//! - a sample inside its face whose nearest point of the other surface is
//!   inside the other face is *over* the other face;
//! - every sample over the other face must be within a quarter of the
//!   tolerance of it, and the samples between them must not bend away by
//!   more than a quarter more (half the tolerance in all, read from the
//!   second differences of the distance along each row of samples, as the
//!   gap rule reads faces over each other: within half the tolerance they
//!   are one surface);
//! - at least [`EVIDENCE`] samples must be over the other face (an area,
//!   not an edge both share), and their normals must agree throughout or
//!   be opposite throughout.
//!
//! When samples over the other face are within the tolerance and others,
//! also over it, are apart, the faces share a region whose boundary is no
//! edge of either (the surfaces part inside both faces): that is refused,
//! never guessed ([`PARTLY`]). Anything else (too few samples over the
//! other face, a face too large to sample, a side that cannot be told) is
//! no evidence, and the caller keeps the refusal it had.
//!
//! **What can count, first.** Whether a sample is over the other face is
//! two winding numbers (the other face's loops about the sample's foot,
//! its own face's about the sample), dear on a freeform face with long
//! loops: each piece of a loop is halved until it keeps clear of the point,
//! and every step finds a point of the loop on the patch. Only a sample
//! within a quarter of the tolerance of the other surface and further than
//! the tolerance from its own face's boundary can be counted over it (its
//! own face says *on* to a sample nearer its boundary than that, never
//! *in*), and both answers other than "no evidence" need [`EVIDENCE`]
//! counted. So the samples' feet are found first, and where fewer than
//! that many can count over both faces' samples together the answer is no
//! evidence without a winding number asked: the same answer, by the same
//! numbers. A fillet's face against the face it is tangent to along its
//! border lies within the tolerance of it only along that border, on its
//! own boundary: 2^18 samples asked both ways took 17 s and 70 s in the
//! random designs 20838232 and 20827917 (2026-11-25).

use super::freeform::is_freeform;
use super::outline::{Outline, Side};
use super::section::Solid;
use super::{Reason, Stop};
use craft3d_geom::{BezierSpan, RationalBezierPatch, Surface};
use craft3d_math::{Band, Vec3};
use std::sync::Arc;

/// What [`coincide`] found of a pair of faces.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Coincidence {
    /// The faces lie on one another wherever one is over the other; the
    /// value says whether their surfaces' normals agree there.
    Faces(bool),
    /// They lie on one another over part of where one is over the other
    /// and apart over the rest ([`PARTLY`]).
    Partly,
    /// They lie on one another over part of where one is over the other
    /// and between half and twice the tolerance apart over the rest
    /// ([`NEARLY_ON`]): at every sample over the other face and between
    /// them as their second differences read it.
    NearlyOn,
    /// No evidence either way.
    Unknown,
}

pub(super) const PARTLY: Reason = "two faces lie on one another over part of where one is over the other and apart over the rest, so the region they share is bounded by no edge of either (surfaces that part inside both faces)";

/// [`Coincidence::NearlyOn`]. Its last words are those regeneration adds
/// what to do to (`craft3d_regen` › `boolean.rs`: put the faces onto each
/// other within half the tolerance, or at least twice it apart).
///
/// **Why** (2026-12-07, the fourth review of the band's mend, its finding
/// R4-3): a spline wall within the tolerance of a cylinder everywhere,
/// 0.7 tolerances off it over a bump, and ridges one to three tolerances
/// high, were refused in [`PARTLY`]'s words, *apart over the rest*, which
/// is not what they are, and without the advice the kernel's words for
/// faces between half and twice the tolerance apart get.
pub(super) const NEARLY_ON: Reason = "two faces lie on one another over part of where one is over the other and between half and twice the tolerance apart over the rest: neither one surface there nor safely two (at the edge of tolerance)";

/// Samples over the other face, within the tolerance, that make an area.
const EVIDENCE: usize = 16;
/// Samples per span of the surface, each way.
const PER_SPAN: usize = 8;
/// The fewest pieces each way across a face's parameters.
const LEAST: usize = 32;
/// Places along each piece of a face's boundary projected to find the
/// parameters the face spans.
const BORDER_PLACES: usize = 64;
/// The most samples of one face; past this the face is not sampled.
const MOST: usize = 1 << 18;

/// The distances of one row of samples, `NaN` where a sample is not over
/// the other face.
type Row = Vec<f64>;

/// How often a cell between four samples is halved each way at most to
/// bound the face's distance from a plane over it ([`against_plane`]):
/// to a 64th of the cell, where the net of a smooth patch lies within a
/// 4096th of its bend across the cell of it.
const CELL_DEPTH: u32 = 6;
/// The most pieces of cells [`against_plane`] bounds for one face; past
/// that, no evidence.
const CELL_PIECES: usize = 1 << 16;

/// Whether the faces `fa` of `a` and `fb` of `b` lie on one another
/// wherever one is over the other (the module's documentation).
pub(super) fn coincide(
    a: &Solid,
    fa: usize,
    b: &Solid,
    fb: usize,
    tol: f64,
) -> Result<Coincidence, Stop> {
    coincide_within(a, fa, b, fb, tol, Band::of(tol).placed())
}

/// [`coincide`] with a sample counted on the other face within `near` of
/// it (a quarter of the tolerance for [`coincide`]; half of it where a
/// pair the intersection of the surfaces took as one is held to its faces,
/// `section.rs` › `section_with`).
pub(super) fn coincide_within(
    a: &Solid,
    fa: usize,
    b: &Solid,
    fb: usize,
    tol: f64,
    near: f64,
) -> Result<Coincidence, Stop> {
    let (oa, ob) = (a.outline(fa)?, b.outline(fb)?);
    if !(is_freeform(&oa.surface) || is_freeform(&ob.surface)) {
        return Ok(Coincidence::Unknown);
    }
    // The feet of every freeform face's samples, and how many of them can
    // be counted over the other face at most: fewer than the evidence asks
    // for leave no answer but "no evidence" (the module's documentation).
    let mut planned = Vec::with_capacity(2);
    let mut possible = 0_usize;
    for ((own, of_own), (other, of_other)) in [((a, fa), (b, fb)), ((b, fb), (a, fa))] {
        if !is_freeform(&own.outline(of_own)?.surface) {
            continue;
        }
        let Some(found) = feet_within((own, of_own), (other, of_other), tol, near) else {
            return Ok(Coincidence::Unknown);
        };
        possible = possible.saturating_add(found.possible);
        planned.push(((own, of_own), (other, of_other), found));
    }
    if possible < EVIDENCE {
        return Ok(Coincidence::Unknown);
    }
    let mut same = None;
    let mut evidence = 0_usize;
    let mut partly = false;
    // The faces whose samples over the other face part from it by less
    // than twice the tolerance ([`Found::Nearly`]).
    let mut nearly = Vec::new();
    // The samples each way counted over the other face.
    let mut counts = Vec::with_capacity(planned.len());
    for (index, ((own, of_own), (other, of_other), found)) in planned.iter().enumerate() {
        let mut counted = 0;
        match sample((*own, *of_own), (*other, *of_other), found, tol) {
            Found::Over { agree, count } => {
                if same.is_some_and(|s| s != agree) {
                    return Ok(Coincidence::Unknown);
                }
                same = Some(agree);
                evidence += count;
                counted = count;
            }
            Found::Partly => partly = true,
            Found::Nearly => nearly.push(index),
            Found::Nothing => {}
            Found::Unknown => return Ok(Coincidence::Unknown),
        }
        counts.push(counted);
    }
    // Faces that part by less than twice the tolerance wherever a sample
    // near the other face's box is over it, and by more nowhere: none of
    // the samples further than that from its box over it either
    // (`over_from_afar`), else they are apart there.
    if !partly && !nearly.is_empty() {
        for &index in &nearly {
            let far_over =
                planned
                    .get(index)
                    .and_then(|((own, of_own), (other, of_other), found)| {
                        over_from_afar((*own, *of_own), (*other, *of_other), &found.far, tol)
                    });
            if far_over != Some(false) {
                return Ok(Coincidence::Partly);
            }
        }
        return Ok(Coincidence::NearlyOn);
    }
    let answer = match (partly, same) {
        (true, _) => Coincidence::Partly,
        (false, Some(agree)) if evidence >= EVIDENCE => Coincidence::Faces(agree),
        _ => Coincidence::Unknown,
    };
    // Faces that lie on one another wherever one is over the other have
    // no sample over the other face far from it either (`over_from_afar`).
    if let Coincidence::Faces(_) = answer {
        for (((own, of_own), (other, of_other), found), &count) in planned.iter().zip(&counts) {
            match over_from_afar((*own, *of_own), (*other, *of_other), &found.far, tol) {
                Some(false) => {}
                Some(true) if count >= EVIDENCE => return Ok(Coincidence::Partly),
                _ => return Ok(Coincidence::Unknown),
            }
        }
    }
    Ok(answer)
}

/// Whether the faces of the pair `a`, `b`, taken as one surface from the
/// march's grid of samples, are held to each other ([`coincide_within`]):
/// a freeform surface against a plane it may stray from by more than
/// `near` ([`held_to_plane`]), or against a cylinder, a cone, a sphere or
/// a torus, or against a freeform surface unless the two are proven one
/// surface from their nets ([`proven_one`]). Not two analytic ones.
///
/// **Why two freeform surfaces** (2026-12-08, the fourth review of the
/// band's mend, its finding R4-1, `main`'s and 0.3.1's own wrong body):
/// the third review's tube, its wall a quadratic spline on the cylinder
/// r = 5 but for a ridge 0.003 high between two of the grid's lines,
/// against a cylinder whose side is itself a spline of other knots on
/// r = 5 was built as if the ridge were not there (24 wrong bodies of 48,
/// 2.52 allowances off, every check clean) or said to leave nothing where
/// 0.00349 is shared (12). Its samples, eight a span of each face, see
/// the ridge. The copies whose confirmation cost minutes in the cost round
/// (below: copies of an extruded spline face slid along it by a
/// pattern's step) are proven one surface from their nets and are not
/// held, and neither are a face against a part of itself or two faces of
/// one surface of revolution.
///
/// **Why the curved partners** (2026-12-07, the third review of the
/// band's mend, its finding R3-1). Withdrawn from them with the freeform
/// pairs for the cost (below), the confirmation let a wrong body through
/// with every check clean: a tube whose wall is a quadratic spline lying
/// on the cylinder r = 5, but for a ridge 0.003 high between two lines of
/// the march's 9 × 9 grid, against that cylinder was built as if the
/// ridge were not there (the tube less the cylinder 245.047716871, the
/// tube unchanged, where 245.044226981 is true: 2.5 times the allowance).
/// Its own samples, eight a span, see such a ridge. The four designs whose
/// cost withdrew it have no such pair (306 pairs taken as one by the grid:
/// freeform and freeform, plane and plane, cylinder, ball and torus each
/// with its own kind), so it is asked of none of them and their work is
/// the same to the unit (docs/design/booleans.md › *A ridge between the
/// grid's lines on a freeform face that lies on a curved one*).
pub(super) fn held_to_faces(a: &Surface, b: &Surface, near: f64) -> bool {
    let curved = |s: &Surface| match s {
        Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_) => true,
        Surface::Plane(_) | Surface::Bezier(_) | Surface::Nurbs(_) => false,
    };
    held_to_plane(a, b, near)
        || (is_freeform(a) && curved(b))
        || (curved(a) && is_freeform(b))
        || (is_freeform(a) && is_freeform(b) && !proven_one(a, b, near))
}

/// Whether two freeform surfaces are proven one surface from their nets
/// (`craft3d_geom::swept::one_surface_exactly`: one net, one surface of
/// revolution, one extrusion slid along itself), to within an eighth of
/// `near`; two Bézier patches when their nets are one.
fn proven_one(a: &Surface, b: &Surface, near: f64) -> bool {
    match (a, b) {
        (Surface::Nurbs(a), Surface::Nurbs(b)) => {
            craft3d_geom::swept::one_surface_exactly(a, b).is_some_and(|bound| bound <= near / 8.0)
        }
        (Surface::Bezier(a), Surface::Bezier(b)) => {
            let (pa, pb) = (a.control_points(), b.control_points());
            let largest = pa
                .iter()
                .chain(pb.iter())
                .map(|p| p.x.abs().max(p.y.abs()).max(p.z.abs()))
                .fold(0.0_f64, f64::max);
            let bound = craft3d_geom::swept::EXACT * largest;
            (a.degree_u(), a.degree_v()) == (b.degree_u(), b.degree_v())
                && pa.len() == pb.len()
                && bound <= near / 8.0
                && pa
                    .iter()
                    .zip(pb.iter())
                    .all(|(p, q)| p.distance(*q) <= bound)
        }
        _ => false,
    }
}

/// Whether the pair `a`, `b` is a freeform surface and a plane over
/// which the freeform surface may stray, more than `near` from it: the
/// pair whose faces taken as one from a grid of samples are held to each
/// other ([`coincide_within`], between the samples bounded against the
/// plane, [`against_plane`]). `false` for any other pair, and for a
/// freeform surface whose every control point lies within `near` of the
/// plane: with positive weights it is a convex combination of its control
/// points at every parameter, so no point of it is further from the
/// plane than they are, and nothing [`coincide_within`] asks could find
/// the faces apart.
///
/// **Why** (2026-12-04, the cost of the band's mend: four random designs
/// that take 1 to 4 s on `main` took 83 to 567 s). The faces of every
/// pair the march took as one surface from its grid, one of them
/// freeform, were held to each other sample by sample: the foot of each
/// of 27 000 to 55 000 samples a face on the other surface, and two
/// winding numbers each, 9 to 32 s a pair of freeform faces that lie on
/// one surface (copies of one face in a pattern, a body against a part of
/// itself), twelve to twenty-six such pairs a design, where `main` asks
/// nothing. Between two freeform faces that look is samples only, as the
/// march's grid is (its estimate between them is no bound): the dearer
/// samples are not asked there; a bound for those pairs is owed. (Against
/// a curved face they are asked again, [`held_to_faces`].)
fn held_to_plane(a: &Surface, b: &Surface, near: f64) -> bool {
    let (freeform, plane) = match (a, b) {
        (Surface::Plane(plane), other) | (other, Surface::Plane(plane)) if is_freeform(other) => {
            (other, plane)
        }
        _ => return false,
    };
    let (points, weights) = match freeform {
        Surface::Nurbs(n) => (n.control_points().to_vec(), n.weights().to_vec()),
        // (A Bézier patch is polynomial: every weight one.)
        Surface::Bezier(b) => (b.control_points().to_vec(), Vec::new()),
        _ => return false,
    };
    let (origin, normal) = (plane.frame().origin(), plane.frame().z());
    let flat = !points.is_empty()
        && weights.iter().all(|&w| w.is_finite() && w > 0.0)
        && points
            .iter()
            .all(|p| p.is_finite() && (*p - origin).dot(normal).abs() <= near);
    !flat
}

enum Found {
    /// Every sample over the other face is on it: how many there are,
    /// and whether the normals agree.
    Over { agree: bool, count: usize },
    /// At least [`EVIDENCE`] on it and some apart.
    Partly,
    /// [`Found::Partly`], every sample over the other face within twice
    /// the tolerance of it and some further than half of it, and between
    /// the samples as their second differences read it ([`furthest`]).
    Nearly,
    /// None over the other face.
    Nothing,
    /// Cannot be told.
    Unknown,
}

/// The parameters at which `own` is sampled: each span of its surface
/// within `lo..hi` in [`PER_SPAN`] pieces, and at least [`LEAST`] pieces
/// in all.
fn stations(breaks: &[f64], lo: f64, hi: f64) -> Vec<f64> {
    let mut cuts: Vec<f64> = vec![lo];
    cuts.extend(breaks.iter().copied().filter(|&k| k > lo && k < hi));
    cuts.push(hi);
    cuts.dedup();
    let spans = cuts.len().saturating_sub(1).max(1);
    let per = PER_SPAN.max(LEAST.div_ceil(spans));
    let mut out = Vec::new();
    for pair in cuts.windows(2) {
        let [a, b] = pair else { continue };
        for k in 0..per {
            out.push(a + (b - a) * k as f64 / per as f64);
        }
    }
    out.push(hi);
    out
}

/// The knots of a freeform surface along u (`along_u`) or v.
fn knots(surface: &Surface, along_u: bool) -> Vec<f64> {
    match surface {
        Surface::Nurbs(n) => {
            let mut k = if along_u {
                n.knots_u().to_vec()
            } else {
                n.knots_v().to_vec()
            };
            k.dedup();
            k
        }
        _ => Vec::new(),
    }
}

/// The parameters of `own`'s surface that its loops span (the whole
/// domain for a face without loops), within the domain.
fn trimmed(own: &Outline) -> Option<((f64, f64), (f64, f64))> {
    let ((u0, u1), (v0, v1)) = own.surface.domain();
    if own.loops.is_empty() {
        return Some(((u0, u1), (v0, v1)));
    }
    let (mut ulo, mut uhi, mut vlo, mut vhi) = (
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
    );
    for seg in own.loops.iter().flatten() {
        for i in 0..=BORDER_PLACES {
            let p = seg.at(i as f64 / BORDER_PLACES as f64);
            let (u, v) = own.sheet().project(p)?;
            ulo = ulo.min(u);
            uhi = uhi.max(u);
            vlo = vlo.min(v);
            vhi = vhi.max(v);
        }
    }
    // (Grown by a fiftieth, for a boundary that bulges between the
    // places it was projected from.)
    let (pu, pv) = (0.02 * (uhi - ulo), 0.02 * (vhi - vlo));
    let (ulo, uhi) = ((ulo - pu).max(u0), (uhi + pu).min(u1));
    let (vlo, vhi) = ((vlo - pv).max(v0), (vhi + pv).min(v1));
    (ulo < uhi && vlo < vhi).then_some(((ulo, uhi), (vlo, vhi)))
}

/// One sample of a face that may be over the other face: the point, the
/// parameters of its foot on the other surface, the foot, and how far
/// apart they are.
#[derive(Clone, Copy)]
struct Foot {
    p: Vec3,
    at: (f64, f64),
    q: Vec3,
    d: f64,
}

/// The samples of a face ([`feet`]): its stations each way, per sample
/// (row by row, a row per station along u) its [`Foot`] or nothing (a
/// sample not near the other face's box, or with its foot outside the
/// other face's cover), and how many of them can be counted over the
/// other face at most.
struct Feet {
    us: Vec<f64>,
    vs: Vec<f64>,
    feet: Vec<Option<Foot>>,
    possible: usize,
    /// The samples further than twice the tolerance from the other face's
    /// box, whose feet are found only where the pair would otherwise be
    /// taken as lying on one another ([`over_from_afar`]).
    far: Vec<Vec3>,
    /// How near the other face a sample is counted on it.
    near: f64,
}

/// The samples of `face` of `solid` over its trimmed parameters with their
/// feet on the face `of_twin` of `twin`, before any is asked whether it is
/// over that face; `None` where the face cannot be sampled or a foot not
/// found (no evidence, as [`sample`] answered). `possible` counts the
/// samples within a quarter of the tolerance of the other surface and
/// further than the tolerance from their own face's boundary: the most
/// [`sample`] can count (it counts a sample only where its own face says
/// it is *in*, which [`Outline::side`] says only beyond the tolerance from
/// the boundary, the same test as [`Outline::within`]). (What the
/// comparison of 2026-11-25 asks, `coincide_early_review.rs`; the
/// boolean asks [`feet_within`].)
#[cfg(test)]
fn feet(
    (solid, face): (&Solid, usize),
    (twin, of_twin): (&Solid, usize),
    tol: f64,
) -> Option<Feet> {
    feet_within((solid, face), (twin, of_twin), tol, Band::of(tol).placed())
}

/// [`feet`] with a sample counted on the other face within `near` of it.
fn feet_within(
    (solid, face): (&Solid, usize),
    (twin, of_twin): (&Solid, usize),
    tol: f64,
    near: f64,
) -> Option<Feet> {
    let (Ok(own), Ok(other), Some(other_box)) = (
        solid.outline(face),
        twin.outline(of_twin),
        twin.boxes.get(of_twin),
    ) else {
        return None;
    };
    let ((ulo, uhi), (vlo, vhi)) = trimmed(own)?;
    let us = stations(&knots(&own.surface, true), ulo, uhi);
    let vs = stations(&knots(&own.surface, false), vlo, vhi);
    let total = us.len().saturating_mul(vs.len());
    if total > MOST {
        return None;
    }
    let mut feet = Vec::with_capacity(total);
    let mut possible = 0_usize;
    let mut far = Vec::new();
    for &u in &us {
        // A bound in force on the work reached (a pair of faces with a
        // pole held to its own, the operation's): no evidence, and the
        // holder of the bound refuses the pair whatever it gave.
        if craft3d_geom::allowance::exhausted() {
            return None;
        }
        for &v in &vs {
            let p = own.surface.eval(u, v);
            if !p.is_finite() {
                feet.push(None);
                continue;
            }
            // Far from the other face's box it cannot be near the other
            // face, but its foot may still be inside it: over the face
            // and apart from it ([`over_from_afar`]).
            if !other_box.contains(p, Band::of(tol).apart()) {
                far.push(p);
                feet.push(None);
                continue;
            }
            let (pu, pv) = other.sheet().project(p)?;
            let q = other.surface.eval(pu, pv);
            let d = p.distance(q);
            if !d.is_finite() {
                return None;
            }
            // (The other face's cover proves most feet outside it at no
            // cost: a foot further than four tolerances from the face.)
            if !twin.may_hold(of_twin, q, tol) {
                feet.push(None);
                continue;
            }
            if d <= near && !own.within(p, tol) {
                possible += 1;
            }
            feet.push(Some(Foot {
                p,
                at: (pu, pv),
                q,
                d,
            }));
        }
    }
    Some(Feet {
        us,
        vs,
        feet,
        possible,
        far,
        near,
    })
}

/// Whether one of the samples `far` of `face` of `solid` (further than
/// twice the tolerance from the box of the face `of_twin` of `twin`) is
/// over that face: inside its own face, with its foot on the other
/// surface inside the other face. Such a sample is apart from the other
/// face where it is over it, so the two do not lie on one another
/// wherever one is over the other. `None` where it cannot be told (a
/// foot not found, a side not read): no evidence.
///
/// **Why** (2026-12-03, the review of check/boolean-refused-bug, R4).
/// [`feet`] passes over a sample outside the other face's box grown by
/// twice the tolerance, which is right for the evidence (such a sample is
/// not near the other face) but not for its absence: against a plane face,
/// whose box is flat, every sample more than twice the tolerance off the
/// plane was passed over, so a turned spline that lay within the
/// tolerance of a block's face over a band and rose 0.0125 above it
/// inside both faces was taken as lying on the block's face whole, and
/// the intersection was empty.
fn over_from_afar(
    (solid, face): (&Solid, usize),
    (twin, of_twin): (&Solid, usize),
    far: &[Vec3],
    tol: f64,
) -> Option<bool> {
    let (Ok(own), Ok(other)) = (solid.outline(face), twin.outline(of_twin)) else {
        return None;
    };
    let (mut own_drawn, mut other_drawn) = (None, None);
    for &p in far {
        let (pu, pv) = other.sheet().project(p)?;
        let q = other.surface.eval(pu, pv);
        if !q.is_finite() {
            return None;
        }
        // (The cover proves most feet outside the other face at no cost.)
        if !twin.may_hold(of_twin, q, tol) {
            continue;
        }
        match other.side_drawn(
            q,
            Some((pu, pv)),
            tol,
            other_drawn.get_or_insert_with(|| other.draw()).as_mut(),
        ) {
            Ok(Side::In) => {}
            Ok(_) => continue,
            Err(_) => return None,
        }
        match own.side_drawn(
            p,
            None,
            tol,
            own_drawn.get_or_insert_with(|| own.draw()).as_mut(),
        ) {
            Ok(Side::In) => return Some(true),
            Ok(_) => {}
            Err(_) => return None,
        }
    }
    Some(false)
}

fn sample(
    (solid, face): (&Solid, usize),
    (twin, of_twin): (&Solid, usize),
    found: &Feet,
    tol: f64,
) -> Found {
    let (Ok(own), Ok(other)) = (solid.outline(face), twin.outline(of_twin)) else {
        return Found::Unknown;
    };
    let mut rows: Vec<Row> = Vec::with_capacity(found.us.len());
    // Every sample over the other face, near it or not, and the furthest
    // of those that are not.
    let mut rows_over: Vec<Row> = Vec::with_capacity(found.us.len());
    let mut farthest = 0.0_f64;
    let mut agree: Option<bool> = None;
    let (mut count, mut apart) = (0_usize, false);
    let mut feet = found.feet.iter();
    // Each face's loops drawn once, the first time a sample asks, for
    // every sample to be told by ([`Outline::side_drawn`]: the same
    // answers as [`Outline::side`]).
    let (mut own_drawn, mut other_drawn) = (None, None);
    for &u in &found.us {
        let mut row = Vec::with_capacity(found.vs.len());
        let mut row_over = Vec::with_capacity(found.vs.len());
        for &v in &found.vs {
            row.push(f64::NAN);
            row_over.push(f64::NAN);
            let Some(Some(Foot {
                p,
                at: (pu, pv),
                q,
                d,
            })) = feet.next().copied()
            else {
                continue;
            };
            // Only a sample of this face whose foot is inside the other
            // face is over it.
            let near = d <= found.near;
            // Every sample near the other surface is asked whether it is
            // over the other face and how its normal lies there, not only
            // the first few: a fold or a turned patch further on must not
            // be taken for the same orientation.
            let other_side = other.side_drawn(
                q,
                Some((pu, pv)),
                tol,
                other_drawn.get_or_insert_with(|| other.draw()).as_mut(),
            );
            let over = match other_side {
                Ok(Side::In) => {
                    match own.side_drawn(
                        p,
                        Some((u, v)),
                        tol,
                        own_drawn.get_or_insert_with(|| own.draw()).as_mut(),
                    ) {
                        Ok(Side::In) => true,
                        Ok(_) => false,
                        Err(_) => return Found::Unknown,
                    }
                }
                Ok(_) => false,
                Err(_) => return Found::Unknown,
            };
            if !over {
                continue;
            }
            if let Some(last) = row_over.last_mut() {
                *last = d;
            }
            if !near {
                apart = true;
                farthest = farthest.max(d);
                continue;
            }
            if let Some(last) = row.last_mut() {
                *last = d;
            }
            count += 1;
            let (Some(n), Some(m)) = (own.surface.normal(u, v), other.surface.normal(pu, pv))
            else {
                return Found::Unknown;
            };
            let here = n.dot(m) > 0.0;
            if agree.is_some_and(|a| a != here) {
                return Found::Unknown;
            }
            agree = Some(here);
        }
        rows.push(row);
        rows_over.push(row_over);
    }
    if apart {
        let band = Band::of(tol);
        return if count < EVIDENCE {
            Found::Unknown
        } else if farthest > band.same() && furthest(&rows_over) < band.apart() {
            Found::Nearly
        } else {
            Found::Partly
        };
    }
    let Some(agree) = agree else {
        return Found::Nothing;
    };
    // Between the samples: against a plane bounded, from the face's
    // Bézier nets ([`against_plane`]); otherwise read from the samples'
    // second differences ([`between`]).
    match against_plane((solid, face), (twin, of_twin), found, &rows, tol) {
        Some(Bounded::Within) => {}
        Some(Bounded::Apart) if count >= EVIDENCE => return Found::Partly,
        Some(Bounded::Apart | Bounded::Unsure) => return Found::Unknown,
        None => {
            if !between(&rows, tol) {
                return Found::Unknown;
            }
        }
    }
    Found::Over { agree, count }
}

/// What [`against_plane`] found between the samples of a face.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Bounded {
    /// Within half the tolerance of the plane all over every cell whose
    /// four corners are over the other face, and no piece of a cell over
    /// the other face apart from it.
    Within,
    /// A piece of a cell, its middle over the other face, lies further
    /// than half the tolerance from the plane all over.
    Apart,
    /// Neither shown within the pieces allowed.
    Unsure,
}

/// The rational Bézier spans of a freeform surface; `None` for the
/// analytic kinds or where they cannot be made.
fn spans_of(surface: &Surface) -> Option<Arc<Vec<BezierSpan>>> {
    match surface {
        Surface::Nurbs(n) => n.bezier_spans_shared().ok(),
        Surface::Bezier(b) => Some(Arc::new(vec![BezierSpan {
            u: (0.0, 1.0),
            v: (0.0, 1.0),
            patch: RationalBezierPatch::from_bezier(b),
        }])),
        _ => None,
    }
}

/// The part of `patch` (over `[0, 1]²`) over `s` in u and `t` in v, each
/// within `[0, 1]`.
fn cut_to(patch: &RationalBezierPatch, s: (f64, f64), t: (f64, f64)) -> RationalBezierPatch {
    let along_u = if s.1 < 1.0 {
        patch.split_u(s.1).0
    } else {
        patch.clone()
    };
    let along_u = if s.0 > 0.0 && s.1 > 0.0 {
        along_u.split_u(s.0 / s.1).1
    } else {
        along_u
    };
    let along_v = if t.1 < 1.0 {
        along_u.split_v(t.1).0
    } else {
        along_u
    };
    if t.0 > 0.0 && t.1 > 0.0 {
        along_v.split_v(t.0 / t.1).1
    } else {
        along_v
    }
}

/// How far a freeform face lies from the plane the other face is on,
/// between its samples: for every cell of four neighbouring samples one
/// of which is over the other face (`rows`), the face's Bézier net cut
/// to the cell bounds the signed distance of the face from the plane
/// over it (a rational patch with positive weights lies in the convex
/// hull of its net, and the distance from a plane is affine), halved up
/// to [`CELL_DEPTH`] times each way where it does not decide. A cell
/// whose four corners are over the other face must be shown within half
/// the tolerance; in any cell, a piece shown further than that all over
/// whose middle is over the other face is evidence that the faces part
/// there. `None` where the face is not freeform or the other face not on
/// a plane (the caller reads the samples instead).
///
/// **Why** (2026-12-03). [`between`] reads how far the face may stray
/// between samples from their second differences: an estimate, which a
/// ridge narrower than the samples' spacing passes. Against a plane, the
/// commonest face a freeform face is laid on (a block's), the bound costs
/// a few cuts of a net per cell.
fn against_plane(
    (solid, face): (&Solid, usize),
    (twin, of_twin): (&Solid, usize),
    found: &Feet,
    rows: &[Row],
    tol: f64,
) -> Option<Bounded> {
    let (Ok(own), Ok(other)) = (solid.outline(face), twin.outline(of_twin)) else {
        return None;
    };
    let Surface::Plane(plane) = &other.surface else {
        return None;
    };
    let spans = spans_of(&own.surface)?;
    let normal = plane.frame().z();
    let level = plane.frame().origin().dot(normal);
    let same = Band::of(tol).same();
    // The spans in rows along u: `across` of them per row.
    let first_u = spans.first()?.u;
    let across = spans.iter().take_while(|s| s.u == first_u).count();
    if across == 0 || (spans.len() / across).saturating_mul(across) != spans.len() {
        return Some(Bounded::Unsure);
    }
    let rows_u: Vec<(f64, f64)> = spans.iter().step_by(across).map(|s| s.u).collect();
    let cols_v: Vec<(f64, f64)> = spans.iter().take(across).map(|s| s.v).collect();
    let find = |ranges: &[(f64, f64)], x: f64| -> Option<usize> {
        let i = ranges.partition_point(|r| r.1 < x);
        ranges.get(i).filter(|r| r.0 <= x && x <= r.1).map(|_| i)
    };
    let range_of = |patch: &RationalBezierPatch| -> (f64, f64) {
        patch
            .points()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                let d = p.dot(normal) - level;
                (lo.min(d), hi.max(d))
            })
    };
    // Spans whose whole net is within half the tolerance need no cutting.
    let whole: Vec<bool> = spans
        .iter()
        .map(|s| {
            let (lo, hi) = range_of(&s.patch);
            lo >= -same && hi <= same
        })
        .collect();
    // Whether the face at (u, v) is over the other face: inside its own
    // face, its foot on the plane inside the other.
    let over_at = |u: f64, v: f64| -> Option<bool> {
        let p = own.surface.eval(u, v);
        let q = p - normal * (p.dot(normal) - level);
        if !(p.is_finite() && q.is_finite()) {
            return None;
        }
        if !twin.may_hold(of_twin, q, tol) {
            return Some(false);
        }
        match other.side(q, tol) {
            Ok(Side::In) => {}
            Ok(_) => return Some(false),
            Err(_) => return None,
        }
        match own.side(p, tol) {
            Ok(side) => Some(side == Side::In),
            Err(_) => None,
        }
    };
    let mut pieces = 0_usize;
    let mut unsure = false;
    for (i, pair_u) in found.us.windows(2).enumerate() {
        let [u0, u1] = *pair_u else { continue };
        for (j, pair_v) in found.vs.windows(2).enumerate() {
            let [v0, v1] = *pair_v else { continue };
            let corner = |a: usize, b: usize| {
                rows.get(a)
                    .and_then(|r| r.get(b))
                    .is_some_and(|d| !d.is_nan())
            };
            let over = [(i, j), (i + 1, j), (i, j + 1), (i + 1, j + 1)]
                .into_iter()
                .filter(|&(a, b)| corner(a, b))
                .count();
            if over == 0 || !(u1 > u0 && v1 > v0) {
                continue;
            }
            let full = over == 4;
            let (Some(iu), Some(jv)) = (
                find(&rows_u, 0.5 * (u0 + u1)),
                find(&cols_v, 0.5 * (v0 + v1)),
            ) else {
                unsure |= full;
                continue;
            };
            let index = iu * across + jv;
            if whole.get(index).copied().unwrap_or(false) {
                continue;
            }
            let Some(span) = spans.get(index) else {
                unsure |= full;
                continue;
            };
            let (su, sv) = (span.u, span.v);
            let local = |x: f64, (a, b): (f64, f64)| ((x - a) / (b - a)).clamp(0.0, 1.0);
            let piece = cut_to(
                &span.patch,
                (local(u0, su), local(u1, su)),
                (local(v0, sv), local(v1, sv)),
            );
            // The pieces still to bound: the net, its parameters, its depth.
            let mut todo = vec![(piece, (u0, u1), (v0, v1), 0_u32)];
            while let Some((piece, (a, b), (c, d), depth)) = todo.pop() {
                pieces += 1;
                if pieces > CELL_PIECES {
                    return Some(Bounded::Unsure);
                }
                let (lo, hi) = range_of(&piece);
                if !(lo.is_finite() && hi.is_finite()) {
                    unsure |= full;
                    continue;
                }
                if lo >= -same && hi <= same {
                    continue;
                }
                if lo > same || hi < -same {
                    match over_at(0.5 * (a + b), 0.5 * (c + d)) {
                        Some(true) => return Some(Bounded::Apart),
                        // Apart all over, its middle not over the other
                        // face: in a cell of four samples over it,
                        // neither shown.
                        Some(false) | None => unsure |= full,
                    }
                    continue;
                }
                if depth >= CELL_DEPTH {
                    unsure |= full;
                    continue;
                }
                let (m, n) = (0.5 * (a + b), 0.5 * (c + d));
                let (left, right) = piece.split_u(0.5);
                for (half, (x, y)) in [(left, (a, m)), (right, (m, b))] {
                    let (low, high) = half.split_v(0.5);
                    todo.push((low, (x, y), (c, n), depth + 1));
                    todo.push((high, (x, y), (n, d), depth + 1));
                }
            }
        }
    }
    Some(if unsure {
        Bounded::Unsure
    } else {
        Bounded::Within
    })
}

/// True when the distance between the samples stays within half the
/// tolerance: [`furthest`] within it.
fn between(rows: &[Row], tol: f64) -> bool {
    furthest(rows) <= Band::of(tol).same()
}

/// How far the samples `rows` read (`NaN` where a sample is not counted)
/// say the faces are apart at most: the largest sample plus an eighth of
/// the largest second difference along a row or a column of three
/// samples over the other face (the most a function with that second
/// difference rises between two samples above the chord through them).
/// An estimate from the samples, not a bound.
fn furthest(rows: &[Row]) -> f64 {
    let mut most = 0.0_f64;
    let mut bend = 0.0_f64;
    let second = |a: f64, b: f64, c: f64| (a - 2.0 * b + c).abs();
    for (i, row) in rows.iter().enumerate() {
        for (j, &d) in row.iter().enumerate() {
            if d.is_nan() {
                continue;
            }
            most = most.max(d);
            if let (Some(&l), Some(&r)) = (row.get(j.wrapping_sub(1)), row.get(j + 1))
                && !(l.is_nan() || r.is_nan())
            {
                bend = bend.max(second(l, d, r));
            }
            let up = i.checked_sub(1).and_then(|k| rows.get(k)?.get(j)).copied();
            let down = rows.get(i + 1).and_then(|r| r.get(j)).copied();
            if let (Some(l), Some(r)) = (up, down)
                && !(l.is_nan() || r.is_nan())
            {
                bend = bend.max(second(l, d, r));
            }
        }
    }
    most + 0.125 * bend
}

#[cfg(test)]
#[path = "coincide_early_review.rs"]
mod early_review;

#[cfg(test)]
#[path = "coincide_far_review.rs"]
mod far_review;

/// Which pairs of surfaces the march took as one from its grid are held to
/// their faces ([`held_to_faces`]): a freeform surface against a plane it
/// strays from, and against a cylinder, a cone, a sphere and a torus
/// whatever its net (the third review of the band's mend, 2026-12-05, its
/// finding R3-1: withdrawn from the curved partners, the confirmation let
/// a ridge between the grid's lines through on a tube against a
/// cylinder), either way round; not against a plane its net lies within
/// `near` of, not two freeform surfaces, not two analytic ones (the cost
/// of the band's mend, 2026-12-04).
#[cfg(test)]
mod held_review {
    #![allow(clippy::unwrap_used)]

    use super::held_to_faces;
    use craft3d_geom::{BezierPatch, Cone, Cylinder, NurbsSurface, Plane, Sphere, Surface, Torus};
    use craft3d_math::{Frame, Vec3};

    /// A bilinear patch over the unit square of z = 0, its corner (1, 1)
    /// raised by `rise`.
    fn patch(rise: f64) -> BezierPatch {
        BezierPatch::new(
            1,
            1,
            vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(1.0, 1.0, rise),
            ],
        )
        .unwrap()
    }

    #[test]
    fn a_freeform_face_is_held_against_a_plane_it_strays_from_and_against_any_curved_face() {
        let near = 5e-7;
        let frame = Frame::WORLD;
        let plane = Surface::Plane(Plane::new(frame));
        let curved = [
            Surface::Cylinder(Cylinder::new(frame, 5.0).unwrap()),
            Surface::Cone(Cone::new(frame, 5.0, 0.3).unwrap()),
            Surface::Sphere(Sphere::new(frame, 5.0).unwrap()),
            Surface::Torus(Torus::new(frame, 5.0, 1.0).unwrap()),
        ];
        let strays = [
            Surface::Bezier(patch(0.01)),
            Surface::Nurbs(NurbsSurface::from_bezier(&patch(0.01)).unwrap()),
        ];
        let flat = [
            Surface::Bezier(patch(0.0)),
            Surface::Nurbs(NurbsSurface::from_bezier(&patch(0.0)).unwrap()),
        ];
        for free in strays.iter().chain(&flat) {
            for other in &curved {
                assert!(
                    held_to_faces(free, other, near),
                    "{free:?} against {other:?}"
                );
                assert!(
                    held_to_faces(other, free, near),
                    "{other:?} against {free:?}"
                );
            }
        }
        for free in &strays {
            assert!(held_to_faces(free, &plane, near));
            assert!(held_to_faces(&plane, free, near));
        }
        for free in &flat {
            assert!(!held_to_faces(free, &plane, near));
            assert!(!held_to_faces(&plane, free, near));
        }
        for a in strays.iter().chain(&flat) {
            for b in strays.iter().chain(&flat) {
                assert!(!held_to_faces(a, b, near), "{a:?} against {b:?}");
            }
        }
        let analytic: Vec<&Surface> = std::iter::once(&plane).chain(&curved).collect();
        for a in &analytic {
            for b in &analytic {
                assert!(!held_to_faces(a, b, near), "{a:?} against {b:?}");
            }
        }
    }
}
