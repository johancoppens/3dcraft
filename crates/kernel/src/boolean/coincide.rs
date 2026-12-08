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

use super::chart::Drawn;
use super::freeform::is_freeform;
use super::outline::{Outline, Side};
use super::section::Solid;
use super::{Reason, Stop};
use craft3d_geom::{BezierSpan, Curve3, NurbsCurve, NurbsSurface, RationalBezierPatch, Surface};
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

/// Why two faces the intersection took as one surface from a grid of
/// samples, held to each other ([`held_to_faces`]), are refused where
/// holding them gave no evidence either way ([`held_answer`]).
pub(super) const HELD_UNSURE: Reason = "two faces taken as lying on one another could not be held to each other point by point: too few of the points looked at could be compared with the other face, or what they read there could not be told, so whether the faces part between the points looked at first is not known";

/// What a pair of faces held to each other ([`held_to_faces`]) gives for
/// what [`coincide_within`] found: on, or refused in the words of what was
/// found. No evidence either way is refused too ([`HELD_UNSURE`]).
///
/// **Why** (2026-12-08, the review of spline-on-spline: the answers of a
/// held pair that leave the grid's word standing): until then no evidence
/// left the faces taken as one, as the grid had them, and a ridge the
/// samples did not compare would have been built as if it were not there.
/// Counted at each place `coincide_within` answers no evidence (feet not
/// placed, fewer samples near the other face than make an area, the
/// normals agreeing one way and not the other, a sample not read, too
/// little evidence, a sample far from the other face's box not told) over
/// the review's 726 booleans, the family in `boolean_spline_on_spline.rs`,
/// `boolean_coincident_band.rs`, the boolean corpus, the engine's
/// benchmark and the repository's models (probe
/// `check/spline-on-spline-unknown-probe`, never merged; Checks
/// 48152551699 and 48152561615): never, for any kind. So none is known to
/// be right or wrong, and none is left open.
pub(super) fn held_answer(found: Coincidence) -> Result<(), Reason> {
    match found {
        Coincidence::Faces(_) => Ok(()),
        Coincidence::Partly => Err(PARTLY),
        // (Within twice the tolerance where they part: the words of the
        // edge of tolerance, with what to do.)
        Coincidence::NearlyOn => Err(NEARLY_ON),
        Coincidence::Unknown => Err(HELD_UNSURE),
    }
}

/// Samples over the other face, within the tolerance, that make an area.
const EVIDENCE: usize = 16;
/// Samples per span of the surface, each way.
const PER_SPAN: usize = 8;
/// The fewest pieces each way across a face's parameters.
const LEAST: usize = 32;
/// Places along each piece of a face's boundary projected to find the
/// parameters the face spans.
const BORDER_PLACES: usize = 64;
/// The most samples of one face; past this it is sampled more thinly
/// ([`FLOOR_PER_SPAN`]), and past that not at all.
const MOST: usize = 1 << 18;
/// The fewest samples a span each way a face is thinned to where eight
/// would pass [`MOST`]: a ridge three spans wide still has six samples
/// across.
const FLOOR_PER_SPAN: usize = 2;

/// Why two faces the intersection took as one surface from a grid of
/// samples, held to each other, are refused where one of them is too finely
/// divided to be sampled ([`too_finely_divided`]).
pub(super) const TOO_FINE: Reason = "two faces taken as lying on one another could not be compared point by point: a curved face among them is divided into so many spans that even two samples a span pass what one comparison may ask, so whether the faces part between the points looked at first is not known; the same face drawn with fewer spans (or split into smaller faces) may be joined, cut or intersected";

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
    coincide_within(a, fa, b, fb, tol, Band::of(tol).placed(), false)
}

/// [`coincide`] with a sample counted on the other face within `near` of
/// it (a quarter of the tolerance for [`coincide`]; half of it where a
/// pair the intersection of the surfaces took as one is held to its faces,
/// `section.rs` › `section_with`). `held`: the pair is held to its faces,
/// and a face too finely divided to be sampled refuses it ([`TOO_FINE`])
/// rather than answer no evidence, which would leave the grid's word.
pub(super) fn coincide_within(
    a: &Solid,
    fa: usize,
    b: &Solid,
    fb: usize,
    tol: f64,
    near: f64,
    held: bool,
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
        // Held to each other, a face that cannot be sampled is no
        // evidence that the faces lie on one another (until 2026-12-08 the
        // grid's word stood: a ridge on a spline face of a thousand spans
        // was built wrong, the review of spline-on-spline, R1-1).
        if held && too_finely_divided(own.outline(of_own)?) {
            return Err(Stop::of(TOO_FINE));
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
/// in all. (The early review's comparison asks it; the boolean asks
/// [`sample_stations`].)
#[cfg(test)]
fn stations(breaks: &[f64], lo: f64, hi: f64) -> Vec<f64> {
    stations_per(breaks, lo, hi, PER_SPAN)
}

/// [`stations`] with `per_span` samples a span (at least [`LEAST`] pieces
/// across).
fn stations_per(breaks: &[f64], lo: f64, hi: f64, per_span: usize) -> Vec<f64> {
    let mut cuts: Vec<f64> = vec![lo];
    cuts.extend(breaks.iter().copied().filter(|&k| k > lo && k < hi));
    cuts.push(hi);
    cuts.dedup();
    let spans = cuts.len().saturating_sub(1).max(1);
    let per = per_span.max(LEAST.div_ceil(spans));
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
    let (us, vs) = sample_stations(own)?;
    let total = us.len().saturating_mul(vs.len());
    let mut feet = Vec::with_capacity(total);
    let mut possible = 0_usize;
    let mut far = Vec::new();
    // On a spline surface a sample's foot is first walked to from the foot
    // of the sample before it along its row, or, for a row's first, from
    // the foot of the row's first before it (`Surface::project_from`: a few
    // steps, where the search of the surface's index from scratch costs
    // some twenty microseconds), and taken where it lands within `near` of
    // the sample, the foot of a sample that lies on the other surface
    // (2026-12-08, the price of holding two spline faces to each other:
    // random design 20787031's feet took 32 s of its 176 so). A walk
    // settles where the sample's offset is square to the surface, at the
    // nearest point about there; elsewhere the search from scratch, as
    // before.
    let walk = is_freeform(&other.surface);
    // Every point of a face that is the whole of its surface's patch is in
    // it or on its boundary, so its cover holds every foot on the surface
    // ([`whole_patch`]): the cover is not asked (it counted some 180 units
    // a foot on a spline face of a thousand spans).
    let other_whole = whole_patch(other);
    let mut row_first: Option<(f64, f64)> = None;
    for &u in &us {
        // A bound in force on the work reached (a pair of faces with a
        // pole held to its own, the operation's): no evidence, and the
        // holder of the bound refuses the pair whatever it gave.
        if craft3d_geom::allowance::exhausted() {
            return None;
        }
        let mut before = row_first;
        let mut first = true;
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
            let walked = before
                .filter(|_| walk)
                .and_then(|start| other.surface.project_from(p, start).ok())
                .map(|(pu, pv)| ((pu, pv), other.surface.eval(pu, pv)))
                .filter(|(_, q)| p.distance(*q) <= near);
            let ((pu, pv), q) = match walked {
                Some(found) => found,
                None => {
                    let (pu, pv) = other.sheet().project(p)?;
                    ((pu, pv), other.surface.eval(pu, pv))
                }
            };
            let d = p.distance(q);
            if !d.is_finite() {
                return None;
            }
            before = Some((pu, pv));
            if first {
                row_first = before;
                first = false;
            }
            // (The other face's cover proves most feet outside it at no
            // cost: a foot further than four tolerances from the face.)
            if !other_whole && !twin.may_hold(of_twin, q, tol) {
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

/// Whether `own` has so many spans that even [`FLOOR_PER_SPAN`] samples a
/// span each way pass [`MOST`]: it cannot be held to another face sample by
/// sample ([`coincide_within`]).
fn too_finely_divided(own: &Outline) -> bool {
    trimmed(own).is_some() && sample_stations(own).is_none()
}

/// The stations of `own`'s samples each way over its trimmed parameters:
/// eight a span, thinned to four and then to two where that many would
/// pass [`MOST`] (2026-12-08: past it a face was not sampled at all, and
/// two faces the grid took as one were left as one: the review of
/// spline-on-spline, R1-1); `None` where even two a span pass it, or the
/// face's parameters are not known.
fn sample_stations(own: &Outline) -> Option<(Vec<f64>, Vec<f64>)> {
    let ((ulo, uhi), (vlo, vhi)) = trimmed(own)?;
    let (ku, kv) = (knots(&own.surface, true), knots(&own.surface, false));
    [PER_SPAN, PER_SPAN / 2, FLOOR_PER_SPAN]
        .into_iter()
        .map(|per| {
            (
                stations_per(&ku, ulo, uhi, per),
                stations_per(&kv, vlo, vhi, per),
            )
        })
        .find(|(us, vs)| us.len().saturating_mul(vs.len()) <= MOST)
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
    let (own_whole, other_whole) = (whole_patch(own), whole_patch(other));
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
        match side_in(other, other_whole, q, Some((pu, pv)), tol, &mut other_drawn) {
            Ok(Side::In) => {}
            Ok(_) => continue,
            Err(_) => return None,
        }
        match side_in(own, own_whole, p, None, tol, &mut own_drawn) {
            Ok(Side::In) => return Some(true),
            Ok(_) => {}
            Err(_) => return None,
        }
    }
    Some(false)
}

/// Where `p`, a point of the face `outline`'s surface (at `params` on it,
/// when known), lies with respect to the face's loops: what
/// [`Outline::side_drawn`] says, with the loops drawn the first time it is
/// asked (`drawn`). For a face that is the whole of its surface's patch
/// (`whole`, [`whole_patch`]) the same answer without a winding: on the
/// boundary within the tolerance of a loop, as there, and inside
/// elsewhere, where every point of the patch is.
fn side_in(
    outline: &Outline,
    whole: bool,
    p: Vec3,
    params: Option<(f64, f64)>,
    tol: f64,
    drawn: &mut Option<Option<Drawn>>,
) -> Result<Side, Reason> {
    if whole {
        return Ok(if outline.within(p, tol) {
            Side::On
        } else {
            Side::In
        });
    }
    outline.side_drawn(
        p,
        params,
        tol,
        drawn.get_or_insert_with(|| outline.draw()).as_mut(),
    )
}

/// Whether the face `outline` is the whole of its spline surface's patch,
/// shown from the nets: every piece of its loops is a border row of the
/// surface's net as a set of points (a spline run over the whole of its
/// own domain, of the same degree, its knots those of the row's direction
/// up to a change of scale and origin, either way along it, its control
/// points within [`craft3d_geom::swept::EXACT`] times the net's largest
/// coordinate of the row's and its weights in proportion to them, [`is_row`];
/// a line whose segment the row runs along, [`is_straight_row`]; a piece
/// of a circle the row's arcs are exactly, [`is_circle_row`]), one piece a border,
/// and every border has its piece but where the surface closes (the rows
/// at the two ends of a direction one: a seam) or pinches (a row that is
/// one point: a pole). A face so bounded is the patch: every point of
/// the surface off its loops is inside it ([`side_in`]). The faces of a
/// spline extruded, turned or lofted and of the copies of such a face are
/// such faces until a boolean cuts them. `false` where that is not shown
/// (knots not clamped at the ends, a border in two pieces, a piece that
/// is not a spline).
///
/// **Why** (2026-12-08, the price of holding two spline faces to each
/// other, `held_to_faces`): random design 20787920's copies of a ring
/// strip turned about its axis by a pattern are not drawn (the chart's
/// bound over the whole surface is set by the strip's height and asks
/// for twice the stretches allowed along its rims), and told the long
/// way their samples cost 100 s of its 103.
fn whole_patch(outline: &Outline) -> bool {
    let Surface::Nurbs(net) = &outline.surface else {
        return false;
    };
    whole_patch_of(net, &outline.loops)
}

/// [`whole_patch`] for the net `net` and the loops `loops`.
fn whole_patch_of(net: &NurbsSurface, loops: &[Vec<super::outline::Seg>]) -> bool {
    let (count_u, count_v) = net.counts();
    let (degree_u, degree_v) = net.degrees();
    let (points, weights) = (net.control_points(), net.weights());
    let Some(total) = count_u.checked_mul(count_v) else {
        return false;
    };
    if count_u < 2 || count_v < 2 || points.len() != total || weights.len() != total {
        return false;
    }
    if !(clamped(net.knots_u(), degree_u) && clamped(net.knots_v(), degree_v)) {
        return false;
    }
    let largest = points
        .iter()
        .map(|p| p.x.abs().max(p.y.abs()).max(p.z.abs()))
        .fold(0.0_f64, f64::max);
    let bound = craft3d_geom::swept::EXACT * largest;
    if !(bound.is_finite() && bound > 0.0) {
        return false;
    }
    // The border rows, as indices into the net: u at its start and end
    // (along v), v at its start and end (along u).
    let rows: [Vec<usize>; 4] = [
        (0..count_v).collect(),
        (0..count_v).map(|j| (count_u - 1) * count_v + j).collect(),
        (0..count_u).map(|i| i * count_v).collect(),
        (0..count_u).map(|i| i * count_v + count_v - 1).collect(),
    ];
    let point = |i: usize| points.get(i).copied();
    let weight = |i: usize| weights.get(i).copied();
    let same_rows = |a: &[usize], b: &[usize]| {
        a.len() == b.len()
            && a.iter().zip(b).all(|(&i, &j)| {
                matches!((point(i), point(j)), (Some(p), Some(q)) if p.distance(q) <= bound)
            })
            && proportional(
                &a.iter().filter_map(|&i| weight(i)).collect::<Vec<_>>(),
                &b.iter().filter_map(|&j| weight(j)).collect::<Vec<_>>(),
            )
    };
    let one_point = |row: &[usize]| {
        let Some(first) = row.first().and_then(|&i| point(i)) else {
            return false;
        };
        row.iter()
            .all(|&i| point(i).is_some_and(|p| p.distance(first) <= bound))
    };
    let (seam_u, seam_v) = (same_rows(&rows[0], &rows[1]), same_rows(&rows[2], &rows[3]));
    let needed = [
        !seam_u && !one_point(&rows[0]),
        !seam_u && !one_point(&rows[1]),
        !seam_v && !one_point(&rows[2]),
        !seam_v && !one_point(&rows[3]),
    ];
    let mut matched = [false; 4];
    for seg in loops.iter().flatten() {
        let is_border = |row: &[usize], b: usize| match &seg.curve {
            Curve3::Nurbs(curve) => {
                // The piece runs over the whole of its curve's domain.
                let (d0, d1) = curve.domain();
                let (r0, r1) = (seg.range.0.min(seg.range.1), seg.range.0.max(seg.range.1));
                let slack = 1e-12 * (d1 - d0).abs();
                let (knots, degree) = if b < 2 {
                    (net.knots_v(), degree_v)
                } else {
                    (net.knots_u(), degree_u)
                };
                (r0 - d0).abs() <= slack
                    && (r1 - d1).abs() <= slack
                    && is_row(curve, row, (knots, degree), &point, &weight, bound)
            }
            Curve3::Line(_) => {
                let ends = (seg.curve.eval(seg.range.0), seg.curve.eval(seg.range.1));
                is_straight_row(ends, row, &point, &weight, bound)
            }
            Curve3::Circle(circle) => {
                let (knots, degree) = if b < 2 {
                    (net.knots_v(), degree_v)
                } else {
                    (net.knots_u(), degree_u)
                };
                let ends = (seg.curve.eval(seg.range.0), seg.curve.eval(seg.range.1));
                is_circle_row(
                    circle,
                    (seg.range, ends),
                    row,
                    (knots, degree),
                    &point,
                    &weight,
                    bound,
                )
            }
            Curve3::Ellipse(_) => false,
        };
        let Some(border) = (0..4).find(|&b| {
            needed.get(b) == Some(&true)
                && matched.get(b) == Some(&false)
                && rows.get(b).is_some_and(|row| is_border(row, b))
        }) else {
            return false;
        };
        if let Some(m) = matched.get_mut(border) {
            *m = true;
        }
    }
    needed == matched
}

/// Whether a straight piece from `ends.0` to `ends.1` is the border row
/// `row` of a net as a set of points: every control point of the row
/// within `bound` of the line through the ends, running along it one way
/// from one end to the other (each no further along than the next), the
/// row's first and last points the piece's ends (either way round), and
/// the weights positive. A curve with positive weights lies in the hull of
/// its control points, which is then the segment between its ends, and it
/// begins and ends there: it is the segment, as the piece is. (The sides
/// of an extruded spline face are such pieces, lines, where its net's rows
/// across are splines of degree one or more.)
fn is_straight_row(
    ends: (Vec3, Vec3),
    row: &[usize],
    point: &dyn Fn(usize) -> Option<Vec3>,
    weight: &dyn Fn(usize) -> Option<f64>,
    bound: f64,
) -> bool {
    let points: Vec<Vec3> = row.iter().filter_map(|&i| point(i)).collect();
    let (Some(&first), Some(&last)) = (points.first(), points.last()) else {
        return false;
    };
    if points.len() != row.len()
        || !row
            .iter()
            .all(|&i| weight(i).is_some_and(|w| w.is_finite() && w > 0.0))
    {
        return false;
    }
    let same_way = first.distance(ends.0) <= bound && last.distance(ends.1) <= bound;
    let other_way = first.distance(ends.1) <= bound && last.distance(ends.0) <= bound;
    let length = first.distance(last);
    if !((same_way || other_way) && length.is_finite() && length > bound) {
        return false;
    }
    let along = (last - first) * (1.0 / length);
    let mut before = f64::NEG_INFINITY;
    for &p in &points {
        let t = (p - first).dot(along);
        let off = (p - first - along * t).length();
        if !(off <= bound && t >= before - bound && t >= -bound && t <= length + bound) {
            return false;
        }
        before = before.max(t);
    }
    true
}

/// Whether a piece of `circle` over `range` (its angles), from `ends.0` to
/// `ends.1`, is the border row `row` of a net (knots and degree along it
/// `along`) as a set of points: the row a rational quadratic spline each
/// of whose Bezier pieces is an arc of the circle, exactly as an arc is
/// written (its ends on the circle, in its plane, its middle point where
/// the tangents at the ends meet, the middle weight the cosine of half
/// the arc's angle times the geometric mean of the end weights), the arcs
/// each less than half a turn and all turning one way round, the row's
/// first and last points the piece's ends (either way round) and its arcs'
/// angles adding up to the piece's: then the row runs along the circle
/// from one end of the piece to the other the same way round, and is the
/// piece. Points within `bound` (the net's rounding), the cosines to 1e-9.
/// (The rims of a face a revolution makes of a spline, `revolve`, are such
/// pieces, circles, and its net's rows there such splines.)
fn is_circle_row(
    circle: &craft3d_geom::Circle,
    (range, ends): ((f64, f64), (Vec3, Vec3)),
    row: &[usize],
    (knots, degree): (&[f64], usize),
    point: &dyn Fn(usize) -> Option<Vec3>,
    weight: &dyn Fn(usize) -> Option<f64>,
    bound: f64,
) -> bool {
    use craft3d_math::Portable;
    if degree != 2 {
        return false;
    }
    let points: Vec<Vec3> = row.iter().filter_map(|&i| point(i)).collect();
    let weights: Vec<f64> = row.iter().filter_map(|&i| weight(i)).collect();
    if points.len() != row.len() || weights.len() != row.len() {
        return false;
    }
    let (Some(&first), Some(&last)) = (points.first(), points.last()) else {
        return false;
    };
    let same_way = first.distance(ends.0) <= bound && last.distance(ends.1) <= bound;
    let other_way = first.distance(ends.1) <= bound && last.distance(ends.0) <= bound;
    if !(same_way || other_way) {
        return false;
    }
    let Ok(spline) = NurbsCurve::new(2, knots.to_vec(), points, weights) else {
        return false;
    };
    let frame = circle.frame();
    let (centre, normal, radius) = (frame.origin(), frame.z(), circle.radius());
    let mut turned = 0.0_f64;
    let mut sense = 0.0_f64;
    for (_, piece) in spline.bezier_pieces() {
        let [(p0, w0), (p1, w1), (p2, w2)] = piece.as_slice() else {
            return false;
        };
        let (a, b) = (*p0 - centre, *p2 - centre);
        let in_plane = [*p0, *p1, *p2]
            .iter()
            .all(|p| (*p - centre).dot(normal).abs() <= bound);
        if !(in_plane
            && (a.length() - radius).abs() <= bound
            && (b.length() - radius).abs() <= bound)
        {
            return false;
        }
        let cos = a.dot(b) / (radius * radius);
        let turn = a.cross(b).dot(normal);
        let half = ((1.0 + cos) * 0.5).max(0.0).sqrt();
        if !(cos > -1.0 + 1e-9 && half > 0.0 && turn.is_finite() && turn != 0.0) {
            return false;
        }
        if sense == 0.0 {
            sense = turn.signum();
        } else if turn.signum() != sense {
            return false;
        }
        let Some(towards) = (a + b).normalized() else {
            return false;
        };
        let corner = centre + towards * (radius / half);
        let mean = (w0 * w2).sqrt();
        if !(p1.distance(corner) <= bound / half
            && mean.is_finite()
            && mean > 0.0
            && (w1 / mean - half).abs() <= 1e-9)
        {
            return false;
        }
        turned += (turn.abs() / (radius * radius)).patan2(cos);
    }
    // The row turns the way the piece runs (counter-clockwise about the
    // circle's normal from its range's start, the circle's own way) where
    // it starts at the piece's start, the other way where it starts at its
    // end: else it could be the other arc between the same ends (the review
    // of spline-on-spline, R1-8). A whole circle has its ends together.
    let whole = ends.0.distance(ends.1) <= bound;
    let forward = (range.1 >= range.0) == (sense > 0.0);
    (turned - (range.1 - range.0).abs()).abs() <= 1e-9
        && (whole || (same_way && forward) || (other_way && !forward))
}

/// Whether `knots` hold the degree's count of equal knots at each end.
fn clamped(knots: &[f64], degree: usize) -> bool {
    let n = knots.len();
    let Some(ends) = degree.checked_add(1) else {
        return false;
    };
    let (Some(first), Some(last)) = (knots.first(), knots.last()) else {
        return false;
    };
    n >= 2 * ends
        && knots
            .get(..ends)
            .is_some_and(|s| s.iter().all(|k| k == first))
        && knots
            .get(n - ends..)
            .is_some_and(|s| s.iter().all(|k| k == last))
}

/// Whether the weights `b` are `a`'s times one positive factor, to a
/// relative [`craft3d_geom::swept::EXACT`].
fn proportional(a: &[f64], b: &[f64]) -> bool {
    let (Some(&a0), Some(&b0)) = (a.first(), b.first()) else {
        return false;
    };
    let ratio = b0 / a0;
    a.len() == b.len()
        && ratio.is_finite()
        && ratio > 0.0
        && a.iter().zip(b).all(|(&x, &y)| {
            x.is_finite()
                && x > 0.0
                && (y - ratio * x).abs() <= craft3d_geom::swept::EXACT * y.abs()
        })
}

/// Whether `curve` is the border row `row` of a net whose knots and degree
/// along the row are `along`: the same degree, the knots up to a change of
/// scale and origin, the control points within `bound` of the row's and
/// the weights in proportion, either way along the row.
fn is_row(
    curve: &NurbsCurve,
    row: &[usize],
    (knots, degree): (&[f64], usize),
    point: &dyn Fn(usize) -> Option<Vec3>,
    weight: &dyn Fn(usize) -> Option<f64>,
    bound: f64,
) -> bool {
    let (own_knots, own_points, own_weights) =
        (curve.knots(), curve.control_points(), curve.weights());
    if curve.degree() != degree
        || own_points.len() != row.len()
        || own_weights.len() != row.len()
        || own_knots.len() != knots.len()
    {
        return false;
    }
    let (Some(&k0), Some(&k1), Some(&c0), Some(&c1)) = (
        knots.first(),
        knots.last(),
        own_knots.first(),
        own_knots.last(),
    ) else {
        return false;
    };
    let (from, to) = (k1 - k0, c1 - c0);
    if !(from > 0.0 && to > 0.0) {
        return false;
    }
    // (To the knot vector's span, not the knots' size: knots far from zero
    // with short spans would be matched loosely, the review's R1-2.)
    let slack = 1e-12 * to;
    for reversed in [false, true] {
        let knot = |i: usize| {
            if reversed {
                knots.get(knots.len() - 1 - i).map(|k| k0 + k1 - k)
            } else {
                knots.get(i).copied()
            }
        };
        let index = |i: usize| {
            if reversed {
                row.get(row.len() - 1 - i).copied()
            } else {
                row.get(i).copied()
            }
        };
        let knots_agree = own_knots.iter().enumerate().all(|(i, &c)| {
            knot(i).is_some_and(|k| (c - (c0 + (k - k0) * to / from)).abs() <= slack)
        });
        if !knots_agree {
            continue;
        }
        let points_agree = own_points.iter().enumerate().all(|(i, &c)| {
            index(i)
                .and_then(point)
                .is_some_and(|p| p.distance(c) <= bound)
        });
        let theirs: Vec<f64> = (0..row.len())
            .filter_map(|i| index(i).and_then(weight))
            .collect();
        if points_agree && proportional(own_weights, &theirs) {
            return true;
        }
    }
    false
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
    // A face that is the whole of its surface's patch is inside wherever
    // its surface is but within the tolerance of its loops: no winding is
    // asked of it ([`whole_patch`]).
    let (own_whole, other_whole) = (whole_patch(own), whole_patch(other));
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
            let other_side = side_in(other, other_whole, q, Some((pu, pv)), tol, &mut other_drawn);
            let over = match other_side {
                Ok(Side::In) => {
                    match side_in(own, own_whole, p, Some((u, v)), tol, &mut own_drawn) {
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
/// `near` of, not two analytic ones (the cost of the band's mend,
/// 2026-12-04). Two freeform surfaces are held unless proven one surface
/// from their nets: a patch against itself (or its exact copy) is not, two
/// different nets are, and so is a Bézier patch against its own NURBS
/// form, which is not compared (since 2026-12-08, R4-1: until then no two
/// freeform surfaces were held, and a ridge between the grid's lines on a
/// spline face lying on a spline face was built wrong, 24 of 48 with every
/// check clean; `crates/kernel/tests/boolean_spline_on_spline.rs`).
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
        // Two freeform surfaces: held but for the same net (the same kind
        // and the same rise); the Bézier patch and its NURBS form are not
        // compared, and are held. Until 2026-12-08 none was held, and the
        // grid's 81 samples alone took two spline faces as one where a
        // ridge 0.003 high between its lines parts them: `main` built 24
        // wrong bodies of 48 there with every check clean (R4-1, a fact of
        // the faces, not of this code). What they are held for is pinned
        // apart from it: the bodies against closed forms of the tube and
        // its ridge, by Simpson's rule on the profile, in
        // `crates/kernel/tests/boolean_spline_on_spline.rs`.
        let freeform = [
            (&strays[0], 0, 1),
            (&strays[1], 1, 1),
            (&flat[0], 0, 0),
            (&flat[1], 1, 0),
        ];
        for &(a, kind_a, rise_a) in &freeform {
            for &(b, kind_b, rise_b) in &freeform {
                let same_net = kind_a == kind_b && rise_a == rise_b;
                assert_eq!(held_to_faces(a, b, near), !same_net, "{a:?} against {b:?}");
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

/// A face that is the whole of its spline surface's patch ([`whole_patch`])
/// is told inside or on its boundary as its loops' winding tells it
/// (`Outline::side`, the long way), at every point of a grid over the
/// surface; one whose border is in two pieces, or a piece a hair off the
/// border, is not shown whole (and is told the long way).
#[cfg(test)]
mod whole_review {
    #![allow(clippy::unwrap_used, clippy::indexing_slicing)]

    use super::super::outline::{Outline, Seg};
    use super::{side_in, whole_patch};
    use craft3d_geom::{Curve3, Line, NurbsCurve, NurbsSurface, Surface};
    use craft3d_math::Vec3;

    const TOL: f64 = 1e-6;

    /// A rational quadratic profile in z = 0, its weights uneven.
    fn profile() -> (Vec<Vec3>, Vec<f64>, Vec<f64>) {
        let points = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.6, 0.0),
            Vec3::new(2.0, -0.4, 0.0),
            Vec3::new(3.0, 0.3, 0.0),
            Vec3::new(4.0, 0.0, 0.0),
        ];
        let weights = vec![1.0, 0.8, 1.3, 0.9, 1.0];
        let knots = vec![0.0, 0.0, 0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0, 1.0, 1.0];
        (points, weights, knots)
    }

    /// The profile extruded by 0.5 along z (degree 2 by 1), its rows
    /// along u.
    fn strip() -> NurbsSurface {
        let (points, weights, knots) = profile();
        let rise = Vec3::new(0.0, 0.0, 0.5);
        let mut ctrl = Vec::new();
        let mut w = Vec::new();
        for (p, &wi) in points.iter().zip(&weights) {
            ctrl.extend([*p, *p + rise]);
            w.extend([wi, wi]);
        }
        NurbsSurface::new(2, 1, knots, vec![0.0, 0.0, 1.0, 1.0], 5, 2, ctrl, w).unwrap()
    }

    fn seg(curve: NurbsCurve, reversed: bool) -> Seg {
        let range = curve.domain();
        let (a, b) = (curve.eval(range.0), curve.eval(range.1));
        Seg {
            curve: Curve3::Nurbs(curve),
            range,
            a,
            b,
            reversed,
        }
    }

    /// The strip's four borders as one loop, the top moved by `off` along
    /// y and, when `split`, in two pieces.
    fn loops(off: f64, split: bool, reverse_data: bool) -> Vec<Vec<Seg>> {
        loops_with(off, split, reverse_data, false)
    }

    /// [`loops`], its two straight sides lines when `lines` (the net's rows
    /// across are degree one).
    fn loops_with(off: f64, split: bool, reverse_data: bool, lines: bool) -> Vec<Vec<Seg>> {
        let (points, weights, knots) = profile();
        let rise = Vec3::new(0.0, 0.0, 0.5);
        let bottom = NurbsCurve::new(2, knots.clone(), points.clone(), weights.clone()).unwrap();
        let mut top_points: Vec<Vec3> = points
            .iter()
            .map(|p| *p + rise + Vec3::new(0.0, off, 0.0))
            .collect();
        let mut top_weights = weights.iter().map(|w| 2.0 * w).collect::<Vec<_>>();
        let mut top_knots: Vec<f64> = knots.iter().map(|k| 5.0 + 2.0 * k).collect();
        if reverse_data {
            top_points.reverse();
            top_weights.reverse();
            top_knots = top_knots.iter().rev().map(|k| 12.0 - k).collect();
        }
        let top = NurbsCurve::new(2, top_knots, top_points, top_weights).unwrap();
        let side = |p: Vec3, reversed: bool| {
            if lines {
                // A line from the bottom up, its parameter the distance.
                Seg {
                    curve: Curve3::Line(Line::through(p, p + rise).unwrap()),
                    range: (0.0, 0.5),
                    a: p,
                    b: p + rise,
                    reversed,
                }
            } else {
                seg(
                    NurbsCurve::new(
                        1,
                        vec![0.0, 0.0, 1.0, 1.0],
                        vec![p, p + rise],
                        vec![1.0, 1.0],
                    )
                    .unwrap(),
                    reversed,
                )
            }
        };
        let mut pieces = vec![seg(bottom, false), side(points[4], false)];
        if split {
            let (t0, t1) = top.domain();
            let mid = 0.5 * (t0 + t1);
            for range in [(t0, mid), (mid, t1)] {
                pieces.push(Seg {
                    curve: Curve3::Nurbs(top.clone()),
                    range,
                    a: top.eval(range.0),
                    b: top.eval(range.1),
                    reversed: !reverse_data,
                });
            }
        } else {
            pieces.push(seg(top, !reverse_data));
        }
        pieces.push(side(points[0], true));
        vec![pieces]
    }

    fn outline(loops: Vec<Vec<Seg>>) -> Outline {
        Outline::new(Surface::Nurbs(strip()), false, loops, TOL).unwrap()
    }

    #[test]
    fn a_strip_bounded_by_its_borders_is_its_patch_and_told_as_the_winding_tells() {
        for reverse_data in [false, true] {
            let face = outline(loops(0.0, false, reverse_data));
            assert!(whole_patch(&face), "reversed data {reverse_data}");
            let ((u0, u1), (v0, v1)) = face.surface.domain();
            let mut told = 0;
            for i in 0..=40 {
                for j in 0..=20 {
                    let (u, v) = (
                        u0 + (u1 - u0) * f64::from(i) / 40.0,
                        v0 + (v1 - v0) * f64::from(j) / 20.0,
                    );
                    let p = face.surface.eval(u, v);
                    let long = face.side(p, TOL).unwrap();
                    let short = side_in(&face, true, p, Some((u, v)), TOL, &mut None).unwrap();
                    assert_eq!(short, long, "({u}, {v})");
                    told += 1;
                }
            }
            assert_eq!(told, 41 * 21);
        }
    }

    #[test]
    fn straight_sides_that_are_lines_are_the_patch_borders_too() {
        let face = outline(loops_with(0.0, false, false, true));
        assert!(whole_patch(&face));
        let ((u0, u1), (v0, v1)) = face.surface.domain();
        for i in 0..=40 {
            for j in 0..=20 {
                let (u, v) = (
                    u0 + (u1 - u0) * f64::from(i) / 40.0,
                    v0 + (v1 - v0) * f64::from(j) / 20.0,
                );
                let p = face.surface.eval(u, v);
                let long = face.side(p, TOL).unwrap();
                let short = side_in(&face, true, p, Some((u, v)), TOL, &mut None).unwrap();
                assert_eq!(short, long, "({u}, {v})");
            }
        }
        // A side a hair short of the top is not the border.
        let mut short = loops_with(0.0, false, false, true);
        if let Some(piece) = short[0].get_mut(1) {
            piece.range = (0.0, 0.5 - 1e-9);
            piece.b = piece.b - Vec3::new(0.0, 0.0, 1e-9);
        }
        assert!(!whole_patch(&outline(short)));
    }

    /// Half a turn about z of a quadratic profile from (2, 0) through
    /// (2.6, 0.5) to (2, 1) in (r, z), as a revolution writes it: the turn
    /// two quarter arcs (5 columns, the corners' weights cos 45°), the
    /// profile's rows along it; its loop the two rims (half circles, or
    /// one at radius 2 + `off`) and the two straight-ends' meridians.
    fn half_turn(off: f64) -> Outline {
        let half = std::f64::consts::FRAC_1_SQRT_2;
        let ring = [
            (1.0, 0.0, 1.0),
            (1.0, 1.0, half),
            (0.0, 1.0, 1.0),
            (-1.0, 1.0, half),
            (-1.0, 0.0, 1.0),
        ];
        let profile = [(2.0, 0.0, 1.0), (2.6, 0.5, 0.8), (2.0, 1.0, 1.0)];
        let mut ctrl = Vec::new();
        let mut w = Vec::new();
        for &(x, y, wr) in &ring {
            for &(r, z, wp) in &profile {
                ctrl.push(Vec3::new(r * x, r * y, z));
                w.push(wr * wp);
            }
        }
        let net = NurbsSurface::new(
            2,
            2,
            vec![0.0, 0.0, 0.0, 0.5, 0.5, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            5,
            3,
            ctrl,
            w,
        )
        .unwrap();
        let rim = |z: f64, radius: f64, reversed: bool| {
            let frame = craft3d_math::Frame::new(
                Vec3::new(0.0, 0.0, z),
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(1.0, 0.0, 0.0),
            )
            .unwrap();
            let circle = craft3d_geom::Circle::new(frame, radius).unwrap();
            Seg {
                curve: Curve3::Circle(circle),
                range: (0.0, std::f64::consts::PI),
                a: Vec3::new(radius, 0.0, z),
                b: Vec3::new(-radius, 0.0, z),
                reversed,
            }
        };
        let meridian = |x: f64, reversed: bool| {
            let points = profile
                .iter()
                .map(|&(r, z, _)| Vec3::new(r * x, 0.0, z))
                .collect();
            let curve = NurbsCurve::new(
                2,
                vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
                points,
                profile.iter().map(|p| p.2).collect(),
            )
            .unwrap();
            seg(curve, reversed)
        };
        let loops = vec![vec![
            rim(0.0, 2.0, false),
            meridian(-1.0, false),
            rim(1.0, 2.0 + off, true),
            meridian(1.0, true),
        ]];
        Outline::new(Surface::Nurbs(net), false, loops, TOL).unwrap()
    }

    #[test]
    fn a_half_turn_bounded_by_its_rims_and_meridians_is_its_patch() {
        let face = half_turn(0.0);
        assert!(whole_patch(&face));
        let ((u0, u1), (v0, v1)) = face.surface.domain();
        for i in 0..=40 {
            for j in 0..=20 {
                let (u, v) = (
                    u0 + (u1 - u0) * f64::from(i) / 40.0,
                    v0 + (v1 - v0) * f64::from(j) / 20.0,
                );
                let p = face.surface.eval(u, v);
                let long = face.side(p, TOL).unwrap();
                let short = side_in(&face, true, p, Some((u, v)), TOL, &mut None).unwrap();
                assert_eq!(short, long, "({u}, {v})");
            }
        }
        assert!(!whole_patch(&half_turn(1e-9)));
    }

    #[test]
    fn a_border_in_two_pieces_or_a_hair_off_is_not_shown_whole() {
        assert!(!whole_patch(&outline(loops(0.0, true, false))));
        assert!(!whole_patch(&outline(loops(1e-9, false, false))));
    }
}

/// A face sampled eight a span each way while that stays within [`MOST`],
/// thinned to four and then to two a span past it, and too finely divided
/// past that (the review of spline-on-spline, R1-1: past [`MOST`] a face
/// was not sampled at all, and the grid's word stood).
#[cfg(test)]
mod thin_review {
    #![allow(clippy::unwrap_used, clippy::indexing_slicing)]

    use super::super::outline::{Outline, Seg};
    use super::{MOST, sample_stations, too_finely_divided};
    use craft3d_geom::{Curve3, Line, NurbsSurface, Surface};
    use craft3d_math::Vec3;

    /// A flat bilinear patch over the unit square of `n` x `n` spans,
    /// bounded by its four sides.
    fn patch(n: usize) -> Outline {
        let mut knots = vec![0.0, 0.0];
        for i in 1..n {
            knots.push(i as f64 / n as f64);
        }
        knots.extend([1.0, 1.0]);
        let mut ctrl = Vec::new();
        for i in 0..=n {
            for j in 0..=n {
                ctrl.push(Vec3::new(i as f64 / n as f64, j as f64 / n as f64, 0.0));
            }
        }
        let count = n + 1;
        let net = NurbsSurface::new(
            1,
            1,
            knots.clone(),
            knots,
            count,
            count,
            ctrl,
            vec![1.0; count * count],
        )
        .unwrap();
        let corners = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        ];
        let sides = (0..4)
            .map(|i| {
                let (a, b) = (corners[i], corners[(i + 1) % 4]);
                Seg {
                    curve: Curve3::Line(Line::through(a, b).unwrap()),
                    range: (0.0, 1.0),
                    a,
                    b,
                    reversed: false,
                }
            })
            .collect();
        Outline::new(Surface::Nurbs(net), false, vec![sides], 1e-6).unwrap()
    }

    #[test]
    fn a_face_is_sampled_more_thinly_past_the_most_and_too_fine_past_the_floor() {
        // 32 x 32 spans: eight a span, 257 x 257.
        let (us, vs) = sample_stations(&patch(32)).unwrap();
        assert_eq!((us.len(), vs.len()), (257, 257));
        // 64 x 64 spans (an ordinary imported face): eight a span would be
        // 513 x 513, past the most; four a span, 257 x 257.
        let (us, vs) = sample_stations(&patch(64)).unwrap();
        assert_eq!((us.len(), vs.len()), (257, 257));
        assert!(!too_finely_divided(&patch(64)));
        // 200 x 200 spans: two a span, 401 x 401, still past the most.
        const { assert!(401 * 401 > MOST) };
        assert!(sample_stations(&patch(200)).is_none());
        assert!(too_finely_divided(&patch(200)));
    }
}

#[cfg(test)]
mod held_answers {
    use super::{Coincidence, HELD_UNSURE, NEARLY_ON, PARTLY, held_answer};

    /// A pair held to its faces is on where it lies on the other face
    /// wherever one is over the other, and refused otherwise: where it
    /// parts, where it parts by less than twice the tolerance, and where
    /// holding it gave no evidence either way.
    #[test]
    fn a_held_pair_without_evidence_is_refused() {
        assert_eq!(held_answer(Coincidence::Faces(true)), Ok(()));
        assert_eq!(held_answer(Coincidence::Faces(false)), Ok(()));
        assert_eq!(held_answer(Coincidence::Partly), Err(PARTLY));
        assert_eq!(held_answer(Coincidence::NearlyOn), Err(NEARLY_ON));
        assert_eq!(held_answer(Coincidence::Unknown), Err(HELD_UNSURE));
    }
}
