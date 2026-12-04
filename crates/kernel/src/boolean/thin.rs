//! Parts of a result thinner than half the tolerance everywhere.
//!
//! The boolean takes two faces within half the tolerance of each other
//! for one face, and a lens thinner than that between two faces for a
//! touch (`Band::same`, the band in one place): two blocks that overlap
//! by a fifth of the tolerance have nothing in common. A part of a result
//! can come out that thin all over where the boolean cuts a body across a
//! wall of it that is thinner than half the tolerance, a cusp: a cut
//! across a fillet's corner within the tolerance of where its arc leaves
//! its straight edge keeps of the corner's tip, for the intersection, the
//! two faces along it, whose caps have no width (`classify.rs` ›
//! `without_spikes`), and for the block less the corner the tip's two
//! faces as a cavity touching the block's face. Such a part is a touch by
//! the same band, and is left out of the result: where nothing else is
//! left, the result is empty, as the blocks' is. Only a difference or an
//! intersection is looked at: a union keeps what its operands are, a part
//! of one as thin as that included (random design 20797613: a sliver's
//! tip poking 3.2 tolerances out of a cylinder's wall, the union refused
//! as parts that touch, as before).
//!
//! Only a part with an edge sewn from an arc taken out of a face's
//! boundary as a spike (`classify.rs` › `boundary_traced`) is looked at:
//! such parts are what the spike leaves (the tip's two faces share the
//! arc the caps no longer have), and a result that comes about without
//! one is as it was before spikes were taken out (`main` builds a shell
//! whose cut keeps a lens a thousandth of a tolerance thick where the
//! hollow touches a plane, random design 20806661, and the shell's own
//! check counts on it; left out, the shell was refused, until
//! 2026-12-04).
//!
//! A part is found in three steps. First what is cheap: every edge of
//! the part folds back, its two faces' outward normals at its middle
//! within sixty degrees of opposite ([`FOLD`]), as at the rim of a lens; a
//! part with one edge that does not is not looked at further, so that an
//! ordinary result costs a normal or two per part. Then the points: every
//! point of every face of the part, well inside the face, lies within
//! half the tolerance of another face of the part and on it (not outside
//! its boundary). A face too narrow to hold such a point (no point the
//! band's four tolerances inside it) has no width of its own to say
//! otherwise. Then the whole: the part holds no more than a slab half the
//! tolerance thick would over half its area ([`SLAB`]), where it can be
//! measured. The points are found by stepping in from the face's boundary,
//! as far as its boundary pieces are long, and they are a sample: a
//! closed body whose faces touch one another at a point, a chain of balls
//! each touching the next, has edges only in tiny loops round the touches,
//! its points all beside them, where the balls are within half the
//! tolerance of each other (three shells of the fuzz's random designs
//! 20806661, 20808679 and 20834195, whose hollow is such a chain or a
//! ball touching a plane, were refused for the cavity left out, until
//! 2026-12-04). Its volume is a third of its radius times its area.

use super::outline::{Sheet, Side, outward_normal, surface_distance};
use super::section::face_outline;
use super::sew::{Work, finish, root, unite};
use super::{OPERATION, Stop};
use craft3d_math::{Band, Tolerance};
use craft3d_topo::{BodyKind, mass_properties};
use std::collections::{BTreeMap, BTreeSet};

/// The most the dot product of the outward normals of an edge's two faces
/// may be, at the edge's middle, for the edge to fold back as a lens's rim
/// does: the faces within sixty degrees of lying on each other. Chosen.
const FOLD: f64 = -0.5;

/// How many points well inside each face are asked.
const POINTS: usize = 4;

/// The most volume a part thinner than half the tolerance everywhere
/// holds, per area of its boundary, in tolerances: its two sides each
/// about half its area, half a tolerance apart at most, a quarter; with
/// room for a curved part's sides of unequal area. Chosen.
const SLAB: f64 = 0.3;

/// Leaves out of `work` (a solid in the making) every part thinner than
/// half the tolerance everywhere; refused as empty where nothing is left.
pub(super) fn leave_out_slivers(
    work: &mut Work,
    tolerance: &Tolerance,
    spiked: &BTreeSet<usize>,
) -> Result<(), Stop> {
    if spiked.is_empty() {
        return Ok(());
    }
    let tol = tolerance.linear;
    let live: Vec<usize> = (0..work.faces.len())
        .filter(|&f| work.faces.get(f).is_some_and(Option::is_some))
        .collect();
    if live.is_empty() {
        return Ok(());
    }
    // The parts: faces joined through the edges they share.
    let mut parents: Vec<usize> = (0..live.len()).collect();
    let mut users: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (index, &face) in live.iter().enumerate() {
        let Some(Some(made)) = work.faces.get(face) else {
            continue;
        };
        for &(edge, _) in made.loops.iter().flatten() {
            let uses = users.entry(edge).or_default();
            if let Some(&first) = uses.first() {
                unite(&mut parents, first, index);
            }
            uses.push(index);
        }
    }
    let mut parts: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for index in 0..live.len() {
        parts
            .entry(root(&mut parents, index))
            .or_default()
            .push(index);
    }
    // A part none of whose edges fails to fold back, with an edge sewn
    // from an arc taken out as a spike.
    let spiky = |members: &Vec<usize>| {
        members.iter().any(|&index| {
            live.get(index)
                .and_then(|&face| work.faces.get(face))
                .and_then(Option::as_ref)
                .is_some_and(|made| {
                    made.loops.iter().flatten().any(|&(edge, _)| {
                        work.edges
                            .get(edge)
                            .and_then(Option::as_ref)
                            .is_some_and(|e| spiked.contains(&e.arc))
                    })
                })
        })
    };
    let mut folded: BTreeSet<usize> = parts
        .iter()
        .filter(|(_, members)| spiky(members))
        .map(|(&part, _)| part)
        .collect();
    for (&edge, uses) in &users {
        let &[f, g] = uses.as_slice() else {
            continue;
        };
        if f == g {
            continue;
        }
        let part = root(&mut parents, f);
        if !folded.contains(&part) {
            continue;
        }
        let (Some(&face_f), Some(&face_g)) = (live.get(f), live.get(g)) else {
            continue;
        };
        let (Some(Some(first)), Some(Some(second)), Some(Some(made))) = (
            work.faces.get(face_f),
            work.faces.get(face_g),
            work.edges.get(edge),
        ) else {
            folded.remove(&part);
            continue;
        };
        let middle = made.curve.eval(0.5 * (made.range.0 + made.range.1));
        let normals = outward_normal(Sheet::bare(&first.surface), first.reversed, middle).zip(
            outward_normal(Sheet::bare(&second.surface), second.reversed, middle),
        );
        if !normals.is_some_and(|(n, m)| n.dot(m) <= FOLD) {
            folded.remove(&part);
        }
    }
    if folded.is_empty() {
        return Ok(());
    }
    // The body as it stands, to read those parts' faces in; its faces are
    // the live faces in order.
    let body = finish(work.clone(), BodyKind::Solid)?.body;
    let near = Band::of(tol).same();
    let mut out: Vec<usize> = Vec::new();
    for part in folded {
        let Some(members) = parts.get(&part) else {
            continue;
        };
        let mut outlines = Vec::with_capacity(members.len());
        for &index in members {
            match face_outline(&body, index, tol) {
                Ok(outline) => outlines.push(outline),
                Err(_) => break,
            }
        }
        if outlines.len() != members.len() || outlines.len() < 2 {
            continue;
        }
        let thin = outlines.iter().enumerate().all(|(i, own)| {
            let points = own
                .interior_points(tol, Band::of(tol).joined(), POINTS)
                .unwrap_or_default();
            points.iter().all(|&p| {
                outlines.iter().enumerate().any(|(j, other)| {
                    j != i
                        && surface_distance(other.sheet(), p) <= near
                        && matches!(other.side(p, tol), Ok(Side::In | Side::On))
                })
            })
        });
        if thin && !holds_more_than_a_slab(work, &live, members, tol) {
            out.extend(members.iter().filter_map(|&index| live.get(index).copied()));
        }
    }
    if out.is_empty() {
        return Ok(());
    }
    for face in out {
        if let Some(slot) = work.faces.get_mut(face) {
            *slot = None;
        }
    }
    if work.faces.iter().all(Option::is_none) {
        return Err(Stop::Error(crate::KernelError::EmptyResult {
            operation: OPERATION,
        }));
    }
    Ok(())
}

/// Whether the part of `work` made of the faces `members` (indices into
/// `live`) holds more volume than a part thinner than half the tolerance
/// everywhere can ([`SLAB`] times the tolerance times its area). A part
/// that cannot be made a body of its own or measured is taken by its
/// points alone (a sliver's boundary integral may not settle).
fn holds_more_than_a_slab(work: &Work, live: &[usize], members: &[usize], tol: f64) -> bool {
    let keep: BTreeSet<usize> = members
        .iter()
        .filter_map(|&index| live.get(index).copied())
        .collect();
    let mut part = work.clone();
    for (face, slot) in part.faces.iter_mut().enumerate() {
        if !keep.contains(&face) {
            *slot = None;
        }
    }
    let Ok(made) = finish(part, BodyKind::Solid) else {
        return false;
    };
    let Ok(mass) = mass_properties(&made.body) else {
        return false;
    };
    let (volume, area) = (mass.volume.abs(), mass.area);
    volume.is_finite() && area.is_finite() && volume > SLAB * tol * area
}
