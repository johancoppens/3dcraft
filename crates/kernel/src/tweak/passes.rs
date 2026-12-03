//! What a body closed again around new surfaces is held to beyond the
//! checks of each edge and each flat or round face (`super`): faces that
//! reached or passed something that is not theirs
//! (`docs/design/face-operations.md` › *A face moved up to or past what
//! ends its neighbours*).
//!
//! 1. **Two edges of one face that meet where they did not** ([`crossed`]).
//!    A face that moves past the face that ends a neighbour of it leaves
//!    that neighbour with loops that run across each other: the rim of a
//!    rod's end cap moved past the block the rod stands out of crosses the
//!    edges in which the rod's wall ends on the block. The flat faces whose
//!    edges are lines and circles were held to that by their outlines
//!    (`super::outline_is_simple`); this holds every face next to an edge
//!    made again, on any surface and with any curves, in space: an edge
//!    made again and another edge of the same face that come within half
//!    the tolerance of each other away from a vertex they share, where the
//!    edges they were did not. Only the edges whose hulls reach the edges
//!    made again are followed, and their steps are swept along one axis,
//!    so that a step is held only against the steps whose boxes reach it.
//!    An edge is not held against itself; a spline made again that runs
//!    back the way it came along where its faces meet is found by which way
//!    it runs ([`reversed`], 2026-12-02).
//! 2. **A vertex a moved face went through** ([`swept`]). A vertex that is
//!    not on a face that moved, and lies on the other side of that face's
//!    surface than it did (or on it), with the face over it: beside the
//!    edges that end in such a vertex the body is asked whether its faces
//!    are still skin, as beside the edges made again (`super::buried`).
//!    The question decides, the vertex only says where to ask: a vertex
//!    under an overhang the face grew into is passed by its surface, and
//!    is fine. A largest move that fits is said only where the vertex is
//!    the first thing the face can have met ([`first_met`]).
//! 3. **An edge made again that goes through a face not its own**
//!    ([`pierced`]). The rim of a pocket's floor moved down a pocket that
//!    widens runs out through the sides of the block: where an edge made
//!    again crosses the surface of a face that shares no vertex with it,
//!    on that face, the edge is cut into stretches, and the same question
//!    is asked beside the middle of each (the middle of the whole edge,
//!    which is where it was asked before, can lie on the right side).
//!
//!    2 and 3 ask how far a point is from a face's surface, of every
//!    vertex and every step of an edge near it. On a plane, a cylinder, a
//!    cone, a sphere and a torus that is a closed form ([`analytic`]). On
//!    a freeform surface it is a search, and a search over the whole
//!    surface for every point cost more than the operation; so a freeform
//!    face is asked only where something is near one of its spans (the
//!    box of the control points that bear on the span holds the surface
//!    there: [`spans_of`]), and by a walk from that span's middle or from
//!    the foot of the point asked about before ([`walked`]: a few
//!    evaluations). A walk that does not end square to the surface says
//!    nothing, and nothing is concluded from it: a miss there is a body
//!    built as before these checks, never a refusal.
//! 4. **A body turned inside out** ([`inside_out`]). A shell that enclosed
//!    a volume and is measured to enclose a negative one. Measured only
//!    where a face that does not touch a moved face lies in the box the
//!    moved face went through ([`Swept::near`]): the measure costs what
//!    `document.measure` costs.
//!
//! **Cost.** 1 to 3 are counted against the operation's work bound
//! (`craft3d_geom::allowance`: the evaluations of freeform curves count
//! themselves, each pair looked at closely is charged besides), and have
//! no cap of their own: a check that cannot end within the bound refuses
//! the operation as needing too much work ([`Spent`]), which says so, and
//! never stops without a word. The measure of 4 is not counted (it has
//! its own bound per face, and is taken only where a far face lay in the
//! way). Measured on a plate whose top has 240 wavy spline edges, its top
//! offset: `docs/design/face-operations.md` › *What the checks cost*.
//!
//! What these do not find: a moved face that passes a face far from it
//! where no vertex lies in its way, no edge made again goes through it
//! and the volume stays positive (the bottom of a block moved up into a
//! groove of its top, a dimple, the point of a drilled hole; a spline
//! face moved straight up into an arm that hangs over it). That needs
//! the faces' intersection. The mesh the regeneration looks for
//! self-intersections on finds it only from some depth on: a few
//! thousandths of a millimetre into a smooth face it is still built
//! wrong, also through the commands (owed; pinned as known in
//! `crates/kernel/tests/hunt_offset.rs` and
//! `crates/kernel/tests/face_op_freeform_known.rs`).

use super::distance;
use craft3d_geom::{Curve3, Surface};
use craft3d_math::segment::nearest_points;
use craft3d_math::{Band, Bbox3, Tolerance, Vec3};
use craft3d_topo::{Body, Edge, EdgeId, FaceId, VertexId};
use std::cell::{Cell, RefCell};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;
use std::rc::Rc;

/// Steps a circle or an ellipse is followed in at most (a whole turn), and
/// a spline per span of its knots and in all.
const CONIC_STEPS: usize = 16;
const SPAN_STEPS: usize = 4;
const MOST_STEPS: usize = 256;
/// Steps of the search for where two edges are nearest, and of a point's
/// nearest point on an edge.
const NEAREST_STEPS: usize = 24;
/// Places between a vertex two edges share and a place where they meet at
/// which they are asked whether they part.
const BETWEEN: usize = 8;
/// How near two edges of one face come where they meet, as a share of the
/// tolerance: edges a tolerance apart bound a face that is thin, which is
/// a face (`craft3d_topo`'s rule of simple loops), and crossing edges are
/// no distance apart; half of it tells the two apart whatever rounding
/// does to an edge that stops exactly a tolerance short. The band's
/// [`Band::same`].
const MEET: f64 = Band::SAME;
/// How small a step ends the search for where two edges come nearest, as
/// a share of the distance they are asked to come within.
const SETTLED: f64 = 1e-3;

/// An edge followed in steps: its parameters and points, how far the
/// curve may be from the chords, and the box of the points.
struct Path {
    params: Vec<f64>,
    points: Vec<Vec3>,
    slack: f64,
    lo: Vec3,
    hi: Vec3,
}

/// The knots of a spline strictly inside `range`, each once.
fn spans(curve: &Curve3, range: (f64, f64)) -> usize {
    let Curve3::Nurbs(spline) = curve else {
        return 1;
    };
    let mut count = 1_usize;
    let mut last = f64::NAN;
    for &knot in spline.knots() {
        if knot > range.0 && knot < range.1 && knot != last {
            count = count.saturating_add(1);
            last = knot;
        }
    }
    count
}

fn path(edge: &Edge) -> Option<Path> {
    let (a, b) = edge.range;
    if !(a.is_finite() && b.is_finite() && b > a) {
        return None;
    }
    let steps = match &edge.curve {
        Curve3::Line(_) => 1,
        Curve3::Circle(_) | Curve3::Ellipse(_) => {
            let turn = ((b - a) / (PI / 8.0)).ceil();
            if turn.is_finite() && turn >= 1.0 {
                (turn as usize).min(CONIC_STEPS)
            } else {
                1
            }
        }
        Curve3::Nurbs(_) => spans(&edge.curve, edge.range)
            .saturating_mul(SPAN_STEPS)
            .clamp(8, MOST_STEPS),
    };
    follow(edge, steps)
}

/// `edge` followed in `steps` equal steps of its parameter (at least one).
fn follow(edge: &Edge, steps: usize) -> Option<Path> {
    follow_over(edge, edge.range, steps)
}

/// `edge` followed from `range.0` to `range.1` of its parameter in `steps`
/// equal steps (at least one).
fn follow_over(edge: &Edge, range: (f64, f64), steps: usize) -> Option<Path> {
    let (a, b) = range;
    if !(a.is_finite() && b.is_finite() && b > a) {
        return None;
    }
    let steps = steps.max(1);
    let mut params = Vec::with_capacity(steps + 1);
    let mut points = Vec::with_capacity(steps + 1);
    for k in 0..=steps {
        let t = if k == steps {
            b
        } else {
            a + (b - a) * k as f64 / steps as f64
        };
        let p = edge.curve.eval(t);
        if !p.is_finite() {
            return None;
        }
        params.push(t);
        points.push(p);
    }
    // How far the curve is from a chord, at its middle and twice that for
    // what lies between.
    let mut slack = 0.0_f64;
    if !matches!(edge.curve, Curve3::Line(_)) {
        for (ts, ps) in params.windows(2).zip(points.windows(2)) {
            let ([t0, t1], [p0, p1]) = (ts, ps) else {
                continue;
            };
            let off = edge.curve.eval(0.5 * (t0 + t1)).distance(p0.lerp(*p1, 0.5));
            if !off.is_finite() {
                return None;
            }
            slack = slack.max(2.0 * off);
        }
    }
    let first = *points.first()?;
    let (lo, hi) = points
        .iter()
        .fold((first, first), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
    Some(Path {
        params,
        points,
        slack,
        lo,
        hi,
    })
}

/// Whether the boxes of two paths come within `reach` of each other.
fn boxes_near(a: &Path, b: &Path, reach: f64) -> bool {
    Bbox3::from_corners(a.lo, a.hi).meets(&Bbox3::from_corners(b.lo, b.hi), reach)
}

/// The parameters at which the edges `a` and `b` are nearest each other,
/// from `(s, t)`, and how far apart they are there: Gauss-Newton steps on
/// the vector between them, held to the edges' ranges.
fn nearest_pair(a: &Edge, b: &Edge, mut s: f64, mut t: f64, tol: f64) -> (f64, f64, f64) {
    // The nearest seen: a step where the curves run nearly side by side
    // can overshoot.
    let mut best = (s, t, f64::INFINITY);
    for _ in 0..NEAREST_STEPS {
        let (pa, da) = a.curve.derivatives(s);
        let (pb, db) = b.curve.derivatives(t);
        let r = pa - pb;
        let apart = r.length();
        if apart < best.2 {
            best = (s, t, apart);
        }
        let (aa, ab, bb) = (da.dot(da), da.dot(db), db.dot(db));
        let (ga, gb) = (da.dot(r), -db.dot(r));
        let det = aa * bb - ab * ab;
        let (ds, dt) = if det.is_finite() && det > 1e-6 * aa * bb {
            (-(bb * ga + ab * gb) / det, -(ab * ga + aa * gb) / det)
        } else {
            // Side by side there: each to the other's nearest point, half
            // way.
            (
                if aa > 0.0 { -0.5 * ga / aa } else { 0.0 },
                if bb > 0.0 { -0.5 * gb / bb } else { 0.0 },
            )
        };
        if !(ds.is_finite() && dt.is_finite()) {
            break;
        }
        let (was_s, was_t) = (s, t);
        s = (s + ds).clamp(a.range.0, a.range.1);
        t = (t + dt).clamp(b.range.0, b.range.1);
        let moved = (s - was_s).abs() * aa.sqrt() + (t - was_t).abs() * bb.sqrt();
        if moved <= SETTLED * tol {
            break;
        }
    }
    let apart = a.curve.eval(s).distance(b.curve.eval(t));
    if apart < best.2 { (s, t, apart) } else { best }
}

/// How far `point` is from the edge `b`, followed as `path`.
fn gap(point: Vec3, b: &Edge, path: &Path) -> f64 {
    let mut best = (f64::INFINITY, b.range.0);
    for (ts, ps) in path.params.windows(2).zip(path.points.windows(2)) {
        let ([t0, t1], [p0, p1]) = (ts, ps) else {
            continue;
        };
        let (_, share, off) = nearest_points(point, point, *p0, *p1);
        if off < best.0 {
            best = (off, t0 + (t1 - t0) * share);
        }
    }
    let mut t = best.1;
    for _ in 0..NEAREST_STEPS {
        let (p, d) = b.curve.derivatives(t);
        let dd = d.dot(d);
        if dd <= 0.0 || !dd.is_finite() {
            break;
        }
        let step = (point - p).dot(d) / dd;
        if !step.is_finite() {
            break;
        }
        let was = t;
        t = (t + step).clamp(b.range.0, b.range.1);
        if (t - was).abs() * dd.sqrt() <= 1e-12 * (1.0 + best.0) {
            break;
        }
    }
    let found = b.curve.eval(t).distance(point);
    if found.is_finite() {
        found.min(best.0)
    } else {
        best.0
    }
}

/// Whether the edges `a` and `b` come within `tol` (the share [`MEET`] of
/// the tolerance) of each other at a place that is not a vertex they
/// share: one between which and each shared end of `a` the two part by
/// more than `tol`.
fn meet(a: &Edge, pa: &Path, b: &Edge, pb: &Path, tol: f64) -> bool {
    let reach = pa.slack + pb.slack + tol;
    if !boxes_near(pa, pb, reach) {
        return false;
    }
    (0..pa.points.len().saturating_sub(1))
        .any(|i| (0..pb.points.len().saturating_sub(1)).any(|j| look(a, pa, i, b, pb, j, tol)))
}

/// [`meet`] for one step of each edge (`i` of `a`, `j` of `b`): whether the
/// two come within `tol` of each other at a place found from where those
/// steps are nearest, that is not a vertex the edges share.
fn look(a: &Edge, pa: &Path, i: usize, b: &Edge, pb: &Path, j: usize, tol: f64) -> bool {
    let (Some([s0, s1]), Some([p0, p1]), Some([t0, t1]), Some([q0, q1])) = (
        pa.params.get(i..i.saturating_add(2)),
        pa.points.get(i..i.saturating_add(2)),
        pb.params.get(j..j.saturating_add(2)),
        pb.points.get(j..j.saturating_add(2)),
    ) else {
        return false;
    };
    let (along, across, off) = nearest_points(*p0, *p1, *q0, *q1);
    if off.is_nan() || off > pa.slack + pb.slack + tol {
        return false;
    }
    let (s, _, apart) = nearest_pair(a, b, s0 + (s1 - s0) * along, t0 + (t1 - t0) * across, tol);
    if apart.is_nan() || apart > tol {
        return false;
    }
    // The vertex's own: the edges never part between it and here.
    let own = [(a.start, a.range.0), (a.end, a.range.1)]
        .into_iter()
        .filter(|(vertex, _)| *vertex == b.start || *vertex == b.end)
        .any(|(_, end)| {
            !(1..=BETWEEN).any(|k| {
                let at = end + (s - end) * k as f64 / (BETWEEN + 1) as f64;
                gap(a.curve.eval(at), b, pb) > tol
            })
        });
    !own
}

/// The work bound of the operation was reached while a check ran
/// ([`craft3d_geom::allowance`]): the operation is refused as needing too
/// much work, which says so; a check never stops without a word.
pub(super) struct Spent;

/// One step of an edge of a face, for the sweep of [`crossed`]: the edge,
/// the step's place along its path, and the step's box grown by how far
/// the curve may be from its chord and half of how near two edges meet.
#[derive(Clone, Copy)]
struct Step {
    edge: EdgeId,
    at: usize,
    remade: bool,
    lo: Vec3,
    hi: Vec3,
}

/// A box that holds the edge, from points that take no evaluation of its
/// curve along the way: a line's ends, a circle's or an ellipse's centre
/// and largest radius, a spline's control points (its hull; the whole
/// curve's, also where the edge is a part of it). `None` for an edge whose
/// box is not finite.
fn hull(edge: &Edge) -> Option<(Vec3, Vec3)> {
    let (lo, hi) = match &edge.curve {
        Curve3::Line(_) => {
            let (a, b) = (edge.curve.eval(edge.range.0), edge.curve.eval(edge.range.1));
            (a.min(b), a.max(b))
        }
        Curve3::Circle(circle) => {
            let (centre, r) = (circle.frame().origin(), circle.radius());
            (centre - Vec3::new(r, r, r), centre + Vec3::new(r, r, r))
        }
        Curve3::Ellipse(ellipse) => {
            let (a, b) = ellipse.semi_axes();
            let (centre, r) = (ellipse.frame().origin(), a.max(b));
            (centre - Vec3::new(r, r, r), centre + Vec3::new(r, r, r))
        }
        Curve3::Nurbs(spline) => {
            let mut points = spline.control_points().iter();
            let first = *points.next()?;
            points.fold((first, first), |(lo, hi), p| (lo.min(*p), hi.max(*p)))
        }
    };
    (lo.is_finite() && hi.is_finite()).then_some((lo, hi))
}

fn part(v: Vec3, axis: usize) -> f64 {
    match axis {
        0 => v.x,
        1 => v.y,
        _ => v.z,
    }
}

/// The first edge of `remade` that comes within half the tolerance
/// ([`MEET`]) of another edge of a face they both bound in `made`, away
/// from a vertex they share, where the two edges they were in `body` did
/// not (an edge that is
/// new in `made` met nothing before): the face, the edge made again and
/// the other edge.
pub(super) fn crossed(
    body: &Body,
    made: &Body,
    uses: &[Vec<FaceId>],
    remade: &BTreeSet<EdgeId>,
    tolerance: &Tolerance,
) -> Result<Option<(FaceId, EdgeId, EdgeId)>, Spent> {
    let tol = MEET * tolerance.linear;
    let mut paths: BTreeMap<EdgeId, Option<Path>> = BTreeMap::new();
    // Pairs that met before the operation too: not looked at again.
    let mut old: BTreeSet<(EdgeId, EdgeId)> = BTreeSet::new();
    for face in super::faces_with(uses, remade) {
        let edges: BTreeSet<EdgeId> = made
            .face(face)
            .into_iter()
            .flat_map(|f| &f.loops)
            .filter_map(|l| made.loop_(*l))
            .flat_map(|l| l.coedges.iter().map(|c| c.edge))
            .collect();
        // The box round the edges made again, from their hulls: an edge
        // whose own hull does not reach it is not followed at all (a side
        // moved on a plate whose top has hundreds of slots follows the
        // top's one edge that moved and the few beside it).
        let mut around: Option<(Vec3, Vec3)> = None;
        for id in edges.iter().filter(|id| remade.contains(id)) {
            let Some((lo, hi)) = made.edge(*id).and_then(hull) else {
                continue;
            };
            around = Some(match around {
                Some((all_lo, all_hi)) => (all_lo.min(lo), all_hi.max(hi)),
                None => (lo, hi),
            });
        }
        let Some((around_lo, around_hi)) = around else {
            continue;
        };
        let reaches = |id: &EdgeId| {
            remade.contains(id)
                || made.edge(*id).and_then(hull).is_none_or(|(lo, hi)| {
                    (0..3).all(|k| {
                        part(lo, k) <= part(around_hi, k) + tol
                            && part(around_lo, k) <= part(hi, k) + tol
                    })
                })
        };
        // Every step of every such edge of the face, boxed.
        let mut steps: Vec<Step> = Vec::new();
        for id in edges.iter().filter(|id| reaches(id)) {
            if craft3d_geom::allowance::exhausted() {
                return Err(Spent);
            }
            let followed = paths
                .entry(*id)
                .or_insert_with(|| made.edge(*id).and_then(path));
            let Some(followed) = followed else {
                continue;
            };
            let grow = followed.slack + 0.5 * tol;
            let grow = Vec3::new(grow, grow, grow);
            let made_again = remade.contains(id);
            for (at, ends) in followed.points.windows(2).enumerate() {
                let [p0, p1] = ends else {
                    continue;
                };
                steps.push(Step {
                    edge: *id,
                    at,
                    remade: made_again,
                    lo: p0.min(*p1) - grow,
                    hi: p0.max(*p1) + grow,
                });
            }
        }
        // Swept along the axis the steps spread furthest along: a step is
        // held against the steps whose boxes reach it, and only a step of
        // an edge made again against a step of another edge.
        let Some(first) = steps.first().copied() else {
            continue;
        };
        let (lo, hi) = steps.iter().fold((first.lo, first.hi), |(lo, hi), s| {
            (lo.min(s.lo), hi.max(s.hi))
        });
        let axis = (0..3)
            .max_by(|a, b| (part(hi, *a) - part(lo, *a)).total_cmp(&(part(hi, *b) - part(lo, *b))))
            .unwrap_or(0);
        let others = [(axis + 1) % 3, (axis + 2) % 3];
        steps.sort_by(|a, b| {
            part(a.lo, axis)
                .total_cmp(&part(b.lo, axis))
                .then(a.edge.cmp(&b.edge))
                .then(a.at.cmp(&b.at))
        });
        let mut reaching: Vec<Step> = Vec::new();
        for step in &steps {
            reaching.retain(|other| part(other.hi, axis) >= part(step.lo, axis));
            for other in &reaching {
                if other.edge == step.edge
                    || !(step.remade || other.remade)
                    || others.iter().any(|k| {
                        part(other.hi, *k) < part(step.lo, *k)
                            || part(step.hi, *k) < part(other.lo, *k)
                    })
                {
                    continue;
                }
                // The edge made again first (of two, the lower number).
                let (a, b) = if step.remade && (!other.remade || step.edge < other.edge) {
                    (step, other)
                } else {
                    (other, step)
                };
                if old.contains(&(a.edge, b.edge)) {
                    continue;
                }
                // Counted, also for lines and circles, whose evaluations
                // are not: a face of many near edges ends at the bound.
                craft3d_geom::allowance::charge(1);
                if craft3d_geom::allowance::exhausted() {
                    return Err(Spent);
                }
                let (Some(ea), Some(eb), Some(Some(pa)), Some(Some(pb))) = (
                    made.edge(a.edge),
                    made.edge(b.edge),
                    paths.get(&a.edge),
                    paths.get(&b.edge),
                ) else {
                    continue;
                };
                if !look(ea, pa, a.at, eb, pb, b.at, tol) {
                    continue;
                }
                // Where they were: edges that met already are not this
                // operation's doing.
                let before = match (body.edge(a.edge), body.edge(b.edge)) {
                    (Some(ea), Some(eb)) => match (path(ea), path(eb)) {
                        (Some(pa), Some(pb)) => meet(ea, &pa, eb, &pb, tol),
                        // Not followed: it cannot be told, and says nothing.
                        _ => true,
                    },
                    _ => false,
                };
                if !before {
                    return Ok(Some((face, a.edge, b.edge)));
                }
                old.insert((a.edge, b.edge));
            }
            reaching.push(*step);
        }
    }
    Ok(None)
}

/// Places per span of its knots at which a spline made again is asked
/// which way it runs along the direction its faces meet in ([`run_back`]),
/// at least and in all; and the steps in which the curve is followed over
/// a stretch between two places where it does not run plainly the way it
/// runs, to measure how far it goes back there.
const RUN_PLACES: usize = 16;
const LEAST_RUN_PLACES: usize = 32;
const MOST_RUN_PLACES: usize = 1 << 14;
const BACK_STEPS: usize = 64;
/// How far from square to the direction its faces meet in a place of an
/// edge has to run, as the cosine of the angle, to count as running one
/// way or the other along it ([`run_back`]).
const RUNS: f64 = 0.5;
/// A place where a spline runs slower than this share of its mean speed
/// is near a stall, where a curve that turns back for a short stretch
/// does so: the stretches beside it are followed closely ([`run_back`]).
const STALL: f64 = 0.05;
/// Two faces whose normals are nearer than this sine at a place of their
/// edge say nothing there of which way they meet ([`run_back`]).
const MEET_ANGLE: f64 = 1e-6;
/// How far a spline made again may run back the way it came, in
/// tolerances, and be taken ([`reversed`]): a quarter of the tolerance, the
/// band a point is placed within ([`Band::PLACED`]) and the share of it a
/// fit is held to; a curve that runs back further is no curve that runs
/// one way, placed as a fit is. Not the band within which two places are
/// not told apart: the tessellator meets the curve's points in the order
/// it runs, and a boundary that doubles back crosses itself to it however
/// shallow the fold is where its points fall in it. Measured on the
/// cones' hollow of random design 20796079 group 7 (2026-12-02): run back
/// 0.14 and 0.43 of a tolerance (1133 and 1133.05) it meshes, 0.82, 1.66 and
/// 1.78 (1133.1, 1133.18, 1133.19) it cannot be meshed; the folds the
/// review found the hunts' searches stopped at run back 0.005 to 0.04.
pub(super) const FOLD: f64 = Band::PLACED;

/// The first spline of `remade` that runs back the way it came, along the
/// direction its two faces meet in, further than [`FOLD`] tolerances
/// ([`run_back`]), where the edge it was in `body` did not: such an edge
/// comes back on itself, and the loops of both its faces cross themselves
/// (random design 20796079 group 7's shell, 2026-12-02: the curve two
/// cones of the hollow meet in, fitted again near where it is about to
/// part, stalls and runs back some 30 tolerances; `topo::check` and the
/// other checks passed it, and the tessellator could not mesh the face).
/// Asked of splines between two faces on closed forms (a line, a circle
/// and an ellipse made again do not turn back; a freeform face is owed).
/// The edge and its two faces; the work is counted against the bound.
pub(super) fn reversed(
    body: &Body,
    made: &Body,
    uses: &[Vec<FaceId>],
    remade: &BTreeSet<EdgeId>,
    tolerance: &Tolerance,
) -> Result<Option<(EdgeId, [FaceId; 2])>, Spent> {
    let most = FOLD * tolerance.linear;
    let back = |of: &Body, edge: &Edge, [fa, fb]: [FaceId; 2]| -> Result<f64, Spent> {
        match (of.face(fa), of.face(fb)) {
            (Some(a), Some(b)) => run_back(&edge.curve, edge.range, &a.surface, &b.surface),
            _ => Ok(0.0),
        }
    };
    for &id in remade {
        let Some(edge) = made.edge(id) else {
            continue;
        };
        let Some(faces) = uses
            .get(id.0 as usize)
            .and_then(|faces| match faces.as_slice() {
                [a, b] if a != b => Some([*a, *b]),
                _ => None,
            })
        else {
            continue;
        };
        if back(made, edge, faces)? <= most {
            continue;
        }
        // An edge that ran back before is not this operation's doing.
        let was = match body.edge(id) {
            Some(old) => back(body, old, faces)? > most,
            None => false,
        };
        if !was {
            return Ok(Some((id, faces)));
        }
    }
    Ok(None)
}

/// How far the spline `curve` over `range`, lying on the closed-form
/// surfaces `sa` and `sb`, runs back the way it came along the direction
/// they meet in: a curve on both surfaces runs along `n_a × n_b` one way
/// all along, unless it passes a point where they are tangent (a vertex,
/// in a valid body) or turns back. The way it runs is the way most of its
/// places run ([`RUNS`]); a stretch between two places where it does not
/// run plainly that way at its usual speed (it runs the other way, slows
/// to a stall, [`STALL`], or runs square to the direction) is followed in
/// [`BACK_STEPS`] steps a place, the distance it travels along the
/// direction there summed, and how far that falls from the most it had
/// reached is how far it runs back; a stretch none of whose places says
/// which way the faces meet (they are tangent along it) is passed over.
/// The most over the curve; 0 for a curve that is no spline, on a freeform
/// surface, or that cannot be asked.
/// Asked at [`RUN_PLACES`] places a span: a fold between two places that
/// both run plainly the way the curve runs is not seen. Every evaluation is
/// counted against the work bound.
pub(super) fn run_back(
    curve: &Curve3,
    range: (f64, f64),
    sa: &Surface,
    sb: &Surface,
) -> Result<f64, Spent> {
    if !matches!(curve, Curve3::Nurbs(_)) || !(analytic(sa) && analytic(sb)) {
        return Ok(0.0);
    }
    let (t0, t1) = range;
    if !(t0.is_finite() && t1.is_finite() && t1 > t0) {
        return Ok(0.0);
    }
    let places = spans(curve, range)
        .saturating_mul(RUN_PLACES)
        .clamp(LEAST_RUN_PLACES, MOST_RUN_PLACES);
    craft3d_geom::allowance::charge(places as u64);
    if craft3d_geom::allowance::exhausted() {
        return Err(Spent);
    }
    // The direction the two surfaces meet in at `p`, a unit vector; `None`
    // where it is not told.
    let meeting = |p: Vec3| -> Option<Vec3> {
        let (_, na) = distance(sa, p)?;
        let (_, nb) = distance(sb, p)?;
        let line = na.cross(nb);
        let l = line.length();
        (l > MEET_ANGLE && l.is_finite()).then_some(line * (1.0 / l))
    };
    // The cosine of the way the curve runs at `t` with that direction, and
    // its speed.
    let run = |t: f64| -> (Option<f64>, f64) {
        let (p, tangent) = curve.derivatives(t);
        let speed = tangent.length();
        let cos = meeting(p)
            .filter(|_| speed > 0.0 && speed.is_finite())
            .map(|w| tangent.dot(w) / speed);
        (cos, speed)
    };
    let at = |k: usize| t0 + (t1 - t0) * k as f64 / places as f64;
    let runs: Vec<(Option<f64>, f64)> = (0..=places).map(|k| run(at(k))).collect();
    let along = runs
        .iter()
        .filter(|r| r.0.is_some_and(|c| c > RUNS))
        .count();
    let against = runs
        .iter()
        .filter(|r| r.0.is_some_and(|c| c < -RUNS))
        .count();
    let way = if along >= against { 1.0 } else { -1.0 };
    let mean = runs.iter().map(|r| r.1).sum::<f64>() / runs.len().max(1) as f64;
    let plain =
        |r: &(Option<f64>, f64)| r.0.is_some_and(|cos| way * cos > RUNS) && r.1 >= STALL * mean;
    let mut deepest = 0.0_f64;
    let mut k = 0_usize;
    while k < places {
        // A stretch of intervals with an end that is not plain.
        let flagged = |k: usize| {
            !(runs.get(k).is_some_and(plain) && runs.get(k.saturating_add(1)).is_some_and(plain))
        };
        if !flagged(k) {
            k += 1;
            continue;
        }
        let first = k;
        while k < places && flagged(k) {
            k += 1;
        }
        // A stretch where no place says which way the faces meet (they are
        // tangent along it) is not followed: its steps would say nothing
        // either (the review's second round: a whole curve of such faces,
        // a million evaluations for nothing).
        if (first..=k).all(|j| runs.get(j).is_none_or(|r| r.0.is_none())) {
            continue;
        }
        let (lo, hi) = (at(first), at(k));
        let steps = (k - first).saturating_mul(BACK_STEPS);
        craft3d_geom::allowance::charge(steps as u64);
        if craft3d_geom::allowance::exhausted() {
            return Err(Spent);
        }
        let (mut gone, mut most) = (0.0_f64, 0.0_f64);
        let mut before = curve.eval(lo);
        for j in 1..=steps {
            let p = curve.eval(lo + (hi - lo) * j as f64 / steps as f64);
            if let Some(w) = meeting((p + before) * 0.5) {
                gone += way * (p - before).dot(w);
                most = most.max(gone);
                deepest = deepest.max(most - gone);
            }
            before = p;
        }
    }
    Ok(deepest)
}

/// What the faces that moved went through ([`swept`]).
pub(super) struct Swept {
    /// The edges that end in a vertex a moved face passed with the face
    /// over it, each with that face.
    pub edges: BTreeMap<EdgeId, FaceId>,
    /// Whether a face that shares no vertex with a moved face lies in the
    /// box that face went through.
    pub near: bool,
    /// Whether the vertices passed are the first of the body each moved
    /// face can have met on its way, so that the largest move that fits,
    /// found by trying smaller ones, is where the face first touches
    /// something ([`first_met`]). Where they may not be, a smaller move
    /// can pass every check and still run into a smooth face no vertex
    /// stands for, and no limit is said.
    pub first: bool,
}

/// Where the faces of a body lie: the box of each (none for a face that
/// cannot be boxed), made once for [`swept`] and [`pierced`]. The
/// vertices of a face are looked up only for a face whose box is in the
/// way of something: on a plate of two thousand holes, sets of them for
/// every face cost more than the checks.
pub(super) struct Layout {
    boxes: Vec<Option<Bbox3>>,
    /// The spans of the freeform faces asked about so far ([`spans_of`],
    /// those that reach the face's box), made when a face is first asked
    /// about; `None` for a face that has none to ask.
    spans: RefCell<BTreeMap<u32, Option<Rc<Vec<Span>>>>>,
}

impl Layout {
    pub(super) fn of(made: &Body) -> Self {
        Layout {
            boxes: (0..made.faces.len())
                .map(|i| made.face_bbox(FaceId(super::index_u32(i))).ok())
                .collect(),
            spans: RefCell::new(BTreeMap::new()),
        }
    }

    /// The spans of the freeform face `face` of `made` whose boxes reach
    /// the box of the face (a span of its surface that the face is cut
    /// clear of holds nothing of it). Made once per face and counted
    /// against the operation's work bound, a unit per sixteen spans.
    fn spans(&self, made: &Body, face: FaceId) -> Option<Rc<Vec<Span>>> {
        if let Some(known) = self.spans.borrow().get(&face.0) {
            return known.clone();
        }
        let found = made.face(face).and_then(|data| {
            let bounds = self.boxes.get(face.0 as usize)?.as_ref()?;
            let (lo, hi) = bounds.corners()?;
            let all = spans_of(&data.surface)?;
            craft3d_geom::allowance::charge((all.len() / 16) as u64 + 1);
            let kept: Vec<Span> = all.into_iter().filter(|s| s.reaches(lo, hi)).collect();
            (!kept.is_empty()).then(|| Rc::new(kept))
        });
        self.spans.borrow_mut().insert(face.0, found.clone());
        found
    }
}

/// One span of a freeform surface: the part of its parameters it covers,
/// and a box that holds the surface there: the box of the control points
/// that bear on the span, in whose hull the surface lies (its weights are
/// positive).
#[derive(Clone, Copy, Debug)]
struct Span {
    u: (f64, f64),
    v: (f64, f64),
    lo: Vec3,
    hi: Vec3,
    /// The box of the same control points about the directions they run
    /// in ([`Turned`]): the same box, moved, whatever frame the body lies
    /// in, where `lo` and `hi` hold the control points along the world's
    /// axes and grow loose when the body is turned against them.
    turned: Option<Turned>,
}

/// A box about three directions of its own: its middle, the directions
/// (orthonormal), and its half widths along them.
#[derive(Clone, Copy, Debug)]
struct Turned {
    centre: Vec3,
    axes: [Vec3; 3],
    half: [f64; 3],
}

impl Turned {
    /// The box of the control points `net` (rows along u, each along v)
    /// about the directions the net runs in: from its first row to its
    /// last, and from its first column to its last, made square to the
    /// first. `None` for a net with no direction (all its points one) or
    /// a number that is not finite.
    fn of(net: &[Vec<Vec3>]) -> Option<Turned> {
        let (first, last) = (net.first()?, net.last()?);
        let mut along_u = Vec3::ZERO;
        for (a, b) in first.iter().zip(last) {
            along_u += *b - *a;
        }
        let mut along_v = Vec3::ZERO;
        for row in net {
            along_v += *row.last()? - *row.first()?;
        }
        let one = along_u.normalized().or_else(|| along_v.normalized())?;
        let square = |v: Vec3| v - one * v.dot(one);
        // A second direction: the net's other one, or, where that runs
        // with the first, the world's axis least along the first (the
        // only place a frame shows: a net drawn into a line).
        let two = square(along_v).normalized().or_else(|| {
            [
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Vec3::new(0.0, 0.0, 1.0),
            ]
            .into_iter()
            .min_by(|a, b| a.dot(one).abs().total_cmp(&b.dot(one).abs()))
            .and_then(|axis| square(axis).normalized())
        })?;
        let three = one.cross(two).normalized()?;
        let axes = [one, two, three];
        let origin = *first.first()?;
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for p in net.iter().flatten() {
            for (k, axis) in axes.iter().enumerate() {
                let at = (*p - origin).dot(*axis);
                if let (Some(l), Some(h)) = (lo.get_mut(k), hi.get_mut(k)) {
                    *l = l.min(at);
                    *h = h.max(at);
                }
            }
        }
        let mut centre = origin;
        let mut half = [0.0; 3];
        for k in 0..3 {
            let (l, h) = (*lo.get(k)?, *hi.get(k)?);
            if !(l.is_finite() && h.is_finite()) {
                return None;
            }
            centre += *axes.get(k)? * (0.5 * (l + h));
            *half.get_mut(k)? = 0.5 * (h - l);
        }
        centre.is_finite().then_some(Turned { centre, axes, half })
    }

    /// The part of [0, 1] along `from` + s `along` inside the box grown by
    /// `reach`.
    fn clip(&self, from: Vec3, along: Vec3, reach: f64) -> Option<(f64, f64)> {
        let at = from - self.centre;
        let (mut a, mut b) = (0.0_f64, 1.0_f64);
        for (axis, half) in self.axes.iter().zip(self.half) {
            let (o, d, h) = (at.dot(*axis), along.dot(*axis), half + reach);
            if d == 0.0 {
                if o.abs() > h {
                    return None;
                }
                continue;
            }
            let (s0, s1) = ((-h - o) / d, (h - o) / d);
            let (s0, s1) = if s0 <= s1 { (s0, s1) } else { (s1, s0) };
            a = a.max(s0);
            b = b.min(s1);
            if a > b || a.is_nan() || b.is_nan() {
                return None;
            }
        }
        Some((a, b))
    }
}

impl Span {
    fn middle(&self) -> (f64, f64) {
        (0.5 * (self.u.0 + self.u.1), 0.5 * (self.v.0 + self.v.1))
    }

    /// Whether the span's box shares a point with the box `lo`, `hi`.
    fn reaches(&self, lo: Vec3, hi: Vec3) -> bool {
        self.lo.x <= hi.x
            && lo.x <= self.hi.x
            && self.lo.y <= hi.y
            && lo.y <= self.hi.y
            && self.lo.z <= hi.z
            && lo.z <= self.hi.z
    }

    /// How far `point` is from the span's box, by the largest of its
    /// three coordinates' distances (nothing inside it; infinitely far for
    /// a point that is no point, which `f64::max` would place inside).
    fn off(&self, point: Vec3) -> f64 {
        if !point.is_finite() {
            return f64::INFINITY;
        }
        let out = |x: f64, lo: f64, hi: f64| (lo - x).max(x - hi).max(0.0);
        out(point.x, self.lo.x, self.hi.x)
            .max(out(point.y, self.lo.y, self.hi.y))
            .max(out(point.z, self.lo.z, self.hi.z))
    }

    /// How near `point` is to the span, to choose where a walk starts:
    /// [`Span::off`], and among spans whose boxes hold it alike (the boxes
    /// of neighbouring spans overlap) the square of its distance from the
    /// box's middle, so that the walk starts in the span most likely to
    /// hold its foot.
    fn rank(&self, point: Vec3) -> Rank {
        let centre = (self.lo + self.hi) * 0.5;
        (self.off(point), (point - centre).length_squared())
    }
}

/// How near a point is to a span ([`Span::rank`]).
type Rank = (f64, f64);

/// Parameters on a surface: where a walk starts.
type Params = (f64, f64);

/// Where the walks of each step of a path start ([`starts`]).
type Starts = Vec<Option<Params>>;

/// Whether the rank `a` is nearer than `b`.
fn nearer(a: Rank, b: Rank) -> bool {
    a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)).is_lt()
}

/// Most spans of one freeform surface that are boxed: a surface with more
/// is not asked ([`swept`], [`pierced`]).
const MOST_SPANS: usize = 1 << 18;

/// The spans of a Bézier or NURBS surface, each with the box of the
/// control points that bear on it (for a NURBS surface of degrees p and q,
/// the p + 1 by q + 1 control points of the span: no knot is inserted).
/// `None` for the other kinds of surface, for a surface with a weight that
/// is not positive or a number that is not finite (its hull holds nothing
/// to go by), and for one of more than [`MOST_SPANS`] spans.
fn spans_of(surface: &Surface) -> Option<Vec<Span>> {
    match surface {
        Surface::Bezier(patch) => {
            let (lo, hi) = patch.control_bbox().corners()?;
            (lo.is_finite() && hi.is_finite()).then(|| {
                let net: Vec<Vec<Vec3>> = (0..=patch.degree_u())
                    .map(|i| {
                        (0..=patch.degree_v())
                            .filter_map(|j| patch.control_point(i, j))
                            .collect()
                    })
                    .collect();
                vec![Span {
                    u: (0.0, 1.0),
                    v: (0.0, 1.0),
                    lo,
                    hi,
                    turned: Turned::of(&net),
                }]
            })
        }
        Surface::Nurbs(spline) => {
            let (p, q) = spline.degrees();
            let (count_u, count_v) = spline.counts();
            let points = spline.control_points();
            if !spline.weights().iter().all(|w| w.is_finite() && *w > 0.0)
                || !points.iter().all(|c| c.is_finite())
            {
                return None;
            }
            // The knot spans of one direction inside its domain: the index
            // of the last control point that bears on each, and its range.
            let ranges = |knots: &[f64], degree: usize, count: usize| -> Vec<(usize, (f64, f64))> {
                (degree..count)
                    .filter_map(|k| {
                        let (lo, hi) = (*knots.get(k)?, *knots.get(k.checked_add(1)?)?);
                        (lo.is_finite() && hi.is_finite() && hi > lo).then_some((k, (lo, hi)))
                    })
                    .collect()
            };
            let along_u = ranges(spline.knots_u(), p, count_u);
            let along_v = ranges(spline.knots_v(), q, count_v);
            if along_u.len().checked_mul(along_v.len())? > MOST_SPANS {
                return None;
            }
            let mut found = Vec::with_capacity(along_u.len() * along_v.len());
            for (i, u) in &along_u {
                for (j, v) in &along_v {
                    let mut ends: Option<(Vec3, Vec3)> = None;
                    let mut net: Vec<Vec<Vec3>> = Vec::with_capacity(p + 1);
                    for row in i.checked_sub(p)?..=*i {
                        let mut line = Vec::with_capacity(q + 1);
                        for column in j.checked_sub(q)?..=*j {
                            let c = *points.get(row.checked_mul(count_v)?.checked_add(column)?)?;
                            ends = Some(match ends {
                                Some((lo, hi)) => (lo.min(c), hi.max(c)),
                                None => (c, c),
                            });
                            line.push(c);
                        }
                        net.push(line);
                    }
                    let (lo, hi) = ends?;
                    found.push(Span {
                        u: *u,
                        v: *v,
                        lo,
                        hi,
                        turned: Turned::of(&net),
                    });
                }
            }
            (!found.is_empty()).then_some(found)
        }
        _ => None,
    }
}

/// Where a freeform face that moved lay and lies: the spans of its surface
/// before and after, for the vertices it may have gone past ([`swept`]).
struct Sweep {
    was: Vec<Span>,
    is: Vec<Span>,
    /// Whether the two surfaces have the same spans, each over the same
    /// parameters (a face moved as it is, or offset knot for knot): a
    /// point of the face then went from a span's box before to the same
    /// span's box after.
    paired: bool,
    tol: f64,
}

impl Sweep {
    /// `None` where either surface has no spans to go by ([`spans_of`]).
    /// Counted against the operation's work bound, a unit per sixteen
    /// spans.
    fn of(was: &Surface, is: &Surface, tol: f64) -> Option<Self> {
        let (was, is) = (spans_of(was)?, spans_of(is)?);
        craft3d_geom::allowance::charge((was.len().saturating_add(is.len()) / 16) as u64 + 1);
        let paired =
            was.len() == is.len() && was.iter().zip(&is).all(|(a, b)| a.u == b.u && a.v == b.v);
        Some(Sweep {
            was,
            is,
            paired,
            tol,
        })
    }

    /// Where the walks of a vertex that lay at `old` and lies at `new`
    /// start, on the surface before and on the surface after: the middle
    /// of the span that went past it. `None` for a vertex no span went
    /// past. Counted, a unit per 64 spans looked at.
    ///
    /// Where the spans are paired, a span went past the vertex if the box
    /// of its two boxes holds it, grown by a quarter of how far the box
    /// moved (a point that turns about an axis leaves the line between
    /// its two places by less than that, up to a turn of 100 degrees) and
    /// by the tolerance; of those, the one whose boxes are nearest the
    /// vertex ([`Span::rank`]). Where they are not, every vertex is asked,
    /// from the span nearest it on each surface.
    fn starts(&self, old: Vec3, new: Vec3) -> Option<((f64, f64), (f64, f64))> {
        craft3d_geom::allowance::charge(
            (self.was.len().saturating_add(self.is.len()) / 64) as u64 + 1,
        );
        let nearest = |spans: &[Span], point: Vec3| {
            let mut best: Option<(Rank, &Span)> = None;
            for span in spans {
                let rank = span.rank(point);
                if rank.0.is_finite() && best.is_none_or(|(least, _)| nearer(rank, least)) {
                    best = Some((rank, span));
                }
            }
            best.map(|(_, s)| s.middle())
        };
        if !self.paired {
            return Some((nearest(&self.was, old)?, nearest(&self.is, new)?));
        }
        let mut best: Option<(Rank, Params)> = None;
        for (a, b) in self.was.iter().zip(&self.is) {
            let moved = ((b.lo + b.hi) - (a.lo + a.hi)).length() * 0.5;
            let reach = 0.25 * moved + self.tol;
            let way = Span {
                lo: a.lo.min(b.lo),
                hi: a.hi.max(b.hi),
                ..*a
            };
            if !(way.off(old) <= reach || way.off(new) <= reach) {
                continue;
            }
            let (ra, rb) = (a.rank(old), b.rank(new));
            let rank = (ra.0 + rb.0, ra.1 + rb.1);
            if rank.0.is_finite() && best.is_none_or(|(least, _)| nearer(rank, least)) {
                best = Some((rank, a.middle()));
            }
        }
        best.map(|(_, middle)| (middle, middle))
    }
}

/// For each step of an edge followed as `followed`, where a walk onto a
/// freeform face may start: the middle of the span, among the face's
/// `spans` whose boxes come within `reach` of the stretch before or after
/// the step (the box of its two ends: the curve between them lies within
/// `reach` of it), whose box is nearest the step ([`Span::rank`]). `None` for a step near
/// no span, and for an edge near none at all: between two steps near no
/// span the edge cannot cross the face. Counted against the operation's
/// work bound, a unit per 64 boxes held against each other.
fn starts(spans: &[Span], followed: &Path, reach: f64) -> Option<Vec<Option<(f64, f64)>>> {
    let grow = Vec3::new(reach, reach, reach);
    let near: Vec<&Span> = spans
        .iter()
        .filter(|s| s.reaches(followed.lo - grow, followed.hi + grow))
        .collect();
    let steps = followed.points.len();
    let held = spans.len().saturating_add(near.len().saturating_mul(steps));
    craft3d_geom::allowance::charge((held / 64) as u64 + 1);
    if near.is_empty() {
        return None;
    }
    // Per step: how near the nearest span found so far is ([`Span::rank`]),
    // and its middle.
    let mut found: Vec<Option<(Rank, Params)>> = vec![None; steps];
    for (k, ends) in followed.points.windows(2).enumerate() {
        let [a, b] = ends else {
            continue;
        };
        let (lo, hi) = (a.min(*b) - grow, a.max(*b) + grow);
        for span in near.iter().filter(|s| s.reaches(lo, hi)) {
            for (at, point) in [(k, a), (k + 1, b)] {
                let rank = span.rank(*point);
                if let Some(slot) = found.get_mut(at)
                    && slot.is_none_or(|(least, _)| nearer(rank, least))
                {
                    *slot = Some((rank, span.middle()));
                }
            }
        }
    }
    found
        .iter()
        .any(Option::is_some)
        .then(|| found.iter().map(|f| f.map(|(_, middle)| middle)).collect())
}

/// The signed distance from `point` to the freeform `surface` (along its
/// normal, as [`distance`] gives it) by one walk from the parameters
/// `start` ([`Surface::project_from`]: a few evaluations, where the search
/// over the whole surface takes hundreds), with the parameters of the
/// foot and the foot. `None` unless the walk settled square to the
/// surface ([`super::SQUARE`]): one held at a border of the surface, one
/// that did not settle, and one that met a number that is none say
/// nothing.
fn walked(surface: &Surface, point: Vec3, start: (f64, f64)) -> Option<(f64, (f64, f64), Vec3)> {
    let ((u, v), (foot, du, dv)) = surface.project_from_with_derivatives(point, start).ok()?;
    let normal = du.cross(dv).normalized()?;
    let offset = point - foot;
    let along = offset.dot(normal);
    let aside = (offset - normal * along).length();
    let square = aside <= super::SQUARE * offset.length() + 1e-15 * (1.0 + point.length());
    (square && along.is_finite() && foot.is_finite()).then_some((along, (u, v), foot))
}

/// Halvings of the search for where an edge crosses a surface.
const CUT_STEPS: usize = 48;

/// Most steps a stretch of a straight edge is followed in against a
/// freeform face ([`pierced`]).
const LINE_STEPS: usize = 64;

/// The stretches of the straight edge `edge` that lie in the boxes of
/// `spans` grown by `reach` (where alone the surface can be), each
/// followed in two steps for every span whose box holds it (at most
/// [`LINE_STEPS`]); stretches that overlap or touch are one. Each span is
/// held against the edge by the box's slabs, and counted against the
/// operation's work bound, a unit per 64 spans.
fn line_stretches(edge: &Edge, spans: &[Span], reach: f64) -> Vec<Path> {
    let (a, b) = edge.range;
    let (p, q) = (edge.curve.eval(a), edge.curve.eval(b));
    craft3d_geom::allowance::charge((spans.len() / 64) as u64 + 1);
    if !(p.is_finite() && q.is_finite() && a.is_finite() && b.is_finite() && b > a) {
        return Vec::new();
    }
    let along = q - p;
    // The part of [0, 1] along the edge inside a box, by its three slabs.
    let clip = |lo: Vec3, hi: Vec3| -> Option<(f64, f64)> {
        let (mut from, mut to) = (0.0_f64, 1.0_f64);
        for (o, d, l, h) in [
            (p.x, along.x, lo.x - reach, hi.x + reach),
            (p.y, along.y, lo.y - reach, hi.y + reach),
            (p.z, along.z, lo.z - reach, hi.z + reach),
        ] {
            if d == 0.0 {
                if o < l || o > h {
                    return None;
                }
                continue;
            }
            let (s0, s1) = ((l - o) / d, (h - o) / d);
            let (s0, s1) = if s0 <= s1 { (s0, s1) } else { (s1, s0) };
            from = from.max(s0);
            to = to.min(s1);
            if from > to || from.is_nan() || to.is_nan() {
                return None;
            }
        }
        Some((from, to))
    };
    // By the span's turned box where it has one: the stretches, and so
    // the steps, are then those of the body, not of the frame it lies in
    // (in a turned frame the world's boxes of a long span reach far along
    // the edge, and the steps spread over it missed the dip of a face).
    let mut held: Vec<(f64, f64)> = spans
        .iter()
        .filter_map(|s| match &s.turned {
            Some(turned) => turned.clip(p, along, reach),
            None => clip(s.lo, s.hi),
        })
        .collect();
    held.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.total_cmp(&y.1)));
    // Merged, with how many spans' boxes each holds.
    let mut merged: Vec<(f64, f64, usize)> = Vec::new();
    for (from, to) in held {
        match merged.last_mut() {
            Some(last) if from <= last.1 => {
                last.1 = last.1.max(to);
                last.2 = last.2.saturating_add(1);
            }
            _ => merged.push((from, to, 1)),
        }
    }
    merged
        .into_iter()
        .filter_map(|(from, to, count)| {
            let steps = count.saturating_mul(2).clamp(2, LINE_STEPS);
            follow_over(edge, (a + (b - a) * from, a + (b - a) * to), steps)
        })
        .collect()
}

/// Whether the distance from a point to `surface` is a closed form (a
/// plane, a cylinder, a cone, a sphere, a torus). [`swept`] and [`pierced`]
/// ask it of every vertex and every step of an edge near a face, which a
/// freeform face answers by a search each time: on a plate with 240 wavy
/// slots, `pierced` alone, asked of the slots' freeform walls by a search
/// over the whole surface, took longer than the whole offset of the
/// plate's top had (the review of 2026-11-14). So a freeform face is
/// asked by walks, and only near its spans ([`starts`], [`Sweep`]).
fn analytic(surface: &Surface) -> bool {
    match surface {
        Surface::Plane(_)
        | Surface::Cylinder(_)
        | Surface::Cone(_)
        | Surface::Sphere(_)
        | Surface::Torus(_) => true,
        Surface::Bezier(_) | Surface::Nurbs(_) => false,
    }
}

/// The edges of `remade` that cross the surface of a face of `made` that
/// shares no vertex with them, on that face (or where that cannot be
/// told): per edge, the middles of the stretches the crossings cut it
/// into, and the first face it goes through (the module documentation).
/// Found from the edge followed in steps: a stretch that goes in and out
/// again between two steps is not seen. Of a freeform face only the steps
/// near one of its spans are asked, by walks ([`starts`], [`walked`]), and
/// a crossing counts only where the edge is found on the surface. Every
/// pair of an edge and a face near it is counted against the operation's
/// work bound, as are the spans looked at and every evaluation of a walk;
/// reaching it is [`Spent`].
pub(super) fn pierced(
    made: &Body,
    layout: &Layout,
    uses: &[Vec<FaceId>],
    remade: &BTreeSet<EdgeId>,
    tolerance: &Tolerance,
) -> Result<BTreeMap<EdgeId, (Vec<f64>, FaceId)>, Spent> {
    let tol = tolerance.linear;
    let mut found = BTreeMap::new();
    for id in remade {
        let Some(edge) = made.edge(*id) else {
            continue;
        };
        let Some(followed) = path(edge) else {
            continue;
        };
        let reach = followed.slack + tol;
        let grow = Vec3::new(reach, reach, reach);
        let around = Bbox3::from_corners(followed.lo - grow, followed.hi + grow);
        let own = uses.get(id.0 as usize).map_or(&[][..], Vec::as_slice);
        // The surfaces the edge lies on: those of its own faces.
        let lies_on: Vec<&Surface> = own
            .iter()
            .filter_map(|face| made.face(*face).map(|f| &f.surface))
            .collect();
        let mut cuts: Vec<f64> = Vec::new();
        let mut deepest: Vec<f64> = Vec::new();
        let mut through = None;
        for (index, bounds) in layout.boxes.iter().enumerate() {
            let face = FaceId(super::index_u32(index));
            if !bounds.as_ref().is_some_and(|b| b.meets(&around, 0.0)) || own.contains(&face) {
                continue;
            }
            let Some(data) = made.face(face) else {
                continue;
            };
            // A face on a surface the edge lies on (another piece of the
            // surface of one of its own faces: a ring joined to its turned
            // copies is one ring's surface in many faces) is not crossed
            // by it: the edge's distance from that surface is rounding,
            // its signs from step to step a toss, and on a ring, where
            // `face_holds` cannot tell, every change of sign was taken for
            // a crossing on the face. Random design 20799495's hollow of
            // six joined rings cut its 228 edges into some 36 000 stretches
            // so, and the points beside them took 31 s of the shell's 51 s
            // (2026-12-03).
            if lies_on.contains(&&data.surface) {
                continue;
            }
            let vertices = craft3d_topo::face_vertices(made, face);
            if vertices.binary_search(&edge.start).is_ok()
                || vertices.binary_search(&edge.end).is_ok()
            {
                continue;
            }
            // Of a freeform face: where each step of the edge may start
            // its walk, for the steps that come near a span of the face. A
            // straight edge is one step, and a curved surface can come
            // through it between its ends with both ends on one side (the
            // floor of a slot under a spline wall that dips over its
            // middle): against a freeform face it is followed only along
            // the stretches of it that lie in the boxes of the face's
            // spans (grown by the tolerance), in steps of its own, two for
            // every span whose box holds the stretch (at most
            // [`LINE_STEPS`]), and looked at between them.
            let freeform = !analytic(&data.surface);
            // Each piece: the stretch followed (none for the whole edge as
            // `followed`), and where its steps start their walks.
            let pieces: Vec<(Option<Path>, Option<Starts>)> = if !freeform {
                vec![(None, None)]
            } else {
                let Some(spans) = layout.spans(made, face) else {
                    continue;
                };
                let paths: Vec<Option<Path>> = if matches!(edge.curve, Curve3::Line(_)) {
                    line_stretches(edge, &spans, reach)
                        .into_iter()
                        .map(Some)
                        .collect()
                } else {
                    vec![None]
                };
                let mut pieces = Vec::with_capacity(paths.len());
                for here in paths {
                    let near = starts(&spans, here.as_ref().unwrap_or(&followed), reach);
                    if craft3d_geom::allowance::exhausted() {
                        return Err(Spent);
                    }
                    if let Some(near) = near {
                        pieces.push((here, Some(near)));
                    }
                }
                if pieces.is_empty() {
                    continue;
                }
                pieces
            };
            let lined = freeform && matches!(edge.curve, Curve3::Line(_));
            craft3d_geom::allowance::charge(1);
            if craft3d_geom::allowance::exhausted() {
                return Err(Spent);
            }
            let mut places: Vec<f64> = Vec::new();
            // The dips of a straight edge through the surface between its
            // steps, each with where it crosses the surface on either side.
            let mut dips: Vec<(f64, Vec<f64>)> = Vec::new();
            for (here, starts) in &pieces {
                let here: &Path = here.as_ref().unwrap_or(&followed);
                // The edge's distance from the surface at `t`. From a freeform
                // surface by a walk, from the foot of the point asked about
                // before or else from `start` (the middle of a span the edge
                // is near there); a walk that does not end square to the
                // surface says nothing, and where the edge is near no span
                // nothing is asked.
                let foot: Cell<Option<(f64, f64)>> = Cell::new(None);
                let off = |t: f64, start: Option<(f64, f64)>| -> Option<f64> {
                    let point = edge.curve.eval(t);
                    if !freeform {
                        return distance(&data.surface, point).map(|(d, _)| d);
                    }
                    let Some(start) = start else {
                        foot.set(None);
                        return None;
                    };
                    let found = foot
                        .get()
                        .and_then(|from| walked(&data.surface, point, from))
                        .or_else(|| walked(&data.surface, point, start));
                    foot.set(found.map(|(_, at, _)| at));
                    found.map(|(d, _, _)| d)
                };
                let start_of = |k: usize| starts.as_ref().and_then(|s| s.get(k).copied().flatten());
                let mut sides: Vec<Option<f64>> = Vec::with_capacity(here.params.len());
                let mut feet: Vec<Option<(f64, f64)>> = Vec::with_capacity(here.params.len());
                for (k, t) in here.params.iter().enumerate() {
                    sides.push(off(*t, start_of(k)));
                    feet.push(foot.get());
                }
                if freeform && craft3d_geom::allowance::exhausted() {
                    return Err(Spent);
                }
                // Where the edge crosses the surface between two parameters on
                // either side of it, by halving.
                let crossing = |from: f64, to: f64, below: bool, start: Option<(f64, f64)>| {
                    let (mut lo, mut hi) = (from, to);
                    for _ in 0..CUT_STEPS {
                        let middle = 0.5 * (lo + hi);
                        match off(middle, start) {
                            Some(d) if (d < 0.0) == below => lo = middle,
                            Some(_) => hi = middle,
                            None => break,
                        }
                    }
                    0.5 * (lo + hi)
                };
                for (k, (ts, ds)) in here.params.windows(2).zip(sides.windows(2)).enumerate() {
                    let ([t0, t1], [first, second]) = (ts, ds) else {
                        continue;
                    };
                    // The walks between these two steps start where the first
                    // of them ended.
                    let start = start_of(k).or(start_of(k + 1));
                    foot.set(feet.get(k).copied().flatten());
                    let mut cuts: Vec<f64> = Vec::new();
                    let (d0, d1) = match (first, second) {
                        (Some(d0), Some(d1)) => (d0, d1),
                        // On a freeform surface a walk says nothing where the
                        // foot it looks for lies past the surface's border (a
                        // point beside a round, beyond where it meets the face
                        // it runs into); between such a step and one that has
                        // a distance the surface can still lie. Looked for
                        // from the step that has one: the last place towards
                        // the other whose walk ends square (by halving), and
                        // the crossing between the two where their sides
                        // differ.
                        (Some(d), None) | (None, Some(d)) if freeform && *d != 0.0 => {
                            let (known, unknown) = if first.is_some() {
                                (*t0, *t1)
                            } else {
                                (*t1, *t0)
                            };
                            let (mut lo, mut hi) = (known, unknown);
                            let mut last = None;
                            for _ in 0..CUT_STEPS {
                                let middle = 0.5 * (lo + hi);
                                match off(middle, start) {
                                    Some(at) => {
                                        lo = middle;
                                        last = Some(at);
                                    }
                                    None => hi = middle,
                                }
                            }
                            if last.is_some_and(|at| at != 0.0 && (at < 0.0) != (*d < 0.0)) {
                                foot.set(feet.get(k).copied().flatten());
                                cuts.push(crossing(known, lo, *d < 0.0, start));
                                cuts.retain(|at| off(*at, start).is_some_and(|d| d.abs() <= tol));
                            }
                            if craft3d_geom::allowance::exhausted() {
                                return Err(Spent);
                            }
                            places.extend(cuts);
                            continue;
                        }
                        _ => continue,
                    };
                    if (*d0 < 0.0 && *d1 > 0.0) || (*d0 > 0.0 && *d1 < 0.0) {
                        cuts.push(crossing(*t0, *t1, *d0 < 0.0, start));
                    } else if here.slack > 0.0 && *d0 != 0.0 && d0.abs().min(d1.abs()) <= reach {
                        // Both steps on one side and near the surface: a bend
                        // between them may dip through it and come back. Where
                        // it comes nearest (or goes farthest through), by
                        // thirds.
                        let side = d0.signum();
                        let depth = |t: f64| off(t, start).map(|d| side * d);
                        let (mut lo, mut hi) = (*t0, *t1);
                        for _ in 0..CUT_STEPS {
                            let (a, b) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
                            match (depth(a), depth(b)) {
                                (Some(da), Some(db)) if da < db => hi = b,
                                (Some(_), Some(_)) => lo = a,
                                _ => break,
                            }
                        }
                        let dip = 0.5 * (lo + hi);
                        if depth(dip).is_some_and(|d| d < 0.0) {
                            cuts.push(crossing(*t0, dip, *d0 < 0.0, start));
                            cuts.push(crossing(dip, *t1, *d0 > 0.0, start));
                        }
                    }
                    // On a freeform surface a place counts only where the edge
                    // is found on the surface there: two walks that settled on
                    // different folds of it differ in sign with nothing
                    // between them.
                    if freeform {
                        cuts.retain(|at| off(*at, start).is_some_and(|d| d.abs() <= tol));
                        if craft3d_geom::allowance::exhausted() {
                            return Err(Spent);
                        }
                    }
                    places.extend(cuts);
                }
                // A straight edge against a freeform face: where the surface
                // can bulge through it between two of its steps, all on one
                // side. Looked for about each step that is nearer the surface
                // than the steps beside it (a sampled least distance) by no
                // more than the distance changes from it to them, and the
                // tolerance: there a smooth surface can come through between
                // them, and the least distance about it is found, by golden
                // section, from the step before to the step after; where it
                // is through, the two places it crosses are found by halving.
                // Elsewhere the steps say the surface is too far for it.
                if lined {
                    let last = sides.len().saturating_sub(1);
                    for k in 0..=last {
                        let Some(Some(d)) = sides.get(k).copied() else {
                            continue;
                        };
                        if d == 0.0 {
                            continue;
                        }
                        let side = d.signum();
                        // The distance at a neighbour, on the same side.
                        let beside = |j: Option<usize>| -> Option<Option<f64>> {
                            let Some(j) = j else {
                                return Some(None);
                            };
                            match sides.get(j).copied().flatten() {
                                Some(e) if e.signum() == side => Some(Some(e.abs())),
                                _ => None,
                            }
                        };
                        let (Some(before), Some(after)) = (
                            beside(k.checked_sub(1)),
                            beside((k < last).then_some(k + 1)),
                        ) else {
                            continue;
                        };
                        let here_off = d.abs();
                        if before.is_some_and(|b| b < here_off)
                            || after.is_some_and(|a| a < here_off)
                        {
                            continue;
                        }
                        let change = before
                            .map_or(0.0, |b| b - here_off)
                            .max(after.map_or(0.0, |a| a - here_off));
                        if here_off > change + tol {
                            continue;
                        }
                        let (Some(&lo_t), Some(&hi_t)) = (
                            here.params.get(k.saturating_sub(1)),
                            here.params.get((k + 1).min(last)),
                        ) else {
                            continue;
                        };
                        let start = start_of(k);
                        foot.set(feet.get(k).copied().flatten());
                        let depth = |t: f64| off(t, start).map(|e| side * e);
                        // Golden section for the least of `depth`, until it is
                        // found through, the bracket is tight, or the least
                        // found is further from the surface than the distance
                        // changes from it to the bracket's ends (by the same
                        // rule as the steps: the surface cannot come through
                        // there).
                        const GOLD: f64 = 0.618_033_988_749_894_9;
                        let (mut a, mut b) = (lo_t, hi_t);
                        let (mut fa, mut fb) =
                            (before.unwrap_or(here_off), after.unwrap_or(here_off));
                        let mut p = b - GOLD * (b - a);
                        let mut q = a + GOLD * (b - a);
                        let (mut fp, mut fq) = (depth(p), depth(q));
                        let mut through = None;
                        for _ in 0..CUT_STEPS {
                            let (Some(vp), Some(vq)) = (fp, fq) else {
                                break;
                            };
                            if vp < 0.0 {
                                through = Some(p);
                                break;
                            }
                            if vq < 0.0 {
                                through = Some(q);
                                break;
                            }
                            let least = vp.min(vq);
                            // Tight: the bracket is the rounding of the
                            // parameter, or the distance changes across it by
                            // less than an eighth of the tolerance, so that no
                            // place in it is further through than a sixteenth
                            // of the tolerance below the least found (a smooth
                            // least by the parabola through the three).
                            let tight = b - a <= 1e-12 * (hi_t - lo_t)
                                || (b - a).is_nan()
                                || fa.max(fb) - least < 0.125 * tol;
                            if least > fa.max(fb) - least + tol || tight {
                                break;
                            }
                            if vp < vq {
                                b = q;
                                fb = vq;
                                q = p;
                                fq = fp;
                                p = b - GOLD * (b - a);
                                fp = depth(p);
                            } else {
                                a = p;
                                fa = vp;
                                p = q;
                                fp = fq;
                                q = a + GOLD * (b - a);
                                fq = depth(q);
                            }
                        }
                        // Asked about at the dip itself, the deepest place
                        // found through, where the edge is found on the
                        // surface on either side of it.
                        if let Some(dip) = through {
                            let mut cuts = vec![
                                crossing(lo_t, dip, d < 0.0, start),
                                crossing(dip, hi_t, d > 0.0, start),
                            ];
                            cuts.retain(|at| off(*at, start).is_some_and(|e| e.abs() <= tol));
                            if !cuts.is_empty() {
                                dips.push((dip, cuts));
                            }
                        }
                        if craft3d_geom::allowance::exhausted() {
                            return Err(Spent);
                        }
                    }
                }
            }
            let on = |at: f64| {
                craft3d_topo::face_holds(made, data, tolerance, &[edge.curve.eval(at)])
                    .and_then(|held| held.first().copied())
                    .unwrap_or(true)
            };
            for at in places {
                if on(at) {
                    cuts.push(at);
                    through.get_or_insert(face);
                }
            }
            for (dip, crossings) in dips {
                if crossings.iter().any(|at| on(*at)) {
                    deepest.push(dip);
                    through.get_or_insert(face);
                }
            }
        }
        let Some(through) = through else {
            continue;
        };
        // The middles of the stretches the crossings cut the edge into (an
        // edge not cut is asked about at its middle already, `buried`),
        // and the dips.
        cuts.sort_by(f64::total_cmp);
        let mut middles: Vec<f64> = Vec::new();
        if !cuts.is_empty() {
            let mut ends = vec![edge.range.0];
            ends.extend(cuts);
            ends.push(edge.range.1);
            middles.extend(ends.windows(2).filter_map(|w| match w {
                [a, b] if b > a => Some(0.5 * (a + b)),
                _ => None,
            }));
        }
        middles.extend(deepest);
        middles.sort_by(f64::total_cmp);
        found.insert(*id, (middles, through));
    }
    Ok(found)
}

/// The vertices of `body` the faces of `surfaces` passed on their way to
/// where they are in `made`, as the edges that end in them, and whether a
/// face far from a moved one lies in its way (the module documentation).
/// A vertex both bodies have is looked at; one that is new in `made` was
/// nowhere before.
pub(super) fn swept(
    body: &Body,
    made: &Body,
    layout: &Layout,
    surfaces: &BTreeMap<FaceId, Surface>,
    tolerance: &Tolerance,
) -> Result<Swept, Spent> {
    let tol = tolerance.linear;
    let mut found = Swept {
        edges: BTreeMap::new(),
        near: false,
        first: true,
    };
    let boxes = &layout.boxes;
    for face in surfaces.keys() {
        let (Some(was), Some(is)) = (body.face(*face), made.face(*face)) else {
            continue;
        };
        let (Ok(from), Some(Some(to))) = (body.face_bbox(*face), boxes.get(face.0 as usize)) else {
            continue;
        };
        let (Some((flo, fhi)), Some((tlo, thi))) = (from.corners(), to.corners()) else {
            continue;
        };
        let way = Bbox3::from_corners(flo.min(tlo), fhi.max(thi));
        let own = craft3d_topo::face_vertices(made, *face);
        if !found.near {
            found.near = boxes.iter().enumerate().any(|(i, b)| {
                i != face.0 as usize
                    && b.as_ref().is_some_and(|b| b.meets(&way, 0.0))
                    && !craft3d_topo::share(
                        &craft3d_topo::face_vertices(made, FaceId(super::index_u32(i))),
                        &own,
                    )
            });
        }
        // Where its vertices went is asked of a face on a plane, a
        // cylinder, a cone, a sphere or a torus in closed form
        // ([`analytic`]), and of a freeform face by walks from the spans
        // the vertex is near ([`Sweep`]); a face that changed from the one
        // kind to the other is not asked.
        let sweep = match (analytic(&was.surface), analytic(&is.surface)) {
            (true, true) => None,
            (false, false) => {
                let sweep = Sweep::of(&was.surface, &is.surface, tol);
                if craft3d_geom::allowance::exhausted() {
                    return Err(Spent);
                }
                match sweep {
                    Some(sweep) => Some(sweep),
                    None => continue,
                }
            }
            _ => continue,
        };
        // The nearest of the vertices passed, as it lay before the face
        // (its distance, and which side of the face that was).
        let mut nearest: Option<(f64, f64)> = None;
        for (index, (old, new)) in body.vertices.iter().zip(&made.vertices).enumerate() {
            let vertex = VertexId(super::index_u32(index));
            if !(way.contains(old.point, tol) || way.contains(new.point, tol))
                || own.binary_search(&vertex).is_ok()
            {
                continue;
            }
            craft3d_geom::allowance::charge(1);
            if craft3d_geom::allowance::exhausted() {
                return Err(Spent);
            }
            let (d0, d1, foot) = match &sweep {
                None => {
                    let (Some((d0, _)), Some((d1, out))) = (
                        distance(&was.surface, old.point),
                        distance(&is.surface, new.point),
                    ) else {
                        continue;
                    };
                    (d0, d1, new.point - out * d1)
                }
                Some(sweep) => {
                    // Where the vertex lay from the face before and where
                    // it lies now, each by a walk from the span it is
                    // near; a vertex near no span, and a walk that does
                    // not end square to the surface, say nothing.
                    let asked = sweep.starts(old.point, new.point).and_then(|(from, to)| {
                        let (d0, _, _) = walked(&was.surface, old.point, from)?;
                        let (d1, _, foot) = walked(&is.surface, new.point, to)?;
                        Some((d0, d1, foot))
                    });
                    if craft3d_geom::allowance::exhausted() {
                        return Err(Spent);
                    }
                    let Some(asked) = asked else {
                        continue;
                    };
                    asked
                }
            };
            let passed = (d0 > tol && d1 <= tol) || (d0 < -tol && d1 >= -tol);
            if !passed {
                continue;
            }
            // Its foot on the face as it is now: on the face, or not to
            // be told (the question beside its edges decides either way).
            let over = craft3d_topo::face_holds(made, is, tolerance, &[foot])
                .and_then(|held| held.first().copied())
                .unwrap_or(true);
            if !over {
                continue;
            }
            // The edges that end in it.
            for (at, edge) in made.edges.iter().enumerate() {
                if edge.start == vertex || edge.end == vertex {
                    found
                        .edges
                        .entry(EdgeId(super::index_u32(at)))
                        .or_insert(*face);
                }
            }
            if nearest.is_none_or(|(least, _)| d0.abs() < least) {
                nearest = Some((d0.abs(), d0.signum()));
            }
        }
        if let Some((least, side)) = nearest
            && !first_met(made, layout, *face, &was.surface, &way, least, side, tol)
        {
            found.first = false;
        }
    }
    Ok(found)
}

/// Whether nothing of the body lay nearer before the flat face `face`
/// (on `was` before it moved, its way the box `way`) than a vertex at
/// `least` on the side `side` of it: so that the face, moved toward that
/// vertex, meets nothing sooner.
///
/// Told only where it can be told from vertices: every face that shares
/// no vertex with `face` and whose box lies in its way has to be a plane
/// parallel to it or a cylinder along its normal (each is nearest the face
/// at its vertices), and none of their vertices may lie nearer than
/// `least`. Any other face in the way (a cone, whose point has no vertex:
/// a drilled hole's bottom; a ball, a ring, a freeform face, a face at a
/// slant) can be met between its vertices, where nothing looks: `false`,
/// and so is a face that moved and is no plane.
#[allow(clippy::too_many_arguments)]
fn first_met(
    made: &Body,
    layout: &Layout,
    face: FaceId,
    was: &Surface,
    way: &Bbox3,
    least: f64,
    side: f64,
    tol: f64,
) -> bool {
    let Surface::Plane(plane) = was else {
        return false;
    };
    let normal = plane.frame().z();
    let own = craft3d_topo::face_vertices(made, face);
    for (index, bounds) in layout.boxes.iter().enumerate() {
        if index == face.0 as usize || !bounds.as_ref().is_some_and(|b| b.meets(way, 0.0)) {
            continue;
        }
        let vertices = craft3d_topo::face_vertices(made, FaceId(super::index_u32(index)));
        if craft3d_topo::share(&vertices, &own) {
            continue;
        }
        let along = match made.faces.get(index).map(|f| &f.surface) {
            Some(Surface::Plane(other)) => other.frame().z(),
            Some(Surface::Cylinder(other)) => other.frame().z(),
            _ => return false,
        };
        if along.cross(normal).length() > super::SQUARE {
            return false;
        }
        for vertex in &vertices {
            let Some(point) = made.vertex(*vertex).map(|v| v.point) else {
                return false;
            };
            match distance(was, point) {
                Some((d, _)) if side * d >= least - tol => {}
                _ => return false,
            }
        }
    }
    true
}

/// Whether a shell of `made` encloses a negative volume where the same
/// shell of `body` enclosed a positive one, or the other way round, each
/// beyond what its measure can be off by (`crate::lumps::outer_shells`):
/// the body turned inside out. A shell that cannot be measured, or whose
/// volume cannot be told from none, says nothing. Not counted against the
/// operation's work bound: what an operation is allowed must not depend
/// on whether its result is measured.
pub(super) fn inside_out(body: &Body, made: &Body, tolerance: &Tolerance) -> bool {
    let signs = |of: &Body| {
        let volumes = craft3d_geom::allowance::uncounted(|| craft3d_topo::shell_volumes(of));
        crate::lumps::outer_shells(of, &volumes, tolerance).ok()
    };
    let Some(after) = signs(made) else {
        return false;
    };
    if !after.contains(&Some(false)) {
        return false;
    }
    let Some(before) = signs(body) else {
        return false;
    };
    before
        .iter()
        .zip(&after)
        .any(|(was, is)| matches!((was, is), (Some(a), Some(b)) if a != b))
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::panic)]

    use super::*;
    use craft3d_geom::{Circle, Line};
    use craft3d_math::Frame;

    fn line(a: Vec3, b: Vec3, start: u32, end: u32) -> Edge {
        Edge {
            curve: Curve3::Line(Line::through(a, b).unwrap()),
            range: (0.0, a.distance(b)),
            start: VertexId(start),
            end: VertexId(end),
        }
    }

    fn arc(centre: Vec3, radius: f64, range: (f64, f64), start: u32, end: u32) -> Edge {
        Edge {
            curve: Curve3::Circle(Circle::new(Frame::WORLD.at(centre).unwrap(), radius).unwrap()),
            range,
            start: VertexId(start),
            end: VertexId(end),
        }
    }

    fn meets(a: &Edge, b: &Edge, tol: f64) -> bool {
        meet(a, &path(a).unwrap(), b, &path(b).unwrap(), tol)
    }

    /// A circle that crosses a line, touches it, and stays a tolerance and
    /// a bit clear of it, at three scales: met, met, not met; either way
    /// round.
    #[test]
    fn a_circle_meets_a_line_it_crosses_or_touches_and_not_one_it_clears() {
        for k in [1e-3, 1.0, 1e6] {
            let tol = 1e-6 * k;
            let circle = arc(Vec3::new(0.0, 0.0, 0.0), 7.0 * k, (0.0, 2.0 * PI), 0, 0);
            let at = |y: f64| {
                line(
                    Vec3::new(-20.0 * k, y, 0.0),
                    Vec3::new(20.0 * k, y, 0.0),
                    1,
                    2,
                )
            };
            for (y, met) in [
                (3.0 * k, true),
                (7.0 * k, true),
                (7.0 * k + 0.5 * tol, true),
                (7.0 * k + 2.0 * tol, false),
                (9.0 * k, false),
            ] {
                assert_eq!(meets(&circle, &at(y), tol), met, "scale {k}, line at {y}");
                assert_eq!(meets(&at(y), &circle, tol), met, "scale {k}, line at {y}");
            }
        }
    }

    /// Two edges that share a vertex and leave it tangent to each other
    /// (a line and the arc of a round that runs on from it) do not meet:
    /// they are within the tolerance of each other for a stretch from the
    /// vertex on, and never part before it. The same arc turned back
    /// across the line meets it.
    #[test]
    fn edges_tangent_at_a_vertex_they_share_do_not_meet_there() {
        for k in [1e-3, 1.0, 1e6] {
            let tol = 1e-6 * k;
            let along = line(
                Vec3::new(-10.0 * k, 0.0, 0.0),
                Vec3::new(0.0, 0.0, 0.0),
                0,
                1,
            );
            // The arc about (0, 10) from its lowest point, where it is
            // tangent to the line, a quarter turn up.
            let round = arc(
                Vec3::new(0.0, 10.0 * k, 0.0),
                10.0 * k,
                (1.5 * PI, 2.0 * PI),
                1,
                2,
            );
            assert!(!meets(&along, &round, tol), "scale {k}");
            assert!(!meets(&round, &along, tol), "scale {k}");
            // Three quarters of the circle about (0, -5), from its highest
            // point: a line on from the vertex touches it there only.
            let back = arc(
                Vec3::new(0.0, -5.0 * k, 0.0),
                5.0 * k,
                (0.5 * PI, 2.0 * PI),
                1,
                2,
            );
            let longer = line(
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(10.0 * k, 0.0, 0.0),
                1,
                3,
            );
            assert!(!meets(&longer, &back, tol), "scale {k}: only at the vertex");
            let lower = line(
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(10.0 * k, -10.0 * k, 0.0),
                1,
                3,
            );
            assert!(meets(&lower, &back, tol), "scale {k}: across the arc");
            assert!(meets(&back, &lower, tol), "scale {k}: across the arc");
        }
    }

    /// Lines that cross, lines that lie on each other, and lines that
    /// pass a tolerance and a bit apart.
    #[test]
    fn lines_meet_where_they_cross_or_lie_on_each_other() {
        let tol = 1e-6;
        let a = line(Vec3::new(0.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 0.0), 0, 1);
        let across = line(Vec3::new(5.0, -1.0, 0.0), Vec3::new(5.0, 1.0, 0.0), 2, 3);
        let over = line(Vec3::new(5.0, -1.0, 3e-6), Vec3::new(5.0, 1.0, 3e-6), 2, 3);
        let on = line(Vec3::new(2.0, 0.0, 0.0), Vec3::new(8.0, 0.0, 0.0), 2, 3);
        let next = line(Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 5.0, 0.0), 1, 2);
        assert!(meets(&a, &across, tol));
        assert!(!meets(&a, &over, tol));
        assert!(meets(&a, &on, tol));
        assert!(!meets(&a, &next, tol), "a corner is a vertex they share");
    }

    /// A cubic along an edge of a block that runs out past the middle,
    /// back, and out again to the end (every point of it on the edge's
    /// line, so on both faces) is found running back where it runs back
    /// further than [`FOLD`] tolerances: by 0.19 of the edge, by 16 to 32
    /// tolerances (control points at 0.5 ± 0.0005 of the way) and by 1.4 to
    /// 2.8 (0.5 ± 0.0001); not by 0.045 to 0.09 of a tolerance
    /// (0.5 ± 0.00001), a fold within a fit's own band, nor run straight,
    /// nor folded where the edge given was folded already: not the
    /// operation's doing.
    #[test]
    fn a_spline_that_runs_back_along_where_its_faces_meet_is_found() {
        use craft3d_geom::NurbsCurve;
        for k in [1e-3, 1.0, 1e6] {
            let block = crate::primitives::block(&Frame::WORLD, 4.0 * k, 3.0 * k, 2.0 * k).unwrap();
            let uses = craft3d_topo::edge_faces(&block);
            let id = (0..block.edges.len())
                .find(|&i| uses[i].len() == 2)
                .map(|i| EdgeId(i as u32))
                .unwrap();
            let edge = block.edge(id).unwrap().clone();
            let (a, b) = (edge.curve.eval(edge.range.0), edge.curve.eval(edge.range.1));
            let spline = |s: [f64; 4]| {
                let ctrl: Vec<Vec3> = s.iter().map(|x| a + (b - a) * *x).collect();
                let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
                Curve3::Nurbs(NurbsCurve::polynomial(3, knots, ctrl).unwrap())
            };
            let with = |curve: Curve3| {
                let mut made = block.clone();
                made.edges[id.0 as usize].curve = curve;
                made.edges[id.0 as usize].range = (0.0, 1.0);
                made
            };
            let remade = BTreeSet::from([id]);
            let straight = with(spline([0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0]));
            let tolerance = Tolerance::new(1e-6 * k, 1e-9).unwrap();
            let found = |given: &Body, made: &Body| {
                reversed(given, made, &uses, &remade, &tolerance)
                    .ok()
                    .flatten()
                    .map(|(edge, _)| edge)
            };
            assert_eq!(found(&block, &straight), None, "scale {k}");
            // Out to 0.595 of the way, back to 0.405 and on to the end.
            let folded = with(spline([0.0, 1.5, -0.5, 1.0]));
            assert_eq!(found(&block, &folded), Some(id), "scale {k}");
            assert_eq!(found(&folded, &folded), None, "scale {k}");
            let deep = with(spline([0.0, 1.0005, -0.0005, 1.0]));
            assert_eq!(found(&block, &deep), Some(id), "scale {k}");
            let middle = with(spline([0.0, 1.0001, -0.0001, 1.0]));
            assert_eq!(found(&block, &middle), Some(id), "scale {k}");
            let shallow = with(spline([0.0, 1.00001, -0.00001, 1.0]));
            assert_eq!(found(&block, &shallow), None, "scale {k}");
        }
    }
}

#[cfg(test)]
mod freeform_tests {
    #![allow(clippy::unwrap_used, clippy::panic)]

    use super::*;
    use craft3d_geom::{Line, NurbsSurface};

    /// A bumpy cubic sheet of `across` by `along` spans over the square
    /// from the origin to (`across`, `along`), lifted by `lift`; with
    /// weights that are not all one if `rational`.
    fn sheet(across: usize, along: usize, lift: f64, rational: bool) -> Surface {
        let knots = |spans: usize| {
            let mut knots = vec![0.0; 4];
            knots.extend((1..spans).map(|i| i as f64));
            knots.extend([spans as f64; 4]);
            knots
        };
        let (count_u, count_v) = (across + 3, along + 3);
        let mut ctrl = Vec::with_capacity(count_u * count_v);
        let mut weights = Vec::with_capacity(count_u * count_v);
        for i in 0..count_u {
            for j in 0..count_v {
                let (x, y) = (
                    across as f64 * i as f64 / (count_u - 1) as f64,
                    along as f64 * j as f64 / (count_v - 1) as f64,
                );
                ctrl.push(Vec3::new(x, y, lift + 0.3 * ((i * 7 + j * 3) % 5) as f64));
                weights.push(if rational {
                    1.0 + 0.5 * ((i + j) % 3) as f64
                } else {
                    1.0
                });
            }
        }
        Surface::Nurbs(
            NurbsSurface::new(
                3,
                3,
                knots(across),
                knots(along),
                count_u,
                count_v,
                ctrl,
                weights,
            )
            .unwrap(),
        )
    }

    /// The surface over a span lies in the box of the control points that
    /// bear on the span, with weights that are one and with others.
    #[test]
    fn every_span_lies_in_the_box_of_its_control_points() {
        for rational in [false, true] {
            let surface = sheet(6, 4, 0.0, rational);
            let spans = spans_of(&surface).unwrap();
            assert_eq!(spans.len(), 24);
            for span in &spans {
                for a in 0..=4 {
                    for b in 0..=4 {
                        let u = span.u.0 + (span.u.1 - span.u.0) * f64::from(a) / 4.0;
                        let v = span.v.0 + (span.v.1 - span.v.0) * f64::from(b) / 4.0;
                        let off = span.off(surface.eval(u, v));
                        assert!(off <= 1e-12, "{span:?} at {u}, {v}: {off}");
                    }
                }
            }
        }
        // The other kinds have none.
        let plane = Surface::Plane(craft3d_geom::Plane::new(craft3d_math::Frame::WORLD));
        assert!(spans_of(&plane).is_none());
    }

    /// A surface of ten thousand spans is boxed span by span; one of more
    /// than [`MOST_SPANS`] is not asked at all.
    #[test]
    fn a_surface_of_many_spans_is_boxed_and_one_of_too_many_is_not() {
        let spans = spans_of(&sheet(100, 100, 0.0, false)).unwrap();
        assert_eq!(spans.len(), 10_000);
        assert!(spans_of(&sheet(600, 500, 0.0, false)).is_none());
    }

    /// Knots of a multiplicity that leaves spans of no width: those are
    /// not boxed, the others are and hold the surface; a row of control
    /// points drawn into one point (a pole, where the surface has no
    /// normal): a walk to it says nothing or how far, and never fails.
    #[test]
    fn spans_of_no_width_are_left_out_and_a_pole_says_nothing_or_how_far() {
        let (count_u, count_v) = (7, 4);
        let mut ctrl = Vec::new();
        for i in 0..count_u {
            for j in 0..count_v {
                let pole = i == 0;
                let (x, y) = if pole {
                    (0.0, 0.0)
                } else {
                    (i as f64, j as f64 - 1.5)
                };
                ctrl.push(Vec3::new(x, y, 0.2 * ((i + j) % 3) as f64));
            }
        }
        let surface = Surface::Nurbs(
            NurbsSurface::new(
                3,
                3,
                vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 2.0, 2.0, 2.0, 2.0],
                vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
                count_u,
                count_v,
                ctrl,
                vec![1.0; count_u * count_v],
            )
            .unwrap(),
        );
        let spans = spans_of(&surface).unwrap();
        assert_eq!(spans.len(), 2, "{spans:?}");
        for span in &spans {
            for a in 0..=4 {
                for b in 0..=4 {
                    let u = span.u.0 + (span.u.1 - span.u.0) * f64::from(a) / 4.0;
                    let v = span.v.0 + (span.v.1 - span.v.0) * f64::from(b) / 4.0;
                    assert!(
                        span.off(surface.eval(u, v)) <= 1e-12,
                        "{span:?} at {u}, {v}"
                    );
                }
            }
        }
        for point in [
            Vec3::new(0.0, 0.0, 0.5),
            Vec3::new(1e-9, 0.0, -0.5),
            Vec3::new(-2.0, 0.0, 0.0),
        ] {
            if let Some((d, _, foot)) = walked(&surface, point, spans[0].middle()) {
                assert!(d.is_finite() && foot.is_finite(), "{point:?}: {d}");
            }
        }
    }

    /// A walk onto the sheet from a span's middle ends square under a
    /// point over the sheet, with the distance along the normal; under a
    /// point beside the sheet it is held at the border and says nothing,
    /// and so does one for a point that is no point.
    #[test]
    fn a_walk_says_how_far_a_point_over_the_surface_is_and_nothing_beside_it() {
        let surface = sheet(6, 4, 0.0, false);
        let spans = spans_of(&surface).unwrap();
        let start = spans[9].middle();
        let (u, v) = (2.3, 1.7);
        let (foot, du, dv) = surface.derivatives(u, v);
        let normal = du.cross(dv).normalized().unwrap();
        for height in [0.4, -0.25, 1e-7] {
            let (d, at, found) = walked(&surface, foot + normal * height, start).unwrap();
            assert!((d - height).abs() < 1e-9, "{d} for {height}");
            assert!((at.0 - u).abs() < 1e-6 && (at.1 - v).abs() < 1e-6, "{at:?}");
            assert!(found.distance(foot) < 1e-6);
        }
        assert!(walked(&surface, Vec3::new(-3.0, 2.0, 0.5), start).is_none());
        assert!(walked(&surface, Vec3::new(f64::NAN, 2.0, 0.5), start).is_none());
        assert!(walked(&surface, Vec3::new(2.0, 2.0, 0.5), (f64::NAN, 0.0)).is_none());
    }

    fn straight(a: Vec3, b: Vec3) -> Path {
        path(&Edge {
            curve: Curve3::Line(Line::through(a, b).unwrap()),
            range: (0.0, a.distance(b)),
            start: VertexId(0),
            end: VertexId(1),
        })
        .unwrap()
    }

    /// An edge is asked about a freeform face only where it comes near a
    /// span of it: an edge through the sheet starts its walks from the
    /// span it goes through, an edge clear of every span's box is not
    /// asked at all.
    #[test]
    fn the_steps_of_an_edge_start_from_the_spans_they_are_near() {
        let surface = sheet(6, 4, 0.0, false);
        let spans = spans_of(&surface).unwrap();
        let through = straight(Vec3::new(2.5, 1.5, -3.0), Vec3::new(2.5, 1.5, 3.0));
        let found = starts(&spans, &through, 1e-6).unwrap();
        assert_eq!(found.len(), 2);
        // The boxes of the spans round where the edge meets the sheet hold
        // that place too (their control points overlap); the walk from the
        // one chosen ends where the search over the whole sheet does, under
        // and over the sheet.
        for (start, point) in found.into_iter().zip(&through.points) {
            let (d, _, foot) = walked(&surface, *point, start.unwrap()).unwrap();
            let (searched, _) = distance(&surface, *point).unwrap();
            assert!((d - searched).abs() < 1e-9, "{d} for {searched}");
            assert_eq!(d.signum(), point.z.signum(), "{d} at {point:?}");
            assert!(
                (foot.x - 2.5).abs() < 1.0 && (foot.y - 1.5).abs() < 1.0,
                "{foot:?}"
            );
        }
        let over = straight(Vec3::new(-1.0, 1.5, 5.0), Vec3::new(7.0, 1.5, 5.0));
        assert!(starts(&spans, &over, 1e-6).is_none());
        let beside = straight(Vec3::new(7.5, 1.5, -3.0), Vec3::new(7.5, 1.5, 3.0));
        assert!(starts(&spans, &beside, 1e-6).is_none());
    }

    /// A straight edge is followed against a freeform face only along the
    /// stretch of it that lies in the spans' boxes, in two steps for every
    /// span whose box holds it: a line across the sheet and beyond its
    /// ends is followed over the sheet alone; a line over it, or beside
    /// it, not at all.
    #[test]
    fn a_straight_edge_is_followed_where_the_spans_boxes_hold_it() {
        let surface = sheet(6, 4, 0.0, false);
        let spans = spans_of(&surface).unwrap();
        let across = Edge {
            curve: Curve3::Line(
                Line::through(Vec3::new(-2.0, 1.5, 0.5), Vec3::new(8.0, 1.5, 0.5)).unwrap(),
            ),
            range: (0.0, 10.0),
            start: VertexId(0),
            end: VertexId(1),
        };
        let found = line_stretches(&across, &spans, 1e-6);
        assert_eq!(found.len(), 1);
        let stretch = &found[0];
        let held = spans
            .iter()
            .filter(|s| {
                s.turned
                    .unwrap()
                    .clip(Vec3::new(-2.0, 1.5, 0.5), Vec3::new(10.0, 0.0, 0.0), 1e-6)
                    .is_some()
            })
            .count();
        assert!(held >= 6, "{held}");
        assert_eq!(stretch.params.len(), (2 * held).clamp(2, LINE_STEPS) + 1);
        // The spans' turned boxes hold the sheet over x from 0 to 6, and
        // lean with its control net a little past that.
        let (first, last) = (stretch.points[0], *stretch.points.last().unwrap());
        assert!(first.x <= 1e-5 && first.x > -0.5, "{first:?}");
        assert!(last.x >= 6.0 - 1e-5 && last.x < 6.5, "{last:?}");
        // The walks from those steps find the sheet under them.
        let starts = starts(&spans, stretch, 1e-6).unwrap();
        assert!(starts.iter().all(Option::is_some));
        for z in [5.0, -3.0] {
            let over = Edge {
                curve: Curve3::Line(
                    Line::through(Vec3::new(-2.0, 1.5, z), Vec3::new(8.0, 1.5, z)).unwrap(),
                ),
                ..across.clone()
            };
            assert!(line_stretches(&over, &spans, 1e-6).is_empty());
        }
        let beside = Edge {
            curve: Curve3::Line(
                Line::through(Vec3::new(-2.0, 9.0, 0.5), Vec3::new(8.0, 9.0, 0.5)).unwrap(),
            ),
            ..across.clone()
        };
        assert!(line_stretches(&beside, &spans, 1e-6).is_empty());
        let nowhere = Edge {
            range: (0.0, f64::NAN),
            ..across.clone()
        };
        assert!(line_stretches(&nowhere, &spans, 1e-6).is_empty());
    }

    /// A span's turned box is the body's, not the frame's: the sheet turned
    /// and carried far from the origin has boxes of the same half widths
    /// about the turned centres, and a line turned with it is held in the
    /// same stretch of them; where the world's boxes of the turned sheet
    /// are looser than its own.
    #[test]
    fn a_spans_turned_box_turns_with_the_body() {
        let surface = sheet(6, 4, 0.0, false);
        let Surface::Nurbs(spline) = &surface else {
            panic!("a spline sheet");
        };
        let place = craft3d_math::Transform::from_frame(
            &craft3d_math::Frame::new(
                Vec3::new(-27000.0, 41000.0, 13000.0),
                Vec3::new(2.0, 1.0, -3.0),
                Vec3::new(1.0, -0.5, 0.4),
            )
            .unwrap(),
        );
        let moved = Surface::Nurbs(
            NurbsSurface::new(
                3,
                3,
                spline.knots_u().to_vec(),
                spline.knots_v().to_vec(),
                spline.counts().0,
                spline.counts().1,
                spline
                    .control_points()
                    .iter()
                    .map(|p| place.point(*p))
                    .collect(),
                spline.weights().to_vec(),
            )
            .unwrap(),
        );
        let (here, there) = (spans_of(&surface).unwrap(), spans_of(&moved).unwrap());
        let (a, b) = (Vec3::new(-2.0, 1.5, 0.5), Vec3::new(8.0, 1.5, 0.5));
        let (pa, pb) = (place.point(a), place.point(b));
        let mut looser = 0;
        for (one, other) in here.iter().zip(&there) {
            let (t0, t1) = (one.turned.unwrap(), other.turned.unwrap());
            for k in 0..3 {
                assert!((t0.half[k] - t1.half[k]).abs() < 1e-9, "{t0:?} {t1:?}");
            }
            assert!(place.point(t0.centre).distance(t1.centre) < 1e-9);
            let (c0, c1) = (t0.clip(a, b - a, 1e-6), t1.clip(pa, pb - pa, 1e-6));
            match (c0, c1) {
                (Some((x0, y0)), Some((x1, y1))) => {
                    assert!(
                        (x0 - x1).abs() < 1e-9 && (y0 - y1).abs() < 1e-9,
                        "{c0:?} {c1:?}"
                    );
                }
                (None, None) => {}
                _ => panic!("{c0:?} {c1:?}"),
            }
            let volume = |s: &Span| (s.hi.x - s.lo.x) * (s.hi.y - s.lo.y) * (s.hi.z - s.lo.z);
            if volume(other) > 1.5 * volume(one) {
                looser += 1;
            }
        }
        assert!(
            looser > 0,
            "the world's boxes of the turned sheet are looser"
        );
    }

    /// A vertex is asked about a freeform face that moved where a span of
    /// it went past the vertex: between the sheet and the sheet lifted by
    /// 2, not beside them, not above them; where the two surfaces do not
    /// have the same spans, every vertex is asked, from the nearest span
    /// of each; and a vertex that is no point is not.
    #[test]
    fn a_vertex_is_asked_where_a_span_went_past_it() {
        let (was, is) = (sheet(6, 4, 0.0, false), sheet(6, 4, 2.0, false));
        let sweep = Sweep::of(&was, &is, 1e-6).unwrap();
        assert!(sweep.paired);
        let between = Vec3::new(2.5, 1.5, 1.6);
        let (from, to) = sweep.starts(between, between).unwrap();
        assert_eq!(from, to);
        assert!(
            (1.0..=4.0).contains(&from.0) && (0.0..=3.0).contains(&from.1),
            "{from:?}"
        );
        let (below, _, _) = walked(&was, between, from).unwrap();
        let (under, _, _) = walked(&is, between, to).unwrap();
        assert!(below > 0.0 && under < 0.0, "{below}, {under}");
        let beside = Vec3::new(9.0, 1.5, 1.6);
        assert!(sweep.starts(beside, beside).is_none());
        let above = Vec3::new(2.5, 1.5, 6.0);
        assert!(sweep.starts(above, above).is_none());
        let nowhere = Vec3::new(f64::NAN, 1.5, 1.6);
        assert!(sweep.starts(nowhere, nowhere).is_none());

        let finer = Sweep::of(&was, &sheet(12, 4, 2.0, false), 1e-6).unwrap();
        assert!(!finer.paired);
        assert!(finer.starts(between, between).is_some());
        assert!(finer.starts(beside, beside).is_some());
        assert!(finer.starts(nowhere, nowhere).is_none());
    }
}
