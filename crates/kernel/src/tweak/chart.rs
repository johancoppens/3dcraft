//! Whether the loops of a face cross, followed in its surface's parameters
//! (`docs/design/face-operations.md` › *An edge found again where its
//! faces meet now*, the review of 2026-12-02).
//!
//! **Why.** An edge found again where its two surfaces meet now
//! (`super::met_again`) lies on both surfaces and passes every check of
//! one edge; the face it bounds is still to be a region: its boundary
//! must not cross itself in the surface's parameters. `topo::check` does
//! not chart a face on a ring (closed both ways) and passes it. So a face
//! that holds such an edge is followed here before the body is taken, and
//! one whose boundary crosses itself is refused: the search for the
//! largest size that fits then ends short of it.
//!
//! **How.** Each edge of each loop is followed in steps from its start to
//! its end the way the loop uses it, each point taken to the surface's
//! parameters and moved by whole periods to the one before; a step is
//! halved while the middle of the curve lies more than a tolerance (read
//! in parameters) from the middle of its chord, or while it goes more
//! than an eighth of a period round. Two steps cross where each one's ends
//! lie on either side of the other's line by more than either step's
//! margin: twice how far the curve's middle lies from its chord, and ten
//! tolerances read in parameters (the region rule's). Steps that touch,
//! or come nearer than that, cross nothing here. On a surface that
//! closes, steps are also taken a period apart. Neighbouring steps of one
//! loop are not asked.
//!
//! **And room for the seams** ([`seam_room`]). A face on a ring whose
//! loops go round nothing is meshed by opening the ring along a circle
//! round its axis and one round its tube clear of every loop. Near where
//! the meeting changes its kind, the hole such an edge bounds can go
//! nearly all the way round the tube: the face is a region, but no seam
//! fits, and the regeneration's mesh refuses it (the review's random
//! design 20784158, its face's boundary *"crosses itself in parameter
//! space"* within 0.0002 of the limit, though no step of it crosses
//! another here). Such a face is held to a clear stretch of each closed
//! parameter at least a hundredth of the body's size long.
//!
//! **What is not said** ([`Charted::Unknown`]): a face on a freeform
//! surface (the third way never makes an edge there), a point that does
//! not lie on the surface within a hundred tolerances, a point at a pole
//! or an apex (where the parameter round the axis says nothing), a step
//! still a long way round after every halving, and a face that needs more
//! steps than [`MOST_FACE_STEPS`] or more pairs than [`MOST_PAIRS`].
//! Nothing is refused for what is not said.

// A comparison that is not a number must fail the test it is in.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use craft3d_geom::{Curve3, Surface};
use craft3d_math::{Tolerance, Vec3};
use craft3d_topo::{Body, EdgeId, FaceId};

/// What following a face's loops in its parameters says.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Charted {
    /// No two steps of its boundary cross.
    Clear,
    /// A step of the first edge crosses a step of the second (the same
    /// edge twice where it crosses itself).
    Crossing(EdgeId, EdgeId),
    /// The face cannot be followed without doubt: nothing is said.
    Unknown,
}

/// Steps an edge is first followed in: a line, and any other curve (a
/// spline at least twice per knot).
const LINE_STEPS: usize = 4;
const FIRST_STEPS: usize = 32;
/// How often a step may be halved.
const MOST_HALVINGS: usize = 12;
/// Most steps of one face; a face that needs more is not followed.
const MOST_FACE_STEPS: usize = 1 << 14;
/// Most pairs of steps looked at in one face.
const MOST_PAIRS: usize = 1 << 22;
/// The longest step round a surface that closes, as a share of its period.
const PERIOD_SHARE: f64 = 0.125;
/// How far each of two steps must lie on either side of the other to
/// cross, in tolerances read in parameters (the region rule's ten).
const MARGIN: f64 = 10.0;
/// How far a point followed may lie from where the surface puts its
/// parameters, in tolerances.
const OFF: f64 = 100.0;

/// A point of a loop in the surface's parameters, and a tolerance read
/// there in parameters.
#[derive(Clone, Copy, Debug)]
struct Placed {
    uv: [f64; 2],
    read: f64,
}

/// One step of a loop in the surface's parameters.
#[derive(Clone, Copy, Debug)]
struct Step {
    a: [f64; 2],
    b: [f64; 2],
    /// How far another step must lie on either side of it to cross it.
    margin: f64,
    edge: EdgeId,
    /// The loop it is a step of, its place there and the loop's steps.
    loop_: usize,
    at: usize,
    count: usize,
}

/// A step moved by whole periods, with its box (grown by its margin).
#[derive(Clone, Copy, Debug)]
struct Moved {
    step: usize,
    shift: [f64; 2],
    home: bool,
    lo: [f64; 2],
    hi: [f64; 2],
}

/// Two steps that cross, how deep (the least of the four distances of
/// one's ends from the other's line), and the larger of their margins.
#[derive(Clone, Copy, Debug)]
#[cfg_attr(not(test), allow(dead_code))]
pub(crate) struct Crossed {
    pub(crate) edges: (EdgeId, EdgeId),
    pub(crate) depth: f64,
    pub(crate) margin: f64,
}

/// `uv` moved by whole periods to lie nearest `near`.
fn nearest_turn(uv: (f64, f64), near: [f64; 2], periods: [Option<f64>; 2]) -> [f64; 2] {
    let mut out = [uv.0, uv.1];
    for ((slot, by), period) in out.iter_mut().zip(near).zip(periods) {
        let Some(period) = period else {
            continue;
        };
        let turns = ((by - *slot) / period).round();
        if turns.is_finite() {
            *slot += turns * period;
        }
    }
    out
}

/// `point` in the surface's parameters, moved by whole periods to lie
/// nearest `near` (as the surface gives them without it): `None` where
/// the point is not on the surface within [`OFF`] tolerances, or the
/// surface does not move with a parameter there (a pole, an apex).
fn place(
    surface: &Surface,
    point: Vec3,
    near: Option<[f64; 2]>,
    periods: [Option<f64>; 2],
    tol: f64,
) -> Option<Placed> {
    let uv = surface.project(point).ok()?;
    let (at, du, dv) = surface.derivatives(uv.0, uv.1);
    if !(at.distance(point) <= OFF * tol) {
        return None;
    }
    let speed = du.length().min(dv.length());
    if !(speed.is_finite() && speed > tol) {
        return None;
    }
    let uv = match near {
        Some(near) => nearest_turn(uv, near, periods),
        None => [uv.0, uv.1],
    };
    (uv[0].is_finite() && uv[1].is_finite()).then_some(Placed {
        uv,
        read: tol / speed,
    })
}

/// How many steps an edge is first followed in.
fn first_steps(curve: &Curve3) -> usize {
    match curve {
        Curve3::Line(_) => LINE_STEPS,
        Curve3::Circle(_) | Curve3::Ellipse(_) => FIRST_STEPS,
        Curve3::Nurbs(spline) => FIRST_STEPS.max(spline.knots().len().saturating_mul(2)),
    }
}

/// The curve followed from the parameter `from` to `to` (either way) in
/// the surface's parameters, from near `near`: its points (one more than
/// its steps) and each step's margin ([`Step::margin`]). `None` where a
/// point cannot be placed ([`place`]), a step is still a long way round
/// after [`MOST_HALVINGS`], or the steps run past `budget`.
#[allow(clippy::too_many_arguments)]
fn follow(
    surface: &Surface,
    curve: &Curve3,
    from: f64,
    to: f64,
    near: Option<[f64; 2]>,
    periods: [Option<f64>; 2],
    tol: f64,
    budget: &mut usize,
) -> Option<(Vec<[f64; 2]>, Vec<f64>)> {
    let first = first_steps(curve);
    let start = place(surface, curve.eval(from), near, periods, tol)?;
    let mut points = vec![start.uv];
    let mut margins = Vec::new();
    let mut last = (from, start);
    for k in 1..=first {
        let t = from + (to - from) * (k as f64 / first as f64);
        let end = place(surface, curve.eval(t), Some(last.1.uv), periods, tol)?;
        // The steps from `last` to `t`, halved as they need: the first on
        // top.
        let mut ahead = vec![(last.0, last.1, t, end, 0_usize)];
        while let Some((t0, p0, t1, p1, depth)) = ahead.pop() {
            let middle = 0.5 * (t0 + t1);
            let mid = place(surface, curve.eval(middle), Some(p0.uv), periods, tol)?;
            let chord = [0.5 * (p0.uv[0] + p1.uv[0]), 0.5 * (p0.uv[1] + p1.uv[1])];
            let (ou, ov) = (mid.uv[0] - chord[0], mid.uv[1] - chord[1]);
            let off = (ou * ou + ov * ov).sqrt();
            let gone = [p1.uv[0] - p0.uv[0], p1.uv[1] - p0.uv[1]];
            let round = periods
                .iter()
                .zip(gone)
                .any(|(period, gone)| period.is_some_and(|p| gone.abs() > PERIOD_SHARE * p));
            let finest = p0.read.min(mid.read).min(p1.read);
            if (off > finest || round) && depth < MOST_HALVINGS {
                ahead.push((middle, mid, t1, p1, depth + 1));
                ahead.push((t0, p0, middle, mid, depth + 1));
                continue;
            }
            if round {
                return None;
            }
            *budget = budget.checked_sub(1)?;
            let read = p0.read.max(mid.read).max(p1.read);
            points.push(p1.uv);
            margins.push(2.0 * off + MARGIN * read);
        }
        last = (t, end);
    }
    Some((points, margins))
}

/// How far `p` lies from the line through `a` and `b`, to its left.
fn side(a: [f64; 2], b: [f64; 2], p: [f64; 2]) -> Option<f64> {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let length = (dx * dx + dy * dy).sqrt();
    let d = (dx * (p[1] - a[1]) - dy * (p[0] - a[0])) / length;
    (length > 0.0 && d.is_finite()).then_some(d)
}

/// How deep the steps `s` and `t` (moved by `shift`) cross: each one's
/// ends on either side of the other's line, the least of the four
/// distances; `None` where they do not cross.
fn depth(s: &Step, t: &Step, shift: [f64; 2]) -> Option<f64> {
    let (c, d) = (
        [t.a[0] + shift[0], t.a[1] + shift[1]],
        [t.b[0] + shift[0], t.b[1] + shift[1]],
    );
    let apart = |x: f64, y: f64| ((x > 0.0) != (y > 0.0)).then_some(x.abs().min(y.abs()));
    let one = apart(side(s.a, s.b, c)?, side(s.a, s.b, d)?)?;
    let two = apart(side(c, d, s.a)?, side(c, d, s.b)?)?;
    Some(one.min(two))
}

/// Whether two steps of one loop share an end (neighbours, the last and
/// the first included).
fn neighbours(s: &Step, t: &Step) -> bool {
    s.loop_ == t.loop_
        && (s.at.abs_diff(t.at) == 1
            || (s.at == 0 && t.at + 1 == t.count)
            || (t.at == 0 && s.at + 1 == s.count))
}

/// The steps of the loops of `face`, or `None` where they cannot be
/// followed (see the module).
fn steps_of(body: &Body, face: FaceId, tol: f64) -> Option<(Vec<Step>, [Option<f64>; 2])> {
    let data = body.face(face)?;
    let surface = &data.surface;
    if matches!(surface, Surface::Bezier(_) | Surface::Nurbs(_)) {
        return None;
    }
    let periods = [surface.period_u(), surface.period_v()];
    let mut budget = MOST_FACE_STEPS;
    let mut steps: Vec<Step> = Vec::new();
    for (index, id) in data.loops.iter().enumerate() {
        let loop_ = body.loop_(*id)?;
        let mut points: Vec<[f64; 2]> = Vec::new();
        let mut margins: Vec<f64> = Vec::new();
        let mut edges: Vec<EdgeId> = Vec::new();
        for coedge in &loop_.coedges {
            let edge = body.edge(coedge.edge)?;
            let (from, to) = if coedge.reversed {
                (edge.range.1, edge.range.0)
            } else {
                (edge.range.0, edge.range.1)
            };
            let (followed, step_margins) = follow(
                surface,
                &edge.curve,
                from,
                to,
                points.last().copied(),
                periods,
                tol,
                &mut budget,
            )?;
            // Its first point is the vertex the edge before ended in.
            let _ = points.pop();
            points.extend(followed);
            edges.extend(std::iter::repeat_n(coedge.edge, step_margins.len()));
            margins.extend(step_margins);
        }
        let count = margins.len();
        if points.len() != count + 1 || count == 0 {
            return None;
        }
        for (at, ((pair, margin), edge)) in points.windows(2).zip(&margins).zip(&edges).enumerate()
        {
            let [a, b] = pair else {
                return None;
            };
            steps.push(Step {
                a: *a,
                b: *b,
                margin: *margin,
                edge: *edge,
                loop_: index,
                at,
                count,
            });
        }
    }
    Some((steps, periods))
}

/// The steps that cross by more than their margins: the first found, or
/// with `all` every crossing at all (for probes and tests). `None` where
/// the pairs run past [`MOST_PAIRS`].
fn crossings(steps: &[Step], periods: [Option<f64>; 2], all: bool) -> Option<Vec<Crossed>> {
    let shifts = |period: Option<f64>| match period {
        Some(p) => vec![-p, 0.0, p],
        None => vec![0.0],
    };
    let mut moved: Vec<Moved> = Vec::new();
    for (index, step) in steps.iter().enumerate() {
        // Moved by whole periods so that its least u (and v) lies in the
        // first period, then a period either way.
        let mut base = [0.0; 2];
        for ((slot, period), low) in base
            .iter_mut()
            .zip(periods)
            .zip([step.a[0].min(step.b[0]), step.a[1].min(step.b[1])])
        {
            if let Some(p) = period {
                let turns = (low / p).floor();
                if turns.is_finite() {
                    *slot = -turns * p;
                }
            }
        }
        for du in shifts(periods[0]) {
            for dv in shifts(periods[1]) {
                let shift = [base[0] + du, base[1] + dv];
                let grow = step.margin;
                moved.push(Moved {
                    step: index,
                    shift,
                    home: du == 0.0 && dv == 0.0,
                    lo: [
                        step.a[0].min(step.b[0]) + shift[0] - grow,
                        step.a[1].min(step.b[1]) + shift[1] - grow,
                    ],
                    hi: [
                        step.a[0].max(step.b[0]) + shift[0] + grow,
                        step.a[1].max(step.b[1]) + shift[1] + grow,
                    ],
                });
            }
        }
    }
    moved.sort_by(|x, y| x.lo[0].total_cmp(&y.lo[0]).then(x.step.cmp(&y.step)));
    let mut found = Vec::new();
    let mut active: Vec<Moved> = Vec::new();
    let mut looked = 0_usize;
    for c in &moved {
        active.retain(|d| d.hi[0] >= c.lo[0]);
        for d in &active {
            looked += 1;
            if looked > MOST_PAIRS {
                return None;
            }
            let one_home = c.home || d.home;
            if !one_home || c.step == d.step {
                continue;
            }
            if d.hi[1] < c.lo[1] || c.hi[1] < d.lo[1] {
                continue;
            }
            let (Some(s), Some(t)) = (steps.get(c.step), steps.get(d.step)) else {
                continue;
            };
            if neighbours(s, t) {
                continue;
            }
            let shift = [d.shift[0] - c.shift[0], d.shift[1] - c.shift[1]];
            if let Some(deep) = depth(s, t, shift) {
                let margin = s.margin.max(t.margin);
                if all || deep > margin {
                    found.push(Crossed {
                        edges: (s.edge, t.edge),
                        depth: deep,
                        margin,
                    });
                    if !all {
                        return Some(found);
                    }
                }
            }
        }
        active.push(*c);
    }
    Some(found)
}

/// How wide the widest clear stretch of each closed parameter of a ring
/// must be ([`seam_room`]), along the ring, as a share of the body's size.
const ROOM: f64 = 1e-2;

/// What a face that [`seam_room`] refuses is refused for: its edges are
/// found and it is a region, but a hole in it goes so nearly round the
/// ring that its mesh cannot be opened along a seam (the review's second
/// round: the edge was said lost, which it is not).
pub(crate) const SEAM: &str =
    "the face on the ring would leave too little room for the seam its mesh is opened along";
/// [`SEAM`], where the search for how far the faces can go stopped at its
/// work bound with room left.
pub(crate) const SEAM_AT_LEAST: &str = "the face on the ring would leave too little room for the seam its mesh is opened along (how far the faces can go before it does was not found: what is said to fit here does, and more may)";

/// Whether a face on a ring whose loops all go round nothing leaves room
/// for the seams it is opened along to be meshed: a circle round the
/// axis and one round the tube clear of every loop, each in a stretch of
/// its parameter no loop reaches that is at least [`ROOM`] of `size`
/// long on the ring (round the axis at the inner equator). `false` where
/// a parameter has no such stretch.
///
/// Near where a ring's meeting with a plane changes its kind (the plane
/// about to touch the ring's inner equator), the loop the third way finds
/// is a hole in the ring's face that goes nearly all the way round the
/// tube: the face is a region, but the stretch left between the hole's
/// two ends shrinks to nothing, and the mesh of the regeneration, which
/// opens a ring's face along a circle in that stretch, refuses it (*"its
/// loops do not bound a region: the boundary crosses itself in parameter
/// space"*, random design 20784158 within 0.0002 of its limit; *"a whole
/// torus but for holes that leave no circle … clear of them for a seam"*,
/// 20819438). A face that winds round the ring, one that cannot be
/// followed, and one on any other surface pass.
pub(crate) fn seam_room(body: &Body, face: FaceId, tolerance: &Tolerance, size: f64) -> bool {
    let Some(data) = body.face(face) else {
        return true;
    };
    let Surface::Torus(torus) = &data.surface else {
        return true;
    };
    let Some((steps, periods)) = steps_of(body, face, tolerance.linear) else {
        return true;
    };
    let (major, minor) = torus.radii();
    // Each loop's least and greatest value of each parameter, as followed.
    let mut spans: Vec<([f64; 2], [f64; 2])> = Vec::new();
    for step in &steps {
        while spans.len() <= step.loop_ {
            spans.push(([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]));
        }
        let Some((least, most)) = spans.get_mut(step.loop_) else {
            return true;
        };
        for p in [step.a, step.b] {
            for ((low, high), x) in least.iter_mut().zip(most.iter_mut()).zip(p) {
                *low = low.min(x);
                *high = high.max(x);
            }
        }
    }
    // Round the axis the shortest circle is the inner equator's.
    for (k, (period, radius)) in periods.into_iter().zip([major - minor, minor]).enumerate() {
        let Some(period) = period else {
            return true;
        };
        let mut runs: Vec<(f64, f64)> = Vec::new();
        for (least, most) in &spans {
            let (Some(low), Some(high)) = (least.get(k), most.get(k)) else {
                return true;
            };
            let length = high - low;
            if !(length.is_finite() && length < period) {
                // A loop that goes round: not a face with holes alone.
                return true;
            }
            let start = low.rem_euclid(period);
            runs.push((start, start + length));
        }
        runs.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.total_cmp(&y.1)));
        let mut merged: Vec<(f64, f64)> = Vec::new();
        for (start, end) in runs {
            match merged.last_mut() {
                Some(run) if start <= run.1 => run.1 = run.1.max(end),
                _ => merged.push((start, end)),
            }
        }
        let Some(first) = merged.first().copied() else {
            return true;
        };
        let mut widest = 0.0_f64;
        for (n, run) in merged.iter().enumerate() {
            let next = merged.get(n + 1).map_or(first.0 + period, |next| next.0);
            widest = widest.max(next - run.1);
        }
        if !(widest * radius >= ROOM * size) {
            return false;
        }
    }
    true
}

/// Whether the loops of `face` of `body` cross one another or themselves
/// in its surface's parameters (see the module).
pub(crate) fn loops_cross(body: &Body, face: FaceId, tolerance: &Tolerance) -> Charted {
    let Some((steps, periods)) = steps_of(body, face, tolerance.linear) else {
        return Charted::Unknown;
    };
    match crossings(&steps, periods, false) {
        None => Charted::Unknown,
        Some(found) => match found.first() {
            Some(first) => Charted::Crossing(first.edges.0, first.edges.1),
            None => Charted::Clear,
        },
    }
}

/// Every crossing of the loops of `face`, however shallow, with its depth
/// and margin: for probes and tests. `None` where they cannot be followed.
#[cfg_attr(not(test), allow(dead_code))]
pub(crate) fn all_crossings(
    body: &Body,
    face: FaceId,
    tolerance: &Tolerance,
) -> Option<Vec<Crossed>> {
    let (steps, periods) = steps_of(body, face, tolerance.linear)?;
    crossings(&steps, periods, true)
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::panic, clippy::indexing_slicing)]

    use super::{Charted, all_crossings, loops_cross, seam_room};
    use craft3d_geom::{Circle, Curve3, Line, Plane, Surface, Torus};
    use craft3d_math::{Frame, Portable, Tolerance, Vec3};
    use craft3d_topo::{Body, BodyKind, Coedge, EdgeId, FaceId, LoopId};
    use std::f64::consts::TAU;

    /// The world, a turned frame, and a turned frame far from the origin,
    /// at the scale `k`.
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

    fn tolerance(k: f64) -> Tolerance {
        Tolerance::new(1e-6 * k, 1e-9).unwrap()
    }

    /// A loop of straight edges through `points` (of the frame's plane, at
    /// the scale `k`), closed.
    fn polygon(body: &mut Body, frame: &Frame, k: f64, points: &[(f64, f64)]) -> LoopId {
        let at: Vec<Vec3> = points
            .iter()
            .map(|(x, y)| frame.point(x * k, y * k, 0.0))
            .collect();
        let vertices: Vec<_> = at.iter().map(|p| body.add_vertex(*p)).collect();
        let mut coedges = Vec::new();
        for (i, (from, start)) in at.iter().zip(&vertices).enumerate() {
            let j = (i + 1) % at.len();
            let (to, end) = (at[j], vertices[j]);
            let length = from.distance(to);
            let line = Line::new(*from, to - *from).unwrap();
            let edge = body.add_edge(Curve3::Line(line), (0.0, length), *start, end);
            coedges.push(Coedge {
                edge,
                reversed: false,
            });
        }
        body.add_loop(coedges)
    }

    /// A flat face whose loop is `points`.
    fn flat(frame: &Frame, k: f64, points: &[(f64, f64)]) -> (Body, FaceId) {
        let mut body = Body::new(BodyKind::Solid);
        let outline = polygon(&mut body, frame, k, points);
        let face = body.add_face(Surface::Plane(Plane::new(*frame)), false, vec![outline]);
        (body, face)
    }

    /// A ring of radii 5 and 2 on the frame at the scale `k`, and a face of
    /// it whose loops are the circles at `rounds` (`(true, v)`: round the
    /// axis at the angle `v` round the tube, starting at the angle 2 round
    /// the axis; `(false, u)`: round the tube at the angle `u` round the
    /// axis, starting at the angle 1 round the tube).
    fn ring_face(frame: &Frame, k: f64, rounds: &[(bool, f64)]) -> (Body, FaceId) {
        let (major, minor) = (5.0 * k, 2.0 * k);
        let mut body = Body::new(BodyKind::Solid);
        let mut loops = Vec::new();
        for (about_axis, angle) in rounds {
            let (sine, cosine) = angle.psin_cos();
            let (circle, from) = if *about_axis {
                let centre = frame.point(0.0, 0.0, minor * sine);
                let on = Frame::new(centre, frame.z(), frame.x()).unwrap();
                (Circle::new(on, major + minor * cosine).unwrap(), 2.0)
            } else {
                let out = frame.vector(cosine, sine, 0.0);
                let centre = frame.point(major * cosine, major * sine, 0.0);
                let across = frame.vector(-sine, cosine, 0.0);
                let on = Frame::new(centre, across, out).unwrap();
                (Circle::new(on, minor).unwrap(), 1.0)
            };
            let curve = Curve3::Circle(circle);
            let vertex = body.add_vertex(curve.eval(from));
            let edge = body.add_edge(curve, (from, from + TAU), vertex, vertex);
            loops.push(body.add_loop(vec![Coedge {
                edge,
                reversed: false,
            }]));
        }
        let torus = Torus::new(*frame, major, minor).unwrap();
        let face = body.add_face(Surface::Torus(torus), false, loops);
        (body, face)
    }

    /// A bow tie crosses itself; a square, an L and a thin slot do not:
    /// at three scales, on three frames.
    #[test]
    fn a_flat_outline_that_crosses_itself_is_told_from_one_that_does_not() {
        for k in [1e-3, 1.0, 1e3] {
            let tol = tolerance(k);
            for frame in frames(k) {
                let (tie, face) =
                    flat(&frame, k, &[(0.0, 0.0), (4.0, 3.0), (4.0, 0.0), (0.0, 4.0)]);
                match loops_cross(&tie, face, &tol) {
                    Charted::Crossing(a, b) => {
                        let mut edges = [a, b];
                        edges.sort();
                        assert_eq!(edges, [EdgeId(0), EdgeId(2)], "k = {k}");
                    }
                    other => panic!("k = {k}: {other:?}"),
                }
                for points in [
                    &[(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)][..],
                    &[
                        (0.0, 0.0),
                        (4.0, 0.0),
                        (4.0, 1.0),
                        (1.0, 1.0),
                        (1.0, 4.0),
                        (0.0, 4.0),
                    ],
                    // A slit twenty tolerances wide: near itself, not
                    // crossing.
                    &[
                        (0.0, 0.0),
                        (4.0, 0.0),
                        (4.0, 1.0),
                        (1.0, 1.0),
                        (1.0, 1.00002),
                        (4.0, 1.00002),
                        (4.0, 2.0),
                        (0.0, 2.0),
                    ],
                ] {
                    let (body, face) = flat(&frame, k, points);
                    assert_eq!(
                        loops_cross(&body, face, &tol),
                        Charted::Clear,
                        "k = {k}: {points:?}"
                    );
                }
            }
        }
    }

    /// On a ring, which `topo::check` does not chart: a circle round the
    /// tube crosses one round the axis; two round the axis (a band) and
    /// two round the tube do not; one round the tube alone does not.
    #[test]
    fn loops_that_cross_on_a_ring_are_found() {
        for k in [1e-3, 1.0, 1e3] {
            let tol = tolerance(k);
            for frame in frames(k) {
                let (body, face) = ring_face(&frame, k, &[(true, 0.2), (false, 0.3)]);
                assert!(
                    matches!(loops_cross(&body, face, &tol), Charted::Crossing(..)),
                    "k = {k}"
                );
                let deepest = all_crossings(&body, face, &tol)
                    .unwrap()
                    .iter()
                    .map(|c| c.depth / c.margin)
                    .fold(0.0, f64::max);
                assert!(deepest > 10.0, "k = {k}: {deepest}");
                for rounds in [
                    &[(true, 0.2), (true, 1.5)][..],
                    &[(false, 0.3), (false, 2.5)],
                    &[(false, 0.3)],
                ] {
                    let (body, face) = ring_face(&frame, k, rounds);
                    assert_eq!(
                        loops_cross(&body, face, &tol),
                        Charted::Clear,
                        "k = {k}: {rounds:?}"
                    );
                }
            }
        }
    }

    /// A ring's face whose one hole spans the angle round the axis from
    /// `-u` to `u` and round the tube from `-v` to `v`, bounded by two arcs
    /// round the axis and two round the tube.
    fn holed_ring(frame: &Frame, k: f64, u: f64, v: f64) -> (Body, FaceId) {
        let (major, minor) = (5.0 * k, 2.0 * k);
        let mut body = Body::new(BodyKind::Solid);
        let about_axis = |at: f64| {
            let (sine, cosine) = at.psin_cos();
            let on = Frame::new(frame.point(0.0, 0.0, minor * sine), frame.z(), frame.x()).unwrap();
            Curve3::Circle(Circle::new(on, major + minor * cosine).unwrap())
        };
        let round_tube = |at: f64| {
            let (sine, cosine) = at.psin_cos();
            let centre = frame.point(major * cosine, major * sine, 0.0);
            let on = Frame::new(
                centre,
                frame.vector(-sine, cosine, 0.0),
                frame.vector(cosine, sine, 0.0),
            )
            .unwrap();
            // Its parameter is minus the angle round the tube.
            Curve3::Circle(Circle::new(on, minor).unwrap())
        };
        let vertex = body.add_vertex(frame.origin());
        let mut coedges = Vec::new();
        for (curve, range, reversed) in [
            (about_axis(-v), (-u, u), false),
            (round_tube(u), (-v, v), true),
            (about_axis(v), (-u, u), true),
            (round_tube(-u), (-v, v), false),
        ] {
            let edge = body.add_edge(curve, range, vertex, vertex);
            coedges.push(Coedge { edge, reversed });
        }
        let hole = body.add_loop(coedges);
        let torus = Torus::new(*frame, major, minor).unwrap();
        let face = body.add_face(Surface::Torus(torus), false, vec![hole]);
        (body, face)
    }

    /// A hole that goes nearly all the way round the tube leaves no room
    /// for the seam round the axis; one that goes half way round does. The
    /// loop itself is a region either way.
    #[test]
    fn a_ring_s_face_is_held_to_room_for_its_seams() {
        for k in [1e-3, 1.0, 1e3] {
            let tol = tolerance(k);
            for frame in frames(k) {
                let size = 10.0 * k;
                let (near, face) = holed_ring(&frame, k, 0.5, std::f64::consts::PI - 0.01);
                assert_eq!(loops_cross(&near, face, &tol), Charted::Clear, "k = {k}");
                assert!(!seam_room(&near, face, &tol, size), "k = {k}");
                let (half, face) = holed_ring(&frame, k, 0.5, 1.0);
                assert_eq!(loops_cross(&half, face, &tol), Charted::Clear, "k = {k}");
                assert!(seam_room(&half, face, &tol, size), "k = {k}");
                // Round the axis nearly all the way: no room for the seam
                // round the tube.
                let (long, face) = holed_ring(&frame, k, std::f64::consts::PI - 0.01, 1.0);
                assert!(!seam_room(&long, face, &tol, size), "k = {k}");
            }
        }
    }

    /// A face on a freeform surface, and an edge off its surface, are not
    /// followed: nothing is said.
    #[test]
    fn what_cannot_be_followed_says_nothing() {
        let tol = tolerance(1.0);
        let (mut body, face) = ring_face(&Frame::WORLD, 1.0, &[(true, 0.2)]);
        // The circle moved off the ring.
        let off = Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).unwrap(),
            5.0,
        )
        .unwrap();
        body.edges[0].curve = Curve3::Circle(off);
        assert_eq!(loops_cross(&body, face, &tol), Charted::Unknown);
        assert_eq!(loops_cross(&body, FaceId(7), &tol), Charted::Unknown);
    }
}
