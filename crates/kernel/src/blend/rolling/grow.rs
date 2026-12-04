//! A first section grown from the edge (2026-12-03, the random designs
//! refused *"the rolling ball along this edge could not be followed"*).
//!
//! The construction in place starts each blend with one section, in the
//! plane across the edge halfway along it, settled from the flat estimate
//! (the ball between the faces' tangent planes, a chamfer's feet the
//! distances along them: [`super::flat_seed`]). That estimate is right to
//! first order in the size only: where the faces curve on the scale of
//! the size, or meet at a sharp angle (a ball between them then sits
//! many radii from the edge), the settling starts too far off and does
//! not settle, though the section may be there. In 496 of the 621 refused
//! groups measured (the nightly run of 2026-12-03, docs/design/blends.md ›
//! *A ball the flat estimate does not settle*), the blend stopped there.
//!
//! **Grown from the edge.** Where it does not settle, the section is
//! followed from a small share of the size up: started from the flat
//! estimate at a sixty-fourth of the size (or less), where that estimate
//! is good, and continued along the curve of the sections of every share
//! (two equations in three unknowns: in the plane, the ball's centre and
//! the share; a chamfer's cut point on each face, in the face's
//! parameters, and the share) by pseudo-arclength steps: each step a
//! prediction along the curve's tangent and Newton's correction back to
//! it, in a plane square to the tangent (Keller's method). The curve is
//! followed through every place where it turns (the share growing, then
//! shrinking), on as far as it goes: the ball's size along it need not
//! grow all the way (a section that widens into a bulb, narrows to a neck
//! and widens again: past the neck the ball grows once more).
//!
//! - **The size is reached** where the share rises through one, at the
//!   first such place along the curve: the section of the size, settled
//!   by the construction's own solver and held to its own checks.
//! - **The curve ends short of it** (`Grown::Short`): it comes back to a
//!   share of the tolerance over the size (a section within the tolerance
//!   of a point: where the faces' traces meet again; a neck above that,
//!   however narrow, is followed through, since 2026-12-04), or to where
//!   the ball's foot stops being one smooth point of a face (its centre
//!   at that face's centre of curvature, the foot jumping there; the foot
//!   at a cone's tip: [`Ball::ends_on_a_face`]), and no share along it
//!   reached one. The largest share along it is said (found on the curve
//!   to about a ten-billionth of the size; where the curve ends at a
//!   face's centre of curvature or a tip, taken on the far side of where
//!   it ends, which the last step stops short of), and a message gives it
//!   to six digits taken up (`crate::most_number`): of the curve grown
//!   from the edge, followed to its end, in that one plane, and of nothing
//!   else (a ball apart from that curve is not looked for).
//! - **Lost**: neither, in the steps allowed (the solver's limit, or the
//!   size asked reached where the construction's solver cannot settle
//!   it): the refusal as it was.

use super::{Across, Section, Shape, Side, Solver};
use craft3d_geom::Surface;
use craft3d_math::Vec3;
use craft3d_topo::EdgeId;

/// The shares of the size a section is started at, largest first: the
/// flat estimate is right to first order in the size, so one of them
/// settles where the faces are smooth.
const STARTS: [f64; 4] = [1.0 / 64.0, 1.0 / 256.0, 1.0 / 1024.0, 1.0 / 4096.0];
/// Steps along the curve, at most.
const MOST_STEPS: usize = 2048;
/// The longest step along the curve, in shares of the size.
const LONGEST: f64 = 1.0 / 16.0;
/// The shortest: below it the curve is lost.
const SHORTEST: f64 = 1e-9;
/// Newton's corrections of one step, at most.
const CORRECTIONS: usize = 24;
/// A correction is done when it moves the point by less than this (in
/// shares of the size).
const DONE: f64 = 1e-13;
/// What is left of the equations at a point found on the curve, at most
/// (in shares of the size).
const LEFT: f64 = 1e-10;
/// A correction this small, where what is left is within [`LEFT`], is
/// done too (in shares of the size).
const CLOSE: f64 = 1e-9;
/// The cosine of the most the tangent may turn in one step (about 18°).
const TURN: f64 = 0.95;
/// Halvings of the step that find where the curve turns.
const HALVINGS: usize = 48;
/// How many times as far as the centre a face's foot moves where the
/// centre is at that face's centre of curvature: `1 / (1 − r κ)`, so the
/// radius is then within a hundred-thousandth of the curvature's.
const FOCAL: f64 = 1e5;
/// The step the centre is moved by to see how its foot moves, in shares
/// of the radius.
const NUDGE: f64 = 1e-7;
/// How far a nudge of the centre moves the foot for it to have jumped to
/// another part of the face, in shares of the radius.
const JUMP: f64 = 1e-3;
/// How far past the last point of the curve before it ends at a jump or a
/// tip the end may lie, in shares of the size: within the last step.
const JUMPED: f64 = 1e-8;

/// What growing the section at `s` came to.
#[derive(Clone, Copy, Debug)]
pub(super) enum Grown {
    /// The section of the size asked; `past`: past a turn of the curve
    /// (the ball's size along it having fallen before it rose to the
    /// size), where its feet have to lie on the faces themselves for it to
    /// be the blend's.
    Reached { section: Section, past: bool },
    /// The curve of sections grown from the edge, followed to its end,
    /// comes to no more than this share of the size (of the side `side`
    /// of a chamfer; 0 for a fillet). `feet`: where its section of that
    /// share touches the faces (a fillet's two feet; a chamfer's cut point
    /// on that side), which have to lie on the faces themselves for the
    /// faces to show it.
    Short {
        share: f64,
        side: usize,
        feet: [Option<Vec3>; 2],
    },
    /// A chamfer by a distance and an angle whose cut on the first face
    /// was followed out from the edge (its section carried from a small
    /// share of the distance up) until the line at the angle from it no
    /// longer met the second face near where it met it, at this share of
    /// the distance: the line passes over the second face there, touches
    /// it, or runs off along it.
    Misses { share: f64 },
    /// Neither, in the steps allowed.
    Lost,
}

/// Two equations in three unknowns, the last of them the share of the
/// size; the unknowns scaled so that a step of one is about the size.
trait Equations {
    /// What the equations carry from one point to the next (the feet's
    /// parameters, where a foot is found by steps from a start).
    type Hint: Copy;
    /// The equations' values and their Jacobian at `x`.
    fn at(&self, x: [f64; 3], hint: Self::Hint) -> Option<Point<Self::Hint>>;
}

/// The equations at one point.
#[derive(Clone, Copy)]
struct Point<H> {
    values: [f64; 2],
    rows: [Vec3; 2],
    hint: H,
}

/// A point on the curve with its unit tangent, the way it is followed.
#[derive(Clone, Copy)]
struct OnCurve<H> {
    x: Vec3,
    tangent: Vec3,
    hint: H,
}

/// What following a curve came to.
enum Followed<H> {
    /// A share of one, where the curve rises through it; whether past a
    /// turn.
    Reached(Vec3, H, bool),
    /// The curve came back to a share of the tolerance over the size
    /// without reaching one (its section a point of both faces' traces,
    /// within the tolerance): the point of its largest share.
    Ends(Vec3, H),
    /// Not followed past `last`; the point of the largest share up to it.
    Lost {
        last: Option<(Vec3, H)>,
        largest: (Vec3, H),
    },
}

fn vec(x: [f64; 3]) -> Vec3 {
    Vec3::new(x[0], x[1], x[2])
}

fn arr(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

/// The unit tangent of the curve where the equations have `rows` as
/// their gradients: square to both.
fn tangent(rows: [Vec3; 2]) -> Option<Vec3> {
    let [a, b] = rows;
    a.cross(b).normalized()
}

/// `rows[i] · x = rhs[i]`, with the determinant held relative to the
/// rows' lengths.
fn solve(rows: [Vec3; 3], rhs: [f64; 3]) -> Option<Vec3> {
    let [a, b, c] = rows;
    let det = a.dot(b.cross(c));
    let scale = a.length() * b.length() * c.length();
    if !(det.abs() > 1e-14 * scale) || !det.is_finite() {
        return None;
    }
    let x = (b.cross(c) * rhs[0] + c.cross(a) * rhs[1] + a.cross(b) * rhs[2]) * (1.0 / det);
    x.is_finite().then_some(x)
}

/// Newton's corrections from `predicted` back to the curve, in the plane
/// through it square to `along` (or, with `share`, in the plane of that
/// share).
fn correct<E: Equations>(
    equations: &E,
    predicted: Vec3,
    along: Vec3,
    share: Option<f64>,
    hint: E::Hint,
) -> Option<(Vec3, Point<E::Hint>)> {
    let mut x = predicted;
    let mut hint = hint;
    for _ in 0..CORRECTIONS {
        let point = equations.at(arr(x), hint)?;
        hint = point.hint;
        let [r0, r1] = point.rows;
        let [f0, f1] = point.values;
        let (third, g) = match share {
            Some(share) => (Vec3::new(0.0, 0.0, 1.0), x.z - share),
            None => (along, along.dot(x - predicted)),
        };
        let delta = solve([r0, r1, third], [-f0, -f1, -g])?;
        // On the curve to what is left at most, and the correction next
        // to nothing: a foot found by steps (a spline face's) carries noise
        // a correction cannot take out, most near a centre of curvature,
        // where those steps barely converge.
        if f0.abs().max(f1.abs()) <= LEFT && g.abs() <= CLOSE && delta.length() <= CLOSE {
            return Some((x, point));
        }
        x += delta;
        if !x.is_finite() {
            return None;
        }
        if delta.length() <= DONE {
            let point = equations.at(arr(x), hint)?;
            let [f0, f1] = point.values;
            return (f0.abs().max(f1.abs()) <= LEFT).then_some((x, point));
        }
    }
    None
}

/// Follows the curve of `equations` from `start` (on it, its share small),
/// the share growing at first, through every turn, until the share rises
/// through one, or comes back to `least` (the tolerance over the size:
/// there the section is a point of both faces' traces, within the
/// tolerance; a neck however narrow above it is followed through).
fn follow<E: Equations>(
    equations: &E,
    start: [f64; 3],
    hint: E::Hint,
    least: f64,
) -> Followed<E::Hint> {
    let x = vec(start);
    let lost =
        |last: Option<(Vec3, E::Hint)>, largest: (Vec3, E::Hint)| Followed::Lost { last, largest };
    let Some(point) = equations.at(start, hint) else {
        return lost(None, (x, hint));
    };
    let Some(t) = tangent(point.rows) else {
        return lost(None, (x, hint));
    };
    let t = if t.z < 0.0 { -t } else { t };
    if !(t.z > 0.0) {
        return lost(None, (x, hint));
    }
    let floor = least.min(0.5 * x.z);
    let mut here = OnCurve {
        x,
        tangent: t,
        hint: point.hint,
    };
    let mut largest = (x, point.hint);
    let mut turned = false;
    let mut step = (2.0 * x.z).min(LONGEST);
    for _ in 0..MOST_STEPS {
        if step < SHORTEST {
            return lost(Some((here.x, here.hint)), largest);
        }
        let predicted = here.x + here.tangent * step;
        let Some((y, point)) = correct(equations, predicted, here.tangent, None, here.hint) else {
            step *= 0.5;
            continue;
        };
        let Some(t) = tangent(point.rows) else {
            step *= 0.5;
            continue;
        };
        let t = if t.dot(here.tangent) < 0.0 { -t } else { t };
        if t.dot(here.tangent) < TURN || y.distance(predicted) > 0.5 * step {
            step *= 0.5;
            continue;
        }
        if y.z >= 1.0 && here.x.z < 1.0 {
            // The share of one between this point and the last.
            let w = (1.0 - here.x.z) / (y.z - here.x.z);
            let guess = here.x + (y - here.x) * w;
            return match correct(equations, guess, here.tangent, Some(1.0), here.hint) {
                Some((at, point)) => Followed::Reached(at, point.hint, turned),
                None => lost(Some((here.x, here.hint)), largest),
            };
        }
        if here.tangent.z > 0.0 && !(t.z > 0.0) {
            // A turn: its largest share, or a share of one on its rising
            // side.
            match turn(equations, &here, step, (y, point.hint)) {
                Peak::Below(at, hint) => {
                    turned = true;
                    if at.z > largest.0.z {
                        largest = (at, hint);
                    }
                }
                Peak::Over(rising) => {
                    let guess = here.x + here.tangent * rising;
                    return match correct(equations, guess, here.tangent, Some(1.0), here.hint) {
                        Some((at, point)) => Followed::Reached(at, point.hint, turned),
                        None => lost(Some((here.x, here.hint)), largest),
                    };
                }
            }
        } else if y.z > largest.0.z {
            largest = (y, point.hint);
        }
        if !(t.z > 0.0) && y.z <= floor {
            // Back to a section within the tolerance of a point: where the
            // faces' traces meet again.
            return Followed::Ends(largest.0, largest.1);
        }
        here = OnCurve {
            x: y,
            tangent: t,
            hint: point.hint,
        };
        step = (1.5 * step).min(LONGEST);
    }
    lost(Some((here.x, here.hint)), largest)
}

/// Where the curve turns between `here` and the point `step` further
/// along it.
enum Peak<H> {
    /// The point of the largest share there, below one.
    Below(Vec3, H),
    /// The curve still rising, a share of one or more is this far along
    /// it from `here`.
    Over(f64),
}

/// The point of the largest share on the curve between `here` (its share
/// growing) and `beyond`, `step` further along it (its share shrinking):
/// by halving the step to where the tangent has no part along the share.
/// Where the curve, still rising, reaches a share of one on the way, the
/// size asked lies on its rising side ([`Peak::Over`]).
fn turn<E: Equations>(
    equations: &E,
    here: &OnCurve<E::Hint>,
    step: f64,
    beyond: (Vec3, E::Hint),
) -> Peak<E::Hint> {
    let mut largest = if beyond.0.z > here.x.z {
        beyond
    } else {
        (here.x, here.hint)
    };
    let (mut lo, mut hi) = (0.0, step);
    for _ in 0..HALVINGS {
        let middle = 0.5 * (lo + hi);
        let predicted = here.x + here.tangent * middle;
        let Some((y, point)) = correct(equations, predicted, here.tangent, None, here.hint) else {
            break;
        };
        if y.z > largest.0.z {
            largest = (y, point.hint);
        }
        let Some(t) = tangent(point.rows) else { break };
        let t = if t.dot(here.tangent) < 0.0 { -t } else { t };
        if t.z > 0.0 {
            if y.z >= 1.0 {
                return Peak::Over(middle);
            }
            lo = middle;
        } else {
            hi = middle;
        }
    }
    Peak::Below(largest.0, largest.1)
}

/// A fillet's ball in the plane `across`: its centre `e + R (p e1 + q
/// e2)` at the signed distance `−share R` (a convex edge; `+share R` a
/// concave one) from both faces.
struct Ball<'a> {
    sides: [Side<'a>; 2],
    across: Across,
    axes: [Vec3; 2],
    radius: f64,
    /// −1 at a convex edge (the centre inside the material), +1 at a
    /// concave one.
    sign: f64,
}

impl Ball<'_> {
    fn centre(&self, x: [f64; 3]) -> Vec3 {
        let [e1, e2] = self.axes;
        self.across.point + (e1 * x[0] + e2 * x[1]) * self.radius
    }

    /// The curve ended short of a share of one, at most `share`, the ball
    /// of its largest share at `x`: with its feet.
    fn short(&self, share: f64, x: Vec3, hint: [(f64, f64); 2]) -> Grown {
        let c = self.centre(arr(x));
        let mut feet = [None; 2];
        for ((side, start), foot) in self.sides.iter().zip(hint).zip(feet.iter_mut()) {
            *foot = side.foot(c, start).map(|(_, p)| p);
        }
        Grown::Short {
            share,
            side: 0,
            feet,
        }
    }

    /// Where the steps stopped at `x`, whether the curve ends there
    /// because the ball's foot on a face stops being one smooth point of
    /// it, and the largest share there, at least, if so: its centre at the
    /// face's centre of curvature in the plane (a sphere's centre, the
    /// axis of a cylinder or of a torus's tube, a cone's axis), where a
    /// nudge of the centre, along the face's trace or square to it, moves
    /// the foot `A` ≥ [`FOCAL`] times as far (by `1 / (1 − r κ)`: the
    /// curvature's radius is then at most `A / (A − 1)` of the ball's,
    /// which is the share said) or makes it jump to another part of the
    /// face; or its foot at a point of the face with no normal (a cone's
    /// tip). A ball of a larger radius would there cross the face beside
    /// its foot, or touch it at the tip: none touches it smoothly on the
    /// curve past it.
    fn ends_on_a_face(&self, x: Vec3, hint: [(f64, f64); 2]) -> Option<f64> {
        let c = self.centre(arr(x));
        let nudge = NUDGE * self.radius;
        // How the curve ends, if it does: at a jump or a tip (`None`), or
        // where the foot moves this many times as far as the centre.
        let mut end: Option<Option<f64>> = None;
        for (side, start) in self.sides.iter().zip(hint) {
            let Some((uv, foot)) = side.foot(c, start) else {
                continue;
            };
            if let Surface::Cone(cone) = side.surface
                && side.surface.eval(0.0, cone.apex_v()).distance(foot) <= nudge
            {
                end = Some(None);
                continue;
            }
            let Some(n) = side.normal(uv) else {
                end = Some(None);
                continue;
            };
            let a = self.across.normal;
            let (Some(along), Some(square)) =
                (a.cross(n).normalized(), (n - a * n.dot(a)).normalized())
            else {
                continue;
            };
            // Both ways along the trace and both ways square to it, in the
            // plane: where the face's centres of curvature lie on a line in
            // the plane (the axis of a torus's tube running in it), only a
            // step across that line makes the foot jump; where they are one
            // point (a sphere's centre, a cone's axis crossing the plane),
            // a step along the trace makes it move far or jump.
            for way in [along, -along, square, -square] {
                let Some((moved_uv, moved)) = side.foot(c + way * nudge, uv) else {
                    continue;
                };
                let far = moved.distance(foot);
                if side.normal(moved_uv).is_none() || far > JUMP * self.radius {
                    end = Some(None);
                } else if far > FOCAL * nudge && end != Some(None) {
                    let amplified = far / nudge;
                    end = Some(Some(
                        end.flatten().map_or(amplified, |m: f64| m.min(amplified)),
                    ));
                }
            }
        }
        // A jump or a tip lies within the last step; where the foot only
        // moves far, the curvature's radius is at most `A / (A − 1)` of the
        // ball's, `A` how far it moves.
        match end? {
            None => Some(x.z + JUMPED),
            Some(amplified) => Some(x.z * amplified / (amplified - 1.0) + JUMPED),
        }
    }
}

impl Equations for Ball<'_> {
    type Hint = [(f64, f64); 2];

    fn at(&self, x: [f64; 3], hint: Self::Hint) -> Option<Point<Self::Hint>> {
        let c = self.centre(x);
        let [e1, e2] = self.axes;
        let mut values = [0.0; 2];
        let mut rows = [Vec3::ZERO; 2];
        let mut out = hint;
        for (((side, start), value), (row, found)) in self
            .sides
            .iter()
            .zip(hint)
            .zip(values.iter_mut())
            .zip(rows.iter_mut().zip(out.iter_mut()))
        {
            let (d, uv) = side.signed(c, start)?;
            let n = side.normal(uv)?;
            *value = d / self.radius - self.sign * x[2];
            *row = Vec3::new(n.dot(e1), n.dot(e2), -self.sign);
            *found = uv;
        }
        Some(Point {
            values,
            rows,
            hint: out,
        })
    }
}

/// A chamfer's cut point on one face, in the plane `across`: the point of
/// the face's surface at `(x0 / wu, x1 / wv)` in the plane, `share d` from
/// the edge's point.
struct Cut<'a> {
    side: Side<'a>,
    across: Across,
    distance: f64,
    /// The surface's parameters per share of the distance, roughly.
    scale: [f64; 2],
}

impl Cut<'_> {
    fn uv(&self, x: [f64; 3]) -> (f64, f64) {
        let [wu, wv] = self.scale;
        (x[0] / wu, x[1] / wv)
    }
}

impl Equations for Cut<'_> {
    type Hint = ();

    fn at(&self, x: [f64; 3], hint: Self::Hint) -> Option<Point<Self::Hint>> {
        let (u, v) = self.uv(x);
        let (s, su, sv) = self.side.surface.derivatives(u, v);
        let off = s - self.across.point;
        let length = off.length();
        let w = off.normalized()?;
        let [wu, wv] = self.scale;
        let a = self.across.normal;
        let d = self.distance;
        let values = [off.dot(a) / d, (length - x[2] * d) / d];
        let rows = [
            Vec3::new(su.dot(a) / (d * wu), sv.dot(a) / (d * wv), 0.0),
            Vec3::new(w.dot(su) / (d * wu), w.dot(sv) / (d * wv), -1.0),
        ];
        (values.iter().all(|v| v.is_finite()) && rows.iter().all(|r| r.is_finite()))
            .then_some(Point { values, rows, hint })
    }
}

/// The section of `solver`'s blend in the plane at `s`, grown from the
/// edge (`into`: the directions into the faces there) of the blend of
/// `edge`.
/// `tolerance`: the linear tolerance, below which a section is a point.
pub(super) fn grown(
    solver: &Solver<'_>,
    s: f64,
    into: [Vec3; 2],
    edge: EdgeId,
    tolerance: f64,
) -> Grown {
    let Some(across) = solver.spine.at(s) else {
        return Grown::Lost;
    };
    let Some(size) = solver.size_at(s) else {
        return Grown::Lost;
    };
    // The first share at which the flat estimate settles.
    let started = STARTS.iter().find_map(|&share| {
        let seed = super::flat_seed_at(solver, s, into, edge, share).ok()?;
        let section = match solver.shape {
            Shape::Ball { convex, .. } => solver.ball(across, &seed, share * size, convex)?,
            Shape::Cut { distances } => solver.cut(across, &seed, distances.map(|d| share * d))?,
            Shape::Angle {
                distance,
                angle,
                convex,
                ..
            } => solver.angled(across, &seed, share * distance, angle, convex)?,
        };
        Some((share, section))
    });
    let Some((share, start)) = started else {
        return Grown::Lost;
    };
    match solver.shape {
        Shape::Ball { convex, .. } => ball(
            solver,
            across,
            into,
            size,
            convex,
            (share, &start),
            tolerance,
        ),
        Shape::Cut { distances } => cut(solver, across, distances, (share, &start), tolerance),
        Shape::Angle {
            distance,
            angle,
            convex,
            ..
        } => angled(
            solver,
            across,
            (distance, angle, convex),
            (share, &start),
            tolerance,
        ),
    }
}

/// The directions into the faces from the edge in the plane at `s`:
/// square to the edge in each face's tangent plane at the edge's point,
/// on the side of the edge that `near`'s foot on that face lies on from
/// the edge's point in its own plane (at `from`).
pub(super) fn into_at(solver: &Solver<'_>, s: f64, from: f64, near: &Section) -> Option<[Vec3; 2]> {
    let across = solver.spine.at(s)?;
    let there = solver.spine.at(from)?;
    let mut into = [Vec3::ZERO; 2];
    for ((side, foot), slot) in solver.sides.iter().zip(near.feet).zip(into.iter_mut()) {
        let uv = side.surface.project(across.point).ok()?;
        let along = across.normal.cross(side.normal(uv)?).normalized()?;
        *slot = if along.dot(foot - there.point) < 0.0 {
            -along
        } else {
            along
        };
    }
    Some(into)
}

/// [`grown`] for a fillet of radius `radius` in the plane `across`, from
/// the ball `start` of `share` of it.
fn ball(
    solver: &Solver<'_>,
    across: Across,
    into: [Vec3; 2],
    radius: f64,
    convex: bool,
    (share, start): (f64, &Section),
    tolerance: f64,
) -> Grown {
    let a = across.normal;
    let [first, _] = into;
    let Some(e1) = (first - a * first.dot(a)).normalized() else {
        return Grown::Lost;
    };
    let e2 = a.cross(e1);
    let equations = Ball {
        sides: solver.sides,
        across,
        axes: [e1, e2],
        radius,
        sign: if convex { -1.0 } else { 1.0 },
    };
    let Some(centre) = start.centre else {
        return Grown::Lost;
    };
    let off = centre - across.point;
    let x = [off.dot(e1) / radius, off.dot(e2) / radius, share];
    match follow(&equations, x, start.params, tolerance / radius) {
        Followed::Reached(at, params, past) => {
            let centre = equations.centre(arr(at));
            let guess = Section {
                centre: Some(centre),
                params,
                ..*start
            };
            match solver.ball(across, &guess, radius, convex) {
                Some(section) => Grown::Reached { section, past },
                None => Grown::Lost,
            }
        }
        Followed::Ends(at, params) => equations.short(at.z, at, params),
        // Stopped where the ball's foot on a face stops being one smooth
        // point of it: the curve ends there.
        Followed::Lost {
            last: Some((at, params)),
            largest: (top, top_params),
        } => match equations.ends_on_a_face(at, params) {
            Some(end) if end >= top.z => equations.short(end, at, params),
            Some(_) => equations.short(top.z, top, top_params),
            None => Grown::Lost,
        },
        Followed::Lost { .. } => Grown::Lost,
    }
}

/// [`grown`] for a chamfer of `distances` in the plane `across`, from the
/// section `start` of `share` of them: each cut point on its own face.
fn cut(
    solver: &Solver<'_>,
    across: Across,
    distances: [f64; 2],
    (share, start): (f64, &Section),
    tolerance: f64,
) -> Grown {
    let mut params = start.params;
    let mut past = false;
    // The side whose curve ends shortest: its largest share and its cut
    // point there.
    let mut short: Option<(f64, usize, Vec3)> = None;
    for (k, ((side, distance), uv)) in solver
        .sides
        .iter()
        .zip(distances)
        .zip(params.iter_mut())
        .enumerate()
    {
        match grow_point(side, across, distance, (share, *uv), tolerance) {
            CutGrown::Reached(found, turned) => {
                *uv = found;
                past |= turned;
            }
            CutGrown::Ends(at, foot) => {
                if short.is_none_or(|(least, _, _)| at < least) {
                    short = Some((at, k, foot));
                }
            }
            CutGrown::Lost => return Grown::Lost,
        }
    }
    if let Some((share, side, foot)) = short {
        let mut feet = [None; 2];
        if let Some(slot) = feet.get_mut(side) {
            *slot = Some(foot);
        }
        return Grown::Short { share, side, feet };
    }
    let guess = Section { params, ..*start };
    match solver.cut(across, &guess, distances) {
        Some(section) => Grown::Reached { section, past },
        None => Grown::Lost,
    }
}

/// What growing one cut point of a chamfer came to ([`grow_point`]).
enum CutGrown {
    /// The cut point of the whole distance, its parameters; whether past a
    /// turn of its curve.
    Reached((f64, f64), bool),
    /// The curve came back to the edge short of the distance: its largest
    /// share, and the cut point there.
    Ends(f64, Vec3),
    Lost,
}

/// The cut point on the face of `side` in the plane `across` at
/// `distance` from the edge's point, grown from the one at `share` of it
/// (whose parameters are `uv`) along the curve of cut points of every
/// share: as a chamfer by two distances grows each of its cut points.
fn grow_point(
    side: &Side<'_>,
    across: Across,
    distance: f64,
    (share, uv): (f64, (f64, f64)),
    tolerance: f64,
) -> CutGrown {
    let (_, su, sv) = side.surface.derivatives(uv.0, uv.1);
    let scale = [su.length() / distance, sv.length() / distance];
    if !scale.iter().all(|w| w.is_finite() && *w > 0.0) {
        return CutGrown::Lost;
    }
    let equations = Cut {
        side: *side,
        across,
        distance,
        scale,
    };
    let x = [uv.0 * scale[0], uv.1 * scale[1], share];
    match follow(&equations, x, (), tolerance / distance) {
        Followed::Reached(at, (), turned) => CutGrown::Reached(equations.uv(arr(at)), turned),
        Followed::Ends(at, ()) => {
            let (u, v) = equations.uv(arr(at));
            CutGrown::Ends(at.z, side.surface.eval(u, v))
        }
        Followed::Lost { .. } => CutGrown::Lost,
    }
}

/// Steps of the share at most by which a chamfer's section by a distance
/// and an angle is carried from where it started to the whole distance.
const ANGLE_STEPS: usize = 2048;

/// [`grown`] for a chamfer by `distance` along the first face and `angle`
/// from it (into the corner of a `convex` edge or not) in the plane
/// `across`, from the section `start` of `share` of the distance (the
/// angle the same: every section of it is the one of the whole distance
/// scaled about the edge's point, between the faces' tangent planes).
///
/// - The cut point on the first face is grown as a chamfer by two
///   distances grows its own ([`grow_point`]): where its curve comes back
///   to the edge short of the distance, that share is what the first face
///   shows in this plane (`Grown::Short`, of the first side).
/// - Then the whole section is carried from `start` up to the whole
///   distance, each share's from the one before ([`Solver::angled`]), the
///   step halved where it does not follow and lengthened where it does: the
///   section of the distance asked; or, where a step falls below a
///   billionth of the distance, the share it came to: `Grown::Misses`
///   where at that step the cut on the first face is found and the line at
///   the angle from it meets the second face nowhere near where it met it
///   (it passes over that face, touches it, or runs off along it: a turn
///   of that curve is not followed), `Grown::Lost` where the cut on the
///   first face is not found.
fn angled(
    solver: &Solver<'_>,
    across: Across,
    (distance, angle, convex): (f64, f64, bool),
    (share, start): (f64, &Section),
    tolerance: f64,
) -> Grown {
    let [first, _] = solver.sides;
    let [uv, _] = start.params;
    let past = match grow_point(&first, across, distance, (share, uv), tolerance) {
        CutGrown::Reached(_, turned) => turned,
        CutGrown::Ends(at, foot) => {
            return Grown::Short {
                share: at,
                side: 0,
                feet: [Some(foot), None],
            };
        }
        CutGrown::Lost => return Grown::Lost,
    };
    let (mut at, mut near) = (share, *start);
    let mut step = share.min(LONGEST);
    // Whether the last step not followed found the cut on the first face
    // (and so lost the line's meeting with the second).
    let mut line_lost = false;
    for _ in 0..ANGLE_STEPS {
        if !(at < 1.0) {
            return Grown::Reached {
                section: near,
                past,
            };
        }
        if !(step > SHORTEST) {
            return if line_lost {
                Grown::Misses { share: at }
            } else {
                Grown::Lost
            };
        }
        let next = (at + step).min(1.0);
        match solver.angled(across, &near, next * distance, angle, convex) {
            Some(found) => {
                (at, near) = (next, found);
                step = (1.5 * step).min(LONGEST);
            }
            None => {
                let [start1, _] = near.params;
                line_lost = super::angle_line(
                    &first,
                    across,
                    start1,
                    next * distance,
                    angle,
                    convex,
                    solver.scale,
                )
                .is_some();
                step *= 0.5;
            }
        }
    }
    Grown::Lost
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
    use super::super::Spine;
    use super::*;
    use craft3d_geom::{Circle, Cone, Curve3, Plane, Sphere, Torus};
    use craft3d_math::{Frame, Portable, Transform};
    use std::f64::consts::PI;

    /// The rim of a ball of radius `big` about the origin cut by the plane
    /// `z = height`, the material below it, scaled by `scale` and carried
    /// by `turn`: the sphere, the plane, the rim and, at the rim's point
    /// at a quarter turn, the directions into the two faces.
    struct Rim {
        sphere: Surface,
        plane: Surface,
        circle: Curve3,
        into: [Vec3; 2],
    }

    fn rim(big: f64, height: f64, scale: f64, turn: &Transform) -> Rim {
        let (big, height) = (big * scale, height * scale);
        let frame = |origin: Vec3| {
            Frame::new(
                turn.point(origin),
                turn.vector(Vec3::Z),
                turn.vector(Vec3::X),
            )
            .unwrap()
        };
        let small = (big * big - height * height).sqrt();
        // At s = 0.25 the rim's point is (0, small, height): into the
        // sphere down its meridian, into the plane towards the axis.
        let into = [
            turn.vector(Vec3::new(0.0, height, -small) * (1.0 / big)),
            turn.vector(Vec3::new(0.0, -1.0, 0.0)),
        ];
        Rim {
            sphere: Surface::Sphere(Sphere::new(frame(Vec3::ZERO), big).unwrap()),
            plane: Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, height)))),
            circle: Curve3::Circle(Circle::new(frame(Vec3::new(0.0, 0.0, height)), small).unwrap()),
            into,
        }
    }

    fn solver(rim: &Rim, shape: Shape, scale: f64) -> Solver<'_> {
        Solver {
            spine: Spine {
                curve: &rim.circle,
                range: (0.0, 2.0 * PI),
                closed: true,
                joints: [None, None],
                turn: 0.0,
            },
            sides: [
                Side {
                    surface: &rim.sphere,
                    reversed: false,
                },
                Side {
                    surface: &rim.plane,
                    reversed: false,
                },
            ],
            shape,
            scale: 20.0 * scale,
            moved: None,
            settle: 0.0,
            law: None,
        }
    }

    /// Unturned, and turned by 37° about (1, 2, 3).
    fn turns() -> [Transform; 2] {
        [
            Transform::rotation(Vec3::Z, 0.0).unwrap(),
            Transform::rotation(Vec3::new(1.0, 2.0, 3.0), 37.0 * PI / 180.0).unwrap(),
        ]
    }

    /// A fillet's ball in the rim's meridian plane, worked out: its centre
    /// `r` below the plane and `big − r` from the sphere's centre, on the
    /// rim's side of the axis, while `big − r ≥ r − height`; from `r =
    /// (big + height) / 2`, half the height of what is kept, there is none
    /// (that ball touches the plane on the axis and the sphere at its
    /// bottom). Grown from the edge, the section is that ball below it,
    /// and above it the curve of balls turns back there; at three scales,
    /// unturned and turned.
    #[test]
    fn the_ball_in_a_cap_grows_to_half_its_height() {
        let (big, height): (f64, f64) = (10.0, -4.0);
        let most = 0.5 * (big + height);
        for scale in [1e-3, 1.0, 1e3] {
            for turn in &turns() {
                let rim = rim(big, height, scale, turn);
                for radius in [0.5, 1.5, 2.5, 2.9, 2.99] {
                    let shape = Shape::Ball {
                        radius: radius * scale,
                        convex: true,
                    };
                    let solver = solver(&rim, shape, scale);
                    let grown = grown(&solver, 0.25, rim.into, EdgeId(0), 1e-6 * scale);
                    let Grown::Reached { section, .. } = grown else {
                        panic!("{radius} at {scale}: {grown:?}");
                    };
                    let along = ((big - radius).ppowi(2) - (height - radius).ppowi(2)).sqrt();
                    let centre = turn.point(Vec3::new(0.0, along, height - radius) * scale);
                    let got = section.centre.unwrap();
                    assert!(
                        got.distance(centre) <= 1e-9 * scale,
                        "{radius} at {scale}: {got:?} against {centre:?}"
                    );
                }
                for radius in [3.01, 3.5, 5.0, 9.0] {
                    let shape = Shape::Ball {
                        radius: radius * scale,
                        convex: true,
                    };
                    let solver = solver(&rim, shape, scale);
                    let grown = grown(&solver, 0.25, rim.into, EdgeId(0), 1e-6 * scale);
                    let Grown::Short { share, side: 0, .. } = grown else {
                        panic!("{radius} at {scale}: {grown:?}");
                    };
                    assert!(
                        (share * radius - most).abs() <= 1e-7 * most,
                        "{radius} at {scale}: turns at {}",
                        share * radius
                    );
                }
            }
        }
    }

    /// A chamfer's cut point on the sphere of the same rim, worked out: on
    /// the rim's meridian circle, the chord `d` from the rim's point, while
    /// `d` is less than the diameter; past the point opposite the circle
    /// comes nearer again, so no point of the face lies farther from the
    /// edge in that plane than `2 big`. On the plane the cut point is `d`
    /// towards the axis, at any `d`.
    #[test]
    fn a_cut_point_on_a_sphere_grows_to_its_diameter() {
        let (big, height): (f64, f64) = (10.0, -4.0);
        let small = (big * big - height * height).sqrt();
        for scale in [1e-3, 1.0, 1e3] {
            for turn in &turns() {
                let rim = rim(big, height, scale, turn);
                for d in [3.0, 12.0, 19.0, 19.9] {
                    let shape = Shape::Cut {
                        distances: [d * scale, d * scale],
                    };
                    let solver = solver(&rim, shape, scale);
                    let grown = grown(&solver, 0.25, rim.into, EdgeId(0), 1e-6 * scale);
                    let Grown::Reached { section, .. } = grown else {
                        panic!("{d} at {scale}: {grown:?}");
                    };
                    // Down the meridian circle from the rim's point by the
                    // angle whose chord is d.
                    let at = small.patan2(height) + 2.0 * (0.5 * d / big).pasin();
                    let on_sphere = Vec3::new(0.0, big * at.psin(), big * at.pcos());
                    let on_plane = Vec3::new(0.0, small - d, height);
                    let [a, b] = section.feet;
                    assert!(
                        a.distance(turn.point(on_sphere * scale)) <= 1e-9 * scale,
                        "{d} at {scale}: {a:?}"
                    );
                    assert!(
                        b.distance(turn.point(on_plane * scale)) <= 1e-9 * scale,
                        "{d} at {scale}: {b:?}"
                    );
                }
                for d in [20.5, 25.0, 40.0] {
                    let shape = Shape::Cut {
                        distances: [d * scale, scale],
                    };
                    let solver = solver(&rim, shape, scale);
                    let grown = grown(&solver, 0.25, rim.into, EdgeId(0), 1e-6 * scale);
                    let Grown::Short { share, side: 0, .. } = grown else {
                        panic!("{d} at {scale}: {grown:?}");
                    };
                    assert!(
                        (share * d - 2.0 * big).abs() <= 1e-7 * big,
                        "{d} at {scale}: turns at {}",
                        share * d
                    );
                }
            }
        }
    }

    /// The rim of a cone's base: a cone of base radius 10 and height
    /// `10 √3` (its side 60° from its base) standing on a plane, the
    /// material inside it. In the rim's meridian plane the fillet's ball
    /// touches the base and the side, its centre on the bisector of the
    /// corner, `r` above the base and `10 − r √3` from the axis, until it
    /// reaches the axis at the radius of the circle inscribed in the
    /// meridian triangle, `10 tan 30°`; there the ball touches the side
    /// all round, and past it would cross the side across the axis: the
    /// curve ends there (its foot on the side jumps), and above that
    /// radius the section is too large, with it. Three scales, turned.
    #[test]
    fn the_ball_in_a_cone_grows_to_the_circle_inscribed_in_its_section() {
        let (base, height): (f64, f64) = (10.0, 10.0 * 3.0_f64.sqrt());
        let inscribed = base * (PI / 6.0).ptan();
        for scale in [1e-3, 1.0, 1e3] {
            for turn in &turns() {
                let frame = |z: Vec3| {
                    Frame::new(turn.point(Vec3::ZERO), turn.vector(z), turn.vector(Vec3::X))
                        .unwrap()
                };
                let cone = Surface::Cone(
                    Cone::new(frame(Vec3::Z), base * scale, -(base / height).patan()).unwrap(),
                );
                let plane = Surface::Plane(Plane::new(frame(-Vec3::Z)));
                let circle = Curve3::Circle(Circle::new(frame(Vec3::Z), base * scale).unwrap());
                let into = [
                    turn.vector(Vec3::new(0.0, -base, height) * (1.0 / base.phypot(height))),
                    turn.vector(Vec3::new(0.0, -1.0, 0.0)),
                ];
                let solver = |radius: f64| Solver {
                    spine: Spine {
                        curve: &circle,
                        range: (0.0, 2.0 * PI),
                        closed: true,
                        joints: [None, None],
                        turn: 0.0,
                    },
                    sides: [
                        Side {
                            surface: &cone,
                            reversed: false,
                        },
                        Side {
                            surface: &plane,
                            reversed: false,
                        },
                    ],
                    shape: Shape::Ball {
                        radius: radius * scale,
                        convex: true,
                    },
                    scale: 20.0 * scale,
                    moved: None,
                    settle: 0.0,
                    law: None,
                };
                for radius in [2.0, 4.0, 5.5] {
                    let grown = grown(&solver(radius), 0.25, into, EdgeId(0), 1e-6 * scale);
                    let Grown::Reached { section, .. } = grown else {
                        panic!("{radius} at {scale}: {grown:?}");
                    };
                    let centre =
                        turn.point(Vec3::new(0.0, base - radius * 3.0_f64.sqrt(), radius) * scale);
                    let got = section.centre.unwrap();
                    assert!(
                        got.distance(centre) <= 1e-9 * scale,
                        "{radius} at {scale}: {got:?} against {centre:?}"
                    );
                }
                for radius in [6.0, 8.0] {
                    let grown = grown(&solver(radius), 0.25, into, EdgeId(0), 1e-6 * scale);
                    let Grown::Short { share, side: 0, .. } = grown else {
                        panic!("{radius} at {scale}: {grown:?}");
                    };
                    assert!(
                        (share * radius - inscribed).abs() <= 1e-7 * inscribed,
                        "{radius} at {scale}: ends at {}",
                        share * radius
                    );
                }
            }
        }
    }

    /// The rim of a torus's cap: a ring of major radius 10 and tube 2.5
    /// cut by the plane `y = 0` through its axis, the tube kept on the
    /// side `y > 0`; the rim is the tube's section there, a circle of
    /// radius 2.5 about (10, 0, 0). In the plane across the rim at its
    /// point (12.5, 0, 0), the plane `z = 0`, the tube's walls are the
    /// circles of radius 12.5 and 7.5 about the axis, and the fillet's
    /// ball touches the cap's line `y = 0` and the outer circle from
    /// inside: its centre `r` from the line and `12.5 − r` from the axis,
    /// until at `r = 2.5` it lies on the tube's own axis (the circle of
    /// radius 10, which lies in that plane) and touches the inner wall
    /// too; past it the ball would cross that wall. The curve ends there
    /// (a step across the tube's axis makes the ball's foot jump to the
    /// other wall), and above that radius the section is too large, with
    /// the tube's radius. Three scales, turned.
    #[test]
    fn the_ball_in_a_tube_grows_to_the_tube() {
        let (major, minor): (f64, f64) = (10.0, 2.5);
        for scale in [1e-3, 1.0, 1e3] {
            for turn in &turns() {
                let frame = |origin: Vec3, z: Vec3| {
                    Frame::new(
                        turn.point(origin * scale),
                        turn.vector(z),
                        turn.vector(Vec3::X),
                    )
                    .unwrap()
                };
                let torus = Surface::Torus(
                    Torus::new(frame(Vec3::ZERO, Vec3::Z), major * scale, minor * scale).unwrap(),
                );
                let cap = Surface::Plane(Plane::new(frame(Vec3::ZERO, -Vec3::Y)));
                let circle = Curve3::Circle(
                    Circle::new(frame(Vec3::new(major, 0.0, 0.0), Vec3::Y), minor * scale).unwrap(),
                );
                let into = [turn.vector(Vec3::Y), turn.vector(-Vec3::X)];
                let solver = |radius: f64| Solver {
                    spine: Spine {
                        curve: &circle,
                        range: (0.0, 2.0 * PI),
                        closed: true,
                        joints: [None, None],
                        turn: 0.0,
                    },
                    sides: [
                        Side {
                            surface: &torus,
                            reversed: false,
                        },
                        Side {
                            surface: &cap,
                            reversed: false,
                        },
                    ],
                    shape: Shape::Ball {
                        radius: radius * scale,
                        convex: true,
                    },
                    scale: 20.0 * scale,
                    moved: None,
                    settle: 0.0,
                    law: None,
                };
                for radius in [1.0, 2.0, 2.4] {
                    let grown = grown(&solver(radius), 0.0, into, EdgeId(0), 1e-6 * scale);
                    let Grown::Reached { section, .. } = grown else {
                        panic!("{radius} at {scale}: {grown:?}");
                    };
                    let out = major + minor - radius;
                    let centre = turn.point(
                        Vec3::new((out * out - radius * radius).sqrt(), radius, 0.0) * scale,
                    );
                    let got = section.centre.unwrap();
                    assert!(
                        got.distance(centre) <= 1e-9 * scale,
                        "{radius} at {scale}: {got:?} against {centre:?}"
                    );
                }
                for radius in [3.0, 4.0] {
                    let grown = grown(&solver(radius), 0.0, into, EdgeId(0), 1e-6 * scale);
                    let Grown::Short { share, side: 0, .. } = grown else {
                        panic!("{radius} at {scale}: {grown:?}");
                    };
                    assert!(
                        (share * radius - minor).abs() <= 1e-7 * minor,
                        "{radius} at {scale}: ends at {}",
                        share * radius
                    );
                }
            }
        }
    }
}
