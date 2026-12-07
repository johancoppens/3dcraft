//! A face on a torus whose boundary leaves no circle to cut the torus
//! open along: inside or outside as a winding number in the torus's
//! cover.
//!
//! The other charts of a torus (`Chart::Tube`, `Chart::Ring`) cut it open
//! along a circle around its tube or around its axis that the face's
//! boundary does not cross. A boundary may cross every circle of both
//! kinds (a torus cut by planes at a slant, two rings that pass through
//! each other), and then there is no such chart. This one needs no circle.
//!
//! **Which way the loops go around.** Followed once around, a loop changes
//! the angle about the axis by `a` whole turns and the angle around the
//! tube by `b`: its class `(a, b)`. Loops that bound a face together do
//! not cross, so those of them that go around the torus at all go around
//! it the same way, `(a, b)` or `(−a, −b)`, with `a` and `b` without a
//! common factor; the others have the class `(0, 0)`.
//!
//! **The cover.** With whole numbers `p` and `q` such that `a q − b p = 1`,
//! `around = q u − p v` and `height = a v − b u` are two angles of the
//! torus as good as `u` and `v`, and a loop of class `±(a, b)` changes the
//! first by one turn and the second not at all. Rolled out along the
//! second, the torus is a cylinder without ends that shows every point of
//! it once per turn of `height`, and every loop is closed on it: one that
//! goes around the torus goes once around the cylinder, any other not at
//! all. The cylinder is drawn in the plane as a cylinder is
//! (`Chart::Cylinder`): `around` as the angle and `exp(height)` as the
//! distance from the origin, of which only the direction from the image
//! of one point to that of another is ever computed, in a form that stays
//! bounded.
//!
//! **The winding number.** A loop is on the cylinder once per turn of
//! `height`, and so is the region its set of loops bounds. About a point
//! `p`, a copy of a loop that lies wholly below `p` winds nothing; a copy
//! wholly above it winds as often as the loop goes around the cylinder
//! (`turns`: 1, −1 or 0); the few copies beside `p` are summed as in any
//! chart. The turns of loops that bound something together add up to
//! zero, so the copies wholly above cancel but for a whole number per
//! loop, and
//!
//! `W(p) = Σ over the loops (Σ over the copies beside p of its winding −
//! turns · the number of the first copy wholly above p)`
//!
//! is finite, the same for every lift of `p`, and equal to a whole number
//! `n` at the points on one side of the loops and to `n ± 1` on the other.
//! What `n` is depends on where the loops were first met, so inside is
//! told from outside by comparing `W` with its value at a point known to
//! be inside (`Outline`'s level). A set of loops whose turns do not add up
//! to zero bounds nothing and is refused.
//!
//! A loop is followed once when the chart is made (its *walk*: stations
//! near enough together that neither angle moves by as much as half a
//! radian between two, which is what unrolls them) and looked up by its
//! pieces when a winding is asked. A loop that does not go around the
//! cylinder lies, with all its copies, between two angles around it;
//! where the point asked about is not between them, none of its copies
//! winds about the point and the loop is not summed.

use super::Reason;
use super::chart::{SPENT, TOO_CLOSE, angle, torus_angles};
use super::hits::speed_bound;
use super::outline::Seg;
use craft3d_geom::Curve3;
use craft3d_math::Portable;
use craft3d_math::{Frame, Vec3};
use std::f64::consts::{PI, TAU};

const UNFOLLOWED: Reason = "a face on a torus whose boundary crosses every circle around its axis and every circle around its tube, with a loop that does not come back to where it started when it is followed around the torus";
pub(super) const TWO_WAYS: Reason = "a face on a torus whose boundary crosses every circle around its axis and every circle around its tube, with loops that go around the torus in ways that cannot bound a face together";
const WOUND_UP: Reason = "a face on a torus whose boundary crosses every circle around its axis and every circle around its tube, with a loop that goes around the torus more often than is followed (over 64 turns of one of its angles)";
const TOO_LONG: Reason = "a face on a torus whose boundary crosses every circle around its axis and every circle around its tube, with a boundary too long for the torus's tube to be followed around it";

/// The most either angle of the torus moves between two stations of a
/// walk, in radians.
const STEP: f64 = 0.5;
/// How much faster than on the torus itself an angle may move along a
/// boundary curve, which is only within the tolerance of the torus.
const SLACK: f64 = 1.25;
/// The most stations of one piece, and of all the loops of a chart.
const MOST_STATIONS: f64 = 16384.0;
const MOST_IN_ALL: usize = 1 << 18;
/// The most copies of one loop beside a point.
const MOST_COPIES: f64 = 64.0;
/// The most turns of an angle along one loop.
const MOST_AROUND: f64 = 64.0;
/// The most evaluations the winding sum spends on one copy of a loop.
const MOST_TURN_STEPS: usize = 1 << 18;

/// The step from the angle `from` to the angle `to` the short way round:
/// in `[−π, π)`.
fn short_way(from: f64, to: f64) -> f64 {
    (to - from + PI).rem_euclid(TAU) - PI
}

/// A point of a boundary piece, with the torus's two angles there
/// unrolled along its loop: each differs from the one before by the short
/// way round.
#[derive(Clone, Copy, Debug)]
struct Station {
    /// The parameter on the piece's curve.
    t: f64,
    /// The angle about the axis.
    u: f64,
    /// The angle around the tube.
    v: f64,
}

/// A loop followed once around.
#[derive(Clone, Debug)]
struct Walk {
    /// What the loop is known by: per piece its curve, its range and
    /// whether the loop runs against it.
    known: Vec<(Curve3, (f64, f64), bool)>,
    /// Per piece, its stations in the direction the loop runs.
    pieces: Vec<Vec<Station>>,
    /// How often the loop goes around the cylinder: 1, −1 or 0.
    turns: i32,
    /// The least and the greatest height of its stations.
    low: f64,
    high: f64,
    /// The least and the greatest angle around the cylinder of its
    /// stations, unrolled along the loop.
    first: f64,
    last: f64,
}

/// The stations of a loop and its class: by how many whole turns it
/// changes the angle about the axis and the angle around the tube.
/// `left` is how many stations may still be made.
#[allow(clippy::type_complexity)]
fn follow(
    frame: &Frame,
    major: f64,
    minor: f64,
    loop_: &[Seg],
    left: &mut usize,
) -> Result<(Vec<Vec<Station>>, (i32, i32)), Reason> {
    // Either angle moves at most this much per length travelled: the
    // angle about the axis by one over the least distance from it, the
    // angle around the tube by one over the tube's radius.
    let pace = SLACK / minor.min(major - minor);
    let mut pieces = Vec::with_capacity(loop_.len());
    let mut first: Option<Station> = None;
    let mut last: Option<Station> = None;
    for seg in loop_ {
        let (from, to) = if seg.reversed {
            (seg.range.1, seg.range.0)
        } else {
            seg.range
        };
        let turned = speed_bound(&seg.curve, seg.range) * (to - from).abs() * pace;
        let count = (turned / STEP).ceil().max(1.0);
        if !count.is_finite() || count > MOST_STATIONS {
            return Err(TOO_LONG);
        }
        let count = count as usize;
        *left = left.checked_sub(count + 1).ok_or(TOO_LONG)?;
        let mut stations = Vec::with_capacity(count + 1);
        for i in 0..=count {
            let t = if i == count {
                to
            } else {
                from + (to - from) * (i as f64 / count as f64)
            };
            let (u, v) = torus_angles(frame, major, seg.curve.eval(t));
            let station = match last {
                Some(before) => Station {
                    t,
                    u: before.u + short_way(before.u, u),
                    v: before.v + short_way(before.v, v),
                },
                None => Station { t, u, v },
            };
            if !(station.u.is_finite() && station.v.is_finite()) {
                return Err(UNFOLLOWED);
            }
            first = first.or(Some(station));
            last = Some(station);
            stations.push(station);
        }
        pieces.push(stations);
    }
    let (Some(first), Some(last)) = (first, last) else {
        return Err(UNFOLLOWED);
    };
    // Back where it started, a whole number of turns of each angle on.
    let whole = |turned: f64| -> Result<i32, Reason> {
        let turns = turned / TAU;
        let whole = turns.round();
        if !(whole.is_finite() && (turns - whole).abs() < 0.01) {
            return Err(UNFOLLOWED);
        }
        // Back where it started, after more turns than are followed.
        if whole.abs() > MOST_AROUND {
            return Err(WOUND_UP);
        }
        Ok(whole as i32)
    };
    let class = (
        whole(last.u + short_way(last.u, first.u) - first.u)?,
        whole(last.v + short_way(last.v, first.v) - first.v)?,
    );
    Ok((pieces, class))
}

/// Whole numbers `(p, q)` with `a q − b p = 1`: there are none when `a`
/// and `b` have a common factor.
fn completing((a, b): (i32, i32)) -> Option<(i32, i32)> {
    let (a, b) = (i64::from(a), i64::from(b));
    if a == 0 {
        return (b.abs() == 1).then_some((i32::try_from(-b).ok()?, 0));
    }
    for size in 0..=a.abs() {
        for p in [size, -size] {
            let top = 1 + b * p;
            if top % a == 0 {
                return Some((i32::try_from(p).ok()?, i32::try_from(top / a).ok()?));
            }
        }
    }
    None
}

/// The chart of a torus in its cover (see the module).
#[derive(Clone, Debug)]
pub(super) struct Unrolled {
    frame: Frame,
    major: f64,
    minor: f64,
    /// `(a, b)`: the way the loops that go around the torus go around it
    /// (or the other way), which is the way the cylinder is rolled up.
    along: (i32, i32),
    /// `(p, q)` with `a q − b p = 1`: the way the cylinder is rolled out.
    across: (i32, i32),
    /// The loops the chart was made for, followed.
    walks: Vec<Walk>,
}

impl Unrolled {
    pub(super) fn new(
        frame: Frame,
        major: f64,
        minor: f64,
        loops: &[Vec<Seg>],
    ) -> Result<Unrolled, Reason> {
        if !(major.is_finite() && major > minor && minor > 0.0) {
            return Err(UNFOLLOWED);
        }
        let mut left = MOST_IN_ALL;
        let mut followed = Vec::with_capacity(loops.len());
        for loop_ in loops {
            followed.push(follow(&frame, major, minor, loop_, &mut left)?);
        }
        // Rolled up the way the first loop that goes around the torus
        // goes around it; around the axis when none does.
        let along = followed
            .iter()
            .map(|(_, class)| *class)
            .find(|class| *class != (0, 0))
            .unwrap_or((1, 0));
        let across = completing(along).ok_or(TWO_WAYS)?;
        let mut chart = Unrolled {
            frame,
            major,
            minor,
            along,
            across,
            walks: Vec::with_capacity(loops.len()),
        };
        for (loop_, (pieces, class)) in loops.iter().zip(followed) {
            let walk = chart.walk(loop_, pieces, class)?;
            chart.walks.push(walk);
        }
        Ok(chart)
    }

    /// The height of a station on the cylinder.
    fn height(&self, at: Station) -> f64 {
        f64::from(self.along.0) * at.v - f64::from(self.along.1) * at.u
    }

    /// The angle of a station around the cylinder.
    fn around(&self, at: Station) -> f64 {
        f64::from(self.across.1) * at.u - f64::from(self.across.0) * at.v
    }

    /// How far [`Self::direction`] moves per length travelled on the
    /// torus: by at most the change of the angle around the cylinder and
    /// half the change of the height (its derivatives are
    /// `(T + 1)(−sin, cos) / 2` and `(1 − T²)(1 + cos, sin) / 4` with
    /// `T` the hyperbolic tangent of half the height between the two
    /// points), and those change with the torus's own angles by the whole
    /// numbers they are made of.
    fn pace(&self) -> f64 {
        let (a, b) = (f64::from(self.along.0).abs(), f64::from(self.along.1).abs());
        let (p, q) = (
            f64::from(self.across.0).abs(),
            f64::from(self.across.1).abs(),
        );
        let (du, dv) = (1.0 / (self.major - self.minor), 1.0 / self.minor);
        (q * du + p * dv) + 0.5 * (b * du + a * dv)
    }

    /// How far the height of a loop can stray from the heights of its
    /// stations: each of the torus's angles moves by at most [`STEP`]
    /// between two.
    fn margin(&self) -> f64 {
        STEP * (f64::from(self.along.0).abs() + f64::from(self.along.1).abs()) + 1e-9
    }

    /// How far the angle of a loop around the cylinder can stray from
    /// its stations' angles, likewise.
    fn margin_around(&self) -> f64 {
        STEP * (f64::from(self.across.0).abs() + f64::from(self.across.1).abs()) + 1e-9
    }

    /// A followed loop as the chart keeps it: how it goes around the
    /// cylinder and the heights it reaches.
    fn walk(
        &self,
        loop_: &[Seg],
        pieces: Vec<Vec<Station>>,
        class: (i32, i32),
    ) -> Result<Walk, Reason> {
        let (a, b) = self.along;
        let (p, q) = self.across;
        let turns = q * class.0 - p * class.1;
        let rise = a * class.1 - b * class.0;
        if rise != 0 || turns.abs() > 1 {
            return Err(TWO_WAYS);
        }
        let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
        let (mut first, mut last) = (f64::INFINITY, f64::NEG_INFINITY);
        for station in pieces.iter().flatten() {
            let height = self.height(*station);
            low = low.min(height);
            high = high.max(height);
            let around = self.around(*station);
            first = first.min(around);
            last = last.max(around);
        }
        if ![low, high, first, last].iter().all(|x| x.is_finite()) {
            return Err(UNFOLLOWED);
        }
        Ok(Walk {
            known: loop_
                .iter()
                .map(|seg| (seg.curve.clone(), seg.range, seg.reversed))
                .collect(),
            pieces,
            turns,
            low,
            high,
            first,
            last,
        })
    }

    /// The walk of one of the loops the chart was made for.
    fn walk_of(&self, loop_: &[Seg]) -> Option<&Walk> {
        self.walks.iter().find(|walk| {
            walk.known.len() == loop_.len()
                && walk
                    .known
                    .iter()
                    .zip(loop_)
                    .all(|((curve, range, reversed), seg)| {
                        *reversed == seg.reversed && *range == seg.range && *curve == seg.curve
                    })
        })
    }

    /// The walk of any other loop, made now.
    fn walked(&self, loop_: &[Seg]) -> Result<Walk, Reason> {
        let mut left = MOST_IN_ALL;
        let (pieces, class) = follow(&self.frame, self.major, self.minor, loop_, &mut left)?;
        self.walk(loop_, pieces, class)
    }

    /// How often the loop goes around the torus, the way the chart is
    /// rolled up: 1, −1, or 0 for a loop that does not go around it.
    pub(super) fn turns(&self, loop_: &[Seg]) -> Result<i32, Reason> {
        match self.walk_of(loop_) {
            Some(walk) => Ok(walk.turns),
            None => Ok(self.walked(loop_)?.turns),
        }
    }

    /// The direction from the image of the point at angle `target.0` and
    /// height `target.1` to the image of a station, up to a positive
    /// factor: zero only when they are the same point of the cylinder.
    /// With `w = exp(height + i around)` the difference of two images is,
    /// up to a positive factor and a fixed turn, `(E c − 1, E s) / (E + 1)`,
    /// `E` the ratio of their distances from the origin and `(c, s)` the
    /// cosine and sine of the angle between them; in terms of
    /// `T = (E − 1) / (E + 1)`, the hyperbolic tangent of half the height
    /// between them, nothing overflows (as on a cylinder,
    /// `Chart::direction`).
    fn direction(&self, target: (f64, f64), at: Station) -> (f64, f64) {
        let rise = (0.5 * (self.height(at) - target.1)).ptanh();
        let (sin, cos) = (self.around(at) - target.0).psin_cos();
        (
            0.5 * (rise * (1.0 + cos) - (1.0 - cos)),
            0.5 * (rise + 1.0) * sin,
        )
    }

    /// The angle the direction from the target to a point moving along a
    /// piece from one station to the next turns through.
    fn turn(
        &self,
        seg: &Seg,
        from: Station,
        to: Station,
        target: (f64, f64),
        pace: f64,
        steps: &mut usize,
    ) -> Result<f64, Reason> {
        let mut total = 0.0;
        let mut stack = vec![(
            from,
            self.direction(target, from),
            to,
            self.direction(target, to),
        )];
        while let Some((s0, d0, s1, d1)) = stack.pop() {
            *steps += 1;
            if *steps > MOST_TURN_STEPS {
                return Err(TOO_CLOSE);
            }
            if craft3d_geom::allowance::pass() {
                return Err(SPENT);
            }
            // A stretch that stays within a disc that does not contain
            // the target turns by less than half a turn, which is what
            // `angle` assumes: halved until it does.
            let far = d0.0.phypot(d0.1);
            if far > pace * (s1.t - s0.t).abs() {
                total += angle(d0, d1);
                continue;
            }
            let middle = 0.5 * (s0.t + s1.t);
            if !((middle > s0.t && middle < s1.t) || (middle < s0.t && middle > s1.t)) {
                return Err(TOO_CLOSE);
            }
            // Unrolled from the stretch's start: the stretch is within a
            // step of a walk, along which neither angle moves by half a
            // turn.
            let (u, v) = torus_angles(&self.frame, self.major, seg.curve.eval(middle));
            let between = Station {
                t: middle,
                u: s0.u + short_way(s0.u, u),
                v: s0.v + short_way(s0.v, v),
            };
            if !(between.u.is_finite() && between.v.is_finite()) {
                return Err(TOO_CLOSE);
            }
            let dm = self.direction(target, between);
            stack.push((between, dm, s1, d1));
            stack.push((s0, d0, between, dm));
        }
        Ok(total)
    }

    /// How many times the loop as it was followed (one copy of it on the
    /// cylinder) goes around the point at angle `target.0` and height
    /// `target.1`, counter-clockwise in the chart.
    fn wound(&self, loop_: &[Seg], walk: &Walk, target: (f64, f64)) -> Result<i32, Reason> {
        let mut total = 0.0;
        let mut steps = 0_usize;
        for (seg, stations) in loop_.iter().zip(&walk.pieces) {
            let pace = SLACK * speed_bound(&seg.curve, seg.range) * self.pace();
            if !(pace.is_finite() && pace > 0.0) {
                return Err(TOO_CLOSE);
            }
            for pair in stations.windows(2) {
                let [from, to] = pair else {
                    continue;
                };
                total += self.turn(seg, *from, *to, target, pace, &mut steps)?;
            }
        }
        let turns = total / TAU;
        let whole = turns.round();
        if !(whole.is_finite() && (turns - whole).abs() < 0.05 && whole.abs() < 1e6) {
            return Err(TOO_CLOSE);
        }
        Ok(whole as i32)
    }

    /// `W(about)` of the module's text for the loops given: a whole
    /// number `n` on one side of them and `n ± 1` on the other, when they
    /// bound something together (their turns add up to zero; refused
    /// otherwise).
    pub(super) fn winding<'a>(
        &self,
        loops: impl IntoIterator<Item = &'a [Seg]>,
        about: Vec3,
    ) -> Result<i32, Reason> {
        let (u, v) = torus_angles(&self.frame, self.major, about);
        if !(u.is_finite() && v.is_finite()) {
            return Err(TOO_CLOSE);
        }
        let at = Station { t: 0.0, u, v };
        let target = (self.around(at), self.height(at));
        let margin = self.margin();
        let mut total = 0_i64;
        let mut turns = 0_i64;
        for loop_ in loops {
            let made;
            let walk = match self.walk_of(loop_) {
                Some(walk) => walk,
                None => {
                    made = self.walked(loop_)?;
                    &made
                }
            };
            turns += i64::from(walk.turns);
            // A loop that does not go around the cylinder lies, with all
            // its copies, between two angles around it; where those leave
            // part of the turn free and the point is in that part, none
            // of its copies goes around the point.
            let around = self.margin_around();
            let width = walk.last - walk.first + 2.0 * around;
            if walk.turns == 0
                && width < TAU
                && (target.0 - (walk.first - around)).rem_euclid(TAU) > width
            {
                continue;
            }
            // The copy `k` of the loop is `k` turns of the height up. The
            // first copy wholly above the point, and the lowest that is
            // not wholly below it.
            let above = ((target.1 - walk.low + margin) / TAU).floor() + 1.0;
            let lowest = ((target.1 - walk.high - margin) / TAU).ceil();
            if !(above.is_finite() && lowest.is_finite())
                || above.abs() > 1e6
                || lowest.abs() > 1e6
                || above - lowest > MOST_COPIES
            {
                return Err(TOO_LONG);
            }
            let (above, lowest) = (above as i64, lowest as i64);
            for copy in lowest..above {
                // The copy about the point is the loop about the point as
                // many turns down.
                let about = (target.0, target.1 - TAU * copy as f64);
                total += i64::from(self.wound(loop_, walk, about)?);
            }
            total -= i64::from(walk.turns) * above;
        }
        if turns != 0 {
            return Err(TWO_WAYS);
        }
        i32::try_from(total).map_err(|_| TOO_CLOSE)
    }
}

/// Loops drawn on a torus along its circles, for the tests of the chart
/// and of the regions: every piece is an arc of a circle around the axis
/// or of a circle around the tube, so where a point lies is known from
/// its two angles.
#[cfg(test)]
pub(super) mod drawn {
    use super::super::outline::Seg;
    use craft3d_geom::{Circle, Curve3};
    use craft3d_math::Portable;
    use craft3d_math::{Frame, Vec3};
    use std::f64::consts::TAU;

    /// The point of the torus at the angle `u` about its axis and `v`
    /// around its tube.
    pub fn at(frame: &Frame, major: f64, minor: f64, u: f64, v: f64) -> Vec3 {
        let (su, cu) = u.psin_cos();
        let (sv, cv) = v.psin_cos();
        let reach = major + minor * cv;
        frame.point(reach * cu, reach * su, minor * sv)
    }

    /// The circle around the axis at the angle `v` around the tube: its
    /// parameter is the angle about the axis.
    pub fn ring(frame: &Frame, major: f64, minor: f64, v: f64) -> Curve3 {
        let (sin, cos) = v.psin_cos();
        let level = frame.at(frame.point(0.0, 0.0, minor * sin)).unwrap();
        Curve3::Circle(Circle::new(level, major + minor * cos).unwrap())
    }

    /// The circle around the tube at the angle `u` about the axis: its
    /// parameter is the angle around the tube.
    pub fn hoop(frame: &Frame, major: f64, minor: f64, u: f64) -> Curve3 {
        let (sin, cos) = u.psin_cos();
        let out = frame.vector(cos, sin, 0.0);
        let centre = frame.point(major * cos, major * sin, 0.0);
        let across = Frame::new(centre, out.cross(frame.z()), out).unwrap();
        Curve3::Circle(Circle::new(across, minor).unwrap())
    }

    /// The piece of `curve` the loop runs along from the parameter `from`
    /// to the parameter `to`.
    pub fn piece(curve: Curve3, from: f64, to: f64) -> Seg {
        let range = (from.min(to), from.max(to));
        Seg {
            a: curve.eval(range.0),
            b: curve.eval(range.1),
            curve,
            range,
            reversed: to < from,
        }
    }

    /// The loop through `corners` (the angle about the axis and the angle
    /// around the tube of each, unrolled: each step changes one of the
    /// two), closed by a last step to the first corner as many whole
    /// turns on as `closing` says.
    pub fn path(
        frame: &Frame,
        major: f64,
        minor: f64,
        corners: &[(f64, f64)],
        closing: (i32, i32),
    ) -> Vec<Seg> {
        let mut segs = Vec::new();
        for (i, &from) in corners.iter().enumerate() {
            let to = match corners.get(i + 1) {
                Some(&next) => next,
                None => (
                    corners[0].0 + TAU * f64::from(closing.0),
                    corners[0].1 + TAU * f64::from(closing.1),
                ),
            };
            if from.1 == to.1 {
                segs.push(piece(ring(frame, major, minor, from.1), from.0, to.0));
            } else {
                assert_eq!(from.0, to.0, "a step changes one angle");
                segs.push(piece(hoop(frame, major, minor, from.0), from.1, to.1));
            }
        }
        segs
    }

    /// The loop beside the path through `corners` (as [`path`] takes
    /// them), `width` to its left for a positive width and to its right
    /// for a negative one, in the plane of the two angles.
    pub fn beside(corners: &[(f64, f64)], closing: (i32, i32), width: f64) -> Vec<(f64, f64)> {
        let n = corners.len();
        let turn = (TAU * f64::from(closing.0), TAU * f64::from(closing.1));
        let corner = |i: usize| -> (f64, f64) {
            // The corner `i`, counted on past the end of the path.
            let (c, wraps) = (corners[i % n], (i / n) as f64);
            (c.0 + turn.0 * wraps, c.1 + turn.1 * wraps)
        };
        let left = |from: (f64, f64), to: (f64, f64)| -> (f64, f64) {
            let (du, dv) = (to.0 - from.0, to.1 - from.1);
            let length = du.abs() + dv.abs();
            (-dv / length, du / length)
        };
        (0..n)
            .map(|i| {
                // The corner between the step before it and the step
                // after it: moved by both steps' left sides.
                let (before, here, after) = (corner(i + n - 1), corner(i + n), corner(i + n + 1));
                let (l0, l1) = (left(before, here), left(here, after));
                let here = corners[i];
                (
                    here.0 + width * (l0.0 + l1.0),
                    here.1 + width * (l0.1 + l1.1),
                )
            })
            .collect()
    }

    /// Whether the point at the angles `(u, v)` is nearer than `width`
    /// (the greater of the two differences of angle) to the path through
    /// `corners`, on the torus; the path closed as [`path`] closes it, or
    /// left open. Each angle of the point is tried up to three turns
    /// either way, which reaches every step of a path that stays within
    /// two turns of zero from a point within one turn of it: a path or a
    /// point beyond that is refused here, not answered wrongly (a class
    /// that goes around more often needs more turns tried).
    pub fn near(
        corners: &[(f64, f64)],
        closing: Option<(i32, i32)>,
        width: f64,
        u: f64,
        v: f64,
    ) -> bool {
        (0..corners.len()).any(|i| {
            let from = corners[i];
            let to = match (corners.get(i + 1), closing) {
                (Some(&next), _) => next,
                (None, Some(closing)) => (
                    corners[0].0 + TAU * f64::from(closing.0),
                    corners[0].1 + TAU * f64::from(closing.1),
                ),
                (None, None) => return false,
            };
            let (u0, u1) = (from.0.min(to.0) - width, from.0.max(to.0) + width);
            let (v0, v1) = (from.1.min(to.1) - width, from.1.max(to.1) + width);
            assert!(
                u.abs() <= TAU && v.abs() <= TAU,
                "a point more than a turn from zero: ({u}, {v})"
            );
            assert!(
                u0.min(v0) >= -2.0 * TAU && u1.max(v1) <= 2.0 * TAU,
                "a step more than two turns from zero: {from:?} to {to:?}"
            );
            let within = |x: f64, low: f64, high: f64| {
                (-3..=3).any(|turns: i32| {
                    let lifted = x + TAU * f64::from(turns);
                    lifted > low && lifted < high
                })
            };
            within(u, u0, u1) && within(v, v0, v1)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::drawn::{at, beside, near, path};
    use super::*;
    use crate::boolean::chart::{About, Chart};
    use crate::boolean::outline::Sheet;
    use craft3d_geom::{Circle, Surface, Torus};

    /// The frames the tests draw their tori in: the world's, and one
    /// turned and moved out of the axes.
    fn frames() -> [Frame; 2] {
        [
            Frame::WORLD,
            Frame::new(
                Vec3::new(1.0, -2.0, 0.5),
                Vec3::new(0.3, -0.4, 0.8),
                Vec3::new(1.0, 0.2, 0.0),
            )
            .unwrap(),
        ]
    }

    /// The frame with its origin `k` times as far out.
    fn scaled(frame: &Frame, k: f64) -> Frame {
        frame.at(frame.origin() * k).unwrap()
    }

    const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

    /// The chart of the loops, which no circle of the torus misses: made
    /// the way a face's chart is made, and of this kind.
    fn chart_of(frame: &Frame, major: f64, minor: f64, loops: &[Vec<Seg>]) -> Chart {
        let surface = Surface::Torus(Torus::new(*frame, major, minor).unwrap());
        let chart = Chart::new(Sheet::bare(&surface), loops).unwrap();
        assert!(
            matches!(chart, Chart::Unrolled(_)),
            "a circle of the torus misses the loops: {chart:?}"
        );
        chart
    }

    #[test]
    fn whole_numbers_that_complete_a_way_around() {
        for a in -7_i32..=7 {
            for b in -7_i32..=7 {
                let common = (1..=7).filter(|d| a % d == 0 && b % d == 0).max().unwrap();
                let found = completing((a, b));
                if (a, b) == (0, 0) || common != 1 {
                    assert_eq!(found, None, "({a}, {b})");
                } else {
                    let (p, q) = found.unwrap();
                    assert_eq!(a * q - b * p, 1, "({a}, {b}): ({p}, {q})");
                }
            }
        }
    }

    /// A strip of the torus that climbs around it like a stair: one loop
    /// that does not go around the torus, and that every circle around
    /// the axis and every circle around the tube crosses. With a small
    /// loop beside it.
    #[test]
    fn a_stair_that_no_circle_misses_is_told_from_what_lies_beside_it() {
        let stair = [
            (0.0, 0.0),
            (4.0, 0.0),
            (4.0, 4.3),
            (5.0, 4.3),
            (5.0, 7.0),
            (7.0, 7.0),
        ];
        // Around the stair, 0.15 from it: out along its right side, back
        // along its left.
        let w = 0.15;
        let rim = [
            (-w, -w),
            (4.0 + w, -w),
            (4.0 + w, 4.3 - w),
            (5.0 + w, 4.3 - w),
            (5.0 + w, 7.0 - w),
            (7.0 + w, 7.0 - w),
            (7.0 + w, 7.0 + w),
            (5.0 - w, 7.0 + w),
            (5.0 - w, 4.3 + w),
            (4.0 - w, 4.3 + w),
            (4.0 - w, w),
            (-w, w),
        ];
        // A small square well clear of the stair.
        let square = [(1.5, 2.0), (2.0, 2.0), (2.0, 2.5), (1.5, 2.5)];
        let in_stair = |u: f64, v: f64, slack: f64| near(&stair, None, w + slack, u, v);
        let in_square = |u: f64, v: f64, slack: f64| {
            let (u, v) = (u.rem_euclid(TAU), v.rem_euclid(TAU));
            u > 1.5 - slack && u < 2.0 + slack && v > 2.0 - slack && v < 2.5 + slack
        };
        for frame in frames() {
            for k in SCALES {
                let frame = scaled(&frame, k);
                let (major, minor) = (10.0 * k, 3.0 * k);
                let loops = vec![
                    path(&frame, major, minor, &rim, (0, 0)),
                    path(&frame, major, minor, &square, (0, 0)),
                ];
                let chart = chart_of(&frame, major, minor, &loops);
                assert_eq!(chart.turns(&loops[0]), Ok(0));
                assert_eq!(chart.turns(&loops[1]), Ok(0));
                let (mut inside, mut outside) = (0, 0);
                for i in 0..40 {
                    for j in 0..40 {
                        let (u, v) = (0.05 + 0.157 * f64::from(i), -3.1 + 0.157 * f64::from(j));
                        let about = About::Point(at(&frame, major, minor, u, v));
                        let what = format!("scale {k}, ({u}, {v})");
                        // Clear of both loops by a hundredth of a radian.
                        let stair_in = in_stair(u, v, -0.01);
                        let stair_out = !in_stair(u, v, 0.01);
                        let square_in = in_square(u, v, -0.01);
                        let square_out = !in_square(u, v, 0.01);
                        if !((stair_in || stair_out) && (square_in || square_out)) {
                            continue;
                        }
                        let stair_winds = chart.winding([loops[0].as_slice()], about).unwrap();
                        let square_winds = chart.winding([loops[1].as_slice()], about).unwrap();
                        let both = chart
                            .winding(loops.iter().map(Vec::as_slice), about)
                            .unwrap();
                        assert_eq!(stair_winds.abs(), i32::from(stair_in), "{what}");
                        assert_eq!(square_winds.abs(), i32::from(square_in), "{what}");
                        assert_eq!(both, stair_winds + square_winds, "{what}");
                        if stair_in {
                            inside += 1;
                        } else {
                            outside += 1;
                        }
                    }
                }
                assert!(inside > 50 && outside > 500, "{inside} in, {outside} out");
            }
        }
    }

    /// A band along a path that goes once around the axis and, on its
    /// way, more than once up and down around the tube: its two rims go
    /// around the torus, one each way, and no circle misses them. One rim
    /// alone bounds nothing and is refused.
    #[test]
    fn a_band_around_the_axis_that_no_circle_misses() {
        let middle = [
            (1.0, 0.0),
            (1.0, 3.5),
            (2.0, 3.5),
            (2.0, 7.0),
            (3.0, 7.0),
            (3.0, 3.5),
            (4.0, 3.5),
            (4.0, 0.0),
        ];
        let w = 0.15;
        let left = beside(&middle, (1, 0), w);
        let mut right = beside(&middle, (1, 0), -w);
        // The right rim the other way round, so that the band is to the
        // left of both.
        right.reverse();
        for frame in frames() {
            for k in SCALES {
                let frame = scaled(&frame, k);
                let (major, minor) = (10.0 * k, 3.0 * k);
                let loops = vec![
                    path(&frame, major, minor, &left, (1, 0)),
                    path(&frame, major, minor, &right, (-1, 0)),
                ];
                let chart = chart_of(&frame, major, minor, &loops);
                let turns = [
                    chart.turns(&loops[0]).unwrap(),
                    chart.turns(&loops[1]).unwrap(),
                ];
                assert_eq!(turns[0].abs(), 1);
                assert_eq!(turns[0] + turns[1], 0);
                let mut found: [Option<i32>; 2] = [None, None];
                let mut counted = [0, 0];
                for i in 0..40 {
                    for j in 0..40 {
                        let (u, v) = (0.05 + 0.157 * f64::from(i), -3.1 + 0.157 * f64::from(j));
                        let about = About::Point(at(&frame, major, minor, u, v));
                        let within = near(&middle, Some((1, 0)), w - 0.01, u, v);
                        if !within && near(&middle, Some((1, 0)), w + 0.01, u, v) {
                            continue;
                        }
                        let winds = chart
                            .winding(loops.iter().map(Vec::as_slice), about)
                            .unwrap();
                        let side = usize::from(within);
                        counted[side] += 1;
                        match found[side] {
                            None => found[side] = Some(winds),
                            Some(before) => {
                                assert_eq!(
                                    winds, before,
                                    "scale {k}, ({u}, {v}), in the band: {within}"
                                );
                            }
                        }
                    }
                }
                let (Some(out), Some(within)) = (found[0], found[1]) else {
                    panic!("no point on one side: {counted:?}");
                };
                assert_eq!((out - within).abs(), 1, "scale {k}");
                assert!(counted[0] > 500 && counted[1] > 50, "{counted:?}");
                // One rim alone goes around the torus and bounds nothing.
                let about = About::Point(at(&frame, major, minor, 0.5, 2.0));
                assert_eq!(chart.winding([loops[0].as_slice()], about), Err(TWO_WAYS));
            }
        }
    }

    /// A band between two of the circles in which a plane that touches a
    /// torus twice cuts it (Villarceau's): each goes once around the axis
    /// and once around the tube, so every circle of either kind crosses
    /// both. Where a point lies is known from the circle of their family
    /// through it.
    #[test]
    fn a_band_between_two_circles_that_go_around_both_ways() {
        for frame in frames() {
            for k in SCALES {
                let frame = scaled(&frame, k);
                let (major, minor) = (10.0 * k, 3.0 * k);
                let tilt = (minor / major).pasin();
                // The circle of the family turned by `turn` about the
                // axis, and its point at the parameter `t`.
                let circle = |turn: f64| -> Curve3 {
                    let (sin, cos) = turn.psin_cos();
                    let e1 = frame.vector(cos, sin, 0.0);
                    let e2 = frame.vector(-sin, cos, 0.0);
                    let up = e2 * tilt.pcos() + frame.z() * tilt.psin();
                    let centre = frame.origin() + e1 * minor;
                    let plane = Frame::new(centre, e1.cross(up), e1).unwrap();
                    Curve3::Circle(Circle::new(plane, major).unwrap())
                };
                let whole = |curve: Curve3, reversed: bool| Seg {
                    a: curve.eval(0.0),
                    b: curve.eval(0.0),
                    curve,
                    range: (0.0, TAU),
                    reversed,
                };
                let (first, second) = (0.4, 1.3);
                let loops = vec![
                    vec![whole(circle(first), false)],
                    vec![whole(circle(second), true)],
                ];
                let chart = chart_of(&frame, major, minor, &loops);
                let turns = [
                    chart.turns(&loops[0]).unwrap(),
                    chart.turns(&loops[1]).unwrap(),
                ];
                assert_eq!(turns[0].abs(), 1);
                assert_eq!(turns[0] + turns[1], 0);
                let mut found: [Option<i32>; 2] = [None, None];
                for i in 0..48 {
                    let turn = 0.013 + TAU * f64::from(i) / 48.0;
                    let within = turn > first + 0.01 && turn < second - 0.01;
                    if !within && turn > first - 0.01 && turn < second + 0.01 {
                        continue;
                    }
                    for j in 0..24 {
                        let about =
                            About::Point(circle(turn).eval(0.1 + TAU * f64::from(j) / 24.0));
                        let winds = chart
                            .winding(loops.iter().map(Vec::as_slice), about)
                            .unwrap();
                        let side = usize::from(within);
                        match found[side] {
                            None => found[side] = Some(winds),
                            Some(before) => assert_eq!(winds, before, "scale {k}, turn {turn}"),
                        }
                    }
                }
                let (Some(out), Some(within)) = (found[0], found[1]) else {
                    panic!("no point on one side");
                };
                assert_eq!((out - within).abs(), 1, "scale {k}");
            }
        }
    }

    /// A loop that goes around the tube more often than is followed is
    /// refused as that, not as a loop that does not close; one within
    /// the limit that goes around more than once bounds no face.
    #[test]
    fn a_loop_that_goes_around_too_often_is_refused_in_its_own_words() {
        use super::drawn::{hoop, piece};
        let frame = frames()[1];
        let (major, minor) = (10.0, 3.0);
        let wound = |turns: f64| {
            vec![vec![piece(
                hoop(&frame, major, minor, 0.7),
                0.0,
                TAU * turns,
            )]]
        };
        assert_eq!(
            Unrolled::new(frame, major, minor, &wound(65.0)).err(),
            Some(WOUND_UP)
        );
        assert_eq!(
            Unrolled::new(frame, major, minor, &wound(64.0)).err(),
            Some(TWO_WAYS)
        );
        assert!(Unrolled::new(frame, major, minor, &wound(1.0)).is_ok());
    }

    /// A loop the chart was not made for is followed when it is asked
    /// about, and answered as one it was made for.
    #[test]
    fn a_loop_the_chart_was_not_made_for_is_followed_when_asked() {
        let frame = frames()[1];
        let (major, minor) = (10.0, 3.0);
        let square = [(1.5, 2.0), (2.0, 2.0), (2.0, 2.5), (1.5, 2.5)];
        let other = [(3.5, -1.0), (4.5, -1.0), (4.5, -0.5), (3.5, -0.5)];
        let made_for = vec![path(&frame, major, minor, &square, (0, 0))];
        let asked = path(&frame, major, minor, &other, (0, 0));
        let chart = Unrolled::new(frame, major, minor, &made_for).unwrap();
        assert!(chart.walk_of(&made_for[0]).is_some());
        assert!(chart.walk_of(&asked).is_none());
        let inside = at(&frame, major, minor, 4.0, -0.75);
        let outside = at(&frame, major, minor, 1.0, -0.75);
        assert_eq!(
            chart.winding([asked.as_slice()], inside).map(i32::abs),
            Ok(1)
        );
        assert_eq!(chart.winding([asked.as_slice()], outside), Ok(0));
        assert_eq!(chart.winding([made_for[0].as_slice()], inside), Ok(0));
    }
}
