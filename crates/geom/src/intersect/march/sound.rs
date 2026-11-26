//! Whether an answer of a march asked again is the crossing, read from its
//! curves and not from how they were made ([`Marcher::checked`]).
//!
//! A march asked again (with crossing points marched through, or with the
//! arms of crossing points seeded near them) is taken in place of what was
//! answered before only where its curves are checked as a crossing: what
//! closes the march off where it ends (no open curve ends inside the box
//! away from a crossing point and the chart's border) says nothing of a
//! loop given twice, or of one left out. So the curves are read at places
//! a tolerance apart (fewer where they are very long), put on a grid, and
//! held to three things:
//!
//! - *nothing given twice*: away from the crossing points (their zones,
//!   and the zones the points marched through would have had), no place
//!   of a curve lies within two tolerances of another curve, or of a
//!   stretch of the same curve further along it than a few cells, over
//!   more than eight tolerances in all;
//! - *nothing left out of what the cells found*: every seed, brought onto
//!   `f = 0` inside the box (not in a zone, a lying border's band or a
//!   tacnode's disc), is within `4 + 2 / sin θ` tolerances of a curve
//!   (`θ` the angle between the surfaces there; where that is more than
//!   64 tolerances, the seed tells nothing and is not asked);
//! - *nothing left out of what was answered before*: where the march is
//!   asked again in place of an answer, every place of that answer's
//!   curves outside the zones of both marches is on a curve, within
//!   `4 + 4 / sin θ` tolerances, asked the same way.
//!
//! The places are a sample, not a proof: what lies between two of them
//! is a chord's distance off, and a stretch given twice shorter than
//! eight tolerances, or within a zone, is not seen. A check that cannot be
//! read (the curves not finite, or a tacnode's arms, which run within the
//! tolerance of each other by design) does not hold.

// `!(x > 0.0)` is deliberate: unlike `x <= 0.0` it is also true for NaN.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use super::super::meet::MeetingCurve;
use craft3d_math::Vec3;
use std::collections::BTreeMap;

/// The most places read along the curves of an answer together.
const MOST: usize = 1 << 17;
/// How long a stretch, in tolerances, may lie within [`NEAR`] of another
/// curve (or of a stretch of its own curve further along it) in all.
const TWICE: f64 = 8.0;
/// How near, in tolerances, two stretches of curve are one given twice.
const NEAR: f64 = 2.0;
/// The furthest, in tolerances, a seed or a place of the answer before is
/// looked for on the curves.
pub(super) const ROOM: f64 = 64.0;

/// What the checks found of an answer.
#[derive(Clone, Copy, Debug)]
pub(super) struct Sound {
    /// How long a stretch of the curves, outside the zones, lies within
    /// [`NEAR`] tolerances of another curve or of itself further along.
    pub(super) twice: f64,
    /// The seeds no curve passes.
    pub(super) missed: usize,
    /// The places of the answer before that no curve passes.
    pub(super) lost: usize,
    /// The curves could be read.
    pub(super) read: bool,
}

impl Sound {
    /// What an answer that cannot be checked is.
    pub(super) fn unread() -> Self {
        Self {
            twice: 0.0,
            missed: 0,
            lost: 0,
            read: false,
        }
    }

    /// Whether the answer is checked as a crossing, at tolerance `tol`.
    pub(super) fn holds(&self, tol: f64) -> bool {
        self.read && self.twice <= TWICE * tol && self.missed == 0 && self.lost == 0
    }
}

/// The places of one curve, in order.
struct Run {
    pts: Vec<Vec3>,
    /// How far along the curve each place is (by chords).
    along: Vec<f64>,
    closed: bool,
}

/// A grid of cells of side `cell`, each with the places in it (curve, place).
struct Grid {
    cell: f64,
    map: BTreeMap<(i64, i64, i64), Vec<(usize, usize)>>,
}

impl Grid {
    fn new(runs: &[Run], cell: f64) -> Option<Self> {
        if !(cell > 0.0 && cell.is_finite()) {
            return None;
        }
        let mut map: BTreeMap<(i64, i64, i64), Vec<(usize, usize)>> = BTreeMap::new();
        for (r, run) in runs.iter().enumerate() {
            for (s, p) in run.pts.iter().enumerate() {
                map.entry(Self::key(*p, cell)?).or_default().push((r, s));
            }
        }
        Some(Self { cell, map })
    }

    /// The cell a place is in; `None` where it is not finite or too far
    /// out for the grid's numbers.
    fn key(p: Vec3, cell: f64) -> Option<(i64, i64, i64)> {
        let k = |x: f64| {
            let q = (x / cell).floor();
            (q.abs() < 1e15).then_some(q as i64)
        };
        Some((k(p.x)?, k(p.y)?, k(p.z)?))
    }

    /// The places in the cell of `q` and the 26 about it, the cell of `q`
    /// first.
    fn about(&self, q: Vec3) -> impl Iterator<Item = &(usize, usize)> + '_ {
        let at = Self::key(q, self.cell);
        // (The 27 cells numbered 0 to 26 along z, then y, then x, from the
        // one a cell below on every axis: 13 is the cell of `q`.)
        (0..27_i64)
            .filter_map(move |n| {
                let c = match n {
                    0 => 13,
                    1..=13 => n - 1,
                    _ => n,
                };
                let (i, j, k) = at?;
                self.map
                    .get(&(i + c / 9 - 1, j + (c / 3) % 3 - 1, k + c % 3 - 1))
            })
            .flatten()
    }
}

/// The places of the curves of an answer, on two grids of cells: one for
/// looks within [`NEAR`] tolerances, one for looks within the reach it was
/// made for. A cell's side is a look's reach plus the longest chord, so
/// that a stretch within the reach of a place has an end in one of the 27
/// cells about it.
pub(super) struct Places {
    runs: Vec<Run>,
    longest: f64,
    near: Grid,
    far: Grid,
}

impl Places {
    /// The curves read a tolerance `tol` apart (further where together
    /// they would need more than [`MOST`] places), on grids for looks
    /// within [`NEAR`] tolerances and within `reach`. `None` where a
    /// curve's range or places are not finite.
    pub(super) fn new(curves: &[MeetingCurve], tol: f64, reach: f64) -> Option<Self> {
        let mut lengths = Vec::with_capacity(curves.len());
        for c in curves {
            let (t0, t1) = c.range;
            if !(t0.is_finite() && t1.is_finite() && t1 > t0) {
                return None;
            }
            let mut length = 0.0;
            let mut before = c.curve.eval(t0);
            for k in 1..=64_u32 {
                let p = c.curve.eval(t0 + (t1 - t0) * f64::from(k) / 64.0);
                length += before.distance(p);
                before = p;
            }
            if !length.is_finite() {
                return None;
            }
            lengths.push(length);
        }
        let total: f64 = lengths.iter().sum();
        let most = MOST as f64;
        let spacing = tol.max(total / most);
        if !(spacing > 0.0 && spacing.is_finite()) {
            return None;
        }
        let mut runs = Vec::with_capacity(curves.len());
        let mut longest = 0.0_f64;
        for (c, length) in curves.iter().zip(&lengths) {
            let (t0, t1) = c.range;
            // (At most `MOST` + 2 a curve; all together about `MOST` and
            // two a curve.)
            let n = (length / spacing).ceil().clamp(2.0, most);
            let count = n as u32;
            let mut pts = Vec::with_capacity(count as usize + 1);
            let mut along = Vec::with_capacity(count as usize + 1);
            let mut s = 0.0;
            for k in 0..=count {
                let p = c.curve.eval(t0 + (t1 - t0) * f64::from(k) / n);
                if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
                    return None;
                }
                if let Some(before) = pts.last() {
                    let chord = p.distance(*before);
                    longest = longest.max(chord);
                    s += chord;
                }
                pts.push(p);
                along.push(s);
            }
            runs.push(Run {
                pts,
                along,
                closed: c.closed,
            });
        }
        let near = Grid::new(&runs, NEAR * tol + longest)?;
        let far = Grid::new(&runs, reach + longest)?;
        Some(Self {
            runs,
            longest,
            near,
            far,
        })
    }

    /// Whether a stretch between two places of the curves that `counts`
    /// lets in (by its curve and its first place) lies within `radius` of
    /// `q` (no further than the reach the grids were made for).
    fn within(&self, q: Vec3, radius: f64, counts: impl Fn(usize, usize) -> bool) -> bool {
        let grid = if radius + self.longest <= self.near.cell {
            &self.near
        } else {
            &self.far
        };
        for &(r, s) in grid.about(q) {
            let Some(run) = self.runs.get(r) else {
                continue;
            };
            for a in [s.checked_sub(1), Some(s)].into_iter().flatten() {
                let (Some(pa), Some(pb)) = (run.pts.get(a), run.pts.get(a + 1)) else {
                    continue;
                };
                if counts(r, a) && to_segment(q, *pa, *pb) <= radius {
                    return true;
                }
            }
        }
        false
    }

    /// Whether a stretch of the curves lies within `radius` of `q` (no
    /// further than the reach the grids were made for).
    pub(super) fn passes(&self, q: Vec3, radius: f64) -> bool {
        self.within(q, radius, |_, _| true)
    }

    /// How long a stretch of the curves, in all, lies within [`NEAR`]
    /// tolerances of another curve, or of a stretch of its own curve more
    /// than four cells of the far grid along it, away from the places of
    /// `keep_out` (within each radius of its point).
    pub(super) fn twice(&self, tol: f64, keep_out: &[(Vec3, f64)]) -> f64 {
        let window = 4.0 * self.far.cell;
        let near = NEAR * tol;
        let mut twice = 0.0;
        for (r, run) in self.runs.iter().enumerate() {
            let length = run.along.last().copied().unwrap_or(0.0);
            for s in 1..run.pts.len() {
                let (Some(p), Some(at), Some(was)) =
                    (run.pts.get(s), run.along.get(s), run.along.get(s - 1))
                else {
                    continue;
                };
                if keep_out.iter().any(|(c, radius)| p.distance(*c) <= *radius) {
                    continue;
                }
                let given = self.within(*p, near, |other, a| {
                    if other != r {
                        return true;
                    }
                    let Some(there) = run.along.get(a) else {
                        return false;
                    };
                    let mut apart = (there - at).abs();
                    if run.closed {
                        apart = apart.min(length - apart);
                    }
                    apart > window
                });
                if given {
                    twice += at - was;
                }
            }
        }
        twice
    }

    /// Every place of the curves, for checking them against another
    /// answer's.
    pub(super) fn places(&self) -> impl Iterator<Item = Vec3> + '_ {
        self.runs.iter().flat_map(|r| r.pts.iter().copied())
    }
}

/// The distance from `p` to the segment from `a` to `b`.
fn to_segment(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let d = b - a;
    let l2 = d.dot(d);
    let s = if l2 > 0.0 {
        ((p - a).dot(d) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (a + d * s).distance(p)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Curve3, Line};

    fn line(from: Vec3, to: Vec3) -> MeetingCurve {
        MeetingCurve {
            curve: Curve3::Line(Line::through(from, to).unwrap()),
            range: (0.0, from.distance(to)),
            closed: false,
            tangent: false,
            exact: true,
            deviation: 0.0,
        }
    }

    #[test]
    fn a_stretch_given_by_two_curves_is_given_twice_and_two_crossing_lines_are_not() {
        let tol = 1e-6;
        let reach = ROOM * tol;
        // Two curves over the same 400 tolerances, one a tolerance off.
        let twice = Places::new(
            &[
                line(Vec3::ZERO, Vec3::new(4e-4, 0.0, 0.0)),
                line(Vec3::new(1e-4, 1e-6, 0.0), Vec3::new(3e-4, 1e-6, 0.0)),
            ],
            tol,
            reach,
        )
        .unwrap();
        let given = twice.twice(tol, &[]);
        assert!(given > 300.0 * tol, "{}", given / tol);
        // Two that cross at right angles: within two tolerances of each
        // other over about four tolerances each, nothing of it outside the
        // point kept out.
        let crossing = Places::new(
            &[
                line(Vec3::new(-2e-4, 0.0, 0.0), Vec3::new(2e-4, 0.0, 0.0)),
                line(Vec3::new(0.0, -2e-4, 0.0), Vec3::new(0.0, 2e-4, 0.0)),
            ],
            tol,
            reach,
        )
        .unwrap();
        assert!(crossing.twice(tol, &[]) <= 12.0 * tol);
        assert_eq!(crossing.twice(tol, &[(Vec3::ZERO, 1e-5)]), 0.0);
        // One curve that runs round a loop twice is given twice too.
        let round = |turns: f64| MeetingCurve {
            curve: Curve3::Circle(crate::Circle::new(craft3d_math::Frame::WORLD, 1e-4).unwrap()),
            range: (0.0, turns * std::f64::consts::TAU),
            closed: true,
            tangent: false,
            exact: true,
            deviation: 0.0,
        };
        let once = Places::new(&[round(1.0)], tol, reach).unwrap();
        assert!(once.twice(tol, &[]) <= TWICE * tol);
        let again = Places::new(&[round(2.0)], tol, reach).unwrap();
        assert!(again.twice(tol, &[]) > 500.0 * tol);
        // A seed on a curve is found there, one 100 tolerances off is not.
        assert!(crossing.passes(Vec3::new(1e-4, 0.0, 0.0), 1e-12));
        assert!(!crossing.passes(Vec3::new(1e-4, 1e-4, 0.0), reach));
    }

    #[test]
    fn a_curve_that_is_not_finite_is_not_read() {
        let mut bad = line(Vec3::ZERO, Vec3::X);
        bad.range = (0.0, f64::NAN);
        assert!(Places::new(&[bad], 1e-6, 64e-6).is_none());
        assert!(!Sound::unread().holds(1e-6));
    }
}
