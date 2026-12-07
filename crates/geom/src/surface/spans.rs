//! The foot of a point on a freeform surface that the readers of a face
//! share ([`Surface::nearest_foot`]: the nearer of the projection's and a
//! search's over the surface's spans, [`Surface::spans_nearest`]), for a
//! point whose foot the projection may not have given (2026-12-07, the
//! search moved here from `craft3d_topo::walk`; `docs/design/geometry.md`
//! › *A foot found over the spans*).
//!
//! [`Surface::project`] descends from the nearest of a 16 × 16 grid of
//! samples over the whole domain. On a spline surface wound many turns (the
//! flank of a thread, a spring, a strip wound on a cone) the grid's steps
//! are longer than a turn, and the descent can settle on another turn, a
//! pitch away: a local nearest point, not the nearest. The search samples
//! the surface where its own description changes, at every knot and the
//! middle of every knot span, so that each turn near the point has a sample
//! of its own, and descends from the samples nearer than their neighbours.

// `!(x <= y)` is deliberate: unlike `x > y` it is also true for NaN.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use super::Surface;
use crate::GeomError;
use craft3d_math::Vec3;
use std::sync::{Arc, OnceLock};

/// Most samples of the search over a surface's spans
/// ([`Surface::spans_nearest`]).
pub const SPANS_SAMPLES: usize = 1 << 12;
/// Samples nearer than (or as near as) each of their eight neighbours the
/// search descends from, the nearest first ([`Surface::spans_nearest`]).
pub const SPANS_LOWS: usize = 32;
/// Samples nearest of all the search descends from as well (a descent
/// from the nearest can stall where one from beside it does not)
/// ([`Surface::spans_nearest`]).
pub const SPANS_NEAREST: usize = 4;

/// Most evaluations of the surface one search over its spans makes
/// ([`Surface::spans_nearest`]): its samples, and for each of its
/// [`SPANS_NEAREST`] + [`SPANS_LOWS`] descents at most one look and five
/// evaluations a step for `PROJECT_STEPS` steps (a look and the four of
/// the surface's bending), and the distance of the foot it found.
pub const SPANS_MOST_EVALUATIONS: usize =
    SPANS_SAMPLES + (SPANS_NEAREST + SPANS_LOWS) * (1 + 5 * super::PROJECT_STEPS + 1);

/// A foot found on a surface ([`Surface::nearest_foot`],
/// [`Surface::spans_nearest`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfaceFoot {
    /// Its parameters, within the surface's domain.
    pub at: (f64, f64),
    /// `|p − S(at)|`, measured in space: finite, and never less than the
    /// distance from `p` to the surface.
    pub distance: f64,
}

/// What one search over a surface's spans took
/// ([`Surface::nearest_foot_counted`], [`Surface::spans_nearest_counted`]):
/// a count, the same for the same surface and point on every machine and
/// in every run, whatever the surface kept from searches before.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SpansWork {
    /// The samples whose distance from the point it measured: made once
    /// per NURBS surface and kept with it ([`Surface::spans_nearest`]),
    /// so a search after the first measures their distances and does not
    /// evaluate them again.
    pub samples: u64,
    /// The evaluations of the surface its descents made, with the
    /// distances of the feet they found.
    pub evaluations: u64,
}

/// The samples of the search over a surface's spans: the parameters of
/// each direction, the surface there (row-major, `us.len()` rows of
/// `vs.len()`), and which border rows are a pole. The same for every
/// point, so made once per NURBS surface and kept with it.
pub(crate) struct SpansSamples {
    us: Vec<f64>,
    vs: Vec<f64>,
    points: Vec<Vec3>,
    collapsed: [bool; 4],
}

/// What a NURBS surface keeps for the readers of its faces' feet once
/// made, shared by its clones (a clone has the same numbers): the
/// search's samples, with the work making them was charged
/// ([`crate::allowance`]: a hit charges it again, so the count does not
/// depend on what ran before), and the tree of its spans that the proof
/// that a point keeps clear of it walks ([`Surface::clear_of`]). Derived
/// from the surface's numbers alone: not part of its value.
#[derive(Clone, Default)]
pub(crate) struct FootCache(pub(crate) Arc<FootKept>);

/// [`FootCache`]'s contents.
#[derive(Default)]
pub(crate) struct FootKept {
    pub(crate) samples: OnceLock<(Arc<SpansSamples>, u64)>,
    pub(crate) clear: OnceLock<Option<Arc<super::clear::ClearTree>>>,
}

/// What a search under a bound that ran out says
/// ([`crate::allowance`]).
const SPENT: &str = "the search over a surface's spans for a point's foot: \
                     the work allowed ran out";

impl Surface {
    /// The foot of `p` the readers of a face share where the surface's
    /// projection may not have given it (on a surface wound many turns its
    /// grid's descent can settle on another turn): the nearer of the
    /// projection's foot ([`Surface::project`]) and the search's over the
    /// surface's spans ([`Surface::spans_nearest`]), **the projection's
    /// unless the search's is nearer by more than a distance's rounding
    /// there** (`16 ε (|p| + d)`). So wherever the projection gives the
    /// nearest point, this is that point, the same bits: it is never worse
    /// than the projection, by construction.
    ///
    /// **What comes back.** `Ok(Some(foot))`, within the domain, its
    /// distance finite and never less than the distance from `p` to the
    /// surface (both are points of it); `Ok(None)` where neither gives a
    /// foot; `Err(GeomError::InvalidParameter)` for a point that is not
    /// finite; `Err(GeomError::NoConvergence)` where the bound in force on
    /// this thread's work ran out during the search (never "no foot" for
    /// that). Not promised to be the nearest point: what each of the two
    /// promises (see them).
    ///
    /// **Work.** The projection's (bounded by its own caps, and remembered
    /// per surface: asked again, it charges what finding it took) and at
    /// most [`SPANS_MOST_EVALUATIONS`] more.
    pub fn nearest_foot(&self, p: Vec3) -> Result<Option<SurfaceFoot>, GeomError> {
        self.nearest_foot_counted(p).map(|(foot, _)| foot)
    }

    /// [`Surface::nearest_foot`], the same foot to the bit, and what its
    /// search over the spans took ([`SpansWork`]; the projection's work
    /// is the projection's own, [`Surface::project`]): for a reader that
    /// keeps its own count of work, such as a face's measure.
    pub fn nearest_foot_counted(
        &self,
        p: Vec3,
    ) -> Result<(Option<SurfaceFoot>, SpansWork), GeomError> {
        if !p.is_finite() {
            return Err(GeomError::InvalidParameter(
                "cannot look for the foot of a non-finite point",
            ));
        }
        let projected = self.project(p).ok().and_then(|at| {
            let distance = self.eval(at.0, at.1).distance(p);
            distance.is_finite().then_some(SurfaceFoot { at, distance })
        });
        let (searched, work) = self.spans_nearest_counted(p)?;
        let foot = match (projected, searched) {
            (Some(own), Some(other)) => {
                let rounding = 16.0 * f64::EPSILON * (p.length() + own.distance);
                Some(if other.distance < own.distance - rounding {
                    other
                } else {
                    own
                })
            }
            (own, other) => own.or(other),
        };
        Ok((foot, work))
    }

    /// The nearest foot of `p` that a search over the surface's spans
    /// finds: the raw second search, for a point whose foot
    /// [`Surface::project`] did not give. Readers ask
    /// [`Surface::nearest_foot`], which is never worse than the projection.
    ///
    /// **How.** On a Bézier or NURBS surface: the surface at each of its
    /// distinct knots within the domain and the middle of each knot span,
    /// per direction (nine evenly spaced places across a direction with
    /// fewer than three knots inside), thinned evenly to at most
    /// [`SPANS_SAMPLES`] samples (every second place of the direction with
    /// more of them, until the product is within it); a descent (the walk
    /// of [`Surface::project_from`]) from the [`SPANS_NEAREST`] nearest
    /// samples, and from the [`SPANS_LOWS`] nearest of the samples nearer
    /// than (or as near as) each of their eight neighbours; the nearest of
    /// the samples started from, the nearest sample of all, and the feet
    /// the descents found. On a surface wound many turns each turn near the
    /// point has such a sample, and the nearest samples of all can lie on
    /// the turns next to its own (a pitch away is nearer than a sample of
    /// its own turn a span round), so the descent from every turn's own
    /// finds its foot. **Beside a pole** (a border row of samples that is
    /// one point, as far as the samples tell: within 1e-9 of their extent,
    /// as [`Surface::project`] tells it): no sample of the row says which
    /// way to go, and a descent from it can stall there (its tangent along
    /// the border vanishes), so, as the projection does, the row is not
    /// started from and is not counted among a sample's neighbours; its
    /// neighbours are started from, and the descents step towards the pole
    /// by halves. (Before 2026-12-07's piece 1b the row was started from,
    /// and on a rational sphere the pole itself came back for 164 of 2 520
    /// points from ten degrees to the pole, up to 0.174 of the radius
    /// farther than the true foot.) On an analytic surface: its projection,
    /// the nearest point in closed form.
    ///
    /// **What comes back.**
    /// - `Ok(Some(foot))`: `foot.at` lies within the surface's domain
    ///   (the samples do, and a descent is held to it), and
    ///   `foot.distance` is `|p − S(foot.at)|`, finite. A point of the
    ///   surface bounds the distance from `p` to the surface from above, so
    ///   `foot.distance` is never less than that distance: a point off the
    ///   surface is never found on it. It is *not* promised to be the
    ///   nearest point (no sampled search can promise that): where the
    ///   distance to `p` has a dip narrower than the samples' spacing and
    ///   none of the descents started reaches it, a farther foot comes
    ///   back.
    /// - `Ok(None)`: no foot: the surface's domain is not finite and
    ///   ordered (both its ranges finite and longer than nothing), or no
    ///   sample of it lies a finite distance from `p` (a surface whose
    ///   points are not numbers there).
    /// - `Err(GeomError::InvalidParameter)`: `p` is not finite.
    /// - `Err(GeomError::NoConvergence)`: the bound in force on this
    ///   thread's work ([`crate::allowance::within`],
    ///   [`crate::allowance::asked_within`]) was reached before the search
    ///   or during it; nothing partial is returned, and it never says "no
    ///   foot" for that.
    ///
    /// **Work.** At most [`SPANS_MOST_EVALUATIONS`] evaluations of the
    /// surface: the samples, and the descents with their distances. Each
    /// is counted as every freeform evaluation is
    /// ([`crate::allowance`]); the bound in force is asked for before the
    /// samples and before each descent, so a search under a bound that runs
    /// out ends within one pass of the samples or one descent past it.
    /// **The samples are made once per NURBS surface** (the first search
    /// over it) **and kept with it and its clones**, with what making
    /// them was charged, which every later search charges again (so the
    /// count is the same whatever was searched before; 2026-12-07, the
    /// review of the measure's foot: a measure asking thousands of points
    /// of one face evaluated the same samples for each). Memory: the
    /// sample places of each direction (twice the surface's distinct
    /// knots in the domain at most, before thinning) and at most
    /// [`SPANS_SAMPLES`] points, about 100 kB, kept with the surface.
    ///
    /// **Determinism.** A function of the surface and the point alone: the
    /// samples kept are the ones made afresh, bit for bit, the samples and
    /// the starts in a fixed order (ties by index), no trigonometry.
    pub fn spans_nearest(&self, p: Vec3) -> Result<Option<SurfaceFoot>, GeomError> {
        self.spans_nearest_counted(p).map(|(foot, _)| foot)
    }

    /// [`Surface::spans_nearest`], the same foot to the bit, and what it
    /// took ([`SpansWork`]).
    pub fn spans_nearest_counted(
        &self,
        p: Vec3,
    ) -> Result<(Option<SurfaceFoot>, SpansWork), GeomError> {
        let mut work = SpansWork::default();
        if !p.is_finite() {
            return Err(GeomError::InvalidParameter(
                "cannot search for the foot of a non-finite point",
            ));
        }
        if !self.is_freeform() {
            let at = self.project(p)?;
            let distance = self.eval(at.0, at.1).distance(p);
            return Ok((
                distance.is_finite().then_some(SurfaceFoot { at, distance }),
                work,
            ));
        }
        let ((u0, u1), (v0, v1)) = self.domain();
        let finite = [u0, u1, v0, v1].iter().all(|x| x.is_finite());
        let ordered = u1 > u0 && v1 > v0;
        if !finite || !ordered {
            return Ok((None, work));
        }
        if crate::allowance::exhausted() {
            return Err(GeomError::NoConvergence(SPENT));
        }
        let samples = self.spans_samples();
        let SpansSamples {
            us,
            vs,
            points,
            collapsed,
        } = samples.as_ref();
        let collapsed = *collapsed;
        let (nu, nv) = (us.len(), vs.len());
        work.samples = points.len() as u64;
        let index = |i: usize, j: usize| i.saturating_mul(nv).saturating_add(j);
        // `|p − S|`, infinite where it is not a number.
        let grid: Vec<f64> = points
            .iter()
            .map(|s| {
                let d = s.distance(p);
                if d.is_finite() { d } else { f64::INFINITY }
            })
            .collect();
        let at = |i: usize, j: usize| grid.get(index(i, j)).copied().unwrap_or(f64::INFINITY);
        let last = (nu.saturating_sub(1), nv.saturating_sub(1));
        let skipped = |i: usize, j: usize| {
            (i == 0 && collapsed[0])
                || (i == last.0 && collapsed[1])
                || (j == 0 && collapsed[2])
                || (j == last.1 && collapsed[3])
        };
        // Every sample off a pole's row, and those nearer than (or as near
        // as) each of their neighbours off one, the nearest first; and the
        // nearest sample of all.
        let order = |a: &(f64, usize, usize), b: &(f64, usize, usize)| {
            a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)).then(a.2.cmp(&b.2))
        };
        let mut all: Vec<(f64, usize, usize)> = Vec::with_capacity(grid.len());
        let mut lows: Vec<(f64, usize, usize)> = Vec::new();
        let mut nearest_sample: Option<(f64, usize, usize)> = None;
        for i in 0..nu {
            for j in 0..nv {
                let d = at(i, j);
                if !d.is_finite() {
                    continue;
                }
                if nearest_sample.is_none_or(|n| order(&(d, i, j), &n).is_lt()) {
                    nearest_sample = Some((d, i, j));
                }
                if skipped(i, j) {
                    continue;
                }
                all.push((d, i, j));
                let lowest = (i.saturating_sub(1)..=(i + 1).min(last.0)).all(|a| {
                    (j.saturating_sub(1)..=(j + 1).min(last.1))
                        .all(|b| (a, b) == (i, j) || skipped(a, b) || !(at(a, b) < d))
                });
                if lowest {
                    lows.push((d, i, j));
                }
            }
        }
        // The nearest few alone in order (the keys are distinct: the same
        // starts as a sort of them all, bit for bit).
        if all.len() > SPANS_NEAREST {
            all.select_nth_unstable_by(SPANS_NEAREST.saturating_sub(1), order);
            all.truncate(SPANS_NEAREST);
        }
        all.sort_by(order);
        lows.sort_by(order);
        let mut starts: Vec<(f64, usize, usize)> =
            all.iter().copied().take(SPANS_NEAREST).collect();
        for low in lows.iter().take(SPANS_LOWS) {
            if !starts.iter().any(|s| (s.1, s.2) == (low.1, low.2)) {
                starts.push(*low);
            }
        }
        let sample = |i: usize, j: usize| match (us.get(i), vs.get(j)) {
            (Some(&u), Some(&v)) => Some((u, v)),
            _ => None,
        };
        let mut nearest: Option<SurfaceFoot> = None;
        let mut keep = |at: (f64, f64), d: f64| {
            if nearest.is_none_or(|n| d < n.distance) {
                nearest = Some(SurfaceFoot { at, distance: d });
            }
        };
        for &(d, i, j) in &starts {
            let Some((u, v)) = sample(i, j) else {
                continue;
            };
            if crate::allowance::exhausted() {
                return Err(GeomError::NoConvergence(SPENT));
            }
            keep((u, v), d);
            // The walk of `project_from`, told which border rows are a
            // pole (none: its own walk, bit for bit).
            let start = (u.clamp(u0, u1), v.clamp(v0, v1));
            let (_, fu, fv, settled, _, evaluations) =
                self.descend(p, start, (false, false), collapsed);
            work.evaluations = work.evaluations.saturating_add(evaluations);
            if settled && fu.is_finite() && fv.is_finite() {
                work.evaluations = work.evaluations.saturating_add(1);
                keep((fu, fv), distance(self, (fu, fv), p));
            }
        }
        // The nearest sample of all, a pole's among them: a point of the
        // surface, never farther than what the search keeps.
        if let Some((d, i, j)) = nearest_sample
            && let Some(uv) = sample(i, j)
        {
            keep(uv, d);
        }
        Ok((nearest, work))
    }

    /// The search's samples ([`SpansSamples`]): on a NURBS surface kept
    /// with it once made while the work is counted, with the work making
    /// them was charged, which a later search charges again
    /// ([`crate::allowance`]); made afresh on a Bézier patch (nine by
    /// nine). The domain is finite and ordered.
    fn spans_samples(&self) -> Arc<SpansSamples> {
        let Surface::Nurbs(s) = self else {
            return Arc::new(self.make_spans_samples());
        };
        let kept = &s.foot.0.samples;
        if let Some((samples, units)) = kept.get() {
            crate::allowance::charge(*units);
            return Arc::clone(samples);
        }
        let (made, units) = crate::allowance::measured(|| self.make_spans_samples());
        let made = Arc::new(made);
        if crate::allowance::counting() {
            let _ = kept.set((Arc::clone(&made), units));
        }
        made
    }

    /// [`Surface::spans_samples`], made: the surface at each of its
    /// distinct knots within the domain and the middle of each knot span,
    /// thinned evenly to at most [`SPANS_SAMPLES`], and its border rows
    /// that are one point.
    fn make_spans_samples(&self) -> SpansSamples {
        let ((u0, u1), (v0, v1)) = self.domain();
        let (knots_u, knots_v): (&[f64], &[f64]) = match self {
            Surface::Nurbs(s) => (s.knots_u(), s.knots_v()),
            _ => (&[], &[]),
        };
        let (mut us, mut vs) = (places(knots_u, u0, u1), places(knots_v, v0, v1));
        // Thinned evenly where there are more than the samples allow, the
        // longer direction first.
        while us.len().saturating_mul(vs.len()) > SPANS_SAMPLES {
            let longer = if us.len() >= vs.len() {
                &mut us
            } else {
                &mut vs
            };
            let kept: Vec<f64> = longer.iter().copied().step_by(2).collect();
            if kept.len() == longer.len() {
                break;
            }
            *longer = kept;
        }
        let (nu, nv) = (us.len(), vs.len());
        let points: Vec<Vec3> = us
            .iter()
            .flat_map(|u| vs.iter().map(move |v| (*u, *v)))
            .map(|(u, v)| self.eval(u, v))
            .collect();
        let index = |i: usize, j: usize| i.saturating_mul(nv).saturating_add(j);
        let point = |i: usize, j: usize| points.get(index(i, j)).copied();
        let collapsed = collapsed_rows(&points, nu, nv, point);
        SpansSamples {
            us,
            vs,
            points,
            collapsed,
        }
    }
}

/// Which border rows of the samples (`points`, `nu` rows of `nv`, by
/// `point(i, j)`) are one point, as far as the samples tell (within 1e-9 of
/// their extent, as `Surface::sample_grid` tells it): `[u start, u end,
/// v start, v end]`.
fn collapsed_rows(
    points: &[Vec3],
    nu: usize,
    nv: usize,
    point: impl Fn(usize, usize) -> Option<Vec3>,
) -> [bool; 4] {
    let Some(&first) = points.first() else {
        return [false; 4];
    };
    let extent = points
        .iter()
        .map(|q| q.distance(first))
        .filter(|d| d.is_finite())
        .fold(0.0, f64::max);
    let within = 1e-9 * extent;
    let (last_u, last_v) = (nu.saturating_sub(1), nv.saturating_sub(1));
    [
        one_point((0..nv).map(|j| point(0, j)), within),
        nu > 1 && one_point((0..nv).map(|j| point(last_u, j)), within),
        one_point((0..nu).map(|i| point(i, 0)), within),
        nv > 1 && one_point((0..nu).map(|i| point(i, last_v)), within),
    ]
}

/// Whether the points of `row` (at least two, every one a point) all lie
/// within `within` of its first.
fn one_point(mut row: impl Iterator<Item = Option<Vec3>>, within: f64) -> bool {
    let Some(Some(first)) = row.next() else {
        return false;
    };
    let mut more = false;
    for q in row {
        match q {
            Some(q) if q.distance(first) <= within => more = true,
            _ => return false,
        }
    }
    more
}

/// `|p − S(uv)|`, infinite where it is not a number.
fn distance(surface: &Surface, (u, v): (f64, f64), p: Vec3) -> f64 {
    let d = surface.eval(u, v).distance(p);
    if d.is_finite() { d } else { f64::INFINITY }
}

/// The parameters of one direction the search samples: its distinct knots
/// within `[lo, hi]` and the middle of each span between them; nine
/// evenly spaced places where that gives fewer.
fn places(knots: &[f64], lo: f64, hi: f64) -> Vec<f64> {
    let mut breaks: Vec<f64> = vec![lo];
    for &k in knots {
        if k > lo && k < hi && breaks.last().is_some_and(|last| k > *last) {
            breaks.push(k);
        }
    }
    breaks.push(hi);
    if breaks.len() < 5 {
        return (0..=8)
            .map(|i| lo + (hi - lo) * f64::from(i) / 8.0)
            .collect();
    }
    let mut out = Vec::with_capacity(2 * breaks.len());
    for pair in breaks.windows(2) {
        if let &[a, b] = pair {
            out.push(a);
            out.push(0.5 * (a + b));
        }
    }
    out.push(hi);
    out
}
