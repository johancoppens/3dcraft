//! The loops of a face drawn once in its chart, for many points of the
//! face to be told inside or outside of (`coincide.rs` asks it of every
//! sample of a face, tens of thousands: docs/design/booleans.md › *What
//! the confirmation costs*).
//!
//! [`Chart::winding`] cuts each piece of the loops into stretches until
//! each stretch's image lies in a disc about the image of its start that
//! does not hold the point wound about, and sums the angles the stretches
//! turn through: each less than half a turn. Drawn once, each piece is
//! cut into stretches whose discs are small against the drawing (a
//! [`SHARE`] of its extent), and the images of their starts make a
//! polygon. About a point outside every disc the loops wind as the
//! polygon does: a stretch's image and its chord both lie in its disc,
//! which does not hold the point, so they turn about it by the same
//! angle, less than half a turn. That is what [`Chart::winding`] finds
//! stretch by stretch, here counted by the polygon's crossings of a ray
//! from the point; about a point in a disc, [`Drawn::winding`] gives no
//! answer, and the winding is asked the long way. A grid of cells over
//! the drawing keeps, for each cell that no disc reaches, the winding at
//! its centre, which is the winding at every point of the cell (no
//! stretch's image crosses it): most points of a face are answered by a
//! look-up.
//!
//! Drawn for the charts whose direction from a point to another is the
//! difference of their images (a plane's, a cone's, a freeform surface's
//! drawn open, as an annulus or as a disc), and for a cylinder in the
//! plane of `w = e^{(height + i radius angle) / radius}`, whose
//! direction is that difference turned by a fixed angle and scaled. Not
//! for a sphere's, a torus's (cut open: [`Chart::winding`] also refuses a
//! loop that crosses the cut, which a polygon would not see) or a
//! freeform surface's that closes both ways or round a sphere.

use super::{Chart, Layout, speed_bound};
use crate::boolean::freeform::PatchTree;
use crate::boolean::outline::Seg;
use craft3d_math::Portable;
use craft3d_math::Vec3;
use std::f64::consts::TAU;
use std::sync::Arc;

/// The most stretches the loops of a face are cut into; past it, nothing
/// is drawn (every point asked the long way).
const MOST: usize = 1 << 15;
/// The largest disc of a stretch, as a share of the drawing's extent.
const SHARE: f64 = 1.0 / 128.0;
/// The cells of the grid each way.
const CELLS: usize = 128;
/// How much further than its disc's radius from a stretch's start a point
/// must be, as a share of the drawing's extent: a crossing's sign is then
/// read right whatever the rounding (it is at least this times the
/// stretch's rise, and the rounding is a few units in the last place of
/// the extent squared).
const MARGIN: f64 = 1e-6;
/// A cylinder's height over its radius beyond which `e^{height / radius}`
/// is not drawn.
const MOST_RISE: f64 = 64.0;
/// How near a walk onto a freeform surface must come to the point asked,
/// as a share of the surface's size, to be the point's own place on it
/// ([`Drawn::image`]).
const WALKED: f64 = 1e-9;

/// The loops of one face drawn in its chart (see the module).
pub(in crate::boolean) struct Drawn {
    /// The images of the stretches' starts, loop by loop, in the loop's
    /// own direction (each closed by its first point).
    polygons: Vec<Vec<(f64, f64)>>,
    /// The image of each stretch's start and the radius of its disc.
    discs: Vec<(f64, f64, f64)>,
    /// How far beyond its radius a disc reaches when a point is tried.
    margin: f64,
    /// The grid: its lower corner, the side of a cell, and per cell
    /// whether a disc reaches it (`None`) or the winding about its centre,
    /// found the first time it is asked (`Some(None)` until then).
    origin: (f64, f64),
    side: f64,
    cells: Vec<Option<Option<i32>>>,
    /// On a freeform surface, the parameters of the point asked last
    /// ([`Drawn::image`]).
    hint: Option<(f64, f64)>,
    /// The chart the loops are drawn in where it is not the face's own
    /// ([`Chart::of_own_parameters`]).
    chart: Option<Chart>,
}

impl Chart {
    /// The image in the plane [`Drawn`] is drawn in of a point of the
    /// surface: the chart's coordinates, or `w` on a cylinder. `None` for
    /// a chart that is not drawn.
    pub(in crate::boolean) fn drawn_image(&self, p: Vec3) -> Option<(f64, f64)> {
        match self {
            Chart::Plane(_)
            | Chart::Cone(_)
            | Chart::Patch {
                layout: Layout::Open | Layout::Annulus | Layout::Disc { .. },
                ..
            } => {
                let (x, y) = self.coordinates(p);
                (x.is_finite() && y.is_finite()).then_some((x, y))
            }
            Chart::Cylinder { frame, radius } => {
                let (x, y, z) = frame.local(p);
                let reach = x.phypot(y);
                let rise = z / radius;
                if !(reach.is_finite() && reach > 0.0 && rise.abs() <= MOST_RISE) {
                    return None;
                }
                let e = rise.pexp();
                Some((e * x / reach, e * y / reach))
            }
            _ => None,
        }
    }

    /// The radius of a disc about the image of `start` that holds the
    /// images of every point of the surface within `length` of it (along
    /// the surface or a curve on it): `length` times how far the image
    /// moves per unit of distance there. `None` where it cannot be bounded.
    fn drawn_reach(&self, start: Vec3, length: f64) -> Option<f64> {
        let reach = match self {
            // (The chart's own bound: what `Chart::winding` cuts its
            // stretches by.)
            Chart::Plane(_) | Chart::Cone(_) => length,
            // On a freeform surface drawn in its parameters (no pole),
            // the chart's bound near the stretch where there is one, as
            // `Chart::turn` takes it (`pace_over`): every point of the
            // stretch is within `length` of its start, so its foot on the
            // surface is within twice that and the start's own distance
            // from the surface, `|f(q) − p| ≤ |f(q) − q| + |q − p|` and
            // `|f(q) − q| ≤ |q − p| + d(p)`; over the pieces that reach
            // there the parameters move at most `1 / σ` per unit of
            // length (`PatchTree::sigma_near`, a lower bound on the
            // Jacobian's least singular value there). A face whose
            // parameter crawls somewhere is cut finely only near there,
            // not all along by the surface's least `σ` (the fifth review
            // of the band's mend, R5-1: walls whose pace varies 4 and 13
            // times drew in 3 984 and 10 544 stretches, not 10 240 and
            // 24 576). The wall whose pace varies 58 times is still not
            // drawn: its surface's own chart is not made and its evened
            // chart is not drawn either (not traced further; owed).
            Chart::Patch {
                tree,
                speed,
                layout: Layout::Open,
                ..
            } if tree.parameter_speed().is_some() => {
                let local = tree
                    .nearest(start)
                    .and_then(|near| tree.sigma_near(start, 2.0 * length + near.distance));
                match local {
                    Some(sigma) if sigma > 0.0 => (1.0 / sigma).min(*speed) * length,
                    _ => speed * length,
                }
            }
            Chart::Patch { speed, .. } => speed * length,
            Chart::Cylinder { frame, radius } => {
                // |dw| = |w| |dz / radius + i dθ| ≤ |w| |dp| / min(radius,
                // reach), with |w| = e^{z / radius}: over the points
                // within `length` of `start`, z is at most `length` above
                // its height and the reach at most `length` below its own.
                let (x, y, z) = frame.local(start);
                let near = (x.phypot(y) - length).min(*radius);
                let rise = (z + length) / radius;
                if !(near > 0.0 && rise.abs() <= MOST_RISE) {
                    return None;
                }
                rise.pexp() * length / near
            }
            _ => return None,
        };
        (reach.is_finite() && reach >= 0.0).then_some(reach)
    }

    /// The loops drawn once (see [`Drawn`]); `None` for a chart that is
    /// not drawn, or loops that cannot be (a piece without a bound on its
    /// speed, more than [`MOST`] stretches).
    pub(in crate::boolean) fn draw(&self, loops: &[Vec<Seg>]) -> Option<Drawn> {
        // The extent of the drawing, from the images of the pieces' ends.
        // (Not their whole images: a loop of one closed piece, a circle,
        // gives no extent and is not drawn, which is safe, its points
        // asked the long way; and the extent sets the discs' size, the
        // grid and the margin a point is answered with, so ends crowded
        // together against a drawing far larger would leave the margin
        // small against its coordinates: none measured comes near.)
        let (mut lo, mut hi) = (
            (f64::INFINITY, f64::INFINITY),
            (f64::NEG_INFINITY, f64::NEG_INFINITY),
        );
        for seg in loops.iter().flatten() {
            for p in [seg.a, seg.b] {
                let (x, y) = self.drawn_image(p)?;
                lo = (lo.0.min(x), lo.1.min(y));
                hi = (hi.0.max(x), hi.1.max(y));
            }
        }
        let extent = (hi.0 - lo.0).max(hi.1 - lo.1);
        if !(extent.is_finite() && extent > 0.0) {
            return None;
        }
        let largest = SHARE * extent;
        let margin = MARGIN * extent;
        let mut polygons = Vec::with_capacity(loops.len());
        let mut discs: Vec<(f64, f64, f64)> = Vec::new();
        for loop_ in loops {
            let mut polygon: Vec<(f64, f64)> = Vec::new();
            for seg in loop_ {
                let speed = speed_bound(&seg.curve, seg.range);
                let (t0, t1) = seg.range;
                if !(speed.is_finite() && speed >= 0.0 && t1 > t0) {
                    return None;
                }
                // The ends are the vertices, within the tolerance of the
                // curve's own ends: every disc of the piece is grown by
                // the image of that offset.
                let offset = seg
                    .a
                    .distance(seg.curve.eval(t0))
                    .max(seg.b.distance(seg.curve.eval(t1)));
                if !offset.is_finite() {
                    return None;
                }
                // The piece cut in halves until each stretch's disc is at
                // most `largest`; the stretches in the curve's order.
                let mut stretches: Vec<(f64, f64)> = Vec::new();
                let mut stack = vec![(t0, t1)];
                while let Some((a, b)) = stack.pop() {
                    let start = if a <= t0 { seg.a } else { seg.curve.eval(a) };
                    // (A stretch too long to be bounded at all, a whole
                    // circle round a cylinder, is halved as one too wide.)
                    let reach = self.drawn_reach(start, speed * (b - a) + 2.0 * offset);
                    if reach.is_some_and(|radius| radius <= largest) {
                        stretches.push((a, b));
                        if stretches.len() + discs.len() > MOST {
                            return None;
                        }
                        continue;
                    }
                    let mid = 0.5 * (a + b);
                    if !(mid > a && mid < b) || stack.len() + stretches.len() + discs.len() > MOST {
                        return None;
                    }
                    stack.push((mid, b));
                    stack.push((a, mid));
                }
                let mut points = Vec::with_capacity(stretches.len() + 1);
                for &(a, b) in &stretches {
                    let start = if a <= t0 { seg.a } else { seg.curve.eval(a) };
                    let image = self.drawn_image(start)?;
                    let radius = self.drawn_reach(start, speed * (b - a) + 2.0 * offset)?;
                    discs.push((image.0, image.1, radius));
                    points.push(image);
                }
                points.push(self.drawn_image(seg.b)?);
                if seg.reversed {
                    points.reverse();
                }
                // (Pieces meet at their vertices; where the next one
                // starts elsewhere, the edge across is held in a disc
                // too.)
                if let (Some(&last), Some(&next)) = (polygon.last(), points.first()) {
                    gap(&mut discs, last, next);
                }
                polygon.extend(points);
            }
            if let (Some(&first), Some(&last)) = (polygon.first(), polygon.last()) {
                gap(&mut discs, last, first);
                polygon.push(first);
            }
            polygons.push(polygon);
        }
        // The grid over every disc, grown by the margin.
        let grow = largest + 2.0 * margin;
        let origin = (lo.0 - grow, lo.1 - grow);
        let side = (extent + 2.0 * grow) / CELLS as f64;
        if !(side.is_finite() && side > 0.0) {
            return None;
        }
        let mut cells = vec![Some(None); CELLS * CELLS];
        for &(x, y, r) in &discs {
            let reach = r + margin;
            let cell = |c: f64| ((c / side).floor().max(0.0) as usize).min(CELLS - 1);
            let (i0, i1) = (cell(x - reach - origin.0), cell(x + reach - origin.0));
            let (j0, j1) = (cell(y - reach - origin.1), cell(y + reach - origin.1));
            for i in i0..=i1 {
                for j in j0..=j1 {
                    // The disc reaches the cell where the cell's nearest
                    // point to its centre is within its reach.
                    let (cx0, cy0) = (origin.0 + i as f64 * side, origin.1 + j as f64 * side);
                    let dx = (cx0 - x).max(x - (cx0 + side)).max(0.0);
                    let dy = (cy0 - y).max(y - (cy0 + side)).max(0.0);
                    if dx * dx + dy * dy <= reach * reach * (1.0 + 1e-9)
                        && let Some(c) = cells.get_mut(i * CELLS + j)
                    {
                        *c = None;
                    }
                }
            }
        }
        Some(Drawn {
            polygons,
            discs,
            margin,
            origin,
            side,
            cells,
            hint: None,
            chart: None,
        })
    }

    /// The chart of the freeform surface of `tree` itself, in its own
    /// parameters ([`Chart::new`] draws a freeform surface evened, for
    /// the fewest steps along its loops): a chart of the same point set,
    /// so the loops wind about every point as many times in it as in the
    /// face's own chart. The face's samples come with their parameters on
    /// that surface, so their images are worked out from those, with no
    /// point found on the surface ([`Drawn::image`]). `None` where the
    /// surface's chart cannot be made.
    fn of_own_parameters(tree: &Arc<PatchTree>, loops: &[Vec<Seg>]) -> Option<Chart> {
        match tree.closure() {
            None => Some(Chart::Patch {
                tree: Arc::clone(tree),
                speed: tree.chart_speed().ok()?,
                around_u: true,
                layout: Layout::Open,
            }),
            Some(closure) => Chart::closed_patch(tree, &closure.ok()?, loops).ok(),
        }
    }

    /// The loops drawn in the chart of the freeform surface of `tree` in
    /// its own parameters ([`Chart::of_own_parameters`]), for points that
    /// come with those parameters; `None` where that chart cannot be made
    /// or drawn.
    pub(in crate::boolean) fn draw_in_own_parameters(
        tree: &Arc<PatchTree>,
        loops: &[Vec<Seg>],
    ) -> Option<Drawn> {
        let chart = Chart::of_own_parameters(tree, loops)?;
        let mut drawn = chart.draw(loops)?;
        drawn.chart = Some(chart);
        Some(drawn)
    }

    /// The chart's coordinates of the point of a freeform surface at
    /// `(u, v)` of its chart's surface: what [`Chart::drawn_image`] gives
    /// the point found there, worked out the same way.
    fn image_at(&self, u: f64, v: f64) -> Option<(f64, f64)> {
        let Chart::Patch {
            tree,
            around_u,
            layout,
            ..
        } = self
        else {
            return None;
        };
        let (x, y) = match layout {
            Layout::Open => tree.chart(u, v),
            Layout::Annulus | Layout::Disc { .. } => {
                let (s, t) = tree.shares(*around_u, u, v);
                let (s, reach) = match layout {
                    Layout::Annulus => (s, 1.0 + t),
                    Layout::Disc { high, order } => {
                        (s, (if *high { 1.0 - t } else { t }).ppowi(*order))
                    }
                    _ => return None,
                };
                let (sin, cos) = (TAU * s).psin_cos();
                (reach * cos, reach * sin)
            }
            _ => return None,
        };
        (x.is_finite() && y.is_finite()).then_some((x, y))
    }
}

/// A disc about `from` that holds the edge from it to `to`, where they are
/// not the same point.
fn gap(discs: &mut Vec<(f64, f64, f64)>, from: (f64, f64), to: (f64, f64)) {
    if from != to {
        discs.push((from.0, from.1, (to.0 - from.0).phypot(to.1 - from.1)));
    }
}

impl Drawn {
    /// The image of `p`, a point of the face's surface, as
    /// [`Chart::drawn_image`] gives it in the chart the loops are drawn in
    /// (`chart`, or the surface's own, [`Chart::draw_in_own_parameters`]).
    /// Drawn in the surface's own parameters and given `params`, `p`'s
    /// parameters on it, worked out from them: the image of the point
    /// there, to the rounding of finding it. Otherwise, on a freeform
    /// surface, found by a
    /// walk onto the chart's surface from the parameters of the point
    /// asked before it (`Surface::project_from`, a few steps where the
    /// points come one beside the other, as a face's samples do), where
    /// the walk lands on `p` itself, within [`WALKED`] of the surface's
    /// size: that is `p`'s own place on the surface (a face's surface
    /// does not come back that near itself), its image the image of the
    /// nearest point a search from scratch finds, to the rounding of the
    /// two (far below the [`MARGIN`] every answer is read with). Where the
    /// walk does not land, the search from scratch, as there.
    pub(in crate::boolean) fn image(
        &mut self,
        chart: &Chart,
        p: Vec3,
        params: Option<(f64, f64)>,
    ) -> Option<(f64, f64)> {
        // Drawn in the surface's own parameters, a point that comes with
        // them is drawn from them.
        if let (Some(own), Some((u, v))) = (&self.chart, params) {
            return own.image_at(u, v);
        }
        let own = self.chart.clone();
        let chart = own.as_ref().unwrap_or(chart);
        let Chart::Patch {
            tree,
            layout: Layout::Open | Layout::Annulus | Layout::Disc { .. },
            ..
        } = chart
        else {
            return chart.drawn_image(p);
        };
        if let Some(start) = self.hint
            && let Ok(((u, v), (q, _, _))) = tree.surface().project_from_with_derivatives(p, start)
            && q.distance(p) <= WALKED * tree.size()
        {
            self.hint = Some((u, v));
            return chart.image_at(u, v);
        }
        let near = tree.nearest(p)?;
        self.hint = Some((near.u, near.v));
        chart.image_at(near.u, near.v)
    }

    /// How many times the loops go around the point whose image is `at`,
    /// counter-clockwise, as [`Chart::winding`] counts them; `None` where
    /// the point is in a stretch's disc (asked the long way).
    pub(in crate::boolean) fn winding(&mut self, at: (f64, f64)) -> Option<i32> {
        if !(at.0.is_finite() && at.1.is_finite()) {
            return None;
        }
        let (fx, fy) = (
            (at.0 - self.origin.0) / self.side,
            (at.1 - self.origin.1) / self.side,
        );
        if !(fx >= 0.0 && fy >= 0.0 && fx < CELLS as f64 && fy < CELLS as f64) {
            // Beyond the grid, which holds every disc: outside every
            // polygon's box.
            return self.counted(at);
        }
        let index = (fx as usize) * CELLS + fy as usize;
        match self.cells.get(index).copied() {
            Some(Some(Some(winding))) => Some(winding),
            Some(Some(None)) => {
                // No stretch's image crosses the cell: the winding about
                // its centre is the winding about every point of it.
                let centre = (
                    self.origin.0 + ((fx as usize) as f64 + 0.5) * self.side,
                    self.origin.1 + ((fy as usize) as f64 + 0.5) * self.side,
                );
                let winding = self.counted(centre)?;
                if let Some(cell) = self.cells.get_mut(index) {
                    *cell = Some(Some(winding));
                }
                Some(winding)
            }
            _ => self.counted(at),
        }
    }

    /// The polygons' winding about `at` by their crossings of the ray
    /// from it along +x; `None` where `at` is in a disc.
    fn counted(&self, at: (f64, f64)) -> Option<i32> {
        for &(x, y, r) in &self.discs {
            let (dx, dy) = (at.0 - x, at.1 - y);
            let reach = r + self.margin;
            if dx * dx + dy * dy <= reach * reach {
                return None;
            }
        }
        let mut winding = 0_i32;
        for polygon in &self.polygons {
            for pair in polygon.windows(2) {
                let [a, b] = *pair else { continue };
                let left = (b.0 - a.0) * (at.1 - a.1) - (at.0 - a.0) * (b.1 - a.1);
                if a.1 <= at.1 {
                    if b.1 > at.1 && left > 0.0 {
                        winding = winding.saturating_add(1);
                    }
                } else if b.1 <= at.1 && left < 0.0 {
                    winding = winding.saturating_sub(1);
                }
            }
        }
        Some(winding)
    }
}

/// What the drawing is made of, for the oracle in `outline_drawn_review.rs`
/// (the fifth review of the band's mend).
#[cfg(test)]
impl Drawn {
    #[allow(clippy::type_complexity)]
    pub(in crate::boolean) fn review_parts(
        &self,
    ) -> (&[(f64, f64, f64)], f64, (f64, f64), f64, Option<&Chart>) {
        (
            &self.discs,
            self.margin,
            self.origin,
            self.side,
            self.chart.as_ref(),
        )
    }
}

/// The drawn loops give the winding [`Chart::winding`] gives about every
/// point they answer for, and answer for most points: a plane with a disc
/// cut by a square hole and a round one (lines and circles), and a
/// cylinder between two circles round it, at 1e-3, 1 and 1e3, in a turned
/// frame.
#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::expect_used)]

    use super::super::About;
    use super::*;
    use craft3d_geom::{Circle, Curve3, Line};
    use craft3d_math::Frame;

    /// A piece of a loop: `curve` from `t0` to `t1`, run against it when
    /// `reversed`.
    fn seg(curve: Curve3, (t0, t1): (f64, f64), reversed: bool) -> Seg {
        Seg {
            a: curve.eval(t0),
            b: curve.eval(t1),
            curve,
            range: (t0, t1),
            reversed,
        }
    }

    /// The straight piece from `a` to `b`.
    fn straight(a: Vec3, b: Vec3) -> Seg {
        let line = Line::new(a, b - a).unwrap();
        seg(Curve3::Line(line), (0.0, a.distance(b)), false)
    }

    /// How many points `drawn` answered, each checked against the
    /// winding the long way.
    fn compared(chart: &Chart, loops: &[Vec<Seg>], points: &[Vec3]) -> usize {
        let mut drawn = chart.draw(loops).expect("drawn");
        let mut answered = 0;
        for &p in points {
            let Some(at) = drawn.image(chart, p, None) else {
                continue;
            };
            if let Some(winding) = drawn.winding(at) {
                let long = chart.winding(loops.iter().map(Vec::as_slice), About::Point(p));
                assert_eq!(Ok(winding), long, "at {p:?}");
                answered += 1;
            }
        }
        answered
    }

    fn turned_frame(k: f64) -> Frame {
        Frame::new(
            Vec3::new(1.0, -2.0, 0.5) * k,
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(3.0, -1.0, 0.2),
        )
        .unwrap()
    }

    #[test]
    fn a_plane_with_holes_is_wound_as_the_long_way_winds() {
        for k in [1e-3, 1.0, 1e3] {
            for frame in [Frame::WORLD, turned_frame(k)] {
                let at = |x: f64, y: f64| frame.point(x * k, y * k, 0.0);
                let rim = Circle::new(frame, 10.0 * k).unwrap();
                let hole = Circle::new(frame.at(at(-4.0, -4.0)).unwrap(), k).unwrap();
                let corners = [at(1.0, -2.0), at(1.0, 2.0), at(5.0, 2.0), at(5.0, -2.0)];
                let square: Vec<Seg> = (0..4)
                    .map(|i| straight(corners[i], corners[(i + 1) % 4]))
                    .collect();
                let loops = vec![
                    vec![seg(Curve3::Circle(rim), (0.0, TAU), false)],
                    square,
                    vec![seg(Curve3::Circle(hole), (0.0, TAU), true)],
                ];
                let chart = Chart::Plane(frame);
                let points: Vec<Vec3> = (0..65)
                    .flat_map(|i| {
                        (0..65).map(move |j| {
                            (-12.0 + 0.37 * f64::from(i), -12.0 + 0.37 * f64::from(j))
                        })
                    })
                    .map(|(x, y)| at(x, y))
                    .collect();
                let answered = compared(&chart, &loops, &points);
                assert!(
                    answered * 10 >= points.len() * 9,
                    "{answered} of {}",
                    points.len()
                );
            }
        }
    }

    #[test]
    fn a_cylinder_between_two_circles_is_wound_as_the_long_way_winds() {
        for k in [1e-3, 1.0, 1e3] {
            for frame in [Frame::WORLD, turned_frame(k)] {
                let radius = 5.0 * k;
                let circle = |z: f64| {
                    let centre = frame.point(0.0, 0.0, z * k);
                    Curve3::Circle(Circle::new(frame.at(centre).unwrap(), radius).unwrap())
                };
                let loops = vec![
                    vec![seg(circle(-1.0), (0.0, TAU), false)],
                    vec![seg(circle(3.0), (0.0, TAU), true)],
                ];
                let chart = Chart::Cylinder { frame, radius };
                let points: Vec<Vec3> = (0..41)
                    .flat_map(|i| {
                        (0..48).map(move |j| (-2.0 + 0.15 * f64::from(i), 0.13 * f64::from(j)))
                    })
                    .map(|(z, angle)| {
                        let (sin, cos) = angle.psin_cos();
                        frame.point(radius * cos, radius * sin, z * k)
                    })
                    .collect();
                let answered = compared(&chart, &loops, &points);
                assert!(
                    answered * 10 >= points.len() * 9,
                    "{answered} of {}",
                    points.len()
                );
            }
        }
    }
}
