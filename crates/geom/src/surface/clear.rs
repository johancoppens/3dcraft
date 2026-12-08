//! Whether a point keeps clear of a freeform surface: a proof that no
//! point of the surface lies within a distance of it
//! ([`Surface::clear_of`]), for a reader that would otherwise search the
//! whole surface for a point nearer than the one it has (the measure of a
//! face, 2026-12-07: `docs/design/topology.md` › *The measure's foot*;
//! `docs/design/geometry.md` › *A point clear of a surface*).
//!
//! **Why it holds.** A rational Bézier patch with positive weights lies in
//! the convex hull of its control points: each of its points is their
//! combination with the weights `Bᵢ wᵢ / Σ Bⱼ wⱼ`, none negative and
//! summing to one. So for every unit vector `n` every point `x` of the
//! patch has `(x − p)·n ≥ minᵢ (Pᵢ − p)·n`, and `|x − p|` is at least
//! that (a slab); and every point lies in each ball that holds all the
//! control points. A NURBS surface over its domain is the union of its
//! Bézier spans ([`crate::NurbsSurface::bezier_spans_shared`], by knot
//! insertion), and a span is the union of the four quarters de
//! Casteljau's algorithm splits it into, each again a patch with positive
//! weights (a Bézier surface is one span).
//!
//! **How.** The spans are kept in a tree of balls (each span the ball
//! about its control points' box, each pair the ball that holds its two),
//! made once per surface. From the root, a ball farther from `p` than the
//! distance asked for is let go, and otherwise its two halves are looked
//! at; a span whose ball comes nearer is bounded by two slabs, along the
//! direction from `p` to the point the reader expects the nearest point
//! near (`toward`: the projection's point) and along the direction from
//! `p` to the middle of the patch's control points; a patch whose slabs
//! come nearer is split into its four quarters, and each bounded so, down
//! to [`CLEAR_DEPTH`] splits. A corner of a patch is a point of the
//! surface: one nearer than the distance ends the proof at once (there is
//! a nearer point). The proof stops, unproven, past [`CLEAR_MOST_WORK`].
//!
//! **Rounding.** The spans, their quarters, the balls and the slabs are
//! computed in floating point, and so is any point of the surface a
//! reader evaluates: each within some units in the last place of the
//! coordinates' size (times the spread of the weights, where a point is a
//! quotient by them) of the exact, for steps that are convex combinations
//! (knot insertion, de Casteljau's and de Boor's algorithms), a few
//! hundred of them at most. The proof asks every bound to clear the
//! distance plus [`CLEAR_ROUNDING`] `× (max w / min w) × (|p| + the
//! largest control point's distance from the origin)`, over a million
//! times that rounding, so that every point of the surface a reader
//! evaluates lies at least the distance asked for from `p`, computed.

// `!(x >= y)` is deliberate: unlike `x < y` it is also true for NaN.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use super::Surface;
use crate::{BezierPatch, BezierSpan, NurbsSurface, RationalBezierPatch};
use craft3d_math::{Bbox3, Vec3};
use std::sync::Arc;

/// Most Bézier spans of a surface the proof keeps a tree of
/// ([`Surface::clear_of`]); past it, nothing is proven.
pub const CLEAR_MOST_SPANS: usize = 1 << 14;
/// Most work of one proof ([`Surface::clear_of`]): a ball or a patch
/// looked at counts one, and a patch split into its quarters four more.
pub const CLEAR_MOST_WORK: u64 = 1 << 11;
/// Most splits of a span into quarters, one inside another
/// ([`Surface::clear_of`]).
pub const CLEAR_DEPTH: u32 = 24;
/// The share of the coordinates' size, times the spread of the weights,
/// the proof counts as the rounding of what it and the reader compute
/// (see the module documentation).
pub const CLEAR_ROUNDING: f64 = 1e-10;

/// What [`Surface::clear_of`] found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Clear {
    /// Whether every point of the surface over its domain is proven to lie
    /// at least the distance asked for from the point, as a reader
    /// evaluates it. `false` says nothing: not proven.
    pub proven: bool,
    /// The work it took, counted as [`CLEAR_MOST_WORK`] counts it: at most
    /// that and one split more.
    pub work: u64,
}

/// The tree of a surface's spans the proof walks: kept with a NURBS
/// surface once made ([`super::FootCache`]).
pub(crate) struct ClearTree {
    spans: Arc<Vec<BezierSpan>>,
    nodes: Vec<Node>,
    root: usize,
    /// [`CLEAR_ROUNDING`] times the spread of the weights.
    rounding: f64,
    /// The largest distance of a control point from the origin.
    size: f64,
}

/// A ball of the tree: about a span's control points, or holding the
/// balls of its two halves.
struct Node {
    centre: Vec3,
    radius: f64,
    kind: Kind,
}

enum Kind {
    /// The span at this index of [`ClearTree::spans`].
    Span(usize),
    /// The nodes of its two halves.
    Pair(usize, usize),
}

impl Surface {
    /// Whether every point of the surface over its domain lies at least
    /// `distance` from `p`, proven (see the module documentation): `toward`
    /// is a point of the surface near which the nearest points are
    /// expected (the projection's point of `p`), a direction the patches
    /// are bounded along.
    ///
    /// **What comes back.** `proven` true only where every point of the
    /// surface a reader evaluates within its domain lies at least
    /// `distance` from `p`, computed (rounding counted: see
    /// [`CLEAR_ROUNDING`]); false where a point of the surface was found
    /// nearer, where the bounds could not tell within [`CLEAR_DEPTH`]
    /// splits or [`CLEAR_MOST_WORK`], and for what it does not answer: a
    /// point or a distance that is not a number or not finite, an analytic
    /// surface, a NURBS surface of more than [`CLEAR_MOST_SPANS`] spans or
    /// whose spans could not be made. A `distance` of zero or less is
    /// proven at once (no distance is less), with no work.
    ///
    /// **Work.** At most [`CLEAR_MOST_WORK`] and a split more, as `work`
    /// counts it; the splits are charged as every split of a patch is
    /// ([`crate::allowance`]). The tree is made once per NURBS surface
    /// (uncounted: kept with the surface and its clones) and holds two
    /// balls a span at most; a Bézier patch's tree of one is made each
    /// time.
    ///
    /// **Determinism.** A function of the surface, the point, the distance
    /// and `toward` alone: the tree made in a fixed order (ties by index),
    /// walked in one, no trigonometry.
    pub fn clear_of(&self, p: Vec3, distance: f64, toward: Vec3) -> Clear {
        let unproven = Clear {
            proven: false,
            work: 0,
        };
        if !p.is_finite() || distance.is_nan() {
            return unproven;
        }
        if distance <= 0.0 {
            return Clear {
                proven: true,
                work: 0,
            };
        }
        if !distance.is_finite() {
            return unproven;
        }
        let tree = match self {
            Surface::Nurbs(s) => s.foot.0.clear.get_or_init(|| nurbs_tree(s)).clone(),
            Surface::Bezier(b) => bezier_tree(b),
            _ => None,
        };
        match tree {
            Some(tree) => tree.clear_of(p, distance, toward),
            None => unproven,
        }
    }
}

/// The tree of a NURBS surface's spans, made uncounted (it is kept with
/// the surface, so whether it is made here depends on what was done with
/// the surface before).
fn nurbs_tree(s: &NurbsSurface) -> Option<Arc<ClearTree>> {
    crate::allowance::uncounted(|| {
        let spans = s.bezier_spans_shared().ok()?;
        let size = largest(s.control_points().iter().copied())?;
        let (low, high) = s
            .weights()
            .iter()
            .fold((f64::INFINITY, 0.0_f64), |(low, high), &w| {
                (low.min(w), high.max(w))
            });
        tree_of(spans, size, high / low).map(Arc::new)
    })
}

/// The tree of a Bézier patch: its one span.
fn bezier_tree(b: &BezierPatch) -> Option<Arc<ClearTree>> {
    let patch = RationalBezierPatch::from_bezier(b);
    let size = largest(patch.points())?;
    let spans = Arc::new(vec![BezierSpan {
        u: (0.0, 1.0),
        v: (0.0, 1.0),
        patch,
    }]);
    tree_of(spans, size, 1.0).map(Arc::new)
}

/// The largest distance of `points` from the origin; `None` where one is
/// not finite or there are none.
fn largest(points: impl Iterator<Item = Vec3>) -> Option<f64> {
    let mut size: Option<f64> = None;
    for q in points {
        let d = q.length();
        if !d.is_finite() {
            return None;
        }
        size = Some(size.map_or(d, |s| s.max(d)));
    }
    size
}

/// The tree of `spans`: `None` for none, for more than
/// [`CLEAR_MOST_SPANS`], or where a number is not one (a spread of the
/// weights that is not at least one and finite included).
fn tree_of(spans: Arc<Vec<BezierSpan>>, size: f64, spread: f64) -> Option<ClearTree> {
    if spans.is_empty()
        || spans.len() > CLEAR_MOST_SPANS
        || !size.is_finite()
        || !spread.is_finite()
        || !(spread >= 1.0)
    {
        return None;
    }
    let mut nodes = Vec::with_capacity(spans.len().saturating_mul(2));
    let mut items = Vec::with_capacity(spans.len());
    for (index, span) in spans.iter().enumerate() {
        let (centre, radius) = ball_of(&span.patch)?;
        items.push((centre, nodes.len()));
        nodes.push(Node {
            centre,
            radius,
            kind: Kind::Span(index),
        });
    }
    let root = pair_up(&mut nodes, &mut items, 0)?;
    Some(ClearTree {
        spans,
        nodes,
        root,
        rounding: CLEAR_ROUNDING * spread,
        size,
    })
}

/// The ball about the box of `patch`'s control points that holds them
/// all; `None` where one is not finite.
fn ball_of(patch: &RationalBezierPatch) -> Option<(Vec3, f64)> {
    let mut bbox = Bbox3::EMPTY;
    for q in patch.points() {
        if !q.is_finite() {
            return None;
        }
        bbox.add(q);
    }
    let centre = bbox.center()?;
    let radius = patch
        .points()
        .map(|q| q.distance(centre))
        .fold(0.0_f64, f64::max);
    radius.is_finite().then_some((centre, radius))
}

/// The nodes `items` name (each with its ball's centre), paired up into a
/// tree by halving them along the longest side of their centres' box:
/// the root's index. Halving, the depth is at most the number of items'
/// binary digits; `depth` past 64 is refused all the same.
fn pair_up(nodes: &mut Vec<Node>, items: &mut [(Vec3, usize)], depth: u32) -> Option<usize> {
    if depth > 64 {
        return None;
    }
    if let [(_, only)] = items {
        return Some(*only);
    }
    if items.is_empty() {
        return None;
    }
    let (low, high) = Bbox3::from_points(items.iter().map(|(centre, _)| *centre)).corners()?;
    let side = high - low;
    let along = |c: &Vec3| {
        if side.x >= side.y && side.x >= side.z {
            c.x
        } else if side.y >= side.z {
            c.y
        } else {
            c.z
        }
    };
    let half = items.len() / 2;
    items.select_nth_unstable_by(half, |a, b| {
        along(&a.0).total_cmp(&along(&b.0)).then(a.1.cmp(&b.1))
    });
    let (left, right) = items.split_at_mut(half);
    let a = pair_up(nodes, left, depth.saturating_add(1))?;
    let b = pair_up(nodes, right, depth.saturating_add(1))?;
    let (Some(first), Some(second)) = (nodes.get(a), nodes.get(b)) else {
        return None;
    };
    let (centre, radius) = holding((first.centre, first.radius), (second.centre, second.radius));
    nodes.push(Node {
        centre,
        radius,
        kind: Kind::Pair(a, b),
    });
    nodes.len().checked_sub(1)
}

/// The ball that holds the balls `(a, ra)` and `(b, rb)`: the larger
/// where it holds the other, else the least that holds both (grown by
/// eight units in the last place of its radius).
fn holding((a, ra): (Vec3, f64), (b, rb): (Vec3, f64)) -> (Vec3, f64) {
    let d = a.distance(b);
    if d + rb <= ra {
        return (a, ra);
    }
    if d + ra <= rb {
        return (b, rb);
    }
    // Here `d > |ra − rb| ≥ 0`.
    let radius = 0.5 * (d + ra + rb);
    let centre = a + (b - a) * ((radius - ra) / d);
    (centre, radius * (1.0 + 8.0 * f64::EPSILON))
}

impl ClearTree {
    /// [`Surface::clear_of`] over this tree, `distance` positive and
    /// finite.
    fn clear_of(&self, p: Vec3, distance: f64, toward: Vec3) -> Clear {
        let mut work = 0_u64;
        let need = distance + self.rounding * (self.size + p.length());
        if !need.is_finite() {
            return Clear {
                proven: false,
                work,
            };
        }
        let along = (toward - p).normalized();
        // How far from `p` a node's ball is (not a number reads as near).
        let gap = |index: usize| {
            self.nodes.get(index).map_or(f64::NEG_INFINITY, |node| {
                (p - node.centre).length() - node.radius
            })
        };
        let mut stack = vec![self.root];
        while let Some(index) = stack.pop() {
            work = work.saturating_add(1);
            let Some(node) = self.nodes.get(index) else {
                return Clear {
                    proven: false,
                    work,
                };
            };
            if work > CLEAR_MOST_WORK {
                return Clear {
                    proven: false,
                    work,
                };
            }
            if gap(index) >= need {
                continue;
            }
            match node.kind {
                Kind::Pair(a, b) => {
                    // The nearer looked at first: a nearer point of the
                    // surface ends the proof the sooner.
                    if gap(a) <= gap(b) {
                        stack.push(b);
                        stack.push(a);
                    } else {
                        stack.push(a);
                        stack.push(b);
                    }
                }
                Kind::Span(span) => {
                    let Some(span) = self.spans.get(span) else {
                        return Clear {
                            proven: false,
                            work,
                        };
                    };
                    if !patch_clear(&span.patch, (p, need, along), &mut work) {
                        return Clear {
                            proven: false,
                            work,
                        };
                    }
                }
            }
        }
        Clear { proven: true, work }
    }
}

/// Whether every point of `patch` lies at least `need` from `p`, proven by
/// its slabs along `along` and towards its control points' middle, split
/// into quarters while they do not tell (see the module documentation);
/// `work` counted on.
fn patch_clear(
    patch: &RationalBezierPatch,
    (p, need, along): (Vec3, f64, Option<Vec3>),
    work: &mut u64,
) -> bool {
    let mut stack: Vec<(RationalBezierPatch, u32)> = vec![(patch.clone(), 0)];
    while let Some((patch, depth)) = stack.pop() {
        *work = work.saturating_add(1);
        if *work > CLEAR_MOST_WORK {
            return false;
        }
        // A corner of a patch is a point of the surface: one nearer than
        // asked ends the proof (not a number reads as near).
        let (du, dv) = patch.degrees();
        let width = dv.saturating_add(1);
        let corners = [
            0,
            dv,
            du.saturating_mul(width),
            du.saturating_mul(width).saturating_add(dv),
        ];
        for index in corners {
            let Some(corner) = patch.control_point(index) else {
                return false;
            };
            if !(p.distance(corner) >= need) {
                return false;
            }
        }
        let middle = Bbox3::from_points(patch.points())
            .center()
            .and_then(|middle| (middle - p).normalized());
        let bound = slab(&patch, p, along).max(slab(&patch, p, middle));
        if bound >= need {
            continue;
        }
        if depth >= CLEAR_DEPTH {
            return false;
        }
        *work = work.saturating_add(4);
        let (left, right) = patch.split_u(0.5);
        let (a, b) = left.split_v(0.5);
        let (c, d) = right.split_v(0.5);
        let next = depth.saturating_add(1);
        for quarter in [d, c, b, a] {
            stack.push((quarter, next));
        }
    }
    true
}

/// The least of `(Pᵢ − p)·n` over `patch`'s control points: no point of
/// the patch is nearer to `p` than that, `n` a unit vector. Minus
/// infinity without a direction, without points, or where a number is
/// not one.
fn slab(patch: &RationalBezierPatch, p: Vec3, along: Option<Vec3>) -> f64 {
    let Some(n) = along else {
        return f64::NEG_INFINITY;
    };
    let mut least: Option<f64> = None;
    for q in patch.points() {
        let d = (q - p).dot(n);
        if d.is_nan() {
            return f64::NEG_INFINITY;
        }
        least = Some(least.map_or(d, |l| l.min(d)));
    }
    least.unwrap_or(f64::NEG_INFINITY)
}
