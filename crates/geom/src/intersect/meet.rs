//! `meet_surfaces`: the intersection of any two surfaces inside a box.

// `!(x > 0.0)` is deliberate throughout: unlike `x <= 0.0` it is also true
// for NaN.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use super::clip;
use super::exact::{self, Closed};
use super::field::{Chart, Field, far_ball};
use super::march::Marcher;
use crate::{Curve3, GeomError, Surface};
use craft3d_math::{Bbox3, Frame, Tolerance, Vec3};
use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicU64, Ordering as AtomicOrdering};
use std::sync::{Arc, Mutex, PoisonError};

/// One curve along which two surfaces meet.
#[derive(Clone, Debug, PartialEq)]
pub struct MeetingCurve {
    pub curve: Curve3,
    /// The part of `curve` that is meant: `(t0, t1)` with `t0 < t1`; for a
    /// closed curve one full period. On a circle or ellipse `t1` may exceed
    /// `2π` (a piece across the angle 0).
    pub range: (f64, f64),
    pub closed: bool,
    /// True when the surfaces touch along it without crossing (a cylinder
    /// lying on a plane).
    pub tangent: bool,
    /// True when `curve` is the exact intersection (line, circle, ellipse,
    /// exact rational NURBS conic); false when it is an approximation, and
    /// then `deviation` bounds its distance to both surfaces.
    pub exact: bool,
    pub deviation: f64,
}

/// The curves and points in which two surfaces meet.
///
/// Curves do not cross each other except at their ends: where two branches
/// of the intersection cross (the surfaces are tangent there), every arm is
/// a curve of its own that ends on the crossing point.
#[derive(Clone, Debug, PartialEq)]
pub struct Meeting {
    /// In a deterministic order.
    pub curves: Vec<MeetingCurve>,
    /// Isolated points where the surfaces touch (a sphere resting on a
    /// plane) and no curve passes.
    pub points: Vec<Vec3>,
}

/// How two surfaces meet inside a box.
#[derive(Clone, Debug, PartialEq)]
pub enum SurfaceMeeting {
    /// They do not come within the linear tolerance of each other there.
    None,
    /// They are the same surface. `same_normal` says whether their normals
    /// agree where they coincide.
    Coincident {
        same_normal: bool,
    },
    Meets(Meeting),
}

fn rank(s: &Surface) -> u8 {
    match s {
        Surface::Plane(_) => 0,
        Surface::Cylinder(_) => 1,
        Surface::Cone(_) => 2,
        Surface::Sphere(_) => 3,
        Surface::Torus(_) => 4,
        Surface::Bezier(_) => 5,
        Surface::Nurbs(_) => 6,
    }
}

/// The numbers that define a surface, for a total order on surfaces.
fn key(s: &Surface) -> Vec<f64> {
    fn vec(out: &mut Vec<f64>, v: Vec3) {
        out.extend([v.x, v.y, v.z]);
    }
    fn frame(out: &mut Vec<f64>, f: &Frame) {
        for v in [f.origin(), f.x(), f.y(), f.z()] {
            vec(out, v);
        }
    }
    let mut out = Vec::new();
    match s {
        Surface::Plane(p) => frame(&mut out, p.frame()),
        Surface::Cylinder(c) => {
            frame(&mut out, c.frame());
            out.push(c.radius());
        }
        Surface::Cone(c) => {
            frame(&mut out, c.frame());
            out.extend([c.radius(), c.half_angle()]);
        }
        Surface::Sphere(sp) => {
            frame(&mut out, sp.frame());
            out.push(sp.radius());
        }
        Surface::Torus(t) => {
            frame(&mut out, t.frame());
            out.extend([t.radii().0, t.radii().1]);
        }
        Surface::Bezier(b) => {
            out.extend([b.degree_u() as f64, b.degree_v() as f64]);
            for p in b.control_points() {
                vec(&mut out, *p);
            }
        }
        Surface::Nurbs(n) => {
            out.extend([n.degrees().0 as f64, n.degrees().1 as f64]);
            out.extend(n.knots_u());
            out.extend(n.knots_v());
            for p in n.control_points() {
                vec(&mut out, *p);
            }
            out.extend(n.weights());
        }
    }
    out
}

/// The two surfaces in an order that does not depend on the order they were
/// given in, so that `meet(a, b)` and `meet(b, a)` are the same computation.
fn ordered<'a>(a: &'a Surface, b: &'a Surface) -> (&'a Surface, &'a Surface) {
    let order = rank(a).cmp(&rank(b)).then_with(|| {
        let (ka, kb) = (key(a), key(b));
        ka.iter()
            .zip(&kb)
            .map(|(x, y)| x.total_cmp(y))
            .find(|o| *o != Ordering::Equal)
            .unwrap_or_else(|| ka.len().cmp(&kb.len()))
    });
    if order == Ordering::Greater {
        (b, a)
    } else {
        (a, b)
    }
}

fn check(within: &Bbox3, tol: &Tolerance) -> Result<(), GeomError> {
    if !(tol.linear.is_finite() && tol.linear > 0.0 && tol.angular.is_finite() && tol.angular > 0.0)
    {
        return Err(GeomError::InvalidParameter(
            "a tolerance must be positive and finite",
        ));
    }
    match within.corners() {
        Some((lo, hi)) if lo.is_finite() && hi.is_finite() => Ok(()),
        _ => Err(GeomError::InvalidParameter(
            "the box to intersect in is empty or not finite",
        )),
    }
}

fn finish(closed: Closed, within: &Bbox3, tol: &Tolerance) -> Result<SurfaceMeeting, GeomError> {
    Ok(match closed {
        Closed::None => SurfaceMeeting::None,
        Closed::Coincident { same_normal } => SurfaceMeeting::Coincident { same_normal },
        Closed::Meets { curves, points } => {
            let mut clipped = Vec::new();
            for curve in &curves {
                clipped.extend(clip::clip(curve, within, tol)?);
            }
            let points: Vec<Vec3> = points
                .into_iter()
                .filter(|p| within.contains(*p, tol.linear))
                .collect();
            if clipped.is_empty() && points.is_empty() {
                SurfaceMeeting::None
            } else {
                SurfaceMeeting::Meets(Meeting {
                    curves: clipped,
                    points,
                })
            }
        }
    })
}

/// Which of two surfaces is walked in its parameters: freeform surfaces
/// first (the other is then a distance in closed form), then the kinds
/// whose parametrisation has no pole or apex.
///
/// Last of all a freeform surface with a pole at a corner of its
/// parameters (two adjacent borders one point): there both its
/// parameters stall, and the distance to a surface through the pole
/// vanishes to second order at the corner (as `s t`), a saddle of the
/// walked function just outside the chart, around which no cell is
/// simple down to the floor. Measured against instead, it is a surface
/// like any other there.
fn chart_rank(s: &Surface) -> u8 {
    match s {
        Surface::Bezier(_) | Surface::Nurbs(_) => {
            let poles = crate::pole::poles(s);
            let corner = poles.iter().any(|a| a.across_v()) && poles.iter().any(|a| !a.across_v());
            if corner { 6 } else { 0 }
        }
        Surface::Plane(_) => 1,
        Surface::Cylinder(_) => 2,
        Surface::Torus(_) => 3,
        Surface::Sphere(_) => 4,
        Surface::Cone(_) => 5,
    }
}

std::thread_local! {
    /// Intersections marched again with `Marcher::bounded`, on this thread.
    static BOUNDED: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}

pub(super) fn bounded_marches() -> u64 {
    BOUNDED.with(std::cell::Cell::get)
}

std::thread_local! {
    /// The evaluations of the walked surface the marches of this thread
    /// took, all of them ([`numeric`]).
    static MARCHED: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
    /// The evaluations counted for the questions this thread asked
    /// ([`count_march`]).
    static ASKED: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
    /// This thread meets pairs ahead of the thread that will ask them
    /// ([`ahead_of_the_asker`]), so many times nested.
    static AHEAD: std::cell::Cell<u32> = const { std::cell::Cell::new(0) };
}

/// The evaluations counted for every numeric intersection asked in this
/// process ([`march_work`]).
static MARCH_EVALUATIONS: AtomicU64 = AtomicU64::new(0);

/// What the numeric intersections asked for so far took, in evaluations of
/// the walked surface (one per place the marcher looks at: a cell, a
/// corner, a try of a correction, a ring's sample), process-wide: the
/// count a performance test holds (docs/testing.md › *Performance tests*).
///
/// **Counted per question, not per march.** An intersection is marched
/// once and kept on the shelf with the evaluations it took; every question
/// counts them, whether it is marched now or found there. So the count is
/// a function of the questions asked alone: the same whatever was kept
/// before, and whoever marched it. A thread that meets pairs ahead of the
/// one that will ask them ([`ahead_of_the_asker`]) counts nothing: how
/// many pairs it gets to before the asker stops depends on the clock, and
/// the asker's own question counts each pair it reaches. Pairs with a
/// closed form are not marched and count nothing.
pub(super) fn march_work() -> u64 {
    MARCH_EVALUATIONS.load(AtomicOrdering::Relaxed)
}

/// [`march_work`] of the questions this thread asked.
#[cfg(test)]
fn asked_here() -> u64 {
    ASKED.try_with(std::cell::Cell::get).unwrap_or(0)
}

/// Runs `work` as a thread that meets pairs ahead of the thread that will
/// ask them: the intersections it makes are kept as any other, and are not
/// counted in [`march_work`] (see there).
pub(super) fn ahead_of_the_asker<R>(work: impl FnOnce() -> R) -> R {
    struct Back;
    impl Drop for Back {
        fn drop(&mut self) {
            let _ = AHEAD.try_with(|n| n.set(n.get().saturating_sub(1)));
        }
    }
    let _ = AHEAD.try_with(|n| n.set(n.get().saturating_add(1)));
    let _back = Back;
    work()
}

/// Counts a question answered by a march of `evaluations` evaluations.
fn count_march(evaluations: u64) {
    if AHEAD.try_with(std::cell::Cell::get).unwrap_or(0) > 0 {
        return;
    }
    MARCH_EVALUATIONS.fetch_add(evaluations, AtomicOrdering::Relaxed);
    let _ = ASKED.try_with(|n| n.set(n.get().saturating_add(evaluations)));
}

/// How many times at most a pair is marched again with more crossing
/// points marched through (`numeric`).
const THROUGH_MARCHES: usize = 8;

/// The refusal where a pair marched again with every crossing point named
/// marched through ([`THROUGH_MARCHES`] times) still names another.
fn still_off() -> GeomError {
    GeomError::NoConvergence(
        "an intersection's curves end on a side of the box where the crossing does not cross it, marched again eight times with its crossing points marched through",
    )
}

/// A march of `numeric`: what it gave; the points of the zones about which
/// its curves end on a side of the box not as often as `f = 0` crosses it,
/// with the zones' radii (`Marcher::off`), and whether they end so about a
/// point marched through (`Marcher::off_where_marched_through`); the
/// points and radii of its zones; whether a zone about a point in the box
/// had its arms seeded a hundredth of the longest step out
/// (`Marcher::arms_by_step`); whether an open curve ends inside the box
/// neither on a crossing point nor on the chart's border
/// (`Marcher::loose`); where asked, whether its answer is checked as a
/// crossing ([`Checked`]); whether a crossing point lies inside the box;
/// and whether it did more work than it was allowed
/// (`Marcher::out_of_work`).
struct Marched {
    gave: Result<Option<Meeting>, GeomError>,
    off: Vec<(Vec3, f64)>,
    off_where_marched_through: bool,
    zones: Vec<(Vec3, f64)>,
    by_step: bool,
    loose: bool,
    sound: Checked,
    crossing_inside: bool,
    out_of_work: bool,
    /// The answer leaves a seed to a crossing point's arms that no curve
    /// traced explains (`Marcher::unexplained`): it stands nowhere, and
    /// what it is asked again gives is taken where it is checked, whether
    /// or not its ends moved.
    unexplained: bool,
    /// The refusal of the net on the answer (`Marcher::net_refusal`): a
    /// place where one surface is surely through the other is not cut off
    /// from the other side by a curve of it. Such an answer stands
    /// nowhere: it is not taken, and where it would stand the pair is
    /// refused in the net's words.
    net: Option<GeomError>,
}

/// Whether a march's answer is checked as a crossing (`Marcher::sound_of`):
/// known, or to be asked of the march with the answer's curves. The
/// checks are the dearest part of a march asked again whose answer is
/// long, so they are asked last, and only of an answer that would be
/// taken but for them ([`Marched::taken`], [`asked_again`]).
enum Checked {
    Is(bool),
    Ask(Asking),
}

/// What the checks of a march's answer came to when they were asked:
/// whether they hold, the work they counted, and whether they ran out of
/// the march's allowance.
struct Asked {
    sound: bool,
    work: u64,
    out_of_work: bool,
}

/// The checks of a march, to be made of its curves when they are asked.
type Asking = Box<dyn FnMut(&[MeetingCurve]) -> Asked>;

impl Marched {
    /// A march that had no chart: nothing.
    fn nothing() -> Self {
        Self {
            gave: Ok(None),
            off: Vec::new(),
            off_where_marched_through: false,
            zones: Vec::new(),
            by_step: false,
            loose: false,
            sound: Checked::Is(false),
            crossing_inside: false,
            out_of_work: false,
            unexplained: false,
            net: None,
        }
    }

    /// Whether this march, asked again, is taken: it answered, with no
    /// open curve ending inside the box away from a crossing point and
    /// the chart's border, its curves ending on the sides of the box
    /// about every crossing point (those marched through among them) as
    /// often as `f = 0` crosses them, and, where a crossing point lies
    /// inside the box, with a curve ([`Marched::but_for_the_checks`]); and
    /// its answer is checked as a crossing ([`Marched::sound`]).
    fn taken(&mut self) -> bool {
        self.but_for_the_checks() && self.sound()
    }

    /// All of [`Marched::taken`] that the march says without the checks
    /// of its answer.
    fn but_for_the_checks(&self) -> bool {
        let Ok(Some(m)) = &self.gave else {
            return false;
        };
        !self.loose
            && self.net.is_none()
            && self.off.is_empty()
            && !self.off_where_marched_through
            && (!m.curves.is_empty() || !self.crossing_inside)
    }

    /// Whether the march's answer is checked as a crossing, asked of the
    /// march now where it is not known yet: what the checks count is
    /// counted with the pair's work, and where they ran out of the
    /// march's allowance the march is out of work.
    fn sound(&mut self) -> bool {
        let Ok(Some(m)) = &self.gave else {
            return false;
        };
        let asked = match &mut self.sound {
            Checked::Is(known) => return *known,
            Checked::Ask(ask) => ask(m.curves.as_slice()),
        };
        let _ = MARCHED.try_with(|n| n.set(n.get().saturating_add(asked.work)));
        self.out_of_work = self.out_of_work || asked.out_of_work;
        self.sound = Checked::Is(asked.sound);
        asked.sound
    }
}

/// The work the marches of a pair may do together, the first and those it
/// is asked again by (`numeric`): what one march may
/// (`march::MAX_EVALS`), in its evaluations and what the checks of an
/// answer asked again read.
const ALLOWANCE: u64 = super::march::MAX_EVALS as u64;

/// What a pair comes to where a march it was asked again by ran out of
/// the pair's allowance of work ([`ALLOWANCE`]): the refusal of a march
/// out of work, in place of the answer that was asked again (what the
/// march asked again gave was made past the allowance, and what was
/// asked again could not be decided within it); where what was asked
/// again was itself a refusal (`before`), that refusal as it was.
fn out_of_work(
    before: Option<Result<Option<Meeting>, GeomError>>,
) -> Result<Option<Meeting>, GeomError> {
    match before {
        Some(Err(refused)) => Err(refused),
        _ => Err(super::march::out_of_work()),
    }
}

/// What stands of a march that named points (`start`: its curves end on a
/// side of the box about them not as often as `f = 0` crosses it), asked
/// again with those points marched through (`marched`: the march with
/// these points marched through, checked against this answer and its
/// zones) until no other is so named.
///
/// What a march asked again gives is taken where it is checked as a
/// crossing ([`Marched::taken`]) and, with `before` not given, the ends
/// on the sides of the box (within `cut` of their planes) about a point
/// named are not where they were (what was named is what moved: an answer
/// named by a count that was wrong keeps its bits). The checks of its
/// answer are asked last, and only where it would be taken but for them
/// ([`Checked`]): a march that goes on naming points, or is not taken for
/// what it says itself or for ends that did not move, is not checked.
/// Where it refuses,
/// names a point marched through, or is not taken, what stood stands:
/// `before` (the answer of a march before `start`, where `start` was
/// itself asked again), or `start`'s. Where [`THROUGH_MARCHES`] marches
/// still name another point, `before`, or refused ([`still_off`]). Where
/// a march runs out of the pair's allowance of work, refused
/// ([`out_of_work`]).
fn asked_again(
    start: Marched,
    before: Option<Result<Option<Meeting>, GeomError>>,
    within: &Bbox3,
    cut: f64,
    marched: impl Fn(&[Vec3], &Meeting, &[(Vec3, f64)]) -> Result<Marched, GeomError>,
) -> Result<Option<Meeting>, GeomError> {
    let small = before.is_some();
    let base = if let Ok(Some(m)) = &start.gave {
        Some(m.clone())
    } else {
        None
    };
    let Some(base) = base else {
        return before.unwrap_or(start.gave);
    };
    let unexplained = start.unexplained;
    // (What `start` gave stands only where the net passes it.)
    let stands = match start.net {
        Some(refused) => Err(refused),
        None => Ok(Some(base.clone())),
    };
    let mut named: Vec<(Vec3, f64)> = Vec::new();
    let mut through: Vec<Vec3> = Vec::new();
    let mut off = start.off;
    // (Each march marches more points through than the last: those it
    // named are no zones of the next.)
    for _ in 0..THROUGH_MARCHES {
        through.extend(off.iter().map(|o| o.0));
        named.extend(off);
        let mut next = marched(&through, &base, start.zones.as_slice())?;
        if next.out_of_work {
            return out_of_work(before);
        }
        if next.gave.is_ok() && !next.off_where_marched_through && !next.off.is_empty() {
            off = next.off;
            continue;
        }
        let moved = |m: &Meeting| {
            named.iter().any(|&(p, r)| {
                Marcher::ends_about(&base, within, p, 2.0 * r, cut)
                    != Marcher::ends_about(m, within, p, 2.0 * r, cut)
            })
        };
        let take = next.but_for_the_checks()
            && !next.unexplained
            && matches!(&next.gave, Ok(Some(m)) if small || unexplained || moved(m))
            && next.sound();
        // (The checks may have run out of the allowance.)
        if next.out_of_work {
            return out_of_work(before);
        }
        // (An answer with a seed nothing traced explains does not stand
        // where what it was asked again is not taken: refused.)
        return if take {
            next.gave
        } else if unexplained && before.is_none() {
            Err(super::march::stalled())
        } else {
            before.unwrap_or(stands)
        };
    }
    match before {
        Some(stands) => stands,
        None => Err(still_off()),
    }
}

fn numeric(
    a: &Surface,
    b: &Surface,
    within: &Bbox3,
    tol: &Tolerance,
    taken_up: bool,
) -> Result<SurfaceMeeting, GeomError> {
    let (walked, other) = if chart_rank(b) < chart_rank(a) {
        (b, a)
    } else {
        (a, b)
    };
    // A flat face stored as a spline (STEP planes written as B-splines,
    // ruled faces) is not walked against a spline that bends: one span,
    // the whole face, it would hold the disc about a stationary point to
    // nothing narrower than the face, and the other's features between the
    // disc's samples would be missed; against it the other is bound as
    // against a plane (`march/proven.rs`; the eighth review's R9-1).
    let (walked, other) = if matches!(other, Surface::Bezier(_) | Surface::Nurbs(_))
        && super::field::flat_spline(walked).is_some()
        && super::field::flat_spline(other).is_none()
    {
        (other, walked)
    } else {
        (walked, other)
    };
    // A ball far larger than the box is not walked where the other
    // surface is a cone: its points come back rounded at the size of its
    // centre and radius (a chart of radius 2e4 places a point to 4e-12,
    // which at a sine of 2e-5 is a fifth of a tolerance of 1e-6 along the
    // curve), while measured against it is exact to the place
    // (`field.rs` › `ball_distance`), and the cone's points are computed
    // from numbers of the box's own size.
    let (walked, other) = match (walked, other) {
        (Surface::Sphere(ball), Surface::Cone(_))
            if within.corners().is_some_and(|(lo, hi)| {
                far_ball(
                    ball.frame().origin(),
                    ball.radius(),
                    lo.length().max(hi.length()),
                )
            }) =>
        {
            (other, walked)
        }
        pair => pair,
    };
    let field = Field::new(other)?;
    let back = Field::new(walked)?;
    // One lying on the other (a patch of a sphere on that sphere).
    if let Some(same_normal) = Marcher::lies_on(walked, &field, within, tol)
        .or_else(|| Marcher::lies_on(other, &back, within, tol))
    {
        return Ok(SurfaceMeeting::Coincident { same_normal });
    }
    // The work the marches of the pair may still do (below).
    let left = std::cell::Cell::new(ALLOWANCE);
    // What the first march of the pair found before it traced anything,
    // for those it is asked again by (`march::Sought`).
    let sought: std::cell::RefCell<Option<super::march::Sought>> = std::cell::RefCell::new(None);
    // The march, with the crossing points `through` marched through, with
    // `small` the arms of crossing points seeded near them, and with
    // `checked` its answer checked as a crossing (against an answer before
    // and its zones), held to the work that is left: what it gave, and
    // what the march says of it.
    let marched = |bounded: bool,
                   through: &[Vec3],
                   small: bool,
                   checked: Option<(&Meeting, &[(Vec3, f64)])>|
     -> Result<Marched, GeomError> {
        // Past a bound in force on the work (`crate::allowance::exhausted`)
        // no chart is drawn: a chart of a spline surface is dear (a horn
        // sector's, 6.7 million units) and asks for no bound itself, and
        // the march would refuse at its first step. Until 2026-12-08 both
        // charts were drawn past the bound, and a pair of faces with a pole
        // held to 5 million units asked 27 (random design 20809961).
        if crate::allowance::exhausted() {
            return Err(super::march::out_of_work());
        }
        let (field, back) = (Field::new(other)?, Field::new(walked)?);
        let Some(chart) = Chart::new(walked, within, tol, &field)? else {
            return Ok(Marched::nothing());
        };
        let mut marcher = Marcher::new(chart, field, within, tol)?;
        if !taken_up {
            marcher = marcher.once();
        }
        if bounded {
            marcher = marcher.bounded();
        }
        if !through.is_empty() {
            marcher = marcher.through(through);
        }
        if small {
            marcher = marcher.small_arms();
        }
        if let Some((before, zones)) = checked {
            marcher = marcher.checked(&before.curves, zones);
        }
        marcher = marcher.allowed(left.get());
        if let Some(found) = sought.borrow().clone() {
            marcher = marcher.with_sought(found);
        }
        // A freeform surface the other is measured against has borders
        // that are edges: where they cross the walked surface a piece of
        // the curve may end. (Without a chart of it, nothing is added.)
        if crate::allowance::exhausted() {
            return Err(super::march::out_of_work());
        }
        if matches!(other, Surface::Bezier(_) | Surface::Nurbs(_))
            && let Ok(Some(edges)) = Chart::new(other, within, tol, &back)
        {
            marcher = marcher.with_field_chart(edges);
        }
        let gave = marcher.solve(within).map(Some);
        let _ = MARCHED.try_with(|n| n.set(n.get().saturating_add(marcher.evaluations())));
        left.set(left.get().saturating_sub(marcher.evaluations()));
        if let Some(found) = marcher.sought() {
            sought.replace(Some(found));
        }
        let mut made = Marched {
            gave,
            off: marcher.off().to_vec(),
            off_where_marched_through: marcher.off_where_marched_through(),
            zones: marcher.zones(),
            by_step: marcher.arms_by_step(),
            loose: marcher.loose(),
            sound: Checked::Is(false),
            crossing_inside: marcher.crossing_inside(),
            out_of_work: marcher.out_of_work(),
            unexplained: marcher.unexplained(),
            net: marcher.net_refusal(),
        };
        // The checks of the answer, for when they are asked.
        if checked.is_some() && matches!(made.gave, Ok(Some(_))) {
            let mut marcher = Box::new(marcher);
            made.sound = Checked::Ask(Box::new(move |curves: &[MeetingCurve]| {
                let before = marcher.evaluations();
                let sound = marcher.sound_of(curves);
                Asked {
                    sound,
                    work: marcher.evaluations().saturating_sub(before),
                    out_of_work: marcher.out_of_work(),
                }
            }));
        }
        Ok(made)
    };
    // What the march gave, as it gave it, but in two cases where it says
    // itself that it is not the crossing (docs/design/booleans.md › *A box
    // whose side passes between a crossing point and where the crossing
    // turns* and *A crossing point's arms seeded beyond the figure*), where
    // it is asked again, and what it gives then is taken only where it is
    // checked as a crossing (`Marched::taken`; docs/design/booleans.md ›
    // *An answer asked again, checked as a crossing*):
    //
    // - where the curves drawn straight to a crossing point the surfaces
    //   are a little apart at end on a side of the box not as often as
    //   `f = 0` crosses it there (the side passes between the point and
    //   where the crossing turns), once more with those points marched
    //   through, until no other is so named (`asked_again`);
    // - where the arms of a crossing point were seeded a hundredth of the
    //   longest step out, further than the zone needs, and it refused as
    //   not fitted or gave nothing, once more with the arms seeded near the
    //   point (and, where that names points so, with those marched through
    //   as above): taken where checked as a crossing; otherwise the refusal
    //   or the nothing stands.
    //
    // All the marches of a pair asked so share one allowance of work, the
    // one a march has (`MAX_EVALS`): each is held to what those before it
    // left (`Marcher::allowed`), the checks of its answer counted with its
    // evaluations. A march asked again that runs out of it is not
    // believed, whatever it gave, and the pair is refused in the words of
    // a march out of work; a first march that did is not asked again, and
    // what it gave stands as it does where nothing is asked again
    // (docs/design/booleans.md › *The work of a pair asked again, held to
    // one allowance*).
    let again = |bounded: bool,
                 start: Marched,
                 before: Option<Result<Option<Meeting>, GeomError>>|
     -> Result<Option<Meeting>, GeomError> {
        let small = before.is_some();
        asked_again(
            start,
            before,
            within,
            0.25 * tol.linear,
            |through, base, zones| marched(bounded, through, small, Some((base, zones))),
        )
    };
    let march = |bounded: bool| -> Result<Option<Meeting>, GeomError> {
        left.set(ALLOWANCE);
        sought.replace(None);
        let first = marched(bounded, &[], false, None)?;
        // What a first march gave with a seed left to a crossing point's
        // arms that nothing traced explains stands nowhere: where no march
        // it is asked again by is taken in its place, the pair is refused.
        // (Nor does what the net on the answer refuses.)
        let (unexplained, net) = (first.unexplained, first.net.clone());
        let stood = move |gave: Result<Option<Meeting>, GeomError>| match (&net, gave) {
            (_, Ok(_)) if unexplained => Err(super::march::stalled()),
            (Some(refused), Ok(_)) => Err(refused.clone()),
            (_, gave) => gave,
        };
        if first.out_of_work {
            return stood(first.gave);
        }
        // The bound in force on this thread's work reached during the
        // march (`crate::allowance::exhausted`): nothing more is asked,
        // and its holder believes nothing found.
        if crate::allowance::exhausted() {
            return Err(super::march::out_of_work());
        }
        let short = match &first.gave {
            Ok(Some(m)) => m.curves.is_empty() && m.points.is_empty(),
            Ok(None) => true,
            Err(e) => *e == super::march::not_fitted(),
        };
        if first.by_step && short {
            let nothing = Meeting {
                curves: Vec::new(),
                points: Vec::new(),
            };
            let no_zones: &[(Vec3, f64)] = &[];
            let mut small = marched(bounded, &[], true, Some((&nothing, no_zones)))?;
            if small.out_of_work {
                return out_of_work(Some(stood(first.gave)));
            }
            if small.gave.is_err() || small.off.is_empty() {
                let take = small.taken();
                // (The checks may have run out of the allowance.)
                if small.out_of_work {
                    return out_of_work(Some(stood(first.gave)));
                }
                return if take { small.gave } else { stood(first.gave) };
            }
            return again(bounded, small, Some(stood(first.gave)));
        }
        // A march that names no point to be marched through stands as it
        // gave, unless the net refuses its answer (`meet_net.rs`, the dip
        // in an arm's sector of a crossing: built without the dip where
        // this took the answer as given). No seed of it is unexplained
        // here: the march marks one so only where it names such points
        // (`Marcher::unexplained`), so nothing but the net's refusal is
        // taken in place of what it gave.
        if first.off.is_empty() {
            return match (first.net, first.gave) {
                (Some(refused), Ok(_)) => Err(refused),
                (_, gave) => gave,
            };
        }
        again(bounded, first, None)
    };
    // Where the cells ran out, once more with the bound that leaves out
    // the cells of surfaces side by side (`Marcher::bounded`).
    let meeting = match march(false) {
        Err(e) if e == super::march::too_many() && !crate::allowance::exhausted() => {
            BOUNDED.with(|n| n.set(n.get().saturating_add(1)));
            march(true)?
        }
        other => other?,
    };
    let Some(meeting) = meeting else {
        return Ok(SurfaceMeeting::None);
    };
    Ok(if meeting.curves.is_empty() && meeting.points.is_empty() {
        SurfaceMeeting::None
    } else {
        SurfaceMeeting::Meets(meeting)
    })
}

/// Everything of the intersection of `a` and `b` that lies inside `within`.
///
/// Curves are clipped to the box; a curve that leaves it gives one
/// [`MeetingCurve`] per piece inside. The box is what makes unbounded
/// intersections (the hyperbola of a plane and a cone, crossing cylinders)
/// finite. The result does not depend on the order of `a` and `b`.
///
/// Pairs with a closed form (see docs/design/geometry.md) give exact
/// curves; every other pair is intersected numerically, and fails with
/// [`GeomError::NoConvergence`] or [`GeomError::Unsupported`] rather than
/// return a curve that is incomplete or out of tolerance.
pub fn meet_surfaces(
    a: &Surface,
    b: &Surface,
    within: &Bbox3,
    tolerance: &Tolerance,
) -> Result<SurfaceMeeting, GeomError> {
    check(within, tolerance)?;
    let (a, b) = ordered(a, b);
    match exact::closed_form(a, b, tolerance)? {
        Some(closed) => finish(closed, within, tolerance),
        // Marched as it always was first. Only where the fit gives up on
        // a branch of that march, or what it accepted runs back over
        // itself, is the pair marched again, with the branch taken up
        // from the step the fit could not span or the fold lies on
        // (`march.rs` › `trace`): so a pair that was answered by a curve
        // that is one pass along the crossing is answered by the march it
        // was answered by, bit for bit, and found on the shelf under the
        // question it was kept by.
        None => match remembered(a, b, within, tolerance, false) {
            Err(refused)
                if refused == super::march::not_fitted() || refused == super::march::folded() =>
            {
                remembered(a, b, within, tolerance, true)
            }
            other => other,
        },
    }
}

/// [`meet_surfaces`] by the march as it is first made alone: where the
/// fit gives up on a branch, or what it accepted runs back over itself,
/// the refusal, with no branch taken up again.
///
/// For a caller that asks a pair in more than one box (a boolean asks it
/// again in a smaller one where the first refuses): asked so in every box
/// first, and by [`meet_surfaces`] only where every box refuses, a pair
/// that any of the boxes answered before branches were taken up again
/// keeps that answer, whichever box an earlier refusal now turns into an
/// answer in.
pub fn meet_surfaces_once(
    a: &Surface,
    b: &Surface,
    within: &Bbox3,
    tolerance: &Tolerance,
) -> Result<SurfaceMeeting, GeomError> {
    check(within, tolerance)?;
    let (a, b) = ordered(a, b);
    match exact::closed_form(a, b, tolerance)? {
        Some(closed) => finish(closed, within, tolerance),
        None => remembered(a, b, within, tolerance, false),
    }
}

/// The numeric intersections made lately, by what they were asked for
/// (written out in full, so that two questions are the same only when
/// every number of them is, bit for bit), each with how much it holds,
/// the work marching it took (`crate::allowance`) and when it was last
/// used; and the questions by when they were last used, to let go of the
/// one asked longest ago first.
///
/// **Sized for big booleans** (2026-10-21). It held 64 intersections and
/// a quarter of a million points, looked up one by one. A union of bodies
/// of 106 and 670 faces, all near one another (the instances of a pattern
/// of rings), intersects 65 000 pairs of faces, 9800 of them numerically;
/// the union, difference and intersection of the same two bodies, and the
/// same boolean regenerated, ask the same questions, and marched every one
/// of them again (16 s each in the test profile, the fuzzer's seed
/// 20830834). Now they are found by their question in a map and kept by
/// what they weigh, [`SHELF_SIZE`] questions, [`SHELF_POINTS`] points of
/// curves and [`SHELF_BYTES`] of questions at most, and the same boolean
/// asked again takes 6 to 8 s.
struct Shelf {
    by_key: BTreeMap<Arc<str>, Kept>,
    by_use: BTreeMap<u64, Arc<str>>,
    clock: u64,
    points: usize,
    bytes: usize,
}

struct Kept {
    result: Result<SurfaceMeeting, GeomError>,
    weight: usize,
    units: u64,
    /// The evaluations marching it took ([`march_work`]).
    evaluations: u64,
    used: u64,
}

static SHELF: Mutex<Shelf> = Mutex::new(Shelf {
    by_key: BTreeMap::new(),
    by_use: BTreeMap::new(),
    clock: 0,
    points: 0,
    bytes: 0,
});
/// How many intersections are kept, how many points of their curves all
/// of them hold at most, and how many bytes their questions take at most
/// (a question names both surfaces in full: a spline's every control
/// point). The points are what weighs: the union of 106 and 670 faces
/// above keeps 4600 intersections, 3.6 million points of their curves
/// (a couple of hundred MB at most, for the whole shelf). Fewer than its
/// questions is no help when a boolean is asked again: they come in the
/// same order, and each would be let go of before it is asked again. In
/// the browser a sixteenth of that (a few tens of MB at most), as the
/// projections' cache in `surface.rs`: a page has a quarter GB in all.
#[cfg(not(target_arch = "wasm32"))]
const SHELF_SIZE: usize = 1 << 17;
#[cfg(not(target_arch = "wasm32"))]
const SHELF_POINTS: usize = 1 << 22;
#[cfg(not(target_arch = "wasm32"))]
const SHELF_BYTES: usize = 64 << 20;
#[cfg(target_arch = "wasm32")]
const SHELF_SIZE: usize = 1 << 13;
#[cfg(target_arch = "wasm32")]
const SHELF_POINTS: usize = 1 << 18;
#[cfg(target_arch = "wasm32")]
const SHELF_BYTES: usize = 4 << 20;

/// How many points an intersection holds, roughly: what it costs to keep.
fn weight(result: &Result<SurfaceMeeting, GeomError>) -> usize {
    match result {
        Ok(SurfaceMeeting::Meets(meeting)) => meeting
            .curves
            .iter()
            .map(|c| match &c.curve {
                Curve3::Nurbs(n) => n.control_points().len().saturating_add(1),
                _ => 1,
            })
            .fold(
                meeting.points.len().saturating_add(1),
                usize::saturating_add,
            ),
        _ => 1,
    }
}

/// [`numeric`], remembered. The numeric intersection is a function of the
/// two surfaces, the box and the tolerance alone, and the most expensive
/// step of a boolean: the union, difference and intersection of the same
/// two bodies (a boolean tried one way and then another, the three of a
/// test) ask it the same questions, as does a boolean done again on
/// operands that did not change. The answer from here is the one it would
/// give, refusals included.
fn remembered(
    a: &Surface,
    b: &Surface,
    within: &Bbox3,
    tol: &Tolerance,
    taken_up: bool,
) -> Result<SurfaceMeeting, GeomError> {
    // `format!("{a:?}|{b:?}|{within:?}|{tol:?}")`, with the surfaces'
    // texts as they keep them (and a mark for the march with its
    // branches taken up again: another question, kept beside the first).
    let key = [
        &*a.key().text,
        "|",
        &*b.key().text,
        "|",
        &format!("{within:?}|{tol:?}"),
        if taken_up { "|taken up" } else { "" },
    ]
    .concat();
    // Charged by the work the march took, once per operation under a
    // bound, whether it is marched now or found on the shelf
    // (`crate::allowance::first_time`): the march is counted the first
    // time, its count kept with it, and a hit charges that count.
    let thing = crate::allowance::number_of(&key);
    let first = crate::allowance::first_time(thing);
    // Taken from the shelf only where marching it here would end below
    // the bound in force (`crate::allowance::fits`): a march asks for the
    // bound at every step, and past it would have been cut short where the
    // bound was reached, so it is marched here, as it would be with no
    // shelf (2026-12-14: an intersection a helper of the section kept, or
    // an earlier operation, was taken whole past the bound).
    let marching_fits = |units: u64| {
        let price = if first { units } else { 0 };
        crate::allowance::fits(price, price)
    };
    if let Some((result, units, evaluations)) = shelf_find_if(&key, marching_fits) {
        if first {
            crate::allowance::charge(units);
        }
        count_march(evaluations);
        return result;
    }
    let marched = || MARCHED.try_with(std::cell::Cell::get).unwrap_or(0);
    let before = marched();
    let ((result, units), asked) = if first {
        crate::allowance::measured_asked(|| {
            crate::allowance::measured(|| numeric(a, b, within, tol, taken_up))
        })
    } else {
        // Paid for already in this operation.
        (
            (
                crate::allowance::uncounted(|| numeric(a, b, within, tol, taken_up)),
                0,
            ),
            0,
        )
    };
    let evaluations = marched().saturating_sub(before);
    count_march(evaluations);
    // A hit charges what is kept to the count and the ledger alike: an
    // intersection whose march asked the ledger otherwise is not kept.
    if first && crate::allowance::counting() && asked == units {
        shelf_put(key, &result, units, evaluations);
    }
    result
}

/// The intersection asked for by `key`, with the work and the evaluations
/// it took, from the shelf.
#[cfg(test)]
fn shelf_find(key: &str) -> Option<(Result<SurfaceMeeting, GeomError>, u64, u64)> {
    shelf_find_if(key, |_| true)
}

/// The intersection asked for by `key`, with the work and the evaluations
/// it took, from the shelf, where `take` of the work says to take it.
fn shelf_find_if(
    key: &str,
    take: impl FnOnce(u64) -> bool,
) -> Option<(Result<SurfaceMeeting, GeomError>, u64, u64)> {
    let mut guard = SHELF.lock().unwrap_or_else(PoisonError::into_inner);
    let shelf = &mut *guard;
    shelf.clock = shelf.clock.wrapping_add(1);
    let clock = shelf.clock;
    let kept = shelf.by_key.get_mut(key)?;
    if !take(kept.units) {
        return None;
    }
    let found = (kept.result.clone(), kept.units, kept.evaluations);
    let before = kept.used;
    kept.used = clock;
    if let Some(name) = shelf.by_use.remove(&before) {
        shelf.by_use.insert(clock, name);
    }
    Some(found)
}

/// Puts `result` on the shelf with the work and the evaluations it took,
/// letting go of those asked for longest ago while there is not room.
fn shelf_put(
    key: String,
    result: &Result<SurfaceMeeting, GeomError>,
    units: u64,
    evaluations: u64,
) {
    let weight = weight(result);
    let bytes = key.len();
    if weight > SHELF_POINTS || bytes > SHELF_BYTES {
        return;
    }
    let mut guard = SHELF.lock().unwrap_or_else(PoisonError::into_inner);
    let shelf = &mut *guard;
    if shelf.by_key.contains_key(key.as_str()) {
        return;
    }
    while !shelf.by_key.is_empty()
        && (shelf.by_key.len() >= SHELF_SIZE
            || shelf.points.saturating_add(weight) > SHELF_POINTS
            || shelf.bytes.saturating_add(bytes) > SHELF_BYTES)
    {
        let Some((_, oldest)) = shelf.by_use.pop_first() else {
            break;
        };
        if let Some(gone) = shelf.by_key.remove(&oldest) {
            shelf.points = shelf.points.saturating_sub(gone.weight);
            shelf.bytes = shelf.bytes.saturating_sub(oldest.len());
        }
    }
    shelf.clock = shelf.clock.wrapping_add(1);
    let used = shelf.clock;
    shelf.points = shelf.points.saturating_add(weight);
    shelf.bytes = shelf.bytes.saturating_add(bytes);
    let key: Arc<str> = Arc::from(key);
    shelf.by_use.insert(used, Arc::clone(&key));
    shelf.by_key.insert(
        key,
        Kept {
            result: result.clone(),
            weight,
            units,
            evaluations,
            used,
        },
    );
}

/// Lets go of every intersection on the shelf (each is found again, the
/// same, when asked for), and says how many there were.
pub(super) fn forget_shelf() -> usize {
    let mut guard = SHELF.lock().unwrap_or_else(PoisonError::into_inner);
    let kept = guard.by_key.len();
    *guard = Shelf {
        by_key: BTreeMap::new(),
        by_use: BTreeMap::new(),
        clock: guard.clock,
        points: 0,
        bytes: 0,
    };
    kept
}

/// How many intersections the shelf holds.
pub(super) fn shelf_len() -> usize {
    SHELF
        .lock()
        .unwrap_or_else(PoisonError::into_inner)
        .by_key
        .len()
}

/// [`meet_surfaces`] without its closed forms: the numeric marcher on any
/// pair. For tests that hold the marcher against the exact results.
#[doc(hidden)]
pub fn meet_surfaces_numeric(
    a: &Surface,
    b: &Surface,
    within: &Bbox3,
    tolerance: &Tolerance,
) -> Result<SurfaceMeeting, GeomError> {
    check(within, tolerance)?;
    let (a, b) = ordered(a, b);
    numeric(a, b, within, tolerance, true)
}

/// [`meet_surfaces_numeric`] by the march as it is first made alone, as
/// [`meet_surfaces_once`] asks it: where the fit gives up on a branch, or
/// what it accepted runs back over itself, the refusal. For tests that
/// hold what the marcher does before a branch is taken up again.
#[doc(hidden)]
pub fn meet_surfaces_numeric_once(
    a: &Surface,
    b: &Surface,
    within: &Bbox3,
    tolerance: &Tolerance,
) -> Result<SurfaceMeeting, GeomError> {
    check(within, tolerance)?;
    let (a, b) = ordered(a, b);
    numeric(a, b, within, tolerance, false)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{BezierPatch, Sphere};
    use craft3d_math::Portable;

    #[test]
    fn the_shelf_keeps_the_questions_of_a_big_boolean_and_lets_go_of_the_oldest() {
        // (Keys of their own: the shelf is shared with the other tests.)
        let key = |n: usize| format!("shelf test {n}");
        let none: Result<SurfaceMeeting, GeomError> = Ok(SurfaceMeeting::None);
        // A boolean of a few hundred faces a side asks tens of thousands
        // of questions; the shelf held 64.
        for n in 0..20_000 {
            shelf_put(key(n), &none, n as u64, 7);
        }
        for n in (0..20_000).step_by(997) {
            let (found, units, evaluations) = shelf_find(&key(n)).unwrap();
            assert!(matches!(found, Ok(SurfaceMeeting::None)));
            assert_eq!((units, evaluations), (n as u64, 7));
        }
        // Full: the ones asked for longest ago go first.
        for n in 20_000..20_000 + SHELF_SIZE {
            shelf_put(key(n), &none, 0, 0);
        }
        assert!(shelf_find(&key(1)).is_none());
        assert!(shelf_find(&key(20_000 + SHELF_SIZE - 1)).is_some());
        let shelf = SHELF.lock().unwrap();
        assert!(shelf.by_key.len() <= SHELF_SIZE);
        assert_eq!(shelf.by_key.len(), shelf.by_use.len());
        assert!(shelf.points <= SHELF_POINTS && shelf.bytes <= SHELF_BYTES);
    }

    #[test]
    fn a_numeric_intersection_asked_again_is_the_one_made_the_first_time() {
        let mut ctrl = Vec::new();
        for i in 0..4 {
            for j in 0..4 {
                let (x, y) = (f64::from(i), f64::from(j));
                ctrl.push(Vec3::new(x, y, 0.4 * (1.3 * x - 0.7 * y).psin()));
            }
        }
        let roof = Surface::Bezier(BezierPatch::new(3, 3, ctrl).unwrap());
        let ball = Surface::Sphere(
            Sphere::new(Frame::WORLD.at(Vec3::new(1.4, 1.6, 0.3)).unwrap(), 0.9).unwrap(),
        );
        let within = Bbox3::from_points([Vec3::new(-1.0, -1.0, -2.0), Vec3::new(4.0, 4.0, 2.0)]);
        let tol = Tolerance::default();
        let made = meet_surfaces_numeric(&roof, &ball, &within, &tol);
        assert!(matches!(&made, Ok(SurfaceMeeting::Meets(m)) if !m.curves.is_empty()));
        for (a, b) in [(&roof, &ball), (&ball, &roof), (&roof, &ball)] {
            let asked = meet_surfaces(a, b, &within, &tol);
            assert_eq!(format!("{asked:?}"), format!("{made:?}"));
        }
        // Another box is another question.
        let smaller = Bbox3::from_points([Vec3::new(-1.0, -1.0, -2.0), Vec3::new(1.6, 4.0, 2.0)]);
        let other = meet_surfaces(&roof, &ball, &smaller, &tol);
        assert_eq!(
            format!("{other:?}"),
            format!("{:?}", meet_surfaces_numeric(&roof, &ball, &smaller, &tol))
        );
        assert_ne!(format!("{other:?}"), format!("{made:?}"));
    }

    /// A march of the tests of the rule by which a pair is asked again
    /// ([`asked_again`]): it gave `curves`, checked as a crossing, and
    /// names `off`.
    fn gave(curves: Vec<MeetingCurve>, off: Vec<(Vec3, f64)>) -> Marched {
        Marched {
            gave: Ok(Some(Meeting {
                curves,
                points: Vec::new(),
            })),
            off,
            off_where_marched_through: false,
            zones: Vec::new(),
            by_step: false,
            loose: false,
            sound: Checked::Is(true),
            crossing_inside: false,
            out_of_work: false,
            unexplained: false,
            net: None,
        }
    }

    /// The straight curve from `from` to `to`.
    fn straight(from: Vec3, to: Vec3) -> MeetingCurve {
        MeetingCurve {
            curve: Curve3::Line(crate::Line::through(from, to).unwrap()),
            range: (0.0, from.distance(to)),
            closed: false,
            tangent: false,
            exact: true,
            deviation: 0.0,
        }
    }

    /// The box of those tests, and the `k`-th point a march names in it.
    fn cube() -> Bbox3 {
        Bbox3::from_points([Vec3::new(-1.0, -1.0, -1.0), Vec3::new(1.0, 1.0, 1.0)])
    }

    fn point(k: usize) -> (Vec3, f64) {
        (Vec3::new(0.1 * k as f64, 0.0, 0.95), 0.05)
    }

    /// A pair whose every march names another crossing point is marched
    /// again eight times, each time with one point more marched through,
    /// and then refused in the words that say so; where the march that
    /// named the first was itself asked again (with the arms near the
    /// point), what stood before it stands. No figure of the reviews'
    /// families comes to it (of their 26 009 questions none is marched
    /// again more than twice, probe Check 46148487269): the rule is held
    /// here with the march stood in for.
    #[test]
    fn a_pair_whose_every_march_names_another_point_is_refused_after_eight() {
        let asked = std::cell::RefCell::new(Vec::new());
        let another = |through: &[Vec3], _: &Meeting, _: &[(Vec3, f64)]| {
            asked.borrow_mut().push(through.to_vec());
            Ok(gave(Vec::new(), vec![point(through.len())]))
        };
        let said = asked_again(
            gave(Vec::new(), vec![point(0)]),
            None,
            &cube(),
            1e-7,
            another,
        );
        assert_eq!(said, Err(still_off()));
        assert_eq!(asked.borrow().len(), THROUGH_MARCHES);
        for (k, through) in asked.borrow().iter().enumerate() {
            let named: Vec<Vec3> = (0..=k).map(|i| point(i).0).collect();
            assert_eq!(*through, named, "march {k}");
        }
        // Asked again with the arms near the point first: the refusal (or
        // the nothing) before it stands.
        for before in [
            Err(super::super::march::not_fitted()),
            Ok(None),
            Ok(Some(Meeting {
                curves: Vec::new(),
                points: Vec::new(),
            })),
        ] {
            asked.borrow_mut().clear();
            let said = asked_again(
                gave(Vec::new(), vec![point(0)]),
                Some(before.clone()),
                &cube(),
                1e-7,
                another,
            );
            assert_eq!(said, before);
            assert_eq!(asked.borrow().len(), THROUGH_MARCHES);
        }
    }

    /// A march asked again is taken where it is checked as a crossing and
    /// the ends on the box about the point named moved; where they did
    /// not, where it refuses, and where it names a point it marched
    /// through, the answer that was asked again stands.
    #[test]
    fn a_march_asked_again_is_taken_only_where_what_was_named_moved() {
        let within = cube();
        let top = |x: f64| Vec3::new(x, 0.0, 1.0);
        // The answer asked again: a curve that ends on the top of the box
        // beside the point named.
        let first = || {
            gave(
                vec![straight(Vec3::new(0.0, 0.0, 0.5), top(0.02))],
                vec![point(0)],
            )
        };
        let base = first().gave;
        let ask = |next: Marched| {
            let next = std::cell::RefCell::new(Some(next));
            asked_again(first(), None, &within, 1e-7, |_, _, _| {
                next.borrow_mut()
                    .take()
                    .ok_or(GeomError::InvalidParameter("asked once more"))
            })
        };
        // The same end: named by a count that was wrong, the answer as it
        // was, whatever else the march asked again gave.
        let same = vec![
            straight(Vec3::new(0.0, 0.0, 0.5), top(0.02)),
            straight(Vec3::new(0.5, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)),
        ];
        assert_eq!(ask(gave(same, Vec::new())), base);
        // No end there any more: taken.
        let moved = vec![straight(Vec3::new(0.0, 0.0, 0.5), Vec3::new(0.5, 0.0, 0.5))];
        let taken = ask(gave(moved.clone(), Vec::new()));
        assert!(
            matches!(&taken, Ok(Some(m)) if m.curves == moved),
            "{taken:?}"
        );
        // Not checked as a crossing, a loose end, or a point marched
        // through named: not taken.
        for spoil in 0..3 {
            let mut next = gave(moved.clone(), Vec::new());
            match spoil {
                0 => next.sound = Checked::Is(false),
                1 => next.loose = true,
                _ => next.off_where_marched_through = true,
            }
            assert_eq!(ask(next), base, "{spoil}");
        }
        // A refusal: the answer as it was.
        let mut refused = gave(Vec::new(), Vec::new());
        refused.gave = Err(super::super::march::not_fitted());
        assert_eq!(ask(refused), base);
    }

    /// The checks of an answer asked again are asked only where it would
    /// be taken but for them, and once: not where the ends about the point
    /// named did not move, not where the march says itself that its
    /// answer is not to be taken, not where it names another point. Asked
    /// and failing, the answer that was asked again stands; asked and out
    /// of the allowance, the pair is refused.
    #[test]
    fn the_checks_of_an_answer_are_asked_only_where_it_would_be_taken_but_for_them() {
        use std::cell::Cell;
        use std::rc::Rc;
        let within = cube();
        let first = || {
            gave(
                vec![straight(
                    Vec3::new(0.0, 0.0, 0.5),
                    Vec3::new(0.02, 0.0, 1.0),
                )],
                vec![point(0)],
            )
        };
        let base = first().gave;
        let moved = vec![straight(Vec3::new(0.0, 0.0, 0.5), Vec3::new(0.5, 0.0, 0.5))];
        // A march whose checks, when asked, say `sound` (or run out of
        // work), and count how often they were asked.
        let checked = |curves: Vec<MeetingCurve>, sound: bool, out: bool, asks: &Rc<Cell<u32>>| {
            let mut next = gave(curves, Vec::new());
            let asks = Rc::clone(asks);
            next.sound = Checked::Ask(Box::new(move |_: &[MeetingCurve]| {
                asks.set(asks.get() + 1);
                Asked {
                    sound,
                    work: 7,
                    out_of_work: out,
                }
            }));
            next
        };
        let ask = |next: Marched| {
            let next = std::cell::RefCell::new(Some(next));
            asked_again(first(), None, &within, 1e-7, |_, _, _| {
                next.borrow_mut()
                    .take()
                    .ok_or(GeomError::InvalidParameter("asked once more"))
            })
        };
        let asks = Rc::new(Cell::new(0));
        // Moved and clean: asked once; taken where the checks hold.
        let taken = ask(checked(moved.clone(), true, false, &asks));
        assert!(matches!(&taken, Ok(Some(m)) if m.curves == moved));
        assert_eq!(asks.get(), 1);
        assert_eq!(ask(checked(moved.clone(), false, false, &asks)), base);
        assert_eq!(asks.get(), 2);
        // Out of the allowance in the checks: refused.
        let refused = ask(checked(moved.clone(), true, true, &asks));
        assert_eq!(refused, Err(super::super::march::out_of_work()));
        assert_eq!(asks.get(), 3);
        // The ends where they were: not asked.
        let same = vec![straight(
            Vec3::new(0.0, 0.0, 0.5),
            Vec3::new(0.02, 0.0, 1.0),
        )];
        assert_eq!(ask(checked(same, true, false, &asks)), base);
        // A loose end, a point marched through named: not asked.
        for spoil in 0..2 {
            let mut next = checked(moved.clone(), true, false, &asks);
            match spoil {
                0 => next.loose = true,
                _ => next.off_where_marched_through = true,
            }
            assert_eq!(ask(next), base, "{spoil}");
        }
        assert_eq!(asks.get(), 3);
        // Another point named: marched again, and not asked.
        let rounds = Cell::new(0);
        let said = asked_again(first(), None, &within, 1e-7, |through, _, _| {
            rounds.set(rounds.get() + 1);
            let mut next = checked(moved.clone(), true, false, &asks);
            if through.len() < 3 {
                next.off = vec![point(through.len())];
            }
            Ok(next)
        });
        assert!(matches!(&said, Ok(Some(m)) if m.curves == moved));
        assert_eq!((rounds.get(), asks.get()), (3, 4));
    }

    /// A march asked again that runs out of the pair's allowance of work
    /// is not believed, whatever it gave, and the pair is refused in the
    /// words of a march out of work: never the answer that was asked
    /// again, which could not be decided, and never what was made past the
    /// allowance. A refusal that was asked again stays the refusal it was.
    #[test]
    fn a_march_asked_again_that_runs_out_of_work_refuses_the_pair() {
        let within = cube();
        let out = super::super::march::out_of_work();
        let moved = vec![straight(Vec3::new(0.0, 0.0, 0.5), Vec3::new(0.5, 0.0, 0.5))];
        // What it gave: an answer that would be taken, its own refusal,
        // another point named.
        let spent = |kind: usize| {
            let mut next = match kind {
                0 => gave(moved.clone(), Vec::new()),
                1 => gave(Vec::new(), Vec::new()),
                _ => gave(Vec::new(), vec![point(1)]),
            };
            if kind == 1 {
                next.gave = Err(super::super::march::out_of_work());
            }
            next.out_of_work = true;
            next
        };
        for kind in 0..3 {
            let first = gave(
                vec![straight(
                    Vec3::new(0.0, 0.0, 0.5),
                    Vec3::new(0.02, 0.0, 1.0),
                )],
                vec![point(0)],
            );
            let said = asked_again(first, None, &within, 1e-7, |_, _, _| Ok(spent(kind)));
            assert_eq!(said, Err(out.clone()), "{kind}");
            // Asked again after a nothing: refused too; after a refusal:
            // that refusal.
            let nothing = asked_again(
                gave(Vec::new(), vec![point(0)]),
                Some(Ok(None)),
                &within,
                1e-7,
                |_, _, _| Ok(spent(kind)),
            );
            assert_eq!(nothing, Err(out.clone()), "{kind}");
            let refusal = Err(super::super::march::not_fitted());
            let refused = asked_again(
                gave(Vec::new(), vec![point(0)]),
                Some(refusal.clone()),
                &within,
                1e-7,
                |_, _, _| Ok(spent(kind)),
            );
            assert_eq!(refused, refusal, "{kind}");
        }
    }

    /// The count of the marcher's work is per question: an intersection
    /// asked again counts the evaluations its march took again, although
    /// it is found on the shelf; one met ahead of the asker counts
    /// nothing, and the asker's question for it counts it whole.
    #[test]
    fn a_question_counts_its_march_whether_marched_or_kept_and_not_when_met_ahead() {
        let roof = |lift: f64| {
            let mut ctrl = Vec::new();
            for i in 0..4 {
                for j in 0..4 {
                    let (x, y) = (f64::from(i), f64::from(j));
                    ctrl.push(Vec3::new(x, y, lift + 0.4 * (1.1 * x - 0.9 * y).psin()));
                }
            }
            Surface::Bezier(BezierPatch::new(3, 3, ctrl).unwrap())
        };
        let ball = Surface::Sphere(
            Sphere::new(Frame::WORLD.at(Vec3::new(1.4, 1.6, 0.3)).unwrap(), 0.9).unwrap(),
        );
        let within = Bbox3::from_points([Vec3::new(-1.0, -1.0, -2.0), Vec3::new(4.0, 4.0, 2.0)]);
        let tol = Tolerance::default();
        // (Surfaces of this test alone: nothing else puts them on the shelf.)
        let (first, second) = (roof(0.0137), roof(0.0291));
        let start = asked_here();
        let made = meet_surfaces(&first, &ball, &within, &tol);
        assert!(matches!(&made, Ok(SurfaceMeeting::Meets(m)) if !m.curves.is_empty()));
        let marched = asked_here() - start;
        assert!(marched > 100, "{marched}");
        // Asked again, either way round: found on the shelf, counted again.
        let _ = meet_surfaces(&ball, &first, &within, &tol);
        assert_eq!(asked_here() - start, 2 * marched);
        // Met ahead: kept, not counted; the asker's question counts it.
        let before = asked_here();
        let ahead = ahead_of_the_asker(|| meet_surfaces(&second, &ball, &within, &tol));
        assert_eq!(asked_here(), before);
        let asked = meet_surfaces(&second, &ball, &within, &tol);
        assert_eq!(format!("{asked:?}"), format!("{ahead:?}"));
        assert!(asked_here() - before > 100);
        // A pair with a closed form is not marched.
        let plane = Surface::Plane(crate::Plane::new(Frame::WORLD));
        let before = asked_here();
        let _ = meet_surfaces(&plane, &ball, &within, &tol);
        assert_eq!(asked_here(), before);
    }
}
