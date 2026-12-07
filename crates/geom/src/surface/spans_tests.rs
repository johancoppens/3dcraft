//! [`Surface::spans_nearest`], the search over a surface's spans, and
//! [`Surface::nearest_foot`], the foot the readers share (the nearer of the
//! projection's and the search's), against closed forms: on a strip wound
//! 60 turns (where [`Surface::project`] settles on another turn), beside
//! the poles of a rational spline sphere, past the border of a spline
//! sheet, and on both sides of the seam of a rational spline cylinder; at
//! scales 1e-3, 1 and 1e3, in the world's frame and a turned one. The shared
//! foot is never worse than the projection, and where the projection gives
//! the closed form's foot it is that foot, the same bits. And what they
//! promise on hostile input: an error or no foot, never a panic; a bound
//! on the search's work that holds, and a bound in force that runs out said
//! as an error, never as "no foot".

use super::project_sweep::{Knots, PLACES, Random, Shape, Sheet, allowed, cylinder, plane, sphere};
use super::{SPANS_MOST_EVALUATIONS, Surface, SurfaceFoot};
use crate::{GeomError, NurbsSurface, allowance};
use craft3d_math::{Frame, Portable, Vec3};

const SCALES: [f64; 3] = [1e-3, 1.0, 1e3];

/// A foot held to its contract: within the domain, its distance the
/// distance to the surface's point there.
fn held(surface: &Surface, found: Option<SurfaceFoot>, p: Vec3, what: &str) -> SurfaceFoot {
    let found = found.unwrap_or_else(|| panic!("{what}: no foot"));
    let ((u0, u1), (v0, v1)) = surface.domain();
    let (u, v) = found.at;
    assert!(
        (u0..=u1).contains(&u) && (v0..=v1).contains(&v),
        "{what}: {:?} outside the domain",
        found.at
    );
    assert!(found.distance.is_finite(), "{what}");
    assert_eq!(
        found.distance.to_bits(),
        surface.eval(u, v).distance(p).to_bits(),
        "{what}: the distance is not the foot's"
    );
    found
}

/// The search's foot, held to its contract.
fn foot(surface: &Surface, p: Vec3, what: &str) -> SurfaceFoot {
    let found = surface
        .spans_nearest(p)
        .unwrap_or_else(|e| panic!("{what}: {e}"));
    held(surface, found, p, what)
}

/// What the shared foot was against the projection, over a sweep.
#[derive(Default)]
struct Against {
    /// Cases where the projection gave the closed form's foot.
    projection_right: usize,
    /// Of those, the shared foot not the projection's, bit for bit.
    moved: usize,
}

/// The shared foot ([`Surface::nearest_foot`]), held to its contract and
/// never farther than the projection's; where the projection's lies within
/// `within` of the closed form `true_distance`, counted, and whether the
/// shared foot is that same foot, the same bits.
fn shared(
    surface: &Surface,
    p: Vec3,
    (true_distance, within): (f64, f64),
    what: &str,
    against: &mut Against,
) -> SurfaceFoot {
    let found = surface
        .nearest_foot(p)
        .unwrap_or_else(|e| panic!("{what}: {e}"));
    let found = held(surface, found, p, what);
    let own = surface.project(p).unwrap();
    let own_distance = surface.eval(own.0, own.1).distance(p);
    assert!(
        found.distance <= own_distance,
        "{what}: the shared foot {:e} is farther than the projection's {own_distance:e}",
        found.distance
    );
    if (own_distance - true_distance).abs() <= within {
        against.projection_right += 1;
        if (found.at.0.to_bits(), found.at.1.to_bits()) != (own.0.to_bits(), own.1.to_bits()) {
            against.moved += 1;
            println!(
                "MOVED {what}: the projection's foot {own:?} at {own_distance:e}, the shared one {:?} at {:e}",
                found.at, found.distance
            );
        }
    }
    found
}

// The strip wound 60 turns of `crates/topo/tests/wrong_turn.rs`: ruled
// (degree 1) across from radius 5 to 5.2, cubic along, 16 control points
// a turn on a helix of pitch 0.7.
const TURNS: usize = 60;
const PER_TURN: usize = 16;
const INNER: f64 = 5.0;
const OUTER: f64 = 5.2;
const PITCH: f64 = 0.7;

fn strip_frames(k: f64) -> [Frame; 2] {
    [
        Frame::WORLD,
        Frame::new(
            Vec3::new(3.0 * k, -2.0 * k, 1.5 * k),
            Vec3::new(0.3, -0.5, 0.8),
            Vec3::new(0.9, 0.4, 0.1),
        )
        .unwrap(),
    ]
}

fn strip(frame: &Frame, k: f64) -> Surface {
    let n = TURNS * PER_TURN;
    let row = |r: f64| {
        (0..n).map(move |i| {
            let turns = i as f64 / PER_TURN as f64;
            let (s, c) = (std::f64::consts::TAU * turns).psin_cos();
            frame.point(r * c * k, r * s * k, PITCH * turns * k)
        })
    };
    let mut knots = vec![0.0; 4];
    knots.extend((1..n - 3).map(|i| i as f64));
    knots.extend([(n - 3) as f64; 4]);
    let ctrl: Vec<Vec3> = row(INNER).chain(row(OUTER)).collect();
    Surface::Nurbs(
        NurbsSurface::new(
            1,
            3,
            vec![0.0, 0.0, 1.0, 1.0],
            knots,
            2,
            n,
            ctrl,
            vec![1.0; 2 * n],
        )
        .unwrap(),
    )
}

/// Points over the strip, `h` along its normal from its point at `(u, v)`
/// (`h` far below its curving's radius, about 225, and half its pitch):
/// the point's distance from the strip is `|h|`. The search and the shared
/// foot find it at every scale and frame, where the projection alone
/// misreads some by a turn; the search's work is within its bound.
#[test]
fn on_a_strip_wound_many_turns_it_finds_each_points_own_turn() {
    let span = (TURNS * PER_TURN - 3) as f64;
    let mut misread = 0;
    let mut tried = 0;
    let mut against = Against::default();
    for k in SCALES {
        let close = 1e-9 * k;
        for (f, frame) in strip_frames(k).iter().enumerate() {
            let surface = strip(frame, k);
            for (n, share) in [0.0, 0.11, 0.2371, 0.4, 0.5, 0.6133, 0.83, 1.0]
                .into_iter()
                .enumerate()
            {
                for (m, u) in [0.0, 0.43, 1.0].into_iter().enumerate() {
                    let v = share * span;
                    let h = [0.0, 0.02, -0.05][(n + m) % 3] * k;
                    let normal = surface.normal(u, v).unwrap();
                    let p = surface.eval(u, v) + normal * h;
                    let what =
                        format!("scale {k}, frame {f}, u {u}, v {share} of the span, h {h:e}");
                    let (searched, units) = allowance::measured(|| surface.spans_nearest(p));
                    let found = foot(&surface, p, &what);
                    // A function of the surface and the point alone.
                    assert_eq!(searched, Ok(Some(found)), "{what}");
                    tried += 1;
                    assert!(
                        (found.distance - h.abs()).abs() <= close,
                        "{what}: found {:e}",
                        found.distance
                    );
                    assert!(
                        units <= SPANS_MOST_EVALUATIONS as u64,
                        "{what}: {units} units"
                    );
                    let both = shared(&surface, p, (h.abs(), close), &what, &mut against);
                    assert!(
                        (both.distance - h.abs()).abs() <= close,
                        "{what}: shared {:e}",
                        both.distance
                    );
                    // The projection alone, for the case meant.
                    let (pu, pv) = surface.project(p).unwrap();
                    let read = surface.eval(pu, pv).distance(p);
                    if read > h.abs() + 0.1 * PITCH * k {
                        misread += 1;
                    }
                }
            }
        }
    }
    println!(
        "the projection misread {misread} of {tried} points by a tenth of a pitch or more; \
         of the {} it read right the shared foot moved {}",
        against.projection_right, against.moved
    );
    assert!(misread > 0, "the projection read every point right");
    assert_eq!(against.moved, 0);
}

/// The search of 7d8a22ba (piece 1), before it was told about poles: its
/// samples' places as now, the samples of a pole's row started from, no
/// nearest sample kept beside the starts. Kept for the tally below.
fn search_of_piece_one(surface: &Surface, p: Vec3) -> Option<f64> {
    let ((u0, u1), (v0, v1)) = surface.domain();
    let Surface::Nurbs(s) = surface else {
        return None;
    };
    let places = |knots: &[f64], lo: f64, hi: f64| -> Vec<f64> {
        let mut breaks = vec![lo];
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
        let mut out = Vec::new();
        for pair in breaks.windows(2) {
            out.push(pair[0]);
            out.push(0.5 * (pair[0] + pair[1]));
        }
        out.push(hi);
        out
    };
    let (mut us, mut vs) = (places(s.knots_u(), u0, u1), places(s.knots_v(), v0, v1));
    while us.len() * vs.len() > super::SPANS_SAMPLES {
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
    let at = |i: usize, j: usize| surface.eval(us[i], vs[j]).distance(p);
    let mut all = Vec::new();
    let mut lows = Vec::new();
    for i in 0..nu {
        for j in 0..nv {
            let d = at(i, j);
            all.push((d, i, j));
            let lowest = (i.saturating_sub(1)..=(i + 1).min(nu - 1)).all(|a| {
                (j.saturating_sub(1)..=(j + 1).min(nv - 1))
                    .all(|b| (a, b) == (i, j) || at(a, b) >= d)
            });
            if lowest {
                lows.push((d, i, j));
            }
        }
    }
    let order = |a: &(f64, usize, usize), b: &(f64, usize, usize)| {
        a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)).then(a.2.cmp(&b.2))
    };
    all.sort_by(order);
    lows.sort_by(order);
    let mut starts: Vec<(f64, usize, usize)> = all.iter().copied().take(4).collect();
    for low in lows.iter().take(32) {
        if !starts.iter().any(|s| (s.1, s.2) == (low.1, low.2)) {
            starts.push(*low);
        }
    }
    let mut nearest: Option<f64> = None;
    for &(d, i, j) in &starts {
        for d in [
            Some(d),
            surface
                .project_from(p, (us[i], vs[j]))
                .ok()
                .map(|(u, v)| surface.eval(u, v).distance(p)),
        ]
        .into_iter()
        .flatten()
        {
            if nearest.is_none_or(|n| d < n) {
                nearest = Some(d);
            }
        }
    }
    nearest
}

/// How one point was found, by five ways: the projection alone; the search
/// of piece 1 ([`search_of_piece_one`]); that search with the
/// projection's foot ((1) alone); the search now, told about poles ((2)
/// alone, [`Surface::spans_nearest`]); and the shared foot, both
/// ([`Surface::nearest_foot`]). Each distance is held never nearer than
/// the closed form `true_distance` (to `within`); counted exact where it
/// is within `within` of it.
#[derive(Default)]
struct Ways {
    cases: usize,
    exact: [usize; 5],
    /// The worst excess of the shared foot over the closed form.
    worst: f64,
}

impl Ways {
    fn add(
        &mut self,
        surface: &Surface,
        p: Vec3,
        (true_distance, within): (f64, f64),
        what: &str,
        against: &mut Against,
    ) {
        let own = surface.project(p).unwrap();
        let own = surface.eval(own.0, own.1).distance(p);
        let before = search_of_piece_one(surface, p).unwrap();
        let searched = foot(surface, p, what);
        let both = shared(surface, p, (true_distance, within), what, against);
        self.cases += 1;
        for (count, d) in self.exact.iter_mut().zip([
            own,
            before,
            before.min(own),
            searched.distance,
            both.distance,
        ]) {
            assert!(d >= true_distance - within, "{what}: {d:e}");
            if (d - true_distance).abs() <= within {
                *count += 1;
            }
        }
        let excess = both.distance - true_distance;
        if excess.abs() > within {
            self.worst = self.worst.max(excess);
            println!("SHORT {what}: the shared foot {excess:e} farther than the closed form");
        }
    }

    fn said(&self) -> String {
        format!(
            "of {}, exact by the projection {}, piece 1's search {}, with the projection (1) {}, \
             the search now (2) {}, both {}; the shared foot at worst {:e} farther",
            self.cases,
            self.exact[0],
            self.exact[1],
            self.exact[2],
            self.exact[3],
            self.exact[4],
            self.worst
        )
    }
}

/// Points beside the poles of a rational spline sphere (its meridian's
/// ends collapse to a point), out to ten degrees from them, lifted out or
/// in by up to a tenth of the radius, and the poles themselves: the
/// distance is `| |p − c| − r |`. The search of piece 1 started from the
/// pole's row and its descents stalled there (164 of these 2 520 cases
/// came back as the pole, up to 0.174 of the radius farther,
/// `docs/design/geometry.md` › *A foot found over the spans*). Now the
/// search starts beside the row, and the shared foot is never worse than
/// the projection (which a sphere's poles do not mislead): each finds
/// every case exactly.
#[test]
fn beside_a_pole_the_search_starts_beside_it_and_the_shared_foot_is_never_worse() {
    const LATITUDES: [f64; 14] = [
        90.0, 89.9999, 89.999, 89.99, 89.95, 89.9, 89.5, 89.0, 88.0, 80.0, -80.0, -89.9, -89.999,
        -90.0,
    ];
    let mut ways = Ways::default();
    let mut against = Against::default();
    for k in SCALES {
        for place in PLACES.iter().take(2) {
            let sheet = sphere(*place, k, (1.0, 1.0));
            let f = sheet.frame;
            for latitude in LATITUDES {
                for longitude in [0.0_f64, 37.0, 100.0, 181.0, 279.0, 359.9] {
                    for lift in [-0.1, -0.01, 0.0, 0.01, 0.1] {
                        let (sl, cl) = latitude.to_radians().psin_cos();
                        let (sa, ca) = longitude.to_radians().psin_cos();
                        let rho = k * (1.0 + lift);
                        let p = f.point(rho * cl * ca, rho * cl * sa, rho * sl);
                        let what = format!(
                            "scale {k}, {}, latitude {latitude}, longitude {longitude}, lift {lift}",
                            place.name
                        );
                        let true_distance = (p.distance(f.origin()) - k).abs();
                        let within = allowed(&sheet, p);
                        ways.add(
                            &sheet.surface,
                            p,
                            (true_distance, within),
                            &what,
                            &mut against,
                        );
                    }
                }
            }
        }
    }
    println!("beside a pole: {}", ways.said());
    assert_eq!(against.moved, 0);
    // Measured (Check 47879618659): piece 1's search 2 356 of 2 520.
    assert_eq!(ways.exact[3], ways.cases, "the search now: {}", ways.said());
    assert_eq!(ways.exact[4], ways.cases, "both: {}", ways.said());
}

// A fan wound many turns from a pole: the cone over the strip's inner
// helix from a point on its axis below it (degree 1 from the apex, whose
// row of control points is that one point, to the helix, cubic along: 60
// turns of 16 control points, pitch 0.7, radius 5).
const FAN_DROP: f64 = 3.0;

fn fan(frame: &Frame, k: f64) -> Surface {
    let n = TURNS * PER_TURN;
    let apex = frame.point(0.0, 0.0, -FAN_DROP * k);
    let mut ctrl = vec![apex; n];
    ctrl.extend((0..n).map(|i| {
        let turns = i as f64 / PER_TURN as f64;
        let (s, c) = (std::f64::consts::TAU * turns).psin_cos();
        frame.point(INNER * c * k, INNER * s * k, PITCH * turns * k)
    }));
    let mut knots = vec![0.0; 4];
    knots.extend((1..n - 3).map(|i| i as f64));
    knots.extend([(n - 3) as f64; 4]);
    Surface::Nurbs(
        NurbsSurface::new(
            1,
            3,
            vec![0.0, 0.0, 1.0, 1.0],
            knots,
            2,
            n,
            ctrl,
            vec![1.0; 2 * n],
        )
        .unwrap(),
    )
}

/// A face wound many turns that also has a pole (a thread's run-out
/// collapsed to a point, in the form of the cone over a helix of 60 turns
/// from a point of its axis): the projection's grid is coarser than a turn,
/// and near the pole every turn's rulings meet. Points on the fan at
/// shares 0.002 to 1 of the way from the pole to the helix, and lifted
/// along its normal by a hundredth of the gap between its turns there (far
/// below its curving's radius): the distance is the lift. Found exactly by
/// the projection alone, by piece 1's search, by each mend alone and by
/// both; both pinned as measured, "at least".
#[test]
fn on_a_fan_wound_many_turns_from_a_pole_the_shared_foot_finds_each_turn() {
    let span = (TURNS * PER_TURN - 3) as f64;
    let mut ways = Ways::default();
    let mut against = Against::default();
    let mut misread = 0;
    for k in SCALES {
        for (f, frame) in strip_frames(k).iter().enumerate() {
            let surface = fan(frame, k);
            for u in [0.002, 0.02, 0.1, 0.4, 1.0] {
                for (n, share) in [0.0, 0.11, 0.2371, 0.5, 0.6133, 0.83, 1.0]
                    .into_iter()
                    .enumerate()
                {
                    let v = share * span;
                    // The gap between turns at `u`: the pitch, scaled
                    // towards the pole.
                    let gap = u * PITCH * k;
                    let h = [0.0, 0.01, -0.01][n % 3] * gap;
                    let normal = surface.normal(u, v).unwrap();
                    let p = surface.eval(u, v) + normal * h;
                    let what =
                        format!("scale {k}, frame {f}, u {u}, v {share} of the span, h {h:e}");
                    let within = 1e-9 * k;
                    ways.add(&surface, p, (h.abs(), within), &what, &mut against);
                    let (pu, pv) = surface.project(p).unwrap();
                    if surface.eval(pu, pv).distance(p) > h.abs() + 0.1 * gap {
                        misread += 1;
                    }
                }
            }
        }
    }
    println!(
        "a fan wound from a pole: {}; the projection misread {misread} by a tenth of a gap or more",
        ways.said()
    );
    assert!(misread > 0, "the projection read every point right");
    assert_eq!(against.moved, 0);
    // Pinned as measured (Check 47886276338): at least so many exact.
    assert!(ways.exact[4] >= FAN_BOTH, "both: {}", ways.said());
}

/// The fan's cases the shared foot finds exactly, as measured (of 210:
/// the projection 72, piece 1's search 144, with the projection 144, the
/// search told about poles 150, both 150). Still short: 60 points within
/// 2 % of the way from the pole, where every turn's rulings converge (the
/// gap between turns there a fiftieth of the pitch and less); the descents
/// from beside the pole's row settle on other turns, up to 0.076 of the
/// scale farther.
const FAN_BOTH: usize = 150;

/// Points past the border of a plane spline sheet (bicubic, five spans
/// each way, its control points at the Greville abscissae so that its
/// parameters run evenly), over it and beside its corners: the nearest
/// point of the bounded sheet is the point of the rectangle nearest to the
/// point's own in the sheet's plane.
#[test]
fn past_the_domains_border_it_finds_the_borders_foot() {
    let mut random = Random(0x5BA2);
    let mut against = Against::default();
    for k in SCALES {
        for place in PLACES.iter().take(2) {
            let sheet = plane(
                *place,
                (2.0 * k, k),
                (3, 3),
                (4, 4),
                (Knots::Even, Knots::Even),
                false,
                &mut random,
            );
            let Shape::Plane { length, width } = sheet.shape else {
                panic!("a plane sheet")
            };
            let f = sheet.frame;
            for (x, y) in [
                (-0.3, 0.5),
                (1.4, 0.5),
                (0.5, -0.2),
                (0.5, 1.7),
                (-0.1, -0.1),
                (1.2, 1.3),
                (-2.0, 3.0),
                (0.37, 0.61),
                (0.0, 0.0),
                (1.0, 0.25),
            ] {
                for h in [-0.3, 0.0, 0.05] {
                    let (px, py, pz) = (x * length, y * width, h * width);
                    let p = f.point(px, py, pz);
                    let what = format!("scale {k}, {}, at ({x}, {y}), h {h}", place.name);
                    let near = f.point(px.clamp(0.0, length), py.clamp(0.0, width), 0.0);
                    let true_distance = p.distance(near);
                    let within = allowed(&sheet, p);
                    let found = foot(&sheet.surface, p, &what);
                    let both = shared(
                        &sheet.surface,
                        p,
                        (true_distance, within),
                        &what,
                        &mut against,
                    );
                    for d in [found.distance, both.distance] {
                        assert!(
                            (d - true_distance).abs() <= within,
                            "{what}: found {d:e}, the closed form {true_distance:e}"
                        );
                    }
                }
            }
        }
    }
    println!(
        "past a border: the shared foot moved off a right projection {} of {}",
        against.moved, against.projection_right
    );
    assert_eq!(against.moved, 0);
}

/// Points on both sides of the seam of a rational spline cylinder (its
/// rows close at angle 0, the domain's two ends), lifted out or in by a
/// fifth of the radius: the distance is `| ρ − r |`.
#[test]
fn at_a_closed_surfaces_seam_it_finds_the_foot_on_either_side() {
    let mut random = Random(0x5EA3);
    let mut against = Against::default();
    for k in SCALES {
        for place in PLACES.iter().take(2) {
            let sheet: Sheet = cylinder(
                *place,
                (k, 2.0 * k),
                1.0,
                3,
                4,
                Knots::Even,
                false,
                &mut random,
            );
            let f = sheet.frame;
            for angle in [0.0_f64, 1e-12, -1e-12, 1e-6, -1e-6, 0.01, -0.01, 0.3, -0.3] {
                for lift in [-0.2, 0.0, 0.2] {
                    for z in [0.0, 0.7, 2.0] {
                        let (s, c) = angle.psin_cos();
                        let rho = k * (1.0 + lift);
                        let p = f.point(rho * c, rho * s, z * k);
                        let what = format!(
                            "scale {k}, {}, angle {angle}, lift {lift}, z {z}",
                            place.name
                        );
                        let true_distance = (lift * k).abs();
                        let within = allowed(&sheet, p);
                        let found = foot(&sheet.surface, p, &what);
                        let both = shared(
                            &sheet.surface,
                            p,
                            (true_distance, within),
                            &what,
                            &mut against,
                        );
                        for d in [found.distance, both.distance] {
                            assert!(
                                (d - true_distance).abs() <= within,
                                "{what}: found {d:e}, the closed form {true_distance:e}"
                            );
                        }
                    }
                }
            }
        }
    }
    println!(
        "at a seam: the shared foot moved off a right projection {} of {}",
        against.moved, against.projection_right
    );
    assert_eq!(against.moved, 0);
}

/// An analytic surface's answer is its projection, the nearest point in
/// closed form (a plane's domain is unbounded, which the search over
/// spans could not sample), for the search and the shared foot alike.
#[test]
fn on_an_analytic_surface_it_is_the_closed_form() {
    let frame = Frame::new(
        Vec3::new(1.0, 2.0, -3.0),
        Vec3::new(0.3, -0.4, 1.0),
        Vec3::new(1.0, 0.27, -0.1),
    )
    .unwrap();
    let p = Vec3::new(4.0, -1.0, 2.5);
    for surface in [
        Surface::Plane(super::Plane::new(frame)),
        Surface::Cylinder(super::Cylinder::new(frame, 1.5).unwrap()),
        Surface::Sphere(super::Sphere::new(frame, 2.0).unwrap()),
        Surface::Torus(super::Torus::new(frame, 3.0, 0.5).unwrap()),
    ] {
        let at = surface.project(p).unwrap();
        let what = surface.kind();
        let found = foot(&surface, p, what);
        assert_eq!(found.at, at, "{what}");
        let both = held(&surface, surface.nearest_foot(p).unwrap(), p, what);
        assert_eq!(both, found, "{what}");
    }
}

/// Hostile input: a point that is not finite is an error; a surface
/// collapsed to a point (every border row a pole: no sample is started
/// from, the nearest sample is the foot), a domain a hair wide, knots
/// repeated into spans of no length, and a surface too far away for its
/// distances to be numbers give a foot or none, never a panic, and a foot
/// that comes back holds the contract.
#[test]
fn hostile_input_gives_an_error_or_no_foot_never_a_panic() {
    let sheet = plane(
        PLACES[1],
        (2.0, 1.0),
        (3, 3),
        (4, 4),
        (Knots::Even, Knots::Even),
        false,
        &mut Random(7),
    );
    for p in [
        Vec3::new(f64::NAN, 0.0, 0.0),
        Vec3::new(0.0, f64::INFINITY, 0.0),
        Vec3::new(0.0, 0.0, f64::NEG_INFINITY),
    ] {
        assert!(
            matches!(
                sheet.surface.spans_nearest(p),
                Err(GeomError::InvalidParameter(_))
            ),
            "{p:?}"
        );
        assert!(
            matches!(
                sheet.surface.nearest_foot(p),
                Err(GeomError::InvalidParameter(_))
            ),
            "{p:?}"
        );
    }
    let p = Vec3::new(0.3, 0.2, 0.9);
    // Collapsed to a point: every sample is that point.
    let c = Vec3::new(1.0, 1.0, 1.0);
    let point = Surface::Nurbs(
        NurbsSurface::new(
            2,
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            3,
            3,
            vec![c; 9],
            vec![1.0; 9],
        )
        .unwrap(),
    );
    let found = foot(&point, p, "collapsed");
    assert!((found.distance - p.distance(c)).abs() <= 1e-15, "{found:?}");
    let both = held(&point, point.nearest_foot(p).unwrap(), p, "collapsed");
    assert!((both.distance - p.distance(c)).abs() <= 1e-15, "{both:?}");
    // A domain 1e-300 wide, and a plane sheet whose knots repeat (spans of
    // no length), both the rectangle [0, 2] × [0, 1] over which the point
    // lies 0.9 high.
    let line = |n: usize| -> Vec<f64> { (0..n).map(|i| i as f64 / (n - 1) as f64).collect() };
    let flat = |knots: Vec<f64>, greville: Vec<f64>| {
        let n = greville.len();
        let ctrl: Vec<Vec3> = greville
            .iter()
            .flat_map(|x| line(3).into_iter().map(move |y| Vec3::new(2.0 * x, y, 0.0)))
            .collect();
        NurbsSurface::new(
            3,
            2,
            knots,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            n,
            3,
            ctrl,
            vec![1.0; 3 * n],
        )
        .unwrap()
    };
    let narrow = Surface::Nurbs(flat(
        vec![0.0, 0.0, 0.0, 0.0, 1e-300, 1e-300, 1e-300, 1e-300],
        vec![0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0],
    ));
    let repeated = Surface::Nurbs(flat(
        vec![0.0, 0.0, 0.0, 0.0, 0.5, 0.5, 0.5, 1.0, 1.0, 1.0, 1.0],
        // The Greville abscissae of those knots: a straight pace.
        vec![0.0, 1.0 / 6.0, 1.0 / 3.0, 0.5, 2.0 / 3.0, 5.0 / 6.0, 1.0],
    ));
    // The hair-wide domain's tangents overflow, so its descents end
    // short: a sample's foot, never nearer than the plane.
    let found = foot(&narrow, p, "narrow");
    assert!(found.distance >= 0.9 * (1.0 - 1e-15), "{found:?}");
    let both = held(&narrow, narrow.nearest_foot(p).unwrap(), p, "narrow");
    assert!(both.distance >= 0.9 * (1.0 - 1e-15), "{both:?}");
    let found = foot(&repeated, p, "repeated");
    assert!((found.distance - 0.9).abs() <= 1e-12, "{found:?}");
    // Every distance past what a number holds (a sheet 1e200 away: the
    // squares overflow): no foot.
    let far = Surface::Nurbs(
        NurbsSurface::new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            2,
            2,
            vec![
                Vec3::new(1e200, 0.0, 0.0),
                Vec3::new(1e200, 1.0, 0.0),
                Vec3::new(1e200, 0.0, 1.0),
                Vec3::new(1e200, 1.0, 1.0),
            ],
            vec![1.0; 4],
        )
        .unwrap(),
    );
    assert_eq!(far.spans_nearest(p), Ok(None));
    assert_eq!(far.nearest_foot(p), Ok(None));
}

/// The work: a bound in force that runs out before the search or during
/// it is an error, never "no foot", for the search and the shared foot;
/// within a bound that holds it, the answer is the one found without a
/// bound, bit for bit.
#[test]
fn a_bound_that_runs_out_is_an_error_and_one_that_holds_changes_nothing() {
    let surface = strip(&Frame::WORLD, 1.0);
    let span = (TURNS * PER_TURN - 3) as f64;
    let p = surface.eval(0.0, 0.11 * span);
    let free = surface.spans_nearest(p);
    assert!(matches!(free, Ok(Some(_))), "{free:?}");
    let (_, units) = allowance::measured(|| surface.spans_nearest(p));
    assert!(units <= SPANS_MOST_EVALUATIONS as u64, "{units}");
    // Before the search, and after its samples (more than a hundred).
    for bound in [0, 100] {
        let bounded = allowance::within(bound, || surface.spans_nearest(p));
        assert!(
            matches!(bounded, Err(GeomError::NoConvergence(_))),
            "{bound}: {bounded:?}"
        );
        let bounded = allowance::within(bound, || surface.nearest_foot(p));
        assert!(
            matches!(bounded, Err(GeomError::NoConvergence(_))),
            "{bound}: {bounded:?}"
        );
    }
    let held = allowance::within(SPANS_MOST_EVALUATIONS as u64 + 1, || {
        surface.spans_nearest(p)
    });
    assert_eq!(held, free);
}
