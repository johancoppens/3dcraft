//! Where a full turn touches itself on the axis, and the pieces that
//! answer to another piece's name (`kernel::revolve::revolve_feature`, the
//! developer's decisions of 2026-12-08).
//!
//! A full turn of a profile with a corner on the axis at which neither
//! curve is a line along the axis, or of a circle that touches the axis,
//! brings the profile round to meet itself in that point: the body touches
//! itself there. `revolve_feature` builds it (a whole circle cut at the
//! touch, as the same circle drawn as two arcs is built) and says where;
//! a partial turn never touches itself so. Held at three scales, on the
//! world plane and a tilted one, about the sketch's y axis and a slanted
//! axis off the origin, from either side, with a spline among the forms.
//! The faces a curve sweeps in pieces on one surface, and the pieces of a
//! rim cut at the axis, answer to the first piece's name.

// Test code: a failure in a helper is a failed test.
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;
mod revolve_support;

use common::{P, arc, circle, frames, line, polygon};
use craft3d_kernel::KernelError;
use craft3d_kernel::extrude::{Origin, Role};
use craft3d_kernel::profile::{Curve2, SketchCurve, Spline2, detect_profiles};
use craft3d_kernel::revolve::{Revolved, revolve, revolve_feature};
use craft3d_math::{Frame, Portable, Tolerance, Vec3};
use craft3d_topo::{check, mass_properties};
use revolve_support::{Axis, close, lathe, pappus, tolerance};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// What a full turn of a whole circle that touches the axis is refused
/// with by `revolve` (unchanged): the other callers of the kernel.
const CIRCLE_WORDS: &str = "the circle touches the axis, where the surface it sweeps would pinch into a point; keep it clear of the axis";

/// A slanted axis that does not pass through the sketch's origin, and the
/// sketch's own y axis.
fn axes(k: f64) -> [Axis; 2] {
    [
        Axis {
            point: [-2.0 * k, 0.5 * k],
            direction: [-1.0, 0.4],
        },
        Axis {
            point: [0.0, 0.0],
            direction: [0.0, 1.0],
        },
    ]
}

/// An arc counter-clockwise about `centre` from `a` to `b` in the axis's
/// own terms (rho across, h along).
fn lathe_arc(
    id: u64,
    axis: Axis,
    side: f64,
    centre: (f64, f64),
    a: (f64, f64),
    b: (f64, f64),
) -> SketchCurve {
    let p = |q: (f64, f64)| lathe(axis, side, q.0, q.1);
    if side < 0.0 {
        arc(id, p(centre), p(a), p(b))
    } else {
        arc(id, p(centre), p(b), p(a))
    }
}

fn knots(degree: usize, count: usize) -> Vec<f64> {
    let inner = count - degree - 1;
    let mut out = vec![0.0; degree + 1];
    out.extend((1..=inner).map(|i| i as f64 / (inner + 1) as f64));
    out.extend(vec![1.0; degree + 1]);
    out
}

/// A form of profile in the axis's terms at scale `k`: its curves, the
/// regions with their closed forms where it has them, and the heights
/// along the axis where a full turn of it touches itself.
struct Form {
    name: &'static str,
    curves: Vec<SketchCurve>,
    regions: Option<Vec<(f64, P)>>,
    pinches: Vec<f64>,
}

fn forms(axis: Axis, side: f64, k: f64) -> Vec<Form> {
    let at = |rho: f64, h: f64| lathe(axis, side, rho * k, h * k);
    let r = 2.0 * k;
    let disc = (PI * r * r, at(2.0, 0.0));
    vec![
        Form {
            name: "a circle that touches the axis",
            curves: vec![circle(1, at(2.0, 0.0), r)],
            regions: Some(vec![disc]),
            pinches: vec![0.0],
        },
        Form {
            name: "the same circle as two arcs",
            curves: vec![
                lathe_arc(1, axis, side, (r, 0.0), (2.0 * r, 0.0), (0.0, 0.0)),
                lathe_arc(2, axis, side, (r, 0.0), (0.0, 0.0), (2.0 * r, 0.0)),
            ],
            regions: Some(vec![disc]),
            pinches: vec![0.0],
        },
        Form {
            name: "a triangle on its tip",
            curves: polygon(1, 1, &[at(0.0, 0.0), at(2.0, -2.0), at(2.0, 2.0)]),
            regions: Some(vec![(4.0 * k * k, at(4.0 / 3.0, 0.0))]),
            pinches: vec![0.0],
        },
        Form {
            name: "a half disc with its corner on the axis (an arc that ends there)",
            curves: vec![
                lathe_arc(1, axis, side, (r, 0.0), (0.0, 0.0), (2.0 * r, 0.0)),
                line(2, at(4.0, 0.0), at(0.0, 0.0)),
            ],
            regions: Some(vec![(0.5 * PI * r * r, at(2.0, -8.0 / (3.0 * PI)))]),
            pinches: vec![0.0],
        },
        Form {
            name: "a spline from a corner on the axis",
            curves: vec![
                SketchCurve {
                    id: 1,
                    curve: Curve2::Spline(Spline2 {
                        degree: 3,
                        knots: knots(3, 5),
                        control: vec![
                            at(0.0, 0.0),
                            at(1.0, -2.0),
                            at(3.0, -2.5),
                            at(4.5, -1.0),
                            at(4.0, 0.5),
                        ],
                    }),
                },
                line(2, at(4.0, 0.5), at(2.0, 2.0)),
                line(3, at(2.0, 2.0), at(0.0, 0.0)),
            ],
            regions: None,
            pinches: vec![0.0],
        },
        Form {
            name: "a dart with two corners on the axis",
            curves: polygon(
                1,
                1,
                &[at(0.0, 0.0), at(2.0, 2.0), at(0.0, 4.0), at(1.0, 2.0)],
            ),
            regions: Some(vec![(2.0 * k * k, at(1.0, 2.0))]),
            pinches: vec![0.0, 4.0],
        },
        Form {
            name: "a cone, its side on the axis",
            curves: polygon(1, 1, &[at(0.0, 0.0), at(2.0, 0.0), at(0.0, 4.0)]),
            regions: Some(vec![(4.0 * k * k, at(2.0 / 3.0, 4.0 / 3.0))]),
            pinches: vec![],
        },
        Form {
            name: "a circle clear of the axis",
            curves: vec![circle(1, at(3.0, 0.0), r)],
            regions: Some(vec![(PI * r * r, at(3.0, 0.0))]),
            pinches: vec![],
        },
    ]
}

fn turned(
    curves: &[SketchCurve],
    plane: &Frame,
    axis: Axis,
    sweep: (f64, f64),
    tol: &Tolerance,
) -> Result<Revolved, KernelError> {
    let profiles = detect_profiles(curves, tol)?;
    revolve_feature(
        &profiles,
        plane,
        axis.point,
        axis.direction,
        sweep.0,
        sweep.1,
        tol,
    )
}

/// A point in the plane's space at height `h` (times `k`) on the axis.
fn on_axis(plane: &Frame, axis: Axis, side: f64, h: f64, k: f64) -> Vec3 {
    let p = lathe(axis, side, 0.0, h * k);
    plane.point(p[0], p[1], 0.0)
}

#[test]
fn a_full_turn_says_where_it_touches_itself_and_a_partial_turn_never_does() {
    for k in [1e-3, 1.0, 1e3] {
        let tol = tolerance(k);
        for plane in frames(k) {
            for axis in axes(k) {
                for side in [1.0, -1.0] {
                    for form in forms(axis, side, k) {
                        let what = format!("{} at {k}, side {side}, axis {axis:?}", form.name);
                        let made = turned(&form.curves, &plane, axis, (0.0, TAU), &tol)
                            .unwrap_or_else(|e| panic!("{what}: {e}"));
                        assert_eq!(check(&made.made.body, &tol), vec![], "{what}: a valid body");
                        let mut found: Vec<Vec3> = made.pinches.iter().map(|p| p.at).collect();
                        assert_eq!(found.len(), form.pinches.len(), "{what}: {found:?}");
                        for h in &form.pinches {
                            let want = on_axis(&plane, axis, side, *h, k);
                            let Some(i) = found.iter().position(|p| p.distance(want) <= 1e-9 * k)
                            else {
                                panic!("{what}: no point at {want:?} among {found:?}");
                            };
                            found.remove(i);
                        }
                        for pinch in &made.pinches {
                            let ids: Vec<u64> = form.curves.iter().map(|c| c.id).collect();
                            assert!(
                                pinch.curves.iter().all(|c| ids.contains(c)),
                                "{what}: {pinch:?}"
                            );
                        }
                        if let Some(regions) = &form.regions {
                            let mass = mass_properties(&made.made.body)
                                .unwrap_or_else(|e| panic!("{what}: {e}"));
                            let (volume, area) = pappus(&form.curves, regions, axis, TAU);
                            close(mass.volume, volume, 1e-10, &format!("{what}: volume"));
                            close(mass.area, area, 1e-10, &format!("{what}: area"));
                        }
                        // Short of a whole turn by more than the angular
                        // tolerance, and a quarter: no such point.
                        for sweep in [(0.0, FRAC_PI_2), (0.0, TAU - 1e-3)] {
                            let made = turned(&form.curves, &plane, axis, sweep, &tol)
                                .unwrap_or_else(|e| panic!("{what} {sweep:?}: {e}"));
                            assert_eq!(made.pinches, vec![], "{what} {sweep:?}");
                        }
                        // Within the angular tolerance of a whole turn it
                        // is one.
                        let near = turned(&form.curves, &plane, axis, (0.0, TAU - 5e-10), &tol)
                            .unwrap_or_else(|e| panic!("{what}: {e}"));
                        assert_eq!(near.pinches.len(), form.pinches.len(), "{what}");
                    }
                }
            }
        }
    }
}

/// The circle cut at the touch for a full turn is the body the same
/// circle drawn as two arcs gives: as many faces, edges and vertices, the
/// same volume and area, two vertices at the touch. `revolve` itself
/// still refuses the circle, in the same words.
#[test]
fn a_full_turn_of_a_circle_that_touches_the_axis_is_the_two_arcs_body() {
    for k in [1e-3, 1.0, 1e3] {
        let tol = tolerance(k);
        for plane in frames(k) {
            for axis in axes(k) {
                for side in [1.0, -1.0] {
                    let all = forms(axis, side, k);
                    let (one, two) = (&all[0], &all[1]);
                    let what = format!("at {k}, side {side}, axis {axis:?}");
                    let a = turned(&one.curves, &plane, axis, (0.0, TAU), &tol).unwrap();
                    let b = turned(&two.curves, &plane, axis, (0.0, TAU), &tol).unwrap();
                    let (a, b) = (&a.made.body, &b.made.body);
                    assert_eq!(
                        (a.faces.len(), a.edges.len(), a.vertices.len()),
                        (b.faces.len(), b.edges.len(), b.vertices.len()),
                        "{what}"
                    );
                    let (ma, mb) = (mass_properties(a).unwrap(), mass_properties(b).unwrap());
                    close(ma.volume, mb.volume, 1e-12, &what);
                    close(ma.area, mb.area, 1e-12, &what);
                    let touch = on_axis(&plane, axis, side, 0.0, k);
                    let at_touch = a
                        .vertices
                        .iter()
                        .filter(|v| v.point.distance(touch) <= 1e-9 * k)
                        .count();
                    assert_eq!(at_touch, 2, "{what}: a vertex for each side");
                    let profiles = detect_profiles(&one.curves, &tol).unwrap();
                    match revolve(
                        &profiles,
                        &plane,
                        axis.point,
                        axis.direction,
                        0.0,
                        TAU,
                        &tol,
                    ) {
                        Err(KernelError::UnsupportedCurve { id: 1, reason }) => {
                            assert_eq!(reason, CIRCLE_WORDS, "{what}");
                        }
                        other => panic!("{what}: {other:?}"),
                    }
                }
            }
        }
    }
}

/// For every face and edge that answers to another piece's name: that
/// piece is in the body with the same role and sources, and the two are
/// not the same entity.
fn wholes_are_there(made: &Revolved, what: &str) {
    let origins = &made.made.origins;
    assert_eq!(made.faces_whole.len(), origins.faces.len(), "{what}");
    assert_eq!(made.edges_whole.len(), origins.edges.len(), "{what}");
    for (list, wholes) in [
        (&origins.faces, &made.faces_whole),
        (&origins.edges, &made.edges_whole),
    ] {
        for (own, whole) in list.iter().zip(wholes) {
            let Some(whole) = *whole else { continue };
            assert_ne!(own.piece, whole, "{what}: {own:?}");
            assert!(
                list.iter()
                    .any(|o| o.role == own.role && o.sources == own.sources && o.piece == whole),
                "{what}: {own:?} answers to piece {whole}, which is not there"
            );
        }
    }
}

/// The (role, sources, own piece, piece it answers to) of every entity
/// that answers to another's name.
fn answering(origins: &[Origin], wholes: &[Option<u32>]) -> Vec<(Role, Vec<u64>, u32, u32)> {
    let mut out: Vec<_> = origins
        .iter()
        .zip(wholes)
        .filter_map(|(o, w)| w.map(|w| (o.role, o.sources.clone(), o.piece, w)))
        .collect();
    out.sort();
    out
}

#[test]
fn pieces_on_one_surface_answer_to_the_first_piece() {
    for k in [1e-3, 1.0, 1e3] {
        let tol = tolerance(k);
        let plane = frames(k)[1];
        for axis in axes(k) {
            for side in [1.0, -1.0] {
                let all = forms(axis, side, k);
                let what = |w: &str| format!("{w} at {k}, side {side}, axis {axis:?}");
                // A quarter turn of the circle that touches the axis: its
                // face and its two rims in halves, the second answering
                // to the first's name.
                let made = turned(&all[0].curves, &plane, axis, (0.0, FRAC_PI_2), &tol).unwrap();
                wholes_are_there(&made, &what("quarter circle"));
                assert_eq!(
                    answering(&made.made.origins.faces, &made.faces_whole),
                    vec![(Role::Side, vec![1], 1, 0)],
                    "{}",
                    what("quarter circle")
                );
                let mut edges = answering(&made.made.origins.edges, &made.edges_whole);
                edges.sort_by_key(|e| format!("{e:?}"));
                assert_eq!(
                    edges,
                    vec![
                        (Role::EndEdge, vec![1], 1, 0),
                        (Role::StartEdge, vec![1], 1, 0)
                    ],
                    "{}",
                    what("quarter circle")
                );
                // Both halves lie on the circle's horn torus.
                let (origin, along) = {
                    let p = plane.point(axis.point[0], axis.point[1], 0.0);
                    let l = axis.direction[0].phypot(axis.direction[1]);
                    (
                        p,
                        plane.vector(axis.direction[0] / l, axis.direction[1] / l, 0.0),
                    )
                };
                for face in &made.made.body.faces {
                    if let craft3d_geom::Surface::Nurbs(s) = &face.surface {
                        let (u, v) = s.domain();
                        for i in 0..5 {
                            for j in 0..5 {
                                let p = s.eval(
                                    u.0 + (u.1 - u.0) * f64::from(i) / 4.0,
                                    v.0 + (v.1 - v.0) * f64::from(j) / 4.0,
                                );
                                let d = p - origin;
                                let h = d.dot(along);
                                let rho = (d - along * h).length();
                                let off = (rho - 2.0 * k).phypot(h) - 2.0 * k;
                                assert!(off.abs() <= 1e-9 * k, "{}: {off}", what("torus"));
                            }
                        }
                    }
                }
                // A full turn of it: four faces on that torus, three
                // answering to the first; the rim in the sketch plane and
                // the one half a turn on in halves; the circle about the
                // axis at the far point in halves.
                let made = turned(&all[0].curves, &plane, axis, (0.0, TAU), &tol).unwrap();
                wholes_are_there(&made, &what("full circle"));
                assert_eq!(
                    answering(&made.made.origins.faces, &made.faces_whole),
                    vec![
                        (Role::Side, vec![1], 1, 0),
                        (Role::Side, vec![1], 2, 0),
                        (Role::Side, vec![1], 3, 0)
                    ],
                    "{}",
                    what("full circle")
                );
                // A full turn of the spline: its face in two halves, and
                // the circle its end off the axis sweeps (its start is on
                // the axis).
                let made = turned(&all[4].curves, &plane, axis, (0.0, TAU), &tol).unwrap();
                wholes_are_there(&made, &what("full spline"));
                assert_eq!(
                    answering(&made.made.origins.faces, &made.faces_whole),
                    vec![(Role::Side, vec![1], 1, 0)],
                    "{}",
                    what("full spline")
                );
                let lateral: Vec<_> = answering(&made.made.origins.edges, &made.edges_whole)
                    .into_iter()
                    .filter(|e| e.0 == Role::LateralEdge)
                    .collect();
                assert_eq!(lateral.len(), 1, "{}: {lateral:?}", what("full spline"));
                // Nothing in pieces: none.
                for (form, sweep) in [
                    (&all[7], (0.0, TAU)),
                    (&all[7], (0.0, 1.0)),
                    (&all[2], (0.0, TAU)),
                ] {
                    let made = turned(&form.curves, &plane, axis, sweep, &tol).unwrap();
                    assert!(
                        made.faces_whole
                            .iter()
                            .chain(&made.edges_whole)
                            .all(Option::is_none),
                        "{}",
                        what(form.name)
                    );
                }
            }
        }
    }
}

/// Hostile numbers never panic `revolve_feature`.
#[test]
fn hostile_numbers_are_errors() {
    let tol = tolerance(1.0);
    let profiles = detect_profiles(&[circle(1, [5.0, 0.0], 5.0)], &tol).unwrap();
    for (point, direction, from, to) in [
        ([f64::NAN, 0.0], [0.0, 1.0], 0.0, TAU),
        ([0.0, 0.0], [0.0, 0.0], 0.0, TAU),
        ([0.0, 0.0], [0.0, f64::INFINITY], 0.0, TAU),
        ([0.0, 0.0], [0.0, 1.0], 0.0, f64::NAN),
        ([0.0, 0.0], [0.0, 1.0], 0.0, 3.0 * TAU),
        ([0.0, 0.0], [0.0, 1.0], 1.0, 1.0),
        ([1e300, 0.0], [0.0, 1.0], 0.0, TAU),
    ] {
        // The test is that it returns at all.
        let _ = revolve_feature(&profiles, &Frame::WORLD, point, direction, from, to, &tol);
    }
    assert!(revolve_feature(&[], &Frame::WORLD, [0.0, 0.0], [0.0, 1.0], 0.0, TAU, &tol).is_err());
}
