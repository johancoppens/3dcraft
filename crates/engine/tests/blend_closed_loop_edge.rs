//! A fillet or a chamfer whose border would run over a closed spline edge
//! of one span on its face is refused as running off that face
//! (`blend::rolling::stays_on`, proven by `certify::curves_apart`), never
//! built or refused for a reason found later (the review of the
//! consolidation of 2026-11-28, 5(a)). Such an edge comes from an
//! imported body: 3DCraft's own sketches cut a closed spline in two.
//!
//! The body is written here as STEP: a block 40 × 20 × 10 whose front face
//! (y = 0) is a planar bilinear B-spline patch, so that the edge between
//! it and the top face (z = 10) is blended by the rolling blend, with a
//! pocket 3 deep in the top face bounded by a closed cubic Bézier loop of
//! one span (its first and last control points one: its chord is a point)
//! near the line y = 2. A fillet of radius 2 or a chamfer of 2 along that
//! edge has its border on the top face along y = 2, and the loop dips
//! below that line (the closed form of its height, checked here). The
//! proof passed the loop over where it was measured from the start of a
//! piece of the border, and the blend went on: the body could not be
//! meshed (the top face's loops crossed), or a loop's point was found in
//! what the blend took. A fillet of radius 1, clear of the loop, is built,
//! with the volume of the closed form.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

mod common;

use common::plain::run;
use common::{session_in, workdir};
use craft3d_engine::Session;
use serde_json::{Value, json};
use std::f64::consts::PI;

/// The block with the pocket, but for the loop's control points (#306 to
/// #309 at z = 10, #316 to #319 at z = 7) and the end of the file.
const POCKET: &str = r"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('3DCraft model'),'2;1');
FILE_NAME('pocket.step','',(''),(''),'','3DCraft test','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));
ENDSEC;
DATA;
#1=APPLICATION_CONTEXT('core data for automotive mechanical design processes');
#2=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',
  2000,#1);
#3=PRODUCT_CONTEXT('',#1,'mechanical');
#4=PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');
#5=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));
#6=(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.));
#7=PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(0.017453292519943295),#6);
#8=DIMENSIONAL_EXPONENTS(0.,0.,0.,0.,0.,0.,0.);
#9=(CONVERSION_BASED_UNIT('DEGREE',#7) NAMED_UNIT(#8)
  PLANE_ANGLE_UNIT());
#10=(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT());
#11=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-6),#5,'distance_accuracy_value',
  'modelling tolerance');
#12=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#11))
  GLOBAL_UNIT_ASSIGNED_CONTEXT((#5,#9,#10)) REPRESENTATION_CONTEXT('3D',''));
#13=CARTESIAN_POINT('',(0.,0.,0.));
#14=VERTEX_POINT('',#13);
#15=CARTESIAN_POINT('',(0.,20.,0.));
#16=VERTEX_POINT('',#15);
#17=CARTESIAN_POINT('',(0.,0.,0.));
#18=DIRECTION('',(0.,1.,0.));
#19=VECTOR('',#18,1.);
#20=LINE('',#17,#19);
#21=EDGE_CURVE('',#14,#16,#20,.T.);
#22=ORIENTED_EDGE('',*,*,#21,.T.);
#23=CARTESIAN_POINT('',(40.,20.,0.));
#24=VERTEX_POINT('',#23);
#25=CARTESIAN_POINT('',(0.,20.,0.));
#26=DIRECTION('',(1.,0.,0.));
#27=VECTOR('',#26,1.);
#28=LINE('',#25,#27);
#29=EDGE_CURVE('',#16,#24,#28,.T.);
#30=ORIENTED_EDGE('',*,*,#29,.T.);
#31=CARTESIAN_POINT('',(40.,0.,0.));
#32=VERTEX_POINT('',#31);
#33=CARTESIAN_POINT('',(40.,0.,0.));
#34=DIRECTION('',(0.,1.,0.));
#35=VECTOR('',#34,1.);
#36=LINE('',#33,#35);
#37=EDGE_CURVE('',#32,#24,#36,.T.);
#38=ORIENTED_EDGE('',*,*,#37,.F.);
#39=CARTESIAN_POINT('',(0.,0.,0.));
#40=DIRECTION('',(1.,0.,0.));
#41=VECTOR('',#40,1.);
#42=LINE('',#39,#41);
#43=EDGE_CURVE('',#14,#32,#42,.T.);
#44=ORIENTED_EDGE('',*,*,#43,.F.);
#45=EDGE_LOOP('',(#22,#30,#38,#44));
#46=FACE_OUTER_BOUND('',#45,.T.);
#47=CARTESIAN_POINT('',(0.,0.,0.));
#48=DIRECTION('',(0.,0.,-1.));
#49=DIRECTION('',(0.,1.,0.));
#50=AXIS2_PLACEMENT_3D('',#47,#48,#49);
#51=PLANE('',#50);
#52=ADVANCED_FACE('',(#46),#51,.T.);
#53=CARTESIAN_POINT('',(0.,0.,10.));
#54=VERTEX_POINT('',#53);
#55=CARTESIAN_POINT('',(40.,0.,10.));
#56=VERTEX_POINT('',#55);
#57=CARTESIAN_POINT('',(0.,0.,10.));
#58=DIRECTION('',(1.,0.,0.));
#59=VECTOR('',#58,1.);
#60=LINE('',#57,#59);
#61=EDGE_CURVE('',#54,#56,#60,.T.);
#62=ORIENTED_EDGE('',*,*,#61,.T.);
#63=CARTESIAN_POINT('',(40.,20.,10.));
#64=VERTEX_POINT('',#63);
#65=CARTESIAN_POINT('',(40.,0.,10.));
#66=DIRECTION('',(0.,1.,0.));
#67=VECTOR('',#66,1.);
#68=LINE('',#65,#67);
#69=EDGE_CURVE('',#56,#64,#68,.T.);
#70=ORIENTED_EDGE('',*,*,#69,.T.);
#71=CARTESIAN_POINT('',(0.,20.,10.));
#72=VERTEX_POINT('',#71);
#73=CARTESIAN_POINT('',(0.,20.,10.));
#74=DIRECTION('',(1.,0.,0.));
#75=VECTOR('',#74,1.);
#76=LINE('',#73,#75);
#77=EDGE_CURVE('',#72,#64,#76,.T.);
#78=ORIENTED_EDGE('',*,*,#77,.F.);
#79=CARTESIAN_POINT('',(0.,0.,10.));
#80=DIRECTION('',(0.,1.,0.));
#81=VECTOR('',#80,1.);
#82=LINE('',#79,#81);
#83=EDGE_CURVE('',#54,#72,#82,.T.);
#84=ORIENTED_EDGE('',*,*,#83,.F.);
#85=EDGE_LOOP('',(#62,#70,#78,#84));
#86=FACE_OUTER_BOUND('',#85,.T.);
#87=CARTESIAN_POINT('',(0.,0.,10.));
#88=DIRECTION('',(0.,0.,1.));
#89=DIRECTION('',(1.,0.,0.));
#90=AXIS2_PLACEMENT_3D('',#87,#88,#89);
#91=PLANE('',#90);
#92=ADVANCED_FACE('',(#86,#315),#91,.T.);
#93=ORIENTED_EDGE('',*,*,#43,.T.);
#94=CARTESIAN_POINT('',(40.,0.,0.));
#95=DIRECTION('',(0.,0.,1.));
#96=VECTOR('',#95,1.);
#97=LINE('',#94,#96);
#98=EDGE_CURVE('',#32,#56,#97,.T.);
#99=ORIENTED_EDGE('',*,*,#98,.T.);
#100=ORIENTED_EDGE('',*,*,#61,.F.);
#101=CARTESIAN_POINT('',(0.,0.,0.));
#102=DIRECTION('',(0.,0.,1.));
#103=VECTOR('',#102,1.);
#104=LINE('',#101,#103);
#105=EDGE_CURVE('',#14,#54,#104,.T.);
#106=ORIENTED_EDGE('',*,*,#105,.F.);
#107=EDGE_LOOP('',(#93,#99,#100,#106));
#108=FACE_OUTER_BOUND('',#107,.T.);
#109=CARTESIAN_POINT('',(0.,0.,0.));
#110=DIRECTION('',(0.,-1.,0.));
#111=DIRECTION('',(1.,0.,0.));
#112=AXIS2_PLACEMENT_3D('',#109,#110,#111);
#113=PLANE('',#112);
#114=ADVANCED_FACE('',(#108),#305,.T.);
#115=CARTESIAN_POINT('',(0.,20.,0.));
#116=DIRECTION('',(0.,0.,1.));
#117=VECTOR('',#116,1.);
#118=LINE('',#115,#117);
#119=EDGE_CURVE('',#16,#72,#118,.T.);
#120=ORIENTED_EDGE('',*,*,#119,.T.);
#121=ORIENTED_EDGE('',*,*,#77,.T.);
#122=CARTESIAN_POINT('',(40.,20.,0.));
#123=DIRECTION('',(0.,0.,1.));
#124=VECTOR('',#123,1.);
#125=LINE('',#122,#124);
#126=EDGE_CURVE('',#24,#64,#125,.T.);
#127=ORIENTED_EDGE('',*,*,#126,.F.);
#128=ORIENTED_EDGE('',*,*,#29,.F.);
#129=EDGE_LOOP('',(#120,#121,#127,#128));
#130=FACE_OUTER_BOUND('',#129,.T.);
#131=CARTESIAN_POINT('',(0.,20.,0.));
#132=DIRECTION('',(0.,1.,0.));
#133=DIRECTION('',(0.,0.,1.));
#134=AXIS2_PLACEMENT_3D('',#131,#132,#133);
#135=PLANE('',#134);
#136=ADVANCED_FACE('',(#130),#135,.T.);
#137=ORIENTED_EDGE('',*,*,#105,.T.);
#138=ORIENTED_EDGE('',*,*,#83,.T.);
#139=ORIENTED_EDGE('',*,*,#119,.F.);
#140=ORIENTED_EDGE('',*,*,#21,.F.);
#141=EDGE_LOOP('',(#137,#138,#139,#140));
#142=FACE_OUTER_BOUND('',#141,.T.);
#143=CARTESIAN_POINT('',(0.,0.,0.));
#144=DIRECTION('',(-1.,0.,0.));
#145=DIRECTION('',(0.,0.,1.));
#146=AXIS2_PLACEMENT_3D('',#143,#144,#145);
#147=PLANE('',#146);
#148=ADVANCED_FACE('',(#142),#147,.T.);
#149=ORIENTED_EDGE('',*,*,#37,.T.);
#150=ORIENTED_EDGE('',*,*,#126,.T.);
#151=ORIENTED_EDGE('',*,*,#69,.F.);
#152=ORIENTED_EDGE('',*,*,#98,.F.);
#153=EDGE_LOOP('',(#149,#150,#151,#152));
#154=FACE_OUTER_BOUND('',#153,.T.);
#155=CARTESIAN_POINT('',(40.,0.,0.));
#156=DIRECTION('',(1.,0.,0.));
#157=DIRECTION('',(0.,1.,0.));
#158=AXIS2_PLACEMENT_3D('',#155,#156,#157);
#159=PLANE('',#158);
#160=ADVANCED_FACE('',(#154),#159,.T.);
#161=CLOSED_SHELL('',(#52,#92,#114,#136,#148,#160,#332,#341));
#162=MANIFOLD_SOLID_BREP('Block1',#161);
#163=ADVANCED_BREP_SHAPE_REPRESENTATION('Block1',(#162),#12);
#164=PRODUCT('Block1','Block1','',(#3));
#165=PRODUCT_DEFINITION_FORMATION('','',#164);
#166=PRODUCT_DEFINITION('design','',#165,#4);
#167=PRODUCT_DEFINITION_SHAPE('','',#166);
#168=SHAPE_DEFINITION_REPRESENTATION(#167,#163);
#169=PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,(#164));
#301=CARTESIAN_POINT('',(0.,0.,0.));
#302=CARTESIAN_POINT('',(0.,0.,10.));
#303=CARTESIAN_POINT('',(40.,0.,0.));
#304=CARTESIAN_POINT('',(40.,0.,10.));
#305=B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#301,#302),(#303,#304)),.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.);
#310=VERTEX_POINT('',#306);
#311=B_SPLINE_CURVE_WITH_KNOTS('',3,(#306,#307,#308,#309),.UNSPECIFIED.,.T.,.F.,(4,4),(0.,1.),.UNSPECIFIED.);
#312=EDGE_CURVE('',#310,#310,#311,.T.);
#313=ORIENTED_EDGE('',*,*,#312,.F.);
#314=EDGE_LOOP('',(#313));
#315=FACE_BOUND('',#314,.T.);
#320=VERTEX_POINT('',#316);
#321=B_SPLINE_CURVE_WITH_KNOTS('',3,(#316,#317,#318,#319),.UNSPECIFIED.,.T.,.F.,(4,4),(0.,1.),.UNSPECIFIED.);
#322=EDGE_CURVE('',#320,#320,#321,.T.);
#323=DIRECTION('',(0.,0.,-1.));
#324=VECTOR('',#323,3.);
#325=SURFACE_OF_LINEAR_EXTRUSION('',#311,#324);
#326=ORIENTED_EDGE('',*,*,#312,.T.);
#327=ORIENTED_EDGE('',*,*,#322,.F.);
#328=EDGE_LOOP('',(#326));
#329=FACE_BOUND('',#328,.T.);
#330=EDGE_LOOP('',(#327));
#331=FACE_BOUND('',#330,.T.);
#332=ADVANCED_FACE('',(#329,#331),#325,.T.);
#333=ORIENTED_EDGE('',*,*,#322,.T.);
#334=EDGE_LOOP('',(#333));
#335=FACE_OUTER_BOUND('',#334,.T.);
#336=CARTESIAN_POINT('',(0.,0.,7.));
#337=DIRECTION('',(0.,0.,1.));
#338=DIRECTION('',(1.,0.,0.));
#339=AXIS2_PLACEMENT_3D('',#336,#337,#338);
#340=PLANE('',#339);
#341=ADVANCED_FACE('',(#335),#340,.T.);
";

/// The STEP file of the block with a pocket bounded by the loop through
/// `p0`, `p1`, `p2` and `p0` again (in the top face's plane).
fn pocket_step([p0, p1, p2]: [[f64; 2]; 3]) -> String {
    let mut text = String::from(POCKET);
    text.push('\n');
    for (z, first) in [(10.0_f64, 306_u32), (7.0, 316)] {
        for (k, [x, y]) in (0_u32..).zip([p0, p1, p2, p0]) {
            let id = first + k;
            text.push_str(&format!("#{id}=CARTESIAN_POINT('',({x:?},{y:?},{z:?}));\n"));
        }
    }
    text.push_str("ENDSEC;\nEND-ISO-10303-21;\n");
    text
}

/// The loop's control points: `shape` scaled by `size` about `(x, 2)`.
fn loop_at(shape: [[f64; 2]; 3], size: f64, x: f64) -> [[f64; 2]; 3] {
    shape.map(|[dx, dy]| [x + dx * size, 2.0 + dy * size])
}

/// A teardrop whose vertex and middle (τ = 1/2) lie beyond the line
/// y = 2 and which dips across it near τ = 3/4.
const DIP: [[f64; 2]; 3] = [[0.0, 0.01], [0.1, 0.25], [-0.1, -0.2]];
/// The review's loop: symmetric, its vertex beyond the line, its middle
/// across it.
const DROP: [[f64; 2]; 3] = [[0.0, 0.6], [-1.0, -1.2], [1.0, -1.2]];

/// The height of the closed cubic Bézier loop through `p` at `τ`, by the
/// Bernstein polynomials.
fn height(p: [[f64; 2]; 3], t: f64) -> f64 {
    let s = 1.0 - t;
    let [p0, p1, p2] = p;
    p0[1] * (s * s * s + t * t * t) + 3.0 * s * t * (s * p1[1] + t * p2[1])
}

/// A session with the pocketed block imported (feature F1: its face 1 is
/// the top, face 2 the front).
fn imported(name: &str, points: [[f64; 2]; 3]) -> Session {
    let dir = workdir("blend-closed-loop", name);
    std::fs::write(dir.join("pocket.step"), pocket_step(points)).unwrap();
    let mut s = session_in(&dir);
    run(&mut s, "file.new", json!({"units": "mm"}));
    run(&mut s, "file.import", json!({"path": "pocket.step"}));
    s
}

/// The top face's edge along the front.
fn along_the_front() -> Value {
    json!([["F1:face(1)", "F1:face(2)"]])
}

/// What both blends say when their border runs over another edge of its
/// face (`Reason::FreeRunsOver`).
const RUNS_OVER: &str = "border runs off a face beside the edge across one of its other edges";

/// The loops dip below y = 2, where the border of a fillet of radius 2
/// and of a chamfer of 2 runs on the top face, and both are refused as
/// running over the loop, at three places along the edge (and the
/// review's loop at one).
#[test]
fn a_blend_whose_border_crosses_a_closed_loop_edge_is_refused_as_running_over_it() {
    for (shape, size, x) in [
        (DIP, 0.25, 10.6),
        (DIP, 0.25, 20.25),
        (DIP, 0.25, 30.33),
        (DROP, 0.05, 20.25),
    ] {
        let points = loop_at(shape, size, x);
        let lowest = (0..=1000)
            .map(|i| height(points, f64::from(i) / 1000.0))
            .fold(f64::INFINITY, f64::min);
        assert!(
            lowest < 2.0 - 0.01 * size,
            "{x}: the loop reaches down to {lowest}"
        );
        assert!(
            height(points, 0.0) > 2.0,
            "{x}: the vertex is beyond the border"
        );
        for (command, params) in [
            (
                "feature.fillet",
                json!({"edges": along_the_front(), "radius": 2}),
            ),
            (
                "feature.chamfer",
                json!({"edges": along_the_front(), "distance": 2}),
            ),
        ] {
            let mut s = imported(&format!("over-{x}-{size}"), points);
            let result = run(&mut s, command, params);
            assert_eq!(result["status"], "failed", "{command} at {x}: {result}");
            let error = result["error"].as_str().unwrap();
            assert!(
                error.contains(RUNS_OVER),
                "{command} at {x}, size {size}: {error}"
            );
        }
    }
}

/// A fillet of radius 1 keeps its border (y = 1) clear of the review's
/// loop (which keeps above y = 2 − 0.75 · 0.05) and is built, with the
/// volume of the closed form: the block, less the quarter round's
/// `(1 − π / 4) r²` along 40, less the pocket: 3 deep times the loop's
/// area, which is 3/10 of its control triangle's (Green's theorem over the
/// Bernstein polynomials, with the loop's first and last point one).
#[test]
fn a_fillet_clear_of_the_closed_loop_is_built_with_the_volume_of_the_closed_form() {
    let points = loop_at(DROP, 0.05, 20.25);
    let mut s = imported("clear", points);
    let result = run(
        &mut s,
        "feature.fillet",
        json!({"edges": along_the_front(), "radius": 1}),
    );
    assert_eq!(result["status"], "ok", "{result}");
    let [p0, p1, p2] = points;
    let triangle =
        0.5 * ((p1[0] - p0[0]) * (p2[1] - p0[1]) - (p1[1] - p0[1]) * (p2[0] - p0[0])).abs();
    let want = 40.0 * 20.0 * 10.0 - 40.0 * (1.0 - PI / 4.0) - 3.0 * 0.3 * triangle;
    let inspected = run(&mut s, "document.inspect", json!({}));
    let body = &inspected["bodies"][0];
    assert_eq!(body["valid"], true, "{body}");
    let volume = body["volume"].as_f64().unwrap();
    // The rolling blend's face is within a quarter of the tolerance (1e-6)
    // of the true round, whose area is 20 π: 1.6e-5 bounds the volume
    // between them.
    assert!((volume - want).abs() <= 2e-5, "{volume} against {want}");
}
