//! The format promise (docs/file-formats.md › *The promise*): a `.3dcraft`
//! file written by any format version opens in every later build.
//!
//! `tests/fixtures/versions/` holds one file per format version, `vN.3dcraft`,
//! written by the build of 3DCraft that wrote version N, never by hand:
//! `craft3d-cli run --new '{"units": "mm"}' --script vN.steps.json --out
//! vN.3dcraft`, with the CLI built from the commit named in
//! `vN.expected.json` (`written_by`). The same file holds what that build's
//! `craft3d-cli info` said about the file (features, bodies, volumes):
//! `crates/engine/tests/format_versions.rs` holds today's regeneration to
//! it. Each script exercises what its version added.
//!
//! This file holds the files themselves: every version has one, none is
//! ever edited (a hash per file), and each opens and saves as the current
//! version. Raising `FORMAT_VERSION` fails here until the new version's
//! fixture is written by the new build and its hash added below; the
//! migration step is held by the crate itself (`migrate::STEPS` does not
//! compile without it).

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_format::{FORMAT_VERSION, MANIFEST_NAME, from_bytes, from_bytes_noted, to_bytes};
use serde_json::Value;
use std::path::PathBuf;

/// Per format version: the size and the FNV-1a hash of its fixture. A
/// fixture stands for the files people have on disk: it is never edited
/// or written again, so a line here never changes. A new format version
/// adds its line, with the fixture its own build wrote.
const FROZEN: &[(u32, usize, u64)] = &[
    (1, 1782, 0xa87da3fa4f701616),
    (2, 2328, 0x5127ab740203a1e8),
    (3, 6024, 0x8cc849deb528f771),
    (4, 6599, 0xb3266b3fa32508c7),
    (5, 6310, 0x36a7c0eefd9ee056),
    (6, 6796, 0xa34f24430e80ed65),
    (7, 4321, 0x9ba1a58e68c9d42b),
    (8, 11803, 0xd066a8bdefc861f3),
    (9, 4394, 0x693f7b867216d50e),
    (10, 7285, 0x4ecb49d0f2afbdd7),
    (11, 2344, 0x838a43eeb9737208),
    (12, 3579, 0xa405f45f1320f4e4),
    (13, 4800, 0x1b85a757bafde25e),
    (14, 3363, 0x74905f76a2a68089),
    (15, 3956, 0xa20b672f2a2b150e),
    (16, 4049, 0xf11d08097c891a21),
    (17, 2146, 0x4add1764866df9fe),
    (18, 5784, 0x754c0511ec8226b2),
    (19, 6098, 0x4012ebc780bfcba8),
    (20, 8445, 0x4993f05a148f855f),
    (21, 4243, 0x1120e54a06027084),
    (22, 3661, 0x3692c968f970ed7f),
    (23, 1946, 0x55e82651e2ee5a21),
    (24, 3024, 0xaf53333f2e2de6f5),
    (25, 11552, 0x7db0964d5a944bf4),
    (26, 3359, 0xd0f557bc7b687bf2),
    (27, 2398, 0x8b38052614ce3ebb),
    (28, 3754, 0x4e84caf0fe28ae0c),
    (29, 7092, 0x51e129004d0dd106),
    (30, 2752, 0x955394bf268677d2),
    (31, 1934, 0xb6e5_006e_c880_2b82),
    (32, 20985, 0x7cac_8232_bc2f_db69),
    (33, 12270, 0xefd1_57b4_1992_236f),
    (34, 15437, 0x8c57_99f0_242c_215a),
    (35, 5729, 0x4eff_69c6_547d_0ade),
    (36, 3746, 0xbaee_e754_2119_b864),
    (37, 13211, 0x7db4_10a2_b5de_1214),
    (38, 5964, 0xf092_36bc_a786_8304),
    (39, 3977, 0x825e_6e26_9f50_bd73),
    (40, 9676, 0x531c_6ab2_5a42_cf70),
    (41, 5038, 0x6c4b_2456_2e47_c219),
    (42, 5311, 0x00f9_f6ac_9583_b969),
    (43, 1956, 0x19d4_b3ec_3e7e_758f),
    (44, 4942, 0xe556_e09e_1024_03db),
    (45, 6602, 0xedfe_53c9_c96b_aa48),
    (46, 1760, 0xb86c_fb2c_d874_d5d6),
    (47, 3477, 0xea83_1465_b3b2_0ad7),
    (48, 3727, 0xb062_60cc_cc64_6028),
    (49, 11032, 0x3cce_9596_c521_0489),
    (50, 2432, 0x8778_28c2_a363_e5ed),
    (51, 11363, 0x6390_df3b_e9ed_e706),
    // An assembly, v52.3dcraftasm.
    (52, 14349, 0xf83b_1167_ad6e_0a3e),
    (53, 11471, 0x9f1c_c758_20e2_3979),
    (54, 3980, 0xac49_adfe_aacd_298e),
    (55, 4295, 0xb050_9801_7c2b_bb0b),
    (56, 3035, 0xa0d7_bba5_a23a_2778),
    (57, 8853, 0xd705_473e_f0da_51ba),
    // An assembly with a flexible subassembly and a linear coupling,
    // v58.3dcraftasm.
    (58, 27613, 0x742d_f7f7_9f5f_7b75),
    (59, 7395, 0x31e0_0443_3478_64ab),
    // A sheet-metal louvre bent out of a slot in a wall (a flange on a
    // cut-out's edge).
    (60, 8707, 0xd984_dc57_24bf_bf33),
    (61, 11079, 0x56dd_6431_5f65_3682),
    // A network quintic across (acrossDegree 5).
    (62, 13537, 0x7926_09b8_a310_cc27),
    // Who made and changed a feature (madeBy, lastChangedBy).
    (63, 1933, 0xda6d_3be2_d46b_5d4a),
    // A sheet-metal plate jogged across a flat (jogs), a wall and a hole
    // on its far side.
    (64, 7241, 0xb5f3_8e80_1abc_4f5d),
    // A sheet-metal panel with a wall and two formed louvres
    // (formed_louvres), one closed and up, one open and down.
    (65, 7845, 0xe7a4_3eda_4716_4089),
    (66, 3783, 0x425d_25d7_11cd_be5c),
    (67, 4031, 0x0c0d_edb4_6376_01dc),
    // A sheet-metal plate with a curved flange on its half-round top and a
    // collar round a hole (curved_flanges), under max_strain.
    (68, 5102, 0xb68e_f3bd_a11f_0fb4),
    // A periodic closed spline through points and one on control points,
    // and a closed one with periodic: false, each extruded (periodic).
    (69, 8469, 0x0bdd_b6c7_e128_6e6d),
    // A plate and a pipe united, one of the two edges between them rounded
    // by its own name, the other chamfered by its name with the face its
    // first distance is measured along (edges by their own names).
    (70, 7392, 0x5c20_6f0f_760b_7c39),
    // Two live splines with chord spacing: one through uneven points of a
    // line (which it is), one through points near an involute.
    (71, 10411, 0x2817_1d74_7408_006d),
    // Two sheets through grids of points, each spacing stored: one from a
    // table of heights times a variable at its default (even), cut into a
    // wedge, one given point by point with chord spacing.
    (72, 3819, 0xa940_8ffe_e049_d436),
    // A rod lofted through three circles, tipped at both ends: one tip
    // as long as a variable with the default fullness, one at the length
    // chosen over a place given with parabolas.
    (73, 4596, 0x92a7_c958_1a99_43b6),
    // The same rod tipped at both ends at places given as points in the
    // model: the end's at the tip itself, the start's on the end.
    (74, 4707, 0x0ce8_95ff_b006_7eec),
    // A plate drilled by a pin, with the notes pinned to it: one done by an
    // agent with a reply, an agent's open question on the hole's wall, one
    // whose face was deleted (detached), one on the body, one deleted.
    (75, 3743, 0x0692_a2de_10e4_c97b),
    // Two blocks whose upright edge is rounded with fades: one fading to
    // a point at its top over a variable, one at both ends, a point short
    // of its top.
    (76, 3077, 0x375c_0fa5_7663_6f05),
    // 77: written by craft3d-cli of e6aceb7f (debug, on the developer's
    // laptop): a plate 40 x 20 x 5 mm and two notes with replies after
    // their closing, kept with the note (one opened again).
    (77, 2528, 0x851e_f10e_8852_f2e5),
    // 78: written by craft3d-cli of ab290359 (8c9dd74b in the history
    // since its title was reworded, the same tree; the build of the workshop's
    // Check run 44747074632, by a test of that commit that printed the
    // file to its log): a block 40 x 30 x 20 mm cut by planes in one
    // feature, a roof by a datum plane, a point with a normal and the
    // block's own left face moved in, and a kept copy of it cut by the
    // base plane moved up, the side above kept.
    (78, 3770, 0xba69_a85d_2569_940a),
    // 79: written by craft3d-cli of 0c055f7a (the build of the workshop's
    // Check run 46717741184, by a test of that commit that printed the
    // file to its log): a block 10 x 20 x 30 mm read from a STEP file of
    // the same CLI whose first corner was moved 0.005 mm off its edges,
    // which reads only under the default cap of format 79 (10 000
    // tolerances), drilled by a pin.
    (79, 8086, 0x3bac_0f03_6f45_991e),
];

fn dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/versions")
}

/// The fixture's file: `vN.3dcraft`, or `vN.3dcraftasm` for a version
/// whose fixture is an assembly (version 52).
fn fixture_path(version: u32) -> PathBuf {
    let assembly = dir().join(format!("v{version}.3dcraftasm"));
    if assembly.is_file() {
        assembly
    } else {
        dir().join(format!("v{version}.3dcraft"))
    }
}

fn fixture(version: u32) -> Vec<u8> {
    let path = fixture_path(version);
    std::fs::read(&path).unwrap_or_else(|e| {
        panic!(
            "format version {version} has no fixture `{}` ({e}): write it with the build that \
             raised the version (see the top of this file)",
            path.display()
        )
    })
}

fn fnv1a(bytes: &[u8]) -> u64 {
    bytes.iter().fold(0xcbf2_9ce4_8422_2325, |hash, &byte| {
        (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3)
    })
}

/// The `format_version` the file's manifest says it has.
fn written_version(bytes: &[u8]) -> u64 {
    let entries = craft3d_zipstore::read_stored(bytes).unwrap();
    let manifest = entries.iter().find(|e| e.name == MANIFEST_NAME).unwrap();
    let value: Value = serde_json::from_slice(manifest.data).unwrap();
    value["format_version"].as_u64().unwrap()
}

#[test]
fn every_format_version_has_a_frozen_fixture() {
    let listed: Vec<u32> = FROZEN.iter().map(|(v, _, _)| *v).collect();
    let expected: Vec<u32> = (1..=FORMAT_VERSION).collect();
    assert_eq!(
        listed, expected,
        "FORMAT_VERSION is {FORMAT_VERSION}: every version from 1 to it needs a fixture written \
         by its own build and a line in FROZEN, and no other"
    );
    for &(version, size, hash) in FROZEN {
        let bytes = fixture(version);
        assert_eq!(
            (bytes.len(), fnv1a(&bytes)),
            (size, hash),
            "v{version}.3dcraft changed: a fixture stands for files on disk and is never edited"
        );
        assert_eq!(written_version(&bytes), u64::from(version), "v{version}");
        for part in ["steps", "expected"] {
            let path = dir().join(format!("v{version}.{part}.json"));
            assert!(path.is_file(), "{} is missing", path.display());
        }
    }
    // Nothing for a version this build does not know.
    let next = FORMAT_VERSION + 1;
    assert!(!dir().join(format!("v{next}.3dcraft")).exists());
    assert!(!dir().join(format!("v{next}.3dcraftasm")).exists());
}

#[test]
fn every_fixture_opens_and_saves_as_the_current_version() {
    for version in 1..=FORMAT_VERSION {
        let bytes = fixture(version);
        let (document, warnings) = from_bytes_noted(&bytes)
            .unwrap_or_else(|e| panic!("v{version}.3dcraft does not open: {e}"));
        // An assembly has no features of its own: its instances.
        assert!(
            !document.features.is_empty()
                || document
                    .assembly
                    .as_ref()
                    .is_some_and(|a| !a.instances.is_empty()),
            "v{version}"
        );
        // Only version 16 has something a later version reads differently:
        // its variable `floor`, a function since version 17.
        if version == 16 {
            assert_eq!(
                warnings,
                [
                    "variable `floor` renamed `floor_1`: `floor` is a function in expressions \
                  since format version 17"
                ],
            );
        } else {
            assert!(warnings.is_empty(), "v{version}: {warnings:?}");
        }
        let saved = to_bytes(&document).unwrap();
        assert_eq!(written_version(&saved), u64::from(FORMAT_VERSION));
        let reopened = from_bytes(&saved).unwrap();
        assert_eq!(reopened, document, "v{version} saved and reopened");
        // And saving that again gives the same bytes: nothing drifts.
        assert_eq!(to_bytes(&reopened).unwrap(), saved, "v{version}");
    }
}

#[test]
fn a_fixture_is_refused_by_a_build_that_knows_only_older_versions() {
    // What an older build says about a newer file, pinned on the newest
    // fixture with its version raised past what this build knows: the
    // promise does not run backwards, and the refusal says why.
    let bytes = fixture(FORMAT_VERSION);
    let entries = craft3d_zipstore::read_stored(&bytes).unwrap();
    let manifest = entries.iter().find(|e| e.name == MANIFEST_NAME).unwrap();
    let mut value: Value = serde_json::from_slice(manifest.data).unwrap();
    value["format_version"] = Value::from(FORMAT_VERSION + 1);
    let json = serde_json::to_vec(&value).unwrap();
    let error = craft3d_format::from_manifest_json(&json)
        .unwrap_err()
        .to_string();
    assert!(
        error.contains(&format!("format version {}", FORMAT_VERSION + 1))
            && error.contains("a newer 3DCraft is needed"),
        "{error}"
    );
}
