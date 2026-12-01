//! Temporary: writes the fixture of format version 79 with this commit's
//! `craft3d-cli`, as `crates/format/tests/versions.rs` says a fixture is
//! written, and prints the file (as hex) and what the same CLI says of it,
//! for a build server that hands back nothing but its log. Taken out
//! again once the fixture is in.
//!
//! Version 79 changes what a document without a cap on an entity's own
//! tolerance means (10 000 times the linear tolerance, 1000 before), so
//! its fixture imports a file that reads only under the new default: a
//! block 10 × 20 × 30 mm exported to STEP by the same CLI, one corner
//! moved 0.005 mm (5000 tolerances) in the file's text.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use std::path::PathBuf;
use std::process::{Command, Stdio};

#[test]
#[ignore = "run once by hand, to write the fixture of a new format version"]
fn write_the_fixture_of_format_version_79() {
    let fixtures = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../crates/format/tests/fixtures/versions");
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("write-fixture-79");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::copy(fixtures.join("v79.steps.json"), dir.join("v79.steps.json")).unwrap();
    let cli = |args: &[&str]| -> String {
        let output = Command::new(env!("CARGO_BIN_EXE_craft3d-cli"))
            .args(args)
            .current_dir(&dir)
            .stdin(Stdio::null())
            .output()
            .expect("the binary runs");
        let stdout = String::from_utf8(output.stdout).unwrap();
        let stderr = String::from_utf8(output.stderr).unwrap();
        assert!(output.status.success(), "{args:?}: {stdout}\n{stderr}");
        stdout
    };
    // The file the script imports.
    cli(&[
        "run",
        "--new",
        r#"{"units": "mm"}"#,
        "--cmd",
        "feature.block",
        "--params",
        r#"{"name": "Block", "size": ["10 mm", "20 mm", "30 mm"]}"#,
        "--cmd",
        "file.export",
        "--params",
        r#"{"path": "block.step"}"#,
    ]);
    let text = std::fs::read_to_string(dir.join("block.step")).unwrap();
    let moved = text.replacen("CARTESIAN_POINT('',(10.,", "CARTESIAN_POINT('',(10.005,", 1);
    assert_ne!(moved, text);
    std::fs::write(dir.join("loose.step"), moved).unwrap();
    let built = cli(&[
        "run",
        "--new",
        r#"{"units": "mm"}"#,
        "--script",
        "v79.steps.json",
        "--out",
        "v79.3dcraft",
    ]);
    let inspected = cli(&["run", "v79.3dcraft", "--cmd", "document.inspect"]);
    let checked = cli(&["run", "v79.3dcraft", "--cmd", "document.check"]);
    let bytes = std::fs::read(dir.join("v79.3dcraft")).unwrap();
    let hex: String = bytes.iter().map(|b| format!("{b:02x}")).collect();
    println!("FIXTURE-VERSION {}", cli(&["--version"]).trim());
    for line in built.lines() {
        println!("FIXTURE-BUILT {line}");
    }
    for line in checked.lines() {
        println!("FIXTURE-CHECK {line}");
    }
    println!("FIXTURE-BYTES {}", bytes.len());
    for chunk in hex.as_bytes().chunks(4000) {
        println!("FIXTURE-HEX {}", std::str::from_utf8(chunk).unwrap());
    }
    for line in inspected.lines() {
        // In pieces: a log line has a length it is cut at.
        for chunk in line.as_bytes().chunks(4000) {
            println!("FIXTURE-INSPECT {}", String::from_utf8_lossy(chunk));
        }
        println!("FIXTURE-INSPECT-END");
    }
}
