//! The `.3dcraft` format in memory: round trips, the exact text on disk,
//! and every way a file can be wrong.

// Helpers outside `#[test]` functions are test code too (clippy.toml only
// exempts the test functions themselves).
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_doc::{
    AngleUnit, Block, ConstraintKind, Cylinder, DistanceDirection, Document, EdgeRef, EntityId,
    Expr, Extrude, FeatureId, FeatureKind, LengthUnit, Sketch, SketchPlane, Sphere, Units,
    WorldPlane,
};
use craft3d_format::{
    FORMAT_VERSION, FormatError, MANIFEST_NAME, MAX_FILE_BYTES, MAX_MANIFEST_BYTES, from_bytes,
    from_manifest_json, to_bytes, to_manifest_json,
};
use craft3d_zipstore::{read_stored, write_stored};

fn exprs(values: [&str; 3]) -> [Expr; 3] {
    values.map(Expr::new)
}

/// One variable and one block: small enough to write its file out in full.
fn small() -> Document {
    let mut doc = Document::new(Units::default());
    doc.set_variable("width", "40 mm").unwrap();
    doc.add_feature(
        None,
        FeatureKind::Block(Block {
            position: exprs(["0 mm", "0 mm", "0 mm"]),
            size: exprs(["width", "width / 2", "10 mm"]),
            orientation: Default::default(),
        }),
    )
    .unwrap();
    doc
}

/// Every feature kind, variables (one of them a formula that does not
/// parse: it is stored all the same), a suppressed feature, a gap in the
/// ids and a rollback marker.
fn full(units: Units) -> Document {
    let mut doc = small();
    doc.units = units;
    doc.tolerance.linear = 2.5e-7;
    doc.tolerance.angular = 1e-10;
    doc.set_variable("half", "width / 2").unwrap();
    doc.set_variable("broken", "width +").unwrap();
    let pin = doc
        .add_feature(
            Some("Pin \u{2300}5"),
            FeatureKind::Cylinder(Cylinder {
                position: exprs(["half", "0 mm", "10 mm"]),
                radius: Expr::new("width / 8"),
                height: Expr::new("2 * half"),
                orientation: Default::default(),
            }),
        )
        .unwrap();
    let gone = doc
        .add_feature(
            None,
            FeatureKind::Sphere(Sphere {
                position: exprs(["0", "0", "0"]),
                radius: Expr::new("1 mm"),
            }),
        )
        .unwrap();
    doc.remove_feature(gone).unwrap();
    doc.add_feature(
        Some("Ball"),
        FeatureKind::Sphere(Sphere {
            position: exprs(["0 mm", "-half", "1e3 um"]),
            radius: Expr::new("\"quoted\" \\ and \n newline"),
        }),
    )
    .unwrap();
    doc.feature_mut(pin).unwrap().suppressed = true;
    doc.set_rollback(Some(pin)).unwrap();
    let profile = doc
        .add_feature(Some("Profile"), FeatureKind::Sketch(sketch()))
        .unwrap();
    doc.add_feature(
        Some("Body"),
        FeatureKind::Extrude(Extrude {
            sketch: profile,
            distance: Expr::new("-half"),
            symmetric: true,
            end: Default::default(),
            reversed: false,
        }),
    )
    .unwrap();
    doc.validate().unwrap();
    doc
}

/// A `.3dcraft` file around a manifest written by hand.
fn file_with(manifest: &str) -> Vec<u8> {
    write_stored(&[(MANIFEST_NAME, manifest.as_bytes())]).unwrap()
}

/// The version line of a manifest this build writes.
fn version_field() -> String {
    format!("\"format_version\": {FORMAT_VERSION}")
}

/// The manifest of [`small`] with one piece of text replaced.
fn edited(from: &str, to: &str) -> String {
    let json = to_manifest_json(&small()).unwrap();
    assert!(json.contains(from), "`{from}` is not in the manifest");
    json.replacen(from, to, 1)
}

/// `document` as a file of a version before 79 reads: without a cap on an
/// entity's own tolerance of its own, it is given the default it was
/// saved under, 1000 times its linear tolerance (`migrate::v78_to_v79`,
/// the developer's decision of 2026-12-01).
fn as_before_79(mut document: Document) -> Document {
    if document.tolerance.loosest.is_none() {
        document.tolerance.loosest = Some(1000.0 * document.tolerance.linear);
    }
    document
}

fn load_error(manifest: &str) -> FormatError {
    let from_file = from_bytes(&file_with(manifest)).unwrap_err();
    let direct = from_manifest_json(manifest.as_bytes()).unwrap_err();
    assert_eq!(from_file.to_string(), direct.to_string());
    from_file
}

#[test]
fn an_empty_document_round_trips() {
    for doc in [Document::new(Units::default()), Document::default()] {
        // `Document::default()` has next_feature_id 0; both are valid.
        assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    }
}

#[test]
fn a_document_with_everything_round_trips_in_every_unit() {
    for length in LengthUnit::ALL {
        for angle in [AngleUnit::Degree, AngleUnit::Radian] {
            let doc = full(Units { length, angle });
            let back = from_bytes(&to_bytes(&doc).unwrap()).unwrap();
            assert_eq!(back, doc, "{length:?} {angle:?}");
        }
    }
    // What the fixture is meant to contain.
    let doc = full(Units::default());
    let kinds: Vec<_> = doc.features.iter().map(|f| f.kind.type_name()).collect();
    assert_eq!(kinds, ["block", "cylinder", "sphere", "sketch", "extrude"]);
    assert!(doc.features[1].suppressed && !doc.features[0].suppressed);
    assert_eq!(doc.rollback, Some(FeatureId(2)));
    assert_eq!(doc.features[2].id, FeatureId(4), "ids are not reused");
    assert_eq!(doc.next_feature_id, 7);
    assert_eq!(doc.variables.len(), 3);
}

#[test]
fn saving_twice_gives_the_same_bytes() {
    let doc = full(Units::default());
    let bytes = to_bytes(&doc).unwrap();
    assert_eq!(bytes, to_bytes(&doc).unwrap());
    assert_eq!(bytes, to_bytes(&doc.clone()).unwrap());
    // And saving what was loaded changes nothing.
    assert_eq!(bytes, to_bytes(&from_bytes(&bytes).unwrap()).unwrap());
}

/// The on-disk shape, in full. A change here is a change of the file
/// format: is it a new optional field, or does it need a version bump and
/// a migration (AGENTS.md §8)?
#[test]
fn the_manifest_of_a_small_document_is_exactly_this() {
    let expected = r#"{
  "format": "3dcraft",
  "format_version": 79,
  "document": {
    "units": {
      "length": "mm",
      "angle": "deg"
    },
    "tolerance": {
      "linear": 1e-6,
      "angular": 1e-9
    },
    "variables": [
      {
        "name": "width",
        "expr": "40 mm"
      }
    ],
    "features": [
      {
        "id": 1,
        "name": "Block1",
        "suppressed": false,
        "kind": {
          "type": "block",
          "position": [
            "0 mm",
            "0 mm",
            "0 mm"
          ],
          "size": [
            "width",
            "width / 2",
            "10 mm"
          ],
          "orientation": {
            "axis": [
              "0",
              "0",
              "1"
            ],
            "angle": "0 deg"
          }
        }
      }
    ],
    "rollback": null,
    "next_feature_id": 2
  }
}
"#;
    assert_eq!(to_manifest_json(&small()).unwrap(), expected);
    assert_eq!(from_manifest_json(expected.as_bytes()).unwrap(), small());
}

#[test]
fn the_file_is_a_zip_with_one_stored_manifest() {
    let bytes = to_bytes(&small()).unwrap();
    let entries = read_stored(&bytes).unwrap();
    assert_eq!(entries.len(), 1);
    assert_eq!(entries[0].name, "manifest.json");
    assert_eq!(
        entries[0].data,
        to_manifest_json(&small()).unwrap().as_bytes()
    );
}

#[test]
fn the_other_feature_kinds_are_written_like_this() {
    let json = to_manifest_json(&full(Units {
        length: LengthUnit::Inch,
        angle: AngleUnit::Radian,
    }))
    .unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    let document = &value["document"];
    assert_eq!(
        document["units"],
        serde_json::json!({"length": "in", "angle": "rad"})
    );
    assert_eq!(
        document["features"][1],
        serde_json::json!({
            "id": 2, "name": "Pin \u{2300}5", "suppressed": true,
            "kind": {
                "type": "cylinder", "position": ["half", "0 mm", "10 mm"],
                "radius": "width / 8", "height": "2 * half",
                "orientation": {"axis": ["0", "0", "1"], "angle": "0 deg"}
            }
        })
    );
    assert_eq!(
        document["features"][2]["kind"],
        serde_json::json!({
            "type": "sphere", "position": ["0 mm", "-half", "1e3 um"],
            "radius": "\"quoted\" \\ and \n newline"
        })
    );
    assert_eq!(document["rollback"], serde_json::json!(2));
    // Expressions are the text the user wrote, even when it does not parse.
    assert_eq!(
        document["variables"][2],
        serde_json::json!({"name": "broken", "expr": "width +"})
    );
    for unit in LengthUnit::ALL {
        let doc = Document::new(Units {
            length: unit,
            angle: AngleUnit::Degree,
        });
        let json = to_manifest_json(&doc).unwrap();
        assert!(
            json.contains(&format!("\"length\": \"{}\"", unit.symbol())),
            "{json}"
        );
    }
}

#[test]
fn fields_that_are_optional_by_design_may_be_absent() {
    let without_rollback = edited("    \"rollback\": null,\n", "");
    assert_eq!(
        from_manifest_json(without_rollback.as_bytes()).unwrap(),
        small()
    );
    let without_suppressed = edited("        \"suppressed\": false,\n", "");
    assert_eq!(
        from_manifest_json(without_suppressed.as_bytes()).unwrap(),
        small()
    );
}

#[test]
fn every_other_field_is_required() {
    for (line, field) in [
        ("    \"next_feature_id\": 2\n", "next_feature_id"),
        ("        \"id\": 1,\n", "id"),
        ("        \"name\": \"Block1\",\n", "name"),
        ("          \"type\": \"block\",\n", "type"),
        ("      \"length\": \"mm\",\n", "length"),
        ("      \"linear\": 1e-6,\n", "linear"),
        ("        \"expr\": \"40 mm\"\n", "expr"),
    ] {
        // Removing a last line leaves a trailing comma on the one before.
        let mut json = edited(line, "");
        if !line.ends_with(",\n") {
            json = fix_trailing_commas(&json);
        }
        let error = load_error(&json);
        assert!(
            matches!(&error, FormatError::Shape { message, .. } if message.contains(field)),
            "{field}: {error}"
        );
    }
}

/// Removes a comma that is followed only by whitespace and a closing
/// bracket, which removing the last field of an object leaves behind.
fn fix_trailing_commas(json: &str) -> String {
    let mut out = String::new();
    let mut rest = json;
    while let Some(at) = rest.find(',') {
        let after = rest[at + 1..].trim_start();
        out.push_str(&rest[..at]);
        if !(after.starts_with('}') || after.starts_with(']')) {
            out.push(',');
        }
        rest = &rest[at + 1..];
    }
    out.push_str(rest);
    out
}

#[test]
fn a_newer_format_version_says_a_newer_3dcraft_is_needed() {
    let newer = FORMAT_VERSION + 1;
    let error = load_error(&edited(
        &version_field(),
        &format!("\"format_version\": {newer}"),
    ));
    assert!(matches!(
        error,
        FormatError::NewerVersion {
            file,
            supported: FORMAT_VERSION
        } if file == u64::from(newer)
    ));
    let text = error.to_string();
    assert!(
        text.contains(&format!("version {newer}"))
            && text.contains(&format!("version {FORMAT_VERSION}"))
            && text.contains("newer 3DCraft is needed"),
        "{text}"
    );
    // A newer file is likely to have fields this build does not know; the
    // version is what gets reported, not the fields.
    let newer = edited(
        &version_field(),
        &format!(
            "\"format_version\": {}, \"holograms\": []",
            FORMAT_VERSION + 1
        ),
    );
    assert!(matches!(
        load_error(&newer),
        FormatError::NewerVersion { file, .. } if file == u64::from(FORMAT_VERSION) + 1
    ));
    // Far beyond 32 bits.
    let huge = edited(&version_field(), "\"format_version\": 18446744073709551615");
    assert!(matches!(
        load_error(&huge),
        FormatError::NewerVersion { file: u64::MAX, .. }
    ));
}

#[test]
fn a_missing_or_unusable_format_version_is_an_error() {
    let missing = load_error(&edited(&format!("  {},\n", version_field()), ""));
    assert!(matches!(&missing, FormatError::BadVersion(_)), "{missing}");
    assert!(missing.to_string().contains("format_version"), "{missing}");
    assert!(missing.to_string().contains("missing"), "{missing}");
    for bad in ["0", "-1", "1.5", "\"1\"", "null", "[1]", "1e400"] {
        let json = edited(&version_field(), &format!("\"format_version\": {bad}"));
        let error = from_manifest_json(json.as_bytes()).unwrap_err();
        assert!(
            matches!(error, FormatError::BadVersion(_) | FormatError::Json(_)),
            "{bad}: {error}"
        );
    }
    let zero = load_error(&edited(&version_field(), "\"format_version\": 0"));
    assert!(matches!(zero, FormatError::BadVersion(_)), "{zero}");
}

#[test]
fn a_missing_or_wrong_format_name_is_an_error() {
    let missing = load_error(&edited("  \"format\": \"3dcraft\",\n", ""));
    assert!(matches!(&missing, FormatError::WrongFormat { found: None }));
    assert!(
        missing.to_string().contains("not a .3dcraft file")
            && missing.to_string().contains("no `format` field"),
        "{missing}"
    );
    let other = load_error(&edited("\"3dcraft\"", "\"photocraft\""));
    assert!(
        matches!(&other, FormatError::WrongFormat { found: Some(f) } if f == "\"photocraft\""),
        "{other}"
    );
    assert!(other.to_string().contains("\"photocraft\""), "{other}");
    assert!(other.to_string().contains("\"3dcraft\""), "{other}");
    for wrong in ["7", "null", "[\"3dcraft\"]", "\"3DCraft\"", "\"\""] {
        let error = load_error(&edited("\"3dcraft\"", wrong));
        assert!(
            matches!(error, FormatError::WrongFormat { found: Some(_) }),
            "{wrong}: {error}"
        );
    }
    // A hostile value does not end up in the message at full length.
    let long = format!("\"{}\"", "x".repeat(100_000));
    let error = load_error(&edited("\"3dcraft\"", &long));
    assert!(error.to_string().len() < 400, "{}", error.to_string().len());
    // Another program's manifest.json.
    assert!(matches!(
        load_error(r#"{"name": "my-extension", "version": "1.0"}"#),
        FormatError::WrongFormat { found: None }
    ));
}

#[test]
fn a_file_without_a_manifest_is_an_error() {
    let bytes = write_stored(&[("thumb.png", b"\x89PNG"), ("Manifest.json", b"{}")]).unwrap();
    let error = from_bytes(&bytes).unwrap_err();
    assert!(matches!(error, FormatError::MissingManifest), "{error}");
    assert!(error.to_string().contains("manifest.json"), "{error}");
    let empty = write_stored(&[]).unwrap();
    assert!(matches!(
        from_bytes(&empty),
        Err(FormatError::MissingManifest)
    ));
}

#[test]
fn invalid_json_is_an_error_with_a_position() {
    let error = load_error(&edited("\"variables\": [", "\"variables\": "));
    assert!(matches!(error, FormatError::Json(_)), "{error}");
    let error = load_error("{\n  \"format\": \"3dcraft\",\n  oops\n}");
    assert!(matches!(&error, FormatError::Json(_)), "{error}");
    let text = error.to_string();
    assert!(
        text.contains("not valid JSON") && text.contains("line 3"),
        "{text}"
    );
    for bad in [
        "",
        " ",
        "{",
        "nul",
        "{\"format\": \"3dcraft\",}",
        "\u{feff}{}",
    ] {
        assert!(matches!(load_error(bad), FormatError::Json(_)), "`{bad}`");
    }
    // Not UTF-8.
    assert!(matches!(
        from_manifest_json(b"{\"format\": \"\xFF\"}"),
        Err(FormatError::Json(_))
    ));
}

#[test]
fn json_that_is_not_an_object_is_an_error() {
    for other in ["[]", "7", "\"3dcraft\"", "null", "true"] {
        let error = load_error(other);
        assert!(
            matches!(error, FormatError::NotAnObject),
            "{other}: {error}"
        );
    }
}

#[test]
fn deeply_nested_json_is_an_error_not_a_stack_overflow() {
    let deep = "[".repeat(200_000);
    assert!(matches!(load_error(&deep), FormatError::Json(_)));
    let deep = format!(
        "{{\"format\": \"3dcraft\", \"format_version\": 1, \"document\": {}",
        "{\"a\":".repeat(100_000)
    );
    assert!(matches!(load_error(&deep), FormatError::Json(_)));
}

#[test]
fn wrong_types_are_errors_that_say_where() {
    let cases: [(&str, &str, &str, &str); 12] = [
        (
            "\"id\": 1",
            "\"id\": \"one\"",
            "document.features[0]",
            "u64",
        ),
        ("\"id\": 1", "\"id\": -1", "document.features[0]", "u64"),
        ("\"id\": 1", "\"id\": 1.5", "document.features[0]", "u64"),
        (
            "\"suppressed\": false",
            "\"suppressed\": 0",
            "document.features[0]",
            "boolean",
        ),
        (
            "\"type\": \"block\"",
            "\"type\": \"wedge\"",
            "document.features[0].kind",
            "unknown variant `wedge`",
        ),
        (
            "\"width / 2\",\n",
            "",
            "document.features[0].kind",
            "length 2",
        ),
        (
            "\"width / 2\"",
            "20",
            "document.features[0].kind",
            "expected a string",
        ),
        (
            "\"length\": \"mm\"",
            "\"length\": \"furlong\"",
            "document.units",
            "unknown variant `furlong`",
        ),
        (
            "\"linear\": 1e-6",
            "\"linear\": \"tight\"",
            "document.tolerance",
            "f64",
        ),
        (
            "\"expr\": \"40 mm\"",
            "\"expr\": 40",
            "document.variables[0]",
            "expected a string",
        ),
        (
            "\"rollback\": null",
            "\"rollback\": \"Block1\"",
            "document",
            "u64",
        ),
        (
            "\"next_feature_id\": 2",
            "\"next_feature_id\": []",
            "document",
            "u64",
        ),
    ];
    for (from, to, path, message) in cases {
        let error = load_error(&edited(from, to));
        assert!(
            matches!(&error, FormatError::Shape { path: p, message: m } if p == path && m.contains(message)),
            "{from} -> {to}: {error:?}"
        );
        assert!(error.to_string().contains(path), "{error}");
    }
    // The whole document, or a list, of the wrong type.
    let json = r#"{"format": "3dcraft", "format_version": 1, "document": []}"#;
    assert!(matches!(
        load_error(json),
        FormatError::Shape { path, .. } if path == "document"
    ));
    let json = r#"{"format": "3dcraft", "format_version": 1}"#;
    assert!(matches!(
        load_error(json),
        FormatError::Shape { path, message } if path.is_empty() && message.contains("document")
    ));
    let error = load_error(&edited("\"variables\": [", "\"variables\": 3, \"x\": ["));
    assert!(matches!(error, FormatError::Shape { .. }), "{error}");
}

#[test]
fn an_unknown_field_is_an_error_at_every_level() {
    let cases = [
        ("\"format\":", "\"author\": \"me\", \"format\":", ""),
        ("\"units\":", "\"sketches\": [], \"units\":", "document"),
        (
            "\"length\":",
            "\"mass\": \"kg\", \"length\":",
            "document.units",
        ),
        (
            "\"linear\":",
            "\"chordal\": 0.1, \"linear\":",
            "document.tolerance",
        ),
        (
            "\"expr\":",
            "\"comment\": \"\", \"expr\":",
            "document.variables[0]",
        ),
        (
            "\"id\":",
            "\"colour\": \"red\", \"id\":",
            "document.features[0]",
        ),
        (
            "\"size\":",
            "\"chamfer\": \"1 mm\", \"size\":",
            "document.features[0].kind",
        ),
    ];
    for (from, to, path) in cases {
        let error = load_error(&edited(from, to));
        assert!(
            matches!(&error, FormatError::Shape { path: p, message } if p == path && message.contains("unknown field")),
            "{to}: {error:?}"
        );
    }
    // A parameter of another feature kind is unknown too.
    let error = load_error(&edited("\"size\":", "\"radius\": \"1 mm\", \"size\":"));
    assert!(matches!(error, FormatError::Shape { .. }), "{error}");
}

#[test]
fn extra_zip_entries_are_ignored() {
    let manifest = to_manifest_json(&small()).unwrap();
    let bytes = write_stored(&[
        ("thumb.png", b"\x89PNG not really"),
        (MANIFEST_NAME, manifest.as_bytes()),
        ("blobs/0123abcd.zst", &[0; 64]),
        ("notes/manifest.json", b"not the manifest"),
    ])
    .unwrap();
    assert_eq!(from_bytes(&bytes).unwrap(), small());
}

#[test]
fn a_document_that_breaks_the_models_rules_is_rejected() {
    // Two features with the same id, written by hand.
    let duplicate_ids = r#"{
      "format": "3dcraft",
      "format_version": 1,
      "document": {
        "units": {"length": "mm", "angle": "deg"},
        "tolerance": {"linear": 1e-6, "angular": 1e-9},
        "variables": [],
        "features": [
          {"id": 1, "name": "A", "kind": {"type": "sphere", "position": ["0", "0", "0"], "radius": "1 mm"}},
          {"id": 1, "name": "B", "kind": {"type": "sphere", "position": ["0", "0", "0"], "radius": "2 mm"}}
        ],
        "next_feature_id": 2
      }
    }"#;
    let error = load_error(duplicate_ids);
    assert!(matches!(error, FormatError::InvalidDocument(_)), "{error}");
    let text = error.to_string();
    assert!(
        text.contains("two features have the id F1") && text.contains("manifest.json"),
        "{text}"
    );
    // The same file with distinct ids is fine: the test tests the ids.
    let distinct = duplicate_ids
        .replacen(
            "{\"id\": 1, \"name\": \"B\"",
            "{\"id\": 2, \"name\": \"B\"",
            1,
        )
        .replace("\"next_feature_id\": 2", "\"next_feature_id\": 3");
    assert_eq!(
        from_manifest_json(distinct.as_bytes())
            .unwrap()
            .features
            .len(),
        2
    );

    for (from, to) in [
        ("\"next_feature_id\": 2", "\"next_feature_id\": 1"),
        ("\"rollback\": null", "\"rollback\": 9"),
        ("\"linear\": 1e-6", "\"linear\": 0"),
        ("\"linear\": 1e-6", "\"linear\": -1e-6"),
        ("\"name\": \"Block1\"", "\"name\": \"\""),
        ("\"name\": \"width\"", "\"name\": \"mm\""),
        ("\"id\": 1", "\"id\": 0"),
    ] {
        let error = load_error(&edited(from, to));
        assert!(
            matches!(error, FormatError::InvalidDocument(_)),
            "{to}: {error}"
        );
    }
}

/// A file saved before 2026-10-15 may hold any positive linear tolerance
/// (`file.new` took 1e-300): it is read as the nearer end of the range a
/// document may have, and one within the range as it is. A document with
/// one outside the range is not saved.
#[test]
fn a_tolerance_outside_the_range_is_read_as_its_nearer_end() {
    let doc = small();
    let manifest = to_manifest_json(&doc).unwrap();
    let mut value: serde_json::Value = serde_json::from_str(&manifest).unwrap();
    for (written, read) in [
        (1e-300, 1e-12),
        (5e-13, 1e-12),
        (1e-12, 1e-12),
        (3.5e-7, 3.5e-7),
        (1e3, 1e3),
        (2.5e4, 1e3),
        (1e300, 1e3),
    ] {
        value["document"]["tolerance"]["linear"] = written.into();
        let bytes = serde_json::to_vec(&value).unwrap();
        let loaded = from_manifest_json(&bytes).unwrap();
        assert_eq!(loaded.tolerance.linear, read, "{written}");
        assert_eq!(loaded.tolerance.angular, doc.tolerance.angular);
        // Said so where it changed, and only there.
        let (noted, warnings) = craft3d_format::from_manifest_json_noted(&bytes).unwrap();
        assert_eq!(noted, loaded);
        if written == read {
            assert_eq!(warnings, Vec::<String>::new(), "{written}");
        } else {
            assert_eq!(
                warnings,
                [format!(
                    "tolerance {written:e} mm read as {read:e} mm (outside 1e-12..1e3)"
                )],
                "{written}"
            );
        }
    }
    for bad in [0.0, -1.0] {
        value["document"]["tolerance"]["linear"] = bad.into();
        let bytes = serde_json::to_vec(&value).unwrap();
        assert!(from_manifest_json(&bytes).is_err(), "{bad}");
    }
    let mut far = small();
    far.tolerance.linear = 1e-300;
    assert!(matches!(to_bytes(&far), Err(FormatError::CannotSave(_))));
}

#[test]
fn a_document_that_breaks_the_rules_is_not_saved() {
    let mut doc = small();
    doc.tolerance.linear = f64::NAN;
    let error = to_bytes(&doc).unwrap_err();
    assert!(matches!(error, FormatError::CannotSave(_)), "{error}");
    assert!(error.to_string().contains("cannot be saved"), "{error}");
    let mut doc = small();
    doc.rollback = Some(FeatureId(99));
    assert!(matches!(
        to_manifest_json(&doc),
        Err(FormatError::CannotSave(_))
    ));
}

#[test]
fn a_step_or_stl_file_opened_as_a_document_says_what_it_is() {
    let step = b"ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\nENDSEC;\n";
    let bom = [&[0xef, 0xbb, 0xbf][..], b"  \n", step].concat();
    for bytes in [&step[..], &bom] {
        let error = from_bytes(bytes).unwrap_err();
        assert!(matches!(error, FormatError::Foreign { .. }), "{error}");
        assert!(error.to_string().contains("STEP"), "{error}");
        assert!(error.to_string().contains("file.import"), "{error}");
    }
    let stl = b"solid part\n  facet normal 0 0 1\n    outer loop\n";
    let error = from_bytes(stl).unwrap_err();
    assert!(error.to_string().contains("STL"), "{error}");
    // A word that merely starts like one is still just not a ZIP archive.
    let error = from_bytes(b"solidly not a mesh").unwrap_err();
    assert!(matches!(error, FormatError::Zip(_)), "{error}");
}

/// The other files a person may try to open as a document say what they
/// are, not that they are a broken ZIP archive (2026-11-04: `craft3d-cli
/// info part.stl` on a binary STL of 3DCraft's own said "no
/// end-of-central-directory record").
#[test]
fn meshes_drawings_and_pictures_opened_as_a_document_say_what_they_are() {
    let mut stl = vec![0_u8; 80];
    stl.extend_from_slice(&2_u32.to_le_bytes());
    stl.extend_from_slice(&[0; 100]);
    let mut three_mf = b"PK\x03\x04".to_vec();
    three_mf.extend_from_slice(b"\x14\0\0\0\x08\x003D/3dmodel.model deflated...");
    let stored_3mf = write_stored(&[("3D/3dmodel.model", b"<model/>".as_slice())]).unwrap();
    let fcstd = write_stored(&[("Document.xml", b"<Document/>".as_slice())]).unwrap();
    let obj = b"# 3DCraft\no Part\nv 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n";
    let dxf = b"  0\nSECTION\n  2\nHEADER\n";
    let svg = b"<?xml version=\"1.0\"?>\n<svg xmlns=\"http://www.w3.org/2000/svg\"></svg>";
    let png = b"\x89PNG\r\n\x1a\n\0\0\0\rIHDR";
    let cases: [(&[u8], &str); 8] = [
        (&stl, "STL"),
        (&three_mf, "3MF"),
        (&stored_3mf, "3MF"),
        (&fcstd, "FreeCAD"),
        (obj, "OBJ"),
        (dxf, "DXF"),
        (svg, "SVG"),
        (png, "PNG"),
    ];
    for (bytes, kind) in cases {
        let error = from_bytes(bytes).unwrap_err();
        assert!(
            matches!(error, FormatError::Foreign { .. }),
            "{kind}: {error}"
        );
        assert!(error.to_string().contains(kind), "{kind}: {error}");
    }
    // A binary STL whose count does not match its size is not one.
    let error = from_bytes(&stl[..120]).unwrap_err();
    assert!(matches!(error, FormatError::Zip(_)), "{error}");
}

/// A ZIP archive is told by its signature before a binary STL is told by
/// its size: an archive whose length happens to be 84 bytes plus 50 per
/// the number at bytes 80 to 84 is still the archive it is.
#[test]
fn an_archive_the_size_of_a_binary_stl_is_the_archive() {
    let stl_sized = |entry: &[u8]| {
        let mut bytes = b"PK\x03\x04\x14\0\0\0\0\0".to_vec();
        bytes.extend_from_slice(entry);
        bytes.resize(80, b' ');
        bytes.extend_from_slice(&1_u32.to_le_bytes());
        bytes.resize(84 + 50, 0);
        bytes
    };
    let fcstd = stl_sized(b"Document.xml");
    let error = from_bytes(&fcstd).unwrap_err();
    assert!(error.to_string().contains("FreeCAD"), "{error}");
    let three_mf = stl_sized(b"3D/3dmodel.model");
    let error = from_bytes(&three_mf).unwrap_err();
    assert!(error.to_string().contains("3MF"), "{error}");
    // An archive of something else is a broken or foreign archive, not a
    // mesh.
    let other = stl_sized(b"readme.txt");
    let error = from_bytes(&other).unwrap_err();
    assert!(matches!(error, FormatError::Zip(_)), "{error}");
}

#[test]
fn a_command_script_opened_as_a_document_says_how_to_run_it() {
    for script in [
        &b"[\n [\"variable.set\", {\"name\": \"w\", \"expr\": \"40 mm\"}]\n]"[..],
        b"[{\"command\": \"feature.block\", \"params\": {}}]",
    ] {
        let error = from_bytes(script).unwrap_err();
        assert!(matches!(error, FormatError::Foreign { .. }), "{error}");
        assert!(error.to_string().contains("--script"), "{error}");
    }
    // A list that is no script stays just not a ZIP archive.
    let error = from_bytes(b"[1, 2]").unwrap_err();
    assert!(matches!(error, FormatError::Zip(_)), "{error}");
}

#[test]
fn something_that_is_not_a_zip_is_an_error_that_says_what_the_file_should_be() {
    for bytes in [&b""[..], b"hello", b"{\"format\": \"3dcraft\"}", &[0; 100]] {
        let error = from_bytes(bytes).unwrap_err();
        assert!(matches!(error, FormatError::Zip(_)), "{error}");
        assert!(error.to_string().contains("ZIP archive"), "{error}");
    }
    // A file someone repacked with compression: the message says what to do.
    let mut bytes = to_bytes(&small()).unwrap();
    let central = bytes.len() - 22 - 46 - MANIFEST_NAME.len();
    bytes[8] = 8;
    bytes[central + 10] = 8;
    let text = from_bytes(&bytes).unwrap_err().to_string();
    assert!(
        text.contains("compression is not supported") && text.contains("zip -0"),
        "{text}"
    );
}

#[test]
fn oversized_input_is_refused_before_it_is_parsed() {
    // Zeroed pages: never touched, because the size is checked first.
    let huge = vec![0_u8; usize::try_from(MAX_FILE_BYTES).unwrap() + 1];
    let error = from_bytes(&huge).unwrap_err();
    assert!(
        matches!(error, FormatError::TooLarge { size, max, .. } if size == MAX_FILE_BYTES + 1 && max == MAX_FILE_BYTES),
        "{error}"
    );
    assert!(error.to_string().contains(&MAX_FILE_BYTES.to_string()));
    drop(huge);
    // Not JSON at all, which shows the cap comes before the parser.
    let manifest = vec![b'x'; MAX_MANIFEST_BYTES + 1];
    let error = from_manifest_json(&manifest).unwrap_err();
    assert!(
        matches!(error, FormatError::TooLarge { max, .. } if max == MAX_MANIFEST_BYTES as u64),
        "{error}"
    );
    assert!(matches!(
        from_manifest_json(&manifest[..MAX_MANIFEST_BYTES]),
        Err(FormatError::Json(_))
    ));
}

#[test]
fn a_file_cut_short_anywhere_is_an_error() {
    let bytes = to_bytes(&full(Units::default())).unwrap();
    for len in 0..bytes.len() {
        assert!(from_bytes(&bytes[..len]).is_err(), "cut at {len}");
    }
    // The manifest alone: every proper prefix is an error too.
    let json = to_manifest_json(&full(Units::default())).unwrap();
    let json = json.trim_end().as_bytes();
    for len in 0..json.len() {
        assert!(from_manifest_json(&json[..len]).is_err(), "cut at {len}");
    }
}

#[test]
fn flipping_any_byte_of_a_file_never_panics_or_changes_the_document() {
    let doc = full(Units::default());
    let bytes = to_bytes(&doc).unwrap();
    let mut accepted = 0;
    for at in 0..bytes.len() {
        for mask in [0x01, 0x20, 0x80, 0xFF] {
            let mut damaged = bytes.clone();
            damaged[at] ^= mask;
            // The CRC guards the manifest, so whatever still loads is the
            // document that was saved.
            if let Ok(loaded) = from_bytes(&damaged) {
                accepted += 1;
                assert_eq!(loaded, doc, "byte {at} ^ {mask:#x}");
            }
        }
    }
    assert!(accepted > 0, "the sweep reaches the Ok branch");
}

/// Without the ZIP's CRC in the way, damage reaches the JSON parser, the
/// manifest types and validation.
#[test]
fn flipping_any_byte_of_a_manifest_never_panics() {
    let doc = full(Units::default());
    let json = to_manifest_json(&doc).unwrap().into_bytes();
    let (mut accepted, mut rejected) = (0, 0);
    for at in 0..json.len() {
        for mask in [0x01, 0x02, 0x10, 0x20, 0x80, 0xFF] {
            let mut damaged = json.clone();
            damaged[at] ^= mask;
            match from_manifest_json(&damaged) {
                Ok(loaded) => {
                    accepted += 1;
                    // Whatever is accepted is a valid document that saves.
                    loaded.validate().unwrap();
                    to_bytes(&loaded).unwrap();
                }
                Err(error) => {
                    rejected += 1;
                    assert!(!error.to_string().is_empty());
                }
            }
        }
    }
    assert!(accepted > 0 && rejected > 0, "{accepted} / {rejected}");
}

#[test]
fn every_error_reads_as_a_sentence() {
    let errors = [
        from_bytes(b"").unwrap_err(),
        from_bytes(&write_stored(&[]).unwrap()).unwrap_err(),
        load_error("{"),
        load_error("[]"),
        load_error("{}"),
        load_error(r#"{"format": "3dcraft"}"#),
        load_error(r#"{"format": "3dcraft", "format_version": 2}"#),
        load_error(r#"{"format": "3dcraft", "format_version": 1}"#),
        load_error(&edited("\"rollback\": null", "\"rollback\": 9")),
    ];
    for error in errors {
        let text = error.to_string();
        assert!(text.len() > 30, "{text}");
        assert!(
            !text.contains("FormatError") && !text.contains("Some("),
            "{text}"
        );
        assert_eq!(text, text.trim());
    }
}

/// Version 2: cones, tori and orientations (written by hand, as a user
/// or an agent would see them in the file).
#[test]
fn cones_tori_and_orientations_round_trip() {
    use craft3d_doc::{Cone, Expr, Orientation, Torus};
    let mut doc = Document::new(Units::default());
    let turned = Orientation {
        axis: ["1", "0", "tilt"].map(Expr::new),
        angle: Expr::new("30 deg"),
    };
    doc.set_variable("tilt", "0.5").unwrap();
    doc.add_feature(
        None,
        FeatureKind::Cone(Cone {
            position: ["0", "0", "0"].map(Expr::new),
            radius: Expr::new("10 mm"),
            height: Expr::new("25 mm"),
            orientation: turned.clone(),
        }),
    )
    .unwrap();
    doc.add_feature(
        None,
        FeatureKind::Torus(Torus {
            position: ["0", "0", "40 mm"].map(Expr::new),
            major: Expr::new("20 mm"),
            minor: Expr::new("4 mm"),
            orientation: Orientation::default(),
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    assert_eq!(
        value["document"]["features"][0]["kind"],
        serde_json::json!({
            "type": "cone", "position": ["0", "0", "0"], "radius": "10 mm", "height": "25 mm",
            "orientation": {"axis": ["1", "0", "tilt"], "angle": "30 deg"}
        })
    );
    assert_eq!(
        value["document"]["features"][1]["kind"],
        serde_json::json!({
            "type": "torus", "position": ["0", "0", "40 mm"], "major": "20 mm", "minor": "4 mm",
            "orientation": {"axis": ["0", "0", "1"], "angle": "0 deg"}
        })
    );
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
}

/// A version-1 file has no orientations and no cones or tori; it opens as
/// the same upright part, and is written back as the current version.
#[test]
fn a_version_1_file_opens_upright_and_is_saved_as_the_current_version() {
    let v1 = r#"{"format": "3dcraft", "format_version": 1, "document": {
        "units": {"length": "mm", "angle": "deg"},
        "tolerance": {"linear": 1e-6, "angular": 1e-9},
        "variables": [],
        "features": [{"id": 1, "name": "Block1", "suppressed": false, "kind":
            {"type": "block", "position": ["0", "0", "0"], "size": ["1", "2", "3"]}}],
        "rollback": null, "next_feature_id": 2}}"#;
    let doc = craft3d_format::from_manifest_json(v1.as_bytes()).unwrap();
    let FeatureKind::Block(block) = &doc.features[0].kind else {
        panic!()
    };
    assert_eq!(block.orientation, craft3d_doc::Orientation::default());
    assert!(
        to_manifest_json(&doc)
            .unwrap()
            .contains(&format!("\"format_version\": {FORMAT_VERSION}"))
    );
}

/// A sketch with one entity of every kind and one constraint of every
/// type.
fn sketch() -> Sketch {
    let mut s = Sketch::new(SketchPlane::World {
        plane: WorldPlane::Zx,
        offset: Expr::new("half + 1 mm"),
    });
    let p: Vec<EntityId> = [
        (0.0, 0.0),
        (40.0, 0.0),
        (40.0, 12.5),
        (0.0, 12.5),
        (20.0, 6.0),
    ]
    .into_iter()
    .map(|(x, y)| s.add_point(x, y).unwrap())
    .collect();
    let bottom = s.add_line(p[0], p[1], false).unwrap();
    let right = s.add_line(p[1], p[2], false).unwrap();
    let top = s.add_line(p[2], p[3], true).unwrap();
    let hole = s.add_circle(p[4], 2.5, false).unwrap();
    let arc = s.add_arc(p[4], p[1], p[3], false).unwrap();
    let direct = DistanceDirection::Direct;
    let parts: [(&str, &[EntityId], Option<&str>, DistanceDirection); 17] = [
        ("coincident", &[p[0], p[4]], None, direct),
        ("pointOn", &[p[4], top], None, direct),
        ("horizontal", &[bottom], None, direct),
        ("vertical", &[p[1], p[2]], None, direct),
        ("parallel", &[bottom, top], None, direct),
        ("perpendicular", &[bottom, right], None, direct),
        ("tangent", &[top, hole], None, direct),
        ("equal", &[hole, arc], None, direct),
        ("concentric", &[hole, arc], None, direct),
        ("symmetric", &[p[0], p[3], top], None, direct),
        ("midpoint", &[p[4], bottom], None, direct),
        ("fixed", &[p[0]], None, direct),
        ("distance", &[bottom], Some("width"), direct),
        (
            "distance",
            &[p[0], p[2]],
            Some("half / 2"),
            DistanceDirection::Vertical,
        ),
        ("angle", &[bottom, right], Some("90 deg"), direct),
        ("radius", &[arc], Some("width / 16"), direct),
        ("diameter", &[hole], Some("5 mm"), direct),
    ];
    for (type_name, entities, value, direction) in parts {
        let kind = ConstraintKind::from_parts(type_name, entities, value.map(Expr::new), direction)
            .unwrap();
        s.add_constraint(kind).unwrap();
    }
    // Gaps in both id sequences, as after deleting something.
    let spare = s.add_point(1.0, 1.0).unwrap();
    s.add_constraint(ConstraintKind::Fixed { point: spare })
        .unwrap();
    s.remove_entity(spare).unwrap();
    s.add_point(-1.5e-7, 1e6).unwrap();
    s
}

/// Version 3: sketches, as they are written.
#[test]
fn a_sketch_is_written_like_this_and_round_trips() {
    let mut doc = small();
    doc.set_variable("half", "width / 2").unwrap();
    doc.add_feature(Some("Profile"), FeatureKind::Sketch(sketch()))
        .unwrap();
    doc.validate().unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    let kind = &value["document"]["features"][1]["kind"];
    assert_eq!(kind["type"], "sketch");
    assert_eq!(
        kind["plane"],
        serde_json::json!({"type": "world", "plane": "zx", "offset": "half + 1 mm"})
    );
    assert_eq!(
        kind["entities"],
        serde_json::json!([
            {"id": 1, "construction": false, "geometry": {"type": "point", "x": 0.0, "y": 0.0}},
            {"id": 2, "construction": false, "geometry": {"type": "point", "x": 40.0, "y": 0.0}},
            {"id": 3, "construction": false, "geometry": {"type": "point", "x": 40.0, "y": 12.5}},
            {"id": 4, "construction": false, "geometry": {"type": "point", "x": 0.0, "y": 12.5}},
            {"id": 5, "construction": false, "geometry": {"type": "point", "x": 20.0, "y": 6.0}},
            {"id": 6, "construction": false, "geometry": {"type": "line", "start": 1, "end": 2}},
            {"id": 7, "construction": false, "geometry": {"type": "line", "start": 2, "end": 3}},
            {"id": 8, "construction": true, "geometry": {"type": "line", "start": 3, "end": 4}},
            {"id": 9, "construction": false, "geometry": {"type": "circle", "center": 5, "radius": 2.5}},
            {"id": 10, "construction": false, "geometry": {"type": "arc", "center": 5, "start": 2, "end": 4}},
            {"id": 12, "construction": false, "geometry": {"type": "point", "x": -1.5e-7, "y": 1e6}},
        ])
    );
    assert_eq!(
        kind["constraints"],
        serde_json::json!([
            {"id": 1, "kind": {"type": "coincident", "a": 1, "b": 5}},
            {"id": 2, "kind": {"type": "pointOn", "point": 5, "curve": 8}},
            {"id": 3, "kind": {"type": "horizontal", "a": 6, "b": null}},
            {"id": 4, "kind": {"type": "vertical", "a": 2, "b": 3}},
            {"id": 5, "kind": {"type": "parallel", "a": 6, "b": 8}},
            {"id": 6, "kind": {"type": "perpendicular", "a": 6, "b": 7}},
            {"id": 7, "kind": {"type": "tangent", "a": 8, "b": 9}},
            {"id": 8, "kind": {"type": "equal", "a": 9, "b": 10}},
            {"id": 9, "kind": {"type": "concentric", "a": 9, "b": 10}},
            {"id": 10, "kind": {"type": "symmetric", "a": 1, "b": 4, "about": 8}},
            {"id": 11, "kind": {"type": "midpoint", "point": 5, "line": 6}},
            {"id": 12, "kind": {"type": "fixed", "point": 1}},
            {"id": 13, "kind": {"type": "distance", "a": 6, "b": null, "direction": "direct", "value": "width"}},
            {"id": 14, "kind": {"type": "distance", "a": 1, "b": 3, "direction": "vertical", "value": "half / 2"}},
            {"id": 15, "kind": {"type": "angle", "a": 6, "b": 7, "value": "90 deg"}},
            {"id": 16, "kind": {"type": "radius", "curve": 10, "value": "width / 16"}},
            {"id": 17, "kind": {"type": "diameter", "curve": 9, "value": "5 mm"}},
        ])
    );
    assert_eq!(kind["next_entity_id"], 13);
    assert_eq!(kind["next_constraint_id"], 19);
    // Coordinates survive bit for bit: they are the stored solution.
    let back = from_bytes(&to_bytes(&doc).unwrap()).unwrap();
    assert_eq!(back, doc);
    assert_eq!(to_manifest_json(&back).unwrap(), json);
}

/// The coordinate constraints of format 29: a point held at a signed
/// expression along each sketch axis.
#[test]
fn coordinate_constraints_are_written_like_this_and_round_trip() {
    let mut doc = small();
    let mut s = Sketch::new(SketchPlane::default());
    let p = s.add_point(-20.0, 5.0).unwrap();
    s.add_constraint(ConstraintKind::X {
        point: p,
        value: Expr::new("-width / 2"),
    })
    .unwrap();
    s.add_constraint(ConstraintKind::Y {
        point: p,
        value: Expr::new("5 mm"),
    })
    .unwrap();
    doc.add_feature(Some("Held"), FeatureKind::Sketch(s))
        .unwrap();
    doc.validate().unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(
        value["document"]["features"][1]["kind"]["constraints"],
        serde_json::json!([
            {"id": 1, "kind": {"type": "x", "point": 1, "value": "-width / 2"}},
            {"id": 2, "kind": {"type": "y", "point": 1, "value": "5 mm"}},
        ])
    );
    let back = from_bytes(&to_bytes(&doc).unwrap()).unwrap();
    assert_eq!(back, doc);
    assert_eq!(to_manifest_json(&back).unwrap(), json);
}

#[test]
fn a_sketch_that_breaks_the_rules_is_not_loaded() {
    let mut doc = small();
    doc.add_feature(None, FeatureKind::Sketch(sketch()))
        .unwrap();
    let value: serde_json::Value = serde_json::from_str(&to_manifest_json(&doc).unwrap()).unwrap();
    type Damage = fn(&mut serde_json::Value);
    let broken: [(&str, Damage); 9] = [
        ("a line on a point that is not there", |k| {
            k["entities"][5]["geometry"]["start"] = 99.into()
        }),
        ("a constraint on the wrong kind of entity", |k| {
            k["constraints"][11]["kind"]["point"] = 6.into()
        }),
        ("an entity id that is not below the next", |k| {
            k["next_entity_id"] = 3.into()
        }),
        ("a negative radius", |k| {
            k["entities"][8]["geometry"]["radius"] = (-2.5).into()
        }),
        ("an unknown plane", |k| k["plane"]["plane"] = "xz".into()),
        ("an unknown constraint type", |k| {
            k["constraints"][1]["kind"]["type"] = "pointUnder".into()
        }),
        ("an unknown direction", |k| {
            k["constraints"][13]["kind"]["direction"] = "diagonal".into()
        }),
        ("a coordinate that is text", |k| {
            k["entities"][1]["geometry"]["x"] = "40".into()
        }),
        ("an unknown field", |k| {
            k["entities"][0]["colour"] = "red".into()
        }),
    ];
    for (what, damage) in broken {
        let mut value = value.clone();
        damage(&mut value["document"]["features"][1]["kind"]);
        let json = serde_json::to_string(&value).unwrap();
        assert!(from_manifest_json(json.as_bytes()).is_err(), "{what}");
    }
    // Undamaged, the same route loads.
    let json = serde_json::to_string(&value).unwrap();
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
}

/// A version-2 file, as written before sketches existed. Never edit this.
#[test]
fn a_version_2_file_opens_unchanged_and_is_saved_as_the_current_version() {
    let v2 = r#"{"format": "3dcraft", "format_version": 2, "document": {
        "units": {"length": "mm", "angle": "deg"},
        "tolerance": {"linear": 1e-6, "angular": 1e-9},
        "variables": [{"name": "r", "expr": "4 mm"}],
        "features": [
          {"id": 1, "name": "Ring", "suppressed": false, "kind":
            {"type": "torus", "position": ["0", "0", "0"], "major": "20 mm", "minor": "r",
             "orientation": {"axis": ["1", "0", "0"], "angle": "15 deg"}}},
          {"id": 2, "name": "Tip", "kind":
            {"type": "cone", "position": ["0", "0", "0"], "radius": "r", "height": "9 mm"}}],
        "rollback": null, "next_feature_id": 3}}"#;
    let doc = from_manifest_json(v2.as_bytes()).unwrap();
    let FeatureKind::Torus(ring) = &doc.features[0].kind else {
        panic!()
    };
    assert_eq!(ring.minor.source(), "r");
    assert_eq!(ring.orientation.angle.source(), "15 deg");
    assert_eq!(doc.features[1].kind.type_name(), "cone");
    let saved = to_manifest_json(&doc).unwrap();
    assert!(saved.contains(&version_field()), "{saved}");
    assert_eq!(from_manifest_json(saved.as_bytes()).unwrap(), doc);
}

/// Version 4: extrusions, as they are written.
#[test]
fn an_extrusion_is_written_like_this_and_round_trips() {
    let doc = full(Units::default());
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    assert_eq!(
        value["document"]["features"][4],
        serde_json::json!({
            "id": 6, "name": "Body", "suppressed": false,
            "kind": {"type": "extrude", "sketch": 5, "distance": "-half", "symmetric": true}
        })
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    // `symmetric` is optional; `sketch` and `distance` are not.
    let kind = |text: &str| {
        let mut value = value.clone();
        value["document"]["features"][4]["kind"] = serde_json::from_str(text).unwrap();
        from_manifest_json(serde_json::to_string(&value).unwrap().as_bytes())
    };
    let one_sided = kind(r#"{"type": "extrude", "sketch": 5, "distance": "1"}"#).unwrap();
    assert!(matches!(
        &one_sided.features[4].kind,
        FeatureKind::Extrude(Extrude {
            symmetric: false,
            ..
        })
    ));
    assert!(kind(r#"{"type": "extrude", "distance": "1"}"#).is_err());
    assert!(kind(r#"{"type": "extrude", "sketch": 5}"#).is_err());
    assert!(kind(r#"{"type": "extrude", "sketch": "Profile", "distance": "1"}"#).is_err());
    assert!(
        kind(r#"{"type": "extrude", "sketch": 5, "distance": "1", "taper": "2 deg"}"#).is_err()
    );
}

/// The ends of an extrusion (2026-10-13): an extrusion that ends at its
/// distance is written as it always was (the test above pins the bytes),
/// so the fields are new optional ones and the version stays; the other
/// ends are written like this.
#[test]
fn the_ends_of_an_extrusion_are_written_like_this_and_round_trip() {
    use craft3d_doc::{ExtrudeEnd, NameRole, PersistentName};
    let mut doc = full(Units::default());
    let face = PersistentName::copy(
        FeatureId(4),
        1,
        PersistentName::new(FeatureId(2), NameRole::Face, vec![1]),
    );
    let ends = [
        (
            ExtrudeEnd::ThroughAll,
            false,
            serde_json::json!({"type": "extrude", "sketch": 5, "distance": "-half",
                "symmetric": true, "end": {"type": "throughAll"}}),
        ),
        (
            ExtrudeEnd::UpToFace { face },
            true,
            serde_json::json!({"type": "extrude", "sketch": 5, "distance": "-half",
                "symmetric": true,
                "end": {"type": "upToFace", "face": {"feature": 4, "role": "copy", "sources": [1],
                    "of": {"feature": 2, "role": "face", "sources": [1]}}},
                "reversed": true}),
        ),
    ];
    for (end, reversed, written) in ends {
        let FeatureKind::Extrude(extrusion) = &mut doc.features[4].kind else {
            panic!("the body is an extrusion")
        };
        (extrusion.end, extrusion.reversed) = (end, reversed);
        let json = to_manifest_json(&doc).unwrap();
        let value: serde_json::Value = serde_json::from_str(&json).unwrap();
        assert_eq!(value["format_version"], FORMAT_VERSION);
        assert_eq!(value["document"]["features"][4]["kind"], written);
        assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    }
    // What is not an end, or not a name, is refused.
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    let kind = |end: &str| {
        let mut value = value.clone();
        value["document"]["features"][4]["kind"]["end"] = serde_json::from_str(end).unwrap();
        from_manifest_json(serde_json::to_string(&value).unwrap().as_bytes())
    };
    assert!(kind(r#"{"type": "distance"}"#).is_ok());
    assert!(kind(r#"{"type": "upToNext"}"#).is_err());
    assert!(kind(r#"{"type": "upToFace"}"#).is_err());
    assert!(kind(r#"{"type": "throughAll", "margin": 1}"#).is_err());
    assert!(kind(r#""throughAll""#).is_err());
    // A well-formed name that is not a face is a file that loads; the
    // feature fails at regeneration, with the reason.
    assert!(
        kind(r#"{"type": "upToFace", "face": {"feature": 2, "role": "edge", "sources": [1]}}"#)
            .is_ok_and(|doc| doc.validate().is_ok())
    );
}

/// A version-3 file, as written before extrusions existed. Never edit this.
#[test]
fn a_version_3_file_opens_unchanged_and_is_saved_as_the_current_version() {
    let v3 = r#"{"format": "3dcraft", "format_version": 3, "document": {
        "units": {"length": "mm", "angle": "deg"},
        "tolerance": {"linear": 1e-6, "angular": 1e-9},
        "variables": [{"name": "w", "expr": "4 mm"}],
        "features": [
          {"id": 1, "name": "Profile", "suppressed": false, "kind": {"type": "sketch",
            "plane": {"type": "world", "plane": "yz", "offset": "w"},
            "entities": [
              {"id": 1, "construction": false, "geometry": {"type": "point", "x": 0.0, "y": 0.0}},
              {"id": 2, "geometry": {"type": "point", "x": 4.0, "y": 0.0}},
              {"id": 3, "construction": true, "geometry": {"type": "line", "start": 1, "end": 2}},
              {"id": 4, "construction": false, "geometry": {"type": "circle", "center": 1, "radius": 1.5}}],
            "constraints": [
              {"id": 1, "kind": {"type": "fixed", "point": 1}},
              {"id": 2, "kind": {"type": "distance", "a": 3, "b": null, "value": "w"}}],
            "next_entity_id": 5, "next_constraint_id": 3}}],
        "rollback": null, "next_feature_id": 2}}"#;
    let doc = from_manifest_json(v3.as_bytes()).unwrap();
    let FeatureKind::Sketch(sketch) = &doc.features[0].kind else {
        panic!()
    };
    assert_eq!(sketch.entities.len(), 4);
    assert!(sketch.entities[2].construction && !sketch.entities[1].construction);
    assert_eq!(sketch.point(EntityId(2)).unwrap(), (4.0, 0.0));
    assert_eq!(
        sketch.constraints[1].kind,
        ConstraintKind::Distance {
            a: EntityId(3),
            b: None,
            direction: DistanceDirection::Direct,
            value: Expr::new("w"),
        }
    );
    let saved = to_manifest_json(&doc).unwrap();
    assert!(saved.contains(&version_field()), "{saved}");
    assert_eq!(from_manifest_json(saved.as_bytes()).unwrap(), doc);
}

/// Version 4 also: a sketch on a face of a body, by the face's name.
#[test]
fn a_sketch_on_a_face_is_written_like_this_and_round_trips() {
    use craft3d_doc::{NameRole, PersistentName};
    let mut doc = full(Units::default());
    let face = PersistentName::new(FeatureId(6), NameRole::EndCap, vec![6, 7, 8]);
    doc.add_feature(
        Some("Seat"),
        FeatureKind::Sketch(Sketch::new(SketchPlane::Face {
            face: face.clone(),
            offset: Expr::new("half / 4"),
            x_axis: None,
        })),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(
        value["document"]["features"][5]["kind"]["plane"],
        serde_json::json!({
            "type": "face",
            "face": {"feature": 6, "role": "endCap", "sources": [6, 7, 8]},
            "offset": "half / 4"
        })
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    // Every role is written by its name and read back.
    for role in NameRole::ALL {
        let mut doc = doc.clone();
        let FeatureKind::Sketch(sketch) = &mut doc.features[5].kind else {
            panic!()
        };
        sketch.plane = SketchPlane::Face {
            face: if role == NameRole::Piece {
                // The fourth face that the name after it would name.
                PersistentName::piece(3, face.clone())
            } else if role == NameRole::Rim {
                // A plate's rim along an edge of the face.
                PersistentName::rim(
                    FeatureId(6),
                    &PersistentName::new(FeatureId(6), NameRole::Edge, vec![3]),
                    face.clone(),
                )
            } else if role == NameRole::Tip {
                // A tip's face, after the side it continues.
                PersistentName::tip(FeatureId(6), face.clone())
            } else if role.is_derived() {
                PersistentName::copy(FeatureId(6), 3, face.clone())
            } else if role.is_numbered() {
                PersistentName::new(FeatureId(6), role, vec![3])
            } else if role.is_by_faces() {
                // An edge or a vertex by its faces: the faces it lies on,
                // those near it, and a number.
                PersistentName::new(FeatureId(6), role, vec![2]).with_faces(
                    vec![face.clone(), face.clone()],
                    vec![PersistentName::copy(FeatureId(6), 3, face.clone())],
                )
            } else {
                PersistentName {
                    role,
                    ..face.clone()
                }
            },
            offset: Expr::new("0"),
            x_axis: None,
        };
        let json = to_manifest_json(&doc).unwrap();
        assert!(
            json.contains(&format!("\"role\": \"{}\"", role.name())),
            "{json}"
        );
        assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    }
    // A name that is damaged in the file is an error, not another face.
    let damaged = |from: &str, to: &str| {
        assert!(json.contains(from), "{from}");
        from_manifest_json(json.replacen(from, to, 1).as_bytes())
    };
    assert!(damaged("\"role\": \"endCap\"", "\"role\": \"roof\"").is_err());
    assert!(damaged("\"feature\": 6,", "\"feature\": \"F6\",").is_err());
    assert!(damaged("\"feature\": 6,", "\"feature\": 6, \"index\": 0,").is_err());
}

/// Version 5: the features that make a body out of another body, as they
/// are written, and a name that is a copy of a name.
#[test]
fn moved_mirrored_and_repeated_bodies_are_written_like_this_and_round_trip() {
    use craft3d_doc::{Mirror, NameRole, Pattern, PatternLayout, PersistentName, Transform};
    let mut doc = full(Units::default());
    let body = doc.feature_by_name("Body").unwrap().id;
    let moved = doc
        .add_feature(
            Some("Moved"),
            FeatureKind::Transform(Transform {
                source: body,
                translate: exprs(["width", "0", "-half"]),
                pivot: exprs(["1 mm", "2 mm", "3 mm"]),
                axis: exprs(["0", "1", "0"]),
                angle: Expr::new("30 deg"),
                keep: true,
            }),
        )
        .unwrap();
    let mirrored = doc
        .add_feature(
            Some("Mirrored"),
            FeatureKind::Mirror(Mirror {
                source: moved,
                point: exprs(["half", "0", "0"]),
                normal: exprs(["1", "0", "0"]),
                plane: None,
                keep: false,
            }),
        )
        .unwrap();
    doc.add_feature(
        Some("Row"),
        FeatureKind::Pattern(Pattern {
            source: mirrored,
            count: Expr::new("4"),
            layout: PatternLayout::Linear {
                step: exprs(["2 * width", "0", "0"]),
            },
        }),
    )
    .unwrap();
    let ring = doc
        .add_feature(
            Some("Ring"),
            FeatureKind::Pattern(Pattern {
                source: body,
                count: Expr::new("teeth"),
                layout: PatternLayout::Circular {
                    step: None,
                    about: None,
                    point: exprs(["0", "0", "0"]),
                    axis: exprs(["0", "0", "1"]),
                    angle: Expr::new("360 deg / teeth"),
                },
            }),
        )
        .unwrap();
    let face = PersistentName::copy(
        ring,
        3,
        PersistentName::new(body, NameRole::EndCap, vec![6, 7, 8]),
    );
    doc.add_feature(
        Some("Seat"),
        FeatureKind::Sketch(Sketch::new(SketchPlane::Face {
            face,
            offset: Expr::new("0"),
            x_axis: None,
        })),
    )
    .unwrap();
    doc.validate().unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    let kinds: Vec<&serde_json::Value> = (5..10)
        .map(|i| &value["document"]["features"][i]["kind"])
        .collect();
    assert_eq!(
        kinds[0],
        &serde_json::json!({"type": "transform", "source": 6,
            "translate": ["width", "0", "-half"], "pivot": ["1 mm", "2 mm", "3 mm"],
            "axis": ["0", "1", "0"], "angle": "30 deg", "keep": true})
    );
    assert_eq!(
        kinds[1],
        &serde_json::json!({"type": "mirror", "source": 7,
            "point": ["half", "0", "0"], "normal": ["1", "0", "0"], "keep": false})
    );
    assert_eq!(
        kinds[2],
        &serde_json::json!({"type": "pattern", "source": 8, "count": "4",
            "layout": {"type": "linear", "step": ["2 * width", "0", "0"]}})
    );
    assert_eq!(
        kinds[3],
        &serde_json::json!({"type": "pattern", "source": 6, "count": "teeth",
            "layout": {"type": "circular", "point": ["0", "0", "0"], "axis": ["0", "0", "1"],
                       "angle": "360 deg / teeth"}})
    );
    assert_eq!(
        kinds[4]["plane"]["face"],
        serde_json::json!({"feature": 10, "role": "copy", "sources": [3],
            "of": {"feature": 6, "role": "endCap", "sources": [6, 7, 8]}})
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);

    // Damaged: unknown fields, missing ones, and names that cannot be.
    let with = |index: usize, pointer: &str, replacement: serde_json::Value| {
        let mut value = value.clone();
        *value["document"]["features"][index]
            .pointer_mut(pointer)
            .unwrap() = replacement;
        from_manifest_json(serde_json::to_string(&value).unwrap().as_bytes())
    };
    assert!(with(5, "/kind", serde_json::json!({"type": "transform"})).is_err());
    assert!(with(5, "/kind/source", serde_json::json!("Body")).is_err());
    assert!(with(5, "/kind/axis", serde_json::json!(["0", "1"])).is_err());
    assert!(
        with(
            6,
            "/kind",
            serde_json::json!({"type": "mirror", "source": 7, "point": ["0", "0", "0"],
                "normal": ["1", "0", "0"], "scale": 2})
        )
        .is_err()
    );
    assert!(with(7, "/kind/layout/type", serde_json::json!("spiral")).is_err());
    assert!(
        with(
            8,
            "/kind/layout",
            serde_json::json!({"type": "circular", "point": ["0", "0", "0"],
                "axis": ["0", "0", "1"], "angle": "1 deg", "radius": "1"})
        )
        .is_err()
    );
    // A copy without what it is a copy of, a copy of nothing, a side that
    // claims to be a copy, and a chain deeper than a name may be.
    assert!(with(9, "/kind/plane/face/of", serde_json::Value::Null).is_err());
    assert!(with(9, "/kind/plane/face/sources", serde_json::json!([])).is_err());
    assert!(with(9, "/kind/plane/face/role", serde_json::json!("side")).is_err());
    let mut deep = serde_json::json!({"feature": 6, "role": "endCap", "sources": [1]});
    for _ in 0..40 {
        deep = serde_json::json!({"feature": 6, "role": "piece", "sources": [1], "of": deep});
    }
    assert!(with(9, "/kind/plane/face", deep).is_err());
    // A copy of a copy in the long form, as a version-14 file has it, is
    // read in the short form, however long the row of copies: the run of
    // instance 0 is one link, the tool one more.
    let mut long = serde_json::json!({"feature": 6, "role": "endCap", "sources": [1]});
    for feature in 0..40 {
        let instance = u64::from(feature == 0);
        long = serde_json::json!({"feature": 50 - feature, "role": "copy",
            "sources": [instance], "of": long});
    }
    let read = with(9, "/kind/plane/face", long).unwrap();
    let FeatureKind::Sketch(sketch) = &read.features[9].kind else {
        panic!()
    };
    let SketchPlane::Face { face, .. } = &sketch.plane else {
        panic!()
    };
    let short = "F11:copy(0)/F50:copy(1)/F6:endCap(e1)";
    assert_eq!(face.to_string(), short);
}

/// A version-4 file, as written before bodies could be moved. Never edit
/// this.
#[test]
fn a_version_4_file_opens_unchanged_and_is_saved_as_the_current_version() {
    let v4 = r#"{"format": "3dcraft", "format_version": 4, "document": {
        "units": {"length": "mm", "angle": "deg"},
        "tolerance": {"linear": 1e-6, "angular": 1e-9},
        "variables": [{"name": "d", "expr": "8 mm"}],
        "features": [
          {"id": 1, "name": "Profile", "suppressed": false, "kind": {"type": "sketch",
            "plane": {"type": "world", "plane": "xy", "offset": "0"},
            "entities": [
              {"id": 1, "construction": false, "geometry": {"type": "point", "x": 0.0, "y": 0.0}},
              {"id": 2, "construction": false, "geometry": {"type": "circle", "center": 1, "radius": 1.5}}],
            "constraints": [],
            "next_entity_id": 3, "next_constraint_id": 1}},
          {"id": 2, "name": "Body", "suppressed": false,
            "kind": {"type": "extrude", "sketch": 1, "distance": "d", "symmetric": false}},
          {"id": 3, "name": "Seat", "suppressed": false, "kind": {"type": "sketch",
            "plane": {"type": "face", "face": {"feature": 2, "role": "endCap", "sources": [2]},
                      "offset": "1 mm"},
            "entities": [], "constraints": [],
            "next_entity_id": 1, "next_constraint_id": 1}}],
        "rollback": null, "next_feature_id": 4}}"#;
    let doc = from_manifest_json(v4.as_bytes()).unwrap();
    let FeatureKind::Sketch(seat) = &doc.features[2].kind else {
        panic!()
    };
    let SketchPlane::Face { face, offset, .. } = &seat.plane else {
        panic!()
    };
    assert_eq!(face.to_string(), "F2:endCap(e2)");
    assert_eq!(offset, &Expr::new("1 mm"));
    assert!(matches!(&doc.features[1].kind, FeatureKind::Extrude(e) if e.sketch == FeatureId(1)));
    let saved = to_manifest_json(&doc).unwrap();
    assert!(saved.contains(&version_field()), "{saved}");
    // A name that is not a copy is written as it was: no `of`.
    assert!(!saved.contains("\"of\""), "{saved}");
    assert_eq!(from_manifest_json(saved.as_bytes()).unwrap(), doc);
}

/// Version 6: a spline in a sketch, as it is written.
/// Patterns inside a sketch (format 18): a row, a grid, a chained run and
/// a ring about fixed coordinates, and image points of each kind of index.
#[test]
fn a_sketch_pattern_is_written_like_this_and_round_trips() {
    use craft3d_doc::{CenterRef, InstanceIndex, SecondDirection, SketchPatternLayout};
    let mut doc = small();
    let mut sketch = Sketch::new(SketchPlane::default());
    let p: Vec<EntityId> = [(0.0, 0.0), (1.0, 0.0), (2.0, 1.0), (5.0, 5.0)]
        .into_iter()
        .map(|(x, y)| sketch.add_point(x, y).unwrap())
        .collect();
    let run = sketch.add_line(p[0], p[1], false).unwrap();
    let disc = sketch.add_circle(p[2], 0.25, false).unwrap();
    let ring = sketch.add_circle(p[3], 0.5, true).unwrap();
    let pair = |a: &str, b: &str| [Expr::new(a), Expr::new(b)];
    sketch
        .add_pattern(
            vec![run],
            Expr::new("n"),
            SketchPatternLayout::Chain {
                from: p[0],
                to: p[1],
            },
        )
        .unwrap();
    let grid = sketch
        .add_pattern(
            vec![disc],
            Expr::new("3"),
            SketchPatternLayout::Linear {
                step: pair("2 mm", "0"),
                second: Some(SecondDirection {
                    step: pair("0", "pitch"),
                    count: Expr::new("rows"),
                }),
            },
        )
        .unwrap();
    sketch
        .add_pattern(
            vec![ring],
            Expr::new("6"),
            SketchPatternLayout::Circular {
                center: CenterRef::At {
                    at: pair("0", "1 mm"),
                },
                angle: Expr::new("60 deg"),
                chain: None,
            },
        )
        .unwrap();
    let last = sketch.image_point(p[1], InstanceIndex::Last).unwrap();
    sketch
        .image_point(p[2], InstanceIndex::Grid([2, 1]))
        .unwrap();
    sketch.image_point(p[3], InstanceIndex::At(4)).unwrap();
    sketch.add_line(last, p[3], false).unwrap();
    doc.add_feature(Some("Rows"), FeatureKind::Sketch(sketch))
        .unwrap();
    doc.validate().unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    let kind = &value["document"]["features"][1]["kind"];
    assert_eq!(kind["next_pattern_id"], 4);
    assert_eq!(
        kind["patterns"][0],
        serde_json::json!({"id": 1, "seed": [5], "count": "n",
            "layout": {"type": "chain", "from": 1, "to": 2}})
    );
    assert_eq!(
        kind["patterns"][1],
        serde_json::json!({"id": grid.0, "seed": [6], "count": "3",
            "layout": {"type": "linear", "step": ["2 mm", "0"],
                "second": {"step": ["0", "pitch"], "count": "rows"}}})
    );
    assert_eq!(
        kind["patterns"][2]["layout"],
        serde_json::json!({"type": "circular", "center": {"type": "at", "at": ["0", "1 mm"]},
            "angle": "60 deg"})
    );
    let entities = &kind["entities"];
    assert_eq!(
        entities[7]["geometry"],
        serde_json::json!({"type": "image", "of": 2, "pattern": 1, "index": "last"})
    );
    assert_eq!(
        entities[8]["geometry"],
        serde_json::json!({"type": "image", "of": 3, "pattern": 2, "index": {"grid": [2, 1]}})
    );
    assert_eq!(
        entities[9]["geometry"],
        serde_json::json!({"type": "image", "of": 4, "pattern": 3, "index": {"at": 4}})
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);

    // What a file may not hold is an error, not a panic or a document.
    let with = |from: &str, to: &str| {
        assert!(json.contains(from), "`{from}` is not in the manifest");
        from_manifest_json(json.replacen(from, to, 1).as_bytes())
    };
    for (from, to) in [
        ("\"pattern\": 1", "\"pattern\": 9"),
        ("\"of\": 2", "\"of\": 5"),
        ("\"index\": \"last\"", "\"index\": \"first\""),
        ("\"next_pattern_id\": 4", "\"next_pattern_id\": 2"),
        ("\"type\": \"chain\"", "\"type\": \"spiral\""),
        ("\"from\": 1", "\"from\": 4"),
    ] {
        assert!(with(from, to).is_err(), "{from} -> {to}");
    }
    // A version-17 file has no patterns; it reads as it is.
    let older = edited(&version_field(), "\"format_version\": 17");
    assert_eq!(
        from_manifest_json(older.as_bytes()).unwrap(),
        as_before_79(small())
    );
}

/// Places of image points in a file that are not in the form a document
/// keeps them (of an entity that is no image point, of no entity, twice
/// for one image, out of order) are dropped on reading with a
/// warning, not a reason to refuse the file: a place is where the next
/// solve starts carrying an image from, not part of the design. A million
/// of them read in about a second, not quadratic: four times as many
/// cost less than eight times the work (`craft3d_testkit::cost`, which
/// a busy machine does not stretch), checked first so that a quadratic
/// reader fails there and not after hours at a million.
#[test]
fn stale_image_places_are_dropped_on_reading() {
    use craft3d_doc::{ImagePlace, InstanceIndex, PlaceMap, SketchPatternLayout};
    let mut doc = small();
    let mut sketch = Sketch::new(SketchPlane::default());
    let a = sketch.add_point(0.0, 0.0).unwrap();
    let b = sketch.add_point(1.0, 0.0).unwrap();
    let run = sketch.add_line(a, b, false).unwrap();
    sketch
        .add_pattern(
            vec![run],
            Expr::new("3"),
            SketchPatternLayout::Chain { from: a, to: b },
        )
        .unwrap();
    let last = sketch.image_point(b, InstanceIndex::Last).unwrap();
    let second = sketch.image_point(b, InstanceIndex::At(1)).unwrap();
    let good = |entity, x: f64| ImagePlace {
        entity,
        at: [x, 0.0],
        map: Some(PlaceMap::Chain { k: x }),
    };
    // `last` was made first: the lower id.
    sketch.image_places = vec![good(last, 3.0), good(second, 2.0)];
    doc.add_feature(Some("Run"), FeatureKind::Sketch(sketch.clone()))
        .unwrap();
    doc.validate().unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    let hostile = vec![
        // Out of order, and the second one again.
        serde_json::json!({"entity": second.0, "at": [2.0, 0.0], "map": {"type": "chain", "k": 2.0}}),
        serde_json::json!({"entity": last.0, "at": [3.0, 0.0], "map": {"type": "chain", "k": 3.0}}),
        serde_json::json!({"entity": second.0, "at": [9.0, 9.0]}),
        // A point, a line, no entity, one beyond every id.
        serde_json::json!({"entity": a.0, "at": [0.0, 0.0]}),
        serde_json::json!({"entity": run.0, "at": [0.0, 0.0]}),
        serde_json::json!({"entity": 0, "at": [0.0, 0.0]}),
        serde_json::json!({"entity": u64::MAX, "at": [0.0, 0.0]}),
    ];
    let with_stale = |count: u64| {
        let mut value = value.clone();
        let mut hostile = hostile.clone();
        for i in 0..count {
            hostile.push(serde_json::json!({"entity": 1000 + i % 977, "at": [0.0, 0.0]}));
        }
        value["document"]["features"][1]["kind"]["image_places"] =
            serde_json::Value::Array(hostile);
        value.to_string()
    };
    let texts = [with_stale(12_500), with_stale(50_000)];
    craft3d_testkit::cost::assert_not_quadratic(
        "reading stale image places",
        (12_500, 50_000),
        |n| {
            let text = &texts[usize::from(n == 50_000)];
            craft3d_format::from_manifest_json_noted(text.as_bytes()).unwrap();
        },
    );
    let text = with_stale(1_000_000);
    // And an absolute bound at a million: a reader linear but ten times
    // slower, or one whose growth shows only past 50 000, fails here
    // (about 2 s of this thread's work in a debug build).
    let clock = craft3d_testkit::cost::WorkClock::start();
    let (read, notes) = craft3d_format::from_manifest_json_noted(text.as_bytes()).unwrap();
    let work = clock.elapsed();
    assert!(work < std::time::Duration::from_secs(20), "{work:?}");
    let Some(FeatureKind::Sketch(read)) = read.features.get(1).map(|f| &f.kind) else {
        panic!("no sketch");
    };
    assert_eq!(read.image_places, sketch.image_places);
    assert_eq!(notes.len(), 1, "{notes:?}");
    assert!(
        notes[0].contains("1000005 image places dropped"),
        "{notes:?}"
    );
    // A document keeps them in that form: validate holds it to it.
    let mut bad = sketch.clone();
    bad.image_places.reverse();
    assert!(bad.validate().is_err());
    let mut bad = sketch.clone();
    bad.image_places.push(good(a, 0.0));
    assert!(bad.validate().is_err());
    let mut bad = sketch.clone();
    bad.image_places[0].at[0] = f64::NAN;
    assert!(bad.validate().is_err());
    let mut bad = sketch;
    bad.image_places[1].map = Some(PlaceMap::Turn {
        angle: f64::INFINITY,
        at: [0.0, 0.0],
    });
    assert!(bad.validate().is_err());
}

/// Where image points lay in the stored solution (version 20): a list of
/// entity and coordinates on the sketch, written only when there is one.
#[test]
fn image_places_are_written_like_this_and_round_trip() {
    use craft3d_doc::{ImagePlace, InstanceIndex, PlaceMap, SketchPatternLayout};
    let mut doc = small();
    let mut sketch = Sketch::new(SketchPlane::default());
    let a = sketch.add_point(0.0, 0.0).unwrap();
    let b = sketch.add_point(1.0, 0.0).unwrap();
    let run = sketch.add_line(a, b, false).unwrap();
    sketch
        .add_pattern(
            vec![run],
            Expr::new("3"),
            SketchPatternLayout::Chain { from: a, to: b },
        )
        .unwrap();
    let last = sketch.image_point(b, InstanceIndex::Last).unwrap();
    sketch.image_places = vec![ImagePlace {
        entity: last,
        at: [3.0, -0.25],
        map: Some(PlaceMap::Chain { k: 2.0 }),
    }];
    doc.add_feature(Some("Run"), FeatureKind::Sketch(sketch))
        .unwrap();
    doc.validate().unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    assert_eq!(
        value["document"]["features"][1]["kind"]["image_places"],
        serde_json::json!([{"entity": last.0, "at": [3.0, -0.25], "map": {"type": "chain", "k": 2.0}}])
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // Not written when there are none.
    assert!(!to_manifest_json(&small()).unwrap().contains("image_places"));
    // A field it does not know is an error, not a place.
    let odd = json.replacen("\"image_places\"", "\"image_spots\"", 1);
    assert!(from_manifest_json(odd.as_bytes()).is_err());
    // A version-19 file has none; it reads as it is.
    let older = edited(&version_field(), "\"format_version\": 19");
    assert_eq!(
        from_manifest_json(older.as_bytes()).unwrap(),
        as_before_79(small())
    );
}

/// Version 69: a periodic spline says so (`periodic`, written only when
/// true), round trips, and one that does not close is refused, not read.
#[test]
fn a_periodic_spline_is_written_like_this_and_round_trips() {
    assert_eq!(FORMAT_VERSION, 79);
    let mut doc = small();
    let mut sketch = Sketch::new(SketchPlane::default());
    let p: Vec<EntityId> = [(0.0, 0.0), (4.0, 1.0), (5.0, 5.0), (1.0, 4.0)]
        .into_iter()
        .map(|(x, y)| sketch.add_point(x, y).unwrap())
        .collect();
    sketch
        .add_periodic_spline(3, vec![p[0], p[1], p[2], p[3], p[0]], false)
        .unwrap();
    assert!(
        sketch
            .add_periodic_spline(3, vec![p[0], p[1], p[2], p[3]], false)
            .is_err()
    );
    doc.add_feature(Some("Ring"), FeatureKind::Sketch(sketch))
        .unwrap();
    doc.validate().unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], 79);
    assert_eq!(
        value["document"]["features"][1]["kind"]["entities"][4]["geometry"],
        serde_json::json!({"type": "spline", "degree": 3, "control": [1, 2, 3, 4, 1], "periodic": true})
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // Open but said periodic: refused.
    let mut value = value;
    value["document"]["features"][1]["kind"]["entities"][4]["geometry"]["control"] =
        serde_json::json!([1, 2, 3, 4]);
    assert!(from_manifest_json(value.to_string().as_bytes()).is_err());
}

#[test]
fn a_spline_is_written_like_this_and_round_trips() {
    let mut doc = small();
    let mut sketch = Sketch::new(SketchPlane::default());
    let p: Vec<EntityId> = [(0.0, 0.0), (1.0, 2.5), (3.0, -1e-7), (4e6, 0.0)]
        .into_iter()
        .map(|(x, y)| sketch.add_point(x, y).unwrap())
        .collect();
    let open = sketch.add_spline(3, p.clone(), false).unwrap();
    let closed = sketch
        .add_spline(2, vec![p[0], p[2], p[1], p[0]], true)
        .unwrap();
    sketch.add_line(p[3], p[0], false).unwrap();
    sketch
        .add_constraint(ConstraintKind::Tangent { a: open, b: closed })
        .unwrap();
    doc.add_feature(Some("Hull"), FeatureKind::Sketch(sketch))
        .unwrap();
    doc.validate().unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    let entities = &value["document"]["features"][1]["kind"]["entities"];
    assert_eq!(
        entities[4],
        serde_json::json!({"id": 5, "construction": false,
            "geometry": {"type": "spline", "degree": 3, "control": [1, 2, 3, 4]}})
    );
    assert_eq!(
        entities[5],
        serde_json::json!({"id": 6, "construction": true,
            "geometry": {"type": "spline", "degree": 2, "control": [1, 3, 2, 1]}})
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);

    // A spline a file may not hold: each is an error, not a panic and not
    // a document.
    let with = |from: &str, to: &str| {
        assert!(json.contains(from), "`{from}` is not in the manifest");
        from_manifest_json(json.replacen(from, to, 1).as_bytes())
    };
    let degree = "\"degree\": 3";
    for bad in ["0", "8", "-1", "4294967296", "2.5", "\"3\"", "null"] {
        assert!(
            with(degree, &format!("\"degree\": {bad}")).is_err(),
            "degree {bad}"
        );
    }
    let control = "\"control\": [\n                  1,\n                  2,\n                  3,\n                  4\n                ]";
    for bad in [
        "[1, 2, 3]",
        "[]",
        "[1, 2, 2, 4]",
        "[1, 2, 3, 99]",
        "[1, 2, 3, 5]",
        "7",
    ] {
        assert!(
            with(control, &format!("\"control\": {bad}")).is_err(),
            "control {bad}"
        );
    }
    assert!(with(degree, "\"degree\": 3, \"weights\": [1, 1, 1, 1]").is_err());
}

/// A version-5 file, as written before sketches had splines. Never edit
/// this.
#[test]
fn a_version_5_file_opens_unchanged_and_is_saved_as_the_current_version() {
    let v5 = r#"{"format": "3dcraft", "format_version": 5, "document": {
        "units": {"length": "mm", "angle": "deg"},
        "tolerance": {"linear": 1e-6, "angular": 1e-9},
        "variables": [{"name": "d", "expr": "8 mm"}],
        "features": [
          {"id": 1, "name": "Profile", "suppressed": false, "kind": {"type": "sketch",
            "plane": {"type": "world", "plane": "xy", "offset": "0"},
            "entities": [
              {"id": 1, "construction": false, "geometry": {"type": "point", "x": 0.0, "y": 0.0}},
              {"id": 2, "construction": false, "geometry": {"type": "point", "x": 4.0, "y": 0.0}},
              {"id": 3, "construction": false, "geometry": {"type": "point", "x": 4.0, "y": 3.0}},
              {"id": 4, "construction": false, "geometry": {"type": "line", "start": 1, "end": 2}},
              {"id": 5, "construction": false, "geometry": {"type": "line", "start": 2, "end": 3}},
              {"id": 6, "construction": false, "geometry": {"type": "arc", "center": 2, "start": 3, "end": 1}},
              {"id": 7, "construction": true, "geometry": {"type": "circle", "center": 1, "radius": 1.5}}],
            "constraints": [{"id": 1, "kind": {"type": "tangent", "a": 4, "b": 7}}],
            "next_entity_id": 8, "next_constraint_id": 2}},
          {"id": 2, "name": "Body", "suppressed": false,
            "kind": {"type": "revolve", "sketch": 1, "axis": {"type": "x"}, "angle": "90 deg", "symmetric": false}},
          {"id": 3, "name": "Moved", "suppressed": false,
            "kind": {"type": "transform", "source": 2, "translate": ["d", "0", "0"],
                     "pivot": ["0", "0", "0"], "axis": ["0", "0", "1"], "angle": "0 deg",
                     "keep": false}}],
        "rollback": null, "next_feature_id": 4}}"#;
    let doc = match from_manifest_json(v5.as_bytes()) {
        Ok(doc) => doc,
        Err(error) => panic!("{error}"),
    };
    let FeatureKind::Sketch(profile) = &doc.features[0].kind else {
        panic!()
    };
    assert_eq!(profile.entities.len(), 7);
    assert_eq!(profile.entities[5].geometry.type_name(), "arc");
    assert_eq!(doc.features[1].kind.type_name(), "revolve");
    let saved = to_manifest_json(&doc).unwrap();
    assert!(saved.contains(&version_field()), "{saved}");
    assert!(!saved.contains("spline"), "{saved}");
    assert_eq!(from_manifest_json(saved.as_bytes()).unwrap(), doc);
}

#[test]
fn datum_planes_are_written_like_this_and_round_trip() {
    use craft3d_doc::{
        AxisRef, DatumPlane, Mirror, NameRole, PersistentName, PlaneBy, PlaneRef, PointRef,
        WorldAxis,
    };
    let mut doc = small();
    let face = |n: u64| PersistentName::new(FeatureId(1), NameRole::Face, vec![n]);
    let plane = |doc: &mut Document, by: PlaneBy| {
        doc.add_feature(None, FeatureKind::DatumPlane(DatumPlane { by }))
            .unwrap()
    };
    let shelf = plane(
        &mut doc,
        PlaneBy::Offset {
            from: PlaneRef::Face { face: face(1) },
            distance: Expr::new("width / 4"),
        },
    );
    plane(
        &mut doc,
        PlaneBy::Offset {
            from: PlaneRef::World {
                plane: WorldPlane::Yz,
            },
            distance: Expr::new("-3 mm"),
        },
    );
    plane(
        &mut doc,
        PlaneBy::Angle {
            from: PlaneRef::Datum { feature: shelf },
            about: AxisRef::Edge {
                between: [face(1), face(5)],
            },
            angle: Expr::new("30 deg"),
        },
    );
    plane(
        &mut doc,
        PlaneBy::Angle {
            from: PlaneRef::World {
                plane: WorldPlane::Xy,
            },
            about: AxisRef::World { axis: WorldAxis::X },
            angle: Expr::new("width * 1 deg / 1 mm"),
        },
    );
    plane(
        &mut doc,
        PlaneBy::ThreePoints {
            points: [
                PointRef::At {
                    position: exprs(["width", "0", "0"]),
                },
                PointRef::Vertex {
                    vertex: PersistentName::new(FeatureId(1), NameRole::Vertex, vec![6]),
                },
                PointRef::At {
                    position: exprs(["0", "0", "1 in"]),
                },
            ],
        },
    );
    doc.add_feature(
        Some("On the shelf"),
        FeatureKind::Sketch(Sketch::new(SketchPlane::Datum {
            plane: shelf,
            offset: Expr::new("1 mm"),
        })),
    )
    .unwrap();
    doc.add_feature(
        None,
        FeatureKind::Mirror(Mirror {
            source: FeatureId(1),
            point: exprs(["0", "0", "0"]),
            normal: exprs(["0", "0", "1"]),
            plane: Some(shelf),
            keep: true,
        }),
    )
    .unwrap();
    assert_eq!(doc.validate(), Ok(()));
    assert_eq!(doc.features[1].name, "Plane1");

    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    // Datums raised no version: nothing an earlier file holds changed
    // meaning. (7 is the chamfer's, 8 the loft's, 9 the fillet's, 10 the
    // sweep's.)
    assert_eq!(value["format_version"], FORMAT_VERSION);
    let face_json = |n: u64| serde_json::json!({"feature": 1, "role": "face", "sources": [n]});
    let kinds: Vec<&serde_json::Value> = value["document"]["features"]
        .as_array()
        .unwrap()
        .iter()
        .skip(1)
        .map(|f| &f["kind"])
        .collect();
    let written = [
        serde_json::json!({"type": "datumPlane", "by": {"type": "offset",
            "from": {"type": "face", "face": face_json(1)}, "distance": "width / 4"}}),
        serde_json::json!({"type": "datumPlane", "by": {"type": "offset",
            "from": {"type": "world", "plane": "yz"}, "distance": "-3 mm"}}),
        serde_json::json!({"type": "datumPlane", "by": {"type": "angle",
            "from": {"type": "datum", "feature": 2},
            "about": {"type": "edge", "between": [face_json(1), face_json(5)]},
            "angle": "30 deg"}}),
        serde_json::json!({"type": "datumPlane", "by": {"type": "angle",
            "from": {"type": "world", "plane": "xy"},
            "about": {"type": "world", "axis": "x"},
            "angle": "width * 1 deg / 1 mm"}}),
        serde_json::json!({"type": "datumPlane", "by": {"type": "threePoints", "points": [
            {"type": "at", "position": ["width", "0", "0"]},
            {"type": "vertex", "vertex": {"feature": 1, "role": "vertex", "sources": [6]}},
            {"type": "at", "position": ["0", "0", "1 in"]}]}}),
        serde_json::json!({"type": "sketch",
            "plane": {"type": "datum", "plane": 2, "offset": "1 mm"},
            "entities": [], "constraints": [], "next_entity_id": 1, "next_constraint_id": 1}),
        serde_json::json!({"type": "mirror", "source": 1, "point": ["0", "0", "0"],
            "normal": ["0", "0", "1"], "plane": 2, "keep": true}),
    ];
    assert_eq!(kinds.len(), written.len());
    for (kind, expected) in kinds.iter().zip(&written) {
        assert_eq!(*kind, expected);
    }
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);

    // A mirror without a datum plane is written without the field: a file
    // that uses no datum is the file an earlier build wrote.
    let FeatureKind::Mirror(mirror) = &mut doc.features[7].kind else {
        panic!("the last feature is the mirror")
    };
    mirror.plane = None;
    let plain: serde_json::Value = serde_json::from_str(&to_manifest_json(&doc).unwrap()).unwrap();
    assert!(
        plain["document"]["features"][7]["kind"]
            .get("plane")
            .is_none()
    );

    // What is not a way to place a plane is refused; a name that is not
    // one makes the document invalid.
    let with = |by: &str| {
        let mut value = value.clone();
        value["document"]["features"][1]["kind"]["by"] = serde_json::from_str(by).unwrap();
        from_manifest_json(serde_json::to_string(&value).unwrap().as_bytes())
    };
    assert!(
        with(r#"{"type": "offset", "from": {"type": "world", "plane": "xy"}, "distance": "1"}"#)
            .is_ok()
    );
    assert!(with(r#"{"type": "offset", "from": {"type": "world", "plane": "xy"}}"#).is_err());
    assert!(
        with(r#"{"type": "offset", "from": {"type": "world", "plane": "xz"}, "distance": "1"}"#)
            .is_err()
    );
    assert!(with(r#"{"type": "offset", "from": {"type": "datum", "feature": 2}, "distance": "1", "angle": "1"}"#).is_err());
    assert!(with(r#"{"type": "tangent", "from": {"type": "world", "plane": "xy"}}"#).is_err());
    assert!(
        with(r#"{"type": "threePoints", "points": [{"type": "at", "position": ["0", "0", "0"]}]}"#)
            .is_err()
    );
    assert!(
        with(r#"{"type": "offset", "from": {"type": "face", "face": {"feature": 1, "role": "copy", "sources": [0]}}, "distance": "1"}"#)
            .is_err(),
        "a copy of nothing is not a name"
    );
    // A reference to a feature that is not there, or to itself, is a file
    // that loads; the datum fails at regeneration, with the reason.
    for feature in [2, 99] {
        let by = format!(
            r#"{{"type": "offset", "from": {{"type": "datum", "feature": {feature}}}, "distance": "1"}}"#
        );
        assert!(with(&by).is_ok_and(|doc| doc.validate().is_ok()));
    }
}

#[test]
fn datum_axes_are_written_like_this_and_round_trip() {
    use craft3d_doc::{
        AxisBy, AxisRef, DatumAxis, DatumPlane, NameRole, Pattern, PatternLayout, PersistentName,
        PlaneBy, PlaneRef, PointRef, Revolve, RevolveAxis,
    };
    let mut doc = small();
    let face = |n: u64| PersistentName::new(FeatureId(1), NameRole::Face, vec![n]);
    let axis = |doc: &mut Document, by: AxisBy| {
        doc.add_feature(None, FeatureKind::DatumAxis(DatumAxis { by }))
            .unwrap()
    };
    let through = axis(
        &mut doc,
        AxisBy::TwoPoints {
            points: [
                PointRef::At {
                    position: exprs(["width", "0", "0"]),
                },
                PointRef::Vertex {
                    vertex: PersistentName::new(FeatureId(1), NameRole::Vertex, vec![6]),
                },
            ],
        },
    );
    axis(
        &mut doc,
        AxisBy::Edge {
            between: [face(1), face(5)],
        },
    );
    axis(&mut doc, AxisBy::Face { face: face(0) });
    axis(
        &mut doc,
        AxisBy::TwoPlanes {
            planes: [
                PlaneRef::World {
                    plane: WorldPlane::Zx,
                },
                PlaneRef::Face { face: face(1) },
            ],
        },
    );
    doc.add_feature(
        None,
        FeatureKind::DatumPlane(DatumPlane {
            by: PlaneBy::Angle {
                from: PlaneRef::World {
                    plane: WorldPlane::Xy,
                },
                about: AxisRef::Datum { feature: through },
                angle: Expr::new("12 deg"),
            },
        }),
    )
    .unwrap();
    let sketch = doc
        .add_feature(None, FeatureKind::Sketch(Sketch::default()))
        .unwrap();
    doc.add_feature(
        None,
        FeatureKind::Revolve(Revolve {
            sketch,
            axis: RevolveAxis::Datum { axis: through },
            angle: Expr::new("90 deg"),
            symmetric: false,
        }),
    )
    .unwrap();
    let circular = |about| {
        FeatureKind::Pattern(Pattern {
            source: FeatureId(1),
            count: Expr::new("3"),
            layout: PatternLayout::Circular {
                point: exprs(["0", "0", "0"]),
                axis: exprs(["0", "0", "1"]),
                angle: Expr::new("120 deg"),
                step: None,
                about,
            },
        })
    };
    doc.add_feature(None, circular(Some(through))).unwrap();
    doc.add_feature(None, circular(None)).unwrap();
    assert_eq!(doc.validate(), Ok(()));
    assert_eq!(doc.features[1].name, "Axis1");

    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    let face_json = |n: u64| serde_json::json!({"feature": 1, "role": "face", "sources": [n]});
    let kind = |index: usize| &value["document"]["features"][index]["kind"];
    let written = [
        serde_json::json!({"type": "datumAxis", "by": {"type": "twoPoints", "points": [
            {"type": "at", "position": ["width", "0", "0"]},
            {"type": "vertex", "vertex": {"feature": 1, "role": "vertex", "sources": [6]}}]}}),
        serde_json::json!({"type": "datumAxis", "by": {"type": "edge",
            "between": [face_json(1), face_json(5)]}}),
        serde_json::json!({"type": "datumAxis", "by": {"type": "face", "face": face_json(0)}}),
        serde_json::json!({"type": "datumAxis", "by": {"type": "twoPlanes", "planes": [
            {"type": "world", "plane": "zx"}, {"type": "face", "face": face_json(1)}]}}),
        serde_json::json!({"type": "datumPlane", "by": {"type": "angle",
            "from": {"type": "world", "plane": "xy"},
            "about": {"type": "datum", "feature": 2}, "angle": "12 deg"}}),
    ];
    for (index, expected) in written.iter().enumerate() {
        assert_eq!(kind(index + 1), expected);
    }
    assert_eq!(
        *kind(7),
        serde_json::json!({"type": "revolve", "sketch": 7,
            "axis": {"type": "datum", "axis": 2}, "angle": "90 deg", "symmetric": false})
    );
    assert_eq!(
        kind(8)["layout"],
        serde_json::json!({"type": "circular", "point": ["0", "0", "0"],
            "axis": ["0", "0", "1"], "angle": "120 deg", "about": 2})
    );
    // A pattern about a line of its own is written as before datums.
    assert_eq!(
        kind(9)["layout"],
        serde_json::json!({"type": "circular", "point": ["0", "0", "0"],
            "axis": ["0", "0", "1"], "angle": "120 deg"})
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);

    let with = |by: &str| {
        let mut value = value.clone();
        value["document"]["features"][1]["kind"]["by"] = serde_json::from_str(by).unwrap();
        from_manifest_json(serde_json::to_string(&value).unwrap().as_bytes())
    };
    assert!(
        with(r#"{"type": "face", "face": {"feature": 1, "role": "face", "sources": [0]}}"#).is_ok()
    );
    assert!(with(r#"{"type": "face"}"#).is_err());
    assert!(
        with(r#"{"type": "twoPlanes", "planes": [{"type": "world", "plane": "xy"}]}"#).is_err()
    );
    assert!(with(r#"{"type": "edge", "between": []}"#).is_err());
    assert!(
        with(r#"{"type": "normal", "face": {"feature": 1, "role": "face", "sources": [0]}}"#)
            .is_err()
    );
    assert!(
        with(r#"{"type": "face", "face": {"feature": 1, "role": "face", "sources": [0, 1]}}"#)
            .is_err(),
        "a face of a primitive has one number"
    );
}

#[test]
fn datum_points_are_written_like_this_and_round_trip() {
    use craft3d_doc::{AxisBy, DatumAxis, DatumPoint, NameRole, PersistentName, PointRef};
    let mut doc = small();
    let face = |n: u64| PersistentName::new(FeatureId(1), NameRole::Face, vec![n]);
    let point = |doc: &mut Document, at: PointRef| {
        doc.add_feature(None, FeatureKind::DatumPoint(DatumPoint { at }))
            .unwrap()
    };
    let free = point(
        &mut doc,
        PointRef::At {
            position: exprs(["width", "0", "1 in"]),
        },
    );
    point(
        &mut doc,
        PointRef::Vertex {
            vertex: PersistentName::new(FeatureId(1), NameRole::Vertex, vec![6]),
        },
    );
    point(
        &mut doc,
        PointRef::Center {
            between: [face(0), face(2)],
        },
    );
    doc.add_feature(
        None,
        FeatureKind::DatumAxis(DatumAxis {
            by: AxisBy::TwoPoints {
                points: [
                    PointRef::Datum { feature: free },
                    PointRef::Center {
                        between: [face(0), face(1)],
                    },
                ],
            },
        }),
    )
    .unwrap();
    assert_eq!(doc.validate(), Ok(()));
    assert_eq!(doc.features[1].name, "Point1");
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    let face_json = |n: u64| serde_json::json!({"feature": 1, "role": "face", "sources": [n]});
    let written = [
        serde_json::json!({"type": "datumPoint",
            "at": {"type": "at", "position": ["width", "0", "1 in"]}}),
        serde_json::json!({"type": "datumPoint", "at": {"type": "vertex",
            "vertex": {"feature": 1, "role": "vertex", "sources": [6]}}}),
        serde_json::json!({"type": "datumPoint", "at": {"type": "center",
            "between": [face_json(0), face_json(2)]}}),
        serde_json::json!({"type": "datumAxis", "by": {"type": "twoPoints", "points": [
            {"type": "datum", "feature": 2},
            {"type": "center", "between": [face_json(0), face_json(1)]}]}}),
    ];
    for (index, expected) in written.iter().enumerate() {
        assert_eq!(&value["document"]["features"][index + 1]["kind"], expected);
    }
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);

    let with = |at: &str| {
        let mut value = value.clone();
        value["document"]["features"][1]["kind"]["at"] = serde_json::from_str(at).unwrap();
        from_manifest_json(serde_json::to_string(&value).unwrap().as_bytes())
    };
    assert!(with(r#"{"type": "at", "position": ["0", "0", "0"]}"#).is_ok());
    assert!(with(r#"{"type": "at", "position": ["0", "0"]}"#).is_err());
    assert!(with(r#"{"type": "at", "position": [0, 0, 0]}"#).is_err());
    assert!(with(r#"{"type": "midpoint", "between": []}"#).is_err());
    assert!(with(r#"{"type": "datum", "feature": 2, "offset": "1"}"#).is_err());
    assert!(with(r#"["0", "0", "0"]"#).is_err());
}

/// A vertex and an edge of a boolean are named by their faces: the name
/// lists them, in the file as in the document.
#[test]
fn a_name_by_faces_is_written_like_this_and_round_trips() {
    use craft3d_doc::{DatumPoint, PersistentName, PointRef};
    let mut doc = small();
    let name = |text: &str| text.parse::<PersistentName>().unwrap();
    let corner = name(
        "F1:corner[F1:copy(0)/F1:face(1),F1:copy(0)/F1:face(2)|F1:copy(1)/F1:endCap(e3,e4)](1)",
    );
    doc.add_feature(
        None,
        FeatureKind::DatumPoint(DatumPoint {
            at: PointRef::Vertex {
                vertex: PersistentName::copy(FeatureId(1), 2, corner.clone()),
            },
        }),
    )
    .unwrap();
    assert_eq!(doc.validate(), Ok(()));
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    let face = |n: u64| {
        serde_json::json!({"feature": 1, "role": "copy", "sources": [0],
            "of": {"feature": 1, "role": "face", "sources": [n]}})
    };
    let cap = serde_json::json!({"feature": 1, "role": "copy", "sources": [1],
        "of": {"feature": 1, "role": "endCap", "sources": [3, 4]}});
    let written = serde_json::json!({"feature": 1, "role": "copy", "sources": [2],
        "of": {"feature": 1, "role": "corner", "sources": [1],
               "faces": {"on": [face(1), face(2)], "near": [cap.clone()]}}});
    let stored = &value["document"]["features"][1]["kind"]["at"]["vertex"];
    assert_eq!(stored, &written);
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);

    let with = |vertex: serde_json::Value| {
        let mut value = value.clone();
        value["document"]["features"][1]["kind"]["at"]["vertex"] = vertex;
        from_manifest_json(serde_json::to_string(&value).unwrap().as_bytes())
    };
    let by = |faces: serde_json::Value| serde_json::json!({"feature": 1, "role": "corner", "sources": [], "faces": faces});
    // The faces in another order are the same name.
    let turned = with(by(serde_json::json!({"on": [face(2), face(1)]}))).unwrap();
    let FeatureKind::DatumPoint(point) = &turned.features[1].kind else {
        panic!()
    };
    assert_eq!(
        point.at,
        PointRef::Vertex {
            vertex: name("F1:corner[F1:copy(0)/F1:face(1),F1:copy(0)/F1:face(2)]")
        }
    );
    // A vertex on no face at all, and one with nothing near it, are names.
    assert!(with(by(serde_json::json!({}))).is_ok());
    assert!(with(serde_json::json!({"feature": 1, "role": "corner", "sources": []})).is_ok());
    // What is not a name is refused, never read as another.
    for (damaged, why) in [
        (
            by(serde_json::json!({"on": [by(serde_json::json!({"on": [face(1)]}))]})),
            "nested",
        ),
        (
            by(serde_json::json!({"on": [{"feature": 1, "role": "vertex", "sources": [1]}]})),
            "not a face",
        ),
        (
            by(serde_json::json!({"on": [face(1)], "far": []})),
            "an unknown field",
        ),
        (by(serde_json::json!([face(1)])), "a list"),
        (
            serde_json::json!({"feature": 1, "role": "face", "sources": [1],
                               "faces": {"on": [face(1)]}}),
            "a face that lists faces",
        ),
        (
            serde_json::json!({"feature": 1, "role": "corner", "sources": [1, 2],
                               "faces": {"on": [face(1)]}}),
            "two numbers",
        ),
        (
            serde_json::json!({"feature": 1, "role": "copy", "sources": [0],
                "of": face(1), "faces": {"on": [face(1)]}}),
            "a copy that lists faces",
        ),
    ] {
        assert!(with(damaged).is_err(), "{why}");
    }
}

/// A version-6 file, as written before chamfers. Never edit this.
#[test]
fn a_version_6_file_opens_unchanged_and_is_saved_as_the_current_version() {
    let v6 = r#"{"format": "3dcraft", "format_version": 6, "document": {
        "units": {"length": "mm", "angle": "deg"},
        "tolerance": {"linear": 1e-6, "angular": 1e-9},
        "variables": [{"name": "d", "expr": "8 mm"}],
        "features": [
          {"id": 1, "name": "Profile", "suppressed": false, "kind": {"type": "sketch",
            "plane": {"type": "world", "plane": "xy", "offset": "0"},
            "entities": [
              {"id": 1, "construction": false, "geometry": {"type": "point", "x": 0.0, "y": 0.0}},
              {"id": 2, "construction": false, "geometry": {"type": "point", "x": 4.0, "y": 0.0}},
              {"id": 3, "construction": false, "geometry": {"type": "point", "x": 4.0, "y": 3.0}},
              {"id": 4, "construction": false, "geometry": {"type": "point", "x": 0.0, "y": 3.0}},
              {"id": 5, "construction": false, "geometry": {"type": "spline", "degree": 3, "control": [1, 2, 3, 4]}},
              {"id": 6, "construction": false, "geometry": {"type": "line", "start": 4, "end": 1}}],
            "constraints": [],
            "next_entity_id": 7, "next_constraint_id": 1}},
          {"id": 2, "name": "Body", "suppressed": false,
            "kind": {"type": "extrude", "sketch": 1, "distance": "d", "symmetric": false}},
          {"id": 3, "name": "Top", "suppressed": false,
            "kind": {"type": "datumPlane", "by": {"type": "offset",
              "from": {"type": "face", "face": {"feature": 2, "role": "endCap", "sources": [5, 6]}},
              "distance": "1 mm"}}}],
        "rollback": null, "next_feature_id": 4}}"#;
    let doc = match from_manifest_json(v6.as_bytes()) {
        Ok(doc) => doc,
        Err(error) => panic!("{error}"),
    };
    assert_eq!(doc.features[1].kind.type_name(), "extrude");
    assert_eq!(doc.features[2].kind.type_name(), "datumPlane");
    let saved = to_manifest_json(&doc).unwrap();
    assert!(saved.contains(&version_field()), "{saved}");
    assert!(!saved.contains("chamfer"), "{saved}");
    assert_eq!(from_manifest_json(saved.as_bytes()).unwrap(), doc);
}

#[test]
fn a_chamfer_is_written_like_this_and_round_trips() {
    use craft3d_doc::{Chamfer, ChamferSize, NameRole, PersistentName};
    let face = |n: u64| PersistentName::new(FeatureId(1), NameRole::Face, vec![n]);
    let face_json = |n: u64| serde_json::json!({"feature": 1, "role": "face", "sources": [n]});
    let sizes = [
        (
            ChamferSize::Equal {
                distance: Expr::new("width / 20"),
            },
            serde_json::json!({"type": "equal", "distance": "width / 20"}),
        ),
        (
            ChamferSize::TwoDistances {
                distance: Expr::new("2 mm"),
                second: Expr::new("1 mm"),
            },
            serde_json::json!({"type": "twoDistances", "distance": "2 mm", "second": "1 mm"}),
        ),
        (
            ChamferSize::DistanceAngle {
                distance: Expr::new("2 mm"),
                angle: Expr::new("30 deg"),
            },
            serde_json::json!({"type": "distanceAngle", "distance": "2 mm", "angle": "30 deg"}),
        ),
    ];
    for (size, size_json) in sizes {
        let mut doc = small();
        doc.add_feature(
            Some("Bevel"),
            FeatureKind::Chamfer(Chamfer {
                edges: vec![
                    EdgeRef::Faces([face(1), face(2)]),
                    EdgeRef::Faces([face(5), face(1)]),
                ],
                size,
                chain: false,
            }),
        )
        .unwrap();
        // A sketch on the chamfer face and one on the corner: the roles a
        // chamfer adds.
        for (role, sources) in [
            (NameRole::Chamfer, vec![0]),
            (NameRole::Chamfer, vec![1, 2]),
            (NameRole::ChamferCorner, vec![0, 1, 2]),
        ] {
            let name = PersistentName::new(FeatureId(2), role, sources);
            assert_eq!(name.to_string().parse::<PersistentName>().unwrap(), name);
            assert_eq!(name.check(), Ok(()));
        }
        assert_eq!(
            PersistentName::new(FeatureId(2), NameRole::Chamfer, vec![1, 2]).to_string(),
            "F2:chamfer(1,2)"
        );
        assert!("F2:chamfer()".parse::<PersistentName>().is_err());
        assert!("F2:chamfer(e1)".parse::<PersistentName>().is_err());
        assert_eq!(doc.validate(), Ok(()));
        let json = to_manifest_json(&doc).unwrap();
        let value: serde_json::Value = serde_json::from_str(&json).unwrap();
        assert_eq!(value["format_version"], FORMAT_VERSION);
        assert_eq!(
            value["document"]["features"][1]["kind"],
            serde_json::json!({
                "type": "chamfer",
                "edges": [[face_json(1), face_json(2)], [face_json(5), face_json(1)]],
                "size": size_json,
                "chain": false
            })
        );
        assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
        assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
        // `chain` may be left out; an unknown field is refused.
        let without = json.replacen(",\n          \"chain\": false", "", 1);
        assert_ne!(without, json);
        assert_eq!(from_manifest_json(without.as_bytes()).unwrap(), doc);
        let unknown = json.replacen("\"chain\": false", "\"chain\": false, \"radius\": 1", 1);
        assert!(from_manifest_json(unknown.as_bytes()).is_err());
    }
}

/// Version 8: lofts, as they are written.
#[test]
fn a_loft_is_written_like_this_and_round_trips() {
    use craft3d_doc::{EntityId, FeatureId, Loft, LoftSection, MAX_LOFT_SECTIONS};
    let mut doc = small();
    let section = |sketch: u64, start: Option<u64>| LoftSection {
        sketch: FeatureId(sketch),
        start: start.map(EntityId),
    };
    doc.add_feature(
        Some("Hull"),
        FeatureKind::Loft(Loft {
            sections: vec![section(7, None), section(9, Some(3)), section(8, None)],
            ruled: false,
            closed: false,
            guides: Vec::new(),
        }),
    )
    .unwrap();
    doc.add_feature(
        Some("Ring"),
        FeatureKind::Loft(Loft {
            sections: vec![section(7, None), section(9, None), section(8, None)],
            ruled: true,
            closed: true,
            guides: Vec::new(),
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    // Lofts came with version 8; the current one is written.
    assert_eq!(value["format_version"], FORMAT_VERSION);
    let features = value["document"]["features"].as_array().unwrap();
    assert_eq!(
        features[features.len() - 2]["kind"],
        serde_json::json!({"type": "loft", "sections": [
            {"sketch": 7}, {"sketch": 9, "start": 3}, {"sketch": 8}]})
    );
    assert_eq!(
        features[features.len() - 1]["kind"],
        serde_json::json!({"type": "loft", "sections": [
            {"sketch": 7}, {"sketch": 9}, {"sketch": 8}], "ruled": true, "closed": true})
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // `sections` is required; a field a section does not have is refused,
    // and so are more sections than a loft can have.
    let without = json.replace(r#""sections": ["#, r#""profiles": ["#);
    assert!(from_manifest_json(without.as_bytes()).is_err());
    let extra = json.replace(r#""start": 3"#, r#""start": 3, "twist": 1"#);
    assert_ne!(extra, json);
    assert!(from_manifest_json(extra.as_bytes()).is_err());
    let mut long = small();
    long.add_feature(
        None,
        FeatureKind::Loft(Loft {
            sections: vec![section(1, None); MAX_LOFT_SECTIONS + 1],
            ruled: false,
            closed: false,
            guides: Vec::new(),
        }),
    )
    .unwrap();
    assert!(
        to_manifest_json(&long).is_err() || {
            let json = to_manifest_json(&long).unwrap();
            from_manifest_json(json.as_bytes()).is_err()
        }
    );
}

/// A version-7 file, as written before lofts existed. Never edit this.
#[test]
fn a_version_7_file_opens_unchanged_and_is_saved_as_the_current_version() {
    let v7 = r#"{"format": "3dcraft", "format_version": 7, "document": {
        "units": {"length": "mm", "angle": "deg"},
        "tolerance": {"linear": 1e-6, "angular": 1e-9},
        "variables": [{"name": "c", "expr": "1 mm"}],
        "features": [
          {"id": 1, "name": "Block", "suppressed": false, "kind":
            {"type": "block", "position": ["0", "0", "0"], "size": ["10", "8", "6"]}},
          {"id": 2, "name": "Edge", "suppressed": false, "kind":
            {"type": "chamfer",
             "edges": [[{"feature": 1, "role": "face", "sources": [1]},
                        {"feature": 1, "role": "face", "sources": [2]}]],
             "size": {"type": "equal", "distance": "c"}, "chain": false}}],
        "rollback": null, "next_feature_id": 3}}"#;
    let doc = match from_manifest_json(v7.as_bytes()) {
        Ok(doc) => doc,
        Err(error) => panic!("{error}"),
    };
    assert_eq!(doc.features[1].kind.type_name(), "chamfer");
    let saved = to_manifest_json(&doc).unwrap();
    assert!(saved.contains(&version_field()), "{saved}");
    assert!(!saved.contains("loft"), "{saved}");
    assert_eq!(from_manifest_json(saved.as_bytes()).unwrap(), doc);
}

/// A version-8 file, as written before fillets: a loft, and a chamfer
/// with a sketch's plane on its face. Never edit this.
#[test]
fn a_version_8_file_opens_unchanged_and_is_saved_as_the_current_version() {
    let v8 = r#"{"format": "3dcraft", "format_version": 8, "document": {
        "units": {"length": "mm", "angle": "deg"},
        "tolerance": {"linear": 1e-6, "angular": 1e-9},
        "variables": [{"name": "d", "expr": "8 mm"}],
        "features": [
          {"id": 1, "name": "Base", "suppressed": false, "kind": {"type": "block",
            "position": ["0", "0", "0"], "size": ["40 mm", "30 mm", "d"]}},
          {"id": 2, "name": "Bevel", "suppressed": false, "kind": {"type": "chamfer",
            "edges": [[{"feature": 1, "role": "face", "sources": [1]},
                       {"feature": 1, "role": "face", "sources": [2]}]],
            "size": {"type": "twoDistances", "distance": "2 mm", "second": "d / 8"},
            "chain": true}},
          {"id": 3, "name": "On the bevel", "suppressed": false, "kind": {"type": "datumPlane",
            "by": {"type": "offset",
              "from": {"type": "face", "face": {"feature": 2, "role": "chamfer", "sources": [0]}},
              "distance": "1 mm"}}},
          {"id": 4, "name": "Hull", "suppressed": false, "kind": {"type": "loft",
            "sections": [{"sketch": 7}, {"sketch": 9, "start": 3}, {"sketch": 8}]}}],
        "rollback": null, "next_feature_id": 5}}"#;
    let doc = match from_manifest_json(v8.as_bytes()) {
        Ok(doc) => doc,
        Err(error) => panic!("{error}"),
    };
    assert_eq!(doc.features[1].kind.type_name(), "chamfer");
    assert_eq!(doc.features[3].kind.type_name(), "loft");
    let saved = to_manifest_json(&doc).unwrap();
    assert!(saved.contains(&version_field()), "{saved}");
    assert!(!saved.contains("fillet"), "{saved}");
    assert_eq!(from_manifest_json(saved.as_bytes()).unwrap(), doc);
}

/// Version 9: fillets, as they are written.
#[test]
fn a_fillet_is_written_like_this_and_round_trips() {
    use craft3d_doc::{Fillet, NameRole, PersistentName};
    let face = |n: u64| PersistentName::new(FeatureId(1), NameRole::Face, vec![n]);
    let face_json = |n: u64| serde_json::json!({"feature": 1, "role": "face", "sources": [n]});
    let mut doc = small();
    doc.add_feature(
        Some("Round"),
        FeatureKind::Fillet(Fillet {
            edges: vec![
                EdgeRef::Faces([face(1), face(2)]),
                EdgeRef::Faces([face(5), face(1)]),
            ],
            radius: Expr::new("width / 20"),
            chain: false,
            fade: Vec::new(),
        }),
    )
    .unwrap();
    // The roles a fillet adds: its faces and the ball in a corner.
    for (role, sources) in [
        (NameRole::Fillet, vec![0]),
        (NameRole::Fillet, vec![1, 2]),
        (NameRole::FilletCorner, vec![0, 1, 2]),
    ] {
        let name = PersistentName::new(FeatureId(2), role, sources);
        assert_eq!(name.to_string().parse::<PersistentName>().unwrap(), name);
        assert_eq!(name.check(), Ok(()));
        assert!(name.is_face());
    }
    assert_eq!(
        PersistentName::new(FeatureId(2), NameRole::Fillet, vec![1, 2]).to_string(),
        "F2:fillet(1,2)"
    );
    assert_eq!(
        PersistentName::new(FeatureId(2), NameRole::FilletCorner, vec![0, 1, 2]).to_string(),
        "F2:filletCorner(0,1,2)"
    );
    assert!("F2:fillet()".parse::<PersistentName>().is_err());
    assert!("F2:fillet(e1)".parse::<PersistentName>().is_err());
    assert_eq!(doc.validate(), Ok(()));
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    // Fillets came with version 9; the current one is written.
    assert_eq!(value["format_version"], FORMAT_VERSION);
    assert_eq!(
        value["document"]["features"][1]["kind"],
        serde_json::json!({
            "type": "fillet",
            "edges": [[face_json(1), face_json(2)], [face_json(5), face_json(1)]],
            "radius": "width / 20",
            "chain": false
        })
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // `chain` may be left out; an unknown field is refused.
    let without = json.replacen(",\n          \"chain\": false", "", 1);
    assert_ne!(without, json);
    assert_eq!(from_manifest_json(without.as_bytes()).unwrap(), doc);
    let unknown = json.replacen("\"chain\": false", "\"chain\": false, \"size\": 1", 1);
    assert!(from_manifest_json(unknown.as_bytes()).is_err());
    // A fillet without a radius is not a fillet.
    let bare = json.replacen("\"radius\": \"width / 20\",", "", 1);
    assert_ne!(bare, json);
    assert!(from_manifest_json(bare.as_bytes()).is_err());
}

/// Version 70: a fillet or a chamfer takes one edge by its own name,
/// `{"edge": name}`, with `"first": face` when a face is given with it,
/// beside the pair of faces, which is written as it always was. Every
/// form round trips, and a version-69 file of pairs reads as it did.
#[test]
fn edges_by_their_own_names_are_written_like_this_and_round_trip() {
    use craft3d_doc::{Chamfer, ChamferSize, Fillet, NameRole, PersistentName};
    assert_eq!(FORMAT_VERSION, 79);
    let face = |n: u64| PersistentName::new(FeatureId(1), NameRole::Face, vec![n]);
    let face_json = |n: u64| serde_json::json!({"feature": 1, "role": "face", "sources": [n]});
    // An edge of the fillet's body named by its faces and a face near it,
    // and a block's own edge.
    let between: PersistentName =
        "F2:between[F2:copy(0)/F1:face(1),F2:fillet(0)|F2:copy(0)/F1:face(4)]"
            .parse()
            .unwrap();
    let copy_json = |n: u64| {
        serde_json::json!({"feature": 2, "role": "copy", "sources": [0],
            "of": {"feature": 1, "role": "face", "sources": [n]}})
    };
    let between_json = serde_json::json!({"feature": 2, "role": "between", "sources": [],
        "faces": {"on": [copy_json(1), {"feature": 2, "role": "fillet", "sources": [0]}],
                  "near": [copy_json(4)]}});
    let own: PersistentName = "F1:edge(4)".parse().unwrap();
    let own_json = serde_json::json!({"feature": 1, "role": "edge", "sources": [4]});
    let mut doc = small();
    doc.add_feature(
        Some("Round"),
        FeatureKind::Fillet(Fillet {
            edges: vec![
                EdgeRef::Faces([face(1), face(2)]),
                EdgeRef::Edge {
                    edge: own.clone(),
                    first: None,
                },
            ],
            radius: Expr::new("1 mm"),
            chain: false,
            fade: Vec::new(),
        }),
    )
    .unwrap();
    doc.add_feature(
        Some("Bevel"),
        FeatureKind::Chamfer(Chamfer {
            edges: vec![
                EdgeRef::Edge {
                    edge: between.clone(),
                    first: Some(face(5)),
                },
                EdgeRef::Edge {
                    edge: between.clone(),
                    first: None,
                },
            ],
            size: ChamferSize::TwoDistances {
                distance: Expr::new("2 mm"),
                second: Expr::new("1 mm"),
            },
            chain: true,
        }),
    )
    .unwrap();
    assert_eq!(doc.validate(), Ok(()));
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], 79);
    let features = value["document"]["features"].as_array().unwrap();
    let n = features.len();
    assert_eq!(
        features[n - 2]["kind"]["edges"],
        serde_json::json!([[face_json(1), face_json(2)], {"edge": own_json}])
    );
    assert_eq!(
        features[n - 1]["kind"]["edges"],
        serde_json::json!([{"edge": between_json, "first": face_json(5)}, {"edge": between_json}])
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // An edge by name with a field it does not know, or a list of one, is
    // refused, not read.
    let unknown = json.replacen("\"edge\": {", "\"side\": 1, \"edge\": {", 1);
    assert_ne!(unknown, json);
    assert!(from_manifest_json(unknown.as_bytes()).is_err());
    let mut one = value.clone();
    one["document"]["features"][n - 2]["kind"]["edges"][0] = serde_json::json!([face_json(1)]);
    assert!(from_manifest_json(one.to_string().as_bytes()).is_err());
    // Version 69 knew pairs only; one reads as the same pair today.
    let mut older = value.clone();
    older["format_version"] = serde_json::json!(69);
    older["document"]["features"][n - 2]["kind"]["edges"] =
        serde_json::json!([[face_json(1), face_json(2)]]);
    older["document"]["features"]
        .as_array_mut()
        .unwrap()
        .truncate(n - 1);
    let read = from_manifest_json(older.to_string().as_bytes()).unwrap();
    let FeatureKind::Fillet(fillet) = &read.features[n - 2].kind else {
        panic!("not a fillet");
    };
    assert_eq!(fillet.edges, vec![EdgeRef::Faces([face(1), face(2)])]);
}

/// Version 10: sweeps, as they are written.
#[test]
fn a_sweep_is_written_like_this_and_round_trips() {
    use craft3d_doc::{FeatureId, Sweep, SweepScale};
    let mut doc = small();
    doc.add_feature(
        Some("Pipe"),
        FeatureKind::Sweep(Sweep {
            sketch: FeatureId(7),
            path: FeatureId(9),
            rail: None,
            scale: SweepScale::Uniform,
            up: None,
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    // Sweeps came with version 10; the current one is written.
    assert_eq!(value["format_version"], FORMAT_VERSION);
    let features = value["document"]["features"].as_array().unwrap();
    assert_eq!(
        features[features.len() - 1]["kind"],
        serde_json::json!({"type": "sweep", "sketch": 7, "path": 9})
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // Both sketches are required, and a field a sweep does not have is
    // refused.
    let without = json.replace(r#""path": 9"#, r#""sketch": 7"#);
    assert_ne!(without, json);
    assert!(from_manifest_json(without.as_bytes()).is_err());
    let extra = json.replace(r#""path": 9"#, r#""path": 9, "twist": "30 deg""#);
    assert_ne!(extra, json);
    assert!(from_manifest_json(extra.as_bytes()).is_err());
}

/// A sweep along two rails (format 66): the second rail and the scaling,
/// each written only when it is not the default, read back the same.
#[test]
fn a_sweep_along_two_rails_is_written_like_this_and_round_trips() {
    use craft3d_doc::{FeatureId, Sweep, SweepScale};
    assert_eq!(FORMAT_VERSION, 79);
    for (scale, written) in [
        (
            SweepScale::Uniform,
            serde_json::json!({"type": "sweep", "sketch": 7, "path": 9, "rail": 8}),
        ),
        (
            SweepScale::Width,
            serde_json::json!({"type": "sweep", "sketch": 7, "path": 9, "rail": 8, "scale": "width"}),
        ),
    ] {
        let mut doc = small();
        doc.add_feature(
            Some("Hull"),
            FeatureKind::Sweep(Sweep {
                sketch: FeatureId(7),
                path: FeatureId(9),
                rail: Some(FeatureId(8)),
                scale,
                up: None,
            }),
        )
        .unwrap();
        let json = to_manifest_json(&doc).unwrap();
        let value: serde_json::Value = serde_json::from_str(&json).unwrap();
        assert_eq!(value["format_version"], 79);
        let features = value["document"]["features"].as_array().unwrap();
        assert_eq!(features[features.len() - 1]["kind"], written);
        assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
        assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    }
    // A scaling no build knows is refused.
    let mut doc = small();
    doc.add_feature(
        Some("Hull"),
        FeatureKind::Sweep(Sweep {
            sketch: FeatureId(7),
            path: FeatureId(9),
            rail: Some(FeatureId(8)),
            scale: SweepScale::Width,
            up: None,
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let odd = json.replace(r#""scale": "width""#, r#""scale": "height""#);
    assert_ne!(odd, json);
    assert!(from_manifest_json(odd.as_bytes()).is_err());
}

/// Version 67: the up direction of a sweep along two rails, an axis as a
/// datum axis takes it, written only when given.
#[test]
fn a_sweep_with_an_up_direction_is_written_like_this_and_round_trips() {
    use craft3d_doc::{AxisRef, FeatureId, PersistentName, Sweep, SweepScale, WorldAxis};
    assert_eq!(FORMAT_VERSION, 79);
    let edge: [PersistentName; 2] = [
        "F2:side(e1)".parse().unwrap(),
        "F2:startCap".parse().unwrap(),
    ];
    for (up, written) in [
        (
            AxisRef::World { axis: WorldAxis::Y },
            serde_json::json!({"type": "world", "axis": "y"}),
        ),
        (
            AxisRef::Datum {
                feature: FeatureId(5),
            },
            serde_json::json!({"type": "datum", "feature": 5}),
        ),
        (
            AxisRef::Edge {
                between: edge.clone(),
            },
            serde_json::json!({"type": "edge", "between": [
                {"feature": 2, "role": "side", "sources": [1]},
                {"feature": 2, "role": "startCap", "sources": []}
            ]}),
        ),
    ] {
        let mut doc = small();
        doc.add_feature(
            Some("Hull"),
            FeatureKind::Sweep(Sweep {
                sketch: FeatureId(7),
                path: FeatureId(9),
                rail: Some(FeatureId(8)),
                scale: SweepScale::Uniform,
                up: Some(up),
            }),
        )
        .unwrap();
        let json = to_manifest_json(&doc).unwrap();
        let value: serde_json::Value = serde_json::from_str(&json).unwrap();
        assert_eq!(value["format_version"], 79);
        let features = value["document"]["features"].as_array().unwrap();
        assert_eq!(
            features[features.len() - 1]["kind"]["up"],
            written,
            "{json}"
        );
        assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
        assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    }
}

/// An offset of the profiles of a sketch (format 19), and a name of what
/// a sweep made of it: the offset's curves are numbers in `sources` (a
/// head with the feature, then the curves), and read back to the same
/// name.
#[test]
fn an_offset_profile_is_written_like_this_and_round_trips() {
    use craft3d_doc::{Expr, FeatureId, Fillet, OffsetCorners, OffsetProfile, PersistentName};
    let mut doc = small();
    doc.add_feature(
        Some("Kerf"),
        FeatureKind::OffsetProfile(OffsetProfile {
            sketch: FeatureId(7),
            distance: Expr::new("kerf / 2"),
            corners: OffsetCorners::Round,
        }),
    )
    .unwrap();
    doc.add_feature(
        Some("Sharp"),
        FeatureKind::OffsetProfile(OffsetProfile {
            sketch: FeatureId(7),
            distance: Expr::new("-1 mm"),
            corners: OffsetCorners::Sharp,
        }),
    )
    .unwrap();
    let side: PersistentName = "F10:side(F9:loop(e1,e7[3])/F9:offset(e7[3]))"
        .parse()
        .unwrap();
    let corner: PersistentName = "F10:piece(1)/F10:side(F9:offsetCorner(e7,e8))"
        .parse()
        .unwrap();
    doc.add_feature(
        Some("Round"),
        FeatureKind::Fillet(Fillet {
            edges: vec![EdgeRef::Faces([side.clone(), corner.clone()])],
            radius: Expr::new("1 mm"),
            chain: false,
            fade: Vec::new(),
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    let features = value["document"]["features"].as_array().unwrap();
    let n = features.len();
    assert_eq!(
        features[n - 3]["kind"],
        serde_json::json!({"type": "offsetProfile", "sketch": 7, "distance": "kerf / 2"})
    );
    assert_eq!(
        features[n - 2]["kind"],
        serde_json::json!({"type": "offsetProfile", "sketch": 7, "distance": "-1 mm", "corners": "sharp"})
    );
    let read = from_manifest_json(json.as_bytes()).unwrap();
    assert_eq!(read, doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    let FeatureKind::Fillet(fillet) = &read.features[n - 1].kind else {
        panic!("not a fillet");
    };
    let EdgeRef::Faces(pair) = &fillet.edges[0] else {
        panic!("not a pair of faces");
    };
    assert_eq!(pair[0].to_string(), side.to_string());
    assert_eq!(pair[1].to_string(), corner.to_string());
    // An unknown corner rule is refused.
    let bad = json.replace(r#""corners": "sharp""#, r#""corners": "square""#);
    assert_ne!(bad, json);
    assert!(from_manifest_json(bad.as_bytes()).is_err());
}

/// A version-9 file, as written before sweeps existed: a fillet and a
/// loft. Never edit this.
#[test]
fn a_version_9_file_opens_unchanged_and_is_saved_as_the_current_version() {
    let v9 = r#"{"format": "3dcraft", "format_version": 9, "document": {
        "units": {"length": "mm", "angle": "deg"},
        "tolerance": {"linear": 1e-6, "angular": 1e-9},
        "variables": [{"name": "r", "expr": "2 mm"}],
        "features": [
          {"id": 1, "name": "Block", "suppressed": false, "kind":
            {"type": "block", "position": ["0", "0", "0"], "size": ["10", "8", "6"]}},
          {"id": 2, "name": "Round", "suppressed": false, "kind": {"type": "fillet",
            "edges": [[{"feature": 1, "role": "face", "sources": [1]},
                       {"feature": 1, "role": "face", "sources": [2]}]],
            "radius": "r", "chain": false}},
          {"id": 3, "name": "Hull", "suppressed": false, "kind":
            {"type": "loft", "sections": [{"sketch": 7}, {"sketch": 9, "start": 3}],
             "ruled": true}}],
        "rollback": null, "next_feature_id": 4}}"#;
    let doc = match from_manifest_json(v9.as_bytes()) {
        Ok(doc) => doc,
        Err(error) => panic!("{error}"),
    };
    assert_eq!(doc.features[1].kind.type_name(), "fillet");
    assert_eq!(doc.features[2].kind.type_name(), "loft");
    let saved = to_manifest_json(&doc).unwrap();
    assert!(saved.contains(&version_field()), "{saved}");
    assert!(!saved.contains("sweep"), "{saved}");
    assert_eq!(from_manifest_json(saved.as_bytes()).unwrap(), doc);
    // The same file from a version this build does not know is refused.
    let newer = v9.replace(
        "\"format_version\": 9",
        &format!("\"format_version\": {}", FORMAT_VERSION + 1),
    );
    assert!(from_manifest_json(newer.as_bytes()).is_err());
}

/// A version-10 file, as written before the face operations: a fillet, a
/// datum on its face and a sweep. Never edit this.
#[test]
fn a_version_10_file_opens_unchanged_and_is_saved_as_the_current_version() {
    let v10 = r#"{"format": "3dcraft", "format_version": 10, "document": {
        "units": {"length": "mm", "angle": "deg"},
        "tolerance": {"linear": 1e-6, "angular": 1e-9},
        "variables": [{"name": "r", "expr": "3 mm"}],
        "features": [
          {"id": 1, "name": "Base", "suppressed": false, "kind": {"type": "block",
            "position": ["0", "0", "0"], "size": ["40 mm", "30 mm", "10 mm"]}},
          {"id": 2, "name": "Round", "suppressed": false, "kind": {"type": "fillet",
            "edges": [[{"feature": 1, "role": "face", "sources": [1]},
                       {"feature": 1, "role": "face", "sources": [2]}]],
            "radius": "r", "chain": false}},
          {"id": 3, "name": "On the round", "suppressed": false, "kind": {"type": "datumAxis",
            "by": {"type": "face", "face": {"feature": 2, "role": "fillet", "sources": [0]}}}},
          {"id": 4, "name": "Pipe", "suppressed": false, "kind": {"type": "sweep",
            "sketch": 7, "path": 9}}],
        "rollback": null, "next_feature_id": 5}}"#;
    let doc = match from_manifest_json(v10.as_bytes()) {
        Ok(doc) => doc,
        Err(error) => panic!("{error}"),
    };
    assert_eq!(doc.features[1].kind.type_name(), "fillet");
    assert_eq!(doc.features[3].kind.type_name(), "sweep");
    let saved = to_manifest_json(&doc).unwrap();
    assert!(saved.contains(&version_field()), "{saved}");
    assert!(
        !saved.contains("offsetFace") && !saved.contains("shell"),
        "{saved}"
    );
    assert_eq!(from_manifest_json(saved.as_bytes()).unwrap(), doc);
}

/// Version 11: the face operations, as they are written.
#[test]
fn the_face_operations_are_written_like_this_and_round_trip() {
    use craft3d_doc::{NameRole, OffsetFace, PersistentName, Shell};
    let face = |n: u64| PersistentName::new(FeatureId(1), NameRole::Face, vec![n]);
    let face_json = |n: u64| serde_json::json!({"feature": 1, "role": "face", "sources": [n]});
    let mut doc = small();
    doc.add_feature(
        Some("Taller"),
        FeatureKind::OffsetFace(OffsetFace {
            faces: vec![face(1), face(3)],
            distance: Expr::new("-width / 20"),
        }),
    )
    .unwrap();
    doc.add_feature(
        Some("Hollow"),
        FeatureKind::Shell(Shell {
            source: FeatureId(1),
            thickness: Expr::new("2 mm"),
            open: vec![face(1)],
        }),
    )
    .unwrap();
    assert_eq!(doc.validate(), Ok(()));
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    // The face operations came with version 11; the current one is
    // written.
    assert_eq!(value["format_version"], FORMAT_VERSION);
    let kinds: Vec<&serde_json::Value> = value["document"]["features"]
        .as_array()
        .unwrap()
        .iter()
        .skip(1)
        .map(|f| &f["kind"])
        .collect();
    assert_eq!(
        kinds,
        [
            &serde_json::json!({"type": "offsetFace",
                "faces": [face_json(1), face_json(3)], "distance": "-width / 20"}),
            &serde_json::json!({"type": "shell", "source": 1, "thickness": "2 mm",
                "open": [face_json(1)]}),
        ]
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // An offset without a distance and a shell without a thickness are
    // neither; an unknown field is refused.
    let bare = json.replacen("\"distance\": \"-width / 20\"", "\"far\": 1", 1);
    assert_ne!(bare, json);
    assert!(from_manifest_json(bare.as_bytes()).is_err());
    let bare = json.replacen("\"thickness\": \"2 mm\",", "", 1);
    assert_ne!(bare, json);
    assert!(from_manifest_json(bare.as_bytes()).is_err());
}

/// A version-11 file, as written before delete face: an offset and a
/// shell. Never edit this.
#[test]
fn a_version_11_file_opens_unchanged_and_is_saved_as_the_current_version() {
    let v11 = r#"{"format": "3dcraft", "format_version": 11, "document": {
        "units": {"length": "mm", "angle": "deg"},
        "tolerance": {"linear": 1e-6, "angular": 1e-9},
        "variables": [{"name": "t", "expr": "1 mm"}],
        "features": [
          {"id": 1, "name": "Base", "suppressed": false, "kind": {"type": "block",
            "position": ["0", "0", "0"], "size": ["40 mm", "30 mm", "10 mm"]}},
          {"id": 2, "name": "Taller", "suppressed": false, "kind": {"type": "offsetFace",
            "faces": [{"feature": 1, "role": "face", "sources": [1]}], "distance": "2 mm"}},
          {"id": 3, "name": "Hollow", "suppressed": false, "kind": {"type": "shell",
            "source": 2, "thickness": "t",
            "open": [{"feature": 2, "role": "copy", "sources": [0],
                      "of": {"feature": 1, "role": "face", "sources": [1]}}]}}],
        "rollback": null, "next_feature_id": 4}}"#;
    let doc = match from_manifest_json(v11.as_bytes()) {
        Ok(doc) => doc,
        Err(error) => panic!("{error}"),
    };
    assert_eq!(doc.features[1].kind.type_name(), "offsetFace");
    assert_eq!(doc.features[2].kind.type_name(), "shell");
    let saved = to_manifest_json(&doc).unwrap();
    assert!(saved.contains(&version_field()), "{saved}");
    assert!(!saved.contains("deleteFace"), "{saved}");
    assert_eq!(from_manifest_json(saved.as_bytes()).unwrap(), doc);
    // The same file from a version this build does not know is refused.
    let newer = v11.replace(
        "\"format_version\": 11",
        &format!("\"format_version\": {}", FORMAT_VERSION + 1),
    );
    assert!(from_manifest_json(newer.as_bytes()).is_err());
}

/// Version 12: delete face, as it is written.
#[test]
fn delete_face_is_written_like_this_and_round_trips() {
    use craft3d_doc::{DeleteFace, NameRole, PersistentName};
    let face = |n: u64| PersistentName::new(FeatureId(1), NameRole::Face, vec![n]);
    let face_json = |n: u64| serde_json::json!({"feature": 1, "role": "face", "sources": [n]});
    let mut doc = small();
    doc.add_feature(
        Some("Plain"),
        FeatureKind::DeleteFace(DeleteFace {
            faces: vec![face(2), face(0)],
        }),
    )
    .unwrap();
    assert_eq!(doc.validate(), Ok(()));
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    // Delete face came with version 12; the current one is written.
    assert_eq!(value["format_version"], FORMAT_VERSION);
    let features = value["document"]["features"].as_array().unwrap();
    assert_eq!(
        features[features.len() - 1]["kind"],
        serde_json::json!({"type": "deleteFace", "faces": [face_json(2), face_json(0)]})
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // Without its faces it is no deletion; an unknown field is refused.
    let bare = json.replacen(
        "\"type\": \"deleteFace\",",
        "\"type\": \"deleteFace\", \"also\": 1,",
        1,
    );
    assert_ne!(bare, json);
    assert!(from_manifest_json(bare.as_bytes()).is_err());
}

/// A version-12 file, as written before the helix: a block with a face
/// deleted. Never edit this.
#[test]
fn a_version_12_file_opens_unchanged_and_is_saved_as_the_current_version() {
    let v12 = r#"{"format": "3dcraft", "format_version": 12, "document": {
        "units": {"length": "mm", "angle": "deg"},
        "tolerance": {"linear": 1e-6, "angular": 1e-9},
        "variables": [],
        "features": [
          {"id": 1, "name": "Base", "suppressed": false, "kind": {"type": "block",
            "position": ["0", "0", "0"], "size": ["40 mm", "30 mm", "10 mm"]}},
          {"id": 2, "name": "Plain", "suppressed": false, "kind": {"type": "deleteFace",
            "faces": [{"feature": 1, "role": "face", "sources": [2]}]}}],
        "rollback": null, "next_feature_id": 3}}"#;
    let doc = match from_manifest_json(v12.as_bytes()) {
        Ok(doc) => doc,
        Err(error) => panic!("{error}"),
    };
    assert_eq!(doc.features[1].kind.type_name(), "deleteFace");
    let saved = to_manifest_json(&doc).unwrap();
    assert!(saved.contains(&version_field()), "{saved}");
    assert!(!saved.contains("datumHelix"), "{saved}");
    assert_eq!(from_manifest_json(saved.as_bytes()).unwrap(), doc);
    let newer = v12.replace(
        "\"format_version\": 12",
        &format!("\"format_version\": {}", FORMAT_VERSION + 1),
    );
    assert!(from_manifest_json(newer.as_bytes()).is_err());
}

/// Version 13: a helix, and a sweep along it, as they are written.
#[test]
fn a_helix_is_written_like_this_and_round_trips() {
    use craft3d_doc::{
        AxisRef, DatumHelix, Expr, HelixExtent, HelixStart, PointRef, Sweep, WorldAxis,
    };
    let mut doc = small();
    let coil = doc
        .add_feature(
            Some("Coil"),
            FeatureKind::DatumHelix(DatumHelix {
                axis: AxisRef::World { axis: WorldAxis::Z },
                start: HelixStart::Radius {
                    radius: Expr::new("10 mm"),
                },
                pitch: Expr::new("4 mm"),
                extent: HelixExtent::Turns {
                    turns: Expr::new("2.5"),
                },
                left_handed: false,
            }),
        )
        .unwrap();
    doc.add_feature(
        Some("Other"),
        FeatureKind::DatumHelix(DatumHelix {
            axis: AxisRef::Datum { feature: coil },
            start: HelixStart::Point {
                point: PointRef::At {
                    position: [Expr::new("5"), Expr::new("0"), Expr::new("0")],
                },
            },
            pitch: Expr::new("1.5 mm"),
            extent: HelixExtent::Height {
                height: Expr::new("12 mm"),
            },
            left_handed: true,
        }),
    )
    .unwrap();
    let sketch = doc.features[0].id;
    doc.add_feature(
        Some("Spring"),
        FeatureKind::Sweep(Sweep {
            sketch,
            path: coil,
            rail: None,
            scale: craft3d_doc::SweepScale::Uniform,
            up: None,
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    let features = value["document"]["features"].as_array().unwrap();
    let n = features.len();
    assert_eq!(
        features[n - 3]["kind"],
        serde_json::json!({"type": "datumHelix",
            "axis": {"type": "world", "axis": "z"},
            "start": {"type": "radius", "radius": "10 mm"},
            "pitch": "4 mm",
            "extent": {"type": "turns", "turns": "2.5"}})
    );
    assert_eq!(
        features[n - 2]["kind"],
        serde_json::json!({"type": "datumHelix",
            "axis": {"type": "datum", "feature": coil.0},
            "start": {"type": "point", "point": {"type": "at", "position": ["5", "0", "0"]}},
            "pitch": "1.5 mm",
            "extent": {"type": "height", "height": "12 mm"},
            "left_handed": true})
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    let bare = json.replacen(
        "\"type\": \"datumHelix\",",
        "\"type\": \"datumHelix\", \"also\": 1,",
        1,
    );
    assert_ne!(bare, json);
    assert!(from_manifest_json(bare.as_bytes()).is_err());
}

/// Version 14: a thread's size given as a designation, as a diameter or
/// not at all, its pitch given or not, as they are written.
#[test]
fn a_thread_is_written_like_this_and_round_trips() {
    use craft3d_doc::{Expr, NameRole, PersistentName, Thread, ThreadSize};
    let face = |n: u64| PersistentName::new(FeatureId(1), NameRole::Face, vec![n]);
    let mut doc = small();
    for (size, pitch) in [
        (None, None),
        (Some(ThreadSize::Designation("M10".into())), None),
        (
            Some(ThreadSize::Diameter {
                diameter: Expr::new("d"),
            }),
            Some(Expr::new("1.25 mm")),
        ),
    ] {
        doc.add_feature(
            None,
            FeatureKind::Thread(Thread {
                face: face(0),
                start: face(1),
                size,
                pitch,
                length: Expr::new("12 mm"),
                left_handed: false,
                modeled: false,
            }),
        )
        .unwrap();
    }
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    let features = value["document"]["features"].as_array().unwrap();
    let n = features.len();
    let face = |n: u32| serde_json::json!({"feature": 1, "role": "face", "sources": [n]});
    assert_eq!(
        features[n - 3]["kind"],
        serde_json::json!({"type": "thread", "face": face(0), "start": face(1),
            "length": "12 mm"})
    );
    assert_eq!(
        features[n - 2]["kind"],
        serde_json::json!({"type": "thread", "face": face(0), "start": face(1),
            "size": "M10", "length": "12 mm"})
    );
    assert_eq!(
        features[n - 1]["kind"],
        serde_json::json!({"type": "thread", "face": face(0), "start": face(1),
            "size": {"diameter": "d"}, "pitch": "1.25 mm", "length": "12 mm"})
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // A diameter with anything else beside it is not read.
    let bare = json.replacen("\"diameter\": \"d\"", "\"diameter\": \"d\", \"also\": 1", 1);
    assert_ne!(bare, json);
    assert!(from_manifest_json(bare.as_bytes()).is_err());
}

/// A version-13 file, as written before a thread's pitch could follow its
/// size: the pitch the command wrote when it was given none (the coarse
/// pitch of the designation, as text) is taken out, so it follows the
/// size; every other pitch stays. And a thread that did not say
/// `cosmetic: true` was cut, so it is `modeled` now that a thread is
/// cosmetic by default. Never edit this.
#[test]
fn a_version_13_thread_loses_its_default_pitch_and_stays_cut() {
    let v13 = r#"{"format": "3dcraft", "format_version": 13, "document": {
        "units": {"length": "mm", "angle": "deg"},
        "tolerance": {"linear": 1e-6, "angular": 1e-9},
        "variables": [{"name": "d", "expr": "10 mm"}],
        "features": [
          {"id": 1, "name": "Shank", "suppressed": false, "kind": {"type": "cylinder",
            "position": ["0", "0", "0"], "radius": "d / 2", "height": "20 mm"}},
          {"id": 2, "name": "Coarse", "suppressed": false, "kind": {"type": "thread",
            "face": {"feature": 1, "role": "face", "sources": [0]},
            "start": {"feature": 1, "role": "face", "sources": [1]},
            "size": "M10", "pitch": "1.5 mm", "length": "12 mm", "cosmetic": true}},
          {"id": 3, "name": "Fine", "suppressed": false, "kind": {"type": "thread",
            "face": {"feature": 1, "role": "face", "sources": [0]},
            "start": {"feature": 1, "role": "face", "sources": [1]},
            "size": "M10", "pitch": "1.25 mm", "length": "12 mm"}},
          {"id": 4, "name": "Six", "suppressed": false, "kind": {"type": "thread",
            "face": {"feature": 1, "role": "face", "sources": [0]},
            "start": {"feature": 1, "role": "face", "sources": [1]},
            "size": "M6", "pitch": "1 mm", "length": "12 mm", "left_handed": true}},
          {"id": 5, "name": "Number", "suppressed": false, "kind": {"type": "thread",
            "face": {"feature": 1, "role": "face", "sources": [0]},
            "start": {"feature": 1, "role": "face", "sources": [1]},
            "size": "M10", "pitch": "1.5", "length": "12 mm", "cosmetic": false}},
          {"id": 6, "name": "Formula", "suppressed": false, "kind": {"type": "thread",
            "face": {"feature": 1, "role": "face", "sources": [0]},
            "start": {"feature": 1, "role": "face", "sources": [1]},
            "size": "M2.5", "pitch": "0.45 mm * 1", "length": "1 mm"}}],
        "rollback": null, "next_feature_id": 7}}"#;
    let doc = match from_manifest_json(v13.as_bytes()) {
        Ok(doc) => doc,
        Err(error) => panic!("{error}"),
    };
    let threads: Vec<_> = doc
        .features
        .iter()
        .filter_map(|f| match &f.kind {
            FeatureKind::Thread(t) => Some((
                t.size.clone(),
                t.pitch.as_ref().map(|p| p.source().to_string()),
                t.modeled,
            )),
            _ => None,
        })
        .collect();
    use craft3d_doc::ThreadSize::Designation;
    assert_eq!(
        threads,
        [
            // `cosmetic: true` stays cosmetic; every other thread of
            // version 13 was cut, and is modelled.
            (Some(Designation("M10".into())), None, false),
            (
                Some(Designation("M10".into())),
                Some("1.25 mm".into()),
                true
            ),
            (Some(Designation("M6".into())), None, true),
            (Some(Designation("M10".into())), Some("1.5".into()), true),
            (
                Some(Designation("M2.5".into())),
                Some("0.45 mm * 1".into()),
                true
            ),
        ]
    );
    let saved = to_manifest_json(&doc).unwrap();
    assert!(saved.contains(&version_field()), "{saved}");
    assert_eq!(saved.matches("\"modeled\": true").count(), 4, "{saved}");
    assert!(!saved.contains("cosmetic"), "{saved}");
    assert_eq!(from_manifest_json(saved.as_bytes()).unwrap(), doc);
    let newer = v13.replace(
        "\"format_version\": 13",
        &format!("\"format_version\": {}", FORMAT_VERSION + 1),
    );
    assert!(from_manifest_json(newer.as_bytes()).is_err());
}

/// Version 16: move face, as it is written (a new kind, with the
/// bodies' appearance; nothing an earlier file holds changed meaning).
#[test]
fn move_face_is_written_like_this_and_round_trips() {
    use craft3d_doc::{MoveFace, NameRole, PersistentName};
    let face = |n: u64| PersistentName::new(FeatureId(1), NameRole::Face, vec![n]);
    let face_json = |n: u64| serde_json::json!({"feature": 1, "role": "face", "sources": [n]});
    let mut doc = small();
    doc.add_feature(
        Some("Tilted"),
        FeatureKind::MoveFace(MoveFace {
            faces: vec![face(1)],
            translate: [Expr::new("0"), Expr::new("0"), Expr::new("width / 10")],
            pivot: [Expr::new("5 mm"), Expr::new("0"), Expr::new("10 mm")],
            axis: [Expr::new("0"), Expr::new("1"), Expr::new("0")],
            angle: Expr::new("10 deg"),
        }),
    )
    .unwrap();
    assert_eq!(doc.validate(), Ok(()));
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    let kind = &value["document"]["features"][1]["kind"];
    assert_eq!(
        kind,
        &serde_json::json!({"type": "moveFace", "faces": [face_json(1)],
            "translate": ["0", "0", "width / 10"], "pivot": ["5 mm", "0", "10 mm"],
            "axis": ["0", "1", "0"], "angle": "10 deg"})
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // A move without its angle is not one.
    let bare = json.replacen("\"angle\": \"10 deg\"", "\"far\": 1", 1);
    assert_ne!(bare, json);
    assert!(from_manifest_json(bare.as_bytes()).is_err());
}

/// Version 16: thicken, as it is written.
#[test]
fn thicken_is_written_like_this_and_round_trips() {
    use craft3d_doc::{NameRole, PersistentName, Thicken, ThickenSide};
    let face = |n: u64| PersistentName::new(FeatureId(1), NameRole::Face, vec![n]);
    let face_json = |n: u64| serde_json::json!({"feature": 1, "role": "face", "sources": [n]});
    let mut doc = small();
    for (name, side) in [("Plate", ThickenSide::Outside), ("Skin", ThickenSide::Both)] {
        doc.add_feature(
            Some(name),
            FeatureKind::Thicken(Thicken {
                faces: vec![face(1), face(2)],
                thickness: Expr::new("width / 20"),
                side,
            }),
        )
        .unwrap();
    }
    assert_eq!(doc.validate(), Ok(()));
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    assert_eq!(
        value["document"]["features"][1]["kind"],
        serde_json::json!({"type": "thicken", "faces": [face_json(1), face_json(2)],
            "thickness": "width / 20", "side": "outside"})
    );
    assert_eq!(value["document"]["features"][2]["kind"]["side"], "both");
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // A side that is none of the three is refused.
    let bad = json.replacen("\"side\": \"both\"", "\"side\": \"up\"", 1);
    assert_ne!(bad, json);
    assert!(from_manifest_json(bad.as_bytes()).is_err());
}

/// A plate with its joints, and a rim's name, as they are written.
#[test]
fn a_plate_is_written_like_this_and_round_trips() {
    use craft3d_doc::{
        DatumPlane, JointKind, NameRole, PersistentName, PlaneBy, PlaneRef, Plate, PlateJoint,
        PlateSide,
    };
    let face = |n: u64| PersistentName::new(FeatureId(1), NameRole::Face, vec![n]);
    let edge = |n: u64| PersistentName::new(FeatureId(1), NameRole::Edge, vec![n]);
    let mut doc = small();
    let datum = doc
        .add_feature(
            Some("Stem"),
            FeatureKind::DatumPlane(DatumPlane {
                by: PlaneBy::Offset {
                    from: PlaneRef::World {
                        plane: WorldPlane::Yz,
                    },
                    distance: Expr::new("width"),
                },
            }),
        )
        .unwrap();
    // An end on each of the three forms of a plane.
    let onto = |n: u64, plane: PlaneRef| PlateJoint {
        edge: edge(n),
        kind: JointKind::Onto,
        with: None,
        thickness: None,
        side: None,
        angle: None,
        onto: Some(plane),
    };
    let ends = vec![
        onto(
            6,
            PlaneRef::World {
                plane: WorldPlane::Xy,
            },
        ),
        onto(7, PlaneRef::Datum { feature: datum }),
        onto(8, PlaneRef::Face { face: face(3) }),
    ];
    doc.add_feature(
        Some("Panel"),
        FeatureKind::Plate(Plate {
            faces: vec![face(1)],
            thickness: Expr::new("width / 20"),
            side: PlateSide::Mid,
            joints: vec![
                PlateJoint {
                    edge: edge(4),
                    kind: JointKind::Mitre,
                    with: Some(face(2)),
                    thickness: Some(Expr::new("3 mm")),
                    side: Some(PlateSide::Out),
                    angle: None,
                    onto: None,
                },
                PlateJoint {
                    edge: edge(5),
                    kind: JointKind::Bevel,
                    with: None,
                    thickness: None,
                    side: None,
                    angle: Some(Expr::new("10 deg")),
                    onto: None,
                },
            ]
            .into_iter()
            .chain(ends)
            .collect(),
        }),
    )
    .unwrap();
    assert_eq!(doc.validate(), Ok(()));
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    let kind = &value["document"]["features"][2]["kind"];
    assert_eq!(kind["type"], "plate", "{kind}");
    assert_eq!(kind["joints"][2]["kind"], "onto");
    assert_eq!(kind["joints"][2]["onto"]["type"], "world", "{kind}");
    assert_eq!(kind["joints"][3]["onto"]["type"], "datum", "{kind}");
    assert_eq!(kind["joints"][4]["onto"]["type"], "face", "{kind}");
    assert_eq!(kind["side"], "mid");
    assert_eq!(kind["joints"][0]["kind"], "mitre");
    assert_eq!(kind["joints"][0]["side"], "out");
    assert_eq!(kind["joints"][1]["angle"], "10 deg");
    assert!(kind["joints"][1].get("with").is_none(), "{kind}");
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // A rim's name reads back as itself and is a face.
    let rim = PersistentName::rim(FeatureId(2), &edge(4), face(1));
    let text = rim.to_string();
    assert!(
        text.starts_with("F2:rim(") && text.ends_with(")/F1:face(1)"),
        "{text}"
    );
    let back: PersistentName = text.parse().unwrap();
    assert_eq!(back, rim);
    assert!(back.is_face());
    assert_ne!(rim, PersistentName::rim(FeatureId(2), &edge(5), face(1)));
}

/// Version 16: draft, as it is written.
#[test]
fn draft_is_written_like_this_and_round_trips() {
    use craft3d_doc::{Draft, NameRole, PersistentName, PlaneRef, WorldPlane};
    let face = |n: u64| PersistentName::new(FeatureId(1), NameRole::Face, vec![n]);
    let face_json = |n: u64| serde_json::json!({"feature": 1, "role": "face", "sources": [n]});
    let mut doc = small();
    doc.add_feature(
        Some("Tapered"),
        FeatureKind::Draft(Draft {
            faces: vec![face(2), face(3)],
            neutral: PlaneRef::Face { face: face(0) },
            angle: Expr::new("3 deg"),
            reversed: false,
        }),
    )
    .unwrap();
    doc.add_feature(
        Some("Back"),
        FeatureKind::Draft(Draft {
            faces: vec![face(4)],
            neutral: PlaneRef::World {
                plane: WorldPlane::Xy,
            },
            angle: Expr::new("-2 deg"),
            reversed: true,
        }),
    )
    .unwrap();
    assert_eq!(doc.validate(), Ok(()));
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    assert_eq!(
        value["document"]["features"][1]["kind"],
        serde_json::json!({"type": "draft", "faces": [face_json(2), face_json(3)],
            "neutral": {"type": "face", "face": face_json(0)}, "angle": "3 deg"})
    );
    assert_eq!(value["document"]["features"][2]["kind"]["reversed"], true);
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // A draft without a neutral plane is not one.
    let bare = json.replacen("\"neutral\"", "\"far\"", 1);
    assert_ne!(bare, json);
    assert!(from_manifest_json(bare.as_bytes()).is_err());
}

/// Version 16: a colour and a material per body, as they are written.
#[test]
fn body_appearances_and_materials_are_written_like_this_and_round_trip() {
    use craft3d_doc::{Appearance, Material};
    let mut doc = small();
    doc.set_appearance(
        FeatureId(1),
        Some(Appearance {
            color: [200, 30, 4],
            metallic: Some(0.25),
            roughness: None,
            optics: Default::default(),
        }),
    )
    .unwrap();
    doc.set_material(FeatureId(1), Some(Material::new("Cast iron", 7200.0)))
        .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(
        value["document"]["bodies"],
        serde_json::json!([{
            "feature": 1,
            "appearance": {"color": [200, 30, 4], "metallic": 0.25},
            "material": {"name": "Cast iron", "density": 7200.0}
        }])
    );
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // A document without any writes no `bodies` at all.
    assert!(!to_manifest_json(&small()).unwrap().contains("bodies"));
}

/// Version 54: the layers of a material beyond metallic and roughness,
/// written only when there are any and each only when it is not its
/// default; a face's and a body's.
#[test]
fn material_layers_are_written_like_this_and_round_trip() {
    use craft3d_doc::{AnisotropyDirection, Appearance, BodyAppearance, Optics, PersistentName};
    let mut doc = small();
    let glass = Optics {
        transmission: 1.0,
        ior: 1.52,
        absorption: Some([200, 230, 210]),
        absorption_distance: 25.0,
        ..Optics::default()
    };
    doc.set_body_appearance(
        FeatureId(1),
        Some(BodyAppearance {
            optics: glass,
            ..BodyAppearance::from(Appearance::color([240, 245, 250]))
        }),
    )
    .unwrap();
    let face = |text: &str| text.parse::<PersistentName>().unwrap();
    let brushed = Optics {
        anisotropy: 0.8,
        direction: AnisotropyDirection::Axis([0.0, 0.0, 1.0]),
        clearcoat: 1.0,
        clearcoat_roughness: 0.05,
        thin_walled: true,
        subsurface: 0.4,
        subsurface_color: Some([255, 120, 90]),
        ..Optics::default()
    };
    doc.set_face_appearance(
        FeatureId(1),
        face("F1:face(1)"),
        Some(Appearance {
            optics: brushed,
            metallic: Some(1.0),
            ..Appearance::color([180, 180, 185])
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(
        value["document"]["bodies"][0]["appearance"],
        serde_json::json!({
            "color": [240, 245, 250],
            "optics": {"transmission": 1.0, "ior": 1.52, "absorption": [200, 230, 210], "absorption_distance": 25.0}
        })
    );
    assert_eq!(
        value["document"]["faces"][0]["appearance"]["optics"],
        serde_json::json!({
            "anisotropy": 0.8, "direction": {"axis": [0.0, 0.0, 1.0]}, "clearcoat": 1.0,
            "clearcoat_roughness": 0.05, "thin_walled": true, "subsurface": 0.4,
            "subsurface_color": [255, 120, 90]
        })
    );
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // An unknown layer is refused, as every unknown field is.
    let odd = json.replace("\"thin_walled\"", "\"thinner\"");
    assert_ne!(odd, json);
    assert!(from_manifest_json(odd.as_bytes()).is_err());
    // Out of range is refused when loading too.
    let wild = json.replace("1.52", "7.5");
    assert!(from_manifest_json(wild.as_bytes()).is_err());
}

/// Version 57: a solid texture in a material's optics, each field only
/// when it is not its default; the ramp as a list of its colours.
#[test]
fn solid_textures_are_written_like_this_and_round_trip() {
    use craft3d_doc::{
        Appearance, BodyAppearance, Optics, PersistentName, SolidTexture, SolidTextureKind,
    };
    let mut doc = small();
    let oak = SolidTexture {
        colors: [[210, 170, 120], [150, 105, 60], [90, 60, 30], [90, 60, 30]],
        stops: 3,
        axis: Some([1.0, 0.0, 0.0]),
        origin: Some([0.0, -40.0, -12.5]),
        distortion: 0.6,
        grain: 0.5,
        rays: 0.3,
        seed: 3,
        along_axis: true,
        ..SolidTexture::new(SolidTextureKind::Wood, [[0; 3]; 2], 4.0)
    };
    doc.set_body_appearance(
        FeatureId(1),
        Some(BodyAppearance {
            optics: Optics {
                pattern: Some(oak),
                ..Optics::default()
            },
            ..BodyAppearance::from(Appearance::color([160, 120, 75]))
        }),
    )
    .unwrap();
    let face = |text: &str| text.parse::<PersistentName>().unwrap();
    let carbon = SolidTexture {
        roughness: Some([0.2, 0.45]),
        wrap: false,
        detail: 2,
        spot: 0.3,
        ..SolidTexture::new(SolidTextureKind::Carbon, [[20, 20, 22], [70, 70, 75]], 1.5)
    };
    doc.set_face_appearance(
        FeatureId(1),
        face("F1:face(1)"),
        Some(Appearance {
            optics: Optics {
                clearcoat: 1.0,
                pattern: Some(carbon),
                ..Optics::default()
            },
            ..Appearance::color([40, 40, 42])
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(
        value["document"]["bodies"][0]["appearance"]["optics"],
        serde_json::json!({"pattern": {
            "kind": "wood", "colors": [[210, 170, 120], [150, 105, 60], [90, 60, 30]],
            "scale": 4.0, "axis": [1.0, 0.0, 0.0], "origin": [0.0, -40.0, -12.5], "seed": 3,
            "distortion": 0.6, "grain": 0.5, "rays": 0.3, "along_axis": true
        }})
    );
    assert_eq!(
        value["document"]["faces"][0]["appearance"]["optics"],
        serde_json::json!({"clearcoat": 1.0, "pattern": {
            "kind": "carbon", "colors": [[20, 20, 22], [70, 70, 75]], "roughness": [0.2, 0.45],
            "scale": 1.5, "detail": 2, "spot": 0.3, "wrap": false
        }})
    );
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // An unknown kind or field, a ramp of one colour, a scale or a grain
    // out of range are refused when loading.
    let edits: [(&str, serde_json::Value); 5] = [
        ("kind", serde_json::json!("teak")),
        ("beams", serde_json::json!(0.3)),
        ("colors", serde_json::json!([[20, 20, 22]])),
        ("scale", serde_json::json!(-4.0)),
        ("grain", serde_json::json!(3.0)),
    ];
    for (field, wrong) in edits {
        let mut odd = value.clone();
        odd["document"]["bodies"][0]["appearance"]["optics"]["pattern"][field] = wrong;
        let bytes = serde_json::to_vec(&odd).unwrap();
        assert!(from_manifest_json(&bytes).is_err(), "{field}");
    }
}

/// Version 37: a body's colour and density may follow the variables,
/// written as their expressions; a fixed colour is written as before.
#[test]
fn body_colours_and_densities_from_expressions_are_written_like_this_and_round_trip() {
    use craft3d_doc::{BodyAppearance, BodyColor, Expr, Material};
    let mut doc = small();
    doc.set_variable("wood", "2").unwrap();
    doc.set_body_appearance(
        FeatureId(1),
        Some(BodyAppearance {
            color: BodyColor::Exprs(Box::new([
                Expr::new("if(wood == 1, 200, 160)"),
                Expr::new("120"),
                Expr::new("40 + wood"),
            ])),
            metallic: None,
            roughness: Some(0.75),
            optics: Default::default(),
        }),
    )
    .unwrap();
    doc.set_material(
        FeatureId(1),
        Some(Material {
            name: "Wood".into(),
            density: 1000.0,
            density_expr: Some(Expr::new("choose(wood, 0.7, 0.45)")),
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(
        value["document"]["bodies"],
        serde_json::json!([{
            "feature": 1,
            "appearance": {"color": ["if(wood == 1, 200, 160)", "120", "40 + wood"], "roughness": 0.75},
            "material": {"name": "Wood", "density": 1000.0, "density_expr": "choose(wood, 0.7, 0.45)"}
        }])
    );
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // Renaming the variable renames it there too.
    doc.rename_variable("wood", "timber").unwrap();
    let json = to_manifest_json(&doc).unwrap();
    assert!(json.contains("choose(timber, 0.7, 0.45)"), "{json}");
    assert!(json.contains("40 + timber"), "{json}");
    assert!(!json.contains("wood"), "{json}");
    // A colour of mixed numbers and texts is no colour.
    let mixed = json.replace("\"120\"", "120");
    assert_ne!(mixed, json);
    assert!(from_manifest_json(mixed.as_bytes()).is_err());
}

/// Version 37 made `asinh`, `acosh`, `atanh`, `log2`, `hypot` and `sign`
/// function names. An older file that gave a variable such a name opens
/// with the variable renamed everywhere, and says so. Never edit this
/// fixture: it stands for the files people have on disk.
#[test]
fn a_version_36_file_with_a_variable_named_like_a_new_function_opens_renamed() {
    let v36 = r#"{"format": "3dcraft", "format_version": 36, "document": {
        "units": {"length": "mm", "angle": "deg"},
        "tolerance": {"linear": 1e-6, "angular": 1e-9},
        "variables": [
          {"name": "sign", "expr": "1"},
          {"name": "hypot", "expr": "5 mm * sign"},
          {"name": "width", "expr": "40 mm",
           "public": {"kind": "number", "min": "hypot * 2", "max": "log2[sign].hi", "default": "40 mm"}},
          {"name": "pick", "expr": "1",
           "public": {"kind": "choice", "choices_from": "log2", "default": "1"}},
          {"name": "sign_1", "expr": "log2[pick].hi"}],
        "tables": [{"name": "log2", "key": "k", "columns": [{"name": "k"}, {"name": "hi", "unit": "mm"}],
                    "rows": [["a", 50.0], ["b", 60.0]]}],
        "features": [
          {"id": 1, "name": "Base", "suppressed": false, "kind": {"type": "block",
            "position": ["0", "0", "0"], "size": ["width", "hypot", "hypot + 1 mm"]}}],
        "assertions": [
          {"name": "wide", "measure": {"measure": "volume", "of": "F1"},
           "expect": {"min": "hypot * sign * 1 mm^2", "max": "log2[1].hi^3"}}],
        "rollback": null, "next_feature_id": 2}}"#;
    let (doc, warnings) = match craft3d_format::from_manifest_json_noted(v36.as_bytes()) {
        Ok(read) => read,
        Err(error) => panic!("{error}"),
    };
    let variables: Vec<(&str, &str)> = doc
        .variables
        .iter()
        .map(|v| (v.name.as_str(), v.expr.source()))
        .collect();
    // `sign_1` is taken by a variable already: `sign` becomes `sign_2`.
    assert_eq!(
        variables,
        [
            ("sign_2", "1"),
            ("hypot_1", "5 mm * sign_2"),
            ("width", "40 mm"),
            ("pick", "1"),
            ("sign_1", "log2_1[pick].hi")
        ]
    );
    assert_eq!(doc.tables[0].name, "log2_1");
    let width = doc.variables[2].public.as_ref().unwrap();
    assert_eq!(width.min.as_ref().unwrap().source(), "hypot_1 * 2");
    assert_eq!(width.max.as_ref().unwrap().source(), "log2_1[sign_2].hi");
    let pick = doc.variables[3].public.as_ref().unwrap();
    assert_eq!(pick.choices_from.as_deref(), Some("log2_1"));
    let bounds: Vec<&str> = doc.assertions[0]
        .expect
        .exprs()
        .iter()
        .map(|e| e.source())
        .collect();
    assert_eq!(bounds, ["hypot_1 * sign_2 * 1 mm^2", "log2_1[1].hi^3"]);
    let FeatureKind::Block(block) = &doc.features[0].kind else {
        panic!("not a block")
    };
    assert_eq!(block.size[1].source(), "hypot_1");
    assert_eq!(block.size[2].source(), "hypot_1 + 1 mm");
    assert_eq!(
        warnings,
        [
            "table `log2` renamed `log2_1`: `log2` is a function in expressions since format \
             version 37",
            "variable `sign` renamed `sign_2`: `sign` is a function in expressions since format \
             version 37",
            "variable `hypot` renamed `hypot_1`: `hypot` is a function in expressions since \
             format version 37"
        ]
    );
    // In a file of the current version the names are reserved.
    let current = v36.replace(
        "\"format_version\": 36",
        &format!("\"format_version\": {FORMAT_VERSION}"),
    );
    assert!(from_manifest_json(current.as_bytes()).is_err());
}

/// Version 26: a colour per face, by the body's feature and the face's
/// name there, as it is written.
#[test]
fn face_appearances_are_written_like_this_and_round_trip() {
    use craft3d_doc::{Appearance, PersistentName};
    let mut doc = small();
    let face = |text: &str| text.parse::<PersistentName>().unwrap();
    doc.set_face_appearance(
        FeatureId(1),
        face("F1:face(1)"),
        Some(Appearance {
            color: [47, 111, 214],
            metallic: None,
            roughness: Some(0.5),
            optics: Default::default(),
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(
        value["document"]["faces"],
        serde_json::json!([{
            "feature": 1,
            "face": {"feature": 1, "role": "face", "sources": [1]},
            "appearance": {"color": [47, 111, 214], "roughness": 0.5}
        }])
    );
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // A document without any writes no `faces` at all.
    assert!(!to_manifest_json(&small()).unwrap().contains("\"faces\""));
    // A file whose entry names a face of a later feature, or no face, is
    // refused like any invalid document.
    for bad in [
        r#"{"feature": 1, "role": "face", "sources": [1]}"#
            .replace("\"feature\": 1", "\"feature\": 9"),
        r#"{"feature": 1, "role": "side", "sources": []}"#.replace("side", "between"),
    ] {
        let text = json.replacen(
            r#""face": {
          "feature": 1,
          "role": "face",
          "sources": [
            1
          ]
        }"#,
            &format!("\"face\": {bad}"),
            1,
        );
        assert_ne!(text, json, "the fixture's text moved");
        assert!(from_manifest_json(text.as_bytes()).is_err(), "{bad}");
    }
}

/// Version 27: named sets, a query kept under a name as JSON text, in the
/// order they were defined.
#[test]
fn named_sets_are_written_like_this_and_round_trip() {
    let mut doc = small();
    doc.define_set("holes", r#"{"where":{"hole":true}}"#.into())
        .unwrap();
    doc.define_set("tops", r#"{"kind":["face"],"where":{"in":"F1"}}"#.into())
        .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(
        value["document"]["sets"],
        serde_json::json!([
            {"name": "holes", "query": "{\"where\":{\"hole\":true}}"},
            {"name": "tops", "query": "{\"kind\":[\"face\"],\"where\":{\"in\":\"F1\"}}"}
        ])
    );
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // A document without any writes no `sets` at all.
    assert!(!to_manifest_json(&small()).unwrap().contains("\"sets\""));
    // Two sets of one name, or an unknown field, are refused.
    let twice = json.replacen("\"name\": \"tops\"", "\"name\": \"holes\"", 1);
    assert_ne!(twice, json, "the fixture's text moved");
    assert!(from_manifest_json(twice.as_bytes()).is_err());
    let unknown = json.replacen("\"name\": \"tops\"", "\"name\": \"tops\", \"x\": 1", 1);
    assert!(from_manifest_json(unknown.as_bytes()).is_err());
}

#[test]
fn a_version_15_file_opens_without_appearances_and_is_saved_as_the_current_version() {
    let v15 = r#"{"format": "3dcraft", "format_version": 15, "document": {
        "units": {"length": "mm", "angle": "deg"},
        "tolerance": {"linear": 1e-6, "angular": 1e-9},
        "variables": [],
        "features": [
          {"id": 1, "name": "Base", "suppressed": false, "kind": {"type": "block",
            "position": ["0", "0", "0"], "size": ["40 mm", "30 mm", "10 mm"]}}],
        "rollback": null, "next_feature_id": 2}}"#;
    let doc = match from_manifest_json(v15.as_bytes()) {
        Ok(doc) => doc,
        Err(error) => panic!("{error}"),
    };
    assert!(doc.bodies.is_empty());
    let saved = to_manifest_json(&doc).unwrap();
    assert!(saved.contains(&version_field()), "{saved}");
    assert_eq!(from_manifest_json(saved.as_bytes()).unwrap(), doc);
    // `bodies` in a version-15 file is still read (the step changes
    // nothing), but a bad entry is refused like any invalid document.
    let bad = v15.replace(
        "\"next_feature_id\": 2}",
        "\"next_feature_id\": 2, \"bodies\": [{\"feature\": 5, \"appearance\": {\"color\": [1, 2, 3]}}]}",
    );
    assert!(from_manifest_json(bad.as_bytes()).is_err());
    let out_of_range = v15.replace(
        "\"next_feature_id\": 2}",
        "\"next_feature_id\": 2, \"bodies\": [{\"feature\": 1, \"appearance\": {\"color\": [1, 2, 300]}}]}",
    );
    assert!(from_manifest_json(out_of_range.as_bytes()).is_err());
    let newer = v15.replace(
        "\"format_version\": 15",
        &format!("\"format_version\": {}", FORMAT_VERSION + 1),
    );
    assert!(from_manifest_json(newer.as_bytes()).is_err());
}

/// Version 17 made `floor`, `ceil`, `round`, `trunc` and `mod` function
/// names. A version-16 file that gave a variable such a name opens with
/// the variable renamed everywhere, and says so. Never edit this
/// fixture: it stands for the files people have on disk.
#[test]
fn a_version_16_file_with_a_variable_named_like_a_new_function_opens_renamed() {
    let v16 = r#"{"format": "3dcraft", "format_version": 16, "document": {
        "units": {"length": "mm", "angle": "deg"},
        "tolerance": {"linear": 1e-6, "angular": 1e-9},
        "variables": [
          {"name": "floor", "expr": "4 mm"},
          {"name": "round", "expr": "floor * 2"},
          {"name": "width", "expr": "40 mm"}],
        "features": [
          {"id": 1, "name": "Base", "suppressed": false, "kind": {"type": "block",
            "position": ["0", "0", "-floor"], "size": ["width", "round + 1 mm", "floor"]}}],
        "rollback": null, "next_feature_id": 2}}"#;
    let (doc, warnings) = match craft3d_format::from_manifest_json_noted(v16.as_bytes()) {
        Ok(read) => read,
        Err(error) => panic!("{error}"),
    };
    let variables: Vec<(&str, &str)> = doc
        .variables
        .iter()
        .map(|v| (v.name.as_str(), v.expr.source()))
        .collect();
    assert_eq!(
        variables,
        [
            ("floor_1", "4 mm"),
            ("round_1", "floor_1 * 2"),
            ("width", "40 mm")
        ]
    );
    let FeatureKind::Block(block) = &doc.features[0].kind else {
        panic!("not a block")
    };
    assert_eq!(block.position[2].source(), "-floor_1");
    assert_eq!(block.size[1].source(), "round_1 + 1 mm");
    assert_eq!(block.size[2].source(), "floor_1");
    assert_eq!(warnings.len(), 2, "{warnings:?}");
    assert!(
        warnings[0].contains("`floor` renamed `floor_1`"),
        "{warnings:?}"
    );
    // Saved as the current version, it reads back as it is.
    let saved = to_manifest_json(&doc).unwrap();
    assert!(saved.contains(&version_field()), "{saved}");
    let (again, none) = craft3d_format::from_manifest_json_noted(saved.as_bytes()).unwrap();
    assert_eq!(again, doc);
    assert!(none.is_empty());
    // A file of the current version with such a name is invalid: the name
    // is reserved there.
    let current = v16.replace(
        "\"format_version\": 16",
        &format!("\"format_version\": {FORMAT_VERSION}"),
    );
    assert!(from_manifest_json(current.as_bytes()).is_err());
}

/// Version 31 made `if`, `clamp`, `choose`, `exp`, `ln`, `log10`, `pow`,
/// `sinh`, `cosh` and `tanh` function names. An older file that gave a
/// variable such a name opens with the variable renamed everywhere, and
/// says so, naming the version that reserved each name. Never edit this
/// fixture: it stands for the files people have on disk.
#[test]
fn a_version_29_file_with_a_variable_named_like_a_condition_function_opens_renamed() {
    let v29 = r#"{"format": "3dcraft", "format_version": 29, "document": {
        "units": {"length": "mm", "angle": "deg"},
        "tolerance": {"linear": 1e-6, "angular": 1e-9},
        "variables": [
          {"name": "ln", "expr": "4 mm"},
          {"name": "if", "expr": "ln * 2"},
          {"name": "width", "expr": "40 mm"}],
        "features": [
          {"id": 1, "name": "Base", "suppressed": false, "kind": {"type": "block",
            "position": ["0", "0", "-ln"], "size": ["width", "if + 1 mm", "ln"]}}],
        "assertions": [
          {"name": "volume", "measure": {"measure": "volume", "of": "F1"},
           "expect": {"eq": "width * (if + 1 mm) * ln", "tol": "ln / 1 mm * 1e-6"}}],
        "rollback": null, "next_feature_id": 2}}"#;
    let (doc, warnings) = match craft3d_format::from_manifest_json_noted(v29.as_bytes()) {
        Ok(read) => read,
        Err(error) => panic!("{error}"),
    };
    let variables: Vec<(&str, &str)> = doc
        .variables
        .iter()
        .map(|v| (v.name.as_str(), v.expr.source()))
        .collect();
    assert_eq!(
        variables,
        [("ln_1", "4 mm"), ("if_1", "ln_1 * 2"), ("width", "40 mm")]
    );
    let FeatureKind::Block(block) = &doc.features[0].kind else {
        panic!("not a block")
    };
    assert_eq!(block.position[2].source(), "-ln_1");
    assert_eq!(block.size[1].source(), "if_1 + 1 mm");
    assert_eq!(block.size[2].source(), "ln_1");
    let sources: Vec<&str> = doc.assertions[0]
        .expect
        .exprs()
        .iter()
        .map(|e| e.source())
        .collect();
    assert_eq!(
        sources,
        ["width * (if_1 + 1 mm) * ln_1", "ln_1 / 1 mm * 1e-6"]
    );
    assert_eq!(
        warnings,
        [
            "variable `ln` renamed `ln_1`: `ln` is a function in expressions since format \
             version 31",
            "variable `if` renamed `if_1`: `if` is a function in expressions since format \
             version 31"
        ]
    );
    let saved = to_manifest_json(&doc).unwrap();
    assert!(saved.contains(&version_field()), "{saved}");
    let (again, none) = craft3d_format::from_manifest_json_noted(saved.as_bytes()).unwrap();
    assert_eq!(again, doc);
    assert!(none.is_empty());
    // In a file of the current version the names are reserved.
    let current = v29.replace(
        "\"format_version\": 29",
        &format!("\"format_version\": {FORMAT_VERSION}"),
    );
    assert!(from_manifest_json(current.as_bytes()).is_err());
}

/// Conditions in expressions (version 31) are stored as the source text
/// they were written as, like every expression, and read back unchanged.
#[test]
fn expressions_with_conditions_round_trip() {
    let mut doc = small();
    doc.set_variable("length", "240 mm").unwrap();
    doc.set_variable("wall", "clamp(length / 100, 1.2 mm, 5 mm)")
        .unwrap();
    doc.set_variable(
        "ribs",
        "if(length > 200 mm && !(wall < 2 mm), 4, choose(2, 1, 2, 3))",
    )
    .unwrap();
    doc.set_variable("sag", "pow(2, 0.5) * cosh(1) * ln(exp(1)) * 1 mm")
        .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    assert!(
        json.contains("\"expr\": \"if(length > 200 mm && !(wall < 2 mm), 4, choose(2, 1, 2, 3))\""),
        "{json}"
    );
    let read = from_manifest_json(json.as_bytes()).unwrap();
    assert_eq!(read, doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
}

/// Nested sketch patterns (version 21): a pattern's `patterns` and
/// `skip`, an image point of an image point, and names with an index per
/// level.
#[test]
fn nested_sketch_patterns_are_written_like_this_and_round_trip() {
    use craft3d_doc::{InstanceIndex, SketchPatternLayout};
    let mut doc = small();
    let mut sketch = Sketch::new(SketchPlane::default());
    let a = sketch.add_point(0.0, 0.0).unwrap();
    let b = sketch.add_point(1.0, 0.0).unwrap();
    let tab = sketch.add_line(a, b, false).unwrap();
    let chain = |from, to| SketchPatternLayout::Chain { from, to };
    let p1 = sketch
        .add_pattern(vec![tab], Expr::new("k"), chain(a, b))
        .unwrap();
    let end = sketch.image_point(b, InstanceIndex::Last).unwrap();
    let far = sketch.add_point(3.0, 0.0).unwrap();
    let spacer = sketch.add_line(end, far, false).unwrap();
    let p2 = sketch
        .add_nested_pattern(
            vec![spacer],
            vec![p1],
            Expr::new("n"),
            chain(a, far),
            vec![],
        )
        .unwrap();
    let corner = sketch
        .image_path(b, &[InstanceIndex::Last, InstanceIndex::Last])
        .unwrap();
    let hole = sketch.add_point(0.0, -5.0).unwrap();
    let disc = sketch.add_circle(hole, 0.5, false).unwrap();
    sketch
        .add_nested_pattern(
            vec![disc],
            vec![],
            Expr::new("6"),
            SketchPatternLayout::Linear {
                step: [Expr::new("2"), Expr::new("0")],
                second: None,
            },
            vec![InstanceIndex::At(3)],
        )
        .unwrap();
    doc.add_feature(Some("Edge"), FeatureKind::Sketch(sketch))
        .unwrap();
    // A name with an index per level, in a sketch on a face.
    let mut on = Sketch::new(SketchPlane::Face {
        face: "F9:side(e3[2][1])".parse().unwrap(),
        offset: Expr::new("0"),
        x_axis: None,
    });
    on.add_point(0.0, 0.0).unwrap();
    doc.add_feature(Some("Mark"), FeatureKind::Sketch(on))
        .unwrap();
    doc.validate().unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    let kind = &value["document"]["features"][1]["kind"];
    assert_eq!(kind["patterns"][1]["patterns"], serde_json::json!([p1.0]));
    assert_eq!(kind["patterns"][2]["skip"], serde_json::json!([{"at": 3}]));
    let image = kind["entities"]
        .as_array()
        .unwrap()
        .iter()
        .find(|e| e["id"] == corner.0)
        .unwrap();
    assert_eq!(
        image["geometry"],
        serde_json::json!({"type": "image", "of": end.0, "pattern": p2.0, "index": "last"})
    );
    // The curve's own number, then one word for the outer level: bits 32
    // to 47 zero, tag 5 from bit 48, the index plus one.
    let (curve, cell) = (3 + (3_u64 << 32), (5_u64 << 48) + 2);
    assert_eq!(
        value["document"]["features"][2]["kind"]["plane"]["face"],
        serde_json::json!({"feature": 9, "role": "side", "sources": [curve, cell]})
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // What a file may not hold: a cycle, a pattern in two seeds, four
    // levels, an image of an image after it, a name whose levels are not
    // in the form names keep.
    for (from, to) in [
        (
            "\"count\": \"k\",".to_string(),
            format!("\"count\": \"k\",\n            \"patterns\": [{}],", p2.0),
        ),
        (
            "\"count\": \"6\",".to_string(),
            format!("\"count\": \"6\",\n            \"patterns\": [{}],", p1.0),
        ),
        // A trailing level at instance 0, a continuation word without a
        // curve, more levels than a tree has.
        (cell.to_string(), ((5_u64 << 48) + 1).to_string()),
        (format!("{curve},"), String::new()),
        (cell.to_string(), format!("{cell}, {cell}, {cell}")),
    ] {
        let broken = json.replacen(&from, &to, 1);
        assert_ne!(broken, json, "{from}");
        assert!(
            from_manifest_json(broken.as_bytes()).is_err(),
            "{from} -> {to}"
        );
    }
}

/// A version-20 file (patterns of one level, image places) opens
/// unchanged: version 21 adds fields, and changes the meaning of none.
#[test]
fn a_version_20_file_opens_unchanged_and_is_saved_as_the_current_version() {
    use craft3d_doc::{InstanceIndex, SketchPatternLayout};
    let mut doc = small();
    let mut sketch = Sketch::new(SketchPlane::default());
    let a = sketch.add_point(0.0, 0.0).unwrap();
    let b = sketch.add_point(1.0, 0.0).unwrap();
    let run = sketch.add_line(a, b, false).unwrap();
    sketch
        .add_pattern(
            vec![run],
            Expr::new("4"),
            SketchPatternLayout::Chain { from: a, to: b },
        )
        .unwrap();
    sketch.image_point(b, InstanceIndex::Last).unwrap();
    doc.add_feature(Some("Run"), FeatureKind::Sketch(sketch))
        .unwrap();
    let mut on = Sketch::new(SketchPlane::Face {
        face: "F3:side(e3[2])".parse().unwrap(),
        offset: Expr::new("0"),
        x_axis: None,
    });
    on.add_point(0.0, 0.0).unwrap();
    doc.add_feature(Some("Mark"), FeatureKind::Sketch(on))
        .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let old = json.replacen(&version_field(), "\"format_version\": 20", 1);
    assert_ne!(old, json);
    let opened = from_manifest_json(old.as_bytes()).unwrap();
    let before = as_before_79(doc);
    assert_eq!(opened, before);
    assert_eq!(
        to_manifest_json(&opened).unwrap(),
        to_manifest_json(&before).unwrap()
    );
}

/// A fill (format 22): a sheet of the flat faces a sketch's profiles
/// bound, and a boolean that cuts a solid with it, written and read back;
/// a version-21 file (which has no fill) opens unchanged.
#[test]
fn a_fill_is_written_like_this_and_round_trips() {
    use craft3d_doc::{Boolean, BooleanOp, Fill};
    let mut doc = small();
    let fill = doc
        .add_feature(
            Some("Cut sheet"),
            FeatureKind::Fill(Fill {
                sketch: FeatureId(7),
            }),
        )
        .unwrap();
    doc.add_feature(
        Some("Cut"),
        FeatureKind::Boolean(Boolean {
            op: BooleanOp::Subtract,
            target: FeatureId(1),
            tool: fill,
            keep_tool: true,
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    assert_eq!(FORMAT_VERSION, 79);
    let features = value["document"]["features"].as_array().unwrap();
    assert_eq!(
        features[1]["kind"],
        serde_json::json!({"type": "fill", "sketch": 7})
    );
    let read = from_manifest_json(json.as_bytes()).unwrap();
    assert_eq!(read, doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // An unknown field on a fill is refused, as on every kind.
    let extra = json.replacen("\"sketch\": 7", "\"sketch\": 7, \"reversed\": true", 1);
    assert_ne!(extra, json);
    assert!(from_manifest_json(extra.as_bytes()).is_err());
    // A version-21 file opens as it was and is saved as version 22.
    let older = to_manifest_json(&small()).unwrap();
    let old = older.replacen(&version_field(), "\"format_version\": 21", 1);
    assert_ne!(old, older);
    let opened = from_manifest_json(old.as_bytes()).unwrap();
    assert_eq!(opened, as_before_79(small()));
    assert_eq!(
        to_manifest_json(&opened).unwrap(),
        to_manifest_json(&as_before_79(small())).unwrap()
    );
}

#[test]
fn a_fold_is_written_like_this_and_round_trips() {
    use craft3d_doc::{Crease, CreaseKind, EntityId, Expr, Fold};
    let mut doc = small();
    doc.add_feature(
        Some("Folded"),
        FeatureKind::Fold(Fold {
            sketch: FeatureId(7),
            creases: vec![
                Crease {
                    line: EntityId(5),
                    kind: CreaseKind::Valley,
                    angle: Some(Expr::new("fold")),
                    index: craft3d_doc::CurveIndex::Seed,
                    alternate: false,
                },
                Crease {
                    line: EntityId(6),
                    kind: CreaseKind::Mountain,
                    angle: None,
                    index: craft3d_doc::CurveIndex::Seed,
                    alternate: false,
                },
                Crease {
                    line: EntityId(9),
                    kind: CreaseKind::Cut,
                    angle: None,
                    index: craft3d_doc::CurveIndex::Seed,
                    alternate: false,
                },
            ],
            fixed: Some([Expr::new("1 mm"), Expr::new("2 mm")]),
            panels: None,
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    let features = value["document"]["features"].as_array().unwrap();
    assert_eq!(
        features.last().unwrap()["kind"],
        serde_json::json!({"type": "fold", "sketch": 7, "creases": [
            {"line": 5, "kind": "valley", "angle": "fold"},
            {"line": 6, "kind": "mountain"},
            {"line": 9, "kind": "cut"}
        ], "fixed": ["1 mm", "2 mm"]})
    );
    let read = from_manifest_json(json.as_bytes()).unwrap();
    assert_eq!(read, doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // An unknown kind of crease, and an unknown field, are refused.
    let odd = json.replacen("\"kind\": \"cut\"", "\"kind\": \"pleat\"", 1);
    assert_ne!(odd, json);
    assert!(from_manifest_json(odd.as_bytes()).is_err());
    let extra = json.replacen("\"line\": 6,", "\"line\": 6, \"width\": 1,", 1);
    assert_ne!(extra, json);
    assert!(from_manifest_json(extra.as_bytes()).is_err());
}

#[test]
fn a_fold_of_pattern_instances_is_written_like_this_and_round_trips() {
    use craft3d_doc::{Crease, CreaseKind, CurveIndex, EntityId, Expr, Fold};
    let mut doc = small();
    let crease = |index, alternate| Crease {
        line: EntityId(5),
        kind: CreaseKind::Valley,
        angle: Some(Expr::new("fold")),
        index,
        alternate,
    };
    doc.add_feature(
        Some("Pleats"),
        FeatureKind::Fold(Fold {
            sketch: FeatureId(7),
            creases: vec![
                crease(CurveIndex::All, true),
                crease(CurveIndex::At(2), false),
                crease(CurveIndex::Grid(1, 3), false),
            ],
            fixed: None,
            panels: None,
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    let features = value["document"]["features"].as_array().unwrap();
    assert_eq!(
        features.last().unwrap()["kind"]["creases"],
        serde_json::json!([
            {"line": 5, "kind": "valley", "angle": "fold", "instance": "all", "alternate": true},
            {"line": 5, "kind": "valley", "angle": "fold", "instance": {"at": 2}},
            {"line": 5, "kind": "valley", "angle": "fold", "instance": {"grid": [1, 3]}}
        ])
    );
    let read = from_manifest_json(json.as_bytes()).unwrap();
    assert_eq!(read, doc);
    // An instance that is none is refused.
    let odd = json.replacen("\"all\"", "\"some\"", 1);
    assert_ne!(odd, json);
    assert!(from_manifest_json(odd.as_bytes()).is_err());
}

#[test]
fn a_screw_pattern_is_written_like_this_and_round_trips() {
    use craft3d_doc::{Pattern, PatternLayout};
    let mut doc = small();
    doc.set_variable("storey", "2.8 m").unwrap();
    let circular = |step: Option<&str>| {
        FeatureKind::Pattern(Pattern {
            source: FeatureId(1),
            count: Expr::new("28"),
            layout: PatternLayout::Circular {
                point: exprs(["0", "0", "0"]),
                axis: exprs(["0", "0", "1"]),
                angle: Expr::new("360 deg / 28"),
                about: None,
                step: step.map(Expr::new),
            },
        })
    };
    doc.add_feature(Some("Stair"), circular(Some("storey / 28")))
        .unwrap();
    doc.add_feature(Some("Ring"), circular(None)).unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    assert_eq!(FORMAT_VERSION, 79);
    let features = value["document"]["features"].as_array().unwrap();
    assert_eq!(
        features[1]["kind"],
        serde_json::json!({"type": "pattern", "source": 1, "count": "28",
            "layout": {"type": "circular", "point": ["0", "0", "0"], "axis": ["0", "0", "1"],
                       "angle": "360 deg / 28", "step": "storey / 28"}})
    );
    // A plain turn is written as it always was: no `step`.
    assert_eq!(
        features[2]["kind"],
        serde_json::json!({"type": "pattern", "source": 1, "count": "28",
            "layout": {"type": "circular", "point": ["0", "0", "0"], "axis": ["0", "0", "1"],
                       "angle": "360 deg / 28"}})
    );
    let read = from_manifest_json(json.as_bytes()).unwrap();
    assert_eq!(read, doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // A version-22 file opens as it was and is saved as version 23.
    let older = to_manifest_json(&small()).unwrap();
    let old = older.replacen(&version_field(), "\"format_version\": 22", 1);
    assert_ne!(old, older);
    let opened = from_manifest_json(old.as_bytes()).unwrap();
    assert_eq!(opened, as_before_79(small()));
    assert_eq!(
        to_manifest_json(&opened).unwrap(),
        to_manifest_json(&as_before_79(small())).unwrap()
    );
}

/// A split (format 24): one lump of a body of several as a body of its
/// own, said by a face of the source's body and, when pieces of that face
/// lie in several lumps, a number; written and read back, the number left
/// out when there is none; a version-23 file (which has no split) opens
/// unchanged.
#[test]
fn a_split_is_written_like_this_and_round_trips() {
    use craft3d_doc::{PersistentName, Split};
    let mut doc = small();
    let face: PersistentName = "F3:copy(0)/F1:face(4)".parse().unwrap();
    doc.add_feature(
        Some("Left"),
        FeatureKind::Split(Split {
            source: FeatureId(3),
            face: face.clone(),
            number: None,
        }),
    )
    .unwrap();
    doc.add_feature(
        Some("Right"),
        FeatureKind::Split(Split {
            source: FeatureId(3),
            face,
            number: Some(1),
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    assert_eq!(FORMAT_VERSION, 79);
    let features = value["document"]["features"].as_array().unwrap();
    let face_json = serde_json::json!({"feature": 3, "role": "copy", "sources": [0],
        "of": {"feature": 1, "role": "face", "sources": [4]}});
    assert_eq!(
        features[1]["kind"],
        serde_json::json!({"type": "split", "source": 3, "face": face_json})
    );
    assert_eq!(
        features[2]["kind"],
        serde_json::json!({"type": "split", "source": 3, "face": face_json, "number": 1})
    );
    let read = from_manifest_json(json.as_bytes()).unwrap();
    assert_eq!(read, doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // An unknown field on a split is refused, as on every kind.
    let extra = json.replacen("\"source\": 3", "\"source\": 3, \"keep\": true", 1);
    assert_ne!(extra, json);
    assert!(from_manifest_json(extra.as_bytes()).is_err());
    // A version-23 file opens as it was and is saved as version 24.
    let older = to_manifest_json(&small()).unwrap();
    let old = older.replacen(&version_field(), "\"format_version\": 23", 1);
    assert_ne!(old, older);
    let opened = from_manifest_json(old.as_bytes()).unwrap();
    assert_eq!(opened, as_before_79(small()));
    assert_eq!(
        to_manifest_json(&opened).unwrap(),
        to_manifest_json(&as_before_79(small())).unwrap()
    );
}

/// An import (format 25): the feature names the file's bytes by their
/// SHA-256, and the archive holds them once as `blobs/<sha256>.step`,
/// however many features read solids of it; a file without the bytes, or
/// with bytes that do not hash to their name, is refused; a version-24
/// file (which has no import) opens unchanged.
#[test]
fn an_import_is_written_like_this_and_round_trips() {
    use craft3d_doc::{Blob, Import};
    let step = b"ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\nENDSEC;\nEND-ISO-10303-21;\n".to_vec();
    let blob = Blob::new(step.clone());
    let sha = blob.sha256();
    assert_eq!(sha.len(), 64);
    let mut doc = small();
    for solid in 0..2 {
        doc.add_feature(
            None,
            FeatureKind::Import(Import {
                file_name: "part.step".to_string(),
                solid,
                data: blob.clone(),
            }),
        )
        .unwrap();
    }
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    assert_eq!(FORMAT_VERSION, 79);
    assert_eq!(
        value["document"]["features"][2]["kind"],
        serde_json::json!({"type": "import", "file_name": "part.step", "solid": 1, "sha256": sha})
    );
    let bytes = to_bytes(&doc).unwrap();
    let entries = read_stored(&bytes).unwrap();
    let names: Vec<&str> = entries.iter().map(|e| e.name).collect();
    let blob_name = format!("blobs/{sha}.step");
    assert_eq!(names, [MANIFEST_NAME, blob_name.as_str()]);
    assert_eq!(entries[1].data, step.as_slice());
    let read = from_bytes(&bytes).unwrap();
    assert_eq!(read, doc);
    // The same bytes again: a document is a function of its content.
    assert_eq!(to_bytes(&read).unwrap(), bytes);
    // The manifest alone has no bytes.
    assert!(matches!(
        from_manifest_json(json.as_bytes()),
        Err(FormatError::MissingBlob { .. })
    ));
    let missing = write_stored(&[(MANIFEST_NAME, json.as_bytes())]).unwrap();
    let error = from_bytes(&missing).unwrap_err();
    assert!(error.to_string().contains(&blob_name), "{error}");
    // Bytes that do not hash to their name.
    let mut changed = step.clone();
    changed[0] = b'X';
    let damaged = write_stored(&[
        (MANIFEST_NAME, json.as_bytes()),
        (blob_name.as_str(), &changed),
    ])
    .unwrap();
    assert!(matches!(
        from_bytes(&damaged),
        Err(FormatError::DamagedBlob { .. })
    ));
    // An unknown field on an import is refused, as on every kind.
    let extra = json.replacen("\"solid\": 0", "\"solid\": 0, \"scale\": 2", 1);
    assert_ne!(extra, json);
    assert!(from_manifest_json(extra.as_bytes()).is_err());
    // A version-24 file opens as it was and is saved as version 25.
    let older = to_manifest_json(&small()).unwrap();
    let old = older.replacen(&version_field(), "\"format_version\": 24", 1);
    assert_ne!(old, older);
    let opened = from_manifest_json(old.as_bytes()).unwrap();
    assert_eq!(opened, as_before_79(small()));
    assert_eq!(
        to_manifest_json(&opened).unwrap(),
        to_manifest_json(&as_before_79(small())).unwrap()
    );
}

#[test]
fn the_cap_on_entity_tolerances_is_kept_and_absent_means_the_default() {
    let mut document = Document::new(Units::default());
    let plain = to_manifest_json(&document).unwrap();
    // Not written when it is the default (10 000 times the linear
    // tolerance since format 79; a file of an older version without one
    // is given the 1000 times it was saved under, `as_before_79`).
    assert!(!plain.contains("loosest"));
    assert_eq!(
        from_manifest_json(plain.as_bytes())
            .unwrap()
            .tolerance
            .loosest,
        None
    );
    document.tolerance.loosest = Some(5e-4);
    let json = to_manifest_json(&document).unwrap();
    let back = from_manifest_json(json.as_bytes()).unwrap();
    assert_eq!(back.tolerance, document.tolerance);
    assert_eq!(back.tolerance.loosest_linear(), 5e-4);
    assert_eq!(
        craft3d_doc::Tolerance::default().loosest_linear(),
        10_000.0 * craft3d_doc::Tolerance::default().linear
    );
    // An older file without a cap of its own keeps the one it was saved
    // under, saved from now on as its own.
    let older = plain.replacen(&version_field(), "\"format_version\": 78", 1);
    assert_ne!(older, plain);
    let read = from_manifest_json(older.as_bytes()).unwrap();
    assert_eq!(read.tolerance.loosest, Some(1000.0 * read.tolerance.linear));
    assert!(to_manifest_json(&read).unwrap().contains("\"loosest\": "));
}

/// A document whose imported files together would make a `.3dcraft` file
/// larger than a file that is read is not saved: saving it would lose the
/// work at the next open. `size_with` says so before an import.
#[test]
fn a_document_too_large_to_open_again_is_not_saved() {
    use craft3d_doc::{Blob, Import};
    let mut doc = small();
    let size = 90 * 1024 * 1024;
    for k in 0..3u8 {
        let blob = Blob::new(vec![b'0' + k; size]);
        if k < 2 {
            doc.add_feature(
                None,
                FeatureKind::Import(Import {
                    file_name: format!("part{k}.step"),
                    solid: 0,
                    data: blob,
                }),
            )
            .unwrap();
        } else {
            // A third would not fit.
            let total = craft3d_format::size_with(&doc, &blob, 1).unwrap();
            assert!(total > MAX_FILE_BYTES, "{total}");
            // The same bytes again cost nothing.
            let again = Blob::new(vec![b'0'; size]);
            assert!(craft3d_format::size_with(&doc, &again, 1).unwrap() <= MAX_FILE_BYTES);
            doc.add_feature(
                None,
                FeatureKind::Import(Import {
                    file_name: "part2.step".to_string(),
                    solid: 0,
                    data: blob,
                }),
            )
            .unwrap();
        }
    }
    let error = to_bytes(&doc).unwrap_err();
    assert!(matches!(error, FormatError::TooLarge { .. }), "{error}");
    assert!(error.to_string().contains("imported files"), "{error}");
}

/// An entry under `blobs/` that no feature names is not read: a file with
/// a stray (even damaged) one opens.
#[test]
fn a_blob_no_feature_names_is_not_read() {
    let json = to_manifest_json(&small()).unwrap();
    let stray = format!("blobs/{}.step", "0".repeat(64));
    let bytes = write_stored(&[
        (MANIFEST_NAME, json.as_bytes()),
        (stray.as_str(), b"not what the name says"),
    ])
    .unwrap();
    assert_eq!(from_bytes(&bytes).unwrap(), small());
}

/// Assertions (format 28): the measure as a JSON object, what it must be
/// as expressions; they round trip, and one without a bound is refused.
#[test]
fn assertions_are_written_like_this_and_round_trip() {
    use craft3d_doc::{Assertion, Expect};
    let mut doc = small();
    let entries = [
        (
            "holes go through",
            r#"{"measure":"through","of":{"hole":true,"madeBy":"F1"}}"#,
            Expect::Is(true),
        ),
        (
            "volume",
            r#"{"measure":"volume","of":"F1"}"#,
            Expect::Equal {
                value: Expr::new("width * width / 2 * 10 mm"),
                tol: Some(Expr::new("1e-6")),
            },
        ),
        (
            "wall",
            r#"{"measure":"thickness","of":"F1"}"#,
            Expect::Within {
                min: Some(Expr::new("2 mm")),
                max: None,
            },
        ),
    ];
    for (name, measure, expect) in entries {
        // A condition (format 46) on one of them; the others have none.
        let when = (name == "wall").then(|| Expr::new("width > 1 mm"));
        doc.add_assertion(Assertion {
            name: name.into(),
            measure: measure.into(),
            expect,
            when,
        })
        .unwrap();
    }
    let back = from_bytes(&to_bytes(&doc).unwrap()).unwrap();
    assert_eq!(back, doc);
    let json: serde_json::Value = serde_json::from_str(&to_manifest_json(&doc).unwrap()).unwrap();
    assert_eq!(
        json["document"]["assertions"],
        serde_json::json!([
            {"name": "holes go through", "measure": {"measure": "through", "of": {"hole": true, "madeBy": "F1"}}, "expect": {"is": true}},
            {"name": "volume", "measure": {"measure": "volume", "of": "F1"}, "expect": {"eq": "width * width / 2 * 10 mm", "tol": "1e-6"}},
            {"name": "wall", "measure": {"measure": "thickness", "of": "F1"}, "expect": {"min": "2 mm"}, "when": "width > 1 mm"},
        ])
    );
    // Without assertions the field is not written at all.
    assert!(!to_manifest_json(&small()).unwrap().contains("assertions"));
    // An expectation without a bound, two of one name, unknown fields.
    let with = |assertions: &str| {
        let text = to_manifest_json(&small()).unwrap();
        let at = text.find("\"next_feature_id\"").unwrap();
        let (head, tail) = text.split_at(at);
        format!("{head}\"assertions\": {assertions},\n    {tail}")
    };
    for bad in [
        r#"[{"name": "a", "measure": {"measure": "volume"}, "expect": {}}]"#,
        r#"[{"name": "a", "measure": {"measure": "volume"}, "expect": {"is": true}}, {"name": "a", "measure": {"measure": "area"}, "expect": {"is": true}}]"#,
        r#"[{"name": "a", "measure": {"measure": "volume"}, "expect": {"at": "1"}}]"#,
        r#"[{"name": "a", "measure": {"measure": "volume"}, "expect": {"is": true}, "extra": 1}]"#,
    ] {
        load_error(&with(bad));
    }
    // The same with a sound assertion loads.
    let good = with(r#"[{"name": "a", "measure": {"measure": "volume"}, "expect": {"max": "1"}}]"#);
    assert_eq!(
        from_manifest_json(good.as_bytes())
            .unwrap()
            .assertions
            .len(),
        1
    );
}

#[test]
fn hidden_features_are_written_like_this_and_round_trip() {
    let mut doc = small();
    doc.set_hidden(FeatureId(1), true).unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    assert_eq!(FORMAT_VERSION, 79);
    assert_eq!(value["document"]["hidden"], serde_json::json!([1]));
    let read = from_manifest_json(json.as_bytes()).unwrap();
    assert_eq!(read, doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // Nothing hidden: no field at all, as before version 30.
    let plain = to_manifest_json(&small()).unwrap();
    assert!(!plain.contains("\"hidden\""));
    // A list out of order, or of an id never given out, is refused.
    let field = "\"hidden\": [\n      1\n    ]";
    assert!(json.contains(field), "{json}");
    for bad in ["[1, 1]", "[7]", "[0]", "[\"F1\"]"] {
        let edited = json.replacen(field, &format!("\"hidden\": {bad}"), 1);
        assert!(from_manifest_json(edited.as_bytes()).is_err(), "{bad}");
    }
    // A version-29 file opens as it was and is saved as version 30.
    let older = to_manifest_json(&small()).unwrap();
    let old = older.replacen(&version_field(), "\"format_version\": 29", 1);
    assert_ne!(old, older);
    assert_eq!(
        from_manifest_json(old.as_bytes()).unwrap(),
        as_before_79(small())
    );
}

/// Tables (version 33): written like this, read back the same, a choice
/// parameter that takes its labels from one, and a malformed table
/// refused.
#[test]
fn tables_are_written_like_this_and_round_trip() {
    use craft3d_doc::{ParamKind, PublicParam, Table, TableCell, TableColumn};
    let mut doc = small();
    doc.set_table(Table {
        name: "belt".into(),
        key: "profile".into(),
        columns: vec![
            TableColumn {
                name: "profile".into(),
                unit: None,
            },
            TableColumn {
                name: "pitch".into(),
                unit: Some("mm".into()),
            },
        ],
        rows: vec![
            vec![TableCell::Text("GT2".into()), TableCell::Number(2.0)],
            vec![TableCell::Text("HTD3".into()), TableCell::Number(3.5)],
        ]
        .into(),
    })
    .unwrap();
    doc.set_variable("profile", "2").unwrap();
    doc.set_variable("pitch", "belt[profile].pitch + belt[\"GT2\"].pitch")
        .unwrap();
    doc.publish_variable(
        "profile",
        PublicParam {
            kind: ParamKind::Choice,
            choices_from: Some("belt".into()),
            default: Expr::new("1"),
            ..PublicParam::default()
        },
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    assert_eq!(FORMAT_VERSION, 79);
    assert_eq!(
        value["document"]["tables"],
        serde_json::json!([{"name": "belt", "key": "profile",
            "columns": [{"name": "profile"}, {"name": "pitch", "unit": "mm"}],
            "rows": [["GT2", 2.0], ["HTD3", 3.5]]}])
    );
    let profile = &value["document"]["variables"].as_array().unwrap()[1];
    assert_eq!(profile["public"]["choices_from"], "belt");
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // None written when there are none.
    assert!(!to_manifest_json(&small()).unwrap().contains("tables"));
    // A row of the wrong length, an unknown field, a choice from a table
    // that is not there: refused.
    let mut short = value.clone();
    short["document"]["tables"][0]["rows"][1] = serde_json::json!(["HTD3"]);
    assert!(from_manifest_json(short.to_string().as_bytes()).is_err());
    let mut unknown = value.clone();
    unknown["document"]["tables"][0]["x"] = serde_json::json!(1);
    assert!(from_manifest_json(unknown.to_string().as_bytes()).is_err());
    let mut missing = value.clone();
    missing["document"]["variables"][1]["public"]["choices_from"] = serde_json::json!("strap");
    assert!(from_manifest_json(missing.to_string().as_bytes()).is_err());
    assert!(from_manifest_json(value.to_string().as_bytes()).is_ok());
}

/// Conditions (version 34): a feature's `when` is written as its text,
/// only when set, and read back the same.
#[test]
fn a_condition_is_written_like_this_and_round_trips() {
    let mut doc = small();
    doc.set_variable("lid", "1").unwrap();
    let id = doc.features[0].id;
    doc.feature_mut(id).unwrap().when = Some(Expr::new("lid && 2 > 1"));
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(FORMAT_VERSION, 79);
    assert_eq!(value["document"]["features"][0]["when"], "lid && 2 > 1");
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // None written when there is none.
    assert!(!to_manifest_json(&small()).unwrap().contains("\"when\""));
    // A condition that is no text is refused.
    let mut wrong = value.clone();
    wrong["document"]["features"][0]["when"] = serde_json::json!(1);
    assert!(from_manifest_json(wrong.to_string().as_bytes()).is_err());
}

/// Curves from formulas and live splines (version 35): written as their
/// expressions and point ids, without their fits, and read back the same.
#[test]
fn formula_curves_and_live_splines_are_written_like_this_and_round_trip() {
    let mut doc = small();
    let sketch = doc
        .add_feature(Some("S"), FeatureKind::Sketch(Sketch::default()))
        .unwrap();
    doc.edit_sketch(sketch, |s| {
        let a = s.add_point(0.0, 0.0)?;
        let b = s.add_point(1.0, 1.0)?;
        let c = s.add_point(2.0, 0.0)?;
        s.add_formula(
            [
                Expr::new("t"),
                Expr::new("t^2"),
                Expr::new("0"),
                Expr::new("1"),
            ],
            a,
            b,
            false,
        )?;
        s.add_interpolated(2, vec![a, b, c], true)
    })
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(FORMAT_VERSION, 79);
    let entities = &value["document"]["features"][1]["kind"]["entities"];
    assert_eq!(
        entities[3]["geometry"],
        serde_json::json!({"type": "formula", "x": "t", "y": "t^2", "from": "0", "to": "1", "start": 1, "end": 2})
    );
    assert_eq!(
        entities[4]["geometry"],
        serde_json::json!({"type": "interpolated", "degree": 2, "through": [1, 2, 3]})
    );
    assert_eq!(entities[4]["construction"], true);
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // A formula curve that ends on no point is refused.
    let mut wrong = value.clone();
    wrong["document"]["features"][1]["kind"]["entities"][3]["geometry"]["end"] =
        serde_json::json!(99);
    assert!(from_manifest_json(wrong.to_string().as_bytes()).is_err());
}

/// Version 71: a live spline says at what parameters it takes its points
/// (`spacing`, written only when not `greville`), round trips, and a
/// version-70 file, which has none, reads as greville: the fit every live
/// spline had, so it regenerates to the shape it was saved with. An
/// unknown spacing ("even" too, which was never written by a release) is
/// refused, not read.
#[test]
fn the_spacing_of_a_live_spline_is_written_like_this_and_round_trips() {
    use craft3d_doc::SplineSpacing;
    assert_eq!(FORMAT_VERSION, 79);
    let mut doc = small();
    let sketch = doc
        .add_feature(Some("S"), FeatureKind::Sketch(Sketch::default()))
        .unwrap();
    doc.edit_sketch(sketch, |s| {
        let p: Vec<EntityId> = [(0.0, 0.0), (1.0, 1.0), (3.0, 0.5), (6.0, 2.0)]
            .into_iter()
            .map(|(x, y)| s.add_point(x, y))
            .collect::<Result<_, _>>()?;
        s.add_interpolated_spaced(3, p.clone(), SplineSpacing::Greville, false)?;
        s.add_interpolated_spaced(3, p, SplineSpacing::Chord, true)
    })
    .unwrap();
    doc.validate().unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], 79);
    let entities = &value["document"]["features"][1]["kind"]["entities"];
    assert_eq!(
        entities[4]["geometry"],
        serde_json::json!({"type": "interpolated", "degree": 3, "through": [1, 2, 3, 4]})
    );
    assert_eq!(
        entities[5]["geometry"],
        serde_json::json!({"type": "interpolated", "degree": 3, "through": [1, 2, 3, 4], "spacing": "chord"})
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // A version-70 file has no spacing: its live splines read as greville.
    let mut older = value.clone();
    older["format_version"] = serde_json::json!(70);
    older["document"]["features"][1]["kind"]["entities"][5]["geometry"]
        .as_object_mut()
        .unwrap()
        .remove("spacing");
    let read = from_manifest_json(older.to_string().as_bytes()).unwrap();
    let FeatureKind::Sketch(read_sketch) = &read.features[1].kind else {
        panic!("not a sketch");
    };
    let spacings: Vec<SplineSpacing> = read_sketch
        .entities
        .iter()
        .filter_map(|e| match &e.geometry {
            craft3d_doc::Geometry::Interpolated { spacing, .. } => Some(*spacing),
            _ => None,
        })
        .collect();
    assert_eq!(spacings, vec![SplineSpacing::Greville; 2]);
    // An unknown spacing, or one that is no name, is refused.
    for bad in [
        serde_json::json!("even"),
        serde_json::json!("centripetal"),
        serde_json::json!(1),
    ] {
        let mut wrong = value.clone();
        wrong["document"]["features"][1]["kind"]["entities"][5]["geometry"]["spacing"] =
            bad.clone();
        assert!(
            from_manifest_json(wrong.to_string().as_bytes()).is_err(),
            "{bad}"
        );
    }
}

/// A developable and an unfold (format 39): a sheet between a sketch's
/// chain and edges of a body, and the pattern of its face, written and
/// read back; a version-38 file (which has neither) opens unchanged.
#[test]
fn a_developable_and_an_unfold_are_written_like_this_and_round_trip() {
    use craft3d_doc::{Developable, Expr, NameRole, PersistentName, Rail, Unfold};
    let mut doc = small();
    let edge: PersistentName = "F1:edge(3)".parse().unwrap();
    let sheet = doc
        .add_feature(
            Some("Panel"),
            FeatureKind::Developable(Developable {
                a: Rail::Sketch(FeatureId(7)),
                b: Rail::Edges(vec![edge]),
            }),
        )
        .unwrap();
    doc.add_feature(
        Some("Pattern"),
        FeatureKind::Unfold(Unfold {
            faces: vec![PersistentName::new(sheet, NameRole::Face, vec![0])],
            at: [Expr::new("0"), Expr::new("-40 mm"), Expr::new("0")],
            angle: Expr::new("90 deg"),
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    assert_eq!(FORMAT_VERSION, 79);
    let features = value["document"]["features"].as_array().unwrap();
    let n = features.len();
    assert_eq!(features[n - 2]["kind"]["type"], "developable");
    assert_eq!(
        features[n - 2]["kind"]["a"],
        serde_json::json!({"sketch": 7})
    );
    assert_eq!(features[n - 1]["kind"]["type"], "unfold");
    assert_eq!(
        features[n - 1]["kind"]["at"],
        serde_json::json!(["0", "-40 mm", "0"])
    );
    let read = from_manifest_json(json.as_bytes()).unwrap();
    assert_eq!(read, doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // A version-38 file opens as it was and is saved as version 39.
    let older = to_manifest_json(&small()).unwrap();
    let old = older.replacen(&version_field(), "\"format_version\": 38", 1);
    assert_ne!(old, older);
    let opened = from_manifest_json(old.as_bytes()).unwrap();
    assert_eq!(opened, as_before_79(small()));
    assert_eq!(
        to_manifest_json(&opened).unwrap(),
        to_manifest_json(&as_before_79(small())).unwrap()
    );
}

#[test]
fn a_sheet_metal_part_is_written_like_this_and_round_trips() {
    use craft3d_doc::{
        BendDirection, CornerRelief, EntityId, Expr, Flange, FlangeFrom, FlangeOn, Pick,
        ReliefShape, SheetMetal,
    };
    let mut doc = small();
    doc.add_feature(
        Some("Tray"),
        FeatureKind::SheetMetal(SheetMetal {
            sketch: FeatureId(7),
            thickness: Expr::new("t"),
            radius: Expr::new("2 mm"),
            k_factor: Expr::new("0.42"),
            flanges: vec![
                Flange {
                    on: FlangeOn::Base(EntityId(5)),
                    length: Expr::new("20 mm"),
                    angle: Expr::new("90 deg"),
                    direction: BendDirection::Up,
                    radius: None,
                    k_factor: None,
                    from: FlangeFrom::Tangent,
                    inset_start: None,
                    inset_end: None,
                    outline: None,
                    id: 1,
                },
                Flange {
                    id: 2,
                    on: FlangeOn::Tip(0),
                    length: Expr::new("8 mm"),
                    angle: Expr::new("45 deg"),
                    direction: BendDirection::Down,
                    radius: Some(Expr::new("3 mm")),
                    k_factor: Some(Expr::new("0.5")),
                    from: FlangeFrom::Mould,
                    inset_start: None,
                    inset_end: None,
                    outline: None,
                },
            ],
            relief: Some(CornerRelief {
                shape: Pick::Named(ReliefShape::Tear),
                size: Expr::new("4 mm"),
            }),
            cutouts: vec![FeatureId(7)],
            corner: None,
            corners: Vec::new(),
            next_flange_id: 3,
            bend_relief: None,
            jogs: Vec::new(),
            formed_louvres: Vec::new(),
            curved_flanges: Vec::new(),
            max_strain: None,
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    let features = value["document"]["features"].as_array().unwrap();
    assert_eq!(
        features.last().unwrap()["kind"],
        serde_json::json!({"type": "sheetMetal", "sketch": 7, "thickness": "t", "radius": "2 mm",
            "k_factor": "0.42", "flanges": [
            {"base": 5, "length": "20 mm", "angle": "90 deg", "direction": "up"},
            {"tip": 0, "length": "8 mm", "angle": "45 deg", "direction": "down", "radius": "3 mm",
             "k_factor": "0.5", "from": "mould"}
        ], "relief": {"shape": "tear", "size": "4 mm"}, "cutouts": [7]})
    );
    let read = from_manifest_json(json.as_bytes()).unwrap();
    assert_eq!(read, doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // An unknown relief shape, and an unknown field, are refused.
    let odd = json.replacen("\"shape\": \"tear\"", "\"shape\": \"slot\"", 1);
    assert_ne!(odd, json);
    assert!(from_manifest_json(odd.as_bytes()).is_err());
    let extra = json.replacen("\"tip\": 0,", "\"tip\": 0, \"width\": 1,", 1);
    assert_ne!(extra, json);
    assert!(from_manifest_json(extra.as_bytes()).is_err());
}

/// A flange's insets, its outline of its own and a flange on a side
/// (format 49) are written only when set, like this, and
/// load back the same; a side's end is start or end, nothing else.
#[test]
fn sheet_metal_insets_sides_and_outlines_are_written_like_this_and_round_trip() {
    use craft3d_doc::{
        BendDirection, EntityId, Expr, Flange, FlangeFrom, FlangeOn, FlangeSide, SheetMetal,
    };
    let flange = |on: FlangeOn| Flange {
        on,
        length: Expr::new("20 mm"),
        angle: Expr::new("90 deg"),
        direction: BendDirection::Up,
        radius: None,
        k_factor: None,
        from: FlangeFrom::Tangent,
        inset_start: None,
        inset_end: None,
        outline: None,
        id: 0,
    };
    let mut doc = small();
    let inset = Flange {
        inset_start: Some(Expr::new("5 mm")),
        inset_end: Some(Expr::new("w / 4")),
        id: 1,
        ..flange(FlangeOn::Base(EntityId(5)))
    };
    let outlined = Flange {
        length: Expr::new("0"),
        outline: Some(FeatureId(7)),
        id: 2,
        ..flange(FlangeOn::Base(EntityId(6)))
    };
    doc.add_feature(
        Some("Tray"),
        FeatureKind::SheetMetal(SheetMetal {
            sketch: FeatureId(7),
            thickness: Expr::new("1 mm"),
            radius: Expr::new("1 mm"),
            k_factor: Expr::new("0.4"),
            flanges: vec![
                inset,
                outlined,
                Flange {
                    id: 3,
                    ..flange(FlangeOn::Side(0, FlangeSide::End))
                },
            ],
            relief: None,
            cutouts: Vec::new(),
            corner: None,
            corners: Vec::new(),
            next_flange_id: 4,
            bend_relief: None,
            jogs: Vec::new(),
            formed_louvres: Vec::new(),
            curved_flanges: Vec::new(),
            max_strain: None,
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    let features = value["document"]["features"].as_array().unwrap();
    assert_eq!(
        features.last().unwrap()["kind"]["flanges"],
        serde_json::json!([
            {"base": 5, "length": "20 mm", "angle": "90 deg", "direction": "up",
             "inset_start": "5 mm", "inset_end": "w / 4"},
            {"base": 6, "length": "0", "angle": "90 deg", "direction": "up", "outline": 7},
            {"side": {"flange": 0, "end": "end"}, "length": "20 mm", "angle": "90 deg",
             "direction": "up"}
        ])
    );
    let read = from_manifest_json(json.as_bytes()).unwrap();
    assert_eq!(read, doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    let odd = json.replacen("\"end\": \"end\"", "\"end\": \"middle\"", 1);
    assert_ne!(odd, json);
    assert!(from_manifest_json(odd.as_bytes()).is_err());
}

/// A file older than 49 that refers to a sheet-metal
/// part's rim or edge (a fillet on an edge beside a rim, a colour on a
/// rim) loads with a warning per name that says the names changed and
/// names it; references to the part's skins, and the same file at the
/// current version, give none.
#[test]
fn an_older_file_naming_a_sheet_metal_rim_or_edge_warns_by_name() {
    use craft3d_doc::{
        Appearance, BendDirection, Fillet, Flange, FlangeFrom, FlangeOn, PersistentName, SheetMetal,
    };
    use craft3d_format::from_manifest_json_noted;
    let name = |text: &str| text.parse::<PersistentName>().unwrap();
    let mut doc = small();
    let part = doc
        .add_feature(
            Some("Tray"),
            FeatureKind::SheetMetal(SheetMetal {
                sketch: FeatureId(1),
                thickness: Expr::new("1 mm"),
                radius: Expr::new("1 mm"),
                k_factor: Expr::new("0.5"),
                flanges: vec![Flange {
                    on: FlangeOn::Base(EntityId(5)),
                    length: Expr::new("20 mm"),
                    angle: Expr::new("90 deg"),
                    direction: BendDirection::Up,
                    radius: None,
                    k_factor: None,
                    from: FlangeFrom::Tangent,
                    inset_start: None,
                    inset_end: None,
                    outline: None,
                    id: 1,
                }],
                relief: None,
                cutouts: Vec::new(),
                corner: None,
                corners: Vec::new(),
                next_flange_id: 2,
                bend_relief: None,
                jogs: Vec::new(),
                formed_louvres: Vec::new(),
                curved_flanges: Vec::new(),
                max_strain: None,
            }),
        )
        .unwrap();
    let f = part.0;
    let rim = format!("F{f}:rim(77)/F{f}:face(0)");
    let skin = format!("F{f}:copy(0)/F{f}:face(0)");
    doc.add_feature(
        Some("Round"),
        FeatureKind::Fillet(Fillet {
            edges: vec![EdgeRef::Faces([name(&rim), name(&skin)])],
            radius: Expr::new("1 mm"),
            chain: false,
            fade: Vec::new(),
        }),
    )
    .unwrap();
    let colour = Some(Appearance {
        color: [200, 30, 30],
        metallic: None,
        roughness: None,
        optics: Default::default(),
    });
    let painted = format!("F{f}:rim(78)/F{f}:face(2)");
    doc.set_face_appearance(part, name(&painted), colour)
        .unwrap();
    doc.set_face_appearance(part, name(&format!("F{f}:copy(1)/F{f}:face(2)")), colour)
        .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let (_, now) = from_manifest_json_noted(json.as_bytes()).unwrap();
    assert!(now.is_empty(), "{now:?}");
    let mut value: serde_json::Value = serde_json::from_str(&json).unwrap();
    value["format_version"] = serde_json::json!(47);
    let (read, warnings) = from_manifest_json_noted(value.to_string().as_bytes()).unwrap();
    assert_eq!(read, as_before_79(doc.clone()));
    assert_eq!(warnings.len(), 2, "{warnings:?}");
    for w in &warnings {
        assert!(
            w.contains("sheet-metal edge names changed in format 49: pick the edge again"),
            "{w}"
        );
    }
    assert!(
        warnings
            .iter()
            .any(|w| w.contains("feature `Round`") && w.contains(&rim)),
        "{warnings:?}"
    );
    assert!(
        warnings.iter().any(|w| w.contains(&painted)),
        "{warnings:?}"
    );
}

/// Outputs (format 43) are saved as written, in their order, a measure as
/// a JSON object and an expression as its text, and load back the same.
#[test]
fn outputs_round_trip() {
    let mut doc = Document::new(Units::default());
    doc.set_variable("V", "0.3 * (1 m)^3").unwrap();
    doc.set_output(craft3d_doc::Output::new(
        "T",
        craft3d_doc::OutputDef::Measure(r#"{"measure":"levelFor","of":"F1","volume":"V"}"#.into()),
    ))
    .unwrap();
    doc.set_output(craft3d_doc::Output::new(
        "half",
        craft3d_doc::OutputDef::Expr(Expr::new("T / 2")),
    ))
    .unwrap();
    // A label and a unit to show it in (version 56).
    let mut stress = craft3d_doc::Output::new(
        "stress",
        craft3d_doc::OutputDef::Expr(Expr::new("1000 N / (100 * (1 mm)^2)")),
    );
    stress.label = Some("Bending stress".into());
    stress.unit = Some("N/mm²".into());
    doc.set_output(stress).unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(
        value["document"]["outputs"],
        serde_json::json!([
            {"name": "T", "measure": {"measure": "levelFor", "of": "F1", "volume": "V"}},
            {"name": "half", "expr": "T / 2"},
            {"name": "stress", "expr": "1000 N / (100 * (1 mm)^2)", "label": "Bending stress", "unit": "N/mm²"}
        ])
    );
    let bytes = to_bytes(&doc).unwrap();
    assert_eq!(from_bytes(&bytes).unwrap(), doc);
    // A document without outputs writes none.
    let plain = to_manifest_json(&Document::new(Units::default())).unwrap();
    assert!(!plain.contains("outputs"), "{plain}");
}

/// An output with both a measure and an expression, or with neither (a
/// file edited by hand), is refused by its name, not read as one of them.
#[test]
fn an_output_with_both_or_neither_is_refused_by_name() {
    let json = to_manifest_json(&small()).unwrap();
    let mut value: serde_json::Value = serde_json::from_str(&json).unwrap();
    for (output, says) in [
        (
            serde_json::json!({"name": "T", "measure": {"measure": "volume"}, "expr": "1 mm"}),
            "not both",
        ),
        (serde_json::json!({"name": "T"}), "has neither"),
    ] {
        value["document"]["outputs"] = serde_json::json!([output]);
        let text = load_error(&value.to_string()).to_string();
        assert!(text.contains("output `T`") && text.contains(says), "{text}");
    }
}

/// Closed corners and choices by expression (format 44): a name is written
/// as itself, an expression as `{"expr": …}`; both round-trip, and an
/// unknown corner kind is refused on load.
#[test]
fn closed_sheet_metal_corners_are_written_like_this_and_round_trip() {
    use craft3d_doc::{
        BendDirection, CornerClose, CornerKind, CornerRelief, EntityId, Expr, Flange, FlangeFrom,
        FlangeOn, Pick, SheetCorner, SheetMetal,
    };
    let flange = |line: u64, id: u32| Flange {
        id,
        on: FlangeOn::Base(EntityId(line)),
        length: Expr::new("20 mm"),
        angle: Expr::new("90 deg"),
        direction: BendDirection::Up,
        radius: None,
        k_factor: None,
        from: FlangeFrom::Tangent,
        inset_start: None,
        inset_end: None,
        outline: None,
    };
    let mut doc = small();
    doc.add_feature(
        Some("Box"),
        FeatureKind::SheetMetal(SheetMetal {
            sketch: FeatureId(7),
            thickness: Expr::new("1.5 mm"),
            radius: Expr::new("2 mm"),
            k_factor: Expr::new("0.42"),
            flanges: vec![flange(5, 1), flange(6, 2)],
            relief: Some(CornerRelief {
                shape: Pick::Expr(Expr::new("notch")),
                size: Expr::new("4 mm"),
            }),
            cutouts: Vec::new(),
            corner: Some(CornerClose {
                kind: Pick::Expr(Expr::new("seam")),
                gap: Some(Expr::new("0.3 mm")),
            }),
            corners: vec![SheetCorner {
                flanges: [0, 1],
                kind: Pick::Named(CornerKind::Miter),
                gap: None,
                over: Some(1),
            }],
            next_flange_id: 3,
            bend_relief: None,
            jogs: Vec::new(),
            formed_louvres: Vec::new(),
            curved_flanges: Vec::new(),
            max_strain: None,
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    let kind = &value["document"]["features"]
        .as_array()
        .unwrap()
        .last()
        .unwrap()["kind"];
    assert_eq!(
        kind["relief"],
        serde_json::json!({"shape": {"expr": "notch"}, "size": "4 mm"})
    );
    assert_eq!(
        kind["corner"],
        serde_json::json!({"kind": {"expr": "seam"}, "gap": "0.3 mm"})
    );
    assert_eq!(
        kind["corners"],
        serde_json::json!([{"flanges": [0, 1], "kind": "miter", "over": 1}])
    );
    let read = from_manifest_json(json.as_bytes()).unwrap();
    assert_eq!(read, doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    let odd = json.replacen("\"kind\": \"miter\"", "\"kind\": \"weld\"", 1);
    assert_ne!(odd, json);
    assert!(from_manifest_json(odd.as_bytes()).is_err());
}

#[test]
fn a_fold_of_thick_panels_is_written_like_this_and_round_trips() {
    use craft3d_doc::{
        Crease, CreaseKind, CurveIndex, EntityId, Expr, Fold, FoldPanels, PanelSide,
    };
    let mut doc = small();
    doc.add_feature(
        Some("Panels"),
        FeatureKind::Fold(Fold {
            sketch: FeatureId(7),
            creases: vec![Crease {
                line: EntityId(5),
                kind: CreaseKind::Valley,
                angle: Some(Expr::new("fold")),
                index: CurveIndex::Seed,
                alternate: false,
            }],
            fixed: None,
            panels: Some(FoldPanels {
                thickness: Expr::new("2 mm"),
                clearance: Expr::new("1 mm"),
                side: PanelSide::Front,
            }),
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    let features = value["document"]["features"].as_array().unwrap();
    assert_eq!(
        features.last().unwrap()["kind"]["panels"],
        serde_json::json!({"thickness": "2 mm", "clearance": "1 mm", "side": "front"})
    );
    let read = from_manifest_json(json.as_bytes()).unwrap();
    assert_eq!(read, doc);
    let odd = json.replacen("\"side\": \"front\"", "\"side\": \"middle\"", 1);
    assert_ne!(odd, json);
    assert!(from_manifest_json(odd.as_bytes()).is_err());
}

/// A hand-edited manifest whose flange ids are not sound is refused as an
/// invalid document (review 2026-10-29): two flanges with one id, an id
/// of 0, one above the highest (2³¹ − 1, so a face's number stays below
/// 2³²), and a next id not above every id.
#[test]
fn a_manifest_with_unsound_flange_ids_is_an_invalid_document() {
    use craft3d_doc::{BendDirection, Flange, FlangeFrom, FlangeOn, SheetMetal};
    let wall = |line: u64, id: u32| Flange {
        on: FlangeOn::Base(EntityId(line)),
        length: Expr::new("20 mm"),
        angle: Expr::new("90 deg"),
        direction: BendDirection::Up,
        radius: None,
        k_factor: None,
        from: FlangeFrom::Tangent,
        inset_start: None,
        inset_end: None,
        outline: None,
        id,
    };
    let mut doc = small();
    doc.add_feature(
        Some("Tray"),
        FeatureKind::SheetMetal(SheetMetal {
            sketch: FeatureId(1),
            thickness: Expr::new("1 mm"),
            radius: Expr::new("1 mm"),
            k_factor: Expr::new("0.5"),
            flanges: vec![wall(5, 7), wall(6, 3)],
            relief: None,
            cutouts: Vec::new(),
            corner: None,
            corners: Vec::new(),
            next_flange_id: 9,
            bend_relief: None,
            jogs: Vec::new(),
            formed_louvres: Vec::new(),
            curved_flanges: Vec::new(),
            max_strain: None,
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    let part = value["document"]["features"]
        .as_array()
        .unwrap()
        .iter()
        .position(|f| f["kind"]["type"] == "sheetMetal")
        .unwrap();
    let edited = |change: &dyn Fn(&mut serde_json::Value)| {
        let mut v = value.clone();
        change(&mut v["document"]["features"][part]["kind"]);
        from_manifest_json(v.to_string().as_bytes())
    };
    type Change<'a> = &'a dyn Fn(&mut serde_json::Value);
    let cases: [(&str, Change); 4] = [
        ("one id twice", &|k| {
            k["flanges"][1]["id"] = serde_json::json!(7)
        }),
        ("id 0", &|k| k["flanges"][0]["id"] = serde_json::json!(0)),
        ("id 2^31", &|k| {
            k["flanges"][0]["id"] = serde_json::json!(1u64 << 31);
            k["next_flange_id"] = serde_json::json!((1u64 << 31) + 1);
        }),
        ("next not above", &|k| {
            k["next_flange_id"] = serde_json::json!(5)
        }),
    ];
    for (what, change) in cases {
        match edited(change) {
            Err(FormatError::InvalidDocument(_)) => {}
            other => panic!("{what}: {other:?}"),
        }
    }
}

/// A sheet-metal part's jogs (format 64): written with their line,
/// offset, angle, direction, own radius and K-factor (only when set) and
/// id, read back the same; a jog's ids that are a flange's, or not below
/// the next id, are an invalid document.
#[test]
fn sheet_metal_jogs_are_written_like_this_and_round_trip() {
    use craft3d_doc::{BendDirection, Flange, FlangeFrom, FlangeOn, Jog, SheetMetal};
    let wall = Flange {
        on: FlangeOn::Base(EntityId(5)),
        length: Expr::new("20 mm"),
        angle: Expr::new("90 deg"),
        direction: BendDirection::Up,
        radius: None,
        k_factor: None,
        from: FlangeFrom::Tangent,
        inset_start: None,
        inset_end: None,
        outline: None,
        id: 1,
    };
    let mut doc = small();
    doc.add_feature(
        Some("Plate"),
        FeatureKind::SheetMetal(SheetMetal {
            sketch: FeatureId(1),
            thickness: Expr::new("1 mm"),
            radius: Expr::new("1 mm"),
            k_factor: Expr::new("0.5"),
            flanges: vec![wall],
            relief: None,
            cutouts: Vec::new(),
            corner: None,
            corners: Vec::new(),
            next_flange_id: 6,
            bend_relief: None,
            formed_louvres: Vec::new(),
            curved_flanges: Vec::new(),
            max_strain: None,
            jogs: vec![
                Jog {
                    line: EntityId(9),
                    offset: Expr::new("8 mm"),
                    angle: Expr::new("60 deg"),
                    direction: BendDirection::Down,
                    radius: Some(Expr::new("2 mm")),
                    k_factor: None,
                    id: 2,
                },
                Jog {
                    line: EntityId(10),
                    offset: Expr::new("width / 4"),
                    angle: Expr::new("90 deg"),
                    direction: BendDirection::Up,
                    radius: None,
                    k_factor: Some(Expr::new("0.4")),
                    id: 4,
                },
            ],
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    let part = value["document"]["features"]
        .as_array()
        .unwrap()
        .iter()
        .position(|f| f["kind"]["type"] == "sheetMetal")
        .unwrap();
    let kind = &value["document"]["features"][part]["kind"];
    assert_eq!(
        kind["jogs"],
        serde_json::json!([
            {"line": 9, "offset": "8 mm", "angle": "60 deg", "direction": "down", "radius": "2 mm", "id": 2},
            {"line": 10, "offset": "width / 4", "angle": "90 deg", "direction": "up", "k_factor": "0.4", "id": 4}
        ])
    );
    // The next id is past the jogs' ids, not the flanges': written.
    assert_eq!(kind["next_flange_id"], 6);
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    let edited = |change: &dyn Fn(&mut serde_json::Value)| {
        let mut v = value.clone();
        change(&mut v["document"]["features"][part]["kind"]);
        from_manifest_json(v.to_string().as_bytes())
    };
    type Change<'a> = &'a dyn Fn(&mut serde_json::Value);
    let cases: [(&str, Change); 4] = [
        ("a flange's id", &|k| {
            k["jogs"][0]["id"] = serde_json::json!(1)
        }),
        ("overlapping ids", &|k| {
            k["jogs"][1]["id"] = serde_json::json!(3)
        }),
        ("not below the next", &|k| {
            k["jogs"][1]["id"] = serde_json::json!(5)
        }),
        ("an unknown field", &|k| {
            k["jogs"][0]["spin"] = serde_json::json!(1)
        }),
    ];
    for (what, change) in cases {
        assert!(edited(change).is_err(), "{what} was read");
    }
}

/// A network surface with an edge held in curvature (G2) and one held
/// tangent: written with its kind and weight, read back the same
/// (AGENTS.md §8).
#[test]
fn a_network_held_in_curvature_round_trips() {
    use craft3d_doc::{EdgeHold, NetworkEdges, PersistentName, Rail, SurfaceNetwork};
    let mut doc = small();
    let face: PersistentName = "F1:face(2)".parse().unwrap();
    let edge = |k: u32| -> PersistentName { format!("F1:edge({k})").parse().unwrap() };
    doc.add_feature(
        Some("Skin"),
        FeatureKind::SurfaceNetwork(SurfaceNetwork {
            u: vec![Rail::Edges(vec![edge(0)]), Rail::Edges(vec![edge(2)])],
            v: vec![Rail::Edges(vec![edge(1)]), Rail::Edges(vec![edge(3)])],
            edges: NetworkEdges {
                u_first: EdgeHold::Curvature {
                    face: face.clone(),
                    weight: Expr::new("1.5"),
                },
                v_last: EdgeHold::Tangent {
                    face,
                    weight: Expr::new("1"),
                },
                ..NetworkEdges::default()
            },
            across_degree: None,
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    let features = value["document"]["features"].as_array().unwrap();
    let kind = &features[features.len() - 1]["kind"];
    assert_eq!(kind["type"], "surfaceNetwork");
    assert_eq!(kind["edges"]["uFirst"]["kind"], "curvature");
    assert_eq!(kind["edges"]["uFirst"]["weight"], "1.5");
    assert_eq!(kind["edges"]["vLast"]["kind"], "tangent");
    assert!(kind["edges"].get("uLast").is_none(), "{kind}");
    // The default degree across is not written.
    assert!(kind.get("across_degree").is_none(), "{kind}");
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // Quintic across (format 62): written and read back.
    let last = doc.features.len() - 1;
    if let Some(FeatureKind::SurfaceNetwork(sheet)) =
        doc.features.get_mut(last).map(|f| &mut f.kind)
    {
        sheet.across_degree = Some(5);
    }
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    let features = value["document"]["features"].as_array().unwrap();
    assert_eq!(features[features.len() - 1]["kind"]["across_degree"], 5);
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
}

/// A sheet-metal part's formed louvres (format 64): written with their
/// line, width, height, ends, direction and id, read back the same; an id
/// that is a flange's, or not below the next id, is an invalid document,
/// and so is an unknown field.
#[test]
fn sheet_metal_formed_louvres_are_written_like_this_and_round_trip() {
    use craft3d_doc::{BendDirection, FormedLouvre, HoodEnds, SheetMetal};
    let mut doc = small();
    doc.add_feature(
        Some("Plate"),
        FeatureKind::SheetMetal(SheetMetal {
            sketch: FeatureId(1),
            thickness: Expr::new("1 mm"),
            radius: Expr::new("1 mm"),
            k_factor: Expr::new("0.5"),
            flanges: Vec::new(),
            relief: None,
            cutouts: Vec::new(),
            corner: None,
            corners: Vec::new(),
            next_flange_id: 4,
            bend_relief: None,
            jogs: Vec::new(),
            formed_louvres: vec![
                FormedLouvre {
                    line: EntityId(9),
                    width: Expr::new("8 mm"),
                    height: Expr::new("3 mm"),
                    ends: HoodEnds::Closed,
                    direction: BendDirection::Up,
                    id: 1,
                },
                FormedLouvre {
                    line: EntityId(10),
                    width: Expr::new("w"),
                    height: Expr::new("w / 3"),
                    ends: HoodEnds::Open,
                    direction: BendDirection::Down,
                    id: 3,
                },
            ],
            curved_flanges: Vec::new(),
            max_strain: None,
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    let part = value["document"]["features"]
        .as_array()
        .unwrap()
        .iter()
        .position(|f| f["kind"]["type"] == "sheetMetal")
        .unwrap();
    let kind = &value["document"]["features"][part]["kind"];
    assert_eq!(
        kind["formed_louvres"],
        serde_json::json!([
            {"line": 9, "width": "8 mm", "height": "3 mm", "ends": "closed", "direction": "up", "id": 1},
            {"line": 10, "width": "w", "height": "w / 3", "ends": "open", "direction": "down", "id": 3}
        ])
    );
    assert_eq!(kind["next_flange_id"], 4);
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    let edited = |change: &dyn Fn(&mut serde_json::Value)| {
        let mut v = value.clone();
        change(&mut v["document"]["features"][part]["kind"]);
        from_manifest_json(v.to_string().as_bytes())
    };
    type Change<'a> = &'a dyn Fn(&mut serde_json::Value);
    let cases: [(&str, Change); 4] = [
        ("twice one id", &|k| {
            k["formed_louvres"][1]["id"] = serde_json::json!(1)
        }),
        ("not below the next", &|k| {
            k["formed_louvres"][1]["id"] = serde_json::json!(4)
        }),
        ("an unknown end", &|k| {
            k["formed_louvres"][0]["ends"] = serde_json::json!("half")
        }),
        ("an unknown field", &|k| {
            k["formed_louvres"][0]["spin"] = serde_json::json!(1)
        }),
    ];
    for (what, change) in cases {
        assert!(edited(change).is_err(), "{what} was read");
    }
}

#[test]
fn sheet_metal_curved_flanges_are_written_like_this_and_round_trip() {
    use craft3d_doc::{BendDirection, CurvedFlange, FlangeFrom, SheetMetal};
    let mut doc = small();
    doc.add_feature(
        Some("Pan"),
        FeatureKind::SheetMetal(SheetMetal {
            sketch: FeatureId(1),
            thickness: Expr::new("1 mm"),
            radius: Expr::new("2 mm"),
            k_factor: Expr::new("0.4"),
            flanges: Vec::new(),
            relief: None,
            cutouts: Vec::new(),
            corner: None,
            corners: Vec::new(),
            next_flange_id: 3,
            bend_relief: None,
            jogs: Vec::new(),
            formed_louvres: Vec::new(),
            curved_flanges: vec![
                CurvedFlange {
                    edge: EntityId(3),
                    length: Expr::new("10 mm"),
                    angle: Expr::new("90 deg"),
                    direction: BendDirection::Up,
                    radius: None,
                    k_factor: None,
                    from: FlangeFrom::Tangent,
                    id: 1,
                },
                CurvedFlange {
                    edge: EntityId(7),
                    length: Expr::new("h"),
                    angle: Expr::new("60 deg"),
                    direction: BendDirection::Down,
                    radius: Some(Expr::new("3 mm")),
                    k_factor: Some(Expr::new("0.33")),
                    from: FlangeFrom::Mould,
                    id: 2,
                },
            ],
            max_strain: Some(Expr::new("0.08")),
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], FORMAT_VERSION);
    let part = value["document"]["features"]
        .as_array()
        .unwrap()
        .iter()
        .position(|f| f["kind"]["type"] == "sheetMetal")
        .unwrap();
    let kind = &value["document"]["features"][part]["kind"];
    assert_eq!(
        kind["curved_flanges"],
        serde_json::json!([
            {"edge": 3, "length": "10 mm", "angle": "90 deg", "direction": "up", "id": 1},
            {"edge": 7, "length": "h", "angle": "60 deg", "direction": "down", "radius": "3 mm", "k_factor": "0.33", "from": "mould", "id": 2}
        ])
    );
    assert_eq!(kind["max_strain"], "0.08");
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    let edited = |change: &dyn Fn(&mut serde_json::Value)| {
        let mut v = value.clone();
        change(&mut v["document"]["features"][part]["kind"]);
        from_manifest_json(v.to_string().as_bytes())
    };
    type Change<'a> = &'a dyn Fn(&mut serde_json::Value);
    let cases: [(&str, Change); 3] = [
        ("twice one id", &|k| {
            k["curved_flanges"][1]["id"] = serde_json::json!(1)
        }),
        ("not below the next", &|k| {
            k["curved_flanges"][1]["id"] = serde_json::json!(3)
        }),
        ("an unknown field", &|k| {
            k["curved_flanges"][0]["spin"] = serde_json::json!(1)
        }),
    ];
    for (what, change) in cases {
        assert!(edited(change).is_err(), "{what} was read");
    }
}

/// Version 72: a sheet through a grid of points, its points given or read
/// from a table, `spacing` written only when not `greville`; read back the
/// same, and a form no build knows refused.
#[test]
fn a_grid_surface_is_written_like_this_and_round_trips() {
    use craft3d_doc::{GridPoints, GridSpacing, SurfaceGrid};
    assert_eq!(FORMAT_VERSION, 79);
    let e = |s: &str| Expr::new(s);
    let mut doc = small();
    doc.add_feature(
        Some("Given"),
        FeatureKind::SurfaceGrid(SurfaceGrid {
            points: GridPoints::Given {
                rows: vec![
                    vec![[e("0"), e("0"), e("1 mm")], [e("10 mm"), e("0"), e("2 mm")]],
                    vec![
                        [e("0"), e("10 mm"), e("h")],
                        [e("10 mm"), e("10 mm"), e("3 mm")],
                    ],
                ],
            },
            spacing: GridSpacing::Chord,
        }),
    )
    .unwrap();
    doc.add_feature(
        Some("Read"),
        FeatureKind::SurfaceGrid(SurfaceGrid {
            points: GridPoints::Table {
                table: "heights".into(),
                origin: [e("0"), e("0"), e("5 mm")],
                step: [e("5 mm"), e("-5 mm")],
                factor: e("scale"),
            },
            spacing: GridSpacing::Even,
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], 79);
    let features = value["document"]["features"].as_array().unwrap();
    let n = features.len();
    assert_eq!(
        features[n - 2]["kind"],
        serde_json::json!({"type": "surfaceGrid", "points": {"from": "given", "rows": [
            [["0", "0", "1 mm"], ["10 mm", "0", "2 mm"]],
            [["0", "10 mm", "h"], ["10 mm", "10 mm", "3 mm"]]
        ]}, "spacing": "chord"})
    );
    assert_eq!(
        features[n - 1]["kind"],
        serde_json::json!({"type": "surfaceGrid", "points": {"from": "table", "table": "heights",
            "origin": ["0", "0", "5 mm"], "step": ["5 mm", "-5 mm"], "factor": "scale"}, "spacing": "even"})
    );
    // The spacing is always written: a file without it is refused, never
    // read with a default.
    let mut bare = value.clone();
    let kind = &mut bare["document"]["features"][n - 1]["kind"];
    assert!(kind.as_object_mut().unwrap().remove("spacing").is_some());
    assert!(from_manifest_json(bare.to_string().as_bytes()).is_err());
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // A form of points no build knows is refused, not read.
    let odd = json.replace(r#""from": "table""#, r#""from": "image""#);
    assert_ne!(odd, json);
    assert!(from_manifest_json(odd.as_bytes()).is_err());
}

/// A tip (version 73): its end face by name, and `length`, `at` and
/// `fullness` each written only when given (absent: chosen at every
/// regeneration); a face of a tip named with the role `tip` after the
/// side it continues; read back the same, and a field no build knows
/// refused.
#[test]
fn a_tip_is_written_like_this_and_round_trips() {
    use craft3d_doc::{NameRole, PersistentName, Tip, TipAt};
    assert_eq!(FORMAT_VERSION, 79);
    let e = |s: &str| Expr::new(s);
    let end: PersistentName = "F1:face(1)".parse().unwrap();
    let mut doc = small();
    doc.add_feature(
        Some("Chosen"),
        FeatureKind::Tip(Tip {
            face: end.clone(),
            length: None,
            at: None,
            fullness: None,
        }),
    )
    .unwrap();
    let side = PersistentName::tip(FeatureId(2), "F1:face(2)".parse().unwrap());
    assert_eq!(side.role, NameRole::Tip);
    assert_eq!(side.to_string(), "F2:tip(0)/F1:face(2)");
    assert_eq!(side.to_string().parse::<PersistentName>().unwrap(), side);
    doc.add_feature(
        Some("Given"),
        FeatureKind::Tip(Tip {
            face: side.clone(),
            length: Some(e("width / 4")),
            at: Some(TipAt::Face([e("1 mm"), e("-2 mm")])),
            fullness: Some(e("0.5")),
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], 79);
    let features = value["document"]["features"].as_array().unwrap();
    let n = features.len();
    assert_eq!(
        features[n - 2]["kind"],
        serde_json::json!({"type": "tip", "face": {"feature": 1, "role": "face", "sources": [1]}})
    );
    assert_eq!(
        features[n - 1]["kind"],
        serde_json::json!({"type": "tip",
            "face": {"feature": 2, "role": "tip", "sources": [0],
                     "of": {"feature": 1, "role": "face", "sources": [2]}},
            "length": "width / 4", "at": ["1 mm", "-2 mm"], "fullness": "0.5"})
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // A field no build knows is refused, as on every kind.
    let odd = json.replacen(
        r#""fullness": "0.5""#,
        r#""fullness": "0.5", "shape": "pointed""#,
        1,
    );
    assert_ne!(odd, json);
    assert!(from_manifest_json(odd.as_bytes()).is_err());
}

/// A tip's place as a point in the model (version 74): `at` of three
/// expressions, kept in the form it was given and read back the same; a
/// version-73 file's two expressions read as they always did; an `at` of
/// one or four expressions is refused, not read.
#[test]
fn a_tip_at_a_point_in_the_model_is_written_like_this_and_round_trips() {
    use craft3d_doc::{PersistentName, Tip, TipAt};
    assert_eq!(FORMAT_VERSION, 79);
    let e = |s: &str| Expr::new(s);
    let end: PersistentName = "F1:face(1)".parse().unwrap();
    let mut doc = small();
    doc.add_feature(
        Some("Pointed at"),
        FeatureKind::Tip(Tip {
            face: end,
            length: Some(e("2 mm")),
            at: Some(TipAt::Point([e("width / 2"), e("0 mm"), e("3 mm")])),
            fullness: None,
        }),
    )
    .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], 79);
    let features = value["document"]["features"].as_array().unwrap();
    assert_eq!(
        features[features.len() - 1]["kind"],
        serde_json::json!({"type": "tip", "face": {"feature": 1, "role": "face", "sources": [1]},
            "length": "2 mm", "at": ["width / 2", "0 mm", "3 mm"]})
    );
    let read = from_manifest_json(json.as_bytes()).unwrap();
    assert_eq!(read, doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // The same file with another `at` and version.
    let with = |at: serde_json::Value, version: u32| {
        let mut edited = value.clone();
        let last = edited["document"]["features"].as_array().unwrap().len() - 1;
        edited["document"]["features"][last]["kind"]["at"] = at;
        edited["format_version"] = version.into();
        serde_json::to_string(&edited).unwrap()
    };
    // Two expressions are the end face's own axes, in a file of either
    // version.
    for version in [73, 74] {
        let text = with(serde_json::json!(["1 mm", "2 mm"]), version);
        let read = from_manifest_json(text.as_bytes()).unwrap();
        let Some(FeatureKind::Tip(tip)) = read.features.last().map(|f| &f.kind) else {
            panic!("no tip");
        };
        assert_eq!(tip.at, Some(TipAt::Face([e("1 mm"), e("2 mm")])));
    }
    // Neither one expression nor four is a place.
    for odd in [
        serde_json::json!(["1 mm"]),
        serde_json::json!(["1 mm", "2 mm", "3 mm", "4 mm"]),
        serde_json::json!("1 mm"),
    ] {
        let text = with(odd.clone(), 74);
        assert!(from_manifest_json(text.as_bytes()).is_err(), "{odd}");
    }
}

/// Version 75: the notes pinned to the model, each as it was put there
/// (what it is pinned to by feature and name, the point, how it came in
/// (the person, an agent by name, or unknown) and when, who last changed
/// its text, and for one done who closed it and the reply), with the id
/// the next one gets, round trip; a document without any writes none; a
/// field a note does not have is refused; a version-74 file has none.
#[test]
fn notes_are_written_like_this_and_round_trip() {
    use craft3d_doc::{NoteAuthor, NoteKind, NoteOn, PersistentName};
    let agent = || NoteAuthor::Agent("Claude Code".to_string());
    assert_eq!(FORMAT_VERSION, 79);
    assert!(!to_manifest_json(&small()).unwrap().contains("\"notes\""));
    let mut doc = small();
    let block = doc.features[0].id;
    let on = |kind: NoteKind, name: Option<&str>| NoteOn {
        kind,
        feature: block,
        name: name.map(|n| n.parse::<PersistentName>().unwrap()),
    };
    let top = doc
        .add_note(
            "2 mm thicker here",
            Some(on(NoteKind::Face, Some("F1:face(1)"))),
            [20.0, 10.0, 10.0],
            NoteAuthor::Person,
            1_763_380_000_000,
        )
        .unwrap();
    let edge = doc
        .add_note(
            "Is this edge meant to stay sharp?",
            Some(on(NoteKind::Edge, Some("F1:edge(3)"))),
            [0.0, 20.0, 10.0],
            agent(),
            1_763_380_000_500,
        )
        .unwrap();
    let corner = doc
        .add_note(
            "this corner",
            Some(on(NoteKind::Vertex, Some("F1:vertex(0)"))),
            [0.0, 0.0, 0.0],
            NoteAuthor::Unknown,
            0,
        )
        .unwrap();
    doc.add_note(
        "the whole plate in aluminium",
        Some(on(NoteKind::Body, None)),
        [40.0, 10.0, 5.0],
        NoteAuthor::Unknown,
        1,
    )
    .unwrap();
    doc.edit_note_text(top, "2 mm thicker here, please", agent(), 1_763_380_000_900)
        .unwrap();
    doc.resolve_note(
        top,
        true,
        agent(),
        Some("Done: 12 mm now."),
        1_763_380_001_000,
    )
    .unwrap();
    doc.remove_notes(&[corner]).unwrap();
    doc.validate().unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], 79);
    let notes = &value["document"]["notes"];
    assert_eq!(notes["next"], 5);
    assert_eq!(
        notes["items"][0],
        serde_json::json!({"id": top, "text": "2 mm thicker here, please",
            "on": {"kind": "face", "feature": 1,
                   "name": {"feature": 1, "role": "face", "sources": [1]}},
            "point": [20.0, 10.0, 10.0], "by": "person", "timeMs": 1_763_380_000_000_u64,
            "edited": {"by": {"agent": "Claude Code"}, "timeMs": 1_763_380_000_900_u64},
            "done": {"by": {"agent": "Claude Code"}, "timeMs": 1_763_380_001_000_u64,
                     "reply": "Done: 12 mm now."}})
    );
    assert_eq!(notes["items"][1]["id"], edge);
    assert_eq!(
        notes["items"][1]["by"],
        serde_json::json!({"agent": "Claude Code"})
    );
    assert_eq!(notes["items"][2]["by"], "unknown");
    assert_eq!(notes["items"][1]["on"]["kind"], "edge");
    assert!(notes["items"][1].get("done").is_none(), "open");
    assert_eq!(
        notes["items"][2]["on"],
        serde_json::json!({"kind": "body", "feature": 1})
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // Every note gone, the next id stays: no later note takes an old one.
    let mut emptied = doc.clone();
    let ids: Vec<u64> = emptied.notes.items.iter().map(|n| n.id).collect();
    emptied.remove_notes(&ids).unwrap();
    let back = from_bytes(&to_bytes(&emptied).unwrap()).unwrap();
    assert_eq!(back, emptied);
    assert_eq!(back.notes.next_id, 5);
    // A field no build knows is refused; so is a note that breaks the
    // rules (a text with a control character).
    let odd = json.replacen(r#""text": "2 mm"#, r#""colour": "red", "text": "2 mm"#, 1);
    assert_ne!(odd, json);
    assert!(from_manifest_json(odd.as_bytes()).is_err());
    let bad = json.replacen("2 mm thicker here", "2 mm\\u0007 thicker", 1);
    // Every note says how it came in.
    let anonymous = json.replacen(r#""by": "unknown","#, "", 1);
    assert_ne!(anonymous, json);
    assert!(from_manifest_json(anonymous.as_bytes()).is_err());
    assert_ne!(bad, json);
    assert!(from_manifest_json(bad.as_bytes()).is_err());
    // A version-74 file has no notes; it reads as it is.
    let older = edited(&version_field(), "\"format_version\": 74");
    let read = from_manifest_json(older.as_bytes()).unwrap();
    assert_eq!(read, as_before_79(small()));
    assert!(read.notes.is_empty());
}

/// A reply given to a note after it was closed, and an agent that gave no
/// name (the developer, 2026-11-17): written with the note as `later`
/// (kept when it is opened again, review-pins 2b), the agent as
/// `{"agent": ""}`, read back as they were; a note without them is
/// written as before.
#[test]
fn a_reply_after_the_closing_and_an_unnamed_agent_round_trip() {
    use craft3d_doc::NoteAuthor;
    let mut doc = small();
    let id = doc
        .add_note(
            "thicker?",
            None,
            [0.0, 0.0, 0.0],
            NoteAuthor::Agent(String::new()),
            1,
        )
        .unwrap();
    doc.resolve_note(id, true, NoteAuthor::Person, None, 2)
        .unwrap();
    doc.reply_to_note(
        id,
        NoteAuthor::Agent("Claude Code".to_string()),
        "Made it 7 mm.",
        3,
    )
    .unwrap();
    doc.validate().unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    let note = &value["document"]["notes"]["items"][0];
    assert_eq!(note["by"], serde_json::json!({"agent": ""}));
    assert_eq!(
        note["done"],
        serde_json::json!({"by": "person", "timeMs": 2})
    );
    assert_eq!(
        note["later"],
        serde_json::json!([{"by": {"agent": "Claude Code"}, "timeMs": 3, "text": "Made it 7 mm."}])
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    // Opened again: the reply stays, and is written so.
    doc.resolve_note(id, false, NoteAuthor::Person, None, 4)
        .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let back = from_manifest_json(json.as_bytes()).unwrap();
    assert_eq!(back, doc);
    assert_eq!(back.note(id).unwrap().later.len(), 1);
    assert!(back.note(id).unwrap().done.is_none());
}

/// A reply on a note that was never closed (`note.reply`, 2026-11-18)
/// needs no new format: format 77 keeps a note's replies on the note,
/// whatever its state, so the file is a version-77 file as main's build of
/// fd13129d writes and reads it (this crate's reader of notes is that
/// build's, not changed since; the version written is today's, 79 since
/// the default cap of 2026-12-01, which changes nothing of a note):
/// written as `later`
/// beside no `done`, read back as it was, through the manifest and through
/// the whole file.
#[test]
fn a_reply_on_a_note_never_closed_is_a_format_77_file() {
    use craft3d_doc::{NoteAuthor, Turn};
    let mut doc = small();
    let id = doc
        .add_note("2 mm thicker here", None, [0.0; 3], NoteAuthor::Person, 1)
        .unwrap();
    doc.reply_to_note(
        id,
        NoteAuthor::Agent("Claude Code".to_string()),
        "From 5 mm to 7 mm?",
        2,
    )
    .unwrap();
    assert!(doc.note(id).unwrap().done.is_none(), "never closed");
    assert_eq!(doc.note(id).unwrap().waiting(), Some(Turn::Person));
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], 79, "no new format for it");
    let note = &value["document"]["notes"]["items"][0];
    assert!(note.get("done").is_none(), "{note}");
    assert_eq!(
        note["later"],
        serde_json::json!([{"by": {"agent": "Claude Code"}, "timeMs": 2, "text": "From 5 mm to 7 mm?"}])
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    // The same file as fd13129d's build would be handed it, written by
    // hand: read, and the note waits for the person.
    let by_hand = json.replacen(
        "\"text\": \"From 5 mm to 7 mm?\"",
        "\"text\": \"From 5 mm to 7 mm, or 2 mm more where it is thinnest?\"",
        1,
    );
    assert_ne!(by_hand, json);
    let read = from_manifest_json(by_hand.as_bytes()).unwrap();
    let note = read.note(id).unwrap();
    assert!(note.done.is_none());
    assert_eq!(note.later.len(), 1);
    assert_eq!(note.waiting(), Some(Turn::Person));
    read.validate().unwrap();
    // The whole file, as saved.
    let bytes = to_bytes(&doc).unwrap();
    assert_eq!(from_bytes(&bytes).unwrap(), doc);
}

/// Within format 75 the replies after the closing came later (the
/// developer's preview build of b39e4345 writes 75 without them; the
/// workshop's builds of 2026-11-17 wrote them under the closing): the
/// frozen 75 file, written before them, reads here; a file with them
/// under the closing reads here, with them on the note; a note without
/// replies is written as before, so the preview build reads it; only a
/// note with them needs this build (the preview build refuses a field it
/// does not know, as every manifest struct does).
#[test]
fn replies_after_the_closing_keep_format_75_readable_both_ways() {
    use craft3d_doc::NoteAuthor;
    /// A note as the preview build reads it (its own fields; the rest as
    /// they come).
    #[derive(serde::Deserialize)]
    #[serde(rename_all = "camelCase", deny_unknown_fields)]
    #[allow(dead_code)]
    struct NoteBefore {
        id: u64,
        text: String,
        #[serde(default)]
        on: Option<serde_json::Value>,
        point: [f64; 3],
        by: serde_json::Value,
        #[serde(default)]
        time_ms: u64,
        #[serde(default)]
        edited: Option<serde_json::Value>,
        #[serde(default)]
        done: Option<ClosingBefore>,
    }
    /// A closing as the preview build reads it.
    #[derive(serde::Deserialize)]
    #[serde(rename_all = "camelCase", deny_unknown_fields)]
    #[allow(dead_code)]
    struct ClosingBefore {
        by: serde_json::Value,
        #[serde(default)]
        time_ms: u64,
        #[serde(default)]
        reply: Option<String>,
    }
    let before = std::fs::read(
        std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("tests/fixtures/versions/v75.3dcraft"),
    )
    .unwrap();
    let read = from_bytes(&before).unwrap();
    assert!(!read.notes.items.is_empty());
    assert!(read.notes.items.iter().all(|n| n.later.is_empty()));
    let mut doc = small();
    let id = doc
        .add_note("x", None, [0.0; 3], NoteAuthor::Person, 1)
        .unwrap();
    doc.resolve_note(id, true, NoteAuthor::Person, Some("ok"), 2)
        .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    assert!(!json.contains("later"), "{json}");
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    let note = value["document"]["notes"]["items"][0].clone();
    assert!(serde_json::from_value::<NoteBefore>(note).is_ok());
    // Under the closing, as the builds of 2026-11-17 wrote it at 76 (and
    // 75): read with the replies on the note (`v76_to_v77`); from 77 on
    // that shape is no file's, and refused.
    let under = json.replacen(
        "\"reply\": \"ok\"",
        "\"reply\": \"ok\", \"later\": [{\"by\": \"person\", \"timeMs\": 3, \"text\": \"and more\"}]",
        1,
    );
    assert_ne!(under, json);
    assert!(from_manifest_json(under.as_bytes()).is_err());
    for version in ["75", "76"] {
        let old = under.replacen(
            "\"format_version\": 79",
            &format!("\"format_version\": {version}"),
            1,
        );
        assert_ne!(old, under);
        let old = from_manifest_json(old.as_bytes()).unwrap();
        assert_eq!(old.note(id).unwrap().later.len(), 1, "{version}");
        assert_eq!(old.note(id).unwrap().later[0].text, "and more");
    }
    doc.reply_to_note(id, NoteAuthor::Agent("Claude Code".into()), "and more", 3)
        .unwrap();
    let json = to_manifest_json(&doc).unwrap();
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    let note = value["document"]["notes"]["items"][0].clone();
    assert!(serde_json::from_value::<NoteBefore>(note).is_err());
}

/// A document whose notes are at their cap in the costliest way still
/// saves (review-pins 2b: notes the commands took made a document that
/// could not be saved): 1000 notes, each closed with a reply and 20
/// replies after, every text all quotes (each written as two bytes), up to
/// `MAX_NOTES_BYTES`. Its manifest stays under 10 MiB of the 64 MiB.
#[test]
fn notes_at_their_cap_always_save() {
    use craft3d_doc::{MAX_NOTE_REPLIES, MAX_NOTES, MAX_NOTES_BYTES, NoteAuthor};
    let mut doc = small();
    let per_note = MAX_NOTES_BYTES / MAX_NOTES;
    let each = per_note / (MAX_NOTE_REPLIES + 2);
    let text = "\"".repeat(each);
    // One note made by the document's own calls, then as many as a
    // document holds like it (each call measures all the notes).
    let id = doc
        .add_note(&text, None, [1.0, 2.0, 3.0], NoteAuthor::Person, 1)
        .unwrap();
    doc.resolve_note(id, true, NoteAuthor::Person, Some(&text), 1)
        .unwrap();
    for _ in 0..MAX_NOTE_REPLIES {
        doc.reply_to_note(id, NoteAuthor::Person, &text, 2).unwrap();
    }
    let first = doc.note(id).unwrap().clone();
    for k in 1..MAX_NOTES as u64 {
        let mut copy = first.clone();
        copy.id = id + k;
        doc.notes.items.push(copy);
    }
    doc.notes.next_id = id + MAX_NOTES as u64;
    doc.validate().unwrap();
    assert!(doc.notes.bytes() <= MAX_NOTES_BYTES);
    let json = to_manifest_json(&doc).unwrap();
    println!(
        "notes at {} bytes of text: a manifest of {} bytes",
        doc.notes.bytes(),
        json.len()
    );
    assert!(json.len() < 10 * 1024 * 1024, "{}", json.len());
    let bytes = to_bytes(&doc).unwrap();
    assert_eq!(from_bytes(&bytes).unwrap(), doc);
    let started = std::time::Instant::now();
    let copy = doc.clone();
    println!(
        "one copy of it, as an undo step keeps one: {:?}",
        started.elapsed()
    );
    drop(copy);
}

/// A plane cut (version 78): its target, its planes each with its id, how
/// it is given, its offset and its side (every field always written), the
/// next free id, and `keep` only when set; the face a plane leaves named
/// with the role `cut` by the plane's id; read back the same, and a field
/// no build knows refused.
#[test]
fn a_plane_cut_is_written_like_this_and_round_trips() {
    use craft3d_doc::{
        CutPlane, CutPlaneBy, CutSide, NameRole, PersistentName, PlaneCut, PlaneRef, WorldPlane,
    };
    assert_eq!(FORMAT_VERSION, 79);
    let e = |s: &str| Expr::new(s);
    let top: PersistentName = "F1:face(1)".parse().unwrap();
    let mut doc = small();
    let cut = PlaneCut::new(
        FeatureId(1),
        vec![
            CutPlane {
                id: 0,
                by: CutPlaneBy::PointNormal {
                    point: [e("0 mm"), e("0 mm"), e("eaves")],
                    normal: [e("0"), e("-8"), e("15")],
                },
                offset: e("0"),
                side: CutSide::Below,
            },
            CutPlane {
                id: 5,
                by: CutPlaneBy::Plane {
                    plane: PlaneRef::Face { face: top.clone() },
                },
                offset: e("-2 mm"),
                side: CutSide::Below,
            },
            CutPlane {
                id: 0,
                by: CutPlaneBy::Plane {
                    plane: PlaneRef::World {
                        plane: WorldPlane::Xy,
                    },
                },
                offset: e("1 mm"),
                side: CutSide::Above,
            },
        ],
        false,
    )
    .unwrap();
    assert_eq!(cut.next_plane, 8);
    let id = doc
        .add_feature(Some("Roof"), FeatureKind::PlaneCut(cut.clone()))
        .unwrap();
    doc.validate().unwrap();
    // A face a plane leaves, by the plane's id: referred to by a later
    // cut, which keeps its target.
    let cut_face = PersistentName::new(id, NameRole::Cut, vec![5]);
    assert_eq!(cut_face.to_string(), format!("{id}:cut(5)"));
    assert_eq!(
        cut_face.to_string().parse::<PersistentName>().unwrap(),
        cut_face
    );
    assert!(cut_face.is_face());
    cut_face.check().unwrap();
    doc.add_feature(
        Some("Again"),
        FeatureKind::PlaneCut(
            PlaneCut::new(
                id,
                vec![CutPlane {
                    id: 0,
                    by: CutPlaneBy::Plane {
                        plane: PlaneRef::Face {
                            face: cut_face.clone(),
                        },
                    },
                    offset: e("-1 mm"),
                    side: CutSide::Below,
                }],
                true,
            )
            .unwrap(),
        ),
    )
    .unwrap();
    doc.validate().unwrap();
    let json = to_manifest_json(&doc).unwrap();
    let value: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(value["format_version"], 79);
    let features = value["document"]["features"].as_array().unwrap();
    let n = features.len();
    assert_eq!(
        features[n - 2]["kind"],
        serde_json::json!({"type": "planeCut", "target": 1, "next_plane": 8, "planes": [
            {"id": 6, "by": {"type": "pointNormal", "point": ["0 mm", "0 mm", "eaves"],
                             "normal": ["0", "-8", "15"]},
             "offset": "0", "side": "below"},
            {"id": 5, "by": {"type": "plane", "plane": {"type": "face",
                             "face": {"feature": 1, "role": "face", "sources": [1]}}},
             "offset": "-2 mm", "side": "below"},
            {"id": 7, "by": {"type": "plane", "plane": {"type": "world", "plane": "xy"}},
             "offset": "1 mm", "side": "above"},
        ]})
    );
    assert_eq!(
        features[n - 1]["kind"],
        serde_json::json!({"type": "planeCut", "target": id.0, "next_plane": 2, "keep": true,
            "planes": [
            {"id": 1, "by": {"type": "plane", "plane": {"type": "face",
                             "face": {"feature": id.0, "role": "cut", "sources": [5]}}},
             "offset": "-1 mm", "side": "below"},
        ]})
    );
    assert_eq!(from_manifest_json(json.as_bytes()).unwrap(), doc);
    assert_eq!(from_bytes(&to_bytes(&doc).unwrap()).unwrap(), doc);
    // A field no build knows is refused, on the feature and on a plane.
    for (known, odd) in [
        (r#""next_plane": 8"#, r#""next_plane": 8, "snap": "1 mm""#),
        (r#""side": "above""#, r#""side": "above", "when": "1""#),
    ] {
        let changed = json.replacen(known, odd, 1);
        assert_ne!(changed, json, "{known}");
        assert!(from_manifest_json(changed.as_bytes()).is_err(), "{odd}");
    }
    // Ids that are not the planes' own are no document: an id twice, an
    // id not below the next free one, no planes.
    for (known, odd) in [
        (r#""id": 6"#, r#""id": 5"#),
        (r#""next_plane": 8"#, r#""next_plane": 7"#),
    ] {
        let changed = json.replacen(known, odd, 1);
        assert_ne!(changed, json, "{known}");
        assert!(from_manifest_json(changed.as_bytes()).is_err(), "{odd}");
    }
    let mut empty = value.clone();
    empty["document"]["features"][n - 1]["kind"]["planes"] = serde_json::json!([]);
    let text = serde_json::to_string(&empty).unwrap();
    assert!(from_manifest_json(text.as_bytes()).is_err());
    // An older file has no such feature and reads as it was: the step
    // from 77 changes nothing, the one from 78 writes in the cap it had.
    let older = json.replacen("\"format_version\": 79", "\"format_version\": 77", 1);
    assert_ne!(older, json);
    assert_eq!(
        from_manifest_json(older.as_bytes()).unwrap(),
        as_before_79(doc)
    );
}
