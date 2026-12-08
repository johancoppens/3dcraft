//! Every body the published examples, the showcase, the format's fixtures
//! and the benchmark's scripts regenerate to, measured as 3DCraft measures
//! it (`mass_bound`) and as it was measured before the shared foot
//! (`measured_as_before`, 2026-12-07: docs/design/topology.md › *The
//! measure's foot*): the same bits, area, volume and both bounds, or the
//! same error, for every one. With what the measure's rule did (points
//! asked about beyond the reach, proven clear, searched for, placed) and
//! the time of each reading, printed per document. Written by the review
//! of the measure's foot (2026-12-07), which found 681 of 681 bodies the
//! same and one, a `feature.developable` panel, 27 times slower before the
//! proof that spares the search. Run with `--nocapture --test-threads 1`
//! for counts of its own.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing,
    clippy::too_many_lines
)]

use craft3d_engine::{Session, Workspace};
use craft3d_topo::{mass_bound, measured_as_before, shared_foot_counts};
use serde_json::{Value, json};
use std::path::{Path, PathBuf};
use std::time::Instant;

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn files(dir: &Path, suffix: &str, out: &mut Vec<PathBuf>) {
    let Ok(entries) = std::fs::read_dir(dir) else {
        return;
    };
    let mut entries: Vec<PathBuf> = entries.filter_map(|e| e.ok().map(|e| e.path())).collect();
    entries.sort();
    for path in entries {
        if path.is_dir() {
            files(&path, suffix, out);
        } else if path.to_string_lossy().ends_with(suffix) {
            out.push(path);
        }
    }
}

#[derive(Default)]
struct Totals {
    bodies: usize,
    differ: Vec<String>,
    counts: [u64; 4],
    now_ms: f64,
    then_ms: f64,
}

type Measured =
    Result<(craft3d_topo::MassProperties, craft3d_topo::MassBound), craft3d_topo::MassError>;

fn said(m: &Measured) -> String {
    match m {
        Ok((p, b)) => format!(
            "area {:e} volume {:e} (bounds {:.2e} {:.2e})",
            p.area, p.volume, b.area, b.volume
        ),
        Err(e) => format!("not measured ({e})"),
    }
}

fn census(name: &str, doc: &craft3d_doc::Document, totals: &mut Totals) {
    let regen = craft3d_regen::regenerate(doc);
    let (mut doc_now, mut doc_then, mut doc_bodies, mut doc_asked) = (0.0, 0.0, 0, 0_u64);
    for (i, (_, body)) in regen.bodies().enumerate() {
        craft3d_geom::forget_projections();
        let before = shared_foot_counts();
        let t = Instant::now();
        let now = mass_bound(body);
        let now_ms = t.elapsed().as_secs_f64() * 1e3;
        let after = shared_foot_counts();
        craft3d_geom::forget_projections();
        let t = Instant::now();
        let then = measured_as_before(|| mass_bound(body));
        let then_ms = t.elapsed().as_secs_f64() * 1e3;
        let counts: Vec<u64> = after
            .iter()
            .zip(before.iter())
            .map(|(a, b)| a.saturating_sub(*b))
            .collect();
        let same = match (&now, &then) {
            (Ok((a, ab)), Ok((b, bb))) => {
                a.area.to_bits() == b.area.to_bits()
                    && a.volume.to_bits() == b.volume.to_bits()
                    && ab.area.to_bits() == bb.area.to_bits()
                    && ab.volume.to_bits() == bb.volume.to_bits()
            }
            (Err(a), Err(b)) => a == b,
            _ => false,
        };
        totals.bodies += 1;
        doc_bodies += 1;
        for (total, count) in totals.counts.iter_mut().zip(&counts) {
            *total += count;
        }
        doc_asked += counts[0];
        totals.now_ms += now_ms;
        totals.then_ms += then_ms;
        doc_now += now_ms;
        doc_then += then_ms;
        if !same {
            totals.differ.push(format!("{name} #{i}"));
        }
        if !same || counts[0] > 0 {
            println!(
                "BODY {name} #{i} ({} faces): same {same}; asked {} proven {} searched {} placed {}; now {}; before {}; {now_ms:.0} ms against {then_ms:.0} ms",
                body.faces.len(),
                counts[0],
                counts[1],
                counts[2],
                counts[3],
                said(&now),
                said(&then)
            );
        }
    }
    println!(
        "DOC {name}: {doc_bodies} bodies, asked {doc_asked}; now {doc_now:.0} ms, before {doc_then:.0} ms"
    );
}

/// Every body measures to the bits it measured to before the shared foot
/// (no body of these is one the projection misreads), however much the
/// rule asks about.
#[test]
fn every_body_measures_to_the_same_bits_as_before_the_shared_foot() {
    let scratch = std::env::temp_dir().join(format!("measure-census-{}", std::process::id()));
    std::fs::create_dir_all(&scratch).unwrap();
    let mut totals = Totals::default();
    let mut documents = Vec::new();
    files(
        &root().join("docs/examples/published"),
        ".3dcraft",
        &mut documents,
    );
    files(&root().join("docs/showcase"), ".3dcraft", &mut documents);
    files(
        &root().join("crates/format/tests/fixtures"),
        ".3dcraft",
        &mut documents,
    );
    for path in &documents {
        match craft3d_format::load(path) {
            Ok(doc) => census(&path.display().to_string(), &doc, &mut totals),
            Err(e) => println!("SKIP {}: {e}", path.display()),
        }
    }
    let mut scripts = Vec::new();
    files(
        &root().join("crates/engine/tests/bench_models"),
        ".steps.json",
        &mut scripts,
    );
    for (n, path) in scripts.iter().enumerate() {
        let Ok(text) = std::fs::read_to_string(path) else {
            continue;
        };
        let Ok(steps) = serde_json::from_str::<Vec<(String, Value)>>(&text) else {
            println!("SKIP {}: not a list of steps", path.display());
            continue;
        };
        let mut s = Session::new(Workspace::unrestricted());
        s.execute("file.new", &json!({"units": "mm"})).unwrap();
        for (id, params) in &steps {
            let _ = s.execute(id, params);
        }
        let saved = scratch.join(format!("{n}.3dcraft"));
        if s.execute("file.save", &json!({"path": saved})).is_err() {
            println!("SKIP {}: not saved", path.display());
            continue;
        }
        match craft3d_format::load(&saved) {
            Ok(doc) => census(&path.display().to_string(), &doc, &mut totals),
            Err(e) => println!("SKIP {}: {e}", path.display()),
        }
    }
    let _ = std::fs::remove_dir_all(&scratch);
    let [asked, proven, searched, placed] = totals.counts;
    println!(
        "TOTAL {} bodies, {} not the same; asked {asked} proven {proven} searched {searched} placed {placed}; now {:.0} ms, before {:.0} ms",
        totals.bodies,
        totals.differ.len(),
        totals.now_ms,
        totals.then_ms
    );
    assert!(totals.bodies > 500, "only {} bodies", totals.bodies);
    assert!(
        totals.differ.is_empty(),
        "not the same bits: {:?}",
        totals.differ
    );
}
