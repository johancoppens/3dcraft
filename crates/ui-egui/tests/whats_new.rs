//! What's new (`shell/whats_new.rs`): after an update the start screen
//! shows a card *New in <version>* once, what changes an answer first;
//! Help › What's new shows the notes again, as that card on the start
//! screen and in a window over a document. The card is never in the way:
//! not on a first start, not for the same version or an older one, never
//! over a document, never in a presentation other than the whole window.
//! Drawn in real frames, read back from where the shell laid things out.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_engine::changelog::{Changelog, Seen, Version};
use craft3d_engine::{Session, Workspace};
use craft3d_ui_egui::Shell;
use craft3d_ui_egui::shell::WhatsNew;
use craft3d_ui_egui::shell::whats_new::{MENU_ITEM, NEW_TITLE, RESULTS_HINT, RESULTS_TITLE};
use craft3d_ui_egui::state::{Appearance, Presentation};
use egui::{Event, Pos2, Rect, vec2};
use serde_json::{Value, json};

const SAMPLE: &str = "\
## [Unreleased]

### Added

- **A thing not released yet.** It is on its way.

## [0.3.0] - 2026-12-20

### Results that changed

- **A measured volume could be wrong.** `document.measure` reported 10 mm³ *too little*; see [the guide](https://example.org/guide).
- **A clearance could be reported as proven for parts that overlap.** Such a pair is now an overlap.

### Added

- **A fillet takes one edge by its own name.** Give `\"edges\": [\"F3:between[…]\"]`.

### Changed

- **Files are format version 72.**

### Fixed

- **A shell was refused where four faces meet.** It builds now.

## [0.2.1] - 2026-12-05

### Fixed

- **Windows: no console window.** The launcher opens none.

## [0.2.0] - 2026-12-01

### Results that changed

- **A proven distance could be too high.** It can be lower now.

### Added

- **Embed.** The page drives the module.

### Known limitations

- The [known limitations of 0.1.0](https://example.org/v0.1.0) still hold.

## [0.1.0] - 2026-11-11

The first release.
";

fn v(text: &str) -> Version {
    Version::parse(text).unwrap()
}

fn sample() -> Changelog {
    Changelog::parse(SAMPLE).unwrap()
}

/// The sample's notes for someone who had `seen` and now runs 0.3.0.
fn notes(seen: Seen) -> WhatsNew {
    WhatsNew::for_start(&sample(), v("0.3.0"), seen).unwrap()
}

/// The repository's changelog as the next release would carry it: what is
/// not released yet under the next minor version, released today. What a
/// person who last saw 0.1.1 is shown when that version starts.
fn next_release() -> WhatsNew {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../CHANGELOG.md");
    let text = std::fs::read_to_string(path).unwrap();
    let running = v(craft3d_engine::VERSION);
    let next = Version::new(running.major, running.minor + 1, 0);
    let text = text.replacen("## [Unreleased]", &format!("## [{next}] - 2026-11-14"), 1);
    let changelog = Changelog::parse(&text).unwrap();
    let next = changelog.newest().unwrap();
    WhatsNew::for_start(&changelog, next, Seen::Version(v("0.1.1"))).unwrap()
}

fn run(session: &mut Session, id: &str, params: Value) -> Value {
    session
        .execute(id, &params)
        .unwrap_or_else(|e| panic!("{id} {params}: {e}"))
}

fn call(shell: &mut Shell, session: &mut Session, method: &str, params: Value) -> Value {
    shell
        .handle_method(session, method, Some(&params))
        .unwrap()
        .unwrap_or_else(|e| panic!("{method} {params}: {e}"))
}

struct Window {
    ctx: egui::Context,
    time: f64,
    size: egui::Vec2,
    /// What the last frame painted.
    shapes: Vec<egui::epaint::ClippedShape>,
}

impl Window {
    fn sized(width: f32, height: f32) -> Self {
        Self {
            ctx: egui::Context::default(),
            time: 0.0,
            size: vec2(width, height),
            shapes: Vec::new(),
        }
    }

    /// The texts the last frame painted, each as one piece.
    fn texts(&self) -> Vec<String> {
        fn walk(shape: &egui::Shape, out: &mut Vec<String>) {
            match shape {
                egui::Shape::Text(t) => out.push(t.galley.text().to_string()),
                egui::Shape::Vec(shapes) => shapes.iter().for_each(|s| walk(s, out)),
                _ => {}
            }
        }
        let mut out = Vec::new();
        for clipped in &self.shapes {
            walk(&clipped.shape, &mut out);
        }
        out
    }

    fn frame(&mut self, shell: &mut Shell, session: &mut Session, events: Vec<Event>) {
        self.time += 1.0 / 60.0;
        let input = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, self.size)),
            time: Some(self.time),
            events,
            ..Default::default()
        };
        let mut output = self.ctx.run_ui(input, |ui| shell.ui(ui, session));
        output.textures_delta.clear();
        self.shapes = output.shapes;
    }

    fn frames(&mut self, shell: &mut Shell, session: &mut Session, count: usize) {
        for _ in 0..count {
            self.frame(shell, session, Vec::new());
        }
    }

    fn click(&mut self, shell: &mut Shell, session: &mut Session, at: Pos2) {
        self.frame(shell, session, vec![Event::PointerMoved(at)]);
        for pressed in [true, false] {
            self.frame(
                shell,
                session,
                vec![Event::PointerButton {
                    pos: at,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: egui::Modifiers::NONE,
                }],
            );
        }
        self.frame(shell, session, Vec::new());
    }

    fn key(&mut self, shell: &mut Shell, session: &mut Session, key: egui::Key) {
        self.frame(
            shell,
            session,
            vec![Event::Key {
                key,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers: egui::Modifiers::NONE,
            }],
        );
        self.frame(shell, session, Vec::new());
    }

    /// Opens the Help menu and clicks its item `label`.
    fn help(&mut self, shell: &mut Shell, session: &mut Session, label: &str) {
        let help = shell
            .menu_titles()
            .iter()
            .find(|(title, _)| title == "Help")
            .map(|(_, rect)| *rect)
            .unwrap();
        self.click(shell, session, help.center());
        let item = shell
            .menu_items()
            .iter()
            .find(|(item, _)| item == label)
            .map(|(_, rect)| *rect)
            .unwrap_or_else(|| panic!("no `{label}` in Help: {:?}", shell.menu_items()));
        self.click(shell, session, item.center());
    }
}

fn hit(shell: &Shell, name: &str) -> Option<Rect> {
    shell
        .whats_new_hits()
        .iter()
        .find(|(hit, _)| hit == name)
        .map(|(_, rect)| *rect)
}

fn start_hit(shell: &Shell, name: &str) -> Rect {
    shell
        .start_hits()
        .iter()
        .find(|(hit, _)| hit == name)
        .map(|(_, rect)| *rect)
        .unwrap_or_else(|| panic!("no {name} on the start screen"))
}

fn examples(shell: &Shell) -> Vec<Rect> {
    shell
        .start_hits()
        .iter()
        .filter(|(name, _)| name.starts_with("example:"))
        .map(|(_, rect)| *rect)
        .collect()
}

fn entries(shell: &Shell) -> Vec<(String, Rect)> {
    shell
        .whats_new_hits()
        .iter()
        .filter(|(name, _)| name.starts_with("entry:"))
        .cloned()
        .collect()
}

/// A window on the start screen with `notes`, drawn until it has settled.
fn started(notes: Option<WhatsNew>, width: f32, height: f32) -> (Shell, Session, Window) {
    let mut session = Session::new(Workspace::none());
    let mut shell = Shell::new();
    shell.set_whats_new(notes);
    let mut window = Window::sized(width, height);
    window.frames(&mut shell, &mut session, 4);
    (shell, session, window)
}

#[test]
fn after_an_update_the_start_screen_shows_the_card_with_what_changes_an_answer_first() {
    let offered = notes(Seen::Version(v("0.2.1")));
    assert!(offered.offered);
    // Two sections (what is not released yet, and 0.3.0), so the title
    // says since which version the card counts (2026-12-14, the
    // coordinator; an expectation changed: it read *New in 0.3.0* while
    // its line counted the entries of both).
    assert_eq!(offered.title(), "New since 0.2.1");
    let (mut shell, mut session, mut window) = started(Some(offered), 1100.0, 760.0);
    assert!(shell.start_shown());
    assert_eq!(shell.whats_new_shown(), Some("card"));
    assert!(shell.state.whats_new.card && !shell.state.whats_new.window);
    let card = hit(&shell, "card").unwrap();
    let viewport = shell.viewport_rect().unwrap();
    assert!(viewport.contains_rect(card), "{card:?} in {viewport:?}");
    // Under New and Open, above the examples, as wide as the column.
    let column = start_hit(&shell, "card");
    assert!(card.top() >= start_hit(&shell, "open").bottom());
    let first = examples(&shell)
        .iter()
        .map(Rect::top)
        .fold(f32::MAX, f32::min);
    assert!(
        card.bottom() <= first,
        "{card:?} above the examples at {first}"
    );
    assert!(
        (card.left() - column.left()).abs() < 1.0 && (card.right() - column.right()).abs() < 1.0
    );
    // It starts low: its title, its × and one line that says how many
    // results may differ (2026-12-14; an expectation changed: until then
    // the whole card came up wherever the window had the room for it).
    assert!(shell.whats_new_low());
    assert!(hit(&shell, "list").is_none() && hit(&shell, "results").is_none());
    let line = hit(&shell, "summary").unwrap();
    assert!(card.contains_rect(line));
    let got = call(&mut shell, &mut session, "ui.get", json!({}));
    assert_eq!(got["whatsNew"]["low"], true);
    assert_eq!(
        got["state"]["whatsNew"],
        json!({"card": true, "window": false, "rest": false, "expanded": false})
    );
    // A click on the line unfolds it, in place.
    window.click(&mut shell, &mut session, line.center());
    assert!(!shell.whats_new_low());
    assert!(hit(&shell, "summary").is_none());
    let unfolded = hit(&shell, "card").unwrap();
    assert!((unfolded.top() - card.top()).abs() < 0.5 && unfolded.height() > card.height());
    let card = unfolded;
    // What changes an answer first, under its own heading; then what is
    // new; then the rest, folded away.
    let results = hit(&shell, "results").unwrap();
    let new = hit(&shell, "new").unwrap();
    let rest = hit(&shell, "rest").unwrap();
    assert!(results.top() < new.top() && new.top() < rest.top());
    assert!(results.bottom() <= new.top() + 0.5 && new.bottom() <= rest.top() + 0.5);
    for part in [results, new, rest, hit(&shell, "close").unwrap()] {
        assert!(card.expand(0.5).contains_rect(part), "{part:?} in {card:?}");
    }
    // The lines: two results and two new things (one of them not
    // released yet); the rest is folded.
    let names: Vec<String> = entries(&shell).into_iter().map(|(name, _)| name).collect();
    assert_eq!(names, ["entry:1:0", "entry:1:1", "entry:0:0", "entry:1:2"]);
    assert!(!shell.state.whats_new.rest);
    // An agent reads the same (unfolded: an expectation changed on
    // 2026-12-14, `expanded` true, as the line's click set it).
    let got = call(&mut shell, &mut session, "ui.get", json!({}));
    assert_eq!(
        got["whatsNew"],
        json!({
            "version": "0.3.0", "offered": true, "shown": "card", "low": false,
            "versions": ["unreleased", "0.3.0"],
            "changesAnswers": 2, "new": 2, "rest": 2,
        })
    );
    assert_eq!(
        got["state"]["whatsNew"],
        json!({"card": true, "window": false, "rest": false, "expanded": true})
    );
    // A click on the fold shows the rest, each kind under its name.
    window.click(
        &mut shell,
        &mut session,
        Pos2::new(rest.left() + 60.0, rest.top() + 8.0),
    );
    assert!(shell.state.whats_new.rest);
    assert_eq!(entries(&shell).len(), 6);
    // A click on a title unfolds what the changelog says under it, and
    // again folds it.
    let (_, first) = entries(&shell)[0].clone();
    let below = entries(&shell)[1].1.top();
    window.click(&mut shell, &mut session, first.center());
    let unfolded = entries(&shell)[1].1.top();
    assert!(unfolded > below + 10.0, "{below} then {unfolded}");
    let (_, first) = entries(&shell)[0].clone();
    window.click(&mut shell, &mut session, first.center());
    assert!((entries(&shell)[1].1.top() - below).abs() < 0.5);
    // The × closes it, and the host is told once, to remember.
    assert!(!shell.take_whats_new_closed());
    let close = hit(&shell, "close").unwrap();
    window.click(&mut shell, &mut session, close.center());
    assert!(!shell.state.whats_new.card);
    assert_eq!(shell.whats_new_shown(), None);
    assert!(shell.whats_new_hits().is_empty());
    assert!(shell.take_whats_new_closed());
    assert!(!shell.take_whats_new_closed());
    window.frames(&mut shell, &mut session, 3);
    assert_eq!(shell.whats_new_shown(), None, "it stays closed");
    let got = call(&mut shell, &mut session, "ui.get", json!({}));
    assert_eq!(got["whatsNew"]["shown"], Value::Null);
    // The fold is what is left of the state, until it is folded again.
    assert_eq!(
        got["state"]["whatsNew"],
        json!({"card": false, "window": false, "rest": true, "expanded": false})
    );
}

#[test]
fn the_same_version_a_first_start_and_a_downgrade_show_no_card() {
    let (plain, _, _) = started(None, 1100.0, 760.0);
    for seen in [
        Seen::Never,
        Seen::Version(v("0.3.0")),
        Seen::Version(v("0.3.1")),
        Seen::Version(v("9.0.0")),
    ] {
        let known = notes(seen);
        assert!(!known.offered, "{seen:?}");
        let (mut shell, mut session, mut window) = started(Some(known), 1100.0, 760.0);
        assert_eq!(shell.whats_new_shown(), None, "{seen:?}");
        assert!(shell.whats_new_hits().is_empty());
        assert!(shell.state.whats_new.is_closed());
        assert!(!shell.take_whats_new_closed());
        // The start screen is exactly what it is without notes.
        assert_eq!(shell.start_hits(), plain.start_hits(), "{seen:?}");
        // The state reads as it did before there were notes.
        let got = call(&mut shell, &mut session, "ui.get", json!({}));
        assert!(got["state"].get("whatsNew").is_none());
        assert_eq!(got["whatsNew"]["offered"], false);
        // Help has them all the same: this version's own.
        window.help(&mut shell, &mut session, MENU_ITEM);
        assert_eq!(shell.whats_new_shown(), Some("card"), "{seen:?}");
        assert_eq!(got["whatsNew"]["versions"], json!(["unreleased", "0.3.0"]));
    }
    // After an earlier 3DCraft that kept no note of its version:
    // everything since the first release.
    let earlier = notes(Seen::Earlier);
    assert!(earlier.offered);
    let labels: Vec<String> = earlier.sections.iter().map(|s| s.label()).collect();
    assert_eq!(labels, ["Not yet released", "0.3.0", "0.2.1", "0.2.0"]);
    // A program without notes has no item in Help and no card.
    assert!(WhatsNew::for_start(&Changelog::default(), v("0.3.0"), Seen::Earlier).is_none());
    let (mut shell, mut session, mut window) = started(None, 1100.0, 760.0);
    let help = shell
        .menu_titles()
        .iter()
        .find(|(title, _)| title == "Help")
        .map(|(_, rect)| *rect)
        .unwrap();
    window.click(&mut shell, &mut session, help.center());
    assert!(
        shell
            .menu_items()
            .iter()
            .all(|(label, _)| label != MENU_ITEM)
    );
    assert_eq!(
        call(&mut shell, &mut session, "ui.get", json!({}))["whatsNew"],
        Value::Null
    );
}

#[test]
fn several_skipped_versions_are_all_in_the_card_newest_first() {
    let skipped = notes(Seen::Version(v("0.1.0")));
    assert!(skipped.offered);
    assert_eq!(skipped.title(), "New since 0.1.0");
    assert_eq!(
        skipped.subtitle(),
        "What changed in what is not released yet, 0.3.0, 0.2.1 and 0.2.0."
    );
    // What changes an answer, of every version, newest first.
    let results: Vec<(&str, String)> = skipped
        .results()
        .iter()
        .map(|(_, section, entry)| (entry.title.as_str(), section.label()))
        .collect();
    assert_eq!(
        results,
        [
            ("A measured volume could be wrong.", "0.3.0".to_string()),
            (
                "A clearance could be reported as proven for parts that overlap.",
                "0.3.0".to_string()
            ),
            ("A proven distance could be too high.", "0.2.0".to_string()),
        ]
    );
    let added: Vec<&str> = skipped
        .added()
        .iter()
        .map(|(_, _, entry)| entry.title.as_str())
        .collect();
    assert_eq!(
        added,
        [
            "A thing not released yet.",
            "A fillet takes one edge by its own name.",
            "Embed."
        ]
    );
    // The rest, kind by kind: changed, fixed, the known limitations.
    let rest: Vec<&str> = skipped
        .rest()
        .iter()
        .map(|(_, _, entry)| entry.heading.as_str())
        .collect();
    assert_eq!(rest, ["Changed", "Fixed", "Fixed", "Known limitations"]);
    let (mut shell, mut session, mut window) = started(Some(skipped), 1100.0, 760.0);
    // Unfolded first: the card starts as one line (2026-12-14).
    call(
        &mut shell,
        &mut session,
        "ui.set",
        json!({"whatsNew": {"expanded": true}}),
    );
    window.frames(&mut shell, &mut session, 2);
    let names: Vec<String> = entries(&shell).into_iter().map(|(name, _)| name).collect();
    assert_eq!(
        names,
        [
            "entry:1:0",
            "entry:1:1",
            "entry:3:0",
            "entry:0:0",
            "entry:1:2",
            "entry:3:1"
        ]
    );
    let got = call(&mut shell, &mut session, "ui.get", json!({}));
    assert_eq!(
        got["whatsNew"]["versions"],
        json!(["unreleased", "0.3.0", "0.2.1", "0.2.0"])
    );
    assert_eq!(got["whatsNew"]["changesAnswers"], 3);
    // One release alone is summed up by its own words, when it has some:
    // in the list, after the results, under *About <version>* (2026-12-14,
    // the review; an expectation changed: they were the line above the
    // list, before the results). Its title names it.
    let one = WhatsNew::for_start(
        &Changelog::parse("## [0.2.0]\n\nOne fix.\n\n### Fixed\n\n- **x.**\n\n## [0.1.0]\n")
            .unwrap(),
        v("0.2.0"),
        Seen::Earlier,
    )
    .unwrap();
    assert_eq!(one.subtitle(), "");
    assert_eq!(one.summary(), Some(("About 0.2.0".to_string(), "One fix.")));
    assert_eq!(one.title(), "New in 0.2.0");
    // After a 3DCraft that kept no note of its version: since the first
    // release.
    assert_eq!(notes(Seen::Earlier).title(), "New since 0.1.0");
    // Help's notes, not offered: the running version's.
    assert_eq!(notes(Seen::Never).title(), "New in 0.3.0");
}

#[test]
fn help_shows_the_card_on_the_start_screen_and_a_window_over_a_document() {
    let (mut shell, mut session, mut window) = started(Some(notes(Seen::Never)), 1100.0, 760.0);
    assert_eq!(shell.whats_new_shown(), None);
    // On the start screen: the card, where it stands after an update,
    // unfolded, since the person asked to read it (2026-12-14).
    window.help(&mut shell, &mut session, MENU_ITEM);
    assert!(shell.state.whats_new.card && !shell.state.whats_new.window);
    assert_eq!(shell.whats_new_shown(), Some("card"));
    assert!(shell.state.whats_new.expanded && !shell.whats_new_low());
    assert!(hit(&shell, "results").is_some() && hit(&shell, "summary").is_none());
    let close = hit(&shell, "close").unwrap();
    window.click(&mut shell, &mut session, close.center());
    assert_eq!(shell.whats_new_shown(), None);
    assert!(shell.take_whats_new_closed());
    // Over a document: a window, which the person asked for.
    run(&mut session, "file.new", json!({}));
    run(&mut session, "feature.block", json!({"size": [10, 10, 10]}));
    window.frames(&mut shell, &mut session, 3);
    assert!(!shell.start_shown());
    window.help(&mut shell, &mut session, MENU_ITEM);
    window.frames(&mut shell, &mut session, 2);
    assert!(shell.state.whats_new.window && !shell.state.whats_new.card);
    assert_eq!(shell.whats_new_shown(), Some("window"));
    let screen = Rect::from_min_size(Pos2::ZERO, window.size);
    let shown = hit(&shell, "window").unwrap();
    assert!(screen.contains_rect(shown), "{shown:?}");
    assert!(hit(&shell, "results").is_some() && hit(&shell, "new").is_some());
    // It is something an Escape closes, so a page that embeds the window
    // keeps the key until then.
    assert!(shell.escape_has_work(&window.ctx, &[]));
    window.key(&mut shell, &mut session, egui::Key::Escape);
    assert!(!shell.state.whats_new.window);
    assert_eq!(shell.whats_new_shown(), None);
    assert!(shell.take_whats_new_closed());
    // Its Close button too.
    window.help(&mut shell, &mut session, MENU_ITEM);
    window.frames(&mut shell, &mut session, 2);
    let close = hit(&shell, "close").unwrap();
    window.click(&mut shell, &mut session, close.center());
    assert!(!shell.state.whats_new.window);
    assert!(shell.take_whats_new_closed());
}

#[test]
fn the_card_never_covers_a_document_and_waits_for_the_start_screen() {
    // A file opened from the command line, by an agent or by a test: the
    // window starts on a document.
    let mut session = Session::new(Workspace::none());
    run(&mut session, "file.new", json!({}));
    run(&mut session, "feature.block", json!({"size": [10, 10, 10]}));
    let mut plain = Shell::new();
    let mut window = Window::sized(1100.0, 760.0);
    window.frames(&mut plain, &mut session, 4);
    let mut shell = Shell::new();
    shell.set_whats_new(Some(notes(Seen::Version(v("0.2.1")))));
    let mut window = Window::sized(1100.0, 760.0);
    window.frames(&mut shell, &mut session, 4);
    assert_eq!(shell.whats_new_shown(), None);
    assert!(shell.whats_new_hits().is_empty());
    assert_eq!(shell.viewport_rect(), plain.viewport_rect());
    // Nothing of the window's lies over the document: an Escape has
    // nothing to close.
    assert!(!shell.escape_has_work(&window.ctx, &[]));
    assert!(!shell.take_whats_new_closed(), "nothing was seen yet");
    // A command and a picture go as they always do.
    let before = call(&mut plain, &mut session, "ui.get", json!({}));
    let got = call(&mut shell, &mut session, "ui.get", json!({}));
    assert_eq!(got["startScreen"], false);
    assert_eq!(got["features"], before["features"]);
    assert_eq!(got["whatsNew"]["shown"], Value::Null);
    assert_eq!(got["whatsNew"]["offered"], true);
    run(&mut session, "feature.block", json!({"size": [5, 5, 5]}));
    window.frames(&mut shell, &mut session, 2);
    assert_eq!(shell.whats_new_shown(), None);
    // The card waits: it is there when the start screen comes up.
    run(&mut session, "file.close", json!({"discard": true}));
    window.frames(&mut shell, &mut session, 3);
    assert!(shell.start_shown());
    assert_eq!(shell.whats_new_shown(), Some("card"));
}

#[test]
fn a_presentation_other_than_the_whole_window_shows_no_notes() {
    for presentation in [Presentation::View, Presentation::Form] {
        let mut session = Session::new(Workspace::none());
        let mut shell = Shell::new();
        // The web build, where a page may show less than the whole window.
        shell.allow_presentations(true);
        shell.set_whats_new(Some(notes(Seen::Version(v("0.2.1")))));
        assert!(shell.set_presentation(presentation));
        let mut window = Window::sized(1100.0, 760.0);
        window.frames(&mut shell, &mut session, 4);
        assert_eq!(shell.whats_new_shown(), None, "{presentation:?}");
        assert!(shell.whats_new_hits().is_empty());
        assert!(!shell.start_shown());
        // Not as a window either, whatever the state says.
        call(
            &mut shell,
            &mut session,
            "ui.set",
            json!({"whatsNew": {"window": true}}),
        );
        window.frames(&mut shell, &mut session, 3);
        assert_eq!(shell.whats_new_shown(), None, "{presentation:?}");
        assert!(!shell.take_whats_new_closed());
        // Back in the whole window the card is where it was offered.
        call(
            &mut shell,
            &mut session,
            "ui.set",
            json!({"presentation": "full", "whatsNew": {"window": false}}),
        );
        window.frames(&mut shell, &mut session, 3);
        assert_eq!(shell.whats_new_shown(), Some("card"), "{presentation:?}");
    }
}

/// The examples of the first row, by where the start screen drew them.
fn first_row(shell: &Shell) -> Vec<Rect> {
    let cards = examples(shell);
    let top = cards.iter().map(Rect::top).fold(f32::MAX, f32::min);
    cards
        .into_iter()
        .filter(|card| card.top() < top + 1.0)
        .collect()
}

/// What a person who last saw 0.1.1 is shown when the next release starts
/// today, with the repository's own changelog, at the sizes the start
/// screen was fitted to. The card is never in the way of the examples: it
/// and the first row of examples are wholly in sight at every size. The
/// card starts low at every size (2026-12-14; until then only where the
/// window was too low for the whole card and that row, 1024 x 700), its
/// title and one line that says how many results may differ; a click on
/// the line unfolds it. Closed, the start screen is the one from before.
#[test]
fn the_card_and_the_first_row_of_examples_are_in_sight_and_the_card_starts_low() {
    let real = next_release();
    assert!(real.offered);
    // Everything after 0.1.1, newest first.
    assert!(real.sections.len() >= 2);
    assert!(
        real.sections
            .windows(2)
            .all(|pair| pair[0].version > pair[1].version)
    );
    assert!(real.sections.iter().all(|s| s.version > Some(v("0.1.1"))));
    let (lead, tail) = real.low_line();
    for (width, height) in [
        (1024.0, 700.0),
        (1280.0, 800.0),
        (1366.0, 768.0),
        (1600.0, 1000.0),
        (1920.0, 1080.0),
        (390.0, 844.0),
    ] {
        let at = format!("{width} x {height}");
        let (plain, _, _) = started(None, width, height);
        let (mut shell, mut session, mut window) = started(Some(real.clone()), width, height);
        assert_eq!(shell.whats_new_shown(), Some("card"), "{at}");
        // Low at every size: an expectation changed on 2026-12-14 (it was
        // whole at 1600 x 1000 and 1920 x 1080, and free at 1280 x 800,
        // 1366 x 768 and on a phone, by the room the window had).
        assert!(shell.whats_new_low(), "{at}");
        let viewport = shell.viewport_rect().unwrap();
        let card = hit(&shell, "card").unwrap();
        let column = start_hit(&shell, "card");
        // The whole card is in the window without scrolling, no wider
        // than the start screen's column, and New and Open stay above it.
        assert!(
            viewport.contains_rect(card),
            "{at}: {card:?} in {viewport:?}"
        );
        assert!(
            card.left() >= column.left() - 0.5 && card.right() <= column.right() + 0.5,
            "{at}: {card:?} in the column {column:?}"
        );
        for name in ["new", "new-assembly", "open"] {
            let button = start_hit(&shell, name);
            assert!(viewport.contains_rect(button), "{at}: {name}");
            assert!(button.bottom() <= card.top(), "{at}: {name} above the card");
        }
        let close = hit(&shell, "close").unwrap();
        assert!(card.contains_rect(close), "{at}");
        // The first row of examples, each card with its name and its
        // summary, is wholly in sight under it.
        let row = first_row(&shell);
        assert!(!row.is_empty(), "{at}");
        println!(
            "{at}: the card {} ({:.0} points high, to {:.0}); the first row of examples to {:.0}; in sight to {:.0}",
            if shell.whats_new_low() {
                "low"
            } else {
                "whole"
            },
            card.height(),
            card.bottom(),
            row.iter().map(Rect::bottom).fold(f32::MIN, f32::max),
            viewport.bottom()
        );
        for example in &row {
            assert!(
                viewport.contains_rect(*example),
                "{at}: the example {example:?} is not wholly in {viewport:?} (low: {})",
                shell.whats_new_low()
            );
            assert!(example.top() >= card.bottom(), "{at}");
        }
        let got = call(&mut shell, &mut session, "ui.get", json!({}));
        assert_eq!(got["whatsNew"]["low"], shell.whats_new_low(), "{at}");
        if shell.whats_new_low() {
            // Low: the title, the ×, and the one line; no list yet.
            let line = hit(&shell, "summary").unwrap();
            assert!(card.contains_rect(line), "{at}");
            assert!(hit(&shell, "list").is_none() && hit(&shell, "results").is_none());
            // (Higher with touch sizes, on a phone.)
            assert!(card.height() < 120.0, "{at}: {card:?}");
            assert!(!shell.state.whats_new.expanded);
            // A click on the line unfolds the card: what changes an
            // answer first, in a list that keeps to its share.
            window.click(&mut shell, &mut session, line.center());
            window.frames(&mut shell, &mut session, 2);
            assert!(shell.state.whats_new.expanded, "{at}");
            assert!(!shell.whats_new_low(), "{at}");
            assert!(hit(&shell, "summary").is_none(), "{at}");
        } else {
            assert!(hit(&shell, "summary").is_none(), "{at}");
        }
        // Whole: what changes an answer is the first thing in its list,
        // which keeps to its share of the height.
        let card = hit(&shell, "card").unwrap();
        let list = hit(&shell, "list").unwrap();
        assert!(viewport.contains_rect(card), "{at}: {card:?}");
        assert!(list.height() <= height * 0.4, "{at}: {list:?}");
        if let (Some(results), Some(new)) = (hit(&shell, "results"), hit(&shell, "new")) {
            assert!(results.top() < new.top(), "{at}");
            assert!(
                (results.top() - list.top()).abs() < 2.0,
                "{at}: {results:?} in {list:?}"
            );
        }
        // Unfolding its rest keeps it whole; `expanded` false folds it back
        // to its line (2026-12-14, the review; an expectation changed: it
        // stayed whole while it was shown, so that `ui.set` did nothing).
        call(
            &mut shell,
            &mut session,
            "ui.set",
            json!({"whatsNew": {"rest": true}}),
        );
        window.frames(&mut shell, &mut session, 3);
        assert!(!shell.whats_new_low(), "{at}: whole with its rest");
        call(
            &mut shell,
            &mut session,
            "ui.set",
            json!({"whatsNew": {"expanded": false}}),
        );
        window.frames(&mut shell, &mut session, 3);
        assert!(shell.whats_new_low(), "{at}: folded back");
        // Closed, the start screen is exactly the one without notes: its
        // ten examples where they were.
        let close = hit(&shell, "close").unwrap();
        window.click(&mut shell, &mut session, close.center());
        window.frames(&mut shell, &mut session, 3);
        assert_eq!(shell.whats_new_shown(), None, "{at}");
        assert!(!shell.state.whats_new.expanded, "{at}");
        assert_eq!(shell.start_hits(), plain.start_hits(), "{at}");
    }
    // The low card's line, in words: the results first.
    if !real.results().is_empty() {
        assert!(lead.ends_with("may differ from before"), "{lead}");
        assert!(
            lead.starts_with(&real.results().len().to_string()),
            "{lead}"
        );
    }
    assert!(
        tail.contains("new") || tail.contains("changed and fixed"),
        "{tail}"
    );
}

/// The developer, 2026-12-14: the card was "far too dominant" on the start
/// screen. After an update it is one line at every size, also where the
/// window has the room for the whole of it: its title, its × and the line
/// that says how many results may differ, a small share of the start
/// screen, with New, Open and the first row of examples where they are
/// without it. Help › What's new opens it whole, results first.
#[test]
fn the_card_is_one_line_until_asked_and_help_opens_it_whole() {
    let real = next_release();
    let (lead, _) = real.low_line();
    for (width, height) in [(1920.0, 1080.0), (2560.0, 1440.0), (1400.0, 900.0)] {
        let at = format!("{width} x {height}");
        let (plain, _, _) = started(None, width, height);
        let (mut shell, mut session, mut window) = started(Some(real.clone()), width, height);
        assert_eq!(shell.whats_new_shown(), Some("card"), "{at}");
        assert!(shell.whats_new_low(), "{at}");
        let viewport = shell.viewport_rect().unwrap();
        let card = hit(&shell, "card").unwrap();
        assert!(
            card.height() <= 0.1 * viewport.height(),
            "{at}: {card:?} in {viewport:?}"
        );
        let line = hit(&shell, "summary").unwrap();
        assert!(card.contains_rect(line), "{at}");
        assert!(hit(&shell, "list").is_none(), "{at}");
        if !real.results().is_empty() {
            assert!(!lead.is_empty(), "{at}");
        }
        // New and Open where they are without the card; the examples
        // lower by the card alone, wholly in sight.
        for name in ["new", "new-assembly", "open"] {
            assert_eq!(start_hit(&shell, name), start_hit(&plain, name), "{at}");
        }
        let row = first_row(&shell);
        let lower = row[0].top() - first_row(&plain)[0].top();
        assert!(lower <= card.height() + 40.0, "{at}: {lower}");
        for example in &row {
            assert!(viewport.contains_rect(*example), "{at}: {example:?}");
        }
        // Closed, then Help › What's new: whole at once, results first.
        let close = hit(&shell, "close").unwrap();
        window.click(&mut shell, &mut session, close.center());
        assert!(shell.take_whats_new_closed());
        window.help(&mut shell, &mut session, MENU_ITEM);
        window.frames(&mut shell, &mut session, 2);
        assert_eq!(shell.whats_new_shown(), Some("card"), "{at}");
        assert!(!shell.whats_new_low(), "{at}");
        let list = hit(&shell, "list").unwrap();
        let results = hit(&shell, "results").unwrap();
        assert!((results.top() - list.top()).abs() < 2.0, "{at}");
        let got = call(&mut shell, &mut session, "ui.get", json!({}));
        assert_eq!(got["whatsNew"]["low"], false, "{at}");
        assert_eq!(got["state"]["whatsNew"]["expanded"], true, "{at}");
    }
}

/// The low card's one line, for every shape of notes.
#[test]
fn the_low_cards_line_says_how_many_results_may_differ() {
    let all = notes(Seen::Version(v("0.1.0")));
    // The known limitation counted apart (2026-12-14, the review; an
    // expectation changed: it was one of *4 changed and fixed*).
    assert_eq!(
        all.low_line(),
        (
            "3 results may differ from before".to_string(),
            ", 3 new, 3 changed and fixed, 1 known limitation".to_string()
        )
    );
    assert_eq!(
        all.rest_title(),
        "Also changed and fixed, and known limitations"
    );
    let one = |text: &str| {
        WhatsNew::for_start(&Changelog::parse(text).unwrap(), v("0.2.0"), Seen::Earlier).unwrap()
    };
    assert_eq!(
        one("## [0.2.0]\n\n### Results that changed\n\n- **x.**\n\n## [0.1.0]\n").low_line(),
        ("1 result may differ from before".to_string(), String::new())
    );
    assert_eq!(
        one("## [0.2.0]\n\n### Fixed\n\n- **x.**\n- **y.**\n\n## [0.1.0]\n").low_line(),
        (String::new(), "2 changed and fixed".to_string())
    );
    assert_eq!(
        one("## [0.2.0]\n\n### Added\n\n- **x.**\n\n### Fixed\n\n- **y.**\n\n## [0.1.0]\n")
            .low_line(),
        (String::new(), "1 new, 1 changed and fixed".to_string())
    );
    let limits = one(
        "## [0.2.0]\n\n### Fixed\n\n- **x.**\n\n### Known limitations\n\n- **y.**\n- **z.**\n\n## [0.1.0]\n",
    );
    assert_eq!(
        limits.low_line(),
        (
            String::new(),
            "1 changed and fixed, 2 known limitations".to_string()
        )
    );
    let only_limits = one("## [0.2.0]\n\n### Known limitations\n\n- **y.**\n\n## [0.1.0]\n");
    assert_eq!(
        only_limits.low_line(),
        (String::new(), "1 known limitation".to_string())
    );
    assert_eq!(only_limits.rest_title(), "Known limitations");
    assert_eq!(
        one("## [0.2.0]\n\n### Fixed\n\n- **x.**\n\n## [0.1.0]\n").rest_title(),
        "Also changed and fixed"
    );
    // Short notes start low too, as every card does since 2026-12-14 (an
    // expectation changed: until then short notes were whole even in a
    // low window, where they fitted): one form after every update.
    let short = one("## [0.2.0]\n\n### Fixed\n\n- **x.**\n- **y.**\n\n## [0.1.0]\n");
    let (shell, _, _) = started(Some(short), 1024.0, 700.0);
    assert_eq!(shell.whats_new_shown(), Some("card"));
    assert!(shell.whats_new_low());
    for example in first_row(&shell) {
        assert!(shell.viewport_rect().unwrap().contains_rect(example));
    }
}

/// Every release the repository's changelog has notes for, as the card
/// shows it to someone who saw the release before: the line's counts are
/// all its entries, the known limitations named apart and never in *changed
/// and fixed* (2026-12-14, the review: 0.4.0's line said *47 changed and
/// fixed* of 39 such entries and 8 known limitations).
#[test]
fn the_low_line_counts_the_known_limitations_apart_for_every_release() {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../CHANGELOG.md");
    let changelog = Changelog::parse(&std::fs::read_to_string(path).unwrap()).unwrap();
    let released: Vec<Version> = changelog
        .sections()
        .iter()
        .filter_map(|section| section.version)
        .collect();
    assert!(released.len() >= 3, "{released:?}");
    for pair in released.windows(2) {
        let (running, before) = (pair[0], pair[1]);
        // That release alone (what is not released yet left out).
        let section = changelog.version(running).unwrap();
        let notes = WhatsNew {
            version: running.to_string(),
            sections: vec![section.clone()],
            offered: true,
            since: Some(before),
        };
        // Counted by the file's own headings, not by the card's kinds.
        let of = |heading: &str| {
            section
                .entries
                .iter()
                .filter(|entry| entry.heading == heading)
                .count()
        };
        let limits = of("Known limitations");
        let results = of("Results that changed");
        let added = of("Added");
        let others = section.entries.len() - limits - results - added;
        let (lead, tail) = notes.low_line();
        println!("{running} after {before}: {lead}{tail}");
        // The whole line, built from those counts: no count can pass for
        // another that ends in it (2026-12-14, the second look's S7: *15
        // new* passed for 5).
        let expected_lead = match results {
            0 => String::new(),
            1 => "1 result may differ from before".to_string(),
            n => format!("{n} results may differ from before"),
        };
        let mut parts = Vec::new();
        if added > 0 {
            parts.push(format!("{added} new"));
        }
        if others > 0 {
            parts.push(format!("{others} changed and fixed"));
        }
        match limits {
            0 => {}
            1 => parts.push("1 known limitation".to_string()),
            n => parts.push(format!("{n} known limitations")),
        }
        let expected_tail = if parts.is_empty() {
            String::new()
        } else if expected_lead.is_empty() {
            parts.join(", ")
        } else {
            format!(", {}", parts.join(", "))
        };
        assert_eq!(
            (lead.as_str(), tail.as_str()),
            (expected_lead.as_str(), expected_tail.as_str()),
            "{running}"
        );
    }
}

/// A card whose one line would have nothing to say comes up whole
/// (2026-12-14, the review): a release with only its summary, and a results
/// group with words but no entry, whose words are the warning. With
/// something to count it starts low.
#[test]
fn a_card_whose_line_cannot_carry_its_notes_comes_up_whole() {
    let one = |text: &str| {
        WhatsNew::for_start(&Changelog::parse(text).unwrap(), v("0.2.0"), Seen::Earlier).unwrap()
    };
    let summary_only = one("## [0.2.0]\n\nA quiet release.\n\n## [0.1.0]\n");
    let words_only = one(
        "## [0.2.0]\n\n### Results that changed\n\nA volume measured before may differ now.\n\n### Fixed\n\n- **x.**\n\n## [0.1.0]\n",
    );
    let counted = one("## [0.2.0]\n\n### Fixed\n\n- **x.**\n\n## [0.1.0]\n");
    assert_eq!(summary_only.low_line(), (String::new(), String::new()));
    assert!(!summary_only.starts_low() && !words_only.starts_low() && counted.starts_low());
    for (width, height) in [(1920.0, 1080.0), (1024.0, 700.0)] {
        let at = format!("{width} x {height}");
        // Only a summary: its words in the list, under *About 0.2.0*.
        let (mut shell, mut session, _) = started(Some(summary_only.clone()), width, height);
        assert_eq!(shell.whats_new_shown(), Some("card"), "{at}");
        assert!(!shell.whats_new_low(), "{at}");
        assert!(hit(&shell, "summary").is_none(), "{at}");
        let list = hit(&shell, "list").unwrap();
        let about = hit(&shell, "about").unwrap();
        assert!(
            list.expand(0.5).contains_rect(about),
            "{at}: {about:?} in {list:?}"
        );
        assert!(about.height() > 20.0, "{at}: {about:?}");
        let got = call(&mut shell, &mut session, "ui.get", json!({}));
        assert_eq!(got["whatsNew"]["low"], false, "{at}");
        // A results group with words and no entry: the warning's heading
        // and its words, in sight.
        let (shell, _, _) = started(Some(words_only.clone()), width, height);
        assert!(!shell.whats_new_low(), "{at}");
        let results = hit(&shell, "results").unwrap();
        assert!(
            shell.viewport_rect().unwrap().contains_rect(results),
            "{at}"
        );
        assert!(results.height() > 30.0, "{at}: {results:?}");
        // Something to count: low.
        let (shell, _, _) = started(Some(counted.clone()), width, height);
        assert!(shell.whats_new_low(), "{at}");
    }
}

/// A group of words with no entry has no count beside its heading
/// (2026-12-14, the second look's S4: *Results that may differ from
/// before 0* stood over words saying a result may differ, and *New 0* over
/// words on what is new). A group with entries keeps its count.
#[test]
fn a_heading_over_words_alone_has_no_count() {
    let one = |text: &str| {
        WhatsNew::for_start(&Changelog::parse(text).unwrap(), v("0.2.0"), Seen::Earlier).unwrap()
    };
    let words = one(
        "## [0.2.0]\n\n### Results that changed\n\nA volume measured before may differ now.\n\n### Added\n\nSeveral small things.\n\n### Fixed\n\n- **x.**\n\n## [0.1.0]\n",
    );
    assert!(!words.starts_low());
    let (shell, _, window) = started(Some(words), 1920.0, 1080.0);
    assert!(!shell.whats_new_low());
    let texts = window.texts();
    for title in [RESULTS_TITLE, NEW_TITLE] {
        assert!(texts.iter().any(|t| t == title), "{title}: {texts:#?}");
    }
    assert!(!texts.iter().any(|t| t == "0"), "{texts:#?}");
    // With entries, the count stands beside the heading.
    let counted = one(
        "## [0.2.0]\n\n### Results that changed\n\nA volume measured before may differ now.\n\n- **v.**\n- **w.**\n\n### Added\n\n- **a.**\n- **b.**\n- **c.**\n\n## [0.1.0]\n",
    );
    let (mut shell, mut session, mut window) = started(Some(counted), 1920.0, 1080.0);
    call(
        &mut shell,
        &mut session,
        "ui.set",
        json!({"whatsNew": {"expanded": true}}),
    );
    window.frames(&mut shell, &mut session, 2);
    assert!(!shell.whats_new_low());
    let texts = window.texts();
    assert!(texts.iter().any(|t| t == "2"), "{texts:#?}");
    assert!(texts.iter().any(|t| t == "3"), "{texts:#?}");
}

/// `ui.set {"whatsNew": {"expanded": false}}` folds an unfolded card back
/// to its line, and `true` unfolds it, while it is shown (2026-12-14, the
/// review: the card stayed whole while it was shown, whatever the state
/// said). Folding it is not closing it: the version is not seen.
#[test]
fn ui_set_folds_the_card_back_to_its_line_and_unfolds_it() {
    let (mut shell, mut session, mut window) =
        started(Some(notes(Seen::Version(v("0.2.1")))), 1400.0, 900.0);
    assert!(shell.whats_new_low());
    let line = hit(&shell, "summary").unwrap();
    window.click(&mut shell, &mut session, line.center());
    assert!(!shell.whats_new_low() && shell.state.whats_new.expanded);
    for expanded in [false, true, false] {
        call(
            &mut shell,
            &mut session,
            "ui.set",
            json!({"whatsNew": {"expanded": expanded}}),
        );
        window.frames(&mut shell, &mut session, 2);
        assert_eq!(shell.whats_new_low(), !expanded, "expanded {expanded}");
        assert_eq!(
            hit(&shell, "list").is_some(),
            expanded,
            "expanded {expanded}"
        );
        let got = call(&mut shell, &mut session, "ui.get", json!({}));
        assert_eq!(got["whatsNew"]["low"], !expanded);
        assert_eq!(got["state"]["whatsNew"]["expanded"], expanded);
    }
    assert_eq!(shell.whats_new_shown(), Some("card"));
    assert!(!shell.take_whats_new_closed());
}

/// One release's summary stands in the list after the results that may
/// differ, under *About <version>*, not above the list (2026-12-14, the
/// review: 0.4.0's ten rows stood between the title and the results): in
/// the card, as Help opens it, and in the window over a document. Notes of
/// several versions keep their one line above the list.
#[test]
fn one_releases_summary_stands_after_the_results() {
    let text = "\
## [0.2.0] - 2026-12-01

What this release is about, in a few words that take a line or two on the card.

### Results that changed

- **A measure was wrong.**

### Added

- **A thing.**

## [0.1.0] - 2026-11-11
";
    let read = |text: &str| {
        WhatsNew::for_start(&Changelog::parse(text).unwrap(), v("0.2.0"), Seen::Never).unwrap()
    };
    let one = read(text);
    assert!(!one.offered);
    // Where the list starts under the title's row, as Help opens the card.
    let opened = |notes: WhatsNew| {
        let (mut shell, mut session, mut window) = started(Some(notes), 1400.0, 900.0);
        window.help(&mut shell, &mut session, MENU_ITEM);
        window.frames(&mut shell, &mut session, 2);
        assert_eq!(shell.whats_new_shown(), Some("card"));
        let gap = hit(&shell, "list").unwrap().top() - hit(&shell, "close").unwrap().bottom();
        (shell, session, window, gap)
    };
    let (_, _, _, bare) = opened(read(&text.replace(
        "What this release is about, in a few words that take a line or two on the card.\n\n",
        "",
    )));
    let (mut shell, mut session, mut window, gap) = opened(one);
    let order = |shell: &Shell, at: &str| {
        let list = hit(shell, "list").unwrap();
        let results = hit(shell, "results").unwrap();
        let about = hit(shell, "about").unwrap();
        let new = hit(shell, "new").unwrap();
        assert!(
            (results.top() - list.top()).abs() < 2.0,
            "{at}: {results:?} in {list:?}"
        );
        assert!(
            about.top() >= results.bottom() - 0.5,
            "{at}: {about:?} after {results:?}"
        );
        assert!(
            new.top() >= about.bottom() - 0.5,
            "{at}: {new:?} after {about:?}"
        );
        assert!(about.height() > 20.0, "{at}: {about:?}");
    };
    order(&shell, "card");
    // Nothing between the title's row and the list: it starts where it
    // does for the same notes without a summary.
    assert!((gap - bare).abs() < 0.5, "{gap} and {bare}");
    // Over a document, in the window.
    let close = hit(&shell, "close").unwrap();
    window.click(&mut shell, &mut session, close.center());
    run(&mut session, "file.new", json!({}));
    run(&mut session, "feature.block", json!({"size": [10, 10, 10]}));
    window.frames(&mut shell, &mut session, 3);
    assert!(!shell.start_shown());
    window.help(&mut shell, &mut session, MENU_ITEM);
    window.frames(&mut shell, &mut session, 2);
    assert_eq!(shell.whats_new_shown(), Some("window"));
    order(&shell, "window");
    // Several versions: the line above the list says which, and no
    // release's summary stands in it.
    let several = notes(Seen::Version(v("0.1.0")));
    assert!(several.summary().is_none() && !several.subtitle().is_empty());
}

/// What a group says of itself in the changelog (the text under its
/// heading that is not an entry) stands under the group's heading on the
/// card: the changelog's own sentence under the results, in place of the
/// window's; under a group of the rest; and for a group that has no entry
/// at all. Nothing under a group is dropped.
#[test]
fn what_a_group_says_of_itself_stands_under_its_heading() {
    let text = "\
## [0.2.0] - 2026-12-01

### Results that changed

What was answered before can differ now. Check it again.

- **A measure was wrong.**

### Fixed

Two fixes of the window.

- **A fix.**

### Known limitations

None that we know of.

## [0.1.0] - 2026-11-11
";
    let said =
        WhatsNew::for_start(&Changelog::parse(text).unwrap(), v("0.2.0"), Seen::Earlier).unwrap();
    assert_eq!(
        said.said(|_| true),
        [
            (
                "Results that changed",
                "What was answered before can differ now. Check it again."
            ),
            ("Fixed", "Two fixes of the window."),
            ("Known limitations", "None that we know of."),
        ]
    );
    // Drawn: with the notes the results' block and the unfolded rest are
    // higher than the same notes without them, by the lines they take.
    let bare = text
        .replace(
            "What was answered before can differ now. Check it again.\n\n",
            "",
        )
        .replace("Two fixes of the window.\n\n", "")
        .replace("### Known limitations\n\nNone that we know of.\n\n", "");
    let without =
        WhatsNew::for_start(&Changelog::parse(&bare).unwrap(), v("0.2.0"), Seen::Earlier).unwrap();
    assert!(without.said(|_| true).is_empty());
    let drawn = |notes: WhatsNew| {
        let mut session = Session::new(Workspace::none());
        let mut shell = Shell::new();
        shell.set_whats_new(Some(notes));
        // Unfolded (the card starts as one line since 2026-12-14), with
        // its rest.
        shell.state.whats_new.expanded = true;
        shell.state.whats_new.rest = true;
        let mut window = Window::sized(1100.0, 900.0);
        window.frames(&mut shell, &mut session, 4);
        assert!(!shell.whats_new_low());
        (
            hit(&shell, "results").unwrap().height(),
            hit(&shell, "rest").unwrap().height(),
        )
    };
    let (results_with, rest_with) = drawn(said);
    let (results_without, rest_without) = drawn(without);
    // The results: the changelog's sentence (one line) stands where the
    // window's own hint (two lines) would; never both.
    assert!(
        results_with < results_without && results_with > results_without - 40.0,
        "{results_with} and {results_without}"
    );
    // The rest: a line under Fixed, and a group of its own with a line.
    assert!(
        rest_with > rest_without + 40.0,
        "{rest_with} and {rest_without}"
    );
    // The repository's own notes carry their sentence under the results.
    let real = next_release();
    if !real.results().is_empty() {
        let own = real.said(|kind| kind == craft3d_engine::changelog::Kind::Results);
        assert_eq!(own.len(), 1, "{own:?}");
        assert!(own[0].1.ends_with("check it again."), "{own:?}");
    }
}

#[test]
fn the_notes_are_drawn_light_and_dark() {
    let mut places = Vec::new();
    for appearance in [Appearance::Light, Appearance::Dark] {
        let mut session = Session::new(Workspace::none());
        let mut shell = Shell::new();
        shell.state.appearance = appearance;
        shell.set_whats_new(Some(next_release()));
        let mut window = Window::sized(1024.0, 700.0);
        window.frames(&mut shell, &mut session, 4);
        assert_eq!(shell.whats_new_shown(), Some("card"), "{appearance:?}");
        assert_eq!(
            call(&mut shell, &mut session, "ui.get", json!({}))["appearance"],
            if appearance == Appearance::Dark {
                "dark"
            } else {
                "light"
            }
        );
        places.push(shell.whats_new_hits().to_vec());
    }
    // The same places in both: only the colours differ.
    assert_eq!(places[0], places[1]);
}

#[test]
fn ui_set_opens_and_closes_the_notes_without_telling_the_host() {
    // Without notes there is nothing to open.
    let (mut shell, mut session, mut window) = started(None, 1100.0, 760.0);
    call(
        &mut shell,
        &mut session,
        "ui.set",
        json!({"whatsNew": {"card": true, "window": true, "rest": true}}),
    );
    window.frames(&mut shell, &mut session, 2);
    assert!(shell.state.whats_new.is_closed());
    assert_eq!(shell.whats_new_shown(), None);
    // With notes: an agent that shows a person around opens the card.
    let (mut shell, mut session, mut window) = started(Some(notes(Seen::Never)), 1100.0, 760.0);
    assert_eq!(shell.whats_new_shown(), None);
    call(
        &mut shell,
        &mut session,
        "ui.set",
        json!({"whatsNew": {"card": true, "rest": true}}),
    );
    window.frames(&mut shell, &mut session, 2);
    assert_eq!(shell.whats_new_shown(), Some("card"));
    assert!(shell.state.whats_new.rest);
    // Asked for both on the start screen, the card is the one shown.
    call(
        &mut shell,
        &mut session,
        "ui.set",
        json!({"whatsNew": {"window": true}}),
    );
    window.frames(&mut shell, &mut session, 2);
    assert_eq!(shell.whats_new_shown(), Some("card"));
    assert!(!shell.state.whats_new.window);
    // Closed by the agent, the person has not closed it: nothing is
    // remembered as seen.
    call(
        &mut shell,
        &mut session,
        "ui.set",
        json!({"whatsNew": {"card": false, "rest": false}}),
    );
    window.frames(&mut shell, &mut session, 2);
    assert_eq!(shell.whats_new_shown(), None);
    assert!(!shell.take_whats_new_closed());
    assert!(
        call(&mut shell, &mut session, "ui.get", json!({}))["state"]
            .get("whatsNew")
            .is_none()
    );
    // What it does not know is refused, and nothing changes.
    for bad in [
        json!({"whatsNew": {"bogus": true}}),
        json!({"whatsNew": {"card": "yes"}}),
        json!({"whatsNew": 3}),
    ] {
        let before = shell.state.clone();
        let refused = shell
            .handle_method(&mut session, "ui.set", Some(&bad))
            .unwrap();
        assert!(refused.is_err(), "{bad}");
        assert_eq!(shell.state, before, "{bad}");
    }
    // Taking the notes away closes what was open.
    call(
        &mut shell,
        &mut session,
        "ui.set",
        json!({"whatsNew": {"card": true}}),
    );
    shell.set_whats_new(None);
    window.frames(&mut shell, &mut session, 2);
    assert!(shell.state.whats_new.is_closed());
    assert_eq!(shell.whats_new_shown(), None);
}

/// What the card says is the changelog's text without its markup, and the
/// headings are plain words.
#[test]
fn what_the_card_says_is_text_a_person_can_read() {
    let sample = notes(Seen::Version(v("0.1.0")));
    let measured = &sample.results()[0];
    assert_eq!(measured.2.title, "A measured volume could be wrong.");
    assert_eq!(
        measured.2.text,
        "document.measure reported 10 mm³ too little; see the guide."
    );
    let real = next_release();
    for lines in [real.results(), real.added(), real.rest()] {
        for (_, _, entry) in lines {
            assert!(!entry.title.is_empty());
            for text in [&entry.title, &entry.text] {
                assert!(!text.contains("**"), "{text}");
                assert!(!text.contains('`'), "{text}");
                assert!(!text.contains("](http"), "{text}");
            }
        }
    }
    assert_eq!(MENU_ITEM, "What's new");
    assert_eq!(RESULTS_TITLE, "Results that may differ from before");
    assert_eq!(NEW_TITLE, "New");
    assert!(RESULTS_HINT.ends_with("check it again."));
}
