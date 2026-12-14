//! The agents panel's *Add 3DCraft to your AI tool* (2026-12-14): the AI
//! tool is chosen in a list, which is the UI state's `agentsPanel.client`
//! (`ui.set` chooses one too); the panel then shows that tool's text whole,
//! and its Copy copies exactly what is shown and says Copied for a moment.
//! Until then the panel showed Claude Code's command whatever was chosen
//! in its menu *Other clients*, whose items copied other text unseen (the
//! developer, 2026-12-14: "When I choose Other clients, the connect string
//! does not change").

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_engine::{Session, Workspace};
use craft3d_ui_egui::shell::agents::{
    OWN_PORT_ADVICE, appimage_advice, copy_again_advice, merge_advice, setup_advice,
    unzipped_advice,
};
use craft3d_ui_egui::shell::{AgentSetup, McpClient};
use craft3d_ui_egui::{AgentClient, AgentRoot, AgentsStatus, Shell};
use egui::{Event, Pos2, vec2};
use serde_json::json;

struct Window {
    ctx: egui::Context,
    time: f64,
    size: egui::Vec2,
    shapes: Vec<egui::epaint::ClippedShape>,
    /// What the frames put on the clipboard, in order.
    copied: Vec<String>,
}

impl Window {
    fn sized(width: f32, height: f32) -> Self {
        Self {
            ctx: egui::Context::default(),
            time: 0.0,
            size: vec2(width, height),
            shapes: Vec::new(),
            copied: Vec::new(),
        }
    }

    fn frame(&mut self, shell: &mut Shell, session: &mut Session, events: Vec<Event>) {
        self.time += 1.0 / 60.0;
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(Pos2::ZERO, self.size)),
            time: Some(self.time),
            events,
            ..Default::default()
        };
        let mut output = self.ctx.run_ui(input, |ui| shell.ui(ui, session));
        for command in &output.platform_output.commands {
            if let egui::OutputCommand::CopyText(text) = command {
                self.copied.push(text.clone());
            }
        }
        output.textures_delta.clear();
        self.shapes = output.shapes;
    }

    fn frames(&mut self, shell: &mut Shell, session: &mut Session, n: usize) {
        for _ in 0..n {
            self.frame(shell, session, Vec::new());
        }
    }

    fn click(&mut self, shell: &mut Shell, session: &mut Session, at: Pos2) {
        self.frame(shell, session, vec![Event::PointerMoved(at)]);
        let button = |pressed| Event::PointerButton {
            pos: at,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: egui::Modifiers::NONE,
        };
        self.frame(shell, session, vec![button(true)]);
        self.frame(shell, session, vec![button(false)]);
        self.frame(shell, session, Vec::new());
    }

    /// The texts the last frame painted, each whole as it was laid out.
    fn texts(&self) -> Vec<(String, egui::Rect)> {
        fn walk(shape: &egui::Shape, out: &mut Vec<(String, egui::Rect)>) {
            match shape {
                egui::Shape::Text(t) => out.push((
                    t.galley.text().to_string(),
                    t.galley.rect.translate(t.pos.to_vec2()),
                )),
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

    fn painted(&self, text: &str) -> bool {
        self.texts().iter().any(|(t, _)| t == text)
    }

    /// True when the last frame painted `text` as one piece, all of it:
    /// not cut at the edge with an ellipsis (a galley's text is the whole
    /// of what was laid out, also when only its start is shown).
    fn painted_whole(&self, text: &str) -> bool {
        fn walk(shape: &egui::Shape, text: &str) -> bool {
            match shape {
                egui::Shape::Text(t) => t.galley.text() == text && !t.galley.elided,
                egui::Shape::Vec(shapes) => shapes.iter().any(|s| walk(s, text)),
                _ => false,
            }
        }
        self.shapes.iter().any(|clipped| walk(&clipped.shape, text))
    }
}

fn on() -> AgentsStatus {
    AgentsStatus {
        available: true,
        allowed: true,
        port: Some(7990),
        work_folder: Some("/home/me/Documents/3DCraft".to_string()),
        document_folder: true,
        roots: vec![AgentRoot {
            path: "/home/me/Documents/3DCraft".to_string(),
            from: "chosen".to_string(),
            read: true,
            write: true,
        }],
        home: Some("/home/me".to_string()),
        ..AgentsStatus::default()
    }
}

/// A program in a folder with a space, as a Windows or macOS install has.
fn setup() -> AgentSetup {
    AgentSetup {
        cli: "/opt/3D Craft/craft3d-cli".to_string(),
        cli_prefix: Vec::new(),
        windows: false,
        cli_on_path: false,
        window: None,
    }
}

fn hit(shell: &Shell, name: &str) -> egui::Rect {
    shell
        .agents_popover_hits()
        .iter()
        .find(|(n, _)| n == name)
        .map(|(_, r)| *r)
        .unwrap_or_else(|| panic!("{name}: {:?}", shell.agents_popover_hits()))
}

fn open_popover(width: f32, height: f32) -> (Session, Shell, Window) {
    let mut session = Session::new(Workspace::none());
    session.execute("file.new", &json!({})).unwrap();
    let mut shell = Shell::new();
    shell.set_agent_setup(setup());
    shell.set_agents_status(on());
    shell.show_agents_popover(true);
    let mut window = Window::sized(width, height);
    window.frames(&mut shell, &mut session, 4);
    (session, shell, window)
}

/// For every AI tool: chosen over `ui.set`, the panel paints that tool's
/// text whole (one piece of text, not cut) and nothing of another tool's;
/// its Copy puts exactly that text on the clipboard, once, and then says
/// Copied; a moment later it says Copy again.
#[test]
fn the_panel_shows_and_copies_the_text_of_the_tool_chosen() {
    // Tall enough for the longest text without the popover scrolling.
    let (mut session, mut shell, mut window) = open_popover(1400.0, 1200.0);
    let all: Vec<String> = McpClient::ALL
        .iter()
        .map(|client| setup().client_setup(*client).text)
        .collect();
    for client in McpClient::ALL {
        shell
            .handle_method(
                &mut session,
                "ui.set",
                Some(&json!({"agentsPanel": {"client": client.name()}})),
            )
            .unwrap()
            .unwrap();
        window.frames(&mut shell, &mut session, 3);
        assert_eq!(shell.state.agents_panel.client, client);
        let shown = setup().client_setup(client);
        assert!(
            window.painted_whole(&shown.text),
            "{client:?}: {} is not painted whole; painted: {:#?}",
            shown.text,
            window.texts()
        );
        assert!(window.painted(&shown.place), "{client:?}: {}", shown.place);
        // Under JSON, how it goes into a file that holds other settings
        // already, or the object of servers (2026-12-14, the review: only
        // the second was said).
        match shown.servers_key {
            Some(key) => {
                let advice = merge_advice(key);
                assert!(advice.contains("outer { and }"), "{advice}");
                assert!(window.painted(&advice), "{client:?}: {advice}");
            }
            None => assert!(
                !window.texts().iter().any(|(t, _)| t.contains("outer {")),
                "{client:?}"
            ),
        }
        // Its name in the list's field.
        assert!(window.painted(client.label()), "{client:?}");
        // No other tool's text (three tools share one JSON).
        for text in all.iter().filter(|text| **text != shown.text) {
            assert!(!window.painted(text), "{client:?} shows {text}");
        }
        window.copied.clear();
        let copy = hit(&shell, "copy-connect");
        window.click(&mut shell, &mut session, copy.center());
        assert_eq!(window.copied, [shown.text.as_str()], "{client:?}");
        assert!(window.painted("Copied"), "{client:?}: no Copied after Copy");
        // A moment later: Copy again.
        window.frames(&mut shell, &mut session, 120);
        assert!(!window.painted("Copied"), "{client:?}: Copied stays");
        assert!(window.painted("Copy"), "{client:?}");
        assert!(
            shell.state.dialogs.agents,
            "{client:?}: the popover stays open"
        );
    }
}

/// The list chooses the tool as `ui.set` does, on a laptop's window and a
/// small one: the popover stays open (a click on the list, an area of its
/// own, is not a click outside it), the panel shows the tool's text, and
/// `ui.get` reads the choice.
#[test]
fn choosing_a_tool_in_the_list_changes_what_the_panel_shows() {
    for (width, height) in [(1400.0, 900.0), (1024.0, 700.0)] {
        choose_in_the_list(width, height);
    }
}

fn choose_in_the_list(width: f32, height: f32) {
    let (mut session, mut shell, mut window) = open_popover(width, height);
    let claude = setup().client_setup(McpClient::ClaudeCode);
    assert!(window.painted(&claude.text));
    let got = shell
        .handle_method(&mut session, "ui.get", None)
        .unwrap()
        .unwrap();
    assert!(got["state"].get("agentsPanel").is_none(), "the default");
    for client in [McpClient::Cursor, McpClient::Stdio, McpClient::Zed] {
        let list = hit(&shell, "agent-client");
        window.click(&mut shell, &mut session, list.center());
        window.frames(&mut shell, &mut session, 2);
        let item = window
            .texts()
            .into_iter()
            .filter(|(text, _)| text == client.label())
            .map(|(_, rect)| rect)
            .find(|rect| !rect.intersects(list))
            .unwrap_or_else(|| panic!("{client:?} is not in the open list"));
        window.click(&mut shell, &mut session, item.center());
        window.frames(&mut shell, &mut session, 2);
        assert_eq!(shell.state.agents_panel.client, client);
        assert!(shell.state.dialogs.agents, "{client:?}: the popover closed");
        let shown = setup().client_setup(client);
        assert!(window.painted_whole(&shown.text), "{client:?}");
        assert!(!window.painted(&claude.text), "{client:?}");
        let got = shell
            .handle_method(&mut session, "ui.get", None)
            .unwrap()
            .unwrap();
        assert_eq!(got["state"]["agentsPanel"]["client"], client.name());
    }
    // A name the panel does not offer is refused and changes nothing.
    assert!(
        shell
            .handle_method(
                &mut session,
                "ui.set",
                Some(&json!({"agentsPanel": {"client": "notepad"}})),
            )
            .unwrap()
            .is_err()
    );
    assert_eq!(shell.state.agents_panel.client, McpClient::Zed);
}

/// The panel says how to add 3DCraft to every AI tool at once
/// (`craft3d-cli mcp setup`, by the program the configurations start) and
/// copies that line too; the start screen's panel is the same.
#[test]
fn the_panel_offers_mcp_setup_for_every_tool_at_once() {
    let (mut session, mut shell, mut window) = open_popover(1400.0, 1000.0);
    let line = setup().setup_command();
    assert_eq!(line, "'/opt/3D Craft/craft3d-cli' mcp setup");
    assert!(window.painted_whole(&line), "{:#?}", window.texts());
    // What it does, and where --dry-run goes; no shell named.
    let advice = setup_advice(&setup());
    assert!(window.painted(&advice));
    assert!(!advice.contains("PowerShell"), "{advice}");
    assert!(!advice.contains("open a new one"), "{advice}");
    let copy = hit(&shell, "copy-setup");
    window.copied.clear();
    window.click(&mut shell, &mut session, copy.center());
    assert_eq!(window.copied, [line.as_str()]);
    // The start screen: the same controls.
    let mut session = Session::new(Workspace::none());
    let mut shell = Shell::new();
    shell.set_agent_setup(setup());
    shell.set_agents_status(on());
    let mut window = Window::sized(1400.0, 1600.0);
    window.frames(&mut shell, &mut session, 4);
    for name in ["agent-client", "copy-connect", "copy-setup"] {
        assert!(
            shell.start_hits().iter().any(|(n, _)| n == name),
            "{name}: {:?}",
            shell.start_hits()
        );
    }
    assert!(window.painted_whole(&line));
    assert!(window.painted_whole(&setup().claude_command()));
}

/// The popover is as tall as its text at once when that grows: another AI
/// tool's JSON in place of Claude Code's line, then an agent that
/// connects. Every control lies above the pill two frames later (until
/// 2026-12-14 the popover's scroll area kept to the height of the frame
/// before, so the popover grew a few points a frame and its last controls
/// were out of sight meanwhile).
#[test]
fn the_popover_grows_with_its_text_at_once() {
    let (mut session, mut shell, mut window) = open_popover(1400.0, 900.0);
    let pill = shell.agents_pill_rect().unwrap();
    let above_the_pill = |shell: &Shell, what: &str| {
        let hits = shell.agents_popover_hits();
        assert!(!hits.is_empty(), "{what}");
        for (name, rect) in hits {
            assert!(
                rect.bottom() <= pill.top() + 0.5 && rect.top() >= 0.0,
                "{what}: {name} at {rect:?}, the pill at {pill:?}"
            );
        }
    };
    above_the_pill(&shell, "Claude Code");
    for client in ["cursor", "zed"] {
        shell
            .handle_method(
                &mut session,
                "ui.set",
                Some(&json!({"agentsPanel": {"client": client}})),
            )
            .unwrap()
            .unwrap();
        window.frames(&mut shell, &mut session, 2);
        above_the_pill(&shell, client);
    }
    shell.set_agents_status(AgentsStatus {
        clients: vec![AgentClient {
            name: "Claude Code".to_string(),
            since_ms: 1,
            last_command: None,
            last_ms: 0,
            cwd: None,
            key: Some("MCP bridge (process 7)".to_string()),
        }],
        ..on()
    });
    window.frames(&mut shell, &mut session, 2);
    above_the_pill(&shell, "an agent connected");
    assert!(
        shell
            .agents_popover_hits()
            .iter()
            .any(|(name, _)| name == "disconnect-all")
    );
}

/// The popover with agents on and `setup`, at 1400 x 1200 (tall enough
/// for every text without scrolling).
fn popover_with(setup: AgentSetup) -> (Session, Shell, Window) {
    let mut session = Session::new(Workspace::none());
    session.execute("file.new", &json!({})).unwrap();
    let mut shell = Shell::new();
    shell.set_agent_setup(setup);
    shell.set_agents_status(on());
    shell.show_agents_popover(true);
    let mut window = Window::sized(1400.0, 1200.0);
    window.frames(&mut shell, &mut session, 4);
    (session, shell, window)
}

/// On Windows the `mcp setup` line runs in the shell a person opens
/// (2026-12-14, the review: a quoted path first on a line is an expression
/// in PowerShell, which then stops at `mcp`). Installed by the MSI, whose
/// folder is on the PATH: `craft3d-cli mcp setup`, which PowerShell and
/// Command Prompt both run. A copy elsewhere, in a folder with a space:
/// PowerShell's `& "…" mcp setup`, and the sentence says so and how Command
/// Prompt takes it. Neither was tried on a real Windows.
#[test]
fn on_windows_the_setup_line_runs_in_the_shell_it_names() {
    let installed = AgentSetup {
        cli: r"C:\Program Files\3DCraft\craft3d-cli.exe".to_string(),
        cli_prefix: Vec::new(),
        windows: true,
        cli_on_path: true,
        window: None,
    };
    let (mut session, mut shell, mut window) = popover_with(installed.clone());
    let line = installed.setup_command();
    assert_eq!(line, "craft3d-cli mcp setup");
    assert!(window.painted_whole(&line), "{:#?}", window.texts());
    // It relies on the installer's PATH, which a terminal open from before
    // the installation does not know (the second look's S2).
    let advice = setup_advice(&installed);
    assert!(
        advice.ends_with(
            " If the terminal says it does not know craft3d-cli, close it and open a new one: it was open before 3DCraft was installed."
        ),
        "{advice}"
    );
    assert!(!advice.contains("PowerShell"), "{advice}");
    assert!(window.painted(&advice));
    window.copied.clear();
    let copy = hit(&shell, "copy-setup");
    window.click(&mut shell, &mut session, copy.center());
    assert_eq!(window.copied, [line.as_str()]);
    // The tool's own text keeps the path, quoted as an argument.
    assert!(
        installed
            .claude_command()
            .contains(r#"-- "C:\Program Files\3DCraft\craft3d-cli.exe" mcp --bridge"#)
    );
    let portable = AgentSetup {
        cli: r"C:\Users\me\Downloads\3DCraft 0.4.0\craft3d-cli.exe".to_string(),
        cli_on_path: false,
        ..installed
    };
    let (mut session, mut shell, mut window) = popover_with(portable.clone());
    let line = portable.setup_command();
    assert_eq!(
        line,
        r#"& "C:\Users\me\Downloads\3DCraft 0.4.0\craft3d-cli.exe" mcp setup"#
    );
    assert!(window.painted_whole(&line), "{:#?}", window.texts());
    let advice = setup_advice(&portable);
    assert!(
        advice.contains("PowerShell") && advice.contains("Command Prompt"),
        "{advice}"
    );
    assert!(!advice.contains("open a new one"), "{advice}");
    assert!(window.painted(&advice));
    window.copied.clear();
    let copy = hit(&shell, "copy-setup");
    window.click(&mut shell, &mut session, copy.center());
    assert_eq!(window.copied, [line.as_str()]);
}

/// A window started with a port and token file of its own: the tools'
/// texts name them, and the `mcp setup` line, which writes the plain bridge
/// that finds windows by discovery and never this one, is not offered
/// (2026-12-14, the review).
#[test]
fn a_window_with_its_own_port_offers_no_setup_line() {
    let own = AgentSetup {
        window: Some((7911, "/home/me/my token".to_string())),
        ..setup()
    };
    let (_session, shell, window) = popover_with(own.clone());
    let shown = own.client_setup(McpClient::ClaudeCode);
    assert!(
        shown.text.contains("--control-token-file"),
        "{}",
        shown.text
    );
    assert!(window.painted_whole(&shown.text));
    assert!(!window.painted(&own.setup_command()));
    assert!(!window.painted(&setup_advice(&own)));
    // A sentence in its place, so the person knows why and what to do
    // (the second look's S11).
    assert!(window.painted(OWN_PORT_ADVICE), "{:#?}", window.texts());
    let (_session, _shell, window) = popover_with(setup());
    assert!(!window.painted(OWN_PORT_ADVICE));
    assert!(
        shell
            .agents_popover_hits()
            .iter()
            .all(|(name, _)| name != "copy-setup"),
        "{:?}",
        shell.agents_popover_hits()
    );
    assert!(
        shell
            .agents_popover_hits()
            .iter()
            .any(|(name, _)| name == "copy-connect")
    );
}

/// The AppImage's file name holds its version: the panel says to copy the
/// text again after an update (2026-12-14, the review). Not said for a
/// program installed under a name of its own.
#[test]
fn the_appimage_says_to_copy_again_after_an_update() {
    let appimage = AgentSetup {
        cli: "/home/me/Apps/3DCraft-0.4.0-x86_64.AppImage".to_string(),
        cli_prefix: vec!["cli".to_string()],
        ..setup()
    };
    let (_session, _shell, window) = popover_with(appimage.clone());
    assert!(
        window.painted(&appimage_advice(true)),
        "{:#?}",
        window.texts()
    );
    let (_session, _shell, window) = popover_with(setup());
    assert!(!window.painted(&appimage_advice(true)));
    assert!(!window.painted(&appimage_advice(false)));
    // With a window of its own there is no line below to run again.
    let own = AgentSetup {
        window: Some((7911, "/home/me/my token".to_string())),
        ..appimage
    };
    let (_session, _shell, window) = popover_with(own);
    assert!(window.painted(&appimage_advice(false)));
}

/// A Windows copy that is not the installer's, such as the zip's, whose
/// folder holds its version: the panel says to copy the text again after
/// unzipping a newer 3DCraft, as for the AppImage (2026-12-14, the second
/// look's S8). Not said for the installer's copy, which an update keeps
/// where it is, nor elsewhere than on Windows.
#[test]
fn the_windows_zip_says_to_copy_again_after_an_update() {
    let unzipped = AgentSetup {
        cli: r"C:\Users\me\Downloads\3dcraft-0.4.0-x86_64-windows\craft3d-cli.exe".to_string(),
        cli_prefix: Vec::new(),
        windows: true,
        cli_on_path: false,
        window: None,
    };
    assert_eq!(copy_again_advice(&unzipped), Some(unzipped_advice(true)));
    let (_session, _shell, window) = popover_with(unzipped.clone());
    assert!(
        window.painted(&unzipped_advice(true)),
        "{:#?}",
        window.texts()
    );
    assert!(!window.painted(&appimage_advice(true)));
    let installed = AgentSetup {
        cli: r"C:\Program Files\3DCraft\craft3d-cli.exe".to_string(),
        cli_on_path: true,
        ..unzipped.clone()
    };
    assert_eq!(copy_again_advice(&installed), None);
    let (_session, _shell, window) = popover_with(installed);
    assert!(!window.painted(&unzipped_advice(true)));
    assert!(!window.painted(&unzipped_advice(false)));
    assert_eq!(copy_again_advice(&setup()), None);
    let (_session, _shell, window) = popover_with(setup());
    assert!(!window.painted(&unzipped_advice(true)));
    // With a window of its own there is no line below to run again.
    let own = AgentSetup {
        window: Some((7911, r"C:\Users\me\my token".to_string())),
        ..unzipped
    };
    let (_session, _shell, window) = popover_with(own);
    assert!(window.painted(&unzipped_advice(false)));
}
