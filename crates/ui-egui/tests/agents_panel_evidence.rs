//! Pictures of the agents panel for a UX review (2026-12-14): the start
//! screen's panel and the popover over the agents pill, with agents off and
//! on, with the list of AI tools open, after choosing one, after Copy, and
//! on a phone. Painted by egui's own wgpu renderer into a texture and
//! printed as `EVIDENCE <name> <k> <base64>` pieces of a PNG, as
//! `ui_audit_evidence` does; what each Copy put on the clipboard is printed
//! as a `COPIED <name>` line. Written against the public API both the
//! panel before 2026-12-14 (its menu *Other clients*) and after (its list
//! of AI tools) have, so the same file pictures both. Without a graphics
//! adapter it says so and passes: it only shows.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_engine::changelog::{Changelog, Seen, Version};
use craft3d_engine::{Session, Workspace};
use craft3d_ui_egui::direct::headless_render_state;
use craft3d_ui_egui::shell::{AgentSetup, EXAMPLES, RecentFiles, WhatsNew, run_example};
use craft3d_ui_egui::{AgentRoot, AgentsStatus, Shell};
use egui::{Event, PointerButton, Pos2, vec2};
use egui_wgpu::wgpu;
use serde_json::json;

/// Paints `jobs` into a texture of `size` and reads it back as a PNG.
fn picture(
    state: &egui_wgpu::RenderState,
    jobs: &[egui::ClippedPrimitive],
    size: [u32; 2],
) -> Vec<u8> {
    let mut renderer = state.renderer.write();
    let screen = egui_wgpu::ScreenDescriptor {
        size_in_pixels: size,
        pixels_per_point: 1.0,
    };
    let target = state.device.create_texture(&wgpu::TextureDescriptor {
        label: None,
        size: wgpu::Extent3d {
            width: size[0],
            height: size[1],
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: state.target_format,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
        view_formats: &[],
    });
    let view = target.create_view(&wgpu::TextureViewDescriptor::default());
    let mut encoder = state
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor::default());
    let mut commands =
        renderer.update_buffers(&state.device, &state.queue, &mut encoder, jobs, &screen);
    {
        let mut pass = encoder
            .begin_render_pass(&wgpu::RenderPassDescriptor {
                label: None,
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &view,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: None,
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            })
            .forget_lifetime();
        renderer.render(&mut pass, jobs, &screen);
    }
    let row = size[0] * 4;
    let padded = row.div_ceil(256) * 256;
    let buffer = state.device.create_buffer(&wgpu::BufferDescriptor {
        label: None,
        size: u64::from(padded * size[1]),
        usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
        mapped_at_creation: false,
    });
    encoder.copy_texture_to_buffer(
        target.as_image_copy(),
        wgpu::TexelCopyBufferInfo {
            buffer: &buffer,
            layout: wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(padded),
                rows_per_image: Some(size[1]),
            },
        },
        wgpu::Extent3d {
            width: size[0],
            height: size[1],
            depth_or_array_layers: 1,
        },
    );
    commands.push(encoder.finish());
    state.queue.submit(commands);
    let slice = buffer.slice(..);
    slice.map_async(wgpu::MapMode::Read, |_| {});
    state
        .device
        .poll(wgpu::PollType::wait_indefinitely())
        .unwrap();
    let data = slice.get_mapped_range().unwrap();
    let mut rgb = Vec::with_capacity((size[0] * size[1] * 3) as usize);
    let bgra = matches!(
        state.target_format,
        wgpu::TextureFormat::Bgra8Unorm | wgpu::TextureFormat::Bgra8UnormSrgb
    );
    for y in 0..size[1] {
        let start = (y * padded) as usize;
        for pixel in data[start..start + row as usize].chunks(4) {
            if bgra {
                rgb.extend([pixel[2], pixel[1], pixel[0]]);
            } else {
                rgb.extend(&pixel[..3]);
            }
        }
    }
    craft3d_render::encode_png(size[0], size[1], &rgb).unwrap()
}

fn base64(bytes: &[u8]) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(bytes.len().div_ceil(3) * 4);
    for chunk in bytes.chunks(3) {
        let b = [
            chunk[0],
            chunk.get(1).copied().unwrap_or(0),
            chunk.get(2).copied().unwrap_or(0),
        ];
        let n = (u32::from(b[0]) << 16) | (u32::from(b[1]) << 8) | u32::from(b[2]);
        for k in 0..4 {
            if k <= chunk.len() {
                out.push(TABLE[((n >> (18 - 6 * k)) & 63) as usize] as char);
            } else {
                out.push('=');
            }
        }
    }
    out
}

/// One window of `size` points, painted on `state`'s device.
struct Window<'a> {
    state: &'a egui_wgpu::RenderState,
    ctx: egui::Context,
    time: f64,
    size: [u32; 2],
    jobs: Vec<egui::ClippedPrimitive>,
    /// What the last frame painted, for its texts and their places.
    shapes: Vec<egui::epaint::ClippedShape>,
    /// What the last frames put on the clipboard.
    copied: Vec<String>,
}

impl Window<'_> {
    fn frame(&mut self, shell: &mut Shell, session: &mut Session, events: Vec<Event>) {
        self.time += 1.0 / 30.0;
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                Pos2::ZERO,
                vec2(self.size[0] as f32, self.size[1] as f32),
            )),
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
        let mut renderer = self.state.renderer.write();
        for (id, deltas) in &output.textures_delta.set {
            for delta in deltas {
                renderer.update_texture(&self.state.device, &self.state.queue, *id, delta);
            }
        }
        for id in &output.textures_delta.free {
            renderer.free_texture(id);
        }
        output.textures_delta.clear();
        self.shapes = output.shapes.clone();
        self.jobs = self.ctx.tessellate(output.shapes, output.pixels_per_point);
    }

    fn frames(&mut self, shell: &mut Shell, session: &mut Session, n: usize) {
        for _ in 0..n {
            self.frame(shell, session, Vec::new());
        }
    }

    fn click(&mut self, shell: &mut Shell, session: &mut Session, at: Pos2) {
        let press = |pressed| Event::PointerButton {
            pos: at,
            button: PointerButton::Primary,
            pressed,
            modifiers: egui::Modifiers::NONE,
        };
        for events in [
            vec![Event::PointerMoved(at)],
            vec![press(true)],
            vec![press(false)],
            vec![Event::PointerMoved(Pos2::new(1.0, 1.0))],
        ] {
            self.frame(shell, session, events);
        }
    }

    fn scroll(&mut self, shell: &mut Shell, session: &mut Session, at: Pos2, dy: f32) {
        self.frame(shell, session, vec![Event::PointerMoved(at)]);
        self.frame(
            shell,
            session,
            vec![Event::MouseWheel {
                unit: egui::MouseWheelUnit::Point,
                delta: vec2(0.0, dy),
                phase: egui::TouchPhase::Move,
                modifiers: egui::Modifiers::NONE,
            }],
        );
        self.frames(shell, session, 30);
    }

    /// Where the last frame painted `text` as one piece of text.
    fn text_at(&self, text: &str) -> Option<egui::Rect> {
        fn walk(shape: &egui::Shape, text: &str, out: &mut Option<egui::Rect>) {
            match shape {
                egui::Shape::Text(t) if t.galley.text() == text => {
                    *out = Some(t.galley.rect.translate(t.pos.to_vec2()));
                }
                egui::Shape::Vec(shapes) => shapes.iter().for_each(|s| walk(s, text, out)),
                _ => {}
            }
        }
        let mut out = None;
        for clipped in &self.shapes {
            walk(&clipped.shape, text, &mut out);
        }
        out
    }

    fn show(&self, name: &str) {
        let png = picture(self.state, &self.jobs, self.size);
        let name = format!("{name}-{}x{}", self.size[0], self.size[1]);
        let text = base64(&png);
        for (k, piece) in text.as_bytes().chunks(2000).enumerate() {
            println!("EVIDENCE {name} {k} {}", String::from_utf8_lossy(piece));
        }
    }

    fn report_copied(&mut self, name: &str) {
        for text in self.copied.drain(..) {
            println!("COPIED {name}: {}", text.replace('\n', "\\n"));
        }
    }
}

fn set(shell: &mut Shell, session: &mut Session, params: serde_json::Value) {
    shell
        .handle_method(session, "ui.set", Some(&params))
        .unwrap()
        .unwrap_or_else(|e| panic!("ui.set {params}: {e}"));
}

/// Agents on, nobody connected, the work folder in the documents.
fn on() -> AgentsStatus {
    AgentsStatus {
        available: true,
        allowed: true,
        port: Some(7878),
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

fn hit(hits: &[(String, egui::Rect)], names: &[&str]) -> Option<egui::Rect> {
    names
        .iter()
        .find_map(|name| hits.iter().find(|(n, _)| n == name).map(|(_, r)| *r))
}

/// The panel's controls as the last frame placed them: the popover's when
/// it is open, else the start screen's.
fn hits(shell: &Shell) -> Vec<(String, egui::Rect)> {
    if shell.agents_popover_hits().is_empty() {
        shell.start_hits().to_vec()
    } else {
        shell.agents_popover_hits().to_vec()
    }
}

/// The list of AI tools (after 2026-12-14) or the menu Other clients
/// (before), opened; the entry for Cursor chosen; then the panel's main
/// Copy clicked.
fn choose_cursor_and_copy(w: &mut Window, shell: &mut Shell, session: &mut Session, name: &str) {
    let Some(opener) = hit(&hits(shell), &["agent-client", "other-clients"]) else {
        println!("{name}: no list of AI tools and no Other clients");
        return;
    };
    w.click(shell, session, opener.center());
    w.frames(shell, session, 4);
    w.show(&format!("{name}-list-open"));
    match ["Cursor (Grok Build)", "Copy for Cursor"]
        .iter()
        .find_map(|label| w.text_at(label))
    {
        Some(item) => {
            w.click(shell, session, item.center());
            w.frames(shell, session, 4);
            w.report_copied(&format!("{name}-chose-cursor"));
            println!(
                "{name}: after choosing Cursor the popover is {}",
                if shell.state.dialogs.agents {
                    "open"
                } else {
                    "closed"
                }
            );
            w.show(&format!("{name}-chose-cursor"));
        }
        None => println!("{name}: Cursor not found in the list"),
    }
    // Opened again if choosing closed it, then the main Copy.
    if hits(shell).is_empty() || (!shell.state.dialogs.agents && name.starts_with("popover")) {
        set(shell, session, json!({"dialogs": {"agents": true}}));
        w.frames(shell, session, 4);
    }
    if let Some(copy) = hit(&hits(shell), &["copy-connect", "copy-command"]) {
        w.click(shell, session, copy.center());
        w.frames(shell, session, 2);
        w.report_copied(&format!("{name}-copy"));
        w.show(&format!("{name}-after-copy"));
    }
}

// Pictures only: run with
// `cargo test -p craft3d-ui-egui --test agents_panel_evidence -- --ignored --nocapture`.
#[test]
#[ignore = "prints pictures of the agents panel for a person to look at; run with --ignored"]
fn the_agents_panel_in_pictures() {
    let state = match headless_render_state() {
        Ok(state) => state,
        Err(e) => {
            println!("no graphics adapter, no pictures: {e}");
            return;
        }
    };
    let setup = AgentSetup {
        cli: "/home/me/.local/bin/craft3d-cli".to_string(),
        cli_prefix: Vec::new(),
        windows: false,
        cli_on_path: false,
        window: None,
    };
    let window = |state, size| Window {
        state,
        ctx: egui::Context::default(),
        time: 0.0,
        size,
        jobs: Vec::new(),
        shapes: Vec::new(),
        copied: Vec::new(),
    };
    // The start screen, tall enough to show its panel without scrolling.
    for (name, status) in [
        (
            "start-off",
            AgentsStatus {
                available: true,
                ..AgentsStatus::default()
            },
        ),
        ("start-on", on()),
    ] {
        let mut session = Session::new(Workspace::none());
        let mut shell = Shell::new();
        shell.attach_gpu(&state).unwrap();
        shell.set_agent_setup(setup.clone());
        shell.set_agents_status(status);
        let mut w = window(&state, [1400, 1500]);
        w.frames(&mut shell, &mut session, 6);
        w.show(name);
        if name == "start-on" {
            choose_cursor_and_copy(&mut w, &mut shell, &mut session, name);
        }
    }
    // The popover over the pill, on a laptop's window and on a phone.
    for size in [[1400, 900], [390, 844]] {
        for (name, status) in [
            (
                "popover-off",
                AgentsStatus {
                    available: true,
                    ..AgentsStatus::default()
                },
            ),
            ("popover-on", on()),
        ] {
            let mut session = Session::new(Workspace::none());
            session.execute("file.new", &json!({})).unwrap();
            session
                .execute("feature.block", &json!({"size": [40, 20, 10]}))
                .unwrap();
            let mut shell = Shell::new();
            shell.attach_gpu(&state).unwrap();
            shell.set_agent_setup(setup.clone());
            shell.set_agents_status(status);
            let mut w = window(&state, size);
            w.frames(&mut shell, &mut session, 3);
            set(
                &mut shell,
                &mut session,
                json!({"dialogs": {"agents": true}}),
            );
            w.frames(&mut shell, &mut session, 6);
            w.show(name);
            if name == "popover-on" {
                choose_cursor_and_copy(&mut w, &mut shell, &mut session, name);
                // The popover scrolled to its end.
                let middle = hits(&shell)
                    .iter()
                    .find(|(n, _)| n == "agents-switch")
                    .map(|(_, r)| r.center());
                if let Some(at) = middle {
                    w.scroll(&mut shell, &mut session, at, -600.0);
                    w.show("popover-on-scrolled");
                }
                // An agent connects while the popover is open, four
                // minutes ago by the agents' clock.
                let since = 1_765_700_000_000;
                shell.set_agents_clock(Some(since + 240_000));
                shell.set_agents_status(AgentsStatus {
                    clients: vec![craft3d_ui_egui::AgentClient {
                        name: "Claude Code".to_string(),
                        since_ms: since,
                        last_command: Some("feature.fillet".to_string()),
                        last_ms: since + 200_000,
                        cwd: None,
                        key: Some("MCP bridge (process 7)".to_string()),
                    }],
                    ..on()
                });
                w.frames(&mut shell, &mut session, 3);
                w.show("popover-connected");
            }
        }
    }
    // On Windows: installed by the MSI (its folder on the PATH), and a copy
    // unpacked into a folder with a space (PowerShell's `&` form).
    for (name, cli, on_path) in [
        (
            "popover-on-windows-installed",
            r"C:\Program Files\3DCraft\craft3d-cli.exe",
            true,
        ),
        (
            "popover-on-windows-portable",
            r"C:\Users\me\Downloads\3DCraft 0.4.0\craft3d-cli.exe",
            false,
        ),
    ] {
        let mut session = Session::new(Workspace::none());
        session.execute("file.new", &json!({})).unwrap();
        session
            .execute("feature.block", &json!({"size": [40, 20, 10]}))
            .unwrap();
        let mut shell = Shell::new();
        shell.attach_gpu(&state).unwrap();
        shell.set_agent_setup(AgentSetup {
            cli: cli.to_string(),
            cli_prefix: Vec::new(),
            windows: true,
            cli_on_path: on_path,
            window: None,
        });
        shell.set_agents_status(AgentsStatus {
            work_folder: Some(r"C:\Users\me\Documents\3DCraft".to_string()),
            roots: vec![AgentRoot {
                path: r"C:\Users\me\Documents\3DCraft".to_string(),
                from: "chosen".to_string(),
                read: true,
                write: true,
            }],
            home: Some(r"C:\Users\me".to_string()),
            ..on()
        });
        let mut w = window(&state, [1400, 900]);
        w.frames(&mut shell, &mut session, 3);
        set(
            &mut shell,
            &mut session,
            json!({"dialogs": {"agents": true}}),
        );
        w.frames(&mut shell, &mut session, 6);
        w.show(name);
    }
    // The guide's picture (docs/guide/images/agent-panel.png): the Steel
    // bookend example open, agents allowed, the popover over the pill, as
    // the picture before it was made by `window_picture` (painted the same
    // way, by egui's wgpu renderer into a texture).
    if let Some(bookend) = EXAMPLES.iter().find(|e| e.id == "steel-bookend") {
        let mut session = Session::new(Workspace::none());
        let opened = run_example(&mut session, bookend);
        let mut shell = Shell::new();
        shell.attach_gpu(&state).unwrap();
        shell.example_opened(&opened);
        shell.set_agent_setup(AgentSetup {
            cli: "/home/you/.local/bin/craft3d-cli".to_string(),
            ..setup.clone()
        });
        shell.set_agents_status(AgentsStatus {
            work_folder: Some("/home/you/Documents/3DCraft".to_string()),
            roots: vec![AgentRoot {
                path: "/home/you/Documents/3DCraft".to_string(),
                from: "chosen".to_string(),
                read: true,
                write: true,
            }],
            home: Some("/home/you".to_string()),
            ..on()
        });
        let mut w = window(&state, [1400, 900]);
        w.frames(&mut shell, &mut session, 4);
        set(
            &mut shell,
            &mut session,
            json!({"dialogs": {"agents": true}}),
        );
        w.frames(&mut shell, &mut session, 8);
        w.show("guide-agent-panel");
    }
}

// Pictures only: run with `cargo test -p craft3d-ui-egui --test
// agents_panel_evidence -- --ignored --nocapture the_guides_start_screen`.
/// The guide's first picture (docs/guide/images/start-screen.png,
/// 2026-12-15): the whole start screen at 1400 × 1180, tall enough for the
/// whole agent panel, which has grown since; and at 1400 × 960, the size
/// of the picture before it (taken 2026-11-11 from the 0.1.0 window),
/// where the screen now scrolls. Agents allowed, with a made-up home;
/// three recent files with made-up names, changed 3 h, a day and 4 days
/// ago; the release's notes already seen, so no card *New in*.
#[test]
#[ignore = "prints the guide's start screen for a person to look at; run with --ignored"]
fn the_guides_start_screen_in_pictures() {
    let state = match headless_render_state() {
        Ok(state) => state,
        Err(e) => {
            println!("no graphics adapter, no pictures: {e}");
            return;
        }
    };
    // The recent files: they exist (a missing one is drawn greyed), in a
    // folder of the test's own.
    let dir = std::env::temp_dir()
        .join(format!("craft3d-guide-start-{}", std::process::id()))
        .join("Documents")
        .join("3DCraft");
    std::fs::create_dir_all(&dir).unwrap();
    let now = std::time::SystemTime::now();
    let mut recent = RecentFiles::default();
    for (name, age) in [
        ("cable-clip.3dcraft", 4 * 86_400 + 3_600),
        ("lamp-arm.3dcraft", 86_400 + 7_200),
        ("shelf-bracket.3dcraft", 3 * 3_600 + 600),
    ] {
        let path = dir.join(name);
        let file = std::fs::File::create(&path).unwrap();
        file.set_modified(now - std::time::Duration::from_secs(age))
            .unwrap();
        recent.note(path.to_str().unwrap());
    }
    // The notes of the version running, seen: Help › What's new offers
    // them, the start screen shows no card.
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../CHANGELOG.md");
    let text = std::fs::read_to_string(path).unwrap();
    let version = craft3d_engine::VERSION;
    let from = text.find(&format!("## [{version}]")).unwrap();
    let changelog = Changelog::parse(&text[from..]).unwrap();
    let running = Version::parse(version).unwrap();
    let notes = WhatsNew::for_start(&changelog, running, Seen::Version(running)).unwrap();
    assert!(!notes.offered);
    for (name, size) in [
        ("guide-start-screen", [1400, 960]),
        ("guide-start-screen", [1400, 1180]),
    ] {
        let mut session = Session::new(Workspace::none());
        let mut shell = Shell::new();
        shell.attach_gpu(&state).unwrap();
        shell.set_recent_files(recent.clone());
        shell.set_whats_new(Some(notes.clone()));
        shell.set_agent_setup(AgentSetup {
            cli: "/home/you/.local/bin/craft3d-cli".to_string(),
            cli_prefix: Vec::new(),
            windows: false,
            cli_on_path: false,
            window: None,
        });
        shell.set_agents_status(AgentsStatus {
            work_folder: Some("/home/you/Documents/3DCraft".to_string()),
            roots: vec![AgentRoot {
                path: "/home/you/Documents/3DCraft".to_string(),
                from: "chosen".to_string(),
                read: true,
                write: true,
            }],
            home: Some("/home/you".to_string()),
            ..on()
        });
        let mut w = Window {
            state: &state,
            ctx: egui::Context::default(),
            time: 0.0,
            size,
            jobs: Vec::new(),
            shapes: Vec::new(),
            copied: Vec::new(),
        };
        w.frames(&mut shell, &mut session, 8);
        println!(
            "START {name}: version {version} painted: {} | New in painted: {} | recent: {:?} | the tool's Copy at: {:?} | How it works at: {:?}",
            w.text_at(&format!("Version {version}")).is_some(),
            w.text_at(&format!("New in {version}")).is_some(),
            [
                "shelf-bracket.3dcraft",
                "lamp-arm.3dcraft",
                "cable-clip.3dcraft",
                "3 h ago",
                "yesterday",
                "4 days ago"
            ]
            .iter()
            .map(|t| (*t, w.text_at(t).is_some()))
            .collect::<Vec<_>>(),
            // Copy command until 2026-12-14 (the review's S7: the old name
            // always printed false).
            shell
                .start_hits()
                .iter()
                .find(|(n, _)| n == "copy-connect")
                .map(|(_, r)| *r),
            w.text_at("How it works"),
        );
        w.show(name);
    }
    std::fs::remove_dir_all(dir.parent().unwrap().parent().unwrap()).ok();
}
