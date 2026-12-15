//! Where the start screen's fold falls on the agents panel (2026-12-15):
//! agents allowed and Claude Code chosen (the first of the list of AI
//! tools, and before 2026-12-14 the only one), at 1366 × 768, 1400 × 960
//! and 1920 × 1013, each with the release's notes already seen (no line
//! *New in*) and just after an update (the line showing); for three forms
//! of the program: installed (Linux's tarball; macOS and the Windows
//! installer have the same panel above the fold), the AppImage and the
//! Windows zip, whose panel says to copy again after an update. For each
//! window it prints a `FOLD` line: where the start screen's visible part
//! ends, and whether the chosen tool's line, its Copy and that sentence
//! are above that; and the picture, as `EVIDENCE <name> <k> <base64>`
//! pieces of a PNG (the installed form's at every size, the other two at
//! 1400 × 960 and at 1920 × 1013 after an update). Each setup is given the
//! same on every system (2026-12-15, the review's S6: the default's
//! `windows` is the system's). Written against the public API 0.4.0 has
//! too, so the same file pictures 0.4.0, 0.4.1 and what comes after.
//! Without a graphics adapter it says so and passes: it only shows.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_engine::changelog::{Changelog, Seen, Version};
use craft3d_engine::{Session, Workspace};
use craft3d_ui_egui::direct::headless_render_state;
use craft3d_ui_egui::shell::{AgentSetup, RecentFiles, WhatsNew};
use craft3d_ui_egui::{AgentRoot, AgentsStatus, Shell};
use egui::{Pos2, vec2};
use egui_wgpu::wgpu;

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
    /// What the last frame painted, for its texts, their places and clips.
    shapes: Vec<egui::epaint::ClippedShape>,
}

impl Window<'_> {
    fn frame(&mut self, shell: &mut Shell, session: &mut Session) {
        self.time += 1.0 / 30.0;
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                Pos2::ZERO,
                vec2(self.size[0] as f32, self.size[1] as f32),
            )),
            time: Some(self.time),
            ..Default::default()
        };
        let mut output = self.ctx.run_ui(input, |ui| shell.ui(ui, session));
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

    /// Where the last frame painted a text that starts with `prefix`, and
    /// the clip it was painted in.
    fn text_starting(&self, prefix: &str) -> Option<(egui::Rect, egui::Rect)> {
        fn walk(
            shape: &egui::Shape,
            clip: egui::Rect,
            prefix: &str,
            out: &mut Option<(egui::Rect, egui::Rect)>,
        ) {
            match shape {
                egui::Shape::Text(t) if t.galley.text().starts_with(prefix) => {
                    *out = Some((t.galley.rect.translate(t.pos.to_vec2()), clip));
                }
                egui::Shape::Vec(shapes) => shapes.iter().for_each(|s| walk(s, clip, prefix, out)),
                _ => {}
            }
        }
        let mut out = None;
        for clipped in &self.shapes {
            walk(&clipped.shape, clipped.clip_rect, prefix, &mut out);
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
}

/// Where `rect` stands against the fold at `fold`.
fn against(rect: Option<egui::Rect>, fold: f32) -> String {
    match rect {
        Some(r) if r.bottom() <= fold + 0.5 => {
            format!("in view (y {:.0}..{:.0})", r.top(), r.bottom())
        }
        Some(r) if r.top() < fold => format!("CUT (y {:.0}..{:.0})", r.top(), r.bottom()),
        Some(r) => format!("BELOW (y {:.0}..{:.0})", r.top(), r.bottom()),
        None => "BELOW (not painted)".to_string(),
    }
}

// Pictures only: run with `cargo test -p craft3d-ui-egui --test
// start_fold_evidence -- --ignored --nocapture`.
#[test]
#[ignore = "prints the start screen's fold for a person to look at; run with --ignored"]
fn the_start_screens_fold_in_pictures() {
    let state = match headless_render_state() {
        Ok(state) => state,
        Err(e) => {
            println!("no graphics adapter, no pictures: {e}");
            return;
        }
    };
    // Three recent files, as in the guide's picture: they exist, in a
    // folder of the test's own.
    let dir = std::env::temp_dir()
        .join(format!("craft3d-start-fold-{}", std::process::id()))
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
    // The notes of the version running, from the changelog it carries:
    // seen, or offered to someone who last saw the version before.
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../CHANGELOG.md");
    let text = std::fs::read_to_string(path).unwrap();
    let version = craft3d_engine::VERSION;
    let from = text.find(&format!("## [{version}]")).unwrap();
    let rest = &text[from..];
    let previous = rest[1..]
        .split("\n## [")
        .nth(1)
        .and_then(|heading| heading.split(']').next())
        .unwrap();
    let changelog = Changelog::parse(rest).unwrap();
    let running = Version::parse(version).unwrap();
    let previous = Version::parse(previous).unwrap();
    println!("FOLD build {version} (notes offered as to someone who last saw {previous})");
    // Fields 0.4.0 has; the rest of the default (no port of its own, not
    // on the PATH) is the same on every system.
    let forms = [
        (
            "installed",
            "/home/you/.local/bin/craft3d-cli",
            false,
            false,
        ),
        (
            "appimage",
            "/home/you/Apps/3DCraft-0.4.1-x86_64.AppImage",
            true,
            false,
        ),
        (
            "zip",
            r"C:\Users\you\Downloads\3DCraft 0.4.1\craft3d-cli.exe",
            false,
            true,
        ),
    ];
    for (form, cli, appimage, windows) in forms {
        for size in [[1366, 768], [1400, 960], [1920, 1013]] {
            for new_in in [false, true] {
                let seen = if new_in { previous } else { running };
                let notes = WhatsNew::for_start(&changelog, running, Seen::Version(seen)).unwrap();
                assert_eq!(notes.offered, new_in);
                let mut session = Session::new(Workspace::none());
                let mut shell = Shell::new();
                shell.attach_gpu(&state).unwrap();
                shell.set_recent_files(recent.clone());
                shell.set_whats_new(Some(notes));
                shell.set_agent_setup(AgentSetup {
                    cli: cli.to_string(),
                    cli_prefix: if appimage {
                        vec!["cli".to_string()]
                    } else {
                        Vec::new()
                    },
                    windows,
                    ..AgentSetup::default()
                });
                shell.set_agents_status(AgentsStatus {
                    available: true,
                    allowed: true,
                    port: Some(7878),
                    work_folder: Some("/home/you/Documents/3DCraft".to_string()),
                    document_folder: true,
                    roots: vec![AgentRoot {
                        path: "/home/you/Documents/3DCraft".to_string(),
                        from: "chosen".to_string(),
                        read: true,
                        write: true,
                    }],
                    home: Some("/home/you".to_string()),
                    ..AgentsStatus::default()
                });
                let mut w = Window {
                    state: &state,
                    ctx: egui::Context::default(),
                    time: 0.0,
                    size,
                    jobs: Vec::new(),
                    shapes: Vec::new(),
                };
                for _ in 0..8 {
                    w.frame(&mut shell, &mut session);
                }
                assert!(shell.start_shown());
                let hits = shell.start_hits().to_vec();
                let place = |names: &[&str]| {
                    names
                        .iter()
                        .find_map(|name| hits.iter().find(|(n, _)| n == name).map(|(_, r)| *r))
                };
                // The fold: the bottom of the clip the start screen's header is
                // painted in, which is the part of the screen that scrolls. A
                // text wholly below it is not painted at all.
                let (_, clip) = w.text_starting(&format!("Version {version}")).unwrap();
                let line = w.text_starting("claude mcp add").map(|(line, _)| line);
                let fold = clip.bottom();
                // Copy for Claude Code: `copy-connect` since 2026-12-14, Copy
                // command before.
                let copy = place(&["copy-connect", "copy-command"]);
                let end = place(&["card"]).map(|r| r.bottom()).unwrap_or(f32::NAN);
                let again = w.text_starting("This names this").map(|(r, _)| r);
                let state = if new_in { "new-in" } else { "seen" };
                let name = if form == "installed" {
                    format!("fold-{state}")
                } else {
                    format!("fold-{form}-{state}")
                };
                let room = |rect: Option<egui::Rect>| {
                    rect.map_or_else(|| "?".to_string(), |r| format!("{:.0}", fold - r.bottom()))
                };
                println!(
                    "FOLD {name}-{}x{}: fold y {fold:.0} | the tool's line {} (room {}) | its Copy {} (room {}) | copy again {} | the screen's end y {end:.0}, {:.0} below the fold",
                    size[0],
                    size[1],
                    against(line, fold),
                    room(line),
                    against(copy, fold),
                    room(copy),
                    if form == "installed" {
                        "-".to_string()
                    } else {
                        against(again, fold)
                    },
                    (end - fold).max(0.0),
                );
                if form == "installed"
                    || (size == [1400, 960] && !new_in)
                    || (size == [1920, 1013] && new_in)
                {
                    w.show(&name);
                }
            }
        }
    }
    std::fs::remove_dir_all(dir.parent().unwrap().parent().unwrap()).ok();
}
