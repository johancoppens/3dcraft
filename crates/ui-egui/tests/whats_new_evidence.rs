//! Pictures and measures of the card *New in <version>* on the start
//! screen, as a person gets it after an update (2026-12-14, the developer:
//! "far too dominant"): with the notes 0.4.0 carries, for someone who last
//! saw 0.3.1, in a large window, a laptop's, a small one and a phone's.
//! For each: the share of the start screen's height the card takes,
//! whether the first row of examples is wholly in sight, and how many
//! lines of text the card puts between New part and the examples, printed
//! as `MEASURE` lines; the pictures as `EVIDENCE <name> <k> <base64>`
//! pieces of a PNG, as `ui_audit_evidence` does. Then the card unfolded
//! (its line clicked, where it is low), and as Help › What's new opens it.
//! Written against the API the card has before and after the change that
//! follows, so the same file pictures both. Without a graphics adapter it
//! says so and passes: it only shows.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use craft3d_engine::changelog::{Changelog, Seen, Version};
use craft3d_engine::{Session, Workspace};
use craft3d_ui_egui::Shell;
use craft3d_ui_egui::direct::headless_render_state;
use craft3d_ui_egui::shell::WhatsNew;
use egui::{Event, PointerButton, Pos2, Rect, vec2};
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
    shapes: Vec<egui::epaint::ClippedShape>,
}

impl Window<'_> {
    fn frame(&mut self, shell: &mut Shell, session: &mut Session, events: Vec<Event>) {
        self.time += 1.0 / 30.0;
        let input = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(
                Pos2::ZERO,
                vec2(self.size[0] as f32, self.size[1] as f32),
            )),
            time: Some(self.time),
            events,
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

    /// The rows of text the last frame painted in sight inside `within`:
    /// each row of every piece of text whose middle lies in `within` and
    /// in the clip it was painted with.
    fn rows_in(&self, within: Rect) -> usize {
        fn walk(shape: &egui::Shape, clip: Rect, within: Rect, count: &mut usize) {
            match shape {
                egui::Shape::Text(t) => {
                    for row in &t.galley.rows {
                        if row.row.glyphs.is_empty() {
                            continue;
                        }
                        let middle = row.rect().translate(t.pos.to_vec2()).center();
                        if within.contains(middle) && clip.contains(middle) {
                            *count += 1;
                        }
                    }
                }
                egui::Shape::Vec(shapes) => {
                    for s in shapes {
                        walk(s, clip, within, count);
                    }
                }
                _ => {}
            }
        }
        let mut count = 0;
        for clipped in &self.shapes {
            walk(&clipped.shape, clipped.clip_rect, within, &mut count);
        }
        count
    }

    fn show(&self, name: &str) {
        let png = picture(self.state, &self.jobs, self.size);
        let name = format!("{name}-{}x{}", self.size[0], self.size[1]);
        let text = base64(&png);
        for (k, piece) in text.as_bytes().chunks(2000).enumerate() {
            println!("EVIDENCE {name} {k} {}", String::from_utf8_lossy(piece));
        }
    }

    /// Prints what the card takes of the start screen, as last drawn.
    fn measure(&self, shell: &Shell, name: &str) {
        let size = format!("{}x{}", self.size[0], self.size[1]);
        let Some(card) = hit(shell, "card") else {
            println!("MEASURE {name} {size}: no card");
            return;
        };
        let viewport = shell.viewport_rect().unwrap();
        let row = first_row(shell);
        let row_bottom = row.iter().map(Rect::bottom).fold(f32::MIN, f32::max);
        let in_sight = !row.is_empty() && row.iter().all(|r| viewport.contains_rect(*r));
        let open = hit_start(shell, "open").map_or(f32::NAN, |r| r.bottom());
        let first = row.iter().map(Rect::top).fold(f32::MAX, f32::min);
        let between = Rect::from_min_max(
            Pos2::new(viewport.left(), open),
            Pos2::new(viewport.right(), first),
        );
        println!(
            "MEASURE {name} {size}: card {:.0} pt high of {:.0} in sight ({:.0} %), {} rows of text in it; \
             {} rows of text between Open and the first example; the first row of examples ends at {:.0}, \
             in sight to {:.0}: {}; low: {}",
            card.height(),
            viewport.height(),
            100.0 * card.height() / viewport.height(),
            self.rows_in(card),
            self.rows_in(between),
            row_bottom,
            viewport.bottom(),
            if in_sight {
                "wholly in sight"
            } else {
                "NOT wholly in sight"
            },
            shell.whats_new_low(),
        );
    }
}

fn hit(shell: &Shell, name: &str) -> Option<Rect> {
    shell
        .whats_new_hits()
        .iter()
        .find(|(hit, _)| hit == name)
        .map(|(_, rect)| *rect)
}

fn hit_start(shell: &Shell, name: &str) -> Option<Rect> {
    shell
        .start_hits()
        .iter()
        .find(|(hit, _)| hit == name)
        .map(|(_, rect)| *rect)
}

/// The examples of the first row, by where the start screen drew them.
fn first_row(shell: &Shell) -> Vec<Rect> {
    let cards: Vec<Rect> = shell
        .start_hits()
        .iter()
        .filter(|(name, _)| name.starts_with("example:"))
        .map(|(_, rect)| *rect)
        .collect();
    let top = cards.iter().map(Rect::top).fold(f32::MAX, f32::min);
    cards
        .into_iter()
        .filter(|card| card.top() < top + 1.0)
        .collect()
}

/// The notes 0.4.0 carries, for someone who last saw 0.3.1: the
/// repository's changelog from 0.4.0 down (what is not released yet left
/// out).
fn notes_of_0_4_0() -> WhatsNew {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../CHANGELOG.md");
    let text = std::fs::read_to_string(path).unwrap();
    let from = text.find("## [0.4.0]").unwrap();
    let changelog = Changelog::parse(&text[from..]).unwrap();
    let v = |text: &str| Version::parse(text).unwrap();
    WhatsNew::for_start(&changelog, v("0.4.0"), Seen::Version(v("0.3.1"))).unwrap()
}

// Pictures only: run with
// `cargo test -p craft3d-ui-egui --test whats_new_evidence -- --ignored --nocapture`.
#[test]
#[ignore = "prints pictures and measures of the card New in for a person to look at; run with --ignored"]
fn the_card_new_in_in_pictures() {
    let state = match headless_render_state() {
        Ok(state) => state,
        Err(e) => {
            println!("no graphics adapter, no pictures: {e}");
            return;
        }
    };
    let notes = notes_of_0_4_0();
    assert!(notes.offered);
    println!("MEASURE notes: {}", notes.json(None, false));
    for size in [
        [2560, 1380],
        [1920, 1013],
        [1400, 900],
        [1024, 700],
        [390, 844],
    ] {
        let mut session = Session::new(Workspace::none());
        let mut shell = Shell::new();
        shell.attach_gpu(&state).unwrap();
        shell.set_whats_new(Some(notes.clone()));
        let mut w = Window {
            state: &state,
            ctx: egui::Context::default(),
            time: 0.0,
            size,
            jobs: Vec::new(),
            shapes: Vec::new(),
        };
        w.frames(&mut shell, &mut session, 8);
        w.show("whatsnew-offered");
        w.measure(&shell, "offered");
        // Unfolded by a click on its line, where it is low.
        if let Some(line) = hit(&shell, "summary") {
            w.click(&mut shell, &mut session, line.center());
            w.frames(&mut shell, &mut session, 4);
            w.show("whatsnew-unfolded");
            w.measure(&shell, "unfolded");
        }
        // Closed, then opened again by Help › What's new.
        if let Some(close) = hit(&shell, "close") {
            w.click(&mut shell, &mut session, close.center());
            w.frames(&mut shell, &mut session, 3);
        }
        let help = shell
            .menu_titles()
            .iter()
            .find(|(title, _)| title == "Help")
            .map(|(_, rect)| *rect);
        if let Some(help) = help {
            w.click(&mut shell, &mut session, help.center());
            let item = shell
                .menu_items()
                .iter()
                .find(|(item, _)| item == "What's new")
                .map(|(_, rect)| *rect);
            if let Some(item) = item {
                w.click(&mut shell, &mut session, item.center());
                w.frames(&mut shell, &mut session, 4);
                w.show("whatsnew-help");
                w.measure(&shell, "help");
            }
        }
    }
    // The line for each of the last releases alone, as someone who had the
    // release before sees it.
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../CHANGELOG.md");
    let text = std::fs::read_to_string(path).unwrap();
    let all = Changelog::parse(&text).unwrap();
    let v = |text: &str| Version::parse(text).unwrap();
    for (running, before) in [("0.4.0", "0.3.1"), ("0.3.1", "0.3.0"), ("0.2.0", "0.1.3")] {
        if let Some(section) = all.version(v(running)) {
            let notes = WhatsNew {
                version: running.to_string(),
                sections: vec![section.clone()],
                offered: true,
                since: Some(v(before)),
            };
            let (lead, tail) = notes.low_line();
            println!("MEASURE line {running} after {before}: {lead}{tail}");
        }
    }
    // Skipped versions: the notes from 0.4.0 down for someone who saw
    // 0.2.1; and two shapes the one line cannot carry.
    let from = text.find("## [0.4.0]").unwrap();
    let released = Changelog::parse(&text[from..]).unwrap();
    let skipped = WhatsNew::for_start(&released, v("0.4.0"), Seen::Version(v("0.2.1"))).unwrap();
    println!(
        "MEASURE skipped: title {:?}, line {:?}",
        skipped.title(),
        skipped.low_line()
    );
    let one = |text: &str| {
        WhatsNew::for_start(&Changelog::parse(text).unwrap(), v("0.2.0"), Seen::Earlier).unwrap()
    };
    let shapes = [
        ("whatsnew-skipped", skipped),
        (
            "whatsnew-summary-only",
            one(
                "## [0.2.0]\n\nA quiet release: the window starts faster, and nothing else changed.\n\n## [0.1.0]\n",
            ),
        ),
        (
            "whatsnew-results-words-only",
            one(
                "## [0.2.0]\n\n### Results that changed\n\nA volume measured before may differ now.\n\n### Fixed\n\n- **A fix.**\n\n## [0.1.0]\n",
            ),
        ),
    ];
    for (name, notes) in shapes {
        let mut session = Session::new(Workspace::none());
        let mut shell = Shell::new();
        shell.attach_gpu(&state).unwrap();
        shell.set_whats_new(Some(notes));
        let mut w = Window {
            state: &state,
            ctx: egui::Context::default(),
            time: 0.0,
            size: [1400, 900],
            jobs: Vec::new(),
            shapes: Vec::new(),
        };
        w.frames(&mut shell, &mut session, 8);
        w.show(name);
        w.measure(&shell, name);
    }
}
