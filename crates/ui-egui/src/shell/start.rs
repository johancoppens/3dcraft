//! The start screen, in the viewport while no document is open: New,
//! Open, the examples, Jigs and assemblies built into the program, the
//! recent files, and how to connect an AI agent to this window over MCP.
//!
//! The shell only asks, as the File menu does: New and Open are file
//! actions ([`super::FileAction`]), a recent file is opened by the host
//! ([`Shell::take_open_recent`]), and an example is opened by the host with
//! [`run_example`] ([`Shell::take_example`]), as a document without a file
//! of its own (`Session::open_bytes`): a Jig on its form, an assembly with
//! its player. *More examples* opens the galleries on the website at the
//! part of the section shown ([`ExampleSection::more_url`]), as Help opens
//! the guide; *Check for updates*, beside the version, the website's page
//! for this version (`help::UPDATE_URL`), as Help › Check for updates…
//! does.
//!
//! The examples are copied from their own repositories by
//! `cargo xtask bundle-examples` (docs/development.md, Bundled examples):
//! the files and their pictures in `docs/examples/published`, built into
//! every program, the web build's too, so they open offline; the list is
//! [`EXAMPLES`], written by that task from the manifest there
//! (`start_bundle.rs`). While the start screen shows, the feature list is
//! put away, so the welcome sits in the middle of the window.

use super::{FileAction, Shell};
use crate::kit::status::BannerKind;
use crate::kit::{AppIcon, Button, Glyph, Kit, Segment, brand};
use crate::theme::color;
use craft3d_engine::Session;
use serde_json::{Value, json};

/// The galleries of examples, Jigs and assemblies on the website, which
/// *More examples* opens in the browser at the part of the section shown
/// ([`ExampleSection::more_url`]; docs/decisions.md, 2026-11-10).
pub const EXAMPLES_URL: &str = "https://3dcraft.dev/examples/";

/// The label the hosts report an example opened from the start screen
/// under ([`run_example`]'s outcome): the window's own work, not a
/// command, so the status bar says only what it did ("Opened Moka pot").
pub const EXAMPLE_LABEL: &str = "example";

/// A section of the start screen's examples, one kind each.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ExampleSection {
    /// Finished parts with their history (`.3dcraft`).
    #[default]
    Parts,
    /// Published Jigs, opened on their form (`.3dcraftjig`).
    Jigs,
    /// Packed assemblies, opened ready to play (`.3dcraftasm`).
    Assemblies,
}

impl ExampleSection {
    /// Every section, in the start screen's order.
    pub const ALL: [ExampleSection; 3] = [
        ExampleSection::Parts,
        ExampleSection::Jigs,
        ExampleSection::Assemblies,
    ];

    /// The line icon of its tab.
    pub fn glyph(self) -> Glyph {
        match self {
            ExampleSection::Parts => Glyph::Part,
            ExampleSection::Assemblies => Glyph::Assembly,
            ExampleSection::Jigs => Glyph::Jig,
        }
    }

    pub fn title(self) -> &'static str {
        match self {
            ExampleSection::Parts => "Parts",
            ExampleSection::Jigs => "Jigs",
            ExampleSection::Assemblies => "Assemblies",
        }
    }

    /// The word for the section in a hit (`section:<word>`) and over the
    /// control channel (`ui.example`).
    pub fn word(self) -> &'static str {
        match self {
            ExampleSection::Parts => "parts",
            ExampleSection::Jigs => "jigs",
            ExampleSection::Assemblies => "assemblies",
        }
    }

    /// The section a word names.
    pub fn from_word(word: &str) -> Option<ExampleSection> {
        ExampleSection::ALL.into_iter().find(|s| s.word() == word)
    }

    /// The anchor of its part of the website's gallery page
    /// ([`EXAMPLES_URL`]): `examples`, `jigs` or `assemblies`, fixed by
    /// the website (docs/decisions.md, 2026-11-10).
    pub fn anchor(self) -> &'static str {
        match self {
            ExampleSection::Parts => "examples",
            ExampleSection::Jigs => "jigs",
            ExampleSection::Assemblies => "assemblies",
        }
    }

    /// What *More examples* opens while the section shows: its part of
    /// the website's gallery page.
    pub fn more_url(self) -> String {
        format!("{EXAMPLES_URL}#{}", self.anchor())
    }

    /// What its examples are and how they open, in a line under the tabs.
    pub fn hint(self) -> &'static str {
        match self {
            ExampleSection::Parts => {
                "Finished parts with their whole history to play back. New here? Start with the first two."
            }
            ExampleSection::Jigs => {
                "A Jig opens on its form: change a value and the model follows, ready to export."
            }
            ExampleSection::Assemblies => {
                "An assembly opens with its player: press play and it moves."
            }
        }
    }

    /// What a card of the section is, for its tooltip and the channel.
    pub fn kind(self) -> &'static str {
        match self {
            ExampleSection::Parts => "part",
            ExampleSection::Jigs => "jig",
            ExampleSection::Assemblies => "assembly",
        }
    }
}

/// How an example is made in a new document.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// A command script, run in a new document in millimetres (an
    /// [`Example::script`]; none of the start screen's own is one since
    /// 2026-11-10, when the guide's lessons left it).
    Script(&'static str),
    /// A published file built into the program (`docs/examples/published`),
    /// opened as it is, without a file of its own (docs/decisions.md,
    /// 2026-11-10).
    File {
        name: &'static str,
        bytes: &'static [u8],
    },
}

impl Example {
    /// An example built by a command script `text` (`[[command, params],
    /// …]`) in a new document, under Parts and without a picture: what a
    /// host builds a step at a time, as the start screen's examples were
    /// built until 2026-11-10.
    pub const fn script(
        id: &'static str,
        title: &'static str,
        summary: &'static str,
        text: &'static str,
    ) -> Example {
        Example {
            id,
            title,
            summary,
            section: ExampleSection::Parts,
            source: Source::Script(text),
            thumb: &[],
            seconds: 0.0,
            start: false,
        }
    }

    /// The file it is published as (`moka-pot.3dcraft`); `None` for a
    /// script.
    pub fn file(&self) -> Option<&'static str> {
        match self.source {
            Source::File { name, .. } => Some(name),
            Source::Script(_) => None,
        }
    }

    /// About how many seconds it takes to open, as its repository measured
    /// it (in the browser longer); 0 for one that opens at once.
    pub fn seconds(&self) -> f32 {
        self.seconds
    }

    /// One of the few a newcomer opens first (*Start here*).
    pub fn start_here(&self) -> bool {
        self.start
    }

    /// The fonts a script example's texts are set in, each once, in order:
    /// the `font` of every `sketch.text…` step, `sans` (the commands'
    /// default) for a `sketch.text` or `sketch.textOnCurve` without one. A
    /// host whose fonts come later (the web page fetches them) wants these
    /// before it runs the script. Empty for a published file, and for a
    /// script that cannot be read (running it says why).
    pub fn fonts(&self) -> Vec<String> {
        let Source::Script(text) = self.source else {
            return Vec::new();
        };
        let Ok(Value::Array(steps)) = serde_json::from_str::<Value>(text) else {
            return Vec::new();
        };
        let mut out: Vec<String> = Vec::new();
        for step in &steps {
            let Some(command) = step.get(0).and_then(Value::as_str) else {
                continue;
            };
            if !command.starts_with("sketch.text") {
                continue;
            }
            let font = match step
                .get(1)
                .and_then(|p| p.get("font"))
                .and_then(Value::as_str)
            {
                Some(font) => font,
                None if matches!(command, "sketch.text" | "sketch.textOnCurve") => "sans",
                None => continue,
            };
            if !out.iter().any(|f| f == font) {
                out.push(font.to_string());
            }
        }
        out
    }

    /// What the control channel says of it (`ui.example`).
    pub fn json(&self) -> Value {
        json!({
            "id": self.id,
            "section": self.section.word(),
            "kind": self.section.kind(),
            "title": self.title,
            "summary": self.summary,
            "file": self.file(),
            // In hundredths, as its repository measured it (an f32 read as
            // f64 would say 0.059999998 for 0.06).
            "seconds": (f64::from(self.seconds) * 100.0).round() / 100.0,
            "startHere": self.start,
        })
    }
}

/// One of the start screen's examples: a published part, Jig or assembly
/// built into the program, or (for a host's own use) a command script.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Example {
    /// Its id in the manifest (`moka-pot`), or the script's name.
    pub id: &'static str,
    pub title: &'static str,
    /// What it shows, in a few words.
    pub summary: &'static str,
    pub section: ExampleSection,
    source: Source,
    /// Its picture, 240 × 180 (`docs/examples/published/thumbs`).
    thumb: &'static [u8],
    seconds: f32,
    start: bool,
}

/// One bundled file: its section, id, file, title, summary, the seconds it
/// takes to open and whether a newcomer starts with it.
macro_rules! bundled {
    ($section:expr, $id:literal, $file:literal, $title:literal, $summary:literal, $seconds:literal, $start:literal) => {
        Example {
            id: $id,
            title: $title,
            summary: $summary,
            section: $section,
            source: Source::File {
                name: $file,
                bytes: include_bytes!(concat!("../../../../docs/examples/published/", $file)),
            },
            thumb: include_bytes!(concat!(
                "../../../../docs/examples/published/thumbs/",
                $id,
                ".png"
            )),
            seconds: $seconds,
            start: $start,
        }
    };
}

/// The start screen's examples, section by section, in the order of
/// `docs/examples/published/bundle.json` (the decision of 2026-11-10): ten
/// parts, the first two for a newcomer; six Jigs; four assemblies.
pub const EXAMPLES: &[Example] = &include!("start_bundle.rs");

/// The logo: the application's icon (`packaging/icons`).
#[cfg(test)]
const LOGO: &[u8] = include_bytes!("../../../../packaging/icons/craft3d-128.png");

/// Largest side of a picture built into the program that is decoded.
const MAX_PICTURE_SIDE: u32 = 1024;

/// A PNG built into the program, as an image for a texture; `None` when
/// it does not read (the start screen then shows a plain tile).
pub fn decode_png(bytes: &[u8]) -> Option<egui::ColorImage> {
    let mut decoder = png::Decoder::new(bytes);
    decoder.set_transformations(png::Transformations::normalize_to_color8());
    let mut reader = decoder.read_info().ok()?;
    let (width, height) = (reader.info().width, reader.info().height);
    if width == 0 || height == 0 || width > MAX_PICTURE_SIDE || height > MAX_PICTURE_SIDE {
        return None;
    }
    let mut buffer = vec![0; reader.output_buffer_size()];
    let info = reader.next_frame(&mut buffer).ok()?;
    buffer.truncate(info.buffer_size());
    let size = [usize::try_from(width).ok()?, usize::try_from(height).ok()?];
    let rgba: Vec<u8> = match info.color_type {
        png::ColorType::Rgba => buffer,
        png::ColorType::Rgb => buffer
            .as_chunks::<3>()
            .0
            .iter()
            .flat_map(|[r, g, b]| [*r, *g, *b, 255])
            .collect(),
        png::ColorType::GrayscaleAlpha => buffer
            .as_chunks::<2>()
            .0
            .iter()
            .flat_map(|[v, a]| [*v, *v, *v, *a])
            .collect(),
        png::ColorType::Grayscale => buffer.iter().flat_map(|v| [*v, *v, *v, 255]).collect(),
        png::ColorType::Indexed => return None,
    };
    if rgba.len() != size[0].checked_mul(size[1])?.checked_mul(4)? {
        return None;
    }
    Some(egui::ColorImage::from_rgba_unmultiplied(size, &rgba))
}

/// The logo and thumbnails as textures, made once.
pub(crate) struct Pictures {
    thumbs: Vec<Option<egui::TextureHandle>>,
}

impl Pictures {
    fn load(ctx: &egui::Context) -> Self {
        let texture = |name: String, bytes: &[u8]| {
            decode_png(bytes)
                .map(|image| ctx.load_texture(name, image, egui::TextureOptions::LINEAR))
        };
        Self {
            thumbs: EXAMPLES
                .iter()
                .map(|example| texture(format!("craft3d-example-{}", example.id), example.thumb))
                .collect(),
        }
    }
}

/// An example by its id.
pub fn example(id: &str) -> Option<&'static Example> {
    EXAMPLES.iter().find(|example| example.id == id)
}

/// The commands of `example`'s script, each with its params (`{}` where
/// it gives none), run in a new document (`file.new` in millimetres) by
/// [`run_example`], or a step at a time by a host that hands the steps
/// that need the bodies to where they are (the web page's worker).
/// `None` for a published file, which is opened as it is.
pub fn example_steps(example: &Example) -> Option<Result<Vec<(String, Value)>, String>> {
    let Source::Script(text) = example.source else {
        return None;
    };
    let script = match serde_json::from_str::<Value>(text) {
        Ok(script) => script,
        Err(e) => return Some(Err(format!("example {}: {e}", example.id))),
    };
    Some(
        craft3d_engine::task_score::parse_script(&script)
            .map(|steps| {
                steps
                    .into_iter()
                    .map(|step| {
                        let params = if step.params.is_null() {
                            json!({})
                        } else {
                            step.params
                        };
                        (step.command, params)
                    })
                    .collect()
            })
            .map_err(|e| format!("example {}: {}", example.id, e.message())),
    )
}

/// The error of `example`'s step `index`, running `command`.
pub fn example_step_failed(example: &Example, index: usize, command: &str, error: &str) -> String {
    format!("example {}: step {index} ({command}): {error}", example.id)
}

/// Opens `example` in a new document: a published file from its bytes,
/// clean until it is changed and named by its title
/// (`Session::open_bytes_titled`); a script built by its commands after
/// `file.new` in millimetres, where a step that fails closes the new
/// document again and is the error. The host hands the outcome to
/// [`Shell::example_opened`].
pub fn run_example(session: &mut Session, example: &Example) -> Result<Value, String> {
    let steps = match (example_steps(example), example.source) {
        (Some(steps), _) => steps?,
        (None, Source::File { name, bytes }) => {
            // Clean until it is changed, under its title (`open_bytes.rs`).
            let opened = session
                .open_bytes_titled(name, Some(example.title), bytes)
                .map_err(|e| format!("example {}: {}", example.id, e.message()))?;
            return Ok(json!({ "example": example.id, "title": example.title, "opened": opened }));
        }
        (None, Source::Script(_)) => return Err(format!("example {}: no script", example.id)),
    };
    session
        .execute("file.new", &json!({ "units": "mm" }))
        .map_err(|e| format!("file.new: {}", e.message()))?;
    for (index, (command, params)) in steps.iter().enumerate() {
        if let Err(e) = session.execute(command, params) {
            let _ = session.execute("file.close", &json!({ "discard": true }));
            return Err(example_step_failed(example, index, command, e.message()));
        }
    }
    Ok(json!({ "example": example.id, "title": example.title, "steps": steps.len() }))
}

/// How an MCP client starts the bridge to this window: the `craft3d-cli`
/// it runs, as `craft3d-cli mcp --bridge`. The bridge finds the window
/// itself (docs/control-protocol.md, "Discovery"), so what is copied names
/// no port and no token.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AgentSetup {
    /// The program the MCP client starts, absolute where it is known.
    pub cli: String,
    /// Words before `mcp` on its command line: `["cli"]` when `cli` is
    /// the AppImage, which runs the command line that way.
    pub cli_prefix: Vec<String>,
    /// Quote command lines for Windows (`"…"`) rather than a POSIX shell.
    pub windows: bool,
    /// The installer put `cli`'s folder on the `PATH` (the Windows MSI:
    /// `packaging/windows/craft3d.wxs`, whose `PathEntry` adds the install
    /// folder to the system `PATH`): the line that runs `mcp setup` names
    /// the program by its name alone, which PowerShell and Command Prompt
    /// both run, where a quoted path first on a line is an expression in
    /// PowerShell.
    pub cli_on_path: bool,
    /// The window's own port and token file, when it was started with
    /// `--control PORT` (`--control-token-file FILE`): such a window is not
    /// announced for discovery, so the bridge is told where it is.
    pub window: Option<(u16, String)>,
}

impl Default for AgentSetup {
    fn default() -> Self {
        Self {
            cli: "craft3d-cli".to_string(),
            cli_prefix: Vec::new(),
            windows: cfg!(windows),
            cli_on_path: false,
            window: None,
        }
    }
}

/// The command line's program by its name, as on the `PATH`.
pub const CLI_NAME: &str = "craft3d-cli";

/// The name the MCP server goes by in a client's configuration.
pub const MCP_SERVER_NAME: &str = "3dcraft";

/// `text` as one word of a command line: as it is when it needs no
/// quotes; else in single quotes for a POSIX shell (a `'` in it written
/// `'\''`), or in double quotes for Windows (where a path cannot hold a
/// `"`). On Windows a `,` or `=` needs them too: Command Prompt ends a
/// program's name at either (the `mcp setup` line, whose first word is the
/// program), and PowerShell reads a bare `,` as a list (also where the path
/// is an argument, as in the tools' lines).
pub fn shell_word(text: &str, windows: bool) -> String {
    let plain = !text.is_empty()
        && text.chars().all(|c| {
            c.is_ascii_alphanumeric()
                || "_-./:@+".contains(c)
                || (!windows && "=,".contains(c))
                || (windows && c == '\\')
        });
    if plain {
        text.to_string()
    } else if windows {
        format!("\"{}\"", text.replace('"', ""))
    } else {
        format!("'{}'", text.replace('\'', r"'\''"))
    }
}

/// An AI tool the agent panel shows how to connect: the UI state's
/// (`agentsPanel.client`), so `ui.set` chooses one as the panel's list does.
pub use crate::state::McpClient;

/// What the agent panel shows for one AI tool, and copies: the same text.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ClientSetup {
    pub client: McpClient,
    /// What to do with [`Self::text`], in a sentence: where it goes and
    /// what to do after.
    pub place: String,
    /// The file the sentence names, as it names it (`~/.cursor/mcp.json`,
    /// `%APPDATA%\Zed\settings.json`, `claude_desktop_config.json`);
    /// `None` for the bare command.
    pub file: Option<String>,
    /// What is shown and copied: a line to run in a terminal, or the JSON
    /// for the tool's file.
    pub text: String,
    /// The program the line starts with (`claude`, `codex`), shown in the
    /// info tint; empty for JSON.
    pub program: &'static str,
    /// The object of servers the JSON's entry is in (`mcpServers`,
    /// `context_servers`), for the sentence on a file that has one already;
    /// `None` for a line to run and for the bare command.
    pub servers_key: Option<&'static str>,
}

/// A field of a JSON entry, in the order written.
enum Field {
    Text(String),
    Texts(Vec<String>),
    /// `{}`.
    Empty,
}

/// `text` as a JSON string, quotes and escapes included.
fn json_string(text: &str) -> String {
    Value::String(text.to_string()).to_string()
}

/// The JSON of `fields`: the entry `"3dcraft": {…}` inside `{"<servers_key>":
/// {…}}`, or the fields alone at the top when there is no key. Written by
/// hand rather than by `serde_json`, whose maps sort their keys: `type`,
/// `command`, then `args`, as the tools' own documentation writes them, and
/// a list of words on one line. Every string goes through `serde_json`.
fn json_entry(servers_key: Option<&str>, fields: &[(&str, Field)]) -> String {
    let depth = if servers_key.is_some() { 3 } else { 1 };
    let pad = "  ".repeat(depth);
    let members: Vec<String> = fields
        .iter()
        .map(|(name, value)| {
            let value = match value {
                Field::Text(text) => json_string(text),
                Field::Texts(words) => format!(
                    "[{}]",
                    words
                        .iter()
                        .map(|w| json_string(w.as_str()))
                        .collect::<Vec<_>>()
                        .join(", ")
                ),
                Field::Empty => "{}".to_string(),
            };
            format!("{pad}{}: {value}", json_string(name))
        })
        .collect();
    let body = members.join(",\n");
    match servers_key {
        Some(key) => format!(
            "{{\n  {}: {{\n    {}: {{\n{body}\n    }}\n  }}\n}}",
            json_string(key),
            json_string(MCP_SERVER_NAME)
        ),
        None => format!("{{\n{body}\n}}"),
    }
}

impl AgentSetup {
    /// What the panel shows for `client` and its Copy copies: the line
    /// `craft3d-cli mcp setup` prints for Claude Code and Codex, the entry
    /// it writes for the others (the same fields, from each tool's own
    /// documentation: plan/mcp-setup/RECORDS.md of the workshop), and for
    /// any other tool the bare command and its arguments.
    pub fn client_setup(&self, client: McpClient) -> ClientSetup {
        let command = || Field::Text(self.cli.clone());
        let args = || Field::Texts(self.args());
        let stdio = || Field::Text("stdio".to_string());
        let json = |key: &'static str,
                    fields: Vec<(&'static str, Field)>,
                    file: String,
                    place: String| ClientSetup {
            client,
            place,
            file: Some(file),
            text: json_entry(Some(key), &fields),
            program: "",
            servers_key: Some(key),
        };
        // What to do after, in the words `craft3d-cli mcp setup` prints
        // (`Client::next_step`; apps/craft3d's pin test compares them).
        match client {
            McpClient::ClaudeCode => ClientSetup {
                client,
                place: "Run this in a terminal, once, then start Claude Code again if it is running. It then finds 3DCraft in every folder you start it in.".to_string(),
                file: None,
                text: self.claude_command(),
                program: "claude",
                servers_key: None,
            },
            McpClient::Codex => {
                let file = self.home_file(&[".codex", "config.toml"]);
                ClientSetup {
                    client,
                    place: format!(
                        "Run this in a terminal, once, then start Codex again if it is running. Codex keeps it in {file}."
                    ),
                    file: Some(file),
                    text: format!("codex mcp add {MCP_SERVER_NAME} -- {}", self.server_command()),
                    program: "codex",
                    servers_key: None,
                }
            }
            McpClient::ClaudeDesktop => {
                let file = "claude_desktop_config.json".to_string();
                let mut place = format!(
                    "Add this to {file} (Settings › Developer › Edit Config opens it), then quit Claude Desktop completely and start it again."
                );
                if self.windows {
                    place.push_str(" If 3DCraft does not show up and your Claude Desktop came from claude.ai/download or the Microsoft Store, add it also to the copy in %LOCALAPPDATA%\\Packages\\Claude_…\\LocalCache\\Roaming\\Claude, which it may read instead.");
                }
                json(
                    "mcpServers",
                    vec![("command", command()), ("args", args())],
                    file,
                    place,
                )
            }
            McpClient::Cursor => {
                let file = self.home_file(&[".cursor", "mcp.json"]);
                json(
                    "mcpServers",
                    vec![("type", stdio()), ("command", command()), ("args", args())],
                    file.clone(),
                    format!("Add this to {file}, for every project, then restart Cursor (Grok Build)."),
                )
            }
            McpClient::VsCode => {
                let file = self.home_file(&[".copilot", "mcp-config.json"]);
                json(
                    "mcpServers",
                    vec![
                        ("type", stdio()),
                        ("command", command()),
                        ("args", args()),
                        ("tools", Field::Texts(vec!["*".to_string()])),
                    ],
                    file.clone(),
                    format!(
                        "Add this to {file}, GitHub Copilot's file, which VS Code's Copilot harness reads (the default for new sessions since VS Code 1.143; an older VS Code may not), then restart VS Code and GitHub Copilot CLI."
                    ),
                )
            }
            McpClient::Gemini => {
                let file = self.home_file(&[".gemini", "settings.json"]);
                json(
                    "mcpServers",
                    vec![("command", command()), ("args", args())],
                    file.clone(),
                    format!("Add this to {file}, then start Gemini CLI again."),
                )
            }
            McpClient::Devin => {
                let file = if self.windows {
                    "%APPDATA%\\devin\\mcp_config.json".to_string()
                } else {
                    "~/.config/devin/mcp_config.json".to_string()
                };
                json(
                    "mcpServers",
                    vec![("command", command()), ("args", args())],
                    file.clone(),
                    format!("Add this to {file}, then restart Devin Desktop and the Devin CLI."),
                )
            }
            McpClient::Zed => {
                let file = if self.windows {
                    "%APPDATA%\\Zed\\settings.json".to_string()
                } else {
                    "~/.config/zed/settings.json".to_string()
                };
                json(
                    "context_servers",
                    vec![
                        ("command", command()),
                        ("args", args()),
                        ("env", Field::Empty),
                    ],
                    file.clone(),
                    format!(
                        "Add this to Zed's settings file ({file}; \"zed: open settings file\" in Zed's command palette opens it), then restart Zed."
                    ),
                )
            }
            McpClient::Stdio => ClientSetup {
                client,
                place: "For any other tool that starts an MCP server over stdio: this program, with these arguments.".to_string(),
                file: None,
                text: json_entry(None, &[("command", command()), ("args", args())]),
                program: "",
                servers_key: None,
            },
        }
    }

    /// A file beneath the home folder, as a person reads it on this
    /// platform: `~/.cursor/mcp.json`, `%USERPROFILE%\.cursor\mcp.json`.
    fn home_file(&self, parts: &[&str]) -> String {
        if self.windows {
            format!("%USERPROFILE%\\{}", parts.join("\\"))
        } else {
            format!("~/{}", parts.join("/"))
        }
    }

    /// The arguments of the MCP server: `mcp --bridge`, after the prefix.
    fn args(&self) -> Vec<String> {
        let mut args = self.cli_prefix.clone();
        args.extend(["mcp".to_string(), "--bridge".to_string()]);
        if let Some((port, token_file)) = &self.window {
            args.extend([
                port.to_string(),
                "--control-token-file".to_string(),
                token_file.clone(),
            ]);
        }
        args
    }

    /// The MCP client configuration that bridges an agent to 3DCraft, for
    /// clients configured with JSON (Claude Desktop and the like): what the
    /// panel shows for Claude Desktop.
    pub fn mcp_config(&self) -> String {
        self.client_setup(McpClient::ClaudeDesktop).text
    }

    /// The same as a command line for a client that adds servers that
    /// way (Claude Code), quoted for the platform: for every folder
    /// (`--scope user`), as `craft3d-cli mcp setup` prints it. Without the
    /// scope Claude Code keeps the server for the folder the line was run
    /// in only ("Local scope is the default", code.claude.com/docs/en/mcp).
    pub fn claude_command(&self) -> String {
        format!(
            "claude mcp add --scope user {MCP_SERVER_NAME} -- {}",
            self.server_command()
        )
    }

    /// The MCP server's command line, quoted for the platform: what the
    /// configuration starts.
    pub fn server_command(&self) -> String {
        let mut words = vec![shell_word(&self.cli, self.windows)];
        words.extend(self.args().iter().map(|w| shell_word(w, self.windows)));
        words.join(" ")
    }

    /// `craft3d-cli mcp setup`, the line that adds 3DCraft to every AI
    /// tool it finds on the computer: the program by its name where the
    /// installer put it on the `PATH` ([`Self::cli_on_path`]), else
    /// written as the configuration starts it (the AppImage with `cli`),
    /// quoted for the platform. On Windows a quoted path first on the line
    /// gets PowerShell's call operator, `& "C:\…\craft3d-cli.exe" mcp
    /// setup`: without it PowerShell reads the line as an expression and
    /// stops at `mcp` ([`Self::setup_for_powershell`]).
    pub fn setup_command(&self) -> String {
        let program = if self.cli_on_path {
            CLI_NAME.to_string()
        } else {
            shell_word(&self.cli, self.windows)
        };
        let mut words = vec![program];
        let prefix: &[String] = if self.cli_on_path {
            &[]
        } else {
            &self.cli_prefix
        };
        words.extend(
            prefix
                .iter()
                .map(String::as_str)
                .chain(["mcp", "setup"])
                .map(|w| shell_word(w, self.windows)),
        );
        let line = words.join(" ");
        if self.setup_for_powershell() {
            format!("& {line}")
        } else {
            line
        }
    }

    /// True when [`Self::setup_command`] is PowerShell's form, with `&` in
    /// front (Windows, a path that needs quotes and is not on the `PATH`):
    /// Command Prompt runs it without the `&`.
    pub fn setup_for_powershell(&self) -> bool {
        self.windows && !self.cli_on_path && shell_word(&self.cli, true).starts_with('"')
    }
}

/// What the start screen remembers between frames.
#[derive(Default)]
pub(crate) struct StartMemory {
    /// The example chosen, until the host builds it.
    pub(super) chosen: Option<&'static Example>,
    /// The section of examples shown.
    section: ExampleSection,
    agent: AgentSetup,
    /// The card's height in the last frame, to centre it in this one.
    height: f32,
    /// True when the last frame drew the start screen.
    shown: bool,
    /// Where the last frame drew its buttons and links: `new`, `open`,
    /// and `example:<id>` for each example.
    hits: Vec<(String, egui::Rect)>,
    /// The logo and the thumbnails, once loaded.
    pictures: Option<Pictures>,
    /// The layout of the last frame.
    layout: Option<StartLayout>,
    /// The height the window gives the start screen, in points: the card
    /// *New in …*, unfolded, takes a share of it at most (`whats_new.rs`).
    room: f32,
}

/// How the start screen is laid out for the room the window gives it
/// (board f1): roomy, or, below [`ROOMY_HEIGHT`], compact (a smaller
/// header icon, less space), so two rows of five fit without scrolling
/// down to 1024 × 700 and 1366 × 768. In both the cards fill the row,
/// their names and summaries on up to two lines (2026-11-10). On a phone
/// the cards go two to a row.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StartLayout {
    /// The content's width, in points.
    pub width: f32,
    /// The app icon in the header.
    pub logo: f32,
    /// The largest a thumbnail is (4:3).
    pub thumb: egui::Vec2,
    pub per_row: usize,
    /// The space between the screen's parts, in units of `Tokens::inset`
    /// (less in the compact layout).
    pub spacing: f32,
}

/// The least height (of the room for the start screen, in points) for the
/// roomy layout.
pub const ROOMY_HEIGHT: f32 = 760.0;

/// The widest the start screen's content gets, in points (board f1).
pub const START_WIDTH: f32 = 1000.0;

impl StartLayout {
    /// The layout for room of `size` points.
    pub fn for_room(size: egui::Vec2) -> Self {
        let width = if size.x.is_finite() {
            size.x.clamp(0.0, START_WIDTH)
        } else {
            START_WIDTH
        };
        if size.y >= ROOMY_HEIGHT {
            Self {
                width,
                logo: 46.0,
                // Five fill the 1000 points (184 × 138 each, board f1).
                thumb: egui::vec2(200.0, 150.0),
                per_row: 5,
                spacing: 1.0,
            }
        } else {
            Self {
                width,
                logo: 36.0,
                // Five fill the 1000 points here too (about 186 × 140
                // each): the cards use the row, their texts on up to two
                // lines, rather than small pictures with the row's right
                // part empty (2026-11-10).
                thumb: egui::vec2(190.0, 142.5),
                per_row: 5,
                spacing: 0.6,
            }
        }
    }

    /// How many cards go to a row in `width` with `gap` between them, and
    /// the thumbnail's size: two on a phone, three on a tablet (boards m1
    /// and t3), else `per_row`; each as wide as the row allows up to
    /// `thumb`.
    pub fn cards(&self, width: f32, gap: f32) -> (usize, egui::Vec2) {
        let per_row = if !width.is_finite() || width < 220.0 {
            1
        } else if width < 600.0 {
            2
        } else if width < 900.0 {
            3
        } else {
            self.per_row.max(1)
        };
        let n = per_row as f32;
        // Fewer to a row than the layout's own (a phone, a tablet): the
        // cards share the row's whole width, as boards m1 and t3 show,
        // rather than keeping a desktop thumbnail's size with the rest of
        // the row empty.
        let most = if per_row < self.per_row {
            f32::INFINITY
        } else {
            self.thumb.x
        };
        let each = ((width - (n - 1.0) * gap) / n).min(most);
        let each = if each.is_finite() {
            each.max(24.0)
        } else {
            24.0
        };
        (per_row, egui::vec2(each, each * 0.75))
    }
}

impl Shell {
    /// The example chosen on the start screen, for the host to build
    /// with [`run_example`].
    pub fn take_example(&mut self) -> Option<&'static Example> {
        self.start.chosen.take()
    }

    /// The example chosen, without taking it.
    pub fn peek_example(&self) -> Option<&'static Example> {
        self.start.chosen
    }

    /// Chooses an example as a click on the start screen does.
    pub fn choose_example(&mut self, example: &'static Example) {
        self.start.chosen = Some(example);
    }

    /// What came of opening the example the host took
    /// ([`Self::take_example`], [`run_example`]), before it syncs: an
    /// assembly opens ready to play, the player on its motion, on the
    /// Assembly tab that carries the player rather than on the Parameters
    /// tab its public parameters would open it on (`sync_params`, which
    /// takes the request with the next sync). Set only once it is open,
    /// so an open that failed leaves the document still shown as it was.
    pub fn example_opened(&mut self, outcome: &Result<Value, String>) {
        let assembly = outcome.as_ref().is_ok_and(|result| {
            result
                .get("opened")
                .and_then(|opened| opened.get("assembly"))
                .and_then(Value::as_bool)
                == Some(true)
        });
        if assembly {
            self.state.timeline.motion = true;
            self.state.panels.side_tab = crate::state::SideTab::Assembly;
            self.params.opens_on_player = true;
        }
    }

    /// The section of examples the start screen shows.
    pub fn start_section(&self) -> ExampleSection {
        self.start.section
    }

    /// Shows a section of examples, as a click on its name does.
    pub fn show_section(&mut self, section: ExampleSection) {
        self.start.section = section;
    }

    /// `ui.example`: the start screen's examples over the control channel.
    /// `{}` lists them; `{"section": word}` shows that section, as a click
    /// on its tab does; `{"id": id}` opens that example in a new document,
    /// as a click on its card does (the host opens it after the reply).
    /// Never panics, whatever the params hold.
    pub(crate) fn ui_example(&mut self, params: Option<&Value>) -> Result<Value, String> {
        let method = "ui.example";
        let map = match params {
            None | Some(Value::Null) => None,
            Some(Value::Object(map)) => Some(map),
            Some(_) => return Err(format!("{method}: parameters must be a JSON object")),
        };
        if let Some(unknown) = map
            .into_iter()
            .flat_map(serde_json::Map::keys)
            .find(|key| !["id", "section"].contains(&key.as_str()))
        {
            let unknown: String = unknown.chars().take(40).collect();
            return Err(format!(
                "{method}: unknown parameter `{unknown}`; its parameters are: id, section"
            ));
        }
        let get = |key: &str| map.and_then(|m| m.get(key)).filter(|v| !v.is_null());
        let ids = || EXAMPLES.iter().map(|e| e.id).collect::<Vec<_>>().join(", ");
        match (get("id"), get("section")) {
            (Some(_), Some(_)) => Err(format!("{method}: give `id` or `section`, not both")),
            (Some(id), None) => {
                let id = id
                    .as_str()
                    .ok_or_else(|| format!("{method}: `id` is a string, one of {}", ids()))?;
                let example = example(id).ok_or_else(|| {
                    let id: String = id.chars().take(40).collect();
                    format!("{method}: no example `{id}`; the examples are {}", ids())
                })?;
                self.choose_example(example);
                Ok(json!({ "chosen": example.json() }))
            }
            (None, Some(section)) => {
                let words = "parts, jigs or assemblies";
                let section = section
                    .as_str()
                    .and_then(ExampleSection::from_word)
                    .ok_or_else(|| format!("{method}: `section` is {words}"))?;
                self.start.section = section;
                Ok(self.examples_json())
            }
            (None, None) => Ok(self.examples_json()),
        }
    }

    /// The start screen's examples as `ui.example` lists them.
    fn examples_json(&self) -> Value {
        json!({
            "shown": self.start.shown,
            "section": self.start.section.word(),
            "examples": EXAMPLES.iter().map(Example::json).collect::<Vec<_>>(),
            "moreExamples": self.start.section.more_url(),
        })
    }

    /// How an agent reaches this window, for the start screen.
    pub fn set_agent_setup(&mut self, setup: AgentSetup) {
        self.start.agent = setup;
    }

    pub fn agent_setup(&self) -> &AgentSetup {
        &self.start.agent
    }

    /// True when the last frame showed the start screen.
    pub fn start_shown(&self) -> bool {
        self.start.shown
    }

    /// Where the start screen's buttons and links were drawn in the last
    /// frame, in points: `check-updates` (not in the browser), `new`,
    /// `new-assembly`, `open`, `section:<word>`, `more-examples`,
    /// `example:<id>`, `card` (the whole content) and the agents panel's.
    /// Empty when it was not shown.
    pub fn start_hits(&self) -> &[(String, egui::Rect)] {
        &self.start.hits
    }

    /// True when the window shows the welcome: no document (as of the
    /// last sync), no work running and no problem to show (the scene's or
    /// the picture's). One test for both: the feature list is put away
    /// meanwhile, so the welcome sits in the middle of the window.
    pub(super) fn welcome(&self) -> bool {
        self.shown_status.is_none() && self.work.is_none() && self.problem().is_none()
    }

    pub(super) fn no_start_screen(&mut self) {
        self.start.shown = false;
        self.start.hits.clear();
    }

    /// The start screen over the viewport `rect` (boards f1 and w3): the
    /// header with the app icon, New part, New assembly and Open…, the
    /// examples by section, the recent files and how to connect an AI
    /// agent, on the panel's ground.
    pub(super) fn start_screen(&mut self, ui: &mut egui::Ui, rect: egui::Rect) {
        if !self.start.shown {
            // The recent files are looked at again as the screen comes up.
            self.refresh_recent();
        }
        self.start.shown = true;
        self.start.hits.clear();
        let tokens = self.tokens;
        ui.painter()
            .rect_filled(rect, 0.0, color(tokens.panel_fill));
        let margin = tokens.inset * if rect.width() < 600.0 { 1.6 } else { 2.0 };
        let inner = rect.shrink(margin);
        if inner.width() < 120.0 || inner.height() < 80.0 {
            return;
        }
        // The whole width scrolls, the content a column in its middle: a
        // window too low for it all (the agents' block with its switch
        // on, at 1400 × 900) shows the scroll bar at its right edge, not
        // over the content, and not only under the pointer, so it is
        // seen that there is more (2026-11-10). The column keeps the
        // bar's room free on either side (on a phone the bar lies over
        // it, as a phone's do).
        let bar = ui.spacing().scroll;
        let gutter = if rect.width() < 600.0 {
            0.0
        } else {
            bar.bar_width + bar.bar_inner_margin + bar.bar_outer_margin
        };
        let layout = StartLayout::for_room(inner.size() - egui::vec2(2.0 * gutter, 0.0));
        self.start.layout = Some(layout);
        self.start.room = inner.height();
        let width = layout.width;
        let top = inner.top() + tokens.inset * layout.spacing;
        let area = egui::Rect::from_min_max(egui::pos2(inner.left(), top), inner.max);
        let mut child = ui.new_child(
            egui::UiBuilder::new()
                .id_salt("craft3d-start")
                .max_rect(area)
                .layout(egui::Layout::top_down(egui::Align::Min)),
        );
        child.style_mut().visuals = tokens.panel_visuals();
        let scroll = &mut child.spacing_mut().scroll;
        scroll.dormant_handle_opacity = scroll.active_handle_opacity;
        let height = egui::ScrollArea::vertical()
            .max_height((inner.bottom() - top).max(0.0))
            .auto_shrink([false, true])
            .show(&mut child, |ui| {
                let room = ui.available_rect_before_wrap();
                let column = egui::Rect::from_min_size(
                    egui::pos2(
                        room.left() + ((room.width() - width) * 0.5).max(0.0),
                        room.top(),
                    ),
                    egui::vec2(width, room.height()),
                );
                ui.scope_builder(egui::UiBuilder::new().max_rect(column), |ui| {
                    self.start_card(ui, width);
                });
            })
            .content_size
            .y;
        self.start.height = height;
    }

    fn start_card(&mut self, ui: &mut egui::Ui, width: f32) {
        let tokens = self.tokens;
        let kit = Kit::panel(&tokens);
        if self.start.pictures.is_none() {
            self.start.pictures = Some(Pictures::load(ui.ctx()));
        }
        let layout = self
            .start
            .layout
            .unwrap_or_else(|| StartLayout::for_room(egui::vec2(width, ROOMY_HEIGHT)));
        // Less space between the parts in the compact layout.
        let space = tokens.inset * layout.spacing;
        let top = ui.cursor().top();
        ui.set_width(width);
        // The header: the app icon, the name and the version.
        ui.horizontal(|ui| {
            let side = layout.logo;
            let (place, _) = ui.allocate_exact_size(egui::vec2(side, side), egui::Sense::hover());
            brand::paint(ui, &tokens, AppIcon::Part, place, self.dark);
            ui.add_space(tokens.inset * 0.6);
            ui.vertical(|ui| {
                ui.spacing_mut().item_spacing.y = 0.0;
                ui.label(
                    egui::RichText::new(super::PRODUCT)
                        .font(egui::FontId::new(
                            if layout.spacing < 1.0 { 22.0 } else { 26.0 },
                            heading_family(ui),
                        ))
                        .color(color(tokens.text)),
                );
                // The version, and beside it Check for updates. The row is
                // as high as its line: egui's horizontal row would be as
                // high as a control.
                let line = ui.fonts_mut(|f| f.row_height(&kit.font()));
                ui.spacing_mut().interact_size.y = line;
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = tokens.nav_gap * 1.5;
                    ui.label(
                        egui::RichText::new(format!("Version {}", super::help::VERSION))
                            .font(kit.font())
                            .color(color(tokens.text_dim)),
                    );
                    self.update_link(ui, &kit, line);
                });
            });
        });
        ui.add_space(space * 0.4);
        kit.paragraph(
            ui,
            "Parametric CAD built with and for AI. Start a document, open one, or let an agent model while you watch.",
            true,
        );
        ui.add_space(space * 0.4);
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing.x = tokens.nav_gap;
            let new = kit.button(ui, Button::primary("New part").icon(Glyph::Part));
            self.start.hits.push(("new".to_string(), new.rect));
            if new.clicked() {
                self.request_file_action(FileAction::New);
            }
            let assembly = kit.button(ui, Button::secondary("New assembly").icon(Glyph::Assembly));
            self.start
                .hits
                .push(("new-assembly".to_string(), assembly.rect));
            if assembly.clicked() {
                self.request_file_action(FileAction::NewAssembly);
            }
            let open = kit.button(ui, Button::secondary("Open…").icon(Glyph::Folder));
            self.start.hits.push(("open".to_string(), open.rect));
            if open.clicked() {
                self.request_file_action(FileAction::Open);
            }
        });
        // After an update, once: one line that says what is new and how
        // many results may differ, until it is closed (`whats_new.rs`).
        // Nothing otherwise.
        if self.state.whats_new.card && self.whats_new().is_some() {
            ui.add_space(space);
            let place = super::whats_new::CardPlace {
                room: self.start.room,
            };
            self.whats_new_card(ui, &kit, width, place);
            ui.add_space(space * 0.8);
        } else {
            ui.add_space(space * 1.6);
        }
        self.section_row(ui, &kit, width);
        ui.add_space(space * 0.3);
        self.section_hint(ui, &kit, width);
        ui.add_space(space * 0.4);
        self.example_grid(ui, &kit, width);
        ui.add_space(space * 1.2);
        kit.divider(ui);
        ui.add_space(space * 0.8);
        // Side by side; on a narrow screen (a phone) one under the other.
        let stacked = width < tokens.start_stacked_width;
        let gap = tokens.inset * 4.0;
        let left = if stacked {
            width
        } else {
            ((width - gap) * 0.38).max(0.0)
        };
        let right = if stacked {
            width
        } else {
            (width - gap - left).max(0.0)
        };
        let row = if stacked {
            egui::Layout::top_down(egui::Align::Min)
        } else {
            egui::Layout::left_to_right(egui::Align::Min)
        };
        ui.with_layout(row, |ui| {
            // The gap is all there is between the columns: the item
            // spacing beside it would push the right column past the
            // examples' right edge.
            let spacing = ui.spacing().item_spacing.x;
            if !stacked {
                ui.spacing_mut().item_spacing.x = 0.0;
            }
            ui.allocate_ui_with_layout(
                egui::vec2(left, 0.0),
                egui::Layout::top_down(egui::Align::Min),
                |ui| {
                    ui.spacing_mut().item_spacing.x = spacing;
                    ui.set_width(left);
                    kit.section_header(ui, "Recent");
                    ui.add_space(tokens.nav_spacing);
                    if cfg!(target_arch = "wasm32") {
                        kit.paragraph(ui, "The browser keeps no recent files.", true);
                    } else {
                        self.recent_links(ui, &kit);
                    }
                },
            );
            ui.add_space(if stacked { space } else { gap });
            ui.allocate_ui_with_layout(
                egui::vec2(right, 0.0),
                egui::Layout::top_down(egui::Align::Min),
                |ui| {
                    ui.spacing_mut().item_spacing.x = spacing;
                    ui.set_width(right);
                    self.agent_block(ui, &kit);
                },
            );
        });
        ui.add_space(space);
        // The whole screen's content, for the test that it stays inside
        // the window.
        let rect = egui::Rect::from_min_max(
            egui::pos2(ui.min_rect().left(), top),
            egui::pos2(ui.min_rect().left() + width, ui.min_rect().bottom()),
        );
        self.start.hits.push(("card".to_string(), rect));
    }

    /// Beside the version: *Check for updates*, which opens the website's
    /// page for this version in the browser, as Help › Check for updates…
    /// does (3DCraft itself does not connect). A link is text: on the
    /// desktop it is as high as the `line` it stands on, so the header keeps
    /// its height and the cards their room in a low window; with touch
    /// sizes a finger's height. Not in the browser, which always runs the
    /// latest version.
    fn update_link(&mut self, ui: &mut egui::Ui, kit: &Kit, line: f32) {
        let Some(url) = super::help::update_url(cfg!(target_arch = "wasm32")) else {
            return;
        };
        let mut text = *kit;
        text.t.control_height = line;
        let link = text
            .button(
                ui,
                Button::link(super::help::UPDATE_LINK).icon(Glyph::External),
            )
            .on_hover_text(super::help::UPDATE_HINT);
        self.start
            .hits
            .push(("check-updates".to_string(), link.rect));
        if link.clicked() {
            self.open_external(ui.ctx(), super::help::External::Url(url.to_string()));
        }
    }

    /// "Examples" and, at the right (under it on a phone), the sections
    /// as a segmented control with their line icons; a click shows that
    /// section's cards. A single section shows only the heading.
    fn section_row(&mut self, ui: &mut egui::Ui, kit: &Kit, width: f32) {
        let sections: Vec<ExampleSection> = ExampleSection::ALL
            .into_iter()
            .filter(|section| EXAMPLES.iter().any(|e| e.section == *section))
            .collect();
        if !sections.contains(&self.start.section) {
            self.start.section = sections.first().copied().unwrap_or_default();
        }
        // With the line icons where they fit, else the words alone (a
        // narrow phone).
        let mut segments: Vec<Segment<'_>> = sections
            .iter()
            .map(|section| Segment::IconText(section.glyph(), section.title()))
            .collect();
        if kit.segmented_width(ui, &segments) > width {
            segments = sections
                .iter()
                .map(|section| Segment::Text(section.title()))
                .collect();
        }
        let mut chosen = sections
            .iter()
            .position(|s| *s == self.start.section)
            .unwrap_or(0);
        let mut show = |ui: &mut egui::Ui| {
            let choice = kit.segmented(ui, &mut chosen, &segments);
            for (section, rect) in sections.iter().zip(&choice.items) {
                self.start
                    .hits
                    .push((format!("section:{}", section.word()), *rect));
            }
        };
        let narrow = width < self.tokens.start_stacked_width;
        if sections.len() < 2 {
            kit.section_header(ui, "Examples");
        } else if narrow {
            kit.section_header(ui, "Examples");
            ui.add_space(self.tokens.nav_spacing);
            show(ui);
        } else {
            ui.horizontal(|ui| {
                kit.section_header(ui, "Examples");
                // At the right: the control is one allocation.
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), show);
            });
        }
        if let Some(section) = sections.get(chosen) {
            self.start.section = *section;
        }
    }

    /// Under the sections: what the section shown holds and how its
    /// examples open, and at the right *More examples*, which opens the
    /// galleries on the website in the browser (as Help opens the guide).
    /// On a phone the link goes under the line.
    fn section_hint(&mut self, ui: &mut egui::Ui, kit: &Kit, width: f32) {
        let hint = self.start.section.hint();
        let url = self.start.section.more_url();
        let more = |shell: &mut Self, ui: &mut egui::Ui| {
            let link = kit
                .button(ui, Button::link("More examples").icon(Glyph::External))
                .on_hover_text(&url);
            shell
                .start
                .hits
                .push(("more-examples".to_string(), link.rect));
            if link.clicked() {
                shell.open_external(ui.ctx(), super::help::External::Url(url.clone()));
            }
        };
        if width < self.tokens.start_stacked_width {
            kit.paragraph(ui, hint, true);
            more(self, ui);
            return;
        }
        ui.horizontal(|ui| {
            ui.set_width(width);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                more(self, ui);
                ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| {
                    let mut job = egui::text::LayoutJob::single_section(
                        hint.to_string(),
                        egui::TextFormat::simple(kit.font(), color(self.tokens.text_dim)),
                    );
                    job.wrap =
                        egui::text::TextWrapping::truncate_at_width(ui.available_width().max(1.0));
                    ui.label(job).on_hover_text(hint);
                });
            });
        });
    }

    /// The examples of the section shown as cards: the thumbnail with the
    /// app icon's badge of its kind at its corner (a part, a Jig, an
    /// assembly), *Start here* on the few a newcomer opens first and, for
    /// one that takes a while to open, about how long; under it the name
    /// and what it shows. A click opens it in a new document.
    fn example_grid(&mut self, ui: &mut egui::Ui, kit: &Kit, width: f32) {
        let tokens = self.tokens;
        let layout = self
            .start
            .layout
            .unwrap_or_else(|| StartLayout::for_room(egui::vec2(width, ROOMY_HEIGHT)));
        let gap = tokens.inset * if layout.spacing < 1.0 { 1.4 } else { 2.0 };
        let (per_row, thumb) = layout.cards(width, gap);
        let compact = thumb.x < 150.0;
        let thumbs: Vec<Option<egui::TextureId>> = self
            .start
            .pictures
            .as_ref()
            .map(|p| {
                p.thumbs
                    .iter()
                    .map(|t| t.as_ref().map(egui::TextureHandle::id))
                    .collect()
            })
            .unwrap_or_default();
        let section = self.start.section;
        let shown: Vec<&'static Example> =
            EXAMPLES.iter().filter(|e| e.section == section).collect();
        for (row, examples) in shown.chunks(per_row).enumerate() {
            if row > 0 {
                ui.add_space(gap * 0.6);
            }
            // The name and what it shows, each on up to two lines at the
            // card's width, cut with an ellipsis after that (the card's
            // tooltip has both in full); the row as high as its tallest.
            let texts: Vec<CardText> = examples
                .iter()
                .map(|e| card_text(ui, kit, &tokens, e, thumb.x))
                .collect();
            let text_height = texts.iter().map(CardText::height).fold(0.0, f32::max);
            let card = egui::vec2(thumb.x, thumb.y + CARD_TEXT_TOP + text_height + 2.0);
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = gap;
                for (&example, text) in examples.iter().zip(texts) {
                    let index = EXAMPLES.iter().position(|e| e.id == example.id);
                    let (rect, response) = ui.allocate_exact_size(card, egui::Sense::click());
                    let response = response
                        .on_hover_text(card_tooltip(example))
                        .on_hover_cursor(egui::CursorIcon::PointingHand);
                    let painter = ui.painter_at(rect.expand(3.0));
                    let image = egui::Rect::from_min_size(rect.min, thumb);
                    let radius = egui::CornerRadius::same(tokens.thumb_radius);
                    if let Some(Some(id)) = index.and_then(|i| thumbs.get(i)) {
                        egui::Image::new((*id, thumb))
                            .corner_radius(radius)
                            .paint_at(ui, image);
                    } else {
                        painter.rect_filled(image, radius, color(tokens.viewport_background));
                    }
                    // Its kind: the app icon's badge.
                    let inset = tokens.nav_spacing * if compact { 1.5 } else { 2.0 };
                    let side = if compact {
                        tokens.card_badge * 0.8
                    } else {
                        tokens.card_badge
                    };
                    let place = egui::Rect::from_min_size(
                        image.min + egui::vec2(inset, inset),
                        egui::vec2(side, side),
                    );
                    brand::paint(ui, &tokens, example_icon(example), place, false);
                    if example.start_here() {
                        tag(
                            &painter,
                            kit,
                            "Start here",
                            image.right_top() + egui::vec2(-inset, inset),
                            egui::Align2::RIGHT_TOP,
                            (tokens.accent, tokens.knob),
                        );
                    }
                    if let Some(seconds) = seconds_text(example.seconds()) {
                        tag(
                            &painter,
                            kit,
                            &seconds,
                            image.right_bottom() + egui::vec2(-inset, -inset),
                            egui::Align2::RIGHT_BOTTOM,
                            (tokens.plate_fill, tokens.plate_text),
                        );
                    }
                    // The ring of the info accent: a click here opens, it
                    // does not act on the document.
                    if response.hovered() || response.has_focus() {
                        painter.rect_stroke(
                            image,
                            radius,
                            egui::Stroke::new(2.0, color(tokens.info_accent)),
                            egui::StrokeKind::Outside,
                        );
                    }
                    let mut y = image.max.y + CARD_TEXT_TOP;
                    for (galley, ink) in
                        [(text.title, tokens.text), (text.summary, tokens.text_dim)]
                    {
                        let h = galley.size().y;
                        painter.galley(egui::pos2(rect.min.x + 2.0, y), galley, color(ink));
                        y += h;
                    }
                    self.start
                        .hits
                        .push((format!("example:{}", example.id), rect));
                    if response.clicked() {
                        self.choose_example(example);
                    }
                }
            });
        }
    }

    /// "Connect an AI agent": the same panel as the popover over the pill
    /// (switch, work folder, `claude mcp add …`, other clients); in the
    /// browser a banner that says agents need the desktop app.
    fn agent_block(&mut self, ui: &mut egui::Ui, kit: &Kit) {
        if cfg!(target_arch = "wasm32") {
            kit.banner(
                ui,
                BannerKind::Info,
                None,
                "In the browser an agent cannot drive 3DCraft yet. Use the desktop app to connect one.",
                |_, _| {},
            );
            return;
        }
        let hits = self.agents_panel(ui, kit);
        self.start.hits.extend(hits);
    }
}

/// The kind of document an example opens as, for its badge.
fn example_icon(example: &Example) -> AppIcon {
    match example.section {
        ExampleSection::Parts => AppIcon::Part,
        ExampleSection::Jigs => AppIcon::Jig,
        ExampleSection::Assemblies => AppIcon::Assembly,
    }
}

/// What a card's tooltip says: its name and what it shows, how it opens,
/// and how long that takes when it is not at once.
pub fn card_tooltip(example: &Example) -> String {
    let opens = match example.section {
        ExampleSection::Parts => "A part: opens with its history to play back.",
        ExampleSection::Jigs => "A Jig: opens on its form.",
        ExampleSection::Assemblies => "An assembly: opens with its player.",
    };
    let mut text = format!("{}: {}\n{opens}", example.title, example.summary);
    if let Some(seconds) = seconds_text(example.seconds()) {
        text.push_str(&format!("\nOpens in {seconds} (longer in the browser)."));
    }
    text
}

/// How long an example takes to open, in words, when it is a second or
/// more (rounded): `about 3 s`; `None` for one that opens at once.
pub fn seconds_text(seconds: f32) -> Option<String> {
    if !seconds.is_finite() || seconds < 1.0 {
        return None;
    }
    Some(format!("about {:.0} s", seconds.round()))
}

/// The room between a card's picture and its name, in points.
const CARD_TEXT_TOP: f32 = 4.0;

/// The most lines a card's name, and what it shows, take.
const CARD_TEXT_LINES: usize = 2;

/// A card's name and what it shows, laid out at its width.
struct CardText {
    title: std::sync::Arc<egui::Galley>,
    summary: std::sync::Arc<egui::Galley>,
}

impl CardText {
    fn height(&self) -> f32 {
        self.title.size().y + self.summary.size().y
    }

    /// Whether either was cut (its tooltip has it in full).
    #[cfg(test)]
    fn cut(&self) -> bool {
        self.title.elided || self.summary.elided
    }
}

/// `example`'s name (the font of the text) and what it shows (the small
/// font, dim), each on up to [`CARD_TEXT_LINES`] lines `width` wide, cut
/// with an ellipsis after that.
fn card_text(
    ui: &egui::Ui,
    kit: &Kit,
    tokens: &crate::theme::Tokens,
    example: &Example,
    width: f32,
) -> CardText {
    let lay = |text: &str, font: egui::FontId, ink: crate::theme::Rgb| {
        let mut job = egui::text::LayoutJob::single_section(
            text.to_string(),
            egui::TextFormat::simple(font, color(ink)),
        );
        job.wrap = egui::text::TextWrapping {
            max_width: (width - 4.0).max(1.0),
            max_rows: CARD_TEXT_LINES,
            break_anywhere: false,
            overflow_character: Some('…'),
        };
        ui.painter().layout_job(job)
    };
    CardText {
        title: lay(example.title, kit.font(), tokens.text),
        summary: lay(example.summary, kit.small_font(), tokens.text_dim),
    }
}

/// A small tag on a thumbnail (*Start here*, how long it takes): `text`
/// in the small font on a pill of `fill` with `ink`, placed at `at` by
/// `align`. Sized as the kit's chip: its height, half of it beside the
/// text on either side, and the radius of a pill of that height.
fn tag(
    painter: &egui::Painter,
    kit: &Kit,
    text: &str,
    at: egui::Pos2,
    align: egui::Align2,
    (fill, ink): (crate::theme::Rgb, crate::theme::Rgb),
) {
    let galley = painter.layout_no_wrap(text.to_string(), kit.small_font(), color(ink));
    let h = kit.t.chip_height;
    let size = egui::vec2(galley.size().x + h, h);
    let rect = align.anchor_size(at, size);
    painter.rect_filled(
        rect,
        egui::CornerRadius::same(crate::kit::controls::radius_of(h)),
        color(fill),
    );
    painter.galley(rect.center() - galley.size() * 0.5, galley, color(ink));
}

/// The headings' family where the fonts in force have one (Semi Bold).
fn heading_family(ui: &egui::Ui) -> egui::FontFamily {
    ui.style()
        .text_styles
        .get(&egui::TextStyle::Heading)
        .map_or(egui::FontFamily::Proportional, |font| font.family.clone())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_step_that_fails_closes_the_new_document_again() {
        let broken = Example::script(
            "broken",
            "Broken",
            "a step that fails",
            r#"[["feature.block", {"size": [1, 2, 3]}], ["feature.fillet", {"edges": "nope"}]]"#,
        );
        let mut session = Session::new(craft3d_engine::Workspace::none());
        session.execute("file.new", &json!({})).unwrap();
        let error = run_example(&mut session, &broken).unwrap_err();
        assert!(error.contains("step 1 (feature.fillet)"), "{error}");
        // The document that was open before stays, alone and active.
        assert_eq!(session.document_statuses().len(), 1);
        // A script that does not read opens nothing.
        let unreadable = Example {
            source: Source::Script("{"),
            ..broken
        };
        assert!(run_example(&mut session, &unreadable).is_err());
        let not_steps = Example {
            source: Source::Script(r#"{"steps": 1}"#),
            ..broken
        };
        assert!(run_example(&mut session, &not_steps).is_err());
        // A published file that is no document, or not what its name
        // says, opens nothing either.
        for (name, bytes) in [
            ("bad.3dcraftjig", &b"not a zip"[..]),
            ("bad.3dcraftasm", &b""[..]),
        ] {
            let bad = Example {
                source: Source::File { name, bytes },
                ..broken
            };
            assert!(run_example(&mut session, &bad).is_err());
        }
        assert_eq!(session.document_statuses().len(), 1);
    }

    /// An assembly's player is put on its motion only once it is open: an
    /// open that fails leaves the player of the document still shown as it
    /// was (before 2026-11-10 the click set it at once).
    #[test]
    fn a_failed_open_leaves_the_player_as_it_was() {
        let mut session = Session::new(craft3d_engine::Workspace::none());
        session.execute("file.new", &json!({})).unwrap();
        session
            .execute("feature.block", &json!({"size": [1, 2, 3]}))
            .unwrap();
        let mut shell = Shell::new();
        assert!(!shell.state.timeline.motion);
        static BROKEN: Example = Example {
            id: "broken-assembly",
            title: "Broken",
            summary: "no document",
            section: ExampleSection::Assemblies,
            source: Source::File {
                name: "broken.3dcraftasm",
                bytes: b"not a zip",
            },
            thumb: &[],
            seconds: 0.0,
            start: false,
        };
        shell.choose_example(&BROKEN);
        assert!(!shell.state.timeline.motion, "not before it is open");
        let example = shell.take_example().unwrap();
        let outcome = run_example(&mut session, example);
        assert!(outcome.is_err());
        shell.example_opened(&outcome);
        assert!(!shell.state.timeline.motion, "the part's player as it was");
        assert_eq!(shell.state.panels.side_tab, crate::state::SideTab::Features);
        assert!(!shell.params.opens_on_player);
        // The document that was shown is still the one, alone.
        assert_eq!(session.document_statuses().len(), 1);
        // A part that opens: as it was.
        shell.example_opened(&Ok(json!({"example": "x", "opened": {"features": 1}})));
        assert!(!shell.state.timeline.motion);
        assert_eq!(shell.state.panels.side_tab, crate::state::SideTab::Features);
        assert!(!shell.params.opens_on_player);
        // An assembly that opens: its player on its motion, on the tab
        // that carries it.
        shell.example_opened(&Ok(json!({"example": "x", "opened": {"assembly": true}})));
        assert!(shell.state.timeline.motion);
        assert_eq!(shell.state.panels.side_tab, crate::state::SideTab::Assembly);
        assert!(shell.params.opens_on_player);
    }

    #[test]
    fn a_short_window_gets_the_compact_layout() {
        let roomy = StartLayout::for_room(egui::vec2(1500.0, 900.0));
        assert_eq!((roomy.per_row, roomy.logo), (5, 46.0));
        assert_eq!(roomy.width, START_WIDTH);
        // Five cards fill the content's width (board f1).
        let (per_row, thumb) = roomy.cards(START_WIDTH, 20.0);
        assert_eq!(per_row, 5);
        assert!(
            (thumb.x * 5.0 + 80.0 - START_WIDTH).abs() < 0.5,
            "{thumb:?}"
        );
        // On a phone, two to a row, and three on a tablet: across the
        // whole row.
        let phone = StartLayout::for_room(egui::vec2(358.0, 780.0));
        let (two, each) = phone.cards(358.0, 20.0);
        assert_eq!(two, 2);
        assert!((each.x * 2.0 + 20.0 - 358.0).abs() < 0.5, "{each:?}");
        let tablet = StartLayout::for_room(egui::vec2(728.0, 900.0));
        let (three, each) = tablet.cards(728.0, 20.0);
        assert_eq!(three, 3);
        assert!((each.x * 3.0 + 40.0 - 728.0).abs() < 0.5, "{each:?}");
        for room in [
            egui::vec2(1240.0, 716.0),
            egui::vec2(1326.0, 684.0),
            egui::vec2(984.0, 616.0),
        ] {
            let compact = StartLayout::for_room(room);
            // At most two rows of five per section.
            assert_eq!(compact.per_row, 5);
            for section in ExampleSection::ALL {
                let count = EXAMPLES.iter().filter(|e| e.section == section).count();
                assert!(count.div_ceil(compact.per_row) <= 2, "{section:?}");
            }
            assert!(compact.width <= room.x);
            assert!(compact.thumb.y < roomy.thumb.y && compact.logo < roomy.logo);
            assert!(compact.spacing < roomy.spacing);
        }
    }

    #[test]
    fn the_logo_and_every_thumbnail_decode() {
        let logo = decode_png(LOGO).unwrap();
        assert_eq!(logo.size, [128, 128]);
        for example in EXAMPLES {
            let thumb = decode_png(example.thumb).unwrap();
            assert_eq!(thumb.size, [240, 180], "{}", example.id);
        }
        assert!(decode_png(b"").is_none());
        assert!(decode_png(b"not a png").is_none());
        let mut cut = LOGO.to_vec();
        cut.truncate(LOGO.len() / 2);
        assert!(decode_png(&cut).is_none());
    }

    /// Every example is a published file of its section's kind that
    /// opens without a file of its own: a part as a part, a Jig in use, an
    /// assembly as an assembly; and a script example reads as steps.
    #[test]
    fn every_example_opens_as_its_kind() {
        let mut session = Session::new(craft3d_engine::Workspace::none());
        for example in EXAMPLES {
            let name = example.file().unwrap();
            assert!(
                name.ends_with(match example.section {
                    ExampleSection::Parts => ".3dcraft",
                    ExampleSection::Jigs => ".3dcraftjig",
                    ExampleSection::Assemblies => ".3dcraftasm",
                }),
                "{}: {name}",
                example.id
            );
            assert!(example_steps(example).is_none());
            let opened = run_example(&mut session, example)
                .unwrap_or_else(|e| panic!("{}: {e}", example.id));
            let opened = &opened["opened"];
            assert_eq!(
                opened["jigInUse"] == true,
                example.section == ExampleSection::Jigs,
                "{opened}"
            );
            assert_eq!(
                opened["assembly"] == true,
                example.section == ExampleSection::Assemblies,
                "{opened}"
            );
            assert!(session.document_status().unwrap().path.is_none());
            assert_eq!(super::example(example.id), Some(example));
            session
                .execute("file.close", &json!({"discard": true}))
                .unwrap();
        }
        assert_eq!(super::example("nope"), None);
        // The first two are the ones a newcomer starts with, and only they.
        let start: Vec<&str> = EXAMPLES
            .iter()
            .filter(|e| e.start_here())
            .map(|e| e.id)
            .collect();
        assert_eq!(start, ["steel-bookend", "t-slot-profile"]);
        // A script example reads as steps.
        let script = Example::script(
            "s",
            "S",
            "a block",
            r#"[["feature.block", {"size": [1, 2, 3]}]]"#,
        );
        assert_eq!(example_steps(&script).unwrap().unwrap().len(), 1);
        assert_eq!(script.file(), None);
    }

    /// At the width five cards get in the row (1000 points), every name
    /// and summary takes at most two lines; one that is cut shows in full
    /// in the card's tooltip.
    #[test]
    fn a_card_shows_its_name_and_summary_on_up_to_two_lines() {
        let ctx = egui::Context::default();
        let tokens = crate::theme::Tokens::default();
        let (mut checked, mut cut) = (0, 0);
        let mut output = ctx.run_ui(egui::RawInput::default(), |ui| {
            let kit = Kit::panel(&tokens);
            let layout = StartLayout::for_room(egui::vec2(START_WIDTH, 700.0));
            let (per_row, thumb) = layout.cards(START_WIDTH, tokens.inset * 1.4);
            assert_eq!(per_row, 5);
            assert!(thumb.x > 180.0, "the cards fill the row: {thumb:?}");
            for example in EXAMPLES {
                let text = card_text(ui, &kit, &tokens, example, thumb.x);
                assert!(text.title.rows.len() <= CARD_TEXT_LINES, "{}", example.id);
                assert!(text.summary.rows.len() <= CARD_TEXT_LINES, "{}", example.id);
                if text.cut() {
                    cut += 1;
                    let tip = card_tooltip(example);
                    assert!(
                        tip.contains(example.title) && tip.contains(example.summary),
                        "{tip}"
                    );
                }
                checked += 1;
            }
        });
        // The font atlas the layout filled is not shown anywhere.
        output.textures_delta.clear();
        assert_eq!(checked, EXAMPLES.len());
        // Most fit whole.
        assert!(cut * 2 < checked, "{cut} of {checked} cut");
    }

    #[test]
    fn a_card_says_how_long_a_slow_example_takes() {
        assert_eq!(seconds_text(0.0), None);
        assert_eq!(seconds_text(0.97), None);
        assert_eq!(seconds_text(1.06).as_deref(), Some("about 1 s"));
        assert_eq!(seconds_text(2.52).as_deref(), Some("about 3 s"));
        assert_eq!(seconds_text(f32::NAN), None);
        assert_eq!(seconds_text(f32::INFINITY), None);
        let slow = EXAMPLES.iter().find(|e| e.seconds() >= 1.0).unwrap();
        assert!(card_tooltip(slow).contains("Opens in about"), "{}", slow.id);
        let quick = EXAMPLES.iter().find(|e| e.seconds() < 1.0).unwrap();
        assert!(!card_tooltip(quick).contains("Opens in"), "{}", quick.id);
        for example in EXAMPLES {
            let tip = card_tooltip(example);
            assert!(tip.starts_with(example.title), "{tip}");
            let says = match example.section {
                ExampleSection::Parts => "history",
                ExampleSection::Jigs => "form",
                ExampleSection::Assemblies => "player",
            };
            assert!(tip.contains(says), "{tip}");
        }
    }

    /// A window started with `--control PORT --control-token-file FILE`
    /// is not announced for discovery: what is copied names its port and
    /// the token file (the path, never the token), so the bridge reaches
    /// that window instead of saying "switch on Allow AI agents"
    /// (2026-11-04, the end-to-end user test).
    #[test]
    fn the_copied_command_names_a_window_started_on_its_own_port() {
        let setup = AgentSetup {
            cli: "/opt/3dcraft/craft3d-cli".to_string(),
            cli_prefix: Vec::new(),
            windows: false,
            cli_on_path: false,
            window: Some((7911, "/home/me/my token".to_string())),
        };
        let config: Value = serde_json::from_str(&setup.mcp_config()).unwrap();
        assert_eq!(
            config["mcpServers"]["3dcraft"]["args"],
            json!([
                "mcp",
                "--bridge",
                "7911",
                "--control-token-file",
                "/home/me/my token"
            ])
        );
        // `--scope user` since 2026-12-14 (an expectation changed): Claude
        // Code keeps a server added without a scope for the folder the line
        // was run in only ("Local scope is the default", "`user`: available
        // to you across all projects", code.claude.com/docs/en/mcp), and
        // `craft3d-cli mcp setup` prints the line with it.
        assert_eq!(
            setup.claude_command(),
            "claude mcp add --scope user 3dcraft -- /opt/3dcraft/craft3d-cli mcp --bridge 7911 --control-token-file '/home/me/my token'"
        );
    }

    /// What is copied names the bridge only: no port and no token
    /// (2026-11-02: the bridge finds the window and its token itself).
    #[test]
    fn the_mcp_configuration_starts_the_bridge_and_holds_no_secret() {
        let setup = AgentSetup {
            cli: "/opt/3dcraft/craft3d-cli".to_string(),
            cli_prefix: Vec::new(),
            windows: false,
            cli_on_path: false,
            window: None,
        };
        let config: Value = serde_json::from_str(&setup.mcp_config()).unwrap();
        assert_eq!(
            config,
            json!({"mcpServers": {"3dcraft": {
                "command": "/opt/3dcraft/craft3d-cli",
                "args": ["mcp", "--bridge"]
            }}})
        );
        // `--scope user` since 2026-12-14 (an expectation changed): Claude
        // Code keeps a server added without a scope for the folder the line
        // was run in only ("Local scope is the default", "`user`: available
        // to you across all projects", code.claude.com/docs/en/mcp), and
        // `craft3d-cli mcp setup` prints the line with it.
        assert_eq!(
            setup.claude_command(),
            "claude mcp add --scope user 3dcraft -- /opt/3dcraft/craft3d-cli mcp --bridge"
        );
        for text in [setup.mcp_config(), setup.claude_command()] {
            assert!(!text.contains("token") && !text.contains("7878"), "{text}");
            assert!(!text.contains('~'), "nothing expands `~` there: {text}");
        }
        // Paths with quotes and backslashes stay valid JSON.
        let odd = AgentSetup {
            cli: r#"C:\3D "Craft"\craft3d-cli.exe"#.to_string(),
            cli_prefix: Vec::new(),
            windows: true,
            cli_on_path: false,
            window: None,
        };
        let config: Value = serde_json::from_str(&odd.mcp_config()).unwrap();
        assert_eq!(
            config["mcpServers"]["3dcraft"]["command"],
            r#"C:\3D "Craft"\craft3d-cli.exe"#
        );
        // The AppImage runs the command line as `<AppImage> cli`.
        let appimage = AgentSetup {
            cli: "/home/me/Apps/3DCraft-0.1.0-x86_64.AppImage".to_string(),
            cli_prefix: vec!["cli".to_string()],
            windows: false,
            cli_on_path: false,
            window: None,
        };
        let config: Value = serde_json::from_str(&appimage.mcp_config()).unwrap();
        assert_eq!(
            config["mcpServers"]["3dcraft"]["args"],
            json!(["cli", "mcp", "--bridge"])
        );
        assert!(
            appimage
                .claude_command()
                .ends_with("x86_64.AppImage cli mcp --bridge")
        );
    }

    #[test]
    fn command_lines_quote_paths_with_spaces_per_platform() {
        assert_eq!(
            shell_word("/opt/x/craft3d-cli", false),
            "/opt/x/craft3d-cli"
        );
        assert_eq!(shell_word("/home/a b/t", false), "'/home/a b/t'");
        assert_eq!(shell_word("it's", false), r"'it'\''s'");
        assert_eq!(shell_word("", false), "''");
        assert_eq!(
            shell_word(r"C:\Program Files\3DCraft\craft3d-cli.exe", true),
            r#""C:\Program Files\3DCraft\craft3d-cli.exe""#
        );
        assert_eq!(shell_word(r"C:\x\t.token", true), r"C:\x\t.token");
        let windows = AgentSetup {
            cli: r"C:\Program Files\3DCraft\craft3d-cli.exe".to_string(),
            cli_prefix: Vec::new(),
            windows: true,
            cli_on_path: false,
            window: None,
        };
        // With `--scope user` since 2026-12-14 (see above).
        assert_eq!(
            windows.claude_command(),
            r#"claude mcp add --scope user 3dcraft -- "C:\Program Files\3DCraft\craft3d-cli.exe" mcp --bridge"#
        );
        let posix = AgentSetup {
            cli: "/opt/3D Craft/craft3d-cli".to_string(),
            cli_prefix: Vec::new(),
            windows: false,
            cli_on_path: false,
            window: None,
        };
        assert_eq!(
            posix.claude_command(),
            "claude mcp add --scope user 3dcraft -- '/opt/3D Craft/craft3d-cli' mcp --bridge"
        );
    }

    /// A `,` or `=` in a Windows path: Command Prompt ends a program's name
    /// at either, PowerShell reads a bare `,` as a list; so the path is
    /// quoted, as the program of the `mcp setup` line (then PowerShell's
    /// form) and as an argument in the tools' lines. A POSIX shell takes
    /// both as they are (2026-12-14, the second look's S1).
    #[test]
    fn on_windows_a_comma_or_an_equals_sign_is_quoted_too() {
        let path = r"C:\Tools\a,b=c\craft3d-cli.exe";
        assert_eq!(shell_word(path, true), format!("\"{path}\""));
        assert_eq!(shell_word(r"C:\a,b\t", true), r#""C:\a,b\t""#);
        assert_eq!(shell_word(r"C:\a=b\t", true), r#""C:\a=b\t""#);
        assert_eq!(shell_word("/opt/a,b=c/cli", false), "/opt/a,b=c/cli");
        let setup = AgentSetup {
            cli: path.to_string(),
            cli_prefix: Vec::new(),
            windows: true,
            cli_on_path: false,
            window: None,
        };
        assert!(setup.setup_for_powershell());
        assert_eq!(
            setup.setup_command(),
            r#"& "C:\Tools\a,b=c\craft3d-cli.exe" mcp setup"#
        );
        assert_eq!(
            setup.claude_command(),
            r#"claude mcp add --scope user 3dcraft -- "C:\Tools\a,b=c\craft3d-cli.exe" mcp --bridge"#
        );
    }

    /// What the agent panel shows for each AI tool (2026-12-14): the line
    /// to run for Claude Code and Codex, else JSON that parses, with the
    /// fields each tool's own documentation gives (plan/mcp-setup/RECORDS.md
    /// of the workshop: Cursor's `type`, VS Code's `type` and `tools`, Zed's
    /// `context_servers` and `env`), which are those `craft3d-cli mcp setup`
    /// writes (`apps/craft3d`'s
    /// `the_panel_shows_what_mcp_setup_writes_for_every_tool` compares the
    /// two). A path with a space stays one word or one string; the sentence
    /// says the tool's file as a person writes it on each platform.
    #[test]
    fn each_ai_tool_gets_its_own_text_and_where_it_goes() {
        let cli = "/opt/3D Craft/craft3d-cli";
        let setup = AgentSetup {
            cli: cli.to_string(),
            cli_prefix: Vec::new(),
            windows: false,
            cli_on_path: false,
            window: None,
        };
        let bridge = json!(["mcp", "--bridge"]);
        let plain = json!({"command": cli, "args": bridge});
        let typed = json!({"type": "stdio", "command": cli, "args": bridge});
        let tools = json!({"type": "stdio", "command": cli, "args": bridge, "tools": ["*"]});
        let zed = json!({"command": cli, "args": bridge, "env": {}});
        let mut places = Vec::new();
        for client in McpClient::ALL {
            let shown = setup.client_setup(client);
            assert_eq!(shown.client, client);
            places.push(shown.place.clone());
            let expected = match client {
                McpClient::ClaudeCode => {
                    assert_eq!(
                        shown.text,
                        "claude mcp add --scope user 3dcraft -- '/opt/3D Craft/craft3d-cli' mcp --bridge"
                    );
                    assert_eq!(shown.program, "claude");
                    assert!(shown.place.contains("terminal"), "{}", shown.place);
                    continue;
                }
                McpClient::Codex => {
                    assert_eq!(
                        shown.text,
                        "codex mcp add 3dcraft -- '/opt/3D Craft/craft3d-cli' mcp --bridge"
                    );
                    assert_eq!(shown.program, "codex");
                    assert!(
                        shown.place.contains("~/.codex/config.toml"),
                        "{}",
                        shown.place
                    );
                    continue;
                }
                McpClient::ClaudeDesktop => json!({"mcpServers": {"3dcraft": plain}}),
                McpClient::Cursor => json!({"mcpServers": {"3dcraft": typed}}),
                McpClient::VsCode => json!({"mcpServers": {"3dcraft": tools}}),
                McpClient::Gemini => json!({"mcpServers": {"3dcraft": plain}}),
                McpClient::Devin => json!({"mcpServers": {"3dcraft": plain}}),
                McpClient::Zed => json!({"context_servers": {"3dcraft": zed}}),
                McpClient::Stdio => plain.clone(),
            };
            let value: Value = serde_json::from_str(&shown.text)
                .unwrap_or_else(|e| panic!("{client:?}: {e}\n{}", shown.text));
            assert_eq!(value, expected, "{client:?}");
            assert_eq!(shown.program, "");
            let key = match client {
                McpClient::Zed => Some("context_servers"),
                McpClient::Stdio => None,
                _ => Some("mcpServers"),
            };
            assert_eq!(shown.servers_key, key, "{client:?}");
        }
        // Where each goes, as a person writes it here.
        for (client, file) in [
            (McpClient::Cursor, "~/.cursor/mcp.json"),
            (McpClient::VsCode, "~/.copilot/mcp-config.json"),
            (McpClient::Gemini, "~/.gemini/settings.json"),
            (McpClient::Devin, "~/.config/devin/mcp_config.json"),
            (McpClient::Zed, "~/.config/zed/settings.json"),
            (McpClient::ClaudeDesktop, "claude_desktop_config.json"),
            (McpClient::Codex, "~/.codex/config.toml"),
        ] {
            let shown = setup.client_setup(client);
            assert!(shown.place.contains(file), "{client:?}: {}", shown.place);
            assert_eq!(shown.file.as_deref(), Some(file), "{client:?}");
        }
        assert!(
            setup
                .client_setup(McpClient::ClaudeDesktop)
                .place
                .contains("Edit Config")
        );
        for client in [McpClient::ClaudeCode, McpClient::Stdio] {
            assert_eq!(setup.client_setup(client).file, None, "{client:?}");
        }
        // Each tool its own sentence.
        let mut distinct = places.clone();
        distinct.sort();
        distinct.dedup();
        assert_eq!(distinct.len(), places.len(), "{places:#?}");
        // The fields in the order the tools' pages write them.
        let cursor = setup.client_setup(McpClient::Cursor).text;
        let at = |word: &str| cursor.find(word).unwrap();
        assert!(at("\"type\"") < at("\"command\"") && at("\"command\"") < at("\"args\""));
        // On Windows: the path in double quotes on a command line, whole in
        // JSON; the files under %USERPROFILE% and %APPDATA%.
        let windows = AgentSetup {
            cli: r"C:\Program Files\3DCraft\craft3d-cli.exe".to_string(),
            cli_prefix: Vec::new(),
            windows: true,
            cli_on_path: false,
            window: None,
        };
        assert_eq!(
            windows.client_setup(McpClient::Codex).text,
            r#"codex mcp add 3dcraft -- "C:\Program Files\3DCraft\craft3d-cli.exe" mcp --bridge"#
        );
        for client in McpClient::ALL {
            let shown = windows.client_setup(client);
            if shown.program.is_empty() {
                let value: Value = serde_json::from_str(&shown.text).unwrap();
                assert!(
                    value
                        .to_string()
                        .contains(r#""C:\\Program Files\\3DCraft\\craft3d-cli.exe""#),
                    "{client:?}: {value}"
                );
            }
            assert!(!shown.place.contains('~'), "{client:?}: {}", shown.place);
        }
        assert!(
            windows
                .client_setup(McpClient::Cursor)
                .place
                .contains(r"%USERPROFILE%\.cursor\mcp.json")
        );
        assert!(
            windows
                .client_setup(McpClient::Zed)
                .place
                .contains(r"%APPDATA%\Zed\settings.json")
        );
        // The AppImage: `cli` first, in every text.
        let appimage = AgentSetup {
            cli: "/home/me/Apps/3DCraft-0.4.0-x86_64.AppImage".to_string(),
            cli_prefix: vec!["cli".to_string()],
            windows: false,
            cli_on_path: false,
            window: None,
        };
        for client in McpClient::ALL {
            let text = appimage.client_setup(client).text;
            assert!(
                text.contains("x86_64.AppImage cli mcp --bridge")
                    || text.contains(r#"["cli", "mcp", "--bridge"]"#),
                "{client:?}: {text}"
            );
        }
        // Every tool at once: `mcp setup`, by the same program.
        assert_eq!(
            setup.setup_command(),
            "'/opt/3D Craft/craft3d-cli' mcp setup"
        );
        assert_eq!(
            appimage.setup_command(),
            "/home/me/Apps/3DCraft-0.4.0-x86_64.AppImage cli mcp setup"
        );
        // On Windows (2026-12-14, the review; an expectation changed: the
        // line was `"C:\…\craft3d-cli.exe" mcp setup`, which PowerShell
        // reads as an expression and refuses at `mcp`). Where the installer
        // put the program on the PATH: by its name, in every shell.
        let installed = AgentSetup {
            cli_on_path: true,
            ..windows.clone()
        };
        assert_eq!(installed.setup_command(), "craft3d-cli mcp setup");
        assert!(!installed.setup_for_powershell());
        // A quoted path elsewhere: PowerShell's call operator in front.
        assert_eq!(
            windows.setup_command(),
            r#"& "C:\Program Files\3DCraft\craft3d-cli.exe" mcp setup"#
        );
        assert!(windows.setup_for_powershell());
        // A path without a space needs neither.
        let plain = AgentSetup {
            cli: r"C:\Tools\craft3d-cli.exe".to_string(),
            ..windows.clone()
        };
        assert_eq!(plain.setup_command(), r"C:\Tools\craft3d-cli.exe mcp setup");
        assert!(!plain.setup_for_powershell() && !setup.setup_for_powershell());
        // The other lines keep the path: an argument, not the line's start.
        assert_eq!(
            installed.client_setup(McpClient::Codex).text,
            windows.client_setup(McpClient::Codex).text
        );
    }
}
