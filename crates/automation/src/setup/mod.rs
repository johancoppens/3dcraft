//! `craft3d-cli mcp setup`: the 3DCraft entry written into the MCP
//! configuration of the AI tools on this computer, so a person need not
//! merge JSON by hand (workshop issue 7).
//!
//! Not an engine command, on purpose: a command is reachable by agents over
//! MCP, and which programs an AI tool starts must stay the person's act, as
//! the switch *Allow AI agents* is. The CLI calls it; the window's panel may
//! later call the same [`plan`] and [`apply`] from the host (`apps/craft3d`)
//! and show the [`Planned`] list.
//!
//! - [`paths`]: which file each tool reads on each platform, from the tool's
//!   own documentation (the URLs are beside each path). Pure.
//! - [`json`]: the file edited as bytes. Every byte outside our entry stays
//!   as it was: the workspace's `serde_json` keeps no key order, so the file
//!   is never re-serialised; a scanner finds the spans of the members and
//!   the edit is a splice, parsed again and compared before anything is
//!   written. Pure.
//! - [`write`]: reading with a cap, the backup, the atomic replacement.
//!
//! Nothing here reads the environment: the caller builds [`Places`] (the
//! CLI from its environment, tests from a temporary folder), so no test
//! can reach a real configuration file. Nothing is sent over the network
//! and no program is started.

mod json;
mod paths;
mod write;

#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_random;

pub use paths::{Places, Platform, own_appimage};

use json::{Entry, Field};
use serde_json::Value;
use std::path::PathBuf;

/// The key of our entry in every tool's configuration.
pub const SERVER_NAME: &str = "3dcraft";

/// The suffix of the backup beside a file 3DCraft changed.
pub const BACKUP_SUFFIX: &str = ".before-3dcraft";

/// An AI tool whose MCP configuration 3DCraft knows.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Client {
    ClaudeDesktop,
    Cursor,
    VsCode,
    Gemini,
    /// Devin Desktop (Windsurf until 2026-06-02) and the Devin CLI.
    Devin,
    Zed,
    /// Print only: its configuration is TOML (writing it would need a new
    /// dependency).
    Codex,
    /// Print only: Claude Code adds servers by its own command.
    ClaudeCode,
}

impl Client {
    pub const ALL: [Client; 8] = [
        Client::ClaudeDesktop,
        Client::Cursor,
        Client::VsCode,
        Client::Gemini,
        Client::Devin,
        Client::Zed,
        Client::Codex,
        Client::ClaudeCode,
    ];

    /// The name `--client` takes.
    pub fn name(self) -> &'static str {
        match self {
            Client::ClaudeDesktop => "claude-desktop",
            Client::Cursor => "cursor",
            Client::VsCode => "vscode",
            Client::Gemini => "gemini",
            Client::Devin => "windsurf",
            Client::Zed => "zed",
            Client::Codex => "codex",
            Client::ClaudeCode => "claude-code",
        }
    }

    /// The tool's name for people.
    pub fn label(self) -> &'static str {
        match self {
            Client::ClaudeDesktop => "Claude Desktop",
            Client::Cursor => "Cursor (Grok Build)",
            Client::VsCode => "VS Code and GitHub Copilot CLI",
            Client::Gemini => "Gemini CLI",
            Client::Devin => "Devin Desktop (Windsurf), Devin CLI",
            Client::Zed => "Zed",
            Client::Codex => "Codex",
            Client::ClaudeCode => "Claude Code",
        }
    }

    /// Other names `--client` takes: the words the tools' documentation
    /// uses now.
    pub fn aliases(self) -> &'static [&'static str] {
        match self {
            Client::Cursor => &["grok-build"],
            Client::VsCode => &["copilot"],
            Client::Devin => &["devin"],
            _ => &[],
        }
    }

    pub fn from_name(name: &str) -> Option<Client> {
        Client::ALL
            .into_iter()
            .find(|client| client.name() == name || client.aliases().contains(&name))
    }

    /// What the person does after the tool's file changed, for it to
    /// start the server.
    pub fn next_step(self) -> &'static str {
        match self {
            // "After saving the configuration file, completely quit Claude
            // Desktop and restart it." (modelcontextprotocol.io)
            Client::ClaudeDesktop => "quit Claude Desktop completely and start it again",
            // "For custom servers, update your local files and restart Grok
            // Build." (docs.grok.com/build/agents-window/mcp)
            Client::Cursor => "restart Cursor (Grok Build)",
            Client::VsCode => "restart VS Code and GitHub Copilot CLI",
            Client::Gemini => "start Gemini CLI again",
            Client::Devin => "restart Devin Desktop and the Devin CLI",
            Client::Zed => "restart Zed",
            Client::Codex => "start Codex again",
            Client::ClaudeCode => "start Claude Code again",
        }
    }

    /// Where the entry goes and what it holds, for a tool whose file is
    /// written; `None` for a print-only tool. Only the fields the tool's
    /// documentation requires or shows in its stdio example (the quotes
    /// are in `paths.rs` and plan/mcp-setup/RECORDS.md).
    fn spec(self, command: &ServerCommand) -> Option<Spec> {
        let command_fields = || {
            vec![
                ("command", Field::Text(command.program.clone())),
                ("args", Field::Texts(command.args.clone())),
            ]
        };
        let typed = |mut fields: Vec<(&'static str, Field)>| {
            fields.insert(0, ("type", Field::Text("stdio".to_string())));
            fields
        };
        let (servers_key, fields, comments) = match self {
            Client::ClaudeDesktop | Client::Gemini | Client::Devin => {
                ("mcpServers", command_fields(), false)
            }
            // Cursor's table of stdio fields: "type | Yes".
            Client::Cursor => ("mcpServers", typed(command_fields()), false),
            // VS Code's native example: type, command, args, tools ["*"].
            Client::VsCode => {
                let mut fields = typed(command_fields());
                fields.push(("tools", Field::Texts(vec!["*".to_string()])));
                ("mcpServers", fields, false)
            }
            // Zed's example: command, args, env {}; "JSON with support for
            // `//` comments".
            Client::Zed => {
                let mut fields = command_fields();
                fields.push(("env", Field::Empty));
                ("context_servers", fields, true)
            }
            Client::Codex | Client::ClaudeCode => return None,
        };
        Some(Spec {
            servers_key,
            entry: Entry { fields },
            comments,
        })
    }

    /// A warning that goes with this tool's outcome on `platform`.
    fn note(self, platform: Platform) -> Option<&'static str> {
        match (self, platform) {
            (Client::ClaudeDesktop, Platform::Windows) => Some(
                "the Store (MSIX) build of Claude Desktop, which the installer from \
                 claude.ai/download is, reads a copy of this file under \
                 %LOCALAPPDATA%\\Packages\\Claude_* instead; none was found here. This was \
                 not tried on a real Windows",
            ),
            (Client::VsCode, _) => Some(
                "VS Code reads this file with GitHub Copilot, in its Copilot harness, the \
                 default for new sessions since VS Code 1.143; an older VS Code may not",
            ),
            _ => None,
        }
    }
}

/// How a tool's entry is written.
struct Spec {
    /// The object of servers in the file: `mcpServers`, `context_servers`.
    servers_key: &'static str,
    entry: Entry,
    /// The tool documents `//` comments in its file (Zed).
    comments: bool,
}

/// The program an AI tool starts, and its arguments.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ServerCommand {
    pub program: String,
    pub args: Vec<String>,
}

impl ServerCommand {
    /// `PROGRAM [PREFIX...] mcp --bridge`: the server that passes every
    /// message to the 3DCraft window that allows AI agents.
    pub fn bridge(program: String, prefix: Vec<String>) -> Self {
        let mut args = prefix;
        args.extend(["mcp".to_string(), "--bridge".to_string()]);
        Self { program, args }
    }

    /// `PROGRAM [PREFIX...] mcp --automation-read-root DIR
    /// --automation-write-root DIR`: the headless server, which reads and
    /// writes files beneath `dir` only.
    pub fn headless(program: String, prefix: Vec<String>, dir: String) -> Self {
        let mut args = prefix;
        args.extend([
            "mcp".to_string(),
            "--automation-read-root".to_string(),
            dir.clone(),
            "--automation-write-root".to_string(),
            dir,
        ]);
        Self { program, args }
    }

    /// The command line, each word quoted for the platform's shell.
    pub fn line(&self, platform: Platform) -> String {
        let windows = platform == Platform::Windows;
        let mut words = vec![shell_word(&self.program, windows)];
        words.extend(self.args.iter().map(|word| shell_word(word, windows)));
        words.join(" ")
    }
}

/// `text` as one word of a command line: as it is when it needs no
/// quotes; else in single quotes for a POSIX shell (a `'` in it written
/// `'\''`), or in double quotes for Windows (where a path cannot hold a
/// `"`). On Windows a `,` or `=` needs them too: Command Prompt ends a
/// program's name at either, and PowerShell reads a bare `,` as a list (in
/// the lines printed for Claude Code and Codex the path is an argument,
/// where a `,` broke it in PowerShell). The same rule as the panel's
/// `shell_word` in `ui-egui`, which this crate cannot depend on.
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

/// Connect (write our entry) or remove it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Connect,
    Remove,
}

/// What happens, or would happen, to one tool.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// The tool's folder does not exist: it is not on this computer, or
    /// has not been started yet. The folder is never made.
    NotFound {
        looked: PathBuf,
    },
    /// Where the tool's folder would be is not known (no home folder in
    /// the environment, or a relative path in one of its variables).
    NoPlace {
        why: String,
    },
    /// The tool is there but the folder of the MCP file it reads is not
    /// (VS Code without `~/.copilot`): the whole file to make (`file_text`),
    /// nothing made.
    NoFolder {
        found: PathBuf,
        folder: PathBuf,
        file_text: String,
    },
    /// Windows: Claude Desktop's MSIX package has a copy of its folder, so
    /// the documented file may not be the one it reads; neither is written,
    /// the entry is given to paste.
    PackagedCopy {
        documented: PathBuf,
        packaged: PathBuf,
        paste: String,
    },
    /// Our entry is added; `new_file` when the file is made.
    Connect {
        new_file: bool,
    },
    /// Our entry is there with another command (shown as it was), or
    /// without a field 3DCraft writes: its `command` and `args` are
    /// replaced, a missing field added, every other field kept.
    Update {
        previous: String,
    },
    AlreadyConnected,
    /// Our entry is taken out.
    Remove,
    /// There is no entry to take out.
    NotConnected,
    /// The file is left as it is, for `why`; the entry to paste by hand
    /// when connecting.
    Refused {
        why: String,
        paste: Option<String>,
    },
    /// Reading or writing failed.
    Failed {
        why: String,
    },
    /// A tool 3DCraft does not write: what the person runs (`run`) and why
    /// (`say`).
    PrintOnly {
        say: String,
        run: Option<String>,
    },
}

impl Outcome {
    /// True when the file is (to be) written.
    pub fn changes(&self) -> bool {
        matches!(
            self,
            Outcome::Connect { .. } | Outcome::Update { .. } | Outcome::Remove
        )
    }

    /// True when the person has nothing more to do about this tool for the
    /// run to have done its work: false for a refusal, a failure, two
    /// copies of Claude Desktop's file, and a tool named on the command
    /// line and not found or without the folder of its file.
    pub fn handled(&self, named: bool) -> bool {
        match self {
            Outcome::NotFound { .. } | Outcome::NoPlace { .. } | Outcome::NoFolder { .. } => !named,
            Outcome::PackagedCopy { .. } | Outcome::Refused { .. } | Outcome::Failed { .. } => {
                false
            }
            Outcome::Connect { .. }
            | Outcome::Update { .. }
            | Outcome::AlreadyConnected
            | Outcome::Remove
            | Outcome::NotConnected
            | Outcome::PrintOnly { .. } => true,
        }
    }
}

/// One tool's plan: what is found and what would change. Planning reads
/// files and writes nothing; [`apply`] writes.
#[derive(Clone, Debug)]
pub struct Planned {
    pub client: Client,
    /// The tool's configuration file, as the tool names it (a link stays a
    /// link); `None` for a print-only tool or one not placed.
    pub file: Option<PathBuf>,
    pub outcome: Outcome,
    /// Our entry as it goes in (`"3dcraft": {...}`), when it is written.
    pub entry: Option<String>,
    /// The object our entry is in (`mcpServers`, `context_servers`).
    pub servers_key: Option<&'static str>,
    /// A warning that goes with the outcome.
    pub note: Option<&'static str>,
    change: Option<write::Change>,
}

/// What [`apply`] did.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Applied {
    /// The planned outcome, or `Failed` when writing failed.
    pub outcome: Outcome,
    /// The copy of the file from before 3DCraft first changed it, made now
    /// or kept from an earlier run, when the file was changed.
    pub backup: Option<PathBuf>,
}

/// What would happen to each of `clients`, in their order (a client given
/// twice is planned once). Reads files beneath `places` only; writes
/// nothing.
pub fn plan(
    places: &Places,
    command: &ServerCommand,
    clients: &[Client],
    mode: Mode,
) -> Vec<Planned> {
    let mut seen = Vec::new();
    let mut planned = Vec::new();
    for &client in clients {
        if seen.contains(&client) {
            continue;
        }
        seen.push(client);
        planned.push(plan_one(places, command, client, mode));
    }
    planned
}

fn plan_one(places: &Places, command: &ServerCommand, client: Client, mode: Mode) -> Planned {
    let mut planned = Planned {
        client,
        file: None,
        outcome: Outcome::NotConnected,
        entry: None,
        servers_key: None,
        note: client.note(places.platform),
        change: None,
    };
    let place = match paths::place(client, places) {
        Ok(place) => place,
        Err(why) => {
            planned.outcome = Outcome::NoPlace { why };
            return planned;
        }
    };
    planned.file.clone_from(&place.file);
    let Some(spec) = client.spec(command) else {
        planned.outcome = if place.dir.is_dir() {
            print_only(client, command, mode, &place.dir, places.platform)
        } else {
            Outcome::NotFound { looked: place.dir }
        };
        return planned;
    };
    planned.servers_key = Some(spec.servers_key);
    let paste = match json::paste(SERVER_NAME, &spec.entry) {
        Ok(paste) => paste,
        Err(why) => {
            planned.outcome = Outcome::Failed { why };
            return planned;
        }
    };
    let Some(file) = place.file else {
        planned.outcome = Outcome::Failed {
            why: "no configuration file is known for this tool".to_string(),
        };
        return planned;
    };
    let connecting = mode == Mode::Connect;
    if connecting
        && client == Client::ClaudeDesktop
        && let Some(packaged) = paths::claude_package_file(places)
    {
        // Which copy this Claude Desktop reads cannot be told from here
        // (the documented folder need not even exist): nothing is
        // written, and the person is told both.
        planned.note = None;
        planned.outcome = Outcome::PackagedCopy {
            documented: file,
            packaged,
            paste,
        };
        return planned;
    }
    if !place.dir.is_dir() {
        planned.outcome = match place.tool_dir.filter(|dir| dir.is_dir()) {
            Some(found) if mode == Mode::Connect => {
                match json::fresh(spec.servers_key, SERVER_NAME, &spec.entry)
                    .map(|bytes| String::from_utf8_lossy(&bytes).into_owned())
                {
                    Ok(file_text) => Outcome::NoFolder {
                        found,
                        folder: place.dir,
                        file_text,
                    },
                    Err(why) => Outcome::Failed { why },
                }
            }
            _ => Outcome::NotFound { looked: place.dir },
        };
        return planned;
    }
    let refused = |why: String| Outcome::Refused {
        why,
        paste: connecting.then(|| paste.clone()),
    };
    let read = match write::read(&file) {
        Ok(read) => read,
        Err(write::Problem::Refused(why)) => {
            planned.outcome = refused(why);
            return planned;
        }
        Err(write::Problem::Failed(why)) => {
            planned.outcome = Outcome::Failed { why };
            return planned;
        }
    };
    let (target, before) = match read {
        write::Read::Missing => {
            if !connecting {
                planned.outcome = Outcome::NotConnected;
                return planned;
            }
            match json::fresh(spec.servers_key, SERVER_NAME, &spec.entry) {
                Ok(after) => {
                    planned.outcome = Outcome::Connect { new_file: true };
                    planned.entry = Some(paste);
                    planned.change = Some(write::Change {
                        target: file.clone(),
                        file,
                        before: None,
                        after,
                    });
                }
                Err(why) => planned.outcome = Outcome::Failed { why },
            }
            return planned;
        }
        write::Read::Bytes { target, bytes } => (target, bytes),
    };
    let doc = match json::Doc::parse(before.clone(), spec.comments, spec.servers_key) {
        Ok(doc) => doc,
        Err(why) => {
            planned.outcome = refused(why);
            return planned;
        }
    };
    let existing = doc.existing(SERVER_NAME);
    let (outcome, after) = match (mode, existing) {
        (Mode::Connect, Some(value)) if json::matches(value, &spec.entry) => {
            (Outcome::AlreadyConnected, None)
        }
        (Mode::Connect, existing) => {
            let outcome = match existing {
                None => Outcome::Connect { new_file: false },
                Some(value) => Outcome::Update {
                    previous: previous(value),
                },
            };
            match doc.set(SERVER_NAME, &spec.entry) {
                Ok(after) => (outcome, Some(after)),
                Err(why) => (refused(why), None),
            }
        }
        (Mode::Remove, None) => (Outcome::NotConnected, None),
        (Mode::Remove, Some(_)) => match doc.remove(SERVER_NAME) {
            Ok(after) => (Outcome::Remove, Some(after)),
            Err(why) => (refused(why), None),
        },
    };
    // No change without a backup: a folder or a link where it goes stops
    // the change before it is planned.
    if after.is_some()
        && let Err(why) = write::backup_room(&target)
    {
        planned.outcome = refused(why);
        return planned;
    }
    if connecting && after.is_some() {
        planned.entry = Some(paste);
    }
    planned.outcome = outcome;
    planned.change = after.map(|after| write::Change {
        file,
        target,
        before: Some(before),
        after,
    });
    planned
}

/// The outcome for a tool 3DCraft does not write.
fn print_only(
    client: Client,
    command: &ServerCommand,
    mode: Mode,
    dir: &std::path::Path,
    platform: Platform,
) -> Outcome {
    let line = command.line(platform);
    match (client, mode) {
        (Client::ClaudeCode, Mode::Connect) => Outcome::PrintOnly {
            say: "run this in a terminal (--scope user: for every folder, not only this one):"
                .to_string(),
            run: Some(format!(
                "claude mcp add --scope user {SERVER_NAME} -- {line}"
            )),
        },
        (Client::ClaudeCode, Mode::Remove) => Outcome::PrintOnly {
            say: "run this in a terminal:".to_string(),
            run: Some(format!("claude mcp remove {SERVER_NAME} --scope user")),
        },
        (_, Mode::Connect) => Outcome::PrintOnly {
            say: "its configuration is TOML, which 3DCraft does not write; run this in a terminal:"
                .to_string(),
            run: Some(format!("codex mcp add {SERVER_NAME} -- {line}")),
        },
        (_, Mode::Remove) => Outcome::PrintOnly {
            say: format!(
                "take the [mcp_servers.{SERVER_NAME}] table out of {} yourself (Codex documents no command for it)",
                printable(&dir.join("config.toml").display().to_string())
            ),
            run: None,
        },
    }
}

/// How an entry that is there starts its server, for the person: its
/// command line when it has a command and arguments, else its JSON.
fn previous(value: &Value) -> String {
    const MOST: usize = 300;
    let words = value.get("command").and_then(Value::as_str).map(|command| {
        let mut words = vec![command.to_string()];
        if let Some(args) = value.get("args").and_then(Value::as_array) {
            words.extend(args.iter().map(|arg| match arg.as_str() {
                Some(text) => text.to_string(),
                None => arg.to_string(),
            }));
        }
        words.join(" ")
    });
    let text = words.unwrap_or_else(|| value.to_string());
    let mut shown: String = printable(&text).chars().take(MOST).collect();
    if text.chars().count() > MOST {
        shown.push('…');
    }
    shown
}

/// `text` with its control characters shown as escapes, so what a file or
/// the environment holds cannot move the terminal's cursor or colour it.
pub fn printable(text: &str) -> String {
    let mut shown = String::with_capacity(text.len());
    for c in text.chars() {
        if c.is_control() {
            shown.extend(c.escape_default());
        } else {
            shown.push(c);
        }
    }
    shown
}

/// Writes what `planned` would change: the file is read again first and
/// nothing is written when it changed since it was planned; an existing
/// file is copied to `FILE.before-3dcraft` before its first change.
pub fn apply(planned: &Planned) -> Applied {
    let Some(change) = &planned.change else {
        return Applied {
            outcome: planned.outcome.clone(),
            backup: None,
        };
    };
    match write::commit(change) {
        Ok(backup) => Applied {
            outcome: planned.outcome.clone(),
            backup,
        },
        Err(why) => Applied {
            outcome: Outcome::Failed { why },
            backup: None,
        },
    }
}
