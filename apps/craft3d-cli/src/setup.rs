//! `craft3d-cli mcp setup`: connects the AI tools found on this computer
//! to 3DCraft by writing the 3DCraft entry into each tool's MCP
//! configuration (`craft3d_automation::setup` does the work).
//!
//! The environment is read here and only here: the home folder and the
//! variables that move a tool's folder become the `Places` handed to the
//! library, and this program's own path becomes the command the tools run.

use crate::args::{self, Arg, Args};
use crate::{CliError, Parsed};
use craft3d_automation::setup::{
    self, Applied, Client, Mode, Outcome, Places, Planned, Platform, SERVER_NAME, ServerCommand,
};
use std::ffi::OsString;
use std::path::{Path, PathBuf};

pub(crate) const HELP: &str = "\
Usage: craft3d-cli mcp setup [--client NAME]... [--dry-run] [--remove]
                             [--headless DIR]

Connects the AI tools found on this computer to 3DCraft: writes the 3dcraft
entry into each tool's MCP configuration file, so the tool starts
`craft3d-cli mcp --bridge` and its agent models in the 3DCraft window you
are watching. Only the 3dcraft entry is added, changed or removed: every
other byte of the file stays as it was. Before its first change a file is
copied beside it as FILE.before-3dcraft (kept, never overwritten). A file
that is not plain JSON (Zed's may have // comments), not UTF-8, larger
than 4 MiB, read-only or not a file is left as it is, and the entry is
printed for you to paste. Nothing is sent over the network and no program
is started.

Tools and the files written (~ is your home folder):
  claude-desktop  Claude Desktop: claude_desktop_config.json in
                  ~/.config/Claude, ~/Library/Application Support/Claude
                  or %APPDATA%\\Claude
  cursor          Cursor: ~/.cursor/mcp.json
  vscode          VS Code, through GitHub Copilot: ~/.copilot/mcp-config.json
                  (COPILOT_HOME moves it)
  gemini          Gemini CLI: ~/.gemini/settings.json (GEMINI_CLI_HOME)
  windsurf        Windsurf: mcp_config.json in ~/.config/devin
                  (XDG_CONFIG_HOME) or %APPDATA%\\devin
  zed             Zed: settings.json in ~/.config/zed or %APPDATA%\\Zed
  codex           Codex: prints the `codex mcp add` command to run
  claude-code     Claude Code: prints the `claude mcp add` command to run
A tool is found when its folder exists; no folder is made.

Options:
  --client NAME   Only this tool; may be repeated. Default: every tool
                  found. A tool named and not found is an error
  --dry-run       Change nothing: print each file and the entry that
                  would go in
  --remove        Take the 3dcraft entry out instead (the backup stays)
  --headless DIR  Connect the headless server instead of the window:
                  `mcp --automation-read-root DIR --automation-write-root
                  DIR`, so the agent reads and writes files beneath DIR

Exit codes: 0 every tool was handled; 1 a file was left as it was, a
write failed, or a tool named was not found; 2 usage error.";

#[derive(Default)]
struct Options {
    clients: Vec<Client>,
    dry_run: bool,
    remove: bool,
    headless: Option<String>,
}

fn parse(mut args: Args) -> Result<Parsed<Options>, CliError> {
    let mut options = Options::default();
    while let Some(arg) = args.next() {
        match arg {
            Arg::Flag { name, inline } => match name.as_str() {
                "--help" | "-h" => {
                    args::no_value(&name, inline.as_ref())?;
                    return Ok(Parsed::Help);
                }
                "--client" => {
                    let value = args.value(&name, inline)?;
                    let client = Client::from_name(&value).ok_or_else(|| {
                        let names: Vec<&str> = Client::ALL.iter().map(|c| c.name()).collect();
                        CliError::Usage(format!(
                            "`--client {value}`: not a tool 3DCraft knows; the names are: {}",
                            names.join(", ")
                        ))
                    })?;
                    options.clients.push(client);
                }
                "--dry-run" => {
                    args::no_value(&name, inline.as_ref())?;
                    options.dry_run = true;
                }
                "--remove" => {
                    args::no_value(&name, inline.as_ref())?;
                    options.remove = true;
                }
                "--headless" => {
                    if options.headless.is_some() {
                        return Err(CliError::Usage(format!("`{name}` was given twice")));
                    }
                    options.headless = Some(args.value(&name, inline)?);
                }
                _ => return Err(CliError::Usage(format!("unknown flag `{name}`"))),
            },
            Arg::Positional(extra) => {
                return Err(CliError::Usage(format!("unexpected argument `{extra}`")));
            }
        }
    }
    if options.remove && options.headless.is_some() {
        return Err(CliError::Usage(
            "`--remove` takes the 3dcraft entry out, whatever it starts: it goes without `--headless`"
                .to_string(),
        ));
    }
    Ok(Parsed::Run(options))
}

pub(crate) fn setup(args: Args) -> Result<Parsed<()>, CliError> {
    let options = match parse(args)? {
        Parsed::Run(options) => options,
        Parsed::Help => return Ok(Parsed::Help),
    };
    let env = |name: &str| std::env::var_os(name);
    let platform = Platform::current();
    let places = Places::from_env(platform, &env);
    let command = server_command(&env, options.headless.as_deref())?;
    let named = !options.clients.is_empty();
    let clients = if named {
        options.clients.clone()
    } else {
        Client::ALL.to_vec()
    };
    let mode = if options.remove {
        Mode::Remove
    } else {
        Mode::Connect
    };
    let planned = setup::plan(&places, &command, &clients, mode);
    let done: Vec<(Planned, Option<Applied>)> = planned
        .into_iter()
        .map(|planned| {
            let applied = (!options.dry_run).then(|| setup::apply(&planned));
            (planned, applied)
        })
        .collect();
    let report = Report {
        done: &done,
        dry_run: options.dry_run,
        bridge: options.headless.is_none(),
        mode,
    };
    crate::print(&report.text())?;
    let left: Vec<String> = done
        .iter()
        .filter(|(planned, applied)| !outcome(planned, applied.as_ref()).handled(named))
        .map(|(planned, applied)| {
            format!(
                "{} ({})",
                planned.client.label(),
                short(outcome(planned, applied.as_ref()))
            )
        })
        .collect();
    if left.is_empty() {
        Ok(Parsed::Run(()))
    } else {
        Err(CliError::Failed(format!(
            "not every tool was set up: {}",
            left.join(", ")
        )))
    }
}

/// The program the tools start and its arguments: this program, or the
/// AppImage it runs in (whose mount goes away when it ends), as the
/// window's panel names it (`apps/craft3d/src/places.rs`).
fn server_command(
    env: &dyn Fn(&str) -> Option<OsString>,
    headless: Option<&str>,
) -> Result<ServerCommand, CliError> {
    let appimage = env("APPIMAGE")
        .map(PathBuf::from)
        .filter(|path| path.is_absolute() && path.is_file());
    let (path, prefix) = match appimage {
        Some(path) => (path, vec!["cli".to_string()]),
        None => {
            let exe = std::env::current_exe()
                .map_err(|e| CliError::Failed(format!("cannot tell where this program is: {e}")))?;
            let exe = std::path::absolute(&exe)
                .map_err(|e| CliError::Failed(format!("cannot tell where this program is: {e}")))?;
            (exe, Vec::new())
        }
    };
    let program = utf8(path, "the path of this program")?;
    let Some(dir) = headless else {
        return Ok(ServerCommand::bridge(program, prefix));
    };
    if dir.is_empty() {
        return Err(CliError::Usage("`--headless` needs a folder".to_string()));
    }
    let wanted = std::path::absolute(dir).map_err(|e| {
        CliError::Failed(format!("`--headless {dir}`: cannot use this folder: {e}"))
    })?;
    // The server makes a missing write root when its parent exists.
    if !wanted.is_dir() && !wanted.parent().is_some_and(Path::is_dir) {
        return Err(CliError::Failed(format!(
            "`--headless {dir}`: neither it nor the folder it would be made in exists"
        )));
    }
    let dir = utf8(wanted, "the folder of --headless")?;
    Ok(ServerCommand::headless(program, prefix, dir))
}

/// `path` as text: a configuration file is JSON, which holds text only.
fn utf8(path: PathBuf, what: &str) -> Result<String, CliError> {
    path.into_os_string().into_string().map_err(|path| {
        CliError::Failed(format!(
            "{what}, {}, is not valid Unicode, so it cannot be written into a configuration file; nothing was written",
            path.to_string_lossy()
        ))
    })
}

fn outcome<'a>(planned: &'a Planned, applied: Option<&'a Applied>) -> &'a Outcome {
    applied.map_or(&planned.outcome, |applied| &applied.outcome)
}

/// A word or two for the last line, which says which tools are left.
fn short(outcome: &Outcome) -> &'static str {
    match outcome {
        Outcome::NotFound { .. } => "not found",
        Outcome::NoPlace { .. } => "no home folder",
        Outcome::NoFolder { .. } => "no folder for its file",
        Outcome::Refused { .. } => "file left as it was",
        Outcome::Failed { .. } => "failed",
        _ => "done",
    }
}

fn shown(path: &Path) -> String {
    setup::printable(&path.display().to_string())
}

fn indented(text: &str) -> String {
    text.lines()
        .map(|line| format!("    {line}"))
        .collect::<Vec<_>>()
        .join("\n")
}

struct Report<'a> {
    done: &'a [(Planned, Option<Applied>)],
    dry_run: bool,
    bridge: bool,
    mode: Mode,
}

impl Report<'_> {
    fn text(&self) -> String {
        let mut lines: Vec<String> = Vec::new();
        for (planned, applied) in self.done {
            lines.extend(self.client(planned, applied.as_ref()));
        }
        let outcomes: Vec<(Client, &Outcome)> = self
            .done
            .iter()
            .map(|(planned, applied)| (planned.client, outcome(planned, applied.as_ref())))
            .collect();
        if outcomes.iter().all(|(_, outcome)| {
            matches!(outcome, Outcome::NotFound { .. } | Outcome::NoPlace { .. })
        }) {
            lines.push(String::new());
            lines.push(
                "No AI tool was found here. `craft3d-cli mcp setup --help` says where each is looked for."
                    .to_string(),
            );
            return lines.join("\n");
        }
        lines.push(String::new());
        if self.dry_run {
            lines.push("Nothing was changed (--dry-run).".to_string());
            return lines.join("\n");
        }
        let restart: Vec<&str> = outcomes
            .iter()
            .filter(|(_, outcome)| outcome.changes())
            .map(|(client, _)| client.next_step())
            .collect();
        if !restart.is_empty() {
            lines.push(format!("Next: {}.", restart.join("; ")));
        }
        let connected = outcomes.iter().any(|(_, outcome)| {
            matches!(
                outcome,
                Outcome::Connect { .. }
                    | Outcome::Update { .. }
                    | Outcome::AlreadyConnected
                    | Outcome::PrintOnly { .. }
            )
        });
        if self.mode == Mode::Connect && self.bridge && connected {
            lines.push(
                "Then switch on Allow AI agents in the 3DCraft window (its start screen, or the Help menu)."
                    .to_string(),
            );
        }
        lines.join("\n")
    }

    /// The lines about one tool.
    fn client(&self, planned: &Planned, applied: Option<&Applied>) -> Vec<String> {
        let label = planned.client.label();
        let file = planned.file.as_deref().map(shown).unwrap_or_default();
        let key = planned.servers_key.unwrap_or("mcpServers");
        let dry = self.dry_run;
        let mut lines = Vec::new();
        let mut entry = false;
        match outcome(planned, applied) {
            Outcome::NotFound { looked } => {
                lines.push(format!("{label}: not found (no folder {})", shown(looked)));
            }
            Outcome::NoPlace { why } => lines.push(format!("{label}: not looked for: {why}")),
            Outcome::NoFolder {
                found,
                folder,
                paste,
            } => {
                lines.push(format!(
                    "{label}: found ({}), but the folder of the MCP file it reads, {}, does not exist yet; 3DCraft makes no folder of another program.",
                    shown(found),
                    shown(folder)
                ));
                lines.push(format!(
                    "  Put this entry into \"{key}\" in {file} yourself:"
                ));
                lines.push(indented(paste));
            }
            Outcome::Connect { new_file: true } => {
                entry = dry;
                lines.push(if dry {
                    format!("{label}: would make {file} with:")
                } else {
                    format!("{label}: connected: made {file}")
                });
            }
            Outcome::Connect { new_file: false } => {
                entry = dry;
                lines.push(if dry {
                    format!("{label}: would add {SERVER_NAME} to \"{key}\" in {file}:")
                } else {
                    format!("{label}: connected: added {SERVER_NAME} to {file}")
                });
            }
            Outcome::Update { previous } => {
                entry = dry;
                lines.push(if dry {
                    format!(
                        "{label}: would replace {SERVER_NAME} in {file}, which starts `{previous}`, with:"
                    )
                } else {
                    format!(
                        "{label}: connected: replaced {SERVER_NAME} in {file}, which started `{previous}`"
                    )
                });
            }
            Outcome::AlreadyConnected => {
                lines.push(format!("{label}: already connected in {file}"));
            }
            Outcome::Remove => lines.push(if dry {
                format!("{label}: would take {SERVER_NAME} out of {file}")
            } else {
                format!("{label}: took {SERVER_NAME} out of {file}")
            }),
            Outcome::NotConnected => {
                lines.push(format!(
                    "{label}: not connected (no {SERVER_NAME} entry in {file})"
                ));
            }
            Outcome::Refused { why, paste } => {
                lines.push(format!("{label}: left as it was: {file}: {why}."));
                match paste {
                    Some(paste) => {
                        lines.push(format!("  Put this entry into \"{key}\" in it yourself:"));
                        lines.push(indented(paste));
                    }
                    None => lines.push(format!(
                        "  Take the {SERVER_NAME} entry out of \"{key}\" in it yourself."
                    )),
                }
            }
            Outcome::Failed { why } => lines.push(format!("{label}: failed: {why}")),
            Outcome::PrintOnly { say, run } => {
                lines.push(format!("{label}: {say}"));
                if let Some(run) = run {
                    lines.push(format!("    {run}"));
                }
            }
        }
        if entry && let Some(text) = &planned.entry {
            lines.push(indented(text));
        }
        if let Some(backup) = applied.and_then(|applied| applied.backup.as_deref())
            && applied.is_some_and(|applied| applied.outcome.changes())
        {
            lines.push(format!(
                "  The file as it was before 3DCraft first changed it: {}",
                shown(backup)
            ));
        }
        if let Some(note) = planned.note
            && !matches!(
                planned.outcome,
                Outcome::NotFound { .. } | Outcome::NoPlace { .. }
            )
        {
            lines.push(format!("  Note: {note}."));
        }
        lines
    }
}
