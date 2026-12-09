//! `craft3d-cli mcp setup`, run as a person runs it, in a home folder of
//! its own: every run starts with an empty environment and HOME in a
//! temporary folder, so no real configuration file is read or written,
//! and each test checks that only the files it expects changed.
//!
//! The runs that write are for Linux's layout of folders (the library's
//! own tests cover macOS's and Windows's as data); help and usage are
//! checked everywhere.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::indexing_slicing
)]

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

struct Ran {
    code: i32,
    stdout: String,
    stderr: String,
}

impl Ran {
    fn ok(self) -> Self {
        assert_eq!(
            self.code, 0,
            "stdout: {}\nstderr: {}",
            self.stdout, self.stderr
        );
        assert_eq!(self.stderr, "");
        self
    }

    fn failed(self, code: i32) -> Self {
        assert_eq!(
            self.code, code,
            "stdout: {}\nstderr: {}",
            self.stdout, self.stderr
        );
        assert!(self.stderr.starts_with("craft3d-cli: "), "{}", self.stderr);
        assert!(!self.stderr.contains("panicked"), "{}", self.stderr);
        self
    }
}

/// `craft3d-cli mcp setup ARGS` in `cwd` with only the variables `env`.
fn setup(cwd: &Path, args: &[&str], env: &[(&str, &Path)]) -> Ran {
    let mut command = Command::new(env!("CARGO_BIN_EXE_craft3d-cli"));
    command
        .args(["mcp", "setup"])
        .args(args)
        .current_dir(cwd)
        .env_clear()
        .stdin(Stdio::null());
    for (name, value) in env {
        command.env(name, value);
    }
    let output = command.output().expect("the binary runs");
    Ran {
        code: output.status.code().expect("an exit code, not a signal"),
        stdout: String::from_utf8(output.stdout).expect("stdout is UTF-8"),
        stderr: String::from_utf8(output.stderr).expect("stderr is UTF-8"),
    }
}

/// A new folder for one test, with a `home` in it.
fn folder(name: &str) -> PathBuf {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!("mcp-setup-{name}"));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(dir.join("home")).unwrap();
    if cfg!(unix) {
        fs::canonicalize(&dir).unwrap()
    } else {
        std::path::absolute(&dir).unwrap()
    }
}

/// Every file beneath `root` with its bytes (folders as `None`).
fn files(root: &Path) -> BTreeMap<PathBuf, Option<Vec<u8>>> {
    let mut found = BTreeMap::new();
    let mut stack = vec![root.to_path_buf()];
    while let Some(dir) = stack.pop() {
        for entry in fs::read_dir(&dir).unwrap() {
            let path = entry.unwrap().path();
            let bytes = if path.is_dir() {
                stack.push(path.clone());
                None
            } else {
                Some(fs::read(&path).unwrap())
            };
            found.insert(path.strip_prefix(root).unwrap().to_path_buf(), bytes);
        }
    }
    found
}

/// The program the entries name: this test's binary, as the running
/// program finds itself.
#[cfg(target_os = "linux")]
fn program() -> String {
    fs::canonicalize(env!("CARGO_BIN_EXE_craft3d-cli"))
        .unwrap()
        .to_str()
        .unwrap()
        .to_string()
}

#[test]
fn help_and_usage_errors() {
    let dir = folder("usage");
    let help = setup(&dir, &["--help"], &[]).ok().stdout;
    assert!(help.starts_with("Usage: craft3d-cli mcp setup"), "{help}");
    for name in [
        "claude-desktop",
        "cursor",
        "vscode",
        "gemini",
        "windsurf",
        "zed",
        "codex",
        "claude-code",
        "--dry-run",
        "--remove",
        "--headless DIR",
        "FILE.before-3dcraft",
    ] {
        assert!(help.contains(name), "{name} in:\n{help}");
    }
    assert!(
        help.lines().all(|line| line.chars().count() <= 80),
        "{help}"
    );
    let mcp = Command::new(env!("CARGO_BIN_EXE_craft3d-cli"))
        .args(["mcp", "--help"])
        .output()
        .unwrap();
    assert!(
        String::from_utf8(mcp.stdout)
            .unwrap()
            .contains("craft3d-cli mcp setup --help")
    );

    for args in [
        &["--client", "nosuch"][..],
        &["--client"],
        &["--dry-run=yes"],
        &["--remove", "--headless", "x"],
        &["--headless", "a", "--headless", "b"],
        &["extra"],
        &["--bridge"],
    ] {
        let ran = setup(&dir, args, &[("HOME", &dir.join("home"))]).failed(2);
        assert!(
            ran.stderr.contains("Try `craft3d-cli mcp setup --help`."),
            "{args:?}: {}",
            ran.stderr
        );
        assert_eq!(ran.stdout, "");
    }
    let ran = setup(&dir, &["--client", "nosuch"], &[]).failed(2);
    assert!(
        ran.stderr.contains("the names are: claude-desktop, cursor"),
        "{}",
        ran.stderr
    );
    // Nothing was made by any of it.
    assert_eq!(files(&dir).len(), 1);
}

#[cfg(target_os = "linux")]
const CLAUDE: &str = "{\n  \"mcpServers\": {\n    \"other\": {\"command\": \"npx\", \"args\": [\"-y\", \"other\"]}\n  },\n  \"globalShortcut\": \"\"\n}\n";

/// A home with Claude Desktop's file, Cursor's and Claude Code's folders.
#[cfg(target_os = "linux")]
fn populated(name: &str) -> (PathBuf, PathBuf) {
    let dir = folder(name);
    let home = dir.join("home");
    fs::create_dir_all(home.join(".config/Claude")).unwrap();
    fs::write(
        home.join(".config/Claude/claude_desktop_config.json"),
        CLAUDE,
    )
    .unwrap();
    fs::create_dir_all(home.join(".cursor")).unwrap();
    fs::create_dir_all(home.join(".claude")).unwrap();
    (dir, home)
}

/// A dry run says, for each tool, what it would write where, and writes
/// nothing.
#[cfg(target_os = "linux")]
#[test]
fn a_dry_run_says_what_it_would_do_and_changes_nothing() {
    let (dir, home) = populated("dry-run");
    let before = files(&dir);
    let ran = setup(&dir, &["--dry-run"], &[("HOME", &home)]).ok();
    let program = program();
    let json = serde_json::to_string(&program).unwrap();
    let word = craft3d_automation::setup::shell_word(&program, false);
    let h = home.display();
    let expected = format!(
        "\
Claude Desktop: would add 3dcraft to \"mcpServers\" in {h}/.config/Claude/claude_desktop_config.json:
    \"3dcraft\": {{
      \"command\": {json},
      \"args\": [\"mcp\", \"--bridge\"]
    }}
Cursor: would make {h}/.cursor/mcp.json with:
    \"3dcraft\": {{
      \"type\": \"stdio\",
      \"command\": {json},
      \"args\": [\"mcp\", \"--bridge\"]
    }}
VS Code: not found (no folder {h}/.copilot)
Gemini CLI: not found (no folder {h}/.gemini)
Windsurf: not found (no folder {h}/.config/devin)
Zed: not found (no folder {h}/.config/zed)
Codex: not found (no folder {h}/.codex)
Claude Code: run this in a terminal (--scope user: for every folder, not only this one):
    claude mcp add --scope user 3dcraft -- {word} mcp --bridge

Nothing was changed (--dry-run).
"
    );
    assert_eq!(ran.stdout, expected);
    assert_eq!(files(&dir), before);
}

/// The run writes Claude Desktop's entry beside the other server, makes
/// Cursor's file, keeps a backup; a second run changes nothing; removing
/// gives Claude Desktop's file back byte for byte.
#[cfg(target_os = "linux")]
#[test]
fn connect_again_and_remove() {
    let (dir, home) = populated("connect");
    let before = files(&dir);
    let ran = setup(&dir, &[], &[("HOME", &home)]).ok();
    let claude = home.join(".config/Claude/claude_desktop_config.json");
    let cursor = home.join(".cursor/mcp.json");
    let backup = home.join(".config/Claude/claude_desktop_config.json.before-3dcraft");
    for line in [
        format!("Claude Desktop: connected: added 3dcraft to {}", claude.display()),
        format!(
            "  The file as it was before 3DCraft first changed it: {}",
            backup.display()
        ),
        format!("Cursor: connected: made {}", cursor.display()),
        "Next: quit Claude Desktop completely and start it again; restart Cursor.".to_string(),
        "Then switch on Allow AI agents in the 3DCraft window (its start screen, or the Help menu)."
            .to_string(),
    ] {
        assert!(ran.stdout.lines().any(|l| l == line), "{line}\nin:\n{}", ran.stdout);
    }
    // Exactly these three files changed or were made, all in the home.
    let after = files(&dir);
    let changed: Vec<&PathBuf> = after
        .iter()
        .filter(|(path, bytes)| before.get(*path) != Some(*bytes))
        .map(|(path, _)| path)
        .collect();
    assert_eq!(
        changed,
        [
            Path::new("home/.config/Claude/claude_desktop_config.json"),
            Path::new("home/.config/Claude/claude_desktop_config.json.before-3dcraft"),
            Path::new("home/.cursor/mcp.json"),
        ]
    );
    assert_eq!(fs::read_to_string(&backup).unwrap(), CLAUDE);
    let value: serde_json::Value = serde_json::from_slice(&fs::read(&claude).unwrap()).unwrap();
    assert_eq!(
        value["mcpServers"]["3dcraft"],
        serde_json::json!({"command": program(), "args": ["mcp", "--bridge"]})
    );
    assert_eq!(value["mcpServers"]["other"]["args"][1], "other");

    // Again: nothing to do.
    let again = setup(&dir, &[], &[("HOME", &home)]).ok();
    assert!(
        again
            .stdout
            .contains("Claude Desktop: already connected in"),
        "{}",
        again.stdout
    );
    assert!(!again.stdout.contains("Next:"), "{}", again.stdout);
    assert_eq!(files(&dir), after);

    // Removed: Claude Desktop's file as it was, the backup kept.
    let removed = setup(
        &dir,
        &[
            "--remove",
            "--client",
            "claude-desktop",
            "--client",
            "cursor",
        ],
        &[("HOME", &home)],
    )
    .ok();
    assert!(
        removed
            .stdout
            .contains("Claude Desktop: took 3dcraft out of"),
        "{}",
        removed.stdout
    );
    assert!(
        !removed.stdout.contains("Allow AI agents"),
        "{}",
        removed.stdout
    );
    assert_eq!(fs::read_to_string(&claude).unwrap(), CLAUDE);
    assert_eq!(fs::read_to_string(&cursor).unwrap(), "{}\n");
    assert_eq!(fs::read_to_string(&backup).unwrap(), CLAUDE);
}

/// A tool named and not found, VS Code without GitHub Copilot's folder,
/// and a file that is not plain JSON: said, nothing made, exit code 1.
#[cfg(target_os = "linux")]
#[test]
fn what_cannot_be_done_is_said_and_fails() {
    let dir = folder("cannot");
    let home = dir.join("home");
    let ran = setup(&dir, &["--client", "zed"], &[("HOME", &home)]).failed(1);
    assert!(
        ran.stdout.starts_with("Zed: not found (no folder "),
        "{}",
        ran.stdout
    );
    assert!(
        ran.stderr
            .contains("not every tool was set up: Zed (not found)"),
        "{}",
        ran.stderr
    );

    fs::create_dir_all(home.join(".config/Code/User")).unwrap();
    let commented = "{\n  // mine\n  \"mcpServers\": {}\n}\n";
    fs::create_dir_all(home.join(".gemini")).unwrap();
    fs::write(home.join(".gemini/settings.json"), commented).unwrap();
    let before = files(&dir);
    let ran = setup(&dir, &[], &[("HOME", &home)]).failed(1);
    assert!(
        ran.stdout.contains(&format!(
            "VS Code: found ({}), but the folder of the MCP file it reads, {}, does not exist yet",
            home.join(".config/Code/User").display(),
            home.join(".copilot").display()
        )),
        "{}",
        ran.stdout
    );
    assert!(
        ran.stdout.contains(&format!(
            "  Put this entry into \"mcpServers\" in {} yourself:\n    \"3dcraft\": {{\n      \"type\": \"stdio\",",
            home.join(".copilot/mcp-config.json").display()
        )),
        "{}",
        ran.stdout
    );
    assert!(
        ran.stdout
            .contains("  Note: VS Code reads this file through GitHub Copilot"),
        "{}",
        ran.stdout
    );
    assert!(
        ran.stdout.contains(&format!(
            "Gemini CLI: left as it was: {}: it has // comments",
            home.join(".gemini/settings.json").display()
        )),
        "{}",
        ran.stdout
    );
    assert!(
        ran.stderr
            .contains("VS Code (no folder for its file), Gemini CLI (file left as it was)"),
        "{}",
        ran.stderr
    );
    assert_eq!(files(&dir), before);
}

/// `--headless DIR` writes the headless server with DIR made absolute; the
/// AppImage, when the program runs in one, is the program written.
#[cfg(target_os = "linux")]
#[test]
fn headless_and_the_appimage_are_written_as_such() {
    let dir = folder("headless");
    let home = dir.join("home");
    fs::create_dir_all(home.join(".cursor")).unwrap();
    setup(
        &dir,
        &["--headless", "work", "--client", "cursor"],
        &[("HOME", &home)],
    )
    .ok();
    let value: serde_json::Value =
        serde_json::from_slice(&fs::read(home.join(".cursor/mcp.json")).unwrap()).unwrap();
    let work = dir.join("work");
    let work = work.to_str().unwrap();
    assert_eq!(
        value["mcpServers"]["3dcraft"]["args"],
        serde_json::json!([
            "mcp",
            "--automation-read-root",
            work,
            "--automation-write-root",
            work
        ])
    );
    // A folder whose parent is missing too is refused before anything.
    let ran = setup(&dir, &["--headless", "no/such/work"], &[("HOME", &home)]).failed(1);
    assert!(
        ran.stderr.contains("neither it nor the folder"),
        "{}",
        ran.stderr
    );

    let appimage = dir.join("3DCraft-x86_64.AppImage");
    fs::write(&appimage, b"").unwrap();
    fs::create_dir_all(home.join(".claude")).unwrap();
    let ran = setup(
        &dir,
        &["--dry-run", "--client", "claude-code"],
        &[("HOME", &home), ("APPIMAGE", &appimage)],
    )
    .ok();
    assert!(
        ran.stdout.contains(&format!(
            "claude mcp add --scope user 3dcraft -- {} cli mcp --bridge",
            appimage.display()
        )),
        "{}",
        ran.stdout
    );

    // A program whose path is not Unicode cannot be written into JSON:
    // said, and nothing written.
    use std::os::unix::ffi::OsStrExt;
    let odd = dir.join(std::ffi::OsStr::from_bytes(b"3DCraft-\xff.AppImage"));
    fs::write(&odd, b"").unwrap();
    let before = files(&dir);
    let ran = setup(&dir, &[], &[("HOME", &home), ("APPIMAGE", &odd)]).failed(1);
    assert!(
        ran.stderr.contains("is not valid Unicode"),
        "{}",
        ran.stderr
    );
    assert_eq!(ran.stdout, "");
    assert_eq!(files(&dir), before);
}

/// Without a home folder nothing is looked for, and nothing fails unless
/// a tool was named.
#[test]
fn without_a_home_nothing_is_looked_for() {
    let dir = folder("no-home");
    let ran = setup(&dir, &[], &[]).ok();
    assert!(
        ran.stdout.contains("Claude Desktop: not looked for: "),
        "{}",
        ran.stdout
    );
    assert!(
        ran.stdout.contains("No AI tool was found here."),
        "{}",
        ran.stdout
    );
    setup(&dir, &["--client", "cursor"], &[]).failed(1);
    assert_eq!(files(&dir).len(), 1);
}
