//! Which file each tool reads its MCP servers from, on each platform.
//!
//! Every path is the one the tool's own documentation gives, with its URL
//! beside it (fetched 2026-12-09; the sentences quoted are in
//! plan/mcp-setup/RECORDS.md of the workshop). A tool or platform its
//! documentation does not give is left out, not guessed.
//!
//! Pure: [`Places`] says where home and the platform's folders are, so the
//! tests run every platform's paths on any machine, in a temporary folder.

use super::Client;
use std::ffi::OsString;
use std::path::{Path, PathBuf};

/// The operating system whose layout of folders is used.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Platform {
    Linux,
    MacOs,
    Windows,
}

impl Platform {
    /// The platform this program was built for (another Unix is taken as
    /// Linux: the same XDG layout).
    pub fn current() -> Platform {
        if cfg!(target_os = "macos") {
            Platform::MacOs
        } else if cfg!(windows) {
            Platform::Windows
        } else {
            Platform::Linux
        }
    }
}

/// Where the tools' folders are: the home folder and the folders the
/// environment may move. Built from the environment by the program that
/// runs (only there), from a temporary folder by the tests: nothing here
/// falls back to the real environment.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Places {
    pub platform: Platform,
    /// `HOME`, on Windows `USERPROFILE`.
    pub home: Option<PathBuf>,
    /// `APPDATA` (Windows).
    pub appdata: Option<PathBuf>,
    /// `LOCALAPPDATA` (Windows): where an MSIX package's copy of Claude
    /// Desktop's folder lies.
    pub localappdata: Option<PathBuf>,
    /// `XDG_CONFIG_HOME` (Linux and macOS), used where a tool's
    /// documentation says it follows it.
    pub xdg_config_home: Option<PathBuf>,
    /// `COPILOT_HOME`: moves `~/.copilot` (GitHub Copilot, VS Code).
    pub copilot_home: Option<PathBuf>,
    /// `GEMINI_CLI_HOME`: the folder that holds `.gemini` instead of home.
    pub gemini_cli_home: Option<PathBuf>,
}

impl Places {
    /// The places with only a home and, on Windows, an `APPDATA`.
    pub fn new(platform: Platform, home: Option<PathBuf>, appdata: Option<PathBuf>) -> Self {
        Self {
            platform,
            home,
            appdata,
            localappdata: None,
            xdg_config_home: None,
            copilot_home: None,
            gemini_cli_home: None,
        }
    }

    /// The places as the environment `env` gives them. An empty variable
    /// is taken as unset.
    pub fn from_env(platform: Platform, env: &dyn Fn(&str) -> Option<OsString>) -> Self {
        let var = |name: &str| {
            env(name)
                .filter(|value| !value.is_empty())
                .map(PathBuf::from)
        };
        let windows = platform == Platform::Windows;
        Self {
            platform,
            home: var(if windows { "USERPROFILE" } else { "HOME" }),
            appdata: if windows { var("APPDATA") } else { None },
            localappdata: if windows { var("LOCALAPPDATA") } else { None },
            // "All paths set in these environment variables must be
            // absolute. If an implementation encounters a relative path in
            // any of these variables it should consider the path invalid and
            // ignore it." (XDG Base Directory Specification)
            xdg_config_home: if windows {
                None
            } else {
                var("XDG_CONFIG_HOME").filter(|path| path.is_absolute())
            },
            copilot_home: var("COPILOT_HOME"),
            gemini_cli_home: var("GEMINI_CLI_HOME"),
        }
    }

    fn home(&self) -> Result<PathBuf, String> {
        let name = if self.platform == Platform::Windows {
            "USERPROFILE"
        } else {
            "HOME"
        };
        absolute(name, self.home.as_ref())
    }

    fn appdata(&self) -> Result<PathBuf, String> {
        absolute("APPDATA", self.appdata.as_ref())
    }

    /// `$XDG_CONFIG_HOME`, else `~/.config`.
    fn xdg_config(&self) -> Result<PathBuf, String> {
        match &self.xdg_config_home {
            Some(path) if path.is_absolute() => Ok(path.clone()),
            _ => Ok(self.home()?.join(".config")),
        }
    }
}

/// The folder in `value`, which must be absolute: a tool resolves a
/// relative one against a folder we do not know.
fn absolute(name: &str, value: Option<&PathBuf>) -> Result<PathBuf, String> {
    match value {
        None => Err(format!("{name} is not set")),
        Some(path) if path.is_absolute() => Ok(path.clone()),
        Some(path) => Err(format!(
            "{name} is not an absolute path ({})",
            super::printable(&path.display().to_string())
        )),
    }
}

/// Most entries looked at in `%LOCALAPPDATA%\Packages`: a person has a
/// few hundred packages.
const MAX_PACKAGES: usize = 10_000;

/// On Windows, Claude Desktop's file in the folder of its MSIX package, when
/// that folder exists: `%LOCALAPPDATA%\Packages\Claude_*\LocalCache\Roaming\Claude`.
/// The installer from claude.ai/download is that package, and its app
/// reads this copy rather than the documented one (Anthropic's bug report
/// anthropics/claude-code#26073, open since 2026-02-16: "the app reads from
/// the virtualized path, but tells the user to edit a completely different
/// file at the real path"; claude.com/docs/third-party/claude-desktop/data-storage
/// documents the package's `LocalCache` folders for its other data). The
/// first such package by name, so the answer does not depend on the order
/// the folder is listed in.
pub(super) fn claude_package_file(places: &Places) -> Option<PathBuf> {
    if places.platform != Platform::Windows {
        return None;
    }
    let packages = places
        .localappdata
        .as_ref()
        .filter(|path| path.is_absolute())?
        .join("Packages");
    let mut found: Vec<PathBuf> = std::fs::read_dir(&packages)
        .ok()?
        .take(MAX_PACKAGES)
        .flatten()
        .filter(|entry| entry.file_name().to_string_lossy().starts_with("Claude_"))
        .map(|entry| {
            entry
                .path()
                .join("LocalCache")
                .join("Roaming")
                .join("Claude")
        })
        .filter(|dir| dir.is_dir())
        .collect();
    found.sort();
    found
        .into_iter()
        .next()
        .map(|dir| dir.join("claude_desktop_config.json"))
}

/// The AppImage this program runs from, if it runs from one: `appimage`
/// (`$APPIMAGE`) when this program, `exe`, lies beneath `appdir`
/// (`$APPDIR`, the AppImage's mount), all three absolute and there. The
/// AppImage runtime hands both variables to every program started from an
/// AppImage, so in a terminal opened inside another program's AppImage they
/// name that program: never ours unless we run from its mount. And the
/// mount must look like one: not the root of the file system, and with an
/// `AppRun` at its top ("MUST contain a file named `AppRun` in its root
/// directory", the AppImage specification,
/// https://github.com/AppImage/AppImageSpec/blob/master/draft.md), so an
/// `APPDIR` naming a folder above this program that is no AppImage's
/// (`/`, the home folder) does not make any `APPIMAGE` ours. One rule for
/// `craft3d-cli mcp setup` and the window's panel (`apps/craft3d`).
pub fn own_appimage(
    appimage: Option<&Path>,
    appdir: Option<&Path>,
    exe: Option<&Path>,
) -> Option<PathBuf> {
    let appimage = appimage.filter(|path| path.is_absolute() && path.is_file())?;
    let appdir = appdir.filter(|path| path.is_absolute() && path.is_dir())?;
    let exe = exe.filter(|path| path.is_absolute() && path.exists())?;
    let resolved = |path: &Path| std::fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf());
    let mount = resolved(appdir);
    let a_mount =
        mount.parent().is_some() && std::fs::symlink_metadata(mount.join("AppRun")).is_ok();
    (a_mount && resolved(exe).starts_with(&mount)).then(|| appimage.to_path_buf())
}

/// Where one tool keeps its MCP servers.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(super) struct Place {
    /// The folder whose existence says the tool is here: the file's folder,
    /// never made.
    pub dir: PathBuf,
    /// The file, for a tool whose file is written.
    pub file: Option<PathBuf>,
    /// The tool's own folder, when the file lives elsewhere (VS Code's
    /// `Code/User` beside `~/.copilot`): a sign the tool is here although
    /// the file's folder is not.
    pub tool_dir: Option<PathBuf>,
}

impl Place {
    fn file(dir: PathBuf, name: &str) -> Self {
        Self {
            file: Some(dir.join(name)),
            dir,
            tool_dir: None,
        }
    }

    fn folder(dir: PathBuf) -> Self {
        Self {
            dir,
            file: None,
            tool_dir: None,
        }
    }
}

/// Where `client` keeps its MCP servers on `places.platform`.
pub(super) fn place(client: Client, places: &Places) -> Result<Place, String> {
    let platform = places.platform;
    Ok(match client {
        // https://modelcontextprotocol.io/docs/develop/connect-local-servers
        // "macOS: ~/Library/Application Support/Claude/claude_desktop_config.json",
        // "Windows: %APPDATA%\Claude\claude_desktop_config.json",
        // "Linux: ~/.config/Claude/claude_desktop_config.json".
        Client::ClaudeDesktop => {
            let dir = match platform {
                Platform::Linux => places.home()?.join(".config").join("Claude"),
                Platform::MacOs => places
                    .home()?
                    .join("Library")
                    .join("Application Support")
                    .join("Claude"),
                Platform::Windows => places.appdata()?.join("Claude"),
            };
            Place::file(dir, "claude_desktop_config.json")
        }
        // https://cursor.com/docs/context/mcp (answers with
        // https://docs.grok.com/build/agents-window/mcp): "Create
        // ~/.cursor/mcp.json in your home directory for tools in every
        // project you open in the editor".
        Client::Cursor => Place::file(places.home()?.join(".cursor"), "mcp.json"),
        // https://code.visualstudio.com/docs/agents/reference/mcp-configuration:
        // "$COPILOT_HOME/mcp-config.json, or ~/.copilot/mcp-config.json when
        // COPILOT_HOME is unset". VS Code's own folder,
        // https://code.visualstudio.com/docs/configure/settings: Windows
        // "%APPDATA%\Code\User\settings.json", macOS
        // "$HOME/Library/Application Support/Code/User/settings.json", Linux
        // "$HOME/.config/Code/User/settings.json".
        Client::VsCode => {
            let dir = match &places.copilot_home {
                Some(_) => absolute("COPILOT_HOME", places.copilot_home.as_ref())?,
                None => places.home()?.join(".copilot"),
            };
            let tool_dir = match platform {
                Platform::Linux => places.home().ok().map(|home| home.join(".config")),
                Platform::MacOs => places
                    .home()
                    .ok()
                    .map(|home| home.join("Library").join("Application Support")),
                Platform::Windows => places.appdata().ok(),
            }
            .map(|config| config.join("Code").join("User"));
            Place {
                tool_dir,
                ..Place::file(dir, "mcp-config.json")
            }
        }
        // https://github.com/google-gemini/gemini-cli/blob/main/docs/reference/configuration.md:
        // "~/.gemini/settings.json (where ~ is your home directory)";
        // GEMINI_CLI_HOME "Specifies the root directory for Gemini CLI's
        // user-level configuration and storage." "The CLI will create a
        // .gemini folder inside this directory."
        Client::Gemini => {
            let root = match &places.gemini_cli_home {
                Some(_) => absolute("GEMINI_CLI_HOME", places.gemini_cli_home.as_ref())?,
                None => places.home()?,
            };
            Place::file(root.join(".gemini"), "settings.json")
        }
        // Devin Desktop, the new name of Windsurf since 2026-06-02 ("On June
        // 2, 2026, Windsurf is becoming Devin Desktop.",
        // https://docs.devin.ai/desktop/devin-desktop-faq.md), whose default
        // agent is Devin Local ("New tabs start with Devin Local when you
        // haven't chosen a preferred agent.", .../desktop/devin-local/overview.md):
        // "User | ~/.config/devin/mcp_config.json"
        // (https://docs.devin.ai/desktop/devin-local/customizations.md). The
        // Devin CLI: "global (~/.config/devin/mcp_config.json;
        // %APPDATA%\devin\mcp_config.json on Windows)", `mcpServers`,
        // `command` required, `args` and `env` optional
        // (https://docs.devin.ai/cli/extensibility/mcp/configuration.md).
        // Neither page names XDG_CONFIG_HOME (only the Windsurf JetBrains
        // plugin's page does), so it is not followed here.
        Client::Devin => {
            let config = match platform {
                Platform::Linux | Platform::MacOs => places.home()?.join(".config"),
                Platform::Windows => places.appdata()?,
            };
            Place::file(config.join("devin"), "mcp_config.json")
        }
        // https://zed.dev/docs/configuring-zed: "macOS:
        // ~/.config/zed/settings.json", "Linux: ~/.config/zed/settings.json
        // (or $XDG_CONFIG_HOME/zed/settings.json)", "Windows:
        // %APPDATA%\Zed\settings.json".
        Client::Zed => {
            let dir = match platform {
                Platform::Linux => places.xdg_config()?.join("zed"),
                Platform::MacOs => places.home()?.join(".config").join("zed"),
                Platform::Windows => places.appdata()?.join("Zed"),
            };
            Place::file(dir, "settings.json")
        }
        // https://developers.openai.com/codex/mcp (answers with
        // https://learn.chatgpt.com/docs/extend/mcp?surface=cli): "Codex
        // stores MCP configuration in config.toml", by default
        // ~/.codex/config.toml. Print only.
        Client::Codex => Place::folder(places.home()?.join(".codex")),
        // https://code.claude.com/docs/en/mcp: servers are added with
        // `claude mcp add`; ~/.claude is its folder. Print only.
        Client::ClaudeCode => Place::folder(places.home()?.join(".claude")),
    })
}
