//! Every test works in a folder of its own beneath `target/tmp`, passed in
//! as [`Places`]: no test reads or writes a real configuration file, and
//! each checks that nothing outside its folder is planned or written.

use super::json::{self, Doc, Entry, Field};
use super::paths::{self, Place};
use super::*;
use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

const CLI: &str = "/opt/3dcraft/craft3d-cli";

/// A new, empty folder for one test, with its links resolved.
fn root(name: &str) -> PathBuf {
    let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join(format!("../../target/tmp/craft3d-setup-{name}"));
    if dir.exists() {
        make_writable(&dir);
        fs::remove_dir_all(&dir).unwrap();
    }
    fs::create_dir_all(dir.join("home")).unwrap();
    // Links resolved where links are tested; on Windows `canonicalize`
    // gives a `\\?\` path, in which `/` is no separator.
    if cfg!(unix) {
        fs::canonicalize(&dir).unwrap()
    } else {
        std::path::absolute(&dir).unwrap()
    }
}

/// Undoes a read-only test's permissions, so the folder can be removed.
fn make_writable(dir: &Path) {
    for entry in fs::read_dir(dir).into_iter().flatten().flatten() {
        let path = entry.path();
        let Ok(meta) = fs::symlink_metadata(&path) else {
            continue;
        };
        if meta.is_dir() {
            make_writable(&path);
        } else if meta.is_file() && meta.permissions().readonly() {
            let mut permissions = meta.permissions();
            #[allow(clippy::permissions_set_readonly_false)]
            permissions.set_readonly(false);
            let _ = fs::set_permissions(&path, permissions);
        }
    }
}

fn places(root: &Path, platform: Platform) -> Places {
    let home = root.join("home");
    let appdata = (platform == Platform::Windows).then(|| home.join("AppData").join("Roaming"));
    Places::new(platform, Some(home), appdata)
}

fn linux(root: &Path) -> Places {
    places(root, Platform::Linux)
}

fn bridge() -> ServerCommand {
    ServerCommand::bridge(CLI.to_string(), Vec::new())
}

fn one(places: &Places, client: Client, mode: Mode) -> Planned {
    plan(places, &bridge(), &[client], mode).remove(0)
}

/// Plans and applies `mode` for `client`; what was planned and done.
fn run(places: &Places, client: Client, mode: Mode) -> (Planned, Applied) {
    let planned = one(places, client, mode);
    let applied = apply(&planned);
    (planned, applied)
}

fn file_of(places: &Places, client: Client) -> PathBuf {
    paths::place(client, places).unwrap().file.unwrap()
}

/// Makes the folder of `client`'s file and writes `text` into the file.
fn write_config(places: &Places, client: Client, text: &[u8]) -> PathBuf {
    let file = file_of(places, client);
    fs::create_dir_all(file.parent().unwrap()).unwrap();
    fs::write(&file, text).unwrap();
    file
}

fn make_folder(places: &Places, client: Client) -> PathBuf {
    let dir = paths::place(client, places).unwrap().dir;
    fs::create_dir_all(&dir).unwrap();
    dir
}

#[derive(Debug, PartialEq, Eq)]
enum Node {
    Dir,
    File(Vec<u8>),
    Link(PathBuf),
    /// A file too large to read in a test, by its length; anything else.
    Other(u64),
}

/// Everything beneath `root`: folders, files with their bytes, links with
/// their targets. Links are not followed.
fn snapshot(root: &Path) -> BTreeMap<PathBuf, Node> {
    let mut nodes = BTreeMap::new();
    let mut stack = vec![root.to_path_buf()];
    while let Some(dir) = stack.pop() {
        for entry in fs::read_dir(&dir).unwrap() {
            let path = entry.unwrap().path();
            let meta = fs::symlink_metadata(&path).unwrap();
            let node = if meta.file_type().is_symlink() {
                Node::Link(fs::read_link(&path).unwrap())
            } else if meta.is_dir() {
                stack.push(path.clone());
                Node::Dir
            } else if meta.is_file() && meta.len() <= 8 << 20 {
                Node::File(fs::read(&path).unwrap())
            } else {
                Node::Other(meta.len())
            };
            nodes.insert(path.strip_prefix(root).unwrap().to_path_buf(), node);
        }
    }
    nodes
}

fn entry_text(fields: &str) -> String {
    format!("\"3dcraft\": {{\n{fields}\n}}")
}

const PLAIN_PASTE: &str = "\"3dcraft\": {\n  \"command\": \"/opt/3dcraft/craft3d-cli\",\n  \"args\": [\"mcp\", \"--bridge\"]\n}";

// ---------------------------------------------------------------- paths

/// The file of every tool on every platform is the one its documentation
/// gives (paths.rs quotes it), as a pure function of the places.
#[test]
fn every_tool_reads_the_documented_file_on_every_platform() {
    let root = root("paths");
    let home = root.join("home");
    let appdata = home.join("AppData").join("Roaming");
    let expected = |client: Client, platform: Platform| -> PathBuf {
        let config = home.join(".config");
        match (client, platform) {
            (Client::ClaudeDesktop, Platform::Linux) => {
                config.join("Claude/claude_desktop_config.json")
            }
            (Client::ClaudeDesktop, Platform::MacOs) => {
                home.join("Library/Application Support/Claude/claude_desktop_config.json")
            }
            (Client::ClaudeDesktop, Platform::Windows) => {
                appdata.join("Claude/claude_desktop_config.json")
            }
            (Client::Cursor, _) => home.join(".cursor/mcp.json"),
            (Client::VsCode, _) => home.join(".copilot/mcp-config.json"),
            (Client::Gemini, _) => home.join(".gemini/settings.json"),
            (Client::Devin, Platform::Windows) => appdata.join("devin/mcp_config.json"),
            (Client::Devin, _) => config.join("devin/mcp_config.json"),
            (Client::Zed, Platform::Windows) => appdata.join("Zed/settings.json"),
            (Client::Zed, _) => config.join("zed/settings.json"),
            (Client::Codex, _) => home.join(".codex"),
            (Client::ClaudeCode, _) => home.join(".claude"),
        }
    };
    for platform in [Platform::Linux, Platform::MacOs, Platform::Windows] {
        let places = places(&root, platform);
        for client in Client::ALL {
            let place = paths::place(client, &places).unwrap();
            let found = place.file.clone().unwrap_or_else(|| place.dir.clone());
            assert_eq!(
                found,
                expected(client, platform),
                "{client:?} on {platform:?}"
            );
            if let Some(file) = &place.file {
                assert_eq!(file.parent(), Some(place.dir.as_path()));
            }
        }
    }
    // VS Code's own folder, the sign it is here without ~/.copilot.
    let tool_dir = |platform| {
        paths::place(Client::VsCode, &places(&root, platform))
            .unwrap()
            .tool_dir
            .unwrap()
    };
    assert_eq!(tool_dir(Platform::Linux), home.join(".config/Code/User"));
    assert_eq!(
        tool_dir(Platform::MacOs),
        home.join("Library/Application Support/Code/User")
    );
    assert_eq!(tool_dir(Platform::Windows), appdata.join("Code/User"));
}

/// The variables a tool's documentation names move its file; nothing else
/// does, and every path stays beneath the places given.
#[test]
fn the_documented_variables_move_the_files_and_nothing_leaves_the_places() {
    let root = root("variables");
    let other = root.join("other");
    for platform in [Platform::Linux, Platform::MacOs, Platform::Windows] {
        let mut moved = places(&root, platform);
        moved.xdg_config_home = (platform != Platform::Windows).then(|| other.join("xdg"));
        moved.copilot_home = Some(other.join("copilot"));
        moved.gemini_cli_home = Some(other.join("gemini-home"));
        let file = |client| file_of(&moved, client);
        assert_eq!(file(Client::VsCode), other.join("copilot/mcp-config.json"));
        assert_eq!(
            file(Client::Gemini),
            other.join("gemini-home/.gemini/settings.json")
        );
        match platform {
            Platform::Linux => {
                assert_eq!(file(Client::Zed), other.join("xdg/zed/settings.json"));
                // Claude's and Devin's documentation give ~/.config only.
                assert!(file(Client::ClaudeDesktop).starts_with(root.join("home/.config")));
                assert!(file(Client::Devin).starts_with(root.join("home/.config/devin")));
            }
            Platform::MacOs => {
                assert!(file(Client::Devin).starts_with(root.join("home/.config/devin")));
                assert!(file(Client::Zed).starts_with(root.join("home/.config/zed")));
            }
            Platform::Windows => {}
        }
        for client in Client::ALL {
            let place = paths::place(client, &moved).unwrap();
            assert!(place.dir.starts_with(&root), "{client:?}: {place:?}");
            for planned in plan(&moved, &bridge(), &[client], Mode::Connect) {
                if let Some(file) = &planned.file {
                    assert!(file.starts_with(&root), "{file:?}");
                }
            }
        }
    }
}

#[test]
fn places_come_from_the_variables_given_and_no_others() {
    let vars: BTreeMap<&str, &str> = [
        ("HOME", "/home/me"),
        ("USERPROFILE", "C:\\Users\\me"),
        ("APPDATA", "C:\\Users\\me\\AppData\\Roaming"),
        ("XDG_CONFIG_HOME", "relative/config"),
        ("COPILOT_HOME", ""),
        ("GEMINI_CLI_HOME", "/g"),
    ]
    .into_iter()
    .collect();
    let env = |name: &str| vars.get(name).map(std::ffi::OsString::from);
    let unix = Places::from_env(Platform::Linux, &env);
    assert_eq!(unix.home, Some(PathBuf::from("/home/me")));
    assert_eq!(unix.appdata, None);
    // A relative XDG_CONFIG_HOME is ignored, as the XDG specification
    // says; an empty variable is unset.
    assert_eq!(unix.xdg_config_home, None);
    assert_eq!(unix.copilot_home, None);
    assert_eq!(unix.gemini_cli_home, Some(PathBuf::from("/g")));
    let windows = Places::from_env(Platform::Windows, &env);
    assert_eq!(windows.home, Some(PathBuf::from("C:\\Users\\me")));
    assert_eq!(
        windows.appdata,
        Some(PathBuf::from("C:\\Users\\me\\AppData\\Roaming"))
    );
    let nothing = Places::from_env(Platform::MacOs, &|_| None);
    assert_eq!(nothing, Places::new(Platform::MacOs, None, None));
}

/// Without a home folder every tool says so and the others go on; a tool
/// named is then not handled.
#[test]
fn without_a_home_folder_each_tool_says_so() {
    for platform in [Platform::Linux, Platform::MacOs, Platform::Windows] {
        let places = Places::new(platform, None, None);
        let planned = plan(&places, &bridge(), &Client::ALL, Mode::Connect);
        assert_eq!(planned.len(), Client::ALL.len());
        for planned in planned {
            let Outcome::NoPlace { why } = &planned.outcome else {
                panic!("{planned:?}");
            };
            assert!(why.ends_with("is not set"), "{why}");
            assert!(planned.outcome.handled(false));
            assert!(!planned.outcome.handled(true));
        }
    }
    let root = root("relative");
    let mut relative = linux(&root);
    relative.copilot_home = Some(PathBuf::from("copilot"));
    let planned = one(&relative, Client::VsCode, Mode::Connect);
    assert!(
        matches!(&planned.outcome, Outcome::NoPlace { why } if why.contains("COPILOT_HOME is not an absolute path")),
        "{planned:?}"
    );
}

/// A tool whose folder is missing is not found, and nothing is made.
#[test]
fn a_tool_without_its_folder_is_not_found_and_nothing_is_made() {
    let root = root("not-found");
    let before = snapshot(&root);
    for platform in [Platform::Linux, Platform::MacOs, Platform::Windows] {
        let places = places(&root, platform);
        for mode in [Mode::Connect, Mode::Remove] {
            for planned in plan(&places, &bridge(), &Client::ALL, mode) {
                assert!(
                    matches!(planned.outcome, Outcome::NotFound { ref looked } if looked.starts_with(&root)),
                    "{planned:?}"
                );
                assert_eq!(apply(&planned).outcome, planned.outcome);
            }
        }
    }
    assert_eq!(snapshot(&root), before);
}

// ------------------------------------------------------------- writing

#[test]
fn a_new_file_is_made_in_a_folder_without_one_and_gets_no_backup() {
    let root = root("fresh");
    let places = linux(&root);
    let dir = make_folder(&places, Client::Cursor);
    let (planned, applied) = run(&places, Client::Cursor, Mode::Connect);
    assert_eq!(planned.outcome, Outcome::Connect { new_file: true });
    assert_eq!(applied.outcome, planned.outcome);
    assert_eq!(applied.backup, None);
    assert_eq!(
        fs::read_to_string(dir.join("mcp.json")).unwrap(),
        "{\n  \"mcpServers\": {\n    \"3dcraft\": {\n      \"type\": \"stdio\",\n      \"command\": \"/opt/3dcraft/craft3d-cli\",\n      \"args\": [\"mcp\", \"--bridge\"]\n    }\n  }\n}\n"
    );
    // Nothing but the file was made: no temporary file left.
    let names: Vec<_> = fs::read_dir(&dir)
        .unwrap()
        .map(|e| e.unwrap().file_name())
        .collect();
    assert_eq!(names, vec![std::ffi::OsString::from("mcp.json")]);
    // The second run finds it connected and writes nothing.
    let again = one(&places, Client::Cursor, Mode::Connect);
    assert_eq!(again.outcome, Outcome::AlreadyConnected);
    assert!(again.change.is_none());
}

const CLAUDE: &str = r#"{
  "globalShortcut": "Ctrl+Space",
  "mcpServers": {
    "zeta": {"command": "npx", "args": ["-y", "z"]},
    "alpha": {
      "command": "C:\\tools\\a.exe",
      "args": [],
      "env": {"TOKEN": "x\u00e9 é"}
    }
  },
  "preferences": {"b": 1, "a": 1.50, "big": 12345678901234567890}
}
"#;

/// Every byte outside our entry stays as it was: other servers, other
/// keys, their order, escapes, numbers as they were written.
#[test]
fn other_servers_and_keys_are_kept_byte_for_byte() {
    let root = root("kept");
    let places = linux(&root);
    let file = write_config(&places, Client::ClaudeDesktop, CLAUDE.as_bytes());
    let (planned, applied) = run(&places, Client::ClaudeDesktop, Mode::Connect);
    assert_eq!(planned.outcome, Outcome::Connect { new_file: false });
    assert_eq!(planned.entry.as_deref(), Some(PLAIN_PASTE));
    assert_eq!(planned.servers_key, Some("mcpServers"));
    assert_eq!(planned.note, None);
    let after = fs::read_to_string(&file).unwrap();
    let at = CLAUDE.find("\n  },\n  \"preferences\"").unwrap();
    let inserted = ",\n    \"3dcraft\": {\n      \"command\": \"/opt/3dcraft/craft3d-cli\",\n      \"args\": [\"mcp\", \"--bridge\"]\n    }";
    assert_eq!(
        after,
        format!("{}{inserted}{}", &CLAUDE[..at], &CLAUDE[at..])
    );
    // The backup holds the file as it was.
    let backup = applied.backup.unwrap();
    assert_eq!(
        backup,
        root.join("home/.config/Claude/claude_desktop_config.json.before-3dcraft")
    );
    assert_eq!(fs::read_to_string(&backup).unwrap(), CLAUDE);
}

/// Our entry added and taken out again gives the file back byte for byte,
/// whatever its layout: indented by two or four spaces or tabs, CRLF,
/// minified, with a byte-order mark, with an escaped key, with the servers
/// object empty. A file that had no servers object keeps the one the entry
/// went into, empty: whether 3DCraft made it cannot be told from the file.
#[test]
fn connect_then_remove_gives_the_original_bytes_back() {
    let fixtures: &[(&str, &str)] = &[
        (CLAUDE, CLAUDE),
        (
            "{\n    \"mcpServers\": {\n        \"a\": {\"command\": \"x\"}\n    }\n}\n",
            "",
        ),
        (
            "{\n\t\"mcpServers\": {\n\t\t\"a\": {\n\t\t\t\"command\": \"x\"\n\t\t}\n\t}\n}",
            "",
        ),
        (
            "{\r\n  \"mcpServers\": {\r\n    \"a\": {\"command\": \"x\"}\r\n  },\r\n  \"z\": 1\r\n}\r\n",
            "",
        ),
        ("{\"mcpServers\":{\"a\":{\"command\":\"x\"}},\"z\":1}", ""),
        (
            "{\"z\": 1, \"y\": [1, 2]}",
            "{\"z\": 1, \"y\": [1, 2], \"mcpServers\": {}}",
        ),
        (
            "\u{feff}{\n  \"theme\": \"dark\"\n}\n",
            "\u{feff}{\n  \"theme\": \"dark\",\n  \"mcpServers\": {}\n}\n",
        ),
        (
            "{\n  \"mcp\\u0053ervers\": {\n    \"a\": {\"command\": \"x\"}\n  }\n}",
            "",
        ),
        ("{}", "{\n  \"mcpServers\": {}\n}"),
        ("{\"mcpServers\": {}}", ""),
        ("{\n  \"mcpServers\": {},\n  \"theme\": 1\n}", ""),
        (
            "{\n  \"mcpServers\": {\n    \"a\": {\"command\": \"x\"},\n    \"b\": {\"command\": \"y\"}\n  }\n}",
            "",
        ),
    ];
    for (index, (fixture, after_remove)) in fixtures.iter().enumerate() {
        let after_remove = if after_remove.is_empty() {
            fixture
        } else {
            after_remove
        };
        let root = root(&format!("round-trip-{index}"));
        let places = linux(&root);
        let file = write_config(&places, Client::Gemini, fixture.as_bytes());
        let (planned, applied) = run(&places, Client::Gemini, Mode::Connect);
        assert_eq!(
            applied.outcome,
            Outcome::Connect { new_file: false },
            "{fixture}"
        );
        let connected = fs::read(&file).unwrap();
        let value: serde_json::Value = serde_json::from_slice(
            connected
                .strip_prefix("\u{feff}".as_bytes())
                .unwrap_or(&connected),
        )
        .unwrap();
        assert_eq!(
            value["mcpServers"]["3dcraft"],
            serde_json::json!({"command": CLI, "args": ["mcp", "--bridge"]}),
            "{fixture}"
        );
        assert!(planned.change.is_some());
        let (_, removed) = run(&places, Client::Gemini, Mode::Remove);
        assert_eq!(removed.outcome, Outcome::Remove, "{fixture}");
        assert_eq!(fs::read_to_string(&file).unwrap(), *after_remove, "{index}");
        // The backup is from before the first change, and stays.
        assert_eq!(
            fs::read_to_string(removed.backup.unwrap()).unwrap(),
            *fixture
        );
        assert_eq!(
            one(&places, Client::Gemini, Mode::Remove).outcome,
            Outcome::NotConnected
        );
    }
}

/// The inserted text follows the file: its newline, its indentation, a
/// minified file's lack of spaces.
#[test]
fn the_entry_follows_the_files_layout() {
    let root = root("layout");
    let places = linux(&root);
    let cases: &[(&str, &str)] = &[
        (
            "{\r\n  \"mcpServers\": {\r\n    \"a\": {\"command\": \"x\"}\r\n  }\r\n}",
            "{\r\n  \"mcpServers\": {\r\n    \"a\": {\"command\": \"x\"},\r\n    \"3dcraft\": {\r\n      \"command\": \"/opt/3dcraft/craft3d-cli\",\r\n      \"args\": [\"mcp\", \"--bridge\"]\r\n    }\r\n  }\r\n}",
        ),
        (
            "{\n\t\"z\": 1\n}",
            "{\n\t\"z\": 1,\n\t\"mcpServers\": {\n\t\t\"3dcraft\": {\n\t\t\t\"command\": \"/opt/3dcraft/craft3d-cli\",\n\t\t\t\"args\": [\"mcp\", \"--bridge\"]\n\t\t}\n\t}\n}",
        ),
        (
            "{\"mcpServers\":{\"a\":{\"command\":\"x\"}},\"z\":1}",
            "{\"mcpServers\":{\"a\":{\"command\":\"x\"},\"3dcraft\":{\"command\":\"/opt/3dcraft/craft3d-cli\",\"args\":[\"mcp\",\"--bridge\"]}},\"z\":1}",
        ),
        (
            "{\"z\": 1}",
            "{\"z\": 1, \"mcpServers\": {\"3dcraft\": {\"command\": \"/opt/3dcraft/craft3d-cli\", \"args\": [\"mcp\", \"--bridge\"]}}}",
        ),
        (
            "{\n  \"mcpServers\": {}\n}",
            "{\n  \"mcpServers\": {\n    \"3dcraft\": {\n      \"command\": \"/opt/3dcraft/craft3d-cli\",\n      \"args\": [\"mcp\", \"--bridge\"]\n    }\n  }\n}",
        ),
        (
            "{}",
            "{\n  \"mcpServers\": {\n    \"3dcraft\": {\n      \"command\": \"/opt/3dcraft/craft3d-cli\",\n      \"args\": [\"mcp\", \"--bridge\"]\n    }\n  }\n}",
        ),
    ];
    for (before, after) in cases {
        let file = write_config(&places, Client::ClaudeDesktop, before.as_bytes());
        let _ = fs::remove_file(
            root.join("home/.config/Claude/claude_desktop_config.json.before-3dcraft"),
        );
        let (_, applied) = run(&places, Client::ClaudeDesktop, Mode::Connect);
        assert_eq!(
            applied.outcome,
            Outcome::Connect { new_file: false },
            "{before}"
        );
        assert_eq!(fs::read_to_string(&file).unwrap(), *after);
    }
}

/// Our entry with another command is updated: our fields replaced, a field
/// the tool added kept, every other byte as it was; then it is connected.
#[test]
fn an_entry_with_another_command_is_updated_and_extra_fields_are_kept() {
    let root = root("update");
    let places = linux(&root);
    let before = "{\n  \"mcpServers\": {\n    \"3dcraft\": {\n      \"command\": \"/old/craft3d-cli\",\n      \"args\": [\"mcp\", \"--bridge\"],\n      \"env\": {\"A\": \"1\"}\n    },\n    \"b\": {\"command\": \"y\"}\n  }\n}\n";
    let file = write_config(&places, Client::ClaudeDesktop, before.as_bytes());
    let (planned, applied) = run(&places, Client::ClaudeDesktop, Mode::Connect);
    assert_eq!(
        planned.outcome,
        Outcome::Update {
            previous: "/old/craft3d-cli mcp --bridge".to_string()
        }
    );
    assert_eq!(applied.outcome, planned.outcome);
    assert_eq!(
        fs::read_to_string(&file).unwrap(),
        before.replace("/old/craft3d-cli", CLI)
    );
    assert_eq!(
        one(&places, Client::ClaudeDesktop, Mode::Connect).outcome,
        Outcome::AlreadyConnected
    );

    // A field of ours that is missing is added after the others.
    let before = "{\n  \"mcpServers\": {\n    \"3dcraft\": {\n      \"command\": \"/opt/3dcraft/craft3d-cli\",\n      \"disabled\": false\n    }\n  }\n}";
    write_config(&places, Client::Cursor, before.as_bytes());
    let (planned, _) = run(&places, Client::Cursor, Mode::Connect);
    assert!(
        matches!(planned.outcome, Outcome::Update { .. }),
        "{planned:?}"
    );
    assert_eq!(
        fs::read_to_string(file_of(&places, Client::Cursor)).unwrap(),
        "{\n  \"mcpServers\": {\n    \"3dcraft\": {\n      \"command\": \"/opt/3dcraft/craft3d-cli\",\n      \"disabled\": false,\n      \"type\": \"stdio\",\n      \"args\": [\"mcp\", \"--bridge\"]\n    }\n  }\n}"
    );
    assert_eq!(
        one(&places, Client::Cursor, Mode::Connect).outcome,
        Outcome::AlreadyConnected
    );

    // An entry that is not an object is replaced whole.
    write_config(
        &places,
        Client::Gemini,
        b"{\"mcpServers\": {\"3dcraft\": \"\\u001b[31mred\"}}",
    );
    let (planned, _) = run(&places, Client::Gemini, Mode::Connect);
    // What the file held is shown as JSON: its escape stays an escape and
    // never reaches the terminal as a control character.
    assert_eq!(
        planned.outcome,
        Outcome::Update {
            previous: "\"\\u001b[31mred\"".to_string()
        }
    );
    assert_eq!(
        fs::read_to_string(file_of(&places, Client::Gemini)).unwrap(),
        "{\"mcpServers\": {\"3dcraft\": {\"command\": \"/opt/3dcraft/craft3d-cli\", \"args\": [\"mcp\", \"--bridge\"]}}}"
    );
}

/// "Already connected" compares the fields we write: fields a tool added
/// (Cursor's `disabled`) are not ours to judge.
#[test]
fn fields_a_tool_added_do_not_make_an_update() {
    let root = root("extra-fields");
    let places = linux(&root);
    let text = format!(
        "{{\"mcpServers\": {{\"3dcraft\": {{\"disabled\": false, \"args\": [\"mcp\", \"--bridge\"], \"command\": \"{CLI}\", \"type\": \"stdio\", \"env\": {{}}}}}}}}"
    );
    write_config(&places, Client::Cursor, text.as_bytes());
    let planned = one(&places, Client::Cursor, Mode::Connect);
    assert_eq!(planned.outcome, Outcome::AlreadyConnected);
    // Another order of args is another command.
    let swapped = text.replace("[\"mcp\", \"--bridge\"]", "[\"--bridge\", \"mcp\"]");
    write_config(&places, Client::Cursor, swapped.as_bytes());
    assert!(matches!(
        one(&places, Client::Cursor, Mode::Connect).outcome,
        Outcome::Update { .. }
    ));
}

#[test]
fn removing_takes_out_only_our_entry_wherever_it_is() {
    let root = root("remove");
    let places = linux(&root);
    let cases: &[(&str, &str)] = &[
        (
            "{\"mcpServers\": {\"3dcraft\": {\"command\": \"x\"}, \"b\": {\"command\": \"y\"}}}",
            "{\"mcpServers\": {\"b\": {\"command\": \"y\"}}}",
        ),
        (
            "{\n  \"mcpServers\": {\n    \"a\": 1,\n    \"3dcraft\": {\"command\": \"x\"},\n    \"b\": 2\n  }\n}",
            "{\n  \"mcpServers\": {\n    \"a\": 1,\n    \"b\": 2\n  }\n}",
        ),
        (
            "{\"mcpServers\": {\"3dcraft\": {}}, \"z\": 1}",
            "{\"mcpServers\": {}, \"z\": 1}",
        ),
        (
            "{\"mcpServers\": {\"3dcraft\": {}}}",
            "{\"mcpServers\": {}}",
        ),
        (
            "{\n  \"mcpServers\": {\n    \"3dcraft\": {}\n  }\n}",
            "{\n  \"mcpServers\": {}\n}",
        ),
    ];
    for (before, after) in cases {
        let file = write_config(&places, Client::Devin, before.as_bytes());
        let (_, applied) = run(&places, Client::Devin, Mode::Remove);
        assert_eq!(applied.outcome, Outcome::Remove, "{before}");
        assert_eq!(fs::read_to_string(&file).unwrap(), *after);
    }
    // Nothing to take out.
    write_config(&places, Client::Devin, b"{\"mcpServers\": {\"b\": 1}}");
    let planned = one(&places, Client::Devin, Mode::Remove);
    assert_eq!(planned.outcome, Outcome::NotConnected);
    assert!(planned.change.is_none());
    fs::remove_file(file_of(&places, Client::Devin)).unwrap();
    assert_eq!(
        one(&places, Client::Devin, Mode::Remove).outcome,
        Outcome::NotConnected
    );
}

// ------------------------------------------------------------- refusing

/// A file 3DCraft does not edit is left as it is, and the entry is given
/// to paste: not plain JSON, not UTF-8, a key twice, the wrong shapes.
#[test]
fn a_file_that_is_not_plain_json_is_refused_and_left_alone() {
    let deep = format!("{{\"a\": {}{}}}", "[".repeat(100_000), "]".repeat(100_000));
    let cases: Vec<(Vec<u8>, &str)> = vec![
        (
            b"{\n  // mine\n  \"mcpServers\": {}\n}".to_vec(),
            "// comments",
        ),
        (b"{\"mcpServers\": {} /* c */}".to_vec(), "/* */ comment"),
        (b"{\"mcpServers\": {},}".to_vec(), "not valid JSON"),
        (b"".to_vec(), "not valid JSON"),
        (b"[]".to_vec(), "top level is not a JSON object"),
        (
            b"{\"mcpServers\": []}".to_vec(),
            "\"mcpServers\" is not an object",
        ),
        (
            b"{\"a\": 1, \"a\": 2}".to_vec(),
            "the key \"a\" is in it twice",
        ),
        (
            b"{\"mcpServers\": {\"b\": 1, \"b\": 2}}".to_vec(),
            "is in its \"mcpServers\" twice",
        ),
        (
            b"{\"mcpServers\": {\"3dcraft\": {\"command\": \"a\", \"command\": \"b\"}}}".to_vec(),
            "in its entry \"3dcraft\" twice",
        ),
        (b"{\"a\": \"\xff\"}".to_vec(), "not UTF-8"),
        (deep.into_bytes(), "not valid JSON"),
    ];
    let root = root("refused");
    let places = linux(&root);
    for (text, why_part) in cases {
        let file = write_config(&places, Client::ClaudeDesktop, &text);
        let before = snapshot(&root);
        for mode in [Mode::Connect, Mode::Remove] {
            let (planned, applied) = run(&places, Client::ClaudeDesktop, mode);
            let Outcome::Refused { why, paste } = &planned.outcome else {
                panic!("{:?}: {planned:?}", String::from_utf8_lossy(&text));
            };
            assert!(why.contains(why_part), "{why}");
            assert_eq!(
                paste.as_deref(),
                (mode == Mode::Connect).then_some(PLAIN_PASTE)
            );
            assert!(!planned.outcome.handled(false));
            assert_eq!(applied.outcome, planned.outcome);
        }
        assert_eq!(snapshot(&root), before);
        assert_eq!(fs::read(&file).unwrap(), text);
    }
}

/// What is not a plain file, or may not be written, is refused or fails
/// with why; nothing is written and nothing panics.
#[test]
fn folders_large_and_read_only_files_are_refused() {
    let root = root("kinds");
    let places = linux(&root);
    let file = file_of(&places, Client::Cursor);
    fs::create_dir_all(&file).unwrap();
    let refused = |part: &str| {
        let before = snapshot(&root);
        let (planned, applied) = run(&places, Client::Cursor, Mode::Connect);
        assert!(
            matches!(&planned.outcome, Outcome::Refused { why, paste: Some(_) } if why.contains(part)),
            "{planned:?}"
        );
        assert_eq!(applied.outcome, planned.outcome);
        assert_eq!(snapshot(&root), before);
    };
    refused("it is a folder");
    fs::remove_dir(&file).unwrap();

    // 4 GiB and a byte, sparse: refused by its length, never read. (On
    // Windows, whose files are not sparse unless asked, just over 4 MiB.)
    let big = fs::File::create(&file).unwrap();
    big.set_len(if cfg!(unix) {
        (4 << 30) + 1
    } else {
        (4 << 20) + 1
    })
    .unwrap();
    drop(big);
    refused("larger than 4 MiB");
    fs::remove_file(&file).unwrap();

    fs::write(&file, b"{}").unwrap();
    let mut permissions = fs::metadata(&file).unwrap().permissions();
    permissions.set_readonly(true);
    fs::set_permissions(&file, permissions).unwrap();
    refused("read-only");
    make_writable(&root);
}

#[cfg(unix)]
#[test]
fn links_are_followed_and_bad_links_are_reported() {
    use std::os::unix::fs::symlink;
    let root = root("links");
    let places = linux(&root);
    let dir = make_folder(&places, Client::Cursor);
    let file = dir.join("mcp.json");

    // A link to a file elsewhere (dotfiles): the file is written, the link
    // stays, the backup is beside the file.
    let real = root.join("dotfiles/cursor-mcp.json");
    fs::create_dir_all(real.parent().unwrap()).unwrap();
    fs::write(&real, b"{\"mcpServers\": {}}").unwrap();
    symlink(&real, &file).unwrap();
    let (_, applied) = run(&places, Client::Cursor, Mode::Connect);
    assert_eq!(applied.outcome, Outcome::Connect { new_file: false });
    assert_eq!(fs::read_link(&file).unwrap(), real);
    assert!(fs::read_to_string(&real).unwrap().contains("\"3dcraft\""));
    assert_eq!(
        applied.backup,
        Some(root.join("dotfiles/cursor-mcp.json.before-3dcraft"))
    );
    assert!(!dir.join("mcp.json.before-3dcraft").exists());
    fs::remove_file(&file).unwrap();

    // A link to nothing, a loop of links, a link to something that is not
    // a file: refused or failed, nothing written.
    let cases: &[(&dyn Fn(), &str)] = &[
        (
            &|| symlink(root.join("missing.json"), &file).unwrap(),
            "does not exist",
        ),
        (
            &|| {
                symlink(dir.join("loop"), &file).unwrap();
                symlink(&file, dir.join("loop")).unwrap();
            },
            "cannot read",
        ),
        (&|| symlink("/dev/null", &file).unwrap(), "not a plain file"),
    ];
    for (make, part) in cases {
        make();
        let before = snapshot(&root);
        let (planned, applied) = run(&places, Client::Cursor, Mode::Connect);
        let why = match &planned.outcome {
            Outcome::Refused { why, .. } | Outcome::Failed { why } => why.clone(),
            other => panic!("{other:?}"),
        };
        assert!(why.contains(part), "{why}");
        assert_eq!(applied.outcome, planned.outcome);
        assert_eq!(snapshot(&root), before);
        fs::remove_file(&file).unwrap();
        let _ = fs::remove_file(dir.join("loop"));
    }
}

// --------------------------------------------------------------- backups

/// Before the first change the file is copied beside it; a later change or
/// a removal keeps that copy as it is; a copy that is there already (even
/// a link) is never written through.
#[test]
fn the_backup_is_made_once_and_kept() {
    let root = root("backup");
    let places = linux(&root);
    let first = b"{\"mcpServers\": {\"b\": {\"command\": \"y\"}}}";
    let file = write_config(&places, Client::ClaudeDesktop, first);
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        fs::set_permissions(&file, fs::Permissions::from_mode(0o600)).unwrap();
    }
    let backup = PathBuf::from(format!("{}.before-3dcraft", file.display()));
    let (_, applied) = run(&places, Client::ClaudeDesktop, Mode::Connect);
    assert_eq!(applied.backup.as_ref(), Some(&backup));
    assert_eq!(fs::read(&backup).unwrap(), first);
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let mode = |path: &Path| fs::metadata(path).unwrap().permissions().mode() & 0o777;
        assert_eq!(mode(&backup), 0o600);
        assert_eq!(mode(&file), 0o600);
    }
    // An update and a removal keep the first copy.
    let headless = ServerCommand::headless(CLI.to_string(), Vec::new(), "/work".to_string());
    let planned = plan(&places, &headless, &[Client::ClaudeDesktop], Mode::Connect).remove(0);
    assert!(matches!(planned.outcome, Outcome::Update { .. }));
    assert_eq!(apply(&planned).backup.as_ref(), Some(&backup));
    let (_, removed) = run(&places, Client::ClaudeDesktop, Mode::Remove);
    assert_eq!(removed.backup.as_ref(), Some(&backup));
    assert_eq!(fs::read(&backup).unwrap(), first);
    assert_eq!(fs::read(&file).unwrap(), first);

    // A folder where the backup goes: no change without a backup. The
    // file is left as it is, and the person is told what is in the way.
    fs::remove_file(&backup).unwrap();
    fs::create_dir(&backup).unwrap();
    let before = snapshot(&root);
    let (planned, applied) = run(&places, Client::ClaudeDesktop, Mode::Connect);
    assert!(
        matches!(&planned.outcome, Outcome::Refused { why, paste: Some(_) } if why.contains("is a folder")),
        "{planned:?}"
    );
    assert_eq!(applied.backup, None);
    assert_eq!(snapshot(&root), before);
    fs::remove_dir(&backup).unwrap();

    // A link there, to a file or a folder: the same, its target untouched.
    #[cfg(unix)]
    {
        let elsewhere = root.join("elsewhere.txt");
        fs::write(&elsewhere, b"not yours").unwrap();
        for target in [elsewhere.clone(), root.clone()] {
            std::os::unix::fs::symlink(&target, &backup).unwrap();
            let before = snapshot(&root);
            let (planned, _) = run(&places, Client::ClaudeDesktop, Mode::Connect);
            assert!(
                matches!(&planned.outcome, Outcome::Refused { why, .. } if why.contains("is a link")),
                "{planned:?}"
            );
            assert_eq!(snapshot(&root), before);
            fs::remove_file(&backup).unwrap();
        }
        assert_eq!(fs::read(&elsewhere).unwrap(), b"not yours");
    }

    // Placed between the plan and the writing: refused then, nothing
    // written.
    let planned = one(&places, Client::ClaudeDesktop, Mode::Connect);
    assert!(planned.outcome.changes(), "{planned:?}");
    fs::create_dir(&backup).unwrap();
    let applied = apply(&planned);
    assert!(
        matches!(&applied.outcome, Outcome::Failed { why } if why.contains("is a folder")),
        "{applied:?}"
    );
    assert_eq!(fs::read(&file).unwrap(), first);
}

/// Runs at once on one file (R2-2): every run ends connected or already
/// connected (after "run again" when another changed the file between its
/// plan and its writing, as a person would), the file holds our entry and
/// the other server, and there is one backup, with the original bytes.
#[test]
fn runs_at_once_end_connected_with_one_backup() {
    let root = root("at-once");
    let places = linux(&root);
    let original = b"{\"mcpServers\": {\"other\": {\"command\": \"x\"}}}".to_vec();
    for round in 0..20 {
        let file = write_config(&places, Client::Cursor, &original);
        let backup = file.with_file_name("mcp.json.before-3dcraft");
        let _ = fs::remove_file(&backup);
        let start = std::sync::Barrier::new(4);
        let outcomes: Vec<Outcome> = std::thread::scope(|scope| {
            let runs: Vec<_> = (0..4)
                .map(|_| {
                    scope.spawn(|| {
                        start.wait();
                        let mut outcome = None;
                        for _ in 0..50 {
                            let (_, applied) = run(&places, Client::Cursor, Mode::Connect);
                            let again = matches!(&applied.outcome, Outcome::Failed { why } if why.contains("changed since it was read"));
                            outcome = Some(applied.outcome);
                            if !again {
                                break;
                            }
                        }
                        outcome.unwrap()
                    })
                })
                .collect();
            runs.into_iter().map(|run| run.join().unwrap()).collect()
        });
        for outcome in &outcomes {
            assert!(
                matches!(
                    outcome,
                    Outcome::Connect { new_file: false } | Outcome::AlreadyConnected
                ),
                "round {round}: {outcomes:?}"
            );
        }
        assert_eq!(fs::read(&backup).unwrap(), original, "round {round}");
        let value: serde_json::Value = serde_json::from_slice(&fs::read(&file).unwrap()).unwrap();
        assert_eq!(value["mcpServers"]["other"]["command"], "x");
        assert_eq!(value["mcpServers"]["3dcraft"]["command"], CLI);
        // Nothing else in the folder: no second backup, no temporary file.
        let mut names: Vec<_> = fs::read_dir(file.parent().unwrap())
            .unwrap()
            .map(|entry| entry.unwrap().file_name())
            .collect();
        names.sort();
        assert_eq!(
            names,
            ["mcp.json", "mcp.json.before-3dcraft"],
            "round {round}"
        );
    }
}

/// The owner check that keeps a run under sudo from leaving files another
/// user owns: its rule (a run as another user cannot be made in a test).
#[cfg(unix)]
#[test]
fn a_file_made_by_another_user_is_not_put_in_place() {
    assert!(write::owner_matches(1000, 1000));
    assert!(!write::owner_matches(0, 1000));
    // As the runner's own user, a new file and a changed one go in.
    let root = root("owner");
    let places = linux(&root);
    make_folder(&places, Client::Cursor);
    assert_eq!(
        run(&places, Client::Cursor, Mode::Connect).1.outcome,
        Outcome::Connect { new_file: true }
    );
}

/// The file is read again before it is written: one changed meanwhile is
/// not overwritten.
#[test]
fn a_file_changed_after_planning_is_not_written() {
    let root = root("meanwhile");
    let places = linux(&root);
    let file = write_config(&places, Client::Gemini, b"{\"theme\": \"a\"}");
    let planned = one(&places, Client::Gemini, Mode::Connect);
    fs::write(&file, b"{\"theme\": \"b\"}").unwrap();
    let applied = apply(&planned);
    assert!(
        matches!(&applied.outcome, Outcome::Failed { why } if why.contains("changed since it was read")),
        "{applied:?}"
    );
    assert_eq!(fs::read(&file).unwrap(), b"{\"theme\": \"b\"}");
    assert!(
        !root
            .join("home/.gemini/settings.json.before-3dcraft")
            .exists()
    );

    // Made meanwhile, where there was none.
    fs::remove_file(&file).unwrap();
    let planned = one(&places, Client::Gemini, Mode::Connect);
    fs::write(&file, b"{}").unwrap();
    assert!(matches!(apply(&planned).outcome, Outcome::Failed { .. }));
    assert_eq!(fs::read(&file).unwrap(), b"{}");
}

/// Planning, which a dry run is, writes nothing, for every tool.
#[test]
fn planning_writes_nothing() {
    let root = root("dry-run");
    let places = linux(&root);
    write_config(&places, Client::ClaudeDesktop, CLAUDE.as_bytes());
    write_config(
        &places,
        Client::Gemini,
        b"{\"mcpServers\": {\"3dcraft\": {\"command\": \"old\"}}}",
    );
    make_folder(&places, Client::Cursor);
    make_folder(&places, Client::Zed);
    make_folder(&places, Client::ClaudeCode);
    let before = snapshot(&root);
    for mode in [Mode::Connect, Mode::Remove] {
        let planned = plan(&places, &bridge(), &Client::ALL, mode);
        assert_eq!(planned.len(), Client::ALL.len());
        for planned in &planned {
            if let Some(file) = &planned.file {
                assert!(file.starts_with(&root), "{file:?}");
            }
        }
    }
    assert_eq!(snapshot(&root), before);
}

// ---------------------------------------------------------------- tools

/// VS Code is there but GitHub Copilot's folder is not: it says so, gives
/// the entry to paste and makes no folder. With the folder the file gets
/// the fields of VS Code's example.
#[test]
fn vs_code_without_its_copilot_folder_is_told_and_nothing_is_made() {
    let root = root("vscode");
    let places = linux(&root);
    let code = root.join("home/.config/Code/User");
    fs::create_dir_all(&code).unwrap();
    let before = snapshot(&root);
    let (planned, applied) = run(&places, Client::VsCode, Mode::Connect);
    let Outcome::NoFolder {
        found,
        folder,
        file_text,
    } = &planned.outcome
    else {
        panic!("{planned:?}");
    };
    assert_eq!(found, &code);
    assert_eq!(folder, &root.join("home/.copilot"));
    // The whole file to make, not an entry to paste into a file that is
    // not there.
    assert_eq!(
        file_text,
        "{\n  \"mcpServers\": {\n    \"3dcraft\": {\n      \"type\": \"stdio\",\n      \"command\": \"/opt/3dcraft/craft3d-cli\",\n      \"args\": [\"mcp\", \"--bridge\"],\n      \"tools\": [\"*\"]\n    }\n  }\n}\n"
    );
    // Not asked for, nothing to do; asked for, not done.
    assert!(planned.outcome.handled(false));
    assert!(!planned.outcome.handled(true));
    assert_eq!(applied.outcome, planned.outcome);
    assert_eq!(snapshot(&root), before);
    assert!(
        planned
            .note
            .is_some_and(|note| note.contains("VS Code 1.143"))
    );
    // Removing: not there, not found.
    assert!(matches!(
        one(&places, Client::VsCode, Mode::Remove).outcome,
        Outcome::NotFound { .. }
    ));

    make_folder(&places, Client::VsCode);
    let (_, applied) = run(&places, Client::VsCode, Mode::Connect);
    assert_eq!(applied.outcome, Outcome::Connect { new_file: true });
    let value: serde_json::Value =
        serde_json::from_slice(&fs::read(root.join("home/.copilot/mcp-config.json")).unwrap())
            .unwrap();
    assert_eq!(
        value,
        serde_json::json!({"mcpServers": {"3dcraft": {
            "type": "stdio", "command": CLI, "args": ["mcp", "--bridge"], "tools": ["*"]
        }}})
    );
}

/// Zed's settings may hold `//` comments: they are kept byte for byte,
/// a `//` inside a string is text, and the entry goes in `context_servers`.
#[test]
fn zed_keeps_its_comments_byte_for_byte() {
    let settings = "// Zed settings\n//\n// documentation: https://zed.dev/docs/configuring-zed\n{\n  // the theme: \"One Dark\"\n  \"theme\": \"One Dark\",\n  \"base_keymap\": \"VSCode\", // after a value\n  \"url\": \"https://example.com/a//b\",\n  \"ui_font_size\": 16\n}\n";
    let root = root("zed");
    let places = linux(&root);
    let file = write_config(&places, Client::Zed, settings.as_bytes());
    let (planned, applied) = run(&places, Client::Zed, Mode::Connect);
    assert_eq!(planned.servers_key, Some("context_servers"));
    assert_eq!(applied.outcome, Outcome::Connect { new_file: false });
    let after = fs::read_to_string(&file).unwrap();
    // The output is the input with one span inserted after `16`.
    let at = settings.find("16").unwrap() + 2;
    let inserted = ",\n  \"context_servers\": {\n    \"3dcraft\": {\n      \"command\": \"/opt/3dcraft/craft3d-cli\",\n      \"args\": [\"mcp\", \"--bridge\"],\n      \"env\": {}\n    }\n  }";
    assert_eq!(
        after,
        format!("{}{inserted}{}", &settings[..at], &settings[at..])
    );
    // Removing gives every byte back but the servers object, which stays
    // (empty): whether 3DCraft made it cannot be told from the file.
    let (_, removed) = run(&places, Client::Zed, Mode::Remove);
    assert_eq!(removed.outcome, Outcome::Remove);
    assert_eq!(
        fs::read_to_string(&file).unwrap(),
        format!(
            "{},\n  \"context_servers\": {{}}{}",
            &settings[..at],
            &settings[at..]
        )
    );
    // Connected and removed again from there: those bytes come back.
    let kept = fs::read_to_string(&file).unwrap();
    run(&places, Client::Zed, Mode::Connect);
    run(&places, Client::Zed, Mode::Remove);
    assert_eq!(fs::read_to_string(&file).unwrap(), kept);
}

#[test]
fn zed_comments_are_blanked_outside_strings_only() {
    let text = "// a\n{\"u\": \"http://x//y\", // b\r\n\"v\": 1}\n";
    let blanked = json::blank(text.as_bytes(), true).unwrap();
    assert_eq!(blanked.len(), text.len());
    assert_eq!(
        String::from_utf8(blanked).unwrap(),
        "    \n{\"u\": \"http://x//y\",     \r\n\"v\": 1}\n"
    );
    // Without comments allowed, a `//` in a string is still text.
    assert!(json::blank(b"{\"u\": \"http://x//y\"}", false).is_ok());
    let doc = Doc::parse(text.as_bytes().to_vec(), true, "context_servers").unwrap();
    assert_eq!(doc.existing("3dcraft"), None);
    // A block comment and a trailing comma are refused, even for Zed.
    let root = root("zed-refused");
    let places = linux(&root);
    for text in ["{\"a\": 1 /* b */}", "{\n  \"a\": 1, // b\n}"] {
        let file = write_config(&places, Client::Zed, text.as_bytes());
        let planned = one(&places, Client::Zed, Mode::Connect);
        assert!(
            matches!(&planned.outcome, Outcome::Refused { paste: Some(_), .. }),
            "{planned:?}"
        );
        assert!(apply(&planned).backup.is_none());
        assert_eq!(fs::read_to_string(&file).unwrap(), text);
    }
}

/// Where a comment ends the last member's line or fills an empty object,
/// the entry goes after it, and removing it deletes no comment.
#[test]
fn zed_entries_go_after_comments_and_leave_them() {
    let root = root("zed-comments");
    let places = linux(&root);
    let entry = "\"3dcraft\": {\n      \"command\": \"/opt/3dcraft/craft3d-cli\",\n      \"args\": [\"mcp\", \"--bridge\"],\n      \"env\": {}\n    }";
    // The file, connected, and removed again (the servers object made by
    // the connection stays, empty).
    let cases: Vec<(&str, String, &str)> = vec![
        (
            "{\n  \"theme\": \"One Dark\" // mine\n}",
            format!(
                "{{\n  \"theme\": \"One Dark\", // mine\n  \"context_servers\": {{\n    {entry}\n  }}\n}}"
            ),
            "{\n  \"theme\": \"One Dark\", // mine\n  \"context_servers\": {}\n}",
        ),
        (
            "{\n  // nothing yet\n}",
            format!("{{\n  // nothing yet\n  \"context_servers\": {{\n    {entry}\n  }}\n}}"),
            "{\n  // nothing yet\n  \"context_servers\": {}\n}",
        ),
        (
            "// header\n{\n  \"context_servers\": {\n    // mine\n  }\n}",
            format!("// header\n{{\n  \"context_servers\": {{\n    // mine\n    {entry}\n  }}\n}}"),
            "// header\n{\n  \"context_servers\": {\n    // mine\n  }\n}",
        ),
        (
            "{\n  \"context_servers\": {}, // none yet\n  \"vim_mode\": true\n}",
            format!(
                "{{\n  \"context_servers\": {{\n    {entry}\n  }}, // none yet\n  \"vim_mode\": true\n}}"
            ),
            "{\n  \"context_servers\": {}, // none yet\n  \"vim_mode\": true\n}",
        ),
    ];
    for (before, after, removed_again) in &cases {
        let file = write_config(&places, Client::Zed, before.as_bytes());
        let _ = fs::remove_file(root.join("home/.config/zed/settings.json.before-3dcraft"));
        let (_, applied) = run(&places, Client::Zed, Mode::Connect);
        assert_eq!(
            applied.outcome,
            Outcome::Connect { new_file: false },
            "{before}"
        );
        assert_eq!(fs::read_to_string(&file).unwrap(), *after);
        let (_, removed) = run(&places, Client::Zed, Mode::Remove);
        assert_eq!(removed.outcome, Outcome::Remove);
        assert_eq!(fs::read_to_string(&file).unwrap(), *removed_again);
    }
    // A `//` comment that ends the line before our entry, with a member
    // after it: ours goes with the comma after it, the comment stays where
    // it was (the reviewer's three inputs, 2026-12-09; before, refused as
    // a bug in 3DCraft).
    for (before, after) in [
        (
            "{\n  \"theme\": \"One Dark\",\n  // AI\n  \"context_servers\": {\n    \"3dcraft\": {\"command\": \"x\"}\n  },\n  \"vim_mode\": true\n}\n",
            "{\n  \"theme\": \"One Dark\",\n  // AI\n  \"context_servers\": {},\n  \"vim_mode\": true\n}\n",
        ),
        (
            "{\n  \"context_servers\": {\n    \"a\": {},\n    // 3D\n    \"3dcraft\": {\"command\": \"x\"},\n    \"b\": {}\n  }\n}\n",
            "{\n  \"context_servers\": {\n    \"a\": {},\n    // 3D\n    \"b\": {}\n  }\n}\n",
        ),
        (
            "{\n  \"context_servers\": {\n    \"a\": {}, // a\n    \"3dcraft\": {\"command\": \"x\"},\n    \"b\": {}\n  }\n}\n",
            "{\n  \"context_servers\": {\n    \"a\": {}, // a\n    \"b\": {}\n  }\n}\n",
        ),
    ] {
        let file = write_config(&places, Client::Zed, before.as_bytes());
        let _ = fs::remove_file(root.join("home/.config/zed/settings.json.before-3dcraft"));
        let (_, removed) = run(&places, Client::Zed, Mode::Remove);
        assert_eq!(removed.outcome, Outcome::Remove, "{before}");
        assert_eq!(fs::read_to_string(&file).unwrap(), after);
    }
    // A comment someone wrote beside our entry stays when it goes.
    let before = "{\n  \"context_servers\": {\n    \"a\": {}, // about a\n    // about 3dcraft\n    \"3dcraft\": {}\n  }\n}";
    let file = write_config(&places, Client::Zed, before.as_bytes());
    let (_, removed) = run(&places, Client::Zed, Mode::Remove);
    assert_eq!(removed.outcome, Outcome::Remove);
    assert_eq!(
        fs::read_to_string(&file).unwrap(),
        "{\n  \"context_servers\": {\n    \"a\": {} // about a\n    // about 3dcraft\n  }\n}"
    );
}

/// Claude Code and Codex are not written: the command to run is given,
/// quoted for the platform, with Claude Code's scope for every folder.
#[test]
fn claude_code_and_codex_get_the_command_to_run() {
    let root = root("print-only");
    let places = linux(&root);
    let before = snapshot(&root);
    for client in [Client::ClaudeCode, Client::Codex] {
        assert!(matches!(
            one(&places, client, Mode::Connect).outcome,
            Outcome::NotFound { .. }
        ));
    }
    make_folder(&places, Client::ClaudeCode);
    make_folder(&places, Client::Codex);
    let before_runs = snapshot(&root);
    assert_ne!(before, before_runs);
    let outcome = |client, mode, places: &Places, command: &ServerCommand| {
        plan(places, command, &[client], mode).remove(0).outcome
    };
    let Outcome::PrintOnly { say, run } =
        outcome(Client::ClaudeCode, Mode::Connect, &places, &bridge())
    else {
        panic!();
    };
    assert!(say.contains("for every folder, not only this one"), "{say}");
    assert_eq!(
        run.as_deref(),
        Some("claude mcp add --scope user 3dcraft -- /opt/3dcraft/craft3d-cli mcp --bridge")
    );
    let Outcome::PrintOnly { run, .. } =
        outcome(Client::ClaudeCode, Mode::Remove, &places, &bridge())
    else {
        panic!();
    };
    assert_eq!(
        run.as_deref(),
        Some("claude mcp remove 3dcraft --scope user")
    );
    let Outcome::PrintOnly { run, .. } = outcome(Client::Codex, Mode::Connect, &places, &bridge())
    else {
        panic!();
    };
    assert_eq!(
        run.as_deref(),
        Some("codex mcp add 3dcraft -- /opt/3dcraft/craft3d-cli mcp --bridge")
    );
    let Outcome::PrintOnly { say, run } = outcome(Client::Codex, Mode::Remove, &places, &bridge())
    else {
        panic!();
    };
    assert_eq!(run, None);
    assert!(say.contains("[mcp_servers.3dcraft]"), "{say}");

    // Quoted for Windows and for a POSIX shell.
    let windows = places_for_print(&root, Platform::Windows);
    let spaced = ServerCommand::bridge(
        "C:\\Program Files\\3DCraft\\craft3d-cli.exe".to_string(),
        Vec::new(),
    );
    let Outcome::PrintOnly { run, .. } =
        outcome(Client::ClaudeCode, Mode::Connect, &windows, &spaced)
    else {
        panic!();
    };
    assert_eq!(
        run.as_deref(),
        Some(
            r#"claude mcp add --scope user 3dcraft -- "C:\Program Files\3DCraft\craft3d-cli.exe" mcp --bridge"#
        )
    );
    let quoted = ServerCommand::headless(
        "/opt/3D Craft/cli".to_string(),
        Vec::new(),
        "/w/it's".to_string(),
    );
    assert_eq!(
        quoted.line(Platform::Linux),
        r"'/opt/3D Craft/cli' mcp --automation-read-root '/w/it'\''s' --automation-write-root '/w/it'\''s'"
    );
    assert_eq!(snapshot(&root), before_runs);
}

fn places_for_print(root: &Path, platform: Platform) -> Places {
    places(root, platform)
}

/// A `,` or `=` in a Windows path is quoted: PowerShell reads a bare `,`
/// as a list, also in the line printed for Claude Code, where the path is
/// an argument; Command Prompt ends a program's name at either. A POSIX
/// shell takes both as they are (2026-12-14).
#[test]
fn on_windows_a_comma_or_an_equals_sign_is_quoted_too() {
    assert_eq!(
        shell_word(r"C:\Tools\a,b=c\craft3d-cli.exe", true),
        r#""C:\Tools\a,b=c\craft3d-cli.exe""#
    );
    assert_eq!(shell_word(r"C:\a,b\t", true), r#""C:\a,b\t""#);
    assert_eq!(shell_word(r"C:\a=b\t", true), r#""C:\a=b\t""#);
    assert_eq!(shell_word("/opt/a,b=c/cli", false), "/opt/a,b=c/cli");
    let root = root("print-comma");
    let before = snapshot(&root);
    let windows = places_for_print(&root, Platform::Windows);
    make_folder(&windows, Client::ClaudeCode);
    let after_folder = snapshot(&root);
    assert_ne!(before, after_folder);
    let command = ServerCommand::bridge(r"C:\Tools\a,b=c\craft3d-cli.exe".to_string(), Vec::new());
    let Outcome::PrintOnly { run, .. } =
        plan(&windows, &command, &[Client::ClaudeCode], Mode::Connect)
            .remove(0)
            .outcome
    else {
        panic!();
    };
    assert_eq!(
        run.as_deref(),
        Some(
            r#"claude mcp add --scope user 3dcraft -- "C:\Tools\a,b=c\craft3d-cli.exe" mcp --bridge"#
        )
    );
    assert_eq!(snapshot(&root), after_folder);
}

#[test]
fn notes_go_with_claude_desktop_on_windows_and_with_vs_code() {
    let root = root("notes");
    let note = |platform, client| one(&places(&root, platform), client, Mode::Connect).note;
    assert!(note(Platform::Windows, Client::ClaudeDesktop).is_some_and(|n| n.contains("MSIX")));
    assert_eq!(note(Platform::Linux, Client::ClaudeDesktop), None);
    assert_eq!(note(Platform::MacOs, Client::ClaudeDesktop), None);
    assert_eq!(note(Platform::Linux, Client::Cursor), None);
    assert!(note(Platform::MacOs, Client::VsCode).is_some_and(|n| n.contains("1.143")));
}

/// On Windows, where Claude Desktop's MSIX package has a copy of its
/// folder, nothing is written: both files are named, with the entry to
/// paste. Without that folder, the documented file as everywhere.
#[test]
fn claude_desktop_on_windows_with_its_packaged_copy_is_told_both_files() {
    let root = root("msix");
    let mut places = places(&root, Platform::Windows);
    let local = root.join("home/AppData/Local");
    places.localappdata = Some(local.clone());
    let documented = make_folder(&places, Client::ClaudeDesktop).join("claude_desktop_config.json");
    fs::write(&documented, b"{}").unwrap();
    // Packages, but none of Claude's, or Claude's without the copy.
    fs::create_dir_all(local.join("Packages/Other_abc/LocalCache/Roaming/Claude")).unwrap();
    fs::create_dir_all(local.join("Packages/Claude_pzs8sxrjxfjjc/LocalCache")).unwrap();
    let planned = one(&places, Client::ClaudeDesktop, Mode::Connect);
    assert_eq!(planned.outcome, Outcome::Connect { new_file: false });
    assert!(planned.note.is_some_and(|n| n.contains("MSIX")));
    // The copy.
    let copy = local.join("Packages/Claude_pzs8sxrjxfjjc/LocalCache/Roaming/Claude");
    fs::create_dir_all(&copy).unwrap();
    let before = snapshot(&root);
    let (planned, applied) = run(&places, Client::ClaudeDesktop, Mode::Connect);
    assert_eq!(
        planned.outcome,
        Outcome::PackagedCopy {
            documented: documented.clone(),
            packaged: copy.join("claude_desktop_config.json"),
            paste: PLAIN_PASTE.to_string(),
        }
    );
    assert_eq!(planned.note, None);
    assert!(!planned.outcome.handled(false));
    assert_eq!(applied.outcome, planned.outcome);
    assert_eq!(snapshot(&root), before);
    // Also where the documented folder does not exist (the package's app
    // writes to its own copy).
    fs::remove_file(&documented).unwrap();
    fs::remove_dir(documented.parent().unwrap()).unwrap();
    assert!(matches!(
        one(&places, Client::ClaudeDesktop, Mode::Connect).outcome,
        Outcome::PackagedCopy { .. }
    ));
    // Not on Linux or macOS, whatever LOCALAPPDATA holds.
    let mut linux = linux(&root);
    linux.localappdata = Some(local);
    assert!(paths::claude_package_file(&linux).is_none());
}

/// `$APPIMAGE` is ours only when this program runs from beneath the mount
/// `$APPDIR` names: the runtime hands both to every program started from
/// an AppImage, so a terminal opened inside another AppImage has them.
#[test]
fn an_appimage_is_ours_only_when_we_run_from_its_mount() {
    let root = root("appimage");
    let appimage = root.join("3DCraft-x86_64.AppImage");
    fs::write(&appimage, b"").unwrap();
    let mount = root.join(".mount_3DCraft");
    let exe = mount.join("usr").join("bin").join("craft3d-cli");
    fs::create_dir_all(exe.parent().unwrap()).unwrap();
    fs::write(&exe, b"").unwrap();
    let other = root.join(".mount_Cursor");
    fs::create_dir_all(&other).unwrap();
    fs::write(other.join("AppRun"), b"").unwrap();
    let elsewhere = root.join("bin").join("craft3d-cli");
    fs::create_dir_all(elsewhere.parent().unwrap()).unwrap();
    fs::write(&elsewhere, b"").unwrap();
    let a = Some(appimage.as_path());
    // A folder without the AppRun every AppImage has at its top is no
    // AppImage's mount, though the program lies beneath it (the test's
    // own folder); nor is the root of the file system (R2-1).
    assert_eq!(
        own_appimage(a, Some(mount.as_path()), Some(exe.as_path())),
        None
    );
    assert_eq!(
        own_appimage(a, Some(root.as_path()), Some(exe.as_path())),
        None
    );
    assert_eq!(
        own_appimage(a, Some(Path::new("/")), Some(exe.as_path())),
        None
    );
    fs::write(mount.join("AppRun"), b"").unwrap();
    // Our own: the program beneath the mount.
    assert_eq!(
        own_appimage(a, Some(mount.as_path()), Some(exe.as_path())),
        Some(appimage.clone())
    );
    // Borrowed: another program's mount, or ours run from elsewhere.
    assert_eq!(
        own_appimage(a, Some(other.as_path()), Some(exe.as_path())),
        None
    );
    assert_eq!(
        own_appimage(a, Some(mount.as_path()), Some(elsewhere.as_path())),
        None
    );
    // None, no mount named, a mount or an AppImage that is not there.
    assert_eq!(
        own_appimage(None, Some(mount.as_path()), Some(exe.as_path())),
        None
    );
    assert_eq!(own_appimage(a, None, Some(exe.as_path())), None);
    assert_eq!(
        own_appimage(a, Some(root.join("gone").as_path()), Some(exe.as_path())),
        None
    );
    assert_eq!(
        own_appimage(
            Some(root.join("gone.AppImage").as_path()),
            Some(mount.as_path()),
            Some(exe.as_path())
        ),
        None
    );
    assert_eq!(own_appimage(a, Some(mount.as_path()), None), None);
    // Relative paths are not believed.
    assert_eq!(
        own_appimage(
            Some(Path::new("3DCraft.AppImage")),
            Some(mount.as_path()),
            Some(exe.as_path())
        ),
        None
    );
    assert_eq!(
        own_appimage(a, Some(Path::new(".mount_3DCraft")), Some(exe.as_path())),
        None
    );
}

/// What a person set in our entry's other fields stays: only `command`
/// and `args` say which server it is, and only they are compared and
/// replaced (the reviewer's inputs, 2026-12-09).
#[test]
fn fields_a_person_set_in_our_entry_stay() {
    let root = root("person-fields");
    let places = linux(&root);
    let cases: &[(Client, String)] = &[
        (
            Client::Zed,
            format!(
                "{{\"context_servers\": {{\"3dcraft\": {{\"command\": \"{CLI}\", \"args\": [\"mcp\", \"--bridge\"], \"env\": {{\"RUST_LOG\": \"debug\"}}}}}}}}"
            ),
        ),
        (
            Client::VsCode,
            format!(
                "{{\"mcpServers\": {{\"3dcraft\": {{\"type\": \"local\", \"command\": \"{CLI}\", \"args\": [\"mcp\", \"--bridge\"], \"tools\": [\"view_render\"]}}}}}}"
            ),
        ),
        (
            Client::Cursor,
            format!(
                "{{\"mcpServers\": {{\"3dcraft\": {{\"type\": \"sse\", \"command\": \"{CLI}\", \"args\": [\"mcp\", \"--bridge\"]}}}}}}"
            ),
        ),
    ];
    for (client, text) in cases {
        let file = write_config(&places, *client, text.as_bytes());
        assert_eq!(
            one(&places, *client, Mode::Connect).outcome,
            Outcome::AlreadyConnected,
            "{text}"
        );
        // Another command: only `command` changes; the person's fields
        // keep their bytes.
        let old = text.replace(CLI, "/old/craft3d-cli");
        fs::write(&file, &old).unwrap();
        let _ = fs::remove_file(format!("{}.before-3dcraft", file.display()));
        let (planned, _) = run(&places, *client, Mode::Connect);
        assert_eq!(
            planned.outcome,
            Outcome::Update {
                previous: "/old/craft3d-cli mcp --bridge".to_string()
            }
        );
        assert_eq!(fs::read_to_string(&file).unwrap(), *text);
    }
    // An `args` written another way but equal is not rewritten.
    let text = format!(
        "{{\"mcpServers\":{{\"3dcraft\":{{\"command\":\"{CLI}\",\"args\":[ \"mcp\" ,\"--bridge\" ]}}}}}}"
    );
    write_config(&places, Client::Gemini, text.as_bytes());
    assert_eq!(
        one(&places, Client::Gemini, Mode::Connect).outcome,
        Outcome::AlreadyConnected
    );
}

#[test]
fn the_commands_written_are_the_bridge_or_the_headless_server() {
    assert_eq!(
        ServerCommand::bridge("/a/AppImage".to_string(), vec!["cli".to_string()]),
        ServerCommand {
            program: "/a/AppImage".to_string(),
            args: vec!["cli".into(), "mcp".into(), "--bridge".into()],
        }
    );
    assert_eq!(
        ServerCommand::headless(CLI.to_string(), Vec::new(), "/w".to_string()).args,
        vec![
            "mcp",
            "--automation-read-root",
            "/w",
            "--automation-write-root",
            "/w"
        ]
    );
}

#[test]
fn which_outcomes_leave_the_person_something_to_do() {
    let path = PathBuf::from("/x");
    let cases = [
        (
            Outcome::NotFound {
                looked: path.clone(),
            },
            true,
            false,
        ),
        (Outcome::NoPlace { why: String::new() }, true, false),
        (
            Outcome::NoFolder {
                found: path.clone(),
                folder: path.clone(),
                file_text: String::new(),
            },
            true,
            false,
        ),
        (
            Outcome::PackagedCopy {
                documented: path.clone(),
                packaged: path,
                paste: String::new(),
            },
            false,
            false,
        ),
        (Outcome::Connect { new_file: true }, true, true),
        (
            Outcome::Update {
                previous: String::new(),
            },
            true,
            true,
        ),
        (Outcome::AlreadyConnected, true, true),
        (Outcome::Remove, true, true),
        (Outcome::NotConnected, true, true),
        (
            Outcome::Refused {
                why: String::new(),
                paste: None,
            },
            false,
            false,
        ),
        (Outcome::Failed { why: String::new() }, false, false),
        (
            Outcome::PrintOnly {
                say: String::new(),
                run: None,
            },
            true,
            true,
        ),
    ];
    for (outcome, unnamed, named) in cases {
        assert_eq!(outcome.handled(false), unnamed, "{outcome:?}");
        assert_eq!(outcome.handled(true), named, "{outcome:?}");
    }
    assert!(Outcome::Remove.changes() && !Outcome::AlreadyConnected.changes());
}

#[test]
fn clients_are_named_and_planned_once() {
    for client in Client::ALL {
        assert_eq!(Client::from_name(client.name()), Some(client));
    }
    assert_eq!(Client::from_name("Cursor"), None);
    // The words the tools' documentation uses now.
    assert_eq!(Client::from_name("grok-build"), Some(Client::Cursor));
    assert_eq!(Client::from_name("copilot"), Some(Client::VsCode));
    assert_eq!(Client::from_name("devin"), Some(Client::Devin));
    assert_eq!(Client::from_name("windsurf"), Some(Client::Devin));
    let root = root("once");
    let planned = plan(
        &linux(&root),
        &bridge(),
        &[Client::Zed, Client::Cursor, Client::Zed],
        Mode::Connect,
    );
    let clients: Vec<_> = planned.iter().map(|p| p.client).collect();
    assert_eq!(clients, vec![Client::Zed, Client::Cursor]);
}

/// A home whose name is not UTF-8 is a path like any other; a key that is
/// written with an escape is the same key. (Linux: macOS's file system
/// takes UTF-8 names only.)
#[cfg(target_os = "linux")]
#[test]
fn odd_names_are_handled() {
    use std::os::unix::ffi::OsStrExt;
    let root = root("odd-names");
    let home = root.join(std::ffi::OsStr::from_bytes(b"home-\xff"));
    let places = Places::new(Platform::Linux, Some(home.clone()), None);
    fs::create_dir_all(home.join(".cursor")).unwrap();
    let (planned, applied) = run(&places, Client::Cursor, Mode::Connect);
    assert_eq!(applied.outcome, Outcome::Connect { new_file: true });
    assert!(planned.file.unwrap().starts_with(&home));

    let places = linux(&root);
    let file = write_config(
        &places,
        Client::Gemini,
        b"{\"mcp\\u0053ervers\": {\"a\": {\"command\": \"x\"}}}",
    );
    run(&places, Client::Gemini, Mode::Connect);
    let value: serde_json::Value = serde_json::from_slice(&fs::read(&file).unwrap()).unwrap();
    assert_eq!(value.as_object().unwrap().len(), 1);
    assert_eq!(value["mcpServers"]["3dcraft"]["command"], CLI);
}

#[test]
fn the_entry_to_paste_and_the_new_file_parse() {
    let entry = Entry {
        fields: vec![
            ("command", Field::Text("C:\\a \"b\"".to_string())),
            ("args", Field::Texts(vec![])),
            ("env", Field::Empty),
        ],
    };
    let paste = json::paste("3dcraft", &entry).unwrap();
    assert_eq!(
        paste,
        entry_text("  \"command\": \"C:\\\\a \\\"b\\\"\",\n  \"args\": [],\n  \"env\": {}")
    );
    let value: serde_json::Value = serde_json::from_str(&format!("{{{paste}}}")).unwrap();
    assert_eq!(value["3dcraft"]["command"], "C:\\a \"b\"");
    let fresh = json::fresh("servers", "3dcraft", &entry).unwrap();
    let value: serde_json::Value = serde_json::from_slice(&fresh).unwrap();
    assert_eq!(value["servers"]["3dcraft"]["env"], serde_json::json!({}));
}

#[test]
fn what_files_hold_is_shown_without_control_characters() {
    assert_eq!(printable("a\u{1b}[31m\nb é"), "a\\u{1b}[31m\\nb é");
    let value = serde_json::json!({"command": "/x\u{7}", "args": ["mcp", 1]});
    assert_eq!(previous(&value), "/x\\u{7} mcp 1");
    let long = serde_json::json!({"command": "a".repeat(400)});
    assert_eq!(previous(&long).chars().count(), 301);
}

#[test]
fn place_holds_the_folder_of_the_file() {
    let root = root("place");
    let place = paths::place(Client::Zed, &places(&root, Platform::Windows)).unwrap();
    assert_eq!(
        place,
        Place {
            dir: root.join("home/AppData/Roaming/Zed"),
            file: Some(root.join("home/AppData/Roaming/Zed/settings.json")),
            tool_dir: None,
        }
    );
}
