//! Random and crafted files through the splice, seeded: the reviewer's
//! probe of 2026-12-09 (branch check/review-mcp-setup, `review_probe.rs`),
//! taken in with the rules of round two: every other byte kept, setup
//! then remove gives the original back wherever the servers object was
//! there before (else the object stays, empty), setup twice is already
//! connected, the value is the original with only our entry set, no
//! removal refused, no panic. Pure: no file is read or written.

use super::json::{self, Doc, Entry, Field};
use super::*;
use serde_json::{Value, json};

const CLI: &str = "/opt/3dcraft/craft3d-cli";

fn texts(words: &[&str]) -> Vec<String> {
    words.iter().map(|word| (*word).to_string()).collect()
}

fn plain_entry() -> Entry {
    Entry {
        fields: vec![
            ("command", Field::Text(CLI.to_string())),
            ("args", Field::Texts(texts(&["mcp", "--bridge"]))),
        ],
    }
}

fn zed_entry() -> Entry {
    let mut entry = plain_entry();
    entry.fields.push(("env", Field::Empty));
    entry
}

/// The entry's value, built here and not by the code under test.
fn entry_value(entry: &Entry) -> Value {
    let mut map = serde_json::Map::new();
    for (key, field) in &entry.fields {
        let value = match field {
            Field::Text(text) => Value::String(text.clone()),
            Field::Texts(list) => Value::Array(list.iter().cloned().map(Value::String).collect()),
            Field::Empty => json!({}),
        };
        map.insert((*key).to_string(), value);
    }
    Value::Object(map)
}

fn show(bytes: &[u8]) -> String {
    format!("{:?}", String::from_utf8_lossy(bytes))
}

/// The value of a file, its comments blanked (the blanking itself is
/// checked against the generator's on every random case).
fn parsed(bytes: &[u8], comments: bool) -> Value {
    let blanked = json::blank(bytes, comments).unwrap_or_else(|e| panic!("{e}: {}", show(bytes)));
    serde_json::from_slice(&blanked).unwrap_or_else(|e| panic!("{e}: {}", show(bytes)))
}

/// The lengths of the common prefix and suffix of `a` and `b`.
fn common(a: &[u8], b: &[u8]) -> (usize, usize) {
    let p = a.iter().zip(b).take_while(|(x, y)| x == y).count();
    let most = a.len().min(b.len()) - p;
    let s = a
        .iter()
        .rev()
        .zip(b.iter().rev())
        .take(most)
        .take_while(|(x, y)| x == y)
        .count();
    (p, s)
}

/// True when `after` keeps every byte of `before`: what differs between
/// them in `before` is whitespace (inside an empty object), or lies whole
/// in what differs in `after` (a comma before a comment, the entry after
/// it: two insertions around kept bytes).
fn only_inserted(before: &[u8], after: &[u8]) -> bool {
    let (p, s) = common(before, after);
    let removed = &before[p..before.len() - s];
    let added = &after[p..after.len() - s];
    removed.iter().all(|b| b" \t\r\n".contains(b))
        || added.windows(removed.len()).any(|window| window == removed)
}

/// The value after setting our entry, by the rules of round two: in an
/// object that is there, `command` and `args` set, other fields only
/// where missing; anything else replaced whole.
fn expected_after_set(value: &Value, servers: &str, entry: &Entry) -> Value {
    let mut expected = value.clone();
    let root = expected.as_object_mut().unwrap();
    let object = root.entry(servers.to_string()).or_insert_with(|| json!({}));
    let ours = entry_value(entry);
    let is_object = object.get(SERVER_NAME).is_some_and(Value::is_object);
    if is_object {
        let map = object[SERVER_NAME].as_object_mut().unwrap();
        for (key, field) in ours.as_object().unwrap() {
            if key == "command" || key == "args" || !map.contains_key(key) {
                map.insert(key.clone(), field.clone());
            }
        }
    } else {
        object[SERVER_NAME] = ours;
    }
    expected
}

/// The value after removing our entry: the servers object stays.
fn expected_after_remove(value: &Value, servers: &str) -> Value {
    let mut expected = value.clone();
    let root = expected.as_object_mut().unwrap();
    let object = root.entry(servers.to_string()).or_insert_with(|| json!({}));
    object.as_object_mut().unwrap().remove(SERVER_NAME);
    expected
}

// ------------------------------------------------------------ generator

struct Rng(u64);

impl Rng {
    fn new(seed: u64) -> Self {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    fn next(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() % (n as u64)) as usize
    }
    fn chance(&mut self, percent: u64) -> bool {
        self.next() % 100 < percent
    }
    fn pick<'a, T>(&mut self, items: &'a [T]) -> &'a T {
        &items[self.below(items.len())]
    }
}

#[derive(Clone, Copy)]
enum Layout {
    Pretty {
        unit: &'static str,
        nl: &'static str,
    },
    Compact {
        spaced: bool,
    },
    Chaotic,
}

#[derive(Clone, Copy)]
enum Gap {
    Member(usize),
    Close(usize),
    Colon,
    Tight,
}

/// Keys as written and as read.
const KEYS: &[(&str, &str)] = &[
    ("a", "a"),
    ("b", "b"),
    ("theme", "theme"),
    ("3dcraft", "3dcraft"),
    ("3dcraft-old", "3dcraft-old"),
    ("my3dcraft", "my3dcraft"),
    ("3dcraf", "3dcraf"),
    ("3DCRAFT", "3DCRAFT"),
    ("x\\u0020y", "x y"),
    ("κλειδί", "κλειδί"),
    ("{", "{"),
    ("\\\"q\\\"", "\"q\""),
    ("//k", "//k"),
    ("/*k*/", "/*k*/"),
    ("\\ud83d\\ude00", "😀"),
    ("", ""),
    ("mcpServers2", "mcpServers2"),
    ("context", "context"),
];

const SERVER_KEYS: &[(&str, &str)] = &[
    ("other", "other"),
    ("3dcraft-old", "3dcraft-old"),
    ("my3dcraft", "my3dcraft"),
    ("3dcraf", "3dcraf"),
    ("\\u0033dcraf", "3dcraf"),
    ("3DCRAFT", "3DCRAFT"),
    ("x", "x"),
    ("", ""),
    ("3dcraft ", "3dcraft "),
    ("3dcraft\\u0000", "3dcraft\u{0}"),
];

const PIECES: &[&str] = &[
    "a",
    "Zed",
    " ",
    "{",
    "}",
    "[",
    "]",
    ",",
    ":",
    "\\\"",
    "\\\\",
    "//",
    "/*",
    "*/",
    "\\u0041",
    "\\ud83d\\ude00",
    "é",
    "日本",
    "\\n",
    "\\t",
    "\\/",
    "3dcraft",
    "\\u0033dcraft",
    "mcpServers",
    "\\\\\\\"",
    "'",
    "\u{7f}",
];

const NUMBERS: &[&str] = &[
    "0",
    "-0",
    "1",
    "-17",
    "3.25",
    "-0.5e-3",
    "1E+2",
    "6.02e23",
    "123456789012345678901234567890",
    "1e300",
];

const COMMENTS: &[&str] = &[
    "// c",
    "// {\"x\": 1}",
    "//",
    "// /* not a block */",
    "// é 日本 \\ \"",
    "// trailing, comma,",
    "////",
];

struct Case {
    text: Vec<u8>,
    plain: Vec<u8>,
    /// Where a member appended to the servers object goes, and whether
    /// the object had members.
    servers_at: Option<(usize, bool)>,
    servers_commented: bool,
    /// The servers object is empty with whitespace (or a comment) inside.
    servers_empty_ws: bool,
}

struct Gen {
    rng: Rng,
    text: Vec<u8>,
    plain: Vec<u8>,
    comments: bool,
    layout: Layout,
    comment_count: usize,
    servers_raw: &'static str,
    servers_at: Option<(usize, bool)>,
    servers_commented: bool,
    servers_empty_ws: bool,
}

impl Gen {
    fn both(&mut self, s: &str) {
        self.text.extend_from_slice(s.as_bytes());
        self.plain.extend_from_slice(s.as_bytes());
    }

    fn comment(&mut self) {
        let body = *self.rng.pick(COMMENTS);
        self.text.extend_from_slice(body.as_bytes());
        self.plain.extend(std::iter::repeat_n(b' ', body.len()));
        self.comment_count += 1;
    }

    fn nl(&self) -> &'static str {
        match self.layout {
            Layout::Pretty { nl, .. } => nl,
            _ => "\n",
        }
    }

    fn indent(&self, level: usize) -> String {
        match self.layout {
            Layout::Pretty { unit, .. } => unit.repeat(level),
            _ => String::new(),
        }
    }

    fn gap(&mut self, kind: Gap) {
        let layout = self.layout;
        match layout {
            Layout::Pretty { .. } => match kind {
                Gap::Member(level) | Gap::Close(level) => {
                    let nl = self.nl();
                    let indent = self.indent(level);
                    self.both(nl);
                    self.both(&indent);
                }
                Gap::Colon => self.both(" "),
                Gap::Tight => {}
            },
            Layout::Compact { spaced } => {
                if spaced && matches!(kind, Gap::Colon) {
                    self.both(" ");
                }
            }
            Layout::Chaotic => {
                let pool = ["", "", " ", "\t", "\n", "\r\n", "  \n\t ", "\n\n"];
                let white = *self.rng.pick(&pool);
                self.both(white);
            }
        }
        if self.comments && self.rng.chance(12) {
            if self.rng.chance(50) {
                self.both(" ");
            }
            self.comment();
            let nl = self.nl();
            self.both(nl);
            let level = match kind {
                Gap::Member(level) | Gap::Close(level) => level,
                Gap::Colon | Gap::Tight => 1,
            };
            let indent = self.indent(level);
            self.both(&indent);
        }
    }

    fn after_comma(&mut self) {
        if matches!(self.layout, Layout::Compact { spaced: true }) {
            self.both(" ");
        }
    }

    fn key(&mut self, raw: &str) {
        self.both("\"");
        self.both(raw);
        self.both("\"");
    }

    fn string(&mut self) {
        self.both("\"");
        let n = self.rng.below(5);
        for _ in 0..n {
            let piece = *self.rng.pick(PIECES);
            self.both(piece);
        }
        self.both("\"");
    }

    fn empty_inside(&mut self) {
        let pool = ["", "", " ", "\n", "\n  "];
        let white = *self.rng.pick(&pool);
        self.both(white);
        if self.comments && self.rng.chance(25) {
            self.comment();
            let nl = self.nl();
            self.both(nl);
        }
    }

    fn value(&mut self, level: usize) {
        let top = if level >= 4 { 6 } else { 8 };
        match self.rng.below(top) {
            0 | 1 => self.string(),
            2 => {
                let number = *self.rng.pick(NUMBERS);
                self.both(number);
            }
            3 => self.both("true"),
            4 => self.both("false"),
            5 => self.both("null"),
            6 => self.array(level),
            _ => self.object(level),
        }
    }

    fn array(&mut self, level: usize) {
        self.both("[");
        let count = self.rng.below(4);
        for i in 0..count {
            if i > 0 {
                self.both(",");
                self.after_comma();
            }
            self.gap(Gap::Tight);
            self.value(level + 1);
            self.gap(Gap::Tight);
        }
        self.both("]");
    }

    /// Up to three members drawn from `pool`; how many were written. In
    /// the servers object (`servers`) the end of each value is kept.
    fn members(
        &mut self,
        level: usize,
        pool: &'static [(&'static str, &'static str)],
        servers: bool,
    ) -> usize {
        let count = self.rng.below(4);
        let mut used: Vec<&str> = Vec::new();
        let mut members = 0;
        for _ in 0..count {
            let (raw, decoded) = *self.rng.pick(pool);
            if used.contains(&decoded) {
                continue;
            }
            if members > 0 {
                self.both(",");
                self.after_comma();
            }
            self.gap(Gap::Member(level + 1));
            used.push(decoded);
            self.key(raw);
            self.gap(Gap::Tight);
            self.both(":");
            self.gap(Gap::Colon);
            self.value(level + 1);
            members += 1;
            if servers {
                self.servers_at = Some((self.text.len(), true));
            }
            self.gap(Gap::Tight);
        }
        members
    }

    fn object(&mut self, level: usize) {
        self.both("{");
        let members = self.members(level, KEYS, false);
        if members > 0 {
            self.gap(Gap::Close(level));
        } else {
            self.empty_inside();
        }
        self.both("}");
    }

    fn servers_object(&mut self, level: usize) {
        self.both("{");
        self.servers_at = Some((self.text.len(), false));
        let before = self.comment_count;
        let members = self.members(level, SERVER_KEYS, true);
        if members > 0 {
            self.gap(Gap::Close(level));
        } else {
            let start = self.text.len();
            self.empty_inside();
            self.servers_empty_ws = self.text.len() > start;
        }
        self.servers_commented = self.comment_count > before;
        self.both("}");
    }

    fn root(mut self) -> Case {
        if self.rng.chance(10) {
            self.text.extend_from_slice(b"\xEF\xBB\xBF");
            self.plain.extend_from_slice(b"   ");
        }
        if self.comments && self.rng.chance(30) {
            self.comment();
            let nl = self.nl();
            self.both(nl);
        }
        if matches!(self.layout, Layout::Chaotic) && self.rng.chance(30) {
            self.both(" \n");
        }
        self.both("{");
        let others = self.rng.below(4);
        let servers_slot = if self.rng.chance(70) {
            Some(self.rng.below(others + 1))
        } else {
            None
        };
        let slots = others + usize::from(servers_slot.is_some());
        let mut used: Vec<&str> = Vec::new();
        let mut members = 0;
        for slot in 0..slots {
            let servers = servers_slot == Some(slot);
            let raw = if servers {
                self.servers_raw
            } else {
                let (raw, decoded) = *self.rng.pick(KEYS);
                if used.contains(&decoded) {
                    continue;
                }
                used.push(decoded);
                raw
            };
            if members > 0 {
                self.both(",");
                self.after_comma();
            }
            self.gap(Gap::Member(1));
            self.key(raw);
            self.gap(Gap::Tight);
            self.both(":");
            self.gap(Gap::Colon);
            if servers {
                self.servers_object(1);
            } else {
                self.value(1);
            }
            self.gap(Gap::Tight);
            members += 1;
        }
        if members > 0 {
            self.gap(Gap::Close(0));
        } else {
            self.empty_inside();
        }
        self.both("}");
        if self.comments && self.rng.chance(20) {
            let nl = self.nl();
            self.both(nl);
            self.comment();
            if self.rng.chance(50) {
                self.both(nl);
            }
        } else if self.rng.chance(70) {
            let nl = self.nl();
            self.both(nl);
        }
        Case {
            text: self.text,
            plain: self.plain,
            servers_at: self.servers_at,
            servers_commented: self.servers_commented,
            servers_empty_ws: self.servers_empty_ws,
        }
    }
}

fn generate(seed: u64, comments: bool) -> Case {
    let mut rng = Rng::new(seed);
    let layout = match rng.below(5) {
        0 => Layout::Pretty {
            unit: "  ",
            nl: "\n",
        },
        1 => Layout::Pretty {
            unit: "    ",
            nl: "\r\n",
        },
        2 => Layout::Pretty {
            unit: "\t",
            nl: "\n",
        },
        3 => Layout::Compact {
            spaced: rng.chance(50),
        },
        _ => Layout::Chaotic,
    };
    let servers_raw = match (comments, rng.chance(20)) {
        (false, false) => "mcpServers",
        (false, true) => "mcp\\u0053ervers",
        (true, false) => "context_servers",
        (true, true) => "context\\u005fservers",
    };
    let generator = Gen {
        rng,
        text: Vec::new(),
        plain: Vec::new(),
        comments,
        layout,
        comment_count: 0,
        servers_raw,
        servers_at: None,
        servers_commented: false,
        servers_empty_ws: false,
    };
    generator.root()
}

#[derive(Default, Debug)]
struct Counts {
    absent: usize,
    absent_exact_round_trip: usize,
    absent_servers_added: usize,
    absent_whitespace_dropped: usize,
    present: usize,
    present_already: usize,
    present_updated: usize,
    mutated: usize,
    mutated_refused: usize,
    mutated_set: usize,
    mutated_set_refused: usize,
    mutated_removed: usize,
    with_comments: usize,
}

/// On a file without our entry: blanking, set, value, kept bytes, twice,
/// and the round trip.
fn check_absent(case: &Case, comments: bool, servers: &str, entry: &Entry, counts: &mut Counts) {
    let text = &case.text;
    counts.absent += 1;
    if text != &case.plain {
        counts.with_comments += 1;
    }
    assert_eq!(
        json::blank(text, comments).unwrap(),
        case.plain,
        "blanking {}",
        show(text)
    );
    let value: Value = serde_json::from_slice(&case.plain)
        .unwrap_or_else(|e| panic!("generator: {e}: {}", show(&case.plain)));
    let doc = Doc::parse(text.clone(), comments, servers)
        .unwrap_or_else(|e| panic!("{e}: {}", show(text)));
    assert!(doc.existing(SERVER_NAME).is_none(), "{}", show(text));
    let after = doc
        .set(SERVER_NAME, entry)
        .unwrap_or_else(|e| panic!("{e}: {}", show(text)));
    assert_eq!(
        parsed(&after, comments),
        expected_after_set(&value, servers, entry),
        "{} -> {}",
        show(text),
        show(&after)
    );
    assert!(
        only_inserted(text, &after),
        "bytes lost: {} -> {}",
        show(text),
        show(&after)
    );
    let again = Doc::parse(after.clone(), comments, servers).unwrap();
    assert!(json::matches(again.existing(SERVER_NAME).unwrap(), entry));
    // Removing is never refused.
    let back = again
        .remove(SERVER_NAME)
        .unwrap_or_else(|why| panic!("remove refused: {why}: {}", show(&after)));
    assert_eq!(
        parsed(&back, comments),
        expected_after_remove(&value, servers),
        "{}",
        show(&back)
    );
    assert!(
        only_inserted(text, &back),
        "{} -> {}",
        show(text),
        show(&back)
    );
    match case.servers_at {
        // The servers object was there: every byte comes back, but the
        // whitespace inside it when it was empty.
        Some(_) if case.servers_empty_ws && !case.servers_commented => {
            counts.absent_whitespace_dropped += 1;
        }
        Some(_) => {
            assert_eq!(
                back,
                *text,
                "round trip {} -> {} -> {}",
                show(text),
                show(&after),
                show(&back)
            );
            counts.absent_exact_round_trip += 1;
        }
        // It was not: it stays, empty (checked by value and kept bytes).
        None => counts.absent_servers_added += 1,
    }
}

/// On a file whose servers hold our entry in some form.
fn check_present(
    case: &Case,
    comments: bool,
    servers: &str,
    entry: &Entry,
    seed: u64,
    counts: &mut Counts,
) {
    let Some((at, had_members)) = case.servers_at else {
        return;
    };
    counts.present += 1;
    let mut rng = Rng::new(seed ^ 0x5151_5151);
    let key = *rng.pick(&["\"3dcraft\"", "\"\\u0033dcraft\"", "\"3d\\u0063raft\""]);
    let ours = entry_value(entry);
    let fields: Vec<String> = ours
        .as_object()
        .unwrap()
        .iter()
        .map(|(k, v)| format!("{}: {}", serde_json::to_string(k).unwrap(), v))
        .collect();
    let fields = fields.join(", ");
    let variant = rng.below(9);
    let value_text = match variant {
        0 => "\"x\"".to_string(),
        1 => "null".to_string(),
        2 => "[1, 2]".to_string(),
        3 => "42".to_string(),
        4 => "{\"command\": \"other\", \"args\": [\"a\"]}".to_string(),
        5 => format!("{{{fields}}}"),
        6 => format!("{{{fields}, \"enabled\": true}}"),
        7 => "{}".to_string(),
        _ => "{\"disabled\": false}".to_string(),
    };
    let member = format!("{key}: {value_text}");
    let insertion = if had_members {
        format!(", {member}")
    } else {
        member.clone()
    };
    let start = at + insertion.len() - member.len();
    let end = start + member.len();
    let mut text = case.text.clone();
    text.splice(at..at, insertion.bytes());
    let mut plain = case.plain.clone();
    plain.splice(at..at, insertion.bytes());
    let value: Value = serde_json::from_slice(&plain)
        .unwrap_or_else(|e| panic!("generator: {e}: {}", show(&plain)));
    let doc = Doc::parse(text.clone(), comments, servers)
        .unwrap_or_else(|e| panic!("{e}: {}", show(&text)));
    let existing = doc.existing(SERVER_NAME).unwrap().clone();
    let exact = matches!(variant, 5 | 6);
    assert_eq!(json::matches(&existing, entry), exact, "{}", show(&text));
    if exact {
        counts.present_already += 1;
    } else {
        let after = doc
            .set(SERVER_NAME, entry)
            .unwrap_or_else(|e| panic!("{e}: {}", show(&text)));
        assert_eq!(
            &after[..start],
            &text[..start],
            "before ours: {} -> {}",
            show(&text),
            show(&after)
        );
        assert!(
            after.ends_with(&text[end..]),
            "after ours: {} -> {}",
            show(&text),
            show(&after)
        );
        assert_eq!(
            parsed(&after, comments),
            expected_after_set(&value, servers, entry),
            "{} -> {}",
            show(&text),
            show(&after)
        );
        let again = Doc::parse(after.clone(), comments, servers).unwrap();
        assert!(json::matches(again.existing(SERVER_NAME).unwrap(), entry));
        counts.present_updated += 1;
    }
    let back = doc
        .remove(SERVER_NAME)
        .unwrap_or_else(|why| panic!("remove refused: {why}: {}", show(&text)));
    if had_members || case.servers_commented || !case.servers_empty_ws {
        assert_eq!(back, case.text, "remove {} -> {}", show(&text), show(&back));
    } else {
        assert_eq!(
            parsed(&back, comments),
            parsed(&case.text, comments),
            "{}",
            show(&back)
        );
    }
}

/// On damaged files: no panic; what is written is right.
fn check_mutated(
    case: &Case,
    comments: bool,
    servers: &str,
    entry: &Entry,
    seed: u64,
    counts: &mut Counts,
) {
    let mut rng = Rng::new(seed ^ 0xABCD_EF01);
    let bytes: &[u8] = b"{}[]\",:/*\\ \n\r\t0a\xC3\xA9\xFF";
    for _ in 0..3 {
        let mut text = case.text.clone();
        for _ in 0..1 + rng.below(3) {
            if text.is_empty() {
                break;
            }
            let at = rng.below(text.len() + 1);
            match rng.below(5) {
                0 => {
                    if at < text.len() {
                        text.remove(at);
                    }
                }
                1 => text.insert(at, *rng.pick(bytes)),
                2 => {
                    if at < text.len() {
                        text[at] = *rng.pick(bytes);
                    }
                }
                3 => text.truncate(at),
                _ => {
                    let from = rng.below(text.len());
                    let to = (from + rng.below(8)).min(text.len());
                    let piece = text[from..to].to_vec();
                    text.splice(at..at, piece);
                }
            }
        }
        counts.mutated += 1;
        let Ok(doc) = Doc::parse(text.clone(), comments, servers) else {
            counts.mutated_refused += 1;
            continue;
        };
        let value = parsed(&text, comments);
        match doc.set(SERVER_NAME, entry) {
            Ok(after) => {
                assert_eq!(
                    parsed(&after, comments),
                    expected_after_set(&value, servers, entry),
                    "{} -> {}",
                    show(&text),
                    show(&after)
                );
                counts.mutated_set += 1;
            }
            Err(_) => counts.mutated_set_refused += 1,
        }
        if doc.existing(SERVER_NAME).is_some() {
            let back = doc
                .remove(SERVER_NAME)
                .unwrap_or_else(|why| panic!("remove refused: {why}: {}", show(&text)));
            let again = Doc::parse(back.clone(), comments, servers)
                .unwrap_or_else(|e| panic!("{e}: {} -> {}", show(&text), show(&back)));
            assert!(again.existing(SERVER_NAME).is_none());
            counts.mutated_removed += 1;
        }
    }
}

/// Random files, seeded (the reviewer's generator): every other byte
/// kept, setup then remove gives the original back where the servers
/// object was there, setup twice is already connected, the value is the
/// original with only our entry set, no removal refused, no panic.
#[test]
fn random_files_keep_every_other_byte() {
    const CASES: u64 = 4000;
    for comments in [false, true] {
        let servers = if comments {
            "context_servers"
        } else {
            "mcpServers"
        };
        let entry = if comments { zed_entry() } else { plain_entry() };
        let mut counts = Counts::default();
        for seed in 1..=CASES {
            let case = generate(seed * 2 + u64::from(comments), comments);
            check_absent(&case, comments, servers, &entry, &mut counts);
            check_present(&case, comments, servers, &entry, seed, &mut counts);
            check_mutated(&case, comments, servers, &entry, seed, &mut counts);
        }
        println!("random, comments {comments}: {counts:?}");
        // Every case went one of the ways counted.
        let cases = CASES as usize;
        assert_eq!(counts.absent, cases);
        assert_eq!(
            counts.absent_exact_round_trip
                + counts.absent_servers_added
                + counts.absent_whitespace_dropped,
            counts.absent
        );
        assert_eq!(
            counts.present_already + counts.present_updated,
            counts.present
        );
        assert_eq!(counts.mutated, 3 * cases);
        assert_eq!(
            counts.mutated_refused + counts.mutated_set + counts.mutated_set_refused,
            counts.mutated
        );
        // The generator reaches what it is for.
        assert!(
            counts.absent_exact_round_trip > CASES as usize / 3,
            "{counts:?}"
        );
        assert!(counts.present_updated > CASES as usize / 3, "{counts:?}");
        // Damaged copies of files without our entry: some still parse and
        // connect; one that holds our entry by chance is rare (none with
        // comments in the 4 000), so its count is not held to a bar.
        assert!(counts.mutated_set > 0, "{counts:?}");
        if comments {
            assert!(counts.with_comments > CASES as usize / 4, "{counts:?}");
        }
    }
}

/// Connects, then removes: the bytes after removing.
fn round_trip(text: &str, comments: bool) -> Result<Vec<u8>, String> {
    let servers = if comments {
        "context_servers"
    } else {
        "mcpServers"
    };
    let entry = if comments { zed_entry() } else { plain_entry() };
    let doc = Doc::parse(text.as_bytes().to_vec(), comments, servers)?;
    let after = doc.set(SERVER_NAME, &entry)?;
    assert!(only_inserted(text.as_bytes(), &after), "{text:?}");
    let again = Doc::parse(after, comments, servers)?;
    assert!(json::matches(again.existing(SERVER_NAME).unwrap(), &entry));
    again.remove(SERVER_NAME)
}

/// Layouts and refusals the reviewer tried (2026-12-09).
#[test]
fn crafted_layouts_round_trip_and_bad_files_are_refused() {
    // (file, what removing gives back: "" for the file itself)
    let cases: &[(&str, &str)] = &[
        (
            "{\r\n  \"a\": 1,\r\n  \"mcpServers\": {\r\n    \"x\": {}\r\n  }\r\n}\r\n",
            "",
        ),
        (
            "\u{feff}{\n  \"a\": 1\n}\n",
            "\u{feff}{\n  \"a\": 1,\n  \"mcpServers\": {}\n}\n",
        ),
        (
            "{\n\t\"a\": {\n\t\t\"b\": 1\n\t}\n}",
            "{\n\t\"a\": {\n\t\t\"b\": 1\n\t},\n\t\"mcpServers\": {}\n}",
        ),
        ("{\"a\": 1}", "{\"a\": 1, \"mcpServers\": {}}"),
        ("{\"a\":1,\"mcpServers\":{\"x\":{\"command\":\"y\"}}}", ""),
        ("{}", "{\n  \"mcpServers\": {}\n}"),
        ("{ }", "{\n  \"mcpServers\": {}\n}"),
        ("{\n}", "{\n  \"mcpServers\": {}\n}"),
        ("{\"mcpServers\": {}}", ""),
        (
            "{\n  \"mcpServers\": {\n  }\n}\n",
            "{\n  \"mcpServers\": {}\n}\n",
        ),
        (
            "{\"3dcraft\": 1, \"mcpServers\": {\"3dcraft-old\": {}, \"my3dcraft\": {}}}",
            "",
        ),
        (
            "{\"mcpServers\": {\"x\": {\"3dcraft\": {\"command\": \"q\"}}}}",
            "",
        ),
        (
            "{\"s\": \"{}[],:\\\"\\\\ // /* */ \\u0041 \\ud83d\\ude00 é\", \"mcpServers\": {\"x\": {}}}",
            "",
        ),
    ];
    for (text, back) in cases {
        let back = if back.is_empty() { text } else { back };
        let got = round_trip(text, false).unwrap_or_else(|e| panic!("{text:?}: {e}"));
        assert_eq!(String::from_utf8(got).unwrap(), *back, "{text:?}");
    }
    let refused = [
        "",
        "  \n\t",
        "null",
        "[]",
        "\"x\"",
        "{\"mcpServers\": null}",
        "{\"mcpServers\": []}",
        "{\"a\": 1,}",
        "{\"a\": 1 /* b */}",
        "{\"a\": 1 // b\n}",
        "{\"mcpServers\": {\"3dcraft\": {}, \"3dcraft\": {}}}",
        "{\"mcpServers\": {\"3dcraft\": {}, \"\\u0033dcraft\": {}}}",
        "{\"mcpServers\": {}, \"mcpServers\": {}}",
        "{\"mcpServers\": {\"3dcraft\": {\"command\": \"a\", \"command\": \"b\"}}}",
        "{\"a\": \"\u{0}\"}",
        "{\"a\": 1e400}",
    ];
    for text in refused {
        assert!(
            Doc::parse(text.as_bytes().to_vec(), false, "mcpServers").is_err(),
            "{text:?}"
        );
    }
    assert!(Doc::parse(b"{\"a\": \"\xff\"}".to_vec(), false, "mcpServers").is_err());
    // Our entry in odd forms is replaced whole, and keeps the bytes beside
    // it; removing it leaves the neighbours as they were.
    for value in ["\"x\"", "null", "[1, {\"command\": 2}]", "42", "true", "{}"] {
        let text = format!("{{\"mcpServers\": {{\"a\": 1, \"3dcraft\": {value}, \"b\": 2}}}}");
        let doc = Doc::parse(text.clone().into_bytes(), false, "mcpServers").unwrap();
        let after = String::from_utf8(doc.set(SERVER_NAME, &plain_entry()).unwrap()).unwrap();
        assert!(after.starts_with("{\"mcpServers\": {\"a\": 1, \"3dcraft\": "));
        assert!(after.ends_with(", \"b\": 2}}"));
        let back = Doc::parse(after.into_bytes(), false, "mcpServers")
            .unwrap()
            .remove(SERVER_NAME)
            .unwrap();
        assert_eq!(
            String::from_utf8(back).unwrap(),
            "{\"mcpServers\": {\"a\": 1, \"b\": 2}}"
        );
    }
}

/// Zed: comments in thirteen places; every one kept, the round trip
/// exact where `context_servers` was there.
#[test]
fn zed_comments_everywhere_are_kept() {
    let cases: &[(&str, bool)] = &[
        ("// first line\n{\n  \"theme\": \"x\"\n}\n", false),
        (
            "{\n  \"a\": 1, // after a\n  // between\n  \"b\": 2\n}\n",
            false,
        ),
        ("{\n  \"a\": 1 // after last\n}\n", false),
        ("{\n  \"url\": \"http://x//y\" // c\n}\n", false),
        ("{\n  \"a\": 1\n}\n// end", false),
        ("{\n  \"context_servers\": { // none yet\n  }\n}\n", true),
        (
            "{\n  \"context_servers\": {\n    \"x\": {\"command\": \"y\"} // x\n  }\n}\n",
            true,
        ),
        (
            "{\r\n  \"a\": 1, // after a\r\n  // between\r\n  \"b\": 2 // last\r\n}\r\n",
            false,
        ),
        ("{\"a\":1}// c", false),
        ("{ // c\n}", false),
        ("{\n  \"a\" // k\n  : // v\n  1\n}\n", false),
        ("{\n  \"a\": 1 // c\n  , \"b\": 2\n}\n", false),
        ("// a\n// b\n{\n// c\n}\n// d\n", false),
    ];
    for (text, exact) in cases {
        let back = round_trip(text, true).unwrap_or_else(|e| panic!("{text:?}: {e}"));
        if *exact {
            assert_eq!(String::from_utf8(back.clone()).unwrap(), *text);
        }
        assert!(only_inserted(text.as_bytes(), &back), "{text:?}");
        assert_eq!(
            parsed(&back, true),
            expected_after_remove(&parsed(text.as_bytes(), true), "context_servers")
        );
        // Every comment of the input is still in the output, connected
        // and removed.
        let doc = Doc::parse(text.as_bytes().to_vec(), true, "context_servers").unwrap();
        let after = String::from_utf8(doc.set(SERVER_NAME, &zed_entry()).unwrap()).unwrap();
        let back = String::from_utf8(back).unwrap();
        for line in text.lines() {
            if let Some(at) = line.find("//")
                && !line.contains("http")
            {
                assert!(after.contains(&line[at..]), "{text:?}: {}", &line[at..]);
                assert!(back.contains(&line[at..]), "{text:?}: {}", &line[at..]);
            }
        }
    }
    assert!(Doc::parse(b"/* block */ {}".to_vec(), true, "context_servers").is_err());
    assert!(
        Doc::parse(
            b"{\"a\": 1, /* c */ \"b\": 2}".to_vec(),
            true,
            "context_servers"
        )
        .is_err()
    );
    assert!(Doc::parse(b"{\n  \"a\": 1, // c\n}".to_vec(), true, "context_servers").is_err());
    // A `/*` inside a `//` comment is part of the comment.
    assert!(
        Doc::parse(
            b"{\n  \"a\": 1 // /* x\n}".to_vec(),
            true,
            "context_servers"
        )
        .is_ok()
    );
}
