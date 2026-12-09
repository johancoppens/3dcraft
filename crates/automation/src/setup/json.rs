//! A tool's JSON configuration edited as bytes: our entry is spliced in or
//! out, and every other byte stays as it was.
//!
//! The workspace's `serde_json` keeps no key order (its `Map` is a
//! `BTreeMap`, and turning `preserve_order` on would change every crate's
//! maps), so the file is never re-serialised. Instead the file is checked
//! with `serde_json`, a scanner (iterative: no recursion) finds the byte
//! spans of the members of the root object, of the servers object and of
//! our entry, and the edit is a list of splices. The result is parsed again
//! and must equal the original value with only our entry set or taken out;
//! otherwise nothing is written.
//!
//! A tool whose documentation allows `//` comments (Zed) gets them blanked
//! first: each comment's bytes become spaces of the same length, newlines
//! kept, outside strings only, so the offsets found in the blanked text are
//! the original file's. A splice never deletes a comment byte.

use serde_json::{Map, Value};
use std::collections::BTreeSet;

const BOM: &[u8] = b"\xEF\xBB\xBF";

/// One field of our entry.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(super) enum Field {
    Text(String),
    Texts(Vec<String>),
    /// `{}`.
    Empty,
}

impl Field {
    fn value(&self) -> Value {
        match self {
            Field::Text(text) => Value::String(text.clone()),
            Field::Texts(list) => Value::Array(list.iter().cloned().map(Value::String).collect()),
            Field::Empty => Value::Object(Map::new()),
        }
    }
}

/// Our entry: its fields in the order they are written.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(super) struct Entry {
    pub fields: Vec<(&'static str, Field)>,
}

impl Entry {
    fn value(&self) -> Value {
        Value::Object(
            self.fields
                .iter()
                .map(|(key, field)| ((*key).to_string(), field.value()))
                .collect(),
        )
    }
}

/// The fields that say which server an entry starts: compared, and
/// replaced when they differ. Our other fields (`type`, `tools`, `env`)
/// are written only where they are missing, so what a person set in them
/// stays.
const IDENTITY: [&str; 2] = ["command", "args"];

fn identity(key: &str) -> bool {
    IDENTITY.contains(&key)
}

/// True when the entry that is there is ours and nothing would change: an
/// object whose `command` and `args` are ours and that has every other
/// field we write, whatever its value. Fields a tool added are not looked
/// at.
pub(super) fn matches(existing: &Value, entry: &Entry) -> bool {
    let Some(existing) = existing.as_object() else {
        return false;
    };
    entry.fields.iter().all(|(key, field)| {
        if identity(key) {
            existing.get(*key) == Some(&field.value())
        } else {
            existing.contains_key(*key)
        }
    })
}

/// How text is laid out where it goes in.
#[derive(Clone, Debug)]
enum Style {
    /// One member per line: `indent` is the members' indentation, `unit`
    /// one level more.
    Pretty {
        indent: String,
        unit: String,
        nl: &'static str,
    },
    /// On one line, with a space after `:` and `,` when `spaced`.
    Compact { spaced: bool },
}

fn string(text: &str) -> Result<String, String> {
    serde_json::to_string(text).map_err(|e| format!("cannot write the text {text:?} as JSON: {e}"))
}

fn field_text(field: &Field, spaced: bool) -> Result<String, String> {
    Ok(match field {
        Field::Text(text) => string(text)?,
        Field::Texts(list) => {
            let words = list
                .iter()
                .map(|word| string(word))
                .collect::<Result<Vec<_>, _>>()?;
            format!("[{}]", words.join(if spaced { ", " } else { "," }))
        }
        Field::Empty => "{}".to_string(),
    })
}

/// `"key": value` for each field, joined as members are in `style`.
fn members_text(fields: &[(&str, Field)], style: &Style) -> Result<String, String> {
    let (colon, spaced, separator) = match style {
        Style::Pretty { indent, nl, .. } => (": ", true, format!(",{nl}{indent}")),
        Style::Compact { spaced: true } => (": ", true, ", ".to_string()),
        Style::Compact { spaced: false } => (":", false, ",".to_string()),
    };
    let members = fields
        .iter()
        .map(|(key, field)| {
            Ok(format!(
                "{}{colon}{}",
                string(key)?,
                field_text(field, spaced)?
            ))
        })
        .collect::<Result<Vec<_>, String>>()?;
    Ok(members.join(separator.as_str()))
}

/// An object of `fields` whose closing brace is at `style`'s indentation.
fn object_text(fields: &[(&str, Field)], style: &Style) -> Result<String, String> {
    Ok(match style {
        Style::Pretty { indent, unit, nl } => {
            let inner = Style::Pretty {
                indent: format!("{indent}{unit}"),
                unit: unit.clone(),
                nl,
            };
            format!(
                "{{{nl}{indent}{unit}{}{nl}{indent}}}",
                members_text(fields, &inner)?
            )
        }
        Style::Compact { .. } => format!("{{{}}}", members_text(fields, style)?),
    })
}

/// `"name": {entry}` as a member at `style`'s indentation.
fn entry_member(name: &str, entry: &Entry, style: &Style) -> Result<String, String> {
    let colon = match style {
        Style::Compact { spaced: false } => ":",
        _ => ": ",
    };
    Ok(format!(
        "{}{colon}{}",
        string(name)?,
        object_text(&entry.fields, style)?
    ))
}

/// `"servers": {"name": {entry}}` as a member at `style`'s indentation.
fn servers_member(
    servers: &str,
    name: &str,
    entry: &Entry,
    style: &Style,
) -> Result<String, String> {
    Ok(match style {
        Style::Pretty { indent, unit, nl } => {
            let inner = Style::Pretty {
                indent: format!("{indent}{unit}"),
                unit: unit.clone(),
                nl,
            };
            format!(
                "{}: {{{nl}{indent}{unit}{}{nl}{indent}}}",
                string(servers)?,
                entry_member(name, entry, &inner)?
            )
        }
        Style::Compact { spaced } => {
            let colon = if *spaced { ": " } else { ":" };
            format!(
                "{}{colon}{{{}}}",
                string(servers)?,
                entry_member(name, entry, style)?
            )
        }
    })
}

/// The entry as the person pastes it: `"3dcraft": {...}`, two spaces a
/// level.
pub(super) fn paste(name: &str, entry: &Entry) -> Result<String, String> {
    entry_member(
        name,
        entry,
        &Style::Pretty {
            indent: String::new(),
            unit: "  ".to_string(),
            nl: "\n",
        },
    )
}

/// A new file that holds only our entry.
pub(super) fn fresh(servers: &str, name: &str, entry: &Entry) -> Result<Vec<u8>, String> {
    let style = Style::Pretty {
        indent: "  ".to_string(),
        unit: "  ".to_string(),
        nl: "\n",
    };
    let text = format!(
        "{{\n  {}\n}}\n",
        servers_member(servers, name, entry, &style)?
    );
    let doc = Doc::parse(text.clone().into_bytes(), false, servers)?;
    let mut expected = Map::new();
    let mut inner = Map::new();
    inner.insert(name.to_string(), entry.value());
    expected.insert(servers.to_string(), Value::Object(inner));
    if doc.value != Value::Object(expected) {
        return Err(bug("the new file"));
    }
    Ok(text.into_bytes())
}

fn bug(what: &str) -> String {
    format!(
        "{what} did not come out as planned, so nothing was written (a bug in 3DCraft: {})",
        craft3d_math::BUG
    )
}

/// A member of an object: the spans of its key and its value.
#[derive(Clone, Debug)]
struct Member {
    key: String,
    key_start: usize,
    key_end: usize,
    value_start: usize,
    value_end: usize,
}

/// An object: its braces and its members.
#[derive(Clone, Debug)]
struct Object {
    open: usize,
    close: usize,
    members: Vec<Member>,
}

impl Object {
    fn member(&self, key: &str) -> Option<(usize, &Member)> {
        self.members
            .iter()
            .enumerate()
            .find(|(_, member)| member.key == key)
    }

    fn duplicate(&self) -> Option<&str> {
        let mut seen = BTreeSet::new();
        self.members
            .iter()
            .find(|member| !seen.insert(member.key.as_str()))
            .map(|member| member.key.as_str())
    }
}

/// `bytes` with a leading byte-order mark and, when `comments`, every `//`
/// comment turned into spaces of the same length (its newline kept).
/// Outside strings only: `"https://..."` is a string. A `//` comment
/// where comments are not allowed, and a `/*` comment anywhere, refuse.
pub(super) fn blank(bytes: &[u8], comments: bool) -> Result<Vec<u8>, String> {
    let mut out = bytes.to_vec();
    let mut i = 0;
    if bytes.starts_with(BOM) {
        for byte in out.iter_mut().take(BOM.len()) {
            *byte = b' ';
        }
        i = BOM.len();
    }
    let mut in_string = false;
    while let Some(&byte) = bytes.get(i) {
        if in_string {
            match byte {
                b'\\' => i += 2,
                b'"' => {
                    in_string = false;
                    i += 1;
                }
                _ => i += 1,
            }
            continue;
        }
        match (byte, bytes.get(i + 1)) {
            (b'"', _) => {
                in_string = true;
                i += 1;
            }
            (b'/', Some(b'/')) if comments => {
                while let Some(&byte) = bytes.get(i) {
                    if byte == b'\n' || byte == b'\r' {
                        break;
                    }
                    if let Some(slot) = out.get_mut(i) {
                        *slot = b' ';
                    }
                    i += 1;
                }
            }
            (b'/', Some(b'/')) => {
                return Err(
                    "it has // comments, which 3DCraft does not edit in this file".to_string(),
                );
            }
            (b'/', Some(b'*')) => {
                return Err("it has a /* */ comment".to_string());
            }
            _ => i += 1,
        }
    }
    Ok(out)
}

fn skip_space(text: &[u8], mut i: usize) -> usize {
    while matches!(text.get(i), Some(b' ' | b'\t' | b'\n' | b'\r')) {
        i += 1;
    }
    i
}

/// The index after the string that starts at `start` (its `"`).
fn string_end(text: &[u8], start: usize) -> Result<usize, String> {
    let mut i = start + 1;
    loop {
        match text.get(i) {
            None => return Err(scan_error(start)),
            Some(b'\\') => i += 2,
            Some(b'"') => return Ok(i + 1),
            Some(_) => i += 1,
        }
    }
}

/// The index after the value that starts at `start`.
fn value_end(text: &[u8], start: usize) -> Result<usize, String> {
    match text.get(start) {
        None => Err(scan_error(start)),
        Some(b'"') => string_end(text, start),
        Some(b'{' | b'[') => {
            let mut depth: usize = 0;
            let mut i = start;
            loop {
                match text.get(i) {
                    None => return Err(scan_error(start)),
                    Some(b'"') => {
                        i = string_end(text, i)?;
                        continue;
                    }
                    Some(b'{' | b'[') => depth += 1,
                    Some(b'}' | b']') => {
                        depth = depth.checked_sub(1).ok_or_else(|| scan_error(i))?;
                        if depth == 0 {
                            return Ok(i + 1);
                        }
                    }
                    Some(_) => {}
                }
                i += 1;
            }
        }
        Some(_) => {
            let mut i = start;
            while let Some(byte) = text.get(i) {
                if matches!(byte, b',' | b'}' | b']' | b' ' | b'\t' | b'\r' | b'\n') {
                    break;
                }
                i += 1;
            }
            if i == start {
                Err(scan_error(start))
            } else {
                Ok(i)
            }
        }
    }
}

fn scan_error(at: usize) -> String {
    format!(
        "its JSON could not be followed at byte {at} (a bug in 3DCraft: {})",
        craft3d_math::BUG
    )
}

/// The members of the object whose `{` is at `open` in `text`, which
/// `serde_json` read as valid JSON.
fn object(text: &[u8], open: usize) -> Result<Object, String> {
    if text.get(open) != Some(&b'{') {
        return Err(scan_error(open));
    }
    let mut members = Vec::new();
    let mut i = open + 1;
    loop {
        i = skip_space(text, i);
        match text.get(i) {
            Some(b'}') => {
                return Ok(Object {
                    open,
                    close: i,
                    members,
                });
            }
            Some(b',') => i += 1,
            Some(b'"') => {
                let key_end = string_end(text, i)?;
                let key: String = text
                    .get(i..key_end)
                    .and_then(|bytes| serde_json::from_slice(bytes).ok())
                    .ok_or_else(|| scan_error(i))?;
                let colon = skip_space(text, key_end);
                if text.get(colon) != Some(&b':') {
                    return Err(scan_error(colon));
                }
                let value_start = skip_space(text, colon + 1);
                let value_end = value_end(text, value_start)?;
                members.push(Member {
                    key,
                    key_start: i,
                    key_end,
                    value_start,
                    value_end,
                });
                i = value_end;
            }
            _ => return Err(scan_error(i)),
        }
    }
}

/// One edit: the bytes `start..end` replaced by `text`.
#[derive(Clone, Debug)]
struct Splice {
    start: usize,
    end: usize,
    text: String,
}

fn splice(start: usize, end: usize, text: impl Into<String>) -> Splice {
    Splice {
        start,
        end,
        text: text.into(),
    }
}

/// `original` with `splices` made, which must not overlap.
fn spliced(original: &[u8], mut splices: Vec<Splice>) -> Result<Vec<u8>, String> {
    splices.sort_by_key(|s| (s.start, s.end));
    let mut out = Vec::with_capacity(original.len() + 512);
    let mut at = 0;
    for s in &splices {
        if s.start < at || s.end < s.start {
            return Err(bug("the edit"));
        }
        out.extend_from_slice(original.get(at..s.start).ok_or_else(|| bug("the edit"))?);
        out.extend_from_slice(s.text.as_bytes());
        at = s.end;
    }
    out.extend_from_slice(original.get(at..).ok_or_else(|| bug("the edit"))?);
    Ok(out)
}

/// A configuration file, read and checked.
pub(super) struct Doc {
    original: Vec<u8>,
    /// `original` with its comments and byte-order mark blanked.
    blanked: Vec<u8>,
    value: Value,
    root: Object,
    comments: bool,
    servers: String,
    nl: &'static str,
    /// One level of indentation (the root's first member's).
    unit: String,
    /// The file is laid out a member per line (its root is).
    pretty: bool,
    /// Compact text has a space after `:`.
    spaced: bool,
}

impl Doc {
    /// Reads `original` as a file whose servers are in the object
    /// `servers`. Refused (with why) when it is not UTF-8, has comments
    /// the tool does not allow, is not valid JSON, has a top level that is
    /// not an object or a servers member that is not one, or has a key twice
    /// in the root, the servers or our entry (which a tool would read one
    /// way and we another).
    pub(super) fn parse(original: Vec<u8>, comments: bool, servers: &str) -> Result<Doc, String> {
        if std::str::from_utf8(&original).is_err() {
            return Err("it is not UTF-8 text".to_string());
        }
        let blanked = blank(&original, comments)?;
        let value: Value = serde_json::from_slice(&blanked).map_err(|e| {
            if comments {
                format!("it is not valid JSON, even with its // comments left out ({e})")
            } else {
                format!("it is not valid JSON ({e})")
            }
        })?;
        if !value.is_object() {
            return Err("its top level is not a JSON object".to_string());
        }
        let root = object(&blanked, skip_space(&blanked, 0))?;
        if let Some(key) = root.duplicate() {
            return Err(format!("the key {} is in it twice", quoted(key)));
        }
        if let Some((_, member)) = root.member(servers) {
            if blanked.get(member.value_start) != Some(&b'{') {
                return Err(format!("its {} is not an object", quoted(servers)));
            }
            let inner = object(&blanked, member.value_start)?;
            if let Some(key) = inner.duplicate() {
                return Err(format!(
                    "the key {} is in its {} twice",
                    quoted(key),
                    quoted(servers)
                ));
            }
            // Our entry's fields are spliced one by one: a field twice
            // would be read one way by the tool and another by us. Other
            // entries are not ours to judge: their bytes stay as they are.
            if let Some((_, ours)) = inner.member(super::SERVER_NAME)
                && blanked.get(ours.value_start) == Some(&b'{')
            {
                let fields = object(&blanked, ours.value_start)?;
                if let Some(key) = fields.duplicate() {
                    return Err(format!(
                        "the key {} is in its entry {} twice",
                        quoted(key),
                        quoted(super::SERVER_NAME)
                    ));
                }
            }
        }
        let nl = if original.windows(2).any(|pair| pair == b"\r\n") {
            "\r\n"
        } else {
            "\n"
        };
        let (pretty, unit, spaced) = match root.members.first() {
            None => (true, "  ".to_string(), true),
            Some(first) => {
                let gap = original
                    .get(root.open + 1..first.key_start)
                    .unwrap_or_default();
                let pretty = gap.contains(&b'\n');
                let unit = line_indent(&original, first.key_start);
                let spaced = original.get(first.key_end) == Some(&b':')
                    && original.get(first.key_end + 1) == Some(&b' ');
                (
                    pretty,
                    if unit.is_empty() {
                        "  ".to_string()
                    } else {
                        unit
                    },
                    spaced,
                )
            }
        };
        Ok(Doc {
            original,
            blanked,
            value,
            root,
            comments,
            servers: servers.to_string(),
            nl,
            unit,
            pretty,
            spaced,
        })
    }

    /// The entry `name` in the servers object, if there is one.
    pub(super) fn existing(&self, name: &str) -> Option<&Value> {
        self.value.get(&self.servers)?.get(name)
    }

    /// The servers object's member in the root and the object itself.
    fn servers_object(&self) -> Result<Option<(usize, Object)>, String> {
        match self.root.member(&self.servers) {
            None => Ok(None),
            Some((index, member)) => Ok(Some((index, object(&self.blanked, member.value_start)?))),
        }
    }

    /// The file with our entry `name` set to `entry`: added when it is not
    /// there; when it is an object, its `command` and `args` replaced where
    /// they differ, our other fields added where they are missing, and
    /// every other field kept.
    pub(super) fn set(&self, name: &str, entry: &Entry) -> Result<Vec<u8>, String> {
        let splices = match self.servers_object()? {
            None => {
                let render = |style: &Style| servers_member(&self.servers, name, entry, style);
                self.insert(&self.root, "", &render)?
            }
            Some((_, servers)) => match servers.member(name) {
                None => {
                    let render = |style: &Style| entry_member(name, entry, style);
                    let indent = self.member_indent(&self.root, &self.servers);
                    self.insert(&servers, &indent, &render)?
                }
                Some((_, ours)) => self.set_fields(&servers, ours, entry)?,
            },
        };
        let after = spliced(&self.original, splices)?;
        let mut expected = self.value.clone();
        let root = expected.as_object_mut().ok_or_else(|| bug("the edit"))?;
        let servers = root
            .entry(self.servers.clone())
            .or_insert_with(|| Value::Object(Map::new()))
            .as_object_mut()
            .ok_or_else(|| bug("the edit"))?;
        match servers.get_mut(name) {
            Some(Value::Object(fields)) => {
                for (key, field) in &entry.fields {
                    if identity(key) || !fields.contains_key(*key) {
                        fields.insert((*key).to_string(), field.value());
                    }
                }
            }
            _ => {
                servers.insert(name.to_string(), entry.value());
            }
        }
        self.check(after, &expected)
    }

    /// The splices that set our fields in the entry `ours` that is there.
    fn set_fields(
        &self,
        servers: &Object,
        ours: &Member,
        entry: &Entry,
    ) -> Result<Vec<Splice>, String> {
        let style = self.style_of(servers, &line_indent(&self.original, ours.key_start));
        if self.blanked.get(ours.value_start) != Some(&b'{') {
            // Not an object: ours is replaced whole.
            return Ok(vec![splice(
                ours.value_start,
                ours.value_end,
                object_text(&entry.fields, &style)?,
            )]);
        }
        let fields = object(&self.blanked, ours.value_start)?;
        let values = self
            .existing(&ours.key)
            .and_then(Value::as_object)
            .cloned()
            .unwrap_or_default();
        let mut splices = Vec::new();
        let mut missing = Vec::new();
        for (key, field) in &entry.fields {
            match fields.member(key) {
                // `command` and `args` that differ are replaced; ones that
                // are ours keep their bytes, and so does any other field.
                Some((_, member)) if identity(key) && values.get(*key) != Some(&field.value()) => {
                    let spaced = !matches!(style, Style::Compact { spaced: false });
                    splices.push(splice(
                        member.value_start,
                        member.value_end,
                        field_text(field, spaced)?,
                    ));
                }
                Some(_) => {}
                None => missing.push((*key, field.clone())),
            }
        }
        if !missing.is_empty() {
            let indent = line_indent(&self.original, ours.key_start);
            let render = |style: &Style| members_text(&missing, style);
            splices.extend(self.insert(&fields, &indent, &render)?);
        }
        Ok(splices)
    }

    /// The file with our entry `name` taken out. The servers object stays,
    /// also when ours was all it held (whether 3DCraft made it cannot be
    /// told from the file): it is then `{}`, or keeps the comments it had.
    pub(super) fn remove(&self, name: &str) -> Result<Vec<u8>, String> {
        let Some((_, servers)) = self.servers_object()? else {
            return Err(bug("the edit"));
        };
        let Some((ours, _)) = servers.member(name) else {
            return Err(bug("the edit"));
        };
        let splices = self.take_out(&servers, ours)?;
        let after = spliced(&self.original, splices)?;
        let mut expected = self.value.clone();
        if let Some(Value::Object(servers)) = expected
            .as_object_mut()
            .and_then(|root| root.get_mut(&self.servers))
        {
            servers.remove(name);
        }
        self.check(after, &expected)
    }

    /// `after` if it reads as `expected` (blanked the same way), else an
    /// error: nothing is written then.
    fn check(&self, after: Vec<u8>, expected: &Value) -> Result<Vec<u8>, String> {
        match Doc::parse(after.clone(), self.comments, &self.servers) {
            Ok(again) if &again.value == expected => Ok(after),
            _ => Err(bug("the edit")),
        }
    }

    /// True when a comment lies in `start..end`.
    fn commented(&self, start: usize, end: usize) -> bool {
        match (self.original.get(start..end), self.blanked.get(start..end)) {
            (Some(original), Some(blanked)) => original != blanked,
            _ => false,
        }
    }

    /// The index after the last comment in `start..end`, if there is one.
    fn last_comment_end(&self, start: usize, end: usize) -> Option<usize> {
        (start..end)
            .rev()
            .find(|&i| self.original.get(i) != self.blanked.get(i))
            .map(|i| i + 1)
    }

    /// The end of a `//` comment that follows `at` on the same line, after
    /// spaces only.
    fn line_comment_after(&self, at: usize) -> Option<usize> {
        let start = (at..)
            .find(|&i| !matches!(self.original.get(i), Some(b' ' | b'\t')))
            .unwrap_or(at);
        if self.original.get(start) != Some(&b'/') || !self.commented(start, start + 1) {
            return None;
        }
        (start..=self.original.len())
            .find(|&i| matches!(self.original.get(i), None | Some(b'\n' | b'\r')))
    }

    /// The indentation of the line where `key`'s member of `object` starts.
    fn member_indent(&self, object: &Object, key: &str) -> String {
        object
            .member(key)
            .map(|(_, member)| line_indent(&self.original, member.key_start))
            .unwrap_or_default()
    }

    /// The style of members in `object`, whose own line is indented by
    /// `parent`: as its members are, or as the file is when it has none.
    fn style_of(&self, object: &Object, parent: &str) -> Style {
        let pretty = match object.members.first() {
            Some(first) => self
                .original
                .get(object.open + 1..first.key_start)
                .is_some_and(|gap| gap.contains(&b'\n')),
            None => self.pretty,
        };
        if pretty {
            let indent = match object.members.first() {
                Some(first) => line_indent(&self.original, first.key_start),
                None => format!("{parent}{}", self.unit),
            };
            Style::Pretty {
                indent,
                unit: self.unit.clone(),
                nl: self.nl,
            }
        } else {
            Style::Compact {
                spaced: self.spaced,
            }
        }
    }

    /// The splices that add the members `render` writes to `object`, whose
    /// own line is indented by `parent`: after its last member (after a
    /// `//` comment that ends that member's line), or alone in it.
    fn insert(
        &self,
        object: &Object,
        parent: &str,
        render: &dyn Fn(&Style) -> Result<String, String>,
    ) -> Result<Vec<Splice>, String> {
        let style = self.style_of(object, parent);
        let text = render(&style)?;
        if let Some(last) = object.members.last() {
            let after = last.value_end;
            return Ok(match &style {
                Style::Pretty { indent, nl, .. } => match self.line_comment_after(after) {
                    Some(end) => vec![
                        splice(after, after, ","),
                        splice(end, end, format!("{nl}{indent}{text}")),
                    ],
                    None => vec![splice(after, after, format!(",{nl}{indent}{text}"))],
                },
                Style::Compact { spaced } => {
                    vec![splice(
                        after,
                        after,
                        format!("{}{text}", if *spaced { ", " } else { "," }),
                    )]
                }
            });
        }
        let inside = object.open + 1;
        if self.commented(inside, object.close) {
            let indent = match &style {
                Style::Pretty { indent, .. } => indent.clone(),
                Style::Compact { .. } => format!("{parent}{}", self.unit),
            };
            let pretty = Style::Pretty {
                indent: indent.clone(),
                unit: self.unit.clone(),
                nl: self.nl,
            };
            let text = render(&pretty)?;
            let at = self
                .last_comment_end(inside, object.close)
                .unwrap_or(inside);
            return Ok(vec![splice(at, at, format!("{}{indent}{text}", self.nl))]);
        }
        Ok(vec![match &style {
            Style::Pretty { indent, nl, .. } => splice(
                inside,
                object.close,
                format!("{nl}{indent}{text}{nl}{parent}"),
            ),
            Style::Compact { .. } => splice(inside, object.close, text),
        }])
    }

    /// The splices that take the member at `index` out of `object`, with
    /// the comma that joined it, deleting no comment.
    fn take_out(&self, object: &Object, index: usize) -> Result<Vec<Splice>, String> {
        let member = object.members.get(index).ok_or_else(|| bug("the edit"))?;
        let comma = |from: usize| {
            let at = skip_space(&self.blanked, from);
            if self.blanked.get(at) == Some(&b',') {
                Ok(at)
            } else {
                Err(bug("the edit"))
            }
        };
        // A member follows ours: ours goes with the comma after it, so
        // whatever ends the line before ours (a `//` comment) ends the line
        // before the next member as it did.
        if let Some(next) = object.members.get(index + 1) {
            let at = comma(member.value_end)?;
            return Ok(if self.commented(member.value_end, next.key_start) {
                vec![
                    splice(member.key_start, member.value_end, ""),
                    splice(at, at + 1, ""),
                ]
            } else {
                vec![splice(member.key_start, next.key_start, "")]
            });
        }
        // Ours is the last: it goes with the comma before it, from the end
        // of the last comment before it, which is what an insertion after
        // the last member adds.
        if let Some(before) = index.checked_sub(1).and_then(|i| object.members.get(i)) {
            let at = comma(before.value_end)?;
            let from = self
                .last_comment_end(at + 1, member.key_start)
                .unwrap_or(at + 1);
            return Ok(vec![
                splice(at, at + 1, ""),
                splice(from, member.value_end, ""),
            ]);
        }
        let inside = object.open + 1;
        Ok(if self.commented(inside, object.close) {
            let from = self
                .last_comment_end(inside, member.key_start)
                .unwrap_or(inside);
            vec![splice(from, member.value_end, "")]
        } else {
            vec![splice(inside, object.close, "")]
        })
    }
}

/// The spaces and tabs that start the line `at` is on, up to `at`.
fn line_indent(text: &[u8], at: usize) -> String {
    let start = text
        .get(..at)
        .and_then(|before| before.iter().rposition(|&byte| byte == b'\n'))
        .map_or(0, |newline| newline + 1);
    text.get(start..at)
        .unwrap_or_default()
        .iter()
        .take_while(|&&byte| byte == b' ' || byte == b'\t')
        .map(|&byte| char::from(byte))
        .collect()
}

/// `key` in quotes, its control characters escaped.
fn quoted(key: &str) -> String {
    format!("\"{}\"", super::printable(key))
}
