//! The types of `manifest.json`, the file's own description of a document.
//!
//! They mirror `craft3d-doc` but are deliberately separate: the document
//! model is free to change shape, the file is not. What is written here is
//! what agents and humans read and diff, so every rename or reorder in this
//! module is a format change (bump [`crate::FORMAT_VERSION`] and add a
//! migration, AGENTS.md §8).
//!
//! Rules:
//! - every struct has `deny_unknown_fields`: a field this version does not
//!   know is an error on load, not something that silently disappears on
//!   the next save;
//! - `#[serde(default)]` only on fields that are optional by design, so a
//!   file that lost a required field is an error and not a default;
//! - fields are written in declaration order, so the order here is the
//!   order in the file.

use serde::{Deserialize, Serialize};

/// The value of the `format` field: tells a `.3dcraft` manifest from any
/// other JSON that happens to be called `manifest.json`.
pub const FORMAT_NAME: &str = "3dcraft";

/// The root of `manifest.json`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Manifest {
    pub format: String,
    pub format_version: u32,
    pub document: Document,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Document {
    pub units: Units,
    pub tolerance: Tolerance,
    /// In the order they were defined.
    pub variables: Vec<Variable>,
    /// The design history, in order of application.
    pub features: Vec<Feature>,
    /// The id of the feature regeneration stops after; `null` or absent
    /// regenerates everything.
    #[serde(default)]
    pub rollback: Option<u64>,
    pub next_feature_id: u64,
    /// The appearance and the material given to bodies, by the id of the
    /// feature that makes each, in ascending order of that id. Absent when
    /// there are none (and in files before version 16).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub bodies: Vec<BodyProperties>,
    /// The appearance given to single faces, by the id of the feature
    /// whose body has the face and the face's name there, in ascending
    /// order of the two. Absent when there are none (and in files before
    /// version 26).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub faces: Vec<FaceProperties>,
    /// Named sets: a query of `select.query` kept under a name, as JSON
    /// text, in the order they were defined. Absent when there are none
    /// (and in files before version 27).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub sets: Vec<NamedSet>,
    /// The assertions the design is checked against, in the order they
    /// were added. Absent when there are none (and in files before
    /// version 28).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub assertions: Vec<Assertion>,
    /// The ids of the features hidden in the view, in ascending order:
    /// view data, which regeneration does not read. Absent when none is
    /// hidden (and in files before version 30).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub hidden: Vec<u64>,
    /// What a gallery shows of the document. Absent when every field is
    /// empty (and in files before version 32).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub info: Option<DocInfo>,
    /// Tables of values that expressions look up (`belt[2].pitch`), in
    /// the order they were defined. Absent when there are none (and in
    /// files before version 33).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tables: Vec<Table>,
    /// Outputs: read-only variables computed after regeneration, from a
    /// measure or from an expression, in the order they were defined.
    /// Absent when there are none (and in files before version 43).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub outputs: Vec<Output>,
    /// The features inserted at the rollback marker that take a body, with
    /// the parameters of later features each pointed at itself, in the
    /// order they were inserted. Absent when there are none (and in files
    /// before version 50).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub inserted: Vec<Inserted>,
    /// For an assembly (a `.3dcraftasm` file): its instances, mates and
    /// couplings. Absent for a part (and in files before version 52).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub assembly: Option<Assembly>,
    /// The fonts the document's texts use (format version 55): each with
    /// its bytes as the entry `blobs/<sha256>.font` when the font allows
    /// a document to keep them (`embedded`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub fonts: Vec<Font>,
    /// Notes pinned to the model, in the order they were written, and the
    /// id the next one gets (format version 75). Absent when there are
    /// none and no id was given out (and in files before version 75).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub notes: Option<Notes>,
}

/// The notes of a document (format version 75): `{"next": 4, "items":
/// [...]}`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Notes {
    /// The id the next note gets; never one a note had.
    pub next: u64,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub items: Vec<Note>,
}

/// One note pinned to the model: `{"id": 1, "text": "2 mm thicker
/// here", "on": {"kind": "face", "feature": 3, "name": name}, "point":
/// [x, y, z], "by": "person", "timeMs": 1763380000000, "edited": {"by":
/// {"agent": "Claude Code"}, "timeMs": ...}, "done": {"by": "unknown",
/// "timeMs": ..., "reply": "..."}}`. `by` says how it came in: `"person"`
/// (typed at the window), `{"agent": name}` or `"unknown"`; `edited` is
/// who last changed its text (absent: the text it was written with),
/// `done` absent while it is open.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct Note {
    pub id: u64,
    pub text: String,
    /// What it is pinned to; absent for a note at its point alone.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub on: Option<NoteOn>,
    /// Where it was put, in the document's length unit.
    pub point: [f64; 3],
    pub by: NoteBy,
    /// Milliseconds since the Unix epoch; 0 where there was no clock.
    #[serde(default)]
    pub time_ms: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub edited: Option<NoteStamp>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub done: Option<NoteDone>,
    /// Its replies, in the order they were given, open or done
    /// (`note.reply`, a reply after its closing, and the closing's reply
    /// when it was opened again; format version 77, which kept the replies
    /// after a closing here and so already held them on an open note;
    /// versions 75 and 76 of 2026-11-17 kept them under `done`, moved here
    /// by `v76_to_v77`); written only when there are any.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub later: Vec<NoteReply>,
}

/// How a note, its text or its closing came in: `"person"`, `{"agent":
/// name}` or `"unknown"`.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum NoteBy {
    Person,
    Agent(String),
    Unknown,
}

/// Who did something to a note, and when.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct NoteStamp {
    pub by: NoteBy,
    #[serde(default)]
    pub time_ms: u64,
}

/// What a note is pinned to: a body by the feature that makes it, or a
/// face, an edge or a vertex by the feature whose body has it and its
/// name there.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NoteOn {
    pub kind: NoteKind,
    pub feature: u64,
    /// Absent for a body.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub name: Option<Name>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum NoteKind {
    Body,
    Face,
    Edge,
    Vertex,
}

/// Who closed a note, when, and the reply.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct NoteDone {
    pub by: NoteBy,
    #[serde(default)]
    pub time_ms: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reply: Option<String>,
}

/// A reply given to a note after it was closed.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct NoteReply {
    pub by: NoteBy,
    #[serde(default)]
    pub time_ms: u64,
    pub text: String,
}

/// A font of the document (format version 55).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct Font {
    pub name: String,
    pub family: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub style: String,
    pub sha256: String,
    pub embedding: String,
    /// Whether the file holds the font's bytes (`blobs/<sha256>.font`);
    /// false for a font that may not be kept, which the document only
    /// names.
    #[serde(default)]
    pub embedded: bool,
}

/// An assembly: `{"instances": [...], "mates": [...], "couplings": [...],
/// "packed": ["<sha256>", ...]}`. Each packed document is the archive
/// entry `blobs/<sha256>.3dcraft`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Assembly {
    pub instances: Vec<Instance>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub mates: Vec<Mate>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub couplings: Vec<Coupling>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub packed: Vec<String>,
}

/// One instance of a source document.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Instance {
    pub name: String,
    pub source: Source,
    /// One body of the source, by the name or id of the feature that made
    /// it; absent for all of them.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub body: Option<String>,
    /// `[{"name": "length", "expr": "80 mm"}]`, in the order given.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub params: Vec<ParamOverride>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pinned: Option<String>,
    #[serde(default, skip_serializing_if = "InstanceMode::is_rigid")]
    pub mode: InstanceMode,
    #[serde(default = "visible", skip_serializing_if = "is_visible")]
    pub visible: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub colour: Option<[u8; 3]>,
    pub placement: Placement,
}

fn visible() -> bool {
    true
}

fn is_visible(visible: &bool) -> bool {
    *visible
}

/// `{"file": {"path": "bar.3dcraft", "hash": "<sha256>"}}` or
/// `{"packed": {"hash": "<sha256>"}}`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub enum Source {
    File { path: String, hash: String },
    Packed { hash: String },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum InstanceMode {
    #[default]
    Rigid,
    Flexible,
}

impl InstanceMode {
    fn is_rigid(&self) -> bool {
        *self == InstanceMode::Rigid
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ParamOverride {
    pub name: String,
    pub expr: String,
}

/// A rotation vector in degrees, then a position in the length unit.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Placement {
    pub position: [f64; 3],
    pub rotation: [f64; 3],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum MateKind {
    Fixed,
    Revolute,
    Slider,
    Cylindrical,
    Planar,
    Ball,
}

/// A mate: its references written `Instance/Feature:name`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Mate {
    pub name: String,
    pub kind: MateKind,
    pub a: String,
    pub b: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub offset: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub angle: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub limits: Option<[String; 2]>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub flip: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum CouplingKind {
    Gear,
    Rack,
    Screw,
    Linear,
}

/// A coupling: `{"name", "kind", "mates": [a, b], "value"}`; a linear one
/// has no `mates` and its `terms` instead.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Coupling {
    pub name: String,
    pub kind: CouplingKind,
    #[serde(default, skip_serializing_if = "no_mates")]
    pub mates: [String; 2],
    pub value: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub terms: Vec<CouplingTerm>,
}

fn no_mates(mates: &[String; 2]) -> bool {
    mates.iter().all(String::is_empty)
}

/// A term of a linear coupling: `{"mate", "motion", "coefficient"}`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CouplingTerm {
    pub mate: String,
    pub motion: String,
    pub coefficient: String,
}

/// A feature inserted at the rollback marker: `{"feature": 7,
/// "repointed": [{"feature": 5, "param": "target", "was": 3}]}`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Inserted {
    pub feature: u64,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub repointed: Vec<Repointed>,
}

/// A parameter of a later feature re-pointed at an inserted one: the
/// later feature, the parameter (`target`, `tool`, `source`) and the
/// feature it named before.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Repointed {
    pub feature: u64,
    pub param: String,
    pub was: u64,
}

/// One output: `{"name": "T", "measure": {"measure": "levelFor", ...}}`,
/// what is measured as an assertion keeps it, or `{"name": "GM", "expr":
/// "KB + BM - KG"}`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Output {
    pub name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub measure: Option<serde_json::Value>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expr: Option<String>,
    /// What a form shows instead of the name (version 56).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// The unit it is shown in, such as `MPa` or `N m` (version 56).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub unit: Option<String>,
}

/// A table: `{"name": "belt", "key": "profile", "columns": [{"name":
/// "profile"}, {"name": "pitch", "unit": "mm"}], "rows": [["GT2", 2]]}`.
/// A cell is a number in its column's unit or a text.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Table {
    pub name: String,
    pub key: String,
    pub columns: Vec<TableColumn>,
    pub rows: Vec<Vec<TableCell>>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TableColumn {
    pub name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub unit: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum TableCell {
    Number(f64),
    Text(String),
}

/// The document info: every field optional, absent when empty.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DocInfo {
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub title: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub description: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub author: String,
    /// An SPDX identifier.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub licence: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub url: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tags: Vec<String>,
}

/// One assertion: what is measured (the JSON object `assert.add` was
/// given, as an object) and what it is expected to be.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Assertion {
    pub name: String,
    pub measure: serde_json::Value,
    pub expect: Expect,
    /// The condition that switches it on and off (format 46); absent:
    /// always on.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub when: Option<String>,
}

/// What an assertion expects: `is` for a yes-or-no measure, else `eq`
/// with an optional `tol`, else `min` and/or `max` (expressions).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Expect {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub is: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub eq: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tol: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max: Option<String>,
}

/// A query kept under a name.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NamedSet {
    pub name: String,
    pub query: String,
}

/// What one face of the body of a feature looks like.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FaceProperties {
    pub feature: u64,
    pub face: Name,
    pub appearance: Appearance,
}

/// What the body of one feature looks like and is made of.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BodyProperties {
    pub feature: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub appearance: Option<BodyAppearance>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<Material>,
}

/// A body's [`Appearance`], whose `color` may also be three expressions
/// of the variables (red, green and blue, each a plain number from 0 to
/// 255; version 37).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BodyAppearance {
    pub color: BodyColor,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub metallic: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub roughness: Option<f64>,
    /// The layers beyond metallic and roughness (version 54). Written only
    /// when there are any.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub optics: Option<Optics>,
}

/// `[200, 16, 46]`, or `["woods[wood].red", "120", "if(dark, 40, 90)"]`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum BodyColor {
    Fixed([u8; 3]),
    Exprs([String; 3]),
}

/// `color` is sRGB, three bytes. `metallic` and `roughness` lie between
/// 0 and 1.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Appearance {
    pub color: [u8; 3],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub metallic: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub roughness: Option<f64>,
    /// The layers beyond metallic and roughness (version 54). Written only
    /// when there are any.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub optics: Option<Optics>,
}

/// The layers of a material beyond its colour, metallic and roughness
/// (version 54; docs/design/rendering.md, *Layer 3: materials*). A field
/// left out has its default: no anisotropy (along the face's
/// parametrisation), no clear coat, no transmission, an index of
/// refraction of 1.5, not thin-walled, no absorption over 10 mm, no
/// subsurface wrap, the base colour scattering.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Optics {
    #[serde(default, skip_serializing_if = "is_zero_f64")]
    pub anisotropy: f64,
    #[serde(default, skip_serializing_if = "AnisotropyDirection::is_parametric")]
    pub direction: AnisotropyDirection,
    #[serde(default, skip_serializing_if = "is_zero_f64")]
    pub clearcoat: f64,
    #[serde(default, skip_serializing_if = "is_zero_f64")]
    pub clearcoat_roughness: f64,
    #[serde(default, skip_serializing_if = "is_zero_f64")]
    pub transmission: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ior: Option<f64>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub thin_walled: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub absorption: Option<[u8; 3]>,
    /// Millimetres.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub absorption_distance: Option<f64>,
    #[serde(default, skip_serializing_if = "is_zero_f64")]
    pub subsurface: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub subsurface_color: Option<[u8; 3]>,
    /// A solid texture (version 57; docs/design/rendering.md, *Layer 3.5*).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pattern: Option<SolidTexture>,
}

fn is_zero_f64(v: &f64) -> bool {
    *v == 0.0
}

/// `"wood"`, `"marble"`, `"granite"`, `"speckle"`, `"noise"`, `"brushed"`
/// or `"carbon"`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum SolidTextureKind {
    Wood,
    Marble,
    Granite,
    Speckle,
    Noise,
    Brushed,
    Carbon,
}

/// A ramp of 2 to 4 sRGB colours, written as a list.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ramp {
    pub colors: [[u8; 3]; 4],
    pub stops: u8,
}

impl Serialize for Ramp {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        let used = self
            .colors
            .get(..usize::from(self.stops))
            .unwrap_or(&self.colors);
        serializer.collect_seq(used)
    }
}

impl<'de> Deserialize<'de> for Ramp {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let list = Vec::<[u8; 3]>::deserialize(deserializer)?;
        if !(2..=4).contains(&list.len()) {
            return Err(serde::de::Error::custom(format!(
                "a pattern's ramp has 2 to 4 colours, not {}",
                list.len()
            )));
        }
        let mut colors = [[0_u8; 3]; 4];
        for (slot, c) in colors.iter_mut().zip(&list) {
            *slot = *c;
        }
        let last = list.last().copied().unwrap_or([0; 3]);
        for slot in colors.iter_mut().skip(list.len()) {
            *slot = last;
        }
        Ok(Ramp {
            colors,
            // 2 to 4, checked above.
            stops: list.len() as u8,
        })
    }
}

/// A solid texture (version 57). A field left out has its default: the
/// roughness of the appearance, the axis and origin from the body's box,
/// seed 0, no distortion, 4 octaves, no grain or rays, a spot of 0.5, a
/// weave around its axis, the anisotropy along the face's own direction.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SolidTexture {
    pub kind: SolidTextureKind,
    pub colors: Ramp,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub roughness: Option<[f64; 2]>,
    pub scale: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub axis: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub origin: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "is_zero_u32")]
    pub seed: u32,
    #[serde(default, skip_serializing_if = "is_zero_f64")]
    pub distortion: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detail: Option<u32>,
    #[serde(default, skip_serializing_if = "is_zero_f64")]
    pub grain: f64,
    #[serde(default, skip_serializing_if = "is_zero_f64")]
    pub rays: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spot: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wrap: Option<bool>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub along_axis: bool,
}

fn is_zero_u32(v: &u32) -> bool {
    *v == 0
}

/// `"parametric"` (the face's own `u` direction) or `{"axis": [x, y, z]}`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum AnisotropyDirection {
    #[default]
    Parametric,
    Axis([f64; 3]),
}

impl AnisotropyDirection {
    fn is_parametric(&self) -> bool {
        *self == AnisotropyDirection::Parametric
    }
}

/// `density` is in kg/m³, whatever the document's length unit; with
/// `density_expr` (version 37), an expression of the variables that gives
/// a plain number, the density is its value times `density`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Material {
    pub name: String,
    pub density: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub density_expr: Option<String>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Units {
    pub length: LengthUnit,
    pub angle: AngleUnit,
}

/// Written as the unit's symbol in the expression language.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum LengthUnit {
    #[serde(rename = "um")]
    Micrometre,
    #[serde(rename = "mm")]
    Millimetre,
    #[serde(rename = "cm")]
    Centimetre,
    #[serde(rename = "m")]
    Metre,
    #[serde(rename = "in")]
    Inch,
    #[serde(rename = "ft")]
    Foot,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum AngleUnit {
    #[serde(rename = "deg")]
    Degree,
    #[serde(rename = "rad")]
    Radian,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Tolerance {
    /// In the document's length unit.
    pub linear: f64,
    /// In radians.
    pub angular: f64,
    /// The cap on any entity's own tolerance, in the document's length
    /// unit; absent for the default (10 000 times `linear` since format
    /// version 79). A file of an older version that sets none (also one
    /// written before the cap existed) is given 1000 times `linear`, the
    /// default it was saved under, by `migrate::v78_to_v79`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub loosest: Option<f64>,
}

/// `expr` is the source text the user wrote, never an evaluated number.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Variable {
    pub name: String,
    pub expr: String,
    /// Set for a public parameter; absent otherwise (and in files before
    /// version 32).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub public: Option<PublicParam>,
}

/// How a public parameter is shown and set. `min`, `max`, `step` and
/// `default` are expressions; `unit` a unit symbol (`mm`, `deg`).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PublicParam {
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub label: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub description: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub group: String,
    #[serde(default, skip_serializing_if = "is_zero")]
    pub order: i32,
    pub kind: ParamKind,
    /// The labels of a choice, the value 1 first.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub choices: Vec<String>,
    /// The table whose key column gives a choice's labels (version 33).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub choices_from: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub unit: Option<String>,
    pub default: String,
}

fn is_zero(n: &i32) -> bool {
    *n == 0
}

/// What kind of value a public parameter holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ParamKind {
    Number,
    Integer,
    Boolean,
    Choice,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Feature {
    pub id: u64,
    pub name: String,
    /// Always written; absent means not suppressed.
    #[serde(default)]
    pub suppressed: bool,
    /// The condition that switches the feature on (an expression); absent
    /// means always on. Since format 34.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub when: Option<String>,
    pub kind: FeatureKind,
    /// The AI agent that made it (the name its client gave); absent when
    /// the person did. Since format 63.
    #[serde(default, rename = "madeBy", skip_serializing_if = "Option::is_none")]
    pub made_by: Option<String>,
    /// The AI agent that changed it last. Since format 63.
    #[serde(
        default,
        rename = "lastChangedBy",
        skip_serializing_if = "Option::is_none"
    )]
    pub last_changed_by: Option<String>,
}

/// How a primitive is turned: `axis` is the direction of its local z axis
/// (three plain numbers), `angle` the rotation about it. Optional in the
/// file: features written before orientations existed are upright.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Orientation {
    pub axis: [String; 3],
    pub angle: String,
}

impl Default for Orientation {
    /// The document model's default, so the two cannot drift apart.
    fn default() -> Self {
        let craft3d_doc::Orientation { axis, angle } = craft3d_doc::Orientation::default();
        Self {
            axis: axis.map(|e| e.0),
            angle: angle.0,
        }
    }
}

/// The parameters of a feature, tagged with `"type"`. Every parameter is an
/// expression, stored as its source text; triples are x, y, z.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "camelCase", deny_unknown_fields)]
pub enum FeatureKind {
    Block {
        position: [String; 3],
        size: [String; 3],
        #[serde(default)]
        orientation: Orientation,
    },
    Cylinder {
        position: [String; 3],
        radius: String,
        height: String,
        #[serde(default)]
        orientation: Orientation,
    },
    Sphere {
        position: [String; 3],
        radius: String,
    },
    Cone {
        position: [String; 3],
        radius: String,
        height: String,
        #[serde(default)]
        orientation: Orientation,
    },
    Torus {
        position: [String; 3],
        major: String,
        minor: String,
        #[serde(default)]
        orientation: Orientation,
    },
    /// A 2D sketch. The coordinates of its points and the radii of its
    /// circles are the last solution, in the document's length unit: the
    /// solver starts from them, so a reopened sketch does not flip.
    Sketch {
        plane: SketchPlane,
        /// In the order they were drawn.
        entities: Vec<SketchEntity>,
        /// In the order they were added.
        constraints: Vec<SketchConstraint>,
        next_entity_id: u64,
        next_constraint_id: u64,
        /// Patterns of seed entities, in the order they were made (format
        /// version 18). Absent means none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        patterns: Vec<SketchPattern>,
        /// The id the next pattern gets (format version 18). Absent means
        /// 1, and 1 is not written.
        #[serde(
            default = "first_pattern_id",
            skip_serializing_if = "is_first_pattern_id"
        )]
        next_pattern_id: u64,
        /// Where the image points lay in the stored solution (format
        /// version 20): the solver carries the sketch along from there
        /// when an edit moves an image. Absent means none.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        image_places: Vec<ImagePlace>,
    },
    /// A solid swept from the closed profiles of a sketch along its
    /// normal. `sketch` is the id of the sketch feature.
    Extrude {
        sketch: u64,
        distance: String,
        /// Always written; absent means one-sided.
        #[serde(default)]
        symmetric: bool,
        /// Where the extrusion ends. Absent means at `distance`, and an
        /// extrusion that ends at its distance is written without it, so
        /// that a file that uses no other end is the file an earlier
        /// build wrote and reads.
        #[serde(default, skip_serializing_if = "ExtrudeEnd::is_distance")]
        end: ExtrudeEnd,
        /// Against the sketch's normal. Absent means along it; written
        /// only when set, for the same reason.
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        reversed: bool,
    },
    /// A solid swept by turning the closed profiles of sketch `sketch` by
    /// `angle` about `axis`, a line in the sketch's plane.
    Revolve {
        sketch: u64,
        axis: RevolveAxis,
        angle: String,
        /// Always written; absent means one-sided.
        #[serde(default)]
        symmetric: bool,
    },
    /// A solid through the closed profiles of the sketches of `sections`,
    /// in order (format version 8).
    Loft {
        sections: Vec<LoftSection>,
        /// Straight between sections that follow each other. Absent
        /// means smooth; written only when set.
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        ruled: bool,
        /// The last section joins the first. Written only when set.
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        closed: bool,
        /// Guide curves, as a developable's rails (format version 53).
        /// Written only when there are any.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        guides: Vec<Rail>,
    },
    /// A solid the one closed profile of sketch `sketch` sweeps along the
    /// curves of sketch `path` (format version 10), or along the datum
    /// helix `path` (format version 13).
    Sweep {
        sketch: u64,
        path: u64,
        /// The second rail of a sweep along two rails (format version
        /// 66). Written only when there is one.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rail: Option<u64>,
        /// How a sweep along two rails scales its profile (format version
        /// 66). Written only when it is not uniform.
        #[serde(default, skip_serializing_if = "SweepScale::is_uniform")]
        scale: SweepScale,
        /// The up direction of a sweep along two rails (format version
        /// 67). Written only when one is given.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        up: Option<AxisRef>,
    },
    /// The body of feature `source`, turned by `angle` about the line
    /// through `pivot` along `axis` (three plain numbers), then shifted by
    /// `translate`. With `keep` the source keeps its own body.
    Transform {
        source: u64,
        translate: [String; 3],
        pivot: [String; 3],
        axis: [String; 3],
        angle: String,
        #[serde(default)]
        keep: bool,
    },
    /// The body of feature `source`, mirrored in the plane through `point`
    /// with normal `normal` (three plain numbers).
    Mirror {
        source: u64,
        point: [String; 3],
        normal: [String; 3],
        /// The id of a datum plane to mirror in instead; `point` and
        /// `normal` are then kept, unused. Written only when set, so a
        /// file without datums is the file an earlier build wrote.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        plane: Option<u64>,
        #[serde(default)]
        keep: bool,
    },
    /// The bodies of features `target` and `tool` combined. With
    /// `keep_tool` the tool keeps its own body.
    Boolean {
        op: BooleanOp,
        target: u64,
        tool: u64,
        #[serde(default)]
        keep_tool: bool,
    },
    /// The body of feature `source`, `count` times in one body.
    Pattern {
        source: u64,
        count: String,
        layout: PatternLayout,
    },
    /// A plane to place other features by; it makes no body. `by` says
    /// how it is placed.
    DatumPlane { by: PlaneBy },
    /// A straight line to place other features by; it makes no body.
    DatumAxis { by: AxisBy },
    /// A point to place other features by; it makes no body.
    DatumPoint { at: PointRef },
    /// A helix about `axis` that a sweep can follow; it makes no body
    /// (format version 13). Written without `left_handed` when it is
    /// right-handed.
    DatumHelix {
        axis: AxisRef,
        start: HelixStart,
        pitch: String,
        extent: HelixExtent,
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        left_handed: bool,
    },
    /// Edges of the body of an earlier feature replaced by faces. Each
    /// edge is the two faces it lies between, the first distance being
    /// measured along the first, or the edge by its own name ([`EdgeRef`]);
    /// the body is that of the feature the first name starts with. With
    /// `chain` each edge stands for the edges that continue it smoothly
    /// as well.
    Chamfer {
        edges: Vec<EdgeRef>,
        size: ChamferSize,
        #[serde(default)]
        chain: bool,
    },
    /// Edges of the body of an earlier feature replaced by faces tangent
    /// to both their neighbours, with one radius. Each edge is the two
    /// faces it lies between, or the edge by its own name ([`EdgeRef`]);
    /// the body is that of the feature the first name starts with. With
    /// `chain` each edge stands for the edges that continue it smoothly
    /// as well.
    ///
    /// `fade` (format version 76): ends of edges where the fillet fades,
    /// its radius running to nothing and its face closing in a point on
    /// the edge. Absent: one radius all along.
    Fillet {
        edges: Vec<EdgeRef>,
        radius: String,
        #[serde(default)]
        chain: bool,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        fade: Vec<FilletFade>,
    },
    /// Faces of the body of an earlier feature moved along their normals
    /// by `distance` (outward positive), the faces next to them
    /// following. The body is that of the feature the first name starts
    /// with.
    OffsetFace { faces: Vec<Name>, distance: String },
    /// Faces of the body of an earlier feature moved together by one
    /// rigid motion: turned by `angle` about the line through `pivot`
    /// along `axis`, then shifted by `translate`; the faces next to them
    /// follow. The body is that of the feature the first name starts
    /// with. Format version 16.
    MoveFace {
        faces: Vec<Name>,
        translate: [String; 3],
        pivot: [String; 3],
        axis: [String; 3],
        angle: String,
    },
    /// A solid of its own: faces of the body of an earlier feature given
    /// `thickness`, to `side` of them (`outside`, `inside` or `both`;
    /// written always). Format version 16.
    Thicken {
        faces: Vec<Name>,
        thickness: String,
        side: ThickenSide,
    },
    /// Faces of an earlier body given `thickness` to `side` of them, a
    /// solid of its own, with a joint per listed edge (docs/design/plates.md).
    Plate {
        faces: Vec<Name>,
        thickness: String,
        side: PlateSide,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        joints: Vec<PlateJoint>,
    },
    /// Faces of the body of an earlier feature tilted by `angle` about
    /// the plane `neutral`, the pull along its normal (into the body for
    /// a face), the other way when `reversed` (written only when set).
    /// Format version 16.
    Draft {
        faces: Vec<Name>,
        neutral: PlaneRef,
        angle: String,
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        reversed: bool,
    },
    /// Faces of the body of an earlier feature taken out, the body closed
    /// again by the faces round them. The body is that of the feature
    /// the first name starts with.
    DeleteFace { faces: Vec<Name> },
    /// An ISO metric thread on the cylindrical face `face`, from the flat
    /// face `start` along it for `length` (format version 13). `size` is
    /// the designation (`"M10"`), or `{"diameter": "d"}`, the nominal
    /// diameter as an expression of a length, or absent: the size whose
    /// nominal diameter the face has (version 14). `pitch` is absent for
    /// the coarse pitch of the size (version 14; version 13 always wrote
    /// it). Written without `left_handed` and `modeled` when they are
    /// not set. A thread is cosmetic unless `modeled` (version 14;
    /// version 13 wrote `cosmetic` and cut a thread that did not say it).
    Thread {
        face: Name,
        start: Name,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        size: Option<ThreadSize>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        pitch: Option<String>,
        length: String,
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        left_handed: bool,
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        modeled: bool,
    },
    /// The flat end face `face` of the body of an earlier feature
    /// replaced by faces that close the body in one point (format version
    /// 73). Absent `length`: the length chosen at every regeneration;
    /// absent `at`: the place chosen at every regeneration; absent
    /// `fullness`: `√2 − 1`, quarter ellipses. `at` of three expressions,
    /// a point in the model, is format version 74.
    Tip {
        face: Name,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        length: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        at: Option<TipAt>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        fullness: Option<String>,
    },
    /// The body of feature `target` cut by planes, one side of each kept
    /// (format version 78; docs/design/plane-cut.md): what lies on the
    /// kept side of every plane, the planes applied in the order of the
    /// list. `next_plane` is the id the next new plane gets: above every
    /// id a plane of the feature has or ever had. With `keep` (written
    /// only when set) the target keeps its own body.
    PlaneCut {
        target: u64,
        planes: Vec<CutPlane>,
        next_plane: u32,
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        keep: bool,
    },
    /// The body of `source` made hollow, with walls of `thickness` behind
    /// every face except those of `open`, which are taken away.
    Shell {
        source: u64,
        thickness: String,
        #[serde(default)]
        open: Vec<Name>,
    },
    /// The closed profiles of the sketch `sketch` offset by `distance`
    /// (format version 19): positive grows the material. `corners` is
    /// `round` (the default, left out when written) or `sharp`.
    OffsetProfile {
        sketch: u64,
        distance: String,
        #[serde(default, skip_serializing_if = "OffsetCorners::is_round")]
        corners: OffsetCorners,
    },
    /// A sheet: the flat faces the closed profiles of sketch `sketch` (or
    /// of an offset of them) bound (format version 22).
    Fill { sketch: u64 },
    /// One lump of the body of feature `source` as a body of its own: the
    /// lump that holds a piece of the face `face`, or, when pieces of that
    /// face lie in several lumps, the one `number` counts to in the order
    /// of where the lumps lie in space (format version 24). `number` is
    /// written only when set.
    Split {
        source: u64,
        face: Name,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        number: Option<u64>,
    },
    /// The developable sheet between two rails (format version 39): each
    /// rail is `{"sketch": id}` (the one open chain of its curves) or
    /// `{"edges": [names]}` (edges of earlier bodies, end to end).
    Developable { a: Rail, b: Rail },
    /// A sheet through a network of curves that cross (format version
    /// 53): `u` and `v` are rails as a developable's,
    /// `edges` the conditions of its four edges (written only when one is
    /// held), `across_degree` the degree each family is interpolated
    /// across with (format version 62; written only when not the default,
    /// 3).
    SurfaceNetwork {
        u: Vec<Rail>,
        v: Vec<Rail>,
        #[serde(default, skip_serializing_if = "NetworkEdges::is_free")]
        edges: NetworkEdges,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        across_degree: Option<u8>,
    },
    /// A face on the surface of the face `face` of an earlier body,
    /// bounded by loops of rails (format version 61): `outer`, `holes`
    /// (written when there are some), `space` (`model` or `parameter`,
    /// written when `parameter`), `along` (a projection direction,
    /// written when set).
    SurfaceTrim {
        face: Name,
        outer: Vec<Rail>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        holes: Vec<Vec<Rail>>,
        #[serde(default, skip_serializing_if = "TrimSpace::is_model")]
        space: TrimSpace,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        along: Option<[String; 3]>,
    },
    /// A patch inside a closed loop of 3 to 6 rails (format version 61):
    /// `edges` one hold per rail (written when one is held), `inner` the
    /// continuity of the inner seams (written when `curvature`), `rise` how far
    /// its centre is moved along its normal (written when set).
    SurfaceNsided {
        curves: Vec<Rail>,
        #[serde(default, skip_serializing_if = "all_free")]
        edges: Vec<EdgeHold>,
        #[serde(default, skip_serializing_if = "InnerSeams::is_tangent")]
        inner: InnerSeams,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rise: Option<String>,
    },
    /// A sheet through a grid of points (format version 72): `points`
    /// where they come from (`GridPoints`), `spacing` the parameters it
    /// takes them at, always written (a file never depends on a default).
    SurfaceGrid {
        points: GridPoints,
        spacing: GridSpacing,
    },
    /// Faces of an earlier body laid flat as one piece (format version
    /// 39), placed at `at` and turned by `angle` about +z.
    Unfold {
        faces: Vec<Name>,
        at: [String; 3],
        angle: String,
    },
    /// Solid or sheet number `solid` (in file order) of an imported STEP
    /// file whose bytes are the ZIP entry `blobs/<sha256>.step`; `file_name`
    /// is the name it had, for messages (format version 25).
    Import {
        file_name: String,
        solid: u32,
        sha256: String,
    },
    /// A sheet folded along a crease pattern: the closed profiles of the
    /// other lines of sketch `sketch` bound the sheet, `creases` are its
    /// lines by entity id, each a mountain, valley or cut with its fold
    /// angle (absent: solved), and `fixed` (absent: the largest facet) is
    /// a point in the facet that stays in place (format version 38).
    Fold {
        sketch: u64,
        creases: Vec<FoldCrease>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        fixed: Option<[String; 2]>,
        /// Thick panels instead of the sheet (format version 48).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        panels: Option<FoldPanels>,
    },
    /// A sheet-metal part: the one closed profile of sketch `sketch` is
    /// the base flat, `flanges` are bent from its straight edges and from
    /// the tips of earlier flanges, with the part's `thickness`, inner
    /// `radius` and `k_factor` unless a flange gives its own; `relief` is
    /// cut at every corner where two flanged edges meet (format version 41);
    /// the closed profiles of the sketches `cutouts` (and the base sketch's
    /// other profiles) are holes of the flats they lie in (version 42).
    SheetMetal {
        sketch: u64,
        thickness: String,
        radius: String,
        k_factor: String,
        flanges: Vec<SheetFlange>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        relief: Option<SheetRelief>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        cutouts: Vec<u64>,
        /// How the corners where two flanged edges meet are closed, and
        /// the corners closed in their own way (format version 44).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        corner: Option<SheetCornerClose>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        corners: Vec<SheetCorner>,
        /// The id the next new flange gets (format version 49; absent:
        /// past the flanges' ids).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        next_flange_id: Option<u32>,
        /// The relief at every end of a bend inside its edge (format
        /// version 51).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        bend_relief: Option<SheetRelief>,
        /// Jogs across its flats (format version 64).
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        jogs: Vec<SheetJog>,
        /// Formed louvres in its flats (format version 65).
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        formed_louvres: Vec<SheetFormedLouvre>,
        /// Curved flanges on arcs and circles of the base, and the most
        /// strain their approximated flat pattern may imply (format
        /// version 68).
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        curved_flanges: Vec<SheetCurvedFlange>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        max_strain: Option<String>,
    },
}

/// A curved flange of a sheet-metal part: the arc or circle of the part's
/// sketch it is bent from, its length, angle and direction, its radius
/// and K-factor (absent: the part's), where its length is measured from,
/// and its id (format version 68).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SheetCurvedFlange {
    pub edge: u64,
    pub length: String,
    pub angle: String,
    pub direction: BendDirection,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub radius: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub k_factor: Option<String>,
    #[serde(default, skip_serializing_if = "FlangeFrom::is_tangent")]
    pub from: FlangeFrom,
    pub id: u32,
}

/// How a formed louvre's hood ends (format version 65).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HoodEnds {
    Closed,
    Open,
}

/// A formed louvre of a sheet-metal part: the line of the part's sketch
/// that is its lance, the hood's width and height, how it ends, which
/// side it rises to, and its id (format version 65).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SheetFormedLouvre {
    pub line: u64,
    pub width: String,
    pub height: String,
    pub ends: HoodEnds,
    pub direction: BendDirection,
    pub id: u32,
}

/// A jog across a flat of a sheet-metal part: the line of the part's
/// sketch it is drawn as, its offset and angle, which way its first bend
/// turns, its radius and K-factor (absent: the part's), and its id (its
/// second bend's is `id + 1`) (format version 64).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SheetJog {
    pub line: u64,
    pub offset: String,
    pub angle: String,
    pub direction: BendDirection,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub radius: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub k_factor: Option<String>,
    pub id: u32,
}

/// Where a tip's point stands: two expressions, lengths along the end
/// face's own x and y axes (format version 73), or three, a point in the
/// model taken to the end's plane along its normal (format version 74).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum TipAt {
    Face([String; 2]),
    Point([String; 3]),
}

/// A choice among names: one of them (`"tear"`), or an expression whose
/// value picks one, 1 for the first (`{"expr": "shape"}`, format version
/// 44).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum Pick<T> {
    Named(T),
    Expr(PickExpr),
}

/// The expression of a [`Pick`].
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PickExpr {
    pub expr: String,
}

/// How a corner where two flanged edges meet is closed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum CornerKind {
    Open,
    Butt,
    Overlap,
    #[serde(alias = "mitre")]
    Miter,
}

/// The part's corner treatment: its kind and the gap between the two
/// flats.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SheetCornerClose {
    pub kind: Pick<CornerKind>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gap: Option<String>,
}

/// One corner's treatment, named by the two flanges that meet there;
/// `over` the flange that covers it (butt and overlap).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SheetCorner {
    pub flanges: [u32; 2],
    pub kind: Pick<CornerKind>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gap: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub over: Option<u32>,
}

/// A flange of a sheet-metal part: on the base's edge of line `base` (an
/// entity id) or on the tip of flange `tip` (its place in the list).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SheetFlange {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub base: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tip: Option<u32>,
    pub length: String,
    pub angle: String,
    pub direction: BendDirection,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub radius: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub k_factor: Option<String>,
    #[serde(default, skip_serializing_if = "FlangeFrom::is_tangent")]
    pub from: FlangeFrom,
    /// On a side of flange `flange` (format version 49).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub side: Option<SheetFlangeSide>,
    /// The flange's id, what its split edges are named by (format version
    /// 49; absent in a file of a part written before ids: its place in
    /// the list plus 1, as those names were).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub id: Option<u32>,
    /// How far the bend stands back from its edge's start and end, and
    /// the sketch of the flange's own outline (format version 49).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inset_start: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inset_end: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub outline: Option<u64>,
    /// On a line of the own outline of flange `flange` (format version 51).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub line: Option<SheetFlangeLine>,
    /// On an edge of a cut-out: the cut-out's sketch (the base's or one of
    /// the part's `cutouts`) and the line's entity id in it (format version
    /// 60).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cutout: Option<SheetFlangeCutout>,
}

/// The edge of a cut-out a flange sits on: the sketch the cut-out is
/// drawn in and the line's entity id in that sketch.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SheetFlangeCutout {
    pub sketch: u64,
    pub line: u64,
}

/// The line of an earlier flange's own outline a flange sits on: the
/// flange's place and the line's entity id in that outline's sketch.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SheetFlangeLine {
    pub flange: u32,
    pub line: u64,
}

/// The side of an earlier flange a flange sits on.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SheetFlangeSide {
    pub flange: u32,
    pub end: FlangeSideEnd,
}

/// The start or the end of a flange's bend.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum FlangeSideEnd {
    Start,
    End,
}

/// Which way a bend turns.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum BendDirection {
    Up,
    Down,
}

/// Where a flange's length is measured from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum FlangeFrom {
    #[default]
    Tangent,
    Mould,
}

impl FlangeFrom {
    fn is_tangent(&self) -> bool {
        *self == FlangeFrom::Tangent
    }
}

/// A corner relief of a sheet-metal part: `shape` is `rect`, `round` or
/// `tear` (format version 41), or an expression that picks one, 1 to 3
/// (version 44).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SheetRelief {
    pub shape: Pick<ReliefShape>,
    pub size: String,
}

/// The shape of a corner relief.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ReliefShape {
    Rect,
    Round,
    Tear,
}

/// A crease of a fold: a line of the sketch by entity id, `mountain`,
/// `valley` or `cut`, and its fold angle when it is given.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FoldCrease {
    pub line: u64,
    pub kind: CreaseKind,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub angle: Option<String>,
    /// Which copy of the line its sketch's patterns made; absent: the line
    /// itself.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub instance: Option<FoldInstance>,
    /// With `instance` `all`: the kind alternates along the instances.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub alternate: bool,
}

/// The thick panels of a fold: thickness and clearance (expressions,
/// lengths) and the side of the sheet they lie on.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FoldPanels {
    pub thickness: String,
    pub clearance: String,
    pub side: PanelSide,
}

/// The side of the sheet thick panels lie on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum PanelSide {
    Back,
    Front,
}

/// An instance of a sketch pattern a crease is: `{"at": 2}`, `{"grid":
/// [1, 3]}`, or `"all"` (the line and every instance).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub enum FoldInstance {
    At(u32),
    Grid([u32; 2]),
    All,
}

/// How a crease folds.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum CreaseKind {
    Mountain,
    Valley,
    Cut,
}

/// What an edge of a network surface is held to (format version 53).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "camelCase")]
pub enum EdgeHold {
    #[default]
    Free,
    Position {
        face: Name,
    },
    Tangent {
        face: Name,
        weight: String,
    },
    Curvature {
        face: Name,
        weight: String,
    },
}

impl EdgeHold {
    fn is_free(&self) -> bool {
        matches!(self, EdgeHold::Free)
    }
}

/// The four edges of a network surface; each written only when held.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct NetworkEdges {
    #[serde(default, skip_serializing_if = "EdgeHold::is_free")]
    pub u_first: EdgeHold,
    #[serde(default, skip_serializing_if = "EdgeHold::is_free")]
    pub u_last: EdgeHold,
    #[serde(default, skip_serializing_if = "EdgeHold::is_free")]
    pub v_first: EdgeHold,
    #[serde(default, skip_serializing_if = "EdgeHold::is_free")]
    pub v_last: EdgeHold,
}

impl NetworkEdges {
    fn is_free(&self) -> bool {
        self.u_first.is_free()
            && self.u_last.is_free()
            && self.v_first.is_free()
            && self.v_last.is_free()
    }
}

/// How a trimmed face's curves are taken onto its surface (format
/// version 61).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum TrimSpace {
    #[default]
    Model,
    Parameter,
}

impl TrimSpace {
    fn is_model(&self) -> bool {
        *self == TrimSpace::Model
    }
}

/// The continuity of an N-sided fill's inner seams (format version 61).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum InnerSeams {
    #[default]
    Tangent,
    Curvature,
}

impl InnerSeams {
    fn is_tangent(&self) -> bool {
        *self == InnerSeams::Tangent
    }
}

fn all_free(holds: &[EdgeHold]) -> bool {
    holds.iter().all(EdgeHold::is_free)
}

/// A rail of a developable (format version 39).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum Rail {
    Sketch(u64),
    Edges(Vec<Name>),
}

/// How a sweep along two rails scales its profile.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum SweepScale {
    #[default]
    Uniform,
    Width,
}

impl SweepScale {
    fn is_uniform(&self) -> bool {
        *self == SweepScale::Uniform
    }
}

/// How an offset profile goes round a corner where its curves part.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum OffsetCorners {
    #[default]
    Round,
    Sharp,
}

impl OffsetCorners {
    fn is_round(&self) -> bool {
        *self == OffsetCorners::Round
    }
}

/// Where the layer of a `thicken` lies against its faces.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ThickenSide {
    Outside,
    Inside,
    Both,
}

/// Where a plate's material lies against its faces.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum PlateSide {
    In,
    Out,
    Mid,
}

/// How a plate ends along an edge.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum JointKind {
    Square,
    Bevel,
    Mitre,
    Touch,
    Over,
    Under,
    Onto,
}

/// The joint of a plate along one edge.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PlateJoint {
    pub edge: Name,
    pub kind: JointKind,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub with: Option<Name>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thickness: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub side: Option<PlateSide>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub angle: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub onto: Option<PlaneRef>,
}

/// The size of a thread: a designation of ISO 261 (`"M10"`), or the
/// nominal diameter as an expression of a length (`{"diameter": "d"}`).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum ThreadSize {
    Designation(String),
    Diameter(ThreadDiameter),
}

/// A thread's nominal diameter, an expression of a length.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ThreadDiameter {
    pub diameter: String,
}

/// How far a chamfer cuts the two faces of an edge back: expressions.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "camelCase", deny_unknown_fields)]
pub enum ChamferSize {
    Equal { distance: String },
    TwoDistances { distance: String, second: String },
    DistanceAngle { distance: String, angle: String },
}

/// How a datum axis is placed: through two points, along the straight
/// edge between two faces, the axis of a cylinder, cone or torus face,
/// or the line two planes meet in.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "camelCase", deny_unknown_fields)]
pub enum AxisBy {
    TwoPoints { points: [PointRef; 2] },
    Edge { between: [Name; 2] },
    Face { face: Name },
    TwoPlanes { planes: [PlaneRef; 2] },
}

/// Where a helix starts: at a radius from its axis, or at a point.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "camelCase", deny_unknown_fields)]
pub enum HelixStart {
    Radius { radius: String },
    Point { point: PointRef },
}

/// How far a helix goes: a number of turns, or a height along its axis.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "camelCase", deny_unknown_fields)]
pub enum HelixExtent {
    Turns { turns: String },
    Height { height: String },
}

/// How a datum plane is placed: `from` moved by `distance` along its
/// normal; `from` turned by `angle` about `about`, through that axis; or
/// through three points.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "camelCase", deny_unknown_fields)]
pub enum PlaneBy {
    Offset {
        from: PlaneRef,
        distance: String,
    },
    Angle {
        from: PlaneRef,
        about: AxisRef,
        angle: String,
    },
    ThreePoints {
        points: [PointRef; 3],
    },
}

/// A plane a datum is placed relative to: a base plane, a flat face by
/// its persistent name, or a datum plane by the id of its feature.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "camelCase", deny_unknown_fields)]
pub enum PlaneRef {
    World { plane: WorldPlane },
    Face { face: Name },
    Datum { feature: u64 },
}

/// One plane of a plane cut (format version 78): its `id` in the feature
/// (from 1, never given to another plane of it), how it is given, how far
/// it is moved along its normal (an expression of a length) and the side
/// of it that is kept. Every field is always written.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CutPlane {
    pub id: u32,
    pub by: CutPlaneBy,
    pub offset: String,
    pub side: CutSide,
}

/// How a plane of a plane cut is given: a base plane, a flat face or a
/// datum plane (`plane`), or the plane through `point` (three expressions
/// of lengths) square to `normal` (three expressions, plain numbers or
/// lengths).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "camelCase", deny_unknown_fields)]
pub enum CutPlaneBy {
    Plane {
        plane: PlaneRef,
    },
    PointNormal {
        point: [String; 3],
        normal: [String; 3],
    },
}

/// The side of a plane a plane cut keeps: `below`, the side the normal
/// points away from, or `above`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum CutSide {
    Below,
    Above,
}

/// A straight line a datum is placed relative to: an axis of the world,
/// the straight edge between two faces of one body, or a datum axis by
/// the id of its feature.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "camelCase", deny_unknown_fields)]
pub enum AxisRef {
    World { axis: WorldAxis },
    Edge { between: [Name; 2] },
    Datum { feature: u64 },
}

/// A point a datum is placed relative to: coordinates (three
/// expressions), a vertex by its persistent name, the centre of the
/// circular edge between two faces of one body, or a datum point by the
/// id of its feature.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "camelCase", deny_unknown_fields)]
pub enum PointRef {
    At { position: [String; 3] },
    Vertex { vertex: Name },
    Center { between: [Name; 2] },
    Datum { feature: u64 },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum WorldAxis {
    X,
    Y,
    Z,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum BooleanOp {
    Union,
    Subtract,
    Intersect,
    /// Format 59: two sheets sewn along the edges they share.
    Sew,
}

/// One profile of a loft: the sketch by the id of its feature, and the
/// curve of it the loop starts with (an entity id), when one is given.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LoftSection {
    pub sketch: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start: Option<u64>,
}

/// The axis of a revolution: the sketch's x or y axis, one of its lines
/// by entity id, or a datum axis by the id of its feature.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "camelCase", deny_unknown_fields)]
pub enum RevolveAxis {
    X,
    Y,
    Line { entity: u64 },
    Datum { axis: u64 },
}

/// Where the instances of a pattern go: instance `i` is the source moved
/// `i` steps.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "camelCase", deny_unknown_fields)]
pub enum PatternLayout {
    Linear {
        step: [String; 3],
    },
    Circular {
        point: [String; 3],
        axis: [String; 3],
        angle: String,
        /// The id of a datum axis to turn about instead; `point` and
        /// `axis` are then kept, unused. Written only when set.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        about: Option<u64>,
        /// A screw: the length each instance is moved along the axis
        /// beyond its turn (an expression). Written only when set.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        step: Option<String>,
    },
}

/// What a sketch lies on. (Declared after [`FeatureKind`], which uses it.)
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "camelCase", deny_unknown_fields)]
pub enum SketchPlane {
    /// A plane through the world origin, moved by `offset` (an expression)
    /// along its normal.
    World { plane: WorldPlane, offset: String },
    /// A flat face of a body made earlier in the history, moved by
    /// `offset` along the face's outward normal; `x_axis`, a world
    /// direction its x axis is turned to (absent: the face's own axes).
    Face {
        face: Name,
        offset: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        x_axis: Option<[String; 3]>,
    },
    /// A datum plane, by the id of its feature, moved by `offset` along
    /// its normal.
    Datum { plane: u64, offset: String },
}

/// Where an extrusion ends: at its `distance`, past everything built
/// before it, or on the surface of a face.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "camelCase", deny_unknown_fields)]
pub enum ExtrudeEnd {
    // With braces: serde lets a variant without them take any field.
    Distance {},
    ThroughAll {},
    UpToFace {
        face: Name,
    },
    /// Wrapped onto a cylinder's or a cone's face (format version 55).
    Wrap {
        face: Name,
    },
}

impl Default for ExtrudeEnd {
    fn default() -> Self {
        ExtrudeEnd::Distance {}
    }
}

impl ExtrudeEnd {
    fn is_distance(&self) -> bool {
        matches!(self, ExtrudeEnd::Distance {})
    }
}

/// The persistent name of a face, edge or vertex: the feature that made
/// it, the part it plays, and the ids of the input entities it came from
/// (for an extrusion, sketch entity ids).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Name {
    pub feature: u64,
    pub role: NameRole,
    pub sources: Vec<u64>,
    /// For a `copy`: the name of the entity it is the image of. Absent for
    /// every other role.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub of: Option<Box<Name>>,
    /// For a `between` (an edge) and a `corner` (a vertex) that lists
    /// any: the faces it is named by. Absent for every other role.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub faces: Option<Box<NameFaces>>,
}

/// One edge a chamfer or a fillet refers to: the two faces it lies
/// between, which means every edge between them (`[face, face]`, every
/// format version), or one edge by its own name (`{"edge": name}`, with
/// `"first": face` when a face is given with it; format version 70).
/// Read strictly: a list of exactly two names, or an object of those two
/// fields, nothing else.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
#[serde(untagged)]
pub enum EdgeRef {
    Faces([Name; 2]),
    Edge(NamedEdge),
}

/// One edge by its own name, and the face of it a chamfer's first
/// distance is measured along when one is given.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NamedEdge {
    pub edge: Name,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub first: Option<Name>,
}

impl<'de> Deserialize<'de> for EdgeRef {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct Visitor;
        impl<'de> serde::de::Visitor<'de> for Visitor {
            type Value = EdgeRef;

            fn expecting(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
                f.write_str("two face names, or {\"edge\": name, \"first\": face name}")
            }

            fn visit_seq<A: serde::de::SeqAccess<'de>>(self, seq: A) -> Result<EdgeRef, A::Error> {
                <[Name; 2]>::deserialize(serde::de::value::SeqAccessDeserializer::new(seq))
                    .map(EdgeRef::Faces)
            }

            fn visit_map<A: serde::de::MapAccess<'de>>(self, map: A) -> Result<EdgeRef, A::Error> {
                NamedEdge::deserialize(serde::de::value::MapAccessDeserializer::new(map))
                    .map(EdgeRef::Edge)
            }
        }
        deserializer.deserialize_any(Visitor)
    }
}

/// One end of a filleted edge where the fillet fades (format version
/// 76): at the vertex `at`, over the length `over` along the edge, ending
/// in a point `back` short of the vertex (absent: at the vertex itself).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FilletFade {
    pub at: Name,
    pub over: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub back: Option<String>,
}

/// The faces an edge or a vertex is named by.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NameFaces {
    /// The names of the faces of the feature's body it lies on.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub on: Vec<Name>,
    /// When several lie on the same faces: the names of the faces near it
    /// that tell it apart.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub near: Vec<Name>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum NameRole {
    StartCap,
    EndCap,
    Side,
    StartEdge,
    EndEdge,
    LateralEdge,
    StartVertex,
    EndVertex,
    /// The image of an entity of another body; `sources` is the instance.
    Copy,
    /// One of several entities the name in `of` would name at once (the
    /// faces a spline sweeps when it is cut into pieces or turned a full
    /// turn); `sources` is its number, from 1.
    Piece,
    /// An entity of a primitive; `sources` is its number.
    Face,
    Edge,
    Vertex,
    /// An edge by the faces it lies between (`faces`); `sources` is empty
    /// or the one number that tells it from others between the same faces.
    Between,
    /// A vertex by the faces that meet in it (`faces`).
    Corner,
    /// The face a chamfer puts in the place of an edge; `sources` is the
    /// place of the edge in the chamfer's list and, when that reference
    /// gave several edges, which of them.
    Chamfer,
    /// The flat face where three chamfers meet; `sources` are the places
    /// of the three edges in the chamfer's list.
    ChamferCorner,
    /// The face a fillet puts in the place of an edge; `sources` as for
    /// `chamfer`.
    Fillet,
    /// The piece of a ball where three fillets meet; `sources` as for
    /// `chamferCorner`.
    FilletCorner,
    /// A face of the groove of a thread; `sources` is one plain number:
    /// 0 the root, 1 and 2 the flanks (format version 13).
    Thread,
    /// The face a plate ends on along an edge of its sheet; `sources` is
    /// one plain number (the hash of the edge's name), followed by the
    /// sheet's face.
    Rim,
    /// A face of a tip; `sources` is one plain number, 0, followed by the
    /// side face it continues (format version 73).
    Tip,
    /// The face a plane of a plane cut leaves; `sources` is one plain
    /// number, the plane's id in that feature (format version 78).
    Cut,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum WorldPlane {
    Xy,
    Yz,
    Zx,
}

/// Where an image point lay in the stored solution of its sketch, and the
/// numbers of the map that put it there.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImagePlace {
    pub entity: u64,
    pub at: [f64; 2],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub map: Option<PlaceMap>,
}

/// `{"type": "shift", "offset": [x, y]}`, `{"type": "chain", "k": 2}` or
/// `{"type": "turn", "angle": 1.047, "at": [x, y]}` (radians).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "camelCase", deny_unknown_fields)]
pub enum PlaceMap {
    Shift { offset: [f64; 2] },
    Chain { k: f64 },
    Turn { angle: f64, at: [f64; 2] },
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SketchEntity {
    /// Unique within the sketch, never reused.
    pub id: u64,
    /// Always written; absent means not construction geometry.
    #[serde(default)]
    pub construction: bool,
    pub geometry: SketchGeometry,
}

fn first_pattern_id() -> u64 {
    1
}

fn is_first_pattern_id(id: &u64) -> bool {
    *id == 1
}

/// A pattern inside a sketch (format version 18): its seed entities, the
/// number of instances (an expression) and how they lie. The instances
/// are not stored; they are made from the solved seed.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SketchPattern {
    /// Unique within the sketch, never reused.
    pub id: u64,
    pub seed: Vec<u64>,
    pub count: String,
    pub layout: SketchPatternLayout,
    /// The patterns repeated whole as part of the seed (format version
    /// 21): a pattern of a pattern. Absent means none.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub patterns: Vec<u64>,
    /// The instances of the pattern's own level left out (format version
    /// 21), in ascending order. Absent means none.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub skip: Vec<InstanceIndex>,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "camelCase", deny_unknown_fields)]
pub enum SketchPatternLayout {
    /// Instance `k` moved by `k * step`; a grid adds rows by `second`.
    Linear {
        step: [String; 2],
        #[serde(default, skip_serializing_if = "Option::is_none")]
        second: Option<SecondDirection>,
    },
    /// A run of contour from point `from` to point `to`, repeated end to
    /// start.
    Chain { from: u64, to: u64 },
    /// Instance `k` turned by `k * angle` about `center`; with `chain` a
    /// ring of runs from the first point to the second.
    Circular {
        center: CenterRef,
        angle: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        chain: Option<[u64; 2]>,
    },
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SecondDirection {
    pub step: [String; 2],
    pub count: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "camelCase", deny_unknown_fields)]
pub enum CenterRef {
    Point { point: u64 },
    At { at: [String; 2] },
}

/// Which instance an image point is in: `{"at": 3}`, `{"grid": [2, 4]}`
/// or `"last"`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub enum InstanceIndex {
    At(u32),
    Grid([u32; 2]),
    Last,
}

/// Lines, circles, arcs and splines refer to point entities by id.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "camelCase", deny_unknown_fields)]
pub enum SketchGeometry {
    Point {
        x: f64,
        y: f64,
    },
    Line {
        start: u64,
        end: u64,
    },
    Circle {
        center: u64,
        radius: f64,
    },
    /// Counter-clockwise from `start` to `end`.
    Arc {
        center: u64,
        start: u64,
        end: u64,
    },
    /// A polynomial B-spline on clamped uniform knots: its control points
    /// in order (format version 6). `periodic` (format 69): closed and kept
    /// smooth where it closes; written only when true.
    Spline {
        degree: u32,
        control: Vec<u64>,
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        periodic: bool,
    },
    /// The image of seed point `of` in instance `index` of pattern
    /// `pattern` (format version 18): no coordinates of its own. From
    /// version 21 `of` may be an image point of a pattern in `pattern`'s
    /// seed (an image of an image: `e8[last][last]`).
    Image {
        of: u64,
        pattern: u64,
        index: InstanceIndex,
    },
    /// A curve given by formulas (format version 35): the point (`x`(t),
    /// `y`(t)) for `t` from `from` to `to`, ending on the points `start`
    /// and `end` (one point for a closed curve). Fitted at every
    /// regeneration; nothing of the fit is stored.
    Formula {
        x: String,
        y: String,
        from: String,
        to: String,
        start: u64,
        end: u64,
    },
    /// A B-spline through the points `through`, fitted again at every
    /// regeneration (format version 35). `spacing` (format 71): the
    /// parameters it takes its points at, `"chord"`; written only when not
    /// `"greville"`, which an older file means.
    Interpolated {
        degree: u32,
        through: Vec<u64>,
        #[serde(default, skip_serializing_if = "SplineSpacing::is_greville")]
        spacing: SplineSpacing,
    },
    /// A text (format version 55): a template with formulas in braces, a
    /// font, a size and the point `at` it is anchored at; laid out at
    /// every regeneration, nothing of the layout is stored.
    #[serde(rename_all = "camelCase")]
    Text {
        text: String,
        font: String,
        size: String,
        #[serde(default)]
        size_of: TextSizeOf,
        at: u64,
        #[serde(default)]
        anchor: TextAnchor,
        #[serde(default)]
        align: TextAlign,
        #[serde(default = "zero_expr")]
        rotation: String,
        #[serde(default = "one_expr")]
        line_spacing: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        width: Option<String>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        path: Option<TextPath>,
    },
}

/// Where the points of a grid surface come from (format version 72;
/// `craft3d_doc::GridPoints`), tagged with `"from"`: `given`, rows of
/// points of three expressions each; or `table`, the heights of a regular
/// grid read from the table `table`, its first point at `origin`, `step`
/// apart along x and y, each height times `factor`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "from", rename_all = "camelCase", deny_unknown_fields)]
pub enum GridPoints {
    Given {
        rows: Vec<Vec<[String; 3]>>,
    },
    Table {
        table: String,
        origin: [String; 3],
        step: [String; 2],
        factor: String,
    },
}

/// The parameters a grid surface takes its points at (format version 72;
/// `craft3d_doc::GridSpacing`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum GridSpacing {
    Greville,
    Chord,
    Even,
}

/// The parameters a spline through points takes its points at (format
/// version 71; `craft3d_doc::SplineSpacing`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum SplineSpacing {
    /// Uniform knots, each point at its control point's Greville abscissa:
    /// every live spline of a file before version 71.
    #[default]
    Greville,
    Chord,
}

impl SplineSpacing {
    fn is_greville(&self) -> bool {
        *self == SplineSpacing::Greville
    }
}

fn zero_expr() -> String {
    "0".to_string()
}

fn one_expr() -> String {
    "1".to_string()
}

/// What a text's size measures (format version 55).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum TextSizeOf {
    #[default]
    Cap,
    Em,
}

/// Which line of a text sits on its point (format version 55).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum TextAnchor {
    #[default]
    Baseline,
    Top,
    Middle,
    Bottom,
}

/// How a text's lines sit against its point (format version 55).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum TextAlign {
    #[default]
    Left,
    Center,
    Right,
}

/// Which side of its curve a text stands on (format version 55).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum TextSide {
    #[default]
    Left,
    Right,
}

/// A text along a curve of its sketch (format version 55).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TextPath {
    pub curve: u64,
    #[serde(default = "zero_expr")]
    pub start: String,
    #[serde(default = "zero_expr")]
    pub offset: String,
    #[serde(default)]
    pub side: TextSide,
    #[serde(default)]
    pub reversed: bool,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SketchConstraint {
    /// Unique within the sketch, never reused.
    pub id: u64,
    pub kind: SketchConstraintKind,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum DistanceDirection {
    #[default]
    Direct,
    Horizontal,
    Vertical,
}

/// A constraint, tagged with `"type"`. The other fields are entity ids,
/// except `value` (an expression) and `direction`.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "camelCase", deny_unknown_fields)]
pub enum SketchConstraintKind {
    Coincident {
        a: u64,
        b: u64,
    },
    PointOn {
        point: u64,
        curve: u64,
    },
    /// `b` is null for a line, a second point otherwise.
    Horizontal {
        a: u64,
        b: Option<u64>,
    },
    Vertical {
        a: u64,
        b: Option<u64>,
    },
    Parallel {
        a: u64,
        b: u64,
    },
    Perpendicular {
        a: u64,
        b: u64,
    },
    Tangent {
        a: u64,
        b: u64,
    },
    Equal {
        a: u64,
        b: u64,
    },
    Concentric {
        a: u64,
        b: u64,
    },
    Symmetric {
        a: u64,
        b: u64,
        about: u64,
    },
    Midpoint {
        point: u64,
        line: u64,
    },
    Fixed {
        point: u64,
    },
    /// The point's signed x coordinate in the sketch (format 29).
    X {
        point: u64,
        value: String,
    },
    /// The point's signed y coordinate in the sketch (format 29).
    Y {
        point: u64,
        value: String,
    },
    /// `b` is null for the length of line `a`.
    Distance {
        a: u64,
        b: Option<u64>,
        #[serde(default)]
        direction: DistanceDirection,
        value: String,
    },
    Angle {
        a: u64,
        b: u64,
        value: String,
    },
    Radius {
        curve: u64,
        value: String,
    },
    Diameter {
        curve: u64,
        value: String,
    },
}
