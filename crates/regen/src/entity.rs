//! Names for the edges and vertices of a body the kernel put together
//! out of other bodies: a boolean, a pattern whose instances are joined.
//!
//! Such a body's faces have names (each is a face, or a piece of one, of
//! an operand). Its edges and vertices are named by those: an edge by the
//! faces it lies between, a vertex by the faces that meet in it
//! (`F7:between[a,b]`, `F7:corner[a,b,c]`). That is what an edge or a
//! corner *is* to someone who points at it, it needs nothing from the
//! kernel but the body, and it does not depend on the order in which the
//! kernel made the entities.
//!
//! Several entities can lie on the same faces (the two halves of an edge
//! a slot cut through, the two points where an edge enters and leaves a
//! hole). Then none of them gets the bare name, and each also says which
//! other faces are near it (`F7:between[a,b|c]`): the faces at the
//! vertices one edge away, or as many edges away (up to
//! [`MAX_NEAR_HOPS`]) as it takes to tell all of them apart. Entities
//! that even that does not tell apart (two concentric circles in which a
//! torus cuts a plane) are numbered in the order of where they lie in
//! space (`F7:between[a,b|c](1)`). Such a number says where the entity
//! lies, not how it was made, so an edit can move it to another entity
//! without any failure; so can a face the name lists that is itself
//! numbered by place (a blend's `fillet(0,1)`), and a plate's rim, whose
//! name hashes an edge name that may be. docs/design/names.md › *Which
//! parts of a name are proven to be identity* lists the kinds proven not
//! to move, and `craft3d_doc::identity::unproven` finds a part of any
//! other kind.
//!
//! An entity an operand already had also keeps the name the primitive or
//! the sweep that first made it gave it, as a copy and as an alias
//! (`F7:copy(0)/F1:vertex(3)`), when it is the only one of the result
//! that came from it.

use crate::Names;
use craft3d_doc::{FeatureId, MAX_NAME_FACES, NameRole, PersistentName};
use craft3d_math::Vec3;
use craft3d_topo::Body;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

/// How many edges away from an edge or a vertex the faces are looked at
/// that tell it from the others on the same faces.
pub(crate) const MAX_NEAR_HOPS: usize = 4;

/// Most vertices looked at around one edge or vertex for the faces near
/// it: a bound on the work in a body with very many entities on the same
/// faces.
const MAX_NEAR_VERTICES: usize = 4096;

/// The names of the edges and of the vertices of one body, in the form
/// that takes the least room; a name is made when it is asked for
/// ([`Names::edge_name`]). What is stored is a function of the body and
/// of the names of its faces ([`ByFaces`]), or of the names of the body
/// the entities are copies of (`Copied`), so equal stored forms give
/// equal names. A body of a thousand faces has thousands of edges and
/// vertices, and a name by faces written out is hundreds of bytes: stored
/// as such, the names of a body cost six times the body (2026-10-19).
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum Entities {
    /// Each name as it is: a primitive's or a sweep's, by where the
    /// entity came from; with, per edge that has them, the other names it
    /// answers to (a revolve's piece of an edge cut in pieces on one curve
    /// answers to the first piece's name: `craft3d_kernel::revolve`).
    Listed {
        edges: Vec<PersistentName>,
        vertices: Vec<PersistentName>,
        edge_aliases: BTreeMap<usize, Vec<PersistentName>>,
    },
    /// By the faces they lie on, with the names each kept from the body
    /// it came from.
    ByFaces(Box<ByFaces>),
    /// The copies, in `feature`, of the entities of other bodies: for
    /// each instance in order, every entity of its source in the
    /// source's order. Each instance is listed with what its source's
    /// entities are called, shared with that source's result.
    Copied {
        feature: FeatureId,
        instances: Vec<(u64, Arc<Names>)>,
        /// Where each instance's edges start, with the total at the end;
        /// the same for its vertices.
        edge_starts: Vec<usize>,
        vertex_starts: Vec<usize>,
    },
    /// Some of the entities of one other body, each the copy in instance
    /// 0 of `feature` of the entity of `source` it is: edge `i` of this
    /// body is edge `edges[i]` of the source (a split: the entities of one
    /// lump). Listed with what the source's entities are called, shared
    /// with that source's result.
    Picked {
        feature: FeatureId,
        source: Arc<Names>,
        edges: Vec<usize>,
        vertices: Vec<usize>,
    },
    /// Let go of with the body, to stay within the cache's budget
    /// ([`crate::RegenCache::set_body_budget`]): only how many there were.
    /// Derived again with the body when a feature built from it needs
    /// them.
    Dropped { edges: usize, vertices: usize },
}

impl Default for Entities {
    fn default() -> Self {
        Entities::Listed {
            edges: Vec::new(),
            vertices: Vec::new(),
            edge_aliases: BTreeMap::new(),
        }
    }
}

/// Edges and vertices named by their faces: each as the ranks, among the
/// distinct names of the faces, of the faces it lies on and of those
/// near it, and its number when only that tells it apart.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct ByFaces {
    feature: FeatureId,
    /// Per rank (the distinct names of the faces, in their order) a face
    /// that has that name.
    ranked: Vec<u32>,
    /// The ranks every item lists, one item after the other: the faces
    /// it is on, then those near it.
    ranks: Vec<u32>,
    edges: Vec<Item>,
    vertices: Vec<Item>,
    pub(crate) edge_aliases: Aliases,
    pub(crate) vertex_aliases: Aliases,
    /// Per edge, the instance and the edge of that instance's source it
    /// is, or is a piece of, when the kernel says so ([`kept_word`]): what
    /// a name of the source's edge is followed by into this body
    /// (`crate::follow`). Empty when no edge came from another body.
    pub(crate) edge_from: Vec<u64>,
}

/// An edge's instance and the edge of that instance's source it came
/// from, in one word of 8 bytes: the instance in the high half, the edge
/// in the low one; [`NOT_KEPT`] when the kernel says it came from nowhere,
/// or when either number does not fit its half (the edge then cannot be
/// followed into this body, and following it fails, never lands
/// elsewhere).
pub(crate) fn kept_word(kept: Option<(u64, usize)>) -> u64 {
    kept.and_then(|(instance, edge)| {
        let instance = u32::try_from(instance).ok().filter(|i| *i != u32::MAX)?;
        let edge = u32::try_from(edge).ok()?;
        Some((u64::from(instance) << 32) | u64::from(edge))
    })
    .unwrap_or(NOT_KEPT)
}

/// The word of an edge the kernel says came from nowhere.
pub(crate) const NOT_KEPT: u64 = u64::MAX;

/// One edge or vertex as it is named: where its ranks are.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Item {
    /// Where its ranks start in `ByFaces::ranks`.
    start: u32,
    /// How many of them are the faces it is on, and how many those near
    /// it.
    on: u16,
    near: u16,
    number: Option<u64>,
}

/// Per entity, the names it kept from the bodies it came from: all of
/// them in entity order, and where each entity's end.
#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub(crate) struct Aliases {
    names: Vec<PersistentName>,
    /// Per entity, where its names end in `names`.
    ends: Vec<u32>,
}

impl Aliases {
    /// The lists of `map` for entities `0..count`.
    pub(crate) fn from_map(
        map: &BTreeMap<usize, Vec<PersistentName>>,
        count: usize,
    ) -> Result<Self, String> {
        let mut out = Aliases {
            names: Vec::new(),
            ends: Vec::with_capacity(count),
        };
        for index in 0..count {
            if let Some(list) = map.get(&index) {
                out.names.extend(list.iter().cloned());
            }
            out.ends
                .push(u32::try_from(out.names.len()).map_err(|_| TOO_MANY.to_string())?);
        }
        Ok(out)
    }

    /// The names entity `index` kept.
    pub(crate) fn of(&self, index: usize) -> &[PersistentName] {
        let end = self.ends.get(index).copied().unwrap_or(0) as usize;
        let start = match index.checked_sub(1) {
            Some(before) => self.ends.get(before).copied().unwrap_or(0) as usize,
            None => 0,
        };
        self.names.get(start..end).unwrap_or(&[])
    }
}

impl ByFaces {
    pub(crate) fn edge_count(&self) -> usize {
        self.edges.len()
    }

    pub(crate) fn vertex_count(&self) -> usize {
        self.vertices.len()
    }

    /// The names of the faces at ranks `from..from + count` of `ranks`,
    /// among `faces` (the names of this body's faces): ascending, as a
    /// name lists them.
    fn listed(&self, faces: &[PersistentName], from: u32, count: u16) -> Vec<PersistentName> {
        let from = from as usize;
        self.ranks
            .get(from..from.saturating_add(usize::from(count)))
            .unwrap_or(&[])
            .iter()
            .filter_map(|rank| self.ranked.get(*rank as usize))
            .filter_map(|face| faces.get(*face as usize))
            .cloned()
            .collect()
    }

    fn name(
        &self,
        faces: &[PersistentName],
        item: &Item,
        make: fn(
            FeatureId,
            Vec<PersistentName>,
            Vec<PersistentName>,
            Option<u64>,
        ) -> PersistentName,
    ) -> PersistentName {
        let on = self.listed(faces, item.start, item.on);
        let near = self.listed(
            faces,
            item.start.saturating_add(u32::from(item.on)),
            item.near,
        );
        make(self.feature, on, near, item.number)
    }

    /// The name of edge `edge` of a body whose faces are called `faces`.
    pub(crate) fn edge(&self, faces: &[PersistentName], edge: usize) -> Option<PersistentName> {
        self.edges
            .get(edge)
            .map(|item| self.name(faces, item, PersistentName::between))
    }

    /// The name of vertex `vertex`.
    pub(crate) fn vertex(&self, faces: &[PersistentName], vertex: usize) -> Option<PersistentName> {
        self.vertices
            .get(vertex)
            .map(|item| self.name(faces, item, PersistentName::corner))
    }

    /// Whether `item` is called `name` (a name of role `role` of this
    /// feature, listing the faces the item does), without making the
    /// name: the lists are compared face by face.
    fn is(
        &self,
        faces: &[PersistentName],
        item: &Item,
        name: &PersistentName,
        role: NameRole,
    ) -> bool {
        if name.feature != self.feature || name.role != role || name.of.is_some() {
            return false;
        }
        if name.sources.as_slice() != item.number.as_slice() {
            return false;
        }
        let lists = |from: u32, count: u16| {
            let from = from as usize;
            self.ranks
                .get(from..from.saturating_add(usize::from(count)))
                .unwrap_or(&[])
                .iter()
                .map(|rank| {
                    self.ranked
                        .get(*rank as usize)
                        .and_then(|face| faces.get(*face as usize))
                })
        };
        let same = |listed: &[PersistentName], from: u32, count: u16| {
            listed.len() == usize::from(count)
                && listed
                    .iter()
                    .zip(lists(from, count))
                    .all(|(a, b)| Some(a) == b)
        };
        same(name.faces(), item.start, item.on)
            && same(
                name.near(),
                item.start.saturating_add(u32::from(item.on)),
                item.near,
            )
    }

    /// The edges the kernel kept of edge `edge` of the source of an
    /// instance `from` accepts, in the body's order: one when the edge
    /// went on whole or shortened, several when it was cut in pieces or
    /// copied into several instances, none when it is gone.
    pub(crate) fn edges_kept_from(&self, edge: usize, from: impl Fn(u64) -> bool) -> Vec<usize> {
        self.edge_from
            .iter()
            .enumerate()
            .filter(|(_, word)| **word != NOT_KEPT)
            .filter_map(|(index, word)| {
                let (instance, there) = (word >> 32, word & 0xFFFF_FFFF);
                (there as usize == edge && from(instance)).then_some(index)
            })
            .collect()
    }

    /// The edge called `name`, by its own name.
    pub(crate) fn edge_named(
        &self,
        faces: &[PersistentName],
        name: &PersistentName,
    ) -> Option<usize> {
        self.edges
            .iter()
            .position(|item| self.is(faces, item, name, NameRole::Between))
    }

    /// The vertex called `name`, by its own name.
    pub(crate) fn vertex_named(
        &self,
        faces: &[PersistentName],
        name: &PersistentName,
    ) -> Option<usize> {
        self.vertices
            .iter()
            .position(|item| self.is(faces, item, name, NameRole::Corner))
    }

    /// Writes the faces `near` (by their index among this body's faces,
    /// whose names are `faces`) into the name of vertex `index` (`vertex`)
    /// or of edge `index` as faces near it, beside those it lists already
    /// and without those it lies on: its name then says them whether or
    /// not another entity lies on the same faces (a fillet's tip short of
    /// its vertex, by the end it belongs to: `crate::fillet`). Nothing
    /// changes where they are listed already, or where the name would
    /// list more faces than a name may.
    pub(crate) fn add_near(
        &mut self,
        vertex: bool,
        index: usize,
        near: &[usize],
        faces: &[PersistentName],
    ) -> Result<(), String> {
        let items = if vertex { &self.vertices } else { &self.edges };
        let Some(item) = items.get(index).copied() else {
            return Ok(());
        };
        let start = item.start as usize;
        let on_end = start.saturating_add(usize::from(item.on));
        let near_end = on_end.saturating_add(usize::from(item.near));
        let on: Vec<u32> = self.ranks.get(start..on_end).unwrap_or(&[]).to_vec();
        let mut listed: BTreeSet<u32> = self
            .ranks
            .get(on_end..near_end)
            .unwrap_or(&[])
            .iter()
            .copied()
            .collect();
        let before = listed.len();
        for face in near {
            let Some(name) = faces.get(*face) else {
                continue;
            };
            // The rank of the face's name: where a face of that name is
            // in `ranked`.
            let rank = self
                .ranked
                .iter()
                .position(|f| faces.get(*f as usize) == Some(name))
                .and_then(|r| u32::try_from(r).ok());
            if let Some(rank) = rank
                && !on.contains(&rank)
            {
                listed.insert(rank);
            }
        }
        if listed.len() == before || on.len().saturating_add(listed.len()) > MAX_NAME_FACES {
            return Ok(());
        }
        let start = u32::try_from(self.ranks.len()).map_err(|_| TOO_MANY.to_string())?;
        let near_count = u16::try_from(listed.len()).map_err(|_| TOO_MANY.to_string())?;
        self.ranks.extend_from_slice(&on);
        self.ranks.extend(listed);
        let items = if vertex {
            &mut self.vertices
        } else {
            &mut self.edges
        };
        if let Some(slot) = items.get_mut(index) {
            *slot = Item {
                start,
                on: item.on,
                near: near_count,
                number: item.number,
            };
        }
        Ok(())
    }
}

/// One edge or vertex as it is told from the others.
struct Candidate {
    /// The faces it lies on, as ranks of their names, ascending; an edge
    /// has one per side, so a seam has its face twice.
    on: Vec<u32>,
    /// Its vertices: the vertex itself, or the ends of the edge.
    ends: Vec<u32>,
    /// Where it lies: the vertex, or the middle of the edge.
    at: Vec3,
}

/// The vertices of a body, as far as telling entities apart needs them.
struct Around {
    /// Per vertex, the ranks of the faces that meet in it.
    faces: Vec<BTreeSet<u32>>,
    /// Per vertex, the vertices at the other ends of its edges.
    next: Vec<Vec<u32>>,
}

impl Around {
    /// The faces at the vertices within `hops` edges of `item`'s own,
    /// without the faces it lies on: ascending, without repeats.
    fn near(&self, item: &Candidate, hops: usize) -> Vec<u32> {
        let mut seen: BTreeSet<u32> = item.ends.iter().copied().collect();
        let mut rim: Vec<u32> = item.ends.clone();
        for _ in 0..hops {
            let mut reached = Vec::new();
            for vertex in &rim {
                for other in self.next.get(*vertex as usize).into_iter().flatten() {
                    if seen.len() < MAX_NEAR_VERTICES && seen.insert(*other) {
                        reached.push(*other);
                    }
                }
            }
            rim = reached;
        }
        let mut faces = BTreeSet::new();
        for vertex in seen {
            if let Some(there) = self.faces.get(vertex as usize) {
                faces.extend(there.iter().copied().filter(|rank| !item.on.contains(rank)));
            }
        }
        // A name is kept one that can be written; entities that the cut
        // makes alike are told apart as any others are.
        faces
            .into_iter()
            .take(MAX_NAME_FACES.saturating_sub(item.on.len()))
            .collect()
    }
}

/// Sorts `items` (index and position) by where they lie: by x, those
/// with one x by y, those with one y by z. Two coordinates are one when
/// they are within `tolerance` of each other or joined by a row of such
/// steps, so rounding in the last digits cannot change the order; what
/// lies in one place keeps the order of its indices.
pub(crate) fn sort_in_space(items: &mut [(usize, Vec3)], tolerance: f64, axis: usize) {
    let coordinate = |p: Vec3| match axis {
        0 => p.x,
        1 => p.y,
        _ => p.z,
    };
    items.sort_by(|a, b| {
        coordinate(a.1)
            .total_cmp(&coordinate(b.1))
            .then(a.0.cmp(&b.0))
    });
    if axis >= 2 {
        return;
    }
    let mut from = 0;
    while from < items.len() {
        let mut to = from.saturating_add(1);
        while let (Some(before), Some(here)) = (items.get(to.saturating_sub(1)), items.get(to)) {
            // Not-a-number compares as apart: such a body does not pass
            // the check anyway.
            if (coordinate(here.1) - coordinate(before.1)).abs() <= tolerance {
                to = to.saturating_add(1);
            } else {
                break;
            }
        }
        if let Some(run) = items.get_mut(from..to)
            && run.len() > 1
        {
            sort_in_space(run, tolerance, axis.saturating_add(1));
        }
        from = to;
    }
}

/// Names `items`, each by what it lies on, with as much more as it takes
/// to tell it from the others: each as the ranks it lists, put into
/// `ranks`, and its number. `reach` is how many edges away the faces
/// near an item are looked at first: none for an edge (the faces at its
/// own ends), one for a vertex.
fn named(
    items: &[Candidate],
    around: &Around,
    reach: usize,
    tolerance: f64,
    ranks: &mut Vec<u32>,
) -> Result<Vec<Item>, String> {
    let mut names: Vec<Option<Item>> = vec![None; items.len()];
    let mut put = |index: usize, on: &[u32], near: &[u32], number: Option<u64>| {
        // Never silently another name: a body too big to name is an
        // error (none fits in memory; the caps are for hostile input).
        let start = u32::try_from(ranks.len()).map_err(|_| TOO_MANY.to_string())?;
        let on_count = u16::try_from(on.len()).map_err(|_| TOO_MANY.to_string())?;
        let near_count = u16::try_from(near.len()).map_err(|_| TOO_MANY.to_string())?;
        ranks.extend_from_slice(on);
        ranks.extend_from_slice(near);
        if let Some(slot) = names.get_mut(index) {
            *slot = Some(Item {
                start,
                on: on_count,
                near: near_count,
                number,
            });
        }
        Ok::<(), String>(())
    };
    let mut same_faces: BTreeMap<&[u32], Vec<usize>> = BTreeMap::new();
    for (index, item) in items.iter().enumerate() {
        same_faces.entry(&item.on).or_default().push(index);
    }
    for (on, group) in same_faces {
        if let [only] = group.as_slice() {
            put(*only, on, &[], None)?;
            continue;
        }
        // All of the group say what is near them equally far away: the
        // nearest distance that tells them all apart, or else the nearest
        // that tells most of them apart.
        let mut best: BTreeMap<Vec<u32>, Vec<(usize, Vec3)>> = BTreeMap::new();
        for hops in 0..MAX_NEAR_HOPS {
            let mut same_near: BTreeMap<Vec<u32>, Vec<(usize, Vec3)>> = BTreeMap::new();
            for index in &group {
                if let Some(item) = items.get(*index) {
                    same_near
                        .entry(around.near(item, reach.saturating_add(hops)))
                        .or_default()
                        .push((*index, item.at));
                }
            }
            let all_apart = same_near.len() == group.len();
            if same_near.len() > best.len() {
                best = same_near;
            }
            if all_apart {
                break;
            }
        }
        for (near, mut tied) in best {
            if let [(only, _)] = tied.as_slice() {
                put(*only, on, &near, None)?;
                continue;
            }
            sort_in_space(&mut tied, tolerance, 0);
            for (number, (index, _)) in tied.iter().enumerate() {
                put(*index, on, &near, Some(number as u64))?;
            }
        }
    }
    // Every item was in one group; the fallback is never used.
    Ok(names
        .into_iter()
        .enumerate()
        .map(|(index, name)| {
            name.unwrap_or(Item {
                start: 0,
                on: 0,
                near: 0,
                number: Some(index as u64),
            })
        })
        .collect())
}

/// Why a body cannot be named: more faces, edges or vertices than a
/// name's parts can count (`u16`, `u32`), which no body in memory has.
const TOO_MANY: &str = "the body has too many entities to name";

/// Names every edge and every vertex of `body` by the faces it lies on:
/// `faces[i]` is the name of face `i`. No two edges get one name, and no
/// two vertices; the names do not depend on the order of the entities in
/// the body, except where two of them lie in one place within
/// `tolerance`. What is kept from other bodies (`ByFaces::edge_aliases`)
/// is left empty.
pub(crate) fn by_faces(
    feature: FeatureId,
    body: &Body,
    faces: &[PersistentName],
    tolerance: f64,
) -> Result<ByFaces, String> {
    // Names are compared often and are long: each face gets the rank of
    // its name among the names, and equal names (the pieces of one face)
    // get one rank.
    let distinct: Vec<&PersistentName> =
        faces.iter().collect::<BTreeSet<_>>().into_iter().collect();
    let rank_of: BTreeMap<&PersistentName, u32> = distinct
        .iter()
        .enumerate()
        .filter_map(|(rank, name)| Some((*name, u32::try_from(rank).ok()?)))
        .collect();
    let mut ranked: Vec<u32> = vec![u32::MAX; distinct.len()];
    for (index, name) in faces.iter().enumerate() {
        if let Some(&rank) = rank_of.get(name)
            && let Some(slot) = ranked.get_mut(rank as usize)
            && *slot == u32::MAX
        {
            *slot = u32::try_from(index).map_err(|_| TOO_MANY.to_string())?;
        }
    }

    let mut sides: Vec<Vec<u32>> = vec![Vec::new(); body.edges.len()];
    let mut around = Around {
        faces: vec![BTreeSet::new(); body.vertices.len()],
        next: vec![Vec::new(); body.vertices.len()],
    };
    for (face, name) in body.faces.iter().zip(faces) {
        let Some(&rank) = rank_of.get(name) else {
            continue;
        };
        let coedges = face
            .loops
            .iter()
            .filter_map(|id| body.loop_(*id))
            .flat_map(|l| &l.coedges);
        for coedge in coedges {
            let Some(edge) = body.edge(coedge.edge) else {
                continue;
            };
            if let Some(list) = sides.get_mut(coedge.edge.0 as usize) {
                list.push(rank);
            }
            for vertex in [edge.start, edge.end] {
                if let Some(set) = around.faces.get_mut(vertex.0 as usize) {
                    set.insert(rank);
                }
            }
        }
    }
    for edge in &body.edges {
        if edge.start == edge.end {
            continue;
        }
        for (from, to) in [(edge.start, edge.end), (edge.end, edge.start)] {
            if let Some(list) = around.next.get_mut(from.0 as usize)
                && !list.contains(&to.0)
            {
                list.push(to.0);
            }
        }
    }

    let edges: Vec<Candidate> = body
        .edges
        .iter()
        .zip(sides)
        .map(|(edge, mut on)| {
            on.sort_unstable();
            on.truncate(MAX_NAME_FACES);
            let middle = edge.range.0 + (edge.range.1 - edge.range.0) * 0.5;
            let mut ends = vec![edge.start.0];
            if edge.end != edge.start {
                ends.push(edge.end.0);
            }
            Candidate {
                on,
                ends,
                at: edge.curve.eval(middle),
            }
        })
        .collect();
    let vertices: Vec<Candidate> = body
        .vertices
        .iter()
        .zip(&around.faces)
        .enumerate()
        .map(|(index, (vertex, on))| Candidate {
            on: on.iter().copied().take(MAX_NAME_FACES).collect(),
            ends: u32::try_from(index).into_iter().collect(),
            at: vertex.point,
        })
        .collect();
    let mut ranks = Vec::new();
    let edges = named(&edges, &around, 0, tolerance, &mut ranks)?;
    let vertices = named(&vertices, &around, 1, tolerance, &mut ranks)?;
    ranks.shrink_to_fit();
    Ok(ByFaces {
        feature,
        ranked,
        ranks,
        edges,
        vertices,
        edge_aliases: Aliases::default(),
        vertex_aliases: Aliases::default(),
        edge_from: Vec::new(),
    })
}

/// The names entities keep from the bodies they came from. `kept[i]` is,
/// for entity `i` of the result, the instance and the entity of that
/// instance's source it is (or is a piece of), when the kernel says so;
/// `names_there(instance, entity)` gives the names it answers to in that
/// source that a primitive or a sweep gave ([`Names::edge_kept_names`]).
/// An entity is given those, as copies, when it is the only one that
/// came from there: the two pieces of an edge that was cut through are
/// neither of them "the" edge.
pub(crate) fn kept_names(
    feature: FeatureId,
    kept: &[Option<(u64, usize)>],
    names_there: impl Fn(u64, usize) -> Vec<PersistentName>,
) -> BTreeMap<usize, Vec<PersistentName>> {
    let mut times: BTreeMap<(u64, usize), usize> = BTreeMap::new();
    for from in kept.iter().flatten() {
        let count = times.entry(*from).or_default();
        *count = count.saturating_add(1);
    }
    let mut aliases = BTreeMap::new();
    for (index, from) in kept.iter().enumerate() {
        let Some(from) = from else {
            continue;
        };
        if times.get(from) != Some(&1) {
            continue;
        }
        let (instance, entity) = *from;
        let copies: Vec<PersistentName> = names_there(instance, entity)
            .into_iter()
            .map(|name| PersistentName::copy(feature, instance, name))
            .filter(|copy| copy.check().is_ok())
            .collect();
        if !copies.is_empty() {
            aliases.insert(index, copies);
        }
    }
    aliases
}

#[cfg(test)]
mod tests {
    use super::*;

    fn order(points: &[(f64, f64, f64)], tolerance: f64) -> Vec<usize> {
        let mut items: Vec<(usize, Vec3)> = points
            .iter()
            .enumerate()
            .map(|(i, p)| (i, Vec3::new(p.0, p.1, p.2)))
            .collect();
        sort_in_space(&mut items, tolerance, 0);
        items.into_iter().map(|(i, _)| i).collect()
    }

    #[test]
    fn where_an_edge_came_from_is_one_word_and_what_does_not_fit_is_kept_from_nowhere() {
        assert_eq!(kept_word(None), NOT_KEPT);
        assert_eq!(kept_word(Some((1, 5))), (1 << 32) | 5);
        assert_eq!(kept_word(Some((0, 0))), 0);
        // The instance u32::MAX would read as `NOT_KEPT` with the edge
        // u32::MAX: it and everything wider are kept from nowhere.
        for kept in [
            (u64::from(u32::MAX), 0),
            (u64::MAX, 7),
            (3, usize::MAX),
            (3, u32::MAX as usize + 1),
        ] {
            assert_eq!(kept_word(Some(kept)), NOT_KEPT, "{kept:?}");
        }
        let by = ByFaces {
            feature: FeatureId(4),
            ranked: Vec::new(),
            ranks: Vec::new(),
            edges: Vec::new(),
            vertices: Vec::new(),
            edge_aliases: Aliases::default(),
            vertex_aliases: Aliases::default(),
            edge_from: vec![
                kept_word(Some((0, 2))),
                NOT_KEPT,
                kept_word(Some((1, 2))),
                kept_word(Some((0, 2))),
                kept_word(Some((0, 3))),
            ],
        };
        assert_eq!(by.edges_kept_from(2, |_| true), [0, 2, 3]);
        assert_eq!(by.edges_kept_from(2, |i| i == 0), [0, 3]);
        assert_eq!(by.edges_kept_from(2, |i| i == 1), [2]);
        assert!(by.edges_kept_from(9, |_| true).is_empty());
    }

    #[test]
    fn the_order_in_space_is_by_x_then_y_then_z_and_ignores_rounding() {
        assert_eq!(
            order(&[(2.0, 0.0, 0.0), (1.0, 5.0, 0.0), (1.0, 4.0, 9.0)], 1e-6),
            [2, 1, 0]
        );
        // The x of the first is a rounding error above that of the second:
        // y decides, as it does when they are exactly equal.
        assert_eq!(
            order(&[(1.0 + 1e-12, 0.0, 0.0), (1.0, 1.0, 0.0)], 1e-6),
            [0, 1]
        );
        assert_eq!(order(&[(1.0, 0.0, 0.0), (1.0, 1.0, 0.0)], 1e-6), [0, 1]);
        assert_eq!(
            order(&[(1.0, 1.0, 0.0), (1.0 + 1e-12, 0.0, 0.0)], 1e-6),
            [1, 0]
        );
        // z decides last.
        assert_eq!(
            order(
                &[(0.0, 0.0, 1.0), (1e-9, 1e-9, -1.0), (0.0, 0.0, 0.0)],
                1e-6
            ),
            [1, 2, 0]
        );
        // The same points in any order of the list give the same order in
        // space.
        let points = [
            (0.0, 0.0, 0.0),
            (0.0, 1.0, 0.0),
            (1.0, 0.0, 0.0),
            (1.0, 0.0, 1.0),
            (0.0, 1.0, -3.0),
        ];
        let sorted: Vec<_> = order(&points, 1e-6).iter().map(|i| points[*i]).collect();
        let mut reversed = points;
        reversed.reverse();
        let again: Vec<_> = order(&reversed, 1e-6)
            .iter()
            .map(|i| reversed[*i])
            .collect();
        assert_eq!(sorted, again);
        // Not-a-number and infinities sort somewhere and do not panic.
        assert_eq!(
            order(
                &[
                    (f64::NAN, 0.0, 0.0),
                    (f64::INFINITY, 0.0, 0.0),
                    (0.0, f64::NAN, 0.0)
                ],
                1e-6
            )
            .len(),
            3
        );
        assert!(order(&[], 1e-6).is_empty());
    }

    use crate::{Names, Status, regenerate};
    use craft3d_doc::{
        Block, Boolean, BooleanOp, Cylinder, Document, Expr, FeatureKind, Orientation, Units,
    };
    use craft3d_topo::{Coedge, EdgeId, VertexId};

    fn exprs(values: [&str; 3]) -> [Expr; 3] {
        values.map(Expr::new)
    }

    /// A block with a round notch across one edge (entities that the
    /// faces further away tell apart), or a cylinder cut in half
    /// lengthwise (entities that only a number tells apart): the body of
    /// the boolean and its names.
    fn cut(halved: bool) -> (Body, Names) {
        let mut doc = Document::new(Units::default());
        let block = |position: [&str; 3], size: [&str; 3]| {
            FeatureKind::Block(Block {
                position: exprs(position),
                size: exprs(size),
                orientation: Orientation::default(),
            })
        };
        let cylinder = |position: [&str; 3], radius: &str, height: &str, axis: [&str; 3]| {
            FeatureKind::Cylinder(Cylinder {
                position: exprs(position),
                radius: Expr::new(radius),
                height: Expr::new(height),
                orientation: Orientation {
                    axis: exprs(axis),
                    angle: Expr::new("0"),
                },
            })
        };
        let (target, tool) = if halved {
            (
                cylinder(["0", "0", "0"], "5", "10", ["0", "0", "1"]),
                block(["1", "-10", "-1"], ["10", "20", "12"]),
            )
        } else {
            (
                block(["0", "0", "0"], ["40", "20", "5"]),
                cylinder(["20", "-1", "5"], "3", "22", ["0", "1", "0"]),
            )
        };
        let target = doc.add_feature(None, target).unwrap();
        let tool = doc.add_feature(None, tool).unwrap();
        let made = doc
            .add_feature(
                None,
                FeatureKind::Boolean(Boolean {
                    op: BooleanOp::Subtract,
                    target,
                    tool,
                    keep_tool: false,
                }),
            )
            .unwrap();
        let regen = regenerate(&doc);
        let outcome = regen.feature(made).unwrap();
        assert_eq!(outcome.status, Status::Ok);
        (
            (**outcome.body.as_ref().unwrap()).clone(),
            (**outcome.names.as_ref().unwrap()).clone(),
        )
    }

    /// The same body with its vertices, edges and faces in another order:
    /// entity `i` becomes entity `(i * step + shift) % count`, and every
    /// loop starts at another of its coedges.
    fn shuffled(body: &Body, faces: &[PersistentName]) -> (Body, Vec<PersistentName>, Shuffle) {
        let place = |count: usize, step: usize, shift: usize| -> Vec<usize> {
            // A step that has no factor in common with the count visits
            // every place once.
            let step = (step..).find(|s| gcd(*s, count.max(1)) == 1).unwrap();
            (0..count).map(|i| (i * step + shift) % count).collect()
        };
        let shuffle = Shuffle {
            vertices: place(body.vertices.len(), 3, 1),
            edges: place(body.edges.len(), 5, 2),
            faces: place(body.faces.len(), 2, 3),
        };
        let mut out = body.clone();
        for (old, new) in shuffle.vertices.iter().enumerate() {
            out.vertices[*new] = body.vertices[old].clone();
        }
        for (old, new) in shuffle.edges.iter().enumerate() {
            let mut edge = body.edges[old].clone();
            edge.start = VertexId(shuffle.vertices[edge.start.0 as usize] as u32);
            edge.end = VertexId(shuffle.vertices[edge.end.0 as usize] as u32);
            out.edges[*new] = edge;
        }
        for l in &mut out.loops {
            let turned: Vec<Coedge> = l
                .coedges
                .iter()
                .map(|c| Coedge {
                    edge: EdgeId(shuffle.edges[c.edge.0 as usize] as u32),
                    ..*c
                })
                .collect();
            let by = 1 % turned.len().max(1);
            l.coedges = turned[by..].iter().chain(&turned[..by]).copied().collect();
        }
        let mut names = faces.to_vec();
        for (old, new) in shuffle.faces.iter().enumerate() {
            out.faces[*new] = body.faces[old].clone();
            names[*new] = faces[old].clone();
        }
        (out, names, shuffle)
    }

    struct Shuffle {
        vertices: Vec<usize>,
        edges: Vec<usize>,
        faces: Vec<usize>,
    }

    /// Every name of `by`, written out.
    fn written(
        by: &ByFaces,
        faces: &[PersistentName],
    ) -> (Vec<PersistentName>, Vec<PersistentName>) {
        (
            (0..by.edge_count())
                .map(|edge| by.edge(faces, edge).unwrap())
                .collect(),
            (0..by.vertex_count())
                .map(|vertex| by.vertex(faces, vertex).unwrap())
                .collect(),
        )
    }

    fn gcd(a: usize, b: usize) -> usize {
        if b == 0 { a } else { gcd(b, a % b) }
    }

    #[test]
    fn names_by_faces_do_not_depend_on_the_order_of_the_entities() {
        for halved in [false, true] {
            let (body, names) = cut(halved);
            let feature = names.faces[0].feature;
            let made = written(
                &by_faces(feature, &body, &names.faces, 1e-6).unwrap(),
                &names.faces,
            );
            // What regeneration stored is what this gives.
            assert_eq!(
                made,
                (
                    names.edge_names().collect::<Vec<_>>(),
                    names.vertex_names().collect::<Vec<_>>()
                )
            );
            let unique =
                |list: &[PersistentName]| list.iter().collect::<BTreeSet<_>>().len() == list.len();
            assert!(unique(&made.0) && unique(&made.1));
            for name in made.0.iter().chain(&made.1) {
                assert_eq!(name.check(), Ok(()), "{name}");
                assert_eq!(&name.to_string().parse::<PersistentName>().unwrap(), name);
            }
            let numbered = made
                .0
                .iter()
                .chain(&made.1)
                .filter(|name| !name.sources.is_empty())
                .count();
            assert_eq!(numbered, if halved { 6 } else { 0 });
            // Each is found by its name, without the name being made.
            for (edge, name) in made.0.iter().enumerate() {
                assert_eq!(names.edge_named(name), Some(edge), "{name}");
            }
            for (vertex, name) in made.1.iter().enumerate() {
                assert_eq!(names.vertex_named(name), Some(vertex), "{name}");
            }
            let (other, other_faces, shuffle) = shuffled(&body, &names.faces);
            assert_eq!(shuffle.faces.len(), other_faces.len());
            let again = written(
                &by_faces(feature, &other, &other_faces, 1e-6).unwrap(),
                &other_faces,
            );
            for (old, new) in shuffle.edges.iter().enumerate() {
                assert_eq!(again.0[*new], made.0[old], "edge {old}");
            }
            for (old, new) in shuffle.vertices.iter().enumerate() {
                assert_eq!(again.1[*new], made.1[old], "vertex {old}");
            }
        }
    }

    #[test]
    fn a_body_that_is_not_one_is_named_without_a_panic() {
        let (mut body, names) = cut(false);
        let feature = names.faces[0].feature;
        // References that point nowhere, and fewer names than faces.
        body.edges[0].start = VertexId(u32::MAX);
        body.loops[0].coedges[0].edge = EdgeId(u32::MAX);
        body.faces[1].loops.push(craft3d_topo::LoopId(u32::MAX));
        body.vertices[0].point = Vec3::new(f64::NAN, f64::INFINITY, 0.0);
        let made = by_faces(feature, &body, &names.faces[..3], f64::NAN).unwrap();
        assert_eq!(made.edge_count(), body.edges.len());
        assert_eq!(made.vertex_count(), body.vertices.len());
        let empty = by_faces(
            feature,
            &Body::new(craft3d_topo::BodyKind::Solid),
            &[],
            1e-6,
        )
        .unwrap();
        assert!(empty.edge_count() == 0 && empty.vertex_count() == 0);
    }

    #[test]
    fn an_entity_keeps_the_name_first_given_when_it_is_the_only_one_from_there() {
        let name = |text: &str| text.parse::<PersistentName>().unwrap();
        let first = [name("F1:vertex(3)")];
        let between = [
            name("F2:corner[F2:copy(0)/F1:face(0)]"),
            name("F2:copy(0)/F1:vertex(3)"),
        ];
        let there = |instance: u64, entity: usize| -> Vec<PersistentName> {
            let kept = |names: &[PersistentName]| {
                names
                    .iter()
                    .filter(|name| !name.root().role.is_by_faces())
                    .cloned()
                    .collect()
            };
            match (instance, entity) {
                (0, 3) => kept(&first),
                (1, 0) => kept(&between),
                _ => Vec::new(),
            }
        };
        let kept = [
            Some((0, 3)),
            None,
            Some((1, 0)),
            Some((0, 7)),
            Some((0, 7)),
            Some((1, 9)),
        ];
        let aliases = kept_names(FeatureId(5), &kept, there);
        // The two pieces of entity 7 are neither of them entity 7; a name
        // by faces in a body in between is not carried along.
        assert_eq!(
            aliases,
            BTreeMap::from([
                (0, vec![name("F5:copy(0)/F1:vertex(3)")]),
                (2, vec![name("F5:copy(1)/F1:vertex(3)")]),
            ])
        );
    }
}
