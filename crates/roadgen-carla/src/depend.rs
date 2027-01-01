//! What is made from what, and so what an edit has made again.
//!
//! A road's surface is made from the road, its lanes and a few things besides, and from
//! nothing else on the map. [`Graph`] has which of the map's elements each road was made from,
//! noted when it was; [`changed`] says which of them are not what they were; and what depends
//! on those is made again.

use std::collections::{HashMap, HashSet};
use std::hash::Hash;

use roadgen_core::arena::Arena;
use roadgen_core::id::{LaneId, RoadId};
use roadgen_core::map::{Map, Road};
use roadgen_core::semantics::{MapObject, MapObjectKind};
use roadgen_core::topology::RoadLinkTarget;

/// Something of the map that something else is made from.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub(crate) enum Element {
    Road(RoadId),
    /// A lane, and how the lines beside it are painted.
    Lane(LaneId),
    /// All the ruts, humps and holes of a road: whether there are any, too.
    Relief(RoadId),
    /// The crosswalks and stop lines of a road, which its own lines stop for.
    Crossed(RoadId),
}

/// What each road was made from, and the other way round.
#[derive(Debug, Default)]
pub(crate) struct Graph {
    reads: HashMap<RoadId, Vec<Element>>,
    read_by: HashMap<Element, HashSet<RoadId>>,
}

impl Graph {
    /// Notes what a road was made from this time, in place of what it was before.
    pub fn made(&mut self, road: &RoadId, from: Vec<Element>) {
        self.gone(road);
        for element in &from {
            let by = self.read_by.entry(element.clone()).or_default();
            by.insert(road.clone());
        }
        self.reads.insert(road.clone(), from);
    }

    pub fn gone(&mut self, road: &RoadId) {
        for element in self.reads.remove(road).unwrap_or_default() {
            if let Some(by) = self.read_by.get_mut(&element) {
                by.remove(road);
                if by.is_empty() {
                    self.read_by.remove(&element);
                }
            }
        }
    }

    /// The roads that were made from any of these.
    pub fn dependents(&self, of: &HashSet<Element>) -> HashSet<RoadId> {
        let read_by = of.iter().filter_map(|element| self.read_by.get(element));
        read_by.flatten().cloned().collect()
    }
}

/// What the meshes of a road are made from, but for the settings.
pub(crate) fn read_by(road: &Road) -> Vec<Element> {
    let mut out = vec![
        Element::Road(road.id.clone()),
        Element::Relief(road.id.clone()),
        Element::Crossed(road.id.clone()),
    ];
    out.extend(road.lanes.iter().cloned().map(Element::Lane));
    if road.is_connector() {
        // Whether it is on a bridge is a matter of whether the roads at its ends are.
        for end in [&road.link.predecessor, &road.link.successor] {
            if let Some(RoadLinkTarget::Road(other)) = end {
                out.push(Element::Road(other.road.clone()));
            }
        }
    }
    out
}

/// Which elements are not in one map what they are in the other, those that are in only one
/// of them among them.
pub(crate) fn changed(before: &Map, after: &Map) -> HashSet<Element> {
    let mut out = HashSet::new();
    let roads = differing(&before.roads, &after.roads, |road| &road.id);
    out.extend(roads.map(Element::Road));
    let lanes = differing(&before.lanes, &after.lanes, |lane| &lane.id);
    out.extend(lanes.map(Element::Lane));
    // These are found by what they are on, and in their order.
    let [was, is] = [before, after].map(|map| by(&map.surface_features, |held| &held.road));
    out.extend(moved(&was, &is).map(Element::Relief));
    let [was, is] = [before, after].map(|map| by(&map.marking_styles, |held| &held.lane));
    out.extend(moved(&was, &is).map(Element::Lane));
    let [was, is] = [before, after].map(crossed);
    out.extend(moved(&was, &is).map(Element::Crossed));
    out
}

/// The crosswalks and stop lines by the road each is painted on: its first lane's.
pub(crate) fn crossed(map: &Map) -> HashMap<&RoadId, Vec<&MapObject>> {
    let mut out: HashMap<&RoadId, Vec<&MapObject>> = HashMap::new();
    for object in map.objects.iter() {
        if !matches!(
            object.kind,
            MapObjectKind::Crosswalk | MapObjectKind::StopLine
        ) {
            continue;
        }
        if let Some(lane) = object.lanes.first().and_then(|lane| map.lanes.get(lane)) {
            out.entry(&lane.road).or_default().push(object);
        }
    }
    out
}

/// The IDs of what is in one of two arenas and not the same in the other.
fn differing<'a, K: Eq + Hash + Clone, V: PartialEq>(
    before: &'a Arena<K, V>,
    after: &'a Arena<K, V>,
    id: impl Fn(&V) -> &K + Copy + 'a,
) -> impl Iterator<Item = K> + 'a {
    let new = after
        .iter()
        .filter(move |&held| before.get(id(held)) != Some(held));
    let gone = before.iter().filter(move |&held| !after.contains(id(held)));
    new.chain(gone).map(move |held| id(held).clone())
}

/// Things by what each is on.
fn by<'a, K: Eq + Hash, V: 'a>(
    all: impl IntoIterator<Item = &'a V>,
    on: impl Fn(&'a V) -> &'a K,
) -> HashMap<&'a K, Vec<&'a V>> {
    let mut out: HashMap<&K, Vec<&V>> = HashMap::new();
    for held in all {
        out.entry(on(held)).or_default().push(held);
    }
    out
}

/// What does not have the same on it in one as in the other.
fn moved<'a, K: Eq + Hash + Clone, V: PartialEq>(
    before: &'a HashMap<&K, Vec<&V>>,
    after: &'a HashMap<&K, Vec<&V>>,
) -> impl Iterator<Item = K> + 'a {
    let every = before.keys().chain(after.keys());
    let differ = every.filter(|on| before.get(*on) != after.get(*on));
    differ.map(|&on| on.clone())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn what_was_made_from_something_else_since_is_no_longer_asked_after_the_first() {
        let road = |name: &str| RoadId::new(name);
        let on = |name: &str| Element::Road(road(name));
        let mut graph = Graph::default();
        graph.made(&road("a"), vec![on("a"), on("b")]);
        graph.made(&road("b"), vec![on("b")]);
        let of = |graph: &Graph, name| graph.dependents(&HashSet::from([on(name)]));
        assert_eq!(of(&graph, "b"), HashSet::from([road("a"), road("b")]));
        graph.made(&road("a"), vec![on("a")]);
        assert_eq!(of(&graph, "b"), HashSet::from([road("b")]));
        graph.gone(&road("b"));
        assert!(of(&graph, "b").is_empty());
    }
}
