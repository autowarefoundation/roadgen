//! What governs the lanes: traffic lights, stop signs, stop lines and right of way.
//!
//! Lanelet2 hangs a regulatory element on the lanelets it governs, and Autoware's
//! maps hang a light's on the lanelets *through* the intersection. The IR's rule is
//! about the lanes that stop, so a light is read onto the approaches those lanelets
//! are entered from. Where a light is for some of an approach's movements only — an
//! arrow for the right turn — the rule names the connecting lanes of those movements
//! instead, which is as exact as the element was; the light itself stands over the
//! approach either way.

use std::collections::{BTreeMap, HashMap, HashSet};

use ll2_io::osm::{Document, MemberType, Relation as OsmRelation, Way};

use roadgen_core::geometry::{Curve3, Point3};
use roadgen_core::id::{LaneId, ObjectId};
use roadgen_core::semantics::{
    LightArrow, LightBulb, LightColor, LightHead, MapObject, MapObjectKind, ObjectGeometry,
    TrafficRule,
};
use roadgen_core::trace::{IrRef, Relation};

use super::source::{LaneletIndex, Source, SourceLanelet, Vertex};
use super::{push_unique, ImportError, Reader};

/// How far past its ends a stop line is still taken to reach, metres: one painted
/// between the lane's markings stops short of both.
const STOP_LINE_REACH: f64 = 0.5;
/// How many lanelets back from the intersection a stop line is looked for.
const STOP_LINE_LOOKBACK: usize = 3;
/// How many stations a lanelet's middle is drawn with to see what crosses it.
const MIDDLE_STATIONS: usize = 16;

/// One regulatory element, its lanelets those that were read.
struct Element<'d> {
    id: i64,
    subtype: &'d str,
    refers: Vec<&'d Way>,
    bulbs: Vec<&'d Way>,
    stop_lines: Vec<&'d Way>,
    right_of_way: Vec<LaneletIndex>,
    yielding: Vec<LaneletIndex>,
    /// The lanelets it hangs on.
    holders: Vec<LaneletIndex>,
}

/// The document's elements that some lane is under, and a count of the rest.
fn elements<'d>(
    document: &'d Document,
    source: &Source,
) -> (Vec<Element<'d>>, BTreeMap<&'d str, usize>) {
    let index: HashMap<i64, LaneletIndex> = source
        .lanelets
        .iter()
        .enumerate()
        .map(|(index, lanelet)| (lanelet.id, index))
        .collect();
    let is_element = |relation: &OsmRelation| {
        relation.tags.get("type").map(String::as_str) == Some("regulatory_element")
    };
    let mut holders: HashMap<i64, Vec<LaneletIndex>> = HashMap::new();
    for lanelet in source.lanelets.iter() {
        for member in &document.relations[&lanelet.id].members {
            if member.kind == MemberType::Relation {
                push_unique(
                    holders.entry(member.reference).or_default(),
                    index[&lanelet.id],
                );
            }
        }
    }
    let mut unread: BTreeMap<&str, usize> = BTreeMap::new();
    let mut read = Vec::new();
    for relation in document.relations.values().filter(|r| is_element(r)) {
        let subtype = relation.tags.get("subtype").map_or("", String::as_str);
        let ways = |role: &str| -> Vec<&Way> {
            relation
                .members
                .iter()
                .filter(|member| member.kind == MemberType::Way && member.role == role)
                .filter_map(|member| document.ways.get(&member.reference))
                .collect()
        };
        let lanelets = |role: &str| -> Vec<LaneletIndex> {
            relation
                .members
                .iter()
                .filter(|member| member.kind == MemberType::Relation && member.role == role)
                .filter_map(|member| index.get(&member.reference).copied())
                .collect()
        };
        let element = Element {
            id: relation.id,
            subtype,
            refers: ways("refers"),
            bulbs: ways("light_bulbs"),
            stop_lines: ways("ref_line"),
            right_of_way: lanelets("right_of_way"),
            yielding: lanelets("yield"),
            holders: holders.remove(&relation.id).unwrap_or_default(),
        };
        let tagged = |way: &Way, key: &str, value: &str| {
            way.tags.get(key).map(String::as_str) == Some(value)
        };
        let understood = match subtype {
            "traffic_light" => !element.holders.is_empty() && !element.refers.is_empty(),
            "right_of_way" => !element.right_of_way.is_empty() && !element.yielding.is_empty(),
            "traffic_sign" => {
                !element.holders.is_empty()
                    && element.refers.iter().any(|way| {
                        way.tags
                            .get("subtype")
                            .is_some_and(|code| crate::tags::is_stop_sign(code))
                    })
            }
            "road_marking" => {
                !element.holders.is_empty()
                    && element
                        .refers
                        .iter()
                        .any(|way| tagged(way, "type", "stop_line"))
            }
            _ => false,
        };
        if understood {
            read.push(element);
        } else {
            *unread.entry(subtype).or_default() += 1;
        }
    }
    (read, unread)
}

/// Which lanelet leads to which, both ways.
struct Graph {
    next: Vec<Vec<LaneletIndex>>,
    previous: Vec<Vec<LaneletIndex>>,
}

/// An approach and, of the lanelets it goes on into, those an element is over.
type Approach = (LaneletIndex, Vec<LaneletIndex>);

impl Reader<'_> {
    /// Reads every element onto the lanes the lanelets became.
    pub(super) fn regulate(
        &mut self,
        document: &Document,
        vertex_of: &HashMap<i64, Vertex>,
        next: Vec<Vec<LaneletIndex>>,
    ) -> Result<(), ImportError> {
        let (elements, unread) = elements(document, self.source);
        for (subtype, count) in unread {
            self.notes.note(format!(
                "{count} regulatory elements of subtype {subtype} are not read, or are over no \
                 lane that is"
            ));
        }
        let mut previous = vec![Vec::new(); next.len()];
        for (from, onward) in next.iter().enumerate() {
            for &to in onward {
                previous[to].push(from);
            }
        }
        let graph = Graph { next, previous };
        let mut onward: HashMap<LaneId, Vec<LaneId>> = HashMap::new();
        for connection in self.map.connections.iter() {
            onward
                .entry(connection.from.lane.clone())
                .or_default()
                .push(connection.to.lane.clone());
        }

        let points = |way: &Way| -> Vec<Point3> {
            let mut points: Vec<Point3> = way
                .nodes
                .iter()
                .filter_map(|node| vertex_of.get(node))
                .map(|&vertex| self.source.points[vertex])
                .collect();
            points.dedup();
            points
        };
        // An object is read once however many elements name it, over the lanes of all.
        let mut objects: BTreeMap<i64, MapObject> = BTreeMap::new();
        let mut rules: Vec<(i64, TrafficRule)> = Vec::new();
        let mut put = |way: &Way, kind: MapObjectKind, lanes: &[LaneId]| -> Option<ObjectId> {
            let line = points(way);
            if lanes.is_empty() || line.is_empty() {
                return None;
            }
            let object = objects.entry(way.id).or_insert_with(|| MapObject {
                id: ObjectId::new(way.id.to_string()),
                kind,
                geometry: match Curve3::polyline(line.iter().copied()) {
                    Ok(curve) => ObjectGeometry::Line(curve),
                    Err(_) => ObjectGeometry::Point(line[0]),
                },
                lanes: Vec::new(),
            });
            for lane in lanes {
                push_unique(&mut object.lanes, lane.clone());
            }
            Some(object.id.clone())
        };

        for element in &elements {
            if element.subtype == "right_of_way" {
                let right_of_way = self.movement_lanes(&element.right_of_way, &graph, &onward);
                let yielding = self.movement_lanes(&element.yielding, &graph, &onward);
                if right_of_way.is_empty() || yielding.is_empty() {
                    continue;
                }
                let stop_line = element.stop_lines.first().and_then(|way| {
                    let across = self.across_line(&points(way), &element.yielding, &graph);
                    put(way, MapObjectKind::StopLine, &across)
                });
                rules.push((
                    element.id,
                    TrafficRule::RightOfWay {
                        right_of_way,
                        yielding,
                        stop_line,
                    },
                ));
                continue;
            }

            let line = element.stop_lines.first().map(|way| points(way));
            let approaches = self.approaches(&element.holders, line.as_deref(), &graph);
            let stopped: Vec<LaneletIndex> = approaches.iter().map(|(from, _)| *from).collect();
            let lanes = self.lanes_of(&stopped);
            if element.subtype == "road_marking" {
                for way in &element.refers {
                    let across = self.across_line(&points(way), &element.holders, &graph);
                    put(way, MapObjectKind::StopLine, &across);
                }
                continue;
            }
            let mut stop_lines = Vec::new();
            for way in &element.stop_lines {
                let across = self.across_line(&points(way), &stopped, &graph);
                if let Some(id) = put(way, MapObjectKind::StopLine, &across) {
                    push_unique(&mut stop_lines, id);
                }
            }
            if element.subtype == "traffic_sign" {
                for way in &element.refers {
                    if let Some(code) = way.tags.get("subtype") {
                        if crate::tags::is_stop_sign(code) {
                            put(
                                way,
                                MapObjectKind::TrafficSign { code: code.clone() },
                                &lanes,
                            );
                        }
                    }
                }
                continue;
            }

            let mut lights = Vec::new();
            for way in &element.refers {
                let head = self.head(way, &element.bulbs, document, vertex_of);
                if let Some(id) = put(way, MapObjectKind::TrafficLight { head }, &lanes) {
                    push_unique(&mut lights, id);
                }
            }
            let governed = self.governed(&approaches, &graph, &onward);
            if !lights.is_empty() && !governed.is_empty() {
                rules.push((
                    element.id,
                    TrafficRule::TrafficLight {
                        lights,
                        stop_lines,
                        lanes: governed,
                    },
                ));
            }
        }

        for (way, object) in objects {
            self.trace.link(
                object.id.clone(),
                format!("linestring:{way}"),
                Relation::Exact,
            );
            self.map
                .objects
                .insert(object.id.clone(), object)
                .expect("a way is one object");
        }
        for (element, rule) in rules {
            self.trace.link(
                IrRef::Rule(self.map.rules.len()),
                format!("regulatory_element:{element}"),
                Relation::Exact,
            );
            self.map.rules.push(rule);
        }
        Ok(())
    }

    fn lanes_of(&self, lanelets: &[LaneletIndex]) -> Vec<LaneId> {
        let mut lanes = Vec::new();
        for lanelet in lanelets {
            if let Some(lane) = self.lanes.get(lanelet) {
                push_unique(&mut lanes, lane.clone());
            }
        }
        lanes
    }

    /// The lanelets traffic comes to an element's lanelets by, each with the ones it
    /// goes on into that the element is over.
    ///
    /// An element on a lanelet short of the intersection is about that lanelet, with
    /// nothing after it — unless its line is drawn where the lanelet starts, which is
    /// the end of the one before. A lanelet tagged with a turn but with the line
    /// across its end is a turn lane before the intersection, not in it, and is
    /// where traffic stops.
    fn approaches(
        &self,
        holders: &[LaneletIndex],
        line: Option<&[Point3]>,
        graph: &Graph,
    ) -> Vec<Approach> {
        let mut found: Vec<Approach> = Vec::new();
        let mut enter = |from: LaneletIndex, into: Option<LaneletIndex>| {
            let at = found
                .iter()
                .position(|(held, _)| *held == from)
                .unwrap_or_else(|| {
                    found.push((from, Vec::new()));
                    found.len() - 1
                });
            if let Some(into) = into {
                push_unique(&mut found[at].1, into);
            }
        };
        let line = line.filter(|line| !line.is_empty());
        // How far the line's middle is from where a lanelet is entered and left.
        let away = |lanelet: &SourceLanelet, line: &[Point3]| {
            let middle = line[0].lerp(line[line.len() - 1], 0.5);
            let away = |(left, right): (Vertex, Vertex)| {
                self.source.points[left]
                    .lerp(self.source.points[right], 0.5)
                    .horizontal_distance_to(middle)
            };
            (away(lanelet.entry()), away(lanelet.exit()))
        };
        // A lanelet tagged with a turn is still short of the intersection if the
        // line is drawn across its end: a turn lane before the junction.
        let short_of_the_line = |index: LaneletIndex| {
            let lanelet = &self.source.lanelets[index];
            !lanelet.in_intersection
                || line.is_some_and(|line| {
                    let (entry, exit) = away(lanelet, line);
                    exit < entry
                        && self
                            .middle(index)
                            .windows(2)
                            .any(|pair| crosses(line[0], line[line.len() - 1], pair[0], pair[1]))
                })
        };
        for &holder in holders {
            let lanelet = &self.source.lanelets[holder];
            let past_the_line = !short_of_the_line(holder)
                || line.is_some_and(|line| {
                    let (entry, exit) = away(lanelet, line);
                    entry < exit
                });
            if !past_the_line {
                enter(holder, None);
                continue;
            }
            // Back out of the intersection, which may be more than one lanelet deep.
            let mut seen = HashSet::from([holder]);
            let mut queue = vec![holder];
            let mut entered = false;
            while let Some(inside) = queue.pop() {
                for &from in &graph.previous[inside] {
                    if short_of_the_line(from) {
                        enter(from, Some(inside));
                        entered = true;
                    } else if seen.insert(from) {
                        queue.push(from);
                    }
                }
            }
            if !entered {
                enter(holder, None);
            }
        }
        found
    }

    /// The lanes a light's rule names: an approach where the light is for everything
    /// it goes on into, and the first lane of each movement it is for where not.
    fn governed(
        &self,
        approaches: &[Approach],
        graph: &Graph,
        onward: &HashMap<LaneId, Vec<LaneId>>,
    ) -> Vec<LaneId> {
        let mut lanes = Vec::new();
        for (from, into) in approaches {
            let Some(lane) = self.lanes.get(from) else {
                continue;
            };
            if into.is_empty() || graph.next[*from].iter().all(|next| into.contains(next)) {
                push_unique(&mut lanes, lane.clone());
                continue;
            }
            for next in into {
                if let Some(through) = self.through(lane, *next, onward) {
                    push_unique(&mut lanes, through);
                }
            }
        }
        lanes
    }

    /// The lane inside the junction that takes `from` into lanelet `into`.
    fn through(
        &self,
        from: &LaneId,
        into: LaneletIndex,
        onward: &HashMap<LaneId, Vec<LaneId>>,
    ) -> Option<LaneId> {
        let into = self.lanes.get(&into)?;
        let after = |lane: &LaneId| onward.get(lane).map_or(&[][..], Vec::as_slice);
        if after(from).contains(into) {
            return Some(into.clone());
        }
        after(from)
            .iter()
            .find(|between| after(between).contains(into))
            .cloned()
    }

    /// The lanes a movement through an intersection is, for a rule that names it by
    /// its lanelet: the lanelet's own lane, and the connecting roads that were cut
    /// off in front of it where it is not a connecting road itself.
    fn movement_lanes(
        &self,
        lanelets: &[LaneletIndex],
        graph: &Graph,
        onward: &HashMap<LaneId, Vec<LaneId>>,
    ) -> Vec<LaneId> {
        let mut lanes = Vec::new();
        for &lanelet in lanelets {
            let Some(lane) = self.lanes.get(&lanelet) else {
                continue;
            };
            push_unique(&mut lanes, lane.clone());
            if !self.source.lanelets[lanelet].in_intersection {
                continue;
            }
            for from in &graph.previous[lanelet] {
                if let Some(through) = self
                    .lanes
                    .get(from)
                    .and_then(|from| self.through(from, lanelet, onward))
                {
                    push_unique(&mut lanes, through);
                }
            }
        }
        lanes
    }

    /// The lanes a stop line is drawn across, looked for around `near` and back from
    /// there; `near` itself when it crosses none.
    fn across_line(&self, line: &[Point3], near: &[LaneletIndex], graph: &Graph) -> Vec<LaneId> {
        if line.len() < 2 {
            return self.lanes_of(near);
        }
        let mut candidates: Vec<LaneletIndex> = Vec::new();
        let mut reach = near.to_vec();
        for _ in 0..=STOP_LINE_LOOKBACK {
            let mut before = Vec::new();
            for &lanelet in &reach {
                let (strip, forward) = self.place[lanelet];
                for lane in &self.strips[strip].lanes {
                    if lane.forward == forward && !candidates.contains(&lane.lanelet) {
                        candidates.push(lane.lanelet);
                        before.extend(graph.previous[lane.lanelet].iter().copied());
                    }
                }
            }
            reach = before;
        }
        let (from, to) = (line[0], line[line.len() - 1]);
        let run = from.horizontal_distance_to(to);
        if run <= 0.0 {
            return self.lanes_of(near);
        }
        let over = STOP_LINE_REACH / run;
        let (from, to) = (from.lerp(to, -over), from.lerp(to, 1.0 + over));
        let crossed: Vec<LaneletIndex> = candidates
            .into_iter()
            .filter(|&lanelet| {
                self.middle(lanelet)
                    .windows(2)
                    .any(|pair| crosses(from, to, pair[0], pair[1]))
            })
            .collect();
        let lanes = self.lanes_of(&crossed);
        if lanes.is_empty() {
            self.lanes_of(near)
        } else {
            lanes
        }
    }

    /// The middle of a lanelet, in the direction of travel, carried a little past
    /// both ends: a line is often drawn right where one lanelet becomes the next.
    fn middle(&self, lanelet: LaneletIndex) -> Vec<Point3> {
        let lanelet = &self.source.lanelets[lanelet];
        let [left, right] = [&lanelet.left, &lanelet.right].map(|bound| {
            let points: Vec<Point3> = bound
                .vertices
                .iter()
                .map(|&vertex| self.source.points[vertex])
                .collect();
            at_shares(&points, MIDDLE_STATIONS)
        });
        let mut middle: Vec<Point3> = left
            .iter()
            .zip(&right)
            .map(|(l, r)| l.lerp(*r, 0.5))
            .collect();
        let last = middle.len() - 1;
        for (end, inside) in [(0, 1), (last, last - 1)] {
            let run = middle[inside].horizontal_distance_to(middle[end]);
            if run > 0.0 {
                middle[end] = middle[inside].lerp(middle[end], 1.0 + STOP_LINE_REACH / run);
            }
        }
        middle
    }

    /// The housing and the lamps of a light.
    fn head(
        &self,
        light: &Way,
        bulbs: &[&Way],
        document: &Document,
        vertex_of: &HashMap<i64, Vertex>,
    ) -> LightHead {
        let height = light
            .tags
            .get("height")
            .and_then(|text| text.trim().parse::<f64>().ok())
            .filter(|height| height.is_finite() && *height > 0.0);
        let own = light.id.to_string();
        let bulbs = bulbs
            .iter()
            .filter(|way| way.tags.get("traffic_light_id") == Some(&own))
            .flat_map(|way| &way.nodes)
            .filter_map(|id| {
                let tags = &document.nodes.get(id)?.tags;
                Some(LightBulb {
                    position: self.source.points[*vertex_of.get(id)?],
                    color: LightColor::parse(tags.get("color")?)?,
                    arrow: tags.get("arrow").and_then(|arrow| LightArrow::parse(arrow)),
                })
            })
            .collect();
        LightHead { height, bulbs }
    }
}

/// `count` points evenly along a line in plan, both ends among them.
fn at_shares(points: &[Point3], count: usize) -> Vec<Point3> {
    let mut run = vec![0.0];
    for pair in points.windows(2) {
        run.push(run[run.len() - 1] + pair[0].horizontal_distance_to(pair[1]));
    }
    let length = run[run.len() - 1];
    (0..count)
        .map(|index| {
            let station = length * index as f64 / (count - 1) as f64;
            let at = run
                .partition_point(|&s| s < station)
                .clamp(1, run.len() - 1);
            let span = run[at] - run[at - 1];
            let share = if span > 0.0 {
                ((station - run[at - 1]) / span).clamp(0.0, 1.0)
            } else {
                0.0
            };
            points[at - 1].lerp(points[at], share)
        })
        .collect()
}

/// Whether two segments cross in plan.
fn crosses(a: Point3, b: Point3, c: Point3, d: Point3) -> bool {
    let side = |p: Point3, q: Point3, r: Point3| {
        (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x) > 0.0
    };
    side(a, b, c) != side(a, b, d) && side(c, d, a) != side(c, d, b)
}
