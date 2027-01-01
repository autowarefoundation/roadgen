//! Changing what has already been put on a map.
//!
//! A builder holds what the caller asked for and not what was generated from it, so an
//! edit is a change to the asking, and the map is generated afresh. Identifiers are made
//! of names and of what was asked for where, not of what comes out, so everything the
//! edit does not touch keeps the one it had, and whoever compares the two maps finds the
//! same elements in both.
//!
//! Every edit is whole or does not happen: one that cannot be made leaves the builder as
//! it was.

use super::*;

/// What to change of a stop line, a light, a sign, a crossing or a barrier; what is left
/// `None` stays.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ObjectEdit {
    /// How high a light's or a sign's bar is, or a barrier's top.
    pub height: Option<f64>,
    /// How far back from its lane's end it stands, metres.
    pub setback: Option<f64>,
    /// Where along its road a crossing is, metres.
    pub station: Option<f64>,
    /// How wide a crossing is along the road, metres.
    pub width: Option<f64>,
    /// Where the middle of a light or a crossing is that was put where it was seen.
    pub position: Option<Point3>,
}

impl MapBuilder {
    /// What was asked for of a road.
    pub fn road_spec(&self, road: &RoadId) -> Result<&RoadSpec, BuildError> {
        Ok(&self.draft(road)?.spec)
    }

    /// Changes a road where it is. Its name, and so its identifier, stays, and what is
    /// joined to it stays joined: whether the ends still meet is for validation to say.
    /// Lanes may be added at the end of its list and taken from there, but not one that
    /// a movement, an object or a rule names.
    pub fn update_road(
        &mut self,
        road: &RoadId,
        change: impl FnOnce(&mut RoadSpec) -> Result<(), BuildError>,
    ) -> Result<(), BuildError> {
        let mut spec = self.draft(road)?.spec.clone();
        change(&mut spec)?;
        if spec.cross_sections.is_empty()
            || spec.cross_sections.iter().any(|held| held.lanes.is_empty())
        {
            return Err(BuildError::RoadWithoutLanes(road.clone()));
        }
        let lanes = spec.all_lanes().count();
        if let Some(gone) = self
            .lanes_named()
            .find(|lane| lane.road == *road && lane.index >= lanes)
        {
            return Err(BuildError::LaneIndexOutOfRange {
                road: road.clone(),
                index: gone.index,
                lanes,
            });
        }
        for (_, object) in &mut self.objects {
            if let ObjectSpec::AcrossRoad {
                road: on,
                lanes: across,
                ..
            } = object
            {
                if on == road {
                    *across = (0..lanes)
                        .map(|index| LaneRef::new(road.clone(), index))
                        .collect();
                }
            }
        }
        let draft = self.draft_mut(road)?;
        spec.name = draft.spec.name.take();
        draft.spec = spec;
        Ok(())
    }

    /// Every lane a movement, an object or a rule names; not those of a crossing, which
    /// is over whatever lanes its road has.
    fn lanes_named(&self) -> impl Iterator<Item = &LaneRef> {
        let joined = self.operations.iter().flat_map(ConnectOp::ends);
        let objects = self.objects.iter().flat_map(|(_, object)| match object {
            ObjectSpec::AcrossLane { lane, lanes, .. } => {
                std::iter::once(lane).chain(lanes).collect::<Vec<_>>()
            }
            ObjectSpec::AlongLane { lane, .. } => vec![lane],
            ObjectSpec::AcrossRoad { .. } | ObjectSpec::CrossingSeen { .. } => Vec::new(),
            ObjectSpec::Seen { lanes, .. } => lanes.iter().collect(),
        });
        let rules = self.rules.iter().flat_map(RuleSpec::lanes).flatten();
        joined.chain(objects).chain(rules)
    }

    /// Takes a road off the map with everything that is nothing without it: what joins
    /// it to others, the objects on it, the rules about it alone, its surface features,
    /// and the structures that carry nothing else. Returns the identifiers of the
    /// objects that went with it.
    pub fn remove_road(&mut self, road: &RoadId) -> Result<Vec<ObjectId>, BuildError> {
        let at = *self
            .road_index
            .get(road)
            .ok_or_else(|| BuildError::UnknownRoad(road.clone()))?;
        self.roads.remove(at);
        self.road_index = super::index_of(self.roads.iter().map(|draft| &draft.id))?;
        self.operations
            .retain(|operation| operation.ends().iter().all(|lane| lane.road != *road));
        for draft in &mut self.roads {
            for link in [&mut draft.link.predecessor, &mut draft.link.successor] {
                if matches!(link, Some(RoadLinkTarget::Road(other)) if other.road == *road) {
                    *link = None;
                }
            }
        }
        for junction in &mut self.junctions {
            junction.incoming_roads.retain(|held| held != road);
        }
        let gone: Vec<ObjectId> = self
            .objects
            .iter()
            .filter(|(_, object)| match object {
                ObjectSpec::AcrossLane { lane, .. } | ObjectSpec::AlongLane { lane, .. } => {
                    lane.road == *road
                }
                ObjectSpec::AcrossRoad { road: on, .. } => on == road,
                ObjectSpec::Seen { lanes, .. } => lanes.iter().all(|lane| lane.road == *road),
                ObjectSpec::CrossingSeen { .. } => false,
            })
            .map(|(id, _)| id.clone())
            .collect();
        for id in &gone {
            self.remove_object(id);
        }
        for (_, object) in &mut self.objects {
            if let ObjectSpec::AcrossLane { lanes, .. } | ObjectSpec::Seen { lanes, .. } = object {
                lanes.retain(|lane| lane.road != *road);
            }
        }
        for lanes in self.rules.iter_mut().flat_map(RuleSpec::lanes_mut) {
            lanes.retain(|lane| lane.road != *road);
        }
        self.drop_empty_rules();
        let features: Vec<SurfaceFeatureId> = (self.surface_features.iter())
            .filter(|held| held.road == *road)
            .map(|held| held.id.clone())
            .collect();
        for id in &features {
            self.remove_surface_feature(id);
        }
        for (spans, _) in &mut self.structures {
            spans.retain(|span| span.road != *road);
        }
        self.structures.retain(|(spans, _)| !spans.is_empty());
        for interchange in &mut self.interchanges {
            interchange.roads.retain(|held| held != road);
        }
        self.marking_styles.retain(|style| !style.lane.is_of(road));
        self.forget(|element| match element {
            IrRef::Road(id) => id == road,
            IrRef::Lane(id) => id.is_of(road),
            _ => false,
        });
        Ok(gone)
    }

    /// Takes what joins two roads away: the movements between them and, where they met
    /// end to end, that they do. Returns how many movements there were.
    pub fn disconnect(&mut self, a: &RoadId, b: &RoadId) -> Result<usize, BuildError> {
        self.draft(a)?;
        self.draft(b)?;
        let between = |from: &LaneRef, to: &LaneRef| {
            (from.road == *a && to.road == *b) || (from.road == *b && to.road == *a)
        };
        let before = self.operations.len();
        self.operations.retain(|operation| {
            let [from, to] = operation.ends();
            !between(from, to)
        });
        for (road, other) in [(a, b), (b, a)] {
            let link = &mut self.draft_mut(road)?.link;
            for end in [&mut link.predecessor, &mut link.successor] {
                if matches!(end, Some(RoadLinkTarget::Road(held)) if held.road == *other) {
                    *end = None;
                }
            }
        }
        Ok(before - self.operations.len())
    }

    /// Takes a stop line, light, sign, crossing or barrier off the map, and out of the
    /// rules that name it; a rule left with no light goes too. False when it is not one
    /// that was put there.
    pub fn remove_object(&mut self, id: &ObjectId) -> bool {
        let before = self.objects.len();
        self.objects.retain(|(held, _)| held != id);
        if self.objects.len() == before {
            return false;
        }
        self.object_index = super::index_of(self.objects.iter().map(|(id, _)| id))
            .expect("no two objects had one identifier before");
        for rule in &mut self.rules {
            let stop_line = match rule {
                RuleSpec::TrafficLight {
                    lights, stop_line, ..
                } => {
                    lights.retain(|light| light != id);
                    stop_line
                }
                RuleSpec::RightOfWay { stop_line, .. } => stop_line,
                RuleSpec::SpeedLimit { .. } => continue,
            };
            if stop_line.as_ref() == Some(id) {
                *stop_line = None;
            }
        }
        self.drop_empty_rules();
        self.forget(|element| *element == IrRef::Object(id.clone()));
        true
    }

    /// Drops the evidence for what has gone.
    fn forget(&mut self, gone: impl Fn(&IrRef) -> bool) {
        self.evidence.retain(|held| !gone(&held.element));
    }

    pub(super) fn drop_empty_rules(&mut self) {
        self.rules.retain(|rule| {
            let unlit = matches!(rule, RuleSpec::TrafficLight { lights, .. } if lights.is_empty());
            !unlit && rule.lanes().iter().all(|lanes| !lanes.is_empty())
        });
    }

    /// Changes an object where it is; its identifier stays, whatever is changed. Asking
    /// for what its kind has not — a stop line's height — is an error.
    pub fn update_object(&mut self, id: &ObjectId, edit: &ObjectEdit) -> Result<(), BuildError> {
        let wrong = |detail: &str| BuildError::Object {
            id: id.clone(),
            detail: detail.to_owned(),
        };
        let numbers = [edit.height, edit.setback, edit.station, edit.width];
        if numbers
            .into_iter()
            .flatten()
            .any(|value| !(value.is_finite() && value >= 0.0))
        {
            return Err(wrong("takes lengths that are finite and not negative"));
        }
        let index = *self
            .object_index
            .get(id)
            .ok_or_else(|| wrong("is not one that was put on the map"))?;
        let mut spec = self.objects[index].1.clone();
        let seen = matches!(
            spec,
            ObjectSpec::Seen { .. } | ObjectSpec::CrossingSeen { .. }
        );
        if seen && numbers.iter().any(Option::is_some) {
            return Err(wrong("is where it was seen, and has only a position"));
        }
        if !seen && edit.position.is_some() {
            return Err(wrong(
                "is where its road is, and has no position of its own",
            ));
        }
        if edit
            .position
            .is_some_and(|to| !(to.x.is_finite() && to.y.is_finite() && to.z.is_finite()))
        {
            return Err(wrong("has a position that is not finite"));
        }
        match &mut spec {
            ObjectSpec::AcrossLane {
                kind,
                height,
                setback,
                ..
            } => {
                if edit.station.is_some() || edit.width.is_some() {
                    return Err(wrong("is across a lane, and has a setback and no station"));
                }
                if edit.height.is_some() && matches!(kind, MapObjectKind::StopLine) {
                    return Err(wrong("is on the road, and has no height"));
                }
                *height = edit.height.unwrap_or(*height);
                *setback = edit.setback.unwrap_or(*setback);
            }
            ObjectSpec::AlongLane { kind, .. } => {
                if edit.station.is_some() || edit.width.is_some() || edit.setback.is_some() {
                    return Err(wrong("is along the whole of a lane, and has only a height"));
                }
                if let (MapObjectKind::Barrier { height, .. }, Some(value)) = (kind, edit.height) {
                    *height = value;
                }
            }
            ObjectSpec::AcrossRoad { station, width, .. } => {
                if edit.height.is_some() || edit.setback.is_some() {
                    return Err(wrong("is across a road, and has a station and a width"));
                }
                *station = edit.station.unwrap_or(*station);
                *width = edit.width.unwrap_or(*width);
            }
            ObjectSpec::Seen { kind, bar, .. } => {
                if let Some(to) = edit.position {
                    let by = to - bar[0].lerp(bar[1], 0.5);
                    *bar = bar.map(|end| end + by);
                    if let MapObjectKind::TrafficLight { head } = kind {
                        for bulb in &mut head.bulbs {
                            bulb.position = bulb.position + by;
                        }
                    }
                }
            }
            ObjectSpec::CrossingSeen { edges } => {
                if let Some(to) = edit.position {
                    let by = to - edges[0][0].lerp(edges[1][1], 0.5);
                    *edges = edges.map(|edge| edge.map(|end| end + by));
                }
            }
        }
        self.objects[index].1 = spec;
        Ok(())
    }

    /// Takes a building that was stood where it was seen off the map. False when it is
    /// not one: what a grammar generated is changed by its rules.
    pub fn remove_building(&mut self, id: &BuildingId) -> bool {
        let before = self.buildings.len();
        self.buildings.retain(|(held, _)| held.id != *id);
        self.forget(|element| *element == IrRef::Building(id.clone()));
        self.buildings.len() < before
    }

    /// Takes a rut, pothole or other surface feature off the map.
    pub fn remove_surface_feature(&mut self, id: &SurfaceFeatureId) -> bool {
        let before = self.surface_features.len();
        self.surface_features.retain(|held| held.id != *id);
        self.forget(|element| *element == IrRef::SurfaceFeature(id.clone()));
        self.surface_features.len() < before
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lanes(width: f64) -> Vec<LaneSpec> {
        [Direction::Forward, Direction::Backward]
            .map(|direction| LaneSpec::new(PositiveWidth::new(width).unwrap(), direction))
            .to_vec()
    }

    /// Three roads in a line, a light on the first and a crossing on the middle one.
    fn builder() -> (MapBuilder, [RoadId; 3], ObjectId, ObjectId) {
        let mut b = MapBuilder::default();
        let roads = ["a", "b", "c"].map(|name| {
            let x = 100.0 * f64::from(name.as_bytes()[0] - b'a');
            let (from, to) = (Point3::new(x, 0.0, 0.0), Point3::new(x + 100.0, 0.0, 0.0));
            let spec = RoadSpec::line(from, to, lanes(3.5)).unwrap();
            b.add_road(spec.with_name(name)).unwrap()
        });
        b.connect(&roads[0], &roads[1]).unwrap();
        b.connect(&roads[1], &roads[2]).unwrap();
        let lane = LaneRef::new(roads[0].clone(), 0);
        let light = b.add_traffic_light(&lane, LaneEnd::End, 5.0).unwrap();
        b.add_traffic_light_rule(vec![light.clone()], None, vec![lane]);
        let crossing = b.add_crosswalk(&roads[1], 0.5, 4.0).unwrap();
        (b, roads, light, crossing)
    }

    fn built(b: &MapBuilder) -> crate::ValidatedMap {
        b.clone().finish().unwrap().validate().unwrap()
    }

    #[test]
    fn an_edited_road_keeps_its_name_its_lanes_and_what_it_joins() {
        let (mut b, roads, ..) = builder();
        let before = built(&b);
        b.update_road(&roads[1], |spec| {
            // Narrower in the middle, and as wide as its neighbours where it meets them.
            let knots = [(0.0, 3.5), (50.0, 3.0), (100.0, 3.5)]
                .map(|(station, width)| (station, PositiveWidth::new(width).unwrap()));
            let width = crate::geometry::WidthProfile::new(knots, crate::geometry::Taper::Linear);
            spec.cross_sections[0].lanes[0].width = width.unwrap();
            spec.name = Some("other".into());
            Ok(())
        })
        .unwrap();
        let after = built(&b);
        let ids = |map: &Map| -> Vec<String> {
            let lanes = map.lanes.iter().map(|lane| lane.id.to_string());
            lanes
                .chain(map.connections.iter().map(|held| held.id.to_string()))
                .collect()
        };
        assert_eq!(ids(&before), ids(&after));
        let changed = |road: &RoadId| before.road(road) != after.road(road);
        assert!(!changed(&roads[0]) && !changed(&roads[2]));
        assert_ne!(
            before.lanes.iter().nth(2).unwrap().left_boundary,
            after.lanes.iter().nth(2).unwrap().left_boundary
        );
    }

    #[test]
    fn a_lane_in_use_is_not_taken_away_and_the_road_stays_as_it_was() {
        let (mut b, roads, ..) = builder();
        let before = b.road_spec(&roads[1]).unwrap().clone();
        let refused = b.update_road(&roads[1], |spec| {
            spec.cross_sections[0].lanes.pop();
            Ok(())
        });
        assert!(matches!(
            refused,
            Err(BuildError::LaneIndexOutOfRange { .. })
        ));
        assert_eq!(*b.road_spec(&roads[1]).unwrap(), before);
    }

    #[test]
    fn a_road_goes_with_what_is_nothing_without_it() {
        let (mut b, roads, light, crossing) = builder();
        assert_eq!(b.remove_road(&roads[0]).unwrap(), [light]);
        let map = built(&b);
        assert_eq!((map.roads.len(), map.rules.len()), (2, 0));
        assert!(map.objects.contains(&crossing));
        assert!(map.road(&roads[1]).unwrap().link.predecessor.is_none());
        assert!(b.remove_road(&roads[0]).is_err());
    }

    #[test]
    fn objects_change_in_place_and_go() {
        let (mut b, _, light, crossing) = builder();
        let edit = ObjectEdit {
            height: Some(6.0),
            ..ObjectEdit::default()
        };
        b.update_object(&light, &edit).unwrap();
        assert!(b.update_object(&crossing, &edit).is_err());
        let map = built(&b);
        let height = |id| match &map.objects.get(id).unwrap().geometry {
            ObjectGeometry::Line(line) => line.samples(Default::default()).unwrap()[0].point.z,
            other => panic!("{other:?}"),
        };
        assert!((height(&light) - 6.0).abs() < 1e-9);
        assert!(b.remove_object(&light) && !b.remove_object(&light));
        assert!(built(&b).rules.is_empty());
    }

    #[test]
    fn a_lane_is_under_the_lights_it_was_last_said_to_be() {
        let (mut b, roads, ..) = builder();
        let lanes = [0, 1].map(|index| LaneRef::new(roads[1].clone(), index));
        let lights = [0.0, 3.0].map(|y| {
            let bar = [Point3::new(130.0, y + 0.6, 5.0), Point3::new(130.0, y, 5.0)];
            (b.add_traffic_light_seen(&format!("{y}"), bar, 0.4, lanes.to_vec())).unwrap()
        });
        let held = |b: &MapBuilder| {
            let mut out = Vec::new();
            for rule in &b.rules {
                if let super::super::RuleSpec::TrafficLight {
                    lights,
                    lanes,
                    stop_line,
                } = rule
                {
                    out.push((lights.len(), lanes.len(), stop_line.is_some()));
                }
            }
            out
        };
        let before = held(&b);
        let said = |now: &[(usize, usize, bool)]| [&before[..], now].concat();
        b.add_traffic_light_rule(vec![lights[0].clone()], None, lanes.to_vec());
        b.set_traffic_lights(&lanes[0], lights.to_vec(), None)
            .unwrap();
        assert_eq!(held(&b), said(&[(1, 1, false), (2, 1, false)]));
        b.set_traffic_lights(&lanes[1], lights.to_vec(), None)
            .unwrap();
        assert_eq!(held(&b), said(&[(2, 2, false)]));
        let line = b.add_stop_line_at(&lanes[0], LaneEnd::End, 1.0).unwrap();
        b.set_traffic_lights(&lanes[0], lights.to_vec(), Some(line))
            .unwrap();
        assert_eq!(held(&b), said(&[(2, 1, false), (2, 1, true)]));
        b.set_traffic_lights(&lanes[1], Vec::new(), None).unwrap();
        assert_eq!(held(&b), said(&[(2, 1, true)]));
    }

    #[test]
    fn what_was_seen_stays_where_it_was_until_it_is_moved() {
        let (mut b, roads, ..) = builder();
        let lane = LaneRef::new(roads[1].clone(), 0);
        let across = |y: f64| [Point3::new(130.0, y, 5.0), Point3::new(130.0, y - 1.2, 5.0)];
        assert!((b.add_traffic_light_seen("x", across(0.6), 0.4, Vec::new())).is_err());
        let light = (b.add_traffic_light_seen("x", across(0.6), 0.4, vec![lane])).unwrap();
        let edge = |x: f64| [Point3::new(x, 4.0, 0.0), Point3::new(x, -4.0, 0.0)];
        let crossing = b.add_crosswalk_seen("y", edge(20.0), edge(24.0)).unwrap();

        let map = built(&b);
        let over = &map.objects.get(&crossing).unwrap().lanes;
        assert_eq!(over.len(), 2);
        assert!(over.iter().all(|lane| lane.is_of(&roads[0])));
        let red = |map: &Map| match &map.objects.get(&light).unwrap().kind {
            MapObjectKind::TrafficLight { head } => {
                let red = head.bulbs.iter();
                let mut red = red.filter(|it| it.color == crate::semantics::LightColor::Red);
                red.next().unwrap().position
            }
            other => panic!("{other:?}"),
        };
        // Right-hand traffic: red is on the left, over the middle of the road.
        assert!((red(&map) - Point3::new(130.0, 0.4, 5.2)).norm() < 1e-9);

        let to = |x: f64, y: f64, z: f64| ObjectEdit {
            position: Some(Point3::new(x, y, z)),
            ..ObjectEdit::default()
        };
        b.update_object(&light, &to(131.0, 0.0, 6.0)).unwrap();
        b.update_object(&crossing, &to(222.0, 0.0, 0.0)).unwrap();
        let higher = ObjectEdit {
            height: Some(7.0),
            ..ObjectEdit::default()
        };
        assert!(b.update_object(&light, &higher).is_err());
        let map = built(&b);
        assert!((red(&map) - Point3::new(131.0, 0.4, 6.2)).norm() < 1e-9);
        let over = &map.objects.get(&crossing).unwrap().lanes;
        assert!(over.iter().all(|lane| lane.is_of(&roads[2])));
        // The one goes with the lanes it is for; the other is over none, and stays.
        assert!(b.remove_road(&roads[1]).unwrap().contains(&light));
        b.remove_road(&roads[2]).unwrap();
        assert!(built(&b).objects.get(&crossing).unwrap().lanes.is_empty());
    }

    #[test]
    fn two_roads_come_apart() {
        let (mut b, roads, ..) = builder();
        assert_eq!(b.disconnect(&roads[1], &roads[0]).unwrap(), 2);
        assert_eq!(built(&b).connections.len(), 2);
    }
}
