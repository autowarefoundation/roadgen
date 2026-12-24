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
        let joined = self
            .operations
            .iter()
            .flat_map(|operation| match operation {
                ConnectOp::Direct { from, to } | ConnectOp::ViaJunction { from, to, .. } => {
                    [from, to]
                }
                ConnectOp::Walkway { from, to, .. } => [&from.0, &to.0],
            });
        let objects = self.objects.iter().flat_map(|(_, object)| match object {
            ObjectSpec::AcrossLane { lane, lanes, .. } => {
                std::iter::once(lane).chain(lanes).collect::<Vec<_>>()
            }
            ObjectSpec::AlongLane { lane, .. } => vec![lane],
            ObjectSpec::AcrossRoad { .. } => Vec::new(),
        });
        let rules = self.rules.iter().flat_map(|rule| match rule {
            RuleSpec::TrafficLight { lanes, .. } | RuleSpec::SpeedLimit { lanes, .. } => {
                lanes.iter().collect::<Vec<_>>()
            }
            RuleSpec::RightOfWay {
                right_of_way,
                yielding,
                ..
            } => right_of_way.iter().chain(yielding).collect(),
        });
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
        self.road_index = (self.roads.iter().enumerate())
            .map(|(index, draft)| (draft.id.clone(), index))
            .collect();
        self.operations.retain(|operation| match operation {
            ConnectOp::Direct { from, to } | ConnectOp::ViaJunction { from, to, .. } => {
                from.road != *road && to.road != *road
            }
            ConnectOp::Walkway { from, to, .. } => from.0.road != *road && to.0.road != *road,
        });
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
            })
            .map(|(id, _)| id.clone())
            .collect();
        for id in &gone {
            self.remove_object(id);
        }
        for (_, object) in &mut self.objects {
            if let ObjectSpec::AcrossLane { lanes, .. } = object {
                lanes.retain(|lane| lane.road != *road);
            }
        }
        for rule in &mut self.rules {
            match rule {
                RuleSpec::TrafficLight { lanes, .. } | RuleSpec::SpeedLimit { lanes, .. } => {
                    lanes.retain(|lane| lane.road != *road);
                }
                RuleSpec::RightOfWay {
                    right_of_way,
                    yielding,
                    ..
                } => {
                    right_of_way.retain(|lane| lane.road != *road);
                    yielding.retain(|lane| lane.road != *road);
                }
            }
        }
        self.drop_empty_rules();
        self.surface_features.retain(|held| held.road != *road);
        for (spans, _) in &mut self.structures {
            spans.retain(|span| span.road != *road);
        }
        self.structures.retain(|(spans, _)| !spans.is_empty());
        for interchange in &mut self.interchanges {
            interchange.roads.retain(|held| held != road);
        }
        let ours = format!("{}/", road.local_name());
        self.marking_styles
            .retain(|style| !style.lane.local_name().starts_with(&ours));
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
        self.operations.retain(|operation| match operation {
            ConnectOp::Direct { from, to } | ConnectOp::ViaJunction { from, to, .. } => {
                !between(from, to)
            }
            ConnectOp::Walkway { from, to, .. } => !between(&from.0, &to.0),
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
        self.object_index = (self.objects.iter().enumerate())
            .map(|(index, (id, _))| (id.clone(), index))
            .collect();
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
        self.evidence
            .retain(|held| held.element != IrRef::Object(id.clone()));
        true
    }

    fn drop_empty_rules(&mut self) {
        self.rules.retain(|rule| match rule {
            RuleSpec::TrafficLight { lights, lanes, .. } => !lights.is_empty() && !lanes.is_empty(),
            RuleSpec::RightOfWay {
                right_of_way,
                yielding,
                ..
            } => !right_of_way.is_empty() && !yielding.is_empty(),
            RuleSpec::SpeedLimit { lanes, .. } => !lanes.is_empty(),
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
        }
        self.objects[index].1 = spec;
        Ok(())
    }

    /// Takes a building that was stood where it was seen off the map. False when it is
    /// not one: what a grammar generated is changed by its rules.
    pub fn remove_building(&mut self, id: &BuildingId) -> bool {
        let before = self.buildings.len();
        self.buildings.retain(|(held, _)| held.id != *id);
        self.buildings.len() < before
    }

    /// Takes a rut, pothole or other surface feature off the map.
    pub fn remove_surface_feature(&mut self, id: &SurfaceFeatureId) -> bool {
        let before = self.surface_features.len();
        self.surface_features.retain(|held| held.id != *id);
        self.surface_features.len() < before
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::prelude::*;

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
    fn two_roads_come_apart() {
        let (mut b, roads, ..) = builder();
        assert_eq!(b.disconnect(&roads[1], &roads[0]).unwrap(), 2);
        assert_eq!(built(&b).connections.len(), 2);
    }
}
