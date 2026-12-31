//! Where one stops, and for what: which lanes a line on the road is across, and which a
//! traffic light is for.
//!
//! Neither a survey nor a detector says it of what it has: it has where a thing is and, of a
//! light, which way it looks. From that,
//!
//! - a stop line is for the lanes it is drawn across;
//! - a light is for the lanes it looks at, those that end before it, at the nearest place
//!   where a lane has to stop.

use crate::builder::LaneRef;
use crate::error::GeometryError;
use crate::geometry::Point3;
use crate::id::ObjectId;
use crate::map::Map;
use crate::semantics::{LaneType, MapObjectKind, ObjectGeometry};
use crate::topology::{LaneEnd, RoadLinkTarget};

type Plan = [f64; 2];

/// How far paint is above or below the road it is on at most, metres. Roads may be smoother
/// on a map than they are, and what goes over another is further away.
pub const SAME_ROAD: f64 = 2.0;

/// How far past the end of its road paint for it is, metres: a junction of the map begins
/// where its roads part, and that may be before the paint.
const INTO_JUNCTION: f64 = 12.0;

/// How low the lights for vehicles hang over the road at least, metres. Those for people on
/// foot are at some 2.5 m, and those for vehicles over 4.5 m, or 3.5 m at the narrowest.
const OVER_VEHICLES: f64 = 3.4;

/// How far ahead of where one stops the light one stops for is at most, metres.
const FAR_SIDE: f64 = 60.0;

/// How far to the side of a lane a light for it is at most, metres, where one stops: over
/// the other lanes of the road, or at the kerb. Further ahead it may be further aside.
const BESIDE: f64 = 15.0;

/// How many metres ahead a metre back is as good as: a light is seldom behind where one
/// stops for it, and one is as a rule across the junction.
const PASSED: f64 = 8.0;

/// How many metres further away one that looks square to where it is for is as good as.
const ASKEW: f64 = 40.0;

/// The cosine of how far from straight at them a light looks at those it is for at most.
const LOOKS_AT: f64 = 0.8;

/// A driving lane of a road, no turn through a junction, as one goes along it.
pub struct Approach {
    pub lane: LaneRef,
    /// The end of the road it leaves by.
    pub end: LaneEnd,
    line: Vec<Point3>,
    length: f64,
    /// Whether it ends at a junction.
    at_junction: bool,
    /// Where along it its stop line is, and that line.
    line_at: Option<(f64, ObjectId)>,
}

impl Approach {
    fn direction_at_end(&self) -> Plan {
        let [.., a, b] = self.line[..] else {
            return [1.0, 0.0];
        };
        unit(minus(plan(b), plan(a)))
    }

    /// Where one stops on it, and the way one goes there: at the line drawn across it, or
    /// where it ends at a junction.
    pub fn stop(&self) -> Option<(Point3, Plan)> {
        let end = *self.line.last()?;
        let Some((station, _)) = self.line_at.as_ref() else {
            return self.at_junction.then(|| (end, self.direction_at_end()));
        };
        let mut left = *station;
        for pair in self.line.windows(2) {
            let step = minus(plan(pair[1]), plan(pair[0]));
            let long = step[0].hypot(step[1]);
            if left <= long && long > 1e-9 {
                return Some((pair[0].lerp(pair[1], left / long), unit(step)));
            }
            left -= long;
        }
        Some((end, self.direction_at_end()))
    }

    /// The line it is known to have.
    pub fn stop_line(&self) -> Option<&ObjectId> {
        self.line_at.as_ref().map(|(_, id)| id)
    }

    /// Says that it has a line, so many metres along it.
    pub fn stop_at(&mut self, station: f64, line: ObjectId) {
        self.line_at = Some((station.min(self.length), line));
    }

    /// How far back from its end a place along it is, metres, and none past it.
    pub fn setback(&self, station: f64) -> f64 {
        (self.length - station).max(0.0)
    }

    /// How far along it goes over a line that is across it.
    fn over(&self, [from, to]: [Point3; 2]) -> Option<f64> {
        let middle = from.lerp(to, 0.5);
        let half = minus(plan(to), plan(middle));
        let along = unit(half);
        let mut station = 0.0;
        let mut found = None;
        let last = *self.line.last()?;
        let beyond = if self.at_junction { INTO_JUNCTION } else { 0.0 };
        let ahead = self.direction_at_end().map(|value| value * beyond);
        let past = Point3::new(last.x + ahead[0], last.y + ahead[1], last.z);
        let points: Vec<Point3> = self.line.iter().copied().chain([past]).collect();
        for pair in points.windows(2) {
            let (a, b) = (plan(pair[0]), plan(pair[1]));
            let step = minus(b, a);
            let long = step[0].hypot(step[1]);
            if long < 1e-9 {
                continue;
            }
            // a + t·step = middle + u·half
            let across = step[0] * half[1] - step[1] * half[0];
            if across.abs() > 1e-9 {
                let to = minus(plan(middle), a);
                let t = (to[0] * half[1] - to[1] * half[0]) / across;
                let u = (to[0] * step[1] - to[1] * step[0]) / across;
                if (0.0..=1.0).contains(&t) && u.abs() <= 1.0 {
                    let height = pair[0].lerp(pair[1], t).z;
                    found = Some((station + t * long, unit(step), height));
                }
            }
            station += long;
        }
        let (station, going, height) = found?;
        ((height - middle.z).abs() < SAME_ROAD && dot(going, along).abs() < 0.5).then_some(station)
    }
}

/// Every such lane of a map.
pub struct Approaches(pub Vec<Approach>);

impl Approaches {
    /// Those of a map, with the stop lines it has.
    pub fn of(map: &Map) -> Result<Approaches, GeometryError> {
        let sampling = map.metadata.sampling;
        let mut out = Vec::new();
        for lane in map.lanes.iter() {
            let Some(road) = map.road(&lane.road) else {
                continue;
            };
            if road.junction.is_some() || lane.lane_type != LaneType::Driving {
                continue;
            }
            let travel = lane.travel_geometry(sampling)?;
            let line = travel.centerline.to_polyline(sampling)?.points().to_vec();
            let steps = line.windows(2).map(|pair| {
                let step = minus(plan(pair[1]), plan(pair[0]));
                step[0].hypot(step[1])
            });
            let end = lane.direction.exit_end();
            let next = match end {
                LaneEnd::End => &road.link.successor,
                LaneEnd::Start => &road.link.predecessor,
            };
            out.push(Approach {
                lane: LaneRef::new(lane.road.clone(), lane.index),
                end,
                length: steps.sum(),
                line,
                at_junction: matches!(next, Some(RoadLinkTarget::Junction(_))),
                line_at: None,
            });
        }
        let mut out = Approaches(out);
        for object in map.objects.iter() {
            let (MapObjectKind::StopLine, ObjectGeometry::Line(line)) =
                (&object.kind, &object.geometry)
            else {
                continue;
            };
            let line = line.to_polyline(sampling)?;
            let [from, .., to] = line.points()[..] else {
                continue;
            };
            // The line of a lane is the one furthest along it.
            for approach in &mut out.0 {
                if !object.lanes.contains(&approach.lane.lane_id()) {
                    continue;
                }
                let Some(station) = approach.over([from, to]) else {
                    continue;
                };
                let held = approach.line_at.as_ref().map(|(held, _)| *held);
                if held.is_none_or(|held| station > held) {
                    approach.stop_at(station, object.id.clone());
                }
            }
        }
        Ok(out)
    }

    /// The lanes a line is drawn across, by their index, and how far along each it is,
    /// which may be some metres past the end of one that ends at a junction.
    pub fn across(&self, line: [Point3; 2]) -> Vec<(usize, f64)> {
        (self.0.iter().enumerate())
            .filter_map(|(index, approach)| Some((index, approach.over(line)?)))
            .collect()
    }

    /// The lanes a light is for, by their index: all those of the road, one way, whose
    /// place to stop is the nearest before it. `foot` is the middle of its housing's lower
    /// edge, and `looks` the ways it may look, of which it does one.
    pub fn before(&self, foot: Point3, looks: &[Plan]) -> Vec<usize> {
        let mut best: Option<(f64, &Approach)> = None;
        for way in &self.0 {
            let Some((at, going)) = way.stop() else {
                continue;
            };
            let away = minus(plan(foot), plan(at));
            let (ahead, aside) = (dot(away, going), dot(away, [-going[1], going[0]]).abs());
            let above = foot.z - at.z;
            // Where a road ends is only near where one stops on it: a light at the near
            // side may stand before that, and one before a line that is drawn does not.
            let before = match way.line_at {
                Some(_) => 3.0,
                None => 6.0,
            };
            let straight = (looks.iter())
                .map(|&look| -dot(look, going))
                .fold(-1.0, f64::max);
            if straight < LOOKS_AT
                || !(-before..=FAR_SIDE).contains(&ahead)
                || aside > BESIDE + 0.35 * ahead.max(0.0)
                || !(OVER_VEHICLES..=10.0).contains(&above)
            {
                continue;
            }
            let far = ahead.max(-PASSED * ahead) + 2.0 * aside + ASKEW * (1.0 - straight);
            if best.is_none_or(|(held, _)| far < held) {
                best = Some((far, way));
            }
        }
        let Some((_, best)) = best else {
            return Vec::new();
        };
        let same = |way: &Approach| way.lane.road == best.lane.road && way.end == best.end;
        (self.0.iter().enumerate())
            .filter(|(_, way)| same(way) && way.stop().is_some())
            .map(|(index, _)| index)
            .collect()
    }

    /// Whether a light hangs lower than any for vehicles over the nearest road.
    pub fn is_low(&self, foot: Point3) -> bool {
        let points = self.0.iter().flat_map(|way| &way.line);
        let near = points.min_by(|a, b| {
            let far = |at: &Point3| {
                let away = minus(plan(*at), plan(foot));
                dot(away, away)
            };
            far(a).total_cmp(&far(b))
        });
        near.is_some_and(|at| foot.z - at.z < OVER_VEHICLES)
    }
}

fn minus(a: Plan, b: Plan) -> Plan {
    [a[0] - b[0], a[1] - b[1]]
}

fn dot(a: Plan, b: Plan) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

fn plan(at: Point3) -> Plan {
    [at.x, at.y]
}

fn unit(a: Plan) -> Plan {
    let long = a[0].hypot(a[1]).max(1e-12);
    a.map(|value| value / long)
}
