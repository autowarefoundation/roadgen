//! What stands beside the road and is painted on it, and what grows there.
//!
//! A city that has them at all has them as shapes, each with a code for what it is
//! (`CityFurniture_function.xml`). The shape is a model like a building's. Three kinds are
//! more than that, for an export has a word for them: a traffic light, a stop line and a
//! crossing. What the model does not say of those is which lanes they are for, and that is
//! worked out from where they are and, of a light, which way it looks:
//!
//! - a stop line is for the lanes it is drawn across, and stands as far back from the end of
//!   each as it is drawn;
//! - a crossing is its bars, side by side across a road;
//! - a light is for the lanes it looks at, those that end before it, at the nearest place
//!   where a lane has to stop.

use std::collections::{BTreeMap, HashMap};
use std::path::Path;

use roadgen_core::builder::{LaneRef, MapBuilder};
use roadgen_core::geometry::plan::segments_cross;
use roadgen_core::geometry::Point3;
use roadgen_core::id::{ObjectId, RoadId};
use roadgen_core::map::Map;
use roadgen_core::semantics::{LaneType, SemanticClass};
use roadgen_core::topology::{LaneEnd, RoadLinkTarget};
use roadgen_core::trace::{IrRef, Relation, Trace};

use crate::frame::Frame;
use crate::gml::{Document, Growth, Thing};
use crate::models::{normal, Material, Model, Models};
use crate::network::Circle;
use crate::{ImportError, Notes};

type Plan = [f64; 2];

fn minus(a: Plan, b: Plan) -> Plan {
    [a[0] - b[0], a[1] - b[1]]
}

fn dot(a: Plan, b: Plan) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

/// A quarter turn to the left.
fn left_of(a: Plan) -> Plan {
    [-a[1], a[0]]
}

fn plan(at: Point3) -> Plan {
    [at.x, at.y]
}

/// What a thing is by its code.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Kind {
    StopLine,
    Crossing,
    /// Paint, a lid, a grating: what is flat in the ground, which the road's own surface
    /// is drawn over.
    Flat,
    Light,
    /// Anything else, which is a model and no more.
    Stands(SemanticClass),
}

fn kind(thing: &Thing) -> Kind {
    if thing.growth != Growth::None {
        return Kind::Stands(SemanticClass::Vegetation);
    }
    Kind::of(thing.function.unwrap_or_default())
}

impl Kind {
    fn of(code: u32) -> Kind {
        match code {
            1110 => Kind::Crossing,
            1120 => Kind::StopLine,
            // Paint; manholes and handholes; gutters; tactile paving.
            1000..=1999 | 5600..=5699 | 7100..=7399 | 8150 => Kind::Flat,
            4900..=4999 => Kind::Light,
            2000..=2999 => Kind::Stands(SemanticClass::Fence),
            3000..=3999 => Kind::Stands(SemanticClass::TrafficSign),
            4200 | 4800..=4899 => Kind::Stands(SemanticClass::Pole),
            _ => Kind::Stands(SemanticClass::Static),
        }
    }
}

/// The plain colour of what the document gives none.
fn plain(thing: &Thing) -> Material {
    match (thing.growth, kind(thing)) {
        (Growth::Tree, _) => Material::Plain("leaves", [70, 130, 45]),
        (Growth::Cover, _) => Material::Plain("plants", [85, 150, 55]),
        (_, Kind::Stands(SemanticClass::Static)) => Material::Plain("thing", [450, 450, 440]),
        _ => Material::Plain("metal", [520, 530, 530]),
    }
}

/// A flat piece of paint: its middle, which way it is long, and how far.
#[derive(Debug, Clone, Copy)]
struct Bar {
    middle: Point3,
    along: Plan,
    length: f64,
}

impl Bar {
    /// The smallest rectangle round some points that lies along one of their hull's sides;
    /// here one of the sides of the shape itself, which paint has straight ones of.
    fn round(points: &[Point3], sides: &[[Plan; 2]]) -> Option<Bar> {
        let mut best: Option<(f64, Bar)> = None;
        for [a, b] in sides {
            let side = minus(*b, *a);
            let long = side[0].hypot(side[1]);
            if long < 0.05 {
                continue;
            }
            let along = side.map(|value| value / long);
            let across = left_of(along);
            let reach = |axis: Plan| {
                let values = points.iter().map(|&at| dot(plan(at), axis));
                values.fold([f64::INFINITY, f64::NEG_INFINITY], |[low, high], value| {
                    [low.min(value), high.max(value)]
                })
            };
            let (u, v) = (reach(along), reach(across));
            let (length, width) = (u[1] - u[0], v[1] - v[0]);
            let area = length * width;
            if best.as_ref().is_some_and(|(held, _)| area >= *held) {
                continue;
            }
            let (at, off) = ((u[0] + u[1]) / 2.0, (v[0] + v[1]) / 2.0);
            let z = points.iter().map(|at| at.z).sum::<f64>() / points.len() as f64;
            let middle = Point3::new(
                along[0] * at + across[0] * off,
                along[1] * at + across[1] * off,
                z,
            );
            let (along, length) = if length >= width {
                (along, length)
            } else {
                (across, width)
            };
            best = Some((
                area,
                Bar {
                    middle,
                    along,
                    length,
                },
            ));
        }
        best.map(|(_, bar)| bar)
    }
}

/// The pieces a shape is in: the polygons that share corners, together.
fn pieces(polygons: &[Vec<Point3>]) -> Vec<Vec<usize>> {
    let mut of: Vec<usize> = (0..polygons.len()).collect();
    fn root(of: &mut [usize], mut at: usize) -> usize {
        while of[at] != at {
            of[at] = of[of[at]];
            at = of[at];
        }
        at
    }
    let mut first: HashMap<[i64; 3], usize> = HashMap::new();
    for (index, polygon) in polygons.iter().enumerate() {
        for at in polygon {
            let key = [at.x, at.y, at.z].map(|value| (value * 100.0).round() as i64);
            let held = *first.entry(key).or_insert(index);
            let (a, b) = (root(&mut of, held), root(&mut of, index));
            of[a.max(b)] = a.min(b);
        }
    }
    let mut out: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for index in 0..polygons.len() {
        let root = root(&mut of, index);
        out.entry(root).or_default().push(index);
    }
    out.into_values().collect()
}

/// The bars a piece of paint is.
fn bars(polygons: &[Vec<Point3>]) -> Vec<Bar> {
    let bar = |piece: Vec<usize>| {
        let points: Vec<Point3> = (piece.iter())
            .flat_map(|&index| polygons[index].iter().copied())
            .collect();
        let sides: Vec<[Plan; 2]> = (piece.iter())
            .flat_map(|&index| {
                let ring = &polygons[index];
                (0..ring.len()).map(|at| [plan(ring[at]), plan(ring[(at + 1) % ring.len()])])
            })
            .collect();
        Bar::round(&points, &sides)
    };
    pieces(polygons).into_iter().filter_map(bar).collect()
}

/// A crossing: the bars of it, side by side, taken together.
struct Zebra {
    middle: Point3,
    /// Along the road, the way its bars are long.
    along: Plan,
    /// How wide it is along the road, metres.
    width: f64,
    /// How far it goes from its middle to the one side, along [`left_of`] its `along`, and
    /// to the other.
    reach: [f64; 2],
}

impl Zebra {
    /// Its two edges, each from the one side to the other.
    fn edges(&self) -> [[Point3; 2]; 2] {
        let across = left_of(self.along);
        [-0.5, 0.5].map(|share| {
            self.reach.map(|aside| {
                let on = |axis: usize| across[axis] * aside + self.along[axis] * share * self.width;
                Point3::new(self.middle.x + on(0), self.middle.y + on(1), self.middle.z)
            })
        })
    }
}

/// How far apart the middles of two bars of one crossing are at most, metres. They are
/// painted at every 0.9 m or so.
const BETWEEN_BARS: f64 = 1.6;

/// The crossings some bars are.
fn zebras(bars: &[Bar]) -> Vec<Zebra> {
    let mut left: Vec<Bar> = bars
        .iter()
        .filter(|bar| bar.length > 1.5)
        .copied()
        .collect();
    let mut out = Vec::new();
    while let Some(first) = left.pop() {
        let mut group = vec![first];
        let mut next = 0;
        while next < group.len() {
            let bar = group[next];
            next += 1;
            left.retain(|other| {
                let away = minus(plan(other.middle), plan(bar.middle));
                let beside = dot(bar.along, other.along).abs() > 0.9
                    && dot(away, left_of(bar.along)).abs() < BETWEEN_BARS
                    && dot(away, bar.along).abs() < bar.length.min(other.length) / 2.0
                    && (other.middle.z - bar.middle.z).abs() < 0.5;
                if beside {
                    group.push(*other);
                }
                !beside
            });
        }
        if group.len() < 3 {
            continue;
        }
        let mut lengths: Vec<f64> = group.iter().map(|bar| bar.length).collect();
        lengths.sort_by(f64::total_cmp);
        let count = group.len() as f64;
        let sum = |of: fn(Point3) -> f64| group.iter().map(|bar| of(bar.middle)).sum::<f64>();
        let middle = Point3::new(
            sum(|at| at.x) / count,
            sum(|at| at.y) / count,
            sum(|at| at.z) / count,
        );
        let aside = (group.iter()).map(|bar| {
            let away = minus(plan(bar.middle), plan(middle));
            dot(away, left_of(first.along))
        });
        out.push(Zebra {
            middle,
            along: first.along,
            reach: [
                aside.clone().fold(0.0, f64::max) + 0.25,
                aside.fold(0.0, f64::min) - 0.25,
            ],
            width: lengths[lengths.len() / 2],
        });
    }
    out
}

/// The housing of a traffic light.
#[derive(Debug, Clone)]
struct Head {
    /// The middle of its lower edge.
    foot: Point3,
    /// The ways it may look: one, or both ways along it where its back is like its front.
    looks: Vec<Plan>,
    width: f64,
    height: f64,
}

/// The housing among the pieces of a light: a delivery may have the post with it.
fn head(polygons: &[Vec<Point3>]) -> Option<Head> {
    let tall = |points: &mut dyn Iterator<Item = Point3>| {
        points.fold([f64::INFINITY, f64::NEG_INFINITY], |[low, high], at| {
            [low.min(at.z), high.max(at.z)]
        })
    };
    let [low, high] = tall(&mut polygons.iter().flatten().copied());
    if high - low <= TALLEST_HEAD {
        return housing(&polygons.iter().collect::<Vec<_>>());
    }
    let found = pieces(polygons).into_iter().filter_map(|piece| {
        let of: Vec<&Vec<Point3>> = piece.iter().map(|&index| &polygons[index]).collect();
        let [low, high] = tall(&mut of.iter().flat_map(|it| it.iter().copied()));
        let head = (high - low <= TALLEST_HEAD).then(|| housing(&of))??;
        let size = head.width.max(head.height);
        ((0.6..=2.5).contains(&size) && head.width.min(head.height) > 0.2)
            .then_some((piece.len(), head))
    });
    found.max_by_key(|(count, _)| *count).map(|(_, head)| head)
}

/// How high a housing is at most, metres: three lamps and an arrow under them.
const TALLEST_HEAD: f64 = 2.0;

fn housing(polygons: &[&Vec<Point3>]) -> Option<Head> {
    // Its sides are square to one another, so the way they face, four times round, is one
    // way for them all.
    let faces: Vec<(Plan, f64)> = (polygons.iter())
        .filter(|ring| ring.len() > 2)
        .map(|ring| normal(ring))
        .filter_map(|[x, y, z]| {
            let flat = x.hypot(y);
            (flat > 1e-6 && flat > z.abs()).then_some(([x / flat, y / flat], flat))
        })
        .collect();
    let (mut c, mut s) = (0.0, 0.0);
    for ([x, y], area) in &faces {
        let angle = 4.0 * y.atan2(*x);
        c += area * angle.cos();
        s += area * angle.sin();
    }
    if faces.is_empty() {
        return None;
    }
    let turn = s.atan2(c) / 4.0;
    let axes = [[turn.cos(), turn.sin()], left_of([turn.cos(), turn.sin()])];
    // It is widest where the lamps are.
    let area = |axis: Plan| -> f64 {
        let on = |(way, area): &(Plan, f64)| {
            let square = dot(*way, axis).abs();
            if square > 0.9 {
                *area
            } else {
                0.0
            }
        };
        faces.iter().map(on).sum()
    };
    let axis = if area(axes[0]) >= area(axes[1]) {
        axes[0]
    } else {
        axes[1]
    };
    let reach = |axis: Plan| {
        let values = polygons.iter().flat_map(|ring| ring.iter());
        values.fold([f64::INFINITY, f64::NEG_INFINITY], |[low, high], &at| {
            let value = dot(plan(at), axis);
            [low.min(value), high.max(value)]
        })
    };
    let across = left_of(axis);
    let (u, v) = (reach(axis), reach(across));
    let heights = polygons.iter().flat_map(|ring| ring.iter()).map(|at| at.z);
    let low = heights.clone().fold(f64::INFINITY, f64::min);
    let high = heights.fold(f64::NEG_INFINITY, f64::max);
    let (at, off) = ((u[0] + u[1]) / 2.0, (v[0] + v[1]) / 2.0);
    // The lamps and their visors are many small faces, and the back of it is a plate.
    let side = |sign: f64| {
        let on = (faces.iter()).filter(|(way, _)| sign * dot(*way, axis) > 0.9);
        on.fold((0usize, 0.0f64), |(count, largest), (_, area)| {
            (count + 1, largest.max(*area))
        })
    };
    let ((ahead, plate), (behind, back)) = (side(1.0), side(-1.0));
    let behind_it = [-axis[0], -axis[1]];
    let looks = if ahead as f64 > 1.5 * behind as f64 || (ahead > behind && plate < back) {
        vec![axis]
    } else if behind as f64 > 1.5 * ahead as f64 || (behind > ahead && back < plate) {
        vec![behind_it]
    } else {
        vec![axis, behind_it]
    };
    Some(Head {
        foot: Point3::new(
            axis[0] * at + across[0] * off,
            axis[1] * at + across[1] * off,
            low,
        ),
        looks,
        width: v[1] - v[0],
        height: high - low,
    })
}

/// A driving lane of a road, the way it is driven.
struct Way {
    lane: LaneRef,
    end: LaneEnd,
    line: Vec<Point3>,
    length: f64,
    /// Whether it ends at a junction.
    stops: bool,
    /// Where along it the stop line is that was found for it, and that line.
    line_at: Option<(f64, ObjectId)>,
}

/// Where a line is met: how far along, the way it goes there and its height.
struct Met {
    station: f64,
    going: Plan,
    at: Point3,
}

impl Way {
    fn direction_at_end(&self) -> Plan {
        let [.., a, b] = self.line[..] else {
            return [1.0, 0.0];
        };
        unit(minus(plan(b), plan(a)))
    }

    /// Where it goes over a bar, itself or carried on for `beyond` metres past its end.
    fn over(&self, bar: &Bar, beyond: f64) -> Option<Met> {
        let half = bar.along.map(|value| value * bar.length / 2.0);
        let middle = plan(bar.middle);
        let mut station = 0.0;
        let mut found: Option<Met> = None;
        let last = *self.line.last()?;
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
                let to = minus(middle, a);
                let t = (to[0] * half[1] - to[1] * half[0]) / across;
                let u = (to[0] * step[1] - to[1] * step[0]) / across;
                if (0.0..=1.0).contains(&t) && u.abs() <= 1.0 {
                    found = Some(Met {
                        station: station + t * long,
                        going: unit(step),
                        at: pair[0].lerp(pair[1], t),
                    });
                }
            }
            station += long;
        }
        found.filter(|met| (met.at.z - bar.middle.z).abs() < SAME_ROAD)
    }
}

fn unit(a: Plan) -> Plan {
    let long = a[0].hypot(a[1]).max(1e-12);
    a.map(|value| value / long)
}

/// How far paint is above or below the road it is on at most, metres. The roads read are
/// smoothed, and what goes over another is further away.
const SAME_ROAD: f64 = 2.0;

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

struct Ways(Vec<Way>);

impl Ways {
    fn of(map: &Map) -> Result<Ways, ImportError> {
        let sampling = map.metadata.sampling;
        let mut out = Vec::new();
        for lane in map.lanes.iter() {
            let Some(road) = map.road(&lane.road) else {
                continue;
            };
            if road.junction.is_some() || lane.lane_type != LaneType::Driving {
                continue;
            }
            let travel = lane
                .travel_geometry(sampling)
                .map_err(ImportError::invalid)?;
            let line = (travel.centerline.to_polyline(sampling)).map_err(ImportError::invalid)?;
            let line = line.points().to_vec();
            let steps = line.windows(2).map(|pair| {
                let step = minus(plan(pair[1]), plan(pair[0]));
                step[0].hypot(step[1])
            });
            let end = lane.direction.exit_end();
            let next = match end {
                LaneEnd::End => &road.link.successor,
                LaneEnd::Start => &road.link.predecessor,
            };
            out.push(Way {
                lane: LaneRef::new(lane.road.clone(), lane.index),
                end,
                length: steps.sum(),
                line,
                stops: matches!(next, Some(RoadLinkTarget::Junction(_))),
                line_at: None,
            });
        }
        Ok(Ways(out))
    }

    /// The lanes a light is for: all those of the road, one way, whose place to stop is the
    /// nearest before it.
    fn before(&self, head: &Head) -> Vec<usize> {
        let mut best: Option<(f64, &Way)> = None;
        for way in &self.0 {
            let Some((at, going)) = way.stop() else {
                continue;
            };
            let away = minus(plan(head.foot), plan(at));
            let (ahead, aside) = (dot(away, going), dot(away, left_of(going)).abs());
            let above = head.foot.z - at.z;
            // Where a road ends is only near where one stops on it: a light at the near
            // side may stand before that, and one before a line that is drawn does not.
            let before = match way.line_at {
                Some(_) => 3.0,
                None => 6.0,
            };
            let straight = (head.looks.iter())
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
        let same = |way: &Way| way.lane.road == best.lane.road && way.end == best.end;
        (self.0.iter().enumerate())
            .filter(|(_, way)| same(way) && way.stop().is_some())
            .map(|(index, _)| index)
            .collect()
    }

    /// Whether a light hangs lower than any for vehicles over the nearest road.
    fn is_low(&self, head: &Head) -> bool {
        let points = self.0.iter().flat_map(|way| &way.line);
        let near = points.min_by(|a, b| {
            let far = |at: &Point3| {
                let away = minus(plan(*at), plan(head.foot));
                dot(away, away)
            };
            far(a).total_cmp(&far(b))
        });
        near.is_some_and(|at| head.foot.z - at.z < OVER_VEHICLES)
    }
}

/// The cosine of how far from straight at them a light looks at those it is for at most.
const LOOKS_AT: f64 = 0.8;

impl Way {
    /// Where one stops on it, and the way one goes there: at the line drawn across it, or
    /// where it ends at a junction.
    fn stop(&self) -> Option<(Point3, Plan)> {
        let end = *self.line.last()?;
        let Some((station, _)) = self.line_at.as_ref() else {
            return self.stops.then(|| (end, self.direction_at_end()));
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
}

/// Puts what is beside the road, on it and round it on the map: what an export has a word
/// for on the builder, and the models in the town, if there is a folder for them.
#[allow(clippy::too_many_arguments)]
pub fn put_things(
    builder: &mut MapBuilder,
    town: &mut Map,
    held: &Document,
    frame: &Frame,
    circle: Option<Circle>,
    folder: Option<&Path>,
    notes: &mut Notes,
    trace: &mut Trace,
) -> Result<(), ImportError> {
    let mut formless = 0;
    let mut there: Vec<(&Thing, Kind, Point3, Vec<Vec<Point3>>)> = Vec::new();
    for thing in &held.things {
        let polygons = (thing.faces.iter())
            .map(|face| (face.polygon.exterior.iter().map(|&at| frame.place(at))).collect())
            .collect::<Result<Vec<Vec<Point3>>, _>>()?;
        let Some([low, high]) = extent(&polygons) else {
            formless += 1;
            continue;
        };
        let middle = low.lerp(high, 0.5);
        if circle.is_none_or(|circle| circle.holds(plan(middle))) {
            let foot = Point3::new(middle.x, middle.y, low.z);
            there.push((thing, kind(thing), foot, polygons));
        }
    }
    if formless > 0 {
        notes.note(format!(
            "{formless} pieces of furniture or plants have no shape in place and are left out"
        ));
    }
    let lights = on_the_road(builder, &there, notes, trace)?;

    let flat = |kind: &Kind| matches!(kind, Kind::Flat | Kind::StopLine | Kind::Crossing);
    let lids = (there.iter())
        .filter(|(_, kind, ..)| *kind == Kind::Flat)
        .count();
    if lids > 0 {
        notes.note(format!(
            "{lids} things that are flat in the ground (paint that is no stop line and no \
             crossing, lids, gutters) are left out, for the road is drawn over them"
        ));
    }
    let Some(folder) = folder else {
        let standing = there.len() - there.iter().filter(|(_, kind, ..)| flat(kind)).count();
        if standing > 0 {
            notes.note(format!(
                "{standing} pieces of furniture and plants are only models, which `models` \
                 is to say a folder for"
            ));
        }
        return Ok(());
    };
    let mut furniture = Models::new(folder, "furniture", &held.pictures);
    let mut plants = Models::new(folder, "plants", &held.pictures);
    let mut signs = 0;
    for (thing, kind, foot, _) in &there {
        let (class, element) = match kind {
            Kind::Light => {
                let light = lights.get(thing.id.as_str());
                (SemanticClass::TrafficLight, light.cloned())
            }
            Kind::Stands(class) => (*class, None),
            _ => continue,
        };
        let (theme, models) = match thing.growth {
            Growth::None => ("furniture", &mut furniture),
            _ => ("vegetation", &mut plants),
        };
        let colour = plain(thing);
        let faces: Vec<_> = thing.faces.iter().map(|face| (face, colour)).collect();
        let model = Model {
            id: &thing.id,
            element: element.map(IrRef::Object),
            class,
            method: format!(
                "CityGML LOD{}",
                faces.first().map_or(0, |(face, _)| face.lod)
            ),
            source: format!("citygml {theme}:{}", thing.id),
        };
        let stood = models.stand(town, model, &faces, *foot, frame, notes)?;
        signs += usize::from(stood && class == SemanticClass::TrafficSign);
    }
    furniture.finish("pieces of street furniture stand as models", notes);
    plants.finish("trees and beds of plants stand as models", notes);
    if signs > 0 {
        notes.note(format!(
            "{signs} of them are signs, which the model does not say the meaning of: they are \
             seen and not in force"
        ));
    }
    Ok(())
}

fn extent(polygons: &[Vec<Point3>]) -> Option<[Point3; 2]> {
    let mut points = polygons.iter().flatten().copied();
    let first = points.next()?;
    Some(points.fold([first, first], |[low, high], at| {
        [
            Point3::new(low.x.min(at.x), low.y.min(at.y), low.z.min(at.z)),
            Point3::new(high.x.max(at.x), high.y.max(at.y), high.z.max(at.z)),
        ]
    }))
}

/// Puts the stop lines, the crossings and the lights on the builder, and says which light
/// each of the lights' models is of, by its `gml:id`.
fn on_the_road<'a>(
    builder: &mut MapBuilder,
    there: &[(&'a Thing, Kind, Point3, Vec<Vec<Point3>>)],
    notes: &mut Notes,
    trace: &mut Trace,
) -> Result<HashMap<&'a str, ObjectId>, ImportError> {
    let of = |wanted: Kind| there.iter().filter(move |(_, kind, ..)| *kind == wanted);
    let mut lit = HashMap::new();
    if ![Kind::StopLine, Kind::Crossing, Kind::Light]
        .into_iter()
        .any(|kind| of(kind).next().is_some())
    {
        return Ok(lit);
    }
    let map = builder.clone().finish().map_err(ImportError::invalid)?;
    let map = map.as_map();
    let mut ways = Ways::of(map)?;

    // The line of a lane is the one furthest along it.
    let mut lines: BTreeMap<usize, (f64, &str)> = BTreeMap::new();
    let (mut drawn, mut stray) = (0, 0);
    for (thing, .., polygons) in of(Kind::StopLine) {
        for bar in bars(polygons).iter().filter(|bar| bar.length > 1.5) {
            drawn += 1;
            let over = ways.0.iter().enumerate().filter_map(|(index, way)| {
                let beyond = if way.stops { INTO_JUNCTION } else { 0.0 };
                let met = way.over(bar, beyond)?;
                (dot(met.going, bar.along).abs() < 0.5).then_some((index, met.station))
            });
            let mut any = false;
            for (index, station) in over {
                any = true;
                let held = lines.entry(index).or_insert((station, &thing.id));
                if station > held.0 {
                    *held = (station, &thing.id);
                }
            }
            stray += usize::from(!any);
        }
    }
    for (index, (station, source)) in &lines {
        let way = &mut ways.0[*index];
        let setback = (way.length - station).max(0.0);
        let id = (builder.add_stop_line_at(&way.lane, way.end, setback))
            .map_err(ImportError::invalid)?;
        trace.link(id.clone(), format!("furniture:{source}"), Relation::Part);
        way.line_at = Some((station.min(way.length), id));
    }
    if drawn > 0 {
        notes.note(format!(
            "{drawn} stop lines are drawn across {} lanes; {stray} of them are across none \
             that is read, and are left out",
            lines.len()
        ));
    }

    let (mut crossings, mut placed, mut within) = (0, 0, 0);
    for (thing, .., polygons) in of(Kind::Crossing) {
        for zebra in zebras(&bars(polygons)) {
            crossings += 1;
            let id = if let Some((road, fraction)) = crossed(map, &zebra)? {
                // Two at one place are one.
                let Ok(id) = builder.add_crosswalk(&road, fraction, zebra.width) else {
                    continue;
                };
                placed += 1;
                id
            } else if turned_across(map, &zebra)? {
                within += 1;
                let [left, right] = zebra.edges();
                (builder.add_crosswalk_seen(&format!("{}/{within}", thing.id), left, right))
                    .map_err(ImportError::invalid)?
            } else {
                continue;
            };
            trace.link(id, format!("furniture:{}", thing.id), Relation::Part);
        }
    }
    if crossings > 0 {
        notes.note(format!(
            "of {crossings} crossings {placed} are across a road and {within} are in a \
             junction; {} are across neither, and are left out",
            crossings - placed - within
        ));
    }

    let (mut low, mut strange, mut unsure) = (0, 0, 0);
    let mut lanes_lit: BTreeMap<usize, Vec<ObjectId>> = BTreeMap::new();
    for (thing, .., polygons) in of(Kind::Light) {
        let Some(head) = head(polygons) else {
            strange += 1;
            continue;
        };
        if ways.is_low(&head) {
            low += 1;
            continue;
        }
        let lanes = ways.before(&head);
        let Some(&first) = lanes.first() else {
            strange += 1;
            continue;
        };
        unsure += usize::from(head.looks.len() > 1);
        let (_, going) = ways.0[first]
            .stop()
            .expect("a lane a light is for has a stop");
        let look = (head.looks.iter().copied())
            .min_by(|a, b| dot(*a, going).total_cmp(&dot(*b, going)))
            .expect("a light looks somewhere");
        // Whoever looks at it has their left on the right of the way it looks.
        let left = left_of([-look[0], -look[1]]).map(|value| value * head.width / 2.0);
        let end = |sign: f64| {
            let at = head.foot;
            Point3::new(at.x + sign * left[0], at.y + sign * left[1], at.z)
        };
        let of = lanes.iter().map(|&index| ways.0[index].lane.clone());
        let id = builder
            .add_traffic_light_seen(&thing.id, [end(1.0), end(-1.0)], head.height, of.collect())
            .map_err(ImportError::invalid)?;
        trace.link(
            id.clone(),
            format!("furniture:{}", thing.id),
            Relation::Exact,
        );
        for index in lanes {
            lanes_lit.entry(index).or_default().push(id.clone());
        }
        lit.insert(thing.id.as_str(), id);
    }
    // Lanes with the same lights and no line of their own are under one rule.
    let mut plain: BTreeMap<Vec<String>, (Vec<ObjectId>, Vec<LaneRef>)> = BTreeMap::new();
    for (index, lights) in lanes_lit {
        let way = &ways.0[index];
        match &way.line_at {
            Some((_, line)) => {
                builder.add_traffic_light_rule(lights, Some(line.clone()), vec![way.lane.clone()]);
            }
            None => {
                let key = lights.iter().map(ToString::to_string).collect();
                let held = plain.entry(key).or_insert_with(|| (lights, Vec::new()));
                held.1.push(way.lane.clone());
            }
        }
    }
    for (lights, lanes) in plain.into_values() {
        builder.add_traffic_light_rule(lights, None, lanes);
    }
    let all = of(Kind::Light).count();
    if all > 0 {
        notes.note(format!(
            "{} of {all} traffic lights are for the lanes they look at, those that stop \
             nearest before them; {low} are for people on foot, by how low they are, and \
             {strange} look at no road that is read",
            lit.len()
        ));
    }
    if unsure > 0 {
        notes.note(format!(
            "{unsure} traffic lights are as plain at the back as at the front, and look at \
             the nearer road of the two"
        ));
    }
    Ok(lit)
}

/// Whether a turn through a junction goes across a crossing.
fn turned_across(map: &Map, zebra: &Zebra) -> Result<bool, ImportError> {
    let across = left_of(zebra.along);
    let [a, b] = (zebra.reach).map(|aside| {
        let at = zebra.middle;
        [at.x + across[0] * aside, at.y + across[1] * aside]
    });
    for road in map.roads.iter().filter(|road| road.is_connector()) {
        let line = (road.reference_line.to_polyline(map.metadata.sampling))
            .map_err(ImportError::invalid)?;
        let crosses = line.points().windows(2).any(|pair| {
            (pair[0].z - zebra.middle.z).abs() < SAME_ROAD
                && segments_cross(plan(pair[0]), plan(pair[1]), a, b)
        });
        if crosses {
            return Ok(true);
        }
    }
    Ok(false)
}

/// The road a crossing is across, and what share of its length it is along it.
fn crossed(map: &Map, zebra: &Zebra) -> Result<Option<(RoadId, f64)>, ImportError> {
    let at = plan(zebra.middle);
    let mut best: Option<(f64, RoadId, f64)> = None;
    for road in map.roads.iter().filter(|road| road.junction.is_none()) {
        let line = (road.reference_line.to_polyline(map.metadata.sampling))
            .map_err(ImportError::invalid)?;
        let points = line.points();
        let mut from = 0.0;
        for pair in points.windows(2) {
            let step = minus(plan(pair[1]), plan(pair[0]));
            let long = step[0].hypot(step[1]);
            if long < 1e-9 {
                continue;
            }
            let going = unit(step);
            let away = minus(at, plan(pair[0]));
            let along = dot(away, going);
            let aside = dot(away, left_of(going)).abs();
            let on = along.clamp(0.0, long);
            // One that is part way over the end is moved onto the road.
            let past = (along - on).abs();
            let z = pair[0].lerp(pair[1], on / long).z;
            if past <= zebra.width / 2.0
                && aside < 4.0
                && dot(going, zebra.along).abs() > 0.8
                && (z - zebra.middle.z).abs() < SAME_ROAD
                && best.as_ref().is_none_or(|(held, ..)| aside + past < *held)
            {
                best = Some((aside + past, road.id.clone(), from + on));
            }
            from += long;
        }
    }
    let Some((_, road, station)) = best else {
        return Ok(None);
    };
    let length = map.road(&road).map(|road| road.horizontal_length());
    let length = length.transpose().map_err(ImportError::invalid)?;
    Ok(length.map(|length| (road, (station / length.max(1e-9)).clamp(0.0, 1.0))))
}
