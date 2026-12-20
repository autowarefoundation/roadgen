//! The cross-sections, from `<lanes>`.
//!
//! A `<laneSection>` is a cross-section and a `<lane>` is a lane: the same two
//! things the IR has, so most of this is a rename. The work is in the width. An
//! OpenDRIVE `<width>` is a free cubic and the IR's [`WidthProfile`] is a taper
//! between positive knots, which is a narrower thing on purpose — see the width
//! module's own account of why. So a width is read as the taper it is when it is
//! one, and sampled into a straight one when it is not, and a width that reaches
//! zero is held at a floor rather than allowed to cross it. Each of those is
//! reported.
//!
//! Which way a lane runs is not in a 1.7 document at all: it follows from the side
//! the lane is on and the rule of the road, which is exactly how the IR decides the
//! side from the direction, run backwards.

use opendrive::lane::lane_choice::LaneChoice;
use opendrive::lane::lane_section::LaneSection;
use opendrive::lane::lane_type::LaneType as OdLaneType;
use opendrive::lane::road_mark::color::Color;
use opendrive::lane::road_mark::type_simplified::TypeSimplified;
use opendrive::lane::road_mark::RoadMark;
use opendrive::lane::Lane as OdLane;
use opendrive::road::unit::SpeedUnit;
use opendrive::road::Road as OdRoad;
use uom::si::length::meter;

use roadgen_core::builder::LaneSpec;
use roadgen_core::geometry::{
    LaneHeight, Poly3Piece, Poly3Profile, SamplingConfig, Taper, WidthProfile,
};
use roadgen_core::id::RoadId;
use roadgen_core::map::TrafficHandedness;
use roadgen_core::semantics::{
    BoundaryMarking, LaneType, MarkingColor, Pavement, PavementProfile, RoadMarking,
};
use roadgen_core::topology::{Direction, LateralSide};
use roadgen_core::units::{PositiveWidth, SpeedLimit};
use roadgen_core::validation::IMPORTED_POSITION_TOLERANCE;

use super::Approximations;
use crate::error::ImportError;

/// The narrowest a lane is allowed to be, metres.
///
/// A millimetre, a tenth of the [`IMPORTED_POSITION_TOLERANCE`] the map is
/// validated to: a lane the document takes to nothing is held here instead, which
/// is below anything a consumer draws and above the zero `PositiveWidth` refuses,
/// and moves the lanes beyond it well within the tolerance.
const MIN_WIDTH: f64 = IMPORTED_POSITION_TOLERANCE / 10.0;

/// One `<laneSection>`: its lanes as the layout takes them, and the number the
/// document gave each — outwards from the reference line on each side, which is
/// the order the layout stacks them in.
pub struct Section {
    pub station: f64,
    pub specs: Vec<LaneSpec>,
    pub opendrive_ids: Vec<i64>,
    /// The lane offset as this section sees it — see [`section_offset`].
    pub lane_offset: Poly3Profile,
}

/// The road's sections, each with its lanes as specs.
pub fn sections(
    road_id: &RoadId,
    road: &OdRoad,
    length: f64,
    lane_offset: &Poly3Profile,
    handedness: TrafficHandedness,
    config: SamplingConfig,
    approximations: &mut Approximations,
) -> Result<Vec<Section>, ImportError> {
    let sections: Vec<&LaneSection> = road.lanes.lane_section.iter().collect();
    let mut built = Vec::with_capacity(sections.len());

    for (index, section) in sections.iter().enumerate() {
        let end = sections.get(index + 1).map(|next| next.s).unwrap_or(length);
        if end - section.s <= 0.0 {
            return Err(ImportError::Inconsistent(format!(
                "road {}: the lane section at s={} has no length",
                road.id, section.s
            )));
        }
        let lane_offset = section_offset(lane_offset, end);
        let mut reader = SectionReader {
            road: road_id,
            section,
            range: (section.s, end),
            lane_offset: &lane_offset,
            handedness,
            config,
            approximations,
        };
        let (mut specs, mut opendrive_ids) = (Vec::new(), Vec::new());
        // The lane the map's handedness puts forward traffic on comes first, then
        // the other side; each side outwards from the reference line.
        let forward_side = handedness.side_for(Direction::Forward);
        for side in [forward_side, forward_side.opposite()] {
            for (id, spec) in reader.side(side)? {
                opendrive_ids.push(id);
                specs.push(spec);
            }
        }
        built.push(Section {
            station: section.s,
            specs,
            opendrive_ids,
            lane_offset,
        });
    }
    Ok(built)
}

/// The lane offset as the section ending at `end` sees it.
///
/// A `<laneOffset>` may jump where a section ends: CARLA's junction roads open with
/// a short section of `none` lanes and an offset that cancels their width, and the
/// offset drops back to zero where the next section begins. The station a section
/// ends at is the next section's first, and the profile, asked about it, answers
/// with the piece that starts there — the next section's offset, not this one's, so
/// this section's last cross-section would stand metres from where it should. A
/// piece that starts where the section ends is the next section's to use, and is
/// left out here.
fn section_offset(lane_offset: &Poly3Profile, end: f64) -> Poly3Profile {
    let pieces = lane_offset.pieces();
    let within = pieces
        .iter()
        .take_while(|piece| piece.station < end - SECTION_JOIN)
        .count();
    if within == 0 || within == pieces.len() {
        return lane_offset.clone();
    }
    Poly3Profile::new(pieces[..within].iter().copied())
        .expect("the pieces of a profile are already finite")
}

/// How close to a section's end a `<laneOffset>` may start and still be taken to
/// start where the next section does, metres. Writers round the two stations
/// separately; a micrometre is far below any length a document means.
const SECTION_JOIN: f64 = 1e-6;

/// Reads the lanes of one side of one section.
struct SectionReader<'a> {
    road: &'a RoadId,
    section: &'a LaneSection,
    range: (f64, f64),
    lane_offset: &'a Poly3Profile,
    handedness: TrafficHandedness,
    config: SamplingConfig,
    approximations: &'a mut Approximations,
}

impl SectionReader<'_> {
    /// The lanes of one side, innermost first.
    fn side(&mut self, side: LateralSide) -> Result<Vec<(i64, LaneSpec)>, ImportError> {
        let mut lanes: Vec<(i64, &OdLane)> = super::numbered_lanes(self.section)
            .filter(|(id, _)| (*id > 0) == (side == LateralSide::Left))
            .collect();
        // Outwards: ascending on the left, descending on the right.
        lanes.sort_by_key(|(id, _)| id.abs());
        for (expected, (id, _)) in lanes.iter().enumerate() {
            if id.unsigned_abs() as usize != expected + 1 {
                return Err(ImportError::Inconsistent(format!(
                    "road {}: the {} lanes of the section at s={} are not numbered 1, 2, … \
                     outwards",
                    self.road,
                    side.as_str(),
                    self.section.s
                )));
            }
        }

        let direction = if self.handedness.side_for(Direction::Forward) == side {
            Direction::Forward
        } else {
            Direction::Backward
        };
        // The marking on the reference-line side of the innermost lane is the
        // centre lane's; every other lane's inner marking is its neighbour's outer.
        let mut inner_marking = self
            .section
            .center
            .lane
            .first()
            .base
            .road_mark
            .first()
            .map(|mark| self.marking(mark))
            .unwrap_or(BoundaryMarking::new(RoadMarking::None, MarkingColor::White));
        let mut inner_widths: Vec<WidthProfile> = Vec::new();
        let mut entries = Vec::with_capacity(lanes.len());

        for (id, lane) in lanes {
            let width = self.width(id, lane, side, &inner_widths)?;
            let outer_marking = match lane.road_mark.first() {
                Some(mark) => {
                    if lane.road_mark.len() > 1 {
                        self.approximations.count(
                            "a lane boundary has one marking in the IR, so {n} lanes whose \
                             `<roadMark>` changes along them keep their first",
                        );
                    }
                    self.marking(mark)
                }
                None => BoundaryMarking::new(RoadMarking::None, MarkingColor::White),
            };
            let (left_marking, right_marking) = match side {
                LateralSide::Left => (outer_marking, inner_marking),
                LateralSide::Right => (inner_marking, outer_marking),
            };
            let mut spec = LaneSpec::new(width.clone(), direction)
                .with_type(self.lane_type(&lane.r#type))
                .with_side(side)
                .with_markings(left_marking, right_marking);
            if !lane.height.is_empty() {
                // `sOffset` counts from the section's start; the IR's stations
                // count from the road's.
                let knots = lane.height.iter().map(|height| {
                    (
                        self.range.0 + height.s_offset.get::<meter>(),
                        height.inner.get::<meter>(),
                        height.outer.get::<meter>(),
                    )
                });
                spec = spec.with_height(LaneHeight::new(knots)?);
            }
            if let Some(speed) = lane.speed.first() {
                match SpeedLimit::from_mps(to_mps(speed.max, speed.unit.as_ref())) {
                    Ok(limit) => spec = spec.with_speed_limit(limit),
                    Err(_) => self.approximations.count(
                        "a speed limit is a positive speed in the IR, so the `<speed>` of \
                         {n} lanes that state none is dropped",
                    ),
                }
            }
            entries.push((id, spec));
            inner_marking = outer_marking;
            inner_widths.push(width);
        }
        Ok(entries)
    }

    /// The lane's width along the section, as a profile the IR can hold.
    fn width(
        &mut self,
        id: i64,
        lane: &OdLane,
        side: LateralSide,
        inner: &[WidthProfile],
    ) -> Result<WidthProfile, ImportError> {
        let (start, end) = self.range;
        // Each piece rebased onto the road's own station, which is what a
        // profile's knots are measured in.
        let mut widths: Vec<Poly3Piece> = Vec::new();
        let mut borders: Vec<Poly3Piece> = Vec::new();
        for choice in &lane.choice {
            match choice {
                LaneChoice::Width(w) => widths.push(Poly3Piece::new(
                    start + w.s_offset.get::<meter>(),
                    w.a,
                    w.b,
                    w.c,
                    w.d,
                )),
                LaneChoice::Border(b) => borders.push(Poly3Piece::new(
                    start + b.s_offset.get::<meter>(),
                    b.a,
                    b.b,
                    b.c,
                    b.d,
                )),
            }
        }
        widths.sort_by(|left, right| left.station.total_cmp(&right.station));
        borders.sort_by(|left, right| left.station.total_cmp(&right.station));

        if widths.is_empty() && borders.is_empty() {
            return Err(ImportError::Inconsistent(format!(
                "road {}: lane {id} of the section at s={start} has neither a width nor a \
                 border",
                self.road
            )));
        }

        let knots = if !widths.is_empty() {
            if !borders.is_empty() {
                self.approximations.count(
                    "a lane states its edge once in the IR, so the `<border>` of {n} lanes \
                     that also state a `<width>` is ignored",
                );
            }
            self.width_knots(&widths, end)?
        } else {
            // A border is where the edge is, measured from the reference line; the
            // width is what is left after the lanes inside it.
            self.approximations.count(
                "the IR measures a lane by its width, so the `<border>` of {n} lanes is \
                 read as the distance beyond the lane inside it, sampled along the section",
            );
            let sign = side.sign();
            let lane_offset = self.lane_offset;
            let inner_edge = |s: f64| {
                lane_offset.evaluate(s)
                    + sign
                        * inner
                            .iter()
                            .map(|width| width.evaluate(s).metres())
                            .sum::<f64>()
            };
            let mut knots = Vec::new();
            for (index, border) in borders.iter().enumerate() {
                let piece_end = borders
                    .get(index + 1)
                    .map(|next| next.station)
                    .unwrap_or(end);
                for s in self.config.stations_between(border.station, piece_end) {
                    knots.push((s, sign * (border.evaluate(s) - inner_edge(s))));
                }
            }
            (knots, Taper::Linear)
        };
        self.profile(knots)
    }

    /// The knots of a lane's `<width>` pieces, and the taper that joins them.
    ///
    /// A piece that is straight is a knot at each end; one that is the IR's smooth
    /// ease is the same, under the smooth taper; anything else is sampled. A profile
    /// has one taper, so a lane that mixes the smooth ease with a straight run is
    /// sampled too.
    fn width_knots(
        &mut self,
        widths: &[Poly3Piece],
        end: f64,
    ) -> Result<(Vec<(f64, f64)>, Taper), ImportError> {
        let mut kinds = Vec::with_capacity(widths.len());
        for (index, piece) in widths.iter().enumerate() {
            let piece_end = widths
                .get(index + 1)
                .map(|next| next.station)
                .unwrap_or(end);
            kinds.push((piece, piece_end, kind_of(piece, piece_end - piece.station)));
        }
        let any_cubic = kinds.iter().any(|(_, _, kind)| *kind == Kind::Cubic);
        let any_smooth = kinds.iter().any(|(_, _, kind)| *kind == Kind::Smooth);
        let any_sloped = kinds.iter().any(|(_, _, kind)| *kind == Kind::Linear);

        let sample_everything = any_cubic || (any_smooth && any_sloped);
        if any_cubic {
            self.approximations.count(
                "a lane width is a taper between knots in the IR, so the free cubic \
                 `<width>` of {n} lanes is sampled into straight runs",
            );
        } else if any_smooth && any_sloped {
            self.approximations.count(
                "a lane has one kind of taper in the IR, so {n} lanes that mix a smooth \
                 ease with a straight run are sampled into straight runs",
            );
        }

        let mut knots = Vec::new();
        for (piece, piece_end, kind) in kinds {
            if sample_everything && kind != Kind::Constant {
                for s in self.config.stations_between(piece.station, piece_end) {
                    knots.push((s, piece.evaluate(s)));
                }
            } else {
                knots.push((piece.station, piece.a));
                knots.push((piece_end, piece.evaluate(piece_end)));
            }
        }
        let taper = if any_smooth && !sample_everything {
            Taper::Smooth
        } else {
            Taper::Linear
        };
        Ok((knots, taper))
    }

    /// A profile from knots, with a floor put under the width. `WidthProfile::new`
    /// drops the knots that change nothing; what is worth saying here is a step —
    /// two widths at one station — which the IR crosses in no distance.
    fn profile(
        &mut self,
        (knots, taper): (Vec<(f64, f64)>, Taper),
    ) -> Result<WidthProfile, ImportError> {
        let steps = knots
            .windows(2)
            .filter(|pair| {
                (pair[1].0 - pair[0].0).abs() < 1e-9 && (pair[1].1 - pair[0].1).abs() > 1e-9
            })
            .count();
        for _ in 0..steps {
            self.approximations.count(
                "a lane width is continuous in the IR, so at {n} places where a `<width>` \
                 steps the lane changes width over no distance",
            );
        }
        let mut floored = false;
        let positive: Vec<(f64, PositiveWidth)> = knots
            .into_iter()
            .map(|(station, width)| {
                let held = if width < MIN_WIDTH {
                    floored = true;
                    MIN_WIDTH
                } else {
                    width
                };
                (
                    station,
                    PositiveWidth::new(held).expect("held above the floor"),
                )
            })
            .collect();
        if floored {
            self.approximations.count(format!(
                "a lane width is greater than zero everywhere in the IR, so {{n}} lanes whose \
                 `<width>` reaches zero are held at {MIN_WIDTH} m there"
            ));
        }
        Ok(WidthProfile::new(positive, taper)?)
    }

    fn marking(&mut self, mark: &RoadMark) -> BoundaryMarking {
        let marking = match mark.type_simplified {
            TypeSimplified::None => RoadMarking::None,
            TypeSimplified::Solid => RoadMarking::Solid,
            TypeSimplified::Broken => RoadMarking::Broken,
            TypeSimplified::SolidSolid => RoadMarking::SolidSolid,
            TypeSimplified::SolidBroken => RoadMarking::SolidBroken,
            TypeSimplified::BrokenSolid => RoadMarking::BrokenSolid,
            TypeSimplified::Curb => RoadMarking::Curbstone,
            TypeSimplified::BrokenBroken | TypeSimplified::BottsDots => {
                self.approximations.count(format!(
                    "the IR has no {:?} marking, so {{n}} boundaries of that kind are read as \
                     broken",
                    mark.type_simplified
                ));
                RoadMarking::Broken
            }
            TypeSimplified::Grass => {
                self.approximations.count(
                    "the IR has no grass marking, so {n} boundaries of that kind are read as \
                     unpainted",
                );
                RoadMarking::None
            }
            TypeSimplified::Custom | TypeSimplified::Edge => {
                self.approximations.count(format!(
                    "the IR has no {:?} marking, so {{n}} boundaries of that kind are read as \
                     solid",
                    mark.type_simplified
                ));
                RoadMarking::Solid
            }
        };
        let color = match &mark.color {
            Color::Yellow | Color::Orange => MarkingColor::Yellow,
            Color::White | Color::Standard => MarkingColor::White,
            other => {
                self.approximations.count(format!(
                    "the IR paints in white and yellow, so {{n}} {other:?} markings are read as \
                     white"
                ));
                MarkingColor::White
            }
        };
        BoundaryMarking::new(marking, color)
    }

    fn lane_type(&mut self, lane_type: &OdLaneType) -> LaneType {
        let (found, exact) = match lane_type {
            OdLaneType::Driving => (LaneType::Driving, true),
            OdLaneType::Shoulder => (LaneType::Shoulder, true),
            OdLaneType::Border => (LaneType::Border, true),
            OdLaneType::Sidewalk => (LaneType::Sidewalk, true),
            OdLaneType::Biking => (LaneType::Biking, true),
            OdLaneType::Parking => (LaneType::Parking, true),
            OdLaneType::Restricted => (LaneType::Restricted, true),
            OdLaneType::None => (LaneType::None, true),
            // Lanes traffic drives, under some restriction the IR does not record.
            OdLaneType::Entry
            | OdLaneType::Exit
            | OdLaneType::OnRamp
            | OdLaneType::OffRamp
            | OdLaneType::ConnectingRamp
            | OdLaneType::Bidirectional
            | OdLaneType::Bus
            | OdLaneType::Taxi
            | OdLaneType::HOV => (LaneType::Driving, false),
            // A hard shoulder by another name.
            OdLaneType::Stop => (LaneType::Shoulder, false),
            // Part of the road surface that carries nothing.
            OdLaneType::Curb => (LaneType::Border, false),
            OdLaneType::Median
            | OdLaneType::Special1
            | OdLaneType::Special2
            | OdLaneType::Special3
            | OdLaneType::RoadWorks
            | OdLaneType::Tram
            | OdLaneType::Rail => (LaneType::Restricted, false),
        };
        if !exact {
            self.approximations.count(format!(
                "the IR has eight lane types, so {{n}} lanes of type {lane_type:?} are read as {}",
                found.as_str()
            ));
        }
        found
    }
}

/// What shape a width piece is, which decides how it is read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    Constant,
    /// Straight, with a slope.
    Linear,
    /// The IR's smooth ease: `3Δ/L²·ds² − 2Δ/L³·ds³`, and nothing linear.
    Smooth,
    Cubic,
}

/// The shape of a width piece `length` metres long.
fn kind_of(piece: &Poly3Piece, length: f64) -> Kind {
    let tiny = 1e-12;
    if piece.is_straight() {
        return if piece.b.abs() < tiny {
            Kind::Constant
        } else {
            Kind::Linear
        };
    }
    if piece.b.abs() < tiny && length > 0.0 {
        // c = 3Δ/L² and d = −2Δ/L³ for the same Δ.
        let delta = piece.c * length * length / 3.0;
        let expected_d = -2.0 * delta / (length * length * length);
        if (piece.d - expected_d).abs() <= 1e-9 * (1.0 + expected_d.abs()) {
            return Kind::Smooth;
        }
    }
    Kind::Cubic
}

/// A speed in the document's unit, in metres per second. OpenDRIVE's default unit
/// for a speed is m/s.
pub fn to_mps(value: f64, unit: Option<&SpeedUnit>) -> f64 {
    match unit {
        Some(SpeedUnit::KilometersPerHour) => value / 3.6,
        Some(SpeedUnit::MilesPerHour) => value * 0.44704,
        Some(SpeedUnit::MetersPerSecond) | None => value,
    }
}

/// The road's pavement, from its lanes' `<material>`: the IR keeps one pavement per
/// road, so each section's is read off its first driving lane that states one, or
/// failing that its first lane that does. A surface code the IR has no word for is
/// noted and left out.
pub fn pavement(road: &OdRoad, approximations: &mut Approximations) -> PavementProfile {
    let mut spans: Vec<(f64, Pavement)> = Vec::new();
    for section in &road.lanes.lane_section {
        let lanes: Vec<&OdLane> = super::numbered_lanes(section)
            .map(|(_, lane)| lane)
            .filter(|lane| !lane.material.is_empty())
            .collect();
        let Some(lane) = lanes
            .iter()
            .find(|lane| lane.r#type == OdLaneType::Driving)
            .or_else(|| lanes.first())
        else {
            continue;
        };
        for material in &lane.material {
            let Some(code) = material.surface.as_deref() else {
                continue;
            };
            let Some(pavement) = Pavement::parse(code) else {
                approximations.note(format!(
                    "road {}: lane material surface {code:?} is not a surface the IR \
                     knows, and was left out",
                    road.id
                ));
                continue;
            };
            let station = section.s + material.s_offset.value;
            if spans.last().is_none_or(|&(last, _)| station > last) {
                spans.push((station, pavement));
            }
        }
    }
    PavementProfile::new(spans).unwrap_or_default()
}
