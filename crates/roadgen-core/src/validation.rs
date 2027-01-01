//! The gate between a generated map and an exporter.
//!
//! A map exists in one of two states and the type says which: an [`UnvalidatedMap`]
//! is whatever the builder produced, and a [`ValidatedMap`] has been through every
//! check below. Exporters take the second, so "did anyone check this?" is not a
//! question they have to ask.
//!
//! Constraints that a type already rules out are not rechecked here: a lane width
//! cannot be negative because [`crate::units::PositiveWidth`] cannot hold a negative
//! number. What is checked is everything that only becomes wrong once objects are
//! put together — references, reciprocity, and geometry meeting up.

use std::collections::{HashMap, HashSet};
use std::ops::Deref;

use crate::error::{ValidationError, ValidationIssue};
use crate::geometry::{Bezier3, Curve3, Point3, SamplingConfig};
use crate::id::{LaneId, RoadId};
use crate::map::{Lane, Map, Projection, Road};
use crate::scene::SceneSettings;
use crate::semantics::{LaneType, MapObjectKind};
use crate::topology::{Direction, LaneConnection, LaneEnd, LaneEndpoint, RoadEnd, RoadLinkTarget};

/// How far apart two things may be before they count as disconnected.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ValidationConfig {
    /// Metres; applies to every position comparison.
    pub position_tolerance: f64,
    /// Metres; how far the span of a lane's generated boundaries may differ from its
    /// width. Junction connectors between curved arms miss it by a few millimetres at an
    /// end (the cross-section direction there is sampled), which no consumer can tell.
    pub width_tolerance: f64,
    /// Metres; the clear height a road carried under another on a bridge keeps,
    /// from its surface to the deck's underside, where the two cross. By default
    /// [`crate::structure::CLEARANCE`], the standard the generators build to; a map
    /// drawn to another — an imported one, from a country whose is lower — gives
    /// its own, and `None` leaves only what a deck physically needs.
    pub clearance: Option<f64>,
    /// Whether the map was read from a document another tool wrote, which is held
    /// to what the document says rather than to what the builder makes. Its
    /// grades are as the document draws them — the reader reports a road on a
    /// structure steeper than [`crate::structure::STEEPEST`] rather than it being
    /// refused — and two roads linked end to end meet where any two lanes a
    /// connection joins across the link do, for a document whose lanes on one
    /// road start a lane further out than on the other. A road may also be linked to
    /// one that does not link back, if the two meet there: where a road splits
    /// inside a junction its end names one of the roads that carry it on, and every
    /// one of those names it.
    pub imported: bool,
}

/// The position tolerance for a map read from a file, metres: a centimetre.
///
/// A file written by another tool is only as exact as that tool. The reader
/// closes the hairline gap it finds at each link, but a lane end it moves drags
/// the edge it shares with the lane beside it, so what the file rounded — a lane
/// a few millimetres wide on one road and absent from the next — can leave a link
/// beside it open by as much. And a lane the document takes to nothing is held at
/// the reader's narrowest width, a tenth of this, which moves every lane beyond it
/// by up to that much. Lane ends that miss by less than this are lanes the
/// document means to meet; the millimetre a generated map is held to would refuse
/// them for the source's arithmetic, not its intent.
pub const IMPORTED_POSITION_TOLERANCE: f64 = 1e-2;

impl Default for ValidationConfig {
    fn default() -> Self {
        ValidationConfig {
            position_tolerance: 1e-3,
            width_tolerance: 2e-2,
            clearance: Some(crate::structure::CLEARANCE),
            imported: false,
        }
    }
}

impl ValidationConfig {
    /// The checks a map read from a file is held to: positions to
    /// [`IMPORTED_POSITION_TOLERANCE`], and [`ValidationConfig::imported`] set.
    /// Everything else as [`Default`].
    pub fn imported() -> Self {
        ValidationConfig {
            position_tolerance: IMPORTED_POSITION_TOLERANCE,
            imported: true,
            ..ValidationConfig::default()
        }
    }

    /// The checks `map` is held to: [`ValidationConfig::imported`] for a map read
    /// from a file ([`crate::map::MapMetadata::imported`]), the builder's own
    /// otherwise.
    pub fn for_map(map: &Map) -> Self {
        if map.metadata.imported {
            ValidationConfig::imported()
        } else {
            ValidationConfig::default()
        }
    }
}

/// A map straight out of the builder.
#[derive(Debug, Clone, PartialEq)]
pub struct UnvalidatedMap(Map);

impl UnvalidatedMap {
    pub fn from_map(map: Map) -> Self {
        UnvalidatedMap(map)
    }

    pub fn as_map(&self) -> &Map {
        &self.0
    }

    pub fn as_map_mut(&mut self) -> &mut Map {
        &mut self.0
    }

    /// Unwraps without checking. Useful in tests and when inspecting a map that
    /// failed validation; exporters do not accept the result.
    pub fn into_map(self) -> Map {
        self.0
    }

    /// Everything wrong with the map, in a stable order.
    pub fn issues(&self, config: ValidationConfig) -> Vec<ValidationIssue> {
        let mut issues = Vec::new();
        check_coordinate_metadata(&self.0, &mut issues);
        check_references(&self.0, &mut issues);
        check_cross_sections(&self.0, config, &mut issues);
        check_superelevation(&self.0, &mut issues);
        check_road_links(&self.0, config, &mut issues);
        check_connections(&self.0, config, &mut issues);
        check_junctions(&self.0, &mut issues);
        check_buildings(&self.0, &mut issues);
        check_traffic_lights(&self.0, &mut issues);
        check_barriers(&self.0, &mut issues);
        check_terrain(&self.0, config, &mut issues);
        check_land_covers(&self.0, &mut issues);
        check_surface_features(&self.0, &mut issues);
        check_sites(&self.0, &mut issues);
        issues.extend(asset_issues(&self.0));
        issues.extend(scene_issues(&self.0.scene));
        crate::structure::check(
            &self.0,
            config.position_tolerance.max(1e-2),
            config.clearance,
            !config.imported,
            &mut issues,
        );
        issues
    }

    /// Validates the map against the checks it is held to,
    /// [`ValidationConfig::for_map`].
    pub fn validate(self) -> Result<ValidatedMap, ValidationError> {
        let config = ValidationConfig::for_map(&self.0);
        self.validate_with(config)
    }

    pub fn validate_with(self, config: ValidationConfig) -> Result<ValidatedMap, ValidationError> {
        let issues = self.issues(config);
        if issues.is_empty() {
            Ok(ValidatedMap(self.0))
        } else {
            Err(ValidationError::new(issues))
        }
    }
}

/// A map that passed [`UnvalidatedMap::validate`].
///
/// The only way to build one is to validate, so holding it is proof.
#[derive(Debug, Clone, PartialEq)]
pub struct ValidatedMap(Map);

impl ValidatedMap {
    pub fn as_map(&self) -> &Map {
        &self.0
    }

    pub fn into_map(self) -> Map {
        self.0
    }

    /// Takes a note of an asset, of evidence or of a line's paint, checking those and
    /// nothing else: none has a say in whether the rest of a map holds together. The map
    /// is as it was when it is refused.
    pub fn note(&mut self, note: crate::asset::Note) -> Result<(), ValidationError> {
        let map = &mut self.0;
        let before = (
            map.assets.clone(),
            map.evidence.clone(),
            map.marking_styles.clone(),
        );
        map.note(note);
        let issues = asset_issues(map);
        if issues.is_empty() {
            return Ok(());
        }
        (map.assets, map.evidence, map.marking_styles) = before;
        Err(ValidationError { issues })
    }

    /// Has the map drawn another way, checking that and nothing else. The map is as it was
    /// when it is refused.
    pub fn draw(&mut self, scene: SceneSettings) -> Result<(), ValidationError> {
        let issues = scene_issues(&scene);
        if issues.is_empty() {
            self.0.scene = scene;
            return Ok(());
        }
        Err(ValidationError { issues })
    }
}

impl Deref for ValidatedMap {
    type Target = Map;
    fn deref(&self) -> &Map {
        &self.0
    }
}

fn scene_issues(scene: &SceneSettings) -> Vec<ValidationIssue> {
    let problems = scene.problems().into_iter();
    problems
        .map(|(name, detail)| ValidationIssue::ImplausibleFeature {
            feature: format!("scene/{name}"),
            detail,
        })
        .collect()
}

fn asset_issues(map: &Map) -> Vec<ValidationIssue> {
    crate::asset::problems(map)
        .into_iter()
        .map(|(feature, detail)| ValidationIssue::ImplausibleFeature { feature, detail })
        .collect()
}

/// Buildings are checked for what only becomes wrong once the pieces are put
/// together: the composition, the references, and the heights.
///
/// What a type already rules out is not rechecked. A
/// [`Footprint`](crate::buildings::Footprint) cannot be built from fewer than three
/// vertices, from a non-finite coordinate or from a ring that encloses no area, and a
/// [`Solid`](crate::buildings::Solid)'s shell closes by construction.
///
/// Whether a building stands clear of the road is deliberately *not* checked. A map
/// may perfectly well describe a building the road passes under, and the generator
/// that places buildings is the thing that owes the caller a setback — validation is
/// not where a generator's taste is enforced.
fn check_buildings(map: &Map, issues: &mut Vec<ValidationIssue>) {
    for building in map.buildings.iter() {
        // A building is what its parts add up to, so a building with none is not a
        // building — it is a name with nothing under it.
        if building.parts.is_empty() {
            issues.push(ValidationIssue::ImplausibleBuilding {
                building: building.id.clone(),
                detail: "no parts; a building is what its parts add up to".to_owned(),
            });
        }
        for part in &building.parts {
            match map.building_parts.get(part) {
                None => issues.push(ValidationIssue::DanglingBuildingPartReference {
                    referrer: building.id.to_string(),
                    part: part.clone(),
                }),
                // The composition is recorded from both ends, as a road and its lanes
                // record it, so the two have to agree.
                Some(entry) if entry.building != building.id => {
                    issues.push(ValidationIssue::ImplausibleBuilding {
                        building: building.id.clone(),
                        detail: format!("part {part} claims building {}", entry.building),
                    })
                }
                Some(_) => {}
            }
        }
        if let Some(frontage) = &building.frontage {
            if !map.roads.contains(&frontage.road) {
                issues.push(ValidationIssue::DanglingRoadReference {
                    referrer: building.id.to_string(),
                    road: frontage.road.clone(),
                });
            }
        }
    }

    for part in map.building_parts.iter() {
        // Named from both ends or not at all: every consumer reads a building's parts
        // through its own list, so a part the list leaves out is a part that is on the
        // map and in none of the files written from it.
        match map.buildings.get(&part.building) {
            None => issues.push(ValidationIssue::ImplausibleBuilding {
                building: part.building.clone(),
                detail: format!("part {} belongs to no building on this map", part.id),
            }),
            Some(building) if !building.parts.contains(&part.id) => {
                issues.push(ValidationIssue::ImplausibleBuilding {
                    building: part.building.clone(),
                    detail: format!(
                        "part {} names this building, which does not list it",
                        part.id
                    ),
                })
            }
            Some(_) => {}
        }
        let solid = &part.solid;
        if !solid.wall_height.is_finite() || solid.wall_height <= 0.0 {
            issues.push(ValidationIssue::ImplausibleBuildingPart {
                part: part.id.clone(),
                detail: format!(
                    "walls {} m high, and a wall rises above the outline it stands on",
                    solid.wall_height
                ),
            });
        }
        if !solid.roof.height.is_finite() || solid.roof.height < 0.0 {
            issues.push(ValidationIssue::ImplausibleBuildingPart {
                part: part.id.clone(),
                detail: format!("a roof cannot rise {} m", solid.roof.height),
            });
        }
        // The two are stated together, so they have to mean the same thing: a shape
        // with no rise is flat, and a flat roof has no rise.
        if (solid.roof.shape == crate::buildings::RoofShape::Flat) != (solid.roof.height == 0.0) {
            issues.push(ValidationIssue::ImplausibleBuildingPart {
                part: part.id.clone(),
                detail: format!(
                    "a {} roof rising {} m: a flat roof rises nothing and a roof that \
                     rises is not flat",
                    solid.roof.shape.as_str(),
                    solid.roof.height
                ),
            });
        }
        // A ridge that runs nowhere: `sin` and `cos` of one turn every vertex of the
        // roof into a non-finite number, and the exporters write what they are given.
        if solid.roof.shape.is_directed() && !solid.roof.direction.is_finite() {
            issues.push(ValidationIssue::ImplausibleBuildingPart {
                part: part.id.clone(),
                detail: format!(
                    "a {} roof pointing {}: a ridge runs in some direction",
                    solid.roof.shape.as_str(),
                    solid.roof.direction
                ),
            });
        }
        if part.levels == 0 {
            issues.push(ValidationIssue::ImplausibleBuildingPart {
                part: part.id.clone(),
                detail: "no storeys; a part of a building has at least one".to_owned(),
            });
        }
    }
}

/// A barrier's height is what a consumer builds it to, so it has to be one; and a
/// barrier that is part of a structure — a bridge's parapet — has to name one the
/// map has.
fn check_barriers(map: &Map, issues: &mut Vec<ValidationIssue>) {
    for object in map.objects.iter() {
        if let MapObjectKind::Barrier {
            height, structure, ..
        } = &object.kind
        {
            if !height.is_finite() || *height <= 0.0 {
                issues.push(ValidationIssue::ImplausibleFeature {
                    feature: object.id.to_string(),
                    detail: format!("a barrier {height} m high stands no height at all"),
                });
            }
            if let Some(structure) = structure {
                if !map.structures.contains(structure) {
                    issues.push(ValidationIssue::DanglingFeatureReference {
                        referrer: object.id.to_string(),
                        feature: structure.to_string(),
                    });
                }
            }
        }
    }
}

/// The terrain is checked for its composition and for the one invariant that ties
/// a breakline to its surface: it is an edge of the triangulation, vertex for vertex
/// and segment for segment.
///
/// What [`Tin::new`](crate::terrain::Tin::new) already rules out — an index past
/// the nodes, a triangle with no area, a clockwise triangle — is not rechecked.
/// Folds are: two triangles that share an edge and lie on the same side of it are
/// a surface folded over itself, which is two heights over one point of the plan.
fn check_terrain(map: &Map, config: ValidationConfig, issues: &mut Vec<ValidationIssue>) {
    for surface in map.tin_surfaces.iter() {
        let feature = surface.id.to_string();
        if surface.tin.is_empty() {
            issues.push(ValidationIssue::ImplausibleFeature {
                feature: feature.clone(),
                detail: "no triangles; a surface is what its triangles cover".into(),
            });
        }
        let (folds, overlaps) = surface.tin.flaws();
        if overlaps > 0 {
            issues.push(ValidationIssue::ImplausibleFeature {
                feature: feature.clone(),
                detail: format!(
                    "{overlaps} triangles overlap another in plan: two heights over one \
                     point of the land"
                ),
            });
        }
        if folds > 0 {
            issues.push(ValidationIssue::ImplausibleFeature {
                feature: feature.clone(),
                detail: format!(
                    "{folds} edges are shared by two triangles on the same side of them: \
                     the surface folds over itself"
                ),
            });
        }
        if let Some(site) = &surface.site {
            check_site_membership(
                map,
                site,
                &feature,
                |entry| entry.surfaces.contains(&surface.id),
                issues,
            );
        }

        let index = surface.tin.index();
        for id in &surface.breaklines {
            let Some(breakline) = map.tin_breaklines.get(id) else {
                issues.push(ValidationIssue::DanglingFeatureReference {
                    referrer: feature.clone(),
                    feature: id.to_string(),
                });
                continue;
            };
            if breakline.surface != surface.id {
                issues.push(ValidationIssue::ImplausibleFeature {
                    feature: id.to_string(),
                    detail: format!(
                        "listed by {feature} but names surface {}",
                        breakline.surface
                    ),
                });
                continue;
            }
            let points = breakline.line.points();
            let off = |point: &&Point3| {
                index
                    .node_at(**point)
                    .is_none_or(|node| (node.z - point.z).abs() > config.position_tolerance)
            };
            if let Some(point) = points.iter().find(off) {
                issues.push(ValidationIssue::ImplausibleFeature {
                    feature: id.to_string(),
                    detail: format!(
                        "vertex ({:.3}, {:.3}, {:.3}) is not a node of {feature}",
                        point.x, point.y, point.z
                    ),
                });
                continue;
            }
            let crossings = points
                .windows(2)
                .filter(|pair| !index.has_edge(pair[0], pair[1]))
                .count();
            if crossings > 0 {
                issues.push(ValidationIssue::ImplausibleFeature {
                    feature: id.to_string(),
                    detail: format!(
                        "{crossings} segments are not edges of {feature}: the triangles \
                         cross the line rather than break along it"
                    ),
                });
            }
        }
    }
    for breakline in map.tin_breaklines.iter() {
        match map.tin_surfaces.get(&breakline.surface) {
            None => issues.push(ValidationIssue::DanglingFeatureReference {
                referrer: breakline.id.to_string(),
                feature: breakline.surface.to_string(),
            }),
            Some(surface) if !surface.breaklines.contains(&breakline.id) => {
                issues.push(ValidationIssue::ImplausibleFeature {
                    feature: breakline.id.to_string(),
                    detail: format!(
                        "names surface {}, which does not list it",
                        breakline.surface
                    ),
                })
            }
            Some(_) => {}
        }
    }
}

/// How many edges two triangles share from the same side: anticlockwise triangles that do
/// not overlap use each directed edge once.
pub(crate) fn folds(triangles: &[[u32; 3]]) -> usize {
    let mut directed: HashSet<(u32, u32)> = HashSet::new();
    triangles
        .iter()
        .flat_map(|&[a, b, c]| [(a, b), (b, c), (c, a)])
        .filter(|&edge| !directed.insert(edge))
        .count()
}

/// How many triangles of a TIN overlap another in plan without sharing the edge
/// between them: an edge of one crossing an edge of the other, or one lying inside
/// the other. A fold over a shared edge is counted where folds are.
pub(crate) fn overlapping_triangles(nodes: &[Point3], triangles: &[[u32; 3]]) -> usize {
    use crate::geometry::Grid;

    let plan = |index: u32| {
        let p = nodes[index as usize];
        [p.x, p.y]
    };
    let cross = |a: [f64; 2], b: [f64; 2], c: [f64; 2]| {
        (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    };
    let edges: Vec<(u32, u32)> = crate::terrain::edges_of(triangles).into_iter().collect();
    let reach = |points: &[[f64; 2]]| {
        points.iter().fold(
            ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]),
            |(lo, hi), p| {
                (
                    [lo[0].min(p[0]), lo[1].min(p[1])],
                    [hi[0].max(p[0]), hi[1].max(p[1])],
                )
            },
        )
    };
    // Cells about a triangle across, so each is filed under a few.
    let all: Vec<[f64; 2]> = nodes.iter().map(|p| [p.x, p.y]).collect();
    let (lo, hi) = reach(&all);
    let cell = ((hi[0] - lo[0]) * (hi[1] - lo[1]) / triangles.len().max(1) as f64)
        .sqrt()
        .max(1.0);

    let mut bad = std::collections::HashSet::new();
    let mut by_edge: Grid<usize> = Grid::new(cell);
    for (index, &(a, b)) in edges.iter().enumerate() {
        let (lo, hi) = reach(&[plan(a), plan(b)]);
        by_edge.insert(lo, hi, index);
    }
    for (index, &(a, b)) in edges.iter().enumerate() {
        let (p, q) = (plan(a), plan(b));
        let (lo, hi) = reach(&[p, q]);
        for &other in by_edge.covering(lo, hi) {
            if other <= index {
                continue;
            }
            let (c, d) = edges[other];
            if [a, b].contains(&c) || [a, b].contains(&d) {
                continue;
            }
            let (r, t) = (plan(c), plan(d));
            // A proper crossing: each segment's ends strictly either side of the
            // other's line.
            let (d1, d2) = (cross(p, q, r), cross(p, q, t));
            let (d3, d4) = (cross(r, t, p), cross(r, t, q));
            if d1 * d2 < 0.0 && d3 * d4 < 0.0 {
                bad.insert((index, other));
            }
        }
    }
    let mut by_triangle: Grid<usize> = Grid::new(cell);
    for (index, triangle) in triangles.iter().enumerate() {
        let corners = triangle.map(plan);
        let (lo, hi) = reach(&corners);
        by_triangle.insert(lo, hi, index);
    }
    let mut inside = 0;
    for (index, triangle) in triangles.iter().enumerate() {
        let [a, b, c] = triangle.map(plan);
        let centre = [(a[0] + b[0] + c[0]) / 3.0, (a[1] + b[1] + c[1]) / 3.0];
        let mut seen = std::collections::HashSet::new();
        for &other in by_triangle.at(centre[0], centre[1]) {
            if other == index || !seen.insert(other) {
                continue;
            }
            let [p, q, r] = triangles[other].map(plan);
            let tolerance = 1e-9;
            if cross(p, q, centre) > tolerance
                && cross(q, r, centre) > tolerance
                && cross(r, p, centre) > tolerance
            {
                inside += 1;
                break;
            }
        }
    }
    bad.len() + inside
}

fn check_land_covers(map: &Map, issues: &mut Vec<ValidationIssue>) {
    for cover in map.land_covers.iter() {
        let feature = cover.id.to_string();
        if cover.kind.trim().is_empty() {
            issues.push(ValidationIssue::ImplausibleFeature {
                feature: feature.clone(),
                detail: "no kind; a land cover is the land being something".into(),
            });
        }
        if let Some(surface) = &cover.draped_on {
            if !map.tin_surfaces.contains(surface) {
                issues.push(ValidationIssue::DanglingFeatureReference {
                    referrer: feature.clone(),
                    feature: surface.to_string(),
                });
            }
        }
        if let Some(site) = &cover.site {
            check_site_membership(
                map,
                site,
                &feature,
                |entry| entry.land_covers.contains(&cover.id),
                issues,
            );
        }
    }
}

/// A surface feature has to lie on a road that exists, inside the stations that
/// road has, with a footprint and magnitudes that are lengths.
fn check_surface_features(map: &Map, issues: &mut Vec<ValidationIssue>) {
    for surface in map.surface_features.iter() {
        let feature = surface.id.to_string();
        let mut implausible = |detail: String| {
            issues.push(ValidationIssue::ImplausibleFeature {
                feature: feature.clone(),
                detail,
            })
        };
        for (name, value) in [("station", surface.station), ("offset", surface.offset)] {
            if !value.is_finite() {
                implausible(format!("its {name} is {value}"));
            }
        }
        for (name, value) in [("length", surface.length), ("width", surface.width)]
            .into_iter()
            .chain(surface.kind.magnitudes())
        {
            if !(value.is_finite() && value > 0.0) {
                implausible(format!(
                    "its {name} is {value}; it has to be more than nothing"
                ));
            }
        }
        if let crate::surface::SurfaceFeatureKind::Rut { track, trough, .. } = surface.kind {
            if trough > track {
                implausible(format!(
                    "its troughs are {trough} m wide and only {track} m apart, so they overlap"
                ));
            }
        }
        if let Some(path) = surface.path() {
            if map.lanes.get(&path.lane).is_none() {
                issues.push(ValidationIssue::DanglingFeatureReference {
                    referrer: feature.clone(),
                    feature: path.lane.to_string(),
                });
                continue;
            }
            if let Some(detail) = rut_path_problem(map, surface, path) {
                implausible(detail);
            }
        }
        let Some(road) = map.roads.get(&surface.road) else {
            issues.push(ValidationIssue::DanglingFeatureReference {
                referrer: feature.clone(),
                feature: surface.road.to_string(),
            });
            continue;
        };
        if let Ok(length) = road.horizontal_length() {
            let (from, to) = surface.stations();
            if from < -1e-6 || to > length + 1e-6 {
                implausible(format!(
                    "it runs from station {from:.3} to {to:.3}, and {} is {length:.3} m long",
                    road.id
                ));
            }
        }
    }
}

/// What is wrong with the path a rut follows, if anything: it has to follow a
/// lane of the rut's own road, within the stations that lane has, be laid out
/// against it, and lie within the rut's footprint. The lane is known to exist.
fn rut_path_problem(
    map: &Map,
    surface: &crate::surface::SurfaceFeature,
    path: &crate::surface::LanePath,
) -> Option<String> {
    let lane = map.lanes.get(&path.lane)?;
    let (from, to) = path.stations();
    let (first, last) = lane.station_range;
    if lane.road != surface.road {
        return Some(format!(
            "its path follows {}, which is on {} rather than {}",
            lane.id, lane.road, surface.road
        ));
    }
    if from < first - 1e-6 || to > last + 1e-6 {
        return Some(format!(
            "its path runs from station {from:.3} to {to:.3}, and {} only from {first:.3} to \
             {last:.3}",
            lane.id
        ));
    }
    if !path.is_laid_out() {
        return Some("its path has not been laid out against its lane".into());
    }
    let ((s0, s1), (t0, t1)) = surface.footprint_on(map)?;
    let ((f0, f1), (r0, r1)) = (surface.stations(), surface.laterals());
    let tolerance = 1e-3;
    (s0 < f0 - tolerance || s1 > f1 + tolerance || t0 < r0 - tolerance || t1 > r1 + tolerance)
        .then(|| "its footprint does not bound the path it follows; fit it to the path".into())
}

/// A feature that names a site has to be one the site lists: the composition is
/// recorded from both ends, as a building and its parts record it.
fn check_site_membership(
    map: &Map,
    site: &crate::id::SiteId,
    feature: &str,
    listed: impl Fn(&crate::site::Site) -> bool,
    issues: &mut Vec<ValidationIssue>,
) {
    match map.sites.get(site) {
        None => issues.push(ValidationIssue::DanglingFeatureReference {
            referrer: feature.to_owned(),
            feature: site.to_string(),
        }),
        Some(entry) if !listed(entry) => issues.push(ValidationIssue::ImplausibleFeature {
            feature: feature.to_owned(),
            detail: format!("names site {site}, which does not list it"),
        }),
        Some(_) => {}
    }
}

fn check_sites(map: &Map, issues: &mut Vec<ValidationIssue>) {
    for site in map.sites.iter() {
        let referrer = site.id.to_string();
        for cover in &site.land_covers {
            match map.land_covers.get(cover) {
                Some(entry) if entry.site.as_ref() == Some(&site.id) => {}
                Some(_) => issues.push(ValidationIssue::ImplausibleFeature {
                    feature: cover.to_string(),
                    detail: format!("listed by {} but does not name it", site.id),
                }),
                None => issues.push(ValidationIssue::DanglingFeatureReference {
                    referrer: referrer.clone(),
                    feature: cover.to_string(),
                }),
            }
        }
        for surface in &site.surfaces {
            // A surface no site owns is the whole map's land, which every site
            // on it lies on.
            match map.tin_surfaces.get(surface) {
                Some(entry) if entry.site.as_ref().is_none_or(|own| own == &site.id) => {}
                Some(_) => issues.push(ValidationIssue::ImplausibleFeature {
                    feature: surface.to_string(),
                    detail: format!("listed by {} but does not name it", site.id),
                }),
                None => issues.push(ValidationIssue::DanglingFeatureReference {
                    referrer: referrer.clone(),
                    feature: surface.to_string(),
                }),
            }
        }
        for road in &site.roads {
            if !map.roads.contains(road) {
                issues.push(ValidationIssue::DanglingRoadReference {
                    referrer: referrer.clone(),
                    road: road.clone(),
                });
            }
        }
    }
}

/// A traffic light's housing height and lamp positions are written verbatim, as a
/// Lanelet2 `height` tag, lamp points and OpenDRIVE `userData`, so a height that is
/// not a positive length or a lamp that is nowhere would be a malformed file.
fn check_traffic_lights(map: &Map, issues: &mut Vec<ValidationIssue>) {
    for object in map.objects.iter() {
        let Some(head) = object.kind.light_head() else {
            continue;
        };
        let mut report = |detail: String| {
            issues.push(ValidationIssue::ImplausibleTrafficLight {
                object: object.id.clone(),
                detail,
            })
        };
        if let Some(height) = head.height {
            if !height.is_finite() || height <= 0.0 {
                report(format!(
                    "a housing {height} m tall; a housing rises above its bottom edge"
                ));
            }
        }
        for (index, bulb) in head.bulbs.iter().enumerate() {
            let at = bulb.position;
            if !at.is_finite() {
                report(format!(
                    "lamp {index} is at ({}, {}, {}), which is not a place",
                    at.x, at.y, at.z
                ));
            }
        }
    }
}

fn check_coordinate_metadata(map: &Map, issues: &mut Vec<ValidationIssue>) {
    let origin = map.metadata.origin;
    // Both UTM and MGRS are built on the transverse Mercator grid, which stops at 84
    // degrees; beyond it there is no zone to put the map in.
    if matches!(map.metadata.projection, Projection::Utm | Projection::Mgrs)
        && origin.latitude().abs() > 84.0
    {
        issues.push(ValidationIssue::InvalidCoordinateMetadata {
            detail: format!(
                "{} is undefined beyond 84 degrees of latitude; the origin is at {}",
                map.metadata.projection.as_str(),
                origin.latitude()
            ),
        });
    }
    if map.metadata.sampling.max_segment_length <= 0.0 {
        issues.push(ValidationIssue::InvalidCoordinateMetadata {
            detail: "the sampling step must be a positive number of metres".into(),
        });
    }
}

fn check_references(map: &Map, issues: &mut Vec<ValidationIssue>) {
    let mut seen_lanes: HashSet<&str> = HashSet::new();
    for road in map.roads.iter() {
        for lane_id in &road.lanes {
            if !seen_lanes.insert(lane_id.as_str()) {
                issues.push(ValidationIssue::DuplicateId(lane_id.to_string()));
            }
            match map.lanes.get(lane_id) {
                None => issues.push(ValidationIssue::DanglingLaneReference {
                    referrer: road.id.to_string(),
                    lane: lane_id.clone(),
                }),
                Some(lane) if lane.road != road.id => {
                    issues.push(ValidationIssue::LaneRoadMismatch {
                        lane: lane_id.clone(),
                        road: lane.road.clone(),
                    })
                }
                Some(_) => {}
            }
        }
        if let Some(junction) = &road.junction {
            if !map.junctions.contains(junction) {
                issues.push(ValidationIssue::DanglingJunctionReference {
                    referrer: road.id.to_string(),
                    junction: junction.clone(),
                });
            }
        }
    }

    for lane in map.lanes.iter() {
        match map.roads.get(&lane.road) {
            None => issues.push(ValidationIssue::DanglingRoadReference {
                referrer: lane.id.to_string(),
                road: lane.road.clone(),
            }),
            Some(road) if !road.lanes.contains(&lane.id) => {
                issues.push(ValidationIssue::LaneRoadMismatch {
                    lane: lane.id.clone(),
                    road: lane.road.clone(),
                })
            }
            Some(_) => {}
        }
    }

    for object in map.objects.iter() {
        for lane in &object.lanes {
            if !map.lanes.contains(lane) {
                issues.push(ValidationIssue::DanglingLaneReference {
                    referrer: object.id.to_string(),
                    lane: lane.clone(),
                });
            }
        }
    }

    for rule in &map.rules {
        for lane in rule.lanes() {
            if !map.lanes.contains(&lane) {
                issues.push(ValidationIssue::DanglingLaneReference {
                    referrer: format!("rule {}", rule.kind_str()),
                    lane,
                });
            }
        }
    }
}

fn check_cross_sections(map: &Map, config: ValidationConfig, issues: &mut Vec<ValidationIssue>) {
    for lane in map.lanes.iter() {
        // The width itself needs no check: `WidthProfile` cannot describe one that
        // reaches zero. What is worth checking is that the *generated boundaries*
        // agree with it, which catches a cross-section laid out wrongly.
        if lane.left_edge != lane.right_edge + 1 {
            issues.push(ValidationIssue::InvalidLaneBoundary {
                lane: lane.id.clone(),
                detail: format!(
                    "the lane spans cross-section edges {} and {}, which is not one slot",
                    lane.left_edge, lane.right_edge
                ),
            });
        }
        for (name, station, left, right) in [
            (
                "start",
                lane.station_range.0,
                lane.left_boundary.start_point(),
                lane.right_boundary.start_point(),
            ),
            (
                "end",
                lane.station_range.1,
                lane.left_boundary.end_point(),
                lane.right_boundary.end_point(),
            ),
        ] {
            // Measured *across the cross-section*, not as a straight-line distance.
            // Where two roads meet at an angle the boundary is mitred, so the two
            // points are further apart in space than the lane is wide — and that is
            // the mitre doing its job, not a cross-section laid out wrongly.
            let Some(lateral) = cross_section_direction(map, lane, station) else {
                continue;
            };
            let spanned = (left - right).dot(lateral.get());
            let expected = lane.width_at(station);
            if (spanned - expected).abs() > config.width_tolerance {
                issues.push(ValidationIssue::InvalidLaneBoundary {
                    lane: lane.id.clone(),
                    detail: format!(
                        "at its {name} the boundaries span {spanned:.6} m across the \
                         cross-section but the lane is {expected:.6} m wide there"
                    ),
                });
            }
        }
        for (name, curve) in [
            ("left boundary", &lane.left_boundary),
            ("right boundary", &lane.right_boundary),
            ("centerline", &lane.centerline),
        ] {
            match curve.length(map.metadata.sampling) {
                Err(error) => issues.push(ValidationIssue::InvalidLaneBoundary {
                    lane: lane.id.clone(),
                    detail: format!("{name}: {error}"),
                }),
                Ok(length) if length <= 0.0 => issues.push(ValidationIssue::InvalidLaneBoundary {
                    lane: lane.id.clone(),
                    detail: format!("{name} has zero length"),
                }),
                Ok(_) => {}
            }
        }
    }
}

/// Beyond this roll the cross-section stops being a road surface: at a right angle
/// the lateral axis is vertical and a lane has no width in plan at all.
const MAX_SUPERELEVATION: f64 = std::f64::consts::FRAC_PI_4;

fn check_superelevation(map: &Map, issues: &mut Vec<ValidationIssue>) {
    for road in map.roads.iter() {
        if road.superelevation.is_zero() {
            continue;
        }
        // Sampled at the stations the geometry was generated at, which is where the
        // roll was actually applied.
        let Ok(samples) = road.reference_line.samples(map.metadata.sampling) else {
            continue;
        };
        let peak = road
            .superelevation
            .peak_over(samples.iter().map(|sample| sample.station));
        if peak >= MAX_SUPERELEVATION {
            issues.push(ValidationIssue::ImplausibleSuperelevation {
                road: road.id.clone(),
                radians: peak,
            });
        }
    }
}

/// The direction a cross-section is measured along at one station: the road local
/// frame's lateral axis, rolled by whatever superelevation the road carries there.
fn cross_section_direction(
    map: &Map,
    lane: &Lane,
    station: f64,
) -> Option<crate::geometry::UnitVector3> {
    let road = map.roads.get(&lane.road)?;
    Some(road.frame_at(station, map.metadata.sampling).ok()?.left)
}

fn check_road_links(map: &Map, config: ValidationConfig, issues: &mut Vec<ValidationIssue>) {
    let gaps = RoadLinkGaps::new(map, config);
    for road in map.roads.iter() {
        for end in [RoadEnd::Start, RoadEnd::End] {
            let Some(target) = road.link.at(end) else {
                continue;
            };
            match target {
                RoadLinkTarget::Junction(junction) => {
                    if !map.junctions.contains(junction) {
                        issues.push(ValidationIssue::DanglingJunctionReference {
                            referrer: road.id.to_string(),
                            junction: junction.clone(),
                        });
                    }
                }
                RoadLinkTarget::Road(other) => {
                    let Some(neighbour) = map.roads.get(&other.road) else {
                        issues.push(ValidationIssue::DanglingRoadReference {
                            referrer: road.id.to_string(),
                            road: other.road.clone(),
                        });
                        continue;
                    };
                    // Reciprocity: the neighbour has to point back at this road,
                    // or, in a map read from a file, at least be there.
                    let stands = links_back(road, end, neighbour, other.end)
                        || (config.imported
                            && gaps
                                .between(road, end)
                                .is_some_and(|gap| gap <= config.position_tolerance));
                    if !stands {
                        issues.push(ValidationIssue::RoadEndpointGap {
                            detail: format!(
                                "road {} links its {} end to the {} end of road {}, which does \
                                 not link back",
                                road.id,
                                end.as_str(),
                                other.end.as_str(),
                                other.road
                            ),
                            gap: 0.0,
                        });
                    }
                    let Some(gap) = gaps.gap(road, end) else {
                        continue;
                    };
                    if gap > config.position_tolerance {
                        issues.push(ValidationIssue::RoadEndpointGap {
                            detail: format!(
                                "road {} ({}) and road {} ({}) are linked but do not meet",
                                road.id,
                                end.as_str(),
                                other.road,
                                other.end.as_str()
                            ),
                            gap,
                        });
                    }
                }
            }
        }
    }
}

/// Whether `neighbour`, which `road` links to at its own `end`, points back at it from
/// `there`, either directly or through the junction they share.
pub fn links_back(road: &Road, end: RoadEnd, neighbour: &Road, there: RoadEnd) -> bool {
    match neighbour.link.at(there) {
        Some(RoadLinkTarget::Road(back)) => back.road == road.id && back.end == end,
        Some(RoadLinkTarget::Junction(_)) => road.is_connector(),
        None => false,
    }
}

/// How far apart roads linked end to end are where they meet.
///
/// Two roads meet where their centre lanes do: each reference line moved by its
/// `laneOffset`, which is where the lanes of both are laid out from. The builder
/// lays a road out from a reference line that continues its neighbour's, with
/// offsets that agree, so for a map it generated that is where the reference lines
/// meet; a document from another tool may instead carry the difference in its
/// `laneOffset` — two reference lines 3.5 m apart whose lanes are offset by 3.5 m
/// more on one of them, and meet.
///
/// For a map read from a file ([`ValidationConfig::imported`]) the gap is also no
/// wider than between the ends of any two lanes a connection joins across the
/// link, for a document whose lanes on one road start one lane further out than on
/// the other.
pub struct RoadLinkGaps<'a> {
    map: &'a Map,
    /// The connections that join a lane at each road end, by road and end; empty
    /// unless the map is held to [`ValidationConfig::imported`].
    across: HashMap<(&'a RoadId, RoadEnd), Vec<&'a LaneConnection>>,
}

impl<'a> RoadLinkGaps<'a> {
    pub fn new(map: &'a Map, config: ValidationConfig) -> Self {
        let mut across: HashMap<_, Vec<_>> = HashMap::new();
        if config.imported {
            for connection in map.connections.iter() {
                for endpoint in [&connection.from, &connection.to] {
                    if let Some(lane) = map.lanes.get(&endpoint.lane) {
                        across
                            .entry((&lane.road, endpoint.end.as_road_end()))
                            .or_default()
                            .push(connection);
                    }
                }
            }
        }
        RoadLinkGaps { map, across }
    }

    /// How far `road`'s `end` is from the road it is linked to. `None` when that
    /// end is not linked to another road that is in the map, or either road is a
    /// junction connector: a connector's reference line runs down the middle of its
    /// single lane, so it deliberately does *not* meet the approach's, and what has
    /// to meet there is the lane geometry, which the connections are checked by.
    pub fn gap(&self, road: &Road, end: RoadEnd) -> Option<f64> {
        let Some(RoadLinkTarget::Road(other)) = road.link.at(end) else {
            return None;
        };
        let neighbour = self.map.roads.get(&other.road)?;
        if road.is_connector() || neighbour.is_connector() {
            return None;
        }
        self.between(road, end)
    }

    /// The same distance whatever the roads are: a junction's connecting road is
    /// measured like any other.
    pub fn between(&self, road: &Road, end: RoadEnd) -> Option<f64> {
        let Some(RoadLinkTarget::Road(other)) = road.link.at(end) else {
            return None;
        };
        let neighbour = self.map.roads.get(&other.road)?;
        let sampling = self.map.metadata.sampling;
        let centre = |road: &Road, end: RoadEnd| {
            let station = road.station_at_end(end).ok()?;
            let frame = road.frame_at(station, sampling).ok()?;
            Some(frame.offset(road.lane_offset.evaluate(station)))
        };
        let mut gap = match centre(road, end).zip(centre(neighbour, other.end)) {
            Some((here, there)) => here.distance_to(there),
            None => road
                .endpoint(end)
                .distance_to(neighbour.endpoint(other.end)),
        };
        let at = |endpoint: &LaneEndpoint, road: &Road, end: RoadEnd| {
            self.map
                .lanes
                .get(&endpoint.lane)
                .filter(|lane| lane.road == road.id && endpoint.end == end.as_lane_end())
        };
        for connection in self.across.get(&(&road.id, end)).into_iter().flatten() {
            let joined = at(&connection.from, road, end)
                .zip(at(&connection.to, neighbour, other.end))
                .or_else(|| {
                    at(&connection.from, neighbour, other.end).zip(at(&connection.to, road, end))
                });
            if let Some((from, to)) = joined {
                let between = from
                    .endpoint(connection.from.end)
                    .distance_to(to.endpoint(connection.to.end));
                gap = gap.min(between);
            }
        }
        Some(gap)
    }
}

fn check_connections(map: &Map, config: ValidationConfig, issues: &mut Vec<ValidationIssue>) {
    for connection in map.connections.iter() {
        let from = map.lanes.get(&connection.from.lane);
        let to = map.lanes.get(&connection.to.lane);
        if from.is_none() {
            issues.push(ValidationIssue::DanglingLaneReference {
                referrer: connection.id.to_string(),
                lane: connection.from.lane.clone(),
            });
        }
        if to.is_none() {
            issues.push(ValidationIssue::DanglingLaneReference {
                referrer: connection.id.to_string(),
                lane: connection.to.lane.clone(),
            });
        }
        if let Some(junction) = &connection.junction {
            if !map.junctions.contains(junction) {
                issues.push(ValidationIssue::DanglingJunctionReference {
                    referrer: connection.id.to_string(),
                    junction: junction.clone(),
                });
            }
        }
        let (Some(from), Some(to)) = (from, to) else {
            continue;
        };

        // A connection has to leave by the end traffic actually leaves by — unless
        // it joins two pavements, which have no direction of travel to leave by.
        let footway = is_footway(from, to);
        if !footway && connection.from.end != from.direction.exit_end() {
            issues.push(ValidationIssue::InconsistentTravelDirection {
                connection: connection.id.clone(),
                detail: format!(
                    "lane {} runs {} so traffic leaves by its {} end, not its {} end",
                    from.id,
                    from.direction.as_str(),
                    from.direction.exit_end().as_str(),
                    connection.from.end.as_str()
                ),
            });
        }
        if !footway && connection.to.end != to.direction.entry_end() {
            issues.push(ValidationIssue::InconsistentTravelDirection {
                connection: connection.id.clone(),
                detail: format!(
                    "lane {} runs {} so traffic enters by its {} end, not its {} end",
                    to.id,
                    to.direction.as_str(),
                    to.direction.entry_end().as_str(),
                    connection.to.end.as_str()
                ),
            });
        }

        let (gap, boundary_gap) = connection_gap(from, connection.from.end, to, connection.to.end);
        if gap > config.position_tolerance {
            issues.push(ValidationIssue::ConnectionGap {
                connection: connection.id.clone(),
                gap,
            });
        }
        // The lane boundaries have to meet too, or the lanelet export cannot share
        // the points that make two lanelets continuous.
        if boundary_gap > config.position_tolerance {
            issues.push(ValidationIssue::GeometryDiscontinuity {
                detail: format!(
                    "the lane boundaries of connection {} do not meet",
                    connection.id
                ),
                gap: boundary_gap,
            });
        }
    }
}

/// How far apart the ends of two lanes a connection joins are, as validation
/// measures them: between their centres, and between their paired boundaries less
/// the difference in width, which a split or a merge has. A connection whose lanes
/// meet is one where both are within the position tolerance.
pub fn connection_gap(from: &Lane, from_end: LaneEnd, to: &Lane, to_end: LaneEnd) -> (f64, f64) {
    let centres = from.endpoint(from_end).distance_to(to.endpoint(to_end));
    (centres, boundary_gap(from_end, from, to_end, to))
}

/// How far apart the paired boundary endpoints of a connection are.
fn boundary_gap(from_end: LaneEnd, from: &Lane, to_end: LaneEnd, to: &Lane) -> f64 {
    let (from_left, from_right) = travel_edges_at(from, from_end);
    let (to_left, to_right) = travel_edges_at(to, to_end);
    // Lanes of different widths legitimately meet at a split or a merge; only the
    // narrower overlap has to line up, so compare the gap against the width
    // difference where they actually meet.
    let slack = (from.exit_width() - to.entry_width()).abs();
    let straight = from_left
        .distance_to(to_left)
        .max(from_right.distance_to(to_right));
    let crossed = from_left
        .distance_to(to_right)
        .max(from_right.distance_to(to_left));
    // Two pavements meet whichever way round: a footway has no direction, so its
    // left may be the other's right.
    let gap = if is_footway(from, to) {
        straight.min(crossed)
    } else {
        straight
    };
    (gap - slack).max(0.0)
}

/// The ends of a lane's boundaries at one of its ends, as the driver's left and
/// right: what [`Lane::travel_geometry`] would give there, without reversing the
/// curves to get it.
fn travel_edges_at(lane: &Lane, end: LaneEnd) -> (Point3, Point3) {
    let at = |curve: &crate::geometry::Curve3| match end {
        LaneEnd::Start => curve.start_point(),
        LaneEnd::End => curve.end_point(),
    };
    match lane.direction {
        Direction::Forward => (at(&lane.left_boundary), at(&lane.right_boundary)),
        Direction::Backward => (at(&lane.right_boundary), at(&lane.left_boundary)),
    }
}

/// Whether a connection joins two pavements, which have no direction of travel:
/// a pedestrian walks a pavement either way, so neither its ends nor its sides
/// are checked against a direction it does not have.
fn is_footway(from: &Lane, to: &Lane) -> bool {
    from.lane_type == LaneType::Sidewalk && to.lane_type == LaneType::Sidewalk
}

fn check_junctions(map: &Map, issues: &mut Vec<ValidationIssue>) {
    for junction in map.junctions.iter() {
        for road in junction
            .incoming_roads
            .iter()
            .chain(&junction.connecting_roads)
        {
            if !map.roads.contains(road) {
                issues.push(ValidationIssue::DanglingRoadReference {
                    referrer: junction.id.to_string(),
                    road: road.clone(),
                });
            }
        }
        for road in &junction.connecting_roads {
            match map.roads.get(road) {
                Some(connector) if connector.junction.as_ref() != Some(&junction.id) => issues
                    .push(ValidationIssue::JunctionMembershipMismatch {
                        junction: junction.id.clone(),
                        detail: format!(
                            "road {road} is listed as a connector but does not belong to it"
                        ),
                    }),
                _ => {}
            }
        }
    }

    for connection in map.connections.iter() {
        let Some(junction) = &connection.junction else {
            continue;
        };
        let Some(entry) = map.junctions.get(junction) else {
            continue;
        };
        for lane in [&connection.from.lane, &connection.to.lane] {
            let Some(lane) = map.lanes.get(lane) else {
                continue;
            };
            let known = entry.incoming_roads.contains(&lane.road)
                || entry.connecting_roads.contains(&lane.road);
            if !known {
                issues.push(ValidationIssue::JunctionMembershipMismatch {
                    junction: junction.clone(),
                    detail: format!(
                        "connection {} uses road {}, which the junction does not list",
                        connection.id, lane.road
                    ),
                });
            }
        }
    }
}

/// The same curve with each cubic drawn at `config`'s resolution.
fn finely(curve: &Curve3, config: SamplingConfig) -> Result<Curve3, crate::GeometryError> {
    Ok(match curve {
        Curve3::Bezier(bezier) => {
            let control = *bezier.control();
            let polygon: f64 = control
                .windows(2)
                .map(|pair| pair[0].distance_to(pair[1]))
                .sum();
            let segments = config.segments_for(polygon).max(bezier.segments());
            Curve3::Bezier(Bezier3::with_segments(control, segments)?)
        }
        Curve3::Composite(pieces) => Curve3::composite(
            pieces
                .iter()
                .map(|piece| finely(piece, config))
                .collect::<Result<Vec<_>, _>>()?,
        )?,
        other => other.clone(),
    })
}

/// A lane one of whose edges runs backwards against its road.
#[derive(Debug, Clone, PartialEq)]
pub struct LaneFold {
    pub lane: LaneId,
    /// How far the edge runs backwards in all, metres, the worse of its two edges.
    pub back: f64,
    /// Where along the road it runs backwards the most.
    pub station: f64,
}

/// Every lane one of whose edges runs backwards: where its road's reference line
/// bends towards the edge tighter than the edge stands off it. An edge `t` to the
/// left of a line bent left at curvature `κ` goes forwards at `1 − κt` the line's
/// pace, so past `κt = 1` it turns back on itself: a lane an OpenDRIVE consumer
/// draws as a loop, and whose `s` runs backwards along the ground.
///
/// Measured as OpenDRIVE has it: each edge the road's lane offset and the widths
/// inside it off the reference line, in plan, at every centimetre of a curved
/// line ([`IMPORTED_POSITION_TOLERANCE`], what a map is held to), whatever the
/// resolution the map draws it at: a consumer evaluates the curve itself.
pub fn lane_folds(map: &Map) -> Vec<LaneFold> {
    let fine = SamplingConfig::new(IMPORTED_POSITION_TOLERANCE).expect("a positive length");
    let mut folds = Vec::new();
    for road in map.roads.iter() {
        let Ok(samples) = finely(&road.reference_line, fine).and_then(|line| line.samples(fine))
        else {
            continue;
        };

        for (index, section) in road.sections.iter().enumerate() {
            let Ok((from, to)) = road.section_range(index) else {
                continue;
            };
            let lanes: Vec<&Lane> = section
                .lanes
                .iter()
                .filter_map(|id| map.lanes.get(id))
                .collect();
            for lane in &lanes {
                let sign = match lane.side {
                    crate::topology::LateralSide::Left => 1.0,
                    crate::topology::LateralSide::Right => -1.0,
                };
                let edges = |station: f64| {
                    let inner: f64 = lanes
                        .iter()
                        .filter(|other| other.side == lane.side && other.ordinal < lane.ordinal)
                        .map(|other| other.width_at(station))
                        .sum();
                    let inside = road.lane_offset.evaluate(station) + sign * inner;
                    [inside, inside + sign * lane.width_at(station)]
                };
                let mut back = [0.0_f64; 2];
                let mut worst = (0.0_f64, 0.0);
                for pair in samples.windows(2) {
                    let (a, b) = (&pair[0], &pair[1]);
                    if a.station < from - 1e-9 || b.station > to + 1e-9 {
                        continue;
                    }
                    let (ta, tb) = (edges(a.station), edges(b.station));
                    let (ua, ub) = (a.tangent.get(), b.tangent.get());
                    let (ax, ay) = (ua.x / ua.horizontal_norm(), ua.y / ua.horizontal_norm());
                    let (bx, by) = (ub.x / ub.horizontal_norm(), ub.y / ub.horizontal_norm());
                    let (mx, my) = (ax + bx, ay + by);
                    let norm = mx.hypot(my);
                    if norm <= 0.0 {
                        continue;
                    }
                    for (edge, held) in back.iter_mut().enumerate() {
                        // Each edge's point in plan, the left normal `t` off the line.
                        let (pa, pb) = (
                            (a.point.x - ay * ta[edge], a.point.y + ax * ta[edge]),
                            (b.point.x - by * tb[edge], b.point.y + bx * tb[edge]),
                        );
                        let forwards = ((pb.0 - pa.0) * mx + (pb.1 - pa.1) * my) / norm;
                        if forwards < 0.0 {
                            *held -= forwards;
                            if -forwards > worst.0 {
                                worst = (-forwards, (a.station + b.station) / 2.0);
                            }
                        }
                    }
                }
                let back = back[0].max(back[1]);
                if back > 0.0 {
                    folds.push(LaneFold {
                        lane: lane.id.clone(),
                        back,
                        station: worst.1,
                    });
                }
            }
        }
    }
    folds
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::builder::{LaneRef, LaneSpec, MapBuilder, RoadSpec};
    use crate::geometry::Point3;
    use crate::id::{BuildingId, BuildingPartId};
    use crate::semantics::MapObjectKind;
    use crate::topology::Direction;
    use crate::units::PositiveWidth;

    fn lanes() -> Vec<LaneSpec> {
        vec![
            LaneSpec::new(PositiveWidth::new(3.5).unwrap(), Direction::Forward),
            LaneSpec::new(PositiveWidth::new(3.5).unwrap(), Direction::Backward),
        ]
    }

    #[test]
    fn a_lane_that_stands_off_a_bend_further_than_its_radius_folds() {
        use crate::geometry::{Bezier3, Curve3, Poly3Profile, SamplingConfig};
        let mut builder = MapBuilder::default();
        builder
            .add_road(
                RoadSpec::line(
                    Point3::new(0.0, 0.0, 0.0),
                    Point3::new(8.0, 0.0, 0.0),
                    lanes(),
                )
                .unwrap()
                .with_name("bend"),
            )
            .unwrap();
        let mut map = builder.finish().unwrap();
        assert!(lane_folds(map.as_map()).is_empty());
        // Bent left through a quarter turn at 5 m: the 3.5 m lanes either side run
        // forwards. Moved 4 m to the left, the left lane's outer edge is 7.5 m inside
        // the bend, past its centre, and runs backwards; the right lane does not.
        let handle = 5.0 * 4.0 / 3.0 * std::f64::consts::FRAC_PI_8.tan();
        let quarter = Bezier3::new(
            [
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(handle, 0.0, 0.0),
                Point3::new(5.0, 5.0 - handle, 0.0),
                Point3::new(5.0, 5.0, 0.0),
            ],
            SamplingConfig::new(0.1).unwrap(),
        )
        .unwrap();
        let road = map.as_map_mut().roads.iter_mut().next().unwrap();
        road.reference_line = Curve3::Bezier(quarter);
        assert!(lane_folds(map.as_map()).is_empty());
        let road = map.as_map_mut().roads.iter_mut().next().unwrap();
        road.lane_offset = Poly3Profile::constant(4.0);
        let folds = lane_folds(map.as_map());
        assert_eq!(folds.len(), 1, "{folds:?}");
        let lane = &map.as_map().lanes.get(&folds[0].lane).unwrap();
        assert_eq!(lane.side, crate::topology::LateralSide::Left);
        // The edge 2.5 m past the centre of the bend goes round it backwards, a
        // quarter of a circle 2.5 m across.
        let back = 2.5 * std::f64::consts::FRAC_PI_2;
        assert!((folds[0].back - back).abs() < 0.05, "{}", folds[0].back);
    }

    #[test]
    fn a_well_formed_map_validates() {
        let mut builder = MapBuilder::default();
        let a = builder
            .add_road(
                RoadSpec::line(
                    Point3::new(0.0, 0.0, 10.0),
                    Point3::new(100.0, 0.0, 12.0),
                    lanes(),
                )
                .unwrap()
                .with_name("a"),
            )
            .unwrap();
        let b = builder
            .add_road(
                RoadSpec::line(
                    Point3::new(100.0, 0.0, 12.0),
                    Point3::new(200.0, 50.0, 15.0),
                    lanes(),
                )
                .unwrap()
                .with_name("b"),
            )
            .unwrap();
        builder.connect(&a, &b).unwrap();
        builder.finish().unwrap().validate().unwrap();
    }

    #[test]
    fn junction_connectors_between_curved_arms_validate() {
        // Straight out of a real drive (Odaiba, left-hand traffic): a one-lane ramp joining
        // a curved, sloping main road through a junction. The connector's boundaries missed
        // the lane width by 7 µm at its start and failed validation at machine precision.
        use crate::geometry::Curve3;
        use crate::map::TrafficHandedness;
        let mut builder = MapBuilder::default();
        builder.metadata_mut().handedness = TrafficHandedness::LeftHand;
        let ramp = builder
            .add_road(
                RoadSpec::new(
                    Curve3::polyline([
                        Point3::new(0.0, 0.0, 0.0),
                        Point3::new(2.1, -3.5, -0.01),
                        Point3::new(5.4, -10.8, 0.09),
                        Point3::new(7.3, -21.5, 0.05),
                        Point3::new(6.2, -27.1, -0.08),
                        Point3::new(3.7, -32.4, -0.09),
                        Point3::new(-0.5, -37.5, -0.14),
                    ])
                    .unwrap(),
                    vec![LaneSpec::new(
                        PositiveWidth::new(3.5).unwrap(),
                        Direction::Forward,
                    )],
                )
                .with_name("ramp"),
            )
            .unwrap();
        let main = builder
            .add_road(
                RoadSpec::new(
                    Curve3::polyline([
                        Point3::new(-0.5, -37.5, -0.14),
                        Point3::new(-12.3, -46.5, -0.24),
                        Point3::new(-27.3, -56.4, -0.31),
                        Point3::new(-44.2, -67.8, -0.49),
                        Point3::new(-61.5, -79.5, -0.68),
                        Point3::new(-77.8, -91.1, -0.91),
                        Point3::new(-92.0, -101.5, -1.09),
                        Point3::new(-106.8, -111.5, -1.28),
                        Point3::new(-119.6, -120.0, -1.29),
                    ])
                    .unwrap(),
                    vec![
                        LaneSpec::new(PositiveWidth::new(3.3).unwrap(), Direction::Forward),
                        LaneSpec::new(PositiveWidth::new(3.3).unwrap(), Direction::Forward),
                        LaneSpec::new(PositiveWidth::new(3.4).unwrap(), Direction::Backward),
                    ],
                )
                .with_name("main"),
            )
            .unwrap();
        let junction = builder.add_junction(Some("j"));
        builder.connect_via(&junction, &ramp, &main).unwrap();
        builder.finish().unwrap().validate().unwrap();
    }

    #[test]
    fn a_junction_between_curved_arms_validates_at_any_sampling_resolution() {
        // A roundabout: two arcs of a ring joined through a junction, which is the
        // shape that found this. A connector's reference line is a Bézier, and a
        // Bézier used to be measured at the *default* sampling however finely the map
        // was actually sampled — so a map sampled at anything finer reported a length
        // shorter than its own last vertex's station, the lane was cut before that
        // vertex, and the connector stopped a sampling step short of the lane it
        // joined. The map was sound; the resolution decided whether it validated.
        use crate::geometry::{Alignment, SamplingConfig};
        use crate::map::MapMetadata;
        let radius = 22.25;
        let gap = 20.0_f64.to_radians();

        for step in [0.25, 0.5, 1.0, 2.0, 4.0] {
            let metadata = MapMetadata {
                sampling: SamplingConfig::new(step).unwrap(),
                ..MapMetadata::default()
            };
            let mut builder = MapBuilder::new(metadata);

            let arms: Vec<_> = (0..2)
                .map(|index| {
                    let start_angle = index as f64 * std::f64::consts::FRAC_PI_2 + gap / 2.0;
                    let start =
                        Point3::new(radius * start_angle.cos(), radius * start_angle.sin(), 0.0);
                    let alignment =
                        Alignment::new(start, start_angle + std::f64::consts::FRAC_PI_2)
                            .arc(
                                (std::f64::consts::FRAC_PI_2 - gap) * radius,
                                1.0 / radius,
                                0.0,
                            )
                            .unwrap();
                    builder
                        .add_road(
                            RoadSpec::new(
                                alignment.finish().unwrap(),
                                vec![LaneSpec::new(
                                    PositiveWidth::new(3.5).unwrap(),
                                    Direction::Forward,
                                )],
                            )
                            .with_name(format!("arc{index}")),
                        )
                        .unwrap()
                })
                .collect();

            let junction = builder.add_junction(Some("j"));
            builder
                .connect_ends(
                    &arms[0],
                    RoadEnd::End,
                    &arms[1],
                    RoadEnd::Start,
                    Some(&junction),
                )
                .unwrap();

            let issues = builder
                .finish()
                .unwrap()
                .issues(ValidationConfig::default());
            assert!(
                issues.is_empty(),
                "sampled at {step} m: {}",
                issues
                    .iter()
                    .map(ValidationIssue::to_string)
                    .collect::<Vec<_>>()
                    .join("; ")
            );
        }
    }

    #[test]
    fn connector_between_a_curved_arm_and_its_continuation_validates() {
        // The same drive, further on: a four-plus-one lane main road bends into a
        // three-plus-three lane road through a junction; the connectors' end boundaries span
        // 3.2950 m and 3.2987 m for 3.3 m lanes — millimetres, not micrometres.
        use crate::geometry::Curve3;
        use crate::map::TrafficHandedness;
        let f = || LaneSpec::new(PositiveWidth::new(3.3).unwrap(), Direction::Forward);
        let b = || LaneSpec::new(PositiveWidth::new(3.5).unwrap(), Direction::Backward);
        let mut builder = MapBuilder::default();
        builder.metadata_mut().handedness = TrafficHandedness::LeftHand;
        let main = builder
            .add_road(
                RoadSpec::new(
                    Curve3::polyline([
                        Point3::new(-0.5, -37.5, -0.14),
                        Point3::new(-12.3, -46.5, -0.24),
                        Point3::new(-27.3, -56.4, -0.31),
                        Point3::new(-44.2, -67.8, -0.49),
                        Point3::new(-61.5, -79.5, -0.68),
                        Point3::new(-77.8, -91.1, -0.91),
                        Point3::new(-92.0, -101.5, -1.09),
                        Point3::new(-106.8, -111.5, -1.28),
                        Point3::new(-119.6, -120.0, -1.29),
                        Point3::new(-128.9, -126.2, -1.12),
                    ])
                    .unwrap(),
                    vec![f(), f(), f(), f(), b()],
                )
                .with_name("main"),
            )
            .unwrap();
        let south = builder
            .add_road(
                RoadSpec::new(
                    Curve3::polyline([
                        Point3::new(-138.7, -136.7, -0.78),
                        Point3::new(-139.2, -141.9, -0.68),
                        Point3::new(-134.7, -154.8, -0.54),
                        Point3::new(-127.1, -172.1, -0.39),
                        Point3::new(-118.8, -192.4, -0.21),
                        Point3::new(-110.2, -214.1, -0.03),
                    ])
                    .unwrap(),
                    vec![f(), f(), f(), b(), b(), b()],
                )
                .with_name("south"),
            )
            .unwrap();
        let junction = builder.add_junction(Some("j"));
        builder.connect_via(&junction, &main, &south).unwrap();
        builder.finish().unwrap().validate().unwrap();
    }

    #[test]
    fn roads_that_are_linked_but_do_not_meet_are_reported() {
        let mut builder = MapBuilder::default();
        let a = builder
            .add_road(
                RoadSpec::line(Point3::ORIGIN, Point3::new(100.0, 0.0, 0.0), lanes())
                    .unwrap()
                    .with_name("a"),
            )
            .unwrap();
        let b = builder
            .add_road(
                RoadSpec::line(
                    Point3::new(105.0, 0.0, 0.0),
                    Point3::new(200.0, 0.0, 0.0),
                    lanes(),
                )
                .unwrap()
                .with_name("b"),
            )
            .unwrap();
        builder.connect(&a, &b).unwrap();
        let error = builder.finish().unwrap().validate().unwrap_err();
        assert!(error.issues.iter().any(
            |issue| matches!(issue, ValidationIssue::RoadEndpointGap { gap, .. } if *gap > 4.0)
        ));
    }

    /// A map with one road and one building of `parts` parts on it, before validation,
    /// so a test can break one thing about the building and see what is said.
    fn map_with_a_building() -> (UnvalidatedMap, BuildingId) {
        use crate::buildings::{Building, BuildingPart, Footprint, Solid};

        let mut builder = MapBuilder::default();
        builder
            .add_road(
                RoadSpec::line(
                    Point3::new(0.0, 0.0, 0.0),
                    Point3::new(100.0, 0.0, 0.0),
                    lanes(),
                )
                .unwrap()
                .with_name("a"),
            )
            .unwrap();
        let mut map = builder.finish().unwrap();

        let id = BuildingId::new("high_street/left/0");
        let part = BuildingPartId::of_building(&id, 0);
        let footprint = Footprint::new(vec![
            Point3::new(10.0, 10.0, 0.0),
            Point3::new(20.0, 10.0, 0.0),
            Point3::new(20.0, 18.0, 0.0),
            Point3::new(10.0, 18.0, 0.0),
        ])
        .unwrap();
        map.as_map_mut()
            .buildings
            .insert(
                id.clone(),
                Building {
                    id: id.clone(),
                    parts: vec![part.clone()],
                    kind: "house".to_owned(),
                    frontage: None,
                },
            )
            .unwrap();
        map.as_map_mut()
            .building_parts
            .insert(
                part.clone(),
                BuildingPart {
                    id: part,
                    building: id.clone(),
                    solid: Solid::prism(footprint, 6.0),
                    kind: None,
                    levels: 2,
                },
            )
            .unwrap();
        (map, id)
    }

    #[test]
    fn a_part_its_building_does_not_list_is_a_part_no_file_would_carry() {
        let (mut map, id) = map_with_a_building();
        map.as_map_mut()
            .buildings
            .get_mut(&id)
            .unwrap()
            .parts
            .clear();

        let error = map.validate().unwrap_err();
        assert!(
            error.issues.iter().any(|issue| matches!(
                issue,
                ValidationIssue::ImplausibleBuilding { detail, .. }
                    if detail.contains("does not list it")
            )),
            "{:?}",
            error.issues
        );
    }

    #[test]
    fn a_ridge_has_to_run_somewhere() {
        use crate::buildings::{Roof, RoofShape};

        let (mut map, id) = map_with_a_building();
        let part = BuildingPartId::of_building(&id, 0);
        let solid = &mut map
            .as_map_mut()
            .building_parts
            .get_mut(&part)
            .unwrap()
            .solid;
        solid.roof = Roof {
            shape: RoofShape::Gabled,
            height: 2.5,
            direction: f64::NAN,
        };

        let error = map.validate().unwrap_err();
        assert!(
            error.issues.iter().any(|issue| matches!(
                issue,
                ValidationIssue::ImplausibleBuildingPart { detail, .. }
                    if detail.contains("pointing NaN")
            )),
            "{:?}",
            error.issues
        );
    }
    #[test]
    fn a_traffic_light_has_to_be_a_light_someone_could_build() {
        use crate::semantics::{LightBulb, LightColor, LightHead};

        let mut builder = MapBuilder::default();
        let road = builder
            .add_road(
                RoadSpec::line(
                    Point3::new(0.0, 0.0, 0.0),
                    Point3::new(100.0, 0.0, 0.0),
                    lanes(),
                )
                .unwrap(),
            )
            .unwrap();
        let light = builder
            .add_traffic_light(&LaneRef::new(road, 0), LaneEnd::End, 5.0)
            .unwrap();
        let mut map = builder.finish().unwrap();
        map.as_map_mut().objects.get_mut(&light).unwrap().kind = MapObjectKind::TrafficLight {
            head: LightHead {
                height: Some(0.0),
                bulbs: vec![LightBulb {
                    position: Point3::new(1.0, f64::INFINITY, 5.0),
                    color: LightColor::Red,
                    arrow: None,
                }],
            },
        };

        let error = map.validate().unwrap_err();
        let details: Vec<_> = error
            .issues
            .iter()
            .filter_map(|issue| match issue {
                ValidationIssue::ImplausibleTrafficLight { object, detail } if *object == light => {
                    Some(detail.as_str())
                }
                _ => None,
            })
            .collect();
        assert_eq!(details.len(), 2, "{:?}", error.issues);
        assert!(details[0].contains("0 m tall"), "{details:?}");
        assert!(details[1].contains("lamp 0"), "{details:?}");
    }
}

#[cfg(test)]
mod terrain_tests {
    use crate::builder::MapBuilder;
    use crate::geometry::Point3;
    use crate::id::TinSurfaceId;
    use crate::terrain::{Tin, TinSurface};

    fn with(tin: Tin) -> Vec<String> {
        let mut map = MapBuilder::default().finish().unwrap();
        let id = TinSurfaceId::new("land");
        map.as_map_mut()
            .tin_surfaces
            .insert(
                id.clone(),
                TinSurface {
                    id,
                    site: None,
                    breaklines: Vec::new(),
                    tin,
                },
            )
            .unwrap();
        map.issues(Default::default())
            .iter()
            .map(ToString::to_string)
            .collect()
    }

    #[test]
    fn triangles_that_overlap_without_sharing_an_edge_are_reported() {
        let p = |x, y| Point3::new(x, y, 0.0);
        // Two triangles crossing each other, and a third inside the first.
        let crossing = Tin::new(
            vec![
                p(0.0, 0.0),
                p(10.0, 0.0),
                p(0.0, 10.0),
                p(5.0, -2.0),
                p(12.0, 5.0),
                p(5.0, 8.0),
            ],
            vec![[0, 1, 2], [3, 4, 5]],
        )
        .unwrap();
        assert!(with(crossing).iter().any(|issue| issue.contains("overlap")));
        let nested = Tin::new(
            vec![
                p(0.0, 0.0),
                p(10.0, 0.0),
                p(0.0, 10.0),
                p(1.0, 1.0),
                p(3.0, 1.0),
                p(1.0, 3.0),
            ],
            vec![[0, 1, 2], [3, 4, 5]],
        )
        .unwrap();
        assert!(with(nested).iter().any(|issue| issue.contains("overlap")));
        // Two triangles side by side over a shared edge are a surface.
        let square = Tin::new(
            vec![p(0.0, 0.0), p(10.0, 0.0), p(10.0, 10.0), p(0.0, 10.0)],
            vec![[0, 1, 2], [0, 2, 3]],
        )
        .unwrap();
        let issues = with(square);
        assert!(issues.is_empty(), "{issues:?}");
    }
}
