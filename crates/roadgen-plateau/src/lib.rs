//! Reads Project PLATEAU's city models (CityGML 2.0) into the Canonical Road IR.
//!
//! PLATEAU is the 3D city model Japan's Ministry of Land, Infrastructure, Transport
//! and Tourism publishes, one folder of CityGML files per municipality. Three of its
//! themes, and two more where a city has made them, say something the IR holds:
//!
//! | PLATEAU | IR |
//! | --- | --- |
//! | `tran:Road` | roads, lanes and junctions |
//! | `bldg:Building` | buildings |
//! | `dem:ReliefFeature` | the land, one TIN surface |
//!
//! Buildings and land are copied. **Roads are reconstructed**, and it is as well to be
//! plain about how much: the model says which ground is road, at LOD1 as an outline
//! and at LOD2 and LOD3 with carriageway, footway and island told apart, and says
//! nothing of lanes' directions or of how they join. So this is a generator from a
//! coarser description:
//!
//! 1. the surfaces are told apart by height where one road passes over another
//!    ([`levels`]), laid on grids, and their skeletons are taken ([`surface`]);
//! 2. the skeleton becomes a graph, and that roads and junctions ([`graph`]);
//! 3. each road is given lanes by its width, and each junction its movements, and the
//!    core's own builder draws the lanes and the turns ([`network`]);
//! 4. where a road is clear of the land or of another, it is given a bridge ([`bridge`]).
//!
//! [`Imported::approximations`] says what was decided and how often.

mod bed;
mod bridge;
mod cutting;
mod ends;
mod error;
mod frame;
mod furniture;
mod gml;
mod graph;
mod hill;
mod levels;
mod models;
mod network;
mod raise;
mod surface;
mod surroundings;
mod things;
mod tunnel;

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

pub use error::ImportError;
use roadgen_core::asset::Note;
use roadgen_core::builder::MapBuilder;
use roadgen_core::geometry::SamplingConfig;
use roadgen_core::map::{Map, MapMetadata, Projection, TrafficHandedness};
use roadgen_core::trace::Trace;
use roadgen_core::units::GeoOrigin;
use roadgen_core::validation::UnvalidatedMap;

use frame::Frame;
use network::Circle;
pub use surroundings::Surroundings;

/// The part of a city to read: everything within `radius` metres of a place.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Area {
    pub latitude: f64,
    pub longitude: f64,
    pub radius: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ReadOptions {
    /// What to read. Everything in the files when left out, which for roads has to
    /// be a few kilometres across at most.
    pub area: Option<Area>,
    /// Where the map's origin is: the middle of the area, or of the files' contents,
    /// when left out.
    pub origin: Option<GeoOrigin>,
    /// How the map's coordinates are reported: [`Projection::Utm`] or
    /// [`Projection::Mgrs`], whose metres are the same.
    pub projection: Projection,
    /// How finely the lane boundaries are sampled.
    pub sampling: SamplingConfig,
    /// The size of the cells the road surface is laid on, metres.
    pub resolution: f64,
    pub roads: bool,
    pub buildings: bool,
    pub terrain: bool,
    /// The lights, signs, poles, fences and paint of the road.
    pub furniture: bool,
    /// The trees and the planted ground.
    pub vegetation: bool,
    /// A folder to write the shapes of the buildings at LOD2, and of the furniture and
    /// the plants, in, with the pictures on them, as glTF models. Each goes on the map as
    /// an [`Asset`](roadgen_core::asset::Asset), by its path in this folder; a building's
    /// and a traffic light's are drawn in place of the one the map has. Nothing is
    /// written, and the map has no models, when it is left out.
    pub models: Option<PathBuf>,
}

impl Default for ReadOptions {
    fn default() -> Self {
        ReadOptions {
            area: None,
            origin: None,
            projection: Projection::Utm,
            sampling: SamplingConfig::default(),
            resolution: 0.5,
            roads: true,
            buildings: true,
            terrain: true,
            furniture: true,
            vegetation: true,
            models: None,
        }
    }
}

/// A map read from a city model, and what the reading decided or left out.
#[derive(Debug, Clone)]
pub struct Imported {
    /// The map, not yet validated.
    pub map: UnvalidatedMap,
    pub approximations: Vec<String>,
    /// Which feature each road, building and surface was read from, by `gml:id`.
    pub trace: Trace,
    /// The roads and buildings as the map was asked to have them. Change them, and
    /// `surroundings.make` is the map again.
    pub builder: MapBuilder,
    pub surroundings: Surroundings,
}

/// What the reading could not keep, collected as it goes.
#[derive(Default)]
pub(crate) struct Notes(Vec<String>);

impl Notes {
    fn note(&mut self, line: impl Into<String>) {
        self.0.push(line.into());
    }
}

/// The themes read, by the folder a delivery keeps each in under `udx/`.
fn theme(path: &Path) -> Option<&'static str> {
    let name = path.file_name()?.to_str()?;
    let folder = path.parent().and_then(Path::file_name)?.to_str();
    ["tran", "bldg", "dem", "frn", "veg"]
        .into_iter()
        .find(|theme| folder == Some(*theme) || name.split('_').any(|part| part == *theme))
}

/// The CityGML files under a folder that hold a theme that is read, in order.
fn files_in(folder: &Path, out: &mut Vec<PathBuf>) -> std::io::Result<()> {
    let mut entries: Vec<PathBuf> = std::fs::read_dir(folder)?
        .map(|entry| entry.map(|entry| entry.path()))
        .collect::<Result<_, _>>()?;
    entries.sort();
    for path in entries {
        if path.is_dir() {
            files_in(&path, out)?;
        } else if path
            .extension()
            .is_some_and(|it| it.eq_ignore_ascii_case("gml"))
            && theme(&path).is_some()
        {
            out.push(path);
        }
    }
    Ok(())
}

/// Reads CityGML files, or the folders they are in — a municipality's whole delivery,
/// say, of which only the files the area is in are opened.
pub fn read<P: AsRef<Path>>(paths: &[P], options: &ReadOptions) -> Result<Imported, ImportError> {
    let io = |path: &Path, error: std::io::Error| {
        ImportError::Io(format!("{}: {error}", path.display()))
    };
    let bounds = area_bounds(options)?;
    let mut files = Vec::new();
    for path in paths {
        let path = path.as_ref();
        if path.is_dir() {
            files_in(path, &mut files).map_err(|error| io(path, error))?;
        } else {
            files.push(path.to_path_buf());
        }
    }
    files.retain(|path| {
        let asked = match theme(path) {
            Some("tran") => options.roads,
            Some("bldg") => options.buildings,
            Some("dem") => options.terrain,
            Some("frn") => options.furniture,
            Some("veg") => options.vegetation,
            _ => true,
        };
        let square = path
            .file_name()
            .and_then(|name| name.to_str())
            .and_then(frame::square);
        asked
            && match (bounds, square) {
                (Some(bounds), Some(square)) => {
                    roadgen_core::geometry::plan::overlap(bounds, square)
                }
                _ => true,
            }
    });
    if files.is_empty() {
        return Err(ImportError::Empty(
            "no CityGML file of a theme that is read covers the area".to_owned(),
        ));
    }
    let mut held = gml::Document::default();
    for path in &files {
        let xml = std::fs::read_to_string(path).map_err(|error| io(path, error))?;
        absorb(
            &mut held,
            &xml,
            &path.display().to_string(),
            bounds,
            options,
        )?;
    }
    let mut imported = assemble(held, options)?;
    imported.trace.files = files;
    Ok(imported)
}

/// Reads CityGML documents from strings.
pub fn from_strings(documents: &[&str], options: &ReadOptions) -> Result<Imported, ImportError> {
    let bounds = area_bounds(options)?;
    let mut held = gml::Document::default();
    for (index, xml) in documents.iter().enumerate() {
        absorb(
            &mut held,
            xml,
            &format!("document {index}"),
            bounds,
            options,
        )?;
    }
    assemble(held, options)
}

fn area_bounds(options: &ReadOptions) -> Result<Option<frame::Bounds>, ImportError> {
    if !(options.resolution.is_finite() && (0.1..=2.0).contains(&options.resolution)) {
        return Err(ImportError::Invalid(format!(
            "a resolution of {} m: it is between 0.1 and 2",
            options.resolution
        )));
    }
    if options.projection == Projection::LocalCartesian {
        return Err(ImportError::Invalid(
            "a city model is read in UTM metres: the projection is utm or mgrs".to_owned(),
        ));
    }
    let Some(area) = options.area else {
        return Ok(None);
    };
    GeoOrigin::new(area.latitude, area.longitude, 0.0).map_err(ImportError::invalid)?;
    if !(area.radius.is_finite() && area.radius > 0.0) {
        return Err(ImportError::Invalid(format!(
            "an area {} m in radius",
            area.radius
        )));
    }
    Ok(Some(frame::around(
        area.latitude,
        area.longitude,
        area.radius,
    )))
}

fn absorb(
    held: &mut gml::Document,
    xml: &str,
    name: &str,
    bounds: Option<frame::Bounds>,
    options: &ReadOptions,
) -> Result<(), ImportError> {
    let pictures = held.pictures.len();
    let folder = Path::new(name).parent().unwrap_or(Path::new(""));
    let keep = |at: gml::Position| bounds.is_none_or(|bounds| frame::holds(bounds, at));
    let mut read = gml::read(
        xml,
        name,
        &gml::Wanted {
            roads: options.roads,
            buildings: options.buildings,
            terrain: options.terrain,
            furniture: options.furniture,
            vegetation: options.vegetation,
            pictures: options.models.is_some(),
            keep: &keep,
        },
    )?;
    read.buildings.retain(|building| {
        let mut polygons = building
            .volumes
            .iter()
            .flat_map(|volume| volume.solid.iter().chain(&volume.outline));
        polygons.any(|polygon| polygon.exterior.iter().any(|&at| keep(at)))
    });
    // The pictures are counted on from those of the documents before.
    for (picture, _) in read.faces_mut().filter_map(|face| face.picture.as_mut()) {
        *picture += pictures;
    }
    let named = read.pictures.into_iter().map(|path| folder.join(path));
    held.pictures.extend(named);
    held.roads.extend(read.roads);
    held.buildings.extend(read.buildings);
    held.things.extend(read.things);
    held.triangles.extend(read.triangles);
    for (kind, count) in read.unread {
        *held.unread.entry(kind).or_default() += count;
    }
    Ok(())
}

/// The middle of everything read.
fn middle(held: &gml::Document) -> Option<GeoOrigin> {
    let roads = held
        .roads
        .iter()
        .flat_map(|road| &road.surfaces)
        .flat_map(|surface| &surface.polygon.exterior);
    let buildings = held
        .buildings
        .iter()
        .flat_map(|building| &building.volumes)
        .flat_map(|volume| volume.solid.iter().chain(&volume.outline))
        .flat_map(|polygon| &polygon.exterior);
    let land = held.triangles.iter().flatten();
    let things = (held.things.iter())
        .flat_map(|thing| &thing.faces)
        .flat_map(|face| &face.polygon.exterior);
    let bounds = roads.chain(buildings).chain(land).chain(things).fold(
        None,
        |bounds: Option<frame::Bounds>, at| {
            let b = bounds.unwrap_or([at[0], at[1], at[0], at[1]]);
            Some([
                b[0].min(at[0]),
                b[1].min(at[1]),
                b[2].max(at[0]),
                b[3].max(at[1]),
            ])
        },
    )?;
    GeoOrigin::new(
        (bounds[0] + bounds[2]) / 2.0,
        (bounds[1] + bounds[3]) / 2.0,
        0.0,
    )
    .ok()
}

fn assemble(mut held: gml::Document, options: &ReadOptions) -> Result<Imported, ImportError> {
    let mut notes = Notes::default();
    let mut trace = Trace::imported("citygml");
    // The files round the edge of a municipality repeat its neighbour's features.
    let mut seen = std::collections::HashSet::new();
    held.roads.retain(|road| seen.insert(road.id.clone()));
    held.things.retain(|thing| seen.insert(thing.id.clone()));

    let nothing = || ImportError::Empty("nothing that is read is in the area".to_owned());
    let origin = match (options.origin, options.area) {
        (Some(origin), _) => origin,
        (None, Some(area)) => {
            GeoOrigin::new(area.latitude, area.longitude, 0.0).map_err(ImportError::invalid)?
        }
        (None, None) => middle(&held).ok_or_else(nothing)?,
    };
    let frame = Frame::about(origin)?;
    let circle = match options.area {
        Some(area) => {
            let at = frame.place([area.latitude, area.longitude, 0.0])?;
            Some(Circle {
                middle: [at.x, at.y],
                radius: area.radius,
            })
        }
        None => None,
    };
    let metadata = MapMetadata {
        name: None,
        origin,
        projection: options.projection,
        handedness: TrafficHandedness::LeftHand,
        sampling: options.sampling,
        imported: true,
    };
    let land = things::land(&held.triangles, &frame, &mut notes)?;
    held.triangles = Vec::new();
    let locator = land.as_ref().map(|tin| tin.locator());
    let (mut builder, said) = network::lay_out(
        &held.roads,
        &frame,
        circle,
        options.resolution,
        land.as_ref(),
        metadata,
        &mut notes,
        &mut trace,
    )?;
    let mut town = Map::new(builder.metadata().clone());
    things::put_buildings(
        &mut town,
        &held.buildings,
        &frame,
        circle,
        locator.as_ref(),
        options
            .models
            .as_deref()
            .map(|folder| models::Models::new(folder, "buildings", &held.pictures)),
        &mut notes,
        &mut trace,
    )?;
    drop(locator);
    furniture::put_things(
        &mut builder,
        &mut town,
        &held,
        &frame,
        circle,
        options.models.as_deref(),
        &mut notes,
        &mut trace,
    )?;
    move_in(&mut builder, town)?;
    let surroundings = Surroundings { land, said };
    let map = surroundings.finish(builder.clone(), &mut notes, &mut trace)?;
    let it = map.as_map();
    if it.roads.is_empty()
        && it.buildings.is_empty()
        && it.tin_surfaces.is_empty()
        && it.assets.is_empty()
    {
        return Err(nothing());
    }
    say_unread(&held.unread, &mut notes);
    Ok(Imported {
        map,
        approximations: notes.0,
        trace,
        builder,
        surroundings,
    })
}

/// Has a builder put the buildings and models of a map on its own.
fn move_in(builder: &mut MapBuilder, town: Map) -> Result<(), ImportError> {
    for building in town.buildings.iter() {
        let parts = (building.parts.iter())
            .filter_map(|id| town.building_parts.get(id).cloned())
            .collect();
        (builder.add_building_of(building.clone(), parts)).map_err(ImportError::invalid)?;
    }
    for asset in town.assets.iter() {
        builder.note(Note::Asset(Box::new(asset.clone())));
    }
    for evidence in town.evidence {
        builder.note(Note::Evidence(evidence));
    }
    Ok(())
}

fn say_unread(unread: &BTreeMap<String, usize>, notes: &mut Notes) {
    if unread.is_empty() {
        return;
    }
    let kinds: Vec<String> = unread
        .iter()
        .map(|(kind, count)| format!("{count} {kind}"))
        .collect();
    notes.note(format!(
        "features the reader has no use for are left out: {}",
        kinds.join(", ")
    ));
}
