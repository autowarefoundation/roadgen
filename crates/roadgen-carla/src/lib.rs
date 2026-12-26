//! `roadgen-carla` — writes the canonical IR as a CARLA UE5 asset package.
//!
//! CARLA is a driving simulator built on Unreal Engine. A map in it is two files that
//! have to agree: an **`.fbx`** holding the surface the sensors see, and an
//! **`.xodr`** holding the road network the traffic drives. This writes both, plus
//! the descriptor CARLA's importer reads and the manifest that fetches the textures.
//!
//! Like the other exporters this is a thin lowering layer: it takes a [`ValidatedMap`]
//! and pushes nothing back into the IR.
//!
//! ```text
//!         ValidatedMap
//!              │
//!      ┌───────┴────────┐
//!      ▼                ▼
//!   surfaces       roadgen-opendrive
//!      │                │
//!    meshes           .xodr
//!      │                │
//!     fbx               │
//!      └───────┬────────┘
//!              ▼
//!     <Package>.json + <Map>/
//! ```
//!
//! # A tag is a mesh name
//!
//! This is the thing worth knowing about CARLA before writing anything for it, and it
//! is not in the documentation — it is in `MoveAssetsCommandlet.cpp`.
//!
//! CARLA's semantic segmentation does not read a material, a property or a mesh. It
//! reads the **folder** the imported asset ended up in, and the import puts an asset
//! in a folder by matching its **name** against six substrings. So the name of a mesh
//! inside the FBX is its semantic ground truth, spelled at one remove, and
//! [`tags`] is that whole chain written out where it can be tested.
//!
//! Get it wrong and nothing fails. The mesh imports, the map loads, the camera
//! renders — and the pavements come back labelled as ground. [`check`] exists mostly
//! for this.
//!
//! # What the surface is made of
//!
//! Six classes, from the cross-section the generator already produced: the
//! carriageway, the paint on it, the pavements beside it, the kerb faces between them,
//! the gutters at the foot of those, and the grass beyond. See [`surfaces`].
//!
//! # What kind of place
//!
//! A town or a mine is not a branch of this crate but parts on one map: the
//! caller draws the roads — streets, a ramp, haul roads — and puts pits, heaps and
//! pads in [`Places`], and [`environment::generate`] fills the IR with what stands
//! on and under them: buildings along the streets and on the pads, and one land
//! shaped by every part. The package is then written from the IR the same way for
//! every map, so this crate's export stays a lowering that pushes nothing back.
//!
//! # What stands beside it
//!
//! Traffic lights and signs, built to the cross-section — a pole on the pavement, an
//! arm long enough to reach over the lanes it governs — and written as props with a
//! placement manifest and a `map_logic.json`, so that CARLA adopts them as its own
//! lights rather than spawning its blueprints over the middle of the road. See
//! [`furniture`], which is also where the reasons are.
//!
//! # Example
//!
//! ```no_run
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! # let map: roadgen_core::ValidatedMap = unimplemented!();
//! let config = roadgen_carla::PackageConfig::new("Town01");
//! let package = roadgen_carla::write(&map, "Import/", &config)?;
//! println!("{} meshes, {} textures to fetch", package.meshes, package.textures.len());
//! # Ok(())
//! # }
//! ```

pub mod assets;
pub mod barriers;
mod blocks;
pub mod brief;
pub mod crosswalks;
mod depend;
mod dressing;
pub mod environment;
pub mod error;
pub mod facades;
pub mod fbx;
pub mod furniture;
pub mod ground;
pub mod inspect;
pub mod integration;
mod kept;
pub mod levels;
pub mod materials;
pub mod measure;
pub mod mesh;
pub mod obj;
pub mod package;
pub mod parts;
pub mod pointcloud;
pub mod props;
pub mod raster;
pub mod scene;
pub mod script;
mod seam;
pub mod simplify;
mod sky;
pub mod structures;
pub mod surfaces;
pub mod tags;
pub mod terrain;
pub mod water;

use std::collections::{BTreeMap, HashMap};
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use roadgen_core::geometry::Point3;
use roadgen_core::id::AssetId;
use roadgen_core::semantics::{MapObjectKind, SemanticClass};
use roadgen_core::trace::{IrRef, Relation, Trace};
use roadgen_core::ValidatedMap;

use dressing::Dressing;
use integration::Outcome;
use roadgen_core::look::Overlay;

pub use brief::{brief, Brief};
pub use environment::{HeapSpec, PadSpec, PitSpec, Places, RampSpec};
pub use error::ExportError;
pub use furniture::{SignKind, Timing};
pub use kept::Kept;
pub use materials::Material;
pub use mesh::Mesh;
pub use package::{Descriptor, MapEntry, PropEntry, TextureManifest, WaterMaterials};
pub use pointcloud::{PointCloudConfig, PointCloudMap};
pub use scene::{models, scene, SceneAsset, SceneMesh, Shelf, Surface};
pub use tags::{Folder, Label, Role};

/// Where the town goes.
///
/// The two answers are both wrong in different ways, and which is less wrong depends
/// on what the map is for — so it is a choice rather than a default nobody was told
/// about.
///
/// The reason there is a choice at all is that CARLA's map import has exactly six
/// names in it. `UMoveAssetsCommandlet` sorts a map's meshes into `Road`, `RoadLine`,
/// `SideWalk` and `Terrain`, **and nothing else**: its final `else` is `Terrain`. Then
/// `UPrepareAssetsForCookingCommandlet` places into the world exactly what it finds in
/// those four folders. A building can be in the map or correctly tagged, and the
/// import pipeline will not do both.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BuildingPlacement {
    /// In the map's own FBX: the town stands in the level, and every building
    /// segments as `Terrain` (10) rather than `Buildings` (3).
    ///
    /// The default, because a CARLA map with no town in it is not a town, and a wrong
    /// label on a building is recoverable in the editor while a missing town is a
    /// re-export.
    InMap,
    /// In an FBX of their own, declared in the descriptor's `props` with
    /// `tag: "Building"`: every building segments as `Buildings` (3), and it is the
    /// package's script and not CARLA's import that places them in the level.
    Props,
}

/// How a map is turned into a package. None of it is a matter of the shape of anything:
/// that is the map's own to say, in [`roadgen_core::scene`].
#[derive(Debug, Clone, PartialEq)]
pub struct PackageConfig {
    /// The package's name, which is the descriptor's file name and the folder CARLA
    /// imports into under `/Game/`.
    pub package: String,
    /// The map's name, which is the `.fbx`, the `.xodr`, the level and the prefix of
    /// every mesh name in the file.
    pub map: String,
    /// Whether CARLA replaces the package's materials with its own.
    ///
    /// On by default, because CARLA's road materials are built for its lighting and
    /// its sensors, and because a map that wears them looks like the maps it will be
    /// benchmarked against. Turn it off to see the textures this package ships.
    pub use_carla_materials: bool,
    pub buildings: BuildingPlacement,
    /// How long the lights show each colour.
    pub timing: Timing,
    /// The CARLA checkout the package's script imports into, when the caller said.
    /// Otherwise the script takes it from its arguments or the environment.
    pub carla_root: Option<String>,
    /// The Unreal Engine that checkout was built against, likewise.
    pub engine: Option<String>,
    /// Where the script puts the sun, in degrees, the way CARLA's weather spells it.
    pub sun_altitude: f64,
    pub sun_azimuth: f64,
    /// The Unreal materials the script gives the map's running and standing
    /// water, written into the descriptor.
    pub water: package::WaterMaterials,
    /// Where the files of the map's assets are kept, which their `uri`s are
    /// relative to.
    pub assets: PathBuf,
    /// Whether a model with no levels of its own is given some, to be drawn as from
    /// farther off.
    pub levels: bool,
    /// A folder that `roadgen.fetch_textures` filled, for a surface whose look changes
    /// only some of it to keep the pictures of the rest.
    pub textures: Option<PathBuf>,
    /// Whether the map's sky is written for the script to give the level. When it is not
    /// said, if it is any but a clear day.
    pub sky: Option<bool>,
}

impl Default for PackageConfig {
    fn default() -> Self {
        PackageConfig::new("roadgen")
    }
}

impl PackageConfig {
    pub fn new(name: impl AsRef<str>) -> Self {
        let name = tags::sanitize(name.as_ref());
        PackageConfig {
            package: format!("{name}Package"),
            map: name,
            use_carla_materials: true,
            buildings: BuildingPlacement::InMap,
            timing: Timing::default(),
            carla_root: None,
            engine: None,
            sun_altitude: 45.0,
            sun_azimuth: -50.0,
            water: package::WaterMaterials::default(),
            assets: PathBuf::new(),
            levels: false,
            textures: None,
            sky: None,
        }
    }

    /// The configuration a map exports under when the caller names none: the map's
    /// own name, or `roadgen` for a map that has none either.
    pub fn for_map(map: &ValidatedMap) -> Self {
        match map.metadata.name.as_deref() {
            Some(name) if !name.trim().is_empty() => PackageConfig::new(name),
            _ => PackageConfig::default(),
        }
    }

    pub fn with_package(mut self, package: impl AsRef<str>) -> Self {
        self.package = tags::sanitize(package.as_ref());
        self
    }

    pub fn with_buildings(mut self, buildings: BuildingPlacement) -> Self {
        self.buildings = buildings;
        self
    }

    pub fn with_carla_materials(mut self, use_carla_materials: bool) -> Self {
        self.use_carla_materials = use_carla_materials;
        self
    }

    /// The Unreal materials the map's water is given in place of its flat
    /// colours: `flowing` for a river's, `still` for a lake's or a pond's.
    pub fn with_water_materials(
        mut self,
        flowing: impl Into<String>,
        still: impl Into<String>,
    ) -> Self {
        self.water = package::WaterMaterials {
            flowing: flowing.into(),
            still: still.into(),
            ..package::WaterMaterials::default()
        };
        self
    }

    /// Bakes the CARLA checkout and its engine into the package's script.
    pub fn with_carla(mut self, carla_root: impl Into<String>, engine: impl Into<String>) -> Self {
        self.carla_root = Some(carla_root.into());
        self.engine = Some(engine.into());
        self
    }
}

/// What a package turned out to be.
#[derive(Debug, Clone, PartialEq)]
pub struct Package {
    /// The descriptor, which is the file CARLA's importer is pointed at.
    pub descriptor: PathBuf,
    pub fbx: PathBuf,
    pub xodr: PathBuf,
    /// The props FBX, when the town went into one.
    pub props: Option<PathBuf>,
    /// The lights' and the signs' FBX, when there were any.
    pub lights_fbx: Option<PathBuf>,
    pub signs_fbx: Option<PathBuf>,
    /// The placement manifest the package's script reads, when there was any
    /// furniture to place.
    pub furniture: Option<PathBuf>,
    /// CARLA's `map_logic.json`, written beside the `.xodr` when there are lights.
    pub map_logic: Option<PathBuf>,
    /// The FBX of the models put on the map, one per semantic class, but for those
    /// that are a light's or a sign's, which are in the two above.
    pub assets_fbx: Vec<PathBuf>,
    /// How many models there are, wherever they went.
    pub assets: usize,
    /// How many traffic lights and signs were built.
    pub lights: usize,
    pub signs: usize,
    /// The map's sky, when it was written.
    pub sky: Option<PathBuf>,
    /// How many meshes the map's FBX holds.
    pub meshes: usize,
    pub triangles: usize,
    /// How many meshes will carry each semantic class, worked out the way CARLA works
    /// it out — by running the mesh names back through its own classifier.
    pub labels: BTreeMap<Label, usize>,
    /// The texture files the package expects and does not yet have.
    pub textures: Vec<materials::Entry>,
    /// The script that imports the package into CARLA and gives it a sky.
    pub script: PathBuf,
    /// The `.obj` CARLA's navigation builder makes the pedestrians' mesh from.
    pub obj: PathBuf,
}

/// Builds the meshes a map's FBX is made of, without writing anything and without the
/// models put on the map.
pub fn to_meshes(map: &ValidatedMap, config: &PackageConfig) -> Vec<Mesh> {
    let (mut meshes, town) = divided(scene(map, config));
    if config.buildings == BuildingPlacement::InMap {
        meshes.extend(town);
    }
    meshes
}

/// What of a scene is the map's surface, and what is its town. The lights and the signs are
/// in neither: a package has each drawn about its own foot ([`furniture`]).
fn divided(mut drawn: Vec<Arc<SceneMesh>>) -> (Vec<Mesh>, Vec<Mesh>) {
    drawn.retain(|entry| !matches!(entry.mesh.role, Role::TrafficLight | Role::TrafficSign));
    let meshes = drawn
        .into_iter()
        .map(|entry| Arc::unwrap_or_clone(entry).mesh);
    meshes.partition(|mesh| mesh.role != Role::Building)
}

/// The map's scene as anything that draws it has it — see [`divided`] — and the models that
/// stand in it. Nothing that is written of a map has its meshes from anywhere else.
fn staged(
    map: &ValidatedMap,
    config: &PackageConfig,
) -> Result<(Vec<Arc<SceneMesh>>, Vec<SceneAsset>), ExportError> {
    let generated = Surface::build(map, config, None);
    let models = generated.stand(map, config, &mut Shelf::default(), false, &[])?;
    Ok((generated.drawn(map, &models), models))
}

/// Writes Autoware's point-cloud map of the surface the package's level is built
/// of into `directory` — see [`pointcloud`] for the layout.
///
/// The meshes are the ones [`write`] puts in the FBX, and the town wherever it goes
/// (in the map, or as props the package's script stands in the level): what the
/// simulated LiDAR sees. `locate` turns a point in the map's frame into the frame
/// Autoware reads the map in — the Lanelet2 map's `local_x`, `local_y` and `ele` —
/// which only the Lanelet2 exporter knows how to work out for every projection.
pub fn write_pointcloud_map<E: std::fmt::Display>(
    map: &ValidatedMap,
    directory: impl AsRef<Path>,
    config: &PackageConfig,
    pointcloud: &PointCloudConfig,
    mut locate: impl FnMut(Point3) -> Result<[f64; 3], E>,
) -> Result<PointCloudMap, ExportError> {
    // Before sampling: a spacing of zero would never finish doing it.
    pointcloud.validate()?;
    // With whatever somebody modelled, which a LiDAR sees as well as anything, with
    // what it stands on and without the ground under that.
    let (drawn, models) = staged(map, config)?;
    let (mut meshes, town) = divided(drawn);
    meshes.extend(town);
    if pointcloud.road_only {
        use tags::Role::*;
        meshes.retain(|mesh| matches!(mesh.role, Road | Marking | Sidewalk | Curb | Gutter));
    }
    for entry in models.iter().filter(|_| !pointcloud.road_only) {
        meshes.push(entry.mesh());
        meshes.extend(entry.join.iter().map(|join| join.mesh.clone()));
    }
    let points = pointcloud::sample(&meshes, pointcloud.spacing)
        .into_iter()
        .map(|point| locate(point).map_err(|error| ExportError::Projection(error.to_string())))
        .collect::<Result<Vec<_>, _>>()?;
    pointcloud::write(&points, directory, pointcloud)
}

/// Writes the package into `directory`, creating it if it is not there.
pub fn write(
    map: &ValidatedMap,
    directory: impl AsRef<Path>,
    config: &PackageConfig,
) -> Result<Package, ExportError> {
    write_traced(map, directory, config).map(|(package, _)| package)
}

/// Writes the package, and says where each element of the IR went.
///
/// The road network is the `.xodr`, so most of the trace is the OpenDRIVE
/// exporter's own, with its names unchanged: a CARLA map *is* that document, and
/// a lane is found in it the way it is found in any other. What the package adds is
/// the furniture — `actor:<name>` for each light and sign the script stands in the
/// level, which is the name CARLA's editor shows it by. The meshes are not traced:
/// a surface is cut from many lanes at once and belongs to none of them.
///
/// The trace names every file the package wrote but the meshes, which no link
/// points into and which are by far the largest: hashing them again on every write
/// and every load would buy nothing.
pub fn write_traced(
    map: &ValidatedMap,
    directory: impl AsRef<Path>,
    config: &PackageConfig,
) -> Result<(Package, Trace), ExportError> {
    if config.map.is_empty() {
        return Err(ExportError::Name("the map has no name".into()));
    }
    // Before anything is written: a model that cannot be read is found out now.
    let (drawn, models) = staged(map, config)?;
    let wears = Dressing::of(map, &drawn, config);
    let pictures = dressing::lay(&drawn, &wears.overlays);
    let (mut meshes, mut town) = divided(drawn);
    if config.buildings == BuildingPlacement::InMap {
        meshes.append(&mut town);
    }
    let others = props::others(&models, config)?;
    let root = directory.as_ref();
    let folder = root.join(&config.map);
    let textures = folder.join(materials::TEXTURE_DIRECTORY);
    fs::create_dir_all(&textures).map_err(|error| ExportError::Io(error.to_string()))?;
    let sky = sky::write(map, &folder, config)?;

    let fbx_path = folder.join(format!("{}.fbx", config.map));
    write_text(&fbx_path, &fbx::document(&meshes, creator()))?;

    // The furniture before the OpenDRIVE, because the OpenDRIVE is told where it
    // stands: a signal written anywhere but at the foot of its pole is a signal
    // CARLA puts a pole of its own under.
    let mut furniture = furniture::build(map, &config.map);
    // A light or a sign somebody modelled stands where its model does and is drawn
    // by it; everything else the package says of it stays.
    let mut palette = assets::Palette::default();
    let standing = assets::dress(&mut furniture, &models, &others, &mut palette);
    // CARLA's GNSS sensor takes the map's geographic origin from `+lat_0`/`+lon_0`
    // in the header and reads nothing else of the string, so the header is written
    // with the origin in those two places whatever the map's projection.
    let mut options = roadgen_opendrive::Options {
        geo_reference: Some(roadgen_opendrive::origin_proj_string(map)),
        ..Default::default()
    };
    for placed in furniture.iter() {
        options
            .signals
            .insert(placed.object.clone(), placed.signal.clone());
    }

    // The OpenDRIVE is written by the OpenDRIVE exporter, not by this one. A CARLA
    // map is a mesh and a road network and they have to be the same road network;
    // writing a second one here would be two chances to be wrong about it.
    let xodr_path = folder.join(format!("{}.xodr", config.map));
    let opendrive = roadgen_opendrive::write_with_traced(map, &xodr_path, &options)
        .map_err(|error| ExportError::OpenDrive(error.to_string()))?;
    let mut trace = Trace::new("carla");
    trace.links = opendrive.links;

    let mut props_path = None;
    let mut props = Vec::new();
    if !town.is_empty() {
        // Named after the prop, because the import names every mesh in the
        // file `<file>_<node>` and the manifest has to say where each landed.
        let prop = format!("{}_Buildings", config.map);
        let file = format!("{prop}.fbx");
        let path = folder.join(&file);
        write_text(&path, &fbx::document(&town, creator()))?;
        props.push(PropEntry {
            name: prop,
            source: relative(&config.map, &file),
            size: "huge".to_owned(),
            tag: Folder::Building.as_str().to_owned(),
        });
        props_path = Some(path);
    }
    let mut lights_fbx = None;
    let mut signs_fbx = None;
    let mut furniture_path = None;
    let mut map_logic_path = None;
    // A lit tunnel's lamps are hung by the furniture's script, with or without
    // any other furniture to stand.
    let lit = !structures::tunnel_lamps(map).is_empty();
    let mut assets_fbx = Vec::new();
    let dressed = !wears.is_empty();
    let joined = models.iter().any(|entry| entry.join.is_some());
    let placing = !furniture.is_empty()
        || !town.is_empty()
        || lit
        || !standing.is_empty()
        || joined
        || dressed;
    if placing {
        let looks = dressing::looks(
            &wears,
            &models,
            |asset| {
                // By the name of the mesh it is drawn as: a light's or a sign's, or its own.
                let worn = furniture.iter().filter(|p| p.asset.as_ref() == Some(asset));
                let own = format!("{}_{}", config.map, tags::sanitize(asset.as_str()));
                worn.map(|p| p.mesh.name.clone()).chain([own]).collect()
            },
            &mut palette,
        )?;
        let mut laid = Vec::new();
        for (which, class, mut mesh) in pictures {
            let held = &wears.overlays[which];
            let word = class.as_str();
            mesh.name = format!("{}_Overlay_{which}_{word}", config.map);
            mesh.materials = vec![palette.look(&held.overlay.id, &held.look, held.under())?];
            laid.push((&held.overlay, class, mesh));
        }
        let (paths, stood) = write_assets(
            &folder,
            config,
            &standing,
            &models,
            &others,
            laid,
            &mut palette,
            &mut props,
            &mut trace,
        )?;
        assets_fbx = paths;
        let written = write_furniture(
            map, &folder, config, &furniture, &town, &palette, stood, looks, &mut props, &mut trace,
        )?;
        lights_fbx = written.lights_fbx;
        signs_fbx = written.signs_fbx;
        furniture_path = Some(written.manifest);
        map_logic_path = written.map_logic;
    }

    // The same surfaces once more, for the pedestrians' navigation mesh — with the
    // town, wherever it went, since a pedestrian walks round a building whether it
    // is a prop or part of the map.
    let obj_path = folder.join(format!("{}.obj", config.map));
    let walkable: Vec<Mesh> = meshes
        .iter()
        .chain(town.iter())
        .cloned()
        .chain(models.iter().map(SceneAsset::mesh))
        .chain(
            models
                .iter()
                .filter_map(|entry| Some(entry.join.as_ref()?.mesh.clone())),
        )
        .collect();
    write_text(&obj_path, &obj::document(&walkable, map))?;

    let descriptor = Descriptor {
        maps: vec![MapEntry {
            name: config.map.clone(),
            source: relative(&config.map, &format!("{}.fbx", config.map)),
            use_carla_materials: config.use_carla_materials,
            xodr: relative(&config.map, &format!("{}.xodr", config.map)),
            water: package::WaterSlots::new(&config.water),
        }],
        props,
    };
    let descriptor_path = root.join(format!("{}.json", config.package));
    write_text(
        &descriptor_path,
        &descriptor
            .to_json()
            .map_err(|error| ExportError::Json(error.to_string()))?,
    )?;
    let script_path = root.join(format!("{}.py", config.package));
    let water = meshes.iter().any(|mesh| {
        mesh.materials
            .iter()
            .any(|&m| m == materials::FLOWING_WATER || m == materials::STILL_WATER)
    });
    write_text(&script_path, &script::script(config, placing, water))?;
    make_executable(&script_path)?;

    let wanted: Vec<usize> = {
        let mut wanted: Vec<usize> = meshes
            .iter()
            .flat_map(|mesh| mesh.materials.iter().copied())
            .collect();
        wanted.sort_unstable();
        wanted.dedup();
        wanted
    };
    let entries = materials::manifest(&wanted);
    let manifest = TextureManifest::new(entries.clone());
    let texture_manifest_path = textures.join("polyhaven.manifest");
    write_text(
        &texture_manifest_path,
        &manifest
            .to_json()
            .map_err(|error| ExportError::Json(error.to_string()))?,
    )?;
    let credits_path = textures.join("CREDITS.md");
    write_text(&credits_path, &materials::credits(&entries))?;

    let mut labels: BTreeMap<Label, usize> = BTreeMap::new();
    for mesh in &meshes {
        *labels.entry(tags::label_of(&mesh.name)).or_default() += 1;
    }

    for placed in furniture.iter() {
        *labels
            .entry(placed.role.intended_folder().label())
            .or_default() += 1;
    }

    trace.files = [
        Some(&descriptor_path),
        Some(&xodr_path),
        props_path.as_ref(),
        furniture_path.as_ref(),
        map_logic_path.as_ref(),
        Some(&script_path),
        Some(&texture_manifest_path),
        Some(&credits_path),
    ]
    .into_iter()
    .flatten()
    .cloned()
    .collect();

    let package = Package {
        script: script_path,
        obj: obj_path,
        sky,
        descriptor: descriptor_path,
        fbx: fbx_path,
        xodr: xodr_path,
        props: props_path,
        lights_fbx,
        signs_fbx,
        assets: map.assets.len(),
        assets_fbx,
        furniture: furniture_path,
        map_logic: map_logic_path,
        lights: furniture.lights.len(),
        signs: furniture.signs.len(),
        meshes: meshes.len(),
        triangles: meshes.iter().map(Mesh::triangle_count).sum(),
        labels,
        // Only the ones that are not there. A package exported twice into the same
        // directory keeps the pictures it already fetched.
        textures: entries
            .into_iter()
            .filter(|entry| !folder.join(&entry.path).exists())
            .collect(),
    };
    Ok((package, trace))
}

/// What writing the furniture produced.
struct WrittenFurniture {
    lights_fbx: Option<PathBuf>,
    signs_fbx: Option<PathBuf>,
    manifest: PathBuf,
    map_logic: Option<PathBuf>,
}

/// Writes the models that are no light's and no sign's as props, a file for each
/// class, since a file has one tag; and the pictures of every model, those included.
#[allow(clippy::too_many_arguments)]
fn write_assets(
    folder: &Path,
    config: &PackageConfig,
    standing: &[&SceneAsset],
    models: &[SceneAsset],
    others: &HashMap<AssetId, props::Others>,
    laid: Vec<(&Overlay, SemanticClass, Mesh)>,
    palette: &mut assets::Palette,
    props: &mut Vec<PropEntry>,
    trace: &mut Trace,
) -> Result<(Vec<PathBuf>, Vec<package::StoodAsset>), ExportError> {
    let mut files: BTreeMap<(String, &str), Vec<Mesh>> = BTreeMap::new();
    let mut stood = Vec::new();
    let name_of = |entry: &SceneAsset| {
        let id = tags::sanitize(entry.asset.id.as_str());
        format!("{}_{id}", config.map)
    };
    let mut stand =
        |entry: &SceneAsset, id: String, of: &[IrRef], mesh: Mesh, besides: props::Besides| {
            let name = mesh.name.clone();
            let tag = assets::folder_of(entry.asset.class);
            let prop = format!("{}_Assets_{tag}", config.map);
            let position = entry.asset.placement.position;
            let path = |name: &str| package::prop_asset_path(&config.package, tag, &prop, name);
            stood.push(package::StoodAsset {
                asset: path(&name),
                name,
                id,
                position: [position.x, position.y, position.z],
                elements: of.iter().map(|held| held.to_string()).collect(),
                besides: besides_entry(&besides, path),
                picture: false,
            });
            let file = files.entry((prop.clone(), tag)).or_default();
            file.push(mesh);
            file.extend(besides.solids.into_iter().chain(besides.levels));
        };
    // What a model stands on is placed whether the model is, or a light wears it.
    for entry in models {
        let name = format!("{}_Join", name_of(entry));
        if let Some(mesh) = assets::local_join(entry, name, palette) {
            let id = format!("join/{}", entry.asset.id);
            stand(entry, id, &[], mesh, props::Besides::default());
        }
    }
    for entry in standing {
        let name = name_of(entry);
        let position = entry.asset.placement.position;
        let mesh = assets::local_mesh(entry, position, 0.0, name.clone(), palette);
        trace.link(
            entry.asset.id.clone(),
            format!("actor:{name}"),
            Relation::Exact,
        );
        let others = &others[&entry.asset.id];
        let besides = props::besides(&entry.asset, others, position, 0.0, &name, palette);
        let id = entry.asset.id.to_string();
        stand(entry, id, &entry.asset.elements, mesh, besides);
    }
    for (overlay, class, mut mesh) in laid {
        // About the middle of the overlay, as every prop is about its own.
        let ([x, y], z) = (overlay.position, overlay.height);
        let middle = Point3::new(x, y, z.unwrap_or(0.0));
        mesh = assets::seen_from(mesh, middle, 0.0);
        let tag = assets::folder_of(class);
        let prop = format!("{}_Overlays_{tag}", config.map);
        stood.push(package::StoodAsset {
            asset: package::prop_asset_path(&config.package, tag, &prop, &mesh.name),
            name: mesh.name.clone(),
            id: format!("overlay/{}", overlay.id),
            position: [middle.x, middle.y, middle.z],
            elements: Vec::new(),
            besides: package::BesidesEntry::default(),
            picture: true,
        });
        files.entry((prop, tag)).or_default().push(mesh);
    }
    for (path, bytes) in palette.pictures() {
        let path = folder.join(path);
        fs::write(&path, bytes)
            .map_err(|error| ExportError::Io(format!("{}: {error}", path.display())))?;
    }
    let mut paths = Vec::new();
    for ((prop, tag), meshes) in files {
        let file = format!("{prop}.fbx");
        let path = folder.join(&file);
        write_text(
            &path,
            &fbx::document_in(&meshes, palette.paints(), creator()),
        )?;
        props.push(PropEntry {
            name: prop,
            source: relative(&config.map, &file),
            size: "medium".to_owned(),
            tag: tag.to_owned(),
        });
        paths.push(path);
    }
    Ok((paths, stood))
}

/// Writes the lights and the signs as props, the manifest that places them and
/// the `map_logic.json` that makes CARLA adopt the lights, and records in `trace`
/// which actor each IR object is placed as.
#[allow(clippy::too_many_arguments)]
fn write_furniture(
    map: &ValidatedMap,
    folder: &Path,
    config: &PackageConfig,
    furniture: &furniture::Furniture,
    town: &[Mesh],
    palette: &assets::Palette,
    stood: Vec<package::StoodAsset>,
    looks: BTreeMap<String, BTreeMap<String, String>>,
    props: &mut Vec<PropEntry>,
    trace: &mut Trace,
) -> Result<WrittenFurniture, ExportError> {
    let mut placements: [Vec<package::Placement>; 2] = [Vec::new(), Vec::new()];
    let mut paths = [None, None];
    for (index, (placed, role)) in [
        (&furniture.lights, Role::TrafficLight),
        (&furniture.signs, Role::TrafficSign),
    ]
    .into_iter()
    .enumerate()
    {
        if placed.is_empty() {
            continue;
        }
        let tag = role.intended_folder();
        let prop = format!("{}_{}s", config.map, tag.as_str());
        let file = format!("{prop}.fbx");
        let meshes: Vec<Mesh> = placed
            .iter()
            .flat_map(|placed| {
                std::iter::once(&placed.mesh)
                    .chain(placed.lamps.as_ref())
                    .chain(placed.besides.meshes())
            })
            // One model of several signs is in the file once, as the first's.
            .filter(|mesh| !mesh.is_empty())
            .cloned()
            .collect();
        let path = folder.join(&file);
        write_text(
            &path,
            &fbx::document_in(&meshes, palette.paints(), creator()),
        )?;
        props.push(PropEntry {
            name: prop.clone(),
            source: relative(&config.map, &file),
            size: "medium".to_owned(),
            tag: tag.as_str().to_owned(),
        });
        for placed in placed {
            let path =
                |name: &str| package::prop_asset_path(&config.package, tag.as_str(), &prop, name);
            // The manifest's name is the one the script labels the actor with.
            trace.link(
                placed.object.clone(),
                format!("actor:{}", placed.mesh.name),
                Relation::Exact,
            );
            placements[index].push(package::Placement {
                name: placed.mesh.name.clone(),
                asset: match placed.mesh.is_empty() {
                    true => String::new(),
                    false => path(&placed.mesh.name),
                },
                lamps_asset: placed.lamps.as_ref().map(|lamps| path(&lamps.name)),
                object: placed.object.to_string(),
                signal: roadgen_opendrive::signal_id(map, &placed.object).unwrap_or_default(),
                position: [placed.position.x, placed.position.y, placed.position.z],
                heading: placed.heading,
                carla_state: match placed.role {
                    Role::TrafficSign => placed.kind.carla_state().map(str::to_owned),
                    _ => None,
                },
                arm_length: placed.arm_length,
                model: placed.asset.as_ref().map(|id| id.to_string()),
                besides: besides_entry(&placed.besides, path),
            });
        }
        paths[index] = Some(path);
    }
    let [lights, signs] = placements;
    let [lights_fbx, signs_fbx] = paths;

    let manifest = package::FurnitureManifest {
        package: config.package.clone(),
        map: config.map.clone(),
        lamps: package::LampSlots {
            red: materials::MATERIALS[materials::LAMP_RED].name.to_owned(),
            amber: materials::MATERIALS[materials::LAMP_AMBER].name.to_owned(),
            green: materials::MATERIALS[materials::LAMP_GREEN].name.to_owned(),
        },
        lights,
        signs,
        buildings: town
            .iter()
            .map(|mesh| package::BuildingProp {
                name: mesh.name.clone(),
                asset: package::prop_asset_path(
                    &config.package,
                    Folder::Building.as_str(),
                    &format!("{}_Buildings", config.map),
                    &mesh.name,
                ),
            })
            .collect(),
        assets: stood,
        materials: (palette.paints().iter())
            .filter_map(|paint| paint.whole.clone())
            .collect(),
        looks,
        tunnel_lamps: structures::tunnel_lamps(map)
            .into_iter()
            .map(|lamp| package::TunnelLampEntry {
                position: [lamp.position.x, lamp.position.y, lamp.position.z],
                heading: lamp.heading,
            })
            .collect(),
    };
    // Neither of these can end in `.json`: `Import.py` takes every `.json` under
    // `Import/` for a package descriptor and runs the import commandlets on it.
    // CARLA wants the second as `map_logic.json`, but beside the `.xodr` in its
    // content tree, which is where `roadgen.carla_furniture` copies it to.
    let manifest_path = folder.join(package::FURNITURE_MANIFEST);
    write_text(
        &manifest_path,
        &manifest
            .to_json()
            .map_err(|error| ExportError::Json(error.to_string()))?,
    )?;

    let mut map_logic = None;
    if !furniture.lights.is_empty() {
        let groups = roadgen_opendrive::signal_groups(map.as_map());
        let mut entries = Vec::with_capacity(furniture.lights.len());
        for placed in &furniture.lights {
            let group = groups
                .iter()
                .find(|group| group.lights.contains(&placed.object));
            let junction_id = group
                .and_then(|group| group.junction.as_ref())
                .and_then(|junction| roadgen_opendrive::junction_id(map, junction))
                .and_then(|id| id.parse::<i64>().ok())
                .unwrap_or(-1);
            let lane_ids = placed
                .lanes
                .iter()
                .filter_map(|lane| roadgen_opendrive::lane_id(map, lane))
                .map(|(_, lane)| lane)
                .collect();
            entries.push(package::MapLogicLight {
                actor_name: placed.mesh.name.clone(),
                signal_id: roadgen_opendrive::signal_id(map, &placed.object).unwrap_or_default(),
                junction_id,
                group_id: group.map(|group| group.id.clone()).unwrap_or_default(),
                timing: package::MapLogicTiming {
                    red: config.timing.red,
                    green: config.timing.green,
                    amber: config.timing.amber,
                    amber_blink_interval: 0.25,
                },
                modules: vec![package::MapLogicModule { lane_ids }],
            });
        }
        let path = folder.join(package::MAP_LOGIC);
        write_text(
            &path,
            &package::MapLogic {
                traffic_lights: entries,
            }
            .to_json()
            .map_err(|error| ExportError::Json(error.to_string()))?,
        )?;
        map_logic = Some(path);
    }

    Ok(WrittenFurniture {
        lights_fbx,
        signs_fbx,
        manifest: manifest_path,
        map_logic,
    })
}

/// What a prop has besides its mesh, as the manifest has it, `path` saying where a mesh
/// of its file is once it is imported.
fn besides_entry(held: &props::Besides, path: impl Fn(&str) -> String) -> package::BesidesEntry {
    package::BesidesEntry {
        solids: !held.solids.is_empty(),
        levels: held.levels.iter().map(|mesh| path(&mesh.name)).collect(),
    }
}

fn creator() -> &'static str {
    concat!("roadgen ", env!("CARGO_PKG_VERSION"))
}

/// A path inside the package, the way the descriptor spells one.
fn relative(map: &str, file: &str) -> String {
    format!("./{map}/{file}")
}

/// Marks a written script runnable, where the file system has such a thing.
fn make_executable(path: &Path) -> Result<(), ExportError> {
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let mut permissions = fs::metadata(path)
            .map_err(|error| ExportError::Io(error.to_string()))?
            .permissions();
        permissions.set_mode(permissions.mode() | 0o111);
        fs::set_permissions(path, permissions)
            .map_err(|error| ExportError::Io(error.to_string()))?;
    }
    #[cfg(not(unix))]
    let _ = path;
    Ok(())
}

fn write_text(path: &Path, text: &str) -> Result<(), ExportError> {
    fs::write(path, text).map_err(|error| ExportError::Io(format!("{}: {error}", path.display())))
}

/// One thing a package does not carry, or the import will get wrong.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Notice {
    /// What kind it is, for a program: the same from one version to the next.
    pub code: &'static str,
    /// Whether the package cannot be used at all, or only is not all that the map says.
    pub error: bool,
    /// The IR's element or asset it is about, if it is one's.
    pub about: Option<String>,
    pub message: String,
}

impl Notice {
    fn warning(code: &'static str, message: String) -> Notice {
        Notice {
            code,
            error: false,
            about: None,
            message,
        }
    }

    fn error(code: &'static str, message: String) -> Notice {
        Notice {
            error: true,
            ..Notice::warning(code, message)
        }
    }

    fn about(self, id: impl ToString) -> Notice {
        Notice {
            about: Some(id.to_string()),
            ..self
        }
    }
}

/// [`notices`], for a person to read.
pub fn check(map: &ValidatedMap, config: &PackageConfig) -> Vec<String> {
    let said = notices(map, config).into_iter();
    said.map(|notice| notice.message).collect()
}

/// What a CARLA package cannot carry, and what it will get wrong quietly.
///
/// Every other exporter's `check` lists what its format drops. This one lists that
/// too, but most of it is about the *import*: CARLA's pipeline classifies by name, and
/// the ways that goes wrong are silent by construction. A map whose pavements come
/// back labelled as ground renders correctly, drives correctly, and is only wrong in
/// the one output anybody wanted semantic classes for.
pub fn notices(map: &ValidatedMap, config: &PackageConfig) -> Vec<Notice> {
    let mut notices = Vec::new();

    if let Some(token) = tags::is_safe_map_name(&config.map) {
        notices.push(Notice::warning(
            "map-name",
            format!(
                "the map is called `{}`, which holds `{token}`: every mesh in the FBX is \
             named after the map and CARLA classifies a mesh by looking for that word \
             in its name, so the whole map would be tagged as though it were one \
             thing. Rename the map",
                config.map
            ),
        ));
    }

    let drawn = scene(map, config);
    let dressed = dressing::notices(map, &drawn);
    let (mut meshes, town) = divided(drawn);
    if config.buildings == BuildingPlacement::InMap {
        meshes.extend(town);
    }
    if meshes.is_empty() {
        notices.push(Notice::error(
            "no-surface",
            "the map produced no surface at all: a CARLA package needs a mesh, and \
             an .xodr on its own imports as an empty level"
                .into(),
        ));
    }

    let mut rejected = 0;
    let mut mistagged: BTreeMap<(Role, Label), usize> = BTreeMap::new();
    for mesh in &meshes {
        if tags::is_rejected_by_import(&mesh.name).is_some() {
            rejected += 1;
        }
        let landed = tags::label_of(&mesh.name);
        if landed != mesh.role.intended_folder().label() {
            *mistagged.entry((mesh.role, landed)).or_default() += 1;
        }
    }
    if rejected > 0 {
        notices.push(Notice::warning(
            "dropped-by-import",
            format!(
                "{rejected} mesh names hold `light` or `sign`; CARLA's ValidateStaticMesh \
             drops any mesh whose name or material holds either word, before it is \
             placed, without logging it. Those meshes will not be in the map"
            ),
        ));
    }
    for ((role, landed), count) in mistagged {
        if role == Role::Building {
            continue; // Said properly, with its remedy, below.
        }
        notices.push(Notice::warning(
            "mistagged",
            format!(
                "{count} {} meshes will be tagged `{landed}` ({}) rather than `{}`",
                role.as_str(),
                landed.stencil(),
                role.intended_folder().label()
            ),
        ));
    }

    let buildings = map.buildings.len();
    if buildings > 0 {
        match config.buildings {
            _ if !map.scene.buildings => notices.push(Notice::warning(
                "buildings-omitted",
                format!(
                    "{buildings} buildings were not written, since the map is drawn without \
                     them: the package has roads and no town"
                ),
            )),
            BuildingPlacement::InMap => notices.push(Notice::warning(
                "buildings-in-map",
                format!(
                    "{buildings} buildings are in the map's FBX, so they will stand in the \
                 level — and CARLA will tag every one of them `Terrain` ({}) rather \
                 than `Buildings` ({}). Its MoveAssets commandlet knows six mesh names, \
                 none of them a building, and sorts everything else into Terrain. \
                 Export them as props to be tagged correctly and stood in the level \
                 by the package's script instead",
                    Label::Terrain.stencil(),
                    Label::Buildings.stencil()
                ),
            )),
            BuildingPlacement::Props => notices.push(Notice::warning(
                "buildings-as-props",
                format!(
                    "{buildings} buildings are props, tagged `Buildings` ({}) and stood in \
                 the level by the package's script rather than by CARLA's importer, \
                 which places what it finds in a map's four semantic folders and \
                 nothing else: until `{}.py` has run `roadgen.carla_furniture`, the \
                 town waits in the content browser",
                    Label::Buildings.stencil(),
                    config.package
                ),
            )),
        }
    }

    if !map.tin_surfaces.is_empty() {
        let nodes: usize = map.tin_surfaces.iter().map(|s| s.tin.nodes().len()).sum();
        notices.push(Notice::warning(
            "land-is-terrain",
            format!(
                "the land is the map's own terrain — {} TIN surfaces, {nodes} nodes, \
             their breaklines kept as edges — re-triangulated round the roads as this \
             exporter samples them, with at most a {:.0} m seam; it stops where the \
             terrain does, and it is tagged `Terrain` ({}) throughout",
                map.tin_surfaces.len(),
                map.scene.surface.verge_width.min(ground::STATED_VERGE),
                Label::Terrain.stencil()
            ),
        ));
    } else if map.scene.surface.ground_extent > 0.0 {
        notices.push(Notice::warning(
            "land-extended",
            format!(
                "the land past the {:.0} m verge is at the roads' own heights, out to \
             {:.0} m beyond the network: flat where the roads are flat and sloping \
             between roads at different heights, because a road network says nothing \
             more about the land it runs through. Hills are CARLA's editor's to add",
                map.scene.surface.verge_width, map.scene.surface.ground_extent
            ),
        ));
    } else if map.scene.surface.verge_width > 0.0 {
        notices.push(Notice::warning(
            "land-is-verge",
            format!(
                "the land is a {:.0} m verge either side of each road and nothing \
             further: a road network says nothing about the shape of the land it runs \
             through, so there is no landscape here to invent one from. CARLA's \
             editor is where a map gets terrain",
                map.scene.surface.verge_width
            ),
        ));
    } else {
        notices.push(Notice::warning(
            "no-land",
            "there is no ground at all past the roads: the verge and the ground are \
             both switched off, so the land stops at the network's outermost edges \
             and a vehicle that leaves a road there drives off the map"
                .into(),
        ));
    }

    let resurfaced = map
        .roads
        .iter()
        .filter(|road| {
            road.pavement
                .spans()
                .iter()
                .any(|&(_, pavement)| materials::road(Some(pavement)) != materials::ASPHALT)
        })
        .count();
    if resurfaced > 0 && config.use_carla_materials {
        notices.push(Notice::warning(
            "road-surfaces-repainted",
            format!(
                "{resurfaced} roads are surfaced in something other than asphalt — gravel, \
             concrete, dirt — and drawn so here, but CARLA's own materials are on and \
             will repaint every road surface as its asphalt; turn them off to keep \
             what the map says"
            ),
        ));
    }
    let berms = map
        .objects
        .iter()
        .filter(|object| {
            matches!(
                object.kind,
                MapObjectKind::Barrier {
                    structure: None,
                    ..
                }
            )
        })
        .count();
    if berms > 0 {
        notices.push(Notice::warning(
            "barriers-as-terrain",
            format!(
                "{berms} barriers are ridges in the map's FBX, tagged `Terrain` ({}): CARLA \
             has no class for a berm",
                Label::Terrain.stencil()
            ),
        ));
    }

    let connectors = map.roads.iter().filter(|road| road.is_connector()).count();
    if connectors > 0 {
        notices.push(Notice::warning(
            "junctions-overlap",
            format!(
                "{connectors} junction connectors each carry their own surface, so the \
             carriageway inside a junction is written once per movement through it. \
             The overlap is coplanar and will z-fight; CARLA's own maps have a single \
             junction surface, which a road network has no way to describe"
            ),
        ));
    }

    let lights = map
        .objects
        .iter()
        .filter(|object| object.kind.is_traffic_light())
        .count();
    let signs = map
        .objects
        .iter()
        .filter(|object| matches!(object.kind, MapObjectKind::TrafficSign { .. }))
        .count();
    match map.scene.furniture {
        false if lights + signs > 0 => notices.push(Notice::warning(
            "furniture-is-carlas",
            format!(
                "{lights} traffic lights and {signs} signs are in the .xodr and not in the \
             FBX, so CARLA spawns its own: a BP_TLOpenDrive at every light's signal \
             and a blueprint at every stop, yield and speed-limit sign's, each standing \
             where the signal is — over the middle of the lane, for a signal written \
             where the IR put it. Draw the map with its furniture to put poles on the pavement \
             instead"
            ),
        )),
        true if lights + signs > 0 => {
            let built = furniture::build(map, &config.map);
            if built.lights.len() + built.signs.len() < lights + signs {
                notices.push(Notice::warning(
                    "furniture-unplaced",
                    format!(
                        "{} of the {} lights and signs could not be placed — each governs \
                     no lane of a road with a carriageway to stand beside — and stay \
                     as signals CARLA spawns its own furniture for",
                        lights + signs - built.lights.len() - built.signs.len(),
                        lights + signs
                    ),
                ));
            }
            if !built.is_empty() {
                notices.push(Notice::warning(
                    "furniture-by-script",
                    format!(
                        "{} lights and {} signs are props, placed by the package's script \
                     rather than by CARLA's importer: until `{}.py` has run \
                     `roadgen.carla_furniture`, the level has their signals and none \
                     of their meshes",
                        built.lights.len(),
                        built.signs.len(),
                        config.package
                    ),
                ));
            }
            let groups = roadgen_opendrive::signal_groups(map);
            let loose = groups
                .iter()
                .filter(|group| group.junction.is_none())
                .map(|group| group.lights.len())
                .sum::<usize>();
            if loose > 0 {
                notices.push(Notice::warning(
                    "lights-of-no-junction",
                    format!(
                        "{loose} lights govern lanes that lead into no junction, so their \
                     controllers belong to none: CARLA runs each on its own and logs an \
                     error for the timing in map_logic.json it cannot apply"
                    ),
                ));
            }
            let unknown = built
                .signs
                .iter()
                .filter(|placed| placed.kind == SignKind::Other)
                .count();
            if unknown > 0 {
                notices.push(Notice::warning(
                    "signs-unknown",
                    format!(
                        "{unknown} signs have codes CARLA has no meaning for and are written \
                     with them verbatim: they stand, segment as signs, and govern \
                     nothing. CARLA knows stop, yield and a speed limit — `stop`, \
                     `de205`, `de274-50`, `speed_limit_50`"
                    ),
                ));
            }
            let doubled = built
                .signs
                .iter()
                .filter(|placed| placed.kind.doubled_by_carla())
                .count();
            if doubled > 0 {
                notices.push(Notice::warning(
                    "signs-doubled",
                    format!(
                        "{doubled} 110 km/h signs will get CARLA's own plate spawned beside \
                     them: it has a model for that limit and no sign state to match a \
                     placed one against"
                    ),
                ));
            }
            let long = built
                .lights
                .iter()
                .filter(|placed| placed.arm_length > 12.0)
                .count();
            if long > 0 {
                notices.push(Notice::warning(
                    "arms-long",
                    format!(
                        "{long} lights have mast arms longer than 12 m, because the lane they \
                     govern is that far from the nearest pavement; a real one would be \
                     hung from a gantry or a second pole"
                    ),
                ));
            }
        }
        _ => {}
    }

    let read = scene::models(map, config).and_then(|models| {
        let others = props::others(&models, config)?;
        Ok((models, others))
    });
    match read {
        Err(error) => notices.push(Notice::error(
            "assets-unreadable",
            format!("the package cannot be written: {error}"),
        )),
        Ok((models, others)) if !models.is_empty() => {
            notices.push(Notice::warning(
                "assets-by-script",
                format!(
                    "{} models are props, placed by the package's script rather than by \
                 CARLA's importer, like the lights and signs",
                    models.len()
                ),
            ));
            for entry in &models {
                let held = &others[&entry.asset.id];
                let mut left = held.left.clone();
                let every = std::iter::once(&entry.model).chain(&held.levels);
                let webp = |model: &std::sync::Arc<assets::Model>| {
                    (model.images.iter()).any(|image| image.mime() == "image/webp")
                };
                if every.clone().any(webp) {
                    let said = "it has WebP pictures, which Unreal does not import".to_owned();
                    left.push(("picture-format", said));
                }
                if entry.asset.elements.len() > 1 && !entry.asset.parts.is_empty() {
                    left.push((
                        "parts-in-one-actor",
                        "it is one actor of all its elements: CARLA tells no part of an \
                         actor from another"
                            .to_owned(),
                    ));
                }
                for (code, why) in left {
                    let said = format!("{}: {why}", entry.asset.id);
                    notices.push(Notice::warning(code, said).about(&entry.asset.id));
                }
                for site in &entry.contact.sites {
                    let wrong = match site.outcome {
                        Outcome::Met => continue,
                        Outcome::Unmet => "it is not, as far off as it is",
                        Outcome::NoTarget => "the map has no such thing",
                        Outcome::NoSurface => "there is none there",
                    };
                    notices.push(
                        Notice::warning(
                            "join-unmet",
                            format!(
                                "{} is to be joined to {} and {wrong}",
                                entry.asset.id,
                                site.target.as_str()
                            ),
                        )
                        .about(&entry.asset.id),
                    );
                }
            }
            let mut furniture = furniture::build(map, &config.map);
            assets::dress(
                &mut furniture,
                &models,
                &others,
                &mut assets::Palette::default(),
            );
            for light in furniture
                .lights
                .iter()
                .filter(|light| light.lamps.is_none())
            {
                notices.push(
                    Notice::warning(
                        "light-without-lamps",
                        format!(
                        "the model of {} has no lamps CARLA can switch, so CARLA stands a light \
                     of its own at the signal beside it: give the model a mesh for each \
                     lamp with a material whose name holds `lamp` and `red`, `amber` or \
                     `green`",
                        light.object
                    ),
                    )
                    .about(&light.object),
                );
            }
        }
        Ok(_) => {}
    }

    if materials::manifest(&[materials::ASPHALT])
        .iter()
        .any(|entry| entry.map == "Rough")
    {
        notices.push(Notice::warning(
            "roughness-unwired",
            "roughness maps are fetched into the package but not wired into the FBX: \
             the format's material model is Phong, which has a shininess exponent and \
             no roughness map. They are there for a material rebuilt in the editor"
                .into(),
        ));
    }

    notices.extend(dressed);
    notices.extend(sky::notices(map, config));
    notices
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_package_is_named_after_the_map_it_holds() {
        let config = PackageConfig::new("High Street");
        assert_eq!(config.map, "High_Street");
        assert_eq!(config.package, "High_StreetPackage");
    }

    #[test]
    fn a_map_name_that_would_ruin_the_tagging_is_reported_rather_than_rewritten() {
        // Rewriting it would change the name of the level, which is the name a script
        // loads the map by. Saying so is the caller's decision to make.
        let config = PackageConfig::new("Terrain Town");
        assert_eq!(config.map, "Terrain_Town");
        assert!(tags::is_safe_map_name(&config.map).is_some());
    }

    #[test]
    fn a_path_in_the_descriptor_is_relative_to_it() {
        // An absolute path would be this machine's, and a package is a thing that
        // gets copied into someone else's `Import` folder.
        assert_eq!(relative("Town01", "Town01.fbx"), "./Town01/Town01.fbx");
    }
}
