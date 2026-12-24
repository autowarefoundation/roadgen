//! What somebody modelling an element has to know before they start.
//!
//! A model made without a brief comes out the wrong size, facing the wrong way, with
//! its origin wherever the modelling tool left it. [`brief`] says what the generator
//! would have made of the element — where it stands, which way it faces, how large it
//! is — in the frame an asset is to be modelled in, so that a model built to it and
//! placed at [`Brief::position`] and [`Brief::heading`] stands exactly where the
//! generated one did.

use roadgen_core::asset::Placement;
use roadgen_core::geometry::plan::PlanPoint;
use roadgen_core::geometry::Point3;
use roadgen_core::map::Map;
use roadgen_core::semantics::{MapObjectKind, SemanticClass};
use roadgen_core::trace::IrRef;

use crate::mesh::Mesh;
use crate::{barriers, facades, furniture, structures, surfaces, PackageConfig};

/// An element as a modelling job.
#[derive(Debug, Clone, PartialEq)]
pub struct Brief {
    pub class: SemanticClass,
    /// What the element is in the IR's own words: a sign's code, a building's kind.
    pub kind: String,
    /// The foot of it: where the model's origin goes.
    pub position: Point3,
    /// Which way the model's `+x` is to point, radians anticlockwise from east: the
    /// way a sign faces, the street a building fronts.
    pub heading: f64,
    /// The corners of the box round the generated shape, in the model's own frame.
    pub low: [f64; 3],
    pub high: [f64; 3],
    /// A building's outline on the ground, anticlockwise, in the model's own frame.
    /// Empty for everything else.
    pub outline: Vec<PlanPoint>,
    /// The generated shape itself, on the map.
    pub meshes: Vec<Mesh>,
}

/// The brief for `element`, or `None` for one that is not a thing to model: a road,
/// the land, something the generator cannot place. With `component`, for that part of it
/// alone, in the frame of the whole.
pub fn brief(
    map: &Map,
    element: &IrRef,
    component: Option<&str>,
    config: &PackageConfig,
) -> Option<Brief> {
    // As generated, whatever stands there already.
    let mut map = map.clone();
    map.assets.clear();
    let map = &map;
    let mut ordinals = surfaces::Ordinals::default();
    let id = element.as_str()?;
    let (class, kind, position, heading, mut meshes) = match element {
        IrRef::Object(object) => {
            let entry = map.objects.get(object)?;
            match &entry.kind {
                MapObjectKind::Barrier { kind, .. } => {
                    let meshes: Vec<Mesh> = barriers::berms(map, &config.map, &mut ordinals)
                        .into_iter()
                        .filter(|mesh| mesh.elements.iter().any(|held| held == id))
                        .collect();
                    let foot = foot_of(&meshes)?;
                    (SemanticClass::Wall, kind.clone(), foot, 0.0, meshes)
                }
                kind => {
                    let settings = config.furniture.unwrap_or_default();
                    let built = furniture::build(map, &config.map, &config.surfaces, &settings);
                    let placed = built.iter().find(|placed| placed.object == *object)?;
                    let meshes = std::iter::once(&placed.mesh)
                        .chain(placed.lamps.as_ref())
                        .map(|mesh| mesh.placed(placed.position, placed.heading))
                        .collect();
                    let (class, kind) = match kind {
                        MapObjectKind::TrafficSign { code } => {
                            (SemanticClass::TrafficSign, code.clone())
                        }
                        _ => (SemanticClass::TrafficLight, "traffic_light".into()),
                    };
                    (class, kind, placed.position, placed.heading, meshes)
                }
            }
        }
        IrRef::Building(building) => {
            let entry = map.building(building)?;
            let parts = map.parts_of(building);
            let ground = parts
                .iter()
                .min_by(|a, b| a.solid.base_height().total_cmp(&b.solid.base_height()))?;
            let base = ground.solid.footprint.points();
            let wall = facades::street_wall(map, entry, ground).unwrap_or(0);
            let (a, b) = (base[wall], base[(wall + 1) % base.len()]);
            // Out through the wall, which an anticlockwise outline has on its right.
            let heading = (-(b.x - a.x)).atan2(b.y - a.y);
            let centre = ground.solid.footprint.centroid();
            let position = Point3::new(centre.x, centre.y, ground.solid.base_height());
            let meshes = surfaces::buildings(map, &config.map, &mut ordinals)
                .into_iter()
                .filter(|mesh| mesh.elements.iter().any(|held| held == id))
                .collect();
            let kind = entry.kind.clone();
            (SemanticClass::Building, kind, position, heading, meshes)
        }
        IrRef::Structure(structure) => {
            let entry = map.structures.get(structure)?;
            let meshes: Vec<Mesh> = structures::meshes(map, None, &config.map, &mut ordinals)
                .into_iter()
                .filter(|mesh| mesh.elements.iter().any(|held| held == id))
                .collect();
            let foot = foot_of(&meshes)?;
            let kind = entry.kind.as_str().to_owned();
            (SemanticClass::Structure, kind, foot, 0.0, meshes)
        }
        _ => return None,
    };
    if let Some(part) = component {
        for mesh in &mut meshes {
            mesh.retain(|mesh, index| mesh.parts[index] == part);
        }
        meshes.retain(|mesh| !mesh.is_empty());
    }
    let local = |point: Point3| {
        let away = point - position;
        let turned = Placement::upright(Point3::ORIGIN, -heading).apply(Point3::ORIGIN + away);
        [turned.x, turned.y, turned.z]
    };
    let (mut low, mut high) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for point in meshes.iter().flat_map(|mesh| &mesh.positions) {
        for (axis, value) in local(*point).into_iter().enumerate() {
            low[axis] = low[axis].min(value);
            high[axis] = high[axis].max(value);
        }
    }
    if !low[0].is_finite() {
        return None;
    }
    let outline = match element {
        IrRef::Building(building) => map
            .parts_of(building)
            .iter()
            .min_by(|a, b| a.solid.base_height().total_cmp(&b.solid.base_height()))?
            .solid
            .footprint
            .points()
            .iter()
            .map(|&point| {
                let [x, y, _] = local(point);
                [x, y]
            })
            .collect(),
        _ => Vec::new(),
    };
    Some(Brief {
        class,
        kind,
        position,
        heading,
        low,
        high,
        outline,
        meshes,
    })
}

/// The middle of the box round `meshes`, at its lowest.
fn foot_of(meshes: &[Mesh]) -> Option<Point3> {
    let (mut low, mut high) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for point in meshes.iter().flat_map(|mesh| &mesh.positions) {
        for (axis, value) in point.as_array().into_iter().enumerate() {
            low[axis] = low[axis].min(value);
            high[axis] = high[axis].max(value);
        }
    }
    let middle = |axis: usize| (low[axis] + high[axis]) / 2.0;
    low[0]
        .is_finite()
        .then(|| Point3::new(middle(0), middle(1), low[2]))
}
