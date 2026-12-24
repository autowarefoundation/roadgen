//! Everything the map puts in a 3D scene, in one list and one frame.
//!
//! [`crate::write`] spreads a map over several files, because that is how CARLA takes
//! one: the surface in the map's FBX, the lights and signs as props drawn round their
//! own feet, the town in either place. A renderer or an evaluation wants none of that
//! — it wants the same triangles, standing where they stand. [`scene`] is those: the
//! very meshes the package is built of, in the IR's metres, right-handed, `x` east,
//! `y` north and `z` up, each with what it is and which elements of the IR it draws.
//!
//! Nothing here generates geometry. A road drawn a second time for a renderer would be
//! a second opinion about where the road is.

use std::sync::Arc;

use roadgen_core::asset::Asset;
use roadgen_core::semantics::{MapObjectKind, SemanticClass};
use roadgen_core::ValidatedMap;

use crate::assets::{self, Model};
use crate::error::ExportError;

use crate::mesh::Mesh;
use crate::tags::Role;
use crate::{furniture, surfaces, PackageConfig};

/// One mesh of the scene, in the IR's frame.
#[derive(Debug, Clone, PartialEq)]
pub struct SceneMesh {
    pub mesh: Mesh,
    pub class: SemanticClass,
}

/// One asset of the scene: the model somebody put on the map, standing where it was
/// put.
#[derive(Debug, Clone, PartialEq)]
pub struct SceneAsset {
    pub asset: Asset,
    /// The model's triangles in the IR's frame, its materials indices into
    /// `model.materials`.
    pub mesh: Mesh,
    /// The model as its file has it.
    pub model: Arc<Model>,
}

/// Every asset on the map, read and stood where it is placed. An asset whose file
/// cannot be read is an error and not a gap: it may be all that draws its elements.
pub fn models(map: &ValidatedMap, config: &PackageConfig) -> Result<Vec<SceneAsset>, ExportError> {
    let mut out: Vec<SceneAsset> = Vec::new();
    for asset in map.assets.iter() {
        let model = Arc::new(assets::load(asset, &config.assets)?);
        let mut mesh = model.mesh.clone();
        for point in &mut mesh.positions {
            *point = asset.placement.apply(*point);
        }
        out.push(SceneAsset {
            asset: asset.clone(),
            mesh,
            model,
        });
    }
    Ok(out)
}

/// Every mesh of the map's scene: the roads and the land first, then the town, then
/// the lights and signs where they stand, each in the order the package has them.
///
/// The town is here wherever `config` would have the package put it, unless it is
/// omitted, and the furniture unless there is none. What an asset replaces is not
/// here: [`models`] has what is drawn instead.
pub fn scene(map: &ValidatedMap, config: &PackageConfig) -> Vec<SceneMesh> {
    let mut meshes = surfaces::build(map, &config.map, &config.surfaces);
    if config.buildings != crate::BuildingPlacement::Omitted {
        let mut ordinals = surfaces::Ordinals::default();
        meshes.extend(surfaces::buildings(map, &config.map, &mut ordinals));
    }
    if let Some(settings) = &config.furniture {
        let furniture = furniture::build(map, &config.map, &config.surfaces, settings);
        let replaced = map.replaced();
        for placed in furniture.iter() {
            if replaced.contains(placed.object.as_str()) {
                continue;
            }
            for mesh in std::iter::once(&placed.mesh).chain(placed.lamps.as_ref()) {
                meshes.push(mesh.placed(placed.position, placed.heading));
            }
        }
    }
    meshes
        .into_iter()
        .map(|mesh| SceneMesh {
            class: class_of(map, &mesh),
            mesh,
        })
        .collect()
}

/// What a mesh is. Its role, but for a wall or a rail, which CARLA has no role for
/// and the IR names.
fn class_of(map: &ValidatedMap, mesh: &Mesh) -> SemanticClass {
    match mesh.role {
        Role::Road => SemanticClass::Road,
        Role::Marking => SemanticClass::RoadMarking,
        Role::Sidewalk => SemanticClass::Sidewalk,
        Role::Curb => SemanticClass::Curb,
        Role::Gutter => SemanticClass::Gutter,
        Role::Terrain => SemanticClass::Terrain,
        Role::Water => SemanticClass::Water,
        Role::Building => SemanticClass::Building,
        Role::TrafficLight => SemanticClass::TrafficLight,
        Role::TrafficSign => SemanticClass::TrafficSign,
        Role::Structure => {
            let barrier = mesh.elements.first().and_then(|id| {
                map.objects
                    .iter()
                    .find(|object| object.id.as_str() == id)
                    .and_then(|object| match &object.kind {
                        MapObjectKind::Barrier { kind, .. } => Some(kind.as_str()),
                        _ => None,
                    })
            });
            match barrier {
                Some("wall" | "jersey" | "concrete") => SemanticClass::Wall,
                Some(_) => SemanticClass::GuardRail,
                None => SemanticClass::Structure,
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tags::label_of;
    use roadgen_core::prelude::*;
    use roadgen_core::LaneRef;

    fn map() -> ValidatedMap {
        let lane = |direction| LaneSpec::new(PositiveWidth::new(3.5).unwrap(), direction);
        let mut builder = MapBuilder::default();
        let road = builder
            .add_road(
                RoadSpec::line(
                    Point3::new(0.0, 0.0, 5.0),
                    Point3::new(80.0, 0.0, 5.0),
                    vec![lane(Direction::Forward), lane(Direction::Backward)],
                )
                .unwrap()
                .with_name("a"),
            )
            .unwrap();
        builder.add_crosswalk(&road, 0.5, 4.0).unwrap();
        builder
            .add_stop_line(&LaneRef::new(road.clone(), 0), LaneEnd::End)
            .unwrap();
        builder
            .add_traffic_sign(&LaneRef::new(road.clone(), 0), LaneEnd::End, "stop", 2.5)
            .unwrap();
        builder.finish().unwrap().validate().unwrap()
    }

    #[test]
    fn every_triangle_of_a_road_says_which_element_it_is() {
        let map = map();
        for entry in scene(&map, &PackageConfig::new("t")) {
            let mesh = &entry.mesh;
            assert_eq!(mesh.owners.len(), mesh.triangles.len(), "{}", mesh.name);
            if entry.class == SemanticClass::Terrain {
                // No element states the land round these roads.
                assert!(mesh.elements.is_empty());
                continue;
            }
            assert!(mesh.owners.iter().all(Option::is_some), "{}", mesh.name);
            for element in &mesh.elements {
                let known = map.lanes.iter().any(|lane| lane.id.as_str() == element)
                    || map.roads.iter().any(|road| road.id.as_str() == element)
                    || map.objects.iter().any(|o| o.id.as_str() == element);
                assert!(known, "{} names {element}", mesh.name);
            }
        }
    }

    #[test]
    fn each_painted_line_is_the_lanes_whose_boundary_it_is() {
        let map = map();
        let meshes = scene(&map, &PackageConfig::new("t"));
        let lines = meshes
            .iter()
            .find(|entry| entry.class == SemanticClass::RoadMarking)
            .unwrap();
        // Both lanes own some of the one mesh, and the road is named beside them.
        for lane in map.lanes.iter() {
            let index = lines
                .mesh
                .elements
                .iter()
                .position(|e| e == lane.id.as_str());
            assert!(
                lines.mesh.owners.contains(&index),
                "{} owns nothing",
                lane.id
            );
        }
        assert!(lines.mesh.elements.contains(&"road/a".to_owned()));
    }

    #[test]
    fn a_sign_stands_where_the_package_places_it() {
        let map = map();
        let config = PackageConfig::new("t");
        let placed =
            furniture::build(&map, "t", &config.surfaces, &config.furniture.unwrap()).signs;
        let meshes = scene(&map, &config);
        let sign = meshes
            .iter()
            .find(|entry| entry.class == SemanticClass::TrafficSign)
            .unwrap();
        let foot = placed[0].position;
        let near = sign
            .mesh
            .positions
            .iter()
            .map(|p| p.distance_to(foot))
            .fold(f64::INFINITY, f64::min);
        assert!(near < 0.1, "the post is {near} m from its foot");
    }

    #[test]
    fn a_class_is_numbered_as_carla_numbers_it() {
        // Wherever CARLA's import can reach the class at all, the two agree.
        for entry in scene(&map(), &PackageConfig::new("t")) {
            if matches!(entry.class, SemanticClass::TrafficSign) {
                continue;
            }
            assert_eq!(entry.class.id(), label_of(&entry.mesh.name).stencil());
        }
    }
}
