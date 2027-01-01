//! Buildings and the land.

use std::collections::{HashMap, HashSet};

use roadgen_core::buildings::{
    ridge_direction, Building, BuildingPart, Footprint, Roof, RoofShape, Solid,
};
use roadgen_core::geometry::plan::{bounds, grown, overlap};
use roadgen_core::geometry::Point3;
use roadgen_core::id::{BuildingId, BuildingPartId, TinSurfaceId};
use roadgen_core::map::Map;
use roadgen_core::structure::RoadSpan;
use roadgen_core::terrain::{Patch, Tin, TinLocator, TinSurface};
use roadgen_core::trace::{Relation, Trace};
use spade::{DelaunayTriangulation, Point2, Triangulation};

use crate::frame::Frame;
use crate::gml::{self, Face, Polygon, Position, Side};
use crate::models::Models;
use crate::network::Circle;
use crate::{ImportError, Notes};

/// The land out of the terrain's triangles, each corner a node once.
pub fn land(
    triangles: &[[Position; 3]],
    frame: &Frame,
    notes: &mut Notes,
) -> Result<Option<Tin>, ImportError> {
    let mut nodes: Vec<Point3> = Vec::new();
    let mut places: HashMap<[i64; 2], u32> = HashMap::new();
    let mut corners: Vec<[u32; 3]> = Vec::new();
    let mut seen: HashSet<[u32; 3]> = HashSet::new();
    for triangle in triangles {
        let mut corner = [0; 3];
        for (at, &position) in triangle.iter().enumerate() {
            // Positions are written to eight decimals of a degree, a millimetre, and
            // tiles that meet do not round alike.
            let key = [position[0], position[1]].map(|degrees| (degrees * 2e7).round() as i64);
            corner[at] = match places.get(&key) {
                Some(&held) => held,
                None => {
                    let next = nodes.len() as u32;
                    nodes.push(frame.place(position)?);
                    places.insert(key, next);
                    next
                }
            };
        }
        let [a, b, c] = corner.map(|at| nodes[at as usize]);
        let area = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
        let mut sorted = corner;
        sorted.sort_unstable();
        if area.abs() > 1e-4 && seen.insert(sorted) {
            corners.push(corner);
        }
    }
    if corners.is_empty() {
        return Ok(None);
    }
    let bounds = bounds(&nodes.iter().map(|at| [at.x, at.y]).collect::<Vec<_>>());
    let patch = Patch::new(bounds, nodes, corners).map_err(ImportError::invalid)?;
    if patch.flaws() == (0, 0) {
        return Tin::new(patch.nodes().to_vec(), patch.triangles().to_vec())
            .map(Some)
            .map_err(ImportError::invalid);
    }
    notes.note("the terrain's triangles overlap one another; its points are triangulated afresh");
    triangulated(patch.nodes().iter().copied(), |_| true).map(Some)
}

/// The land through some points, with the triangles of it that `keep` has.
pub fn triangulated(
    points: impl IntoIterator<Item = Point3>,
    keep: impl Fn([Point3; 3]) -> bool,
) -> Result<Tin, ImportError> {
    let mut mesh: DelaunayTriangulation<Point2<f64>> = DelaunayTriangulation::new();
    let mut nodes: Vec<Point3> = Vec::new();
    for point in points {
        let handle = (mesh.insert(Point2::new(point.x, point.y))).map_err(ImportError::invalid)?;
        // One in the place of another is that other.
        if handle.index() == nodes.len() {
            nodes.push(point);
        }
    }
    let triangles = mesh
        .inner_faces()
        .map(|face| face.vertices().map(|vertex| vertex.fix().index() as u32))
        .filter(|triangle| {
            let corners = triangle.map(|at| nodes[at as usize]);
            let [a, b, c] = corners;
            ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)).abs() > 1e-4 && keep(corners)
        })
        .collect();
    Tin::new(nodes, triangles).map_err(ImportError::invalid)
}

/// The part of the land with the roads some spans are on, `about` metres round them: all
/// a structure on those has to be checked against. `None` if there is none.
pub fn land_about<'a>(
    tin: &Tin,
    map: &Map,
    spans: impl IntoIterator<Item = &'a RoadSpan>,
    about: f64,
) -> Option<Tin> {
    let near: Vec<[f64; 4]> = (spans.into_iter())
        .filter_map(|span| map.road(&span.road))
        .filter_map(|road| road.reference_line.to_polyline(map.metadata.sampling).ok())
        .map(|line| {
            let plan: Vec<[f64; 2]> = line.points().iter().map(|at| [at.x, at.y]).collect();
            grown(bounds(&plan), about)
        })
        .collect();
    let nodes = tin.nodes();
    let mut places: HashMap<u32, u32> = HashMap::new();
    let mut kept: Vec<Point3> = Vec::new();
    let mut triangles: Vec<[u32; 3]> = Vec::new();
    for triangle in tin.triangles() {
        let own = bounds(&triangle.map(|at| [nodes[at as usize].x, nodes[at as usize].y]));
        if near.iter().any(|near| overlap(*near, own)) {
            triangles.push(triangle.map(|at| {
                *places.entry(at).or_insert_with(|| {
                    kept.push(nodes[at as usize]);
                    kept.len() as u32 - 1
                })
            }));
        }
    }
    Tin::new(kept, triangles).ok()
}

pub fn put_land(map: &mut Map, tin: Tin, files: &str, trace: &mut Trace) {
    let id = TinSurfaceId::new("plateau");
    trace.link(id.clone(), format!("relief:{files}"), Relation::Merged);
    let surface = TinSurface {
        id: id.clone(),
        site: None,
        breaklines: Vec::new(),
        tin,
    };
    // The map is freshly generated and has no land.
    let _ = map.tin_surfaces.insert(id, surface);
}

/// What a building is, by `Building_usage.xml`, in the words OpenStreetMap has for it.
fn kind(usage: Option<&str>) -> &'static str {
    match usage {
        Some("401") => "office",
        Some("402") => "retail",
        Some("403") => "hotel",
        Some("404") => "commercial",
        Some("411" | "413" | "415") => "house",
        Some("412" | "414") => "apartments",
        Some("421") => "government",
        Some("422") => "public",
        Some("431") => "warehouse",
        Some("441") => "industrial",
        Some("451") => "farm_auxiliary",
        Some("452") => "service",
        _ => "building",
    }
}

/// The largest outline among polygons that lie level, and at the lowest height any do.
fn ground(polygons: &[Vec<Point3>]) -> Option<Footprint> {
    let lowest = polygons
        .iter()
        .flatten()
        .map(|point| point.z)
        .fold(f64::INFINITY, f64::min);
    polygons
        .iter()
        .filter(|ring| ring.iter().all(|point| point.z < lowest + 0.05))
        .filter_map(|ring| Footprint::new(ring.iter().copied()).ok())
        .max_by(|a, b| a.area().total_cmp(&b.area()))
}

/// A roof as the IR can say it, from the faces of one: its shape, and the height of
/// its eaves. `None` for one that is flat, or that is no one of the shapes the IR has.
///
/// The faces are gathered by the way they slope. One way is a lean-to, two opposite ways
/// a gable, and four a hip, or a pyramid where they come to a point.
fn roof(faces: &[&Face], frame: &Frame) -> Result<Option<(Roof, f64)>, ImportError> {
    let mut whole = 0.0;
    let mut sloping = 0.0;
    // Area, the way down in plan, and the lowest and highest corner.
    let mut ways: Vec<(f64, [f64; 2])> = Vec::new();
    let (mut eaves, mut ridge) = (f64::INFINITY, f64::NEG_INFINITY);
    let mut top: Vec<Point3> = Vec::new();
    for face in faces {
        let ring: Vec<Point3> = face
            .polygon
            .exterior
            .iter()
            .map(|&at| frame.place(at))
            .collect::<Result<_, _>>()?;
        let [x, y, z] = crate::models::normal(&ring);
        let area = z.abs();
        whole += area;
        let level = x.hypot(y);
        // Flatter than one in ten is a roof to stand on.
        if level < 0.1 * area || area < 0.5 {
            continue;
        }
        sloping += area;
        let sign = z.signum();
        let way = [x * sign / level, y * sign / level];
        match ways
            .iter_mut()
            .find(|(_, held)| held[0] * way[0] + held[1] * way[1] > 0.9)
        {
            Some((sum, _)) => *sum += area,
            None => ways.push((area, way)),
        }
        for &point in &ring {
            eaves = eaves.min(point.z);
            if point.z > ridge + 0.05 {
                top.clear();
            }
            ridge = ridge.max(point.z);
            if point.z > ridge - 0.05 {
                top.push(point);
            }
        }
    }
    if sloping < 0.7 * whole || ridge - eaves < 0.3 {
        return Ok(None);
    }
    ways.retain(|(area, _)| *area > 0.05 * sloping);
    ways.sort_by(|a, b| b.0.total_cmp(&a.0));
    let opposite = |a: [f64; 2], b: [f64; 2]| a[0] * b[0] + a[1] * b[1] < -0.9;
    let along =
        |way: [f64; 2]| ridge_direction((way[1]).atan2(way[0]) + std::f64::consts::FRAC_PI_2);
    let (shape, direction) = match ways[..] {
        // A lean-to is said by the way it rises.
        [(_, way)] => (RoofShape::Skillion, (-way[1]).atan2(-way[0])),
        [(_, a), (_, b)] if opposite(a, b) => (RoofShape::Gabled, along(a)),
        [_, _, _, _] => {
            let long = top.iter().fold(0.0_f64, |long, point| {
                long.max(point.horizontal_distance_to(top[0]))
            });
            if long < 0.5 {
                (RoofShape::Pyramidal, 0.0)
            } else {
                // The ridge runs across the slopes that are the larger.
                (RoofShape::Hipped, along(ways[0].1))
            }
        }
        _ => return Ok(None),
    };
    Ok(Some((Roof::new(shape, ridge - eaves, direction), eaves)))
}

/// Puts the buildings on the map: each volume a prism over its outline with the roof
/// its faces make, and with `models` its faces as they are, for whoever draws it.
#[allow(clippy::too_many_arguments)]
pub fn put_buildings(
    map: &mut Map,
    buildings: &[gml::Building],
    frame: &Frame,
    circle: Option<Circle>,
    land: Option<&TinLocator<'_>>,
    mut models: Option<Models<'_>>,
    notes: &mut Notes,
    trace: &mut Trace,
) -> Result<(), ImportError> {
    let place = |polygons: &[Polygon]| -> Result<Vec<Vec<Point3>>, ImportError> {
        polygons
            .iter()
            .map(|it| it.exterior.iter().map(|&at| frame.place(at)).collect())
            .collect()
    };
    let (mut formless, mut courts, mut detailed) = (0, 0, 0);
    let mut roofs: std::collections::BTreeMap<&str, usize> = Default::default();
    for building in buildings {
        let id = BuildingId::new(&building.id);
        if building.id.is_empty() || map.buildings.contains(&id) {
            continue;
        }
        let mut parts = Vec::new();
        let mut outside = false;
        for volume in &building.volumes {
            let solid = place(&volume.solid)?;
            let outline = place(&volume.outline)?;
            let Some(mut footprint) = ground(&solid).or_else(|| ground(&outline)) else {
                continue;
            };
            let middle = footprint.centroid();
            if circle.is_some_and(|circle| !circle.holds([middle.x, middle.y])) {
                outside = true;
                break;
            }
            let height = if solid.is_empty() {
                // An outline alone may be the roof's, so it stands on the land.
                if let Some(z) = land.and_then(|land| land.height_at(middle.x, middle.y)) {
                    footprint = footprint.raised(z - footprint.lowest());
                }
                building.height
            } else {
                let top = solid
                    .iter()
                    .flatten()
                    .map(|point| point.z)
                    .fold(f64::NEG_INFINITY, f64::max);
                Some(top - footprint.lowest())
            };
            let Some(height) = height.filter(|height| *height > 0.1) else {
                continue;
            };
            courts += usize::from(
                volume
                    .outline
                    .iter()
                    .chain(&volume.solid)
                    .any(|it| !it.interiors.is_empty()),
            );
            let mut solid = Solid::prism(footprint, height);
            let faces: Vec<&Face> = volume
                .faces
                .iter()
                .filter(|face| face.side == Side::Roof)
                .collect();
            detailed += usize::from(!faces.is_empty());
            if let Some((roof, eaves)) = roof(&faces, frame)? {
                let walls = eaves - solid.footprint.highest();
                if walls > 0.5 {
                    *roofs.entry(roof.shape.as_str()).or_default() += 1;
                    solid.wall_height = walls;
                    solid = solid.with_roof(roof);
                }
            }
            parts.push(solid);
        }
        if outside {
            continue;
        }
        if parts.is_empty() {
            formless += 1;
            continue;
        }
        let mut listed = Vec::new();
        let foot = parts[0].footprint.centroid();
        for (index, solid) in parts.into_iter().enumerate() {
            let part = BuildingPartId::new(format!("{}/{index}", building.id));
            let levels = match building.storeys {
                Some(storeys) if index == 0 => storeys,
                _ => ((solid.height() / 3.2).round() as u32).max(1),
            };
            let entry = BuildingPart {
                id: part.clone(),
                building: id.clone(),
                solid,
                kind: None,
                levels,
            };
            let _ = map.building_parts.insert(part.clone(), entry);
            listed.push(part);
        }
        trace.link(
            id.clone(),
            format!("building:{}", building.id),
            Relation::Exact,
        );
        let entry = Building {
            id: id.clone(),
            parts: listed,
            kind: kind(building.usage.as_deref()).to_owned(),
            frontage: None,
        };
        let _ = map.buildings.insert(id.clone(), entry);
        if let Some(models) = &mut models {
            models.put(map, building, &id, foot, frame, notes)?;
        }
    }
    if !map.buildings.is_empty() {
        let shapes: Vec<String> = roofs
            .iter()
            .map(|(shape, count)| format!("{count} {shape}"))
            .collect();
        notes.note(format!(
            "{} buildings are read as blocks as high as LOD1 has them; of {detailed} parts \
             with a roof at LOD2, {} have a shape the IR has a word for{}{} and the rest are \
             flat",
            map.buildings.len(),
            roofs.values().sum::<usize>(),
            if shapes.is_empty() { "" } else { ": " },
            shapes.join(", ")
        ));
    }
    if let Some(models) = models {
        models.finish(
            "buildings have a model of their LOD2 faces drawn in their place",
            notes,
        );
    }
    if courts > 0 {
        notes.note(format!(
            "{courts} buildings have a courtyard, which an outline cannot, and are read \
             without it"
        ));
    }
    if formless > 0 {
        notes.note(format!(
            "{formless} buildings have no outline and height and are left out"
        ));
    }
    Ok(())
}
