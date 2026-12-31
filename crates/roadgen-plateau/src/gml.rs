//! The part of a CityGML document this reader has a use for, as it is written.
//!
//! PLATEAU publishes CityGML 2.0 with its own extension (i-UR) beside the standard
//! modules. Elements are told apart by their local names: the namespaces' prefixes and
//! versions change from one year's delivery to the next, and the names do not.
//!
//! The file is streamed. A terrain tile is a couple of hundred megabytes of triangles,
//! most of them outside what was asked for, so `keep` decides on each as it is read.

use std::collections::HashMap;

use quick_xml::events::{BytesStart, Event};
use quick_xml::Reader;

use crate::ImportError;

/// Latitude, longitude and height, the order PLATEAU's reference systems write.
pub type Position = [f64; 3];

/// A polygon as written: the outline and the holes in it.
#[derive(Debug, Clone, Default)]
pub struct Polygon {
    pub exterior: Vec<Position>,
    pub interiors: Vec<Vec<Position>>,
}

/// What a surface of a road is for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Use {
    /// The whole width of the road, footways and all: what LOD1 has.
    Whole,
    Carriageway,
    Footway,
    /// An island, a median, a planted strip: what traffic goes round.
    Island,
    /// Something this reader has no lane for.
    Other,
}

#[derive(Debug, Clone)]
pub struct Surface {
    pub purpose: Use,
    pub lod: u8,
    pub polygon: Polygon,
}

/// A `tran:Road`.
#[derive(Debug, Clone, Default)]
pub struct Road {
    pub id: String,
    pub name: Option<String>,
    pub function: Option<String>,
    /// `uro:numberOfLanes`, both ways together.
    pub lanes: Option<u32>,
    /// Whether it is on a bridge or a viaduct, by `uro:sectionType`.
    pub aloft: bool,
    /// Whether that is a viaduct, which passes over the ground and not only over a river
    /// or a road.
    pub viaduct: bool,
    /// Whether it is in a tunnel.
    pub tunnel: bool,
    pub surfaces: Vec<Surface>,
}

/// What a surface of a building is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    Roof,
    Wall,
    /// The underside, which nobody sees.
    Ground,
    /// A balcony, a stair, the ceiling of a passage.
    Fitting,
}

/// A surface of a building's shape above LOD1, and what it looks like.
#[derive(Debug, Clone)]
pub struct Face {
    pub side: Side,
    pub lod: u8,
    pub polygon: Polygon,
    /// The polygon's own `gml:id`.
    id: String,
    /// The `gml:id` of each of the polygon's rings, the outline's first.
    rings: Vec<String>,
    /// The picture on it, by its place in [`Document::pictures`], and where in the
    /// picture each corner of each ring is, from the lower left.
    pub picture: Option<(usize, Vec<Vec<[f64; 2]>>)>,
    /// The plain colour the document gives what it is of, a thing beside the road: red, green and blue, as a screen has them.
    pub colour: Option<[f32; 3]>,
}

/// One volume of a building.
#[derive(Debug, Clone, Default)]
pub struct Volume {
    /// The outline of LOD0, of the ground or of the roof.
    pub outline: Vec<Polygon>,
    pub solid: Vec<Polygon>,
    pub faces: Vec<Face>,
}

/// A `bldg:Building`.
#[derive(Debug, Clone, Default)]
pub struct Building {
    pub id: String,
    pub usage: Option<String>,
    pub height: Option<f64>,
    pub storeys: Option<u32>,
    pub volumes: Vec<Volume>,
}

/// What a thing beside the road is, as far as the element it is in says.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Growth {
    /// A `frn:CityFurniture`, which does not grow.
    None,
    /// A `veg:SolitaryVegetationObject`.
    Tree,
    /// A `veg:PlantCover`.
    Cover,
}

/// A piece of street furniture, or a plant.
#[derive(Debug, Clone)]
pub struct Thing {
    pub id: String,
    pub growth: Growth,
    /// By the published code list, `CityFurniture_function.xml`.
    pub function: Option<u32>,
    /// Those of the finest level of detail it has.
    pub faces: Vec<Face>,
}

/// What a document held.
#[derive(Debug, Default)]
pub struct Document {
    pub roads: Vec<Road>,
    pub buildings: Vec<Building>,
    pub things: Vec<Thing>,
    pub triangles: Vec<[Position; 3]>,
    /// The pictures the faces show, as the document names them.
    pub pictures: Vec<std::path::PathBuf>,
    /// The city objects that are none of those, by element name.
    pub unread: std::collections::BTreeMap<String, usize>,
}

/// What to read, and where.
pub struct Wanted<'a> {
    pub roads: bool,
    pub buildings: bool,
    pub terrain: bool,
    pub furniture: bool,
    pub vegetation: bool,
    /// Whether to read what is on the faces.
    pub pictures: bool,
    /// Whether a triangle or a thing at this position is worth keeping.
    pub keep: &'a dyn Fn(Position) -> bool,
}

fn local(start: &BytesStart<'_>) -> String {
    String::from_utf8_lossy(start.local_name().as_ref()).into_owned()
}

fn attribute(start: &BytesStart<'_>, name: &str) -> Option<String> {
    start.attributes().flatten().find_map(|attribute| {
        (attribute.key.local_name().as_ref() == name.as_bytes())
            .then(|| String::from_utf8_lossy(&attribute.value).into_owned())
    })
}

/// The level of detail an element name states, as `lod1MultiSurface` does.
fn lod_of(name: &str) -> Option<u8> {
    let digit = name.strip_prefix("lod")?.bytes().next()?;
    digit.is_ascii_digit().then(|| digit - b'0')
}

/// What a traffic area's `function` code says, by the code lists PLATEAU publishes
/// (`TrafficArea_function.xml`, `AuxiliaryTrafficArea_function.xml`): the thousands
/// are the kind of area and the rest its part.
fn purpose(auxiliary: bool, function: Option<&str>) -> Use {
    match (function.and_then(|code| code.bytes().next()), auxiliary) {
        (Some(b'1'), _) => Use::Carriageway,
        (Some(b'2'), false) => Use::Footway,
        (_, true) => Use::Island,
        _ => Use::Other,
    }
}

/// The reference systems whose axes are latitude, longitude and height on JGD2011, or
/// on JGD2000 or WGS 84, which are the same to the metre a road is laid out to.
const GEOGRAPHIC: [&str; 6] = ["6697", "6668", "6696", "4612", "4979", "4326"];

fn check_reference(name: &str) -> Result<(), ImportError> {
    let code = name.rsplit(['/', ':', '#']).next().unwrap_or(name);
    if GEOGRAPHIC.contains(&code) {
        Ok(())
    } else {
        Err(ImportError::ReferenceSystem(name.to_owned()))
    }
}

#[derive(Default)]
struct Area {
    auxiliary: bool,
    function: Option<String>,
    surfaces: Vec<(u8, Polygon)>,
}

fn side_of(name: &str) -> Option<Side> {
    Some(match name {
        "RoofSurface" => Side::Roof,
        "WallSurface" | "ClosureSurface" | "Door" | "Window" => Side::Wall,
        "GroundSurface" => Side::Ground,
        "OuterCeilingSurface" | "OuterFloorSurface" | "BuildingInstallation" => Side::Fitting,
        _ => return None,
    })
}

/// Which picture each ring shows, and where in it, by the ring's `gml:id`.
type Shown = HashMap<String, (usize, Vec<[f64; 2]>)>;

impl Document {
    /// Every face there is, of the buildings and of the things beside the road.
    pub fn faces_mut(&mut self) -> impl Iterator<Item = &mut Face> {
        let buildings = (self.buildings.iter_mut())
            .flat_map(|building| &mut building.volumes)
            .flat_map(|volume| &mut volume.faces);
        buildings.chain(self.things.iter_mut().flat_map(|thing| &mut thing.faces))
    }
}

/// Puts the pictures on the faces, now that both have been read.
fn dress(document: &mut Document, shown: &Shown) {
    for face in document.faces_mut() {
        let corners = std::iter::once(&face.polygon.exterior).chain(&face.polygon.interiors);
        let mut picture = None;
        let mut places = Vec::new();
        for (ring, id) in corners.zip(&face.rings) {
            let Some((of, at)) = shown.get(id) else { break };
            // Written closed, as the ring was.
            if at.len() < ring.len() || picture.is_some_and(|held| held != *of) {
                break;
            }
            picture = Some(*of);
            places.push(at[..ring.len()].to_vec());
        }
        if places.len() == face.rings.len() {
            face.picture = picture.map(|picture| (picture, places));
        }
    }
}

/// Reads a document. `path` is only for what an error says.
pub fn read(xml: &str, path: &str, wanted: &Wanted<'_>) -> Result<Document, ImportError> {
    let malformed = |detail: String| ImportError::Parse(format!("{path}: {detail}"));
    let mut reader = Reader::from_str(xml.trim_start_matches('\u{feff}'));
    let mut out = Document::default();
    let mut stack: Vec<String> = Vec::new();
    let mut road: Option<Road> = None;
    let mut area: Option<Area> = None;
    let mut building: Option<Building> = None;
    let mut thing: Option<Thing> = None;
    let mut polygon: Option<Polygon> = None;
    let mut ring: Vec<Position> = Vec::new();
    let mut text = String::new();
    let mut city_model = false;
    let mut ids: Vec<String> = Vec::new();
    let mut shown = Shown::new();
    let mut picture: Option<usize> = None;
    let mut shown_by: Option<String> = None;
    let mut named = String::new();
    let mut colours: HashMap<String, [f32; 3]> = HashMap::new();
    let mut colour: Option<[f32; 3]> = None;
    let mut coloured: Vec<String> = Vec::new();
    loop {
        let event = reader
            .read_event()
            .map_err(|error| malformed(error.to_string()))?;
        match event {
            Event::Eof => break,
            Event::Text(piece) => {
                // Only what is read is worth decoding, and coordinates are most of a file.
                text.push_str(&String::from_utf8_lossy(&piece));
            }
            Event::Empty(start) => {
                if stack.last().is_some_and(|name| name == "cityObjectMember") {
                    *out.unread.entry(local(&start)).or_default() += 1;
                }
            }
            Event::Start(start) => {
                text.clear();
                let name = local(&start);
                if let Some(reference) = attribute(&start, "srsName") {
                    check_reference(&reference)?;
                }
                city_model |= name == "CityModel";
                let id = || attribute(&start, "id").unwrap_or_default();
                let skip = if stack.last().is_some_and(|name| name == "cityObjectMember") {
                    match name.as_str() {
                        "Road" => {
                            road = wanted.roads.then(|| Road {
                                id: id(),
                                ..Road::default()
                            });
                            !wanted.roads
                        }
                        "Building" => {
                            building = wanted.buildings.then(|| Building {
                                id: id(),
                                volumes: vec![Volume::default()],
                                ..Building::default()
                            });
                            !wanted.buildings
                        }
                        "ReliefFeature" => !wanted.terrain,
                        "CityFurniture" | "SolitaryVegetationObject" | "PlantCover" => {
                            let (growth, asked) = match name.as_str() {
                                "CityFurniture" => (Growth::None, wanted.furniture),
                                "PlantCover" => (Growth::Cover, wanted.vegetation),
                                _ => (Growth::Tree, wanted.vegetation),
                            };
                            thing = asked.then(|| Thing {
                                id: id(),
                                growth,
                                function: None,
                                faces: Vec::new(),
                            });
                            !asked
                        }
                        _ => {
                            *out.unread.entry(name.clone()).or_default() += 1;
                            true
                        }
                    }
                } else {
                    match name.as_str() {
                        "appearanceMember" | "appearance" => !wanted.pictures,
                        "interiorRoom" | "address" | "genericAttributeSet" => true,
                        // A shape in metres of its own, and not where it is.
                        "ImplicitGeometry" => thing.is_some(),
                        _ => false,
                    }
                };
                if skip {
                    reader
                        .read_to_end(start.name())
                        .map_err(|error| malformed(error.to_string()))?;
                    continue;
                }
                match name.as_str() {
                    "TrafficArea" | "AuxiliaryTrafficArea" => {
                        area = Some(Area {
                            auxiliary: name != "TrafficArea",
                            ..Area::default()
                        })
                    }
                    "BuildingPart" => {
                        if let Some(building) = &mut building {
                            building.volumes.push(Volume::default());
                        }
                    }
                    "Polygon" | "Triangle" => {
                        polygon = Some(Polygon::default());
                        named = id();
                        ids.clear();
                    }
                    "LinearRing" => {
                        ring.clear();
                        ids.push(id());
                    }
                    "ParameterizedTexture" => picture = None,
                    "X3DMaterial" => {
                        colour = None;
                        coloured.clear();
                    }
                    "textureCoordinates" => {
                        shown_by = attribute(&start, "ring")
                            .map(|ring| ring.trim_start_matches('#').to_owned());
                    }
                    _ => {}
                }
                stack.push(name);
            }
            Event::End(_) => {
                let Some(name) = stack.pop() else { break };
                let parent = stack.last().map_or("", String::as_str);
                let value = text.trim();
                match name.as_str() {
                    "posList" | "pos" => {
                        let numbers: Result<Vec<f64>, _> =
                            value.split_ascii_whitespace().map(str::parse).collect();
                        let numbers = numbers
                            .map_err(|_| malformed("a position that is not a number".to_owned()))?;
                        if numbers.len() % 3 != 0 {
                            return Err(malformed(
                                "positions that are not latitude, longitude and height".to_owned(),
                            ));
                        }
                        ring.extend(numbers.chunks_exact(3).map(|at| [at[0], at[1], at[2]]));
                    }
                    "LinearRing" => {
                        if ring.len() > 1 && ring.first() == ring.last() {
                            ring.pop();
                        }
                        if let Some(polygon) = &mut polygon {
                            let ring = std::mem::take(&mut ring);
                            if parent == "interior" {
                                polygon.interiors.push(ring);
                            } else {
                                polygon.exterior = ring;
                            }
                        }
                    }
                    "Triangle" => {
                        if let Some([a, b, c]) = polygon.take().map(|it| it.exterior).as_deref() {
                            if [a, b, c].iter().any(|&&corner| (wanted.keep)(corner)) {
                                out.triangles.push([*a, *b, *c]);
                            }
                        }
                    }
                    "Polygon" => {
                        let Some(polygon) = polygon.take() else {
                            continue;
                        };
                        let Some(lod) = stack.iter().rev().find_map(|name| lod_of(name)) else {
                            continue;
                        };
                        if polygon.exterior.len() < 3 {
                            continue;
                        }
                        if let Some(thing) = &mut thing {
                            let finest = thing.faces.first().map_or(0, |face| face.lod);
                            if lod > finest {
                                thing.faces.clear();
                            }
                            if lod >= finest {
                                thing.faces.push(Face {
                                    side: Side::Wall,
                                    lod,
                                    polygon,
                                    id: std::mem::take(&mut named),
                                    rings: std::mem::take(&mut ids),
                                    picture: None,
                                    colour: None,
                                });
                            }
                        } else if let Some(area) = &mut area {
                            area.surfaces.push((lod, polygon));
                        } else if let Some(road) = &mut road {
                            // Above LOD1 a road's own surface is the sum of its areas'.
                            if lod == 1 {
                                road.surfaces.push(Surface {
                                    purpose: Use::Whole,
                                    lod,
                                    polygon,
                                });
                            }
                        } else if let Some(volume) =
                            building.as_mut().and_then(|it| it.volumes.last_mut())
                        {
                            match lod {
                                0 => volume.outline.push(polygon),
                                1 => volume.solid.push(polygon),
                                // The solid of LOD2 is its faces over again, by
                                // reference or written out.
                                _ if stack.iter().any(|it| it == "Solid") => {}
                                _ => {
                                    let side = stack.iter().rev().find_map(|it| side_of(it));
                                    volume.faces.push(Face {
                                        side: side.unwrap_or(Side::Wall),
                                        lod,
                                        polygon,
                                        id: std::mem::take(&mut named),
                                        rings: std::mem::take(&mut ids),
                                        picture: None,
                                        colour: None,
                                    });
                                }
                            }
                        }
                    }
                    "TrafficArea" | "AuxiliaryTrafficArea" => {
                        if let (Some(area), Some(road)) = (area.take(), &mut road) {
                            let purpose = purpose(area.auxiliary, area.function.as_deref());
                            road.surfaces.extend(area.surfaces.into_iter().map(
                                |(lod, polygon)| Surface {
                                    purpose,
                                    lod,
                                    polygon,
                                },
                            ));
                        }
                    }
                    "function" if parent == "CityFurniture" => {
                        if let Some(thing) = &mut thing {
                            thing.function = thing.function.or(value.parse().ok());
                        }
                    }
                    "function" if !value.is_empty() => match (parent, &mut area, &mut road) {
                        ("TrafficArea" | "AuxiliaryTrafficArea", Some(area), _) => {
                            area.function.get_or_insert_with(|| value.to_owned());
                        }
                        ("Road", _, Some(road)) => {
                            road.function.get_or_insert_with(|| value.to_owned());
                        }
                        _ => {}
                    },
                    "name" if parent == "Road" && !value.is_empty() => {
                        if let Some(road) = &mut road {
                            road.name = Some(value.to_owned());
                        }
                    }
                    // 高架橋, 橋梁 and 橋・高架 of the published code list.
                    "sectionType" => {
                        if let Some(road) = &mut road {
                            road.aloft |= matches!(value, "2" | "3" | "7");
                            road.viaduct |= value == "2";
                            // トンネル.
                            road.tunnel |= value == "6";
                        }
                    }
                    "numberOfLanes" => {
                        if let Some(road) = &mut road {
                            // 9999 and the like are how a delivery says it does not know.
                            road.lanes = value.parse().ok().filter(|n| (1..=16).contains(n));
                        }
                    }
                    "usage" if parent == "Building" => {
                        if let Some(building) = &mut building {
                            building.usage.get_or_insert_with(|| value.to_owned());
                        }
                    }
                    "measuredHeight" if parent == "Building" => {
                        if let Some(building) = &mut building {
                            building.height = value.parse().ok().filter(|h| *h > 0.0);
                        }
                    }
                    "storeysAboveGround" if parent == "Building" => {
                        if let Some(building) = &mut building {
                            building.storeys = value.parse().ok().filter(|n| (1..=200).contains(n));
                        }
                    }
                    "diffuseColor" => {
                        let parts: Vec<f32> = value
                            .split_ascii_whitespace()
                            .filter_map(|text| text.parse().ok())
                            .collect();
                        colour = <[f32; 3]>::try_from(parts).ok();
                    }
                    "target" if parent == "X3DMaterial" => {
                        coloured.push(value.trim_start_matches('#').to_owned());
                    }
                    "X3DMaterial" => {
                        if let Some(colour) = colour {
                            colours.extend(coloured.drain(..).map(|id| (id, colour)));
                        }
                    }
                    "imageURI" => {
                        let path = std::path::PathBuf::from(value);
                        let held = out.pictures.iter().position(|it| *it == path);
                        picture = Some(held.unwrap_or_else(|| {
                            out.pictures.push(path);
                            out.pictures.len() - 1
                        }));
                    }
                    "textureCoordinates" => {
                        let numbers: Vec<f64> = value
                            .split_ascii_whitespace()
                            .filter_map(|text| text.parse().ok())
                            .collect();
                        if let (Some(picture), Some(ring)) = (picture, shown_by.take()) {
                            let places = numbers.chunks_exact(2).map(|at| [at[0], at[1]]);
                            shown.insert(ring, (picture, places.collect()));
                        }
                    }
                    "Road" => out.roads.extend(road.take()),
                    "Building" => out.buildings.extend(building.take()),
                    "CityFurniture" | "SolitaryVegetationObject" | "PlantCover" => {
                        out.things.extend(thing.take().filter(|thing| {
                            let mut corners =
                                (thing.faces.iter()).flat_map(|face| &face.polygon.exterior);
                            thing.faces.is_empty() || corners.any(|&at| (wanted.keep)(at))
                        }));
                    }
                    _ => {}
                }
                text.clear();
            }
            _ => {}
        }
    }
    if !city_model {
        return Err(malformed("not a CityGML document".to_owned()));
    }
    if !stack.is_empty() {
        return Err(malformed("the document ends partway".to_owned()));
    }
    dress(&mut out, &shown);
    for face in out.things.iter_mut().flat_map(|thing| &mut thing.faces) {
        face.colour = colours.get(&face.id).copied();
    }
    Ok(out)
}
