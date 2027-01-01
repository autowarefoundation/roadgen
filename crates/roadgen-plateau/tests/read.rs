//! Small cities written as PLATEAU writes them, and what they are read as.

use roadgen_core::asset::AssetMode;
use roadgen_core::builder::RoadSpec;
use roadgen_core::buildings::RoofShape;
use roadgen_core::geometry::{Curve3, Point3, SamplingConfig};
use roadgen_core::id::{AssetId, LaneId};
use roadgen_core::map::{Map, Road};
use roadgen_core::semantics::{
    LaneType, MapObject, MapObjectKind, ObjectGeometry, SemanticClass, TrafficRule,
};
use roadgen_core::structure::SupportKind;
use roadgen_core::trace::IrRef;
use roadgen_core::validation::ValidatedMap;
use roadgen_plateau::{from_strings, read, Area, ImportError, Imported, ReadOptions};

const LATITUDE: f64 = 35.6274;
const LONGITUDE: f64 = 139.7787;

/// A `gml:posList` of points given in metres east and north of the station.
fn positions(points: &[[f64; 3]]) -> String {
    points
        .iter()
        .chain(&points[..1])
        .map(|[x, y, z]| {
            format!(
                "{:.10} {:.10} {z}",
                LATITUDE + y / 110_948.0,
                LONGITUDE + x / (111_412.0 * LATITUDE.to_radians().cos()),
            )
        })
        .collect::<Vec<_>>()
        .join(" ")
}

fn polygon(id: &str, points: &[[f64; 3]]) -> String {
    format!(
        "<gml:surfaceMember><gml:Polygon gml:id=\"{id}\"><gml:exterior>\
         <gml:LinearRing gml:id=\"{id}_ring\"><gml:posList>{}</gml:posList></gml:LinearRing>\
         </gml:exterior></gml:Polygon></gml:surfaceMember>",
        positions(points)
    )
}

fn rectangle(x: [f64; 2], y: [f64; 2], z: f64) -> Vec<[f64; 3]> {
    vec![
        [x[0], y[0], z],
        [x[1], y[0], z],
        [x[1], y[1], z],
        [x[0], y[1], z],
    ]
}

fn city(members: &str) -> String {
    format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<core:CityModel \
         xmlns:core=\"http://www.opengis.net/citygml/2.0\" \
         xmlns:gml=\"http://www.opengis.net/gml\" \
         xmlns:app=\"http://www.opengis.net/citygml/appearance/2.0\" \
         xmlns:bldg=\"http://www.opengis.net/citygml/building/2.0\" \
         xmlns:dem=\"http://www.opengis.net/citygml/relief/2.0\" \
         xmlns:tran=\"http://www.opengis.net/citygml/transportation/2.0\">{members}\
         </core:CityModel>"
    )
}

fn member(object: &str) -> String {
    format!("<core:cityObjectMember>{object}</core:cityObjectMember>")
}

fn road(id: &str, points: &[[f64; 3]]) -> String {
    member(&format!(
        "<tran:Road gml:id=\"{id}\"><tran:lod1MultiSurface><gml:MultiSurface>{}\
         </gml:MultiSurface></tran:lod1MultiSurface></tran:Road>",
        polygon(&format!("{id}_p"), points)
    ))
}

fn crossing() -> String {
    city(
        &[
            road("west", &rectangle([-100.0, -4.0], [-4.0, 4.0], 0.0)),
            road("middle", &rectangle([-4.0, 4.0], [-4.0, 4.0], 0.0)),
            road("east", &rectangle([4.0, 100.0], [-4.0, 4.0], 0.0)),
            road("north", &rectangle([-4.0, 4.0], [4.0, 90.0], 0.0)),
            road("south", &rectangle([-4.0, 4.0], [-90.0, -4.0], 0.0)),
        ]
        .concat(),
    )
}

/// A gabled house ten metres by eight, eaves at 6 and ridge, along x, at 9.
fn house() -> String {
    let faces = [
        (
            "RoofSurface",
            "roof_s",
            vec![
                [20., 20., 6.],
                [30., 20., 6.],
                [30., 24., 9.],
                [20., 24., 9.],
            ],
        ),
        (
            "RoofSurface",
            "roof_n",
            vec![
                [30., 28., 6.],
                [20., 28., 6.],
                [20., 24., 9.],
                [30., 24., 9.],
            ],
        ),
        (
            "WallSurface",
            "wall_s",
            vec![
                [20., 20., 1.],
                [30., 20., 1.],
                [30., 20., 6.],
                [20., 20., 6.],
            ],
        ),
        (
            "GroundSurface",
            "ground",
            vec![
                [20., 20., 1.],
                [20., 28., 1.],
                [30., 28., 1.],
                [30., 20., 1.],
            ],
        ),
    ];
    let bounded: String = faces
        .iter()
        .map(|(kind, id, points)| {
            format!(
                "<bldg:boundedBy><bldg:{kind}><bldg:lod2MultiSurface><gml:MultiSurface>{}\
                 </gml:MultiSurface></bldg:lod2MultiSurface></bldg:{kind}></bldg:boundedBy>",
                polygon(id, points)
            )
        })
        .collect();
    let block: String = [
        rectangle([20., 30.], [20., 28.], 1.0)
            .into_iter()
            .rev()
            .collect::<Vec<_>>(),
        rectangle([20., 30.], [20., 28.], 9.0),
        vec![
            [20., 20., 1.],
            [30., 20., 1.],
            [30., 20., 9.],
            [20., 20., 9.],
        ],
    ]
    .iter()
    .enumerate()
    .map(|(index, points)| polygon(&format!("block_{index}"), points))
    .collect();
    city(&format!(
        "{}<app:appearanceMember><app:Appearance><app:surfaceDataMember>\
         <app:ParameterizedTexture><app:imageURI>house_appearance/roof.png</app:imageURI>\
         <app:mimeType>image/png</app:mimeType><app:target uri=\"#roof_s\"><app:TexCoordList>\
         <app:textureCoordinates ring=\"#roof_s_ring\">0 0 1 0 1 0.75 0 0.75 0 0\
         </app:textureCoordinates></app:TexCoordList></app:target></app:ParameterizedTexture>\
         </app:surfaceDataMember></app:Appearance></app:appearanceMember>",
        member(&format!(
            "<bldg:Building gml:id=\"house\"><bldg:usage>411</bldg:usage>\
             <bldg:measuredHeight uom=\"m\">8</bldg:measuredHeight>\
             <bldg:lod1Solid><gml:Solid><gml:exterior><gml:CompositeSurface>{block}\
             </gml:CompositeSurface></gml:exterior></gml:Solid></bldg:lod1Solid>{bounded}\
             </bldg:Building>"
        ))
    ))
}

/// Land that climbs one in twenty to the east.
fn land() -> String {
    let at = |x: f64, y: f64| [x, y, 10.0 + x / 20.0];
    let triangle = |points: [[f64; 3]; 3]| {
        format!(
            "<gml:Triangle><gml:exterior><gml:LinearRing><gml:posList>{}</gml:posList>\
             </gml:LinearRing></gml:exterior></gml:Triangle>",
            positions(&points)
        )
    };
    let (far, near) = (200.0, -200.0);
    member(&format!(
        "<dem:ReliefFeature gml:id=\"land\"><dem:reliefComponent><dem:TINRelief><dem:tin>\
         <gml:TriangulatedSurface><gml:trianglePatches>{}{}</gml:trianglePatches>\
         </gml:TriangulatedSurface></dem:tin></dem:TINRelief></dem:reliefComponent>\
         </dem:ReliefFeature>",
        triangle([at(near, near), at(far, near), at(far, far)]),
        triangle([at(near, near), at(far, far), at(near, far)]),
    ))
}

fn around(radius: f64) -> ReadOptions {
    ReadOptions {
        area: Some(Area {
            latitude: LATITUDE,
            longitude: LONGITUDE,
            radius,
        }),
        ..ReadOptions::default()
    }
}

fn valid(imported: Imported) -> ValidatedMap {
    imported.map.validate().expect("the map is valid")
}

fn line(road: &Road) -> Vec<Point3> {
    let line = road.reference_line.to_polyline(SamplingConfig::default());
    line.expect("a reference line").points().to_vec()
}

fn through(map: &Map) -> usize {
    map.roads.iter().filter(|road| !road.is_connector()).count()
}

#[test]
fn a_crossing_of_outlines_is_four_roads_at_one_junction() {
    let imported = from_strings(&[&crossing()], &around(300.0)).unwrap();
    assert!(imported
        .approximations
        .iter()
        .any(|note| note.contains("LOD1")));
    let map = valid(imported);
    assert_eq!(through(&map), 4);
    assert_eq!(map.junctions.len(), 1);
    // Two lanes a road, and each lane that arrives leaves by the other three.
    assert_eq!(
        map.connections.len(),
        24,
        "twelve movements, in at one end and out"
    );
    roadgen_opendrive::to_xml(&map).unwrap();
    roadgen_lanelet2::to_osm_xml(&map).unwrap();
}

#[test]
fn only_the_area_is_read() {
    let map = valid(from_strings(&[&crossing()], &around(50.0)).unwrap());
    let far = map
        .roads
        .iter()
        .flat_map(line)
        .map(|at| at.x.hypot(at.y))
        .fold(0.0, f64::max);
    assert!((35.0..=51.0).contains(&far), "{far}");
}

#[test]
fn carriageway_and_footway_are_told_apart_where_the_model_does() {
    let area = |kind: &str, code: &str, id: &str, points: &[[f64; 3]]| {
        format!(
            "<tran:{kind}><tran:{0}><tran:function>{code}</tran:function>\
             <tran:lod2MultiSurface><gml:MultiSurface>{1}</gml:MultiSurface>\
             </tran:lod2MultiSurface></tran:{0}></tran:{kind}>",
            if kind == "trafficArea" {
                "TrafficArea"
            } else {
                "AuxiliaryTrafficArea"
            },
            polygon(id, points)
        )
    };
    let text = city(&member(&format!(
        "<tran:Road gml:id=\"street\">{}{}{}</tran:Road>",
        area(
            "trafficArea",
            "1000",
            "c",
            &rectangle([-80.0, 80.0], [-3.0, 3.0], 5.0)
        ),
        area(
            "trafficArea",
            "2000",
            "n",
            &rectangle([-80.0, 80.0], [3.0, 6.0], 5.0)
        ),
        area(
            "trafficArea",
            "2000",
            "s",
            &rectangle([-80.0, 80.0], [-6.0, -3.0], 5.0)
        ),
    )));
    let map = valid(from_strings(&[&text], &ReadOptions::default()).unwrap());
    assert_eq!(through(&map), 1);
    let kinds = |kind| {
        map.lanes
            .iter()
            .filter(|lane| lane.lane_type == kind)
            .count()
    };
    assert_eq!(
        (kinds(LaneType::Driving), kinds(LaneType::Sidewalk)),
        (2, 2)
    );
    let height = line(map.roads.iter().next().unwrap())[0].z;
    assert!((height - 5.0).abs() < 0.1, "{height}");
}

#[test]
fn a_road_over_another_does_not_meet_it() {
    let street = |id: &str, points: &[[f64; 3]]| {
        member(&format!(
            "<tran:Road gml:id=\"{id}\"><tran:trafficArea><tran:TrafficArea>\
             <tran:function>1000</tran:function><tran:lod3MultiSurface><gml:MultiSurface>{}\
             </gml:MultiSurface></tran:lod3MultiSurface></tran:TrafficArea></tran:trafficArea>\
             </tran:Road>",
            polygon(&format!("{id}_p"), points)
        ))
    };
    let under = rectangle([-90.0, 90.0], [-4.0, 4.0], -2.0);
    let read = |over: f64| {
        let over = rectangle([-4.0, 4.0], [-90.0, 90.0], over);
        let text = city(&(street("under", &under) + &street("over", &over)));
        valid(from_strings(&[&text], &around(300.0)).unwrap())
    };
    let apart = read(5.0);
    assert_eq!((through(&apart), apart.junctions.len()), (2, 0));
    let heights: Vec<f64> = apart.roads.iter().map(|road| line(road)[0].z).collect();
    assert!(
        heights.iter().any(|z| (z + 2.0).abs() < 0.05),
        "{heights:?}"
    );
    assert!(
        heights.iter().any(|z| (z - 5.0).abs() < 0.05),
        "{heights:?}"
    );
    let level = read(-2.0);
    assert_eq!((through(&level), level.junctions.len()), (4, 1));
}

#[test]
fn a_road_with_no_height_lies_on_the_land() {
    let land = city(&land());
    let map = valid(from_strings(&[&crossing(), &land], &around(300.0)).unwrap());
    assert_eq!(map.tin_surfaces.len(), 1);
    for at in map.roads.iter().flat_map(line) {
        assert!((at.z - 10.0 - at.x / 20.0).abs() < 0.15, "{at:?}");
    }
}

#[test]
fn the_land_is_brought_to_a_road_that_has_heights_of_its_own() {
    // The land climbs from six metres to twelve along it.
    let street = |z: f64| {
        city(&with_heights(
            "street",
            &rectangle([-80.0, 40.0], [-3.0, 3.0], z),
        ))
    };
    let land = city(&land());
    let gaps = |z: f64| -> Vec<f64> {
        let map = valid(from_strings(&[&street(z), &land], &around(300.0)).unwrap());
        let surface = map.tin_surfaces.iter().next().unwrap();
        let ground = surface.tin.locator();
        // Away from the road the land is as it was.
        assert!((ground.height_at(0.0, 20.0).unwrap() - 10.0).abs() < 0.05);
        let road = map.roads.iter().next().unwrap();
        let along = line(road).into_iter();
        along
            .map(|at| at.z - ground.height_at(at.x, at.y).unwrap())
            .collect()
    };
    let near = gaps(8.0);
    assert!(near.iter().all(|gap| (0.0..0.2).contains(gap)), "{near:?}");
    // One far over it is on a bridge, and the land stays where it is.
    assert!(gaps(20.0).iter().all(|gap| *gap > 7.0));
}

/// The names of the roads in a tunnel, and how high each is halfway.
fn tunnels(map: &Map) -> Vec<(String, f64)> {
    (map.structures.iter())
        .filter(|structure| structure.kind.tunnel().is_some())
        .flat_map(|structure| &structure.carries)
        .map(|span| {
            let road = map.road(&span.road).unwrap();
            let line = line(road);
            (road.name.clone().unwrap(), line[line.len() / 2].z)
        })
        .collect()
}

/// A road whose carriageway has heights of its own, as at LOD3.
fn with_heights(id: &str, points: &[[f64; 3]]) -> String {
    member(&format!(
        "<tran:Road gml:id=\"{id}\"><tran:trafficArea><tran:TrafficArea>\
         <tran:function>1000</tran:function><tran:lod3MultiSurface><gml:MultiSurface>{}\
         </gml:MultiSurface></tran:lod3MultiSurface></tran:TrafficArea></tran:trafficArea>\
         </tran:Road>",
        polygon(&format!("{id}_p"), points)
    ))
}

/// A road the model says is on a bridge or in a tunnel, by the code it has for that.
fn on(id: &str, points: &[[f64; 3]], section: u8) -> String {
    road(id, points).replace(
        "</tran:Road>",
        &format!(
            "<uro:roadStructureAttribute><uro:RoadStructureAttribute>\
             <uro:sectionType>{section}</uro:sectionType></uro:RoadStructureAttribute>\
             </uro:roadStructureAttribute></tran:Road>"
        ),
    )
}

fn with_uro(roads: &[String]) -> String {
    city(&roads.concat()).replace(
        "xmlns:tran=",
        "xmlns:uro=\"https://www.geospatial.jp/iur/uro/3.1\" xmlns:tran=",
    )
}

/// The bridges: how long each is and how thick its deck.
fn bridges(map: &Map) -> Vec<[f64; 2]> {
    (map.structures.iter())
        .filter_map(|it| Some([it.carries[0].length(), it.kind.bridge()?.deck_depth]))
        .collect()
}

/// Level land ten metres up, with a cutting six metres deep along x at each end but
/// not in the middle, where `through` is false.
fn cut_land(through: bool) -> String {
    ground(|x, y| {
        let cut = y.abs() < 8.0 && x.abs() < 120.0 && (through || x.abs() > 30.0);
        if cut {
            4.0
        } else {
            10.0
        }
    })
}

/// Land as high as `height` says, on a grid of four metres.
fn ground(height: impl Fn(f64, f64) -> f64) -> String {
    let at = |x: f64, y: f64| [x, y, height(x, y)];
    let step = 4.0;
    let mut triangles = String::new();
    for column in -40..40 {
        for row in -15..15 {
            let (x, y) = (f64::from(column) * step, f64::from(row) * step);
            let (a, b) = (at(x, y), at(x + step, y));
            let (c, d) = (at(x + step, y + step), at(x, y + step));
            for triangle in [[a, b, c], [a, c, d]] {
                triangles.push_str(&format!(
                    "<gml:Triangle><gml:exterior><gml:LinearRing><gml:posList>{}</gml:posList>\
                     </gml:LinearRing></gml:exterior></gml:Triangle>",
                    positions(&triangle)
                ));
            }
        }
    }
    city(&member(&format!(
        "<dem:ReliefFeature gml:id=\"land\"><dem:reliefComponent><dem:TINRelief gml:id=\"tin\">\
         <dem:tin><gml:TriangulatedSurface><gml:trianglePatches>{triangles}\
         </gml:trianglePatches></gml:TriangulatedSurface></dem:tin></dem:TINRelief>\
         </dem:reliefComponent></dem:ReliefFeature>"
    )))
}

#[test]
fn a_road_drawn_over_a_hill_goes_through_it_and_over_a_valley_on_a_bridge() {
    // A ridge thirty metres high across the road, and a ditch eight deep beyond it.
    let hills = ground(|x, _| match x {
        x if x.abs() < 40.0 => 40.0,
        x if (80.0..96.0).contains(&x) => 2.0,
        _ => 10.0,
    });
    let roads = city(&road("long", &rectangle([-150.0, 150.0], [-4.0, 4.0], 0.0)));
    let map = valid(from_strings(&[&roads, &hills], &around(300.0)).unwrap());
    assert_eq!(through(&map), 1);
    let line = line(map.roads.iter().next().unwrap());
    assert!(line.iter().all(|at| (at.z - 10.0).abs() < 0.5), "{line:?}");
    let spans: Vec<f64> = (map.structures.iter())
        .filter(|structure| structure.kind.tunnel().is_some())
        .flat_map(|structure| &structure.carries)
        .map(|span| span.to - span.from)
        .collect();
    assert_eq!(spans.len(), 1);
    assert!((70.0..90.0).contains(&spans[0]), "{spans:?}");
    let over = bridges(&map);
    assert_eq!(over.len(), 1);
    assert!((12.0..24.0).contains(&over[0][0]), "{over:?}");
    // Neither the hill nor the ditch is touched.
    let surface = map.tin_surfaces.iter().next().unwrap();
    let ground = surface.tin.locator();
    assert!((ground.height_at(0.0, 0.0).unwrap() - 40.0).abs() < 0.1);
    assert!((ground.height_at(88.0, 0.0).unwrap() - 2.0).abs() < 0.1);
}

#[test]
fn a_road_said_to_be_on_a_bridge_goes_up_over_the_one_it_crosses() {
    let long = [
        road("west", &rectangle([-300.0, -140.0], [-4.0, 4.0], 0.0)),
        on("over", &rectangle([-140.0, 140.0], [-4.0, 4.0], 0.0), 3),
        road("east", &rectangle([140.0, 300.0], [-4.0, 4.0], 0.0)),
    ];
    let below = with_heights("below", &rectangle([-4.0, 4.0], [-80.0, 80.0], 10.0));
    let level = ground(|_, _| 10.0);
    let roads = with_uro(&[long.concat(), below]);
    let imported = from_strings(&[&roads, &level], &around(400.0)).unwrap();
    let map = valid(imported);
    let over = bridges(&map);
    assert_eq!(over.len(), 1, "{over:?}");
    assert_eq!(map.grade_separations.len(), 1);
    let line = (map.roads.iter().map(line))
        .find(|line| line.iter().any(|at| at.z > 12.0))
        .unwrap();
    // Back on the ground at both ends, and nowhere steeper than a road is.
    for at in [line[0], line[line.len() - 1]] {
        assert!((at.z - 10.0).abs() < 0.3, "{at:?}");
    }
    let high = line.iter().map(|at| at.z).fold(0.0, f64::max);
    assert!((16.0..17.5).contains(&high), "{high}");
    let steep = (line.windows(2)).map(|p| (p[1].z - p[0].z).abs() / (p[1].x - p[0].x).abs());
    assert!(steep.fold(0.0, f64::max) < 0.09);
}

#[test]
fn a_road_a_little_over_the_land_is_on_a_bank_and_a_high_one_on_a_viaduct() {
    let level = ground(|_, _| 10.0);
    for (z, count) in [(13.5, 0), (18.0, 1)] {
        let high = with_heights("high", &rectangle([-150.0, 150.0], [-4.0, 4.0], z));
        let map = valid(from_strings(&[&city(&high), &level], &around(300.0)).unwrap());
        assert_eq!(bridges(&map).len(), count, "at {z}");
        let surface = map.tin_surfaces.iter().next().unwrap();
        let under = surface.tin.locator().height_at(0.0, 0.0).unwrap();
        let land = if count == 0 { z } else { 10.0 };
        assert!((under - land).abs() < 0.1, "{under} at {z}");
        // It goes on past the ends of what there is of it, and stands on nothing there.
        let ends = (map.structures.iter())
            .filter_map(|it| it.kind.bridge())
            .flat_map(|it| &it.supports)
            .filter(|support| support.kind == SupportKind::Abutment);
        assert_eq!(ends.count(), 0);
    }
}

#[test]
fn a_road_that_is_changed_has_land_and_bridges_that_fit_it() {
    let street = with_heights("street", &rectangle([-150.0, 150.0], [-4.0, 4.0], 10.0));
    let level = ground(|_, _| 10.0);
    let read = from_strings(&[&city(&street), &level], &around(300.0)).unwrap();
    let (same, _) = read.surroundings.make(read.builder.clone()).unwrap();
    assert_eq!(same.as_map(), read.map.as_map());
    let raised = |to: f64| {
        let mut builder = read.builder.clone();
        let (id, spec) = builder.roads().next().unwrap();
        let (id, mut spec) = (id.clone(), spec.clone());
        let line = spec.reference_line.to_polyline(SamplingConfig::default());
        let line = line.unwrap().points().to_vec();
        spec.reference_line =
            Curve3::polyline(line.into_iter().map(|at| Point3::new(at.x, at.y, to))).unwrap();
        let change = |held: &mut RoadSpec| {
            *held = spec;
            Ok(())
        };
        builder.update_road(&id, change).unwrap();
        let (map, _) = read.surroundings.make(builder).unwrap();
        let map = map.validate().unwrap();
        let surface = map.tin_surfaces.iter().next().unwrap();
        let under = surface.tin.locator().height_at(0.0, 0.0).unwrap();
        (bridges(&map).len(), under)
    };
    let (count, under) = raised(11.5);
    assert!(
        count == 0 && (under - 11.45).abs() < 0.05,
        "{count} {under}"
    );
    let (count, under) = raised(18.0);
    assert!(count == 1 && (under - 10.0).abs() < 0.05, "{count} {under}");
}

#[test]
fn two_cuttings_in_line_have_a_tunnel_between_them() {
    let roads = city(
        &[
            road("west", &rectangle([-110.0, -36.0], [-4.0, 4.0], 0.0)),
            road("east", &rectangle([36.0, 110.0], [-4.0, 4.0], 0.0)),
            road("over", &rectangle([-4.0, 4.0], [-50.0, 50.0], 0.0)),
        ]
        .concat(),
    );
    let read =
        |through| valid(from_strings(&[&roads, &cut_land(through)], &around(300.0)).unwrap());
    let map = read(false);
    let found = tunnels(&map);
    assert_eq!(found.len(), 1, "{found:?}");
    assert!(found[0].1 < 5.0, "{found:?}");
    // The cars can go through it.
    let tunnel = map
        .roads
        .iter()
        .find(|road| road.name.as_ref() == Some(&found[0].0));
    assert!(map.roads.iter().filter(|road| road.is_connector()).count() >= 4);
    assert!(tunnel.is_some());
    // The land over it stays where it is.
    let ground = map.tin_surfaces.iter().next().unwrap();
    assert!((ground.tin.locator().height_at(10.0, 0.0).unwrap() - 10.0).abs() < 0.1);
    // A cutting that goes on is a gap in the road and no tunnel.
    assert!(tunnels(&read(true)).is_empty());
}

#[test]
fn a_road_said_to_be_in_a_tunnel_is_under_the_ground() {
    let inside = on("inside", &rectangle([-60.0, 60.0], [-4.0, 4.0], 0.0), 6);
    let over = road("over", &rectangle([-4.0, 4.0], [-50.0, 50.0], 0.0));
    let roads = with_uro(&[inside, over]);
    let map = valid(from_strings(&[&roads, &city(&land())], &around(300.0)).unwrap());
    let found = tunnels(&map);
    assert_eq!(found.len(), 1, "{found:?}");
    assert!(found[0].1 < 10.0 - 5.6, "{found:?}");
    // It does not meet the street over it.
    assert_eq!(through(&map), 2);
    assert!(map.roads.iter().all(|road| !road.is_connector()));
}

#[test]
fn a_building_has_its_walls_its_roof_and_its_pictures() {
    let folder = tempfile::tempdir().unwrap();
    let source = folder.path().join("udx/bldg");
    std::fs::create_dir_all(source.join("house_appearance")).unwrap();
    std::fs::write(source.join("53393652_bldg_6697_op.gml"), house()).unwrap();
    image::RgbImage::from_pixel(4, 4, image::Rgb([200, 30, 30]))
        .save(source.join("house_appearance/roof.png"))
        .unwrap();
    let out = folder.path().join("out");
    let options = ReadOptions {
        models: Some(out.clone()),
        ..around(100.0)
    };
    let map = valid(read(&[folder.path().join("udx")], &options).unwrap());

    assert_eq!(map.buildings.len(), 1);
    let part = map.building_parts.iter().next().unwrap();
    let solid = &part.solid;
    let roof = solid.roof;
    assert_eq!(roof.shape, RoofShape::Gabled);
    assert!((roof.height - 3.0).abs() < 0.01 && (solid.wall_height - 5.0).abs() < 0.01);
    // The ridge runs east, near enough: the grid's north is not the map's.
    assert!(roof.direction.sin().abs() < 0.05, "{}", roof.direction);
    assert!((solid.footprint.area() - 80.0).abs() < 1.0);

    let asset = map.assets.iter().next().unwrap();
    let file = out.join(&asset.uri);
    let model = roadgen_carla::assets::load(&file).unwrap();
    assert_eq!(model.images.len(), 1);
    // Three faces of two triangles; the ground is not drawn.
    let text: serde_json::Value = serde_json::from_slice(&std::fs::read(&file).unwrap()).unwrap();
    let corners: u64 = text["accessors"]
        .as_array()
        .unwrap()
        .iter()
        .step_by(3)
        .map(|it| it["count"].as_u64().unwrap())
        .sum();
    assert_eq!(corners, 18);

    // Without a folder for models the block and its roof are there all the same.
    let plain = valid(from_strings(&[&house()], &around(100.0)).unwrap());
    assert!(plain.assets.is_empty());
    assert!(plain.building_parts.iter().next().unwrap().solid.roof.shape == RoofShape::Gabled);
}

/// A thing beside the road: what it is called, its code and the polygons it is made of.
type Thing<'a> = (&'a str, u32, Vec<Vec<[f64; 3]>>);

fn furniture(things: &[Thing<'_>]) -> String {
    let one = |(id, code, faces): &Thing<'_>| {
        let faces: String = (faces.iter().enumerate())
            .map(|(index, face)| polygon(&format!("{id}_{index}"), face))
            .collect();
        member(&format!(
            "<frn:CityFurniture gml:id=\"{id}\"><frn:function>{code}</frn:function>\
             <frn:lod3Geometry><gml:MultiSurface>{faces}</gml:MultiSurface>\
             </frn:lod3Geometry></frn:CityFurniture>"
        ))
    };
    things.iter().map(one).collect()
}

/// The four sides of a box, that to the west in `lamps` strips.
fn sides(x: [f64; 2], y: [f64; 2], z: [f64; 2], lamps: usize) -> Vec<Vec<[f64; 3]>> {
    let wall = |a: [f64; 2], b: [f64; 2]| {
        vec![
            [a[0], a[1], z[0]],
            [b[0], b[1], z[0]],
            [b[0], b[1], z[1]],
            [a[0], a[1], z[1]],
        ]
    };
    let step = (y[1] - y[0]) / lamps as f64;
    let mut out = vec![
        wall([x[0], y[0]], [x[1], y[0]]),
        wall([x[1], y[0]], [x[1], y[1]]),
        wall([x[1], y[1]], [x[0], y[1]]),
    ];
    out.extend((0..lamps).map(|lamp| {
        let high = y[1] - step * lamp as f64;
        wall([x[0], high], [x[0], high - step])
    }));
    out
}

/// The bars of a crossing over a road that runs east, 3 m long.
fn bars(x: f64) -> Vec<Vec<[f64; 3]>> {
    (0..8)
        .map(|bar| {
            let y = -3.4 + 0.9 * f64::from(bar);
            rectangle([x, x + 3.0], [y, y + 0.45], 0.0)
        })
        .collect()
}

fn furnished() -> String {
    let north: Vec<_> = (bars(1.0).into_iter())
        .map(|bar| bar.into_iter().map(|[x, y, z]| [-y, x, z]).collect())
        .collect();
    let things = furniture(&[
        (
            "line",
            1120,
            vec![rectangle([-12.4, -12.0], [0.2, 3.8], 0.0)],
        ),
        (
            "far_line",
            1120,
            vec![rectangle([-12.4, -12.0], [60.2, 63.8], 0.0)],
        ),
        ("zebra", 1110, bars(-40.0)),
        ("north_zebra", 1110, north),
        (
            "lid",
            5610,
            vec![rectangle([-30.0, -29.4], [1.0, 1.6], 0.0)],
        ),
        (
            "light",
            4900,
            sides([12.0, 12.3], [2.0, 3.2], [5.0, 5.4], 9),
        ),
        (
            "walkers",
            4900,
            sides([12.0, 12.2], [6.0, 6.4], [2.5, 3.2], 4),
        ),
        (
            "post",
            4810,
            sides([12.0, 12.2], [5.0, 5.2], [-0.4, 6.0], 1),
        ),
        (
            "sign",
            3130,
            sides([-20.0, -19.9], [5.0, 5.6], [2.0, 2.6], 1),
        ),
    ]);
    let tree = member(&format!(
        "<veg:SolitaryVegetationObject gml:id=\"tree\"><veg:lod1Geometry><gml:MultiSurface>{}\
         </gml:MultiSurface></veg:lod1Geometry><veg:lod3Geometry><gml:MultiSurface>{}\
         </gml:MultiSurface></veg:lod3Geometry></veg:SolitaryVegetationObject>",
        polygon("block", &rectangle([20.0, 22.0], [8.0, 10.0], 0.0)),
        sides([20.0, 21.0], [8.0, 9.0], [0.0, 4.0], 1)
            .iter()
            .enumerate()
            .map(|(index, side)| polygon(&format!("leaf_{index}"), side))
            .collect::<String>(),
    ));
    let red = "<app:appearanceMember><app:Appearance><app:surfaceDataMember><app:X3DMaterial>\
               <app:diffuseColor>1 0 0</app:diffuseColor><app:target>#post_0</app:target>\
               </app:X3DMaterial></app:surfaceDataMember></app:Appearance></app:appearanceMember>";
    let roads = crossing().replace("</core:CityModel>", "").replace(
        "<core:CityModel ",
        "<core:CityModel xmlns:frn=\"http://www.opengis.net/citygml/cityfurniture/2.0\" \
         xmlns:veg=\"http://www.opengis.net/citygml/vegetation/2.0\" ",
    );
    format!("{roads}{things}{tree}{red}</core:CityModel>")
}

#[test]
fn lights_lines_and_crossings_are_put_on_the_lanes_they_are_for() {
    let imported = from_strings(&[&furnished()], &around(100.0)).unwrap();
    let said = imported.approximations.join("\n");
    let map = valid(imported);
    let of = |kind: fn(&MapObjectKind) -> bool| -> Vec<&MapObject> {
        map.objects.iter().filter(|it| kind(&it.kind)).collect()
    };
    let lines = of(|kind| matches!(kind, MapObjectKind::StopLine));
    let lights = of(|kind| matches!(kind, MapObjectKind::TrafficLight { .. }));
    let crossings = of(|kind| matches!(kind, MapObjectKind::Crosswalk));
    let ([line], [light]) = (&lines[..], &lights[..]) else {
        panic!("{} lines and {} lights: {said}", lines.len(), lights.len());
    };
    // The lane that comes from the west, which drives on the left.
    let lane = map.lane(&line.lanes[0]).unwrap();
    assert!(lane.road.as_str().contains("west"));
    let ObjectGeometry::Line(across) = &line.geometry else {
        panic!("a stop line is a line");
    };
    assert!((across.start_point().x + 12.2).abs() < 0.3 && across.end_point().y > -0.3);
    assert_eq!(light.lanes, line.lanes);
    let ObjectGeometry::Line(bar) = &light.geometry else {
        panic!("a light has a bar");
    };
    // Who comes from the west has the north on their left.
    let (left, right) = (bar.start_point(), bar.end_point());
    assert!(
        (left.y - 3.2).abs() < 0.3 && (right.y - 2.0).abs() < 0.3,
        "{left:?} {right:?}"
    );
    assert!((left.x - 12.15).abs() < 0.1 && (left.z - 5.0).abs() < 1e-6);
    let [TrafficRule::TrafficLight { stop_lines, .. }] = &map.rules[..] else {
        panic!("{:?}", map.rules);
    };
    assert_eq!(stop_lines[..], std::slice::from_ref(&line.id)[..]);

    assert_eq!(crossings.len(), 2, "{said}");
    let within = |lane: &LaneId| map.is_connector_lane(lane);
    let (inside, outside): (Vec<&MapObject>, Vec<&MapObject>) = crossings
        .iter()
        .copied()
        .partition(|it| it.lanes.iter().all(within));
    assert_eq!((inside.len(), outside.len()), (1, 1), "{said}");
    assert!(outside[0]
        .lanes
        .iter()
        .all(|lane| lane.to_string().contains("west")));

    // Every format has a place for them where they are, the far side of the junction and all.
    let xodr = roadgen_opendrive::to_xml(&map).unwrap();
    assert_eq!(xodr.matches("type=\"crosswalk\"").count(), 2);
    assert_eq!(xodr.matches("<signal ").count(), 1);
    assert!(
        map.assets.is_empty() && said.contains("only models"),
        "{said}"
    );
    assert!(said.contains("1 things that are flat"), "{said}");

    let none = ReadOptions {
        furniture: false,
        vegetation: false,
        ..around(100.0)
    };
    let bare = valid(from_strings(&[&furnished()], &none).unwrap());
    assert!(bare.objects.is_empty());
}

#[test]
fn what_stands_beside_the_road_is_a_model_where_it_stands() {
    let folder = tempfile::tempdir().unwrap();
    let options = ReadOptions {
        models: Some(folder.path().to_owned()),
        ..around(100.0)
    };
    let map = valid(from_strings(&[&furnished()], &options).unwrap());
    let of = |id: &str| map.assets.get(&AssetId::new(id)).unwrap();
    assert_eq!(map.assets.len(), 5);
    for (id, class) in [
        ("post", SemanticClass::Pole),
        ("sign", SemanticClass::TrafficSign),
        ("walkers", SemanticClass::TrafficLight),
        ("tree", SemanticClass::Vegetation),
    ] {
        assert_eq!((of(id).class, of(id).mode), (class, AssetMode::Add), "{id}");
        assert!(roadgen_carla::assets::load(&folder.path().join(&of(id).uri)).is_ok());
    }
    // The light's is in place of the one the map would have.
    assert_eq!(of("light").mode, AssetMode::Replace);
    assert!(matches!(&of("light").elements[..], [IrRef::Object(_)]));
    let look = |id: &str| -> serde_json::Value {
        serde_json::from_slice(&std::fs::read(folder.path().join(&of(id).uri)).unwrap()).unwrap()
    };
    let colours = look("post")["materials"].clone();
    let colour = |it: &serde_json::Value| it["pbrMetallicRoughness"]["baseColorFactor"].clone();
    let red = colours.as_array().unwrap().iter().map(colour);
    assert!(red
        .clone()
        .any(|it| it == serde_json::json!([1.0, 0.0, 0.0, 1.0])));
    assert_eq!(red.count(), 2);
    // Its finest level of detail and no other: four sides, and no block.
    assert_eq!(look("tree")["accessors"][0]["count"], 24);
}

#[test]
fn what_cannot_be_read_is_an_error_that_says_so() {
    let none = from_strings(&[&city("")], &around(100.0));
    assert!(matches!(none, Err(ImportError::Empty(_))), "{none:?}");
    let other = from_strings(&["<osm></osm>"], &around(100.0));
    assert!(matches!(other, Err(ImportError::Parse(_))), "{other:?}");
    let options = ReadOptions {
        resolution: 0.0,
        ..around(100.0)
    };
    assert!(matches!(
        from_strings(&[&crossing()], &options),
        Err(ImportError::Invalid(_))
    ));
    let missing = read(&["/nowhere/to/be/found.gml"], &around(100.0));
    assert!(matches!(missing, Err(ImportError::Io(_))), "{missing:?}");
}
