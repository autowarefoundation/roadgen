//! Reads PLATEAU files and writes what the map came out as,
//! with the buildings' models beside it:
//! `read OUT [LAT,LON,RADIUS] PATH...`

use roadgen_plateau::{read, Area, ReadOptions};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut arguments: Vec<String> = std::env::args().skip(1).collect();
    if arguments.len() < 2 {
        return Err("read OUT [LAT,LON,RADIUS] PATH...".into());
    }
    let out = std::path::PathBuf::from(arguments.remove(0));
    let mut options = ReadOptions::default();
    let numbers: Result<Vec<f64>, _> = arguments[0].split(',').map(str::parse).collect();
    if let Ok(&[latitude, longitude, radius]) = numbers.as_deref() {
        options.area = Some(Area {
            latitude,
            longitude,
            radius,
        });
        arguments.remove(0);
    }
    options.models = Some(out.clone());
    let started = std::time::Instant::now();
    let imported = read(&arguments, &options)?;
    for note in &imported.approximations {
        println!("- {note}");
    }
    let map = imported.map.validate()?;
    println!(
        "{} roads, {} lanes, {} junctions, {} connections, {} buildings, {} models, \
         {} land nodes in {:.1?}",
        map.roads.iter().filter(|road| !road.is_connector()).count(),
        map.lanes.len(),
        map.junctions.len(),
        map.connections.len(),
        map.buildings.len(),
        map.assets.len(),
        map.tin_surfaces
            .iter()
            .map(|it| it.tin.nodes().len())
            .sum::<usize>(),
        started.elapsed()
    );
    std::fs::create_dir_all(&out)?;
    roadgen_opendrive::write(&map, out.join("map.xodr"))?;
    roadgen_lanelet2::write(&map, out.join("map.osm"))?;
    Ok(())
}
