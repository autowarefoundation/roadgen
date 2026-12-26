//! Grows every texture into a folder, to be looked at.
//!
//!     cargo run --release -p roadgen-matsynth --example sheet -- out/ [texels] [seed]

use roadgen_carla::materials::MATERIALS;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1);
    let folder = std::path::PathBuf::from(args.next().ok_or("which folder?")?);
    let texels = args.next().map_or(Ok(1024), |text| text.parse())?;
    let seed = args.next().map_or(Ok(0), |text| text.parse())?;
    std::fs::create_dir_all(&folder)?;
    for material in MATERIALS {
        let Some(texture) = material.texture else {
            continue;
        };
        let started = std::time::Instant::now();
        let grown = roadgen_matsynth::grow(material.name, texture.scale, texels, seed)?;
        println!("{material}: {:.1} s", started.elapsed().as_secs_f32());
        for &map in texture.maps {
            let name = format!("{material}_{}.jpg", map.suffix());
            std::fs::write(folder.join(name), grown.encode(map, "jpg")?)?;
        }
    }
    Ok(())
}
