//! The map's sky, sun and air, written beside the level for `roadgen.carla_sky` to make of
//! them what Unreal has, and what of them it has not.

use std::fs;
use std::path::{Path, PathBuf};

use roadgen_core::look::{Environment, Skybox};
use roadgen_core::Map;

use crate::error::ExportError;
use crate::materials::TEXTURE_DIRECTORY;
use crate::{write_text, Notice, PackageConfig};

/// What the file is called, in the map's folder.
const FILE: &str = "sky.manifest";

/// Whether the package has the map's sky: as it was asked, or if it is any but a clear day,
/// which is what CARLA's own weather is without it.
fn wanted(map: &Map, config: &PackageConfig) -> bool {
    config
        .sky
        .unwrap_or_else(|| map.scene.environment != Environment::default())
}

/// The picture of a sky that Unreal can make one of: an `.hdr` all round.
fn carried(sky: &Option<Skybox>) -> Option<&str> {
    match sky {
        Some(Skybox::Round(file)) if file.to_lowercase().ends_with(".hdr") => Some(file),
        _ => None,
    }
}

/// Writes it into the map's folder, its pictures with it, and says where. One that was
/// there before goes when there is none.
pub(crate) fn write(
    map: &Map,
    folder: &Path,
    config: &PackageConfig,
) -> Result<Option<PathBuf>, ExportError> {
    let path = folder.join(FILE);
    if !wanted(map, config) {
        return match fs::remove_file(&path) {
            Err(error) if error.kind() != std::io::ErrorKind::NotFound => {
                Err(ExportError::Io(format!("{}: {error}", path.display())))
            }
            _ => Ok(None),
        };
    }
    let mut told = map.scene.environment.clone();
    told.sun_color = sun_light(&told);
    for (sky, called) in [(&mut told.skybox, "sky"), (&mut told.hdri, "sky_light")] {
        *sky = match carried(sky) {
            Some(file) => {
                let name = format!("{TEXTURE_DIRECTORY}/{called}.hdr");
                let file = config.assets.join(file);
                fs::copy(&file, folder.join(&name))
                    .map_err(|error| ExportError::Io(format!("{}: {error}", file.display())))?;
                Some(Skybox::Round(name))
            }
            None => None,
        };
    }
    let text = serde_json::to_string_pretty(&told);
    let text = text.map_err(|error| ExportError::Json(error.to_string()))?;
    write_text(&path, &(text + "\n"))?;
    Ok(Some(path))
}

/// What of it is not carried.
pub(crate) fn notices(map: &Map, config: &PackageConfig) -> Vec<Notice> {
    let mut out = Vec::new();
    if !wanted(map, config) {
        return out;
    }
    let environment = &map.scene.environment;
    for sky in [&environment.skybox, &environment.hdri] {
        if sky.is_some() && carried(sky).is_none() {
            out.push(Notice::warning(
                "sky-format",
                "a picture of the sky is not carried: Unreal makes a sky of an `.hdr` all \
                 round, and not of a cube's faces, a `.blend` or another picture"
                    .into(),
            ));
        }
    }
    if environment.view_transform != "Standard" || environment.gamma != 1.0 {
        out.push(Notice::warning(
            "view-not-carried",
            "the view transform and the gamma are Blender's: Unreal has its own tone curve".into(),
        ));
    }
    if carried(&environment.skybox).is_none() {
        out.push(Notice::warning(
            "sky-drawn-by-unreal",
            "the sky is Unreal's own atmosphere, lit by the environment's sun: its colours \
             and its clouds are not carried"
                .into(),
        ));
    }
    out.push(Notice::warning(
        "sky-not-the-weathers",
        "the level is given this sky and this sun instead of CARLA's weather rig, so \
         `set_weather` moves neither: `carla_sky(weather=True)` puts the rig back"
            .into(),
    ));
    out
}

/// The sun's colour with its temperature: `Environment.sun_light` of the Python package,
/// which draws the same sun in Blender.
fn sun_light(environment: &Environment) -> [f64; 3] {
    let Some(kelvins) = environment.sun_temperature_k else {
        return environment.sun_color;
    };
    let glow = glow(kelvins);
    [0, 1, 2].map(|k| environment.sun_color[k] * glow[k])
}

/// The colour of a body that hot, linear RGB, its largest part 1: Planck's law as Kim and
/// others fitted it in the CIE's coordinates, and Rec. 709's primaries.
fn glow(kelvins: f64) -> [f64; 3] {
    let t = kelvins.clamp(1667.0, 25000.0);
    let x = if t < 4000.0 {
        -0.2661239e9 / t.powi(3) - 0.2343589e6 / t.powi(2) + 0.8776956e3 / t + 0.179910
    } else {
        -3.0258469e9 / t.powi(3) + 2.1070379e6 / t.powi(2) + 0.2226347e3 / t + 0.240390
    };
    let y = if t < 2222.0 {
        -1.1063814 * x.powi(3) - 1.34811020 * x.powi(2) + 2.18555832 * x - 0.20219683
    } else if t < 4000.0 {
        -0.9549476 * x.powi(3) - 1.37418593 * x.powi(2) + 2.09137015 * x - 0.16748867
    } else {
        3.0817580 * x.powi(3) - 5.87338670 * x.powi(2) + 3.75112997 * x - 0.37001483
    };
    let (big, small) = (x / y, (1.0 - x - y) / y);
    let color = [
        3.2404542 * big - 1.5371385 - 0.4985314 * small,
        -0.9692660 * big + 1.8760108 + 0.0415560 * small,
        0.0556434 * big - 0.2040259 + 1.0572252 * small,
    ];
    let most = color.into_iter().fold(f64::MIN, f64::max);
    color.map(|part| part.max(0.0) / most)
}
