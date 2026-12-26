//! The textures a CARLA package asks for, grown instead of downloaded.
//!
//! A package names Poly Haven assets and holds none of them (see
//! [`roadgen_carla::materials`]); `roadgen.fetch_textures()` downloads them. This is the
//! other way to fill the same files: [Matsynth](https://github.com/xirtus/Matsynth)
//! simulates how a surface forms and bakes the maps a scan would have come with, so
//! nothing needs the network and a seed gives another town's worth of the same surfaces.
//!
//! What is grown stands in for a scan at the path, the tile size and the normal
//! convention the scan would have had, so the FBX that references it does not change. It
//! is not that scan, and looks simpler up close.
//!
//! Matsynth starts threads, so this crate is not for the browser build.

use std::fmt;
use std::io::Cursor;

use image::codecs::jpeg::JpegEncoder;
use image::{DynamicImage, GrayImage, ImageFormat, Luma, Rgb, RgbImage};
use matsynth::material::Material;
use matsynth::stack::to_image;
use roadgen_carla::materials::Map;

mod recipes;

/// The fewest and the most texels a side can have. Above, a texture takes gigabytes to
/// grow; below, there is nothing to see.
pub const TEXELS: std::ops::RangeInclusive<usize> = 64..=8192;

/// JPEG quality: normals block visibly much below this.
const QUALITY: u8 = 94;

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Error {
    /// No recipe for a material of this name.
    UnknownMaterial(String),
    Texels(usize),
    Format(String),
    Encode(String),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::UnknownMaterial(name) => write!(f, "there is no recipe to grow {name} from"),
            Error::Texels(texels) => write!(
                f,
                "a texture {texels} texels across cannot be grown: from {} to {}",
                TEXELS.start(),
                TEXELS.end()
            ),
            Error::Format(format) => write!(f, "{format} is not a format to write: jpg or png"),
            Error::Encode(error) => write!(f, "the picture could not be written: {error}"),
        }
    }
}

impl std::error::Error for Error {}

/// A grown surface, ready to be written as any of its maps.
#[derive(Debug, Clone)]
pub struct Grown {
    material: Material,
}

/// Grows the surface of the package's material of this name, `texels` across, one repeat
/// covering `metres`. The same seed grows the same surface.
pub fn grow(material: &str, metres: f64, texels: usize, seed: u64) -> Result<Grown, Error> {
    if !TEXELS.contains(&texels) {
        return Err(Error::Texels(texels));
    }
    let (_, recipe) = recipes::RECIPES
        .iter()
        .find(|(name, _)| *name == material)
        .ok_or_else(|| Error::UnknownMaterial(material.to_owned()))?;
    Ok(Grown {
        material: recipe(metres as f32, texels, seed),
    })
}

impl Grown {
    /// One of its maps, as a scan's would be: colour in sRGB, normals in OpenGL's
    /// convention, roughness linear.
    pub fn image(&self, map: Map) -> DynamicImage {
        let n = self.material.n;
        let side = n as u32;
        let at = |x: u32, y: u32| y as usize * n + x as usize;
        let byte = |value: f32| (value.clamp(0.0, 1.0) * 255.0 + 0.5) as u8;
        match map {
            Map::Diffuse => to_image(&self.material.albedo, n, 1).into(),
            Map::Normal => {
                let normals = self.material.normals();
                RgbImage::from_fn(side, side, |x, y| {
                    Rgb(normals[at(x, y)].map(|c| byte(c * 0.5 + 0.5)))
                })
                .into()
            }
            Map::Roughness => GrayImage::from_fn(side, side, |x, y| {
                Luma([byte(self.material.rough.d[at(x, y)])])
            })
            .into(),
        }
    }

    /// One of its maps as a file's bytes; `format` is a manifest's, `jpg` or `png`.
    pub fn encode(&self, map: Map, format: &str) -> Result<Vec<u8>, Error> {
        let mut bytes = Vec::new();
        let image = self.image(map);
        match format {
            "jpg" => image.write_with_encoder(JpegEncoder::new_with_quality(&mut bytes, QUALITY)),
            "png" => image.write_to(&mut Cursor::new(&mut bytes), ImageFormat::Png),
            _ => return Err(Error::Format(format.to_owned())),
        }
        .map_err(|error| Error::Encode(error.to_string()))?;
        Ok(bytes)
    }
}

#[cfg(test)]
mod tests {
    use roadgen_carla::materials::MATERIALS;

    use super::*;

    /// As a package lays the material out.
    fn grown(name: &str, texels: usize, seed: u64) -> Grown {
        let material = MATERIALS.iter().find(|material| material.name == name);
        let metres = material.unwrap().texture.unwrap().scale;
        grow(name, metres, texels, seed).unwrap()
    }

    #[test]
    fn every_material_with_a_picture_has_a_recipe_and_no_other_does() {
        let mut asked: Vec<&str> = MATERIALS
            .iter()
            .filter(|material| material.texture.is_some())
            .map(|material| material.name)
            .collect();
        let mut known: Vec<&str> = recipes::RECIPES.iter().map(|(name, _)| *name).collect();
        asked.sort_unstable();
        known.sort_unstable();
        assert_eq!(asked, known);
    }

    #[test]
    fn a_seed_grows_the_same_surface_again_and_another_seed_another() {
        for (name, _) in recipes::RECIPES {
            let one = grown(name, 128, 1);
            let again = grown(name, 128, 1);
            let other = grown(name, 128, 2);
            for &map in Map::ALL {
                assert_eq!(one.image(map), again.image(map), "{name} {map:?}");
            }
            let colour = |surface: &Grown| surface.image(Map::Diffuse);
            assert_ne!(colour(&one), colour(&other), "{name}");
        }
    }

    #[test]
    fn a_grown_surface_meets_itself_across_its_edges() {
        // Rows either side of the edge differ no more than neighbours inside do.
        for (name, _) in recipes::RECIPES {
            let image = grown(name, 256, 3).image(Map::Diffuse).to_rgb8();
            let side = image.width();
            let step = |a: u32, b: u32, down: bool| -> f64 {
                (0..side)
                    .map(|k| {
                        let pixel = |line| {
                            if down {
                                image.get_pixel(k, line)
                            } else {
                                image.get_pixel(line, k)
                            }
                        };
                        f64::from(pixel(a)[1].abs_diff(pixel(b)[1]))
                    })
                    .sum::<f64>()
                    / f64::from(side)
            };
            for down in [true, false] {
                let most = (0..side - 1)
                    .map(|line| step(line, line + 1, down))
                    .fold(0.0, f64::max);
                let seam = step(side - 1, 0, down);
                assert!(seam <= most * 1.25 + 1.0, "{name}: {seam} against {most}");
            }
        }
    }

    #[test]
    fn bricks_and_tiles_are_red_and_grass_is_green() {
        // A recipe can come out as nothing but mortar or soil and still be a picture.
        let mean = |name: &str| {
            let image = grown(name, 256, 0).image(Map::Diffuse).to_rgb8();
            let mut sum = [0.0; 3];
            for pixel in image.pixels() {
                for (total, channel) in sum.iter_mut().zip(pixel.0) {
                    *total += f64::from(channel);
                }
            }
            sum
        };
        for name in ["M_Building_Brick", "M_Building_RoofTiles"] {
            let [red, green, _] = mean(name);
            assert!(red > green * 1.3, "{name}: {red} against {green}");
        }
        let [red, green, blue] = mean("M_Terrain_Grass");
        assert!(green > red && green > blue * 1.3);
    }

    #[test]
    fn a_file_is_what_the_manifest_said_it_would_be() {
        let surface = grown("M_Road_Asphalt", 64, 0);
        for (format, kind) in [("jpg", ImageFormat::Jpeg), ("png", ImageFormat::Png)] {
            for &map in Map::ALL {
                let bytes = surface.encode(map, format).unwrap();
                assert_eq!(image::guess_format(&bytes).unwrap(), kind);
                assert_eq!(image::load_from_memory(&bytes).unwrap().width(), 64);
            }
        }
        assert_eq!(
            surface.encode(Map::Diffuse, "exr"),
            Err(Error::Format("exr".into()))
        );
    }

    #[test]
    fn what_cannot_be_grown_is_said() {
        assert!(matches!(
            grow("M_Oak", 1.0, 64, 0),
            Err(Error::UnknownMaterial(_))
        ));
        assert!(matches!(
            grow("M_Road_Asphalt", 3.0, 9000, 0),
            Err(Error::Texels(9000))
        ));
    }
}
