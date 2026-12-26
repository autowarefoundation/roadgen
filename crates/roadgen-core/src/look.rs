//! What a map looks like, where that is no shape: the surfaces that are to look otherwise
//! than they would, the pictures laid over them, and the sky and the light it all stands in.
//!
//! None of it changes a triangle. A picture is named as an asset's file is, from the folder
//! the assets are kept in, or by a path of its own.

use std::collections::BTreeMap;

use crate::semantics::SemanticClass;

/// The pictures a surface is made of, each a file's name.
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(default)
)]
pub struct Pictures {
    pub color: Option<String>,
    pub normal: Option<String>,
    pub roughness: Option<String>,
    pub metallic: Option<String>,
    pub emission: Option<String>,
    pub opacity: Option<String>,
}

impl Pictures {
    /// Those there are, by what they are of.
    pub fn iter(&self) -> impl Iterator<Item = (&'static str, &str)> {
        [
            ("color", &self.color),
            ("normal", &self.normal),
            ("roughness", &self.roughness),
            ("metallic", &self.metallic),
            ("emission", &self.emission),
            ("opacity", &self.opacity),
        ]
        .into_iter()
        .filter_map(|(kind, file)| Some((kind, file.as_deref()?)))
    }

    /// The files' names, to be changed.
    pub fn files_mut(&mut self) -> impl Iterator<Item = &mut String> {
        [
            &mut self.color,
            &mut self.normal,
            &mut self.roughness,
            &mut self.metallic,
            &mut self.emission,
            &mut self.opacity,
        ]
        .into_iter()
        .flatten()
    }

    pub fn is_empty(&self) -> bool {
        self.iter().next().is_none()
    }
}

/// What a surface looks like. What is not said is as it would be without it.
#[derive(Debug, Clone, Default, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(default)
)]
pub struct Look {
    /// Linear RGB. A stated colour is the colour, and no picture's; so the numbers after it.
    pub color: Option<[f64; 3]>,
    pub roughness: Option<f64>,
    pub metallic: Option<f64>,
    /// How many times as large its pictures are laid as they would be.
    pub uv_scale: Option<f64>,
    pub pictures: Pictures,
}

/// The looks, by what each is of: a material's name, a semantic class's, or the ID of an
/// element or an asset. Where several are of one surface the later of those kinds wins.
pub type Looks = BTreeMap<String, Look>;

/// A picture laid on the ground from above, or on a wall from in front.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Overlay {
    pub id: String,
    pub pictures: Pictures,
    /// Its middle in plan, and its height. Without one it is on whatever is there, at any.
    pub position: [f64; 2],
    pub height: Option<f64>,
    /// Its width and its height, metres.
    pub size: [f64; 2],
    /// Where the top of one that is laid down points, radians anticlockwise from east.
    pub heading: f64,
    /// Which way what it is on faces, for one that is not laid down.
    pub normal: Option<[f64; 3]>,
    pub opacity: f64,
    pub roughness: Option<f64>,
    /// The classes it is on: whatever is walked or driven on if it does not say.
    pub classes: Option<Vec<SemanticClass>>,
    /// The elements it is on instead.
    pub elements: Option<Vec<String>>,
    /// How far over and under its middle it reaches, when that has a height.
    pub reach: f64,
}

/// What is walked or driven on, which an overlay is on when it does not say.
pub const GROUND: [SemanticClass; 6] = [
    SemanticClass::Road,
    SemanticClass::RoadMarking,
    SemanticClass::Sidewalk,
    SemanticClass::Gutter,
    SemanticClass::Curb,
    SemanticClass::Terrain,
];

impl Overlay {
    /// Its right, its up and the way out of it, each a metre long.
    pub fn axes(&self) -> [[f64; 3]; 3] {
        let ahead = [self.heading.cos(), self.heading.sin(), 0.0];
        let Some(normal) = self.normal else {
            return [[ahead[1], -ahead[0], 0.0], ahead, [0.0, 0.0, 1.0]];
        };
        let normal = unit(normal);
        let up = match normal[2].abs() > 0.5f64.sqrt() {
            true => ahead,
            false => [0.0, 0.0, 1.0],
        };
        let along: f64 = up.iter().zip(normal).map(|(a, b)| a * b).sum();
        let up = unit([0, 1, 2].map(|k| up[k] - along * normal[k]));
        let across = |i: usize, j: usize| up[i] * normal[j] - up[j] * normal[i];
        [[across(1, 2), across(2, 0), across(0, 1)], up, normal]
    }
}

fn unit(vector: [f64; 3]) -> [f64; 3] {
    let length = vector.iter().map(|part| part * part).sum::<f64>().sqrt();
    vector.map(|part| part / length)
}

/// The picture that is all round a scene.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(untagged)
)]
pub enum Skybox {
    /// One in the equirectangular projection, or a `.blend` whose world it is.
    Round(String),
    /// The faces of a cube: +x, -x, +y, -y, +z and -z of the map.
    Cube([String; 6]),
}

impl Skybox {
    pub fn files(&self) -> &[String] {
        match self {
            Skybox::Round(file) => std::slice::from_ref(file),
            Skybox::Cube(files) => files,
        }
    }
}

/// How the light that is lost in the air is drawn.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(rename_all = "lowercase")
)]
pub enum Fog {
    /// Over the finished picture, by its depth.
    #[default]
    Depth,
    /// As air that takes light and throws it on.
    Volume,
}

/// The sky, the light and the air. Angles are degrees, and an azimuth is a compass's:
/// clockwise from north. Colours are linear RGB. The default is a clear day.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(default, deny_unknown_fields)
)]
pub struct Environment {
    /// The picture that is seen, and none for a drawn sky.
    pub skybox: Option<Skybox>,
    /// Turns the sky clockwise seen from above.
    pub rotation_deg: f64,
    /// The drawn sky's colours, and how much of it is cloud, from 0 to 1.
    pub zenith: [f64; 3],
    pub horizon: [f64; 3],
    pub ground: [f64; 3],
    pub cloudiness: f64,
    /// Another picture that lights the scene and is not seen, turned as the sky is unless
    /// it says otherwise.
    pub hdri: Option<Skybox>,
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub hdri_rotation_deg: Option<f64>,
    /// How bright the sky is to a camera, and how strongly it lights the scene.
    pub background_strength: f64,
    pub ambient_strength: f64,
    /// Whether there is a sun; where, its strength in W/m2, its colour, and how wide it is
    /// seen to be.
    pub sun: bool,
    pub sun_azimuth_deg: f64,
    pub sun_elevation_deg: f64,
    pub sun_strength: f64,
    pub sun_color: [f64; 3],
    pub sun_angle_deg: f64,
    /// The kelvins of a glowing body whose colour it has besides.
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub sun_temperature_k: Option<f64>,
    /// Stops.
    pub exposure: f64,
    /// How light becomes the numbers of a picture: Blender's name of the view, the gamma
    /// after it, and the kelvins of the light that is to look white.
    pub view_transform: String,
    pub gamma: f64,
    pub white_balance_k: f64,
    /// The share of the light lost in a metre, what is seen instead, and how it is drawn:
    /// up to a height over the lowest ground, thrown on ahead from -1 to 1.
    pub fog_density: f64,
    pub fog_color: [f64; 3],
    pub fog: Fog,
    pub fog_height: f64,
    pub fog_anisotropy: f64,
}

impl Default for Environment {
    fn default() -> Self {
        Environment {
            skybox: None,
            rotation_deg: 0.0,
            zenith: [0.10, 0.24, 0.62],
            horizon: [0.55, 0.70, 0.90],
            ground: [0.22, 0.21, 0.20],
            cloudiness: 0.0,
            hdri: None,
            hdri_rotation_deg: None,
            background_strength: 1.0,
            ambient_strength: 1.0,
            sun: true,
            sun_azimuth_deg: 180.0,
            sun_elevation_deg: 45.0,
            sun_strength: 3.0,
            sun_color: [1.0, 0.96, 0.90],
            sun_angle_deg: 0.53,
            sun_temperature_k: None,
            exposure: 0.0,
            view_transform: "Standard".to_owned(),
            gamma: 1.0,
            white_balance_k: 6500.0,
            fog_density: 0.0,
            fog_color: [0.70, 0.74, 0.78],
            fog: Fog::Depth,
            fog_height: 120.0,
            fog_anisotropy: 0.5,
        }
    }
}

impl Environment {
    /// Every number there is, by its name.
    fn numbers(&self) -> Vec<(&'static str, f64)> {
        let colors = [
            ("zenith", self.zenith),
            ("horizon", self.horizon),
            ("ground", self.ground),
            ("sun_color", self.sun_color),
            ("fog_color", self.fog_color),
        ];
        let colors = colors.into_iter();
        colors
            .flat_map(|(name, color)| color.map(|part| (name, part)))
            .chain([
                ("rotation_deg", self.rotation_deg),
                ("cloudiness", self.cloudiness),
                ("background_strength", self.background_strength),
                ("ambient_strength", self.ambient_strength),
                ("sun_azimuth_deg", self.sun_azimuth_deg),
                ("sun_elevation_deg", self.sun_elevation_deg),
                ("sun_strength", self.sun_strength),
                ("sun_angle_deg", self.sun_angle_deg),
                ("exposure", self.exposure),
                ("gamma", self.gamma),
                ("white_balance_k", self.white_balance_k),
                ("fog_density", self.fog_density),
                ("fog_height", self.fog_height),
                ("fog_anisotropy", self.fog_anisotropy),
            ])
            .chain(self.hdri_rotation_deg.map(|v| ("hdri_rotation_deg", v)))
            .chain(self.sun_temperature_k.map(|v| ("sun_temperature_k", v)))
            .collect()
    }
}

/// What is wrong with the looks, the overlays and the sky, each with what it is of.
pub(crate) fn problems(
    looks: &Looks,
    overlays: &[Overlay],
    environment: &Environment,
) -> Vec<(String, String)> {
    let mut out = Vec::new();
    for (target, look) in looks {
        let numbers = [look.roughness, look.metallic, look.uv_scale];
        let numbers = numbers
            .into_iter()
            .flatten()
            .chain(look.color.into_iter().flatten());
        if !numbers.into_iter().all(|v| v.is_finite() && v >= 0.0) || look.uv_scale == Some(0.0) {
            out.push((
                format!("look/{target}"),
                "its colour, roughness, metal and scale are numbers from zero up".to_owned(),
            ));
        }
    }
    let mut seen = std::collections::HashSet::new();
    for overlay in overlays {
        let mut wrong = |said: &str| out.push((format!("overlay/{}", overlay.id), said.to_owned()));
        if !seen.insert(overlay.id.as_str()) {
            wrong("two overlays have this ID");
        }
        if overlay.pictures.is_empty() {
            wrong("an overlay has a picture");
        }
        let place = overlay.position.iter().chain(&overlay.height);
        if !place.chain(&overlay.size).all(|v| v.is_finite())
            || overlay.size.iter().any(|&side| side <= 0.0)
        {
            wrong("an overlay has a position and a width and a height");
        }
        let numbers = [overlay.heading, overlay.opacity, overlay.reach];
        if !numbers
            .iter()
            .chain(&overlay.roughness)
            .all(|v| v.is_finite())
        {
            wrong("its heading, opacity, roughness and reach are numbers");
        }
        if let Some(normal) = overlay.normal {
            let length: f64 = normal.iter().map(|part| part * part).sum();
            if overlay.height.is_none() || !(length.is_finite() && length > 1e-24) {
                wrong("an overlay with a normal has a position (x, y, z)");
            }
        }
    }
    for (name, value) in environment.numbers() {
        let (least, most) = match name {
            "cloudiness" => (0.0, 1.0),
            "sun_elevation_deg" => (-90.0, 90.0),
            "fog_anisotropy" => (-1.0, 1.0),
            "sun_temperature_k" | "white_balance_k" => (1000.0, 40000.0),
            "rotation_deg" | "hdri_rotation_deg" | "sun_azimuth_deg" | "exposure" => {
                (f64::MIN, f64::MAX)
            }
            _ => (0.0, f64::MAX),
        };
        if !(least..=most).contains(&value) {
            let said = format!("{name} is {value}");
            out.push((format!("environment/{name}"), said));
        }
    }
    out
}
