//! How a map is drawn in three dimensions, where that is a choice and not a fact of the
//! road: how high a kerb is that nobody measured, how wide a line is painted, how far the
//! land goes on, and whether the town and the lights are there at all.
//!
//! And what it looks like, which is [`crate::look`]'s.
//!
//! It is part of the map, so that there is one answer. Whatever makes a surface of a map —
//! a scene in Blender, a package for CARLA, a point cloud — reads it here and takes none of
//! it as a setting of its own, and a map that is written down and read again is drawn as it
//! was.

use crate::look::{self, Environment, Looks, Overlay};

/// How the map is drawn, wherever it is.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(default)
)]
pub struct SceneSettings {
    pub surface: SurfaceConfig,
    /// Whether the generated buildings are drawn.
    pub buildings: bool,
    /// Whether traffic lights and signs are.
    pub furniture: bool,
    /// The surfaces that are to look otherwise than they would.
    pub looks: Looks,
    /// The pictures laid over them, each over those before it.
    pub overlays: Vec<Overlay>,
    /// The sky, the light and the air.
    pub environment: Environment,
}

impl SceneSettings {
    /// Whether what is drawn has the same shape, whatever it looks like.
    pub fn has_the_shape_of(&self, other: &SceneSettings) -> bool {
        (self.surface, self.buildings, self.furniture)
            == (other.surface, other.buildings, other.furniture)
    }

    /// What is wrong with it, by the name of each part that is.
    pub fn problems(&self) -> Vec<(String, String)> {
        let lengths = self.surface.problems().into_iter();
        let mut out: Vec<_> = lengths
            .map(|(name, said)| (name.to_owned(), said))
            .collect();
        out.extend(look::problems(
            &self.looks,
            &self.overlays,
            &self.environment,
        ));
        out
    }
}

impl Default for SceneSettings {
    fn default() -> Self {
        SceneSettings {
            surface: SurfaceConfig::default(),
            buildings: true,
            furniture: true,
            looks: Looks::new(),
            overlays: Vec::new(),
            environment: Environment::default(),
        }
    }
}

/// How a road network is turned into a surface. Every distance is in metres.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SurfaceConfig {
    /// How far a pavement stands above the road beside it. The face between them is
    /// the kerb.
    pub kerb_height: f64,
    /// How much of the road surface at the foot of a kerb is gutter rather than
    /// carriageway. Zero leaves the carriageway whole and writes no gutter mesh.
    pub gutter_width: f64,
    /// How wide a painted line is.
    pub marking_width: f64,
    /// How far above the road surface the paint sits, so that it does not fight the
    /// surface for the same depth value.
    pub marking_rise: f64,
    /// A broken line's painted length, and then the gap after it.
    pub dash_on: f64,
    pub dash_off: f64,
    /// How far out from a road's edge the land slopes down to the ground's height:
    /// the verge. Zero puts the ground's own vertices right up against the road.
    pub verge_width: f64,
    /// How far past the road network the land is written, metres, at the roads'
    /// own heights, for a lidar to reach and a vehicle to land on beyond the verge.
    /// Zero writes no land past the verges; see `roadgen_carla::terrain`.
    pub ground_extent: f64,
    /// How far apart the land's vertices are past the verges.
    pub ground_cell: f64,
    /// Whether the ground's grid is at whole cells from the origin, rather than from the
    /// corner of whatever is on the map: an edit that widens the map then moves none of
    /// the ground that was there.
    pub ground_fixed: bool,
    /// How far apart the road surface's vertices are where a surface feature
    /// displaces it, along the road and across it, at most: a feature finer than
    /// this is sampled at its own resolution instead.
    pub relief_cell: f64,
    /// A zebra crossing's bar, across the road, and then the gap after it.
    pub crosswalk_bar: f64,
    pub crosswalk_gap: f64,
    /// How deep a stop line is painted, along the road.
    pub stop_line_depth: f64,
}

impl Default for SurfaceConfig {
    fn default() -> Self {
        SurfaceConfig {
            kerb_height: 0.15,
            gutter_width: 0.3,
            marking_width: 0.15,
            // A centimetre. Enough to win the depth test at any range a simulated
            // camera looks from, little enough that a wheel does not climb it.
            marking_rise: 0.01,
            dash_on: 3.0,
            dash_off: 6.0,
            verge_width: 8.0,
            // A long-range lidar sees about 200 m; a hundred and fifty of ground
            // past the last road keeps every return it makes on something.
            ground_extent: 150.0,
            ground_cell: 10.0,
            ground_fixed: false,
            relief_cell: 0.1,
            crosswalk_bar: 0.5,
            crosswalk_gap: 0.5,
            stop_line_depth: 0.45,
        }
    }
}

impl SurfaceConfig {
    /// Every length there is, by its name.
    pub fn lengths(&self) -> [(&'static str, f64); 13] {
        [
            ("kerb_height", self.kerb_height),
            ("gutter_width", self.gutter_width),
            ("marking_width", self.marking_width),
            ("marking_rise", self.marking_rise),
            ("dash_on", self.dash_on),
            ("dash_off", self.dash_off),
            ("crosswalk_bar", self.crosswalk_bar),
            ("crosswalk_gap", self.crosswalk_gap),
            ("stop_line_depth", self.stop_line_depth),
            ("verge_width", self.verge_width),
            ("ground_extent", self.ground_extent),
            ("ground_cell", self.ground_cell),
            ("relief_cell", self.relief_cell),
        ]
    }

    /// What is wrong with it, by the name of each length that is.
    pub fn problems(&self) -> Vec<(&'static str, String)> {
        let lengths = self.lengths().into_iter();
        lengths
            .filter_map(|(name, value)| {
                // The cells are divided by, and nothing here is a length below zero.
                let least = if name.ends_with("_cell") { 1e-3 } else { 0.0 };
                (!value.is_finite() || value < least).then(|| {
                    let said =
                        format!("{name} is a length in metres of at least {least}, not {value}");
                    (name, said)
                })
            })
            .collect()
    }
}
