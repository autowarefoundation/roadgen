//! What a city model says that is no part of a road network, kept to make the map again
//! from other roads than were read.

use roadgen_core::builder::MapBuilder;
use roadgen_core::structure::RoadSpan;
use roadgen_core::terrain::Tin;
use roadgen_core::trace::Trace;
use roadgen_core::validation::UnvalidatedMap;

use crate::{bed, bridge, things, ImportError, Notes};

/// The land as it was surveyed and where the model says there are bridges. With the
/// builder of its roads and buildings this is all a map that was read is made from: the
/// land is brought to the roads, and they are given their bridges, only then, so that
/// roads that are changed have a land and bridges that fit them.
#[derive(Debug, Clone, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(try_from = "Written", into = "Written"))]
pub struct Surroundings {
    pub(crate) land: Option<Tin>,
    /// Where the model says a road is on a bridge.
    pub(crate) said: Vec<RoadSpan>,
}

impl Surroundings {
    /// Whether the model had the land. A map states its land once, so one that is made
    /// here can be given no other.
    pub fn has_land(&self) -> bool {
        self.land.is_some()
    }

    /// The map of these roads and buildings in this place, not yet validated, and what
    /// was decided in making it.
    pub fn make(&self, builder: MapBuilder) -> Result<(UnvalidatedMap, Vec<String>), ImportError> {
        let mut notes = Notes::default();
        let map = self.finish(builder, &mut notes, &mut Trace::imported("citygml"))?;
        Ok((map, notes.0))
    }

    pub(crate) fn finish(
        &self,
        builder: MapBuilder,
        notes: &mut Notes,
        trace: &mut Trace,
    ) -> Result<UnvalidatedMap, ImportError> {
        let mut map = builder.finish().map_err(ImportError::invalid)?;
        let locator = self.land.as_ref().map(Tin::locator);
        let wanted = bridge::wanted(map.as_map(), locator.as_ref(), &self.said);
        if let Some(tin) = self.land.clone() {
            let tin = bed::bed(tin, map.as_map(), &wanted, notes)?;
            things::put_land(map.as_map_mut(), tin, "dem", trace);
        }
        Ok(bridge::bridges(map, wanted, notes))
    }
}

/// As it is in a file: the land as its points and the triangles over them.
#[cfg(feature = "serde")]
#[derive(serde::Serialize, serde::Deserialize)]
struct Written {
    #[allow(clippy::type_complexity)]
    land: Option<(Vec<roadgen_core::geometry::Point3>, Vec<[u32; 3]>)>,
    said: Vec<RoadSpan>,
}

#[cfg(feature = "serde")]
impl From<Surroundings> for Written {
    fn from(held: Surroundings) -> Self {
        Written {
            land: (held.land).map(|tin| (tin.nodes().to_vec(), tin.triangles().to_vec())),
            said: held.said,
        }
    }
}

#[cfg(feature = "serde")]
impl TryFrom<Written> for Surroundings {
    type Error = roadgen_core::terrain::TinError;

    fn try_from(held: Written) -> Result<Self, Self::Error> {
        let land = (held.land).map(|(nodes, triangles)| Tin::new(nodes, triangles));
        Ok(Surroundings {
            land: land.transpose()?,
            said: held.said,
        })
    }
}
