//! The textures of a CARLA package, grown.

use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict};

use roadgen_carla::materials::Map;

use crate::value_error;

/// Every map of a package's material, grown to cover `metres`, by the key a manifest
/// lists it under, each a file's bytes in `format`.
#[pyfunction]
pub fn _grow_texture<'py>(
    py: Python<'py>,
    material: &str,
    metres: f64,
    texels: usize,
    seed: u64,
    format: &str,
) -> PyResult<Bound<'py, PyDict>> {
    let files = py
        .detach(|| {
            let grown = roadgen_matsynth::grow(material, metres, texels, seed)?;
            Map::ALL
                .iter()
                .map(|&map| Ok((map.api_key(), grown.encode(map, format)?)))
                .collect::<Result<Vec<_>, roadgen_matsynth::Error>>()
        })
        .map_err(value_error)?;
    let out = PyDict::new(py);
    for (map, bytes) in files {
        out.set_item(map, PyBytes::new(py, &bytes))?;
    }
    Ok(out)
}
