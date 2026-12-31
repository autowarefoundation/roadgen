use std::fmt;

/// Errors raised while reading a city model.
#[derive(Debug, Clone, PartialEq)]
pub enum ImportError {
    /// A document is not CityGML the reader understands.
    Parse(String),
    /// Positions in a reference system other than latitude, longitude and height.
    ReferenceSystem(String),
    /// Nothing that was asked for is in the documents, or in the area.
    Empty(String),
    /// The area is too large to lay on a grid.
    TooLarge {
        width: f64,
        height: f64,
    },
    /// An option, or a position, that cannot be used.
    Invalid(String),
    Io(String),
}

impl ImportError {
    pub(crate) fn invalid(error: impl fmt::Display) -> Self {
        ImportError::Invalid(error.to_string())
    }
}

impl fmt::Display for ImportError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ImportError::Parse(detail) => write!(f, "{detail}"),
            ImportError::ReferenceSystem(name) => write!(
                f,
                "positions are in {name}; the reader takes latitude, longitude and height \
                 (EPSG:6697), which is what PLATEAU publishes"
            ),
            ImportError::Empty(detail) => write!(f, "{detail}"),
            ImportError::TooLarge { width, height } => write!(
                f,
                "{:.1} km by {:.1} km is too much road to read at once: give an area, or a \
                 coarser resolution",
                width / 1000.0,
                height / 1000.0
            ),
            ImportError::Invalid(detail) | ImportError::Io(detail) => write!(f, "{detail}"),
        }
    }
}

impl std::error::Error for ImportError {}
