//! From latitude and longitude to the map's metres, and which files an area is in.

use ll2_projection::utmups;
use roadgen_core::geometry::Point3;
use roadgen_core::units::GeoOrigin;

use crate::gml::Position;
use crate::ImportError;

/// UTM metres about an origin, in the origin's zone. JGD2011 is taken for WGS 84.
#[derive(Debug, Clone, Copy)]
pub struct Frame {
    pub origin: GeoOrigin,
    zone: i32,
    x: f64,
    y: f64,
}

impl Frame {
    pub fn about(origin: GeoOrigin) -> Result<Frame, ImportError> {
        let (zone, _, x, y) = utmups::forward(origin.latitude(), origin.longitude())
            .map_err(|error| ImportError::Invalid(error.message().to_owned()))?;
        Ok(Frame { origin, zone, x, y })
    }

    pub fn place(&self, [latitude, longitude, height]: Position) -> Result<Point3, ImportError> {
        let (_, _, x, y) = utmups::forward_into(latitude, longitude, self.zone)
            .map_err(|error| ImportError::Invalid(error.message().to_owned()))?;
        Ok(Point3::new(
            x - self.x,
            y - self.y,
            height - self.origin.altitude(),
        ))
    }
}

/// A rectangle of the globe: south, west, north and east, degrees.
pub type Bounds = [f64; 4];

/// The rectangle that holds a circle of `radius` metres.
pub fn around(latitude: f64, longitude: f64, radius: f64) -> Bounds {
    let north = radius / 110_900.0;
    let east = radius / (111_300.0 * latitude.to_radians().cos().max(0.01));
    [
        latitude - north,
        longitude - east,
        latitude + north,
        longitude + east,
    ]
}

pub fn meet(a: Bounds, b: Bounds) -> bool {
    a[0] <= b[2] && b[0] <= a[2] && a[1] <= b[3] && b[1] <= a[3]
}

pub fn holds(bounds: Bounds, at: Position) -> bool {
    (bounds[0]..=bounds[2]).contains(&at[0]) && (bounds[1]..=bounds[3]).contains(&at[1])
}

/// The rectangle a standard grid square covers (JIS X 0410), from the code a PLATEAU
/// file's name begins with: `533936`, `53393652`. The halves and quarters a longer
/// code goes on to are read as the square they are in.
pub fn square(file_name: &str) -> Option<Bounds> {
    let digits: Vec<f64> = file_name
        .chars()
        .map_while(|c| c.to_digit(10).map(f64::from))
        .collect();
    if digits.len() < 4 {
        return None;
    }
    let mut south = (digits[0] * 10.0 + digits[1]) / 1.5;
    let mut west = digits[2] * 10.0 + digits[3] + 100.0;
    let (mut high, mut wide) = (2.0 / 3.0, 1.0);
    for (pair, parts) in [(4, 8.0), (6, 10.0)] {
        if digits.len() < pair + 2 {
            break;
        }
        high /= parts;
        wide /= parts;
        south += digits[pair] * high;
        west += digits[pair + 1] * wide;
    }
    Some([south, west, south + high, west + wide])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_file_name_says_which_square_it_covers() {
        // Tokyo Teleport station.
        let station = [35.6274, 139.7787, 0.0];
        for name in ["53393652_bldg_6697_op.gml", "533936_tran_6668_op.gml"] {
            assert!(holds(square(name).unwrap(), station), "{name}");
        }
        assert!(!holds(square("53393651_bldg_6697.gml").unwrap(), station));
        assert_eq!(square("roads.gml"), None);
    }
}
