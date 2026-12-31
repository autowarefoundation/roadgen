//! Where a signal stands, where the document says so by nothing else.
//!
//! A light applies at its stop line, so the line's `s` is its `<signal>`'s, and one that
//! stands over its road a little way from there would be read back over the line. A
//! `<positionInertial>` would say where it is, but would keep CARLA from moving the light
//! it spawns there off the lane. So it is a `<userData>` of the signal, code
//! [`STANDS_CODE`]: the middle of its lower edge in the document's inertial frame, and the
//! way it looks in radians — `x=12.345;y=-6.789;z=5.2;hdg=1.571`. A reader that does not
//! know it has the light at its line, as the rest of the element says.

use opendrive::core::user_data::UserData;

use roadgen_core::geometry::Point3;

/// The `<userData>` code the place of a signal is written under.
pub const STANDS_CODE: &str = "standsAt";

pub(crate) fn to_user_data(at: Point3, heading: f64) -> UserData {
    let value = format!("x={:.9};y={:.9};z={:.9};hdg={heading:.9}", at.x, at.y, at.z);
    crate::user_data(STANDS_CODE, value)
}

/// Where a signal's `<userData>` says it stands and which way it looks, if it does.
pub(crate) fn from_user_data(user_data: &[UserData]) -> Option<(Point3, f64)> {
    let entry = user_data.iter().find(|entry| entry.code == STANDS_CODE)?;
    let mut held = [None; 4];
    for pair in entry.value.as_deref()?.split(';') {
        let (key, value) = pair.split_once('=')?;
        let at = ["x", "y", "z", "hdg"]
            .iter()
            .position(|known| *known == key.trim());
        if let Some(at) = at {
            held[at] = value.trim().parse().ok().filter(|it: &f64| it.is_finite());
        }
    }
    let [x, y, z, heading] = held;
    Some((Point3::new(x?, y?, z?), heading?))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn where_a_signal_stands_reads_back_and_nonsense_does_not() {
        let at = Point3::new(1.5, -2.25, 5.125);
        assert_eq!(from_user_data(&[to_user_data(at, -0.5)]), Some((at, -0.5)));
        for value in ["x=1;y=2;z=3", "x=1;y=2;z=inf;hdg=0", "here"] {
            let entry = crate::user_data(STANDS_CODE, value.to_owned());
            assert_eq!(from_user_data(&[entry]), None);
        }
    }
}
