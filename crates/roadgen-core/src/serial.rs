//! Types that promise something about what they hold, serialized as their fields and
//! deserialized only through what makes them: a file cannot say what a program could not.

/// `Serialize` as the type's fields, and `Deserialize` as its fields put through `$new`,
/// which refuses what it always does. The type derives both with `serde(remote = "Self")`,
/// which writes them as plain functions of it.
macro_rules! checked {
    ($type:ty, $new:expr) => {
        #[cfg(feature = "serde")]
        impl serde::Serialize for $type {
            fn serialize<S: serde::Serializer>(&self, to: S) -> Result<S::Ok, S::Error> {
                Self::serialize(self, to)
            }
        }

        #[cfg(feature = "serde")]
        impl<'de> serde::Deserialize<'de> for $type {
            fn deserialize<D: serde::Deserializer<'de>>(from: D) -> Result<Self, D::Error> {
                let new: fn(Self) -> Result<Self, _> = $new;
                new(Self::deserialize(from)?).map_err(serde::de::Error::custom)
            }
        }
    };
}

pub(crate) use checked;
