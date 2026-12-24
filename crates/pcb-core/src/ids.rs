use std::fmt;

/// Zero-based copper layer identifier (`0` = Top / F.Cu, `1` = Bottom / B.Cu, ...).
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct LayerId(pub u8);

impl LayerId {
    pub const TOP: Self = Self(0);
    pub const BOTTOM: Self = Self(1);
}

impl fmt::Display for LayerId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "L{}", self.0)
    }
}

/// Electrical net identifier.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct NetId(pub u32);

impl fmt::Display for NetId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "N{}", self.0)
    }
}

/// Unique pad identifier within a `Board`.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct PadId(pub u32);

impl fmt::Display for PadId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "P{}", self.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn id_display_formats_prefix_and_index() {
        assert_eq!(format!("{}", LayerId::TOP), "L0");
        assert_eq!(format!("{}", LayerId(3)), "L3");
        assert_eq!(format!("{}", NetId(42)), "N42");
        assert_eq!(format!("{}", PadId(7)), "P7");
    }
}
