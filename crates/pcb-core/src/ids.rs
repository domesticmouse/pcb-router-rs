use std::fmt;

/// Zero-based copper layer identifier ordered from top to bottom of the stackup.
///
/// On standard 2-layer boards, `LayerId(0)` is `F.Cu` and `LayerId(1)` is `B.Cu`.
/// On boards with more than 2 layers (or custom layer IDs), `B.Cu` sits at the
/// last stackup position (`LayerId(count - 1)` on dense stackups); prefer
/// [`crate::Board::top_layer`] and [`crate::Board::bottom_layer`] in stackup-aware logic.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct LayerId(pub u8);

impl LayerId {
    /// Convenience constant for `LayerId(0)` (standard top layer `F.Cu` on 0-based stackups).
    pub const TOP: Self = Self(0);
    /// Convenience constant for `LayerId(1)` (the **2-layer stackup convention** for `B.Cu`).
    ///
    /// On boards with more than 2 layers, `B.Cu` sits at the last layer index
    /// (`LayerId(count - 1)`), not `LayerId::BOTTOM`; use [`crate::Board::bottom_layer`]
    /// for stackup-aware code.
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

/// Unique **Differential Pair** identifier within a `Board`.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct DiffPairId(pub u32);

impl fmt::Display for DiffPairId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "DP{}", self.0)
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
        assert_eq!(format!("{}", DiffPairId(1)), "DP1");
    }
}
