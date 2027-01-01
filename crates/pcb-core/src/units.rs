use std::fmt;
use std::ops::{Add, AddAssign, Div, Mul, Neg, Sub, SubAssign};

/// Canonical length unit: integer nanometers (`1_000_000 nm == 1 mm`).
///
/// Using fixed-point integer nanometers avoids floating-point drift across
/// routing engines, geometric DRC checks, and EDA interchange formats (KiCad,
/// Specctra DSN/SES), while converting cleanly across FFI boundaries (PyO3).
///
/// # Examples
///
/// ```
/// use pcb_core::Nm;
///
/// let trace_width = Nm::from_mm(0.25);
/// assert_eq!(trace_width.as_nm(), 250_000);
/// assert!((trace_width.as_mm() - 0.25).abs() < 1e-12);
/// assert_eq!(Nm::from_nm(1_000_000), Nm::from_mm(1.0));
/// ```
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Nm(pub i64);

impl Nm {
    /// Zero length (`0 nm`).
    pub const ZERO: Self = Self(0);
    /// Number of nanometers in one micrometer (`1_000`).
    pub const NM_PER_UM: i64 = 1_000;
    /// Number of nanometers in one millimeter (`1_000_000`).
    pub const NM_PER_MM: i64 = 1_000_000;
    /// Number of nanometers in one mil (`25_400`).
    pub const NM_PER_MIL: i64 = 25_400;

    /// Construct from integer nanometers.
    #[inline]
    pub const fn from_nm(nm: i64) -> Self {
        Self(nm)
    }

    /// Construct from integer micrometers (saturating on `i64` overflow).
    #[inline]
    pub const fn from_um(um: i64) -> Self {
        Self(um.saturating_mul(Self::NM_PER_UM))
    }

    /// Construct from millimeters (rounded to the nearest nanometer).
    #[inline]
    pub fn from_mm(mm: f64) -> Self {
        Self((mm * Self::NM_PER_MM as f64).round() as i64)
    }

    /// Construct from mils (thousandths of an inch, rounded to nearest nm).
    #[inline]
    pub fn from_mils(mils: f64) -> Self {
        Self((mils * Self::NM_PER_MIL as f64).round() as i64)
    }

    /// Return raw nanometer count.
    #[inline]
    pub const fn as_nm(self) -> i64 {
        self.0
    }

    /// Convert to millimeters as `f64`.
    #[inline]
    pub fn as_mm(self) -> f64 {
        self.0 as f64 / Self::NM_PER_MM as f64
    }

    /// Absolute value (saturating on `i64::MIN`).
    #[inline]
    pub const fn abs(self) -> Self {
        Self(self.0.saturating_abs())
    }

    /// Half of this length (integer division toward zero).
    #[inline]
    pub const fn half(self) -> Self {
        Self(self.0 / 2)
    }

    /// Half of this length, rounding toward `+∞` (`ceil(self / 2)`).
    ///
    /// Overflow-free across all `i64` values (`Nm(0) -> Nm(0)`, `Nm(1) -> Nm(1)`,
    /// `Nm(2) -> Nm(1)`, `Nm(3) -> Nm(2)`, `Nm(-1) -> Nm(0)`, `Nm(-3) -> Nm(-1)`).
    #[inline]
    pub const fn half_ceil(self) -> Self {
        let q = self.0 / 2;
        let r = self.0 % 2;
        Self(if r > 0 { q + 1 } else { q })
    }

    /// Half of this length in nanometers as `f64` (without integer truncation).
    #[inline]
    pub fn half_f64(self) -> f64 {
        self.0 as f64 / 2.0
    }
}

/// Safe `ceil(v / 2)` for non-negative nanometer dimensions (`0` for `v <= 0`), without
/// overflowing `i64::MAX`.
///
/// # Examples
///
/// ```
/// use pcb_core::ceil_half_i64;
///
/// assert_eq!(ceil_half_i64(-5), 0);
/// assert_eq!(ceil_half_i64(0), 0);
/// assert_eq!(ceil_half_i64(1), 1);
/// assert_eq!(ceil_half_i64(100_001), 50_001);
/// assert_eq!(ceil_half_i64(i64::MAX), 4_611_686_018_427_387_904);
/// ```
#[inline]
pub const fn ceil_half_i64(v: i64) -> i64 {
    if v <= 0 { 0 } else { v / 2 + (v % 2) }
}

impl fmt::Display for Nm {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:.4}mm", self.as_mm())
    }
}

impl Add for Nm {
    type Output = Self;
    #[inline]
    fn add(self, rhs: Self) -> Self::Output {
        Self(self.0 + rhs.0)
    }
}

impl AddAssign for Nm {
    #[inline]
    fn add_assign(&mut self, rhs: Self) {
        self.0 += rhs.0;
    }
}

impl Sub for Nm {
    type Output = Self;
    #[inline]
    fn sub(self, rhs: Self) -> Self::Output {
        Self(self.0 - rhs.0)
    }
}

impl SubAssign for Nm {
    #[inline]
    fn sub_assign(&mut self, rhs: Self) {
        self.0 -= rhs.0;
    }
}

impl Neg for Nm {
    type Output = Self;
    #[inline]
    fn neg(self) -> Self::Output {
        Self(-self.0)
    }
}

impl Mul<i64> for Nm {
    type Output = Self;
    #[inline]
    fn mul(self, rhs: i64) -> Self::Output {
        Self(self.0 * rhs)
    }
}

impl Div<i64> for Nm {
    type Output = Self;
    #[inline]
    fn div(self, rhs: i64) -> Self::Output {
        Self(self.0 / rhs)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unit_conversions_are_exact() {
        assert_eq!(Nm::from_mm(1.0), Nm(1_000_000));
        assert_eq!(Nm::from_mm(0.25), Nm(250_000));
        assert_eq!(Nm::from_um(50), Nm(50_000));
        assert_eq!(Nm::from_mils(10.0), Nm(254_000));
        assert!((Nm(250_000).as_mm() - 0.25).abs() < 1e-12);
        assert_eq!(Nm(101).half_f64(), 50.5);
        assert_eq!(Nm(-101).half_f64(), -50.5);
    }

    #[test]
    fn nm_arithmetic_half_and_display() {
        assert_eq!(Nm(10).half(), Nm(5));
        assert_eq!(Nm(11).half(), Nm(5));
        assert_eq!(format!("{}", Nm::from_mm(1.25)), "1.2500mm");

        assert_eq!(Nm(10) + Nm(3), Nm(13));
        assert_eq!(Nm(10) - Nm(3), Nm(7));
        assert_eq!(-Nm(7), Nm(-7));
        assert_eq!(Nm(6) * 4, Nm(24));
        assert_eq!(Nm(25) / 4, Nm(6));

        let mut x = Nm(10);
        x += Nm(3);
        assert_eq!(x, Nm(13));
        x -= Nm(4);
        assert_eq!(x, Nm(9));
    }

    #[test]
    fn nm_half_ceil_rounds_toward_positive_infinity_without_overflow() {
        assert_eq!(Nm(0).half_ceil(), Nm(0));
        assert_eq!(Nm(1).half_ceil(), Nm(1));
        assert_eq!(Nm(2).half_ceil(), Nm(1));
        assert_eq!(Nm(3).half_ceil(), Nm(2));
        assert_eq!(Nm(100).half_ceil(), Nm(50));
        assert_eq!(Nm(101).half_ceil(), Nm(51));
        assert_eq!(Nm(-1).half_ceil(), Nm(0));
        assert_eq!(Nm(-2).half_ceil(), Nm(-1));
        assert_eq!(Nm(-3).half_ceil(), Nm(-1));
        assert_eq!(Nm(i64::MAX).half_ceil(), Nm(4_611_686_018_427_387_904));
        assert_eq!(Nm(i64::MIN).half_ceil(), Nm(-4_611_686_018_427_387_904));
    }

    #[test]
    fn nm_from_um_and_abs_saturate_at_i64_extremes() {
        assert_eq!(Nm::from_um(i64::MAX), Nm(i64::MAX));
        assert_eq!(Nm::from_um(i64::MIN), Nm(i64::MIN));
        assert_eq!(Nm(i64::MIN).abs(), Nm(i64::MAX));
        assert_eq!(Nm(i64::MAX).abs(), Nm(i64::MAX));
        assert_eq!(Nm(-42).abs(), Nm(42));
    }

    #[test]
    fn ceil_half_i64_handles_negative_zero_odd_even_and_max() {
        assert_eq!(ceil_half_i64(i64::MIN), 0);
        assert_eq!(ceil_half_i64(-1), 0);
        assert_eq!(ceil_half_i64(0), 0);
        assert_eq!(ceil_half_i64(1), 1);
        assert_eq!(ceil_half_i64(2), 1);
        assert_eq!(ceil_half_i64(3), 2);
        assert_eq!(ceil_half_i64(100_000), 50_000);
        assert_eq!(ceil_half_i64(100_001), 50_001);
        assert_eq!(ceil_half_i64(i64::MAX), 4_611_686_018_427_387_904);
    }
}
