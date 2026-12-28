//! Zero-dependency monotonic telemetry timer for native and `wasm32` targets.
//!
//! On native targets, [`ElapsedTimer`] wraps [`std::time::Instant`]. On `wasm32`,
//! `std::time::Instant::now()` traps at runtime; instead, hosts register a wall-clock
//! millisecond callback (such as `performance.now()`) via [`register_wasm_clock`].
//! If no callback is registered on `wasm32`, [`ElapsedTimer`] safely returns
//! [`Duration::ZERO`].

use std::time::Duration;

#[cfg(not(target_arch = "wasm32"))]
use std::time::Instant;

#[cfg(target_arch = "wasm32")]
use std::sync::OnceLock;

#[cfg(target_arch = "wasm32")]
static WASM_CLOCK_MS: OnceLock<fn() -> f64> = OnceLock::new();

/// Register the `wasm32` wall-clock millisecond source (for example, `performance.now()`).
///
/// Only the first registration takes effect; subsequent calls are ignored.
#[cfg(target_arch = "wasm32")]
pub fn register_wasm_clock(clock_ms: fn() -> f64) {
    let _ = WASM_CLOCK_MS.set(clock_ms);
}

/// Convert a [`Duration`] to floating-point milliseconds.
#[inline]
pub fn duration_to_ms(d: Duration) -> f64 {
    d.as_secs_f64() * 1000.0
}

/// Compute a non-negative [`Duration`] from two millisecond timestamps, clamping negative,
/// non-finite, or overflowing deltas to [`Duration::ZERO`].
#[cfg(any(target_arch = "wasm32", test))]
#[inline]
fn elapsed_from_ms(start_ms: f64, now_ms: f64) -> Duration {
    let delta_ms = now_ms - start_ms;
    Duration::try_from_secs_f64(delta_ms / 1000.0).unwrap_or(Duration::ZERO)
}

/// Monotonic elapsed-time measurement for routing and pour telemetry.
#[derive(Copy, Clone, Debug)]
pub struct ElapsedTimer {
    #[cfg(not(target_arch = "wasm32"))]
    start: Instant,
    #[cfg(target_arch = "wasm32")]
    start_ms: Option<f64>,
}

impl ElapsedTimer {
    /// Start a new timer anchored to the current monotonic instant.
    #[inline]
    pub fn start() -> Self {
        #[cfg(not(target_arch = "wasm32"))]
        {
            Self {
                start: Instant::now(),
            }
        }
        #[cfg(target_arch = "wasm32")]
        {
            Self {
                start_ms: WASM_CLOCK_MS.get().map(|clock| clock()),
            }
        }
    }

    /// Return the monotonic [`Duration`] elapsed since [`ElapsedTimer::start`].
    ///
    /// On `wasm32`, returns [`Duration::ZERO`] if no clock callback has been registered
    /// or if the clock delta is non-finite or negative.
    #[inline]
    pub fn elapsed(&self) -> Duration {
        #[cfg(not(target_arch = "wasm32"))]
        {
            self.start.elapsed()
        }
        #[cfg(target_arch = "wasm32")]
        {
            let Some(start_ms) = self.start_ms else {
                return Duration::ZERO;
            };
            let Some(clock) = WASM_CLOCK_MS.get() else {
                return Duration::ZERO;
            };
            elapsed_from_ms(start_ms, clock())
        }
    }

    /// Return the elapsed time since [`ElapsedTimer::start`] in milliseconds.
    #[inline]
    pub fn elapsed_ms(&self) -> f64 {
        duration_to_ms(self.elapsed())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn duration_to_ms_converts_durations_with_sub_millisecond_precision() {
        assert_eq!(duration_to_ms(Duration::ZERO), 0.0);
        assert!((duration_to_ms(Duration::from_millis(25)) - 25.0).abs() < 1e-9);
        assert!((duration_to_ms(Duration::from_micros(500)) - 0.5).abs() < 1e-9);
        assert!((duration_to_ms(Duration::from_nanos(1_250_000)) - 1.25).abs() < 1e-9);
        assert!((duration_to_ms(Duration::new(2, 500_000_000)) - 2500.0).abs() < 1e-9);
    }

    #[test]
    fn elapsed_from_ms_computes_non_negative_duration_and_clamps_invalid_deltas() {
        assert_eq!(elapsed_from_ms(10.0, 10.0), Duration::ZERO);
        assert_eq!(elapsed_from_ms(10.0, 35.5), Duration::from_micros(25_500));
        assert_eq!(elapsed_from_ms(20.0, 10.0), Duration::ZERO);
        assert_eq!(elapsed_from_ms(0.0, f64::NAN), Duration::ZERO);
        assert_eq!(elapsed_from_ms(0.0, f64::INFINITY), Duration::ZERO);
        assert_eq!(elapsed_from_ms(0.0, f64::MAX), Duration::ZERO);
    }

    #[test]
    fn elapsed_timer_is_monotonic_and_non_negative() {
        let timer = ElapsedTimer::start();
        let first = timer.elapsed();
        std::thread::sleep(Duration::from_millis(2));
        let second = timer.elapsed();
        let ms = timer.elapsed_ms();

        assert!(second > first);
        assert!(second > Duration::ZERO);
        assert!(ms >= duration_to_ms(second));
        assert!(ms.is_finite() && ms > 1.0);
    }
}
