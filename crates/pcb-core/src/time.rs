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
            let delta_ms = clock() - start_ms;
            if delta_ms.is_finite() && delta_ms > 0.0 {
                Duration::from_secs_f64(delta_ms / 1000.0)
            } else {
                Duration::ZERO
            }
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
    fn elapsed_timer_is_monotonic_and_non_negative() {
        let timer = ElapsedTimer::start();
        let first = timer.elapsed();
        // Do a small amount of deterministic work so elapsed time cannot go backwards.
        let mut acc = 0u64;
        for i in 0..10_000u64 {
            acc = acc.wrapping_add(std::hint::black_box(i));
        }
        let _ = std::hint::black_box(acc);
        let second = timer.elapsed();
        let ms = timer.elapsed_ms();

        assert!(second >= first);
        assert!(ms >= duration_to_ms(first));
        assert!(ms.is_finite() && ms >= 0.0);
    }
}
