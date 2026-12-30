use std::time::{SystemTime, UNIX_EPOCH};

/// Source of the current wall-clock time in milliseconds.
///
/// Inject this instead of calling `SystemTime::now()` directly so that
/// unit tests can use a fake clock and stay deterministic.
pub trait Clock {
    fn now_ms(&self) -> u64;
}

/// Real wall-clock source used in production.
pub struct SystemClock;

impl Clock for SystemClock {
    fn now_ms(&self) -> u64 {
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_millis() as u64)
            .unwrap_or(0)
    }
}

/// Deterministic fake clock for tests.
pub struct FakeClock {
    pub now: u64,
}

impl Clock for FakeClock {
    fn now_ms(&self) -> u64 {
        self.now
    }
}

impl FakeClock {
    pub fn new(now: u64) -> Self {
        Self { now }
    }
}
