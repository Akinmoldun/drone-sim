use std::time::{SystemTime, UNIX_EPOCH};

pub trait Clock {
    fn now_ms(&self) -> u64;
}

pub struct SystemClock;

impl Clock for SystemClock {
    fn now_ms(&self) -> u64 {
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_millis() as u64)
            .unwrap_or(0)
    }
}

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
