//! `Heartbeat`: a counter a task bumps while it runs. The power supervisor
//! feeds the hardware watchdog only while every watched heartbeat moves
//! (`power::Watched`, feature `source`). The port (`PortLink::heartbeat`),
//! the engines (`SourceLink::heartbeat` with `source`, `SinkLink::heartbeat`
//! with `sink`) and the supervisor itself (`PowerLink::heartbeat`) have one;
//! a task of downstream can have its own.
//! Only the heartbeats downstream hands to the supervisor are watched.

use core::sync::atomic::{AtomicU32, Ordering};

/// A counter a task bumps while it runs, for the supervisor's watchdog.
#[derive(Debug)]
pub struct Heartbeat(AtomicU32);

impl Heartbeat {
    /// Makes a heartbeat at count 0.
    pub const fn new() -> Self {
        Heartbeat(AtomicU32::new(0))
    }

    /// Bumps the count by one, wrapping.
    ///
    /// One writer per heartbeat: a load and a store work on cores without
    /// atomic read-modify-write.
    pub fn beat(&self) {
        self.0
            .store(self.count().wrapping_add(1), Ordering::Relaxed);
    }

    /// The number of beats so far, wrapping.
    pub fn count(&self) -> u32 {
        self.0.load(Ordering::Relaxed)
    }
}

impl Default for Heartbeat {
    fn default() -> Self {
        Self::new()
    }
}
