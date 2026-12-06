//! Simulation harness: a virtual clock as the embassy-time driver, an
//! executor that jumps the clock to the next timer whenever nothing else can
//! run, and a scripted sink on the far end of the virtual cable.

#![allow(dead_code)]

pub mod emarker;
pub mod pair;
pub mod power;
pub mod scenario;
pub mod sink;

mod clock;

use embassy_time::Duration;

pub use clock::run;

/// tReceive, at its longest of 1100 us (Table 7.9): how long the scripted ends
/// wait for the GoodCRC of one transmission.
pub const T_RECEIVE: Duration = Duration::from_micros(1100);
/// How long the scripted ends wait for the next chunk once a frame has
/// started.
pub const CHUNK_GAP: Duration = Duration::from_millis(2);
