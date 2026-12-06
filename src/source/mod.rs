//! The source policy engine: a Source Port that offers capabilities, takes a
//! Request, moves the supply to the contract, and keeps the contract alive
//! (PD 3.2, Policy Engine Source Port state diagram 9.2.3). It covers fixed
//! supplies, the SPR AVS APDO and the PPS APDO (6.4.1.3), the cable
//! discovery (passive and active cables, the status of an active cable's
//! plugs on SOP' and SOP''), the queries to a PD 3.x sink, Alerts, BIST,
//! Soft Reset and Hard Reset. EPR up to 240 W is behind the feature
//! `experimental-epr` (`epr`, `Source::with_epr`), work in progress.
//!
//! `SourceConfig` is what downstream builds and the crate checks against the
//! spec; `Source` is the engine, which runs on a `SourceLink` that carries its
//! status and events out; `policy` holds the pure functions the engine uses.
//! The engine asks the power supervisor (`crate::power`) for every voltage
//! change.
//!
//! Gated by the `source` feature.

mod config;
mod device;
mod engine;
#[cfg(feature = "experimental-epr")]
pub mod epr;
mod link;
pub mod policy;

pub use config::{PpsRange, Queries, SourceConfig, SourceConfigError};
pub use device::DeviceInfo;
// The engine's query round, for benches and tests.
#[cfg(feature = "raw")]
pub use device::{DeviceQueries, Query, Reply, apply_reply};
pub use engine::Source;
pub use link::{SourceEvent, SourceHardResetReason, SourceLink, SourceState, SourceStatus};
pub use policy::{SourceContract, SourceContractKind};
