//! The sink policy engine (feature `sink`): from the source's capabilities
//! to a contract and back, on a port built with `Port::new_sink`. What to ask
//! for is downstream's (`Want`); the board's load follows the contract
//! through `SinkPower`. Downstream can ask the source about itself
//! (`SinkLink::ask`, `SinkQuery`): PPS status, Status, the extended caps,
//! Source_Info, the revision, the manufacturer, the caps again. The sink
//! answers the source's questions, runs the BIST modes at a 5 V contract,
//! and leaves the cable plugs to feature `sink-cable`. EPR up to 240 W is
//! behind the feature
//! `experimental-epr` (`epr`, `Sink::with_epr`), work in progress.

mod config;
mod engine;
#[cfg(feature = "experimental-epr")]
pub mod epr;
mod link;
pub mod policy;
mod power;

pub use config::{SinkConfig, SinkConfigError, SinkPdp};
pub use engine::Sink;
pub use link::{
    SinkEvent, SinkHardResetReason, SinkLink, SinkQuery, SinkState, SinkStatus, SourceAnswers,
};
pub use policy::{SinkContract, SinkContractKind, Want};
pub use power::{SinkDraw, SinkPower};

// What the config and the status are made of, for a user without `raw`.
pub use crate::message::pdo::{
    EprAvs, EprAvsSink, FastRoleSwap, FixedSink, FixedSupply, Pps, PpsSink, SinkPdo, SourcePdo,
    SprAvs,
};
pub use crate::message::vdm::Identity;
