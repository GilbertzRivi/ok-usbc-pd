//! USB Power Delivery 3.2: the source and the sink, policy engines,
//! the protocol layer, the message layer and the physical layer
//!
//! The crate never touches hardware. Downstream implements the traits of
//! [`phy`] for the CC lines (the PHY that sends and captures BMC, the CC
//! readings, the terminations, VCONN), the traits of `power` for the
//! source's VBUS path and `sink::SinkPower` for a sink's load, and builds
//! the configuration; the crate checks that configuration against the spec.
//! There are no statics: any number of ports run in one process.
//!
//! # Layers
//!
//! Each layer is a set of types, and the crate goes from layer to layer
//! only through those types, the same API downstream gets:
//!
//! - `codec`: the physical layer (PD 3.2 chapter 5): BMC, 4b5b, ordered
//!   sets, CRC-32 and the streaming decoder. Private to the crate unless
//!   feature `codec` is on.
//! - [`message`]: every message of PD 3.2 chapter 6 as typed values. Always
//!   public: the port and the engines hand out these types.
//! - `port`: the protocol layer and the Type-C attach: MessageID, GoodCRC,
//!   retries, collision avoidance, Hard Reset, VCONN. It comes with a role:
//!   feature `source` gives the source port, `sink` the sink port.
//! - `source` and `sink`: the policy engines (PD 3.2 9.2), with
//!   `power`, the supervisor of the source's VBUS path.
//!
//! Feature `raw` opens the lower layers for testing other devices: data
//! that breaks the spec, a port without a policy engine and hooks into the
//! port (see `raw`).
//!
//! # Integrating
//!
//! Downstream implements the board's side and builds the configs; the crate
//! does the rest. What a port needs, by role:
//!
//! - Every port: `phy::CcPhy` with its `phy::RxChunk` (sends prepared
//!   frames and captures the CC line as edge intervals), `phy::CcSense`
//!   (reads both CC lines, and VBUS on a sink), `phy::CcTermination` (Rp,
//!   Rd or open) and `phy::Vconn` (`phy::NoVconn` without a VCONN switch).
//! - A source (feature `source`): for `power::Supervisor` the VBUS path,
//!   `power::VbusSwitch`, `power::Discharge`, `power::Converter`,
//!   `power::PowerSense`, `power::Thermal` (`power::NoThermal`) and
//!   `power::Watchdog` (`power::NoWatchdog`), and the four markers of
//!   `protect`, which say what the board guarantees.
//! - A sink (feature `sink`): `sink::SinkPower`, which sets what the load
//!   draws.
//!
//! `sim` (a virtual cable, feature `sim`) implements the traits of `phy`, and
//! `power::FakePower` (feature `fake-power`) the parts of the VBUS path with
//! `power::NoThermal` and `power::NoWatchdog`, for tests; they are the place
//! to look for what each method has to do. `sink::SinkPower` has no stand-in:
//! it has one method, which limits what the load draws.
//!
//! Every task talks to the others through a link that downstream owns and
//! that outlives them (`PortLink`, `PowerLink`, `SourceLink`, `SinkLink`):
//! usually a `static`, as `new` is `const`. `M` is the `RawMutex` of their
//! channels: `CriticalSectionRawMutex` when the tasks run in more than one
//! executor, core or interrupt priority, `NoopRawMutex` when they all run in
//! one executor. The constructors check the configs against the spec and
//! hand out the handles that tie the tasks together, in this order: the
//! port, the supervisor of a source, the engine, then `with_epr` (feature
//! `experimental-epr`). Each task is an `async fn run(&mut self) -> !`, and
//! all of them run at the same time (in tasks of their own, or joined): none
//! returns, and each waits for the others.
//!
//! A source, with the port's and the engine's heartbeats watched by the
//! supervisor's watchdog:
//!
//! ```no_run
//! use embassy_futures::join::join3;
//! use embassy_sync::blocking_mutex::raw::RawMutex;
//! use embassy_time::Duration;
//! use ok_usbc_pd::phy::{CcPhy, CcSense, CcTermination, Vconn};
//! use ok_usbc_pd::port::{Port, PortLink, SourcePortConfig};
//! use ok_usbc_pd::power::{
//!     Converter, Discharge, PowerConfig, PowerLink, PowerPath, PowerSense, Supervisor, Thermal,
//!     VbusSwitch, Watchdog, Watched,
//! };
//! use ok_usbc_pd::protect::{CcProtected, DirectPin, OpenAtReset, VbusTvs};
//! use ok_usbc_pd::source::{Source, SourceConfig, SourceLink};
//!
//! /// The configs downstream builds for its board.
//! struct Configs {
//!     port: SourcePortConfig,
//!     power: PowerConfig,
//!     source: SourceConfig,
//! }
//!
//! async fn source<M, P, Sense, Term, V, Sw, D, C, Ps, T, W, B>(
//!     links: (&PortLink<M>, &PowerLink<M>, &SourceLink<M>),
//!     cc: (P, Sense, Term, V),
//!     path: PowerPath<Sw, D, C, Ps, T, W>,
//!     board: B,
//!     configs: Configs,
//! ) -> !
//! where
//!     M: RawMutex,
//!     P: CcPhy,
//!     Sense: CcSense,
//!     Term: CcTermination,
//!     V: Vconn,
//!     Sw: VbusSwitch + OpenAtReset + DirectPin,
//!     D: Discharge + DirectPin,
//!     C: Converter,
//!     Ps: PowerSense,
//!     T: Thermal,
//!     W: Watchdog,
//!     B: VbusTvs + CcProtected,
//! {
//!     let (port_link, power_link, source_link) = links;
//!     let (phy, sense, termination, vconn) = cc;
//!     let (mut port, port_handle) =
//!         Port::new_source(port_link, phy, sense, termination, vconn, configs.port)
//!             .expect("port config");
//!     let watched = [
//!         Watched {
//!             heartbeat: port_link.heartbeat(),
//!             max_age: Duration::from_secs(1),
//!         },
//!         Watched {
//!             heartbeat: source_link.heartbeat(),
//!             max_age: Duration::from_secs(2),
//!         },
//!     ];
//!     let (mut supervisor, power_handle) =
//!         Supervisor::new(power_link, path, board, configs.power, &watched)
//!             .expect("power config");
//!     let mut source = Source::new(source_link, port_handle, power_handle, configs.source)
//!         .expect("source config");
//!     let never = join3(port.run(), supervisor.run(), source.run()).await;
//!     match never.0 {}
//! }
//! # fn main() {}
//! ```
//!
//! A sink is the same without the supervisor:
//!
//! ```no_run
//! use embassy_futures::join::join;
//! use embassy_sync::blocking_mutex::raw::RawMutex;
//! use ok_usbc_pd::phy::{CcPhy, CcSense, CcTermination, Vconn};
//! use ok_usbc_pd::port::{Port, PortLink, SinkPortConfig};
//! use ok_usbc_pd::sink::{Sink, SinkConfig, SinkLink, SinkPower};
//!
//! async fn sink<M, P, Sense, Term, V, L>(
//!     links: (&PortLink<M>, &SinkLink<M>),
//!     cc: (P, Sense, Term, V),
//!     load: L,
//!     port_config: SinkPortConfig,
//!     sink_config: SinkConfig,
//! ) -> !
//! where
//!     M: RawMutex,
//!     P: CcPhy,
//!     Sense: CcSense,
//!     Term: CcTermination,
//!     V: Vconn,
//!     L: SinkPower,
//! {
//!     let (port_link, sink_link) = links;
//!     let (phy, sense, termination, vconn) = cc;
//!     let (mut port, port_handle) =
//!         Port::new_sink(port_link, phy, sense, termination, vconn, port_config)
//!             .expect("port config");
//!     let mut sink = Sink::new(sink_link, port_handle, load, sink_config).expect("sink config");
//!     let never = join(port.run(), sink.run()).await;
//!     match never.0 {}
//! }
//! # fn main() {}
//! ```
//!
//! Downstream reads what happens from the links: `status` and the events of
//! `SourceLink` and `SinkLink`, the logs of `PortLink`, the telemetry of
//! `PowerLink`. Each queue has room for a while and then drops what nobody
//! took, counting it (`take_dropped_events`, `take_dropped_logs`).
//!
//! # Timing
//!
//! The examples above show the wiring, not the scheduling. PD leaves the
//! port little time: the GoodCRC of a received message starts within
//! tTransmit (195 us) after its end, and every chunk of a frame has to be
//! taken from the PHY as it comes. So:
//!
//! - `Port::run` runs in a task of its own, on an executor that nothing holds
//!   up for more than a small part of tTransmit: the highest priority, an
//!   interrupt executor, or a core of its own. The engine, the supervisor
//!   (whose `Converter` and `PowerSense` may block on a bus) and downstream's
//!   work go to other tasks.
//! - With feature `hot-section` the decoder and the GoodCRC path go to the
//!   link section `.ok_usbc_pd_hot`, which downstream's linker script puts
//!   in memory that runs code without a cache miss; the feature's text says
//!   which async code of the port has to be taken by symbol name too.
//! - A PHY that stamps the end of each frame (`phy::RxChunk::frame_end`)
//!   lets the port log every GoodCRC's delay and a
//!   `port::PortLog::TimingViolation` past tTransmit: the check of the
//!   scheduling on the board.
//! - On a two-core chip with the port on one core, the other core reads the
//!   links with `status` and the `try_next_*` calls on a timer, not with the
//!   async waits (see `SourceLink`).
//! - The crate links no embassy-time driver: downstream brings the one of
//!   its chip (the tests bring their own).
//!
//! The features to pick: a source board `source`, a sink `sink` (with
//! `sink-cable` when its board can supply VCONN and should talk to the
//! cable plugs), both `hot-section` once the linker script places the
//! section, `defmt` for logs, `experimental-epr` for EPR.
//!
//! # What the crate does not do
//!
//! The ports have one role each: a Source that is the DFP, or a Sink that is
//! the UFP (no Dual-Role Power or Data). Outside that the crate answers as
//! the spec allows a port without the feature, and the message layer still
//! has every message:
//!
//! - No PR_Swap, DR_Swap or FR_Swap, no USB4 (Enter_USB, Data_Reset): the
//!   engines answer Not_Supported.
//! - No Alternate Modes: Discover SVIDs, Discover Modes, Enter Mode and Exit
//!   Mode get a NAK, Attention is ignored, Discover Identity is answered.
//! - Batteries only as downstream declares them (`SourceLink::set_battery`,
//!   `SinkLink::set_battery`, `battery`); without that Get_Battery_Cap and
//!   Get_Battery_Status get Not_Supported. The source asks the sink about
//!   its battery 0 only.
//! - No Country_Info and Country_Codes, no Security and no Firmware Update
//!   (Not_Supported). Their data blocks from [USBC Auth] and [USB PDFU] are
//!   bytes in the message layer.
//! - Extended messages are chunked only (Unchunked Extended Messages
//!   Supported is 0); `raw` can send them unchunked.
//! - No Debug or Audio Accessory (USB Type-C).
//! - Not sent on their own: Get_Revision, EPR_Get_Sink_Cap and EPR Mode Exit
//!   by the source, Alert by the sink.
//!
//! # Terms
//!
//! Section, table and figure numbers are those of USB PD 3.2 Version 1.2
//! (the reorganized one). The spec's terms are used as it uses them: AMS,
//! an Atomic Message Sequence, the messages of one exchange such as a
//! Request with its Accept and PS_RDY; SPR and EPR, the Standard (up to 20
//! V, 100 W) and the Extended (up to 48 V, 240 W) Power Range; SOP* for the
//! start-of-packet sequences of the partner (SOP) and of the cable plugs
//! (SOP', SOP''). The physical layer is split: the crate encodes and
//! decodes (`codec`), the board's PHY drives and captures the line
//! (`phy`).
//!
//! # EPR and the cable plugs
//!
//! Feature `experimental-epr`, work in progress and not yet tested on
//! hardware, adds the Extended Power Range up to 240 W (3.2.5.3, 7.30):
//! `Source::with_epr` with a `source::epr::SourceEpr` and `Sink::with_epr`
//! with a `sink::epr::SinkEpr`. The sink enters EPR Mode by itself in an SPR
//! contract with an EPR source over an EPR cable; both ends then keep the
//! link alive. Without the feature the engines run no EPR code: neither
//! enters EPR Mode, and their EPR states, configs and messages are not
//! compiled. The message layer keeps its EPR types (EPR PDOs, EPR_Request,
//! EPR_Mode, the EPR capabilities), as it covers all of chapter 6.
//!
//! A source port numbers and acknowledges SOP, SOP' and SOP'' apart and
//! sends Cable Reset; its engine reads the cable from Discover Identity on
//! SOP' (passive or active, current, 50 V, EPR) and asks an active cable's
//! plugs for their Status on SOP' and SOP''.
//!
//! Who answers and who sends VCONN_Swap (7.13) depends on the features:
//!
//! - The source always answers it: Accept, or Reject when the board has no
//!   VCONN, or when it is not the VCONN source and the cable has no Ra. It
//!   sends one only with
//!   `experimental-epr`, to become the VCONN source before it asks an
//!   unknown cable on EPR Mode entry (7.30.1 step 5).
//! - A sink with `sink-cable` answers it (Accept, Reject or Wait, after
//!   `SinkLink::request_vconn`; Not_Supported when the board has no VCONN)
//!   and sends one when downstream asks for VCONN. While it is the VCONN
//!   source it talks to the cable plugs.
//! - A sink without `sink-cable` never takes VCONN: it answers
//!   Not_Supported. A sink-only build then keeps counters and prepared
//!   GoodCRCs for SOP alone.
//!
//! # Features
//!
#![doc = document_features::document_features!()]
#![cfg_attr(not(test), no_std)]
#![cfg_attr(docsrs, feature(doc_cfg))]
#![warn(missing_docs)]

/// Implements `Display`, one fixed text per variant, and `core::error::Error`
/// for an error type of the crate. Not on any hot path: only a caller that
/// formats an error runs it.
macro_rules! error_texts {
    ($error:ty { $($variant:pat => $text:literal,)* }) => {
        impl core::fmt::Display for $error {
            fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
                f.write_str(match self {
                    $($variant => $text,)*
                })
            }
        }

        impl core::error::Error for $error {}
    };
}

#[cfg(feature = "codec")]
pub mod codec;
#[cfg(not(feature = "codec"))]
#[cfg_attr(not(any(feature = "source", feature = "sink")), allow(dead_code))]
pub(crate) mod codec;

pub mod message;

#[cfg(any(feature = "source", feature = "sink"))]
mod answer;
#[cfg(any(feature = "source", feature = "sink"))]
pub mod battery;
#[cfg(any(feature = "source", feature = "sink-cable"))]
mod cable;
#[cfg(any(feature = "source", feature = "sink"))]
mod dropped;
pub mod heartbeat;
pub mod phy;
#[cfg(any(feature = "source", feature = "sink"))]
mod queue;
// Each role and feature takes its part; the build with all of them checks
// that nothing is left unused.
#[cfg(any(feature = "source", feature = "sink"))]
pub mod port;
#[cfg_attr(
    not(all(
        feature = "source",
        feature = "sink-cable",
        feature = "experimental-epr"
    )),
    allow(dead_code)
)]
mod spec;
pub mod units;

/// The `heapless` this crate is built with. The configs hold its `Vec`
/// (`SourceConfig::fixed`, `SinkConfig::pdos` and others): built through this
/// re-export, they always have the version the crate expects.
pub use heapless;

#[cfg(feature = "source")]
pub mod power;
#[cfg(feature = "source")]
pub mod protect;
#[cfg(feature = "source")]
pub mod source;

#[cfg(feature = "sink")]
pub mod sink;

#[cfg(all(feature = "raw", any(feature = "source", feature = "sink")))]
pub mod raw;

#[cfg(feature = "sim")]
pub mod sim;
