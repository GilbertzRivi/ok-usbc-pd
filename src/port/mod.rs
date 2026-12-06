//! The protocol layer and the Type-C attach of a port: attach and detach,
//! MessageID counters, GoodCRC, retries, collision avoidance with Rp, Hard
//! Reset, Error Recovery, BIST carrier and VCONN. The module needs a role,
//! the source role (feature `source`) or the sink role (feature `sink`).
//! They differ in their termination, attach, detach and collision avoidance;
//! in the SOP* they take (a source SOP, SOP' and SOP''; a sink SOP, and SOP'
//! and SOP'' only with `sink-cable`); in Cable Reset, which only a source
//! sends; and in VBUS, which only a sink reads, and lets go for the window of
//! a Hard Reset.
//!
//! # Timers and counters
//!
//! The values the port uses, with the spec timer or counter each one is:
//!
//! - GoodCRC wait: 1100 us, the CRCReceiveTimer set to tReceive at its
//!   maximum (900-1100 us, Table 7.9).
//! - Retries: nRetryCount, 2 for a PD 3.x header (Table 7.11), 3 for a PD
//!   2.0 header. A message is sent once and retried that many times.
//! - MessageIDs: one MessageIDCounter each for SOP, SOP' and SOP'', counted
//!   modulo 8 (6.1.2). A counter moves on when the GoodCRC comes, and
//!   also when no GoodCRC came after the retries or the message was
//!   discarded. A Hard Reset and a new attach reset them; a Soft Reset only
//!   those of its SOP*, Cable Reset those of SOP' and SOP'' (7.1.4).
//! - tSinkTx: 18 ms (16-20 ms, Table 7.9). A source waits that long after Rp
//!   went to SinkTxNG before it sends the first message of its AMS.
//! - tBISTContMode: 45 ms (30-60 ms, Table 7.9), the length of the BIST
//!   carrier.
//! - Error Recovery: termination open and VCONN off for 240 ms
//!   (tErrorRecovery is 25 ms, tVCONNDischarge 240 ms when VCONN was
//!   sourced).
//! - tTransmit (195 us for the GoodCRC): there is no timer. The GoodCRCs are
//!   prepared in advance, one for each SOP*, revision and MessageID, so that
//!   sending one is a lookup. With a PHY that stamps the end of a frame
//!   (`RxChunk::frame_end`) the port logs each GoodCRC's delay and a
//!   `PortLog::TimingViolation` past tTransmit.
//!
//! The rest are the port's own values, not the spec's: the holdoff of 1 ms
//! from the end of our GoodCRC before the engine's next message goes out;
//! 2 ms as the longest wait for the partner's frame while a message of the
//! engine is pending; 2 ms as the longest silence between two chunks of one
//! frame, and as the pause after a PHY receive error; and, for a sink port,
//! 2.5 s of VBUS allowed to go away after a Hard Reset and 500 ms as the
//! longest wait for SinkTxOK before its AMS start goes out anyway.

// With one role the other's arms are compiled out and `Role` has a single
// variant: the `let`-`else` and `if let` on it always match.
#![cfg_attr(
    not(all(feature = "source", feature = "sink")),
    allow(irrefutable_let_patterns)
)]

mod config;
mod link;
mod log;
mod plan;
#[cfg(feature = "raw")]
mod raw;
mod receiver;

pub use config::PortConfigError;
#[cfg(feature = "source")]
pub use config::{CcThresholds, SourcePortConfig};
#[cfg(feature = "sink")]
pub use config::{RpThresholds, SinkPortConfig, VbusThresholds};
use link::Seq;
#[cfg(feature = "sink")]
pub use link::SinkRole;
#[cfg(feature = "source")]
pub use link::SourceRole;
pub use link::{
    AmsStep, Attachment, ExtendedSent, PortEvent, PortHandle, PortLink, ReceiveError, RpCurrent,
    SendError, VbusLevel,
};
pub use log::{MessageLog, PortLog};
// What a port's events and logs carry, from the codec (public with `codec`).
pub use crate::codec::decoder::DecodeError;
pub use crate::codec::frame::{OrderedSet, Reset, Sop};
pub use plan::{GoodCrcAction, GoodCrcCorruption, GoodCrcPlan, MAX_GOOD_CRC_DELAY};
#[cfg(feature = "raw")]
use raw::Pending;
#[cfg(feature = "raw")]
pub use raw::{InjectReport, Injection, Intervals, LongFrame, MessageId, RawHandle, TapEntry};

use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::raw::RawMutex;
use embassy_time::{Duration, Instant, Timer};
pub(crate) use link::TxRequest;
use receiver::Receiver;

use crate::codec::bmc::HalfBits;
use crate::codec::decoder::{Decoder, Receive};
use crate::codec::frame::{Frame, Packet};
use crate::message::Message;
use crate::message::header::{ControlType, DataRole, Header, MessageType, Sender, SpecRevision};
#[cfg(feature = "source")]
use crate::phy::Rp;
use crate::phy::{CcLine, CcPhy, CcSense, CcTermination, RxError, Termination, TxError, Vconn};
use crate::units::Millivolts;
use config::Timing;

/// How long a source waits after Rp went to SinkTxNG before the first message
/// of its AMS: 18 ms, tSinkTx (16-20 ms, Table 7.9). The sink may still finish
/// a message it has already started.
const SINK_TX_WAIT: Duration = Duration::from_millis(18);
/// How long Error Recovery keeps the termination open and VCONN off. The spec
/// timers are tErrorRecovery, 25 ms, and tVCONNDischarge, 240 ms when VCONN was
/// sourced.
const ERROR_RECOVERY: Duration = Duration::from_millis(240);
/// The pause between two beats of the port's heartbeat while Error Recovery
/// waits.
const ERROR_RECOVERY_BEAT: Duration = Duration::from_millis(50);
/// How long to wait for the GoodCRC to our message: the CRCReceiveTimer, set to
/// the 1100 us maximum of tReceive (900-1100 us, Table 7.9).
const GOOD_CRC_TIMEOUT: Duration = Duration::from_micros(1100);
/// The longest wait for the partner's frame while a transmission is pending.
/// It is the port's own value, not the spec's.
const PENDING_TX_RX_TIMEOUT: Duration = Duration::from_millis(2);
/// The quiet after our GoodCRC before the engine's next message goes out,
/// measured from the end of the GoodCRC (`TxReport::released_at`): 1 ms. A
/// sink controller on the bench ignored an Accept that followed its GoodCRC
/// by 237 us and only took the retry; at ~470 us it answered at once.
const TX_HOLDOFF_AFTER_GOOD_CRC: Duration = Duration::from_micros(1000);
/// The retries of a message with a PD 2.0 header: nRetryCount is 3 in PD 2.0.
const RETRIES_REV2: usize = 3;
/// The retries of a message with a PD 3.x header: nRetryCount, 2 (Table 7.11).
const RETRIES_REV3: usize = 2;
/// The length of the BIST carrier: 45 ms, the nominal tBISTContMode (30-60 ms,
/// Table 7.9).
const BIST_CARRIER: Duration = Duration::from_millis(45);
/// The longest silence between two chunks of one frame, and the pause after a
/// PHY receive error: 2 ms. A frame lasts under 2 ms.
const CHUNK_GAP: Duration = Duration::from_millis(2);
/// A sink port lets VBUS go this long after a Hard Reset, in ms: the source
/// takes it to vSafe0V and back (tPSHardReset, tSafe0V, tSrcRecover and
/// tSrcTurnOn at most: 1.96 s, 2.385 s after EPR Mode), with some room.
#[cfg(feature = "sink")]
const HARD_RESET_VBUS_MS: u64 = 2500;
#[cfg(feature = "sink")]
const _: () = assert!(HARD_RESET_VBUS_MS > crate::spec::HARD_RESET_CYCLE_EPR_MAX_MS);
/// `HARD_RESET_VBUS_MS` as a duration.
#[cfg(feature = "sink")]
const HARD_RESET_VBUS: Duration = Duration::from_millis(HARD_RESET_VBUS_MS);
/// The longest a sink's AMS start waits for SinkTxOK: a source's own AMS
/// holds SinkTxNG far shorter. Past it the message goes anyway, and a
/// collision ends in the usual retries.
#[cfg(feature = "sink")]
const SINK_TX_OK_WAIT: Duration = Duration::from_millis(500);

/// The SOP* the port keeps MessageID counters and prepared GoodCRCs for:
/// SOP, and with the source role or `sink-cable` SOP' and SOP'' for the
/// cable plugs. A sink-only build without `sink-cable` keeps SOP alone:
/// every GoodCRC slot is a prepared frame in RAM.
#[cfg(any(feature = "source", feature = "sink-cable"))]
const SOPS: usize = 3;
/// SOP alone: a sink-only build without `sink-cable`.
#[cfg(not(any(feature = "source", feature = "sink-cable")))]
const SOPS: usize = 1;
/// The MessageID counts modulo 8 (6.1.2).
const MESSAGE_IDS: usize = 8;
const _: () = assert!(MESSAGE_IDS.is_power_of_two());
/// The revisions a prepared GoodCRC can carry: PD 2.0 and PD 3.0
/// (`revision_index`).
const REVISIONS: usize = 2;
/// tTransmit (Table 7.9): from the end of a received message to the start
/// of its GoodCRC (7.31.1).
const T_TRANSMIT: Duration = Duration::from_micros(195);

/// One port: the Type-C attach and the PD protocol layer on one pair of CC
/// lines.
///
/// `new_source` or `new_sink` builds it, `run` is its task. The policy
/// engine talks to it through the [`PortHandle`] and the [`PortLink`] it
/// was given, and the port never touches hardware itself: `P` sends and
/// receives frames, `S` reads the CC voltages, `T` sets Rp or Rd and `V`
/// switches VCONN. `M` is the lock of the link's channels.
pub struct Port<'a, M: RawMutex, P: CcPhy, S: CcSense, T: CcTermination, V: Vconn> {
    /// The channels to the engine and downstream.
    link: &'a PortLink<M>,
    /// Sends and receives the frames.
    phy: P,
    /// Reads the CC voltages, and VBUS on a sink.
    sense: S,
    /// Sets Rp, Rd or open on the CC lines.
    termination: T,
    /// Switches VCONN.
    vconn: V,
    /// The timing of attach and detach, from the config.
    timing: Timing,
    /// The role, with the thresholds its config gave.
    role: Role,
    /// The Rp a source shows now.
    #[cfg(feature = "source")]
    rp: Rp,
    /// Whether this port switched VCONN on.
    vconn_on: bool,
    /// Decodes the chunks the PHY returns into frames.
    receiver: Receiver,
    /// Prepared once, so a GoodCRC costs one lookup: [SOP*][revision][ID];
    /// none for a SOP* the role does not receive.
    good_crc: [Option<[[P::Frame; MESSAGE_IDS]; REVISIONS]>; SOPS],
    /// The prepared Hard Reset Signaling.
    hard_reset: P::Frame,
    /// MessageIDCounter: the ID of our next message, advanced on its GoodCRC.
    tx_message_id: [u8; SOPS],
    /// The ID of the last message accepted from the partner, to drop retries.
    rx_message_id: [Option<u8>; SOPS],
    /// When Rp went to SinkTxNG for a pending AMS start.
    sink_tx_ng_at: Option<Instant>,
    /// When the line was released after our last GoodCRC
    /// (`TxReport::released_at`). Ahead of now while a PHY whose `transmit`
    /// returns at once (the sim) is still sending it.
    good_crc_end: Option<Instant>,
    /// Open readings in a row while attached (`still_attached`).
    open_readings: u8,
    /// The number of the request in hand (`link::Seq`), for its result.
    request_seq: Seq,
    /// A message on SOP carried our own Port Data Role: the session ends in
    /// Error Recovery (Table 6.2).
    wrong_data_role: bool,
    /// Runs as a `RawPort`, without an engine.
    #[cfg(feature = "raw")]
    raw_port: bool,
}

impl<'a, M, P, S, T, V> Port<'a, M, P, S, T, V>
where
    M: RawMutex,
    P: CcPhy,
    S: CcSense,
    T: CcTermination,
    V: Vconn,
{
    /// Builds a source port and its handle: Rp, attach on the sink's Rd, SOP,
    /// and SOP' and SOP'' for the cable plugs while it is the VCONN source.
    ///
    /// # Errors
    ///
    /// Returns `Err` with the error of `SourcePortConfig::validate` if `config`
    /// fails it.
    #[cfg(feature = "source")]
    pub fn new_source(
        link: &'a PortLink<M>,
        phy: P,
        sense: S,
        termination: T,
        vconn: V,
        config: SourcePortConfig,
    ) -> Result<(Self, PortHandle<'a, M, SourceRole>), PortConfigError> {
        config.validate()?;
        let role = Role::Source {
            sink_tx_ok: config.sink_tx_ok,
            sink_tx_ng: config.sink_tx_ng,
        };
        let port = Self::build(link, phy, sense, termination, vconn, (&config).into(), role);
        Ok((port, PortHandle::new(link)))
    }

    /// Builds a sink port and its handle: Rd, attach on the source's Rp and
    /// VBUS, SOP. With `sink-cable` also SOP' and SOP'' for the cable plugs
    /// while it is the VCONN source after a VCONN Swap.
    ///
    /// # Errors
    ///
    /// Returns `Err` with the error of `SinkPortConfig::validate` if `config`
    /// fails it.
    #[cfg(feature = "sink")]
    pub fn new_sink(
        link: &'a PortLink<M>,
        phy: P,
        sense: S,
        termination: T,
        vconn: V,
        config: SinkPortConfig,
    ) -> Result<(Self, PortHandle<'a, M, SinkRole>), PortConfigError> {
        config.validate()?;
        let role = Role::Sink(SinkSide {
            rp: config.rp,
            vbus: config.vbus,
            hard_reset_until: None,
            vbus_cycled: false,
            ams_start: None,
            over_range: false,
        });
        let port = Self::build(link, phy, sense, termination, vconn, (&config).into(), role);
        Ok((port, PortHandle::new(link)))
    }

    /// Builds the port for `role`, with a GoodCRC prepared for every SOP*,
    /// revision and MessageID the role receives, and the Hard Reset.
    fn build(
        link: &'a PortLink<M>,
        mut phy: P,
        sense: S,
        termination: T,
        vconn: V,
        timing: Timing,
        role: Role,
    ) -> Self {
        let sops: &[Sop] = match role {
            #[cfg(feature = "source")]
            Role::Source { .. } => &SOP_ORDER,
            // A sink talks to the cable plugs only with `sink-cable`, as the
            // VCONN source after a VCONN Swap.
            #[cfg(all(feature = "sink", not(feature = "sink-cable")))]
            Role::Sink(_) => &SOP_ORDER[..1],
            #[cfg(feature = "sink-cable")]
            Role::Sink(_) => &SOP_ORDER,
        };
        // Only for the SOP* this role receives (a sink: SOP).
        let good_crc = core::array::from_fn(|index| {
            let sop = SOP_ORDER[index];
            sops.contains(&sop).then(|| {
                core::array::from_fn(|revision| {
                    let revision = good_crc_revision(revision);
                    core::array::from_fn(|id| {
                        phy.prepare(&HalfBits::from_frame(&Frame::Packet(good_crc_packet(
                            &role, sop, revision, id as u8,
                        ))))
                    })
                })
            })
        });
        let hard_reset = phy.prepare(&HalfBits::from_frame(&Frame::Reset(Reset::Hard)));
        link.vconn_capable
            .store(vconn.can_supply(), core::sync::atomic::Ordering::Relaxed);
        Port {
            link,
            phy,
            sense,
            termination,
            vconn,
            timing,
            role,
            #[cfg(feature = "source")]
            rp: Rp::SinkTxOk,
            vconn_on: false,
            receiver: Receiver::new(Decoder::new(P::RX_TICK_HZ, Receive::new(sops))),
            good_crc,
            hard_reset,
            tx_message_id: [0; SOPS],
            rx_message_id: [None; SOPS],
            sink_tx_ng_at: None,
            good_crc_end: None,
            open_readings: 0,
            request_seq: 0,
            wrong_data_role: false,
            #[cfg(feature = "raw")]
            raw_port: false,
        }
    }

    /// Marks the port as a `RawPort`'s: it runs without an engine.
    #[cfg(feature = "raw")]
    pub(crate) fn into_raw_port(mut self) -> Self {
        self.raw_port = true;
        self
    }

    /// The port task: runs forever, attach after attach.
    pub async fn run(&mut self) -> ! {
        self.idle_termination();
        loop {
            let attachment = self.wait_attach_rejecting_tx().await;
            self.reset_all_message_ids();
            self.link
                .attached
                .store(true, core::sync::atomic::Ordering::Relaxed);
            self.link.force_event(PortEvent::Attached(attachment));

            self.serve(attachment.line).await;

            // Here and not in the engine: VCONN must not stay on a bare
            // connector, and the next sink has to see the 3 A Rp.
            self.vconn_off();
            self.idle_termination();
            self.link
                .attached
                .store(false, core::sync::atomic::Ordering::Relaxed);
            self.link.force_event(PortEvent::Detached);
        }
    }

    /// Shows `rp` on the CC lines and keeps it for `source_thresholds`.
    #[cfg(feature = "source")]
    fn set_rp(&mut self, rp: Rp) {
        self.rp = rp;
        self.termination.set(Termination::Rp(rp));
    }

    /// Sets the termination of a port with no partner: a source's 3 A Rp, a
    /// sink's Rd. The port calls it between sessions and at their start.
    fn idle_termination(&mut self) {
        match self.role {
            #[cfg(feature = "source")]
            Role::Source { .. } => self.set_rp(Rp::SinkTxOk),
            #[cfg(feature = "sink")]
            Role::Sink(_) => self.termination.set(Termination::Rd),
        }
    }

    /// A source port's thresholds for its present Rp. Returns `None` for a sink
    /// port.
    #[cfg(feature = "source")]
    fn source_thresholds(&self) -> Option<&CcThresholds> {
        match &self.role {
            Role::Source {
                sink_tx_ok,
                sink_tx_ng,
            } => Some(match self.rp {
                Rp::SinkTxOk => sink_tx_ok,
                Rp::SinkTxNg => sink_tx_ng,
            }),
            #[cfg(feature = "sink")]
            Role::Sink(_) => None,
        }
    }

    /// The line that shows the sink's Rd. Returns `None` for Rd on no line or
    /// on both. USB Type-C: Attached.SRC needs Rd on exactly one line, and Rd
    /// on both is a Debug Accessory, which this port does not support.
    #[cfg(feature = "source")]
    fn line_with_rd(&self, cc: [Millivolts; 2]) -> Option<CcLine> {
        let thresholds = self.source_thresholds()?;
        match (thresholds.is_rd(cc[0]), thresholds.is_rd(cc[1])) {
            (true, false) => Some(CcLine::Cc1),
            (false, true) => Some(CcLine::Cc2),
            _ => None,
        }
    }

    /// Resets the MessageID counters of the SOP* at `index`: ours to 0, and the
    /// partner's last ID forgotten.
    fn reset_message_ids(&mut self, index: usize) {
        self.tx_message_id[index] = 0;
        self.rx_message_id[index] = None;
    }

    /// Resets the MessageID counters of every SOP*, as a Hard Reset and a new
    /// attach do.
    fn reset_all_message_ids(&mut self) {
        for index in 0..SOPS {
            self.reset_message_ids(index);
        }
    }

    /// Switches VCONN on or off on the line opposite `line`, the one PD runs
    /// on, and logs it.
    fn set_vconn(&mut self, line: CcLine, on: bool) {
        let vconn_line = line.other();
        self.vconn.set(vconn_line, on);
        self.vconn_on = on;
        self.link.log(PortLog::Vconn {
            line: vconn_line,
            on,
        });
    }

    /// Switches VCONN off on both lines; logs it if it was on.
    fn vconn_off(&mut self) {
        self.vconn.set(CcLine::Cc1, false);
        self.vconn.set(CcLine::Cc2, false);
        if self.vconn_on {
            self.vconn_on = false;
            self.link.log(PortLog::VconnOffOnDetach);
        }
    }

    /// Waits until the partner shows up on one line and stays for the
    /// debounce: a sink's Rd, or a source's Rp with VBUS. Returns what it saw.
    async fn wait_attach(&mut self) -> Attachment {
        loop {
            self.link.beat();
            let cc = self.sense.read();
            let Some(line) = self.attach_line(cc) else {
                Timer::after(self.timing.attach_poll).await;
                continue;
            };
            Timer::after(self.timing.attach_debounce).await;
            let cc = self.sense.read();
            if self.attach_line(cc) == Some(line) {
                self.link.log(PortLog::Attached { line, cc });
                return Attachment {
                    line,
                    ra: self.ra_on(cc[line.other().index()]),
                    rp: self.rp_current(cc[line.index()]),
                };
            }
        }
    }

    /// Whether `reading` of the line opposite the attach is an Ra (a cable's
    /// e-marker); only a source port looks for one.
    fn ra_on(&self, reading: Millivolts) -> bool {
        #[cfg(feature = "source")]
        if let Some(thresholds) = self.source_thresholds() {
            return thresholds.is_ra(reading);
        }
        let _ = reading;
        false
    }

    /// The line the partner shows on. Returns `None` while there is no partner:
    /// for a source, Rd on one line; for a sink, Rp on a line, no line over
    /// range, and VBUS present.
    fn attach_line(&mut self, cc: [Millivolts; 2]) -> Option<CcLine> {
        match self.role {
            #[cfg(feature = "source")]
            Role::Source { .. } => self.line_with_rd(cc),
            #[cfg(feature = "sink")]
            Role::Sink(_) => {
                if self.cc_over_range(cc) {
                    return None;
                }
                let line = self.line_with_rp(cc)?;
                self.vbus_at_least(|vbus| vbus.present).then_some(line)
            }
        }
    }

    /// Whether the partner is still there on `line`: Rd for a source; Rp for a
    /// sink, and VBUS unless a Hard Reset is under way.
    fn partner_on(&mut self, line: CcLine, cc: [Millivolts; 2]) -> bool {
        match &self.role {
            #[cfg(feature = "source")]
            Role::Source { .. } => self.line_with_rd(cc) == Some(line),
            #[cfg(feature = "sink")]
            Role::Sink(_) => {
                // The line opposite the CC wire carries our own VCONN.
                #[cfg_attr(not(feature = "sink-cable"), allow(unused_mut))]
                let mut cc_wire = cc;
                #[cfg(feature = "sink-cable")]
                if self.vconn_on {
                    cc_wire[line.other().index()] = Millivolts(0);
                }
                // Only for its log: a line over range has no Rp level, so
                // `rp_current` below makes the detach.
                self.cc_over_range(cc_wire);
                let vbus_on = self.vbus_at_least(|vbus| vbus.disconnect);
                let present = self
                    .link
                    .vbus_level
                    .load(core::sync::atomic::Ordering::Relaxed)
                    == link::LEVEL_PRESENT;
                let Role::Sink(side) = &mut self.role else {
                    return false;
                };
                // The Hard Reset's cycle is over once VBUS went and came
                // back: from then on VBUS gone is a detach again.
                if let Some(until) = side.hard_reset_until {
                    if Instant::now() >= until || side.vbus_cycled && present {
                        side.hard_reset_until = None;
                    } else if !vbus_on {
                        side.vbus_cycled = true;
                    }
                }
                let resetting = side.hard_reset_until.is_some();
                self.rp_current(cc[line.index()]).is_some() && (vbus_on || resetting)
            }
        }
    }

    /// What the source's Rp offers, as a sink sees it. Returns `None` on a
    /// source port or without Rp.
    fn rp_current(&self, reading: Millivolts) -> Option<RpCurrent> {
        #[cfg(feature = "sink")]
        if let Role::Sink(side) = &self.role {
            let rp = &side.rp;
            return if reading > rp.over {
                None
            } else if reading >= rp.high {
                Some(RpCurrent::Ma3000)
            } else if reading >= rp.medium {
                Some(RpCurrent::Ma1500)
            } else if reading >= rp.connect {
                Some(RpCurrent::Default)
            } else {
                None
            };
        }
        let _ = reading;
        None
    }

    /// Whether a line reads above any Rp. It is logged when it starts.
    #[cfg(feature = "sink")]
    fn cc_over_range(&mut self, cc: [Millivolts; 2]) -> bool {
        let Role::Sink(side) = &mut self.role else {
            return false;
        };
        let over = cc.iter().any(|&reading| reading > side.rp.over);
        if over && !side.over_range {
            self.link.log(PortLog::CcOverRange { cc });
        }
        side.over_range = over;
        over
    }

    /// The line with the source's Rp, the higher one if both read so. Returns
    /// `None` if the higher line reads no Rp.
    #[cfg(feature = "sink")]
    fn line_with_rp(&self, cc: [Millivolts; 2]) -> Option<CcLine> {
        let line = if cc[0] >= cc[1] {
            CcLine::Cc1
        } else {
            CcLine::Cc2
        };
        self.rp_current(cc[line.index()]).map(|_| line)
    }

    /// Reads VBUS now, publishes it for the engine, and compares it with one
    /// of the thresholds. `true` on a board that cannot read VBUS.
    #[cfg(feature = "sink")]
    fn vbus_at_least(&mut self, threshold: fn(&VbusThresholds) -> Millivolts) -> bool {
        let Role::Sink(side) = &self.role else {
            return true;
        };
        let Some(thresholds) = side.vbus else {
            return true;
        };
        let Some(vbus) = self.sense.vbus() else {
            return true;
        };
        let level = if vbus >= thresholds.present {
            link::LEVEL_PRESENT
        } else if vbus <= thresholds.safe_0v {
            link::LEVEL_OFF
        } else {
            link::LEVEL_BETWEEN
        };
        self.link
            .vbus
            .store(vbus.0, core::sync::atomic::Ordering::Relaxed);
        self.link
            .vbus_level
            .store(level, core::sync::atomic::Ordering::Relaxed);
        vbus >= threshold(&thresholds)
    }

    /// Handles a Hard Reset sent or received: MessageIDs start over, and a
    /// sink port lets VBUS go while the source cycles it.
    fn after_hard_reset(&mut self) {
        self.reset_all_message_ids();
        self.link
            .collision_avoidance
            .store(false, core::sync::atomic::Ordering::Relaxed);
        #[cfg(feature = "sink")]
        if let Role::Sink(side) = &mut self.role {
            side.hard_reset_until = Some(Instant::now() + HARD_RESET_VBUS);
            side.vbus_cycled = false;
        }
    }

    /// Whether a sink's AMS start still waits for SinkTxOK (7.2): Rp at the 3 A
    /// level, when the engine says Rp means that, for `SINK_TX_OK_WAIT` at
    /// most.
    fn waits_for_sink_tx_ok(&mut self, line: CcLine) -> bool {
        #[cfg(feature = "sink")]
        if let Role::Sink(side) = &self.role
            && let Some(since) = side.ams_start
            && since.elapsed() < SINK_TX_OK_WAIT
            && self
                .link
                .collision_avoidance
                .load(core::sync::atomic::Ordering::Relaxed)
        {
            let cc = self.sense.read();
            return self.rp_current(cc[line.index()]) != Some(RpCurrent::Ma3000);
        }
        let _ = line;
        false
    }

    /// Ends the sink's wait for SinkTxOK: the AMS start went out or was
    /// dropped.
    fn ams_start_done(&mut self) {
        #[cfg(feature = "sink")]
        if let Role::Sink(side) = &mut self.role {
            side.ams_start = None;
        }
    }

    /// `wait_attach`, while requests of the engine that come meanwhile are
    /// refused as `SendError::NotAttached`.
    async fn wait_attach_rejecting_tx(&mut self) -> Attachment {
        let link = self.link;
        loop {
            match select(self.wait_attach(), link.requests.receive()).await {
                Either::First(attachment) => return attachment,
                Either::Second((seq, request)) => {
                    self.request_seq = seq;
                    self.refuse(&request, SendError::NotAttached);
                }
            }
        }
    }

    /// Whether the partner is still attached, by one more reading of the
    /// lines. `detach_readings` open readings in a row (a check apart) make a
    /// detach; fewer are only logged, so a bad contact cannot drop a contract.
    fn still_attached(&mut self, line: CcLine) -> bool {
        let cc = self.sense.read();
        if self.partner_on(line, cc) {
            self.open_readings = 0;
            return true;
        }
        self.open_readings += 1;
        if self.open_readings < self.timing.detach_readings {
            self.link.log(PortLog::CcGlitch { cc });
            return true;
        }
        self.open_readings = 0;
        self.link.log(PortLog::Detached { cc });
        false
    }

    /// Time still to wait before a message of the engine may follow our last
    /// GoodCRC, or the end of tSinkTx after SinkTxNG. Returns `None` if it may
    /// go now.
    fn tx_holdoff(&self) -> Option<Duration> {
        let after_good_crc = self.good_crc_end.and_then(|end| {
            (end + TX_HOLDOFF_AFTER_GOOD_CRC).checked_duration_since(Instant::now())
        });
        let after_sink_tx_ng = self
            .sink_tx_ng_at
            .and_then(|changed| SINK_TX_WAIT.checked_sub(changed.elapsed()));
        let left = match (after_good_crc, after_sink_tx_ng) {
            (Some(a), Some(b)) => Some(a.max(b)),
            (a, b) => a.or(b),
        };
        left.filter(|left| left.as_ticks() > 0)
    }

    /// Runs Type-C Error Recovery: VCONN off and the termination open for
    /// `ERROR_RECOVERY`, with the heartbeat beating meanwhile. The session
    /// ends after it, and `run` sets the idle termination again.
    async fn error_recovery(&mut self) {
        self.vconn_off();
        self.termination.set(Termination::Open);
        self.link.log(PortLog::ErrorRecovery);
        let started = Instant::now();
        while started.elapsed() < ERROR_RECOVERY {
            self.link.beat();
            Timer::after(ERROR_RECOVERY_BEAT).await;
        }
    }

    /// Receives the rest of a frame whose first chunk the decoder has. On an
    /// error the decoder drops what it had.
    async fn rest_of_frame(&mut self, line: CcLine) -> Result<Result<Frame, DecodeError>, RxError> {
        loop {
            match self.phy.next_chunk(line, CHUNK_GAP).await {
                Ok(chunk) => {
                    if let Some(frame) = self.receiver.feed(&chunk, self.link) {
                        return Ok(frame);
                    }
                }
                Err(error) => {
                    self.receiver.reset(self.link);
                    return Err(error);
                }
            }
        }
    }

    /// The first chunk of the next frame, racing the engine's requests when
    /// asked to. Once a frame has started it is received to its end: only the
    /// wait for its first chunk races.
    async fn listen(&mut self, line: CcLine, timeout: Duration, requests: bool) -> Heard {
        let link = self.link;
        let first = if requests {
            select(self.phy.next_chunk(line, timeout), link.requests.receive()).await
        } else {
            Either::First(self.phy.next_chunk(line, timeout).await)
        };
        match first {
            Either::First(Ok(chunk)) => Heard::Started(self.receiver.feed(&chunk, self.link)),
            Either::First(Err(error)) => Heard::Failed(error),
            Either::Second(request) => Heard::Request(request),
        }
    }

    /// Receives one whole frame: waits `timeout` for its first chunk, then
    /// the rest.
    async fn receive_frame(
        &mut self,
        line: CcLine,
        timeout: Duration,
    ) -> Result<Result<Frame, DecodeError>, RxError> {
        let chunk = self.phy.next_chunk(line, timeout).await?;
        let frame = self.receiver.feed(&chunk, self.link);
        drop(chunk);
        match frame {
            Some(frame) => Ok(frame),
            None => self.rest_of_frame(line).await,
        }
    }

    /// Sends the message with our next MessageID for its SOP* and waits for
    /// its GoodCRC, retrying nRetryCount times for the revision in its header.
    /// Returns `Err` with the `SendError` that says why it did not go through.
    async fn transmit(
        &mut self,
        line: CcLine,
        sop: Sop,
        mut message: Message,
    ) -> Result<(), SendError> {
        let index = sop_index(sop).ok_or(SendError::UnsupportedSop)?;
        // A sink talks to the cable plugs only with `sink-cable`.
        #[cfg(all(feature = "sink", not(feature = "sink-cable")))]
        if sop != Sop::Sop && matches!(self.role, Role::Sink(_)) {
            return Err(SendError::UnsupportedSop);
        }
        let message_id = self.tx_message_id[index];
        message.set_message_id(message_id);
        let header = message.header();
        self.link.log(PortLog::Sent(MessageLog {
            at: Instant::now(),
            sop,
            header,
            first_object: message.object(0).unwrap_or(0),
        }));
        let frame = self.phy.prepare(&HalfBits::from_frame(&Frame::Packet(
            message.to_packet_unchecked(sop),
        )));
        let retries = match header.spec_revision() {
            SpecRevision::V1 | SpecRevision::V2 => RETRIES_REV2,
            SpecRevision::V3 | SpecRevision::Reserved => RETRIES_REV3,
        };

        for _ in 0..=retries {
            // A retry right after our GoodCRC to the partner's retry would
            // meet the partner still turning around, as the first try would
            // (`TX_HOLDOFF_AFTER_GOOD_CRC`).
            if let Some(left) = self.tx_holdoff() {
                Timer::after(left).await;
            }
            self.phy.transmit(line, &frame).map_err(|error| {
                self.link.log(PortLog::TxError(error));
                SendError::Transmit
            })?;
            let reply = match self.receive_frame(line, GOOD_CRC_TIMEOUT).await {
                Ok(Ok(reply)) => reply,
                Ok(Err(error)) => {
                    self.link.log(PortLog::FrameRejected(error));
                    continue;
                }
                Err(RxError::Timeout) => continue,
                Err(error) => {
                    self.link.log(PortLog::RxError(error));
                    continue;
                }
            };
            match reply {
                Frame::Packet(packet) => {
                    let reply_header = packet_header(&packet);
                    let good_crc =
                        reply_header.message_type() == MessageType::Control(ControlType::GoodCrc);
                    if good_crc && packet.sop() == sop && reply_header.message_id() == message_id {
                        self.advance_message_id(index);
                        return Ok(());
                    }
                    // The partner talked over us: its GoodCRC is still owed.
                    // A new message of its own drops ours (9.1.2.3.5); a
                    // retry of an old one counts as a CRCReceiveTimer
                    // timeout and ours is retried.
                    if !good_crc {
                        self.link.log(PortLog::ReceivedDuringTransmit);
                        if self.accept(line, &packet) {
                            self.discard(sop);
                            return Err(SendError::Discarded);
                        }
                    }
                }
                // Hard Reset Signaling wins over whatever we were sending.
                Frame::Reset(Reset::Hard) => {
                    self.after_hard_reset();
                    self.link
                        .log(PortLog::HardResetReceived { at: Instant::now() });
                    return Err(SendError::HardReset);
                }
                Frame::Reset(Reset::Cable) => {}
                #[cfg(feature = "raw")]
                Frame::Long { sop, len, crc_ok } => self.take_long(line, sop, len, crc_ok),
            }
        }
        // The partner may have taken it and only its GoodCRC got lost: the
        // next message gets a new MessageID (PRL_Tx_Transmission_Error).
        self.advance_message_id(index);
        Err(SendError::NoGoodCrc)
    }

    /// Moves the MessageID counter of the SOP* at `index` on, modulo 8.
    fn advance_message_id(&mut self, index: usize) {
        self.tx_message_id[index] = (self.tx_message_id[index] + 1) % MESSAGE_IDS as u8;
    }

    /// Gives the engine the result of the request in hand.
    fn answer(&self, result: Result<(), SendError>) {
        self.link.results.signal((self.request_seq, result));
    }

    /// A request the engine has asked for that the port has not taken yet.
    fn queued_request(&mut self) -> Option<TxRequest> {
        let (seq, request) = self.link.requests.try_receive().ok()?;
        self.request_seq = seq;
        Some(request)
    }

    /// Answers a request that cannot go out with `error`.
    fn refuse(&self, request: &TxRequest, error: SendError) {
        #[cfg(feature = "raw")]
        if let TxRequest::Inject { .. } = request {
            self.link
                .raw
                .inject_result
                .signal((self.request_seq, Err(error)));
            return;
        }
        #[cfg(not(feature = "raw"))]
        let _ = request;
        self.answer(Err(error));
    }

    /// Sends the injection of the request in hand, as `RawHandle::inject`
    /// asked.
    #[cfg(feature = "raw")]
    async fn inject(
        &mut self,
        line: CcLine,
        wait_good_crc: bool,
    ) -> Result<InjectReport, SendError> {
        // There unless its caller gave up and another injection took its
        // place.
        let Some(injection) = self.link.raw.take_injection(self.request_seq) else {
            return Err(SendError::Transmit);
        };
        let injection = match injection {
            Pending::Injection(injection) => injection,
            Pending::Long(long) => {
                let frame = self.phy.prepare_from(long.words(), long.len());
                self.link.raw.put_back(self.request_seq, long);
                return self.inject_frame(line, frame, None, wait_good_crc).await;
            }
        };
        let mut message_id = None;
        let half_bits = match injection {
            Injection::Message {
                sop,
                mut message,
                id,
            } => {
                let id = match id {
                    MessageId::Auto => {
                        let index = sop_index(sop).ok_or(SendError::UnsupportedSop)?;
                        let id = self.tx_message_id[index];
                        self.advance_message_id(index);
                        id
                    }
                    MessageId::Fixed(id) => id % MESSAGE_IDS as u8,
                };
                message.set_message_id(id);
                message_id = Some(id);
                HalfBits::from_frame(&Frame::Packet(message.to_packet_unchecked(sop)))
            }
            Injection::Frame(frame) => HalfBits::from(&frame),
            Injection::Symbols(symbols) => HalfBits::from(&symbols),
            Injection::HalfBits(half_bits) => half_bits,
        };
        let frame = self.phy.prepare(&half_bits);
        self.inject_frame(line, Some(frame), message_id, wait_good_crc)
            .await
    }

    /// Transmits an injected frame. Returns `Err` if the PHY could not prepare
    /// or send it, or a Hard Reset came while it waited for the GoodCRC.
    #[cfg(feature = "raw")]
    async fn inject_frame(
        &mut self,
        line: CcLine,
        frame: Option<P::Frame>,
        message_id: Option<u8>,
        wait_good_crc: bool,
    ) -> Result<InjectReport, SendError> {
        let Some(frame) = frame else {
            return Err(SendError::Transmit);
        };
        let report = self.phy.transmit(line, &frame).map_err(|error| {
            self.link.log(PortLog::TxError(error));
            SendError::Transmit
        })?;
        self.link.log(PortLog::Injected {
            at: report.released_at,
            message_id,
        });
        let good_crc = if wait_good_crc {
            self.first_good_crc(line).await?
        } else {
            None
        };
        Ok(InjectReport {
            released_at: report.released_at,
            message_id,
            good_crc,
        })
    }

    /// Waits for the first GoodCRC within tReceive. Other frames are handled as
    /// in `serve`; Hard Reset Signaling ends the wait. Returns `None` if no
    /// GoodCRC came.
    #[cfg(feature = "raw")]
    async fn first_good_crc(&mut self, line: CcLine) -> Result<Option<(Sop, u8)>, SendError> {
        let deadline = Instant::now() + GOOD_CRC_TIMEOUT;
        while let Some(left) = deadline.checked_duration_since(Instant::now()) {
            match self.receive_frame(line, left).await {
                Ok(Ok(Frame::Packet(packet)))
                    if packet_header(&packet).message_type()
                        == MessageType::Control(ControlType::GoodCrc) =>
                {
                    return Ok(Some((packet.sop(), packet_header(&packet).message_id())));
                }
                Ok(frame @ Ok(Frame::Reset(Reset::Hard))) => {
                    self.handle_frame(line, frame);
                    return Err(SendError::HardReset);
                }
                Ok(frame) => {
                    self.handle_frame(line, frame);
                }
                Err(RxError::Timeout) => break,
                Err(error) => {
                    self.link.log(PortLog::RxError(error));
                    break;
                }
            }
        }
        Ok(None)
    }

    /// Sends Hard Reset Signaling, and MessageID counting starts over. A
    /// timeout may come after the frame went out (waiting for its end): the
    /// partner may have reset, so the MessageIDs restart either way. Only a
    /// frame that never started is an error.
    fn transmit_hard_reset(&mut self, line: CcLine) -> Result<(), SendError> {
        match self.phy.transmit(line, &self.hard_reset) {
            Ok(_) => {}
            Err(error @ TxError::Timeout) => self.link.log(PortLog::TxError(error)),
            Err(error @ TxError::Hardware) => {
                self.link.log(PortLog::TxError(error));
                return Err(SendError::Transmit);
            }
        }
        self.after_hard_reset();
        self.link.log(PortLog::HardResetSent { at: Instant::now() });
        Ok(())
    }

    /// Cable Reset Signaling (7.1.4): the cable plugs reset, and so do our
    /// SOP' and SOP'' counters. Only the DFP sends it: only a source port's
    /// handle asks for it.
    #[cfg(feature = "source")]
    fn transmit_cable_reset(&mut self, line: CcLine) -> Result<(), SendError> {
        let frame = self
            .phy
            .prepare(&HalfBits::from_frame(&Frame::Reset(Reset::Cable)));
        self.phy.transmit(line, &frame).map_err(|error| {
            self.link.log(PortLog::TxError(error));
            SendError::Transmit
        })?;
        for sop in [Sop::SopPrime, Sop::SopDoublePrime] {
            if let Some(index) = sop_index(sop) {
                self.reset_message_ids(index);
            }
        }
        self.link
            .log(PortLog::CableResetSent { at: Instant::now() });
        Ok(())
    }

    /// Sends the BIST carrier for `BIST_CARRIER` and returns when it is over.
    /// The transition to the default level follows on both ends
    /// (9.2.26.4.1.1): the port starts over as after a Hard Reset.
    fn transmit_bist_carrier(&mut self, line: CcLine) -> Result<(), SendError> {
        self.link.log(PortLog::BistCarrier);
        self.phy
            .transmit_carrier(line, BIST_CARRIER)
            .map_err(|error| {
                self.link.log(PortLog::TxError(error));
                SendError::Transmit
            })?;
        self.after_hard_reset();
        Ok(())
    }

    /// Takes a received packet: acknowledges it with GoodCRC first, then hands
    /// it to the engine; a retry of the last accepted message is acknowledged
    /// and dropped. A message the engine's queue cannot take gets no GoodCRC,
    /// so the partner retries it instead of losing it. `true` for a new message
    /// on SOP other than Ping, which discards what we have waiting to go out
    /// (7.3; Ping not, 9.1.2.3).
    #[inline(never)]
    #[cfg_attr(feature = "hot-section", unsafe(link_section = ".ok_usbc_pd_hot"))]
    fn accept(&mut self, line: CcLine, packet: &Packet) -> bool {
        let header = packet_header(packet);
        let Some(index) = sop_index(packet.sop()) else {
            return false;
        };
        // Built once: the three comparisons below use it.
        let kind = header.message_type();
        if kind == MessageType::Control(ControlType::GoodCrc) {
            return false;
        }
        // On SOP' and SOP'' only a cable plug's message is ours to take: a
        // message of the partner to the plug (bit 8 clear, Table 6.2) gets
        // its GoodCRC from the plug.
        if index != 0 && !header.is_from_cable_plug() {
            return false;
        }
        let id = header.message_id();
        // A Soft_Reset always has MessageID 0 and is never a retry (7.32.3).
        // A retry needs no room in the engine's queue: it is acknowledged
        // and dropped, so a partner whose GoodCRC got lost stops retrying.
        let soft_reset = kind == MessageType::Control(ControlType::SoftReset);
        let retry = !soft_reset && self.rx_message_id[index] == Some(id) && self.drops_retries();
        if !retry && self.link.events.is_full() {
            self.link.log(PortLog::EngineInboxFull);
            return false;
        }
        if !self.acknowledge(line, packet.sop(), index, header.spec_revision(), id) || retry {
            return false;
        }
        self.rx_message_id[index] = Some(id);
        // After the GoodCRC: off its path.
        if index == 0 && header.data_role() == self.data_role() && self.checks_data_role() {
            self.data_role_mismatch(header);
            return false;
        }
        let Some(message) = Message::from_bytes(packet.payload()) else {
            self.unreadable(packet.sop(), header);
            return false;
        };
        self.link.log(PortLog::Received(MessageLog {
            at: Instant::now(),
            sop: packet.sop(),
            header,
            first_object: message.object(0).unwrap_or(0),
        }));
        let ping = kind == MessageType::Control(ControlType::Ping);
        let _ = self
            .link
            .events
            .try_send(PortEvent::Message(packet.sop(), message));
        packet.sop() == Sop::Sop && !ping
    }

    /// Marks the session for Error Recovery: the partner sent a message on SOP
    /// with our own Port Data Role (Table 6.2, bit 5). `serve` runs it.
    #[cold]
    #[inline(never)]
    fn data_role_mismatch(&mut self, header: Header) {
        self.link.log(PortLog::WrongDataRole(header));
        self.wrong_data_role = true;
    }

    /// Logs a packet that got its GoodCRC but is no message. Off the GoodCRC's
    /// path: the decoder checks the length, so it should never run.
    #[cold]
    #[inline(never)]
    fn unreadable(&self, sop: Sop, header: Header) {
        self.link.log(PortLog::Unreadable { sop, header });
    }

    /// Sends the GoodCRC for a received message, or what a raw plan puts in its
    /// place. `false` when the plan drops the message.
    #[inline(always)]
    fn acknowledge(
        &mut self,
        line: CcLine,
        sop: Sop,
        index: usize,
        revision: SpecRevision,
        id: u8,
    ) -> bool {
        #[cfg(feature = "raw")]
        if self.link.raw.good_crc_changed() {
            return self.raw_good_crc(line, sop, index, revision, id);
        }
        self.send_good_crc(line, sop, index, revision, id, id);
        true
    }

    /// Sends the GoodCRC when it is not the plain one: automatic GoodCRC off,
    /// or a plan running. It is kept off the GoodCRC's path. `false` when the
    /// message is dropped.
    #[cfg(feature = "raw")]
    #[inline(never)]
    fn raw_good_crc(
        &mut self,
        line: CcLine,
        sop: Sop,
        index: usize,
        revision: SpecRevision,
        id: u8,
    ) -> bool {
        if !self.link.raw.auto_good_crc() {
            return true;
        }
        match self.link.raw.take_action() {
            Some(action) => self.planned_good_crc(line, sop, index, revision, id, action),
            None => {
                self.send_good_crc(line, sop, index, revision, id, id);
                true
            }
        }
    }

    /// Whether a retry of the last accepted message is dropped. A `RawPort`
    /// hands over retries too: MessageIDs are downstream's.
    #[inline(always)]
    fn drops_retries(&self) -> bool {
        #[cfg(feature = "raw")]
        return !self.raw_port;
        #[cfg(not(feature = "raw"))]
        true
    }

    /// Our Port Data Role: a source is the DFP, a sink the UFP. Neither
    /// swaps it (no DR_Swap).
    #[inline(always)]
    fn data_role(&self) -> DataRole {
        match self.role {
            #[cfg(feature = "source")]
            Role::Source { .. } => DataRole::Dfp,
            #[cfg(feature = "sink")]
            Role::Sink(_) => DataRole::Ufp,
        }
    }

    /// Whether a message with our own Port Data Role ends the session. Not in
    /// a `RawPort`: what the partner sends is downstream's to judge.
    #[inline(always)]
    fn checks_data_role(&self) -> bool {
        #[cfg(feature = "raw")]
        return !self.raw_port;
        #[cfg(not(feature = "raw"))]
        true
    }

    /// Whether the port detaches by itself. It is off only in a `RawPort` that
    /// asked for it.
    fn detaches(&self) -> bool {
        #[cfg(feature = "raw")]
        return self.link.raw.auto_detach();
        #[cfg(not(feature = "raw"))]
        true
    }

    /// Sends the prepared GoodCRC for a received message. `acknowledged` is the
    /// MessageID the GoodCRC carries, `id` the one of the message it answers.
    #[inline(always)]
    fn send_good_crc(
        &mut self,
        line: CcLine,
        sop: Sop,
        index: usize,
        revision: SpecRevision,
        id: u8,
        acknowledged: u8,
    ) {
        // Always there: the port receives only the SOP* it prepared them for.
        let Some(frames) = &self.good_crc[index] else {
            return;
        };
        // A MessageID is 3 bits: the mask keeps the index in the array of 8
        // without a bounds check on the GoodCRC's path.
        let good_crc =
            &frames[revision_index(revision)][usize::from(acknowledged) & (MESSAGE_IDS - 1)];
        // Read only from a PHY that stamps frames: the others pay nothing.
        let frame_end = self.receiver.frame_end();
        let handed = frame_end.map(|_| Instant::now());
        match self.phy.transmit(line, good_crc) {
            Ok(report) => {
                self.good_crc_end = Some(report.released_at);
                let delay = handed
                    .zip(frame_end)
                    .map(|(handed, end)| handed.saturating_duration_since(end));
                self.link.log(PortLog::GoodCrcSent {
                    sop,
                    message_id: id,
                    delay,
                });
                if let Some(delay) = delay
                    && delay > T_TRANSMIT
                {
                    self.timing_violation(sop, id, delay);
                }
            }
            Err(error) => self.link.log(PortLog::TxError(error)),
        }
    }

    /// Logs a GoodCRC later than tTransmit, off the GoodCRC's path.
    #[cold]
    #[inline(never)]
    fn timing_violation(&self, sop: Sop, message_id: u8, delay: Duration) {
        self.link.log(PortLog::TimingViolation {
            sop,
            message_id,
            delay,
        });
    }

    /// Sends a GoodCRC changed by the raw plan. Off the normal path: the
    /// corrupted frame is prepared here, a few us within the GoodCRC's budget.
    /// `false` when the plan drops the message.
    #[cfg(feature = "raw")]
    #[inline(never)]
    fn planned_good_crc(
        &mut self,
        line: CcLine,
        sop: Sop,
        index: usize,
        revision: SpecRevision,
        id: u8,
        action: GoodCrcAction,
    ) -> bool {
        self.link.log(PortLog::GoodCrcPlanned {
            sop,
            message_id: id,
            action,
        });
        match action {
            GoodCrcAction::Skip => return false,
            GoodCrcAction::Delay(delay) => {
                self.phy.hold_until(Instant::now() + delay);
                self.send_good_crc(line, sop, index, revision, id, id);
            }
            GoodCrcAction::Corrupt(GoodCrcCorruption::WrongMessageId) => {
                let wrong = (id + 1) % MESSAGE_IDS as u8;
                self.send_good_crc(line, sop, index, revision, id, wrong);
            }
            GoodCrcAction::Corrupt(GoodCrcCorruption::WrongRevision) => {
                let wrong = good_crc_revision(1 - revision_index(revision));
                self.send_good_crc(line, sop, index, wrong, id, id);
            }
            GoodCrcAction::Corrupt(GoodCrcCorruption::BadCrc) => {
                let revision = good_crc_revision(revision_index(revision));
                let packet = good_crc_packet(&self.role, sop, revision, id);
                let crc = packet.crc() ^ 1;
                let frame = self
                    .phy
                    .prepare(&HalfBits::from(&Frame::Packet(packet.with_crc(crc))));
                match self.phy.transmit(line, &frame) {
                    Ok(report) => self.good_crc_end = Some(report.released_at),
                    Err(error) => self.link.log(PortLog::TxError(error)),
                }
            }
        }
        true
    }

    /// Drops our message on `sop` that will not go out. It still uses up its
    /// MessageID (PRL_Tx_Discard_Message): it may have reached the partner
    /// without its GoodCRC reaching us.
    fn discard(&mut self, sop: Sop) {
        if let Some(index) = sop_index(sop) {
            self.advance_message_id(index);
        }
        self.link.log(PortLog::Discarded { sop });
    }

    /// Handles a received frame that is not the GoodCRC of a send: a packet is
    /// accepted, Hard Reset Signaling restarts the MessageIDs and tells the
    /// engine, a rejected frame is logged. `true` for a new message on SOP that
    /// discards a waiting one (`accept`).
    fn handle_frame(&mut self, line: CcLine, frame: Result<Frame, DecodeError>) -> bool {
        match frame {
            Ok(Frame::Packet(packet)) => return self.accept(line, &packet),
            Ok(Frame::Reset(Reset::Hard)) => {
                self.after_hard_reset();
                self.link
                    .log(PortLog::HardResetReceived { at: Instant::now() });
                self.link.force_event(PortEvent::HardReset);
            }
            Ok(Frame::Reset(Reset::Cable)) => {}
            #[cfg(feature = "raw")]
            Ok(Frame::Long { sop, len, crc_ok }) => self.take_long(line, sop, len, crc_ok),
            Err(error) => self.link.log(PortLog::FrameRejected(error)),
        }
        false
    }

    /// A long packet in downstream's buffer (`RawHandle::lend_long_buffer`):
    /// its GoodCRC when its CRC is good and it is ours to answer, as for
    /// any message (`accept`), then the buffer goes to downstream with it. A
    /// GoodCRC plan that skips it drops it, the buffer stays for the next.
    #[cfg(feature = "raw")]
    #[inline(never)]
    fn take_long(&mut self, line: CcLine, sop: Sop, len: usize, crc_ok: bool) {
        let bytes = self.receiver.long_bytes();
        let header = (crc_ok && bytes.len() >= 2)
            .then(|| Header::from_bits(u16::from_le_bytes([bytes[0], bytes[1]])));
        if let (Some(header), Some(index)) = (header, sop_index(sop)) {
            let ours = (index == 0 || header.is_from_cable_plug())
                && header.message_type() != MessageType::Control(ControlType::GoodCrc);
            if ours
                && !self.acknowledge(
                    line,
                    sop,
                    index,
                    header.spec_revision(),
                    header.message_id(),
                )
            {
                return;
            }
        }
        let Some(buffer) = self.receiver.take_long_buffer() else {
            return;
        };
        if let Some(buffer) = self.link.raw.deliver_long(sop, crc_ok, buffer, len) {
            // Downstream has not taken the one before: this one is dropped.
            self.receiver.set_long_buffer(buffer);
        }
    }

    /// One attached session: listens all the time, sends what the engine
    /// asks for when the line is free, returns on detach.
    async fn serve(&mut self, line: CcLine) {
        let link = self.link;
        let mut pending: Option<TxRequest> = None;
        let mut last_attach_check = Instant::now();
        // Nothing half received from before this session.
        self.phy.flush_rx();
        self.receiver.reset(link);
        self.idle_termination();
        self.sink_tx_ng_at = None;
        self.ams_start_done();
        self.open_readings = 0;
        self.wrong_data_role = false;
        link.collision_avoidance
            .store(false, core::sync::atomic::Ordering::Relaxed);

        loop {
            link.beat();
            if let Some(request) = pending.take() {
                match self.take_request(line, request).await {
                    Next::Done => {}
                    Next::Send(request) => pending = self.try_send(line, request).await,
                    Next::EndSession => return,
                }
            }

            let timeout = if pending.is_some() {
                self.tx_holdoff().map_or(PENDING_TX_RX_TIMEOUT, |left| {
                    left.min(PENDING_TX_RX_TIMEOUT)
                })
            } else {
                self.timing.detach_poll
            };
            let frame = match self.listen(line, timeout, pending.is_none()).await {
                Heard::Started(Some(frame)) => Ok(frame),
                Heard::Started(None) => self.rest_of_frame(line).await,
                Heard::Failed(error) => Err(error),
                Heard::Request((seq, request)) => {
                    self.request_seq = seq;
                    pending = Some(request);
                    continue;
                }
            };
            match frame {
                Ok(frame) => {
                    self.after_frame(line, frame, &mut pending);
                    if self.wrong_data_role {
                        if let Some(request) = pending.take().or_else(|| self.queued_request()) {
                            self.refuse(&request, SendError::NotAttached);
                        }
                        self.error_recovery().await;
                        return;
                    }
                }
                // Only after a quiet spell or a PHY that failed: reading the
                // lines must never delay listening again between two frames
                // of the sink. A PHY that fails at once does not spin here.
                Err(error) => {
                    if error != RxError::Timeout {
                        link.log(PortLog::RxError(error));
                        Timer::after(CHUNK_GAP).await;
                    }
                    if last_attach_check.elapsed() >= self.timing.detach_poll {
                        last_attach_check = Instant::now();
                        if self.detaches() && !self.still_attached(line) {
                            if let Some(request) = &pending {
                                self.refuse(request, SendError::NotAttached);
                            }
                            return;
                        }
                    }
                }
            }
        }
    }

    /// Takes a request from the engine: the ones that change the port's state
    /// are done at once, the ones that send something wait for the line.
    async fn take_request(&mut self, line: CcLine, request: TxRequest) -> Next {
        match request {
            TxRequest::ResetProtocol(sop) => {
                if let Some(index) = sop_index(sop) {
                    self.reset_message_ids(index);
                }
            }
            TxRequest::Vconn(on) => self.set_vconn(line, on),
            #[cfg(all(feature = "raw", feature = "source"))]
            TxRequest::Rp(rp) => self.set_rp(rp),
            TxRequest::AmsEnd => {
                self.idle_termination();
                self.sink_tx_ng_at = None;
            }
            TxRequest::ErrorRecovery => {
                self.error_recovery().await;
                self.answer(Ok(()));
                return Next::EndSession;
            }
            TxRequest::AmsStart(sop, message) => {
                match &mut self.role {
                    #[cfg(feature = "source")]
                    Role::Source { .. } => {
                        if self.rp != Rp::SinkTxNg {
                            self.set_rp(Rp::SinkTxNg);
                            self.sink_tx_ng_at = Some(Instant::now());
                        }
                    }
                    #[cfg(feature = "sink")]
                    Role::Sink(side) => side.ams_start = Some(Instant::now()),
                }
                return Next::Send(TxRequest::Message(sop, message));
            }
            request => return Next::Send(request),
        }
        self.answer(Ok(()));
        Next::Done
    }

    /// Sends the request if the line is ours; gives it back when it has to
    /// wait (the holdoff after our GoodCRC, SinkTxOK, the partner talking).
    async fn try_send(&mut self, line: CcLine, request: TxRequest) -> Option<TxRequest> {
        if holds_off(&request) && self.tx_holdoff().is_some()
            || self.waits_for_sink_tx_ok(line)
            || !self.phy.line_idle(line)
        {
            return Some(request);
        }
        self.ams_start_done();
        let result = match request {
            TxRequest::Message(sop, message) => self.transmit(line, sop, message).await,
            TxRequest::HardReset => self.transmit_hard_reset(line),
            #[cfg(feature = "source")]
            TxRequest::CableReset => self.transmit_cable_reset(line),
            TxRequest::BistCarrier => self.transmit_bist_carrier(line),
            #[cfg(feature = "raw")]
            TxRequest::Inject { wait_good_crc } => {
                let report = self.inject(line, wait_good_crc).await;
                self.link
                    .raw
                    .inject_result
                    .signal((self.request_seq, report));
                return None;
            }
            _ => Ok(()),
        };
        self.answer(result);
        None
    }

    /// Handles a frame that came in a session. By 7.3 the partner's new message
    /// on SOP comes first, ours waiting to go out (on SOP or SOP') is dropped:
    /// the one the port holds, or one the engine has asked for that the port
    /// has not taken yet (the engine committed to it before it could see the
    /// partner's message). Hard Reset Signaling ends whatever waits.
    fn after_frame(
        &mut self,
        line: CcLine,
        frame: Result<Frame, DecodeError>,
        pending: &mut Option<TxRequest>,
    ) {
        let hard_reset = matches!(frame, Ok(Frame::Reset(Reset::Hard)));
        if self.handle_frame(line, frame) {
            match pending.take().or_else(|| self.queued_request()) {
                Some(TxRequest::Message(sop, _) | TxRequest::AmsStart(sop, _)) => {
                    self.ams_start_done();
                    self.discard(sop);
                    self.answer(Err(SendError::Discarded));
                }
                other => *pending = other,
            }
        } else if hard_reset && let Some(request) = pending.take().or_else(|| self.queued_request())
        {
            self.ams_start_done();
            self.refuse(&request, SendError::HardReset);
        }
    }
}

/// What the port is: the source's Rp thresholds, or the sink's side.
enum Role {
    /// A source port: Rp, and the CC thresholds for each Rp level.
    #[cfg(feature = "source")]
    Source {
        /// The thresholds while Rp is at the 3 A level.
        sink_tx_ok: CcThresholds,
        /// The thresholds while Rp is at the 1.5 A level.
        sink_tx_ng: CcThresholds,
    },
    /// A sink port: Rd, and its thresholds and attach state.
    #[cfg(feature = "sink")]
    Sink(SinkSide),
}

/// A sink port's thresholds and state of its attach.
#[cfg(feature = "sink")]
struct SinkSide {
    /// The thresholds for the source's Rp.
    rp: RpThresholds,
    /// The VBUS thresholds. It is `None` on a board that cannot read VBUS.
    vbus: Option<VbusThresholds>,
    /// VBUS may be gone until then: a Hard Reset cycles it.
    hard_reset_until: Option<Instant>,
    /// VBUS went in that Hard Reset; back at vSafe5V ends the window.
    vbus_cycled: bool,
    /// The pending message starts an AMS of ours since then: it waits for
    /// SinkTxOK.
    ams_start: Option<Instant>,
    /// A line read above `rp.over`, logged once.
    over_range: bool,
}

/// What a request taken from the engine leaves to do.
enum Next {
    /// The request is done and answered.
    Done,
    /// The request sends a frame: it waits for the line.
    Send(TxRequest),
    /// The session ends (Error Recovery).
    EndSession,
}

/// What `Port::listen` heard first.
enum Heard {
    /// The first chunk went into the decoder, which may already have the frame.
    Started(Option<Result<Frame, DecodeError>>),
    /// The PHY failed or timed out before a frame started.
    Failed(RxError),
    /// A request of the engine came first, with its number.
    Request((Seq, TxRequest)),
}

/// Requests that wait out the holdoff after our GoodCRC: what sends a frame
/// of its own.
fn holds_off(request: &TxRequest) -> bool {
    match request {
        TxRequest::Message(..) | TxRequest::BistCarrier => true,
        #[cfg(feature = "source")]
        TxRequest::CableReset => true,
        #[cfg(feature = "raw")]
        TxRequest::Inject { .. } => true,
        _ => false,
    }
}

/// The SOP* in the order of the arrays kept per SOP*; the port keeps the
/// first `SOPS` of them.
const SOP_ORDER: [Sop; 3] = [Sop::Sop, Sop::SopPrime, Sop::SopDoublePrime];

/// `sop_index` is the inverse of `SOP_ORDER`.
const _: () = {
    let mut index = 0;
    while index < SOPS {
        assert!(matches!(sop_index(SOP_ORDER[index]), Some(i) if i == index));
        index += 1;
    }
};

/// The GoodCRC with MessageID `id` that `role` sends on `sop`: from the port
/// on SOP, to the cable on SOP' and SOP'' (Table 6.2).
fn good_crc_packet(role: &Role, sop: Sop, revision: SpecRevision, id: u8) -> Packet {
    let sender = match (sop, role) {
        #[cfg(feature = "source")]
        (Sop::Sop, Role::Source { .. }) => Sender::SOURCE_DFP,
        #[cfg(feature = "sink")]
        (Sop::Sop, Role::Sink(_)) => Sender::SINK_UFP,
        _ => Sender::PortToCable,
    };
    let mut message = Message::control_unchecked(ControlType::GoodCrc, sender, revision);
    message.set_message_id(id);
    message.to_packet_unchecked(sop)
}

/// The index of `sop` in the arrays kept per SOP* (`SOP_ORDER`). Returns
/// `None` for a SOP* the port keeps no counter for. A match and not a search
/// of `SOP_ORDER`: it is on the GoodCRC's path. Inlined, so `accept` sees
/// the index below `SOPS` and indexes its arrays without a bounds check.
#[inline(always)]
const fn sop_index(sop: Sop) -> Option<usize> {
    let index = match sop {
        Sop::Sop => 0,
        Sop::SopPrime => 1,
        Sop::SopDoublePrime => 2,
        _ => return None,
    };
    if index < SOPS { Some(index) } else { None }
}

/// The index of the revision of the GoodCRC to a message of `revision`: 0 for
/// PD 2.0 and 1.0, 1 for PD 3.0 and reserved. The GoodCRC carries the revision
/// of the message it acknowledges, 2.0 for a deprecated 1.0 (6.1.3) and 3.0
/// for the reserved code.
#[inline(always)]
const fn revision_index(revision: SpecRevision) -> usize {
    match revision {
        SpecRevision::V1 | SpecRevision::V2 => 0,
        SpecRevision::V3 | SpecRevision::Reserved => 1,
    }
}

/// The revision a GoodCRC of this index carries.
const fn good_crc_revision(index: usize) -> SpecRevision {
    if index == 0 {
        SpecRevision::V2
    } else {
        SpecRevision::V3
    }
}

/// The header of a packet that came through the decoder: it is at least 2
/// bytes long there.
fn packet_header(packet: &Packet) -> Header {
    let payload = packet.payload();
    Header::from_bits(u16::from_le_bytes([
        payload.first().copied().unwrap_or(0),
        payload.get(1).copied().unwrap_or(0),
    ]))
}
