//! The port's log: values (`PortLog`, `MessageLog`) for downstream to drain
//! with `PortLink::next_log` or `PortLink::try_next_log`. The port formats
//! nothing; when nobody drains the queue, entries are dropped and counted
//! (`PortLink::take_dropped_logs`).

use embassy_time::{Duration, Instant};

use super::plan::GoodCrcAction;
use crate::codec::decoder::DecodeError;
use crate::codec::frame::Sop;
use crate::message::header::Header;
use crate::phy::{CcLine, RxError, TxError};
use crate::units::Millivolts;

/// What the port did, for downstream's log. Entries are values, not text: the
/// port never formats anything.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum PortLog {
    /// A partner attached, after the debounce.
    Attached {
        /// The line with the partner's termination.
        line: CcLine,
        /// CC1 and CC2 as read after the debounce (`CcLine::index` order).
        cc: [Millivolts; 2],
    },
    /// The partner is gone: `detach_readings` open readings in a row.
    Detached {
        /// CC1 and CC2 of the last of those readings (`CcLine::index` order).
        cc: [Millivolts; 2],
    },
    /// A check read the line as open, fewer times in a row than make a
    /// detach (`detach_readings`).
    CcGlitch {
        /// CC1 and CC2 of that reading (`CcLine::index` order).
        cc: [Millivolts; 2],
    },
    /// A sink's line read above any Rp (`RpThresholds::over`); once until
    /// both lines are back in range.
    CcOverRange {
        /// CC1 and CC2 when a line went out of range (`CcLine::index` order).
        cc: [Millivolts; 2],
    },
    /// The decoder rejected a received frame; the error says why.
    FrameRejected(DecodeError),
    /// The PHY reported a receive error other than a timeout.
    RxError(RxError),
    /// The PHY reported an error when sending a frame.
    TxError(TxError),
    /// A GoodCRC went out for a received message.
    GoodCrcSent {
        /// The SOP* of the message the GoodCRC answers.
        sop: Sop,
        /// The MessageID of the message the GoodCRC answers.
        message_id: u8,
        /// From the end of the message on the line (`RxChunk::frame_end`) to
        /// the GoodCRC handed to the PHY: tTransmit less the PHY's own start.
        /// It is `None` for a PHY that does not stamp frames.
        delay: Option<Duration>,
    },
    /// A GoodCRC went out later than tTransmit (195 us, 7.31.1, Table 7.9)
    /// after the end of the message it answers: the partner's
    /// CRCReceiveTimer may have run out, and it sends the message again.
    TimingViolation {
        /// The SOP* of the message the GoodCRC answers.
        sop: Sop,
        /// The MessageID of the message the GoodCRC answers.
        message_id: u8,
        /// The delay, as in `GoodCrcSent`.
        delay: Duration,
    },
    /// The engine did not take received messages fast enough: a new one got
    /// no GoodCRC (the partner retries it), or an old one made room for an
    /// attach, a detach or a Hard Reset.
    EngineInboxFull,
    /// A message the port sent, with the port's own clock.
    Sent(MessageLog),
    /// A message accepted from the partner, after its GoodCRC; see `Sent`.
    Received(MessageLog),
    /// A packet got its GoodCRC but is no message (`Message::from_bytes`):
    /// the engine never sees it, a retry of it is dropped as one.
    Unreadable {
        /// The SOP* of the packet.
        sop: Sop,
        /// The header of the packet.
        header: Header,
    },
    /// A message the engine or downstream asked to send failed the check
    /// (`Message::is_valid`) and did not go out: `SendError::InvalidMessage`.
    /// `at` is when the send was refused.
    InvalidMessage(MessageLog),
    /// The partner sent a message while we waited for its GoodCRC; it was
    /// acknowledged and queued. A retry of the partner's leaves ours to be
    /// retried, a new one discards ours (`Discarded`).
    ReceivedDuringTransmit,
    /// A new message on SOP discarded ours, waiting or sent and not yet
    /// acknowledged (7.3).
    Discarded {
        /// The SOP* of our message that was dropped.
        sop: Sop,
    },
    /// A GoodCRC plan (`RawHandle::set_good_crc_plan`) acted on a received
    /// message.
    GoodCrcPlanned {
        /// The SOP* of the received message.
        sop: Sop,
        /// The MessageID of the received message.
        message_id: u8,
        /// What the plan did instead of the plain GoodCRC.
        action: GoodCrcAction,
    },
    /// `RawHandle::inject` put something on the line.
    Injected {
        /// When the PHY released the line after the frame.
        at: Instant,
        /// The MessageID set on an `Injection::Message`; it is `None` for the
        /// other kinds.
        message_id: Option<u8>,
    },
    /// Hard Reset Signaling went out.
    HardResetSent {
        /// The port's clock when the PHY's transmit call returned.
        at: Instant,
    },
    /// Cable Reset Signaling went out (7.1.4).
    CableResetSent {
        /// The port's clock when the PHY's transmit call returned.
        at: Instant,
    },
    /// Hard Reset Signaling was received.
    HardResetReceived {
        /// The port's clock when the port handled the frame.
        at: Instant,
    },
    /// VCONN was switched on or off at the engine's request.
    Vconn {
        /// The line VCONN is on: the one opposite the line PD runs on.
        line: CcLine,
        /// `true` when VCONN went on.
        on: bool,
    },
    /// VCONN was still on when the port ended a session or started Error
    /// Recovery, and the port switched it off.
    VconnOffOnDetach,
    /// BIST Carrier Mode started: the port sends the carrier for 45 ms
    /// (tBISTContMode, 30 to 60 ms, Table 7.9).
    BistCarrier,
    /// Error Recovery started: VCONN is off, the termination is open.
    ErrorRecovery,
    /// A message on SOP with our own Port Data Role came in: it got its
    /// GoodCRC, was not handed to the engine, and Error Recovery follows
    /// (Table 6.2). The header of that message.
    WrongDataRole(Header),
}

/// A message in the log, as the port sent, accepted or refused it.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct MessageLog {
    /// The port's clock when the entry was made: for a sent message when the
    /// port started to send it, for a received one after its GoodCRC, for a
    /// refused one when it was refused.
    pub at: Instant,
    /// The SOP* the message was sent on or received on.
    pub sop: Sop,
    /// The header, with the MessageID that was sent or received.
    pub header: Header,
    /// The first data object, 0 for a message without data objects.
    pub first_object: u32,
}
