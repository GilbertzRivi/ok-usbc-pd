//! The plan for the port's next GoodCRCs (`RawHandle::set_good_crc_plan`).
//! The types are always there, so the port's log can carry them; only the
//! feature `raw` sets a plan.

use embassy_time::Duration;

/// The longest `GoodCrcAction::Delay`: a longer one is cut to it. 10 ms is far
/// beyond tReceive (1.1 ms, Table 7.9), which is all a late GoodCRC needs to
/// test, and far below any sane heartbeat limit of a watchdog.
pub const MAX_GOOD_CRC_DELAY: Duration = Duration::from_millis(10);

/// A plan for the port's next GoodCRCs: what to do, and how many times.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct GoodCrcPlan {
    /// What the port does with each of the GoodCRCs the plan covers.
    pub action: GoodCrcAction,
    /// For this many of the next GoodCRCs; 0 ends a plan.
    pub count: u32,
}

/// What the port does instead of its next GoodCRCs.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum GoodCrcAction {
    /// No GoodCRC, and the message is not taken: as if it never arrived, so
    /// the partner retries.
    Skip,
    /// The GoodCRC this long after the frame was decoded (its end plus the
    /// decoder's last chunk), and the message taken.
    /// The port's core busy-waits meanwhile and its heartbeat stops, so the
    /// delay is capped at `MAX_GOOD_CRC_DELAY`.
    Delay(Duration),
    /// A wrong GoodCRC, and the message taken.
    Corrupt(GoodCrcCorruption),
}

/// How a planned GoodCRC is made wrong.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum GoodCrcCorruption {
    /// The frame's CRC with its lowest bit flipped.
    BadCrc,
    /// The MessageID after the one received.
    WrongMessageId,
    /// Revision 2.0 for a 3.x message, 3.0 for a 2.0 one.
    WrongRevision,
}
