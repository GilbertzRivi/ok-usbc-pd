//! What downstream implements for the CC lines: the PHY that sends and
//! captures BMC, the readings of the CC voltages, the terminations and
//! VCONN. The lib never touches hardware itself.

use embassy_time::{Duration, Instant};

pub use crate::codec::bmc::HalfBits;
use crate::units::Millivolts;

/// The PHY of one port: sends and captures BMC frames on the CC lines. The
/// single-threaded executors this runs on need no Send futures.
#[allow(async_fn_in_trait)]
pub trait CcPhy {
    /// A frame in the PHY's own transmit format (for example words for a
    /// DMA). The port prepares the ones it sends often, GoodCRCs above all,
    /// once.
    type Frame;
    /// A piece of a received frame; it borrows the PHY until it is dropped.
    type Chunk<'a>: RxChunk
    where
        Self: 'a;

    /// Ticks per second of the intervals in a chunk. The decoder turns the
    /// unit interval it accepts (2.75 to 4.00 us) into whole ticks and tells a
    /// half from a whole one by a threshold between them, so a tick has to be
    /// much shorter than half a unit interval: at 10 MHz and up the rounding
    /// stays under 7% of it. `sim` uses 40 MHz.
    const RX_TICK_HZ: u32;

    /// Converts half-bits into the PHY's own transmit format, before the send.
    fn prepare(&mut self, half_bits: &HalfBits) -> Self::Frame;

    /// Sends the frame and returns when the line is released again. A frame
    /// ends with the line low: its half-bits already carry the end of the
    /// frame of 5.3.4 items 4 to 6, one or two more 0 bits after EOP. The PHY
    /// has to let CC go (high impedance) right after the last half-bit, and at
    /// the latest tEndDriveBMC (23 us) after the end of the frame's last bit
    /// (5.3.4 item 5, Table 5.10). Not async: a GoodCRC must not wait for the
    /// executor.
    ///
    /// # Errors
    ///
    /// Returns `Err` with `TxError::Timeout` if the frame did not start or end
    /// in time, or `Hardware` if the PHY hardware failed.
    fn transmit(&mut self, line: CcLine, frame: &Self::Frame) -> Result<TxReport, TxError>;

    /// The next piece of a frame on the line. `timeout` runs until the first
    /// interval of a frame; after our own transmission it starts when the
    /// PHY can listen again. Dropping the future before it returns loses
    /// nothing that was not yet returned.
    async fn next_chunk(
        &mut self,
        line: CcLine,
        timeout: Duration,
    ) -> Result<Self::Chunk<'_>, RxError>;

    /// Whether there was no edge on the line for long enough to start a frame.
    fn line_idle(&mut self, line: CcLine) -> bool;

    /// Sends BIST Carrier Mode, alternating 1s and 0s, for `duration`.
    ///
    /// # Errors
    ///
    /// As for `transmit`.
    fn transmit_carrier(&mut self, line: CcLine, duration: Duration) -> Result<(), TxError>;

    /// A frame longer than `HalfBits` holds (raw's `LongHalfBits`): `len`
    /// half-bits in the layout of `HalfBits::words`. Returns `None` if this PHY
    /// cannot send it.
    fn prepare_from(&mut self, words: &[u32], len: usize) -> Option<Self::Frame> {
        let _ = (words, len);
        None
    }

    /// Drops a frame half captured: the port calls it as a session starts,
    /// so the rest of a frame cut by the last detach is not read as part of
    /// the next one.
    fn flush_rx(&mut self) {}

    /// Holds the next transmit until `at`: a raw plan's late GoodCRC.
    /// Busy-waits, so nothing else on the port's core runs meanwhile.
    fn hold_until(&mut self, at: Instant) {
        while Instant::now() < at {
            core::hint::spin_loop();
        }
    }
}

/// A piece of a received frame as the PHY captured it. The intervals stay in
/// the PHY's own buffer, in its capture format; the iterator unpacks them as
/// the decoder goes, so nothing is copied.
pub trait RxChunk {
    /// The iterator `intervals` returns, one value per interval.
    type Intervals<'a>: ExactSizeIterator<Item = u32>
    where
        Self: 'a;

    /// Time between two edges in ticks of the PHY's receive clock. A 0 ends
    /// the frame.
    fn intervals(&self) -> Self::Intervals<'_>;

    /// Whether the line went idle after the last interval of this chunk.
    fn frame_ended(&self) -> bool;

    /// Whether the PHY lost intervals before or inside this chunk.
    fn overrun(&self) -> bool;

    /// When the frame ended on the line, the last edge of its EOP, on the
    /// clock of `embassy_time::Instant`: for the chunk that ends a frame. The
    /// port measures tTransmit from it (7.31.1) and logs the delay of each
    /// GoodCRC (`PortLog::GoodCrcSent`, `PortLog::TimingViolation`). The
    /// default is `None`, a PHY that does not stamp frames: the port then
    /// logs no delay and takes no time on the GoodCRC's path for it.
    fn frame_end(&self) -> Option<Instant> {
        None
    }
}

/// What a PHY reports about a frame it has sent.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct TxReport {
    /// When the PHY released the line after the frame.
    pub released_at: Instant,
}

/// Why a transmit failed.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum TxError {
    /// The frame did not start, or did not end, in time.
    Timeout,
    /// The PHY hardware reported a failure.
    Hardware,
}

/// Why a receive failed.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum RxError {
    /// Nothing arrived within the timeout given to `CcPhy::next_chunk`.
    Timeout,
    /// The PHY hardware reported a failure. The port logs it, waits a few ms
    /// and listens again.
    Hardware,
}

/// Reads the CC voltages and, on a board that can, VBUS.
pub trait CcSense {
    /// The voltages of the two CC lines, CC1 then CC2 (`CcLine::index`).
    fn read(&mut self) -> [Millivolts; 2];

    /// VBUS, for a sink port's attach and detach. Returns `None` on a board
    /// that cannot read it (a source port never asks).
    fn vbus(&mut self) -> Option<Millivolts> {
        None
    }
}

/// Sets the termination of the port's CC lines.
pub trait CcTermination {
    /// Sets the termination the port shows from now on.
    fn set(&mut self, termination: Termination);
}

/// What a port shows on its CC lines.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Termination {
    /// Neither Rp nor Rd.
    Open,
    /// Rp at the given level, as a source shows it.
    Rp(Rp),
    /// Rd, as a sink shows it.
    Rd,
}

/// Rp as a source shows it on both lines: the 3 A level while the sink may
/// start an AMS, the 1.5 A level while the source runs one (SinkTxNG). There
/// is no level for both Rp legs at once (out of spec), so the crate cannot ask
/// for it.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Rp {
    /// Rp at the 3 A level: SinkTxOK, the sink may start an AMS.
    SinkTxOk,
    /// Rp at the 1.5 A level: SinkTxNG, the source runs an AMS.
    SinkTxNg,
}

/// Switches VCONN on the CC lines.
pub trait Vconn {
    /// Switches VCONN on `line` on or off.
    fn set(&mut self, line: CcLine, on: bool);

    /// Whether the board can supply VCONN. A source that cannot answers a
    /// VCONN_Swap with Reject (9.2.21.2), a sink with Not_Supported; neither
    /// sends one to take VCONN over.
    fn can_supply(&self) -> bool {
        true
    }
}

/// A `Vconn` for a port that never supplies VCONN: a sink, which is no VCONN
/// source by default, or a source without a VCONN switch.
#[derive(Clone, Copy, Debug, Default)]
pub struct NoVconn;

impl Vconn for NoVconn {
    fn set(&mut self, _line: CcLine, _on: bool) {}

    fn can_supply(&self) -> bool {
        false
    }
}

/// One of the two CC pins of the connector.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum CcLine {
    /// The CC1 pin.
    Cc1,
    /// The CC2 pin.
    Cc2,
}

impl CcLine {
    /// The index of the line into arrays of per-line values, such as the
    /// readings of `CcSense::read`: 0 for `Cc1`, 1 for `Cc2`.
    pub const fn index(self) -> usize {
        match self {
            CcLine::Cc1 => 0,
            CcLine::Cc2 => 1,
        }
    }

    /// The other of the two CC lines. A cable's e-marker sits on the line
    /// opposite the sink.
    pub const fn other(self) -> CcLine {
        match self {
            CcLine::Cc1 => CcLine::Cc2,
            CcLine::Cc2 => CcLine::Cc1,
        }
    }
}
