//! The receive path (PD 3.2 5.3.2): `Decoder` turns the intervals between
//! edges that a PHY captured (`RxChunk`, in ticks of its receive clock) into
//! a `Frame`, or into a `DecodeError` that says why the frame was dropped.
//! It does the BMC decoding, finds the ordered set (5.3.2.2, Tables 5.3 and
//! 5.4), decodes the 4b5b symbols into bytes and checks the CRC (5.3.1.1.4)
//! while the frame arrives. `Receive` is the set of ordered sets the port
//! takes.
//!
//! The module is `pub` with feature `codec`, `pub(crate)` without it. With
//! feature `hot-section` the functions of the receive path go to the linker
//! section `.ok_usbc_pd_hot`.

use super::bmc::MAX_HALF_BITS;
#[cfg(feature = "raw")]
use super::bmc::max_packet_half_bits;
use super::crc::{self, Crc};
#[cfg(feature = "raw")]
use super::frame::MAX_PAYLOAD;
use super::frame::{CRC_BYTES, Frame, OrderedSet, PacketBuffer, Reset, Sop};
use super::symbol::{
    self, NOT_DATA, ORDERED_SET_SYMBOLS, SYMBOL_BITS, SYMBOL_CODES, SYMBOL_MASK, Symbol,
};
use crate::message::header::Header;
use crate::message::{HEADER_BYTES, message_bytes};
use crate::phy::RxChunk;

/// Why a received frame was dropped (PD 3.2 5.3.2.3 item 4: a frame with a
/// bad CRC, a bad symbol or no EOP is discarded). `Decoder::feed` returns
/// it with the chunk that ends the frame.
///
/// When several reasons hold, the first of these is reported: `Overrun`,
/// `EdgeCountTooLow` or `EdgeCountTooHigh`, `BitRate`, then the one the
/// decoding stopped at.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum DecodeError {
    /// Fewer than the 28 intervals the UI is measured over.
    EdgeCountTooLow,
    /// More than 1024 intervals, more than any PD frame has; with a long
    /// buffer lent, more than a packet that fills it has.
    EdgeCountTooHigh,
    /// The unit interval measured over the preamble is outside the accepted
    /// range: 2.75 to 4.00 us, converted to ticks of the PHY's receive clock.
    /// The spec's tUnitInterval is 3.03 to 3.70 us (5.5.1, Table 5.9).
    BitRate,
    /// None of the ordered sets was found where one has to be, behind the
    /// preamble (5.3.2.2).
    NoOrderedSet {
        /// Bits unpacked from the intervals when the search ended.
        bits: u16,
        /// Intervals in the whole frame, cut to 16 bits.
        intervals: u16,
    },
    /// An ordered set the port did not ask for (5.3.2).
    Ignored(OrderedSet),
    /// A reset pattern with more than the end of a frame after it: a reset
    /// is the preamble and its 4 K-codes alone (5.3.1.2). Without this
    /// check, a damaged ordered set lets the search run into the payload,
    /// where the bits can show RST-1 RST-1 RST-1 RST-2 at any offset.
    ResetWithData,
    /// A symbol of the payload or CRC is no data symbol (5.3.2.3 item 4), the
    /// packet is longer than `MAX_PAYLOAD` plus the CRC (with a long buffer
    /// lent, longer than the buffer), or the bits ended before the EOP.
    InvalidSymbol,
    /// Fewer than 6 bytes between the ordered set and the EOP: less than a
    /// header (2) and a CRC (4).
    MessageTooShort,
    /// The bytes received do not fit the header: a header and a CRC are 6
    /// bytes, and every data object adds 4.
    LengthMismatch {
        /// Bytes received between the ordered set and the EOP, the CRC
        /// included.
        bytes: u16,
        /// Number of Data Objects of the header (bits 14..12).
        objects: u8,
    },
    /// The CRC does not leave the residual (5.3.1.1.4 item 6).
    Crc,
    /// The PHY lost intervals in this frame ([`RxChunk::overrun`]).
    Overrun,
}

/// The UI is measured over the preamble, which alternates 0 and 1: any 3
/// consecutive intervals of it add up to 2 UI whatever the duty-cycle
/// distortion. The first 4 intervals are the least reliable and are left
/// out.
const UI_FIRST_INTERVAL: u32 = 4;
/// Intervals the UI is measured over, from `UI_FIRST_INTERVAL` on.
const UI_INTERVALS: u32 = 24;
/// The UI those intervals span: 2 UI per 3 intervals.
const UI_SPAN: u32 = 16;
/// Intervals kept before the decoding starts, since the UI has to be known
/// first.
const LEAD_INTERVALS: u32 = UI_FIRST_INTERVAL + UI_INTERVALS;

/// The accepted UI, in ns. tUnitInterval is 3.03 to 3.70 us (5.5.1, Table
/// 5.9); the window is wider for a comparator's edge jitter and the capture
/// clock.
const UI_MIN_NS: u64 = 2_750;
/// The upper end of the window of `UI_MIN_NS`.
const UI_MAX_NS: u64 = 4_000;

/// 1024: the half-bits of the longest frame (`MAX_HALF_BITS`, 862) rounded
/// up to a power of two. A frame with more intervals is no PD frame.
const MAX_INTERVALS: u32 = (MAX_HALF_BITS as u32).next_power_of_two();

/// Bits are unpacked from this many intervals before the first two long
/// ones, rounded down to an even interval. The preamble never has two 0 bits
/// in a row, while SYNC-1 opens with three and RST-1 ends with two after
/// three 1 bits.
const LEAD_IN_INTERVALS: u32 = 10;

/// An ordered set follows the preamble (5.3.2.2), so it has to end
/// within its own 20 bits plus the lead-in, at most one bit per interval.
/// Further on the bits are payload, where a damaged frame can show any
/// pattern at any offset.
const MAX_ORDERED_SET_END: u32 = ORDERED_SET_BITS + LEAD_IN_INTERVALS;

/// Size of the ring of the last intervals (`Decoder::history`): it holds
/// the 28 lead intervals until the UI is known, later the lead-in before the
/// first two long intervals. 32 is the next power of two, so `% HISTORY` is
/// a mask.
const HISTORY: usize = 32;

/// Bits of an ordered set: 4 K-codes of 5 bits.
const ORDERED_SET_BITS: u32 = (ORDERED_SET_SYMBOLS * SYMBOL_BITS) as u32;
/// The most bytes between the ordered set and the EOP of a `Packet`: the
/// payload and the CRC, 34. Without a long buffer the packet's own buffer is
/// this long; with one, a longer packet is a `Frame::Long`.
#[cfg(feature = "raw")]
const WIRE_BYTES: usize = MAX_PAYLOAD + CRC_BYTES;

/// The 20 bits of an ordered set as the decoder's window holds them: the
/// first K-code in the low 5 bits.
const fn pattern(set: [Symbol; 4]) -> u32 {
    set[0].code() as u32
        | (set[1].code() as u32) << SYMBOL_BITS
        | (set[2].code() as u32) << (2 * SYMBOL_BITS)
        | (set[3].code() as u32) << (3 * SYMBOL_BITS)
}

/// The window patterns of the 7 ordered sets, in the order of
/// `OrderedSet::ALL`.
const PATTERNS: [u32; OrderedSet::ALL.len()] = {
    let mut patterns = [0; OrderedSet::ALL.len()];
    let mut i = 0;
    while i < OrderedSet::ALL.len() {
        patterns[i] = pattern(OrderedSet::ALL[i].k_codes());
        i += 1;
    }
    patterns
};

/// Whether `window` can hold an ordered set: every ordered set opens with
/// Sync-1 or RST-1 and the preamble shows neither, so one look at the first
/// symbol skips the search.
#[inline(always)]
const fn may_be_ordered_set(window: u32) -> bool {
    let first = window & SYMBOL_MASK as u32;
    first == Symbol::SYNC_1.code() as u32 || first == Symbol::RST_1.code() as u32
}

/// The ordered set whose pattern `window` holds. Returns `None` if it holds
/// none.
fn ordered_set(window: u32) -> Option<OrderedSet> {
    let i = PATTERNS.iter().position(|&pattern| pattern == window)?;
    Some(OrderedSet::ALL[i])
}

/// The code of EOP, compared with the low 5 bits of `Decoder::symbols`.
const EOP: u32 = Symbol::EOP.code() as u32;

/// Intervals a reset may still have after its last K-code: the trailing
/// edge, 1 UI high when that edge went up, the low hold (5.3.4 items 4 to
/// 6).
const MAX_RESET_TAIL: u32 = 4;

/// Which ordered sets the port takes; the decoder drops the others
/// (`DecodeError::Ignored`, 5.3.2). Hard Reset is always taken.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Receive {
    sops: u8,
    cable_reset: bool,
}

impl Receive {
    /// Takes the SOP* sequences in `sops` and Hard Reset, not Cable Reset.
    pub const fn new(sops: &[Sop]) -> Self {
        let mut mask = 0;
        let mut i = 0;
        while i < sops.len() {
            mask |= 1 << sops[i] as u8;
            i += 1;
        }
        Receive {
            sops: mask,
            cable_reset: false,
        }
    }

    /// Takes Cable Reset too, which only a cable plug receives (7.1.4).
    #[cfg(feature = "codec")]
    pub const fn with_cable_reset(self) -> Self {
        Receive {
            cable_reset: true,
            ..self
        }
    }

    /// True when the PHY passes frames with this ordered set on.
    pub const fn takes(self, set: OrderedSet) -> bool {
        match set {
            OrderedSet::Sop(sop) => self.sops & (1 << sop as u8) != 0,
            OrderedSet::Reset(Reset::Hard) => true,
            OrderedSet::Reset(Reset::Cable) => self.cable_reset,
        }
    }
}

/// Where the decoding of a frame is: looking for the ordered set, in the
/// symbols of a packet, after a reset's K-codes, or done (the verdict is
/// set).
#[derive(Clone, Copy, PartialEq, Eq)]
enum Stage {
    OrderedSet,
    Symbols,
    ResetTail,
    Done,
}

/// Why `Decoder::symbols` stopped before the end of the chunk.
enum Outcome {
    BitsEnded,
    EndOfPacket,
    Invalid,
}

/// What the frame is so far: `Pending` until a reset's K-codes or a
/// packet's EOP, else the reset, the packet or the error that dropped it.
#[derive(Clone, Copy)]
enum Verdict {
    Pending,
    Reset(Reset),
    Packet,
    /// A packet in the long buffer that is no `Packet`.
    #[cfg(feature = "raw")]
    Long {
        crc_ok: bool,
    },
    Rejected(DecodeError),
}

/// Decodes a frame while it arrives: chunks of intervals go in, the frame
/// comes out with the chunk that ends it. The tables are copies kept in this
/// struct, so the receive path never reads them from flash.
pub struct Decoder {
    /// A copy of `crc::TABLE`.
    crc_table: [u32; 256],
    /// A copy of `symbol::DECODE`.
    lut: [u8; SYMBOL_CODES],
    /// The accepted UI in ticks, from `UI_MIN_NS`.
    ui_min: u32,
    /// The accepted UI in ticks, from `UI_MAX_NS`.
    ui_max: u32,
    /// The ordered sets taken.
    receive: Receive,

    /// Intervals of the frame so far, also past `MAX_INTERVALS`.
    intervals: u32,
    /// The PHY lost intervals of this frame.
    overrun: bool,
    /// The last intervals, interval `i` at `i % HISTORY`.
    history: [u32; HISTORY],
    /// Sum of the intervals the UI is measured over.
    ui_sum: u32,
    /// The UI is in the accepted range.
    bit_rate_ok: bool,
    /// An interval longer than this is long, a 0 bit: 3/4 UI.
    threshold: u32,
    /// An interval of 0 or longer than this (1.5 UI) ends the bits.
    frame_end: u32,

    /// No two long intervals in a row yet: the bits may still start over
    /// from the lead-in.
    looking_for_lead_in: bool,
    /// The last interval was long.
    previous_long: bool,

    /// Where the decoding is.
    stage: Stage,
    /// A short interval waits for its second half.
    half: bool,
    /// Bits unpacked since the bits started (or started over).
    bits: u32,
    /// The last 20 bits, the newest in bit 19, for the ordered set search.
    window: u32,
    /// The bits of the next byte's two symbols, the first in bit 0.
    symbols: u32,
    /// How many bits `symbols` holds.
    symbol_bits: u32,
    /// Intervals after a reset's last K-code.
    reset_tail: u32,
    /// The bit at which the ordered set ended.
    ordered_set_end: u32,
    /// Bytes in `packet` so far.
    len: usize,
    /// The CRC register over those bytes.
    crc: Crc,
    /// The bytes as they come, the CRC included.
    packet: PacketBuffer,
    /// What the frame is so far.
    verdict: Verdict,

    /// Downstream's buffer for packets of any length (`set_long_buffer`).
    /// While it is here, every packet's bytes go into it.
    #[cfg(feature = "raw")]
    long: Option<&'static mut [u8]>,
    /// Bytes of the last `Frame::Long` in `long`.
    #[cfg(feature = "raw")]
    long_len: usize,
    /// The most intervals a frame may have: `MAX_INTERVALS`, or what a
    /// packet that fills `long` has.
    #[cfg(feature = "raw")]
    max_intervals: u32,
}

impl Decoder {
    /// A decoder for a PHY whose intervals tick at `rx_tick_hz` (the PHY's
    /// `RX_TICK_HZ`), ready for the first frame and taking the ordered sets
    /// `receive` allows.
    ///
    /// The unit interval it accepts, 2.75 to 4.00 us, is turned into ticks
    /// here.
    pub const fn new(rx_tick_hz: u32, receive: Receive) -> Self {
        let hz = rx_tick_hz as u64;
        Decoder {
            crc_table: crc::TABLE,
            lut: symbol::DECODE,
            ui_min: (UI_MIN_NS * hz).div_ceil(1_000_000_000) as u32,
            ui_max: (UI_MAX_NS * hz / 1_000_000_000) as u32,
            receive,
            intervals: 0,
            overrun: false,
            history: [0; HISTORY],
            ui_sum: 0,
            bit_rate_ok: false,
            threshold: 0,
            frame_end: 0,
            looking_for_lead_in: true,
            previous_long: false,
            stage: Stage::OrderedSet,
            half: false,
            bits: 0,
            window: 0,
            symbols: 0,
            symbol_bits: 0,
            reset_tail: 0,
            ordered_set_end: 0,
            len: 0,
            crc: Crc::new(),
            packet: PacketBuffer::new(),
            verdict: Verdict::Pending,
            #[cfg(feature = "raw")]
            long: None,
            #[cfg(feature = "raw")]
            long_len: 0,
            #[cfg(feature = "raw")]
            max_intervals: MAX_INTERVALS,
        }
    }

    /// Lends the decoder a buffer for packets of any length, up to the size
    /// of `buffer` with the CRC: from the next frame on, every packet goes
    /// into it. One that is a valid `Packet` still comes as
    /// [`Frame::Packet`]; any other one, longer than `MAX_PAYLOAD` and its
    /// CRC, of a length its header does not give (an Unchunked Extended
    /// Message, 6.5.1) or with a bad CRC, comes as [`Frame::Long`], its bytes
    /// in the buffer (`long_bytes`). A frame up to as many intervals as such
    /// a packet has is decoded. Returns the buffer lent before, if any.
    #[cfg(feature = "raw")]
    pub fn set_long_buffer(&mut self, buffer: &'static mut [u8]) -> Option<&'static mut [u8]> {
        let intervals = max_packet_half_bits(buffer.len()).min(u32::MAX as usize) as u32;
        self.max_intervals = intervals.max(MAX_INTERVALS);
        self.long_len = 0;
        self.long.replace(buffer)
    }

    /// Takes the long buffer back; from the next frame on, packets are
    /// limited to `MAX_PAYLOAD` again. Returns `None` if none was lent.
    #[cfg(feature = "raw")]
    pub fn take_long_buffer(&mut self) -> Option<&'static mut [u8]> {
        self.max_intervals = MAX_INTERVALS;
        self.long_len = 0;
        self.long.take()
    }

    /// Whether a long buffer is lent.
    #[cfg(feature = "raw")]
    pub fn has_long_buffer(&self) -> bool {
        self.long.is_some()
    }

    /// The bytes of the last [`Frame::Long`], the CRC included. Read them
    /// before the next `feed`, which writes the next frame over them. Empty
    /// after a `Frame::Packet` and without a long buffer.
    #[cfg(feature = "raw")]
    pub fn long_bytes(&self) -> &[u8] {
        match &self.long {
            Some(long) => &long[..self.long_len.min(long.len())],
            None => &[],
        }
    }

    /// Whether no frame is half decoded: the next chunk starts one.
    #[cfg(feature = "raw")]
    pub fn at_frame_start(&self) -> bool {
        self.intervals == 0
    }

    /// The most intervals a frame may have.
    #[inline(always)]
    const fn max_intervals(&self) -> u32 {
        #[cfg(feature = "raw")]
        return self.max_intervals;
        #[cfg(not(feature = "raw"))]
        MAX_INTERVALS
    }

    /// Drops a frame that will not be finished (the PHY lost it).
    pub fn reset(&mut self) {
        self.next_frame();
    }

    /// Changes the ordered sets taken, from the next ordered set on.
    #[cfg(feature = "codec")]
    pub fn set_receive(&mut self, receive: Receive) {
        self.receive = receive;
    }

    /// Takes the next chunk of the frame on the line and returns the frame
    /// when this chunk ends it. This is the reception hot path: it allocates
    /// nothing, and with feature `hot-section` it is placed in the linker
    /// section `.ok_usbc_pd_hot`.
    ///
    /// # Input
    ///
    /// The intervals of `chunk` ([`RxChunk::intervals`]) are the times
    /// between two edges, in ticks of the PHY's receive clock; a 0 ends the
    /// frame. A frame may come in several chunks, which are fed in order;
    /// the decoder keeps its state between the calls and does not keep the
    /// chunk. Call it for every chunk of the line, one frame after the other.
    ///
    /// # What it does
    ///
    /// 1. The first 28 intervals are kept. The preamble alternates 0 and 1,
    ///    so any 3 consecutive intervals of it add up to 2 UI whatever the
    ///    duty-cycle distortion: intervals 4 to 27 (the first four are not
    ///    used, they are the least reliable) are 16 UI. Their sum gives the
    ///    UI, which has to be in the accepted range (`DecodeError::BitRate`
    ///    otherwise).
    /// 2. From the UI come two limits: an interval longer than 3/4 UI is
    ///    long, a 0 bit; a shorter one is half of a 1 bit, so two of them
    ///    make a 1. A short interval alone before a long one is dropped to
    ///    resync. An interval of 0, or longer than 1.5 UI (twice that
    ///    limit), ends the bits (idle line, or the end marker).
    /// 3. The last 20 bits are compared with the 7 ordered sets
    ///    (5.3.2.2). The bits start at interval 4, where the UI sum starts;
    ///    the first two long intervals in a row, which a preamble does not
    ///    have, restart them from up to 10 intervals before that pair. The
    ///    set has to end within its own 20 bits plus that lead-in, or the
    ///    frame is dropped with `DecodeError::NoOrderedSet`. A set that the
    ///    decoder's [`Receive`] does not take drops it with
    ///    `DecodeError::Ignored`.
    /// 4. After a SOP* sequence the bits are symbols, two per byte (low
    ///    nibble first). The bytes go to the packet's buffer and through the
    ///    CRC as they come. The EOP ends the packet, and then the length
    ///    (at least a header and a CRC, and the header's Number of Data
    ///    Objects) and the CRC are checked.
    /// 5. After a reset only the end of a frame may follow: at most 4 more
    ///    intervals, else `DecodeError::ResetWithData`.
    ///
    /// # Output
    ///
    /// Returns `None` while [`RxChunk::frame_ended`] is false. When it is true,
    /// the frame is over: `Some(Ok(frame))` is a [`Frame::Packet`] (its CRC is
    /// right) or a [`Frame::Reset`], with a long buffer lent also a
    /// `Frame::Long` (`set_long_buffer`); `Some(Err(error))` says why it was
    /// dropped. Either way the decoder is ready for the next frame. A frame of
    /// more than 1024 intervals (with a long buffer, more than a packet that
    /// fills it has) ends in `DecodeError::EdgeCountTooHigh`; a chunk that
    /// starts after that interval is counted but not decoded.
    #[inline(never)]
    #[cfg_attr(feature = "hot-section", unsafe(link_section = ".ok_usbc_pd_hot"))]
    pub fn feed<C: RxChunk>(&mut self, chunk: &C) -> Option<Result<Frame, DecodeError>> {
        self.overrun |= chunk.overrun();
        let mut intervals = chunk.intervals();
        let after_chunk = self.intervals.saturating_add(intervals.len() as u32);
        if self.intervals <= self.max_intervals() {
            while self.intervals < LEAD_INTERVALS {
                let Some(d) = intervals.next() else { break };
                self.lead(d);
            }
            if self.bit_rate_ok {
                self.decode(self.intervals, &mut intervals);
            }
        }
        self.intervals = after_chunk;
        if chunk.frame_ended() {
            Some(self.finish())
        } else {
            None
        }
    }

    /// One of the 28 lead intervals: kept in `history` and, from
    /// `UI_FIRST_INTERVAL` on, added to the UI sum. The last one starts the
    /// decoding (`start`).
    #[inline(always)]
    #[cfg_attr(feature = "hot-section", unsafe(link_section = ".ok_usbc_pd_hot"))]
    fn lead(&mut self, d: u32) {
        let index = self.intervals;
        self.intervals += 1;
        self.history[index as usize % HISTORY] = d;
        if index >= UI_FIRST_INTERVAL {
            // Saturating: an interval is whatever the PHY measured, an idle
            // gap included.
            self.ui_sum = self.ui_sum.saturating_add(d);
        }
        if index == LEAD_INTERVALS - 1 {
            self.start();
        }
    }

    /// Sets the UI and the two interval limits from the lead intervals, and
    /// decodes those intervals when the UI is in range.
    #[cfg_attr(feature = "hot-section", unsafe(link_section = ".ok_usbc_pd_hot"))]
    fn start(&mut self) {
        let ui = self.ui_sum / UI_SPAN;
        self.bit_rate_ok = self.ui_min <= ui && ui <= self.ui_max;
        // A half bit is nominally 1/2 UI and a whole bit 1 UI: the threshold
        // between them sits halfway, at 3/4 UI. An interval twice that, 1.5
        // UI, is no bit at all and ends the frame.
        self.threshold = ui * 3 / 4;
        self.frame_end = self.threshold * 2;
        // The bits start where the UI sum does: the first intervals of a
        // frame are the least reliable, and a preamble may open with two 0
        // bits, which would put the lead-in 64 bits before the ordered set.
        if self.bit_rate_ok {
            let lead = self.history;
            let lead = &lead[UI_FIRST_INTERVAL as usize..LEAD_INTERVALS as usize];
            self.decode(UI_FIRST_INTERVAL, &mut lead.iter().copied());
        }
    }

    /// Decodes `intervals`, `index` being the position of the first one in
    /// the frame: through `preamble` and `lead_in` until the bits start for
    /// good, then `unpack`.
    #[inline(always)]
    #[cfg_attr(feature = "hot-section", unsafe(link_section = ".ok_usbc_pd_hot"))]
    fn decode<I: Iterator<Item = u32>>(&mut self, mut index: u32, intervals: &mut I) {
        while self.looking_for_lead_in {
            let next = if self.stage == Stage::OrderedSet {
                self.preamble(index, intervals)
            } else {
                intervals.next().map(|d| (index, d))
            };
            let Some((at, d)) = next else { return };
            self.lead_in(at, d);
            index = at + 1;
        }
        self.unpack(intervals);
    }

    /// The common case of `lead_in`, in the preamble: no end of the bits, no
    /// two long intervals, no ordered set yet. Returns the first interval
    /// that is none of these, unconsumed, for `lead_in`.
    #[inline(always)]
    #[cfg_attr(feature = "hot-section", unsafe(link_section = ".ok_usbc_pd_hot"))]
    fn preamble<I: Iterator<Item = u32>>(
        &mut self,
        mut index: u32,
        intervals: &mut I,
    ) -> Option<(u32, u32)> {
        let threshold = self.threshold;
        let frame_end = self.frame_end;
        let mut previous_long = self.previous_long;
        let mut half = self.half;
        let mut bits = self.bits;
        let mut window = self.window;
        let mut event = None;
        for d in intervals.by_ref() {
            let long = d > threshold;
            if d.wrapping_sub(1) >= frame_end || (long && previous_long) {
                event = Some((index, d));
                break;
            }
            let (next_half, next_bits, next_window) = if !long && !half {
                (true, bits, window)
            } else {
                let window = (window >> 1) | (u32::from(!long) << (ORDERED_SET_BITS - 1));
                (false, bits + 1, window)
            };
            if next_bits >= ORDERED_SET_BITS && next_bits != bits && may_be_ordered_set(next_window)
            {
                event = Some((index, d));
                break;
            }
            self.history[index as usize % HISTORY] = d;
            index += 1;
            previous_long = long;
            half = next_half;
            bits = next_bits;
            window = next_window;
        }
        self.previous_long = previous_long;
        self.half = half;
        self.bits = bits;
        self.window = window;
        event
    }

    /// Until the first two long intervals (or the end of the bits) the bits
    /// are unpacked from the first interval on; at that pair they start over
    /// from the lead-in before it.
    #[cfg_attr(feature = "hot-section", unsafe(link_section = ".ok_usbc_pd_hot"))]
    fn lead_in(&mut self, index: u32, d: u32) {
        self.history[index as usize % HISTORY] = d;
        if self.ends_bits(d) {
            // No lead-in: the bits ran from the first interval, and an
            // ordered set found on the way counts only near their start.
            self.looking_for_lead_in = false;
            if self.stage != Stage::OrderedSet && self.ordered_set_end > MAX_ORDERED_SET_END {
                self.reject(DecodeError::NoOrderedSet {
                    bits: self.bits as u16,
                    intervals: 0,
                });
            }
        } else {
            let long = d > self.threshold;
            if long && self.previous_long {
                self.looking_for_lead_in = false;
                self.restart_bits();
                let from = index.saturating_sub(LEAD_IN_INTERVALS) & !1;
                let mut lead_in = [0; LEAD_IN_INTERVALS as usize + 1];
                let lead_in = &mut lead_in[..(index - from) as usize];
                for (i, slot) in lead_in.iter_mut().enumerate() {
                    *slot = self.history[(from as usize + i) % HISTORY];
                }
                self.unpack(&mut lead_in.iter().copied());
            }
            self.previous_long = long;
        }
        self.unpack(&mut core::iter::once(d));
    }

    /// Whether interval `d` ends the bits: 0 (the PHY's end marker) or longer
    /// than 1.5 UI (an idle line).
    #[cfg_attr(feature = "hot-section", unsafe(link_section = ".ok_usbc_pd_hot"))]
    fn ends_bits(&self, d: u32) -> bool {
        d.wrapping_sub(1) >= self.frame_end
    }

    /// Starts the bits over: everything after the UI goes back to the start
    /// of a frame.
    #[cfg_attr(feature = "hot-section", unsafe(link_section = ".ok_usbc_pd_hot"))]
    fn restart_bits(&mut self) {
        self.stage = Stage::OrderedSet;
        self.half = false;
        self.bits = 0;
        self.window = 0;
        self.symbols = 0;
        self.symbol_bits = 0;
        self.reset_tail = 0;
        self.ordered_set_end = 0;
        self.len = 0;
        self.crc = Crc::new();
        self.verdict = Verdict::Pending;
    }

    /// Runs `intervals` through the stage the frame is in; a stage that ends
    /// hands the rest to the next one.
    #[inline(always)]
    #[cfg_attr(feature = "hot-section", unsafe(link_section = ".ok_usbc_pd_hot"))]
    fn unpack<I: Iterator<Item = u32>>(&mut self, intervals: &mut I) {
        if self.stage == Stage::OrderedSet {
            self.ordered_set(intervals);
        }
        if self.stage == Stage::Symbols {
            self.symbols(intervals);
        }
        if self.stage == Stage::ResetTail {
            self.reset_tail(intervals);
        }
    }

    /// After a reset's K-codes: counts the intervals up to the end of the
    /// bits; more than `MAX_RESET_TAIL` drop the frame.
    #[cfg_attr(feature = "hot-section", unsafe(link_section = ".ok_usbc_pd_hot"))]
    fn reset_tail<I: Iterator<Item = u32>>(&mut self, intervals: &mut I) {
        for d in intervals.by_ref() {
            if self.ends_bits(d) {
                self.stage = Stage::Done;
                return;
            }
            self.reset_tail += 1;
            if self.reset_tail > MAX_RESET_TAIL {
                self.reject(DecodeError::ResetWithData);
                return;
            }
        }
    }

    /// Unpacks bits until the window holds an ordered set, the bits end, or
    /// the set can no longer end in time (`MAX_ORDERED_SET_END`). A long
    /// interval is a 0, two short ones a 1; a lone short one before a long
    /// one is dropped to resync. The state lives in locals while the loop
    /// runs, so it stays in registers.
    #[inline(always)]
    #[cfg_attr(feature = "hot-section", unsafe(link_section = ".ok_usbc_pd_hot"))]
    fn ordered_set<I: Iterator<Item = u32>>(&mut self, intervals: &mut I) {
        let threshold = self.threshold;
        let frame_end = self.frame_end;
        let mut half = self.half;
        let mut bits = self.bits;
        let mut window = self.window;
        let mut found = None;
        let mut ended = false;
        let last_end = if self.looking_for_lead_in {
            u32::MAX
        } else {
            MAX_ORDERED_SET_END
        };
        for d in intervals.by_ref() {
            if d.wrapping_sub(1) >= frame_end {
                ended = true;
                break;
            }
            let long = d > threshold;
            if !long && !half {
                half = true;
                continue;
            }
            half = false;
            bits += 1;
            window = (window >> 1) | (u32::from(!long) << (ORDERED_SET_BITS - 1));
            if bits >= ORDERED_SET_BITS && may_be_ordered_set(window) {
                found = ordered_set(window);
                if found.is_some() {
                    break;
                }
            }
            if bits >= last_end {
                ended = true;
                break;
            }
        }
        self.half = half;
        self.bits = bits;
        self.window = window;
        self.ordered_set_end = bits;
        match found {
            Some(set) if !self.receive.takes(set) => self.reject(DecodeError::Ignored(set)),
            Some(OrderedSet::Sop(sop)) => {
                self.packet.set_sop(sop);
                self.stage = Stage::Symbols;
            }
            Some(OrderedSet::Reset(reset)) => {
                self.verdict = Verdict::Reset(reset);
                self.stage = Stage::ResetTail;
            }
            None if ended => self.bits_ended(),
            None => {}
        }
    }

    /// Unpacks the symbols of a packet into bytes, through the CRC, up to
    /// EOP. Two symbols make a byte. EOP can only come where a byte would
    /// start; it is checked once the next 5 bits are in too, or when the
    /// bits end.
    #[inline(always)]
    #[cfg_attr(feature = "hot-section", unsafe(link_section = ".ok_usbc_pd_hot"))]
    fn symbols<I: Iterator<Item = u32>>(&mut self, intervals: &mut I) {
        let threshold = self.threshold;
        let frame_end = self.frame_end;
        let mut half = self.half;
        let mut symbols = self.symbols;
        let mut symbol_bits = self.symbol_bits;
        let mut len = self.len;
        let mut crc = self.crc;
        let lut = &self.lut;
        let table = &self.crc_table;
        // With a long buffer lent the bytes go there, else into the packet:
        // the bound below is the length of the one in use.
        #[cfg(feature = "raw")]
        let bytes: &mut [u8] = match self.long.as_deref_mut() {
            Some(long) => long,
            None => self.packet.bytes_mut(),
        };
        #[cfg(not(feature = "raw"))]
        let bytes: &mut [u8] = self.packet.bytes_mut();
        let mut outcome = None;
        for d in intervals.by_ref() {
            if d.wrapping_sub(1) >= frame_end {
                outcome = Some(Outcome::BitsEnded);
                break;
            }
            let long = d > threshold;
            if !long && !half {
                half = true;
                continue;
            }
            half = false;
            symbols |= u32::from(!long) << symbol_bits;
            symbol_bits += 1;
            if symbol_bits < 2 * SYMBOL_BITS as u32 {
                continue;
            }
            if symbols & SYMBOL_MASK as u32 == EOP {
                outcome = Some(Outcome::EndOfPacket);
                break;
            }
            let low = lut[(symbols & SYMBOL_MASK as u32) as usize];
            let high = lut[((symbols >> SYMBOL_BITS) & SYMBOL_MASK as u32) as usize];
            if low | high == NOT_DATA || len >= bytes.len() {
                outcome = Some(Outcome::Invalid);
                break;
            }
            let byte = low | (high << 4);
            bytes[len] = byte;
            len += 1;
            crc = crc.feed(byte, table);
            symbols = 0;
            symbol_bits = 0;
        }
        self.half = half;
        self.symbols = symbols;
        self.symbol_bits = symbol_bits;
        self.len = len;
        self.crc = crc;
        match outcome {
            Some(Outcome::BitsEnded) => self.bits_ended(),
            Some(Outcome::EndOfPacket) => self.end_of_packet(),
            Some(Outcome::Invalid) => self.reject(DecodeError::InvalidSymbol),
            None => {}
        }
    }

    /// The bits ended (end marker or idle line): what that means in the
    /// stage the frame is in.
    #[cfg_attr(feature = "hot-section", unsafe(link_section = ".ok_usbc_pd_hot"))]
    fn bits_ended(&mut self) {
        match self.stage {
            Stage::OrderedSet => self.reject(DecodeError::NoOrderedSet {
                bits: self.bits as u16,
                intervals: 0,
            }),
            Stage::Symbols
                if self.symbol_bits >= SYMBOL_BITS as u32
                    && self.symbols & SYMBOL_MASK as u32 == EOP =>
            {
                self.end_of_packet()
            }
            Stage::Symbols => self.reject(DecodeError::InvalidSymbol),
            Stage::ResetTail => self.stage = Stage::Done,
            Stage::Done => {}
        }
    }

    /// Drops the frame with `error`; the rest of it is not decoded.
    #[cfg_attr(feature = "hot-section", unsafe(link_section = ".ok_usbc_pd_hot"))]
    fn reject(&mut self, error: DecodeError) {
        self.verdict = Verdict::Rejected(error);
        self.stage = Stage::Done;
    }

    /// After EOP: checks the length against the header and the CRC
    /// (5.3.1.1.4 item 6).
    #[cfg_attr(feature = "hot-section", unsafe(link_section = ".ok_usbc_pd_hot"))]
    fn end_of_packet(&mut self) {
        self.stage = Stage::Done;
        let len = self.len;
        #[cfg(feature = "raw")]
        if self.long.is_some() {
            self.end_of_long_packet();
            return;
        }
        if len < HEADER_BYTES + CRC_BYTES {
            self.verdict = Verdict::Rejected(DecodeError::MessageTooShort);
            return;
        }
        let bytes = self.packet.bytes_mut();
        let objects = Header::objects_in_second_byte(bytes[1]);
        if len != message_bytes(usize::from(objects)) + CRC_BYTES {
            self.verdict = Verdict::Rejected(DecodeError::LengthMismatch {
                bytes: len.min(usize::from(u16::MAX)) as u16,
                objects,
            });
            return;
        }
        if !self.crc.is_residue() {
            self.verdict = Verdict::Rejected(DecodeError::Crc);
            return;
        }
        self.packet.set_payload_len(len - CRC_BYTES);
        self.verdict = Verdict::Packet;
    }

    /// After EOP with the long buffer lent: a valid `Packet` is copied out of
    /// it, anything else stays there as a `Frame::Long`.
    #[cfg(feature = "raw")]
    #[inline(never)]
    fn end_of_long_packet(&mut self) {
        let len = self.len;
        let crc_ok = len >= CRC_BYTES && self.crc.is_residue();
        let Some(long) = self.long.as_deref() else {
            return;
        };
        let objects = long
            .get(1)
            .map_or(0, |&byte| Header::objects_in_second_byte(byte));
        let packet = (HEADER_BYTES + CRC_BYTES..=WIRE_BYTES).contains(&len)
            && len == message_bytes(usize::from(objects)) + CRC_BYTES
            && crc_ok;
        if packet {
            self.packet.bytes_mut()[..len].copy_from_slice(&long[..len]);
            self.packet.set_payload_len(len - CRC_BYTES);
            self.long_len = 0;
            self.verdict = Verdict::Packet;
        } else {
            self.long_len = len;
            self.verdict = Verdict::Long { crc_ok };
        }
    }

    /// The result of the frame at its end, the reasons in the order of
    /// `DecodeError`'s doc; then the decoder is ready for the next frame.
    #[cfg_attr(feature = "hot-section", unsafe(link_section = ".ok_usbc_pd_hot"))]
    fn finish(&mut self) -> Result<Frame, DecodeError> {
        if self.stage != Stage::Done {
            self.bits_ended();
        }
        let result = if self.overrun {
            Err(DecodeError::Overrun)
        } else if self.intervals < LEAD_INTERVALS || self.intervals > self.max_intervals() {
            // One check on the way of every frame; which one only here.
            if self.intervals < LEAD_INTERVALS {
                Err(DecodeError::EdgeCountTooLow)
            } else {
                Err(DecodeError::EdgeCountTooHigh)
            }
        } else if !self.bit_rate_ok {
            Err(DecodeError::BitRate)
        } else {
            match self.verdict {
                Verdict::Packet => Ok(Frame::Packet(self.packet.to_packet())),
                #[cfg(feature = "raw")]
                Verdict::Long { crc_ok } => Ok(Frame::Long {
                    sop: self.packet.sop(),
                    len: self.long_len,
                    crc_ok,
                }),
                Verdict::Reset(reset) => Ok(Frame::Reset(reset)),
                Verdict::Rejected(DecodeError::NoOrderedSet { bits, .. }) => {
                    Err(DecodeError::NoOrderedSet {
                        bits,
                        intervals: self.intervals as u16,
                    })
                }
                Verdict::Rejected(error) => Err(error),
                Verdict::Pending => Err(DecodeError::InvalidSymbol),
            }
        };
        self.next_frame();
        result
    }

    /// Clears the state of the frame for the next one.
    #[cfg_attr(feature = "hot-section", unsafe(link_section = ".ok_usbc_pd_hot"))]
    fn next_frame(&mut self) {
        self.intervals = 0;
        self.overrun = false;
        self.ui_sum = 0;
        self.bit_rate_ok = false;
        self.looking_for_lead_in = true;
        self.previous_long = false;
        self.restart_bits();
    }
}

error_texts!(DecodeError {
    DecodeError::EdgeCountTooLow => "too few edges for the preamble",
    DecodeError::EdgeCountTooHigh => "more edges than a frame has",
    DecodeError::BitRate => "the bit rate is out of range",
    DecodeError::NoOrderedSet { .. } => "no ordered set behind the preamble",
    DecodeError::Ignored(_) => "an ordered set the port did not ask for",
    DecodeError::ResetWithData => "a reset with data after it",
    DecodeError::InvalidSymbol => "an invalid symbol",
    DecodeError::MessageTooShort => "shorter than a header and a CRC",
    DecodeError::LengthMismatch { .. } => "the length does not fit the header",
    DecodeError::Crc => "a bad CRC",
    DecodeError::Overrun => "the PHY lost intervals",
});
