//! BMC, the line coding of the CC wire (PD 3.2 5.3.4, 5.3.1.1.1): `HalfBits`
//! holds the line levels of a whole frame, two per bit (one per half UI):
//! the preamble, the symbols of a `Symbols` or a `Frame`, and the end of
//! the frame. Only the transmit side is here; the decoder is the reception
//! side.
//!
//! # The end of a frame
//!
//! A BMC receiver tells a bit by the time to the next edge, so the last bit
//! of EOP (a 0: one UI without a middle edge) is read only once another
//! edge ends it. The transmitter therefore sends one more edge and holds
//! it for 1 UI, which on the line is one more 0 bit (5.3.4 item 4). The
//! frame has to end low (items 5 and 6): when that bit leaves the line
//! high, a second 0 bit follows, low. So the end of a frame is 2 half-bits
//! (low, low) after a high line and 4 (high, high, low, low) after a low
//! one.
//!
//! # Layout
//!
//! Half-bit `i` of a frame is bit `i % 32` of word `i / 32`, 1 for high:
//! the first half-bit on the wire is bit 0 of word 0. The bits after the
//! last half-bit are 0. `HalfBits::words`, `LongHalfBits::words` and
//! `CcPhy::prepare_from` use this layout.
//!
//! The module is `pub` with feature `codec`, `pub(crate)` without it; the
//! constructors of data that is not valid BMC (`HalfBits::from_levels`,
//! `LongHalfBits`) need feature `raw`.

use super::frame::{CRC_BYTES, Frame, MAX_PAYLOAD, Sop};
#[cfg(feature = "codec")]
use super::symbol::Symbols;
use super::symbol::{
    EOP_SYMBOLS, ORDERED_SET_SYMBOLS, SYMBOL_BITS, SYMBOL_CODES, SYMBOL_MASK, Symbol,
};

/// Bits in the preamble: 64, alternating 0 and 1, starting with a 0
/// (5.3.1.1.1).
pub const PREAMBLE_BITS: usize = 64;

/// Half-bits of the longest frame a `HalfBits` holds, 862. That is a packet
/// with the longest payload (`MAX_PAYLOAD`, 30 bytes: the header and 7 data
/// objects): 64 bits of preamble and 73 symbols of 5 bits (4 of the ordered
/// set, 68 for the 34 bytes of payload and CRC, EOP), 429 bits or 858
/// half-bits, and 4 for the longer end of the frame. Longer frames
/// (Unchunked Extended Messages) go in `LongHalfBits`.
pub const MAX_HALF_BITS: usize = max_packet_half_bits(MAX_PAYLOAD);

/// Half-bits of the longer end of a frame (see the module docs).
const MAX_END_HALF_BITS: usize = 4;

/// The largest number of half-bits of a packet with `payload_len` bytes of
/// payload: the preamble, the ordered set, two symbols per byte of payload
/// and CRC, EOP, two half-bits per bit, and the longer end of the frame.
pub const fn max_packet_half_bits(payload_len: usize) -> usize {
    let symbols = ORDERED_SET_SYMBOLS + 2 * (payload_len + CRC_BYTES) + EOP_SYMBOLS;
    2 * (PREAMBLE_BITS + SYMBOL_BITS * symbols) + MAX_END_HALF_BITS
}

/// The half-bits in one word of the layout.
pub(crate) const WORD_BITS: usize = u32::BITS as usize;
/// The half-bits of one symbol: two per bit.
const SYMBOL_HALF_BITS: usize = 2 * SYMBOL_BITS;

/// Words of `HalfBits`: 27 for `MAX_HALF_BITS`.
const WORDS: usize = MAX_HALF_BITS.div_ceil(WORD_BITS);

/// A whole frame as it goes on the CC line: the BMC levels of the preamble,
/// the symbols and the end of the frame, at most `MAX_HALF_BITS`, in the
/// module's Layout. `CcPhy::prepare` turns it into the PHY's own transmit
/// format.
#[derive(Clone, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct HalfBits {
    words: [u32; WORDS],
    len: u16,
}

impl HalfBits {
    /// An empty frame, for `Default`; frames come from `From<&Frame>` and
    /// `From<&Symbols>`.
    pub const fn new() -> Self {
        HalfBits {
            words: [0; WORDS],
            len: 0,
        }
    }

    /// The number of half-bits.
    pub const fn len(&self) -> usize {
        self.len as usize
    }

    /// True when there are no half-bits.
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// The words that hold the half-bits, in the module's Layout: as many
    /// as `len` needs.
    pub fn words(&self) -> &[u32] {
        used_words(&self.words, self.len())
    }

    /// The levels in the order they go on the wire, `true` for high.
    pub fn iter(&self) -> impl Iterator<Item = bool> + '_ {
        levels(&self.words, self.len())
    }

    /// Half-bits from any sequence of levels, `true` for high; they need not
    /// form valid BMC. Returns `None` if there are more than
    /// `MAX_HALF_BITS`.
    #[cfg(feature = "raw")]
    pub fn from_levels(levels: impl IntoIterator<Item = bool>) -> Option<Self> {
        let mut out = HalfBits::new();
        out.len = write_levels(&mut out.words, MAX_HALF_BITS, levels)? as u16;
        Some(out)
    }
}

/// The words the first `len` half-bits take in `words`, in the module's
/// Layout. Shared by `HalfBits` and `LongHalfBits`.
fn used_words(words: &[u32], len: usize) -> &[u32] {
    &words[..len.div_ceil(WORD_BITS)]
}

/// The levels of the first `len` half-bits in `words`, `true` for high.
fn levels(words: &[u32], len: usize) -> impl Iterator<Item = bool> + '_ {
    (0..len).map(move |i| (words[i / WORD_BITS] >> (i % WORD_BITS)) & 1 == 1)
}

/// Writes `levels` into the zeroed `words`, at most `limit` of them, and
/// returns how many there were. Returns `None` if there are more than
/// `limit`.
#[cfg(feature = "raw")]
fn write_levels(
    words: &mut [u32],
    limit: usize,
    levels: impl IntoIterator<Item = bool>,
) -> Option<usize> {
    let mut len = 0;
    for high in levels {
        if len == limit {
            return None;
        }
        words[len / WORD_BITS] |= u32::from(high) << (len % WORD_BITS);
        len += 1;
    }
    Some(len)
}

impl Default for HalfBits {
    fn default() -> Self {
        Self::new()
    }
}

/// BMC of one bit from line level `level`: an edge at the start of the bit,
/// a second one in its middle for a 1. Returns the two half-bits and the
/// level after the bit.
const fn bmc_bit(level: bool, one: bool) -> (bool, bool, bool) {
    let first = !level;
    let second = first ^ one;
    (first, second, second)
}

/// BMC of every 5-bit code, so that the writer looks a symbol up instead of
/// coding it bit by bit. Entry `code` holds the 10 half-bits of the symbol
/// sent from a high line, the first in bit 0, and in bit 10 the level the
/// line is left at, where the next symbol starts. From a low line every
/// level is the other one, so the writer flips the entry (XOR `0x7FF`).
const SYMBOL_BMC: [u16; SYMBOL_CODES] = symbol_bmc();
/// The half-bits of an entry of `SYMBOL_BMC`, bits 9..0.
const HALF_BITS_MASK: u32 = (1 << SYMBOL_HALF_BITS) - 1;
/// A whole entry of `SYMBOL_BMC`, the level after it in bit 10 included: what
/// a low line flips.
const ENTRY_MASK: u32 = (1 << (SYMBOL_HALF_BITS + 1)) - 1;

/// Builds `SYMBOL_BMC` with `bmc_bit`.
const fn symbol_bmc() -> [u16; SYMBOL_CODES] {
    let mut table = [0u16; SYMBOL_CODES];
    let mut code = 0;
    while code < SYMBOL_CODES {
        let mut level = true;
        let mut entry = 0u16;
        let mut bit = 0;
        while bit < SYMBOL_BITS {
            let (first, second, after) = bmc_bit(level, (code >> bit) & 1 == 1);
            entry |= (first as u16) << (2 * bit) | (second as u16) << (2 * bit + 1);
            level = after;
            bit += 1;
        }
        table[code] = entry | (level as u16) << SYMBOL_HALF_BITS;
        code += 1;
    }
    table
}

/// Words the preamble fills exactly (128 half-bits, 4 words); the symbols
/// start in the next word.
const PREAMBLE_WORDS: usize = 2 * PREAMBLE_BITS / WORD_BITS;
const _: () = assert!((2 * PREAMBLE_BITS).is_multiple_of(WORD_BITS));

/// The preamble from a high line, alternating 0 and 1 from a 0. It ends high
/// again, so the symbols after it start from a high line.
const PREAMBLE: [u32; PREAMBLE_WORDS] = preamble();

/// Builds `PREAMBLE`; the assert checks that it ends high.
const fn preamble() -> [u32; PREAMBLE_WORDS] {
    let mut words = [0u32; PREAMBLE_WORDS];
    let mut level = true;
    let mut bit = 0;
    while bit < PREAMBLE_BITS {
        let (first, second, after) = bmc_bit(level, bit % 2 == 1);
        words[2 * bit / WORD_BITS] |= (first as u32) << (2 * bit % WORD_BITS)
            | (second as u32) << ((2 * bit + 1) % WORD_BITS);
        level = after;
        bit += 1;
    }
    assert!(level);
    words
}

/// Appends symbols to the preamble, ten half-bits at a time, into zeroed
/// words that hold the whole frame: `HalfBits`, or a buffer from downstream
/// (`LongHalfBits`).
struct BmcWriter<'w> {
    words: &'w mut [u32],
    /// Half-bits not yet in `words`, the first in bit 0.
    pending: u64,
    /// How many half-bits `pending` holds.
    pending_bits: u32,
    /// The word `pending` goes to next.
    word: usize,
    /// The line level after the last half-bit.
    high: bool,
}

impl<'w> BmcWriter<'w> {
    /// Writes the preamble into `words`; the symbols follow.
    #[inline(always)]
    fn new(words: &'w mut [u32]) -> Self {
        words[..PREAMBLE_WORDS].copy_from_slice(&PREAMBLE);
        BmcWriter {
            words,
            pending: 0,
            pending_bits: 0,
            word: PREAMBLE_WORDS,
            high: true,
        }
    }

    /// Appends the 10 half-bits of symbol `code` from the current level.
    #[inline(always)]
    fn symbol(&mut self, code: u8) {
        let flip = if self.high { 0 } else { ENTRY_MASK };
        let entry = u32::from(SYMBOL_BMC[usize::from(code & SYMBOL_MASK)]) ^ flip;
        self.high = entry >> SYMBOL_HALF_BITS & 1 == 1;
        self.pending |= u64::from(entry & HALF_BITS_MASK) << self.pending_bits;
        self.pending_bits += SYMBOL_HALF_BITS as u32;
        if self.pending_bits >= u32::BITS {
            self.words[self.word] = self.pending as u32;
            self.word += 1;
            self.pending >>= u32::BITS;
            self.pending_bits -= u32::BITS;
        }
    }

    /// Writes the end of the frame (see the module docs; 5.3.4 items 4 to
    /// 6): two low half-bits (`0b00`) after a high line, two high and two
    /// low (`0b0011`, the first level in bit 0) after a low one. The last
    /// UI low, about 3.3 us, covers tHoldLowBMC (at least 1 us after the
    /// last falling edge); the PHY then lets CC go, within tEndDriveBMC
    /// (23 us, Table 5.10). Returns the number of half-bits.
    fn finish(mut self) -> usize {
        let (tail, tail_bits) = if self.high { (0b00, 2) } else { (0b0011, 4) };
        self.pending |= tail << self.pending_bits;
        self.pending_bits += tail_bits;
        self.words[self.word] = self.pending as u32;
        if self.pending_bits > u32::BITS {
            self.words[self.word + 1] = (self.pending >> u32::BITS) as u32;
        }
        WORD_BITS * self.word + self.pending_bits as usize
    }

    /// Appends a packet: the ordered set, two symbols per byte of `payload`
    /// and then of `crc` (low nibble first), and EOP. The one encoding of a
    /// packet, for `HalfBits` and `LongHalfBits` alike. `HalfBits` hands the
    /// payload and the CRC in one slice (one loop), `LongHalfBits` apart, as
    /// a chained iterator is slower than either.
    #[inline(always)]
    fn packet(
        &mut self,
        sop: Sop,
        payload: impl IntoIterator<Item = u8>,
        crc: impl IntoIterator<Item = u8>,
    ) {
        for symbol in sop.k_codes() {
            self.symbol(symbol.code());
        }
        for byte in payload {
            self.byte(byte);
        }
        for byte in crc {
            self.byte(byte);
        }
        self.symbol(Symbol::EOP.code());
    }

    /// Appends the two symbols of `byte`, low nibble first.
    #[inline(always)]
    fn byte(&mut self, byte: u8) {
        self.symbol(Symbol::data(byte).code());
        self.symbol(Symbol::data(byte >> 4).code());
    }
}

// A trait impl cannot be `pub(crate)`: the crate builds frames with
// `from_frame` and `from_symbols`, which exist without `codec`, and
// downstream gets these two `From`s with it.

#[cfg(feature = "codec")]
impl From<&Symbols> for HalfBits {
    fn from(symbols: &Symbols) -> Self {
        HalfBits::from_symbols(symbols)
    }
}

#[cfg(feature = "codec")]
impl From<&Frame> for HalfBits {
    fn from(frame: &Frame) -> Self {
        HalfBits::from_frame(frame)
    }
}

impl HalfBits {
    /// Writes `symbols` behind the preamble and ends the frame.
    #[cfg(feature = "codec")]
    pub(crate) fn from_symbols(symbols: &Symbols) -> Self {
        let mut out = HalfBits::new();
        let mut writer = BmcWriter::new(&mut out.words);
        for symbol in symbols.as_slice() {
            writer.symbol(symbol.code());
        }
        out.len = writer.finish() as u16;
        out
    }

    /// The same half-bits as `Frame` -> `Symbols` -> `HalfBits`, without
    /// the symbols in between.
    pub(crate) fn from_frame(frame: &Frame) -> Self {
        let mut out = HalfBits::new();
        let mut writer = BmcWriter::new(&mut out.words);
        match frame {
            Frame::Packet(packet) => {
                writer.packet(packet.sop(), packet.wire_bytes().iter().copied(), [])
            }
            Frame::Reset(reset) => {
                for symbol in reset.k_codes() {
                    writer.symbol(symbol.code());
                }
            }
            // Its bytes are in the decoder's buffer, not here.
            #[cfg(feature = "raw")]
            Frame::Long { .. } => {}
        }
        out.len = writer.finish() as u16;
        out
    }
}

/// A frame longer than `HalfBits` holds, in a buffer downstream lends:
/// packets with more than `MAX_PAYLOAD` bytes of payload (an Unchunked
/// Extended Message carries up to 260), or any levels for a test. Core does
/// not allocate, so the words come from downstream; they are laid out as in
/// the module's Layout. Use `HalfBits` for every frame that fits in it.
///
/// The buffer is `&'static mut`: it goes through the port's channel to the
/// port task (`RawHandle::inject`) and comes back with `put_back`, and the
/// links' channels hold no borrowed data. A lifetime instead would reach
/// into `PortLink`, `RawHandle` and every link.
#[cfg(feature = "raw")]
#[derive(Debug)]
pub struct LongHalfBits {
    /// The words downstream lent, zeroed and then written.
    buffer: &'static mut [u32],
    /// The number of half-bits in `buffer`.
    len: usize,
}

#[cfg(feature = "raw")]
impl LongHalfBits {
    /// Words a buffer needs for a packet with `payload_len` bytes of payload.
    pub const fn words_for(payload_len: usize) -> usize {
        max_packet_half_bits(payload_len).div_ceil(WORD_BITS)
    }

    /// A packet of any length with the CRC given (`Crc` over the payload for a
    /// valid one).
    ///
    /// # Errors
    ///
    /// Returns `Err` with the buffer if it is shorter than `words_for` the
    /// payload.
    pub fn packet(
        sop: Sop,
        payload: &[u8],
        crc: u32,
        buffer: &'static mut [u32],
    ) -> Result<Self, &'static mut [u32]> {
        if buffer.len() < Self::words_for(payload.len()) {
            return Err(buffer);
        }
        buffer.fill(0);
        let mut writer = BmcWriter::new(buffer);
        writer.packet(sop, payload.iter().copied(), crc.to_le_bytes());
        let len = writer.finish();
        Ok(LongHalfBits { buffer, len })
    }

    /// Half-bits from any sequence of levels, `true` for high; they need not
    /// form valid BMC. The buffer is zeroed first.
    ///
    /// # Errors
    ///
    /// Returns `Err` with the buffer if the levels do not fit in it.
    pub fn from_levels(
        levels: impl IntoIterator<Item = bool>,
        buffer: &'static mut [u32],
    ) -> Result<Self, &'static mut [u32]> {
        buffer.fill(0);
        let limit = WORD_BITS * buffer.len();
        match write_levels(buffer, limit, levels) {
            Some(len) => Ok(LongHalfBits { buffer, len }),
            None => Err(buffer),
        }
    }

    /// The number of half-bits.
    pub const fn len(&self) -> usize {
        self.len
    }

    /// True when there are no half-bits.
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// The words that hold the half-bits, in the module's Layout: as many
    /// as `len` needs.
    pub fn words(&self) -> &[u32] {
        used_words(self.buffer, self.len)
    }

    /// The levels in the order they go on the wire, `true` for high.
    pub fn iter(&self) -> impl Iterator<Item = bool> + '_ {
        levels(self.buffer, self.len)
    }

    /// Gives the whole buffer back, not only the words in use.
    pub fn into_buffer(self) -> &'static mut [u32] {
        self.buffer
    }
}
