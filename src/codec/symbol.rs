//! The symbols of the line code (PD 3.2 5.3.1.1.2, Table 5.2): the 4b5b data
//! symbols and the K-codes, and `Symbols`, the symbols of a whole frame
//! behind the preamble. `DECODE` is the table from a symbol code to its
//! nibble.
//!
//! The module is `pub` with feature `codec`, `pub(crate)` without it; the
//! constructors of arbitrary symbols (`Symbol::from_code`,
//! `Symbols::from_slice`) need feature `raw`.

#[cfg(feature = "codec")]
use super::frame::{CRC_BYTES, Frame, MAX_PAYLOAD};

/// A 5-bit symbol of the line code (5.3.1.1.2, Table 5.2): a 4b5b data symbol
/// or a K-code. With `raw`, also any other 5-bit value (`from_code`), the
/// error codes of Table 5.2 included.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Symbol(u8);

/// Bits of one line symbol: 4b5b sends every 4-bit nibble as a 5-bit
/// symbol (5.3.1.1.2, Table 5.2), and the K-codes are 5 bits too.
pub const SYMBOL_BITS: usize = 5;
/// The codes a symbol of `SYMBOL_BITS` bits can have, 32: the size of the
/// tables indexed by a symbol.
pub const SYMBOL_CODES: usize = 1 << SYMBOL_BITS;
/// The mask of the bits of one symbol.
pub const SYMBOL_MASK: u8 = (SYMBOL_CODES - 1) as u8;

/// The 4b5b data symbols (5.3.1.1.2, Table 5.2), indexed by the nibble
/// each one encodes. A byte is two symbols, the low nibble first.
const DATA: [Symbol; 16] = [
    Symbol(0b11110), // 0x0
    Symbol(0b01001), // 0x1
    Symbol(0b10100), // 0x2
    Symbol(0b10101), // 0x3
    Symbol(0b01010), // 0x4
    Symbol(0b01011), // 0x5
    Symbol(0b01110), // 0x6
    Symbol(0b01111), // 0x7
    Symbol(0b10010), // 0x8
    Symbol(0b10011), // 0x9
    Symbol(0b10110), // 0xA
    Symbol(0b10111), // 0xB
    Symbol(0b11010), // 0xC
    Symbol(0b11011), // 0xD
    Symbol(0b11100), // 0xE
    Symbol(0b11101), // 0xF
];

/// The entry of `DECODE` for the 16 codes that are not data: the K-codes
/// and the error codes of Table 5.2.
pub const NOT_DATA: u8 = 0xFF;

/// The inverse of `DATA`: the nibble of each 5-bit code, `NOT_DATA` for the
/// K-codes and the error codes.
pub const DECODE: [u8; SYMBOL_CODES] = decode_table();

const fn decode_table() -> [u8; SYMBOL_CODES] {
    let mut table = [NOT_DATA; SYMBOL_CODES];
    let mut nibble = 0;
    while nibble < 16 {
        table[DATA[nibble].0 as usize] = nibble as u8;
        nibble += 1;
    }
    table
}

/// K-codes (5.3.1.1.2, Table 5.2): 5-bit symbols that are not data, used
/// only in the ordered sets (Tables 5.3, 5.4) and at the end of a packet.
impl Symbol {
    /// Starts every SOP*; also in Cable Reset.
    pub const SYNC_1: Symbol = Symbol(0b11000);
    /// Ends SOP and SOP''_Debug.
    pub const SYNC_2: Symbol = Symbol(0b10001);
    /// Marks the cable plugs' SOP' and SOP'' and both Debug sets; also in
    /// Cable Reset.
    pub const SYNC_3: Symbol = Symbol(0b00110);
    /// Starts Hard Reset and Cable Reset.
    pub const RST_1: Symbol = Symbol(0b00111);
    /// Ends Hard Reset; also in SOP'_Debug and SOP''_Debug.
    pub const RST_2: Symbol = Symbol(0b11001);
    /// Ends a packet: the symbol after the CRC (5.3.1.1).
    pub const EOP: Symbol = Symbol(0b01101);
}

impl Symbol {
    /// The data symbol for the low 4 bits of `nibble`.
    pub const fn data(nibble: u8) -> Symbol {
        DATA[(nibble & 0x0F) as usize]
    }

    /// The 5-bit code; bit 0 goes on the wire first.
    pub const fn code(self) -> u8 {
        self.0
    }

    /// The data nibble this symbol stands for. Returns `None` for a K-code
    /// or an error code.
    #[cfg(feature = "codec")]
    pub const fn nibble(self) -> Option<u8> {
        match DECODE[self.0 as usize] {
            NOT_DATA => None,
            nibble => Some(nibble),
        }
    }

    /// The symbol made of the low 5 bits of `code`, whatever it is: a data
    /// symbol, a K-code or an error code of Table 5.2.
    #[cfg(feature = "raw")]
    pub const fn from_code(code: u8) -> Symbol {
        Symbol(code & SYMBOL_MASK)
    }
}

/// K-codes of an ordered set (5.3.2.2).
pub(crate) const ORDERED_SET_SYMBOLS: usize = 4;

/// Symbols after the CRC of a packet: EOP alone (5.3.1.1.5).
pub(crate) const EOP_SYMBOLS: usize = 1;

/// Symbols of the longest packet after the preamble: the ordered set, two
/// symbols per byte of payload and CRC, and EOP.
#[cfg(feature = "codec")]
pub const MAX_SYMBOLS: usize = ORDERED_SET_SYMBOLS + 2 * (MAX_PAYLOAD + CRC_BYTES) + EOP_SYMBOLS;

/// The symbols of one frame, after the preamble: the ordered set, for a
/// packet the two symbols of every byte of the payload and CRC (low nibble
/// first) and the EOP, for a reset the ordered set alone. At most
/// `MAX_SYMBOLS`. `From<&Frame>` builds them; with `raw`, `from_slice` takes
/// any sequence.
#[cfg(feature = "codec")]
#[derive(Clone, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Symbols {
    symbols: [Symbol; MAX_SYMBOLS],
    len: u8,
}

#[cfg(feature = "codec")]
impl Symbols {
    /// An empty sequence, for `Default`; a frame's symbols come from
    /// `From<&Frame>`.
    pub const fn new() -> Self {
        Symbols {
            symbols: [Symbol(0); MAX_SYMBOLS],
            len: 0,
        }
    }

    /// The symbols in the order they go on the wire.
    pub fn as_slice(&self) -> &[Symbol] {
        &self.symbols[..usize::from(self.len)]
    }

    fn push(&mut self, symbol: Symbol) {
        self.symbols[usize::from(self.len)] = symbol;
        self.len += 1;
    }

    fn push_byte(&mut self, byte: u8) {
        self.push(Symbol::data(byte));
        self.push(Symbol::data(byte >> 4));
    }

    /// Any sequence of symbols, whether it forms a frame or not. Returns
    /// `None` if there are more than `MAX_SYMBOLS`.
    #[cfg(feature = "raw")]
    pub fn from_slice(symbols: &[Symbol]) -> Option<Self> {
        if symbols.len() > MAX_SYMBOLS {
            return None;
        }
        let mut out = Symbols::new();
        out.symbols[..symbols.len()].copy_from_slice(symbols);
        out.len = symbols.len() as u8;
        Some(out)
    }
}

#[cfg(feature = "codec")]
impl Default for Symbols {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(feature = "codec")]
impl From<&Frame> for Symbols {
    fn from(frame: &Frame) -> Self {
        let mut symbols = Symbols::new();
        match frame {
            Frame::Packet(packet) => {
                for symbol in packet.sop().k_codes() {
                    symbols.push(symbol);
                }
                for &byte in packet.wire_bytes() {
                    symbols.push_byte(byte);
                }
                symbols.push(Symbol::EOP);
            }
            Frame::Reset(reset) => {
                for symbol in reset.k_codes() {
                    symbols.push(symbol);
                }
            }
            // Its bytes are in the decoder's buffer, not here.
            #[cfg(feature = "raw")]
            Frame::Long { .. } => {}
        }
        symbols
    }
}
