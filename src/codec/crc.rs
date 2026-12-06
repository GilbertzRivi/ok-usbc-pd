//! CRC-32 of a packet (PD 3.2 5.3.1.1.4): polynomial 0x04C1_1DB7, initial
//! value 0xFFFF_FFFF, result complemented, residual 0xC704_DD7B. The
//! register shifts right, so the constants are kept bit-reversed.
//!
//! The module is `pub` with feature `codec`, `pub(crate)` without it.

/// The table of the byte-wise CRC-32 of 5.3.1.1.4 (polynomial 0x04C1_1DB7) in
/// its reflected form, which `Crc::feed` takes. The index is the register's
/// low byte xor the input byte.
pub const TABLE: [u32; 256] = table();

/// The spec gives the residual MSB first; this register shifts right, so it
/// holds the same value bit-reversed.
pub const RESIDUE: u32 = 0xC704_DD7B_u32.reverse_bits();

/// The polynomial of 5.3.1.1.4, bit-reversed for the right-shifting
/// register.
const POLYNOMIAL_REFLECTED: u32 = 0x04C1_1DB7_u32.reverse_bits();

/// Builds `TABLE`: for each byte value, the register after its 8 shifts.
const fn table() -> [u32; 256] {
    let mut table = [0u32; 256];
    let mut byte = 0;
    while byte < 256 {
        let mut crc = byte as u32;
        let mut bit = 0;
        while bit < 8 {
            crc = if crc & 1 == 1 {
                (crc >> 1) ^ POLYNOMIAL_REFLECTED
            } else {
                crc >> 1
            };
            bit += 1;
        }
        table[byte] = crc;
        byte += 1;
    }
    table
}

/// The CRC-32 register of 5.3.1.1.4. Bytes go in with `feed`, lowest bit
/// first. `value` is the CRC of the bytes fed so far; over a payload and its
/// CRC, `is_residue` tells whether the CRC is right.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Crc(u32);

impl Crc {
    /// The register before the first byte, preset to all ones (5.3.1.1.4).
    pub const fn new() -> Self {
        Crc(0xFFFF_FFFF)
    }

    /// The register after one more byte. `table` is `TABLE` or a copy of it
    /// (the decoder keeps one).
    #[inline(always)]
    pub fn feed(self, byte: u8, table: &[u32; 256]) -> Self {
        Crc(table[((self.0 ^ u32::from(byte)) & 0xFF) as usize] ^ (self.0 >> 8))
    }

    /// The register after all `bytes`, first byte first.
    pub fn feed_all(self, bytes: &[u8], table: &[u32; 256]) -> Self {
        bytes.iter().fold(self, |crc, &byte| crc.feed(byte, table))
    }

    /// The CRC of the bytes fed so far: the register complemented
    /// (5.3.1.1.4 item 5). On the wire its 4 bytes follow the payload, the
    /// least significant byte first.
    pub const fn value(self) -> u32 {
        !self.0
    }

    /// True when the register holds the residual of 5.3.1.1.4
    /// (0xC704_DD7B): the bytes fed were a payload followed by its CRC, and
    /// the CRC is right.
    pub const fn is_residue(self) -> bool {
        self.0 == RESIDUE
    }
}

impl Default for Crc {
    fn default() -> Self {
        Self::new()
    }
}
