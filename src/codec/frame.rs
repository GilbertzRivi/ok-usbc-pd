//! The frames of the physical layer (PD 3.2 5.3.1, 5.3.2): `Frame` is what
//! the PHY sends or receives between idle periods, a `Packet` (SOP*, payload,
//! CRC) or a reset. Every frame starts with an ordered set (`OrderedSet`): a
//! SOP* sequence (`Sop`, Table 5.3) or a reset (`Reset`, Table 5.4).
//!
//! The module is `pub` with feature `codec`, `pub(crate)` without it. The
//! types are nameable without `codec` too, since the port's logs carry them;
//! `codec` adds what reaches into the codec layer: the K-codes of the ordered
//! sets (`k_codes`), `Packet::new`, `Packet::from_wire` and `Packet::crc`.
//! `raw` adds `Packet::with_crc`, which can set a wrong CRC.

use super::crc::{Crc, TABLE};
use super::symbol::Symbol;
use crate::message::{MAX_OBJECTS, message_bytes};

/// The longest payload of a packet, 30 bytes: the message header (2) and 7
/// data objects of 4 bytes. Extended messages travel in chunks of the same
/// size.
pub const MAX_PAYLOAD: usize = message_bytes(MAX_OBJECTS);

/// Bytes of the CRC. They follow the payload, least significant byte first.
pub const CRC_BYTES: usize = 4;

/// The longest packet after its SOP*: the payload and the CRC, 34 bytes.
const WIRE_BYTES: usize = MAX_PAYLOAD + CRC_BYTES;

/// What the PHY sends or receives between idle periods.
#[derive(Clone, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Frame {
    /// SOP*, payload, CRC, EOP.
    Packet(Packet),
    /// A reset: its ordered set alone.
    Reset(Reset),
    /// A packet the decoder put into downstream's long buffer
    /// (`Decoder::set_long_buffer`), because it is no `Packet`: longer than
    /// `MAX_PAYLOAD` and its CRC, a length the header does not give, or a bad
    /// CRC. The bytes stay in the buffer (`Decoder::long_bytes`) until the
    /// next frame. Only the decoder makes it; encoded, it gives nothing.
    #[cfg(feature = "raw")]
    Long {
        /// The SOP* sequence it came with.
        sop: Sop,
        /// Bytes between the ordered set and the EOP, the CRC included.
        len: usize,
        /// The CRC over the bytes leaves the residual (5.3.1.1.4 item 6).
        crc_ok: bool,
    },
}

/// The 4 K-codes that follow the preamble (5.3.2.2): a SOP* sequence (Table
/// 5.3) or a reset (Table 5.4).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum OrderedSet {
    /// The frame is a packet.
    Sop(Sop),
    /// The frame has no payload.
    Reset(Reset),
}

/// The SOP* sequences a packet can start with (5.3.1.1.3, Table 5.3). Which
/// one a message uses says who it is for.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[allow(
    clippy::enum_variant_names,
    reason = "the spec's names: SOP, SOP', SOP''..."
)]
pub enum Sop {
    /// The Port Partner; a cable plug ignores it.
    Sop,
    /// The cable plug every e-marked cable has; a passive cable answers only
    /// here.
    SopPrime,
    /// The second cable plug, which an active cable may have.
    SopDoublePrime,
    /// Debug traffic with the SOP' plug.
    SopPrimeDebug,
    /// Debug traffic with the SOP'' plug.
    SopDoublePrimeDebug,
}

/// The two resets the PHY sends and receives (5.3.1.2, Table 5.4). A reset is
/// the preamble and its 4 K-codes alone, with no payload.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Reset {
    /// Resets both port partners and the cable plugs: the power supplies go
    /// back to their defaults, the protocol layers start over and the plugs
    /// power-cycle (7.1.3, 7.1.3.1).
    Hard,
    /// Resets the cable plugs only: they power-cycle, and the protocol layers
    /// of the sender and the plugs start over. Only the DFP sends it, as the
    /// VCONN source (7.1.4).
    Cable,
}

/// The K-codes of the SOP* sequences (Table 5.3), in the order of `Sop`.
const SOP_K_CODES: [[Symbol; 4]; 5] = {
    use Symbol as K;
    [
        [K::SYNC_1, K::SYNC_1, K::SYNC_1, K::SYNC_2],
        [K::SYNC_1, K::SYNC_1, K::SYNC_3, K::SYNC_3],
        [K::SYNC_1, K::SYNC_3, K::SYNC_1, K::SYNC_3],
        [K::SYNC_1, K::RST_2, K::RST_2, K::SYNC_3],
        [K::SYNC_1, K::RST_2, K::SYNC_3, K::SYNC_2],
    ]
};

/// The K-codes of the resets (Table 5.4), in the order of `Reset`.
const RESET_K_CODES: [[Symbol; 4]; 2] = {
    use Symbol as K;
    [
        [K::RST_1, K::RST_1, K::RST_1, K::RST_2],
        [K::RST_1, K::SYNC_1, K::RST_1, K::SYNC_3],
    ]
};

// `k_codes` is `pub` with `codec` and `pub(crate)` without it: the three
// types are public either way, `Symbol` only with `codec`. So each type
// declares it twice under `cfg`, with the same body.

impl OrderedSet {
    /// Every ordered set: the five SOP* sequences in the order of `Sop`,
    /// then Hard Reset and Cable Reset.
    pub const ALL: [OrderedSet; 7] = [
        OrderedSet::Sop(Sop::Sop),
        OrderedSet::Sop(Sop::SopPrime),
        OrderedSet::Sop(Sop::SopDoublePrime),
        OrderedSet::Sop(Sop::SopPrimeDebug),
        OrderedSet::Sop(Sop::SopDoublePrimeDebug),
        OrderedSet::Reset(Reset::Hard),
        OrderedSet::Reset(Reset::Cable),
    ];

    /// The 4 K-codes, in the order they go on the wire.
    #[cfg(feature = "codec")]
    pub const fn k_codes(self) -> [Symbol; 4] {
        match self {
            OrderedSet::Sop(sop) => sop.k_codes(),
            OrderedSet::Reset(reset) => reset.k_codes(),
        }
    }

    /// The 4 K-codes, in the order they go on the wire.
    #[cfg(not(feature = "codec"))]
    pub(crate) const fn k_codes(self) -> [Symbol; 4] {
        match self {
            OrderedSet::Sop(sop) => sop.k_codes(),
            OrderedSet::Reset(reset) => reset.k_codes(),
        }
    }
}

impl Sop {
    /// The 4 K-codes of the sequence, in the order they go on the wire
    /// (Table 5.3).
    #[cfg(feature = "codec")]
    pub const fn k_codes(self) -> [Symbol; 4] {
        SOP_K_CODES[self as usize]
    }

    /// The 4 K-codes of the sequence, in the order they go on the wire
    /// (Table 5.3).
    #[cfg(not(feature = "codec"))]
    pub(crate) const fn k_codes(self) -> [Symbol; 4] {
        SOP_K_CODES[self as usize]
    }
}

impl Reset {
    /// The 4 K-codes of the reset, in the order they go on the wire (Table
    /// 5.4).
    #[cfg(feature = "codec")]
    pub const fn k_codes(self) -> [Symbol; 4] {
        RESET_K_CODES[self as usize]
    }

    /// The 4 K-codes of the reset, in the order they go on the wire (Table
    /// 5.4).
    #[cfg(not(feature = "codec"))]
    pub(crate) const fn k_codes(self) -> [Symbol; 4] {
        RESET_K_CODES[self as usize]
    }
}

/// A packet after its SOP*: the payload (a message header and up to 7 data
/// objects, at most `MAX_PAYLOAD` bytes) and its CRC-32 (5.3.1, 5.3.1.1.4).
/// The CRC is always the CRC of the payload, except after `with_crc`
/// (feature `raw`).
///
/// The CRC sits in the buffer right after the payload, as on the wire, so
/// the decoder writes every byte once and never moves them.
#[derive(Clone)]
pub struct Packet {
    /// The SOP* sequence the packet came with or goes with.
    sop: Sop,
    /// The payload, the CRC after it, then bytes that do not count.
    bytes: [u8; WIRE_BYTES],
    /// Bytes of the payload, at most `MAX_PAYLOAD`.
    len: u8,
}

impl Packet {
    /// Builds a packet whose payload `fill` writes into the start of the
    /// buffer, returning its length; then computes the CRC behind it. A
    /// `Message` writes its header and objects in place this way, so they
    /// are copied once. A length over `MAX_PAYLOAD` counts as `MAX_PAYLOAD`;
    /// a `Message` never has one.
    pub(crate) fn fill(sop: Sop, fill: impl FnOnce(&mut [u8]) -> usize) -> Packet {
        let mut bytes = [0; WIRE_BYTES];
        let len = fill(&mut bytes[..MAX_PAYLOAD]).min(MAX_PAYLOAD);
        let crc = Crc::new().feed_all(&bytes[..len], &TABLE).value();
        bytes[len..len + CRC_BYTES].copy_from_slice(&crc.to_le_bytes());
        Packet {
            sop,
            bytes,
            len: len as u8,
        }
    }

    /// The SOP* sequence.
    pub const fn sop(&self) -> Sop {
        self.sop
    }

    /// The payload, without the CRC.
    pub fn payload(&self) -> &[u8] {
        &self.bytes[..usize::from(self.len)]
    }

    /// Payload and CRC as they go over the wire.
    pub fn wire_bytes(&self) -> &[u8] {
        &self.bytes[..usize::from(self.len) + CRC_BYTES]
    }

    /// The packet with `crc` in place of its CRC, written like the real one
    /// (least significant byte first). A value that is not the CRC of the
    /// payload makes a packet that no receiver accepts.
    #[cfg(feature = "raw")]
    pub fn with_crc(mut self, crc: u32) -> Packet {
        let at = usize::from(self.len);
        self.bytes[at..at + CRC_BYTES].copy_from_slice(&crc.to_le_bytes());
        self
    }
}

#[cfg(feature = "codec")]
impl Packet {
    /// Builds a packet from `payload` and computes the CRC of the payload.
    /// Returns `None` if the payload is longer than `MAX_PAYLOAD`.
    pub fn new(sop: Sop, payload: &[u8]) -> Option<Packet> {
        if payload.len() > MAX_PAYLOAD {
            return None;
        }
        Some(Packet::fill(sop, |buffer| {
            buffer[..payload.len()].copy_from_slice(payload);
            payload.len()
        }))
    }

    /// Payload and CRC as captured on the wire. Returns `None` if `wire` is
    /// shorter than the 4 CRC bytes, the payload is longer than 30 bytes, or
    /// the CRC does not leave the residual (5.3.1.1.4).
    pub fn from_wire(sop: Sop, wire: &[u8]) -> Option<Packet> {
        if !(CRC_BYTES..=WIRE_BYTES).contains(&wire.len()) {
            return None;
        }
        if !Crc::new().feed_all(wire, &TABLE).is_residue() {
            return None;
        }
        let mut bytes = [0; WIRE_BYTES];
        bytes[..wire.len()].copy_from_slice(wire);
        Some(Packet {
            sop,
            bytes,
            len: (wire.len() - CRC_BYTES) as u8,
        })
    }

    /// The CRC: the 4 bytes after the payload, read least significant byte
    /// first.
    pub fn crc(&self) -> u32 {
        let at = usize::from(self.len);
        u32::from_le_bytes([
            self.bytes[at],
            self.bytes[at + 1],
            self.bytes[at + 2],
            self.bytes[at + 3],
        ])
    }
}

/// Packets are equal when their SOP* and wire bytes are; the buffer after
/// the CRC does not count.
impl PartialEq for Packet {
    fn eq(&self, other: &Packet) -> bool {
        self.sop == other.sop && self.wire_bytes() == other.wire_bytes()
    }
}

impl Eq for Packet {}

/// Shows the SOP* and the wire bytes, not the rest of the buffer.
impl core::fmt::Debug for Packet {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Packet")
            .field("sop", &self.sop)
            .field("wire_bytes", &self.wire_bytes())
            .finish()
    }
}

/// Shows the SOP* and the wire bytes, not the rest of the buffer.
#[cfg(feature = "defmt")]
impl defmt::Format for Packet {
    fn format(&self, f: defmt::Formatter<'_>) {
        defmt::write!(
            f,
            "Packet {{ sop: {}, wire_bytes: {=[u8]} }}",
            self.sop,
            self.wire_bytes()
        );
    }
}

/// The decoder's packet while it arrives: the bytes are written in place and
/// become a `Packet` only after the length and the CRC were checked
/// (`to_packet`). It holds a whole `Packet`, so that `to_packet` is one
/// aligned copy of it.
pub(crate) struct PacketBuffer {
    /// The SOP* of the ordered set and the bytes received so far, the CRC
    /// included; its `len` is set by `set_payload_len`.
    packet: Packet,
}

impl PacketBuffer {
    /// An empty buffer, for a packet on SOP until the ordered set says
    /// otherwise.
    pub(crate) const fn new() -> PacketBuffer {
        PacketBuffer {
            packet: Packet {
                sop: Sop::Sop,
                bytes: [0; WIRE_BYTES],
                len: 0,
            },
        }
    }

    /// Sets the SOP* sequence the decoder found.
    pub(crate) fn set_sop(&mut self, sop: Sop) {
        self.packet.sop = sop;
    }

    /// The SOP* sequence the decoder found.
    #[cfg(feature = "raw")]
    pub(crate) fn sop(&self) -> Sop {
        self.packet.sop
    }

    /// The buffer the decoder writes the bytes into.
    pub(crate) fn bytes_mut(&mut self) -> &mut [u8; WIRE_BYTES] {
        &mut self.packet.bytes
    }

    /// Sets the payload length once the decoder has checked the length and
    /// the CRC. More than `MAX_PAYLOAD` counts as `MAX_PAYLOAD`, so `payload`
    /// can never index past the buffer.
    #[inline(always)]
    pub(crate) fn set_payload_len(&mut self, len: usize) {
        self.packet.len = len.min(MAX_PAYLOAD) as u8;
    }

    /// The packet, after `set_payload_len`.
    #[inline(always)]
    pub(crate) fn to_packet(&self) -> Packet {
        self.packet.clone()
    }
}
