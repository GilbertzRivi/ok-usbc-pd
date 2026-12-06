//! Messages longer than a `Message` holds (feature `raw`), in a buffer that
//! downstream lends: an Unchunked Extended Message (6.5.1, Table 6.49) of up
//! to 260 data bytes, which `LongMessage::unchunked` builds and checks, or
//! any bytes at all. The only limit is the buffer.
//!
//! A long message goes out as `LongHalfBits` (`to_long_half_bits`) through
//! `RawHandle::inject_long`, and comes in through
//! `RawHandle::lend_long_buffer` as a `LongFrame`, read with
//! `LongMessage::new(frame.payload())`.

use super::extended::{ExtendedHeader, HEADER_BYTES};
use super::header::{ExtendedType, Header, MessageType, Sender, SpecRevision};
use super::{HEADER_BYTES as MESSAGE_HEADER_BYTES, check};
use crate::codec::bmc::LongHalfBits;
use crate::codec::crc::{Crc, TABLE};
use crate::codec::frame::Sop;

/// A message as its bytes on the wire, the Message Header first, no CRC, of
/// any length: `B` is the buffer that holds them, `&mut [u8]` when built
/// here, any bytes when read.
#[derive(Debug)]
pub struct LongMessage<B> {
    /// The message, the header first; exactly its bytes.
    bytes: B,
}

impl<B: AsRef<[u8]>> LongMessage<B> {
    /// The message in `bytes`, the header first, without the CRC. Returns
    /// `None` for fewer than the 2 bytes of the header.
    pub fn new(bytes: B) -> Option<Self> {
        (bytes.as_ref().len() >= MESSAGE_HEADER_BYTES).then_some(LongMessage { bytes })
    }

    /// The bytes of the message, the header first.
    pub fn bytes(&self) -> &[u8] {
        self.bytes.as_ref()
    }

    /// The Message Header (6.2).
    pub fn header(&self) -> Header {
        let bytes = self.bytes();
        Header::from_bits(u16::from_le_bytes([bytes[0], bytes[1]]))
    }

    /// The bytes after the Message Header.
    pub fn body(&self) -> &[u8] {
        &self.bytes()[MESSAGE_HEADER_BYTES..]
    }

    /// The Extended Message Header (Table 6.48). Returns `None` if the
    /// Extended bit is clear or the body is shorter than 2 bytes.
    pub fn extended_header(&self) -> Option<ExtendedHeader> {
        if !self.header().is_extended() {
            return None;
        }
        let bytes = self.body().first_chunk::<HEADER_BYTES>()?;
        Some(ExtendedHeader::from_bits(u16::from_le_bytes(*bytes)))
    }

    /// The data after the extended header: Data Size bytes, or as many as
    /// there are. Empty without an extended header.
    pub fn data(&self) -> &[u8] {
        let Some(header) = self.extended_header() else {
            return &[];
        };
        let data = &self.body()[HEADER_BYTES..];
        &data[..usize::from(header.data_size).min(data.len())]
    }

    /// Whether the message is a valid Unchunked Extended Message (6.5.1,
    /// Tables 6.48 and 6.49): a named extended type in PD 3.x, Number of Data
    /// Objects 0 (reserved), Chunked, Chunk Number and Request Chunk 0, a
    /// Data Size of up to 260 that is the length of the data, and that data
    /// a valid block of its type, as `Message::is_valid` checks one.
    pub fn is_valid(&self) -> bool {
        check::unchunked(self.bytes())
    }

    /// The message as half-bits for `sop`, with its CRC, in downstream's
    /// `buffer` (`LongHalfBits::packet`); a wrong CRC goes through
    /// `LongHalfBits::packet` itself.
    ///
    /// # Errors
    ///
    /// Returns `Err` with the buffer if it is shorter than
    /// `LongHalfBits::words_for` the message.
    pub fn to_long_half_bits(
        &self,
        sop: Sop,
        buffer: &'static mut [u32],
    ) -> Result<LongHalfBits, &'static mut [u32]> {
        let crc = Crc::new().feed_all(self.bytes(), &TABLE).value();
        LongHalfBits::packet(sop, self.bytes(), crc, buffer)
    }
}

impl<B: AsRef<[u8]> + AsMut<[u8]>> LongMessage<B> {
    /// Sets the MessageID of the header (3 bits).
    pub fn set_message_id(&mut self, id: u8) {
        let header = self.header().with_message_id(id);
        self.bytes.as_mut()[..MESSAGE_HEADER_BYTES].copy_from_slice(&header.bits().to_le_bytes());
    }
}

impl<'b> LongMessage<&'b mut [u8]> {
    /// An Unchunked Extended Message (6.5.1) with the whole data block
    /// `data`, written into the start of `buffer`: Message ID 0, Number of
    /// Data Objects 0, Chunked 0, Data Size the length of `data`.
    ///
    /// Returns `None` if `buffer` is shorter than the 4 header bytes and the
    /// data, or unless the message is valid (`is_valid`): more than 260
    /// bytes, a type without a name, a revision before PD 3.0, or no valid
    /// data block of `kind`.
    pub fn unchunked(
        kind: ExtendedType,
        sender: Sender,
        revision: SpecRevision,
        data: &[u8],
        buffer: &'b mut [u8],
    ) -> Option<Self> {
        let header = Header::new(MessageType::Extended(kind), 0, sender, revision);
        let extended = ExtendedHeader {
            chunked: false,
            chunk_number: 0,
            request_chunk: false,
            data_size: data.len().min(usize::from(u16::MAX)) as u16,
        };
        let start = MESSAGE_HEADER_BYTES + HEADER_BYTES;
        let len = start + data.len();
        if buffer.len() < len {
            return None;
        }
        buffer[..MESSAGE_HEADER_BYTES].copy_from_slice(&header.bits().to_le_bytes());
        buffer[MESSAGE_HEADER_BYTES..start].copy_from_slice(&extended.bits().to_le_bytes());
        buffer[start..len].copy_from_slice(data);
        let message = LongMessage {
            bytes: &mut buffer[..len],
        };
        message.is_valid().then_some(message)
    }

    /// `header` and then `body` as they are, written into the start of
    /// `buffer`, without any check: a header that disagrees with the body,
    /// any length.
    ///
    /// Returns `None` if `buffer` is shorter than the 2 header bytes and the
    /// body.
    pub fn from_parts_unchecked(header: Header, body: &[u8], buffer: &'b mut [u8]) -> Option<Self> {
        let len = MESSAGE_HEADER_BYTES + body.len();
        if buffer.len() < len {
            return None;
        }
        buffer[..MESSAGE_HEADER_BYTES].copy_from_slice(&header.bits().to_le_bytes());
        buffer[MESSAGE_HEADER_BYTES..len].copy_from_slice(body);
        Some(LongMessage {
            bytes: &mut buffer[..len],
        })
    }
}
