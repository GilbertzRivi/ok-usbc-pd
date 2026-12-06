//! Extended messages (6.5): the Extended Message Header (Table 6.48), single
//! chunk messages, chunk requests and the reassembly of a chunked answer.
//! Only chunked messages: a `Message` carries 30 bytes of payload.
//!
//! The data blocks themselves are in `blocks`. Always available, no feature
//! needed.

use super::header::{ExtendedType, Header, MessageType, Sender, SpecRevision};
use super::{BODY_BYTES, MAX_OBJECTS, Message, OBJECT_BYTES, check};

/// The data bytes of one chunk: the spec's MaxExtendedMsgChunkLen (Table 6.65).
/// With the 2 bytes of the extended header a chunk fills 7 data objects.
pub const MAX_CHUNK_BYTES: usize = 26;
/// The most data bytes of a whole data block: the spec's MaxExtendedMsgLen
/// (Table 6.65), 10 chunks of 26 bytes.
pub const MAX_EXTENDED_BYTES: usize = 260;

/// Bytes of the extended header, at the start of the body (Table 6.48).
pub(crate) const HEADER_BYTES: usize = 2;
/// The highest valid Chunk Number: the 10 chunks of `MAX_EXTENDED_BYTES` are 0
/// to 9. 10..15 is invalid (Table 6.48).
pub(crate) const MAX_CHUNK_NUMBER: u8 = 9;
/// Chunked, bit 15 of the extended header (Table 6.48).
const CHUNKED: u16 = 1 << 15;
/// The lowest bit of Chunk Number, bits 14..11.
const CHUNK_NUMBER_SHIFT: u32 = 11;
/// The mask of Chunk Number once shifted down: 4 bits.
const CHUNK_NUMBER: u16 = 0xF;
/// Request Chunk, bit 10.
const REQUEST_CHUNK: u16 = 1 << 10;
/// Data Size, bits 8..0; bit 9 is reserved.
const DATA_SIZE: u16 = 0x1FF;

/// Extended Message Header, the first 2 bytes after the message header
/// (6.5.1, Table 6.48).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ExtendedHeader {
    /// Chunked, bit 15 (6.5.1.1): the message is part of a chunked series. This
    /// layer builds only these.
    pub chunked: bool,
    /// Chunk Number, bits 14..11, as received: the chunk carried or requested.
    /// 10..15 is invalid (Table 6.48).
    pub chunk_number: u8,
    /// Request Chunk, bit 10: the message asks for a chunk instead of carrying
    /// one.
    pub request_chunk: bool,
    /// Data Size, bits 8..0: the number of bytes of the whole data block. Bit 9
    /// is reserved.
    pub data_size: u16,
}

impl ExtendedHeader {
    /// Splits the 16 bits of the header into its fields.
    pub const fn from_bits(bits: u16) -> Self {
        ExtendedHeader {
            chunked: bits & CHUNKED != 0,
            chunk_number: ((bits >> CHUNK_NUMBER_SHIFT) & CHUNK_NUMBER) as u8,
            request_chunk: bits & REQUEST_CHUNK != 0,
            data_size: bits & DATA_SIZE,
        }
    }

    /// The 16 bits of the header. Only the low 4 bits of `chunk_number` and
    /// the low 9 bits of `data_size` are used, reserved bit 9 is 0.
    pub const fn bits(self) -> u16 {
        (if self.chunked { CHUNKED } else { 0 })
            | (self.chunk_number as u16 & CHUNK_NUMBER) << CHUNK_NUMBER_SHIFT
            | (if self.request_chunk { REQUEST_CHUNK } else { 0 })
            | (self.data_size & DATA_SIZE)
    }
}

impl Message {
    /// The extended message of a whole data block in one chunk (6.5.1).
    ///
    /// Returns `None` if `data` is longer than `MAX_CHUNK_BYTES` (26 bytes),
    /// which goes out in chunks (`extended_chunk`), or unless the message is
    /// valid ([`Message::is_valid`]): `data` has to be a data block of `kind`
    /// as the spec gives it, of its length and with its reserved bits at 0.
    pub fn extended(
        kind: ExtendedType,
        sender: Sender,
        revision: SpecRevision,
        data: &[u8],
    ) -> Option<Message> {
        if data.len() > MAX_CHUNK_BYTES {
            return None;
        }
        Message::extended_unchecked(kind, sender, revision, data).checked()
    }

    pub_with_raw! {
        /// The message of a block in one chunk as `extended` builds it,
        /// without the check: any type and data. Data past 26 bytes is left
        /// out.
        #[inline]
        fn extended_unchecked(
            kind: ExtendedType,
            sender: Sender,
            revision: SpecRevision,
            data: &[u8],
        ) -> Message {
            let data = &data[..data.len().min(MAX_CHUNK_BYTES)];
            let header = ExtendedHeader {
                chunked: true,
                chunk_number: 0,
                request_chunk: false,
                data_size: data.len() as u16,
            };
            extended_message(kind, sender, revision, header, data)
        }
    }

    /// Chunk `number` of a data block of up to `MAX_EXTENDED_BYTES` (6.5.1):
    /// Data Size is the length of the whole block, the chunk carries its 26
    /// bytes from `26 * number` on, the last one what is left, padded with
    /// zeros to a whole data object. A block of up to 26 bytes is chunk 0
    /// alone, the same message as [`extended`](Message::extended).
    ///
    /// Returns `None` for a chunk past the end of the block, for a block
    /// longer than `MAX_EXTENDED_BYTES`, for a block that is no valid data
    /// block of `kind` (as for `extended`), or unless the chunk is valid
    /// ([`Message::is_valid`]).
    pub fn extended_chunk(
        kind: ExtendedType,
        sender: Sender,
        revision: SpecRevision,
        data: &[u8],
        number: u8,
    ) -> Option<Message> {
        if !check::block(kind, data) {
            return None;
        }
        Message::chunk_of(kind, sender, revision, data, number)?.checked()
    }

    /// Chunk `number` of a data block as `extended_chunk` builds it, without
    /// the check of the block or the chunk: any type and data.
    ///
    /// Returns `None` for a chunk past the end of the block, or for a block
    /// longer than `MAX_EXTENDED_BYTES`.
    #[cfg(feature = "raw")]
    pub fn extended_chunk_unchecked(
        kind: ExtendedType,
        sender: Sender,
        revision: SpecRevision,
        data: &[u8],
        number: u8,
    ) -> Option<Message> {
        Message::chunk_of(kind, sender, revision, data, number)
    }

    /// Chunk `number` of `data`, unchecked. Returns `None` for a chunk past
    /// the end of the block, a Chunk Number above 9 or a block longer than
    /// `MAX_EXTENDED_BYTES`.
    fn chunk_of(
        kind: ExtendedType,
        sender: Sender,
        revision: SpecRevision,
        data: &[u8],
        number: u8,
    ) -> Option<Message> {
        if data.len() > MAX_EXTENDED_BYTES || number > MAX_CHUNK_NUMBER {
            return None;
        }
        let start = usize::from(number) * MAX_CHUNK_BYTES;
        if start >= data.len().max(1) {
            return None;
        }
        let chunk = &data[start..(start + MAX_CHUNK_BYTES).min(data.len())];
        let header = ExtendedHeader {
            chunked: true,
            chunk_number: number,
            request_chunk: false,
            data_size: data.len() as u16,
        };
        Some(extended_message(kind, sender, revision, header, chunk))
    }

    /// The number of chunks a data block of `len` bytes goes out in, at
    /// least 1 (6.5.1).
    pub const fn chunk_count(len: usize) -> usize {
        if len == 0 {
            1
        } else {
            len.div_ceil(MAX_CHUNK_BYTES)
        }
    }

    /// The request for one chunk of a data block (Table 6.48): Chunked and
    /// Request Chunk set, Data Size 0, no data.
    ///
    /// Returns `None` for a Chunk Number above 9, or unless the message is
    /// valid ([`Message::is_valid`]): for a type without a name, or a
    /// revision without extended messages.
    pub fn chunk_request(
        kind: ExtendedType,
        chunk_number: u8,
        sender: Sender,
        revision: SpecRevision,
    ) -> Option<Message> {
        if chunk_number > MAX_CHUNK_NUMBER {
            return None;
        }
        let header = ExtendedHeader {
            chunked: true,
            chunk_number,
            request_chunk: true,
            data_size: 0,
        };
        extended_message(kind, sender, revision, header, &[]).checked()
    }

    /// The extended header of this message. Returns `None` if the message is
    /// not extended or its body is shorter than 2 bytes.
    pub fn extended_header(&self) -> Option<ExtendedHeader> {
        if !self.header.is_extended() {
            return None;
        }
        let bytes = self.body().first_chunk::<HEADER_BYTES>()?;
        Some(ExtendedHeader::from_bits(u16::from_le_bytes(*bytes)))
    }

    /// The bytes of this chunk after the extended header, padding included;
    /// empty for a message that is not extended.
    pub fn chunk_data(&self) -> &[u8] {
        if !self.header.is_extended() {
            return &[];
        }
        self.body().get(HEADER_BYTES..).unwrap_or(&[])
    }

    /// The data of a single chunk message: Data Size bytes, or as many as
    /// arrived. Returns `None` if the message has no extended header
    /// (`extended_header`).
    pub fn extended_data(&self) -> Option<&[u8]> {
        let header = self.extended_header()?;
        let data = self.chunk_data();
        Some(&data[..usize::from(header.data_size).min(data.len())])
    }

    /// The Chunk Number this message asks for. Returns `None` unless it is a
    /// chunk request (Chunked and Request Chunk set) of an extended message.
    pub fn requested_chunk(&self) -> Option<u8> {
        self.extended_header()
            .filter(|header| header.chunked && header.request_chunk)
            .map(|header| header.chunk_number)
    }

    /// Whether the message is a request for one of our chunks, or a later chunk
    /// that is no answer to a request of ours.
    pub fn is_stray_chunk(&self) -> bool {
        self.extended_header().is_some_and(|header| {
            header.chunked && (header.request_chunk || header.chunk_number != 0)
        })
    }
}

/// Builds an extended message: the extended header, then `data`, padded with
/// zeros to a whole data object. Data past `MAX_CHUNK_BYTES` is left out, so
/// it cannot panic; the callers have cut it already.
#[inline]
fn extended_message(
    kind: ExtendedType,
    sender: Sender,
    revision: SpecRevision,
    extended: ExtendedHeader,
    data: &[u8],
) -> Message {
    let data = &data[..data.len().min(MAX_CHUNK_BYTES)];
    let len = HEADER_BYTES + data.len();
    let objects = len.div_ceil(OBJECT_BYTES).min(MAX_OBJECTS);
    // Written in place: the message is the one copy of the bytes.
    let mut message = Message {
        header: Header::new(MessageType::Extended(kind), objects as u8, sender, revision),
        body: [0; BODY_BYTES],
        len: (OBJECT_BYTES * objects) as u8,
    };
    message.body[..HEADER_BYTES].copy_from_slice(&extended.bits().to_le_bytes());
    message.body[HEADER_BYTES..len].copy_from_slice(data);
    message
}

/// Why [`Chunks::add`] does not take a chunk.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum ChunkError {
    /// Not the next chunk of this data block: the caller handles the message
    /// on its own and the reassembly ends.
    NotTheNextChunk,
    /// A chunk with fewer bytes than it has to hold (6.5.1): less than
    /// MaxExtendedMsgChunkLen, or, for the last chunk, less than what is
    /// left of the Data Size. The rest would land at the wrong place.
    ShortChunk,
}

/// A chunked answer put back together. It starts from chunk 0; while it
/// wants more, the caller sends the chunk request it names and passes the
/// answer in.
#[derive(Clone)]
pub struct Chunks {
    /// The message type of chunk 0, which every later chunk repeats.
    kind: ExtendedType,
    /// The data bytes received so far, without padding, zero past `len`.
    data: [u8; MAX_EXTENDED_BYTES],
    /// The bytes of `data` filled so far.
    len: usize,
    /// Data Size of the block, cut to `MAX_EXTENDED_BYTES`.
    size: usize,
    /// The Chunk Number expected next.
    next: u8,
}

impl Chunks {
    /// Starts reassembling the chunked message whose chunk 0 is `first`.
    /// Returns `None` for anything but chunk 0 of a chunked message, and if
    /// chunk 0 holds fewer bytes than it has to (`ChunkError::ShortChunk`). A
    /// Data Size above `MAX_EXTENDED_BYTES` is cut to it.
    pub fn start(first: &Message) -> Option<Chunks> {
        let header = first.extended_header()?;
        if !header.chunked || header.request_chunk || header.chunk_number != 0 {
            return None;
        }
        let MessageType::Extended(kind) = first.message_type() else {
            return None;
        };
        let mut chunks = Chunks {
            kind,
            data: [0; MAX_EXTENDED_BYTES],
            len: 0,
            size: usize::from(header.data_size).min(MAX_EXTENDED_BYTES),
            next: 1,
        };
        chunks.append(first.chunk_data()).ok()?;
        Some(chunks)
    }

    /// The message type of the chunks, the type of chunk 0.
    pub const fn kind(&self) -> ExtendedType {
        self.kind
    }

    /// The chunk to ask for next. Returns `None` if the data block is complete
    /// or the chunk numbers ran out.
    pub fn wanted(&self) -> Option<u8> {
        (self.len < self.size && self.next <= MAX_CHUNK_NUMBER).then_some(self.next)
    }

    /// `true` when as many bytes arrived as Data Size says.
    pub fn is_complete(&self) -> bool {
        self.len == self.size
    }

    /// Takes the next chunk, the one `wanted` names.
    ///
    /// # Errors
    ///
    /// Returns `Err` with `ChunkError::NotTheNextChunk` if the chunk is not a
    /// chunked data chunk (not a request) of that number and of the message
    /// type of chunk 0, and `ShortChunk` if it holds fewer bytes than it has
    /// to. Nothing is taken on an error.
    pub fn add(&mut self, chunk: &Message) -> Result<(), ChunkError> {
        let header = chunk.extended_header().ok_or(ChunkError::NotTheNextChunk)?;
        let unexpected = !header.chunked
            || header.request_chunk
            || Some(header.chunk_number) != self.wanted()
            || chunk.message_type() != MessageType::Extended(self.kind);
        if unexpected {
            return Err(ChunkError::NotTheNextChunk);
        }
        self.append(chunk.chunk_data())?;
        self.next += 1;
        Ok(())
    }

    /// The bytes received so far, without padding. The whole data block when
    /// `is_complete`.
    pub fn data(&self) -> &[u8] {
        &self.data[..self.len]
    }

    /// Appends the data of a chunk, cut to what is left of the Data Size.
    /// Returns `Err` with `ShortChunk` if the chunk holds fewer bytes than it
    /// has to, and takes nothing then.
    fn append(&mut self, data: &[u8]) -> Result<(), ChunkError> {
        let take = data.len().min(self.size - self.len);
        if take < MAX_CHUNK_BYTES.min(self.size - self.len) {
            return Err(ChunkError::ShortChunk);
        }
        self.data[self.len..self.len + take].copy_from_slice(&data[..take]);
        self.len += take;
        Ok(())
    }
}

/// Shows the type, the data so far and the progress, not the rest of the
/// buffer.
impl core::fmt::Debug for Chunks {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Chunks")
            .field("kind", &self.kind)
            .field("data", &self.data())
            .field("size", &self.size)
            .field("next", &self.next)
            .finish()
    }
}

/// Shows the type, the data so far and the progress, not the rest of the
/// buffer.
#[cfg(feature = "defmt")]
impl defmt::Format for Chunks {
    fn format(&self, f: defmt::Formatter<'_>) {
        defmt::write!(
            f,
            "Chunks {{ kind: {}, data: {=[u8]}, size: {}, next: {} }}",
            self.kind,
            self.data(),
            self.size,
            self.next
        );
    }
}
