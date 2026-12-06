//! The message layer: PD messages as typed values, built and read without
//! touching the wire bytes by hand. It covers the whole of PD 3.2 chapter 6,
//! not only what the engines use: the Message Header (6.2), control (6.3),
//! data (6.4) and extended (6.5) messages with their data objects and data
//! blocks. The submodules hold the header, the PDOs and RDO, the other data
//! objects, the VDMs and VDOs, and the extended message blocks.
//!
//! The layer is always public. Every builder checks what it builds against
//! the spec ([`Message::is_valid`]) and returns `None` for anything else;
//! `to_packet` and the sends of the port check again, which covers a
//! received message that is sent on. Only the feature `raw` adds builders
//! without the check (`control_unchecked`, `data_unchecked`,
//! `extended_unchecked`, `extended_chunk_unchecked`, `from_parts_unchecked`,
//! `to_packet_unchecked`). Reading is not checked: `from_bytes` takes what a
//! partner sends, as a receiver has to. A message longer than 30 bytes, an
//! Unchunked Extended Message or any bytes at all, is a `long::LongMessage`
//! in a buffer downstream lends; it needs `raw` too.
//!
//! [`Message`] is the header plus up to 7 data objects, kept as the bytes
//! that go on the wire. With the feature `codec` it converts to and from the
//! codec's `Packet`.

/// An enum over a code field of `$width` bits: the named codes, and the rest
/// kept as they are under `$other`. `from_code` and `code` mask to the
/// field's width, so what is read and what is written agree with the field
/// the spec gives. Attributes and doc comments before the name and before
/// each variant are passed through.
macro_rules! code_enum {
    (
        $(#[$meta:meta])*
        $name:ident: $width:literal bits, $other:ident {
            $($(#[$variant_meta:meta])* $variant:ident = $code:literal,)*
        }
    ) => {
        $(#[$meta])*
        #[derive(Clone, Copy, Debug)]
        #[cfg_attr(feature = "defmt", derive(defmt::Format))]
        pub enum $name {
            $($(#[$variant_meta])* $variant,)*
            #[doc = concat!(
                "A code without a name here, kept as it came (", stringify!($width),
                " bits). `code` keeps only those bits, and an `", stringify!($other),
                "` that holds a named code equals that variant."
            )]
            $other(u8),
        }

        /// Two values are equal when they put the same code on the line: an
        /// `Other` that holds a named code equals that variant.
        impl PartialEq for $name {
            fn eq(&self, other: &Self) -> bool {
                self.code() == other.code()
            }
        }

        impl Eq for $name {}

        impl $name {
            /// The bits of the field: `from_code` and `code` keep only these.
            const MASK: u8 = (1 << $width) - 1;

            #[doc = concat!("The variant for the low ", stringify!($width), " bits of `code`.")]
            pub const fn from_code(code: u8) -> Self {
                match code & Self::MASK {
                    $($code => $name::$variant,)*
                    code => $name::$other(code),
                }
            }

            #[doc = concat!("The code of this variant, ", stringify!($width), " bits.")]
            pub const fn code(self) -> u8 {
                match self {
                    $($name::$variant => $code,)*
                    $name::$other(code) => code & Self::MASK,
                }
            }
        }
    };
}

/// Declares an associated function `pub` with the feature `raw` and
/// `pub(crate)` without it: the crate's own builders, which `raw` hands out as
/// the unchecked ones. The tokens after the attributes start with `fn` or
/// `const fn`.
macro_rules! pub_with_raw {
    ($(#[$meta:meta])* fn $($item:tt)*) => {
        #[cfg(feature = "raw")]
        $(#[$meta])*
        pub fn $($item)*

        #[cfg(not(feature = "raw"))]
        $(#[$meta])*
        pub(crate) fn $($item)*
    };
    ($(#[$meta:meta])* const fn $($item:tt)*) => {
        #[cfg(feature = "raw")]
        $(#[$meta])*
        pub const fn $($item)*

        #[cfg(not(feature = "raw"))]
        $(#[$meta])*
        pub(crate) const fn $($item)*
    };
}

pub mod blocks;
mod check;
pub mod extended;
pub mod header;
#[cfg(feature = "raw")]
pub mod long;
pub mod objects;
pub mod pdo;
pub mod rdo;
pub mod vdm;
pub mod vdo;

use crate::codec::frame::MAX_PAYLOAD;
#[cfg(any(feature = "codec", feature = "source", feature = "sink"))]
use crate::codec::frame::{Packet, Sop};
use header::{ControlType, DataType, Header, MessageType, Sender, SpecRevision};

/// The most data objects a message carries: 7, as the Number of Data Objects
/// field allows for a data message (6.4).
pub const MAX_OBJECTS: usize = 7;

/// The bytes of the Message Header (6.2.1).
pub const HEADER_BYTES: usize = 2;
/// The bytes of a data object (6.2.2): 32 bits.
pub const OBJECT_BYTES: usize = 4;

/// The bytes of a message with `objects` data objects: the header and the
/// objects, without the CRC (6.2). Inlined: the decoder checks the length
/// with it at the end of every frame.
#[inline(always)]
pub const fn message_bytes(objects: usize) -> usize {
    HEADER_BYTES + OBJECT_BYTES * objects
}

/// Bytes of the body: 7 data objects, 28.
const BODY_BYTES: usize = OBJECT_BYTES * MAX_OBJECTS;
// `write_wire_bytes` fills a packet's whole payload: the header and the whole
// body.
const _: () = assert!(MAX_PAYLOAD == HEADER_BYTES + BODY_BYTES);

/// A message as the protocol layer sees it: the header and up to 7 data
/// objects, kept as the bytes that go on the wire after the header. Data
/// objects are read from them little-endian; an extended message reads them
/// as its extended header and data. Bytes past `len` are always 0.
///
/// The typed builders and readers of the other message modules are methods
/// of this type.
#[derive(Clone, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Message {
    /// The Message Header (6.2).
    header: Header,
    /// The bytes after the header, as on the wire, zero past `len`.
    body: [u8; BODY_BYTES],
    /// The used bytes of `body`, 0 to 28.
    len: u8,
}

impl Message {
    /// A control message (6.3): the header only, with Message ID 0 and no
    /// objects.
    ///
    /// Returns `None` for a type without a name (`ControlType::Other`), a type
    /// that `revision` does not have, or the Reserved revision.
    pub fn control(kind: ControlType, sender: Sender, revision: SpecRevision) -> Option<Message> {
        Message::control_unchecked(kind, sender, revision).checked()
    }

    pub_with_raw! {
        /// A control message as `control` builds it, without the check: any
        /// type and revision.
        #[inline]
        const fn control_unchecked(
            kind: ControlType,
            sender: Sender,
            revision: SpecRevision,
        ) -> Message {
            Message {
                header: Header::new(MessageType::Control(kind), 0, sender, revision),
                body: [0; BODY_BYTES],
                len: 0,
            }
        }
    }

    /// A data message (6.4) with Message ID 0 and `objects` as its data
    /// objects, in order.
    ///
    /// Returns `None` unless the message is valid ([`Message::is_valid`]):
    /// for a type without a name, a count of objects its type does not
    /// have (none at all is a control message, more than 7 do not fit), or
    /// an object the spec does not allow, such as one with a reserved bit
    /// set.
    pub fn data(
        kind: DataType,
        sender: Sender,
        revision: SpecRevision,
        objects: &[u32],
    ) -> Option<Message> {
        if objects.is_empty() || objects.len() > MAX_OBJECTS {
            return None;
        }
        Message::data_unchecked(kind, sender, revision, objects).checked()
    }

    pub_with_raw! {
        /// A data message as `data` builds it, without the check: the
        /// objects as given, at most 7 of them taken.
        #[inline]
        fn data_unchecked(
            kind: DataType,
            sender: Sender,
            revision: SpecRevision,
            objects: &[u32],
        ) -> Message {
        let objects = &objects[..objects.len().min(MAX_OBJECTS)];
        let header = Header::new(
            MessageType::Data(kind),
            objects.len() as u8,
            sender,
            revision,
        );
        let mut message = Message {
            header,
            body: [0; BODY_BYTES],
            len: (OBJECT_BYTES * objects.len()) as u8,
        };
        for (slot, object) in message.body.as_chunks_mut::<OBJECT_BYTES>().0.iter_mut().zip(objects) {
            slot.copy_from_slice(&object.to_le_bytes());
        }
        message
    }
    }

    /// The message of `header` and `body`, the bytes after the header as on
    /// the wire. Message ID and the roles come from `header`.
    ///
    /// Returns `None` unless the message is valid ([`Message::is_valid`]):
    /// among others, if the header gives another count of objects than the
    /// body carries.
    pub fn from_parts(header: Header, body: &[u8]) -> Option<Message> {
        if body.len() > BODY_BYTES {
            return None;
        }
        Message::with_body(header, body).checked()
    }

    /// The header as given, objects or bytes as given, without the check of
    /// `from_parts`: the header may say a different count or type than the
    /// body carries.
    ///
    /// Returns `None` if `body` is longer than 28 bytes (7 objects). The length
    /// does not have to be a multiple of 4.
    #[cfg(feature = "raw")]
    pub fn from_parts_unchecked(header: Header, body: &[u8]) -> Option<Message> {
        (body.len() <= BODY_BYTES).then(|| Message::with_body(header, body))
    }

    /// Whether the message follows the spec as a sender has to: a named
    /// message type that its Specification Revision has, the objects or the
    /// data block of that type with their reserved bits at 0 and no invalid
    /// values, PDOs in the order of 6.4.1.1, and a chunked extended header
    /// that agrees with the chunk (6.2 to 6.5). Every builder checks it,
    /// and `to_packet` and the sends of the port check it again.
    ///
    /// A received message may fail it and still be read: a receiver ignores
    /// what the spec reserves.
    ///
    /// Not checked are the VDOs after the VDM Header, but for the ID Header
    /// of a Discover Identity ACK; the data of a chunk after chunk 0, which
    /// is checked when the whole block is chunked; and what depends on the
    /// other port, such as whether a Request fits the PDO it points at.
    pub fn is_valid(&self) -> bool {
        check::message(self)
    }

    /// The message if it is valid (`is_valid`). Returns `None` if it is not.
    /// Inlined, as are the unchecked builders, so the message is built where
    /// the `Option` goes, not copied into it.
    #[inline(always)]
    pub(crate) fn checked(self) -> Option<Message> {
        self.is_valid().then_some(self)
    }

    /// Whether the message is valid and may go out on `sop`: on SOP' and
    /// SOP'' bit 5 of the header is reserved (Table 6.2).
    #[cfg(any(feature = "codec", feature = "source", feature = "sink"))]
    pub(crate) fn is_valid_on(&self, sop: Sop) -> bool {
        check::on_sop(self, sop) && self.is_valid()
    }

    /// Builds a message from a header and the body bytes as they are, without
    /// a check against the header. Bytes past 28 are left out, so it cannot
    /// panic; every caller has checked the length already.
    #[inline]
    pub(crate) fn with_body(header: Header, body: &[u8]) -> Message {
        let body = &body[..body.len().min(BODY_BYTES)];
        let mut message = Message {
            header,
            body: [0; BODY_BYTES],
            len: body.len() as u8,
        };
        message.body[..body.len()].copy_from_slice(body);
        message
    }

    /// The Message Header (6.2): type, count of data objects, roles,
    /// revision and MessageID.
    pub const fn header(&self) -> Header {
        self.header
    }

    /// The message type the header gives (Table 6.2, bits 4..0).
    pub const fn message_type(&self) -> MessageType {
        self.header.message_type()
    }

    /// Whether the message type is `kind`: `message.is(ControlType::Accept)`,
    /// `message.is(DataType::Request)`.
    pub fn is(&self, kind: impl Into<MessageType>) -> bool {
        self.message_type() == kind.into()
    }

    /// Sets the MessageID of the header (3 bits). The port numbers its
    /// messages per SOP* (6.1.2) and sets it on every message it sends.
    pub fn set_message_id(&mut self, id: u8) {
        self.header = self.header.with_message_id(id);
    }

    /// The bytes after the header, as on the wire: the data objects, or the
    /// extended header and data of an extended message.
    pub fn body(&self) -> &[u8] {
        &self.body[..usize::from(self.len)]
    }

    /// The number of complete 4-byte objects in the body. This is the body
    /// length divided by 4, not the count in the header.
    pub fn object_count(&self) -> usize {
        usize::from(self.len) / OBJECT_BYTES
    }

    /// The data object at `index`, counted from 0. Returns `None` past the last
    /// complete object of the body.
    pub fn object(&self, index: usize) -> Option<u32> {
        self.objects().nth(index)
    }

    /// The complete 4-byte objects of the body, in order, each read
    /// little-endian.
    pub fn objects(&self) -> impl Iterator<Item = u32> + '_ {
        self.body()
            .as_chunks::<OBJECT_BYTES>()
            .0
            .iter()
            .map(|bytes| u32::from_le_bytes(*bytes))
    }

    /// The header and the objects as on the wire (little endian, no CRC): a
    /// pasted capture, a logic analyzer's bytes. Returns `None` if the length
    /// does not match the object count of the header (6.2.2).
    pub fn from_bytes(bytes: &[u8]) -> Option<Message> {
        let (header, body) = bytes.split_first_chunk::<HEADER_BYTES>()?;
        let header = Header::from_bits(u16::from_le_bytes(*header));
        if body.len() != OBJECT_BYTES * header.objects() {
            return None;
        }
        Some(Message::with_body(header, body))
    }

    /// The header and the objects as on the wire, in an array of which the
    /// returned number of bytes is used, at most 30.
    pub fn to_bytes(&self) -> ([u8; HEADER_BYTES + BODY_BYTES], usize) {
        let mut out = [0; HEADER_BYTES + BODY_BYTES];
        let len = self.write_wire_bytes(&mut out);
        (out, len)
    }

    /// Writes the header and the whole body into `out` as on the wire and
    /// returns how many bytes count: the header and `len` bytes of the body.
    /// `out` holds at least `2 + BODY_BYTES` bytes.
    fn write_wire_bytes(&self, out: &mut [u8]) -> usize {
        let (header, body) = out.split_at_mut(HEADER_BYTES);
        header.copy_from_slice(&self.header.bits().to_le_bytes());
        body[..BODY_BYTES].copy_from_slice(&self.body);
        HEADER_BYTES + usize::from(self.len)
    }

    /// The message as a [`Packet`] for `sop`: header and body as on the wire,
    /// with the CRC.
    ///
    /// Returns `None` unless the message is valid ([`Message::is_valid`]) and
    /// may go out on `sop`: on SOP' and SOP'' bit 5 of the header is reserved
    /// (Table 6.2).
    #[cfg(feature = "codec")]
    pub fn to_packet(&self, sop: Sop) -> Option<Packet> {
        self.is_valid_on(sop).then(|| self.to_packet_unchecked(sop))
    }

    // Only the codec and the port of a role make packets.
    #[cfg(any(feature = "codec", feature = "source", feature = "sink"))]
    pub_with_raw! {
        /// The message as a packet for `sop`, as `to_packet` makes it,
        /// without the check.
        fn to_packet_unchecked(&self, sop: Sop) -> Packet {
            Packet::fill(sop, |payload| self.write_wire_bytes(payload))
        }
    }
}

#[cfg(feature = "codec")]
impl Message {
    /// The message in a packet whose length matches the object count of its
    /// header, as the decoder already checked. Returns `None` for any other
    /// packet.
    pub fn from_packet(packet: &Packet) -> Option<Message> {
        Message::from_bytes(packet.payload())
    }
}

/// Reads a bit field of a data object, as the spec tables give it: the lowest
/// bit (`shift`) and the `width`.
pub(crate) const fn field(bits: u32, shift: u32, width: u32) -> u32 {
    (bits >> shift) & ((1 << width) - 1)
}

/// Reads a one-bit field of a data object: `true` when bit `bit` is set.
pub(crate) const fn flag(bits: u32, bit: u32) -> bool {
    bits & (1 << bit) != 0
}

/// Writes a bit field of a data object, the inverse of `field`: `value` cut to
/// `width` bits and moved up to bit `shift`.
pub(crate) const fn put(value: u32, shift: u32, width: u32) -> u32 {
    (value & ((1 << width) - 1)) << shift
}

/// A numeric field of a data object as the spec tables give it: its lowest
/// bit, its width and the value of one step of it (50 for a voltage in 50 mV
/// units). Source and sink PDOs with the same field share one.
#[derive(Clone, Copy)]
pub(crate) struct Field {
    /// The lowest bit.
    shift: u32,
    /// The bits of the field.
    width: u32,
    /// What one step of the field is worth, in mV, mA or mW.
    unit: u32,
}

impl Field {
    /// The field at bits `shift` up, `width` wide, in steps of `unit`.
    pub(crate) const fn new(shift: u32, width: u32, unit: u32) -> Self {
        Field { shift, width, unit }
    }

    /// The value of the field in `bits`, in mV, mA or mW.
    pub(crate) const fn read(self, bits: u32) -> u32 {
        field(bits, self.shift, self.width) * self.unit
    }

    /// The field's bits for `value`: rounded down to a step and capped as
    /// `put_capped` does.
    pub(crate) const fn write(self, value: u32) -> u32 {
        put_capped(value / self.unit, self.shift, self.width)
    }

    /// The steps in the field, as the spec's value ranges count them.
    pub(crate) const fn steps(self, bits: u32) -> u32 {
        field(bits, self.shift, self.width)
    }
}

/// Writes a numeric field like `put`, but a `value` too big for `width` bits
/// writes the field's largest value instead of wrapping: a voltage too high
/// for its field stays the highest voltage it can carry, not a low one.
pub(crate) const fn put_capped(value: u32, shift: u32, width: u32) -> u32 {
    let max = (1 << width) - 1;
    put(if value > max { max } else { value }, shift, width)
}
