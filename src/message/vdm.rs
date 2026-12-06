//! Vendor Defined Messages (6.4.12): the VDM Header (Tables 6.32, 6.33), the
//! Discover Identity request, its ACKs and NAK (6.4.12.3), and the cable's
//! VBUS current from a cable plug's ACK. The VDOs are in `vdo`.
//!
//! Not gated by a feature: the message layer is always public.

use super::header::{DataType, MessageType, Sender, SpecRevision};
use super::vdo::{ConnectorType, DfpProductType, DfpVdo, IdHeader, ProductVdo, UfpProductType};
use super::{Message, field, put};
use crate::codec::frame::Sop;
use crate::units::Milliamps;

/// The first Command code an SVID defines; 16 to 31 are its own (Table 6.33).
const FIRST_SVID_SPECIFIC: u8 = 16;
/// The objects every Discover Identity ACK has: the VDM Header, the ID Header,
/// the Cert Stat and the Product VDO (6.4.12.3); the product type VDOs
/// follow.
pub(crate) const IDENTITY_OBJECTS: usize = 4;

/// The Standard ID (SVID) that the USB-IF allocated to this specification
/// (Table 6.33).
pub const PD_SID: u16 = 0xFF00;

/// Bit 15, VDM Type: 1 for a Structured VDM Header (Tables 6.32, 6.33).
const STRUCTURED: u32 = 1 << 15;

/// The VDM Header, the first object of a Vendor_Defined message (6.4.12). Bit
/// 15, VDM Type, tells which of the two formats it is.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum VdmHeader {
    /// VDM Type 1 (Table 6.33).
    Structured(Structured),
    /// VDM Type 0 (Table 6.32).
    Unstructured {
        /// Vendor ID, bits 31..16.
        vid: u16,
        /// Available for Vendor Use, bits 14..0.
        vendor_use: u16,
    },
}

impl VdmHeader {
    /// A Structured VDM Header with Object Position 0.
    pub const fn structured(
        svid: u16,
        version: SvdmVersion,
        command_type: CommandType,
        command: Command,
    ) -> Self {
        VdmHeader::Structured(Structured {
            svid,
            version,
            object_position: 0,
            command_type,
            command,
        })
    }

    /// The header for the bits of the first object. Bit 15 selects the
    /// format; the reserved bit 5 of a Structured header is dropped.
    pub const fn from_bits(bits: u32) -> Self {
        let svid = (bits >> 16) as u16;
        if bits & STRUCTURED == 0 {
            return VdmHeader::Unstructured {
                vid: svid,
                vendor_use: field(bits, 0, 15) as u16,
            };
        }
        VdmHeader::Structured(Structured {
            svid,
            version: SvdmVersion {
                major: field(bits, 13, 2) as u8,
                minor: field(bits, 11, 2) as u8,
            },
            object_position: field(bits, 8, 3) as u8,
            command_type: match field(bits, 6, 2) {
                0b00 => CommandType::Request,
                0b01 => CommandType::Ack,
                0b10 => CommandType::Nak,
                _ => CommandType::Busy,
            },
            command: Command::from_code(field(bits, 0, 5) as u8),
        })
    }

    /// The 32 bits of the header. VDM Type is set to match the variant and
    /// the reserved bit 5 is 0; fields wider than their bits are cut.
    pub const fn bits(self) -> u32 {
        match self {
            VdmHeader::Unstructured { vid, vendor_use } => {
                put(vid as u32, 16, 16) | put(vendor_use as u32, 0, 15)
            }
            VdmHeader::Structured(vdm) => {
                put(vdm.svid as u32, 16, 16)
                    | STRUCTURED
                    | put(vdm.version.major as u32, 13, 2)
                    | put(vdm.version.minor as u32, 11, 2)
                    | put(vdm.object_position as u32, 8, 3)
                    | put(vdm.command_type as u32, 6, 2)
                    | put(vdm.command.code() as u32, 0, 5)
            }
        }
    }
}

/// The fields of a Structured VDM Header (Table 6.33), VDM Type 1. The
/// reserved bit 5 is not kept.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Structured {
    /// Standard or Vendor ID, bits 31..16.
    pub svid: u16,
    /// Structured VDM Version, bits 14..11.
    pub version: SvdmVersion,
    /// Object Position, bits 10..8 (6.4.12.2.2).
    pub object_position: u8,
    /// Command Type, bits 7..6.
    pub command_type: CommandType,
    /// Command, bits 4..0.
    pub command: Command,
}

/// The Structured VDM Version of a VDM Header: major and minor as the raw 2-bit
/// fields, ordered by major, then minor (6.4.12.2.1, 8.5.1).
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SvdmVersion {
    /// Structured VDM Version (Major), as the 2-bit field of Table 6.33
    /// (bits 14..13): 0 is version 1.0, 1 is 2.x, 2 and 3 are invalid.
    pub major: u8,
    /// Structured VDM Version (Minor), as the 2-bit field of Table 6.33
    /// (bits 12..11): for Command 0 to 15, 0 is version 2.0 and 1 is 2.1.
    pub minor: u8,
}

impl SvdmVersion {
    /// Deprecated for new designs; a PD 2.0 port speaks only this one
    /// (`for_revision`).
    pub const V1_0: SvdmVersion = SvdmVersion {
        major: 0b00,
        minor: 0b00,
    };
    /// The first 2.x version; majors 0b10 and 0b11 read as it (`answering`).
    pub const V2_0: SvdmVersion = SvdmVersion {
        major: 0b01,
        minor: 0b00,
    };
    /// The newest version, which PD 3.x ports speak (`for_revision`).
    pub const V2_1: SvdmVersion = SvdmVersion {
        major: 0b01,
        minor: 0b01,
    };

    /// The newest version a port of this revision speaks: 2.1 for PD 3.x
    /// (implemented to 3.1 version 1.6 or newer), 1.0 for PD 2.0.
    pub const fn for_revision(revision: SpecRevision) -> Self {
        match revision {
            SpecRevision::V3 | SpecRevision::Reserved => SvdmVersion::V2_1,
            SpecRevision::V1 | SpecRevision::V2 => SvdmVersion::V1_0,
        }
    }

    /// The version a responder of version `self` answers in: `received` when
    /// that is lower (8.5.1); majors 0b10 and 0b11 count as 2.x.
    pub fn answering(self, received: SvdmVersion) -> Self {
        let received = if received.major > 0b01 {
            SvdmVersion::V2_0
        } else {
            received
        };
        self.min(received)
    }
}

/// The Command Type field of a Structured VDM Header (Table 6.33, bits
/// 7..6; 6.4.12.2.3). The discriminants are the codes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum CommandType {
    /// REQ: a request from the initiator.
    Request = 0b00,
    /// ACK: the responder's normal answer.
    Ack = 0b01,
    /// NAK: the responder refuses the request.
    Nak = 0b10,
    /// BUSY: the responder cannot answer now; the request may be retried.
    Busy = 0b11,
}

code_enum!(
    /// The Command of a Structured VDM Header (Table 6.33, bits 4..0): 0 is
    /// invalid, 7-15 reserved, 16-31 SVID specific; all of them `Other`.
    Command: 5 bits, Other {
        /// Asks the port partner, or a cable plug or VPD, to identify itself
        /// (6.4.12.3).
        DiscoverIdentity = 1,
        /// Asks for the SVIDs for which the responder has modes (6.4.12.4).
        DiscoverSvids = 2,
        /// Asks for the modes the responder supports for one SVID (6.4.12.5).
        DiscoverModes = 3,
        /// Orders the responder to enter an Alternate Mode (6.4.12.6).
        EnterMode = 4,
        /// Orders the responder to exit its Active Mode (6.4.12.7).
        ExitMode = 5,
        /// Notifies the responder that the initiator requires service
        /// (6.4.12.8).
        Attention = 6,
    }
);

impl Command {
    /// `true` for the codes 16 to 31, which the SVID defines (Table 6.33).
    pub const fn is_svid_specific(self) -> bool {
        self.code() >= FIRST_SVID_SPECIFIC
    }
}

/// What a port reports about itself in Discover Identity (6.4.12.3).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Identity {
    /// USB Vendor ID, bits 15..0 of the ID Header VDO (Table 6.34).
    pub vid: u16,
    /// USB Product ID, bits 31..16 of the Product VDO (Table 6.39).
    pub pid: u16,
    /// XID, the Cert Stat VDO (Table 6.38); 0 when the vendor has none.
    pub xid: u32,
    /// bcdDevice, bits 15..0 of the Product VDO (Table 6.39).
    pub bcd_device: u16,
}

impl Message {
    /// The VDM Header of a Vendor_Defined message. Returns `None` for any other
    /// message type, or if there is no first object.
    pub fn vdm_header(&self) -> Option<VdmHeader> {
        if self.message_type() != MessageType::Data(DataType::VendorDefined) {
            return None;
        }
        Some(VdmHeader::from_bits(self.object(0)?))
    }

    /// A Discover Identity request (6.4.12.3) to the PD SID, with only the
    /// VDM Header.
    ///
    /// The initiator asks in the newest version of its revision. Returns
    /// `None` for the Reserved revision.
    pub fn discover_identity(sender: Sender, revision: SpecRevision) -> Option<Message> {
        Message::discover_identity_unchecked(sender, revision).checked()
    }

    /// The message of `discover_identity`, without the check.
    pub(crate) fn discover_identity_unchecked(sender: Sender, revision: SpecRevision) -> Message {
        let version = SvdmVersion::for_revision(revision);
        let vdm = VdmHeader::structured(
            PD_SID,
            version,
            CommandType::Request,
            Command::DiscoverIdentity,
        );
        Message::data_unchecked(DataType::VendorDefined, sender, revision, &[vdm.bits()])
    }

    /// A NAK (6.4.12.2.3) to a Structured VDM `command` of `svid`, answering
    /// in `version`. Only the VDM Header, with Object Position 0.
    ///
    /// Returns `None` unless the message is valid ([`Message::is_valid`]):
    /// for SVID 0, command 0, an invalid version, or the Reserved revision.
    pub fn vdm_nak(
        svid: u16,
        command: Command,
        version: SvdmVersion,
        sender: Sender,
        revision: SpecRevision,
    ) -> Option<Message> {
        Message::vdm_nak_unchecked(svid, command, version, sender, revision).checked()
    }

    /// The message of `vdm_nak`, without the check.
    pub(crate) fn vdm_nak_unchecked(
        svid: u16,
        command: Command,
        version: SvdmVersion,
        sender: Sender,
        revision: SpecRevision,
    ) -> Message {
        let vdm = VdmHeader::structured(svid, version, CommandType::Nak, command);
        Message::data_unchecked(DataType::VendorDefined, sender, revision, &[vdm.bits()])
    }

    /// The Discover Identity ACK of a source with no USB data and no modes.
    /// Structured VDM 2.x adds the DFP product type, Power Brick, which brings
    /// a DFP VDO, and the connector type; 1.0 has neither.
    ///
    /// Returns `None` unless the message is valid ([`Message::is_valid`]):
    /// for an invalid version, or the Reserved revision.
    pub fn discover_identity_ack(
        identity: &Identity,
        version: SvdmVersion,
        sender: Sender,
        revision: SpecRevision,
    ) -> Option<Message> {
        Message::discover_identity_ack_unchecked(identity, version, sender, revision).checked()
    }

    /// The message of `discover_identity_ack`, without the check.
    pub(crate) fn discover_identity_ack_unchecked(
        identity: &Identity,
        version: SvdmVersion,
        sender: Sender,
        revision: SpecRevision,
    ) -> Message {
        identity_ack(
            identity,
            version,
            SOURCE_ID_HEADER,
            Some(SOURCE_DFP_VDO),
            sender,
            revision,
        )
    }

    /// The Discover Identity ACK of a sink with no USB data and no modes: a PSD
    /// (Power Sink Device) in Structured VDM 2.x, which brings no product type
    /// VDO (Table 6.35); "not a UFP" in 1.0, which has no PSD.
    ///
    /// Returns `None` as `discover_identity_ack` does.
    pub fn discover_identity_ack_psd(
        identity: &Identity,
        version: SvdmVersion,
        sender: Sender,
        revision: SpecRevision,
    ) -> Option<Message> {
        Message::discover_identity_ack_psd_unchecked(identity, version, sender, revision).checked()
    }

    /// The message of `discover_identity_ack_psd`, without the check.
    pub(crate) fn discover_identity_ack_psd_unchecked(
        identity: &Identity,
        version: SvdmVersion,
        sender: Sender,
        revision: SpecRevision,
    ) -> Message {
        identity_ack(identity, version, PSD_ID_HEADER, None, sender, revision)
    }

    /// The VBUS current rating in a cable plug's Discover Identity ACK: the
    /// `current` of `DiscoveredIdentity::cable`, read on SOP'. 0b10 is 5 A,
    /// 0b01 and the invalid codes 3 A (Table 6.42: the receiver assumes 0b01);
    /// an active cable without VBUS Through Cable is 3 A, its rating is
    /// ignored then (Table 6.43).
    ///
    /// Returns `None` if the message is not from a cable plug or VPD (Cable
    /// Plug bit of the header), is not a Structured Discover Identity ACK of
    /// the PD SID, or is not a passive cable with its Cable VDO or an active
    /// one with VDO1 and VDO2.
    pub fn cable_max_current(&self) -> Option<Milliamps> {
        if !self.header.is_from_cable_plug() {
            return None;
        }
        Some(self.discovered_identity(Sop::SopPrime)?.cable()?.current)
    }
}

/// The ID Header of a source in Structured VDM 2.x, without its VID: a
/// Power Brick (Product Type (DFP), which brings a DFP VDO) with a USB Type-C
/// receptacle, not a UFP (Table 6.34).
const SOURCE_ID_HEADER: u32 = IdHeader {
    usb_host: false,
    usb_device: false,
    product_type: UfpProductType::NotUfp.code(),
    modal_operation: false,
    dfp_product_type: DfpProductType::PowerBrick,
    connector: ConnectorType::Receptacle,
    vid: 0,
}
.bits();

/// The ID Header of a sink in Structured VDM 2.x, without its VID: a PSD
/// with a USB Type-C receptacle, not a DFP (Table 6.34).
const PSD_ID_HEADER: u32 = IdHeader {
    usb_host: false,
    usb_device: false,
    product_type: UfpProductType::Psd.code(),
    modal_operation: false,
    dfp_product_type: DfpProductType::NotDfp,
    connector: ConnectorType::Receptacle,
    vid: 0,
}
.bits();

/// The DFP VDO of a source without USB data: version 1.2, no host
/// capabilities, port 0 (Table 6.41).
const SOURCE_DFP_VDO: u32 = DfpVdo {
    version: DfpVdo::VERSION_1_2,
    usb4_host: false,
    usb3_2_host: false,
    usb2_host: false,
    port_number: 0,
}
.bits();

/// A Discover Identity ACK (6.4.12.3) of a port with no USB data and no modes:
/// the ID Header (`id_header` with the VID), the Cert Stat VDO, the Product
/// VDO, then `dfp_vdo` when there is one. Structured VDM 1.0 has no product
/// types or connector type: its ID Header is the VID alone, and no DFP VDO is
/// sent.
fn identity_ack(
    identity: &Identity,
    version: SvdmVersion,
    id_header: u32,
    dfp_vdo: Option<u32>,
    sender: Sender,
    revision: SpecRevision,
) -> Message {
    let vdm = VdmHeader::structured(PD_SID, version, CommandType::Ack, Command::DiscoverIdentity);
    let v1 = version.major == SvdmVersion::V1_0.major;
    let id_header = if v1 { 0 } else { id_header } | u32::from(identity.vid);
    let product = ProductVdo {
        pid: identity.pid,
        bcd_device: identity.bcd_device,
    };
    let mut objects = [vdm.bits(), id_header, identity.xid, product.bits(), 0];
    let count = match dfp_vdo {
        Some(dfp_vdo) if !v1 => {
            objects[IDENTITY_OBJECTS] = dfp_vdo;
            IDENTITY_OBJECTS + 1
        }
        _ => IDENTITY_OBJECTS,
    };
    Message::data_unchecked(DataType::VendorDefined, sender, revision, &objects[..count])
}
