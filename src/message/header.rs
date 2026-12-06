//! Message Header, Table 6.2, and the message types of Tables 6.4, 6.5 and
//! 6.47. The header keeps its 16 bits as they are on the wire, reserved bits
//! included; the accessors read the fields.
//!
//! Not gated by a feature: the message layer is always public.

/// Bit 15, Extended: set for an extended message (Table 6.2).
const EXTENDED: u16 = 1 << 15;
/// The lowest bit of Number of Data Objects, bits 14..12 (6.2.2).
const OBJECTS_SHIFT: u32 = 12;
/// The lowest bit of MessageID, bits 11..9 (6.1.2).
const MESSAGE_ID_SHIFT: u32 = 9;
/// Bit 8: Port Power Role on SOP, Cable Plug on SOP' and SOP''.
const POWER_ROLE: u16 = 1 << 8;
/// The lowest bit of Specification Revision, bits 7..6.
const REVISION_SHIFT: u32 = 6;
/// Bit 5: Port Data Role on SOP, reserved on SOP' and SOP''.
const DATA_ROLE: u16 = 1 << 5;
/// The mask of a 3-bit field once shifted down: Number of Data Objects and
/// MessageID.
const THREE_BITS: u16 = 0b111;
/// Message Type, bits 4..0.
pub(super) const MESSAGE_TYPE: u16 = 0x1F;

/// The 16-bit Message Header (Table 6.2), kept as its bits, reserved bits
/// included: what was read goes out again unchanged.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Header(u16);

impl Header {
    /// A header with MessageID 0 and the fields of the arguments; reserved
    /// bits are 0.
    ///
    /// Extended is set for an extended message type. `objects` is cut to its
    /// low 3 bits. `sender` gives bits 8 and 5 as described at [`Sender`].
    pub const fn new(
        message_type: MessageType,
        objects: u8,
        sender: Sender,
        revision: SpecRevision,
    ) -> Self {
        let mut bits = message_type.code() as u16
            | ((objects as u16 & THREE_BITS) << OBJECTS_SHIFT)
            | ((revision.code() as u16) << REVISION_SHIFT);
        if let MessageType::Extended(_) = message_type {
            bits |= EXTENDED;
        }
        bits |= match sender {
            Sender::Port { power, data } => {
                (if matches!(power, PowerRole::Source) {
                    POWER_ROLE
                } else {
                    0
                }) | (if matches!(data, DataRole::Dfp) {
                    DATA_ROLE
                } else {
                    0
                })
            }
            Sender::PortToCable => 0,
            Sender::CablePlug => POWER_ROLE,
        };
        Header(bits)
    }

    /// The header with these bits as they are, reserved bits included.
    pub const fn from_bits(bits: u16) -> Self {
        Header(bits)
    }

    /// The 16 bits of the header.
    pub const fn bits(self) -> u16 {
        self.0
    }

    /// The Extended bit (bit 15).
    pub const fn is_extended(self) -> bool {
        self.0 & EXTENDED != 0
    }

    /// The Number of Data Objects field (bits 14..12, 6.2.2). For an extended
    /// message see Table 6.3.
    pub const fn objects(self) -> usize {
        ((self.0 >> OBJECTS_SHIFT) & THREE_BITS) as usize
    }

    /// The Number of Data Objects in `byte`, the second byte of a header on
    /// the wire (bits 14..12 of the header are its bits 6..4): what the
    /// decoder reads before the header is whole.
    #[inline(always)]
    pub(crate) const fn objects_in_second_byte(byte: u8) -> u8 {
        (byte >> (OBJECTS_SHIFT - u8::BITS)) & THREE_BITS as u8
    }

    /// The MessageID field (bits 11..9, 6.1.2).
    pub const fn message_id(self) -> u8 {
        ((self.0 >> MESSAGE_ID_SHIFT) & THREE_BITS) as u8
    }

    /// The header with MessageID set to the low 3 bits of `id`.
    pub const fn with_message_id(self, id: u8) -> Self {
        Header(
            (self.0 & !(THREE_BITS << MESSAGE_ID_SHIFT))
                | ((id as u16 & THREE_BITS) << MESSAGE_ID_SHIFT),
        )
    }

    /// The Specification Revision field (bits 7..6).
    pub const fn spec_revision(self) -> SpecRevision {
        SpecRevision::from_code((self.0 >> REVISION_SHIFT) as u8)
    }

    /// Bit 8: Port Power Role on SOP, Cable Plug on SOP' and SOP''.
    pub const fn power_role(self) -> PowerRole {
        if self.0 & POWER_ROLE != 0 {
            PowerRole::Source
        } else {
            PowerRole::Sink
        }
    }

    /// Bit 8 as Cable Plug on SOP' and SOP'': `true` for a cable plug or VPD.
    pub const fn is_from_cable_plug(self) -> bool {
        self.0 & POWER_ROLE != 0
    }

    /// Bit 5: Port Data Role on SOP, reserved on SOP' and SOP''.
    pub const fn data_role(self) -> DataRole {
        if self.0 & DATA_ROLE != 0 {
            DataRole::Dfp
        } else {
            DataRole::Ufp
        }
    }

    /// The Message Type, read from the table the header selects: Extended
    /// set, Table 6.47; else Number of Data Objects above 0, Table 6.5; else
    /// Table 6.4.
    pub const fn message_type(self) -> MessageType {
        let code = (self.0 & MESSAGE_TYPE) as u8;
        if self.is_extended() {
            MessageType::Extended(ExtendedType::from_code(code))
        } else if self.objects() > 0 {
            MessageType::Data(DataType::from_code(code))
        } else {
            MessageType::Control(ControlType::from_code(code))
        }
    }
}

/// Which table the Message Type field is read from (Table 6.2, bits 4..0).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum MessageType {
    /// Extended is 0 and Number of Data Objects is 0: Table 6.4.
    Control(ControlType),
    /// Extended is 0 and Number of Data Objects is above 0: Table 6.5.
    Data(DataType),
    /// Extended is 1: Table 6.47.
    Extended(ExtendedType),
}

impl From<ControlType> for MessageType {
    fn from(kind: ControlType) -> Self {
        MessageType::Control(kind)
    }
}

impl From<DataType> for MessageType {
    fn from(kind: DataType) -> Self {
        MessageType::Data(kind)
    }
}

impl From<ExtendedType> for MessageType {
    fn from(kind: ExtendedType) -> Self {
        MessageType::Extended(kind)
    }
}

impl MessageType {
    /// The 5-bit Message Type field value, whichever table it is from.
    #[inline]
    pub const fn code(self) -> u8 {
        match self {
            MessageType::Control(kind) => kind.code(),
            MessageType::Data(kind) => kind.code(),
            MessageType::Extended(kind) => kind.code(),
        }
    }
}

/// The Port Power Role of a port on SOP (Table 6.2, bit 8).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PowerRole {
    /// Bit 8 is 0.
    Sink,
    /// Bit 8 is 1.
    Source,
}

/// The Port Data Role of a port on SOP (Table 6.2, bit 5).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum DataRole {
    /// Bit 5 is 0.
    Ufp,
    /// Bit 5 is 1.
    Dfp,
}

/// Who sends the message, as bits 8 and 5 tell it: a port on SOP gives its
/// power and data role; on SOP' and SOP'' bit 8 is Cable Plug and bit 5 is
/// reserved.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Sender {
    /// A port on SOP, with the roles it has now.
    Port {
        /// Port Power Role, bit 8.
        power: PowerRole,
        /// Port Data Role, bit 5.
        data: DataRole,
    },
    /// A port on SOP' or SOP'': bit 8 (Cable Plug) is 0 and bit 5 is 0.
    PortToCable,
    /// A cable plug or VPD on SOP' or SOP'': bit 8 (Cable Plug) is 1 and
    /// bit 5 is 0.
    CablePlug,
}

impl Sender {
    /// A port on SOP with the Port Power Role Source (bit 8 is 1) and the Port
    /// Data Role DFP (bit 5 is 1).
    pub const SOURCE_DFP: Sender = Sender::Port {
        power: PowerRole::Source,
        data: DataRole::Dfp,
    };
    /// A port on SOP with the Port Power Role Sink (bit 8 is 0) and the Port
    /// Data Role UFP (bit 5 is 0).
    pub const SINK_UFP: Sender = Sender::Port {
        power: PowerRole::Sink,
        data: DataRole::Ufp,
    };
}

/// The Specification Revision field (Table 6.2, bits 7..6).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SpecRevision {
    /// Revision 1.0 (0b00), deprecated: a receiver takes it as 2.0.
    V1,
    /// Revision 2.0 (0b01), the lowest a port speaks (6.1.3).
    V2,
    /// Revision 3.x (0b10); which 3.x, the Revision message says (6.4.11).
    V3,
    /// The reserved code 0b11.
    Reserved,
}

impl SpecRevision {
    /// The revision for the low 2 bits of `code`.
    pub const fn from_code(code: u8) -> Self {
        match code & 0b11 {
            0b00 => SpecRevision::V1,
            0b01 => SpecRevision::V2,
            0b10 => SpecRevision::V3,
            _ => SpecRevision::Reserved,
        }
    }

    /// The lowest common revision of `self`, the one a port speaks, and
    /// `theirs`, which a message of the partner carries: what everything sent
    /// uses once the partner has spoken. Revision 1.0 is deprecated (6.1.3):
    /// 2.0 is the lowest spoken.
    pub const fn common(self, theirs: SpecRevision) -> SpecRevision {
        let theirs = match theirs {
            SpecRevision::V1 => SpecRevision::V2,
            theirs => theirs,
        };
        if theirs.code() < self.code() {
            theirs
        } else {
            self
        }
    }

    /// Whether the revision is PD 3.x. The reserved code counts as 3.x: a
    /// port answers it as it answers 3.0 (Not_Supported rather than Reject,
    /// 2 retries, the GoodCRC of 3.0), and the lowest common revision of
    /// 6.1.3 never comes out as it; `Message::is_valid` refuses to send it.
    pub const fn is_pd3(self) -> bool {
        matches!(self, SpecRevision::V3 | SpecRevision::Reserved)
    }

    /// The 2-bit code of this revision.
    pub const fn code(self) -> u8 {
        match self {
            SpecRevision::V1 => 0b00,
            SpecRevision::V2 => 0b01,
            SpecRevision::V3 => 0b10,
            SpecRevision::Reserved => 0b11,
        }
    }
}

code_enum!(
    /// The Message Type of a control message (6.3, Table 6.4): the header
    /// has Extended 0 and Number of Data Objects 0.
    ControlType: 5 bits, Other {
        /// Acknowledges that the previous message was correctly received, and
        /// carries its MessageID (6.3.1).
        GoodCrc = 1,
        /// Deprecated (6.3.2): a receiver answers with Not_Supported.
        GotoMin = 2,
        /// A positive acknowledgment by a receiver (6.3.3).
        Accept = 3,
        /// A negative acknowledgment by a receiver (6.3.4). It is not the
        /// answer to an unsupported message: that is Not_Supported.
        Reject = 4,
        /// Deprecated (6.3.5): a port may answer with Not_Supported or ignore
        /// it, a cable plug ignores it.
        Ping = 5,
        /// Says that the source's power supply has reached the desired
        /// operating condition (6.3.6).
        PsRdy = 6,
        /// Asks the port partner for its Source Capabilities (6.3.7).
        GetSourceCap = 7,
        /// Asks the port partner for its Sink Capabilities (6.3.8).
        GetSinkCap = 8,
        /// Asks to exchange the data roles, DFP and UFP (6.3.9).
        DrSwap = 9,
        /// Asks to exchange the power roles (6.3.10).
        PrSwap = 10,
        /// Asks to exchange the VCONN Source (6.3.11).
        VconnSwap = 11,
        /// Asks the port partner to wait and, optionally, retry its message
        /// later (6.3.12).
        Wait = 12,
        /// Recovers from a protocol layer error: the message counters and the
        /// policy engine go to a known state (6.3.13).
        SoftReset = 13,
        /// Resets the USB data connection and exits all Alternate Modes,
        /// keeping the power on VBUS (6.3.14).
        DataReset = 14,
        /// Says that the Data Reset is complete (6.3.15).
        DataResetComplete = 15,
        /// The answer to a message the port does not support or cannot
        /// interpret (6.3.16).
        NotSupported = 16,
        /// Asks for additional information about the port's Source Capabilities
        /// (6.3.17).
        GetSourceCapExtended = 17,
        /// Asks for the present status of the port partner on SOP, or of an
        /// active cable on SOP' or SOP'' (6.3.18).
        GetStatus = 18,
        /// Sent by the new source in a Fast Role Swap to resynchronize the
        /// state machines (6.3.19).
        FrSwap = 19,
        /// Asks a source for additional information about its PPS status
        /// (6.3.20).
        GetPpsStatus = 20,
        /// Asks for the alpha-2 country codes the port partner supports
        /// (6.3.21).
        GetCountryCodes = 21,
        /// Asks for additional information about the port partner's Sink
        /// Capabilities (6.3.22).
        GetSinkCapExtended = 22,
        /// Asks a port partner acting as a source for its port type and its
        /// maximum and present capabilities (6.3.23).
        GetSourceInfo = 23,
        /// Asks for the Revision and Version of the PD spec that the port
        /// partner (SOP) or the cable plug (SOP', SOP'') supports (6.3.24).
        GetRevision = 24,
    }
);

code_enum!(
    /// The Message Type of a data message (6.4, Table 6.5): the header has
    /// Extended 0 and Number of Data Objects above 0.
    DataType: 5 bits, Other {
        /// The PDOs a source offers, 1 to 7 (6.4.1.1).
        SourceCapabilities = 1,
        /// The RDO with which a sink asks the source for a change in VBUS
        /// (6.4.2).
        Request = 2,
        /// Asks the port to enter a PHY layer test mode (6.4.3).
        Bist = 3,
        /// The PDOs that describe the power and voltage a sink requires
        /// (6.4.1.2).
        SinkCapabilities = 4,
        /// Current information about a battery (6.4.4).
        BatteryStatus = 5,
        /// Tells the port partner about a status change event (6.4.5).
        Alert = 6,
        /// Asks the port partner for country specific information (6.4.6).
        GetCountryInfo = 7,
        /// Sent by the DFP to its UFP, and to the cable plugs of an active
        /// cable, to enter a USB mode (6.4.7).
        EnterUsb = 8,
        /// The RDO and a copy of the PDO it requests (6.4.8).
        EprRequest = 9,
        /// Enters, acknowledges and exits EPR Mode (6.4.9).
        EprMode = 10,
        /// The overall capabilities of a port acting as a source (6.4.10).
        SourceInfo = 11,
        /// The highest PD revision at which the port can operate (6.4.11).
        Revision = 12,
        /// Exchanges information outside what the spec defines: a VDM Header
        /// and up to 6 more data objects (6.4.12).
        VendorDefined = 15,
    }
);

code_enum!(
    /// The Message Type of an extended message (6.5, Table 6.47): the
    /// header has Extended 1.
    ExtendedType: 5 bits, Other {
        /// Tells a sink more about the capabilities of a source (6.5.2).
        SourceCapabilitiesExtended = 1,
        /// The present status of the sender, the answer to Get_Status (6.5.3).
        Status = 2,
        /// Asks for the capability of a battery of the port partner (6.5.4).
        GetBatteryCap = 3,
        /// Asks for the status of a battery of the port partner (6.5.5).
        GetBatteryStatus = 4,
        /// The answer to Get_Battery_Cap: the data block of one battery
        /// (6.5.6).
        BatteryCapabilities = 5,
        /// Asks for manufacturer specific information about the port partner, a
        /// cable plug or a battery (6.5.7).
        GetManufacturerInfo = 6,
        /// The answer to Get_Manufacturer_Info (6.5.8).
        ManufacturerInfo = 7,
        /// Passes a security data structure to the port partner or a cable plug
        /// (6.5.9).
        SecurityRequest = 8,
        /// Passes a security data structure back to the port that sent
        /// Security_Request (6.5.10).
        SecurityResponse = 9,
        /// Passes a PDFU data structure in a firmware update between port
        /// partners or a port and a cable plug (6.5.11).
        FirmwareUpdateRequest = 10,
        /// Passes a firmware update data structure back to the port that sent
        /// Firmware_Update_Request (6.5.12).
        FirmwareUpdateResponse = 11,
        /// Lets a sink learn the operational status of a source (6.5.13).
        PpsStatus = 12,
        /// Country specific information from the port partner (6.5.14).
        CountryInfo = 13,
        /// The alpha-2 country codes for which the port partner has country
        /// specific information (6.5.15).
        CountryCodes = 14,
        /// Tells a source more about the capabilities of a sink (6.5.16).
        SinkCapabilitiesExtended = 15,
        /// Extends the control message space (6.5.17).
        ExtendedControl = 16,
        /// The PDOs a source offers in EPR Mode, 1 to 11 (6.5.18).
        EprSourceCapabilities = 17,
        /// The PDOs an EPR sink requires, sent in answer to EPR_Get_Sink_Cap
        /// (6.5.19).
        EprSinkCapabilities = 18,
        /// Exchanges information outside what the spec defines, in the extended
        /// message format (6.5.20).
        VendorDefinedExtended = 30,
    }
);
