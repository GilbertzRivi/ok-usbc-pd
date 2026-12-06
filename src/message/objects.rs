//! The data objects of the data messages (6.4.3 to 6.4.11), in the order of
//! their sections: BIST (Table 6.23), BSDO (Table 6.24), ADO (Table 6.25),
//! CCDO (Table 6.26), EUDO (Table 6.27), EPR_Request (Figure 6.3), EPRMDO
//! (Table 6.28), SIDO1 and SIDO2 (Tables 6.29, 6.30), RMDO (Table 6.31). Plus
//! Not_Supported, which PD 2.0 does not have.
//!
//! Every single object type has `from_bits` (reads the 32 bits of one data
//! object) and `bits` (writes them); `SourceInfo`, which is two objects, has
//! `objects` and `message` instead. Reserved bits are not kept: `bits`
//! writes them as 0. This module is always public; no feature gates it.

use super::header::{ControlType, DataType, MessageType, Sender, SpecRevision};
use super::pdo::SourcePdo;
use super::rdo::Request;
use super::vdo::UsbSpeed;
use super::{Message, field, flag, put, put_capped};
use crate::spec::{DEFAULT_CURRENT, MAX_CURRENT, MW_PER_W};
use crate::units::{Milliamps, Milliwatts};

/// A battery capacity that is not known, in Battery_Status and
/// Battery_Capabilities (Tables 6.24, 6.55).
pub const UNKNOWN_CAPACITY: u16 = 0xFFFF;

code_enum!(
    /// The BIST Test Mode of a BIST message (Table 6.23); any other mode makes
    /// the receiver ignore the message.
    BistMode: 4 bits, Other {
        /// The PHY layer sends a continuous BMC string of alternating
        /// 1s and 0s (5.4.1).
        CarrierMode = 0b0101,
        /// The port sends only GoodCRC messages until a Hard Reset
        /// (6.4.3.1).
        TestData = 0b1000,
        /// A master port of a Shared Capacity Port enters a compliance
        /// mode that offers the maximum Source Capabilities on every port
        /// (6.4.3.3).
        SharedTestModeEntry = 0b1001,
        /// The port exits the BIST Shared Capacity Test Mode (6.4.3.4).
        SharedTestModeExit = 0b1010,
    }
);

impl BistMode {
    /// The BIST Test Mode of a BIST data object (Table 6.23 bits 31..28).
    /// Bits 27..0 are reserved and ignored.
    pub const fn from_bits(bdo: u32) -> Self {
        BistMode::from_code(field(bdo, 28, 4) as u8)
    }

    /// The BIST data object: the mode's 4-bit code in bits 31..28, the rest
    /// 0.
    pub const fn bits(self) -> u32 {
        put(self.code() as u32, 28, 4)
    }

    /// A BIST message (6.4.3) with this mode's data object alone.
    ///
    /// Returns `None` for Test Data, which carries 6 more objects
    /// (`Message::data`), and unless the message is valid
    /// ([`Message::is_valid`]): for an `Other` mode, or a Shared Test Mode
    /// before PD 3.0.
    pub fn message(self, sender: Sender, revision: SpecRevision) -> Option<Message> {
        Message::data(DataType::Bist, sender, revision, &[self.bits()])
    }
}

/// The Battery Status Data Object (BSDO, Table 6.24).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BatteryStatus {
    /// Battery Present Capacity (bits 31..16), the state of charge.
    ///
    /// In 0.1 Wh. It is `None` for 0xFFFF (unknown).
    pub present_capacity: Option<u16>,
    /// Invalid Battery Reference (bit 8): the Get_Battery_Status message
    /// named a battery or slot that does not exist.
    pub invalid_battery_reference: bool,
    /// Battery Present (bit 9).
    pub present: bool,
    /// Battery Charging Status (bits 11..10).
    ///
    /// It is `None` without a battery present.
    ///
    /// `from_bits` also gives `None` for the invalid code 0b11 with a battery
    /// present; `bits` writes `None` with a battery present as 0b11.
    pub charging: Option<ChargingStatus>,
}

impl BatteryStatus {
    /// The status in a BSDO. Bits 15..12 and 7..0 are reserved and
    /// ignored.
    pub const fn from_bits(bsdo: u32) -> Self {
        let present = flag(bsdo, 9);
        let capacity = field(bsdo, 16, 16) as u16;
        BatteryStatus {
            present_capacity: if capacity == UNKNOWN_CAPACITY {
                None
            } else {
                Some(capacity)
            },
            invalid_battery_reference: flag(bsdo, 8),
            present,
            charging: match (present, field(bsdo, 10, 2)) {
                (false, _) => None,
                (true, 0b00) => Some(ChargingStatus::Charging),
                (true, 0b01) => Some(ChargingStatus::Discharging),
                (true, 0b10) => Some(ChargingStatus::Idle),
                // 0b11: invalid, ignored (Table 6.24).
                (true, _) => None,
            },
        }
    }

    /// The BSDO. An unknown capacity is written as `UNKNOWN_CAPACITY`; the charging
    /// status of a missing battery as 0b00.
    pub const fn bits(self) -> u32 {
        let capacity = match self.present_capacity {
            Some(capacity) => capacity,
            None => UNKNOWN_CAPACITY,
        };
        // None with a battery present was the invalid 0b11.
        let charging = match self.charging {
            Some(status) => status as u32,
            None if self.present => 0b11,
            None => 0b00,
        };
        put(capacity as u32, 16, 16)
            | put(charging, 10, 2)
            | put(self.present as u32, 9, 1)
            | put(self.invalid_battery_reference as u32, 8, 1)
    }

    /// A Battery_Status message (6.4.4) with this BSDO.
    ///
    /// Returns `None` if a battery is present without a charging status,
    /// if the status does not read back as it is (a charging status without
    /// a battery), or for a revision before PD 3.0.
    pub fn message(self, sender: Sender, revision: SpecRevision) -> Option<Message> {
        if BatteryStatus::from_bits(self.bits()) != self {
            return None;
        }
        Message::data(DataType::BatteryStatus, sender, revision, &[self.bits()])
    }
}

/// Battery Charging Status (Table 6.24 bits 11..10), valid when Battery
/// Present is 1. The discriminants are the codes; 0b11 is invalid.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ChargingStatus {
    /// Battery is Charging.
    Charging = 0b00,
    /// Battery is Discharging.
    Discharging = 0b01,
    /// Battery is Idle.
    Idle = 0b10,
}

/// The Alert Data Object (ADO, Table 6.25).
///
/// The battery and extended alert fields are kept as received, also when the
/// Battery Status Change Event bit or the Extended Alert Event bit that
/// makes them valid is 0 (the spec reserves them then).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Alert {
    /// Type of Alert, ADO bits 31..24 as bits 7..0: a mask of the flags in
    /// [`alert`]. Bit 0 (ADO bit 24) is reserved: `from_bits` drops it and
    /// `bits` writes it as 0.
    pub type_of_alert: u8,
    /// Fixed Batteries (bits 23..20): bit 0 is Battery 0, bit 3 is Battery 3.
    /// Valid when Battery Status Change Event is 1.
    pub fixed_batteries: u8,
    /// Hot Swappable Batteries (bits 19..16): bit 0 is Battery 4, bit 3 is
    /// Battery 7. Valid when Battery Status Change Event is 1.
    pub hot_swappable_batteries: u8,
    /// Extended Alert Event Type (bits 3..0), raw. Valid when Extended Alert
    /// Event is 1; [`Alert::extended_alert`] names it.
    pub extended_alert_type: u8,
}

impl Alert {
    /// The alert in an ADO. Bits 15..4 are reserved and ignored.
    pub const fn from_bits(ado: u32) -> Self {
        Alert {
            type_of_alert: field(ado, 24, 8) as u8 & !1,
            fixed_batteries: field(ado, 20, 4) as u8,
            hot_swappable_batteries: field(ado, 16, 4) as u8,
            extended_alert_type: field(ado, 0, 4) as u8,
        }
    }

    /// `extended_alert_type` as a named value; a value without a name is
    /// reserved (Table 6.25).
    pub const fn extended_alert(self) -> ExtendedAlert {
        ExtendedAlert::from_code(self.extended_alert_type)
    }

    /// The ADO, with the fields at their Table 6.25 positions; the reserved
    /// bits 24 and 15..4 are 0.
    pub const fn bits(self) -> u32 {
        put((self.type_of_alert & !1) as u32, 24, 8)
            | put(self.fixed_batteries as u32, 20, 4)
            | put(self.hot_swappable_batteries as u32, 16, 4)
            | put(self.extended_alert_type as u32, 0, 4)
    }

    /// An Alert message with this ADO as its only data object.
    ///
    /// Returns `None` if a field does not fit its bits (`bits` would cut it),
    /// or unless the message is valid ([`Message::is_valid`]): the battery
    /// fields need Battery Status Change Event, a named Extended Alert Event
    /// Type needs Extended Alert Event (Table 6.25).
    pub fn message(self, sender: Sender, revision: SpecRevision) -> Option<Message> {
        if Alert::from_bits(self.bits()) != self {
            return None;
        }
        self.message_unchecked(sender, revision).checked()
    }

    /// The message of `message`, without the check.
    pub(crate) fn message_unchecked(self, sender: Sender, revision: SpecRevision) -> Message {
        Message::data_unchecked(DataType::Alert, sender, revision, &[self.bits()])
    }
}

/// The flags of Type of Alert (ADO bits 31..24, here as bits 7..0); bit 24 is
/// reserved.
pub mod alert {
    /// ADO bit 25: a battery changed between charging, discharging and neither,
    /// or a hot swappable battery was attached or detached.
    pub const BATTERY_STATUS_CHANGE: u8 = 1 << 1;
    /// ADO bit 26: a source detected that its output current exceeds its limits
    /// and triggered its protection. Reserved for a sink.
    pub const OCP: u8 = 1 << 2;
    /// ADO bit 27: a source or sink shut down on over-temperature and triggered
    /// its protection.
    pub const OTP: u8 = 1 << 3;
    /// ADO bit 28: the operating condition entered or left the warning or over
    /// temperature state, or a source in PPS mode changed between Constant
    /// Voltage and Current Limit.
    pub const OPERATING_CONDITION_CHANGE: u8 = 1 << 4;
    /// ADO bit 29: the input of the source or sink changed, for example the AC
    /// input was removed and a battery took over.
    pub const SOURCE_INPUT_CHANGE: u8 = 1 << 5;
    /// ADO bit 30: the output voltage exceeded its limits and triggered the
    /// protection. A sink sets it, a source may.
    pub const OVP: u8 = 1 << 6;
    /// ADO bit 31: an Extended Alert Event; `Alert::extended_alert_type` says
    /// which one.
    pub const EXTENDED_ALERT_EVENT: u8 = 1 << 7;
}

code_enum!(
    /// Extended Alert Event Type (Table 6.25 bits 3..0).
    ExtendedAlert: 4 bits, Other {
        /// The DFP moved into a new power state, which the power state change
        /// byte of Status carries (DFP only, 6.4.5.1).
        PowerStateChange = 1,
        /// The power button of the UFP was pressed (UFP only, 6.4.5.2).
        PowerButtonPress = 2,
        /// The power button of the UFP was released (UFP only, 6.4.5.3).
        PowerButtonRelease = 3,
        /// A controller of the UFP wakes the DFP, for example Wake on LAN (UFP
        /// only, 6.4.5.4).
        ControllerInitiatedWake = 4,
        /// The source is about to send reduced Source Capabilities (Source
        /// only, 6.4.5.5).
        SourceReducingCapabilities = 5,
    }
);

/// A Country Code Data Object (CCDO, Table 6.26): an ISO 3166 alpha-2 code,
/// "CN" is 0x434E0000.
///
/// The two bytes are the First Character (bits 31..24) and the Second
/// Character (bits 23..16) as received; they are not checked.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct CountryCode(pub [u8; 2]);

impl CountryCode {
    /// The country code in a CCDO. Bits 15..0 are reserved and ignored.
    pub const fn from_bits(ccdo: u32) -> Self {
        CountryCode([field(ccdo, 24, 8) as u8, field(ccdo, 16, 8) as u8])
    }

    /// The CCDO: the first character in bits 31..24, the second in bits
    /// 23..16.
    pub const fn bits(self) -> u32 {
        put(self.0[0] as u32, 24, 8) | put(self.0[1] as u32, 16, 8)
    }

    /// A Get_Country_Info message (6.4.6) asking for this country.
    ///
    /// Returns `None` unless both characters are capital letters, or for a
    /// revision before PD 3.0.
    pub fn message(self, sender: Sender, revision: SpecRevision) -> Option<Message> {
        Message::data(DataType::GetCountryInfo, sender, revision, &[self.bits()])
    }
}

/// The Enter USB Data Object (EUDO, Table 6.27). A cable plug ignores
/// everything but the USB Mode.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct EnterUsb {
    /// USB Mode (bits 30..28): the mode the port partner is to enter.
    pub mode: UsbMode,
    /// USB4 DRD (bit 26): the Host DFP can operate as a USB4 device.
    pub usb4_drd: bool,
    /// USB3 DRD (bit 25): the Host DFP can operate as a USB3 device.
    pub usb3_drd: bool,
    /// Cable Speed (bits 23..21): the cable's maximum speed.
    ///
    /// The invalid codes read as Gen 4.
    pub cable_speed: UsbSpeed,
    /// Cable Type (bits 20..19).
    pub cable_type: CableType,
    /// Cable Current (bits 18..17): the cable's current capability, 3 A or
    /// 5 A.
    ///
    /// It is `None` if no VBUS goes through the cable (0b00, and 0b01, which
    /// reads as 0b00).
    ///
    /// `bits` writes 5 A for 5000 mA or more and 3 A for any other value.
    pub cable_current: Option<Milliamps>,
    /// PCIe Support (bit 16): PCIe tunneling is supported by the Host.
    pub pcie: bool,
    /// DP Support (bit 15): DP tunneling is supported by the Host.
    pub dp: bool,
    /// TBT Support (bit 14): Thunderbolt is supported by the Host's USB4
    /// Connection Manager.
    pub tbt: bool,
    /// Host Present (bit 13): a Host is present at the top of the USB tree.
    /// When set, `pcie`, `dp` and `tbt` are the Host's capabilities.
    pub host_present: bool,
}

impl EnterUsb {
    /// The Enter_USB fields in an EUDO. Bits 31, 27, 24 and 12..0 are reserved
    /// and ignored.
    pub const fn from_bits(eudo: u32) -> Self {
        EnterUsb {
            mode: match field(eudo, 28, 3) {
                0b000 => UsbMode::Usb2,
                0b001 => UsbMode::Usb3_2,
                _ => UsbMode::Usb4,
            },
            usb4_drd: flag(eudo, 26),
            usb3_drd: flag(eudo, 25),
            cable_speed: match field(eudo, 21, 3) {
                speed @ 0..=4 => UsbSpeed::from_code(speed as u8),
                _ => UsbSpeed::Gen4,
            },
            cable_type: match field(eudo, 19, 2) {
                0b00 => CableType::Passive,
                0b01 => CableType::ActiveRetimer,
                0b10 => CableType::ActiveRedriver,
                _ => CableType::OpticallyIsolated,
            },
            cable_current: match field(eudo, 17, 2) {
                0b10 => Some(DEFAULT_CURRENT),
                0b11 => Some(MAX_CURRENT),
                _ => None,
            },
            pcie: flag(eudo, 16),
            dp: flag(eudo, 15),
            tbt: flag(eudo, 14),
            host_present: flag(eudo, 13),
        }
    }

    /// The EUDO, with the fields at their Table 6.27 positions.
    pub const fn bits(self) -> u32 {
        let cable_current = match self.cable_current {
            None => 0b00,
            Some(current) if current.0 >= MAX_CURRENT.0 => 0b11,
            Some(_) => 0b10,
        };
        put(self.mode as u32, 28, 3)
            | put(self.usb4_drd as u32, 26, 1)
            | put(self.usb3_drd as u32, 25, 1)
            | put(self.cable_speed.code() as u32, 21, 3)
            | put(self.cable_type as u32, 19, 2)
            | put(cable_current, 17, 2)
            | put(self.pcie as u32, 16, 1)
            | put(self.dp as u32, 15, 1)
            | put(self.tbt as u32, 14, 1)
            | put(self.host_present as u32, 13, 1)
    }

    /// An Enter_USB message (6.4.7) with this EUDO.
    ///
    /// Returns `None` if the fields do not read back as they are (a cable
    /// current other than 3 A or 5 A, a cable speed of `UsbSpeed::Other`), or
    /// for a revision before PD 3.0.
    pub fn message(self, sender: Sender, revision: SpecRevision) -> Option<Message> {
        if EnterUsb::from_bits(self.bits()) != self {
            return None;
        }
        Message::data(DataType::EnterUsb, sender, revision, &[self.bits()])
    }
}

/// The USB Mode of an Enter_USB data object (Table 6.27, bits 30..28). The
/// discriminants are the codes; the invalid ones read as USB4.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum UsbMode {
    /// USB 2.0.
    Usb2 = 0b000,
    /// USB 3.2.
    Usb3_2 = 0b001,
    /// USB4.
    Usb4 = 0b010,
}

/// Cable Type of the Enter_USB data object (Table 6.27 bits 20..19). The
/// discriminants are the codes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum CableType {
    /// Passive.
    Passive = 0b00,
    /// Active Re-timer.
    ActiveRetimer = 0b01,
    /// Active Re-driver.
    ActiveRedriver = 0b10,
    /// Optically Isolated.
    OpticallyIsolated = 0b11,
}

/// The EPR Mode Data Object (EPRMDO, Table 6.28). Data is the EPR Sink
/// Operational PDP (W) of Enter, the failure of Enter Failed, reserved for the
/// others.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct EprMode {
    /// Action (bits 31..24).
    pub action: EprModeAction,
    /// Data (bits 23..16), raw. [`EprMode::failure`] names it for Enter
    /// Failed.
    pub data: u8,
}

impl EprMode {
    /// The action and data in an EPRMDO. Bits 15..0 are reserved and ignored.
    pub const fn from_bits(eprmdo: u32) -> Self {
        EprMode {
            action: EprModeAction::from_code(field(eprmdo, 24, 8) as u8),
            data: field(eprmdo, 16, 8) as u8,
        }
    }

    /// The EPRMDO: the Action in bits 31..24, the Data in bits 23..16, the
    /// rest 0.
    pub const fn bits(self) -> u32 {
        put(self.action.code() as u32, 24, 8) | put(self.data as u32, 16, 8)
    }

    /// The EPRMDO of the Enter action, with the sink's EPR Sink Operational PDP
    /// in W (7.30.1 step 1).
    pub const fn enter(operational_pdp: u8) -> Self {
        EprMode {
            action: EprModeAction::Enter,
            data: operational_pdp,
        }
    }

    /// The EPRMDO of the Enter Failed action, with the reason (Table 6.28).
    /// `Other` sends its byte.
    pub const fn enter_failed(failure: EprEnterFailure) -> Self {
        EprMode {
            action: EprModeAction::EnterFailed,
            data: failure.code(),
        }
    }

    /// The EPRMDO of an action without data: Enter Acknowledged, Enter
    /// Succeeded, Exit.
    pub const fn action(action: EprModeAction) -> Self {
        EprMode { action, data: 0 }
    }

    /// The EPR_Mode message (6.4.9) with this EPRMDO.
    ///
    /// Returns `None` unless the message is valid ([`Message::is_valid`]):
    /// for an `Other` action, a failure without a name, Data other than 0
    /// for an action without data, or a revision before PD 3.0.
    pub fn message(self, sender: Sender, revision: SpecRevision) -> Option<Message> {
        self.message_unchecked(sender, revision).checked()
    }

    /// The message of `message`, without the check.
    pub(crate) fn message_unchecked(self, sender: Sender, revision: SpecRevision) -> Message {
        Message::data_unchecked(DataType::EprMode, sender, revision, &[self.bits()])
    }

    /// The failure `data` names. Returns `None` unless the action is Enter
    /// Failed.
    pub const fn failure(self) -> Option<EprEnterFailure> {
        if !matches!(self.action, EprModeAction::EnterFailed) {
            return None;
        }
        Some(EprEnterFailure::from_code(self.data))
    }
}

/// The Action of an EPR Mode Data Object (Table 6.28, bits 31..24); the others
/// are Invalid and the message is ignored.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum EprModeAction {
    /// The sink asks to enter EPR Mode; Data is its EPR Sink Operational PDP
    /// (0x01, sent by the Sink only).
    Enter,
    /// The source acknowledges the Enter action (0x02, sent by the Source
    /// only).
    EnterAcknowledged,
    /// The source reports that entering EPR Mode succeeded (0x03, sent by the
    /// Source only).
    EnterSucceeded,
    /// The source reports that entering EPR Mode failed; Data says why (0x04,
    /// sent by the Source only).
    EnterFailed,
    /// Either port leaves EPR Mode (0x05, sent by the Source or the Sink).
    Exit,
    /// An Action code without a name here, kept as it came (all 8 bits).
    Other(u8),
}

impl EprModeAction {
    /// The variant for an Action byte (bits 31..24 of the EPRMDO); all 8
    /// bits are compared.
    pub const fn from_code(code: u8) -> Self {
        match code {
            0x01 => EprModeAction::Enter,
            0x02 => EprModeAction::EnterAcknowledged,
            0x03 => EprModeAction::EnterSucceeded,
            0x04 => EprModeAction::EnterFailed,
            0x05 => EprModeAction::Exit,
            other => EprModeAction::Other(other),
        }
    }

    /// The Action byte of this variant.
    pub const fn code(self) -> u8 {
        match self {
            EprModeAction::Enter => 0x01,
            EprModeAction::EnterAcknowledged => 0x02,
            EprModeAction::EnterSucceeded => 0x03,
            EprModeAction::EnterFailed => 0x04,
            EprModeAction::Exit => 0x05,
            EprModeAction::Other(code) => code,
        }
    }
}

/// The Data byte of an Enter Failed action (Table 6.28): why the source could
/// not enter EPR Mode.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum EprEnterFailure {
    /// Unknown cause of failure (0x00).
    Unknown,
    /// Cable not EPR Capable (0x01).
    CableNotEprCapable,
    /// Source failed to become VCONN Source (0x02).
    NotVconnSource,
    /// EPR Capable bit not set in RDO (0x03).
    RdoNotEprCapable,
    /// Source unable to enter EPR Mode (0x04). The Sink may retry entering EPR
    /// Mode after this response.
    SourceUnable,
    /// EPR Capable bit not set in PDO (0x05).
    PdoNotEprCapable,
    /// A Data byte without a name here (Invalid, Table 6.28), kept as it
    /// came.
    Other(u8),
}

impl EprEnterFailure {
    /// The failure for a Data byte; all 8 bits are compared.
    pub const fn from_code(code: u8) -> Self {
        match code {
            0x00 => EprEnterFailure::Unknown,
            0x01 => EprEnterFailure::CableNotEprCapable,
            0x02 => EprEnterFailure::NotVconnSource,
            0x03 => EprEnterFailure::RdoNotEprCapable,
            0x04 => EprEnterFailure::SourceUnable,
            0x05 => EprEnterFailure::PdoNotEprCapable,
            other => EprEnterFailure::Other(other),
        }
    }

    /// The Data byte of this failure.
    pub const fn code(self) -> u8 {
        match self {
            EprEnterFailure::Unknown => 0x00,
            EprEnterFailure::CableNotEprCapable => 0x01,
            EprEnterFailure::NotVconnSource => 0x02,
            EprEnterFailure::RdoNotEprCapable => 0x03,
            EprEnterFailure::SourceUnable => 0x04,
            EprEnterFailure::PdoNotEprCapable => 0x05,
            EprEnterFailure::Other(code) => code,
        }
    }
}

/// Source_Info of a port whose power does not depend on other ports
/// (guaranteed, Port Type 1), or of a Dynamic Power Source, which Table 6.30
/// makes a managed port (Port Type 0).
///
/// [`SourceInfo::objects`] makes SIDO1 and SIDO2 from it; the Port Type of
/// both is the opposite of `dps`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SourceInfo {
    /// Port Maximum PDP (SIDO1 bits 23..16, SIDO2 bits 17..9).
    pub maximum_pdp: Milliwatts,
    /// Port Present PDP (SIDO1 bits 15..8).
    pub present_pdp: Milliwatts,
    /// Port Reported PDP (SIDO1 bits 7..0).
    pub reported_pdp: Milliwatts,
    /// Port Guaranteed PDP (SIDO2 bits 8..0).
    pub guaranteed_pdp: Milliwatts,
    /// DPS Port (SIDO2 bit 30): the port is a Dynamic Power Source.
    pub dps: bool,
}

impl SourceInfo {
    /// The port a Source_Info message describes, from its SIDO1 and SIDO2
    /// (`Message::source_info`, Tables 6.29, 6.30): the Present and Reported
    /// PDP from SIDO1, the Maximum and Guaranteed PDP (in 0.5 W steps) and DPS
    /// from SIDO2.
    pub const fn from_sidos(sido1: Sido1, sido2: Sido2) -> Self {
        SourceInfo {
            maximum_pdp: sido2.maximum_pdp,
            present_pdp: sido1.present_pdp,
            reported_pdp: sido1.reported_pdp,
            guaranteed_pdp: sido2.guaranteed_pdp,
            dps: sido2.dps,
        }
    }

    /// SIDO1 and SIDO2, in the order of the Source_Info message: the PDPs in
    /// 1 W steps in SIDO1, the maximum and guaranteed PDP in 0.5 W steps in
    /// SIDO2.
    pub const fn objects(self) -> [u32; 2] {
        [self.sido1().bits(), self.sido2().bits()]
    }

    /// The SIDO1 of this port.
    const fn sido1(self) -> Sido1 {
        Sido1 {
            guaranteed: !self.dps,
            maximum_pdp: self.maximum_pdp,
            present_pdp: self.present_pdp,
            reported_pdp: self.reported_pdp,
        }
    }

    /// The SIDO2 of this port.
    const fn sido2(self) -> Sido2 {
        Sido2 {
            guaranteed: !self.dps,
            dps: self.dps,
            maximum_pdp: self.maximum_pdp,
            guaranteed_pdp: self.guaranteed_pdp,
        }
    }

    /// A Source_Info message made of [`SourceInfo::objects`].
    ///
    /// Returns `None` if a PDP is not a whole number of the steps of its
    /// fields (1 W in SIDO1, 0.5 W in SIDO2) or too big for them, or unless
    /// the message is valid ([`Message::is_valid`]).
    pub fn message(self, sender: Sender, revision: SpecRevision) -> Option<Message> {
        let (sido1, sido2) = (self.sido1(), self.sido2());
        if Sido1::from_bits(sido1.bits()) != sido1 || Sido2::from_bits(sido2.bits()) != sido2 {
            return None;
        }
        self.message_unchecked(sender, revision).checked()
    }

    /// The message of `message`, without the check.
    pub(crate) fn message_unchecked(self, sender: Sender, revision: SpecRevision) -> Message {
        Message::data_unchecked(DataType::SourceInfo, sender, revision, &self.objects())
    }
}

/// Source_Info Data Object 1 (SIDO1, Table 6.29), as it is on the wire. In
/// SIDO1 and SIDO2 (Table 6.30) Port Type 1 is a guaranteed port, 0 a managed
/// one.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Sido1 {
    /// Port Type (bit 31): `true` is a Guaranteed Capability Port, `false` a
    /// Managed Capability Port.
    pub guaranteed: bool,
    /// Port Maximum PDP (bits 23..16), in mW. The field is in 1 W units.
    pub maximum_pdp: Milliwatts,
    /// Port Present PDP (bits 15..8), in mW. The field is in 1 W units.
    pub present_pdp: Milliwatts,
    /// Port Reported PDP (bits 7..0), in mW. The field is in 1 W units.
    pub reported_pdp: Milliwatts,
}

impl Sido1 {
    /// The SIDO1 in `bits`. Bits 30..24 are reserved and ignored.
    pub const fn from_bits(bits: u32) -> Self {
        Sido1 {
            guaranteed: flag(bits, 31),
            maximum_pdp: Milliwatts(field(bits, 16, 8) * MW_PER_W),
            present_pdp: Milliwatts(field(bits, 8, 8) * MW_PER_W),
            reported_pdp: Milliwatts(field(bits, 0, 8) * MW_PER_W),
        }
    }

    /// The SIDO1, with the fields at their Table 6.29 positions. Each PDP is
    /// divided by 1 W (rounded down); one too big for its 8 bits is written as
    /// their largest value.
    pub const fn bits(self) -> u32 {
        put(self.guaranteed as u32, 31, 1)
            | put_capped(self.maximum_pdp.0 / MW_PER_W, 16, 8)
            | put_capped(self.present_pdp.0 / MW_PER_W, 8, 8)
            | put_capped(self.reported_pdp.0 / MW_PER_W, 0, 8)
    }
}

/// Source_Info Data Object 2 (SIDO2, Table 6.30), as it is on the wire, with
/// the PDPs in mW.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Sido2 {
    /// Port Type (bit 31): `true` is a Guaranteed Capability Port, `false` a
    /// Managed Capability Port.
    pub guaranteed: bool,
    /// DPS Port (bit 30): `true` when the Source behaves as a Dynamic Power
    /// Source. Port Type is then 0 in both SIDO1 and SIDO2.
    pub dps: bool,
    /// Port Maximum PDP (bits 17..9), in mW. The field is in 0.5 W units.
    pub maximum_pdp: Milliwatts,
    /// Port Guaranteed PDP (bits 8..0), in mW: the minimum power the port can
    /// always provide. The field is in 0.5 W units.
    pub guaranteed_pdp: Milliwatts,
}

impl Sido2 {
    /// The SIDO2 in `bits`. Bits 29..18 are reserved and ignored. The
    /// PDPs are converted to milliwatts (0.5 W is 500 mW).
    pub const fn from_bits(bits: u32) -> Self {
        Sido2 {
            guaranteed: flag(bits, 31),
            dps: flag(bits, 30),
            maximum_pdp: Milliwatts(field(bits, 9, 9) * 500),
            guaranteed_pdp: Milliwatts(field(bits, 0, 9) * 500),
        }
    }

    /// The SIDO2. Each PDP is divided by 500 mW (rounded down); one too big for
    /// its 9 bits is written as their largest value.
    pub const fn bits(self) -> u32 {
        put(self.guaranteed as u32, 31, 1)
            | put(self.dps as u32, 30, 1)
            | put_capped(self.maximum_pdp.0 / 500, 9, 9)
            | put_capped(self.guaranteed_pdp.0 / 500, 0, 9)
    }
}

/// The Revision Message Data Object (RMDO, Table 6.31). Each field is the
/// 4 bits of the table, raw.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Revision {
    /// Revision Major (bits 31..28).
    pub revision_major: u8,
    /// Revision Minor (bits 27..24).
    pub revision_minor: u8,
    /// Version Major (bits 23..20).
    pub version_major: u8,
    /// Version Minor (bits 19..16).
    pub version_minor: u8,
}

impl Revision {
    /// What this lib implements: USB PD 3.2, version 1.2.
    pub const IMPLEMENTED: Revision = Revision {
        revision_major: 3,
        revision_minor: 2,
        version_major: 1,
        version_minor: 2,
    };

    /// The revision in an RMDO. Bits 15..0 are reserved and ignored.
    pub const fn from_bits(rmdo: u32) -> Self {
        Revision {
            revision_major: field(rmdo, 28, 4) as u8,
            revision_minor: field(rmdo, 24, 4) as u8,
            version_major: field(rmdo, 20, 4) as u8,
            version_minor: field(rmdo, 16, 4) as u8,
        }
    }

    /// The RMDO; each field keeps its low 4 bits. Revision 3.2, Version 1.2
    /// is 0x32120000.
    pub const fn bits(self) -> u32 {
        put(self.revision_major as u32, 28, 4)
            | put(self.revision_minor as u32, 24, 4)
            | put(self.version_major as u32, 20, 4)
            | put(self.version_minor as u32, 16, 4)
    }

    /// A Revision message with this RMDO as its only data object.
    ///
    /// Returns `None` if a field does not fit its 4 bits, or unless the
    /// message is valid ([`Message::is_valid`]): a revision before PD 3.0
    /// has no Revision message.
    pub fn message(self, sender: Sender, revision: SpecRevision) -> Option<Message> {
        if Revision::from_bits(self.bits()) != self {
            return None;
        }
        self.message_unchecked(sender, revision).checked()
    }

    /// The message of `message`, without the check.
    pub(crate) fn message_unchecked(self, sender: Sender, revision: SpecRevision) -> Message {
        Message::data_unchecked(DataType::Revision, sender, revision, &[self.bits()])
    }
}

impl Message {
    /// The RDO of an EPR_Request (Figure 6.3), read against the copy of the PDO
    /// it requests, and that copy. Returns `None` for another message, for
    /// fewer than two data objects, or if the PDO copy is not a PDO type this
    /// lib reads (`SourcePdo::Other`). The RDO is not checked against the PDO.
    pub fn epr_request(&self) -> Option<(Request, SourcePdo)> {
        if self.message_type() != MessageType::Data(DataType::EprRequest) {
            return None;
        }
        let pdo = SourcePdo::from_bits(self.object(1)?);
        Some((Request::parse_for(self.object(0)?, &pdo)?, pdo))
    }

    /// An EPR_Request message (Figure 6.3): `request`, then the copy of the PDO
    /// it requests, as the source advertised it in EPR_Source_Capabilities.
    ///
    /// Returns `None` if a value of `pdo` does not fit its field as it is
    /// (`SourcePdo::bits` would cap or round it), or unless the message is
    /// valid ([`Message::is_valid`]): an Object Position from 1 to 11 and the
    /// reserved bits of the RDO for that kind of PDO at 0.
    pub fn epr_request_message(
        request: &Request,
        pdo: SourcePdo,
        sender: Sender,
        revision: SpecRevision,
    ) -> Option<Message> {
        if SourcePdo::from_bits(pdo.bits()) != pdo {
            return None;
        }
        Message::epr_request_message_unchecked(request, pdo, sender, revision).checked()
    }

    /// The message of `epr_request_message`, without the check.
    pub(crate) fn epr_request_message_unchecked(
        request: &Request,
        pdo: SourcePdo,
        sender: Sender,
        revision: SpecRevision,
    ) -> Message {
        Message::data_unchecked(
            DataType::EprRequest,
            sender,
            revision,
            &[request.bits(), pdo.bits()],
        )
    }

    /// The EPRMDO of an EPR_Mode message (6.4.9). Returns `None` for another
    /// message or one without a data object.
    pub fn epr_mode(&self) -> Option<EprMode> {
        if self.message_type() != MessageType::Data(DataType::EprMode) {
            return None;
        }
        Some(EprMode::from_bits(self.object(0)?))
    }

    /// The SIDO1 and SIDO2 of a Source_Info message (6.4.10). Returns `None`
    /// for another message or if it has fewer than two data objects.
    pub fn source_info(&self) -> Option<(Sido1, Sido2)> {
        if self.message_type() != MessageType::Data(DataType::SourceInfo) {
            return None;
        }
        Some((
            Sido1::from_bits(self.object(0)?),
            Sido2::from_bits(self.object(1)?),
        ))
    }

    /// The answer to a message the port does not support. PD 2.0 has no
    /// Not_Supported and answers with Reject.
    ///
    /// The answer is a Reject control message for `revision` V1 and V2, a
    /// Not_Supported control message (6.3.16) for V3. Returns `None` for the
    /// Reserved revision.
    pub fn not_supported(sender: Sender, revision: SpecRevision) -> Option<Message> {
        Message::not_supported_unchecked(sender, revision).checked()
    }

    /// The message of `not_supported`, without the check: Not_Supported for
    /// the Reserved revision too.
    pub(crate) const fn not_supported_unchecked(sender: Sender, revision: SpecRevision) -> Message {
        let kind = match revision {
            SpecRevision::V1 | SpecRevision::V2 => ControlType::Reject,
            SpecRevision::V3 | SpecRevision::Reserved => ControlType::NotSupported,
        };
        Message::control_unchecked(kind, sender, revision)
    }
}
