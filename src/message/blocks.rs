//! Data blocks of the extended messages (6.5), in the order of their sections:
//! SCEDB (Table 6.50), SDB (Table 6.51), the cable plug's Status (Table 6.52),
//! GBCDB and GBSDB (Tables 6.53, 6.54), BCDB (Table 6.55), Manufacturer_Info
//! (Tables 6.56, 6.57), PPSSDB (Table 6.58), CIDB (Table 6.59), CCDB (Table
//! 6.60), SKEDB (Table 6.61), ECDB (Tables 6.62, 6.63), the EPR capabilities
//! (6.5.18, 6.5.19) and the VDEM header (Table 6.64). Parsers read a block that
//! is shorter than the table as zeros past its end.
//!
//! Always available, no feature needed.

use heapless::Vec;

use super::header::{ExtendedType, MessageType, Sender, SpecRevision};
use super::objects::CountryCode;
use super::pdo::{SinkPdo, SourcePdo};
use super::{MAX_OBJECTS, Message, OBJECT_BYTES};
use crate::spec::NO_VID;
use crate::units::{Milliamps, Millivolts};

/// The most characters of the Manufacturer String (Table 6.57); a null follows
/// them on the wire.
pub const MAX_MANUFACTURER_STRING: usize = 21;
/// The Manufacturer String of a port that has none to give, or that does not
/// know the target asked for (Table 6.57).
pub const NOT_SUPPORTED: &[u8] = b"Not Supported";
/// The most bytes of Country Specific Data (Table 6.59), which has 1 to 22.
pub const MAX_COUNTRY_DATA: usize = 22;
/// The most country codes of Country_Codes (Table 6.60), which has 1 to 12.
pub const MAX_COUNTRY_CODES: usize = 12;
/// The most SPR PDOs in EPR capabilities: object positions 1 to 7.
pub const MAX_SPR_PDOS: usize = MAX_OBJECTS;
/// The most PDOs of EPR_Source_Capabilities and EPR_Sink_Capabilities (6.5.18,
/// 6.5.19): the SPR ones first, zero filled up to position 7, the EPR ones from
/// position 8. A zero object is an unused position (`None` in the PDO lists),
/// so the index is the Object Position minus one.
pub const MAX_EPR_PDOS: usize = 11;
/// The data block of EPR_Source_Capabilities or EPR_Sink_Capabilities: up to
/// `MAX_EPR_PDOS` data objects (6.5.18, 6.5.19).
pub type EprCapabilitiesBytes = Vec<u8, { OBJECT_BYTES * MAX_EPR_PDOS }>;
/// Operating Mode Flag of PPS_Status, bit 3 of Real Time Flags (Table 6.58):
/// set in Current Limit mode.
const PPS_CURRENT_LIMIT: u8 = 1 << 3;
/// The command bits of a Vendor_Defined_Extended Command Space, 14..0; bit 15
/// is reserved (Table 6.64).
const VDEM_COMMAND: u16 = 0x7FFF;

/// Source Capabilities Extended Data Block, 25 bytes (6.5.2, Table 6.50).
///
/// Bit fields are kept as the raw byte or word of the table.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SourceCapabilitiesExtended {
    /// Vendor ID, bytes 1..0 (6.1.5).
    pub vid: u16,
    /// Product ID, bytes 3..2.
    pub pid: u16,
    /// XID assigned by the USB-IF, bytes 7..4. Shall match the XID field of
    /// the CertStat VDO.
    pub xid: u32,
    /// Firmware version, byte 8.
    pub fw_version: u8,
    /// Hardware version, byte 9.
    pub hw_version: u8,
    /// Raw byte 10. Bits 1..0: load step, 0b00 is 150 mA/us, 0b01 is 500 mA/us.
    /// Bit 2: 0b0 is 25% IoC, 0b1 is 90% IoC. Bits 7..3 are reserved.
    pub voltage_regulation: u8,
    /// Byte 11: 0 is not supported, else the milliseconds the output stays
    /// within regulated limits after the AC input is removed.
    pub holdup_time: u8,
    /// Raw byte 12. Bit 0: LPS compliance, bit 1: PS1 compliance, bit 2: PS2
    /// compliance. Bits 7..3 are reserved.
    pub compliance: u8,
    /// Raw byte 13. Bit 0: low touch current EPS, bit 1: ground pin
    /// supported, bit 2: ground pin intended for protective earth. Bits 7..3
    /// are reserved.
    pub touch_current: u8,
    /// Peak Current 1, 2 and 3 as raw words (bytes 15..14, 17..16, 19..18).
    /// Bits 4..0: percent overload in 10% steps (26..31 is invalid, treat as
    /// 25). Bits 10..5: overload period in 20 ms steps. Bits 14..11: duty
    /// cycle in 5% steps. Bit 15: VBUS droop, 0b1 means VBUS may droop an
    /// additional 5% during overload.
    pub peak_current: [u16; 3],
    /// Byte 20: the IEC standard of the touch temperature. 0 is IEC 60950-1
    /// (default), 1 is IEC 62368-1 TS1, 2 is IEC 62368-1 TS2. Other values
    /// are invalid, the receiver assumes the default.
    pub touch_temp: u8,
    /// Raw byte 21. Bit 0: external supply present. Bit 1: external supply
    /// is unconstrained (reserved when bit 0 is 0). Bit 2: internal battery
    /// present. Bits 7..3 are reserved.
    pub source_inputs: u8,
    /// Number of Batteries/Battery Slots, raw byte 22. Bits 3..0: count of
    /// fixed batteries. Bits 7..4: count of hot swappable battery slots.
    /// Each count is 0..4, 5..15 is invalid and the receiver assumes 0.
    pub batteries: u8,
    /// SPR Source PDP Rating, byte 23, in W. 0..100, 101..255 is invalid and
    /// the receiver ignores it.
    pub spr_pdp: u8,
    /// EPR Source PDP Rating, byte 24, in W. 0..240, 241..255 is invalid and
    /// the receiver ignores it. An SPR Source sets it to 0.
    pub epr_pdp: u8,
}

impl SourceCapabilitiesExtended {
    /// Length of the data block in bytes (Table 6.50).
    pub const LEN: usize = 25;

    /// The data block as on the wire, bytes 0 to 24 of Table 6.50.
    pub fn bytes(&self) -> [u8; Self::LEN] {
        let mut out = [0; Self::LEN];
        out[0..2].copy_from_slice(&self.vid.to_le_bytes());
        out[2..4].copy_from_slice(&self.pid.to_le_bytes());
        out[4..8].copy_from_slice(&self.xid.to_le_bytes());
        out[8] = self.fw_version;
        out[9] = self.hw_version;
        out[10] = self.voltage_regulation;
        out[11] = self.holdup_time;
        out[12] = self.compliance;
        out[13] = self.touch_current;
        for (i, peak) in self.peak_current.iter().enumerate() {
            out[14 + 2 * i..16 + 2 * i].copy_from_slice(&peak.to_le_bytes());
        }
        out[20] = self.touch_temp;
        out[21] = self.source_inputs;
        out[22] = self.batteries;
        out[23] = self.spr_pdp;
        out[24] = self.epr_pdp;
        out
    }

    /// Reads the data block. Bytes past the end of `data` read as 0, bytes
    /// past `LEN` are ignored.
    pub fn parse(data: &[u8]) -> Self {
        SourceCapabilitiesExtended {
            vid: u16_at(data, 0),
            pid: u16_at(data, 2),
            xid: u32_at(data, 4),
            fw_version: byte(data, 8),
            hw_version: byte(data, 9),
            voltage_regulation: byte(data, 10),
            holdup_time: byte(data, 11),
            compliance: byte(data, 12),
            touch_current: byte(data, 13),
            peak_current: core::array::from_fn(|i| u16_at(data, 14 + 2 * i)),
            touch_temp: byte(data, 20),
            source_inputs: byte(data, 21),
            batteries: byte(data, 22),
            spr_pdp: byte(data, 23),
            epr_pdp: byte(data, 24),
        }
    }
}

/// SOP Status Data Block, 7 bytes since PD 3.1.
///
/// Status Message sent to SOP (6.5.3, Table 6.51). The fields are the raw
/// bytes of the table.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Status {
    /// Internal Temp, byte 0: 0 is not supported, 1 is below 2 C, else degrees
    /// C.
    pub internal_temp: u8,
    /// Present Input, raw byte 1. Bits 2..1: 0b00 internally powered, 0b01 DC
    /// external power present, 0b11 AC external power present (0b10 is
    /// invalid). Bit 3: internal power provided by a battery. Bit 4:
    /// internal power provided by a non-battery source. Bit 0 and bits 7..5
    /// are reserved.
    pub present_input: u8,
    /// Present Battery Input, raw byte 2, used when bit 3 of `present_input`
    /// is set. Bits 3..0: fixed batteries 0..3 provide power. Bits 7..4: hot
    /// swappable batteries 0..3 provide power.
    pub present_battery_input: u8,
    /// Event Flag, raw byte 3, masks in [`status`]. Bit 1: OCP, bit 2: OTP
    /// (then bits 2..1 of `temperature_status` are 0b11), bit 3: OVP. Bit 4
    /// (PPS mode only): 0b0 Constant Voltage mode, 0b1 Current Limit mode.
    /// Bit 0 and bits 7..5 are reserved.
    pub event_flags: u8,
    /// Temperature Status, raw byte 4. Bits 2..1 are the [`Temperature`]
    /// flag, read them with [`Temperature::from_flag`]. Bit 0 and bits 7..3
    /// are reserved.
    pub temperature_status: u8,
    /// Power Status, raw byte 5, masks in [`status`]. Bit 1: source power
    /// limited by the cable's supported current. Bit 2: by insufficient
    /// power available while sourcing other ports. Bit 3: by insufficient
    /// external power. Bit 4: by Event Flags in place. Bit 5: by
    /// temperature. Bit 0 and bits 7..6 are reserved. A Sink sets it to 0.
    pub power_status: u8,
    /// Power State Change, raw byte 6. Bits 2..0: the new power state (0 not
    /// supported, 1 S0, 2 Modern Standby, 3 S3, 4 S4, 5 S5, 6 G3, 7 is
    /// invalid and means 0). Bits 5..3: the indicator the host wants for
    /// that state (0 off LED, 1 on LED, 2 blinking LED, 3 breathing LED,
    /// 4..7 invalid). Bits 7..6 are not defined in the table.
    pub power_state_change: u8,
}

impl Status {
    /// Length of the data block in bytes (Table 6.51).
    pub const LEN: usize = 7;

    /// The data block as on the wire, bytes 0 to 6 of Table 6.51.
    pub const fn bytes(&self) -> [u8; Self::LEN] {
        [
            self.internal_temp,
            self.present_input,
            self.present_battery_input,
            self.event_flags,
            self.temperature_status,
            self.power_status,
            self.power_state_change,
        ]
    }

    /// Reads the data block. Bytes past the end of `data` read as 0, bytes
    /// past `LEN` are ignored.
    pub fn parse(data: &[u8]) -> Self {
        Status {
            internal_temp: byte(data, 0),
            present_input: byte(data, 1),
            present_battery_input: byte(data, 2),
            event_flags: byte(data, 3),
            temperature_status: byte(data, 4),
            power_status: byte(data, 5),
            power_state_change: byte(data, 6),
        }
    }

    /// Internal Temp in degrees C, `None` when it is not supported or below
    /// 2 C (Table 6.51).
    pub const fn temperature(&self) -> Option<u8> {
        temperature(self.internal_temp)
    }
}

/// Bit masks for the fields of [`Status`] (Table 6.51).
pub mod status {
    /// `internal_temp` of a device without a temperature sensor.
    pub const TEMP_NOT_SUPPORTED: u8 = 0;
    /// `internal_temp` below 2 C; from 2 on the value is the temperature.
    pub const TEMP_BELOW_2C: u8 = 1;

    /// Bit 1 of `event_flags`: Overcurrent Event (OCP).
    pub const EVENT_OCP: u8 = 1 << 1;
    /// Bit 2 of `event_flags`: Overtemperature Event (OTP).
    pub const EVENT_OTP: u8 = 1 << 2;
    /// Bit 3 of `event_flags`: Overvoltage Event (OVP).
    pub const EVENT_OVP: u8 = 1 << 3;
    /// Bit 4 of `event_flags`: Current Limit mode (0b1) instead of Constant
    /// Voltage mode (0b0). Only meaningful in PPS mode.
    pub const EVENT_CURRENT_LIMIT: u8 = 1 << 4;

    /// Bit 1 of `power_status`: source power limited due to the cable's
    /// supported current.
    pub const POWER_LIMITED_BY_CABLE: u8 = 1 << 1;
    /// Bit 2 of `power_status`: source power limited due to insufficient
    /// power available while sourcing other ports.
    pub const POWER_LIMITED_BY_OTHER_PORTS: u8 = 1 << 2;
    /// Bit 3 of `power_status`: source power limited due to insufficient
    /// external power.
    pub const POWER_LIMITED_BY_EXTERNAL_POWER: u8 = 1 << 3;
    /// Bit 4 of `power_status`: source power limited due to Event Flags in
    /// place.
    pub const POWER_LIMITED_BY_EVENT_FLAGS: u8 = 1 << 4;
    /// Bit 5 of `power_status`: source power limited due to temperature.
    pub const POWER_LIMITED_BY_TEMPERATURE: u8 = 1 << 5;
}

/// Temperature flag of Status (bits 2..1 of Temperature Status) and of
/// PPS_Status (PTF, bits 2..1 of Real Time Flags). The discriminants are the
/// codes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Temperature {
    /// Not supported.
    NotSupported = 0b00,
    /// Normal.
    Normal = 0b01,
    /// Warning.
    Warning = 0b10,
    /// Over-temperature.
    Overheated = 0b11,
}

impl Temperature {
    /// The two bits of this variant placed at bits 2..1, all other bits 0.
    pub const fn flag(self) -> u8 {
        (self as u8) << 1
    }

    /// The variant for bits 2..1 of the flags byte `flags`.
    pub const fn from_flag(flags: u8) -> Self {
        match (flags >> 1) & 0b11 {
            0b00 => Temperature::NotSupported,
            0b01 => Temperature::Normal,
            0b10 => Temperature::Warning,
            _ => Temperature::Overheated,
        }
    }
}

/// Status of a cable plug, from SOP' or SOP'' (Table 6.52).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct CableStatus {
    /// Internal Temp, byte 0, as in the SDB: 0 is not supported, 1 is below 2
    /// C, else degrees C.
    pub internal_temp: u8,
    /// Bit 0 of Flags (byte 1): the plug is in Thermal Shutdown. Bits 7..1
    /// are reserved.
    pub thermal_shutdown: bool,
}

impl CableStatus {
    /// Length of the data block in bytes (Table 6.52).
    pub const LEN: usize = 2;

    /// The data block as on the wire, reserved bits 0.
    pub const fn bytes(&self) -> [u8; Self::LEN] {
        [self.internal_temp, self.thermal_shutdown as u8]
    }

    /// Reads the data block. Bytes past the end of `data` read as 0, bytes
    /// past `LEN` and reserved bits are ignored.
    pub fn parse(data: &[u8]) -> Self {
        CableStatus {
            internal_temp: byte(data, 0),
            thermal_shutdown: byte(data, 1) & 1 != 0,
        }
    }

    /// Internal Temp in degrees C, `None` when it is not supported or below
    /// 2 C (Tables 6.51, 6.52).
    pub const fn temperature(&self) -> Option<u8> {
        temperature(self.internal_temp)
    }
}

/// An Internal Temp byte in degrees C: `None` for not supported and for
/// below 2 C (Table 6.51).
const fn temperature(internal_temp: u8) -> Option<u8> {
    if internal_temp > status::TEMP_BELOW_2C {
        Some(internal_temp)
    } else {
        None
    }
}

/// Battery Cap Ref and Battery Status Ref (Tables 6.53, 6.54): 0..3 fixed
/// batteries, 4..7 hot swappable ones, the rest invalid.
///
/// The number is byte 0 of the data block, as on the wire.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BatteryRef(pub u8);

impl BatteryRef {
    /// `true` for a valid reference, 0..7.
    pub const fn is_valid(self) -> bool {
        self.0 < 8
    }

    /// `true` for a hot swappable battery, 4..7.
    pub const fn is_hot_swappable(self) -> bool {
        self.0 >= 4 && self.0 < 8
    }

    /// Reads byte 0 of `data`, 0 when `data` is empty.
    pub fn parse(data: &[u8]) -> Self {
        BatteryRef(byte(data, 0))
    }

    /// The data block as on the wire.
    pub const fn bytes(self) -> [u8; 1] {
        [self.0]
    }
}

/// Battery Capability Data Block, 9 bytes (6.5.6, Table 6.55).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BatteryCapabilities {
    /// Vendor ID of the battery manufacturer, bytes 1..0 (6.1.5).
    pub vid: u16,
    /// Product ID, bytes 3..2.
    pub pid: u16,
    /// Battery Design Capacity, bytes 5..4, in 0.1 Wh: 0 is no battery, 0xFFFF
    /// unknown.
    pub design_capacity: u16,
    /// Battery Last Full Charge Capacity, bytes 7..6. In 0.1 Wh: 0 no
    /// battery, 0xFFFF unknown.
    pub last_full_charge_capacity: u16,
    /// Battery Type, raw byte 8. Bit 0: invalid battery reference. Bits 7..1
    /// are reserved.
    pub battery_type: u8,
}

impl BatteryCapabilities {
    /// Length of the data block in bytes (Table 6.55).
    pub const LEN: usize = 9;

    /// The data block as on the wire.
    pub fn bytes(&self) -> [u8; Self::LEN] {
        let mut out = [0; Self::LEN];
        out[0..2].copy_from_slice(&self.vid.to_le_bytes());
        out[2..4].copy_from_slice(&self.pid.to_le_bytes());
        out[4..6].copy_from_slice(&self.design_capacity.to_le_bytes());
        out[6..8].copy_from_slice(&self.last_full_charge_capacity.to_le_bytes());
        out[8] = self.battery_type;
        out
    }

    /// Reads the data block. Bytes past the end of `data` read as 0, bytes
    /// past `LEN` are ignored.
    pub fn parse(data: &[u8]) -> Self {
        BatteryCapabilities {
            vid: u16_at(data, 0),
            pid: u16_at(data, 2),
            design_capacity: u16_at(data, 4),
            last_full_charge_capacity: u16_at(data, 6),
            battery_type: byte(data, 8),
        }
    }
}

/// Get_Manufacturer_Info Data Block (Table 6.56).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ManufacturerInfoTarget {
    /// Manufacturer Info Target, byte 0: 0 is the port or cable plug, 1 a
    /// battery. 2..255 is invalid.
    pub target: u8,
    /// Manufacturer Info Ref, byte 1: the battery number when `target` is 1
    /// (0..3 fixed, 4..7 hot swappable), reserved when `target` is 0.
    pub battery: u8,
}

impl ManufacturerInfoTarget {
    /// The data block as on the wire.
    pub const fn bytes(&self) -> [u8; 2] {
        [self.target, self.battery]
    }

    /// Reads the data block. Bytes past the end of `data` read as 0.
    pub fn parse(data: &[u8]) -> Self {
        ManufacturerInfoTarget {
            target: byte(data, 0),
            battery: byte(data, 1),
        }
    }
}

/// Manufacturer_Info data block (6.5.8, Table 6.57).
#[derive(Clone, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ManufacturerInfo {
    /// Vendor ID, bytes 1..0 (6.1.5).
    pub vid: u16,
    /// Product ID, bytes 3..2.
    pub pid: u16,
    /// Manufacturer String from byte 4 on, without the terminating null: 0
    /// to 21 characters.
    pub string: Vec<u8, MAX_MANUFACTURER_STRING>,
}

impl ManufacturerInfo {
    /// The bytes of the VID and the PID, before the string.
    pub const IDS_LEN: usize = 4;

    /// The answer to a target or reference the port does not know (Table
    /// 6.56), with the VID of a vendor that has none (6.1.5).
    pub fn not_supported() -> Self {
        ManufacturerInfo {
            vid: NO_VID,
            pid: 0,
            string: Vec::from_slice(NOT_SUPPORTED).unwrap_or_default(),
        }
    }

    /// The data block as on the wire: VID, PID, the string and its null.
    pub fn bytes(&self) -> Vec<u8, { ManufacturerInfo::IDS_LEN + MAX_MANUFACTURER_STRING + 1 }> {
        let mut out = Vec::new();
        for part in [
            &self.vid.to_le_bytes()[..],
            &self.pid.to_le_bytes(),
            &self.string,
            &[0],
        ] {
            // Fits by the sizes of the fields.
            let _ = out.extend_from_slice(part);
        }
        out
    }

    /// Reads the data block. The string ends at its null, or where the data
    /// ends, and is cut to `MAX_MANUFACTURER_STRING`.
    pub fn parse(data: &[u8]) -> Self {
        let text = data.get(4..).unwrap_or(&[]);
        let text = text.split(|&b| b == 0).next().unwrap_or(&[]);
        let text = &text[..text.len().min(MAX_MANUFACTURER_STRING)];
        ManufacturerInfo {
            vid: u16_at(data, 0),
            pid: u16_at(data, 2),
            string: Vec::from_slice(text).unwrap_or_default(),
        }
    }
}

/// PPS Status Data Block, 4 bytes (6.5.13, Table 6.58).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PpsStatus {
    /// Output Voltage, bytes 1..0, 20 mV units on the wire. It is `None` if the
    /// field is not supported (0xFFFF on the wire).
    pub output_voltage: Option<Millivolts>,
    /// Output Current, byte 2, 50 mA units on the wire. It is `None` if the
    /// field is not supported (0xFF on the wire).
    pub output_current: Option<Milliamps>,
    /// Present Temperature Flag, bits 2..1 of Real Time Flags (byte 3).
    pub temperature: Temperature,
    /// Operating Mode Flag, bit 3 of Real Time Flags (byte 3): the source is
    /// in Current Limit mode.
    pub current_limited: bool,
}

impl PpsStatus {
    /// Length of the data block in bytes (Table 6.58).
    pub const LEN: usize = 4;

    /// The data block as on the wire.
    ///
    /// A voltage is rounded down to 20 mV and a current to 50 mA. The
    /// largest values written are 0xFFFE and 0xFE: 0xFFFF and 0xFF stand for
    /// `None`. Reserved bits are 0.
    pub fn bytes(&self) -> [u8; Self::LEN] {
        let voltage = self
            .output_voltage
            .map_or(0xFFFF, |mv| (mv.0 / 20).min(0xFFFE) as u16);
        let current = self
            .output_current
            .map_or(0xFF, |ma| (ma.0 / 50).min(0xFE) as u8);
        let [low, high] = voltage.to_le_bytes();
        let flags = self.temperature.flag()
            | if self.current_limited {
                PPS_CURRENT_LIMIT
            } else {
                0
            };
        [low, high, current, flags]
    }

    /// Reads the data block. Bytes past the end of `data` read as 0, bytes
    /// past `LEN` are ignored. Reserved bits are ignored.
    pub fn parse(data: &[u8]) -> Self {
        let voltage = u16_at(data, 0);
        let current = byte(data, 2);
        let flags = byte(data, 3);
        PpsStatus {
            output_voltage: (voltage != 0xFFFF).then(|| Millivolts(u32::from(voltage) * 20)),
            output_current: (current != 0xFF).then(|| Milliamps(u32::from(current) * 50)),
            temperature: Temperature::from_flag(flags),
            current_limited: flags & PPS_CURRENT_LIMIT != 0,
        }
    }
}

/// Country_Info data block (6.5.14, Table 6.59).
#[derive(Clone, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct CountryInfo {
    /// Country Code, bytes 1..0: the first character in byte 0, the second
    /// in byte 1.
    pub code: CountryCode,
    /// Country Specific Data, from byte 4 on.
    pub data: Vec<u8, MAX_COUNTRY_DATA>,
}

impl CountryInfo {
    /// Reads the data block. The first character of the country code is in the
    /// low byte (Table 6.59). The reserved bytes 3..2 are ignored. Data past
    /// `MAX_COUNTRY_DATA` bytes is cut off.
    pub fn parse(data: &[u8]) -> Self {
        let rest = data.get(4..).unwrap_or(&[]);
        CountryInfo {
            code: CountryCode([byte(data, 0), byte(data, 1)]),
            data: Vec::from_slice(&rest[..rest.len().min(MAX_COUNTRY_DATA)]).unwrap_or_default(),
        }
    }

    /// The data block as on the wire: the code, two reserved bytes of 0, the
    /// data.
    pub fn bytes(&self) -> Vec<u8, { 4 + MAX_COUNTRY_DATA }> {
        let mut out = Vec::new();
        // Fits by the sizes of the fields.
        let _ = out.extend_from_slice(&[self.code.0[0], self.code.0[1], 0, 0]);
        let _ = out.extend_from_slice(&self.data);
        out
    }
}

/// Country_Codes data block (6.5.15, Table 6.60): the codes in the order of
/// the block, Country Code 1 first.
#[derive(Clone, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct CountryCodes(pub Vec<CountryCode, MAX_COUNTRY_CODES>);

impl CountryCodes {
    /// Reads the data block: as many codes as Length says and the data holds.
    ///
    /// Length (byte 0) counts at most `MAX_COUNTRY_CODES`. Byte 1 is
    /// reserved and ignored.
    pub fn parse(data: &[u8]) -> Self {
        let len = usize::from(byte(data, 0)).min(MAX_COUNTRY_CODES);
        let mut codes = Vec::new();
        for pair in data
            .get(2..)
            .unwrap_or(&[])
            .as_chunks::<2>()
            .0
            .iter()
            .take(len)
        {
            let _ = codes.push(CountryCode([pair[0], pair[1]]));
        }
        CountryCodes(codes)
    }

    /// The data block as on the wire: Length, a reserved byte of 0, the
    /// codes.
    pub fn bytes(&self) -> Vec<u8, { 2 + 2 * MAX_COUNTRY_CODES }> {
        let mut out = Vec::new();
        let _ = out.extend_from_slice(&[self.0.len() as u8, 0]);
        for code in &self.0 {
            let _ = out.extend_from_slice(&code.0);
        }
        out
    }
}

/// Sink Capabilities Extended Data Block, 24 bytes (6.5.16, Table 6.61).
///
/// Bit fields are kept as the raw byte or word of the table. The PDP fields
/// are in W.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SinkCapabilitiesExtended {
    /// Vendor ID, bytes 1..0 (6.1.5).
    pub vid: u16,
    /// Product ID, bytes 3..2.
    pub pid: u16,
    /// XID assigned by the USB-IF, bytes 7..4. Shall match the XID field of
    /// the CertStat VDO.
    pub xid: u32,
    /// Firmware version, byte 8.
    pub fw_version: u8,
    /// Hardware version, byte 9.
    pub hw_version: u8,
    /// SKEDB Version, byte 10: the version of this message format. 1 is
    /// version 1.0, every other value is invalid and the message is ignored.
    pub version: u8,
    /// Load Step, raw byte 11. Bits 1..0: 0b00 is 150 mA/us, 0b01 is 500
    /// mA/us, 0b10..0b11 is invalid and means the default. Bits 7..2 are
    /// reserved.
    pub load_step: u8,
    /// Sink Load Characteristics, bytes 13..12, raw word. Bits 4..0: percent
    /// overload in 10% steps (26..31 is invalid, treat as 25). Bits 10..5:
    /// overload period in 20 ms steps. Bits 14..11: duty cycle in 5% steps.
    /// Period and duty cycle should be ignored when bits 4..0 are 0. Bit 15:
    /// 0b1 means the sink tolerates an additional 5% VBUS droop during
    /// overload.
    pub load_characteristics: u16,
    /// Raw byte 14. Bit 0: LPS compliance, bit 1: PS1 compliance, bit 2: PS2
    /// compliance. Bits 7..3 are reserved.
    pub compliance: u8,
    /// Byte 15: the IEC standard of the touch temperature. 0 is no
    /// applicable standard, 1 is IEC 60950-1 (default), 2 is IEC 62368-1
    /// TS1, 3 is IEC 62368-1 TS2. 4..255 is invalid, the receiver assumes
    /// the default.
    pub touch_temp: u8,
    /// Battery Info, raw byte 16. Bits 3..0: count of fixed batteries. Bits
    /// 7..4: count of hot swappable battery slots. Each count is 0..4,
    /// 5..15 is invalid and the receiver assumes 0.
    pub battery_info: u8,
    /// Sink Modes, raw byte 17. Bit 0: PPS charging supported. Bit 1: VBUS
    /// powered. Bit 2: AC supply powered. Bit 3: battery powered. Bit 4:
    /// battery essentially unlimited. Bit 5: AVS supported. Bits 7..6 are
    /// not defined in the table.
    pub sink_modes: u8,
    /// SPR Sink Minimum PDP, byte 18, in W.
    pub spr_minimum_pdp: u8,
    /// SPR Sink Operational PDP, byte 19. 0..100, 101..255 is invalid and
    /// the receiver ignores it.
    pub spr_operational_pdp: u8,
    /// SPR Sink Maximum PDP, byte 20. 0..100, 101..255 is invalid and the
    /// receiver ignores it.
    pub spr_maximum_pdp: u8,
    /// EPR Sink Minimum PDP, byte 21. 0..240, 241..255 is invalid and the
    /// receiver ignores it.
    pub epr_minimum_pdp: u8,
    /// EPR Sink Operational PDP, byte 22. 0..240, 241..255 is invalid and
    /// the receiver ignores it.
    pub epr_operational_pdp: u8,
    /// EPR Sink Maximum PDP, byte 23. 0..240, 241..255 is invalid and the
    /// receiver ignores it.
    pub epr_maximum_pdp: u8,
}

impl SinkCapabilitiesExtended {
    /// Length of the data block in bytes (Table 6.61).
    pub const LEN: usize = 24;

    /// The data block as on the wire, bytes 0 to 23 of Table 6.61.
    pub fn bytes(&self) -> [u8; Self::LEN] {
        let mut out = [0; Self::LEN];
        out[0..2].copy_from_slice(&self.vid.to_le_bytes());
        out[2..4].copy_from_slice(&self.pid.to_le_bytes());
        out[4..8].copy_from_slice(&self.xid.to_le_bytes());
        out[8] = self.fw_version;
        out[9] = self.hw_version;
        out[10] = self.version;
        out[11] = self.load_step;
        out[12..14].copy_from_slice(&self.load_characteristics.to_le_bytes());
        out[14] = self.compliance;
        out[15] = self.touch_temp;
        out[16] = self.battery_info;
        out[17] = self.sink_modes;
        out[18] = self.spr_minimum_pdp;
        out[19] = self.spr_operational_pdp;
        out[20] = self.spr_maximum_pdp;
        out[21] = self.epr_minimum_pdp;
        out[22] = self.epr_operational_pdp;
        out[23] = self.epr_maximum_pdp;
        out
    }

    /// Reads the data block. Bytes past the end of `data` read as 0, bytes
    /// past `LEN` are ignored.
    pub fn parse(data: &[u8]) -> Self {
        SinkCapabilitiesExtended {
            vid: u16_at(data, 0),
            pid: u16_at(data, 2),
            xid: u32_at(data, 4),
            fw_version: byte(data, 8),
            hw_version: byte(data, 9),
            version: byte(data, 10),
            load_step: byte(data, 11),
            load_characteristics: u16_at(data, 12),
            compliance: byte(data, 14),
            touch_temp: byte(data, 15),
            battery_info: byte(data, 16),
            sink_modes: byte(data, 17),
            spr_minimum_pdp: byte(data, 18),
            spr_operational_pdp: byte(data, 19),
            spr_maximum_pdp: byte(data, 20),
            epr_minimum_pdp: byte(data, 21),
            epr_operational_pdp: byte(data, 22),
            epr_maximum_pdp: byte(data, 23),
        }
    }
}

/// The Extended Control Data Block (ECDB, Table 6.62): the type and its data
/// byte, 0 for every valid type.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ExtendedControl {
    /// Type, byte 0.
    pub kind: ExtendedControlType,
    /// Data, byte 1.
    pub data: u8,
}

impl ExtendedControl {
    /// Length of the data block in bytes (Table 6.62).
    pub const LEN: usize = 2;

    /// A block of this type with Data 0.
    pub const fn new(kind: ExtendedControlType) -> Self {
        ExtendedControl { kind, data: 0 }
    }

    /// The data block as on the wire: the type code, then Data.
    pub const fn bytes(&self) -> [u8; Self::LEN] {
        [self.kind.code(), self.data]
    }

    /// Reads the data block. Bytes past the end of `data` read as 0. Data is
    /// kept as received, whatever the type.
    pub fn parse(data: &[u8]) -> Self {
        ExtendedControl {
            kind: ExtendedControlType::from_code(byte(data, 0)),
            data: byte(data, 1),
        }
    }

    /// The Extended_Control message (6.5.17) with this block.
    ///
    /// Returns `None` unless the message is valid ([`Message::is_valid`]):
    /// for an `Other` type, Data other than 0, or a revision before PD 3.0.
    pub fn message(self, sender: Sender, revision: SpecRevision) -> Option<Message> {
        self.message_unchecked(sender, revision).checked()
    }

    /// The message of `message`, without the check.
    pub(crate) fn message_unchecked(self, sender: Sender, revision: SpecRevision) -> Message {
        Message::of_block_unchecked(&self, sender, revision)
    }
}

/// The Type of an Extended Control Data Block (Table 6.63); the other types are
/// Invalid and get Not_Supported.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ExtendedControlType {
    /// EPR_Get_Source_Cap (Type 1).
    EprGetSourceCap,
    /// EPR_Get_Sink_Cap (Type 2).
    EprGetSinkCap,
    /// EPR_Keep_Alive (Type 3).
    EprKeepAlive,
    /// EPR_Keep_Alive_Ack (Type 4).
    EprKeepAliveAck,
    /// A type byte without a name here, kept as it came: 0 and 5..255 are
    /// invalid (Table 6.63).
    Other(u8),
}

impl ExtendedControlType {
    /// The type for a Type byte; all 8 bits are compared.
    pub const fn from_code(code: u8) -> Self {
        match code {
            1 => ExtendedControlType::EprGetSourceCap,
            2 => ExtendedControlType::EprGetSinkCap,
            3 => ExtendedControlType::EprKeepAlive,
            4 => ExtendedControlType::EprKeepAliveAck,
            other => ExtendedControlType::Other(other),
        }
    }

    /// The Type byte of this type.
    pub const fn code(self) -> u8 {
        match self {
            ExtendedControlType::EprGetSourceCap => 1,
            ExtendedControlType::EprGetSinkCap => 2,
            ExtendedControlType::EprKeepAlive => 3,
            ExtendedControlType::EprKeepAliveAck => 4,
            ExtendedControlType::Other(code) => code,
        }
    }
}

/// A data block and the extended message type it travels in (6.5), so the
/// message is built from the block alone (`Message::of_block`). The Status
/// of a cable plug travels in Status, as the SDB does.
pub trait DataBlock {
    /// The type of the extended message that carries the block.
    const KIND: ExtendedType;
    /// The block as on the wire.
    type Bytes: AsRef<[u8]>;

    /// The block as on the wire: the type's own `bytes`.
    fn wire_bytes(&self) -> Self::Bytes;
}

/// Implements `DataBlock` for a block type with its message type and the type
/// its `bytes` returns.
macro_rules! data_block {
    ($block:ty, $kind:ident, $bytes:ty) => {
        impl DataBlock for $block {
            const KIND: ExtendedType = ExtendedType::$kind;
            type Bytes = $bytes;

            fn wire_bytes(&self) -> $bytes {
                self.bytes()
            }
        }
    };
}

data_block!(
    SourceCapabilitiesExtended,
    SourceCapabilitiesExtended,
    [u8; SourceCapabilitiesExtended::LEN]
);
data_block!(Status, Status, [u8; Status::LEN]);
data_block!(CableStatus, Status, [u8; CableStatus::LEN]);
data_block!(
    BatteryCapabilities,
    BatteryCapabilities,
    [u8; BatteryCapabilities::LEN]
);
data_block!(ManufacturerInfoTarget, GetManufacturerInfo, [u8; 2]);
data_block!(
    ManufacturerInfo,
    ManufacturerInfo,
    Vec<u8, { ManufacturerInfo::IDS_LEN + MAX_MANUFACTURER_STRING + 1 }>
);
data_block!(PpsStatus, PpsStatus, [u8; PpsStatus::LEN]);
data_block!(CountryInfo, CountryInfo, Vec<u8, { 4 + MAX_COUNTRY_DATA }>);
data_block!(
    CountryCodes,
    CountryCodes,
    Vec<u8, { 2 + 2 * MAX_COUNTRY_CODES }>
);
data_block!(
    SinkCapabilitiesExtended,
    SinkCapabilitiesExtended,
    [u8; SinkCapabilitiesExtended::LEN]
);
data_block!(ExtendedControl, ExtendedControl, [u8; ExtendedControl::LEN]);

impl Message {
    /// The extended message with `block` in one chunk, of the type the block
    /// travels in (6.5.1).
    ///
    /// Returns `None` unless the message is valid ([`Message::is_valid`]).
    pub fn of_block<B: DataBlock>(
        block: &B,
        sender: Sender,
        revision: SpecRevision,
    ) -> Option<Message> {
        Message::of_block_unchecked(block, sender, revision).checked()
    }

    /// The message of `of_block`, without the check.
    pub(crate) fn of_block_unchecked<B: DataBlock>(
        block: &B,
        sender: Sender,
        revision: SpecRevision,
    ) -> Message {
        Message::extended_unchecked(B::KIND, sender, revision, block.wire_bytes().as_ref())
    }

    /// The block of an Extended_Control message (6.5.17). Returns `None` for
    /// another message or a chunk request.
    pub fn extended_control(&self) -> Option<ExtendedControl> {
        if self.message_type() != MessageType::Extended(ExtendedType::ExtendedControl)
            || self.requested_chunk().is_some()
        {
            return None;
        }
        Some(ExtendedControl::parse(self.extended_data()?))
    }

    /// Whether the message is an Extended_Control message of this type.
    pub fn is_extended_control(&self, kind: ExtendedControlType) -> bool {
        self.extended_control()
            .is_some_and(|block| block.kind == kind)
    }
}

/// The data block of EPR_Source_Capabilities and EPR_Sink_Capabilities
/// (6.5.18, 6.5.19) from the SPR objects and the EPR ones, as data objects:
/// up to 7 SPR objects, then, when there are EPR objects, zeros up to
/// position 7 and up to 4 EPR objects from position 8 (Figure 6.8). Without
/// EPR objects it is the SPR objects alone (Figure 6.9). Objects past those
/// counts are dropped.
pub fn epr_capabilities(spr: &[u32], epr: &[u32]) -> EprCapabilitiesBytes {
    let spr = &spr[..spr.len().min(MAX_SPR_PDOS)];
    let epr = &epr[..epr.len().min(MAX_EPR_PDOS - MAX_SPR_PDOS)];
    let mut out = Vec::new();
    let padded = if epr.is_empty() {
        spr.len()
    } else {
        MAX_SPR_PDOS
    };
    for index in 0..padded {
        let object = spr.get(index).copied().unwrap_or(0);
        let _ = out.extend_from_slice(&object.to_le_bytes());
    }
    for object in epr {
        let _ = out.extend_from_slice(&object.to_le_bytes());
    }
    out
}

/// The PDOs of an EPR_Source_Capabilities data block (6.5.18), one entry
/// per object position.
///
/// `data` is the data block without the extended header. Up to
/// `MAX_EPR_PDOS` objects are read, a trailing partial object is ignored. A
/// zero object gives `None`.
pub fn epr_source_pdos(data: &[u8]) -> Vec<Option<SourcePdo>, MAX_EPR_PDOS> {
    epr_objects(data)
        .map(|bits| (bits != 0).then(|| SourcePdo::from_bits(bits)))
        .collect()
}

/// The PDOs of an EPR_Sink_Capabilities data block (6.5.19), one entry per
/// object position.
///
/// `data` is the data block without the extended header. Up to
/// `MAX_EPR_PDOS` objects are read, a trailing partial object is ignored. A
/// zero object gives `None`.
pub fn epr_sink_pdos(data: &[u8]) -> Vec<Option<SinkPdo>, MAX_EPR_PDOS> {
    epr_objects(data)
        .map(|bits| (bits != 0).then(|| SinkPdo::from_bits(bits)))
        .collect()
}

/// The 4-byte objects of an EPR capabilities data block, up to `MAX_EPR_PDOS`,
/// each read little-endian. A trailing partial object is ignored.
fn epr_objects(data: &[u8]) -> impl Iterator<Item = u32> + '_ {
    data.as_chunks::<4>()
        .0
        .iter()
        .take(MAX_EPR_PDOS)
        .map(|bytes| u32::from_le_bytes(*bytes))
}

/// The first 4 bytes of a Vendor_Defined_Extended data block (Table 6.64): the
/// SVID and a 15-bit command, then up to 256 bytes of the vendor's own.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct VendorDefinedExtended {
    /// SVID, bytes 1..0: the Standard or Vendor ID assigned by the USB-IF.
    pub svid: u16,
    /// Command Space, bytes 3..2: bits 14..0 are the vendor command data.
    /// Bit 15 is reserved: `bytes` writes it as 0 and `parse` clears it.
    pub command: u16,
}

impl VendorDefinedExtended {
    /// Length of the SVID and Command Space in bytes, the vendor defined
    /// data follows.
    pub const LEN: usize = 4;

    /// The first 4 bytes of the data block as on the wire.
    pub fn bytes(&self) -> [u8; Self::LEN] {
        let command = self.command & VDEM_COMMAND;
        let mut out = [0; Self::LEN];
        out[0..2].copy_from_slice(&self.svid.to_le_bytes());
        out[2..4].copy_from_slice(&command.to_le_bytes());
        out
    }

    /// Reads the SVID and the command from the first 4 bytes of `data`.
    /// Bytes past the end of `data` read as 0.
    pub fn parse(data: &[u8]) -> Self {
        VendorDefinedExtended {
            svid: u16_at(data, 0),
            command: u16_at(data, 2) & VDEM_COMMAND,
        }
    }

    /// The Vendor Defined Data: all of `data` after the first 4 bytes, empty
    /// when `data` is not longer than that.
    pub fn vendor_data(data: &[u8]) -> &[u8] {
        data.get(Self::LEN..).unwrap_or(&[])
    }
}

/// Byte `at` of `data`, 0 past the end.
fn byte(data: &[u8], at: usize) -> u8 {
    data.get(at).copied().unwrap_or(0)
}

/// The little-endian 16 bits at `at` in `data`; bytes past the end read as 0.
fn u16_at(data: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([byte(data, at), byte(data, at + 1)])
}

/// The little-endian 32 bits at `at` in `data`; bytes past the end read as 0.
fn u32_at(data: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([
        byte(data, at),
        byte(data, at + 1),
        byte(data, at + 2),
        byte(data, at + 3),
    ])
}
