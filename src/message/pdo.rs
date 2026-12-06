//! Power Data Objects (6.4.1.3): `SourcePdo` for Source_Capabilities and
//! `SinkPdo` for Sink_Capabilities, one variant per type: Fixed (Tables 6.8
//! to 6.10), Battery (Table 6.11), Variable (Table 6.12), SPR PPS (Tables
//! 6.13, 6.14), SPR AVS (Table 6.15), EPR AVS (Tables 6.16, 6.17). APDO type
//! 0b11 is Invalid (Table 6.7) and kept as its bits.

use super::header::{DataType, Sender, SpecRevision};
use super::{Field, MAX_OBJECTS, Message, field, flag, put};
use crate::spec::{
    APDO_VOLTAGE_UNIT, CURRENT_UNIT_10MA, CURRENT_UNIT_50MA, FIXED_VOLTAGE_UNIT, MAX_CURRENT,
    MW_PER_W, POWER_UNIT_250MW, SPR_AVS_MIN, SPR_AVS_TIER, SPR_MAX_VOLTAGE,
};
use crate::units::{Milliamps, Millivolts, Milliwatts};

/// The lowest bit of the PDO Type field, bits 31..30 (Table 6.6).
const TYPE_SHIFT: u32 = 30;
/// The lowest bit of the APDO Type field, bits 29..28 (Table 6.7).
const APDO_TYPE_SHIFT: u32 = 28;
/// The PDO Type of a Fixed Supply PDO; the PDO Type codes are in Table 6.6.
pub(super) const FIXED: u32 = 0b00;
/// The PDO Type of a Battery PDO.
pub(super) const BATTERY: u32 = 0b01;
/// The PDO Type of a Variable (non-Battery) PDO.
pub(super) const VARIABLE: u32 = 0b10;
/// The PDO Type of an Augmented PDO (APDO), whose type is in the APDO Type
/// field.
const AUGMENTED: u32 = 0b11;
/// The APDO Type of an SPR Programmable Power Supply (PPS); the APDO Type codes
/// are in Table 6.7.
pub(super) const APDO_PPS: u32 = 0b00;
/// The APDO Type of an EPR Adjustable Voltage Supply.
pub(super) const APDO_EPR_AVS: u32 = 0b01;
/// The APDO Type of an SPR Adjustable Voltage Supply. 0b11 is Invalid.
pub(super) const APDO_SPR_AVS: u32 = 0b10;

/// The PDO Type and the APDO Type of the data object `bits` (Tables 6.6,
/// 6.7); the APDO Type means something only for `AUGMENTED`.
pub(super) const fn type_of(bits: u32) -> (u32, u32) {
    (bits >> TYPE_SHIFT, field(bits, APDO_TYPE_SHIFT, 2))
}

/// Voltage of a Fixed PDO, bits 19..10 (Tables 6.8 to 6.10).
pub(super) const FIXED_VOLTAGE: Field = Field::new(10, 10, FIXED_VOLTAGE_UNIT);
/// Maximum Current of a Fixed or Variable PDO, Operational Current of a sink,
/// bits 9..0 (Tables 6.8 to 6.10, 6.12).
pub(super) const FIXED_CURRENT: Field = Field::new(0, 10, CURRENT_UNIT_10MA);
/// Maximum Voltage of a Battery or Variable PDO, bits 29..20 (Tables 6.11,
/// 6.12).
pub(super) const RANGE_MAX_VOLTAGE: Field = Field::new(20, 10, FIXED_VOLTAGE_UNIT);
/// Minimum Voltage of a Battery or Variable PDO, bits 19..10.
pub(super) const RANGE_MIN_VOLTAGE: Field = Field::new(10, 10, FIXED_VOLTAGE_UNIT);
/// Maximum Power of a Battery PDO, bits 9..0 (Table 6.11).
pub(super) const BATTERY_POWER: Field = Field::new(0, 10, POWER_UNIT_250MW);
/// Maximum Voltage of a PPS APDO, bits 24..17 (Tables 6.13, 6.14).
pub(super) const PPS_MAX_VOLTAGE: Field = Field::new(17, 8, APDO_VOLTAGE_UNIT);
/// Minimum Voltage of a PPS or EPR AVS APDO, bits 15..8 (Tables 6.13, 6.14,
/// 6.16, 6.17).
pub(super) const APDO_MIN_VOLTAGE: Field = Field::new(8, 8, APDO_VOLTAGE_UNIT);
/// Maximum Current of a PPS APDO, bits 6..0.
pub(super) const PPS_CURRENT: Field = Field::new(0, 7, CURRENT_UNIT_50MA);
/// Maximum Current 15V of an SPR AVS APDO, bits 19..10 (Table 6.15).
pub(super) const AVS_CURRENT_15V: Field = Field::new(10, 10, CURRENT_UNIT_10MA);
/// Maximum Current 20V of an SPR AVS APDO, bits 9..0.
pub(super) const AVS_CURRENT_20V: Field = Field::new(0, 10, CURRENT_UNIT_10MA);
/// Maximum Voltage of an EPR AVS APDO, bits 25..17 (Tables 6.16, 6.17).
pub(super) const EPR_AVS_MAX_VOLTAGE: Field = Field::new(17, 9, APDO_VOLTAGE_UNIT);
/// PDP of an EPR AVS APDO, bits 7..0, in 1 W steps.
const EPR_AVS_PDP: Field = Field::new(0, 8, MW_PER_W);

/// A PDO of a Source_Capabilities message (6.4.1.3, Table 6.6), by type.
///
/// `from_bits` and `bits` convert to and from the 32-bit data object.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SourcePdo {
    /// PDO Type 0b00: Fixed Supply.
    Fixed(FixedSupply),
    /// PDO Type 0b01: Battery.
    Battery(BatterySupply),
    /// PDO Type 0b10: Variable (non-Battery).
    Variable(VariableSupply),
    /// PDO Type 0b11, APDO Type 0b00: SPR Programmable Power Supply.
    Pps(Pps),
    /// PDO Type 0b11, APDO Type 0b10: SPR Adjustable Voltage Supply.
    SprAvs(SprAvs),
    /// PDO Type 0b11, APDO Type 0b01: EPR Adjustable Voltage Supply.
    EprAvs(EprAvs),
    /// PDO Type 0b11, APDO Type 0b11, which the spec marks Invalid
    /// (Table 6.7), kept as its 32 bits. `bits` returns the stored value
    /// unchanged.
    Other(u32),
}

impl SourcePdo {
    /// The PDO as its 32-bit data object (Table 6.6 and the table of its
    /// type).
    ///
    /// A value too big for its field is written as the field's largest value,
    /// and a voltage, current or power that is no multiple of the field's
    /// unit is rounded down. Reserved bits are 0. `Other` gives its bits
    /// unchanged.
    pub const fn bits(self) -> u32 {
        match self {
            SourcePdo::Fixed(fixed) => {
                put(fixed.dual_role_power as u32, 29, 1)
                    | put(fixed.usb_suspend_supported as u32, 28, 1)
                    | put(fixed.unconstrained_power as u32, 27, 1)
                    | put(fixed.usb_communications_capable as u32, 26, 1)
                    | put(fixed.dual_role_data as u32, 25, 1)
                    | put(fixed.unchunked_extended_messages as u32, 24, 1)
                    | put(fixed.epr_capable as u32, 23, 1)
                    | put(fixed.peak_current as u32, 20, 2)
                    | FIXED_VOLTAGE.write(fixed.voltage.0)
                    | FIXED_CURRENT.write(fixed.max_current.0)
            }
            SourcePdo::Battery(battery) => battery_bits(battery),
            SourcePdo::Variable(variable) => variable_bits(variable),
            SourcePdo::Pps(pps) => {
                (AUGMENTED << TYPE_SHIFT)
                    | (APDO_PPS << APDO_TYPE_SHIFT)
                    | put(pps.power_limited as u32, 27, 1)
                    | PPS_MAX_VOLTAGE.write(pps.max_voltage.0)
                    | APDO_MIN_VOLTAGE.write(pps.min_voltage.0)
                    | PPS_CURRENT.write(pps.max_current.0)
            }
            SourcePdo::SprAvs(avs) => {
                (AUGMENTED << TYPE_SHIFT)
                    | (APDO_SPR_AVS << APDO_TYPE_SHIFT)
                    | put(avs.peak_current as u32, 26, 2)
                    | AVS_CURRENT_15V.write(avs.max_current_15v.0)
                    | AVS_CURRENT_20V.write(avs.max_current_20v.0)
            }
            SourcePdo::EprAvs(avs) => {
                (AUGMENTED << TYPE_SHIFT)
                    | (APDO_EPR_AVS << APDO_TYPE_SHIFT)
                    | put(avs.peak_current as u32, 26, 2)
                    | EPR_AVS_MAX_VOLTAGE.write(avs.max_voltage.0)
                    | APDO_MIN_VOLTAGE.write(avs.min_voltage.0)
                    | EPR_AVS_PDP.write(avs.pdp.0)
            }
            SourcePdo::Other(bits) => bits,
        }
    }

    /// The PDO in the 32-bit data object `bits`. Reserved bits are ignored.
    ///
    /// Every value gives a PDO, none is rejected: the checks of the spec's
    /// "Invalid" value ranges are not made here. `Other` is returned only
    /// for APDO Type 0b11.
    pub const fn from_bits(bits: u32) -> Self {
        match type_of(bits) {
            (FIXED, _) => SourcePdo::Fixed(FixedSupply {
                voltage: Millivolts(FIXED_VOLTAGE.read(bits)),
                max_current: Milliamps(FIXED_CURRENT.read(bits)),
                dual_role_power: flag(bits, 29),
                usb_suspend_supported: flag(bits, 28),
                unconstrained_power: flag(bits, 27),
                usb_communications_capable: flag(bits, 26),
                dual_role_data: flag(bits, 25),
                unchunked_extended_messages: flag(bits, 24),
                epr_capable: flag(bits, 23),
                peak_current: field(bits, 20, 2) as u8,
            }),
            (BATTERY, _) => SourcePdo::Battery(battery_from_bits(bits)),
            (VARIABLE, _) => SourcePdo::Variable(variable_from_bits(bits)),
            (AUGMENTED, APDO_PPS) => SourcePdo::Pps(Pps {
                min_voltage: Millivolts(APDO_MIN_VOLTAGE.read(bits)),
                max_voltage: Millivolts(PPS_MAX_VOLTAGE.read(bits)),
                max_current: Milliamps(PPS_CURRENT.read(bits)),
                power_limited: flag(bits, 27),
            }),
            (AUGMENTED, APDO_SPR_AVS) => SourcePdo::SprAvs(SprAvs {
                max_current_15v: Milliamps(AVS_CURRENT_15V.read(bits)),
                max_current_20v: Milliamps(AVS_CURRENT_20V.read(bits)),
                peak_current: field(bits, 26, 2) as u8,
            }),
            (AUGMENTED, APDO_EPR_AVS) => SourcePdo::EprAvs(EprAvs {
                min_voltage: Millivolts(APDO_MIN_VOLTAGE.read(bits)),
                max_voltage: Millivolts(EPR_AVS_MAX_VOLTAGE.read(bits)),
                pdp: Milliwatts(EPR_AVS_PDP.read(bits)),
                peak_current: field(bits, 26, 2) as u8,
            }),
            _ => SourcePdo::Other(bits),
        }
    }
}

/// A Fixed Supply PDO of a source: the 5 V one (6.4.1.3.3, Table 6.8) or one
/// above 5 V (6.4.1.3.5, Table 6.10).
///
/// The five-volt PDO is the first one of Source_Capabilities and carries the
/// device flags in bits 29..23. This type reads and writes those bits for any
/// voltage; Table 6.10 calls them reserved above 5 V. Reserved bit 22 is
/// dropped on reading and written as 0.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FixedSupply {
    /// Voltage (bits 19..10), in mV. The field is in 50 mV units.
    pub voltage: Millivolts,
    /// Maximum Current (bits 9..0), in mA. The field is in 10 mA units and
    /// the spec allows 0 to 500 of them (0 to 5 A).
    pub max_current: Milliamps,
    /// Dual-Role Power (bit 29): the port may change its power role with a
    /// PR_Swap.
    pub dual_role_power: bool,
    /// USB Suspend Supported (bit 28): the sink follows the USB suspend and
    /// resume rules.
    pub usb_suspend_supported: bool,
    /// Unconstrained Power (bit 27): an external source of power is
    /// available.
    pub unconstrained_power: bool,
    /// USB Communications Capable (bit 26): the port can communicate over
    /// the USB data lines.
    pub usb_communications_capable: bool,
    /// Dual-Role Data (bit 25): the port may change its data role with a
    /// DR_Swap.
    pub dual_role_data: bool,
    /// Unchunked Extended Messages Supported (bit 24): the port supports
    /// both chunked and unchunked extended messages.
    pub unchunked_extended_messages: bool,
    /// EPR Capable (bit 23): the source can offer capabilities in the
    /// Extended Power Range.
    pub epr_capable: bool,
    /// Peak Current (bits 21..20): the 2-bit code of Table 6.18
    /// (6.4.1.3.13), as it is in the PDO.
    pub peak_current: u8,
}

/// An SPR Programmable Power Supply APDO of a source (6.4.1.3.8, Table 6.13).
/// Reserved bits are dropped on reading and written as 0.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Pps {
    /// Minimum Voltage (bits 15..8), in mV. The field is in 100 mV units.
    pub min_voltage: Millivolts,
    /// Maximum Voltage (bits 24..17), in mV. The field is in 100 mV units.
    pub max_voltage: Millivolts,
    /// Maximum Current (bits 6..0), in mA. The field is in 50 mA units and
    /// the spec allows 0 to 100 of them (0 to 5 A).
    pub max_current: Milliamps,
    /// PPS Power Limited (bit 27): the source may supply power above its
    /// rated PDP, within its optional operating area.
    pub power_limited: bool,
}

/// An SPR Adjustable Voltage Supply APDO of a source (6.4.1.3.10,
/// Table 6.15). Reserved bits are dropped on reading and written as 0.
///
/// The two maximum currents are in mA (the fields are in 10 mA units and the
/// spec allows 0 to 500 of them, 0 to 5 A). The first holds from 9 V to 15 V,
/// the second from over 15 V to 20 V.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SprAvs {
    /// Maximum Current 15V (bits 19..10): the current from 9 V to 15 V. A
    /// source sets it equal to the Maximum Current of its 15 V Fixed PDO.
    pub max_current_15v: Milliamps,
    /// Maximum Current 20V (bits 9..0): the current from over 15 V to 20 V.
    /// It is 0 when the maximum voltage is 15 V. A source sets it equal to
    /// the Maximum Current of its 20 V Fixed PDO.
    pub max_current_20v: Milliamps,
    /// Peak Current (bits 27..26): the 2-bit code of Table 6.18
    /// (6.4.1.3.13), as it is in the PDO.
    pub peak_current: u8,
}

impl SprAvs {
    /// The most the APDO gives at `voltage`: the 15 V tier's current up to
    /// 15 V, the 20 V tier's above it, and at exactly 15 V the higher of the
    /// two (Table 6.15, Table 3.1 note 2), rounded down to the 50 mA of an
    /// AVS RDO (Table 6.22) as for `EprAvs::current_at`. Returns `None`
    /// outside 9 V to 20 V, and above 15 V when the 20 V tier is 0.
    pub fn current_at(&self, voltage: Millivolts) -> Option<Milliamps> {
        let tier = match voltage {
            v if v < SPR_AVS_MIN || v > SPR_MAX_VOLTAGE => return None,
            v if v < SPR_AVS_TIER => self.max_current_15v,
            v if v == SPR_AVS_TIER => self.max_current_15v.max(self.max_current_20v),
            _ if self.max_current_20v.0 == 0 => return None,
            _ => self.max_current_20v,
        };
        Some(Milliamps(tier.0 / CURRENT_UNIT_50MA * CURRENT_UNIT_50MA))
    }
}

/// An EPR Adjustable Voltage Supply APDO of a source (6.4.1.3.11,
/// Table 6.16). Reserved bit 16 is dropped on reading and written as 0.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct EprAvs {
    /// Minimum Voltage (bits 15..8), in mV. The field is in 100 mV units.
    pub min_voltage: Millivolts,
    /// Maximum Voltage (bits 25..17), in mV. The field is in 100 mV units.
    pub max_voltage: Millivolts,
    /// PDP (bits 7..0): Port Present PDP, in mW. The field is in 1 W units.
    pub pdp: Milliwatts,
    /// Peak Current (bits 27..26): the 2-bit code of Table 6.18
    /// (6.4.1.3.13), as it is in the PDO.
    pub peak_current: u8,
}

impl EprAvs {
    /// The most the APDO gives at `voltage`: min(5 A, PDP / voltage)
    /// (4.1.3.2.4), rounded down to the 50 mA of an AVS RDO (Table 6.22), so
    /// that what the source accepts and what the sink asks for are the same
    /// number. Returns `None` outside the APDO's range.
    pub fn current_at(&self, voltage: Millivolts) -> Option<Milliamps> {
        if !(self.min_voltage..=self.max_voltage).contains(&voltage) {
            return None;
        }
        let by_pdp = crate::spec::current_at(self.pdp.0, voltage.0);
        Some(Milliamps(
            by_pdp.min(MAX_CURRENT.0) / CURRENT_UNIT_50MA * CURRENT_UNIT_50MA,
        ))
    }
}

/// A Battery PDO (6.4.1.3.6, Table 6.11).
///
/// Battery (Table 6.11) and Variable (Table 6.12) PDOs read the same for a
/// source and a sink: what the source offers or what the sink takes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BatterySupply {
    /// Minimum Voltage (bits 19..10), in mV. The field is in 50 mV units.
    pub min_voltage: Millivolts,
    /// Maximum Voltage (bits 29..20), in mV. The field is in 50 mV units.
    pub max_voltage: Millivolts,
    /// Maximum Power (bits 9..0), in mW. The field is in 250 mW units and
    /// the spec allows 0 to 400 of them (0 to 100 W). It is power, not
    /// current: a source offers it, a sink consumes it.
    pub max_power: Milliwatts,
}

/// A Variable PDO (6.4.1.3.7, Table 6.12), the same type for a source and a
/// sink.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct VariableSupply {
    /// Minimum Voltage (bits 19..10), in mV. The field is in 50 mV units. A
    /// source shall not set it below 80% of the maximum voltage.
    pub min_voltage: Millivolts,
    /// Maximum Voltage (bits 29..20), in mV. The field is in 50 mV units.
    pub max_voltage: Millivolts,
    /// Maximum Current (bits 9..0), in mA: what the source supplies or the
    /// sink consumes in this voltage range. The field is in 10 mA units and
    /// the spec allows 0 to 500 of them (0 to 5 A).
    pub max_current: Milliamps,
}

/// The 32 bits of a Battery PDO (Table 6.11), the same for a source and a sink.
const fn battery_bits(battery: BatterySupply) -> u32 {
    (BATTERY << TYPE_SHIFT)
        | RANGE_MAX_VOLTAGE.write(battery.max_voltage.0)
        | RANGE_MIN_VOLTAGE.write(battery.min_voltage.0)
        | BATTERY_POWER.write(battery.max_power.0)
}

/// The Battery PDO in `bits`, the same for a source and a sink.
const fn battery_from_bits(bits: u32) -> BatterySupply {
    BatterySupply {
        min_voltage: Millivolts(RANGE_MIN_VOLTAGE.read(bits)),
        max_voltage: Millivolts(RANGE_MAX_VOLTAGE.read(bits)),
        max_power: Milliwatts(BATTERY_POWER.read(bits)),
    }
}

/// The 32 bits of a Variable PDO (Table 6.12), the same for a source and a
/// sink.
const fn variable_bits(variable: VariableSupply) -> u32 {
    (VARIABLE << TYPE_SHIFT)
        | RANGE_MAX_VOLTAGE.write(variable.max_voltage.0)
        | RANGE_MIN_VOLTAGE.write(variable.min_voltage.0)
        | FIXED_CURRENT.write(variable.max_current.0)
}

/// The Variable PDO in `bits`, the same for a source and a sink.
const fn variable_from_bits(bits: u32) -> VariableSupply {
    VariableSupply {
        min_voltage: Millivolts(RANGE_MIN_VOLTAGE.read(bits)),
        max_voltage: Millivolts(RANGE_MAX_VOLTAGE.read(bits)),
        max_current: Milliamps(FIXED_CURRENT.read(bits)),
    }
}

/// Sink Power Data Objects: Fixed (Tables 6.9 and 6.10), Battery (Table
/// 6.11), Variable (Table 6.12), SPR PPS (Table 6.14), SPR AVS (Table 6.15),
/// EPR AVS (Table 6.17). The
/// first one of Sink_Capabilities is the 5 V Fixed one, and only it carries
/// the device flags.
///
/// `from_bits` and `bits` convert to and from the 32-bit data object.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SinkPdo {
    /// PDO Type 0b00: Fixed Supply.
    Fixed(FixedSink),
    /// PDO Type 0b01: Battery.
    Battery(BatterySupply),
    /// PDO Type 0b10: Variable (non-Battery).
    Variable(VariableSupply),
    /// PDO Type 0b11, APDO Type 0b00: SPR Programmable Power Supply.
    Pps(PpsSink),
    /// PDO Type 0b11, APDO Type 0b10: SPR Adjustable Voltage Supply.
    SprAvs(SprAvsSink),
    /// PDO Type 0b11, APDO Type 0b01: EPR Adjustable Voltage Supply.
    EprAvs(EprAvsSink),
    /// PDO Type 0b11, APDO Type 0b11, which the spec marks Invalid
    /// (Table 6.7), kept as its 32 bits. `bits` returns the stored value
    /// unchanged.
    Other(u32),
}

impl SinkPdo {
    /// The PDO as its 32-bit data object (Table 6.6 and the table of its
    /// type).
    ///
    /// A value too big for its field is written as the field's largest value,
    /// and a voltage, current or power that is no multiple of the field's
    /// unit is rounded down. Reserved bits are 0. `Other` gives its bits
    /// unchanged.
    pub const fn bits(self) -> u32 {
        match self {
            SinkPdo::Fixed(fixed) => {
                put(fixed.dual_role_power as u32, 29, 1)
                    | put(fixed.higher_capability as u32, 28, 1)
                    | put(fixed.unconstrained_power as u32, 27, 1)
                    | put(fixed.usb_communications_capable as u32, 26, 1)
                    | put(fixed.dual_role_data as u32, 25, 1)
                    | put(fixed.fast_role_swap as u32, 23, 2)
                    | FIXED_VOLTAGE.write(fixed.voltage.0)
                    | FIXED_CURRENT.write(fixed.max_current.0)
            }
            SinkPdo::Battery(battery) => battery_bits(battery),
            SinkPdo::Variable(variable) => variable_bits(variable),
            SinkPdo::Pps(pps) => {
                (AUGMENTED << TYPE_SHIFT)
                    | (APDO_PPS << APDO_TYPE_SHIFT)
                    | PPS_MAX_VOLTAGE.write(pps.max_voltage.0)
                    | APDO_MIN_VOLTAGE.write(pps.min_voltage.0)
                    | PPS_CURRENT.write(pps.max_current.0)
            }
            SinkPdo::SprAvs(avs) => {
                (AUGMENTED << TYPE_SHIFT)
                    | (APDO_SPR_AVS << APDO_TYPE_SHIFT)
                    | AVS_CURRENT_15V.write(avs.max_current_15v.0)
                    | AVS_CURRENT_20V.write(avs.max_current_20v.0)
            }
            SinkPdo::EprAvs(avs) => {
                (AUGMENTED << TYPE_SHIFT)
                    | (APDO_EPR_AVS << APDO_TYPE_SHIFT)
                    | EPR_AVS_MAX_VOLTAGE.write(avs.max_voltage.0)
                    | APDO_MIN_VOLTAGE.write(avs.min_voltage.0)
                    | EPR_AVS_PDP.write(avs.max_power.0)
            }
            SinkPdo::Other(bits) => bits,
        }
    }

    /// The PDO in the 32-bit data object `bits`. Reserved bits are ignored.
    ///
    /// Every value gives a PDO, none is rejected: the checks of the spec's
    /// "Invalid" value ranges are not made here. `Other` is returned only
    /// for APDO Type 0b11.
    pub const fn from_bits(bits: u32) -> Self {
        match type_of(bits) {
            (FIXED, _) => SinkPdo::Fixed(FixedSink {
                voltage: Millivolts(FIXED_VOLTAGE.read(bits)),
                max_current: Milliamps(FIXED_CURRENT.read(bits)),
                dual_role_power: flag(bits, 29),
                higher_capability: flag(bits, 28),
                unconstrained_power: flag(bits, 27),
                usb_communications_capable: flag(bits, 26),
                dual_role_data: flag(bits, 25),
                fast_role_swap: match field(bits, 23, 2) {
                    0b00 => FastRoleSwap::NotSupported,
                    0b01 => FastRoleSwap::DefaultUsb,
                    0b10 => FastRoleSwap::Ma1500,
                    _ => FastRoleSwap::Ma3000,
                },
            }),
            (BATTERY, _) => SinkPdo::Battery(battery_from_bits(bits)),
            (VARIABLE, _) => SinkPdo::Variable(variable_from_bits(bits)),
            (AUGMENTED, APDO_PPS) => SinkPdo::Pps(PpsSink {
                min_voltage: Millivolts(APDO_MIN_VOLTAGE.read(bits)),
                max_voltage: Millivolts(PPS_MAX_VOLTAGE.read(bits)),
                max_current: Milliamps(PPS_CURRENT.read(bits)),
            }),
            (AUGMENTED, APDO_SPR_AVS) => SinkPdo::SprAvs(SprAvsSink {
                max_current_15v: Milliamps(AVS_CURRENT_15V.read(bits)),
                max_current_20v: Milliamps(AVS_CURRENT_20V.read(bits)),
            }),
            (AUGMENTED, APDO_EPR_AVS) => SinkPdo::EprAvs(EprAvsSink {
                min_voltage: Millivolts(APDO_MIN_VOLTAGE.read(bits)),
                max_voltage: Millivolts(EPR_AVS_MAX_VOLTAGE.read(bits)),
                max_power: Milliwatts(EPR_AVS_PDP.read(bits)),
            }),
            _ => SinkPdo::Other(bits),
        }
    }
}

/// A Fixed Supply PDO of a sink: the 5 V one (6.4.1.3.4, Table 6.9) or one
/// above 5 V (6.4.1.3.5, Table 6.10).
///
/// This type reads and writes the device flags (bits 29..25 and 24..23) for
/// any voltage; Table 6.10 calls them reserved above 5 V. Reserved bits
/// 22..20 are dropped on reading and written as 0.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FixedSink {
    /// Voltage (bits 19..10), in mV. The field is in 50 mV units.
    pub voltage: Millivolts,
    /// Maximum Current (bits 9..0), the current the sink consumes at this
    /// voltage, in mA. The field is in 10 mA units and the spec allows 0 to
    /// 500 of them (0 to 5 A).
    pub max_current: Milliamps,
    /// Dual-Role Power (bit 29): the port may change its power role with a
    /// PR_Swap.
    pub dual_role_power: bool,
    /// Higher Capability (bit 28): the sink needs more than vSafe5V for full
    /// function.
    pub higher_capability: bool,
    /// Unconstrained Power (bit 27): another source of power could meet the
    /// device's power needs.
    pub unconstrained_power: bool,
    /// USB Communications Capable (bit 26): the port can communicate over
    /// the USB data lines.
    pub usb_communications_capable: bool,
    /// Dual-Role Data (bit 25): the port may change its data role with a
    /// DR_Swap.
    pub dual_role_data: bool,
    /// Fast Role Swap required USB Type-C Current (bits 24..23).
    pub fast_role_swap: FastRoleSwap,
}

/// What a Dual-Role sink needs from its new source after a Fast Role Swap
/// (Table 6.9, bits 24..23). The discriminants are the codes, which `bits`
/// writes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum FastRoleSwap {
    /// Fast Role Swap not supported, the default.
    NotSupported = 0b00,
    /// Default USB Port current.
    DefaultUsb = 0b01,
    /// 1.5 A at 5 V.
    Ma1500 = 0b10,
    /// 3.0 A at 5 V.
    Ma3000 = 0b11,
}

/// An SPR Programmable Power Supply APDO of a sink (6.4.1.3.9, Table 6.14).
/// Reserved bits are dropped on reading and written as 0.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct PpsSink {
    /// Minimum Voltage (bits 15..8), in mV. The field is in 100 mV units.
    pub min_voltage: Millivolts,
    /// Maximum Voltage (bits 24..17), in mV. The field is in 100 mV units.
    pub max_voltage: Millivolts,
    /// Maximum Current (bits 6..0), in mA. The field is in 50 mA units and
    /// the spec allows 0 to 100 of them (0 to 5 A).
    pub max_current: Milliamps,
}

/// An SPR Adjustable Voltage Supply APDO of a sink (6.4.1.3.10, Table 6.15).
/// Reserved bits are dropped on reading and written as 0.
///
/// Peak Current is reserved when a sink sends it (Table 6.15).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SprAvsSink {
    /// Maximum Current 15V (bits 19..10): the current from 9 V to 15 V, in
    /// mA. The field is in 10 mA units and the spec allows 0 to 500 of them
    /// (0 to 5 A).
    pub max_current_15v: Milliamps,
    /// Maximum Current 20V (bits 9..0): the current from over 15 V to 20 V,
    /// in mA. The field is in 10 mA units and the spec allows 0 to 500 of
    /// them (0 to 5 A). It is 0 when the maximum voltage is 15 V.
    pub max_current_20v: Milliamps,
}

/// An EPR Adjustable Voltage Supply APDO of a sink (6.4.1.3.12,
/// Table 6.17). Reserved bit 16 is dropped on reading and written as 0.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct EprAvsSink {
    /// Minimum Voltage (bits 15..8), in mV. The field is in 100 mV units.
    pub min_voltage: Millivolts,
    /// Maximum Voltage (bits 25..17), in mV. The field is in 100 mV units.
    pub max_voltage: Millivolts,
    /// Maximum Power (bits 7..0), in mW. The field is in 1 W units.
    pub max_power: Milliwatts,
}

impl Message {
    /// A Source_Capabilities message (6.4.1.1) with `pdos`, in order.
    ///
    /// Returns `None` if a value does not fit its field as it is (`bits`
    /// would cap or round it, 60 V in a Fixed PDO for one), or unless the
    /// message is valid ([`Message::is_valid`]): 1 to 7 PDOs, the vSafe5V
    /// Fixed PDO first and alone with the device flags, then the types and
    /// voltages in the order of 6.4.1.1, every value in its range.
    pub fn source_capabilities(
        pdos: &[SourcePdo],
        sender: Sender,
        revision: SpecRevision,
    ) -> Option<Message> {
        let mut objects = [0; MAX_OBJECTS];
        if pdos.len() > MAX_OBJECTS {
            return None;
        }
        for (slot, pdo) in objects.iter_mut().zip(pdos) {
            if SourcePdo::from_bits(pdo.bits()) != *pdo {
                return None;
            }
            *slot = pdo.bits();
        }
        Message::data(
            DataType::SourceCapabilities,
            sender,
            revision,
            &objects[..pdos.len()],
        )
    }

    /// A Sink_Capabilities message (6.4.1.2) with `pdos`, in order. Returns
    /// `None` as `source_capabilities` does.
    pub fn sink_capabilities(
        pdos: &[SinkPdo],
        sender: Sender,
        revision: SpecRevision,
    ) -> Option<Message> {
        let mut objects = [0; MAX_OBJECTS];
        if pdos.len() > MAX_OBJECTS {
            return None;
        }
        for (slot, pdo) in objects.iter_mut().zip(pdos) {
            if SinkPdo::from_bits(pdo.bits()) != *pdo {
                return None;
            }
            *slot = pdo.bits();
        }
        Message::data(
            DataType::SinkCapabilities,
            sender,
            revision,
            &objects[..pdos.len()],
        )
    }
}
