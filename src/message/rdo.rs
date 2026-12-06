//! Request Data Objects (6.4.2, Tables 6.19 to 6.22): `Request`. The fields
//! after the flags mean different things for each kind of PDO, so an RDO is
//! read against the PDO its Object Position points at.
//!
//! Not gated by a feature: the message layer is always public.

use super::header::{DataType, Sender, SpecRevision};
use super::pdo::SourcePdo;
use super::{Field, MAX_OBJECTS, Message, field, put};
use crate::spec::{
    AVS_RDO_VOLTAGE_STEP, AVS_RDO_VOLTAGE_UNIT, CURRENT_UNIT_10MA, CURRENT_UNIT_50MA,
    POWER_UNIT_250MW, PPS_RDO_VOLTAGE_UNIT,
};
use crate::units::{Milliamps, Millivolts, Milliwatts};

/// Object Position, bits 31..28 (6.4.2.1.5).
const POSITION_SHIFT: u32 = 28;
/// The bits of the Object Position.
const POSITION_WIDTH: u32 = 4;
/// Operating Current of a Fixed or Variable RDO, bits 19..10 (Table 6.19).
const OPERATING_CURRENT: Field = Field::new(10, 10, CURRENT_UNIT_10MA);
/// Maximum Operating Current of a Fixed or Variable RDO, bits 9..0.
const MAX_OPERATING_CURRENT: Field = Field::new(0, 10, CURRENT_UNIT_10MA);
/// Operating Power of a Battery RDO, bits 19..10 (Table 6.20).
const OPERATING_POWER: Field = Field::new(10, 10, POWER_UNIT_250MW);
/// Maximum Operating Power of a Battery RDO, bits 9..0.
const MAX_OPERATING_POWER: Field = Field::new(0, 10, POWER_UNIT_250MW);
/// Output Voltage of a PPS RDO, bits 20..9 (Table 6.21).
const PPS_VOLTAGE: Field = Field::new(9, 12, PPS_RDO_VOLTAGE_UNIT);
/// Output Voltage of an AVS RDO, bits 20..9 (Table 6.22).
const AVS_VOLTAGE: Field = Field::new(9, 12, AVS_RDO_VOLTAGE_UNIT);
/// The AVS Output Voltage as it is written: bits 20..11 in 100 mV steps, so
/// that bits 10..9 stay 0b00 even when the value is capped (Table 6.22).
const AVS_VOLTAGE_STEPS: Field = Field::new(11, 10, AVS_RDO_VOLTAGE_STEP);
/// Operating Current of a PPS or AVS RDO, bits 6..0 (Tables 6.21, 6.22).
const APDO_CURRENT: Field = Field::new(0, 7, CURRENT_UNIT_50MA);

/// A Request Data Object: its own bits, with the power fields read once against
/// the PDO; the flags are read from the bits when asked for.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Request {
    /// The 32 bits as built or as received, reserved bits included.
    rdo: u32,
    /// The power fields, read against the PDO once.
    power: RequestedPower,
}

impl Request {
    /// Bit 27 (Table 6.19): Giveback. Deprecated, a receiver ignores it.
    pub const GIVE_BACK: u32 = 1 << 27;
    /// Bit 26 (6.4.2.1.6): the source cannot satisfy the sink's power or
    /// voltage needs from the capabilities it offered; the sink made a valid
    /// request from them.
    pub const CAPABILITY_MISMATCH: u32 = 1 << 26;
    /// Bit 25 (6.4.2.1.7): the sink has USB data lines and can communicate with
    /// the USB 2, USB 3 or USB4 protocols.
    pub const USB_COMMUNICATIONS_CAPABLE: u32 = 1 << 25;
    /// Bit 24 (6.4.2.1.8): the sink asks to keep its Explicit Contract during
    /// USB Suspend.
    pub const NO_USB_SUSPEND: u32 = 1 << 24;
    /// Bit 23 (6.4.2.1.9): the port supports both chunked and unchunked
    /// extended messages.
    pub const UNCHUNKED_EXTENDED_MESSAGES: u32 = 1 << 23;
    /// Bit 22 (6.4.2.1.10): the sink can consume power in the Extended Power
    /// Range and may request EPR Mode entry.
    pub const EPR_CAPABLE: u32 = 1 << 22;
    /// Every flag above: `new` keeps only these.
    const FLAGS: u32 = Request::GIVE_BACK
        | Request::CAPABILITY_MISMATCH
        | Request::USB_COMMUNICATIONS_CAPABLE
        | Request::NO_USB_SUSPEND
        | Request::UNCHUNKED_EXTENDED_MESSAGES
        | Request::EPR_CAPABLE;

    /// The RDO for the PDO at Object Position `position` (6.4.2.1.5), with
    /// `power` encoded in the fields of its kind (Tables 6.19 to 6.22).
    ///
    /// Reserved bits are 0. `position` is cut to 4 bits and flag bits other
    /// than the constants above are dropped. Each power value is divided
    /// down to its step and capped at the largest value of its field. The
    /// deprecated maximum field is written equal to the operating one, and
    /// an AVS voltage is rounded down to 100 mV (bits 10..9 are 0b00). `power`
    /// is kept as it reads back from the bits, so the result equals what
    /// `parse_for` gives for them.
    pub const fn new(position: u8, power: RequestedPower, flags: u32) -> Request {
        let flags = flags & Request::FLAGS;
        let power_bits = match power {
            RequestedPower::Fixed { operating, .. }
            | RequestedPower::Variable { operating, .. } => {
                OPERATING_CURRENT.write(operating.0) | MAX_OPERATING_CURRENT.write(operating.0)
            }
            RequestedPower::Battery { operating, .. } => {
                OPERATING_POWER.write(operating.0) | MAX_OPERATING_POWER.write(operating.0)
            }
            RequestedPower::Pps { voltage, current } => {
                PPS_VOLTAGE.write(voltage.0) | APDO_CURRENT.write(current.0)
            }
            RequestedPower::Avs { voltage, current } => {
                AVS_VOLTAGE_STEPS.write(voltage.0) | APDO_CURRENT.write(current.0)
            }
        };
        let rdo = put(position as u32, POSITION_SHIFT, POSITION_WIDTH) | flags | power_bits;
        Request {
            rdo,
            power: Kind::of(&power).read(rdo),
        }
    }

    /// Whether `position` is an Object Position of SPR capabilities, 1 to 7:
    /// a position from 8 on is an EPR PDO (6.4.2.1.5).
    pub const fn is_spr_position(position: u8) -> bool {
        position >= 1 && position as usize <= MAX_OBJECTS
    }

    /// The Object Position, bits 31..28, of a raw RDO.
    pub const fn position_of(rdo: u32) -> u8 {
        field(rdo, POSITION_SHIFT, POSITION_WIDTH) as u8
    }

    /// The RDO `rdo` read against the PDO its Object Position points at in
    /// `pdos`, the Source_Capabilities list.
    ///
    /// Returns `None` if the position is 0 or past the PDOs, or if the PDO is
    /// Invalid (APDO type 0b11, Table 6.7).
    pub fn parse(rdo: u32, pdos: &[SourcePdo]) -> Option<Request> {
        let pdo = pdos.get(usize::from(Request::position_of(rdo)).checked_sub(1)?)?;
        Request::parse_for(rdo, pdo)
    }

    /// The RDO read against the PDO it requests, whatever its position: the
    /// copy in an EPR_Request (Figure 6.3). Returns `None` for an Invalid PDO.
    pub fn parse_for(rdo: u32, pdo: &SourcePdo) -> Option<Request> {
        let kind = match pdo {
            SourcePdo::Fixed(_) => Kind::Fixed,
            SourcePdo::Variable(_) => Kind::Variable,
            SourcePdo::Battery(_) => Kind::Battery,
            SourcePdo::Pps(_) => Kind::Pps,
            SourcePdo::SprAvs(_) | SourcePdo::EprAvs(_) => Kind::Avs,
            SourcePdo::Other(_) => return None,
        };
        Some(Request {
            rdo,
            power: kind.read(rdo),
        })
    }

    /// The Object Position, bits 31..28: the index of the requested PDO,
    /// counted from 1 (6.4.2.1.5).
    pub const fn position(&self) -> u8 {
        Request::position_of(self.rdo)
    }

    /// The power fields, as read against the PDO.
    pub const fn power(&self) -> RequestedPower {
        self.power
    }

    /// `true` when every bit of `flag` is set in the RDO: one of the constants
    /// above, or several or-ed.
    pub const fn has(&self, flag: u32) -> bool {
        self.rdo & flag == flag
    }

    /// The RDO bits as built or as received, reserved bits included.
    pub const fn bits(&self) -> u32 {
        self.rdo
    }

    /// A Request message (6.4.2) with this RDO.
    ///
    /// Returns `None` unless the message is valid ([`Message::is_valid`]):
    /// for an Object Position of 0 or above 7 (an EPR_Request goes up to 11,
    /// `Message::epr_request_message`), or reserved bit 21 set.
    pub fn message(&self, sender: Sender, revision: SpecRevision) -> Option<Message> {
        Message::data(DataType::Request, sender, revision, &[self.rdo])
    }
}

/// The power fields of an RDO, as physical values. The spec's steps (10 mA,
/// 250 mW, 20 mV, 25 mV, 50 mA) are used only where a field is encoded or
/// decoded.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum RequestedPower {
    /// Against a Fixed PDO (Table 6.19).
    Fixed {
        /// Operating Current, bits 19..10 in 10 mA units: the highest
        /// current the sink will draw during the Explicit Contract.
        operating: Milliamps,
        /// Maximum Operating Current, bits 9..0 in 10 mA units.
        ///
        /// Deprecated in PD 3.2 with GiveBack (Table 6.19): a sink sets it to
        /// `operating`, a receiver should ignore it. `Request::new` writes
        /// `operating` here whatever is given.
        max_operating: Milliamps,
    },
    /// Against a Variable PDO: the same fields as Fixed (Table 6.19).
    Variable {
        /// Operating Current, bits 19..10 in 10 mA units.
        operating: Milliamps,
        /// Maximum Operating Current, bits 9..0 in 10 mA units.
        max_operating: Milliamps,
    },
    /// Against a Battery PDO (Table 6.20), in 250 mW steps; the maximum is
    /// deprecated as for Fixed.
    Battery {
        /// Operating Power, bits 19..10 in 250 mW units: the highest power
        /// the sink will draw during the Explicit Contract.
        operating: Milliwatts,
        /// Maximum Operating Power, bits 9..0 in 250 mW units.
        max_operating: Milliwatts,
    },
    /// Against an SPR Programmable Power Supply APDO (Table 6.21).
    Pps {
        /// Output Voltage, bits 20..9 in 20 mV units: the voltage requested
        /// at the source's connector.
        voltage: Millivolts,
        /// Operating Current, bits 6..0 in 50 mA units: the highest current
        /// the sink will draw during the Explicit Contract.
        current: Milliamps,
    },
    /// Against an SPR or EPR Adjustable Voltage Supply APDO (Table 6.22).
    Avs {
        /// Output Voltage, bits 20..9 in 25 mV units: the voltage requested
        /// at the source's connector. The spec sets bits 10..9 to 0b00, which
        /// makes the effective step 100 mV.
        voltage: Millivolts,
        /// Operating Current, bits 6..0 in 50 mA units: the highest current
        /// the sink will draw during the Explicit Contract.
        current: Milliamps,
    },
}

/// The kind of PDO an RDO is read against: which of Tables 6.19 to 6.22 its
/// power fields follow.
#[derive(Clone, Copy)]
enum Kind {
    Fixed,
    Variable,
    Battery,
    Pps,
    Avs,
}

impl Kind {
    const fn of(power: &RequestedPower) -> Kind {
        match power {
            RequestedPower::Fixed { .. } => Kind::Fixed,
            RequestedPower::Variable { .. } => Kind::Variable,
            RequestedPower::Battery { .. } => Kind::Battery,
            RequestedPower::Pps { .. } => Kind::Pps,
            RequestedPower::Avs { .. } => Kind::Avs,
        }
    }

    /// The power fields of `rdo` read as this kind.
    const fn read(self, rdo: u32) -> RequestedPower {
        match self {
            Kind::Fixed => RequestedPower::Fixed {
                operating: Milliamps(OPERATING_CURRENT.read(rdo)),
                max_operating: Milliamps(MAX_OPERATING_CURRENT.read(rdo)),
            },
            Kind::Variable => RequestedPower::Variable {
                operating: Milliamps(OPERATING_CURRENT.read(rdo)),
                max_operating: Milliamps(MAX_OPERATING_CURRENT.read(rdo)),
            },
            Kind::Battery => RequestedPower::Battery {
                operating: Milliwatts(OPERATING_POWER.read(rdo)),
                max_operating: Milliwatts(MAX_OPERATING_POWER.read(rdo)),
            },
            Kind::Pps => RequestedPower::Pps {
                voltage: Millivolts(PPS_VOLTAGE.read(rdo)),
                current: Milliamps(APDO_CURRENT.read(rdo)),
            },
            Kind::Avs => RequestedPower::Avs {
                voltage: Millivolts(AVS_VOLTAGE.read(rdo)),
                current: Milliamps(APDO_CURRENT.read(rdo)),
            },
        }
    }
}
