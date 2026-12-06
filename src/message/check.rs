//! The check behind the checked builders, `Message::to_packet` and the sends
//! of the port: whether a message follows the spec as a sender has to (6.2
//! to 6.5). A receiver is more lenient (it ignores reserved bits, for one),
//! so a received message can fail it; it is still read, but it goes out again
//! only through the unchecked paths of the feature `raw`.
//!
//! What is checked:
//! - the header: a named message type that its Specification Revision has
//!   (PD 2.0 has no extended messages and fewer types), a revision other than
//!   Reserved, and a body as long as the Number of Data Objects says;
//! - the count of data objects of each data message, and each object field by
//!   field: reserved bits 0, no reserved or invalid codes, values within the
//!   ranges of their tables;
//! - the order of the PDOs in the capabilities messages (6.4.1.1, 6.5.18);
//! - the extended header: Chunked set, Chunk Number 0..9, a chunk as long as
//!   Data Size leaves for it, zero padding; and the data block itself when
//!   the message carries all of it.
//!
//! Not checked: the VDOs after the VDM Header, but for the ID Header of a
//! Discover Identity ACK (the others belong to the SVID or the mode); the data
//! of a chunk after chunk 0 (only the builder of the chunks sees the whole
//! block); and what needs the other port (that a Request fits the PDO it
//! points at).

use super::blocks::{
    BatteryCapabilities, CableStatus, MAX_EPR_PDOS, MAX_MANUFACTURER_STRING, MAX_SPR_PDOS,
    ManufacturerInfo, PpsStatus, SinkCapabilitiesExtended, SourceCapabilitiesExtended,
    VendorDefinedExtended,
};
use super::extended::{
    ExtendedHeader, HEADER_BYTES, MAX_CHUNK_BYTES, MAX_CHUNK_NUMBER, MAX_EXTENDED_BYTES,
};
#[cfg(any(feature = "codec", feature = "source", feature = "sink"))]
use super::header::DataRole;
use super::header::{DataType, ExtendedType, MESSAGE_TYPE, SpecRevision};
use super::objects::{
    Alert, BatteryStatus, BistMode, CountryCode, EnterUsb, EprEnterFailure, EprMode, EprModeAction,
    ExtendedAlert, Revision, alert,
};
use super::pdo::{
    APDO_EPR_AVS, APDO_MIN_VOLTAGE, APDO_PPS, APDO_SPR_AVS, AVS_CURRENT_15V, AVS_CURRENT_20V,
    BATTERY, BATTERY_POWER, EPR_AVS_MAX_VOLTAGE, FIXED, FIXED_CURRENT, FIXED_VOLTAGE, PPS_CURRENT,
    PPS_MAX_VOLTAGE, RANGE_MAX_VOLTAGE, RANGE_MIN_VOLTAGE, VARIABLE, type_of,
};
use super::rdo::Request;
use super::vdm::{Command, CommandType, IDENTITY_OBJECTS, VdmHeader};
use super::vdo::{CablePlugProductType, DfpProductType, EXIT_ALL_MODES, IdHeader, UfpProductType};
use super::{MAX_OBJECTS, Message, OBJECT_BYTES};
#[cfg(any(feature = "codec", feature = "source", feature = "sink"))]
use crate::codec::frame::Sop;
use crate::spec::{
    CURRENT_UNIT_10MA, CURRENT_UNIT_50MA, EPR_FIXED_VOLTAGES, EPR_MAX_PDP, FIXED_VOLTAGE_UNIT,
    MAX_CURRENT, MW_PER_W, POWER_UNIT_250MW, SPR_MAX_PDP, SPR_MAX_VOLTAGE, VSAFE_5V,
};

// The limits below are in the steps of their fields, so that the checks
// compare the fields as they are and divide nothing.

/// vSafe5V, the voltage of the first PDO of every capabilities message
/// (6.4.1.1), in the 50 mV units of a Fixed PDO.
const VSAFE5V_STEPS: u32 = VSAFE_5V.0 / FIXED_VOLTAGE_UNIT;
/// The highest voltage of a Fixed PDO in the SPR (6.4.1.1), 20 V, in 50 mV
/// units.
const SPR_MAX_VOLTAGE_STEPS: u32 = SPR_MAX_VOLTAGE.0 / FIXED_VOLTAGE_UNIT;
/// The voltages of the Fixed PDOs in the EPR part of EPR capabilities
/// (6.5.18): 28, 36 and 48 V in 50 mV units.
const EPR_FIXED_VOLTAGE_STEPS: [u32; 3] = [
    EPR_FIXED_VOLTAGES[0].0 / FIXED_VOLTAGE_UNIT,
    EPR_FIXED_VOLTAGES[1].0 / FIXED_VOLTAGE_UNIT,
    EPR_FIXED_VOLTAGES[2].0 / FIXED_VOLTAGE_UNIT,
];
/// The highest current a PDO may offer or ask for, 5 A, in the 10 mA units
/// of the Fixed, Variable and SPR AVS fields (Tables 6.8 to 6.12, 6.15).
const MAX_CURRENT_10MA: u32 = MAX_CURRENT.0 / CURRENT_UNIT_10MA;
/// 5 A in the 50 mA units of a PPS APDO (Tables 6.13, 6.14).
const MAX_CURRENT_50MA: u32 = MAX_CURRENT.0 / CURRENT_UNIT_50MA;
/// The highest power of a Battery PDO: 100 W, 400 units of 250 mW (Table
/// 6.11).
const MAX_BATTERY_POWER_250MW: u32 = SPR_MAX_PDP as u32 * MW_PER_W / POWER_UNIT_250MW;
/// The device flags of a Fixed PDO, bits 29..23: only the first PDO carries
/// them, they are reserved in the others (Table 6.10).
const FIXED_FLAGS: u32 = 0x3F80_0000;
/// Bit 21 of an RDO, reserved for every kind of PDO (Tables 6.19 to 6.22).
const RDO_RESERVED: u32 = 1 << 21;
/// The reserved bits of an RDO for a Fixed, Variable or Battery PDO: 21..20
/// (Tables 6.19, 6.20).
const RDO_RESERVED_FIXED: u32 = 0b11 << 20;
/// The reserved bits of an RDO for a PPS APDO: 21 and 8..7 (Table 6.21).
const RDO_RESERVED_PPS: u32 = RDO_RESERVED | 0b11 << 7;
/// The reserved bits of an RDO for an AVS APDO: those of PPS, and bits
/// 10..9 of the voltage, which make the 100 mV step (Table 6.22).
const RDO_RESERVED_AVS: u32 = RDO_RESERVED_PPS | 0b11 << 9;
/// Percent overload, bits 4..0 of a Peak Current of the SCEDB and of the Sink
/// Load Characteristics (Tables 6.50, 6.61).
const OVERLOAD_PERCENT: u16 = 0x1F;
/// The highest percent overload, in 10% steps: 26..31 is invalid.
const MAX_OVERLOAD: u16 = 25;
/// The bits 2..0 a byte of three flags has in the SCEDB and the SKEDB; bits
/// 7..3 are reserved (Tables 6.50, 6.61).
const THREE_FLAGS: u8 = 0b111;
/// The highest Touch Temp of an SCEDB: IEC 62368-1 TS2 (Table 6.50).
const MAX_SOURCE_TOUCH_TEMP: u8 = 2;
/// The highest Touch Temp of an SKEDB: IEC 62368-1 TS2 (Table 6.61).
const MAX_SINK_TOUCH_TEMP: u8 = 3;
/// Source Inputs bit 0 of an SCEDB: an external supply is present.
const EXTERNAL_SUPPLY: u8 = 1 << 0;
/// Source Inputs bit 1: the external supply is unconstrained, reserved
/// without bit 0.
const EXTERNAL_UNCONSTRAINED: u8 = 1 << 1;
/// The one SKEDB Version there is, 1.0 (Table 6.61).
const SKEDB_VERSION: u8 = 1;
/// The highest Load Step code of an SKEDB: 0b01, 500 mA/us (Table 6.61).
const MAX_LOAD_STEP: u8 = 0b01;
/// Sink Modes bits 7..6, which Table 6.61 does not define.
const SINK_MODES_UNDEFINED: u8 = 0b1100_0000;
/// The most batteries of each kind in a battery count nibble (Tables 6.50,
/// 6.61): 5..15 is invalid.
const MAX_BATTERIES: u8 = 4;
/// The highest Battery Cap Ref or Battery Status Ref: 0..3 fixed, 4..7 hot
/// swappable (Tables 6.53, 6.54).
const MAX_BATTERY_REF: u8 = 7;
/// Battery Type bit 0 of a BCDB: Invalid Battery Reference; bits 7..1 are
/// reserved (Table 6.55).
const INVALID_BATTERY_REF: u8 = 1;
/// The highest Object Position of Enter Mode and Attention: Active Modes 1
/// to 6, as Discover Modes lists them (6.4.12.2.2).
const MAX_MODE_POSITION: u8 = 6;

/// Whether `message` follows the spec as a sender has to; see the module
/// docs for what that covers.
pub(crate) fn message(message: &Message) -> bool {
    // The fields read from the header's bits here, rather than through
    // `Header::message_type`, which builds the type to be taken apart again.
    let header = message.header();
    // Not `SpecRevision::is_pd3`: a message to send may not carry the
    // reserved code (Table 6.2), while a port that receives one treats it as
    // 3.x.
    let pd3 = match header.spec_revision() {
        SpecRevision::V1 | SpecRevision::V2 => false,
        SpecRevision::V3 => true,
        SpecRevision::Reserved => return false,
    };
    let code = (header.bits() & MESSAGE_TYPE) as u8;
    let body = message.body();
    let objects = header.objects();
    if header.is_extended() {
        pd3 && body.len() == OBJECT_BYTES * objects && extended(ExtendedType::from_code(code), body)
    } else if objects == 0 {
        body.is_empty() && control(code, pd3)
    } else {
        let (objects_bytes, rest) = body.as_chunks::<OBJECT_BYTES>();
        rest.is_empty()
            && objects_bytes.len() == objects
            && data(DataType::from_code(code), pd3, objects_bytes)
    }
}

/// The data object in `bytes`, little-endian as on the wire.
#[inline(always)]
const fn object(bytes: &[u8; 4]) -> u32 {
    u32::from_le_bytes(*bytes)
}

/// Whether `message` may go out on `sop`: bit 5 of the header is reserved on
/// SOP' and SOP'' (Table 6.2).
#[cfg(any(feature = "codec", feature = "source", feature = "sink"))]
pub(crate) fn on_sop(message: &Message, sop: Sop) -> bool {
    sop == Sop::Sop || message.header().data_role() == DataRole::Ufp
}

/// Whether a control message type exists in its revision: codes 1..13 in PD
/// 2.0, 14..24 since PD 3.0 (Table 6.4).
const fn control(code: u8, pd3: bool) -> bool {
    match code {
        1..=13 => true,
        14..=24 => pd3,
        _ => false,
    }
}

/// Whether a data message has the objects of its type (Table 6.5, 6.4.1 to
/// 6.4.12). The types after Sink_Capabilities, but for Vendor_Defined, exist
/// since PD 3.0.
fn data(kind: DataType, pd3: bool, objects: &[[u8; 4]]) -> bool {
    let only = |check: fn(u32) -> bool| objects.len() == 1 && check(object(&objects[0]));
    match kind {
        DataType::SourceCapabilities => spr_capabilities(objects, &SOURCE_RESERVED),
        DataType::Request => only(|rdo| request(rdo, MAX_SPR_PDOS, RDO_RESERVED)),
        DataType::Bist => bist(objects, pd3),
        DataType::SinkCapabilities => spr_capabilities(objects, &SINK_RESERVED),
        DataType::BatteryStatus => pd3 && only(battery_status),
        DataType::Alert => pd3 && only(alert_object),
        DataType::GetCountryInfo => pd3 && only(country_code),
        DataType::EnterUsb => pd3 && only(|eudo| EnterUsb::from_bits(eudo).bits() == eudo),
        DataType::EprRequest => {
            pd3 && objects.len() == 2 && epr_request(object(&objects[0]), object(&objects[1]))
        }
        DataType::EprMode => pd3 && only(epr_mode),
        DataType::SourceInfo => {
            pd3 && objects.len() == 2 && source_info(object(&objects[0]), object(&objects[1]))
        }
        DataType::Revision => pd3 && only(|rmdo| Revision::from_bits(rmdo).bits() == rmdo),
        DataType::VendorDefined => vdm(objects),
        DataType::Other(_) => false,
    }
}

/// Where a PDO goes in capabilities (6.4.1.1, 6.5.18).
#[derive(Clone, Copy)]
struct Place {
    /// The rank of its type in the order: one of the `RANK_` constants.
    rank: u8,
    /// The voltage the PDOs of the rank are sorted by, lowest first; 0 for
    /// the AVS APDOs, of which there is one at most.
    voltage: u32,
    /// The Fixed PDO carries device flags, which only the first one may.
    flags: bool,
}

/// The ranks of the PDO types in the order of 6.4.1.1, then the EPR AVS
/// APDO of 6.5.18.
const RANK_FIXED: u8 = 0;
/// Battery PDOs, by Minimum Voltage.
const RANK_BATTERY: u8 = 1;
/// Variable PDOs, by Minimum Voltage.
const RANK_VARIABLE: u8 = 2;
/// The SPR AVS APDO.
const RANK_SPR_AVS: u8 = 3;
/// PPS APDOs, by Maximum Voltage.
const RANK_PPS: u8 = 4;
/// The EPR AVS APDO, only in the EPR part of EPR capabilities.
const RANK_EPR_AVS: u8 = 5;

/// The reserved bits of each PDO type, in one table for a source and one
/// for a sink: what `bits` writes as 0 and `from_bits` drops.
struct Reserved {
    /// Fixed: bit 22 of a source (Tables 6.8, 6.10), 22..20 of a sink
    /// (Table 6.9).
    fixed: u32,
    /// PPS: 26..25, 16 and 7 of a source (Table 6.13), 27..25, 16 and 7 of a
    /// sink (Table 6.14).
    pps: u32,
    /// SPR AVS: 25..20 of a source, 27..20 of a sink, whose Peak Current is
    /// reserved (Table 6.15).
    spr_avs: u32,
    /// EPR AVS: 16 of a source (Table 6.16), 27..26 and 16 of a sink (Table
    /// 6.17).
    epr_avs: u32,
}

/// The reserved bits of the source PDOs.
const SOURCE_RESERVED: Reserved = Reserved {
    fixed: 0x0040_0000,
    pps: 0x0601_0080,
    spr_avs: 0x03F0_0000,
    epr_avs: 0x0001_0000,
};

/// The reserved bits of the sink PDOs.
const SINK_RESERVED: Reserved = Reserved {
    fixed: 0x0070_0000,
    pps: 0x0E01_0080,
    spr_avs: 0x0FF0_0000,
    epr_avs: 0x0C01_0000,
};

/// The place of a PDO, read from its fields as they are: the voltages stay in
/// the units of their type, which is all the order of a type needs, and
/// nothing is divided (Tables 6.6 to 6.17). Source and sink PDOs have their
/// fields at the same places; only the reserved bits differ, which
/// `reserved` gives. Returns `None` if it is invalid: reserved bits set, APDO
/// type 0b11, a minimum above the maximum, or more than 5 A or 100 W.
#[inline(always)]
fn place(bits: u32, reserved: &Reserved) -> Option<Place> {
    let (rank, voltage, valid, reserved) = match type_of(bits) {
        (FIXED, _) => (
            RANK_FIXED,
            FIXED_VOLTAGE.steps(bits),
            FIXED_CURRENT.steps(bits) <= MAX_CURRENT_10MA,
            reserved.fixed,
        ),
        (BATTERY, _) => (
            RANK_BATTERY,
            RANGE_MIN_VOLTAGE.steps(bits),
            RANGE_MIN_VOLTAGE.steps(bits) <= RANGE_MAX_VOLTAGE.steps(bits)
                && BATTERY_POWER.steps(bits) <= MAX_BATTERY_POWER_250MW,
            0,
        ),
        // As Battery, Maximum Current where Battery has its power.
        (VARIABLE, _) => (
            RANK_VARIABLE,
            RANGE_MIN_VOLTAGE.steps(bits),
            RANGE_MIN_VOLTAGE.steps(bits) <= RANGE_MAX_VOLTAGE.steps(bits)
                && FIXED_CURRENT.steps(bits) <= MAX_CURRENT_10MA,
            0,
        ),
        (_, APDO_PPS) => (
            RANK_PPS,
            PPS_MAX_VOLTAGE.steps(bits),
            APDO_MIN_VOLTAGE.steps(bits) <= PPS_MAX_VOLTAGE.steps(bits)
                && PPS_CURRENT.steps(bits) <= MAX_CURRENT_50MA,
            reserved.pps,
        ),
        (_, APDO_EPR_AVS) => (
            RANK_EPR_AVS,
            0,
            APDO_MIN_VOLTAGE.steps(bits) <= EPR_AVS_MAX_VOLTAGE.steps(bits),
            reserved.epr_avs,
        ),
        (_, APDO_SPR_AVS) => (
            RANK_SPR_AVS,
            0,
            AVS_CURRENT_15V.steps(bits) <= MAX_CURRENT_10MA
                && AVS_CURRENT_20V.steps(bits) <= MAX_CURRENT_10MA,
            reserved.spr_avs,
        ),
        // APDO type 0b11 is Invalid (Table 6.7).
        _ => return None,
    };
    (valid && bits & reserved == 0).then_some(Place {
        rank,
        voltage,
        flags: rank == RANK_FIXED && bits & FIXED_FLAGS != 0,
    })
}

/// Whether `objects` are the 1 to 7 PDOs of Source_Capabilities or
/// Sink_Capabilities (6.4.1.1, 6.4.1.2).
fn spr_capabilities(objects: &[[u8; 4]], reserved: &Reserved) -> bool {
    !objects.is_empty() && objects.len() <= MAX_SPR_PDOS && spr_in_order(objects, reserved)
}

/// Whether `objects` are valid SPR PDOs in the order of 6.4.1.1: the vSafe5V
/// Fixed PDO first and alone with the device flags, the other Fixed PDOs up
/// to 20 V, then Battery, Variable, the SPR AVS APDO and PPS, each type
/// sorted by its voltage. No two Fixed or PPS PDOs share a voltage, and
/// there is one SPR AVS APDO at most.
fn spr_in_order(objects: &[[u8; 4]], reserved: &Reserved) -> bool {
    let mut last: Option<Place> = None;
    for bytes in objects {
        let bits = object(bytes);
        let Some(this) = place(bits, reserved) else {
            return false;
        };
        let fits = match last {
            None => this.rank == RANK_FIXED && this.voltage == VSAFE5V_STEPS,
            Some(last) => {
                !this.flags
                    && this.rank != RANK_EPR_AVS
                    && (this.rank != RANK_FIXED || this.voltage <= SPR_MAX_VOLTAGE_STEPS)
                    && follows(last, this)
            }
        };
        if !fits {
            return false;
        }
        last = Some(this);
    }
    true
}

/// Whether `this` may come right after `last`: a later rank, or the same one
/// at a higher voltage. Battery and Variable PDOs may share a Minimum Voltage.
fn follows(last: Place, this: Place) -> bool {
    let shared = matches!(this.rank, RANK_BATTERY | RANK_VARIABLE);
    last.rank < this.rank
        || (last.rank == this.rank
            && (last.voltage < this.voltage || (shared && last.voltage == this.voltage)))
}

/// Whether `data` is the data block of EPR_Source_Capabilities or
/// EPR_Sink_Capabilities (6.5.18, 6.5.19): 1 to 11 objects; the SPR PDOs as
/// in Source_Capabilities, then, if there are EPR PDOs, zeros up to position
/// 7 and from position 8 the EPR Fixed PDOs (28, 36 or 48 V, lowest first)
/// and one EPR AVS APDO at most, last.
fn epr_capabilities(data: &[u8], reserved: &Reserved) -> bool {
    let (chunks, rest) = data.as_chunks::<OBJECT_BYTES>();
    if !rest.is_empty() || chunks.is_empty() || chunks.len() > MAX_EPR_PDOS {
        return false;
    }
    if chunks.len() <= MAX_SPR_PDOS {
        return spr_in_order(chunks, reserved);
    }
    let (spr, epr) = chunks.split_at(MAX_SPR_PDOS);
    let used = spr
        .iter()
        .position(|bytes| object(bytes) == 0)
        .unwrap_or(MAX_SPR_PDOS);
    used > 0
        && spr[used..].iter().all(|bytes| object(bytes) == 0)
        && spr_in_order(&spr[..used], reserved)
        && epr_in_order(epr, reserved)
}

/// Whether `objects` are the EPR part of EPR capabilities: EPR Fixed PDOs at
/// 28, 36 or 48 V without device flags, lowest first, then one EPR AVS APDO
/// at most (6.5.18).
fn epr_in_order(objects: &[[u8; 4]], reserved: &Reserved) -> bool {
    let mut last: Option<Place> = None;
    for bytes in objects {
        let bits = object(bytes);
        let Some(this) = place(bits, reserved) else {
            return false;
        };
        let kind = match this.rank {
            RANK_FIXED => EPR_FIXED_VOLTAGE_STEPS.contains(&this.voltage) && !this.flags,
            RANK_EPR_AVS => true,
            _ => false,
        };
        if !kind || last.is_some_and(|last| !follows(last, this)) {
            return false;
        }
        last = Some(this);
    }
    true
}

/// Whether an RDO points at a position from 1 to `max` and has the bits of
/// `reserved` at 0 (6.4.2.1.5, Tables 6.19 to 6.22).
const fn request(rdo: u32, max: usize, reserved: u32) -> bool {
    let position = Request::position_of(rdo) as usize;
    position >= 1 && position <= max && rdo & reserved == 0
}

/// Whether an EPR_Request is an RDO and the copy of a valid source PDO, with
/// the reserved bits of the RDO for that kind of PDO at 0 (6.4.8, Figure
/// 6.3).
fn epr_request(rdo: u32, pdo: u32) -> bool {
    if place(pdo, &SOURCE_RESERVED).is_none() {
        return false;
    }
    let reserved = match type_of(pdo) {
        (FIXED | BATTERY | VARIABLE, _) => RDO_RESERVED_FIXED,
        (_, APDO_PPS) => RDO_RESERVED_PPS,
        _ => RDO_RESERVED_AVS,
    };
    request(rdo, MAX_EPR_PDOS, reserved)
}

/// Whether a BIST message has the objects of its mode (6.4.3, Table 6.23):
/// Carrier Mode and the Shared Test Modes the BIST Data Object alone, Test
/// Data 7 objects. The Shared Test Modes exist since PD 3.0.
fn bist(objects: &[[u8; 4]], pd3: bool) -> bool {
    let Some(bdo) = objects.first().map(object) else {
        return false;
    };
    let mode = BistMode::from_bits(bdo);
    if mode.bits() != bdo {
        return false;
    }
    match mode {
        BistMode::CarrierMode => objects.len() == 1,
        BistMode::TestData => objects.len() == MAX_OBJECTS,
        BistMode::SharedTestModeEntry | BistMode::SharedTestModeExit => pd3 && objects.len() == 1,
        BistMode::Other(_) => false,
    }
}

/// Whether a BSDO has its reserved bits at 0 and, with a battery present, a
/// valid Battery Charging Status (Table 6.24).
fn battery_status(bsdo: u32) -> bool {
    let status = BatteryStatus::from_bits(bsdo);
    status.bits() == bsdo && (!status.present || status.charging.is_some())
}

/// Whether an ADO has its reserved bits at 0, the battery fields only with
/// Battery Status Change Event, and a named Extended Alert Event Type only
/// with Extended Alert Event (Table 6.25).
fn alert_object(ado: u32) -> bool {
    let alert = Alert::from_bits(ado);
    let batteries = alert.type_of_alert & alert::BATTERY_STATUS_CHANGE != 0
        || (alert.fixed_batteries == 0 && alert.hot_swappable_batteries == 0);
    let extended = if alert.type_of_alert & alert::EXTENDED_ALERT_EVENT != 0 {
        !matches!(alert.extended_alert(), ExtendedAlert::Other(_))
    } else {
        alert.extended_alert_type == 0
    };
    alert.bits() == ado && batteries && extended
}

/// Whether a CCDO has its reserved bits at 0 and two capital letters, an ISO
/// 3166 alpha-2 code (Table 6.26).
fn country_code(ccdo: u32) -> bool {
    let code = CountryCode::from_bits(ccdo);
    code.bits() == ccdo && letters(&code.0)
}

/// Whether every byte is a capital letter, as in an ISO 3166 alpha-2 code.
fn letters(code: &[u8]) -> bool {
    code.iter().all(u8::is_ascii_uppercase)
}

/// Whether an EPRMDO has a named Action and the Data of it: the PDP for
/// Enter, a named failure for Enter Failed, 0 for the others (Table 6.28).
fn epr_mode(eprmdo: u32) -> bool {
    let mode = EprMode::from_bits(eprmdo);
    let data = match mode.action {
        EprModeAction::Enter => true,
        EprModeAction::EnterFailed => !matches!(
            EprEnterFailure::from_code(mode.data),
            EprEnterFailure::Other(_)
        ),
        EprModeAction::EnterAcknowledged | EprModeAction::EnterSucceeded | EprModeAction::Exit => {
            mode.data == 0
        }
        EprModeAction::Other(_) => false,
    };
    mode.bits() == eprmdo && data
}

/// Whether SIDO1 and SIDO2 have their reserved bits at 0 and the same Port
/// Type, which is managed (0) for a DPS port (Tables 6.29, 6.30).
fn source_info(sido1: u32, sido2: u32) -> bool {
    /// Port Type, bit 31 of SIDO1 and SIDO2: 1 is guaranteed.
    const GUARANTEED: u32 = 1 << 31;
    /// DPS Port, bit 30 of SIDO2.
    const DPS: u32 = 1 << 30;
    /// The reserved bits of SIDO1, 30..24 (Table 6.29).
    const SIDO1_RESERVED: u32 = 0x7F00_0000;
    /// The reserved bits of SIDO2, 29..18 (Table 6.30).
    const SIDO2_RESERVED: u32 = 0x3FFC_0000;
    sido1 & SIDO1_RESERVED == 0
        && sido2 & SIDO2_RESERVED == 0
        && sido1 & GUARANTEED == sido2 & GUARANTEED
        && !(sido2 & DPS != 0 && sido2 & GUARANTEED != 0)
}

/// Whether a Vendor_Defined message has a valid VDM Header (Tables 6.32,
/// 6.33) and, for the Structured commands of this spec, the objects they
/// carry: a request of Discover Identity, SVIDs or Modes and a NAK or BUSY
/// are the header alone, a Discover Identity ACK has at least the ID Header,
/// Cert Stat and Product VDOs.
fn vdm(objects: &[[u8; 4]]) -> bool {
    let Some(first) = objects.first().map(object) else {
        return false;
    };
    let header = VdmHeader::from_bits(first);
    if header.bits() != first {
        return false;
    }
    let VdmHeader::Structured(vdm) = header else {
        return true;
    };
    let code = vdm.command.code();
    let svid_specific = vdm.command.is_svid_specific();
    let answer = matches!(vdm.command_type, CommandType::Nak | CommandType::Busy);
    // Major 0b00 is 1.0, which has minor 0b00; major 0b01 is 2.x, minor
    // 0b00 or 0b01. The SVID defines the minor of its own commands.
    let version = match vdm.version.major {
        0b00 => svid_specific || vdm.version.minor == 0b00,
        0b01 => svid_specific || vdm.version.minor <= 0b01,
        _ => false,
    };
    // 7..15 are invalid; a NAK answers them with the command it got.
    let command = match code {
        0 => false,
        7..=15 => vdm.command_type == CommandType::Nak,
        _ => true,
    };
    // Enter Mode, Exit Mode and Attention point at a mode, 1..6, Exit Mode
    // also at all of them; the others have 0. A NAK or BUSY may have 0.
    let position = vdm.object_position;
    let positioned = match vdm.command {
        _ if svid_specific => true,
        Command::EnterMode | Command::Attention => (1..=MAX_MODE_POSITION).contains(&position),
        Command::ExitMode => {
            (1..=MAX_MODE_POSITION).contains(&position) || position == EXIT_ALL_MODES
        }
        _ => position == 0,
    } || (answer && position == 0);
    let count = match (vdm.command, vdm.command_type) {
        _ if answer => objects.len() == 1,
        (Command::DiscoverIdentity, CommandType::Ack) => {
            objects.len() >= IDENTITY_OBJECTS && id_header(object(&objects[1]), vdm.version.major)
        }
        (
            Command::DiscoverIdentity | Command::DiscoverSvids | Command::DiscoverModes,
            CommandType::Request,
        ) => objects.len() == 1,
        _ => true,
    };
    vdm.svid != 0 && version && command && positioned && count
}

/// Whether an ID Header VDO has its reserved bits at 0, named product types
/// and a valid connector type (Table 6.34): 0b01 is invalid, 0b00 the
/// deprecated "unknown", the only one Structured VDM 1.0 has. The UFP field
/// holds a cable plug's type from SOP', so either table names it.
fn id_header(bits: u32, major: u8) -> bool {
    /// Connector Type 0b01, which "Shall Not be used".
    const INVALID_CONNECTOR: u8 = 0b01;
    let header = IdHeader::from_bits(bits);
    let ufp = !matches!(header.ufp_product_type(), UfpProductType::Other(_))
        || !matches!(
            header.cable_plug_product_type(),
            CablePlugProductType::Other(_)
        );
    let dfp = !matches!(header.dfp_product_type, DfpProductType::Other(_));
    let connector = match major {
        0b00 => header.connector.code() == 0,
        _ => header.connector.code() != INVALID_CONNECTOR,
    };
    header.bits() == bits && ufp && dfp && connector
}

/// Whether the body of an extended message is a valid chunk or chunk request
/// (6.5.1, Table 6.48); a chunk that carries the whole data block is also
/// checked as that block (`block`).
fn extended(kind: ExtendedType, body: &[u8]) -> bool {
    let Some((raw, rest)) = body.split_first_chunk::<HEADER_BYTES>() else {
        return false;
    };
    let raw = u16::from_le_bytes(*raw);
    let header = ExtendedHeader::from_bits(raw);
    if matches!(kind, ExtendedType::Other(_))
        || header.bits() != raw
        || !header.chunked
        || header.chunk_number > MAX_CHUNK_NUMBER
    {
        return false;
    }
    let size = usize::from(header.data_size);
    if header.request_chunk {
        return size == 0 && rest.len() == 2 && rest.iter().all(|&b| b == 0);
    }
    let start = usize::from(header.chunk_number) * MAX_CHUNK_BYTES;
    if size > MAX_EXTENDED_BYTES || (header.chunk_number > 0 && start >= size) {
        return false;
    }
    let bytes = (size - start.min(size)).min(MAX_CHUNK_BYTES);
    let padded = (HEADER_BYTES + bytes).div_ceil(4) * 4;
    if body.len() != padded || rest[bytes..].iter().any(|&b| b != 0) {
        return false;
    }
    if size <= MAX_CHUNK_BYTES {
        block(kind, &rest[..bytes])
    } else {
        long_block(kind, size)
    }
}

/// Whether `bytes`, a message from its header on, is a valid Unchunked
/// Extended Message (6.5.1, Tables 6.48 and 6.49): a named extended type in
/// PD 3.x, Number of Data Objects 0 (reserved when unchunked), Chunked,
/// Chunk Number and Request Chunk 0, reserved bit 9 clear, a Data Size of up
/// to 260 that is the length of the data, and that data a valid block.
#[cfg(feature = "raw")]
pub(crate) fn unchunked(bytes: &[u8]) -> bool {
    let Some((header, body)) = bytes.split_first_chunk::<2>() else {
        return false;
    };
    let header = super::header::Header::from_bits(u16::from_le_bytes(*header));
    let super::header::MessageType::Extended(kind) = header.message_type() else {
        return false;
    };
    let Some((raw, data)) = body.split_first_chunk::<HEADER_BYTES>() else {
        return false;
    };
    let raw = u16::from_le_bytes(*raw);
    let extended = ExtendedHeader::from_bits(raw);
    matches!(header.spec_revision(), SpecRevision::V3)
        && header.objects() == 0
        && extended.bits() == raw
        && !extended.chunked
        && extended.chunk_number == 0
        && !extended.request_chunk
        && usize::from(extended.data_size) == data.len()
        && data.len() <= MAX_EXTENDED_BYTES
        && block(kind, data)
}

/// Whether `data` is a valid data block of `kind` (6.5.2 to 6.5.20).
pub(crate) fn block(kind: ExtendedType, data: &[u8]) -> bool {
    match kind {
        ExtendedType::SourceCapabilitiesExtended => source_capabilities_extended(data),
        ExtendedType::Status => match data.len() {
            CableStatus::LEN => CableStatus::parse(data).bytes() == *data,
            _ => status(data),
        },
        ExtendedType::GetBatteryCap | ExtendedType::GetBatteryStatus => {
            matches!(data, [0..=MAX_BATTERY_REF])
        }
        ExtendedType::BatteryCapabilities => {
            data.len() == BatteryCapabilities::LEN
                && BatteryCapabilities::parse(data).battery_type & !INVALID_BATTERY_REF == 0
        }
        ExtendedType::GetManufacturerInfo => matches!(data, [0, 0] | [1, 0..=MAX_BATTERY_REF]),
        ExtendedType::ManufacturerInfo => manufacturer_info(data),
        ExtendedType::SecurityRequest
        | ExtendedType::SecurityResponse
        | ExtendedType::FirmwareUpdateRequest
        | ExtendedType::FirmwareUpdateResponse => data.len() <= MAX_EXTENDED_BYTES,
        ExtendedType::PpsStatus => {
            data.len() == PpsStatus::LEN && PpsStatus::parse(data).bytes() == *data
        }
        ExtendedType::CountryInfo => {
            data.len() >= 4
                && data.len() <= MAX_EXTENDED_BYTES
                && letters(&data[..2])
                && data[2..4] == [0, 0]
        }
        ExtendedType::CountryCodes => country_codes(data),
        ExtendedType::SinkCapabilitiesExtended => sink_capabilities_extended(data),
        ExtendedType::ExtendedControl => matches!(data, [1..=4, 0]),
        ExtendedType::EprSourceCapabilities => epr_capabilities(data, &SOURCE_RESERVED),
        ExtendedType::EprSinkCapabilities => epr_capabilities(data, &SINK_RESERVED),
        ExtendedType::VendorDefinedExtended => {
            let Some(head) = data.first_chunk::<{ VendorDefinedExtended::LEN }>() else {
                return false;
            };
            let vdem = VendorDefinedExtended::parse(head);
            data.len() <= MAX_EXTENDED_BYTES && vdem.svid != 0 && vdem.bytes() == *head
        }
        ExtendedType::Other(_) => false,
    }
}

/// Whether a data block of `kind` may be `size` bytes long, more than one
/// chunk holds: only the blocks of variable length (6.5.9 to 6.5.12, 6.5.14,
/// 6.5.15, 6.5.18 to 6.5.20).
fn long_block(kind: ExtendedType, size: usize) -> bool {
    match kind {
        ExtendedType::SecurityRequest
        | ExtendedType::SecurityResponse
        | ExtendedType::FirmwareUpdateRequest
        | ExtendedType::FirmwareUpdateResponse
        | ExtendedType::CountryInfo
        | ExtendedType::CountryCodes
        | ExtendedType::VendorDefinedExtended => true,
        ExtendedType::EprSourceCapabilities | ExtendedType::EprSinkCapabilities => {
            size.is_multiple_of(OBJECT_BYTES) && size <= OBJECT_BYTES * MAX_EPR_PDOS
        }
        _ => false,
    }
}

/// Whether `data` is an SCEDB (Table 6.50) with its reserved bits at 0 and
/// no invalid values.
fn source_capabilities_extended(data: &[u8]) -> bool {
    if data.len() != SourceCapabilitiesExtended::LEN {
        return false;
    }
    let scedb = SourceCapabilitiesExtended::parse(data);
    let inputs = scedb.source_inputs;
    scedb.voltage_regulation & !THREE_FLAGS == 0
        && scedb.compliance & !THREE_FLAGS == 0
        && scedb.touch_current & !THREE_FLAGS == 0
        && scedb
            .peak_current
            .iter()
            .all(|peak| peak & OVERLOAD_PERCENT <= MAX_OVERLOAD)
        && scedb.touch_temp <= MAX_SOURCE_TOUCH_TEMP
        && inputs & !THREE_FLAGS == 0
        && (inputs & EXTERNAL_SUPPLY != 0 || inputs & EXTERNAL_UNCONSTRAINED == 0)
        && battery_counts(scedb.batteries)
        && scedb.spr_pdp <= SPR_MAX_PDP
        && scedb.epr_pdp <= EPR_MAX_PDP
}

/// Whether `data` is an SDB (Table 6.51) with its reserved bits at 0 and no
/// invalid codes.
fn status(data: &[u8]) -> bool {
    let [_, input, _, events, temperature, power, state] = data else {
        return false;
    };
    input & 0b1110_0001 == 0
        && input >> 1 & 0b11 != 0b10
        && events & 0b1110_0001 == 0
        && temperature & 0b1111_1001 == 0
        && power & 0b1100_0001 == 0
        && state & 0b111 != 0b111
        && state >> 3 & 0b111 <= 3
        && state & 0b1100_0000 == 0
}

/// Whether `data` is a Manufacturer_Info block (Table 6.57): VID, PID and a
/// string of 0 to 21 printable ASCII characters with its null.
fn manufacturer_info(data: &[u8]) -> bool {
    let Some((&0, head)) = data.split_last() else {
        return false;
    };
    let Some(text) = head.get(ManufacturerInfo::IDS_LEN..) else {
        return false;
    };
    text.len() <= MAX_MANUFACTURER_STRING && text.iter().all(|&b| (b' '..=b'~').contains(&b))
}

/// Whether `data` is a Country_Codes block (Table 6.60): Length, a reserved
/// byte of 0, and that many country codes, at least one.
fn country_codes(data: &[u8]) -> bool {
    let [count, 0, codes @ ..] = data else {
        return false;
    };
    *count > 0 && codes.len() == 2 * usize::from(*count) && letters(codes)
}

/// Whether `data` is an SKEDB (Table 6.61): version 1, reserved bits at 0,
/// no invalid values.
fn sink_capabilities_extended(data: &[u8]) -> bool {
    if data.len() != SinkCapabilitiesExtended::LEN {
        return false;
    }
    let skedb = SinkCapabilitiesExtended::parse(data);
    let spr = [
        skedb.spr_minimum_pdp,
        skedb.spr_operational_pdp,
        skedb.spr_maximum_pdp,
    ];
    let epr = [
        skedb.epr_minimum_pdp,
        skedb.epr_operational_pdp,
        skedb.epr_maximum_pdp,
    ];
    skedb.version == SKEDB_VERSION
        && skedb.load_step <= MAX_LOAD_STEP
        && skedb.load_characteristics & OVERLOAD_PERCENT <= MAX_OVERLOAD
        && skedb.compliance & !THREE_FLAGS == 0
        && skedb.touch_temp <= MAX_SINK_TOUCH_TEMP
        && battery_counts(skedb.battery_info)
        && skedb.sink_modes & SINK_MODES_UNDEFINED == 0
        && spr.iter().all(|&pdp| pdp <= SPR_MAX_PDP)
        && epr.iter().all(|&pdp| pdp <= EPR_MAX_PDP)
}

/// Whether a battery count byte has 0 to 4 fixed batteries in bits 3..0 and
/// 0 to 4 hot swappable ones in bits 7..4 (Tables 6.50, 6.61).
const fn battery_counts(byte: u8) -> bool {
    byte & 0x0F <= MAX_BATTERIES && byte >> 4 <= MAX_BATTERIES
}
