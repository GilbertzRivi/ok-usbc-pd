//! The check of the builders, `to_packet` and the sends (`Message::is_valid`)
//! against PD 3.2 6.2 to 6.5: what a sender may put on the line. Each test
//! names the section or table of the rule.

use ok_usbc_pd::codec::frame::Sop;
use ok_usbc_pd::message::Message;
use ok_usbc_pd::message::blocks::{ExtendedControl, ExtendedControlType, epr_capabilities};
use ok_usbc_pd::message::extended::MAX_CHUNK_BYTES;
use ok_usbc_pd::message::header::{
    ControlType, DataType, ExtendedType, Header, MessageType, Sender, SpecRevision,
};
use ok_usbc_pd::message::objects::{
    Alert, BistMode, CountryCode, EprMode, EprModeAction, Revision, SourceInfo, alert,
};
use ok_usbc_pd::message::pdo::{EprAvs, FixedSupply, Pps, SourcePdo, SprAvs};
use ok_usbc_pd::message::rdo::{Request, RequestedPower};
use ok_usbc_pd::message::vdm::{Command, CommandType, PD_SID, SvdmVersion, VdmHeader};
use ok_usbc_pd::units::{Milliamps, Millivolts, Milliwatts};

const SOURCE: Sender = Sender::SOURCE_DFP;
const V3: SpecRevision = SpecRevision::V3;

/// A Fixed source PDO at `voltage` mV and `current` mA, without device flags.
fn fixed(voltage: u32, current: u32) -> SourcePdo {
    SourcePdo::Fixed(FixedSupply {
        voltage: Millivolts(voltage),
        max_current: Milliamps(current),
        dual_role_power: false,
        usb_suspend_supported: false,
        unconstrained_power: false,
        usb_communications_capable: false,
        dual_role_data: false,
        unchunked_extended_messages: false,
        epr_capable: false,
        peak_current: 0,
    })
}

/// A PPS APDO from `min` to `max` mV at 3 A.
fn pps(min: u32, max: u32) -> SourcePdo {
    SourcePdo::Pps(Pps {
        min_voltage: Millivolts(min),
        max_voltage: Millivolts(max),
        max_current: Milliamps(3000),
        power_limited: false,
    })
}

/// The SPR AVS APDO at 3 A.
fn spr_avs() -> SourcePdo {
    SourcePdo::SprAvs(SprAvs {
        max_current_15v: Milliamps(3000),
        max_current_20v: Milliamps(3000),
        peak_current: 0,
    })
}

/// The data objects of `pdos`.
fn bits(pdos: &[SourcePdo]) -> Vec<u32> {
    pdos.iter().map(|pdo| pdo.bits()).collect()
}

#[test]
fn table_6_2_reserved_revision_is_invalid() {
    assert!(Message::control(ControlType::Accept, SOURCE, V3).is_some());
    assert!(Message::control(ControlType::Accept, SOURCE, SpecRevision::Reserved).is_none());
    assert!(Message::not_supported(SOURCE, SpecRevision::Reserved).is_none());
    // The unchecked builder of `raw` builds it all the same.
    let message = Message::control_unchecked(ControlType::Accept, SOURCE, SpecRevision::Reserved);
    assert!(!message.is_valid());
}

#[test]
fn table_6_4_types_without_a_name_or_revision_are_invalid() {
    assert!(Message::control(ControlType::Other(0), SOURCE, V3).is_none());
    assert!(Message::control(ControlType::Other(25), SOURCE, V3).is_none());
    // Not_Supported (16) and the other codes from 14 on exist since PD 3.0.
    assert!(Message::control(ControlType::NotSupported, SOURCE, SpecRevision::V2).is_none());
    assert!(Message::control(ControlType::SoftReset, SOURCE, SpecRevision::V2).is_some());
}

#[test]
fn table_6_5_data_types_need_their_revision() {
    let revision = Revision::IMPLEMENTED;
    assert!(revision.message(SOURCE, V3).is_some());
    assert!(revision.message(SOURCE, SpecRevision::V2).is_none());
    assert!(Message::data(DataType::Other(13), SOURCE, V3, &[0]).is_none());
}

#[test]
fn table_6_47_extended_messages_need_pd_3() {
    let block = ExtendedControl::new(ExtendedControlType::EprKeepAlive);
    assert!(block.message(SOURCE, V3).is_some());
    assert!(block.message(SOURCE, SpecRevision::V2).is_none());
    assert!(Message::extended(ExtendedType::Other(0), SOURCE, V3, &[]).is_none());
}

#[test]
fn table_6_63_extended_control_type_and_data() {
    let keep_alive = ExtendedControl::new(ExtendedControlType::EprKeepAlive);
    assert!(keep_alive.message(SOURCE, V3).is_some());
    // Data is 0 for every valid type; type 0 and 5..255 are invalid.
    let data = ExtendedControl {
        data: 1,
        ..keep_alive
    };
    assert!(data.message(SOURCE, V3).is_none());
    assert!(
        ExtendedControl::new(ExtendedControlType::Other(5))
            .message(SOURCE, V3)
            .is_none()
    );
}

#[test]
fn section_6_4_1_1_source_capabilities_order() {
    let five = fixed(5000, 3000);
    let ordered = [
        five,
        fixed(9000, 3000),
        fixed(20_000, 3000),
        spr_avs(),
        pps(5000, 21_000),
    ];
    assert!(Message::source_capabilities(&ordered, SOURCE, V3).is_some());
    // "The vSafe5V Fixed Supply PDO Shall always be the first PDO."
    assert!(Message::source_capabilities(&[fixed(9000, 3000), five], SOURCE, V3).is_none());
    // Fixed PDOs lowest voltage first, no two at one voltage.
    let swapped = [five, fixed(20_000, 3000), fixed(9000, 3000)];
    assert!(Message::source_capabilities(&swapped, SOURCE, V3).is_none());
    let twice = [five, fixed(9000, 3000), fixed(9000, 2000)];
    assert!(Message::source_capabilities(&twice, SOURCE, V3).is_none());
    // The SPR AVS APDO comes before the PPS APDOs.
    let pps_first = [five, pps(5000, 21_000), spr_avs()];
    assert!(Message::source_capabilities(&pps_first, SOURCE, V3).is_none());
    // At most 7, at least 1.
    assert!(Message::source_capabilities(&[], SOURCE, V3).is_none());
    // No EPR AVS APDO in the SPR caps (6.5.18).
    let epr = SourcePdo::EprAvs(EprAvs {
        min_voltage: Millivolts(15_000),
        max_voltage: Millivolts(48_000),
        pdp: Milliwatts(240_000),
        peak_current: 0,
    });
    assert!(Message::source_capabilities(&[five, epr], SOURCE, V3).is_none());
}

#[test]
fn table_6_10_device_flags_only_in_the_first_fixed_pdo() {
    let SourcePdo::Fixed(nine) = fixed(9000, 3000) else {
        unreachable!()
    };
    let flagged = SourcePdo::Fixed(FixedSupply {
        dual_role_power: true,
        ..nine
    });
    let SourcePdo::Fixed(five) = fixed(5000, 3000) else {
        unreachable!()
    };
    let first = SourcePdo::Fixed(FixedSupply {
        dual_role_power: true,
        ..five
    });
    assert!(Message::source_capabilities(&[first, fixed(9000, 3000)], SOURCE, V3).is_some());
    assert!(Message::source_capabilities(&[fixed(5000, 3000), flagged], SOURCE, V3).is_none());
}

#[test]
fn table_6_9_a_value_that_does_not_fit_its_field_is_rejected_not_capped() {
    // 60 V does not fit the 10 bits of 50 mV (51.15 V at most): no PDO at all,
    // rather than a capped or wrapped one.
    let sixty = fixed(60_000, 3000);
    assert!(Message::source_capabilities(&[fixed(5000, 3000), sixty], SOURCE, V3).is_none());
    // 5.01 V is off the 50 mV step.
    assert!(Message::source_capabilities(&[fixed(5010, 3000)], SOURCE, V3).is_none());
    // 6 A is past the 5 A of the field's range.
    assert!(Message::source_capabilities(&[fixed(5000, 6000)], SOURCE, V3).is_none());
    // `data` checks the bits as they are; those of a valid PDO pass.
    let valid = Message::data(
        DataType::SourceCapabilities,
        SOURCE,
        V3,
        &bits(&[fixed(5000, 3000)]),
    );
    assert!(valid.is_some());
}

#[test]
fn section_6_5_18_epr_capabilities_block() {
    let spr = bits(&[fixed(5000, 5000), fixed(20_000, 5000)]);
    let avs = SourcePdo::EprAvs(EprAvs {
        min_voltage: Millivolts(15_000),
        max_voltage: Millivolts(48_000),
        pdp: Milliwatts(240_000),
        peak_current: 0,
    });
    let epr = bits(&[fixed(28_000, 5000), fixed(48_000, 5000), avs]);
    let block = epr_capabilities(&spr, &epr);
    let kind = ExtendedType::EprSourceCapabilities;
    for number in 0..2 {
        assert!(Message::extended_chunk(kind, SOURCE, V3, &block, number).is_some());
    }
    // An EPR Fixed PDO at a voltage other than 28, 36 or 48 V.
    let odd = epr_capabilities(&spr, &bits(&[fixed(30_000, 5000)]));
    assert!(Message::extended_chunk(kind, SOURCE, V3, &odd, 0).is_none());
    // The EPR AVS APDO comes last.
    let avs_first = epr_capabilities(&spr, &bits(&[avs, fixed(28_000, 5000)]));
    assert!(Message::extended_chunk(kind, SOURCE, V3, &avs_first, 0).is_none());
}

#[test]
fn section_6_4_2_1_5_request_object_position() {
    let power = RequestedPower::Fixed {
        operating: Milliamps(1000),
        max_operating: Milliamps(1000),
    };
    assert!(Request::new(1, power, 0).message(SOURCE, V3).is_some());
    assert!(Request::new(7, power, 0).message(SOURCE, V3).is_some());
    // 0 points at no PDO; 8..11 only in an EPR_Request.
    assert!(Request::new(0, power, 0).message(SOURCE, V3).is_none());
    assert!(Request::new(8, power, 0).message(SOURCE, V3).is_none());
    let pdo = fixed(28_000, 5000);
    let epr = Request::new(8, power, Request::EPR_CAPABLE);
    assert!(Message::epr_request_message(&epr, pdo, SOURCE, V3).is_some());
    assert!(Message::epr_request_message(&Request::new(12, power, 0), pdo, SOURCE, V3).is_none());
}

#[test]
fn table_6_22_avs_rdo_bits_10_9_in_an_epr_request() {
    // Against an AVS copy bits 10..9 of the voltage are reserved; `new`
    // writes them as 0, a raw RDO with them set is invalid.
    let avs = SourcePdo::EprAvs(EprAvs {
        min_voltage: Millivolts(15_000),
        max_voltage: Millivolts(48_000),
        pdp: Milliwatts(240_000),
        peak_current: 0,
    });
    let power = RequestedPower::Avs {
        voltage: Millivolts(30_000),
        current: Milliamps(1000),
    };
    let rdo = Request::new(9, power, 0).bits();
    assert!(Message::data(DataType::EprRequest, SOURCE, V3, &[rdo, avs.bits()]).is_some());
    let off_step = rdo | 0b10 << 9;
    assert!(Message::data(DataType::EprRequest, SOURCE, V3, &[off_step, avs.bits()]).is_none());
}

/// Table 6.23: the BIST Shared Test Modes carry the BDO alone and exist since
/// PD 3.0.
#[test]
fn table_6_23_bist_shared_test_modes_since_pd_3_0() {
    for mode in [BistMode::SharedTestModeEntry, BistMode::SharedTestModeExit] {
        assert!(Message::data(DataType::Bist, SOURCE, V3, &[mode.bits()]).is_some());
        assert!(Message::data(DataType::Bist, SOURCE, SpecRevision::V2, &[mode.bits()]).is_none());
        assert!(Message::data(DataType::Bist, SOURCE, V3, &[mode.bits(), 0]).is_none());
    }
}

/// Table 6.24: a BSDO has its reserved bits at 0 and, with a battery
/// present, a valid Battery Charging Status (not 11b); Battery_Status exists
/// since PD 3.0.
#[test]
fn table_6_24_battery_status_object() {
    let present = 1 << 9;
    let discharging = 0b01 << 10;
    let bsdo = 0x0100 << 16 | present | discharging;
    assert!(Message::data(DataType::BatteryStatus, SOURCE, V3, &[bsdo]).is_some());
    assert!(Message::data(DataType::BatteryStatus, SOURCE, SpecRevision::V2, &[bsdo]).is_none());
    let invalid_charging = 0x0100 << 16 | present | 0b11 << 10;
    assert!(Message::data(DataType::BatteryStatus, SOURCE, V3, &[invalid_charging]).is_none());
    assert!(Message::data(DataType::BatteryStatus, SOURCE, V3, &[bsdo | 1]).is_none());
}

/// Table 6.27: an EUDO has its reserved bit 31 at 0; Enter_USB exists since
/// PD 3.0.
#[test]
fn table_6_27_enter_usb_object() {
    assert!(Message::data(DataType::EnterUsb, SOURCE, V3, &[0]).is_some());
    assert!(Message::data(DataType::EnterUsb, SOURCE, SpecRevision::V2, &[0]).is_none());
    assert!(Message::data(DataType::EnterUsb, SOURCE, V3, &[1 << 31]).is_none());
}

/// Tables 6.55, 6.58, 6.59, 6.60, 6.64: the data blocks the engines do not
/// build are checked too: their length, reserved bits and letters.
#[test]
fn tables_6_55_to_6_64_data_blocks() {
    let block = |kind, data: &[u8]| Message::extended(kind, SOURCE, V3, data).is_some();
    // Battery Capability Data Block: 9 bytes, Battery Type bits 7..1
    // reserved.
    assert!(block(ExtendedType::BatteryCapabilities, &[0; 9]));
    assert!(block(
        ExtendedType::BatteryCapabilities,
        &[0, 0, 0, 0, 0, 0, 0, 0, 1]
    ));
    assert!(!block(
        ExtendedType::BatteryCapabilities,
        &[0, 0, 0, 0, 0, 0, 0, 0, 2]
    ));
    assert!(!block(ExtendedType::BatteryCapabilities, &[0; 8]));
    // PPS Status Data Block: 4 bytes, bit 0 and bits 7..4 of the Real Time
    // Flags reserved.
    assert!(block(ExtendedType::PpsStatus, &[0xFF, 0xFF, 0xFF, 0b0010]));
    assert!(!block(ExtendedType::PpsStatus, &[0xFF, 0xFF, 0xFF, 0b0001]));
    assert!(!block(ExtendedType::PpsStatus, &[0xFF, 0xFF, 0xFF]));
    // Country Info Data Block: two capital letters, two reserved bytes, the
    // country's data.
    assert!(block(ExtendedType::CountryInfo, b"US\0\0"));
    assert!(block(ExtendedType::CountryInfo, b"US\0\0data"));
    assert!(!block(ExtendedType::CountryInfo, b"us\0\0"));
    assert!(!block(ExtendedType::CountryInfo, b"US\x01\0"));
    assert!(!block(ExtendedType::CountryInfo, b"US\0"));
    // Country Codes Data Block: Length, a reserved byte, that many codes.
    assert!(block(ExtendedType::CountryCodes, b"\x02\0DEPL"));
    assert!(!block(ExtendedType::CountryCodes, b"\x00\0"));
    assert!(!block(ExtendedType::CountryCodes, b"\x02\0DE"));
    assert!(!block(ExtendedType::CountryCodes, b"\x01\x01DE"));
    // Vendor_Defined_Extended: an SVID other than 0, bit 15 of the command
    // reserved, then the vendor's bytes.
    assert!(block(
        ExtendedType::VendorDefinedExtended,
        &[0x34, 0x12, 0, 0, 7]
    ));
    assert!(!block(ExtendedType::VendorDefinedExtended, &[0, 0, 0, 0]));
    assert!(!block(
        ExtendedType::VendorDefinedExtended,
        &[0x34, 0x12, 0, 0x80]
    ));
    assert!(!block(
        ExtendedType::VendorDefinedExtended,
        &[0x34, 0x12, 0]
    ));
    // A message type without a name is no valid message.
    assert!(!block(ExtendedType::Other(0x1F), &[]));
}

#[test]
fn table_6_23_bist_objects_by_mode() {
    assert!(BistMode::CarrierMode.message(SOURCE, V3).is_some());
    // Test Data carries 7 objects.
    assert!(BistMode::TestData.message(SOURCE, V3).is_none());
    let test_data = [BistMode::TestData.bits(), 1, 2, 3, 4, 5, 6];
    assert!(Message::data(DataType::Bist, SOURCE, V3, &test_data).is_some());
    assert!(BistMode::Other(0b0001).message(SOURCE, V3).is_none());
    // A reserved bit of the BDO.
    let reserved = BistMode::CarrierMode.bits() | 1;
    assert!(Message::data(DataType::Bist, SOURCE, V3, &[reserved]).is_none());
}

#[test]
fn table_6_25_alert_fields_need_their_flags() {
    let ocp = Alert {
        type_of_alert: alert::OCP,
        fixed_batteries: 0,
        hot_swappable_batteries: 0,
        extended_alert_type: 0,
    };
    assert!(ocp.message(SOURCE, V3).is_some());
    // Battery fields without Battery Status Change Event.
    let batteries = Alert {
        fixed_batteries: 1,
        ..ocp
    };
    assert!(batteries.message(SOURCE, V3).is_none());
    // Extended Alert Event with a type that has no name.
    let extended = Alert {
        type_of_alert: alert::EXTENDED_ALERT_EVENT,
        extended_alert_type: 9,
        ..ocp
    };
    assert!(extended.message(SOURCE, V3).is_none());
    // Bit 24 is reserved: the field keeps it, the message does not take it.
    assert!(
        Alert {
            type_of_alert: 1,
            ..ocp
        }
        .message(SOURCE, V3)
        .is_none()
    );
}

#[test]
fn table_6_26_country_code_is_two_capital_letters() {
    assert!(CountryCode(*b"US").message(SOURCE, V3).is_some());
    assert!(CountryCode(*b"us").message(SOURCE, V3).is_none());
}

#[test]
fn table_6_28_epr_mode_data_by_action() {
    assert!(EprMode::enter(140).message(SOURCE, V3).is_some());
    let exit = EprMode {
        action: EprModeAction::Exit,
        data: 1,
    };
    assert!(exit.message(SOURCE, V3).is_none());
    let other = EprMode {
        action: EprModeAction::Other(0x41),
        data: 0,
    };
    assert!(other.message(SOURCE, V3).is_none());
}

#[test]
fn tables_6_29_6_30_source_info_fits_its_fields() {
    let info = SourceInfo {
        maximum_pdp: Milliwatts(100_000),
        present_pdp: Milliwatts(60_000),
        reported_pdp: Milliwatts(60_000),
        guaranteed_pdp: Milliwatts(100_000),
        dps: false,
    };
    assert!(info.message(SOURCE, V3).is_some());
    // 300 W does not fit the 8 bits of SIDO1; 60.5 W is off its 1 W step.
    let big = SourceInfo {
        maximum_pdp: Milliwatts(300_000),
        ..info
    };
    assert!(big.message(SOURCE, V3).is_none());
    let half = SourceInfo {
        present_pdp: Milliwatts(60_500),
        ..info
    };
    assert!(half.message(SOURCE, V3).is_none());
}

#[test]
fn table_6_33_structured_vdm_header() {
    let request = |command, position| {
        let mut vdm =
            VdmHeader::structured(PD_SID, SvdmVersion::V2_1, CommandType::Request, command);
        if let VdmHeader::Structured(header) = &mut vdm {
            header.object_position = position;
        }
        Message::data(DataType::VendorDefined, SOURCE, V3, &[vdm.bits()])
    };
    assert!(request(Command::DiscoverIdentity, 0).is_some());
    // Discover commands have Object Position 0, Enter Mode 1..6, Exit Mode
    // also 7.
    assert!(request(Command::DiscoverIdentity, 1).is_none());
    assert!(request(Command::EnterMode, 0).is_none());
    assert!(request(Command::EnterMode, 7).is_none());
    assert!(request(Command::ExitMode, 7).is_some());
    // Commands 7..15 are invalid; a NAK answers them.
    assert!(request(Command::Other(9), 0).is_none());
    assert!(Message::vdm_nak(PD_SID, Command::Other(9), SvdmVersion::V2_1, SOURCE, V3).is_some());
    // SVID 0 is no SVID.
    assert!(Message::vdm_nak(0, Command::DiscoverSvids, SvdmVersion::V2_1, SOURCE, V3).is_none());
    // Version major 0b10 and 0b11 are invalid.
    let bad = SvdmVersion {
        major: 0b10,
        minor: 0,
    };
    assert!(Message::vdm_nak(PD_SID, Command::DiscoverSvids, bad, SOURCE, V3).is_none());
}

#[test]
fn table_6_48_chunks_and_chunk_requests() {
    let kind = ExtendedType::SecurityRequest;
    assert!(Message::chunk_request(kind, 9, SOURCE, V3).is_some());
    // "10..15 - Invalid".
    assert!(Message::chunk_request(kind, 10, SOURCE, V3).is_none());
    let data = [0x55; 2 * MAX_CHUNK_BYTES];
    let first = Message::extended_chunk(kind, SOURCE, V3, &data, 0).unwrap();
    assert!(first.is_valid());
    // Reserved bit 9 of the extended header, and Chunked 0 without raw.
    for flip in [1 << 9, 1 << 15] {
        let mut body = first.body().to_vec();
        let header = u16::from_le_bytes([body[0], body[1]]) ^ flip;
        body[..2].copy_from_slice(&header.to_le_bytes());
        assert!(Message::from_parts(first.header(), &body).is_none());
    }
    // A chunk shorter than Data Size leaves for it.
    let short = Message::from_parts_unchecked(first.header(), &first.body()[..12]);
    assert!(short.is_none_or(|message| !message.is_valid()));
}

#[test]
fn table_6_48_padding_is_zero() {
    let message = Message::extended(ExtendedType::SecurityRequest, SOURCE, V3, &[1]).unwrap();
    let mut body = message.body().to_vec();
    assert_eq!(body.len(), 4);
    body[3] = 0xAA;
    assert!(Message::from_parts(message.header(), &body).is_none());
}

#[test]
fn tables_6_53_6_56_battery_and_manufacturer_references() {
    let get = |kind, data: &[u8]| Message::extended(kind, SOURCE, V3, data);
    assert!(get(ExtendedType::GetBatteryCap, &[7]).is_some());
    // 8..255 is invalid.
    assert!(get(ExtendedType::GetBatteryCap, &[8]).is_none());
    assert!(get(ExtendedType::GetManufacturerInfo, &[0, 0]).is_some());
    assert!(get(ExtendedType::GetManufacturerInfo, &[1, 3]).is_some());
    assert!(get(ExtendedType::GetManufacturerInfo, &[2, 0]).is_none());
    // Manufacturer_Info: a null terminated string of 0 to 21 characters.
    assert!(get(ExtendedType::ManufacturerInfo, b"\x01\x00\x02\x00ACME\0").is_some());
    assert!(get(ExtendedType::ManufacturerInfo, b"\x01\x00\x02\x00ACME").is_none());
}

#[test]
fn table_6_2_bit_5_is_reserved_on_sop_prime() {
    // A port message has its data role in bit 5; to a cable plug it is 0.
    let dfp = Message::control(ControlType::SoftReset, SOURCE, V3).unwrap();
    assert!(dfp.to_packet(Sop::Sop).is_some());
    assert!(dfp.to_packet(Sop::SopPrime).is_none());
    let to_cable = Message::control(ControlType::SoftReset, Sender::PortToCable, V3).unwrap();
    assert!(to_cable.to_packet(Sop::SopPrime).is_some());
    assert!(to_cable.to_packet_unchecked(Sop::SopPrime).payload().len() == 2);
}

#[test]
fn section_6_2_a_received_message_is_read_but_not_sent_on() {
    // A Request with the reserved bit 21 set, as a partner may send it: it
    // parses, its fields read, and no packet is made of it.
    let header = Header::new(MessageType::Data(DataType::Request), 1, SOURCE, V3);
    let rdo: u32 = 1 << 28 | 1 << 21 | 100 << 10 | 100;
    let mut bytes = header.bits().to_le_bytes().to_vec();
    bytes.extend_from_slice(&rdo.to_le_bytes());
    let message = Message::from_bytes(&bytes).unwrap();
    assert_eq!(message.object(0), Some(rdo));
    assert!(!message.is_valid());
    assert!(message.to_packet(Sop::Sop).is_none());
}

#[test]
fn table_6_49_unchunked_extended_message() {
    use ok_usbc_pd::message::long::LongMessage;
    let kind = ExtendedType::SecurityRequest;
    let mut buffer = [0; 300];
    let message = LongMessage::unchunked(kind, SOURCE, V3, &[7; 260], &mut buffer).unwrap();
    // Chunked 0, Chunk Number 0, Request Chunk 0, Data Size 260; Number of
    // Data Objects reserved.
    let header = message.extended_header().unwrap();
    assert!(!header.chunked && !header.request_chunk);
    assert_eq!((header.chunk_number, header.data_size), (0, 260));
    assert_eq!(message.header().objects(), 0);
    assert_eq!(message.bytes().len(), 264);
    assert_eq!(message.data(), &[7; 260][..]);
    // MaxExtendedMsgLen is 260; PD 2.0 has no extended messages; the data
    // has to be a valid block of the type.
    assert!(LongMessage::unchunked(kind, SOURCE, V3, &[7; 261], &mut buffer).is_none());
    assert!(LongMessage::unchunked(kind, SOURCE, SpecRevision::V2, &[7; 4], &mut buffer).is_none());
    let status = ExtendedType::Status;
    assert!(LongMessage::unchunked(status, SOURCE, V3, &[0xFF; 7], &mut buffer).is_none());
    // A buffer too short for it.
    assert!(LongMessage::unchunked(kind, SOURCE, V3, &[7; 260], &mut [0; 263]).is_none());
}

/// The crate's own behaviour, not a rule of the spec: a raw long message
/// (feature `raw`) takes any header and any length its buffer holds, and is
/// not valid; read from bytes it needs at least the 2 of the header.
#[test]
fn raw_long_message_has_no_limit_but_its_buffer() {
    use ok_usbc_pd::message::long::LongMessage;
    // 600 bytes and a header that says anything: built, and not valid.
    let header = Header::new(
        MessageType::Extended(ExtendedType::SecurityRequest),
        3,
        SOURCE,
        V3,
    );
    let mut buffer = vec![0; 602];
    let mut message = LongMessage::from_parts_unchecked(header, &[0x55; 600], &mut buffer).unwrap();
    assert_eq!(message.bytes().len(), 602);
    assert!(!message.is_valid());
    message.set_message_id(5);
    assert_eq!(message.header().message_id(), 5);
    assert!(LongMessage::from_parts_unchecked(header, &[0; 601], &mut buffer).is_none());
    // Read from any bytes: at least the 2 of the header.
    assert!(LongMessage::new(&[0u8][..]).is_none());
    assert!(LongMessage::new(&buffer[..]).is_some());
}

/// Whether `bits` may follow the vSafe5V Fixed PDO in SPR caps, by the rule
/// as the PDO's values give it (Tables 6.8 to 6.17, 6.4.1.1): its bits read
/// back the same, no APDO type 0b11, minimum not above maximum, at most 5 A
/// and 100 W, a Fixed one above 5 V up to 20 V without device flags, no EPR
/// AVS.
fn reference_after_vsafe5v(bits: u32, sink: bool) -> bool {
    use ok_usbc_pd::message::pdo::SinkPdo;
    const FLAGS: u32 = 0x3F80_0000;
    let fixed = |voltage: Millivolts, current: Milliamps| {
        voltage.0 > 5000 && voltage.0 <= 20_000 && current.0 <= 5000 && bits & FLAGS == 0
    };
    if sink {
        let pdo = SinkPdo::from_bits(bits);
        pdo.bits() == bits
            && match pdo {
                SinkPdo::Fixed(f) => fixed(f.voltage, f.max_current),
                SinkPdo::Battery(b) => b.min_voltage <= b.max_voltage && b.max_power.0 <= 100_000,
                SinkPdo::Variable(v) => v.min_voltage <= v.max_voltage && v.max_current.0 <= 5000,
                SinkPdo::Pps(p) => p.min_voltage <= p.max_voltage && p.max_current.0 <= 5000,
                SinkPdo::SprAvs(a) => a.max_current_15v.0 <= 5000 && a.max_current_20v.0 <= 5000,
                SinkPdo::EprAvs(_) | SinkPdo::Other(_) => false,
            }
    } else {
        let pdo = SourcePdo::from_bits(bits);
        pdo.bits() == bits
            && match pdo {
                SourcePdo::Fixed(f) => fixed(f.voltage, f.max_current),
                SourcePdo::Battery(b) => b.min_voltage <= b.max_voltage && b.max_power.0 <= 100_000,
                SourcePdo::Variable(v) => v.min_voltage <= v.max_voltage && v.max_current.0 <= 5000,
                SourcePdo::Pps(p) => p.min_voltage <= p.max_voltage && p.max_current.0 <= 5000,
                SourcePdo::SprAvs(a) => a.max_current_15v.0 <= 5000 && a.max_current_20v.0 <= 5000,
                SourcePdo::EprAvs(_) | SourcePdo::Other(_) => false,
            }
    }
}

#[test]
fn tables_6_8_to_6_17_pdo_check_matches_the_values() {
    use rand::rngs::StdRng;
    use rand::{RngExt, SeedableRng};
    let mut rng = StdRng::seed_from_u64(0x6817);
    let first = fixed(5000, 3000).bits();
    let mut valid = [0; 2];
    for _ in 0..200_000 {
        // Three times in four bits 27..20 are cleared, where most types
        // have their reserved bits and the device flags, so that most PDOs
        // get as far as their ranges.
        let mut bits: u32 = rng.random();
        if rng.random_range(0..4) != 0 {
            bits &= !0x0FF0_0000;
        }
        for (index, kind) in [DataType::SourceCapabilities, DataType::SinkCapabilities]
            .into_iter()
            .enumerate()
        {
            let sink = index == 1;
            let checked = Message::data(kind, SOURCE, V3, &[first, bits]).is_some();
            assert_eq!(
                checked,
                reference_after_vsafe5v(bits, sink),
                "{bits:#010x} sink {sink}"
            );
            valid[index] += usize::from(checked);
        }
    }
    // The random PDOs reached both outcomes.
    assert!(valid.iter().all(|&count| count > 1000), "{valid:?}");
}
