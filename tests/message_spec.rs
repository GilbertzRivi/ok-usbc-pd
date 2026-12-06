//! Phase 2: the message layer against PD 3.2 V1.2, chapter 6. Each test
//! names the section or table it checks.

#![allow(
    clippy::manual_div_ceil,
    clippy::identity_op,
    reason = "formulas and zero fields as the spec tables write them"
)]

#[cfg(feature = "defmt")]
mod defmt_host;

use ok_usbc_pd::codec::frame::{Packet, Sop};
use ok_usbc_pd::message::Message;
use ok_usbc_pd::message::blocks::{
    BatteryCapabilities, ManufacturerInfo, ManufacturerInfoTarget, PpsStatus,
    SinkCapabilitiesExtended, SourceCapabilitiesExtended, Status, Temperature,
};
use ok_usbc_pd::message::extended::{
    ChunkError, Chunks, ExtendedHeader, MAX_CHUNK_BYTES, MAX_EXTENDED_BYTES,
};
use ok_usbc_pd::message::header::{
    ControlType, DataRole, DataType, ExtendedType, Header, MessageType, PowerRole, Sender,
    SpecRevision,
};
use ok_usbc_pd::message::objects::{Alert, BatteryStatus, ChargingStatus, Revision, SourceInfo};
use ok_usbc_pd::message::pdo::{
    BatterySupply, EprAvs, EprAvsSink, FixedSupply, Pps, SinkPdo, SourcePdo, SprAvs, SprAvsSink,
    VariableSupply,
};
use ok_usbc_pd::message::rdo::{Request, RequestedPower};
use ok_usbc_pd::message::vdm::{Command, CommandType, Identity, PD_SID, SvdmVersion, VdmHeader};
use ok_usbc_pd::units::{Milliamps, Millivolts, Milliwatts};

/// The sender of the messages built here: a port on SOP that is a Source and a
/// DFP.
const SOURCE: Sender = Sender::SOURCE_DFP;

/// A mask of bit `n` alone, for the flag and reserved bits of the spec tables.
fn bit(n: u32) -> u32 {
    1 << n
}

#[test]
#[allow(
    clippy::unusual_byte_groupings,
    reason = "grouped by the fields of Table 6.2"
)]
fn table_6_2_message_header() {
    let header = Header::new(
        MessageType::Control(ControlType::Accept),
        0,
        SOURCE,
        SpecRevision::V3,
    );
    // Accept 0b00011, Spec Revision 0b10 at 7..6, Power Role 1 at 8, Data Role
    // 1 at 5.
    assert_eq!(header.bits(), 0b0_000_000_1_10_1_00011);
    let header = header.with_message_id(5);
    assert_eq!(header.bits() >> 9 & 0x7, 5);
    assert_eq!(header.message_id(), 5);

    let sink = Sender::Port {
        power: PowerRole::Sink,
        data: DataRole::Ufp,
    };
    let header = Header::new(
        MessageType::Data(DataType::Request),
        1,
        sink,
        SpecRevision::V2,
    );
    assert_eq!(header.bits(), 0b0_001_000_0_01_0_00010);
    assert_eq!(header.power_role(), PowerRole::Sink);
    assert_eq!(header.data_role(), DataRole::Ufp);

    // SOP'/SOP'': bit 8 is Cable Plug, bit 5 is reserved.
    let to_cable = Header::new(
        MessageType::Data(DataType::VendorDefined),
        1,
        Sender::PortToCable,
        SpecRevision::V3,
    );
    assert_eq!(to_cable.bits() & (bit(8) | bit(5)) as u16, 0);
    let from_cable = Header::new(
        MessageType::Data(DataType::VendorDefined),
        1,
        Sender::CablePlug,
        SpecRevision::V3,
    );
    assert!(from_cable.is_from_cable_plug());
    assert_eq!(from_cable.bits() & bit(5) as u16, 0);

    let extended = Header::new(
        MessageType::Extended(ExtendedType::Status),
        3,
        SOURCE,
        SpecRevision::V3,
    );
    assert_eq!(extended.bits() >> 15, 1);
    assert_eq!(extended.objects(), 3);
}

#[test]
fn table_6_2_spec_revision() {
    assert_eq!(SpecRevision::from_code(0b00), SpecRevision::V1);
    assert_eq!(SpecRevision::from_code(0b01), SpecRevision::V2);
    assert_eq!(SpecRevision::from_code(0b10), SpecRevision::V3);
    assert_eq!(SpecRevision::from_code(0b11), SpecRevision::Reserved);
    // The reserved code is taken as 3.x by a receiver; `Message::is_valid`
    // refuses to send it.
    assert!(!SpecRevision::V1.is_pd3());
    assert!(!SpecRevision::V2.is_pd3());
    assert!(SpecRevision::V3.is_pd3());
    assert!(SpecRevision::Reserved.is_pd3());
    assert!(Message::control(ControlType::Ping, SOURCE, SpecRevision::Reserved).is_none());
}

#[test]
fn table_6_2_which_table_the_type_comes_from() {
    let code = 0b00001;
    let control = Header::from_bits(code);
    let data = Header::from_bits(code | 1 << 12);
    let extended = Header::from_bits(code | 1 << 15 | 1 << 12);
    assert_eq!(
        control.message_type(),
        MessageType::Control(ControlType::GoodCrc)
    );
    assert_eq!(
        data.message_type(),
        MessageType::Data(DataType::SourceCapabilities)
    );
    assert_eq!(
        extended.message_type(),
        MessageType::Extended(ExtendedType::SourceCapabilitiesExtended)
    );
}

#[test]
fn table_6_4_control_message_types() {
    use ControlType::*;
    let table = [
        (0b00001, GoodCrc),
        (0b00010, GotoMin),
        (0b00011, Accept),
        (0b00100, Reject),
        (0b00101, Ping),
        (0b00110, PsRdy),
        (0b00111, GetSourceCap),
        (0b01000, GetSinkCap),
        (0b01001, DrSwap),
        (0b01010, PrSwap),
        (0b01011, VconnSwap),
        (0b01100, Wait),
        (0b01101, SoftReset),
        (0b01110, DataReset),
        (0b01111, DataResetComplete),
        (0b10000, NotSupported),
        (0b10001, GetSourceCapExtended),
        (0b10010, GetStatus),
        (0b10011, FrSwap),
        (0b10100, GetPpsStatus),
        (0b10101, GetCountryCodes),
        (0b10110, GetSinkCapExtended),
        (0b10111, GetSourceInfo),
        (0b11000, GetRevision),
    ];
    for (code, kind) in table {
        assert_eq!(ControlType::from_code(code), kind);
        assert_eq!(kind.code(), code);
    }
    for code in [0b00000, 0b11001, 0b11111] {
        assert_eq!(ControlType::from_code(code), ControlType::Other(code));
    }
}

#[test]
fn table_6_5_data_message_types() {
    use DataType::*;
    let table = [
        (0b00001, SourceCapabilities),
        (0b00010, Request),
        (0b00011, Bist),
        (0b00100, SinkCapabilities),
        (0b00101, BatteryStatus),
        (0b00110, Alert),
        (0b00111, GetCountryInfo),
        (0b01000, EnterUsb),
        (0b01001, EprRequest),
        (0b01010, EprMode),
        (0b01011, SourceInfo),
        (0b01100, Revision),
        (0b01111, VendorDefined),
    ];
    for (code, kind) in table {
        assert_eq!(DataType::from_code(code), kind);
        assert_eq!(kind.code(), code);
    }
    for code in [0b00000, 0b01101, 0b01110, 0b10000, 0b11111] {
        assert_eq!(DataType::from_code(code), DataType::Other(code));
    }
}

#[test]
fn table_6_47_extended_message_types() {
    use ExtendedType::*;
    let table = [
        (0b00001, SourceCapabilitiesExtended),
        (0b00010, Status),
        (0b00011, GetBatteryCap),
        (0b00100, GetBatteryStatus),
        (0b00101, BatteryCapabilities),
        (0b00110, GetManufacturerInfo),
        (0b00111, ManufacturerInfo),
        (0b01000, SecurityRequest),
        (0b01001, SecurityResponse),
        (0b01010, FirmwareUpdateRequest),
        (0b01011, FirmwareUpdateResponse),
        (0b01100, PpsStatus),
        (0b01101, CountryInfo),
        (0b01110, CountryCodes),
        (0b01111, SinkCapabilitiesExtended),
        (0b10000, ExtendedControl),
        (0b10001, EprSourceCapabilities),
        (0b10010, EprSinkCapabilities),
        (0b11110, VendorDefinedExtended),
    ];
    for (code, kind) in table {
        assert_eq!(ExtendedType::from_code(code), kind);
        assert_eq!(kind.code(), code);
    }
    for code in [0b00000, 0b10011, 0b11101, 0b11111] {
        assert_eq!(ExtendedType::from_code(code), ExtendedType::Other(code));
    }
}

#[test]
fn control_message_6_3_has_no_objects() {
    let message = Message::control(ControlType::PsRdy, SOURCE, SpecRevision::V3).unwrap();
    assert_eq!(message.header().objects(), 0);
    assert!(!message.header().is_extended());
    assert_eq!(message.to_packet(Sop::Sop).unwrap().payload().len(), 2);
}

#[test]
fn table_6_3_objects_of_an_extended_message() {
    // Security_Request carries any bytes (6.5.9).
    for len in 0..=MAX_CHUNK_BYTES {
        let data: Vec<u8> = (0..len as u8).collect();
        let message = Message::extended(
            ExtendedType::SecurityRequest,
            SOURCE,
            SpecRevision::V3,
            &data,
        )
        .unwrap();
        // (bytes, extended header included, + 3) / 4, padded with 0x00.
        assert_eq!(message.header().objects(), (2 + len + 3) / 4);
        assert_eq!(message.extended_data(), Some(&data[..]));
        assert!(message.chunk_data()[len..].iter().all(|&b| b == 0));
    }
    // A block longer than one chunk is no single chunk message.
    let long = [0; MAX_CHUNK_BYTES + 1];
    assert_eq!(
        Message::extended(ExtendedType::Status, SOURCE, SpecRevision::V3, &long),
        None
    );
}

#[test]
fn table_6_48_extended_message_header() {
    let header = ExtendedHeader {
        chunked: true,
        chunk_number: 9,
        request_chunk: true,
        data_size: 0x1FF,
    };
    assert_eq!(header.bits(), 1 << 15 | 9 << 11 | 1 << 10 | 0x1FF);
    // Bit 9 is reserved.
    assert_eq!(ExtendedHeader::from_bits(1 << 9).bits(), 0);

    let request = Message::chunk_request(
        ExtendedType::BatteryCapabilities,
        3,
        SOURCE,
        SpecRevision::V3,
    )
    .unwrap();
    let header = request.extended_header().unwrap();
    assert!(header.chunked && header.request_chunk);
    assert_eq!(header.chunk_number, 3);
    // "If Request Chunk is 1, Shall be 0."
    assert_eq!(header.data_size, 0);
    assert_eq!(request.header().objects(), 1);
}

/// Builds a chunk of an extended message of type `kind`. The Extended Message
/// Header has Chunked set, Chunk Number `number` and Data Size `size` (Table
/// 6.48); `data` is the chunk's data. It is built unchecked: a chunk as a
/// partner may send it.
fn chunk(kind: ExtendedType, number: u8, size: u16, data: &[u8]) -> Message {
    let message = Message::extended_unchecked(kind, SOURCE, SpecRevision::V3, data);
    let mut body = message.body().to_vec();
    let header = ExtendedHeader {
        chunked: true,
        chunk_number: number,
        request_chunk: false,
        data_size: size,
    };
    body[..2].copy_from_slice(&header.bits().to_le_bytes());
    Message::from_parts_unchecked(message.header(), &body).unwrap()
}

#[test]
fn chunking_6_5_1_max_extended_msg_len() {
    let data: Vec<u8> = (0..MAX_EXTENDED_BYTES).map(|i| i as u8).collect();
    let kind = ExtendedType::BatteryCapabilities;
    let mut chunks = Chunks::start(&chunk(kind, 0, data.len() as u16, &data[..26])).unwrap();
    for number in 1..10u8 {
        assert_eq!(chunks.wanted(), Some(number));
        let from = 26 * usize::from(number);
        chunks
            .add(&chunk(
                kind,
                number,
                data.len() as u16,
                &data[from..from + 26],
            ))
            .unwrap();
    }
    assert_eq!(chunks.wanted(), None);
    assert_eq!(chunks.data(), &data[..]);
}

/// 6.5.1: every chunk but the last carries MaxExtendedMsgChunkLen bytes.
#[test]
fn chunking_6_5_1_short_chunk_ends_the_reassembly() {
    let kind = ExtendedType::BatteryCapabilities;
    let data = [7; 26];
    assert!(Chunks::start(&chunk(kind, 0, 60, &data[..20])).is_none());
    let mut chunks = Chunks::start(&chunk(kind, 0, 60, &data)).unwrap();
    // Objects are whole: one object less than 7 is short.
    assert_eq!(
        chunks.add(&chunk(kind, 1, 60, &data[..22])),
        Err(ChunkError::ShortChunk)
    );
    assert!(!chunks.is_complete());
    // The last chunk carries what is left: 60 - 52 = 8 bytes.
    let mut chunks = Chunks::start(&chunk(kind, 0, 60, &data)).unwrap();
    chunks.add(&chunk(kind, 1, 60, &data)).unwrap();
    chunks.add(&chunk(kind, 2, 60, &data[..8])).unwrap();
    assert!(chunks.is_complete());
}

#[test]
fn chunking_6_5_1_only_the_requested_chunk() {
    let kind = ExtendedType::BatteryCapabilities;
    let data = [7; 26];
    let mut chunks = Chunks::start(&chunk(kind, 0, 60, &data)).unwrap();
    assert!(chunks.add(&chunk(kind, 2, 60, &data)).is_err());
    assert!(
        chunks
            .add(&chunk(ExtendedType::Status, 1, 60, &data))
            .is_err()
    );
    let request = Message::chunk_request(kind, 1, SOURCE, SpecRevision::V3).unwrap();
    assert!(chunks.add(&request).is_err());
    assert!(chunks.add(&chunk(kind, 1, 60, &data)).is_ok());
    assert!(Chunks::start(&chunk(kind, 1, 60, &data)).is_none());
}

/// A Fixed Supply PDO with every flag clear and no peak current.
fn fixed(millivolts: u32, milliamps: u32) -> FixedSupply {
    FixedSupply {
        voltage: Millivolts(millivolts),
        max_current: Milliamps(milliamps),
        dual_role_power: false,
        usb_suspend_supported: false,
        unconstrained_power: false,
        usb_communications_capable: false,
        dual_role_data: false,
        unchunked_extended_messages: false,
        epr_capable: false,
        peak_current: 0,
    }
}

#[test]
fn table_6_8_fixed_5v_source_pdo() {
    let pdo = SourcePdo::Fixed(fixed(5000, 3000));
    // 0b00 at 31..30, 100 x 50 mV at 19..10, 300 x 10 mA at 9..0.
    assert_eq!(pdo.bits(), 100 << 10 | 300);
    let flags = [
        (
            29,
            FixedSupply {
                dual_role_power: true,
                ..fixed(5000, 0)
            },
        ),
        (
            28,
            FixedSupply {
                usb_suspend_supported: true,
                ..fixed(5000, 0)
            },
        ),
        (
            27,
            FixedSupply {
                unconstrained_power: true,
                ..fixed(5000, 0)
            },
        ),
        (
            26,
            FixedSupply {
                usb_communications_capable: true,
                ..fixed(5000, 0)
            },
        ),
        (
            25,
            FixedSupply {
                dual_role_data: true,
                ..fixed(5000, 0)
            },
        ),
        (
            24,
            FixedSupply {
                unchunked_extended_messages: true,
                ..fixed(5000, 0)
            },
        ),
        (
            23,
            FixedSupply {
                epr_capable: true,
                ..fixed(5000, 0)
            },
        ),
    ];
    for (n, flagged) in flags {
        assert_eq!(
            SourcePdo::Fixed(flagged).bits(),
            bit(n) | 100 << 10,
            "bit {n}"
        );
        assert_eq!(
            SourcePdo::from_bits(bit(n) | 100 << 10),
            SourcePdo::Fixed(flagged)
        );
    }
    let peak = FixedSupply {
        peak_current: 0b11,
        ..fixed(5000, 0)
    };
    assert_eq!(SourcePdo::Fixed(peak).bits(), 0b11 << 20 | 100 << 10);
    // Bit 22 is reserved.
    assert_eq!(
        SourcePdo::from_bits(bit(22) | 100 << 10),
        SourcePdo::Fixed(fixed(5000, 0))
    );
}

#[test]
fn table_6_13_spr_pps_apdo() {
    let pps = Pps {
        min_voltage: Millivolts(5000),
        max_voltage: Millivolts(21000),
        max_current: Milliamps(5000),
        power_limited: true,
    };
    let bits = 0b11 << 30 | 0b00 << 28 | bit(27) | 210 << 17 | 50 << 8 | 100;
    assert_eq!(SourcePdo::Pps(pps).bits(), bits);
    assert_eq!(SourcePdo::from_bits(bits), SourcePdo::Pps(pps));
}

#[test]
fn table_6_15_spr_avs_apdo() {
    let avs = SprAvs {
        max_current_15v: Milliamps(3000),
        max_current_20v: Milliamps(2250),
        peak_current: 0b01,
    };
    let bits = 0b11 << 30 | 0b10 << 28 | 0b01 << 26 | 300 << 10 | 225;
    assert_eq!(SourcePdo::SprAvs(avs).bits(), bits);
    assert_eq!(SourcePdo::from_bits(bits), SourcePdo::SprAvs(avs));
}

#[test]
fn table_6_7_invalid_apdo_type_is_kept_as_it_is() {
    let bits = 0b11 << 30 | 0b11 << 28 | 42;
    assert_eq!(SourcePdo::from_bits(bits), SourcePdo::Other(bits));
    assert_eq!(SourcePdo::Other(bits).bits(), bits);
    assert_eq!(SinkPdo::from_bits(bits), SinkPdo::Other(bits));
    assert_eq!(SinkPdo::Other(bits).bits(), bits);
}

#[test]
fn table_6_11_battery_pdo() {
    let battery = BatterySupply {
        min_voltage: Millivolts(5000),
        max_voltage: Millivolts(20_000),
        max_power: Milliwatts(60_000),
    };
    // 0b01, 50 mV units at 29..20 and 19..10, 250 mW units at 9..0.
    let bits = 0b01 << 30 | 400 << 20 | 100 << 10 | 240;
    assert_eq!(SourcePdo::Battery(battery).bits(), bits);
    assert_eq!(SourcePdo::from_bits(bits), SourcePdo::Battery(battery));
    assert_eq!(SinkPdo::Battery(battery).bits(), bits);
    assert_eq!(SinkPdo::from_bits(bits), SinkPdo::Battery(battery));
}

#[test]
fn table_6_12_variable_pdo() {
    let variable = VariableSupply {
        min_voltage: Millivolts(9600),
        max_voltage: Millivolts(12_000),
        max_current: Milliamps(3000),
    };
    // 0b10, 50 mV units at 29..20 and 19..10, 10 mA units at 9..0.
    let bits = 0b10 << 30 | 240 << 20 | 192 << 10 | 300;
    assert_eq!(SourcePdo::Variable(variable).bits(), bits);
    assert_eq!(SourcePdo::from_bits(bits), SourcePdo::Variable(variable));
    assert_eq!(SinkPdo::Variable(variable).bits(), bits);
    assert_eq!(SinkPdo::from_bits(bits), SinkPdo::Variable(variable));
}

#[test]
fn table_6_15_spr_avs_sink_apdo_has_no_peak_current() {
    let avs = SprAvsSink {
        max_current_15v: Milliamps(3000),
        max_current_20v: Milliamps(2250),
    };
    let bits = 0b11 << 30 | 0b10 << 28 | 300 << 10 | 225;
    assert_eq!(SinkPdo::SprAvs(avs).bits(), bits);
    // Peak Current is reserved from a sink: ignored.
    assert_eq!(SinkPdo::from_bits(bits | 0b01 << 26), SinkPdo::SprAvs(avs));
}

#[test]
fn table_6_16_epr_avs_source_apdo() {
    let avs = EprAvs {
        min_voltage: Millivolts(15_000),
        max_voltage: Millivolts(48_000),
        pdp: Milliwatts(240_000),
        peak_current: 0b10,
    };
    // Maximum Voltage is 9 bits at 25..17: 480 sets bit 25.
    let bits = 0b11 << 30 | 0b01 << 28 | 0b10 << 26 | 480 << 17 | 150 << 8 | 240;
    assert_ne!(bits & bit(25), 0);
    assert_eq!(SourcePdo::EprAvs(avs).bits(), bits);
    assert_eq!(SourcePdo::from_bits(bits), SourcePdo::EprAvs(avs));
}

#[test]
fn table_6_17_epr_avs_sink_apdo() {
    let avs = EprAvsSink {
        min_voltage: Millivolts(15_000),
        max_voltage: Millivolts(36_000),
        max_power: Milliwatts(100_000),
    };
    let bits = 0b11 << 30 | 0b01 << 28 | 360 << 17 | 150 << 8 | 100;
    assert_eq!(SinkPdo::EprAvs(avs).bits(), bits);
    assert_eq!(SinkPdo::from_bits(bits), SinkPdo::EprAvs(avs));
    assert_eq!(SinkPdo::from_bits(bits | 0b11 << 26), SinkPdo::EprAvs(avs));
}

/// Three source PDOs of the kinds an RDO can point at: a Fixed Supply, a PPS
/// and an SPR AVS, in positions 1 to 3.
fn pdos() -> [SourcePdo; 3] {
    [
        SourcePdo::Fixed(fixed(5000, 3000)),
        SourcePdo::Pps(Pps {
            min_voltage: Millivolts(5000),
            max_voltage: Millivolts(21000),
            max_current: Milliamps(3000),
            power_limited: false,
        }),
        SourcePdo::SprAvs(SprAvs {
            max_current_15v: Milliamps(3000),
            max_current_20v: Milliamps(3000),
            peak_current: 0,
        }),
    ]
}

#[test]
fn table_6_19_fixed_rdo() {
    let rdo = 1 << 28 | bit(26) | bit(25) | bit(24) | bit(23) | bit(22) | 150 << 10 | 200;
    let request = Request::parse(rdo, &pdos()).unwrap();
    assert_eq!(request.position(), 1);
    for flag in [
        Request::CAPABILITY_MISMATCH,
        Request::USB_COMMUNICATIONS_CAPABLE,
        Request::NO_USB_SUSPEND,
        Request::UNCHUNKED_EXTENDED_MESSAGES,
        Request::EPR_CAPABLE,
    ] {
        assert!(request.has(flag));
    }
    assert!(!request.has(Request::GIVE_BACK));
    assert_eq!(
        request.power(),
        RequestedPower::Fixed {
            operating: Milliamps(1500),
            max_operating: Milliamps(2000),
        }
    );
}

#[test]
fn table_6_21_pps_rdo_voltage_is_12_bits() {
    // 20 mV units at 20..9. Bit 20 belongs to the voltage: 0x800 x 20 mV is
    // 40.96 V, which 11 bits would read as 0.
    let rdo = 2 << 28 | 0x800 << 9 | 60;
    let request = Request::parse(rdo, &pdos()).unwrap();
    assert_eq!(
        request.power(),
        RequestedPower::Pps {
            voltage: Millivolts(40_960),
            current: Milliamps(3000),
        }
    );
    let rdo = 2 << 28 | 450 << 9 | 60;
    assert_eq!(
        Request::parse(rdo, &pdos()).unwrap().power(),
        RequestedPower::Pps {
            voltage: Millivolts(9000),
            current: Milliamps(3000),
        }
    );
}

#[test]
fn table_6_22_avs_rdo() {
    // 25 mV units at 20..9 with bits 10..9 zero: 100 mV steps.
    let rdo = 3 << 28 | (12_300 / 25) << 9 | 40;
    assert_eq!(
        Request::parse(rdo, &pdos()).unwrap().power(),
        RequestedPower::Avs {
            voltage: Millivolts(12_300),
            current: Milliamps(2000),
        }
    );
}

#[test]
fn table_6_19_new_writes_the_maximum_as_the_operating_current() {
    // "transmitter Shall set this field equal to Operating Current".
    let request = Request::new(
        1,
        RequestedPower::Fixed {
            operating: Milliamps(1500),
            max_operating: Milliamps(3000),
        },
        0,
    );
    assert_eq!(request.bits(), 1 << 28 | 150 << 10 | 150);
    assert_eq!(Request::parse(request.bits(), &pdos()), Some(request));
}

#[test]
fn table_6_20_new_writes_the_maximum_as_the_operating_power() {
    let request = Request::new(
        2,
        RequestedPower::Battery {
            operating: Milliwatts(10_000),
            max_operating: Milliwatts(60_000),
        },
        0,
    );
    assert_eq!(request.bits(), 2 << 28 | 40 << 10 | 40);
    assert_eq!(
        request.power(),
        RequestedPower::Battery {
            operating: Milliwatts(10_000),
            max_operating: Milliwatts(10_000),
        }
    );
}

#[test]
fn table_6_22_new_rounds_the_avs_voltage_down_to_100_mv() {
    // Bits 10..9 are 0b00: 12.375 V is sent as 12.3 V.
    let request = Request::new(
        3,
        RequestedPower::Avs {
            voltage: Millivolts(12_375),
            current: Milliamps(2000),
        },
        0,
    );
    assert_eq!(request.bits() >> 9 & 0b11, 0);
    assert_eq!(
        request.power(),
        RequestedPower::Avs {
            voltage: Millivolts(12_300),
            current: Milliamps(2000),
        }
    );
    assert_eq!(Request::parse(request.bits(), &pdos()), Some(request));
}

#[test]
fn table_6_21_new_keeps_the_value_read_back_from_the_bits() {
    // 9.01 V is not on the 20 mV step: the RDO holds 9 V and equals its parse.
    let request = Request::new(
        2,
        RequestedPower::Pps {
            voltage: Millivolts(9010),
            current: Milliamps(3020),
        },
        0,
    );
    assert_eq!(
        request.power(),
        RequestedPower::Pps {
            voltage: Millivolts(9000),
            current: Milliamps(3000),
        }
    );
    assert_eq!(Request::parse(request.bits(), &pdos()), Some(request));
}

/// Four source PDOs of the other kinds: a Fixed Supply, a Battery, a Variable
/// Supply and an EPR AVS, in positions 1 to 4.
fn other_pdos() -> [SourcePdo; 4] {
    [
        SourcePdo::Fixed(fixed(5000, 3000)),
        SourcePdo::Battery(BatterySupply {
            min_voltage: Millivolts(5000),
            max_voltage: Millivolts(20_000),
            max_power: Milliwatts(60_000),
        }),
        SourcePdo::Variable(VariableSupply {
            min_voltage: Millivolts(9600),
            max_voltage: Millivolts(12_000),
            max_current: Milliamps(3000),
        }),
        SourcePdo::EprAvs(EprAvs {
            min_voltage: Millivolts(15_000),
            max_voltage: Millivolts(48_000),
            pdp: Milliwatts(240_000),
            peak_current: 0,
        }),
    ]
}

#[test]
fn table_6_19_variable_rdo() {
    let power = RequestedPower::Variable {
        operating: Milliamps(2500),
        max_operating: Milliamps(2500),
    };
    let rdo = 3 << 28 | 250 << 10 | 250;
    assert_eq!(Request::new(3, power, 0).bits(), rdo);
    assert_eq!(Request::parse(rdo, &other_pdos()).unwrap().power(), power);
}

#[test]
fn table_6_20_battery_rdo() {
    // 250 mW units at 19..10 and 9..0.
    let power = RequestedPower::Battery {
        operating: Milliwatts(40_000),
        max_operating: Milliwatts(40_000),
    };
    let rdo = 2 << 28 | bit(26) | 160 << 10 | 160;
    assert_eq!(
        Request::new(2, power, Request::CAPABILITY_MISMATCH).bits(),
        rdo
    );
    let request = Request::parse(rdo, &other_pdos()).unwrap();
    assert_eq!(request.power(), power);
    assert!(request.has(Request::CAPABILITY_MISMATCH));
}

#[test]
fn table_6_22_avs_rdo_for_epr_avs() {
    let rdo = 4 << 28 | (28_000 / 25) << 9 | 100;
    assert_eq!(
        Request::parse(rdo, &other_pdos()).unwrap().power(),
        RequestedPower::Avs {
            voltage: Millivolts(28_000),
            current: Milliamps(5000),
        }
    );
}

#[test]
fn object_position_6_4_2_1_5_is_4_bits() {
    // Position 9 (bit 31 set) points past the PDOs; with 3 bits it would
    // wrongly read as position 1.
    let rdo = 9 << 28 | 150 << 10 | 150;
    assert_eq!(Request::position_of(rdo), 9);
    assert_eq!(
        Request::parse(rdo, &[SourcePdo::Fixed(fixed(5000, 3000)); 7]),
        None
    );
    assert_eq!(Request::parse(150 << 10 | 150, &pdos()), None);
}

#[test]
fn table_6_33_structured_vdm_header() {
    let header = VdmHeader::structured(
        PD_SID,
        SvdmVersion::V2_1,
        CommandType::Ack,
        Command::DiscoverIdentity,
    );
    assert_eq!(
        header.bits(),
        0xFF00 << 16 | bit(15) | 0b01 << 13 | 0b01 << 11 | 0b01 << 6 | 1
    );
    let VdmHeader::Structured(parsed) = VdmHeader::from_bits(header.bits()) else {
        panic!()
    };
    assert_eq!(parsed.version, SvdmVersion::V2_1);
    assert_eq!(parsed.object_position, 0);
    let unstructured = VdmHeader::from_bits(0x1234_7ABC);
    assert_eq!(
        unstructured,
        VdmHeader::Unstructured {
            vid: 0x1234,
            vendor_use: 0x7ABC,
        }
    );
}

#[test]
fn svdm_version_6_4_12_2_1_and_8_5_1() {
    assert_eq!(
        SvdmVersion::for_revision(SpecRevision::V3),
        SvdmVersion::V2_1
    );
    assert_eq!(
        SvdmVersion::for_revision(SpecRevision::V2),
        SvdmVersion::V1_0
    );
    let ours = SvdmVersion::V2_1;
    assert_eq!(ours.answering(SvdmVersion::V2_0), SvdmVersion::V2_0);
    assert_eq!(ours.answering(SvdmVersion::V1_0), SvdmVersion::V1_0);
    assert_eq!(
        ours.answering(SvdmVersion {
            major: 0b01,
            minor: 0b11
        }),
        SvdmVersion::V2_1
    );
    // Major 0b10 and 0b11: the receiver uses 0b01.
    assert_eq!(
        ours.answering(SvdmVersion {
            major: 0b10,
            minor: 0
        }),
        SvdmVersion::V2_0
    );

    let request = Message::discover_identity(Sender::PortToCable, SpecRevision::V3).unwrap();
    let Some(VdmHeader::Structured(vdm)) = request.vdm_header() else {
        panic!()
    };
    assert_eq!(vdm.version, SvdmVersion::V2_1);
    assert_eq!(vdm.command_type, CommandType::Request);
    assert_eq!(vdm.command, Command::DiscoverIdentity);
}

#[test]
fn tables_6_34_6_39_6_41_discover_identity_ack() {
    let identity = Identity {
        vid: 0x1209,
        pid: 0xABCD,
        xid: 0x0102_0304,
        bcd_device: 0x0100,
    };
    let ack =
        Message::discover_identity_ack(&identity, SvdmVersion::V2_1, SOURCE, SpecRevision::V3)
            .unwrap();
    let objects: Vec<u32> = ack.objects().collect();
    assert_eq!(objects.len(), 5);
    // ID Header: no USB host or device, UFP product type 0b000, DFP product
    // type Power Brick 0b011 at 25..23, receptacle 0b10 at 22..21, VID.
    assert_eq!(objects[1], 0b011 << 23 | 0b10 << 21 | 0x1209);
    assert_eq!(objects[2], 0x0102_0304);
    assert_eq!(objects[3], 0xABCD << 16 | 0x0100);
    // DFP VDO version 1.2 (0b010) at 31..29.
    assert_eq!(objects[4], 0b010 << 29);

    // SVDM 1.0 has neither the DFP fields nor the DFP VDO.
    let ack =
        Message::discover_identity_ack(&identity, SvdmVersion::V1_0, SOURCE, SpecRevision::V2)
            .unwrap();
    let objects: Vec<u32> = ack.objects().collect();
    assert_eq!(objects.len(), 4);
    assert_eq!(objects[1], 0x1209);
}

#[test]
fn tables_6_42_6_43_cable_vbus_current() {
    let cable = |product_type: u32, cable_vdo: u32| {
        let vdm = VdmHeader::structured(
            PD_SID,
            SvdmVersion::V2_0,
            CommandType::Ack,
            Command::DiscoverIdentity,
        );
        // A passive cable sends its Cable VDO, an active one VDO1 and VDO2
        // (Figure 6.5); VDO2 does not rate the current.
        let mut objects = vec![vdm.bits(), product_type << 27, 0, 0, cable_vdo];
        if product_type == 0b100 {
            objects.push(0);
        }
        Message::data(
            DataType::VendorDefined,
            Sender::CablePlug,
            SpecRevision::V3,
            &objects,
        )
        .unwrap()
    };
    // Passive (0b011) and active (0b100) cable: 0b01 3 A, 0b10 5 A, and the
    // invalid 0b00 and 0b11 as 0b01 (Table 6.42: the receiver assumes 3 A). Bit
    // 4 is VBUS Through Cable of an active cable, reserved in a passive one.
    let through = 1 << 4;
    for product_type in [0b011, 0b100] {
        for (code, current) in [(0b00, 3000), (0b01, 3000), (0b10, 5000), (0b11, 3000)] {
            assert_eq!(
                cable(product_type, code << 5 | through).cable_max_current(),
                Some(Milliamps(current))
            );
        }
    }
    // Table 6.43: the rating is ignored without VBUS Through Cable.
    assert_eq!(
        cable(0b100, 0b10 << 5).cable_max_current(),
        Some(Milliamps(3000))
    );
    assert_eq!(cable(0b000, 0b10 << 5 | through).cable_max_current(), None);
}

#[test]
fn table_6_50_source_capabilities_extended() {
    let scedb = SourceCapabilitiesExtended {
        vid: 0x0201,
        pid: 0x0403,
        xid: 0x0807_0605,
        fw_version: 9,
        hw_version: 10,
        voltage_regulation: 11,
        holdup_time: 12,
        compliance: 13,
        touch_current: 14,
        peak_current: [0x100F, 0x1211, 0x1413],
        touch_temp: 21,
        source_inputs: 22,
        batteries: 23,
        spr_pdp: 24,
        epr_pdp: 25,
    };
    let bytes = scedb.bytes();
    assert_eq!(bytes.len(), 25);
    let expected: Vec<u8> = (1..=25).collect();
    assert_eq!(bytes.to_vec(), expected);
    assert_eq!(SourceCapabilitiesExtended::parse(&bytes), scedb);
    // A shorter block reads as zeros past its end.
    assert_eq!(SourceCapabilitiesExtended::parse(&bytes[..24]).epr_pdp, 0);
}

#[test]
fn table_6_51_status_data_block() {
    let data = [1, 2, 3, 4, 5, 6, 7];
    let status = Status::parse(&data);
    assert_eq!(status.bytes(), data);
    assert_eq!(status.internal_temp, 1);
    assert_eq!(status.power_state_change, 7);
    // A PD 3.0 block has 6 bytes.
    assert_eq!(Status::parse(&data[..6]).power_state_change, 0);
}

#[test]
fn table_6_58_pps_status_data_block() {
    let pps = PpsStatus {
        output_voltage: Some(Millivolts(9020)),
        output_current: Some(Milliamps(2550)),
        temperature: Temperature::Warning,
        current_limited: true,
    };
    // 20 mV units, 50 mA units, PTF at 2..1, OMF at 3, bit 0 reserved.
    assert_eq!(pps.bytes(), [0xC3, 0x01, 51, 0b1100]);
    let unknown = PpsStatus {
        output_voltage: None,
        output_current: None,
        temperature: Temperature::NotSupported,
        current_limited: false,
    };
    assert_eq!(unknown.bytes(), [0xFF, 0xFF, 0xFF, 0]);
    assert_eq!(PpsStatus::parse(&pps.bytes()), pps);
    assert_eq!(PpsStatus::parse(&unknown.bytes()), unknown);
    for temperature in [
        Temperature::NotSupported,
        Temperature::Normal,
        Temperature::Warning,
        Temperature::Overheated,
    ] {
        assert_eq!(Temperature::from_flag(temperature.flag()), temperature);
    }
}

#[test]
fn table_6_57_manufacturer_info_is_null_terminated() {
    let info = ManufacturerInfo {
        vid: 0x1209,
        pid: 0x0001,
        string: heapless::Vec::from_slice(b"ok-usbc-pd").unwrap(),
    };
    let bytes = info.bytes();
    assert_eq!(&bytes[..4], &[0x09, 0x12, 0x01, 0x00]);
    assert_eq!(&bytes[4..], b"ok-usbc-pd\0");
    assert_eq!(ManufacturerInfo::parse(&bytes), info);
    // 21 characters and the null fill one chunk.
    let longest = ManufacturerInfo {
        string: heapless::Vec::from_slice(&[b'x'; 21]).unwrap(),
        ..info
    };
    assert_eq!(longest.bytes().len(), MAX_CHUNK_BYTES);
}

#[test]
fn table_6_56_unknown_target_gets_not_supported() {
    let info = ManufacturerInfo::not_supported();
    assert_eq!(&info.bytes()[4..], b"Not Supported\0");
    // 6.1.5: VID 0xFFFF goes with PID 0x0000.
    assert_eq!((info.vid, info.pid), (0xFFFF, 0));
    let target = ManufacturerInfoTarget::parse(&[1, 5]);
    assert_eq!((target.target, target.battery), (1, 5));
}

#[test]
fn table_6_55_battery_capability_data_block() {
    let data = [0x09, 0x12, 0x34, 0x12, 0x10, 0x02, 0xFF, 0xFF, 1];
    let battery = BatteryCapabilities::parse(&data);
    assert_eq!(battery.vid, 0x1209);
    assert_eq!(battery.pid, 0x1234);
    assert_eq!(battery.design_capacity, 0x0210);
    assert_eq!(battery.last_full_charge_capacity, 0xFFFF);
    assert_eq!(battery.battery_type, 1);
}

#[test]
fn table_6_61_sink_capabilities_extended() {
    let data: Vec<u8> = (0..24).collect();
    let skedb = SinkCapabilitiesExtended::parse(&data);
    assert_eq!(skedb.xid, u32::from_le_bytes([4, 5, 6, 7]));
    assert_eq!(skedb.load_characteristics, u16::from_le_bytes([12, 13]));
    assert_eq!(skedb.sink_modes, 17);
    assert_eq!(
        (
            skedb.spr_minimum_pdp,
            skedb.spr_operational_pdp,
            skedb.spr_maximum_pdp
        ),
        (18, 19, 20)
    );
    assert_eq!(
        (
            skedb.epr_minimum_pdp,
            skedb.epr_operational_pdp,
            skedb.epr_maximum_pdp
        ),
        (21, 22, 23)
    );
}

#[test]
fn table_6_24_battery_status_data_object() {
    let bsdo = |capacity: u32, info: u32| capacity << 16 | info << 8;
    let charging = BatteryStatus::from_bits(bsdo(500, 0b0010));
    assert_eq!(charging.present_capacity, Some(500));
    assert!(charging.present);
    assert_eq!(charging.charging, Some(ChargingStatus::Charging));
    assert_eq!(
        BatteryStatus::from_bits(bsdo(1, 0b0110)).charging,
        Some(ChargingStatus::Discharging)
    );
    assert_eq!(
        BatteryStatus::from_bits(bsdo(1, 0b1010)).charging,
        Some(ChargingStatus::Idle)
    );
    // 0b11 is invalid: ignored.
    assert_eq!(BatteryStatus::from_bits(bsdo(1, 0b1110)).charging, None);
    let absent = BatteryStatus::from_bits(bsdo(0xFFFF, 0b0001));
    assert!(absent.invalid_battery_reference && !absent.present);
    assert_eq!(absent.present_capacity, None);
    assert_eq!(absent.charging, None);
}

#[test]
fn table_6_25_alert_data_object() {
    let alert = Alert {
        type_of_alert: 0b0100_0100,
        fixed_batteries: 0b1010,
        hot_swappable_batteries: 0b0101,
        extended_alert_type: 0b0011,
    };
    assert_eq!(
        alert.bits(),
        0b0100_0100 << 24 | 0b1010 << 20 | 0b0101 << 16 | 0b0011
    );
}

#[test]
fn table_6_31_revision_data_object() {
    assert_eq!(
        Revision::IMPLEMENTED.bits(),
        3 << 28 | 2 << 24 | 1 << 20 | 2 << 16
    );
}

#[test]
fn tables_6_29_6_30_source_info() {
    let info = SourceInfo {
        maximum_pdp: Milliwatts(100_000),
        present_pdp: Milliwatts(60_000),
        reported_pdp: Milliwatts(45_000),
        guaranteed_pdp: Milliwatts(100_000),
        dps: true,
    };
    // A DPS port is a managed one, Port Type 0 in both objects.
    let [sido1, sido2] = info.objects();
    assert_eq!(sido1, 100 << 16 | 60 << 8 | 45);
    // SIDO2 in half watts.
    assert_eq!(sido2, bit(30) | 200 << 9 | 200);
    let [sido1, sido2] = SourceInfo { dps: false, ..info }.objects();
    assert_eq!(sido1, bit(31) | 100 << 16 | 60 << 8 | 45);
    assert_eq!(sido2, bit(31) | 200 << 9 | 200);
}

#[test]
fn not_supported_6_3_16_and_pd_2_0_reject() {
    let message = Message::not_supported(SOURCE, SpecRevision::V3).unwrap();
    assert_eq!(
        message.message_type(),
        MessageType::Control(ControlType::NotSupported)
    );
    let message = Message::not_supported(SOURCE, SpecRevision::V2).unwrap();
    assert_eq!(
        message.message_type(),
        MessageType::Control(ControlType::Reject)
    );
}

/// 6.2.2: the header counts the data objects, 4 bytes each; a packet with
/// fewer bytes than its header says is no message.
#[test]
fn message_from_packet_checks_the_object_count() {
    let message = Message::data(
        DataType::Request,
        SOURCE,
        SpecRevision::V3,
        &[1 << 28 | 100 << 10 | 100],
    )
    .unwrap();
    let packet = message.to_packet(Sop::Sop).unwrap();
    assert_eq!(Message::from_packet(&packet), Some(message));
    let short = Packet::new(Sop::Sop, &packet.payload()[..4]).unwrap();
    assert_eq!(Message::from_packet(&short), None);
    assert_eq!(
        Message::from_packet(&Packet::new(Sop::Sop, &[1]).unwrap()),
        None
    );
}

/// 6.2.2: the bytes after the header are 4 per data object, as the header
/// counts them; a capture pasted as hex goes in and comes out the same.
#[test]
fn message_bytes_6_2_2() {
    // Figure 5.1's GoodCRC: header 0x0241, no objects.
    let good_crc = Message::from_bytes(&[0x41, 0x02]).unwrap();
    assert_eq!(
        good_crc.message_type(),
        MessageType::Control(ControlType::GoodCrc)
    );
    assert_eq!(good_crc.header().objects(), 0);
    let caps = Message::data(
        DataType::SourceCapabilities,
        SOURCE,
        SpecRevision::V3,
        &[0x0A01_912C, 0x0002_D12C],
    )
    .unwrap();
    let (bytes, len) = caps.to_bytes();
    assert_eq!(len, 2 + 2 * 4);
    assert_eq!(bytes[2..6], 0x0A01_912C_u32.to_le_bytes());
    assert_eq!(Message::from_bytes(&bytes[..len]), Some(caps.clone()));
    assert_eq!(&bytes[..len], caps.to_packet(Sop::Sop).unwrap().payload());
    assert_eq!(Message::from_bytes(&bytes[..len - 1]), None);
    assert_eq!(Message::from_bytes(&bytes[..len + 1]), None);
    assert_eq!(Message::from_bytes(&[0x41]), None);
    assert_eq!(Message::from_bytes(&[]), None);
}

/// Table 6.4: a code is the same message type whichever variant holds it, so
/// an `Other` with a named code equals that variant, also through `is`.
#[test]
fn table_6_4_other_with_a_named_code_is_that_type() {
    assert_eq!(ControlType::Other(3), ControlType::Accept);
    assert_ne!(ControlType::Other(25), ControlType::Accept);
    let accept = Message::control(ControlType::Accept, SOURCE, SpecRevision::V3).unwrap();
    assert!(accept.is(ControlType::Other(3)));
}
