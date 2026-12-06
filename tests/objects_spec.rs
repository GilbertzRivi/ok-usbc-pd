//! The data objects of the data messages (6.4.3 to 6.4.11) and the data
//! blocks of the extended messages (6.5) against PD 3.2 V1.2. Each test
//! names the section, table or figure it checks.

#![allow(clippy::identity_op, reason = "fields as the spec tables write them")]

#[cfg(feature = "defmt")]
mod defmt_host;

use ok_usbc_pd::message::Message;
use ok_usbc_pd::message::blocks::{
    BatteryCapabilities, BatteryRef, CableStatus, CountryCodes, CountryInfo, ExtendedControl,
    ExtendedControlType, VendorDefinedExtended, epr_sink_pdos, epr_source_pdos,
};
use ok_usbc_pd::message::header::{DataType, Sender, SpecRevision};
use ok_usbc_pd::message::objects::{
    Alert, BatteryStatus, BistMode, CableType, ChargingStatus, CountryCode, EnterUsb,
    EprEnterFailure, EprMode, EprModeAction, ExtendedAlert, Revision, Sido1, Sido2, SourceInfo,
    UsbMode, alert,
};
use ok_usbc_pd::message::pdo::{EprAvs, EprAvsSink, FixedSupply, SinkPdo, SourcePdo};
use ok_usbc_pd::message::rdo::{Request, RequestedPower};
use ok_usbc_pd::message::vdo::UsbSpeed;
use ok_usbc_pd::units::{Milliamps, Millivolts, Milliwatts};

/// The sender of the messages built here: a port on SOP that is a Source and a
/// DFP.
const SOURCE: Sender = Sender::SOURCE_DFP;

/// A Fixed Supply PDO of `millivolts` and `milliamps`, every flag clear.
fn fixed(millivolts: u32, milliamps: u32) -> SourcePdo {
    SourcePdo::Fixed(FixedSupply {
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
    })
}

#[test]
fn table_6_23_bist_modes() {
    for (code, mode) in [
        (0b0101, BistMode::CarrierMode),
        (0b1000, BistMode::TestData),
        (0b1001, BistMode::SharedTestModeEntry),
        (0b1010, BistMode::SharedTestModeExit),
        (0b0111, BistMode::Other(0b0111)),
    ] {
        let bdo = code << 28 | 0x0ABC_DEF0;
        assert_eq!(BistMode::from_bits(bdo), mode);
        assert_eq!(mode.bits(), code << 28);
    }
}

#[test]
fn table_6_23_bist_mode_is_4_bits() {
    // BIST Mode is bits 31..28: a code is its low 4 bits, read or written.
    assert_eq!(BistMode::from_code(0x10 | 0b0101), BistMode::CarrierMode);
    assert_eq!(BistMode::from_code(0x10 | 0b0111), BistMode::Other(0b0111));
    assert_eq!(BistMode::Other(0x10 | 0b0111).code(), 0b0111);
    assert_eq!(BistMode::Other(0x10 | 0b0111).bits(), 0b0111 << 28);
    // Extended Alert Event Type is bits 3..0 (Table 6.25).
    assert_eq!(
        ExtendedAlert::from_code(0x10 | 2),
        ExtendedAlert::PowerButtonPress
    );
    assert_eq!(ExtendedAlert::Other(0x10 | 9).code(), 9);
}

#[test]
fn table_6_25_ado_reserved_bit_24_written_as_0() {
    let alert = Alert {
        type_of_alert: 0xFF,
        fixed_batteries: 0,
        hot_swappable_batteries: 0,
        extended_alert_type: 0,
    };
    assert_eq!(alert.bits(), 0xFE << 24);
    assert_eq!(Alert::from_bits(alert.bits()).bits(), alert.bits());
}

#[test]
fn table_6_24_bsdo_both_ways() {
    let status = BatteryStatus {
        present_capacity: Some(500),
        invalid_battery_reference: false,
        present: true,
        charging: Some(ChargingStatus::Idle),
    };
    let bsdo = 500 << 16 | 0b10 << 10 | 1 << 9;
    assert_eq!(status.bits(), bsdo);
    assert_eq!(BatteryStatus::from_bits(bsdo), status);
    let unknown = BatteryStatus {
        present_capacity: None,
        invalid_battery_reference: true,
        present: false,
        charging: None,
    };
    assert_eq!(unknown.bits(), 0xFFFF << 16 | 1 << 8);
    assert_eq!(BatteryStatus::from_bits(unknown.bits()), unknown);
}

#[test]
fn table_6_25_ado_read() {
    let ado = 1 << 31 | 1 << 29 | 1 << 25 | 1 << 24 | 0b0101 << 20 | 0b0010 << 16 | 2;
    let read = Alert::from_bits(ado);
    // Bit 24 is reserved and dropped.
    assert_eq!(
        read.type_of_alert,
        alert::EXTENDED_ALERT_EVENT | alert::SOURCE_INPUT_CHANGE | alert::BATTERY_STATUS_CHANGE
    );
    assert_eq!(read.fixed_batteries, 0b0101);
    assert_eq!(read.hot_swappable_batteries, 0b0010);
    assert_eq!(read.extended_alert(), ExtendedAlert::PowerButtonPress);
    assert_eq!(read.bits(), ado & !(1 << 24));
    for (code, event) in [
        (1, ExtendedAlert::PowerStateChange),
        (3, ExtendedAlert::PowerButtonRelease),
        (4, ExtendedAlert::ControllerInitiatedWake),
        (5, ExtendedAlert::SourceReducingCapabilities),
        (9, ExtendedAlert::Other(9)),
    ] {
        assert_eq!(Alert::from_bits(code).extended_alert(), event);
    }
}

#[test]
fn table_6_26_ccdo_cn() {
    let cn = CountryCode(*b"CN");
    assert_eq!(cn.bits(), 0x434E_0000);
    assert_eq!(CountryCode::from_bits(0x434E_FFFF), cn);
}

#[test]
fn table_6_27_eudo() {
    let enter = EnterUsb {
        mode: UsbMode::Usb4,
        usb4_drd: true,
        usb3_drd: false,
        cable_speed: UsbSpeed::Gen3,
        cable_type: CableType::ActiveRetimer,
        cable_current: Some(Milliamps(5000)),
        pcie: true,
        dp: true,
        tbt: false,
        host_present: true,
    };
    let eudo =
        0b010 << 28 | 1 << 26 | 0b011 << 21 | 0b01 << 19 | 0b11 << 17 | 1 << 16 | 1 << 15 | 1 << 13;
    assert_eq!(enter.bits(), eudo);
    assert_eq!(EnterUsb::from_bits(eudo), enter);
    // Invalid USB Mode and Cable Speed read as USB4 and Gen 4; Cable
    // Current 0b01 as no VBUS.
    let odd = EnterUsb::from_bits(0b111 << 28 | 0b111 << 21 | 0b01 << 17);
    assert_eq!(odd.mode, UsbMode::Usb4);
    assert_eq!(odd.cable_speed, UsbSpeed::Gen4);
    assert_eq!(odd.cable_current, None);
    assert_eq!(
        EnterUsb::from_bits(0b001 << 28 | 0b10 << 17).cable_current,
        Some(Milliamps(3000))
    );
    assert_eq!(EnterUsb::from_bits(0b001 << 28).mode, UsbMode::Usb3_2);
}

#[test]
fn figure_6_3_epr_request() {
    // EPR AVS at position 8 and an RDO for 28 V at 5 A.
    let apdo = SourcePdo::EprAvs(EprAvs {
        min_voltage: Millivolts(15_000),
        max_voltage: Millivolts(48_000),
        pdp: Milliwatts(240_000),
        peak_current: 0,
    });
    let rdo = 8 << 28 | 1 << 22 | (28_000 / 25) << 9 | 100;
    let message = Message::data(
        DataType::EprRequest,
        SOURCE,
        SpecRevision::V3,
        &[rdo, apdo.bits()],
    )
    .unwrap();
    let (request, pdo) = message.epr_request().unwrap();
    assert_eq!(pdo, apdo);
    assert_eq!(request.position(), 8);
    assert!(request.has(Request::EPR_CAPABLE));
    assert_eq!(
        request.power(),
        RequestedPower::Avs {
            voltage: Millivolts(28_000),
            current: Milliamps(5000),
        }
    );
    // The same RDO against a Fixed PDO reads as a Fixed request.
    let fixed_rdo = 9 << 28 | 300 << 10 | 300;
    let fixed_copy = fixed(28_000, 5000);
    let message = Message::data(
        DataType::EprRequest,
        SOURCE,
        SpecRevision::V3,
        &[fixed_rdo, fixed_copy.bits()],
    )
    .unwrap();
    let (request, _) = message.epr_request().unwrap();
    assert_eq!(
        request.power(),
        RequestedPower::Fixed {
            operating: Milliamps(3000),
            max_operating: Milliamps(3000),
        }
    );
    // 6.4.2.1.5: a Request points at 1..7 only, positions 8..11 need an
    // EPR_Request.
    assert_eq!(
        Message::data(DataType::Request, SOURCE, SpecRevision::V3, &[rdo]),
        None
    );
    let spr_rdo = rdo & !(0xF << 28) | 1 << 28;
    let plain = Message::data(DataType::Request, SOURCE, SpecRevision::V3, &[spr_rdo]).unwrap();
    assert_eq!(plain.epr_request(), None);
}

#[test]
fn table_6_28_eprmdo() {
    let enter = EprMode {
        action: EprModeAction::Enter,
        data: 140,
    };
    assert_eq!(enter.bits(), 0x01 << 24 | 140 << 16);
    assert_eq!(EprMode::from_bits(enter.bits() | 0xFFFF), enter);
    assert_eq!(enter.failure(), None);
    let failed = EprMode::from_bits(0x04 << 24 | 0x01 << 16);
    assert_eq!(failed.action, EprModeAction::EnterFailed);
    assert_eq!(failed.failure(), Some(EprEnterFailure::CableNotEprCapable));
    assert_eq!(
        EprMode::from_bits(0x04 << 24 | 0x05 << 16).failure(),
        Some(EprEnterFailure::PdoNotEprCapable)
    );
    // 8-bit actions: 0x41 is Invalid, kept as it is.
    assert_eq!(
        EprMode::from_bits(0x41 << 24).action,
        EprModeAction::Other(0x41)
    );
    assert_eq!(EprMode::from_bits(0x41 << 24).bits(), 0x41 << 24);
}

#[test]
fn tables_6_29_6_30_sido_read() {
    let info = SourceInfo {
        maximum_pdp: Milliwatts(100_000),
        present_pdp: Milliwatts(60_000),
        reported_pdp: Milliwatts(45_000),
        guaranteed_pdp: Milliwatts(65_000),
        dps: false,
    };
    let message = info.message(SOURCE, SpecRevision::V3).unwrap();
    let (sido1, sido2) = message.source_info().unwrap();
    assert_eq!(
        sido1,
        Sido1 {
            guaranteed: true,
            maximum_pdp: Milliwatts(100_000),
            present_pdp: Milliwatts(60_000),
            reported_pdp: Milliwatts(45_000),
        }
    );
    assert_eq!(
        sido2,
        Sido2 {
            guaranteed: true,
            dps: false,
            maximum_pdp: Milliwatts(100_000),
            guaranteed_pdp: Milliwatts(65_000),
        }
    );
    assert_eq!(SourceInfo::from_sidos(sido1, sido2), info);
    // Half watts in SIDO2; a managed port without DPS.
    let half = Sido2 {
        guaranteed: false,
        dps: false,
        maximum_pdp: Milliwatts(27_500),
        guaranteed_pdp: Milliwatts(500),
    };
    assert_eq!(half.bits(), 55 << 9 | 1);
    assert_eq!(Sido2::from_bits(half.bits()), half);
}

#[test]
fn table_6_29_sido1_pdp_in_1_w_steps_capped_at_255_w() {
    // 8-bit fields in 1 W units: 45.9 W is sent as 45 W, 300 W as 255 W.
    let sido1 = Sido1 {
        guaranteed: true,
        maximum_pdp: Milliwatts(300_000),
        present_pdp: Milliwatts(45_900),
        reported_pdp: Milliwatts(0),
    };
    assert_eq!(sido1.bits(), 1 << 31 | 255 << 16 | 45 << 8);
}

#[test]
fn table_6_16_epr_avs_pdp_in_1_w_steps_capped_at_255_w() {
    let avs = |pdp| {
        SourcePdo::EprAvs(EprAvs {
            min_voltage: Millivolts(15_000),
            max_voltage: Millivolts(48_000),
            pdp: Milliwatts(pdp),
            peak_current: 0,
        })
    };
    assert_eq!(avs(140_700).bits() & 0xFF, 140);
    assert_eq!(avs(300_000).bits() & 0xFF, 255);
    assert_eq!(SourcePdo::from_bits(avs(140_000).bits()), avs(140_000));
}

#[test]
fn table_6_31_rmdo_example() {
    // "Revision 3.2, Version 1.2 would be represented as: 0x32120000".
    assert_eq!(Revision::from_bits(0x3212_0000), Revision::IMPLEMENTED);
    assert_eq!(Revision::IMPLEMENTED.bits(), 0x3212_0000);
}

#[test]
fn table_6_52_cable_plug_status() {
    let status = CableStatus {
        internal_temp: 45,
        thermal_shutdown: true,
    };
    assert_eq!(status.bytes(), [45, 1]);
    // Bits 7..1 of the flags are reserved.
    assert_eq!(CableStatus::parse(&[45, 0xFF]), status);
}

#[test]
fn tables_6_53_6_54_battery_refs() {
    assert!(BatteryRef(3).is_valid() && !BatteryRef(3).is_hot_swappable());
    assert!(BatteryRef(4).is_hot_swappable());
    assert!(!BatteryRef(8).is_valid());
    assert_eq!(BatteryRef::parse(&[5]).bytes(), [5]);
}

#[test]
fn table_6_55_bcdb_both_ways() {
    let caps = BatteryCapabilities {
        vid: 0x1209,
        pid: 0x0001,
        design_capacity: 500,
        last_full_charge_capacity: 450,
        battery_type: 0,
    };
    let bytes = caps.bytes();
    assert_eq!(
        bytes,
        [0x09, 0x12, 0x01, 0x00, 0xF4, 0x01, 0xC2, 0x01, 0x00]
    );
    assert_eq!(BatteryCapabilities::parse(&bytes), caps);
}

#[test]
fn table_6_59_cidb() {
    let mut data = vec![b'D', b'E', 0, 0];
    data.extend_from_slice(b"Unsupported Code\0");
    let info = CountryInfo::parse(&data);
    assert_eq!(info.code, CountryCode(*b"DE"));
    assert_eq!(info.data.as_slice(), b"Unsupported Code\0");
    assert_eq!(info.bytes().as_slice(), data.as_slice());
}

#[test]
fn table_6_60_ccdb() {
    let data = [3, 0, b'U', b'S', b'D', b'E', b'C', b'N'];
    let codes = CountryCodes::parse(&data);
    assert_eq!(
        codes.0.as_slice(),
        &[
            CountryCode(*b"US"),
            CountryCode(*b"DE"),
            CountryCode(*b"CN")
        ]
    );
    assert_eq!(codes.bytes().as_slice(), &data);
    // Length past the data: as many as there are.
    assert_eq!(CountryCodes::parse(&[5, 0, b'U', b'S']).0.len(), 1);
}

#[test]
fn tables_6_62_6_63_ecdb() {
    for (kind, code) in [
        (ExtendedControlType::EprGetSourceCap, 1),
        (ExtendedControlType::EprGetSinkCap, 2),
        (ExtendedControlType::EprKeepAlive, 3),
        (ExtendedControlType::EprKeepAliveAck, 4),
    ] {
        let ecdb = ExtendedControl::new(kind);
        assert_eq!(ecdb.bytes(), [code, 0]);
        assert_eq!(ExtendedControl::parse(&[code, 0]), ecdb);
    }
    assert_eq!(
        ExtendedControl::parse(&[0, 7]).kind,
        ExtendedControlType::Other(0)
    );
}

#[test]
fn figure_6_8_epr_capabilities_positions() {
    // Five SPR PDOs, two zero filled positions, 28 V Fixed at position 8
    // and the EPR AVS APDO at 9: 36 bytes.
    let avs = SourcePdo::EprAvs(EprAvs {
        min_voltage: Millivolts(15_000),
        max_voltage: Millivolts(28_000),
        pdp: Milliwatts(140_000),
        peak_current: 0,
    });
    let objects = [
        fixed(5000, 3000).bits(),
        fixed(9000, 3000).bits(),
        fixed(15_000, 3000).bits(),
        fixed(20_000, 5000).bits(),
        0b11 << 30 | 0b10 << 28 | 300 << 10 | 225,
        0,
        0,
        fixed(28_000, 5000).bits(),
        avs.bits(),
    ];
    let data: Vec<u8> = objects.iter().flat_map(|o| o.to_le_bytes()).collect();
    assert_eq!(data.len(), 36);
    let pdos = epr_source_pdos(&data);
    assert_eq!(pdos.len(), 9);
    assert_eq!(pdos[0], Some(fixed(5000, 3000)));
    assert_eq!(pdos[5], None);
    assert_eq!(pdos[6], None);
    assert_eq!(pdos[7], Some(fixed(28_000, 5000)));
    assert_eq!(pdos[8], Some(avs));
    let sink = EprAvsSink {
        min_voltage: Millivolts(15_000),
        max_voltage: Millivolts(28_000),
        max_power: Milliwatts(100_000),
    };
    let mut sink_data = [0u8; 32];
    sink_data[28..32].copy_from_slice(&SinkPdo::EprAvs(sink).bits().to_le_bytes());
    let sink_pdos = epr_sink_pdos(&sink_data);
    assert_eq!(sink_pdos[7], Some(SinkPdo::EprAvs(sink)));
    assert!(sink_pdos[..7].iter().all(Option::is_none));
}

#[test]
fn table_6_64_vdem_header() {
    let vdem = VendorDefinedExtended {
        svid: 0x1209,
        command: 0x1234,
    };
    let mut data = vdem.bytes().to_vec();
    assert_eq!(data, [0x09, 0x12, 0x34, 0x12]);
    data.extend_from_slice(&[1, 2, 3]);
    assert_eq!(VendorDefinedExtended::parse(&data), vdem);
    assert_eq!(VendorDefinedExtended::vendor_data(&data), &[1, 2, 3]);
    // Bit 15 of the command space is reserved.
    assert_eq!(
        VendorDefinedExtended::parse(&[0x09, 0x12, 0x34, 0x92]).command,
        0x1234
    );
}

/// Every object read from any bits and written again reads the same: what a
/// decoder shows is what goes back on the wire.
/// The crate's own behaviour, not a rule of the spec.
#[test]
fn every_object_reads_back_from_its_bits() {
    use ok_usbc_pd::message::vdo::{
        ActiveCableVdo1, ActiveCableVdo2, DfpVdo, IdHeader, PassiveCableVdo, ProductVdo, SvidsVdo,
        UfpVdo, VpdVdo,
    };
    use rand::rngs::StdRng;
    use rand::{RngExt, SeedableRng};

    macro_rules! round_trip {
        ($bits:expr, $($kind:ty),*) => {
            $(
                let read = <$kind>::from_bits($bits);
                assert_eq!(<$kind>::from_bits(read.bits()), read, "{:08X}", $bits);
            )*
        };
    }
    let mut rng = StdRng::seed_from_u64(64);
    for _ in 0..200_000 {
        let bits: u32 = rng.random();
        round_trip!(
            bits,
            SourcePdo,
            SinkPdo,
            BatteryStatus,
            Alert,
            BistMode,
            CountryCode,
            EnterUsb,
            EprMode,
            Revision,
            Sido1,
            Sido2,
            IdHeader,
            ProductVdo,
            UfpVdo,
            DfpVdo,
            PassiveCableVdo,
            ActiveCableVdo1,
            ActiveCableVdo2,
            VpdVdo,
            SvidsVdo
        );
        let pdo = SourcePdo::from_bits(rng.random());
        if let Some(request) = Request::parse_for(bits, &pdo) {
            assert_eq!(request.bits(), bits);
        }
    }
}
