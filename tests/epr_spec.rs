//! EPR and the cable plugs as pure logic, against PD 3.2: the messages
//! (6.4.8, 6.4.9, 6.5.1, 6.5.17 to 6.5.19), the source's EPR caps and
//! contracts (3.2.5.3, Tables 3.5, 3.6, 4.6), the sink's choice (6.5.18,
//! Table 6.22) and the cable's EPR check (7.30.1). Each test names the
//! section or table it checks.

#[cfg(feature = "defmt")]
mod defmt_host;

use embassy_time::Duration;
use ok_usbc_pd::message::Message;
use ok_usbc_pd::message::blocks::{
    ExtendedControl, ExtendedControlType, epr_capabilities, epr_source_pdos,
};
use ok_usbc_pd::message::extended::{Chunks, MAX_CHUNK_BYTES};
use ok_usbc_pd::message::header::{DataType, ExtendedType, Sender, SpecRevision};
use ok_usbc_pd::message::objects::{EprEnterFailure, EprMode, EprModeAction};
use ok_usbc_pd::message::pdo::{
    EprAvs, EprAvsSink, FastRoleSwap, FixedSink, FixedSupply, Pps, SinkPdo, SourcePdo, SprAvs,
};
use ok_usbc_pd::message::rdo::{Request, RequestedPower};
use ok_usbc_pd::message::vdm::Identity;
use ok_usbc_pd::message::vdo::{
    ActiveCableVdo1, ActiveCableVdo2, CableCapabilities, CableEnd, DiscoveredIdentity, IdHeader,
    PassiveCableVdo, ProductTypeVdos, UsbSpeed,
};
use ok_usbc_pd::sink::epr::SinkEpr;
use ok_usbc_pd::sink::policy::choose;
use ok_usbc_pd::sink::{SinkConfig, SinkConfigError, SinkContractKind, SinkPdp, Want};
use ok_usbc_pd::source::epr::{self, SourceEpr};
use ok_usbc_pd::source::{
    PpsRange, Queries, SourceConfig, SourceConfigError, SourceContract, SourceContractKind,
};
use ok_usbc_pd::units::{Milliamps, Millivolts, Milliwatts};

/// The sender of the messages built here: a port on SOP that is a Source and a
/// DFP.
const SENDER: Sender = Sender::SOURCE_DFP;

/// A Fixed Supply PDO of `voltage` in mV and `current` in mA, every flag clear.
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

/// An EPR AVS PDO from 15 V to `max` in mV, with the PDP `pdp` in W and no peak
/// current.
fn epr_avs(max: u32, pdp: u32) -> SourcePdo {
    SourcePdo::EprAvs(EprAvs {
        min_voltage: Millivolts(15000),
        max_voltage: Millivolts(max),
        pdp: Milliwatts(pdp * 1000),
        peak_current: 0,
    })
}

// Messages.

/// 6.5.1: a data block over 26 bytes goes in chunks of 26 with the whole
/// Data Size in each header; `Chunks` puts it back together. Security_Request
/// carries any bytes (6.5.9).
#[test]
fn chunked_data_block_round_trip_6_5_1() {
    let data: Vec<u8> = (0..44).collect();
    let kind = ExtendedType::SecurityRequest;
    assert_eq!(Message::chunk_count(data.len()), 2);
    assert_eq!(Message::chunk_count(0), 1);
    let first = Message::extended_chunk(kind, SENDER, SpecRevision::V3, &data, 0).unwrap();
    let header = first.extended_header().unwrap();
    assert!(header.chunked && !header.request_chunk);
    assert_eq!((header.chunk_number, header.data_size), (0, 44));
    assert_eq!(first.chunk_data().len(), MAX_CHUNK_BYTES);
    let second = Message::extended_chunk(kind, SENDER, SpecRevision::V3, &data, 1).unwrap();
    assert_eq!(second.extended_header().unwrap().chunk_number, 1);
    // 18 bytes and the extended header, padded to 5 data objects.
    assert_eq!(second.header().objects(), 5);
    assert!(Message::extended_chunk(kind, SENDER, SpecRevision::V3, &data, 2).is_none());
    let mut chunks = Chunks::start(&first).unwrap();
    assert_eq!(chunks.wanted(), Some(1));
    chunks.add(&second).unwrap();
    assert!(chunks.is_complete());
    assert_eq!(chunks.data(), &data[..]);
    let request = Message::chunk_request(kind, 1, Sender::SINK_UFP, SpecRevision::V3).unwrap();
    assert_eq!(request.requested_chunk(), Some(1));
    assert_eq!(first.requested_chunk(), None);
    // Up to 26 bytes chunk 0 is the single chunk message.
    assert_eq!(
        Message::extended_chunk(kind, SENDER, SpecRevision::V3, &data[..20], 0),
        Message::extended(kind, SENDER, SpecRevision::V3, &data[..20])
    );
}

/// Table 6.28: the EPRMDO of each action, Enter with the Operational PDP,
/// Enter Failed with its reason, the others with Data 0.
#[test]
fn epr_mode_data_object_table_6_28() {
    let enter = EprMode::enter(140)
        .message(Sender::SINK_UFP, SpecRevision::V3)
        .unwrap();
    assert!(enter.is(DataType::EprMode));
    assert_eq!(enter.object(0), Some(0x01 << 24 | 140 << 16));
    assert_eq!(enter.epr_mode(), Some(EprMode::enter(140)));
    let codes = [
        (EprEnterFailure::Unknown, 0x00),
        (EprEnterFailure::CableNotEprCapable, 0x01),
        (EprEnterFailure::NotVconnSource, 0x02),
        (EprEnterFailure::RdoNotEprCapable, 0x03),
        (EprEnterFailure::SourceUnable, 0x04),
        (EprEnterFailure::PdoNotEprCapable, 0x05),
    ];
    for (failure, code) in codes {
        let mode = EprMode::enter_failed(failure);
        assert_eq!(mode.bits(), 0x04 << 24 | code << 16);
        assert_eq!(EprMode::from_bits(mode.bits()).failure(), Some(failure));
    }
    for (action, code) in [
        (EprModeAction::EnterAcknowledged, 0x02),
        (EprModeAction::EnterSucceeded, 0x03),
        (EprModeAction::Exit, 0x05),
    ] {
        assert_eq!(EprMode::action(action).bits(), code << 24);
    }
    assert_eq!(
        Message::control(
            ok_usbc_pd::message::header::ControlType::Accept,
            SENDER,
            SpecRevision::V3
        )
        .unwrap()
        .epr_mode(),
        None
    );
}

/// Figure 6.3: EPR_Request is the RDO, then the copy of the PDO it asks
/// for; read back against that copy.
#[test]
fn epr_request_figure_6_3() {
    let pdo = fixed(48000, 5000);
    let rdo = Request::new(
        10,
        RequestedPower::Fixed {
            operating: Milliamps(5000),
            max_operating: Milliamps(5000),
        },
        Request::EPR_CAPABLE,
    );
    let message =
        Message::epr_request_message(&rdo, pdo, Sender::SINK_UFP, SpecRevision::V3).unwrap();
    assert!(message.is(DataType::EprRequest));
    assert_eq!(message.header().objects(), 2);
    let (read, copy) = message.epr_request().unwrap();
    assert_eq!(copy, pdo);
    assert_eq!(read.bits(), rdo.bits());
    assert_eq!(read.position(), 10);
}

/// Tables 6.62, 6.63: Extended_Control of each type, 2 bytes, Data 0.
#[test]
fn extended_control_table_6_62() {
    for (kind, code) in [
        (ExtendedControlType::EprGetSourceCap, 1),
        (ExtendedControlType::EprGetSinkCap, 2),
        (ExtendedControlType::EprKeepAlive, 3),
        (ExtendedControlType::EprKeepAliveAck, 4),
    ] {
        let message = ExtendedControl::new(kind)
            .message(SENDER, SpecRevision::V3)
            .unwrap();
        assert!(message.is(ExtendedType::ExtendedControl));
        assert_eq!(message.extended_data(), Some(&[code, 0][..]));
        assert!(message.is_extended_control(kind));
        assert_eq!(message.extended_control().unwrap().kind, kind);
    }
}

/// Figures 6.8 and 6.9: the SPR PDOs, zeros to position 7 when EPR PDOs
/// follow, the EPR PDOs from position 8; the 140 W example has Data Size
/// 36. Without EPR PDOs no padding.
#[test]
fn epr_capabilities_layout_figures_6_8_6_9() {
    let spr: Vec<u32> = [
        fixed(5000, 3000),
        fixed(9000, 3000),
        fixed(15000, 3000),
        fixed(20000, 5000),
        SourcePdo::SprAvs(SprAvs {
            max_current_15v: Milliamps(3000),
            max_current_20v: Milliamps(5000),
            peak_current: 0,
        }),
    ]
    .iter()
    .map(|pdo| pdo.bits())
    .collect();
    let epr = [fixed(28000, 5000).bits(), epr_avs(28000, 140).bits()];
    let block = epr_capabilities(&spr, &epr);
    assert_eq!(block.len(), 36);
    let pdos = epr_source_pdos(&block);
    assert_eq!(pdos.len(), 9);
    assert_eq!((pdos[5], pdos[6]), (None, None));
    assert_eq!(pdos[7], Some(fixed(28000, 5000)));
    assert_eq!(pdos[8], Some(epr_avs(28000, 140)));
    assert_eq!(epr_capabilities(&spr, &[]).len(), 20);
}

/// Reads the cable capabilities `DiscoveredIdentity::cable` gives for `vdos`;
/// the ID Header and the other fields are zero.
fn cable(vdos: ProductTypeVdos) -> CableCapabilities {
    let identity = DiscoveredIdentity {
        id_header: IdHeader::from_bits(0),
        xid: 0,
        product: ok_usbc_pd::message::vdo::ProductVdo::from_bits(0),
        product_type_vdos: vdos,
    };
    identity.cable().unwrap()
}

/// A Passive Cable VDO of `current` in mA, with the Maximum VBUS Voltage 50 V
/// and EPR Capable bits as given; the other fields are fixed.
fn passive(current: u32, max_vbus_50v: bool, epr_capable: bool) -> PassiveCableVdo {
    PassiveCableVdo {
        hw_version: 0,
        fw_version: 0,
        vdo_version: 0,
        far_end: CableEnd::TypeC,
        epr_capable,
        latency: 1,
        vconn_required: false,
        max_vbus_50v,
        vbus_current: Milliamps(current),
        highest_speed: UsbSpeed::Usb2,
    }
}

/// 7.30.1 step 6: an EPR cable is 50 V, 5 A and EPR Capable (Tables 6.42,
/// 6.43); an active one needs VBUS through it, and tells of its SOP''
/// controller and temperatures (Table 6.44).
#[test]
fn cable_epr_check_7_30_1_step_6() {
    assert!(cable(ProductTypeVdos::PassiveCable(passive(5000, true, true))).epr());
    assert!(!cable(ProductTypeVdos::PassiveCable(passive(3000, true, true))).epr());
    assert!(!cable(ProductTypeVdos::PassiveCable(passive(5000, false, true))).epr());
    assert!(!cable(ProductTypeVdos::PassiveCable(passive(5000, true, false))).epr());
    let vdo1 = ActiveCableVdo1 {
        hw_version: 0,
        fw_version: 0,
        vdo_version: 0b011,
        far_end: CableEnd::TypeC,
        epr_capable: true,
        latency: 1,
        both_ends_active: true,
        max_vbus_50v: true,
        sbu_supported: false,
        sbu_active: false,
        vbus_current: Milliamps(5000),
        vbus_through_cable: true,
        sop_double_prime: true,
        highest_speed: UsbSpeed::Gen2,
    };
    let vdo2 = ActiveCableVdo2::from_bits(70 << 24 | 80 << 16);
    let active = cable(ProductTypeVdos::ActiveCable(vdo1, vdo2));
    assert!(active.epr() && active.active && active.sop_double_prime);
    assert_eq!(active.max_operating_temperature, Some(70));
    assert_eq!(active.shutdown_temperature, Some(80));
    let no_vbus = ActiveCableVdo1 {
        vbus_through_cable: false,
        ..vdo1
    };
    let without = cable(ProductTypeVdos::ActiveCable(no_vbus, vdo2));
    assert!(!without.epr());
    assert_eq!(without.current, Milliamps(3000));
}

// The source.

/// A valid SPR source configuration (a PPS, AVS on, PDP 100 W). The EPR part is
/// checked against it.
fn spr_config() -> SourceConfig {
    SourceConfig {
        fixed: [5000, 9000, 15000, 20000]
            .into_iter()
            .map(Millivolts)
            .collect(),
        max_current: Milliamps(5000),
        avs: true,
        unconstrained_power: true,
        pps: Some(PpsRange {
            min: Millivolts(5000),
            max: Millivolts(21000),
        }),
        pdp: 100,
        identity: Identity {
            vid: 0xFFFF,
            pid: 0,
            xid: 0,
            bcd_device: 0,
        },
        fw_version: 1,
        hw_version: 1,
        manufacturer: heapless::Vec::new(),
        first_caps_delay: Duration::from_millis(150),
        queries: Queries::ALL,
    }
}

/// The EPR part of a source configuration: the EPR Fixed voltages `fixed` in mV
/// and the Port Maximum PDP `pdp` in W.
fn source_epr(fixed: &[u32], pdp: u32) -> SourceEpr {
    SourceEpr {
        fixed: fixed.iter().copied().map(Millivolts).collect(),
        pdp,
    }
}

/// Table 3.5: 28 V always, 36 V above 140 W, 48 V above 180 W, none that
/// is not required; 3.2.5.3: 101 to 240 W; 3.2.4 item 5 and 3.2.5.3 items
/// 4 and 6: 5, 9, 15, 20 V at 5 A and 100 W in SPR, the 20 V Prog PPS.
#[test]
fn source_epr_config_table_3_5() {
    let config = spr_config();
    assert_eq!(source_epr(&[28000], 140).validate(&config), Ok(()));
    assert_eq!(source_epr(&[28000, 36000], 180).validate(&config), Ok(()));
    assert_eq!(
        source_epr(&[28000, 36000, 48000], 240).validate(&config),
        Ok(())
    );
    for (fixed, pdp) in [
        (&[28000, 36000][..], 140),
        (&[28000][..], 141),
        (&[28000, 36000][..], 181),
        (&[36000, 48000][..], 240),
        (&[28000, 48000][..], 240),
    ] {
        assert_eq!(
            source_epr(fixed, pdp).validate(&config),
            Err(SourceConfigError::EprFixed),
            "{fixed:?} {pdp}"
        );
    }
    for pdp in [100, 241] {
        assert_eq!(
            source_epr(&[28000], pdp).validate(&config),
            Err(SourceConfigError::EprPdp)
        );
    }
    let mut optional = spr_config();
    optional.fixed = [5000, 9000, 12000, 15000, 20000]
        .into_iter()
        .map(Millivolts)
        .collect();
    assert_eq!(
        source_epr(&[28000], 140).validate(&optional),
        Err(SourceConfigError::EprSpr)
    );
    let mut three_amps = spr_config();
    three_amps.max_current = Milliamps(3000);
    three_amps.pdp = 60;
    assert_eq!(
        source_epr(&[28000], 140).validate(&three_amps),
        Err(SourceConfigError::EprSpr)
    );
    let mut pps11 = spr_config();
    pps11.pps = Some(PpsRange {
        min: Millivolts(5000),
        max: Millivolts(11000),
    });
    assert_eq!(
        source_epr(&[28000], 140).validate(&pps11),
        Err(SourceConfigError::EprPps)
    );
    let range = ok_usbc_pd::power::SupplyRange {
        min_voltage: Millivolts(3300),
        max_voltage: Millivolts(36000),
        max_current: Milliamps(5000),
    };
    assert_eq!(source_epr(&[28000, 36000], 180).fits(&range), Ok(()));
    assert_eq!(
        source_epr(&[28000, 36000, 48000], 240).fits(&range),
        Err(SourceConfigError::BeyondSupply)
    );
}

/// Table 3.6: each EPR Fixed PDO at min(5 A, PDP / voltage), EPR AVS from
/// 15 V to the highest at the present PDP; below 5 A the PDP is what 28 V
/// carries.
#[test]
fn source_epr_caps_table_3_6() {
    let epr = source_epr(&[28000, 36000, 48000], 240);
    assert_eq!(
        epr::caps(&epr, Milliamps(5000))[..],
        [
            fixed(28000, 5000),
            fixed(36000, 5000),
            fixed(48000, 5000),
            epr_avs(48000, 240)
        ]
    );
    let epr200 = source_epr(&[28000, 36000, 48000], 200);
    assert_eq!(
        epr::caps(&epr200, Milliamps(5000))[..],
        [
            fixed(28000, 5000),
            fixed(36000, 5000),
            fixed(48000, 4160),
            epr_avs(48000, 200)
        ]
    );
    assert_eq!(epr::present_pdp(&epr, Milliamps(3000)), 84);
    assert_eq!(
        epr::caps(&epr, Milliamps(3000))[..],
        [
            fixed(28000, 3000),
            fixed(36000, 2330),
            fixed(48000, 1750),
            epr_avs(48000, 84)
        ]
    );
}

/// An RDO for the AVS PDO at `position`, `voltage` in mV and `current` in mA,
/// with EPR Capable set.
fn avs_request(position: u8, voltage: u32, current: u32) -> Request {
    Request::new(
        position,
        RequestedPower::Avs {
            voltage: Millivolts(voltage),
            current: Milliamps(current),
        },
        Request::EPR_CAPABLE,
    )
}

/// 3.2.5.3 item 7, 4.1.3.2.4: the EPR AVS gives min(5 A, PDP / voltage)
/// from 15 V up in 100 mV steps; an EPR Fixed PDO is read as a Fixed one;
/// EPR positions start at 8 (6.5.18).
#[test]
fn source_epr_contract_3_2_5_3() {
    let spr = [fixed(5000, 3000), fixed(20000, 5000)];
    let epr_caps = [fixed(28000, 5000), epr_avs(48000, 200)];
    let contract = |request: &Request| epr::contract(request, &spr, &epr_caps, SpecRevision::V3);
    let at_48v = contract(&avs_request(9, 48000, 4150)).unwrap();
    assert_eq!(at_48v.kind, SourceContractKind::EprAvs);
    assert!(at_48v.epr && !at_48v.is_spr());
    assert!(contract(&avs_request(9, 48000, 4200)).is_none());
    assert!(contract(&avs_request(9, 15000, 5000)).is_some());
    assert!(contract(&avs_request(9, 14900, 1000)).is_none());
    // Bits 10..9 set (Table 6.22): 30.05 V, off the 100 mV step. `new` rounds
    // it down, so the RDO is built from bits.
    let off_step = avs_request(9, 30000, 1000).bits() | 0b10 << 9;
    let off_step = Request::parse_for(off_step, &epr_caps[1]).unwrap();
    assert!(contract(&off_step).is_none());
    let fixed28 = Request::new(
        8,
        RequestedPower::Fixed {
            operating: Milliamps(5000),
            max_operating: Milliamps(5000),
        },
        Request::EPR_CAPABLE,
    );
    let at_28v = contract(&fixed28).unwrap();
    assert_eq!(
        (at_28v.kind, at_28v.voltage),
        (SourceContractKind::Fixed, Millivolts(28000))
    );
    let spr_in_epr = Request::new(
        2,
        RequestedPower::Fixed {
            operating: Milliamps(3000),
            max_operating: Milliamps(3000),
        },
        0,
    );
    let at_20v = contract(&spr_in_epr).unwrap();
    assert!(at_20v.epr && at_20v.is_spr());
    // Positions 3 to 7 are unused, 10 is past the end.
    assert!(contract(&avs_request(3, 20000, 1000)).is_none());
    assert!(contract(&avs_request(10, 20000, 1000)).is_none());
    assert!(epr::still_offered(&at_48v, &spr, &epr_caps));
    assert!(!epr::still_offered(
        &at_48v,
        &spr,
        &[fixed(28000, 5000), epr_avs(48000, 140)]
    ));
}

/// Table 4.6: a transition that begins or ends in EPR Mode has tSrcReady
/// 720 ms; within the EPR AVS a step over vAvsSmallStep has
/// tAvsSrcTransLarge (700 ms), a small one tAvsSrcTransSmall (50 ms).
#[test]
fn epr_transition_times_table_4_6() {
    let contract = |kind, position, voltage, epr| SourceContract {
        kind,
        position,
        voltage: Millivolts(voltage),
        operating: Milliamps(1000),
        limit: Milliamps(1000),
        epr,
    };
    let ms = Duration::from_millis;
    let spr20 = contract(SourceContractKind::Fixed, 4, 20000, false);
    let epr28 = contract(SourceContractKind::Fixed, 8, 28000, true);
    let avs30 = contract(SourceContractKind::EprAvs, 11, 30000, true);
    let avs30_5 = contract(SourceContractKind::EprAvs, 11, 30500, true);
    let avs40 = contract(SourceContractKind::EprAvs, 11, 40000, true);
    assert_eq!(epr28.transition_time(Some(&spr20)), ms(720));
    assert_eq!(spr20.transition_time(Some(&epr28)), ms(720));
    assert_eq!(spr20.transition_time(None), ms(285));
    assert_eq!(avs30.transition_time(Some(&epr28)), ms(720));
    assert_eq!(avs30_5.transition_time(Some(&avs30)), ms(50));
    assert_eq!(avs40.transition_time(Some(&avs30)), ms(700));
}

// The sink.

/// A Fixed sink PDO of `voltage` in mV and operational `current` in mA, every
/// flag clear and no Fast Role Swap.
fn fixed_sink(voltage: u32, current: u32) -> SinkPdo {
    SinkPdo::Fixed(FixedSink {
        voltage: Millivolts(voltage),
        max_current: Milliamps(current),
        dual_role_power: false,
        higher_capability: false,
        unconstrained_power: false,
        usb_communications_capable: false,
        dual_role_data: false,
        fast_role_swap: FastRoleSwap::NotSupported,
    })
}

/// The SPR part of an EPR sink: the configuration the EPR choice and
/// EPR_Sink_Capabilities start from.
fn sink_config() -> SinkConfig {
    SinkConfig {
        pdos: heapless::Vec::from_slice(&[fixed_sink(5000, 3000), fixed_sink(20000, 5000)])
            .unwrap(),
        want: Want::MostPower {
            max_voltage: Millivolts(48000),
        },
        usb_communications_capable: false,
        no_usb_suspend: false,
        identity: Identity {
            vid: 0xFFFF,
            pid: 0,
            xid: 0,
            bcd_device: 0,
        },
        fw_version: 1,
        hw_version: 1,
        manufacturer: heapless::Vec::new(),
        pdp: SinkPdp {
            minimum: 5,
            operational: 60,
            maximum: 100,
        },
    }
}

/// The EPR part of a sink configuration: `pdos` and the Operational PDP
/// `operational` in W, with a minimum of 15 W and a maximum of 240 W.
fn sink_epr(pdos: &[SinkPdo], operational: u8) -> SinkEpr {
    SinkEpr {
        pdos: heapless::Vec::from_slice(pdos).unwrap(),
        pdp: SinkPdp {
            minimum: 15,
            operational,
            maximum: 240,
        },
    }
}

/// An EPR AVS sink PDO from `min` to `max` in mV, at 240 W.
fn sink_avs(min: u32, max: u32) -> SinkPdo {
    SinkPdo::EprAvs(EprAvsSink {
        min_voltage: Millivolts(min),
        max_voltage: Millivolts(max),
        max_power: Milliwatts(240_000),
    })
}

/// 6.5.19, Tables 3.5 and 4.4: EPR Fixed PDOs of 28, 36, 48 V by voltage,
/// at most one EPR AVS 15-48 V last; Table 6.61: the EPR PDP up to 240 W.
#[test]
fn sink_epr_config_6_5_19() {
    let ok = sink_epr(
        &[
            fixed_sink(28000, 5000),
            fixed_sink(48000, 5000),
            sink_avs(15000, 48000),
        ],
        140,
    );
    assert_eq!(ok.validate(), Ok(()));
    for pdos in [
        &[][..],
        &[fixed_sink(30000, 5000)][..],
        &[fixed_sink(48000, 5000), fixed_sink(28000, 5000)][..],
        &[fixed_sink(28000, 6000)][..],
        &[sink_avs(15000, 48000), fixed_sink(28000, 5000)][..],
        &[sink_avs(10000, 48000)][..],
        &[sink_avs(15000, 50000)][..],
        &[fixed_sink(20000, 5000)][..],
    ] {
        assert_eq!(
            sink_epr(pdos, 140).validate(),
            Err(SinkConfigError::EprPdos),
            "{pdos:?}"
        );
    }
    assert_eq!(
        sink_epr(&[fixed_sink(28000, 5000)], 0).validate(),
        Err(SinkConfigError::EprPdp)
    );
    let mut over = sink_epr(&[fixed_sink(28000, 5000)], 140);
    over.pdp.maximum = 241;
    assert_eq!(over.validate(), Err(SinkConfigError::EprPdp));
}

/// 6.5.18: in EPR Mode the EPR PDOs count from position 8; the RDO carries
/// EPR Capable (6.4.2.1.10) and the Choice the PDO copy (Figure 6.3).
#[test]
fn sink_chooses_from_the_epr_caps_6_5_18() {
    let spr = [fixed(5000, 3000), fixed(20000, 5000)];
    let epr_caps = [fixed(28000, 5000), fixed(48000, 5000), epr_avs(48000, 240)];
    let config = sink_config();
    let most = Want::MostPower {
        max_voltage: Millivolts(48000),
    };
    let choice = ok_usbc_pd::sink::epr::choose(&spr, &epr_caps, &most, &config).unwrap();
    assert_eq!(choice.contract.position, 9);
    assert_eq!(choice.contract.voltage, Millivolts(48000));
    assert_eq!(choice.pdo, fixed(48000, 5000));
    assert!(choice.request.has(Request::EPR_CAPABLE));
    // SPR choose sees no EPR PDO and sets no EPR Capable.
    let spr_choice = choose(&spr, &most, &config).unwrap();
    assert_eq!(spr_choice.contract.position, 2);
    assert!(!spr_choice.request.has(Request::EPR_CAPABLE));
    // The EPR AVS: at 48 V, 240 W carries 5 A; a want over it is a mismatch.
    let avs = Want::Avs {
        voltage: Millivolts(36050),
        current: Milliamps(5000),
    };
    let choice = ok_usbc_pd::sink::epr::choose(&spr, &epr_caps, &avs, &config).unwrap();
    assert_eq!(choice.contract.kind, SinkContractKind::Avs);
    assert_eq!(
        (choice.contract.position, choice.contract.voltage),
        (10, Millivolts(36000))
    );
    assert_eq!(
        choice.request.power(),
        RequestedPower::Avs {
            voltage: Millivolts(36000),
            current: Milliamps(5000)
        }
    );
    let epr200 = [epr_avs(48000, 200)];
    let over = Want::Avs {
        voltage: Millivolts(48000),
        current: Milliamps(5000),
    };
    let choice = ok_usbc_pd::sink::epr::choose(&spr, &epr200, &over, &config).unwrap();
    assert_eq!(choice.contract.current, Milliamps(4150));
    assert!(choice.request.has(Request::CAPABILITY_MISMATCH));
}

/// 4.1.3.2.4 and Table 6.22: the current of an EPR AVS APDO is
/// min(5 A, PDP / voltage) rounded down to the RDO's 50 mA, one rule for
/// both ends: the source accepts exactly what the sink can ask for, and
/// the sink's Capability Mismatch is judged against the same number.
#[test]
fn avs_current_is_one_rule_for_both_ends_table_6_22() {
    let SourcePdo::EprAvs(avs) = epr_avs(48000, 140) else {
        unreachable!()
    };
    // 140 W / 36 V = 3888 mA, down to 3850.
    assert_eq!(avs.current_at(Millivolts(36000)), Some(Milliamps(3850)));
    assert_eq!(avs.current_at(Millivolts(15000)), Some(Milliamps(5000)));
    assert_eq!(avs.current_at(Millivolts(14900)), None);
    assert_eq!(avs.current_at(Millivolts(48100)), None);
    let spr = [fixed(5000, 3000), fixed(20000, 5000)];
    let epr_caps = [fixed(28000, 5000), epr_avs(48000, 140)];
    let contract = |request: &Request| epr::contract(request, &spr, &epr_caps, SpecRevision::V3);
    // `Request::new` writes the current in 50 mA units: 3850 is the most
    // a sink can ask for here, 3900 the least over it.
    assert!(contract(&avs_request(9, 36000, 3850)).is_some());
    assert!(contract(&avs_request(9, 36000, 3900)).is_none());
    let config = sink_config();
    let want = |current| Want::Avs {
        voltage: Millivolts(36000),
        current: Milliamps(current),
    };
    let exact = ok_usbc_pd::sink::epr::choose(&spr, &epr_caps, &want(3850), &config).unwrap();
    assert_eq!(exact.contract.current, Milliamps(3850));
    assert!(!exact.request.has(Request::CAPABILITY_MISMATCH));
    // 3870 mA is over what the source gives, though under 3888.
    let over = ok_usbc_pd::sink::epr::choose(&spr, &epr_caps, &want(3870), &config).unwrap();
    assert_eq!(over.contract.current, Milliamps(3850));
    assert!(over.request.has(Request::CAPABILITY_MISMATCH));
    // The SPR tiers through the same method (Table 6.15).
    let spr_avs = SprAvs {
        max_current_15v: Milliamps(3000),
        max_current_20v: Milliamps(5000),
        peak_current: 0,
    };
    assert_eq!(spr_avs.current_at(Millivolts(12000)), Some(Milliamps(3000)));
    assert_eq!(spr_avs.current_at(Millivolts(15000)), Some(Milliamps(5000)));
    assert_eq!(spr_avs.current_at(Millivolts(8900)), None);
}

/// Table 6.15 and Table 3.1 note 2: the SPR AVS gives the 15 V tier's
/// current up to 15 V, the 20 V tier's above, either at exactly 15 V.
#[test]
fn sink_spr_avs_tiers_table_6_15() {
    let spr = [
        fixed(5000, 3000),
        fixed(15000, 3000),
        fixed(20000, 5000),
        SourcePdo::SprAvs(SprAvs {
            max_current_15v: Milliamps(3000),
            max_current_20v: Milliamps(5000),
            peak_current: 0,
        }),
        SourcePdo::Pps(Pps {
            min_voltage: Millivolts(5000),
            max_voltage: Millivolts(21000),
            max_current: Milliamps(5000),
            power_limited: false,
        }),
    ];
    let config = sink_config();
    let want = |voltage, current| Want::Avs {
        voltage: Millivolts(voltage),
        current: Milliamps(current),
    };
    let at = |voltage, current| choose(&spr, &want(voltage, current), &config).unwrap();
    assert_eq!(at(12000, 5000).contract.current, Milliamps(3000));
    assert_eq!(at(15000, 5000).contract.current, Milliamps(5000));
    assert_eq!(at(18000, 5000).contract.current, Milliamps(5000));
    assert_eq!(at(18000, 5000).contract.position, 4);
    // Out of 9-20 V: vSafe5V with Capability Mismatch.
    let low = at(8000, 1000);
    assert_eq!(low.contract.position, 1);
    assert!(low.request.has(Request::CAPABILITY_MISMATCH));
}

/// Table 6.15, Table 6.22: the SPR AVS APDO gives its current in 10 mA, an
/// AVS RDO asks in 50 mA: 3020 mA is 3000 mA to both sides, and a wish of
/// 3010 mA is over it (Capability Mismatch), as for EPR AVS.
#[test]
fn spr_avs_current_in_rdo_units_table_6_22() {
    let spr_avs = SprAvs {
        max_current_15v: Milliamps(3020),
        max_current_20v: Milliamps(0),
        peak_current: 0,
    };
    assert_eq!(spr_avs.current_at(Millivolts(12000)), Some(Milliamps(3000)));
    let spr = [
        fixed(5000, 3000),
        fixed(15000, 3020),
        SourcePdo::SprAvs(spr_avs),
    ];
    let want = Want::Avs {
        voltage: Millivolts(12000),
        current: Milliamps(3010),
    };
    let choice = choose(&spr, &want, &sink_config()).unwrap();
    assert_eq!(choice.contract.current, Milliamps(3000));
    assert!(choice.request.has(Request::CAPABILITY_MISMATCH));
}

/// 7.30.7.3: an EPR PDO in positions 1 to 7 makes the caps invalid; else
/// the SPR part and the EPR part, the zero padding dropped (6.5.18).
#[test]
fn sink_reads_epr_caps_7_30_7_3() {
    let spr = [fixed(5000, 3000).bits(), fixed(20000, 5000).bits()];
    let epr_caps = [fixed(28000, 5000).bits(), epr_avs(28000, 140).bits()];
    let (read_spr, read_epr) =
        ok_usbc_pd::sink::epr::source_caps(&epr_capabilities(&spr, &epr_caps)).unwrap();
    assert_eq!(read_spr[..], [fixed(5000, 3000), fixed(20000, 5000)]);
    assert_eq!(read_epr[..], [fixed(28000, 5000), epr_avs(28000, 140)]);
    let bad = [fixed(5000, 3000).bits(), fixed(28000, 5000).bits()];
    assert!(ok_usbc_pd::sink::epr::source_caps(&epr_capabilities(&bad, &epr_caps)).is_none());
    let avs_in_spr = [fixed(5000, 3000).bits(), epr_avs(28000, 140).bits()];
    assert!(ok_usbc_pd::sink::epr::source_caps(&epr_capabilities(&avs_in_spr, &[])).is_none());
}

/// 6.5.19: EPR_Sink_Capabilities as EPR_Source_Capabilities, the sink's
/// SPR PDOs, zeros to position 7, its EPR PDOs.
#[test]
fn epr_sink_capabilities_6_5_19() {
    let config = sink_config();
    let epr = sink_epr(&[fixed_sink(28000, 5000), sink_avs(15000, 48000)], 140);
    let block = ok_usbc_pd::sink::epr::sink_capabilities(&config, &epr);
    let pdos = ok_usbc_pd::message::blocks::epr_sink_pdos(&block);
    assert_eq!(pdos.len(), 9);
    assert_eq!(pdos[1], Some(fixed_sink(20000, 5000)));
    assert_eq!(pdos[2..7], [None; 5]);
    assert_eq!(pdos[7], Some(fixed_sink(28000, 5000)));
    assert_eq!(pdos[8], Some(sink_avs(15000, 48000)));
}

/// 4.2.3: Sink Standby before an AVS step over vAvsSmallStep (1 V), not
/// before a smaller one within the APDO.
#[test]
fn sink_standby_for_avs_4_2_3() {
    use ok_usbc_pd::sink::SinkContract;
    use ok_usbc_pd::sink::policy::needs_standby;
    let avs = |voltage| SinkContract {
        kind: SinkContractKind::Avs,
        position: 11,
        voltage: Millivolts(voltage),
        current: Milliamps(1000),
        epr: true,
    };
    assert!(!needs_standby(Some(&avs(30000)), &avs(31000)));
    assert!(needs_standby(Some(&avs(30000)), &avs(31100)));
    assert!(!needs_standby(Some(&avs(30000)), &avs(25000)));
}
