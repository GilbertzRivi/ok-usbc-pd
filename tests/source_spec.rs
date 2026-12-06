//! Phase 2: the source's policy against PD 3.2 V1.2. Each test names the
//! section or table it checks. The engine's states are checked in
//! tests/source_sim.rs.

#[cfg(feature = "defmt")]
mod defmt_host;

use embassy_time::{Duration, Instant};
use ok_usbc_pd::message::Message;
use ok_usbc_pd::message::blocks::{ManufacturerInfo, Temperature};
use ok_usbc_pd::message::header::{Sender, SpecRevision};
use ok_usbc_pd::message::pdo::SourcePdo;
use ok_usbc_pd::message::rdo::{Request, RequestedPower};
use ok_usbc_pd::message::vdm::{Command, CommandType, Identity, PD_SID, SvdmVersion, VdmHeader};
use ok_usbc_pd::power::{PowerRequest, PowerState, SupplyRange, Telemetry, ThermalState};
use ok_usbc_pd::source::policy::{self, Caps, SourceContract, SourceContractKind, VdmAction};
use ok_usbc_pd::source::{PpsRange, Queries, SourceConfig, SourceConfigError};
use ok_usbc_pd::units::{DeciCelsius, Milliamps, Millivolts};

/// A valid source configuration with fixed supplies from 5 to 20 V, an AVS and
/// a PPS. The tests that need another one change a field of it.
fn config() -> SourceConfig {
    SourceConfig {
        fixed: [5000, 9000, 12000, 15000, 20000]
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
            vid: 0x1234,
            pid: 0x5678,
            xid: 0x9ABC_DEF0,
            bcd_device: 0x0100,
        },
        fw_version: 3,
        hw_version: 2,
        manufacturer: heapless::Vec::from_slice(b"ok-usbc-pd").unwrap(),
        first_caps_delay: Duration::from_millis(150),
        queries: Queries::ALL,
    }
}

/// The caps offered by `config` for a PD 3.x sink when the cable and the
/// supervisor both allow `current` in mA.
fn caps(config: &SourceConfig, current: u32) -> Caps {
    policy::offered_caps(
        config,
        Milliamps(current),
        Milliamps(current),
        SpecRevision::V3,
    )
}

/// Parses an RDO made of `position`, `power` and `flags` against `caps` and
/// returns the contract the source makes of it for a PD 3.x sink. Returns
/// `None` if the Request is invalid or the PDO cannot give it.
///
/// The RDO is what a sink may send, not what `Request::new` builds: each
/// field is written as given (Tables 6.19 to 6.22), a Maximum Operating
/// Current apart from the Operating one and an AVS voltage off the 100 mV
/// step included.
fn ask(caps: &Caps, position: u8, power: RequestedPower, flags: u32) -> Option<SourceContract> {
    ask_in(SpecRevision::V3, caps, position, power, flags)
}

/// As `ask`, for a sink of `revision`.
fn ask_in(
    revision: SpecRevision,
    caps: &Caps,
    position: u8,
    power: RequestedPower,
    flags: u32,
) -> Option<SourceContract> {
    // The upper field, the lower one, and where the upper one starts.
    let (upper, lower, shift) = match power {
        RequestedPower::Fixed {
            operating,
            max_operating,
        }
        | RequestedPower::Variable {
            operating,
            max_operating,
        } => (operating.0 / 10, max_operating.0 / 10, 10),
        RequestedPower::Battery {
            operating,
            max_operating,
        } => (operating.0 / 250, max_operating.0 / 250, 10),
        RequestedPower::Pps { voltage, current } => (voltage.0 / 20, current.0 / 50, 9),
        RequestedPower::Avs { voltage, current } => (voltage.0 / 25, current.0 / 50, 9),
    };
    let fields = upper << shift | lower;
    let rdo = u32::from(position) << 28 | flags | fields;
    Request::parse(rdo, caps).and_then(|request| policy::contract(&request, caps, revision))
}

/// A request for a Fixed PDO: the Operating and Maximum Operating Current, in
/// mA.
fn fixed(operating: u32, max_operating: u32) -> RequestedPower {
    RequestedPower::Fixed {
        operating: Milliamps(operating),
        max_operating: Milliamps(max_operating),
    }
}

/// A request for a PPS APDO: the Output Voltage in mV and the Operating Current
/// in mA.
fn pps(voltage: u32, current: u32) -> RequestedPower {
    RequestedPower::Pps {
        voltage: Millivolts(voltage),
        current: Milliamps(current),
    }
}

/// A request for an AVS APDO: the Output Voltage in mV and the Operating
/// Current in mA.
fn avs(voltage: u32, current: u32) -> RequestedPower {
    RequestedPower::Avs {
        voltage: Millivolts(voltage),
        current: Milliamps(current),
    }
}

/// Telemetry of a Ready 9 V contract with the given thermal state and
/// temperature, in 0.1 C units. The other values are ordinary.
fn telemetry(thermal: ThermalState, temperature: Option<i32>) -> Telemetry {
    Telemetry {
        state: PowerState::Ready,
        switch_closed: true,
        target: Millivolts(9000),
        converter: Millivolts(9010),
        vbus: Millivolts(8980),
        limit: Milliamps(3300),
        current: Some(Milliamps(1230)),
        current_limited: false,
        fault_count: 0,
        last_fault: None,
        temperature: temperature.map(DeciCelsius),
        thermal,
        allowed_current: Milliamps(5000),
        last_transition: None,
        late_transitions: 0,
        at: Instant::from_ticks(0),
    }
}

/// The crate's own behaviour, not a rule of the spec: the config of these
/// tests passes `validate`.
#[test]
fn config_is_valid() {
    assert_eq!(config().validate(), Ok(()));
}

#[test]
fn caps_order_6_4_1_1_fixed_from_vsafe5v_then_avs_then_pps() {
    let caps = caps(&config(), 3000);
    let kinds: Vec<_> = caps.iter().map(core::mem::discriminant).collect();
    assert_eq!(caps.len(), 7);
    let mut last = Millivolts(0);
    for pdo in &caps[..5] {
        let SourcePdo::Fixed(fixed) = pdo else {
            panic!("{pdo:?}")
        };
        assert!(fixed.voltage > last);
        last = fixed.voltage;
    }
    let SourcePdo::Fixed(first) = caps[0] else {
        panic!()
    };
    assert_eq!(first.voltage, Millivolts(5000));
    assert!(matches!(caps[5], SourcePdo::SprAvs(_)));
    assert!(matches!(caps[6], SourcePdo::Pps(_)));
    assert_ne!(kinds[0], kinds[5]);
}

#[test]
fn caps_6_4_1_pd2_sink_gets_no_apdos() {
    let caps = policy::offered_caps(
        &config(),
        Milliamps(3000),
        Milliamps(5000),
        SpecRevision::V2,
    );
    assert_eq!(caps.len(), 5);
    assert!(caps.iter().all(|pdo| matches!(pdo, SourcePdo::Fixed(_))));
}

#[test]
fn fixed_pdo_table_6_8_and_6_10_device_flags_only_in_the_first() {
    let caps = caps(&config(), 3000);
    let first = caps[0].bits();
    // Unconstrained Power set, no USB data, no DRP, no EPR, no unchunked.
    assert_eq!(first >> 22 & 0xFF, 0b0010_0000);
    for pdo in &caps[1..5] {
        assert_eq!(pdo.bits() >> 22 & 0xFF, 0, "{pdo:?}");
    }
}

/// 7.9.1.1: the source limits its caps to the current of the cable. The
/// converter and the thermal derating (4.1.5.3) limit them too: every PDO
/// offers the lowest of the three.
#[test]
fn caps_current_is_the_lowest_of_converter_cable_and_derating() {
    let config = config();
    for (cable, derate, expected) in [
        (5000, 5000, 5000),
        (3000, 5000, 3000),
        (5000, 2000, 2000),
        (3000, 1500, 1500),
    ] {
        let caps = policy::offered_caps(
            &config,
            Milliamps(cable),
            Milliamps(derate),
            SpecRevision::V3,
        );
        for pdo in &caps {
            let current = match pdo {
                SourcePdo::Fixed(fixed) => fixed.max_current,
                SourcePdo::Pps(pps) => pps.max_current,
                SourcePdo::SprAvs(avs) => avs.max_current_15v,
                other => panic!("{other:?}"),
            };
            assert_eq!(current, Milliamps(expected));
        }
    }
}

#[test]
fn avs_table_6_15_tiers_equal_the_15v_and_20v_fixed_pdos() {
    let offered = caps(&config(), 3000);
    let SourcePdo::SprAvs(apdo) = offered[5] else {
        panic!()
    };
    let SourcePdo::Fixed(fifteen) = offered[3] else {
        panic!()
    };
    let SourcePdo::Fixed(twenty) = offered[4] else {
        panic!()
    };
    assert_eq!(apdo.max_current_15v, fifteen.max_current);
    assert_eq!(apdo.max_current_20v, twenty.max_current);

    // Without a 20 V fixed supply the second tier is 0, and nothing over
    // 15 V can be asked for.
    let mut config = config();
    config.fixed.pop();
    assert_eq!(config.validate(), Ok(()));
    let offered = caps(&config, 3000);
    let SourcePdo::SprAvs(apdo) = offered[4] else {
        panic!("{offered:?}")
    };
    assert_eq!(apdo.max_current_20v, Milliamps(0));
    assert!(ask(&offered, 5, avs(15000, 3000), 0).is_some());
    assert!(ask(&offered, 5, avs(15100, 0), 0).is_none());

    let mut config = self::config();
    config.fixed.retain(|voltage| *voltage != Millivolts(15000));
    assert_eq!(config.validate(), Err(SourceConfigError::AvsWithout15V));
}

#[test]
fn fixed_rdo_table_6_19_giveback_and_maximum_operating_current_are_ignored() {
    let caps = caps(&config(), 3000);
    let plain = ask(&caps, 2, fixed(2000, 2000), 0).unwrap();
    // GiveBack: "Deprecated, receiver Shall ignore this field."
    assert_eq!(
        ask(&caps, 2, fixed(2000, 2000), Request::GIVE_BACK),
        Some(plain)
    );
    // Maximum Operating Current: "receiver should ignore this field", so a
    // value over the offer is no reason to reject.
    assert_eq!(ask(&caps, 2, fixed(2000, 5000), 0), Some(plain));
    assert_eq!(ask(&caps, 2, fixed(2000, 500), 0), Some(plain));
    assert_eq!(plain.kind, SourceContractKind::Fixed);
    assert_eq!(plain.voltage, Millivolts(9000));
    assert_eq!(plain.operating, Milliamps(2000));
    // The Operating Current is the most the sink draws.
    assert_eq!(plain.limit, Milliamps(2000));
    // Operating Current "Shall Not exceed the value in the Maximum Current
    // field".
    assert!(ask(&caps, 2, fixed(3000, 3000), 0).is_some());
    assert!(ask(&caps, 2, fixed(3010, 3010), 0).is_none());
}

/// A PD 2.0 sink is read by PD 2.0, where these fields still mean something
/// (USB PD 2.0 Table 6-9): the Maximum Operating Current is what it may draw.
#[test]
fn fixed_rdo_of_a_pd2_sink_by_its_own_revision() {
    let caps = policy::offered_caps(
        &config(),
        Milliamps(3000),
        Milliamps(5000),
        SpecRevision::V2,
    );
    let v2 = SpecRevision::V2;
    let contract = ask_in(v2, &caps, 2, fixed(1000, 2500), 0).unwrap();
    assert_eq!(
        (contract.operating, contract.limit),
        (Milliamps(1000), Milliamps(2500))
    );
    // Over the offer only with Capability Mismatch, then held to the offer.
    assert!(ask_in(v2, &caps, 2, fixed(1000, 3500), 0).is_none());
    let mismatch = ask_in(
        v2,
        &caps,
        2,
        fixed(1000, 3500),
        Request::CAPABILITY_MISMATCH,
    )
    .unwrap();
    assert_eq!(mismatch.limit, Milliamps(3000));
    // GiveBack: the second field is the minimum.
    let give_back = ask_in(v2, &caps, 2, fixed(2000, 500), Request::GIVE_BACK).unwrap();
    assert_eq!(give_back.limit, Milliamps(2000));
    assert!(ask_in(v2, &caps, 2, fixed(3010, 3010), 0).is_none());
}

#[test]
fn rdo_6_4_2_1_5_object_position_must_point_at_a_pdo() {
    let caps = caps(&config(), 3000);
    for position in [0u32, 8, 9, 15] {
        let rdo = position << 28 | 100 << 10 | 100;
        let contract =
            Request::parse(rdo, &caps).and_then(|r| policy::contract(&r, &caps, SpecRevision::V3));
        assert!(contract.is_none(), "{position}");
    }
}

#[test]
fn pps_rdo_table_6_21_voltage_inside_the_apdo_current_up_to_its_maximum() {
    let caps = caps(&config(), 3000);
    let contract = ask(&caps, 7, pps(9000, 2000), 0).unwrap();
    assert_eq!(contract.kind, SourceContractKind::Pps);
    assert_eq!(contract.voltage, Millivolts(9000));
    // The PPS Current Limit is the Operating Current.
    assert_eq!(contract.limit, Milliamps(2000));
    assert!(ask(&caps, 7, pps(5000, 3000), 0).is_some());
    assert!(ask(&caps, 7, pps(21000, 3000), 0).is_some());
    assert!(ask(&caps, 7, pps(4980, 1000), 0).is_none());
    assert!(ask(&caps, 7, pps(21020, 1000), 0).is_none());
    assert!(ask(&caps, 7, pps(9000, 3050), 0).is_none());
}

#[test]
fn avs_rdo_table_6_22_100mv_steps_and_the_tiers() {
    let caps = caps(&config(), 3000);
    assert!(ask(&caps, 6, avs(9000, 3000), 0).is_some());
    assert!(ask(&caps, 6, avs(20000, 3000), 0).is_some());
    assert!(ask(&caps, 6, avs(12300, 1000), 0).is_some());
    // "Bits 10..9 Shall be set to 0b00": 25 mV steps are not allowed.
    assert!(ask(&caps, 6, avs(12325, 1000), 0).is_none());
    assert!(ask(&caps, 6, avs(8900, 1000), 0).is_none());
    assert!(ask(&caps, 6, avs(20100, 1000), 0).is_none());
    assert!(ask(&caps, 6, avs(15000, 3050), 0).is_none());
    let contract = ask(&caps, 6, avs(15000, 1000), 0).unwrap();
    assert_eq!(contract.kind, SourceContractKind::Avs);
    assert_eq!(contract.limit, Milliamps(1000));
}

#[test]
fn contract_still_offered_after_new_caps_9_2_3_8() {
    let config = config();
    let full = caps(&config, 5000);
    let derated = caps(&config, 3000);
    for (position, power) in [
        (2, fixed(4000, 4000)),
        (7, pps(9000, 4000)),
        (6, avs(16000, 4000)),
    ] {
        let contract = ask(&full, position, power, 0).unwrap();
        assert!(policy::still_offered(&contract, &full));
        assert!(!policy::still_offered(&contract, &derated), "{contract:?}");
    }
    for (position, power) in [
        (2, fixed(2000, 2000)),
        (7, pps(9000, 2000)),
        (6, avs(16000, 2000)),
    ] {
        let contract = ask(&full, position, power, 0).unwrap();
        assert!(policy::still_offered(&contract, &derated), "{contract:?}");
    }
    // A PD 2.0 sink's caps have no APDO at that position.
    let contract = ask(&full, 7, pps(9000, 1000), 0).unwrap();
    let pd2 = policy::offered_caps(&config, Milliamps(5000), Milliamps(5000), SpecRevision::V2);
    assert!(!policy::still_offered(&contract, &pd2));
}

#[test]
fn pps_power_request_table_4_6_v_pps_shutdown() {
    let caps = caps(&config(), 3000);
    let contract = ask(&caps, 7, pps(9000, 2000), 0).unwrap();
    let PowerRequest::Set {
        voltage,
        current,
        pps,
        within,
    } = contract.power_request(None)
    else {
        panic!()
    };
    assert_eq!((voltage, current), (Millivolts(9000), Milliamps(2000)));
    assert_eq!(within, Duration::from_millis(285));
    // vPpsShutdown: 85-95 % of the APDO's minimum voltage (5 V).
    let shutdown = pps.unwrap();
    assert!(
        shutdown >= Millivolts(4250) && shutdown <= Millivolts(4750),
        "{shutdown:?}"
    );
    let contract = ask(&caps, 2, fixed(1000, 1000), 0).unwrap();
    assert_eq!(
        contract.power_request(None),
        PowerRequest::Set {
            voltage: Millivolts(9000),
            current: Milliamps(1000),
            pps: None,
            within: Duration::from_millis(285),
        }
    );
}

/// Tables 4.6, 4.7 and 4.8: the supply's time for a transition, from the
/// end of tSrcTransition where it applies.
#[test]
fn transition_time_tables_4_6_4_7_4_8() {
    let caps = caps(&config(), 3000);
    let ms = Duration::from_millis;
    let pps9 = ask(&caps, 7, pps(9000, 2000), 0).unwrap();
    let pps9_5 = ask(&caps, 7, pps(9500, 2000), 0).unwrap();
    let pps11 = ask(&caps, 7, pps(11000, 2000), 0).unwrap();
    let avs11 = ask(&caps, 6, avs(11000, 2000), 0).unwrap();
    let avs12 = ask(&caps, 6, avs(12000, 2000), 0).unwrap();
    let avs14 = ask(&caps, 6, avs(14000, 2000), 0).unwrap();
    let fixed9 = ask(&caps, 2, fixed(1000, 1000), 0).unwrap();
    // The first contract, from vSafe5V: tSrcReady.
    assert_eq!(pps9.transition_time(None), ms(285));
    assert_eq!(fixed9.transition_time(None), ms(285));
    // Within the PPS APDO: a step of at most vPpsSmallStep (500 mV) has
    // tPpsSrcTransSmall, a larger one tPpsSrcTransLarge.
    assert_eq!(pps9_5.transition_time(Some(&pps9)), ms(25));
    assert_eq!(pps9.transition_time(Some(&pps9_5)), ms(25));
    assert_eq!(pps11.transition_time(Some(&pps9)), ms(275));
    // Within the AVS APDO: vAvsSmallStep (1 V) has tAvsSrcTransSmall; a
    // larger step tSrcReady (tAvsSrcTransLarge would outlast the sink's
    // tPSTransition).
    assert_eq!(avs12.transition_time(Some(&avs11)), ms(50));
    assert_eq!(avs14.transition_time(Some(&avs11)), ms(285));
    // Across APDOs and to or from a PDO: tSrcReady.
    assert_eq!(avs11.transition_time(Some(&pps11)), ms(285));
    assert_eq!(pps9.transition_time(Some(&fixed9)), ms(285));
    assert_eq!(fixed9.transition_time(Some(&pps9)), ms(285));
}

#[test]
fn src_transition_table_7_9_not_within_the_same_apdo() {
    let caps = caps(&config(), 3000);
    let a = ask(&caps, 7, pps(9000, 2000), 0).unwrap();
    let b = ask(&caps, 7, pps(11000, 2000), 0).unwrap();
    let c = ask(&caps, 6, avs(11000, 2000), 0).unwrap();
    let d = ask(&caps, 6, avs(12000, 2000), 0).unwrap();
    let fixed9 = ask(&caps, 2, fixed(1000, 1000), 0).unwrap();
    let fixed9b = ask(&caps, 2, fixed(2000, 2000), 0).unwrap();
    assert!(a.same_apdo(&b));
    assert!(c.same_apdo(&d));
    assert!(!a.same_apdo(&c));
    assert!(!fixed9.same_apdo(&a));
    // Fixed supplies always wait tSrcTransition.
    assert!(!fixed9.same_apdo(&fixed9b));
}

#[test]
fn vid_6_1_5_ffffh_without_a_vid_and_then_pid_0() {
    let mut config = config();
    config.identity.vid = 0;
    assert_eq!(config.validate(), Err(SourceConfigError::Vid));
    config.identity.vid = 0xFFFF;
    assert_eq!(config.validate(), Err(SourceConfigError::PidWithoutVid));
    config.identity.pid = 0;
    assert_eq!(config.validate(), Ok(()));
}

#[test]
fn vid_6_1_5_the_same_in_every_message() {
    let config = config();
    let id = config.identity;
    let scedb = policy::source_capabilities_extended(&config, 100);
    assert_eq!((scedb.vid, scedb.pid, scedb.xid), (id.vid, id.pid, id.xid));
    let info = policy::manufacturer_info(&[0, 0], &config);
    assert_eq!((info.vid, info.pid), (id.vid, id.pid));
    let vdm = VdmHeader::structured(
        PD_SID,
        SvdmVersion::V2_1,
        CommandType::Request,
        Command::DiscoverIdentity,
    );
    let request = Message::data(
        ok_usbc_pd::message::header::DataType::VendorDefined,
        Sender::SOURCE_DFP,
        SpecRevision::V3,
        &[vdm.bits()],
    )
    .unwrap();
    let VdmAction::Answer(ack) = policy::vdm_action(&request, &config, SpecRevision::V3) else {
        panic!()
    };
    assert_eq!(ack.object(1).unwrap() & 0xFFFF, u32::from(id.vid));
    assert_eq!(ack.object(3).unwrap() >> 16, u32::from(id.pid));
    assert_eq!(ack.object(2).unwrap(), id.xid);
}

#[test]
fn pps_range_tables_4_2_and_6_13() {
    let mut config = config();
    for (min, max, ok) in [
        (5000, 21000, true),
        (5000, 16000, true),
        (5000, 11000, true),
        (3300, 11000, false),
        (5000, 20000, false),
        (9000, 21000, false),
    ] {
        config.pps = Some(PpsRange {
            min: Millivolts(min),
            max: Millivolts(max),
        });
        assert_eq!(config.validate().is_ok(), ok, "{min}-{max}");
    }
}

/// The caps fit the supervisor's converter: a 20 V PDO on a 15 V converter
/// would be accepted by the sink and refused by the supply, again and again.
/// The crate's own behaviour, not a rule of the spec.
#[test]
fn caps_fit_the_supply() {
    let config = config();
    let range = SupplyRange {
        min_voltage: Millivolts(3300),
        max_voltage: Millivolts(21000),
        max_current: Milliamps(5000),
    };
    assert_eq!(config.fits(&range), Ok(()));
    let low = SupplyRange {
        max_voltage: Millivolts(15000),
        ..range
    };
    assert_eq!(config.fits(&low), Err(SourceConfigError::BeyondSupply));
    let weak = SupplyRange {
        max_current: Milliamps(3000),
        ..range
    };
    assert_eq!(config.fits(&weak), Err(SourceConfigError::BeyondSupply));
}

/// Table 6.15, Table 3.1: without a 20 V Fixed PDO the SPR AVS APDO ends at
/// 15 V (Maximum Current 20V is 0), so it fits a converter that stops at
/// 15 V.
#[test]
fn avs_without_20v_fits_a_15v_supply_table_6_15() {
    let mut config = config();
    config.fixed = [5000, 9000, 15000].into_iter().map(Millivolts).collect();
    config.pps = None;
    assert_eq!(config.validate(), Ok(()));
    let range = SupplyRange {
        min_voltage: Millivolts(3300),
        max_voltage: Millivolts(15000),
        max_current: Milliamps(5000),
    };
    assert_eq!(config.fits(&range), Ok(()));
    let below = SupplyRange {
        max_voltage: Millivolts(12000),
        ..range
    };
    assert_eq!(config.fits(&below), Err(SourceConfigError::BeyondSupply));
}

#[test]
fn fixed_supplies_6_4_1_1_start_at_vsafe5v_in_order_up_to_20v() {
    let mut config = config();
    config.fixed = [9000, 12000].into_iter().map(Millivolts).collect();
    config.avs = false;
    assert_eq!(config.validate(), Err(SourceConfigError::NoSafe5V));
    config.fixed = [5000, 12000, 9000].into_iter().map(Millivolts).collect();
    assert_eq!(config.validate(), Err(SourceConfigError::FixedOrder));
    config.fixed = [5000, 9000, 25000].into_iter().map(Millivolts).collect();
    assert_eq!(config.validate(), Err(SourceConfigError::FixedAboveSpr));
    let mut config = self::config();
    config.fixed = [5000, 7000, 9000, 12000, 15000, 18000, 20000]
        .into_iter()
        .map(Millivolts)
        .collect();
    assert_eq!(config.validate(), Err(SourceConfigError::TooManyPdos));
    let mut config = self::config();
    config.pdp = 101;
    assert_eq!(config.validate(), Err(SourceConfigError::Pdp));
    let mut config = self::config();
    config.max_current = Milliamps(5010);
    assert_eq!(config.validate(), Err(SourceConfigError::MaxCurrent));
    // Rp offers 3 A at vSafe5V (USB Type-C).
    config.max_current = Milliamps(2000);
    assert_eq!(config.validate(), Err(SourceConfigError::MaxCurrent));
    // 20 V at 5 A is over a 60 W PDP (10.2).
    let mut config = self::config();
    config.pdp = 60;
    assert_eq!(config.validate(), Err(SourceConfigError::Pdp));
    let mut config = self::config();
    config.first_caps_delay = Duration::from_millis(251);
    assert_eq!(config.validate(), Err(SourceConfigError::FirstCapsDelay));
}

#[test]
fn scedb_table_6_50() {
    let config = config();
    let block = policy::source_capabilities_extended(&config, 60);
    let bytes = block.bytes();
    assert_eq!(bytes.len(), 25);
    assert_eq!(bytes[8], config.fw_version);
    assert_eq!(bytes[9], config.hw_version);
    // Source Inputs: external supply present, unconstrained, no battery.
    assert_eq!(bytes[21], 0b011);
    assert_eq!(bytes[22], 0);
    assert_eq!(bytes[23], 60);
    // No EPR.
    assert_eq!(bytes[24], 0);
}

#[test]
fn status_table_6_51_temperature_and_events() {
    // No reading: temperature not supported.
    let status = policy::status(None, 0, false);
    assert_eq!(status.internal_temp, 0);
    assert_eq!(status.temperature_status, Temperature::NotSupported.flag());
    // Whole degrees, 1 for below 2 C.
    let status = policy::status(Some(telemetry(ThermalState::Normal, Some(456))), 0, false);
    assert_eq!(status.internal_temp, 45);
    assert_eq!(status.temperature_status, Temperature::Normal.flag());
    let status = policy::status(Some(telemetry(ThermalState::Normal, Some(5))), 0, false);
    assert_eq!(status.internal_temp, 1);
    // Warning: power limited by temperature.
    let status = policy::status(Some(telemetry(ThermalState::Warning, Some(750))), 0, true);
    assert_eq!(status.temperature_status, Temperature::Warning.flag());
    assert_eq!(status.power_status, 1 << 5 | 1 << 1);
    // Over-temperature in Temperature Status comes with the OTP event.
    let status = policy::status(
        Some(telemetry(ThermalState::Overheated, Some(950))),
        0,
        false,
    );
    assert_eq!(status.temperature_status, Temperature::Overheated.flag());
    assert_ne!(status.event_flags & 1 << 2, 0);
}

#[test]
fn pps_status_table_6_58() {
    let block = policy::pps_status(Some(telemetry(ThermalState::Warning, Some(700))), true);
    let bytes = block.bytes();
    assert_eq!(
        u32::from(u16::from_le_bytes([bytes[0], bytes[1]])),
        8980 / 20
    );
    assert_eq!(u32::from(bytes[2]), 1230 / 50);
    // PTF warning, OMF current limit.
    assert_eq!(bytes[3], 0b10 << 1 | 1 << 3);
    // Not measured: 0xFFFF and 0xFF.
    let bytes = policy::pps_status(None, false).bytes();
    assert_eq!(bytes, [0xFF, 0xFF, 0xFF, 0]);
}

#[test]
fn manufacturer_info_6_5_7_and_table_6_57() {
    let config = config();
    let info = policy::manufacturer_info(&[0, 0], &config);
    assert_eq!(info.string, config.manufacturer);
    // Null terminated.
    assert_eq!(info.bytes().last(), Some(&0));
    // A battery target: this source has none.
    assert_eq!(
        policy::manufacturer_info(&[1, 0], &config),
        ManufacturerInfo::not_supported()
    );
}

#[test]
fn source_info_tables_6_29_and_6_30() {
    let config = config();
    let [sido1, sido2] = policy::source_info(&config, 60).objects();
    // Guaranteed capability (Port Type 1).
    assert_ne!(sido1 & 1 << 31, 0);
    assert_eq!(sido1 >> 16 & 0xFF, 100);
    assert_eq!(sido1 >> 8 & 0xFF, 60);
    assert_eq!(sido1 & 0xFF, 60);
    assert_eq!(sido2 >> 9 & 0x1FF, 200);
    assert_eq!(sido2 & 0x1FF, 200);
}

/// 3.2.2, 3.2.3, 7.26.2.2: Port Present PDP is the Port Maximum PDP, or the
/// highest it can be when limited: 60 W at most with 3 A (a 3 A cable),
/// 100 W with 5 A; a 45 W port stays at 45 W.
#[test]
fn present_pdp_follows_the_offered_current() {
    let config = config();
    assert_eq!(policy::present_pdp(&config, Milliamps(5000)), 100);
    assert_eq!(policy::present_pdp(&config, Milliamps(3000)), 60);
    let mut low = config.clone();
    low.pdp = 45;
    assert_eq!(policy::present_pdp(&low, Milliamps(3000)), 45);
}

#[test]
fn vdm_responder_6_4_12_2_and_8_5_1() {
    let config = config();
    // A received VDM, as the sink sent it: unchecked, an Attention without its
    // Object Position included.
    let ask = |vdm: u32, revision| {
        let request = Message::data_unchecked(
            ok_usbc_pd::message::header::DataType::VendorDefined,
            Sender::SOURCE_DFP,
            revision,
            &[vdm],
        );
        policy::vdm_action(&request, &config, revision)
    };
    // Discover Identity in 2.1 gets the ACK in 2.1, in 2.0 in 2.0.
    for version in [SvdmVersion::V2_1, SvdmVersion::V2_0] {
        let vdm = VdmHeader::structured(
            PD_SID,
            version,
            CommandType::Request,
            Command::DiscoverIdentity,
        );
        let VdmAction::Answer(ack) = ask(vdm.bits(), SpecRevision::V3) else {
            panic!()
        };
        let Some(VdmHeader::Structured(header)) = ack.vdm_header() else {
            panic!()
        };
        assert_eq!(header.version, version);
        assert_eq!(header.command_type, CommandType::Ack);
        // ID Header, Cert Stat, Product, DFP VDO.
        assert_eq!(ack.object_count(), 5);
    }
    // Other commands get a NAK; Attention and answers nothing; an
    // unstructured VDM Not_Supported.
    let vdm = VdmHeader::structured(
        PD_SID,
        SvdmVersion::V2_1,
        CommandType::Request,
        Command::DiscoverSvids,
    );
    let VdmAction::Answer(nak) = ask(vdm.bits(), SpecRevision::V3) else {
        panic!()
    };
    let Some(VdmHeader::Structured(header)) = nak.vdm_header() else {
        panic!()
    };
    assert_eq!(header.command_type, CommandType::Nak);
    let attention = VdmHeader::structured(
        0xFF01,
        SvdmVersion::V2_1,
        CommandType::Request,
        Command::Attention,
    );
    assert_eq!(ask(attention.bits(), SpecRevision::V3), VdmAction::Ignore);
    let ack = VdmHeader::structured(
        PD_SID,
        SvdmVersion::V2_1,
        CommandType::Ack,
        Command::DiscoverIdentity,
    );
    assert_eq!(ask(ack.bits(), SpecRevision::V3), VdmAction::Ignore);
    assert_eq!(ask(0x1234_0000, SpecRevision::V3), VdmAction::NotSupported);
}

/// Table 6.8: Unconstrained Power in the vSafe5V PDO is the board's: set for
/// a charger, clear for a source that runs from a battery; never in the
/// other Fixed PDOs (Table 6.10 has no such bit).
#[test]
fn unconstrained_power_follows_the_config_table_6_8() {
    let mut config = config();
    for unconstrained in [true, false] {
        config.unconstrained_power = unconstrained;
        let caps =
            policy::offered_caps(&config, Milliamps(5000), Milliamps(5000), SpecRevision::V3);
        let flags: Vec<bool> = caps
            .iter()
            .filter_map(|pdo| match pdo {
                SourcePdo::Fixed(fixed) => Some(fixed.unconstrained_power),
                _ => None,
            })
            .collect();
        assert_eq!(flags[0], unconstrained);
        assert!(flags[1..].iter().all(|&flag| !flag));
    }
}
