//! The sink's pure functions against PD 3.2 V1.2: the Request it builds,
//! Sink Standby, its config and its PDOs. Each test names the section or
//! table it checks.

#[cfg(feature = "defmt")]
mod defmt_host;

use ok_usbc_pd::message::pdo::{
    EprAvsSink, FastRoleSwap, FixedSink, FixedSupply, Pps, PpsSink, SinkPdo, SourcePdo,
    VariableSupply,
};
use ok_usbc_pd::message::rdo::{Request, RequestedPower};
use ok_usbc_pd::message::vdm::Identity;
use ok_usbc_pd::port::RpCurrent;
use ok_usbc_pd::sink::policy::{choose, draw_on_accept, needs_standby};
use ok_usbc_pd::sink::{
    SinkConfig, SinkConfigError, SinkContract, SinkContractKind, SinkPdp, Want,
};
use ok_usbc_pd::units::{Milliamps, Millivolts, Milliwatts};

/// A Fixed Supply source PDO of `voltage` in mV and `current` in mA, every flag
/// clear.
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

/// A PPS APDO from `min` to `max` in mV and `current` in mA, not power limited.
fn pps(min: u32, max: u32, current: u32) -> SourcePdo {
    SourcePdo::Pps(Pps {
        min_voltage: Millivolts(min),
        max_voltage: Millivolts(max),
        max_current: Milliamps(current),
        power_limited: false,
    })
}

/// A Fixed sink PDO of `voltage` in mV and operational `current` in mA, every
/// flag clear and no Fast Role Swap.
fn sink_fixed(voltage: u32, current: u32) -> SinkPdo {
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

/// A valid sink configuration: two Fixed sink PDOs, and the most power wanted
/// up to 20 V. The PDP is in W.
fn config() -> SinkConfig {
    SinkConfig {
        pdos: heapless::Vec::from_slice(&[sink_fixed(5000, 3000), sink_fixed(9000, 2000)]).unwrap(),
        want: Want::MostPower {
            max_voltage: Millivolts(20000),
        },
        usb_communications_capable: true,
        no_usb_suspend: false,
        identity: Identity {
            vid: 0xFFFF,
            pid: 0,
            xid: 0,
            bcd_device: 0,
        },
        fw_version: 0,
        hw_version: 0,
        manufacturer: heapless::Vec::new(),
        pdp: SinkPdp {
            minimum: 1,
            operational: 10,
            maximum: 20,
        },
    }
}

/// A source's capabilities: four Fixed PDOs, then two PPS APDOs (positions 1 to
/// 6).
fn caps() -> Vec<SourcePdo> {
    vec![
        fixed(5000, 3000),
        fixed(9000, 3000),
        fixed(15000, 2000),
        fixed(20000, 1500),
        pps(5000, 11000, 3000),
        pps(5000, 21000, 2000),
    ]
}

/// Table 6.19: Object Position, Operating and Maximum Operating Current in
/// 10 mA, the USB Communications Capable flag (bit 25).
#[test]
fn fixed_rdo_table_6_19() {
    let want = Want::Fixed {
        voltage: Millivolts(15000),
        current: Milliamps(1500),
    };
    let choice = choose(&caps(), &want, &config()).unwrap();
    let rdo = choice.request.bits();
    assert_eq!(rdo >> 28, 3);
    assert_eq!((rdo >> 10) & 0x3FF, 150);
    assert_eq!(rdo & 0x3FF, 150);
    assert_eq!(rdo & (1 << 25), 1 << 25);
    assert_eq!(rdo & (1 << 26), 0);
}

/// 6.4.2: more current than offered still asks for what is offered, with
/// Capability Mismatch (bit 26).
#[test]
fn more_than_offered_is_a_capability_mismatch_6_4_2() {
    let want = Want::Fixed {
        voltage: Millivolts(20000),
        current: Milliamps(3000),
    };
    let choice = choose(&caps(), &want, &config()).unwrap();
    assert_eq!(choice.contract.current, Milliamps(1500));
    assert!(choice.request.has(Request::CAPABILITY_MISMATCH));
}

/// Table 6.21: PPS output voltage in 20 mV, current in 50 mA; the first
/// APDO that covers the voltage.
#[test]
fn pps_rdo_table_6_21() {
    let want = Want::Pps {
        voltage: Millivolts(9019),
        current: Milliamps(2049),
    };
    let choice = choose(&caps(), &want, &config()).unwrap();
    assert_eq!(choice.contract.position, 5);
    assert_eq!(
        choice.request.power(),
        RequestedPower::Pps {
            voltage: Millivolts(9000),
            current: Milliamps(2000)
        }
    );
    let rdo = choice.request.bits();
    assert_eq!((rdo >> 9) & 0xFFF, 450);
    assert_eq!(rdo & 0x7F, 40);
    // 15 V: only the 21 V APDO covers it, at its 2 A.
    let want = Want::Pps {
        voltage: Millivolts(15000),
        current: Milliamps(3000),
    };
    let choice = choose(&caps(), &want, &config()).unwrap();
    assert_eq!(choice.contract.position, 6);
    assert_eq!(choice.contract.current, Milliamps(2000));
    assert!(choice.request.has(Request::CAPABILITY_MISMATCH));
}

/// 6.4.1.1: vSafe5V is the first PDO. A source that puts it elsewhere
/// still gets a Request, the fallback at the position it has.
#[test]
fn vsafe5v_not_first_is_asked_where_it_is_6_4_1_1() {
    let caps = [fixed(9000, 3000), pps(5000, 11000, 3000), fixed(5000, 2000)];
    let want = Want::Fixed {
        voltage: Millivolts(9000),
        current: Milliamps(1000),
    };
    let choice = choose(&caps, &want, &config()).unwrap();
    assert_eq!(choice.contract.position, 1);
    assert_eq!(choice.contract.voltage, Millivolts(9000));
    let want = Want::Fixed {
        voltage: Millivolts(12000),
        current: Milliamps(3000),
    };
    let choice = choose(&caps, &want, &config()).unwrap();
    assert_eq!(choice.request.position(), 3);
    assert_eq!(choice.contract.position, 3);
    assert_eq!(choice.contract.voltage, Millivolts(5000));
    assert_eq!(choice.contract.current, Milliamps(2000));
    assert!(choice.request.has(Request::CAPABILITY_MISMATCH));
    let want = Want::Pps {
        voltage: Millivolts(15000),
        current: Milliamps(1000),
    };
    let choice = choose(&caps, &want, &config()).unwrap();
    assert_eq!(choice.contract.kind, SinkContractKind::Fixed);
    assert_eq!(choice.contract.position, 3);
    assert!(choice.request.has(Request::CAPABILITY_MISMATCH));
    let want = Want::MostPower {
        max_voltage: Millivolts(5000),
    };
    assert_eq!(
        choose(&caps, &want, &config()).unwrap().contract.position,
        3
    );
}

/// 7.9.2.1: a PPS wish from caps without a PPS APDO: the sink asks for the
/// vSafe5V Fixed PDO at the current it wants and sets Capability Mismatch.
#[test]
fn pps_without_an_apdo_falls_back_to_5v() {
    let want = Want::Pps {
        voltage: Millivolts(9000),
        current: Milliamps(1000),
    };
    let choice = choose(&caps()[..4], &want, &config()).unwrap();
    assert_eq!(choice.contract.kind, SinkContractKind::Fixed);
    assert_eq!(choice.contract.position, 1);
    assert_eq!(choice.contract.current, Milliamps(1000));
    assert!(choice.request.has(Request::CAPABILITY_MISMATCH));
}

/// The engine's own behaviour, not a rule of the spec: `Want::MostPower`
/// takes the PDO with the most power up to the voltage given; on a tie the
/// lower voltage wins.
#[test]
fn most_power_up_to_a_voltage() {
    // 15 V x 2 A ties 20 V x 1.5 A at 30 W, and the lower voltage wins;
    // both beat 9 V x 3 A and 5 V x 3 A.
    let want = Want::MostPower {
        max_voltage: Millivolts(20000),
    };
    let choice = choose(&caps(), &want, &config()).unwrap();
    assert_eq!(choice.contract.voltage, Millivolts(15000));
    assert_eq!(choice.contract.current, Milliamps(2000));
    let want = Want::MostPower {
        max_voltage: Millivolts(12000),
    };
    assert_eq!(
        choose(&caps(), &want, &config()).unwrap().contract.voltage,
        Millivolts(9000)
    );
}

/// 6.4.1.1: the caps have vSafe5V; without it nothing to ask for, even
/// when the PDO the sink wants is there.
#[test]
fn caps_without_vsafe5v_give_no_request_6_4_1_1() {
    let want = Want::MostPower {
        max_voltage: Millivolts(20000),
    };
    assert!(choose(&[pps(5000, 11000, 3000)], &want, &config()).is_none());
    assert!(choose(&[], &want, &config()).is_none());
    let want = Want::Fixed {
        voltage: Millivolts(9000),
        current: Milliamps(1000),
    };
    assert!(choose(&[fixed(9000, 3000), fixed(15000, 3000)], &want, &config()).is_none());
}

/// A contract of `kind` at object `position` and `voltage` in mV, with an
/// Operating Current of 1 A, not in EPR Mode.
fn contract(kind: SinkContractKind, position: u8, voltage: u32) -> SinkContract {
    SinkContract {
        kind,
        position,
        voltage: Millivolts(voltage),
        current: Milliamps(1000),
        epr: false,
    }
}

/// 4.2.3: Sink Standby before a positive Fixed transition or a PPS one over
/// vPpsSmallStep (500 mV); not down, not for small PPS steps.
#[test]
fn sink_standby_4_2_3() {
    use SinkContractKind::{Fixed, Pps};
    assert!(needs_standby(None, &contract(Fixed, 2, 9000)));
    assert!(!needs_standby(None, &contract(Fixed, 1, 5000)));
    assert!(!needs_standby(
        Some(&contract(Fixed, 2, 9000)),
        &contract(Fixed, 1, 5000)
    ));
    assert!(needs_standby(
        Some(&contract(Fixed, 2, 9000)),
        &contract(Fixed, 3, 15000)
    ));
    assert!(!needs_standby(
        Some(&contract(Pps, 5, 9000)),
        &contract(Pps, 5, 9500)
    ));
    assert!(needs_standby(
        Some(&contract(Pps, 5, 9000)),
        &contract(Pps, 5, 9520)
    ));
    // Into PPS from a Fixed contract at the same voltage: no transition up.
    assert!(!needs_standby(
        Some(&contract(Fixed, 2, 9000)),
        &contract(Pps, 5, 9000)
    ));
}

/// 4.5, Figure 4.20: a lower current is reached within tSnkNewPower of the
/// Accept, at the old voltage; a higher one waits for the PS_RDY.
#[test]
fn lower_current_at_the_accept_4_5() {
    use SinkContractKind::Fixed;
    use ok_usbc_pd::sink::SinkDraw;
    let old = SinkContract {
        current: Milliamps(3000),
        ..contract(Fixed, 4, 15000)
    };
    let lower = SinkContract {
        current: Milliamps(440),
        ..contract(Fixed, 4, 15000)
    };
    assert_eq!(
        draw_on_accept(Some(&old), RpCurrent::Ma3000, &lower),
        Some(SinkDraw::Contract {
            voltage: Millivolts(15000),
            current: Milliamps(440)
        })
    );
    let down = SinkContract {
        current: Milliamps(2000),
        ..contract(Fixed, 2, 9000)
    };
    assert_eq!(
        draw_on_accept(Some(&old), RpCurrent::Ma3000, &down),
        Some(SinkDraw::Contract {
            voltage: Millivolts(15000),
            current: Milliamps(2000)
        })
    );
    assert_eq!(draw_on_accept(Some(&lower), RpCurrent::Ma3000, &old), None);
    assert_eq!(
        draw_on_accept(Some(&down), RpCurrent::Ma3000, &old),
        Some(SinkDraw::Standby)
    );
    assert_eq!(
        draw_on_accept(None, RpCurrent::Ma3000, &lower),
        Some(SinkDraw::Standby)
    );
    // Without a contract the Rp's current is the old one.
    let small = SinkContract {
        current: Milliamps(160),
        ..contract(Fixed, 1, 5000)
    };
    assert_eq!(
        draw_on_accept(None, RpCurrent::Ma1500, &small),
        Some(SinkDraw::Contract {
            voltage: Millivolts(5000),
            current: Milliamps(160)
        })
    );
    let big = SinkContract {
        current: Milliamps(3000),
        ..contract(Fixed, 1, 5000)
    };
    assert_eq!(draw_on_accept(None, RpCurrent::Ma1500, &big), None);
}

/// Tables 6.9 and 6.14: the Sink PDO bits.
#[test]
fn sink_pdo_bits_tables_6_9_and_6_14() {
    let fixed = SinkPdo::Fixed(FixedSink {
        voltage: Millivolts(5000),
        max_current: Milliamps(1500),
        dual_role_power: false,
        higher_capability: true,
        unconstrained_power: false,
        usb_communications_capable: true,
        dual_role_data: false,
        fast_role_swap: FastRoleSwap::NotSupported,
    });
    let bits = fixed.bits();
    assert_eq!(bits >> 30, 0b00);
    assert_eq!(bits & (1 << 28), 1 << 28);
    assert_eq!(bits & (1 << 26), 1 << 26);
    assert_eq!((bits >> 10) & 0x3FF, 100);
    assert_eq!(bits & 0x3FF, 150);
    assert_eq!(SinkPdo::from_bits(bits), fixed);
    // Fast Role swap required current, bits 24..23.
    for (frs, code) in [
        (FastRoleSwap::DefaultUsb, 0b01),
        (FastRoleSwap::Ma1500, 0b10),
        (FastRoleSwap::Ma3000, 0b11),
    ] {
        let SinkPdo::Fixed(base) = fixed else {
            unreachable!()
        };
        let pdo = SinkPdo::Fixed(FixedSink {
            fast_role_swap: frs,
            ..base
        });
        assert_eq!((pdo.bits() >> 23) & 0b11, code);
        assert_eq!(SinkPdo::from_bits(pdo.bits()), pdo);
    }

    let pps = SinkPdo::Pps(PpsSink {
        min_voltage: Millivolts(5000),
        max_voltage: Millivolts(11000),
        max_current: Milliamps(3000),
    });
    let bits = pps.bits();
    assert_eq!(bits >> 28, 0b1100);
    assert_eq!((bits >> 17) & 0xFF, 110);
    assert_eq!((bits >> 8) & 0xFF, 50);
    assert_eq!(bits & 0x7F, 60);
    assert_eq!(SinkPdo::from_bits(bits), pps);
}

/// 6.4.1.1: the first Sink PDO is vSafe5V; Fixed by voltage, then APDOs.
#[test]
fn config_checks_6_4_1_1() {
    assert_eq!(config().validate(), Ok(()));
    let mut bad = config();
    bad.pdos = heapless::Vec::from_slice(&[sink_fixed(9000, 2000)]).unwrap();
    assert_eq!(bad.validate(), Err(SinkConfigError::NoSafe5V));
    let mut bad = config();
    bad.pdos = heapless::Vec::from_slice(&[
        sink_fixed(5000, 2000),
        sink_fixed(15000, 2000),
        sink_fixed(9000, 2000),
    ])
    .unwrap();
    assert_eq!(bad.validate(), Err(SinkConfigError::PdoOrder));
    let mut bad = config();
    bad.pdos = heapless::Vec::from_slice(&[
        sink_fixed(5000, 2000),
        SinkPdo::Pps(PpsSink {
            min_voltage: Millivolts(5000),
            max_voltage: Millivolts(11000),
            max_current: Milliamps(3000),
        }),
        sink_fixed(9000, 2000),
    ])
    .unwrap();
    assert_eq!(bad.validate(), Err(SinkConfigError::PdoOrder));
    let mut bad = config();
    bad.pdp.operational = 30;
    assert_eq!(bad.validate(), Err(SinkConfigError::Pdp));
    let mut bad = config();
    bad.identity.pid = 1;
    assert_eq!(bad.validate(), Err(SinkConfigError::PidWithoutVid));
}

/// Table 3.1: a Fixed PDO of SPR is 20 V at most; 6.4.1.3: a Fixed or PPS
/// sink PDO asks for 5 A at most (10 mA and 50 mA units up to 5 A).
#[test]
fn config_checks_spr_voltage_and_current_table_3_1() {
    let mut bad = config();
    bad.pdos =
        heapless::Vec::from_slice(&[sink_fixed(5000, 2000), sink_fixed(28000, 2000)]).unwrap();
    assert_eq!(bad.validate(), Err(SinkConfigError::FixedAboveSpr));
    let mut bad = config();
    bad.pdos = heapless::Vec::from_slice(&[sink_fixed(5000, 5100)]).unwrap();
    assert_eq!(bad.validate(), Err(SinkConfigError::Current));
    let mut bad = config();
    bad.pdos = heapless::Vec::from_slice(&[
        sink_fixed(5000, 2000),
        SinkPdo::Pps(PpsSink {
            min_voltage: Millivolts(5000),
            max_voltage: Millivolts(11000),
            max_current: Milliamps(5050),
        }),
    ])
    .unwrap();
    assert_eq!(bad.validate(), Err(SinkConfigError::Current));
}

/// Table 6.14: a sink's PPS APDO starts at 5 V (3.3 V is deprecated, any
/// other minimum is invalid) and reaches at most 21 V.
#[test]
fn sink_pps_apdo_range_table_6_14() {
    let with_pps = |min: u32, max: u32| {
        let mut with = config();
        with.pdos
            .push(SinkPdo::Pps(PpsSink {
                min_voltage: Millivolts(min),
                max_voltage: Millivolts(max),
                max_current: Milliamps(3000),
            }))
            .unwrap();
        with.validate()
    };
    assert_eq!(with_pps(5000, 11000), Ok(()));
    assert_eq!(with_pps(5000, 21000), Ok(()));
    assert_eq!(with_pps(3300, 11000), Err(SinkConfigError::PpsRange));
    assert_eq!(with_pps(4000, 11000), Err(SinkConfigError::PpsRange));
    assert_eq!(with_pps(5000, 21100), Err(SinkConfigError::PpsRange));
    assert_eq!(with_pps(5000, 5000), Err(SinkConfigError::PpsRange));
}

/// 6.4.1.1, Table 6.7: a config whose Sink_Capabilities message is not
/// valid is refused, though each PDO passes the checks of its own type.
#[test]
fn config_needs_valid_sink_capabilities_6_4_1_1() {
    let with = |pdo: SinkPdo| {
        let mut with = config();
        with.pdos.push(pdo).unwrap();
        with.validate()
    };
    let flags = SinkPdo::Fixed(FixedSink {
        voltage: Millivolts(20000),
        max_current: Milliamps(1000),
        dual_role_power: true,
        higher_capability: false,
        unconstrained_power: false,
        usb_communications_capable: false,
        dual_role_data: false,
        fast_role_swap: FastRoleSwap::NotSupported,
    });
    let mut flagged = config();
    flagged.pdos.pop();
    flagged.pdos.push(flags).unwrap();
    assert_eq!(flagged.validate(), Err(SinkConfigError::Capabilities));
    assert_eq!(
        with(SinkPdo::Other(0xF000_0000)),
        Err(SinkConfigError::Capabilities)
    );
    assert_eq!(
        with(SinkPdo::EprAvs(EprAvsSink {
            min_voltage: Millivolts(15000),
            max_voltage: Millivolts(28000),
            max_power: Milliwatts(100000),
        })),
        Err(SinkConfigError::Capabilities)
    );
    let variable = |min: u32| {
        SinkPdo::Variable(VariableSupply {
            min_voltage: Millivolts(min),
            max_voltage: Millivolts(20000),
            max_current: Milliamps(1000),
        })
    };
    let mut variables = config();
    variables.pdos.push(variable(9000)).unwrap();
    assert_eq!(variables.validate(), Ok(()));
    variables.pdos.push(variable(5000)).unwrap();
    assert_eq!(variables.validate(), Err(SinkConfigError::Capabilities));
}

/// Table 6.19: the contract holds the current the RDO carries, in 10 mA
/// (found by the random tests: 2249 mA asked, 2240 mA agreed).
#[test]
fn contract_current_in_rdo_units_table_6_19() {
    let want = Want::Fixed {
        voltage: Millivolts(9000),
        current: Milliamps(2249),
    };
    let choice = choose(&caps(), &want, &config()).unwrap();
    assert_eq!(choice.contract.current, Milliamps(2240));
    assert_eq!((choice.request.bits() >> 10) & 0x3FF, 224);
}
