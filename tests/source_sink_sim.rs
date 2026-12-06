//! The lib against itself: the source engine with its port and supervisor
//! on the simulated power path at one end of the virtual cable, the sink
//! engine with its port at the other (`harness::pair`).

#[cfg(feature = "defmt")]
mod defmt_host;

mod harness;

use embassy_time::{Duration, Timer};
use harness::pair::{PLUG, World, both_ends, both_ends_with, ms, no_resets, source_config};
use ok_usbc_pd::message::header::{ControlType, MessageType};
use ok_usbc_pd::port::PortLog;
use ok_usbc_pd::sim;
use ok_usbc_pd::sink::{SinkContractKind, SinkState, Want};
use ok_usbc_pd::source::{SourceContractKind, SourceEvent, SourceHardResetReason, SourceState};
use ok_usbc_pd::units::{DeciCelsius, Milliamps, Millivolts};

/// 7.9: a fixed contract between the lib's source and sink; the source's
/// queries (Discover Identity, and the AMSs of 7.15 and 7.18 to 7.22) are all
/// answered by the sink.
#[test]
fn fixed_contract_and_the_queries() {
    let world = World::new();
    let want = Want::Fixed {
        voltage: Millivolts(9000),
        current: Milliamps(2000),
    };
    both_ends(&world, want, Duration::from_secs(10), async |world| {
        world.cable.plug(PLUG);
        world.contract().await;
        let contract = world.source.status().contract.unwrap();
        assert_eq!(contract.kind, SourceContractKind::Fixed);
        assert_eq!(contract.voltage, Millivolts(9000));
        assert_eq!(contract.operating, Milliamps(2000));
        world
            .until("the queries", Duration::from_secs(3), |w| {
                w.source.status().device.queried
            })
            .await;
        let device = world.source.status().device;
        assert_eq!(
            device.manufacturer.as_deref(),
            Some(&b"ok-usbc-pd sink"[..])
        );
        assert_eq!(device.sink_caps.len(), 4);
        assert_eq!(device.sink_pdp, Some(45));
        assert_eq!(device.vid, Some(0xFFFF));
        let vbus = world.vbus().0;
        assert!((8800..=9300).contains(&vbus), "{vbus}");
        no_resets(world);
    });
}

/// 7.20, 7.21 (Battery Capabilities and Battery Status AMS): the
/// source's queries read the battery the sink declared; the sink's Alert of a
/// Battery Status Change (7.14) brings Get_Battery_Status again, and the new
/// charging status reaches the source's status.
#[test]
fn battery_of_the_sink_reaches_the_source() {
    use ok_usbc_pd::battery::Battery;
    use ok_usbc_pd::message::blocks::BatteryRef;
    use ok_usbc_pd::message::objects::ChargingStatus;
    let world = World::new();
    let want = Want::Fixed {
        voltage: Millivolts(9000),
        current: Milliamps(2000),
    };
    let battery = Battery {
        vid: 0xFFFF,
        pid: 0,
        design_capacity: Some(600),
        last_full_charge_capacity: Some(550),
        present_capacity: Some(200),
        charging: ChargingStatus::Charging,
    };
    world.sink.set_battery(BatteryRef(0), Some(battery));
    both_ends(&world, want, Duration::from_secs(10), async |world| {
        world.cable.plug(PLUG);
        world.contract().await;
        world
            .until("the queries", Duration::from_secs(3), |w| {
                w.source.status().device.queried
            })
            .await;
        let device = world.source.status().device;
        assert_eq!(device.battery_design, Some(600));
        assert_eq!(device.battery_full, Some(550));
        assert_eq!(device.battery_present, Some(200));
        assert_eq!(device.battery_charging, Some(ChargingStatus::Charging));
        world.sink.set_battery(
            BatteryRef(0),
            Some(Battery {
                charging: ChargingStatus::Discharging,
                ..battery
            }),
        );
        world
            .until("the new status", Duration::from_secs(1), |w| {
                w.source.status().device.battery_charging == Some(ChargingStatus::Discharging)
            })
            .await;
        no_resets(world);
    });
}

/// A wish made before the first contract is what the first Request asks
/// for: one contract, not the config's first and then this one.
/// The engine's own behaviour, not a rule of the spec.
#[test]
fn want_before_the_first_contract() {
    let world = World::new();
    let want = Want::Fixed {
        voltage: Millivolts(5000),
        current: Milliamps(1000),
    };
    both_ends(&world, want, Duration::from_secs(10), async |world| {
        world.sink.want(Want::Fixed {
            voltage: Millivolts(15000),
            current: Milliamps(2000),
        });
        world.cable.plug(PLUG);
        world.contract().await;
        assert_eq!(
            world.sink.status().contract.unwrap().voltage,
            Millivolts(15000)
        );
        let requests = world
            .source_events()
            .iter()
            .filter(|event| matches!(event, SourceEvent::State(SourceState::Negotiate)))
            .count();
        assert_eq!(requests, 1);
    });
}

/// 7.31.16.1, 7.31.16.2: PPS: the sink keeps the contract alive with a
/// Request every tPPSRequest, so the source's SourcePPSCommTimer never runs
/// out.
#[test]
fn pps_contract_kept_alive() {
    let world = World::new();
    let want = Want::Pps {
        voltage: Millivolts(10200),
        current: Milliamps(2500),
    };
    both_ends(&world, want, Duration::from_secs(40), async |world| {
        world.cable.plug(PLUG);
        world.contract().await;
        assert_eq!(
            world.source.status().contract.unwrap().kind,
            SourceContractKind::Pps
        );
        Timer::after(Duration::from_secs(30)).await;
        assert_eq!(world.source.status().state, SourceState::Ready);
        let contract = world.sink.status().contract.unwrap();
        assert_eq!(contract.kind, SinkContractKind::Pps);
        assert_eq!(contract.voltage, Millivolts(10200));
        no_resets(world);
    });
}

/// Table 4.6: within the PPS APDO a step of at most vPpsSmallStep gets its
/// PS_RDY within tPpsSrcTransSmall (25 ms) of the Accept, a larger one
/// within tPpsSrcTransLarge (275 ms), with the converter reading 250 mV over
/// the target (a board's ADC error) and the sink drawing. The phone's 20 mV
/// step down under load ended in a Hard Reset before (2026-10-12).
#[test]
fn pps_steps_table_4_6_ps_rdy_in_time() {
    let world = World::new();
    let want = Want::Pps {
        voltage: Millivolts(7100),
        current: Milliamps(3000),
    };
    both_ends(&world, want, Duration::from_secs(20), async |world| {
        world.path.with(|path| path.reading_offset = 250.0);
        world.cable.plug(PLUG);
        world.contract().await;
        // From the Accept to the PS_RDY on the source's port log; the spec
        // counts from the Accept's GoodCRC, a little later.
        let transition = async |voltage: u32, limit: Duration| {
            while world.source_port.try_next_log().is_some() {}
            world.sink.want(Want::Pps {
                voltage: Millivolts(voltage),
                current: Milliamps(3000),
            });
            world
                .until("PS_RDY", Duration::from_secs(1), |w| {
                    w.sink.status().state == SinkState::Ready
                        && w.sink.status().contract.map(|c| c.voltage) == Some(Millivolts(voltage))
                })
                .await;
            let sent = |control: ControlType| {
                std::iter::from_fn(|| world.source_port.try_next_log()).find_map(
                    |entry| match entry {
                        PortLog::Sent(m)
                            if m.header.message_type() == MessageType::Control(control) =>
                        {
                            Some(m.at)
                        }
                        _ => None,
                    },
                )
            };
            let accept = sent(ControlType::Accept).unwrap();
            let ps_rdy = sent(ControlType::PsRdy).unwrap();
            let took = ps_rdy - accept;
            assert!(took <= limit, "{voltage} mV: {took:?}");
        };
        transition(7080, ms(25)).await;
        transition(7060, ms(25)).await;
        transition(9000, ms(275)).await;
        transition(7000, ms(275)).await;
        let vbus = world.vbus().0;
        assert!((6900..=7100).contains(&vbus), "{vbus}");
        no_resets(world);
    });
}

/// A new Want in a contract, then unplug and plug again.
/// The engine's own behaviour, not a rule of the spec.
#[test]
fn new_want_then_replug() {
    let world = World::new();
    let want = Want::Fixed {
        voltage: Millivolts(5000),
        current: Milliamps(1000),
    };
    both_ends(&world, want, Duration::from_secs(20), async |world| {
        world.cable.plug(PLUG);
        world.contract().await;
        world.sink.want(Want::MostPower {
            max_voltage: Millivolts(20000),
        });
        world
            .until("20 V", Duration::from_secs(2), |w| {
                w.source.status().contract.map(|c| c.voltage) == Some(Millivolts(20000))
                    && w.sink.status().state == SinkState::Ready
            })
            .await;
        // Without an e-marker the cable carries 3 A.
        assert_eq!(
            world.sink.status().contract.unwrap().current,
            Milliamps(3000)
        );
        let vbus = world.vbus().0;
        assert!((19500..=20500).contains(&vbus), "{vbus}");

        world.cable.unplug();
        world
            .until("both detached", Duration::from_secs(1), |w| {
                w.source.status().state == SourceState::Idle
                    && w.sink.status().state == SinkState::Idle
            })
            .await;
        Timer::after(ms(500)).await;
        world.cable.plug(PLUG);
        world.contract().await;
        // The Want stays for the next source.
        assert_eq!(
            world.sink.status().contract.unwrap().voltage,
            Millivolts(20000)
        );
        no_resets(world);
    });
}

/// A source that sends its caps right at vSafe5V after a Hard Reset, to a
/// sink whose port reads VBUS seldom: the caps have to be taken, or the
/// source hard resets for the Request that never comes, again and again
/// (the sink's GoodCRC on the caps resets its HardResetCounter). Found by
/// the audit of 2026-10-12.
/// The crate's own behaviour, not a rule of the spec.
#[test]
fn fast_caps_after_a_hard_reset_reach_a_slow_sink() {
    let world = World::new();
    let want = Want::Fixed {
        voltage: Millivolts(9000),
        current: Milliamps(2000),
    };
    let mut source = source_config();
    source.first_caps_delay = ms(2);
    let mut sink_port = sim::SINK_PORT_CONFIG;
    sink_port.detach_poll = ms(100);
    both_ends_with(
        &world,
        want,
        Duration::from_secs(20),
        source,
        sink_port,
        async |world| {
            world.cable.plug(PLUG);
            world
                .path
                .with(|path| path.temperature = Some(DeciCelsius(500)));
            world.contract().await;
            let _ = world.source_events();
            // The supply overheats: Hard Reset, Cooling, and from vSafe5V
            // again once it cooled.
            world
                .path
                .with(|path| path.temperature = Some(DeciCelsius(950)));
            world
                .until("cooling", Duration::from_secs(5), |w| {
                    w.source.status().state == SourceState::Cooling
                })
                .await;
            world
                .path
                .with(|path| path.temperature = Some(DeciCelsius(700)));
            world
                .until("contract again", Duration::from_secs(6), |w| {
                    w.source.status().state == SourceState::Ready
                        && w.sink.status().contract.is_some()
                })
                .await;
            Timer::after(Duration::from_secs(3)).await;
            let resets: Vec<_> = world
                .source_events()
                .into_iter()
                .filter(|e| matches!(e, SourceEvent::HardReset(_)))
                .collect();
            assert_eq!(
                resets,
                [SourceEvent::HardReset(SourceHardResetReason::SupplyFault)]
            );
            assert_eq!(world.sink.status().state, SinkState::Ready);
        },
    );
}
