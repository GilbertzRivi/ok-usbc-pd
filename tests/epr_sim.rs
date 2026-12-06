//! EPR (PD 3.2 7.30, 9.2.26.3) with the source engine against the sink
//! engine on the virtual cable, an e-marker on its plug: entry, the EPR
//! caps and contracts, the keep-alive, the exits.

#[cfg(feature = "defmt")]
mod defmt_host;

mod harness;

use embassy_time::{Duration, Timer};
use harness::emarker::EMarker;
use harness::pair::{
    E_MARKED, PLUG, POWER_EPR, Setup, World, both_ends_setup, epr_source_config, ms, no_resets,
    sink_epr, source_epr,
};
use ok_usbc_pd::message::objects::EprEnterFailure;
use ok_usbc_pd::message::pdo::SourcePdo;
use ok_usbc_pd::sink::{SinkContractKind, SinkEvent, SinkState, Want};
use ok_usbc_pd::source::{SourceContractKind, SourceEvent, SourceState};
use ok_usbc_pd::units::{Milliamps, Millivolts, Milliwatts};

/// The setup with EPR on both ends: a source with the Port Maximum PDP `pdp` in
/// W, an EPR sink and an e-marker of a passive cable that is EPR Capable (5 A,
/// 50 V).
fn epr_setup(world: &World, pdp: u32) -> Setup<'_> {
    Setup {
        source: epr_source_config(),
        source_epr: Some(source_epr(pdp)),
        sink_epr: Some(sink_epr()),
        power: POWER_EPR,
        emarker: Some(EMarker::passive(&world.cable, Milliamps(5000), true, true)),
        ..Setup::new()
    }
}

/// Waits, for 4 s at most, until both engines are Ready and the sink holds an
/// EPR Mode contract at `voltage` in mV.
async fn epr_contract(world: &World, voltage: u32) {
    world
        .until("EPR contract", Duration::from_secs(4), |w| {
            let sink = w.sink.status();
            sink.epr
                && sink.state == SinkState::Ready
                && sink
                    .contract
                    .is_some_and(|c| c.voltage == Millivolts(voltage))
                && w.source.status().state == SourceState::Ready
        })
        .await;
}

/// 7.30.1: an EPR sink in an SPR contract with an EPR source over an EPR
/// cable enters EPR Mode; the EPR caps follow (6.5.18), and a 48 V Fixed
/// contract is made with an EPR_Request (7.30.3). Table 3.5 at 240 W: 28,
/// 36 and 48 V at 5 A, EPR AVS 15-48 V at 240 W.
#[test]
fn entry_and_48v_contract_7_30_1() {
    let world = World::new();
    let want = Want::MostPower {
        max_voltage: Millivolts(48000),
    };
    both_ends_setup(
        &world,
        want,
        Duration::from_secs(6),
        epr_setup(&world, 240),
        async |w| {
            w.cable.plug(E_MARKED);
            epr_contract(w, 48000).await;
            let sink = w.sink.status();
            let contract = sink.contract.unwrap();
            assert_eq!(contract.kind, SinkContractKind::Fixed);
            assert_eq!(contract.position, 10);
            assert!(contract.epr);
            assert_eq!(sink.caps.len(), 6);
            let epr: Vec<_> = sink.epr_caps.iter().copied().collect();
            assert_eq!(epr.len(), 4);
            for (pdo, voltage) in epr.iter().zip([28000, 36000, 48000]) {
                let SourcePdo::Fixed(fixed) = pdo else {
                    panic!("{epr:?}")
                };
                assert_eq!(fixed.voltage, Millivolts(voltage));
                assert_eq!(fixed.max_current, Milliamps(5000));
            }
            let SourcePdo::EprAvs(avs) = epr[3] else {
                panic!("{epr:?}")
            };
            assert_eq!(
                (avs.min_voltage, avs.max_voltage, avs.pdp),
                (Millivolts(15000), Millivolts(48000), Milliwatts(240_000))
            );
            let source = w.source.status();
            assert!(source.epr);
            assert!(source.contract.unwrap().epr);
            assert!(source.cable_plug.unwrap().epr());
            let vbus = w.vbus();
            assert!(vbus.0.abs_diff(48000) < 1500, "{vbus:?}");
            assert!(w.source_events().contains(&SourceEvent::EprEntered));
            assert!(w.sink_events().contains(&SinkEvent::EprEntered));
        },
    );
}

/// 7.30.1 steps 4 and 6: a passive cable that is not EPR Capable (20 V)
/// gets Enter Failed with "Cable not EPR Capable" (Table 6.28) after Enter
/// Acknowledged; the sink Soft Resets (9.2.26.3.2.2) and stays in SPR, at
/// 20 V, with no Hard Reset and no second try.
#[test]
fn cable_not_epr_capable_stays_in_spr_7_30_1() {
    let world = World::new();
    let want = Want::MostPower {
        max_voltage: Millivolts(48000),
    };
    let mut setup = epr_setup(&world, 240);
    setup.emarker = Some(EMarker::passive(
        &world.cable,
        Milliamps(5000),
        false,
        false,
    ));
    both_ends_setup(&world, want, Duration::from_secs(6), setup, async |w| {
        w.cable.plug(E_MARKED);
        w.until(
            "SPR contract after the failed entry",
            Duration::from_secs(3),
            |w| {
                let sink = w.sink.status();
                sink.state == SinkState::Ready
                    && sink
                        .contract
                        .is_some_and(|c| c.voltage == Millivolts(20000))
                    && w.sink_events_peek_failed()
            },
        )
        .await;
        Timer::after(ms(1500)).await;
        let sink = w.sink.status();
        assert!(!sink.epr);
        assert_eq!(sink.contract.unwrap().voltage, Millivolts(20000));
        let source = w.source_events();
        let failed = SourceEvent::EprEntryFailed(EprEnterFailure::CableNotEprCapable);
        assert_eq!(
            source.iter().filter(|e| **e == failed).count(),
            1,
            "{source:?}"
        );
        assert!(
            !source
                .iter()
                .any(|e| matches!(e, SourceEvent::HardReset(_))),
            "{source:?}"
        );
        let sink = w.sink_events();
        assert!(
            !sink.iter().any(|e| matches!(e, SinkEvent::HardReset(_))),
            "{sink:?}"
        );
    });
}

/// Without an e-marker there is no EPR cable to find (7.30.1): Enter
/// Failed, "Cable not EPR Capable".
#[test]
fn no_e_marker_no_epr_7_30_1() {
    let world = World::new();
    let want = Want::MostPower {
        max_voltage: Millivolts(48000),
    };
    let mut setup = epr_setup(&world, 240);
    setup.emarker = None;
    both_ends_setup(&world, want, Duration::from_secs(5), setup, async |w| {
        w.cable.plug(PLUG);
        w.until("failed entry", Duration::from_secs(3), |w| {
            w.sink_events_peek_failed()
        })
        .await;
        w.contract().await;
        assert!(!w.sink.status().epr);
        // A cable without an e-marker carries 3 A: 20 V at 3 A.
        let contract = w.sink.status().contract.unwrap();
        assert_eq!(contract.voltage, Millivolts(20000));
        assert_eq!(contract.current, Milliamps(3000));
    });
}

/// An SPR source does not set EPR Capable in its vSafe5V PDO (Table 6.8):
/// the EPR sink never asks for EPR Mode.
#[test]
fn spr_source_gets_no_entry_7_30_1() {
    let world = World::new();
    let want = Want::MostPower {
        max_voltage: Millivolts(48000),
    };
    let mut setup = epr_setup(&world, 240);
    setup.source_epr = None;
    both_ends_setup(&world, want, Duration::from_secs(4), setup, async |w| {
        w.cable.plug(E_MARKED);
        w.contract().await;
        Timer::after(ms(1000)).await;
        let SourcePdo::Fixed(first) = w.sink.status().caps[0] else {
            panic!()
        };
        assert!(!first.epr_capable);
        no_resets(w);
        let sink = w.sink.status();
        assert!(!sink.epr);
        assert_eq!(sink.contract.unwrap().voltage, Millivolts(20000));
    });
}

/// 7.30.5, 7.31.18: in EPR Mode the sink keeps the link busy with
/// EPR_Keep_Alive within tSinkEPRKeepAlive, so the source's
/// SourceEPRKeepAliveTimer never runs out: 10 s without a reset.
#[test]
fn keep_alive_holds_the_epr_contract_7_31_18() {
    let world = World::new();
    let want = Want::MostPower {
        max_voltage: Millivolts(48000),
    };
    both_ends_setup(
        &world,
        want,
        Duration::from_secs(16),
        epr_setup(&world, 240),
        async |w| {
            w.cable.plug(E_MARKED);
            epr_contract(w, 48000).await;
            w.source_events();
            w.sink_events();
            Timer::after(Duration::from_secs(10)).await;
            no_resets(w);
            assert!(w.source.status().epr && w.sink.status().epr);
            assert_eq!(w.sink.status().contract.unwrap().voltage, Millivolts(48000));
            let vbus = w.vbus();
            assert!(vbus.0.abs_diff(48000) < 1500, "{vbus:?}");
        },
    );
}

/// Table 3.5 at 140 W: only 28 V (5 A) and EPR AVS up to 28 V.
#[test]
fn source_140w_offers_28v_only_table_3_5() {
    let world = World::new();
    let want = Want::MostPower {
        max_voltage: Millivolts(48000),
    };
    both_ends_setup(
        &world,
        want,
        Duration::from_secs(6),
        epr_setup(&world, 140),
        async |w| {
            w.cable.plug(E_MARKED);
            epr_contract(w, 28000).await;
            let epr = w.sink.status().epr_caps;
            assert_eq!(epr.len(), 2, "{epr:?}");
            let SourcePdo::Fixed(fixed) = epr[0] else {
                panic!("{epr:?}")
            };
            assert_eq!(
                (fixed.voltage, fixed.max_current),
                (Millivolts(28000), Milliamps(5000))
            );
            let SourcePdo::EprAvs(avs) = epr[1] else {
                panic!("{epr:?}")
            };
            assert_eq!(
                (avs.max_voltage, avs.pdp),
                (Millivolts(28000), Milliwatts(140_000))
            );
            assert_eq!(w.sink.status().contract.unwrap().position, 8);
        },
    );
}

/// The EPR AVS APDO (Table 6.16) by an EPR_Request with an AVS RDO (Table
/// 6.22): 30 V at 4 A, under 240 W / 30 V.
#[test]
fn epr_avs_contract_table_6_22() {
    let world = World::new();
    let want = Want::Avs {
        voltage: Millivolts(30000),
        current: Milliamps(4000),
    };
    both_ends_setup(
        &world,
        want,
        Duration::from_secs(6),
        epr_setup(&world, 240),
        async |w| {
            w.cable.plug(E_MARKED);
            epr_contract(w, 30000).await;
            let sink = w.sink.status().contract.unwrap();
            assert_eq!(sink.kind, SinkContractKind::Avs);
            assert_eq!(sink.position, 11);
            assert_eq!(sink.current, Milliamps(4000));
            let source = w.source.status().contract.unwrap();
            assert_eq!(source.kind, SourceContractKind::EprAvs);
            assert_eq!(source.operating, Milliamps(4000));
            let vbus = w.vbus();
            assert!(vbus.0.abs_diff(30000) < 1000, "{vbus:?}");
            // A new voltage within the APDO, no Hard Reset.
            w.sink.want(Want::Avs {
                voltage: Millivolts(40000),
                current: Milliamps(5000),
            });
            epr_contract(w, 40000).await;
            // 240 W / 40 V = 6 A, held to 5 A.
            assert_eq!(w.sink.status().contract.unwrap().current, Milliamps(5000));
            no_resets(w);
        },
    );
}

/// Table 3.6: derated to 3 A, the EPR PDP is what 28 V carries at 3 A
/// (84 W) and every EPR PDO offers min(5 A, 84 W / V); the sink takes the
/// new caps in EPR Mode.
#[test]
fn derating_cuts_the_epr_pdp_table_3_6() {
    let world = World::new();
    let want = Want::MostPower {
        max_voltage: Millivolts(48000),
    };
    both_ends_setup(
        &world,
        want,
        Duration::from_secs(10),
        epr_setup(&world, 240),
        async |w| {
            w.cable.plug(E_MARKED);
            epr_contract(w, 48000).await;
            w.path
                .with(|path| path.temperature = Some(ok_usbc_pd::units::DeciCelsius(750)));
            w.until("derated EPR caps", Duration::from_secs(4), |w| {
                w.sink.status().epr_caps.first().is_some_and(
                    |pdo| matches!(pdo, SourcePdo::Fixed(f) if f.max_current == Milliamps(3000)),
                )
            })
            .await;
            let epr = w.sink.status().epr_caps;
            let currents: Vec<_> = epr
                .iter()
                .filter_map(|pdo| match pdo {
                    SourcePdo::Fixed(f) => Some(f.max_current.0),
                    _ => None,
                })
                .collect();
            assert_eq!(currents, [3000, 2330, 1750]);
            let SourcePdo::EprAvs(avs) = epr[3] else {
                panic!("{epr:?}")
            };
            assert_eq!(avs.pdp, Milliwatts(84_000));
            w.until("sink in the new caps", Duration::from_secs(2), |w| {
                let sink = w.sink.status();
                sink.epr
                    && sink.state == SinkState::Ready
                    && sink
                        .contract
                        .is_some_and(|c| c.voltage.0 * c.current.0 <= 84_000_000)
            })
            .await;
        },
    );
}

/// A replug starts in SPR again and enters EPR Mode again (7.1.3.2 for the
/// Hard Reset is the same start: EPR Mode is per contract chain).
#[test]
fn replug_enters_again() {
    let world = World::new();
    let want = Want::MostPower {
        max_voltage: Millivolts(48000),
    };
    both_ends_setup(
        &world,
        want,
        Duration::from_secs(12),
        epr_setup(&world, 240),
        async |w| {
            w.cable.plug(E_MARKED);
            epr_contract(w, 48000).await;
            w.cable.unplug();
            w.until("detach", Duration::from_secs(3), |w| {
                w.sink.status().state == SinkState::Idle && !w.source.status().epr
            })
            .await;
            w.cable.plug(E_MARKED);
            epr_contract(w, 48000).await;
        },
    );
}

/// 7.30.7.1: the sink leaves EPR Mode when downstream no longer allows it
/// (an SPR contract first, then the Exit, then the source's
/// Source_Capabilities) and enters it again when allowed, without a reset.
#[test]
fn sink_leaves_and_reenters_epr_7_30_7_1() {
    let world = World::new();
    let want = Want::MostPower {
        max_voltage: Millivolts(48000),
    };
    both_ends_setup(
        &world,
        want,
        Duration::from_secs(10),
        epr_setup(&world, 240),
        async |w| {
            w.cable.plug(E_MARKED);
            epr_contract(w, 48000).await;
            w.source_events();
            w.sink_events();
            w.sink.allow_epr(false);
            w.until("SPR at 20 V", Duration::from_secs(3), |w| {
                let sink = w.sink.status();
                !sink.epr
                    && !w.source.status().epr
                    && sink.state == SinkState::Ready
                    && sink
                        .contract
                        .is_some_and(|c| c.voltage == Millivolts(20000) && !c.epr)
            })
            .await;
            assert!(w.source_events().contains(&SourceEvent::EprExited));
            Timer::after(ms(1500)).await;
            assert!(!w.sink.status().epr);
            w.sink.allow_epr(true);
            epr_contract(w, 48000).await;
            no_resets(w);
        },
    );
}
