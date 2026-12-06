//! A sink port against a scripted source on the virtual cable, in virtual
//! time. Tests that check a rule name its section (PD 3.2, or USB Type-C).

#[cfg(feature = "defmt")]
mod defmt_host;

mod harness;

use core::future::Future;

use embassy_futures::join::join;
use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_time::{Duration, Instant, Timer, with_timeout};
use harness::run;
use harness::sink::{Heard, SimSink};
use ok_usbc_pd::codec::frame::{Frame, Reset, Sop};
use ok_usbc_pd::message::Message;
use ok_usbc_pd::message::header::{
    ControlType, DataRole, DataType, PowerRole, Sender, SpecRevision,
};
use ok_usbc_pd::phy::{CcLine, CcTermination, NoVconn, Rp, Termination};
use ok_usbc_pd::port::{
    Attachment, Port, PortConfigError, PortEvent, PortHandle, PortLink, PortLog, RpCurrent,
    SinkRole,
};
use ok_usbc_pd::raw::RawPort;
use ok_usbc_pd::sim::{self, Cable, End, Plug, SimCc, SimPhy};
use ok_usbc_pd::units::Millivolts;

/// The sink port under test: `Port` on the simulated PHY and CC lines, with no
/// VCONN.
type SinkPort<'a> = Port<'a, NoopRawMutex, SimPhy<'a>, SimCc<'a>, SimCc<'a>, NoVconn>;

fn ms(millis: u64) -> Duration {
    Duration::from_millis(millis)
}

/// The plug the tests insert: the CC wire is CC2 at both ends, and the cable
/// has no e-marker.
const PLUG: Plug = Plug {
    wire: [CcLine::Cc2, CcLine::Cc2],
    e_marker: false,
};

/// The VBUS of a source on attach, before any contract: vSafe5V.
const VSAFE_5V: Millivolts = Millivolts(5000);

/// The sink port on end A, the scripted source on end B with its Rp.
fn setup<'a>(
    cable: &'a Cable,
    link: &'a PortLink<NoopRawMutex>,
) -> (
    SinkPort<'a>,
    PortHandle<'a, NoopRawMutex, SinkRole>,
    SimSink<'a>,
    SimCc<'a>,
) {
    let (phy_a, cc_a, phy_b, cc_b) = cable.ends();
    let (port, handle) =
        Port::new_sink(link, phy_a, cc_a, cc_a, NoVconn, sim::SINK_PORT_CONFIG).unwrap();
    let source = SimSink::source(phy_b, cc_b, CcLine::Cc2, Rp::SinkTxOk);
    (port, handle, source, cc_b)
}

/// Runs `port` until `body` is done. The port itself never returns.
async fn drive(port: &mut SinkPort<'_>, body: impl Future<Output = ()>) {
    match select(port.run(), body).await {
        Either::First(never) => never,
        Either::Second(()) => {}
    }
}

/// A Source_Capabilities message of one Fixed PDO: 5 V, 3 A, with Unconstrained
/// Power set.
fn caps() -> Message {
    Message::data(
        DataType::SourceCapabilities,
        Sender::SOURCE_DFP,
        SpecRevision::V3,
        &[0x0801_912C],
    )
    .unwrap()
}

/// USB Type-C, states AttachWait.SNK and Attached.SNK: the sink shows Rd and
/// attaches only with Rp on a CC line and VBUS present; the attach names the
/// line and the Rp current.
#[test]
fn attach_needs_rp_and_vbus() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, _source, _) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            assert_eq!(cable.termination(End::A), Termination::Rd);
            // Rp without VBUS: no attach (USB Type-C: Attached.SNK needs
            // VBUS).
            cable.plug(PLUG);
            assert!(with_timeout(ms(600), handle.wait_attach()).await.is_err());
            cable.set_vbus(VSAFE_5V);
            let attachment = with_timeout(ms(400), handle.wait_attach()).await.unwrap();
            assert_eq!(
                attachment,
                Attachment {
                    line: CcLine::Cc2,
                    ra: false,
                    rp: Some(RpCurrent::Ma3000),
                }
            );
            assert_eq!(handle.vbus(), Some(VSAFE_5V));
        }),
    );
}

/// USB Type-C, Table 5.1: the sink reads the source's Rp as its Type-C
/// Current: SinkTxOK is the 3 A Rp, SinkTxNG the 1.5 A Rp.
#[test]
fn rp_level_is_read_as_the_offered_current() {
    for (rp, current) in [
        (Rp::SinkTxOk, RpCurrent::Ma3000),
        (Rp::SinkTxNg, RpCurrent::Ma1500),
    ] {
        let cable = Cable::new();
        let link = PortLink::new();
        let (mut port, mut handle, _source, mut cc_b) = setup(&cable, &link);
        run(
            Duration::from_secs(5),
            drive(&mut port, async {
                cc_b.set(Termination::Rp(rp));
                cable.set_vbus(VSAFE_5V);
                cable.plug(PLUG);
                assert_eq!(handle.wait_attach().await.rp, Some(current));
            }),
        );
    }
}

/// 5.3.2: the sink port answers the source's caps on SOP with a GoodCRC and
/// hands them over. SOP' is for a cable plug, which only the VCONN Source
/// talks to (7.13): a sink that is none listens to no SOP', so no GoodCRC and
/// nothing handed over.
#[test]
fn good_crc_from_a_sink_and_sop_prime_ignored() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut source, _) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.set_vbus(VSAFE_5V);
            cable.plug(PLUG);
            handle.wait_attach().await;
            assert!(matches!(
                source.send(caps()).await,
                Some(Heard::GoodCrc { message_id: 0, .. })
            ));
            assert!(matches!(
                handle.next_event().await,
                PortEvent::Message(Sop::Sop, m) if m.message_type() == caps().message_type()
            ));
            // SOP' is for the cable; a sink is no VCONN source.
            let mut cable_message = Message::control(
                ControlType::GetSourceCap,
                Sender::PortToCable,
                SpecRevision::V3,
            )
            .unwrap();
            cable_message.set_message_id(0);
            source.transmit(Frame::Packet(
                cable_message.to_packet(Sop::SopPrime).unwrap(),
            ));
            assert_eq!(source.hear(ms(2)).await, None);
            assert!(with_timeout(ms(20), handle.next_event()).await.is_err());
        }),
    );
}

/// Table 6.2 (Port Data Role, bit 5): caps from a source that says it is the
/// UFP get their GoodCRC but do not reach the engine; the sink port runs Error
/// Recovery (its termination open), then attaches again.
#[test]
fn own_data_role_from_the_source_is_error_recovery_table_6_2() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut source, _) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.set_vbus(VSAFE_5V);
            cable.plug(PLUG);
            handle.wait_attach().await;
            let both_ufp = Sender::Port {
                power: PowerRole::Source,
                data: DataRole::Ufp,
            };
            let caps = Message::data(
                DataType::SourceCapabilities,
                both_ufp,
                SpecRevision::V3,
                &[0x0801_912C],
            )
            .unwrap();
            assert!(matches!(
                source.send(caps).await,
                Some(Heard::GoodCrc { .. })
            ));
            Timer::after(ms(10)).await;
            assert_eq!(cable.termination(End::A), Termination::Open);
            assert_eq!(handle.next_event().await, PortEvent::Detached);
            assert!(matches!(handle.next_event().await, PortEvent::Attached(_)));
        }),
    );
}

/// 7.2: in an Explicit Contract at PD 3.x a sink starts an AMS only when Rp
/// is SinkTxOK.
#[test]
fn ams_start_waits_for_sink_tx_ok_7_2() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut source, mut cc_b) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.set_vbus(VSAFE_5V);
            cable.plug(PLUG);
            handle.wait_attach().await;
            handle.set_collision_avoidance(true);
            cc_b.set(Termination::Rp(Rp::SinkTxNg));
            let get_caps = Message::control(
                ControlType::GetSourceCap,
                Sender::SINK_UFP,
                SpecRevision::V3,
            )
            .unwrap();
            let release = async {
                assert_eq!(source.hear(ms(30)).await, None);
                cc_b.set(Termination::Rp(Rp::SinkTxOk));
                source.hear_message(ms(10)).await.unwrap()
            };
            let (sent, heard) = join(handle.send_first(get_caps), release).await;
            sent.unwrap();
            assert_eq!(
                heard.message_type(),
                ok_usbc_pd::message::header::MessageType::Control(ControlType::GetSourceCap)
            );
            // Answers in the source's AMS go out at once.
            cc_b.set(Termination::Rp(Rp::SinkTxNg));
            let accept =
                Message::control(ControlType::Accept, Sender::SINK_UFP, SpecRevision::V3).unwrap();
            let (sent, heard) = join(handle.send(accept), source.hear_message(ms(10))).await;
            sent.unwrap();
            assert!(heard.is_some());
        }),
    );
}

/// 5.2.2: before an Explicit Contract Rp is the USB Type-C current, not
/// collision avoidance: a source with 1.5 A Rp would hold the sink's first
/// message for ever. In a contract the wait ends after 500 ms anyway.
#[test]
fn sink_tx_ok_only_in_a_contract_and_not_for_ever() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut source, mut cc_b) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.set_vbus(VSAFE_5V);
            cable.plug(PLUG);
            handle.wait_attach().await;
            cc_b.set(Termination::Rp(Rp::SinkTxNg));
            let soft_reset = || {
                Message::control(ControlType::SoftReset, Sender::SINK_UFP, SpecRevision::V3)
                    .unwrap()
            };
            let (sent, heard) =
                join(handle.send_first(soft_reset()), source.hear_message(ms(10))).await;
            sent.unwrap();
            assert!(heard.is_some());
            handle.set_collision_avoidance(true);
            let start = Instant::now();
            let (sent, heard) = join(
                handle.send_first(soft_reset()),
                source.hear_message(ms(700)),
            )
            .await;
            sent.unwrap();
            assert!(heard.is_some());
            assert!(start.elapsed() >= ms(500), "{:?}", start.elapsed());
        }),
    );
}

/// USB Type-C, state Attached.SNK: an attached sink detaches when VBUS goes
/// (here to 3 V), within 200 ms.
#[test]
fn detach_when_vbus_goes() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, _source, _) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.set_vbus(VSAFE_5V);
            cable.plug(PLUG);
            handle.wait_attach().await;
            cable.set_vbus(Millivolts(3000));
            assert_eq!(
                with_timeout(ms(200), handle.next_event()).await,
                Ok(PortEvent::Detached)
            );
        }),
    );
}

/// A line above any Rp (vRd-3.0 is at most 2.04 V) is a fault, not a 3 A
/// source: no attach while one reads so, and an attached line that does is
/// gone. Logged once per spell.
#[test]
fn cc_over_range_is_no_rp() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, _source, _) = setup(&cable, &link);
    let over_range_logs = |link: &PortLink<NoopRawMutex>| {
        std::iter::from_fn(|| link.try_next_log())
            .filter(|entry| matches!(entry, PortLog::CcOverRange { .. }))
            .count()
    };
    run(
        Duration::from_secs(10),
        drive(&mut port, async {
            cable.set_vbus(VSAFE_5V);
            // The other line, not the one with the source's Rp.
            cable.force_cc(End::A, CcLine::Cc1, Some(Millivolts(2800)));
            cable.plug(PLUG);
            assert!(with_timeout(ms(800), handle.wait_attach()).await.is_err());
            assert_eq!(over_range_logs(&link), 1);
            cable.force_cc(End::A, CcLine::Cc1, None);
            assert_eq!(
                with_timeout(ms(400), handle.wait_attach())
                    .await
                    .map(|a| a.line),
                Ok(CcLine::Cc2)
            );
            // The attached line itself.
            cable.force_cc(End::A, CcLine::Cc2, Some(Millivolts(3300)));
            assert_eq!(
                with_timeout(ms(200), handle.next_event()).await,
                Ok(PortEvent::Detached)
            );
            assert_eq!(over_range_logs(&link), 1);
        }),
    );
}

/// A raw sink port: the attach of a sink, the source's messages handed over
/// with their GoodCRC sent.
/// The port's own behaviour, not a rule of the spec.
#[test]
fn raw_sink_port_attaches_and_acknowledges() {
    let cable = Cable::new();
    let link: PortLink<NoopRawMutex> = PortLink::new();
    let (phy_a, cc_a, phy_b, cc_b) = cable.ends();
    let (mut port, mut handle) =
        RawPort::new_sink(&link, phy_a, cc_a, cc_a, NoVconn, sim::SINK_PORT_CONFIG).unwrap();
    let mut source = SimSink::source(phy_b, cc_b, CcLine::Cc2, Rp::SinkTxOk);
    run(Duration::from_secs(5), async {
        let body = async {
            cable.set_vbus(VSAFE_5V);
            cable.plug(PLUG);
            assert!(matches!(handle.next_event().await, PortEvent::Attached(_)));
            assert!(matches!(
                source.send(caps()).await,
                Some(Heard::GoodCrc { message_id: 0, .. })
            ));
            assert!(matches!(
                handle.next_event().await,
                PortEvent::Message(Sop::Sop, _)
            ));
        };
        match select(port.run(), body).await {
            Either::First(never) => never,
            Either::Second(()) => {}
        }
    });
}

/// The port's own behaviour, not a rule of the spec: the sink port's config
/// needs its Rp thresholds in order.
#[test]
fn rp_thresholds_in_order() {
    let mut config = sim::SINK_PORT_CONFIG;
    assert_eq!(config.validate(), Ok(()));
    config.rp.over = config.rp.high;
    assert_eq!(config.validate(), Err(PortConfigError::RpThresholdOrder));
}

/// The VBUS thresholds in the order of vSafe0V, vSinkDisconnect and vSafe5V
/// (USB Type-C), tCCDebounce of 100-200 ms (USB Type-C), and the timing the
/// port needs: each wrong field is refused with its error.
#[test]
fn sink_port_config_checks_vbus_and_timing() {
    let good = sim::SINK_PORT_CONFIG;
    let mut vbus = good;
    if let Some(thresholds) = &mut vbus.vbus {
        thresholds.disconnect = thresholds.present;
    }
    assert_eq!(vbus.validate(), Err(PortConfigError::VbusThresholdOrder));
    let mut no_vbus = good;
    no_vbus.vbus = None;
    assert_eq!(no_vbus.validate(), Ok(()));
    for debounce in [99, 201] {
        let mut config = good;
        config.attach_debounce = ms(debounce);
        assert_eq!(config.validate(), Err(PortConfigError::AttachDebounce));
    }
    let mut config = good;
    config.attach_poll = ms(0);
    assert_eq!(config.validate(), Err(PortConfigError::ZeroPoll));
    let mut config = good;
    config.detach_poll = ms(0);
    assert_eq!(config.validate(), Err(PortConfigError::ZeroPoll));
    let mut config = good;
    config.detach_readings = 0;
    assert_eq!(config.validate(), Err(PortConfigError::ZeroDetachReadings));
}

/// PD 3.2 9.2.4, note 3: the source takes VBUS to vSafe0V and back in a Hard
/// Reset; the sink port must not take that for a detach.
#[test]
fn vbus_may_go_during_a_hard_reset() {
    for sent_by_us in [false, true] {
        let cable = Cable::new();
        let link = PortLink::new();
        let (mut port, mut handle, mut source, _) = setup(&cable, &link);
        run(
            Duration::from_secs(10),
            drive(&mut port, async {
                cable.set_vbus(VSAFE_5V);
                cable.plug(PLUG);
                handle.wait_attach().await;
                if sent_by_us {
                    let (sent, heard) = join(handle.hard_reset(), source.hear(ms(5))).await;
                    sent.unwrap();
                    assert_eq!(heard, Some(Heard::HardReset));
                } else {
                    source.transmit(Frame::Reset(Reset::Hard));
                    assert_eq!(handle.next_event().await, PortEvent::HardReset);
                }
                Timer::after(ms(30)).await;
                cable.set_vbus(Millivolts(0));
                Timer::after(ms(1500)).await;
                assert_eq!(handle.vbus(), Some(Millivolts(0)));
                cable.set_vbus(VSAFE_5V);
                assert!(with_timeout(ms(1500), handle.next_event()).await.is_err());
                assert!(handle.is_attached());
                // Outside the reset, VBUS gone is a detach again.
                cable.set_vbus(Millivolts(0));
                assert_eq!(
                    with_timeout(ms(200), handle.next_event()).await,
                    Ok(PortEvent::Detached)
                );
            }),
        );
    }
}

/// A frame that went by before the port listened is lost, as on a PHY.
/// The port's own behaviour, not a rule of the spec.
#[test]
fn frame_before_the_attach_is_lost() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut source, _) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.set_vbus(VSAFE_5V);
            cable.plug(PLUG);
            Timer::after(ms(120)).await;
            let mut message = caps();
            message.set_message_id(0);
            source.transmit(Frame::Packet(message.to_packet(Sop::Sop).unwrap()));
            assert_eq!(source.hear(ms(2)).await, None);
            handle.wait_attach().await;
            assert!(with_timeout(ms(50), handle.next_event()).await.is_err());
        }),
    );
}

/// The Hard Reset's VBUS window ends once VBUS is back: a source that then
/// drops it again is gone (found by the random tests, 2026-10-12).
/// The port's own behaviour, not a rule of the spec.
#[test]
fn vbus_gone_after_the_hard_reset_cycle_is_a_detach() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut source, _) = setup(&cable, &link);
    run(
        Duration::from_secs(10),
        drive(&mut port, async {
            cable.set_vbus(VSAFE_5V);
            cable.plug(PLUG);
            handle.wait_attach().await;
            source.transmit(Frame::Reset(Reset::Hard));
            assert_eq!(handle.next_event().await, PortEvent::HardReset);
            Timer::after(ms(30)).await;
            cable.set_vbus(Millivolts(0));
            Timer::after(ms(700)).await;
            cable.set_vbus(VSAFE_5V);
            Timer::after(ms(200)).await;
            // Well inside the 2.5 s window.
            cable.set_vbus(Millivolts(0));
            assert_eq!(
                with_timeout(ms(200), handle.next_event()).await,
                Ok(PortEvent::Detached)
            );
        }),
    );
}
