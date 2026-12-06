//! The port against a scripted sink on the virtual cable, in virtual time.
//! Tests that check a rule of PD 3.2 name its section.

#[cfg(feature = "defmt")]
mod defmt_host;

mod harness;

use core::future::Future;

use embassy_futures::join::join;
use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_time::{Duration, Instant, Timer};
use harness::run;
use harness::sink::{Heard, SINK, SimSink};
use ok_usbc_pd::codec::bmc::{HalfBits, LongHalfBits};
use ok_usbc_pd::codec::frame::{Frame, Reset, Sop};
use ok_usbc_pd::codec::symbol::Symbols;
use ok_usbc_pd::message::Message;
use ok_usbc_pd::message::header::{
    ControlType, DataRole, DataType, ExtendedType, PowerRole, Sender, SpecRevision,
};
use ok_usbc_pd::message::long::LongMessage;
use ok_usbc_pd::phy::{CcLine, Rp, RxError, Termination, TxError};
use ok_usbc_pd::port::{
    Attachment, GoodCrcAction, GoodCrcCorruption, GoodCrcPlan, Injection, MAX_GOOD_CRC_DELAY,
    MessageId, Port, PortConfigError, PortEvent, PortHandle, PortLink, PortLog, ReceiveError,
    SendError, SourceRole,
};
use ok_usbc_pd::raw::{RawPort, RawPortHandle};
use ok_usbc_pd::sim::{self, Cable, End, PhyFault, Plug, SimCc, SimPhy};

/// The port under test: a source on the simulated PHY and CC lines.
type SourcePort<'a> = Port<'a, NoopRawMutex, SimPhy<'a>, SimCc<'a>, SimCc<'a>, SimCc<'a>>;

/// A duration of `millis` milliseconds.
fn ms(millis: u64) -> Duration {
    Duration::from_millis(millis)
}

/// A cable without an e-marker; the CC wire is CC1 at both ends.
const PLUG: Plug = Plug {
    wire: [CcLine::Cc1, CcLine::Cc1],
    e_marker: false,
};

/// Builds the source port on end A of `cable` and the scripted sink on end B,
/// listening on CC1.
fn setup<'a>(
    cable: &'a Cable,
    link: &'a PortLink<NoopRawMutex>,
) -> (
    SourcePort<'a>,
    PortHandle<'a, NoopRawMutex, SourceRole>,
    SimSink<'a>,
) {
    let (phy_a, cc_a, phy_b, cc_b) = cable.ends();
    let (port, handle) = Port::new_source(link, phy_a, cc_a, cc_a, cc_a, sim::PORT_CONFIG).unwrap();
    (port, handle, SimSink::new(phy_b, cc_b, CcLine::Cc1))
}

/// USB Type-C, state Attached.SRC: needs Rd on exactly one CC line; Rd on
/// both is a Debug Accessory, which this source does not support.
#[test]
fn rd_on_both_lines_is_no_attach() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, _sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.force_cc(End::A, CcLine::Cc2, Some(sim::RD_SINK_TX_OK));
            cable.plug(PLUG);
            assert!(
                embassy_time::with_timeout(ms(800), handle.wait_attach())
                    .await
                    .is_err()
            );
            cable.force_cc(End::A, CcLine::Cc2, None);
            let attachment = embassy_time::with_timeout(ms(800), handle.wait_attach())
                .await
                .unwrap();
            assert_eq!(attachment.line, CcLine::Cc1);
        }),
    );
}

/// Runs the port next to the test body until the body is done.
async fn drive(port: &mut SourcePort<'_>, body: impl Future<Output = ()>) {
    match select(port.run(), body).await {
        Either::First(never) => never,
        Either::Second(()) => {}
    }
}

/// An Accept from the source (Source, DFP) in `revision`.
fn accept(revision: SpecRevision) -> Message {
    Message::control(ControlType::Accept, Sender::SOURCE_DFP, revision).unwrap()
}

/// Takes the queued log entries of the port.
fn logs(link: &PortLink<NoopRawMutex>) -> Vec<PortLog> {
    std::iter::from_fn(|| link.try_next_log()).collect()
}

/// USB Type-C: the source shows Rp (here SinkTxOK, the 3 A Rp of Table 5.1)
/// and attaches once Rd on one CC line is stable for its debounce
/// (tCCDebounce), within 300 ms; the attach names the line.
#[test]
fn attach_after_the_debounce() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, _sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            Timer::after(ms(300)).await;
            assert_eq!(cable.termination(End::A), Termination::Rp(Rp::SinkTxOk));
            cable.plug(PLUG);
            let plugged = Instant::now();
            let attachment = handle.wait_attach().await;
            assert!(Instant::now() - plugged >= sim::PORT_CONFIG.attach_debounce);
            assert!(Instant::now() - plugged <= ms(300));
            assert_eq!(
                attachment,
                Attachment {
                    line: CcLine::Cc1,
                    ra: false,
                    rp: None,
                }
            );
            assert!(handle.is_attached());
        }),
    );
}

/// USB Type-C, states AttachWait.SRC and Attached.SRC: Rd on CC2 and Ra on
/// CC1 (an e-marked cable) is an attach on CC2, and the port reports the Ra,
/// as the cable needs VCONN.
#[test]
fn attach_on_cc2_with_an_e_marker() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, _sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(Plug {
                wire: [CcLine::Cc2, CcLine::Cc1],
                e_marker: true,
            });
            let attachment = handle.wait_attach().await;
            assert_eq!(
                attachment,
                Attachment {
                    line: CcLine::Cc2,
                    ra: true,
                    rp: None,
                }
            );
        }),
    );
}

/// The port's own behaviour, not a rule of the spec: one reading of an open
/// CC line is a glitch (logged), two are a detach, within 150 ms.
#[test]
fn a_short_unplug_is_a_glitch_two_readings_a_detach() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, _sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            Timer::after(ms(10)).await;
            cable.unplug();
            // One reading of the open line, then the plug is back.
            Timer::after(ms(60)).await;
            cable.plug(PLUG);
            Timer::after(ms(200)).await;
            assert!(handle.is_attached());
            assert!(
                logs(&link)
                    .iter()
                    .any(|log| matches!(log, PortLog::CcGlitch { .. }))
            );

            cable.unplug();
            let unplugged = Instant::now();
            assert_eq!(handle.next_event().await, PortEvent::Detached);
            assert!(Instant::now() - unplugged <= ms(150));
            assert!(!handle.is_attached());
        }),
    );
}

#[test]
fn message_id_counter_7_32_2_counts_per_good_crc() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            for expected in (0..8).chain(0..3) {
                let (sent, heard) = embassy_futures::join::join(
                    handle.send(accept(SpecRevision::V3)),
                    sink.hear_message(ms(50)),
                )
                .await;
                assert_eq!(sent, Ok(()));
                assert_eq!(heard.unwrap().header().message_id(), expected);
            }
        }),
    );
}

#[test]
fn retries_7_32_2_without_good_crc() {
    for (revision, transmissions) in [(SpecRevision::V3, 3), (SpecRevision::V2, 4)] {
        let cable = Cable::new();
        let link = PortLink::new();
        let (mut port, mut handle, mut sink) = setup(&cable, &link);
        sink.good_crc = false;
        run(
            Duration::from_secs(5),
            drive(&mut port, async {
                cable.plug(PLUG);
                handle.wait_attach().await;
                let heard = async {
                    let mut heard = Vec::new();
                    while let Some(Heard::Message { message, at, .. }) = sink.hear(ms(20)).await {
                        heard.push((message.header().message_id(), at));
                    }
                    heard
                };
                let (sent, heard) =
                    embassy_futures::join::join(handle.send(accept(revision)), heard).await;
                assert_eq!(sent, Err(SendError::NoGoodCrc));
                assert_eq!(heard.len(), transmissions, "{revision:?}");
                // The same MessageID every time.
                assert!(heard.iter().all(|(id, _)| *id == 0));
                // A retry comes after tReceive without a GoodCRC (7.31.1).
                for pair in heard.windows(2) {
                    assert!(pair[1].1 - pair[0].1 >= Duration::from_micros(900));
                }
                // The partner may have taken it: the next message has the
                // next MessageID (PRL_Tx_Transmission_Error, 9.1.2.2.1.9).
                sink.good_crc = true;
                let next = async {
                    match sink.hear(ms(20)).await {
                        Some(Heard::Message { message, .. }) => message.header().message_id(),
                        other => panic!("{other:?}"),
                    }
                };
                let (sent, id) =
                    embassy_futures::join::join(handle.send(accept(revision)), next).await;
                assert_eq!(sent, Ok(()));
                assert_eq!(id, 1);
            }),
        );
    }
}

/// A caller that gives up on a message (drops the future) leaves it to run;
/// its result does not go to the next caller.
/// The port's own behaviour, not a rule of the spec.
#[test]
fn a_dropped_send_does_not_answer_the_next_one() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    sink.good_crc = false;
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let gave_up = embassy_time::with_timeout(
                Duration::from_micros(500),
                handle.send(accept(SpecRevision::V3)),
            )
            .await;
            assert!(gave_up.is_err());
            // The first one goes out and fails (3 transmissions without a
            // GoodCRC, nRetryCount 2), the second one gets its GoodCRC.
            let listen = async {
                let mut heard = 0;
                while sink.hear(ms(20)).await.is_some() {
                    heard += 1;
                    if heard == 3 {
                        sink.good_crc = true;
                    }
                }
            };
            let (sent, ()) =
                embassy_futures::join::join(handle.send(accept(SpecRevision::V3)), listen).await;
            assert_eq!(sent, Ok(()));
        }),
    );
}

/// 6.2: a message that breaks the spec does not leave the port: `send` refuses
/// it before anything goes on the line, and the port log says so. The
/// partner, a raw end, still gets through what it sends.
#[test]
fn invalid_message_is_not_sent_6_2() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let _ = logs(&link);
            // Reserved bit 21 of the RDO set.
            let bad = Message::data_unchecked(
                DataType::Request,
                SINK,
                SpecRevision::V3,
                &[1 << 28 | 1 << 21 | 100 << 10 | 100],
            );
            assert_eq!(
                handle.send(bad.clone()).await,
                Err(SendError::InvalidMessage)
            );
            assert!(sink.hear(ms(10)).await.is_none());
            assert!(logs(&link).iter().any(|log| matches!(
                log,
                PortLog::InvalidMessage(entry) if entry.header == bad.header()
            )));
            // Bit 5 set, the data role of a port, is reserved on SOP'.
            let to_plug =
                Message::control(ControlType::SoftReset, Sender::SOURCE_DFP, SpecRevision::V3)
                    .unwrap();
            assert_eq!(
                handle.send_on(Sop::SopPrime, to_plug).await,
                Err(SendError::InvalidMessage)
            );
        }),
    );
}

#[test]
fn good_crc_6_3_1_and_duplicates_dropped_7_32_3() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let request =
                Message::data_unchecked(DataType::Request, SINK, SpecRevision::V2, &[0x1234_5678]);
            // The GoodCRC carries the MessageID and the revision of the
            // message.
            let good_crc = sink.send(request.clone()).await;
            assert!(matches!(
                good_crc,
                Some(Heard::GoodCrc {
                    sop: Sop::Sop,
                    message_id: 0,
                    revision: SpecRevision::V2,
                    ..
                })
            ));
            let event = embassy_time::with_timeout(ms(10), handle.next_event()).await;
            let Ok(PortEvent::Message(Sop::Sop, received)) = event else {
                panic!("{event:?}")
            };
            assert_eq!(received.objects().collect::<Vec<_>>(), [0x1234_5678]);

            // A retry with the same MessageID is acknowledged and dropped.
            let mut retry = request;
            retry.set_message_id(0);
            sink.transmit(Frame::Packet(retry.to_packet_unchecked(Sop::Sop)));
            assert!(matches!(
                sink.hear(ms(5)).await,
                Some(Heard::GoodCrc { message_id: 0, .. })
            ));
            assert!(
                embassy_time::with_timeout(ms(20), handle.next_event())
                    .await
                    .is_err()
            );
        }),
    );
}

/// 9.1.2.4: Hard Reset Signaling from the sink resets the protocol layer and
/// is passed to the engine; MessageID counting starts over (7.32.2), so the
/// next message has MessageID 0.
#[test]
fn hard_reset_received() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            for _ in 0..3 {
                let (sent, _) = embassy_futures::join::join(
                    handle.send(accept(SpecRevision::V3)),
                    sink.hear_message(ms(50)),
                )
                .await;
                assert_eq!(sent, Ok(()));
            }
            sink.transmit(Frame::Reset(Reset::Hard));
            assert_eq!(handle.next_event().await, PortEvent::HardReset);
            // MessageID counting starts over (7.32.2).
            let (sent, heard) = embassy_futures::join::join(
                handle.send(accept(SpecRevision::V3)),
                sink.hear_message(ms(50)),
            )
            .await;
            assert_eq!(sent, Ok(()));
            assert_eq!(heard.unwrap().header().message_id(), 0);
        }),
    );
}

/// 9.1.2.4.3: on the engine's Hard Reset request the port sends Hard Reset
/// Signaling (Table 5.4), and the sink hears it.
#[test]
fn hard_reset_sent() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let (sent, heard) =
                embassy_futures::join::join(handle.hard_reset(), sink.hear(ms(10))).await;
            assert_eq!(sent, Ok(()));
            assert_eq!(heard, Some(Heard::HardReset));
        }),
    );
}

#[test]
fn collision_avoidance_7_2_waits_t_sink_tx_after_sink_tx_ng() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let asked = Instant::now();
            let watch = async {
                Timer::after(ms(1)).await;
                assert_eq!(cable.termination(End::A), Termination::Rp(Rp::SinkTxNg));
                sink.hear(ms(50)).await
            };
            let (sent, heard) =
                embassy_futures::join::join(handle.send_first(accept(SpecRevision::V3)), watch)
                    .await;
            assert_eq!(sent, Ok(()));
            let Some(Heard::Message { at, .. }) = heard else {
                panic!()
            };
            // tSinkTx 16-20 ms (Table 7.9).
            assert!(at - asked >= ms(16));
            handle.ams_done().await.unwrap();
            assert_eq!(cable.termination(End::A), Termination::Rp(Rp::SinkTxOk));
        }),
    );
}

/// The port's own behaviour, not a rule of the spec: the engine's next
/// message goes out 1 ms after the end of the port's GoodCRC at the earliest.
#[test]
fn holdoff_after_good_crc() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let request = Message::data_unchecked(DataType::Request, SINK, SpecRevision::V3, &[1]);
            let Some(Heard::GoodCrc { at: acked, .. }) = sink.send(request).await else {
                panic!()
            };
            handle.next_event().await;
            let (sent, heard) = embassy_futures::join::join(
                handle.send(accept(SpecRevision::V3)),
                sink.hear(ms(20)),
            )
            .await;
            assert_eq!(sent, Ok(()));
            let Some(Heard::Message { at, .. }) = heard else {
                panic!()
            };
            // The Accept starts 1 ms after the end of the port's GoodCRC.
            // Both `at`s are frame ends as the sink hears them, and the
            // GoodCRC is as long as the Accept: 149 bits (preamble 64, SOP
            // 20, header 20, CRC 40, EOP 5) of 3.3 us, ~495 us.
            assert!(
                at - acked >= Duration::from_micros(1000 + 490),
                "{:?}",
                at - acked
            );
        }),
    );
}

/// USB Type-C, state ErrorRecovery: the port opens its CC termination and turns
/// VCONN off, here for 240 ms as VCONN was on; then the sink attaches again.
#[test]
fn error_recovery_drops_rp_then_attaches_again() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, _sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            handle.set_vconn(true).await.unwrap();
            assert_eq!(cable.vconn(End::A), [false, true]);
            let started = Instant::now();
            let watch = async {
                Timer::after(ms(10)).await;
                assert_eq!(cable.termination(End::A), Termination::Open);
                assert_eq!(cable.vconn(End::A), [false, false]);
            };
            let (done, ()) = embassy_futures::join::join(handle.error_recovery(), watch).await;
            assert_eq!(done, Ok(()));
            assert!(Instant::now() - started >= ms(240));
            assert_eq!(handle.next_event().await, PortEvent::Detached);
            assert!(matches!(handle.next_event().await, PortEvent::Attached(_)));
        }),
    );
}

/// The source port's CC thresholds in the order short, Ra, Rd, open for each
/// Rp level, tCCDebounce of 100-200 ms (USB Type-C): each wrong field is
/// refused with its error, and `Port::new_source` refuses the config.
#[test]
fn source_port_config_checks_thresholds_and_timing() {
    let good = sim::PORT_CONFIG;
    assert_eq!(good.validate(), Ok(()));
    let mut config = good;
    config.sink_tx_ok.rd_min = config.sink_tx_ok.ra_min;
    assert_eq!(
        config.validate(),
        Err(PortConfigError::ThresholdOrder(Rp::SinkTxOk))
    );
    let mut config = good;
    config.sink_tx_ng.open = config.sink_tx_ng.rd_min;
    assert_eq!(
        config.validate(),
        Err(PortConfigError::ThresholdOrder(Rp::SinkTxNg))
    );
    let mut config = good;
    config.attach_debounce = ms(250);
    assert_eq!(config.validate(), Err(PortConfigError::AttachDebounce));
    let mut config = good;
    config.detach_readings = 0;
    assert_eq!(config.validate(), Err(PortConfigError::ZeroDetachReadings));
    let cable = Cable::new();
    let link = PortLink::<NoopRawMutex>::new();
    let (phy_a, cc_a, _, _) = cable.ends();
    assert!(matches!(
        Port::new_source(&link, phy_a, cc_a, cc_a, cc_a, config),
        Err(PortConfigError::ZeroDetachReadings)
    ));
}

/// Table 6.2 (Port Data Role, bit 5): a message on SOP from a partner that
/// says it is the DFP too gets its GoodCRC, is not handed to the engine, and
/// the port runs Error Recovery; the engine's pending request is refused.
#[test]
fn own_data_role_from_the_partner_is_error_recovery_table_6_2() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let both_dfp = Sender::Port {
                power: PowerRole::Sink,
                data: DataRole::Dfp,
            };
            let message = Message::data_unchecked(
                DataType::Request,
                both_dfp,
                SpecRevision::V3,
                &[0x1234_5678],
            );
            let talk = async {
                assert!(matches!(
                    sink.send(message).await,
                    Some(Heard::GoodCrc { .. })
                ));
                Timer::after(ms(10)).await;
                assert_eq!(cable.termination(End::A), Termination::Open);
            };
            let (sent, ()) = join(handle.send(accept(SpecRevision::V3)), talk).await;
            assert_eq!(sent, Err(SendError::NotAttached));
            assert_eq!(handle.next_event().await, PortEvent::Detached);
            assert!(
                logs(&link)
                    .iter()
                    .any(|log| matches!(log, PortLog::WrongDataRole(_)))
            );
            assert!(matches!(handle.next_event().await, PortEvent::Attached(_)));
        }),
    );
}

/// The port's own behaviour, not a rule of the spec: a PHY that fails to send
/// fails the message with `SendError::Transmit` and logs the error; a Hard
/// Reset whose transmit times out may have gone out, so MessageIDs restart
/// anyway (`transmit_hard_reset`), while a hardware failure fails it.
#[test]
fn phy_transmit_errors() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    let fail = |transmit| PhyFault {
        transmit: Some(transmit),
        ..PhyFault::NONE
    };
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            cable.fail_phy(End::A, fail(TxError::Hardware));
            assert_eq!(
                handle.send(accept(SpecRevision::V3)).await,
                Err(SendError::Transmit)
            );
            assert_eq!(handle.hard_reset().await, Err(SendError::Transmit));
            assert!(logs(&link).contains(&PortLog::TxError(TxError::Hardware)));
            cable.fail_phy(End::A, fail(TxError::Timeout));
            assert_eq!(handle.hard_reset().await, Ok(()));
            assert!(logs(&link).contains(&PortLog::TxError(TxError::Timeout)));
            cable.fail_phy(End::A, PhyFault::NONE);
            let (sent, heard) = join(handle.send(accept(SpecRevision::V3)), sink.hear(ms(5))).await;
            sent.unwrap();
            let Some(Heard::Message { message, .. }) = heard else {
                panic!("{heard:?}")
            };
            assert_eq!(message.header().message_id(), 0);
        }),
    );
}

/// 7.31.1, Table 7.9: with a PHY that stamps the end of a frame the port
/// logs each GoodCRC's delay from the end of the message; past tTransmit
/// (195 us) it logs a `TimingViolation` too.
#[test]
fn good_crc_delay_and_timing_violation_7_31_1() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let ping = || Message::control(ControlType::Ping, SINK, SpecRevision::V3).unwrap();
            assert!(sink.send(ping()).await.is_some());
            let delays: Vec<_> = logs(&link)
                .into_iter()
                .filter_map(|log| match log {
                    PortLog::GoodCrcSent { delay, .. } => Some(delay),
                    _ => None,
                })
                .collect();
            let [Some(delay)] = delays[..] else {
                panic!("{delays:?}")
            };
            assert!(delay <= Duration::from_micros(195), "{delay:?}");
            cable.fail_phy(
                End::A,
                PhyFault {
                    late: Duration::from_micros(300),
                    ..PhyFault::NONE
                },
            );
            assert!(sink.send(ping()).await.is_some());
            let violations: Vec<_> = logs(&link)
                .into_iter()
                .filter_map(|log| match log {
                    PortLog::TimingViolation { delay, .. } => Some(delay),
                    _ => None,
                })
                .collect();
            let [delay] = violations[..] else {
                panic!("{violations:?}")
            };
            assert!(delay >= Duration::from_micros(300), "{delay:?}");
        }),
    );
}

/// The port's own behaviour, not a rule of the spec: a PHY whose receive
/// fails is logged and listened to again a few ms later, without a busy
/// loop (the harness panics on one); the port takes frames again once it
/// receives.
#[test]
fn phy_receive_error_is_no_busy_loop() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            cable.fail_phy(
                End::A,
                PhyFault {
                    receive: Some(RxError::Hardware),
                    ..PhyFault::NONE
                },
            );
            Timer::after(ms(100)).await;
            let errors = logs(&link)
                .iter()
                .filter(|log| **log == PortLog::RxError(RxError::Hardware))
                .count();
            assert!((10..=60).contains(&errors), "{errors}");
            cable.fail_phy(End::A, PhyFault::NONE);
            Timer::after(ms(5)).await;
            let ping = Message::control(ControlType::Ping, SINK, SpecRevision::V3).unwrap();
            assert!(sink.send(ping).await.is_some());
            assert!(matches!(
                handle.next_event().await,
                PortEvent::Message(Sop::Sop, _)
            ));
        }),
    );
}

/// The port's own behaviour, not a rule of the spec: with nothing attached
/// `send` fails at once with `NotAttached`, and `receive` waits out its
/// timeout.
#[test]
fn send_without_a_sink() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, _sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            assert_eq!(
                handle.send(accept(SpecRevision::V3)).await,
                Err(SendError::NotAttached)
            );
            let started = Instant::now();
            assert_eq!(handle.receive(ms(30)).await, Err(ReceiveError::Timeout));
            assert!(Instant::now() - started >= ms(30));
        }),
    );
}

#[test]
fn partner_message_instead_of_good_crc_discards_ours_9_1_2_3_5() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let talk_over = async {
                // Hear the port's message without acknowledging it, and answer
                // with a new message of our own in the GoodCRC's place.
                sink.good_crc = false;
                let Some(Heard::Message { message, .. }) = sink.hear(ms(10)).await else {
                    panic!()
                };
                let first_id = message.header().message_id();
                let request =
                    Message::data_unchecked(DataType::Request, SINK, SpecRevision::V3, &[7]);
                sink.transmit(Frame::Packet(request.to_packet_unchecked(Sop::Sop)));
                // The port acknowledges that and does not retry its own.
                let mut heard = Vec::new();
                sink.good_crc = true;
                while let Some(frame) = sink.hear(ms(5)).await {
                    heard.push(frame);
                }
                (first_id, heard)
            };
            let (sent, (first_id, heard)) =
                embassy_futures::join::join(handle.send(accept(SpecRevision::V3)), talk_over).await;
            assert_eq!(sent, Err(SendError::Discarded));
            assert_eq!(heard.len(), 1, "{heard:?}");
            assert!(matches!(heard[0], Heard::GoodCrc { message_id: 0, .. }));
            assert!(matches!(
                handle.next_event().await,
                PortEvent::Message(Sop::Sop, _)
            ));
            let logged = logs(&link);
            assert!(logged.contains(&PortLog::ReceivedDuringTransmit));
            assert!(logged.contains(&PortLog::Discarded { sop: Sop::Sop }));
            // The discarded message used up its MessageID
            // (PRL_Tx_Discard_Message).
            let (sent, heard) = embassy_futures::join::join(
                handle.send(accept(SpecRevision::V3)),
                sink.hear(ms(10)),
            )
            .await;
            assert_eq!(sent, Ok(()));
            let Some(Heard::Message { message, .. }) = heard else {
                panic!()
            };
            assert_eq!(message.header().message_id(), (first_id + 1) % 8);
        }),
    );
}

#[test]
fn partner_retry_instead_of_good_crc_leaves_ours_to_retry_9_1_2_3_4() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let request = Message::data_unchecked(DataType::Request, SINK, SpecRevision::V3, &[7]);
            let mut retry = request.clone();
            retry.set_message_id(0);
            sink.send(request).await.unwrap();
            handle.next_event().await;
            let talk_over = async {
                sink.good_crc = false;
                let Some(Heard::Message { message, .. }) = sink.hear(ms(10)).await else {
                    panic!()
                };
                let first_id = message.header().message_id();
                // The same message again: a retry, which is acknowledged and
                // dropped.
                sink.transmit(Frame::Packet(retry.to_packet_unchecked(Sop::Sop)));
                let mut heard = Vec::new();
                sink.good_crc = true;
                while let Some(frame) = sink.hear(ms(5)).await {
                    heard.push(frame);
                }
                (first_id, heard)
            };
            let (sent, (first_id, heard)) =
                embassy_futures::join::join(handle.send(accept(SpecRevision::V3)), talk_over).await;
            assert_eq!(sent, Ok(()));
            assert!(matches!(heard[0], Heard::GoodCrc { message_id: 0, .. }));
            assert!(
                matches!(&heard[1], Heard::Message { message, .. } if message.header().message_id() == first_id)
            );
            assert!(
                !logs(&link)
                    .iter()
                    .any(|log| matches!(log, PortLog::Discarded { .. }))
            );
        }),
    );
}

#[test]
fn new_message_discards_the_waiting_one_7_3() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            // Our AMS waits tSinkTx after SinkTxNG; the sink's Request still
            // comes in that window, so the waiting message never goes out.
            let asked = async {
                let sent = handle.send_first(accept(SpecRevision::V3)).await;
                (sent, Instant::now())
            };
            let talk = async {
                Timer::after(ms(5)).await;
                let request =
                    Message::data_unchecked(DataType::Request, SINK, SpecRevision::V3, &[7]);
                sink.send(request).await.unwrap();
                let mut heard = Vec::new();
                while let Some(frame) = sink.hear(ms(30)).await {
                    heard.push(frame);
                }
                heard
            };
            let ((sent, _), heard) = embassy_futures::join::join(asked, talk).await;
            assert_eq!(sent, Err(SendError::Discarded));
            assert!(heard.is_empty(), "{heard:?}");
            assert!(matches!(
                handle.next_event().await,
                PortEvent::Message(Sop::Sop, _)
            ));
            assert!(logs(&link).contains(&PortLog::Discarded { sop: Sop::Sop }));
        }),
    );
}

#[test]
fn ping_does_not_discard_the_waiting_one_9_1_2_3() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let talk = async {
                Timer::after(ms(5)).await;
                sink.send(Message::control(ControlType::Ping, SINK, SpecRevision::V3).unwrap())
                    .await
                    .unwrap();
                sink.hear_message(ms(30)).await
            };
            let (sent, heard) =
                embassy_futures::join::join(handle.send_first(accept(SpecRevision::V3)), talk)
                    .await;
            assert_eq!(sent, Ok(()));
            assert!(heard.is_some());
        }),
    );
}

/// 5.2.2: a port only starts to send when the line is idle (5.2.2.1). The
/// sink repeats a frame the port already took (a retry, 7.32.3, which
/// discards nothing): the port's message waits for its end and for the
/// GoodCRC after it.
#[test]
fn waits_for_the_line_to_be_idle() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            // The sink repeats a frame the port already took (a retry, which
            // discards nothing); the port's own message has to wait for its end
            // and for the GoodCRC after it.
            let request =
                Message::data_unchecked(DataType::Request, SINK, SpecRevision::V3, &[7; 7]);
            let mut retry = request.clone();
            retry.set_message_id(0);
            sink.send(request).await.unwrap();
            handle.next_event().await;
            Timer::after(ms(5)).await;
            sink.transmit(Frame::Packet(retry.to_packet_unchecked(Sop::Sop)));
            let started = Instant::now();
            let (sent, heard) =
                embassy_futures::join::join(handle.send(accept(SpecRevision::V3)), async {
                    let mut heard = Vec::new();
                    while let Some(frame) = sink.hear(ms(5)).await {
                        heard.push(frame);
                    }
                    heard
                })
                .await;
            assert_eq!(sent, Ok(()));
            let Some(Heard::Message { at, .. }) =
                heard.iter().find(|h| matches!(h, Heard::Message { .. }))
            else {
                panic!("{heard:?}")
            };
            // The request lasts ~1.4 ms; then the GoodCRC, then the holdoff.
            assert!(*at - started > ms(2), "{:?}", *at - started);
            assert!(
                !logs(&link)
                    .iter()
                    .any(|log| matches!(log, PortLog::FrameRejected(_)))
            );
        }),
    );
}

/// Table 6.2: the source asks the cable plug on SOP' as a port, with bits 8
/// (Cable Plug) and 5 (Reserved) at 0; the plug's answer gets the port's
/// GoodCRC on SOP' and is handed over on SOP'.
#[test]
fn cable_plug_on_sop_prime() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let discover =
                Message::discover_identity(Sender::PortToCable, SpecRevision::V3).unwrap();
            let answer = async {
                // send_cable_first waits tSinkTx before the message goes.
                let Some(Heard::Message { sop, message, .. }) = sink.hear(ms(30)).await else {
                    panic!()
                };
                assert_eq!(sop, Sop::SopPrime);
                // Bits 8 and 5 are 0 from a port on SOP' (Table 6.2).
                assert_eq!(message.header().bits() & (1 << 8 | 1 << 5), 0);
                let ack = Message::data_unchecked(
                    DataType::VendorDefined,
                    Sender::CablePlug,
                    SpecRevision::V3,
                    &[0xFF00_8041],
                );
                sink.transmit(Frame::Packet(ack.to_packet_unchecked(Sop::SopPrime)));
                sink.hear(ms(5)).await
            };
            let (sent, good_crc) =
                embassy_futures::join::join(handle.send_first_on(Sop::SopPrime, discover), answer)
                    .await;
            assert_eq!(sent, Ok(()));
            assert!(
                matches!(
                    good_crc,
                    Some(Heard::GoodCrc {
                        sop: Sop::SopPrime,
                        ..
                    })
                ),
                "{good_crc:?} {:?}",
                logs(&link)
            );
            let ack = handle.receive_on(Sop::SopPrime, ms(10)).await.unwrap();
            assert_eq!(ack.object(0), Some(0xFF00_8041));
        }),
    );
}

#[test]
fn soft_reset_7_32_2_restarts_sop_message_ids() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            for _ in 0..2 {
                let (sent, _) = embassy_futures::join::join(
                    handle.send(accept(SpecRevision::V3)),
                    sink.hear_message(ms(50)),
                )
                .await;
                assert_eq!(sent, Ok(()));
            }
            // The partner's last ID is forgotten too: its ID 0 counts as new.
            let first = Message::data_unchecked(DataType::Request, SINK, SpecRevision::V3, &[1]);
            assert!(sink.send(first.clone()).await.is_some());
            handle.next_event().await;
            handle.reset_protocol().await.unwrap();
            let (sent, heard) = embassy_futures::join::join(
                handle.send(accept(SpecRevision::V3)),
                sink.hear_message(ms(50)),
            )
            .await;
            assert_eq!(sent, Ok(()));
            assert_eq!(heard.unwrap().header().message_id(), 0);
            let mut again = first;
            again.set_message_id(0);
            sink.transmit(Frame::Packet(again.to_packet_unchecked(Sop::Sop)));
            sink.hear(ms(5)).await;
            assert!(matches!(handle.next_event().await, PortEvent::Message(..)));
        }),
    );
}

/// The port's own behaviour, not a rule of the spec: `drain_messages` throws
/// away the messages and Hard Resets that wait; it returns `false` once the
/// partner left.
#[test]
fn drain_messages_drops_what_came_before() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            sink.transmit(Frame::Reset(Reset::Hard));
            Timer::after(ms(5)).await;
            assert!(handle.event_waiting());
            assert!(handle.drain_messages());
            assert!(!handle.event_waiting());
            cable.unplug();
            Timer::after(ms(200)).await;
            assert!(!handle.drain_messages());
        }),
    );
}

/// 5.4.1: the port sends BIST Carrier Mode, the alternating 1s and 0s, as one
/// transmission, and logs it.
#[test]
fn bist_carrier_occupies_the_line() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, _sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            assert_eq!(handle.bist_carrier().await, Ok(()));
            assert!(logs(&link).contains(&PortLog::BistCarrier));
        }),
    );
}

/// A message the engine's queue cannot take gets no GoodCRC, so the partner
/// retries it later instead of losing it; a detach and the next attach still
/// get through, over the oldest message.
/// The port's own behaviour, not a rule of the spec.
#[test]
fn engine_inbox_full_gets_no_good_crc_and_keeps_the_attach() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let alert = |object| {
                Message::data_unchecked(DataType::Alert, SINK, SpecRevision::V3, &[object])
            };
            for object in 0..8 {
                assert!(sink.send(alert(object)).await.is_some(), "{object}");
                Timer::after(ms(2)).await;
            }
            assert!(!logs(&link).contains(&PortLog::EngineInboxFull));
            assert!(sink.send(alert(8)).await.is_none());
            assert!(logs(&link).contains(&PortLog::EngineInboxFull));
            // Taking one makes room for the retry.
            assert!(matches!(handle.next_event().await, PortEvent::Message(..)));
            assert!(sink.send(alert(8)).await.is_some());

            cable.unplug();
            Timer::after(ms(200)).await;
            cable.plug(PLUG);
            let attachment = handle.wait_attach().await;
            assert_eq!(attachment.line, CcLine::Cc1);
            assert!(!handle.event_waiting());
        }),
    );
}

/// The port's own behaviour, not a rule of the spec: an unplug while a send
/// waits out tSinkTx ends the send without hanging; after the detach VCONN is
/// off and Rp is back at SinkTxOK.
#[test]
fn detach_while_a_send_waits() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let (sent, _) = embassy_futures::join::join(
                handle.send_first(accept(SpecRevision::V3)),
                sink.hear(ms(30)),
            )
            .await;
            assert_eq!(sent, Ok(()));
            cable.unplug();
            // The send waits out tSinkTx while the port finds the detach.
            let sent = handle.send_first(accept(SpecRevision::V3)).await;
            assert!(
                sent.is_ok()
                    || sent == Err(SendError::NotAttached)
                    || sent == Err(SendError::NoGoodCrc),
                "{sent:?}"
            );
            Timer::after(ms(200)).await;
            assert!(!handle.is_attached());
            assert_eq!(cable.vconn(End::A), [false, false]);
            assert_eq!(cable.termination(End::A), Termination::Rp(Rp::SinkTxOk));
        }),
    );
}

#[test]
fn soft_reset_is_never_a_duplicate_7_32_3() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let request = Message::data_unchecked(DataType::Request, SINK, SpecRevision::V3, &[1]);
            assert!(sink.send(request).await.is_some());
            assert!(matches!(handle.next_event().await, PortEvent::Message(..)));
            // MessageID 0 again, as a Soft_Reset always has.
            let mut soft_reset =
                Message::control(ControlType::SoftReset, SINK, SpecRevision::V3).unwrap();
            soft_reset.set_message_id(0);
            sink.transmit(Frame::Packet(soft_reset.to_packet_unchecked(Sop::Sop)));
            assert!(matches!(
                sink.hear(ms(5)).await,
                Some(Heard::GoodCrc { message_id: 0, .. })
            ));
            let Ok(PortEvent::Message(_, received)) =
                embassy_time::with_timeout(ms(5), handle.next_event()).await
            else {
                panic!()
            };
            assert_eq!(
                received.header().message_type(),
                ok_usbc_pd::message::header::MessageType::Control(ControlType::SoftReset)
            );
        }),
    );
}

#[test]
fn good_crc_within_t_transmit_7_31_1() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            // A frame at 300 kbit/s, as the virtual cable sends it.
            let length_of = |half_bits: usize| Duration::from_nanos(1_662 * half_bits as u64);
            for objects in 1..=7 {
                let request = Message::data_unchecked(
                    DataType::Request,
                    SINK,
                    SpecRevision::V3,
                    &vec![1; objects],
                );
                let length = ok_usbc_pd::codec::bmc::HalfBits::from(&Frame::Packet(
                    request.to_packet_unchecked(Sop::Sop),
                ))
                .len();
                let Some(Heard::GoodCrc { at: heard, .. }) = sink.send(request).await else {
                    panic!()
                };
                let (sent, _) = *sink
                    .sent
                    .iter()
                    .rev()
                    .find(|(_, frame)| matches!(frame, Frame::Packet(_)))
                    .unwrap();
                let mut good_crc =
                    Message::control(ControlType::GoodCrc, Sender::SOURCE_DFP, SpecRevision::V3)
                        .unwrap();
                good_crc.set_message_id(0);
                let good_crc_length = ok_usbc_pd::codec::bmc::HalfBits::from(&Frame::Packet(
                    good_crc.to_packet_unchecked(Sop::Sop),
                ))
                .len();
                // From the EOP of the request to the start of the GoodCRC: at
                // most tTransmit, 195 us (Table 7.9).
                let request_end = sent + length_of(length);
                let good_crc_start = heard - Duration::from_micros(6) - length_of(good_crc_length);
                assert!(
                    good_crc_start - request_end <= Duration::from_micros(195),
                    "{:?}",
                    good_crc_start - request_end
                );
                handle.next_event().await;
            }
        }),
    );
}

// Raw GoodCRC plans: what the partner sees when our GoodCRC is missing, late
// or wrong. It retries after tReceive (7.31.1); the message is taken once.

/// A Request from the sink, in 3.0, with an arbitrary RDO.
fn request() -> Message {
    Message::data_unchecked(DataType::Request, SINK, SpecRevision::V3, &[0x1234_5678])
}

/// How many packets the sink has transmitted, GoodCRCs and retries included.
fn packets_sent(sink: &SimSink) -> usize {
    sink.sent
        .iter()
        .filter(|(_, frame)| matches!(frame, Frame::Packet(_)))
        .count()
}

/// Checks that the port takes the sink's message once: a `Message` event
/// within 10 ms, and no second event within the next 20 ms.
async fn taken_once(handle: &mut PortHandle<'_, NoopRawMutex, SourceRole>) {
    let event = embassy_time::with_timeout(ms(10), handle.next_event()).await;
    assert!(
        matches!(event, Ok(PortEvent::Message(Sop::Sop, _))),
        "{event:?}"
    );
    assert!(
        embassy_time::with_timeout(ms(20), handle.next_event())
            .await
            .is_err()
    );
}

/// The port's own behaviour, not a rule of the spec: a raw GoodCRC plan skips
/// one GoodCRC; the message is dropped, the partner retries it, and the port
/// takes it once.
#[test]
fn raw_skipped_good_crc_drops_the_message_and_the_partner_retries() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            link.raw().set_good_crc_plan(GoodCrcPlan {
                action: GoodCrcAction::Skip,
                count: 1,
            });
            assert!(matches!(
                sink.send(request()).await,
                Some(Heard::GoodCrc { message_id: 0, .. })
            ));
            assert_eq!(packets_sent(&sink), 2);
            assert_eq!(link.raw().good_crc_plan_left(), 0);
            taken_once(&mut handle).await;
            assert!(logs(&link).contains(&PortLog::GoodCrcPlanned {
                sop: Sop::Sop,
                message_id: 0,
                action: GoodCrcAction::Skip,
            }));
        }),
    );
}

/// The port's own behaviour, not a rule of the spec: a raw GoodCRC plan delays
/// the GoodCRC by the time asked, at most `MAX_GOOD_CRC_DELAY`.
#[test]
fn raw_delayed_good_crc_comes_late_and_capped() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            for (asked, expected) in [(ms(2), ms(2)), (ms(500), MAX_GOOD_CRC_DELAY)] {
                link.raw().set_good_crc_plan(GoodCrcPlan {
                    action: GoodCrcAction::Delay(asked),
                    count: 1,
                });
                let mut message = request();
                message.set_message_id(packets_sent(&sink) as u8);
                sink.transmit(Frame::Packet(message.to_packet_unchecked(Sop::Sop)));
                let sent = sink.sent.last().unwrap().0;
                let Some(Heard::GoodCrc { at, .. }) = sink.hear(ms(20)).await else {
                    panic!()
                };
                // From the request's EOP to the GoodCRC's start, as in
                // `good_crc_within_t_transmit_7_31_1`.
                let length_of = |frame: &Frame| {
                    let half_bits = ok_usbc_pd::codec::bmc::HalfBits::from(frame).len();
                    Duration::from_nanos(1_662 * half_bits as u64)
                };
                let mut good_crc =
                    Message::control(ControlType::GoodCrc, Sender::SOURCE_DFP, SpecRevision::V3)
                        .unwrap();
                good_crc.set_message_id(message.header().message_id());
                let gap = at
                    - Duration::from_micros(6)
                    - length_of(&Frame::Packet(good_crc.to_packet_unchecked(Sop::Sop)))
                    - (sent + length_of(&Frame::Packet(message.to_packet_unchecked(Sop::Sop))));
                assert!(gap >= expected, "{gap:?}");
                assert!(gap <= expected + Duration::from_micros(195), "{gap:?}");
                taken_once(&mut handle).await;
            }
        }),
    );
}

/// The port's own behaviour, not a rule of the spec: a raw GoodCRC plan sends
/// a GoodCRC with a bad CRC or a wrong MessageID; the port takes the message,
/// the partner retries, and the retries are duplicates.
#[test]
fn raw_corrupted_good_crc_takes_the_message_and_the_partner_retries() {
    for (corruption, count) in [
        (GoodCrcCorruption::BadCrc, 1),
        (GoodCrcCorruption::WrongMessageId, 2),
    ] {
        let cable = Cable::new();
        let link = PortLink::new();
        let (mut port, mut handle, mut sink) = setup(&cable, &link);
        run(
            Duration::from_secs(5),
            drive(&mut port, async {
                cable.plug(PLUG);
                handle.wait_attach().await;
                link.raw().set_good_crc_plan(GoodCrcPlan {
                    action: GoodCrcAction::Corrupt(corruption),
                    count,
                });
                // The retries are duplicates: acknowledged, not taken again.
                assert!(matches!(
                    sink.send(request()).await,
                    Some(Heard::GoodCrc { message_id: 0, .. })
                ));
                assert_eq!(packets_sent(&sink), count as usize + 1);
                taken_once(&mut handle).await;
            }),
        );
    }
}

// The raw tap: a copy of every frame received, rejected ones too.

/// The port's own behaviour, not a rule of the spec: while it is on, the raw
/// tap copies every frame the port receives, frames with a bad CRC and SOP*
/// the port ignores too.
#[test]
fn raw_tap_copies_frames_rejected_ones_too() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let raw = link.raw();

            // Off: nothing.
            sink.send(request()).await.unwrap();
            assert!(raw.try_next_tap().is_none());

            raw.set_tap(true);
            let mut message = request();
            message.set_message_id(1);
            let packet = message.to_packet_unchecked(Sop::Sop);
            sink.send(message.clone()).await.unwrap();
            let entry = raw.next_tap().await;
            assert_eq!(entry.frame, Some(Ok(Frame::Packet(packet.clone()))));
            assert!(entry.intervals.is_none());

            // A bad CRC: tapped, and no GoodCRC.
            let crc = packet.crc() ^ 1;
            sink.transmit(Frame::Packet(packet.with_crc(crc)));
            assert_eq!(sink.hear(ms(2)).await, None);
            let entry = raw.try_next_tap().unwrap();
            assert_eq!(
                entry.frame,
                Some(Err(ok_usbc_pd::codec::decoder::DecodeError::Crc))
            );

            // A SOP* the port does not listen to (SOP'' it does, 6.1.2).
            sink.transmit(Frame::Packet(
                message.to_packet_unchecked(Sop::SopPrimeDebug),
            ));
            assert_eq!(sink.hear(ms(2)).await, None);
            let entry = raw.try_next_tap().unwrap();
            assert!(matches!(
                entry.frame,
                Some(Err(ok_usbc_pd::codec::decoder::DecodeError::Ignored(_)))
            ));

            raw.set_tap(false);
            sink.send(request()).await.unwrap();
            assert!(raw.try_next_tap().is_none());
            assert_eq!(raw.take_dropped_taps(), 0);
        }),
    );
}

/// The port's own behaviour, not a rule of the spec: the raw tap captures the
/// intervals of the next frame into a buffer it is lent, once; a short buffer
/// keeps the start of the frame.
#[test]
fn raw_tap_captures_intervals_on_request() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let raw = link.raw();
            raw.set_tap(true);
            // One interval per half-bit run of the frame the sink sent last,
            // and the PHY's end marker (0).
            let runs = |sink: &SimSink| {
                let half_bits =
                    ok_usbc_pd::codec::bmc::HalfBits::from(&sink.sent.last().unwrap().1);
                2 + half_bits
                    .iter()
                    .zip(half_bits.iter().skip(1))
                    .filter(|(a, b)| a != b)
                    .count()
            };

            assert!(
                raw.capture_intervals(Box::leak(vec![0; 500].into_boxed_slice()))
                    .is_none()
            );
            sink.send(request()).await.unwrap();
            let runs_first = runs(&sink);
            let intervals = raw.try_next_tap().unwrap().intervals.unwrap();
            assert_eq!(intervals.captured().len(), runs_first);
            assert_eq!(intervals.total() as usize, runs_first);
            assert_eq!(intervals.captured().last(), Some(&0));
            // Only the next frame: the buffer is used once.
            sink.send(request()).await.unwrap();
            assert!(raw.try_next_tap().unwrap().intervals.is_none());

            // A short buffer keeps the start of the frame.
            raw.capture_intervals(intervals.into_buffer());
            let short = raw
                .capture_intervals(Box::leak(vec![0; 10].into_boxed_slice()))
                .unwrap();
            assert_eq!(short.len(), 500);
            sink.send(request()).await.unwrap();
            let intervals = raw.try_next_tap().unwrap().intervals.unwrap();
            assert_eq!(intervals.captured().len(), 10);
            assert_eq!(intervals.total() as usize, runs(&sink));
            assert_eq!(intervals.captured().len(), 10);
        }),
    );
}

/// The port's own behaviour, not a rule of the spec: a raw GoodCRC plan sends
/// the GoodCRC with the wrong Specification Revision; the port takes the
/// message once.
#[test]
fn raw_good_crc_with_the_wrong_revision() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            link.raw().set_good_crc_plan(GoodCrcPlan {
                action: GoodCrcAction::Corrupt(GoodCrcCorruption::WrongRevision),
                count: 1,
            });
            assert!(matches!(
                sink.send(request()).await,
                Some(Heard::GoodCrc {
                    message_id: 0,
                    revision: SpecRevision::V2,
                    ..
                })
            ));
            taken_once(&mut handle).await;
        }),
    );
}

// Raw injections next to the engine, one value of layer 1-4 each.

/// The port's own behaviour, not a rule of the spec: a raw injection with
/// `MessageId::Auto` takes the next MessageID and reports the GoodCRC, one
/// with a fixed MessageID leaves the counter; the engine's next message goes
/// on from it.
#[test]
fn raw_inject_messages_with_auto_and_fixed_ids() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            let raw = link.raw();
            let message = |id| Injection::Message {
                sop: Sop::Sop,
                message: accept(SpecRevision::V3),
                id,
            };
            assert_eq!(
                raw.inject(message(MessageId::Auto), true).await,
                Err(SendError::NotAttached)
            );
            cable.plug(PLUG);
            handle.wait_attach().await;

            // Auto: the next MessageID, and the GoodCRC reported.
            let (report, heard) =
                join(raw.inject(message(MessageId::Auto), true), sink.hear(ms(5))).await;
            let report = report.unwrap();
            assert_eq!(report.message_id, Some(0));
            assert_eq!(report.good_crc, Some((Sop::Sop, 0)));
            let Some(Heard::Message { message: heard, .. }) = heard else {
                panic!("{heard:?}")
            };
            assert_eq!(heard.header().message_id(), 0);

            // Fixed: a duplicate of 0, without waiting; the counter stays.
            let (report, heard) = join(
                raw.inject(message(MessageId::Fixed(0)), false),
                sink.hear(ms(5)),
            )
            .await;
            assert_eq!(report.unwrap().good_crc, None);
            let Some(Heard::Message { message: heard, .. }) = heard else {
                panic!("{heard:?}")
            };
            assert_eq!(heard.header().message_id(), 0);

            // The engine's next message goes on from the counter.
            Timer::after(ms(2)).await;
            let (sent, heard) = join(handle.send(accept(SpecRevision::V3)), sink.hear(ms(5))).await;
            sent.unwrap();
            let Some(Heard::Message { message: heard, .. }) = heard else {
                panic!("{heard:?}")
            };
            assert_eq!(heard.header().message_id(), 1);
            let injected = logs(&link)
                .into_iter()
                .filter(|entry| matches!(entry, PortLog::Injected { .. }))
                .count();
            assert_eq!(injected, 2);
        }),
    );
}

/// 6.6.1, 9.1.2.4.1: Hard Reset Signaling where the GoodCRC of an injected
/// message would be ends the wait with `SendError::HardReset`; MessageIDs start
/// over, and the engine, whose message it was not, gets `PortEvent::HardReset`.
#[test]
fn raw_inject_hard_reset_instead_of_good_crc() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    sink.good_crc = false;
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            let raw = link.raw();
            cable.plug(PLUG);
            handle.wait_attach().await;
            let injection = Injection::Message {
                sop: Sop::Sop,
                message: accept(SpecRevision::V3),
                id: MessageId::Auto,
            };
            let reset = async {
                assert!(matches!(
                    sink.hear(ms(5)).await,
                    Some(Heard::Message { .. })
                ));
                sink.transmit(Frame::Reset(Reset::Hard));
            };
            let (report, ()) = join(raw.inject(injection, true), reset).await;
            assert_eq!(report, Err(SendError::HardReset));
            assert!(
                logs(&link)
                    .iter()
                    .any(|log| matches!(log, PortLog::HardResetReceived { .. }))
            );
            assert_eq!(handle.next_event().await, PortEvent::HardReset);
            sink.good_crc = true;
            let (sent, heard) = join(handle.send(accept(SpecRevision::V3)), sink.hear(ms(5))).await;
            sent.unwrap();
            let Some(Heard::Message { message, .. }) = heard else {
                panic!("{heard:?}")
            };
            assert_eq!(message.header().message_id(), 0);
        }),
    );
}

/// The port's own behaviour, not a rule of the spec: raw injections of a
/// frame with a bad CRC, of symbols without an EOP and of random half-bits go
/// on the line; the sink takes none of them.
#[test]
fn raw_inject_broken_frames_of_layers_1_to_3() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let raw = link.raw();
            let packet = accept(SpecRevision::V3).to_packet_unchecked(Sop::Sop);
            let crc = packet.crc() ^ 1;
            let symbols = Symbols::from(&Frame::Packet(packet.clone()));
            let without_eop = symbols.as_slice().split_last().unwrap().1;
            let levels = (0..200).map(|i| i % 3 == 0);
            for injection in [
                Injection::Frame(Frame::Packet(packet.with_crc(crc))),
                Injection::Symbols(Symbols::from_slice(without_eop).unwrap()),
                Injection::HalfBits(HalfBits::from_levels(levels).unwrap()),
            ] {
                let (report, heard) = join(raw.inject(injection, true), sink.hear(ms(3))).await;
                let report = report.unwrap();
                assert_eq!(report.message_id, None);
                assert_eq!(report.good_crc, None);
                assert!(
                    !matches!(heard, Some(Heard::Message { .. } | Heard::GoodCrc { .. })),
                    "{heard:?}"
                );
                Timer::after(ms(2)).await;
            }
        }),
    );
}

// RawPort: the port without an engine.

/// The raw port under test, on the simulated PHY and CC lines.
type TestRawPort<'a> = RawPort<'a, NoopRawMutex, SimPhy<'a>, SimCc<'a>, SimCc<'a>, SimCc<'a>>;

/// `setup` for a raw port: the port on end A of `cable` and the scripted sink
/// on end B, listening on CC1.
fn setup_raw<'a>(
    cable: &'a Cable,
    link: &'a PortLink<NoopRawMutex>,
) -> (
    TestRawPort<'a>,
    RawPortHandle<'a, NoopRawMutex, SourceRole>,
    SimSink<'a>,
) {
    let (phy_a, cc_a, phy_b, cc_b) = cable.ends();
    let (port, handle) =
        RawPort::new_source(link, phy_a, cc_a, cc_a, cc_a, sim::PORT_CONFIG).unwrap();
    (port, handle, SimSink::new(phy_b, cc_b, CcLine::Cc1))
}

/// Runs the raw port next to the test body until the body is done.
async fn drive_raw(port: &mut TestRawPort<'_>, body: impl Future<Output = ()>) {
    match select(port.run(), body).await {
        Either::First(never) => never,
        Either::Second(()) => {}
    }
}

/// Waits for the port's `Attached` event.
async fn raw_attach(handle: &mut RawPortHandle<'_, NoopRawMutex, SourceRole>) {
    assert!(matches!(handle.next_event().await, PortEvent::Attached(_)));
}

/// 6.5.1: an Unchunked Extended Message of 260 bytes of data reaches a raw
/// port that lent a long buffer, with its GoodCRC; without one it is no
/// frame the port takes, as without `raw`. The buffer comes back with the
/// message and has to be lent again.
#[test]
fn raw_long_buffer_takes_an_unchunked_message_6_5_1() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup_raw(&cable, &link);
    run(
        Duration::from_secs(5),
        drive_raw(&mut port, async {
            cable.plug(PLUG);
            raw_attach(&mut handle).await;
            let data = [0x5A; 260];
            let mut bytes = [0; 264];
            let message = LongMessage::unchunked(
                ExtendedType::SecurityRequest,
                SINK,
                SpecRevision::V3,
                &data,
                &mut bytes,
            )
            .unwrap();
            let words = LongHalfBits::words_for(message.bytes().len());
            let buffer = Box::leak(vec![0; words].into_boxed_slice());
            let long = message.to_long_half_bits(Sop::Sop, buffer).unwrap();

            sink.transmit_long(&long);
            assert!(sink.hear(ms(5)).await.is_none());
            assert!(handle.raw().try_receive_long().is_none());

            let lent = Box::leak(vec![0; 300].into_boxed_slice());
            assert!(handle.raw().lend_long_buffer(lent).is_none());
            sink.transmit_long(&long);
            assert!(matches!(
                sink.hear(ms(5)).await,
                Some(Heard::GoodCrc {
                    sop: Sop::Sop,
                    message_id: 0,
                    ..
                })
            ));
            let frame = handle.raw().receive_long().await;
            assert!(frame.crc_ok);
            assert_eq!(frame.bytes().len(), 268);
            let received = LongMessage::new(frame.payload()).unwrap();
            assert!(received.is_valid());
            assert_eq!(received.data(), &data[..]);
            assert_eq!(frame.into_buffer().len(), 300);

            // The buffer went with the message: the next one is not taken.
            sink.transmit_long(&long);
            assert!(sink.hear(ms(5)).await.is_none());
        }),
    );
}

/// 9.1.2.4.1: a Hard Reset sent by hand restarts the port's MessageIDs, so the
/// next `MessageId::Auto` is 0 again.
#[test]
fn raw_port_hard_reset_restarts_the_message_ids() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup_raw(&cable, &link);
    run(
        Duration::from_secs(5),
        drive_raw(&mut port, async {
            cable.plug(PLUG);
            raw_attach(&mut handle).await;
            let send = async |handle: &mut RawPortHandle<'_, NoopRawMutex, SourceRole>,
                              sink: &mut SimSink<'_>| {
                let (report, _) = join(
                    handle.send(Sop::Sop, accept(SpecRevision::V3), MessageId::Auto, true),
                    sink.hear(ms(5)),
                )
                .await;
                report.unwrap().message_id.unwrap()
            };
            assert_eq!(send(&mut handle, &mut sink).await, 0);
            assert_eq!(send(&mut handle, &mut sink).await, 1);
            let (sent, heard) = join(handle.hard_reset(), sink.hear(ms(5))).await;
            sent.unwrap();
            assert_eq!(heard, Some(Heard::HardReset));
            Timer::after(ms(5)).await;
            assert_eq!(send(&mut handle, &mut sink).await, 0);
        }),
    );
}

/// The port's own behaviour, not a rule of the spec: a raw port hands over a
/// retry too, sends with the MessageID given, and sets Rp and VCONN by hand.
#[test]
fn raw_port_hands_over_retries_and_sends_with_ids_by_hand() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup_raw(&cable, &link);
    run(
        Duration::from_secs(5),
        drive_raw(&mut port, async {
            cable.plug(PLUG);
            raw_attach(&mut handle).await;
            let mut message = request();
            message.set_message_id(4);
            for _ in 0..2 {
                sink.transmit(Frame::Packet(message.to_packet_unchecked(Sop::Sop)));
                assert!(matches!(
                    sink.hear(ms(2)).await,
                    Some(Heard::GoodCrc { message_id: 4, .. })
                ));
                assert!(matches!(
                    handle.try_next_event(),
                    Some(PortEvent::Message(Sop::Sop, _))
                ));
                Timer::after(ms(1)).await;
            }

            let (report, heard) = join(
                handle.send(
                    Sop::Sop,
                    accept(SpecRevision::V3),
                    MessageId::Fixed(3),
                    true,
                ),
                sink.hear(ms(5)),
            )
            .await;
            assert_eq!(report.unwrap().good_crc, Some((Sop::Sop, 3)));
            let Some(Heard::Message { message: heard, .. }) = heard else {
                panic!("{heard:?}")
            };
            assert_eq!(heard.header().message_id(), 3);

            handle.set_rp(Rp::SinkTxNg).await.unwrap();
            assert_eq!(cable.termination(End::A), Termination::Rp(Rp::SinkTxNg));
            handle.set_vconn(true).await.unwrap();
            assert_eq!(cable.vconn(End::A), [false, true]);
        }),
    );
}

/// The port's own behaviour, not a rule of the spec: a raw port with its
/// automatic GoodCRC off sends none; the GoodCRC goes out by hand.
#[test]
fn raw_port_without_auto_good_crc() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup_raw(&cable, &link);
    run(
        Duration::from_secs(5),
        drive_raw(&mut port, async {
            cable.plug(PLUG);
            raw_attach(&mut handle).await;
            handle.set_auto_good_crc(false);
            let mut message = request();
            message.set_message_id(2);
            sink.transmit(Frame::Packet(message.to_packet_unchecked(Sop::Sop)));
            assert_eq!(sink.hear(ms(2)).await, None);
            assert!(matches!(
                handle.next_event().await,
                PortEvent::Message(Sop::Sop, _)
            ));
            // The GoodCRC by hand.
            let good_crc =
                Message::control(ControlType::GoodCrc, Sender::SOURCE_DFP, SpecRevision::V3)
                    .unwrap();
            let (report, heard) = join(
                handle.send(Sop::Sop, good_crc, MessageId::Fixed(2), false),
                sink.hear(ms(5)),
            )
            .await;
            assert_eq!(report.unwrap().message_id, Some(2));
            assert!(matches!(heard, Some(Heard::GoodCrc { message_id: 2, .. })));
        }),
    );
}

/// The port's own behaviour, not a rule of the spec: a raw port with its
/// detach handling off stays attached after an unplug; switched on again, it
/// finds the detach.
#[test]
fn raw_port_detach_handling_switched_off() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, _sink) = setup_raw(&cable, &link);
    run(
        Duration::from_secs(5),
        drive_raw(&mut port, async {
            cable.plug(PLUG);
            raw_attach(&mut handle).await;
            handle.set_auto_detach(false);
            cable.unplug();
            assert!(
                embassy_time::with_timeout(ms(500), handle.next_event())
                    .await
                    .is_err()
            );
            assert!(handle.is_attached());
            handle.set_auto_detach(true);
            assert_eq!(
                embassy_time::with_timeout(ms(500), handle.next_event()).await,
                Ok(PortEvent::Detached)
            );
        }),
    );
}

/// The port's own behaviour, not a rule of the spec: a raw long frame goes on
/// the line for all its half-bits, and its buffer comes back, also when
/// nothing is attached; the sink rejects a frame that long.
#[test]
fn raw_inject_long_frame_and_the_buffer_comes_back() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup_raw(&cable, &link);
    run(
        Duration::from_secs(5),
        drive_raw(&mut port, async {
            let payload = [0xA5; 264];
            let words = LongHalfBits::words_for(payload.len());
            let buffer = Box::leak(vec![0; words].into_boxed_slice());
            let long = LongHalfBits::packet(Sop::Sop, &payload, 0x1234_5678, buffer).unwrap();
            let (result, long) = handle.raw().inject_long(long, false).await;
            assert_eq!(result, Err(SendError::NotAttached));
            let long = long.unwrap();

            cable.plug(PLUG);
            raw_attach(&mut handle).await;
            let started = Instant::now();
            let ((result, long), heard) =
                join(handle.raw().inject_long(long, true), sink.hear(ms(30))).await;
            let report = result.unwrap();
            let long = long.unwrap();
            assert_eq!(report.good_crc, None);
            // On the wire for all its half-bits.
            let length = Duration::from_nanos(1_662 * long.len() as u64);
            let took = report.released_at - started;
            assert!(length <= took && took <= length + ms(1), "{took:?}");
            // Longer than any frame a PD receiver takes.
            assert!(matches!(heard, Some(Heard::Rejected)), "{heard:?}");
            assert_eq!(long.into_buffer().len(), words);
        }),
    );
}

// Found by the random tests of source against sink (2026-10-12).

/// 7.3: a message the engine asked for while the partner's frame was on the
/// line, which the port had not taken yet, is discarded as one it held.
#[test]
fn queued_request_discarded_by_a_new_message_7_3() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let mut message = request();
            message.set_message_id(0);
            // The port is busy with this frame when the request comes.
            sink.transmit(Frame::Packet(message.to_packet_unchecked(Sop::Sop)));
            Timer::after(Duration::from_micros(100)).await;
            let (sent, _) = join(handle.send(accept(SpecRevision::V3)), sink.hear(ms(5))).await;
            assert_eq!(sent, Err(SendError::Discarded));
            assert!(matches!(
                handle.next_event().await,
                PortEvent::Message(Sop::Sop, _)
            ));
        }),
    );
}

/// 9.1.2.4.1: Hard Reset Signaling ends a message still waiting to go out: it
/// belongs to the session the reset ended.
#[test]
fn hard_reset_fails_the_waiting_message() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            // send_first waits tSinkTx before it goes.
            let reset = async {
                Timer::after(ms(5)).await;
                sink.transmit(Frame::Reset(Reset::Hard));
                sink.hear(ms(30)).await
            };
            let (sent, heard) = join(handle.send_first(accept(SpecRevision::V3)), reset).await;
            assert_eq!(sent, Err(SendError::HardReset));
            assert_eq!(heard, None);
        }),
    );
}

/// 5.3.2.3: a frame cut by an unplug ends without its EOP and is discarded;
/// nothing of it comes in the next session (the sim's cable cuts it; the port
/// flushes the PHY).
#[test]
fn frame_cut_by_a_detach_is_dropped() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let mut message =
                Message::data_unchecked(DataType::Request, SINK, SpecRevision::V3, &[7; 7]);
            message.set_message_id(3);
            sink.transmit(Frame::Packet(message.to_packet_unchecked(Sop::Sop)));
            Timer::after(Duration::from_micros(300)).await;
            cable.unplug();
            assert_eq!(handle.next_event().await, PortEvent::Detached);
            cable.plug(PLUG);
            handle.wait_attach().await;
            assert!(
                embassy_time::with_timeout(ms(50), handle.next_event())
                    .await
                    .is_err()
            );
        }),
    );
}

/// 6.1.2: SOP'' has a MessageIDCounter of its own, next to SOP and
/// SOP'; the port acknowledges the far cable plug's messages with a GoodCRC
/// on SOP'' and hands them over with their SOP*.
#[test]
fn cable_plug_on_sop_double_prime_6_1_2() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let get_status = Message::control(
                ControlType::GetStatus,
                Sender::PortToCable,
                SpecRevision::V3,
            )
            .unwrap();
            for expected in [0, 1] {
                let (sent, heard) = join(
                    handle.send_on(Sop::SopDoublePrime, get_status.clone()),
                    sink.hear(ms(30)),
                )
                .await;
                assert_eq!(sent, Ok(()));
                let Some(Heard::Message { sop, message, .. }) = heard else {
                    panic!("{heard:?}")
                };
                assert_eq!(sop, Sop::SopDoublePrime);
                assert_eq!(message.header().message_id(), expected);
            }
            // SOP and SOP' still start at 0.
            for sop in [Sop::Sop, Sop::SopPrime] {
                let (sent, heard) =
                    join(handle.send_on(sop, get_status.clone()), sink.hear(ms(30))).await;
                assert_eq!(sent, Ok(()));
                let Some(Heard::Message { message, .. }) = heard else {
                    panic!("{heard:?}")
                };
                assert_eq!(message.header().message_id(), 0, "{sop:?}");
            }
            let status = Message::extended_unchecked(
                ok_usbc_pd::message::header::ExtendedType::Status,
                Sender::CablePlug,
                SpecRevision::V3,
                &[40, 0],
            );
            sink.transmit(Frame::Packet(
                status.to_packet_unchecked(Sop::SopDoublePrime),
            ));
            let good_crc = sink.hear(ms(5)).await;
            assert!(
                matches!(
                    good_crc,
                    Some(Heard::GoodCrc {
                        sop: Sop::SopDoublePrime,
                        ..
                    })
                ),
                "{good_crc:?}"
            );
            let (sop, message) = handle
                .receive_on_or_partner(Sop::SopDoublePrime, ms(10))
                .await
                .unwrap();
            assert_eq!(sop, Sop::SopDoublePrime);
            assert_eq!(message.extended_data(), Some(&[40, 0][..]));
        }),
    );
}

/// 7.3 (Table 7.3): a message from a cable plug on SOP'' discards nothing
/// that waits on SOP.
#[test]
fn sop_double_prime_message_discards_nothing_7_3() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let plug_message =
                Message::control(ControlType::Accept, Sender::CablePlug, SpecRevision::V3).unwrap();
            sink.transmit(Frame::Packet(
                plug_message.to_packet_unchecked(Sop::SopDoublePrime),
            ));
            let (sent, heard) = join(handle.send(accept(SpecRevision::V3)), async {
                sink.hear(ms(5)).await;
                sink.hear_message(ms(50)).await
            })
            .await;
            assert_eq!(sent, Ok(()));
            assert!(heard.is_some_and(|m| m.is(ControlType::Accept)));
        }),
    );
}

/// 7.1.4: Cable Reset Signaling goes out and our SOP' and SOP'' counters
/// start over; SOP's does not.
#[test]
fn cable_reset_restarts_the_cable_message_ids_7_1_4() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let message = Message::control(
                ControlType::GetStatus,
                Sender::PortToCable,
                SpecRevision::V3,
            )
            .unwrap();
            for sop in [Sop::Sop, Sop::SopPrime, Sop::SopDoublePrime] {
                let (sent, _) = join(handle.send_on(sop, message.clone()), sink.hear(ms(30))).await;
                assert_eq!(sent, Ok(()));
            }
            let (reset, heard) = join(handle.cable_reset(), sink.hear(ms(30))).await;
            assert_eq!(reset, Ok(()));
            assert_eq!(heard, Some(Heard::Rejected), "Cable Reset is no packet");
            assert!(
                logs(&link)
                    .iter()
                    .any(|log| matches!(log, PortLog::CableResetSent { .. }))
            );
            for (sop, id) in [(Sop::SopPrime, 0), (Sop::SopDoublePrime, 0), (Sop::Sop, 1)] {
                let (_, heard) =
                    join(handle.send_on(sop, message.clone()), sink.hear(ms(30))).await;
                let Some(Heard::Message { message, .. }) = heard else {
                    panic!("{heard:?}")
                };
                assert_eq!(message.header().message_id(), id, "{sop:?}");
            }
        }),
    );
}

/// Table 6.2 bit 8: on SOP' only a cable plug's message gets the port's
/// GoodCRC; a message of the partner to the plug is the plug's to answer.
#[test]
fn sop_prime_message_of_the_partner_is_not_acknowledged_6_2_1() {
    let cable = Cable::new();
    let link = PortLink::new();
    let (mut port, mut handle, mut sink) = setup(&cable, &link);
    run(
        Duration::from_secs(5),
        drive(&mut port, async {
            cable.plug(PLUG);
            handle.wait_attach().await;
            let to_plug = Message::control(
                ControlType::GetStatus,
                Sender::PortToCable,
                SpecRevision::V3,
            )
            .unwrap();
            sink.transmit(Frame::Packet(to_plug.to_packet_unchecked(Sop::SopPrime)));
            assert_eq!(sink.hear(ms(2)).await, None);
            assert!(
                embassy_time::with_timeout(ms(10), handle.next_event())
                    .await
                    .is_err()
            );
            let from_plug =
                Message::control(ControlType::Accept, Sender::CablePlug, SpecRevision::V3).unwrap();
            sink.transmit(Frame::Packet(from_plug.to_packet_unchecked(Sop::SopPrime)));
            assert!(matches!(
                sink.hear(ms(2)).await,
                Some(Heard::GoodCrc {
                    sop: Sop::SopPrime,
                    ..
                })
            ));
        }),
    );
}
