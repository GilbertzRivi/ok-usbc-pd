//! The sink engine with a sink port on the virtual cable against a scripted
//! source, in virtual time. Tests that check a rule of PD 3.2 name its
//! section or table.

#[cfg(feature = "defmt")]
mod defmt_host;

mod harness;

use core::cell::RefCell;

use embassy_futures::select::{Either3, select3};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_time::{Duration, Instant, Timer, with_timeout};
use harness::run;
use harness::sink::{Heard, SimSink};
use ok_usbc_pd::codec::frame::{Frame, Reset};
use ok_usbc_pd::message::Message;
use ok_usbc_pd::message::header::{
    ControlType, DataType, ExtendedType, MessageType, Sender, SpecRevision,
};
use ok_usbc_pd::message::pdo::{
    FastRoleSwap, FixedSink, FixedSupply, Pps, PpsSink, SinkPdo, SourcePdo,
};
use ok_usbc_pd::message::rdo::{Request, RequestedPower};
use ok_usbc_pd::message::vdm::{Identity, VdmHeader};
use ok_usbc_pd::phy::{CcLine, NoVconn, Rp};
use ok_usbc_pd::port::{Port, PortLink};
use ok_usbc_pd::sim::{self, Cable, Plug};
use ok_usbc_pd::sink::{
    Sink, SinkConfig, SinkContract, SinkContractKind, SinkDraw, SinkEvent, SinkHardResetReason,
    SinkLink, SinkPdp, SinkPower, SinkQuery, SinkState, SourceAnswers, Want,
};
use ok_usbc_pd::units::{Milliamps, Millivolts, Milliwatts};

/// A duration of `millis` milliseconds.
fn ms(millis: u64) -> Duration {
    Duration::from_millis(millis)
}

/// A cable without an e-marker; the CC wire is CC1 at both ends.
const PLUG: Plug = Plug {
    wire: [CcLine::Cc1, CcLine::Cc1],
    e_marker: false,
};

/// The VBUS voltage the scripted source puts on the cable: vSafe5V.
const VSAFE_5V: Millivolts = Millivolts(5000);

/// What the engine let the load draw, and when.
struct Draws<'a>(&'a RefCell<Vec<(Instant, SinkDraw)>>);

impl SinkPower for Draws<'_> {
    async fn set(&mut self, draw: SinkDraw) {
        self.0.borrow_mut().push((Instant::now(), draw));
    }
}

/// A Fixed PDO of the sink: `voltage` mV at `current` mA; only the 5 V PDO has
/// the Higher Capability bit.
fn fixed_sink(voltage: u32, current: u32) -> SinkPdo {
    SinkPdo::Fixed(FixedSink {
        voltage: Millivolts(voltage),
        max_current: Milliamps(current),
        dual_role_power: false,
        higher_capability: voltage == 5000,
        unconstrained_power: false,
        usb_communications_capable: false,
        dual_role_data: false,
        fast_role_swap: FastRoleSwap::NotSupported,
    })
}

/// A sink config that wants `want`: Fixed 5 V and 9 V at 3 A, 15 V at 2 A and
/// PPS from 5 to 11 V at 3 A; PDP minimum 5, operational 27, maximum 45.
fn config(want: Want) -> SinkConfig {
    SinkConfig {
        pdos: heapless::Vec::from_slice(&[
            fixed_sink(5000, 3000),
            fixed_sink(9000, 3000),
            fixed_sink(15000, 2000),
            SinkPdo::Pps(PpsSink {
                min_voltage: Millivolts(5000),
                max_voltage: Millivolts(11000),
                max_current: Milliamps(3000),
            }),
        ])
        .unwrap(),
        want,
        usb_communications_capable: false,
        no_usb_suspend: true,
        identity: Identity {
            vid: 0xFFFF,
            pid: 0,
            xid: 0,
            bcd_device: 0x0100,
        },
        fw_version: 1,
        hw_version: 1,
        manufacturer: heapless::Vec::from_slice(b"ok-usbc-pd sink").unwrap(),
        pdp: SinkPdp {
            minimum: 5,
            operational: 27,
            maximum: 45,
        },
    }
}

/// The bits of a Fixed Supply PDO of the scripted source: `voltage` mV at
/// `current` mA; only the 5 V PDO has Unconstrained Power.
fn fixed_source(voltage: u32, current: u32) -> u32 {
    SourcePdo::Fixed(FixedSupply {
        voltage: Millivolts(voltage),
        max_current: Milliamps(current),
        dual_role_power: false,
        usb_suspend_supported: false,
        unconstrained_power: voltage == 5000,
        usb_communications_capable: false,
        dual_role_data: false,
        unchunked_extended_messages: false,
        epr_capable: false,
        peak_current: 0,
    })
    .bits()
}

/// The caps of the scripted source: 5 V, 9 V and 15 V at 3 A, PPS 5-11 V at
/// 3 A.
fn caps() -> Message {
    let pps = SourcePdo::Pps(Pps {
        min_voltage: Millivolts(5000),
        max_voltage: Millivolts(11000),
        max_current: Milliamps(3000),
        power_limited: false,
    })
    .bits();
    let objects = [
        fixed_source(5000, 3000),
        fixed_source(9000, 3000),
        fixed_source(15000, 3000),
        pps,
    ];
    Message::data(
        DataType::SourceCapabilities,
        Sender::SOURCE_DFP,
        SpecRevision::V3,
        &objects,
    )
    .unwrap()
}

/// A Source_Capabilities message with these `objects`, from the scripted
/// source in 3.0.
///
/// It is built unchecked: the scripted source sends caps that break the
/// spec as well (6.4.1.1).
fn source_caps(objects: &[u32]) -> Message {
    Message::data_unchecked(
        DataType::SourceCapabilities,
        Sender::SOURCE_DFP,
        SpecRevision::V3,
        objects,
    )
}

/// The PDOs of a Source_Capabilities message.
fn pdos(caps: &Message) -> Vec<SourcePdo> {
    caps.objects().map(SourcePdo::from_bits).collect()
}

/// A control message of `kind` from the scripted source in 3.0.
fn control(kind: ControlType) -> Message {
    Message::control(kind, Sender::SOURCE_DFP, SpecRevision::V3).unwrap()
}

/// Whether `message` is of type `kind`.
fn is(message: &Message, kind: MessageType) -> bool {
    message.message_type() == kind
}

/// What a test works with: the cable, the link of the sink engine, the
/// scripted source and the record of the draws.
struct Bench<'a> {
    cable: &'a Cable,
    sink: &'a SinkLink<NoopRawMutex>,
    source: SimSink<'a>,
    /// What the engine let the load draw, and when (`Draws`).
    draws: &'a RefCell<Vec<(Instant, SinkDraw)>>,
}

impl Bench<'_> {
    /// Plugged with vSafe5V, until the sink waits for the caps.
    async fn attach(&mut self) {
        self.cable.set_vbus(VSAFE_5V);
        self.cable.plug(PLUG);
        while self.sink.status().state != SinkState::WaitCaps {
            Timer::after(ms(5)).await;
        }
    }

    /// Sends the caps and waits for the Request back.
    async fn request(&mut self, caps: Message) -> Request {
        let pdos = pdos(&caps);
        assert!(matches!(
            self.source.send(caps).await,
            Some(Heard::GoodCrc { .. })
        ));
        self.next_request_for(ms(50), &pdos).await
    }

    /// Waits for the sink's next Request and parses it against the PDOs of
    /// `caps()`.
    async fn next_request(&mut self, timeout: Duration) -> Request {
        self.next_request_for(timeout, &pdos(&caps())).await
    }

    /// Waits for the sink's next message, which has to be a Request, and
    /// parses it against `pdos`.
    async fn next_request_for(&mut self, timeout: Duration, pdos: &[SourcePdo]) -> Request {
        let message = self.source.hear_message(timeout).await.expect("a Request");
        assert!(
            is(&message, MessageType::Data(DataType::Request)),
            "{message:?}"
        );
        Request::parse(message.object(0).unwrap(), pdos).unwrap()
    }

    /// The source's side of a Hard Reset: VBUS to vSafe0V and back.
    async fn cycle_vbus(&mut self) {
        Timer::after(ms(30)).await;
        self.cable.set_vbus(Millivolts(0));
        Timer::after(ms(700)).await;
        self.cable.set_vbus(VSAFE_5V);
    }

    /// Sends Accept, and PS_RDY 30 ms later, each until its GoodCRC.
    async fn accept(&mut self) {
        assert!(
            self.source
                .send(control(ControlType::Accept))
                .await
                .is_some()
        );
        Timer::after(ms(30)).await;
        assert!(
            self.source
                .send(control(ControlType::PsRdy))
                .await
                .is_some()
        );
        Timer::after(ms(5)).await;
    }

    /// The draws the engine let the load take, without the times.
    fn draws(&self) -> Vec<SinkDraw> {
        self.draws.borrow().iter().map(|(_, draw)| *draw).collect()
    }

    /// Takes the engine's queued events.
    fn events(&self) -> Vec<SinkEvent> {
        std::iter::from_fn(|| self.sink.try_next_event()).collect()
    }
}

/// Runs the sink port, the engine and the test body, until the body is done.
/// The body gets a `Bench` as `$bench`.
macro_rules! sink_test {
    ($limit:expr, $want:expr, |$bench:ident| $body:block) => {
        sink_test!($limit, $want, None, |$bench| $body)
    };
    ($limit:expr, $want:expr, $epr:expr, |$bench:ident| $body:block) => {
        sink_test!($limit, $want, $epr, NoVconn, |$bench| $body)
    };
    // `vconn`: `NoVconn`, or `cc_a` for a board that can supply VCONN.
    ($limit:expr, $want:expr, $epr:expr, $vconn:ident, |$bench:ident| $body:block) => {
        sink_test!($limit, $want, $epr, $vconn, sim::SINK_PORT_CONFIG, |$bench| $body)
    };
    // `port_config`: the sink port's config, `sim::SINK_PORT_CONFIG` above.
    (
        $limit:expr,
        $want:expr,
        $epr:expr,
        $vconn:ident,
        $port_config:expr,
        |$bench:ident| $body:block
    ) => {{
        let cable = Cable::new();
        let port_link = PortLink::<NoopRawMutex>::new();
        let sink_link = SinkLink::<NoopRawMutex>::new();
        let draws = RefCell::new(Vec::new());
        let (phy_a, cc_a, phy_b, cc_b) = cable.ends();
        let vconn = sink_test!(@vconn $vconn, cc_a);
        let (mut port, handle) =
            Port::new_sink(&port_link, phy_a, cc_a, cc_a, vconn, $port_config).unwrap();
        let mut sink = Sink::new(&sink_link, handle, Draws(&draws), config($want)).unwrap();
        let epr: Option<ok_usbc_pd::sink::epr::SinkEpr> = $epr;
        if let Some(epr) = epr {
            sink = sink.with_epr(epr).unwrap();
        }
        let mut $bench = Bench {
            cable: &cable,
            sink: &sink_link,
            source: SimSink::source(phy_b, cc_b, CcLine::Cc1, Rp::SinkTxOk),
            draws: &draws,
        };
        run($limit, async {
            match select3(port.run(), sink.run(), async $body).await {
                Either3::First(never) | Either3::Second(never) => never,
                Either3::Third(()) => {}
            }
        });
    }};
    (@vconn NoVconn, $cc:ident) => {
        NoVconn
    };
    (@vconn cc_a, $cc:ident) => {
        $cc
    };
}

/// A `Want` of 9 V at 2 A.
const NINE_VOLTS: Want = Want::Fixed {
    voltage: Millivolts(9000),
    current: Milliamps(2000),
};

/// 9.2.4.3-9.2.4.7: caps, Request, Accept, PS_RDY, Ready; Sink Standby
/// between the Accept and the PS_RDY of a higher voltage (4.2.3).
#[test]
fn contract_at_a_fixed_voltage_9_2_4() {
    sink_test!(Duration::from_secs(5), NINE_VOLTS, |bench| {
        bench.attach().await;
        assert_eq!(
            bench.draws(),
            [
                SinkDraw::Standby,
                SinkDraw::TypeC(ok_usbc_pd::port::RpCurrent::Ma3000)
            ]
        );
        let request = bench.request(caps()).await;
        assert_eq!(request.position(), 2);
        assert_eq!(
            request.power(),
            RequestedPower::Fixed {
                operating: Milliamps(2000),
                max_operating: Milliamps(2000)
            }
        );
        assert!(request.has(Request::NO_USB_SUSPEND));
        assert!(!request.has(Request::CAPABILITY_MISMATCH));
        bench.accept().await;
        let draws = bench.draws();
        assert_eq!(
            draws[2..],
            [
                SinkDraw::Standby,
                SinkDraw::Contract {
                    voltage: Millivolts(9000),
                    current: Milliamps(2000)
                }
            ]
        );
        let status = bench.sink.status();
        assert_eq!(status.state, SinkState::Ready);
        assert_eq!(
            status.contract,
            Some(SinkContract {
                kind: SinkContractKind::Fixed,
                position: 2,
                voltage: Millivolts(9000),
                current: Milliamps(2000),
                epr: false,
            })
        );
        assert_eq!(status.caps.len(), 4);
    });
}

/// 6.4.2: a voltage the source does not offer is asked at vSafe5V with
/// Capability Mismatch.
#[test]
fn capability_mismatch_falls_back_to_5v() {
    let want = Want::Fixed {
        voltage: Millivolts(12000),
        current: Milliamps(3000),
    };
    sink_test!(Duration::from_secs(5), want, |bench| {
        bench.attach().await;
        let request = bench.request(caps()).await;
        assert_eq!(request.position(), 1);
        assert!(request.has(Request::CAPABILITY_MISMATCH));
        bench.accept().await;
        // No Standby: 5 V is no positive transition.
        assert_eq!(
            bench.draws().last(),
            Some(&SinkDraw::Contract {
                voltage: Millivolts(5000),
                current: Milliamps(3000)
            })
        );
        assert!(!bench.draws()[2..].contains(&SinkDraw::Standby));
    });
}

/// 6.4.1.1: vSafe5V belongs first; a source that puts it elsewhere gets
/// the fallback at its position, and a contract (review K2).
#[test]
fn vsafe5v_not_first_gets_a_contract_6_4_1_1() {
    let want = Want::Fixed {
        voltage: Millivolts(12000),
        current: Milliamps(3000),
    };
    sink_test!(Duration::from_secs(5), want, |bench| {
        bench.attach().await;
        let caps = source_caps(&[fixed_source(9000, 3000), fixed_source(5000, 3000)]);
        let request = bench.request(caps).await;
        assert_eq!(request.position(), 2);
        assert!(request.has(Request::CAPABILITY_MISMATCH));
        bench.accept().await;
        let status = bench.sink.status();
        assert_eq!(status.state, SinkState::Ready);
        assert_eq!(status.contract.map(|c| c.voltage), Some(VSAFE_5V));
        assert!(
            !bench
                .events()
                .iter()
                .any(|event| matches!(event, SinkEvent::HardReset(_)))
        );
    });
}

/// 6.4.1.1, 9.2.4.4: caps with no vSafe5V Fixed PDO get a Hard Reset. The
/// caps reset HardResetCounter, so a source that keeps sending them is
/// counted apart: after nHardResetCount more Hard Resets the sink stays on
/// Type-C current and sends no more (review K2). Good caps still count.
#[test]
fn caps_without_vsafe5v_end_in_no_pd_6_4_1_1() {
    sink_test!(Duration::from_secs(20), NINE_VOLTS, |bench| {
        bench.attach().await;
        let bad = source_caps(&[fixed_source(9000, 3000)]);
        for _ in 0..3 {
            assert!(matches!(
                bench.source.send(bad.clone()).await,
                Some(Heard::GoodCrc { .. })
            ));
            assert!(matches!(
                bench.source.hear(ms(100)).await,
                Some(Heard::HardReset)
            ));
            bench.cycle_vbus().await;
            assert!(
                with_timeout(ms(300), async {
                    while bench.sink.status().state != SinkState::WaitCaps {
                        Timer::after(ms(5)).await;
                    }
                })
                .await
                .is_ok()
            );
            bench.source.reset_message_id();
        }
        assert!(matches!(
            bench.source.send(bad.clone()).await,
            Some(Heard::GoodCrc { .. })
        ));
        assert_eq!(bench.source.hear(ms(1000)).await, None);
        assert_eq!(bench.sink.status().state, SinkState::NoPd);
        assert!(matches!(
            bench.source.send(bad).await,
            Some(Heard::GoodCrc { .. })
        ));
        assert_eq!(bench.source.hear(ms(1000)).await, None);
        assert_eq!(bench.sink.status().state, SinkState::NoPd);
        let hard_resets = bench
            .events()
            .into_iter()
            .filter(|event| *event == SinkEvent::HardReset(SinkHardResetReason::InvalidCaps))
            .count();
        assert_eq!(hard_resets, 3);
        assert_eq!(
            bench.draws().last(),
            Some(&SinkDraw::TypeC(ok_usbc_pd::port::RpCurrent::Ma3000))
        );
        let request = bench.request(caps()).await;
        assert_eq!(request.position(), 2);
    });
}

/// 9.2.4.3, 9.2.4.8: no caps within tTypeCSinkWaitCap, Hard Reset; after
/// nHardResetCount more the source counts as one without PD.
#[test]
fn no_caps_hard_resets_then_no_pd_9_2_4_8() {
    sink_test!(Duration::from_secs(20), NINE_VOLTS, |bench| {
        bench.attach().await;
        for _ in 0..3 {
            let started = Instant::now();
            loop {
                if let Some(Heard::HardReset) = bench.source.hear(ms(1000)).await {
                    break;
                }
            }
            let waited = Instant::now() - started;
            assert!(waited >= ms(310) && waited <= ms(620), "{waited:?}");
            // The source cycles VBUS as a Hard Reset wants.
            Timer::after(ms(30)).await;
            bench.cable.set_vbus(Millivolts(0));
            Timer::after(ms(700)).await;
            bench.cable.set_vbus(VSAFE_5V);
        }
        Timer::after(ms(1500)).await;
        assert_eq!(bench.sink.status().state, SinkState::NoPd);
        let hard_resets = bench
            .events()
            .into_iter()
            .filter(|event| *event == SinkEvent::HardReset(SinkHardResetReason::NoCaps))
            .count();
        assert_eq!(hard_resets, 3);
        // A source that starts PD late still gets its Request.
        let request = bench.request(caps()).await;
        assert_eq!(request.position(), 2);
    });
}

/// 9.2.4.5: Reject without a contract, back to waiting for caps.
#[test]
fn reject_without_a_contract_waits_for_caps_9_2_4_5() {
    sink_test!(Duration::from_secs(5), NINE_VOLTS, |bench| {
        bench.attach().await;
        bench.request(caps()).await;
        assert!(
            bench
                .source
                .send(control(ControlType::Reject))
                .await
                .is_some()
        );
        Timer::after(ms(5)).await;
        assert_eq!(bench.sink.status().state, SinkState::WaitCaps);
        assert!(bench.events().contains(&SinkEvent::Rejected));
        bench.request(caps()).await;
    });
}

/// 9.2.4.7: after a Wait in a contract the Request goes again, at least
/// tSinkRequest later.
#[test]
fn wait_in_a_contract_asks_again_after_t_sink_request_9_2_4_7() {
    sink_test!(Duration::from_secs(5), NINE_VOLTS, |bench| {
        bench.attach().await;
        bench.request(caps()).await;
        bench.accept().await;
        bench.sink.want(Want::Fixed {
            voltage: Millivolts(15000),
            current: Milliamps(2000),
        });
        let request = bench.next_request(ms(50)).await;
        assert_eq!(request.position(), 3);
        assert!(
            bench
                .source
                .send(control(ControlType::Wait))
                .await
                .is_some()
        );
        let waited = Instant::now();
        let again = bench.next_request(ms(500)).await;
        assert!(Instant::now() - waited >= ms(100));
        assert_eq!(again.position(), 3);
        bench.accept().await;
        assert_eq!(
            bench.sink.status().contract.map(|c| c.voltage),
            Some(Millivolts(15000))
        );
    });
}

/// 7.31.16.1: a PPS contract is kept alive with a Request within
/// tPPSRequest.
#[test]
fn pps_request_again_within_t_pps_request_7_31_16_1() {
    let want = Want::Pps {
        voltage: Millivolts(9010),
        current: Milliamps(2020),
    };
    sink_test!(Duration::from_secs(30), want, |bench| {
        bench.attach().await;
        let request = bench.request(caps()).await;
        assert_eq!(request.position(), 4);
        assert_eq!(
            request.power(),
            RequestedPower::Pps {
                voltage: Millivolts(9000),
                current: Milliamps(2000)
            }
        );
        bench.accept().await;
        for _ in 0..2 {
            let since = Instant::now();
            let again = bench.next_request(Duration::from_secs(11)).await;
            assert!(Instant::now() - since <= Duration::from_secs(10));
            assert_eq!(again.position(), 4);
            bench.accept().await;
        }
        // Within the APDO and not up: no Standby.
        let standbys = bench
            .draws()
            .iter()
            .filter(|d| **d == SinkDraw::Standby)
            .count();
        assert_eq!(standbys, 2);
    });
}

/// 6.4.1.2 and 6.5.16: what the source asks about the sink.
#[test]
fn answers_the_sources_questions() {
    sink_test!(Duration::from_secs(5), NINE_VOLTS, |bench| {
        bench.attach().await;
        bench.request(caps()).await;
        bench.accept().await;

        bench.source.send(control(ControlType::GetSinkCap)).await;
        let answer = bench.source.hear_message(ms(50)).await.unwrap();
        assert!(is(&answer, MessageType::Data(DataType::SinkCapabilities)));
        let pdos: Vec<SinkPdo> = answer.objects().map(SinkPdo::from_bits).collect();
        assert_eq!(pdos, config(NINE_VOLTS).pdos.to_vec());

        bench
            .source
            .send(control(ControlType::GetSinkCapExtended))
            .await;
        let answer = bench.source.hear_message(ms(50)).await.unwrap();
        assert!(is(
            &answer,
            MessageType::Extended(ExtendedType::SinkCapabilitiesExtended)
        ));
        let block = ok_usbc_pd::message::blocks::SinkCapabilitiesExtended::parse(
            answer.extended_data().unwrap(),
        );
        assert_eq!(block.spr_operational_pdp, 27);
        assert_eq!(block.sink_modes & 1, 1);

        bench
            .source
            .send(Message::discover_identity(Sender::SOURCE_DFP, SpecRevision::V3).unwrap())
            .await;
        let answer = bench.source.hear_message(ms(50)).await.unwrap();
        let Some(VdmHeader::Structured(vdm)) = answer.vdm_header() else {
            panic!("{answer:?}")
        };
        assert_eq!(vdm.command_type, ok_usbc_pd::message::vdm::CommandType::Ack);
        // ID Header: PSD (Table 6.35).
        assert_eq!((answer.object(1).unwrap() >> 27) & 0b111, 0b011);

        bench
            .source
            .send(
                Message::extended(
                    ExtendedType::GetManufacturerInfo,
                    Sender::SOURCE_DFP,
                    SpecRevision::V3,
                    &[0, 0],
                )
                .unwrap(),
            )
            .await;
        let answer = bench.source.hear_message(ms(50)).await.unwrap();
        let info =
            ok_usbc_pd::message::blocks::ManufacturerInfo::parse(answer.extended_data().unwrap());
        assert_eq!(&info.string[..], b"ok-usbc-pd sink");

        bench.source.send(control(ControlType::GetStatus)).await;
        let answer = bench.source.hear_message(ms(50)).await.unwrap();
        assert!(is(&answer, MessageType::Control(ControlType::NotSupported)));
        assert_eq!(bench.sink.status().state, SinkState::Ready);
    });
}

/// 9.2.11.3, 9.2.11.1, 9.2.10.1, 9.2.16.1, 9.2.14.1: the sink asks the source
/// in Ready (`SinkLink::ask`) and keeps the answers; Get_PPS_Status is
/// Required of a PPS sink (Table 7.4).
#[test]
fn sink_asks_the_source_9_2_11_3() {
    use ok_usbc_pd::message::blocks::{
        ManufacturerInfo, PpsStatus, SourceCapabilitiesExtended, Status, Temperature,
    };
    use ok_usbc_pd::message::objects::{Revision, SourceInfo};
    sink_test!(Duration::from_secs(5), NINE_VOLTS, |bench| {
        bench.attach().await;
        bench.request(caps()).await;
        bench.accept().await;
        bench.events();
        let pps = PpsStatus {
            output_voltage: Some(Millivolts(9000)),
            output_current: Some(Milliamps(2000)),
            temperature: Temperature::Normal,
            current_limited: false,
        };
        let info = SourceInfo {
            maximum_pdp: Milliwatts(45_000),
            present_pdp: Milliwatts(45_000),
            reported_pdp: Milliwatts(45_000),
            guaranteed_pdp: Milliwatts(45_000),
            dps: false,
        };
        let manufacturer = ManufacturerInfo {
            vid: 0x1234,
            pid: 0x5678,
            string: heapless::Vec::from_slice(b"source").unwrap(),
        };
        let mut scedb = SourceCapabilitiesExtended::parse(&[]);
        scedb.vid = 0x1234;
        let source = Sender::SOURCE_DFP;
        let v3 = SpecRevision::V3;
        let rounds = [
            (
                SinkQuery::PpsStatus,
                ControlType::GetPpsStatus,
                Message::of_block(&pps, source, v3).unwrap(),
            ),
            (
                SinkQuery::Status,
                ControlType::GetStatus,
                Message::of_block(&Status::default(), source, v3).unwrap(),
            ),
            (
                SinkQuery::SourceCapabilitiesExtended,
                ControlType::GetSourceCapExtended,
                Message::of_block(&scedb, source, v3).unwrap(),
            ),
            (
                SinkQuery::SourceInfo,
                ControlType::GetSourceInfo,
                info.message(source, v3).unwrap(),
            ),
            (
                SinkQuery::Revision,
                ControlType::GetRevision,
                Revision::IMPLEMENTED.message(source, v3).unwrap(),
            ),
        ];
        for (query, question, answer) in rounds {
            bench.sink.ask(query);
            let heard = bench.source.hear_message(ms(50)).await.unwrap();
            assert!(is(&heard, MessageType::Control(question)), "{heard:?}");
            assert!(bench.source.send(answer).await.is_some());
            Timer::after(ms(5)).await;
            assert!(bench.events().contains(&SinkEvent::Answered(query)));
        }
        bench.sink.ask(SinkQuery::ManufacturerInfo);
        let heard = bench.source.hear_message(ms(50)).await.unwrap();
        assert!(is(
            &heard,
            MessageType::Extended(ExtendedType::GetManufacturerInfo)
        ));
        let answer = Message::of_block(&manufacturer, source, v3).unwrap();
        assert!(bench.source.send(answer).await.is_some());
        Timer::after(ms(5)).await;
        let answers = bench.sink.status().source;
        assert_eq!(answers.pps_status, Some(pps));
        assert_eq!(answers.status, Some(Status::default()));
        assert_eq!(answers.capabilities_extended, Some(scedb));
        assert_eq!(answers.info, Some(info));
        assert_eq!(answers.revision, Some(Revision::IMPLEMENTED));
        assert_eq!(answers.manufacturer, Some(manufacturer));
        assert_eq!(bench.sink.status().state, SinkState::Ready);
    });
}

/// 9.2.11.3: without an answer within tSenderResponse, and on Not_Supported,
/// the sink goes back to Ready and tells downstream.
#[test]
fn unanswered_questions_go_back_to_ready_9_2_11_3() {
    sink_test!(Duration::from_secs(5), NINE_VOLTS, |bench| {
        bench.attach().await;
        bench.request(caps()).await;
        bench.accept().await;
        bench.events();
        bench.sink.ask(SinkQuery::PpsStatus);
        assert!(bench.source.hear_message(ms(50)).await.is_some());
        let asked = Instant::now();
        while !bench
            .events()
            .contains(&SinkEvent::NotAnswered(SinkQuery::PpsStatus))
        {
            Timer::after(ms(1)).await;
        }
        let waited = Instant::now() - asked;
        assert!(waited >= ms(24) && waited <= ms(40), "{waited:?}");
        assert_eq!(bench.sink.status().state, SinkState::Ready);
        bench.sink.ask(SinkQuery::Status);
        assert!(bench.source.hear_message(ms(50)).await.is_some());
        assert!(
            bench
                .source
                .send(control(ControlType::NotSupported))
                .await
                .is_some()
        );
        Timer::after(ms(5)).await;
        assert!(
            bench
                .events()
                .contains(&SinkEvent::NotAnswered(SinkQuery::Status))
        );
        assert_eq!(bench.sink.status().state, SinkState::Ready);
        assert_eq!(bench.sink.status().source, SourceAnswers::NONE);
    });
}

/// 6.3.20, 6.3.18: the questions are PD 3.x messages; a PD 2.0 source is not
/// asked at all.
#[test]
fn no_questions_to_a_pd_2_0_source_6_3_20() {
    sink_test!(Duration::from_secs(5), NINE_VOLTS, |bench| {
        bench.attach().await;
        let objects: Vec<u32> = caps().objects().collect();
        let caps_2_0 = Message::data(
            DataType::SourceCapabilities,
            Sender::SOURCE_DFP,
            SpecRevision::V2,
            &objects,
        )
        .unwrap();
        bench.request(caps_2_0).await;
        bench.accept().await;
        bench.events();
        bench.sink.ask(SinkQuery::PpsStatus);
        assert!(bench.source.hear_message(ms(50)).await.is_none());
        assert!(
            bench
                .events()
                .contains(&SinkEvent::NotAnswered(SinkQuery::PpsStatus))
        );
    });
}

/// 9.2.4.12: Get_Source_Cap brings the caps again, which the sink answers with
/// a Request as any caps.
#[test]
fn get_source_cap_leads_to_a_request_9_2_4_12() {
    sink_test!(Duration::from_secs(5), NINE_VOLTS, |bench| {
        bench.attach().await;
        bench.request(caps()).await;
        bench.accept().await;
        bench.sink.ask(SinkQuery::SourceCapabilities);
        let heard = bench.source.hear_message(ms(50)).await.unwrap();
        assert!(is(&heard, MessageType::Control(ControlType::GetSourceCap)));
        let request = bench.request(caps()).await;
        assert_eq!(request.position(), 2);
        bench.accept().await;
        assert!(
            bench
                .events()
                .contains(&SinkEvent::Answered(SinkQuery::SourceCapabilities))
        );
    });
}

/// 7.14.1: after an Alert of the source the sink asks Get_Status; a Battery
/// Status Change alone is no reason.
#[test]
fn alert_of_the_source_brings_get_status_7_14_1() {
    use ok_usbc_pd::message::objects::{Alert, alert};
    sink_test!(Duration::from_secs(5), NINE_VOLTS, |bench| {
        bench.attach().await;
        bench.request(caps()).await;
        bench.accept().await;
        let alert_of = |type_of_alert, fixed_batteries| {
            Alert {
                type_of_alert,
                fixed_batteries,
                hot_swappable_batteries: 0,
                extended_alert_type: 0,
            }
            .message(Sender::SOURCE_DFP, SpecRevision::V3)
            .unwrap()
        };
        let battery = alert_of(alert::BATTERY_STATUS_CHANGE, 1);
        assert!(bench.source.send(battery).await.is_some());
        assert!(bench.source.hear_message(ms(50)).await.is_none());
        assert!(bench.source.send(alert_of(alert::OTP, 0)).await.is_some());
        let question = bench.source.hear_message(ms(50)).await.unwrap();
        assert!(is(&question, MessageType::Control(ControlType::GetStatus)));
    });
}

/// 6.5.6, 6.4.4, 6.5.8, Table 6.61: a sink with a battery
/// (`SinkLink::set_battery`) answers Get_Battery_Cap, Get_Battery_Status and
/// Get_Manufacturer_Info for it, an undeclared reference with Invalid Battery
/// Reference, counts it in its SKEDB, and sends an Alert with Battery Status
/// Change when it starts charging (6.4.5, 9.2.8.3.1).
#[test]
fn sink_with_a_battery_6_5_6() {
    use ok_usbc_pd::battery::Battery;
    use ok_usbc_pd::message::blocks::{
        BatteryCapabilities, BatteryRef, ManufacturerInfo, ManufacturerInfoTarget,
        SinkCapabilitiesExtended,
    };
    use ok_usbc_pd::message::objects::{Alert, BatteryStatus, ChargingStatus, alert};
    sink_test!(Duration::from_secs(5), NINE_VOLTS, |bench| {
        let battery = Battery {
            vid: 0x1234,
            pid: 0x0042,
            design_capacity: Some(500),
            last_full_charge_capacity: Some(480),
            present_capacity: Some(300),
            charging: ChargingStatus::Discharging,
        };
        assert!(bench.sink.set_battery(BatteryRef(0), Some(battery)));
        assert!(!bench.sink.set_battery(BatteryRef(8), Some(battery)));
        bench.attach().await;
        bench.request(caps()).await;
        bench.accept().await;
        let source = Sender::SOURCE_DFP;
        let v3 = SpecRevision::V3;
        let mut ask = async |question: Message| {
            assert!(bench.source.send(question).await.is_some());
            bench.source.hear_message(ms(50)).await.unwrap()
        };
        let get = |kind, reference: u8| Message::extended(kind, source, v3, &[reference]).unwrap();
        let caps = ask(get(ExtendedType::GetBatteryCap, 0)).await;
        let caps = BatteryCapabilities::parse(caps.extended_data().unwrap());
        assert_eq!((caps.vid, caps.pid), (0x1234, 0x0042));
        assert_eq!(
            (caps.design_capacity, caps.last_full_charge_capacity),
            (500, 480)
        );
        assert_eq!(caps.battery_type, 0);
        let invalid = ask(get(ExtendedType::GetBatteryCap, 5)).await;
        let invalid = BatteryCapabilities::parse(invalid.extended_data().unwrap());
        assert_eq!(invalid.battery_type, 1);
        let status = ask(get(ExtendedType::GetBatteryStatus, 0)).await;
        assert!(is(&status, MessageType::Data(DataType::BatteryStatus)));
        let status = BatteryStatus::from_bits(status.object(0).unwrap());
        assert!(status.present && !status.invalid_battery_reference);
        assert_eq!(status.present_capacity, Some(300));
        assert_eq!(status.charging, Some(ChargingStatus::Discharging));
        let target = ManufacturerInfoTarget {
            target: 1,
            battery: 0,
        };
        let info = ask(Message::of_block(&target, source, v3).unwrap()).await;
        let info = ManufacturerInfo::parse(info.extended_data().unwrap());
        assert_eq!((info.vid, info.pid), (0x1234, 0x0042));
        let skedb = ask(control(ControlType::GetSinkCapExtended)).await;
        let skedb = SinkCapabilitiesExtended::parse(skedb.extended_data().unwrap());
        assert_eq!(skedb.battery_info, 0x01);

        bench.sink.set_battery(
            BatteryRef(0),
            Some(Battery {
                charging: ChargingStatus::Charging,
                ..battery
            }),
        );
        let heard = bench.source.hear_message(ms(50)).await.unwrap();
        assert!(is(&heard, MessageType::Data(DataType::Alert)), "{heard:?}");
        let alert = Alert::from_bits(heard.object(0).unwrap());
        assert_eq!(alert.type_of_alert, alert::BATTERY_STATUS_CHANGE);
        assert_eq!(alert.fixed_batteries, 0b0001);
        // A new charge alone is no status change.
        bench.sink.set_battery(
            BatteryRef(0),
            Some(Battery {
                charging: ChargingStatus::Charging,
                present_capacity: Some(310),
                ..battery
            }),
        );
        assert!(bench.source.hear_message(ms(50)).await.is_none());
    });
}

/// A `Want` of 5 V at 1 A: the contract BIST runs in.
const FIVE_VOLTS: Want = Want::Fixed {
    voltage: Millivolts(5000),
    current: Milliamps(1000),
};

/// A BIST message from the source, with the BIST Data Object of `mode` (Table
/// 6.23: Carrier Mode 0101b alone, Test Data 1000b with six objects of test
/// data).
fn bist(mode: u32) -> Message {
    let objects = [mode << 28, 1, 2, 3, 4, 5, 6];
    let count = if mode == 0b1000 { 7 } else { 1 };
    Message::data(
        DataType::Bist,
        Sender::SOURCE_DFP,
        SpecRevision::V3,
        &objects[..count],
    )
    .unwrap()
}

/// 9.2.26.4.1.1, 5.4.1: at a 5 V contract the sink sends BIST Carrier Mode,
/// then goes to PE_SNK_Transition_to_default: the source cycles VBUS without
/// Hard Reset Signaling, the sink does not detach and takes the new caps. At
/// 9 V the BIST message is ignored.
#[test]
fn bist_carrier_then_transition_to_default_9_2_26_4_1_1() {
    sink_test!(Duration::from_secs(5), FIVE_VOLTS, |bench| {
        bench.attach().await;
        bench.request(caps()).await;
        bench.accept().await;
        bench.events();
        assert!(bench.source.send(bist(0b0101)).await.is_some());
        Timer::after(ms(100)).await;
        let events = bench.events();
        assert!(events.contains(&SinkEvent::State(SinkState::BistCarrier)));
        assert!(events.contains(&SinkEvent::State(SinkState::TransitionToDefault)));
        bench.source.reset_message_id();
        bench.cycle_vbus().await;
        let request = bench.request(caps()).await;
        assert_eq!(request.position(), 1);
        assert!(
            !bench
                .events()
                .contains(&SinkEvent::State(SinkState::Detached))
        );
    });
    sink_test!(Duration::from_secs(5), NINE_VOLTS, |bench| {
        bench.attach().await;
        bench.request(caps()).await;
        bench.accept().await;
        bench.events();
        assert!(bench.source.send(bist(0b0101)).await.is_some());
        Timer::after(ms(100)).await;
        assert_eq!(bench.sink.status().state, SinkState::Ready);
        assert!(
            !bench
                .events()
                .contains(&SinkEvent::State(SinkState::BistCarrier))
        );
    });
}

/// 9.2.26.4.2.1, 6.4.3.2: in BIST Test Data Mode the sink answers every
/// message with GoodCRC and nothing else, until the tester's Hard Reset.
#[test]
fn bist_test_data_until_hard_reset_9_2_26_4_2_1() {
    sink_test!(Duration::from_secs(5), FIVE_VOLTS, |bench| {
        bench.attach().await;
        bench.request(caps()).await;
        bench.accept().await;
        assert!(bench.source.send(bist(0b1000)).await.is_some());
        for _ in 0..3 {
            assert!(
                bench
                    .source
                    .send(control(ControlType::GetSinkCap))
                    .await
                    .is_some()
            );
            assert!(bench.source.hear_message(ms(100)).await.is_none());
        }
        assert_eq!(bench.sink.status().state, SinkState::BistTestData);
        bench.source.transmit(Frame::Reset(Reset::Hard));
        bench.source.reset_message_id();
        bench.cycle_vbus().await;
        bench.request(caps()).await;
    });
}

/// 9.2.7.2.2: a Not_Supported in Ready is told to downstream and gets no
/// answer.
#[test]
fn not_supported_in_ready_is_not_answered_9_2_7_2_2() {
    sink_test!(Duration::from_secs(5), NINE_VOLTS, |bench| {
        bench.attach().await;
        bench.request(caps()).await;
        bench.accept().await;
        bench.events();
        bench.source.send(control(ControlType::NotSupported)).await;
        assert!(bench.source.hear_message(ms(100)).await.is_none());
        assert_eq!(bench.sink.status().state, SinkState::Ready);
        assert!(bench.events().contains(&SinkEvent::NotSupportedReceived));
    });
}

/// 7.2: a Request the sink starts waits while Rp is SinkTxNG.
#[test]
fn new_want_waits_for_sink_tx_ok_7_2() {
    sink_test!(Duration::from_secs(5), NINE_VOLTS, |bench| {
        bench.attach().await;
        bench.request(caps()).await;
        bench.accept().await;
        bench.source.set_rp(Rp::SinkTxNg);
        bench.sink.want(Want::MostPower {
            max_voltage: Millivolts(20000),
        });
        assert_eq!(bench.source.hear(ms(30)).await, None);
        bench.source.set_rp(Rp::SinkTxOk);
        let request = bench.next_request(ms(20)).await;
        assert_eq!(request.position(), 3);
    });
}

/// 9.2.4.9: Hard Reset from the source: Sink Standby, VBUS to vSafe0V and
/// back, then the caps again.
#[test]
fn hard_reset_from_the_source_9_2_4_9() {
    sink_test!(Duration::from_secs(5), NINE_VOLTS, |bench| {
        bench.attach().await;
        bench.request(caps()).await;
        bench.accept().await;
        bench.source.transmit(Frame::Reset(Reset::Hard));
        Timer::after(ms(30)).await;
        assert_eq!(bench.sink.status().state, SinkState::TransitionToDefault);
        assert_eq!(bench.draws().last(), Some(&SinkDraw::Standby));
        assert_eq!(bench.sink.status().contract, None);
        bench.cable.set_vbus(Millivolts(0));
        Timer::after(ms(700)).await;
        assert_eq!(bench.sink.status().state, SinkState::TransitionToDefault);
        bench.cable.set_vbus(VSAFE_5V);
        assert!(
            with_timeout(ms(300), async {
                while bench.sink.status().state != SinkState::WaitCaps {
                    Timer::after(ms(5)).await;
                }
            })
            .await
            .is_ok()
        );
        bench.source.reset_message_id();
        let request = bench.request(caps()).await;
        assert_eq!(request.position(), 2);
    });
}

/// 9.2.5.2.1: a message of the source before its first caps is a Protocol
/// Error: the sink sends Soft_Reset and waits for the caps again on Accept.
#[test]
fn source_message_before_the_first_caps_is_a_protocol_error_9_2_5_2_1() {
    sink_test!(Duration::from_secs(5), NINE_VOLTS, |bench| {
        bench.attach().await;
        assert!(
            bench
                .source
                .send(control(ControlType::GetSinkCap))
                .await
                .is_some()
        );
        let soft_reset = bench.source.hear_message(ms(50)).await.expect("Soft_Reset");
        assert!(soft_reset.is(ControlType::SoftReset), "{soft_reset:?}");
        bench.source.reset_message_id();
        assert!(
            bench
                .source
                .send(control(ControlType::Accept))
                .await
                .is_some()
        );
        Timer::after(ms(5)).await;
        assert_eq!(bench.sink.status().state, SinkState::WaitCaps);
        let request = bench.request(caps()).await;
        assert_eq!(request.position(), 2);
    });
}

/// 9.2.4.9: after a Hard Reset the sink waits for VBUS to come back, not for
/// the caps: a source that keeps VBUS off is a detach, no Hard Reset of the
/// sink's own (found by the random tests, 2026-10-12).
#[test]
fn hard_reset_without_vbus_back_is_a_detach() {
    sink_test!(Duration::from_secs(10), NINE_VOLTS, |bench| {
        bench.attach().await;
        bench.request(caps()).await;
        bench.accept().await;
        bench.source.transmit(Frame::Reset(Reset::Hard));
        Timer::after(ms(30)).await;
        bench.cable.set_vbus(Millivolts(0));
        assert!(
            with_timeout(Duration::from_secs(4), async {
                while bench.sink.status().state != SinkState::Idle {
                    Timer::after(ms(10)).await;
                }
            })
            .await
            .is_ok()
        );
        assert!(
            !bench
                .events()
                .iter()
                .any(|event| matches!(event, SinkEvent::HardReset(_))),
        );
        assert_eq!(bench.source.hear(ms(100)).await, None);
    });
}

/// 9.2.4.9, Table 4.6: VBUS that stays between vSafe0V and vSafe5V after a
/// Hard Reset ends the wait once the whole cycle (685 ms down, 1275 ms up)
/// is over: the sink starts over and waits for the caps.
#[test]
fn hard_reset_with_vbus_stuck_between_levels_ends_9_2_4_9() {
    sink_test!(Duration::from_secs(6), NINE_VOLTS, |bench| {
        bench.attach().await;
        bench.request(caps()).await;
        bench.accept().await;
        bench.source.transmit(Frame::Reset(Reset::Hard));
        let reset_at = Instant::now();
        Timer::after(ms(30)).await;
        bench.cable.set_vbus(Millivolts(3000));
        while bench.sink.status().state == SinkState::TransitionToDefault {
            assert!(reset_at.elapsed() < ms(2500), "still waiting");
            Timer::after(ms(10)).await;
        }
        assert!(reset_at.elapsed() >= ms(1900), "{:?}", reset_at.elapsed());
    });
}

/// 9.2.4.9: after a Hard Reset the source may send its caps the moment VBUS
/// is back at vSafe5V, before the engine has seen VBUS return; they are
/// taken, not thrown away with the old contract's messages.
#[test]
fn caps_right_at_vsafe5v_after_a_hard_reset_are_taken() {
    sink_test!(Duration::from_secs(5), NINE_VOLTS, |bench| {
        bench.attach().await;
        bench.request(caps()).await;
        bench.accept().await;
        bench.source.transmit(Frame::Reset(Reset::Hard));
        Timer::after(ms(30)).await;
        bench.cable.set_vbus(Millivolts(0));
        Timer::after(ms(700)).await;
        bench.cable.set_vbus(VSAFE_5V);
        bench.source.reset_message_id();
        assert!(matches!(
            bench.source.send(caps()).await,
            Some(Heard::GoodCrc { .. })
        ));
        let request = bench.next_request(ms(200)).await;
        assert_eq!(request.position(), 2);
        assert!(
            !bench
                .events()
                .iter()
                .any(|event| matches!(event, SinkEvent::HardReset(_)))
        );
    });
}

/// 9.2.5.2.2: PE_SNK_Soft_Reset is entered from any State, so a Soft_Reset
/// is answered in the supply transition too.
#[test]
fn soft_reset_during_the_transition_is_accepted_9_2_5_2_2() {
    sink_test!(Duration::from_secs(5), NINE_VOLTS, |bench| {
        bench.attach().await;
        bench.request(caps()).await;
        assert!(
            bench
                .source
                .send(control(ControlType::Accept))
                .await
                .is_some()
        );
        Timer::after(ms(30)).await;
        bench.source.reset_message_id();
        assert!(
            bench
                .source
                .send(control(ControlType::SoftReset))
                .await
                .is_some()
        );
        let answer = bench.source.hear_message(ms(50)).await.expect("an Accept");
        assert!(
            is(&answer, MessageType::Control(ControlType::Accept)),
            "{answer:?}"
        );
        assert_eq!(answer.header().message_id(), 0);
        Timer::after(ms(5)).await;
        assert_eq!(bench.sink.status().state, SinkState::WaitCaps);
        assert!(
            !bench
                .events()
                .iter()
                .any(|event| matches!(event, SinkEvent::HardReset(_)))
        );
    });
}

/// 7.1.1 and 9.2.5.2 (Figure 9.20): a Soft Reset has no effect on the
/// power supply, PE_SNK_Soft_Reset runs at "Power = Explicit Contract". The
/// contract stays in the status through the Soft Reset, the load is not
/// touched, and the Reject of the Request that follows the new caps leads
/// to Ready, not to Wait_for_Capabilities (9.2.4.5).
#[test]
fn soft_reset_keeps_the_explicit_contract_7_1_1() {
    sink_test!(Duration::from_secs(5), NINE_VOLTS, |bench| {
        bench.attach().await;
        bench.request(caps()).await;
        bench.accept().await;
        let contract = bench.sink.status().contract.expect("a contract");
        assert_eq!(contract.voltage, Millivolts(9000));
        let draws = bench.draws().len();
        // A Soft_Reset always has MessageID 0 (7.32.3).
        bench.source.reset_message_id();
        assert!(
            bench
                .source
                .send(control(ControlType::SoftReset))
                .await
                .is_some()
        );
        let answer = bench.source.hear_message(ms(50)).await.expect("an Accept");
        assert!(
            is(&answer, MessageType::Control(ControlType::Accept)),
            "{answer:?}"
        );
        Timer::after(ms(5)).await;
        assert_eq!(bench.sink.status().state, SinkState::WaitCaps);
        assert_eq!(bench.sink.status().contract, Some(contract));
        bench.request(caps()).await;
        assert!(
            bench
                .source
                .send(control(ControlType::Reject))
                .await
                .is_some()
        );
        Timer::after(ms(5)).await;
        assert_eq!(bench.sink.status().state, SinkState::Ready);
        assert_eq!(bench.sink.status().contract, Some(contract));
        assert_eq!(bench.draws().len(), draws, "{:?}", bench.draws());
        assert!(bench.events().contains(&SinkEvent::Rejected));
        assert!(
            !bench
                .events()
                .iter()
                .any(|event| matches!(event, SinkEvent::HardReset(_)))
        );
    });
}

/// 6.1.3: Revision 1.0 is deprecated; a source that claims it is answered
/// in 2.0.
#[test]
fn revision_1_0_is_answered_in_2_0_6_1_3() {
    sink_test!(Duration::from_secs(5), NINE_VOLTS, |bench| {
        bench.attach().await;
        let objects: Vec<u32> = caps().objects().collect();
        let old = Message::data(
            DataType::SourceCapabilities,
            Sender::SOURCE_DFP,
            SpecRevision::V1,
            &objects,
        )
        .unwrap();
        assert!(matches!(
            bench.source.send(old).await,
            Some(Heard::GoodCrc { .. })
        ));
        let request = bench.source.hear_message(ms(50)).await.expect("a Request");
        assert!(is(&request, MessageType::Data(DataType::Request)));
        assert_eq!(request.header().spec_revision(), SpecRevision::V2);
        assert_eq!(bench.sink.status().revision, Some(SpecRevision::V2));
    });
}

// EPR (7.30, 9.2.26.3.2) against the scripted source.

use ok_usbc_pd::message::blocks::{ExtendedControl, ExtendedControlType, epr_capabilities};
use ok_usbc_pd::message::objects::{EprEnterFailure, EprMode, EprModeAction};
use ok_usbc_pd::message::pdo::EprAvs;

/// A `Want` of the most power up to 48 V.
const MOST_POWER: Want = Want::MostPower {
    max_voltage: Millivolts(48000),
};

/// The EPR part of the sink: Fixed 28 V and 48 V at 5 A; PDP minimum 15,
/// operational 140, maximum 240.
fn sink_epr() -> ok_usbc_pd::sink::epr::SinkEpr {
    ok_usbc_pd::sink::epr::SinkEpr {
        pdos: heapless::Vec::from_slice(&[fixed_sink(28000, 5000), fixed_sink(48000, 5000)])
            .unwrap(),
        pdp: SinkPdp {
            minimum: 15,
            operational: 140,
            maximum: 240,
        },
    }
}

/// The SPR objects of an EPR source's caps: 5, 9, 15, 20 V; EPR Capable in the
/// vSafe5V PDO (Table 6.8).
fn spr_objects() -> Vec<u32> {
    let mut first = SourcePdo::from_bits(fixed_source(5000, 3000));
    if let SourcePdo::Fixed(fixed) = &mut first {
        fixed.epr_capable = true;
    }
    vec![
        first.bits(),
        fixed_source(9000, 3000),
        fixed_source(15000, 3000),
        fixed_source(20000, 5000),
    ]
}

/// The EPR objects of an EPR source's caps: 28 and 48 V at 5 A, EPR AVS
/// 15-48 V at 240 W.
fn epr_objects() -> Vec<u32> {
    let avs = SourcePdo::EprAvs(EprAvs {
        min_voltage: Millivolts(15000),
        max_voltage: Millivolts(48000),
        pdp: Milliwatts(240_000),
        peak_current: 0,
    });
    vec![
        fixed_source(28000, 5000),
        fixed_source(48000, 5000),
        avs.bits(),
    ]
}

/// An EPR_Mode message from the scripted source with the action and data of
/// `mode`.
fn source_mode(mode: EprMode) -> Message {
    mode.message(Sender::SOURCE_DFP, SpecRevision::V3).unwrap()
}

impl Bench<'_> {
    /// Sends Accept and PS_RDY, listening again at once: the sink starts its
    /// EPR entry right after the PS_RDY.
    async fn accept_now(&mut self) {
        assert!(
            self.source
                .send(control(ControlType::Accept))
                .await
                .is_some()
        );
        Timer::after(ms(30)).await;
        assert!(
            self.source
                .send(control(ControlType::PsRdy))
                .await
                .is_some()
        );
    }

    /// Sends EPR_Source_Capabilities chunk by chunk, each next one on the
    /// sink's chunk request (6.5.1).
    async fn send_epr_caps(&mut self, spr: &[u32], epr: &[u32]) {
        let data = epr_capabilities(spr, epr);
        let kind = ExtendedType::EprSourceCapabilities;
        for number in 0..Message::chunk_count(data.len()) as u8 {
            if number > 0 {
                let request = self
                    .source
                    .hear_message(ms(20))
                    .await
                    .expect("chunk request");
                assert_eq!(request.requested_chunk(), Some(number), "{request:?}");
            }
            // Unchecked: some scripts send EPR caps that break 6.5.18.
            let chunk = Message::extended_chunk_unchecked(
                kind,
                Sender::SOURCE_DFP,
                SpecRevision::V3,
                &data,
                number,
            )
            .unwrap();
            assert!(self.source.send(chunk).await.is_some());
        }
    }

    /// Goes through the entry: the SPR contract at 20 V, EPR_Mode Enter,
    /// Acknowledged, Succeeded, the EPR caps. Returns the sink's
    /// EPR_Request.
    async fn enter_epr(&mut self) -> Message {
        self.attach().await;
        let caps = source_caps(&spr_objects());
        let request = self.request(caps).await;
        // 6.4.2.1.10: an EPR sink sets EPR Capable in its RDO.
        assert!(request.has(Request::EPR_CAPABLE));
        self.accept_now().await;
        let enter = match self.source.hear_message(ms(100)).await {
            Some(enter) => enter,
            None => panic!("EPR_Mode: {:?} {:?}", self.sink.status(), self.events()),
        };
        let mode = enter.epr_mode().unwrap_or_else(|| {
            panic!(
                "EPR_Mode: {enter:?} {:?} {:?}",
                self.events(),
                self.source.sent
            )
        });
        // 7.30.1 step 1: Enter with the EPR Sink Operational PDP.
        assert_eq!((mode.action, mode.data), (EprModeAction::Enter, 140));
        self.source
            .send(source_mode(EprMode::action(
                EprModeAction::EnterAcknowledged,
            )))
            .await
            .unwrap();
        Timer::after(ms(20)).await;
        self.source
            .send(source_mode(EprMode::action(EprModeAction::EnterSucceeded)))
            .await
            .unwrap();
        Timer::after(ms(10)).await;
        assert!(self.sink.status().epr);
        self.send_epr_caps(&spr_objects(), &epr_objects()).await;
        self.source.hear_message(ms(50)).await.expect("EPR_Request")
    }
}

/// 7.30.1 and 7.30.3: entry, then an EPR_Request for 48 V with the PDO
/// copy of position 9 as advertised; PS_RDY within the EPR tPSTransition.
#[test]
fn sink_enters_epr_and_requests_48v_7_30_3() {
    sink_test!(
        Duration::from_secs(5),
        MOST_POWER,
        Some(sink_epr()),
        |bench| {
            let request = bench.enter_epr().await;
            let (rdo, copy) = request.epr_request().expect("EPR_Request");
            assert_eq!(rdo.position(), 9);
            assert_eq!(copy.bits(), epr_objects()[1]);
            assert!(rdo.has(Request::EPR_CAPABLE));
            assert!(
                bench
                    .source
                    .send(control(ControlType::Accept))
                    .await
                    .is_some()
            );
            // tPSTransition EPR (830-1020 ms): 800 ms is still in time.
            Timer::after(ms(800)).await;
            assert!(
                bench
                    .source
                    .send(control(ControlType::PsRdy))
                    .await
                    .is_some()
            );
            Timer::after(ms(5)).await;
            let status = bench.sink.status();
            assert_eq!(status.state, SinkState::Ready);
            let contract = status.contract.unwrap();
            assert_eq!(
                (contract.voltage, contract.current),
                (Millivolts(48000), Milliamps(5000))
            );
            assert!(contract.epr);
            assert!(bench.events().contains(&SinkEvent::EprEntered));
        }
    );
}

/// 6.5.17.2, 6.5.19: the sink answers EPR_Get_Sink_Cap with its
/// EPR_Sink_Capabilities, chunk by chunk as the source asks (6.5.1): the SPR
/// PDOs, then the EPR ones from object position 8.
#[test]
fn answers_epr_get_sink_cap_6_5_17_2() {
    use ok_usbc_pd::message::extended::Chunks;
    sink_test!(
        Duration::from_secs(5),
        NINE_VOLTS,
        Some(sink_epr()),
        |bench| {
            bench.attach().await;
            bench.request(caps()).await;
            bench.accept().await;
            let get = ExtendedControl::new(ExtendedControlType::EprGetSinkCap);
            let get = get.message(Sender::SOURCE_DFP, SpecRevision::V3).unwrap();
            assert!(bench.source.send(get).await.is_some());
            let first = bench.source.hear_message(ms(50)).await.unwrap();
            assert!(is(
                &first,
                MessageType::Extended(ExtendedType::EprSinkCapabilities)
            ));
            let mut chunks = Chunks::start(&first).unwrap();
            while let Some(number) = chunks.wanted() {
                let request = Message::chunk_request(
                    ExtendedType::EprSinkCapabilities,
                    number,
                    Sender::SOURCE_DFP,
                    SpecRevision::V3,
                )
                .unwrap();
                assert!(bench.source.send(request).await.is_some());
                let chunk = bench.source.hear_message(ms(50)).await.unwrap();
                chunks.add(&chunk).unwrap();
            }
            let objects: Vec<u32> = chunks
                .data()
                .chunks(4)
                .map(|bytes| u32::from_le_bytes(bytes.try_into().unwrap()))
                .collect();
            let spr: Vec<u32> = config(NINE_VOLTS)
                .pdos
                .iter()
                .map(|pdo| pdo.bits())
                .collect();
            assert_eq!(objects[..spr.len()], spr[..]);
            let epr: Vec<u32> = sink_epr().pdos.iter().map(|pdo| pdo.bits()).collect();
            assert_eq!(objects[7..], epr[..]);
            assert_eq!(bench.sink.status().state, SinkState::Ready);
        }
    );
}

/// 6.5.1: chunk 1 of a data block the sink never got chunk 0 of is answered
/// with Not_Supported after tChunkingNotSupported (40-50 ms, Table 7.9).
#[test]
fn stray_chunk_gets_not_supported_after_t_chunking_not_supported_6_5_1() {
    sink_test!(Duration::from_secs(5), NINE_VOLTS, |bench| {
        bench.attach().await;
        bench.request(caps()).await;
        bench.accept().await;
        // A Vendor_Defined_Extended of 30 bytes (Table 6.64): SVID 1234h,
        // command 0, then the vendor's data.
        let head = ok_usbc_pd::message::blocks::VendorDefinedExtended {
            svid: 0x1234,
            command: 0,
        };
        let mut data = [0u8; 30];
        data[..4].copy_from_slice(&head.bytes());
        let chunk_1 = Message::extended_chunk(
            ExtendedType::VendorDefinedExtended,
            Sender::SOURCE_DFP,
            SpecRevision::V3,
            &data,
            1,
        )
        .unwrap();
        assert!(bench.source.send(chunk_1).await.is_some());
        let sent = Instant::now();
        let answer = bench.source.hear_message(ms(100)).await.unwrap();
        assert!(is(&answer, MessageType::Control(ControlType::NotSupported)));
        let waited = Instant::now() - sent;
        assert!(waited >= ms(40) && waited <= ms(52), "{waited:?}");
    });
}

/// 7.1.3.2, Table 4.6: a board that cannot read VBUS waits the whole Hard
/// Reset cycle out, with the EPR tSrcRecover after one in EPR Mode, also
/// when the source sends a second Hard Reset during that wait: 685 ms down
/// and 1.7 s up (2385 ms), not the SPR 1960 ms.
#[test]
fn second_hard_reset_after_epr_waits_the_epr_cycle_7_1_3_2() {
    let blind = ok_usbc_pd::port::SinkPortConfig {
        vbus: None,
        ..sim::SINK_PORT_CONFIG
    };
    sink_test!(
        Duration::from_secs(10),
        MOST_POWER,
        Some(sink_epr()),
        NoVconn,
        blind,
        |bench| {
            bench.enter_epr().await;
            bench.source.transmit(Frame::Reset(Reset::Hard));
            Timer::after(ms(100)).await;
            assert_eq!(bench.sink.status().state, SinkState::TransitionToDefault);
            bench.source.transmit(Frame::Reset(Reset::Hard));
            let second = Instant::now();
            Timer::after(ms(2200)).await;
            assert_eq!(
                bench.sink.status().state,
                SinkState::TransitionToDefault,
                "the wait ended before the EPR cycle"
            );
            while bench.sink.status().state == SinkState::TransitionToDefault {
                Timer::after(ms(10)).await;
            }
            assert!(second.elapsed() <= ms(2500), "{:?}", second.elapsed());
        }
    );
}

/// 7.31.18.2: in EPR Mode and Ready the sink sends EPR_Keep_Alive after
/// tSinkEPRKeepAlive (250-500 ms) without a message; no Ack within
/// SenderResponseTimer is a Hard Reset (9.2.4.11).
#[test]
fn sink_epr_keep_alive_7_31_18_2() {
    sink_test!(
        Duration::from_secs(8),
        MOST_POWER,
        Some(sink_epr()),
        |bench| {
            bench.enter_epr().await;
            bench.accept().await;
            let mut last = Instant::now();
            for _ in 0..5 {
                let keep_alive = bench
                    .source
                    .hear_message(ms(600))
                    .await
                    .expect("EPR_Keep_Alive");
                assert!(
                    keep_alive.is_extended_control(ExtendedControlType::EprKeepAlive),
                    "{keep_alive:?}"
                );
                let gap = last.elapsed();
                assert!(gap >= ms(250) && gap <= ms(500 + 5), "{gap:?}");
                let ack = ExtendedControl::new(ExtendedControlType::EprKeepAliveAck);
                bench
                    .source
                    .send(ack.message(Sender::SOURCE_DFP, SpecRevision::V3).unwrap())
                    .await
                    .unwrap();
                last = Instant::now();
            }
            // No Ack this time.
            bench
                .source
                .hear_message(ms(600))
                .await
                .expect("EPR_Keep_Alive");
            loop {
                match bench.source.hear(ms(100)).await {
                    Some(Heard::HardReset) => break,
                    Some(_) => {}
                    None => panic!("no Hard Reset"),
                }
            }
            assert!(
                bench
                    .events()
                    .contains(&SinkEvent::HardReset(SinkHardResetReason::NoKeepAliveAck))
            );
        }
    );
}

/// 7.30.5: Source_Capabilities the sink did not ask for in EPR Mode is a
/// Hard Reset.
#[test]
fn spr_caps_in_epr_mode_are_a_hard_reset_7_30_5() {
    sink_test!(
        Duration::from_secs(5),
        MOST_POWER,
        Some(sink_epr()),
        |bench| {
            bench.enter_epr().await;
            bench.accept().await;
            bench
                .source
                .send(source_caps(&spr_objects()))
                .await
                .unwrap();
            loop {
                match bench.source.hear(ms(100)).await {
                    Some(Heard::HardReset) => break,
                    Some(_) => {}
                    None => panic!("no Hard Reset"),
                }
            }
            assert!(
                bench
                    .events()
                    .contains(&SinkEvent::HardReset(SinkHardResetReason::SprCapsInEprMode))
            );
        }
    );
}

/// 7.30.7.3: EPR caps with an EPR PDO in positions 1 to 7 are a Hard Reset.
#[test]
fn epr_pdo_in_an_spr_position_is_a_hard_reset_7_30_7_3() {
    sink_test!(
        Duration::from_secs(5),
        MOST_POWER,
        Some(sink_epr()),
        |bench| {
            bench.enter_epr().await;
            bench.accept().await;
            let mut spr = spr_objects();
            spr.push(fixed_source(28000, 5000));
            bench.send_epr_caps(&spr, &epr_objects()).await;
            loop {
                match bench.source.hear(ms(100)).await {
                    Some(Heard::HardReset) => break,
                    Some(_) => {}
                    None => panic!("no Hard Reset"),
                }
            }
            assert!(bench.events().contains(&SinkEvent::HardReset(
                SinkHardResetReason::EprPdoInSprPosition
            )));
        }
    );
}

/// 9.2.26.3.2, 9.2.5.2: Enter Failed is a Soft Reset, and the sink stays in
/// SPR without a second try.
#[test]
fn enter_failed_is_a_soft_reset_and_no_retry_9_2_26_3_2() {
    sink_test!(
        Duration::from_secs(5),
        MOST_POWER,
        Some(sink_epr()),
        |bench| {
            bench.attach().await;
            bench.request(source_caps(&spr_objects())).await;
            bench.accept_now().await;
            bench.source.hear_message(ms(100)).await.expect("EPR_Mode");
            bench
                .source
                .send(source_mode(EprMode::enter_failed(
                    EprEnterFailure::CableNotEprCapable,
                )))
                .await
                .unwrap();
            let soft_reset = bench.source.hear_message(ms(50)).await.expect("Soft_Reset");
            assert!(is(
                &soft_reset,
                MessageType::Control(ControlType::SoftReset)
            ));
            bench.source.reset_message_id();
            bench
                .source
                .send(control(ControlType::Accept))
                .await
                .unwrap();
            bench.request(source_caps(&spr_objects())).await;
            bench.accept().await;
            // No EPR_Mode again.
            assert_eq!(bench.source.hear_message(ms(1000)).await, None);
            assert!(!bench.sink.status().epr);
            assert!(bench.events().contains(&SinkEvent::EprEntryFailed(Some(
                EprEnterFailure::CableNotEprCapable
            ))));
        }
    );
}

/// 7.31.18.1: Enter Acknowledged but no Enter Succeeded within tEnterEPR
/// (450-550 ms) of the GoodCRC is a Soft Reset.
#[test]
fn sink_epr_enter_timer_7_31_18_1() {
    sink_test!(
        Duration::from_secs(5),
        MOST_POWER,
        Some(sink_epr()),
        |bench| {
            bench.attach().await;
            bench.request(source_caps(&spr_objects())).await;
            bench.accept_now().await;
            bench.source.hear_message(ms(100)).await.expect("EPR_Mode");
            let entered = Instant::now();
            bench
                .source
                .send(source_mode(EprMode::action(
                    EprModeAction::EnterAcknowledged,
                )))
                .await
                .unwrap();
            let soft_reset = bench
                .source
                .hear_message(ms(700))
                .await
                .expect("Soft_Reset");
            assert!(is(
                &soft_reset,
                MessageType::Control(ControlType::SoftReset)
            ));
            let after = entered.elapsed();
            assert!(after >= ms(450) && after <= ms(550), "{after:?}");
        }
    );
}

/// 7.30.7.1: the source's EPR Mode Exit in an SPR contract takes the sink
/// back to SPR; the Source_Capabilities that follow are answered.
#[test]
fn source_exit_in_an_spr_contract_7_30_7_1() {
    sink_test!(
        Duration::from_secs(5),
        Want::MostPower {
            max_voltage: Millivolts(20000)
        },
        Some(sink_epr()),
        |bench| {
            let request = bench.enter_epr().await;
            let (rdo, _) = request.epr_request().unwrap();
            assert_eq!(rdo.position(), 4);
            bench.accept().await;
            bench
                .source
                .send(source_mode(EprMode::action(EprModeAction::Exit)))
                .await
                .unwrap();
            Timer::after(ms(20)).await;
            assert!(!bench.sink.status().epr);
            let request = bench.request(source_caps(&spr_objects())).await;
            assert_eq!(request.position(), 4);
            assert!(bench.events().contains(&SinkEvent::EprExited));
        }
    );
}

/// 7.30.7.1, 9.2.26.3.4: downstream no longer allows EPR Mode. In a 48 V
/// EPR contract the sink first asks for an SPR PDO with an EPR_Request,
/// then sends EPR Mode Exit, takes the Source_Capabilities that follow and
/// does not enter EPR Mode again.
#[test]
fn sink_exits_epr_on_request_7_30_7_1() {
    sink_test!(
        Duration::from_secs(6),
        MOST_POWER,
        Some(sink_epr()),
        |bench| {
            let request = bench.enter_epr().await;
            assert_eq!(request.epr_request().unwrap().0.position(), 9);
            bench.accept().await;
            bench.sink.allow_epr(false);
            let to_spr = bench
                .source
                .hear_message(ms(50))
                .await
                .expect("EPR_Request");
            let (rdo, copy) = to_spr.epr_request().expect("an EPR_Request");
            assert_eq!(rdo.position(), 4);
            assert_eq!(copy.bits(), spr_objects()[3]);
            bench.accept_now().await;
            let exit = bench.source.hear_message(ms(50)).await.expect("EPR_Mode");
            assert_eq!(
                exit.epr_mode().map(|mode| mode.action),
                Some(EprModeAction::Exit)
            );
            Timer::after(ms(5)).await;
            assert!(!bench.sink.status().epr);
            let request = bench.request(source_caps(&spr_objects())).await;
            assert_eq!(request.position(), 4);
            bench.accept_now().await;
            assert_eq!(bench.source.hear_message(ms(1000)).await, None);
            assert!(bench.events().contains(&SinkEvent::EprExited));
            // Allowed again: the entry comes back.
            bench.sink.allow_epr(true);
            let enter = bench.source.hear_message(ms(100)).await.expect("EPR_Mode");
            assert_eq!(
                enter.epr_mode().map(|mode| mode.action),
                Some(EprModeAction::Enter)
            );
        }
    );
}

/// 9.2.26.3.4 step 4 of 7.30.7.1: no Source_Capabilities within
/// tTypeCSinkWaitCap of the Exit is a Hard Reset.
#[test]
fn no_caps_after_the_exit_is_a_hard_reset_7_30_7_1() {
    sink_test!(
        Duration::from_secs(6),
        Want::MostPower {
            max_voltage: Millivolts(20000)
        },
        Some(sink_epr()),
        |bench| {
            bench.enter_epr().await;
            bench.accept().await;
            bench.sink.allow_epr(false);
            let exit = bench.source.hear_message(ms(50)).await.expect("EPR_Mode");
            assert_eq!(
                exit.epr_mode().map(|mode| mode.action),
                Some(EprModeAction::Exit)
            );
            let sent = Instant::now();
            loop {
                match bench.source.hear(ms(800)).await {
                    Some(Heard::HardReset) => break,
                    Some(_) => {}
                    None => panic!("no Hard Reset"),
                }
            }
            let after = sent.elapsed();
            assert!(after >= ms(310) && after <= ms(620), "{after:?}");
        }
    );
}

/// Table 6.28: after Enter Failed with "Source unable" (0x04) the sink may
/// retry; it does after 10 s, at most 3 times an attach.
#[test]
fn retry_after_source_unable_table_6_28() {
    sink_test!(
        Duration::from_secs(60),
        MOST_POWER,
        Some(sink_epr()),
        |bench| {
            bench.attach().await;
            bench.request(source_caps(&spr_objects())).await;
            bench.accept_now().await;
            let mut entries = Vec::new();
            for _ in 0..4 {
                bench
                    .source
                    .hear_message(ms(11_000))
                    .await
                    .expect("EPR_Mode Enter");
                entries.push(Instant::now());
                bench
                    .source
                    .send(source_mode(EprMode::enter_failed(
                        EprEnterFailure::SourceUnable,
                    )))
                    .await
                    .unwrap();
                let soft_reset = bench.source.hear_message(ms(50)).await.expect("Soft_Reset");
                assert!(is(
                    &soft_reset,
                    MessageType::Control(ControlType::SoftReset)
                ));
                bench.source.reset_message_id();
                bench
                    .source
                    .send(control(ControlType::Accept))
                    .await
                    .unwrap();
                bench.request(source_caps(&spr_objects())).await;
                bench.accept_now().await;
            }
            for pair in entries.windows(2) {
                let gap = pair[1] - pair[0];
                assert!(gap >= ms(10_000) && gap <= ms(10_200), "{gap:?}");
            }
            // The fourth failure was the last: no more tries.
            assert_eq!(bench.source.hear_message(ms(15_000)).await, None);
        }
    );
}

// VCONN Swap in the sink (7.13, 9.2.21), and with `sink-cable` the cable
// plugs as its VCONN source.

/// Hears (and acknowledges) whatever comes for `time`.
async fn listen_for(source: &mut SimSink<'_>, time: Duration) {
    let until = Instant::now() + time;
    while let Some(left) = until.checked_duration_since(Instant::now()) {
        if source.hear(left).await.is_none() {
            break;
        }
    }
}

/// Whether the sink drives VCONN on its end of the cable.
fn sink_vconn(bench: &Bench<'_>) -> bool {
    bench.cable.vconn(sim::End::A).contains(&true)
}

/// A control message of `kind` from a cable plug.
fn plug_message(kind: ControlType) -> Message {
    Message::control(kind, Sender::CablePlug, SpecRevision::V3).unwrap()
}

impl Bench<'_> {
    /// Attaches and goes through a contract at 9 V: caps, Request, Accept,
    /// PS_RDY.
    async fn contract_9v(&mut self) {
        self.attach().await;
        self.request(caps()).await;
        self.accept().await;
    }

    /// Waits for the next message of the sink on `sop`, skipping the rest.
    /// Panics if none comes within `timeout`.
    async fn next_on(&mut self, sop: ok_usbc_pd::codec::frame::Sop, timeout: Duration) -> Message {
        let deadline = Instant::now() + timeout;
        loop {
            let left = deadline
                .checked_duration_since(Instant::now())
                .unwrap_or_else(|| panic!("nothing on {sop:?}"));
            if let Some(Heard::Message {
                sop: from, message, ..
            }) = self.source.hear(left).await
                && from == sop
            {
                return message;
            }
        }
    }

    /// Asks the sink for a VCONN_Swap, accepts it and waits for its PS_RDY.
    async fn sink_takes_vconn(&mut self) {
        self.sink.request_vconn(true);
        let swap = self.source.hear_message(ms(50)).await.expect("VCONN_Swap");
        assert!(swap.is(ControlType::VconnSwap), "{swap:?}");
        let accepted = Instant::now();
        self.source
            .send(control(ControlType::Accept))
            .await
            .unwrap();
        let ready = self.source.hear_message(ms(50)).await.expect("PS_RDY");
        assert!(ready.is(ControlType::PsRdy), "{ready:?}");
        // tVconnSourceOn: VCONN on and PS_RDY within 50 ms of the Accept.
        assert!(accepted.elapsed() <= ms(50));
        assert!(sink_vconn(self));
    }
}

/// 9.2.21.1, 9.2.21.7, 9.2.21.8: on downstream's request the sink sends
/// VCONN_Swap; on Accept it turns VCONN on and sends PS_RDY. With
/// `sink-cable` it then resets the plug on SOP' (8.6.1.2.1) and asks
/// Discover Identity (8.7.1.2).
#[test]
fn sink_takes_vconn_and_reads_the_cable_9_2_21_1() {
    use ok_usbc_pd::codec::frame::{Frame, Sop};
    sink_test!(Duration::from_secs(5), NINE_VOLTS, None, cc_a, |bench| {
        bench.contract_9v().await;
        bench.sink_takes_vconn().await;
        Timer::after(ms(5)).await;
        assert!(bench.sink.status().vconn_source);
        assert!(
            bench
                .events()
                .contains(&SinkEvent::VconnSwapped { vconn_source: true })
        );
        let soft_reset = bench.next_on(Sop::SopPrime, ms(200)).await;
        assert!(soft_reset.is(ControlType::SoftReset), "{soft_reset:?}");
        bench.source.transmit(Frame::Packet(
            plug_message(ControlType::Accept)
                .to_packet(Sop::SopPrime)
                .unwrap(),
        ));
        let discover = bench.next_on(Sop::SopPrime, ms(100)).await;
        assert!(discover.is(DataType::VendorDefined), "{discover:?}");
        let vdm = 0xFF00_0000 | 1 << 15 | 0b01 << 13 | 0b01 << 6 | 1;
        // A passive 5 A, 50 V, EPR cable (Table 6.42).
        let cable_vdo = 0b11 << 9 | 0b10 << 5 | 1 << 17;
        let mut ack = Message::data(
            DataType::VendorDefined,
            Sender::CablePlug,
            SpecRevision::V3,
            &[vdm, 0b011 << 27, 0, 0, cable_vdo],
        )
        .unwrap();
        ack.set_message_id(1);
        bench
            .source
            .transmit(Frame::Packet(ack.to_packet(Sop::SopPrime).unwrap()));
        Timer::after(ms(10)).await;
        let cable = bench.sink.status().cable_plug.expect("the cable");
        assert!(cable.epr() && !cable.active);
    });
}

/// 7.31.11.4: after a plug's BUSY to Discover Identity the sink waits
/// tVDMBusy (50 ms) before it asks again.
#[test]
fn sink_waits_t_vdm_busy_after_a_busy_plug_7_31_11_4() {
    use ok_usbc_pd::codec::frame::{Frame, Sop};
    sink_test!(Duration::from_secs(5), NINE_VOLTS, None, cc_a, |bench| {
        bench.contract_9v().await;
        bench.sink_takes_vconn().await;
        let soft_reset = bench.next_on(Sop::SopPrime, ms(200)).await;
        assert!(soft_reset.is(ControlType::SoftReset), "{soft_reset:?}");
        bench.source.transmit(Frame::Packet(
            plug_message(ControlType::Accept)
                .to_packet(Sop::SopPrime)
                .unwrap(),
        ));
        let first = bench.next_on(Sop::SopPrime, ms(100)).await;
        assert!(first.is(DataType::VendorDefined), "{first:?}");
        // BUSY (0b11) to Discover Identity.
        let busy_vdm = 0xFF00_0000 | 1 << 15 | 0b01 << 13 | 0b11 << 6 | 1;
        let mut busy = Message::data(
            DataType::VendorDefined,
            Sender::CablePlug,
            SpecRevision::V3,
            &[busy_vdm],
        )
        .unwrap();
        busy.set_message_id(1);
        bench
            .source
            .transmit(Frame::Packet(busy.to_packet(Sop::SopPrime).unwrap()));
        let busy_at = Instant::now();
        let second = bench.next_on(Sop::SopPrime, ms(200)).await;
        assert!(second.is(DataType::VendorDefined), "{second:?}");
        assert!(Instant::now() - busy_at >= ms(50));
    });
}

/// 6.4.12.2.1, 8.5.1: a plug that NAKs the Discover Identity of SVDM 2.x is
/// asked again with SVDM 1.0 (the PD 2.0 VDM version), as the source does;
/// its ACK identifies the cable.
#[test]
fn sink_asks_a_nak_plug_again_with_svdm_1_0_6_4_12_2_1() {
    use ok_usbc_pd::codec::frame::{Frame, Sop};
    sink_test!(Duration::from_secs(5), NINE_VOLTS, None, cc_a, |bench| {
        bench.contract_9v().await;
        bench.sink_takes_vconn().await;
        let soft_reset = bench.next_on(Sop::SopPrime, ms(200)).await;
        assert!(soft_reset.is(ControlType::SoftReset), "{soft_reset:?}");
        bench.source.transmit(Frame::Packet(
            plug_message(ControlType::Accept)
                .to_packet(Sop::SopPrime)
                .unwrap(),
        ));
        let first = bench.next_on(Sop::SopPrime, ms(100)).await;
        assert_eq!(
            first.object(0).unwrap() >> 13 & 0b11,
            0b01,
            "SVDM 2.x first"
        );
        // NAK (0b10) to Discover Identity.
        let nak_vdm = 0xFF00_0000 | 1 << 15 | 0b01 << 13 | 0b10 << 6 | 1;
        let mut nak = Message::data(
            DataType::VendorDefined,
            Sender::CablePlug,
            SpecRevision::V3,
            &[nak_vdm],
        )
        .unwrap();
        nak.set_message_id(1);
        bench
            .source
            .transmit(Frame::Packet(nak.to_packet(Sop::SopPrime).unwrap()));
        let second = bench.next_on(Sop::SopPrime, ms(100)).await;
        assert!(second.is(DataType::VendorDefined), "{second:?}");
        assert_eq!(
            second.object(0).unwrap() >> 13 & 0b11,
            0b00,
            "SVDM 1.0 again"
        );
        let ack_vdm = 0xFF00_0000 | 1 << 15 | 0b01 << 6 | 1;
        let cable_vdo = 0b11 << 9 | 0b10 << 5;
        let mut ack = Message::data(
            DataType::VendorDefined,
            Sender::CablePlug,
            SpecRevision::V2,
            &[ack_vdm, 0b011 << 27, 0, 0, cable_vdo],
        )
        .unwrap();
        ack.set_message_id(2);
        bench
            .source
            .transmit(Frame::Packet(ack.to_packet(Sop::SopPrime).unwrap()));
        Timer::after(ms(10)).await;
        assert!(bench.sink.status().cable_plug.is_some(), "no cable");
    });
}

/// 9.2.21.2, 9.2.21.3: the source's VCONN_Swap is accepted when downstream
/// said nothing, and the sink takes VCONN; as the VCONN source it hands it
/// back on the next one: Accept, the source's PS_RDY, VCONN off within
/// tVconnSourceOff (25 ms).
#[test]
fn sink_answers_the_sources_vconn_swaps_9_2_21_2() {
    sink_test!(Duration::from_secs(5), NINE_VOLTS, None, cc_a, |bench| {
        bench.contract_9v().await;
        bench
            .source
            .send(control(ControlType::VconnSwap))
            .await
            .unwrap();
        let accept = bench.source.hear_message(ms(30)).await.expect("Accept");
        assert!(accept.is(ControlType::Accept));
        let ready = bench.source.hear_message(ms(50)).await.expect("PS_RDY");
        assert!(ready.is(ControlType::PsRdy));
        assert!(sink_vconn(&bench));
        Timer::after(ms(100)).await;
        bench
            .source
            .send(control(ControlType::VconnSwap))
            .await
            .unwrap();
        let accept = bench.source.hear_message(ms(30)).await.expect("Accept");
        assert!(accept.is(ControlType::Accept));
        assert!(sink_vconn(&bench));
        bench
            .source
            .send(control(ControlType::PsRdy))
            .await
            .unwrap();
        Timer::after(ms(25)).await;
        assert!(!sink_vconn(&bench));
        assert!(!bench.sink.status().vconn_source);
    });
}

/// 7.13: the VCONN source may not Reject: a sink that wants to keep VCONN
/// answers Wait; one that does not want it rejects the source's offer.
#[test]
fn sink_keeps_or_refuses_vconn_as_downstream_wants_7_13() {
    sink_test!(Duration::from_secs(5), NINE_VOLTS, None, cc_a, |bench| {
        bench.contract_9v().await;
        bench.sink_takes_vconn().await;
        Timer::after(ms(300)).await;
        while bench.source.hear(ms(5)).await.is_some() {}
        bench
            .source
            .send(control(ControlType::VconnSwap))
            .await
            .unwrap();
        let wait = loop {
            let m = bench.source.hear_message(ms(50)).await.expect("an answer");
            if m.header().message_type() == MessageType::Control(ControlType::Wait) {
                break m;
            }
        };
        assert!(wait.is(ControlType::Wait));
        assert!(sink_vconn(&bench));
    });
    sink_test!(Duration::from_secs(5), NINE_VOLTS, None, cc_a, |bench| {
        bench.contract_9v().await;
        bench.sink.request_vconn(false);
        Timer::after(ms(10)).await;
        bench
            .source
            .send(control(ControlType::VconnSwap))
            .await
            .unwrap();
        let reject = bench.source.hear_message(ms(30)).await.expect("Reject");
        assert!(reject.is(ControlType::Reject), "{reject:?}");
        assert!(!sink_vconn(&bench));
    });
}

/// 7.31.4.6: after the source took VCONN back, the sink's next VCONN_Swap
/// waits tVconnSwapDelayUFP (500 ms); a Reject ends its tries until
/// downstream asks again.
#[test]
fn sink_vconn_swap_delay_and_reject_7_31_4_6() {
    sink_test!(Duration::from_secs(5), NINE_VOLTS, None, cc_a, |bench| {
        bench.contract_9v().await;
        // The source gives VCONN to the sink and takes it back.
        bench
            .source
            .send(control(ControlType::VconnSwap))
            .await
            .unwrap();
        bench.source.hear_message(ms(30)).await.expect("Accept");
        bench.source.hear_message(ms(50)).await.expect("PS_RDY");
        Timer::after(ms(50)).await;
        while bench.source.hear(ms(5)).await.is_some() {}
        bench
            .source
            .send(control(ControlType::VconnSwap))
            .await
            .unwrap();
        bench.source.hear_message(ms(30)).await.expect("Accept");
        bench
            .source
            .send(control(ControlType::PsRdy))
            .await
            .unwrap();
        let released = Instant::now();
        bench.sink.request_vconn(true);
        let swap = loop {
            let m = bench
                .source
                .hear_message(ms(700))
                .await
                .expect("VCONN_Swap");
            if m.is(ControlType::VconnSwap) {
                break m;
            }
        };
        assert!(swap.is(ControlType::VconnSwap));
        let after = released.elapsed();
        assert!(after >= ms(500), "{after:?}");
        bench
            .source
            .send(control(ControlType::Reject))
            .await
            .unwrap();
        assert_eq!(bench.source.hear_message(ms(1000)).await, None);
        assert!(!sink_vconn(&bench));
    });
}

/// 9.2.21.2: a board that cannot supply VCONN answers Not_Supported and
/// never asks for VCONN.
#[test]
fn sink_without_vconn_answers_not_supported() {
    sink_test!(Duration::from_secs(5), NINE_VOLTS, None, NoVconn, |bench| {
        bench.contract_9v().await;
        bench.sink.request_vconn(true);
        assert_eq!(bench.source.hear_message(ms(300)).await, None);
        bench
            .source
            .send(control(ControlType::VconnSwap))
            .await
            .unwrap();
        let answer = bench
            .source
            .hear_message(ms(30))
            .await
            .expect("Not_Supported");
        assert!(answer.is(ControlType::NotSupported), "{answer:?}");
    });
}

/// 7.1.3: a Hard Reset makes the port with Rd turn VCONN off.
#[test]
fn hard_reset_turns_the_sinks_vconn_off_7_1_3() {
    sink_test!(Duration::from_secs(5), NINE_VOLTS, None, cc_a, |bench| {
        bench.contract_9v().await;
        bench.sink_takes_vconn().await;
        bench.source.transmit(Frame::Reset(Reset::Hard));
        Timer::after(ms(20)).await;
        assert!(!sink_vconn(&bench));
        assert!(!bench.sink.status().vconn_source);
    });
}

/// 9.2.26.2.4: a plug that acknowledges the UFP's Soft_Reset without an
/// Accept is a Hard Reset; one that gives no GoodCRC is no PD capable plug
/// and is left alone.
#[test]
fn cable_soft_reset_not_accepted_is_a_hard_reset_9_2_26_2_4() {
    use ok_usbc_pd::codec::frame::Sop;
    sink_test!(Duration::from_secs(5), NINE_VOLTS, None, cc_a, |bench| {
        bench.contract_9v().await;
        bench.sink_takes_vconn().await;
        let soft_reset = bench.next_on(Sop::SopPrime, ms(200)).await;
        assert!(soft_reset.is(ControlType::SoftReset));
        loop {
            match bench.source.hear(ms(100)).await {
                Some(Heard::HardReset) => break,
                Some(_) => {}
                None => panic!("no Hard Reset"),
            }
        }
        assert!(bench.events().contains(&SinkEvent::HardReset(
            SinkHardResetReason::CableSoftResetNotAccepted
        )));
    });
    sink_test!(Duration::from_secs(5), NINE_VOLTS, None, cc_a, |bench| {
        bench.contract_9v().await;
        bench.sink_takes_vconn().await;
        bench.source.good_crc = false;
        let soft_reset = bench.next_on(Sop::SopPrime, ms(200)).await;
        assert!(soft_reset.is(ControlType::SoftReset));
        // Its retries go unanswered too.
        listen_for(&mut bench.source, ms(20)).await;
        bench.source.good_crc = true;
        // No Discover Identity and no Hard Reset follow.
        assert_eq!(bench.source.hear_message(ms(1000)).await, None);
        assert_eq!(bench.sink.status().state, SinkState::Ready);
    });
}

/// The engine's heartbeat (`SinkLink::heartbeat`) moves at least once a
/// second while no source is attached and while the contract sits in Ready,
/// so a watchdog can watch the engine with a `max_age` of 2 s.
/// The engine's own behaviour, not a rule of the spec.
#[test]
fn heartbeat_moves_while_detached_and_in_ready() {
    sink_test!(Duration::from_secs(10), NINE_VOLTS, |bench| {
        for _ in 0..3 {
            let before = bench.sink.heartbeat().count();
            Timer::after(ms(1100)).await;
            assert_ne!(bench.sink.heartbeat().count(), before, "detached");
        }
        bench.attach().await;
        bench.request(caps()).await;
        bench.accept().await;
        assert_eq!(bench.sink.status().state, SinkState::Ready);
        for _ in 0..3 {
            let before = bench.sink.heartbeat().count();
            Timer::after(ms(1100)).await;
            assert_ne!(bench.sink.heartbeat().count(), before, "in Ready");
        }
    });
}
