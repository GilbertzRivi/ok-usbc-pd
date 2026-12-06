//! The source engine with the port on the virtual cable, the supervisor on
//! the simulated power path and a scripted sink, in virtual time. Tests that
//! check a rule of PD 3.2 name its section or table.

#[cfg(feature = "defmt")]
mod defmt_host;

mod harness;

use core::future::Future;

use embassy_futures::select::{Either4, select4};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_time::{Duration, Instant, Timer};
use harness::power::{Board, Part, PowerSim};
use harness::run;
use harness::sink::{Heard, SINK, SimSink};
use ok_usbc_pd::codec::frame::{Frame, Sop};
use ok_usbc_pd::message::Message;
use ok_usbc_pd::message::header::{ControlType, DataType, ExtendedType, MessageType, SpecRevision};
use ok_usbc_pd::message::pdo::SourcePdo;
use ok_usbc_pd::message::rdo::{Request, RequestedPower};
use ok_usbc_pd::message::vdm::Identity;
use ok_usbc_pd::phy::{CcLine, Rp, Termination};
use ok_usbc_pd::port::{Port, PortLink, PortLog};
use ok_usbc_pd::power::{
    PowerConfig, PowerLink, PowerPath, PowerState, Supervisor, ThermalConfig, Tolerance,
};
use ok_usbc_pd::sim::{self, Cable, Plug, SimCc, SimPhy};
use ok_usbc_pd::source::{
    PpsRange, Queries, Source, SourceConfig, SourceContractKind, SourceEvent,
    SourceHardResetReason, SourceLink, SourceState,
};
use ok_usbc_pd::units::{DeciCelsius, Milliamps, Millivolts};

/// The port of the source under test, on the simulated PHY and CC lines.
type SourcePort<'a> = Port<'a, NoopRawMutex, SimPhy<'a>, SimCc<'a>, SimCc<'a>, SimCc<'a>>;
/// The supervisor with all six parts on one `PowerSim`.
type Sup<'a> =
    Supervisor<'a, NoopRawMutex, Part<'a>, Part<'a>, Part<'a>, Part<'a>, Part<'a>, Part<'a>>;

/// The supply of the tests: 1.3 to 21 V, up to 5.5 A, 5 V and 1 A idle.
const POWER: PowerConfig = PowerConfig {
    min_voltage: Millivolts(1300),
    max_voltage: Millivolts(21000),
    max_current: Milliamps(5500),
    idle_voltage: Millivolts(5000),
    idle_current: Milliamps(1000),
    settle_tolerance: Tolerance {
        percent: 5,
        plus: 200,
    },
    overvoltage_margin: Tolerance {
        percent: 10,
        plus: 300,
    },
    current_margin: Tolerance {
        percent: 10,
        plus: 100,
    },
    faults_until_latch: 3,
    thermal: ThermalConfig {
        warning: DeciCelsius(700),
        warning_clear: DeciCelsius(650),
        overheat: DeciCelsius(900),
        cooled: DeciCelsius(800),
        derated_current: Milliamps(3000),
    },
};

/// A cable without an e-marker; the CC wire is CC1 at both ends.
const PLUG: Plug = Plug {
    wire: [CcLine::Cc1, CcLine::Cc1],
    e_marker: false,
};

/// A source of 100 W: 5, 9, 12, 15, 20 V at 5 A, AVS and PPS from 5 to 21 V,
/// every query answered.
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
            vid: 0xFFFF,
            pid: 0,
            xid: 0,
            bcd_device: 0x0100,
        },
        fw_version: 1,
        hw_version: 1,
        manufacturer: heapless::Vec::from_slice(b"ok-usbc-pd").unwrap(),
        first_caps_delay: Duration::from_millis(150),
        queries: Queries::ALL,
    }
}

/// A duration of `millis` milliseconds.
fn ms(millis: u64) -> Duration {
    Duration::from_millis(millis)
}

/// Everything the source side shares: the cable, the links of the port, the
/// supervisor and the engine, and the power path.
struct World {
    cable: Cable,
    port: PortLink<NoopRawMutex>,
    power: PowerLink<NoopRawMutex>,
    source: SourceLink<NoopRawMutex>,
    path: PowerSim,
}

impl World {
    fn new() -> Self {
        World {
            cable: Cable::new(),
            port: PortLink::new(),
            power: PowerLink::new(),
            source: SourceLink::new(),
            path: PowerSim::new(),
        }
    }

    /// Builds the port, the supervisor and the engine with `config`, and the
    /// scripted sink at the other end of the cable, listening on CC1.
    fn parts(
        &self,
        config: SourceConfig,
    ) -> (
        SourcePort<'_>,
        Sup<'_>,
        Source<'_, NoopRawMutex>,
        SimSink<'_>,
    ) {
        let (phy_a, cc_a, phy_b, cc_b) = self.cable.ends();
        let (port, port_handle) =
            Port::new_source(&self.port, phy_a, cc_a, cc_a, cc_a, sim::PORT_CONFIG).unwrap();
        let part = self.path.part();
        let path = PowerPath {
            switch: part,
            discharge: part,
            converter: part,
            sense: part,
            thermal: part,
            watchdog: part,
        };
        let (supervisor, power_handle) =
            Supervisor::new(&self.power, path, Board, POWER, &[]).unwrap();
        let source = Source::new(&self.source, port_handle, power_handle, config).unwrap();
        (
            port,
            supervisor,
            source,
            SimSink::new(phy_b, cc_b, CcLine::Cc1),
        )
    }

    /// The VBUS voltage on the power path.
    fn vbus(&self) -> Millivolts {
        self.path.with(|path| Millivolts(path.vbus as u32))
    }

    /// Takes the engine's queued events.
    fn events(&self) -> Vec<SourceEvent> {
        std::iter::from_fn(|| self.source.try_next_event()).collect()
    }
}

/// Runs the port, the supervisor and the engine next to the test body until
/// the body is done.
async fn drive(
    port: &mut SourcePort<'_>,
    supervisor: &mut Sup<'_>,
    source: &mut Source<'_, NoopRawMutex>,
    body: impl Future<Output = ()>,
) {
    match select4(port.run(), supervisor.run(), source.run(), body).await {
        Either4::Fourth(()) => {}
        Either4::First(never) | Either4::Second(never) | Either4::Third(never) => never,
    }
}

/// Whether `message` is of type `kind`.
fn is(message: &Message, kind: MessageType) -> bool {
    message.message_type() == kind
}

/// The type of the message that offers the caps.
const CAPS: MessageType = MessageType::Data(DataType::SourceCapabilities);
/// The type of the answer to a Request that is going to be met.
const ACCEPT: MessageType = MessageType::Control(ControlType::Accept);
/// The type of the answer to a Request that is not going to be met.
const REJECT: MessageType = MessageType::Control(ControlType::Reject);
/// The type of the message that ends a transition of the supply.
const PS_RDY: MessageType = MessageType::Control(ControlType::PsRdy);

/// Waits for the next message, which has to be of this type, and returns it
/// with when it arrived. Panics if none comes within `timeout`.
async fn expect(
    sink: &mut SimSink<'_>,
    kind: MessageType,
    timeout: Duration,
) -> (Message, Instant) {
    let deadline = Instant::now() + timeout;
    loop {
        let left = deadline
            .checked_duration_since(Instant::now())
            .unwrap_or_else(|| panic!("no {kind:?} by {:?}", Instant::now()));
        match sink.hear(left).await {
            Some(Heard::Message { message, at, .. }) => {
                assert!(is(&message, kind), "{kind:?} expected, got {message:?}");
                return (message, at);
            }
            Some(_) => {}
            None => panic!("no {kind:?} by {:?}", Instant::now()),
        }
    }
}

/// Hears (and acknowledges) whatever comes for this long.
async fn listen(sink: &mut SimSink<'_>, duration: Duration) {
    let until = Instant::now() + duration;
    while Instant::now() < until {
        sink.hear(until - Instant::now()).await;
    }
}

/// The PDOs of a Source_Capabilities message.
fn pdos(caps: &Message) -> Vec<SourcePdo> {
    caps.objects().map(SourcePdo::from_bits).collect()
}

/// A Request from the sink for the PDO at `position`, with `power`.
///
/// A Fixed `max_operating` goes into bits 9..0 as given: `Request::new`
/// writes the Operating Current there (Table 6.19), a PD 2.0 sink may not.
fn request(sink: &SimSink<'_>, position: u8, power: RequestedPower) -> Message {
    let mut rdo = Request::new(position, power, Request::NO_USB_SUSPEND).bits();
    if let RequestedPower::Fixed { max_operating, .. } = power {
        let max = max_operating.0 / 10;
        rdo = rdo & !0x3FF | max;
    }
    Message::data(DataType::Request, SINK, sink.revision, &[rdo]).unwrap()
}

/// The power of a Fixed Request: `operating` mA, and the same as Maximum
/// Operating Current.
fn fixed(operating: u32) -> RequestedPower {
    RequestedPower::Fixed {
        operating: Milliamps(operating),
        max_operating: Milliamps(operating),
    }
}

/// A control message of `kind` from the sink.
fn control(sink: &SimSink<'_>, kind: ControlType) -> Message {
    Message::control(kind, SINK, sink.revision).unwrap()
}

/// Plugs in, takes the caps, requests this PDO and waits for PS_RDY. Returns
/// the PDOs of the caps.
async fn contract(
    world: &World,
    sink: &mut SimSink<'_>,
    position: u8,
    power: RequestedPower,
) -> Vec<SourcePdo> {
    world.cable.plug(PLUG);
    let (caps, _) = expect(sink, CAPS, ms(2000)).await;
    sink.send(request(sink, position, power))
        .await
        .expect("Request not acknowledged");
    expect(sink, ACCEPT, ms(50)).await;
    expect(sink, PS_RDY, ms(500)).await;
    // The engine takes the contract when the GoodCRC for PS_RDY is in.
    Timer::after(ms(2)).await;
    pdos(&caps)
}

/// 7.31.3.3: the first Source_Capabilities go out within tFirstSourceCap
/// (250 ms, Table 7.9) of VBUS at vSafe5V; before the attach VBUS is under
/// vSafe0V. 6.4.1.1: the Fixed PDOs first, vSafe5V the first, then the APDOs.
#[test]
fn first_caps_after_vsafe5v_within_t_first_source_cap() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            Timer::after(ms(100)).await;
            assert!(world.vbus() < Millivolts(800), "VBUS before attach");
            world.cable.plug(PLUG);
            let (caps, at) = expect(&mut sink, CAPS, ms(2000)).await;
            // 6.4.1.1: fixed supplies first, vSafe5V the first, then the SPR
            // AVS and the PPS APDO (Table 6.7 ordering).
            let pdos = pdos(&caps);
            assert_eq!(pdos.len(), 7);
            let SourcePdo::Fixed(first) = pdos[0] else {
                panic!("{pdos:?}")
            };
            assert_eq!(first.voltage, Millivolts(5000));
            assert!(matches!(pdos[5], SourcePdo::SprAvs(_)));
            assert!(matches!(pdos[6], SourcePdo::Pps(_)));
            // tFirstSourceCap (Table 7.9): within 250 ms of vSafe5V. The
            // switch closes when VBUS is set.
            let (closed, _) = world.path.with(|path| path.closes[0]);
            assert!(at - closed <= ms(250), "{:?}", at - closed);
            assert!(at - closed >= config().first_caps_delay);
            assert!(world.vbus() > Millivolts(4750));
        }),
    );
}

#[test]
fn fixed_contract_7_9() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    sink.revision = SpecRevision::V2;
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.cable.plug(PLUG);
            let (caps, _) = expect(&mut sink, CAPS, ms(2000)).await;
            // A PD 2.0 sink is answered in PD 2.0 from its first message on;
            // the first caps go out in 3.0 (6.1.3).
            assert_eq!(caps.header().spec_revision(), SpecRevision::V3);
            sink.send(request(&sink, 2, fixed(3000))).await.unwrap();
            let (accept, accept_at) = expect(&mut sink, ACCEPT, ms(50)).await;
            assert_eq!(accept.header().spec_revision(), SpecRevision::V2);
            let (_, ready_at) = expect(&mut sink, PS_RDY, ms(500)).await;
            Timer::after(ms(2)).await;
            // tSrcTransition, then tSrcReady (Table 7.9, 4.5.1).
            assert!(ready_at - accept_at >= ms(25));
            assert!(ready_at - accept_at <= ms(35 + 285));
            let vbus = world.vbus();
            assert!(vbus.0.abs_diff(9000) < 450, "{vbus:?}");
            let status = world.source.status();
            let contract = status.contract.unwrap();
            assert_eq!(contract.kind, SourceContractKind::Fixed);
            assert_eq!(contract.voltage, Millivolts(9000));
            assert_eq!(contract.operating, Milliamps(3000));
            assert_eq!(status.state, SourceState::Ready);
            assert_eq!(status.revision, Some(SpecRevision::V2));
            // A PD 2.0 sink is asked nothing.
            assert!(sink.hear_message(ms(500)).await.is_none());
        }),
    );
}

#[test]
fn request_over_the_offer_is_rejected_9_2_3_8() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    sink.revision = SpecRevision::V2;
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            contract(&world, &mut sink, 1, fixed(1000)).await;
            // Without an e-marker the caps offer 3 A.
            sink.send(control(&sink, ControlType::GetSourceCap))
                .await
                .unwrap();
            let (caps, _) = expect(&mut sink, CAPS, ms(50)).await;
            let SourcePdo::Fixed(nine) = pdos(&caps)[1] else {
                panic!()
            };
            assert_eq!(nine.max_current, Milliamps(3000));
            sink.send(request(&sink, 2, fixed(3010))).await.unwrap();
            expect(&mut sink, REJECT, ms(50)).await;
            // The old contract stands.
            assert!(sink.hear_message(ms(200)).await.is_none());
            assert_eq!(
                world.source.status().contract.unwrap().voltage,
                Millivolts(5000)
            );
            assert!(world.vbus().0.abs_diff(5000) < 300);
        }),
    );
}

/// 7.31.3.1, 7.32.6: without a GoodCRC the source sends its caps every
/// tTypeCSendSourceCap (100 to 200 ms, Table 7.9), nCapsCount (50, Table 7.11)
/// times, then takes the sink as one without PD and keeps vSafe5V.
#[test]
fn caps_repeat_without_good_crc_then_no_pd_sink() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    sink.good_crc = false;
    run(
        Duration::from_secs(20),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.cable.plug(PLUG);
            // Each try is a transmission and its retries, under 10 ms apart.
            let mut times: Vec<Instant> = Vec::new();
            let mut last = Instant::from_ticks(0);
            while let Some(message) = sink.hear_message(ms(1000)).await {
                if is(&message, CAPS) {
                    if times.is_empty() || Instant::now() - last > ms(10) {
                        times.push(Instant::now());
                    }
                    last = Instant::now();
                }
            }
            // nCapsCount (Table 7.11): 50 tries, each with its retries.
            assert_eq!(times.len(), 50);
            // tTypeCSendSourceCap (Table 7.9): 100-200 ms apart.
            for pair in times.windows(2) {
                let gap = pair[1] - pair[0];
                assert!(gap >= ms(100) && gap <= ms(200), "{gap:?}");
            }
            assert_eq!(world.source.status().state, SourceState::NoPdSink);
            // A sink without PD keeps vSafe5V.
            assert!(world.vbus().0.abs_diff(5000) < 300);
        }),
    );
}

#[test]
fn no_request_is_a_hard_reset_then_vsafe5v_again_4_4_1() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.cable.plug(PLUG);
            expect(&mut sink, CAPS, ms(2000)).await;
            let caps_at = Instant::now();
            loop {
                match sink.hear(ms(100)).await {
                    Some(Heard::HardReset) => break,
                    Some(_) => {}
                    None => panic!("no Hard Reset"),
                }
            }
            // SenderResponseTimer (Table 7.9: tSenderResponse 27-50 ms).
            let waited = Instant::now() - caps_at;
            assert!(waited >= ms(27) && waited <= ms(55), "{waited:?}");
            assert!(
                world
                    .events()
                    .contains(&SourceEvent::HardReset(SourceHardResetReason::NoRequest))
            );
            let reset_at = Instant::now();
            // 4.4.1: VBUS to vSafe0V tPSHardReset after the Hard Reset, then
            // back to vSafe5V after tSrcRecover.
            let mut low_at = None;
            while low_at.is_none() {
                Timer::after(ms(5)).await;
                if world.vbus() < Millivolts(800) {
                    low_at = Some(Instant::now());
                }
            }
            let low_at = low_at.unwrap();
            assert!(low_at - reset_at >= ms(25), "{:?}", low_at - reset_at);
            assert!(low_at - reset_at <= ms(35 + 650), "{:?}", low_at - reset_at);
            let (_, caps_again) = expect(&mut sink, CAPS, ms(2000)).await;
            let closes = world.path.with(|path| path.closes.clone());
            assert_eq!(closes.len(), 2);
            let (closed, vbus_before) = closes[1];
            assert!(vbus_before < 800.0);
            assert!(closed - low_at >= ms(660) - ms(5), "{:?}", closed - low_at);
            assert!(caps_again - closed <= ms(250));
        }),
    );
}

#[test]
fn hard_reset_from_the_sink_4_4_1() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    sink.revision = SpecRevision::V2;
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            contract(&world, &mut sink, 3, fixed(2000)).await;
            assert!(world.vbus().0.abs_diff(12000) < 600);
            sink.transmit(Frame::Reset(ok_usbc_pd::codec::frame::Reset::Hard));
            let reset_at = Instant::now();
            let (_, caps_at) = expect(&mut sink, CAPS, ms(2000)).await;
            let closes = world.path.with(|path| path.closes.clone());
            let (closed, vbus_before) = *closes.last().unwrap();
            assert!(vbus_before < 800.0, "switch closed at {vbus_before} mV");
            assert!(closed - reset_at >= ms(25 + 660));
            assert!(caps_at > closed);
            assert_eq!(world.source.status().contract, None);
            assert!(world.vbus().0.abs_diff(5000) < 300);
        }),
    );
}

/// 9.2.3.10, 7.1.3: Hard Reset Signaling from the sink in the GoodCRC window
/// of the Discover Identity on SOP' is the sink's Hard Reset: no second
/// Discover Identity goes to the plug, the engine runs
/// PE_SRC_Hard_Reset_Received and VBUS goes to vSafe0V within tPSHardReset
/// and tSafe0V (Table 7.9, Table 4.8).
#[test]
fn hard_reset_during_cable_discovery_9_2_3_10() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    // The e-marker end acknowledges nothing: the Hard Reset comes where
    // the plug's GoodCRC would.
    sink.good_crc = false;
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.cable.plug(Plug {
                wire: [CcLine::Cc1, CcLine::Cc1],
                e_marker: true,
            });
            loop {
                match sink.hear(ms(2000)).await {
                    Some(Heard::Message {
                        sop: Sop::SopPrime, ..
                    }) => break,
                    Some(_) => {}
                    None => panic!("no Discover Identity on SOP'"),
                }
            }
            sink.transmit(Frame::Reset(ok_usbc_pd::codec::frame::Reset::Hard));
            let reset_at = Instant::now();
            // Nothing more to the plug: the try again of 7.32.7 does not
            // follow a Hard Reset. Meanwhile the switch has to open.
            let mut opened_at = None;
            while Instant::now() < reset_at + ms(100) {
                if let Some(Heard::Message { sop, message, .. }) = sink.hear(ms(5)).await {
                    panic!("{sop:?} {message:?} after the Hard Reset");
                }
                if opened_at.is_none() && !world.path.with(|path| path.switch) {
                    opened_at = Some(Instant::now());
                }
            }
            assert!(
                world
                    .events()
                    .contains(&SourceEvent::State(SourceState::HardReset {
                        by_sink: true
                    })),
                "no Hard Reset state"
            );
            // tPSHardReset is 25-35 ms; the simulated discharge before the
            // switch opens adds a few ms.
            let opened_at = opened_at.expect("switch still closed 100 ms after the Hard Reset");
            assert!(opened_at - reset_at <= ms(60), "{:?}", opened_at - reset_at);
            assert!(world.vbus() < Millivolts(800), "VBUS {:?}", world.vbus());
        }),
    );
}

/// 9.2.3.10: Hard Reset Signaling from the sink that comes in while the
/// engine turns VCONN on for the cable at the attach is the sink's Hard
/// Reset, not a detach: VBUS goes through the reset and the caps come again.
/// The Hard Reset starts at every 10 us around the moment VCONN goes on, so
/// that one of them is still on the line when the request reaches the port.
#[test]
fn hard_reset_while_vconn_goes_on_9_2_3_10() {
    for offset in (0..=110).map(|step| Duration::from_micros(299_000 + 10 * step)) {
        let world = World::new();
        let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
        run(
            Duration::from_secs(5),
            drive(&mut port, &mut supervisor, &mut source, async {
                let start = Instant::now();
                world.cable.plug(Plug {
                    wire: [CcLine::Cc1, CcLine::Cc1],
                    e_marker: true,
                });
                Timer::at(start + offset).await;
                sink.transmit(Frame::Reset(ok_usbc_pd::codec::frame::Reset::Hard));
                let deadline = Instant::now() + ms(3000);
                loop {
                    let left = deadline
                        .checked_duration_since(Instant::now())
                        .unwrap_or_else(|| panic!("no caps after a Hard Reset at {offset:?}"));
                    if let Some(Heard::Message {
                        sop: Sop::Sop,
                        message,
                        ..
                    }) = sink.hear(left).await
                        && is(&message, CAPS)
                    {
                        break;
                    }
                }
            }),
        );
    }
}

/// 4.1.5.5: after a detach the source takes VBUS to vSafe0V within tSafe0V
/// (650 ms, Table 4.8), counted here from the unplug plus the detach
/// debounce, and the contract ends.
#[test]
fn detach_turns_vbus_off_within_t_safe0v() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    sink.revision = SpecRevision::V2;
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            contract(&world, &mut sink, 5, fixed(2000)).await;
            assert!(world.vbus().0.abs_diff(20000) < 1000);
            world.cable.unplug();

            let unplugged = Instant::now();
            while world.vbus() >= Millivolts(800) {
                Timer::after(ms(5)).await;
            }
            // tSafe0V (Table 4.8) after the detach is seen (tCCDebounce).
            assert!(
                Instant::now() - unplugged <= ms(650 + 200),
                "{:?}",
                Instant::now() - unplugged
            );
            Timer::after(ms(100)).await;
            assert_eq!(world.source.status().state, SourceState::Idle);
            assert_eq!(world.source.status().contract, None);
        }),
    );
}

#[test]
fn pps_contract_and_source_pps_comm_timer_7_31_16_2() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(40),
        drive(&mut port, &mut supervisor, &mut source, async {
            let pps = RequestedPower::Pps {
                voltage: Millivolts(9000),
                current: Milliamps(2000),
            };
            contract(&world, &mut sink, 7, pps).await;
            let contract = world.source.status().contract.unwrap();
            assert_eq!(contract.kind, SourceContractKind::Pps);
            assert!(world.vbus().0.abs_diff(9000) < 450);
            // A Request every 10 s (tPPSRequest) keeps the contract.
            for _ in 0..2 {
                listen(&mut sink, Duration::from_secs(10)).await;
                let step = RequestedPower::Pps {
                    voltage: Millivolts(9200),
                    current: Milliamps(2000),
                };
                sink.send(request(&sink, 7, step)).await.unwrap();
                expect(&mut sink, ACCEPT, ms(50)).await;
                // A step of 500 mV or less within tPpsSrcTransSmall (Table
                // 7.9).
                expect(&mut sink, PS_RDY, ms(25)).await;
            }
            let last = Instant::now();
            // Silence: Hard Reset after tPPSTimeout (Table 7.9: 12-15 s).
            loop {
                match sink.hear(Duration::from_secs(20)).await {
                    Some(Heard::HardReset) => break,
                    Some(_) => {}
                    None => panic!("no Hard Reset"),
                }
            }
            let waited = Instant::now() - last;
            assert!(
                waited >= Duration::from_secs(12) && waited <= Duration::from_secs(15),
                "{waited:?}"
            );
            assert!(
                world
                    .events()
                    .contains(&SourceEvent::HardReset(SourceHardResetReason::PpsTimeout))
            );
        }),
    );
}

/// The engine's own behaviour, not a rule of the spec: after the first
/// contract the source asks a PD 3.x sink, in this order: Discover Identity,
/// Get_Manufacturer_Info, Get_Sink_Cap, Get_Sink_Cap_Extended,
/// Get_Battery_Cap, Get_Status.
#[test]
fn pd3_sink_is_queried_after_the_first_contract() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            contract(&world, &mut sink, 1, fixed(1000)).await;
            let mut asked = Vec::new();
            while let Some(message) = sink.hear_message(ms(200)).await {
                asked.push(message.message_type());
            }
            assert_eq!(
                asked,
                [
                    MessageType::Data(DataType::VendorDefined),
                    MessageType::Extended(ExtendedType::GetManufacturerInfo),
                    MessageType::Control(ControlType::GetSinkCap),
                    MessageType::Control(ControlType::GetSinkCapExtended),
                    MessageType::Extended(ExtendedType::GetBatteryCap),
                    MessageType::Control(ControlType::GetStatus),
                ]
            );
            assert!(world.source.status().device.queried);
        }),
    );
}

#[test]
fn get_source_cap_in_ready_6_3_7() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    sink.revision = SpecRevision::V2;
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            contract(&world, &mut sink, 1, fixed(1000)).await;
            sink.send(control(&sink, ControlType::GetSourceCap))
                .await
                .unwrap();
            let (caps, _) = expect(&mut sink, CAPS, ms(50)).await;
            // PD 2.0: no APDOs.
            assert_eq!(pdos(&caps).len(), 5);
            sink.send(request(&sink, 4, fixed(1500))).await.unwrap();
            expect(&mut sink, ACCEPT, ms(50)).await;
            expect(&mut sink, PS_RDY, ms(500)).await;
            assert!(world.vbus().0.abs_diff(15000) < 800);
        }),
    );
}

#[test]
fn soft_reset_from_the_sink_7_1_1() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    sink.revision = SpecRevision::V2;
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            contract(&world, &mut sink, 2, fixed(1000)).await;
            // A Soft_Reset always has MessageID 0 (7.32.3).
            let mut soft_reset = control(&sink, ControlType::SoftReset);
            soft_reset.set_message_id(0);
            sink.transmit(Frame::Packet(soft_reset.to_packet(Sop::Sop).unwrap()));
            expect(&mut sink, ACCEPT, ms(50)).await;
            expect(&mut sink, CAPS, ms(300)).await;
            // VBUS stays where it was.
            assert!(world.vbus().0.abs_diff(9000) < 450);
        }),
    );
}

#[test]
fn unexpected_message_in_ready_is_a_soft_reset_7_1_1() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    sink.revision = SpecRevision::V2;
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            contract(&world, &mut sink, 1, fixed(1000)).await;
            sink.send(control(&sink, ControlType::PsRdy)).await.unwrap();
            expect(
                &mut sink,
                MessageType::Control(ControlType::SoftReset),
                ms(100),
            )
            .await;
        }),
    );
}

#[test]
fn unknown_message_gets_not_supported_6_3_16() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            contract(&world, &mut sink, 1, fixed(1000)).await;
            // Let the queries run out.
            while sink.hear_message(ms(200)).await.is_some() {}
            sink.send(control(&sink, ControlType::DrSwap))
                .await
                .unwrap();
            expect(
                &mut sink,
                MessageType::Control(ControlType::NotSupported),
                ms(50),
            )
            .await;
        }),
    );
}

/// A BIST message from the sink, with the BIST Data Object of `mode` (Table
/// 6.23: Carrier Mode 0101b alone, Test Data 1000b with six objects of test
/// data).
fn bist(sink: &SimSink<'_>, mode: u32) -> Message {
    let objects = [mode << 28, 1, 2, 3, 4, 5, 6];
    let count = if mode == 0b1000 { 7 } else { 1 };
    Message::data(DataType::Bist, SINK, sink.revision, &objects[..count]).unwrap()
}

/// 9.2.26.4.1.1, 5.4.1: BIST Carrier Mode at a 5 V contract, then
/// PE_SRC_Transition_to_default: VBUS goes off and comes back, new caps,
/// without Hard Reset Signaling. At 12 V the BIST message is ignored.
#[test]
fn bist_carrier_then_transition_to_default_9_2_26_4_1_1() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            contract(&world, &mut sink, 1, fixed(1000)).await;
            while sink.hear_message(ms(200)).await.is_some() {}
            world.events();
            sink.send(bist(&sink, 0b0101)).await.unwrap();
            let sent_at = Instant::now();
            loop {
                match sink.hear(ms(2000)).await {
                    Some(Heard::Message { message, .. }) if is(&message, CAPS) => break,
                    Some(Heard::HardReset) => panic!("Hard Reset Signaling"),
                    Some(_) => {}
                    None => panic!("no caps after the carrier"),
                }
            }
            let events = world.events();
            assert!(events.contains(&SourceEvent::State(SourceState::BistCarrier)));
            let closes = world.path.with(|path| path.closes.clone());
            let (closed, vbus_before) = *closes.last().unwrap();
            assert!(vbus_before < 800.0, "switch closed at {vbus_before} mV");
            assert!(closed - sent_at >= ms(30 + 660));
            assert_eq!(world.source.status().contract, None);
        }),
    );
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            contract(&world, &mut sink, 3, fixed(1000)).await;
            while sink.hear_message(ms(200)).await.is_some() {}
            world.events();
            sink.send(bist(&sink, 0b0101)).await.unwrap();
            Timer::after(ms(100)).await;
            assert!(
                !world
                    .events()
                    .contains(&SourceEvent::State(SourceState::BistCarrier))
            );
            assert_eq!(world.source.status().state, SourceState::Ready);
        }),
    );
}

/// 9.2.26.4.2.1, 6.4.3.2: in BIST Test Data Mode the source answers every
/// message with GoodCRC and nothing else, until the tester's Hard Reset.
#[test]
fn bist_test_data_until_hard_reset_9_2_26_4_2_1() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            contract(&world, &mut sink, 1, fixed(1000)).await;
            while sink.hear_message(ms(200)).await.is_some() {}
            sink.send(bist(&sink, 0b1000)).await.unwrap();
            for _ in 0..3 {
                assert!(
                    sink.send(control(&sink, ControlType::GetSourceCap))
                        .await
                        .is_some()
                );
                assert!(sink.hear_message(ms(100)).await.is_none());
            }
            assert_eq!(world.source.status().state, SourceState::BistTestData);
            sink.transmit(Frame::Reset(ok_usbc_pd::codec::frame::Reset::Hard));
            sink.reset_message_id();
            expect(&mut sink, CAPS, ms(2000)).await;
        }),
    );
}

/// 6.3.17, 6.3.18, 6.3.20, 6.3.23, 6.3.24: the source answers the sink's
/// Get_Source_Cap_Extended, Get_Status, Get_PPS_Status, Get_Source_Info and
/// Get_Revision in Ready (9.2.11.2, 9.2.11.4, 9.2.10.2, 9.2.16.2), each
/// within tSenderResponse.
#[test]
fn answers_the_sinks_questions_9_2_11() {
    use ok_usbc_pd::message::blocks::{PpsStatus, SourceCapabilitiesExtended};
    use ok_usbc_pd::message::objects::{Revision, SourceInfo};
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            contract(&world, &mut sink, 1, fixed(1000)).await;
            while sink.hear_message(ms(200)).await.is_some() {}
            let mut ask = async |kind, answer| {
                sink.send(control(&sink, kind)).await.unwrap();
                expect(&mut sink, answer, ms(30)).await.0
            };
            let scedb = ask(
                ControlType::GetSourceCapExtended,
                MessageType::Extended(ExtendedType::SourceCapabilitiesExtended),
            )
            .await;
            let scedb = SourceCapabilitiesExtended::parse(scedb.extended_data().unwrap());
            assert_eq!(scedb.vid, config().identity.vid);
            ask(
                ControlType::GetStatus,
                MessageType::Extended(ExtendedType::Status),
            )
            .await;
            let pps = ask(
                ControlType::GetPpsStatus,
                MessageType::Extended(ExtendedType::PpsStatus),
            )
            .await;
            let pps = PpsStatus::parse(pps.extended_data().unwrap());
            assert!(!pps.current_limited);
            let info = ask(
                ControlType::GetSourceInfo,
                MessageType::Data(DataType::SourceInfo),
            )
            .await;
            let (sido1, sido2) = info.source_info().unwrap();
            let info = SourceInfo::from_sidos(sido1, sido2);
            assert_eq!(info.maximum_pdp.0, config().pdp * 1000);
            let revision = ask(
                ControlType::GetRevision,
                MessageType::Data(DataType::Revision),
            )
            .await;
            assert_eq!(
                Revision::from_bits(revision.object(0).unwrap()),
                Revision::IMPLEMENTED
            );
        }),
    );
}

/// 6.5.6, 6.4.4, Table 6.50: a source with a battery
/// (`SourceLink::set_battery`) answers Get_Battery_Cap and Get_Battery_Status
/// for it, counts it and an empty hot swappable slot in its SCEDB, and sends an
/// Alert with Battery Status Change when a battery goes into the slot (6.4.5).
/// Without a battery the same questions get Not_Supported.
#[test]
fn source_with_a_battery_6_5_6() {
    use ok_usbc_pd::battery::Battery;
    use ok_usbc_pd::message::blocks::{
        BatteryCapabilities, BatteryRef, SourceCapabilitiesExtended,
    };
    use ok_usbc_pd::message::objects::{Alert, BatteryStatus, ChargingStatus, alert};
    let battery = Battery {
        vid: 0xFFFF,
        pid: 0,
        design_capacity: Some(1000),
        last_full_charge_capacity: None,
        present_capacity: Some(900),
        charging: ChargingStatus::Idle,
    };
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            contract(&world, &mut sink, 1, fixed(1000)).await;
            while sink.hear_message(ms(200)).await.is_some() {}
            let get_cap = |sink: &SimSink<'_>, reference: u8| {
                Message::extended(
                    ExtendedType::GetBatteryCap,
                    SINK,
                    sink.revision,
                    &[reference],
                )
                .unwrap()
            };
            sink.send(get_cap(&sink, 0)).await.unwrap();
            expect(
                &mut sink,
                MessageType::Control(ControlType::NotSupported),
                ms(30),
            )
            .await;
            world.source.set_battery(BatteryRef(0), Some(battery));
            world.source.set_battery(BatteryRef(4), None);
            sink.send(get_cap(&sink, 0)).await.unwrap();
            let (caps, _) = expect(
                &mut sink,
                MessageType::Extended(ExtendedType::BatteryCapabilities),
                ms(30),
            )
            .await;
            let caps = BatteryCapabilities::parse(caps.extended_data().unwrap());
            assert_eq!(caps.design_capacity, 1000);
            assert_eq!(caps.last_full_charge_capacity, 0xFFFF);
            let get_status =
                Message::extended(ExtendedType::GetBatteryStatus, SINK, sink.revision, &[4])
                    .unwrap();
            sink.send(get_status).await.unwrap();
            let (status, _) = expect(
                &mut sink,
                MessageType::Data(DataType::BatteryStatus),
                ms(30),
            )
            .await;
            let status = BatteryStatus::from_bits(status.object(0).unwrap());
            assert!(!status.present && !status.invalid_battery_reference);
            sink.send(control(&sink, ControlType::GetSourceCapExtended))
                .await
                .unwrap();
            let (scedb, _) = expect(
                &mut sink,
                MessageType::Extended(ExtendedType::SourceCapabilitiesExtended),
                ms(30),
            )
            .await;
            let scedb = SourceCapabilitiesExtended::parse(scedb.extended_data().unwrap());
            assert_eq!(scedb.batteries, 0x11);
            // A battery goes into the hot swappable slot.
            world.source.set_battery(BatteryRef(4), Some(battery));
            let (alert_message, _) =
                expect(&mut sink, MessageType::Data(DataType::Alert), ms(50)).await;
            let alert_object = Alert::from_bits(alert_message.object(0).unwrap());
            assert_eq!(alert_object.type_of_alert, alert::BATTERY_STATUS_CHANGE);
            assert_eq!(alert_object.hot_swappable_batteries, 0b0001);
            assert_eq!(alert_object.fixed_batteries, 0);
        }),
    );
}

/// 9.2.7.1.2: a Not_Supported in Ready, here a late answer of the sink, is
/// told to downstream and gets no answer.
#[test]
fn not_supported_in_ready_is_not_answered_9_2_7_1_2() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            contract(&world, &mut sink, 1, fixed(1000)).await;
            while sink.hear_message(ms(200)).await.is_some() {}
            world.events();
            sink.send(control(&sink, ControlType::NotSupported))
                .await
                .unwrap();
            assert!(sink.hear_message(ms(100)).await.is_none());
            assert!(world.events().contains(&SourceEvent::NotSupportedReceived));
        }),
    );
}

#[test]
fn thermal_warning_sends_alert_then_derated_caps_4_1_5_3() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            world
                .path
                .with(|path| path.temperature = Some(DeciCelsius(300)));
            contract(&world, &mut sink, 1, fixed(1000)).await;
            while sink.hear_message(ms(200)).await.is_some() {}
            world
                .path
                .with(|path| path.temperature = Some(DeciCelsius(750)));
            let (alert, _) = expect(&mut sink, MessageType::Data(DataType::Alert), ms(500)).await;
            assert_eq!(alert.object(0).unwrap() >> 24, 1 << 4);
            let (caps, _) = expect(&mut sink, CAPS, ms(100)).await;
            let SourcePdo::Fixed(first) = pdos(&caps)[0] else {
                panic!()
            };
            assert_eq!(
                first.max_current,
                Milliamps(3000).min(POWER.thermal.derated_current)
            );
        }),
    );
}

/// 8.6.1.2.2: a source that can offer more than 3 A asks the cable with
/// Discover Identity on SOP' (VCONN on first) and limits its caps to the
/// cable's current: a 5 A cable lets the caps offer 5 A.
#[test]
fn e_marker_cable_rated_5a_lets_the_caps_offer_5a() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.cable.plug(Plug {
                wire: [CcLine::Cc1, CcLine::Cc1],
                e_marker: true,
            });
            // The sink end answers for the e-marker on SOP'.
            let request = loop {
                match sink.hear(ms(2000)).await {
                    Some(Heard::Message {
                        sop: Sop::SopPrime,
                        message,
                        ..
                    }) => break message,
                    Some(_) => {}
                    None => panic!("no Discover Identity on SOP'"),
                }
            };
            assert_eq!(
                request.message_type(),
                MessageType::Data(DataType::VendorDefined)
            );
            assert!(
                world.cable.vconn(sim::End::A).contains(&true),
                "VCONN on before SOP'"
            );
            let vdm = 0xFF00_0000 | 1 << 15 | 0b01 << 13 | 0b01 << 6 | 1;
            // ID Header: passive cable (product type 0b011); Cable VDO: 5 A.
            let objects = [vdm, 0b011 << 27, 0, 0, 0b10 << 5];
            let ack = Message::data(
                DataType::VendorDefined,
                ok_usbc_pd::message::header::Sender::CablePlug,
                SpecRevision::V3,
                &objects,
            )
            .unwrap();
            sink.transmit(Frame::Packet(ack.to_packet(Sop::SopPrime).unwrap()));
            let (caps, _) = expect(&mut sink, CAPS, ms(500)).await;
            let SourcePdo::Fixed(first) = pdos(&caps)[0] else {
                panic!()
            };
            assert_eq!(first.max_current, Milliamps(5000));
            assert!(
                world
                    .events()
                    .contains(&SourceEvent::CableDiscovered(Some(Milliamps(5000))))
            );
        }),
    );
}

/// 7.31.11.4: after the plug's BUSY to Discover Identity the source waits
/// tVDMBusy (50 ms) before it asks again.
#[test]
fn source_waits_t_vdm_busy_after_a_busy_plug_7_31_11_4() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.cable.plug(Plug {
                wire: [CcLine::Cc1, CcLine::Cc1],
                e_marker: true,
            });
            let next_request = async |sink: &mut SimSink<'_>| loop {
                match sink.hear(ms(2000)).await {
                    Some(Heard::Message {
                        sop: Sop::SopPrime,
                        message,
                        ..
                    }) => break message,
                    Some(_) => {}
                    None => panic!("no Discover Identity on SOP'"),
                }
            };
            next_request(&mut sink).await;
            let busy_vdm = 0xFF00_0000 | 1 << 15 | 0b01 << 13 | 0b11 << 6 | 1;
            let busy = Message::data(
                DataType::VendorDefined,
                ok_usbc_pd::message::header::Sender::CablePlug,
                SpecRevision::V3,
                &[busy_vdm],
            )
            .unwrap();
            sink.transmit(Frame::Packet(busy.to_packet(Sop::SopPrime).unwrap()));
            let busy_at = Instant::now();
            let again = next_request(&mut sink).await;
            assert!(again.is(DataType::VendorDefined), "{again:?}");
            assert!(Instant::now() - busy_at >= ms(50));
        }),
    );
}

#[test]
fn reject_without_a_contract_waits_for_new_caps_9_2_3_13() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    sink.revision = SpecRevision::V2;
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.cable.plug(PLUG);
            expect(&mut sink, CAPS, ms(2000)).await;
            // Position 6 does not exist for a PD 2.0 sink.
            sink.send(request(&sink, 6, fixed(1000))).await.unwrap();
            expect(&mut sink, REJECT, ms(50)).await;
            // No Hard Reset and no caps from the source: the sink's
            // SinkWaitCapTimer is what ends this (Table 7.9).
            assert_eq!(sink.hear(ms(1000)).await, None);
            assert_eq!(world.source.status().state, SourceState::WaitNewCaps);
            assert!(world.vbus().0.abs_diff(5000) < 300);
            // A new Request is still taken.
            sink.send(request(&sink, 2, fixed(1000))).await.unwrap();
            expect(&mut sink, ACCEPT, ms(50)).await;
            expect(&mut sink, PS_RDY, ms(500)).await;
        }),
    );
}

#[test]
fn no_response_timer_7_31_5_4_then_error_recovery() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(30),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.cable.plug(PLUG);
            expect(&mut sink, CAPS, ms(2000)).await;
            // No Request: the source's first Hard Reset. From then on the sink
            // is silent.
            sink.good_crc = false;
            let mut resets = Vec::new();
            let mut events = Vec::new();
            // Error Recovery drops Rp for a while (Type-C tErrorRecovery).
            let mut rp_dropped = false;
            while !rp_dropped {
                if sink.hear(ms(1)).await == Some(Heard::HardReset) {
                    resets.push(Instant::now());
                }
                events.extend(world.events());
                rp_dropped =
                    world.cable.termination(sim::End::A) == ok_usbc_pd::phy::Termination::Open;
            }
            // The first, then nHardResetCount more (Table 7.11), each after
            // tNoResponse (4.5-5.5 s) without a GoodCRC for the caps.
            assert_eq!(resets.len(), 3, "{resets:?}");
            for pair in resets.windows(2) {
                let gap = pair[1] - pair[0];
                assert!(gap >= ms(4500) && gap <= ms(5500 + 200), "{gap:?}");
            }
            // The sink was PD connected, so Error Recovery (9.2.3.3).
            assert!(events.contains(&SourceEvent::State(SourceState::ErrorRecovery)));
            let reasons: Vec<_> = events
                .iter()
                .filter_map(|event| match event {
                    SourceEvent::HardReset(reason) => Some(*reason),
                    _ => None,
                })
                .collect();
            assert_eq!(
                reasons,
                [
                    SourceHardResetReason::NoRequest,
                    SourceHardResetReason::NoResponse,
                    SourceHardResetReason::NoResponse
                ]
            );
        }),
    );
}

#[test]
fn hard_reset_counter_9_2_3_3_reset_by_the_caps_good_crc() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(20),
        drive(&mut port, &mut supervisor, &mut source, async {
            // A sink that acknowledges the caps but never asks: every Hard
            // Reset is followed by caps it acknowledges, so the counter never
            // runs up.
            world.cable.plug(PLUG);
            let mut resets = 0;
            let until = Instant::now() + Duration::from_secs(8);
            while Instant::now() < until {
                if sink.hear(until - Instant::now()).await == Some(Heard::HardReset) {
                    resets += 1;
                }
            }
            assert!(resets >= 5, "{resets}");
            assert!(
                !world
                    .events()
                    .contains(&SourceEvent::State(SourceState::ErrorRecovery))
            );
        }),
    );
}

#[test]
fn goto_min_is_deprecated_6_3_2() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            contract(&world, &mut sink, 1, fixed(1000)).await;
            while sink.hear_message(ms(200)).await.is_some() {}
            sink.send(control(&sink, ControlType::GotoMin))
                .await
                .unwrap();
            expect(
                &mut sink,
                MessageType::Control(ControlType::NotSupported),
                ms(50),
            )
            .await;
        }),
    );
}

#[test]
fn src_transition_table_7_9_from_a_fixed_pdo_into_pps() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            contract(&world, &mut sink, 1, fixed(1000)).await;
            while sink.hear_message(ms(200)).await.is_some() {}
            // 5 V fixed to 5.2 V PPS: another PDO, so tSrcTransition applies.
            let step = RequestedPower::Pps {
                voltage: Millivolts(5200),
                current: Milliamps(1000),
            };
            sink.send(request(&sink, 7, step)).await.unwrap();
            let (_, accept_at) = expect(&mut sink, ACCEPT, ms(50)).await;
            let (_, ready_at) = expect(&mut sink, PS_RDY, ms(500)).await;
            assert!(ready_at - accept_at >= ms(25), "{:?}", ready_at - accept_at);
            // Then within the APDO: PS_RDY within tPpsSrcTransSmall.
            let step = RequestedPower::Pps {
                voltage: Millivolts(5600),
                current: Milliamps(1000),
            };
            sink.send(request(&sink, 7, step)).await.unwrap();
            let (_, accept_at) = expect(&mut sink, ACCEPT, ms(50)).await;
            let (_, ready_at) = expect(&mut sink, PS_RDY, ms(500)).await;
            assert!(ready_at - accept_at <= ms(25), "{:?}", ready_at - accept_at);
        }),
    );
}

/// Table 6.19: the Operating Current for PD 3.x; a PD 2.0 sink's Maximum
/// Operating Current by its own revision.
#[test]
fn fixed_contract_limit_by_the_sink_revision() {
    for (revision, expected) in [(SpecRevision::V3, 1000), (SpecRevision::V2, 2500)] {
        let world = World::new();
        let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
        sink.revision = revision;
        let power = RequestedPower::Fixed {
            operating: Milliamps(1000),
            max_operating: Milliamps(2500),
        };
        run(
            Duration::from_secs(5),
            drive(&mut port, &mut supervisor, &mut source, async {
                contract(&world, &mut sink, 2, power).await;
                let telemetry = world.power.telemetry().unwrap();
                assert_eq!(telemetry.limit, POWER.fixed_limit(Milliamps(expected)));
                assert_eq!(
                    world.source.status().contract.unwrap().limit,
                    Milliamps(expected)
                );
            }),
        );
    }
}

/// Waits until the port has Rp at SinkTxNG: an AMS of ours is about to start.
async fn sink_tx_ng(world: &World, within: Duration) {
    let until = Instant::now() + within;
    while world.cable.termination(sim::End::A) != Termination::Rp(Rp::SinkTxNg) {
        assert!(
            Instant::now() < until,
            "no SinkTxNG by {:?}",
            Instant::now()
        );
        Timer::after(Duration::from_micros(200)).await;
    }
}

#[test]
fn sink_request_discards_our_query_7_3_no_soft_reset_in_a_contract_9_2_5_1() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            contract(&world, &mut sink, 2, fixed(1000)).await;
            // The first query waits tSinkTx after SinkTxNG; the sink's Request
            // comes inside it (Samsung, 2026-10-11).
            sink_tx_ng(&world, ms(50)).await;
            Timer::after(ms(5)).await;
            sink.send(request(&sink, 3, fixed(1000)))
                .await
                .expect("Request not acknowledged");
            expect(&mut sink, ACCEPT, ms(50)).await;
            expect(&mut sink, PS_RDY, ms(500)).await;
            // The query comes after the sink's AMS, asked again.
            let (identity, _) = expect(
                &mut sink,
                MessageType::Data(DataType::VendorDefined),
                ms(200),
            )
            .await;
            assert!(is(&identity, MessageType::Data(DataType::VendorDefined)));
            let logs: Vec<PortLog> = std::iter::from_fn(|| world.port.try_next_log()).collect();
            assert!(logs.contains(&PortLog::Discarded { sop: Sop::Sop }));
            assert!(
                !world
                    .events()
                    .contains(&SourceEvent::State(SourceState::SoftReset))
            );
            assert_eq!(
                world.source.status().contract.map(|c| c.voltage),
                Some(Millivolts(12000))
            );
        }),
    );
}

#[test]
fn sink_message_before_the_first_caps_is_a_protocol_error_9_2_5_1() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.cable.plug(PLUG);
            // No Explicit Contract: the caps wait tSinkTx, the sink talks
            // first.
            sink_tx_ng(&world, ms(2000)).await;
            sink.send(control(&sink, ControlType::GetSinkCap))
                .await
                .expect("not acknowledged");
            let (_, _) = expect(
                &mut sink,
                MessageType::Control(ControlType::SoftReset),
                ms(50),
            )
            .await;
            sink.send(control(&sink, ControlType::Accept))
                .await
                .expect("Accept not acknowledged");
            expect(&mut sink, CAPS, ms(100)).await;
        }),
    );
}

#[test]
fn sink_soft_reset_before_the_first_caps_is_answered_9_2_5_1() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.cable.plug(PLUG);
            sink_tx_ng(&world, ms(2000)).await;
            sink.send(control(&sink, ControlType::SoftReset))
                .await
                .expect("not acknowledged");
            expect(&mut sink, ACCEPT, ms(50)).await;
            expect(&mut sink, CAPS, ms(100)).await;
        }),
    );
}

/// The engine's own behaviour, not a rule of the spec: the Alert for Current
/// Limit comes after a hold of 250 ms; an unplug in that time ends Current
/// Limit, and no Alert and no Hard Reset follow.
#[test]
fn current_limit_alert_waits_out_an_unplug() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(10),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.path.with(|path| path.load = Some(20.0));
            let pps = RequestedPower::Pps {
                voltage: Millivolts(9000),
                current: Milliamps(2000),
            };
            contract(&world, &mut sink, 7, pps).await;
            while sink.hear_message(ms(200)).await.is_some() {}
            // 3 ohms pull 3 A against the 2 A limit: Current Limit, and its
            // Alert after the hold.
            world.path.with(|path| path.load = Some(3.0));
            let loaded = Instant::now();
            let (_, at) = expect(&mut sink, MessageType::Data(DataType::Alert), ms(1000)).await;
            assert!(at - loaded >= ms(250), "{:?}", at - loaded);
            while sink.hear_message(ms(100)).await.is_some() {}
            world.events();
            // Pulling the plug ends Current Limit first; the port's detach
            // check comes before the Alert would.
            world.path.with(|path| path.load = None);
            Timer::after(ms(20)).await;
            world.cable.unplug();
            Timer::after(ms(1000)).await;
            let events = world.events();
            assert!(
                !events.contains(&SourceEvent::State(SourceState::Alert)),
                "{events:?}"
            );
            assert!(
                !events
                    .iter()
                    .any(|event| matches!(event, SourceEvent::HardReset(_))),
                "{events:?}"
            );
            assert!(
                events.contains(&SourceEvent::State(SourceState::Detached)),
                "{events:?}"
            );
        }),
    );
}

/// The engine's own behaviour, not a rule of the spec: in Current Limit a
/// sink that sends a Request every 100 ms gets no Alert in between; the Alert
/// comes once the sink is quiet for the hold.
#[test]
fn current_limit_alert_waits_for_a_quiet_sink() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(10),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.path.with(|path| path.load = Some(20.0));
            let pps = |millivolts: u32| RequestedPower::Pps {
                voltage: Millivolts(millivolts),
                current: Milliamps(2000),
            };
            contract(&world, &mut sink, 7, pps(9000)).await;
            while sink.hear_message(ms(200)).await.is_some() {}
            // Current Limit, then a Request every 100 ms (the Samsung sent
            // one every 13 ms): no Alert in between.
            world.path.with(|path| path.load = Some(3.0));
            for step in 0..6 {
                Timer::after(ms(100)).await;
                sink.send(request(&sink, 7, pps(9000 + step * 20)))
                    .await
                    .expect("Request not acknowledged");
                expect(&mut sink, ACCEPT, ms(50)).await;
                expect(&mut sink, PS_RDY, ms(100)).await;
            }
            let quiet = Instant::now();
            let (_, at) = expect(&mut sink, MessageType::Data(DataType::Alert), ms(1000)).await;
            assert!(at - quiet >= ms(240), "{:?}", at - quiet);
        }),
    );
}

/// Found by the random tests of source against sink (2026-10-12): the
/// supervisor opens the switch (here overheated) while the engine still
/// sends caps to a sink that has not answered: no caps without VBUS
/// (tFirstSourceCap counts from vSafe5V); the engine waits to cool.
/// The engine's own behaviour, not a rule of the spec.
#[test]
fn no_caps_once_the_switch_opened() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(10),
        drive(&mut port, &mut supervisor, &mut source, async {
            world
                .path
                .with(|path| path.temperature = Some(DeciCelsius(300)));
            sink.good_crc = false;
            world.cable.plug(PLUG);
            expect(&mut sink, CAPS, ms(1000)).await;
            world
                .path
                .with(|path| path.temperature = Some(DeciCelsius(950)));
            // The supervisor reads the temperature within its interval.
            Timer::after(Duration::from_millis(1500)).await;
            assert!(world.vbus().0 < 800);
            assert_eq!(world.source.status().state, SourceState::Cooling);
            assert_eq!(sink.hear_message(ms(1000)).await, None);
        }),
    );
}

/// 4.1.5.3: after its overtemperature protection a source should go back to
/// USB Default Operation: a sink without PD gets vSafe5V back once the supply
/// has cooled down. The overheat's Fault is cleared with an Off before
/// vSafe5V.
#[test]
fn no_pd_sink_gets_vbus_back_after_an_overheat() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    sink.good_crc = false;
    run(
        Duration::from_secs(30),
        drive(&mut port, &mut supervisor, &mut source, async {
            world
                .path
                .with(|path| path.temperature = Some(DeciCelsius(300)));
            world.cable.plug(PLUG);
            while world.source.status().state != SourceState::NoPdSink {
                Timer::after(ms(100)).await;
            }
            world
                .path
                .with(|path| path.temperature = Some(DeciCelsius(950)));
            Timer::after(ms(1500)).await;
            assert!(world.vbus().0 < 800);
            world
                .path
                .with(|path| path.temperature = Some(DeciCelsius(300)));
            Timer::after(ms(1500)).await;
            assert!(world.vbus().0.abs_diff(5000) < 300, "{}", world.vbus().0);
        }),
    );
}

/// A fault the supervisor found while nothing was attached (VBUS with the
/// switch open) must not cost the next sink its session.
/// The engine's own behaviour, not a rule of the spec.
#[test]
fn supervisor_fault_from_the_idle_time_is_cleared_at_attach() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            Timer::after(ms(50)).await;
            world.path.with(|path| path.foreign_vbus = Some(3000.0));
            Timer::after(ms(300)).await;
            assert_eq!(world.power.telemetry().unwrap().state, PowerState::Fault);
            world.path.with(|path| path.foreign_vbus = None);
            Timer::after(ms(50)).await;
            contract(&world, &mut sink, 2, fixed(1000)).await;
            assert_eq!(
                world.source.status().contract.map(|c| c.voltage),
                Some(Millivolts(9000))
            );
            assert_eq!(world.power.telemetry().unwrap().state, PowerState::Ready);
        }),
    );
}

/// 6.1.3: Revision 1.0 is deprecated; a sink that claims it is spoken to in
/// 2.0, not in a revision nothing supports.
#[test]
fn revision_1_0_is_answered_in_2_0_6_1_3() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    sink.revision = SpecRevision::V1;
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.cable.plug(PLUG);
            expect(&mut sink, CAPS, ms(2000)).await;
            sink.send(request(&sink, 2, fixed(1000))).await.unwrap();
            let (accept, _) = expect(&mut sink, ACCEPT, ms(50)).await;
            assert_eq!(accept.header().spec_revision(), SpecRevision::V2);
            let (ps_rdy, _) = expect(&mut sink, PS_RDY, ms(500)).await;
            assert_eq!(ps_rdy.header().spec_revision(), SpecRevision::V2);
            Timer::after(ms(2)).await;
            assert_eq!(world.source.status().revision, Some(SpecRevision::V2));
        }),
    );
}

/// A Request instead of the answer to a query ends the query, not the whole
/// round: it is asked again once the new contract stands.
/// The engine's own behaviour, not a rule of the spec.
#[test]
fn query_is_asked_again_after_a_request_in_its_place() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            contract(&world, &mut sink, 1, fixed(1000)).await;
            let identity = MessageType::Data(DataType::VendorDefined);
            expect(&mut sink, identity, ms(200)).await;
            sink.send(request(&sink, 2, fixed(1000)))
                .await
                .expect("Request not acknowledged");
            expect(&mut sink, ACCEPT, ms(50)).await;
            expect(&mut sink, PS_RDY, ms(500)).await;
            expect(&mut sink, identity, ms(200)).await;
            let mut asked = vec![identity];
            while let Some(message) = sink.hear_message(ms(200)).await {
                asked.push(message.message_type());
            }
            assert_eq!(asked.len(), 6, "{asked:?}");
            assert!(world.source.status().device.queried);
        }),
    );
}

// EPR (7.30) and the cable plugs on SOP' and SOP'', against the scripted
// sink, which also answers for the cable's e-marker.

/// The supply of an EPR source: `POWER` with a maximum of 50 V.
const POWER_EPR: PowerConfig = PowerConfig {
    max_voltage: Millivolts(50000),
    ..POWER
};

/// A cable with an e-marker (Ra on the other line); the CC wire is CC1 at both
/// ends.
const E_MARKED: Plug = Plug {
    wire: [CcLine::Cc1, CcLine::Cc1],
    e_marker: true,
};

/// The type of the EPR_Mode message, which carries the entry and exit steps.
const EPR_MODE: MessageType = MessageType::Data(DataType::EprMode);
/// The type of the message that offers the EPR caps.
const EPR_CAPS: MessageType = MessageType::Extended(ExtendedType::EprSourceCapabilities);
/// How long a test waits for a frame while it looks for a Hard Reset.
const HARD_RESET_DEADLINE: Duration = Duration::from_millis(1500);

/// The config of an EPR source at 240 W (Table 3.5). It asks a sink nothing,
/// except for the cable status.
fn epr_config() -> SourceConfig {
    let mut config = config();
    config.fixed = [5000, 9000, 15000, 20000]
        .into_iter()
        .map(Millivolts)
        .collect();
    config.queries = Queries {
        identity: false,
        manufacturer: false,
        sink_capabilities: false,
        sink_capabilities_extended: false,
        battery: false,
        status: false,
        cable_status: true,
    };
    config
}

/// The EPR part of the source: 28, 36, 48 V at a PDP of 240 W.
fn source_epr() -> ok_usbc_pd::source::epr::SourceEpr {
    ok_usbc_pd::source::epr::SourceEpr {
        fixed: [28000, 36000, 48000].into_iter().map(Millivolts).collect(),
        pdp: 240,
    }
}

impl World {
    /// `parts` for an EPR source: the supply of `POWER_EPR` and the EPR part of
    /// `source_epr`.
    fn parts_epr(
        &self,
        config: SourceConfig,
    ) -> (
        SourcePort<'_>,
        Sup<'_>,
        Source<'_, NoopRawMutex>,
        SimSink<'_>,
    ) {
        let (phy_a, cc_a, phy_b, cc_b) = self.cable.ends();
        let (port, port_handle) =
            Port::new_source(&self.port, phy_a, cc_a, cc_a, cc_a, sim::PORT_CONFIG).unwrap();
        let part = self.path.part();
        let path = PowerPath {
            switch: part,
            discharge: part,
            converter: part,
            sense: part,
            thermal: part,
            watchdog: part,
        };
        let (supervisor, power_handle) =
            Supervisor::new(&self.power, path, Board, POWER_EPR, &[]).unwrap();
        let source = Source::new(&self.source, port_handle, power_handle, config)
            .unwrap()
            .with_epr(source_epr())
            .unwrap();
        (
            port,
            supervisor,
            source,
            SimSink::new(phy_b, cc_b, CcLine::Cc1),
        )
    }
}

/// Makes the scripted end answer Discover Identity on SOP' as the cable plug,
/// with these VDOs after the ID Header's product type.
async fn answer_cable(sink: &mut SimSink<'_>, product_type: u32, vdos: &[u32]) {
    loop {
        match sink.hear(ms(2000)).await {
            Some(Heard::Message {
                sop: Sop::SopPrime, ..
            }) => break,
            Some(_) => {}
            None => panic!("no Discover Identity on SOP'"),
        }
    }
    let vdm = 0xFF00_0000 | 1 << 15 | 0b01 << 13 | 0b01 << 6 | 1;
    let mut objects = vec![vdm, product_type << 27, 0, 0];
    objects.extend_from_slice(vdos);
    let ack = Message::data(
        DataType::VendorDefined,
        ok_usbc_pd::message::header::Sender::CablePlug,
        SpecRevision::V3,
        &objects,
    )
    .unwrap();
    sink.transmit(Frame::Packet(ack.to_packet(Sop::SopPrime).unwrap()));
}

/// A passive EPR cable: 50 V, 5 A, EPR Capable (Table 6.42).
fn epr_cable_vdo() -> u32 {
    0b11 << 9 | 0b10 << 5 | 1 << 17
}

/// An EPR_Mode message from the sink with the action and data of `mode`.
fn epr_mode(sink: &SimSink<'_>, mode: ok_usbc_pd::message::objects::EprMode) -> Message {
    mode.message(SINK, sink.revision).unwrap()
}

/// Fetches the rest of a chunked message the source sends, asking for chunk by
/// chunk (6.5.1). Returns the data of the whole message.
async fn fetch(sink: &mut SimSink<'_>, first: Message) -> Vec<u8> {
    let mut chunks = ok_usbc_pd::message::extended::Chunks::start(&first).expect("chunk 0");
    while let Some(number) = chunks.wanted() {
        let MessageType::Extended(kind) = first.message_type() else {
            unreachable!()
        };
        sink.send(Message::chunk_request(kind, number, SINK, sink.revision).unwrap())
            .await
            .expect("chunk request not acknowledged");
        let chunk = sink.hear_message(ms(30)).await.expect("no chunk");
        chunks.add(&chunk).unwrap();
    }
    chunks.data().to_vec()
}

/// Plugs in with an EPR cable and goes through the entry of 7.30.1: a 20 V
/// SPR contract with EPR Capable in the RDO, EPR_Mode Enter, Enter
/// Acknowledged and Succeeded, then the EPR caps. Returns the EPR caps' data
/// block.
async fn enter_epr(world: &World, sink: &mut SimSink<'_>, rdo_flags: u32) -> Vec<u8> {
    world.cable.plug(E_MARKED);
    answer_cable(sink, 0b011, &[epr_cable_vdo()]).await;
    let (caps, _) = expect(sink, CAPS, ms(2000)).await;
    let SourcePdo::Fixed(first) = pdos(&caps)[0] else {
        panic!()
    };
    // Table 6.8: EPR Capable in the vSafe5V PDO.
    assert!(first.epr_capable);
    let rdo = Request::new(4, fixed(3000), Request::NO_USB_SUSPEND | rdo_flags);
    sink.send(Message::data(DataType::Request, SINK, sink.revision, &[rdo.bits()]).unwrap())
        .await
        .unwrap();
    expect(sink, ACCEPT, ms(50)).await;
    expect(sink, PS_RDY, ms(500)).await;
    Timer::after(ms(20)).await;
    sink.send(epr_mode(
        sink,
        ok_usbc_pd::message::objects::EprMode::enter(140),
    ))
    .await
    .unwrap();
    let (ack, _) = expect(sink, EPR_MODE, ms(30)).await;
    assert_eq!(
        ack.epr_mode().unwrap().action,
        ok_usbc_pd::message::objects::EprModeAction::EnterAcknowledged
    );
    let (succeeded, at) = expect(sink, EPR_MODE, ms(500)).await;
    let mode = succeeded.epr_mode().unwrap();
    assert_eq!(
        mode.action,
        ok_usbc_pd::message::objects::EprModeAction::EnterSucceeded,
        "{mode:?}"
    );
    // tFirstSourceCap (7.30.1): the EPR caps within 250 ms.
    let (first, caps_at) = expect(sink, EPR_CAPS, ms(250)).await;
    assert!(caps_at - at <= ms(250));
    fetch(sink, first).await
}

/// An EPR_Request from the sink: an RDO for `position` with `power`, and
/// `copy` as the PDO copy.
fn epr_request(
    sink: &SimSink<'_>,
    position: u8,
    power: RequestedPower,
    copy: SourcePdo,
) -> Message {
    let rdo = Request::new(position, power, Request::EPR_CAPABLE);
    Message::epr_request_message(&rdo, copy, SINK, sink.revision).unwrap()
}

/// 7.30.1, 6.5.18: the EPR caps carry the SPR ones, zeros to position 7,
/// then 28, 36, 48 V and EPR AVS (Figure 6.8); an EPR_Request for 48 V is
/// accepted and VBUS goes to 48 V within tSrcReady EPR (Table 4.6).
#[test]
fn epr_entry_caps_and_48v_7_30_1() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts_epr(epr_config());
    run(
        Duration::from_secs(6),
        drive(&mut port, &mut supervisor, &mut source, async {
            let data = enter_epr(&world, &mut sink, Request::EPR_CAPABLE).await;
            assert_eq!(data.len(), 44);
            let pdos = ok_usbc_pd::message::blocks::epr_source_pdos(&data);
            assert_eq!(pdos[6], None);
            let epr: Vec<SourcePdo> = pdos[7..].iter().map(|pdo| pdo.unwrap()).collect();
            assert!(matches!(epr[3], SourcePdo::EprAvs(_)));
            sink.send(epr_request(&sink, 10, fixed(5000), epr[2]))
                .await
                .unwrap();
            let (_, accept_at) = expect(&mut sink, ACCEPT, ms(50)).await;
            let (_, ready_at) = expect(&mut sink, PS_RDY, ms(900)).await;
            assert!(
                ready_at - accept_at <= ms(35 + 720),
                "{:?}",
                ready_at - accept_at
            );
            Timer::after(ms(5)).await;
            let vbus = world.vbus();
            assert!(vbus.0.abs_diff(48000) < 1500, "{vbus:?}");
            let status = world.source.status();
            assert!(status.epr);
            assert_eq!(status.contract.unwrap().voltage, Millivolts(48000));
        }),
    );
}

/// 7.30.5 and 9.2.3.9: a Request in EPR Mode is a Hard Reset.
#[test]
fn request_in_epr_mode_is_a_hard_reset_7_30_5() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts_epr(epr_config());
    run(
        Duration::from_secs(6),
        drive(&mut port, &mut supervisor, &mut source, async {
            enter_epr(&world, &mut sink, Request::EPR_CAPABLE).await;
            sink.send(request(&sink, 1, fixed(1000))).await.unwrap();
            loop {
                match sink.hear(HARD_RESET_DEADLINE).await {
                    Some(Heard::HardReset) => break,
                    Some(_) => {}
                    None => panic!("no Hard Reset"),
                }
            }
            assert!(world.events().contains(&SourceEvent::HardReset(
                SourceHardResetReason::RequestInEprMode
            )));
        }),
    );
}

/// 7.30.7.3: the PDO copy of an EPR_Request has to be the advertised one.
#[test]
fn epr_request_with_another_pdo_is_a_hard_reset_7_30_7_3() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts_epr(epr_config());
    run(
        Duration::from_secs(6),
        drive(&mut port, &mut supervisor, &mut source, async {
            let data = enter_epr(&world, &mut sink, Request::EPR_CAPABLE).await;
            let pdos = ok_usbc_pd::message::blocks::epr_source_pdos(&data);
            let SourcePdo::Fixed(mut copy) = pdos[9].unwrap() else {
                panic!()
            };
            copy.max_current = Milliamps(4000);
            sink.send(epr_request(&sink, 10, fixed(4000), SourcePdo::Fixed(copy)))
                .await
                .unwrap();
            loop {
                match sink.hear(ms(100)).await {
                    Some(Heard::HardReset) => break,
                    Some(Heard::Message { message, .. }) => {
                        assert!(!is(&message, ACCEPT), "accepted");
                    }
                    Some(_) => {}
                    None => panic!("no Hard Reset"),
                }
            }
            assert!(world.events().contains(&SourceEvent::HardReset(
                SourceHardResetReason::EprPdoMismatch
            )));
        }),
    );
}

/// 7.31.18.3: in EPR Mode a sink that says nothing for tSourceEPRKeepAlive
/// (750-1000 ms) gets a Hard Reset; one that sends EPR_Keep_Alive gets
/// EPR_Keep_Alive_Ack (7.30.6) and keeps its contract.
#[test]
fn source_epr_keep_alive_timer_7_31_18_3() {
    use ok_usbc_pd::message::blocks::{ExtendedControl, ExtendedControlType};
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts_epr(epr_config());
    run(
        Duration::from_secs(10),
        drive(&mut port, &mut supervisor, &mut source, async {
            let data = enter_epr(&world, &mut sink, Request::EPR_CAPABLE).await;
            let pdos = ok_usbc_pd::message::blocks::epr_source_pdos(&data);
            sink.send(epr_request(&sink, 8, fixed(3000), pdos[7].unwrap()))
                .await
                .unwrap();
            expect(&mut sink, ACCEPT, ms(50)).await;
            expect(&mut sink, PS_RDY, ms(900)).await;
            for _ in 0..8 {
                Timer::after(ms(400)).await;
                let keep_alive = ExtendedControl::new(ExtendedControlType::EprKeepAlive);
                sink.send(keep_alive.message(SINK, sink.revision).unwrap())
                    .await
                    .unwrap();
                let ack = sink.hear_message(ms(30)).await.expect("no Ack");
                assert!(
                    ack.is_extended_control(ExtendedControlType::EprKeepAliveAck),
                    "{ack:?}"
                );
            }
            assert_eq!(world.source.status().state, SourceState::Ready);
            let quiet = Instant::now();
            loop {
                match sink.hear(ms(1500)).await {
                    Some(Heard::HardReset) => break,
                    Some(_) => {}
                    None => panic!("no Hard Reset"),
                }
            }
            let after = quiet.elapsed();
            assert!(after >= ms(750) && after <= ms(1000 + 5), "{after:?}");
            assert!(
                world
                    .events()
                    .contains(&SourceEvent::HardReset(SourceHardResetReason::EprKeepAlive))
            );
        }),
    );
}

/// 7.30.1 step 2a: without EPR Capable in the last RDO, Enter Failed with
/// Data 0x03 (Table 6.28), and the SPR contract stands.
#[test]
fn enter_without_epr_capable_rdo_fails_03h_7_30_1() {
    use ok_usbc_pd::message::objects::{EprEnterFailure, EprMode, EprModeAction};
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts_epr(epr_config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.cable.plug(E_MARKED);
            answer_cable(&mut sink, 0b011, &[epr_cable_vdo()]).await;
            expect(&mut sink, CAPS, ms(2000)).await;
            sink.send(request(&sink, 4, fixed(3000))).await.unwrap();
            expect(&mut sink, ACCEPT, ms(50)).await;
            expect(&mut sink, PS_RDY, ms(500)).await;
            Timer::after(ms(20)).await;
            sink.send(epr_mode(&sink, EprMode::enter(140)))
                .await
                .unwrap();
            let (failed, _) = expect(&mut sink, EPR_MODE, ms(30)).await;
            let mode = failed.epr_mode().unwrap();
            assert_eq!(mode.action, EprModeAction::EnterFailed);
            assert_eq!(mode.data, 0x03);
            assert_eq!(mode.failure(), Some(EprEnterFailure::RdoNotEprCapable));
            Timer::after(ms(100)).await;
            let status = world.source.status();
            assert!(!status.epr);
            assert_eq!(status.contract.unwrap().voltage, Millivolts(20000));
        }),
    );
}

/// 7.30.1 step 6: a cable that is not EPR Capable gets Enter Failed, Data
/// 0x01, after Enter Acknowledged.
#[test]
fn enter_with_a_20v_cable_fails_01h_7_30_1() {
    use ok_usbc_pd::message::objects::{EprMode, EprModeAction};
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts_epr(epr_config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.cable.plug(E_MARKED);
            // 20 V, 5 A, not EPR Capable.
            answer_cable(&mut sink, 0b011, &[0b10 << 5]).await;
            expect(&mut sink, CAPS, ms(2000)).await;
            let rdo = Request::new(4, fixed(3000), Request::EPR_CAPABLE);
            sink.send(
                Message::data(DataType::Request, SINK, sink.revision, &[rdo.bits()]).unwrap(),
            )
            .await
            .unwrap();
            expect(&mut sink, ACCEPT, ms(50)).await;
            expect(&mut sink, PS_RDY, ms(500)).await;
            Timer::after(ms(20)).await;
            sink.send(epr_mode(&sink, EprMode::enter(140)))
                .await
                .unwrap();
            let (ack, _) = expect(&mut sink, EPR_MODE, ms(30)).await;
            assert_eq!(
                ack.epr_mode().unwrap().action,
                EprModeAction::EnterAcknowledged
            );
            let (failed, _) = expect(&mut sink, EPR_MODE, ms(500)).await;
            let mode = failed.epr_mode().unwrap();
            assert_eq!((mode.action, mode.data), (EprModeAction::EnterFailed, 0x01));
        }),
    );
}

/// 7.30.7.1: the sink's EPR Mode Exit in an SPR contract (an EPR_Request
/// for the 20 V SPR PDO) is followed by Source_Capabilities; in an EPR
/// contract it is a Hard Reset (7.30.7.3).
#[test]
fn epr_mode_exit_7_30_7() {
    use ok_usbc_pd::message::objects::{EprMode, EprModeAction};
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts_epr(epr_config());
    run(
        Duration::from_secs(12),
        drive(&mut port, &mut supervisor, &mut source, async {
            let data = enter_epr(&world, &mut sink, Request::EPR_CAPABLE).await;
            let pdos = ok_usbc_pd::message::blocks::epr_source_pdos(&data);
            sink.send(epr_request(&sink, 4, fixed(3000), pdos[3].unwrap()))
                .await
                .unwrap();
            expect(&mut sink, ACCEPT, ms(50)).await;
            expect(&mut sink, PS_RDY, ms(900)).await;
            Timer::after(ms(20)).await;
            sink.send(epr_mode(&sink, EprMode::action(EprModeAction::Exit)))
                .await
                .unwrap();
            let (_, _) = expect(&mut sink, CAPS, ms(250)).await;
            sink.send(request(&sink, 4, fixed(3000))).await.unwrap();
            expect(&mut sink, ACCEPT, ms(50)).await;
            expect(&mut sink, PS_RDY, ms(500)).await;
            Timer::after(ms(5)).await;
            assert!(!world.source.status().epr);
            assert!(world.events().contains(&SourceEvent::EprExited));
        }),
    );
    // The same Exit in a 28 V EPR contract.
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts_epr(epr_config());
    run(
        Duration::from_secs(12),
        drive(&mut port, &mut supervisor, &mut source, async {
            let data = enter_epr(&world, &mut sink, Request::EPR_CAPABLE).await;
            let pdos = ok_usbc_pd::message::blocks::epr_source_pdos(&data);
            sink.send(epr_request(&sink, 8, fixed(3000), pdos[7].unwrap()))
                .await
                .unwrap();
            expect(&mut sink, ACCEPT, ms(50)).await;
            expect(&mut sink, PS_RDY, ms(900)).await;
            Timer::after(ms(20)).await;
            sink.send(epr_mode(&sink, EprMode::action(EprModeAction::Exit)))
                .await
                .unwrap();
            loop {
                match sink.hear(ms(200)).await {
                    Some(Heard::HardReset) => break,
                    Some(_) => {}
                    None => panic!("no Hard Reset"),
                }
            }
            assert!(world.events().contains(&SourceEvent::HardReset(
                SourceHardResetReason::EprExitInEprContract
            )));
        }),
    );
}

/// 9.2.3.6: Get_Source_Cap in EPR Mode gets the SPR caps and
/// EPR_Get_Source_Cap in SPR Mode the EPR ones, both without a negotiation
/// (PE_SRC_Give_Source_Cap): no Request follows and no Hard Reset either.
#[test]
fn caps_of_the_other_mode_are_information_9_2_3_6() {
    use ok_usbc_pd::message::blocks::{ExtendedControl, ExtendedControlType};
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts_epr(epr_config());
    run(
        Duration::from_secs(6),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.cable.plug(E_MARKED);
            answer_cable(&mut sink, 0b011, &[epr_cable_vdo()]).await;
            expect(&mut sink, CAPS, ms(2000)).await;
            sink.send(request(&sink, 1, fixed(1000))).await.unwrap();
            expect(&mut sink, ACCEPT, ms(50)).await;
            expect(&mut sink, PS_RDY, ms(500)).await;
            Timer::after(ms(20)).await;
            let get = ExtendedControl::new(ExtendedControlType::EprGetSourceCap);
            sink.send(get.message(SINK, sink.revision).unwrap())
                .await
                .unwrap();
            let (first, _) = expect(&mut sink, EPR_CAPS, ms(30)).await;
            assert_eq!(fetch(&mut sink, first).await.len(), 44);
            // No Request: the source waits in Ready, no Hard Reset.
            assert_eq!(sink.hear_message(ms(1000)).await, None);
            assert_eq!(world.source.status().state, SourceState::Ready);
            assert!(!world.source.status().epr);
        }),
    );
}

/// 9.2.5.1: the sink asks for the EPR caps in SPR Mode, then sends another
/// message instead of the chunk request after chunk 0: it broke its own AMS,
/// a Protocol Error, and the source sends Soft_Reset.
#[test]
fn caps_of_the_other_mode_broken_off_are_a_soft_reset_9_2_5_1() {
    use ok_usbc_pd::message::blocks::{ExtendedControl, ExtendedControlType};
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts_epr(epr_config());
    run(
        Duration::from_secs(6),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.cable.plug(E_MARKED);
            answer_cable(&mut sink, 0b011, &[epr_cable_vdo()]).await;
            expect(&mut sink, CAPS, ms(2000)).await;
            sink.send(request(&sink, 1, fixed(1000))).await.unwrap();
            expect(&mut sink, ACCEPT, ms(50)).await;
            expect(&mut sink, PS_RDY, ms(500)).await;
            Timer::after(ms(20)).await;
            let get = ExtendedControl::new(ExtendedControlType::EprGetSourceCap);
            sink.send(get.message(SINK, sink.revision).unwrap())
                .await
                .unwrap();
            expect(&mut sink, EPR_CAPS, ms(30)).await;
            sink.send(control(&sink, ControlType::GetStatus))
                .await
                .unwrap();
            let (soft_reset, _) = expect(
                &mut sink,
                MessageType::Control(ControlType::SoftReset),
                ms(50),
            )
            .await;
            assert!(soft_reset.is(ControlType::SoftReset));
        }),
    );
}

/// 6.4.12.3.9, 6.5.2: an active cable with a SOP'' controller (Tables 6.43,
/// 6.44) is asked Get_Status on SOP' and SOP''; a plug in Thermal Shutdown
/// (Table 6.52) cuts the caps to 3 A.
#[test]
fn active_cable_status_on_sop_prime_and_double_prime_6_5_3() {
    use ok_usbc_pd::message::blocks::CableStatus;
    let world = World::new();
    let mut config = config();
    config.queries = epr_config().queries;
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config);
    run(
        Duration::from_secs(8),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.cable.plug(E_MARKED);
            // VDO1: 5 A, VBUS through the cable, a SOP'' controller, both
            // ends active; VDO2: 80 C maximum.
            let vdo1 = 0b011 << 21 | 0b11 << 11 | 0b10 << 5 | 1 << 4 | 1 << 3 | 0b010;
            let vdo2 = 80 << 24 | 90 << 16;
            answer_cable(&mut sink, 0b100, &[vdo1, vdo2]).await;
            expect(&mut sink, CAPS, ms(2000)).await;
            sink.send(request(&sink, 1, fixed(1000))).await.unwrap();
            expect(&mut sink, ACCEPT, ms(50)).await;
            expect(&mut sink, PS_RDY, ms(500)).await;
            let cable = world.source.status().cable_plug.unwrap();
            assert!(cable.active && cable.sop_double_prime);
            assert_eq!(cable.max_operating_temperature, Some(80));
            let mut asked = Vec::new();
            for (sop, status) in [
                (
                    Sop::SopPrime,
                    CableStatus {
                        internal_temp: 40,
                        thermal_shutdown: false,
                    },
                ),
                (
                    Sop::SopDoublePrime,
                    CableStatus {
                        internal_temp: 85,
                        thermal_shutdown: true,
                    },
                ),
            ] {
                let message = loop {
                    match sink.hear(ms(500)).await {
                        Some(Heard::Message {
                            sop: from, message, ..
                        }) if from == sop => break message,
                        Some(_) => {}
                        None => panic!("no Get_Status on {sop:?}"),
                    }
                };
                assert!(message.is(ControlType::GetStatus), "{message:?}");
                asked.push(sop);
                let answer = Message::extended(
                    ExtendedType::Status,
                    ok_usbc_pd::message::header::Sender::CablePlug,
                    SpecRevision::V3,
                    &status.bytes(),
                )
                .unwrap();
                sink.transmit(Frame::Packet(answer.to_packet(sop).unwrap()));
            }
            let (caps, _) = expect(&mut sink, CAPS, ms(500)).await;
            let SourcePdo::Fixed(first) = pdos(&caps)[0] else {
                panic!()
            };
            assert_eq!(first.max_current, Milliamps(3000));
            let status = world.source.status();
            assert!(status.cable_hot);
            assert_eq!(status.cable_temperature, Some(85));
            assert!(world.events().contains(&SourceEvent::CableHot(true)));
        }),
    );
}

// VCONN Swap (7.13, 9.2.21) with the source as the responder.

/// Whether the source drives VCONN on its end of the cable.
fn vconn_on(world: &World) -> bool {
    world.cable.vconn(sim::End::A).contains(&true)
}

/// 9.2.21.3, 9.2.21.5, 9.2.21.6: as the VCONN source the source accepts,
/// waits for the sink's PS_RDY and then turns VCONN off.
#[test]
fn vconn_swap_hands_vconn_to_the_sink_9_2_21() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(epr_config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.cable.plug(E_MARKED);
            answer_cable(&mut sink, 0b011, &[epr_cable_vdo()]).await;
            expect(&mut sink, CAPS, ms(2000)).await;
            sink.send(request(&sink, 1, fixed(1000))).await.unwrap();
            expect(&mut sink, ACCEPT, ms(50)).await;
            expect(&mut sink, PS_RDY, ms(500)).await;
            Timer::after(ms(20)).await;
            assert!(vconn_on(&world) && world.source.status().vconn_source);
            sink.send(control(&sink, ControlType::VconnSwap))
                .await
                .unwrap();
            expect(&mut sink, ACCEPT, ms(30)).await;
            Timer::after(ms(20)).await;
            // The sink took VCONN on; ours stays on until its PS_RDY.
            assert!(vconn_on(&world));
            sink.send(control(&sink, ControlType::PsRdy)).await.unwrap();
            // tVconnSourceOff: off within 25 ms.
            Timer::after(ms(25)).await;
            assert!(!vconn_on(&world));
            assert!(!world.source.status().vconn_source);
            assert!(world.events().contains(&SourceEvent::VconnSwapped {
                vconn_source: false
            }));
        }),
    );
}

/// 9.2.21.5: no PS_RDY within tVconnSourceTimeout (100-200 ms) of the
/// Accept is a Hard Reset.
#[test]
fn vconn_swap_without_ps_rdy_is_a_hard_reset_9_2_21_5() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(epr_config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.cable.plug(E_MARKED);
            answer_cable(&mut sink, 0b011, &[epr_cable_vdo()]).await;
            expect(&mut sink, CAPS, ms(2000)).await;
            sink.send(request(&sink, 1, fixed(1000))).await.unwrap();
            expect(&mut sink, ACCEPT, ms(50)).await;
            expect(&mut sink, PS_RDY, ms(500)).await;
            Timer::after(ms(20)).await;
            sink.send(control(&sink, ControlType::VconnSwap))
                .await
                .unwrap();
            let (_, accepted) = expect(&mut sink, ACCEPT, ms(30)).await;
            loop {
                match sink.hear(ms(300)).await {
                    Some(Heard::HardReset) => break,
                    Some(_) => {}
                    None => panic!("no Hard Reset"),
                }
            }
            let after = accepted.elapsed();
            assert!(after >= ms(100) && after <= ms(200 + 5), "{after:?}");
            assert!(world.events().contains(&SourceEvent::HardReset(
                SourceHardResetReason::VconnSwapNoPsRdy
            )));
        }),
    );
}

/// 9.2.21.7, 9.2.21.8: not the VCONN source after giving VCONN to the
/// sink, the source takes it back on the sink's next VCONN_Swap: Accept,
/// VCONN on, PS_RDY within tVconnSourceOn (50 ms). Without Ra nobody
/// supplies VCONN and the swap is rejected (7.13).
#[test]
fn vconn_swap_takes_vconn_9_2_21_7() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(epr_config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.cable.plug(E_MARKED);
            answer_cable(&mut sink, 0b011, &[epr_cable_vdo()]).await;
            expect(&mut sink, CAPS, ms(2000)).await;
            sink.send(request(&sink, 1, fixed(1000))).await.unwrap();
            expect(&mut sink, ACCEPT, ms(50)).await;
            expect(&mut sink, PS_RDY, ms(500)).await;
            Timer::after(ms(20)).await;
            sink.send(control(&sink, ControlType::VconnSwap))
                .await
                .unwrap();
            expect(&mut sink, ACCEPT, ms(30)).await;
            sink.send(control(&sink, ControlType::PsRdy)).await.unwrap();
            Timer::after(ms(30)).await;
            assert!(!vconn_on(&world) && !world.source.status().vconn_source);
            sink.send(control(&sink, ControlType::VconnSwap))
                .await
                .unwrap();
            let (_, accepted) = expect(&mut sink, ACCEPT, ms(30)).await;
            let (_, ready) = expect(&mut sink, PS_RDY, ms(50)).await;
            assert!(ready - accepted <= ms(50));
            assert!(vconn_on(&world));
            Timer::after(ms(5)).await;
            assert!(world.source.status().vconn_source);
        }),
    );
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(epr_config());
    run(
        Duration::from_secs(5),
        drive(&mut port, &mut supervisor, &mut source, async {
            contract(&world, &mut sink, 1, fixed(1000)).await;
            sink.send(control(&sink, ControlType::VconnSwap))
                .await
                .unwrap();
            expect(&mut sink, REJECT, ms(30)).await;
            assert!(!vconn_on(&world));
        }),
    );
}

/// 9.2.21.4: a source whose board cannot supply VCONN (`NoVconn`) rejects
/// the VCONN_Swap.
#[test]
fn vconn_swap_without_vconn_is_rejected_9_2_21_4() {
    use ok_usbc_pd::phy::NoVconn;
    let world = World::new();
    let (phy_a, cc_a, phy_b, cc_b) = world.cable.ends();
    let (mut port, port_handle): (
        Port<'_, NoopRawMutex, SimPhy<'_>, SimCc<'_>, SimCc<'_>, NoVconn>,
        _,
    ) = Port::new_source(&world.port, phy_a, cc_a, cc_a, NoVconn, sim::PORT_CONFIG).unwrap();
    let part = world.path.part();
    let path = PowerPath {
        switch: part,
        discharge: part,
        converter: part,
        sense: part,
        thermal: part,
        watchdog: part,
    };
    let (mut supervisor, power_handle): (Sup<'_>, _) =
        Supervisor::new(&world.power, path, Board, POWER, &[]).unwrap();
    let mut source = Source::new(&world.source, port_handle, power_handle, epr_config()).unwrap();
    let mut sink = SimSink::new(phy_b, cc_b, CcLine::Cc1);
    run(Duration::from_secs(5), async {
        let body = async {
            contract(&world, &mut sink, 1, fixed(1000)).await;
            sink.send(control(&sink, ControlType::VconnSwap))
                .await
                .unwrap();
            expect(&mut sink, REJECT, ms(30)).await;
            Timer::after(ms(5)).await;
            assert_eq!(world.source.status().state, SourceState::Ready);
        };
        match select4(port.run(), supervisor.run(), source.run(), body).await {
            Either4::Fourth(()) => {}
            Either4::First(never) | Either4::Second(never) | Either4::Third(never) => never,
        }
    });
}

/// 8.6.1.2.1: after a VCONN Swap that gave us VCONN, the plugs get a Soft
/// Reset on SOP' (and SOP'' with a far plug) before the next Get_Status.
#[test]
fn soft_reset_of_the_plugs_after_taking_vconn_8_6_1_2_1() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(epr_config());
    run(
        Duration::from_secs(16),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.cable.plug(E_MARKED);
            // An active cable with a far plug.
            let vdo1 = 0b011 << 21 | 0b11 << 11 | 0b10 << 5 | 1 << 4 | 1 << 3 | 0b010;
            answer_cable(&mut sink, 0b100, &[vdo1, 80 << 24 | 90 << 16]).await;
            expect(&mut sink, CAPS, ms(2000)).await;
            sink.send(request(&sink, 1, fixed(1000))).await.unwrap();
            expect(&mut sink, ACCEPT, ms(50)).await;
            expect(&mut sink, PS_RDY, ms(500)).await;
            // The first Get_Status round, unanswered.
            Timer::after(ms(300)).await;
            // VCONN to the sink and back.
            sink.send(control(&sink, ControlType::VconnSwap))
                .await
                .unwrap();
            expect(&mut sink, ACCEPT, ms(30)).await;
            sink.send(control(&sink, ControlType::PsRdy)).await.unwrap();
            Timer::after(ms(30)).await;
            sink.send(control(&sink, ControlType::VconnSwap))
                .await
                .unwrap();
            expect(&mut sink, ACCEPT, ms(30)).await;
            expect(&mut sink, PS_RDY, ms(50)).await;
            let mut cable_messages = Vec::new();
            while cable_messages.len() < 3 {
                match sink.hear(Duration::from_secs(11)).await {
                    Some(Heard::Message { sop, message, .. }) if sop != Sop::Sop => {
                        cable_messages.push((sop, message.message_type()));
                        if message.is(ControlType::SoftReset) {
                            let accept = Message::control(
                                ControlType::Accept,
                                ok_usbc_pd::message::header::Sender::CablePlug,
                                SpecRevision::V3,
                            )
                            .unwrap();
                            sink.transmit(Frame::Packet(accept.to_packet(sop).unwrap()));
                        }
                    }
                    Some(_) => {}
                    None => panic!("no cable message: {cable_messages:?}"),
                }
            }
            let soft_reset = MessageType::Control(ControlType::SoftReset);
            assert_eq!(
                cable_messages,
                [
                    (Sop::SopPrime, soft_reset),
                    (Sop::SopDoublePrime, soft_reset),
                    (Sop::SopPrime, MessageType::Control(ControlType::GetStatus)),
                ]
            );
        }),
    );
}

// VCONN Swap as the initiator (9.2.21.1), in the EPR entry (7.30.1 step 5).

/// The sink takes VCONN before the cable was known: the attach's Discover
/// Identity goes unanswered, then the sink's VCONN_Swap is accepted.
/// Returns when the swap ended: the GoodCRC of the sink's PS_RDY.
async fn sink_takes_vconn_cable_unknown(world: &World, sink: &mut SimSink<'_>) -> Instant {
    world.cable.plug(E_MARKED);
    // The Discover Identity on SOP' gets no answer.
    let (caps, _) = next_on(sink, Sop::Sop, ms(2000)).await;
    assert!(is(&caps, CAPS), "{caps:?}");
    let SourcePdo::Fixed(first) = pdos(&caps)[0] else {
        panic!()
    };
    assert!(first.epr_capable);
    let rdo = Request::new(4, fixed(3000), Request::EPR_CAPABLE);
    sink.send(Message::data(DataType::Request, SINK, sink.revision, &[rdo.bits()]).unwrap())
        .await
        .unwrap();
    expect(sink, ACCEPT, ms(50)).await;
    expect(sink, PS_RDY, ms(500)).await;
    Timer::after(ms(20)).await;
    sink.send(control(sink, ControlType::VconnSwap))
        .await
        .unwrap();
    expect(sink, ACCEPT, ms(30)).await;
    sink.send(control(sink, ControlType::PsRdy)).await.unwrap();
    let released = Instant::now();
    Timer::after(ms(30)).await;
    assert!(!world.source.status().vconn_source);
    assert!(world.source.status().cable_plug.is_none());
    released
}

/// The next message of the source on this SOP*.
async fn next_on(sink: &mut SimSink<'_>, sop: Sop, timeout: Duration) -> (Message, Instant) {
    let deadline = Instant::now() + timeout;
    loop {
        let left = deadline
            .checked_duration_since(Instant::now())
            .unwrap_or_else(|| panic!("nothing on {sop:?}"));
        if let Some(Heard::Message {
            sop: from,
            message,
            at,
        }) = sink.hear(left).await
            && from == sop
        {
            return (message, at);
        }
    }
}

/// 7.30.1 step 5, 9.2.26.3.1.2: an unknown cable and VCONN at the sink: the
/// source sends VCONN_Swap after Enter Acknowledged, tVconnSwapDelayDFP
/// after it gave VCONN away (7.31.4.5); on Accept VCONN on, PS_RDY, a Soft
/// Reset of the plug (8.6.1.2.1), Discover Identity, Enter Succeeded.
#[test]
fn epr_entry_takes_vconn_to_discover_the_cable_7_30_1_step_5() {
    use ok_usbc_pd::message::objects::{EprMode, EprModeAction};
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts_epr(epr_config());
    run(
        Duration::from_secs(6),
        drive(&mut port, &mut supervisor, &mut source, async {
            let released = sink_takes_vconn_cable_unknown(&world, &mut sink).await;
            sink.send(epr_mode(&sink, EprMode::enter(140)))
                .await
                .unwrap();
            let (ack, _) = expect(&mut sink, EPR_MODE, ms(30)).await;
            assert_eq!(
                ack.epr_mode().unwrap().action,
                EprModeAction::EnterAcknowledged
            );
            let (swap, at) = expect(
                &mut sink,
                MessageType::Control(ControlType::VconnSwap),
                ms(150),
            )
            .await;
            assert!(swap.is(ControlType::VconnSwap));
            assert!(at - released >= ms(100), "{:?}", at - released);
            sink.send(control(&sink, ControlType::Accept))
                .await
                .unwrap();
            let (_, ready_at) = expect(&mut sink, PS_RDY, ms(50)).await;
            assert!(vconn_on(&world));
            assert!(ready_at - at <= ms(80));
            let (soft_reset, _) = next_on(&mut sink, Sop::SopPrime, ms(100)).await;
            assert!(soft_reset.is(ControlType::SoftReset), "{soft_reset:?}");
            let accept = Message::control(
                ControlType::Accept,
                ok_usbc_pd::message::header::Sender::CablePlug,
                SpecRevision::V3,
            )
            .unwrap();
            sink.transmit(Frame::Packet(accept.to_packet(Sop::SopPrime).unwrap()));
            let (discover, _) = next_on(&mut sink, Sop::SopPrime, ms(100)).await;
            assert!(discover.is(DataType::VendorDefined), "{discover:?}");
            let vdm = 0xFF00_0000 | 1 << 15 | 0b01 << 13 | 0b01 << 6 | 1;
            let ack = Message::data(
                DataType::VendorDefined,
                ok_usbc_pd::message::header::Sender::CablePlug,
                SpecRevision::V3,
                &[vdm, 0b011 << 27, 0, 0, epr_cable_vdo()],
            )
            .unwrap();
            // The plug's second message since its Soft Reset (7.32.3).
            let mut ack = ack;
            ack.set_message_id(1);
            sink.transmit(Frame::Packet(ack.to_packet(Sop::SopPrime).unwrap()));
            let (succeeded, _) = expect(&mut sink, EPR_MODE, ms(200)).await;
            assert_eq!(
                succeeded.epr_mode().unwrap().action,
                EprModeAction::EnterSucceeded,
                "{:?} {:?}",
                succeeded.epr_mode(),
                world.source.status().cable_plug
            );
            Timer::after(ms(5)).await;
            assert!(world.source.status().vconn_source);
        }),
    );
}

/// 7.30.1 step 5, 9.2.3.10: Hard Reset Signaling from the sink in the
/// GoodCRC window of the Discover Identity the entry sends to an unknown
/// cable is the sink's Hard Reset: no Enter Failed follows, the engine runs
/// PE_SRC_Hard_Reset_Received and VBUS goes down.
#[test]
fn hard_reset_during_the_entry_cable_discovery_9_2_3_10() {
    use ok_usbc_pd::message::objects::{EprMode, EprModeAction};
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts_epr(epr_config());
    run(
        Duration::from_secs(6),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.cable.plug(E_MARKED);
            // The Discover Identity on SOP' at the attach gets no answer.
            let (caps, _) = next_on(&mut sink, Sop::Sop, ms(2000)).await;
            assert!(is(&caps, CAPS), "{caps:?}");
            let rdo = Request::new(4, fixed(3000), Request::EPR_CAPABLE);
            sink.send(
                Message::data(DataType::Request, SINK, sink.revision, &[rdo.bits()]).unwrap(),
            )
            .await
            .unwrap();
            expect(&mut sink, ACCEPT, ms(50)).await;
            expect(&mut sink, PS_RDY, ms(500)).await;
            Timer::after(ms(20)).await;
            assert!(world.source.status().vconn_source);
            assert!(world.source.status().cable_plug.is_none());
            sink.send(epr_mode(&sink, EprMode::enter(140)))
                .await
                .unwrap();
            let (ack, _) = expect(&mut sink, EPR_MODE, ms(30)).await;
            assert_eq!(
                ack.epr_mode().unwrap().action,
                EprModeAction::EnterAcknowledged
            );
            sink.good_crc = false;
            next_on(&mut sink, Sop::SopPrime, ms(100)).await;
            sink.transmit(Frame::Reset(ok_usbc_pd::codec::frame::Reset::Hard));
            let reset_at = Instant::now();
            while Instant::now() < reset_at + ms(100) {
                if let Some(Heard::Message { sop, message, .. }) = sink.hear(ms(5)).await {
                    panic!("{sop:?} {message:?} after the Hard Reset");
                }
            }
            assert!(
                world
                    .events()
                    .contains(&SourceEvent::State(SourceState::HardReset {
                        by_sink: true
                    })),
                "no Hard Reset state"
            );
            assert!(world.vbus() < Millivolts(800), "VBUS {:?}", world.vbus());
        }),
    );
}

/// 9.2.21.1, 9.2.26.3.1.3: the sink rejects the VCONN_Swap: Enter Failed,
/// "Source failed to become VCONN Source" (0x02).
#[test]
fn epr_entry_vconn_swap_rejected_fails_02h() {
    use ok_usbc_pd::message::objects::{EprMode, EprModeAction};
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts_epr(epr_config());
    run(
        Duration::from_secs(6),
        drive(&mut port, &mut supervisor, &mut source, async {
            sink_takes_vconn_cable_unknown(&world, &mut sink).await;
            sink.send(epr_mode(&sink, EprMode::enter(140)))
                .await
                .unwrap();
            expect(&mut sink, EPR_MODE, ms(30)).await;
            expect(
                &mut sink,
                MessageType::Control(ControlType::VconnSwap),
                ms(150),
            )
            .await;
            sink.send(control(&sink, ControlType::Reject))
                .await
                .unwrap();
            let (failed, _) = expect(&mut sink, EPR_MODE, ms(50)).await;
            let mode = failed.epr_mode().unwrap();
            assert_eq!((mode.action, mode.data), (EprModeAction::EnterFailed, 0x02));
            assert!(!vconn_on(&world));
        }),
    );
}

/// 9.2.21.9: Not_Supported to our VCONN_Swap: PE_VCS_Force_VCONN is a
/// "May" this source does not take while the sink supplies VCONN: Enter
/// Failed 0x02, VCONN stays the sink's. Without Ra no VCONN_Swap is sent at
/// all: no e-marker to find.
#[test]
fn epr_entry_vconn_swap_not_supported_fails_02h_9_2_21_9() {
    use ok_usbc_pd::message::objects::{EprMode, EprModeAction};
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts_epr(epr_config());
    run(
        Duration::from_secs(6),
        drive(&mut port, &mut supervisor, &mut source, async {
            sink_takes_vconn_cable_unknown(&world, &mut sink).await;
            sink.send(epr_mode(&sink, EprMode::enter(140)))
                .await
                .unwrap();
            expect(&mut sink, EPR_MODE, ms(30)).await;
            expect(
                &mut sink,
                MessageType::Control(ControlType::VconnSwap),
                ms(150),
            )
            .await;
            sink.send(control(&sink, ControlType::NotSupported))
                .await
                .unwrap();
            let (failed, _) = expect(&mut sink, EPR_MODE, ms(50)).await;
            let mode = failed.epr_mode().unwrap();
            assert_eq!((mode.action, mode.data), (EprModeAction::EnterFailed, 0x02));
            assert!(!vconn_on(&world));
        }),
    );
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts_epr(epr_config());
    run(
        Duration::from_secs(6),
        drive(&mut port, &mut supervisor, &mut source, async {
            world.cable.plug(PLUG);
            expect(&mut sink, CAPS, ms(2000)).await;
            let rdo = Request::new(4, fixed(3000), Request::EPR_CAPABLE);
            sink.send(
                Message::data(DataType::Request, SINK, sink.revision, &[rdo.bits()]).unwrap(),
            )
            .await
            .unwrap();
            expect(&mut sink, ACCEPT, ms(50)).await;
            expect(&mut sink, PS_RDY, ms(500)).await;
            Timer::after(ms(20)).await;
            sink.send(epr_mode(&sink, EprMode::enter(140)))
                .await
                .unwrap();
            expect(&mut sink, EPR_MODE, ms(30)).await;
            let (failed, _) = expect(&mut sink, EPR_MODE, ms(100)).await;
            let mode = failed.epr_mode().unwrap();
            assert_eq!((mode.action, mode.data), (EprModeAction::EnterFailed, 0x01));
        }),
    );
}

/// The engine's heartbeat (`SourceLink::heartbeat`) moves at least once a
/// second while no sink is attached and in a contract, also while the engine
/// waits for answers the sink never gives, so a watchdog can watch the engine
/// with a `max_age` of 2 s.
/// The engine's own behaviour, not a rule of the spec.
#[test]
fn heartbeat_moves_while_detached_and_in_a_contract() {
    let world = World::new();
    let (mut port, mut supervisor, mut source, mut sink) = world.parts(config());
    run(
        Duration::from_secs(10),
        drive(&mut port, &mut supervisor, &mut source, async {
            for _ in 0..3 {
                let before = world.source.heartbeat().count();
                Timer::after(ms(1100)).await;
                assert_ne!(world.source.heartbeat().count(), before, "detached");
            }
            // The engine then asks the sink about itself; this sink never
            // answers.
            contract(&world, &mut sink, 1, fixed(3000)).await;
            for _ in 0..3 {
                let before = world.source.heartbeat().count();
                Timer::after(ms(1100)).await;
                assert_ne!(world.source.heartbeat().count(), before, "in a contract");
            }
        }),
    );
}
