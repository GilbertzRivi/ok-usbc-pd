//! The lib against itself, for the tests of a source and a sink together:
//! the source engine with its port and supervisor on the simulated power
//! path at one end of the virtual cable, the sink engine with its port at
//! the other. VBUS goes from the power path onto the cable, and the sink's
//! load follows what its engine allows.

use embassy_futures::select::{Either, Either3, Either4, select, select3, select4};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_time::{Duration, Instant, Timer};
use ok_usbc_pd::message::pdo::{EprAvsSink, FastRoleSwap, FixedSink, PpsSink, SinkPdo};
use ok_usbc_pd::message::vdm::Identity;
use ok_usbc_pd::phy::CcLine;
use ok_usbc_pd::port::{Port, PortLink, SinkPortConfig};
use ok_usbc_pd::power::{PowerConfig, PowerLink, PowerPath, Supervisor, ThermalConfig, Tolerance};
use ok_usbc_pd::sim::{self, Cable, Plug, SimCc, SimPhy};
use ok_usbc_pd::sink::epr::SinkEpr;
use ok_usbc_pd::sink::{
    Sink, SinkConfig, SinkDraw, SinkEvent, SinkLink, SinkPdp, SinkPower, SinkState, Want,
};
use ok_usbc_pd::source::epr::SourceEpr;
use ok_usbc_pd::source::{
    PpsRange, Queries, Source, SourceConfig, SourceEvent, SourceLink, SourceState,
};
use ok_usbc_pd::units::{DeciCelsius, Milliamps, Millivolts, Milliwatts};

use super::emarker::EMarker;
use super::power::{Board, Part, PowerSim};
use super::run;

/// The port of the source end, on the simulated PHY and CC lines.
type SourcePort<'a> = Port<'a, NoopRawMutex, SimPhy<'a>, SimCc<'a>, SimCc<'a>, SimCc<'a>>;
/// The port of the sink end, on the simulated PHY and CC lines.
type SinkPort<'a> = Port<'a, NoopRawMutex, SimPhy<'a>, SimCc<'a>, SimCc<'a>, SimCc<'a>>;
/// The supervisor with all six parts on one `PowerSim`.
type Sup<'a> =
    Supervisor<'a, NoopRawMutex, Part<'a>, Part<'a>, Part<'a>, Part<'a>, Part<'a>, Part<'a>>;

pub fn ms(millis: u64) -> Duration {
    Duration::from_millis(millis)
}

/// A cable without an e-marker: the CC wire is CC1 at end A and CC2 at end B.
pub const PLUG: Plug = Plug {
    wire: [CcLine::Cc1, CcLine::Cc2],
    e_marker: false,
};

/// The supply of the pair tests: 1.3 to 21 V, up to 5.5 A, 5 V and 1 A idle.
pub const POWER: PowerConfig = PowerConfig {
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

/// A cable with an e-marker: VCONN goes on, an `EMarker` answers.
pub const E_MARKED: Plug = Plug {
    wire: [CcLine::Cc1, CcLine::Cc2],
    e_marker: true,
};

/// The supply of an EPR source: up to 48 V (Table 3.5).
pub const POWER_EPR: PowerConfig = PowerConfig {
    max_voltage: Millivolts(50000),
    ..POWER
};

/// An EPR source's SPR part (3.2.4 item 5, 3.2.5.3): 5, 9, 15, 20 V at
/// 5 A, SPR AVS, the 20 V Prog PPS, 100 W.
pub fn epr_source_config() -> SourceConfig {
    let mut config = source_config();
    config.fixed = [5000, 9000, 15000, 20000]
        .into_iter()
        .map(Millivolts)
        .collect();
    config
}

/// EPR as Table 3.5 has it for `pdp`.
pub fn source_epr(pdp: u32) -> SourceEpr {
    let fixed: &[u32] = match pdp {
        ..=140 => &[28000],
        141..=180 => &[28000, 36000],
        _ => &[28000, 36000, 48000],
    };
    SourceEpr {
        fixed: fixed.iter().copied().map(Millivolts).collect(),
        pdp,
    }
}

/// A 240 W sink: 28, 36, 48 V at 5 A and EPR AVS 15-48 V.
pub fn sink_epr() -> SinkEpr {
    let fixed = |voltage| {
        SinkPdo::Fixed(FixedSink {
            voltage: Millivolts(voltage),
            max_current: Milliamps(5000),
            dual_role_power: false,
            higher_capability: false,
            unconstrained_power: false,
            usb_communications_capable: false,
            dual_role_data: false,
            fast_role_swap: FastRoleSwap::NotSupported,
        })
    };
    SinkEpr {
        pdos: heapless::Vec::from_slice(&[
            fixed(28000),
            fixed(36000),
            fixed(48000),
            SinkPdo::EprAvs(EprAvsSink {
                min_voltage: Millivolts(15000),
                max_voltage: Millivolts(48000),
                max_power: Milliwatts(240_000),
            }),
        ])
        .unwrap(),
        pdp: SinkPdp {
            minimum: 15,
            operational: 140,
            maximum: 240,
        },
    }
}

/// What a pair test runs beyond `both_ends`: EPR on either end, an
/// e-marker, the supply.
pub struct Setup<'w> {
    /// The source engine's config; `source_config()` in `Setup::new`.
    pub source: SourceConfig,
    /// The source's EPR part. It is `None` for a source without EPR.
    pub source_epr: Option<SourceEpr>,
    /// The sink's EPR part. It is `None` for a sink without EPR.
    pub sink_epr: Option<SinkEpr>,
    /// The sink port's config; `sim::SINK_PORT_CONFIG` in `Setup::new`.
    pub sink_port: SinkPortConfig,
    /// The supply's config; `POWER` in `Setup::new`.
    pub power: PowerConfig,
    /// The cable's e-marker. It is `None` for a cable without one.
    pub emarker: Option<EMarker<'w>>,
}

impl Setup<'_> {
    /// The setup of `both_ends`: the default of every field, no EPR, no
    /// e-marker.
    pub fn new() -> Self {
        Setup {
            source: source_config(),
            source_epr: None,
            sink_epr: None,
            sink_port: sim::SINK_PORT_CONFIG,
            power: POWER,
            emarker: None,
        }
    }
}

/// A source of 100 W: 5, 9, 12, 15, 20 V at 5 A, AVS and PPS from 5 to 21 V.
pub fn source_config() -> SourceConfig {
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
        first_caps_delay: ms(150),
        queries: Queries::ALL,
    }
}

/// A sink that asks for `want`: Fixed 5, 9, 20 V at 3 A and PPS from 5 to 21 V
/// at 3 A; only the 5 V PDO has the Higher Capability bit.
pub fn sink_config(want: Want) -> SinkConfig {
    let fixed = |voltage, current| {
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
    };
    SinkConfig {
        pdos: heapless::Vec::from_slice(&[
            fixed(5000, 3000),
            fixed(9000, 3000),
            fixed(20000, 3000),
            SinkPdo::Pps(PpsSink {
                min_voltage: Millivolts(5000),
                max_voltage: Millivolts(21000),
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
            bcd_device: 0x0200,
        },
        fw_version: 2,
        hw_version: 2,
        manufacturer: heapless::Vec::from_slice(b"ok-usbc-pd sink").unwrap(),
        pdp: SinkPdp {
            minimum: 5,
            operational: 45,
            maximum: 60,
        },
    }
}

/// The sink's load on the power path: what its engine allows, at 80 %.
pub struct Load<'a>(&'a PowerSim);

impl SinkPower for Load<'_> {
    async fn set(&mut self, draw: SinkDraw) {
        let ohms = match draw {
            SinkDraw::Standby => None,
            SinkDraw::TypeC(_) => Some(5000.0 / 400.0),
            SinkDraw::Contract { voltage, current } => {
                Some(f64::from(voltage.0) / (f64::from(current.0) * 0.8))
            }
        };
        self.0.with(|path| path.load = ohms);
    }
}

/// Everything the two ends and the supervisor share: the cable, the links of
/// the engines and the power path.
pub struct World {
    pub cable: Cable,
    pub source_port: PortLink<NoopRawMutex>,
    pub sink_port: PortLink<NoopRawMutex>,
    pub power: PowerLink<NoopRawMutex>,
    pub source: SourceLink<NoopRawMutex>,
    pub sink: SinkLink<NoopRawMutex>,
    pub path: PowerSim,
    /// Whether `sink_events_peek_failed` has seen an EPR entry failure so far.
    seen_failed: std::cell::Cell<bool>,
}

impl World {
    pub fn new() -> Self {
        World {
            cable: Cable::new(),
            source_port: PortLink::new(),
            sink_port: PortLink::new(),
            power: PowerLink::new(),
            source: SourceLink::new(),
            sink: SinkLink::new(),
            path: PowerSim::new(),
            seen_failed: std::cell::Cell::new(false),
        }
    }

    /// The VBUS voltage on the power path.
    pub fn vbus(&self) -> Millivolts {
        self.path.with(|path| Millivolts(path.vbus as u32))
    }

    /// Takes the source's queued events.
    pub fn source_events(&self) -> Vec<SourceEvent> {
        std::iter::from_fn(|| self.source.try_next_event()).collect()
    }

    /// Takes the sink's queued events.
    pub fn sink_events(&self) -> Vec<SinkEvent> {
        std::iter::from_fn(|| self.sink.try_next_event()).collect()
    }

    /// Tells whether the sink has reported an EPR entry failure since the
    /// world began. It takes the sink's queued events and remembers the
    /// failure in `seen_failed`.
    pub fn sink_events_peek_failed(&self) -> bool {
        let events = self.sink_events();
        let failed = events
            .iter()
            .any(|event| matches!(event, SinkEvent::EprEntryFailed(_)));
        self.seen_failed.set(self.seen_failed.get() || failed);
        self.seen_failed.get()
    }

    /// Polls every 5 ms until `done` holds. Panics with "no `what`" if it does
    /// not hold within `limit`.
    pub async fn until(&self, what: &str, limit: Duration, done: impl Fn(&World) -> bool) {
        let deadline = Instant::now() + limit;
        while !done(self) {
            assert!(
                Instant::now() < deadline,
                "no {what} by {:?}",
                Instant::now()
            );
            Timer::after(ms(5)).await;
        }
    }

    /// Waits up to 2 s until both engines are Ready and the sink has a
    /// contract.
    pub async fn contract(&self) {
        self.until("contract", Duration::from_secs(2), |w| {
            w.source.status().state == SourceState::Ready
                && w.sink.status().state == SinkState::Ready
                && w.sink.status().contract.is_some()
        })
        .await;
    }
}

/// Both ends, the supervisor, VBUS onto the cable every millisecond, and the
/// test body, until the body is done.
pub fn both_ends<'w>(
    world: &'w World,
    want: Want,
    limit: Duration,
    body: impl AsyncFnOnce(&'w World),
) {
    both_ends_with(
        world,
        want,
        limit,
        source_config(),
        sim::SINK_PORT_CONFIG,
        body,
    );
}

/// `both_ends` with the source config and the sink port config given.
pub fn both_ends_with<'w>(
    world: &'w World,
    want: Want,
    limit: Duration,
    source: SourceConfig,
    sink_port: SinkPortConfig,
    body: impl AsyncFnOnce(&'w World),
) {
    let setup = Setup {
        source,
        sink_port,
        ..Setup::new()
    };
    both_ends_setup(world, want, limit, setup, body);
}

/// `both_ends` with a full `Setup`.
pub fn both_ends_setup<'w>(
    world: &'w World,
    want: Want,
    limit: Duration,
    setup: Setup<'w>,
    body: impl AsyncFnOnce(&'w World),
) {
    let Setup {
        source,
        source_epr,
        sink_epr,
        sink_port,
        power,
        mut emarker,
    } = setup;
    let (phy_a, cc_a, phy_b, cc_b) = world.cable.ends();
    let (mut source_port, source_handle): (SourcePort, _) = Port::new_source(
        &world.source_port,
        phy_a,
        cc_a,
        cc_a,
        cc_a,
        sim::PORT_CONFIG,
    )
    .unwrap();
    let (mut sink_port, sink_handle): (SinkPort, _) =
        Port::new_sink(&world.sink_port, phy_b, cc_b, cc_b, cc_b, sink_port).unwrap();
    let part = world.path.part();
    let path = PowerPath {
        switch: part,
        discharge: part,
        converter: part,
        sense: part,
        thermal: part,
        watchdog: part,
    };
    let (mut supervisor, power_handle): (Sup, _) =
        Supervisor::new(&world.power, path, Board, power, &[]).unwrap();
    let mut source = Source::new(&world.source, source_handle, power_handle, source).unwrap();
    if let Some(epr) = source_epr {
        source = source.with_epr(epr).unwrap();
    }
    let mut sink = Sink::new(
        &world.sink,
        sink_handle,
        Load(&world.path),
        sink_config(want),
    )
    .unwrap();
    if let Some(epr) = sink_epr {
        sink = sink.with_epr(epr).unwrap();
    }
    let wire = async {
        let plug = async {
            match &mut emarker {
                Some(emarker) => emarker.run().await,
                None => core::future::pending().await,
            }
        };
        let vbus = async {
            loop {
                world.cable.set_vbus(world.vbus());
                Timer::after(ms(1)).await;
            }
        };
        match select(plug, vbus).await {
            Either::First(n) | Either::Second(n) => n,
        }
    };
    run(limit, async {
        let source_side = select3(source_port.run(), supervisor.run(), source.run());
        let sink_side = select(sink_port.run(), sink.run());
        match select4(source_side, sink_side, wire, body(world)).await {
            Either4::Fourth(()) => {}
            Either4::First(Either3::First(n) | Either3::Second(n) | Either3::Third(n)) => n,
            Either4::Second(Either::First(n) | Either::Second(n)) => n,
            Either4::Third(n) => n,
        }
    });
}

/// Asserts that neither engine reported a Hard Reset or went to Soft Reset.
/// It takes the queued events of both.
pub fn no_resets(world: &World) {
    let source = world.source_events();
    assert!(
        !source
            .iter()
            .any(|e| matches!(e, SourceEvent::HardReset(_))),
        "{source:?}"
    );
    assert!(!source.contains(&SourceEvent::State(SourceState::SoftReset)));
    let sink = world.sink_events();
    assert!(
        !sink.iter().any(|e| matches!(e, SinkEvent::HardReset(_))),
        "{sink:?}"
    );
    assert!(!sink.contains(&SinkEvent::State(SinkState::SoftReset)));
}
