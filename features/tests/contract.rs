//! The source engine against the sink engine on the virtual cable, in a build
//! without `raw`: the port's GoodCRC path and the decoder as firmware has
//! them, the sink without `sink-cable` and both engines without
//! `experimental-epr` unless this crate's features turn them on. The crate's
//! own behaviour, not a rule of the spec: the rules are checked by the tests
//! of the crate, with every feature.

#[path = "../../tests/harness/clock.rs"]
mod clock;

use clock::run;
use embassy_futures::select::{Either5, select5};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_time::{Duration, Timer};
use ok_usbc_pd::message::pdo::{FastRoleSwap, FixedSink, SinkPdo};
use ok_usbc_pd::message::vdm::Identity;
use ok_usbc_pd::phy::{CcLine, NoVconn};
use ok_usbc_pd::port::{Port, PortLink};
use ok_usbc_pd::power::{
    FakePower, NoThermal, NoWatchdog, PowerConfig, PowerLink, PowerPath, Supervisor,
    ThermalConfig, Tolerance,
};
use ok_usbc_pd::sim::{self, Cable, Plug};
use ok_usbc_pd::sink::{
    Sink, SinkConfig, SinkDraw, SinkEvent, SinkLink, SinkPdp, SinkPower, SinkQuery, SinkState,
    Want,
};
use ok_usbc_pd::source::{Queries, Source, SourceConfig, SourceLink, SourceState};
use ok_usbc_pd::units::{DeciCelsius, Milliamps, Millivolts};

/// The supervisor's configuration, with a 3 A limit.
const POWER: PowerConfig = PowerConfig {
    min_voltage: Millivolts(3300),
    max_voltage: Millivolts(21000),
    max_current: Milliamps(3000),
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
        derated_current: Milliamps(2000),
    },
};

/// A product without a USB VID.
const NO_VID: Identity = Identity {
    vid: 0xFFFF,
    pid: 0,
    xid: 0,
    bcd_device: 0x0100,
};

/// The source: Fixed 5 V and 9 V at 3 A, 27 W.
fn source_config() -> SourceConfig {
    SourceConfig {
        fixed: [5000, 9000].into_iter().map(Millivolts).collect(),
        max_current: Milliamps(3000),
        avs: false,
        unconstrained_power: true,
        pps: None,
        pdp: 27,
        identity: NO_VID,
        fw_version: 1,
        hw_version: 1,
        manufacturer: heapless::Vec::new(),
        first_caps_delay: Duration::from_millis(150),
        queries: Queries::ALL,
    }
}

/// A Fixed PDO of the sink; only the 5 V one has Higher Capability.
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

/// The sink: Fixed 5 V and 9 V at 3 A, it wants 9 V at 2 A.
fn sink_config() -> SinkConfig {
    SinkConfig {
        pdos: heapless::Vec::from_slice(&[fixed_sink(5000, 3000), fixed_sink(9000, 3000)])
            .unwrap(),
        want: Want::Fixed {
            voltage: Millivolts(9000),
            current: Milliamps(2000),
        },
        usb_communications_capable: false,
        no_usb_suspend: true,
        identity: NO_VID,
        fw_version: 1,
        hw_version: 1,
        manufacturer: heapless::Vec::new(),
        pdp: SinkPdp {
            minimum: 5,
            operational: 18,
            maximum: 27,
        },
    }
}

/// A load that takes whatever the engine allows.
struct Load;

impl SinkPower for Load {
    async fn set(&mut self, _draw: SinkDraw) {}
}

/// The two engines reach a 9 V contract over the cable, the sink asks the
/// source for its Status, and every query of the source is answered.
#[test]
fn source_and_sink_agree_on_9_v() {
    let cable = Cable::new();
    let (source_port_link, sink_port_link) = (PortLink::new(), PortLink::new());
    let power_link = PowerLink::<NoopRawMutex>::new();
    let source_link = SourceLink::<NoopRawMutex>::new();
    let sink_link = SinkLink::<NoopRawMutex>::new();
    let nothing = FakePower::new();
    let (phy_a, cc_a, phy_b, cc_b) = cable.ends();
    let (mut source_port, source_handle) =
        Port::new_source(&source_port_link, phy_a, cc_a, cc_a, cc_a, sim::PORT_CONFIG).unwrap();
    let (mut sink_port, sink_handle) =
        Port::new_sink(&sink_port_link, phy_b, cc_b, cc_b, NoVconn, sim::SINK_PORT_CONFIG)
            .unwrap();
    let path = PowerPath {
        switch: nothing.part(),
        discharge: nothing.part(),
        converter: nothing.part(),
        sense: nothing.part(),
        thermal: NoThermal,
        watchdog: NoWatchdog,
    };
    let (mut supervisor, power_handle) =
        Supervisor::new(&power_link, path, nothing.part(), POWER, &[]).unwrap();
    let mut source =
        Source::new(&source_link, source_handle, power_handle, source_config()).unwrap();
    let mut sink = Sink::new(&sink_link, sink_handle, Load, sink_config()).unwrap();

    let body = async {
        // FakePower does not drive the cable: vSafe5V is put on it here.
        cable.set_vbus(Millivolts(5000));
        cable.plug(Plug {
            wire: [CcLine::Cc1, CcLine::Cc1],
            e_marker: false,
        });
        while sink_link.status().contract.is_none() {
            Timer::after(Duration::from_millis(10)).await;
        }
        let contract = sink_link.status().contract.unwrap();
        assert_eq!(contract.voltage, Millivolts(9000));
        while !source_link.status().device.queried {
            Timer::after(Duration::from_millis(10)).await;
        }
        sink_link.ask(SinkQuery::Status);
        loop {
            match sink_link.try_next_event() {
                Some(SinkEvent::Answered(SinkQuery::Status)) => break,
                Some(SinkEvent::NotAnswered(query)) => panic!("{query:?} not answered"),
                Some(_) => {}
                None => Timer::after(Duration::from_millis(10)).await,
            }
        }
        assert!(sink_link.status().source.status.is_some());
        assert_eq!(source_link.status().state, SourceState::Ready);
        assert_eq!(sink_link.status().state, SinkState::Ready);
    };
    run(Duration::from_secs(10), async {
        match select5(
            source_port.run(),
            sink_port.run(),
            supervisor.run(),
            async { embassy_futures::join::join(source.run(), sink.run()).await.0 },
            body,
        )
        .await
        {
            Either5::Fifth(()) => {}
            Either5::First(never)
            | Either5::Second(never)
            | Either5::Third(never)
            | Either5::Fourth(never) => never,
        }
    });
}
