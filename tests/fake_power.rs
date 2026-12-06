//! `FakePower`: the supervisor and the engine run without a power stage,
//! and a sink gets its contract with nothing switched.

#[cfg(feature = "defmt")]
mod defmt_host;

mod harness;

use embassy_futures::select::{Either4, select4};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_time::Duration;
use harness::run;
use harness::sink::{Heard, SINK, SimSink};
use ok_usbc_pd::message::Message;
use ok_usbc_pd::message::header::{ControlType, DataType, MessageType, SpecRevision};
use ok_usbc_pd::message::rdo::{Request, RequestedPower};
use ok_usbc_pd::message::vdm::Identity;
use ok_usbc_pd::phy::CcLine;
use ok_usbc_pd::port::{Port, PortLink};
use ok_usbc_pd::power::{
    FakePower, NoThermal, NoWatchdog, PowerConfig, PowerLink, PowerPath, PowerState, Supervisor,
    ThermalConfig, Tolerance,
};
use ok_usbc_pd::sim::{self, Cable, Plug};
use ok_usbc_pd::source::{Queries, Source, SourceConfig, SourceLink, SourceState};
use ok_usbc_pd::units::{DeciCelsius, Milliamps, Millivolts};

/// The supervisor's configuration. Its 3 A limit is the `max_current` of
/// `config`.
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

/// A source configuration of two Fixed PDOs, 5 V and 9 V at 3 A, and no APDO.
/// The PDP, 27 W, is 9 V x 3 A.
fn config() -> SourceConfig {
    SourceConfig {
        fixed: [5000, 9000].into_iter().map(Millivolts).collect(),
        max_current: Milliamps(3000),
        avs: false,
        unconstrained_power: true,
        pps: None,
        pdp: 27,
        identity: Identity {
            vid: 0xFFFF,
            pid: 0,
            xid: 0,
            bcd_device: 0x0100,
        },
        fw_version: 1,
        hw_version: 1,
        manufacturer: heapless::Vec::new(),
        first_caps_delay: Duration::from_millis(150),
        queries: Queries::ALL,
    }
}

/// Whether `heard` is a received message of type `kind`.
fn is(heard: &Option<Heard>, kind: MessageType) -> bool {
    matches!(heard, Some(Heard::Message { message, .. }) if message.message_type() == kind)
}

/// The crate's own behaviour, not a rule of the spec: with `FakePower` the
/// supervisor and the engine run without a power stage, and a sink gets its
/// contract with nothing switched.
#[test]
fn a_contract_with_no_power_stage() {
    let cable = Cable::new();
    let port_link = PortLink::<NoopRawMutex>::new();
    let power_link = PowerLink::<NoopRawMutex>::new();
    let source_link = SourceLink::<NoopRawMutex>::new();
    let nothing = FakePower::new();
    let (phy_a, cc_a, phy_b, cc_b) = cable.ends();
    let (mut port, port_handle) =
        Port::new_source(&port_link, phy_a, cc_a, cc_a, cc_a, sim::PORT_CONFIG).unwrap();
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
    let mut source = Source::new(&source_link, port_handle, power_handle, config()).unwrap();
    let mut sink = SimSink::new(phy_b, cc_b, CcLine::Cc1);
    sink.revision = SpecRevision::V2;

    let body = async {
        cable.plug(Plug {
            wire: [CcLine::Cc1, CcLine::Cc1],
            e_marker: false,
        });
        let mut heard = None;
        while !is(&heard, MessageType::Data(DataType::SourceCapabilities)) {
            heard = sink.hear(Duration::from_secs(1)).await;
        }
        let power = RequestedPower::Fixed {
            operating: Milliamps(1000),
            max_operating: Milliamps(1000),
        };
        let rdo = Request::new(2, power, 0).bits();
        sink.send(Message::data(DataType::Request, SINK, sink.revision, &[rdo]).unwrap())
            .await
            .unwrap();
        while !is(&heard, MessageType::Control(ControlType::PsRdy)) {
            heard = sink.hear(Duration::from_millis(500)).await;
            assert!(heard.is_some(), "no PS_RDY");
        }
        embassy_time::Timer::after(Duration::from_millis(5)).await;
        let telemetry = power_link.telemetry().unwrap();
        assert_eq!(telemetry.state, PowerState::Ready);
        assert_eq!(telemetry.vbus, Millivolts(9000));
        assert_eq!(source_link.status().state, SourceState::Ready);
    };
    run(Duration::from_secs(5), async {
        match select4(port.run(), supervisor.run(), source.run(), body).await {
            Either4::Fourth(()) => {}
            Either4::First(never) | Either4::Second(never) | Either4::Third(never) => never,
        }
    });
}
