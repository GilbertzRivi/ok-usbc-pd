//! The engine against a sink that does random things: valid and invalid
//! Requests, random messages, Hard Resets, missing GoodCRCs, unplugging. A
//! watcher checks the safety properties all along:
//!
//! - The switch closes only with VBUS under vSafe0V (4.4.1, Table 4.8).
//! - VBUS above vSafe5V only with a contract for it or on the way to one.
//! - VBUS never above the highest voltage offered.
//! - After a detach VBUS is under vSafe0V within tSafe0V plus the detach
//!   debounce.
//!
//! The harness's spin guard catches an engine that loops without time
//! passing. SEEDS sets how many runs (default 40).

#[cfg(feature = "defmt")]
mod defmt_host;

mod harness;

use core::future::Future;

use embassy_futures::select::{Either, Either4, select, select4};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_time::{Duration, Instant, Timer};
use harness::power::{Board, Part, PowerSim};
use harness::run;
use harness::sink::{SINK, SimSink};
use ok_usbc_pd::codec::frame::{Frame, Reset};
use ok_usbc_pd::message::Message;
use ok_usbc_pd::message::header::{ControlType, DataType, ExtendedType, Header, SpecRevision};
use ok_usbc_pd::message::rdo::{Request, RequestedPower};
use ok_usbc_pd::message::vdm::Identity;
use ok_usbc_pd::phy::CcLine;
use ok_usbc_pd::port::{Port, PortLink};
use ok_usbc_pd::power::{PowerConfig, PowerLink, PowerPath, Supervisor, ThermalConfig, Tolerance};
use ok_usbc_pd::sim::{self, Cable, Plug, SimCc, SimPhy};
use ok_usbc_pd::source::{PpsRange, Queries, Source, SourceConfig, SourceLink, SourceState};
use ok_usbc_pd::units::{DeciCelsius, Milliamps, Millivolts};
use rand::rngs::StdRng;
use rand::{RngExt, SeedableRng};

/// The source port under test, on the simulated PHY and CC lines.
type SourcePort<'a> = Port<'a, NoopRawMutex, SimPhy<'a>, SimCc<'a>, SimCc<'a>, SimCc<'a>>;
/// The supervisor under test: every part of the power path is one `Part` of the
/// simulation.
type Sup<'a> =
    Supervisor<'a, NoopRawMutex, Part<'a>, Part<'a>, Part<'a>, Part<'a>, Part<'a>, Part<'a>>;

/// The supervisor's configuration for the runs: a converter up to 21 V
/// (`MAX_OFFERED`) and 5.5 A.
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

/// The plug of the runs: the CC wire is CC1 at both ends, and the cable has no
/// e-marker.
const PLUG: Plug = Plug {
    wire: [CcLine::Cc1, CcLine::Cc1],
    e_marker: false,
};

/// vSafe0V in mV, 0.8 V, as the simulated VBUS is an `f64`.
const SAFE_0V: f64 = 800.0;
/// vSafe5V plus the settle tolerance.
const SAFE_5V_MAX: u32 = 5500;
/// The highest voltage the offered caps reach, in mV: the end of the PPS range.
const MAX_OFFERED: u32 = 21000;
/// tSafe0V plus the port's detach readings.
const DETACH_TO_0V: Duration = Duration::from_millis(650 + 150);

/// A valid source configuration with fixed supplies from 5 to 20 V, an AVS and
/// a PPS.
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

fn ms(millis: u64) -> Duration {
    Duration::from_millis(millis)
}

/// A Request in the revision of `sink`: an object position from 0 to 8 (also
/// none and past the caps), a Fixed, PPS or AVS value that may be out of range,
/// and random bits in 27..22.
fn random_request(sink: &SimSink<'_>, rng: &mut StdRng) -> Message {
    let position = rng.random_range(0..9u8);
    let power = match rng.random_range(0..3) {
        0 => RequestedPower::Fixed {
            operating: Milliamps(rng.random_range(0..60) * 100),
            max_operating: Milliamps(rng.random_range(0..60) * 100),
        },
        1 => RequestedPower::Pps {
            voltage: Millivolts(rng.random_range(200..1100) * 20),
            current: Milliamps(rng.random_range(0..120) * 50),
        },
        _ => RequestedPower::Avs {
            voltage: Millivolts(rng.random_range(300..900) * 25),
            current: Milliamps(rng.random_range(0..120) * 50),
        },
    };
    let rdo = Request::new(position, power, rng.random::<u32>() & 0x0FC0_0000);
    Message::data_unchecked(DataType::Request, SINK, sink.revision, &[rdo.bits()])
}

/// A message as the sink would send it, of a random type: control, data or
/// extended, or a header of random bits with a body of the length it announces.
/// Built unchecked: most of them break the spec.
fn random_message(sink: &SimSink<'_>, rng: &mut StdRng) -> Message {
    match rng.random_range(0..4) {
        0 => Message::control_unchecked(
            ControlType::from_code(rng.random_range(0..32)),
            SINK,
            sink.revision,
        ),
        1 => {
            let objects: Vec<u32> = (0..rng.random_range(1..=7)).map(|_| rng.random()).collect();
            Message::data_unchecked(
                DataType::from_code(rng.random_range(0..32)),
                SINK,
                sink.revision,
                &objects,
            )
        }
        2 => {
            let data: Vec<u8> = (0..rng.random_range(0..=26))
                .map(|_| rng.random())
                .collect();
            Message::extended_unchecked(
                ExtendedType::from_code(rng.random_range(0..32)),
                SINK,
                sink.revision,
                &data,
            )
        }
        _ => {
            // Any header and body bits, but from a sink (Port Power Role 0).
            let header = Header::from_bits(rng.random::<u16>() & !(1 << 8));
            let body: Vec<u8> = (0..4 * header.objects()).map(|_| rng.random()).collect();
            Message::from_parts_unchecked(header, &body).unwrap()
        }
    }
}

/// One step of the random sink.
async fn act(cable: &Cable, sink: &mut SimSink<'_>, plugged: &mut bool, rng: &mut StdRng) {
    let roll = rng.random_range(0..100);
    match roll {
        0..30 => {
            sink.hear(ms(rng.random_range(1..300))).await;
        }
        30..55 if *plugged => {
            let request = random_request(sink, rng);
            sink.send(request).await;
        }
        55..70 if *plugged => {
            let message = random_message(sink, rng);
            sink.send(message).await;
        }
        70..73 if *plugged => sink.transmit(Frame::Reset(Reset::Hard)),
        73..78 => sink.good_crc = !sink.good_crc,
        78..80 => {
            sink.revision = [SpecRevision::V2, SpecRevision::V3][rng.random_range(0..2)];
        }
        80..82 => {
            if *plugged {
                cable.unplug();
            } else {
                cable.plug(PLUG);
            }
            *plugged = !*plugged;
        }
        _ => {
            sink.hear(ms(rng.random_range(1..30))).await;
        }
    }
}

/// Checks the safety properties every millisecond. It never sleeps longer,
/// so no plug change or state goes unseen.
async fn watch(cable: &Cable, power: &PowerSim, source: &SourceLink<NoopRawMutex>) {
    let mut unplugged_at: Option<Instant> = None;
    let mut high_since: Option<Instant> = None;
    let mut checked_closes = 0;
    loop {
        Timer::after(ms(1)).await;
        let now = Instant::now();
        let (vbus, closes) = power.with(|path| (path.vbus, path.closes.clone()));
        for (at, before) in &closes[checked_closes..] {
            assert!(*before < SAFE_0V, "switch closed at {before} mV at {at:?}");
        }
        checked_closes = closes.len();
        assert!(vbus <= f64::from(MAX_OFFERED) * 1.1, "VBUS {vbus} mV");

        // Above vSafe5V without a contract for it, or on the way there: the
        // voltage falls after a contract ends, so it gets tSafe0V.
        let status = source.status();
        let towards = matches!(
            status.state,
            SourceState::TransitionSupply
                | SourceState::HardReset { .. }
                | SourceState::ErrorRecovery
        );
        let contracted = status.contract.is_some_and(|c| c.voltage.0 > 5000);
        if vbus > f64::from(SAFE_5V_MAX) && !towards && !contracted {
            let since = *high_since.get_or_insert(now);
            assert!(
                now - since <= ms(650),
                "VBUS {vbus} mV without a contract since {since:?}, {status:?}"
            );
        } else {
            high_since = None;
        }

        match (cable.is_plugged(), unplugged_at) {
            (false, None) => unplugged_at = Some(now),
            (true, _) => unplugged_at = None,
            _ => {}
        }
        if let Some(at) = unplugged_at
            && now - at > DETACH_TO_0V
        {
            assert!(
                vbus < SAFE_0V,
                "VBUS {vbus} mV {:?} after the unplug",
                now - at
            );
        }
    }
}

/// Runs the source engine against a random sink with `seed` for 20 s of virtual
/// time, with `watch` alongside. It panics when a safety property fails.
fn one_run(seed: u64) {
    let cable = Cable::new();
    let port_link = PortLink::<NoopRawMutex>::new();
    let power_link = PowerLink::<NoopRawMutex>::new();
    let source_link = SourceLink::<NoopRawMutex>::new();
    let power = PowerSim::new();
    let (phy_a, cc_a, phy_b, cc_b) = cable.ends();
    let (mut port, port_handle): (SourcePort<'_>, _) =
        Port::new_source(&port_link, phy_a, cc_a, cc_a, cc_a, sim::PORT_CONFIG).unwrap();
    let part = power.part();
    let path = PowerPath {
        switch: part,
        discharge: part,
        converter: part,
        sense: part,
        thermal: part,
        watchdog: part,
    };
    let (mut supervisor, power_handle): (Sup<'_>, _) =
        Supervisor::new(&power_link, path, Board, POWER, &[]).unwrap();
    let mut source = Source::new(&source_link, port_handle, power_handle, config()).unwrap();
    let mut sink = SimSink::new(phy_b, cc_b, CcLine::Cc1);
    let mut rng = StdRng::seed_from_u64(seed);
    let body = async {
        // The sink draws something, sometimes more than it asked for. Set
        // here: the clock starts at 0 when the run does.
        power.with(|path| path.load = Some(rng.random_range(5.0..100.0)));
        cable.plug(PLUG);
        let mut plugged = true;
        let until = Instant::now() + Duration::from_secs(20);
        while Instant::now() < until {
            act(&cable, &mut sink, &mut plugged, &mut rng).await;
        }
    };
    let watched = async {
        match select(watch(&cable, &power, &source_link), body).await {
            Either::First(never) => never,
            Either::Second(()) => {}
        }
    };
    run(
        Duration::from_secs(60),
        drive(&mut port, &mut supervisor, &mut source, watched),
    );
}

/// Runs the port, the supervisor and the source until `body` is done. None of
/// them returns.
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

/// 4.1.5.5, 4.4.1, Table 4.8: against random sinks VBUS stays safe: the
/// switch closes only under vSafe0V, VBUS is never above what a contract
/// allows, and after a detach it is under vSafe0V within tSafe0V (the list is
/// in the module doc).
#[test]
fn random_sinks_keep_vbus_safe() {
    let seeds: u64 = std::env::var("SEEDS")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(40);
    let first: u64 = std::env::var("FIRST_SEED")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(0);
    for seed in first..first + seeds {
        let result = std::panic::catch_unwind(|| one_run(seed));
        assert!(result.is_ok(), "seed {seed}");
    }
}
