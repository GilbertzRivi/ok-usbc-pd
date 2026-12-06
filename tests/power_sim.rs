//! The supervisor on a simulated power path, in virtual time. Tests that
//! check a rule of PD 3.2 name its section or table.

#[cfg(feature = "defmt")]
mod defmt_host;

mod harness;

use core::future::Future;

use embassy_futures::join::join;
use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_time::{Duration, Instant, Timer};
use harness::power::{Board, Part, PowerSim};
use harness::run;
use ok_usbc_pd::heartbeat::Heartbeat;
use ok_usbc_pd::power::{
    Fault, FaultKind, PowerConfig, PowerConfigError, PowerError, PowerHandle, PowerLink, PowerPath,
    PowerReport, PowerRequest, PowerState, Supervisor, ThermalConfig, ThermalState, Tolerance,
    Watched,
};
use ok_usbc_pd::units::{DeciCelsius, Milliamps, Millivolts};

/// The supervisor under test: every part of the power path is one `Part` of the
/// simulation.
type Sup<'a> =
    Supervisor<'a, NoopRawMutex, Part<'a>, Part<'a>, Part<'a>, Part<'a>, Part<'a>, Part<'a>>;

/// The supervisor's configuration in all tests here. The tests work out their
/// numbers from its tolerances and thermal limits.
const CONFIG: PowerConfig = PowerConfig {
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

fn ms(millis: u64) -> Duration {
    Duration::from_millis(millis)
}

/// The `within` of the requests of `fixed`: tSrcReady, 285 ms (Table 4.6), what
/// a transition to a PDO gets.
const WITHIN: Duration = Duration::from_millis(285);

/// A `PowerRequest::Set` for a fixed supply: no PPS step and `WITHIN` as the
/// spec's time.
fn fixed(millivolts: u32, milliamps: u32) -> PowerRequest {
    PowerRequest::Set {
        voltage: Millivolts(millivolts),
        current: Milliamps(milliamps),
        pps: None,
        within: WITHIN,
    }
}

/// Builds the supervisor on the parts of `sim` with `CONFIG` and `watched`, and
/// returns it with the handle of `link`.
fn setup<'a>(
    sim: &'a PowerSim,
    link: &'a PowerLink<NoopRawMutex>,
    watched: &[Watched<'a>],
) -> (Sup<'a>, PowerHandle<'a, NoopRawMutex>) {
    let part = sim.part();
    let path = PowerPath {
        switch: part,
        discharge: part,
        converter: part,
        sense: part,
        thermal: part,
        watchdog: part,
    };
    Supervisor::new(link, path, Board, CONFIG, watched).unwrap()
}

/// Runs `supervisor` until `body` is done. The supervisor itself never returns.
async fn drive(supervisor: &mut Sup<'_>, body: impl Future<Output = ()>) {
    match select(supervisor.run(), body).await {
        Either::First(never) => never,
        Either::Second(()) => {}
    }
}

/// Lets the supervisor start (it sets the converter to idle and checks VBUS).
async fn started(link: &PowerLink<NoopRawMutex>) {
    while link.telemetry().is_none() {
        Timer::after(ms(1)).await;
    }
    Timer::after(ms(30)).await;
}

/// The supervisor's own behaviour, not a rule of the spec: it starts with the
/// switch open, the converter at 5 V and the watchdog started.
#[test]
fn starts_off_at_idle() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, _handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            let telemetry = link.telemetry().unwrap();
            assert_eq!(telemetry.state, PowerState::Off);
            assert!(!telemetry.switch_closed);
            assert_eq!(sim.with(|path| path.setpoint), 5000.0);
            assert!(sim.with(|path| path.watchdog_started));
        }),
    );
}

/// The supervisor's own behaviour, not a rule of the spec: a converter whose
/// writes fail at start latches the supervisor; clearing the latch tries the
/// converter again, and only a working one closes the switch.
#[test]
fn converter_failing_at_start_never_closes_the_switch() {
    let sim = PowerSim::new();
    sim.with(|path| path.fail_writes = true);
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            Timer::after(ms(50)).await;
            assert_eq!(link.telemetry().unwrap().state, PowerState::Latched);
            assert_eq!(
                handle.set(fixed(5000, 3000)).await,
                Err(PowerError::Fault(FaultKind::Other))
            );
            // Clearing the latch tries the converter again first.
            link.clear_latch();
            Timer::after(ms(50)).await;
            assert_eq!(link.telemetry().unwrap().state, PowerState::Latched);
            sim.with(|path| path.fail_writes = false);
            link.clear_latch();
            Timer::after(ms(50)).await;
            assert_eq!(link.telemetry().unwrap().state, PowerState::Off);
            assert_eq!(handle.set(fixed(5000, 3000)).await, Ok(()));
            assert!(sim.with(|path| path.switch));
        }),
    );
}

/// A fault whose converter writes fail leaves the converter at the old
/// voltage behind the open switch; the next start goes down from where the
/// output is, not from the target it should have had.
/// The supervisor's own behaviour, not a rule of the spec.
#[test]
fn start_after_a_failed_write_discharges_the_converter() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            assert_eq!(handle.set(fixed(20000, 1000)).await, Ok(()));
            sim.with(|path| path.fail_writes = true);
            assert_eq!(
                handle.set(fixed(9000, 1000)).await,
                Err(PowerError::Fault(FaultKind::Other))
            );
            // The converter goes back to its old set-point after the
            // discharge.
            Timer::after(ms(20)).await;
            sim.with(|path| path.fail_writes = false);
            assert_eq!(handle.set(PowerRequest::Off).await, Ok(()));
            Timer::after(ms(100)).await;
            assert!(sim.with(|path| path.output) > 15000.0);
            assert_eq!(handle.set(fixed(5000, 1000)).await, Ok(()));
            assert!(sim.with(|path| path.switch && path.vbus < 5500.0));
        }),
    );
}

/// Requests faster than the tick (a PPS sink stepping its voltage every
/// 13 ms) do not stop it: the watchdog is fed and the output watched.
/// The supervisor's own behaviour, not a rule of the spec.
#[test]
fn a_stream_of_requests_does_not_stop_the_tick() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            let fed = sim.with(|path| path.feeds);
            for step in 0..40 {
                let request = PowerRequest::Set {
                    voltage: Millivolts(9000 + 20 * step),
                    current: Milliamps(2000),
                    pps: Some(Millivolts(3000)),
                    within: WITHIN,
                };
                assert_eq!(handle.set(request).await, Ok(()));
                Timer::after(ms(10)).await;
            }
            // 40 x 10 ms at least: a tick every 20 ms.
            assert!(sim.with(|path| path.feeds) - fed >= 15);
        }),
    );
}

/// The supervisor's own behaviour, not a rule of the spec: VBUS present at
/// start is a failed self test; the supervisor latches and never closes the
/// switch.
#[test]
fn vbus_present_at_start_is_a_failed_self_test() {
    let sim = PowerSim::new();
    sim.with(|path| path.foreign_vbus = Some(5000.0));
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            Timer::after(ms(50)).await;
            let telemetry = link.telemetry().unwrap();
            assert_eq!(telemetry.state, PowerState::Latched);
            assert_eq!(telemetry.last_fault, Some(Fault::VbusWithSwitchOpen));
            assert!(handle.set(fixed(5000, 3000)).await.is_err());
            assert!(sim.with(|path| path.closes.is_empty()));
        }),
    );
}

/// The supervisor's own behaviour, not a rule of the spec: a fixed contract
/// goes up to 20 V and down to 9 V and settles each time; the current limit
/// of a fixed contract sits 10 % + 100 mA above it.
#[test]
fn fixed_contract_up_and_down() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            sim.with(|path| path.load = Some(10.0));
            assert_eq!(handle.set(fixed(5000, 3000)).await, Ok(()));
            assert!(sim.with(|path| path.switch));
            assert_eq!(handle.set(fixed(20000, 2250)).await, Ok(()));
            let telemetry = link.telemetry().unwrap();
            assert_eq!(telemetry.state, PowerState::Ready);
            // A fixed contract's limit sits 10 % + 100 mA above it.
            assert_eq!(telemetry.limit, Milliamps(2575));
            assert!(CONFIG.settled(telemetry.vbus, Millivolts(20000)));
            assert_eq!(handle.set(fixed(9000, 3000)).await, Ok(()));
            assert!(CONFIG.settled(link.telemetry().unwrap().vbus, Millivolts(9000)));
        }),
    );
}

#[test]
fn off_reaches_vsafe0v_within_tsafe0v_table_4_8() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            assert_eq!(handle.set(fixed(20000, 3000)).await, Ok(()));
            let asked = Instant::now();
            assert_eq!(handle.set(PowerRequest::Off).await, Ok(()));
            assert!(!sim.with(|path| path.switch));
            // vSafe0V: 0.8 V at most; tSafe0V: 650 ms.
            assert!(sim.with(|path| path.vbus) <= 800.0);
            assert!(Instant::now() - asked <= ms(650));
            assert_eq!(link.telemetry().unwrap().state, PowerState::Off);
        }),
    );
}

/// The supervisor's own behaviour, not a rule of the spec: with the switch
/// open the telemetry's current is neither a stale average nor one bad
/// reading.
#[test]
fn off_telemetry_current_is_read_with_the_switch_open() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            sim.with(|path| path.load = Some(4.0));
            assert_eq!(handle.set(fixed(9000, 3000)).await, Ok(()));
            // The board's average still holds the charge current after the
            // detach (Samsung, 2026-10-12): the Off telemetry must not show it.
            sim.with(|path| path.average = Some(Milliamps(2300)));
            assert_eq!(handle.set(PowerRequest::Off).await, Ok(()));
            let telemetry = link.telemetry().unwrap();
            assert!(!telemetry.switch_closed);
            assert_eq!(telemetry.current, None);
            // A corrupted tick (0.76 A with nothing attached, 2026-10-12): the
            // average, settled near zero, keeps it off the telemetry.
            sim.with(|path| {
                path.average = Some(Milliamps(2));
                path.open_reading = Some(Milliamps(760));
            });
            Timer::after(ms(100)).await;
            assert_eq!(link.telemetry().unwrap().current, Some(Milliamps(2)));
            // And a stale average loses to a clean tick.
            sim.with(|path| {
                path.average = Some(Milliamps(2300));
                path.open_reading = Some(Milliamps(3));
            });
            Timer::after(ms(100)).await;
            assert_eq!(link.telemetry().unwrap().current, Some(Milliamps(3)));
        }),
    );
}

/// The supervisor's own behaviour, not a rule of the spec: the telemetry
/// shows the averaged voltages, the checks use the readings; with the switch
/// open VBUS is the vSafe0V reading.
#[test]
fn telemetry_voltages_are_the_averages_checks_the_readings() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            assert_eq!(handle.set(fixed(9000, 3000)).await, Ok(()));
            // Far over the overvoltage margin: an average that reached the
            // checks would open the switch.
            sim.with(|path| {
                path.average_vbus = Some(Millivolts(15000));
                path.average_converter = Some(Millivolts(15100));
            });
            Timer::after(ms(100)).await;
            let telemetry = link.telemetry().unwrap();
            assert_eq!(telemetry.state, PowerState::Ready);
            assert!(telemetry.switch_closed);
            assert_eq!(telemetry.vbus, Millivolts(15000));
            assert_eq!(telemetry.converter, Millivolts(15100));
            // With the switch open VBUS is the vSafe0V reading.
            assert_eq!(handle.set(PowerRequest::Off).await, Ok(()));
            let telemetry = link.telemetry().unwrap();
            assert!(telemetry.vbus <= Millivolts(800));
            assert_eq!(telemetry.converter, Millivolts(15100));
        }),
    );
}

/// USB Type-C: a source turns VBUS on from vSafe0V (0.8 V at most, Table
/// 4.8): every close of the switch is with VBUS under 0.8 V, and with VBUS
/// held at 3 V from outside the switch stays open.
#[test]
fn switch_closes_only_from_off_with_vbus_under_vsafe0v() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(10),
        drive(&mut supervisor, async {
            started(&link).await;
            for _ in 0..3 {
                assert_eq!(handle.set(fixed(15000, 3000)).await, Ok(()));
                assert_eq!(handle.set(PowerRequest::Off).await, Ok(()));
            }
            sim.with(|path| path.foreign_vbus = Some(3000.0));
            assert!(handle.set(fixed(5000, 3000)).await.is_err());
            for (_, vbus) in sim.with(|path| path.closes.clone()) {
                assert!(vbus <= 800.0, "{vbus}");
            }
            assert_eq!(sim.with(|path| path.closes.len()), 3);
        }),
    );
}

/// The supervisor's own behaviour, not a rule of the spec: VBUS with the
/// switch open is a fault once its grace time is over.
#[test]
fn vbus_with_the_switch_open_is_a_fault_after_its_grace() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            sim.with(|path| path.foreign_vbus = Some(5000.0));
            let report = embassy_time::with_timeout(ms(200), handle.next_report()).await;
            assert_eq!(report, Ok(PowerReport::Fault(FaultKind::Other)));
            assert_eq!(
                link.telemetry().unwrap().last_fault,
                Some(Fault::VbusWithSwitchOpen)
            );
        }),
    );
}

/// 4.1.5.2: overvoltage protection is left to the source, above vNew and
/// vValid: VBUS 2 V over a 9 V contract opens the switch and reports an
/// Overvoltage fault.
#[test]
fn overvoltage_in_ready_opens_the_switch() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            assert_eq!(handle.set(fixed(9000, 3000)).await, Ok(()));
            sim.with(|path| path.offset = 2000.0);
            let report = embassy_time::with_timeout(ms(100), handle.next_report()).await;
            assert_eq!(report, Ok(PowerReport::Fault(FaultKind::Overvoltage)));
            assert!(!sim.with(|path| path.switch));
            assert_eq!(link.telemetry().unwrap().state, PowerState::Fault);
        }),
    );
}

/// 4.1.5: VBUS over the target plus its margin while the converter reads
/// right (something else drives VBUS) is a VBUS overvoltage: the switch
/// opens.
#[test]
fn vbus_overvoltage_with_the_converter_right_opens_the_switch() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            assert_eq!(handle.set(fixed(9000, 3000)).await, Ok(()));
            sim.with(|path| path.foreign_vbus = Some(12000.0));
            let report = embassy_time::with_timeout(ms(100), handle.next_report()).await;
            assert_eq!(report, Ok(PowerReport::Fault(FaultKind::Overvoltage)));
            assert!(!sim.with(|path| path.switch));
            let telemetry = link.telemetry().unwrap();
            assert_eq!(telemetry.last_fault, Some(Fault::VbusOvervoltage));
        }),
    );
}

/// Table 4.8: VBUS still over vSafe0V 600 ms after the switch opened, short of
/// tSafe0V (650 ms), is a fault: here something else holds VBUS at 5 V.
#[test]
fn off_without_vsafe0v_is_a_fault_table_4_8() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            assert_eq!(handle.set(fixed(9000, 3000)).await, Ok(()));
            sim.with(|path| path.foreign_vbus = Some(5000.0));
            let asked = Instant::now();
            let answer = handle.set(PowerRequest::Off).await;
            assert_eq!(answer, Err(PowerError::Fault(FaultKind::Other)));
            assert!(Instant::now() - asked <= ms(650));
            assert!(!sim.with(|path| path.switch));
            let telemetry = link.telemetry().unwrap();
            assert_eq!(telemetry.last_fault, Some(Fault::VbusNotDischarged));
        }),
    );
}

/// The supervisor's own behaviour, not a rule of the spec: a converter that
/// does not take a Set's write is a fault, and the switch stays open.
#[test]
fn converter_write_failing_in_a_set_is_a_fault() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            assert_eq!(handle.set(fixed(5000, 3000)).await, Ok(()));
            sim.with(|path| path.fail_writes = true);
            let answer = handle.set(fixed(9000, 3000)).await;
            assert_eq!(answer, Err(PowerError::Fault(FaultKind::Other)));
            assert!(!sim.with(|path| path.switch));
            let telemetry = link.telemetry().unwrap();
            assert_eq!(telemetry.last_fault, Some(Fault::ConverterWrite));
        }),
    );
}

/// VBUS sagging under its settle window without the current limit: the
/// supply cannot hold the contract (a sink that loses VBUS detaches while
/// the source keeps it). A short dip passes.
/// The supervisor's own behaviour, not a rule of the spec.
#[test]
fn undervoltage_in_ready_is_a_fault() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            assert_eq!(handle.set(fixed(9000, 3000)).await, Ok(()));
            // Without a load the output sags at 10 mV/ms: under the window
            // (8.35 V) after 65 ms, so low for ~55 ms here.
            sim.with(|path| path.offset = -3000.0);
            Timer::after(ms(120)).await;
            assert!(sim.with(|path| path.vbus) < 8300.0);
            sim.with(|path| path.offset = 0.0);
            let report = embassy_time::with_timeout(ms(300), handle.next_report()).await;
            assert!(report.is_err(), "{report:?}");
            sim.with(|path| path.offset = -3000.0);
            let report = embassy_time::with_timeout(ms(200), handle.next_report()).await;
            assert_eq!(report, Ok(PowerReport::Fault(FaultKind::Other)));
            assert!(!sim.with(|path| path.switch));
            assert_eq!(
                link.telemetry().unwrap().last_fault,
                Some(Fault::VbusOffTarget)
            );
        }),
    );
}

/// 4.1.5.1: overcurrent protection must not trip on a current the contract
/// allows; 4.5 A on a 3 A contract is over it, an Overcurrent fault.
#[test]
fn fixed_contract_overload_is_a_fault() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            sim.with(|path| path.load = Some(20.0));
            assert_eq!(handle.set(fixed(9000, 3000)).await, Ok(()));
            // 9 V into 2 ohms: 4.5 A against a 3.4 A limit.
            sim.with(|path| path.load = Some(2.0));
            let report = embassy_time::with_timeout(ms(300), handle.next_report()).await;
            assert_eq!(report, Ok(PowerReport::Fault(FaultKind::Overcurrent)));
            assert_eq!(link.telemetry().unwrap().last_fault, Some(Fault::Overload));
        }),
    );
}

/// A sink that loses VBUS in the limit lets go before the grace is over
/// (it detaches) and draws again once VBUS is back: one overload, not a
/// spike each time. A spike once in a while is none.
/// The supervisor's own behaviour, not a rule of the spec.
#[test]
fn fixed_contract_overload_in_pulses_is_a_fault() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(10),
        drive(&mut supervisor, async {
            started(&link).await;
            assert_eq!(handle.set(fixed(9000, 3000)).await, Ok(()));
            let pulse = async |sim: &PowerSim| {
                sim.with(|path| path.load = Some(2.0));
                Timer::after(ms(70)).await;
                sim.with(|path| path.load = None);
            };
            pulse(&sim).await;
            Timer::after(ms(1500)).await;
            pulse(&sim).await;
            let quiet = embassy_time::with_timeout(ms(250), handle.next_report()).await;
            assert!(quiet.is_err(), "{quiet:?}");
            pulse(&sim).await;
            let report = embassy_time::with_timeout(ms(100), handle.next_report()).await;
            assert_eq!(report, Ok(PowerReport::Fault(FaultKind::Overcurrent)));
            assert_eq!(link.telemetry().unwrap().last_fault, Some(Fault::Overload));
        }),
    );
}

/// The supervisor's own behaviour, not a rule of the spec: the limit of a
/// 5 A contract is 5.5 A; a spike of 50 ms into the limit, then 5 A again, is
/// no overload.
#[test]
fn fixed_5a_contract_back_at_5a_after_a_spike_is_no_overload() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            sim.with(|path| path.load = Some(20.0));
            assert_eq!(handle.set(fixed(9000, 5000)).await, Ok(()));
            // The limit is capped at 5.5 A, 10 % above 5 A.
            assert_eq!(link.telemetry().unwrap().limit, Milliamps(5500));
            // 5 A, then 50 ms of a spike into the limit, then 5 A again.
            sim.with(|path| path.load = Some(1.8));
            Timer::after(ms(200)).await;
            sim.with(|path| path.load = Some(1.6));
            Timer::after(ms(50)).await;
            sim.with(|path| path.load = Some(1.8));
            Timer::after(ms(500)).await;
            let telemetry = link.telemetry().unwrap();
            assert_eq!(telemetry.state, PowerState::Ready);
            assert_eq!(telemetry.last_fault, None);
            assert!(!telemetry.current_limited);
        }),
    );
}

#[test]
fn pps_current_limit_4_1_3_2_2_is_a_mode_down_to_vppsshutdown() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            sim.with(|path| path.load = Some(20.0));
            let pps = |millivolts: u32, milliamps: u32| PowerRequest::Set {
                voltage: Millivolts(millivolts),
                current: Milliamps(milliamps),
                pps: Some(Millivolts(4500)),
                within: WITHIN,
            };
            assert_eq!(handle.set(pps(9000, 2000)).await, Ok(()));
            // The limit is the requested current exactly.
            assert_eq!(link.telemetry().unwrap().limit, Milliamps(2000));
            // 3 ohms: the output drops to 6 V at 2 A, and that is a mode.
            sim.with(|path| path.load = Some(3.0));
            let report = embassy_time::with_timeout(ms(200), handle.next_report()).await;
            assert_eq!(report, Ok(PowerReport::CurrentLimit { active: true }));
            Timer::after(ms(500)).await;
            assert_eq!(link.telemetry().unwrap().state, PowerState::Ready);
            // 2 ohms: 4 V, under vPpsShutdown.
            sim.with(|path| path.load = Some(2.0));
            let report = embassy_time::with_timeout(ms(200), handle.next_report()).await;
            assert_eq!(report, Ok(PowerReport::Fault(FaultKind::Overcurrent)));
            assert_eq!(
                link.telemetry().unwrap().last_fault,
                Some(Fault::PpsBelowMinimum)
            );
        }),
    );
}

#[test]
fn pps_current_limit_4_1_3_2_2_with_the_output_close_to_the_request() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            sim.with(|path| path.load = Some(20.0));
            let request = PowerRequest::Set {
                voltage: Millivolts(10060),
                current: Milliamps(2200),
                pps: Some(Millivolts(4500)),
                within: WITHIN,
            };
            assert_eq!(handle.set(request).await, Ok(()));
            // The Samsung's charge (2026-10-11): 4.4 ohms hold the output at
            // 9.68 V with 2.2 A, 380 mV under the request, inside the settle
            // tolerance; the current alone says Current Limit.
            sim.with(|path| path.load = Some(4.4));
            let report = embassy_time::with_timeout(ms(200), handle.next_report()).await;
            assert_eq!(report, Ok(PowerReport::CurrentLimit { active: true }));
            assert!(link.telemetry().unwrap().current_limited);
            // A higher request in Current Limit: the output stays where the
            // load holds it, 820 mV under, past the settle tolerance; the step
            // is done at once (tPpsSrcTransSmall 25 ms), not after the settle
            // timeout.
            let asked = Instant::now();
            let higher = PowerRequest::Set {
                voltage: Millivolts(10500),
                current: Milliamps(2200),
                pps: Some(Millivolts(4500)),
                within: WITHIN,
            };
            assert_eq!(handle.set(higher).await, Ok(()));
            assert!(
                Instant::now() - asked <= ms(25),
                "{:?}",
                Instant::now() - asked
            );
            // Out only once the output is within half of the drop: at 4.705
            // ohms the limit holds it 150 mV under 10.5 V (entering takes
            // 210 mV), at 4.8 ohms the sink takes less than the limit and the
            // output is back on the target.
            sim.with(|path| path.load = Some(4.705));
            Timer::after(ms(200)).await;
            assert!(link.telemetry().unwrap().current_limited);
            sim.with(|path| path.load = Some(4.8));
            let report = embassy_time::with_timeout(ms(200), handle.next_report()).await;
            assert_eq!(report, Ok(PowerReport::CurrentLimit { active: false }));
        }),
    );
}

/// The supervisor's own behaviour, not a rule of the spec: a PPS sink that
/// draws 97 % of its request with the output on its target is not in Current
/// Limit.
#[test]
fn pps_sink_near_its_request_on_target_is_no_current_limit() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            sim.with(|path| path.load = Some(20.0));
            let request = PowerRequest::Set {
                voltage: Millivolts(9000),
                current: Milliamps(2000),
                pps: Some(Millivolts(4500)),
                within: WITHIN,
            };
            assert_eq!(handle.set(request).await, Ok(()));
            // 1.94 A, 97 % of the request, with the output on its target:
            // the Samsung drew so much of its own request (2026-10-12).
            sim.with(|path| path.load = Some(4.64));
            Timer::after(ms(300)).await;
            let telemetry = link.telemetry().unwrap();
            assert!(telemetry.current.unwrap().0 >= 1900);
            assert!(!telemetry.current_limited);
        }),
    );
}

/// Table 4.6: a PPS step of at most vPpsSmallStep is done within
/// tPpsSrcTransSmall (25 ms). A phone's 20 mV step down under load, with the
/// converter reading 250 mV over the target (a board's ADC error, or the
/// shunt drop the board adds): already in the settle window, so no
/// discharge, and Ready at once. Before, the discharge ran on every step
/// down until the reading was 200 mV over the target, which such a reading
/// never is, 500 ms, and the engine sent a Hard Reset after 400 ms
/// (2026-10-12).
#[test]
fn pps_small_step_down_table_4_6_with_the_reading_over_the_target() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            let pps = |millivolts: u32, within: Duration| PowerRequest::Set {
                voltage: Millivolts(millivolts),
                current: Milliamps(3400),
                pps: Some(Millivolts(4500)),
                within,
            };
            sim.with(|path| path.reading_offset = 250.0);
            assert_eq!(handle.set(pps(7100, WITHIN)).await, Ok(()));
            // 3.4 A at 7.1 V.
            sim.with(|path| path.load = Some(2.09));
            let discharges = sim.with(|path| path.discharges);
            let asked = Instant::now();
            assert_eq!(handle.set(pps(7080, ms(25))).await, Ok(()));
            assert!(asked.elapsed() <= ms(25), "{:?}", asked.elapsed());
            assert_eq!(sim.with(|path| path.discharges), discharges);
            let telemetry = link.telemetry().unwrap();
            assert_eq!(telemetry.state, PowerState::Ready);
            assert_eq!(telemetry.late_transitions, 0);
        }),
    );
}

/// A large step down with the reading 250 mV over the target: the
/// discharge runs until the converter holds the output (the reading stops
/// falling), not until the reading is 200 mV over the target, which it
/// never reaches. Ready within tPpsSrcTransLarge (275 ms).
#[test]
fn pps_large_step_down_table_4_6_discharge_stops_when_the_converter_holds() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            let pps = |millivolts: u32, within: Duration| PowerRequest::Set {
                voltage: Millivolts(millivolts),
                current: Milliamps(2000),
                pps: Some(Millivolts(4500)),
                within,
            };
            sim.with(|path| path.reading_offset = 250.0);
            assert_eq!(handle.set(pps(9000, WITHIN)).await, Ok(()));
            sim.with(|path| path.load = Some(20.0));
            let discharges = sim.with(|path| path.discharges);
            let asked = Instant::now();
            assert_eq!(handle.set(pps(7000, ms(275))).await, Ok(()));
            assert!(asked.elapsed() <= ms(275), "{:?}", asked.elapsed());
            assert_eq!(sim.with(|path| path.discharges), discharges + 1);
            assert!(!sim.with(|path| path.discharge));
            let output = sim.with(|path| path.output);
            assert!((6990.0..=7010.0).contains(&output), "{output}");
        }),
    );
}

/// A transition the converter cannot finish is a fault by the supervisor's
/// own limit (350 ms), before the engine stops waiting (400 ms): the
/// engine's Hard Reset names the supervisor's refusal, and the supervisor
/// never answers to nobody. The spec's time for the transition
/// (`within`) is not the limit: a supply slower than the spec charges on,
/// and the telemetry counts the transition late.
/// The supervisor's own behaviour, not a rule of the spec.
#[test]
fn a_slow_transition_is_late_a_stuck_one_a_fault_in_time() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            assert_eq!(handle.set(fixed(9000, 1000)).await, Ok(()));
            let telemetry = link.telemetry().unwrap();
            assert_eq!(telemetry.late_transitions, 0);
            assert!(telemetry.last_transition.unwrap() < WITHIN);
            // The reading sits 1 V over the output: out of the settle
            // window (5 % + 200 mV), under the overvoltage limit (10 % +
            // 300 mV). The output reads right again after 100 ms: a
            // transition of 100 ms against the spec's 25 ms.
            sim.with(|path| path.reading_offset = 1000.0);
            let request = PowerRequest::Set {
                voltage: Millivolts(9200),
                current: Milliamps(1000),
                pps: Some(Millivolts(4500)),
                within: ms(25),
            };
            let asked = Instant::now();
            let (slow, _) = join(handle.set(request), async {
                Timer::after(ms(100)).await;
                sim.with(|path| path.reading_offset = 0.0);
            })
            .await;
            assert_eq!(slow, Ok(()));
            let took = asked.elapsed();
            assert!(took >= ms(100) && took < ms(120), "{took:?}");
            let telemetry = link.telemetry().unwrap();
            assert_eq!(telemetry.late_transitions, 1);
            assert!(telemetry.last_transition.unwrap() >= ms(100));
            assert_eq!(telemetry.fault_count, 0);

            sim.with(|path| path.reading_offset = 1000.0);
            let asked = Instant::now();
            let request = PowerRequest::Set {
                voltage: Millivolts(12000),
                current: Milliamps(1000),
                pps: None,
                within: WITHIN,
            };
            assert_eq!(
                handle.set(request).await,
                Err(PowerError::Fault(FaultKind::Other))
            );
            let took = asked.elapsed();
            assert!(took >= ms(350) && took < ms(400), "{took:?}");
            let telemetry = link.telemetry().unwrap();
            assert_eq!(telemetry.last_fault, Some(Fault::ConverterNotSettled));
            assert!(!telemetry.switch_closed);
        }),
    );
}

#[test]
fn pps_limit_never_under_ipps_cl_min_4_1_3_2_2() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            let request = PowerRequest::Set {
                voltage: Millivolts(5000),
                current: Milliamps(500),
                pps: Some(Millivolts(4500)),
                within: WITHIN,
            };
            assert_eq!(handle.set(request).await, Ok(()));
            assert_eq!(link.telemetry().unwrap().limit, Milliamps(1000));
        }),
    );
}

/// The supervisor's own behaviour, not a rule of the spec: the third fault in
/// a row latches it, and only `clear_latch` lets it start again.
#[test]
fn three_faults_latch_until_cleared() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(10),
        drive(&mut supervisor, async {
            started(&link).await;
            for round in 1..=3 {
                assert_eq!(handle.set(fixed(9000, 3000)).await, Ok(()));
                sim.with(|path| path.offset = 2000.0);
                embassy_time::with_timeout(ms(100), handle.next_report())
                    .await
                    .unwrap();
                sim.with(|path| path.offset = 0.0);
                let expected = if round < 3 {
                    PowerState::Fault
                } else {
                    PowerState::Latched
                };
                assert_eq!(link.telemetry().unwrap().state, expected);
                assert_eq!(handle.set(PowerRequest::Off).await, Ok(()));
                // VBUS falls behind the open switch, as the engine waits
                // tSrcRecover before it asks again.
                Timer::after(ms(100)).await;
            }
            assert_eq!(link.telemetry().unwrap().state, PowerState::Latched);
            assert!(handle.set(fixed(5000, 3000)).await.is_err());
            link.clear_latch();
            Timer::after(ms(30)).await;
            assert_eq!(link.telemetry().unwrap().state, PowerState::Off);
            assert_eq!(handle.set(fixed(5000, 3000)).await, Ok(()));
        }),
    );
}

/// 4.1.5.3: a source may offer less before it overheats, and should have
/// overtemperature protection. At 75 C the supervisor lowers the caps
/// (Warning), at 95 C it opens the switch, and it starts again only under
/// 80 C. The temperatures are the supervisor's own.
#[test]
fn thermal_derating_and_overtemperature() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(10),
        drive(&mut supervisor, async {
            started(&link).await;
            sim.with(|path| path.temperature = Some(DeciCelsius(400)));
            assert_eq!(handle.set(fixed(9000, 3000)).await, Ok(()));
            sim.with(|path| path.temperature = Some(DeciCelsius(750)));
            let report = embassy_time::with_timeout(ms(600), handle.next_report()).await;
            assert_eq!(
                report,
                Ok(PowerReport::CapsChanged {
                    max_current: Milliamps(3000)
                })
            );
            assert_eq!(link.telemetry().unwrap().thermal, ThermalState::Warning);

            sim.with(|path| path.temperature = Some(DeciCelsius(950)));
            let report = embassy_time::with_timeout(ms(600), handle.next_report()).await;
            assert_eq!(report, Ok(PowerReport::Fault(FaultKind::Overtemperature)));
            assert!(!sim.with(|path| path.switch));
            // Overtemperature does not count toward the latch.
            assert_eq!(link.telemetry().unwrap().fault_count, 0);
            handle.set(PowerRequest::Off).await.unwrap();
            // Still hot: refused until it cooled under 80 C.
            sim.with(|path| path.temperature = Some(DeciCelsius(850)));
            Timer::after(ms(600)).await;
            assert_eq!(
                handle.set(fixed(5000, 3000)).await,
                Err(PowerError::Fault(FaultKind::Overtemperature))
            );
            sim.with(|path| path.temperature = Some(DeciCelsius(750)));
            Timer::after(ms(600)).await;
            assert_eq!(link.telemetry().unwrap().thermal, ThermalState::Warning);
            assert_eq!(handle.set(fixed(5000, 3000)).await, Ok(()));
        }),
    );
}

/// The supervisor's own behaviour, not a rule of the spec: each field of
/// `PowerConfig` that breaks its rule is refused with its error, and
/// `Supervisor::new` refuses more heartbeats than it watches. The converter
/// reaches vSafe5V, and iPpsCLMin of 1 A (Table 4.6) is within its current.
#[test]
fn power_config_checks_each_field() {
    let refused = |change: fn(&mut PowerConfig)| {
        let mut config = CONFIG;
        change(&mut config);
        config.validate().unwrap_err()
    };
    assert_eq!(CONFIG.validate(), Ok(()));
    assert_eq!(
        refused(|c| c.min_voltage = c.max_voltage),
        PowerConfigError::VoltageRange
    );
    assert_eq!(
        refused(|c| c.min_voltage = Millivolts(5100)),
        PowerConfigError::NoSafe5V
    );
    assert_eq!(
        refused(|c| c.idle_voltage = Millivolts(22000)),
        PowerConfigError::IdleVoltage
    );
    assert_eq!(
        refused(|c| c.idle_current = Milliamps(6000)),
        PowerConfigError::IdleCurrent
    );
    assert_eq!(
        refused(|c| {
            c.max_current = Milliamps(900);
            c.idle_current = Milliamps(500);
            c.thermal.derated_current = Milliamps(500);
        }),
        PowerConfigError::MaxCurrentBelowPpsMinimum
    );
    assert_eq!(
        refused(|c| c.settle_tolerance.percent = 101),
        PowerConfigError::Tolerance
    );
    assert_eq!(
        refused(|c| c.faults_until_latch = 0),
        PowerConfigError::ZeroFaultsUntilLatch
    );
    assert_eq!(
        refused(|c| c.thermal.warning_clear = c.thermal.warning),
        PowerConfigError::ThermalOrder
    );
    assert_eq!(
        refused(|c| c.thermal.derated_current = Milliamps(6000)),
        PowerConfigError::DeratedCurrent
    );
    let sim = PowerSim::new();
    let link = PowerLink::<NoopRawMutex>::new();
    let beats: [Heartbeat; 5] = core::array::from_fn(|_| Heartbeat::new());
    let watched = beats.each_ref().map(|heartbeat| Watched {
        heartbeat,
        max_age: Duration::from_secs(1),
    });
    let part = sim.part();
    let path = PowerPath {
        switch: part,
        discharge: part,
        converter: part,
        sense: part,
        thermal: part,
        watchdog: part,
    };
    assert!(matches!(
        Supervisor::new(&link, path, Board, CONFIG, &watched),
        Err(PowerConfigError::TooManyWatched)
    ));
}

/// The supervisor's own behaviour, not a rule of the spec: it feeds the
/// watchdog only while every watched heartbeat moves within its `max_age`.
#[test]
fn watchdog_fed_only_while_heartbeats_move() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let port = Heartbeat::new();
    let watched = [Watched {
        heartbeat: &port,
        max_age: Duration::from_secs(1),
    }];
    let (mut supervisor, _handle) = setup(&sim, &link, &watched);
    run(
        Duration::from_secs(10),
        drive(&mut supervisor, async {
            for _ in 0..50 {
                port.beat();
                Timer::after(ms(20)).await;
            }
            let fed = sim.with(|path| path.feeds);
            assert!(fed > 40, "{fed}");
            // The port stops: after 1 s the watchdog is not fed any more.
            Timer::after(ms(1100)).await;
            let stopped = sim.with(|path| path.feeds);
            Timer::after(ms(500)).await;
            assert_eq!(sim.with(|path| path.feeds), stopped);
            assert!(link.heartbeat().count() > 50);
        }),
    );
}

/// The supervisor's own behaviour, not a rule of the spec: in a fault it
/// refuses every request but Off; after Off it takes requests again, but none
/// above its maximum voltage.
#[test]
fn requests_refused_while_in_fault() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            assert_eq!(handle.set(fixed(9000, 3000)).await, Ok(()));
            sim.with(|path| path.offset = 2000.0);
            embassy_time::with_timeout(ms(100), handle.next_report())
                .await
                .unwrap();
            sim.with(|path| path.offset = 0.0);
            assert_eq!(
                handle.set(fixed(5000, 3000)).await,
                Err(PowerError::Fault(FaultKind::Other))
            );
            assert_eq!(handle.set(PowerRequest::Off).await, Ok(()));
            Timer::after(ms(100)).await;
            assert_eq!(handle.set(fixed(5000, 3000)).await, Ok(()));
            assert!(handle.set(fixed(25000, 3000)).await.is_err());
        }),
    );
}

/// The supervisor can be busy with a request longer than the engine waits
/// for it: the late answer must not count as the answer to the next request.
/// The supervisor's own behaviour, not a rule of the spec.
#[test]
fn a_late_answer_is_not_the_answer_to_the_next_request() {
    let sim = PowerSim::new();
    let link = PowerLink::new();
    let (mut supervisor, mut handle) = setup(&sim, &link, &[]);
    run(
        Duration::from_secs(5),
        drive(&mut supervisor, async {
            started(&link).await;
            assert_eq!(handle.set(fixed(5000, 3000)).await, Ok(()));
            // A converter on a slow bus holds the Off past the engine's
            // patience (1.17 s); the Off answers Ready late.
            sim.with(|path| path.write_delay = ms(1300));
            let (off, _) = join(handle.set(PowerRequest::Off), async {
                Timer::after(ms(10)).await;
                sim.with(|path| path.write_delay = ms(0));
            })
            .await;
            assert_eq!(off, Err(PowerError::NoAnswer));
            assert_eq!(handle.set(fixed(5000, 3000)).await, Ok(()));
            let telemetry = link.telemetry().unwrap();
            assert_eq!(telemetry.state, PowerState::Ready);
            assert!(telemetry.switch_closed);
            assert_eq!(telemetry.target, Millivolts(5000));
        }),
    );
}
