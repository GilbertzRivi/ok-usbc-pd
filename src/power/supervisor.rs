//! The supervisor: the state machine over a power path (`PowerPath`) and
//! every check it makes. Feature `source`. The readings it takes and the
//! limits it checks them against are listed here in the order the code
//! runs them; the limits that come from `PowerConfig` are named there.
//!
//! Spec values used: vSafe0V is 0 to 0.8 V and tSafe0V is 650 ms (Table 4.8),
//! the supervisor waits for 800 mV and gives VBUS 600 ms. vPpsShutdown and
//! Current Limit mode of PPS are 4.1.3.2.2 and Table 4.6, iPpsCLMin (1 A) is
//! Table 4.6. The protections it implements are those of 4.1.5.1 to 4.1.5.3
//! (over-current, over-voltage, over-temperature): it opens the switch,
//! discharges and reports; what the port does next is the engine's.
//!
//! # Start
//!
//! `Supervisor::new` validates the config (`PowerConfig::validate`), refuses
//! more than 4 watched heartbeats, publishes the supply range on the link,
//! opens the switch and turns the discharge off. The state is Latched.
//! `Supervisor::run` then writes the idle voltage and the idle current to
//! the converter. If a write fails, the state stays Latched and `last_fault`
//! is `Fault::ConverterWrite`. Otherwise it reads VBUS with the switch open
//! (`PowerSense::vbus_near_zero`): above 800 mV the state stays Latched and
//! `last_fault` is `Fault::VbusWithSwitchOpen`, else the state is Off. Then
//! it starts the watchdog and loops. In Latched the switch never closes. A
//! clear of the latch (`PowerLink::clear_latch`) repeats the converter
//! writes if they failed at start (if they fail again nothing changes), and
//! then sets the fault count to 0 and the state to Off.
//!
//! # The loop
//!
//! `run` waits for a request, the time of the next tick, or a latch clear.
//! A tick runs every 20 ms on its own schedule: a request is handled first,
//! and the tick follows when its time has come, so a stream of requests
//! does not starve it. While a request is handled the tick waits.
//!
//! # A Set request
//!
//! 1. The request is refused, with no fault of its own and nothing opened,
//!    when the state is Fault or Latched (`FaultKind::Other`), when the
//!    thermal state is Overheated (`FaultKind::Overtemperature`), or when
//!    the voltage is outside `min_voltage..=max_voltage` (`FaultKind::Other`).
//! 2. If the switch is open and VBUS (`vbus_near_zero`) is above 800 mV:
//!    `Fault::VbusWithSwitchOpen`.
//! 3. The current limit is written: for PPS the request's current clamped to
//!    1 A up to `max_current`, for a fixed contract `PowerConfig::fixed_limit`.
//!    A failed write is `Fault::ConverterWrite`.
//! 4. The state becomes Rising (the new voltage is at or above the previous
//!    target) or Falling, and the voltage is written. A failed write is
//!    `Fault::ConverterWrite`.
//! 5. The converter's output is brought to the target (below).
//! 6. If the switch was open it is closed, and the supervisor waits 50 ms.
//! 7. VBUS (`PowerSense::vbus`) is read and has to be settled
//!    (`PowerConfig::settled`), or, for PPS, the converter has to be in its
//!    current limit by the last readings of the current and of the
//!    converter's output. Else `Fault::VbusOffTarget`.
//! 8. The state is Ready. The time taken is stored as `last_transition`,
//!    and counted in `late_transitions` when it is longer than the
//!    request's `within`.
//!
//! The deadline of 350 ms (for a longer `within`, as in EPR, `within` plus
//! 30 ms), counted from the start of the request, is that of
//! step 5; the steps 6 and 7 have none of their own. A failure of the step 5
//! or 7 first reads the current and the converter's output: if the
//! converter is in its current limit at that moment (below) the fault is
//! `Fault::Overload`, else the one named. Every fault goes through the fault
//! procedure below.
//!
//! ## Bringing the output to the target
//!
//! The converter's output (`PowerSense::converter`) is read every 5 ms:
//!
//! - Above the target and not settled, before any discharge in this
//!   transition: the discharge is turned on and the output read every 1 ms.
//!   The discharge ends when the output is at most 200 mV above the target,
//!   or when it has fallen less than 20 mV in 10 ms (the converter holds
//!   it), or at the deadline. At the deadline the transition is Ok if the
//!   output is settled and `Fault::ConverterNotSettled` if not. When the
//!   discharge ends earlier, the checks below apply to the output as it is.
//! - Above the target plus `overvoltage_margin` (`PowerConfig::over_limit`):
//!   `Fault::ConverterOvervoltage`.
//! - Settled: done.
//! - PPS only: the current is read, and if the converter is in its current
//!   limit and the output is at least vPpsShutdown, done. The load sets the
//!   output in Current Limit mode (4.1.3.2.2), so the target is not waited
//!   for.
//! - At the deadline: `Fault::ConverterNotSettled`.
//!
//! # An Off request
//!
//! With the switch closed: the state is Falling, the converter is set to
//! `min_voltage`, the output is discharged until the converter's output is at
//! most 200 mV above `min_voltage`, has stopped falling (less than 20 mV in
//! 10 ms) or 500 ms have passed, and only then the switch is opened. The
//! converter goes to the idle voltage. VBUS (`vbus_near_zero`) is read
//! every 5 ms until it is at most 800 mV, for up to 600 ms from the opening
//! of the switch; if it is still above, the answer is
//! `Fault::VbusNotDischarged` and the state is the one the fault procedure
//! sets. With the switch open only the converter goes to the idle voltage.
//! In both cases the current limit goes to the idle current. Without a
//! fault the state is Off, or stays Latched if it was Latched; so an Off in
//! the state Fault clears it.
//!
//! # The fault procedure
//!
//! Every fault opens the switch first. It then counts toward the latch
//! (except `Fault::Overtemperature`), stores `last_fault`, writes the idle
//! voltage, discharges until the converter's output is at most 200 mV above
//! the idle voltage or has stopped falling (less than 20 mV in 10 ms) or 500
//! ms have passed, and writes the idle current. The state is Latched when the
//! fault count has reached `faults_until_latch`, else Fault; the answer is
//! `PowerReport::Fault` of the fault's kind. Failed converter writes in this
//! procedure are ignored.
//!
//! # The tick
//!
//! Every 20 ms, in this order:
//!
//! 1. The link's heartbeat counts up.
//! 2. The watchdog is fed if every watched heartbeat (`Watched`) has changed
//!    within its `max_age`. With nothing watched it is always fed.
//! 3. The load current is read (`PowerSense::current`).
//! 4. The temperature is read, at most every 500 ms (below).
//! 5. The converter's output is read.
//! 6. The current limit is tracked (below).
//! 7. By state:
//!    - Ready: VBUS is read. The first of these that holds is the fault:
//!      the converter's output over the limit (`Fault::ConverterOvervoltage`),
//!      VBUS over the limit (`Fault::VbusOvervoltage`), PPS in the current
//!      limit with the converter's output under vPpsShutdown
//!      (`Fault::PpsBelowMinimum`), a fixed contract in the current limit
//!      for 100 ms (`Fault::Overload`, counted from the start of the
//!      overload, see below), VBUS under the target and outside
//!      the settle window for 100 ms while not in the current limit
//!      (`Fault::VbusOffTarget`). The limits are those of
//!      `PowerConfig::over_limit` and `PowerConfig::settled`. A fault is
//!      sent as an unsolicited `PowerReport::Fault`. With no fault and a
//!      fault count above 0, 30 s in Ready set the count to 0. For PPS, a
//!      change of the current limit flag is published and sent as
//!      `PowerReport::CurrentLimit`.
//!    - Off: VBUS is read (`vbus_near_zero`). Above 800 mV for 100 ms in a
//!      row: `Fault::VbusWithSwitchOpen`.
//!    - Fault, Latched, Rising, Falling: no check.
//! 8. `Converter::tick` runs. An error while Ready is `Fault::ConverterWrite`.
//! 9. The telemetry is published.
//!
//! ## The current limit
//!
//! Only when `Converter::limits_current` is true and there is a current
//! reading, the converter counts as in its limit when
//! `PowerConfig::in_current_limit` says so. It is "limited" (the telemetry's
//! `current_limited`) after 2 ticks in a row. The overload of a fixed
//! contract starts when the converter becomes limited and ends after 1 s
//! without a limited tick, so a sink that loses VBUS in the limit, lets go
//! and draws again goes on with the same overload.
//!
//! ## The temperature
//!
//! `Thermal::temperature` is read at most every 500 ms. `next_thermal` makes
//! the thermal state from it. When the state becomes Overheated with the
//! switch closed, the supervisor goes through the fault procedure
//! (`Fault::Overtemperature`) and reports it. When a change of the thermal
//! state changes the current the caps may offer (`derated_current` of the
//! thermal config in Warning and Overheated, else `max_current`), the new
//! value is published and sent as `PowerReport::CapsChanged`.

use embassy_futures::select::{Either3, select3};
use embassy_sync::blocking_mutex::raw::RawMutex;
use embassy_time::{Duration, Instant, Timer};
use heapless::Vec;

use super::config::{PPS_MIN_LIMIT, PowerConfig, PowerConfigError};
use super::link::{
    Fault, FaultKind, PowerHandle, PowerLink, PowerReport, PowerRequest, PowerState, Seq,
    SupplyRange, Telemetry, ThermalState, transition_timeout,
};
use super::{Converter, Discharge, PowerSense, Thermal, VbusSwitch, Watchdog};
use crate::heartbeat::Heartbeat;
use crate::protect::{CcProtected, DirectPin, OpenAtReset, VbusTvs};
use crate::units::{DeciCelsius, Milliamps, Millivolts};

/// The period of the tick, which keeps its own schedule (`Supervisor::run`).
const TICK: Duration = Duration::from_millis(20);
/// How often `Supervisor::transition` reads the converter's output while it
/// waits for it to settle.
const SETTLE_POLL: Duration = Duration::from_millis(5);
/// How long a Set waits after it closed the switch before it reads VBUS.
const SWITCH_SETTLE: Duration = Duration::from_millis(50);
/// How long an Off waits for VBUS to fall under vSafe0V after the switch
/// opened, in ms: inside tSafe0V (650 ms, Table 4.8).
const VBUS_FALL_TIMEOUT_MS: u64 = 600;
const _: () = assert!(VBUS_FALL_TIMEOUT_MS < crate::spec::SAFE_0V_MAX_MS);
/// `VBUS_FALL_TIMEOUT_MS` as a duration.
const VBUS_FALL_TIMEOUT: Duration = Duration::from_millis(VBUS_FALL_TIMEOUT_MS);
/// How often an Off reads VBUS while it waits for it to fall.
const VBUS_FALL_POLL: Duration = Duration::from_millis(5);
/// The highest VBUS that counts as vSafe0V.
const VSAFE0V: Millivolts = crate::spec::VSAFE_0V_MAX;
/// How long VBUS may stay above vSafe0V in Off, with the switch open, before
/// the tick raises `Fault::VbusWithSwitchOpen`.
const VBUS_PRESENT_GRACE: Duration = Duration::from_millis(100);
/// How far above the target, in mV, the discharge stops; the converter holds
/// the rest.
const DISCHARGE_STOP_MARGIN: u32 = 200;
/// The deadline of the discharges of Off and of a fault, in ms; a Set has its
/// own deadline.
const DISCHARGE_TIMEOUT_MS: u64 = 500;
/// `DISCHARGE_TIMEOUT_MS` as a duration.
const DISCHARGE_TIMEOUT: Duration = Duration::from_millis(DISCHARGE_TIMEOUT_MS);
/// The longest an Off takes: its discharge, then the wait for vSafe0V.
pub(super) const OFF_LONGEST: Duration =
    Duration::from_millis(DISCHARGE_TIMEOUT_MS + VBUS_FALL_TIMEOUT_MS);
/// How often a discharge reads the converter's output.
const DISCHARGE_POLL: Duration = Duration::from_millis(1);
/// How far in mV a reading has to fall within `FALL_WINDOW` to count as still
/// falling. A reading that lost less has stopped falling: the converter holds
/// the output, the discharge cannot pull it lower. The slowest transition the
/// spec allows, vPpsSmallStep (500 mV) in tPpsSrcTransSmall (25 ms), falls ten
/// times faster: 20 mV per ms against 2 mV per ms.
const FALL_MV: u32 = 20;
/// The window of `FALL_MV`.
const FALL_WINDOW: Duration = Duration::from_millis(10);
/// How many ticks in a row the converter has to run into the limit
/// (`PowerConfig::in_current_limit`) to count as limited: one wrong current
/// reading alone cannot do it.
const LIMITED_TICKS: u8 = 2;
/// How long a fixed contract has to be held in the limit to be an overload.
/// The limit reached again within `OVERLOAD_RELEASE` of the last time goes on
/// with the same overload: a sink that loses VBUS in the limit, detaches, lets
/// go and draws again would otherwise never stay in it long enough.
const OVERLOAD_GRACE: Duration = Duration::from_millis(100);
/// How long without a limited tick ends the overload of a fixed contract.
const OVERLOAD_RELEASE: Duration = Duration::from_secs(1);
/// How long VBUS may be under its target's settle window in Ready, out of the
/// current limit, before it is `Fault::VbusOffTarget`: a supply that cannot
/// hold the contract.
const UNDERVOLTAGE_GRACE: Duration = Duration::from_millis(100);
/// How long in Ready, with no fault, before the fault count starts over.
const FAULT_COUNT_RESET: Duration = Duration::from_secs(30);
/// The least time between two reads of the temperature sensor.
const TEMPERATURE_INTERVAL: Duration = Duration::from_millis(500);
/// The most heartbeats the supervisor watches for the watchdog (`Watched`).
const MAX_WATCHED: usize = 4;

/// The supervisor of one port's power path. `new` builds it, `run` drives it
/// in a task of its own; what it checks and when is in the `power` module
/// docs.
pub struct Supervisor<'a, M: RawMutex, S, D, C, P, T, W> {
    /// The link to the engine and to downstream.
    link: &'a PowerLink<M>,
    /// The parts of the power path.
    path: PowerPath<S, D, C, P, T, W>,
    /// The validated config.
    config: PowerConfig,
    /// The heartbeats the watchdog depends on.
    watched: Vec<HeartbeatAge<'a>, MAX_WATCHED>,
    /// The supervisor's state (`Telemetry::state`).
    state: PowerState,
    /// The converter took its idle settings at start: until then the switch
    /// never closes, whatever the latch says.
    converter_ok: bool,
    /// The voltage the supervisor settles at or holds; the idle voltage when
    /// there is no contract.
    target: Millivolts,
    /// The current limit programmed in the converter; the idle current when
    /// there is no contract.
    limit: Milliamps,
    /// The present contract is a PPS APDO with this vPpsShutdown: Current
    /// Limit is a mode, not a fault, above it. It is `None` for a fixed
    /// contract and without a contract.
    pps: Option<Millivolts>,
    /// The last load current read. It is `None` without a current sensor.
    current: Option<Milliamps>,
    /// The last reading of the converter's output.
    converter_reading: Millivolts,
    /// The last reading of VBUS.
    vbus_reading: Millivolts,
    /// How many ticks in a row the converter was in its current limit
    /// (`LIMITED_TICKS`).
    limited_ticks: u8,
    /// Since when the converter counts as limited. It is `None` while it does
    /// not.
    limited_since: Option<Instant>,
    /// When the overload under way in a fixed contract started. It is `None`
    /// if there is none.
    overload_since: Option<Instant>,
    /// When the limit was last reached (`OVERLOAD_RELEASE`). It is `None` if
    /// it was not, or the overload ended.
    limited_last: Option<Instant>,
    /// Since when VBUS is low in Ready: under the target and outside the
    /// settle window, not in the current limit. It is `None` while it is not.
    low_since: Option<Instant>,
    /// The current limit flag last sent as `PowerReport::CurrentLimit` (PPS).
    current_limit_reported: bool,
    /// The faults counted toward the latch (`Telemetry::fault_count`).
    fault_count: u32,
    /// The last fault, kept until the next one. It is `None` before the
    /// first.
    last_fault: Option<Fault>,
    /// Since when VBUS is above vSafe0V in Off. It is `None` while it is not.
    vbus_present_since: Option<Instant>,
    /// When the state became Ready, for `FAULT_COUNT_RESET`. It is `None`
    /// outside Ready and once the count was reset.
    ready_since: Option<Instant>,
    /// The last temperature read. It is `None` if the sensor read nothing
    /// sane.
    temperature: Option<DeciCelsius>,
    /// When the temperature was last read. It is `None` before the first
    /// read.
    temperature_read_at: Option<Instant>,
    /// The thermal state (`Telemetry::thermal`).
    thermal: ThermalState,
    /// How long the last Set took to Ready. It is `None` before the first.
    last_transition: Option<Duration>,
    /// How many Sets took longer than their `within`.
    late_transitions: u32,
}

impl<'a, M, S, D, C, P, T, W> Supervisor<'a, M, S, D, C, P, T, W>
where
    M: RawMutex,
    S: VbusSwitch + OpenAtReset + DirectPin,
    D: Discharge + DirectPin,
    C: Converter,
    P: PowerSense,
    T: Thermal,
    W: Watchdog,
{
    /// Builds the supervisor over `path`: opens the switch and turns the
    /// discharge off. Returns the supervisor and the engine's handle on `link`.
    ///
    /// `_board` declares what the readings cannot show: a TVS on VBUS and
    /// protected CC lines. At most 4 heartbeats are watched.
    ///
    /// # Errors
    ///
    /// Returns `Err` with the error of `PowerConfig::validate` if `config`
    /// fails it, and `PowerConfigError::TooManyWatched` if more than 4
    /// heartbeats are given.
    pub fn new<B: VbusTvs + CcProtected>(
        link: &'a PowerLink<M>,
        mut path: PowerPath<S, D, C, P, T, W>,
        _board: B,
        config: PowerConfig,
        watched: &[Watched<'a>],
    ) -> Result<(Self, PowerHandle<'a, M>), PowerConfigError> {
        config.validate()?;
        if watched.len() > MAX_WATCHED {
            return Err(PowerConfigError::TooManyWatched);
        }
        link.range.lock(|range| {
            range.set(Some(SupplyRange {
                min_voltage: config.min_voltage,
                max_voltage: config.max_voltage,
                max_current: config.max_current,
            }))
        });
        path.switch.open();
        path.discharge.set(false);
        let now = Instant::now();
        let watched = watched
            .iter()
            .map(|&watched| HeartbeatAge {
                watched,
                last: watched.heartbeat.count(),
                changed_at: now,
            })
            .collect();
        let supervisor = Supervisor {
            link,
            path,
            config,
            watched,
            state: PowerState::Latched,
            converter_ok: false,
            target: config.idle_voltage,
            limit: config.idle_current,
            pps: None,
            current: None,
            converter_reading: Millivolts(0),
            vbus_reading: Millivolts(0),
            limited_ticks: 0,
            limited_since: None,
            overload_since: None,
            limited_last: None,
            low_since: None,
            current_limit_reported: false,
            fault_count: 0,
            last_fault: None,
            vbus_present_since: None,
            ready_since: None,
            temperature: None,
            temperature_read_at: None,
            thermal: ThermalState::Unknown,
            last_transition: None,
            late_transitions: 0,
        };
        Ok((supervisor, PowerHandle::new(link)))
    }

    /// Drives the supervisor and never returns. It starts as described in the
    /// module docs, then handles requests and ticks.
    ///
    /// The tick keeps its own schedule: requests coming faster than `TICK` (a
    /// PPS sink stepping its voltage) must not starve the watchdog and the
    /// checks of the output.
    pub async fn run(&mut self) -> ! {
        self.start().await;
        self.path.watchdog.start();
        let mut next_tick = Instant::now() + TICK;
        loop {
            match select3(
                self.link.requests.receive(),
                Timer::at(next_tick),
                self.link.clear_latch.wait(),
            )
            .await
            {
                Either3::First((seq, request)) => self.handle(seq, request).await,
                Either3::Second(()) => {}
                Either3::Third(()) => self.clear_latch().await,
            }
            if Instant::now() >= next_tick {
                self.tick().await;
                next_tick = Instant::now() + TICK;
            }
        }
    }

    /// Brings the supervisor to its first state: the converter waits at idle
    /// with the switch open. When it does not take that, the switch never
    /// closes. VBUS present now is a self test failing: something else drives
    /// the port.
    async fn start(&mut self) {
        self.converter_ok = self.init_converter().await;
        if !self.converter_ok {
            self.last_fault = Some(Fault::ConverterWrite);
        } else {
            let vbus = self.read_vbus_open().await;
            if vbus > VSAFE0V {
                self.last_fault = Some(Fault::VbusWithSwitchOpen);
            } else {
                self.state = PowerState::Off;
            }
        }
        self.publish();
    }

    /// Writes the idle voltage and the idle current to the converter. Returns
    /// whether the converter took both.
    async fn init_converter(&mut self) -> bool {
        let voltage = self
            .path
            .converter
            .set_voltage(self.config.idle_voltage)
            .await;
        let current = self
            .path
            .converter
            .set_current_limit(self.config.idle_current)
            .await;
        voltage.is_ok() && current.is_ok()
    }

    /// Clears the latch (`PowerLink::clear_latch`) when the state is Latched:
    /// the converter writes of the start are repeated if they failed, and the
    /// fault count and the state go back to 0 and Off. If the writes fail
    /// again nothing changes.
    async fn clear_latch(&mut self) {
        if self.state != PowerState::Latched {
            return;
        }
        if !self.converter_ok {
            self.converter_ok = self.init_converter().await;
            if !self.converter_ok {
                return;
            }
        }
        self.fault_count = 0;
        self.state = PowerState::Off;
        self.publish();
    }

    /// Handles one request: publishes the telemetry, then sends the answer
    /// under the request's number `seq`.
    async fn handle(&mut self, seq: Seq, request: PowerRequest) {
        let report = match request {
            PowerRequest::Set {
                voltage,
                current,
                pps,
                within,
            } => self.set(voltage, current, pps, within).await,
            PowerRequest::Off => self.off().await,
        };
        // The telemetry first: whoever gets the answer reads it next.
        self.publish();
        self.link.answer(seq, report);
    }

    /// Handles a Set: the output goes to `voltage`, the converter's transition
    /// with its discharge under one deadline, `TRANSITION_TIMEOUT` (`within`
    /// plus a margin when that is longer, for EPR), past which it is a fault.
    /// `within`, the spec's time for it, only counts the transition late when
    /// missed: the spec puts it on the supply and ties nothing of the protocol
    /// to it, so a slower supply charges on and the telemetry says it is out
    /// of spec. Closing the switch (vSafe5V on, never a transition under a
    /// contract) adds `SWITCH_SETTLE`.
    async fn set(
        &mut self,
        voltage: Millivolts,
        current: Milliamps,
        pps: Option<Millivolts>,
        within: Duration,
    ) -> PowerReport {
        let started = Instant::now();
        let deadline = started + transition_timeout(within);
        // A refusal opens nothing: no fault of its own, `last_fault` keeps
        // the one behind it.
        if matches!(self.state, PowerState::Fault | PowerState::Latched) {
            return PowerReport::Fault(FaultKind::Other);
        }
        if self.thermal == ThermalState::Overheated {
            return PowerReport::Fault(Fault::Overtemperature.kind());
        }
        if !(self.config.min_voltage..=self.config.max_voltage).contains(&voltage) {
            return PowerReport::Fault(FaultKind::Other);
        }
        let switch_was_open = !self.path.switch.is_closed();
        if switch_was_open && self.read_vbus_open().await > VSAFE0V {
            return self.fault(Fault::VbusWithSwitchOpen).await;
        }

        self.pps = pps;
        let limit = if pps.is_some() {
            current.clamp(PPS_MIN_LIMIT, self.config.max_current)
        } else {
            self.config.fixed_limit(current)
        };
        if self.path.converter.set_current_limit(limit).await.is_err() {
            return self.fault(Fault::ConverterWrite).await;
        }
        self.limit = limit;
        self.low_since = None;
        self.overload_since = None;
        self.limited_last = None;
        let from = self.target;
        self.target = voltage;
        self.state = if voltage >= from {
            PowerState::Rising
        } else {
            PowerState::Falling
        };
        self.ready_since = None;
        self.publish();

        if self.path.converter.set_voltage(voltage).await.is_err() {
            return self.fault(Fault::ConverterWrite).await;
        }
        if let Err(reason) = self.transition(deadline).await {
            return self.fault_or_overload(reason).await;
        }

        if switch_was_open {
            self.path.switch.close();
            Timer::after(SWITCH_SETTLE).await;
        }
        let vbus = self.read_vbus().await;
        if !self.config.settled(vbus, voltage) && !(pps.is_some() && self.at_current_limit()) {
            return self.fault_or_overload(Fault::VbusOffTarget).await;
        }
        self.state = PowerState::Ready;
        self.ready_since = Some(Instant::now());
        let took = started.elapsed();
        self.last_transition = Some(took);
        if took > within {
            self.late_transitions += 1;
        }
        PowerReport::Ready
    }

    /// Handles an Off: opens the switch only after the port was discharged
    /// through it, as behind the switch there may be no more than a bleeder.
    /// Then VBUS has to fall under vSafe0V within tSafe0V.
    async fn off(&mut self) -> PowerReport {
        let latched = self.state == PowerState::Latched;
        let mut report = PowerReport::Ready;
        if self.path.switch.is_closed() {
            self.state = PowerState::Falling;
            self.ready_since = None;
            self.publish();
            let _ = self
                .path
                .converter
                .set_voltage(self.config.min_voltage)
                .await;
            self.discharge_to(self.config.min_voltage).await;
            self.path.switch.open();
            let opened = Instant::now();
            let _ = self
                .path
                .converter
                .set_voltage(self.config.idle_voltage)
                .await;
            let mut vbus = self.read_vbus_open().await;
            while vbus > VSAFE0V && opened.elapsed() < VBUS_FALL_TIMEOUT {
                Timer::after(VBUS_FALL_POLL).await;
                vbus = self.read_vbus_open().await;
            }
            if vbus > VSAFE0V {
                report = self.fault(Fault::VbusNotDischarged).await;
            }
        } else {
            let _ = self
                .path
                .converter
                .set_voltage(self.config.idle_voltage)
                .await;
        }
        let _ = self
            .path
            .converter
            .set_current_limit(self.config.idle_current)
            .await;
        // The Off telemetry carries a reading taken with the switch open.
        self.current = self.path.sense.current().await;
        self.forget_output();
        if report == PowerReport::Ready {
            self.state = if latched {
                PowerState::Latched
            } else {
                PowerState::Off
            };
        }
        report
    }

    /// Puts what the supervisor keeps about the output back to idle once the
    /// converter is there: the limit and the target, the timers of a powered
    /// output, the PPS mode and its Current Limit report. `off` and `fault`
    /// end with it.
    fn forget_output(&mut self) {
        self.limit = self.config.idle_current;
        self.target = self.config.idle_voltage;
        self.vbus_present_since = None;
        self.ready_since = None;
        self.pps = None;
        self.current_limit_reported = false;
    }

    /// Handles a fault `reason` (module docs, "The fault procedure"): opens
    /// the switch first, then brings the converter back to idle. Returns the
    /// report for the fault.
    async fn fault(&mut self, reason: Fault) -> PowerReport {
        self.path.switch.open();
        // Overtemperature clears itself once the converter cools down, so it
        // never counts toward the latch.
        if reason != Fault::Overtemperature {
            self.fault_count += 1;
        }
        self.last_fault = Some(reason);
        let _ = self
            .path
            .converter
            .set_voltage(self.config.idle_voltage)
            .await;
        self.discharge_to(self.config.idle_voltage).await;
        let _ = self
            .path
            .converter
            .set_current_limit(self.config.idle_current)
            .await;
        self.forget_output();
        self.limited_ticks = 0;
        self.limited_since = None;
        self.overload_since = None;
        self.limited_last = None;
        self.low_since = None;
        self.state = if self.fault_count >= self.config.faults_until_latch {
            PowerState::Latched
        } else {
            PowerState::Fault
        };
        self.publish();
        PowerReport::Fault(reason.kind())
    }

    /// Handles a failed settle or VBUS check: in the current limit right now,
    /// the sink takes more than the limit and that is the reason.
    async fn fault_or_overload(&mut self, reason: Fault) -> PowerReport {
        self.current = self.path.sense.current().await;
        self.read_converter().await;
        if self.at_current_limit() {
            self.overload_fault().await
        } else {
            self.fault(reason).await
        }
    }

    /// Handles `Fault::Overload`: the converter no longer counts as limited,
    /// and the fault procedure runs.
    async fn overload_fault(&mut self) -> PowerReport {
        self.limited_ticks = 0;
        self.limited_since = None;
        self.fault(Fault::Overload).await
    }

    /// Brings the converter's output to the target by `deadline`. Returns `Err`
    /// with `Fault::ConverterOvervoltage` or `Fault::ConverterNotSettled` if it
    /// does not get there. Down from where the output reads, not from the last
    /// target (a write that failed in a fault left it higher): a reading over
    /// the target and out of the settle window gets the discharge, which runs
    /// until the reading is within `DISCHARGE_STOP_MARGIN` (the converter holds
    /// the rest), or stops falling (the converter already holds it: a reading
    /// still high is the reading's error, and the settle window says whether
    /// that passes), or the deadline. A step already in the window (a PPS
    /// sink's 20 mV, with the shunt drop over the target under load) needs
    /// none: 25 ms, tPpsSrcTransSmall, allow no waiting for a discharge that
    /// cannot go lower.
    async fn transition(&mut self, deadline: Instant) -> Result<(), Fault> {
        let mut discharge: Option<Falling> = None;
        let mut discharged = false;
        loop {
            let reading = self.read_converter().await;
            let now = Instant::now();
            let settled = self.config.settled(reading, self.target);
            if let Some(falling) = &mut discharge {
                if reading.0 <= self.target.0 + DISCHARGE_STOP_MARGIN
                    || !falling.still(reading, now)
                {
                    self.path.discharge.set(false);
                    discharge = None;
                    discharged = true;
                } else if now >= deadline {
                    self.path.discharge.set(false);
                    return if settled {
                        Ok(())
                    } else {
                        Err(Fault::ConverterNotSettled)
                    };
                } else {
                    Timer::after(DISCHARGE_POLL).await;
                    continue;
                }
            }
            // Over the window from above: the old voltage, not an
            // overvoltage, until the discharge has done what it can.
            if reading > self.target && !settled && !discharged {
                self.path.discharge.set(true);
                discharge = Some(Falling::from(reading, now));
                Timer::after(DISCHARGE_POLL).await;
                continue;
            }
            if self.config.over_limit(reading, self.target) {
                return Err(Fault::ConverterOvervoltage);
            }
            if settled {
                return Ok(());
            }
            // PPS in Current Limit mode: the load sets the output
            // (4.1.3.2.2), the set-point is there once the current is at
            // the limit. Waiting for the voltage held PS_RDY back 310 ms
            // with a phone.
            if let Some(shutdown) = self.pps {
                self.current = self.path.sense.current().await;
                if self.at_current_limit() && reading >= shutdown {
                    return Ok(());
                }
            }
            if now >= deadline {
                return Err(Fault::ConverterNotSettled);
            }
            Timer::after(SETTLE_POLL).await;
        }
    }

    /// Discharges the converter's output for Off and a fault: down to the
    /// target's margin, or until the converter holds the output, or
    /// `DISCHARGE_TIMEOUT`.
    async fn discharge_to(&mut self, target: Millivolts) {
        let deadline = Instant::now() + DISCHARGE_TIMEOUT;
        let mut falling = Falling::from(self.read_converter().await, Instant::now());
        self.path.discharge.set(true);
        loop {
            let reading = self.read_converter().await;
            let now = Instant::now();
            if reading.0 <= target.0 + DISCHARGE_STOP_MARGIN
                || !falling.still(reading, now)
                || now >= deadline
            {
                break;
            }
            Timer::after(DISCHARGE_POLL).await;
        }
        self.path.discharge.set(false);
    }

    /// Reads the converter's output and keeps it as `converter_reading`.
    async fn read_converter(&mut self) -> Millivolts {
        self.converter_reading = self.path.sense.converter().await;
        self.converter_reading
    }

    /// Reads VBUS and keeps it as `vbus_reading`.
    async fn read_vbus(&mut self) -> Millivolts {
        self.vbus_reading = self.path.sense.vbus().await;
        self.vbus_reading
    }

    /// Reads VBUS with the switch open, for the vSafe0V checks, and keeps it as
    /// `vbus_reading`.
    async fn read_vbus_open(&mut self) -> Millivolts {
        self.vbus_reading = self.path.sense.vbus_near_zero().await;
        self.vbus_reading
    }

    /// Whether the converter is in its current limit now, by
    /// `PowerConfig::in_current_limit` on the last readings. `false` without
    /// a current reading or without `Converter::limits_current`.
    ///
    /// The easier exit (90 %, half the drop) is only for PPS, where every
    /// change of the flag is an Alert: a fixed 5 A contract's limit sits only
    /// its margin above (5.5 A with 10 %), so 90 % of it is under the contract
    /// and a sink back at 5 A after a spike would stay "limited" into an
    /// overload fault.
    fn at_current_limit(&self) -> bool {
        let Some(current) = self.current else {
            return false;
        };
        let limited = self.limited_since.is_some() && self.pps.is_some();
        self.path.converter.limits_current()
            && self.config.in_current_limit(
                current,
                self.limit,
                self.converter_reading,
                self.target,
                limited,
            )
    }

    /// Counts the ticks in the current limit and sets `limited_since`,
    /// `overload_since` and `limited_last` from them (module docs, "The
    /// current limit").
    fn track_current_limit(&mut self) {
        if self.at_current_limit() {
            self.limited_ticks = self.limited_ticks.saturating_add(1);
        } else {
            self.limited_ticks = 0;
        }
        let limited = self.limited_ticks >= LIMITED_TICKS;
        let now = Instant::now();
        if limited && self.limited_since.is_none() {
            self.limited_since = Some(now);
        } else if !limited {
            self.limited_since = None;
        }
        if limited {
            self.overload_since.get_or_insert(now);
            self.limited_last = Some(now);
        } else if self
            .limited_last
            .is_some_and(|last| now - last >= OVERLOAD_RELEASE)
        {
            self.overload_since = None;
            self.limited_last = None;
        }
    }

    /// The most current the caps may offer now: `derated_current` in Warning
    /// and Overheated, else `max_current`.
    fn allowed_current(&self) -> Milliamps {
        match self.thermal {
            ThermalState::Warning | ThermalState::Overheated => self.config.thermal.derated_current,
            ThermalState::Unknown | ThermalState::Normal => self.config.max_current,
        }
    }

    /// Reads the temperature at most every `TEMPERATURE_INTERVAL` and acts on
    /// a change of the thermal state (module docs, "The temperature").
    async fn check_temperature(&mut self) {
        if self
            .temperature_read_at
            .is_some_and(|at| at.elapsed() < TEMPERATURE_INTERVAL)
        {
            return;
        }
        self.temperature_read_at = Some(Instant::now());
        self.temperature = self.path.thermal.temperature().await;
        let thermal = next_thermal(self.thermal, self.temperature, &self.config);
        if thermal == self.thermal {
            return;
        }
        let was_allowed = self.allowed_current();
        self.thermal = thermal;
        if thermal == ThermalState::Overheated && self.path.switch.is_closed() {
            let report = self.fault(Fault::Overtemperature).await;
            self.link.report(report);
        }
        let allowed = self.allowed_current();
        if allowed != was_allowed {
            self.publish();
            self.link.report(PowerReport::CapsChanged {
                max_current: allowed,
            });
        }
    }

    /// Feeds the watchdog if every watched heartbeat changed within its
    /// `max_age`.
    fn feed_watchdog(&mut self) {
        let now = Instant::now();
        let mut alive = true;
        for age in self.watched.iter_mut() {
            let count = age.watched.heartbeat.count();
            if count != age.last {
                age.last = count;
                age.changed_at = now;
            }
            alive &= now - age.changed_at < age.watched.max_age;
        }
        if alive {
            self.path.watchdog.feed();
        }
    }

    /// Runs one tick (module docs, "The tick").
    async fn tick(&mut self) {
        self.link.heartbeat.beat();
        self.feed_watchdog();
        self.current = self.path.sense.current().await;
        self.check_temperature().await;
        let converter = self.read_converter().await;
        self.track_current_limit();
        match self.state {
            PowerState::Ready => {
                let vbus = self.read_vbus().await;
                let limited = self.limited_since.is_some();
                let low = !limited && vbus < self.target && !self.config.settled(vbus, self.target);
                if !low {
                    self.low_since = None;
                } else if self.low_since.is_none() {
                    self.low_since = Some(Instant::now());
                }
                let report = if self.config.over_limit(converter, self.target) {
                    Some(self.fault(Fault::ConverterOvervoltage).await)
                } else if self.config.over_limit(vbus, self.target) {
                    Some(self.fault(Fault::VbusOvervoltage).await)
                } else if limited && self.pps.is_some_and(|shutdown| converter < shutdown) {
                    Some(self.fault(Fault::PpsBelowMinimum).await)
                } else if self.pps.is_none()
                    && limited
                    && self
                        .overload_since
                        .is_some_and(|since| since.elapsed() >= OVERLOAD_GRACE)
                {
                    Some(self.overload_fault().await)
                } else if self
                    .low_since
                    .is_some_and(|since| since.elapsed() >= UNDERVOLTAGE_GRACE)
                {
                    Some(self.fault(Fault::VbusOffTarget).await)
                } else {
                    if self.fault_count > 0
                        && self
                            .ready_since
                            .is_some_and(|since| since.elapsed() >= FAULT_COUNT_RESET)
                    {
                        self.fault_count = 0;
                        self.ready_since = None;
                    }
                    None
                };
                if let Some(report) = report {
                    self.link.report(report);
                }
                if self.state == PowerState::Ready
                    && self.pps.is_some()
                    && limited != self.current_limit_reported
                {
                    self.current_limit_reported = limited;
                    self.publish();
                    self.link
                        .report(PowerReport::CurrentLimit { active: limited });
                }
            }
            PowerState::Off => {
                let vbus = self.read_vbus_open().await;
                if vbus <= VSAFE0V {
                    self.vbus_present_since = None;
                } else {
                    let since = *self.vbus_present_since.get_or_insert(Instant::now());
                    if since.elapsed() >= VBUS_PRESENT_GRACE {
                        let report = self.fault(Fault::VbusWithSwitchOpen).await;
                        self.link.report(report);
                    }
                }
            }
            PowerState::Fault | PowerState::Latched | PowerState::Rising | PowerState::Falling => {}
        }
        let telemetry = self.telemetry();
        if self.path.converter.tick(&telemetry).await.is_err() && self.state == PowerState::Ready {
            let report = self.fault(Fault::ConverterWrite).await;
            self.link.report(report);
        }
        self.publish();
    }

    /// Builds the telemetry from what the supervisor knows now.
    fn telemetry(&self) -> Telemetry {
        let switch_closed = self.path.switch.is_closed();
        Telemetry {
            state: self.state,
            switch_closed,
            target: self.target,
            converter: self
                .path
                .sense
                .average_converter()
                .unwrap_or(self.converter_reading),
            vbus: if switch_closed {
                let vbus = self.path.sense.average_vbus();
                self.path.sense.port_vbus(vbus.unwrap_or(self.vbus_reading))
            } else {
                self.vbus_reading
            },
            limit: self.limit,
            // The window average smooths a pulsing load. With the switch
            // open nothing flows, so the lower of the two: the average still
            // holds the charge current for a window after the detach, and a
            // single tick can carry a board's corrupted read.
            current: match (
                switch_closed,
                self.current,
                self.path.sense.average_current(),
            ) {
                (true, current, average) => average.or(current),
                (false, Some(current), Some(average)) => Some(current.min(average)),
                (false, current, _) => current,
            },
            current_limited: self.limited_since.is_some(),
            fault_count: self.fault_count,
            last_fault: self.last_fault,
            temperature: self.temperature,
            thermal: self.thermal,
            allowed_current: self.allowed_current(),
            last_transition: self.last_transition,
            late_transitions: self.late_transitions,
            at: Instant::now(),
        }
    }

    /// Publishes the telemetry on the link.
    fn publish(&self) {
        self.link.publish(self.telemetry());
    }
}

/// Gives the next thermal state from the state `now` and a temperature
/// `reading`, with hysteresis: a sensor lost while overheated must not switch
/// the port back on.
pub fn next_thermal(
    now: ThermalState,
    reading: Option<DeciCelsius>,
    config: &PowerConfig,
) -> ThermalState {
    let t = &config.thermal;
    match (reading, now) {
        // A sensor lost while hot keeps what it last said.
        (None, ThermalState::Overheated) => ThermalState::Overheated,
        (None, ThermalState::Warning) => ThermalState::Warning,
        (None, _) => ThermalState::Unknown,
        (Some(temperature), _) if temperature >= t.overheat => ThermalState::Overheated,
        (Some(temperature), ThermalState::Overheated) if temperature >= t.cooled => {
            ThermalState::Overheated
        }
        (Some(temperature), _) if temperature >= t.warning => ThermalState::Warning,
        (Some(temperature), ThermalState::Warning | ThermalState::Overheated)
            if temperature >= t.warning_clear =>
        {
            ThermalState::Warning
        }
        (Some(_), _) => ThermalState::Normal,
    }
}

/// The parts of a power path, handed to `Supervisor::new`. The supervisor
/// owns them from then on.
pub struct PowerPath<S, D, C, P, T, W> {
    /// The VBUS switch.
    pub switch: S,
    /// The discharge.
    pub discharge: D,
    /// The converter.
    pub converter: C,
    /// The readings.
    pub sense: P,
    /// The temperature sensor.
    pub thermal: T,
    /// The hardware watchdog.
    pub watchdog: W,
}

/// A task the hardware watchdog is fed for only while its heartbeat moves.
/// Only the tasks given to `Supervisor::new` are watched: a hung task whose
/// heartbeat is not among them goes unseen.
#[derive(Clone, Copy)]
pub struct Watched<'a> {
    /// The task's heartbeat.
    pub heartbeat: &'a Heartbeat,
    /// How long the heartbeat's count may stay the same. After that the
    /// watchdog is no longer fed.
    pub max_age: Duration,
}

/// A watched heartbeat with the last count seen and when it changed.
struct HeartbeatAge<'a> {
    /// The heartbeat and its `max_age`.
    watched: Watched<'a>,
    /// The last count read.
    last: u32,
    /// When the count was last seen to change.
    changed_at: Instant,
}

/// A reading on its way down under the discharge.
struct Falling {
    /// The reading the fall is measured from: the first, then each one that
    /// fell `FALL_MV` or more under the one before it.
    reference: Millivolts,
    /// When `reference` was taken.
    since: Instant,
}

impl Falling {
    /// Starts watching the fall at `reading`, taken at `now`.
    fn from(reading: Millivolts, now: Instant) -> Self {
        Falling {
            reference: reading,
            since: now,
        }
    }

    /// Whether the output is still falling at `reading`, taken at `now`: it
    /// fell `FALL_MV` or more under the reference, or `FALL_WINDOW` has not
    /// passed since the reference was taken.
    fn still(&mut self, reading: Millivolts, now: Instant) -> bool {
        if reading.0 + FALL_MV <= self.reference.0 {
            self.reference = reading;
            self.since = now;
            return true;
        }
        now - self.since < FALL_WINDOW
    }
}
