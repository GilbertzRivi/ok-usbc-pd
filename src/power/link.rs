//! The link between the supervisor and the source engine: the engine sends a
//! `PowerRequest` through its `PowerHandle` and gets a `PowerReport` back;
//! the supervisor also reports on its own (a fault found by the tick, the
//! current limit, thermal derating) and publishes `Telemetry`. The types a
//! report and the telemetry are made of (`Fault`, `FaultKind`, `PowerState`,
//! `ThermalState`) and `SupplyRange` are here too. Part of feature `source`.

use core::cell::Cell;
use core::sync::atomic::{AtomicU32, Ordering};

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::RawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, with_timeout};

use crate::heartbeat::Heartbeat;
use crate::units::{DeciCelsius, Milliamps, Millivolts};

/// The capacity of the report queue (`PowerLink::reports`). A report that does
/// not fit is dropped.
const REPORTS: usize = 4;

/// Every request carries a number and its answer carries it back, so the
/// engine never takes the answer to an earlier request as its own: the
/// supervisor can be busy with that one longer than the engine waits.
pub(crate) type Seq = u32;
/// The `Seq` of a report that answers no request (`PowerLink::report`).
const UNSOLICITED: Seq = 0;

/// The engine gives up after this: the sink's PSTransitionTimer runs out
/// at 450 ms (tPSTransition) from the Accept, less tSrcTransition before
/// the request. A Set faults earlier (`TRANSITION_TIMEOUT`), so this is the
/// net under a stuck supervisor.
const REQUEST_TIMEOUT: Duration = Duration::from_millis(400);
/// The supervisor's deadline for a Set: one not at its target by then is a
/// fault; the answer is still in time for the engine and the sink.
pub(crate) const TRANSITION_TIMEOUT: Duration = Duration::from_millis(350);
/// Added to the `within` of a Set that is longer than SPR's (an EPR
/// transition, tSrcReady 720 ms, Table 4.6) for the supervisor's deadline
/// (`transition_timeout`): the PS_RDY still goes out before the EPR sink's
/// tPSTransition (830 ms at least) less tSrcTransition.
const TRANSITION_MARGIN: Duration = Duration::from_millis(30);
/// Added to the `within` of such a Set for the engine's timeout
/// (`request_timeout`), as `TRANSITION_MARGIN` is for the supervisor's
/// deadline, and to the longest Off.
const REQUEST_MARGIN: Duration = Duration::from_millis(70);

/// The channels between one supervisor and one engine: the requests and
/// reports, the latest telemetry, the latch clear, the supervisor's heartbeat
/// and the supply range. `M` is the raw mutex of the embassy primitives
/// inside.
pub struct PowerLink<M: RawMutex> {
    /// The request of the engine, with its number. One at a time.
    pub(crate) requests: Channel<M, (Seq, PowerRequest), 1>,
    /// The reports for the engine, each with the number of the request it
    /// answers, or `UNSOLICITED`.
    pub(crate) reports: Channel<M, (Seq, PowerReport), REPORTS>,
    /// Signaled by `PowerLink::clear_latch`.
    pub(crate) clear_latch: Signal<M, ()>,
    /// The telemetry `publish` stored last. It is `None` until the first.
    pub(crate) telemetry: Mutex<M, Cell<Option<Telemetry>>>,
    /// The supervisor's heartbeat, `PowerLink::heartbeat`.
    pub(crate) heartbeat: Heartbeat,
    /// The supply range of the supervisor's config. It is `None` until the
    /// supervisor is built.
    pub(crate) range: Mutex<M, Cell<Option<SupplyRange>>>,
    /// The number of the next request (`PowerHandle::set`); never
    /// `UNSOLICITED`.
    next_seq: AtomicU32,
}

impl<M: RawMutex> PowerLink<M> {
    /// An empty link: no telemetry and no range yet.
    pub const fn new() -> Self {
        PowerLink {
            requests: Channel::new(),
            reports: Channel::new(),
            clear_latch: Signal::new(),
            telemetry: Mutex::new(Cell::new(None)),
            heartbeat: Heartbeat::new(),
            range: Mutex::new(Cell::new(None)),
            next_seq: AtomicU32::new(UNSOLICITED + 1),
        }
    }

    /// What the supervisor read and decided last. Returns `None` until the
    /// supervisor has read its sensors once.
    pub fn telemetry(&self) -> Option<Telemetry> {
        self.telemetry.lock(Cell::get)
    }

    /// Lets the switch close again after the latch (a button, the UI).
    pub fn clear_latch(&self) {
        self.clear_latch.signal(());
    }

    /// The supervisor's heartbeat: it counts up on every tick.
    pub fn heartbeat(&self) -> &Heartbeat {
        &self.heartbeat
    }

    /// Stores `telemetry` as the latest.
    pub(crate) fn publish(&self, telemetry: Telemetry) {
        self.telemetry.lock(|cell| cell.set(Some(telemetry)));
    }

    /// Queues a report that answers no request. It never blocks: a request
    /// drains stale reports first, and a Fault from the tick must not stall the
    /// supervisor when nobody listens.
    pub(crate) fn report(&self, report: PowerReport) {
        let _ = self.reports.try_send((UNSOLICITED, report));
    }

    /// Queues the answer to request `seq`. It never blocks; a report that does
    /// not fit is dropped.
    pub(crate) fn answer(&self, seq: Seq, report: PowerReport) {
        let _ = self.reports.try_send((seq, report));
    }
}

impl<M: RawMutex> Default for PowerLink<M> {
    fn default() -> Self {
        Self::new()
    }
}

/// The engine's side of the supervisor: `Supervisor::new` hands it out with
/// the supervisor, and it goes to `Source::new`.
pub struct PowerHandle<'a, M: RawMutex> {
    /// The channels to the supervisor.
    link: &'a PowerLink<M>,
}

impl<'a, M: RawMutex> PowerHandle<'a, M> {
    /// A handle on `link`.
    pub(crate) fn new(link: &'a PowerLink<M>) -> Self {
        PowerHandle { link }
    }

    /// Sends `request` and waits for the answer to it. Reports left over from
    /// earlier requests (Off on a detach gets an answer too) are dropped first;
    /// a late answer to an earlier request, or a Fault the tick reports
    /// meanwhile, is no answer. A fault seen before or meanwhile names the
    /// refusal that follows it. A Current Limit report dropped here is in the
    /// telemetry.
    ///
    /// # Errors
    ///
    /// Returns `Err` with `PowerError::Fault` if the supervisor answered with a
    /// fault or refused, and `NoAnswer` if it did not answer in time.
    pub async fn set(&mut self, request: PowerRequest) -> Result<(), PowerError> {
        let mut seen = None;
        while let Ok((from, report)) = self.link.reports.try_receive() {
            if let (UNSOLICITED, PowerReport::Fault(kind)) = (from, report) {
                seen = Some(kind);
            }
        }
        let seq = self.link.next_seq.load(Ordering::Relaxed);
        self.link
            .next_seq
            .store(seq.wrapping_add(1).max(UNSOLICITED + 1), Ordering::Relaxed);
        let timeout = request_timeout(&request);
        self.link.requests.send((seq, request)).await;
        let deadline = Instant::now() + timeout;
        loop {
            let left = deadline
                .checked_duration_since(Instant::now())
                .ok_or(PowerError::NoAnswer)?;
            match with_timeout(left, self.link.reports.receive()).await {
                Ok((from, PowerReport::Ready)) if from == seq => return Ok(()),
                Ok((from, PowerReport::Fault(kind))) if from == seq => {
                    return Err(PowerError::Fault(match (kind, seen) {
                        (FaultKind::Other, Some(seen)) => seen,
                        _ => kind,
                    }));
                }
                Ok((_, PowerReport::Fault(kind))) => seen = Some(kind),
                Ok(_) => {}
                Err(_) => return Err(PowerError::NoAnswer),
            }
        }
    }

    /// What the converter can do, from the supervisor's config. Returns `None`
    /// until the supervisor is built.
    pub fn range(&self) -> Option<SupplyRange> {
        self.link.range.lock(Cell::get)
    }

    /// Waits for the next report in the queue (it holds 4; when full, new
    /// reports are dropped). It may be an answer left from an earlier
    /// request.
    pub async fn next_report(&mut self) -> PowerReport {
        self.link.reports.receive().await.1
    }

    /// The latest telemetry, as `PowerLink::telemetry`.
    pub fn telemetry(&self) -> Option<Telemetry> {
        self.link.telemetry()
    }
}

/// What the engine asks of the supervisor (`PowerHandle::set`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PowerRequest {
    /// The voltage and current limit to settle at. `within` is the spec's
    /// time for this transition (tPpsSrcTransSmall, tSrcReady...), which
    /// the spec puts on the supply and gives no protocol consequence: a
    /// transition past it is counted late in the telemetry, and the fault
    /// comes only at the supervisor's own limit, under the sink's
    /// PSTransitionTimer. For a PPS contract `pps` is vPpsShutdown: the
    /// limit is then the current exactly, and running into it is Current
    /// Limit mode, not an overload. The voltage drops and the current is
    /// held, down to vPpsShutdown.
    Set {
        /// The voltage to settle at. A voltage outside the converter's range
        /// (`PowerConfig::min_voltage..=max_voltage`) is refused.
        voltage: Millivolts,
        /// The contract's current. For a fixed contract the limit is
        /// `PowerConfig::fixed_limit` of it; for PPS it is this current,
        /// clamped to 1 A (iPpsCLMin) up to `PowerConfig::max_current`.
        current: Milliamps,
        /// `Some(vPpsShutdown)` for a PPS contract, `None` for a fixed one.
        pps: Option<Millivolts>,
        /// The spec's time for this transition; see above.
        within: Duration,
    },
    /// Takes VBUS down: discharges through the closed switch, opens it and
    /// waits up to 600 ms (tSafe0V is 650 ms) for VBUS to fall to vSafe0V or
    /// below, else the answer is `Fault::VbusNotDischarged`. Then the
    /// converter goes back to idle. With the switch already open only the
    /// converter goes to idle.
    Off,
}

/// Why `PowerHandle::set` failed: the supervisor refused or faulted, or it
/// did not answer in time (a Set faults before the wait is up, so this is
/// a stuck supervisor, or an Off held up by tSafe0V).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum PowerError {
    /// The supervisor answered with a fault or refused the request.
    Fault(FaultKind),
    /// No answer in time after the request was queued: 400 ms
    /// (`REQUEST_TIMEOUT`), or a Set's `within` plus 70 ms when that is longer
    /// (EPR).
    NoAnswer,
}

/// What the supervisor tells the engine. Ready answers a request. Fault
/// answers a request or, from the tick, arrives on its own. The others always
/// arrive on their own.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PowerReport {
    /// The request is done: after a Set the output is at the target (or a
    /// PPS output is in its current limit) and the switch is closed; after
    /// an Off the switch is open and the converter is at idle.
    Ready,
    /// A request failed or a check of the tick failed; the kind says why. A
    /// fault opens the switch, a refused request does not.
    Fault(FaultKind),
    /// PPS only: the converter entered or left Current Limit mode.
    CurrentLimit {
        /// `true` on entering Current Limit mode, `false` on leaving it.
        active: bool,
    },
    /// The supervisor allows at most this current now (thermal derating).
    CapsChanged {
        /// The most current the caps may offer now.
        max_current: Milliamps,
    },
}

/// Why the supervisor opened the switch.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Fault {
    /// VBUS above vSafe0V (0.8 V) with the switch open: seen before a Set
    /// closes the switch, in Off for 100 ms in a row, or at start (where it
    /// only sets `last_fault` and keeps the supervisor Latched).
    VbusWithSwitchOpen,
    /// The converter did not take a voltage or current limit write of a Set,
    /// or its `tick` failed in Ready, or the writes at start failed.
    ConverterWrite,
    /// The converter's output above the target plus `overvoltage_margin`, in
    /// a transition or in Ready.
    ConverterOvervoltage,
    /// VBUS above the target plus `overvoltage_margin`, in Ready.
    VbusOvervoltage,
    /// The converter's output did not settle at the target within the Set's
    /// deadline: 350 ms (`TRANSITION_TIMEOUT`), or `within` plus 30 ms when
    /// that is longer (EPR).
    ConverterNotSettled,
    /// VBUS not at the target: not settled after the switch closed, or under
    /// the settle window for 100 ms in Ready, out of the current limit.
    VbusOffTarget,
    /// A fixed contract held in the current limit: the sink takes more.
    ///
    /// Raised in Ready after 100 ms in the limit (fixed contracts only). A
    /// Set whose transition or VBUS check fails while the converter is in its
    /// limit also gives this fault, PPS included.
    Overload,
    /// A PPS output in Current Limit fell under 85-95 % of the APDO's minimum
    /// voltage (vPpsShutdown).
    PpsBelowMinimum,
    /// VBUS was not at or under vSafe0V 600 ms after the switch opened, within
    /// tSafe0V (650 ms, Table 4.8).
    VbusNotDischarged,
    /// The temperature reached `ThermalConfig::overheat` with the switch
    /// closed. It does not count toward the latch.
    Overtemperature,
}

impl Fault {
    /// The kind of this fault: Overload and PpsBelowMinimum are Overcurrent,
    /// the two overvoltages are Overvoltage, Overtemperature is itself, all
    /// others are Other.
    pub const fn kind(self) -> FaultKind {
        match self {
            Fault::Overload | Fault::PpsBelowMinimum => FaultKind::Overcurrent,
            Fault::ConverterOvervoltage | Fault::VbusOvervoltage => FaultKind::Overvoltage,
            Fault::Overtemperature => FaultKind::Overtemperature,
            _ => FaultKind::Other,
        }
    }
}

/// What a fault was, in coarser terms than `Fault` (see `Fault::kind`). It is
/// what a `PowerReport::Fault` and a `PowerError::Fault` carry.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum FaultKind {
    /// `Fault::Overload` or `Fault::PpsBelowMinimum`.
    Overcurrent,
    /// `Fault::ConverterOvervoltage` or `Fault::VbusOvervoltage`.
    Overvoltage,
    /// `Fault::Overtemperature`.
    Overtemperature,
    /// Every other `Fault`. A request the supervisor refused without a fault
    /// of its own (the state is Fault or Latched, or the voltage is outside
    /// the converter's range) is also answered with this kind.
    Other,
}

/// The supervisor's state (`Telemetry::state`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum PowerState {
    /// The switch is open and the converter waits at idle.
    Off,
    /// A Set to a voltage at or above the previous target is under way.
    Rising,
    /// A Set to a lower voltage is under way, or an Off with the switch
    /// closed.
    Falling,
    /// The last Set is done: the output is at its target with the switch
    /// closed. The tick checks the readings in this state.
    Ready,
    /// Switch open, waiting for the engine's Off; that clears it.
    Fault,
    /// Too many faults in a row, or the converter failed at start: the switch
    /// stays open until downstream clears the latch.
    Latched,
}

/// The converter's thermal state (`Telemetry::thermal`), made from the
/// temperature by `next_thermal` with the limits of `ThermalConfig`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum ThermalState {
    /// No sane reading: no derating.
    Unknown,
    /// Below the warning limits: the caps may offer the full current.
    Normal,
    /// Warm (`ThermalConfig::warning`, with hysteresis): the caps offer at
    /// most `derated_current`.
    Warning,
    /// Hot (`ThermalConfig::overheat`, with hysteresis up to `cooled`): the
    /// switch is open and a Set is refused.
    Overheated,
}

/// What the supervisor read and decided last, for downstream's display, web
/// page and energy counter: the sensors have one owner.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Telemetry {
    /// The supervisor's state.
    pub state: PowerState,
    /// Whether the VBUS switch is closed.
    pub switch_closed: bool,
    /// The voltage the supervisor settles at or holds; the idle voltage when
    /// there is no contract.
    pub target: Millivolts,
    /// The converter's output: `PowerSense::average_converter` when the
    /// board gives one, else the last reading.
    pub converter: Millivolts,
    /// With the switch closed: VBUS as the sink sees it
    /// (`PowerSense::port_vbus` of `average_vbus`, or of the last reading when
    /// there is no average). With the switch open: the last reading.
    pub vbus: Millivolts,
    /// The current limit programmed in the converter; the idle current when
    /// there is no contract.
    pub limit: Milliamps,
    /// The load current. With the switch closed: `average_current` when the
    /// board gives one, else the last reading. With the switch open: the lower
    /// of the two when both exist. It is `None` without a current sensor.
    pub current: Option<Milliamps>,
    /// Whether the converter is held in its current limit (seen on 2 ticks in
    /// a row, see `PowerConfig::in_current_limit`).
    pub current_limited: bool,
    /// The faults counted toward the latch (`PowerConfig::faults_until_latch`).
    pub fault_count: u32,
    /// The last fault, kept until the next one. It is `None` before the first.
    pub last_fault: Option<Fault>,
    /// The last temperature read. It is `None` if the sensor read nothing sane.
    pub temperature: Option<DeciCelsius>,
    /// The thermal state.
    pub thermal: ThermalState,
    /// The most current the caps may offer now.
    pub allowed_current: Milliamps,
    /// How long the last Set took to Ready. It is `None` before the first.
    /// The spec's time for a Set is `PowerRequest::Set::within`; a supply
    /// slower than that is out of spec but still charges.
    pub last_transition: Option<Duration>,
    /// How many Sets took longer than their `within`.
    pub late_transitions: u32,
    /// When this telemetry was made.
    pub at: Instant,
}

/// What the converter can do, from the supervisor's config: the source's
/// caps have to fit in it.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SupplyRange {
    /// `PowerConfig::min_voltage`.
    pub min_voltage: Millivolts,
    /// `PowerConfig::max_voltage`.
    pub max_voltage: Millivolts,
    /// `PowerConfig::max_current`.
    pub max_current: Milliamps,
}

impl SupplyRange {
    /// Whether the converter reaches `voltage`.
    pub fn contains(&self, voltage: Millivolts) -> bool {
        (self.min_voltage..=self.max_voltage).contains(&voltage)
    }
}

/// The supervisor's deadline for a Set with this `within`.
pub(crate) fn transition_timeout(within: Duration) -> Duration {
    TRANSITION_TIMEOUT.max(within + TRANSITION_MARGIN)
}

/// How long the engine waits for the answer to `request`.
fn request_timeout(request: &PowerRequest) -> Duration {
    match request {
        PowerRequest::Set { within, .. } => REQUEST_TIMEOUT.max(*within + REQUEST_MARGIN),
        // A VBUS that does not fall comes back as the Off's own fault.
        PowerRequest::Off => super::supervisor::OFF_LONGEST + REQUEST_MARGIN,
    }
}

error_texts!(PowerError {
    PowerError::Fault(_) => "the supervisor faulted or refused",
    PowerError::NoAnswer => "the supervisor did not answer in time",
});
