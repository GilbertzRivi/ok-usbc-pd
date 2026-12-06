//! The link between the source engine and downstream: the status to read and
//! the events to drain (`SourceLink`), and the types they are made of
//! (`SourceState`, `SourceHardResetReason`, `SourceEvent`, `SourceStatus`).
//!
//! Gated by the `source` feature.

use embassy_sync::blocking_mutex::raw::RawMutex;
use embassy_sync::signal::Signal;

use super::device::DeviceInfo;
use super::policy::SourceContract;
use crate::battery::{Battery, BatteryCell};
use crate::codec::frame::Sop;
use crate::heartbeat::Heartbeat;
use crate::message::blocks::BatteryRef;
use crate::message::header::SpecRevision;
use crate::message::objects::EprEnterFailure;
use crate::message::vdo::CableCapabilities;
use crate::phy::CcLine;
use crate::queue::{Queue, StatusCell};
use crate::units::Milliamps;

/// The capacity of the event queue of `SourceLink`. A PPS sink's ramp is three
/// states every ~200 ms, and a log task that also drives a display can be away
/// ~300 ms.
const EVENTS: usize = 64;

/// What the engine tells downstream: events to drain and the status to read.
/// On a two-core chip with the engine on the PD core, read it from the other
/// core with `status` and `try_next_event` on a timer, not with the async
/// calls: a waker registered from the other core is woken from the PD core
/// under the queue's lock, which can hold interrupts off on the PD core for
/// 100 us or more, enough to lose a frame.
pub struct SourceLink<M: RawMutex> {
    /// Beats while the engine runs (`heartbeat`).
    pub(crate) heartbeat: Heartbeat,
    /// The events the engine reports, until `next_event` or `try_next_event`
    /// takes them.
    events: Queue<M, SourceEvent, EVENTS>,
    /// The last published status.
    status: StatusCell<M, SourceStatus>,
    /// The product's batteries (`set_battery`).
    pub(crate) batteries: BatteryCell<M>,
    /// Wakes Ready for a battery whose status changed.
    pub(crate) battery_changed: Signal<M, ()>,
}

impl<M: RawMutex> SourceLink<M> {
    /// An empty link: idle status, no events, no batteries.
    pub const fn new() -> Self {
        SourceLink {
            heartbeat: Heartbeat::new(),
            events: Queue::new(),
            status: StatusCell::new(SourceStatus::IDLE),
            batteries: BatteryCell::new(),
            battery_changed: Signal::new(),
        }
    }

    /// Declares the battery at `reference` (0 to 3 fixed, 4 to 7 hot
    /// swappable), or with `None` a hot swappable slot without one, for a
    /// product with batteries; call it again whenever the battery changes.
    /// The engine answers Get_Battery_Cap, Get_Battery_Status and
    /// Get_Manufacturer_Info for a battery from it, counts the batteries in
    /// Source_Capabilities_Extended, and sends an Alert with Battery Status
    /// Change when a declared battery starts or stops charging or
    /// discharging, or comes or goes (6.4.5). Without any call the battery
    /// messages get Not_Supported. Returns `false`, and changes nothing, for a
    /// reference past 7.
    pub fn set_battery(&self, reference: BatteryRef, battery: Option<Battery>) -> bool {
        let set = self.batteries.set(reference, battery);
        self.battery_changed.signal(());
        set
    }

    /// Counts up while the engine runs, for the supervisor's watchdog
    /// (`power::Watched`). The engine beats at every state step, and at
    /// least once a second while it waits for an attach, for a message in
    /// Ready, or for VBUS after a Hard Reset; no single wait of the engine is
    /// longer than that second. A `max_age` of 2 s leaves room for the work
    /// of one state.
    pub fn heartbeat(&self) -> &Heartbeat {
        &self.heartbeat
    }

    /// Bumps the heartbeat: the engine calls it at every state step.
    pub(crate) fn beat(&self) {
        self.heartbeat.beat();
    }

    /// A copy of the last published status.
    pub fn status(&self) -> SourceStatus {
        self.status.get()
    }

    /// Waits until the status changed since the last call.
    pub async fn status_changed(&self) {
        self.status.changed().await;
    }

    /// Waits for the next event and takes it off the queue.
    pub async fn next_event(&self) -> SourceEvent {
        self.events.next().await
    }

    /// Takes the next event off the queue. Returns `None` if the queue is
    /// empty.
    pub fn try_next_event(&self) -> Option<SourceEvent> {
        self.events.try_next()
    }

    /// Returns the number of events lost because nobody drained them, since
    /// the last call. Call it from one task only: two tasks calling it at once
    /// can both get the same entries.
    pub fn take_dropped_events(&self) -> u32 {
        self.events.take_dropped()
    }

    /// Puts `event` on the queue; counts it as lost if the queue is full.
    pub(crate) fn report(&self, event: SourceEvent) {
        self.events.push(event);
    }

    /// Publishes `status`, which differs from the last one.
    pub(crate) fn publish(&self, status: &SourceStatus) {
        self.status.publish(status);
    }
}

impl<M: RawMutex> Default for SourceLink<M> {
    fn default() -> Self {
        Self::new()
    }
}

/// The engine's status: a snapshot that `SourceLink::status` returns.
#[derive(Clone, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct SourceStatus {
    /// The CC line PD runs on. It is `None` while no sink is attached.
    pub attached: Option<CcLine>,
    /// The cable's VBUS current rating from Discover Identity on SOP'. It is
    /// `None` until the cable was asked, and if it gave no usable answer.
    pub cable: Option<Milliamps>,
    /// The Explicit Contract. It is `None` before the first PS_RDY of a session
    /// and after a Hard Reset.
    pub contract: Option<SourceContract>,
    /// The Specification Revision of the session. It is `None` while no sink is
    /// attached.
    pub revision: Option<SpecRevision>,
    /// The engine's state at the time of the last publish.
    pub state: SourceState,
    /// What the queries learned about the sink; cleared by a Hard Reset.
    pub device: DeviceInfo,
    /// The cable from Discover Identity on SOP': passive or active, and its
    /// ratings. It is `None` until the cable answered.
    pub cable_plug: Option<CableCapabilities>,
    /// The highest temperature the plugs of an active cable reported, in
    /// degrees C. It is `None` until a plug reported one of 2 degrees C or
    /// more.
    pub cable_temperature: Option<u8>,
    /// The active cable is hot: the caps offer at most 3 A.
    pub cable_hot: bool,
    /// The port supplies VCONN: from the attach with Ra, or after a VCONN
    /// Swap.
    pub vconn_source: bool,
    /// In EPR Mode (7.30): EPR_Source_Capabilities, EPR_Request and the
    /// keep-alive.
    pub epr: bool,
}

impl SourceStatus {
    /// The status with no sink attached.
    pub const IDLE: SourceStatus = SourceStatus {
        attached: None,
        cable: None,
        contract: None,
        revision: None,
        state: SourceState::Idle,
        device: DeviceInfo {
            vid: None,
            pid: None,
            manufacturer: None,
            battery_design: None,
            battery_full: None,
            battery_present: None,
            battery_charging: None,
            temperature: None,
            sink_caps: heapless::Vec::new(),
            sink_pdp: None,
            queried: false,
        },
        cable_plug: None,
        cable_temperature: None,
        cable_hot: false,
        vconn_source: false,
        epr: false,
    };
}

/// What the engine reports on the event queue of `SourceLink`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum SourceEvent {
    /// Every state the engine enters; the status misses the quick ones.
    State(SourceState),
    /// The engine sent a Hard Reset, and why. Hard Resets of the sink are
    /// not reported this way, only as `SourceState::HardReset`.
    HardReset(SourceHardResetReason),
    /// The cable's VBUS current rating from Discover Identity on SOP', or
    /// `None` if it gave no usable answer.
    CableDiscovered(Option<Milliamps>),
    /// The cable plug's answer to Discover Identity: a passive or an active
    /// cable and what it carries.
    CableIdentified(CableCapabilities),
    /// A plug of an active cable answered Get_Status (Table 6.52).
    CableStatus {
        /// SOP' or SOP''.
        sop: Sop,
        /// Its internal temperature in degrees C. It is `None` if the plug does
        /// not support it.
        temperature: Option<u8>,
        /// The plug is in Thermal Shutdown.
        thermal_shutdown: bool,
    },
    /// The cable went hot (`true`: Thermal Shutdown, or a plug at its Maximum
    /// Operating Temperature) or cooled again (`false`): the caps change.
    CableHot(bool),
    /// The sink's EPR Mode entry succeeded: Enter Succeeded went out (7.30.1
    /// step 7).
    EprEntered,
    /// The sink's EPR Mode entry failed with this reason (Table 6.28).
    EprEntryFailed(EprEnterFailure),
    /// The sink's EPR Mode Exit took the port out of EPR Mode (7.30.7.1).
    EprExited,
    /// A VCONN_Swap finished: the port is the VCONN source now, or the sink.
    VconnSwapped {
        /// The port supplies VCONN.
        vconn_source: bool,
    },
    /// The sink sent Not_Supported outside an AMS of the source, as a late
    /// answer to a query (PE_SRC_Not_Supported_Received, 9.2.7.1.2).
    NotSupportedReceived,
}

/// The engine's state, as downstream sees it. Close to the states of the
/// Policy Engine Source Port state diagram (9.2.3), with the engine's own
/// states for the cable, the queries and the failure paths.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum SourceState {
    /// No sink.
    Idle,
    /// VCONN is switched on because the other CC line shows Ra (a cable with
    /// an e-marker); the e-marker gets tVCONNStable to start.
    VconnOn,
    /// Discover Identity to the cable on SOP' (a second try with the PD 2.0
    /// VDM version) to read its VBUS current rating.
    DiscoverCable,
    /// Source_Capabilities goes out: the first ones after vSafe5V, again
    /// after a change or a Soft Reset, or as the answer to Get_Source_Cap.
    SendCaps,
    /// The caps were acknowledged; the sink has SenderResponseTimer to send
    /// its Request (an EPR_Request in EPR Mode).
    WaitRequest,
    /// The Request is being checked against the caps; Accept or Reject goes
    /// out.
    Negotiate,
    /// The Request was accepted: the supply moves to the new contract, then
    /// PS_RDY goes out.
    TransitionSupply,
    /// A Request was rejected without a contract.
    WaitNewCaps,
    /// An Explicit Contract stands and nothing else is going on: the engine
    /// answers the sink's messages and watches the supply.
    Ready,
    /// A question to the sink (Discover Identity, Get_Sink_Cap and so on,
    /// see `Query`) is out and its answer is awaited.
    Query,
    /// An Alert to the sink is being sent.
    Alert,
    /// The sink asked to enter EPR Mode (PE_SRC_Evaluate_EPR_Mode_Entry and
    /// the states after it, 9.2.26.3.1): the checks of 7.30.1, Enter
    /// Acknowledged, the cable, then Enter Succeeded or Enter Failed.
    EprEntry,
    /// Get_Status to a plug of an active cable on SOP' or SOP'' (6.5.3,
    /// Table 6.52).
    CableStatus,
    /// The sink's VCONN_Swap (PE_VCS_Evaluate_Swap and the states after it,
    /// 9.2.21).
    VconnSwap,
    /// Runs BIST Carrier Mode, started by the sink's BIST message (only at a
    /// 5 V fixed contract), then goes to the default level as after a Hard
    /// Reset, without Hard Reset Signaling (9.2.26.4.1.1): VBUS off for
    /// tSrcRecover, back at vSafe5V, new caps.
    BistCarrier,
    /// Runs BIST Test Data mode, started by the sink's BIST message (only at
    /// a 5 V fixed contract): the port keeps answering with GoodCRC and
    /// nothing else goes out until the tester sends Hard Reset.
    BistTestData,
    /// The engine sends Soft_Reset (after a Protocol Error) and waits for
    /// Accept.
    SoftReset,
    /// The sink's Soft_Reset is answered: protocol layer reset, Accept,
    /// then Source_Capabilities again.
    AcceptSoftReset,
    /// A Hard Reset is running: VBUS goes off for tSrcRecover and comes back
    /// at vSafe5V.
    HardReset {
        /// `true` when the sink sent the Hard Reset, `false` when the engine
        /// did (see `SourceHardResetReason`).
        by_sink: bool,
    },
    /// The engine does Type-C Error Recovery: VBUS off, then the port opens
    /// the termination and drops VCONN for 240 ms (tErrorRecovery,
    /// tVCONNDischarge) and reports a detach.
    ErrorRecovery,
    /// The sink is gone; the session is over and the status goes back to
    /// idle.
    Detached,
    /// The sink does not speak PD (no GoodCRC for nCapsCount
    /// Source_Capabilities, or none after the Hard Resets of
    /// nHardResetCount when PD never worked), or the supply refused vSafe5V
    /// for a reason other than overtemperature. The engine only waits for a
    /// detach or a Hard Reset from the sink.
    NoPdSink,
    /// VBUS refused for overtemperature: waits for the supervisor to cool.
    Cooling,
}

/// Why the engine sent a Hard Reset: the state alone never says.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum SourceHardResetReason {
    /// SenderResponseTimer ran out waiting for the Request.
    NoRequest,
    /// A Request was rejected and the caps no longer cover the contract.
    ContractNotOffered,
    /// The supervisor refused the new contract's voltage.
    SupplyRefused,
    /// The supervisor gave no answer to the new contract in time: it keeps
    /// the request's own deadline, so this is a supervisor that is stuck.
    SupplyNoAnswer,
    /// The PS_RDY got no GoodCRC, or was discarded.
    PsRdyNotAcknowledged,
    /// The PS_RDY could not be transmitted.
    PsRdyTransmit,
    /// The supervisor opened the switch under a contract.
    SupplyFault,
    /// No Request from the PPS sink: SourcePPSCommTimer ran out.
    PpsTimeout,
    /// The sink did not acknowledge the caps after a Hard Reset: tNoResponse
    /// ran out (NoResponseTimer).
    NoResponse,
    /// The sink answered the engine's Soft_Reset with anything but Accept,
    /// or not in time.
    SoftResetNotAccepted,
    /// The engine's Soft_Reset got no GoodCRC or could not be transmitted,
    /// or it was discarded for a message of the sink that is not a
    /// Soft_Reset.
    SoftResetNotAcknowledged,
    /// The Accept of the sink's Soft_Reset got no GoodCRC.
    AcceptNotAcknowledged,
    /// No answer from the sink in time (SenderResponseTimer) in a state that
    /// has no reason of its own.
    NoAnswer,
    /// A Request in EPR Mode (7.30.5, 9.2.3.9).
    RequestInEprMode,
    /// An EPR_Request in SPR Mode (9.2.3.9).
    EprRequestInSprMode,
    /// The PDO copy of an EPR_Request is not the advertised one (7.30.7.3).
    EprPdoMismatch,
    /// No message from the sink in EPR Mode: SourceEPRKeepAliveTimer ran out
    /// (7.31.18.3).
    EprKeepAlive,
    /// The sink's EPR Mode Exit came in an EPR contract (7.30.7.3).
    EprExitInEprContract,
    /// The sink did not ask for the rest of a chunked EPR_Source_Capabilities
    /// (tChunkSenderRequest): EPR Mode cannot go on without caps.
    CapsNotFetched,
    /// VconnOnTimer: no PS_RDY of the new VCONN source within
    /// tVconnSourceTimeout of our Accept (9.2.21.5).
    VconnSwapNoPsRdy,
}
